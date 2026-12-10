package mycpu

import chisel3._
import chisel3.util._

// DCache：4KB 直接映射，缓存行为 16B（256 行 x 4 字），采用写直达、写不分配策略。
// 普通写操作保持原有的两个可见表项容量；已完整镜像到 Scratch 的整字可额外使用两个排空槽位。
//
// - 缓存读取：两级查询（采用 ICache 模式），未命中时重填 4 个字。读取完成（命中或最后一个
//   重填节拍）会被寄存，dataOk 和 rdata 在一周期后由触发器给出。在请求接受边沿，
//   从异步 11 位标记 RAM 和有效位捕获标记判定，同时启动同步数据 RAM 读取。
//   若在 dataOk 上保留实时标记比较，该逻辑锥会位于 MEM 结果转发、流水线就绪级联以及进入
//   IF 的总线仲裁之前，形成设计中的最差路径。因此读取命中需要 2 个周期，MEM 按协议容纳
//   这一延迟。未命中的读取通常比缓冲中的写操作具有更高读取优先级（当缓冲表项均不与其
//   返回数据发生地址重叠时跳过排空，冲突规则见 fillStart）；发生地址重叠的未命中则退回
//   严格的“先排空、后重填”顺序。读取命中从不查询缓冲：写命中会原地更新缓存字，
//   写未命中则意味着该缓存行不存在。
// - 缓存写入：在 s1 中检查标记；命中时原地合并缓存行中的字。无论命中与否，写操作都会
//   进入缓冲并立即完成（s1 给出 dataOk），随后在后台排空到内存。
// - 非缓存访问：严格有序，先等待缓冲排空，再按总线原生时序直通（从不缓冲；UART 写入
//   保持有序）。
// 不变量：每个被接受的请求恰好得到一次 dataOk。
class StoreCommit extends Bundle {
  val valid = Bool()
  val addr = UInt(32.W)
  val wdata = UInt(32.W)
  val wstrb = UInt(4.W)
}

class DCache(
    deepScratchWords: Int = 0,
    scratchBankWords: Int = 32768,
    usePreparedFallback: Boolean = false,
    mirrorScratchWords: Int = -1
) extends Module {
  private val effectiveMirrorScratchWords =
    if (mirrorScratchWords < 0) deepScratchWords else mirrorScratchWords
  require(deepScratchWords >= 0 && deepScratchWords % 0x4000 == 0)
  require(effectiveMirrorScratchWords >= deepScratchWords &&
    effectiveMirrorScratchWords % 0x4000 == 0,
    "mirrorScratchWords must contain the deep-store-safe Scratch prefix")
  require(
    scratchBankWords >= 2 &&
      (scratchBankWords & (scratchBankWords - 1)) == 0
  )
  private val scratchBanks =
    if (effectiveMirrorScratchWords > 0)
      (effectiveMirrorScratchWords + scratchBankWords - 1) / scratchBankWords
    else 1
  private val mirrorScratchGeometry = ScratchGeometry(
    effectiveMirrorScratchWords,
    effectiveMirrorScratchWords,
    scratchBankWords)
  val io = IO(new Bundle {
    val cpu = Flipped(new SramLikeIO) // CPU 访存侧（Flipped）
    val mem = new SramLikeIO // 内存侧（发往总线）
    val sbEmpty = Output(Bool()) // 写缓冲空标志（ICache 重填等待未决写清空）
    // 仅由寄存器状态生成的保守可缓存地址许可。
    // 这是时序旁带信号，不是第二套握手：对每个可缓存请求，其真值必须蕴含 cpu.addrOk。
    val cacheReadyFast = Output(Bool())
    // 精确位于入队/完成点的写载荷。ScratchPad 可以使用这个无背压事件，
    // 而无需在其高扇出镜像端口上重新打开实时 CPU 请求/地址路径。
    val storeCommit = Output(new StoreCommit)
    // 读取和非缓存直通的完成信号已经来自寄存器。ThinpadCore 将此副本连接到请求切片，
    // 并通过 storeCommit 处理可缓存写操作的完成，从而使写缓冲的组合判定不进入流水线
    // 就绪反馈逻辑锥。
    val registeredDataOk = Output(Bool())
    val cacheOp = Flipped(Decoupled(new CacheOpData)) // cacop 0x01/0x09
    // 随 s1 请求捕获的地址窗口和存储体译码。因此，镜像事件可由本地独热寄存器状态到达
    // 每个远端 Scratch BRAM，而无需在提交边沿重新译码 s1Addr。
    val storeScratchWindow = Output(Bool())
    val storeScratchBankOh = Output(UInt(scratchBanks.W))
    val storeScratchWithinByBank =
      Output(Vec(scratchBanks, UInt(log2Ceil(scratchBankWords).W)))
    // 在真实缓存接受边沿捕获的完整存储体本地镜像命令。独热脉冲在请求的首个 s1 周期可见，
    // 因此 Scratch 与普通写缓冲入队在同一边沿写入。若缓冲已满，则在 s1 仍阻塞所有后继
    // 请求时有意提前提交幂等镜像；物理写操作仍保持有序，直到之后入队才能放行后续读取。
    val storeScratchWrite = Output(Bool())
    val storeScratchWriteOh = Output(UInt(scratchBanks.W))
    val storeScratchDataByBank = Output(Vec(scratchBanks, UInt(32.W)))
    val storeScratchFullByBank = Output(UInt(scratchBanks.W))
    // Scratch 在按需启动后一周期判定 BRAM 有效性。在该判定周期中，可在此准备可能的回退地址
    // 和写缓冲冲突；若随后发生未命中，推测旁路会使用这些本地寄存器，避免让 fbIssueAddr
    // 在一个周期内穿过比较/进位逻辑锥及 Bus 请求逻辑锥。
    val specNormalAddr = Input(UInt(32.W))
    val specNormalLookupAddr = Input(UInt(32.W))
    val specPrepareValid = Input(Bool())
    val specPrepareAddr = Input(UInt(32.W))
    val specUsePrepared = Input(Bool())
    // 供接受周期推测旁路使用的 Bus 捕获提示。`mem` 仍是完整、独立的 SramLike 端口；
    // 生产环境中的 Bus 仅用这些旁带信号将推测地址多路选择器放在现有载荷寄存器输入处，
    // 不增加地址阶段周期。
    val memNormalAddr = Output(UInt(32.W))
    val memSpecUse = Output(Bool())
    val memSpecAddr = Output(UInt(32.W))
  })

  val storeScratchAddressStage =
    Module(new ScratchAddressStage(mirrorScratchGeometry))
  // 让镜像地址副本自由运行。下方寄存后的独热写令牌是它们唯一的可见性限定条件，
  // 因此在真实缓存接受边沿取得的样本仍恰好是已接受的写地址。令牌为低时，其他各边沿的样本
  // 都会被覆盖。从 10 个存储体本地地址寄存器的使能中移除 cacheAcceptOk，可避免在每个
  // Scratch BRAM 旁复制外部内存响应/周转逻辑锥，且不增加协议周期。
  storeScratchAddressStage.io.capture := true.B
  storeScratchAddressStage.io.qualify := true.B
  storeScratchAddressStage.io.addr := io.cpu.addr
  val storeScratchWriteOhR = RegInit(0.U(scratchBanks.W))
  val storeScratchWriteR = RegInit(false.B)
  val storeScratchDataByBankR =
    Reg(Vec(scratchBanks, UInt(32.W)))
  val storeScratchFullByBankR = RegInit(0.U(scratchBanks.W))
  dontTouch(storeScratchWriteOhR)
  dontTouch(storeScratchWriteR)
  dontTouch(storeScratchDataByBankR)
  dontTouch(storeScratchFullByBankR)

  def idxOf(a: UInt): UInt = a(11, 4)
  // 每个 SramCtrl 使用 addr(21, 2)，而所选目标（Base/Ext）由唯一可缓存 RAM 窗口的
  // 第 22 位编码。第 31:23 位在该窗口中恒定，不属于缓存身份，因此完整物理标记恰好是
  // addr(22,12)，共 11 位。
  def tagOf(a: UInt): UInt = a(22, 12)
  def wordOf(a: UInt): UInt = a(3, 2)

  // 自适应不分配旁路：读取未命中时，要么重填并安装缓存行（4 个节拍），要么在近期命中率低时
  // 只读取一个字且不安装（端口占用由 4 个节拍降为 1 个）。串行指针追踪读取
  //（CRYPTONIGHT）可从中受益：在全未命中流量下，下一次未命中不再等待上一次未命中的
  // 3 个尾随节拍。无需额外代价即可保持一致性：基线采用写直达和写不分配，SRAM 始终为
  // 最新状态，单字读取能看到最新值，已缓存的行（命中）不受影响。开发板上的全旁路上界
  // 测得 CN 缩短 24.6%（671->506ms），而 STREAM/MATRIX 因失去缓存退化约 20-30%，
  // 因此需要此门控。
  //
  // 一个 4 位饱和计数器跟踪读取命中率（从高值开始，即先采用重填模式预热缓存；命中加 7，
  // 未命中减 1）。旁路边界是满足 inc*h == dec*(1-h) 的命中率，即
  // h* = dec/(inc+dec) = 1/8 = 12.5%；低于该值时计数器下沉（旁路），
  // 高于该值时计数器饱和（重填）。
  //
  // 该边界必须低于所有能从缓存获益的基准测试中的最低命中率。单个全局计数器无法区分交错流，
  // MATRIX 正是陷阱：c=a*b 将 a[i][k]（行优先，约 75% 命中）与 b[k][j]
  //（列优先，几乎全未命中）混合，综合命中率约为 37%。开发板结果证明它需要缓存：
  // 基线全重填为 203ms，小于全旁路的 265ms。早期的 +1/-2 计数器边界为
  // 2/3=67%，高于 37%，导致 MATRIX 被错误旁路并退化到 258ms；+7/-1（边界 12.5%）
  // 使 MATRIX 保持重填模式（其 b 未命中仍会低效重填，与基线行为相同，但 a 保持缓存），
  // 同时 CRYPTONIGHT（命中率约 0.2%，在 4KB 缓存上进行 2MB 随机游走）仍采用旁路。
  val hitCtr = RegInit(15.U(4.W))
  val lowHitRate = hitCtr < 6.U
  // 在途未命中的锁存旁路决策（在 fillStart 处采样，并在整个 mem 事务期间保持）。
  // mIdle 时由实时 lowHitRate 驱动，使首个地址节拍（可能为链式）已经反映该选择。
  val bypassReg = RegInit(false.B)

  // 标记有意采用异步方式：接受可缓存请求时，在同一边沿启动同步数据 RAM 读取并将完整的
  //“有效位+标记”判定捕获到 s1LineHitR。这样无需增加查询周期，即可将标记 BRAM 输出移出
  // s1 判定/反馈路径。有效位会屏蔽复位后尚未初始化的 Mem 内容。
  val tagRam = Mem(256, UInt(11.W))
  val dataRam = SyncReadMem(256, Vec(4, UInt(32.W)))
  val valid = RegInit(VecInit(Seq.fill(256)(false.B)))

  // 第一级保存一个可缓存请求（读取或写入）。
  val s1Valid = RegInit(false.B)
  val s1Addr = Reg(UInt(32.W))
  val s1Wr = Reg(Bool())
  // 实时字节掩码首先穿过无条件寄存器边界。接受的值在 s1 的首个周期使用，随后为停顿请求
  // 复制到保持寄存器。这样无需增加查询周期，即可从载荷寄存器控制引脚移除 accept/addrOk。
  val s1WstrbFront = RegNext(io.cpu.wstrb)
  val s1WstrbHold = Reg(UInt(4.W))
  dontTouch(s1WstrbFront)
  dontTouch(s1WstrbHold)
  // 在 s1 判定周期之前预译码额外写队列资格。原先的 s1Addr+s1Wstrb 谓词先馈入
  // s1StoreDone，再进入完整的就绪/替换级联；在 250MHz 下，它出现在多条最差建立时间路径中。
  // 与 s1WstrbFront 相同，无条件前置寄存器捕获已接受载荷，且不会让 accept 进入宽 CE 逻辑锥。
  val deepEligibleLive = if (deepScratchWords > 0) {
    ScratchWindow.contains(io.cpu.addr, deepScratchWords) &&
    io.cpu.wstrb.andR
  } else false.B
  val s1DeepEligibleFront = RegNext(deepEligibleLive, false.B)
  val s1DeepEligibleHold = RegInit(false.B)
  // 容量与请求类别一起采样到相同的前置/保持边界。写完成只使用这些寄存器输出，
  // 因此实时写缓冲占用量不再以组合方式馈入 dataOk 和流水线就绪级联。
  val s1CanEnqueueFront = RegInit(false.B)
  val s1CanEnqueueHold = RegInit(false.B)
  dontTouch(s1CanEnqueueFront)
  dontTouch(s1CanEnqueueHold)
  val s1Wdata = Reg(UInt(32.W))
  val s1Size = Reg(UInt(2.W))
  val s1Signed = Reg(Bool()) // 完成寄存器使用的 SubWord 提取键
  val s1LineHitR = RegInit(false.B)
  val s1ScratchWindowR = RegInit(false.B)
  val s1ScratchBankOhR = RegInit(0.U(scratchBanks.W))
  dontTouch(s1ScratchWindowR)
  dontTouch(s1ScratchBankOhR)
  val accept = Wire(Bool())

  // 写缓冲：四个物理表项，按序且从队首紧密排列。槽位 0/1 接受所有写操作；槽位 2/3
  // 仅接受其 Scratch 镜像已具权威性的整字。排空始终从队首发起，以保持物理 SRAM 引脚上的
  // 程序顺序。
  private val sbDepth = 4
  val sbValid = RegInit(VecInit(Seq.fill(sbDepth)(false.B)))
  val sbAddr = Reg(Vec(sbDepth, UInt(32.W)))
  val sbWstrb = Reg(Vec(sbDepth, UInt(4.W)))
  val sbWdata = Reg(Vec(sbDepth, UInt(32.W)))
  val sbSize = Reg(Vec(sbDepth, UInt(2.W)))
  val sbEmpty = !sbValid.asUInt.orR
  val sbCount = PopCount(sbValid)

  // Mem 侧 FSM：排空（1 次写入）、重填（4 次读取）、直通（1 次操作）。
  val mIdle :: mDrainA :: mDrainD :: mFillA :: mFillD :: Nil = Enum(5)
  val mState = RegInit(mIdle)
  val beat = RegInit(0.U(2.W))
  val lineBuf = Reg(Vec(4, UInt(32.W)))
  val ramWrite = WireDefault(false.B)

  // 非缓存直通（最多一个未完成事务）。
  val passPend = RegInit(false.B)

  io.sbEmpty := sbEmpty

  // S1 判定。同步数据 RAM 读端口跟随实时 cpu.addr；s1 等待期间该地址会持续变化
  //（主设备的下一地址在 addrOk 后出现在连线上），因此需捕获并保持其首周期结果。
  // 普通异步标记查询使用独立的寄存器切片旁带：已准备的 Scratch 回退选择下方捕获的判定，
  // 因而其请求/地址选择器不会进入该查询路径。
  val normalSpecAddr = if (usePreparedFallback)
    io.specNormalAddr else io.cpu.addr
  val normalLookupAddr = if (usePreparedFallback)
    io.specNormalLookupAddr else io.cpu.addr
  val lookupIdx = idxOf(normalLookupAddr)
  val tagOut = tagRam.read(lookupIdx)
  val lookupLineHit = valid(lookupIdx) && tagOut === tagOf(normalLookupAddr)
  val dataOut = dataRam.read(idxOf(io.cpu.addr), true.B)
  val s1First = RegInit(false.B) // := accept（在下方驱动）
  when(s1First) {
    s1WstrbHold := s1WstrbFront
    s1DeepEligibleHold := s1DeepEligibleFront
  }
  val s1Wstrb = Mux(s1First, s1WstrbFront, s1WstrbHold)
  val s1DeepEligible = Mux(s1First, s1DeepEligibleFront, s1DeepEligibleHold)
  val s1CanEnqueue = Mux(
    s1First, s1CanEnqueueFront, s1CanEnqueueHold)
  val s1LineR = Reg(Vec(4, UInt(32.W)))
  when(s1First) {
    s1LineR := dataOut
  }
  val effLine = VecInit(
    (0 until 4).map(i => Mux(s1First, dataOut(i), s1LineR(i)))
  )
  val s1LineHit = s1Valid && s1LineHitR
  val s1LoadHit = s1LineHit && !s1Wr
  val s1LoadMiss = s1Valid && !s1Wr && !s1LineHit
  // 槽位 2/3 仅对精确命中 Scratch 译码的整字写操作安全。其镜像在同一入队边沿提交，
  // 因而后续读取会从 Scratch 获得新字，无需在 DCache 的读取冒险 CAM 中查询这些表项。
  // 部分写入和非 Scratch 写入仍使用原有容量。
  val s1StoreDone = s1Valid && s1Wr && s1CanEnqueue
  val sbEnq = s1StoreDone
  val sbDeq = mState === mDrainD && io.mem.dataOk
  // qEdge 表示在此边沿接受的请求于首个 s1 周期将看到的队列占用量。计算时同时包含替换入队
  // 和排空，使连续写操作精确保留原有的实时容量时序。
  val sbCountAfterEnqueue = sbCount +& sbEnq.asUInt
  val sbCountAfterEdge = sbCountAfterEnqueue - sbDeq.asUInt
  def canEnqueueAt(count: UInt, deep: Bool): Bool =
    Mux(deep, count < sbDepth.U, count < 2.U)
  val incomingCanAfterEdge =
    canEnqueueAt(sbCountAfterEdge, deepEligibleLive)
  val currentCanAfterEdge =
    canEnqueueAt(sbCountAfterEdge, s1DeepEligible)
  s1CanEnqueueFront := incomingCanAfterEdge

  // 受阻请求只能在出队后的占用量跨过其自身容量阈值时唤醒。尤其是，位于四个深层表项之后的
  // 普通写操作在占用量为三或二时仍保持阻塞。
  val blockedS1Store = s1Valid && s1Wr && !s1CanEnqueue
  when(s1First) {
    s1CanEnqueueHold := Mux(
      blockedS1Store && sbDeq,
      currentCanAfterEdge,
      s1CanEnqueueFront)
  }.elsewhen(blockedS1Store && sbDeq) {
    s1CanEnqueueHold := currentCanAfterEdge
  }

  // 读取优先级：只要缓冲中的写操作不可能与所读数据地址重叠，未命中的读取就在待处理排空之前
  // 占用端口。旁路未命中读取一个字（同字冲突），重填则安装整行（同行冲突）。发生冲突时
  // 仍保持原有严格的“先排空、后重填”顺序，使内存继续作为未命中返回的每个字的唯一事实来源。
  // 本周期正在接受的可缓存读取 acceptingLoad（包括与写操作不重叠的交接替换），或仍在 s1
  // 中开放的读取 loadOpen，会将空闲排空推迟一两个周期，让很可能未命中的读取抢先执行：
  // CRYPTONIGHT 的“写入 -> 依赖读取”模式可在每个追踪步骤省去完整排空延迟；若实际命中，
  // 也只会让空闲排空晚一周期开始（下一次写操作绝不会如此接近）。CN 填充循环只有写操作、
  // 没有读取，因此保持当前排空节奏。逻辑锥说明：这些项馈入 io.mem.req，而该信号已经通过
  // fillStart 包含 s1 标记比较。acceptingLoad 有意仅复用不含 s1Done 的接受条件（真实接受时
  // s1 为空），且不含总线握手，因此请求逻辑锥不会增加新的逻辑类型。
  // 冲突应针对相应读取的地址判断：已在 s1 中判定的读取使用 s1Addr，接受周期则使用实时
  // io.cpu.addr；此时 s1Addr 仍保存前一个占用者（通常正是填入缓冲的写操作，若与它比较，
  // 会表现为永久自冲突并彻底禁用抢先机制）。表项 2/3 只包含完整的 Scratch 镜像，
  // 任何 DCache 读取都不可观察，因此架构读取冒险 CAM 精确保留两个表项。
  def sbAlias(addr: UInt): Bool = (0 until 2)
    .map(i =>
      sbValid(i) &&
        Mux(
          lowHitRate,
          sbAddr(i)(22, 2) === addr(22, 2),
          sbAddr(i)(22, 4) === addr(22, 4)
        )
    )
    .reduce(_ || _)
  val sbConflict = sbAlias(s1Addr)
  val preparedValidR = RegInit(false.B)
  val preparedAddrR = Reg(UInt(32.W))
  val preparedConflictR = Reg(Bool())
  // Scratch 在其寄存回退请求之前一周期提供可能的回退地址。在该边界捕获完整标记判定，
  // 使后续存储体令牌的 OR 不会穿过异步标记查询进入 s1LineHitR。若通用调用方同时提供两个
  // 旁带信号，第二份异步读取副本可维持普通 DCache 接受路径。
  val preparedTagOut = tagRam.read(idxOf(io.specPrepareAddr))
  val preparedLineHitR = RegInit(false.B)
  if (usePreparedFallback) {
    when(io.specPrepareValid) {
      preparedValidR := true.B
      preparedAddrR := io.specPrepareAddr
      preparedConflictR := sbAlias(io.specPrepareAddr)
      preparedLineHitR := valid(idxOf(io.specPrepareAddr)) &&
        preparedTagOut === tagOf(io.specPrepareAddr)
    }.elsewhen(accept && io.specUsePrepared) {
      preparedValidR := false.B
    }
  } else {
    preparedValidR := false.B
  }
  // specUsePrepared 本身就是“单周期准备已经完成”的契约；下方断言会拒绝所有违反该契约的
  // 调用方。不要将 preparedValidR 重新放入这些数据选择中，否则合法 Scratch 请求会保留
  // 一条不可达的回退分支，穿过实时写缓冲 CAM 和异步标记查询。
  val preparedReq = if (usePreparedFallback)
    io.specUsePrepared else false.B
  val normalConflict = sbAlias(normalSpecAddr)
  val specAddr = if (usePreparedFallback) {
    Mux(io.specUsePrepared, preparedAddrR, normalSpecAddr)
  } else io.cpu.addr
  val fillStart = s1LoadMiss && mState === mIdle && !passPend && !sbConflict
  // s1 为空时 ramWrite 不可能成立：写更新需要 s1Valid，重填安装需要 mFillD。
  // 显式禁止这个由标记派生的信号进入接受周期请求逻辑锥，而不依赖综合发现跨条件蕴含关系。
  val normalLoadReq = io.cpu.req && !preparedReq &&
    io.cpu.cacheable && !io.cpu.wr
  val emptyLoadOpen = !s1Valid && !passPend
  val acceptingNormalEmptyLoad = normalLoadReq && emptyLoadOpen
  val acceptingPreparedEmptyLoad = preparedReq && emptyLoadOpen
  // 有序请求切片可能恰好在当前写操作进入缓冲的边沿提供一个不同字的后继请求。
  // 只有当该写操作不同时更新 dataRam 时，这才是真实的缓存接受；否则 cacheAcceptOk
  // 会有意在本周期拒绝替换。
  val storeHandoffOpen = s1StoreDone && !ramWrite &&
    mState === mIdle && !passPend
  val acceptingNormalStoreHandoffLoad = normalLoadReq && storeHandoffOpen
  val acceptingPreparedStoreHandoffLoad = preparedReq && storeHandoffOpen
  val acceptingStoreHandoffLoad =
    acceptingNormalStoreHandoffLoad || acceptingPreparedStoreHandoffLoad
  // 正在完成的写操作要到此边沿之后才对 sbAlias 可见。按预期读取的同一粒度显式纳入它：
  // 旁路读取一个字，普通重填则安装完整缓存行。
  val normalHandoffStoreConflict =
    acceptingNormalStoreHandoffLoad && Mux(
      lowHitRate,
      s1Addr(22, 2) === normalSpecAddr(22, 2),
      s1Addr(22, 4) === normalSpecAddr(22, 4)
    )
  val preparedHandoffStoreConflict =
    acceptingPreparedStoreHandoffLoad && Mux(
      lowHitRate,
      s1Addr(22, 2) === preparedAddrR(22, 2),
      s1Addr(22, 4) === preparedAddrR(22, 4)
    )
  val handoffStoreConflict =
    normalHandoffStoreConflict || preparedHandoffStoreConflict
  val normalAcceptingLoadUnconflicted =
    (acceptingNormalEmptyLoad || acceptingNormalStoreHandoffLoad) &&
      !normalConflict && !normalHandoffStoreConflict
  val preparedAcceptingLoadUnconflicted =
    (acceptingPreparedEmptyLoad || acceptingPreparedStoreHandoffLoad) &&
      !preparedConflictR && !preparedHandoffStoreConflict
  val acceptingLoadUnconflicted =
    normalAcceptingLoadUnconflicted || preparedAcceptingLoadUnconflicted
  val loadOpen = s1Valid && !s1Wr
  //（实测无收益的方向：在旁路模式下将推迟时间延长 2 个空闲周期，以捕获滞后 3 到 5 条指令的
  // 读取，反而使 CN-main 每次迭代退化约 2 个周期；在基线中这些排空已经与分支/ALU 间隙
  // 重叠，额外等待只会将其推迟。下方的接受周期窗口就是全部收益来源。）
  // 下方“读取开放”条件已经蕴含 !fillStart：地址不重叠的开放读取无论命中与否都会抑制排空，
  // 地址重叠的读取则绝不可能置位 fillStart。省略冗余的标记相关项，可使标记比较不进入
  // 同周期排空启动路径。
  val drainStart = sbValid(0) && mState === mIdle && !passPend &&
    !acceptingLoadUnconflicted &&
    !(loadOpen && !sbConflict)
  // 推测旁路启动：在旁路模式下，读取几乎必然未命中（计数器表明命中率低于 12.5%），
  // 因此单字读取在接受周期启动，而不等待 s1 标记检查，从每次追踪读取中省去一个周期
  //（这是 CRYPTONIGHT 的主要延迟）。请求逻辑锥复用读取优先级已放在此处的接受周期条件
  //（拆分后的普通/已准备无冲突条件）以及 hitCtr 寄存器，不引入新的逻辑类型。
  // 同周期完成的写操作会在其写缓冲表项变为可见之前显式参与比较。若下一周期的标记检查
  // 实际命中，CPU 会正常获得服务，而在途读取会被接收后丢弃（specDiscard）；
  // 这些周期内端口保持忙碌，只会影响少见的旁路模式命中。
  val specLaunch = acceptingLoadUnconflicted &&
    mState === mIdle && lowHitRate
  val specPend = RegNext(specLaunch, false.B) // s1 判定周期
  val specDiscard = RegInit(false.B) // 推测读取与命中竞速：丢弃其数据
  // 在未命中启动 mem 事务时采样旁路选择。
  when(fillStart || specLaunch) { bypassReg := lowHitRate }

  // 链式排空：排空的数据阶段（mDrainD）运行时，将下一次排空预备一次；随后请求保持置位，
  // 直至控制器在保持周期接受（写到写链式连接），同时维持总线 d 通道影子状态的预热，
  // 使排空突发按控制器每 3 周期一次的写入节奏运行，而不是 5 周期（重新进入空闲态并获得许可）。
  // 预备条件内含以下约束：
  // - 单次锁存：已置位的请求绝不撤回（SramLike 契约），因此读取优先级推迟只在预备时判断；
  //   此后到达的读取需等待这一次写入（此前它要等待完整排空）；
  // - 仅限相同 SRAM 目标（第 22 位）：写入中途提供另一目标的地址会使空闲控制器过早接受，
  //   单端口上同时出现两个未完成事务会违反接口契约；
  // - 绝不在 dataOk 周期本身预备（此时已来不及预先限定控制器的保持周期许可）。
  //   它可以在此前任意写数据周期预备：使用多周期 WE 脉冲时，尾部写操作常在建立阶段后才到达
  //   槽位 1，但仍足够早，可使 RegNext(req&&wr) 在 sWrHold 中为高。若它在最后一个脉冲边沿
  //   到达，控制器只需抑制 addrOk，已置位的请求便经 mDrainA 回退，保持普通非链式行为。
  val drainChain = RegInit(false.B)
  val chainAddr = Reg(UInt(32.W))
  val chainWstrb = Reg(UInt(4.W))
  val chainWdata = Reg(UInt(32.W))
  val chainSize = Reg(UInt(2.W))
  val chainOk = !acceptingLoadUnconflicted &&
    !(loadOpen && !sbConflict)
  val drainNext = mState === mDrainD && drainChain
  // 若发生冲突的队首写操作刚到达内存，则下一周期直接从寄存状态 mFillA 启动受阻的未命中，
  // 而不经 mIdle 返回。放行读取之前，按当前旁路/重填粒度比较原槽位 1 的尾部表项。
  // 更深层表项若存在，均为完整 Scratch 镜像，不可能与 DCache 读取地址重叠。
  // 已预备的链式排空仍保持优先级。
  val remainingTailConflict = sbValid(1) && Mux(
    lowHitRate,
    sbAddr(1)(22, 2) === s1Addr(22, 2),
    sbAddr(1)(22, 4) === s1Addr(22, 4)
  )
  val postDrainFill = mState === mDrainD && io.mem.dataOk &&
    !drainNext && s1LoadMiss && !passPend && !remainingTailConflict
  when(postDrainFill) { bypassReg := lowHitRate }
  // 在 s1 中完成判定的写操作可于当前边沿成为队尾。直接捕获它，而不额外等待一周期的
  // sbValid(1)；该额外周期足以令纯写填充循环错过每隔一次的 WP2 保持窗口。
  // 只要原槽位 1 存在就优先选用，否则由 s1 中完成判定的写操作直接提供下一次写入。
  // 更深的仅 Scratch 表项不会改变这一步链式选择，并在出队后向前移动。
  val chainFromS1 = !sbValid(1) && s1StoreDone
  val chainCandidate = sbValid(1) || chainFromS1
  val candidateAddr = Mux(chainFromS1, s1Addr, sbAddr(1))
  val candidateWstrb = Mux(chainFromS1, s1Wstrb, sbWstrb(1))
  val candidateWdata = Mux(chainFromS1, s1Wdata, sbWdata(1))
  val candidateSize = Mux(chainFromS1, s1Size, sbSize(1))
  // 在链式槽位尚未预备时预先采样可能的后继者。在实际预备边沿，这些触发器会捕获同一候选项，
  // 但地址/冲突判定现在只控制 drainChain，而不控制完整 68 位载荷的 CE 引脚。
  // 一旦预备，载荷即被冻结。
  when(mState === mDrainD && !drainChain) {
    chainAddr := candidateAddr
    chainWstrb := candidateWstrb
    chainWdata := candidateWdata
    chainSize := candidateSize
  }
  when(mState === mDrainD && io.mem.dataOk) {
    drainChain := false.B
  }.elsewhen(
    mState === mDrainD && !io.mem.dataOk && !drainChain &&
      chainCandidate && chainOk && candidateAddr(22) === sbAddr(0)(22)
  ) {
    drainChain := true.B
  }

  // 非缓存直通：严格排在缓冲及所有可缓存活动之后。完成信号会被寄存（与读取相同）：
  // 总线/SRAM 控制器状态机不得以组合方式到达 MEM.ready / EXE 使能。
  // 每次非缓存访问增加一个周期（UART、启动延时）。
  // 当寄存器状态表明非缓存槽位开放时，预先采样载荷。
  // SramLike 要求主设备在 addrOk 之前保持载荷，因此请求等待期间重复采样无害；
  // passPend 会在获得许可后立即关闭窗口。使 req/addrOk/ramWrite 不进入这些寄存器使能，
  // 可切断实时的“AGU -> Bus 许可 -> 载荷 CE”路径。
  val passSampleOpen = !s1Valid && mState === mIdle && sbEmpty && !passPend
  // 在 passSampleOpen（!s1Valid+mIdle）下，ramWrite 同样不可能成立。
  val passEligible = passSampleOpen
  val passReq = io.cpu.req && !io.cpu.cacheable && passEligible
  val passFire = passReq && io.mem.addrOk
  when(passFire) { assert(passSampleOpen) }
  when(passFire) { passPend := true.B }
  when(passPend && io.mem.dataOk) { passPend := false.B }
  val passDoneReg = RegNext(passPend && io.mem.dataOk, false.B)
  // 非缓存读取直接提取到完成寄存器中（UART LSR 轮询使用 ld.bu）：触发时，该操作的
  // 大小/符号/对齐方式已经冻结。
  val passSize = RegEnable(io.cpu.size, passSampleOpen)
  val passSigned = RegEnable(io.cpu.rdSigned, passSampleOpen)
  val passLow2 = RegEnable(io.cpu.addr(1, 0), passSampleOpen)
  val passDataReg = RegEnable(
    SubWord.extract(io.mem.rdata, passSize, passSigned, passLow2),
    passPend && io.mem.dataOk
  )

  // Mem 端口多路选择。在重填的数据等待阶段（mFillD），下一节拍的地址已经给出：
  // 支持链式读取的控制器（SramCtrl chainReads）会在 dataOk 周期接受该地址，
  // 使突发传输按控制器每个节奏一次读取连续流动，中间没有空闲间隔。
  // bypassNow：mIdle 时由实时判定驱动首个地址节拍；事务开始后由锁存的 bypassReg 保持稳定。
  val bypassNow = Mux(mState === mIdle, lowHitRate, bypassReg)
  val fillLast = Mux(bypassNow, beat === 0.U, beat === 3.U)
  val draining = mState === mDrainA || (drainStart && !passReq)
  // 空闲且存在缓冲写操作时，无论同周期推测读取判定如何，都将该写操作作为普通 Bus 捕获候选项。
  // 若推测胜出，memSpecUse 会在 Bus 寄存器边界选择 memSpecAddr；否则每个置位的普通请求
  // 本就选择同一候选项。因此，实时冲突判定不再控制 32 个地址寄存器 D 引脚，
  // 而外部可见的 `mem` 载荷保持不变。
  val captureDraining = mState === mDrainA ||
    (mState === mIdle && sbValid(0) && !passPend && !passReq)
  // 普通的标记判定未命中先进入 mFillA，再于下一周期从该寄存状态启动。这样即使是寄存后的
  // 标记判定也不会进入“Bus/SramCtrl addrOk -> mState”路径。只有真正采用重填模式的未命中
  // 承担额外的地址启动周期；预热后的命中、写操作及低命中率推测旁路启动均保持原有时序。
  io.mem.req := passReq || (drainStart && !passReq) ||
    specLaunch || drainNext || mState === mDrainA || mState === mFillA ||
    (mState === mFillD && !fillLast)
  io.mem.wr := Mux(passReq, io.cpu.wr, draining || drainNext)
  io.mem.size := Mux(
    passReq,
    io.cpu.size,
    Mux(draining, sbSize(0), Mux(drainNext, chainSize, 2.U))
  )
  io.mem.wstrb := Mux(
    passReq,
    io.cpu.wstrb,
    Mux(draining, sbWstrb(0), Mux(drainNext, chainWstrb, 0.U))
  )
  io.mem.wdata := Mux(
    passReq,
    io.cpu.wdata,
    Mux(drainNext, chainWdata, sbWdata(0))
  )
  // 旁路只读取请求的字；普通重填会遍历缓存行的各个节拍。
  val fillWord =
    Mux(bypassNow, wordOf(s1Addr), Mux(mState === mFillD, beat + 1.U, beat))
  // 推测启动对实时请求寻址（s1Addr 在此边沿捕获）；若总线推迟许可，后续 mFillA 周期会从
  // s1Addr 再次提供同一个字，地址在整个等待期间保持稳定。它与直通路径共用 io.cpu.addr
  // 多路选择器支路：所有使用方都忽略字内位（SramCtrl 使用 addr(21,2)，译码使用高位），
  // 因此不需要单独的字对齐支路。
  val normalMemAddr = Mux(
    passReq,
    io.cpu.addr,
    Mux(
      captureDraining,
      sbAddr(0),
      Mux(drainNext, chainAddr, Cat(s1Addr(31, 4), fillWord, 0.U(2.W)))
    )
  )
  io.mem.addr := Mux(specLaunch, specAddr, normalMemAddr)
  io.memNormalAddr := normalMemAddr
  io.memSpecUse := specLaunch
  io.memSpecAddr := specAddr
  io.mem.rdSigned := false.B // 提取始终在此处完成，不会留到下游
  io.mem.cacheable := false.B

  val fillServe = mState === mFillD && io.mem.dataOk && fillLast
  switch(mState) {
    is(mIdle) {
      when(passReq) {
        // 以组合方式处理直通；FSM 保持空闲
      }.elsewhen(drainStart) {
        mState := Mux(io.mem.addrOk, mDrainD, mDrainA)
      }.elsewhen(fillStart) {
        mState := mFillA
      }.elsewhen(specLaunch) {
        mState := Mux(io.mem.addrOk, mFillD, mFillA)
      }
    }
    is(mDrainA) { when(io.mem.addrOk) { mState := mDrainD } }
    is(mDrainD) {
      when(io.mem.dataOk) {
        // 链式接受（已预备的下一次排空在当前写操作完成的保持周期触发）会让数据阶段继续运行。
        // 若下一次写入已经给出但尚未获准，则在队列移位后退回 mDrainA，
        // 使 req 和地址保持置位直至 addrOk。
        mState := Mux(
          drainNext,
          Mux(io.mem.addrOk, mDrainD, mDrainA),
          Mux(postDrainFill, mFillA, mIdle)
        )
      }
    }
    is(mFillA) { when(io.mem.addrOk) { mState := mFillD } }
    is(mFillD) {
      when(io.mem.dataOk) {
        lineBuf(beat) := io.mem.rdata
        when(fillLast) {
          mState := mIdle
          beat := 0.U
        }.otherwise {
          beat := beat + 1.U
          // 链式接受（数据周期给出 addrOk）跳过 mFillA；不支持链式的从设备仍像以前一样，
          // 经 mFillA 延后应答 addrOk。
          mState := Mux(io.mem.addrOk, mFillD, mFillA)
        }
      }
    }
  }

  // 用于写直达命中更新的字节合并辅助函数。
  def merge(old: UInt, neu: UInt, strb: UInt): UInt =
    Cat(
      (3 to 0 by -1).map(i =>
        Mux(strb(i), neu(8 * i + 7, 8 * i), old(8 * i + 7, 8 * i))
      )
    )

  // 唯一的数据 RAM 写入点（重填安装或写命中更新）；逐元素多路选择可满足 firtool
  // 对非压缩数组的降级要求。
  val storeUpd = s1StoreDone && s1LineHit
  val wrLine = Wire(Vec(4, UInt(32.W)))
  for (i <- 0 until 4) {
    val fillW = if (i == 3) io.mem.rdata else lineBuf(i)
    val storeW = Mux(
      wordOf(s1Addr) === i.U,
      merge(effLine(i), s1Wdata, s1Wstrb),
      effLine(i)
    )
    wrLine(i) := Mux(fillServe, fillW, storeW)
  }
  // 被旁路的未命中不会安装任何内容（无重填、无标记/有效位）；重填则会安装。
  val installFill = fillServe && !bypassNow
  when(installFill || storeUpd) {
    ramWrite := true.B
    dataRam.write(idxOf(s1Addr), wrLine)
  }
  when(installFill) {
    tagRam.write(idxOf(s1Addr), tagOf(s1Addr))
    valid(idxOf(s1Addr)) := true.B
  }

  // 写直达缓存没有脏行。0x09 在所有写缓冲项落到物理 SRAM 后与 0x01 一样
  // 清除目标组的有效位；等待完整空闲状态也避免与重填/命中更新争用 RAM。
  val cacheOpIdle = !s1Valid && mState === mIdle && sbEmpty &&
    !passPend && !ramWrite
  io.cacheOp.ready := cacheOpIdle
  when(io.cacheOp.fire) {
    valid(idxOf(io.cacheOp.bits.addr)) := false.B
  }

  // 队列更新。入队由寄存后的容量令牌门控，并从队首紧密排列。同周期出队会移动原队尾，
  // 并将新写操作追加到“原计数减一”的位置。
  io.storeCommit.valid := sbEnq
  io.storeCommit.addr := s1Addr
  io.storeCommit.wdata := s1Wdata
  io.storeCommit.wstrb := s1Wstrb
  io.storeScratchWindow := s1ScratchWindowR
  io.storeScratchBankOh := s1ScratchBankOhR
  io.storeScratchWithinByBank :=
    storeScratchAddressStage.io.out.withinByBank
  io.storeScratchWrite := storeScratchWriteR
  io.storeScratchWriteOh := storeScratchWriteOhR
  io.storeScratchDataByBank := storeScratchDataByBankR
  io.storeScratchFullByBank := storeScratchFullByBankR
  def sbWrite(i: Int): Unit = {
    sbAddr(i) := s1Addr
    sbWstrb(i) := s1Wstrb
    sbWdata(i) := s1Wdata
    sbSize(i) := s1Size
  }
  when(sbDeq && sbEnq) {
    for (i <- 0 until sbDepth - 1) {
      val appendHere = sbCount === (i + 1).U
      sbValid(i) := sbValid(i + 1) || appendHere
      sbAddr(i) := Mux(appendHere, s1Addr, sbAddr(i + 1))
      sbWstrb(i) := Mux(appendHere, s1Wstrb, sbWstrb(i + 1))
      sbWdata(i) := Mux(appendHere, s1Wdata, sbWdata(i + 1))
      sbSize(i) := Mux(appendHere, s1Size, sbSize(i + 1))
    }
    sbValid(sbDepth - 1) := false.B
  }.elsewhen(sbDeq) {
    for (i <- 0 until sbDepth - 1) {
      sbValid(i) := sbValid(i + 1)
      sbAddr(i) := sbAddr(i + 1)
      sbWstrb(i) := sbWstrb(i + 1)
      sbWdata(i) := sbWdata(i + 1)
      sbSize(i) := sbSize(i + 1)
    }
    sbValid(sbDepth - 1) := false.B
  }.elsewhen(sbEnq) {
    for (i <- 0 until sbDepth) {
      when(sbCount === i.U) {
        sbValid(i) := true.B
        sbWrite(i)
      }
    }
  }

  // 读取完成寄存器：已寄存的标记判定和同步数据输出终止于此，而非模块输出处。写完成保持组合方式，
  // 因为它只检查浅层缓冲状态，不涉及实时标记。
  // 通过 Mux1H（纯 UInt 操作）选择字：此处动态索引 Vec 会被规范化为整数组多路选择器，
  // 而 disallowPackedArrays 会拒绝该形式。
  val s1WordOH = UIntToOH(wordOf(s1Addr), 4)
  val bufWord = Mux1H(s1WordOH, lineBuf)
  // 推测读取判定：命中意味着已启动的读取多余，因此将其标记为丢弃，使其到达时既不服务 CPU
  //（命中已完成服务），也不计数。FSM 仍会运行到 fillServe 以接收 dataOk。
  when(specPend && s1LoadHit) {
    // 最短延迟的从设备可能在命中判定的同一周期返回推测读取。此时该读取已被接收，
    // 不要留下过期的丢弃标志，否则会抑制下一次真实未命中。
    specDiscard := !fillServe
  }.elsewhen(fillServe && specDiscard) {
    specDiscard := false.B
  }
  val s1LoadDone = s1LoadHit || (fillServe && !specDiscard)
  val loadDoneReg = RegNext(s1LoadDone, false.B)
  // 旁路返回刚读取的单个字；重填则从行缓冲中选择（字 3 使用实时最后一个节拍）。
  val fillRdWord = Mux(
    bypassNow,
    io.mem.rdata,
    Mux(wordOf(s1Addr) === 3.U, io.mem.rdata, bufWord)
  )
  // 将命中完成和未命中完成置于不同寄存器之后。命中总是在 s1First 中判定，因此可直接从
  // dataOut 选择其同步 RAM 字；若经由 effLine 和命中/重填输入多路选择器连接，
  // 会在原共享完成寄存器之前增加两个可避免的逻辑层级。effLine 仍是上方写命中合并的
  // 权威数据来源。
  val hitDataReg = RegEnable(
    SubWord.extract(
      Mux1H(s1WordOH, dataOut),
      s1Size,
      s1Signed,
      s1Addr(1, 0)
    ),
    s1LoadHit
  )
  val fillDataReg = RegEnable(
    SubWord.extract(
      fillRdWord,
      s1Size,
      s1Signed,
      s1Addr(1, 0)
    ),
    fillServe && !specDiscard
  )
  val loadHitDoneReg = RegNext(s1LoadHit, false.B)
  // 命中率计数器：读取命中加 7，已判定的未命中（旁路或重填）减 1。
  // 它为下一次未命中的旁路决策驱动 lowHitRate。
  when(s1LoadDone) {
    when(s1LoadHit) {
      assert(s1First,
        "a DCache hit must consume the synchronous data output on its first s1 cycle")
    }
    when(s1LoadHit) {
      hitCtr := Mux(hitCtr > 8.U, 15.U, hitCtr + 7.U) // 加 7，在 15 处饱和
    }.otherwise {
      hitCtr := Mux(hitCtr === 0.U, 0.U, hitCtr - 1.U) // 减 1，下限为 0
    }
  }

  // CPU 侧。s1 槽位在读取判定时释放（寄存后的 dataOk 周期可与下一操作的查询重叠）。
  val s1Done = s1LoadDone || s1StoreDone
  // 正在完成的操作通常允许同周期替换，即使来自 mFillD 也是如此。mFillA 是特殊情况：
  // 低命中率模式下的缓存命中可能伴随地址尚未获准的推测读取，s1Addr 必须保持稳定直至
  // mem.addrOk。CPU 完成信号已经寄存，意味着没有后继请求能使用这个原本开放的判定周期，
  // 因而将其排除不会损失真实发射槽位，并可保证载荷预采样安全。
  val cacheStateOpen = mState === mIdle || mState === mDrainA ||
    mState === mDrainD || (mState === mFillD && s1Done)
  val cacheAcceptOk =
    (!s1Valid || s1Done) && !ramWrite && !passPend && cacheStateOpen
  val acceptOk = !io.cacheOp.valid &&
    Mux(io.cpu.cacheable, cacheAcceptOk, passEligible && io.mem.addrOk)
  io.cpu.addrOk := acceptOk

  // 严格仅由寄存器产生的 cacheAcceptOk 子集。不要在此加入 s1Done 或 ramWrite：
  // 两者均包含标记/重填完成逻辑锥，而此旁带信号的目的正是使该逻辑锥不进入 EXE.ready。
  // 被省略的 !ramWrite 仍可由条件蕴含：storeUpd 需要 s1Valid，installFill 需要 mFillD，
  // 后者不在下方允许的状态集合中。
  val cacheReadyFast = !s1Valid && !passPend &&
    (mState === mIdle || mState === mDrainA || mState === mDrainD)
  io.cacheReadyFast := cacheReadyFast
  when(cacheReadyFast) {
    assert(
      cacheAcceptOk,
      "cacheReadyFast must imply the real cacheable address grant"
    )
  }

  accept := io.cpu.req && io.cpu.cacheable && acceptOk
  when(acceptingStoreHandoffLoad) {
    assert(accept,
      "a store-handoff speculative load must be a real cache acceptance")
  }
  when(specLaunch && s1StoreDone) {
    assert(!handoffStoreConflict,
      "a completing store must not be bypassed by an aliasing speculative load")
  }
  if (usePreparedFallback) {
    when(io.specUsePrepared) {
      assert(
        io.cpu.req && io.cpu.cacheable && !io.cpu.wr &&
          preparedValidR && preparedAddrR === io.cpu.addr,
        "a prepared Scratch fallback must retain its exact request address"
      )
    }
    when(io.cpu.req && io.cpu.cacheable && !io.specUsePrepared) {
      when(!io.cpu.wr) {
        assert(io.specNormalAddr(22, 2) === io.cpu.addr(22, 2),
          "a normal speculative sideband must retain the CPU load word")
      }
      assert(io.specNormalLookupAddr(22, 2) === io.cpu.addr(22, 2),
        "a normal tag-lookup sideband must retain the CPU request word")
    }
  }
  assert(
    !(accept && ramWrite),
    "a cache lookup accept must never race a tag/data RAM write"
  )
  s1Valid := Mux(accept, true.B, Mux(s1Done, false.B, s1Valid))
  s1First := accept
  // 在捕获 s1 载荷的同一边沿形成完整的 Scratch 镜像命令。其寄存后的独热信号为单周期脉冲，
  // 与写缓冲是否已满无关，因此没有实时占用路径会到达 Scratch RAM 写使能。
  // 缓冲已满只会推迟架构可见的 DCache 响应，而 s1 会继续排除所有后继请求。
  if (effectiveMirrorScratchWords > 0) {
    val liveScratchWord =
      io.cpu.addr(log2Ceil(effectiveMirrorScratchWords) + 1, 2)
    val liveScratchBank =
      (liveScratchWord >> log2Ceil(scratchBankWords)).asUInt
    val liveScratchBankOh = UIntToOH(liveScratchBank, scratchBanks)
    val acceptedScratchStore = accept && io.cpu.wr &&
      ScratchWindow.contains(io.cpu.addr, effectiveMirrorScratchWords)
    storeScratchWriteR := acceptedScratchStore
    storeScratchWriteOhR := Mux(
      acceptedScratchStore, liveScratchBankOh, 0.U)
    // 此元数据仅在 storeScratchWriteOhR 有效时可观察。让它在数据/地址副本旁自由运行，
    // 使 cacheAcceptOk 不再驱动第二个覆盖全部存储体的使能逻辑锥；在接受边沿，
    // 它会捕获与写令牌相同的 wstrb 和存储体。
    storeScratchFullByBankR := Mux(
      io.cpu.wstrb.andR, liveScratchBankOh, 0.U)
    // 独热写令牌是这些载荷副本唯一的限定条件。自由运行的样本会保留精确的已接受写入值，
    // 同时从每个存储体本地数据触发器中移除缓存状态和存储体译码。
    for (b <- 0 until scratchBanks) {
      storeScratchDataByBankR(b) := io.cpu.wdata
    }
  } else {
    storeScratchWriteR := false.B
    storeScratchWriteOhR := 0.U
    storeScratchFullByBankR := 0.U
  }
  when(accept) {
    s1LineHitR := Mux(
      io.specUsePrepared,
      preparedLineHitR,
      lookupLineHit)
    if (effectiveMirrorScratchWords > 0) {
      val scratchWord =
        io.cpu.addr(log2Ceil(effectiveMirrorScratchWords) + 1, 2)
      val scratchBank =
        (scratchWord >> log2Ceil(scratchBankWords)).asUInt
      s1ScratchWindowR :=
        ScratchWindow.contains(io.cpu.addr, effectiveMirrorScratchWords)
      s1ScratchBankOhR := UIntToOH(scratchBank, scratchBanks)
    } else {
      s1ScratchWindowR := false.B
      s1ScratchBankOhR := 0.U
    }
  }
  // 只要可缓存 s1 槽位能够接受，载荷触发器即可采样。若实际上没有可缓存请求，
  // 则 s1 要么已经无效，要么当前操作正在此边沿完成，因此推测样本不可观察。
  // 真实接受仍会采样相同的实时载荷。使 req/cacheable 不进入这些使能，可在 s1 载荷寄存器
  // 之前切断 CPU 请求/地址逻辑锥；有效性和 RAM 读取对齐仍仅由上方 accept/s1First 限定。
  when(cacheAcceptOk) {
    s1Addr := io.cpu.addr
    s1Wr := io.cpu.wr
    s1Wdata := io.cpu.wdata
    s1Size := io.cpu.size
    s1Signed := io.cpu.rdSigned
  }

  if (effectiveMirrorScratchWords > 0) {
    val expectedScratchWrite =
      s1First && s1Valid && s1Wr && s1ScratchWindowR
    assert(storeScratchWriteR === expectedScratchWrite,
      "the accept-derived Scratch mirror pulse must match the first s1 cycle")
    assert(storeScratchWriteR === storeScratchWriteOhR.orR,
      "the scalar and bank-local Scratch mirror pulses must agree")
    assert(PopCount(storeScratchWriteOhR) <= 1.U,
      "a DCache store may issue at most one bank-local Scratch command")
    when(storeScratchWriteOhR.orR) {
      assert(storeScratchWriteOhR === s1ScratchBankOhR,
        "the bank-local Scratch command must retain the accepted store bank")
      for (b <- 0 until scratchBanks) {
        when(storeScratchWriteOhR(b)) {
          assert(storeScratchAddressStage.io.out.withinByBank(b) ===
            s1Addr(log2Ceil(scratchBankWords) + 1, 2),
            "the bank-local Scratch command must retain the accepted offset")
          assert(storeScratchDataByBankR(b) === s1Wdata,
            "the bank-local Scratch command must retain the accepted data")
          assert(storeScratchFullByBankR(b) === s1Wstrb.andR,
            "the bank-local Scratch command must retain full-word validity")
        }
      }
    }
  } else {
    assert(!storeScratchWriteR && !storeScratchWriteOhR.orR,
      "a disabled Scratch mirror must never issue a write command")
  }

  io.registeredDataOk := loadDoneReg || passDoneReg
  io.cpu.dataOk := io.registeredDataOk || s1StoreDone
  val cachedLoadData = Mux(loadHitDoneReg, hitDataReg, fillDataReg)
  io.cpu.rdata := Mux(passDoneReg, passDataReg, cachedLoadData)
}
