package mycpu

import chisel3._
import chisel3.util._

// ThinpadCore：面向 Thinpad 平台，集成 Core、Bus、两个 SramCtrl 和 Uart16550。
// 三态缓冲器及 UART 位级引擎（async.v）位于 Verilog 顶层 thinpad_top.v；
// 本模块提供寄存后的引脚级 RAM 信号和引擎握手。
// 当前源码候选将 BaseRAM 设为 RW3/WP2、ExtRAM 设为 RW2/WP2，并在
// ScratchPad 中镜像 ExtRAM
// 低 1.25 MiB，使用 10 个 BRAM bank。生产配置不实例化分段 LUTRAM：官方默认
// 布局中，即使一个 32Kx32 bank 也会因地址高扇出恶化到 WNS -1.902 ns。
// 低 0.25 MiB 为平台预装保留逐字有效位；更高的数据专用
// 存储体只有在完成一次完整顺序初始化后才可读取。BaseRAM RW3 和 ExtRAM
// RW2 分别为实板异步 SRAM 读取保留四个和三个完整访问周期。
// 新实现的比特流仍必须通过 C1 和当前全部四项性能测试。Vivado 的 WNS 不会建模
// FPGA 引脚 → 异步 SRAM → FPGA 引脚的完整往返路径。scratchWords 指定 ExtRAM
// 低地址前缀对应的 BRAM 存储区，设为零则省略 ScratchPad。其他配置必须有意修改
// ThinpadConfig 源码；当前 Elaborate 入口始终使用这些默认值。
final case class ThinpadConfig(
    baseSramReadWait: Int = 3,
    extSramReadWait: Int = 2,
    baseSramWritePulse: Int = 2,
    extSramWritePulse: Int = 2,
    scratchWords: Int = 0,
    scratchBlockRamWords: Int = 0,
    scratchPerWordValidWords: Int = 0x10000,
    scratchBankWords: Int = 32768) {
  require(baseSramReadWait >= 0 && extSramReadWait >= 0)
  require(baseSramWritePulse >= 1 && extSramWritePulse >= 1)
  require(scratchWords >= 0 && scratchWords % 0x4000 == 0,
    "scratchWords must be zero or a 64KB-aligned word count")
  require(scratchWords == 0 || scratchPerWordValidWords > 0,
    "an enabled ScratchPad must retain a low precise-validity region")
  require(scratchWords == 0 || scratchPerWordValidWords % 0x4000 == 0,
    "scratchPerWordValidWords must be 64KB-aligned")
  require(scratchBlockRamWords >= 0 &&
    scratchBlockRamWords % scratchBankWords == 0,
    "scratchBlockRamWords must select complete low-address banks")
  require(scratchWords == 0 ||
    scratchBlockRamWords >= scratchPerWordValidWords,
    "the precise-validity prefix must remain in block RAM")
  require(scratchBankWords >= 2 &&
    (scratchBankWords & (scratchBankWords - 1)) == 0,
    "scratchBankWords must be a power of two of at least two words")
}

// 生成阶段会把这一恒等边界替换为一个保留的 LUT1。它不改变复位周期，只让
// 全局同步复位先到达 Scratch 区域内的单一物理缓冲，再驱动本地状态。
private class ScratchResetBuffer extends RawModule {
  val io = IO(new Bundle {
    val in = Input(Bool())
    val out = Output(Bool())
  })

  io.out := io.in
}

class ThinpadCore(config: ThinpadConfig = ThinpadConfig()) extends RawModule {
  override def desiredName: String = "thinpad_core"

  private val scratchPreciseWords =
    if (config.scratchWords > 0)
      math.min(config.scratchWords, config.scratchPerWordValidWords)
    else 0
  private val scratchGeometry = ScratchGeometry(
    config.scratchWords, scratchPreciseWords, config.scratchBankWords)
  // 小型测试配置可只覆盖默认 BRAM 边界的一部分；这种情况表示整个
  // Scratch 均使用 BRAM，并以 ScratchPad 的默认哨兵值表达，避免将
  // 一个不完整的最后 bank 误解为显式 BRAM/LUTRAM 分界。
  private val scratchBlockRamBoundary =
    if (config.scratchBlockRamWords >= config.scratchWords) Int.MaxValue
    else config.scratchBlockRamWords

  val clk = IO(Input(Clock()))            // 时钟输入
  val resetn = IO(Input(Bool()))          // 复位输入，低有效

  // BaseRAM 引脚
  val base_ram_addr = IO(Output(UInt(20.W)))   // BaseRAM 地址（字地址）
  val base_ram_dout = IO(Output(UInt(32.W)))   // BaseRAM 写数据输出
  val base_ram_din = IO(Input(UInt(32.W)))     // BaseRAM 读数据输入
  val base_ram_data_oe = IO(Output(Bool()))    // BaseRAM 数据总线输出使能
  val base_ram_ce_n = IO(Output(Bool()))       // BaseRAM 片选，低有效
  val base_ram_oe_n = IO(Output(Bool()))       // BaseRAM 输出使能，低有效
  val base_ram_we_n = IO(Output(Bool()))       // BaseRAM 写使能，低有效
  val base_ram_be_n = IO(Output(UInt(4.W)))    // BaseRAM 字节使能，低有效

  // ExtRAM 引脚
  val ext_ram_addr = IO(Output(UInt(20.W)))    // ExtRAM 地址（字地址）
  val ext_ram_dout = IO(Output(UInt(32.W)))    // ExtRAM 写数据输出
  val ext_ram_din = IO(Input(UInt(32.W)))      // ExtRAM 读数据输入
  val ext_ram_data_oe = IO(Output(Bool()))     // ExtRAM 数据总线输出使能
  val ext_ram_ce_n = IO(Output(Bool()))        // ExtRAM 片选，低有效
  val ext_ram_oe_n = IO(Output(Bool()))        // ExtRAM 输出使能，低有效
  val ext_ram_we_n = IO(Output(Bool()))        // ExtRAM 写使能，低有效
  val ext_ram_be_n = IO(Output(UInt(4.W)))     // ExtRAM 字节使能，低有效

  // UART 引擎握手
  val uart_tx_start = IO(Output(Bool()))       // 发送启动（触发 TX 引擎）
  val uart_tx_data = IO(Output(UInt(8.W)))     // 发送字节数据
  val uart_tx_busy = IO(Input(Bool()))         // 发送忙标志（TX 引擎输入）
  val uart_rx_ready = IO(Input(Bool()))        // 接收就绪脉冲（RX 引擎，数据有效）
  val uart_rx_clear = IO(Output(Bool()))       // 接收清除（清 RX 引擎就绪标志）
  val uart_rx_data = IO(Input(UInt(8.W)))      // 接收字节数据

  // 调试（板级启动验证）
  val debug_wb_pc = IO(Output(UInt(32.W)))     // 调试：写回级 PC

  val reset = !resetn
  // thinpad_top 已在当前时钟域通过两级触发器同步释放复位。Chisel 复位应保持同步；
  // 若把已同步信号重新转换为数千个异步 CLR 引脚，会产生布局布线延迟超过一个
  // 高频周期的恢复路径，使不同流水线/缓存触发器在不同边沿退出复位。Bool 复位
  // 让生成的 FDRE 使用常规同步复位时序，并消除该启动风险。
  withClockAndReset(clk, reset) {
    val core = Module(new Core(scratchGeometry))
    val icache = Module(new ICache)
    val bus = Module(new Bus)
    val baseCtrl = Module(new SramCtrl(chainReads = true,
      readWait = config.baseSramReadWait, chainWrites = true,
      writePulse = config.baseSramWritePulse))
    val extCtrl = Module(new SramCtrl(chainReads = true,
      readWait = config.extSramReadWait, chainWrites = true,
      writePulse = config.extSramWritePulse))
    val uart = Module(new Uart16550)

    // 只有具备精确有效位的前缀可安全使用两个额外写缓冲槽：以后从该前缀进行的
    // 每次加载都保证观察到同边沿镜像。数据专用扩展区仍需完整镜像译码，但在初始化
    // 前可能回退到物理 ExtRAM，因此其写入仍遵循普通双槽有序规则。
    val dcache = Module(new DCache(
      deepScratchWords =
        scratchPreciseWords,
      scratchBankWords = config.scratchBankWords,
      usePreparedFallback = config.scratchWords > 0,
      mirrorScratchWords = config.scratchWords))
    // Supervisor 只使用三种索引维护操作：0x00 失效 ICache，0x01 失效
    // DCache，0x09 写回并失效 DCache。DCache 为写直达结构，没有脏行；0x09
    // 先等待写缓冲排空，再执行与 0x01 相同的索引失效。未知操作码按无操作完成，
    // 避免软件探测时永久阻塞流水线。
    // 缓存维护请求先进入本地寄存槽，再驱动两个缓存的 RAM 写端口；缓存实际完成后
    // 再用独立的完成令牌确认 Core。若直接连接 Decoupled，EXE 的驻留控制会跨过
    // 操作码译码和 ICache 写仲裁，直达分布式 Tag RAM 的 WE，形成跨模块长路径。
    val cacheOpPending = RegInit(false.B)
    val cacheOpComplete = RegInit(false.B)
    val cacheOpPayload = Reg(new CacheOpData)
    when(!cacheOpPending && !cacheOpComplete && core.io.cacheOp.valid) {
      cacheOpPending := true.B
      cacheOpPayload := core.io.cacheOp.bits
    }
    val cacheOpCode = cacheOpPayload.code
    val cacheOpI = cacheOpCode === "h00".U
    val cacheOpD = cacheOpCode === "h01".U || cacheOpCode === "h09".U
    icache.io.cacheOp.valid := cacheOpPending && cacheOpI
    icache.io.cacheOp.bits := cacheOpPayload
    dcache.io.cacheOp.valid := cacheOpPending && cacheOpD
    dcache.io.cacheOp.bits := cacheOpPayload
    val cacheOpTargetReady = Mux(cacheOpI, icache.io.cacheOp.ready,
      Mux(cacheOpD, dcache.io.cacheOp.ready, true.B))
    when(cacheOpPending && cacheOpTargetReady) {
      cacheOpPending := false.B
      cacheOpComplete := true.B
    }
    core.io.cacheOp.ready := cacheOpComplete
    when(core.io.cacheOp.fire) {
      cacheOpComplete := false.B
    }
    assert(!(icache.io.cacheOp.fire && dcache.io.cacheOp.fire),
      "a cache maintenance request may target only one cache")
    // SramReqSlice 会在 preview 捕获和消费两处屏蔽 BaseRAM 写提交，使旁路的快速
    // 命中逻辑锥可省略实时写反馈项，同时仍能抑制陈旧数据。
    val baseStream = Module(new BaseStreamBuffer(previewCancelExternal = true))
    val iReadArb = Module(new SramLikeReadArbiter(
      delayLowPriorityAck = true,
      prePresentSameTarget = true))
    // 完整数据请求载荷在到达缓存、ScratchPad、总线或外设前先寄存。原实时路径从
    // WB 转发比较开始，穿过 EXE AGU，再经过 DCache 推测发起与目标控制；高频下
    // 它同时主导建立时间和超频稳定性。该切片根据寄存状态确认 Core，请求地址流水
    // 增加一周期，但不改变顺序或下游 SramLike 协议。
    // CPU 数据流单一且有序，保证 BaseRAM 提交可以阻止同边沿 preview 捕获，却不能
    // 使较早的有效 preview 令牌失效。因此从驻留命中逻辑锥中省略其组合屏蔽项；
    // SramReqSlice 仍保留顺序取消并检查该不变量。
    val dataReq = Module(new SramReqSlice(
      maskPreviewCancelOutput = false,
      maskEarlyPendingResponses = false,
      scratchGeometry = scratchGeometry,
      deriveCacheableFromAddress = true,
      allowPreviewReadReplacement = true,
      translateAddress = true))
    icache.io.cpu <> core.io.instPort
    iReadArb.io.hi <> icache.io.mem
    iReadArb.io.lo <> baseStream.io.mem
    bus.io.iPort <> iReadArb.io.out
    dataReq.io.up <> core.io.dataPort
    dataReq.io.addressMode := core.io.addressMode
    dataReq.io.downStoreDone := dcache.io.storeCommit.valid
    val dp = dataReq.io.down
    val readDataAddr = dataReq.io.readDataAddr
    dcache.io.specNormalAddr := dataReq.io.normalSpecAddr
    dcache.io.specNormalLookupAddr := dataReq.io.normalLookupAddr
    dcache.io.specPrepareValid := false.B
    dcache.io.specPrepareAddr := 0.U
    dcache.io.specUsePrepared := false.B
    // 对最后一个 64 KiB 偏移块禁用推测写完成。earlyStoreDone 还会独立要求捕获
    // 载荷可缓存，因此省略冗余高页比较只会保守地对 BaseRAM 最后一个块禁用同一
    // 优化，不会让 MMIO 或其他页写入符合条件；同时可避免实时 AGU 高位进位链进入
    // 请求切片分类寄存器。
    val liveTopBlock = dataReq.io.up.addr(21, 16).andR
    dataReq.io.earlyStoreEligible := !liveTopBlock
    core.io.dataReplaceReady := dataReq.io.replaceReady
    core.io.dataPreviewReadReplaceReady :=
      dataReq.io.previewReadReplaceReady
    dataReq.io.replaceWdataFromRead :=
      core.io.dataReplaceWdataFromRead
    dataReq.io.previewNormalReq := core.io.dataNormalReq
    // scratchWords=0 时 Scratch preview 为可选关闭；下方实例化的存储区会以实时
    // 上游查询覆盖这些默认值。
    dataReq.io.previewIn.valid := false.B
    dataReq.io.previewIn.slot := false.B
    dataReq.io.previewEligible := false.B
    dataReq.io.previewCancel := false.B
    // 所有写入（包括 Scratch 窗口写入）仍经过 DCache。只有这组寄存状态子集可触发
    // 请求切片提前完成；cacheable=false 的 UART/MMIO 永不符合条件。
    dataReq.io.earlyStoreReady := dcache.io.cacheReadyFast
    // 在等待 DCache 接收之前，从请求切片的寄存载荷启动前瞻。原实时上游观察会把
    // ScratchPad 命中、MEM 转发、下一 AGU 以及流缓冲区标签/牺牲项逻辑连接成一条
    // 20 级路径。该边界损失一个预取提前周期，但实测 RW4 填充余量仍超过一整行，
    // 且不改变体系结构请求时序。
    // 该旁路仅服务 STREAM 的 3 MiB 源窗口。监控程序/GOT 区域（Base 偏移低于
    // 1 MiB）继续走普通 DCache 路径，可避免 Supervisor 数据加载启动推测 BaseRAM
    // 填充并与自身取指竞争。21:0 位为 SRAM 内偏移，因此 21:20 位界定此范围。
    def inStreamSource(a: UInt): Bool = a(21, 20).orR
    val presentedBaseWord0 = dp.req && !dp.wr && dp.size === 2.U &&
      dp.addr(3, 0) === 0.U && dp.cacheable &&
      dataReq.io.fastPathIdentity &&
      BusTarget.decode(dp.addr) === BusTarget.base && inStreamSource(dp.addr)
    baseStream.io.triggerValid := presentedBaseWord0
    baseStream.io.triggerAddr := dp.addr

    // Supervisor 启动不会访问 STREAM 的 BaseRAM 源窗口。在首个已寄存源缓存行请求
    // 出现前，完全屏蔽实时上游 AGU；否则即使仍在启动，乘法/地址进位链也会到达
    // 预取查询和牺牲项控制。STREAM 首字仍走普通 DCache 路径并启动相同的下一行
    // 填充，因此性能测试稳态行为不变。
    val streamMode = RegInit(false.B)
    when(presentedBaseWord0) { streamMode := true.B }

    // 在切片捕获载荷的同时，并行解析两个驻留 BaseStream 标签。随后由一位所选槽位
    // 令牌从寄存器控制 DCache，在不增加请求或响应周期的前提下切断
    // dp.addr → 标签比较 → DCache/总线控制路径。
    val stableLookup = core.io.baseStreamLookup
    val stableLookupTranslation =
      AddressTranslation(stableLookup.addr, core.io.addressMode)
    val stableLookupIdentity = stableLookupTranslation.matched &&
      stableLookupTranslation.cacheable &&
      stableLookupTranslation.paddr === stableLookup.addr
    val stableBaseWordRead = streamMode && stableLookup.valid &&
      stableLookup.addr(1, 0) === 0.U &&
      stableLookupIdentity &&
      BusTarget.decode(stableLookup.addr) === BusTarget.base &&
      inStreamSource(stableLookup.addr)
    baseStream.io.lookupAddr := Mux(streamMode, stableLookup.addr, 0.U)
    baseStream.io.lookupEligible := stableBaseWordRead
    // 复用 SramReqSlice 中闲置的 ScratchPreview 令牌寄存器；下方特意禁用生产
    // Scratch 前瞻，因此不需要第二组令牌状态或下游选择器。
    dataReq.io.previewIn := baseStream.io.lookup
    dataReq.io.previewEligible := stableBaseWordRead
    when(dataReq.io.up.req && stableBaseWordRead) {
      assert(dataReq.io.up.addr === stableLookup.addr,
        "BaseStream preview address must match the accepted request")
      assert(!dataReq.io.up.wr && dataReq.io.up.size === 2.U &&
        dataReq.io.up.cacheable && core.io.dataNormalReq &&
          !core.io.dataPreissue,
        "BaseStream preview must describe a normal cacheable word load")
    }
    val baseStoreCommit = dcache.io.storeCommit.valid &&
      BusTarget.decode(dcache.io.storeCommit.addr) === BusTarget.base
    dataReq.io.previewCancel := baseStoreCommit
    baseStream.io.preview := dataReq.io.previewOut

    // 完整驻留行在一个下游周期内响应对齐 BaseRAM 字。所有未命中和非字访问仍保留
    // 原 DCache 路径，因此该旁路不会延迟体系结构按需访问。
    val baseWordRead = !dp.wr && dp.size === 2.U &&
      dp.addr(1, 0) === 0.U && dp.cacheable &&
      dataReq.io.fastPathIdentity &&
      BusTarget.decode(dp.addr) === BusTarget.base
    val streamBaseWordRead = baseWordRead && inStreamSource(dp.addr)
    // 已捕获 preview 令牌只可能对应匹配的排队 BaseRAM 流字请求。快速从端由该本地
    // 寄存状态驱动，不在 dataOk 路径上重新译码 dp.addr；这样可移除请求地址 →
    // MEM/EXE 完成反馈环路。
    baseStream.io.cpu.req := dataReq.io.previewOut.valid
    baseStream.io.cpu.wr := false.B
    baseStream.io.cpu.addr := readDataAddr
    baseStream.io.cpu.size := dp.size
    baseStream.io.cpu.rdSigned := dp.rdSigned
    baseStream.io.cpu.wdata := 0.U
    baseStream.io.cpu.wstrb := 0.U
    baseStream.io.cpu.cacheable := dp.cacheable
    baseStream.io.cpuIsBase := streamBaseWordRead
    val streamHit = baseStream.io.hit

    baseStream.io.storeCommit := dcache.io.storeCommit
    baseStream.io.storeBufferEmpty := dcache.io.sbEmpty
    if (config.scratchWords > 0) {
        // ScratchPad 采用写直通/读填充：驻留窗口读取使用 BRAM；无效字节/字通过
        // DCache 回退到物理 ExtRAM，再安装返回的完整字。所有写入保留已有
        // DCache/写缓冲/SRAM 路径，并精确镜像对应字节通道。因此评测端物理预装
        //（新 MATRIX 流程）和物理回读（未改变的 lab1 流程）均保持权威。
        //
        // 窗口译码与缓存标签一致：ExtRAM 窗口第 22 位置位，目标内偏移位于 21:0。
        // 窗口顶端按 64 KiB 对齐，因此范围检查只需比较 addr(21,16) 与生成的
        // scratchBlocks 常量，任意受支持容量均只需少量 LUT。只有窗口读取使用经过
        // 选择的 addrOk；写入逐位保持 DCache 握手。
        //
        // 镜像由 DCache 寄存驱动的写提交载荷控制，因此实时 toScratch/addrOk 逻辑锥
        // 不会到达高扇出 BRAM 写端口。一致性余量：写入 dataOk 和镜像提交均发生在
        // T+1；预先发起的不同字加载可在该边沿消费，同字加载则继续阻塞到镜像可见。
        // 顶层复位已经同步到 cpu_clk，但直接驱动整个 ScratchPad 会形成跨越十个
        // bank 的高扇出同步复位网。这个生成时保留的组合缓冲不改变断言/释放边沿，
        // 只把跨模块根网与存储体区域内的本地复位扇出分开。
        val scratchResetBuffer = Module(new ScratchResetBuffer)
        scratchResetBuffer.io.in := reset
        val scratch = withReset(scratchResetBuffer.io.out) {
          Module(new ScratchPad(config.scratchWords,
            bankWords = config.scratchBankWords,
            blockRamWords = scratchBlockRamBoundary,
            perWordValidWords = scratchPreciseWords,
            usePredecodedMirrorBank = true,
            usePredecodedReadCommand = true,
            useBankLocalAddressSelect = true))
        }
        val scratchOnline = scratch.io.initialized
        // 短暂复位清理期间保持整个数据端口，避免写入与稍后的有效位清除竞争；
        // 初始化后只增加一个本地寄存条件，取指仍继续进行。
        dataReq.io.earlyStoreReady := dcache.io.cacheReadyFast && scratchOnline
        val requestScratchMeta = dataReq.io.scratchMeta
        when(dp.req && dataReq.io.residentRead) {
          val referenceWord =
            dp.addr(scratchGeometry.wordBits + 1, 2)
          val referenceWindow =
            ScratchWindow.contains(dp.addr, config.scratchWords)
          val referencePrecise =
            ScratchWindow.contains(dp.addr, scratchPreciseWords)
          val referenceBank = if (scratchGeometry.nBanks > 1)
            (referenceWord >> scratchGeometry.withinBits).asUInt else 0.U
          val referenceBankOh = Mux(referenceWindow,
            UIntToOH(referenceBank, scratchGeometry.nBanks), 0.U)
          assert(requestScratchMeta.word === referenceWord &&
            requestScratchMeta.inWindow === referenceWindow &&
            requestScratchMeta.inPrecise === referencePrecise &&
            requestScratchMeta.bankOh === referenceBankOh,
            "the sliced Scratch metadata must stay aligned with dp.addr")
          when(referenceWindow) {
            for (b <- 0 until scratchGeometry.nBanks) {
              when(referenceBankOh(b)) {
                assert(requestScratchMeta.withinByBank(b) ===
                  referenceWord(scratchGeometry.withinBits - 1, 0),
                  "the sliced bank-local address must match dp.addr")
              }
            }
          }
        }
        // 高位数据专用存储体尚无完整初始化证明时，其权威副本位于物理 ExtRAM。
        // 这些读取直接经过 DCache；该区域写入只使用两个冒险可见槽位，因此不会
        // 越过尚未提交的写入。
        val scratchReadable = if (
          scratchPreciseWords < config.scratchWords
        ) requestScratchMeta.inPrecise ||
          (requestScratchMeta.inWindow && scratch.io.extensionReadable)
        else requestScratchMeta.inWindow
        val scratchRead = dataReq.io.residentRead && scratchReadable
        val probeScratchMeta = core.io.dataScratchProbeMeta
        val probeScratchReadable = if (
          scratchPreciseWords < config.scratchWords
        ) probeScratchMeta.inPrecise ||
          (probeScratchMeta.inWindow && scratch.io.extensionReadable)
        else probeScratchMeta.inWindow
        // 镜像使用 DCache 真实接收请求时捕获的完整存储体局部命令。它在该写入首个
        // s1 周期执行：通常正好是入队边沿；缓冲区已满时，则在 s1 仍阻塞所有后继
        // 请求期间安全地提前于入队执行。两种情况下全局 StoreCommit 载荷均保持稳定，
        // 仅用于标签/证明记录；队列满判定不会到达 RAM。
        val storeEvt = dcache.io.storeCommit
        scratch.io.mir.en := dcache.io.storeScratchWrite
        scratch.io.mir.addr := storeEvt.addr
        scratch.io.mir.wdata := storeEvt.wdata
        scratch.io.mir.wstrb := storeEvt.wstrb
        scratch.io.mir.bankOh := dcache.io.storeScratchWriteOh
        scratch.io.mir.withinByBank :=
          dcache.io.storeScratchWithinByBank
        scratch.io.mir.dataByBank := dcache.io.storeScratchDataByBank
        scratch.io.mir.fullByBank := dcache.io.storeScratchFullByBank
        // BRAM 探测与体系结构提交相互独立。探测地址由常驻 EXE 状态生成，是无需进位的
        // 0x1c400000|offset；只要对应存储体可用即可无害读取。只有匹配的真实
        // dataPreissue 才会认领该原始字。这样可使完整加法、addrOk/ready 链和替换
        // 顺序逻辑远离全部 354 个 BRAM 地址/使能引脚。
        scratch.io.lookupAddr := core.io.dataScratchProbeAddr
        scratch.io.cpuMeta := requestScratchMeta
        scratch.io.cpuAddressSelect := dataReq.io.residentRead
        scratch.io.cpuAddressSelectByBank := dataReq.io.residentReadByBank
        scratch.io.earlyMeta := probeScratchMeta
        scratch.io.preview.valid := false.B
        scratch.io.preview.slot := false.B
        scratch.io.earlyReq := core.io.dataScratchProbe &&
          probeScratchReadable && !dataReq.io.residentRead
        scratch.io.earlyCommit := core.io.dataPreissue
        when(scratch.io.earlyReq && scratch.io.earlyReady &&
          core.io.dataPreissue) {
          assert(core.io.dataPort.addr === core.io.dataScratchProbeAddr,
            "a committed carry-free probe must equal the preissued address")
        }
        // 存储区 CPU 端口只服务读取（wr 固定为低）：其 dataOk 仅对窗口读取产生脉冲，
        // 因此响应合并无需在途所有者寄存器。根据单笔在途协议，两个从端的 dataOk
        // 互斥，可直接相或；存储区自身的寄存 dataOk 选择 rdata。原所有者选择器
        // inflightScratch 位于布局布线后最差路径起点（21 级 dataOk → ready 级联）；
        // 当前形式使级联起点仍像加入 Scratch 前一样由寄存器驱动。
        // 复位清理将 dp.addrOk 保持为低时，BaseStream 命中不得自行接收。
        baseStream.io.cpu.req := dataReq.io.previewOut.valid && scratchOnline
        scratch.io.cpu.req := dp.req && scratchRead && scratchOnline
        scratch.io.cpu.wr := false.B
        scratch.io.cpu.size := dp.size
        scratch.io.cpu.rdSigned := dp.rdSigned
        scratch.io.cpu.wstrb := 0.U
        scratch.io.cpu.addr := readDataAddr
        scratch.io.cpu.wdata := 0.U
        scratch.io.cpu.cacheable := dp.cacheable
        when(scratch.io.earlyReq) {
          assert(!scratch.io.cpu.req,
            "an early probe and a resident Scratch read must be exclusive")
        }
        when(scratch.io.cpu.req) {
          assert(dataReq.io.residentRead,
            "a Scratch CPU request must belong to the resident read payload")
        }
        // Scratch 接收原地址阶段后即拥有该未命中。其回退载荷由寄存器提供，并在
        // DCache 接收前保持优先级；Core 不可能同时存在另一笔数据事务。
        val fallbackReq = scratch.io.fallback.req
        dcache.io.specPrepareValid := scratch.io.fallbackPrepareValid
        dcache.io.specPrepareAddr := scratch.io.fallbackPrepareAddr
        dcache.io.specUsePrepared := fallbackReq
        val normalDcacheReq = dp.req && !scratchRead && !streamHit &&
          scratchOnline
        dcache.io.cpu.req := fallbackReq || normalDcacheReq
        dcache.io.cpu.wr := Mux(fallbackReq, scratch.io.fallback.wr, dp.wr)
        dcache.io.cpu.size := Mux(fallbackReq, scratch.io.fallback.size, dp.size)
        dcache.io.cpu.rdSigned := Mux(fallbackReq,
          scratch.io.fallback.rdSigned, dp.rdSigned)
        dcache.io.cpu.wstrb := Mux(fallbackReq,
          scratch.io.fallback.wstrb, dp.wstrb)
        dcache.io.cpu.addr := Mux(fallbackReq, scratch.io.fallback.addr, dp.addr)
        dcache.io.cpu.wdata := Mux(fallbackReq,
          scratch.io.fallback.wdata, dp.wdata)
        dcache.io.cpu.cacheable := Mux(fallbackReq,
          scratch.io.fallback.cacheable, dp.cacheable)
        scratch.io.fallback.addrOk := dcache.io.cpu.addrOk && fallbackReq
        // 跟踪哪笔已接收 DCache 请求属于 Scratch。完成所有权现在来自一个本地寄存器，
        // 而不是由宽 fallbackBusy 归约经 MEM/EXE ready 反馈。
        val fallbackOwnerR = RegInit(false.B)
        val fallbackAccept = fallbackReq && dcache.io.cpu.addrOk
        when(dcache.io.registeredDataOk && fallbackOwnerR) {
          fallbackOwnerR := false.B
        }.elsewhen(fallbackAccept) {
          fallbackOwnerR := true.B
        }
        when(fallbackAccept) {
          assert(!fallbackOwnerR,
            "Scratch may not accept a second fallback while one is owned")
        }
        val fallbackDone = dcache.io.registeredDataOk && fallbackOwnerR
        scratch.io.fallback.dataOk := fallbackDone
        scratch.io.fallback.rdata := dcache.io.cpu.rdata

        dp.addrOk := scratchOnline && Mux(scratchRead,
          scratch.io.cpu.addrOk,
          Mux(streamHit, baseStream.io.cpu.addrOk, dcache.io.cpu.addrOk))
        // 为 Scratch 填充提供数据的 DCache 完成信号由 ScratchPad 消费，并在下一周期
        // 作为其寄存响应重新出现。
        val normalDcacheDone = dcache.io.registeredDataOk && !fallbackOwnerR
        dp.dataOk := scratch.io.cpu.dataOk || baseStream.io.cpu.dataOk ||
          normalDcacheDone
        dp.rdata := Mux(scratch.io.cpu.dataOk, scratch.io.cpu.rdata,
          Mux(baseStream.io.cpu.dataOk, baseStream.io.cpu.rdata,
            dcache.io.cpu.rdata))
        assert(PopCount(Cat(scratch.io.cpu.dataOk,
          baseStream.io.cpu.dataOk, normalDcacheDone)) <= 1.U,
          "multiple data-side slaves completed one sliced request")
    } else {
      dcache.io.cpu.req := dp.req && !streamHit
      dcache.io.cpu.wr := dp.wr
      dcache.io.cpu.size := dp.size
      dcache.io.cpu.rdSigned := dp.rdSigned
      dcache.io.cpu.wstrb := dp.wstrb
      dcache.io.cpu.addr := dp.addr
      dcache.io.cpu.wdata := dp.wdata
      dcache.io.cpu.cacheable := dp.cacheable
      dp.addrOk := Mux(streamHit, baseStream.io.cpu.addrOk, dcache.io.cpu.addrOk)
      dp.dataOk := baseStream.io.cpu.dataOk || dcache.io.registeredDataOk
      dp.rdata := Mux(baseStream.io.cpu.dataOk, baseStream.io.cpu.rdata,
        dcache.io.cpu.rdata)
      assert(PopCount(Cat(baseStream.io.cpu.dataOk,
          dcache.io.registeredDataOk)) <= 1.U,
        "stream buffer and DCache completed one sliced request")
    }
    // 非驻留 BaseRAM 按需请求一旦呈现，其切片载荷在 DCache 接收前不可撤销。
    // 当前节拍完成后放弃该行冗余的在途填充；若等待 DCache.addrOk，只会把缓存状态
    // 反馈进可选预取控制器。
    baseStream.io.fallbackValid :=
      dp.req && streamBaseWordRead && !streamHit
    baseStream.io.fallbackAddr := dp.addr
    when(baseStream.io.fallbackValid) {
      assert(dp.req && !dp.wr && streamBaseWordRead && !streamHit,
        "a BaseStream fallback cancellation must be a held BaseRAM word demand")
    }
    bus.io.dPort <> dcache.io.mem
    bus.io.dNormalAddr := dcache.io.memNormalAddr
    bus.io.dSpecUse := dcache.io.memSpecUse
    bus.io.dSpecAddr := dcache.io.memSpecAddr
    // 侦听数据侧每次写入，使自修改代码（BOOT 重定位、监控程序 A 命令）不会读取
    // 陈旧缓存行。提前项仅来自 EXE 寄存控制状态：它在非直通请求切片暴露新写入前
    // 一个周期捕获意图，且不会把转发数据或 AGU 地址带入 ICache。已捕获请求等待
    // 真实地址握手期间，下游项持续保持意图；精确的已接收地址仍会经过 ICache
    // 显式侦听寄存边界。
    icache.io.storeIntent := core.io.storePresent || (dp.req && dp.wr)
    icache.io.snoopValid := dp.req && dp.wr && dp.addrOk
    icache.io.snoopAddr := dp.addr
    // 衔接切片级提前完成与 DCache 随后 storeCommit/写缓冲更新之间的寄存间隔。
    // 完成边沿本身由 storeIntent 和上方已接收地址侦听覆盖；被吞掉的响应清除此项时，
    // sbEmpty 会在同一边沿变化，因此中间不会有任何重新填充观察到陈旧 SRAM。
    icache.io.fillHold := !dcache.io.sbEmpty || dataReq.io.earlyStorePending
    baseCtrl.io.bus <> bus.io.baseRam
    extCtrl.io.bus <> bus.io.extRam
    uart.io.bus <> bus.io.uart

    base_ram_addr := baseCtrl.io.ramAddr
    base_ram_dout := baseCtrl.io.ramDout
    baseCtrl.io.ramDin := base_ram_din
    base_ram_data_oe := baseCtrl.io.ramDataOe
    base_ram_ce_n := baseCtrl.io.ramCeN
    base_ram_oe_n := baseCtrl.io.ramOeN
    base_ram_we_n := baseCtrl.io.ramWeN
    base_ram_be_n := baseCtrl.io.ramBeN

    ext_ram_addr := extCtrl.io.ramAddr
    ext_ram_dout := extCtrl.io.ramDout
    extCtrl.io.ramDin := ext_ram_din
    ext_ram_data_oe := extCtrl.io.ramDataOe
    ext_ram_ce_n := extCtrl.io.ramCeN
    ext_ram_oe_n := extCtrl.io.ramOeN
    ext_ram_we_n := extCtrl.io.ramWeN
    ext_ram_be_n := extCtrl.io.ramBeN

    uart_tx_start := uart.io.txStart
    uart_tx_data := uart.io.txData
    uart.io.txBusy := uart_tx_busy
    uart.io.rxReady := uart_rx_ready
    uart_rx_clear := uart.io.rxClear
    uart.io.rxData := uart_rx_data

    debug_wb_pc := core.io.debugWbPc
  }
}
