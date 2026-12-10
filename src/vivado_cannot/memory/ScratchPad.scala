package mycpu

import chisel3._
import chisel3.util._

// 随一个 SramReqSlice 载荷携带的寄存器令牌。查询副本是组合逻辑，消费副本则已
// 越过切片的上游接受边沿。只有驻留槽编号越过该边界；消费时，数据字本身从该槽的
// 数据寄存器中读取。
class ScratchPreview extends Bundle {
  val valid = Bool()
  val slot = Bool()
}

// 请求切片、EXE 的无进位探测和物理 ScratchPad 共享的构造期几何参数。禁用时仍保留
// 一个虚拟 bank，使 ThinpadCore 省略 Scratch 后，Core/EXE 仍能保持稳定的 IO 形状。
final case class ScratchGeometry(
    words: Int = 0x50000,
    preciseWords: Int = 0x10000,
    bankWords: Int = 32768) {
  require(words >= 0, "Scratch word count must be non-negative")
  require(bankWords >= 2 && (bankWords & (bankWords - 1)) == 0,
    "Scratch bank depth must be a power of two of at least two words")
  require(preciseWords >= 0 && preciseWords <= words,
    "the precise-validity prefix must fit inside Scratch")

  val enabled: Boolean = words > 0
  val nBanks: Int = if (enabled)
    (words + bankWords - 1) / bankWords else 1
  val wordBits: Int = math.max(1, log2Ceil(math.max(words, 2)))
  val withinBits: Int = log2Ceil(bankWords)
}

// 已寄存的 bank 本地读命令。`word` 仍供标签和 fallback 状态记录使用，而每个 BRAM
// 只使用自己的 withinByBank 副本。这些副本在 ScratchAddressStage 中具有不同的
// 时钟使能，因此实现阶段无法将其重新合并为单个高扇出地址源。
class ScratchReadMeta(val geometry: ScratchGeometry) extends Bundle {
  val inWindow = Bool()
  val inPrecise = Bool()
  val word = UInt(geometry.wordBits.W)
  val bankOh = UInt(geometry.nBanks.W)
  val withinByBank = Vec(
    geometry.nBanks, UInt(geometry.withinBits.W))
}

// 在现有协议边界上捕获地址分类。本模块刻意不增加新的事务级：SramReqSlice 使用与
// 载荷触发器相同的 up.addrOk 边沿，EXE 则使用原本就捕获 scratchOffsetR 的同一
// accept 边沿。
class ScratchAddressStage(val geometry: ScratchGeometry) extends Module {
  require(!geometry.enabled || geometry.words % 0x4000 == 0,
    "a staged Scratch window must be 64 KiB aligned")
  require(geometry.preciseWords == 0 || geometry.preciseWords % 0x4000 == 0,
    "a staged precise-validity prefix must be 64 KiB aligned")
  val io = IO(new Bundle {
    val capture = Input(Bool())
    // qualify 为 false 时清除语义分类。原始 bank 译码仍会在寄存器输入端不带完整
    // 窗口谓词地被捕获；输出端由已寄存的 inWindow 位将其屏蔽。
    val qualify = Input(Bool())
    val addr = Input(UInt(32.W))
    val out = Output(new ScratchReadMeta(geometry))
  })

  private val liveWord = io.addr(geometry.wordBits + 1, 2)
  private val liveBank = if (geometry.nBanks > 1)
    (liveWord >> geometry.withinBits).asUInt else 0.U
  private val liveBankOh = UIntToOH(liveBank, geometry.nBanks)
  private val liveWithin = if (geometry.wordBits >= geometry.withinBits)
    liveWord(geometry.withinBits - 1, 0)
  else liveWord.pad(geometry.withinBits)
  // 分别捕获 ScratchWindow.contains 的独立组成项，而非其已组合的结果。每个寄存器
  // 输入最多经过一级 LUT；六个已寄存谓词随后可在输出端放入一个 LUT6。这样既保留
  // 原有捕获边沿，又避免实时 AGU -> 宽范围译码寄存器路径以及切片后的第二个范围
  // 译码器。addr(31,23) 中的 0x38 为 9'b000111000；addr(22) 选择 ExtRAM。
  private val pageHiR = RegInit(false.B)
  private val pageLoR = RegInit(false.B)
  private val windowBlockR = RegInit(false.B)
  private val preciseBlockR = RegInit(false.B)
  private val prefixHighR = RegInit(false.B)
  private val prefixMidR = RegInit(false.B)
  private val prefixLowR = RegInit(false.B)
  private val wordR = Reg(UInt(geometry.wordBits.W))
  dontTouch(wordR)
  private val bankOhR = RegInit(0.U(geometry.nBanks.W))
  private val withinByBankR =
    Reg(Vec(geometry.nBanks, UInt(geometry.withinBits.W)))
  for (b <- 0 until geometry.nBanks) {
    // 在每个 BRAM 旁保留一个物理独立副本。所有 bank 使用相同的数据字低位；bankOh
    // 指明哪个副本拥有该命令。保留这些副本可防止综合在从各 CE 移除实时 bank 译码后，
    // 重新生成一条高扇出地址总线。
    dontTouch(withinByBankR(b))
  }

  when(io.capture) {
    pageHiR := io.addr(31, 27) === "b00011".U
    pageLoR := io.qualify &&
      io.addr(26, 23) === "b1000".U && io.addr(22)
    windowBlockR := (if (geometry.enabled)
      io.addr(21, 16) < (geometry.words / 0x4000).U(6.W)
    else false.B)
    preciseBlockR := (if (geometry.preciseWords > 0)
      io.addr(21, 16) < (geometry.preciseWords / 0x4000).U(6.W)
    else false.B)
    prefixHighR := io.addr(21, 16).orR
    prefixMidR := io.addr(15, 10).orR
    prefixLowR := io.addr(9, 8).orR
    wordR := liveWord
    bankOhR := liveBankOh
  }
  for (b <- 0 until geometry.nBanks) {
    // 每个本地副本都捕获相同的 bank 内地址。选择仅存在于 bankOhR；将 liveBankOh
    // 接到 165 个远端 CE 会使完整的转发寄存器译码成为布线关键路径。
    when(io.capture) {
      withinByBankR(b) := liveWithin
    }
  }

  private val abovePhysicalPrefixR =
    prefixHighR || prefixMidR || prefixLowR
  private val inWindow = pageHiR && pageLoR && windowBlockR &&
    abovePhysicalPrefixR
  private val inPrecise = pageHiR && pageLoR && preciseBlockR &&
    abovePhysicalPrefixR
  io.out.inWindow := inWindow
  io.out.inPrecise := inPrecise
  io.out.word := wordR
  io.out.bankOh := Mux(inWindow, bankOhR, 0.U)
  io.out.withinByBank := withinByBankR
}

// 所有将 ExtRAM 数据字视为 Scratch 驻留数据的路径共用唯一权威译码。DCache 的深层
// store 资格与 ThinpadCore 的读/镜像路由必须使用同一谓词，这是顺序性要求：仅当后续
// 每次 load 都由已更新的 Scratch 镜像提供数据时，store 才能使用额外队列槽。
object ScratchWindow {
  // 将 2026 第一阶段结果块保留在物理 ExtRAM 上。否则其紧密的 store -> load 回读
  // 循环会让每次迭代都成为 Scratch 镜像/深层 store 队列事务，而评测最终验证的是
  // 物理 SRAM。仅旁路这 64 个数据字，可使该正确性测试使用一条权威路径，对性能负载
  // 的影响可忽略不计（下一个地址仍驻留于 Scratch）。
  private val PhysicalPrefixBytes = 0x100

  def isExtRamAlias(a: UInt): Bool =
    a(31, 23) === 0x38.U && a(22)

  def contains(a: UInt, words: Int): Bool = {
    require(words > 0 && words % 0x4000 == 0,
      "Scratch window must be a non-empty 64 KiB-aligned word count")
    val blocks = words / 0x4000
    val lowWindow = a(21, 16) < blocks.U
    val abovePhysicalPrefix = a(21, log2Ceil(PhysicalPrefixBytes)).orR
    isExtRamAlias(a) && lowWindow && abovePhysicalPrefix
  }
}

// 一个逻辑 Scratch bank 分成多个局部 LUTRAM 段。Mem 的异步读数据在
// 发射边沿就进入目标段旁的寄存器；下一周期只从这些局部寄存器中选
// 出一个结果。这与外层 SyncReadMem bank 的可见周期相同，但把旧的
// 32K 深 LUTRAM 九级地址/数据选择链切成两条寄存器间路径。
//
// 接口是单个读写互斥端口：LUTRAM 若被推断成独立读写双端口，资源会
// 近乎翻倍并超出器件容量。Elaborate 会对生成 RTL 的单 RW 端口形态做硬检查，
// 并只在该存储模块内注入 ram_style="distributed"。
final class SegmentedScratchLutBank(
    bankWords: Int,
    segmentWords: Int) extends Module {
  require(bankWords >= 2 && (bankWords & (bankWords - 1)) == 0,
    "LUTRAM bank depth must be a power of two")
  require(segmentWords >= 64 &&
    (segmentWords & (segmentWords - 1)) == 0 &&
    segmentWords <= bankWords && bankWords % segmentWords == 0,
    "LUTRAM segment depth must be a power-of-two divisor of the bank")

  override def desiredName: String =
    s"SegmentedScratchLutBank_${bankWords}_${segmentWords}"

  private val addressBits = log2Ceil(bankWords)
  private val rowBits = log2Ceil(segmentWords)
  private val segmentCount = bankWords / segmentWords
  private val selectorGroups = 8

  val io = IO(new Bundle {
    val en = Input(Bool())
    val wr = Input(Bool())
    val addr = Input(UInt(addressBits.W))
    val wdata = Input(UInt(32.W))
    val rdata = Output(UInt(32.W))
  })

  // 同一个 accessor 同时承担互斥的读/写，使生成 RTL 只有一个 RW0。
  // 存储器名称是 Elaborate 局部注入厂商属性时的稳定锚点。
  val scratchLutSegments =
    Seq.fill(segmentCount)(Mem(segmentWords, UInt(32.W)))
  val segmentDataR = Reg(Vec(segmentCount, UInt(32.W)))
  val segmentSelectCopiesR = RegInit(VecInit(
    Seq.fill(selectorGroups)(0.U(segmentCount.W))))
  for (group <- 0 until selectorGroups) {
    dontTouch(segmentSelectCopiesR(group))
  }

  private val liveSegment = if (segmentCount > 1)
    io.addr(addressBits - 1, rowBits) else 0.U
  private val segmentOh = if (segmentCount > 1)
    UIntToOH(liveSegment, segmentCount) else 1.U(1.W)
  private val rowAddr = io.addr(rowBits - 1, 0)
  private val readFire = io.en && !io.wr

  when(readFire) {
    for (group <- 0 until selectorGroups) {
      segmentSelectCopiesR(group) := segmentOh
    }
  }
  for (segment <- 0 until segmentCount) {
    val port = scratchLutSegments(segment)(rowAddr)
    when(io.en && segmentOh(segment)) {
      when(io.wr) {
        port := io.wdata
      }.otherwise {
        segmentDataR(segment) := port
      }
    }
  }

  io.rdata := Cat((31 to 0 by -1).map { bit =>
    Mux1H(segmentSelectCopiesR(bit / 4),
      segmentDataR.map(_(bit)))
  })

  when(io.en) {
    assert(PopCount(segmentOh) === 1.U,
      "exactly one LUTRAM segment must own an enabled command")
  }
}

// ScratchPad：用于缓存 ExtRAM 低地址窗口前缀的可配置片上存储。源码默认值为
// 0x50000 个数据字，即 1.25 MiB（ExtRAM 偏移 0x000000..0x13FFFF），覆盖 2 MiB
// CN 工作区的 62.5% 以及 MATRIX 的全部 a/b/c；生产配置全部使用 BRAM，
// scratchWords=0 时 ThinpadCore
// 省略本模块。CPU store 仍经 DCache 写直达，并在此镜像所选字节通道。驻留 load
// 由此处响应；非驻留 load 通过 fallback 发往 DCache/物理 ExtRAM，完整返回字写入后，
// 才产生一次 CPU 完成信号。2026 平台可能在复位前预装 ExtRAM，因此必须如此处理。
// Scratch 内容绝不是第二份架构权威副本：完整数据字写入之前，ExtRAM 始终保持权威性。
//
// 采用分 bank 结构以加快读多路选择：如此大的扁平 SyncReadMem 会被综合为约 350 个
// 块的级联（约 13 ns），导致内核无法时序收敛。2 的幂次 bank 深度可精确装填 BRAM；
// bank 索引仅需普通移位。每个 bank 的级联很小，并将 Nx1 bank 选择器结果寄存，使
// 存储阵列自身的最差路径保持在约 5 ns。
//
// 时序（与流水线现有容忍范围一致）：
// - 驻留冷 load：2 周期——接受、bank 读取、寄存结果/dataOk。
// - 非驻留 load：先执行相同查询，再走已寄存的 DCache fallback；原始数据字被写回，
//   CPU 收到一次已寄存回复。
// - 已预取下一数据字的 load：1 周期——接受、寄存结果/dataOk。两个小型寄存器槽跟踪
//   两条交错顺序流（MATRIX B/C 形态）。命中后在同一槽登记其后继；到下一个发射边沿，
//   该槽在开始 BRAM 读取时变为 waiting。冷需求或需求后继可延迟发射。镜像写使用独立
//   BRAM 写端口：它会使同标签预约/结果失效，但不会控制读地址。命中响应本身仍为一周期，
//   同时该边界阻止实时 CPU/AGU 地址进入后继 BRAM 地址路径。标签比较均不驱动
//   readyFast/addrOk；二者仍只由状态决定。
// - CPU 端口只读。store 仍使用 DCache/store-buffer/SRAM 路径，并且只通过镜像端口
//   到达该阵列；镜像在 en 有效的边沿提交，绝不产生 CPU dataOk。相邻周期同地址的
//   镜像写 -> load 是安全的：先完成写入，再发起读取。
// 低地址 perWordValidWords 区域保存打包的 {valid,data[31:0]} 项。可选的高地址 bank
// 仅保存数据；只有观察到覆盖整个区域的一次完整、连续、全字初始化过程后才可读，在此之前
// 所有读取均 fallback 到 ExtRAM。部分 store 会清除区域级证明。这样既保持 ExtRAM 的
// 权威性，又无需为每个高地址 bank 配置有效位 BRAM。复位时，生产路径使用 bank 本地写
// 命令串行清除已打包的低地址 bank。
// 不变量：每个已接受的 CPU 读取恰好获得一个 dataOk。
//
class ScratchPad(
    words: Int,
    bankWords: Int = 32768,
    perWordValidWords: Int = Int.MaxValue,
    usePredecodedMirrorBank: Boolean = false,
    usePredecodedReadCommand: Boolean = false,
    useBankLocalAddressSelect: Boolean = false,
    blockRamWords: Int = Int.MaxValue,
    lutSegmentWords: Int = 2048) extends Module {
  require(words >= 2, "ScratchPad must contain at least two words")
  require(bankWords >= 2 && (bankWords & (bankWords - 1)) == 0,
    "bankWords must be a power of two of at least two words")
  require(perWordValidWords > 0,
    "perWordValidWords must retain at least one low validity bank")
  if (usePredecodedReadCommand) {
    require(words % 0x4000 == 0,
      "predecoded Scratch reads require a 64 KiB-aligned window")
    require(math.min(words, perWordValidWords) % 0x4000 == 0,
      "predecoded Scratch reads require an aligned precise prefix")
  }
  require(!useBankLocalAddressSelect || usePredecodedReadCommand,
    "bank-local address selection requires predecoded read commands")
  val nBanks = (words + bankWords - 1) / bankWords
  private val requestedPerWordWords = math.min(words, perWordValidWords)
  private val perWordBanks = math.min(nBanks,
    (requestedPerWordWords + bankWords - 1) / bankWords)
  private val requestedBlockRamWords =
    if (blockRamWords == Int.MaxValue) words else blockRamWords
  require(requestedBlockRamWords >= requestedPerWordWords &&
    requestedBlockRamWords <= words,
    "the BRAM prefix must contain the precise-validity prefix")
  require(blockRamWords == Int.MaxValue ||
    requestedBlockRamWords % bankWords == 0,
    "an explicit BRAM/LUTRAM boundary must select complete banks")
  private val blockRamBanks = if (blockRamWords == Int.MaxValue)
    nBanks else requestedBlockRamWords / bankWords
  require(blockRamBanks >= perWordBanks && blockRamBanks <= nBanks,
    "the BRAM bank count must contain all precise-validity banks")
  private val extensionBanks = nBanks - perWordBanks
  private val provenBlockRamBanks = blockRamBanks - perWordBanks
  private val provenLutRamBanks = nBanks - blockRamBanks
  private val extensionStartWords = math.min(words, perWordBanks * bankWords)
  private val commandGeometry =
    ScratchGeometry(words, requestedPerWordWords, bankWords)
  val io = IO(new Bundle {
    val cpu = Flipped(new SramLikeIO)  // CPU 访存侧（Flipped）
    val cpuMeta = Input(new ScratchReadMeta(commandGeometry))
    // 已寄存的请求切片类别，仅用于在可选 early 地址与已暂存的 CPU 地址之间选择后者。
    // 读使能/接受仍由 cpu.req 和下方 Scratch 本地状态控制。
    val cpuAddressSelect = Input(Bool())
    val cpuAddressSelectByBank = Input(Vec(nBanks, Bool()))
    // CPU 端口地址就绪状态的纯寄存器副本，供 SoC 的保守 fast-ready 旁带使用。
    val readyFast = Output(Bool())
    // 无进位提示可在已寄存请求到达 cpu 前一周期，依据 lookupAddr 推测发起 BRAM 读取。
    // earlyCommit 是独立的架构预发射握手；没有 commit 的探测会被刻意丢弃。
    val earlyReq = Input(Bool())
    val earlyCommit = Input(Bool())
    val earlyReady = Output(Bool())
    // 复位失效流程遍历打包有效位 bank 时为 false。生产用 bank 本地命令路径串行清除
    // 这些 bank；不带预译码命令的直接测试实例仍采用并行遍历。该信号变为 true 前，
    // ThinpadCore 会阻塞数据请求。
    val initialized = Output(Bool())
    // 可选的纯数据扩展只有在完成有序全字初始化遍历后，才在架构上可读。ThinpadCore
    // 使用该寄存器状态信号，将尚未完成初始化的扩展直接路由到 DCache/物理 ExtRAM，
    // 避免付出一次必然发生的 Scratch miss。
    val extensionReadable = Output(Bool())
    // 通往 DCache 的已寄存 miss 路径。它始终请求无符号字；refill 后由 ScratchPad
    // 执行原始字节提取。
    val fallback = new SramLikeIO
    val fallbackBusy = Output(Bool())
    val fallbackPrepareValid = Output(Bool())
    val fallbackPrepareAddr = Output(UInt(32.W))
    // 前瞻切片前的实时地址。只有 pfValid 项符合条件；刚到达的 BRAM 数据字仍走已寄存
    // 响应路径。
    val lookupAddr = Input(UInt(32.W))
    val earlyMeta = Input(new ScratchReadMeta(commandGeometry))
    val lookup = Output(new ScratchPreview)
    // 由 SramReqSlice 随匹配请求一同捕获的令牌。
    val preview = Input(new ScratchPreview)
    // 镜像写口（来自 SoC 的写直达，寄存器馈入）：en 拉高的周期提交，无握手、
    // 无 dataOk。镜像不走 io.cpu，使 cpu 口在系统中永不脉冲写 dataOk——
    // 于是 SoC 可直接 OR 各从口的 dataOk，无需按在途寄存器做选择
    // （该选择曾是布线后最差路径的头部）。
    val mir = Input(new Bundle {       // 镜像写口（写直达输入）
      val en = Bool()                  // 镜像写使能（高有效，本周期提交）
      val addr = UInt(32.W)            // 镜像写地址（字节地址）
      val wdata = UInt(32.W)           // 镜像写数据
      val wstrb = UInt(4.W)            // 镜像写字节选通（每位对应一字节）
      val bankOh = UInt(nBanks.W)      // DCache 请求接受边沿的预译码
      val withinByBank = Vec(
        nBanks, UInt(commandGeometry.withinBits.W))
      val dataByBank = Vec(nBanks, UInt(32.W))
      val fullByBank = UInt(nBanks.W)
    })
  })
  // 低地址 bank 保留精确的逐字有效位。高地址 bank 省略该位，改用下方保守的区域级
  // 初始化证明。
  val preciseBanks = Seq.fill(perWordBanks)(
    SyncReadMem(bankWords, UInt(33.W)))
  val provenBanks = Seq.fill(provenBlockRamBanks)(
    SyncReadMem(bankWords, UInt(32.W)))
  val provenLutBanks = Seq.fill(provenLutRamBanks)(
    Module(new SegmentedScratchLutBank(bankWords, lutSegmentWords)))
  val wIdxBits = log2Ceil(words)
  val bwBits = log2Ceil(bankWords)
  def wIdx(a: UInt): UInt = a(wIdxBits + 1, 2) // 由字节地址得到的数据字索引
  def bankOf(w: UInt): UInt = if (nBanks > 1) (w >> bwBits).asUInt else 0.U
  def withinOf(w: UInt): UInt = if (nBanks > 1) w(bwBits - 1, 0) else w

  val extensionPrimedR = if (extensionBanks > 0)
    Some(RegInit(false.B)) else None
  val extensionPrimeActiveR = if (extensionBanks > 0)
    Some(RegInit(false.B)) else None
  val extensionNextWordR = if (extensionBanks > 0)
    Some(Reg(UInt(wIdxBits.W))) else None
  val extensionReadable = extensionPrimedR.getOrElse(false.B)
  io.extensionReadable := extensionPrimedR.getOrElse(true.B)

  // SyncReadMem 无法直接复位。在生产配置中，使用每个 bank 旁的私有 active/address
  // 寄存器，逐个清除打包有效位 bank。将只在启动时执行的短遍历串行化，可防止综合合并
  // 相同计数器，并从每个 RAM 写地址/数据/使能中移除旧的共享 initAddr/initDone 网络。
  // 独立、非预译码测试仍使用紧凑的并行遍历，因为此时序局部性无关紧要，且其微小几何
  // 无需增加仿真周期。
  val initBankActive = Wire(Vec(perWordBanks, Bool()))
  val initBankAddr = Wire(Vec(perWordBanks, UInt(bwBits.W)))
  val initDone = Wire(Bool())
  if (usePredecodedReadCommand) {
    val initActiveR = RegInit(VecInit(
      (0 until perWordBanks).map(b => (b == 0).B)))
    val initAddrByBankR = RegInit(VecInit(
      Seq.fill(perWordBanks)(0.U(bwBits.W))))
    val initDoneR = RegInit(false.B)
    dontTouch(initActiveR)
    dontTouch(initAddrByBankR)
    for (b <- 0 until perWordBanks) {
      initBankActive(b) := initActiveR(b)
      initBankAddr(b) := initAddrByBankR(b)
      when(initActiveR(b)) {
        when(initAddrByBankR(b) === (bankWords - 1).U) {
          initActiveR(b) := false.B
          if (b + 1 < perWordBanks) {
            initActiveR(b + 1) := true.B
          } else {
            initDoneR := true.B
          }
        }.otherwise {
          initAddrByBankR(b) := initAddrByBankR(b) + 1.U
        }
      }
    }
    initDone := initDoneR
  } else {
    val initAddrR = RegInit(0.U(bwBits.W))
    val initDoneR = RegInit(false.B)
    when(!initDoneR) {
      when(initAddrR === (bankWords - 1).U) {
        initDoneR := true.B
      }.otherwise {
        initAddrR := initAddrR + 1.U
      }
    }
    for (b <- 0 until perWordBanks) {
      initBankActive(b) := !initDoneR
      initBankAddr(b) := initAddrR
    }
    initDone := initDoneR
  }
  io.initialized := initDone

  // 专用发射副本允许实现工具将 fallback 地址放在 DCache 旁，而不与本地 fill 元数据
  // 寄存器耦合。
  val fbIssueAddrR = Reg(UInt(32.W))
  dontTouch(fbIssueAddrR)
  // 在每个 BRAM bank 输出端独立判定冷 miss。每个 bank 保留一个请求令牌，可防止有效位
  // Mux1H 驱动共享请求/FSM 寄存器；小型 OR 位于这些触发器之后。fbDataR 和 fillPend
  // 是其余地址/数据/回复协议令牌。
  val fbReqOhR = RegInit(VecInit(Seq.fill(nBanks)(false.B)))
  // 供远端 DCache 请求路径使用的同周期标量副本。bank 本地 one-hot 保留在 BRAM 结果
  // 多路选择器旁；该副本避免让其跨 bank OR 穿过 fallback/DCache 查询组合逻辑。
  val fbReqVisibleR = RegInit(false.B)
  val fbDataR = RegInit(false.B)
  dontTouch(fbReqOhR)
  dontTouch(fbReqVisibleR)
  dontTouch(fbDataR)
  val fbReqAny = fbReqOhR.asUInt.orR
  val fbSizeR = Reg(UInt(2.W))
  val fbSignedR = Reg(Bool())
  val fbLowR = Reg(UInt(2.W))
  val fbCacheableR = Reg(Bool())
  val fillFire = fbDataR && io.fallback.dataOk

  // 在现有 fbReply 周期返回 fallback 响应，但在该周期末尾，由每个 bank 的一个完整
  // 命令寄存器提交 BRAM fill。任一 fallback 令牌有效期间都不能接受后续请求，因此地址
  // 通道重新开放前数据字已写入。命令有效脉冲和载荷在 fillFire 时捕获，其位置与原共享
  // fillPend/fillDataR 寄存器的捕获位置完全相同；延迟不变，同时没有共享 fill 选择/数据
  // 网络到达 RAM 写端口。
  val fillBankOhR = Reg(UInt(nBanks.W))
  val fillWithinByBankR = Reg(Vec(nBanks, UInt(bwBits.W)))
  val fillCmdValidR = RegInit(VecInit(Seq.fill(nBanks)(false.B)))
  val fillDataByBankR = Reg(Vec(nBanks, UInt(32.W)))
  val fillPend = RegNext(fillFire, false.B)
  dontTouch(fillBankOhR)
  dontTouch(fillWithinByBankR)
  dontTouch(fillCmdValidR)
  dontTouch(fillDataByBankR)
  dontTouch(fillPend)
  for (b <- 0 until nBanks) {
    fillCmdValidR(b) := fillFire && fillBankOhR(b)
    when(fillFire && fillBankOhR(b)) {
      fillDataByBankR(b) := io.fallback.rdata
    }
  }
  val fbBusy = fbReqVisibleR || fbDataR || fillPend
  io.fallback.req := fbReqVisibleR
  io.fallback.wr := false.B
  io.fallback.addr := fbIssueAddrR
  io.fallback.size := 2.U
  io.fallback.rdSigned := false.B
  io.fallback.wdata := 0.U
  io.fallback.wstrb := 0.U
  io.fallback.cacheable := fbCacheableR
  io.fallbackBusy := fbBusy

  // 两个寄存器驻留的下一数据字槽。waiting 表示唯一共享 BRAM 读端口正在取该精确标签；
  // valid 表示数据已驻留。仅当两个槽均非空时，lru 才选择被替换项（false=槽 0）。
  val pfEmpty :: pfWaiting :: pfValid :: Nil = Enum(3)
  val pfState = RegInit(VecInit(Seq.fill(2)(pfEmpty)))
  val pfTag = Reg(Vec(2, UInt(wIdxBits.W)))
  // 后继预取被刻意限制在精确有效性前缀内（见下方 reqHasNext）。仅在这些 bank 旁保留
  // 载荷副本；为纯数据扩展 bank 保留副本会增加 528 个不可达触发器，并使每个远端
  // provenBanks 输出驱动预取逻辑簇。MATRIX 的交错数据流仍需要两个逻辑槽。
  private val prefetchBanks = perWordBanks
  val pfDataBankR = Reg(Vec(2, Vec(prefetchBanks, UInt(32.W))))
  val pfBankOh = RegInit(VecInit(
    Seq.fill(2)(0.U(prefetchBanks.W))))
  dontTouch(pfDataBankR)
  dontTouch(pfBankOh)
  val pfLru = RegInit(false.B)
  // 无论需求本身命中预取槽还是发起冷 BRAM 读取，每个已接受数据字都执行相同的下一字
  // 操作。此处捕获这一个后继命令，避免保留并行的 demand/hit 元数据并在每个 BRAM
  // 地址输入处仲裁。该 one-hot 同时作为所有权令牌和物理本地读限定信号。
  val succBankOhR = RegInit(0.U(nBanks.W))
  val succWithinByBankR = Reg(Vec(nBanks, UInt(bwBits.W)))
  dontTouch(succBankOhR)
  val succPend = succBankOhR.orR
  val succSlotR = Reg(Bool())
  val succTagR = Reg(UInt(wIdxBits.W))

  // 共享 BRAM 读流水线。冷需求占用一个响应周期。命中驱动的后继也拥有下一周期的读地址，
  // 并在该周期合法反压直接连接的客户端。生产用 SramReqSlice 不支持直通，因此该所有权
  // 落在切片原本就必须存在的下游气泡中，不消耗额外 Core 周期。让两个限定信号都只来自
  // 寄存器，可防止实时标签比较进入高扇出 BRAM 地址组合逻辑。
  val demandPend = RegInit(false.B) // 需求的原始数据字位于 BRAM 输出端
  // 与 miss 分类类似，冷命中完成按 bank 独立捕获。因此其 OR 由寄存器驱动，而不是另一条
  // BRAM 有效位 Mux1H 路径。
  val demandHitOhR = RegInit(0.U(nBanks.W))
  dontTouch(demandHitOhR)
  // one-hot 仅保留在 bank 本地数据多路选择器旁。另行寄存的标量向 Core 携带同一完成令牌，
  // 使 11 个远端 bank 位的物理 OR 无法进入 EXE 的 ready/CE 组合逻辑。两个寄存器在同一
  // 边沿采样 demandHitStartOh。
  val demandDoneR = RegInit(false.B)
  dontTouch(demandDoneR)
  val demandDone = demandDoneR // 已寄存的冷 load 完成信号
  val hitDone = RegInit(false.B)    // 已寄存的预取命中完成信号

  // 镜像载荷由 DCache 寄存器驱动。将其定义在 early 令牌状态之前，因为镜像可以取消
  // 推测原始数据字，而无需等待 CPU 端口接受。
  val wrFire = io.mir.en
  val wrAddr = io.mir.addr
  val wrData = io.mir.wdata
  val wrStrb = io.mir.wstrb
  val wW = wIdx(wrAddr)

  val regularReadPortReady = initDone && !fbBusy &&
    !demandPend && !succPend && !io.mir.en
  val earlyPend = RegInit(false.B)
  val earlyAddrR = Reg(UInt(32.W))
  // 在生产用预译码路径中，earlyCommit 仅由同一个已接受的 SramReqSlice 载荷产生，且
  // 切片严格有序，因此 early 令牌待处理期间其他请求无法到达该端口。为通用实例保留地址
  // 检查，并在下方作为生产配置断言，但不让其四级 CARRY 相等比较组合逻辑进入 addrOk。
  val earlyAddressMatch = if (usePredecodedReadCommand)
    true.B else io.cpu.addr === earlyAddrR
  val earlyMatch = earlyPend && io.cpu.req && !io.cpu.wr &&
    io.cpu.size === 2.U && !io.cpu.rdSigned && earlyAddressMatch
  // earlyFire 拥有物理 BRAM 端口，而只有 earlyCommitFire 拥有结果。这样可进行宽范围、
  // 无进位的探测，同时不把完整 dataPreissue/addrOk 组合逻辑重新接到每个 RAMB 使能端。
  val earlyFire = io.earlyReq && io.earlyReady
  val earlyCommitFire = earlyFire && io.earlyCommit
  when(!earlyPend) {
    earlyAddrR := io.lookupAddr
  }

  val earlyWordR = wIdx(earlyAddrR)
  val earlySameWordMirror = earlyPend && wrFire && earlyWordR === wW
  val mirrorClearsExtension = if (extensionBanks > 0)
    wrFire && wW >= extensionStartWords.U && wW < words.U &&
      !wrStrb.andR
  else false.B
  val earlyAddrInExtension = if (extensionBanks > 0)
    earlyWordR >= extensionStartWords.U && earlyWordR < words.U
  else false.B
  // 无论 strobe 如何，同字写都会使原始读取失效。纯数据扩展中任意位置的部分写都会清除
  // 区域级证明，因此任何待处理扩展令牌也必须丢弃；否则请求会切换到 DCache，而 earlyPend
  // 永久等待在 Scratch 中。生产路径前接同一个严格有序的 SramReqSlice：镜像写提交边沿
  // 只有已由切片低位 key 证明不别名的后继 load 才会保持 io.cpu.req。借用该请求令牌可
  // 保留已经读出的数据，不在 addrOk/BRAM-enable 路径重建地址比较。通用实例仍使用精确
  // 同字比较。
  val earlyCancel = if (usePredecodedReadCommand)
    (earlyPend && wrFire && !io.cpu.req) ||
      (earlyPend && earlyAddrInExtension && mirrorClearsExtension)
  else earlySameWordMirror ||
    (earlyPend && earlyAddrInExtension && mirrorClearsExtension)
  // 已预发射的原始数据字已拥有 BRAM 输出，因此无关镜像写可以与其精确需求接受同时发生。
  // 不要将此例外扩展到普通读取（它会发起新 BRAM 命令）、同字镜像写或扩展证明失效。
  val earlyReadReady = initDone && !fbBusy && !demandPend && !succPend &&
    !earlyCancel
  // readyFast 始终是仅依赖状态的保守子集。只有精确匹配的已寄存预发射载荷才能消费其
  // 所拥有的原始结果周期。
  io.readyFast := regularReadPortReady && !earlyPend
  io.earlyReady := regularReadPortReady && !earlyPend
  io.cpu.addrOk := Mux(earlyPend, earlyReadReady && earlyMatch,
    regularReadPortReady)
  val accept = io.cpu.req && io.cpu.addrOk
  when(earlyCommitFire) {
    earlyPend := true.B
  }.elsewhen(earlyPend && (accept || earlyCancel)) {
    earlyPend := false.B
  }

  val reqWord = if (usePredecodedReadCommand)
    io.cpuMeta.word else wIdx(io.cpu.addr)
  val lastWord = (words - 1).U(wIdxBits.W)
  // 生产用 CPU 端口只读；DCache 接受精确 store 后，所有写入都通过此镜像到达。虽然
  // ThinpadCore 将 cpu.wr 恒定拉低，但在此保留已移除的 CPU 写兼容多路选择器，会使
  // io.mir.en 选择每个 BRAM 地址输入。RAM 使用独立的 1R+1W 端口；下方标签失效逻辑
  // 使同字镜像写优先于驻留或刚到达的预取。
  val mirrorBankOh = if (usePredecodedMirrorBank)
    io.mir.bankOh else UIntToOH(bankOf(wW), nBanks)
  // 高地址区域完成全量初始化，可证明每个纯数据项都与 ExtRAM 一致。随机全字 store
  // 通过镜像保持该证明；任何部分 store 都会保守地清除它。
  if (extensionBanks > 0) {
    val primed = extensionPrimedR.get
    val active = extensionPrimeActiveR.get
    val nextWord = extensionNextWordR.get
    val inExtension = wrFire && wW >= extensionStartWords.U &&
      wW < words.U
    val firstWord = extensionStartWords.U(wIdxBits.W)
    val lastWord = (words - 1).U(wIdxBits.W)
    when(inExtension) {
      when(!wrStrb.andR) {
        primed := false.B
        active := false.B
      }.elsewhen(!primed) {
        when(!active) {
          when(wW === firstWord) {
            if (words - extensionStartWords == 1) {
              primed := true.B
            } else {
              active := true.B
              nextWord := firstWord + 1.U
            }
          }
        }.otherwise {
          when(wW === nextWord) {
            when(wW === lastWord) {
              primed := true.B
              active := false.B
            }.otherwise {
              nextWord := nextWord + 1.U
            }
          }.otherwise {
            when(wW === firstWord) {
              active := true.B
              nextWord := firstWord + 1.U
            }.otherwise {
              active := false.B
            }
          }
        }
      }
    }
  }

  // 每个 bank 有且仅有一次 read() 调用。命令保持在各 bank 本地：将一个共享后继选择位
  // 广播到所有 RAMB36 原语的每个地址位，会产生扇出为 431 的布线网络。最多只有一个
  // bank 命令有效，因此被禁用 bank 的输出不可观察。
  val bankReadEn = Wire(Vec(nBanks, Bool()))
  val bankReadWithin = Wire(Vec(nBanks, UInt(bwBits.W)))
  val bankWriteEn = Wire(Vec(nBanks, Bool()))
  bankReadEn := VecInit(Seq.fill(nBanks)(false.B))
  bankReadWithin := VecInit(Seq.fill(nBanks)(0.U(bwBits.W)))
  bankWriteEn := VecInit(Seq.fill(nBanks)(false.B))
  val rdDataWords = Wire(Vec(nBanks, UInt(32.W)))
  val rdValidBits = Wire(Vec(nBanks, Bool()))
  for (b <- 0 until nBanks) {
    val mirBank = if (usePredecodedMirrorBank)
      io.mir.bankOh(b) else wrFire && mirrorBankOh(b)
    val mirrorWithinB = if (usePredecodedMirrorBank)
      io.mir.withinByBank(b) else withinOf(wW)
    val mirrorDataB = if (usePredecodedMirrorBank)
      io.mir.dataByBank(b) else wrData
    val mirrorFullB = if (usePredecodedMirrorBank)
      io.mir.fullByBank(b) else wrStrb.andR
    val fillBank = fillCmdValidR(b)
    if (b < perWordBanks) {
      val initBank = initBankActive(b)
      val bankWrite = initBank || mirBank || fillBank
      val bankWriteAddr = Mux(initBank, initBankAddr(b),
        Mux(fillBank, fillWithinByBankR(b), mirrorWithinB))
      val bankWriteData = Mux(initBank, 0.U(33.W),
        Mux(fillBank, Cat(1.B, fillDataByBankR(b)),
          Cat(mirrorFullB, mirrorDataB)))
      bankWriteEn(b) := bankWrite
      when(bankWrite) {
        preciseBanks(b).write(bankWriteAddr, bankWriteData)
      }
      val readWord = preciseBanks(b).read(
        bankReadWithin(b), bankReadEn(b))
      rdDataWords(b) := readWord(31, 0)
      rdValidBits(b) := readWord(32)
    } else if (b < blockRamBanks) {
      val extensionBank = b - perWordBanks
      val bankWrite = mirBank || fillBank
      val bankWriteAddr = Mux(
        fillBank, fillWithinByBankR(b), mirrorWithinB)
      val bankWriteData = Mux(
        fillBank, fillDataByBankR(b), mirrorDataB)
      bankWriteEn(b) := bankWrite
      when(bankWrite) {
        provenBanks(extensionBank).write(bankWriteAddr, bankWriteData)
      }
      rdDataWords(b) := provenBanks(extensionBank).read(
        bankReadWithin(b), bankReadEn(b))
      rdValidBits(b) := extensionReadable
    } else {
      val lutBank = provenLutBanks(b - blockRamBanks)
      val bankWrite = mirBank || fillBank
      val bankWriteAddr = Mux(
        fillBank, fillWithinByBankR(b), mirrorWithinB)
      val bankWriteData = Mux(
        fillBank, fillDataByBankR(b), mirrorDataB)
      bankWriteEn(b) := bankWrite
      lutBank.io.en := bankWrite || bankReadEn(b)
      lutBank.io.wr := bankWrite
      lutBank.io.addr := Mux(
        bankWrite, bankWriteAddr, bankReadWithin(b))
      lutBank.io.wdata := bankWriteData
      rdDataWords(b) := lutBank.io.rdata
      rdValidBits(b) := extensionReadable
      assert(!(bankReadEn(b) && bankWrite),
        "a segmented LUTRAM bank has only one read/write command port")
    }
  }
  // 在发起同步读取的同一边沿，以 one-hot 形式捕获所选 bank。对 10 个 bank 使用二进制
  // Vec 索引会综合为 4 位译码器加 10:1 多路选择器（包括 6 个不可能的选择值）；当 pad
  // 扩展到 8 个 bank 以上时，它成为布线关键组合逻辑。Mux1H 保持精确读延迟，向综合工具
  // 明示 one-hot 互斥性，并在结构上消除不可能的 bank 情况。
  val bankReadOh = bankReadEn.asUInt
  dontTouch(bankReadOh)
  // 普通需求/预取结果在发射后的下一周期立即分类。每周期采样其 bank，避免请求译码成为
  // 时钟使能时序路径。延迟的 early 令牌改用下方消费请求已寄存的 cpuMeta bank；它可能
  // 跨越空闲周期等待，而此自由运行副本可在这些周期合法返回 0。
  val memBankOhR = RegNext(bankReadOh, 0.U)
  // 有效性来自所选打包 BRAM 位，或纯数据扩展 bank 的已寄存证明。32 位载荷在任何跨 bank
  // 选择之前于本地捕获。
  val memAllValid = Mux1H(memBankOhR, rdValidBits)
  val demandDataBankR = Reg(Vec(nBanks, UInt(32.W)))
  dontTouch(demandDataBankR)
  // 独立保留 8 个 one-hot 副本，每个服务 4 位结果。它们捕获与 demandHitOhR 相同的
  // 所有权令牌，但允许布局工具将每个选择器放在其 4 位数据组合逻辑附近，而不必把每个
  // bank 位布线到全部 32 位结果。
  private val demandSelectorGroups = 8
  val demandSelectorGroupR = RegInit(VecInit(
    Seq.fill(demandSelectorGroups)(0.U(nBanks.W))))
  for (group <- 0 until demandSelectorGroups) {
    dontTouch(demandSelectorGroupR(group))
  }

  // 上一周期两种可能读取的元数据。
  val demandSizeR = Reg(UInt(2.W))
  val demandSignedR = Reg(Bool())
  val demandLowR = Reg(UInt(2.W))
  val demandAddrR = Reg(UInt(32.W))
  val demandCacheableR = Reg(Bool())
  io.fallbackPrepareValid := demandPend || earlyPend
  // 生产路径在令牌发射前的空闲周期直接跟踪已经分类的地址来源：early 探测时
  // cpuAddressSelect 为低，普通驻留读取时为高。发射边沿捕获的地址在令牌有效期间保持，
  // 因而 DCache 前既没有 early/demand 地址 Mux，也没有 deep launch 条件进入 32 位 D。
  // 通用实例仍保留原先在理论同时有效时 early 优先的组合语义。
  val fallbackPrepareAddr = if (usePredecodedReadCommand) {
    val fallbackPrepareAddrR = Reg(UInt(32.W))
    when(!earlyPend && !demandPend) {
      fallbackPrepareAddrR := Mux(
        io.cpuAddressSelect, io.cpu.addr, io.lookupAddr)
    }
    fallbackPrepareAddrR
  } else Mux(earlyPend, earlyAddrR, demandAddrR)
  io.fallbackPrepareAddr := fallbackPrepareAddr
  val pfPend = RegInit(false.B)
  val pfSlotR = Reg(Bool())
  val pfTagR = Reg(UInt(wIdxBits.W))

  // 刚到达的预取仅在其预约槽/标签仍匹配时可用。不要使用 wrFire/wW 限定这条实时路径：
  // 镜像写已通过 readyFast 阻止 CPU 接受。下方最终且优先级最高的 wrFire 更新会在任何
  // 临时到达写入后清除同标签槽，而无关写入不得丢弃刚到达的预取。这样可使写地址比较
  // 保持在 reqHit -> demandLaunch 路径之外。
  val pfSlot0Live = pfPend && !pfSlotR && pfState(0) === pfWaiting &&
    pfTag(0) === pfTagR
  val pfSlot1Live = pfPend && pfSlotR && pfState(1) === pfWaiting &&
    pfTag(1) === pfTagR
  // 预取槽仅包含完整数据字。部分镜像写会使打包项失效，因此之后任何字节或字需求都走
  // 回退路径。
  val pfArrive0 = pfSlot0Live && memAllValid
  val pfArrive1 = pfSlot1Live && memAllValid
  for (b <- 0 until prefetchBanks) {
    when(pfPend && !pfSlotR && memBankOhR(b)) {
      pfDataBankR(0)(b) := rdDataWords(b)
    }
    when(pfPend && pfSlotR && memBankOhR(b)) {
      pfDataBankR(1)(b) := rdDataWords(b)
    }
  }
  val pfWord0 = Mux1H(pfBankOh(0), pfDataBankR(0))
  val pfWord1 = Mux1H(pfBankOh(1), pfDataBankR(1))

  def tagReadable(tag: UInt): Bool = if (extensionBanks > 0)
    tag < extensionStartWords.U || extensionReadable else true.B
  val validHit0 = pfState(0) === pfValid && pfTag(0) === reqWord &&
    tagReadable(pfTag(0))
  val validHit1 = pfState(1) === pfValid && pfTag(1) === reqWord &&
    tagReadable(pfTag(1))
  val arriveHit0 = pfArrive0 && pfTagR === reqWord
  val arriveHit1 = pfArrive1 && pfTagR === reqWord
  val reqHit0 = validHit0 || arriveHit0
  val reqHit1 = validHit1 || arriveHit1
  val reqHit = reqHit0 || reqHit1
  val hitSlot = !reqHit0 // 标签重复时槽 0 具有确定优先级
  // preview 查询刻意独立于 reqHit/arriveHit。有效槽不会被后台到达数据更改（后者拥有
  // 一个 waiting 槽）；SramReqSlice 会在镜像写及 early-store 顺序间隙期间抑制/取消
  // 令牌。两个驻留项都匹配时，槽 0 具有确定优先级。
  val lookupWord = wIdx(io.lookupAddr)
  val lookupHit0 = pfState(0) === pfValid && pfTag(0) === lookupWord &&
    tagReadable(pfTag(0))
  val lookupHit1 = pfState(1) === pfValid && pfTag(1) === lookupWord &&
    tagReadable(pfTag(1))
  io.lookup.valid := lookupHit0 || lookupHit1
  io.lookup.slot := !lookupHit0

  val readAccept = accept && !io.cpu.wr
  // 在有序生产路径中，fallback 令牌变为有效前，early 令牌必然已被消费或取消。此处明确
  // 写出这一仅依赖状态的等价接受条件，避免将 fbBusy 的远端 bank 令牌归约反馈到所有
  // fallback-fill 地址寄存器。
  val earlyConsume = if (usePredecodedReadCommand)
    earlyMatch && initDone && !demandPend && !succPend && !earlyCancel
  else readAccept && earlyPend
  // 代数上等价于 readAccept && !earlyPend，但改由常规状态项表达，使 earlyAddr/
  // earlyCancel 不会成为通往每个 BRAM 使能端的伪路径。
  val regularReadAccept = io.cpu.req && !io.cpu.wr && !earlyPend &&
    regularReadPortReady
  // preview 令牌对此已接受载荷具有权威性。其槽被直接推进，因此另一槽在同一边沿到达的
  // 数据无法改变查询与消费之间的重复标签优先级。没有令牌时，每次驻留/到达命中均通过
  // hitDone 及其专用响应寄存器完成；这一结构性时序切分将 pfTag/pfTagR 从
  // dataOk/rdata 路径中移除。
  val previewUse = regularReadAccept && io.preview.valid &&
    io.cpu.size === 2.U
  val hitAccept = previewUse || (regularReadAccept && reqHit)
  // 存在重复标签时，槽 0 与上方 reqHit0 一样保持优先级。因此，到达槽只有在它是被选中
  // 的命中项时才贡献响应，而不是仅因它与较旧驻留项同时匹配就贡献响应。
  val hitUsesRaw = !previewUse && Mux(reqHit0, arriveHit0, arriveHit1)
  val hitRawAccept = hitAccept && hitUsesRaw
  val hitRawDone = RegNext(hitRawAccept, false.B)
  // 所选到达槽与其 bank 本地载荷在同一边沿捕获，因此载荷本身不能提前采样。改为保留
  // 8 个相同的选择器副本：每个仅驱动 4 个响应位，在不增加响应周期的情况下切断旧单一
  // 选择器的长距离布线扇出。
  private val hitRawSelectorGroups = 8
  val hitRawSlotGroupR = Reg(Vec(hitRawSelectorGroups, Bool()))
  dontTouch(hitRawSlotGroupR)
  // hitRawDone 是唯一可见性限定信号。自由运行副本无需将请求接受信号布线到 8 个寄存器
  // 时钟使能端，同时仍保留在 hitRawAccept 边沿采样的选择器。
  for (group <- 0 until hitRawSelectorGroups) {
    hitRawSlotGroupR(group) := hitSlot
  }
  val acceptedHitSlot = Mux(previewUse, io.preview.slot, hitSlot)
  val fastWordHit = previewUse
  val demandLaunch = regularReadAccept && !previewUse && !reqHit
  val successorInPrecise = if (extensionBanks > 0)
    reqWord + 1.U < extensionStartWords.U else true.B
  val reqHasNext = reqWord =/= lastWord && successorInPrecise

  // 先选无效槽，再按真实 LRU 选择。waiting 也视为已占用，防止在途数据流的结果返回前
  // 被静默替换。
  val victim = Mux(pfState(0) === pfEmpty, false.B,
    Mux(pfState(1) === pfEmpty, true.B, pfLru))

  // fallback 可以开始前一个完整周期，需求地址就已寄存并对齐。应从 demandPend 而不是
  // demandMiss 捕获其物理 bank 元数据；后者包含刚到达的 BRAM 有效性结果，会使该结果
  // 重新进入这些寄存器使能时序路径。
  val classifyPend = demandPend || earlyConsume
  val classifyAddr = Mux(earlyConsume, earlyAddrR, demandAddrR)
  val classifySize = Mux(earlyConsume, io.cpu.size, demandSizeR)
  val classifySigned = Mux(earlyConsume, io.cpu.rdSigned, demandSignedR)
  val classifyLow = Mux(earlyConsume, io.cpu.addr(1, 0), demandLowR)
  val classifyCacheable = Mux(
    earlyConsume, io.cpu.cacheable, demandCacheableR)
  val classifyBankOh = UIntToOH(
    bankOf(wIdx(classifyAddr)), nBanks)
  when(classifyPend) {
    fillBankOhR := classifyBankOh
  }
  for (b <- 0 until nBanks) {
    // fillBankOhR 始终是唯一所有者。复制相同的已寄存 bank 内地址，可避免将 bank 译码器
    // 布线到每个本地载荷寄存器使能端。
    when(classifyPend) {
      fillWithinByBankR(b) := withinOf(wIdx(classifyAddr))
    }
  }

  // 接受边沿捕获一个已寄存后继命令。下一个边沿写入 waiting/tag 并开始 BRAM 读取。
  // 对冷需求，这与当前 BRAM 结果分类同时发生；对命中，它占用请求切片现有的下游气泡。
  val pfLaunch = succPend
  val pfLaunchSlot = succSlotR
  val pfLaunchTag = succTagR

  // 即使预取命中，每个已接受读取也可以无害地寻址所选 bank；只有 demandLaunch 将其结果
  // 标记为 CPU 完成。每个目标 bank 的后台所有权为 one-hot。因此每个本地地址多路选择器
  // 仅驱动该 bank，而不是把一个选择信号广播到每个 bank 的每个 bank 内地址位。
  val reqBankOh = if (usePredecodedReadCommand)
    io.cpuMeta.bankOh else UIntToOH(bankOf(reqWord), nBanks)
  val earlyWord = if (usePredecodedReadCommand)
    io.earlyMeta.word else wIdx(io.lookupAddr)
  val earlyBankOh = if (usePredecodedReadCommand)
    io.earlyMeta.bankOh else UIntToOH(bankOf(earlyWord), nBanks)
  for (b <- 0 until nBanks) {
    val cpuReadB = regularReadAccept && reqBankOh(b)
    val earlyReadB = earlyFire && earlyBankOh(b)
    val successorReadB = succBankOhR(b)
    val cpuWithinB = if (usePredecodedReadCommand)
      io.cpuMeta.withinByBank(b) else withinOf(reqWord)
    val earlyWithinB = if (usePredecodedReadCommand)
      io.earlyMeta.withinByBank(b) else withinOf(earlyWord)
    // 只有实际发起 bank 读取时才观察地址。后继首先拥有端口。在生产用预译码路径中，请求
    // 切片已寄存的读类别先于任何 DCache-ready 或 Scratch 端口状态选择 CPU 地址；该类别
    // 驻留期间会显式抑制 earlyReq。通用实例保留直接接受选择器。
    val cpuAddressOwns = if (useBankLocalAddressSelect)
      io.cpuAddressSelectByBank(b)
    else if (usePredecodedReadCommand) io.cpuAddressSelect else cpuReadB
    bankReadEn(b) := cpuReadB || earlyReadB || successorReadB
    bankReadWithin(b) := Mux(successorReadB, succWithinByBankR(b),
      Mux(cpuAddressOwns, cpuWithinB, earlyWithinB))
  }

  demandPend := demandLaunch
  // early BRAM 结果可能等待数个空闲周期，匹配的 CPU 请求才被消费，因此届时
  // memBankOhR 已不再保留其发射 bank。下方已经断言请求切片的已寄存元数据与
  // earlyAddrR 匹配；它提供相同的 one-hot 所有权，且不会恢复实时地址译码时钟使能路径。
  val resultBankOh = if (usePredecodedReadCommand)
    Mux(earlyConsume, io.cpuMeta.bankOh, memBankOhR) else memBankOhR
  val demandBankOh = VecInit((0 until nBanks).map(b =>
    classifyPend && resultBankOh(b))).asUInt
  val demandHitStartOh = VecInit((0 until nBanks).map(b =>
    demandBankOh(b) && rdValidBits(b))).asUInt
  val demandMissStartOh = VecInit((0 until nBanks).map(b =>
    demandBankOh(b) && !rdValidBits(b))).asUInt
  // bank one-hot 是唯一有效性限定信号。在每个 bank 的自由运行本地载荷寄存器之前提取
  // 所选字节：由于每个 bank 使用相同的已寄存请求元数据，提取操作可分配到后续 one-hot
  // 选择之前。这样既让子字多路选择和符号扩展远离跨 bank 响应路径，也无需将
  // classify/store 完成信号布线到每个 REGCEB；未选 bank 的值不可见。
  for (b <- 0 until nBanks) {
    // 已提交的 early 请求恰好是无符号字 load，因此其原始数据字就是提取结果。使用已寄存
    // 的 earlyPend 进行选择，避免把 earlyConsume 的 request/ready 组合逻辑广播到
    // 320 个数据输入。普通需求只使用其已寄存元数据。
    val demandExtracted = SubWord.extract(
      rdDataWords(b), demandSizeR, demandSignedR, demandLowR)
    demandDataBankR(b) := Mux(earlyPend, rdDataWords(b), demandExtracted)
  }
  demandHitOhR := demandHitStartOh
  for (group <- 0 until demandSelectorGroups) {
    demandSelectorGroupR(group) := demandHitStartOh
  }
  demandDoneR := demandHitStartOh.orR
  hitDone := hitAccept && !fastWordHit
  pfPend := pfLaunch
  // 在接受边界无条件捕获请求元数据。由 demandPend/succPend 而不是从 BRAM 有效性派生
  // 的时钟使能，决定哪个副本拥有之后的发射或响应。
  when(readAccept) {
    demandSizeR := io.cpu.size
    demandSignedR := io.cpu.rdSigned
    demandLowR := io.cpu.addr(1, 0)
    demandAddrR := io.cpu.addr
    demandCacheableR := io.cpu.cacheable
    succSlotR := Mux(hitAccept, acceptedHitSlot, victim)
    succTagR := reqWord + 1.U
  }
  when(pfLaunch) {
    pfSlotR := pfLaunchSlot
    pfTagR := pfLaunchTag
  }
  // 将下一后继请求流水化。该元数据待处理期间，readyFast 保持为低，直到其已寄存标签
  // 驱动共享端口；因此新命中无法在发射前覆盖它。
  val successorWord = reqWord + 1.U
  val successorBankOh = UIntToOH(bankOf(successorWord), nBanks)
  when(readAccept && reqHasNext) {
    succBankOhR := successorBankOh
  }.elsewhen(pfLaunch) {
    succBankOhR := 0.U
  }
  for (b <- 0 until nBanks) {
    when(readAccept && reqHasNext && successorBankOh(b)) {
      succWithinByBankR(b) := withinOf(successorWord)
    }
  }

  // 对每个已分类需求捕获 fallback 载荷元数据。有效需求不会置起请求令牌，因此这些推测
  // 样本保持不可见；miss 会在同一边沿恰好置起一个 bank 本地令牌。
  when(classifyPend) {
    fbIssueAddrR := classifyAddr
    fbSizeR := classifySize
    fbSignedR := classifySigned
    fbLowR := classifyLow
    fbCacheableR := classifyCacheable
  }
  // 每个令牌仅由其所属 bank 的有效位置起。即使最多只有一个 bank 有效，共享的
  // demandMissStartOh.orR 条件仍会在每个令牌寄存器上重新生成跨 bank 有效性组合逻辑。
  for (b <- 0 until nBanks) {
    when(demandMissStartOh(b)) {
      fbReqOhR(b) := true.B
    }.elsewhen(fbReqOhR(b) && io.fallback.addrOk) {
      fbReqOhR(b) := false.B
    }
  }
  when(demandMissStartOh.orR) {
    fbReqVisibleR := true.B
  }.elsewhen(fbReqVisibleR && io.fallback.addrOk) {
    fbReqVisibleR := false.B
  }
  when(fbReqVisibleR && io.fallback.addrOk) {
    fbDataR := true.B
  }.elsewhen(fillFire) {
    fbDataR := false.B
  }

  // 将响应元数据保留在现有结果边界。载荷已经在产生它们的 BRAM 旁捕获：需求选择
  // demandHitOhR 指定的 bank，而到达命中选择在其接受边沿写入的槽。
  val rawOwn = classifyPend || pfPend
  val rawSizeR = RegEnable(
    Mux(classifyPend, classifySize, io.cpu.size), rawOwn)
  val rawSignedR = RegEnable(
    Mux(classifyPend, classifySigned, io.cpu.rdSigned), rawOwn)
  val rawLowR = RegEnable(
    Mux(classifyPend, classifyLow, io.cpu.addr(1, 0)), rawOwn)
  val rawReply = demandDone || hitRawDone
  val demandRawData = Cat((31 to 0 by -1).map { bit =>
    val group = bit / 4
    Mux1H(
      demandSelectorGroupR(group),
      demandDataBankR.map(_(bit)))
  })
  val hitRawWord = Cat((31 to 0 by -1).map { bit =>
    Mux(hitRawSlotGroupR(bit / 4), pfWord1(bit), pfWord0(bit))
  })
  val hitRawData = SubWord.extract(
    hitRawWord, rawSizeR, rawSignedR, rawLowR)
  val rawReplyData = Mux(hitRawDone, hitRawData, demandRawData)

  // 非 preview 驻留命中仍在 hitDone 的现有周期完成。此处仅从驻留槽寄存器中选择：
  // 刚到达的 BRAM 数据字使用上方 rawReply，因此不会到达 residentReg 的 D 端。
  val residentSlot = Mux(previewUse, io.preview.slot, !validHit0)
  val residentWord = Mux(residentSlot, pfWord1, pfWord0)
  // hitDone 是唯一可见性限定信号。在接受边沿捕获原始驻留数据字和请求元数据，再在响应
  // 周期提取。这样既保持现有延迟，又使 tag/slot 查询远离结果寄存器的符号扩展置位端。
  val residentWordReg = RegNext(residentWord)
  val residentSizeReg = RegNext(io.cpu.size)
  val residentSignedReg = RegNext(io.cpu.rdSigned)
  val residentLowReg = RegNext(io.cpu.addr(1, 0))
  val residentData = SubWord.extract(
    residentWordReg, residentSizeReg, residentSignedReg, residentLowReg)

  val fallbackReg = Reg(UInt(32.W))
  when(fillFire) {
    fallbackReg := SubWord.extract(
      io.fallback.rdata, fbSizeR, fbSignedR, fbLowR)
  }

  io.cpu.dataOk := fastWordHit || demandDone || hitDone || fillPend
  // 已捕获槽具有权威性。在此选择驻留数据可使快速响应保持寄存器到寄存器路径；若改为让
  // lookup.data 穿过请求切片，实时地址/标签查询会驱动 32 个载荷触发器，并产生布线后
  // 10.273 ns 的 cut13 最差路径。
  val previewWord = Mux(io.preview.slot, pfWord1, pfWord0)
  io.cpu.rdata := Mux(fastWordHit, previewWord,
    Mux(rawReply, rawReplyData,
      Mux(fillPend, fallbackReg, residentData)))

  // 槽更新优先级由低到高：
  //   到达 fill < 后台发射预约 < 写失效。
  // 因此，发射可刻意替换刚到达的 LRU 行，而镜像绝不会被陈旧 fill 或同标签新预约覆盖。
  when(pfSlot0Live) {
    pfState(0) := Mux(memAllValid, pfValid, pfEmpty)
  }
  when(pfSlot1Live) {
    pfState(1) := Mux(memAllValid, pfValid, pfEmpty)
  }

  when(pfLaunch) {
    if (extensionBanks > 0) {
      assert(!succBankOhR(nBanks - 1, prefetchBanks).orR,
        "a successor prefetch must stay inside the precise-validity banks")
    }
    val launchedPrefetchBankOh = if (extensionBanks > 0)
      succBankOhR(prefetchBanks - 1, 0) else succBankOhR
    when(pfLaunchSlot) {
      pfState(1) := pfWaiting
      pfTag(1) := pfLaunchTag
      pfBankOh(1) := launchedPrefetchBankOh
      pfLru := false.B
    }.otherwise {
      pfState(0) := pfWaiting
      pfTag(0) := pfLaunchTag
      pfBankOh(0) := launchedPrefetchBankOh
      pfLru := true.B
    }
  }

  // 在发射边沿，应将同时发生的镜像写与替换标签比较，而不是与旧槽标签比较：旧标签
  // store 不得取消后继，而后继标签 store 必须使刚发起的读取失效。
  val replacing0 = pfLaunch && !pfLaunchSlot
  val replacing1 = pfLaunch && pfLaunchSlot
  val mirrorHits0 = Mux(replacing0, pfLaunchTag === wW,
    pfState(0) =/= pfEmpty && pfTag(0) === wW)
  val mirrorHits1 = Mux(replacing1, pfLaunchTag === wW,
    pfState(1) =/= pfEmpty && pfTag(1) === wW)
  val launchKilledR = RegNext(
    pfLaunch && wrFire && pfLaunchTag === wW, false.B)
  when(wrFire) {
    when(mirrorHits0) {
      pfState(0) := pfEmpty
    }
    when(mirrorHits1) {
      pfState(1) := pfEmpty
    }
  }

  when(hitAccept) {
    val previewSlotLive = Mux(io.preview.slot,
      pfState(1) === pfValid && pfTag(1) === reqWord,
      pfState(0) === pfValid && pfTag(0) === reqWord)
    when(previewUse) {
      assert(previewSlotLive,
        "preview token must still name its resident word at consumption")
      assert(!io.mir.en,
        "preview token must not complete across a mirror write")
    }.otherwise {
      assert(reqHit,
        "registered prefetch hit completion must have a matching slot/result")
    }
  }
  assert(!(previewUse && demandLaunch),
    "a preview completion must not also launch a cold demand")
  when(pfLaunch) {
    assert(succPend,
      "successor launch requires its registered one-hot command")
  }
  when(pfPend && !launchKilledR) {
    val launchedSlotLive = Mux(pfSlotR,
      pfState(1) === pfWaiting && pfTag(1) === pfTagR,
      pfState(0) === pfWaiting && pfTag(0) === pfTagR)
    assert(launchedSlotLive,
      "background read result requires its launch-edge reservation")
  }
  assert(!(classifyPend && pfPend),
    "cold-demand and prefetch results cannot own the BRAM output together")
  assert(!(regularReadAccept && pfLaunch),
    "CPU and background reads cannot launch together")
  assert(!(earlyFire && (regularReadAccept || pfLaunch)),
    "an early Scratch read must solely own its BRAM launch edge")
  assert(PopCount(bankReadOh) <= 1.U,
    "at most one Scratch bank read command may launch per cycle")
  assert(bankReadOh.orR === (regularReadAccept || earlyFire || pfLaunch),
    "bank-local Scratch reads must preserve the shared-port launch contract")
  when(regularReadAccept) {
    assert(bankReadOh === reqBankOh,
      "a CPU read must select exactly its decoded Scratch bank")
  }
  when(earlyFire) {
    assert(bankReadOh === earlyBankOh,
      "an early read must select exactly its decoded Scratch bank")
  }
  when(pfLaunch) {
    assert(bankReadOh === succBankOhR,
      "a successor must retain its registered Scratch bank owner")
  }
  assert(!(wrFire && fillFire),
    "mirror and fallback fill cannot share a ScratchPad write edge")
  assert(!(wrFire && fillPend),
    "mirror and delayed fallback fill cannot share a ScratchPad write edge")
  assert(PopCount(fillCmdValidR) <= 1.U,
    "at most one bank-local fill command may be live")
  assert(fillPend === fillCmdValidR.asUInt.orR,
    "the scalar and bank-local fallback-fill pulses must agree")
  when(fillPend) {
    assert(bankWriteEn.asUInt === fillCmdValidR.asUInt,
      "a fallback reply must write exactly its bank-local command")
  }
  if (usePredecodedReadCommand) {
    when(!initDone) {
      assert(PopCount(initBankActive) === 1.U,
        "the production validity scrub must own exactly one precise bank")
      assert(bankWriteEn.asUInt === initBankActive.asUInt,
        "the serial validity scrub must solely own the Scratch write port")
    }.otherwise {
      assert(!initBankActive.asUInt.orR,
        "no validity-scrub command may remain after initialization")
      assert(PopCount(bankWriteEn) <= 1.U,
        "runtime Scratch writes must be one-bank commands")
    }
  }
  assert(PopCount(fbReqOhR) <= 1.U,
    "at most one bank-local fallback request token may be live")
  assert(fbReqVisibleR === fbReqAny,
    "the scalar and bank-local fallback-request tokens must agree")
  if (usePredecodedReadCommand) {
    assert(!(earlyPend && fbBusy),
      "an ordered early Scratch token and fallback transaction are exclusive")
    assert(!(earlyPend && demandPend),
      "ordered early and regular Scratch read tokens are exclusive")
    when(earlyCommitFire) {
      assert(!io.cpuAddressSelect,
        "an ordered early launch must select the lookup address")
    }
    when(demandLaunch) {
      assert(io.cpuAddressSelect,
        "an ordered regular launch must select the resident CPU address")
    }
    when(earlyPend && wrFire && !earlyCancel) {
      assert(io.cpu.req,
        "an ordered mirror handoff may retain an early token only for a released load")
    }
  }
  assert(PopCount(demandHitOhR) <= 1.U,
    "at most one bank-local cold-hit token may be live")
  assert(!(fbReqVisibleR && fbDataR),
    "fallback address and data tokens must be mutually exclusive")
  assert(!(fillPend && (fbReqVisibleR || fbDataR)),
    "fallback reply token must be the sole live fallback phase")
  when(classifyPend) {
    assert(PopCount(demandHitStartOh | demandMissStartOh) === 1.U,
      "a classified demand must select exactly one bank result")
  }
  when(wrFire || fillFire || fillPend || io.cpu.req) {
    assert(initDone,
      "ScratchPad accesses must wait until reset invalidation completes")
  }
  when(io.cpu.req) {
    assert(!io.cpu.wr, "ScratchPad CPU port is read-only")
  }
  when(earlyPend && io.cpu.req) {
    assert(earlyMatch,
      "a prelaunched Scratch read must match the registered request payload")
    assert(io.cpu.addr === earlyAddrR,
      "an ordered prelaunched Scratch read must retain its exact address")
  }
  when(earlyCommitFire) {
    assert(io.earlyReq && io.earlyReady,
      "a committed early Scratch token must own a physical probe")
  }
  if (usePredecodedReadCommand) {
    when(regularReadAccept) {
      assert(io.cpuAddressSelect,
        "a predecoded regular read must select its registered CPU address")
    }
    when(earlyFire) {
      assert(!io.cpuAddressSelect,
        "a predecoded early probe must not replace a resident CPU address")
    }
    if (useBankLocalAddressSelect) {
      for (b <- 0 until nBanks) {
        assert(io.cpuAddressSelectByBank(b) === io.cpuAddressSelect,
          "each bank-local CPU-address selector must match its scalar token")
      }
    }
  }
  assert(!(earlyFire && regularReadAccept),
    "an early probe and a regular Scratch read must not share the read port")
  when(hitRawDone) {
    for (group <- 1 until hitRawSelectorGroups) {
      assert(hitRawSlotGroupR(group) === hitRawSlotGroupR(0),
        "all arriving-hit selector copies must remain cycle-identical")
    }
  }
  if (usePredecodedMirrorBank) {
    assert(wrFire === io.mir.bankOh.orR,
      "predecoded mirror enable must equal its bank-local command pulse")
    when(wrFire) {
      assert(PopCount(io.mir.bankOh) === 1.U,
        "a Scratch mirror event must select exactly one predecoded bank")
      assert(io.mir.bankOh === UIntToOH(bankOf(wW), nBanks),
        "the predecoded mirror bank must match the architectural address")
      for (b <- 0 until nBanks) {
        when(io.mir.bankOh(b)) {
          assert(io.mir.withinByBank(b) === withinOf(wW),
            "the bank-local mirror address must match its full address")
          assert(io.mir.dataByBank(b) === wrData,
            "the bank-local mirror data must match its full payload")
          assert(io.mir.fullByBank(b) === wrStrb.andR,
            "the bank-local mirror validity must match its byte strobe")
        }
      }
    }
  }
  if (usePredecodedReadCommand) {
    when(earlyConsume) {
      assert(io.cpuMeta.word === wIdx(earlyAddrR),
        "the consuming request metadata must match the owned early word")
      assert(io.cpuMeta.bankOh === UIntToOH(bankOf(wIdx(earlyAddrR)), nBanks),
        "the consuming request metadata must match the owned early bank")
    }
    when(regularReadAccept) {
      assert(io.cpuMeta.inWindow,
        "a regular predecoded Scratch command must be inside the window")
      assert(io.cpuMeta.word === wIdx(io.cpu.addr),
        "the regular predecoded word must match the architectural address")
      assert(PopCount(io.cpuMeta.bankOh) === 1.U,
        "a regular predecoded Scratch command must select exactly one bank")
      assert(io.cpuMeta.bankOh === UIntToOH(bankOf(reqWord), nBanks),
        "the regular predecoded bank must match its word")
      for (b <- 0 until nBanks) {
        when(io.cpuMeta.bankOh(b)) {
          assert(io.cpuMeta.withinByBank(b) === withinOf(reqWord),
            "the regular bank-local address must match its word")
        }
      }
    }
    when(earlyFire) {
      assert(io.earlyMeta.inWindow,
        "an early predecoded Scratch command must be inside the window")
      assert(io.earlyMeta.word === wIdx(io.lookupAddr),
        "the early predecoded word must match the full probe address")
      assert(PopCount(io.earlyMeta.bankOh) === 1.U,
        "an early predecoded Scratch command must select exactly one bank")
      assert(io.earlyMeta.bankOh === UIntToOH(bankOf(earlyWord), nBanks),
        "the early predecoded bank must match its word")
      for (b <- 0 until nBanks) {
        when(io.earlyMeta.bankOh(b)) {
          assert(io.earlyMeta.withinByBank(b) === withinOf(earlyWord),
            "the early bank-local address must match its word")
        }
      }
    }
    when(pfLaunch) {
      for (b <- 0 until nBanks) {
        when(succBankOhR(b)) {
          assert(succWithinByBankR(b) === withinOf(succTagR),
            "the successor bank-local address must match its tag")
        }
      }
    }
  }
}
