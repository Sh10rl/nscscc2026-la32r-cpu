package mycpu

import chisel3._
import chisel3.util._

// Chisel 的 dontTouch 只是 Chisel/FIRRTL 优化屏障；Vivado 读取生成的 RTL 后
// 仍可能合并等价寄存器。Elaborate 会在生成的 SystemVerilog 中用 Vivado
// DONT_TOUCH 标记此辅助模块中需保留的状态，同时保证源码本身可由所有测试
// 后端执行。
private class DeferredSelectorBit extends Module {
  val io = IO(new Bundle {
    val kill = Input(Bool())
    val load = Input(Bool())
    val loadValue = Input(Bool())
    val clear = Input(Bool())
    val q = Output(Bool())
  })

  val deferredSelectorQ = RegInit(false.B)
  dontTouch(deferredSelectorQ)
  when(io.kill) {
    deferredSelectorQ := false.B
  }.elsewhen(io.load) {
    deferredSelectorQ := io.loadValue
  }.elsewhen(io.clear) {
    deferredSelectorQ := false.B
  }
  io.q := deferredSelectorQ
}

// 首个驻留周期操作数选择器的物理扇出叶节点。四个副本分别服务每个源的八位
// 数据，另一个副本放在分支锥旁。显式局部函数可防止一个远端选择器寄存器驱动
// 所有 ALU/DSP/Scratch 消费者，并且不增加流水线周期。
private class ResidentSelectorLeaf extends Module {
  val io = IO(new Bundle {
    val first = Input(Bool())
    val valid = Input(Bool())
    val q = Output(Bool())
  })

  val residentSelectorLeaf = io.first && io.valid
  dontTouch(residentSelectorLeaf)
  io.q := residentSelectorLeaf
}

// 八位物理驻留数据选择器。将选择器和载荷多路选择器放在一个保留的辅助模块内，
// 可让 Vivado 在消费者旁为每一位放置一个 LUT；若使用恒等叶节点后接上级多路
// 选择器，每条 ALU/DSP 路径都会额外消耗一个 LUT 和一段中间布线。
private class ResidentSelect8 extends Module {
  val io = IO(new Bundle {
    val first = Input(Bool())
    val front = Input(UInt(8.W))
    val held = Input(UInt(8.W))
    val out = Output(UInt(8.W))
  })

  io.out := Mux(io.first, io.front, io.held)
}

// 四个已完成的八位算术候选只需一个二位选择真值表。把 WB 类型和首拍/保持态
// 两级选择放进同一个物理边界，使每个输出位可由一个 LUT6 实现，而不把任一
// 选择器重新推到加减进位链之前。
private class ArithmeticResultSelect8 extends Module {
  val io = IO(new Bundle {
    val residentFirst = Input(Bool())
    val ordinaryWb = Input(Bool())
    val frontLocal = Input(UInt(8.W))
    val frontOrdinaryWb = Input(UInt(8.W))
    val heldLocal = Input(UInt(8.W))
    val heldOrdinaryWb = Input(UInt(8.W))
    val out = Output(UInt(8.W))
  })

  val front = Mux(io.ordinaryWb, io.frontOrdinaryWb, io.frontLocal)
  val held = Mux(io.ordinaryWb, io.heldOrdinaryWb, io.heldLocal)
  io.out := Mux(io.residentFirst, front, held)
}

// EXE：保持执行槽位、应用旁路、发起数据端口地址相并生成 MEM 输入。
class EXE(
    scratchGeometry: ScratchGeometry = ScratchGeometry()) extends Module {
  val io = IO(new Bundle {
    // 流水线
    val in = Flipped(Decoupled(new ExeData))  // 上游 ID 输入
    val out = Decoupled(new MemData)           // 向下游 MEM 输出
    // 控制
    val brCtrl = Output(new BrCtrl)            // 分支重定向输出（已寄存，taken/target）
    val btbUpd = Output(new BtbUpdate)         // BTB 训练输出
    val fwd = Output(new FwdData)              // 转发输出（给 ID 冒险检测）
    // mul.w 低 32 位：两条路径均由已寄存部分积作短合并。
    val mulProd = Output(UInt(32.W))
    val nonShiftResultSample = Output(UInt(32.W))
    val shiftResultSample = Output(UInt(32.W))
    val memFwd = Input(new FwdData)            // MEM 转发输入
    // MEM 移位结果的专用可选 Scratch 旁带。标签是 fwdIsShift 的低扇出物理
    // 副本；数据在 MEM 中从 shiftValue 直接引出，不经过通用结果选择器。
    val memScratchFwdIsShift = Input(Bool())
    val memScratchFwdShiftData = Input(UInt(32.W))
    val wbFwd = Input(new FwdData)             // WB 转发输入
    val wbMulTags = Input(UInt(8.W)) // WB isMul 的两源×四字节物理副本
    val memWbFire = Input(Bool()) // MEM 当前项在本边沿进入 WB
    // 与 memWbFire 在同一边沿采样的当前 MEM 结果。普通顺序流水线仍从 WB
    // 消费；精确的 CN 尾移位可在加载完成边沿使用此旁带。
    val memWbResult = Input(UInt(32.W))
    val memDataBusy = Input(Bool()) // MEM 数据未回（等 dataOk）：延后下一地址相
    // 较老加载占用 MEM 时，精确的 CN 移位对可让中间的 srli.w 先写入单项侧槽。
    // 普通 WB 始终优先；侧槽只在写口空闲时提交。
    val sideWriteReady = Input(Bool())
    val sideWrite = Output(new GprsWriteReq)
    // 表示 EXE 中有存储指令的无地址指示。ICache 仅在已寄存的数据请求/侦听可见
    // 之前，用它否决同周期的最后一个重填拍；仅由寄存器状态生成该指示，可避免
    // 重新打开转发操作数 -> AGU 时序路径。
    val storePresent = Output(Bool())
    // 请求切片仅暴露其精确的提前存储替换边沿。这样可在 MEM 消费旧存储完成时
    // 排队一个后续 ExtRAM 加载，同时不放宽普通请求顺序。
    val dataReplaceReady = Input(Bool())
    // 已寄存 BaseStream preview 读的同拍替换窗口。只有精确的
    // ld.w -> st.w 数据依赖使用读响应作为新 store 载荷。
    val dataPreviewReadReplaceReady = Input(Bool())
    val dataReplaceWdataFromRead = Output(Bool())
    // add.w->ld.w 请求提前一级被接受时产生脉冲。SoC 用它抑制 Scratch 原本的
    // 零周期预览结果。
    val dataPreissue = Output(Bool())
    // 针对官方 CryptoNight 地址形式的无进位 Scratch 探测。这只是推测 BRAM
    // 命令；下方 dataPreissue 仍是可接收返回字的架构请求握手。
    val dataScratchProbe = Output(Bool())
    val dataScratchProbeAddr = Output(UInt(32.W))
    val dataScratchProbeMeta = Output(new ScratchReadMeta(scratchGeometry))
    // 仅表示普通请求类别，不包含预发地址/进位锥。请求切片在捕获 BaseStream
    // 预览令牌时，将此旁带与其局部 addrOk 组合。
    val dataNormalReq = Output(Bool())
    // 仅由驻留 EXE 寄存器导出的 BaseRAM 流查找。延迟加载/乘法操作数会禁用该
    // 请求的预览；架构请求仍沿普通 DCache 路径执行。
    val baseStreamLookup = Output(new BaseStreamLookup)
    // Cache/CSR 体系结构状态及缓存维护握手。
    val addressMode = Output(new AddressMode)
    val cacheOp = Decoupled(new CacheOpData)
    // 外部接口：数据端口（地址相在此发起，数据相由 MEM 消费）
    val dataPort = new SramLikeIO               // 数据访存端口（地址相在此，数据相由 MEM 消费）
  })

  // 状态：保持当前 EXE 槽位。宽输入寄存器组自由运行：首个驻留周期可从中看到
  // 已接受的载荷，之后仅将必须跨停顿保留的元数据复制到下方局部寄存令牌之后。
  // 这样可使完整 ready/accept 锥不进入每个 ExeData 寄存器使能，同时不插入
  // 流水线周期。
  val valid = RegInit(false.B)
  val frontRegsD = Wire(new ExeData)
  val frontRegs = RegNext(frontRegsD)
  val heldCtrl = Reg(new DecCtrl)
  val heldPc = Reg(UInt(32.W))
  val heldPredTaken = Reg(Bool())
  val heldPredTarget = Reg(UInt(32.W))
  // 置位表示该源属于槽位进入 EXE 时尚不可用的加载/乘法。其他所有源在输入
  // 寄存器边界均已确定，绝不能被写入同一架构寄存器的更旧 WB 指令覆盖。
  val lateValue1 = RegInit(false.B)
  val lateValue2 = RegInit(false.B)
  // 匹配的 MEM->WB 边沿只推进一个窄令牌。下一周期的结果来自 WB 现有载荷
  // 寄存器；若 EXE 无法在该周期传输，则由专用保持状态保存此值。这样可使内存
  // 响应和完成 ready 波纹均远离宽驻留操作数寄存器的使能与数据输入。
  val liveWb1 = RegInit(false.B)
  val liveWb2 = RegInit(false.B)
  // 若实时 WB 消费者为紧随其后的指令生成普通 ALU 结果，则将结果捕获到一个
  // 局部自由运行边界，而不把 WB -> ALU 直接写入下一个宽 EXE 载荷寄存器组。
  // 精确的单周期令牌会在下一周期选择该采样。
  val deferredX1 = RegInit(false.B)
  val deferredX2 = RegInit(false.B)
  // 延迟 EXE 生产者的逐源精确标签，其结果保存在 xShiftResultSample 中。让标签
  // 随消费者保存，可避免一个共享结果类型选择器驱动后续每个 ALU/AGU 位。
  val deferredShift1 = RegInit(false.B)
  val deferredShift2 = RegInit(false.B)
  // 驻留指令类别随槽位一同捕获。若在 ready/accept 锥中重新译码
  // frontRegs.aluOp，每个复制的驻留选择器输入都会依赖一条跨 EXE 的六 LUT 路径。
  val logicConsumesDeferredShiftR = RegInit(false.B)
  // 进位链类别随 EXE 槽位直接捕获，避免宽 DecCtrl 的首拍/保持选择器进入
  // SLT 比较链或算术结果末级选择。
  val sltOpR = RegInit(false.B)
  val arithmeticOpR = RegInit(false.B)
  // 只寄存可侧发射的 srli.w-by-one 头指令。armed 标签仅由一次成功的
  // sideFire 创建，并随紧邻的 slli.w-by-one 尾指令驻留。
  val cnSideSrli1R = RegInit(false.B)
  val cnTailShiftArmedR = RegInit(false.B)
  // 输入边界自由采样顺序后继 PC。驻留指令的首拍使用该采样，继续停顿时
  // 转入 heldSequentialNextPc；这让后继 PC 不再给 accept 增加一个宽寄存器
  // 的时钟使能负载。
  val frontSequentialNextPc = RegNext(io.in.bits.pc + 4.U)
  val heldSequentialNextPc = Reg(UInt(32.W))
  // 上方标量令牌拥有协议状态。仅复制其宽数据选择功能，避免一个远端控制触发器
  // 驱动每个操作数位和两个下游结果寄存器组。控制连线会在下方定义 accept 和
  // 传入依赖检测后驱动。
  val deferredSelLoad = Wire(Bool())
  val deferredSelLoadValue1 = Wire(Bool())
  val deferredSelLoadValue2 = Wire(Bool())
  val deferredSelClear1 = Wire(Bool())
  val deferredSelClear2 = Wire(Bool())
  val deferredSelKill = Wire(Bool())
  private val deferredSelectorBits1 =
    Seq.fill(32)(Module(new DeferredSelectorBit))
  private val deferredSelectorBits2 =
    Seq.fill(32)(Module(new DeferredSelectorBit))
  for (selector <- deferredSelectorBits1) {
    selector.io.kill := deferredSelKill
    selector.io.load := deferredSelLoad
    selector.io.loadValue := deferredSelLoadValue1
    selector.io.clear := deferredSelClear1
  }
  for (selector <- deferredSelectorBits2) {
    selector.io.kill := deferredSelKill
    selector.io.load := deferredSelLoad
    selector.io.loadValue := deferredSelLoadValue2
    selector.io.clear := deferredSelClear2
  }
  val deferredXSel1 = VecInit(deferredSelectorBits1.map(_.io.q)).asUInt
  val deferredXSel2 = VecInit(deferredSelectorBits2.map(_.io.q)).asUInt
  val xResultSample = Reg(UInt(32.W))
  val xShiftResultSample = Reg(UInt(32.W))
  dontTouch(xResultSample)
  dontTouch(xShiftResultSample)
  // 规范驻留操作数。它们捕获每条已接受指令，并且仅在该指令必须继续驻留时吸收
  // 延迟 WB/延迟 EXE 值。以这些寄存器作为无条件基值，可从 ALU/AGU 两条路径
  // 中移除一个宽保持有效多路选择器。
  val heldWbValue1 = Reg(UInt(32.W))
  val heldWbValue2 = Reg(UInt(32.W))
  // 首个驻留周期直接读取已捕获的 EXE 载荷；随后仅当指令继续驻留时，局部一位
  // 边界才将其复制进保持寄存器。这样可使下游 dataOk/accept 不进入全部 64 个
  // 保持寄存器 CE，同时保留零气泡替换。
  val residentOperandFirst = RegInit(false.B)
  private val ctrlWidth = frontRegs.ctrl.getWidth
  private val ctrlSelectGroups = (ctrlWidth + 7) / 8
  // 为元数据/PC/控制保留规范协议令牌，同时给八个操作数字节组配置周期完全一致的
  // 物理寄存器副本。规范 D 路径已有实测建立裕量；从操作数到 ALU/DSP 的路径中
  // 移除一个中间 LUT1，值得付出少量复制 D 端负载。
  private val residentOperandFirstCopies =
    Seq.fill(8)(RegInit(false.B))
  residentOperandFirstCopies.foreach(dontTouch(_))
  // ready 热路径只需要少量控制字段。为每个控制字节组提供独立且周期一致的
  // 首拍选择令牌，避免 residentOperandFirst 根网跨越整个 EXE 后再进入
  // preview/ready 锥。
  private val residentCtrlFirstCopies =
    Seq.fill(ctrlSelectGroups)(RegInit(false.B))
  residentCtrlFirstCopies.foreach(dontTouch(_))
  private val residentOperandSelect1 =
    Seq.fill(4)(Module(new ResidentSelect8))
  private val residentOperandSelect2 =
    Seq.fill(4)(Module(new ResidentSelect8))
  private val residentPcSelect =
    Seq.fill(4)(Module(new ResidentSelect8))
  private val residentCtrlSelect =
    Seq.fill(ctrlSelectGroups)(Module(new ResidentSelect8))
  private val residentPcSelectLeaf =
    Seq.fill(4)(Module(new ResidentSelectorLeaf))
  private val residentCtrlSelectLeaf =
    Seq.fill(ctrlSelectGroups)(Module(new ResidentSelectorLeaf))
  private val metaSelectorLeaf = Module(new ResidentSelectorLeaf)
  private val captureSelectorLeaf = Module(new ResidentSelectorLeaf)
  private val branchSelectorLeaf = Module(new ResidentSelectorLeaf)
  private val residentDataSelectPairs =
    residentPcSelect.zip(residentPcSelectLeaf) ++
      residentCtrlSelect.zip(residentCtrlSelectLeaf)
  for (((selector, leaf), group) <- residentDataSelectPairs.zipWithIndex) {
    leaf.io.first := (if (group < residentPcSelectLeaf.size)
      residentOperandFirst
    else
      residentCtrlFirstCopies(group - residentPcSelectLeaf.size))
    leaf.io.valid := true.B
    selector.io.first := leaf.io.q
  }
  for (group <- 0 until 4) {
    val lo = group * 8
    val hi = lo + 7
    residentOperandSelect1(group).io.first :=
      residentOperandFirstCopies(group)
    residentOperandSelect2(group).io.first :=
      residentOperandFirstCopies(group + 4)
    residentOperandSelect1(group).io.front := frontRegs.regValue1(hi, lo)
    residentOperandSelect1(group).io.held := heldWbValue1(hi, lo)
    residentOperandSelect2(group).io.front := frontRegs.regValue2(hi, lo)
    residentOperandSelect2(group).io.held := heldWbValue2(hi, lo)
    residentPcSelect(group).io.front := frontRegs.pc(hi, lo)
    residentPcSelect(group).io.held := heldPc(hi, lo)
  }
  val paddedCtrlWidth = ctrlSelectGroups * 8
  val frontCtrlBits = frontRegs.ctrl.asUInt.pad(paddedCtrlWidth)
  val heldCtrlBits = heldCtrl.asUInt.pad(paddedCtrlWidth)
  for (group <- 0 until ctrlSelectGroups) {
    val lo = group * 8
    val hi = lo + 7
    residentCtrlSelect(group).io.front := frontCtrlBits(hi, lo)
    residentCtrlSelect(group).io.held := heldCtrlBits(hi, lo)
  }
  for (selector <- Seq(metaSelectorLeaf, captureSelectorLeaf,
      branchSelectorLeaf)) {
    selector.io.first := residentOperandFirst
    // residentOperandFirst 与 valid 由同一接受边沿产生，并且都会被重定向覆盖清除。
    // 下方断言检查该不变量。不要将 valid 输入每个物理叶节点：冗余 AND 会让
    // valid 成为第二个长距离操作数选择器。
    selector.io.valid := true.B
  }
  val metaOperandFirst = metaSelectorLeaf.io.q
  val captureOperandFirst = captureSelectorLeaf.io.q
  val branchOperandFirst = branchSelectorLeaf.io.q
  // 紧跟当前 EXE 生产者的 JIRL 会占用一个局部捕获周期。其完整目标加法/比较锥
  // 随后从 heldWbValue1 开始，而不是从延迟选择器控制网再接九个 CARRY4 开始。
  // 这只影响少见的生产者->JIRL 依赖，不影响基准循环。
  val jirlDeferredHold = RegInit(false.B)
  // 最终乘积及其 WB 标签精确对齐一个周期。两个周期完全一致的转发副本让乘法
  // 数据保持在两个操作数锥局部；普通 WB 数据已在 WB 内寄存。
  // 将 BaseStream 预览资格与 EXE 载荷一同捕获。使其独立于 lateValue1，可让其
  // 标签查找仅由已捕获的零偏移基址驱动。
  val baseLookupEligibleR = RegInit(false.B)
  dontTouch(baseLookupEligibleR)
  // 在同一 EXE 输入边界捕获匹配的 22 位暂存区偏移。随后探测地址从此专用寄存器
  // 开始，而不是从通用驻留源 2 多路选择器（实时 WB 乘法/延迟转发）开始；后者
  // 曾是进入每个 Scratch BRAM 地址端口的布线最差路径。
  val scratchOffsetR = Reg(UInt(22.W))
  val scratchOffsetValidR = RegInit(false.B)
  // 并行跟踪普通探测候选和直接移位探测候选。此粘滞位选择随驻留加法捕获的候选，
  // 并且必须在任何下游停顿期间保持稳定。
  val scratchProbeUsesShiftR = RegInit(false.B)
  // frontRegs 在一个周期内保存刚接受的载荷。若该指令继续驻留，则由这些元数据
  // 副本接管，同时 frontRegs 可自由预采样被阻塞的后继。操作数状态已通过上方
  // heldWbValue1/2 实现相同的首周期/保持态划分。
  val ctrlBits = Cat(residentCtrlSelect.reverse.map(_.io.out))(
    ctrlWidth - 1, 0)
  val ctrl = ctrlBits.asTypeOf(new DecCtrl)
  val residentPc = Cat(residentPcSelect.reverse.map(_.io.out))
  val residentSequentialNextPc = Cat((3 to 0 by -1).map { group =>
    val lo = group * 8
    val hi = lo + 7
    Mux(residentPcSelectLeaf(group).io.q,
      frontSequentialNextPc(hi, lo), heldSequentialNextPc(hi, lo))
  })
  val residentPredTaken = Mux(
    metaOperandFirst, frontRegs.predTaken, heldPredTaken)
  val residentPredTarget = Mux(
    metaOperandFirst, frontRegs.predTarget, heldPredTarget)

  val isMulOp = ctrl.aluOp(AluOp.mul)
  val isShiftOp = ctrl.aluOp(AluOp.sll) || ctrl.aluOp(AluOp.srl)
  val isMemOp = ctrl.isLoad || ctrl.memWe
  val isCpuCfgOp = ctrl.sysOp === SysOp.cpucfg
  val isCsrOp = ctrl.sysOp === SysOp.csr
  val isCacop = ctrl.sysOp === SysOp.cacop
  val nextCtrl = io.in.bits.ctrl
  def plainGprWrite(c: DecCtrl): Bool =
    c.grWe && c.dest =/= 0.U && !c.src1IsPc && !c.src2Is4 &&
      c.brOp === BrOp.none && !c.isLoad && !c.memWe &&
      c.sysOp === SysOp.none
  def exactSrli1(c: DecCtrl): Bool =
    plainGprWrite(c) && c.aluOp(AluOp.srl) && c.src2IsImm &&
      c.imm(4, 0) === 1.U
  def exactSlli1(c: DecCtrl): Bool =
    plainGprWrite(c) && c.aluOp(AluOp.sll) && c.src2IsImm &&
      c.imm(4, 0) === 1.U
  val incomingCnSrli1 = exactSrli1(nextCtrl)
  val incomingCnSlli1 = exactSlli1(nextCtrl)
  val currentPlainAdd = ctrl.aluOp(AluOp.add) && ctrl.grWe &&
    ctrl.dest =/= 0.U && !ctrl.src1IsPc && !ctrl.src2IsImm &&
    !ctrl.src2Is4 && ctrl.brOp === BrOp.none && !isMemOp && !isMulOp
  // scratchProbeUsesShiftR 只是预跟踪的候选选择；独立的 scratchOffsetValidR 会
  // 在无进位结果可见前证明精确的 Scratch 基址、范围及驻留所有权。模式位可能
  // 预跟踪一个原本不合格的传入移位；只有独立捕获的有效令牌才会使该选择可见。
  val fastScratchShiftAdd =
    scratchOffsetValidR && scratchProbeUsesShiftR
  val scratchShiftAddResult = Cat("h071".U(10.W), scratchOffsetR)
  val deferredShiftPending =
    (deferredX1 && deferredShift1) ||
      (deferredX2 && deferredShift2)
  val logicConsumesDeferredShift = logicConsumesDeferredShiftR
  val deferredShiftHold = valid && deferredShiftPending &&
    !logicConsumesDeferredShift && !fastScratchShiftAdd
  // A deferred EXE result is captured into heldWbValue on this edge. Hold only SLT
  // consumers for that edge so their comparison reads the captured local value on the
  // following cycle instead of building an xResultSample feedback path.
  val sltDeferredHold = valid && sltOpR && (deferredX1 || deferredX2)
  io.storePresent := valid && ctrl.memWe
  val addrDone = RegInit(false.B) // 当前访存操作的地址相已完成
  val cacheOpDone = RegInit(false.B) // 当前 CACOP 已完成缓存侧握手
  // 当仅由状态产生的快速旁带为低时，此触发器是真实 addrOk 的保守回退边界。
  // 保留显式 RTL 寄存器，使实现边界在时序检查中仍然可见。
  dontTouch(addrDone)
  val brTakenReg = RegInit(false.B) // 已寄存的重定向（在下方置位/清除）

  // 旁路：选择最新生产者（MEM > WB > 已捕获值）。存在等待状态时，指令可能在其
  // 生产者退休后仍停留于 EXE，因此已解析操作数会在下方捕获回 exeRegs（粘滞
  // 捕获）；ID 中锁存的寄存器堆值只是起点。
  def hitOn(fwd: FwdData, raddr: UInt): Bool =
    fwd.valid && fwd.dest === raddr && raddr =/= 0.U
  val mHit1 = hitOn(io.memFwd, ctrl.regAddr1)
  val mHit2 = hitOn(io.memFwd, ctrl.regAddr2)
  // MEM 中的加载/乘法即使在完成周期也有意设为不可转发：其值必须跨过现有
  // MEM->WB 寄存器后才能由 EXE 消费。更新但尚不可用的 MEM 生产者仍必须遮蔽
  // 写入同一寄存器的更旧 WB 指令。
  // 乘法仅携带 WB 标签；其对齐乘积来自局部历史副本。普通加载/ALU 数据来自
  // WB 的载荷寄存器。liveWb 是由匹配 MEM->WB 边沿产生的精确单周期令牌，因此
  // 没有实时目标比较器进入此多路选择器。赋值放在下方局部乘积选择器旁，以
  // 避免 Scala 前向引用。
  val liveWbValue1 = Wire(UInt(32.W))
  val liveWbValue2 = Wire(UInt(32.W))
  // 完成加载只在一次已 armed 的精确尾移位中旁路，不修改通用 settled 操作数。
  val cnTailShiftBypass = WireDefault(false.B)
  val heldOrReg1 = Cat(residentOperandSelect1.reverse.map(_.io.out))
  val heldOrReg2 = Cat(residentOperandSelect2.reverse.map(_.io.out))
  // 稳定路径从不引用 xShiftResultSample。延迟移位要么由下方短逻辑专用路径消费，
  // 要么由精确 Scratch 地址捷径处理，或在任何算术/移位/乘法/AGU 消费者执行前
  // 保持一个捕获边沿。这样从结构上使移位转发不进入任何进位链，同时不惩罚热点
  // 移位到 XOR 序列。
  val deferredSettledValue1 = Cat((31 to 0 by -1).map { bit =>
    Mux(deferredXSel1(bit), xResultSample(bit), heldOrReg1(bit))
  })
  val deferredSettledValue2 = Cat((31 to 0 by -1).map { bit =>
    Mux(deferredXSel2(bit), xResultSample(bit), heldOrReg2(bit))
  })
  val deferredLogicValue1 = Cat((31 to 0 by -1).map { bit =>
    val producerBit = Mux(
      deferredShift1, xShiftResultSample(bit), xResultSample(bit))
    Mux(deferredXSel1(bit), producerBit, heldOrReg1(bit))
  })
  val deferredLogicValue2 = Cat((31 to 0 by -1).map { bit =>
    val producerBit = Mux(
      deferredShift2, xShiftResultSample(bit), xResultSample(bit))
    Mux(deferredXSel2(bit), producerBit, heldOrReg2(bit))
  })
  // 普通 WB 数据仍可在 liveWb 周期直接使用。乘法 WB 数据则只写入
  // heldWbValue，并在下一拍由本地寄存器消费；每个字节使用对应的物理乘法标签，
  // 使综合器能从 ALU/AGU 的 D 锥中彻底消除未被选择的乘积合并数据。
  def capturedMulCutValue(live: Bool, local: UInt, tagBase: Int): UInt =
    Cat((3 to 0 by -1).map { group =>
      val lo = group * 8
      val hi = lo + 7
      Mux(live && !io.wbMulTags(tagBase + group),
        io.wbFwd.data(hi, lo), local(hi, lo))
    })
  val settledRegValue1 = capturedMulCutValue(
    liveWb1, deferredSettledValue1, 0)
  val settledRegValue2 = capturedMulCutValue(
    liveWb2, deferredSettledValue2, 4)

  // 独立构建首周期和保持态算术操作数。在共享加减进位链之前选择 heldOrReg，会让
  // residentOperandFirstCopies 成为建立路径源。下方两个候选保持完全相同的转发
  // 语义，但允许最终驻留选择发生在两条进位链均完成之后。
  def localizedCandidate(base: UInt, deferredSel: UInt): UInt =
    Cat((31 to 0 by -1).map { bit =>
      Mux(deferredSel(bit), xResultSample(bit), base(bit))
    })
  // SLT 不直接消费实时 WB 数据。匹配的值先在下方 liveWb 周期写入
  // heldWbValue；对应 lateValue 在该周期继续阻塞传输。这样既保留延迟 EXE
  // 结果的零气泡路径，也从有符号比较链中移除远端 WB 数据选择器。
  val frontSltValue1 = localizedCandidate(
    frontRegs.regValue1, deferredXSel1)
  val frontSltValue2 = localizedCandidate(
    frontRegs.regValue2, deferredXSel2)
  val heldSltValue1 = localizedCandidate(heldWbValue1, deferredXSel1)
  val heldSltValue2 = localizedCandidate(heldWbValue2, deferredXSel2)
  // SLT 依赖的 EXE 结果先在 heldWbValue 中捕获，再使用已经局部化的驻留操作数。
  // 这条比较链不再直接读取 xResultSample；普通首拍仍由 heldOrReg 选择 front，
  // 捕获完成后则选择 held。sltDeferredHold 在下方禁止在捕获边沿退休该指令。
  val sltOperandValue1 = heldOrReg1
  val sltOperandValue2 = heldOrReg2
  val sltResult = sltOperandValue1.asSInt < sltOperandValue2.asSInt
  val selectedSltResult = sltResult
  val regValue1 = capturedMulCutValue(
    liveWb1, deferredLogicValue1, 0)
  val regValue2 = capturedMulCutValue(
    liveWb2, deferredLogicValue2, 4)

  // Supervisor 所需的最小 CSR 状态。复位保持直接地址模式（DA=1、PG=0）；
  // 只实现 CRMD、DMW0、DMW1，其他 CSR 读零且写入被忽略。
  val crmdReg = RegInit("h00000008".U(32.W))
  val dmw0Reg = RegInit(0.U(32.W))
  val dmw1Reg = RegInit(0.U(32.W))
  val currentAddressMode = Wire(new AddressMode)
  currentAddressMode.crmd := crmdReg
  currentAddressMode.dmw0 := dmw0Reg
  currentAddressMode.dmw1 := dmw1Reg
  io.addressMode := currentAddressMode
  // Optional data fast paths are valid only when the active address mode keeps
  // the candidate virtual address identical, cacheable, and mapped. A DMW
  // remap therefore falls through to the ordinary translated request.
  def identityCacheable(addr: UInt): Bool = {
    val translated = AddressTranslation(addr, currentAddressMode)
    translated.matched && translated.cacheable && translated.paddr === addr
  }

  val csrNumber = ctrl.imm(13, 0)
  val csrOldValue = MuxLookup(csrNumber, 0.U(32.W))(Seq(
    "h000".U -> crmdReg,
    "h180".U -> dmw0Reg,
    "h181".U -> dmw1Reg
  ))
  // 系统指令不需要普通 ALU 的零气泡前递。若操作数仍在局部结果边界中，本指令
  // 多驻留一拍，随后只读取 heldOrReg；这样 CPUCFG/CSR 的宽选择器不会成为普通
  // EXE→MEM 载荷的物理公共逻辑。
  val csrMask = heldOrReg1
  val csrWriteData = heldOrReg2
  val csrIsWrite = ctrl.regAddr1 =/= 0.U
  val csrIsFullWrite = ctrl.regAddr1 === 1.U
  val addressModeWrite = isCsrOp && csrIsWrite &&
    (csrNumber === 0.U || csrNumber === "h180".U ||
      csrNumber === "h181".U)
  val csrNextValue = Mux(
    csrIsFullWrite,
    csrWriteData,
    (csrOldValue & ~csrMask) | (csrWriteData & csrMask))

  // 当前缓存几何：I$ 8 KiB/16 B 行/512 组/1 路；D$ 4 KiB/16 B 行/
  // 256 组/1 路。max_way 按架构编码为路数减一，因此直接映射为零。
  val cpuCfgResult = MuxLookup(heldOrReg1, 0.U(32.W))(Seq(
    "h10".U -> "h00000005".U,
    "h11".U -> "h04090000".U,
    "h12".U -> "h04080000".U
  ))
  val systemResult = Mux(isCpuCfgOp, cpuCfgResult, csrOldValue)

  // 分支定向前会将实时 WB 值捕获到 heldWbValue，因此远端 WB 载荷无法驱动相等
  // 比较/重定向锥。普通连续 EXE 依赖仍使用 deferredSettledValue 中已寄存的
  // xResultSample 一侧，因此不会增加循环分支气泡。
  val branchValue1 = deferredSettledValue1
  val branchValue2 = deferredSettledValue2
  // JIRL 从不在 liveWb1 所在周期定向（见下方 branchFwdHold），因此此处消费时
  // 其目标源是局部的。
  val jirlValue1 = heldOrReg1

  // 操作数未就绪：匹配的 MEM 生产者结果尚不可转发（等待 dataOk 的加载，或仅在
  // WB 中才可用的乘法）。MEM 通过 isLoad/isMul 报告这两类生产者。该条件为真时，
  // 下游不得消费操作数。未解析值只能在其生产者离开 MEM 且匹配的 WB 值出现后
  // 执行；更新生产者仍占用 MEM 时，会忽略同名的更旧 WB 值。
  val latePending1 = lateValue1
  val latePending2 = lateValue2
  // 显式 MEM->WB 传输令牌。同名的更旧 WB 值不能使源就绪；只有匹配但尚不可用
  // 的 MEM 生产者可以做到。
  val lateAdvance1 = valid && latePending1 && mHit1 &&
    io.memFwd.holdReq && io.memWbFire
  val lateAdvance2 = valid && latePending2 && mHit2 &&
    io.memFwd.holdReq && io.memWbFire
  cnTailShiftBypass := cnTailShiftArmedR && io.memFwd.isLoad &&
    lateAdvance1 && !latePending2
  val operandsPending = valid &&
    ((latePending1 && !cnTailShiftBypass) || latePending2)
  // 加载/乘法结果在 WB 中仅有效一个周期。真正消费它的分支会先将其复制到下方
  // 专用保持寄存器；无条件 B/BL 指令会忽略偶然编码出的寄存器位。
  val conditionalBranch =
    ctrl.brOp === BrOp.beq || ctrl.brOp === BrOp.bne
  val branchFwdHold = valid && (
    (ctrl.brOp === BrOp.jirl && liveWb1) ||
      (conditionalBranch && (liveWb1 || liveWb2)))
  // 匹配但尚不可用的 MEM 生产者会阻塞新请求，直到现有延迟值令牌推进到 WB。
  // 这样可使实时内存完成逻辑不进入通往总线仲裁和 IF 的请求锥。
  // 延迟令牌仅为不可用的加载/乘法创建，并且只在其精确 MEM->WB 边沿清除。因此
  // 它已经是完整的请求保持状态；此处重新比较 MEM 标签是冗余的，还会在每个
  // EXE 载荷使能上重建转发/ready 锥。
  val reqHold = lateValue1 || lateValue2
  // 通用 ALU 现在只处理逻辑、移位、LUI 和 SLT。每条 src1IsPc 指令都是加法并
  // 使用下方并行算术通道，因此把选定 PC 输入此剩余锥只会重建永远不影响结果的
  // 驻留控制时序路径。
  val aluSrc2 = MuxCase(regValue2, Seq(
    ctrl.src2Is4   -> 4.U(32.W),
    ctrl.src2IsImm -> ctrl.imm
  ))
  val aluSettledSrc2 = MuxCase(settledRegValue2, Seq(
    ctrl.src2Is4   -> 4.U(32.W),
    ctrl.src2IsImm -> ctrl.imm
  ))

  // ALU：驻留操作数已在 EXE 输入边界解析。
  val alu = Module(new ALU)
  // SLT 在上方使用前台/保持态两条独立比较链；不让通用 settledRegValue 的
  // 控制/命中锥重新推导第三条比较器。
  alu.io.aluOp := Cat(false.B, ctrl.aluOp(AluOp.slt - 1, 0))
  alu.io.aluSrc1 := regValue1
  alu.io.aluSrc2 := aluSrc2
  alu.io.settledSrc1 := settledRegValue1
  alu.io.settledSrc2 := aluSettledSrc2
  alu.io.shiftAmount := Mux(
    ctrl.src2IsImm, ctrl.imm(4, 0), settledRegValue2(4, 0))

  // 并行完成前台/保持态以及本地/WB 前递四组加减操作，再通过保留的字节局部
  // 辅助模块选择已算出的结果。WB 只有一个生产者，因此两源的 liveWb 只能引用
  // 同一条普通或乘法写回；普通写回候选可统一将命中源替换为 wbFwd.data。
  // 乘法消费者已有 mulConsumerCaptureHold，会先把正确乘积捕获到 heldWbValue；
  // wbMulTags 在进位链之后选择本地候选，从结构上切断当前签核报告中的
  // wbMulTagCopies -> 六级 CARRY4 路径，同时保持逐拍语义不变。
  def arithmeticSrc1(value: UInt, data: ExeData): UInt =
    Mux(data.ctrl.src1IsPc, data.pc, value)
  def arithmeticSrc2(value: UInt, ctrl: DecCtrl): UInt =
    MuxCase(value, Seq(
      ctrl.src2Is4 -> 4.U(32.W),
      ctrl.src2IsImm -> ctrl.imm))
  def addSubResult(src1: UInt, src2: UInt, sub: Bool): UInt = {
    val rhs = Mux(sub, ~src2, src2)
    (Cat(0.U(1.W), src1) +& Cat(0.U(1.W), rhs) +& sub.asUInt)(31, 0)
  }
  val frontLocalArithmeticResult = addSubResult(
    arithmeticSrc1(frontSltValue1, frontRegs),
    arithmeticSrc2(frontSltValue2, frontRegs.ctrl),
    frontRegs.ctrl.aluOp(AluOp.sub))
  val heldLocalArithmeticResult = addSubResult(
    Mux(heldCtrl.src1IsPc, heldPc, heldSltValue1),
    arithmeticSrc2(heldSltValue2, heldCtrl),
    heldCtrl.aluOp(AluOp.sub))
  val frontOrdinaryWbValue1 = Mux(
    liveWb1, io.wbFwd.data, frontSltValue1)
  val frontOrdinaryWbValue2 = Mux(
    liveWb2, io.wbFwd.data, frontSltValue2)
  val heldOrdinaryWbValue1 = Mux(
    liveWb1, io.wbFwd.data, heldSltValue1)
  val heldOrdinaryWbValue2 = Mux(
    liveWb2, io.wbFwd.data, heldSltValue2)
  val frontOrdinaryWbArithmeticResult = addSubResult(
    arithmeticSrc1(frontOrdinaryWbValue1, frontRegs),
    arithmeticSrc2(frontOrdinaryWbValue2, frontRegs.ctrl),
    frontRegs.ctrl.aluOp(AluOp.sub))
  val heldOrdinaryWbArithmeticResult = addSubResult(
    Mux(heldCtrl.src1IsPc, heldPc, heldOrdinaryWbValue1),
    arithmeticSrc2(heldOrdinaryWbValue2, heldCtrl),
    heldCtrl.aluOp(AluOp.sub))
  private val arithmeticResultSelect =
    Seq.fill(4)(Module(new ArithmeticResultSelect8))
  private val arithmeticResultSelectLeaf =
    Seq.fill(4)(Module(new ResidentSelectorLeaf))
  for (group <- 0 until 4) {
    val lo = group * 8
    val hi = lo + 7
    val ordinaryWbResult =
      (liveWb1 && !io.wbMulTags(group)) ||
        (liveWb2 && !io.wbMulTags(group + 4))
    arithmeticResultSelectLeaf(group).io.first := residentOperandFirst
    arithmeticResultSelectLeaf(group).io.valid := true.B
    arithmeticResultSelect(group).io.residentFirst :=
      arithmeticResultSelectLeaf(group).io.q
    arithmeticResultSelect(group).io.ordinaryWb := ordinaryWbResult
    arithmeticResultSelect(group).io.frontLocal :=
      frontLocalArithmeticResult(hi, lo)
    arithmeticResultSelect(group).io.frontOrdinaryWb :=
      frontOrdinaryWbArithmeticResult(hi, lo)
    arithmeticResultSelect(group).io.heldLocal :=
      heldLocalArithmeticResult(hi, lo)
    arithmeticResultSelect(group).io.heldOrdinaryWb :=
      heldOrdinaryWbArithmeticResult(hi, lo)
  }
  val arithmeticResult = Cat(arithmeticResultSelect.reverse.map(_.io.out))
  val isArithmeticOp = arithmeticOpR
  val selectedSimpleResult = Mux(
    sltOpR, Cat(0.U(31.W), selectedSltResult), alu.io.simpleResult)
  val selectedNonShiftResult =
    Mux(isArithmeticOp, arithmeticResult, selectedSimpleResult)
  val selectedAluResult =
    Mux(isShiftOp, alu.io.shiftResult, selectedNonShiftResult)
  val exeAluResult = Mux(
    fastScratchShiftAdd, scratchShiftAddResult, selectedAluResult)
  val exeNonShiftResult = Mux(
    fastScratchShiftAdd, scratchShiftAddResult, selectedNonShiftResult)
  // 在现有 EXE 边界将桶形移位器与所有无关的最终结果选择器分开。只有在桶形
  // 移位路径结束后，已寄存的标签才重新组合两个采样。
  xResultSample := exeNonShiftResult
  xShiftResultSample := alu.io.shiftResult
  io.nonShiftResultSample := xResultSample
  io.shiftResultSample := xShiftResultSample

  // 单项侧写槽只服务官方 CN 的 ld -> srli.w #1 -> slli.w #1 形状。
  // srli.w 的固定结果在 sideFire 边沿捕获；WB 忙时保持，空闲时提交。
  val sideWritePending = RegInit(false.B)
  val sideWriteDestR = Reg(UInt(5.W))
  val sideWriteDataR = Reg(UInt(32.W))
  val sideCommit = sideWritePending && io.sideWriteReady
  io.sideWrite.we := sideCommit
  io.sideWrite.waddr := sideWriteDestR
  io.sideWrite.wdata := sideWriteDataR

  val sideLoad = io.memFwd.valid && io.memFwd.isLoad &&
    io.memFwd.holdReq && io.memFwd.dest =/= 0.U
  val sideOlderDestConflict = ctrl.dest === io.memFwd.dest ||
    (io.wbFwd.valid && ctrl.dest === io.wbFwd.dest)
  // 固定结果直接读取规范驻留值；若该源仍由实时 WB 或延迟 EXE 令牌拥有，
  // 先让既有捕获路径把值落入 heldWbValue1。
  val sideSourceIsLocal = !liveWb1 && !deferredX1
  val sideSequentialTail = io.in.valid &&
    io.in.bits.pc === residentSequentialNextPc && !io.in.bits.predTaken
  val cnShiftPair = cnSideSrli1R && incomingCnSlli1 &&
    nextCtrl.regAddr1 === io.memFwd.dest &&
    nextCtrl.dest === io.memFwd.dest &&
    ctrl.regAddr1 =/= io.memFwd.dest &&
    nextCtrl.regAddr1 =/= ctrl.dest && nextCtrl.dest =/= ctrl.dest
  val sidePairCandidate = valid && sideLoad && sideSequentialTail &&
    !residentPredTaken && !sideOlderDestConflict && !sideWritePending &&
    sideSourceIsLocal && !operandsPending && !branchFwdHold &&
    !jirlDeferredHold && !deferredShiftHold && cnShiftPair
  val sideFixedResult = Cat(0.U(1.W), heldOrReg1(31, 1))

  // DataPort 地址相。已寄存的分支重定向会在错误路径后继发起请求前抑制它。
  // AGU：ld/st 地址始终为 rj + si12；专用加法器使 SRAM 地址端口不经过 ALU
  // 结果多路选择器（并远离乘法路径）。通道选择使用地址低位。
  val aguAddr = settledRegValue1 + ctrl.imm
  // STREAM 的源循环是 si12=0 的对齐 ld.w。将辅助预览限制在这一有利形式，并
  // 直接使用已捕获的基址；非零偏移的 BaseRAM 加载仍走普通 DCache 路径。这样
  // 可从预览/标签捕获锥中移除一个四级 CARRY 加法器。
  val stableLookupAddr = heldOrReg1
  dontTouch(stableLookupAddr)
  io.baseStreamLookup.addr := stableLookupAddr
  io.baseStreamLookup.valid := valid && baseLookupEligibleR
  val addrLow2 = aguAddr(1, 0)
  // 通用移位依赖会在下方局部化一个周期。不要让加载/存储在该捕获周期把非移位
  // 结果采样暴露为瞬态地址或存储载荷：立即出现的 addrOk 会退休错误请求，而
  // 延迟的 addrOk 会破坏载荷稳定性。访存指令绝不可能是 fastScratchShiftAdd
  // 选择的普通加法。因此在普通请求类别中，旧 !deferredShiftHold 项会精确化简
  // 为此表达式，使 Scratch 所有权不进入架构请求锥。
  val normalDeferredReady =
    !deferredShiftPending || logicConsumesDeferredShift
  // STREAM 的 `ld.w value, [src] ; st.w value, [dst]` 中，store 地址已就绪，
  // 只有 source-2 仍由 MEM 中的整字加载拥有。BaseStream preview 令牌保证
  // 旧读在本拍于请求切片本地完成；切片因此可在同一边沿
  // 捕获新 store 地址和旧读数据，无需绕行 WB 后再返回 EXE。
  val previewReadStoreHandoff = valid && ctrl.memWe &&
    ctrl.memWidth === MemW.w && lateValue2 && !lateValue1 && mHit2 &&
    io.memFwd.isLoad && io.memFwd.holdReq && io.memWbFire &&
    io.dataPreviewReadReplaceReady && !brTakenReg
  // 乘积低 32 位在 WB 周期由三组已寄存部分积作短合并。若消费者同拍继续经过
  // ALU/AGU，会把乘积合并与另一条 32 位运算串成一条路径。先让现有
  // heldWbValue 捕获该 WB 值，下一拍再执行消费者；普通 ALU/load 的 WB 前递仍
  // 保持零额外等待。访存和 CACOP 的请求端也必须同时抑制，否则会在等待拍以
  // 尚未捕获的乘积发出地址。
  val mulConsumerCaptureHold = valid && (
    (liveWb1 && io.wbMulTags(0)) ||
      (liveWb2 && io.wbMulTags(4)))
  val normalReq = isMemOp && valid && !addrDone && !io.memDataBusy &&
    (!reqHold || previewReadStoreHandoff) && !brTakenReg &&
    normalDeferredReady && !mulConsumerCaptureHold
  val normalIssue = normalReq && io.dataPort.addrOk

  // CACOP 与普通访存互斥。操作数未解析时不得向缓存暴露瞬态索引；缓存完成后
  // 用本地令牌保持结果，允许下游暂时反压而不重复执行维护操作。
  val cacheOpOperandsReady = !operandsPending && !branchFwdHold &&
    !jirlDeferredHold && !deferredShiftHold && !mulConsumerCaptureHold
  io.cacheOp.valid := valid && isCacop && !cacheOpDone &&
    cacheOpOperandsReady && !brTakenReg
  io.cacheOp.bits.code := ctrl.dest
  io.cacheOp.bits.addr := settledRegValue1 + ctrl.imm
  val cacheOpIssue = io.cacheOp.fire

  // 当前槽位的流动仅取决于自身普通地址相。在普通请求发出条件进入驻留 ready 锥
  // 前将其提取。外层 operandsPending 项已为每个有效访存操作提供 !reqHold，而
  // 此处保留 normalDeferredReady，使化简即使在已断言的 Scratch 不变量之外也
  // 完全准确。让较年轻的预发不进入此表达式，可避免混淆当前 add.w 与后续加载
  // 的握手。
  val memAddrReady = !(valid && isMemOp) || addrDone ||
    (!io.memDataBusy && !brTakenReg && normalDeferredReady &&
      io.dataPort.addrOk)
  val cacheMaintenanceReady = !isCacop || cacheOpDone || io.cacheOp.ready
  val systemFwdHold = valid && (isCpuCfgOp || isCsrOp) &&
    (liveWb1 || liveWb2 || deferredX1 || deferredX2)
  val baseReady = memAddrReady && cacheMaintenanceReady &&
    (!operandsPending || previewReadStoreHandoff) &&
    !branchFwdHold && !jirlDeferredHold &&
    !deferredShiftHold && !sltDeferredHold && !systemFwdHold &&
    !mulConsumerCaptureHold
  // side 已捕获后保持严格顺序：WB 忙时 tail/younger 都不能越过；写口空闲时
  // 允许 sideCommit 与 tail fire、下一项 turnover 在同一边沿发生。
  val sideDrain = !sideWritePending || sideCommit
  val ready = baseReady && sideDrain
  val sideFire = sidePairCandidate && baseReady && !io.out.ready &&
    !brTakenReg
  val accept = sideFire ||
    (sideDrain && (!valid || (baseReady && io.out.ready)))
  val exeFire = valid && ready && io.out.ready // 当前槽位离开 EXE

  when(exeFire && addressModeWrite && !brTakenReg) {
    switch(csrNumber) {
      is("h000".U) { crmdReg := csrNextValue }
      is("h180".U) { dmw0Reg := csrNextValue }
      is("h181".U) { dmw1Reg := csrNextValue }
    }
  }

  when(sideCommit) {
    sideWritePending := false.B
  }
  when(sideFire) {
    sideWritePending := true.B
    sideWriteDestR := ctrl.dest
    sideWriteDataR := sideFixedResult
  }
  // last-connect：只有真正离开 EXE 的精确尾移位才让完成加载进入结果寄存器。
  when(cnTailShiftBypass && exeFire && !brTakenReg) {
    xShiftResultSample := Cat(io.memWbResult(30, 0), 0.U(1.W))
  }

  // 官方 CryptoNight 会在 ld.w ...,0 之前立即用 add.w 反复生成 ExtRAM 地址。
  // 加法传输时，在同一边沿将该已知加载发入寄存器切片，并把传入 EXE 槽位的
  // 地址相标记为完成。若切片未就绪，则不置起瞬态 req：加载进入 EXE，并在下一
  // 周期通过 normalReq 重试，从而保持 SramLike 的保持至 addrOk 协议。
  val nextZeroWordLoad = io.in.valid && nextCtrl.isLoad &&
    !nextCtrl.memWe && nextCtrl.memWidth === MemW.w &&
    nextCtrl.src2IsImm && nextCtrl.imm === 0.U &&
    nextCtrl.brOp === BrOp.none && nextCtrl.regAddr1 === ctrl.dest
  // 使用专用普通加法锥。共享 ALU.aluResult 会让普通 EXE->MEM 结果寄存器扇出到
  // 地址译码、Scratch 查找和 32 个请求地址触发器；cut14 布局随后将这个无关的
  // 结果捕获报告为主导路径。上方资格条件保证当前指令正是寄存器到寄存器的
  // add.w，因此该加法器无需加载架构 ALU 输出即可做到逐位一致。
  // 同一输入边界捕获还会从 add.w -> ld.w 预发进位链中移除 MEM 命中选择。
  // 已接受的加法已携带精确且已寄存的 Scratch 探测偏移（下方证明其落在对齐的
  // 低 22 位窗口中）。该边界也用于架构预发。若在此重新计算通用驻留操作数 OR，
  // 即使不可能预发，成熟乘法仍会穿过操作数多路选择器、请求地址及
  // SramReqSlice 的完整窗口译码器。不在此精确可选快速路径内的加法，只需在
  // 下一周期通过 normalReq 发出其后续加载。
  val preissueDisjoint = scratchOffsetValidR
  val preissueAddr = Cat("h071".U(10.W), scratchOffsetR)
  val preissueCandidate = exeFire && !brTakenReg &&
    !residentPredTaken && io.in.bits.pc === residentSequentialNextPc &&
    !io.in.bits.predTaken &&
    currentPlainAdd && nextZeroWordLoad &&
    preissueDisjoint && identityCacheable(preissueAddr)
  val preissueWindow = !io.memDataBusy || io.dataReplaceReady
  // SramReqSlice 中的 addrOk 仅由状态产生，因此在此用它限定 req 是安全的。
  // 无效授权不会产生请求，因而无需保留载荷。
  val preissueFire = preissueCandidate && preissueWindow &&
    io.dataPort.addrOk

  // CryptoNight 的两次随机加载均按以下形式生成：
  //   add.w 地址, 0x1c400000, (掩码后偏移 << 2)
  // 并紧接在 ld.w 之前。当源操作数 1 被捕获为该精确基址时，源操作数 2 的低
  // 22 位已经是 ExtRAM 内的最终偏移。下面专用的输入边界捕获会在本指令成为
  // 驻留项之前处理直接的 slli->add 依赖。仅在该捕获完成后才发出探测；其他
  // 情况仍保留架构预发，同时安全跳过可选的推测 BRAM 命令。
  io.dataScratchProbe := valid && scratchOffsetValidR &&
    identityCacheable(Cat("h071".U(10.W), scratchOffsetR))
  io.dataScratchProbeAddr := Cat("h071".U(10.W), scratchOffsetR)

  io.dataPort.req := normalReq || preissueFire
  io.dataNormalReq := normalReq
  io.dataReplaceWdataFromRead := previewReadStoreHandoff && normalIssue
  // 根据已寄存的指令类别规范化每个有效请求。
  // 普通请求意味着 isMemOp；预发意味着 currentPlainAdd，因此也意味着
  // !isMemOp。这样既能保留已接受的载荷，又能让预发资格/进位锥仅影响地址字段。
  io.dataPort.wr := ctrl.memWe
  val isByte = ctrl.memWidth === MemW.b
  io.dataPort.size := Mux(isMemOp && isByte, 0.U, 2.U)
  // ld.b 是唯一支持的子字加载，并且始终按有符号数处理。
  io.dataPort.rdSigned := isMemOp && isByte
  // 普通访存先把虚地址写入下游已有的 SramReqSlice；CRMD/DMW 转换从该切片的
  // 寄存 Q 端开始。预发只服务已证明的 ExtRAM 物理地址。cacheable 同样由切片
  // 根据接受时的地址模式生成，因此这里不再把翻译逻辑接在实时 AGU 后面。
  io.dataPort.addr := Mux(isMemOp, aguAddr, preissueAddr)
  io.dataPort.cacheable := true.B
  val normalWstrb = Mux(
    !ctrl.memWe,
    0.U(4.W),
    Mux(isByte,
      MuxLookup(addrLow2, "b0001".U)(Seq(
        1.U -> "b0010".U, 2.U -> "b0100".U, 3.U -> "b1000".U)),
      "b1111".U)
  )
  io.dataPort.wstrb := normalWstrb
  io.dataPort.wdata := Mux(isMemOp,
    Mux(isByte, Fill(4, settledRegValue2(7, 0)), settledRegValue2), 0.U)
  io.dataPreissue := preissueFire

  // 在传输边沿，addrDone 属于传入槽位而非旧槽位。因此，成功预发会阻止新加载
  // 重复发出；其他所有传入指令开始时的 addrDone 均为清零状态。
  addrDone := Mux(sideFire, false.B,
    Mux(exeFire, preissueFire, addrDone || normalIssue))
  cacheOpDone := Mux(sideFire, false.B,
    Mux(exeFire, false.B, cacheOpDone || cacheOpIssue))

  // 乘法：两个操作数先在 EXE→MEM 边沿进入 fabric FF，三个独立的无符号
  // 16x16 部分积再在 MEM→WB 边沿寄存。写回周期只做 16 位短合并。有符号与
  // 无符号操作数的低 32 位结果相同。该结构保留原有两拍延迟与每拍吞吐率，
  // 同时阻止 WB 乘积/转发选择器直接级联到下一条乘法的 DSP 输入。
  val mulFire = exeFire && isMulOp && !brTakenReg
  val mulInputValid = RegNext(mulFire, false.B)
  // mulFire 限定独立的标签流水线；非乘法采样会被忽略。乘积寄存器本身保持
  // 自由运行，使下游 ready 波纹不进入其使能引脚。
  // mul.w 始终读取两个寄存器；直接使用已解析的驻留值，避免 PC/立即数源选择
  // 逻辑进入 DSP。
  val mulSrc1InputR = RegNext(settledRegValue1)
  val mulSrc2InputR = RegNext(settledRegValue2)
  val mulLoLo = RegNext(
    mulSrc1InputR(15, 0) * mulSrc2InputR(15, 0))
  val mulLoHi = RegNext(
    mulSrc1InputR(15, 0) * mulSrc2InputR(31, 16))
  val mulHiLo = RegNext(
    mulSrc1InputR(31, 16) * mulSrc2InputR(15, 0))
  val mulUpper = mulLoLo(31, 16) +& mulLoHi(15, 0) +& mulHiLo(15, 0)
  val mulMerged = Cat(mulUpper(15, 0), mulLoLo(15, 0))
  // 将 WB 乘法类型标签作为八个局部八位数据选择器的低扇出输入。此前一个扇出
  // 为 100 的标签会横跨整个 EXE，并位于 ALU/AGU/DSP 锥之前。乘积采样仍保持
  // 局部，流水线边界和转发优先级均不改变。
  private val wbValueSelect1 =
    Seq.fill(4)(Module(new ResidentSelect8))
  private val wbValueSelect2 =
    Seq.fill(4)(Module(new ResidentSelect8))
  for (group <- 0 until 4) {
    val lo = group * 8
    val hi = lo + 7
    wbValueSelect1(group).io.first := io.wbMulTags(group)
    wbValueSelect1(group).io.front := mulMerged(hi, lo)
    wbValueSelect1(group).io.held := io.wbFwd.data(hi, lo)
    wbValueSelect2(group).io.first := io.wbMulTags(group + 4)
    wbValueSelect2(group).io.front := mulMerged(hi, lo)
    wbValueSelect2(group).io.held := io.wbFwd.data(hi, lo)
  }
  val selectedWbValue1 = Cat(wbValueSelect1.reverse.map(_.io.out))
  val selectedWbValue2 = Cat(wbValueSelect2.reverse.map(_.io.out))
  // 延迟消费者仅在 memWbFire 后一个周期释放，此时匹配的普通结果已驻留在 WB。
  // 读取该现有寄存器，而不在 EXE 中再次采样实时内存响应；后者会绕过 MEM->WB
  // 时序边界。乘法数据继续使用对齐的局部历史副本，使远端 WB 类型标签不进入
  // 其乘积路径。
  liveWbValue1 := selectedWbValue1
  liveWbValue2 := selectedWbValue2
  val mulInputDest = RegNext(ctrl.dest)
  // 输入级必须保留为 fabric FF，避免重现 DSP→选择器→DSP 级联路径。
  dontTouch(mulSrc1InputR)
  dontTouch(mulSrc2InputR)
  dontTouch(mulLoLo)
  dontTouch(mulLoHi)
  dontTouch(mulHiLo)
  io.mulProd := mulMerged

  val branchOp = Mux(
    branchOperandFirst, frontRegs.ctrl.brOp, heldCtrl.brOp)
  val rjEqRkd = branchValue1 === branchValue2
  val brTakenRaw = MuxLookup(branchOp, false.B)(Seq(
    BrOp.beq  -> rjEqRkd,
    BrOp.bne  -> !rjEqRkd,
    BrOp.jirl -> true.B,
    BrOp.bl   -> true.B,
    BrOp.b    -> true.B
  ))
  // 并行计算首周期和保持态分支目标，再在两条进位链之后选择。旧实现会在一个
  // 共享 32 位加法器之前选择 PC/操作数/imm，使 residentOperandFirst 位于九个
  // CARRY4 及已布线重定向路径上的预测比较之前。
  val frontBranchBase = Mux(
    frontRegs.ctrl.brOp === BrOp.jirl,
    frontRegs.regValue1,
    frontRegs.pc)
  val heldBranchBase = Mux(
    heldCtrl.brOp === BrOp.jirl,
    heldWbValue1,
    heldPc)
  val frontBrTarget = frontBranchBase + frontRegs.ctrl.imm
  val heldBrTarget = heldBranchBase + heldCtrl.imm
  private val branchTargetSelect =
    Seq.fill(4)(Module(new ResidentSelect8))
  private val branchTargetSelectLeaf =
    Seq.fill(4)(Module(new ResidentSelectorLeaf))
  for (group <- 0 until 4) {
    val lo = group * 8
    val hi = lo + 7
    branchTargetSelectLeaf(group).io.first := residentOperandFirst
    branchTargetSelectLeaf(group).io.valid := true.B
    branchTargetSelect(group).io.first := branchTargetSelectLeaf(group).io.q
    branchTargetSelect(group).io.front := frontBrTarget(hi, lo)
    branchTargetSelect(group).io.held := heldBrTarget(hi, lo)
  }
  // 将选择保留在两条完整进位链之后。若无此局部边界，Vivado 可能将公共选择器
  // 移到九个 CARRY4 之前。
  val brTarget = Cat(branchTargetSelect.reverse.map(_.io.out))
  val branchPredTaken = Mux(
    branchOperandFirst, frontRegs.predTaken, heldPredTaken)
  val branchPredTarget = Mux(
    branchOperandFirst, frontRegs.predTarget, heldPredTarget)

  // 预测校验：方向错误、目标错误（jirl 的寄存器目标已变化或表项发生别名），
  // 或非分支发生误命中（A 命令上传并改写代码后留下陈旧表项）时重定向。
  val wrongPath = Mux(brTakenRaw,
    !branchPredTaken || branchPredTarget =/= brTarget,
    branchPredTaken)

  // 重定向经过寄存：它在定向后一个周期到达 IF/ID，从而切断定向→取指使能的
  // 组合链（加入缓存后这是本设计的最差路径）。使用 BTB 后，预测正确的分支不会
  // 重定向，因此额外周期只影响真正的误预测（代价从 2 增至 3）。它在分支自身的
  // fire 时寄存（所以重定向周期看到的槽位是错误路径后继，并在下方被杀死；停顿
  // 分支则会在最终传输时重定向）。
  val brTargetReg = Reg(UInt(32.W))
  // 地址模式改写会改变后继取指的物理地址。复用同一条已寄存重定向边界，
  // 清除旧模式下的 IF/ID/EXE 载荷，并从 CSR 后继 PC 按新模式重新取指。
  val redirectNow = (wrongPath || addressModeWrite) &&
    !brTakenReg && valid && ready && io.out.ready
  brTakenReg := redirectNow
  // 仅由 valid 令牌限定此自由运行载荷。不使用 redirectNow 时钟使能，可从每个
  // brTargetReg CE 上移除分支比较、预测和流水线 ready 逻辑，同时在真实重定向时
  // 保持精确的边沿对齐。
  brTargetReg := Mux(brTakenRaw, brTarget, residentPc + 4.U)

  // 输出：驱动握手和 MEM 载荷。重定向周期内槽位保存错误路径后继：不向 MEM
  // 传输、不定向，也不训练。
  io.in.ready := accept
  io.out.valid := valid && ready && !brTakenReg
  io.brCtrl.taken := brTakenReg
  io.brCtrl.target := brTargetReg

  // 每次 EXE->MEM 传输恰好训练一次，但在完整训练载荷到达分布式 RAM 写端口前
  // 将其寄存。这样可从 BTB 写使能锥中移除分支比较/目标和下游 ready 逻辑，且
  // 不延迟上方独立的重定向路径。捕获每次 fire（包括译码出的非分支）可在自修改
  // A 命令上传后继续使陈旧 BTB 表项失效。连续 fire 会生成载荷对齐的连续寄存更新。
  val btbUpdValidReg = RegNext(io.out.fire || sideFire, false.B)
  // 仅由 valid 位限定此载荷，因此自由运行载荷寄存器能保持精确的 fire 周期对齐，
  // 同时使 io.out.fire 的长 ready 锥不进入 66 个寄存器使能。
  val btbUpdPcReg = RegNext(residentPc)
  val btbUpdTakenReg = RegNext(Mux(sideFire, false.B, brTakenRaw))
  val btbUpdIsBranchReg = RegNext(
    Mux(sideFire, false.B, branchOp =/= BrOp.none))
  val btbUpdTargetReg = RegNext(
    Mux(sideFire, residentSequentialNextPc, brTarget))
  dontTouch(btbUpdValidReg)
  dontTouch(btbUpdPcReg)
  dontTouch(btbUpdTakenReg)
  dontTouch(btbUpdIsBranchReg)
  dontTouch(btbUpdTargetReg)
  io.btbUpd.valid := btbUpdValidReg
  io.btbUpd.pc := btbUpdPcReg
  io.btbUpd.taken := btbUpdTakenReg
  io.btbUpd.isBranch := btbUpdIsBranchReg
  io.btbUpd.target := btbUpdTargetReg

  io.out.bits.pc := residentPc
  io.out.bits.aluResult := exeNonShiftResult
  io.out.bits.isLoad := ctrl.isLoad
  io.out.bits.isStore := ctrl.memWe
  io.out.bits.grWe := ctrl.grWe
  io.out.bits.dest := ctrl.dest
  io.out.bits.isMul := isMulOp
  io.out.bits.isShift := isShiftOp
  io.out.bits.isSystem := isCpuCfgOp || isCsrOp
  io.out.bits.systemResult := systemResult

  when(preissueFire) {
    assert(!normalReq,
      "a preissued request must be mutually exclusive with a normal memory request")
    assert(preissueCandidate && io.in.valid && io.dataPort.addrOk &&
      io.dataPort.addr === preissueAddr && io.dataPort.cacheable &&
      io.dataPort.addr(22) && !io.dataPort.wr &&
      io.dataPort.size === 2.U && !io.dataPort.rdSigned &&
      io.dataPort.wstrb === 0.U && io.dataPort.wdata === 0.U,
      "an add-to-load preissue must be an accepted ExtRAM word read")
  }
  assert(!(io.dataPreissue && io.dataNormalReq),
    "a preissued request and a normal resident request are mutually exclusive")
  when(io.dataReplaceWdataFromRead) {
    assert(normalIssue && ctrl.memWe && ctrl.memWidth === MemW.w &&
      io.dataPort.wstrb.andR && lateValue2 && !lateValue1 &&
      io.memFwd.isLoad && io.memWbFire,
      "a preview-read store handoff must be an accepted dependent word store")
  }
  when(sideFire) {
    assert(sidePairCandidate && !sideWritePending && !brTakenReg &&
      !io.out.ready && !io.out.fire,
      "a side issue must replace exactly one blocked non-redirecting EXE head")
    assert(io.in.valid && io.in.bits.pc === residentSequentialNextPc &&
      !residentPredTaken && !io.in.bits.predTaken,
      "a side issue must pair with the exact sequential decoded successor")
    assert(sideLoad && ctrl.dest =/= io.memFwd.dest &&
      !sideOlderDestConflict && cnShiftPair,
      "a shift side issue must preserve all load/side/tail RAW and WAW rules")
  }
  when(sideWritePending && !sideCommit) {
    assert(!exeFire && !accept,
      "tail and younger instructions must not pass an uncommitted side write")
  }
  when(sideCommit) {
    assert(sideWritePending && io.sideWriteReady && io.sideWrite.we,
      "an idle GPRS write port must drain the retained side result")
  }
  assert(!(sideWritePending && normalReq),
    "a retained side write may only own a non-memory tail or a flushed slot")
  when(cnTailShiftBypass && exeFire) {
    assert(cnTailShiftArmedR && ctrl.aluOp(AluOp.sll) &&
      ctrl.src2IsImm && ctrl.imm(4, 0) === 1.U,
      "the completing load shift path is restricted to armed slli.w-by-one")
  }
  // 转发：为 ID 旁路提供写回信息。
  io.fwd.valid := valid && ctrl.grWe
  io.fwd.dest := ctrl.dest
  io.fwd.data := exeAluResult
  // 系统读取结果走独立的 MEM 载荷，和 load 一样在 WB 后才参与旁路。
  io.fwd.isLoad := ctrl.isLoad || isCpuCfgOp || isCsrOp
  io.fwd.isMul := isMulOp
  io.fwd.holdReq := false.B

  // 每个可用的 EXE 命中都跨过局部结果边界。这样会在结构上断开当前完整 ALU 与
  // 后续宽 EXE 载荷 D 多路选择器，包括曾成为布线关键路径的实时 WB 依赖情况。
  // 这不会增加周期：年轻槽位进入的边沿同时由 xResultSample 捕获其生产者。
  def incomingDeferredX(raddr: UInt): Bool = {
    val xHit = io.fwd.valid && io.fwd.dest === raddr && raddr =/= 0.U
    val xAvailable = !io.fwd.isLoad && !io.fwd.isMul
    xHit && xAvailable
  }

  // 在寄存器边界解析新接受的槽位。生产者新旧顺序为 EXE > MEM > WB；不可用的
  // 加载/乘法会遮蔽所有更旧写者，并保持未就绪，直到上方驻留槽位的 WB 路径提供
  // 结果。因此普通转发终止于 exeRegs，而不会在同一周期穿过下一条指令的完整
  // ALU/AGU 逻辑锥。
  def incomingValue(base: UInt, raddr: UInt, wbValue: UInt): UInt = {
    val xHit = io.fwd.valid && io.fwd.dest === raddr && raddr =/= 0.U
    val mHit = io.memFwd.valid && io.memFwd.dest === raddr && raddr =/= 0.U
    val mAvailable = !io.memFwd.isLoad && !io.memFwd.isMul
    val wHit = io.wbFwd.valid && io.wbFwd.dest === raddr && raddr =/= 0.U
    MuxCase(base, Seq(
      (!xHit && mHit && mAvailable) -> io.memFwd.data,
      (!xHit && !mHit && wHit) -> wbValue))
  }
  def incomingLate(raddr: UInt): Bool = {
    val xHit = io.fwd.valid && io.fwd.dest === raddr && raddr =/= 0.U
    val xUnavailable = io.fwd.isLoad || io.fwd.isMul
    val mHit = io.memFwd.valid && io.memFwd.dest === raddr && raddr =/= 0.U
    val mUnavailable = io.memFwd.isLoad || io.memFwd.isMul
    (xHit && xUnavailable) || (!xHit && mHit && mUnavailable)
  }
  def incomingAdvance(raddr: UInt): Bool = {
    val xHit = io.fwd.valid && io.fwd.dest === raddr && raddr =/= 0.U
    val mHit = io.memFwd.valid && io.memFwd.dest === raddr && raddr =/= 0.U
    val mUnavailable = io.memFwd.isLoad || io.memFwd.isMul
    !xHit && mHit && mUnavailable && io.memWbFire
  }
  val incomingBaseLookupEligible = io.in.bits.ctrl.isLoad &&
    !io.in.bits.ctrl.memWe && io.in.bits.ctrl.src2IsImm &&
    io.in.bits.ctrl.imm === 0.U && io.in.bits.ctrl.memWidth === MemW.w &&
    !incomingLate(io.in.bits.ctrl.regAddr1) &&
    !incomingDeferredX(io.in.bits.ctrl.regAddr1)
  val incoming = WireDefault(io.in.bits)
  incoming.regValue1 := incomingValue(
    io.in.bits.regValue1, io.in.bits.ctrl.regAddr1, selectedWbValue1)
  incoming.regValue2 := incomingValue(
    io.in.bits.regValue2, io.in.bits.ctrl.regAddr2, selectedWbValue2)
  // 自由运行的输入边界。仅由 valid 和 residentOperandFirst 携带限定条件；
  // io.in.valid 为低时取得的采样不可见。
  frontRegsD := incoming
  // 乘法输入令牌与所保持乘法的 MEM→WB 边沿对齐。
  val matureMul = io.memFwd.valid && io.memFwd.isMul && io.memWbFire

  when(matureMul) {
    assert(mulInputValid && io.memFwd.dest === mulInputDest,
      "a multiply may leave MEM only with its mature product tag aligned")
  }

  val incomingAdvance1 = io.in.valid &&
    incomingAdvance(io.in.bits.ctrl.regAddr1)
  val incomingAdvance2 = io.in.valid &&
    incomingAdvance(io.in.bits.ctrl.regAddr2)
  val incomingDeferredX1 = io.in.valid &&
    incomingDeferredX(io.in.bits.ctrl.regAddr1)
  val incomingDeferredX2 = io.in.valid &&
    incomingDeferredX(io.in.bits.ctrl.regAddr2)
  val incomingJirlDeferred = io.in.valid &&
    io.in.bits.ctrl.brOp === BrOp.jirl && incomingDeferredX1
  // 官方 CN 地址写法是先执行 `slli.w 偏移, 源值, 2`，再执行
  // `add.w 地址, 0x1c400000, 偏移`。通过连线转发这一精确移位，不让任意
  // ALU/进位结果穿过所有存储体译码器。其他延迟 EXE 结果只跳过可选的提前探测。
  val currentScratchShift2 = ctrl.aluOp(AluOp.sll) && ctrl.src2IsImm &&
    ctrl.imm(4, 0) === 2.U
  val incomingScratchShiftMode = incomingDeferredX2 && currentScratchShift2
  // 32 位数左移两位后仅保留原来的位 29:0。当且仅当保留下来的高十位为零时，
  // 无进位的 Scratch 基址拼接才精确；否则保留通用的寄存移位结果路径。
  val scratchShiftOffsetFits = settledRegValue1(29, 20) === 0.U
  val deferredScratchShift2 = incomingScratchShiftMode &&
    scratchShiftOffsetFits
  val shiftedScratchOffset = Cat(settledRegValue1(19, 0), 0.U(2.W))

  // 保持 EXE > MEM > WB > ID 的转发优先级，且不先构建 32 位多路选择器再比较其
  // 输出。直接在源端局部检测，使转发标签布线不进入 Scratch 探测令牌的寄存器
  // 输入；MEM 现在于 Core 下方提供独立的转发元数据/数据。
  val baseRaddr = io.in.bits.ctrl.regAddr1
  val baseXHit = hitOn(io.fwd, baseRaddr)
  val baseMHit = hitOn(io.memFwd, baseRaddr)
  val baseWHit = hitOn(io.wbFwd, baseRaddr)
  val baseWMultiply = baseWHit && io.wbMulTags(0)
  val baseWOrdinary = baseWHit && !io.wbMulTags(0)
  // MEM 命中的基址保守跳过可选探测。官方热循环的规范基址在 RF/WB 中稳定；
  // 删除 MEM 32 位基址比较可切断 eval-57 的 fwdIsShift -> probe-valid 最差路径。
  // WB 乘积只允许在现有局部寄存边界后被消费者使用。Scratch 提前探测属于可选
  // 加速；遇到 WB 乘法依赖时直接跳过，不把部分积合并和基址比较串成一条路径。
  // 普通 WB 数据可直接读取 wbFwd.data，无需经过乘积选择器。
  val incomingScratchBaseMatches = !baseXHit && !baseMHit &&
    !baseWMultiply && Mux(
    baseWOrdinary,
    io.wbFwd.data === "h1c400000".U,
    io.in.bits.regValue1 === "h1c400000".U)

  val offsetRaddr = io.in.bits.ctrl.regAddr2
  val offsetXHit = hitOn(io.fwd, offsetRaddr)
  val offsetMHit = hitOn(io.memFwd, offsetRaddr)
  val offsetWHit = hitOn(io.wbFwd, offsetRaddr)
  val offsetWMultiply = offsetWHit && io.wbMulTags(4)
  val offsetWOrdinary = offsetWHit && !io.wbMulTags(4)
  // MEM offset 命中只接受专用移位旁带。CN 的第二条随机地址恰好在
  // `slli; store; add` 的 add 接收边沿需要它；普通 MEM ALU 命中只是可选探测，
  // 保守跳过即可，体系结构请求仍走既有路径。
  val offsetMShiftAvailable = offsetMHit && io.memScratchFwdIsShift
  val incomingScratchNormalValue = Mux(
    offsetMShiftAvailable,
    io.memScratchFwdShiftData,
    Mux(!offsetMHit && offsetWOrdinary,
      io.wbFwd.data,
      io.in.bits.regValue2))
  val incomingScratchNormalOffset = incomingScratchNormalValue(21, 0)
  // 使用精确的 0x1c400000 基址时，当且仅当偏移是对齐的无符号 22 位值，32 位
  // 加法才与无进位拼接等价。该证明在驻留预发周期之前捕获。
  val incomingScratchNormalExact =
    incomingScratchNormalValue(31, 22) === 0.U &&
      incomingScratchNormalValue(1, 0) === 0.U
  val incomingScratchOffset = Mux(
    deferredScratchShift2, shiftedScratchOffset, incomingScratchNormalOffset)
  val incomingCtrl = io.in.bits.ctrl
  val incomingPlainScratchAdd = incomingCtrl.aluOp(AluOp.add) &&
    incomingCtrl.grWe && incomingCtrl.dest =/= 0.U &&
    !incomingCtrl.src1IsPc && !incomingCtrl.src2IsImm &&
    !incomingCtrl.src2Is4 && incomingCtrl.brOp === BrOp.none &&
    !incomingCtrl.isLoad && !incomingCtrl.memWe &&
    !incomingCtrl.aluOp(AluOp.mul)
  val incomingScratchBaseValid = io.in.valid &&
    incomingPlainScratchAdd && incomingScratchBaseMatches
  val incomingScratchOffsetValid = deferredScratchShift2 ||
    (!offsetXHit && !offsetWMultiply &&
      (!offsetMHit || offsetMShiftAvailable) &&
      incomingScratchNormalExact)
  val incomingScratchProbeValid =
    incomingScratchBaseValid && incomingScratchOffsetValid
  // 当前没有 EXE 探测拥有元数据时，持续预跟踪稳定的 Decoupled 输入。这样接受
  // 边沿只需推进一个局部所有权令牌；下游 dataOk/ready 波纹不再驱动 11 个存储体
  // 令牌和 165 个存储体局部地址寄存器使能。当前探测会在任何停顿期间冻结其元数据。
  // 少见的紧邻连续探测只会安全跳过可选的提前读取，其普通架构请求保持不变。
  val scratchProbeMetaFree = !scratchOffsetValidR
  val incomingScratchProbeCaptured =
    incomingScratchProbeValid && scratchProbeMetaFree
  val scratchProbeNormalAddressStage =
    Module(new ScratchAddressStage(scratchGeometry))
  scratchProbeNormalAddressStage.io.capture := scratchProbeMetaFree
  scratchProbeNormalAddressStage.io.qualify := true.B
  scratchProbeNormalAddressStage.io.addr :=
    Cat("h071".U(10.W), incomingScratchNormalOffset)
  val scratchProbeShiftAddressStage =
    Module(new ScratchAddressStage(scratchGeometry))
  scratchProbeShiftAddressStage.io.capture := scratchProbeMetaFree
  scratchProbeShiftAddressStage.io.qualify := true.B
  scratchProbeShiftAddressStage.io.addr :=
    Cat("h071".U(10.W), shiftedScratchOffset)
  // 标量分类从 scratchOffsetR 开始，它与 scratchOffsetValidR 在同一边沿捕获。
  // 因此无需穿过实时 MEM/WB 标签优先级多路选择器进入两个预跟踪级。仅保留它们
  // 在物理上复制的存储体内地址副本；这些值必须保持在 BRAM 存储体局部。
  val trackedScratchAddr = Cat("h071".U(10.W), scratchOffsetR)
  val trackedScratchWord =
    scratchOffsetR(scratchGeometry.wordBits + 1, 2)
  val trackedScratchInWindow = if (scratchGeometry.enabled)
    ScratchWindow.contains(trackedScratchAddr, scratchGeometry.words)
  else false.B
  val trackedScratchInPrecise = if (scratchGeometry.preciseWords > 0)
    ScratchWindow.contains(trackedScratchAddr, scratchGeometry.preciseWords)
  else false.B
  val trackedScratchBank = if (scratchGeometry.nBanks > 1)
    (trackedScratchWord >> scratchGeometry.withinBits).asUInt else 0.U
  val trackedScratchBankOh =
    UIntToOH(trackedScratchBank, scratchGeometry.nBanks)
  val trackedScratchWithinByBank = Mux(
    scratchProbeUsesShiftR,
    scratchProbeShiftAddressStage.io.out.withinByBank,
    scratchProbeNormalAddressStage.io.out.withinByBank)
  io.dataScratchProbeMeta.inWindow :=
    scratchOffsetValidR && trackedScratchInWindow
  io.dataScratchProbeMeta.inPrecise :=
    scratchOffsetValidR && trackedScratchInPrecise
  io.dataScratchProbeMeta.word := trackedScratchWord
  io.dataScratchProbeMeta.bankOh := Mux(
    scratchOffsetValidR && trackedScratchInWindow,
    trackedScratchBankOh, 0.U)
  io.dataScratchProbeMeta.withinByBank :=
    trackedScratchWithinByBank

  // 精确匹配标量状态更新优先级。辅助模块赋予 kill 最高优先级，因为后面的
  // brTakenReg 块会在下方 Chisel 状态中覆盖 accept。
  deferredSelLoad := accept
  deferredSelLoadValue1 := incomingDeferredX1
  deferredSelLoadValue2 := incomingDeferredX2
  // DeferredSelectorBit 的 load 优先于 clear；accept 周期即使同时断言 clear，
  // 新载荷也会覆盖旧值。因此无需把完整 ready/accept 锥接到 64 个物理副本的
  // clear 输入。停顿周期仍会在捕获 xResultSample 的同一边沿清除旧选择器。
  deferredSelClear1 := valid && !lateAdvance1 && !liveWb1 && deferredX1
  deferredSelClear2 := valid && !lateAdvance2 && !liveWb2 && deferredX2
  deferredSelKill := brTakenReg
  // 模式位只在没有现存 Scratch 探测所有者时预跟踪稳定的 Decoupled 输入。
  // 接受边沿会同时捕获 scratchOffsetValidR；连续所有者冲突仍按原有规则跳过
  // 可选探测。这样无需让 accept/ready 组合链进入该模式寄存器的数据端。
  when(scratchProbeMetaFree) {
    scratchProbeUsesShiftR := incomingScratchShiftMode
  }
  // 状态更新：锁存新槽位并推进精确的延迟结果令牌。WB 值在 memWbFire 后的完整
  // 周期内有效；若另一源或下游反压使本指令保持，则在有效周期末保存该值，而不
  // 重写驻留操作数保持寄存器。
  when(accept) {
    valid := io.in.valid
    sltOpR := io.in.valid && io.in.bits.ctrl.aluOp(AluOp.slt)
    arithmeticOpR := io.in.valid &&
      (io.in.bits.ctrl.aluOp(AluOp.add) ||
        io.in.bits.ctrl.aluOp(AluOp.sub))
    cnSideSrli1R := io.in.valid && incomingCnSrli1
    cnTailShiftArmedR := io.in.valid && sideFire && cnShiftPair
    baseLookupEligibleR := io.in.valid && incomingBaseLookupEligible
    scratchOffsetValidR := incomingScratchProbeCaptured
    scratchOffsetR := incomingScratchOffset
    // SLT 不直接比较实时 WB 数据。若载荷恰在接受边沿进入 WB，则让既有
    // lateValue 再保持一个周期；operandsPending 会沿 eval-50 的短 ready 结构
    // 阻塞传输，WB 值在该周期末写入 heldWbValue。这样无需给全局 ready 新增
    // 独立的 SLT 条件。
    val incomingSlt = io.in.bits.ctrl.aluOp(AluOp.slt)
    lateValue1 := io.in.valid && (
      (incomingLate(io.in.bits.ctrl.regAddr1) && !incomingAdvance1) ||
        (incomingAdvance1 && incomingSlt))
    lateValue2 := io.in.valid && (
      (incomingLate(io.in.bits.ctrl.regAddr2) && !incomingAdvance2) ||
        (incomingAdvance2 && incomingSlt))
    liveWb1 := io.in.valid && incomingAdvance1
    liveWb2 := io.in.valid && incomingAdvance2
    deferredX1 := incomingDeferredX1
    deferredX2 := incomingDeferredX2
    deferredShift1 := incomingDeferredX1 && isShiftOp
    deferredShift2 := incomingDeferredX2 && isShiftOp
    logicConsumesDeferredShiftR := io.in.valid &&
      (io.in.bits.ctrl.aluOp(AluOp.and) ||
        io.in.bits.ctrl.aluOp(AluOp.or) ||
        io.in.bits.ctrl.aluOp(AluOp.xor))
    jirlDeferredHold := incomingJirlDeferred
  }.elsewhen(valid) {
    when(jirlDeferredHold) {
      jirlDeferredHold := false.B
    }
    when(lateAdvance1) {
      lateValue1 := sltOpR
      liveWb1 := true.B
      deferredShift1 := false.B
    }.elsewhen(liveWb1) {
      lateValue1 := false.B
      liveWb1 := false.B
      deferredShift1 := false.B
    }.elsewhen(deferredX1) {
      deferredX1 := false.B
      deferredShift1 := false.B
    }
    when(lateAdvance2) {
      lateValue2 := sltOpR
      liveWb2 := true.B
      deferredShift2 := false.B
    }.elsewhen(liveWb2) {
      lateValue2 := false.B
      liveWb2 := false.B
      deferredShift2 := false.B
    }.elsewhen(deferredX2) {
      deferredX2 := false.B
      deferredShift2 := false.B
    }
  }

  val incomingResidentOperandFirst = accept && io.in.valid
  residentOperandFirst := incomingResidentOperandFirst
  residentOperandFirstCopies.foreach(_ := incomingResidentOperandFirst)
  residentCtrlFirstCopies.foreach(_ := incomingResidentOperandFirst)
  // 只有已寄存的局部令牌驱动这些 CE。若当前指令在同一边沿离开，任何旧值写入
  // 都无害，因为其后继会在下一周期通过 residentOperandFirst 选择 frontRegs。
  when(captureOperandFirst) {
    heldCtrl := frontRegs.ctrl
    heldPc := frontRegs.pc
    heldPredTaken := frontRegs.predTaken
    heldPredTarget := frontRegs.predTarget
    heldWbValue1 := frontRegs.regValue1
    heldWbValue2 := frontRegs.regValue2
    heldSequentialNextPc := frontSequentialNextPc
  }
  when(liveWb1) { heldWbValue1 := liveWbValue1 }
  when(liveWb2) { heldWbValue2 := liveWbValue2 }
  when(deferredX1) {
    heldWbValue1 := Mux(
      deferredShift1, xShiftResultSample, xResultSample)
  }
  when(deferredX2) {
    heldWbValue2 := Mux(
      deferredShift2, xShiftResultSample, xResultSample)
  }

  when(valid && liveWb1) {
    assert(io.wbFwd.valid && io.wbFwd.dest === ctrl.regAddr1,
      "a live source-1 WB token must retain its matching producer tag")
  }
  when(valid && liveWb2) {
    assert(io.wbFwd.valid && io.wbFwd.dest === ctrl.regAddr2,
      "a live source-2 WB token must retain its matching producer tag")
  }
  when(valid && sltOpR && liveWb1) {
    assert(lateValue1,
      "an SLT source-1 live WB token must retain its ready hold")
  }
  when(valid && sltOpR && liveWb2) {
    assert(lateValue2,
      "an SLT source-2 live WB token must retain its ready hold")
  }
  when(valid) {
    assert(logicConsumesDeferredShiftR ===
      (ctrl.aluOp(AluOp.and) || ctrl.aluOp(AluOp.or) ||
        ctrl.aluOp(AluOp.xor)),
      "the resident deferred-shift consumer class must match its control")
  }
  when(valid && deferredX1) {
    assert(io.memFwd.valid && io.memFwd.dest === ctrl.regAddr1 &&
      !io.memFwd.isLoad && !io.memFwd.isMul,
      "a deferred source-1 EXE token must retain its matching MEM producer")
  }
  when(valid && deferredX2) {
    assert(io.memFwd.valid && io.memFwd.dest === ctrl.regAddr2 &&
      !io.memFwd.isLoad && !io.memFwd.isMul,
      "a deferred source-2 EXE token must retain its matching MEM producer")
  }
  when(valid && deferredShift1) {
    assert(deferredX1,
      "a deferred source-1 shift tag must retain its result token")
  }
  when(valid && deferredShift2) {
    assert(deferredX2,
      "a deferred source-2 shift tag must retain its result token")
  }
  when(residentOperandFirst) {
    assert(valid,
      "the first-resident selector token must qualify a valid instruction")
  }
  when(accept && incomingScratchProbeCaptured) {
    assert(incomingScratchShiftMode === deferredScratchShift2,
      "a captured Scratch shift mode must retain its exact offset proof")
  }
  when(fastScratchShiftAdd) {
    assert(deferredX2 && deferredShift2,
      "the carry-free Scratch add must own its exact deferred shift token")
    assert(valid && currentPlainAdd && scratchOffsetValidR,
      "a Scratch shift-add token must retain its resident ownership proof")
  }
  // 已寄存的重定向会杀死在分支 fire 时进入的错误路径后继。
  when(brTakenReg) {
    valid := false.B
    lateValue1 := false.B
    lateValue2 := false.B
    liveWb1 := false.B
    liveWb2 := false.B
    deferredX1 := false.B
    deferredX2 := false.B
    deferredShift1 := false.B
    deferredShift2 := false.B
    cnSideSrli1R := false.B
    cnTailShiftArmedR := false.B
    logicConsumesDeferredShiftR := false.B
    jirlDeferredHold := false.B
    scratchOffsetValidR := false.B
    scratchProbeUsesShiftR := false.B
    residentOperandFirst := false.B
    residentOperandFirstCopies.foreach(_ := false.B)
    residentCtrlFirstCopies.foreach(_ := false.B)
  }
}
