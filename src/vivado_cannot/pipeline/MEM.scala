package mycpu

import chisel3._
import chisel3.util._

// MEM：保持访存槽位、访问 SRAM 并选择写回结果。
class MEM extends Module {
  val io = IO(new Bundle {
    // 流水线接口
    val in = Flipped(Decoupled(new MemData))  // 上游 EXE 输入
    val out = Decoupled(new WbData)            // 向下游 WB 输出
    // 控制接口
    val fwd = Output(new FwdData)              // 转发输出（给 ID 冒险检测 / EXE 操作数捕获）
    val wbFire = Output(Bool())                 // 当前 MEM 项在本边沿进入 WB
    val wbResultSample = Output(UInt(32.W))     // 与 wbFire 同边沿采样的最终非乘法结果
    // 外部数据端口（数据阶段；地址阶段由 EXE 发起）
    val dataOk = Input(Bool())                 // 数据返回有效（访存完成）
    val dataSramRdata = Input(UInt(32.W))      // 数据返回值（已按宽度提取）
    val nonShiftResultSample = Input(UInt(32.W))
    val shiftResultSample = Input(UInt(32.W))
    // Scratch 预探测只需要可用 MEM 移位生产者。直接暴露移位旁带及一个物理
    // 低扇出标签，避免重新经过通用 fwd.data 的移位/非移位结果选择器。
    val scratchFwdIsShift = Output(Bool())
    val scratchFwdShiftData = Output(UInt(32.W))
    val dataBusy = Output(Bool()) // 事务未完成：通知 EXE 延后下一地址相
  })

  // 状态：保持当前 MEM 槽位。未选中的载荷寄存器组持续采样 EXE，而被选寄存器组
  // 保持不变；接收新条目时只翻转一个选择位。这样无需增加流水周期，即可从每个
  // 载荷寄存器时钟使能中移除访存完成 ready 逻辑锥。
  val valid = RegInit(false.B)
  val payloadBank = RegInit(false.B)
  val payload0 = Reg(new MemData)
  val payload1 = Reg(new MemData)
  when(payloadBank) {
    payload0 := io.in.bits
  }.otherwise {
    payload1 := io.in.bits
  }
  val memRegs = Mux(payloadBank, payload1, payload0)
  // 数据阶段：访存操作占用该槽位直到 dataOk 返回。
  val dataPending = RegInit(false.B)
  val acceptingMem = io.in.valid && (io.in.bits.isLoad || io.in.bits.isStore)
  // 移位结果与对应 MemData 标签在同一边沿通过 EXE 自由运行结果寄存器进入。
  // 首个 MEM 周期直接使用该值；若下游阻塞，则捕获一次，防止后续 EXE 采样改变
  // 常驻载荷。
  val shiftFirst = RegInit(false.B)
  val shiftHeld = Reg(UInt(32.W))

  // 流控：本地 Decoupled 握手；访存操作保持到 dataOk。
  val ready = !dataPending || io.dataOk
  val accept = !valid || (ready && io.out.ready)

  // 转发元数据仅 9 位，因此使用专用状态保存，而不通过 payloadBank 选择完整的
  // 双组 MEM 载荷。这样可从 EXE 可选 Scratch 探测中移除该 160 扇出选择器，
  // 同时不会让接收/dataOk 逻辑锥进入第二组 32 位载荷寄存器。
  val fwdGrWe = RegInit(false.B)
  val fwdDest = Reg(UInt(5.W))
  val fwdIsLoad = RegInit(false.B)
  val fwdIsMul = RegInit(false.B)
  val fwdIsShift = RegInit(false.B)
  // 与规范移位标签周期等价，但只服务 EXE 输入边界的一处可选 Scratch 探测。
  // Elaborate 会给生成寄存器补充 DONT_TOUCH，防止 Vivado 将它重新合并回
  // fwdIsShift 的高扇出网络。
  val scratchFwdIsShiftR = RegInit(false.B)
  dontTouch(scratchFwdIsShiftR)
  // 可用的非移位数据通过 EXE 已有结果寄存器到达。若通用调用者对非访存 MEM 槽位
  // 施加反压，则像 shiftHeld 保存移位旁带一样保留首次采样。
  val fwdNonShiftFirst = RegInit(false.B)
  val fwdNonShiftHeld = Reg(UInt(32.W))

  // 非缓存请求特意在地址获准后一周期才从 EXE 前进。因此短延迟非缓存从端可能在
  // 空 MEM 槽位首次接收该操作的同一边沿返回 dataOk；该完成属于新到达操作，
  // 不得使 dataPending 保持置位。若 MEM 正在替换已有访存操作，则 dataOk 属于
  // 旧槽位，新接收操作仍需等待自己的完成信号。
  val incomingDone = !valid && io.dataOk
  dataPending := Mux(accept && io.in.valid, acceptingMem && !incomingDone,
    Mux(io.dataOk, false.B, dataPending))
  // 加载尾部 dataOk 放行：EXE 下一地址阶段可与待处理加载的返回周期重叠；这符合
  // 协议，因为加载 dataOk 来自寄存信号 loadDoneReg/passDoneReg，请求逻辑锥仍由
  // 寄存器驱动。存储尾部仅保留寄存路径：其 dataOk（s1StoreDone）为组合信号，
  // 且实测在此放行无法节省周期。
  io.dataBusy := dataPending && !(io.dataOk && memRegs.isLoad)

  // 输出：驱动握手和 WB 载荷。
  io.in.ready := accept
  io.out.valid := valid && ready
  io.wbFire := io.out.fire

  // 结果：加载数据从从端完成寄存器到达前已完成抽取（DCache/ScratchPad 中的
  // SubWord），因此加载的 memResult 直接来自寄存器，使抽取逻辑锥不进入
  // 转发 → AGU/可缓存性 → ready 路径族（布局布线后的最差路径）。
  val shiftValue = Mux(shiftFirst, io.shiftResultSample, shiftHeld)
  val fwdNonShiftValue = Mux(
    fwdNonShiftFirst, io.nonShiftResultSample, fwdNonShiftHeld)
  val fwdOrdinaryResult = Mux(
    fwdIsShift, shiftValue, fwdNonShiftValue)
  io.scratchFwdIsShift := scratchFwdIsShiftR
  io.scratchFwdShiftData := shiftValue
  val ordinaryResult = Mux(
    memRegs.isSystem,
    memRegs.systemResult,
    Mux(memRegs.isShift, shiftValue, memRegs.aluResult))
  val memResult = Mux(memRegs.isLoad, io.dataSramRdata, ordinaryResult)
  io.wbResultSample := memResult

  io.out.bits.pc := memRegs.pc
  io.out.bits.grWe := memRegs.grWe
  io.out.bits.dest := memRegs.dest
  io.out.bits.result := memResult
  io.out.bits.isMul := memRegs.isMul
  // 转发：向 ID 旁路和 EXE 操作数捕获暴露写回信息。
  io.fwd.valid := valid && fwdGrWe
  io.fwd.dest := fwdDest
  // 加载和乘法结果在整个 MEM 阶段均不可用，因此其 fwd.data 载荷在体系结构上无关。
  // 始终驱动已寄存 ALU 结果而非 memResult；若在该总线上保留 dataSramRdata，
  // 即使 isLoad 会阻止使用该值，仍会形成从当前内存响应穿过 EXE 下一 AGU 再返回
  // SramReqSlice 的虚假物理路径。
  io.fwd.data := fwdOrdinaryResult
  // 加载和乘法结果特意在整个 MEM 阶段保持不可用，包括加载的 dataOk 尾部。
  // 其数值必须先经过已有 WB 寄存器，EXE 才可使用，从结构上切断面向 Core 的
  // 内存响应 → EXE → 下一访存请求时序环路。
  io.fwd.isLoad := fwdIsLoad
  io.fwd.isMul := fwdIsMul
  // isLoad 在请求逻辑锥中的配套信号。dataBusy 仍可在 dataOk 时拉低，使独立请求
  // 与尾部重叠；只有真正的消费者等待 WB。
  io.fwd.holdReq := fwdIsLoad || fwdIsMul

  // 状态更新：切换到已采样被接收 EXE 载荷的寄存器组。
  when(accept) {
    valid := io.in.valid
    shiftFirst := io.in.valid && io.in.bits.isShift
    fwdGrWe := io.in.bits.grWe
    fwdDest := io.in.bits.dest
    fwdIsLoad := io.in.bits.isLoad || io.in.bits.isSystem
    fwdIsMul := io.in.bits.isMul
    fwdIsShift := io.in.bits.isShift
    scratchFwdIsShiftR := io.in.bits.isShift
    fwdNonShiftFirst := io.in.valid && !io.in.bits.isShift
  }.elsewhen(shiftFirst) {
    shiftFirst := false.B
  }
  when(shiftFirst) { shiftHeld := io.shiftResultSample }
  when(!accept && fwdNonShiftFirst) {
    fwdNonShiftFirst := false.B
  }
  when(fwdNonShiftFirst) {
    fwdNonShiftHeld := io.nonShiftResultSample
  }
  when(valid) {
    assert(fwdGrWe === memRegs.grWe && fwdDest === memRegs.dest &&
      fwdIsLoad === (memRegs.isLoad || memRegs.isSystem) &&
      fwdIsMul === memRegs.isMul &&
      fwdIsShift === memRegs.isShift &&
      scratchFwdIsShiftR === memRegs.isShift,
      "dedicated MEM forwarding metadata must match the selected payload")
    when(fwdGrWe && !fwdIsLoad && !fwdIsMul) {
      assert(fwdOrdinaryResult === ordinaryResult,
        "available MEM forwarding data must match its writeback result")
    }
  }
  // valid 清零时所选载荷不可观察，因此每个空槽边沿均可翻转选择位。真实接收仍会
  // 选择在同一边沿采样 io.in.bits 的寄存器组，同时不会让 io.in.valid 穿过该
  // 选择寄存器的 D 输入逻辑锥。
  when(accept) {
    payloadBank := ~payloadBank
  }
}
