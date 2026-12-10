package mycpu

import chisel3._
import chisel3.util._

// ExeSkid：位于 ID 与 EXE 之间的单项滑动缓冲区。空闲时为零延迟直通；其上游
// ready 仅由 bufV 驱动，因此 EXE/MEM/数据端口反压会在此终止，不会到达 ID
// 译码寄存器捕获使能。阻塞期间呈现的第一项会保留到 EXE 能够接收。
class ExeSkid extends Module {
  val io = IO(new Bundle {
    val in = Flipped(Decoupled(new ExeData))
    val out = Decoupled(new ExeData)
    val flush = Input(Bool())
    val memFwd = Input(new FwdData)
    val wbFwd = Input(new FwdData)
    // EXE 侧槽在本边沿提交的结果，用于修正同拍直通或缓冲释放载荷。
    val sideWrite = Input(new GprsWriteReq)
    // 与 WB 乘法标签对齐的乘积，与 wbFwd.data 分开传递。
    val wbMulProd = Input(UInt(32.W))
    val wbMulTags = Input(UInt(4.W))
  })

  val buf = Reg(new ExeData)
  val bufV = RegInit(false.B)

  // 较老生产者越过 WB 后，已缓冲译码载荷仍可能留在此处。普通 MEM 转发特意留到
  // EXE 接收边界处理：若条目在生产者位于 MEM 时释放，EXE 可直接看到该寄存生产者；
  // 若一直缓冲到 WB，则在此捕获数值，使其在生产者退休后仍可用。对同一寄存器的
  // 较新 MEM 写入会覆盖较老 WB 写入。
  def captureWb(base: UInt, raddr: UInt): UInt = {
    val memHit = io.memFwd.valid && io.memFwd.dest === raddr && raddr =/= 0.U
    val wbHit = io.wbFwd.valid && io.wbFwd.dest === raddr && raddr =/= 0.U
    val sideHit = io.sideWrite.we && io.sideWrite.waddr === raddr &&
      raddr =/= 0.U
    Mux(sideHit, io.sideWrite.wdata,
      Mux(wbHit && !memHit, wbData, base))
  }
  // 将 WB 乘积/数据选择器拆为四个保留层级的字节局部辅助模块，使 wbFwd.isMul
  // 不再成为跨模块的宽高扇出选择信号。
  private val wbValueSelect =
    Seq.fill(4)(Module(new ResidentSelect8))
  for (group <- 0 until 4) {
    val lo = group * 8
    val hi = lo + 7
    wbValueSelect(group).io.first := io.wbMulTags(group)
    wbValueSelect(group).io.front := io.wbMulProd(hi, lo)
    wbValueSelect(group).io.held := io.wbFwd.data(hi, lo)
  }
  val wbData = Cat(wbValueSelect.reverse.map(_.io.out))
  val capturedBuf = WireDefault(buf)
  capturedBuf.regValue1 := captureWb(buf.regValue1, buf.ctrl.regAddr1)
  capturedBuf.regValue2 := captureWb(buf.regValue2, buf.ctrl.regAddr2)

  // 在首次阻塞边沿也解析 WB 值，否则 WB 脉冲可能在原始 ID 载荷首次进入缓冲区的
  // 同一边沿退休，导致条目稍后释放时保留的操作数已经陈旧。
  val resolvedIncoming = WireDefault(io.in.bits)
  resolvedIncoming.regValue1 := captureWb(
    io.in.bits.regValue1, io.in.bits.ctrl.regAddr1)
  resolvedIncoming.regValue2 := captureWb(
    io.in.bits.regValue2, io.in.bits.ctrl.regAddr2)

  // 缓冲区为空时预采样输入载荷。在直通条目变为阻塞的唯一边沿，捕获内容与原先
  // 下方条件赋值完全相同，但宽 buf 寄存器组的使能现在仅依赖 bufV。这样可从每个
  // buf 时钟使能中移除下游 dataOk/ready 级联，且不增加流水级，也不改变零周期
  // 直通行为。
  when(!bufV) {
    buf := resolvedIncoming
  }

  io.in.ready := !bufV
  io.out.valid := (bufV || io.in.valid) && !io.flush
  // 保留条目仅由缓冲寄存器输出。每个阻塞周期仍会把转发值捕获进 buf，EXE 在接收
  // 边沿再做一次最终解析；这样无需增加释放气泡，即可从缓冲输出路径中移除实时
  // MEM/WB 比较和数据选择器。
  val selectedOut = Mux(bufV, buf, io.in.bits)
  io.out.bits := selectedOut
  val outSideHit1 = io.sideWrite.we &&
    io.sideWrite.waddr === selectedOut.ctrl.regAddr1 &&
    selectedOut.ctrl.regAddr1 =/= 0.U
  val outSideHit2 = io.sideWrite.we &&
    io.sideWrite.waddr === selectedOut.ctrl.regAddr2 &&
    selectedOut.ctrl.regAddr2 =/= 0.U
  io.out.bits.regValue1 := Mux(
    outSideHit1, io.sideWrite.wdata, selectedOut.regValue1)
  io.out.bits.regValue2 := Mux(
    outSideHit2, io.sideWrite.wdata, selectedOut.regValue2)

  when(io.flush) {
    bufV := false.B
  }.elsewhen(bufV) {
    buf.regValue1 := capturedBuf.regValue1
    buf.regValue2 := capturedBuf.regValue2
    when(io.out.ready) { bufV := false.B }
  }.elsewhen(io.in.valid && !io.out.ready) {
    // 已由 WB 解析的 ID 载荷在本边沿于上方完成预采样。实时 MEM 生产者仍会在 EXE
    // 接收时被看到；更晚的 WB 值由缓冲分支捕获。
    bufV := true.B
  }
}
