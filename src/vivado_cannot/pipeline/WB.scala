package mycpu

import chisel3._
import chisel3.util._

// WB：保持写回槽位并驱动 GPRS/调试输出。
class WB extends Module {
  val io = IO(new Bundle {
    // 流水线接口
    val in = Flipped(Decoupled(new WbData))   // 上游 MEM 输入
    // 控制接口
    val fwd = Output(new FwdData)              // 转发输出（给 EXE 旁路）
    // 外部寄存器堆接口
    val gprsWriteReq = Output(new GprsWriteReq) // 写寄存器请求（we/waddr/wdata）
    // 乘法：来自 EXE 已寄存部分积的低 32 位短合并（乘法位于本级时有效）。
    val mulProd = Input(UInt(32.W))
    // WB 乘法类型标签的物理独立副本：8 份驱动 EXE 字节局部操作数选择器，4 份驱动
    // ExeSkid。它们与 wbRegs 在同一 MEM → WB 边沿采样，并消除一个远端百扇出 Q。
    val mulTagCopies = Output(UInt(12.W))
    // 调试接口
    val debugWbPc = Output(UInt(32.W))         // difftest：写回指令 pc
  })

  // 状态：保持当前 WB 槽位。
  val valid = RegInit(false.B)
  val wbRegs = Reg(new WbData)
  private val wbMulTagCopies =
    Seq.fill(12)(RegNext(io.in.bits.isMul))
  wbMulTagCopies.foreach(dontTouch(_))
  io.mulTagCopies := VecInit(wbMulTagCopies).asUInt

  // 流控：WB 是流水线末端，始终可以接收。
  val accept = true.B
  io.in.ready := accept

  // 写回结果：乘法使用已寄存部分积的短合并；其余操作使用 MEM 选择的结果。
  val wbResult = Mux(wbRegs.isMul, io.mulProd, wbRegs.result)

  // Gprs：驱动寄存器堆写请求。
  val grWeEff = wbRegs.grWe && valid
  io.gprsWriteReq.we := grWeEff
  io.gprsWriteReq.waddr := wbRegs.dest
  io.gprsWriteReq.wdata := wbResult

  // 板级调试仅保留写回 PC。
  io.debugWbPc := wbRegs.pc

  // 转发：向 EXE 旁路暴露写回元数据和普通结果。乘法在此只携带标签，其乘积使用
  // EXE 独立的对齐部分积，避免乘积驱动通用 ALU/AGU 网络。
  io.fwd.valid := grWeEff
  io.fwd.dest := wbRegs.dest
  io.fwd.data := wbRegs.result
  io.fwd.isLoad := false.B
  // EXE 使用这个仅来自寄存器的标签，在发起地址阶段前用一周期捕获乘法产生的
  // 内存基址；乘积数据本身因此不会进入 AGU/缓存/总线控制逻辑。
  io.fwd.isMul := wbRegs.isMul
  io.fwd.holdReq := false.B

  // 状态更新：锁存来自 MEM 的新槽位。
  when(accept) {
    valid := io.in.valid
  }
  when(accept && io.in.valid) {
    wbRegs := io.in.bits
  }
}
