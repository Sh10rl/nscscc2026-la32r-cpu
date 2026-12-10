package mycpu

import chisel3._
import chisel3.util._

// IdSkid：位于 IF 与 ID 之间的单项滑动缓冲区，仅用于改善时序。IF 发出逻辑使用
// in.ready；若没有该缓冲区，此信号将包含完整下游 ready 级联（ID → EXE → MEM →
// 缓存 dataOk）。此处 in.ready 只取决于寄存状态 !bufV，因此级联终止于本模块
// 触发器。数据以零附加延迟直通，缓冲区只在首次暂停周期捕获在途条目。
class IdSkid extends Module {
  val io = IO(new Bundle {
    val in = Flipped(Decoupled(new IdData))  // 来自 IF 的输入
    val out = Decoupled(new IdData)           // 输出到 ID
    val outDecode = Output(new DecodeInfo)    // 与 out 当前条目严格对齐的译码结果
    val flush = Input(Bool()) // 分支重定向：丢弃缓存条目
  })

  val buf = Reg(new IdData)
  val decodeBuf = Reg(new DecodeInfo)
  val bufV = RegInit(false.B)

  // 在滑动选择器前译码实时条目；若该条目必须保留，则将 DecodeInfo 与载荷一同保存。
  // 因此 bufV 在两个已译码值之间选择，而不是位于完整译码树之前，从而保留零延迟直通。
  val liveDecoder = Module(new Decoder)
  liveDecoder.io.inst := io.in.bits.inst

  // 槽位为空时预采样；只有 bufV 赋予采样值有效含义，因此这些宽寄存器具有本地使能，
  // 同时仍能精确捕获在同一边沿转为阻塞的条目。
  when(!bufV) {
    buf := io.in.bits
    decodeBuf := liveDecoder.io.out
  }

  io.in.ready := !bufV
  io.out.valid := (bufV || io.in.valid) && !io.flush
  io.out.bits := Mux(bufV, buf, io.in.bits)
  io.outDecode := Mux(bufV, decodeBuf, liveDecoder.io.out)

  when(io.flush) {
    bufV := false.B
  }.elsewhen(bufV) {
    when(io.out.ready) { bufV := false.B }
  }.elsewhen(io.in.valid && !io.out.ready) {
    bufV := true.B
  }
}
