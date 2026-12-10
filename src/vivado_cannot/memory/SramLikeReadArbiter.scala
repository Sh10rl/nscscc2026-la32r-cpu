package mycpu

import chisel3._
import chisel3.util._

// 面向只读 SramLike 流量的双主端仲裁器。高优先级主端为 ICache，低优先级主端为
// 推测数据预取器。请求已呈现但尚未获得 addrOk 时，其所有者会锁定到请求被接收，
// 防止新到达的高优先级请求撤回载荷。每次地址握手都会捕获响应所有者；按照
// SramLikeIO 要求，旧响应返回可与下一次地址握手重叠。
class SramLikeReadArbiter(
    delayLowPriorityAck: Boolean = false,
    prePresentSameTarget: Boolean = false) extends Module {
  val io = IO(new Bundle {
    val hi = Flipped(new SramLikeIO)
    val lo = Flipped(new SramLikeIO)
    val out = new SramLikeIO
  })

  val lockValid = RegInit(false.B)
  val lockHi = Reg(Bool())
  // 未锁定时，hi.req 本身即可完整决定优先级；若两个主端均无请求，所选载荷不可观察。
  // 若在这个无关场景中加入 !lo.req，会经过完整输出选择器和下游控制器形成一条
  // 虚假的低优先级请求 → 高优先级 addrOk 时序路径。
  val chooseHi = Mux(lockValid, lockHi, io.hi.req)
  val selectedReq = Mux(chooseHi, io.hi.req, io.lo.req)
  val selectedAddr = Mux(chooseHi, io.hi.addr, io.lo.addr)
  // 两个上游主端各自只允许一笔在途事务，仲裁器合并后也必须保持该性质。第二个
  // 所有者只能在上一响应返回的周期启动；旧响应仍使用已寄存所有者，同时捕获新
  // 所有者以对应下一响应。
  val responsePending = RegInit(false.B)
  val responseTargetExt = RegInit(false.B)
  // delayLowPriorityAck 会让已接收的低优先级请求在输入端额外保持一周期。本地记录
  // 该物理授权，防止生产预呈现器把保持的旧请求误认为新地址并锁定；新到达的
  // 高优先级请求不受影响。
  val delayedLowAck = if (delayLowPriorityAck) RegInit(false.B) else false.B
  val suppressAcceptedLowHold = if (delayLowPriorityAck)
    delayedLowAck && !chooseHi else false.B
  val issueSelectedReq = selectedReq && !suppressAcceptedLowHold
  // 启用连续读取的 Thinpad SramCtrl 必须等到当前读数据周期，才能接收针对同一物理
  // SRAM 的下一请求。因此在该生产专用约定下，预先呈现保持中的同目标请求是安全的：
  // addrOk 仍与旧响应同时出现，但请求不再组合依赖 dataOk。不同目标仍被抑制，
  // 确保该单所有者仲裁器不会同时拥有两个在途响应。通用/恒就绪从端将
  // prePresentSameTarget 保持为 false，从而保留原行为。
  val sameTargetPrePresent = if (prePresentSameTarget)
    issueSelectedReq && selectedAddr(22) === responseTargetExt
  else false.B
  val canIssue = if (prePresentSameTarget)
    !responsePending || sameTargetPrePresent
  else
    !responsePending || io.out.dataOk

  io.out.req := issueSelectedReq && canIssue
  io.out.wr := Mux(chooseHi, io.hi.wr, io.lo.wr)
  io.out.addr := selectedAddr
  io.out.size := Mux(chooseHi, io.hi.size, io.lo.size)
  io.out.rdSigned := Mux(chooseHi, io.hi.rdSigned, io.lo.rdSigned)
  io.out.wdata := Mux(chooseHi, io.hi.wdata, io.lo.wdata)
  io.out.wstrb := Mux(chooseHi, io.hi.wstrb, io.lo.wstrb)
  io.out.cacheable := Mux(chooseHi, io.hi.cacheable, io.lo.cacheable)

  val fire = io.out.req && io.out.addrOk
  val lowPhysicalFire = fire && !chooseHi
  // 生产 BaseStream 端口可在物理 SRAM 握手后一周期观察到授权。responsePending
  // 已在中间周期抑制保持的请求，而官方 RW4 控制器不会在 BaseStream 进入 fData
  // 前返回数据。这样可在本地一位边界处切断 DCache/ICache/总线接收逻辑锥，
  // 且不改变任何物理请求边沿或响应所有者。
  val lowVisibleFire = if (delayLowPriorityAck) {
    delayedLowAck := lowPhysicalFire
    dontTouch(delayedLowAck)
    delayedLowAck
  } else lowPhysicalFire
  when(!lockValid && issueSelectedReq && canIssue && !io.out.addrOk) {
    lockValid := true.B
    lockHi := chooseHi
  }.elsewhen(lockValid && fire) {
    lockValid := false.B
  }

  val responseHi = RegEnable(chooseHi, false.B, fire)
  when(fire) { responseTargetExt := selectedAddr(22) }
  when(io.out.dataOk) { responsePending := false.B }
  when(fire) { responsePending := true.B }
  io.hi.addrOk := fire && chooseHi
  io.lo.addrOk := lowVisibleFire
  io.hi.dataOk := io.out.dataOk && responseHi
  io.lo.dataOk := io.out.dataOk && !responseHi
  io.hi.rdata := io.out.rdata
  io.lo.rdata := io.out.rdata

  when(io.hi.req) { assert(!io.hi.wr, "read arbiter hi port received a write") }
  when(io.lo.req) { assert(!io.lo.wr, "read arbiter lo port received a write") }
  if (delayLowPriorityAck) {
    when(lowVisibleFire) {
      assert(!(io.out.dataOk && !responseHi),
        "a low-priority response arrived before the delayed grant was consumed")
    }
  }
  if (prePresentSameTarget) {
    when(responsePending && sameTargetPrePresent && io.out.addrOk) {
      assert(io.out.dataOk,
        "a pre-presented same-target request was accepted before the old response")
    }
  }
}
