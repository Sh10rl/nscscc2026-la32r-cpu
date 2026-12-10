package mycpu

import chisel3._
import chisel3.util._

// Thinpad SoC 地址译码与 I/D 仲裁
// 地址映射：BaseRAM 0x1c00_0000，ExtRAM 0x1c40_0000，UART 0x1f00_0000
object BusTarget {
  val base = 0.U(2.W)
  val ext = 1.U(2.W)
  val uart = 2.U(2.W)
  val void = 3.U(2.W)

  def decode(addr: UInt): UInt = {
    // RAM 窗口均为 4 MiB，按页号译码
    val page4M = addr(31, 22)
    val isBase = page4M === "h070".U(10.W)
    val isExt = page4M === "h071".U(10.W)
    val isUart = addr(31, 3) === "h1f000000".U(32.W)(31, 3)
    Mux(isBase, base, Mux(isExt, ext, Mux(isUart, uart, void)))
  }
}

class Bus extends Module {
  val io = IO(new Bundle {
    val iPort = Flipped(new SramLikeIO) // 取指主端
    val dPort = Flipped(new SramLikeIO) // 访存主端
    val baseRam = new SramLikeIO // BaseRAM 从端
    val extRam = new SramLikeIO // ExtRAM 从端
    val uart = new SramLikeIO // UART 从端
    // DCache 推测旁路提示
    val dNormalAddr = Input(UInt(32.W))
    val dSpecUse = Input(Bool())
    val dSpecAddr = Input(UInt(32.W))
  })

  // I 侧仅访问 RAM
  val iSel = Mux(io.iPort.addr(22), BusTarget.ext, BusTarget.base)

  // 寄存 D 请求，addrOk 仍由目标从端返回
  val dAddrPendingReg = RegInit(false.B)
  val dWrReg = Reg(Bool())
  val dSizeReg = Reg(UInt(2.W))
  val dSignedReg = Reg(Bool())
  val dWstrbReg = Reg(UInt(4.W))
  val dAddrReg = Reg(UInt(32.W))
  val dWdataReg = Reg(UInt(32.W))
  val dCacheableReg = Reg(Bool())

  // 对已寄存的地址译码
  val dSel = BusTarget.decode(dAddrReg)
  val dCapture = io.dPort.req && !dAddrPendingReg
  val dAccepted = WireDefault(false.B)

  // 请求槽空闲时预采样载荷
  when(!dAddrPendingReg) {
    dWrReg := io.dPort.wr
    dSizeReg := io.dPort.size
    dSignedReg := io.dPort.rdSigned
    dWstrbReg := io.dPort.wstrb
    dAddrReg := Mux(io.dSpecUse, io.dSpecAddr, io.dNormalAddr)
    dWdataReg := io.dPort.wdata
    dCacheableReg := io.dPort.cacheable
  }
  when(dCapture) {
    dAddrPendingReg := true.B
  }.elsewhen(dAccepted) {
    dAddrPendingReg := false.B
  }

  // 校验捕获地址
  when(dCapture) {
    when(io.dSpecUse) {
      assert(
        !io.dPort.wr && io.dPort.size === 2.U &&
          io.dPort.wstrb === 0.U && io.dPort.addr === io.dSpecAddr,
        "a speculative Bus capture must describe the visible word-read request"
      )
    }.otherwise {
      assert(
        io.dPort.addr === io.dNormalAddr,
        "a normal Bus capture hint must match the visible request address"
      )
    }
  }

  // Scala 返回值，不生成硬件
  private final case class RouteResult(
      dAddrFire: Bool,
      iAddrFire: Bool,
      dDataOk: Bool,
      iDataOk: Bool
  )

  // 路由 + 仲裁
  private def route(
      target: SramLikeIO,
      targetId: UInt
  ): RouteResult = {

    // 目标请求
    val dTargetReq = dAddrPendingReg && dSel === targetId
    val iTargetReq = io.iPort.req && iSel === targetId

    // 仲裁 D 优先
    val selectD = dTargetReq
    val selectI = iTargetReq && !selectD
    val targetReq = selectD || selectI

    // 转发获准请求
    target.req := targetReq
    target.wr := Mux(selectD, dWrReg, io.iPort.wr)
    target.size := Mux(selectD, dSizeReg, io.iPort.size)
    target.rdSigned := Mux(selectD, dSignedReg, io.iPort.rdSigned)
    target.wstrb := Mux(selectD, dWstrbReg, io.iPort.wstrb)
    target.addr := Mux(selectD, dAddrReg, io.iPort.addr)
    target.wdata := Mux(selectD, dWdataReg, io.iPort.wdata)
    target.cacheable := Mux(selectD, dCacheableReg, io.iPort.cacheable)

    // 地址握手归属
    val dAddrFire = selectD && target.addrOk
    val iAddrFire = selectI && target.addrOk
    val targetAddrFire = dAddrFire || iAddrFire

    // 记录数据响应归属
    val ownerIsD = RegEnable(selectD, false.B, targetAddrFire)

    // 返回数据响应
    val dDataOk = target.dataOk && ownerIsD
    val iDataOk = target.dataOk && !ownerIsD

    RouteResult(
      dAddrFire = dAddrFire,
      iAddrFire = iAddrFire,
      dDataOk = dDataOk,
      iDataOk = iDataOk
    )
  }

  private val baseRoute = route(io.baseRam, BusTarget.base)
  private val extRoute = route(io.extRam, BusTarget.ext)

  // UART 无须仲裁，有给 uart 的请求一定是 D 请求
  val uartReq = dAddrPendingReg && dSel === BusTarget.uart
  io.uart.req := uartReq
  io.uart.wr := dWrReg
  io.uart.size := dSizeReg
  io.uart.rdSigned := dSignedReg
  io.uart.wstrb := dWstrbReg
  io.uart.addr := dAddrReg
  io.uart.wdata := dWdataReg
  io.uart.cacheable := dCacheableReg
  val uartAddrFire = uartReq && io.uart.addrOk
  val uartDataOk = io.uart.dataOk

  // 寄存 UART 响应以缩短时序路径
  val uartReply = RegNext(uartDataOk, false.B)
  val uartReplyData = RegEnable(io.uart.rdata, 0.U(32.W), uartDataOk)

  // 默认从端：立即接收，下一周期返回 0
  val voidAddrFire = dAddrPendingReg && dSel === BusTarget.void
  val dVoidPend = RegNext(voidAddrFire, false.B)

  // 地址握手
  dAccepted :=
    baseRoute.dAddrFire ||
      extRoute.dAddrFire ||
      uartAddrFire ||
      voidAddrFire
  io.dPort.addrOk := dAccepted
  io.iPort.addrOk :=
    baseRoute.iAddrFire ||
      extRoute.iAddrFire

  // 数据完成
  io.dPort.dataOk :=
    baseRoute.dDataOk ||
      extRoute.dDataOk ||
      uartReply ||
      dVoidPend
  io.iPort.dataOk :=
    baseRoute.iDataOk ||
      extRoute.iDataOk

  io.dPort.rdata := Mux1H(
    Seq(
      baseRoute.dDataOk -> io.baseRam.rdata,
      extRoute.dDataOk -> io.extRam.rdata,
      uartReply -> uartReplyData,
      dVoidPend -> 0.U
    )
  )

  io.iPort.rdata := Mux1H(
    Seq(
      baseRoute.iDataOk -> io.baseRam.rdata,
      extRoute.iDataOk -> io.extRam.rdata
    )
  )
}
