package mycpu

import chisel3._
import chisel3.util._

// SramCtrl：可配置异步 SRAM 控制器。
// - 读取在 sRead 的数据/dataOk 周期前恰好经历 readWait 个额外地址访问周期；
//   readWait=0 时直接进入 sRead。
// - 写入依次经历建立阶段、恰好 writePulse 个 WE 低电平周期以及保持阶段。
//   地址、数据和字节使能在接收时捕获；CE/OE/WE/dataOe 由 stateNext 寄存译码，
//   因此异步引脚保持稳定。
// - chainReads 允许在 sRead 的 dataOk 周期接收新请求，消除重新进入空闲态的气泡，
//   同时保持每笔请求配置的等待周期。
// - chainWrites 允许在 sWrHold 中接收写请求，但仅限连续写入：此时 WE 已为高，
//   地址和数据在接收边沿重新寄存，建立阶段会在下一写脉冲前重新确保地址稳定。
//   读取仍需绕经 sIdle，以保留总线换向间隔。连续写入按建立/脉冲/保持运行，
//   不插入额外空闲周期。ThinpadCore 同时启用两种连续模式，并为每片芯片独立选择
//   等待与脉冲参数。
class SramCtrl(chainReads: Boolean = false, readWait: Int = 0,
               chainWrites: Boolean = false,
               writePulse: Int = 1) extends Module {
  require(readWait >= 0, "readWait must be non-negative")
  require(writePulse >= 1, "writePulse must be at least one cycle")
  val io = IO(new Bundle {
    val bus = Flipped(new SramLikeIO)  // SramLike 从口（Flipped）
    // 引脚级接口（三态由 Verilog 顶层处理）。
    val ramAddr = Output(UInt(20.W))   // SRAM 地址（字地址，4MB 内字索引）
    val ramDout = Output(UInt(32.W))   // 写数据输出（写入 SRAM）
    val ramDin = Input(UInt(32.W))     // 读数据输入（来自 SRAM）
    val ramDataOe = Output(Bool())     // 数据总线输出使能（高有效，驱动三态）
    val ramCeN = Output(Bool())        // 片选，低有效
    val ramOeN = Output(Bool())        // 输出使能，低有效
    val ramWeN = Output(Bool())        // 写使能，低有效（WE 脉冲）
    val ramBeN = Output(UInt(4.W))     // 字节使能，低有效（每位对应一字节）
  })

  // addrOk 只由状态机状态和已寄存限定信号 delayedWriteReq 驱动，绝不依赖实时
  // req/地址逻辑锥。启用连续读取后，sRead 可接收任意请求：后续读取继续流式执行，
  // 写入则绕经 sWrTurn，使 SRAM 先释放数据总线。
  val sIdle :: sRead :: sReadW :: sWrTurn :: sWrSetup :: sWrPulse :: sWrHold :: Nil = Enum(7)
  val state = RegInit(sIdle)
  private val readCountWidth = log2Ceil((readWait max 1) + 1) max 1
  private val writeCountWidth = log2Ceil(writePulse + 1) max 1
  val readWaitLeft = RegInit(0.U(readCountWidth.W))
  val writePulseLeft = RegInit(0.U(writeCountWidth.W))
  // 连续写接收条件通过寄存器采样 wr；若让实时 wr（数据侧请求逻辑锥信号）进入
  // addrOk，会把该逻辑锥耦合到指令侧总线授权 → IF 发出路径，实测损失 1.6 ns。
  // 连续排空会从脉冲周期开始保持 req/wr，因此保持周期内 RegNext(wr) 已为高；
  // 若写请求刚好在 sWrHold 才出现，则仍像原来一样经过 sIdle 等待。
  val delayedWriteReq = RegNext(io.bus.req && io.bus.wr, false.B)
  val acceptState = state === sIdle || (chainReads.B && state === sRead) ||
    (chainWrites.B && state === sWrHold && delayedWriteReq)
  val accept = acceptState && io.bus.req
  val readEntry = if (readWait > 0) sReadW else sRead
  val stateNext = WireDefault(state)
  switch(state) {
    is(sIdle) { when(io.bus.req) { stateNext := Mux(io.bus.wr, sWrSetup, readEntry) } }
    is(sReadW) {
      stateNext := Mux(readWaitLeft === 1.U, sRead, sReadW)
    }
    is(sRead) {
      stateNext := Mux(accept, Mux(io.bus.wr, sWrTurn, readEntry), sIdle)
    }
    is(sWrTurn) { stateNext := sWrSetup }
    is(sWrSetup) { stateNext := sWrPulse }
    is(sWrPulse) {
      stateNext := Mux(writePulseLeft === 1.U, sWrHold, sWrPulse)
    }
    is(sWrHold) { stateNext := Mux(accept, sWrSetup, sIdle) }
  }
  state := stateNext
  if (readWait > 0) {
    // 控制器就绪时预装计数器。写请求或空闲就绪周期无法观察该计数器；已接收读取
    // 看到的常量与原来相同，同时请求/所有者逻辑锥不再进入计数器输入。
    when(acceptState) {
      readWaitLeft := readWait.U
    }.elsewhen(state === sReadW && readWaitLeft =/= 0.U) {
      readWaitLeft := readWaitLeft - 1.U
    }
  }
  when(state === sWrSetup) {
    writePulseLeft := writePulse.U
  }.elsewhen(state === sWrPulse && writePulseLeft =/= 0.U) {
    writePulseLeft := writePulseLeft - 1.U
  }
  // 只要控制器就绪就采样载荷，而非仅在 req 有效时采样。无请求的就绪周期中，
  // 上述所有状态都会转入 sIdle，此时全部 SRAM 控制无效，因此该采样不可观察。
  // 在真实接收边沿，捕获载荷与原来完全相同，随后 acceptState 拉低，寄存器在访问
  // 期间保持。将 req 移出这些使能，可在 SRAM 载荷触发器前切断较长的 CPU 请求/
  // 总线逻辑锥，而不改变任何协议周期。
  val addrReg = RegEnable(io.bus.addr(21, 2), acceptState) // 4 MiB 范围内的字索引
  val doutReg = RegEnable(io.bus.wdata, acceptState)
  val beNReg = RegEnable(
    Mux(io.bus.wr, ~io.bus.wstrb, 0.U(4.W)), acceptState)

  // 控制引脚：对下一状态进行寄存译码，避免毛刺。
  io.ramCeN := RegNext(stateNext === sIdle || stateNext === sWrTurn, true.B)
  io.ramOeN := RegNext(stateNext =/= sRead && stateNext =/= sReadW, true.B)
  io.ramWeN := RegNext(stateNext =/= sWrPulse, true.B)
  io.ramDataOe := RegNext(
    stateNext === sWrSetup || stateNext === sWrPulse || stateNext === sWrHold,
    false.B)
  io.ramAddr := addrReg
  io.ramDout := doutReg
  io.ramBeN := beNReg

  io.bus.addrOk := acceptState
  io.bus.dataOk := state === sRead || state === sWrHold
  io.bus.rdata := io.ramDin
}
