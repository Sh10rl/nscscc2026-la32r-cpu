package mycpu

import chisel3._
import chisel3.util._

// 位于 0x1f00_0000、供性能监控程序使用的最小 16550 寄存器外壳：
// +0 为 RBR/THR，+3 为 LCR（DLAB），+5 为 LSR（第 0 位 DR、第 5 位 THRE）。
// 字节复制到全部四条通道，使 MEM 的通道抽取适用于任意字节地址。
class Uart16550 extends Module {
  val io = IO(new Bundle {
    val bus = Flipped(new SramLikeIO)  // SramLike 从口（Flipped）
    // 发送引擎
    val txStart = Output(Bool())       // 发送启动（触发 TX 引擎）
    val txData = Output(UInt(8.W))     // 发送字节数据
    val txBusy = Input(Bool())         // 发送忙标志（TX 引擎输入）
    // 接收引擎
    val rxReady = Input(Bool())        // 接收就绪单周期脉冲（此时 rxData 有效）
    val rxClear = Output(Bool())       // 接收清除（清 RX 引擎就绪标志）
    val rxData = Input(UInt(8.W))      // 接收字节数据
  })

  val rbr = RegInit(0.U(8.W)) // 初始化后，写确认的 rdata 不得为 X
  val drdy = RegInit(false.B)
  // LCR.DLAB：置位时，偏移 0/1 访问被忽略的除数锁存器。Supervisor 初始化会在此
  // 写入 DLL=0x0e，该写入不得落到 THR。
  val dlab = RegInit(false.B)

  // 新出现的 MMIO 请求先稳定一个完整时钟周期，再捕获载荷。在 250 MHz 下，
  // 布局布线后的总线地址 → reqOff 路径可能晚于首个采样边沿到达，即使 req 本身
  // 按时到达。在该边沿捕获可能把 LSR 偏移 +5 误采成其他寄存器，导致 WRITESERIAL
  // 永久轮询。总线会保持所有字段直到 addrOk，因此稳定态为 addr/wr/wdata 提供
  // 完整周期，捕获态将其存入本地，随后发射态才确认请求。UART 延迟不在任何计时
  // 内核范围内。
  val sIdle :: sSettle :: sFire :: Nil = Enum(3)
  val reqState = RegInit(sIdle)
  val reqWr = Reg(Bool())
  val reqOff = Reg(UInt(3.W))
  val reqWdata = Reg(UInt(8.W))
  switch(reqState) {
    is(sIdle) {
      when(io.bus.req) {
        reqState := sSettle
      }
    }
    is(sSettle) {
      reqWr := io.bus.wr
      reqOff := io.bus.addr(2, 0)
      reqWdata := io.bus.wdata(7, 0)
      reqState := sFire
    }
    is(sFire) {
      reqState := sIdle
    }
  }
  // sFire 证明总线已在稳定和捕获阶段持续保持事务；所有 UART 副作用均只由本地
  // 载荷驱动。
  val fire = reqState === sFire
  val pend = RegNext(fire, false.B)
  io.bus.addrOk := fire
  io.bus.dataOk := pend

  val isData = reqOff === 0.U
  val isLcr = reqOff === 3.U
  when(fire && reqWr && isLcr) {
    dlab := reqWdata(7)
  }

  // 读取数据寄存器会消费该字节；先清零，同周期 rxReady 具有更高优先级。
  when(fire && !reqWr && isData && !dlab) {
    drdy := false.B
  }
  when(io.rxReady) {
    rbr := io.rxData
    drdy := true.B
  }
  io.rxClear := io.rxReady // 立即清除引擎标志，rbr 保留接收数据

  // 软件观察到 LSR 第 5 位后，写数据寄存器会启动发送器。该启动寄存一周期：
  // 组合 txStart/txData 会使异步引擎的 CE/D 挂在实时总线请求逻辑锥上
  //（EXE AGU → DCache 直通 → 总线译码），形成最差路径端点。115200 波特下引擎
  // 无法感知一个周期差异；轮询—写入—轮询流程最早也会在存储接收两周期后采样
  // LSR/状态，此时 txBusy 已经拉高。
  io.txStart := RegNext(
    fire && reqWr && isData && !dlab, false.B)
  io.txData := RegEnable(reqWdata, fire)


  val lsr = Cat(0.U(2.W), !io.txBusy, 0.U(4.W), drdy)
  val rByte = Mux(reqOff === 5.U, lsr, rbr)
  io.bus.rdata := Fill(4, rByte)

  when(reqState =/= sIdle) {
    assert(io.bus.req,
      "the Bus must hold a UART request through settle and delayed grant")
  }
}
