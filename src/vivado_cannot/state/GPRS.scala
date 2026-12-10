package mycpu

import chisel3._

class GPRS extends Module {
  val io = IO(new Bundle {
    val readReq = Input(new GprsReadReq)    // 两个读口的地址请求（raddr1/raddr2）
    val readResp = Output(new GprsReadResp) // 两个读口的返回数据（rdata1/rdata2）
    val writeReq = Input(new GprsWriteReq)  // 写口请求（we/waddr/wdata，WB 阶段）
  })

  // LA32R 定义了 r0，但不要求其他体系结构寄存器上电后为零；监控程序会初始化
  // 所有实际使用的启动值。异步读取的 32×32 存储器可映射到 Artix-7 分布式 RAM。
  // 原先的 Reg(Vec(...)) 形式会综合出约一千个带时钟数据触发器和两个宽读选择器；
  // 除浪费 Slice 外，这组无复位寄存器仍会增加 CPU 时钟负载，并主导 ID → EXE
  // 操作数路径。同周期 WB 冒险在 EXE 接收边界处理，阻塞时由 ExeSkid 捕获；
  // 移除重复的写直通选择器，可避免体系结构 WB 结果进入分布式 RAM 读取及下游
  // AGU 路径。
  val gprs = Mem(32, UInt(32.W))

  // Gprs：x0 硬连为零。
  when(io.writeReq.we && (io.writeReq.waddr =/= 0.U)) {
    gprs(io.writeReq.waddr) := io.writeReq.wdata
  }

  val rawRead1 = gprs.read(io.readReq.raddr1)
  val rawRead2 = gprs.read(io.readReq.raddr2)
  io.readResp.rdata1 := Mux(io.readReq.raddr1 === 0.U, 0.U, rawRead1)
  io.readResp.rdata2 := Mux(io.readReq.raddr2 === 0.U, 0.U, rawRead2)
}
