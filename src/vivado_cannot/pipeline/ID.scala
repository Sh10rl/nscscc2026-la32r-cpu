package mycpu

import chisel3._
import chisel3.util._

// ID：保持译码槽位并生成 EXE 载荷。
class ID extends Module {
  val io = IO(new Bundle {
    // 流水线接口
    val in = Flipped(Decoupled(new IdData))  // 上游 IF/skid 输入
    val inDecode = Input(new DecodeInfo)      // 与 in.bits 对齐的预译码结果
    val out = Decoupled(new ExeData)          // 向下游 EXE 输出译码载荷
    // 控制接口
    val flush = Input(Bool())                 // 分支重定向清空
    val exeFwd = Input(new FwdData)           // EXE 转发信息（冒险检测用）
    // 外部寄存器堆接口
    val gprsReadReq = Output(new GprsReadReq)  // 读寄存器请求（rj/rk 地址）
    val gprsReadResp = Input(new GprsReadResp) // 读寄存器返回数据
  })

  // 状态：保持当前 ID 槽位。
  val valid = RegInit(false.B)
  val idRegs = Reg(new IdData)

  // IdSkid 在实时/缓冲选择器之前完成译码，并将所选结果与该载荷一同传递。
  // 在此寄存可保持体系结构流水级边界不变，同时将 bufV 移出译码树。
  val decRegs = Reg(new DecodeInfo)
  val dec = decRegs

  // Gprs：请求源寄存器并使用读取数据。
  io.gprsReadReq.raddr1 := dec.ctrl.regAddr1
  io.gprsReadReq.raddr2 := dec.ctrl.regAddr2

  val regValue1 = io.gprsReadResp.rdata1
  val regValue2 = io.gprsReadResp.rdata2

  // 冒险：若 EXE 持有一条结果尚不可用于紧邻后继指令的操作，则暂停流水线；
  // 加载数据位于 MEM，乘法结果在 MEM 后的乘积寄存器中。
  val exeNeedStall = io.exeFwd.isLoad || io.exeFwd.isMul
  val exeHit1 = io.exeFwd.valid && exeNeedStall && dec.ctrl.regAddr1 =/= 0.U && io.exeFwd.dest === dec.ctrl.regAddr1 &&
    dec.useRjInEx
  // BaseStream 的精确 ld.w -> st.w 数据依赖由 EXE/请求切片在读完成
  // 边沿直接交接。store 地址依赖、字节 store 和乘法生产者仍保持原停顿。
  val wordStoreLoadDataHandoff = dec.ctrl.memWe &&
    dec.ctrl.memWidth === MemW.w && io.exeFwd.isLoad
  val exeHit2 = io.exeFwd.valid && exeNeedStall && dec.ctrl.regAddr2 =/= 0.U && io.exeFwd.dest === dec.ctrl.regAddr2 &&
    (dec.useRkdInEx || dec.useRkdInMem) && !wordStoreLoadDataHandoff
  val loadUse = exeHit1 || exeHit2

  // 流控：本地 Decoupled 握手。
  val ready = !loadUse
  val accept = io.flush || !valid || (ready && io.out.ready)

  // 输出：驱动 EXE 载荷和有效信号。
  io.in.ready := accept
  io.out.valid := valid && ready && !io.flush

  io.out.bits.pc := idRegs.pc
  io.out.bits.ctrl := dec.ctrl
  io.out.bits.regValue1 := regValue1
  io.out.bits.regValue2 := regValue2
  io.out.bits.predTaken := idRegs.predTaken
  io.out.bits.predTarget := idRegs.predTarget

  when(accept) {
    valid := io.in.valid
    // valid 为 false 时内容不可观察。每次接收都捕获数据，可将 io.in.valid
    //（以及 IdSkid.bufV）从该宽寄存器组的时钟使能逻辑锥中移除。
    decRegs := io.inDecode
  }
  when(accept && io.in.valid) {
    idRegs := io.in.bits
  }

  // 冲刷：分支重定向时清除错误路径槽位。
  when(io.flush) {
    valid := false.B
  }
}
