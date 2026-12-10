package mycpu

import chisel3._
import chisel3.util._

// Cycle N: IF 给出 I 请求 A，ICache 给出 addrOk
// Cycle N 末尾边沿：ICache 锁存 A
// Cycle N + 1: ICache 给出 A 的指令数据 B 和 dataOk (假设 ICache 只需消耗一拍）
// Cycle N + 1 末尾边沿: IF 锁存 B，放入 FIFO 中
class IF extends Module {
  val io = IO(new Bundle {
    // 流水线接口
    val out = Decoupled(new IdData) // 向 ID 输出取指结果（指令 + PC + 预测）
    // 控制接口
    val brCtrl = Input(new BrCtrl) // 来自 EXE 的分支重定向
    // BTB 训练接口（来自 EXE 的分支定向结果）
    val btbUpd = Input(new BtbUpdate) // 来自 EXE 定向的 BTB 训练
    val addressMode = Input(new AddressMode) // CSR.CRMD/DMW 地址模式
    // 外部取指端口
    val instPort = new SramLikeIO // 取指访存端口
  })

  // 状态寄存器。性能监控程序装入 BaseRAM 偏移零，并从比赛启动地址开始执行。
  val fetchPcReg = RegInit("h1c000000".U(32.W)) // 下一个待请求地址
  val iDataPendingReg = RegInit(false.B) // 正在等 dataOk
  val discardReg = RegInit(false.B) // 在途取指已被冲刷，其返回数据需要丢弃
  val ifPcReg = Reg(UInt(32.W)) // 在途取指地址
  val ifPredTakenReg = Reg(Bool()) // 在途取指携带的预测结果
  val ifPredTargetReg = Reg(UInt(32.W))

  // 深度为 2 的寄存 FIFO 是满足以下要求的最小弹性边界：既能每周期接收一次
  // 单周期缓存命中，又能容忍下一次取指已被接受后 ID 撤销 ready。
  val buf0Reg = Reg(new IdData)
  val buf1Reg = Reg(new IdData)
  val bufCountReg = RegInit(0.U(2.W))

  // BTB 始终使用 fetchPcReg 寄存器查询，而不直接使用重定向目标，因此预测逻辑不会
  // 延长 EXE 定向关键路径。已定向的重定向也会先写入 fetchPcReg，再送入 ICache；
  // 稳态预测循环仍保持完整吞吐率。
  val btb = Module(new Btb)
  btb.io.lookupPc := fetchPcReg // 切断
  btb.io.upd := io.btbUpd

  // 分支重定向
  val brCtrlTaken = io.brCtrl.taken
  val brCtrlTarget = io.brCtrl.target

  val dataFire = iDataPendingReg && io.instPort.dataOk
  val enqueue = dataFire && !discardReg && !brCtrlTaken // branch taken 则不入队

  // 将新取回的指令绑成信号束
  val fetchedInst = Wire(new IdData)
  fetchedInst.pc := ifPcReg
  fetchedInst.inst := io.instPort.rdata
  fetchedInst.predTaken := ifPredTakenReg
  fetchedInst.predTarget := ifPredTargetReg

  io.out.valid := bufCountReg =/= 0.U && !brCtrlTaken
  io.out.bits := buf0Reg
  val outFire = io.out.fire

  // 两个寄存器的 FIFO：ICache -> (buf1Reg, buf0Reg) -> ID; 先进buf0Reg
  when(brCtrlTaken) { // 两条指令消失
    bufCountReg := 0.U
  }.elsewhen(enqueue && outFire) { // 一进一出
    buf0Reg := fetchedInst
  }.elsewhen(enqueue) { // 只进不出
      when(bufCountReg === 0.U) {
        buf0Reg := fetchedInst
        bufCountReg := 1.U
      }.elsewhen(bufCountReg === 1.U) {
        buf1Reg := fetchedInst
        bufCountReg := 2.U
      }
  }.elsewhen(outFire) { // 只出不进
    when(bufCountReg === 1.U) {
      bufCountReg := 0.U
    }.elsewhen(bufCountReg === 2.U) {
      buf0Reg := buf1Reg
      bufCountReg := 1.U
    }
  }

  val room = io.out.ready || (bufCountReg =/= 2.U && (!iDataPendingReg || discardReg)) // 下一拍有没有 FIFO room

  io.instPort.req := room && !brCtrlTaken // 一旦 branch taken 丢弃当前拍的 fetchPcReg 请求
  io.instPort.wr := false.B
  io.instPort.size := 2.U
  io.instPort.rdSigned := false.B
  io.instPort.wstrb := 0.U
  io.instPort.wdata := 0.U
  val translatedFetch = AddressTranslation(fetchPcReg, io.addressMode)
  io.instPort.addr := translatedFetch.paddr // 虚拟 PC 保留在前端，端口只发送物理地址
  io.instPort.cacheable := translatedFetch.cacheable
  val addrFire = io.instPort.req && io.instPort.addrOk

  when(addrFire) { // 新请求进入 ICache，标记 pending
    iDataPendingReg := true.B
  }.elsewhen(dataFire) { // 无新请求进入 ICache 且旧请求返回，取消 pending
    iDataPendingReg := false.B
  }

  when(addrFire) {
    // 备份
    ifPcReg := fetchPcReg
    ifPredTakenReg := btb.io.taken
    ifPredTargetReg := btb.io.target
    // 更新fetchPcReg
    fetchPcReg := Mux(btb.io.taken, btb.io.target, fetchPcReg + 4.U)
  }.elsewhen(brCtrlTaken) { fetchPcReg := brCtrlTarget } // 拍后重定向 fetchPcReg

  // 被冲刷的在途取指仍须返回后才能复用槽位，其数据到达时直接丢弃。
  when(dataFire) {
    // 被丢弃的响应已经返回，标记完成使命
    discardReg := false.B
  }.elsewhen(brCtrlTaken && iDataPendingReg) {
    // 冲刷时仍有在途请求，它返回的数据必须丢弃
    discardReg := true.B
  }
}
