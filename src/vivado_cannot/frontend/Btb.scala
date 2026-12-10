package mycpu

import chisel3._
import chisel3.util._

// EXE 的分支定向结果，用于训练 BTB。
class BtbUpdate extends Bundle {
  val valid = Bool() // 指令恰好一次提交到 MEM（未被冲刷/抑制）
  val pc = UInt(32.W) // 该分支指令的 PC
  val taken = Bool() // 定向结果为跳转
  val isBranch = Bool() // 实际译码为分支；false 用于清除自修改代码陈旧项
  val target = UInt(32.W) // 定向出的跳转目标（taken 时有效）
}

// BTB 深度 64, 宽 55 bit = 20 bit tag + 32 bit target addr + 2 bit counter + 1 bit valid
class Btb extends Module {
  val io = IO(new Bundle {
    val lookupPc = Input(UInt(32.W)) // 查询地址（取指 PC）
    val taken = Output(Bool()) // 预测该地址为跳转（表项命中且计数器处于跳转态）
    val target = Output(UInt(32.W)) // 预测的跳转目标
    val upd = Input(new BtbUpdate) // 来自 EXE 的训练输入
  })

  def idxOf(pc: UInt): UInt = pc(7, 2)
  def tagOf(pc: UInt): UInt = pc(27, 8) // pc(31, 28) 始终是 0001，省略

  val valids = RegInit(VecInit(Seq.fill(64)(false.B)))
  // 标签和目标使用异步读、同步写的 LUTRAM，未初始化内容由 valids 屏蔽。
  val tags = Mem(64, UInt(20.W))
  val targets = Mem(64, UInt(32.W))
  // 00 强不跳、01 弱不跳、10 弱跳转、11 强跳转，未初始化内容由 valids 屏蔽。
  val counters = Mem(64, UInt(2.W))

  val lIdx = idxOf(io.lookupPc)
  val lookupTag = tags.read(lIdx)
  val lookupTarget = targets.read(lIdx)
  val lookupMatch = valids(lIdx) && lookupTag === tagOf(io.lookupPc)
  val lookupCounter = counters.read(lIdx)
  io.taken := lookupMatch && lookupCounter(1)
  io.target := lookupTarget

  def satInc(x: UInt): UInt = Mux(x === 3.U, 3.U, x + 1.U)
  def satDec(x: UInt): UInt = Mux(x === 0.U, 0.U, x - 1.U)

  // 每次 EXE 到 MEM 的传输只训练一次，并按实际跳转结果更新、减弱或清除对应表项。
  val uIdx = idxOf(io.upd.pc)
  val updateTag = tags.read(uIdx)
  val updateCounter = counters.read(uIdx)
  val updateMatch = valids(uIdx) && updateTag === tagOf(io.upd.pc)
  // 计数器只保留一个写口，避免 Vivado 将多个写口对应的 LUTRAM 展开为寄存器。
  val counterWrite = io.upd.valid && io.upd.isBranch && (io.upd.taken || updateMatch)
  val counterNext = Mux(io.upd.taken, Mux(updateMatch, satInc(updateCounter), 2.U), satDec(updateCounter))
  when(counterWrite) { counters.write(uIdx, counterNext) }
  when(io.upd.valid) {
    when(!io.upd.isBranch) { when(updateMatch) { valids(uIdx) := false.B } }
      .elsewhen(io.upd.taken) {
        valids(uIdx) := true.B
        tags.write(uIdx, tagOf(io.upd.pc))
        targets.write(uIdx, io.upd.target)
      }
  }
}
