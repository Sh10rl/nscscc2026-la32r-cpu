package mycpu

import chisel3._
import chisel3.util._

class ALU extends Module {
  val io = IO(new Bundle {
    val aluOp = Input(UInt(AluOp.W.W)) // ALU 操作类型（独热码）
    val aluSrc1 = Input(UInt(32.W))    // 逻辑运算操作数 1
    val aluSrc2 = Input(UInt(32.W))    // 逻辑运算操作数 2
    // 算术、比较和移位操作使用已经过本地延迟结果捕获的操作数；
    // 逻辑操作仍通过 aluSrc1/2 保留无气泡的移位转发路径。
    val settledSrc1 = Input(UInt(32.W))
    val settledSrc2 = Input(UInt(32.W))
    val shiftAmount = Input(UInt(5.W)) // 独立移位量，避免通用 src2 宽多路选择器
    val shiftResult = Output(UInt(32.W))
    // 不经过加减进位链的逻辑、LUI 和 SLT 结果。EXE 自行维护前台与暂存
    // 算术通道，其余非移位操作使用此输出，从而在保留独立 ALU 接口的同时，
    // 允许综合器删除 ThinpadCore 层次中未使用的 ALU 加法器。
    val simpleResult = Output(UInt(32.W))
    val nonShiftResult = Output(UInt(32.W))
    val aluResult = Output(UInt(32.W)) // 运算结果
  })

  val opAdd = io.aluOp(AluOp.add)
  val opSub = io.aluOp(AluOp.sub)
  val opAnd = io.aluOp(AluOp.and)
  val opOr = io.aluOp(AluOp.or)
  val opXor = io.aluOp(AluOp.xor)
  val opSll = io.aluOp(AluOp.sll)
  val opSrl = io.aluOp(AluOp.srl)
  val opLui = io.aluOp(AluOp.lui)
  val opSlt = io.aluOp(AluOp.slt)

  // 加法和减法共用的加法器通路。
  val adderB = Mux(opSub, ~io.settledSrc2, io.settledSrc2)
  val adderCin = opSub.asUInt
  val adderFull = Cat(0.U(1.W), io.settledSrc1) +&
    Cat(0.U(1.W), adderB) +& adderCin
  val adderResult = adderFull(31, 0)

  val andResult = io.aluSrc1 & io.aluSrc2
  val orResult = io.aluSrc1 | io.aluSrc2
  val xorResult = io.aluSrc1 ^ io.aluSrc2

  // 让 Vivado 推导原生 32 位桶形移位结构。显式拆分为 4:1/4:1/2:1 虽然
  // 降低了名义 LUT 深度，却会把共享结果逻辑锥分散到器件各处，使布局布线后
  // 依赖乘法结果的 ALU 路径更差。以下表达式保持相同周期和全部 32 种移位量，
  // 同时恢复在官方默认流程下更易布线的实现形态。
  val sllResult = (io.settledSrc1 << io.shiftAmount)(31, 0)
  val srResult = io.settledSrc1 >> io.shiftAmount
  val isShift = opSll || opSrl
  val shiftResult = Mux(opSll, sllResult, srResult)

  val luiResult = io.aluSrc2
  val sltResult = Cat(0.U(31.W),
    (io.settledSrc1.asSInt < io.settledSrc2.asSInt))

  // mul.w 绕过此结果多路选择器：EXE 寄存操作数和乘积低位，
  // 随后由 WB 选择已寄存的低 32 位结果。

  // 避免进位链结果进入宽独热或树。译码阶段只会置零或恰好置位一个 ALU 操作位，
  // 因此算术结果可使用浅层末级多路选择器，非算术操作仍保留独热选择。
  val isArithmetic = opAdd || opSub
  // 避免桶形移位器输出进入宽独热逻辑树。布局布线后的关键路径原本需要先穿过
  // 桶形移位器，再经过逻辑、SLT 和算术结果选择器。译码采用独热码，因此独立的
  // 移位分支在功能上完全等价，并能在不改变延迟周期的前提下移除无关选择层级。
  val logicResult =
    (Fill(32, opAnd) & andResult) |
    (Fill(32, opOr) & orResult) |
    (Fill(32, opXor) & xorResult) |
    (Fill(32, opLui) & luiResult)
  val simpleResult = Mux(opSlt, sltResult, logicResult)
  val nonArithmeticResult = Mux(isShift, shiftResult, simpleResult)
  val nonShiftResult = Mux(isArithmetic, adderResult, simpleResult)

  io.shiftResult := shiftResult
  io.simpleResult := simpleResult
  io.nonShiftResult := nonShiftResult
  io.aluResult := Mux(isArithmetic, adderResult, nonArithmeticResult)
}
