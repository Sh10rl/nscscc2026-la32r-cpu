package mycpu

import chisel3._
import chisel3.util._

// 指令译码生成的 ID 控制接口。
class DecodeInfo extends Bundle {
  val ctrl = new DecCtrl // 传递到 EXE 的共享控制信号。

  // 仅供译码阶段使用的字段，不传入 EXE 流水级。
  val srcRegIsRd = Bool()
  val dstIsR1 = Bool()
  val useRjInEx = Bool()
  val useRkdInEx = Bool()
  val useRkdInMem = Bool()
}

object AluOp {
  val add  = 0
  val sub  = 1
  val and  = 2
  val or   = 3
  val xor  = 4
  val sll  = 5
  val srl  = 6
  val lui  = 7
  val mul  = 8
  val slt  = 9
  val W    = 10
  val IndexW = 4
  val none = 15 // 无 ALU 操作（分支及 b 指令）
}

object BrOp {
  val W = 3
  val none = 0.U(W.W)
  val beq  = 1.U(W.W)
  val bne  = 2.U(W.W)
  val b    = 3.U(W.W)
  val bl   = 4.U(W.W)
  val jirl = 5.U(W.W)
}

object ImmType {
  val i12s = 0.U(3.W) // imm12 符号扩展（默认）
  val i12z = 1.U(3.W) // imm12 零扩展（andi/ori）
  val ui5  = 2.U(3.W) // ui5 零扩展（slli/srli）
  val i20  = 3.U(3.W) // 拼接 {i20, 12'b0}（lu12i/pcaddu12i）
  val br26 = 4.U(3.W) // 26 位分支偏移（b/bl）
  val br16 = 5.U(3.W) // 16 位分支偏移（beq/bne/jirl）
  val csr14 = 6.U(3.W) // CSR 编号零扩展
}

object MemW {
  val W = 1
  val w = 0.U(W.W)
  val b = 1.U(W.W)
}

object SysOp {
  val W = 2
  val none   = 0.U(W.W)
  val cpucfg = 1.U(W.W)
  val csr    = 2.U(W.W)
  val cacop  = 3.U(W.W)
}

class Decoder extends Module {
  val io = IO(new Bundle {
    val inst = Input(UInt(32.W))       // 输入待译码指令
    val out = Output(new DecodeInfo)   // 输出译码信息（控制信号 + 译码字段）
  })

  val inst = io.inst

  // 为提高译码表可读性定义的简写常量。
  val Y = 1.U(1.W)
  val N = 0.U(1.W)
  // ALU 操作索引，查表后转换为紧凑独热码。
  def A(x: Int) = x.U(AluOp.IndexW.W)
  val A_N = A(AluOp.none)
  val A_ADD = A(AluOp.add); val A_SUB = A(AluOp.sub)
  val A_AND = A(AluOp.and)
  val A_OR  = A(AluOp.or);  val A_XOR = A(AluOp.xor)
  val A_SLL = A(AluOp.sll); val A_SRL = A(AluOp.srl)
  val A_LUI = A(AluOp.lui)
  val A_MUL = A(AluOp.mul)
  val A_SLT = A(AluOp.slt)
  // 分支操作（3 位）。
  val B_N = BrOp.none
  val B_EQ = BrOp.beq; val B_NE = BrOp.bne
  val B_B = BrOp.b; val B_BL = BrOp.bl; val B_JI = BrOp.jirl
  // 访存宽度（1 位：字/字节）。
  val M_W = MemW.w; val M_B = MemW.b
  // 立即数类型（3 位）。
  val I_12S = ImmType.i12s; val I_12Z = ImmType.i12z
  val I_U5 = ImmType.ui5; val I_20 = ImmType.i20
  val I_B26 = ImmType.br26; val I_B16 = ImmType.br16
  val I_CSR = ImmType.csr14

  // 字段：                         grWe memWe isLoad s1Pc s2Imm s2Is4 sRIsRd dIsR1  aluOp brOp  mW  uRj uRkd uRkdM immTy
  val default =                List(N,   N,    N,     N,   N,    N,    N,     N,     A_N,  B_N,  M_W, N,  N,   N,    I_12S)
  val table = Array(
    // 寄存器—寄存器 ALU 指令。
    BitPat("b00000000000100000???????????????") -> List(Y, N, N, N, N, N, N, N, A_ADD,  B_N, M_W, Y, Y, N, I_12S), // 指令 add.w
    BitPat("b00000000000100010???????????????") -> List(Y, N, N, N, N, N, N, N, A_SUB,  B_N, M_W, Y, Y, N, I_12S), // 指令 sub.w
    BitPat("b00000000000101001???????????????") -> List(Y, N, N, N, N, N, N, N, A_AND,  B_N, M_W, Y, Y, N, I_12S), // 指令 and
    BitPat("b00000000000101010???????????????") -> List(Y, N, N, N, N, N, N, N, A_OR,   B_N, M_W, Y, Y, N, I_12S), // 指令 or
    BitPat("b00000000000101011???????????????") -> List(Y, N, N, N, N, N, N, N, A_XOR,  B_N, M_W, Y, Y, N, I_12S), // 指令 xor
    BitPat("b00000000000100100???????????????") -> List(Y, N, N, N, N, N, N, N, A_SLT,  B_N, M_W, Y, Y, N, I_12S), // 指令 slt
    BitPat("b00000000000101110???????????????") -> List(Y, N, N, N, N, N, N, N, A_SLL,  B_N, M_W, Y, Y, N, I_12S), // 指令 sll.w
    // 立即数移位指令。
    BitPat("b00000000010000001???????????????") -> List(Y, N, N, N, Y, N, N, N, A_SLL,  B_N, M_W, Y, N, N, I_U5),  // 指令 slli.w
    BitPat("b00000000010001001???????????????") -> List(Y, N, N, N, Y, N, N, N, A_SRL,  B_N, M_W, Y, N, N, I_U5),  // 指令 srli.w
    // 立即数算术指令。
    BitPat("b0000001010??????????????????????") -> List(Y, N, N, N, Y, N, N, N, A_ADD,  B_N, M_W, Y, N, N, I_12S), // 指令 addi.w
    BitPat("b0001010?????????????????????????") -> List(Y, N, N, N, Y, N, N, N, A_LUI,  B_N, M_W, N, N, N, I_20),  // lu12i.w
    // 字加载/存储指令。
    BitPat("b0010100010??????????????????????") -> List(Y, N, Y, N, Y, N, N, N, A_ADD,  B_N, M_W, Y, N, N, I_12S), // ld.w
    BitPat("b0010100110??????????????????????") -> List(N, Y, N, N, Y, N, Y, N, A_ADD,  B_N, M_W, Y, Y, Y, I_12S), // st.w
    // 跳转/分支指令。
    BitPat("b010011??????????????????????????") -> List(Y, N, N, Y, N, Y, N, N, A_ADD,  B_JI, M_W, Y, N, N, I_B16), // 指令 jirl
    BitPat("b010100??????????????????????????") -> List(N, N, N, N, N, N, N, N, A_N,    B_B,  M_W, N, N, N, I_B26), // b
    BitPat("b010101??????????????????????????") -> List(Y, N, N, Y, N, Y, N, Y, A_ADD,  B_BL, M_W, N, N, N, I_B26), // bl
    BitPat("b010110??????????????????????????") -> List(N, N, N, N, N, N, Y, N, A_N,    B_EQ, M_W, Y, Y, N, I_B16), // 指令 beq
    BitPat("b010111??????????????????????????") -> List(N, N, N, N, N, N, Y, N, A_N,    B_NE, M_W, Y, Y, N, I_B16), // 指令 bne
    // 立即数 ALU 指令。
    BitPat("b0000001101??????????????????????") -> List(Y, N, N, N, Y, N, N, N, A_AND,  B_N, M_W, Y, N, N, I_12Z), // 指令 andi
    BitPat("b0000001110??????????????????????") -> List(Y, N, N, N, Y, N, N, N, A_OR,   B_N, M_W, Y, N, N, I_12Z), // 指令 ori
    BitPat("b0001110?????????????????????????") -> List(Y, N, N, Y, Y, N, N, N, A_ADD,  B_N, M_W, N, N, N, I_20),  // 指令 pcaddu12i
    // 乘法指令。
    BitPat("b00000000000111000???????????????") -> List(Y, N, N, N, N, N, N, N, A_MUL,  B_N, M_W, Y, Y, N, I_12S), // 指令 mul.w
    // Cache/CSR 管理指令。CSR 的 rd 同时是写入数据源和旧值目的寄存器；rj=1
    // 表示 csrwr，其他非零 rj 表示 csrxchg 的掩码寄存器。
    BitPat("b0000000000000000011011??????????") -> List(Y, N, N, N, N, N, N, N, A_N, B_N, M_W, Y, N, N, I_12S), // cpucfg
    BitPat("b00000100????????????????????????") -> List(Y, N, N, N, N, N, Y, N, A_N, B_N, M_W, Y, Y, N, I_CSR), // csrwr/csrxchg
    BitPat("b0000011000??????????????????????") -> List(N, N, N, N, Y, N, N, N, A_N, B_N, M_W, Y, N, N, I_12S), // cacop
    // 字节加载/存储指令。
    BitPat("b0010100000??????????????????????") -> List(Y, N, Y, N, Y, N, N, N, A_ADD,  B_N, M_B, Y, N, N, I_12S), // ld.b
    BitPat("b0010100100??????????????????????") -> List(N, Y, N, N, Y, N, Y, N, A_ADD,  B_N, M_B, Y, Y, Y, I_12S)  // st.b
  )

  // 译码：一次查表生成全部控制信号。
  val List(grWe, memWe, isLoad, src1IsPc, src2IsImm, src2Is4, srcRegIsRd, dstIsR1,
    aluOpIdx, brOp, memWidth, useRjInEx, useRkdInEx, useRkdInMem, immType
  ) = ListLookup(inst, default, table)

  // 字段：切分原始指令位。
  val rd = inst(4, 0)
  val rj = inst(9, 5)
  val rk = inst(14, 10)
  val i12 = inst(21, 10)
  val i16 = inst(25, 10)
  val i20 = inst(24, 5)
  val i26 = Cat(inst(9, 0), inst(25, 10))
  val csr14 = inst(23, 10)

  val isCpuCfg = inst(31, 10) === "b0000000000000000011011".U
  val isCsr = inst(31, 24) === "h04".U
  val isCacop = inst(31, 22) === "b0000011000".U

  // 立即数：构造规范化数值。
  val imm12Sext = Cat(Fill(20, i12(11)), i12)
  val imm12Zext = Cat(0.U(20.W), i12)
  val imm20Lui = Cat(i20, 0.U(12.W))
  val immUi5 = Cat(0.U(27.W), rk)
  val brOffs16 = Cat(Fill(14, i16(15)), i16, 0.U(2.W))
  val brOffs26 = Cat(Fill(4, i26(25)), i26, 0.U(2.W))
  val immCsr14 = Cat(0.U(18.W), csr14)

  // 组装输出。
  val ctrl = io.out.ctrl
  ctrl.grWe := grWe
  ctrl.memWe := memWe
  ctrl.isLoad := isLoad
  ctrl.src1IsPc := src1IsPc
  ctrl.src2IsImm := src2IsImm
  ctrl.src2Is4 := src2Is4
  ctrl.brOp := brOp
  ctrl.memWidth := memWidth
  ctrl.regAddr1 := rj
  ctrl.regAddr2 := Mux(srcRegIsRd.asBool, rd, rk)
  ctrl.dest := Mux(dstIsR1.asBool, 1.U(5.W), rd)
  ctrl.sysOp := MuxCase(SysOp.none, Seq(
    isCpuCfg -> SysOp.cpucfg,
    isCsr -> SysOp.csr,
    isCacop -> SysOp.cacop
  ))

  // aluOp：译码表索引转换为独热码。
  ctrl.aluOp := Mux(aluOpIdx === AluOp.none.U, 0.U, UIntToOH(aluOpIdx, AluOp.W))

  // imm：按立即数类型选择。
  ctrl.imm := MuxLookup(immType, imm12Sext)(Seq(
    ImmType.i12z -> imm12Zext,
    ImmType.ui5  -> immUi5,
    ImmType.i20  -> imm20Lui,
    ImmType.br26 -> brOffs26,
    ImmType.br16 -> brOffs16,
    ImmType.csr14 -> immCsr14
  ))

  // 仅供译码阶段使用的输出。
  io.out.srcRegIsRd := srcRegIsRd
  io.out.dstIsR1 := dstIsR1
  // csrwr 用编码值 rj=1 区分操作类型，并不读取通用寄存器 r1。
  io.out.useRjInEx := useRjInEx.asBool && !(isCsr && rj === 1.U)
  io.out.useRkdInEx := useRkdInEx
  io.out.useRkdInMem := useRkdInMem
}
