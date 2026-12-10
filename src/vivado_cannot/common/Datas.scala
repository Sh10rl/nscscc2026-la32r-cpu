package mycpu

import chisel3._
import chisel3.util._

// 流水线：在 IF → ID → EXE → MEM → WB 之间传递的载荷。
class IdData extends Bundle {
  val pc = UInt(32.W)         // 该指令的 PC（取指地址）
  val inst = UInt(32.W)       // 32 位指令字
  // 取指阶段的分支预测（在 EXE 阶段验证）
  val predTaken = Bool()      // 预测是否跳转
  val predTarget = UInt(32.W) // 预测的跳转目标地址
}

// DecodeInfo 与 ExeData 共用的译码控制信号。
class DecCtrl extends Bundle {
  // ALU 控制
  val aluOp = UInt(AluOp.W.W)  // ALU 运算类型编码
  val src1IsPc = Bool()        // 操作数 1 取 PC（否则取寄存器值 1）
  val src2IsImm = Bool()       // 操作数 2 取立即数（否则取寄存器值 2）
  val src2Is4 = Bool()         // 操作数 2 取常数 4（用于 PC+4，如 bl 链接地址）
  val imm = UInt(32.W)         // 32 位立即数（已扩展）
  // 寄存器地址
  val regAddr1 = UInt(5.W)     // 源寄存器 1 地址 rj
  val regAddr2 = UInt(5.W)     // 源寄存器 2 地址 rk/rd
  // 分支控制
  val brOp = UInt(BrOp.W.W)    // 分支类型编码（beq/bne/jirl/b/bl）
  // 访存控制
  val isLoad = Bool()          // 是否为 load 指令
  val memWe = Bool()           // 访存写使能（store）
  val memWidth = UInt(MemW.W.W) // 访存宽度：字/字节
  // 写回控制
  val grWe = Bool()            // 通用寄存器写使能
  val dest = UInt(5.W)         // 写回目的寄存器地址
  // 系统控制：CPUCFG、CSR 与 CACOP。CSR 编号复用 imm，CACOP 操作码复用 dest，
  // 因而普通流水载荷只需增加这个紧凑分类字段。
  val sysOp = UInt(SysOp.W.W)
}

class ExeData extends Bundle {
  val pc = UInt(32.W)         // 该指令的 PC
  val ctrl = new DecCtrl      // 译码得到的控制信号
  val regValue1 = UInt(32.W)  // 源寄存器 1 的值（已前递）
  val regValue2 = UInt(32.W)  // 源寄存器 2 的值（已前递）
  // 取指阶段的分支预测（在此 EXE 阶段验证）
  val predTaken = Bool()      // 预测是否跳转
  val predTarget = UInt(32.W) // 预测的跳转目标地址
}

class MemData extends Bundle {
  val pc = UInt(32.W)        // 该指令的 PC
  // 非移位 ALU 结果；移位结果从 EXE 的专用寄存旁带进入 MEM。
  val aluResult = UInt(32.W)
  // 访存控制
  val isLoad = Bool()        // 是否为 load 指令
  val isStore = Bool()       // 是否为 store（在 MEM 消费其写完成 dataOk）
  // （子字宽度/符号不再随此结构传递：Core 面向的 DCache/
  //  ScratchPad 在完成寄存器之前完成抽取，见 SramLikeIO/SubWord。）
  // 乘法：mul.w 的低 32 位在 WB 从 EXE 寄存乘积中选择
  val isMul = Bool()         // 是否为乘法指令
  val isShift = Bool()       // 移位结果由 EXE 的寄存 sideband 提供
  // CPUCFG/CSR 的读取结果走独立载荷，不给普通 ALU 结果增加最终选择层。
  val isSystem = Bool()
  val systemResult = UInt(32.W)
  // 写回控制
  val grWe = Bool()          // 通用寄存器写使能
  val dest = UInt(5.W)       // 写回目的寄存器地址
}

class WbData extends Bundle {
  val pc = UInt(32.W)       // 该指令的 PC
  val grWe = Bool()         // 通用寄存器写使能
  val dest = UInt(5.W)      // 写回目的寄存器地址
  val result = UInt(32.W)   // 写回结果
  // 乘法：WB 从 EXE 自由运行的 PREG 中选择乘积低 32 位
  val isMul = Bool()        // 是否为乘法指令
}

// 控制：冒险、转发和分支重定向信号。
class BrCtrl extends Bundle {
  val taken = Bool()       // 分支实际是否跳转
  val target = UInt(32.W)  // 分支实际跳转目标地址
}

// CACOP 从 EXE 发往片上缓存的单笔维护请求。Index 类操作只使用地址中的组索引；
// DCache 为写直达结构，因此 writeback-invalidate 在排空写缓冲后等价于 invalidate。
class CacheOpData extends Bundle {
  val code = UInt(5.W)
  val addr = UInt(32.W)
}

// 当前 Supervisor 所需的最小地址模式状态。
class AddressMode extends Bundle {
  val crmd = UInt(32.W)
  val dmw0 = UInt(32.W)
  val dmw1 = UInt(32.W)
}

class TranslatedAddress extends Bundle {
  val paddr = UInt(32.W)
  val cacheable = Bool()
  val matched = Bool()
}

// LA32R 直接地址/DMW 转换。当前软件只在 PLV0 使用 DMW0/DMW1，不需要 TLB；
// 未命中 DMW 的分页访问保守地按非缓存身份地址送往默认从设备，避免挂死。
object AddressTranslation {
  private def ramWindow(addr: UInt): Bool =
    addr(31, 23) === "b000111000".U

  private def plvEnabled(dmw: UInt, plv: UInt): Bool =
    MuxLookup(plv, false.B)(Seq(
      0.U -> dmw(0),
      3.U -> dmw(3)
    ))

  private def dmwMatch(vaddr: UInt, crmd: UInt, dmw: UInt): Bool =
    !crmd(3) && crmd(4) && plvEnabled(dmw, crmd(1, 0)) &&
      vaddr(31, 29) === dmw(31, 29)

  def apply(vaddr: UInt, mode: AddressMode): TranslatedAddress = {
    val out = Wire(new TranslatedAddress)
    val hit0 = dmwMatch(vaddr, mode.crmd, mode.dmw0)
    val hit1 = !hit0 && dmwMatch(vaddr, mode.crmd, mode.dmw1)
    val paged = !mode.crmd(3) && mode.crmd(4)
    val selectedDmw = Mux(hit0, mode.dmw0, mode.dmw1)
    val mapped = hit0 || hit1
    val mappedAddr = Cat(selectedDmw(27, 25), vaddr(28, 0))
    val physicalAddr = Mux(paged && mapped, mappedAddr, vaddr)

    out.paddr := physicalAddr
    // MAT=cacheable only enables the local cache when the translated physical
    // address belongs to the implemented RAM window. Other physical prefixes
    // remain ordinary bus accesses and cannot alias the RAM caches.
    out.cacheable := Mux(
      paged,
      mapped && ramWindow(physicalAddr) && selectedDmw(5, 4) === 1.U,
      ramWindow(vaddr))
    out.matched := !paged || mapped
    out
  }
}

// BaseStreamLookup：仅由寄存状态生成的 BaseRAM 流式旁路地址预览。将其与
// SramLikeIO 分离，可避免体系结构 AGU 中延迟到达的 WB/乘法操作数进入查询标签
// 和控制逻辑锥。
class BaseStreamLookup extends Bundle {
  val addr = UInt(32.W)
  val valid = Bool()
}

// 转发：向 ID/EXE 暴露各阶段写回信息以实现旁路。
class FwdData extends Bundle {
  val valid = Bool()    // 该级持有一个有效写回
  val dest = UInt(5.W)  // 目的寄存器号
  val data = UInt(32.W) // 可前递的结果值
  val isLoad = Bool()   // 数据来自访存（EXE 阶段尚不可用）
  val isMul = Bool()    // 乘积在 MEM 仍不可前递，进入 WB 后才可用
  val holdReq = Bool()  // 纯寄存器标志“操作数生产者仍在途”：
  // 用于闸住消费者的访存 REQUEST，而不把 dataOk 引入其锥体
}

// SramLike：支持等待周期的内存端口（CPU 为主端）。req 保持到 addrOk；dataOk
// 按序返回读取数据或写入完成。addrOk 之后最多只允许一笔在途事务，但新地址阶段
// 可以与上一笔事务返回 dataOk 的周期重叠。
class SramLikeIO extends Bundle {
  val req = Output(Bool())       // 主→从：发起请求（保持到 addrOk）
  val wr = Output(Bool())        // 主→从：1=写，0=读
  val addr = Output(UInt(32.W))  // 主→从：直映外部地址
  val size = Output(UInt(2.W))   // 主→从：访问宽度 0/2 = 字节/字
  val rdSigned = Output(Bool())  // 主→从：子字读是否符号扩展（见 SubWord）
  val wdata = Output(UInt(32.W)) // 主→从：写数据
  val wstrb = Output(UInt(4.W))  // 主→从：字节写使能，某位为 1 则写对应 wdata 字节
  val cacheable = Output(Bool()) // 主→从：该访问是否可走缓存
  val addrOk = Input(Bool())     // 从→主：地址握手完成（请求已被接受）
  val dataOk = Input(Bool())     // 从→主：读数据就绪 / 写完成
  val rdata = Input(UInt(32.W))  // 从→主：读返回值，具体语义由连接层决定。
  // Cache↔Bus↔SramCtrl 层可传递对齐原始字；Core 面向的 DCache/
  // ScratchPad 才保证在 dataOk 时给出已按 size/rdSigned/addr(1,0)
  // 抽取和扩展的值。抽取位于完成寄存器的输入侧，避免进入
  // MEM 结果前递 -> AGU/cacheability -> ready 的输出侧长路径。
}

// SubWord：字节选择及符号/零扩展，应用在各个面向 Core 的数据从端完成寄存器之前，
// 包括 DCache 的缓存/非缓存路径和 ScratchPad。size 使用 SramLikeIO 编码
//（0/2 分别表示字节/字）。
object SubWord {
  def extract(word: UInt, size: UInt, signed: Bool, low2: UInt): UInt = {
    val byte = MuxLookup(low2, word(7, 0))(Seq(
      1.U -> word(15, 8), 2.U -> word(23, 16), 3.U -> word(31, 24)))
    Mux(size === 0.U,
      Cat(Mux(signed, Fill(24, byte(7)), 0.U(24.W)), byte),
      word)
  }
}

// Gprs：寄存器堆读写请求与响应接口。
class GprsReadReq extends Bundle {
  val raddr1 = UInt(5.W)  // 读口 1 寄存器地址
  val raddr2 = UInt(5.W)  // 读口 2 寄存器地址
}

class GprsReadResp extends Bundle {
  val rdata1 = UInt(32.W) // 读口 1 返回数据
  val rdata2 = UInt(32.W) // 读口 2 返回数据
}

class GprsWriteReq extends Bundle {
  val we = Bool()         // 写使能
  val waddr = UInt(5.W)   // 写寄存器地址
  val wdata = UInt(32.W)  // 写数据
}
