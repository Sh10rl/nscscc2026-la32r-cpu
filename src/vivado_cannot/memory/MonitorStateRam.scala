package mycpu

import chisel3._
import chisel3.util._

// 当前 Supervisor 可变状态的片上专用存储区。ELF 在 ExtRAM 偏移 0x3f0000 处
// 使用 152 字节 BSS，并将 0x1c800000 以下最多最后 28 字节作为内核栈。
// 若这些小区域经过 1 MiB 性能 ScratchPad，监控程序启动在 250 MHz 下会依赖一条
// 约 6 ns 的地址/译码/BRAM 路径。此 72 字存储器独立于性能测试工作区，为这些
// 确切区域提供短且稳定的请求路径；其他 ExtRAM 高地址仍访问物理 ExtRAM。
object MonitorStateWindow {
  def contains(a: UInt): Bool = {
    val monitorState = a(15, 8) === 0.U || a(15, 5).andR
    ScratchWindow.isExtRamAlias(a) && a(21, 16) === 0x3f.U && monitorState
  }
}

class MonitorStateRam extends Module {
  val io = IO(new Bundle {
    val bus = Flipped(new SramLikeIO)
  })

  // 四条字节通道无需读—改—写路径即可保持 st.b 语义。
  // 深度特意设为 128：索引 0..63 保存 BSS，64..71 保存栈。
  val mem = SyncReadMem(128, Vec(4, UInt(8.W)))
  val sIdle :: sCapture :: sRead :: sFormat :: sReply :: Nil = Enum(5)
  val state = RegInit(sIdle)

  val bottom = io.bus.addr(15, 8) === 0.U
  val wordIndex = Mux(bottom, io.bus.addr(7, 2),
    64.U(7.W) + io.bus.addr(4, 2))
  val capture = state === sCapture
  val readFire = capture && !io.bus.wr
  val readData = mem.read(wordIndex, readFire)
  val readSize = RegEnable(io.bus.size, readFire)
  val readSigned = RegEnable(io.bus.rdSigned, readFire)
  val readLow2 = RegEnable(io.bus.addr(1, 0), readFire)
  // eval-45 的官方默认布局将 RAMB18 输出经子字提取直接送到
  // replyData，成为 WNS -0.707 ns 的最差路径。这个区域只服务
  // Supervisor 的 72 个状态字；增加一个原始数据边界可以将 BRAM Q
  // 和字节/符号多路选择分开，对四项热循环没有周期影响。
  val readWordR = Reg(UInt(32.W))
  val replyData = RegInit(0.U(32.W))

  when(capture && io.bus.wr) {
    mem.write(wordIndex,
      VecInit((0 until 4).map(i => io.bus.wdata(8 * i + 7, 8 * i))),
      io.bus.wstrb.asBools)
  }

  switch(state) {
    is(sIdle) {
      when(io.bus.req) { state := sCapture }
    }
    is(sCapture) {
      state := Mux(io.bus.wr, sReply, sRead)
    }
    is(sRead) {
      readWordR := readData.asUInt
      state := sFormat
    }
    is(sFormat) {
      replyData := SubWord.extract(readWordR,
        readSize, readSigned, readLow2)
      state := sReply
    }
    is(sReply) { state := sIdle }
  }

  // 第一个请求边沿只选择该局部从端；SramReqSlice 会在完整捕获周期内保持载荷，
  // 因此在授权边沿之前，存储器地址和字节通道拥有一个真实的稳定周期。
  io.bus.addrOk := capture
  io.bus.dataOk := state === sReply
  io.bus.rdata := replyData

  when(state === sCapture) {
    assert(io.bus.req,
      "monitor-state request must remain asserted through its capture grant")
    assert(MonitorStateWindow.contains(io.bus.addr),
      "MonitorStateRam received an address outside its private windows")
  }
}
