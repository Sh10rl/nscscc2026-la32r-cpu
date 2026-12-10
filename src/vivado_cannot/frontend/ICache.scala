package mycpu

import chisel3._
import chisel3.util._

// ICache 结构：
//   数据容量：    8 KiB
//   Cache 行数：  512 行
//   每行：    16 B，即 4 个 32 位字/指令
//   相联度：      1 路直接映射
//   行索引：      地址 [12:4]，9 位
//   行内字选择：  地址 [3:2]
//   Tag：         地址 [22:13]，10 位
//   Tag 表项：    1 位有效位 + 10 位 Tag，共 11 位
//   地址：        10 bit tag + 9 bit index + 2 bit word + 2 bit byte
// 在请求接受边沿读取标记和数据。
// 标记查询为异步方式，但完整的命中判定会被捕获为一个单比特令牌；同步数据输出与该本地令牌
// 在 s1 中一同使用。这样可以维持每周期一次命中，且无需让标记 RAM/比较器穿过前端周转路径。
// 未命中时通过 io.mem 逐字重填；未命中判定先进入 rAddr，再于下一周期发起外部请求，
// 从而避免标记查询跨越完整的板级总线逻辑锥。非缓存 RAM 取指复用物理读协议，
// 返回目标字后不安装标签；D 侧写操作对其索引执行无条件失效（侦听），
// 从而在没有 cacop 的情况下维持 BOOT 自重定位及监控程序 A 命令的一致性。
// 不变量：每个被接受的请求恰好得到一次 dataOk。
class ICache extends Module {
  val io = IO(new Bundle {
    val cpu = Flipped(new SramLikeIO)  // CPU 侧取指端口（Flipped）
    val mem = new SramLikeIO           // 内存侧重填/直通端口
    // 侦听：任意数据侧写操作（fire = req && wr && addrOk）。
    val snoopValid = Input(Bool())     // 数据侧写操作侦听有效
    val snoopAddr = Input(UInt(32.W))  // 数据侧写操作侦听地址（据此按索引失效）
    // 与地址无关的指示信号，表示 EXE 当前正提供一个写操作。
    // 仅用于保守地否决同周期的最后一个重填节拍；已接受的写地址本身仍由下方侦听寄存器隔离。
    val storeIntent = Input(Bool())
    // 数据侧写操作仍在途（位于写缓冲）时暂停重填，避免重填读到程序在逻辑上已经写过的内存。
    val fillHold = Input(Bool())       // 写操作尚未落地时暂停重填
    val cacheOp = Flipped(Decoupled(new CacheOpData)) // cacop 0x00 index invalidate
  })

  def idxOf(a: UInt): UInt = a(12, 4)
  // 第 22 位选择 SRAM 目标，第 21:0 位在其 4MB 地址空间内寻址。第 31:23 位在唯一的
  // 可缓存 RAM 窗口内恒定，因此有意不予存储。
  def tagOf(a: UInt): UInt = a(22, 13)
  def wordOf(a: UInt): UInt = a(3, 2)
  def samePhysicalLine(a: UInt, b: UInt): Bool = a(22, 4) === b(22, 4)

  // 标记和有效位共用一个异步读取的 RAM 字。复位后的清除过程会先清空全部 512 个表项，
  // 随后才允许 CPU 端口接受取指；接受边沿会捕获完整的实时地址命中判定，
  // 使异步查询不会留在常驻的 s1/addrOk 路径上。
  val tagRam = Mem(512, UInt(11.W)) // {有效位, 物理标记[9:0]} LUTRAM
  val dataRam = SyncReadMem(512, Vec(4, UInt(32.W)))
  val initActive = RegInit(true.B)
  val initIdx = RegInit(0.U(9.W))
  when(initActive) {
    when(initIdx === 511.U) {
      initActive := false.B
    }.otherwise {
      initIdx := initIdx + 1.U
    }
  }

  // 第一级保存一个可缓存请求。
  val s1Valid = RegInit(false.B)
  val s1Addr = Reg(UInt(32.W))
  val s1First = RegInit(false.B) // 首个 s1 周期：数据 RAM 输出与令牌对齐
  val s1HitToken = RegInit(false.B)

  // 非缓存取指使用独立的单字事务。它不读取或修改 ICache 标签/数据 RAM，
  // 物理地址在接受边沿捕获，并保持到下游 addrOk/dataOk 完成。
  val passValid = RegInit(false.B)
  val passAddr = Reg(UInt(32.W))
  val passAddrAccepted = RegInit(false.B)
  val passDataReg = RegInit(0.U(32.W))
  val passDataDone = RegInit(false.B)

  // 重填 FSM。
  val rIdle :: rAddr :: rData :: Nil = Enum(3)
  val rState = RegInit(rIdle)
  val beat = RegInit(0.U(2.W))
  val lineBuf = Reg(Vec(4, UInt(32.W)))
  // 一旦写操作与进行中的重填发生地址重叠，已经收集的每个字都可能过期。重填仍会排空其
  // 未完成的总线事务，但最后一个节拍既不能完成 s1，也不能安装缓存行。
  val refillPoison = RegInit(false.B)

  val refillDoneReg = RegInit(false.B)

  // 用明确的 RTL 时序切分隔离已接受的写地址。这对寄存器驱动标记 RAM 失效和精确的
  // 重填行比较；原始 addr 和 addrOk 均不得到达 refillServe/IF 控制逻辑。
  val snoopValidReg = RegNext(io.snoopValid, false.B)
  val snoopAddrReg = RegNext(io.snoopAddr)
  dontTouch(snoopValidReg)
  dontTouch(snoopAddrReg)
  when(io.snoopValid) {
    assert(io.storeIntent, "an accepted store snoop must have store intent")
  }
  val snoopHitsS0 = snoopValidReg &&
    idxOf(snoopAddrReg) === idxOf(io.cpu.addr)
  // 异步标记读取和同步数据读取使用相同的实时地址。寄存后的侦听可在接受边沿使该索引失效；
  // 因此显式屏蔽令牌，而不依赖推断出的 RAM 写时读行为。下方会在接受请求时捕获完整的
  // 标记比较结果，而 dataOut 会在相应的首个 s1 周期变为有效。
  val liveTag = tagRam.read(idxOf(io.cpu.addr))
  val liveHit = !snoopHitsS0 && liveTag(10) &&
    (liveTag(9, 0) === tagOf(io.cpu.addr))
  val dataOut = dataRam.read(idxOf(io.cpu.addr), true.B)
  // 不要让寄存后的侦听索引比较进入“命中 -> addrOk”的周转环路。在写操作的寄存失效生效前
  // 已接受的取指可能仍以旧映像完成；BOOT 重定位/A 命令会先排空写操作并重定向，
  // 随后才执行新映像，因此后续取指能够看到失效结果。
  val s1Hit = s1Valid && s1First && s1HitToken
  val s1Miss = s1Valid && !s1Hit

  // 成功的最后一个节拍之后由 refillDoneReg 占用一个周期；在该寄存完成信号使仍有效的
  // 未命中槽退休之前，禁止它发起多余的首个节拍。
  val refillArm = s1Miss && !refillDoneReg && rState === rIdle &&
    !io.fillHold && !passValid && !passDataDone
  val lastBeat = beat === 3.U
  val passReq = passValid && !passAddrAccepted
  // 在 rData 期间提前提供下一节拍的地址，以便链式接受（与 DCache 重填采用相同的流式模式）。
  val refillReq = rState === rAddr ||
    (rState === rData && !lastBeat)
  io.mem.req := passReq || refillReq
  io.mem.wr := false.B
  io.mem.size := 2.U
  io.mem.rdSigned := false.B
  io.mem.wstrb := 0.U
  io.mem.wdata := 0.U
  io.mem.cacheable := false.B
  io.mem.addr := Mux(passReq, passAddr, Cat(s1Addr(31, 4),
    Mux(rState === rData, beat + 1.U, beat), 0.U(2.W)))

  switch(rState) {
    is(rIdle) {
      // 先寄存未命中判定，再向读取仲裁器/Bus/SRAM 控制器提供请求。
      // rAddr 会保持第 0 个节拍，直至真正获得许可。
      when(refillArm) { rState := rAddr }
    }
    is(rAddr) {
      when(refillReq && io.mem.addrOk) { rState := rData }
    }
    is(rData) {
      when(!passReq && io.mem.dataOk) {
        lineBuf(beat) := io.mem.rdata
        when(lastBeat) {
          rState := rIdle
          beat := 0.U
        }.otherwise {
          beat := beat + 1.U
          rState := Mux(io.mem.addrOk, rData, rAddr) // 链式接受
        }
      }
    }
  }

  // 重填会在首个外部请求之前于 rIdle 中预备，因此冲突窗口需包含该预备周期。
  // 分开处理预备冲突和进行中重填冲突：refillArm 仅在 rIdle 中有意义，
  // 而返回的最后一个节拍仅在 rIdle 之外有意义。若合并这两个互斥情形，STA 会保守地令
  // fillHold/refillStart 传播到末节拍服务路径，尽管该路径在动态执行中不可能出现。
  // 地址身份由 SRAM 存储体及其物理偏移（第 22:4 位）共同确定；
  // 第 31:23 位在可缓存窗口内恒定。
  val refillSnoopMatch = s1Valid && snoopValidReg &&
    samePhysicalLine(snoopAddrReg, s1Addr)
  val refillArmConflict = refillArm && refillSnoopMatch
  val refillActiveConflict = rState =/= rIdle && refillSnoopMatch
  val refillBeatDone = rState === rData && io.mem.dataOk && lastBeat
  // 首次出现在最后一个节拍上的写操作尚无寄存地址。对任意写意图都保守地否决该节拍。
  // storeIntent 不包含地址或 addrOk，因此 WB 转发/AGU/DCache/Bus 路径终止于
  // snoopAddrReg，不会继续经由 refillServe 进入 IF 控制逻辑。
  // 在更早节拍观察到的写操作会恰好延后一周期进行比较。
  val finalStoreConflict = refillBeatDone && io.storeIntent
  val refillDiscard = refillPoison || refillActiveConflict || finalStoreConflict
  val refillServe = refillBeatDone && !refillDiscard
  // 让外部 SRAM/Bus 完成逻辑锥终止于本地触发器。此前若将最后一个节拍直接返回 IF，
  // extCtrl.state/dataOk 会在一个周期内跨越重填检查和完整的前端就绪路径。
  // 现在未命中会晚一个周期完成；预热后的命中仍保持每周期一次。
  refillDoneReg := refillServe
  val refillDataReg = RegEnable(
    Mux(wordOf(s1Addr) === 3.U, io.mem.rdata, lineBuf(wordOf(s1Addr))),
    refillServe)

  // 丢弃最后一个节拍时，上方 FSM 会返回空闲状态并复位 beat，而 s1Done 保持为假。
  // 因此 s1Addr 会继续驻留，refillStart 仅在 fillHold 解除后才重试全部四个字。
  when(refillBeatDone) {
    refillPoison := false.B
  }.elsewhen(refillArm) {
    refillPoison := refillArmConflict
  }.elsewhen(refillActiveConflict) {
    refillPoison := true.B
  }

  // 在寄存后的完成周期安装缓存行。此时最后一个字已经进入 lineBuf，因此外部内存 dataOk
  // 和重填冲突逻辑都不会到达标记/数据 RAM 的写使能。整个周期内槽位仍由 s1 占用，
  // 无法接受新取指，所以不会增加 CPU 可见周期。记录末节拍周期的侦听冲突，
  // 并在安装周期让新寄存的侦听具有优先级；同时丢弃数据和标记可保持二者的原子性。
  val refillInstallPending = RegNext(refillServe && !snoopValidReg, false.B)
  val refillInstall = refillInstallPending && !snoopValidReg
  when(refillInstall) {
    dataRam.write(idxOf(s1Addr), lineBuf)
  }

  // 使用一个显式写仲裁器，使 tagRam 保持为单写端口。正常运行时侦听优先于重填安装，
  // 包括同索引但不同行的冲突。初始化具有最高优先级，因为全部表项清除完毕之前
  // 不会接受任何 CPU 请求。
  val tagWriteEn = WireDefault(false.B)
  val tagWriteIdx = WireDefault(0.U(9.W))
  val tagWriteData = WireDefault(0.U(11.W))
  when(refillInstall) {
    tagWriteEn := true.B
    tagWriteIdx := idxOf(s1Addr)
    tagWriteData := Cat(1.B, tagOf(s1Addr))
  }
  val cacheOpIdle = !initActive && !s1Valid && rState === rIdle &&
    !passValid && !passDataDone && !snoopValidReg && !refillInstallPending
  io.cacheOp.ready := cacheOpIdle
  when(io.cacheOp.fire) {
    tagWriteEn := true.B
    tagWriteIdx := idxOf(io.cacheOp.bits.addr)
    tagWriteData := 0.U
  }
  when(snoopValidReg) {
    tagWriteEn := true.B
    tagWriteIdx := idxOf(snoopAddrReg)
    tagWriteData := 0.U
  }
  when(initActive) {
    tagWriteEn := true.B
    tagWriteIdx := initIdx
    tagWriteData := 0.U
  }
  when(tagWriteEn) {
    tagRam.write(tagWriteIdx, tagWriteData)
  }

  // CPU 侧。
  val s1Done = s1Hit || refillDoneReg
  val passTarget = BusTarget.decode(io.cpu.addr) === BusTarget.base ||
    BusTarget.decode(io.cpu.addr) === BusTarget.ext
  // 命中时可以立即周转唯一的 s1 槽位；空槽位则要求重填机构完全空闲。
  val cacheableReady = !initActive &&
    !io.cacheOp.valid && !passValid && !passDataDone &&
      (s1Hit || (!s1Valid && rState === rIdle))
  val passReady = !initActive && !io.cacheOp.valid &&
    !s1Valid && rState === rIdle && !passValid && !passDataDone &&
    !io.fillHold && !io.storeIntent &&
    !snoopValidReg && !refillInstallPending && passTarget
  io.cpu.addrOk := (cacheableReady && io.cpu.cacheable) ||
    (passReady && !io.cpu.cacheable)
  val accept = io.cpu.req && io.cpu.cacheable && cacheableReady
  val passAccept = io.cpu.req && !io.cpu.cacheable && passReady
  val passAddrFire = passReq && io.mem.addrOk
  val passDataFire = passValid &&
    (passAddrAccepted || passAddrFire) && io.mem.dataOk
  when(io.cpu.req && !io.cpu.cacheable) {
    assert(passTarget,
      "uncached instruction fetches are limited to physical BaseRAM/ExtRAM")
  }
  when(s1First) {
    assert(s1Valid, "a cache result token must belong to an s1 request")
  }
  when(refillArm) {
    assert(rState === rIdle && s1Valid && beat === 0.U && !io.mem.req,
      "a miss must stop at the registered refill-arm boundary")
  }
  when(rState === rAddr) {
    assert(s1Valid && io.mem.req && !io.mem.wr,
      "rAddr must hold a refill request until acceptance")
  }
  assert(!(refillServe && accept),
    "a refill-install edge must not accept a new cache request")
  s1Valid := Mux(accept, true.B, Mux(s1Done, false.B, s1Valid))
  s1First := accept // 下一周期是新请求的首个 s1 周期

  when(accept) {
    s1HitToken := liveHit
  }
  when(accept) {
    s1Addr := io.cpu.addr
  }

  when(passAccept) {
    passValid := true.B
    passAddr := io.cpu.addr
    passAddrAccepted := false.B
  }.elsewhen(passDataFire) {
    passValid := false.B
    passAddrAccepted := false.B
  }.elsewhen(passAddrFire) {
    passAddrAccepted := true.B
  }
  passDataDone := passDataFire
  when(passDataFire) {
    passDataReg := io.mem.rdata
  }

  io.cpu.dataOk := s1Done || passDataDone
  io.cpu.rdata := Mux(passDataDone, passDataReg,
    Mux(s1Hit, dataOut(wordOf(s1Addr)), refillDataReg))
}
