package mycpu

import chisel3._
import chisel3.util._

// Core：位于两个类 SRAM 内存端口之后的五级流水线，由 ThinpadCore 集成到
// Thinpad 实验板系统中。
class Core(
    scratchGeometry: ScratchGeometry = ScratchGeometry()) extends Module {
  val io = IO(new Bundle {
    val instPort = new SramLikeIO         // 取指访存端口
    val dataPort = new SramLikeIO         // 数据访存端口
    val dataReplaceReady = Input(Bool())   // early-store 同拍替换窗口
    val dataPreviewReadReplaceReady = Input(Bool()) // BaseStream 读->store 窗口
    val dataReplaceWdataFromRead = Output(Bool()) // store 捕获读响应数据
    val dataPreissue = Output(Bool())      // add.w→ld.w 已提前发出
    val dataScratchProbe = Output(Bool())  // CN 基址+offset 的无进位 BRAM 投机读
    val dataScratchProbeAddr = Output(UInt(32.W))
    val dataScratchProbeMeta = Output(new ScratchReadMeta(scratchGeometry))
    val dataNormalReq = Output(Bool())     // 普通数据请求类别（不含预发地址锥）
    val baseStreamLookup = Output(new BaseStreamLookup) // 寄存态 BaseRAM 预览
    val storePresent = Output(Bool())     // EXE 中存在 store（无地址时序边）
    val cacheOp = Decoupled(new CacheOpData) // CACOP 缓存维护请求
    val addressMode = Output(new AddressMode) // 数据请求切片后的 CRMD/DMW 翻译状态
    val debugWbPc = Output(UInt(32.W))    // 调试：写回级 PC
  })

  val ifUnit = Module(new IF)
  val idUnit = Module(new ID)
  val exeUnit = Module(new EXE(scratchGeometry))
  val memUnit = Module(new MEM)
  val wbUnit = Module(new WB)
  val gprs = Module(new GPRS)

  // 连接：IF → 滑动缓冲 → ID。缓冲区将 IF 的 ready 固定到寄存器，
  // 使取指发出逻辑不会看到下游 ready 级联。
  val idSkid = Module(new IdSkid)
  ifUnit.io.brCtrl := exeUnit.io.brCtrl
  ifUnit.io.btbUpd := exeUnit.io.btbUpd
  ifUnit.io.addressMode := exeUnit.io.addressMode
  ifUnit.io.out <> idSkid.io.in
  idSkid.io.out <> idUnit.io.in
  idUnit.io.inDecode := idSkid.io.outDecode
  idSkid.io.flush := exeUnit.io.brCtrl.taken

  // 连接：ID → 滑动缓冲 → EXE → MEM → WB。EXE 缓冲区避免 ID 译码寄存器捕获
  // 使能受到 EXE/MEM/数据端口 ready 级联影响，同时保留无阻塞时 ID → EXE
  // 的直通周期。
  val exeSkid = Module(new ExeSkid)
  idUnit.io.out <> exeSkid.io.in
  exeSkid.io.out <> exeUnit.io.in
  exeSkid.io.flush := exeUnit.io.brCtrl.taken
  exeSkid.io.memFwd := memUnit.io.fwd
  exeSkid.io.wbFwd := wbUnit.io.fwd
  exeSkid.io.sideWrite := exeUnit.io.sideWrite
  exeSkid.io.wbMulProd := exeUnit.io.mulProd
  exeSkid.io.wbMulTags := wbUnit.io.mulTagCopies(11, 8)
  exeUnit.io.out <> memUnit.io.in
  memUnit.io.out <> wbUnit.io.in

  // 内存端口。
  io.instPort <> ifUnit.io.instPort
  io.dataPort <> exeUnit.io.dataPort
  io.storePresent := exeUnit.io.storePresent
  io.cacheOp.valid := exeUnit.io.cacheOp.valid
  io.cacheOp.bits := exeUnit.io.cacheOp.bits
  io.addressMode := exeUnit.io.addressMode
  exeUnit.io.cacheOp.ready := io.cacheOp.ready
  exeUnit.io.dataReplaceReady := io.dataReplaceReady
  exeUnit.io.dataPreviewReadReplaceReady :=
    io.dataPreviewReadReplaceReady
  io.dataReplaceWdataFromRead := exeUnit.io.dataReplaceWdataFromRead
  io.dataPreissue := exeUnit.io.dataPreissue
  io.dataScratchProbe := exeUnit.io.dataScratchProbe
  io.dataScratchProbeAddr := exeUnit.io.dataScratchProbeAddr
  io.dataScratchProbeMeta := exeUnit.io.dataScratchProbeMeta
  io.dataNormalReq := exeUnit.io.dataNormalReq
  io.baseStreamLookup := exeUnit.io.baseStreamLookup
  memUnit.io.dataOk := io.dataPort.dataOk
  memUnit.io.dataSramRdata := io.dataPort.rdata
  memUnit.io.nonShiftResultSample := exeUnit.io.nonShiftResultSample
  memUnit.io.shiftResultSample := exeUnit.io.shiftResultSample
  exeUnit.io.memScratchFwdIsShift := memUnit.io.scratchFwdIsShift
  exeUnit.io.memScratchFwdShiftData := memUnit.io.scratchFwdShiftData
  exeUnit.io.memDataBusy := memUnit.io.dataBusy
  exeUnit.io.memWbFire := memUnit.io.wbFire
  exeUnit.io.memWbResult := memUnit.io.wbResultSample
  wbUnit.io.mulProd := exeUnit.io.mulProd

  // 连接：ID/WB ↔ GPRS。
  gprs.io.readReq := idUnit.io.gprsReadReq
  // 体系结构 WB 始终优先；EXE 侧槽只使用空闲写口。sideDrain 保证更年轻指令
  // 不会在该写入前越过，因此这里仍是单端口、顺序可见的寄存器提交。
  exeUnit.io.sideWriteReady := !wbUnit.io.gprsWriteReq.we
  gprs.io.writeReq.we :=
    wbUnit.io.gprsWriteReq.we || exeUnit.io.sideWrite.we
  gprs.io.writeReq.waddr := Mux(
    wbUnit.io.gprsWriteReq.we,
    wbUnit.io.gprsWriteReq.waddr,
    exeUnit.io.sideWrite.waddr)
  gprs.io.writeReq.wdata := Mux(
    wbUnit.io.gprsWriteReq.we,
    wbUnit.io.gprsWriteReq.wdata,
    exeUnit.io.sideWrite.wdata)
  assert(!(wbUnit.io.gprsWriteReq.we && exeUnit.io.sideWrite.we),
    "ordinary WB and the side slot must not drive GPRS together")

  idUnit.io.gprsReadResp := gprs.io.readResp
  idUnit.io.flush := exeUnit.io.brCtrl.taken

  // 连接：EXE → ID 冒险信息。
  idUnit.io.exeFwd := exeUnit.io.fwd

  // 连接：MEM/WB → EXE 转发信息。
  exeUnit.io.memFwd := memUnit.io.fwd
  exeUnit.io.wbFwd := wbUnit.io.fwd
  exeUnit.io.wbMulTags := wbUnit.io.mulTagCopies(7, 0)

  // 调试输出。
  io.debugWbPc := wbUnit.io.debugWbPc
}
