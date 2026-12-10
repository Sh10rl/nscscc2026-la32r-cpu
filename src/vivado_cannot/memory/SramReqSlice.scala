package mycpu

import chisel3._
import chisel3.util.Cat

// 用于 SramLike 地址阶段的单项、非直通寄存器切片。
//
// 上游请求先被确认并写入本地载荷触发器，再在下一周期由这些触发器发往实际从设备。
// 当 DCache 的纯寄存器就绪状态保证真实地址被接受时，可缓存 store 可在该周期于上游完成。
// 之后的 DCache 完成信号在此被吞掉；该响应到达前，后续请求可排入此寄存器。不同字的
// load 可在精确响应边沿发射，而别名请求仍被阻塞。因此本模块也是单项有序 store 队列：
// ScratchPad 读取不能越过属于提前完成 store 的镜像写。
// 该边界使 EXE 转发和 AGU 逻辑远离 DCache/ScratchPad 及板级总线控制组合逻辑。
// Core/MEM 已阻止在前一个数据阶段完成前发起第二个内存操作，因此单项足够。
class SramReqSlice(
    maskPreviewCancelOutput: Boolean = true,
    maskEarlyPendingResponses: Boolean = true,
    scratchGeometry: ScratchGeometry = ScratchGeometry(),
    deriveCacheableFromAddress: Boolean = false,
    allowPreviewReadReplacement: Boolean = false,
    translateAddress: Boolean = false) extends Module {
  val io = IO(new Bundle {
    val up = Flipped(new SramLikeIO)
    val down = new SramLikeIO
    // 生产实例在本切片接受边沿完成 CRMD/DMW 翻译，并寄存物理地址。普通测试
    // 实例关闭翻译时保留原有的直达端口行为。
    val addressMode = Input(new AddressMode)
    // 精确的 DCache 可缓存 store 入队信号。它释放提前完成的 store，而无需让 DCache
    // 的组合 store 判定经 Core ready 链返回；非提前 store 由本地脉冲完成。
    val downStoreDone = Input(Bool())
    // DCache 寄存器状态的一个子集，保证可缓存请求在本周期获得 addrOk。UART/MMIO
    // 以及受到反压的 cache 仍保持其真实完成时序。
    val earlyStoreReady = Input(Bool())
    // 在实时上游载荷旁捕获的地址类别限定信号。让已寄存载荷地址远离 earlyStoreDone，
    // 可防止窗口译码器重新进入上游完成/ready 环路。
    val earlyStoreEligible = Input(Bool())
    // 覆盖提前完成之后、直至真实响应被吞掉的寄存器区间。完成边沿本身由
    // ICache.storeIntent 及其已寄存 snoop/refill-poison 协议覆盖。
    val earlyStorePending = Output(Bool())
    // 可缓存 store 可以在同一边沿于下游被接受、于上游完成。切片在其他情况下为满时，
    // 只有该精确边沿可以用后续请求替换旧载荷。
    val replaceReady = Output(Bool())
    // BaseStream preview 读在本地同拍完成时，允许紧随的整字 store
    // 在同一边沿替换读载荷。精确依赖时，store 数据直接捕获读响应。
    val previewReadReplaceReady = Output(Bool())
    val replaceWdataFromRead = Input(Bool())
    // 对实时上游地址进行组合驻留查询。匹配令牌仅随 acceptUp 捕获，随后伴随已寄存下游
    // 载荷传递。previewCancel 是 Scratch 镜像事件；它会立即屏蔽令牌并清除已排队令牌。
    val previewIn = Input(new ScratchPreview)
    val previewEligible = Input(Bool())
    val previewCancel = Input(Bool())
    // 标记普通驻留 EXE 请求，但不携带其地址或 add->load 预发射进位链。切片将其与本地
    // addrOk 组合，仅为匹配的普通握手捕获 preview 状态；ExtRAM 预发射仍会捕获载荷，
    // 但绝不触及这些 BaseStream 专用令牌触发器。
    val previewNormalReq = Input(Bool())
    val previewOut = Output(new ScratchPreview)
    // 纯驻留状态分类及 bank 本地地址命令，与下游载荷在完全相同的边沿捕获。
    val residentRead = Output(Bool())
    val residentReadByBank = Output(
      Vec(scratchGeometry.nBanks, Bool()))
    val scratchMeta = Output(new ScratchReadMeta(scratchGeometry))
    // 供 DCache 普通推测旁路 CAM 和 Bus 旁带使用的物理独立规范字地址。它与 `addr`
    // 对齐，但可放置在 DCache 旁，而无需让架构载荷寄存器穿越整个 Scratch/控制逻辑簇。
    val normalSpecAddr = Output(UInt(32.W))
    // 与当前可见载荷（包括 store）对齐的独立副本。与 normalSpecAddr 不同，store 等待时
    // 它绝不预跟踪后续请求，因此 DCache 可将其用于普通标签查询，而不必将已准备的
    // fallback 地址多路选择器布线到异步标签 RAM。
    val normalLookupAddr = Output(UInt(32.W))
    // 与当前可见载荷对齐、仅供本地读数据从端选择的地址副本。
    val readDataAddr = Output(UInt(32.W))
    // 当前载荷的虚拟地址与已捕获物理地址相同且可缓存时为真。数据侧快路只
    // 使用该证据；DMW 将虚拟地址重映射到其他物理地址时，普通 DCache 仍服务请求。
    val fastPathIdentity = Output(Bool())
  })

  val valid = RegInit(false.B)
  val wr = Reg(Bool())
  val addr = Reg(UInt(32.W))
  val size = Reg(UInt(2.W))
  val rdSigned = Reg(Bool())
  val wdata = Reg(UInt(32.W))
  val wstrb = Reg(UInt(4.W))
  // 通用切片保留任意 cacheable 载荷。ThinpadCore 的直接地址配置改为从已接受地址派生
  // 该位，其范围恰为 0x1c000000..0x1c7fffff 页面。捕获两个部分匹配，使实时 AGU
  // 到达该边界前最多经过一级 LUT；其已寄存 Q 值在下游周期于本地组合。
  val cacheablePayloadR = Reg(Bool())
  val cacheablePageHiR = RegInit(false.B)
  val cacheablePageLoR = RegInit(false.B)
  // 翻译后的物理地址和属性在现有请求切片边沿一并捕获。若从已寄存虚地址继续
  // 组合翻译，地址高位会穿过 DMW 匹配和 Scratch 分类后扇出到全部 BRAM 地址端口；
  // 在此提前寄存可在不增加请求周期的前提下终止该路径。DMW 仅替换 [31:29]，
  // 所以下方基于实时低 22 位的并行 Scratch 预分类仍与载荷精确对齐。
  private val translatedInput = if (translateAddress)
    Some(AddressTranslation(io.up.addr, io.addressMode)) else None
  val capturedAddr = translatedInput.map(_.paddr).getOrElse(io.up.addr)
  val capturedCacheable = translatedInput.map(_.cacheable).getOrElse(
    io.up.cacheable)
  val physicalAddr = addr
  val cacheable = if (translateAddress) cacheablePayloadR
  else if (deriveCacheableFromAddress)
    cacheablePageHiR && cacheablePageLoR
  else cacheablePayloadR
  val earlyStoreEligibleR = RegInit(false.B)
  val earlyStoreClassR = RegInit(false.B)
  val earlyRespPending = RegInit(false.B)
  // 数据字地址位的一个不同子集，足以保守证明已排队 load 不会与较旧 store 互为别名。
  // 8 个数据字低位为 255/256 的随机地址对保留 CN 快速交接，同时从实时 EXE 地址路径
  // 中移除 30 位比较及其五级 CARRY 链。键相等时只多等待一个周期；绝不允许同字 load
  // 越过其 store。
  val earlyStoreKeyR = Reg(UInt(8.W))
  val slowStoreDone = RegNext(io.downStoreDone && !earlyRespPending, false.B)
  val previewValid = RegInit(false.B)
  val previewSlot = Reg(Bool())
  // 载荷类别的独立已寄存副本。切片声明就绪时，它在 wr 旁预采样；输出端仅由 valid
  // 限定。让 io.up.req 远离该寄存器的 D 端组合逻辑，可避免在此时序边界重新构造 EXE
  // 请求限定路径。
  val residentReadClassR = RegInit(false.B)
  // 同周期的 bank 本地副本可防止标量 residentRead 网络驱动每个 BRAM 地址多路选择器
  // 的每一位。每个副本在构造时被物理保留，且仅服务一个 Scratch bank。
  val residentReadClassByBankR = RegInit(VecInit(
    Seq.fill(scratchGeometry.nBanks)(false.B)))
  dontTouch(residentReadClassByBankR)
  val normalSpecWordR = Reg(UInt(21.W))
  val normalLookupWordR = Reg(UInt(21.W))
  val readDataAddrR = Reg(UInt(32.W))
  val fastPathIdentityR = RegInit(false.B)
  dontTouch(normalSpecWordR)
  dontTouch(normalLookupWordR)
  dontTouch(readDataAddrR)

  // 提前完成 store 后仍保持全局内存顺序。后续 load 可能已经占据该槽。在精确
  // storeCommit 边沿，只有其数据字不可能与旧 store 互为别名时才可立即发射；同字 load
  // 保持隐藏到下一周期，避免观察到镜像前的值。
  val queuedLoadNonAlias = addr(9, 2) =/= earlyStoreKeyR
  val releaseLoadOnCommit = earlyRespPending && io.downStoreDone && valid &&
    !wr && queuedLoadNonAlias
  val issueDown = valid && (!earlyRespPending || releaseLoadOnCommit)
  val acceptDown = issueDown && io.down.addrOk
  // releaseLoadOnCommit 项必然包含 !wr，因此不可能出现在 store 完成情况。明确写出化简后
  // 完全等价的状态表达式，使 downStoreDone/s1Wr 远离 replaceReady、上游 addrOk 以及
  // 宽 EXE 接受使能组合逻辑。直接地址模式具有两个已寄存页面匹配项。在捕获边沿折叠
  // store/eligibility 对，使完整快速完成判定仍恰有 6 个寄存器源输入，可放入一个 LUT6。
  val earlyStoreDone = if (translateAddress)
    valid && !earlyRespPending && earlyStoreClassR && cacheable &&
      io.earlyStoreReady
  else if (deriveCacheableFromAddress)
    valid && !earlyRespPending && earlyStoreClassR && cacheablePageHiR &&
      cacheablePageLoR && io.earlyStoreReady
  else
    valid && !earlyRespPending && wr && cacheablePayloadR &&
      earlyStoreEligibleR && io.earlyStoreReady
  val previewReplacementCancelSafe =
    if (maskPreviewCancelOutput) !io.previewCancel else true.B
  val previewReadReplaceReady = if (allowPreviewReadReplacement)
    valid && !wr && previewValid && previewReplacementCancelSafe &&
      !earlyRespPending
  else false.B
  io.replaceReady := earlyStoreDone
  io.previewReadReplaceReady := previewReadReplaceReady
  // 专用替换窗口只放行 store，不将普通 read-to-read 变为直通切片。
  io.up.addrOk := !valid || earlyStoreDone ||
    (previewReadReplaceReady && io.up.wr)
  val acceptUp = io.up.req && io.up.addrOk

  val scratchAddressStage = Module(new ScratchAddressStage(scratchGeometry))
  // 空槽预跟踪下一载荷。满槽只有在旧载荷为 store 时才能被替换，因此 wr 也是安全的
  // 已寄存跟踪窗口。这样可从所有 bank 本地 CE 中移除 earlyStoreDone/ready，同时不改变
  // 精确替换边沿。
  scratchAddressStage.io.capture := !valid || wr
  scratchAddressStage.io.qualify := true.B
  // 只有地址低 22 位选择 ExtRAM 内的数据字。将实时分类器输入规范化到该页面，再使用
  // 下方捕获的精确页面位限定其已寄存结果。这样既保留完整地址谓词，又使普通 AGU 的
  // 高位进位链远离每个 Scratch 分类寄存器输入。
  scratchAddressStage.io.addr := Cat("h071".U(10.W), io.up.addr(21, 0))
  val stagedScratchMeta = scratchAddressStage.io.out
  // normalSpecWordR 与 bank 本地级在相同预跟踪/替换边沿捕获同一实时数据字。前者专供
  // DCache 推测地址使用，ScratchAddressStage 则提供等价的已寄存分类和物理独立 BRAM
  // 命令。
  val normalSpecAddr = Cat("h38".U(9.W), normalSpecWordR, 0.U(2.W))
  // Scratch 只接受规范物理 ExtRAM 窗口。DMW 重映射后的其他物理高位即使保留
  // 相同低 22 位，也必须交给普通 DCache/总线服务，避免读到错误镜像。
  val capturedExtPage = valid && cacheable &&
    ScratchWindow.isExtRamAlias(physicalAddr)
  io.scratchMeta.inWindow := stagedScratchMeta.inWindow && capturedExtPage
  io.scratchMeta.inPrecise := stagedScratchMeta.inPrecise && capturedExtPage
  io.scratchMeta.word := stagedScratchMeta.word
  io.scratchMeta.bankOh := Mux(capturedExtPage,
    stagedScratchMeta.bankOh, 0.U)
  io.scratchMeta.withinByBank := stagedScratchMeta.withinByBank
  io.residentRead := valid && residentReadClassR && capturedExtPage
  for (b <- 0 until scratchGeometry.nBanks) {
    io.residentReadByBank(b) :=
      valid && residentReadClassByBankR(b) && capturedExtPage
  }
  // 空槽预跟踪下一载荷。驻留 store 也可跟踪其潜在后继，因为可见载荷为 store 时不可能
  // 普通推测发射。在提前替换边沿，该逻辑在主载荷旁捕获精确后继；驻留读取会保持两个副本。
  // 可缓存指令/数据 RAM 页面共享高位 31:23 = 0x38，而位 22 保留在数据字地址中。低位
  // 为零，因为 DCache 的推测内存请求总是读取包含目标的完整数据字，并依据主载荷元数据
  // 执行字节提取。
  when(!valid || wr) {
    normalSpecWordR := io.up.addr(22, 2)
  }
  io.normalSpecAddr := normalSpecAddr
  io.normalLookupAddr := Cat(
    "h38".U(9.W), normalLookupWordR, 0.U(2.W))
  // readDataAddrR 保留物理独立的完整物理地址副本，供本地读数据从端使用。
  io.readDataAddr := readDataAddrR
  io.fastPathIdentity := valid && fastPathIdentityR

  // 切片声明就绪时预采样实时载荷。在真实接受边沿，这会捕获与 acceptUp 相同的值；没有
  // 请求时 valid 保持清零，因此载荷不可见。让 io.up.req 和 EXE 请求组合逻辑远离这些
  // 寄存器使能，可切断转发操作数 -> AGU -> 载荷 CE 时序路径。
  when(io.up.addrOk) {
    wr := io.up.wr
    addr := capturedAddr
    size := io.up.size
    rdSigned := io.up.rdSigned
    wdata := Mux(io.replaceWdataFromRead, io.down.rdata, io.up.wdata)
    wstrb := io.up.wstrb
    cacheablePayloadR := capturedCacheable
    cacheablePageHiR := io.up.addr(31, 27) === "b00011".U
    cacheablePageLoR := io.up.addr(26, 23) === "b1000".U
    normalLookupWordR := io.up.addr(22, 2)
    readDataAddrR := capturedAddr
    // AddressTranslation 只替换地址 [31:29]。在接受边沿保存三位相等且可缓存
    // 的证明，避免为当前载荷保留另一份 32 位虚地址和后置宽比较器。
    fastPathIdentityR := capturedCacheable &&
      capturedAddr(31, 29) === io.up.addr(31, 29)
    residentReadClassR := !io.up.wr
    for (b <- 0 until scratchGeometry.nBanks) {
      residentReadClassByBankR(b) := !io.up.wr
    }
    earlyStoreEligibleR := io.earlyStoreEligible
    earlyStoreClassR := io.up.wr && io.earlyStoreEligible
  }
  // 空切片中 addrOk 无条件为 true，因此 valid.next 恰好等于 io.up.req。明确写出该状态
  // 情况，使 earlyStoreDone/addrOk 远离通用请求令牌输入；满切片情况保留原有的
  // acceptUp 高于 acceptDown 的优先级。
  when(!valid) {
    valid := io.up.req
  }.elsewhen(acceptUp) {
    valid := true.B
  }.elsewhen(acceptDown) {
    valid := false.B
  }

  val previewNormalAccept = io.previewNormalReq && io.up.addrOk
  val previewCapture = previewNormalAccept && io.previewEligible &&
    io.previewIn.valid && !earlyRespPending && !earlyStoreDone &&
    !io.previewCancel
  when(previewNormalAccept) {
    previewValid := previewCapture
    previewSlot := io.previewIn.slot
  }.elsewhen(acceptDown || earlyRespPending || io.previewCancel) {
    previewValid := false.B
  }

  when(earlyStoreDone) {
    earlyRespPending := true.B
    earlyStoreKeyR := addr(9, 2)
  }.elsewhen(earlyRespPending && io.downStoreDone) {
    earlyRespPending := false.B
  }

  if (allowPreviewReadReplacement) {
    when(previewReadReplaceReady) {
      assert(io.down.req && io.down.addrOk && io.down.dataOk,
        "a replaceable BaseStream preview must complete in the same cycle")
    }
  }
  when(io.replaceWdataFromRead) {
    assert(allowPreviewReadReplacement.B && acceptUp && acceptDown &&
      previewReadReplaceReady && io.up.wr && io.up.size === 2.U &&
      io.up.wstrb.andR && io.down.dataOk,
      "read data may replace wdata only for an accepted preview-read to st.w handoff")
  }

  when(earlyStoreDone) {
    assert(io.down.addrOk,
      "an early-completed store must be accepted by the real DCache")
    assert(!io.down.dataOk,
      "the DCache store response must follow address acceptance")
  }

  // 提前完成的 store 仍在提交时，通用实例会保守屏蔽下游回复。ThinpadCore 具有更强的
  // 分离响应约定：可缓存 store 完成信号仅在 downStoreDone 上到达，而 down.dataOk
  // 只包含已寄存的读/MMIO 回复，在整个 earlyRespPending 期间不可能有效。生产配置省略
  // 该冗余屏蔽，使此远端 store 令牌无法经 MEM.ready 反馈到每个 EXE 接受寄存器。
  val visibleDownDataOk = if (maskEarlyPendingResponses)
    io.down.dataOk && !earlyRespPending else io.down.dataOk
  io.up.dataOk := earlyStoreDone || slowStoreDone || visibleDownDataOk
  io.up.rdata := io.down.rdata
  // 让 DCache 状态远离 ICache refill/前端控制组合逻辑。在 earlyStoreDone 边沿，
  // storeIntent 已为高并 snoop 精确的已接受地址：同时发生的末拍会被立即丢弃，而新发起
  // 或正在进行的同 cache line refill 会在下一周期被已寄存 snoop 标记失效。从下一周期
  // 到真实响应到达前，earlyRespPending 阻塞 refill；其清除后，DCache store buffer
  // 拥有该写入，!sbEmpty 在 ThinpadCore 中继续保持阻塞。
  io.earlyStorePending := earlyRespPending
  // 在完整 ThinpadCore 协议中，store 及其后续 load 共享该单一有序切片。因此 store
  // 提交只能与后续载荷捕获同时发生，绝不会与较旧的实时 preview 令牌同时发生；上方
  // previewCapture 仍拒绝该同边沿令牌。允许该实例从快速响应组合逻辑中省略实时取消项。
  // 独立用户默认保留保守组合屏蔽。
  val previewCancelSafe = if (maskPreviewCancelOutput) !io.previewCancel else true.B
  // previewValid 会在提前完成边沿及每个 pending 周期清零，因此 pending 屏蔽在所有
  // 实例中均为冗余。移除它可切断 earlyRespPending -> BaseStream.dataOk ->
  // MEM/EXE ready 路径。
  io.previewOut.valid := previewValid && previewCancelSafe
  io.previewOut.slot := previewSlot

  if (!maskPreviewCancelOutput) {
    when(io.previewCancel) {
      assert(!previewValid,
        "an ordered production store commit cannot overlap an older preview token")
    }
  }
  when(earlyRespPending) {
    assert(!previewValid,
      "an early store response and a live preview token are mutually exclusive")
  }
  if (!maskEarlyPendingResponses) {
    when(earlyRespPending) {
      assert(!io.down.dataOk,
        "production down.dataOk must exclude the pending store response")
    }
  }

  io.down.req := issueDown
  io.down.wr := wr
  io.down.addr := physicalAddr
  io.down.size := size
  io.down.rdSigned := rdSigned
  io.down.wdata := wdata
  io.down.wstrb := wstrb
  io.down.cacheable := cacheable

  when(previewValid) {
    assert(valid && !wr,
      "a preview token must belong to a queued read payload")
  }
  when(valid) {
    assert(residentReadClassR === !wr,
      "the local resident-read token must match the registered payload class")
    for (b <- 0 until scratchGeometry.nBanks) {
      assert(residentReadClassByBankR(b) === residentReadClassR,
        "each bank-local resident-read class must match the scalar token")
      assert(io.residentReadByBank(b) === io.residentRead,
        "each bank-local resident-read output must match the scalar token")
    }
    when(cacheable && !wr) {
      assert(io.normalSpecAddr(22, 2) === addr(22, 2),
        "the DCache normal speculative address must match the queued RAM word")
    }
    when(cacheable) {
      assert(io.normalLookupAddr(22, 2) === addr(22, 2),
        "the DCache normal lookup address must match the queued RAM word")
    }
  }.otherwise {
    assert(!io.residentRead,
      "an empty request slice must not expose a resident-read token")
  }
  when(acceptUp && earlyRespPending) {
    assert(!previewCapture,
      "a request queued behind an early store must not capture old pad data")
  }
  when(acceptUp && valid) {
    assert((earlyStoreDone ||
      (previewReadReplaceReady && io.up.wr)) && acceptDown,
      "a full request slice may only use an enabled replacement edge")
  }
  when(io.previewNormalReq) {
    assert(io.up.req,
      "a normal-request preview qualifier requires a real upstream request")
  }
  when(io.downStoreDone) {
    assert(!io.down.dataOk,
      "a cacheable store commit must use only the dedicated completion sideband")
  }
  when(releaseLoadOnCommit) {
    assert(io.downStoreDone && !wr && addr(9, 2) =/= earlyStoreKeyR &&
      queuedLoadNonAlias,
      "commit-edge release requires a queued non-aliasing load")
  }
  when(acceptUp && !io.previewNormalReq) {
    assert(!previewValid,
      "a preissue/non-normal accept must not replace a live preview token")
  }
}
