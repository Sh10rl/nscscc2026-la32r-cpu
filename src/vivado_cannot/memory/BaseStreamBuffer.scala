package mycpu

import chisel3._
import chisel3.util._

// 两行只读 BaseRAM 流缓冲区。
//
// 它绝不阻塞按需访问：只有完整驻留且对齐的字才会命中，所有未命中仍走普通
// DCache 路径。检测到 BaseRAM 缓存行的第 0 个字时，会通过低优先级读端口调度
// 后续 16 字节行。该行为适配 STREAM，同时仍是通用顺序读取优化。
// 物理标签仅使用 21:4 位，与缓存标签完全一致。BaseRAM 写入会使两行全部失效，
// 并禁止预取直到 DCache 写直通缓冲区在物理上清空；ExtRAM 写入不受影响。
class BaseStreamBuffer(previewCancelExternal: Boolean = false) extends Module {
  val io = IO(new Bundle {
    val cpu = Flipped(new SramLikeIO)
    val cpuIsBase = Input(Bool())
    val hit = Output(Bool())

    // 在 SramReqSlice 上游地址进行提前查询；preview 是该切片下一周期返回的寄存令牌。
    val lookupAddr = Input(UInt(32.W))
    val lookupEligible = Input(Bool())
    val lookup = Output(new ScratchPreview)
    val preview = Input(new ScratchPreview)

    // 来自 SramReqSlice 的寄存体系结构观察信号。第 0 字请求等待期间它保持为电平；
    // resident/inflight/pending 检查保证重复周期具有幂等性。
    val triggerValid = Input(Bool())
    val triggerAddr = Input(UInt(32.W))

    // DCache 已接受非驻留按需请求；若目标为当前预取行，则在完成在途节拍后停止。
    val fallbackValid = Input(Bool())
    val fallbackAddr = Input(UInt(32.W))

    val storeCommit = Input(new StoreCommit)
    val storeBufferEmpty = Input(Bool())
    val mem = new SramLikeIO
  })

  def lineTag(a: UInt): UInt = a(21, 4)
  def wordOf(a: UInt): UInt = a(3, 2)
  def isBase(a: UInt): Bool = BusTarget.decode(a) === BusTarget.base

  val slotValid = RegInit(VecInit(Seq.fill(2)(false.B)))
  val slotTag = Reg(Vec(2, UInt(18.W)))
  val slotData = Reg(Vec(2, Vec(4, UInt(32.W))))
  val victimLru = RegInit(false.B) // false 表示槽位 0

  val lookupTag = lineTag(io.lookupAddr)
  val lookupHit0 = slotValid(0) && slotTag(0) === lookupTag
  val lookupHit1 = slotValid(1) && slotTag(1) === lookupTag
  val baseStore = io.storeCommit.valid && isBase(io.storeCommit.addr)
  val baseStoreFence = RegInit(false.B)
  when(baseStore) {
    baseStoreFence := true.B
  }.elsewhen(baseStoreFence && io.storeBufferEmpty) {
    baseStoreFence := false.B
  }

  // ThinpadCore 会在 BaseRAM 写提交的精确边沿，由 SramReqSlice 取消 preview 的捕获
  // 和消费。独立使用者仍保留保守的本地同周期屏蔽，除非显式采用该约定。
  val liveStoreSafe = if (previewCancelExternal) true.B else !baseStore
  val lookupRawValid = io.lookupEligible && !baseStoreFence && liveStoreSafe &&
    (lookupHit0 || lookupHit1)
  io.lookup.slot := !lookupHit0 && lookupHit1

  // 相对于请求地址，控制决策现在仅依赖寄存状态。在独立/保守约定下，需要重新检查
  // 所选槽位和写屏障，使同周期失效能够屏蔽已捕获令牌。ThinpadCore 则由单一有序
  // 请求切片负责取消：该切片只在驻留查询后捕获令牌，并断言 BaseRAM 写提交不会
  // 与有效令牌重叠。因此在生产约定中，preview.valid 已经是完整的驻留命中证明。
  // 再以 preview.slot 选择 slotValid 属于冗余操作，还会让响应穿过完整 MEM/EXE
  // ready 逻辑锥。
  val previewSlotValid = Mux(io.preview.slot, slotValid(1), slotValid(0))
  val residentHit = if (previewCancelExternal) {
    io.preview.valid
  } else {
    io.preview.valid && previewSlotValid && !baseStoreFence && liveStoreSafe
  }
  if (previewCancelExternal) {
    when(io.preview.valid) {
      assert(previewSlotValid && !baseStoreFence && !baseStore,
        "an externally protected BaseStream token must retain its resident slot")
    }
  }
  val selectedLine = Mux(io.preview.slot, slotData(1), slotData(0))
  val selectedWord = Mux1H(UIntToOH(wordOf(io.cpu.addr), 4), selectedLine)
  val hitFire = io.cpu.req && residentHit
  io.hit := residentHit
  io.cpu.addrOk := residentHit
  io.cpu.dataOk := hitFire
  io.cpu.rdata := selectedWord

  when(hitFire) {
    victimLru := !io.preview.slot // 另一槽位成为首选牺牲项
  }

  val fIdle :: fAddr :: fData :: Nil = Enum(3)
  val fState = RegInit(fIdle)
  val fillTag = Reg(UInt(18.W))
  val fillSlot = Reg(Bool())
  val beat = RegInit(0.U(2.W))
  val lineBuf = Reg(Vec(4, UInt(32.W)))
  val fillCancel = RegInit(false.B)

  val pendingValid = RegInit(false.B)
  val pendingTag = Reg(UInt(18.W))

  // 请求切片已使 triggerAddr 具备体系结构语义并保持稳定，但布局布线后，下一行
  // 地址递增及随后的 resident/pending 比较仍会在一个周期内到达所有填充状态寄存器。
  // 在此捕获完整候选值，只会让可选前瞻发起延后一周期；按需请求和驻留命中响应不变。
  val liveTrigTag = lineTag(io.triggerAddr)
  val liveTrigWord0 = wordOf(io.triggerAddr) === 0.U
  val liveTrigNotLast = liveTrigTag =/= ((1 << 18) - 1).U
  val triggerCapture = io.triggerValid && liveTrigWord0 && liveTrigNotLast &&
    !baseStore && !baseStoreFence
  val trigValidR = RegNext(triggerCapture, false.B)
  val trigTagR = Reg(UInt(18.W))
  val nextTagR = Reg(UInt(18.W))
  when(triggerCapture) {
    trigTagR := liveTrigTag
    nextTagR := liveTrigTag + 1.U
  }
  val trigTag = trigTagR
  val nextTag = nextTagR
  val nextResident = (slotValid(0) && slotTag(0) === nextTag) ||
    (slotValid(1) && slotTag(1) === nextTag)
  val nextInflight = fState =/= fIdle && fillTag === nextTag
  val nextPending = pendingValid && pendingTag === nextTag
  val newTrigger = trigValidR &&
    !baseStore && !baseStoreFence &&
    !nextResident && !nextInflight && !nextPending

  val fallbackCancels = io.fallbackValid && fState =/= fIdle &&
    lineTag(io.fallbackAddr) === fillTag
  val cancelNow = fillCancel || fallbackCancels || baseStore

  // 前一行在途期间保留一个触发器。顺序流量只需一行前瞻；只有当新触发器指向
  // 不同且仍有用的后继行时，才替换旧触发器。
  when(baseStore) {
    pendingValid := false.B
  }.elsewhen(newTrigger && fState =/= fIdle) {
    pendingValid := true.B
    pendingTag := nextTag
  }

  // 若前一行已驻留，则选择其相对槽位；否则优先选择无效项，最后选择 LRU 牺牲项。
  val startTag = Mux(pendingValid, pendingTag, nextTag)
  val previousTag = Mux(pendingValid, pendingTag - 1.U, trigTag)
  val normalStartSlot = Mux(slotValid(0) && slotTag(0) === previousTag, true.B,
    Mux(slotValid(1) && slotTag(1) === previousTag, false.B,
      Mux(!slotValid(0), false.B,
        Mux(!slotValid(1), true.B, victimLru))))
  // 前一写响应排空时，令牌可能仍在 SramReqSlice 中等待；消费前不得替换其所选槽位。
  // 同周期实时查询会在下方被屏蔽，并于下一周期回退到 DCache；若将它带入此牺牲项/
  // 更新逻辑锥，会破坏时序边界。
  val protect0 = io.preview.valid && !io.preview.slot
  val protect1 = io.preview.valid && io.preview.slot
  val startSlot = Mux(protect0, true.B,
    Mux(protect1, false.B, normalStartSlot))
  val startPending = fState === fIdle && pendingValid && !baseStoreFence
  val startDirect = fState === fIdle && !pendingValid && newTrigger &&
    !baseStoreFence
  // 本边沿的提交会使所有驻留/待处理 BaseRAM 映像失效。尤其不得发起旧的待处理后继行：
  // 边沿前 fState 仍为空闲，所以下方取消分支无法事后将刚创建的填充标记为污染。
  val startFill = (startPending || startDirect) && !baseStore
  // 启动填充可能在本边沿使驻留牺牲项失效；不得让同周期上游请求把该牺牲项捕获为
  // preview 令牌。已寄存请求保持完整，并安全转入 DCache 路径。
  io.lookup.valid := lookupRawValid && !startFill

  when(startFill) {
    fState := fAddr
    fillTag := startTag
    fillSlot := startSlot
    beat := 0.U
    fillCancel := false.B
    when(startSlot) { slotValid(1) := false.B }
      .otherwise { slotValid(0) := false.B }
    when(startPending) { pendingValid := false.B }
  }

  when(baseStore) {
    slotValid(0) := false.B
    slotValid(1) := false.B
    when(fState =/= fIdle) { fillCancel := true.B }
  }.elsewhen(fallbackCancels) {
    fillCancel := true.B
  }

  val lastBeat = beat === 3.U
  val nextBeat = beat + 1.U
  // 独立于取消状态捕获最终载荷。被取消填充会保持槽位无效，因此这些数据/标签位
  // 不可观察；成功填充写入的载荷与原来完全相同。这样可从宽槽位载荷使能中移除
  // 回退/DCache 完成链。
  val finalBeatData = Wire(Vec(4, UInt(32.W)))
  finalBeatData(0) := lineBuf(0)
  finalBeatData(1) := lineBuf(1)
  finalBeatData(2) := lineBuf(2)
  finalBeatData(3) := io.mem.rdata
  val captureFinalPayload = fState === fData && io.mem.dataOk && lastBeat
  when(captureFinalPayload) {
    when(fillSlot) {
      slotData(1) := finalBeatData
      slotTag(1) := fillTag
    }.otherwise {
      slotData(0) := finalBeatData
      slotTag(0) := fillTag
    }
  }
  // 一旦确认取消便不再发起新节拍；已在 fAddr 等待的请求仍保持到 addrOk，
  // 随后排空其响应。
  io.mem.req := fState === fAddr ||
    (fState === fData && io.mem.dataOk && !lastBeat && !cancelNow)
  io.mem.wr := false.B
  io.mem.addr := Cat("h070".U(10.W), fillTag,
    Mux(fState === fData, nextBeat, beat), 0.U(2.W))
  io.mem.size := 2.U
  io.mem.rdSigned := false.B
  io.mem.wdata := 0.U
  io.mem.wstrb := 0.U
  io.mem.cacheable := false.B

  // startFill 只可能在 fIdle 中有效，而缓存行节拍只可能在 fData 中被捕获。
  // 将载荷写入放在受 !startFill 保护的状态机之外，避免互斥的发起逻辑锥驱动全部
  // lineBuf 使能。
  when(fState === fData && io.mem.dataOk) {
    lineBuf(beat) := io.mem.rdata
  }

  when(!startFill) {
    switch(fState) {
      is(fIdle) { }
      is(fAddr) {
        when(io.mem.addrOk) { fState := fData }
      }
      is(fData) {
        when(io.mem.dataOk) {
          when(cancelNow) {
            fState := fIdle
            beat := 0.U
            fillCancel := false.B
          }.elsewhen(lastBeat) {
            when(fillSlot) {
              slotValid(1) := true.B
            }.otherwise {
              slotValid(0) := true.B
            }
            victimLru := !fillSlot
            fState := fIdle
            beat := 0.U
          }.otherwise {
            beat := nextBeat
            fState := Mux(io.mem.addrOk, fData, fAddr)
          }
        }
      }
    }
  }

  when(hitFire) {
    assert(io.cpu.addrOk && io.cpu.dataOk,
      "resident stream-buffer word must accept and complete together")
  }
  when(startFill && (protect0 || protect1)) {
    assert(!(protect0 && !startSlot) && !(protect1 && startSlot),
      "a BaseStream fill must not evict a captured resident token")
  }
}
