package mycpu

import circt.stage.ChiselStage
import java.nio.charset.StandardCharsets
import java.nio.file.{Files, Paths}

object Elaborate extends App {
  val rtlPath = Paths.get("../rtl/thinpad_core.sv").toAbsolutePath.normalize
  val config = ThinpadConfig()
  ChiselStage.emitSystemVerilogFile(
    gen = new ThinpadCore(config),
    args = Array("--target-dir", "../rtl"),
    firtoolOpts = Array(
      "-disable-all-randomization",
      "-strip-debug-info",
      "--lowering-options=disallowLocalVariables,disallowPackedArrays"
    )
  )

  // Chisel/FIRRTL 的 dontTouch 不会自动转化为 Vivado 的 DONT_TOUCH 属性。
  // 因此需要为辅助模块状态、每个辅助模块实例以及父级的每个辅助输出注入厂商属性。
  // 仅标记状态或网络并不足够：Vivado 可能在应用这些属性前合并等价实例。
  // 实例上的 DONT_TOUCH/KEEP_HIERARCHY 可阻止合并，而父级 KEEP 网络仍可自由布局布线。
  // 这些处理属于源码生成过程；官方流程直接使用已检查的生成 RTL，无须修改 Tcl 策略。
  val rtl = Files.readString(rtlPath, StandardCharsets.UTF_8)
  val moduleStart = rtl.indexOf("module DeferredSelectorBit(")
  require(moduleStart >= 0,
    "generated RTL is missing DeferredSelectorBit")
  val moduleEnd = rtl.indexOf("endmodule", moduleStart)
  require(moduleEnd > moduleStart,
    "generated DeferredSelectorBit module is unterminated")
  val declaration = "  reg deferredSelectorQ;"
  val attributedDeclaration =
    "  (* DONT_TOUCH = \"TRUE\" *) reg deferredSelectorQ;"
  val moduleText = rtl.substring(moduleStart, moduleEnd)
  require(moduleText.sliding(declaration.length).count(_ == declaration) == 1,
    "generated DeferredSelectorBit state declaration changed unexpectedly")
  val instancePattern = "DeferredSelectorBit deferredSelectorBits"
  val instanceCount = rtl.sliding(instancePattern.length)
    .count(_ == instancePattern)
  require(instanceCount == 64,
    s"expected 64 retained selector instances, found $instanceCount")
  val patchedModule = moduleText.replace(declaration, attributedDeclaration)
  val modulePatchedRtl = rtl.substring(0, moduleStart) + patchedModule +
    rtl.substring(moduleEnd)
  val selectorInstanceAttribute =
    "(* DONT_TOUCH = \"TRUE\", KEEP_HIERARCHY = \"TRUE\" *) "
  val deferredInstancePatchedRtl = modulePatchedRtl.replace(
    instancePattern, selectorInstanceAttribute + instancePattern)
  val deferredInstanceAttributePattern =
    selectorInstanceAttribute + instancePattern
  val deferredAttributedInstanceCount = deferredInstancePatchedRtl.sliding(
    deferredInstanceAttributePattern.length)
    .count(_ == deferredInstanceAttributePattern)
  require(deferredAttributedInstanceCount == 64,
    s"expected 64 retained selector-instance attributes, found " +
      deferredAttributedInstanceCount)

  // 元数据、保持态捕获、分支以及每组八位常驻数据均保留独立的一位叶节点。
  // first 已经蕴含 valid，因此 FIRRTL 会删除冗余的 valid 输入。
  // 将每个恒等叶节点替换为真实 LUT1 缓冲器，再保留相应单元及父级输出网络，
  // 防止综合器将它们重新折叠为一条跨器件网络。
  val leafModuleStart = deferredInstancePatchedRtl.indexOf(
    "module ResidentSelectorLeaf(")
  require(leafModuleStart >= 0,
    "generated RTL is missing ResidentSelectorLeaf")
  val leafModuleEnd = deferredInstancePatchedRtl.indexOf(
    "endmodule", leafModuleStart)
  require(leafModuleEnd > leafModuleStart,
    "generated ResidentSelectorLeaf module is unterminated")
  val leafDeclaration =
    "  wire residentSelectorLeaf = io_first;"
  val attributedLeafDeclaration =
    "  wire residentSelectorLeaf;\n" +
      "  (* DONT_TOUCH = \"TRUE\" *) LUT1 #(\n" +
      "    .INIT(2'h2)\n" +
      "  ) residentSelectorBuffer (\n" +
      "    .I0(io_first),\n" +
      "    .O(residentSelectorLeaf)\n" +
      "  );"
  val leafModuleText = deferredInstancePatchedRtl.substring(
    leafModuleStart, leafModuleEnd)
  require(leafModuleText.sliding(leafDeclaration.length)
    .count(_ == leafDeclaration) == 1,
    "generated ResidentSelectorLeaf function changed unexpectedly")
  val leafInstancePattern = "ResidentSelectorLeaf "
  val leafInstanceCount = deferredInstancePatchedRtl.sliding(
    leafInstancePattern.length)
    .count(_ == leafInstancePattern)
  require(leafInstanceCount == 24,
    s"expected 24 resident-selector leaves, found $leafInstanceCount")
  val patchedLeafModule = leafModuleText.replace(
    leafDeclaration, attributedLeafDeclaration)
  require(patchedLeafModule.sliding(
    "residentSelectorBuffer".length).count(_ ==
      "residentSelectorBuffer") == 1,
    "generated ResidentSelectorLeaf is missing its physical LUT1 buffer")
  val leafModulePatchedRtl = deferredInstancePatchedRtl.substring(
    0, leafModuleStart) + patchedLeafModule +
    deferredInstancePatchedRtl.substring(leafModuleEnd)
  val leafInstancePatchedRtl = leafModulePatchedRtl.replace(
    leafInstancePattern, selectorInstanceAttribute + leafInstancePattern)
  val leafInstanceAttributePattern =
    selectorInstanceAttribute + leafInstancePattern
  val leafAttributedInstanceCount = leafInstancePatchedRtl.sliding(
    leafInstanceAttributePattern.length)
    .count(_ == leafInstanceAttributePattern)
  require(leafAttributedInstanceCount == 24,
    s"expected 24 retained resident-leaf attributes, found " +
      leafAttributedInstanceCount)

  // 37 个八位辅助模块实现实际的首拍/保持态多路选择器：8 组操作数、4 组 PC、
  // 9 组 DecCtrl、4 组最终分支目标、8 组 EXE 和 4 组 ExeSkid 的 WB 乘积，
  // SLT 结果直接使用局部驻留操作数比较，不再额外实例化一个冗余 mux；四组
  // 算术结果使用下方独立的四选一辅助模块。
  // 分支/SLT 等已完成
  // 进位链后的选择仍保留层级。但 eval-44 的最差路径恰好穿过被冻结的
  // residentOperandSelect；eval-35/41--43 也多次从被冻结的 EXE
  // wbValueSelect 起始。因此对这 16 个实例及其输出网络解除物理冻结，仍保留
  // residentOperandFirstCopies 和 wbMulTagCopies 的寄存器副本。
  val select8InstancePattern = "ResidentSelect8 "
  val select8InstanceCount = leafInstancePatchedRtl.sliding(
    select8InstancePattern.length).count(_ == select8InstancePattern)
  require(select8InstanceCount == 37,
    s"expected 37 retained eight-bit selectors, found $select8InstanceCount")
  val allSelect8InstancePatchedRtl = leafInstancePatchedRtl.replace(
    select8InstancePattern,
    selectorInstanceAttribute + select8InstancePattern)
  val select8AttributePattern =
    selectorInstanceAttribute + select8InstancePattern
  val allSelect8AttributedCount = allSelect8InstancePatchedRtl.sliding(
    select8AttributePattern.length).count(_ == select8AttributePattern)
  require(allSelect8AttributedCount == 37,
    s"expected 37 retained eight-bit selectors, found " +
      allSelect8AttributedCount)
  val relaxedSelect8InstanceNames =
    (for {
      source <- 1 to 2
      group <- 0 until 4
    } yield s"residentOperandSelect${source}_$group") ++
      (for {
        source <- 1 to 2
        group <- 0 until 4
      } yield s"wbValueSelect${source}_$group")
  val select8InstancePatchedRtl = relaxedSelect8InstanceNames.foldLeft(
    allSelect8InstancePatchedRtl) { case (currentRtl, instanceName) =>
    val attributedInstance =
      selectorInstanceAttribute + select8InstancePattern + instanceName
    val occurrenceCount = currentRtl.sliding(attributedInstance.length)
      .count(_ == attributedInstance)
    require(occurrenceCount == 1,
      s"generated relaxed selector instance changed for $instanceName")
    currentRtl.replace(attributedInstance,
      select8InstancePattern + instanceName)
  }
  val retainedSelect8AttributedCount = select8InstancePatchedRtl.sliding(
    select8AttributePattern.length).count(_ == select8AttributePattern)
  require(retainedSelect8AttributedCount == 21,
    s"expected 21 physically retained eight-bit selectors, found " +
      retainedSelect8AttributedCount)
  // 每组字节的四个已完成算术候选和两个选择位可精确映射到一个 LUT6。保留
  // 这四个模块边界，防止综合器把任一公共选择重新分配到进位链输入端。
  val arithmeticSelectInstancePattern =
    "ArithmeticResultSelect8 arithmeticResultSelect_"
  val arithmeticSelectInstanceCount = select8InstancePatchedRtl.sliding(
    arithmeticSelectInstancePattern.length)
    .count(_ == arithmeticSelectInstancePattern)
  require(arithmeticSelectInstanceCount == 4,
    s"expected four arithmetic-result selectors, found " +
      arithmeticSelectInstanceCount)
  val arithmeticInstancePatchedRtl = select8InstancePatchedRtl.replace(
    arithmeticSelectInstancePattern,
    selectorInstanceAttribute + arithmeticSelectInstancePattern)
  val attributedArithmeticSelectPattern =
    selectorInstanceAttribute + arithmeticSelectInstancePattern
  val attributedArithmeticSelectCount = arithmeticInstancePatchedRtl.sliding(
    attributedArithmeticSelectPattern.length)
    .count(_ == attributedArithmeticSelectPattern)
  require(attributedArithmeticSelectCount == 4,
    s"expected four retained arithmetic-result selectors, found " +
      attributedArithmeticSelectCount)
  val deferredSelectorWireNames = Seq("deferred").flatMap { kind =>
    for {
      source <- 1 to 2
      bit <- 0 until 32
    } yield s"_${kind}SelectorBits${source}_${bit}_io_q"
  }
  val residentSelectorLeafWireNames = Seq(
    "_metaSelectorLeaf_io_q",
    "_captureSelectorLeaf_io_q",
    "_branchSelectorLeaf_io_q") ++
      (0 until 4).map(group =>
        s"_residentPcSelectLeaf_${group}_io_q") ++
      (0 until 9).map(group =>
        s"_residentCtrlSelectLeaf_${group}_io_q") ++
      (0 until 4).map(group =>
        s"_branchTargetSelectLeaf_${group}_io_q") ++
      (0 until 4).map(group =>
        s"_arithmeticResultSelectLeaf_${group}_io_q")
  val selectorWireNames = deferredSelectorWireNames ++
    residentSelectorLeafWireNames
  val oneBitWirePatchedRtl = selectorWireNames.foldLeft(
    arithmeticInstancePatchedRtl) {
    case (currentRtl, wireName) =>
      val wireDeclaration = s"  wire        $wireName;"
      val occurrenceCount = currentRtl.sliding(wireDeclaration.length)
        .count(_ == wireDeclaration)
      require(occurrenceCount == 1,
        s"generated selector wire declaration changed for $wireName")
      val attributedWire =
        s"  (* KEEP = \"TRUE\" *) wire        $wireName;"
      currentRtl.replace(wireDeclaration, attributedWire)
  }
  val select8WireNames =
    (0 until 4).map(group => s"_residentPcSelect_${group}_io_out") ++
      (0 until 9).map(group => s"_residentCtrlSelect_${group}_io_out") ++
      (0 until 4).map(group => s"_branchTargetSelect_${group}_io_out") ++
      (0 until 4).map(group =>
        s"_arithmeticResultSelect_${group}_io_out") ++
      (0 until 4).map(group => s"_wbValueSelect_${group}_io_out")
  val patchedRtl = select8WireNames.foldLeft(oneBitWirePatchedRtl) {
    case (currentRtl, wireName) =>
      val wireDeclaration = s"  wire [7:0]  $wireName;"
      val occurrenceCount = currentRtl.sliding(wireDeclaration.length)
        .count(_ == wireDeclaration)
      require(occurrenceCount == 1,
        s"generated resident-data wire declaration changed for $wireName")
      val attributedWire =
        s"  (* KEEP = \"TRUE\" *) wire [7:0]  $wireName;"
      currentRtl.replace(wireDeclaration, attributedWire)
  }
  val deferredWireAttribute =
    "(* KEEP = \"TRUE\" *) wire        " +
      "_deferredSelectorBits"
  val deferredAttributedWireCount = patchedRtl.sliding(
    deferredWireAttribute.length).count(_ == deferredWireAttribute)
  require(deferredAttributedWireCount == 64,
    s"expected 64 retained selector wire attributes, found " +
      deferredAttributedWireCount)
  val residentDataWireAttribute =
    "(* KEEP = \"TRUE\" *) wire [7:0]  _resident"
  val residentDataAttributedWireCount = patchedRtl.sliding(
    residentDataWireAttribute.length).count(_ == residentDataWireAttribute)
  require(residentDataAttributedWireCount == 13,
    s"expected 13 retained resident PC/control wires, found " +
      residentDataAttributedWireCount)
  val branchDataWireAttribute =
    "(* KEEP = \"TRUE\" *) wire [7:0]  _branchTargetSelect"
  val branchDataAttributedWireCount = patchedRtl.sliding(
    branchDataWireAttribute.length).count(_ == branchDataWireAttribute)
  require(branchDataAttributedWireCount == 4,
    s"expected four retained branch-target wires, found " +
      branchDataAttributedWireCount)
  val arithmeticDataWireAttribute =
    "(* KEEP = \"TRUE\" *) wire [7:0]  _arithmeticResultSelect"
  val arithmeticDataAttributedWireCount = patchedRtl.sliding(
    arithmeticDataWireAttribute.length).count(_ == arithmeticDataWireAttribute)
  require(arithmeticDataAttributedWireCount == 4,
    s"expected four retained arithmetic-result wires, found " +
      arithmeticDataAttributedWireCount)
  val wbDataWireAttribute =
    "(* KEEP = \"TRUE\" *) wire [7:0]  _wbValueSelect"
  val wbDataAttributedWireCount = patchedRtl.sliding(
    wbDataWireAttribute.length).count(_ == wbDataWireAttribute)
  require(wbDataAttributedWireCount == 4,
    s"expected four retained ExeSkid WB value-select wires, found " +
      wbDataAttributedWireCount)

  // 保留 12 个周期行为相同的 WB 类型寄存器。每个 Q 仅服务一组字节局部选择器；
  // 若没有厂商属性，综合器会将其重新合并到远端高扇出的 wbRegs.isMul 源。
  val wbMulTagDeclaration =
    "(?m)^(  )reg( +)(wbMulTagCopies_([0-9]+));$".r
  val wbMulTagMatches = wbMulTagDeclaration.findAllMatchIn(
    patchedRtl).toVector
  require(wbMulTagMatches.size == 12,
    s"expected 12 WB multiply-tag copies, found ${wbMulTagMatches.size}")
  val wbMulTagIndices = wbMulTagMatches.map(_.group(4).toInt).toSet
  require(wbMulTagIndices == (0 until 12).toSet,
    s"generated WB multiply-tag layout changed: $wbMulTagIndices")
  val retainedWbMulTagRtl = wbMulTagDeclaration.replaceAllIn(
    patchedRtl,
    matched =>
      matched.group(1) + "(* DONT_TOUCH = \"TRUE\" *) reg" +
        matched.group(2) + matched.group(3) + ";")
  // 保留 8 个周期行为相同的首拍常驻操作数选择器。每个 Q 仅服务一个字节局部
  // 数据多路选择器，从 ALU/DSP 时序中移除原有的寄存器到 LUT1 再到选择器路径。
  val residentOperandFirstCopyDeclaration =
    "(?m)^(  )reg( +)(residentOperandFirstCopies_([0-9]+));$".r
  val residentOperandFirstCopyMatches =
    residentOperandFirstCopyDeclaration.findAllMatchIn(
      retainedWbMulTagRtl).toVector
  require(residentOperandFirstCopyMatches.size == 8,
    s"expected 8 resident-operand selector copies, found " +
      residentOperandFirstCopyMatches.size)
  val residentOperandFirstCopyIndices = residentOperandFirstCopyMatches
    .map(_.group(4).toInt).toSet
  require(residentOperandFirstCopyIndices == (0 until 8).toSet,
    s"generated resident-operand selector-copy layout changed: " +
      residentOperandFirstCopyIndices)
  val retainedResidentOperandFirstRtl =
    residentOperandFirstCopyDeclaration.replaceAllIn(
      retainedWbMulTagRtl,
      matched =>
        matched.group(1) + "(* DONT_TOUCH = \"TRUE\" *) reg" +
          matched.group(2) + matched.group(3) + ";")
  // 控制选择令牌与首拍操作数令牌周期一致，但每个 Q 只驱动一个控制字节组。
  // 强制保留这些副本，防止综合重新合并成进入 ready 锥的高扇出根网。
  val residentCtrlFirstCopyDeclaration =
    "(?m)^(  )reg( +)(residentCtrlFirstCopies_([0-9]+));$".r
  val residentCtrlFirstCopyMatches = residentCtrlFirstCopyDeclaration
    .findAllMatchIn(retainedResidentOperandFirstRtl).toVector
  require(residentCtrlFirstCopyMatches.size == 9,
    s"expected 9 resident-control selector copies, found " +
      residentCtrlFirstCopyMatches.size)
  val residentCtrlFirstCopyIndices = residentCtrlFirstCopyMatches
    .map(_.group(4).toInt).toSet
  require(residentCtrlFirstCopyIndices == (0 until 9).toSet,
    s"generated resident-control selector-copy layout changed: " +
      residentCtrlFirstCopyIndices)
  val retainedResidentCtrlFirstRtl = residentCtrlFirstCopyDeclaration
    .replaceAllIn(
      retainedResidentOperandFirstRtl,
      matched =>
        matched.group(1) + "(* DONT_TOUCH = \"TRUE\" *) reg" +
          matched.group(2) + matched.group(3) + ";")
  // ScratchAddressStage 特意在每个物理存储体旁记录相同的低位地址。这些副本具有
  // 相同的 D/CE 信号，普通综合优化可能把它们重新合并为一个高扇出寄存器，
  // 因此生成声明必须带有 KEEP。KEEP 会保留独立的 Q 网络，同时允许寄存器自由布局；
  // 与 DONT_TOUCH 不同，它不会冻结周围的存储体局部逻辑。
  // ThinpadCore 会生成两种阶段模块，每种均按配置为每个存储体保留一个地址副本。
  // 预期数量从上方相同的生产配置推导，使有意的容量调整能同步更新此结构检查，
  // 而不会削弱检查本身。
  val scratchEnabled = config.scratchWords > 0
  val scratchBanks =
    (config.scratchWords + config.scratchBankWords - 1) /
      config.scratchBankWords
  val scratchStageVariants = 2
  val expectedScratchCopies = scratchBanks * scratchStageVariants
  val scratchWithinDeclaration =
    "(?m)^(  )reg( +)\\[14:0\\]( +)(withinByBankR_([0-9]+));$".r
  val scratchWithinMatches =
    scratchWithinDeclaration.findAllMatchIn(
      retainedResidentCtrlFirstRtl).toVector
  if (scratchEnabled) {
    require(scratchWithinMatches.size == expectedScratchCopies,
      s"expected $expectedScratchCopies Scratch address-copy registers, found " +
        scratchWithinMatches.size)
  }
  val scratchWithinIndices = scratchWithinMatches
    .groupBy(_.group(5).toInt)
    .view.mapValues(_.size).toMap
  if (scratchEnabled) {
    require(scratchWithinIndices ==
      (0 until scratchBanks).map(_ -> scratchStageVariants).toMap,
      s"generated Scratch address-copy layout changed: $scratchWithinIndices")
  }
  val retainedScratchRtl = if (scratchEnabled) {
    scratchWithinDeclaration.replaceAllIn(
        retainedResidentCtrlFirstRtl,
      matched =>
        matched.group(1) + "(* KEEP = \"TRUE\" *) reg" +
          matched.group(2) + "[14:0]" + matched.group(3) +
          matched.group(4) + ";"
    )
  } else retainedResidentCtrlFirstRtl
  val scratchKeepAttribute =
    "(* KEEP = \"TRUE\" *) reg"
  val scratchKeepCount = retainedScratchRtl.sliding(
    scratchKeepAttribute.length).count(_ == scratchKeepAttribute)
  if (scratchEnabled) {
    require(scratchKeepCount == expectedScratchCopies,
      s"expected $expectedScratchCopies retained Scratch address-copy " +
        "attributes, found " +
        scratchKeepCount)
  }

  // 保持规范字地址/标签寄存器与各存储体局部低位地址副本相互独立。没有此属性时，
  // 综合器可能将其低位折叠进某个 withinByBankR 副本，在布局布线后的 Scratch
  // 常驻命中路径上重新形成混合的标签比较与 BRAM 地址扇出。
  val scratchWordBits = ScratchGeometry(
    config.scratchWords,
    math.min(config.scratchWords, config.scratchPerWordValidWords),
    config.scratchBankWords).wordBits
  val scratchWordDeclaration =
    ("(?m)^(  )reg( +)\\[" + (scratchWordBits - 1) +
      ":0\\]( +)(wordR);$").r
  val scratchWordMatches =
    scratchWordDeclaration.findAllMatchIn(retainedScratchRtl).toVector
  if (scratchEnabled) {
    require(scratchWordMatches.size == scratchStageVariants,
      s"expected $scratchStageVariants retained Scratch word registers, found " +
        scratchWordMatches.size)
  }
  val retainedScratchWordRtl = if (scratchEnabled) {
    scratchWordDeclaration.replaceAllIn(
      retainedScratchRtl,
      matched =>
        matched.group(1) + "(* KEEP = \"TRUE\" *) reg" +
          matched.group(2) + "[" + (scratchWordBits - 1) + ":0]" +
          matched.group(3) + matched.group(4) + ";")
  } else retainedScratchRtl

  // SramReqSlice 保留两个规范字地址副本：一个为 DCache 的推测冲突/发起逻辑锥
  // 预跟踪可能的后继请求，另一个与可见载荷对齐，用于常规标签查询。KEEP 可防止
  // 两者重新合并进体系结构载荷寄存器，同时仍允许它们在 DCache 附近自由布局。
  val normalWordReplicaNames = Seq("normalSpecWordR", "normalLookupWordR")
  val retainedNormalSpecRtl = normalWordReplicaNames.foldLeft(
    retainedScratchWordRtl) { case (currentRtl, replicaName) =>
    val declaration =
      ("(?m)^(  )reg( +)\\[20:0\\]( +)(" + replicaName + ");$").r
    val matches = declaration.findAllMatchIn(currentRtl).toVector
    require(matches.size == 1,
      s"generated $replicaName declaration changed; found ${matches.size}")
    declaration.replaceAllIn(
      currentRtl,
      matched =>
        matched.group(1) + "(* KEEP = \"TRUE\" *) reg" +
          matched.group(2) + "[20:0]" + matched.group(3) +
          matched.group(4) + ";")
  }

  // BaseStream/Scratch 读数据端使用与可见载荷对齐的完整地址副本。
  // KEEP 阻止它重新合并进主载荷 addr，但不使用 DONT_TOUCH，仍允许布局工具
  // 将它放到本地读路径旁。
  val readDataAddrDeclaration =
    "(?m)^(  )reg( +)\\[31:0\\]( +)(readDataAddrR);$".r
  val readDataAddrMatches = readDataAddrDeclaration.findAllMatchIn(
    retainedNormalSpecRtl).toVector
  require(readDataAddrMatches.size == 1,
    s"expected one read-data address replica, found " +
      readDataAddrMatches.size)
  val retainedReadDataAddrRtl = readDataAddrDeclaration.replaceAllIn(
    retainedNormalSpecRtl,
    matched =>
      matched.group(1) + "(* KEEP = \"TRUE\" *) reg" +
        matched.group(2) + "[31:0]" + matched.group(3) +
        matched.group(4) + ";")

  // 8 组 Scratch 按需选择信号是周期行为相同的独热副本，每组只服务 4 位结果。
  // 保留这些寄存器，防止 Vivado 将它们重新合并为原来的 32 扇出选择器。
  val demandSelectorDeclaration =
    ("(?m)^(  )reg( +)\\[" + (scratchBanks - 1) +
      ":0\\]( +)(demandSelectorGroupR_([0-9]+));$").r
  val demandSelectorMatches = demandSelectorDeclaration.findAllMatchIn(
    retainedReadDataAddrRtl).toVector
  val demandSelectorGroups = 8
  if (scratchEnabled) {
    require(demandSelectorMatches.size == demandSelectorGroups,
      s"expected $demandSelectorGroups Scratch demand-selector groups, found " +
        demandSelectorMatches.size)
  }
  val demandSelectorIndices = demandSelectorMatches.map(
    _.group(5).toInt).toSet
  if (scratchEnabled) {
    require(demandSelectorIndices == (0 until demandSelectorGroups).toSet,
      s"generated Scratch demand-selector layout changed: " +
        demandSelectorIndices)
  }
  val demandSelectorRtl = if (scratchEnabled) {
    demandSelectorDeclaration.replaceAllIn(
      retainedReadDataAddrRtl,
      matched =>
        matched.group(1) + "(* DONT_TOUCH = \"TRUE\" *) reg" +
          matched.group(2) + "[" + (scratchBanks - 1) + ":0]" +
        matched.group(3) + matched.group(4) + ";")
  } else retainedReadDataAddrRtl

  // 保留周期行为相同的存储体/读响应选择器副本。其目的在于改善物理实现：每个 Q
  // 仅驱动一个存储体地址逻辑锥或一个四位到达响应逻辑锥，因此综合器不得将其
  // 重新合并为布局布线时序报告中出现的高扇出标量网络。
  val localBoolReplicaSpecs = if (scratchEnabled) Seq(
    "residentReadClassByBankR" -> scratchBanks,
    "hitRawSlotGroupR" -> 8) else Seq.empty
  val bankLocalSelectorRtl = localBoolReplicaSpecs.foldLeft(
    demandSelectorRtl) { case (currentRtl, (replicaName, expectedCount)) =>
    val declaration =
      ("(?m)^(  )reg( +)(" + replicaName + "_([0-9]+));$").r
    val matches = declaration.findAllMatchIn(currentRtl).toVector
    require(matches.size == expectedCount,
      s"expected $expectedCount $replicaName registers, found " +
        matches.size)
    val indices = matches.map(_.group(4).toInt).toSet
    require(indices == (0 until expectedCount).toSet,
      s"generated $replicaName layout changed: $indices")
    declaration.replaceAllIn(
      currentRtl,
      matched =>
        matched.group(1) + "(* DONT_TOUCH = \"TRUE\" *) reg" +
          matched.group(2) + matched.group(3) + ";")
  }

  // 这些标量寄存器与远端存储体独热信号周期行为相同，但特意在本地服务 Core
  // 完成逻辑锥和 DCache 回退逻辑锥。保留两份副本，防止 Vivado 将其重新折叠为
  // 跨存储体或逻辑。
  val scalarReplicaNames = if (scratchEnabled) Seq(
    "demandDoneR", "fbReqVisibleR", "scratchFwdIsShiftR") else Seq.empty
  val scalarReplicaRtl = scalarReplicaNames.foldLeft(bankLocalSelectorRtl) {
    case (currentRtl, replicaName) =>
      val declaration =
        ("(?m)^(  )reg( +)(" + replicaName + ");$").r
      val matches = declaration.findAllMatchIn(currentRtl).toVector
      require(matches.size == 1,
        s"generated $replicaName declaration changed; found ${matches.size}")
      declaration.replaceAllIn(
        currentRtl,
        matched =>
          matched.group(1) + "(* DONT_TOUCH = \"TRUE\" *) reg" +
            matched.group(2) + matched.group(3) + ";")
  }

  // 全局同步复位只驱动一个 ScratchPad 本地物理缓冲，其输出再在存储体区域内
  // 扇出。组合 LUT1 保持原复位边沿；模块边界、单元和父级网络共同阻止 Vivado
  // 将它折叠回跨十个 bank 的顶层高扇出网。
  val preservedScratchResetRtl = if (scratchEnabled) {
    val scratchResetModulePattern = "module ScratchResetBuffer("
    val scratchResetModuleCount = scalarReplicaRtl.sliding(
      scratchResetModulePattern.length).count(_ == scratchResetModulePattern)
    require(scratchResetModuleCount == 1,
      s"expected one ScratchResetBuffer module, found $scratchResetModuleCount")
    val scratchResetModuleStart = scalarReplicaRtl.indexOf(
      scratchResetModulePattern)
    val scratchResetModuleEnd = scalarReplicaRtl.indexOf(
      "endmodule", scratchResetModuleStart)
    require(scratchResetModuleEnd > scratchResetModuleStart,
      "generated ScratchResetBuffer module is unterminated")
    val scratchResetAssign = "  assign io_out = io_in;"
    val scratchResetBufferedLogic =
      "  (* KEEP = \"TRUE\" *) wire bufferedReset;\n" +
        "  (* DONT_TOUCH = \"TRUE\" *) LUT1 #(\n" +
        "    .INIT(2'h2)\n" +
        "  ) scratchResetBufferLut (\n" +
        "    .I0(io_in),\n" +
        "    .O(bufferedReset)\n" +
        "  );\n" +
        "  assign io_out = bufferedReset;"
    val scratchResetModuleText = scalarReplicaRtl.substring(
      scratchResetModuleStart, scratchResetModuleEnd)
    require(scratchResetModuleText.sliding(scratchResetAssign.length)
      .count(_ == scratchResetAssign) == 1,
      "generated ScratchResetBuffer function changed unexpectedly")
    val patchedScratchResetModule = scratchResetModuleText.replace(
      scratchResetAssign, scratchResetBufferedLogic)
    val scratchResetPatchedPatterns = Seq(
      "(* KEEP = \"TRUE\" *) wire bufferedReset;",
      "(* DONT_TOUCH = \"TRUE\" *) LUT1 #(",
      ".INIT(2'h2)",
      ") scratchResetBufferLut (",
      ".I0(io_in)",
      ".O(bufferedReset)",
      "assign io_out = bufferedReset;")
    scratchResetPatchedPatterns.foreach { pattern =>
      val count = patchedScratchResetModule.sliding(pattern.length)
        .count(_ == pattern)
      require(count == 1,
        s"generated ScratchResetBuffer pattern '$pattern' has count $count")
    }
    require(!patchedScratchResetModule.contains(scratchResetAssign),
      "generated ScratchResetBuffer retained its unbuffered assignment")
    val scratchResetModulePatchedRtl = scalarReplicaRtl.substring(
      0, scratchResetModuleStart) + patchedScratchResetModule +
      scalarReplicaRtl.substring(scratchResetModuleEnd)
    val scratchResetInstancePattern =
      "ScratchResetBuffer scratchResetBuffer ("
    val scratchResetInstanceCount = scratchResetModulePatchedRtl.sliding(
      scratchResetInstancePattern.length).count(_ == scratchResetInstancePattern)
    require(scratchResetInstanceCount == 1,
      s"expected one Scratch reset buffer, found $scratchResetInstanceCount")
    val scratchResetInstancePatchedRtl = scratchResetModulePatchedRtl.replace(
      scratchResetInstancePattern,
      selectorInstanceAttribute + scratchResetInstancePattern)
    val scratchResetWire = "  wire        _scratchResetBuffer_io_out;"
    val scratchResetWireCount = scratchResetInstancePatchedRtl.sliding(
      scratchResetWire.length).count(_ == scratchResetWire)
    require(scratchResetWireCount == 1,
      s"expected one Scratch reset-buffer output, found $scratchResetWireCount")
    val scratchResetWirePatchedRtl = scratchResetInstancePatchedRtl.replace(
      scratchResetWire,
      "  (* KEEP = \"TRUE\" *) wire        _scratchResetBuffer_io_out;")
    val scratchResetConnection =
      ".reset                       (_scratchResetBuffer_io_out),"
    val scratchResetConnectionCount = scratchResetWirePatchedRtl.sliding(
      scratchResetConnection.length).count(_ == scratchResetConnection)
    require(scratchResetConnectionCount == 1,
      s"expected one Scratch reset-buffer connection, found " +
        scratchResetConnectionCount)
    scratchResetWirePatchedRtl
  } else scalarReplicaRtl

  // 乘法输入级必须保持为 fabric FF，禁止 Vivado 将它们吸收到 DSP AREG/BREG；
  // 否则会重建 DSP→选择器→DSP 级联路径。
  val mulInputNames = Seq("mulSrc1InputR", "mulSrc2InputR")
  val preservedMulInputRtl = mulInputNames.foldLeft(preservedScratchResetRtl) {
    case (currentRtl, inputName) =>
      val inputDeclaration =
        ("(?m)^(  )reg( +)\\[31:0\\]( +)(" + inputName + ");$").r
      val matches = inputDeclaration.findAllMatchIn(currentRtl).toVector
      require(matches.size == 1,
        s"generated $inputName declaration changed; found ${matches.size}")
      inputDeclaration.replaceAllIn(
        currentRtl,
        matched =>
          matched.group(1) + "(* DONT_TOUCH = \"TRUE\" *) reg" +
            matched.group(2) + "[31:0]" + matched.group(3) +
            matched.group(4) + ";")
  }
  // 三个部分积寄存器必须保持为独立 DSP 乘积/PREG 边界。
  val mulPartialNames = Seq("mulLoLo", "mulLoHi", "mulHiLo")
  val preservedMulPartialRtl = mulPartialNames.foldLeft(preservedMulInputRtl) {
    case (currentRtl, partialName) =>
      val partialDeclaration =
        ("(?m)^(  )reg( +)\\[31:0\\]( +)(" + partialName + ");$").r
      val matches = partialDeclaration.findAllMatchIn(currentRtl).toVector
      require(matches.size == 1,
        s"generated $partialName declaration changed; found ${matches.size}")
      partialDeclaration.replaceAllIn(
        currentRtl,
        matched =>
          matched.group(1) + "(* DONT_TOUCH = \"TRUE\" *) reg" +
            matched.group(2) + "[31:0]" + matched.group(3) +
            matched.group(4) + ";")
  }
  // 若生产 Scratch 配置包含高地址 LUTRAM bank，则由分段单端口 Mem 实现。
  // 只在 CIRCT 为这些段去重生成的存储模块内标注 distributed；全局匹配同样的
  // Memory 声明会误伤 ICache/DCache/GPR 等其他存储器。下方硬检查同时
  // 防止后续 Chisel/CIRCT 变更把它拆成独立 R/W 端口或重新加入同步读地址级。
  val lutSegmentWords = 2048
  val lutSegmentCount = config.scratchBankWords / lutSegmentWords
  val blockRamBanks = config.scratchBlockRamWords / config.scratchBankWords
  val lutBankCount = scratchBanks - blockRamBanks
  require(lutBankCount >= 0,
    "the BRAM boundary cannot exceed the production Scratch bank count")
  val preservedLutSelectorRtl = if (lutBankCount == 0) {
    require(!preservedMulPartialRtl.contains("scratchLutSegments_") &&
      !preservedMulPartialRtl.contains("provenLutBanks_"),
      "an all-BRAM production configuration emitted a LUTRAM helper")
    preservedMulPartialRtl
  } else {
    val lutMemoryModuleName = s"scratchLutSegments_${lutSegmentWords}x32"
    val lutMemoryModuleStart = preservedMulPartialRtl.indexOf(
      s"module $lutMemoryModuleName(")
    require(lutMemoryModuleStart >= 0,
      s"generated RTL is missing $lutMemoryModuleName")
    val lutMemoryModuleEnd = preservedMulPartialRtl.indexOf(
      "endmodule", lutMemoryModuleStart)
    require(lutMemoryModuleEnd > lutMemoryModuleStart,
      s"generated $lutMemoryModuleName is unterminated")
    val lutMemoryModuleText = preservedMulPartialRtl.substring(
      lutMemoryModuleStart, lutMemoryModuleEnd)
    val lutMemoryDeclaration =
      s"  reg [31:0] Memory[0:${lutSegmentWords - 1}];"
    require(lutMemoryModuleText.sliding(lutMemoryDeclaration.length)
      .count(_ == lutMemoryDeclaration) == 1,
      s"generated $lutMemoryModuleName storage declaration changed")
    require(lutMemoryModuleText.contains("RW0_wmode") &&
      lutMemoryModuleText.contains("RW0_rdata") &&
      !lutMemoryModuleText.contains("_RW0_raddr_d0") &&
      !lutMemoryModuleText.contains(" R0_addr") &&
      !lutMemoryModuleText.contains(" W0_addr"),
      s"$lutMemoryModuleName must remain one asynchronous-read RW0 port")
    val attributedLutMemoryDeclaration =
      s"  (* ram_style = \"distributed\" *) reg [31:0] " +
        s"Memory[0:${lutSegmentWords - 1}];"
    val patchedLutMemoryModule = lutMemoryModuleText.replace(
      lutMemoryDeclaration, attributedLutMemoryDeclaration)
    val lutMemoryStyledRtl = preservedMulPartialRtl.substring(
      0, lutMemoryModuleStart) + patchedLutMemoryModule +
      preservedMulPartialRtl.substring(lutMemoryModuleEnd)

    val lutMemoryInstancePattern =
      s"$lutMemoryModuleName scratchLutSegments_"
    val lutMemoryInstanceCount = lutMemoryStyledRtl.sliding(
      lutMemoryInstancePattern.length).count(_ == lutMemoryInstancePattern)
    require(lutMemoryInstanceCount == lutSegmentCount,
      s"expected $lutSegmentCount local LUTRAM segment instances, found " +
        lutMemoryInstanceCount)
    val lutBankModuleName =
      s"SegmentedScratchLutBank_${config.scratchBankWords}_$lutSegmentWords"
    val lutBankInstancePattern = s"$lutBankModuleName provenLutBanks_"
    val lutBankInstanceCount = lutMemoryStyledRtl.sliding(
      lutBankInstancePattern.length).count(_ == lutBankInstancePattern)
    require(lutBankInstanceCount == lutBankCount,
      s"expected $lutBankCount segmented LUTRAM bank instances, found " +
        lutBankInstanceCount)

    // 八个周期行为相同的段选择令牌每个只服务四位输出。Chisel
    // dontTouch 只阻止 FIRRTL 删除；此处再阻止 Vivado 把它们合并回一个
    // 高扇出 16 位选择器。不保留整个 helper/存储实例，以免妨碍 RAM 推断。
    val lutSelectorDeclaration =
      ("(?m)^(  )reg( +)\\[" + (lutSegmentCount - 1) +
        ":0\\]( +)(segmentSelectCopiesR_([0-9]+));$").r
    val lutSelectorMatches = lutSelectorDeclaration.findAllMatchIn(
      lutMemoryStyledRtl).toVector
    val lutSelectorGroups = 8
    require(lutSelectorMatches.size == lutSelectorGroups,
      s"expected $lutSelectorGroups LUTRAM selector copies, found " +
        lutSelectorMatches.size)
    val lutSelectorIndices = lutSelectorMatches.map(_.group(5).toInt).toSet
    require(lutSelectorIndices == (0 until lutSelectorGroups).toSet,
      s"generated LUTRAM selector-copy layout changed: $lutSelectorIndices")
    lutSelectorDeclaration.replaceAllIn(
      lutMemoryStyledRtl,
      matched =>
        matched.group(1) + "(* DONT_TOUCH = \"TRUE\" *) reg" +
          matched.group(2) + "[" + (lutSegmentCount - 1) + ":0]" +
          matched.group(3) + matched.group(4) + ";")
  }

  Files.writeString(rtlPath, preservedLutSelectorRtl,
    StandardCharsets.UTF_8)
}
