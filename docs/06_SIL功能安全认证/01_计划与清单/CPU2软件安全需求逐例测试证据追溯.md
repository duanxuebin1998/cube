# CPU2软件安全需求逐例测试证据追溯（待评审）

> 现行 2-13 SWSR V1.1 的逐条对应关系及新增测试证据见 [逐例证据追溯补充](CPU2软件安全需求逐例测试证据追溯补充.md)。下文保留 2026-11-15 复核的 V1.0 基线及当时的用例索引。

本稿已由不同执行方完成需求原文、用例存在与通过状态、引用文件身份及逐例辅助函数定位核对。33条需求具有局部软件证据关联，8条继续列明缺口，41条的完整充分性、适用性批准和正式签署均待责任人员确认。

[逐例输入与预期查阅补充](../../../outputs/cpu2-swreq41-trace-helper-addendum-20261115-r2/41条逐例输入预期查阅更正补充.md) · [逐例机器索引](../../../outputs/cpu2-swreq41-trace-helper-addendum-20261115-r2/per-case-helper-and-numeric-authority-addendum.json) · [本轮复核记录](../../../outputs/cpu2-swreq41-root-review-20261115-r1/root-partial-trace-review.json)

本候选依据当前2-13受控原文和需求索引，逐条列出已有通过用例支持的子条件及剩余核证条件。基线采用102/113份选定场景文件、Main34个环境、4822条命名用例与326093项比较的快照。

41条均完成原文核对，33条列出软件用例关联，关联分为局部条件待审、候选/相关机制支持和验证活动实例；8条保留缺证/过程或外部职责。共引用185个不同已通过用例、23个配置。全部41条的完整需求充分性与正式签署继续待审。

## 阅读与证据口径

- 每个用例均在原始loaded.tst实查，并在原始完整原生报告中实查tc-passed；原始结果、导出、报告、执行日志及资格文件的哈希已重新计算核对。
- 配套用例JSON保留每个用例的完整原始导出块。输入与预期由该导出块及其指向的冻结C/H与来源记录共同保存。涉及辅助函数时，按逐例补充表查询定义位置、文件指纹和对应数据节点。每项同时给出真实unit/subprogram、导出行和报告锚点。
- Main配置采用已发布Main34状态快照与对应原始PASS结果。近期配置另绑定各自独立实际资格。正式需求批准和测试预期充分性沿责任流程审查。
- host候选、假设私有入口、普通实现刻画和替代端口各自标明。聚合比较保留原谓词的成员检查，其实际成员逐项打印范围以原资格为准。
- Modbus失败批和Protocol/Entry5尚未完成合格功能执行的批次不进入通过用例集合。CPU3实现继续位于本轮测试范围外，其接口义务列为外部待办。

- OutputValue的6例按原执行时点收录。原动态进度库存08d1与当前1af71不同，原08d1完整字节归档已核到；原C/H/TST和报告/Core身份仍精确。该库存仅作Core哈希登记，未作为6例产品数据/预期解析。本候选不授予新重跑或当前整环境输入登记资格。 [输入角色与原字节归档核对](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/Output181历史进度输入角色核对.json>)

## 受控来源

[2-13受控原文](<D:/CUBE/docs/06_SIL功能安全认证/07_北德SIL认证文件/历史文档/2-13 软件安全需求规范 SWSR_DSM_V1.0_需求追溯基线.docx>)  SHA-256 `9881993344272266be8bcb1944f8914db4b92e9cd5c68bec81d8fba3451dad10`

[41条需求索引](<D:/CUBE/VectorCAST/inventory/cpu2-safety-requirements-index.json>)  SHA-256 `b613e971397d0b8af18980a186e05f5d6293f1e86069766714b888089f5686b2`

[原追溯旧稿](<D:/CUBE/VectorCAST/inventory/cpu2-requirement-case-trace-proposal.json>)  SHA-256 `7ed27aad8c7ed6d64559f29c88d3a21aef58d99b8965d26192ba0a78d88ea9ad`

## 41条逐项追溯

### SWSR-DSM-010

> SIL 配置仅允许使用经批准的 CPU1 端点、DM4 运行数据 Profile 及界位对应的唯一 safety_function_id。Profile 规定安全数据字段及诊断规则。功能标识或必需字段集未批准、身份或协议不匹配、会话建立失败时，不得形成安全结果，也不得改用普通协议继续安全测量。

**适用性候选判断**　CPU2消费者直接适用，CPU1和批准合同为外部前置

**关联性质**　局部软件子条件关联，适用范围和充分性等待责任人员逐项复核。

- **P5-TRACE-001**　CPU2_PROFILE_REGISTRY。用例 `REG_LOOKUP_CANDIDATE_PRODUCTION`。
  已有子条件为未准入合同的生产消费拒绝。require_production_admission=1，依赖提供者返回结构合法但未准入的本地测试合同，Native核对NOT_ADMITTED与空输出指针。
  适用边界为批准的CPU1端点、Profile与唯一功能基线及审批记录，真实HELLO/START入口，失败后安全结果禁止与普通协议降级排斥。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/registry/native-validation/full-report.html#TestCase_193_REG_LOOKUP_CANDIDATE_PRODUCTION>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/registry/native-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **P5-TRACE-002**　CPU2_PROFILE_REGISTRY。用例 `REG_LOOKUP_UNKNOWN_SAFETY_FUNCTION_ID`。
  已有子条件为未知功能标识的精确键查找拒绝。固定本地注册表和单一未知safety_function_id，核对BAD_PROFILE与空输出指针。
  适用边界为批准的CPU1端点、Profile与唯一功能基线及审批记录，真实HELLO/START入口，失败后安全结果禁止与普通协议降级排斥。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/registry/native-validation/full-report.html#TestCase_201_REG_LOOKUP_UNKNOWN_SAFETY_FUNCTION_ID>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/registry/native-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **P5-TRACE-003**　CPU2_PROFILE_REGISTRY。用例 `REG_LOOKUP_DUPLICATE`。
  已有子条件为重复四元组合同的歧义拒绝。提供者返回两个相同键，查找返回BAD_PROFILE且不返回合同。该提供者为外部注册表依赖替代。
  适用边界为批准的CPU1端点、Profile与唯一功能基线及审批记录，真实HELLO/START入口，失败后安全结果禁止与普通协议降级排斥。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/registry/native-validation/full-report.html#TestCase_197_REG_LOOKUP_DUPLICATE>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/registry/native-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **P5-TRACE-004**　CPU2_SENSORSAFE_PROFILE。用例 `REQUIRED_PRODUCTION_CLOSED`。
  已有子条件为Profile生产准入消费门禁。真实CheckRequiredFields消费未准入合同，要求生产准入时返回PROFILE_NOT_ADMITTED。
  适用边界为批准的CPU1端点、Profile与唯一功能基线及审批记录，真实HELLO/START入口，失败后安全结果禁止与普通协议降级排斥。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/profile-validation-r2/full-report.html#TestCase_366_REQUIRED_PRODUCTION_CLOSED>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/profile-validation-r2/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N01**　CPU2_SENSOR_SAFE_B02_SERVICE。用例 `B02_CLIENT_START_REAL_UNADMITTED`、`B02_CLIENT_START_UNKNOWN_KEY`、`B02_CHAIN_SERVICE_HELLO_AND_PRODUCTION_START_REJECT`。
  已有子条件为实际客户端/服务在真实注册表未准入或键未知时拒绝 START。链场景中的 HELLO 及生产 START 拒绝保留在同一用例。
  适用边界为已批准 CPU1/Profile/唯一功能值和成功生产 START 尚缺。该用例中的提供者、传输和身份存储按原装置配置。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/b02-204-approved-canonical-validation/full-report.html#TestCase_333_B02_CLIENT_START_REAL_UNADMITTED>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/b02-204-approved-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

**剩余条件**　缺少批准的CPU1端点、DM4 Profile、唯一功能标识和必须字段集基线。生产入口的成功HELLO/START、失败禁止安全结果及普通协议降级排斥需同链验证。

**下一步所需输入或执行**　提供经批准的端点/Profile/function四元组及原始头/源码基线，再以真实公开入口构造合法与各不匹配案例，并观察结果撤销和无降级调用。

**待办类别**　UPSTREAM_DECISION、SOFTWARE_INTEGRATION、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-011

> CPU1 仅在合法 START_STREAM 成功后按 DM4 运行数据 Profile周期上报同一采样的完整快照；未活动、复位、故障或 STOP_STREAM 后应保持静默。

**适用性候选判断**　需求执行主体CPU1，CPU2作为消费者观测

**关联性质**　尚未建立适用的通过行为用例映射。

本快照未建立能证明该条件的已通过行为用例关联。所需过程或外部职责证据按下述输入补齐。

**剩余条件**　本轮没有CPU1被测实现的实际运行用例。报文编解码或CPU2侧静默计时不证明CPU1只在合法START后上报同采样完整快照。

**下一步所需输入或执行**　提供受控CPU1源码/构建和镜像身份，联合抓取START成功前后、未活动、复位、故障和STOP后的完整串口流与采样标记。

**待办类别**　CPU1_EXTERNAL_EVIDENCE、TARGET_BOARD、HUMAN_APPLICABILITY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-012

> CPU2 应整帧验收端点身份、协议、会话、序号、采样计数、数据年龄、Profile、safety_function_id、配置摘要、有效字段、状态、诊断和 CRC；任一检查条件失败时应拒绝整帧并撤销可信快照。

**适用性候选判断**　CPU2整帧消费适用

**关联性质**　局部软件子条件关联，适用范围和充分性等待责任人员逐项复核。

- **P5-TRACE-005**　CPU2_FRAME。用例 `GOLDEN_INVALID_RUNTIME_REPORT_CRC`。
  已有子条件为运行帧CRC错误拒绝。固定损坏CRC报文返回BAD_CRC，保留该解码接口的输出哨兵判据。Frame接口自身不执行Monitor撤销。
  适用边界为真实接收路径中Frame CRC、Profile实际解析和Monitor撤销的串接，端点与全条件覆盖，所有拒绝到安全结果链的传播。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/frame-validation-r2/full-report.html#TestCase_244_GOLDEN_INVALID_RUNTIME_REPORT_CRC>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/frame-validation-r2/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **P5-TRACE-006**　CPU2_FRAME。用例 `GOLDEN_INVALID_RUNTIME_REPORT_RETIRED_WIRE_FORMAT_0X01`。
  已有子条件为旧协议格式拒绝。固定wire_format=0x01运行报文返回BAD_WIRE_FORMAT_VERSION。
  适用边界为真实接收路径中Frame CRC、Profile实际解析和Monitor撤销的串接，端点与全条件覆盖，所有拒绝到安全结果链的传播。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/frame-validation-r2/full-report.html#TestCase_245_GOLDEN_INVALID_RUNTIME_REPORT_RETIRED_WIRE_FORMAT_0X01>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/frame-validation-r2/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **P5-TRACE-007**　CPU2_SENSORSAFE_PROFILE。用例 `LEG_MISSING_REQUIRED_FIELDS`。
  已有子条件为DM4必需字段缺失拒绝。给定合同与已解码payload，真实CheckRequiredFields对缺失字段返回DATA_INVALID。
  适用边界为真实接收路径中Frame CRC、Profile实际解析和Monitor撤销的串接，端点与全条件覆盖，所有拒绝到安全结果链的传播。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/profile-validation-r2/full-report.html#TestCase_258_LEG_MISSING_REQUIRED_FIELDS>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/profile-validation-r2/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **P5-TRACE-008**　CPU2_SENSORSAFE_PROFILE。用例 `LEG_FULL_DM4_RUNTIME_ROUNDTRIP`。
  已有子条件为固定DM4载荷与运行帧编解码往返。真实payload编码、Frame编码/解码和payload解码保全固定字段，同时生产准入仍返回NOT_ADMITTED。该路径未调用Monitor。
  适用边界为真实接收路径中Frame CRC、Profile实际解析和Monitor撤销的串接，端点与全条件覆盖，所有拒绝到安全结果链的传播。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/profile-validation-r2/full-report.html#TestCase_259_LEG_FULL_DM4_RUNTIME_ROUNDTRIP>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/profile-validation-r2/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **P5-TRACE-009**　CPU2_SENSORSAFE_MONITOR。用例 `MON_PUBLISH_WRONG_SESSION`。
  已有子条件为Monitor当前会话匹配与本地快照撤销。输入已解码frame与外部profile_result=OK，错误会话返回BAD_SESSION，Native核对valid撤销及完整context状态。
  适用边界为真实接收路径中Frame CRC、Profile实际解析和Monitor撤销的串接，端点与全条件覆盖，所有拒绝到安全结果链的传播。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/full-report.html#TestCase_228_MON_PUBLISH_WRONG_SESSION>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **P5-TRACE-010**　CPU2_SENSORSAFE_MONITOR。用例 `MON_PUBLISH_DIAG_REJECT`。
  已有子条件为Monitor拒绝合同规定的诊断位。已解码frame和测试本地合同输入，拒绝诊断位触发BAD_DIAGNOSTIC并撤销本地可信标志。
  适用边界为真实接收路径中Frame CRC、Profile实际解析和Monitor撤销的串接，端点与全条件覆盖，所有拒绝到安全结果链的传播。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/full-report.html#TestCase_237_MON_PUBLISH_DIAG_REJECT>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

**剩余条件**　已有组件字段门禁尚需汇成生产整帧验收链。数据年龄/协议/诊断由不同组件或装置输入，任一失败撤销可信快照的全矩阵待补。

**下一步所需输入或执行**　冻结已批准Profile及身份/诊断规则，按真实Frame→Profile→Monitor→搜索消费路径逐字段单变异，记录每次拒绝和快照撤销。

**待办类别**　SOFTWARE_INTEGRATION、UPSTREAM_DECISION、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-020

> 界位安全测量应采用独立安全路径；不得直接调用现有普通测量实现，也不得以普通测量作为故障后的降级路径。正常持续跟踪时，界位变化至输出更新的响应时间不得超过 1 s，软件应尽快处理，不设置人为等待时间。对外声明的最大跟随速度为 20 mm/s；软件设计应支持高于该值的跟随能力，不以 20 mm/s 设置程序限速。在设备规定的整个工作温度范围内，界位测量与电流输出的综合误差不得超过本机量程跨度（上限减下限）的 0.03%。

**适用性候选判断**　CPU2安全算法适用，性能/精度依赖整机

**关联性质**　相关机制或候选支持，尚无该需求子条件在完整适用接口的资格结论。

- **N06**　CPU2_SAFETY_RUNTIME。用例 `LEG_RUNTIME_NORMALSTABLEPUBLISH`、`LEG_RUNTIME_TRACKINGREFRESHPUBLISH`、`LEG_RUNTIME_LEAVINGBANDINVALIDATESFIRST`。
  已有子条件为给定可信输入事件时，搜索/稳定发布/跟踪更新及离开允许带先失效的状态逻辑得到数值比较。
  适用边界为完整独立安全路径与普通路径隔离、实际 1 s 响应、20 mm/s 以上能力、全温量程误差均未由这些主机事件试验证明。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/full-report.html#TestCase_231_LEG_RUNTIME_NORMALSTABLEPUBLISH>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

**剩余条件**　仍需独立安全调用图、禁止普通测量/降级的路径证明；正常响应≤1s、跟随能力高于20mm/s且无20mm/s人为限速、全温0.03%量程跨度综合误差待验证。

**下一步所需输入或执行**　提供批准安全入口/输出与普通测量隔离设计，统一目标镜像；用可追溯位移、电流、温度及统一时基完成速度/响应/全温误差矩阵。

**待办类别**　SOFTWARE_CALLGRAPH、TARGET_BOARD、CALIBRATED_INSTRUMENTS、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-021

> 新的安全开始命令须通过配置、Profile、功能标识、电源、位置、运动及所需输出检查，再按命令邮箱、电机、UART6 顺序取得资源，才可建立会话并运动。SIL 检查四路继电器；电流开启时还须满足 SWSR-DSM-025，初始化失败同时禁止普通和 SIL 测量；关闭时跳过电流检查。失败提示原因，不自动改参数。

**适用性候选判断**　CPU2安全进入与输出准入适用

**关联性质**　局部软件子条件关联，适用范围和充分性等待责任人员逐项复核。

- **N01**　CPU2_SENSOR_SAFE_B02_SERVICE。用例 `B02_CLIENT_START_REAL_UNADMITTED`、`B02_CLIENT_START_UNKNOWN_KEY`、`B02_CHAIN_SERVICE_HELLO_AND_PRODUCTION_START_REJECT`。
  已有子条件为实际客户端/服务在真实注册表未准入或键未知时拒绝 START。链场景中的 HELLO 及生产 START 拒绝保留在同一用例。
  适用边界为已批准 CPU1/Profile/唯一功能值和成功生产 START 尚缺。该用例中的提供者、传输和身份存储按原装置配置。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/b02-204-approved-canonical-validation/full-report.html#TestCase_333_B02_CLIENT_START_REAL_UNADMITTED>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/b02-204-approved-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N10**　CPU2_SAFETY_RUNTIME。用例 `LEG_RUNTIME_CONFIGVALIDATOR`、`LEG_RUNTIME_PORTFAILURETRIPS`、`LEG_RUNTIME_POSITIONDIRECTIONLIMITS`、`LEG_RUNTIME_MOTIONFACTS`。
  已有子条件为配置校验、端口失败、位置方向边界及装置提交的运动事实在运行核中的拒绝/故障逻辑得到比较。
  适用边界为端口回执是受控输入。HSI 实际故障、资源顺序、四路/电流准入与真实位置、限位确认继续联测。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/full-report.html#TestCase_263_LEG_RUNTIME_CONFIGVALIDATOR>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N14**　CPU2_RUNTIME_OWNER_ORIGINAL_HOST。用例 `LEG_OWNER_INIT_AND_CONTEXT_VALIDATION`、`LEG_OWNER_CONTEXT_BINDING`、`LEG_OWNER_REPLAY_AND_GENERATION_MISMATCH`、`LEG_OWNER_FAULT_COMMIT_CHAIN`。
  已有子条件为原始 host owner 候选验证上下文绑定、重放/代际不匹配和故障提交链。
  适用边界为owner 候选控制权及生产部署待审。它不能证明现网非安全功能完全非干扰，也未替代真实资源/协议链。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-full15-array-r2-canonical-validation/full-report.html#TestCase_31_LEG_OWNER_INIT_AND_CONTEXT_VALIDATION>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-full15-array-r2-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N15**　CPU2_RESOURCE_LEDGER_CANDIDATE。用例 `VCASTLEDGER_ALLRESOURCELIFECYCLES`、`VCASTLEDGER_REJECTIONPRESERVESSTATE`、`VCASTLEDGER_UART6ROLES`、`VCASTLEDGER_UNKNOWNCLEANUP`。
  已有子条件为候选台账对各资源生命周期、非法请求不改状态、UART6 角色与未知清理条件进行显式比较。
  适用边界为值级候选台账不是实际命令邮箱→电机→UART6 获取序列。生产权限和并发获取链仍需集成。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/ledger-gap-managed-validation/native-validation/full-report.html#TestCase_170_VCASTLEDGER_ALLRESOURCELIFECYCLES>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/ledger-gap-managed-validation/native-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

**剩余条件**　零散门禁和候选台账尚未证明完整公开入口先检查、再按邮箱→电机→UART6获取资源、再建会话/运动；四路继电器和可选电流全部准入还缺组合。

**下一步所需输入或执行**　提供批准SIL配置和电流开/关两工况，从真实新开始命令逐项拒绝并记录不改参数、错误原因、全部资源调用顺序和无运动。

**待办类别**　SOFTWARE_INTEGRATION、UPSTREAM_DECISION、TARGET_BOARD、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-022

> 搜索和跟踪仅使用当前会话内完整验收且未过期的可信快照，并监督位置、限位、失步、运行时间和停止确认。电机 SPI 访问应在有限时间内返回，沿用驱动错误码和停机处理；具体超时由 HSI 确定。应区分驱动器故障与通信失败，核对驱动状态、运动命令和位置；失败不得继续使用原位置和结果。

**适用性候选判断**　CPU2可信输入消费和运动监督适用

**关联性质**　局部软件子条件关联，适用范围和充分性等待责任人员逐项复核。

- **P5-TRACE-011**　CPU2_SENSORSAFE_MONITOR。用例 `MON_READ_EXACT_EXPIRY`。
  已有子条件为独立截止点到达后的旧快照拒绝。在now恰等于snapshot_expire_time时Read返回DEADLINE_EXPIRED，核对上下文失效和144字节读取输出清零。
  适用边界为搜索/跟踪实际消费授权，真实新鲜度来源，位置、限位、失步、运行时长、停止确认，SPI/HSI截止、驱动故障分类和旧结果撤销。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/full-report.html#TestCase_262_MON_READ_EXACT_EXPIRY>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **P5-TRACE-012**　CPU2_SENSORSAFE_MONITOR。用例 `MON_PUBLISH_WRONG_SESSION`。
  已有子条件为当前会话绑定的输入门禁。显式给定当前期望会话和错误frame会话，核对拒绝及本地失效状态。
  适用边界为搜索/跟踪实际消费授权，真实新鲜度来源，位置、限位、失步、运行时长、停止确认，SPI/HSI截止、驱动故障分类和旧结果撤销。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/full-report.html#TestCase_228_MON_PUBLISH_WRONG_SESSION>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **P5-TRACE-013**　CPU2_SAFETY_SNAPSHOTS。用例 `LEG_VCASTINPUT_IDENTITYGATE`。
  已有子条件为冻结复合输入的启动与会话身份一致性。纯值assembly中分别改变boot/session/time-domain绑定，真实Build返回既有身份错误。未读取实时端口。
  适用边界为搜索/跟踪实际消费授权，真实新鲜度来源，位置、限位、失步、运行时长、停止确认，SPI/HSI截止、驱动故障分类和旧结果撤销。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/snapshots/native-validation/full-report.html#TestCase_221_LEG_VCASTINPUT_IDENTITYGATE>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/snapshots/native-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **P5-TRACE-014**　CPU2_SAFETY_SNAPSHOTS。用例 `LEG_VCASTINPUT_AGEGATE`。
  已有子条件为复合输入各来源年龄上界。固定传感器、位置、运动时刻与年龄预算，真实Build核对有效边界和各超龄拒绝。
  适用边界为搜索/跟踪实际消费授权，真实新鲜度来源，位置、限位、失步、运行时长、停止确认，SPI/HSI截止、驱动故障分类和旧结果撤销。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/snapshots/native-validation/full-report.html#TestCase_225_LEG_VCASTINPUT_AGEGATE>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/snapshots/native-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N10**　CPU2_SAFETY_RUNTIME。用例 `LEG_RUNTIME_CONFIGVALIDATOR`、`LEG_RUNTIME_PORTFAILURETRIPS`、`LEG_RUNTIME_POSITIONDIRECTIONLIMITS`、`LEG_RUNTIME_MOTIONFACTS`。
  已有子条件为配置校验、端口失败、位置方向边界及装置提交的运动事实在运行核中的拒绝/故障逻辑得到比较。
  适用边界为端口回执是受控输入。HSI 实际故障、资源顺序、四路/电流准入与真实位置、限位确认继续联测。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/full-report.html#TestCase_263_LEG_RUNTIME_CONFIGVALIDATOR>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N26**　CPU2_TMC5130_DEFAULT_R1。用例 `TMC140`、`TMC143`、`TMC156`、`TMC186`、`TMC193`、`TMC196`、`TMC240`。
  已有子条件为驱动无效长度、失败后成功、两阶段寄存器读取、稳定采样和有限重试初始化的完整SPI事务/返回/诊断得到比较。
  适用边界为SPI、CPU、SysTick和GPIO为明确装置。真实HSI截止、驱动硬件故障分类和从安全搜索入口的旧结果撤销仍待验证。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/tmc5130-289-execution-r1/core-report/full-report.html#TestCase_429_TMC140>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/tmc5130-289-execution-r1/core-report/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/tmc5130-289-runtime-actual-independent-r1/actual-r1/qualification.json>)

- **N28**　CPU2_MOTOR_ENCODER_DEFAULT_R2。用例 `MJP001`、`MJP026`、`MJP051`、`MJP111`、`MJP128`、`MJP133`。
  已有子条件为真实运动入口的ISR拒绝、24bit速度拒绝、不发布部分运动观察、首错返回以及停止第3/第8个真实TMC SPI事务失败得到比较。
  适用边界为所列停止/观察用例的MotionAPI→TMC调用按联合环境执行。完整嵌套入口顺序未获Native逐入口资格，编码器/AS全链、实际硬件和SIL入口授权继续补测。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/motor-encoder-joint-p0-execution-r2/core-report/full-report.html#TestCase_267_MJP001>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/motor-encoder-joint-p0-execution-r2/core-report/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/motor-encoder-joint-p0-runtime-actual-independent-r2/actual-r1/qualification.json>)

- **N29**　CPU2_MOTION_PROTECTION。用例 `BOUNDARY_DISTANCE_FINAL_CEILING_OVERFLOW`、`BOUNDARY_DISTANCE_PARTIAL_SUM_OVERFLOW`、`LEG_PROTECTION_OVERFLOW`、`LEG_PROTECTION_DISTANCEFEEDSCLEARANCE`。
  已有子条件为运动保护距离/间隙辅助的溢出拒绝、全宽数值和距离送入间隙计算得到比较。
  适用边界为数值保护距离没有替代位置来源、真实限位、驱动截止和硬件停止距离验证。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch4-20261106/motion/native-validation-r2/full-report.html#TestCase_39_BOUNDARY_DISTANCE_FINAL_CEILING_OVERFLOW>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch4-20261106/motion/native-validation-r2/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N30**　CPU2_INPUT_PROJECTION。用例 `VCASTPROJECTION_SENSORINPUT_TIMEANDAGEGATES`、`VCASTPROJECTION_SENSORINPUT_STATUSANDDIAGNOSTICGATES`、`VCASTPROJECTION_POSITIONINPUT_TIMEGATES`、`VCASTPROJECTION_MOTIONINPUT_DIRECTIONANDSPEEDGATE`。
  已有子条件为输入投影辅助对冻结传感器年龄/状态、位置时刻、运动方向/速度做原值门禁。
  适用边界为部分输入包装是host-only候选。真实端口来源、传感器验收到安全搜索的完整消费与非安全排斥继续核证。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch4-20261106/projection/native-validation/full-report.html#TestCase_33_VCASTPROJECTION_SENSORINPUT_TIMEANDAGEGATES>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch4-20261106/projection/native-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

**剩余条件**　真实安全搜索/跟踪到运动链、驱动故障与通信失败分类、HSI具体SPI截止、旧位置/结果清除及停止确认尚未整体验证。

**下一步所需输入或执行**　冻结HSI超时/限位/失步与停止确认判据，在公开搜索入口注入过期/错会话、SPI失败和驱动状态冲突，核对全部旧数据拒用及停止。

**待办类别**　SOFTWARE_INTEGRATION、HSI_DECISION、TARGET_BOARD、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-023

> CPU2 应原子发布安全结果快照，至少包含界位位置、有效性、稳定性、代际、时间、配置身份、样本序号、状态和首次故障；仅安全核心可写，非安全功能只可读取一致副本。

**适用性候选判断**　CPU2结果发布适用，非安全读取为外部消费

**关联性质**　局部软件子条件关联，适用范围和充分性等待责任人员逐项复核。

- **P5-TRACE-015**　CPU2_SENSORSAFE_MONITOR。用例 `MON_PUBLISH_FIRST`。
  已有子条件为可信输入快照的字段与代次保全。对象为Monitor输入快照，实际原始载荷、时间、样本与配置字段和代次由Native核对，相关值机制可供后续安全结果链使用。
  适用边界为安全结果对象的完整字段、有效性/稳定性/首次故障，原子发布、唯一写权限、真实并发交错及非安全读取一致副本。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/full-report.html#TestCase_216_MON_PUBLISH_FIRST>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **P5-TRACE-016**　CPU2_SENSORSAFE_MONITOR。用例 `MON_READ_SLOT_GENERATION_TORN`。
  已有子条件为可信输入读取的代次不一致拒绝。串行测试夹具显式构造slot与context代次不一致，Read拒绝且清零输出。未模拟真实并发交错或安全结果发布权限。
  适用边界为安全结果对象的完整字段、有效性/稳定性/首次故障，原子发布、唯一写权限、真实并发交错及非安全读取一致副本。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/full-report.html#TestCase_263_MON_READ_SLOT_GENERATION_TORN>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N11**　CPU2_RESULT_CONTENT。用例 `RESULT_LEGACY_IDENTITYFIELDSPRESERVED`、`RESULT_LEGACY_NOSTABILITYCLAIM`、`RESULT_LEGACY_INVALIDSOURCEANDCLEAR`、`RESULT_INSPECT_CRC_PAIR_WRONG`、`RESULT_INSPECT_VALID`。
  已有子条件为结果内容构造保留输入身份字段，源无效时清输出，CRC 配对错误拒绝。NOSTABILITYCLAIM 明确保留其源数据内容层的范围。
  适用边界为内容对象并不独立授予稳定有效结果。唯一写权限、真实并发发布、CPU3 显示和系统首次故障语义继续核证。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/result-content/native-validation/full-report.html#TestCase_33_RESULT_LEGACY_IDENTITYFIELDSPRESERVED>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/result-content/native-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N12**　CPU2_RESULT_PAYLOAD_SEQLOCK。用例 `LEG_PAYLOAD_NORMALANDINPLACE`、`LEG_PAYLOAD_DETERMINISTICINTERLEAVINGS`、`LEG_PAYLOAD_CONTEXTEPOCHANDDEADLINE`、`LEG_PAYLOAD_FAILUREOUTPUTSCLEAR`、`LEG_PAYLOAD_SESSIONCHANGEDOESNOTRESET`。
  已有子条件为主机候选 seqlock 在串行受控交错、上下文代际/期限、读取失败清空和会话变化条件下按预期运行。
  适用边界为被测包含 tests/safety/candidate 实现。它提供候选机制证据，正式发布接入、真实中断交错和生产唯一写者仍需审定。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/payload-coverage-gaps-20261107/native-validation/full-report.html#TestCase_443_LEG_PAYLOAD_NORMALANDINPLACE>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/payload-coverage-gaps-20261107/native-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

**剩余条件**　内容构造和候选seqlock支持局部机制，生产唯一安全写者、原子提交、全部要求字段及真实并发一致副本尚未充分验证。

**下一步所需输入或执行**　提供生产发布对象/写者权限和所有读取入口，逐字段列完整结构与一致性判据，执行真实中断/任务交错、代际与首次故障冲突用例。

**待办类别**　SOFTWARE_INTEGRATION、SOFTWARE_CALLGRAPH、TARGET_BOARD_CONCURRENCY、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-024

> 故障判定后立即撤销结果、锁存首次故障、禁止新运动并请求四路报警；电流开启且软件可控时请求 22.0 mA。随后完成停止、STOP_STREAM、CPU1 静默及输出诊断确认。全程自故障发生起≤2 s，包含检测；不得等待普通刷新或受阻尼、保持旧值、日志拖延。电流关闭仅免除电流动作。

**适用性候选判断**　CPU2故障全程适用

**关联性质**　局部软件子条件关联，适用范围和充分性等待责任人员逐项复核。

- **P5-TRACE-017**　CPU2_SENSORSAFE_MONITOR。用例 `MON_INVALIDATE_FIRST_REASON_PRESERVED`。
  已有子条件为Monitor本地首个失效原因保留。给定既有invalid_reason后再次Invalidate，核对旧原因保持和本次返回值。对象为Monitor状态，系统首次故障锁存待验证。
  适用边界为系统结果撤销、首次故障锁存、禁止新运动、四路报警、条件22mA、停止、STOP_STREAM、CPU1静默、输出确认与从故障发生起的完整2秒预算。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/full-report.html#TestCase_272_MON_INVALIDATE_FIRST_REASON_PRESERVED>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **P5-TRACE-018**　CPU2_SENSORSAFE_MONITOR。用例 `MON_TICK_SNAPSHOT_EXACT`。
  已有子条件为本地可信输入到期撤销。直接调用Tick到达已有快照截止点，核对失效状态。全系统检测、停机、输出和2秒预算待验证。
  适用边界为系统结果撤销、首次故障锁存、禁止新运动、四路报警、条件22mA、停止、STOP_STREAM、CPU1静默、输出确认与从故障发生起的完整2秒预算。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/full-report.html#TestCase_288_MON_TICK_SNAPSHOT_EXACT>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N08**　CPU2_SAFETY_RUNTIME。用例 `LEG_RUNTIME_FAULTREVOKESRESULT`、`LEG_RUNTIME_EXTERNALFAULTANDFROZENCONFIG`、`LEG_RUNTIME_TIMEOUTSTRIP`、`LEG_RUNTIME_ACTIONMISMATCHTRIPS`。
  已有子条件为故障事件、冻结配置异常、超时及动作不匹配触发的结果撤销和故障状态得到比较。
  适用边界为新安全开始的全入口复核、系统首次故障保留、硬件报警/停止与故障发生起 2 s 总预算待补。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/full-report.html#TestCase_249_LEG_RUNTIME_FAULTREVOKESRESULT>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N13**　CPU2_RESULT_GATE_FAULT_CLOSE。用例 `LEG_GATE_INITIALSTATE`、`LEG_GATE_COMPAREANDOPEN`、`LEG_GATE_CLOSEDEPOCHREPLAY`、`LEG_GATE_TRIPANDTERMINAL`、`LEG_FAULT_CLOSE_COMMITBINDING`。
  已有子条件为候选结果门禁的初态、开放条件、已关闭代际重放、终止吸收和故障提交绑定得到比较。
  适用边界为候选故障关闭链尚不构成生产安全出口的完整资格，实际报警/停止及故障恢复全过程仍待接入。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/gate/native-validation/full-report.html#TestCase_21_LEG_GATE_INITIALSTATE>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/gate/native-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N18**　CPU2_OUTPUT_TARGETS。用例 `TGT_A00`、`TGT_A01`、`TGT_S_DISABLED`、`TGT_S_FORCED`、`TGT_S_HISTORY`。
  已有子条件为输出目标生成在冻结输入上验证禁用、强制和初态。TGT_S_HISTORY另将实际前一轮继电器状态回馈后续轮次比较。
  适用边界为每场景具体配置见原TST数值。物理触点、外设通信、HSI消抖/确认时间和全部SIL准入参数仍待目标板与需求审查。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch14-20261107/targets188-canonical-validation/full-report.html#TestCase_297_TGT_A00>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch14-20261107/targets188-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

**剩余条件**　故障发生起检测+结果撤销+锁首错+禁止新运动+四路报警+条件22mA+停止+STOP+静默+输出确认的统一≤2s证据仍缺。

**下一步所需输入或执行**　提供故障起点及FTTI分配，统一抓取故障注入、运动/流停止、四触点和电流波形，加入日志忙/阻尼/保持旧值等并发场景。

**待办类别**　SOFTWARE_INTEGRATION、TARGET_BOARD_TIMING、HSI_DECISION、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-025

> 共用既有输出服务，正常值来自有效稳定的安全结果；4 mA/20 mA 对应本机量程下限/上限，四路按报警组合、阈值和回差动作。电流开启时 SIL 准入要求：来源为“安全界位”、关闭固定电流、退出仿真维护、故障不保持旧值、初始/故障电流均为 22.0 mA、量程有效且与现场一致。修正和阻尼限值待定。不符即拒绝，不改参数。未就绪时四路报警，开启的电流为 22.0 mA，不因此锁存故障。

**适用性候选判断**　CPU2输出算法及SIL准入适用

**关联性质**　局部软件子条件关联，适用范围和充分性等待责任人员逐项复核。

- **N17**　CPU2_OUTPUT_VALUE。用例 `OUT_AO_MODE_1_4000`、`OUT_AO_MODE_1_20000`、`OUT_AO_MODE_1_22000`、`OUT_RELAY_HYST_01`、`OUT_RELAY_HYST_14`、`OUT_RELAY_UNKNOWN_99`。
  已有子条件为电流模式边界与 4/20/22 mA 数值、继电器回差边界和未知模式拒绝得到比较。
  适用边界为这里只证明数值算法。现场量程一致性、完整SIL准入、GPIO电平、触点和电流实物精度仍待核定。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-status5-output181-canonical-validation/full-report.html#TestCase_426_OUT_AO_MODE_1_4000>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-status5-output181-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N18**　CPU2_OUTPUT_TARGETS。用例 `TGT_A00`、`TGT_A01`、`TGT_S_DISABLED`、`TGT_S_FORCED`、`TGT_S_HISTORY`。
  已有子条件为输出目标生成在冻结输入上验证禁用、强制和初态。TGT_S_HISTORY另将实际前一轮继电器状态回馈后续轮次比较。
  适用边界为每场景具体配置见原TST数值。物理触点、外设通信、HSI消抖/确认时间和全部SIL准入参数仍待目标板与需求审查。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch14-20261107/targets188-canonical-validation/full-report.html#TestCase_297_TGT_A00>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch14-20261107/targets188-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

**剩余条件**　正常有效稳定结果到共用输出服务、全部SIL电流参数准入、现场量程、未就绪不锁故障与四路报警的完整链仍缺，修正/阻尼限值尚待定。

**下一步所需输入或执行**　核发修正/阻尼允许值和现场量程，按电流开/关执行来源、固定值、仿真、保持旧值、22mA和量程逐项拒绝及未就绪组合。

**待办类别**　UPSTREAM_DECISION、SOFTWARE_INTEGRATION、TARGET_BOARD、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-030

> 软件应管理空闲、安全进入、界位搜索、持续跟踪、安全退出和安全故障状态，并为每个状态规定允许操作、超时和转换条件。

**适用性候选判断**　CPU2运行状态机适用

**关联性质**　局部软件子条件关联，适用范围和充分性等待责任人员逐项复核。

- **N05**　CPU2_SAFETY_RUNTIME。用例 `LEG_RUNTIME_STATEACTIONMATRIX`、`PUB_RUNTIME_NULL_INIT`、`PUB_RUNTIME_REPEAT_START`、`PUB_RUNTIME_CANCEL_IDLE`。
  已有子条件为真实 safety_runtime 的状态/动作矩阵、初始化异常、重复开始与空闲取消按导出输入和预期执行。
  适用边界为输入事件和动作完成事实由装置提供。实际命令入口、资源获取和 HELLO/START 的集成先后仍需产品调用链证据。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/full-report.html#TestCase_253_LEG_RUNTIME_STATEACTIONMATRIX>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N06**　CPU2_SAFETY_RUNTIME。用例 `LEG_RUNTIME_NORMALSTABLEPUBLISH`、`LEG_RUNTIME_TRACKINGREFRESHPUBLISH`、`LEG_RUNTIME_LEAVINGBANDINVALIDATESFIRST`。
  已有子条件为给定可信输入事件时，搜索/稳定发布/跟踪更新及离开允许带先失效的状态逻辑得到数值比较。
  适用边界为完整独立安全路径与普通路径隔离、实际 1 s 响应、20 mm/s 以上能力、全温量程误差均未由这些主机事件试验证明。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/full-report.html#TestCase_231_LEG_RUNTIME_NORMALSTABLEPUBLISH>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

**剩余条件**　数值状态动作矩阵仍须连接实际命令、资源、通信、运动和输出，每状态全部允许操作、超时及转换条件需与设计逐项核对。

**下一步所需输入或执行**　提供批准状态迁移表与公开事件入口，逐边补实际回执/拒绝/超时并保留全链事件记录。

**待办类别**　SOFTWARE_INTEGRATION、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-031

> 上电、复位或普通运行期间，安全结果应无效且不得自动建立传感器安全通信协议会话；只有收到合法界位安全命令并通过入口检查后，方可执行 HELLO 和 START_STREAM。

**适用性候选判断**　CPU2命令准入适用

**关联性质**　局部软件子条件关联，适用范围和充分性等待责任人员逐项复核。

- **N05**　CPU2_SAFETY_RUNTIME。用例 `LEG_RUNTIME_STATEACTIONMATRIX`、`PUB_RUNTIME_NULL_INIT`、`PUB_RUNTIME_REPEAT_START`、`PUB_RUNTIME_CANCEL_IDLE`。
  已有子条件为真实 safety_runtime 的状态/动作矩阵、初始化异常、重复开始与空闲取消按导出输入和预期执行。
  适用边界为输入事件和动作完成事实由装置提供。实际命令入口、资源获取和 HELLO/START 的集成先后仍需产品调用链证据。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/full-report.html#TestCase_253_LEG_RUNTIME_STATEACTIONMATRIX>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

**剩余条件**　初始化/普通状态逻辑尚需证明真实上电、复位和普通运行未自动HELLO/START，且仅合法安全命令通过全检查才发送。

**下一步所需输入或执行**　从复位启动和普通模式采集真实发送计数/字节，加入非法/合法安全开始和每项准入失败并核对无提前会话。

**待办类别**　SOFTWARE_INTEGRATION、TARGET_BOARD、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-032

> 持续跟踪应保持运行，直至收到取消、普通命令切换请求或检测到故障。取消和正常切换应进入安全退出，不得被记录为安全故障；退出完成前不得启动普通测量。

**适用性候选判断**　CPU2安全退出适用

**关联性质**　局部软件子条件关联，适用范围和充分性等待责任人员逐项复核。

- **N03**　CPU2_SENSOR_SAFE_B01_FOUNDATION。用例 `CHAIN_HELLO_START_EXIT_SILENCE`、`CHAIN_TIMEOUT_THEN_NEW_SEQUENCE`、`CHAIN_WRONG_SOURCE_REQUIRES_ALL_SILENT_AGAIN`、`BUS_TICK_SILENCE_AT`、`BUS_TICK_SILENCE_BEFORE`。
  已有子条件为同一配置的真实 Endpoint/Bus/Transport 软件链验证会话进入/退出、错源后重新静默、到期边界及重新使用新事务序号。
  适用边界为平台传输与本地测试合同是受控边界。合法生产 Profile 准入、真实 CPU1 上报终止及板级时间仍待联测。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-b01246-canonical-validation/full-report.html#TestCase_1608_CHAIN_HELLO_START_EXIT_SILENCE>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-b01246-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N04**　CPU2_SENSOR_SAFE_B02_SERVICE。用例 `B02_GAP_REAL_PRIVATE_START_SERVICE_STOP_SILENCE_CHAIN`、`B02_GAP_STOP_EXACT_IDLE`、`B02_GAP_STOP_IDLE_TOO_EARLY`、`B02_GAP_STOP_WINDOW_EXCEEDED`、`B02_GAP_STOP_RESPONSE_CRC`。
  已有子条件为服务停止/静默数值窗口、过早结束、窗口超限及停止响应 CRC 错误已有具体用例。
  适用边界为带 PRIVATE 的入口采用假设绑定建立活动态，其链资格局限于该装置。成功公开生产 START、真实端点静默和实际 FTTI 仍缺。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/b02-204-approved-canonical-validation/full-report.html#TestCase_502_B02_GAP_REAL_PRIVATE_START_SERVICE_STOP_SILENCE_CHAIN>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/b02-204-approved-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N07**　CPU2_SAFETY_RUNTIME。用例 `LEG_RUNTIME_CANCELMOVINGSEQUENCE`、`LEG_RUNTIME_CANCELPUBLISHEDSEQUENCE`、`LEG_RUNTIME_CANCELPENDINGPUBLISH`、`LEG_RUNTIME_CANCELDURINGCONTROLSTOP`、`PUB_RUNTIME_EXIT_PENDING_SAMPLE`。
  已有子条件为不同运动/发布/控制停止状态下取消的状态动作序列和未完成发布处理得到比较。
  适用边界为普通命令真实转接、物理停机、真实 STOP/静默及退出完成前禁止普通测量仍需联合路径。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/full-report.html#TestCase_234_LEG_RUNTIME_CANCELMOVINGSEQUENCE>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

**剩余条件**　已测取消状态与停止窗口仍需公开普通切换请求、完整真实STOP/静默/资源释放，确认正常退出不记安全故障且退出前不启动普通测量。

**下一步所需输入或执行**　连接真实命令邮箱、运行核、客户端与运动/普通测量入口，覆盖跟踪中取消、普通命令抢占及停止/静默迟到。

**待办类别**　SOFTWARE_INTEGRATION、TARGET_BOARD、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-033

> 故障后保持锁存、报警和结果无效。新的安全开始命令同时请求复位和测量；先检查故障消除、诊断、SIL 参数及所需输出，失败继续报警且不运动，通过后复位并建立新会话、取新样本和搜索，稳定后恢复正常输出。无关命令、普通命令和自动重试不得复位；保留故障记录，不设单独复位或人工复验。普通模式保留原受限自动恢复。

**适用性候选判断**　CPU2故障恢复适用

**关联性质**　局部软件子条件关联，适用范围和充分性等待责任人员逐项复核。

- **N08**　CPU2_SAFETY_RUNTIME。用例 `LEG_RUNTIME_FAULTREVOKESRESULT`、`LEG_RUNTIME_EXTERNALFAULTANDFROZENCONFIG`、`LEG_RUNTIME_TIMEOUTSTRIP`、`LEG_RUNTIME_ACTIONMISMATCHTRIPS`。
  已有子条件为故障事件、冻结配置异常、超时及动作不匹配触发的结果撤销和故障状态得到比较。
  适用边界为新安全开始的全入口复核、系统首次故障保留、硬件报警/停止与故障发生起 2 s 总预算待补。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/full-report.html#TestCase_249_LEG_RUNTIME_FAULTREVOKESRESULT>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N13**　CPU2_RESULT_GATE_FAULT_CLOSE。用例 `LEG_GATE_INITIALSTATE`、`LEG_GATE_COMPAREANDOPEN`、`LEG_GATE_CLOSEDEPOCHREPLAY`、`LEG_GATE_TRIPANDTERMINAL`、`LEG_FAULT_CLOSE_COMMITBINDING`。
  已有子条件为候选结果门禁的初态、开放条件、已关闭代际重放、终止吸收和故障提交绑定得到比较。
  适用边界为候选故障关闭链尚不构成生产安全出口的完整资格，实际报警/停止及故障恢复全过程仍待接入。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/gate/native-validation/full-report.html#TestCase_21_LEG_GATE_INITIALSTATE>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/gate/native-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

**剩余条件**　全新安全开始复位+测量的组合、故障未消除保持报警/不动、取新会话样本后稳定输出、禁止无关命令/自动复位及保留历史尚待全链验证。

**下一步所需输入或执行**　提供故障消除/诊断/SIL参数全入口条件与普通受限恢复设计，逐条件失败后新开始，并记录新身份/新样本和历史保留。

**待办类别**　SOFTWARE_INTEGRATION、TARGET_BOARD、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-040

> 诊断控制事务、唯一活动端点、运行帧完整性、会话、序号、重放和独立超时；失败时拒绝整帧并撤销可信快照。

**适用性候选判断**　CPU2安全通信诊断适用

**关联性质**　局部软件子条件关联，适用范围和充分性等待责任人员逐项复核。

- **P5-TRACE-019**　CPU2_FRAME。用例 `GOLDEN_INVALID_CONTROL_CRC`。
  已有子条件为控制帧CRC错误拒绝。固定控制报文CRC损坏使真实Frame解码返回BAD_CRC。事务状态机、活动端点和退出动作仍需组合证据。
  适用边界为控制事务状态机、唯一活动端点、真实接收/超时调度与撤销传播。Monitor用例输入已解码且profile_result由夹具提供。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/frame-validation-r2/full-report.html#TestCase_238_GOLDEN_INVALID_CONTROL_CRC>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/frame-validation-r2/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **P5-TRACE-020**　CPU2_SENSORSAFE_MONITOR。用例 `MON_PUBLISH_SEQ_SKIP`。
  已有子条件为运行流序号跳跃拒绝。已解码frame与已武装context，序号跳跃返回BAD_SEQUENCE并撤销本地可信标志。
  适用边界为控制事务状态机、唯一活动端点、真实接收/超时调度与撤销传播。Monitor用例输入已解码且profile_result由夹具提供。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/full-report.html#TestCase_253_MON_PUBLISH_SEQ_SKIP>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **P5-TRACE-021**　CPU2_SENSORSAFE_MONITOR。用例 `MON_PUBLISH_SAMPLE_REPEAT`。
  已有子条件为重复样本拒绝。上一次样本计数和本次重复计数作为冻结输入，核对BAD_SEQUENCE与失效状态。
  适用边界为控制事务状态机、唯一活动端点、真实接收/超时调度与撤销传播。Monitor用例输入已解码且profile_result由夹具提供。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/full-report.html#TestCase_254_MON_PUBLISH_SAMPLE_REPEAT>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **P5-TRACE-022**　CPU2_SENSORSAFE_MONITOR。用例 `MON_TICK_FIRST_EXACT`。
  已有子条件为无新帧时首帧截止点检查。直接调用Tick且now等于首帧截止点，核对DEADLINE_EXPIRED和撤销状态；调度周期及真实时间预算待验证。
  适用边界为控制事务状态机、唯一活动端点、真实接收/超时调度与撤销传播。Monitor用例输入已解码且profile_result由夹具提供。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/full-report.html#TestCase_286_MON_TICK_FIRST_EXACT>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N03**　CPU2_SENSOR_SAFE_B01_FOUNDATION。用例 `CHAIN_HELLO_START_EXIT_SILENCE`、`CHAIN_TIMEOUT_THEN_NEW_SEQUENCE`、`CHAIN_WRONG_SOURCE_REQUIRES_ALL_SILENT_AGAIN`、`BUS_TICK_SILENCE_AT`、`BUS_TICK_SILENCE_BEFORE`。
  已有子条件为同一配置的真实 Endpoint/Bus/Transport 软件链验证会话进入/退出、错源后重新静默、到期边界及重新使用新事务序号。
  适用边界为平台传输与本地测试合同是受控边界。合法生产 Profile 准入、真实 CPU1 上报终止及板级时间仍待联测。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-b01246-canonical-validation/full-report.html#TestCase_1608_CHAIN_HELLO_START_EXIT_SILENCE>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-b01246-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N04**　CPU2_SENSOR_SAFE_B02_SERVICE。用例 `B02_GAP_REAL_PRIVATE_START_SERVICE_STOP_SILENCE_CHAIN`、`B02_GAP_STOP_EXACT_IDLE`、`B02_GAP_STOP_IDLE_TOO_EARLY`、`B02_GAP_STOP_WINDOW_EXCEEDED`、`B02_GAP_STOP_RESPONSE_CRC`。
  已有子条件为服务停止/静默数值窗口、过早结束、窗口超限及停止响应 CRC 错误已有具体用例。
  适用边界为带 PRIVATE 的入口采用假设绑定建立活动态，其链资格局限于该装置。成功公开生产 START、真实端点静默和实际 FTTI 仍缺。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/b02-204-approved-canonical-validation/full-report.html#TestCase_502_B02_GAP_REAL_PRIVATE_START_SERVICE_STOP_SILENCE_CHAIN>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/b02-204-approved-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

**剩余条件**　控制事务、唯一活动端点、运行完整性/重放/独立超时已有局部和假设链证据，实际接收调度及生产撤销传播仍缺。

**下一步所需输入或执行**　用批准端点配置连接真实传输与公开服务，逐帧错源/会话/序号/重放/超时注入，核对整帧拒绝和快照撤销。

**待办类别**　SOFTWARE_INTEGRATION、UPSTREAM_DECISION、TARGET_BOARD、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-041

> 诊断 DM4 运行数据 Profile、safety_function_id、必需字段、有效位、状态、范围、质量、样本计数和数据年龄。

**适用性候选判断**　CPU2 Profile与数据验收适用

**关联性质**　局部软件子条件关联，适用范围和充分性等待责任人员逐项复核。

- **P5-TRACE-023**　CPU2_SENSORSAFE_PROFILE。用例 `REQUIRED_WRONG_KEY_SAFETY_FUNCTION_ID`。
  已有子条件为Profile功能键不匹配拒绝。真实CheckRequiredFields消费功能键不一致的固定合同与payload，核对原生拒绝结果。
  适用边界为批准的Profile/功能及质量阈值与范围来源，实时CPU1采集、Frame及Profile解析到后续使用的完整链。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/profile-validation-r2/full-report.html#TestCase_371_REQUIRED_WRONG_KEY_SAFETY_FUNCTION_ID>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/profile-validation-r2/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **P5-TRACE-024**　CPU2_SENSORSAFE_PROFILE。用例 `LEG_MISSING_REQUIRED_FIELDS`。
  已有子条件为必需字段有效位检查。真实DM4字段门禁对固定缺失有效位输入返回DATA_INVALID。
  适用边界为批准的Profile/功能及质量阈值与范围来源，实时CPU1采集、Frame及Profile解析到后续使用的完整链。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/profile-validation-r2/full-report.html#TestCase_258_LEG_MISSING_REQUIRED_FIELDS>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/profile-validation-r2/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **P5-TRACE-025**　CPU2_SENSORSAFE_PROFILE。用例 `LEG_PAYLOAD_QUALITY_101`。
  已有子条件为质量编码范围检查。真实payload解码对signal_quality=101返回DATA_INVALID，工程质量阈值与其批准仍需单独确认。
  适用边界为批准的Profile/功能及质量阈值与范围来源，实时CPU1采集、Frame及Profile解析到后续使用的完整链。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/profile-validation-r2/full-report.html#TestCase_255_LEG_PAYLOAD_QUALITY_101>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/profile-validation-r2/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **P5-TRACE-026**　CPU2_SENSORSAFE_PROFILE。用例 `CHECK_STATUS_BAD_MODE`。
  已有子条件为DM4模式状态诊断。真实CheckStatus对固定不匹配模式状态返回既有拒绝值。
  适用边界为批准的Profile/功能及质量阈值与范围来源，实时CPU1采集、Frame及Profile解析到后续使用的完整链。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/profile-validation-r2/full-report.html#TestCase_360_CHECK_STATUS_BAD_MODE>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/profile-validation-r2/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **P5-TRACE-027**　CPU2_SENSORSAFE_MONITOR。用例 `MON_PUBLISH_REMOTE_AGE_LIMIT`。
  已有子条件为报告数据年龄达到上限拒绝。已解码frame的数据年龄与本地测试合同上限比较，核对DATA_STALE和本地失效。
  适用边界为批准的Profile/功能及质量阈值与范围来源，实时CPU1采集、Frame及Profile解析到后续使用的完整链。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/full-report.html#TestCase_244_MON_PUBLISH_REMOTE_AGE_LIMIT>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **P5-TRACE-028**　CPU2_SENSORSAFE_MONITOR。用例 `MON_PUBLISH_SAMPLE_REPEAT`。
  已有子条件为样本计数更新检查。已解码重复样本与上一计数相等时拒绝，完整采集到消费路径待集成。
  适用边界为批准的Profile/功能及质量阈值与范围来源，实时CPU1采集、Frame及Profile解析到后续使用的完整链。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/full-report.html#TestCase_254_MON_PUBLISH_SAMPLE_REPEAT>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N30**　CPU2_INPUT_PROJECTION。用例 `VCASTPROJECTION_SENSORINPUT_TIMEANDAGEGATES`、`VCASTPROJECTION_SENSORINPUT_STATUSANDDIAGNOSTICGATES`、`VCASTPROJECTION_POSITIONINPUT_TIMEGATES`、`VCASTPROJECTION_MOTIONINPUT_DIRECTIONANDSPEEDGATE`。
  已有子条件为输入投影辅助对冻结传感器年龄/状态、位置时刻、运动方向/速度做原值门禁。
  适用边界为部分输入包装是host-only候选。真实端口来源、传感器验收到安全搜索的完整消费与非安全排斥继续核证。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch4-20261106/projection/native-validation/full-report.html#TestCase_33_VCASTPROJECTION_SENSORINPUT_TIMEANDAGEGATES>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch4-20261106/projection/native-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

**剩余条件**　真实CPU1数据到Frame/Profile/Monitor再到消费的链、工程质量阈值/范围来源与全部必需字段批准仍需核定。

**下一步所需输入或执行**　提供批准Profile字段/有效位/状态/范围/质量与年龄规则，逐项注入非法值并跟踪到后续禁止使用。

**待办类别**　UPSTREAM_DECISION、SOFTWARE_INTEGRATION、CPU1_EXTERNAL_EVIDENCE、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-042

> 诊断运动、位置、限位、更新停滞和停止确认；异常时执行 SWSR-DSM-022 至 024。

**适用性候选判断**　CPU2运动与位置诊断适用

**关联性质**　局部软件子条件关联，适用范围和充分性等待责任人员逐项复核。

- **N26**　CPU2_TMC5130_DEFAULT_R1。用例 `TMC140`、`TMC143`、`TMC156`、`TMC186`、`TMC193`、`TMC196`、`TMC240`。
  已有子条件为驱动无效长度、失败后成功、两阶段寄存器读取、稳定采样和有限重试初始化的完整SPI事务/返回/诊断得到比较。
  适用边界为SPI、CPU、SysTick和GPIO为明确装置。真实HSI截止、驱动硬件故障分类和从安全搜索入口的旧结果撤销仍待验证。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/tmc5130-289-execution-r1/core-report/full-report.html#TestCase_429_TMC140>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/tmc5130-289-execution-r1/core-report/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/tmc5130-289-runtime-actual-independent-r1/actual-r1/qualification.json>)

- **N27**　CPU2_TMC5130_DEFAULT_R1。用例 `TMC044`、`TMC045`、`TMC056`。
  已有子条件为实际驱动状态解码辅助在这些冻结寄存器输入上产生其原始字段/错误分类。
  适用边界为实际寄存器来源、限位与运动命令联合一致性、停止确认仍需完整产品调用路径。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/tmc5130-289-execution-r1/core-report/full-report.html#TestCase_333_TMC044>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/tmc5130-289-execution-r1/core-report/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/tmc5130-289-runtime-actual-independent-r1/actual-r1/qualification.json>)

- **N28**　CPU2_MOTOR_ENCODER_DEFAULT_R2。用例 `MJP001`、`MJP026`、`MJP051`、`MJP111`、`MJP128`、`MJP133`。
  已有子条件为真实运动入口的ISR拒绝、24bit速度拒绝、不发布部分运动观察、首错返回以及停止第3/第8个真实TMC SPI事务失败得到比较。
  适用边界为所列停止/观察用例的MotionAPI→TMC调用按联合环境执行。完整嵌套入口顺序未获Native逐入口资格，编码器/AS全链、实际硬件和SIL入口授权继续补测。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/motor-encoder-joint-p0-execution-r2/core-report/full-report.html#TestCase_267_MJP001>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/motor-encoder-joint-p0-execution-r2/core-report/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/motor-encoder-joint-p0-runtime-actual-independent-r2/actual-r1/qualification.json>)

- **N29**　CPU2_MOTION_PROTECTION。用例 `BOUNDARY_DISTANCE_FINAL_CEILING_OVERFLOW`、`BOUNDARY_DISTANCE_PARTIAL_SUM_OVERFLOW`、`LEG_PROTECTION_OVERFLOW`、`LEG_PROTECTION_DISTANCEFEEDSCLEARANCE`。
  已有子条件为运动保护距离/间隙辅助的溢出拒绝、全宽数值和距离送入间隙计算得到比较。
  适用边界为数值保护距离没有替代位置来源、真实限位、驱动截止和硬件停止距离验证。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch4-20261106/motion/native-validation-r2/full-report.html#TestCase_39_BOUNDARY_DISTANCE_FINAL_CEILING_OVERFLOW>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch4-20261106/motion/native-validation-r2/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N30**　CPU2_INPUT_PROJECTION。用例 `VCASTPROJECTION_SENSORINPUT_TIMEANDAGEGATES`、`VCASTPROJECTION_SENSORINPUT_STATUSANDDIAGNOSTICGATES`、`VCASTPROJECTION_POSITIONINPUT_TIMEGATES`、`VCASTPROJECTION_MOTIONINPUT_DIRECTIONANDSPEEDGATE`。
  已有子条件为输入投影辅助对冻结传感器年龄/状态、位置时刻、运动方向/速度做原值门禁。
  适用边界为部分输入包装是host-only候选。真实端口来源、传感器验收到安全搜索的完整消费与非安全排斥继续核证。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch4-20261106/projection/native-validation/full-report.html#TestCase_33_VCASTPROJECTION_SENSORINPUT_TIMEANDAGEGATES>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch4-20261106/projection/native-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

**剩余条件**　运动、位置、限位、更新停滞和停止确认的实际联合监督及异常到022～024全程仍缺。

**下一步所需输入或执行**　核发限位/失步/更新停滞/停止确认阈值，结合真实Encoder/AS/TMC与安全搜索运行时注入不一致和迟到。

**待办类别**　SOFTWARE_INTEGRATION、HSI_DECISION、TARGET_BOARD、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-043

> 监督 CPU2 本地电源及 CPU1 传感器侧供电诊断；异常时禁止运动并执行安全故障响应。

**适用性候选判断**　CPU2本地电源及CPU1供电诊断消费适用

**关联性质**　局部软件子条件关联，适用范围和充分性等待责任人员逐项复核。

- **N22**　CPU2_POWER_MONITOR_STACK8M_R2。用例 `POWER_063`、`POWER_088`、`POWER_089`、`POWER_144`。
  已有子条件为本地24 V监视实现的强制安全态、ADC阈值2255/2256两侧及调试快照按原Source规则比较。低压用例比较锁存码、次数与禁止态。
  适用边界为电压换算/阈值为当前实现刻画，正式阈值/HSI待审。CPU1供电诊断、真实掉电和完整安全出口仍缺。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/power-monitor-stack8m-execution-r2/core-report/full-report.html#TestCase_215_POWER_063>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/power-monitor-stack8m-execution-r2/core-report/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/power-monitor-stack8m-actual-independent-review-r1/attempt-20261112T061633549687Z/review.json>)

**剩余条件**　当前实现阈值刻画不替代正式供电阈值批准；CPU1供电诊断到CPU2、真实掉电以及禁止运动/完整安全响应仍缺。

**下一步所需输入或执行**　提供批准电源窗口/采样规则和CPU1供电诊断映射，校准供电扫压与瞬降并采集运动禁止、结果和输出波形。

**待办类别**　HSI_DECISION、CPU1_EXTERNAL_EVIDENCE、TARGET_BOARD、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-044

> 校验配置版本、长度、完整性、测量、量程、继电器及电流参数。FRAM 使用 A/B 副本和 CRC32，写后完整读回；无有效副本或 SIL 参数不符合时拒绝进入。SIL 运行中拒绝相关参数写入，停止后保存校验并在下次开始时重新检查。

**适用性候选判断**　CPU2配置、参数和持久化适用

**关联性质**　局部软件子条件关联，适用范围和充分性等待责任人员逐项复核。

- **P5-TRACE-029**　CPU2_SAFETY_SNAPSHOTS。用例 `CONFIG_SNAPSHOT_RESEALED_INVALID_00`。
  已有子条件为配置快照版本拒绝。schema_version改为2且以独立算法重新封印，IsValid仍返回false，避免CRC先失败遮蔽版本判据。
  适用边界为FRAM A/B物理副本、CRC32持久化与完整写后读回，无有效副本拒绝进入，SIL运行期参数写排斥及停止保存/下次开始复验。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/snapshots/native-validation/full-report.html#TestCase_312_CONFIG_SNAPSHOT_RESEALED_INVALID_00>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/snapshots/native-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **P5-TRACE-030**　CPU2_SAFETY_SNAPSHOTS。用例 `CONFIG_SNAPSHOT_RESEALED_INVALID_01`。
  已有子条件为配置快照长度拒绝。struct_size改为59且独立重新封印，IsValid返回false。
  适用边界为FRAM A/B物理副本、CRC32持久化与完整写后读回，无有效副本拒绝进入，SIL运行期参数写排斥及停止保存/下次开始复验。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/snapshots/native-validation/full-report.html#TestCase_313_CONFIG_SNAPSHOT_RESEALED_INVALID_01>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/snapshots/native-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **P5-TRACE-031**　CPU2_SAFETY_SNAPSHOTS。用例 `LEG_VCASTCONFIG_RANGEGATE`。
  已有子条件为测量与量程数值范围检查。真实Build消费冻结配置字段，分别核对既有有效范围边界与非法范围拒绝。
  适用边界为FRAM A/B物理副本、CRC32持久化与完整写后读回，无有效副本拒绝进入，SIL运行期参数写排斥及停止保存/下次开始复验。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/snapshots/native-validation/full-report.html#TestCase_212_LEG_VCASTCONFIG_RANGEGATE>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/snapshots/native-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **P5-TRACE-032**　CPU2_SAFETY_SNAPSHOTS。用例 `LEG_VCASTCONFIG_COMPLETEOUTPUTINTEGRITY`。
  已有子条件为四路继电器与电流配置字段的封印完整性。保留独立CRC固定向量及65个输出配置字段单变异循环，真实源/快照校验核对损坏拒绝。
  适用边界为FRAM A/B物理副本、CRC32持久化与完整写后读回，无有效副本拒绝进入，SIL运行期参数写排斥及停止保存/下次开始复验。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/snapshots/native-validation/full-report.html#TestCase_216_LEG_VCASTCONFIG_COMPLETEOUTPUTINTEGRITY>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/snapshots/native-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **P5-TRACE-033**　CPU2_SAFETY_SNAPSHOTS。用例 `LEG_VCASTCONFIG_COMMITHEALTHGATE`。
  已有子条件为传入持久化健康与完成身份的值级门禁。提交标记、代次及redundancy_ok为测试提供的冻结值，真实Build核对其条件拒绝。硬件FRAM状态真实性待外部证据。
  适用边界为FRAM A/B物理副本、CRC32持久化与完整写后读回，无有效副本拒绝进入，SIL运行期参数写排斥及停止保存/下次开始复验。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/snapshots/native-validation/full-report.html#TestCase_211_LEG_VCASTCONFIG_COMMITHEALTHGATE>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/snapshots/native-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N24**　CPU2_SYSTEM_PARAMETER_DEFAULT_R1。用例 `SP001`、`SP012`、`SP124`、`SP125`、`SP131`、`SP132`、`SP137`、`SP195`、`SP196`、`SP197`、`SP198`、`SP199`、`SP200`、`SP201`、`SP202`、`SP203`、`SP204`、`SP211`、`SP212`。
  已有子条件为双槽写序、旧有效槽保护、读取busy/io、写失败、读回CRC损坏和完整保存分支按全部对象/外部事件比较。
  适用边界为FRAM与CRC为受控回调。真实FRAM/CRC跨模块链接、物理读回、掉电窗口和SIL实际写入口拒绝仍待联测。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/system-parameter212-execution-r1/core-report/full-report.html#TestCase_213_SP001>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/system-parameter212-execution-r1/core-report/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/system-parameter212-runtime-actual-independent-r1/actual-r1/qualification.json>)

- **N25**　CPU2_SYSTEM_PARAMETER_DEFAULT_R1。用例 `SP074`、`SP081`、`SP082`、`SP099`、`SP117`、`SP122`、`SP180`、`SP185`、`SP186`、`SP190`。
  已有子条件为保存请求/完成身份、重载候选提交、命令排队和参数“仍未改变才清理”的纯软件状态得到比较。
  适用边界为这组不宣称CPU3页面已测，也不宣称运行期SIL参数写入口已完整接通，需具体公开调用链及CPU3外部接口证据。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/system-parameter212-execution-r1/core-report/full-report.html#TestCase_286_SP074>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/system-parameter212-execution-r1/core-report/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/system-parameter212-runtime-actual-independent-r1/actual-r1/qualification.json>)

**剩余条件**　内存配置和回调FRAM保存已有用例，真实A/B存储/CRC32/完整读回与掉电、无有效副本禁止进入、SIL运行期真实写入口拒绝及下次开始复验仍缺。

**下一步所需输入或执行**　连接真实CRC与FRAM实现、全部公开写入口和安全进入，按A/B损坏/写后读回不一致/掉电窗口/运行中修改逐案执行。

**待办类别**　SOFTWARE_INTEGRATION、TARGET_BOARD_POWERFAIL、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-045

> 完整程序存储器、RAM 和栈自检由后续芯片自检库实现，预留启动、周期调用及故障处理接口；库、项目和周期按 HSR、FMEDA 确定。MPU 配置保留后续评估，现有参数和安全数据完整性检查继续保留。

**适用性候选判断**　CPU2自检接口与现有数据完整性适用

**关联性质**　局部软件子条件关联，适用范围和充分性等待责任人员逐项复核。

- **N11**　CPU2_RESULT_CONTENT。用例 `RESULT_LEGACY_IDENTITYFIELDSPRESERVED`、`RESULT_LEGACY_NOSTABILITYCLAIM`、`RESULT_LEGACY_INVALIDSOURCEANDCLEAR`、`RESULT_INSPECT_CRC_PAIR_WRONG`、`RESULT_INSPECT_VALID`。
  已有子条件为结果内容构造保留输入身份字段，源无效时清输出，CRC 配对错误拒绝。NOSTABILITYCLAIM 明确保留其源数据内容层的范围。
  适用边界为内容对象并不独立授予稳定有效结果。唯一写权限、真实并发发布、CPU3 显示和系统首次故障语义继续核证。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/result-content/native-validation/full-report.html#TestCase_33_RESULT_LEGACY_IDENTITYFIELDSPRESERVED>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/result-content/native-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N31**　CPU2_SAFETY_SNAPSHOTS。用例 `LEG_VCASTCONFIG_COMPLETEOUTPUTINTEGRITY`、`CONFIG_SNAPSHOT_RESEALED_INVALID_00`。
  已有子条件为现有参数完整性检查对输出字段损坏和重新封印后的错误schema仍进行拒绝。
  适用边界为只支持需求中“现有检查继续保留”的子句。完整程序/RAM/栈自检库、MPU和周期决定仍待HSR/FMEDA输入。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/snapshots/native-validation/full-report.html#TestCase_216_LEG_VCASTCONFIG_COMPLETEOUTPUTINTEGRITY>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/snapshots/native-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

**剩余条件**　完整程序/RAM/栈自检库、项目与周期及MPU评估尚无正式输入，当前参数/数据CRC用例仅支持继续保留现有检查的子句。

**下一步所需输入或执行**　核发自检库型号/版本、故障覆盖项目、启动/周期预算、故障接口和MPU评估结论，再对真实库执行故障注入。

**待办类别**　HSR_FMEDA_DECISION、SELFTEST_LIBRARY、TARGET_BOARD、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-046

> 监督通信、测量、诊断、运动、结果和所需输出的实际进展；停滞时执行安全故障处理。CPU2 看门狗刷新策略本阶段保留接口，后续单独评估。

**适用性候选判断**　CPU2实际进展监督适用

**关联性质**　局部软件子条件关联，适用范围和充分性等待责任人员逐项复核。

- **N08**　CPU2_SAFETY_RUNTIME。用例 `LEG_RUNTIME_FAULTREVOKESRESULT`、`LEG_RUNTIME_EXTERNALFAULTANDFROZENCONFIG`、`LEG_RUNTIME_TIMEOUTSTRIP`、`LEG_RUNTIME_ACTIONMISMATCHTRIPS`。
  已有子条件为故障事件、冻结配置异常、超时及动作不匹配触发的结果撤销和故障状态得到比较。
  适用边界为新安全开始的全入口复核、系统首次故障保留、硬件报警/停止与故障发生起 2 s 总预算待补。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/full-report.html#TestCase_249_LEG_RUNTIME_FAULTREVOKESRESULT>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N09**　CPU2_SAFETY_RUNTIME。用例 `LEG_RUNTIME_DUPLICATESAMPLEWATCHDOG`、`LEG_RUNTIME_TIMEANDSAMPLEINTEGRITY`、`LEG_RUNTIME_ACTIONTIMEBARRIER`、`PUB_RUNTIME_SAMPLE_AGE_EQUALS_DEADLINE`。
  已有子条件为重复样本、时间/样本完整性、动作时间屏障和年龄等于期限的数值判断得到比较。
  适用边界为这些 WATCHDOG 名称指样本进展监督。片内/外硬件看门狗刷新、真实任务调度及全部进展源仍待单独验证。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/full-report.html#TestCase_237_LEG_RUNTIME_DUPLICATESAMPLEWATCHDOG>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

**剩余条件**　样本和动作数值监督不足以覆盖通信/测量/诊断/运动/结果/输出全部真实进展；硬件看门狗策略仍待独立评估。

**下一步所需输入或执行**　列出每个真实进展标记、负责调用点和期限，逐源冻结/延迟并证明故障处理及不会被无效活动喂进展。

**待办类别**　SOFTWARE_INTEGRATION、WATCHDOG_DECISION、TARGET_BOARD、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-047

> 诊断安全结果的代际、时标、有效性、稳定性、配置身份和首次故障一致性；失败时使结果无效。

**适用性候选判断**　CPU2安全结果诊断适用

**关联性质**　局部软件子条件关联，适用范围和充分性等待责任人员逐项复核。

- **N11**　CPU2_RESULT_CONTENT。用例 `RESULT_LEGACY_IDENTITYFIELDSPRESERVED`、`RESULT_LEGACY_NOSTABILITYCLAIM`、`RESULT_LEGACY_INVALIDSOURCEANDCLEAR`、`RESULT_INSPECT_CRC_PAIR_WRONG`、`RESULT_INSPECT_VALID`。
  已有子条件为结果内容构造保留输入身份字段，源无效时清输出，CRC 配对错误拒绝。NOSTABILITYCLAIM 明确保留其源数据内容层的范围。
  适用边界为内容对象并不独立授予稳定有效结果。唯一写权限、真实并发发布、CPU3 显示和系统首次故障语义继续核证。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/result-content/native-validation/full-report.html#TestCase_33_RESULT_LEGACY_IDENTITYFIELDSPRESERVED>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/result-content/native-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N12**　CPU2_RESULT_PAYLOAD_SEQLOCK。用例 `LEG_PAYLOAD_NORMALANDINPLACE`、`LEG_PAYLOAD_DETERMINISTICINTERLEAVINGS`、`LEG_PAYLOAD_CONTEXTEPOCHANDDEADLINE`、`LEG_PAYLOAD_FAILUREOUTPUTSCLEAR`、`LEG_PAYLOAD_SESSIONCHANGEDOESNOTRESET`。
  已有子条件为主机候选 seqlock 在串行受控交错、上下文代际/期限、读取失败清空和会话变化条件下按预期运行。
  适用边界为被测包含 tests/safety/candidate 实现。它提供候选机制证据，正式发布接入、真实中断交错和生产唯一写者仍需审定。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/payload-coverage-gaps-20261107/native-validation/full-report.html#TestCase_443_LEG_PAYLOAD_NORMALANDINPLACE>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/payload-coverage-gaps-20261107/native-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N13**　CPU2_RESULT_GATE_FAULT_CLOSE。用例 `LEG_GATE_INITIALSTATE`、`LEG_GATE_COMPAREANDOPEN`、`LEG_GATE_CLOSEDEPOCHREPLAY`、`LEG_GATE_TRIPANDTERMINAL`、`LEG_FAULT_CLOSE_COMMITBINDING`。
  已有子条件为候选结果门禁的初态、开放条件、已关闭代际重放、终止吸收和故障提交绑定得到比较。
  适用边界为候选故障关闭链尚不构成生产安全出口的完整资格，实际报警/停止及故障恢复全过程仍待接入。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/gate/native-validation/full-report.html#TestCase_21_LEG_GATE_INITIALSTATE>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/gate/native-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N32**　CPU2_SENSORSAFE_MONITOR。用例 `MON_PUBLISH_FIRST`、`MON_READ_SLOT_GENERATION_TORN`、`MON_INVALIDATE_FIRST_REASON_PRESERVED`、`MON_READ_EXACT_EXPIRY`。
  已有子条件为监视器输入快照包含配置/样本/时刻/代际，读代际不一致或到期拒绝，首失效原因按原规则保留。
  适用边界为对象为可信输入监视器。系统安全结果、正式只读诊断出口和物理FTTI的全部观测仍待联通。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/full-report.html#TestCase_216_MON_PUBLISH_FIRST>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

**剩余条件**　生产结果代际/时刻/有效/稳定/配置/首次故障全字段一致性及失败撤销需超出输入Monitor和候选seqlock的范围继续验证。

**下一步所需输入或执行**　冻结实际结果结构与发布所有者，逐字段单变异、旧代次/故障原因冲突和并发读取并核对下游无效。

**待办类别**　SOFTWARE_INTEGRATION、TARGET_BOARD_CONCURRENCY、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-048

> 电流开启时检查初始化、目标值、AD5421 写入、控制寄存器回读和 READFAULT 内置诊断。初始化失败禁止普通与 SIL 测量；SIL 运行中访问失败、回读不一致、故障或超时执行安全故障响应。关闭时不以 AO 诊断阻止测量。

**适用性候选判断**　CPU2电流驱动诊断与可选门禁适用

**关联性质**　局部软件子条件关联，适用范围和充分性等待责任人员逐项复核。

- **N18**　CPU2_OUTPUT_TARGETS。用例 `TGT_A00`、`TGT_A01`、`TGT_S_DISABLED`、`TGT_S_FORCED`、`TGT_S_HISTORY`。
  已有子条件为输出目标生成在冻结输入上验证禁用、强制和初态。TGT_S_HISTORY另将实际前一轮继电器状态回馈后续轮次比较。
  适用边界为每场景具体配置见原TST数值。物理触点、外设通信、HSI消抖/确认时间和全部SIL准入参数仍待目标板与需求审查。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch14-20261107/targets188-canonical-validation/full-report.html#TestCase_297_TGT_A00>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch14-20261107/targets188-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N19**　CPU2_ANALOG_RELAY_DEFAULT_R2。用例 `AR1_0602`、`AR1_0620`、`AR1_0730`、`AR1_0741`、`AR1_0773`。
  已有子条件为真实 AD5421 原始寄存器写/检查读在 HAL 成功、失败和失败后成功时比较返回、清零或更新输出、诊断及SPI/GPIO事件。
  适用边界为这些用例没有执行完整通信看门狗启用/回读策略，不给1 s保护档或约24 mA硬件响应信用。HAL/SPI为装置。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/analog-relay-default1025-execution-r1/core-report/full-report.html#TestCase_1627_AR1_0602>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/analog-relay-default1025-execution-r1/core-report/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/analog-relay-default1025-runtime-actual-independent-r4/qualification.json>)

- **N20**　CPU2_ANALOG_RELAY_DEFAULT_R2。用例 `AR1_0324`、`AR1_0580`。
  已有子条件为READFAULT 数值映射辅助对 0 与62976 的原始寄存器值产生预期错误分类。
  适用边界为实际芯片READFAULT采集、运行周期调用和系统故障传播仍待接入。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/analog-relay-default1025-execution-r1/core-report/full-report.html#TestCase_1349_AR1_0324>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/analog-relay-default1025-execution-r1/core-report/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/analog-relay-default1025-runtime-actual-independent-r4/qualification.json>)

**剩余条件**　已测原始访问和数值错误映射，完整初始化/目标/控制回读/READFAULT周期诊断、初始化失败阻止普通与SIL及电流关闭放行仍需整合。

**下一步所需输入或执行**　接真实AD5421服务公开入口，按开/关两工况注入初始化、读写、回读、READFAULT和超时并观察测量准入/故障。

**待办类别**　SOFTWARE_INTEGRATION、HSI_DECISION、TARGET_BOARD、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-049

> 复用继电器服务核对命令及 NC/NO 反馈：普通模式检查已启用通道，SIL 检查四路。过滤切换波动，超期不一致或黏连时锁存错误、报警并停止测量。消抖和确认时间由 HSI 确定。

**适用性候选判断**　CPU2继电器诊断服务适用

**关联性质**　局部软件子条件关联，适用范围和充分性等待责任人员逐项复核。

- **N18**　CPU2_OUTPUT_TARGETS。用例 `TGT_A00`、`TGT_A01`、`TGT_S_DISABLED`、`TGT_S_FORCED`、`TGT_S_HISTORY`。
  已有子条件为输出目标生成在冻结输入上验证禁用、强制和初态。TGT_S_HISTORY另将实际前一轮继电器状态回馈后续轮次比较。
  适用边界为每场景具体配置见原TST数值。物理触点、外设通信、HSI消抖/确认时间和全部SIL准入参数仍待目标板与需求审查。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch14-20261107/targets188-canonical-validation/full-report.html#TestCase_297_TGT_A00>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch14-20261107/targets188-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N21**　CPU2_ANALOG_RELAY_DEFAULT_R2。用例 `AR1_0817`、`AR1_0976`、`AR1_0998`、`AR1_1005`、`AR1_1006`、`AR1_1025`。
  已有子条件为继电器报警/无效状态与数字状态选择辅助的原字段、阈值/回差输入和输出得到比较。
  适用边界为未执行完整NC/NO反馈服务的所有路径，物理黏连/消抖/动作超时和SIL四通道强制检查继续补测。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/analog-relay-default1025-execution-r1/core-report/full-report.html#TestCase_1842_AR1_0817>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/analog-relay-default1025-execution-r1/core-report/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/analog-relay-default1025-runtime-actual-independent-r4/qualification.json>)

**剩余条件**　普通已启用通道与SIL四路、NC/NO反馈、消抖、超时/黏连后锁存报警停机的真实服务链和物理确认未完整执行。

**下一步所需输入或执行**　提供四路控制/反馈真值表与时间窗口，逐通道普通/SIL注入切换抖动、黏连和迟到并追踪锁错/停机。

**待办类别**　HSI_DECISION、SOFTWARE_INTEGRATION、TARGET_BOARD、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-050

> 安全相关软件应按批准的安全生命周期和 V 模型开发，保持需求、设计、代码与验证的双向追溯。

**适用性候选判断**　项目过程需求

**关联性质**　尚未建立适用的通过行为用例映射。

本快照未建立能证明该条件的已通过行为用例关联。所需过程或外部职责证据按下述输入补齐。

**剩余条件**　V模型/生命周期批准和需求↔设计↔代码↔验证双向充分性不是单个原生行为用例判据。本候选仅补软件证据方向。

**下一步所需输入或执行**　提供批准生命周期、职责/评审记录和各设计/源码受控基线，由负责人核准双向关系与变更闭环。

**待办类别**　LIFECYCLE_PROCESS、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-051

> 安全功能与非安全功能应采用模块化结构和受控接口隔离，并验证安全相关模块的完整调用范围和非干扰。

**适用性候选判断**　CPU2隔离结构与调用范围适用

**关联性质**　相关机制或候选支持，尚无该需求子条件在完整适用接口的资格结论。

- **N14**　CPU2_RUNTIME_OWNER_ORIGINAL_HOST。用例 `LEG_OWNER_INIT_AND_CONTEXT_VALIDATION`、`LEG_OWNER_CONTEXT_BINDING`、`LEG_OWNER_REPLAY_AND_GENERATION_MISMATCH`、`LEG_OWNER_FAULT_COMMIT_CHAIN`。
  已有子条件为原始 host owner 候选验证上下文绑定、重放/代际不匹配和故障提交链。
  适用边界为owner 候选控制权及生产部署待审。它不能证明现网非安全功能完全非干扰，也未替代真实资源/协议链。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-full15-array-r2-canonical-validation/full-report.html#TestCase_31_LEG_OWNER_INIT_AND_CONTEXT_VALIDATION>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-full15-array-r2-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N15**　CPU2_RESOURCE_LEDGER_CANDIDATE。用例 `VCASTLEDGER_ALLRESOURCELIFECYCLES`、`VCASTLEDGER_REJECTIONPRESERVESSTATE`、`VCASTLEDGER_UART6ROLES`、`VCASTLEDGER_UNKNOWNCLEANUP`。
  已有子条件为候选台账对各资源生命周期、非法请求不改状态、UART6 角色与未知清理条件进行显式比较。
  适用边界为值级候选台账不是实际命令邮箱→电机→UART6 获取序列。生产权限和并发获取链仍需集成。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/ledger-gap-managed-validation/native-validation/full-report.html#TestCase_170_VCASTLEDGER_ALLRESOURCELIFECYCLES>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/ledger-gap-managed-validation/native-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N16**　CPU2_UART6_OWNER_PURE。用例 `ACQUIRE_CONFLICT_O1_REQUEST2`、`ACQUIRE_CONFLICT_O2_REQUEST1`、`ACQUIRE_FRESH_O1_M0`、`ACQUIRE_DEPTH65535_M1`。
  已有子条件为纯 UART6 所有权状态在指定 owner 冲突、空闲获取和嵌套深度极限下得到比较。
  适用边界为owner 的实际调用授权、UART硬件交接、残留字节和安全/普通流完整隔离仍待真实链验证。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/uart6-owner-full180-phase-r6-canonical-validation/full-report.html#TestCase_905_ACQUIRE_CONFLICT_O1_REQUEST2>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/uart6-owner-full180-phase-r6-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

**剩余条件**　候选台账、owner和纯互斥用例未证明所有安全模块完整调用范围、生产权限和全部非安全并发非干扰。

**下一步所需输入或执行**　核发生产接口权限表和完整调用图，补所有非安全入口/并发组合及共享资源竞争场景。

**待办类别**　SOFTWARE_CALLGRAPH、SOFTWARE_INTEGRATION、TARGET_BOARD_CONCURRENCY、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-052

> 安全相关 C 代码应遵循批准的编码规范；偏离项应评审并补充验证。

**适用性候选判断**　项目编码过程需求

**关联性质**　尚未建立适用的通过行为用例映射。

本快照未建立能证明该条件的已通过行为用例关联。所需过程或外部职责证据按下述输入补齐。

**剩余条件**　需批准编码规范、适用规则集和逐项偏离评审/补验证。行为用例通过不能自行授予编码规范符合结论。

**下一步所需输入或执行**　提供2-18规范、静态分析适用配置与逐项偏离清单和批准/补充验证记录。

**待办类别**　CODING_PROCESS、USER_STATIC_ANALYSIS、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-053

> 软件应采用防御式编程，并使异常输入、超时和异常路径转入规定的安全故障处理。

**适用性候选判断**　CPU2防御式行为及故障传播适用

**关联性质**　局部软件子条件关联，适用范围和充分性等待责任人员逐项复核。

- **N29**　CPU2_MOTION_PROTECTION。用例 `BOUNDARY_DISTANCE_FINAL_CEILING_OVERFLOW`、`BOUNDARY_DISTANCE_PARTIAL_SUM_OVERFLOW`、`LEG_PROTECTION_OVERFLOW`、`LEG_PROTECTION_DISTANCEFEEDSCLEARANCE`。
  已有子条件为运动保护距离/间隙辅助的溢出拒绝、全宽数值和距离送入间隙计算得到比较。
  适用边界为数值保护距离没有替代位置来源、真实限位、驱动截止和硬件停止距离验证。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch4-20261106/motion/native-validation-r2/full-report.html#TestCase_39_BOUNDARY_DISTANCE_FINAL_CEILING_OVERFLOW>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch4-20261106/motion/native-validation-r2/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N33**　CPU2_FRAME。用例 `DECODE_RUNTIME_NULL_1`、`DECODE_RUNTIME_NULL_2`、`DECODE_RUNTIME_NULL_3`、`GOLDEN_INVALID_CONTROL_CRC`、`GOLDEN_INVALID_RUNTIME_REPORT_CRC`。
  已有子条件为原API空参数与坏CRC输入触发原解码拒绝。
  适用边界为拒绝返回本身没有证明上层一定进入规定安全故障处理。需真实调用链的故障传播断言。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/frame-validation-r2/full-report.html#TestCase_290_DECODE_RUNTIME_NULL_1>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/frame-validation-r2/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

**剩余条件**　已有具体非法输入与边界拒绝，所有异常/超时路径到规定安全故障处理的完整传播和全范围仍需审查。

**下一步所需输入或执行**　按真实API契约补每个异常分类及合法指针边界，连接上层失败返回并核对规定的安全动作。

**待办类别**　SOFTWARE_INTEGRATION、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-054

> 安全相关代码应执行静态分析、代码审查和复杂度检查，发现的问题应记录、处理并复核。

**适用性候选判断**　项目分析与评审过程需求

**关联性质**　尚未建立适用的通过行为用例映射。

本快照未建立能证明该条件的已通过行为用例关联。所需过程或外部职责证据按下述输入补齐。

**剩余条件**　本任务不新增静态分析/复杂度运行，代码审查、分析问题处理和复核仍需原责任流程记录。

**下一步所需输入或执行**　提供同一源码基线的QAC原报告、复杂度清单、逐问题处理/偏离及独立代码审查记录，按2-21维护。

**待办类别**　USER_STATIC_ANALYSIS、CODE_REVIEW、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-055

> 安全相关软件应执行基于需求的单元、集成、软硬件集成和回归测试，并满足批准的验证计划及覆盖准则。

**适用性候选判断**　项目验证过程和CPU2行为试验均适用

**关联性质**　已执行验证活动的具体实例，整体验证过程和准则仍待审。

- **N34**　CPU2_MOTOR_ENCODER_DEFAULT_R2。用例 `MJP001`、`MJP051`、`MJP128`、`MJP133`。
  已有子条件为这组完整输入/原生通过/独立实际资格提供已执行单元和真实软件互调试验的具体实例。
  适用边界为批准验证计划、完整需求充分性、覆盖准则、软硬件集成和全回归的完成状态仍待逐项审签。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/motor-encoder-joint-p0-execution-r2/core-report/full-report.html#TestCase_267_MJP001>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/motor-encoder-joint-p0-execution-r2/core-report/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/motor-encoder-joint-p0-runtime-actual-independent-r2/actual-r1/qualification.json>)

**剩余条件**　现有实际用例/资格支持部分验证活动，完整需求充分性、所有回归、软硬件集成及批准覆盖准则尚待完成。

**下一步所需输入或执行**　批准整体验证/覆盖目标与排除准则，按剩余文件/函数/变体和本表条件补测，再核回归与软硬件集成。

**待办类别**　VERIFICATION_PLAN_DECISION、SOFTWARE_INTEGRATION、TARGET_BOARD、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-060

> 安全相关软件应仅通过经批准 HSI 规定的驱动和接口访问安全相关硬件；接口失败时应执行规定的安全故障响应。

**适用性候选判断**　CPU2硬件访问封装适用

**关联性质**　局部软件子条件关联，适用范围和充分性等待责任人员逐项复核。

- **N10**　CPU2_SAFETY_RUNTIME。用例 `LEG_RUNTIME_CONFIGVALIDATOR`、`LEG_RUNTIME_PORTFAILURETRIPS`、`LEG_RUNTIME_POSITIONDIRECTIONLIMITS`、`LEG_RUNTIME_MOTIONFACTS`。
  已有子条件为配置校验、端口失败、位置方向边界及装置提交的运动事实在运行核中的拒绝/故障逻辑得到比较。
  适用边界为端口回执是受控输入。HSI 实际故障、资源顺序、四路/电流准入与真实位置、限位确认继续联测。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/full-report.html#TestCase_263_LEG_RUNTIME_CONFIGVALIDATOR>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N19**　CPU2_ANALOG_RELAY_DEFAULT_R2。用例 `AR1_0602`、`AR1_0620`、`AR1_0730`、`AR1_0741`、`AR1_0773`。
  已有子条件为真实 AD5421 原始寄存器写/检查读在 HAL 成功、失败和失败后成功时比较返回、清零或更新输出、诊断及SPI/GPIO事件。
  适用边界为这些用例没有执行完整通信看门狗启用/回读策略，不给1 s保护档或约24 mA硬件响应信用。HAL/SPI为装置。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/analog-relay-default1025-execution-r1/core-report/full-report.html#TestCase_1627_AR1_0602>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/analog-relay-default1025-execution-r1/core-report/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/analog-relay-default1025-runtime-actual-independent-r4/qualification.json>)

- **N26**　CPU2_TMC5130_DEFAULT_R1。用例 `TMC140`、`TMC143`、`TMC156`、`TMC186`、`TMC193`、`TMC196`、`TMC240`。
  已有子条件为驱动无效长度、失败后成功、两阶段寄存器读取、稳定采样和有限重试初始化的完整SPI事务/返回/诊断得到比较。
  适用边界为SPI、CPU、SysTick和GPIO为明确装置。真实HSI截止、驱动硬件故障分类和从安全搜索入口的旧结果撤销仍待验证。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/tmc5130-289-execution-r1/core-report/full-report.html#TestCase_429_TMC140>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/tmc5130-289-execution-r1/core-report/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/tmc5130-289-runtime-actual-independent-r1/actual-r1/qualification.json>)

- **N28**　CPU2_MOTOR_ENCODER_DEFAULT_R2。用例 `MJP001`、`MJP026`、`MJP051`、`MJP111`、`MJP128`、`MJP133`。
  已有子条件为真实运动入口的ISR拒绝、24bit速度拒绝、不发布部分运动观察、首错返回以及停止第3/第8个真实TMC SPI事务失败得到比较。
  适用边界为所列停止/观察用例的MotionAPI→TMC调用按联合环境执行。完整嵌套入口顺序未获Native逐入口资格，编码器/AS全链、实际硬件和SIL入口授权继续补测。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/motor-encoder-joint-p0-execution-r2/core-report/full-report.html#TestCase_267_MJP001>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/motor-encoder-joint-p0-execution-r2/core-report/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/motor-encoder-joint-p0-runtime-actual-independent-r2/actual-r1/qualification.json>)

**剩余条件**　实际驱动局部失败用例不证明所有硬件访问都符合批准HSI，目标ABI、直接MMIO/CPU行为和全系统响应仍缺。

**下一步所需输入或执行**　核发HSI驱动/直接寄存器清单与错误响应，盘点生产可达硬件访问并在目标实现注入失败。

**待办类别**　HSI_DECISION、SOFTWARE_CALLGRAPH、TARGET_BOARD、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-061

> 上电、复位、掉电检测及故障时应使结果无效、禁止运动；全部入口条件通过后方可运动。保留必要等待、步骤内有限重试和错误码。电流开启时须完成初始化及通信保护配置回读；关闭时跳过该项。首次上电电流、接管期限及初始化未完成时的保护由 HSI 单独规定。

**适用性候选判断**　CPU2上电/复位/故障准入适用

**关联性质**　局部软件子条件关联，适用范围和充分性等待责任人员逐项复核。

- **N10**　CPU2_SAFETY_RUNTIME。用例 `LEG_RUNTIME_CONFIGVALIDATOR`、`LEG_RUNTIME_PORTFAILURETRIPS`、`LEG_RUNTIME_POSITIONDIRECTIONLIMITS`、`LEG_RUNTIME_MOTIONFACTS`。
  已有子条件为配置校验、端口失败、位置方向边界及装置提交的运动事实在运行核中的拒绝/故障逻辑得到比较。
  适用边界为端口回执是受控输入。HSI 实际故障、资源顺序、四路/电流准入与真实位置、限位确认继续联测。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/full-report.html#TestCase_263_LEG_RUNTIME_CONFIGVALIDATOR>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N22**　CPU2_POWER_MONITOR_STACK8M_R2。用例 `POWER_063`、`POWER_088`、`POWER_089`、`POWER_144`。
  已有子条件为本地24 V监视实现的强制安全态、ADC阈值2255/2256两侧及调试快照按原Source规则比较。低压用例比较锁存码、次数与禁止态。
  适用边界为电压换算/阈值为当前实现刻画，正式阈值/HSI待审。CPU1供电诊断、真实掉电和完整安全出口仍缺。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/power-monitor-stack8m-execution-r2/core-report/full-report.html#TestCase_215_POWER_063>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/power-monitor-stack8m-execution-r2/core-report/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/power-monitor-stack8m-actual-independent-review-r1/attempt-20261112T061633549687Z/review.json>)

- **N28**　CPU2_MOTOR_ENCODER_DEFAULT_R2。用例 `MJP001`、`MJP026`、`MJP051`、`MJP111`、`MJP128`、`MJP133`。
  已有子条件为真实运动入口的ISR拒绝、24bit速度拒绝、不发布部分运动观察、首错返回以及停止第3/第8个真实TMC SPI事务失败得到比较。
  适用边界为所列停止/观察用例的MotionAPI→TMC调用按联合环境执行。完整嵌套入口顺序未获Native逐入口资格，编码器/AS全链、实际硬件和SIL入口授权继续补测。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/motor-encoder-joint-p0-execution-r2/core-report/full-report.html#TestCase_267_MJP001>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/motor-encoder-joint-p0-execution-r2/core-report/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/motor-encoder-joint-p0-runtime-actual-independent-r2/actual-r1/qualification.json>)

**剩余条件**　真实上电首次电流、接管期限和初始化未完成时保护待HSI规定；所有入口检查及电流开/关、掉电/故障到禁止运动需全链验证。

**下一步所需输入或执行**　提供批准启动时序和接管预算，覆盖上电/复位/掉电及AD5421未就绪，核对全部等待/有限重试/原错误码与运动。

**待办类别**　HSI_DECISION、SOFTWARE_INTEGRATION、TARGET_BOARD_POWERFAIL、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-062

> 中断处理应有界、非阻塞且优先级受控；安全共享数据应采用原子访问或一致性快照。

**适用性候选判断**　CPU2中断和共享数据适用

**关联性质**　相关机制或候选支持，尚无该需求子条件在完整适用接口的资格结论。

- **N12**　CPU2_RESULT_PAYLOAD_SEQLOCK。用例 `LEG_PAYLOAD_NORMALANDINPLACE`、`LEG_PAYLOAD_DETERMINISTICINTERLEAVINGS`、`LEG_PAYLOAD_CONTEXTEPOCHANDDEADLINE`、`LEG_PAYLOAD_FAILUREOUTPUTSCLEAR`、`LEG_PAYLOAD_SESSIONCHANGEDOESNOTRESET`。
  已有子条件为主机候选 seqlock 在串行受控交错、上下文代际/期限、读取失败清空和会话变化条件下按预期运行。
  适用边界为被测包含 tests/safety/candidate 实现。它提供候选机制证据，正式发布接入、真实中断交错和生产唯一写者仍需审定。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/payload-coverage-gaps-20261107/native-validation/full-report.html#TestCase_443_LEG_PAYLOAD_NORMALANDINPLACE>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/payload-coverage-gaps-20261107/native-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N23**　CPU2_POWER_MONITOR_STACK8M_R2。用例 `POWER_098`、`POWER_116`、`POWER_144`。
  已有子条件为未启动Tick入口、延后故障报告以及只读调试快照在设定CPU上下文和状态下得到比较。
  适用边界为主机直接调用ISR函数与替代CPU寄存器不证明真实IRQ优先级、最坏执行时间或抢占非阻塞。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/power-monitor-stack8m-execution-r2/core-report/full-report.html#TestCase_250_POWER_098>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/power-monitor-stack8m-execution-r2/core-report/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/power-monitor-stack8m-actual-independent-review-r1/attempt-20261112T061633549687Z/review.json>)

**剩余条件**　确定性候选交错及直接调用ISR不证明真实IRQ有界/非阻塞/受控优先级，生产共享数据原子性仍需真实并发证据。

**下一步所需输入或执行**　提供真实IRQ优先级/最大频率/执行预算和共享数据访问清单，用目标抢占与中断嵌套验证快照一致性和最坏耗时。

**待办类别**　HSI_DECISION、TARGET_BOARD_CONCURRENCY、WORST_CASE_TIMING、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-063

> 保留 CPU2 片内及外部看门狗接口，本阶段不调整其刷新实现；后续结合启动与运行进展、失控路径及 2 s 故障总预算单独评估，确定刷新条件和验证项目。AD5421 通信保护按 SWSR-DSM-064 单独设计。

**适用性候选判断**　CPU2看门狗保留与后续评估需求

**关联性质**　尚未建立适用的通过行为用例映射。

本快照未建立能证明该条件的已通过行为用例关联。所需过程或外部职责证据按下述输入补齐。

**剩余条件**　未找到本快照中证明实际片内/外看门狗刷新策略的合格用例；数值样本watchdog或deadline用例不能代替此接口/策略证据。

**下一步所需输入或执行**　核发看门狗接口保留的源码/构建比对、启动运行进展和2s预算评估，确定刷新条件及失控验证项目。

**待办类别**　WATCHDOG_DECISION、SOFTWARE_CALLGRAPH、TARGET_BOARD、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-064

> 电流输出开启时，普通和 SIL 模式均应启用 AD5421 通信超时保护并回读核对。按 1 s 档设计，正常通信留出余量，最终经设备测试确定；关闭时不要求启用。芯片及回路有电且保护生效时，通信中断允许约 24 mA 硬件报警。SIL 检测、报警及其他安全动作纳入 2 s 总预算；通信恢复不得自行解除 SIL 故障，按 SWSR-DSM-033 处理。

**适用性候选判断**　CPU2可选电流通信保护适用

**关联性质**　尚未建立适用的通过行为用例映射。

本快照未建立能证明该条件的已通过行为用例关联。所需过程或外部职责证据按下述输入补齐。

**剩余条件**　原始读写用例未覆盖普通/SIL共用1s看门狗启用回读、真实通信中断约24mA和恢复不自解锁；相关时序合同辅助只提供关联机制。

**下一步所需输入或执行**　执行完整AD5421初始化/保护配置与回读，开/关两工况断通信、恢复通信并采集硬件电流和SIL锁存/总2s响应。

**待办类别**　HSI_DEVICE_DECISION、SOFTWARE_INTEGRATION、TARGET_BOARD、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-065

> DO1～DO4 均为安全输出，现场使用 COM-NO 端子；正常无报警时闭合，未就绪或安全故障时断开。CPU2 逐路控制 GPIO，并核对命令与 NC/NO 触点反馈。控制电平、反馈组合、消抖时间及动作确认期限由 HSI 规定。任一路反馈无效、不一致、黏连或超时，执行 SWSR-DSM-024。

**适用性候选判断**　CPU2四路安全输出适用

**关联性质**　局部软件子条件关联，适用范围和充分性等待责任人员逐项复核。

- **N17**　CPU2_OUTPUT_VALUE。用例 `OUT_AO_MODE_1_4000`、`OUT_AO_MODE_1_20000`、`OUT_AO_MODE_1_22000`、`OUT_RELAY_HYST_01`、`OUT_RELAY_HYST_14`、`OUT_RELAY_UNKNOWN_99`。
  已有子条件为电流模式边界与 4/20/22 mA 数值、继电器回差边界和未知模式拒绝得到比较。
  适用边界为这里只证明数值算法。现场量程一致性、完整SIL准入、GPIO电平、触点和电流实物精度仍待核定。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-status5-output181-canonical-validation/full-report.html#TestCase_426_OUT_AO_MODE_1_4000>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-status5-output181-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N18**　CPU2_OUTPUT_TARGETS。用例 `TGT_A00`、`TGT_A01`、`TGT_S_DISABLED`、`TGT_S_FORCED`、`TGT_S_HISTORY`。
  已有子条件为输出目标生成在冻结输入上验证禁用、强制和初态。TGT_S_HISTORY另将实际前一轮继电器状态回馈后续轮次比较。
  适用边界为每场景具体配置见原TST数值。物理触点、外设通信、HSI消抖/确认时间和全部SIL准入参数仍待目标板与需求审查。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch14-20261107/targets188-canonical-validation/full-report.html#TestCase_297_TGT_A00>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch14-20261107/targets188-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N21**　CPU2_ANALOG_RELAY_DEFAULT_R2。用例 `AR1_0817`、`AR1_0976`、`AR1_0998`、`AR1_1005`、`AR1_1006`、`AR1_1025`。
  已有子条件为继电器报警/无效状态与数字状态选择辅助的原字段、阈值/回差输入和输出得到比较。
  适用边界为未执行完整NC/NO反馈服务的所有路径，物理黏连/消抖/动作超时和SIL四通道强制检查继续补测。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/analog-relay-default1025-execution-r1/core-report/full-report.html#TestCase_1842_AR1_0817>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/analog-relay-default1025-execution-r1/core-report/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/analog-relay-default1025-runtime-actual-independent-r4/qualification.json>)

**剩余条件**　数值/目标逻辑未证明现场COM-NO电平、NC/NO组合、消抖和动作确认期限以及任一路故障到024的完整路径。

**下一步所需输入或执行**　提供四通道GPIO/NC/NO真值表与批准时间，逐路正常闭合、未就绪/故障断开、反馈无效/黏连/迟到实测并核安全响应。

**待办类别**　HSI_DECISION、SOFTWARE_INTEGRATION、TARGET_BOARD、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-070

> CPU2 按 HSI 执行 HELLO、START_STREAM 和 STOP_STREAM。安全流建立后仅由唯一活动 CPU1 端点主动上报；CPU2 不发送运行轮询。取消或故障退出时，CPU2 执行 STOP_STREAM 并确认停止上报。

**适用性候选判断**　CPU2控制事务适用，CPU1上报为外部行为

**关联性质**　局部软件子条件关联，适用范围和充分性等待责任人员逐项复核。

- **N02**　CPU2_FRAME。用例 `GOLDEN_ENCODE_HELLO_REQUEST`、`GOLDEN_ENCODE_START_STREAM_REQUEST`、`GOLDEN_ENCODE_STOP_STREAM_REQUEST`、`GOLDEN_DECODE_START_STREAM_RESPONSE`、`GOLDEN_DECODE_STOP_STREAM_RESPONSE`。
  已有子条件为固定已知向量的 HELLO/START/STOP 报文编码与响应解码字节得到比较。
  适用边界为字节构造支持协议字段。CPU1 执行、总线交易时序、静默及禁止运行轮询仍需调用链和目标端证据。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/frame-validation-r2/full-report.html#TestCase_220_GOLDEN_ENCODE_HELLO_REQUEST>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/frame-validation-r2/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N03**　CPU2_SENSOR_SAFE_B01_FOUNDATION。用例 `CHAIN_HELLO_START_EXIT_SILENCE`、`CHAIN_TIMEOUT_THEN_NEW_SEQUENCE`、`CHAIN_WRONG_SOURCE_REQUIRES_ALL_SILENT_AGAIN`、`BUS_TICK_SILENCE_AT`、`BUS_TICK_SILENCE_BEFORE`。
  已有子条件为同一配置的真实 Endpoint/Bus/Transport 软件链验证会话进入/退出、错源后重新静默、到期边界及重新使用新事务序号。
  适用边界为平台传输与本地测试合同是受控边界。合法生产 Profile 准入、真实 CPU1 上报终止及板级时间仍待联测。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-b01246-canonical-validation/full-report.html#TestCase_1608_CHAIN_HELLO_START_EXIT_SILENCE>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-b01246-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N04**　CPU2_SENSOR_SAFE_B02_SERVICE。用例 `B02_GAP_REAL_PRIVATE_START_SERVICE_STOP_SILENCE_CHAIN`、`B02_GAP_STOP_EXACT_IDLE`、`B02_GAP_STOP_IDLE_TOO_EARLY`、`B02_GAP_STOP_WINDOW_EXCEEDED`、`B02_GAP_STOP_RESPONSE_CRC`。
  已有子条件为服务停止/静默数值窗口、过早结束、窗口超限及停止响应 CRC 错误已有具体用例。
  适用边界为带 PRIVATE 的入口采用假设绑定建立活动态，其链资格局限于该装置。成功公开生产 START、真实端点静默和实际 FTTI 仍缺。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/b02-204-approved-canonical-validation/full-report.html#TestCase_502_B02_GAP_REAL_PRIVATE_START_SERVICE_STOP_SILENCE_CHAIN>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/b02-204-approved-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

**剩余条件**　真实CPU1唯一活动端点、主动上报且无运行轮询、合法公开START及退出停止上报仍需生产链/物理总线证据。

**下一步所需输入或执行**　提供批准HSI事务与端点配置，连接受控CPU1镜像抓取HELLO/START/运行/STOP/取消/故障全过程，并检测CPU2运行轮询计数为0。

**待办类别**　UPSTREAM_DECISION、SOFTWARE_INTEGRATION、CPU1_EXTERNAL_EVIDENCE、TARGET_BOARD、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-071

> CPU3 复用现有页面及通道，读取与输出一致的完整结果。正常显示/上传有效稳定值；搜索或未就绪显示状态和“--”或不可用、上传无效；故障增加原因及错误码。旧值和 0 不代替无效标识。请求由 CPU2 校验，SIL 运行中拒绝安全参数修改；断线、失配、同步不完整或过期时标为不可用。

**适用性候选判断**　CPU2结果/请求接口适用，CPU3产品执行在本轮外

**关联性质**　相关机制或候选支持，尚无该需求子条件在完整适用接口的资格结论。

- **N11**　CPU2_RESULT_CONTENT。用例 `RESULT_LEGACY_IDENTITYFIELDSPRESERVED`、`RESULT_LEGACY_NOSTABILITYCLAIM`、`RESULT_LEGACY_INVALIDSOURCEANDCLEAR`、`RESULT_INSPECT_CRC_PAIR_WRONG`、`RESULT_INSPECT_VALID`。
  已有子条件为结果内容构造保留输入身份字段，源无效时清输出，CRC 配对错误拒绝。NOSTABILITYCLAIM 明确保留其源数据内容层的范围。
  适用边界为内容对象并不独立授予稳定有效结果。唯一写权限、真实并发发布、CPU3 显示和系统首次故障语义继续核证。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/result-content/native-validation/full-report.html#TestCase_33_RESULT_LEGACY_IDENTITYFIELDSPRESERVED>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/result-content/native-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N12**　CPU2_RESULT_PAYLOAD_SEQLOCK。用例 `LEG_PAYLOAD_NORMALANDINPLACE`、`LEG_PAYLOAD_DETERMINISTICINTERLEAVINGS`、`LEG_PAYLOAD_CONTEXTEPOCHANDDEADLINE`、`LEG_PAYLOAD_FAILUREOUTPUTSCLEAR`、`LEG_PAYLOAD_SESSIONCHANGEDOESNOTRESET`。
  已有子条件为主机候选 seqlock 在串行受控交错、上下文代际/期限、读取失败清空和会话变化条件下按预期运行。
  适用边界为被测包含 tests/safety/candidate 实现。它提供候选机制证据，正式发布接入、真实中断交错和生产唯一写者仍需审定。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/payload-coverage-gaps-20261107/native-validation/full-report.html#TestCase_443_LEG_PAYLOAD_NORMALANDINPLACE>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/payload-coverage-gaps-20261107/native-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N25**　CPU2_SYSTEM_PARAMETER_DEFAULT_R1。用例 `SP074`、`SP081`、`SP082`、`SP099`、`SP117`、`SP122`、`SP180`、`SP185`、`SP186`、`SP190`。
  已有子条件为保存请求/完成身份、重载候选提交、命令排队和参数“仍未改变才清理”的纯软件状态得到比较。
  适用边界为这组不宣称CPU3页面已测，也不宣称运行期SIL参数写入口已完整接通，需具体公开调用链及CPU3外部接口证据。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/system-parameter212-execution-r1/core-report/full-report.html#TestCase_286_SP074>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/system-parameter212-execution-r1/core-report/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/system-parameter212-runtime-actual-independent-r1/actual-r1/qualification.json>)

**剩余条件**　CPU2候选一致副本与参数命令用例不覆盖CPU3页面/上传、不可用显示、断线失配过期和SIL运行写拒绝的完整链。

**下一步所需输入或执行**　提供CPU2接口合同与CPU3外部验证记录，逐状态比对结果/输出/显示上传的有效性；本轮仍只测试CPU2实现。

**待办类别**　CPU3_EXTERNAL_EVIDENCE、SOFTWARE_INTEGRATION、HUMAN_APPLICABILITY、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-072

> CPUW 仅提供非安全辅助信息，不参与安全结果有效性判定，也不作为安全运动的必需输入。普通传感器协议、DM4 普通协议和维护协议不得形成安全结果，不得作为安全测量故障后的替代路径。

**适用性候选判断**　CPU2安全/非安全隔离适用，CPUW为外部辅助

**关联性质**　相关机制或候选支持，尚无该需求子条件在完整适用接口的资格结论。

- **N14**　CPU2_RUNTIME_OWNER_ORIGINAL_HOST。用例 `LEG_OWNER_INIT_AND_CONTEXT_VALIDATION`、`LEG_OWNER_CONTEXT_BINDING`、`LEG_OWNER_REPLAY_AND_GENERATION_MISMATCH`、`LEG_OWNER_FAULT_COMMIT_CHAIN`。
  已有子条件为原始 host owner 候选验证上下文绑定、重放/代际不匹配和故障提交链。
  适用边界为owner 候选控制权及生产部署待审。它不能证明现网非安全功能完全非干扰，也未替代真实资源/协议链。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-full15-array-r2-canonical-validation/full-report.html#TestCase_31_LEG_OWNER_INIT_AND_CONTEXT_VALIDATION>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-full15-array-r2-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N16**　CPU2_UART6_OWNER_PURE。用例 `ACQUIRE_CONFLICT_O1_REQUEST2`、`ACQUIRE_CONFLICT_O2_REQUEST1`、`ACQUIRE_FRESH_O1_M0`、`ACQUIRE_DEPTH65535_M1`。
  已有子条件为纯 UART6 所有权状态在指定 owner 冲突、空闲获取和嵌套深度极限下得到比较。
  适用边界为owner 的实际调用授权、UART硬件交接、残留字节和安全/普通流完整隔离仍待真实链验证。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/uart6-owner-full180-phase-r6-canonical-validation/full-report.html#TestCase_905_ACQUIRE_CONFLICT_O1_REQUEST2>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/uart6-owner-full180-phase-r6-canonical-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

**剩余条件**　互斥或owner候选不证明CPUW/普通传感器/DM4普通/维护所有路径都不能发布安全结果或成为降级。Modbus失败批无通过信用。

**下一步所需输入或执行**　列全非安全输入/维护/结果写入口及调用权限，在SIL运行与故障态逐类注入辅助/普通数据并核安全结果和运动无授权变化。

**待办类别**　SOFTWARE_CALLGRAPH、SOFTWARE_INTEGRATION、CPUW_EXTERNAL_EVIDENCE、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-080

> 故障注入和直接硬件测试入口只允许存在于专用测试构建中，并应受测试状态机约束。

**适用性候选判断**　专用测试构建及测试状态机需求

**关联性质**　尚未建立适用的通过行为用例映射。

本快照未建立能证明该条件的已通过行为用例关联。所需过程或外部职责证据按下述输入补齐。

**剩余条件**　主机VectorCAST测试装置不证明目标固件故障注入入口只在专用构建且受目标状态机约束；本快照未建立该正式构建用例。

**下一步所需输入或执行**　提供批准专用测试宏/入口清单、状态机与目标ELF/映像，逐状态执行允许/拒绝并核发布构建排除。

**待办类别**　BUILD_VARIANT_DECISION、TARGET_BUILD_ARTIFACT、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-081

> 软件应提供只读的状态、故障、时标和进展观测信息，以支持状态转换、故障响应和 FTTI 验证。

**适用性候选判断**　CPU2只读诊断观测适用

**关联性质**　局部软件子条件关联，适用范围和充分性等待责任人员逐项复核。

- **N11**　CPU2_RESULT_CONTENT。用例 `RESULT_LEGACY_IDENTITYFIELDSPRESERVED`、`RESULT_LEGACY_NOSTABILITYCLAIM`、`RESULT_LEGACY_INVALIDSOURCEANDCLEAR`、`RESULT_INSPECT_CRC_PAIR_WRONG`、`RESULT_INSPECT_VALID`。
  已有子条件为结果内容构造保留输入身份字段，源无效时清输出，CRC 配对错误拒绝。NOSTABILITYCLAIM 明确保留其源数据内容层的范围。
  适用边界为内容对象并不独立授予稳定有效结果。唯一写权限、真实并发发布、CPU3 显示和系统首次故障语义继续核证。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/result-content/native-validation/full-report.html#TestCase_33_RESULT_LEGACY_IDENTITYFIELDSPRESERVED>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/result-content/native-validation/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

- **N23**　CPU2_POWER_MONITOR_STACK8M_R2。用例 `POWER_098`、`POWER_116`、`POWER_144`。
  已有子条件为未启动Tick入口、延后故障报告以及只读调试快照在设定CPU上下文和状态下得到比较。
  适用边界为主机直接调用ISR函数与替代CPU寄存器不证明真实IRQ优先级、最坏执行时间或抢占非阻塞。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/power-monitor-stack8m-execution-r2/core-report/full-report.html#TestCase_250_POWER_098>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/power-monitor-stack8m-execution-r2/core-report/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/power-monitor-stack8m-actual-independent-review-r1/attempt-20261112T061633549687Z/review.json>)

- **N32**　CPU2_SENSORSAFE_MONITOR。用例 `MON_PUBLISH_FIRST`、`MON_READ_SLOT_GENERATION_TORN`、`MON_INVALIDATE_FIRST_REASON_PRESERVED`、`MON_READ_EXACT_EXPIRY`。
  已有子条件为监视器输入快照包含配置/样本/时刻/代际，读代际不一致或到期拒绝，首失效原因按原规则保留。
  适用边界为对象为可信输入监视器。系统安全结果、正式只读诊断出口和物理FTTI的全部观测仍待联通。
  [原始通过报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/full-report.html#TestCase_216_MON_PUBLISH_FIRST>) · [完整输入/预期导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/loaded.tst>) · [执行资格/基线状态](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)

**剩余条件**　已有组件快照/时刻/错误字段，完整生产只读诊断出口、进展全源和FTTI统一时间观测链仍需接入。

**下一步所需输入或执行**　列出生产可读取的状态/故障/时标/进展接口与字段，验证只读一致性并与统一时基的故障/状态转换波形关联。

**待办类别**　SOFTWARE_INTEGRATION、TARGET_BOARD_TIMING、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

### SWSR-DSM-082

> 安全发布构建不得包含可达的故障注入或直接硬件测试入口；构建标识和配置检查应证明测试能力未进入发布配置。

**适用性候选判断**　目标安全发布构建需求

**关联性质**　尚未建立适用的通过行为用例映射。

本快照未建立能证明该条件的已通过行为用例关联。所需过程或外部职责证据按下述输入补齐。

**剩余条件**　主机测试配置通过不证明目标发布映像没有可达故障注入/直接硬件测试入口；未找到本快照的目标发布排除用例。

**下一步所需输入或执行**　提供批准安全发布宏/链接脚本/ELF/map/HEX和可达性分析，逐入口核符号及可达调用图，并验证构建标识和配置检查。

**待办类别**　TARGET_BUILD_ARTIFACT、RELEASE_CALLGRAPH、HUMAN_SUFFICIENCY、SIGNATURE。完整需求满足与正式签署状态均待责任人员确认。

## 配置与原始证据身份

下列每组SHA-256对应实查文件。单个用例的报告锚点、导出行和完整值/预期见配套JSON。

### CPU2_FRAME — CPU2_FRAME

本配置完整原生记录为 216 / 216 PASS，比较为 1850 / 1850 PASS。本候选只关联所列具体用例。

- [执行结果](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/frame-validation-r2/results.json>)  SHA-256 `71d4aaea559f0a9526ffe3a7e9cf90d1dee48430adc825aadb0f882e6374355b`
- [资格或Main基线](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)  SHA-256 `1af71bb8fdab0952e1b14cdc33731594a47c73a8aed1130058351f2953f33328`
- [实际加载导出](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/frame-validation-r2/loaded.tst>)  SHA-256 `e5e747eabae2da9997539bc4178735b050083523285818a442e940b0b2010ac8`
- [原始完整报告](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/frame-validation-r2/full-report.html>)  SHA-256 `d8992ce99a59b640992b8cc359d2470c8e8ef6e43038c2c9f1b890715d644881`
- [执行日志](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/frame-validation-r2/execution.log>)  SHA-256 `624e4b84869db1a8ed2a2d76f11eca06821428e7e514089f1b58fa3b8e59a2ad`

### CPU2_INPUT_PROJECTION — CPU2_INPUT_PROJECTION

本配置完整原生记录为 24 / 24 PASS，比较为 814 / 814 PASS。本候选只关联所列具体用例。

- [执行结果](<D:/CUBE/VectorCAST/reports/cpu2-batch4-20261106/projection/native-validation/results.json>)  SHA-256 `bf3881b9dd88f926123167c498d5a7062d8dd6ec948d84f2675d0040b2761af8`
- [资格或Main基线](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)  SHA-256 `1af71bb8fdab0952e1b14cdc33731594a47c73a8aed1130058351f2953f33328`
- [实际加载导出](<D:/CUBE/VectorCAST/reports/cpu2-batch4-20261106/projection/native-validation/loaded.tst>)  SHA-256 `0485aef4bc5240acf337979f88bbbd5c95207926dc52d2a40f782b2c125d0812`
- [原始完整报告](<D:/CUBE/VectorCAST/reports/cpu2-batch4-20261106/projection/native-validation/full-report.html>)  SHA-256 `3370058773c4e16f1556a38b93001c91a7011064df59bfd09067b94954da85c3`
- [执行日志](<D:/CUBE/VectorCAST/reports/cpu2-batch4-20261106/projection/native-validation/execution.log>)  SHA-256 `9f84b6e36b22353ddedbe341c83fe842bdc67fcf5b8b0686d7de7f6cefbbce68`

### CPU2_MOTION_PROTECTION — CPU2_MOTION_PROTECTION

本配置完整原生记录为 20 / 20 PASS，比较为 628 / 628 PASS。本候选只关联所列具体用例。

- [执行结果](<D:/CUBE/VectorCAST/reports/cpu2-batch4-20261106/motion/native-validation-r2/results.json>)  SHA-256 `6bbddf3c96ffece176eeca740e414bb0a50d81770de5bac388d91efae512c9b3`
- [资格或Main基线](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)  SHA-256 `1af71bb8fdab0952e1b14cdc33731594a47c73a8aed1130058351f2953f33328`
- [实际加载导出](<D:/CUBE/VectorCAST/reports/cpu2-batch4-20261106/motion/native-validation-r2/loaded.tst>)  SHA-256 `c9168992b0d56d233e23409757aa60e6bba8b097afff133d479f9500d02c247d`
- [原始完整报告](<D:/CUBE/VectorCAST/reports/cpu2-batch4-20261106/motion/native-validation-r2/full-report.html>)  SHA-256 `2cb981bed3a31d9774891564a4f6e0b92d438939e46d82154b4c1f032c50789e`
- [执行日志](<D:/CUBE/VectorCAST/reports/cpu2-batch4-20261106/motion/native-validation-r2/execution.log>)  SHA-256 `9a774a2c837de105b4c0a2d3b2d41cd1625b3c0066c67ef62c7998cc505cb168`

### CPU2_OUTPUT_TARGETS — CPU2_OUTPUT_TARGETS

本配置完整原生记录为 188 / 188 PASS，比较为 73525 / 73525 PASS。本候选只关联所列具体用例。

- [执行结果](<D:/CUBE/VectorCAST/reports/cpu2-batch14-20261107/targets188-canonical-validation/results.json>)  SHA-256 `b0d408f6ed21c884c5b6e52c54788afc50a07db3240aba863aa54982f2c1b464`
- [资格或Main基线](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)  SHA-256 `1af71bb8fdab0952e1b14cdc33731594a47c73a8aed1130058351f2953f33328`
- [实际加载导出](<D:/CUBE/VectorCAST/reports/cpu2-batch14-20261107/targets188-canonical-validation/loaded.tst>)  SHA-256 `5dfde3bc4b5e23dba3d30aaf852251e873565a95572b87a364cd8d248add5632`
- [原始完整报告](<D:/CUBE/VectorCAST/reports/cpu2-batch14-20261107/targets188-canonical-validation/full-report.html>)  SHA-256 `658ac2f6639f495c061eea3447c411a4ad191d68bc47c4e44f9bf8a5560acf40`
- [执行日志](<D:/CUBE/VectorCAST/reports/cpu2-batch14-20261107/targets188-canonical-validation/execution.log>)  SHA-256 `a677ac013d22e7ffab8e80724fa343596811d18338ca7baecb4ff95859948bd9`

### CPU2_OUTPUT_VALUE — CPU2_OUTPUT_VALUE

本配置完整原生记录为 181 / 181 PASS，比较为 20091 / 20091 PASS。本候选只关联所列具体用例。

- [执行结果](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-status5-output181-canonical-validation/results.json>)  SHA-256 `ca5f26616061d55d84bbd46a82b64dc66aeebc0e081613b991f0efc6944da1ef`
- [资格或Main基线](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)  SHA-256 `1af71bb8fdab0952e1b14cdc33731594a47c73a8aed1130058351f2953f33328`
- [实际加载导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-status5-output181-canonical-validation/loaded.tst>)  SHA-256 `c9908b2d0567b5cf961dde1de5930c338d54a3a6afd0c27bf7829c9980c0a8c9`
- [原始完整报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-status5-output181-canonical-validation/full-report.html>)  SHA-256 `2ae9b47bb2ec36b9143bc9ac23a5f27c82b54950ff860e0776a22ba2bd323206`
- [执行日志](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-status5-output181-canonical-validation/execution.log>)  SHA-256 `0f5bf4978fa4feb5a8aaef2748ee92ac7d867fa03ca2df0b4dd80fdce6041510`

### CPU2_PROFILE_REGISTRY — CPU2_PROFILE_REGISTRY

本配置完整原生记录为 120 / 120 PASS，比较为 446 / 446 PASS。本候选只关联所列具体用例。

- [执行结果](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/registry/native-validation/results.json>)  SHA-256 `fa6ed7bd002f4194138aecdff40a79d652e85170eabcc9910cff09a559c028c0`
- [资格或Main基线](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)  SHA-256 `1af71bb8fdab0952e1b14cdc33731594a47c73a8aed1130058351f2953f33328`
- [实际加载导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/registry/native-validation/loaded.tst>)  SHA-256 `a34fa05140c1c02e5143625d46180abc2b4b94468f89529cd39b95bcf118364d`
- [原始完整报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/registry/native-validation/full-report.html>)  SHA-256 `e5c1d516b61b398b4e5c12f50d29816ae259e5af22bc2d341c2015000184d790`
- [执行日志](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/registry/native-validation/execution.log>)  SHA-256 `cd5d4d0a26b23d7c4ea1600b7b86933342ccea41e5f24c83fb287fb157ce6dcc`

### CPU2_RESOURCE_LEDGER_CANDIDATE — CPU2_RESOURCE_LEDGER_CANDIDATE

本配置完整原生记录为 57 / 57 PASS，比较为 5404 / 5404 PASS。本候选只关联所列具体用例。

- [执行结果](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/ledger-gap-managed-validation/native-validation/results.json>)  SHA-256 `9e5e881415e0d94bc0e3ee191f039a7b4ba24e0eae4829377e219c6ba9826d36`
- [资格或Main基线](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)  SHA-256 `1af71bb8fdab0952e1b14cdc33731594a47c73a8aed1130058351f2953f33328`
- [实际加载导出](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/ledger-gap-managed-validation/native-validation/loaded.tst>)  SHA-256 `4493b6f3eb0b74807b9e332554bbcd7f431bf5694dba300aa65244ba7311446c`
- [原始完整报告](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/ledger-gap-managed-validation/native-validation/full-report.html>)  SHA-256 `11fe0cd8d0bc17185aa3216d050be2bb1f4f0e5fc18decf9cc7f1ad0c77e5cc2`
- [执行日志](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/ledger-gap-managed-validation/native-validation/execution.log>)  SHA-256 `ab559d7cfabeb48373b49adf72ae01b8b76fbfe80b53b0dc5994c15b5172907d`

### CPU2_RESULT_CONTENT — CPU2_RESULT_CONTENT

本配置完整原生记录为 27 / 27 PASS，比较为 3116 / 3116 PASS。本候选只关联所列具体用例。

- [执行结果](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/result-content/native-validation/results.json>)  SHA-256 `2960b9029e487d5489cb55585ab1c1d8f74779582a679426ce8d885c63c9f320`
- [资格或Main基线](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)  SHA-256 `1af71bb8fdab0952e1b14cdc33731594a47c73a8aed1130058351f2953f33328`
- [实际加载导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/result-content/native-validation/loaded.tst>)  SHA-256 `f4731cfd63beec1759bf3d5b1e22b7aef9299a689005c1db061247b195b22873`
- [原始完整报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/result-content/native-validation/full-report.html>)  SHA-256 `a1573a9df6ba99e74eb8d68a3e85de610e8dc0985692e2267b41a5e72e4cd6ce`
- [执行日志](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/result-content/native-validation/execution.log>)  SHA-256 `0ff83aba762106c46a83089dde675edb69734b9f26631d0ac7159ce1f78cfbcc`

### CPU2_RESULT_GATE_FAULT_CLOSE — CPU2_RESULT_GATE_FAULT_CLOSE

本配置完整原生记录为 20 / 20 PASS，比较为 9767 / 9767 PASS。本候选只关联所列具体用例。

- [执行结果](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/gate/native-validation/results.json>)  SHA-256 `3a77c243e7d083686568659a849c21261a006aa5ac98920550a1b7b23c4ef554`
- [资格或Main基线](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)  SHA-256 `1af71bb8fdab0952e1b14cdc33731594a47c73a8aed1130058351f2953f33328`
- [实际加载导出](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/gate/native-validation/loaded.tst>)  SHA-256 `7812d6fcccd3d231966dfc73bf282408656c859923e41b17a6f0daa61d41d8f1`
- [原始完整报告](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/gate/native-validation/full-report.html>)  SHA-256 `18f9a7b2782fbef15f8696f155193843632b9960e90e3b2b69e2e3a84a29a12e`
- [执行日志](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/gate/native-validation/execution.log>)  SHA-256 `5ae4ed03cc0d0b3c8fd095f37f15653c0c3c1e104b9b7d8a395fb8c359b187af`

### CPU2_RESULT_PAYLOAD_SEQLOCK — CPU2_RESULT_PAYLOAD_SEQLOCK

本配置完整原生记录为 160 / 160 PASS，比较为 73418 / 73418 PASS。本候选只关联所列具体用例。

- [执行结果](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/payload-coverage-gaps-20261107/native-validation/results.json>)  SHA-256 `a1d2ed4d7b4c297201f5eb274ec40c41474c4305db3bf5e46b07cba4965f5c94`
- [资格或Main基线](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)  SHA-256 `1af71bb8fdab0952e1b14cdc33731594a47c73a8aed1130058351f2953f33328`
- [实际加载导出](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/payload-coverage-gaps-20261107/native-validation/loaded.tst>)  SHA-256 `dec1a775f909177c5f759d471bf3ade3142cfb402bde26371f899ba8978b3f23`
- [原始完整报告](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/payload-coverage-gaps-20261107/native-validation/full-report.html>)  SHA-256 `43f8f8bb341e5afc8b76bb6686818224433d5c43d3e0cfdfd7d293c222200f67`
- [执行日志](<D:/CUBE/VectorCAST/reports/cpu2-batch5-20261106/payload-coverage-gaps-20261107/native-validation/execution.log>)  SHA-256 `d806fa56e1a47cb3e0d5296358c75edf13ced7927a51f099aaa638fbba454068`

### CPU2_RUNTIME_OWNER_ORIGINAL_HOST — CPU2_RUNTIME_OWNER_ORIGINAL_HOST

本配置完整原生记录为 15 / 15 PASS，比较为 2088 / 2088 PASS。本候选只关联所列具体用例。

- [执行结果](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-full15-array-r2-canonical-validation/results.json>)  SHA-256 `28571dde6e84a73d3ba9b4c3f27ff4f0ce8b6512cee7862bb5e4867c8bc6ada6`
- [资格或Main基线](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)  SHA-256 `1af71bb8fdab0952e1b14cdc33731594a47c73a8aed1130058351f2953f33328`
- [实际加载导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-full15-array-r2-canonical-validation/loaded.tst>)  SHA-256 `65d16eb29ecd3373766bdd0ae700e974dcf10e7631054a78594ede89724548ea`
- [原始完整报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-full15-array-r2-canonical-validation/full-report.html>)  SHA-256 `a467d3368d19d0933a407659343cac94b9e87daa00610525f467a0e41255d7dd`
- [执行日志](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-full15-array-r2-canonical-validation/execution.log>)  SHA-256 `a4fd313981306684cfbd0283671b988439ec2ea99d478d13ce466b6a201cdf56`

### CPU2_SAFETY_RUNTIME — CPU2_SAFETY_RUNTIME

本配置完整原生记录为 46 / 46 PASS，比较为 59428 / 59428 PASS。本候选只关联所列具体用例。

- [执行结果](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/results.json>)  SHA-256 `7abb042aee59329664932756071fb88991375c3079df20cc268d6af910406d4f`
- [资格或Main基线](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)  SHA-256 `1af71bb8fdab0952e1b14cdc33731594a47c73a8aed1130058351f2953f33328`
- [实际加载导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/loaded.tst>)  SHA-256 `fd90494edd93f5332d75ee94c0526d85f1489c3d85704c414e995712c3265b22`
- [原始完整报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/full-report.html>)  SHA-256 `889b49090c8e258e7775198b377a39f25bbe9dd71a5d70e74513ad4889c40623`
- [执行日志](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-runtime46-canonical-validation/execution.log>)  SHA-256 `78dff423461542650113449b44c43b8dbbbccaaaef699710b6260a43be7f2bc8`

### CPU2_SAFETY_SNAPSHOTS — CPU2_SAFETY_SNAPSHOTS

本配置完整原生记录为 209 / 209 PASS，比较为 1452 / 1452 PASS。本候选只关联所列具体用例。

- [执行结果](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/snapshots/native-validation/results.json>)  SHA-256 `eee4d7718e2784f53b9098eaeeb46fc7865bce5d3a78aef02e3cf3339309d45e`
- [资格或Main基线](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)  SHA-256 `1af71bb8fdab0952e1b14cdc33731594a47c73a8aed1130058351f2953f33328`
- [实际加载导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/snapshots/native-validation/loaded.tst>)  SHA-256 `aab5de044750b8ffdfc999aece1b5f7189aaa5f315f9271be2d19ca69b63e209`
- [原始完整报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/snapshots/native-validation/full-report.html>)  SHA-256 `3fe78e40632d64191ef18670c41be1f58308c6039a47284825c027c4a7a47acd`
- [执行日志](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/snapshots/native-validation/execution.log>)  SHA-256 `8e413159b95b070c5bed71b5700cb63128713dd79212332d2303dedca485c77d`

### CPU2_SENSORSAFE_MONITOR — CPU2_SENSORSAFE_MONITOR

本配置完整原生记录为 107 / 107 PASS，比较为 24036 / 24036 PASS。本候选只关联所列具体用例。

- [执行结果](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/results.json>)  SHA-256 `fb084040b28e7a5ff67054b8f79fbc463ca609653f88adb2f31f9772b7614c18`
- [资格或Main基线](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)  SHA-256 `1af71bb8fdab0952e1b14cdc33731594a47c73a8aed1130058351f2953f33328`
- [实际加载导出](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/loaded.tst>)  SHA-256 `26f730f4a08a03d24dba4f01b632c960914c5f05a3f37817c3eebfa1090c407c`
- [原始完整报告](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/full-report.html>)  SHA-256 `eaf85ee07561ca473e232fbf69e212df0464871bbdeb4bfbe47349c8abd9169d`
- [执行日志](<D:/CUBE/VectorCAST/reports/cpu2-batch3-20261106/monitor/native-validation-gap-fill/execution.log>)  SHA-256 `cc8512413d7b19c6a02fe28c4dc763eccc0e28fc61388891b5312507e9435e47`

### CPU2_SENSORSAFE_PROFILE — CPU2_SENSORSAFE_PROFILE

本配置完整原生记录为 140 / 140 PASS，比较为 1163 / 1163 PASS。本候选只关联所列具体用例。

- [执行结果](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/profile-validation-r2/results.json>)  SHA-256 `e2b240deea534dfe56b48b816d5c178432ac66811707fe9d6203fcadfc6fd843`
- [资格或Main基线](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)  SHA-256 `1af71bb8fdab0952e1b14cdc33731594a47c73a8aed1130058351f2953f33328`
- [实际加载导出](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/profile-validation-r2/loaded.tst>)  SHA-256 `af6855c38d893a524e01d8fb854ce409f4998c1316f4a21ab5d698b6f32766e6`
- [原始完整报告](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/profile-validation-r2/full-report.html>)  SHA-256 `027e7084ba78d4e3499fdfd555f40a7f490c182aaacd62502dea73d68b61c181`
- [执行日志](<D:/CUBE/VectorCAST/reports/cpu2-batch2-20261105/profile-validation-r2/execution.log>)  SHA-256 `6cebf8427ad2ee565c64803b2bf032679342ffa508d8706fb215cd0eb96ab911`

### CPU2_SENSOR_SAFE_B01_FOUNDATION — CPU2_SENSOR_SAFE_B01_FOUNDATION

本配置完整原生记录为 246 / 246 PASS，比较为 6213 / 6213 PASS。本候选只关联所列具体用例。

- [执行结果](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-b01246-canonical-validation/results.json>)  SHA-256 `5193f8e2ba6e349ef700a67874e9237c6c2dc4c05ed995c816280ea0eb0820c5`
- [资格或Main基线](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)  SHA-256 `1af71bb8fdab0952e1b14cdc33731594a47c73a8aed1130058351f2953f33328`
- [实际加载导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-b01246-canonical-validation/loaded.tst>)  SHA-256 `a3d674d3d48fb55c8d79d9cb844d4211fa693a437c5038bae9f9e02e856eb975`
- [原始完整报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-b01246-canonical-validation/full-report.html>)  SHA-256 `2a3b43692bdd8ddd1d0b6f7424fd38f31784bd91c1078b40cdfe308c46a5e552`
- [执行日志](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/current-main34-b01246-canonical-validation/execution.log>)  SHA-256 `09dd792f964498e5db6bbe9a7a055afd63aa8c7f98c0fd8ac0fe06f2f1ec8405`

### CPU2_SENSOR_SAFE_B02_SERVICE — CPU2_SENSOR_SAFE_B02_SERVICE

本配置完整原生记录为 204 / 204 PASS，比较为 2750 / 2750 PASS。本候选只关联所列具体用例。

- [执行结果](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/b02-204-approved-canonical-validation/results.json>)  SHA-256 `60e348f852c2af5f9d9cb060d62ce6f170cc07b117be0d346ed6af1189c6e9ca`
- [资格或Main基线](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)  SHA-256 `1af71bb8fdab0952e1b14cdc33731594a47c73a8aed1130058351f2953f33328`
- [实际加载导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/b02-204-approved-canonical-validation/loaded.tst>)  SHA-256 `63955fdff0953baa6caec3992182b512515bc24283c12aa889916553c5a9c593`
- [原始完整报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/b02-204-approved-canonical-validation/full-report.html>)  SHA-256 `d5567cecdc4e55487a3b09262e26c66337d78df134741af93bf093132b114da1`
- [执行日志](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/b02-204-approved-canonical-validation/execution.log>)  SHA-256 `b4554c7edf01fb57a92b2342fd84e5992c96c9e4bde301252df21dbaa26e6698`

### CPU2_UART6_OWNER_PURE — CPU2_UART6_OWNER_PURE

本配置完整原生记录为 180 / 180 PASS，比较为 3600 / 3600 PASS。本候选只关联所列具体用例。

- [执行结果](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/uart6-owner-full180-phase-r6-canonical-validation/results.json>)  SHA-256 `00dee8dc40758e609baf6dd98adfc60406e0a55489d2f1f7491f308fa2e3208e`
- [资格或Main基线](<D:/CUBE/outputs/cpu2-swreq41-case-trace-20261115-r1/102文件Main34基线状态原字节快照.json>)  SHA-256 `1af71bb8fdab0952e1b14cdc33731594a47c73a8aed1130058351f2953f33328`
- [实际加载导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/uart6-owner-full180-phase-r6-canonical-validation/loaded.tst>)  SHA-256 `deb9f033da6e341f257510beb300c758e940d7c7bea1a8ce119a9ed3d8ea42fa`
- [原始完整报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/uart6-owner-full180-phase-r6-canonical-validation/full-report.html>)  SHA-256 `eb3cd75e9304cb7d5e2d78848eb2423f030231a4fc1dd6a0fa9ed0ad0e13f75c`
- [执行日志](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/uart6-owner-full180-phase-r6-canonical-validation/execution.log>)  SHA-256 `8591e18a85090a382696a73c0d4e9f584559dde9169d31517395dbdcf44d5bf7`

### E01 — CPU2_POWER_MONITOR_STACK8M_R2

本配置完整原生记录为 152 / 152 PASS，比较为 39129 / 39129 PASS。本候选只关联所列具体用例。

- [执行结果](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/power-monitor-stack8m-execution-r2/core-report/results.json>)  SHA-256 `8bff9854a881e5c55c4bd6e7488a8bd210d6b61b4be2ad7805578a83c6f1d72c`
- [资格或Main基线](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/power-monitor-stack8m-actual-independent-review-r1/attempt-20261112T061633549687Z/review.json>)  SHA-256 `d44c557e265ce947e3f74e8efa135279a453286d4c48c092c90b40716285733a`
- [实际加载导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/power-monitor-stack8m-execution-r2/core-report/loaded.tst>)  SHA-256 `1fca382b1a1e82de05e822fddfd27bb1dce29a465e04ee660bf40c4d16c7f0cb`
- [原始完整报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/power-monitor-stack8m-execution-r2/core-report/full-report.html>)  SHA-256 `c9fed96bf431d4213ee0b926b2f5b10f5496be5b80d35c71d944b6d57a9ce888`
- [执行日志](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/power-monitor-stack8m-execution-r2/core-report/execution.log>)  SHA-256 `28de38155e217ac052ebf4b7a004a21380e9d939fc8afcb52f0527aaf4b8aece`

### E12 — CPU2_ANALOG_RELAY_DEFAULT_R2

本配置完整原生记录为 1025 / 1025 PASS，比较为 22893 / 22893 PASS。本候选只关联所列具体用例。

- [执行结果](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/analog-relay-default1025-execution-r1/core-report/results.json>)  SHA-256 `2a8b790290607d471ad5bb596ca63aaed06d2aab12c2403054fb1290a08147cc`
- [资格或Main基线](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/analog-relay-default1025-runtime-actual-independent-r4/qualification.json>)  SHA-256 `af19d1f6f022d715c3b7f5c0dce491c2b0e3d8175820db6c326f3c12bb0cdde4`
- [实际加载导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/analog-relay-default1025-execution-r1/core-report/loaded.tst>)  SHA-256 `1967254896e327d5b9b5b74463dd5785563c306a3580345f532e3f581044e72b`
- [原始完整报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/analog-relay-default1025-execution-r1/core-report/full-report.html>)  SHA-256 `1a033f7a188628c4c9cc34b4ab721f95f2026f872d6241d525fbf6c2cc55c3dd`
- [执行日志](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/analog-relay-default1025-execution-r1/core-report/execution.log>)  SHA-256 `ba7141a34b82cb05e7785062fbadf1ad3a12a069712cdf1ef4f0f26dfc53ba52`

### E15 — CPU2_TMC5130_DEFAULT_R1

本配置完整原生记录为 289 / 289 PASS，比较为 47521 / 47521 PASS。本候选只关联所列具体用例。

- [执行结果](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/tmc5130-289-execution-r1/core-report/results.json>)  SHA-256 `819e2ec17639326cebdedfc1b8518be1677318c9009847d02f91eb8d45589d9d`
- [资格或Main基线](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/tmc5130-289-runtime-actual-independent-r1/actual-r1/qualification.json>)  SHA-256 `3f142ef1fbcba0bb9ee8d9c2aff28de16ec01ef7ca2ab6ec1eb9de01b187d142`
- [实际加载导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/tmc5130-289-execution-r1/core-report/loaded.tst>)  SHA-256 `2e7844a866a3693da5627c9d18ddc6a1789eed37dcc39db5e5cabf2b74a9a58c`
- [原始完整报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/tmc5130-289-execution-r1/core-report/full-report.html>)  SHA-256 `7b2949145dcaab951118ec0e24a95cc8db729dfaaaa616a0f960c5220230bc25`
- [执行日志](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/tmc5130-289-execution-r1/core-report/execution.log>)  SHA-256 `46a028f7fde40e290518f7eccca14ff8c9d891a9baded5cb583cc88f258fab8f`

### E16 — CPU2_SYSTEM_PARAMETER_DEFAULT_R1

本配置完整原生记录为 212 / 212 PASS，比较为 7714 / 7714 PASS。本候选只关联所列具体用例。

- [执行结果](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/system-parameter212-execution-r1/core-report/results.json>)  SHA-256 `cd88dd11ab8ae404dcfe882afdde4fe2816bd9b1442f6323ddbcc90516701dec`
- [资格或Main基线](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/system-parameter212-runtime-actual-independent-r1/actual-r1/qualification.json>)  SHA-256 `d7dc9175c847d330296f64bf0192a9d12d74d0468fe54a95c42893185f9b12fd`
- [实际加载导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/system-parameter212-execution-r1/core-report/loaded.tst>)  SHA-256 `fd0894572b881b5bedbb9d0ccc100f277b2523f4ddfaeff598194bcc309dd537`
- [原始完整报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/system-parameter212-execution-r1/core-report/full-report.html>)  SHA-256 `b66995a2fb1b0102c9cd9cfed6a88fcbedfa00669559e329193e2b61c25b78ac`
- [执行日志](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/system-parameter212-execution-r1/core-report/execution.log>)  SHA-256 `367791eeca88375be9e0deceeb5efa2de6c172ff46f50a6c203141c79b528b28`

### E17 — CPU2_MOTOR_ENCODER_DEFAULT_R2

本配置完整原生记录为 133 / 133 PASS，比较为 14717 / 14717 PASS。本候选只关联所列具体用例。

- [执行结果](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/motor-encoder-joint-p0-execution-r2/core-report/results.json>)  SHA-256 `7a54c3b5b0982e6460ce2f15a9a3e5c9b523aff997851ec8e861616e88903598`
- [资格或Main基线](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/motor-encoder-joint-p0-runtime-actual-independent-r2/actual-r1/qualification.json>)  SHA-256 `4786fe79a4b8e6cf5cc7483bb3b9fcb78268cdf9fbb95b33764252f60d5d771b`
- [实际加载导出](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/motor-encoder-joint-p0-execution-r2/core-report/loaded.tst>)  SHA-256 `2808f2edc8125a5bb33ba29e421ef6526dd9f6ff370962681bae101a4d0864b6`
- [原始完整报告](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/motor-encoder-joint-p0-execution-r2/core-report/full-report.html>)  SHA-256 `c62fe4314e23d5a0b3f1f0cdbac81ed4092478a9224309b037506f16fc966aa9`
- [执行日志](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/motor-encoder-joint-p0-execution-r2/core-report/execution.log>)  SHA-256 `9d739af4ececbfba50e720202810558978ec43ae66be43860e6c8987e45c9db8`

## 使用与后续审查

本候选完成需求原文、具体用例存在/通过和引用身份核对。责任人员需逐条确认适用性、所列子条件的充分性及未覆盖条件，随后执行目标板/外部职责和正式审签。102份文件证据、模块覆盖和用例数量均不作为整体验证或SIL完成率。


## 2026-11-25 补充证据：结果内容与复合输入双层校验

以下 10 条补充用例由独立 VectorCAST 环境执行，并随原 27 条完成回归。原审阅稿的计数仍对应其当时的证据快照。各用例验证局部软件子条件，结果授权、原子发布及故障后的实际撤销仍由集成验证及责任人员审签覆盖。

| 需求 | 软件子条件及实测 | 原生用例 |
| --- | --- | --- |
| SWSR-DSM-022、047 | 新位置快照与新外层封印配对，接受 | [`RESULT_BINDING_VALID_POSITION_CHANGE_BOUND`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-content-binding-20261125-r1/native/full-report.html#TestCase_28_RESULT_BINDING_VALID_POSITION_CHANGE_BOUND>) |
| SWSR-DSM-022、047 | 新位置快照沿用旧外层封印，拒绝 | [`RESULT_BINDING_VALID_POSITION_CHANGE_OLD_BINDING`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-content-binding-20261125-r1/native/full-report.html#TestCase_29_RESULT_BINDING_VALID_POSITION_CHANGE_OLD_BINDING>) |
| SWSR-DSM-047 | 新关闭门代次与新外层封印配对，接受 | [`RESULT_BINDING_VALID_GATE_CHANGE_BOUND`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-content-binding-20261125-r1/native/full-report.html#TestCase_30_RESULT_BINDING_VALID_GATE_CHANGE_BOUND>) |
| SWSR-DSM-047 | 新关闭门代次沿用旧外层封印，拒绝 | [`RESULT_BINDING_VALID_GATE_CHANGE_OLD_BINDING`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-content-binding-20261125-r1/native/full-report.html#TestCase_31_RESULT_BINDING_VALID_GATE_CHANGE_OLD_BINDING>) |
| SWSR-DSM-022、047 | 传感器年龄字段与源时间不一致，两层重新封印后仍拒绝 | [`RESULT_BINDING_INCONSISTENT_EFFECTIVE_AGE_RESEALED`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-content-binding-20261125-r1/native/full-report.html#TestCase_32_RESULT_BINDING_INCONSISTENT_EFFECTIVE_AGE_RESEALED>) |
| SWSR-DSM-022、047 | 停止方向与非零速度冲突，两层重新封印后仍拒绝 | [`RESULT_BINDING_STOPPED_WITH_SPEED_RESEALED`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-content-binding-20261125-r1/native/full-report.html#TestCase_33_RESULT_BINDING_STOPPED_WITH_SPEED_RESEALED>) |
| SWSR-DSM-022、047 | 样本回执标记为零，两层重新封印后仍拒绝 | [`RESULT_BINDING_INVALID_SAMPLE_TAG_RESEALED`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-content-binding-20261125-r1/native/full-report.html#TestCase_34_RESULT_BINDING_INVALID_SAMPLE_TAG_RESEALED>) |
| SWSR-DSM-022、047 | 频率使用保留数值，两层重新封印后仍拒绝 | [`RESULT_BINDING_RESERVED_FREQUENCY_RESEALED`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-content-binding-20261125-r1/native/full-report.html#TestCase_35_RESULT_BINDING_RESERVED_FREQUENCY_RESEALED>) |
| SWSR-DSM-022、047 | 位置超出允许范围，两层重新封印后仍拒绝 | [`RESULT_BINDING_POSITION_OUT_OF_RANGE_RESEALED`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-content-binding-20261125-r1/native/full-report.html#TestCase_36_RESULT_BINDING_POSITION_OUT_OF_RANGE_RESEALED>) |
| SWSR-DSM-022、047 | 内层版本不符，两层重新封印后仍拒绝 | [`RESULT_BINDING_NESTED_SCHEMA_MISMATCH_RESEALED`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-content-binding-20261125-r1/native/full-report.html#TestCase_37_RESULT_BINDING_NESTED_SCHEMA_MISMATCH_RESEALED>) |

[实际加载定义](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-content-binding-20261125-r1/native/loaded.tst>) · [逐例原始结果和调用关系](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-content-binding-20261125-r1/binding-readback.json>) · [独立 CRC 输入及预期](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-content-binding-20261125-r1/binding-inputs-and-expected.json>)


## 2026-11-25 补充证据：SensorSafe 流监视边界

以下用例执行真实流监视入口，传入受控的已解码帧、时间和上下文。直接构造的防御路径用于核对拒绝行为。实际链路的帧接收、规则集 3 发布时限与台架验证继续按各自记录推进。

| 需求 | 软件子条件及实测 | 原生用例 |
| --- | --- | --- |
| SWSR-DSM-012、041 | 仅更改传感器类型，拒绝，保持快照无效并解除武装 | [`MON_MCDC_MISMATCH_SENSOR_TYPE`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-monitor-mcdc-boundaries-20261125-r1/native/full-report.html#TestCase_112_MON_MCDC_MISMATCH_SENSOR_TYPE>) |
| SWSR-DSM-012、041 | 仅更改 Profile 版本，拒绝，保持快照无效并解除武装 | [`MON_MCDC_MISMATCH_PROFILE_VERSION`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-monitor-mcdc-boundaries-20261125-r1/native/full-report.html#TestCase_113_MON_MCDC_MISMATCH_PROFILE_VERSION>) |
| SWSR-DSM-012、041 | 仅更改安全功能 ID，拒绝，保持快照无效并解除武装 | [`MON_MCDC_MISMATCH_SAFETY_FUNCTION_ID`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-monitor-mcdc-boundaries-20261125-r1/native/full-report.html#TestCase_114_MON_MCDC_MISMATCH_SAFETY_FUNCTION_ID>) |
| SWSR-DSM-012、041 | 最后普通采样计数可发布，同时登记耗尽待办 | [`MON_MCDC_LAST_SAMPLE_NORMAL`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-monitor-mcdc-boundaries-20261125-r1/native/full-report.html#TestCase_115_MON_MCDC_LAST_SAMPLE_NORMAL>) |
| SWSR-DSM-012、041 | 直接构造不一致序号历史，保护检查拒绝 | [`MON_MCDC_PREVIOUS_LAST_SEQ_WITHOUT_PENDING`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-monitor-mcdc-boundaries-20261125-r1/native/full-report.html#TestCase_116_MON_MCDC_PREVIOUS_LAST_SEQ_WITHOUT_PENDING>) |
| SWSR-DSM-012、041 | 耗尽待办且快照已失效，进入终止态 | [`MON_MCDC_PENDING_INVALID_TICK`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-monitor-mcdc-boundaries-20261125-r1/native/full-report.html#TestCase_117_MON_MCDC_PENDING_INVALID_TICK>) |
| SWSR-DSM-012、041 | 耗尽待办时未到期且仍有效，本次 Tick 保持该状态 | [`MON_MCDC_PENDING_VALID_TICK`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-monitor-mcdc-boundaries-20261125-r1/native/full-report.html#TestCase_118_MON_MCDC_PENDING_VALID_TICK>) |
| SWSR-DSM-012 | 直接构造已有失效但原因仍为成功的上下文，写入新具体失效原因 | [`MON_MCDC_INVALID_CONTEXT_WITH_OK_REASON`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-monitor-mcdc-boundaries-20261125-r1/native/full-report.html#TestCase_119_MON_MCDC_INVALID_CONTEXT_WITH_OK_REASON>) |

[实际加载定义](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-monitor-mcdc-boundaries-20261125-r1/native/loaded.tst>) · [逐例原始结果及新增条件对](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-monitor-mcdc-boundaries-20261125-r1/monitor-boundaries-readback.json>)


## 2026-11-25 补充证据：配置来源的修订号和捕获隔离

下表关联 SWSR-DSM-045 中现有参数完整性检查子条件。静态修订号用例注入受控状态，捕获用例在真实构造后插入写入事件。真实调度、持久化时序、芯片自检库和 MPU 另按各自验证计划实施。

| 软件子条件及实测 | VectorCAST 用例 |
| --- | --- |
| 空写入标记参数被拒绝，原状态保持 | [`CONFIG_REV_BEGIN_NULL`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-read-fault-20261125-r1/native/full-report.html#TestCase_404_CONFIG_REV_BEGIN_NULL>) |
| 普通偶数开启事务，产生奇数标记并撤销激活 | [`CONFIG_REV_BEGIN_NORMAL`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-read-fault-20261125-r1/native/full-report.html#TestCase_405_CONFIG_REV_BEGIN_NORMAL>) |
| 已耗尽时拒绝写入并清暂存、激活标志 | [`CONFIG_REV_BEGIN_EXHAUSTED`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-read-fault-20261125-r1/native/full-report.html#TestCase_406_CONFIG_REV_BEGIN_EXHAUSTED>) |
| 写入期间再次开启会拒绝并关闭镜像 | [`CONFIG_REV_BEGIN_ODD`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-read-fault-20261125-r1/native/full-report.html#TestCase_407_CONFIG_REV_BEGIN_ODD>) |
| 最后可开启修订号仍能开始写入 | [`CONFIG_REV_BEGIN_LAST_VALID`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-read-fault-20261125-r1/native/full-report.html#TestCase_408_CONFIG_REV_BEGIN_LAST_VALID>) |
| 到达首个不可开启修订号，拒绝且不回绕 | [`CONFIG_REV_BEGIN_FIRST_EXHAUSTED`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-read-fault-20261125-r1/native/full-report.html#TestCase_409_CONFIG_REV_BEGIN_FIRST_EXHAUSTED>) |
| 相同奇数标记正常提交成偶数 | [`CONFIG_REV_END_VALID`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-read-fault-20261125-r1/native/full-report.html#TestCase_410_CONFIG_REV_END_VALID>) |
| 耗尽后拒绝提交并关闭镜像 | [`CONFIG_REV_END_EXHAUSTED`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-read-fault-20261125-r1/native/full-report.html#TestCase_411_CONFIG_REV_END_EXHAUSTED>) |
| 提交标记和当前修订号不匹配时拒绝 | [`CONFIG_REV_END_MISMATCH`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-read-fault-20261125-r1/native/full-report.html#TestCase_412_CONFIG_REV_END_MISMATCH>) |
| 拒绝偶数提交标记 | [`CONFIG_REV_END_EVEN`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-read-fault-20261125-r1/native/full-report.html#TestCase_413_CONFIG_REV_END_EVEN>) |
| 最后可提交的奇数修订号正常完成 | [`CONFIG_REV_END_LAST_NORMAL`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-read-fault-20261125-r1/native/full-report.html#TestCase_414_CONFIG_REV_END_LAST_NORMAL>) |
| 拒绝保留终点，修订号不回绕 | [`CONFIG_REV_END_RESERVED`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-read-fault-20261125-r1/native/full-report.html#TestCase_415_CONFIG_REV_END_RESERVED>) |
| 读取时已耗尽，报来源状态错误并清零输出字段 | [`CONFIG_REV_CAPTURE_EXHAUSTED`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-read-fault-20261125-r1/native/full-report.html#TestCase_416_CONFIG_REV_CAPTURE_EXHAUSTED>) |
| 读取时处于奇数写入态，报参数变化并清零输出字段 | [`CONFIG_REV_CAPTURE_ODD`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-read-fault-20261125-r1/native/full-report.html#TestCase_417_CONFIG_REV_CAPTURE_ODD>) |
| 奇数与耗尽同时出现，优先报告耗尽 | [`CONFIG_REV_CAPTURE_ODD_EXHAUSTION_PRECEDENCE`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-read-fault-20261125-r1/native/full-report.html#TestCase_418_CONFIG_REV_CAPTURE_ODD_EXHAUSTION_PRECEDENCE>) |
| 偶数但未激活，报参数未提交并清零输出字段 | [`CONFIG_REV_CAPTURE_EVEN_INACTIVE`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-read-fault-20261125-r1/native/full-report.html#TestCase_419_CONFIG_REV_CAPTURE_EVEN_INACTIVE>) |
| 无写入干扰时返回有效的第 7 代快照 | [`CONFIG_FAULT_CONTROL`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-read-fault-20261125-r1/native/full-report.html#TestCase_420_CONFIG_FAULT_CONTROL>) |
| 真实构造后撤销，清空两份输出，后续仍不可读 | [`CONFIG_FAULT_INVALIDATE_AFTER_BUILD`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-read-fault-20261125-r1/native/full-report.html#TestCase_421_CONFIG_FAULT_INVALIDATE_AFTER_BUILD>) |
| 真实构造后用第 8 代替换，拒绝旧输出，随后只读到第 8 代 | [`CONFIG_FAULT_REPLACE_AFTER_BUILD`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-read-fault-20261125-r1/native/full-report.html#TestCase_422_CONFIG_FAULT_REPLACE_AFTER_BUILD>) |
| 构造后写侧耗尽且修订号未变，清零并报告来源状态错误 | [`CONFIG_FAULT_EXHAUST_AFTER_BUILD`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-read-fault-20261125-r1/native/full-report.html#TestCase_423_CONFIG_FAULT_EXHAUST_AFTER_BUILD>) |
| 配置范围错误对照，返回范围错误并清零 | [`CONFIG_FAULT_RANGE_CONTROL`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-read-fault-20261125-r1/native/full-report.html#TestCase_424_CONFIG_FAULT_RANGE_CONTROL>) |
| 构造已判定范围错误时发生撤销，优先报参数变化并清零 | [`CONFIG_FAULT_RANGE_AND_INVALIDATION`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-read-fault-20261125-r1/native/full-report.html#TestCase_425_CONFIG_FAULT_RANGE_AND_INVALIDATION>) |

[实际加载定义](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-read-fault-20261125-r1/native/loaded.tst>) · [合并回归逐例核对](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-merged-20261125-r1/config-source-merged-readback.json>) · [捕获隔离逐例与链接核对](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-read-fault-20261125-r1/config-source-read-fault-readback.json>).


## 2026-11-25 补充证据：配置来源写入入口及捕获交错

以下关联 SWSR-DSM-045 的参数完整性子条件。VectorCAST 夹具以受控状态测试写入入口，并通过两处探针确定性插入状态变化。目标板运行中的抢占、时间和硬件自检仍按各自计划验证。

| 实测子条件 | 原生用例 |
| --- | --- |
| 暂存入口检测到奇数表示另一段写入正在进行，拒绝写入，清标志并保留第 77 代 | [`CONFIG_WRITE_STAGE_ODD`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-probes-20261125-r1/native/full-report.html#TestCase_426_CONFIG_WRITE_STAGE_ODD>) |
| 暂存入口检测到耗尽已经锁存，拒绝写入，清标志并保留第 77 代 | [`CONFIG_WRITE_STAGE_LATCHED`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-probes-20261125-r1/native/full-report.html#TestCase_427_CONFIG_WRITE_STAGE_LATCHED>) |
| 暂存入口检测到到达首个不可开启的偶数修订号，拒绝写入，清标志并保留第 77 代 | [`CONFIG_WRITE_STAGE_FIRST_UNUSABLE`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-probes-20261125-r1/native/full-report.html#TestCase_428_CONFIG_WRITE_STAGE_FIRST_UNUSABLE>) |
| 暂存入口检测到修订号为保留终点，拒绝写入，清标志并保留第 77 代 | [`CONFIG_WRITE_STAGE_RESERVED`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-probes-20261125-r1/native/full-report.html#TestCase_429_CONFIG_WRITE_STAGE_RESERVED>) |
| 激活入口检测到奇数表示另一段写入正在进行，拒绝写入，清标志并保留第 77 代 | [`CONFIG_WRITE_ACTIVATE_ODD`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-probes-20261125-r1/native/full-report.html#TestCase_430_CONFIG_WRITE_ACTIVATE_ODD>) |
| 激活入口检测到耗尽已经锁存，拒绝写入，清标志并保留第 77 代 | [`CONFIG_WRITE_ACTIVATE_LATCHED`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-probes-20261125-r1/native/full-report.html#TestCase_431_CONFIG_WRITE_ACTIVATE_LATCHED>) |
| 激活入口检测到到达首个不可开启的偶数修订号，拒绝写入，清标志并保留第 77 代 | [`CONFIG_WRITE_ACTIVATE_FIRST_UNUSABLE`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-probes-20261125-r1/native/full-report.html#TestCase_432_CONFIG_WRITE_ACTIVATE_FIRST_UNUSABLE>) |
| 激活入口检测到修订号为保留终点，拒绝写入，清标志并保留第 77 代 | [`CONFIG_WRITE_ACTIVATE_RESERVED`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-probes-20261125-r1/native/full-report.html#TestCase_433_CONFIG_WRITE_ACTIVATE_RESERVED>) |
| 无中断时读取第 7 代并调用真实构造 | [`CONFIG_PROBE_CONTROL`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-probes-20261125-r1/native/full-report.html#TestCase_434_CONFIG_PROBE_CONTROL>) |
| 复制后撤销，拒绝旧值，两份输出清零且不进入构造 | [`CONFIG_PROBE_IMAGE_REVOKED_AFTER_COPY`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-probes-20261125-r1/native/full-report.html#TestCase_435_CONFIG_PROBE_IMAGE_REVOKED_AFTER_COPY>) |
| 仅激活标志丢失而修订号保持时，拒绝并清零 | [`CONFIG_PROBE_ACTIVE_FLAG_LOST_AFTER_COPY`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-probes-20261125-r1/native/full-report.html#TestCase_436_CONFIG_PROBE_ACTIVE_FLAG_LOST_AFTER_COPY>) |
| 复制后写入耗尽，优先报告来源状态错误，两份输出清零 | [`CONFIG_PROBE_WRITER_EXHAUSTS_AFTER_COPY`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-probes-20261125-r1/native/full-report.html#TestCase_437_CONFIG_PROBE_WRITER_EXHAUSTS_AFTER_COPY>) |
| 激活写事务结束前遭遇重入，拒绝激活，后续读取报告来源状态错误 | [`CONFIG_PROBE_REENTRY_DURING_ACTIVATE`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-probes-20261125-r1/native/full-report.html#TestCase_438_CONFIG_PROBE_REENTRY_DURING_ACTIVATE>) |

[写入拒绝逐例核对](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-writer-guards-20261125-r1/writer-guards-readback.json>) · [捕获交错和探针位置](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-probes-20261125-r1/config-source-probe-readback.json>)


## 2026-11-25 补充证据：配置捕获的末三项条件

以下关联 SWSR-DSM-045 的现有参数完整性子条件。VectorCAST 探针按固定检查点注入变化，目标板上的抢占和提交耗时按实际配置取证。

| 软件子条件及实测 | 原生用例 |
| --- | --- |
| 无状态变化时读取第 7 代，两份输出有效 | [`CONFIG_FINAL_CONTROL`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-final-probes-20261125-r1/native/full-report.html#TestCase_439_CONFIG_FINAL_CONTROL>) |
| 初读修订号后发生撤销，复查报告参数变化并清空两份输出 | [`CONFIG_FINAL_REVOKE_BETWEEN_EARLY_READS`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-final-probes-20261125-r1/native/full-report.html#TestCase_440_CONFIG_FINAL_REVOKE_BETWEEN_EARLY_READS>) |
| 初读修订号后发生写入耗尽，优先报告来源状态错误，两份输出清零 | [`CONFIG_FINAL_EXHAUST_BETWEEN_EARLY_READS`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-final-probes-20261125-r1/native/full-report.html#TestCase_441_CONFIG_FINAL_EXHAUST_BETWEEN_EARLY_READS>) |
| 构造完成后单独改变激活标志，拒绝旧结果，两份输出清零 | [`CONFIG_FINAL_ACTIVE_FLAG_LOST_AFTER_BUILD`](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-final-probes-20261125-r1/native/full-report.html#TestCase_442_CONFIG_FINAL_ACTIVE_FLAG_LOST_AFTER_BUILD>) |

[原始结果、检查点和调用顺序](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-source-final-probes-20261125-r1/config-source-final-readback.json>)

## 2026-11-25 结果门状态一致性与期限子条件补充

| 需求 | CPU2 主机候选验证子条件 | VectorCAST 用例 |
| --- | --- | --- |
| SWSR-DSM-047 | 终止关闭态正常封印可复核，出现可见内容即拒绝，即使重算了校验码 | [终止对照](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-public-validation-20261125-r1/native-r2/full-report.html#TestCase_88_GATE_PUBLIC_ISVALID_TERMINAL_VALID>) · [终止态可见内容](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-public-validation-20261125-r1/native-r2/full-report.html#TestCase_92_GATE_PUBLIC_ISVALID_TERMINAL_VISIBLE_CONTENT>) |
| SWSR-DSM-047 | 待处理状态未准备内容时有效，提前出现准备字段时拒绝 | [待处理对照](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-public-validation-20261125-r1/native-r2/full-report.html#TestCase_102_GATE_PUBLIC_ISVALID_PENDING_VALID>) · [非零准备字段](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-public-validation-20261125-r1/native-r2/full-report.html#TestCase_105_GATE_PUBLIC_ISVALID_PENDING_NONEMPTY_PREPARED>) |
| SWSR-DSM-047 | 更新中状态校验待处理绑定，CRC 反码错误时拒绝 | [更新中对照](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-public-validation-20261125-r1/native-r2/full-report.html#TestCase_106_GATE_PUBLIC_ISVALID_UPDATING_VALID>) · [待处理反码失配](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-public-validation-20261125-r1/native-r2/full-report.html#TestCase_109_GATE_PUBLIC_ISVALID_UPDATING_INVALID_PENDING_SEAL>) |
| SWSR-DSM-047 | 内部期限检查在动作时刻达到读取期限时拒绝，读取期限恰等于稳定消费期限或适用的停止后输入期限时允许 | [到达读取期限](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-public-validation-20261125-r1/native-r2/full-report.html#TestCase_124_GATE_PUBLIC_DEADLINESAREVALID_AT_READ>) · [读取期限等于稳定期限](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-public-validation-20261125-r1/native-r2/full-report.html#TestCase_127_GATE_PUBLIC_DEADLINESAREVALID_READ_AT_CONSUME>) · [读取期限等于停止后期限](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-public-validation-20261125-r1/native-r2/full-report.html#TestCase_128_GATE_PUBLIC_DEADLINESAREVALID_READ_AT_POST>) |

[逐例输入、原始结果与覆盖核对](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-public-validation-20261125-r1/result-gate-public-validation-readback.json>)。公开读取联测、正式发布的唯一写者和实物时序继续按实施计划验证。

## 2026-11-25 结果读取与稳定内容上下文子条件补充

| 需求 | 上下文 | CPU2 主机候选公开读取 | CPU2 主机候选开门 |
| --- | --- | --- | --- |
| SWSR-DSM-047 | 全部匹配 | [正常读取](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-reader-20261125-r1/native/full-report.html#TestCase_131_GATE_READER_READ_MATCH>) | [成功打开](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-reader-20261125-r1/native/full-report.html#TestCase_137_GATE_READER_OPEN_MATCH>) |
| SWSR-DSM-047 | 开机标识失配 | [拒绝读取](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-reader-20261125-r1/native/full-report.html#TestCase_132_GATE_READER_READ_BOOT_ID>) | [稳定内容失配，故障关闭](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-reader-20261125-r1/native/full-report.html#TestCase_138_GATE_READER_OPEN_BOOT_ID>) |
| SWSR-DSM-047 | 会话标识失配 | [拒绝读取](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-reader-20261125-r1/native/full-report.html#TestCase_133_GATE_READER_READ_SESSION_ID>) | [稳定内容失配，故障关闭](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-reader-20261125-r1/native/full-report.html#TestCase_139_GATE_READER_OPEN_SESSION_ID>) |
| SWSR-DSM-047 | 时域失配 | [拒绝读取](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-reader-20261125-r1/native/full-report.html#TestCase_134_GATE_READER_READ_TIME_DOMAIN>) | [稳定内容失配，故障关闭](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-reader-20261125-r1/native/full-report.html#TestCase_140_GATE_READER_OPEN_TIME_DOMAIN>) |
| SWSR-DSM-047 | 配置代次失配 | [拒绝读取](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-reader-20261125-r1/native/full-report.html#TestCase_135_GATE_READER_READ_CONFIG_GENERATION>) | [稳定内容失配，故障关闭](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-reader-20261125-r1/native/full-report.html#TestCase_141_GATE_READER_OPEN_CONFIG_GENERATION>) |
| SWSR-DSM-047 | 配置 CRC 失配 | [拒绝读取](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-reader-20261125-r1/native/full-report.html#TestCase_136_GATE_READER_READ_CONFIG_CRC>) | [配置校验拒绝，故障关闭](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-reader-20261125-r1/native/full-report.html#TestCase_142_GATE_READER_OPEN_CONFIG_CRC>) |

[逐例输入与原始结果](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-reader-20261125-r1/result-gate-reader-readback.json>)。真实并发发布、正式唯一写者与设备时序继续按实施计划验证。

## 2026-11-25 结果门状态转换子条件补充

| 需求 | CPU2 主机候选转换及预期 | VectorCAST 用例 |
| --- | --- | --- |
| SWSR-DSM-047 | 同会话重复关闭，门代次、样本历史和发布序号保持 | [CLOSE_SAME](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-transitions-20261125-r1/native-r2/full-report.html#TestCase_143_GATE_TRANSITION_CLOSE_SAME>) |
| SWSR-DSM-047 | 切换到新会话时，门代次推进，样本历史清零且保留发布序号 | [CLOSE_NEW_SESSION](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-transitions-20261125-r1/native-r2/full-report.html#TestCase_144_GATE_TRANSITION_CLOSE_NEW_SESSION>) |
| SWSR-DSM-047 | 正常偶数序号高于历史值时允许开启 | [OPEN_HIGHER_SEQUENCE](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-transitions-20261125-r1/native-r2/full-report.html#TestCase_145_GATE_TRANSITION_OPEN_HIGHER_SEQUENCE>) |
| SWSR-DSM-047 | 正常偶数序号等于历史值时拒绝并故障关闭 | [OPEN_EQUAL_SEQUENCE](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-transitions-20261125-r1/native-r2/full-report.html#TestCase_146_GATE_TRANSITION_OPEN_EQUAL_SEQUENCE>) |
| SWSR-DSM-047 | 正常偶数序号低于历史值时拒绝并故障关闭 | [OPEN_LOWER_SEQUENCE](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-transitions-20261125-r1/native-r2/full-report.html#TestCase_147_GATE_TRANSITION_OPEN_LOWER_SEQUENCE>) |
| SWSR-DSM-047 | 重开时稳定内容与门代次失配，拒绝并故障关闭 | [OPEN_EPOCH_MISMATCH](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-transitions-20261125-r1/native-r2/full-report.html#TestCase_148_GATE_TRANSITION_OPEN_EPOCH_MISMATCH>) |
| SWSR-DSM-047 | 待处理样本、CRC 和门代次配对后进入更新中 | [PENDING_MATCH](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-transitions-20261125-r1/native-r2/full-report.html#TestCase_149_GATE_TRANSITION_PENDING_MATCH>) |
| SWSR-DSM-047 | 待处理样本号失配时拒绝并故障关闭 | [PENDING_SAMPLE_MISMATCH](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-transitions-20261125-r1/native-r2/full-report.html#TestCase_150_GATE_TRANSITION_PENDING_SAMPLE_MISMATCH>) |
| SWSR-DSM-047 | 待处理源输入 CRC 失配时拒绝并故障关闭 | [PENDING_CRC_MISMATCH](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-transitions-20261125-r1/native-r2/full-report.html#TestCase_151_GATE_TRANSITION_PENDING_CRC_MISMATCH>) |
| SWSR-DSM-047 | 待处理门代次与稳定内容失配时拒绝并故障关闭 | [PENDING_EPOCH_MISMATCH](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-transitions-20261125-r1/native-r2/full-report.html#TestCase_152_GATE_TRANSITION_PENDING_EPOCH_MISMATCH>) |

[原始结果、输入与源码约束](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-gate-transitions-20261125-r1/result-gate-transition-readback.json>)。证据适用于主机候选状态转换。真实并发发布及物理设备时序继续按实施计划验证。

## 2026-11-25 载荷发布读取和写入约束补充

| 需求 | CPU2 主机候选子条件 | VectorCAST 用例 |
| --- | --- | --- |
| SWSR-DSM-047 | 正常门观测和上下文配对后读出原样载荷 | [READ_PASS](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-payload-seqlock-guards-20261125-r1/native/full-report.html#TestCase_211_SEQ_PUBLIC_READ_PASS>) |
| SWSR-DSM-047 | 两次观察序号相等但不等于门的发布序号，拒绝并清空输出 | [READ_SEQUENCE_GATE](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-payload-seqlock-guards-20261125-r1/native/full-report.html#TestCase_212_SEQ_PUBLIC_READ_SEQUENCE_GATE>) |
| SWSR-DSM-047 | 当前上下文保留字段非零时拒绝并清空输出 | [READ_BAD_CURRENT_CONTEXT](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-payload-seqlock-guards-20261125-r1/native/full-report.html#TestCase_213_SEQ_PUBLIC_READ_BAD_CURRENT_CONTEXT>) |
| SWSR-DSM-047 | 两份门观测与当前上下文匹配，载荷的上下文失配时拒绝并清空输出 | [READ_PAYLOAD_CONTEXT](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-payload-seqlock-guards-20261125-r1/native/full-report.html#TestCase_214_SEQ_PUBLIC_READ_PAYLOAD_CONTEXT>) |
| SWSR-DSM-047 | 两份门观测代次一致，载荷门代次失配时拒绝并清空输出 | [READ_PAYLOAD_EPOCH](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-payload-seqlock-guards-20261125-r1/native/full-report.html#TestCase_215_SEQ_PUBLIC_READ_PAYLOAD_EPOCH>) |
| SWSR-DSM-047 | 输入内容与载荷元数据一致时，写出有效待提交槽 | [WRITE_PASS](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-payload-seqlock-guards-20261125-r1/native/full-report.html#TestCase_216_SEQ_PUBLIC_WRITE_PASS>) |
| SWSR-DSM-047 | 载荷样本号与有效内容失配时拒绝并清空输出槽 | [WRITE_SAMPLE_MISMATCH](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-payload-seqlock-guards-20261125-r1/native/full-report.html#TestCase_224_SEQ_PUBLIC_WRITE_SAMPLE_MISMATCH>) |
| SWSR-DSM-047 | 载荷组装时刻与有效内容失配时拒绝并清空输出槽 | [WRITE_ASSEMBLY_TIME](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-payload-seqlock-guards-20261125-r1/native/full-report.html#TestCase_225_SEQ_PUBLIC_WRITE_ASSEMBLY_TIME>) |
| SWSR-DSM-047 | 拒绝等待提交但元数据已损坏的槽 | [SLOT_CORRUPT_READY](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-payload-seqlock-guards-20261125-r1/native/full-report.html#TestCase_227_SEQ_PUBLIC_SLOT_CORRUPT_READY>) |
| SWSR-DSM-047 | 拒绝序号为奇数的提交槽 | [SLOT_COMMITTED_ODD](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-payload-seqlock-guards-20261125-r1/native/full-report.html#TestCase_228_SEQ_PUBLIC_SLOT_COMMITTED_ODD>) |

[完整新增用例与逐项结果](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-payload-seqlock-guards-20261125-r1/payload-seqlock-guard-readback.json>)。目标端并发与内存访问顺序继续按实施计划验证。

## 2026-11-25 结果快照组合读取与叠加故障补充

| 需求 | CPU2 主机候选子条件 | VectorCAST 用例 |
| --- | --- | --- |
| SWSR-DSM-047 | 两个读取器及提交时刻配对通过后输出原样载荷 | [PASS](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-snapshot-linked-mcdc-20261125-r1/native/full-report.html#TestCase_1_SNAPLINK_PASS>) |
| SWSR-DSM-047 | 正常情况下支持向输入的快照成员同址输出 | [PASS_INPLACE](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-snapshot-linked-mcdc-20261125-r1/native/full-report.html#TestCase_11_SNAPLINK_PASS_INPLACE>) |
| SWSR-DSM-047 | 有效故障关闭门阻止读取并清零同址输出 | [TRIP_GATE_AFTER](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-snapshot-linked-mcdc-20261125-r1/native/full-report.html#TestCase_3_SNAPLINK_TRIP_GATE_AFTER>) |
| SWSR-DSM-047 | 终止门返回终止状态并清零同址输出 | [TERMINAL_GATE_AFTER](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-snapshot-linked-mcdc-20261125-r1/native/full-report.html#TestCase_4_SNAPLINK_TERMINAL_GATE_AFTER>) |
| SWSR-DSM-047 | 仅后置门封印损坏，返回门校验拒绝 | [BAD_AFTER_GATE_CRC](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-snapshot-linked-mcdc-20261125-r1/native/full-report.html#TestCase_6_SNAPLINK_BAD_AFTER_GATE_CRC>) |
| SWSR-DSM-047 | 仅前置门封印损坏，返回门校验拒绝 | [BAD_BEFORE_GATE_CRC](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-snapshot-linked-mcdc-20261125-r1/native/full-report.html#TestCase_13_SNAPLINK_BAD_BEFORE_GATE_CRC>) |
| SWSR-DSM-047 | 两个读取器的提交时刻绑定不一致时返回内容失配 | [CROSS_COMMIT_TIME](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-snapshot-linked-mcdc-20261125-r1/native/full-report.html#TestCase_7_SNAPLINK_CROSS_COMMIT_TIME>) |
| SWSR-DSM-047 | 门封印异常与提交时刻失配叠加时，先报告门校验拒绝 | [GATE_WINS_OVER_CROSS_TIME](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-snapshot-linked-mcdc-20261125-r1/native/full-report.html#TestCase_8_SNAPLINK_GATE_WINS_OVER_CROSS_TIME>) |
| SWSR-DSM-047 | 读取保留字段异常与内容损坏叠加时，先拒绝读取观测 | [RESERVED_WINS_OVER_BAD_CONTENT](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-snapshot-linked-mcdc-20261125-r1/native/full-report.html#TestCase_9_SNAPLINK_RESERVED_WINS_OVER_BAD_CONTENT>) |
| SWSR-DSM-047 | 终止序号与内容损坏叠加时，先返回终止 | [TERMINAL_WINS_OVER_BAD_CONTENT](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-snapshot-linked-mcdc-20261125-r1/native/full-report.html#TestCase_10_SNAPLINK_TERMINAL_WINS_OVER_BAD_CONTENT>) |

[全部原生比较及真实依赖调用核对](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-snapshot-linked-mcdc-20261125-r1/snapshot-linked-readback.json>)。真实并发发布和生产读接口继续按实施计划验证。

## 2026-11-25 模拟量参与和结果绑定组合子条件补充

| 需求 | CPU2 主机候选子条件 | AO 不参与 | AO 参与 |
| --- | --- | --- | --- |
| SWSR-DSM-025 | 同会话结果与坐标匹配时生成过程输出目标 | [用例](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-binding-linked-mcdc-20261125-r1/native/full-report.html#TestCase_1_BIND_AO_OFF_PASS>) | [用例](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-binding-linked-mcdc-20261125-r1/native/full-report.html#TestCase_19_BIND_AO_ON_PASS>) |
| SWSR-DSM-047 | 报警历史的会话标识与快照不一致时拒绝 | [用例](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-binding-linked-mcdc-20261125-r1/native/full-report.html#TestCase_3_BIND_AO_OFF_HISTORY_SESSION>) | [用例](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-binding-linked-mcdc-20261125-r1/native/full-report.html#TestCase_21_BIND_AO_ON_HISTORY_SESSION>) |
| SWSR-DSM-047 | 已到期快照与旧历史同时出现时保留快照错误 | [用例](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-binding-linked-mcdc-20261125-r1/native/full-report.html#TestCase_7_BIND_AO_OFF_EXPIRED_AND_OLD_HISTORY>) | [用例](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-binding-linked-mcdc-20261125-r1/native/full-report.html#TestCase_25_BIND_AO_ON_EXPIRED_AND_OLD_HISTORY>) |
| SWSR-DSM-047 | 门封印和量纲同时异常时保留门校验明细 | [用例](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-binding-linked-mcdc-20261125-r1/native/full-report.html#TestCase_8_BIND_AO_OFF_BAD_GATE_AND_UNIT>) | [用例](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-binding-linked-mcdc-20261125-r1/native/full-report.html#TestCase_26_BIND_AO_ON_BAD_GATE_AND_UNIT>) |
| SWSR-DSM-047 | 会话身份错误和门封印错误同时出现时先拒绝会话 | [用例](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-binding-linked-mcdc-20261125-r1/native/full-report.html#TestCase_11_BIND_AO_OFF_BAD_SESSION_AND_GATE>) | [用例](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-binding-linked-mcdc-20261125-r1/native/full-report.html#TestCase_29_BIND_AO_ON_BAD_SESSION_AND_GATE>) |
| SWSR-DSM-025 | 量纲和继电器错误同时出现时保留坐标窄化明细 | [用例](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-binding-linked-mcdc-20261125-r1/native/full-report.html#TestCase_13_BIND_AO_OFF_BAD_UNIT_AND_RELAY>) | [用例](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-binding-linked-mcdc-20261125-r1/native/full-report.html#TestCase_31_BIND_AO_ON_BAD_UNIT_AND_RELAY>) |
| SWSR-DSM-025 | 第四路非法历史保留通道号并清零独立输出 | [用例](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-binding-linked-mcdc-20261125-r1/native/full-report.html#TestCase_14_BIND_AO_OFF_BAD_RELAY_FOUR>) | [用例](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-binding-linked-mcdc-20261125-r1/native/full-report.html#TestCase_32_BIND_AO_ON_BAD_RELAY_FOUR>) |
| SWSR-DSM-025 | 参与配置对非零修正与阻尼报告策略待定 | [用例](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-binding-linked-mcdc-20261125-r1/native/full-report.html#TestCase_15_BIND_AO_OFF_AO_POLICY>) | [用例](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-binding-linked-mcdc-20261125-r1/native/full-report.html#TestCase_33_BIND_AO_ON_AO_POLICY>) |
| SWSR-DSM-025 | 两种配置均先拒绝第四路非法历史 | [用例](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-binding-linked-mcdc-20261125-r1/native/full-report.html#TestCase_16_BIND_AO_OFF_AO_POLICY_AND_RELAY>) | [用例](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-binding-linked-mcdc-20261125-r1/native/full-report.html#TestCase_34_BIND_AO_ON_AO_POLICY_AND_RELAY>) |
| SWSR-DSM-047 | 输入输出同址时拒绝且保留全部原字节 | [用例](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-binding-linked-mcdc-20261125-r1/native/full-report.html#TestCase_18_BIND_AO_OFF_OVERLAP>) | [用例](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-binding-linked-mcdc-20261125-r1/native/full-report.html#TestCase_36_BIND_AO_ON_OVERLAP>) |

[全部 36 条比较、单元覆盖和实际依赖调用](<D:/CUBE/VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-binding-linked-mcdc-20261125-r1/output-binding-linked-readback.json>)。实际电流、GPIO、触点及正式策略由原实施计划继续验证。

## 2026-11-26 运行核运动回执与首次故障锁存双配置补证

普通版与工程版各执行相同的 9 条用例和 57 项比较。下表关联运动事实校验和软件内部故障响应；首次故障原因、内部结果撤销及 TRIP 请求均按用例对应。目标板实际停机、输出、端到端时限和独立需求复核仍按原计划办理。

| 需求 | CPU2 主机子条件 | 普通版用例 | 工程版用例 |
| --- | --- | --- | --- |
| SWSR-DSM-053 | 内部回执检查的非运动动作路径 | [RT_BASIS_NONMOTION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-private-basis-20261126-r1/native-r2/full-report.html#TestCase_447_RT_BASIS_NONMOTION>) | [RT_BASIS_NONMOTION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-private-basis-engineering-20261126-r1/native/full-report.html#TestCase_468_RT_BASIS_NONMOTION>) |
| SWSR-DSM-022 | 停止回执方向为停止且速度为零，接纳 | [RT_BASIS_STOP_MATCH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-private-basis-20261126-r1/native-r2/full-report.html#TestCase_448_RT_BASIS_STOP_MATCH>) | [RT_BASIS_STOP_MATCH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-private-basis-engineering-20261126-r1/native/full-report.html#TestCase_469_RT_BASIS_STOP_MATCH>) |
| SWSR-DSM-022 | 停止回执速度非零，拒绝 | [RT_BASIS_STOP_WITH_SPEED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-private-basis-20261126-r1/native-r2/full-report.html#TestCase_449_RT_BASIS_STOP_WITH_SPEED>) | [RT_BASIS_STOP_WITH_SPEED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-private-basis-engineering-20261126-r1/native/full-report.html#TestCase_470_RT_BASIS_STOP_WITH_SPEED>) |
| SWSR-DSM-022 | 运动回执方向和速度与待决动作一致，接纳 | [RT_BASIS_MOVE_MATCH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-private-basis-20261126-r1/native-r2/full-report.html#TestCase_450_RT_BASIS_MOVE_MATCH>) | [RT_BASIS_MOVE_MATCH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-private-basis-engineering-20261126-r1/native/full-report.html#TestCase_471_RT_BASIS_MOVE_MATCH>) |
| SWSR-DSM-022 | 运动回执与待决速度不一致，拒绝 | [RT_BASIS_MOVE_MISMATCH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-private-basis-20261126-r1/native-r2/full-report.html#TestCase_451_RT_BASIS_MOVE_MISMATCH>) | [RT_BASIS_MOVE_MISMATCH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-private-basis-engineering-20261126-r1/native/full-report.html#TestCase_472_RT_BASIS_MOVE_MISMATCH>) |
| SWSR-DSM-022 | 回执采集与动作施加时刻相同，拒绝 | [RT_BASIS_CAPTURE_EQUALS_APPLY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-private-basis-20261126-r1/native-r2/full-report.html#TestCase_452_RT_BASIS_CAPTURE_EQUALS_APPLY>) | [RT_BASIS_CAPTURE_EQUALS_APPLY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-private-basis-engineering-20261126-r1/native/full-report.html#TestCase_473_RT_BASIS_CAPTURE_EQUALS_APPLY>) |
| SWSR-DSM-024、053 | 已有故障原因时保留首次原因并输出 TRIP | [RT_BASIS_RETAIN_FIRST_FAULT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-private-basis-20261126-r1/native-r2/full-report.html#TestCase_453_RT_BASIS_RETAIN_FIRST_FAULT>) | [RT_BASIS_RETAIN_FIRST_FAULT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-private-basis-engineering-20261126-r1/native/full-report.html#TestCase_474_RT_BASIS_RETAIN_FIRST_FAULT>) |
| SWSR-DSM-024、053 | 内部锁定状态缺少原因时补记当前故障并输出 TRIP | [RT_BASIS_BACKFILL_FIRST_FAULT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-private-basis-20261126-r1/native-r2/full-report.html#TestCase_454_RT_BASIS_BACKFILL_FIRST_FAULT>) | [RT_BASIS_BACKFILL_FIRST_FAULT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-private-basis-engineering-20261126-r1/native/full-report.html#TestCase_475_RT_BASIS_BACKFILL_FIRST_FAULT>) |
| SWSR-DSM-024、053 | 空闲进入故障锁定并撤销内部结果，输出 TRIP | [RT_BASIS_ENTER_FAULT_FROM_IDLE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-private-basis-20261126-r1/native-r2/full-report.html#TestCase_455_RT_BASIS_ENTER_FAULT_FROM_IDLE>) | [RT_BASIS_ENTER_FAULT_FROM_IDLE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-private-basis-engineering-20261126-r1/native/full-report.html#TestCase_476_RT_BASIS_ENTER_FAULT_FROM_IDLE>) |

[双配置原始结果与新增 MC/DC 点核对](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-private-basis-engineering-20261126-r1/readback.json>)。

## 2026-11-26 SWSR-DSM-054 静态分析过程证据补充

关联已导出的 CPU2 DEBUG / Initial 分析，报告时刻为 2026 年 11 月 25 日 15:26:02。151 个 C 单元的 QAC、M3CM 运行记录与普通固件 C 编译清单一致，包含 113 个自编 C 文件。复杂度原始数据覆盖 1,900 个自编 C 函数。逐文件、逐函数记录及配置指纹见复核材料。

两处数据流限制仍待处置：system_parameter.c 的 2752 和 safety_motion_protection.c 的 2755。工程版的 17 个专有 C、共有文件的工程分支及工程专有头文件仍需适用配置的分析证据。结合送审源码身份、复杂度准则、规则偏离和独立代码审查记录复核 SWSR-DSM-054。

- [静态分析导出复核](<../../../outputs/cpu2-qac-export-reconciliation-20261126-r1/复核说明.md>) · [组件、规则及复杂度记录](<../../../outputs/cpu2-qac-export-reconciliation-20261126-r1/readback.json>)

## 2026-11-26 普通版运行核回执分派与溢出保护

| 需求 | 主机验证子条件 | VectorCAST 原生用例 |
| --- | --- | --- |
| SWSR-DSM-053 | 匹配的普通停流回执清除待决动作和时限，不发出新动作 | [RT_ACK_ORDINARY_STOP](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-basis-20261126-r1/native/full-report.html#TestCase_456_RT_ACK_ORDINARY_STOP>) |
| SWSR-DSM-024、053 | 普通完成分派收到 TRIP 或未知动作，锁故障、撤销内部结果并输出保留编号 TRIP | [RT_ACK_TRIP_IN_ORDINARY_DISPATCH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-basis-20261126-r1/native/full-report.html#TestCase_457_RT_ACK_TRIP_IN_ORDINARY_DISPATCH>)、[RT_ACK_UNKNOWN_IN_ORDINARY_DISPATCH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-basis-20261126-r1/native/full-report.html#TestCase_458_RT_ACK_UNKNOWN_IN_ORDINARY_DISPATCH>) |
| SWSR-DSM-024、053 | 无可表示的 TRIP 重试期限时，仅接纳匹配的成功完成回执 | [RT_ACK_OVERFLOW_COMPLETE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-basis-20261126-r1/native/full-report.html#TestCase_459_RT_ACK_OVERFLOW_COMPLETE>) |
| SWSR-DSM-024、053 | 对照依次改变锁定状态、待决动作、截止标记或事件类型，四项均拒绝 | [RT_ACK_OVERFLOW_REJECT_STATE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-basis-20261126-r1/native/full-report.html#TestCase_460_RT_ACK_OVERFLOW_REJECT_STATE>)、[RT_ACK_OVERFLOW_REJECT_PENDING](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-basis-20261126-r1/native/full-report.html#TestCase_461_RT_ACK_OVERFLOW_REJECT_PENDING>)、[RT_ACK_OVERFLOW_REJECT_DEADLINE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-basis-20261126-r1/native/full-report.html#TestCase_462_RT_ACK_OVERFLOW_REJECT_DEADLINE>)、[RT_ACK_OVERFLOW_REJECT_EVENT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-basis-20261126-r1/native/full-report.html#TestCase_463_RT_ACK_OVERFLOW_REJECT_EVENT>) |
| SWSR-DSM-024、053 | 对照依次改变完成编号、回执动作或端口状态，三项均拒绝 | [RT_ACK_OVERFLOW_REJECT_ID](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-basis-20261126-r1/native/full-report.html#TestCase_464_RT_ACK_OVERFLOW_REJECT_ID>)、[RT_ACK_OVERFLOW_REJECT_TYPE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-basis-20261126-r1/native/full-report.html#TestCase_465_RT_ACK_OVERFLOW_REJECT_TYPE>)、[RT_ACK_OVERFLOW_REJECT_PORT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-basis-20261126-r1/native/full-report.html#TestCase_466_RT_ACK_OVERFLOW_REJECT_PORT>) |

直接调用两个私有函数观察软件回执判定和 TRIP 请求。公开入口可达性、实体停机及端到端响应时间继续按原验证计划记录。[逐例实测及原生条件对](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-basis-20261126-r1/readback.json>)。

## 2026-11-26 运行核回执分派与溢出保护双配置追溯

下表给出同一组 11 条内部边界用例在普通版和工程版的入口。两套各 48 项比较逐项一致。

| 需求 | 主机验证子条件 | 普通版原生用例 | 工程版原生用例 |
| --- | --- | --- | --- |
| SWSR-DSM-053 | 合法停流回执清除待决动作和时限 | [RT_ACK_ORDINARY_STOP](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-basis-20261126-r1/native/full-report.html#TestCase_456_RT_ACK_ORDINARY_STOP>) | [RT_ACK_ORDINARY_STOP](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-engineering-20261126-r1/native/full-report.html#TestCase_477_RT_ACK_ORDINARY_STOP>) |
| SWSR-DSM-024、053 | 普通完成分派遇到 TRIP 或未知动作时锁故障、撤销内部结果并输出 TRIP | [RT_ACK_TRIP_IN_ORDINARY_DISPATCH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-basis-20261126-r1/native/full-report.html#TestCase_457_RT_ACK_TRIP_IN_ORDINARY_DISPATCH>)、[RT_ACK_UNKNOWN_IN_ORDINARY_DISPATCH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-basis-20261126-r1/native/full-report.html#TestCase_458_RT_ACK_UNKNOWN_IN_ORDINARY_DISPATCH>) | [RT_ACK_TRIP_IN_ORDINARY_DISPATCH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-engineering-20261126-r1/native/full-report.html#TestCase_478_RT_ACK_TRIP_IN_ORDINARY_DISPATCH>)、[RT_ACK_UNKNOWN_IN_ORDINARY_DISPATCH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-engineering-20261126-r1/native/full-report.html#TestCase_479_RT_ACK_UNKNOWN_IN_ORDINARY_DISPATCH>) |
| SWSR-DSM-024、053 | 重试期限溢出时接纳完整匹配的成功回执 | [RT_ACK_OVERFLOW_COMPLETE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-basis-20261126-r1/native/full-report.html#TestCase_459_RT_ACK_OVERFLOW_COMPLETE>) | [RT_ACK_OVERFLOW_COMPLETE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-engineering-20261126-r1/native/full-report.html#TestCase_480_RT_ACK_OVERFLOW_COMPLETE>) |
| SWSR-DSM-024、053 | 运行状态、待决动作、截止标记及事件的单项失配均被拒绝 | [RT_ACK_OVERFLOW_REJECT_STATE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-basis-20261126-r1/native/full-report.html#TestCase_460_RT_ACK_OVERFLOW_REJECT_STATE>)、[RT_ACK_OVERFLOW_REJECT_PENDING](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-basis-20261126-r1/native/full-report.html#TestCase_461_RT_ACK_OVERFLOW_REJECT_PENDING>)、[RT_ACK_OVERFLOW_REJECT_DEADLINE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-basis-20261126-r1/native/full-report.html#TestCase_462_RT_ACK_OVERFLOW_REJECT_DEADLINE>)、[RT_ACK_OVERFLOW_REJECT_EVENT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-basis-20261126-r1/native/full-report.html#TestCase_463_RT_ACK_OVERFLOW_REJECT_EVENT>) | [RT_ACK_OVERFLOW_REJECT_STATE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-engineering-20261126-r1/native/full-report.html#TestCase_481_RT_ACK_OVERFLOW_REJECT_STATE>)、[RT_ACK_OVERFLOW_REJECT_PENDING](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-engineering-20261126-r1/native/full-report.html#TestCase_482_RT_ACK_OVERFLOW_REJECT_PENDING>)、[RT_ACK_OVERFLOW_REJECT_DEADLINE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-engineering-20261126-r1/native/full-report.html#TestCase_483_RT_ACK_OVERFLOW_REJECT_DEADLINE>)、[RT_ACK_OVERFLOW_REJECT_EVENT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-engineering-20261126-r1/native/full-report.html#TestCase_484_RT_ACK_OVERFLOW_REJECT_EVENT>) |
| SWSR-DSM-024、053 | 编号、回执动作及端口状态的单项失配均被拒绝 | [RT_ACK_OVERFLOW_REJECT_ID](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-basis-20261126-r1/native/full-report.html#TestCase_464_RT_ACK_OVERFLOW_REJECT_ID>)、[RT_ACK_OVERFLOW_REJECT_TYPE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-basis-20261126-r1/native/full-report.html#TestCase_465_RT_ACK_OVERFLOW_REJECT_TYPE>)、[RT_ACK_OVERFLOW_REJECT_PORT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-basis-20261126-r1/native/full-report.html#TestCase_466_RT_ACK_OVERFLOW_REJECT_PORT>) | [RT_ACK_OVERFLOW_REJECT_ID](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-engineering-20261126-r1/native/full-report.html#TestCase_485_RT_ACK_OVERFLOW_REJECT_ID>)、[RT_ACK_OVERFLOW_REJECT_TYPE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-engineering-20261126-r1/native/full-report.html#TestCase_486_RT_ACK_OVERFLOW_REJECT_TYPE>)、[RT_ACK_OVERFLOW_REJECT_PORT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-engineering-20261126-r1/native/full-report.html#TestCase_487_RT_ACK_OVERFLOW_REJECT_PORT>) |
| SWSR-DSM-024 | 公开 Tick 在期限溢出后接纳匹配回执，清除待决 TRIP 并保持故障锁定 | [RTRECEIPT25_OVERFLOW_MATCH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-basis-20261126-r1/native/full-report.html#TestCase_219_RTRECEIPT25_OVERFLOW_MATCH>) | [RTRECEIPT25_OVERFLOW_MATCH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-engineering-20261126-r1/native/full-report.html#TestCase_330_RTRECEIPT25_OVERFLOW_MATCH>) |
| SWSR-DSM-024 | 公开 Tick 在错号、错类型、失败或无回执时重发 TRIP 并保留首个故障 | [RTRECEIPT25_OVERFLOW_MISMATCHED_ID](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-basis-20261126-r1/native/full-report.html#TestCase_220_RTRECEIPT25_OVERFLOW_MISMATCHED_ID>)、[RTRECEIPT25_OVERFLOW_MISMATCHED_TYPE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-basis-20261126-r1/native/full-report.html#TestCase_221_RTRECEIPT25_OVERFLOW_MISMATCHED_TYPE>)、[RTRECEIPT25_OVERFLOW_FAILED_PORT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-basis-20261126-r1/native/full-report.html#TestCase_222_RTRECEIPT25_OVERFLOW_FAILED_PORT>)、[RTRECEIPT25_OVERFLOW_NO_RECEIPT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-basis-20261126-r1/native/full-report.html#TestCase_223_RTRECEIPT25_OVERFLOW_NO_RECEIPT>) | [RTRECEIPT25_OVERFLOW_MISMATCHED_ID](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-engineering-20261126-r1/native/full-report.html#TestCase_331_RTRECEIPT25_OVERFLOW_MISMATCHED_ID>)、[RTRECEIPT25_OVERFLOW_MISMATCHED_TYPE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-engineering-20261126-r1/native/full-report.html#TestCase_332_RTRECEIPT25_OVERFLOW_MISMATCHED_TYPE>)、[RTRECEIPT25_OVERFLOW_FAILED_PORT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-engineering-20261126-r1/native/full-report.html#TestCase_329_RTRECEIPT25_OVERFLOW_FAILED_PORT>)、[RTRECEIPT25_OVERFLOW_NO_RECEIPT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-engineering-20261126-r1/native/full-report.html#TestCase_333_RTRECEIPT25_OVERFLOW_NO_RECEIPT>) |

五条公开用例使用真实 SafetyRuntime_Tick 调用和模拟的外部故障及回执。实际设备停机、端口反馈与端到端时限仍按目标板计划验证。[公开入口逐例回读](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-ack-engineering-20261126-r1/public-tick-readback.json>)。

## 2026-11-26 运行核样本屏障、算法拒绝与状态防御

两套主机测试复用相同输入与预期，每套 7 条、91 项比较。下列私有入口直接覆盖对应分派和锁定条件，实际采样与停机时间仍按目标板计划验收。

| 需求 | 主机验证子条件 | 普通版原生用例 | 工程版原生用例 |
| --- | --- | --- | --- |
| SWSR-DSM-041、053 | 计数屏障未设置或样本计数已越过屏障，允许后续定频处理 | [RT_SAMPLE_BARRIER_COUNTER_ABSENT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-sample-boundary-20261126-r1/ordinary/full-report.html#TestCase_467_RT_SAMPLE_BARRIER_COUNTER_ABSENT>)、[RT_SAMPLE_BARRIER_COUNTER_ADVANCES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-sample-boundary-20261126-r1/ordinary/full-report.html#TestCase_468_RT_SAMPLE_BARRIER_COUNTER_ADVANCES>) | [RT_SAMPLE_BARRIER_COUNTER_ABSENT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-sample-boundary-20261126-r1/engineering/full-report.html#TestCase_488_RT_SAMPLE_BARRIER_COUNTER_ABSENT>)、[RT_SAMPLE_BARRIER_COUNTER_ADVANCES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-sample-boundary-20261126-r1/engineering/full-report.html#TestCase_489_RT_SAMPLE_BARRIER_COUNTER_ADVANCES>) |
| SWSR-DSM-024、041 | 样本计数等于屏障，锁定 INVALID_SAMPLE 并请求 TRIP | [RT_SAMPLE_BARRIER_COUNTER_EQUAL](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-sample-boundary-20261126-r1/ordinary/full-report.html#TestCase_469_RT_SAMPLE_BARRIER_COUNTER_EQUAL>) | [RT_SAMPLE_BARRIER_COUNTER_EQUAL](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-sample-boundary-20261126-r1/engineering/full-report.html#TestCase_490_RT_SAMPLE_BARRIER_COUNTER_EQUAL>) |
| SWSR-DSM-024、053 | 真实定频算法拒绝无效配置，运行核锁定 CONTROL_FAILURE 并请求 TRIP | [RT_SAMPLE_ALGORITHM_REJECTS_BAD_CONFIG](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-sample-boundary-20261126-r1/ordinary/full-report.html#TestCase_470_RT_SAMPLE_ALGORITHM_REJECTS_BAD_CONFIG>) | [RT_SAMPLE_ALGORITHM_REJECTS_BAD_CONFIG](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-sample-boundary-20261126-r1/engineering/full-report.html#TestCase_491_RT_SAMPLE_ALGORITHM_REJECTS_BAD_CONFIG>) |
| SWSR-DSM-041、053 | 合法搜索与跟踪样本分别推进稳定计数或发出结果发布请求 | [RT_SAMPLE_SEARCHING_ACCEPTS_SAMPLE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-sample-boundary-20261126-r1/ordinary/full-report.html#TestCase_471_RT_SAMPLE_SEARCHING_ACCEPTS_SAMPLE>)、[RT_SAMPLE_TRACKING_ACCEPTS_SAMPLE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-sample-boundary-20261126-r1/ordinary/full-report.html#TestCase_472_RT_SAMPLE_TRACKING_ACCEPTS_SAMPLE>) | [RT_SAMPLE_SEARCHING_ACCEPTS_SAMPLE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-sample-boundary-20261126-r1/engineering/full-report.html#TestCase_492_RT_SAMPLE_SEARCHING_ACCEPTS_SAMPLE>)、[RT_SAMPLE_TRACKING_ACCEPTS_SAMPLE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-sample-boundary-20261126-r1/engineering/full-report.html#TestCase_493_RT_SAMPLE_TRACKING_ACCEPTS_SAMPLE>) |
| SWSR-DSM-024、053 | 进入状态即使已记录样本，也锁定 INVALID_EVENT 并请求 TRIP | [RT_SAMPLE_ENTERING_REJECTS_SAMPLE_AFTER_OBSERVATION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-sample-boundary-20261126-r1/ordinary/full-report.html#TestCase_473_RT_SAMPLE_ENTERING_REJECTS_SAMPLE_AFTER_OBSERVATION>) | [RT_SAMPLE_ENTERING_REJECTS_SAMPLE_AFTER_OBSERVATION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-sample-boundary-20261126-r1/engineering/full-report.html#TestCase_494_RT_SAMPLE_ENTERING_REJECTS_SAMPLE_AFTER_OBSERVATION>) |

[双配置逐字段实测及剩余覆盖项](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-sample-boundary-20261126-r1/dual-configuration-readback.json>)。

## 2026-11-26 工程版取消动作双编号防御

| 需求 | 实测子条件 | 工程版 VectorCAST 用例 |
| --- | --- | --- |
| SWSR-DSM-022、053 | 仅已提交的 MOVE 转为 STOP，沿用原 MOVE 截止 | [RT_DUAL_CANCEL_SUBMITTED_ONLY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-dual-cancel-20261126-r1/native/full-report.html#TestCase_495_RT_DUAL_CANCEL_SUBMITTED_ONLY>)、[RTENG25_SUBMITTED_MOVE_REUSES_DEADLINE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-dual-cancel-20261126-r1/native/full-report.html#TestCase_443_RTENG25_SUBMITTED_MOVE_REUSES_DEADLINE>) |
| SWSR-DSM-022、053 | 仅未提交的 MOVE 清除待决请求，发出停流动作 | [RT_DUAL_CANCEL_UNSUBMITTED_ONLY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-dual-cancel-20261126-r1/native/full-report.html#TestCase_496_RT_DUAL_CANCEL_UNSUBMITTED_ONLY>)、[RTENG25_UNSUBMITTED_MOVE_CLEARS_REQUEST](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-dual-cancel-20261126-r1/native/full-report.html#TestCase_442_RTENG25_UNSUBMITTED_MOVE_CLEARS_REQUEST>) |
| SWSR-DSM-024、053 | 同号的已提交与未提交证据同时出现时，锁定 INVALID_EVENT，并按最后可信时刻请求 TRIP | [RT_DUAL_CANCEL_CONFLICTING_MOVE_ID](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-dual-cancel-20261126-r1/native/full-report.html#TestCase_497_RT_DUAL_CANCEL_CONFLICTING_MOVE_ID>) |

第三条直接调用私有内核。公开入口关联及实际动作、端口反馈和端到端时限分别按原计划记录。[新增条件对与逐字段实测](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-dual-cancel-20261126-r1/readback.json>)。

## 2026-11-26 CPU2 最终参数保存 A/B 写后读回联测

SWSR-DSM-044 的四条软件集成场景分别执行 27 项比较，共 108 项全部通过。

| 注入场景 | 实测结果 | VectorCAST 原生用例 |
| --- | --- | --- |
| A 验证后、B 写前关闭普通访问 | A 新、B 旧。B 无 SPI 写入，排空未完成 | [SP_DRAIN_READBACK_CLOSE_BEFORE_B](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-final-drain-readback-20261126-r1/closeout/full-report.html#TestCase_510_SP_DRAIN_READBACK_CLOSE_BEFORE_B>) |
| B 三次写返回成功、读回均是 CRC 正确的旧值 | 部分保存已记录，双副本状态无效，排空未完成 | [SP_DRAIN_READBACK_B_OLD_WITH_CRC](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-final-drain-readback-20261126-r1/closeout/full-report.html#TestCase_511_SP_DRAIN_READBACK_B_OLD_WITH_CRC>) |
| B 首次读回旧值、第二次读回新值 | A/B 均为新值，排空成功，待保存清除 | [SP_DRAIN_READBACK_B_RETRY_RECOVERS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-final-drain-readback-20261126-r1/closeout/full-report.html#TestCase_512_SP_DRAIN_READBACK_B_RETRY_RECOVERS>) |
| A 三次读回均为 CRC 正确的旧值 | B 无写尝试，原代次和两份旧数据保留，排空未完成 | [SP_DRAIN_READBACK_A_OLD_PROTECTS_B](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-final-drain-readback-20261126-r1/closeout/full-report.html#TestCase_513_SP_DRAIN_READBACK_A_OLD_PROTECTS_B>) |

实测调用现行参数排空、输出访问授权、FRAM 仲裁与驱动，使用模拟 SPI 和存储。专用最终保存接口接线、实物掉电及板上时序继续按集成与台架计划验证。

[逐项实测与原始证据索引](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-final-drain-readback-20261126-r1/readback.json>)。

## 2026-11-26 运行核启动初始化异常与 TRIP 回执

以下四条使用普通版主机副本和真实公开 Tick，异常来自启动时定频初始化返回的单点测试注入。实际传感器启动、停机及回复时序按目标板计划验收。

| 需求 | 主机验证子条件 | VectorCAST 原生用例 |
| --- | --- | --- |
| SWSR-DSM-053 | 有效配置通过启动初始化，只发出传感器启动动作 | [RTI_START_CONTROL](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-init-fault-20261126-r1/native/full-report.html#TestCase_474_RTI_START_CONTROL>) |
| SWSR-DSM-024、053 | 注入初始化异常返回后锁定首故障，禁止启动并发出 TRIP | [RTI_FAIL_BEFORE_START](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-init-fault-20261126-r1/native/full-report.html#TestCase_475_RTI_FAIL_BEFORE_START>) |
| SWSR-DSM-024 | 到期前的匹配回执清除待决 TRIP，首故障保持锁定 | [RTI_FAULT_ACK_BEFORE_DEADLINE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-init-fault-20261126-r1/native/full-report.html#TestCase_476_RTI_FAULT_ACK_BEFORE_DEADLINE>) |
| SWSR-DSM-024、053 | 恰到截止的匹配回执按超时重发 TRIP，首故障保持 | [RTI_FAULT_ACK_AT_DEADLINE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-init-fault-20261126-r1/native/full-report.html#TestCase_477_RTI_FAULT_ACK_AT_DEADLINE>) |

- [逐项原始数值与实际调用核对](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-init-fault-20261126-r1/native/invocation.json>)

## 工程版 TRIP 故障动作聚合补测

在同一活动、动作编号及原期限下调用实际的 TRIP 聚合入口。传感器、驱动、输出、时钟及活动授权由受控主机端口提供。以下证据对应 SWSR-DSM-024 和 SWSR-DSM-053 的局部软件子条件。SIL 整机响应预算和实际反馈按 CPU2-P4-08 取证。

| 需求 | 主机验证子条件 | VectorCAST 原生用例 |
| --- | --- | --- |
| SWSR-DSM-024 | 两次有效停稳观察后才完成，重复开始或轮询不重复发出动作或回执 | [TP_QUIET_AND_TWO_MOTION_OBSERVATIONS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-trip-port-20261126-r1/native/full-report.html#TestCase_1_TP_QUIET_AND_TWO_MOTION_OBSERVATIONS>) · [TP_DUPLICATE_BEGIN_SAME_WINDOW](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-trip-port-20261126-r1/native/full-report.html#TestCase_2_TP_DUPLICATE_BEGIN_SAME_WINDOW>) · [TP_COMPLETION_IS_EMITTED_ONLY_ONCE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-trip-port-20261126-r1/native/full-report.html#TestCase_16_TP_COMPLETION_IS_EMITTED_ONLY_ONCE>) |
| SWSR-DSM-024、SWSR-DSM-053 | 停流受理后等待静默，忙时继续等待，故障后保留原码并防止重发 | [TP_ACTIVE_SENSOR_CONFIRMS_QUIET](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-trip-port-20261126-r1/native/full-report.html#TestCase_3_TP_ACTIVE_SENSOR_CONFIRMS_QUIET>) · [TP_UART_BUSY_WAIT_AND_TRY_ONCE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-trip-port-20261126-r1/native/full-report.html#TestCase_8_TP_UART_BUSY_WAIT_AND_TRY_ONCE>) · [TP_ASYNC_SENSOR_BAD_CRC_NO_RESEND](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-trip-port-20261126-r1/native/full-report.html#TestCase_9_TP_ASYNC_SENSOR_BAD_CRC_NO_RESEND>) · [TP_NOT_YET_SILENT_CONTINUES_RECOVERY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-trip-port-20261126-r1/native/full-report.html#TestCase_20_TP_NOT_YET_SILENT_CONTINUES_RECOVERY>) |
| SWSR-DSM-024、SWSR-DSM-053 | 单路失败继续推进其他动作，保留各原始错误及首次阶段 | [TP_MOTOR_SUBMIT_FAILURE_OTHERS_CONTINUE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-trip-port-20261126-r1/native/full-report.html#TestCase_4_TP_MOTOR_SUBMIT_FAILURE_OTHERS_CONTINUE>) · [TP_SENSOR_STOP_FAILURE_OTHERS_CONTINUE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-trip-port-20261126-r1/native/full-report.html#TestCase_5_TP_SENSOR_STOP_FAILURE_OTHERS_CONTINUE>) · [TP_OUTPUT_SUBMIT_FAILURE_OTHERS_CONTINUE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-trip-port-20261126-r1/native/full-report.html#TestCase_6_TP_OUTPUT_SUBMIT_FAILURE_OTHERS_CONTINUE>) · [TP_INPUT_INVALIDATION_FAILURE_OTHERS_CONTINUE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-trip-port-20261126-r1/native/full-report.html#TestCase_7_TP_INPUT_INVALIDATION_FAILURE_OTHERS_CONTINUE>) · [TP_FIRST_ERROR_NOT_OVERWRITTEN](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-trip-port-20261126-r1/native/full-report.html#TestCase_14_TP_FIRST_ERROR_NOT_OVERWRITTEN>) · [TP_MOTOR_OBSERVATION_ERROR_THEN_RECOVERY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-trip-port-20261126-r1/native/full-report.html#TestCase_19_TP_MOTOR_OBSERVATION_ERROR_THEN_RECOVERY>) |
| SWSR-DSM-024、SWSR-DSM-053 | 到期、外来票、重复观测或输出动作号不符时不发完成回执 | [TP_DEADLINE_EQUAL_REJECTS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-trip-port-20261126-r1/native/full-report.html#TestCase_10_TP_DEADLINE_EQUAL_REJECTS>) · [TP_FOREIGN_TICKET_IGNORED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-trip-port-20261126-r1/native/full-report.html#TestCase_11_TP_FOREIGN_TICKET_IGNORED>) · [TP_DUPLICATE_OBSERVATION_IS_NOT_CONFIRMATION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-trip-port-20261126-r1/native/full-report.html#TestCase_12_TP_DUPLICATE_OBSERVATION_IS_NOT_CONFIRMATION>) · [TP_WRONG_OUTPUT_ACTION_IS_NOT_COMPLETION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-trip-port-20261126-r1/native/full-report.html#TestCase_13_TP_WRONG_OUTPUT_ACTION_IS_NOT_COMPLETION>) |
| SWSR-DSM-024、SWSR-DSM-053 | 更新有效期限后保留首次失败及原错误码 | [TP_RENEWAL_PRESERVES_FIRST_ERROR](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-trip-port-20261126-r1/native/full-report.html#TestCase_15_TP_RENEWAL_PRESERVES_FIRST_ERROR>) |
| SWSR-DSM-053 | 中断态和时钟身份不一致在实际动作前拒绝 | [TP_ISR_REJECTED_BEFORE_ACTION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-trip-port-20261126-r1/native/full-report.html#TestCase_17_TP_ISR_REJECTED_BEFORE_ACTION>) · [TP_MISMATCHED_CLOCK_CONTEXT_REJECTED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-trip-port-20261126-r1/native/full-report.html#TestCase_18_TP_MISMATCHED_CLOCK_CONTEXT_REJECTED>) |

- [逐例结构化追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-trip-port-20261126-r1/requirement-case-trace.json>) · [原始比较与覆盖](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-trip-port-20261126-r1/native/invocation.json>)

## 工程版恢复端口逐例补测

在 VectorCAST 中直接运行工程版恢复端口，时钟、停稳和静默观察、UART 交回、托管和回执提供者使用受控主机端口。逐例关联 SWSR-DSM-030 和 SWSR-DSM-053 的状态转换及异常处理子条件。实际停稳、静默、持久化交接及普通资源恢复由 CPU2-P4-08 验证。

| 需求 | 主机验证子条件 | VectorCAST 原生用例 |
| --- | --- | --- |
| SWSR-DSM-030 | 普通恢复与提交按阶段推进，等待后可继续，提交或已发布事实仅产生一次完成 | [RESTORE_COMMIT_AND_FRESH_RECHECK](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/full-report.html#TestCase_1_RESTORE_COMMIT_AND_FRESH_RECHECK>) · [RESTORE_WAIT_FOR_SENSOR_SILENCE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/full-report.html#TestCase_2_RESTORE_WAIT_FOR_SENSOR_SILENCE>) · [RESTORE_ORDINARY_NOT_READY_THEN_COMPLETE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/full-report.html#TestCase_9_RESTORE_ORDINARY_NOT_READY_THEN_COMPLETE>) · [RESTORE_COMMIT_PENDING_THEN_COMPLETE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/full-report.html#TestCase_14_RESTORE_COMMIT_PENDING_THEN_COMPLETE>) · [RESTORE_ATOMIC_PUBLICATION_COMPLETES_ONCE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/full-report.html#TestCase_19_RESTORE_ATOMIC_PUBLICATION_COMPLETES_ONCE>) |
| SWSR-DSM-030、SWSR-DSM-053 | 静默未知、运动读取错误、诊断位或托管失败时保持故障，串口超时保留原码 | [RESTORE_SILENCE_UNKNOWN_LATCHES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/full-report.html#TestCase_3_RESTORE_SILENCE_UNKNOWN_LATCHES>) · [RESTORE_MOTOR_READ_ERRORS_REPORTED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/full-report.html#TestCase_4_RESTORE_MOTOR_READ_ERRORS_REPORTED>) · [RESTORE_MOTOR_DIAGNOSTIC_MASK_TRIPS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/full-report.html#TestCase_5_RESTORE_MOTOR_DIAGNOSTIC_MASK_TRIPS>) · [RESTORE_CUSTODY_UNKNOWN_BEFORE_UART](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/full-report.html#TestCase_6_RESTORE_CUSTODY_UNKNOWN_BEFORE_UART>) · [RESTORE_UART_TIMEOUT_PRESERVES_CAUSE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/full-report.html#TestCase_7_RESTORE_UART_TIMEOUT_PRESERVES_CAUSE>) |
| SWSR-DSM-030、SWSR-DSM-053 | 恢复和提交的首次未知返回保持且不重新提交 | [RESTORE_ORDINARY_BEGIN_UNKNOWN_ONCE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/full-report.html#TestCase_8_RESTORE_ORDINARY_BEGIN_UNKNOWN_ONCE>) · [RESTORE_COMMIT_BEGIN_UNKNOWN_ONCE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/full-report.html#TestCase_13_RESTORE_COMMIT_BEGIN_UNKNOWN_ONCE>) |
| SWSR-DSM-030、SWSR-DSM-053 | 错误所有者、非当次采集、回执到期或重读操作号变化时不提交 | [RESTORE_ORDINARY_WRONG_AUTHORITY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/full-report.html#TestCase_10_RESTORE_ORDINARY_WRONG_AUTHORITY>) · [RESTORE_ORDINARY_CAPTURE_BEFORE_POLL](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/full-report.html#TestCase_11_RESTORE_ORDINARY_CAPTURE_BEFORE_POLL>) · [RESTORE_ORDINARY_OPERATION_CHANGED_AT_REFRESH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/full-report.html#TestCase_12_RESTORE_ORDINARY_OPERATION_CHANGED_AT_REFRESH>) · [RESTORE_ORDINARY_AGE_EQUALS_LIMIT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/full-report.html#TestCase_27_RESTORE_ORDINARY_AGE_EQUALS_LIMIT>) |
| SWSR-DSM-030、SWSR-DSM-053 | 提交后再次核对停机及静默，代次或持久编号不一致、读取失败时不发完成事件 | [RESTORE_COMMITTED_WRONG_RESOURCE_GENERATION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/full-report.html#TestCase_15_RESTORE_COMMITTED_WRONG_RESOURCE_GENERATION>) · [RESTORE_MOTOR_MOVES_DURING_COMMIT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/full-report.html#TestCase_16_RESTORE_MOTOR_MOVES_DURING_COMMIT>) · [RESTORE_SILENCE_LOST_DURING_COMMIT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/full-report.html#TestCase_17_RESTORE_SILENCE_LOST_DURING_COMMIT>) · [RESTORE_COMMITTED_REFRESH_UNKNOWN](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/full-report.html#TestCase_18_RESTORE_COMMITTED_REFRESH_UNKNOWN>) · [RESTORE_COMMITTED_DURABLE_ID_CHANGED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/full-report.html#TestCase_28_RESTORE_COMMITTED_DURABLE_ID_CHANGED>) |
| SWSR-DSM-053 | 期限相等或恢复途中改变、异票、诊断配置未获确认时拒绝 | [RESTORE_DEADLINE_EQUAL_REFUSES_BEFORE_READS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/full-report.html#TestCase_20_RESTORE_DEADLINE_EQUAL_REFUSES_BEFORE_READS>) · [RESTORE_WINDOW_CHANGED_AFTER_UART_RELEASE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/full-report.html#TestCase_21_RESTORE_WINDOW_CHANGED_AFTER_UART_RELEASE>) · [RESTORE_FOREIGN_TICKET_LATCHES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/full-report.html#TestCase_22_RESTORE_FOREIGN_TICKET_LATCHES>) · [RESTORE_UNAPPROVED_DIAGNOSTIC_MASKS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/full-report.html#TestCase_23_RESTORE_UNAPPROVED_DIAGNOSTIC_MASKS>) |
| SWSR-DSM-030、SWSR-DSM-053 | 外部动作号忽略，同一动作的处理中及已完成重放拒绝 | [RESTORE_FOREIGN_ACTION_IGNORED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/full-report.html#TestCase_24_RESTORE_FOREIGN_ACTION_IGNORED>) · [RESTORE_REPLAY_WHILE_OPEN_IS_REFUSED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/full-report.html#TestCase_25_RESTORE_REPLAY_WHILE_OPEN_IS_REFUSED>) · [RESTORE_REPLAY_COMPLETED_ID_IS_REFUSED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/full-report.html#TestCase_26_RESTORE_REPLAY_COMPLETED_ID_IS_REFUSED>) |

- [逐例结构化追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/requirement-case-trace.json>) · [原始比较与覆盖](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restore-port-20261126-r1/native/invocation.json>)

## 工程版 FRAM 交接日志与持久化软件集成

真实日志、持久化和 CRC32C 在同一个 VectorCAST 测试程序中执行，FRAM 存储、时钟和最终发布端口使用主机模型。逐例关联需求 030 的状态转换及需求 053 的异常拒绝。真实掉电、写时序和资源交接分别按 CPU2-P4-06、08 验证。

| 需求 | 主机验证子条件 | VectorCAST 原生用例 |
| --- | --- | --- |
| SWSR-DSM-053 | 缺少历史记录或本地维护授权，以及介质非空时拒绝隐式初始化 | [FRAM_HO_BOOT_WITHOUT_HISTORY_REFUSES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-handover-20261126-r1/native/full-report.html#TestCase_1_FRAM_HO_BOOT_WITHOUT_HISTORY_REFUSES>) · [FRAM_HO_BLANK_WITHOUT_MAINTENANCE_REFUSES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-handover-20261126-r1/native/full-report.html#TestCase_2_FRAM_HO_BLANK_WITHOUT_MAINTENANCE_REFUSES>) · [FRAM_HO_NONBLANK_MAINTENANCE_PRESERVES_MEDIA](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-handover-20261126-r1/native/full-report.html#TestCase_3_FRAM_HO_NONBLANK_MAINTENANCE_PRESERVES_MEDIA>) |
| SWSR-DSM-030、SWSR-DSM-053 | 关闭后的启动分配新编号，故障阶段重启保留原普通配置和清理债务 | [FRAM_HO_CLOSED_STARTUP_NEXT_ID_257](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-handover-20261126-r1/native/full-report.html#TestCase_4_FRAM_HO_CLOSED_STARTUP_NEXT_ID_257>) · [FRAM_HO_RUNTIME_CHECKPOINT_RESTORES_DEBT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-handover-20261126-r1/native/full-report.html#TestCase_5_FRAM_HO_RUNTIME_CHECKPOINT_RESTORES_DEBT>) |
| SWSR-DSM-053 | 写入忙、正文中断和独立回读失配保持旧有效槽；未完成的正文阻止同一动作直接重写 | [FRAM_HO_WRITE_BUSY_PRESERVES_OLD](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-handover-20261126-r1/native/full-report.html#TestCase_6_FRAM_HO_WRITE_BUSY_PRESERVES_OLD>) · [FRAM_HO_BODY_INTERRUPTED_BLOCKS_RETRY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-handover-20261126-r1/native/full-report.html#TestCase_7_FRAM_HO_BODY_INTERRUPTED_BLOCKS_RETRY>) · [FRAM_HO_STAGED_READBACK_MISMATCH_NO_SEAL](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-handover-20261126-r1/native/full-report.html#TestCase_8_FRAM_HO_STAGED_READBACK_MISMATCH_NO_SEAL>) |
| SWSR-DSM-053 | 提交标记截断、CRC 损坏和相同序号不同内容拒绝；相同序号且完整内容一致时可选择 | [FRAM_HO_TORN_SEAL_REJECTED_ON_RESTART](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-handover-20261126-r1/native/full-report.html#TestCase_9_FRAM_HO_TORN_SEAL_REJECTED_ON_RESTART>) · [FRAM_HO_COMMITTED_BODY_CRC_REJECTED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-handover-20261126-r1/native/full-report.html#TestCase_10_FRAM_HO_COMMITTED_BODY_CRC_REJECTED>) · [FRAM_HO_IDENTICAL_SEQUENCE_PAIR_ACCEPTED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-handover-20261126-r1/native/full-report.html#TestCase_11_FRAM_HO_IDENTICAL_SEQUENCE_PAIR_ACCEPTED>) · [FRAM_HO_DIVERGENT_SEQUENCE_PAIR_REJECTED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-handover-20261126-r1/native/full-report.html#TestCase_12_FRAM_HO_DIVERGENT_SEQUENCE_PAIR_REJECTED>) |
| SWSR-DSM-030、SWSR-DSM-053 | 最终栅栏内先核对持久关闭再发布 RAM；进入拒绝、提交后回读失败或异票没有可用发布回执 | [FRAM_HO_FINALIZED_PERSISTENT_AND_RAM](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-handover-20261126-r1/native/full-report.html#TestCase_13_FRAM_HO_FINALIZED_PERSISTENT_AND_RAM>) · [FRAM_HO_FENCE_REFUSAL_LEAVES_INCOMPLETE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-handover-20261126-r1/native/full-report.html#TestCase_14_FRAM_HO_FENCE_REFUSAL_LEAVES_INCOMPLETE>) · [FRAM_HO_FINAL_READ_ERROR_SUPPRESSES_RAM](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-handover-20261126-r1/native/full-report.html#TestCase_15_FRAM_HO_FINAL_READ_ERROR_SUPPRESSES_RAM>) · [FRAM_HO_FOREIGN_TICKET_CANNOT_READ_PUBLICATION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-handover-20261126-r1/native/full-report.html#TestCase_16_FRAM_HO_FOREIGN_TICKET_CANNOT_READ_PUBLICATION>) |

- [逐例结构化追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-handover-20261126-r1/requirement-case-trace.json>) · [原始比较与覆盖](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-handover-20261126-r1/native/invocation.json>)

## 工程版组合输入与运动接口软件集成

真实组合输入、运动端口、DM4 状态校验与坐标换算同程序执行。输入会话、时钟、编码器、驱动交互及卷筒数值由主机模型提供。逐例关联 022、042、053 的局部软件子条件，真实驱动、诊断、换算系数和停稳时序按台架计划验证。

| 需求 | 主机验证子条件 | VectorCAST 原生用例 |
| --- | --- | --- |
| SWSR-DSM-022 | 传感器、位置和实际速度同窗，采集时差等于上限仍接纳 | [INPUT_MOTION_ZERO_FEEDBACK_SKEW_EQUAL_ACCEPTS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-motion-20261126-r1/native/full-report.html#TestCase_1_INPUT_MOTION_ZERO_FEEDBACK_SKEW_EQUAL_ACCEPTS>) · [INPUT_MOTION_SIGNED_DOWN_FEEDBACK_ACCEPTS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-motion-20261126-r1/native/full-report.html#TestCase_2_INPUT_MOTION_SIGNED_DOWN_FEEDBACK_ACCEPTS>) |
| SWSR-DSM-022、SWSR-DSM-053 | 会话身份、快照、液位模式、信号质量或采集时差失配时不发布 | [INPUT_MOTION_IDENTITY_CHANGES_BEFORE_POSITION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-motion-20261126-r1/native/full-report.html#TestCase_3_INPUT_MOTION_IDENTITY_CHANGES_BEFORE_POSITION>) · [INPUT_MOTION_NEW_SENSOR_PAYLOAD_REFUSED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-motion-20261126-r1/native/full-report.html#TestCase_4_INPUT_MOTION_NEW_SENSOR_PAYLOAD_REFUSED>) · [INPUT_MOTION_DM4_MODE_REFUSED_BEFORE_POSITION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-motion-20261126-r1/native/full-report.html#TestCase_5_INPUT_MOTION_DM4_MODE_REFUSED_BEFORE_POSITION>) · [INPUT_MOTION_CAPTURES_OUTSIDE_SKEW_FAIL](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-motion-20261126-r1/native/full-report.html#TestCase_8_INPUT_MOTION_CAPTURES_OUTSIDE_SKEW_FAIL>) · [INPUT_MOTION_QUALITY_WAIT_BEFORE_POSITION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-motion-20261126-r1/native/full-report.html#TestCase_12_INPUT_MOTION_QUALITY_WAIT_BEFORE_POSITION>) |
| SWSR-DSM-022、SWSR-DSM-053 | 频率或位置年龄达到上限报超时，拒绝矛盾速度、零速标志或超时读取 | [INPUT_MOTION_FREQUENCY_AGE_EQUAL_REPORTS_TIMEOUT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-motion-20261126-r1/native/full-report.html#TestCase_6_INPUT_MOTION_FREQUENCY_AGE_EQUAL_REPORTS_TIMEOUT>) · [INPUT_MOTION_POSITION_AGE_EQUAL_TIMEOUT_REJECTED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-motion-20261126-r1/native/full-report.html#TestCase_7_INPUT_MOTION_POSITION_AGE_EQUAL_TIMEOUT_REJECTED>) · [INPUT_MOTION_VZERO_CONTRADICTION_REFUSES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-motion-20261126-r1/native/full-report.html#TestCase_9_INPUT_MOTION_VZERO_CONTRADICTION_REFUSES>) · [INPUT_MOTION_SIGNED_REGISTER_CONTRADICTION_REFUSES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-motion-20261126-r1/native/full-report.html#TestCase_10_INPUT_MOTION_SIGNED_REGISTER_CONTRADICTION_REFUSES>) · [INPUT_MOTION_SPI_OBSERVATION_WINDOW_EXCEEDED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-motion-20261126-r1/native/full-report.html#TestCase_11_INPUT_MOTION_SPI_OBSERVATION_WINDOW_EXCEEDED>) |
| SWSR-DSM-022、SWSR-DSM-053 | 撤销回调失败时本地仍锁止，异票和不同极性不可接管 | [INPUT_MOTION_REVOKE_FAIL_STILL_CLEARS_RAM](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-motion-20261126-r1/native/full-report.html#TestCase_13_INPUT_MOTION_REVOKE_FAIL_STILL_CLEARS_RAM>) · [INPUT_MOTION_FOREIGN_TICKET_CANNOT_REBIND](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-motion-20261126-r1/native/full-report.html#TestCase_14_INPUT_MOTION_FOREIGN_TICKET_CANNOT_REBIND>) · [INPUT_MOTION_POLARITY_CONTRACT_DISAGREES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-motion-20261126-r1/native/full-report.html#TestCase_15_INPUT_MOTION_POLARITY_CONTRACT_DISAGREES>) |
| SWSR-DSM-022、SWSR-DSM-053 | 签发同毫秒等待，撤权或到期阻止实际写入，驱动首错保留且不再次下发 | [INPUT_MOTION_SAME_MILLISECOND_MOVE_DEFERRED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-motion-20261126-r1/native/full-report.html#TestCase_16_INPUT_MOTION_SAME_MILLISECOND_MOVE_DEFERRED>) · [INPUT_MOTION_PERMISSION_LOST_ZERO_DRIVER_WRITES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-motion-20261126-r1/native/full-report.html#TestCase_17_INPUT_MOTION_PERMISSION_LOST_ZERO_DRIVER_WRITES>) · [INPUT_MOTION_EXACT_DEADLINE_ZERO_DRIVER_WRITES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-motion-20261126-r1/native/full-report.html#TestCase_18_INPUT_MOTION_EXACT_DEADLINE_ZERO_DRIVER_WRITES>) · [INPUT_MOTION_DRIVER_ERROR_PRESERVED_NO_RESEND](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-motion-20261126-r1/native/full-report.html#TestCase_19_INPUT_MOTION_DRIVER_ERROR_PRESERVED_NO_RESEND>) |
| SWSR-DSM-022、SWSR-DSM-042、SWSR-DSM-053 | 反向或异动作不确认，两次零速必须间隔足够，速度以后续观测为准 | [INPUT_MOTION_WRONG_OBSERVED_DIRECTION_NOT_COMPLETE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-motion-20261126-r1/native/full-report.html#TestCase_20_INPUT_MOTION_WRONG_OBSERVED_DIRECTION_NOT_COMPLETE>) · [INPUT_MOTION_STOP_NEEDS_SEPARATE_ZERO_OBSERVATIONS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-motion-20261126-r1/native/full-report.html#TestCase_21_INPUT_MOTION_STOP_NEEDS_SEPARATE_ZERO_OBSERVATIONS>) · [INPUT_MOTION_SPEED_CONFIRMED_FROM_LATER_OBSERVATION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-motion-20261126-r1/native/full-report.html#TestCase_22_INPUT_MOTION_SPEED_CONFIRMED_FROM_LATER_OBSERVATION>) · [INPUT_MOTION_FOREIGN_ACTION_NO_OBSERVATION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-motion-20261126-r1/native/full-report.html#TestCase_23_INPUT_MOTION_FOREIGN_ACTION_NO_OBSERVATION>) |
| SWSR-DSM-022、SWSR-DSM-053 | 原生卷筒接口从提交时的新位置换算，禁止超龄位置及正反换算不一致 | [INPUT_MOTION_NATIVE_REPROJECTS_AT_SUBMISSION_AND_ACK](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-motion-20261126-r1/native/full-report.html#TestCase_24_INPUT_MOTION_NATIVE_REPROJECTS_AT_SUBMISSION_AND_ACK>) · [INPUT_MOTION_NATIVE_STALE_POSITION_REJECTS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-motion-20261126-r1/native/full-report.html#TestCase_25_INPUT_MOTION_NATIVE_STALE_POSITION_REJECTS>) · [INPUT_MOTION_NATIVE_ROUND_TRIP_MISMATCH_REFUSES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-motion-20261126-r1/native/full-report.html#TestCase_26_INPUT_MOTION_NATIVE_ROUND_TRIP_MISMATCH_REFUSES>) |

- [逐例结构化追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-motion-20261126-r1/requirement-case-trace.json>) · [原始比较与覆盖](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-motion-20261126-r1/native/invocation.json>)

## 工程版输出授权、报警反馈与结果发布软件集成

在同一 VectorCAST 程序执行真实输出端口、板级输出适配器及目标计算，输出硬件读写、结果 owner、资格和时钟由主机装置提供。逐例关联 024、025、053 的局部软件子条件。AO 端子电流、物理触点、整机时序与停止仍由目标板和台架验证。

| 需求 | 主机验证子条件 | VectorCAST 原生用例 |
| --- | --- | --- |
| SWSR-DSM-024、SWSR-DSM-025 | 未就绪四路报警，关闭 AO 不访问模拟量，故障开启 AO 时请求 22 mA 后等待反馈 | [OUTPUT_CHAIN_UNREADY_AO_DISABLED_AND_FOUR_ALARMS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-chain-20261126-r1/native/full-report.html#TestCase_1_OUTPUT_CHAIN_UNREADY_AO_DISABLED_AND_FOUR_ALARMS>) · [OUTPUT_CHAIN_TRIP_22MA_AND_FOUR_ALARMS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-chain-20261126-r1/native/full-report.html#TestCase_2_OUTPUT_CHAIN_TRIP_22MA_AND_FOUR_ALARMS>) |
| SWSR-DSM-025、SWSR-DSM-053 | 正常结果等输出确认再提交，变化的读回值和已排队取消均不公开结果 | [OUTPUT_CHAIN_PROCESS_REACHES_COMMIT_AND_QUERY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-chain-20261126-r1/native/full-report.html#TestCase_3_OUTPUT_CHAIN_PROCESS_REACHES_COMMIT_AND_QUERY>) · [OUTPUT_CHAIN_QUERY_REFUSES_CHANGED_SOURCE_VALUE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-chain-20261126-r1/native/full-report.html#TestCase_4_OUTPUT_CHAIN_QUERY_REFUSES_CHANGED_SOURCE_VALUE>) · [OUTPUT_CHAIN_QUEUED_CANCEL_HIDES_BEFORE_PROVIDER](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-chain-20261126-r1/native/full-report.html#TestCase_5_OUTPUT_CHAIN_QUEUED_CANCEL_HIDES_BEFORE_PROVIDER>) |
| SWSR-DSM-024、SWSR-DSM-053 | 结果到期限撤销，原 owner 撤销失败保留底层码并屏蔽公开结果 | [OUTPUT_CHAIN_MAINTENANCE_EXPIRES_AND_REVOKES_RESULT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-chain-20261126-r1/native/full-report.html#TestCase_6_OUTPUT_CHAIN_MAINTENANCE_EXPIRES_AND_REVOKES_RESULT>) · [OUTPUT_CHAIN_REVOCATION_ERROR_HIDES_RESULT_AND_PRESERVES_RAW](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-chain-20261126-r1/native/full-report.html#TestCase_7_OUTPUT_CHAIN_REVOCATION_ERROR_HIDES_RESULT_AND_PRESERVES_RAW>) |
| SWSR-DSM-025、SWSR-DSM-053 | 非规范定频转换和无批准的修正拒绝写输出 | [OUTPUT_CHAIN_NONCANONICAL_TRANSITION_REFUSED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-chain-20261126-r1/native/full-report.html#TestCase_8_OUTPUT_CHAIN_NONCANONICAL_TRANSITION_REFUSED>) · [OUTPUT_CHAIN_UNAPPROVED_CORRECTION_REFUSED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-chain-20261126-r1/native/full-report.html#TestCase_9_OUTPUT_CHAIN_UNAPPROVED_CORRECTION_REFUSED>) |
| SWSR-DSM-024、SWSR-DSM-025、SWSR-DSM-053 | 触点不符或旧观测不完成，AO 控制错误或任一路反馈读取失败保留原因并撤销 | [OUTPUT_CHAIN_RELAY_MISMATCH_RESTARTS_STABILITY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-chain-20261126-r1/native/full-report.html#TestCase_10_OUTPUT_CHAIN_RELAY_MISMATCH_RESTARTS_STABILITY>) · [OUTPUT_CHAIN_OLD_CONTACT_OBSERVATION_WAITS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-chain-20261126-r1/native/full-report.html#TestCase_11_OUTPUT_CHAIN_OLD_CONTACT_OBSERVATION_WAITS>) · [OUTPUT_CHAIN_BAD_CONTROL_CANNOT_CONFIRM_AO](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-chain-20261126-r1/native/full-report.html#TestCase_12_OUTPUT_CHAIN_BAD_CONTROL_CANNOT_CONFIRM_AO>) · [OUTPUT_CHAIN_RAW_AO_DIAGNOSTIC_FAILURE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-chain-20261126-r1/native/full-report.html#TestCase_13_OUTPUT_CHAIN_RAW_AO_DIAGNOSTIC_FAILURE>) · [OUTPUT_CHAIN_RAW_RELAY_FEEDBACK_FAILURE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-chain-20261126-r1/native/full-report.html#TestCase_14_OUTPUT_CHAIN_RAW_RELAY_FEEDBACK_FAILURE>) |
| SWSR-DSM-024、SWSR-DSM-053 | 两路写入独立执行并保留先发生的错误，失权、到期或期限失配阻止进一步 I/O | [OUTPUT_CHAIN_BOTH_WRITES_TRIED_RELAY_ERROR_FIRST](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-chain-20261126-r1/native/full-report.html#TestCase_15_OUTPUT_CHAIN_BOTH_WRITES_TRIED_RELAY_ERROR_FIRST>) · [OUTPUT_CHAIN_LOST_AUTHORITY_BEFORE_FEEDBACK](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-chain-20261126-r1/native/full-report.html#TestCase_16_OUTPUT_CHAIN_LOST_AUTHORITY_BEFORE_FEEDBACK>) · [OUTPUT_CHAIN_PLAN_DEADLINE_MISMATCH_REFUSED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-chain-20261126-r1/native/full-report.html#TestCase_17_OUTPUT_CHAIN_PLAN_DEADLINE_MISMATCH_REFUSED>) · [OUTPUT_CHAIN_EXACT_DEADLINE_REFUSES_BEFORE_FEEDBACK](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-chain-20261126-r1/native/full-report.html#TestCase_18_OUTPUT_CHAIN_EXACT_DEADLINE_REFUSES_BEFORE_FEEDBACK>) · [OUTPUT_CHAIN_EXTERNAL_TRIP_WINDOW_CANNOT_EXTEND](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-chain-20261126-r1/native/full-report.html#TestCase_19_OUTPUT_CHAIN_EXTERNAL_TRIP_WINDOW_CANNOT_EXTEND>) |
| SWSR-DSM-024、SWSR-DSM-053 | 异动作回执不消费，同 ID 新窗口保留首失败，输出子动作不能单独宣告 TRIP 完成 | [OUTPUT_CHAIN_FOREIGN_ACTION_IGNORED_BEFORE_FEEDBACK](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-chain-20261126-r1/native/full-report.html#TestCase_20_OUTPUT_CHAIN_FOREIGN_ACTION_IGNORED_BEFORE_FEEDBACK>) · [OUTPUT_CHAIN_TRIP_RETRY_PRESERVES_FIRST_AO_ERROR](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-chain-20261126-r1/native/full-report.html#TestCase_21_OUTPUT_CHAIN_TRIP_RETRY_PRESERVES_FIRST_AO_ERROR>) · [OUTPUT_CHAIN_TRIP_CANNOT_DIRECTLY_EMIT_COMPLETION_EVENT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-chain-20261126-r1/native/full-report.html#TestCase_24_OUTPUT_CHAIN_TRIP_CANNOT_DIRECTLY_EMIT_COMPLETION_EVENT>) |
| SWSR-DSM-025、SWSR-DSM-053 | 普通门未关或 AO 路径资格缺失时拒绝对应输出准入 | [OUTPUT_CHAIN_ORDINARY_GATE_OPEN_DENIES_CLAIM](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-chain-20261126-r1/native/full-report.html#TestCase_22_OUTPUT_CHAIN_ORDINARY_GATE_OPEN_DENIES_CLAIM>) · [OUTPUT_CHAIN_UNQUALIFIED_AO_PATH_PREVENTS_WRITES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-chain-20261126-r1/native/full-report.html#TestCase_23_OUTPUT_CHAIN_UNQUALIFIED_AO_PATH_PREVENTS_WRITES>) |

- [逐例结构化追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-chain-20261126-r1/requirement-case-trace.json>) · [原始比较与覆盖](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-chain-20261126-r1/native/invocation.json>)

## 工程版传感器启停、静默与会话恢复软件集成

工程端口、仓库内软件对端和真实 SensorSafe 编解码、服务、总线、client、monitor 及 transport 同程序执行。UART、时钟及 nonce 持久来源为主机装置。逐例关联 024、030、053 的局部软件子条件。实际 CPU1 行为及需求 011 继续由台架和外部证据验证。

| 需求 | 主机验证子条件 | VectorCAST 原生用例 |
| --- | --- | --- |
| SWSR-DSM-024、SWSR-DSM-030 | 真实 HELLO、START、运行快报、STOP 和静默；STOP 应答后仍等待完整静默，UART 忙时延后 | [SENSOR_LIFE_START_REAL_FRAME_STOP_AND_SILENCE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensor-lifecycle-20261126-r1/native/full-report.html#TestCase_1_SENSOR_LIFE_START_REAL_FRAME_STOP_AND_SILENCE>) · [SENSOR_LIFE_PARTIAL_CONTROL_RESPONSE_NEVER_ACCEPTED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensor-lifecycle-20261126-r1/native/full-report.html#TestCase_2_SENSOR_LIFE_PARTIAL_CONTROL_RESPONSE_NEVER_ACCEPTED>) · [SENSOR_LIFE_STOP_UART_BUSY_THEN_SILENCE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensor-lifecycle-20261126-r1/native/full-report.html#TestCase_7_SENSOR_LIFE_STOP_UART_BUSY_THEN_SILENCE>) |
| SWSR-DSM-030、SWSR-DSM-053 | 取消后不发 START，HELLO CRC 错、参数摘要失配、控制超时均不沿原失败事务继续 | [SENSOR_LIFE_CANCEL_AFTER_HELLO_NEVER_SENDS_START](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensor-lifecycle-20261126-r1/native/full-report.html#TestCase_3_SENSOR_LIFE_CANCEL_AFTER_HELLO_NEVER_SENDS_START>) · [SENSOR_LIFE_HELLO_CRC_FAILURE_NO_START](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensor-lifecycle-20261126-r1/native/full-report.html#TestCase_4_SENSOR_LIFE_HELLO_CRC_FAILURE_NO_START>) · [SENSOR_LIFE_PEER_START_CONFIG_MISMATCH_REFUSED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensor-lifecycle-20261126-r1/native/full-report.html#TestCase_5_SENSOR_LIFE_PEER_START_CONFIG_MISMATCH_REFUSED>) · [SENSOR_LIFE_TIMED_OUT_TRANSACTION_NEVER_RESENDS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensor-lifecycle-20261126-r1/native/full-report.html#TestCase_6_SENSOR_LIFE_TIMED_OUT_TRANSACTION_NEVER_RESENDS>) |
| SWSR-DSM-024、SWSR-DSM-053 | 静默期间新增运行帧撤销静默；恢复窗口只准清理，旧在途事务保留，缺窗口不重发 | [SENSOR_LIFE_UNEXPECTED_RUNTIME_BEFORE_SILENCE_INVALIDATES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensor-lifecycle-20261126-r1/native/full-report.html#TestCase_8_SENSOR_LIFE_UNEXPECTED_RUNTIME_BEFORE_SILENCE_INVALIDATES>) · [SENSOR_LIFE_SCOPED_RECOVERY_HELLO_REBUILDS_SILENCE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensor-lifecycle-20261126-r1/native/full-report.html#TestCase_9_SENSOR_LIFE_SCOPED_RECOVERY_HELLO_REBUILDS_SILENCE>) · [SENSOR_LIFE_RECOVERY_WITHOUT_WINDOW_REFUSES_NO_HELLO](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensor-lifecycle-20261126-r1/native/full-report.html#TestCase_10_SENSOR_LIFE_RECOVERY_WITHOUT_WINDOW_REFUSES_NO_HELLO>) · [SENSOR_LIFE_RECOVERY_PRESERVES_INFLIGHT_START](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensor-lifecycle-20261126-r1/native/full-report.html#TestCase_11_SENSOR_LIFE_RECOVERY_PRESERVES_INFLIGHT_START>) |
| SWSR-DSM-030、SWSR-DSM-053 | 对端重新连接须用更新的 host_nonce，拒绝原会话和已耗尽序列 | [SENSOR_LIFE_RESTART_WITH_NEW_NONCE_ACCEPTS_TX_ONE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensor-lifecycle-20261126-r1/native/full-report.html#TestCase_12_SENSOR_LIFE_RESTART_WITH_NEW_NONCE_ACCEPTS_TX_ONE>) · [SENSOR_LIFE_RESTART_REUSE_NONCE_REJECTS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensor-lifecycle-20261126-r1/native/full-report.html#TestCase_13_SENSOR_LIFE_RESTART_REUSE_NONCE_REJECTS>) · [SENSOR_LIFE_OLD_SESSION_START_REJECTS_AFTER_NEW_HELLO](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensor-lifecycle-20261126-r1/native/full-report.html#TestCase_14_SENSOR_LIFE_OLD_SESSION_START_REJECTS_AFTER_NEW_HELLO>) · [SENSOR_LIFE_TERMINAL_STREAM_SEQUENCE_BLOCKS_FRESH_HELLO](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensor-lifecycle-20261126-r1/native/full-report.html#TestCase_16_SENSOR_LIFE_TERMINAL_STREAM_SEQUENCE_BLOCKS_FRESH_HELLO>) |
| SWSR-DSM-030、SWSR-DSM-053 | 运行帧在 SOF 固定同一样本，途中样本变化只用于下一帧 | [SENSOR_LIFE_FROZEN_SAMPLE_IS_NOT_REPLACED_MID_FRAME](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensor-lifecycle-20261126-r1/native/full-report.html#TestCase_15_SENSOR_LIFE_FROZEN_SAMPLE_IS_NOT_REPLACED_MID_FRAME>) |
| SWSR-DSM-030、SWSR-DSM-053 | nonce 持久来源失败无发送，异票或等于原截止时不推进动作 | [SENSOR_LIFE_NONCE_STORE_FAILURE_NEVER_SENDS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensor-lifecycle-20261126-r1/native/full-report.html#TestCase_17_SENSOR_LIFE_NONCE_STORE_FAILURE_NEVER_SENDS>) · [SENSOR_LIFE_FOREIGN_TICKET_CANNOT_COMPLETE_ACTION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensor-lifecycle-20261126-r1/native/full-report.html#TestCase_18_SENSOR_LIFE_FOREIGN_TICKET_CANNOT_COMPLETE_ACTION>) · [SENSOR_LIFE_EQUAL_ACTION_DEADLINE_REFUSES_BEFORE_TICK](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensor-lifecycle-20261126-r1/native/full-report.html#TestCase_19_SENSOR_LIFE_EQUAL_ACTION_DEADLINE_REFUSES_BEFORE_TICK>) |

- [逐例结构化追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensor-lifecycle-20261126-r1/requirement-case-trace.json>) · [原始比较与覆盖](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensor-lifecycle-20261126-r1/native/invocation.json>)

## 工程版所有权交接与恢复提交的单元测试

原工程所有权 C 文件直接插桩。配置快照、资源反馈、时间、持久日志 I/O 和最终栅栏由测试装置提供可控输入。本段关联 021、024、030、053 的局部软件条件，板级资源、持久写入及实体停机的证明仍使用相应集成或台架实测。

| 需求 | 主机验证子条件 | VectorCAST 原生用例 |
| --- | --- | --- |
| SWSR-DSM-021、SWSR-DSM-030、SWSR-DSM-053 | 未绑定板级权威、配置代次不符、预约窗口无效或缺持久意图时不授票。纯预约取消后拒绝旧身份。 | [OWNER_UNBOUND_CANNOT_RESERVE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_1_OWNER_UNBOUND_CANNOT_RESERVE>) · [OWNER_STALE_COMMITTED_CONFIG_DENIES_RESERVATION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_2_OWNER_STALE_COMMITTED_CONFIG_DENIES_RESERVATION>) · [OWNER_DEADLINE_EQUAL_TO_RESERVATION_DENIED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_3_OWNER_DEADLINE_EQUAL_TO_RESERVATION_DENIED>) · [OWNER_PURE_CANCEL_AT_DEADLINE_AND_OLD_ID_REJECTED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_4_OWNER_PURE_CANCEL_AT_DEADLINE_AND_OLD_ID_REJECTED>) · [OWNER_GATES_WITHOUT_INTENT_DENIED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_5_OWNER_GATES_WITHOUT_INTENT_DENIED>) · [OWNER_DURABLE_INTENT_ALONE_NEVER_GRANTS_TICKET](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_11_OWNER_DURABLE_INTENT_ALONE_NEVER_GRANTS_TICKET>) |
| SWSR-DSM-030、SWSR-DSM-053 | 拒绝异权威、过期回执和不完整或变更的双门证明。持久意图后失败保留清理责任。 | [OWNER_FOREIGN_INTENT_AUTHORITY_LATCHES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_6_OWNER_FOREIGN_INTENT_AUTHORITY_LATCHES>) · [OWNER_INTENT_AGE_EQUAL_TO_LIMIT_LATCHES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_7_OWNER_INTENT_AGE_EQUAL_TO_LIMIT_LATCHES>) · [OWNER_CANCEL_AFTER_DURABLE_INTENT_PRESERVES_CLEANUP](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_8_OWNER_CANCEL_AFTER_DURABLE_INTENT_PRESERVES_CLEANUP>) · [OWNER_MISSING_FRAM_GATE_LATCHES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_9_OWNER_MISSING_FRAM_GATE_LATCHES>) · [OWNER_CHANGED_OUTPUT_GATE_IDENTITY_LATCHES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_10_OWNER_CHANGED_OUTPUT_GATE_IDENTITY_LATCHES>) |
| SWSR-DSM-021、SWSR-DSM-030、SWSR-DSM-053 | 核当前预约、持有权、运行票及资源代次。ACTIVE 写后独立回读通过且事实再次一致后才允许测量。 | [OWNER_FOREIGN_RESERVATION_FACTS_NEVER_CALL_PROMOTE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_12_OWNER_FOREIGN_RESERVATION_FACTS_NEVER_CALL_PROMOTE>) · [OWNER_MISSING_OUTPUT_CUSTODY_NEVER_CALLS_PROMOTE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_13_OWNER_MISSING_OUTPUT_CUSTODY_NEVER_CALLS_PROMOTE>) · [OWNER_ACTIVE_AFTER_DURABLE_READBACK_AND_FACTS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_14_OWNER_ACTIVE_AFTER_DURABLE_READBACK_AND_FACTS>) · [OWNER_PENDING_PROMOTION_RETAINS_CLEANUP_ONLY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_15_OWNER_PENDING_PROMOTION_RETAINS_CLEANUP_ONLY>) · [OWNER_WRONG_RUN_TICKET_AFTER_PROMOTION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_16_OWNER_WRONG_RUN_TICKET_AFTER_PROMOTION>) · [OWNER_ACTIVE_JOURNAL_WRITE_FAILURE_RETAINS_TICKET](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_17_OWNER_ACTIVE_JOURNAL_WRITE_FAILURE_RETAINS_TICKET>) · [OWNER_ACTIVE_JOURNAL_READBACK_MUST_MATCH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_18_OWNER_ACTIVE_JOURNAL_READBACK_MUST_MATCH>) · [OWNER_RESOURCE_GENERATION_CHANGED_DURING_READBACK](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_19_OWNER_RESOURCE_GENERATION_CHANGED_DURING_READBACK>) · [OWNER_DEADLINE_REACHED_DURING_PROMOTION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_20_OWNER_DEADLINE_REACHED_DURING_PROMOTION>) · [OWNER_UNAVAILABLE_RESOURCE_FACTS_STAY_PENDING](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_29_OWNER_UNAVAILABLE_RESOURCE_FACTS_STAY_PENDING>) |
| SWSR-DSM-024、SWSR-DSM-030、SWSR-DSM-053 | 运行权丢失或故障时拒绝测量，保留首因。同一票有实际持有权时仍可清理。 | [OWNER_FAULT_AND_UART_RELEASE_PERMIT_CONTAINMENT_ONLY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_21_OWNER_FAULT_AND_UART_RELEASE_PERMIT_CONTAINMENT_ONLY>) · [OWNER_RUN_TICKET_CHANGED_AFTER_GRANT_LATCHES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_22_OWNER_RUN_TICKET_CHANGED_AFTER_GRANT_LATCHES>) · [OWNER_FOREIGN_CLEANUP_TICKET_PRESERVES_FIRST_FAULT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_28_OWNER_FOREIGN_CLEANUP_TICKET_PRESERVES_FIRST_FAULT>) |
| SWSR-DSM-030、SWSR-DSM-053 | 恢复仅在同一有效窗口提交，同一最终栅栏确认 CLOSED 并发布后才能撤销义务。 | [OWNER_CLOSED_AND_PUBLISHED_BEFORE_RETIRE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_23_OWNER_CLOSED_AND_PUBLISHED_BEFORE_RETIRE>) · [OWNER_NO_SEPARATE_CLOSED_WRITE_WHEN_FINALIZER_MISSING](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_24_OWNER_NO_SEPARATE_CLOSED_WRITE_WHEN_FINALIZER_MISSING>) · [OWNER_FINALIZER_FAILURE_NEVER_PUBLISHES_OR_RELEASES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_25_OWNER_FINALIZER_FAILURE_NEVER_PUBLISHES_OR_RELEASES>) · [OWNER_PENDING_RESTORE_DOES_NOT_EXTEND_DEADLINE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_26_OWNER_PENDING_RESTORE_DOES_NOT_EXTEND_DEADLINE>) · [OWNER_FOREIGN_RESTORE_RECEIPT_NEVER_CLOSES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/full-report.html#TestCase_27_OWNER_FOREIGN_RESTORE_RECEIPT_NEVER_CLOSES>) |

- [逐例结构化追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/requirement-case-trace.json>) · [原始比较与覆盖](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-handover-20261126-r1/native/invocation.json>)

## 工程版输出配置冻结与同代测量快照联测

现行输出配置模块与真实安全测量快照、完整来源封印及 CRC32C 一起执行。本批检查参数兼容、量化、身份绑定和复核，板级输出准入及反馈由相应板端验证覆盖。

| 需求 | 主机验证子条件 | VectorCAST 原生用例 |
| --- | --- | --- |
| SWSR-DSM-021、SWSR-DSM-025 | AO 关闭只跳过专属校验，启用时核工作模式、来源、电流、故障方式和量程。 | [OUTPUT_CONFIG_AO_OFF_EXCLUDES_AO_ONLY_LIMITS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_1_OUTPUT_CONFIG_AO_OFF_EXCLUDES_AO_ONLY_LIMITS>) · [OUTPUT_CONFIG_AO_MODE_ONE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_2_OUTPUT_CONFIG_AO_MODE_ONE>) · [OUTPUT_CONFIG_AO_MODE_TWO_DESCENDING_RANGE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_3_OUTPUT_CONFIG_AO_MODE_TWO_DESCENDING_RANGE>) · [OUTPUT_CONFIG_AO_INVALID_WORK_MODE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_4_OUTPUT_CONFIG_AO_INVALID_WORK_MODE>) · [OUTPUT_CONFIG_AO_INVALID_CURRENT_MODE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_5_OUTPUT_CONFIG_AO_INVALID_CURRENT_MODE>) · [OUTPUT_CONFIG_AO_INVALID_SOURCE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_6_OUTPUT_CONFIG_AO_INVALID_SOURCE>) · [OUTPUT_CONFIG_AO_INVALID_FAULT_MODE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_7_OUTPUT_CONFIG_AO_INVALID_FAULT_MODE>) · [OUTPUT_CONFIG_AO_INVALID_INITIAL_CURRENT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_8_OUTPUT_CONFIG_AO_INVALID_INITIAL_CURRENT>) · [OUTPUT_CONFIG_AO_INVALID_FAULT_CURRENT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_9_OUTPUT_CONFIG_AO_INVALID_FAULT_CURRENT>) · [OUTPUT_CONFIG_AO_EQUAL_RANGE_ENDPOINTS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_10_OUTPUT_CONFIG_AO_EQUAL_RANGE_ENDPOINTS>) |
| SWSR-DSM-021、SWSR-DSM-053 | 四路继电器按渠道返回不兼容的第一个字段，输入范围含两个越界端。 | [OUTPUT_CONFIG_RELAY_INVALID_WORK](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_11_OUTPUT_CONFIG_RELAY_INVALID_WORK>) · [OUTPUT_CONFIG_RELAY_INVALID_SOURCE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_12_OUTPUT_CONFIG_RELAY_INVALID_SOURCE>) · [OUTPUT_CONFIG_RELAY_INVALID_CONTACT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_13_OUTPUT_CONFIG_RELAY_INVALID_CONTACT>) · [OUTPUT_CONFIG_RELAY_INVALID_ALARM](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_14_OUTPUT_CONFIG_RELAY_INVALID_ALARM>) · [OUTPUT_CONFIG_RELAY_INVALID_DIGITAL_LOW](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_15_OUTPUT_CONFIG_RELAY_INVALID_DIGITAL_LOW>) · [OUTPUT_CONFIG_RELAY_INVALID_ERROR](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_16_OUTPUT_CONFIG_RELAY_INVALID_ERROR>) · [OUTPUT_CONFIG_RELAY_INVALID_DAMPING](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_17_OUTPUT_CONFIG_RELAY_INVALID_DAMPING>) · [OUTPUT_CONFIG_RELAY_INVALID_CLEAR](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_18_OUTPUT_CONFIG_RELAY_INVALID_CLEAR>) · [OUTPUT_CONFIG_RELAY_INVALID_DIGITAL_HIGH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_49_OUTPUT_CONFIG_RELAY_INVALID_DIGITAL_HIGH>) |
| SWSR-DSM-021、SWSR-DSM-053 | 核四级阈值及回差的原浮点顺序、舍入、零、非有限值、过大位移及 int32 边界。 | [OUTPUT_CONFIG_RELAY_HH_NAN](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_19_OUTPUT_CONFIG_RELAY_HH_NAN>) · [OUTPUT_CONFIG_RELAY_H_INF](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_20_OUTPUT_CONFIG_RELAY_H_INF>) · [OUTPUT_CONFIG_RELAY_L_NAN](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_21_OUTPUT_CONFIG_RELAY_L_NAN>) · [OUTPUT_CONFIG_RELAY_LL_INF](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_22_OUTPUT_CONFIG_RELAY_LL_INF>) · [OUTPUT_CONFIG_RELAY_HYST_INF](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_23_OUTPUT_CONFIG_RELAY_HYST_INF>) · [OUTPUT_CONFIG_NEGATIVE_HYSTERESIS_BELOW_RESOLUTION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_24_OUTPUT_CONFIG_NEGATIVE_HYSTERESIS_BELOW_RESOLUTION>) · [OUTPUT_CONFIG_RAW_REVERSAL_HIDDEN_AFTER_ROUNDING](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_25_OUTPUT_CONFIG_RAW_REVERSAL_HIDDEN_AFTER_ROUNDING>) · [OUTPUT_CONFIG_NEGATIVE_THRESHOLD_ORDER](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_26_OUTPUT_CONFIG_NEGATIVE_THRESHOLD_ORDER>) · [OUTPUT_CONFIG_HALF_AWAY_FROM_ZERO_AND_SIGNED_ZERO](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_27_OUTPUT_CONFIG_HALF_AWAY_FROM_ZERO_AND_SIGNED_ZERO>) · [OUTPUT_CONFIG_SUBNORMAL_AND_TINY_NORMAL_QUANTIZE_ZERO](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_28_OUTPUT_CONFIG_SUBNORMAL_AND_TINY_NORMAL_QUANTIZE_ZERO>) · [OUTPUT_CONFIG_EXACT_LARGE_NORMAL](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_29_OUTPUT_CONFIG_EXACT_LARGE_NORMAL>) · [OUTPUT_CONFIG_LAST_REPRESENTABLE_BINARY32_NEAR_INT_LIMIT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_30_OUTPUT_CONFIG_LAST_REPRESENTABLE_BINARY32_NEAR_INT_LIMIT>) · [OUTPUT_CONFIG_NEXT_BINARY32_EXCEEDS_INT_LIMIT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_31_OUTPUT_CONFIG_NEXT_BINARY32_EXCEEDS_INT_LIMIT>) · [OUTPUT_CONFIG_LARGE_SHIFT_REJECTED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_32_OUTPUT_CONFIG_LARGE_SHIFT_REJECTED>) |
| SWSR-DSM-021、SWSR-DSM-053 | 拒绝提交未完成、冗余退化、封印损坏、测量配置异值和无效提交代次。 | [OUTPUT_CONFIG_SAME_GENERATION_DIFFERENT_MEASUREMENT_RAW](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_33_OUTPUT_CONFIG_SAME_GENERATION_DIFFERENT_MEASUREMENT_RAW>) · [OUTPUT_CONFIG_BAD_SHARED_SEAL_PRECEDES_INVALID_AO](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_34_OUTPUT_CONFIG_BAD_SHARED_SEAL_PRECEDES_INVALID_AO>) · [OUTPUT_CONFIG_SAVE_PENDING](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_35_OUTPUT_CONFIG_SAVE_PENDING>) · [OUTPUT_CONFIG_DEGRADED_REDUNDANCY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_36_OUTPUT_CONFIG_DEGRADED_REDUNDANCY>) · [OUTPUT_CONFIG_MEASUREMENT_VALUE_OUTSIDE_RANGE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_37_OUTPUT_CONFIG_MEASUREMENT_VALUE_OUTSIDE_RANGE>) · [OUTPUT_CONFIG_GENERATION_ZERO_DENIED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_38_OUTPUT_CONFIG_GENERATION_ZERO_DENIED>) · [OUTPUT_CONFIG_GENERATION_MAX_DENIED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_39_OUTPUT_CONFIG_GENERATION_MAX_DENIED>) |
| SWSR-DSM-021、SWSR-DSM-025、SWSR-DSM-053 | 已冻结值被修改或换用不同测量快照后，拒绝继续使用。 | [OUTPUT_CONFIG_CHANGED_FROZEN_VALUE_REFUSED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_40_OUTPUT_CONFIG_CHANGED_FROZEN_VALUE_REFUSED>) · [OUTPUT_CONFIG_BAD_INVERSE_REFUSED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_41_OUTPUT_CONFIG_BAD_INVERSE_REFUSED>) · [OUTPUT_CONFIG_VALID_BUT_DIFFERENT_MEASUREMENT_GENERATION_REFUSED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_42_OUTPUT_CONFIG_VALID_BUT_DIFFERENT_MEASUREMENT_GENERATION_REFUSED>) · [OUTPUT_CONFIG_BAD_MEASUREMENT_CRC_REFUSED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_43_OUTPUT_CONFIG_BAD_MEASUREMENT_CRC_REFUSED>) |
| SWSR-DSM-053 | 空参数及对象重叠按约定拒绝，检查独立输出归零和重叠内存保留。 | [OUTPUT_CONFIG_NULL_SOURCE_CLEARS_INDEPENDENT_OUTPUT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_44_OUTPUT_CONFIG_NULL_SOURCE_CLEARS_INDEPENDENT_OUTPUT>) · [OUTPUT_CONFIG_NULL_MEASUREMENT_CLEARS_INDEPENDENT_OUTPUT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_45_OUTPUT_CONFIG_NULL_MEASUREMENT_CLEARS_INDEPENDENT_OUTPUT>) · [OUTPUT_CONFIG_NULL_OUTPUT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_46_OUTPUT_CONFIG_NULL_OUTPUT>) · [OUTPUT_CONFIG_SOURCE_ALIAS_PRESERVES_UNION_BYTES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_47_OUTPUT_CONFIG_SOURCE_ALIAS_PRESERVES_UNION_BYTES>) · [OUTPUT_CONFIG_MEASUREMENT_ALIAS_PRESERVES_UNION_BYTES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/full-report.html#TestCase_48_OUTPUT_CONFIG_MEASUREMENT_ALIAS_PRESERVES_UNION_BYTES>) |
| SWSR-DSM-053 | 有限二进制浮点原始阈值的数值顺序 | [OUTPUT_ORDER_BASIS_01](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/basis/full-report.html#TestCase_50_OUTPUT_ORDER_BASIS_01>) · [OUTPUT_ORDER_BASIS_02](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/basis/full-report.html#TestCase_51_OUTPUT_ORDER_BASIS_02>) · [OUTPUT_ORDER_BASIS_03](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/basis/full-report.html#TestCase_52_OUTPUT_ORDER_BASIS_03>) |

- [逐例结构化追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/requirement-case-trace.json>) · [原始比较与覆盖](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-config-20261126-r1/native-coverage/invocation.json>)

## 工程入口启动资格、端口动作与运行核联测

工程入口连接真实安全运行核、定频算法、截止时间和 CRC。主机装置控制板端授票、传感器回执、硬件状态与时间。本段关联 021、024、030、053 的局部软件条件，实体动作与台架证据继续单列。

| 需求 | 主机验证子条件 | VectorCAST 原生用例 |
| --- | --- | --- |
| SWSR-DSM-021、SWSR-DSM-053 | 线程约束、运行核状态、所需端口和会话来源先于动作提交校验。 | [ENTRY_REJECT_ISR](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/native/full-report.html#TestCase_1_ENTRY_REJECT_ISR>) · [ENTRY_REJECT_PRIMASK](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/native/full-report.html#TestCase_2_ENTRY_REJECT_PRIMASK>) · [ENTRY_REJECT_BASEPRI](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/native/full-report.html#TestCase_3_ENTRY_REJECT_BASEPRI>) · [ENTRY_REJECT_FAULTMASK](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/native/full-report.html#TestCase_4_ENTRY_REJECT_FAULTMASK>) · [ENTRY_EARLY_REJECTION_THEN_VALID_START](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/native/full-report.html#TestCase_5_ENTRY_EARLY_REJECTION_THEN_VALID_START>) · [ENTRY_INIT_REJECTS_NON_IDLE_KERNEL](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/native/full-report.html#TestCase_6_ENTRY_INIT_REJECTS_NON_IDLE_KERNEL>) · [ENTRY_NO_PORT_BINDING](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/native/full-report.html#TestCase_7_ENTRY_NO_PORT_BINDING>) · [ENTRY_REQUIRED_CAPTURE_PORT_MISSING](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/native/full-report.html#TestCase_8_ENTRY_REQUIRED_CAPTURE_PORT_MISSING>) · [ENTRY_PROFILE_ADMISSION_PRECEDES_CAPTURE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/native/full-report.html#TestCase_9_ENTRY_PROFILE_ADMISSION_PRECEDES_CAPTURE>) · [ENTRY_CLOCK_UNAVAILABLE_PRECEDES_CAPTURE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/native/full-report.html#TestCase_10_ENTRY_CLOCK_UNAVAILABLE_PRECEDES_CAPTURE>) |
| SWSR-DSM-021、SWSR-DSM-030、SWSR-DSM-053 | 捕获配置、真实运行核预演和资源票据的失败规则，检查保留清理责任及首个错误。 | [ENTRY_CAPTURE_FAILURE_PRECEDES_ACQUIRE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/native/full-report.html#TestCase_11_ENTRY_CAPTURE_FAILURE_PRECEDES_ACQUIRE>) · [ENTRY_REAL_RUNTIME_CONFIG_REJECTION_PRECEDES_ACQUIRE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/native/full-report.html#TestCase_12_ENTRY_REAL_RUNTIME_CONFIG_REJECTION_PRECEDES_ACQUIRE>) · [ENTRY_ACQUIRE_REFUSAL_WITHOUT_A_TICKET](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/native/full-report.html#TestCase_13_ENTRY_ACQUIRE_REFUSAL_WITHOUT_A_TICKET>) · [ENTRY_UNKNOWN_ACQUIRE_RETAINS_TICKET_AND_DEBT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/native/full-report.html#TestCase_14_ENTRY_UNKNOWN_ACQUIRE_RETAINS_TICKET_AND_DEBT>) · [ENTRY_INVALID_TICKET_RETAINS_DEBT_WITHOUT_PERMISSION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/native/full-report.html#TestCase_15_ENTRY_INVALID_TICKET_RETAINS_DEBT_WITHOUT_PERMISSION>) · [ENTRY_CLOCK_REVERSED_AFTER_ACQUIRE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/native/full-report.html#TestCase_16_ENTRY_CLOCK_REVERSED_AFTER_ACQUIRE>) · [ENTRY_CONFIG_CHANGED_CLEANUP_TICKET_RETAINED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/native/full-report.html#TestCase_17_ENTRY_CONFIG_CHANGED_CLEANUP_TICKET_RETAINED>) · [ENTRY_LOST_AUTHORITY_PRECEDES_CONFIG_DIAGNOSIS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/native/full-report.html#TestCase_18_ENTRY_LOST_AUTHORITY_PRECEDES_CONFIG_DIAGNOSIS>) |
| SWSR-DSM-021、SWSR-DSM-024、SWSR-DSM-030 | 同票同动作限制、重复启动、先收到停止或到达动作截止时拒绝进一步提交。 | [ENTRY_NORMAL_START_FOREIGN_ACTION_AND_REPEAT_REJECTED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/native/full-report.html#TestCase_19_ENTRY_NORMAL_START_FOREIGN_ACTION_AND_REPEAT_REJECTED>) · [ENTRY_STOP_OBSERVED_BEFORE_SENSOR_START](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/native/full-report.html#TestCase_20_ENTRY_STOP_OBSERVED_BEFORE_SENSOR_START>) · [ENTRY_EXACT_DEADLINE_DURING_ACQUIRE_DENIES_SENSOR_WRITE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/native/full-report.html#TestCase_21_ENTRY_EXACT_DEADLINE_DURING_ACQUIRE_DENIES_SENSOR_WRITE>) · [ENTRY_FOREIGN_CANCELLATION_CONTEXT_REFUSED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/native/full-report.html#TestCase_27_ENTRY_FOREIGN_CANCELLATION_CONTEXT_REFUSED>) |
| SWSR-DSM-024、SWSR-DSM-030、SWSR-DSM-053 | 动作提交失败推进 TRIP，同号同类回执进入搜索，异号和晚回执拒绝，保留首个 CRC 故障。 | [ENTRY_REFUSED_BEGIN_ADVANCES_ORIGINAL_TRIP_WITHOUT_RETRY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/native/full-report.html#TestCase_22_ENTRY_REFUSED_BEGIN_ADVANCES_ORIGINAL_TRIP_WITHOUT_RETRY>) · [ENTRY_MATCHING_START_RECEIPT_ENTERS_SEARCH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/native/full-report.html#TestCase_23_ENTRY_MATCHING_START_RECEIPT_ENTERS_SEARCH>) · [ENTRY_FOREIGN_ACTION_RECEIPT_TRIPS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/native/full-report.html#TestCase_24_ENTRY_FOREIGN_ACTION_RECEIPT_TRIPS>) · [ENTRY_POST_POLL_CLOCK_AT_DEADLINE_DISCARDS_RECEIPT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/native/full-report.html#TestCase_25_ENTRY_POST_POLL_CLOCK_AT_DEADLINE_DISCARDS_RECEIPT>) · [ENTRY_FIRST_SENSOR_CRC_SURVIVES_LATER_OUTPUT_FAULT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/native/full-report.html#TestCase_26_ENTRY_FIRST_SENSOR_CRC_SURVIVES_LATER_OUTPUT_FAULT>) |

- [逐例结构化追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/requirement-case-trace.json>) · [原始比较与覆盖](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-entry-20261126-r1/native/invocation.json>)

## SSC1 运动确认与样本交付顺序复验

SSC1 测试快照 78406bfb091b。 现行快照 9cbc19956801 增加停机诊断记录及统一 SSC1 帧编解码，现行版本尚需复验。 五条直接运行运动确认排序函数，四条将排序结果及样本序列送入真实运行核。另外五条使用完整帧检验规则集 2 环路状态与原 R02 保留。同版重跑原 SSC1 帧、失联及重新武装用例。实体串口和真实运动仍由相应台架场景取证。

| 需求 | 主机验证子条件 | VectorCAST 原生用例 |
| --- | --- | --- |
| SWSR-DSM-030、SWSR-DSM-041、SWSR-DSM-053 | 运动确认前及同一时刻暂缓回执，更晚样本采用首次确认时刻，下一动作重新记录。 | [SSC1_MOTION_BEFORE_CONFIRMATION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-motion-handoff-20261126-r1/native/full-report.html#TestCase_36_SSC1_MOTION_BEFORE_CONFIRMATION>) · [SSC1_MOTION_EQUAL_TO_CONFIRMATION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-motion-handoff-20261126-r1/native/full-report.html#TestCase_37_SSC1_MOTION_EQUAL_TO_CONFIRMATION>) · [SSC1_MOTION_AFTER_FIRST_CONFIRMATION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-motion-handoff-20261126-r1/native/full-report.html#TestCase_38_SSC1_MOTION_AFTER_FIRST_CONFIRMATION>) · [SSC1_MOTION_NEXT_ACTION_USES_NEW_CONFIRMATION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-motion-handoff-20261126-r1/native/full-report.html#TestCase_39_SSC1_MOTION_NEXT_ACTION_USES_NEW_CONFIRMATION>) · [SSC1_MOTION_LARGE_TIMESTAMP_ORDER](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-motion-handoff-20261126-r1/native/full-report.html#TestCase_40_SSC1_MOTION_LARGE_TIMESTAMP_ORDER>) |
| SWSR-DSM-030、SWSR-DSM-041、SWSR-DSM-053 | 真实运行核先观察动作前旧帧，等到新帧后推进控制。倒置交付会使旧帧进入故障路径。 | [SSC1_MOTION_OLD_ORDER_CAUSES_INVALID_SAMPLE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-motion-handoff-20261126-r1/native/full-report.html#TestCase_41_SSC1_MOTION_OLD_ORDER_CAUSES_INVALID_SAMPLE>) · [SSC1_MOTION_DRAIN_OLD_THEN_ADVANCE_FRESH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-motion-handoff-20261126-r1/native/full-report.html#TestCase_42_SSC1_MOTION_DRAIN_OLD_THEN_ADVANCE_FRESH>) |
| SWSR-DSM-024、SWSR-DSM-041、SWSR-DSM-053 | 缺失中间序号依然触发样本故障，等待样本保留原运动截止。 | [SSC1_MOTION_EQUAL_TIME_AND_MISSING_COUNTER_STILL_FAULT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-motion-handoff-20261126-r1/native/full-report.html#TestCase_43_SSC1_MOTION_EQUAL_TIME_AND_MISSING_COUNTER_STILL_FAULT>) · [SSC1_MOTION_WAITING_DOES_NOT_EXTEND_MOVE_DEADLINE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-motion-handoff-20261126-r1/native/full-report.html#TestCase_44_SSC1_MOTION_WAITING_DOES_NOT_EXTEND_MOVE_DEADLINE>) |
| SWSR-DSM-012、SWSR-DSM-041、SWSR-DSM-053 | 规则集 2 的 SSC1 帧接受环路 00 和 01，保留原 R02 和频率。10、11 和同时存在供电异常仍拒绝发布。 | [SSC1_LOOP_00_PUBLISHES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-motion-handoff-20261126-r1/native/full-report.html#TestCase_45_SSC1_LOOP_00_PUBLISHES>) · [SSC1_LOOP_01_PRESERVES_RAW_R02](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-motion-handoff-20261126-r1/native/full-report.html#TestCase_46_SSC1_LOOP_01_PRESERVES_RAW_R02>) · [SSC1_LOOP_10_REJECTS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-motion-handoff-20261126-r1/native/full-report.html#TestCase_47_SSC1_LOOP_10_REJECTS>) · [SSC1_LOOP_11_REJECTS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-motion-handoff-20261126-r1/native/full-report.html#TestCase_48_SSC1_LOOP_11_REJECTS>) · [SSC1_LOOP_01_WITH_POWER_FAULT_REJECTS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-motion-handoff-20261126-r1/native/full-report.html#TestCase_49_SSC1_LOOP_01_WITH_POWER_FAULT_REJECTS>) |

- [新增用例逐例追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-motion-handoff-20261126-r1/requirement-case-trace.json>) · [原始比较与覆盖](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-motion-handoff-20261126-r1/native/invocation.json>)

## 工程版平台接线、撤销及权限路径

工程版平台接入原生运行 45 条，720 项比较通过。 同一环境补充九种动作枚举用例，已采用基本路径生成的 1 个有效输入，共新增 1 条语句和 3 个分支结果。合并报告为 54 条、729 项比较全部通过。 运行覆盖测试快照 7ab2560994b5，现行版本有 3 份依赖需复验。

| 需求 | 主机验证子条件 | VectorCAST 原生用例 |
| --- | --- | --- |
| SWSR-DSM-021、SWSR-DSM-053 | 线程限制、初始化和不同端口身份，时限边界，以及未完成接线时保持未绑定。 | [PLATFORM_BIND_ALL_CALLBACKS_IN_ORDER](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_1_PLATFORM_BIND_ALL_CALLBACKS_IN_ORDER>) · [PLATFORM_BIND_NULL_CONTEXT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_2_PLATFORM_BIND_NULL_CONTEXT>) · [PLATFORM_BIND_NULL_CONFIG](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_3_PLATFORM_BIND_NULL_CONFIG>) · [PLATFORM_BIND_ALREADY_INITIALIZED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_4_PLATFORM_BIND_ALREADY_INITIALIZED>) · [PLATFORM_BIND_REFUSES_ISR](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_5_PLATFORM_BIND_REFUSES_ISR>) · [PLATFORM_BIND_REFUSES_PRIMASK](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_6_PLATFORM_BIND_REFUSES_PRIMASK>) · [PLATFORM_BIND_REFUSES_BASEPRI](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_7_PLATFORM_BIND_REFUSES_BASEPRI>) · [PLATFORM_BIND_REFUSES_FAULTMASK](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_8_PLATFORM_BIND_REFUSES_FAULTMASK>) · [PLATFORM_BIND_REFUSES_MISSING_MOTION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_9_PLATFORM_BIND_REFUSES_MISSING_MOTION>) · [PLATFORM_BIND_REFUSES_MISSING_TRIP](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_10_PLATFORM_BIND_REFUSES_MISSING_TRIP>) · [PLATFORM_BIND_REFUSES_TRIP_CLOCK_IDENTITY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_11_PLATFORM_BIND_REFUSES_TRIP_CLOCK_IDENTITY>) · [PLATFORM_BIND_REFUSES_RESTORE_SENSOR_IDENTITY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_12_PLATFORM_BIND_REFUSES_RESTORE_SENSOR_IDENTITY>) · [PLATFORM_BIND_REFUSES_MISSING_MEASUREMENT_PERMISSION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_13_PLATFORM_BIND_REFUSES_MISSING_MEASUREMENT_PERMISSION>) · [PLATFORM_BIND_REFUSES_MISSING_MOTION_POLICY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_14_PLATFORM_BIND_REFUSES_MISSING_MOTION_POLICY>) · [PLATFORM_BIND_REFUSES_ZERO_ACTION_LIMIT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_15_PLATFORM_BIND_REFUSES_ZERO_ACTION_LIMIT>) · [PLATFORM_BIND_REFUSES_AGE_OVER_SAMPLE_LIMIT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_16_PLATFORM_BIND_REFUSES_AGE_OVER_SAMPLE_LIMIT>) · [PLATFORM_BIND_AGE_EQUALS_SAMPLE_LIMIT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_17_PLATFORM_BIND_AGE_EQUALS_SAMPLE_LIMIT>) · [PLATFORM_BIND_OUTPUT_REFUSAL](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_18_PLATFORM_BIND_OUTPUT_REFUSAL>) · [PLATFORM_BIND_ENGINE_REFUSAL](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_19_PLATFORM_BIND_ENGINE_REFUSAL>) · [PLATFORM_BIND_CANCELLATION_REFUSAL](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_20_PLATFORM_BIND_CANCELLATION_REFUSAL>) · [PLATFORM_BIND_REFUSES_SELF_AUTHORITY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_21_PLATFORM_BIND_REFUSES_SELF_AUTHORITY>) · [PLATFORM_BIND_REFUSES_FOREIGN_MOTION_AUTHORITY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_22_PLATFORM_BIND_REFUSES_FOREIGN_MOTION_AUTHORITY>) · [PLATFORM_BIND_REFUSES_UNINITIALIZED_RESTORE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_23_PLATFORM_BIND_REFUSES_UNINITIALIZED_RESTORE>) · [PLATFORM_BIND_REFUSES_FOREIGN_TRIP_INPUT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_24_PLATFORM_BIND_REFUSES_FOREIGN_TRIP_INPUT>) |
| SWSR-DSM-024、SWSR-DSM-030、SWSR-DSM-041 | 同票撤销输入和结果，保留已提交启动责任及停流前仍需的监控。 | [PLATFORM_WITHDRAW_INPUT_RESULT_AND_MONITOR](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_25_PLATFORM_WITHDRAW_INPUT_RESULT_AND_MONITOR>) · [PLATFORM_WITHDRAW_WRONG_GENERATION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_26_PLATFORM_WITHDRAW_WRONG_GENERATION>) · [PLATFORM_WITHDRAW_FROM_ISR](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_27_PLATFORM_WITHDRAW_FROM_ISR>) · [PLATFORM_WITHDRAW_PRESERVES_SUBMITTED_START](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_28_PLATFORM_WITHDRAW_PRESERVES_SUBMITTED_START>) · [PLATFORM_WITHDRAW_PRESERVES_IN_FLIGHT_STOP_MONITOR](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_29_PLATFORM_WITHDRAW_PRESERVES_IN_FLIGHT_STOP_MONITOR>) |
| SWSR-DSM-024、SWSR-DSM-030、SWSR-DSM-053 | 撤销错误的归并、服务不可用、无输入会话和失权边界。 | [PLATFORM_WITHDRAW_RAW_OUTPUT_ERROR_FAILS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_30_PLATFORM_WITHDRAW_RAW_OUTPUT_ERROR_FAILS>) · [PLATFORM_WITHDRAW_INPUT_FAILURE_PROPAGATES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_31_PLATFORM_WITHDRAW_INPUT_FAILURE_PROPAGATES>) · [PLATFORM_WITHDRAW_INPUT_PENDING_PRECEDES_OUTPUT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_32_PLATFORM_WITHDRAW_INPUT_PENDING_PRECEDES_OUTPUT>) · [PLATFORM_WITHDRAW_OUTPUT_PENDING_PROPAGATES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_33_PLATFORM_WITHDRAW_OUTPUT_PENDING_PROPAGATES>) · [PLATFORM_WITHDRAW_SERVICE_UNAVAILABLE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_34_PLATFORM_WITHDRAW_SERVICE_UNAVAILABLE>) · [PLATFORM_WITHDRAW_ALREADY_IDLE_MONITOR](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_35_PLATFORM_WITHDRAW_ALREADY_IDLE_MONITOR>) · [PLATFORM_WITHDRAW_INPUT_NEVER_PUBLISHED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_36_PLATFORM_WITHDRAW_INPUT_NEVER_PUBLISHED>) · [PLATFORM_WITHDRAW_INPUT_ACTIVITY_MISSING](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_37_PLATFORM_WITHDRAW_INPUT_ACTIVITY_MISSING>) · [PLATFORM_WITHDRAW_NULL_CONTEXT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_38_PLATFORM_WITHDRAW_NULL_CONTEXT>) · [PLATFORM_WITHDRAW_NULL_TICKET](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_39_PLATFORM_WITHDRAW_NULL_TICKET>) · [PLATFORM_WITHDRAW_AUTHORITY_MISSING](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_40_PLATFORM_WITHDRAW_AUTHORITY_MISSING>) · [PLATFORM_WITHDRAW_UNBOUND](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_41_PLATFORM_WITHDRAW_UNBOUND>) |
| SWSR-DSM-024、SWSR-DSM-030、SWSR-DSM-053 | 同票持有权通过后才调用输出维护，拒绝异票和已失效的持有权。 | [PLATFORM_MAINTENANCE_CURRENT_HOLDER](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_42_PLATFORM_MAINTENANCE_CURRENT_HOLDER>) · [PLATFORM_MAINTENANCE_HOLD_REFUSED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_43_PLATFORM_MAINTENANCE_HOLD_REFUSED>) · [PLATFORM_MAINTENANCE_OUTPUT_FAILED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_44_PLATFORM_MAINTENANCE_OUTPUT_FAILED>) · [PLATFORM_MAINTENANCE_FOREIGN_TICKET](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_45_PLATFORM_MAINTENANCE_FOREIGN_TICKET>) |
| SWSR-DSM-024、SWSR-DSM-030 | 区分四类收容动作与五类其他动作。 | [PLATFORM_ACTION_NONE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_46_PLATFORM_ACTION_NONE>) · [PLATFORM_ACTION_SENSOR_START](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_47_PLATFORM_ACTION_SENSOR_START>) · [PLATFORM_ACTION_MOTION_MOVE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_48_PLATFORM_ACTION_MOTION_MOVE>) · [PLATFORM_ACTION_MOTION_STOP](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_49_PLATFORM_ACTION_MOTION_STOP>) · [PLATFORM_ACTION_RESULT_PUBLISH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_50_PLATFORM_ACTION_RESULT_PUBLISH>) · [PLATFORM_ACTION_RESULT_INVALIDATE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_51_PLATFORM_ACTION_RESULT_INVALIDATE>) · [PLATFORM_ACTION_SENSOR_STOP](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_52_PLATFORM_ACTION_SENSOR_STOP>) · [PLATFORM_ACTION_RESTORE_READY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_53_PLATFORM_ACTION_RESTORE_READY>) · [PLATFORM_ACTION_TRIP](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/basis/full-report.html#TestCase_54_PLATFORM_ACTION_TRIP>) |

- [逐例追溯和原始比较](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-platform-20261126-r1/requirement-case-trace.json>)

## 四路安全继电器参与要求的回归对照

用例将 DO1 工作方式设为关闭，其余输入沿用原定义。按已确认需求应拒绝该配置，实测配置构造成功，测量资格检查也返回有效。该差异发生在软件配置准入层。

| 需求 | 验证对象 | VectorCAST 记录 |
| --- | --- | --- |
| SWSR-DSM-021、SWSR-DSM-025 | DO1 设为关闭时的输出配置构造与测量资格 | [OUTPUT_CONFIG_RELAY_INVALID_WORK](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-participation-20261126-r1/native/full-report.html#TestCase_42_OUTPUT_CONFIG_RELAY_INVALID_WORK>) |

- [确认记录和原始逐项比较](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-participation-20261126-r1/relay-requirement-readback.json>)

## CPU2 串口写入适配的局部防御路径

无效参数拒绝、串口错误映射为 SWSR-DSM-053 提供局部主机证据。

- [SYS_WRITE_BINARY_SINGLE_CALL](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-syswrite-20261126-r1/native/full-report.html#TestCase_1_SYS_WRITE_BINARY_SINGLE_CALL>) · [SYS_WRITE_UART_ERROR_SETS_EIO](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-syswrite-20261126-r1/native/full-report.html#TestCase_2_SYS_WRITE_UART_ERROR_SETS_EIO>) · [SYS_WRITE_NEGATIVE_LENGTH_SETS_EINVAL](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-syswrite-20261126-r1/native/full-report.html#TestCase_3_SYS_WRITE_NEGATIVE_LENGTH_SETS_EINVAL>) · [SYS_WRITE_NULL_POSITIVE_LENGTH_SETS_EINVAL](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-syswrite-20261126-r1/native/full-report.html#TestCase_4_SYS_WRITE_NULL_POSITIVE_LENGTH_SETS_EINVAL>) · [SYS_WRITE_NULL_ZERO_LENGTH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-syswrite-20261126-r1/native/full-report.html#TestCase_5_SYS_WRITE_NULL_ZERO_LENGTH>) · [SYS_WRITE_NONNULL_ZERO_LENGTH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-syswrite-20261126-r1/native/full-report.html#TestCase_6_SYS_WRITE_NONNULL_ZERO_LENGTH>) · [SYS_WRITE_FILE_DESCRIPTOR_DOES_NOT_ROUTE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-syswrite-20261126-r1/native/full-report.html#TestCase_7_SYS_WRITE_FILE_DESCRIPTOR_DOES_NOT_ROUTE>)

## CPU2 串口整段发送及错误处理联测

本次记录串口发送隔离、超时参数与异常返回的局部软件路径。现场串口发送和实际时间纳入目标板验证。

| 需求 | 软件检查内容 | VectorCAST 用例 |
| --- | --- | --- |
| SWSR-DSM-053（局部主机证据） | 数据按原字节整段提交，空长度返回零，非法地址和长度不调用串口。 | [DEBUG_UART_WRITE_BINARY_PACKET](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-debug-uart-integration-20261126-r1/native/full-report.html#TestCase_1_DEBUG_UART_WRITE_BINARY_PACKET>) · [DEBUG_UART_WRITE_NULL_ZERO_LENGTH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-debug-uart-integration-20261126-r1/native/full-report.html#TestCase_2_DEBUG_UART_WRITE_NULL_ZERO_LENGTH>) · [DEBUG_UART_DIRECT_NULL_ZERO_LENGTH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-debug-uart-integration-20261126-r1/native/full-report.html#TestCase_3_DEBUG_UART_DIRECT_NULL_ZERO_LENGTH>) · [DEBUG_UART_DIRECT_REFUSES_NEGATIVE_LENGTH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-debug-uart-integration-20261126-r1/native/full-report.html#TestCase_4_DEBUG_UART_DIRECT_REFUSES_NEGATIVE_LENGTH>) · [DEBUG_UART_DIRECT_REFUSES_ABOVE_UINT16_MAX](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-debug-uart-integration-20261126-r1/native/full-report.html#TestCase_5_DEBUG_UART_DIRECT_REFUSES_ABOVE_UINT16_MAX>) · [DEBUG_UART_DIRECT_REFUSES_NULL_POSITIVE_LENGTH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-debug-uart-integration-20261126-r1/native/full-report.html#TestCase_6_DEBUG_UART_DIRECT_REFUSES_NULL_POSITIVE_LENGTH>) · [DEBUG_UART_WRITE_REFUSES_NEGATIVE_LENGTH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-debug-uart-integration-20261126-r1/native/full-report.html#TestCase_24_DEBUG_UART_WRITE_REFUSES_NEGATIVE_LENGTH>) · [DEBUG_UART_WRITE_REFUSES_NULL_DATA](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-debug-uart-integration-20261126-r1/native/full-report.html#TestCase_25_DEBUG_UART_WRITE_REFUSES_NULL_DATA>) |
| SWSR-DSM-053（局部主机证据） | 中断及三种屏蔽状态保持既有丢弃行为，发送调用次数为零。 | [DEBUG_UART_WRITE_DISCARDS_OUTPUT_IN_ISR](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-debug-uart-integration-20261126-r1/native/full-report.html#TestCase_7_DEBUG_UART_WRITE_DISCARDS_OUTPUT_IN_ISR>) · [DEBUG_UART_WRITE_DISCARDS_OUTPUT_IN_PRIMASK](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-debug-uart-integration-20261126-r1/native/full-report.html#TestCase_8_DEBUG_UART_WRITE_DISCARDS_OUTPUT_IN_PRIMASK>) · [DEBUG_UART_WRITE_DISCARDS_OUTPUT_IN_BASEPRI](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-debug-uart-integration-20261126-r1/native/full-report.html#TestCase_9_DEBUG_UART_WRITE_DISCARDS_OUTPUT_IN_BASEPRI>) · [DEBUG_UART_WRITE_DISCARDS_OUTPUT_IN_FAULTMASK](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-debug-uart-integration-20261126-r1/native/full-report.html#TestCase_10_DEBUG_UART_WRITE_DISCARDS_OUTPUT_IN_FAULTMASK>) |
| SWSR-DSM-053（局部主机证据） | 句柄异常、发送忙、底层错误和超时返回失败。正常封装把底层失败映射为 EIO。 | [DEBUG_UART_WRITE_REPORTS_EIO_FOR_WRONG_INSTANCE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-debug-uart-integration-20261126-r1/native/full-report.html#TestCase_11_DEBUG_UART_WRITE_REPORTS_EIO_FOR_WRONG_INSTANCE>) · [DEBUG_UART_WRITE_REPORTS_EIO_FOR_TRANSMITTER_BUSY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-debug-uart-integration-20261126-r1/native/full-report.html#TestCase_12_DEBUG_UART_WRITE_REPORTS_EIO_FOR_TRANSMITTER_BUSY>) · [DEBUG_UART_WRITE_REPORTS_EIO_FOR_ZERO_BAUD](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-debug-uart-integration-20261126-r1/native/full-report.html#TestCase_13_DEBUG_UART_WRITE_REPORTS_EIO_FOR_ZERO_BAUD>) · [DEBUG_UART_WRITE_PROPAGATES_HAL_BUSY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-debug-uart-integration-20261126-r1/native/full-report.html#TestCase_14_DEBUG_UART_WRITE_PROPAGATES_HAL_BUSY>) · [DEBUG_UART_WRITE_PROPAGATES_HAL_ERROR](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-debug-uart-integration-20261126-r1/native/full-report.html#TestCase_15_DEBUG_UART_WRITE_PROPAGATES_HAL_ERROR>) · [DEBUG_UART_WRITE_PROPAGATES_HAL_TIMEOUT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-debug-uart-integration-20261126-r1/native/full-report.html#TestCase_16_DEBUG_UART_WRITE_PROPAGATES_HAL_TIMEOUT>) |
| SWSR-DSM-053（局部主机证据） | 验证向上取整、100 ms 上限、最大长度以及单字符成功和失败。 | [DEBUG_UART_WRITE_ROUNDS_FRACTION_UP](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-debug-uart-integration-20261126-r1/native/full-report.html#TestCase_17_DEBUG_UART_WRITE_ROUNDS_FRACTION_UP>) · [DEBUG_UART_WRITE_BELOW_CAP](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-debug-uart-integration-20261126-r1/native/full-report.html#TestCase_18_DEBUG_UART_WRITE_BELOW_CAP>) · [DEBUG_UART_WRITE_AT_CAP](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-debug-uart-integration-20261126-r1/native/full-report.html#TestCase_19_DEBUG_UART_WRITE_AT_CAP>) · [DEBUG_UART_WRITE_CLAMPS_ABOVE_CAP](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-debug-uart-integration-20261126-r1/native/full-report.html#TestCase_20_DEBUG_UART_WRITE_CLAMPS_ABOVE_CAP>) · [DEBUG_UART_WRITE_UINT16_MAX](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-debug-uart-integration-20261126-r1/native/full-report.html#TestCase_21_DEBUG_UART_WRITE_UINT16_MAX>) · [DEBUG_UART_PUTCHAR_SENDS_LOW_BYTE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-debug-uart-integration-20261126-r1/native/full-report.html#TestCase_22_DEBUG_UART_PUTCHAR_SENDS_LOW_BYTE>) · [DEBUG_UART_PUTCHAR_ERROR_IS_EOF](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-debug-uart-integration-20261126-r1/native/full-report.html#TestCase_23_DEBUG_UART_PUTCHAR_ERROR_IS_EOF>) |

## CPU2 串口接收恢复端口映射

返回值验证止于恢复队列的映射与拒绝判断。实际故障处理、DMA 重试和目标时序继续按相应场景取证。

| 追溯项 | 软件检查内容 | VectorCAST 用例 |
| --- | --- | --- |
| 恢复端口接口 | USART1、USART2、UART4、UART5 与恢复索引 0 至 3 双向对应 | [UART_RECOVERY_USART1](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-recovery-map-20261126-r1/native/full-report.html#TestCase_33_UART_RECOVERY_USART1>) · [UART_RECOVERY_USART2](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-recovery-map-20261126-r1/native/full-report.html#TestCase_34_UART_RECOVERY_USART2>) · [UART_RECOVERY_UART4](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-recovery-map-20261126-r1/native/full-report.html#TestCase_35_UART_RECOVERY_UART4>) · [UART_RECOVERY_UART5](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-recovery-map-20261126-r1/native/full-report.html#TestCase_36_UART_RECOVERY_UART5>) · [UART_RECOVERY_INDEX_0](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-recovery-map-20261126-r1/native/full-report.html#TestCase_26_UART_RECOVERY_INDEX_0>) · [UART_RECOVERY_INDEX_1](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-recovery-map-20261126-r1/native/full-report.html#TestCase_27_UART_RECOVERY_INDEX_1>) · [UART_RECOVERY_INDEX_2](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-recovery-map-20261126-r1/native/full-report.html#TestCase_28_UART_RECOVERY_INDEX_2>) · [UART_RECOVERY_INDEX_3](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-recovery-map-20261126-r1/native/full-report.html#TestCase_29_UART_RECOVERY_INDEX_3>) |
| SWSR-DSM-053 局部证据 | 空句柄、空实例、未纳入的 USART3 和越界索引返回无效值 | [UART_RECOVERY_NULL_HANDLE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-recovery-map-20261126-r1/native/full-report.html#TestCase_32_UART_RECOVERY_NULL_HANDLE>) · [UART_RECOVERY_NULL_INSTANCE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-recovery-map-20261126-r1/native/full-report.html#TestCase_38_UART_RECOVERY_NULL_INSTANCE>) · [UART_RECOVERY_UNSUPPORTED_USART3](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-recovery-map-20261126-r1/native/full-report.html#TestCase_37_UART_RECOVERY_UNSUPPORTED_USART3>) · [UART_RECOVERY_INDEX_4](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-recovery-map-20261126-r1/native/full-report.html#TestCase_30_UART_RECOVERY_INDEX_4>) · [UART_RECOVERY_INDEX_255](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-recovery-map-20261126-r1/native/full-report.html#TestCase_31_UART_RECOVERY_INDEX_255>) |

## CPU2 串口接收故障和退避恢复

SWSR-DSM-053 的局部防御行为证据。主机受控时钟驱动实际恢复函数。完整硬件故障动作和响应预算继续按台架验收。

| 软件子条件 | VectorCAST 用例 |
| --- | --- |
| DMA 启动失败维持 IDLE 关闭，合法启动才开启 | [UART_DMA_RESTART_UART5](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-dma-recovery-20261126-r1/native/full-report.html#TestCase_42_UART_DMA_RESTART_UART5>) · [UART_DMA_START_BUSY_LEAVES_IDLE_OFF](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-dma-recovery-20261126-r1/native/full-report.html#TestCase_45_UART_DMA_START_BUSY_LEAVES_IDLE_OFF>) · [UART_DMA_START_ERROR_LEAVES_IDLE_OFF](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-dma-recovery-20261126-r1/native/full-report.html#TestCase_46_UART_DMA_START_ERROR_LEAVES_IDLE_OFF>) · [UART_DMA_START_TIMEOUT_LEAVES_IDLE_OFF](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-dma-recovery-20261126-r1/native/full-report.html#TestCase_47_UART_DMA_START_TIMEOUT_LEAVES_IDLE_OFF>) |
| 到期重试、跨回绕与再次失败的退避 | [UART_DMA_RETRY_BEFORE_DEADLINE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-dma-recovery-20261126-r1/native/full-report.html#TestCase_53_UART_DMA_RETRY_BEFORE_DEADLINE>) · [UART_DMA_RETRY_AT_DEADLINE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-dma-recovery-20261126-r1/native/full-report.html#TestCase_54_UART_DMA_RETRY_AT_DEADLINE>) · [UART_DMA_WRAP_RETRY_BEFORE_DEADLINE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-dma-recovery-20261126-r1/native/full-report.html#TestCase_57_UART_DMA_WRAP_RETRY_BEFORE_DEADLINE>) · [UART_DMA_WRAP_RETRY_AT_DEADLINE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-dma-recovery-20261126-r1/native/full-report.html#TestCase_58_UART_DMA_WRAP_RETRY_AT_DEADLINE>) · [UART_DMA_SECOND_FAILURE_RESTARTS_BACKOFF](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-dma-recovery-20261126-r1/native/full-report.html#TestCase_59_UART_DMA_SECOND_FAILURE_RESTARTS_BACKOFF>) · [UART_DMA_SECOND_DEADLINE_RESTARTS_RX](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-dma-recovery-20261126-r1/native/full-report.html#TestCase_60_UART_DMA_SECOND_DEADLINE_RESTARTS_RX>) |
| 检测端挂起 PendSV，发送期间不切换接收方向 | [UART_DMA_POLL_HANDS_OFF_TO_PENDSV](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-dma-recovery-20261126-r1/native/full-report.html#TestCase_61_UART_DMA_POLL_HANDS_OFF_TO_PENDSV>) · [UART_DMA_POLL_SKIPS_TX_BUSY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-dma-recovery-20261126-r1/native/full-report.html#TestCase_51_UART_DMA_POLL_SKIPS_TX_BUSY>) · [UART_DMA_RETRY_DEFERRED_WHILE_TX_BUSY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-dma-recovery-20261126-r1/native/full-report.html#TestCase_55_UART_DMA_RETRY_DEFERRED_WHILE_TX_BUSY>) · [UART_DMA_RETRY_RESUMES_WHEN_TX_FREE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-dma-recovery-20261126-r1/native/full-report.html#TestCase_56_UART_DMA_RETRY_RESUMES_WHEN_TX_FREE>) |

## CPU2 SSC1 当前 STOP 与环路状态联测

工程主机用受控时钟、运动观察和 UART 输入。真实设备及 STOP 端到端时限继续按 CPU2-P4-02 和 CPU2-P4-08 验证。

| 需求 | 软件子条件 | VectorCAST 用例 |
| --- | --- | --- |
| SWSR-DSM-024、SWSR-DSM-053 | STOP 报文逐字节相同，拒绝错误版本、CRC 和非零保留位 | [SSC1_CURRENT_STOP_REQUEST_BYTES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-current-replay-20261126-r1/bound-loop/full-report.html#TestCase_50_SSC1_CURRENT_STOP_REQUEST_BYTES>) · [SSC1_CURRENT_STOP_RESPONSE_SSC1](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-current-replay-20261126-r1/bound-loop/full-report.html#TestCase_51_SSC1_CURRENT_STOP_RESPONSE_SSC1>) · [SSC1_CURRENT_STOP_RESPONSE_V2_REJECTED_BY_SSC1](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-current-replay-20261126-r1/bound-loop/full-report.html#TestCase_53_SSC1_CURRENT_STOP_RESPONSE_V2_REJECTED_BY_SSC1>) · [SSC1_CURRENT_STOP_RESPONSE_BAD_CRC](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-current-replay-20261126-r1/bound-loop/full-report.html#TestCase_55_SSC1_CURRENT_STOP_RESPONSE_BAD_CRC>) · [SSC1_CURRENT_STOP_RESPONSE_VALID_CRC_BAD_RESERVED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-current-replay-20261126-r1/bound-loop/full-report.html#TestCase_56_SSC1_CURRENT_STOP_RESPONSE_VALID_CRC_BAD_RESERVED>) |
| SWSR-DSM-024、SWSR-DSM-053 | 过期观察拒绝、零速中断后重新判定、下一动作重记 | [SSC1_CURRENT_STOP_TRACE_STALE_SAMPLE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-current-replay-20261126-r1/bound-loop/full-report.html#TestCase_57_SSC1_CURRENT_STOP_TRACE_STALE_SAMPLE>) · [SSC1_CURRENT_STOP_TRACE_ZERO_LOSS_RESTARTS_CONFIRMATION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-current-replay-20261126-r1/bound-loop/full-report.html#TestCase_58_SSC1_CURRENT_STOP_TRACE_ZERO_LOSS_RESTARTS_CONFIRMATION>) · [SSC1_CURRENT_STOP_TRACE_NEXT_ACTION_REPLACES_RECORD](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-current-replay-20261126-r1/bound-loop/full-report.html#TestCase_59_SSC1_CURRENT_STOP_TRACE_NEXT_ACTION_REPLACES_RECORD>) |
| SWSR-DSM-030、SWSR-DSM-041、SWSR-DSM-053 | 实际构造的 V6.32 契约允许环路 01 并保留原始值，拒绝异常组合 | [SSC1_BOUND_LOOP_01](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-current-replay-20261126-r1/bound-loop/full-report.html#TestCase_61_SSC1_BOUND_LOOP_01>) · [SSC1_BOUND_LOOP_10](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-current-replay-20261126-r1/bound-loop/full-report.html#TestCase_62_SSC1_BOUND_LOOP_10>) · [SSC1_BOUND_LOOP_11](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-current-replay-20261126-r1/bound-loop/full-report.html#TestCase_63_SSC1_BOUND_LOOP_11>) · [SSC1_BOUND_LOOP_01_POWER_FAULT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-current-replay-20261126-r1/bound-loop/full-report.html#TestCase_64_SSC1_BOUND_LOOP_01_POWER_FAULT>) |

## 普通 CPU2 SensorSafe 端点版本与生产准入

实际客户端和服务使用受控收发、时钟和端点快照。下面登记软件子条件。实体收发和完整响应预算按 CPU2-P4-02、CPU2-P4-08 验证。

| 需求 | 软件检查内容 | VectorCAST 用例 |
| --- | --- | --- |
| SWSR-DSM-030、SWSR-DSM-053 | 绑定版本决定 HELLO，错版、错设备和错会话拒绝 | [ORDINARY_SENSORSAFE_SSC1_HELLO_AND_START_ADMISSION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensorsafe-bound-version-20261126-r1/native/full-report.html#TestCase_20_ORDINARY_SENSORSAFE_SSC1_HELLO_AND_START_ADMISSION>) · [ORDINARY_SENSORSAFE_DEFAULT_HELLO_AND_START_ADMISSION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensorsafe-bound-version-20261126-r1/native/full-report.html#TestCase_21_ORDINARY_SENSORSAFE_DEFAULT_HELLO_AND_START_ADMISSION>) · [ORDINARY_SENSORSAFE_SSC1_REJECTS_LEGACY_HELLO](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensorsafe-bound-version-20261126-r1/native/full-report.html#TestCase_22_ORDINARY_SENSORSAFE_SSC1_REJECTS_LEGACY_HELLO>) · [ORDINARY_SENSORSAFE_DEFAULT_REJECTS_SSC1_HELLO](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensorsafe-bound-version-20261126-r1/native/full-report.html#TestCase_23_ORDINARY_SENSORSAFE_DEFAULT_REJECTS_SSC1_HELLO>) · [ORDINARY_SENSORSAFE_SSC1_REJECTS_WRONG_DEVICE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensorsafe-bound-version-20261126-r1/native/full-report.html#TestCase_25_ORDINARY_SENSORSAFE_SSC1_REJECTS_WRONG_DEVICE>) · [ORDINARY_SENSORSAFE_SSC1_REJECTS_WRONG_HOST_NONCE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensorsafe-bound-version-20261126-r1/native/full-report.html#TestCase_26_ORDINARY_SENSORSAFE_SSC1_REJECTS_WRONG_HOST_NONCE>) |
| SWSR-DSM-024、SWSR-DSM-053 | SSC1 校验结束到达截止或时钟倒退时拒绝 | [ORDINARY_SENSORSAFE_SSC1_CHECKED_AT_DEADLINE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensorsafe-bound-version-20261126-r1/native/full-report.html#TestCase_27_ORDINARY_SENSORSAFE_SSC1_CHECKED_AT_DEADLINE>) · [ORDINARY_SENSORSAFE_SSC1_CHECKED_CLOCK_ROLLBACK](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensorsafe-bound-version-20261126-r1/native/full-report.html#TestCase_28_ORDINARY_SENSORSAFE_SSC1_CHECKED_CLOCK_ROLLBACK>) |
| SWSR-DSM-030、SWSR-DSM-041 | 正确版本到达生产准入检查，错版与坏 CRC 拒绝并清零读取 | [ORDINARY_SENSORSAFE_SSC1_REPORT_REACHES_PROFILE_ADMISSION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensorsafe-bound-version-20261126-r1/native/full-report.html#TestCase_33_ORDINARY_SENSORSAFE_SSC1_REPORT_REACHES_PROFILE_ADMISSION>) · [ORDINARY_SENSORSAFE_DEFAULT_REPORT_REACHES_PROFILE_ADMISSION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensorsafe-bound-version-20261126-r1/native/full-report.html#TestCase_35_ORDINARY_SENSORSAFE_DEFAULT_REPORT_REACHES_PROFILE_ADMISSION>) · [ORDINARY_SENSORSAFE_SSC1_REJECTS_LEGACY_REPORT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensorsafe-bound-version-20261126-r1/native/full-report.html#TestCase_34_ORDINARY_SENSORSAFE_SSC1_REJECTS_LEGACY_REPORT>) · [ORDINARY_SENSORSAFE_DEFAULT_REJECTS_SSC1_REPORT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensorsafe-bound-version-20261126-r1/native/full-report.html#TestCase_36_ORDINARY_SENSORSAFE_DEFAULT_REJECTS_SSC1_REPORT>) · [ORDINARY_SENSORSAFE_SSC1_REJECTS_BAD_REPORT_CRC](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensorsafe-bound-version-20261126-r1/native/full-report.html#TestCase_37_ORDINARY_SENSORSAFE_SSC1_REJECTS_BAD_REPORT_CRC>) |


## CPU2 中断调度与 UART 恢复

本批覆盖普通版和工程版 TIM4 调度，以及两者共有的 PendSV。看门狗是现行行为回归。通信恢复和故障交付是 SWSR-DSM-053 的局部软件证据。物理时序和安全响应按 CPU2-P4-07、CPU2-P4-08 验证。

| 检查点 | 软件观察 | VectorCAST 用例 |
| --- | --- | --- |
| TIM4 层级与周期 | 基础层级才喂狗，第七拍不发起串口恢复，第八拍只挂起 | [TIM4_PREEMPTED_NO_WATCHDOG](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-irq-scheduler-20261126-r1/native/full-report.html#TestCase_64_CPU2_IRQ_TIM4_PREEMPTED_NO_WATCHDOG>) · [TIM4_SEVEN_TICKS_NO_RECOVERY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-irq-scheduler-20261126-r1/native/full-report.html#TestCase_65_CPU2_IRQ_TIM4_SEVEN_TICKS_NO_RECOVERY>) · [TIM4_EIGHTH_TICK_PENDS_ONLY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-irq-scheduler-20261126-r1/native/full-report.html#TestCase_66_CPU2_IRQ_TIM4_EIGHTH_TICK_PENDS_ONLY>) |
| UART 恢复交接 | PendSV 调用真实恢复函数，受控 DMA 启动一次 | [TIM4_TO_PENDSV_ACTUAL_UART_RECOVERY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-irq-scheduler-20261126-r1/native/full-report.html#TestCase_67_CPU2_IRQ_TIM4_TO_PENDSV_ACTUAL_UART_RECOVERY>) |
| 工程版输出暂停 | AO 与继电器停止服务，喂狗与串口恢复继续 | [ENGINEERING_TIM4_OUTPUTS_SUSPENDED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-irq-scheduler-20261126-r1/native/full-report.html#TestCase_71_CPU2_IRQ_ENGINEERING_TIM4_OUTPUTS_SUSPENDED>) · [ENGINEERING_TIM4_RESUME_ON_PERIOD_BOUNDARY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-irq-scheduler-20261126-r1/native/full-report.html#TestCase_72_CPU2_IRQ_ENGINEERING_TIM4_RESUME_ON_PERIOD_BOUNDARY>) |
| V4 质量故障 | 无新帧时仍交付故障，后续空轮次不重复交付 | [PENDSV_FAULT_FORWARDED_WITHOUT_A_FRAME](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-irq-scheduler-20261126-r1/native/full-report.html#TestCase_76_CPU2_IRQ_PENDSV_FAULT_FORWARDED_WITHOUT_A_FRAME>) · [PENDSV_SAMPLE_FAULT_AND_NEXT_EMPTY_PASS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-irq-scheduler-20261126-r1/native/full-report.html#TestCase_77_CPU2_IRQ_PENDSV_SAMPLE_FAULT_AND_NEXT_EMPTY_PASS>) |


## CPU2 UART5 与 HART 收帧隔离和恢复

中断只捕获和投递，畸形输入不会到达协议解析入口。测试在真实 CPU2 中断文件和 USART 恢复函数上执行，作为 SWSR-DSM-053 的局部软件证据。目标 UART5 总线与时序按 CPU2-P4-07 验证。

| 检查点 | 软件观察 | VectorCAST 用例 |
| --- | --- | --- |
| 中断到延后处理 | 合法内容交接，IRQ 内无解析，未触发 IDLE 则不派发 | [MODBUS_FC03_MINIMUM_ONE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-frame-dispatch-20261126-r1/native/full-report.html#TestCase_78_CPU2_FRAME_MODBUS_FC03_MINIMUM_ONE>) · [MODBUS_VALID_BYTES_NO_IDLE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-frame-dispatch-20261126-r1/native/full-report.html#TestCase_93_CPU2_FRAME_MODBUS_VALID_BYTES_NO_IDLE>) |
| Modbus 形状校验 | 123 个寄存器放行，124 个或字节计数不符时拒绝并恢复接收 | [MODBUS_FC10_MAXIMUM_123](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-frame-dispatch-20261126-r1/native/full-report.html#TestCase_85_CPU2_FRAME_MODBUS_FC10_MAXIMUM_123>) · [MODBUS_FC10_OVERLIMIT_124](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-frame-dispatch-20261126-r1/native/full-report.html#TestCase_87_CPU2_FRAME_MODBUS_FC10_OVERLIMIT_124>) · [MODBUS_FC10_BYTE_COUNT_MISMATCH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-frame-dispatch-20261126-r1/native/full-report.html#TestCase_88_CPU2_FRAME_MODBUS_FC10_BYTE_COUNT_MISMATCH>) |
| HART 长度和回退 | 128 字节放行，129 字节拒绝。发送忙时恢复接收 | [HART_MAXIMUM_128](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-frame-dispatch-20261126-r1/native/full-report.html#TestCase_106_CPU2_FRAME_HART_MAXIMUM_128>) · [HART_OVER_MAXIMUM_129](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-frame-dispatch-20261126-r1/native/full-report.html#TestCase_107_CPU2_FRAME_HART_OVER_MAXIMUM_129>) · [HART_SHORT_VALID_TX_BUSY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-frame-dispatch-20261126-r1/native/full-report.html#TestCase_97_CPU2_FRAME_HART_SHORT_VALID_TX_BUSY>) |
| 两路均待处理 | UART5 先分发，单路拒绝不吞掉另一帧，空轮次不重复 | [BOTH_PENDING_MODBUS_FIRST](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-frame-dispatch-20261126-r1/native/full-report.html#TestCase_110_CPU2_FRAME_BOTH_PENDING_MODBUS_FIRST>) · [BOTH_PENDING_MODBUS_REJECTED_HART_DELIVERED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart-frame-dispatch-20261126-r1/native/full-report.html#TestCase_111_CPU2_FRAME_BOTH_PENDING_MODBUS_REJECTED_HART_DELIVERED>) |


## CPU2 HART 解析与应答回到接收

以实际 USART2 中断、PendSV 及 HART 解析器核对条件和应答。通信防御与恢复是 SWSR-DSM-053 的局部软件证据。主机 HAL 提供忙、可发送和传输完成条件。

| 检查点 | 软件结果 | VectorCAST 用例 |
| --- | --- | --- |
| 正常命令和字节格式 | 短帧与长帧的身份内容、单位、浮点字节、前导和 BCC 一致 | [SHORT_IDENTITY_AND_RX_COMPLETION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-hart-parser-integration-20261126-r1/native/full-report.html#TestCase_113_CPU2_HART_LINK_SHORT_IDENTITY_AND_RX_COMPLETION>) · [LONG_IDENTITY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-hart-parser-integration-20261126-r1/native/full-report.html#TestCase_114_CPU2_HART_LINK_LONG_IDENTITY>) · [DYNAMIC_VALID](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-hart-parser-integration-20261126-r1/native/full-report.html#TestCase_118_CPU2_HART_LINK_DYNAMIC_VALID>) |
| 拒绝与恢复 | 错 BCC、错地址或形状不符无发送，恢复接收 | [BAD_BCC_RESTARTS_RX](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-hart-parser-integration-20261126-r1/native/full-report.html#TestCase_120_CPU2_HART_LINK_BAD_BCC_RESTARTS_RX>) · [SHORT_WRONG_ADDRESS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-hart-parser-integration-20261126-r1/native/full-report.html#TestCase_121_CPU2_HART_LINK_SHORT_WRONG_ADDRESS>) · [TRUNCATED_REJECTED_BEFORE_PARSER](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-hart-parser-integration-20261126-r1/native/full-report.html#TestCase_124_CPU2_HART_LINK_TRUNCATED_REJECTED_BEFORE_PARSER>) |
| 轮询地址 | 两种帧格式均能更新，命令 6 缺参保留原地址 | [SHORT_CMD6_UPDATES_POLLING_ADDRESS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-hart-parser-integration-20261126-r1/native/full-report.html#TestCase_128_CPU2_HART_LINK_SHORT_CMD6_UPDATES_POLLING_ADDRESS>) · [LONG_CMD6_UPDATES_POLLING_ADDRESS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-hart-parser-integration-20261126-r1/native/full-report.html#TestCase_129_CPU2_HART_LINK_LONG_CMD6_UPDATES_POLLING_ADDRESS>) · [CMD6_NO_PAYLOAD_KEEPS_ADDRESS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-hart-parser-integration-20261126-r1/native/full-report.html#TestCase_130_CPU2_HART_LINK_CMD6_NO_PAYLOAD_KEEPS_ADDRESS>) |
| DMA 交接 | 忙时立即恢复。发送启动后等待完成回调 | [DMA_BUSY_RESTORES_RX](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-hart-parser-integration-20261126-r1/native/full-report.html#TestCase_126_CPU2_HART_LINK_DMA_BUSY_RESTORES_RX>) · [DMA_STARTED_WAITS_FOR_COMPLETION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-hart-parser-integration-20261126-r1/native/full-report.html#TestCase_127_CPU2_HART_LINK_DMA_STARTED_WAITS_FOR_COMPLETION>) · [SHORT_IDENTITY_AND_RX_COMPLETION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-hart-parser-integration-20261126-r1/native/full-report.html#TestCase_113_CPU2_HART_LINK_SHORT_IDENTITY_AND_RX_COMPLETION>) |


## CPU2 UART5 Modbus 请求至应答和接收恢复

普通版真实解析、寄存器映射和校验共同执行。通信拒绝及恢复提供 SWSR-DSM-053 局部软件证据，持久化请求和介质实际写入分别登记。总线、DMA 和 FRAM 按 CPU2-P4-07、CPU2-P4-06 验证。

| 检查点 | 软件观察 | VectorCAST 用例 |
| --- | --- | --- |
| 读请求和字节格式 | FC03、FC04 返回真实映射数据与 CRC | [FC03_TANK_HEIGHT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart5-modbus-live-20261126-r1/native/full-report.html#TestCase_131_CPU2_MODBUS_LINK_FC03_TANK_HEIGHT>) · [FC04_STATUS_VALUE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart5-modbus-live-20261126-r1/native/full-report.html#TestCase_132_CPU2_MODBUS_LINK_FC04_STATUS_VALUE>) |
| 防御路径 | 错从站或坏 CRC 无应答。非法功能、寄存器越界返回异常。日志延后输出 | [WRONG_UNIT_NO_REPLY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart5-modbus-live-20261126-r1/native/full-report.html#TestCase_134_CPU2_MODBUS_LINK_WRONG_UNIT_NO_REPLY>) · [BAD_CRC_NO_REPLY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart5-modbus-live-20261126-r1/native/full-report.html#TestCase_135_CPU2_MODBUS_LINK_BAD_CRC_NO_REPLY>) · [UNSUPPORTED_FUNCTION_EXCEPTION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart5-modbus-live-20261126-r1/native/full-report.html#TestCase_136_CPU2_MODBUS_LINK_UNSUPPORTED_FUNCTION_EXCEPTION>) |
| FC10 分层限制 | 123 个到达后端并返回异常 02，124 个在帧形检查拒绝 | [FC10_123_REJECTED_BY_REGISTER_HANDLER](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart5-modbus-live-20261126-r1/native/full-report.html#TestCase_140_CPU2_MODBUS_LINK_FC10_123_REJECTED_BY_REGISTER_HANDLER>) · [FC10_124_REJECTED_BEFORE_PARSER](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart5-modbus-live-20261126-r1/native/full-report.html#TestCase_141_CPU2_MODBUS_LINK_FC10_124_REJECTED_BEFORE_PARSER>) |
| 写权限与保存 | 值和位置相应更新，运动中拒绝，执行失败回退，保存请求失败回忙 | [FC10_ALLOWED_AND_SAVE_REQUESTED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart5-modbus-live-20261126-r1/native/full-report.html#TestCase_143_CPU2_MODBUS_LINK_FC10_ALLOWED_AND_SAVE_REQUESTED>) · [FC10_PERSISTENT_WRITE_REJECTED_WHILE_RUNNING](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart5-modbus-live-20261126-r1/native/full-report.html#TestCase_146_CPU2_MODBUS_LINK_FC10_PERSISTENT_WRITE_REJECTED_WHILE_RUNNING>) · [FC10_APPLY_FAILURE_RESTORES_RAM](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart5-modbus-live-20261126-r1/native/full-report.html#TestCase_147_CPU2_MODBUS_LINK_FC10_APPLY_FAILURE_RESTORES_RAM>) · [FC10_SAVE_REQUEST_FAILURE_REPORTED_BUSY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart5-modbus-live-20261126-r1/native/full-report.html#TestCase_148_CPU2_MODBUS_LINK_FC10_SAVE_REQUEST_FAILURE_REPORTED_BUSY>) |
| 发送与接收 | DMA 忙时恢复接收，已启动时等待完成回调 | [UART5_DMA_BUSY_RESTORES_RECEIVE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart5-modbus-live-20261126-r1/native/full-report.html#TestCase_149_CPU2_MODBUS_LINK_UART5_DMA_BUSY_RESTORES_RECEIVE>) · [UART5_DMA_START_WAITS_FOR_COMPLETION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart5-modbus-live-20261126-r1/native/full-report.html#TestCase_150_CPU2_MODBUS_LINK_UART5_DMA_START_WAITS_FOR_COMPLETION>) |


## CPU2 FC10 参数保存登记与 FRAM 双槽

本批为 SWSR-DSM-044 和持久数据恢复提供软件子条件证据。实际 CPU2 参数保存和 FRAM 驱动使用受控 SPI 及两槽内存。

| 检查点 | 软件观察 | VectorCAST 用例 |
| --- | --- | --- |
| 应答与持久化时点 | 应答未写，去抖后两槽一致，重新装载得到新值 | [QUEUED_THEN_BOTH_SLOTS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fc10-fram-handoff-20261126-r1/targeted-final/full-report.html#TestCase_505_CPU2_FC10_FRAM_QUEUED_THEN_BOTH_SLOTS>) |
| 去抖窗口 | 第二次写入重新起算，最终双槽保存较新的值 | [NEW_REQUEST_RESCHEDULES_DEBOUNCE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fc10-fram-handoff-20261126-r1/targeted-final/full-report.html#TestCase_508_CPU2_FC10_FRAM_NEW_REQUEST_RESCHEDULES_DEBOUNCE>) |
| 写票或存储边界 | 写票在 RAM 更新后失效返回忙且未登记。在线重载失败保留，双槽原值有效。存储关断保留待处理请求 | [LOST_LEASE_NO_SAVE_REQUEST](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fc10-fram-handoff-20261126-r1/targeted-final/full-report.html#TestCase_506_CPU2_FC10_FRAM_LOST_LEASE_NO_SAVE_REQUEST>) · [FRAM_CLOSED_AFTER_ACK](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fc10-fram-handoff-20261126-r1/targeted-final/full-report.html#TestCase_507_CPU2_FC10_FRAM_FRAM_CLOSED_AFTER_ACK>) |
| 写入拒绝 | 活动门关闭时不修改 RAM 和保存代次 | [ACTIVITY_CLOSED_BEFORE_WRITE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fc10-fram-handoff-20261126-r1/targeted-final/full-report.html#TestCase_509_CPU2_FC10_FRAM_ACTIVITY_CLOSED_BEFORE_WRITE>) |


## CPU2 FC10 后 FRAM 双槽冷启动恢复

SWSR-DSM-044 补充软件证据。三次 FC10 侧实际运行生成双槽介质镜像，六次恢复各在独立的新进程中执行。同一模拟介质之外的 RAM 状态没有传递。实际掉电上电、芯片保持和完整初始化由 CPU2-P4-06 补证。

| 检查点 | 软件观察 | VectorCAST 用例 |
| --- | --- | --- |
| 保存完成 | 冷装载从 CRC 有效的副本恢复新值 234567 | [EXPORT_SAVED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-cold-recovery-20261126-r1/native/full-report.html#TestCase_510_CPU2_FRAM_EXPORT_SAVED>) · [BOOT_SAVED_NEW_VALUE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-cold-recovery-20261126-r1/native/full-report.html#TestCase_513_CPU2_FRAM_BOOT_SAVED_NEW_VALUE>) |
| 应用后写票提前失效 | 保存请求拒绝，冷装载恢复旧值 123456 并清理两个介质槽中的瞬时命令 | [EXPORT_LOST_TICKET](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-cold-recovery-20261126-r1/native/full-report.html#TestCase_511_CPU2_FRAM_EXPORT_LOST_TICKET>) · [BOOT_LOST_TICKET_REPAIRS_TRANSIENT_COMMAND](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-cold-recovery-20261126-r1/repair-readback/full-report.html#TestCase_519_CPU2_FRAM_BOOT_LOST_TICKET_REPAIRS_TRANSIENT_COMMAND>) |
| 应答后普通 FRAM 写入关闭 | 保存仍待处理，冷装载恢复旧值 123456 并清理两个介质槽中的瞬时命令 | [EXPORT_FRAM_CLOSED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-cold-recovery-20261126-r1/native/full-report.html#TestCase_512_CPU2_FRAM_EXPORT_FRAM_CLOSED>) · [BOOT_FRAM_CLOSED_REPAIRS_TRANSIENT_COMMAND](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-cold-recovery-20261126-r1/repair-readback/full-report.html#TestCase_520_CPU2_FRAM_BOOT_FRAM_CLOSED_REPAIRS_TRANSIENT_COMMAND>) |
| 一个槽 CRC 无效 | 从有效槽读取并只回写一次修复另一个槽 | [BOOT_BAD_A_RECOVERS_B](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-cold-recovery-20261126-r1/native/full-report.html#TestCase_516_CPU2_FRAM_BOOT_BAD_A_RECOVERS_B>) · [BOOT_BAD_B_RECOVERS_A](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-cold-recovery-20261126-r1/native/full-report.html#TestCase_517_CPU2_FRAM_BOOT_BAD_B_RECOVERS_A>) |
| 两个槽 CRC 无效 | 装载失败并报 0x00110006，无介质修复写入 | [BOOT_BOTH_BAD_REPORTS_CRC_FAILURE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-cold-recovery-20261126-r1/native/full-report.html#TestCase_518_CPU2_FRAM_BOOT_BOTH_BAD_REPORTS_CRC_FAILURE>) |


## CPU2 上电参数重试与恢复出厂

SWSR-DSM-044 的软件联测新增 7 条、203 项比较。真实 init_device_params 及参数授权、FRAM 仲裁和驱动在主机执行。CPU2-P4-06 继续验证实际芯片、供电断点、上电初始化和安全响应。

| 检查点 | 软件观察 | VectorCAST 用例 |
| --- | --- | --- |
| 双槽有效或短时仲裁忙 | 直接装载，或等待 99 次后装载；忙阶段无 SPI 读写 | [VALID_FIRST](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-param-boot-init-20261126-r1/native/full-report.html#TestCase_521_CPU2_PARAM_BOOT_VALID_FIRST>) · [BUSY99_THEN_VALID](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-param-boot-init-20261126-r1/native/full-report.html#TestCase_522_CPU2_PARAM_BOOT_BUSY99_THEN_VALID>) |
| 持续仲裁忙 | 第 100 次忙进入故障处理，错误 0x00110001，不启动出厂恢复 | [BUSY100_STOPS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-param-boot-init-20261126-r1/native/full-report.html#TestCase_523_CPU2_PARAM_BOOT_BUSY100_STOPS>) |
| 忙与存储损坏区分 | 两次 CRC 失败与两个 99 次忙区间交错，最终恢复有效镜像 | [TWO_CRC_FAILURES_RESET_BUSY_COUNT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-param-boot-init-20261126-r1/native/full-report.html#TestCase_524_CPU2_PARAM_BOOT_TWO_CRC_FAILURES_RESET_BUSY_COUNT>) |
| 三次 CRC 失败 | 写两份默认值并校验，复核配置健康后交付 | [THIRD_CRC_FAILURE_PERSISTS_DEFAULTS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-param-boot-init-20261126-r1/native/full-report.html#TestCase_525_CPU2_PARAM_BOOT_THIRD_CRC_FAILURE_PERSISTS_DEFAULTS>) |
| 恢复出厂的访问限制 | 参数写票关闭时进入故障处理。仅 FRAM 普通写关闭时默认值留在 RAM，保存请求等待且配置健康未激活 | [FACTORY_ADMISSION_CLOSED_STOPS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-param-boot-init-20261126-r1/native/full-report.html#TestCase_526_CPU2_PARAM_BOOT_FACTORY_ADMISSION_CLOSED_STOPS>) · [FACTORY_FRAM_CLOSED_STAYS_UNQUALIFIED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-param-boot-init-20261126-r1/native/full-report.html#TestCase_527_CPU2_PARAM_BOOT_FACTORY_FRAM_CLOSED_STAYS_UNQUALIFIED>) |


## CPU2 FC10 写票失效与在线重载恢复

SWSR-DSM-044、SWSR-DSM-053 补充软件证据。首次 FC10 返回忙且没有排队保存，在线重载保持忙。随后合法登记并完成保存才清理写前快照。真实总线与介质按 CPU2-P4-07、CPU2-P4-06 验证。

| 恢复入口 | 实际持久化结果 | VectorCAST 用例 |
| --- | --- | --- |
| 重发同一罐高 | 两槽写入 234567，在线重载成功 | [RETRY_SAME_VALUE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fc10-online-recovery-20261126-r1/native/full-report.html#TestCase_528_CPU2_FC10_RECOVERY_RETRY_SAME_VALUE>) |
| 重发不同罐高 | 两槽写入 282828，在线重载成功 | [RETRY_DIFFERENT_VALUE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fc10-online-recovery-20261126-r1/native/full-report.html#TestCase_529_CPU2_FC10_RECOVERY_RETRY_DIFFERENT_VALUE>) |
| 公开延迟保存登记 | 测试调用保存登记后，两槽写入此前已应用的 RAM 值 234567，在线重载成功 | [DEFERRED_SAVE_ONLY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fc10-online-recovery-20261126-r1/native/full-report.html#TestCase_530_CPU2_FC10_RECOVERY_DEFERRED_SAVE_ONLY>) |


## CPU2 参数存储维护的介质恢复判据

关联 SWSR-DSM-044。维护入口恢复验证同时观察原 RAM、双槽字节、CRC、保存代次和记录。实际 FRAM 与恢复时间按 CPU2-P4-06 验证。

| 场景 | 主机观察 | VectorCAST 用例 |
| --- | --- | --- |
| 允许保存及恢复 | 测试值读回后两槽逐字节还原 | [RESTORES_BOTH_SLOTS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-maintenance-restore-20261126-r1/native-r4/full-report.html#TestCase_531_CPU2_MAINT_PARAM_RESTORES_BOTH_SLOTS>) |
| 写入测试值后关闭普通写入 | RAM 恢复，双槽停留在 CRC 有效的测试值，原命令仍打印恢复完成。该项失败保留 | [RESTORE_BLOCKED_NO_COMPLETION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-maintenance-restore-20261126-r1/native-r4/full-report.html#TestCase_532_CPU2_MAINT_PARAM_RESTORE_BLOCKED_NO_COMPLETION>) |
| 测试开始前写入关闭 | 装载提示忙，原介质逐字节保持 | [WRITE_CLOSED_BEFORE_TEST](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-maintenance-restore-20261126-r1/native-r4/full-report.html#TestCase_533_CPU2_MAINT_PARAM_WRITE_CLOSED_BEFORE_TEST>) |
| 已有参数事务 | 维护入口报告不可用，RAM 和介质保持 | [CONCURRENT_PARAMETER_OWNER](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-maintenance-restore-20261126-r1/native-r4/full-report.html#TestCase_534_CPU2_MAINT_PARAM_CONCURRENT_PARAMETER_OWNER>) |


## CPU2 参数维护留下的双槽镜像与冷启动

关联 SWSR-DSM-044。真实维护入口与真实上电初始化分别在独立进程执行，只传递双槽字节。CPU2-P4-06 继续核对实际介质和板级上电。

| 场景 | 上电观察 | VectorCAST 用例 |
| --- | --- | --- |
| 完成原参数恢复 | 双槽有效，重新装载原值 123456 | [EXPORT_RESTORED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-maintenance-restart-20261126-r1/native/full-report.html#TestCase_535_CPU2_MAINT_RESTART_EXPORT_RESTORED>) · [BOOT_RESTORED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-maintenance-restart-20261126-r1/native/full-report.html#TestCase_537_CPU2_MAINT_RESTART_BOOT_RESTORED>) |
| 关写导致恢复待处理 | 双槽仍为有效测试值 1234，冷启动装载 1234，未出现 CRC 故障或默认恢复 | [EXPORT_RESTORE_PENDING](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-maintenance-restart-20261126-r1/native/full-report.html#TestCase_536_CPU2_MAINT_RESTART_EXPORT_RESTORE_PENDING>) · [BOOT_RESTORE_PENDING](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-maintenance-restart-20261126-r1/native/full-report.html#TestCase_538_CPU2_MAINT_RESTART_BOOT_RESTORE_PENDING>) |
