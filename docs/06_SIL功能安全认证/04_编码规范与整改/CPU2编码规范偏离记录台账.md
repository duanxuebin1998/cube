# CPU2 编码规范偏离记录台账

更新日期：2026-10-13

用途：集中记录 CPU2 当前已识别但尚未完成正式审批的编码规范偏离。本文只建立可追踪记录，不代表 MISRA C:2012 符合性声明、SIL 认证结论或产品准入。

## 1. 当前结论

- `LTD_MAIN_CPU2/Services/Safety/**` 与 `LTD_MAIN_CPU2/SafetyCandidateValidation/candidate/**` 当前未检出 `const void *` 或 `union`。
- `CPU2-DEV-2026-001` 和 `CPU2-DEV-2026-002` 只涉及 `LTD_MAIN_CPU2/SafetyCandidateValidation/host/test_safety_*.c`；主机测试不得进入 CPU2 认证构建或目标固件。
- 主机验证代码不纳入目标产品 MISRA 合规范围，按独立验证软件执行评审、测试、版本控制和偏离管理。
- host 通用对象表示检查和故意别名构造已不再使用 `const void *` 或显式 `(void *)` 中转；SensorSafe 产品源码及其两组直接主机测试也未检出 `void *`。
- `CPU2-DEV-2026-001` 和 `CPU2-DEV-2026-002` 仍为“待批准”；`CPU2-DEV-2026-003` 已通过强类型接口整改消除，不再申请保留偏离，但仍须由正式 MISRA 工具复核实际规则集合。
- 项目尚未选定并运行合格的 MISRA 静态分析工具，规则命中范围和最终偏离分类仍须用正式工具复核。
- 偏离审批固定为模块负责人、功能安全负责人和测试负责人评审，项目负责人批准；实际人员姓名由项目质量计划或职责表指定。
- 本台账不改变 A0、Decision20 或 `production_admitted=0` 的状态。

## 2. 状态汇总

| Deviation ID | 规则 | 范围 | 状态 | 当前处置 |
| --- | --- | --- | --- | --- |
| CPU2-DEV-2026-001 | MISRA C:2012 Rule 19.2 Advisory | 29 个 host-only 别名/布局测试源 | 待批准 | 目标产品 MISRA 范围排除；按验证软件单独管理；等待具体偏离审批 |
| CPU2-DEV-2026-002 | MISRA C:2012 Rule 11.3 Required | 至少 6 个 host-only 故意非法重叠指针构造测试源 | 待批准 | 本轮输出目标测试不使用 void 中转；认证构建排除；完整命中位置仍待正式静态分析确认 |
| CPU2-DEV-2026-003 | MISRA C:2012 Rule 11.5 Advisory 候选 | SensorSafe transport 平台句柄与两条跨层失效回调 | 已整改消除，待工具复核 | 平台句柄改为不透明强类型；Bus/Transport 失效上下文分别绑定 Monitor/Bus 强类型；源码门禁拒绝重新引入 `void *` |

## 3. CPU2-DEV-2026-001

**标题：** host-only 对象重叠测试使用 `union` 提供对齐存储\
**状态：** 待批准\
**发现日期：** 2026-10-10\
**适用版本：** CPU2 V1.46.1.0 当前候选验证工作树

**规则来源：**

- MISRA C:2012 Rule 19.2 Advisory。
- CPU2 项目规则：认证构建必须排除测试源码，偏离必须记录并审批。

**文件和位置：**

统一前缀：`LTD_MAIN_CPU2/SafetyCandidateValidation/host/`

```text
test_safety_ao_output.c
test_safety_config_snapshot.c
test_safety_fixed_frequency.c
test_safety_fixed_frequency_input.c
test_safety_input_snapshot.c
test_safety_interface_pipeline.c
test_safety_motion_clearance.c
test_safety_motion_input_source.c
test_safety_motion_protection.c
test_safety_output_config.c
test_safety_output_targets.c
test_safety_position_coordinate.c
test_safety_position_input_binding.c
test_safety_position_input_source.c
test_safety_preemption_admission.c
test_safety_relay_output.c
test_safety_resolved_timing.c
test_safety_resolved_timing_constraints.c
test_safety_resolved_timing_envelope.c
test_safety_result_gate.c
test_safety_result_invalidate.c
test_safety_result_publish.c
test_safety_result_update_publish.c
test_safety_runtime.c
test_safety_runtime_owner.c
test_safety_runtime_result_port.c
test_safety_sensor_input_source.c
test_safety_session_config.c
test_safety_stable_result.c
```

行号随测试扩展可能变化，使用以下命令定位当前定义：

```powershell
rg -n '^\s*(typedef\s+)?union\b' LTD_MAIN_CPU2/SafetyCandidateValidation/host -g '*.c'
```

**代码位置说明：**

测试使用带 `max_align_t` 或目标对象成员的 `union` 构造具有充分对齐的字节区，在同一存储中布置精确同址、双向部分重叠和相邻不重叠对象。该布局用于验证安全接口在首次读取或写入前拒绝别名，并保持完整输入和输出对象。

**违反描述：**

主机测试声明并使用 `union`，形成 Rule 19.2 Advisory 偏离候选。当前没有证据表明这些声明进入产品源或目标固件。

**偏离原因：**

这些测试需要在保持目标类型对齐的同时，受控构造正常 C 调用不应出现的重叠对象布局。使用独立对象无法覆盖同址和部分重叠拒绝路径。

**安全影响分析：**

该用法不进入产品构建，因此不直接改变目标固件行为。主要风险在验证软件本身：编译器对联合体存储和对象有效类型的处理可能影响测试可移植性，进而造成测试误判或漏检。

**缓解措施：**

- 认证构建源码清单必须显式排除 `SafetyCandidateValidation/host/**`。
- `union` 只用于主机负向布局测试，不得复制到 `Services/Safety/**` 或候选核心。
- 存储使用 `max_align_t` 或目标对象成员保证对齐，并在测试中锁定尺寸和偏移。
- 重叠调用只接受预期的 `INVALID_ARGUMENT` 类失败，并逐字节确认对象保持。
- 正式审批前不得将主机门禁结果表述为 MISRA 整体符合或产品准入证据。

**验证证据：**

- 源码预筛：产品安全源和候选核心未检出 `union`。
- 2026-10-10 的 32 套主机及相关变异结果属于历史输入。当前源清单为 36 套源码主机程序和 1 个生成切片，但没有重跑全门禁；前一步只运行 AO、输出配置、输出目标 3 套相关程序及 3 个可编译行为变体；本步运行 interface_pipeline/输出目标两套程序及六个行为变体，不代替 MISRA 工具报告。
- 输出衔接在原 `test_safety_interface_pipeline.c` 内补充316个预期拒绝的重叠布局，仍属于既有29个 host-only 文件范围。无 void 指针中转，成功相邻路径使用真实结构成员；新增候选实现没有 union 或不兼容结构指针转换。偏离仍待批准，最终栈/WCET 和正式规则命中尚待目标工具确认。
- 正式静态分析报告：未生成。

**替代方案：**

- 将重叠内存测试迁移到单独的验证工具或脚本，不把该测试源纳入 MISRA 检查范围。
- 为每类对象建立专用对齐夹具；该方案会显著增加重复代码，仍需确认有效类型规则。

**整改计划：**

主机验证代码已确定不纳入目标产品 MISRA 合规范围。后续应在认证构建源码清单和验证计划中固化排除依据，并由模块负责人、功能安全负责人和测试负责人完成评审，由项目负责人决定是否按验证软件偏离保留或要求迁移测试实现。

**审批岗位：** 模块负责人、功能安全负责人、测试负责人、项目负责人<br>
**实际人员：** 待项目质量计划或职责表指定<br>
**批准日期：** 待定\
**复审日期：** 待定\
**关闭日期：** 不适用\
**备注：** 未批准，不得作为放行依据。

## 4. CPU2-DEV-2026-002

**标题：** host-only 故意非法重叠调用使用不兼容对象指针转换\
**状态：** 待批准\
**发现日期：** 2026-10-10\
**适用版本：** CPU2 V1.46.1.0 当前候选验证工作树

**规则来源：**

- MISRA C:2012 Rule 11.3 Required。
- CPU2 项目规则：类型转换受控，偏离必须记录并审批。

**文件和位置：**

统一前缀：`LTD_MAIN_CPU2/SafetyCandidateValidation/host/`

```text
test_safety_output_targets.c
test_safety_result_invalidate.c
test_safety_result_publish.c
test_safety_result_update_publish.c
test_safety_runtime.c
test_safety_runtime_result_port.c
```

使用以下命令复核无类型中转已消除，并定位剩余直接对象指针转换：

```powershell
rg -n '\(const void \*\)|\(void \*\)' LTD_MAIN_CPU2/SafetyCandidateValidation/host -g '*.c'
rg -n -U '\((const )?[A-Za-z_][A-Za-z0-9_]* \*\)\s*(\r?\n\s*)?(&?[A-Za-z_][A-Za-z0-9_]*\.bytes|address(es)?\[?)' LTD_MAIN_CPU2/SafetyCandidateValidation/host -g '*.c'
```

**代码位置说明：**

通用 `IsZero`、`BytesEqual` 等对象表示检查已经改为 `const unsigned char *` 入口。剩余用法只把对齐字节区地址或另一对象地址直接转换为不同对象指针，故意构造应由候选接口前置拒绝的精确或部分重叠调用。

**违反描述：**

从字符类型指针或另一不兼容对象指针直接转换为目标对象指针，构成 Rule 11.3 偏离候选。原 `void *` 中间转换和通用 `const void *` helper 已消除，因此本记录不再包含 Rule 11.5 偏离候选。

**偏离原因：**

测试必须把同一对齐存储中的不同偏移作为多个类型化实参传给接口，才能证明实现先检查别名而不先解引用。该行为只用于预期失败路径，不用于产生业务值。

**安全影响分析：**

该用法不进入产品构建，因此不直接影响目标固件。验证侧风险是编译器或静态分析器对故意非法对象布局的处理与测试假设不一致；若接口在前置检查前解引用，测试本身也可能触发未定义行为，因此源码门禁必须持续锁定检查顺序。

**缓解措施：**

- 认证构建显式排除全部 host 测试源。
- 产品安全源和候选核心保持零 `const void *`；host 对象表示扫描只接收字符类型指针，故意重叠构造不经过 `void *`。
- 故意转换仅用于预期前置拒绝路径，成功路径不得使用这些指针。
- checker 持续拒绝提前读取、提前清零和读取对象内容的 helper 变体。
- 正式静态分析确认实际规则集合后，按工具报告补充精确位置和诊断编号。

**验证证据：**

- 源码预筛：`Services/Safety/**` 和 `SafetyCandidateValidation/candidate/**` 未检出 `const void *`；host 通用对象表示与别名构造未检出显式 `(void *)` 中转。
- 主机测试验证重叠请求在对象内容访问前失败并保持完整内存；该结果不代替语言层或 MISRA 工具证明。
- 本轮新增 `test_safety_output_targets.c` 的 32 个同址/前向偏移和 8 个反向偏移注入；只在预期失败路径使用直接对象指针转换，成功相邻用例使用真正的结构体成员。记录依据为源码检查和定向测试，仍未批准。
- 正式静态分析报告：未生成。

**替代方案：**

- 将恶意别名验证迁移到支持原始内存模型的独立测试工具。
- 保留 C 测试，但把相关文件作为独立验证软件基线并单独审批，不纳入目标产品 MISRA 源码集合。

**整改计划：**

主机验证代码已确定不属于目标产品 MISRA 受审源码。后续应在认证构建源码清单中固化排除，在验证软件基线中记录质量控制方式，并在正式工具选定后复核其是否对独立验证软件产生需处置的诊断。

**审批岗位：** 模块负责人、功能安全负责人、测试负责人、项目负责人<br>
**实际人员：** 待项目质量计划或职责表指定<br>
**批准日期：** 待定\
**复审日期：** 待定\
**关闭日期：** 不适用\
**备注：** 未批准，不得作为放行依据。

## 5. CPU2-DEV-2026-003

**标题：** SensorSafe 平台 transport 和跨层失效回调无类型上下文整改\
**状态：** 已整改消除，待正式工具复核\
**发现日期：** 2026-10-10\
**适用版本：** CPU2 V1.46.1.0 当前候选实现

**规则来源：**

- MISRA C:2012 Rule 11.5 Advisory。
- CPU2 项目规则 CUBE-C-004：指针转换必须显式且可证明。

**文件和位置：**

- `LTD_MAIN_CPU2/Services/Sensor/Protocols/SensorSafe/Runtime/sensor_safe_transport.h`：平台上下文改为不透明 `SensorSafeTransportPlatformContext`；违规回调上下文改为 `SensorSafeBusContext`。
- `LTD_MAIN_CPU2/Services/Sensor/Protocols/SensorSafe/Core/sensor_safe_bus.h`：快照失效回调上下文改为 `SensorSafeMonitorContext`。
- `LTD_MAIN_CPU2/Services/Sensor/Protocols/SensorSafe/Runtime/sensor_safe_service.c`：只做 Monitor 失效去重和强类型绑定，不再恢复无类型上下文。
- `LTD_MAIN_CPU2/tests/sensor_safe/test_sensor_safe_state.c` 与 `LTD_MAIN_CPU2/SafetyCandidateValidation/host/test_sensor_safe_transaction_sequence.c`：fake 平台对象和失效回调同步改为强类型。

行号随实现调整可能变化，使用以下命令定位当前声明和转换：

```powershell
rg -n -F 'void *' LTD_MAIN_CPU2/Services/Sensor/Protocols/SensorSafe LTD_MAIN_CPU2/tests/sensor_safe/test_sensor_safe_state.c LTD_MAIN_CPU2/SafetyCandidateValidation/host/test_sensor_safe_transaction_sequence.c
```

**代码位置说明：**

Transport 仍通过同一发送、接收接口绑定未来 UART6 平台适配对象，但只保存不透明强类型 `SensorSafeTransportPlatformContext *`。Bus 快照失效上下文固定为 `SensorSafeMonitorContext *`；Transport 发送门禁违规上下文固定为 `SensorSafeBusContext *`，违规时先阻断并禁用传输，再同步调用 `SensorSafeBus_Lock()`。

原 Profile 合同中的通用 `void *decoded_payload` 不属于必要平台边界，已删除。运行帧完成四元组精确查找且确认 DM4 后，Service 直接调用强类型 `SensorSafeProfileDm4_DecodePayload()`；合同不再保存解码函数指针，5 个 host-only 空解码回调也已删除。

**违反描述：**

原实现的无类型上下文及对象指针恢复已删除，因此本记录不再申请保留 Rule 11.5 偏离。真实 UART6 适配尚未接入产品；平台实现必须定义同一不透明结构标签，不得通过重新引入 `void *` 或不兼容对象指针转换绕过该接口。

**偏离原因：**

整改采用不完整结构类型而不是把底层接口绑定到 `SensorSafeServiceContext`：Core 只前置声明 Monitor 类型，Transport 只前置声明平台对象和 Bus 类型，因此没有形成 Core/Transport 对完整 Runtime 组合结构的反向依赖。

**安全影响分析：**

编译器现在会拒绝把错误对象类型直接绑定给平台、Bus 或 Monitor 回调，降低了错误上下文被解释为另一对象的风险。该结论只说明已识别的无类型接口已消除；对象生命周期、真实 UART6 适配、调用图和目标板行为仍须正式审查和验证。

**缓解措施：**

- 只允许 `SensorSafeService_Init()` 建立 Monitor 失效和 Transport 违规绑定，不提供业务层重新绑定入口。
- 相同原因的已失效 Monitor 不重复推进代次；终止代次仍同步传播给 Bus 锁存。
- Transport 在违规回调前先禁用自身，回调只锁存 Bus，不打印、不阻塞、不发送。
- checker 持续要求 SensorSafe 产品源码零 `void *`、唯一产品发送调用点和违规到 Bus 锁存绑定。
- UART6 平台适配接入前冻结不透明平台对象的实际定义、生命周期、初始化顺序和调用图。
- Profile 数据路径保持强类型，不得借用本偏离恢复通用 `void *decoded_payload`。

**验证证据：**

- 源码预筛确认 SensorSafe 产品源码、既有 state 测试和事务序号候选测试均未检出 `void *`。
- SensorSafe protocol/profile/identity/state 四组主机回归通过；事务序号候选以严格告警和 `-fanalyzer` 编译、执行通过。
- `check_safety_candidate_core.py` 的强类型静态合同已通过；完整候选门禁仍会因历史 A0 源码快照与当前源码哈希不同而失败关闭，未刷新历史证据。
- 正式静态分析报告和 UART6 目标板适配证据：未生成。

**替代方案：**

- 当前采用不透明强类型平台对象和 Monitor/Bus 专用回调上下文；若未来平台需要多个实例，可在不改变协议层 API 的前提下扩展该平台结构。
- 使用独立 containment port 对象仍可作为未来替代方案，但必须证明额外生命周期和对象一致性，不应仅为抽象而增加层级。

**整改计划：**

代码整改已完成；批次 C 只允许实现 `SensorSafeTransportPlatformContext` 的实际平台内容并补齐生命周期、并发和目标板证据。正式 MISRA 工具若仍报告 Rule 11.x 诊断，必须按实际位置新建或重开记录，不得沿用本记录宣称已批准。

**批准人：** 不适用（未保留偏离）\
**批准日期：** 不适用\
**复审日期：** 正式 MISRA 工具首轮报告时\
**关闭日期：** 2026-10-10（代码整改消除）\
**备注：** 关闭只表示已识别的无类型接口已消除，不代表 MISRA 整体符合、A0 或产品准入。

## 6. 后续门禁

1. CKG-005 确认认证构建源码清单，证明 `SafetyCandidateValidation/host/**` 不进入目标固件。
2. CKG-006 选定静态分析工具、版本和规则配置，生成可追溯报告。
3. 模块负责人、功能安全负责人和测试负责人分别完成可整改性、安全影响和验证证据评审，项目负责人完成保留审批；实际人员由项目质量计划或职责表指定。
4. 每次 CPU2 发布复核文件范围、工具诊断、批准状态和替代方案。
5. 在上述事项完成前，`CPU2-DEV-2026-001` 和 `CPU2-DEV-2026-002` 保持“待批准”；`CPU2-DEV-2026-003` 保持“已整改消除，待工具复核”，不得解释为正式符合或放行依据。
