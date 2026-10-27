# CPU2 安全与非安全代码隔离实施计划

资料分工（2026-10-13）：[需求与实施方案](界位安全测量需求与实施方案.md)维护当前需求和目标设计；[实施与验证记录](界位安全测量实施与验证记录.md)保存原第 1.1～1.3.18 节及详细实施/测试。本文历史阶段和哈希按原输入解释，不因文档拆分重新验证或开放安全启动。

- 日期：2026-10-14
- 完整源到候选会话：输出构造直接消费304字节 SCFG 源，旧244字节缩减源/重复Relay原值型及SOCS封印已退役；AO十三原值完整进入schema5/180输出和schema6/384会话，绑定输入实测1296字节。非零修正/阻尼仅冻结，过程目标明确返回待落实；产品代码、固件及实际启动门禁不变，详见[实施记录第1.3.28节](界位安全测量实施与验证记录.md#output-full-session-20261014)。
- S05 完整参数源：在原保存结果中冻结 AO 原十三字段和 DO1～DO4 各十三字段，与五个测量值共用一个 Safety 发布修订及 SCFG schema 3 封印。新增完整捕获 Public API 与旧测量捕获共用一次验证；普通持久布局、共享协议、CubeMX 和实际安全启动门禁不变。输出资格、仿真实态及目标板栈/时序仍未完成，详见[实施记录第 1.3.27 节](界位安全测量实施与验证记录.md#s05-full-source-20261014)。
- S01 精简完成：AO、继电器、方式 5 配置/输入、raw 余量和结果内容六组纯转发 C/H 全部取消；受控候选/主机直接使用原安全接口，四个 Internal 接口保持私有。候选现为 27 个 C、54 个 C/H、92 个现行导出及 11 个退役导出，产品禁止集合仍 103；历史计数按各自日期解释。验证与删除前备份见[实施记录第 1.3.26 节](界位安全测量实施与验证记录.md#s01-rest-wrappers-20261014)。
- 最新继电器收口：复用原 RELAY 登记覆盖完整 Init/Update/SetChannel 和清锁存请求，不新增资源、参数或公开接口；未获准不改普通状态，已登记处理完成原四路批次和最终状态提交前不报排空。14,112组配置/141,120次状态对照、关闭/故障/重入注入及CPU2 Debug最终边界通过；安全启动、真实交接和台架仍关闭。详见[实施记录原第 1.3.18 节](界位安全测量实施与验证记录.md#legacy-1-3-18)；以下各步证据按历史输入解释。
- 最新归还失败传播：AD5421帧/序列、AO整次更新及四路Relay写入不再吞掉登记归还失败；软件条件错误与原SPI诊断并存，已有整机首故障保留。480组归还失败注入、普通行为对照、三处旧实现拒绝试验及CPU2 Debug最终边界通过。150产品TU、Safety16 C/18 H未变，真实关闭协调器/安全writer/台架仍未完成，安全启动关闭；详见[实施记录原第 1.3.17 节](界位安全测量实施与验证记录.md#legacy-1-3-17)。
- 最新取消分离：AD5421 与 AO 已把普通输出正常关闭按 STATE_SWITCH 传播；损坏/耗尽保持调用条件失败，取消不新增硬件故障、不发布未下发目标、不伪报恢复。9,408组驱动普通对照、264组AO流程对照及关闭/故障分支测试通过，CPU2 Debug构建和最终边界通过；产品仍无关闭调用，归还失败传播和完整安全接管未完成，实际安全启动关闭。详见[实施记录原第 1.3.16 节](界位安全测量实施与验证记录.md#legacy-1-3-16)；Safety16 C/18 H和150产品TU未变。
- 最新 AO 请求收口：普通 AO 的唯一待刷新标志移入既有安全输出登记模块，整次初始化/更新增加 AO_SERVICE 登记；关闭撤销未执行请求，不提前结束正在更新的访问。普通暂停/恢复、请求合并及更新入口的124416条五步切片序列对照通过，CPU2 Debug 增量与最终链接边界通过。没有新 C 文件、参数仓或 CubeMX 钩子，实际关闭/安全启动仍无产品调用；详见[实施记录原第 1.3.15 节](界位安全测量实施与验证记录.md#legacy-1-3-15)。当前仍150 TU、Safety16 C/18 H，头边6条；前步计数和全门禁均按对应历史输入解释。
- 最新普通输出登记：新增一个共用在途登记模块，接到 AD5421 单帧、完整初始化/恢复序列及四路继电器最终写入口；普通代码仅可开始/归还登记，关闭/排空只在 Internal 且暂无产品调用。8 种资源组合、256 种掩码对照、4 个关闭插入点及 CPU2 Debug clean-first 通过。当前产品150 TU、Safety16 C/18 H（Public9/Internal9）；未完成真实输出 owner、挂起业务交接或实机验证，不开放安全启动，详见[实施记录原第 1.3.14 节](界位安全测量实施与验证记录.md#legacy-1-3-14)。以下各阶段计数和 HEX 结论只对应各自历史输入。
- 最新普通复用：AD5421 驱动的整数电流→DAC 换算已移入既有 Safety AO 文件，普通驱动通过新增窄 Public 头调用同一实现；单次写入及错误返回不变。65540 个输入×3 种返回值、4 套相关主机、ARM 及 CPU2 Debug 增量构建通过；本步函数实际进入普通调用链，因此 HEX 已变化。当前 Safety 为15 C/16 H（Public8/Internal8），产品仍149 TU；实际安全启动与输出 owner 仍关闭，详见[实施记录原第 1.3.13 节](界位安全测量实施与验证记录.md#legacy-1-3-13)。下列“HEX 未变”仅对应各自历史步骤。
- 最新四路反馈核对：在既有 `safety_output_targets.c/.h` 增加一个只读纯函数，按当前 HSI 真值表比较四路 NC/NO，逐路报告缺失和不符；不增加状态机、参数仓或硬件动作。65,536 组真值、相关两套主机、六个行为反例、ARM、边界及 CPU2 增量构建通过，HEX 未变。单次一致不等于去抖、时限或实物到位；真实反馈和输出 owner 仍未接入，详见[实施记录原第 1.3.12 节](界位安全测量实施与验证记录.md#legacy-1-3-12)。
- 最新结果到输出衔接：新增 host-only `SafetyOutputBindingCandidate_BuildProcess()`，复用会话校验、完整 reader、位置绑定/窄化和唯一输出目标算法，拒绝跨会话、过期、关门和错误单位。已有完整流水线实际调用它；两套相关主机程序、单模块 ARM、源码/依赖边界及六个行为反例通过。生产源/构建不变，实际启动仍关闭；详见[实施记录原第 1.3.11 节](界位安全测量实施与验证记录.md#legacy-1-3-11)，不能把离线值级调用当成真实输出 owner 已实现。
- 最新输出接线：AO 唯一算法移入 `Safety/Output`，新增同轮 AO/四路目标组合，失败不交付部分结果；未就绪/故障统一 22.0 mA 和四路断开。仅计算值对象，未接真实 owner 或硬件。当前产品149个TU、Safety15个C文件；3套相关主机、3个ARM模块、3个行为变体及CPU2 clean-first通过，HEX不变。详见[实施记录原第 1.3.10 节](界位安全测量实施与验证记录.md#legacy-1-3-10)；以下前一步计数与旧完整门禁仍按各自输入解释。
- 前一步实现更新：继电器报警唯一纯算法移入 `Services/Safety/Output/safety_relay_output.c`，类型位于 `Public/safety_relay_output.h`；旧候选接口仅保留同型转发。当时产品为 147 个 TU、Safety 13 个 C 文件；7 套相关主机测试、3 个 ARM 模块、4 个转发反例和 CPU2 clean-first 通过，HEX 与整理前相同。普通调用未改变、安全启动仍关闭；详见[实施记录原第 1.3.8 节](界位安全测量实施与验证记录.md#legacy-1-3-8)，下文旧计数和全门禁记录均不代指本次源树。
- 正式要求更新：当前 2-5、2-13～2-16 Word 正文已统一四路；已确认软件可控 22.0 mA、独立通信保护约 24 mA、全温范围 0.03% 综合误差及外部看门狗不超过 100 ms 设计方向。实际保护/反馈实现和硬件时序并未完成，不能把文档更新当成程序已实现；详见[实施记录原第 1.3.9 节](界位安全测量实施与验证记录.md#legacy-1-3-9)。
- 离线接线进度：四路来源5、协议39、只读未准入菜单及“安”字点阵已接入；命令17由两端白名单和CPU2内部队列在动作前拒绝。两端Debug clean-first、字体、参数与离线合同检查通过；实物未连接，普通测量实物零影响未验收。原有构建身份及历史全门禁记录不能覆盖本次新源码，详情见[实施记录原第 1.3.7 节](界位安全测量实施与验证记录.md#legacy-1-3-7)。
- 最新优先决定：DO1～DO4 均为安全输出；允许先做离线菜单、协议及运行衔接，但实际安全启动仍关闭。当前输出 schema 3/132 字节、会话 schema 4/336 字节、`SSCC` 序列 332 字节；7 套相关主机测试、3 个 ARM 模块及边界检查通过。下列 2026-10-12 布局与全门禁摘要保留为历史，不是新四路全门禁证据。详见[实施记录原第 1.3.6 节](界位安全测量实施与验证记录.md#legacy-1-3-6)；正式验收顺序不等同于离线代码开发顺序。
- 2026-10-12 历史会话接线记录（当前四路布局见上文）：在已有 `SafetySessionConfigCandidate` 增加必需的同代输出快照，构造及运行配置派生均拒绝缺失、跨代和损坏值；只扩展既有纯值合同，不新增状态机或持久参数。schema 3 会话为 288 字节，`SSCC` 规范序列为 284 字节；5 个直接受影响主机程序已通过。完整 Debug 门禁已通过，详见 `tmp/safety-session-output-20261012/validation-manifest.json`；原来与现在的区别及产品未接入范围见[实施记录原第 1.3.3 节](界位安全测量实施与验证记录.md#legacy-1-3-3)。
- 最新输出参数决定：DO1～DO4 显式使用“安全界位”，原参数不兼容就拒绝安全启动；严格四路冻结仍在候选链。2026-10-13 已将来源 5 接入两端枚举、菜单、参数校验/加载及 LTD 协议 39；普通域中该来源不可用时固定逻辑报警/软件线圈失电。实际安全启动、受控参数提取、切换 owner 和真实安全输出仍未开放，详见[实施记录原第 1.3.7 节](界位安全测量实施与验证记录.md#legacy-1-3-7)。
- 状态：目标架构已形成；本轮 host-only 里程碑已在保留既有 `SafetyRuntime_Tick()` ABI、普通测量过程和 CubeMX 管理边界的前提下，将唯一 Step 的真实 transition 经 `SafetyRuntime_TickObserved()`、owner、ingress 同调用链带出并绑定完整输入 CRC；稳定结果候选可从 STOP 后 counter 42 初态消费 43/44/45，并在 45 形成 content。ResultPort 已增加可重复只读的 `PreparePublish()` 与最终提交 `CommitPreparedPublish()`，唯一 `SafetyResultPublishCandidate` 再把 stable witness、OPEN/fault gate、payload seqlock 和 owner/capability 成组结果收敛到两阶段 host-only 发布边界；产品坐标值与来源 authority、安全测量产品适配、产品 Tick 调度、正式 Result 接入和真实故障动作仍关闭，A0、全部正式门禁及 `production_admitted=0` 不变
- 2026-10-12 实现更新：运行核已显式区分 `STOPPING_FOR_REVERSAL` 与 `STOPPING_FOR_STABILITY`，分别绑定 `CONTROL_REVERSAL` 与 `CONTROL_STABILITY` 停车目的；停车待决期间只允许同一 `MOTION_STOP`，取消可接管同一待决 STOP 而不重复下发。当前唯一可直接产生控制 STOP 的状态是 `SEARCHING`，因此成功停稳后统一回 `SEARCHING` 并建立 post-stop 新样本屏障；`TRACKING` 离开死区时先完成结果失效并回 `SEARCHING`。若以后允许 `TRACKING` 直接产生控制 STOP，必须先增加并封印返回状态，不能沿用当前简化合同
- 2026-10-12 需求更新：用户已确认安全范围包括 AO 和继电器，总故障响应上限为 2 s；上游产品需求/CG01 固定安全故障 22.0 mA、DO1/DO2 常开报警。正常量程和每路报警阈值/回差复用系统参数并冻结会话快照；SIL 未就绪与故障均固定 22.0 mA 和 DO1/DO2 常开报警，但未就绪本身不锁存故障。详细优先级、原始文件 hash、HSR-0510 检测＋反应预算及尚缺的物理反馈见[实施记录原第 1.3 节](界位安全测量实施与验证记录.md#legacy-1-3)；这些目标尚未完成产品接入
- 2026-10-12 验证补充：运行核仍为 31 个顶层用例；第 31 组已分别从真实事件序列进入反向停车和稳定前停车，验证待决样本不推进算法、取消/重复取消保留同一 STOP 编号与绝对期限、STOP→SENSOR_STOP→RESTORE_READY→IDLE 完整退出，以及失败/未知回执、等于 deadline 的成功/取消和外部故障同轮冲突。每个停止态覆盖 6 条结果分支，合计 12 条；这不增加产品状态、接口或 Safety TU，也不证明真实端口停稳时序
- 适用对象：CPU2 固件开发、功能安全、测试和评审人员
- 2026-10-12 输出候选更新：安全 AO 改为 0.001 mA 直接线性换算和最后一次就近舍入，未就绪与故障均固定 22.0 mA，不再消费普通初始电流。新增 `safety_relay_output_candidate.c/.h` 和第 35 套主机程序，复用原有四级阈值、非锁存回差和 1～7 报警组合的纯值语义，未就绪/故障强制常开报警。输出配置源/快照缩为 136/84 字节 schema 2。35 套源码主机程序连同既有 ParamStorage 切片形成 36 个正向执行体；产品 Safety TU、普通测量和 CubeMX 清单不变。详细变更、精度边界、最新正式需求及未接入部分见[实施记录原第 1.3.2 节](界位安全测量实施与验证记录.md#legacy-1-3-2)；完整证据以本轮任务清单为准，AO 内置诊断及物理反馈尚未完成。
- 代码事实基线：Git HEAD `e4491cba9fb3`（CPU2 V1.46.1.0、CPU3 V1.45.1.0、共享协议 38）以及分支 `codex/safety-interface-a0` 当前工作树。当前候选代码和其它未提交改动仍须在后续门禁中冻结 tree hash、补丁清单、完整构建身份和 ordinary golden baseline，不能把主机验证写成产品准入事实

## 1. 目的

本计划用于把 CPU2 中与 SIL2 目标安全功能有关的代码，从现场通信、普通测量、维护和开发调试代码中逐步隔离出来，在单一生产固件内形成可审查、可验证和可追踪的安全软件边界。

除明确说明参数发布路径外，本文所称“产品入口”均指界位安全测量的产品命令、运行调度或结果发布入口；现有参数保存流程已经执行普通域到 Safety Public 的单向参数发布，不得据此推导界位安全测量已经接入产品。

本文描述目标方案和实施顺序，不表示当前代码已经完成隔离，也不构成 SIL2 达成或认证结论。代码实现、构建检查和主机测试不能替代危害分析、安全需求分配、硬件失效率分析、诊断覆盖率、FTTI、故障注入、目标板测试和独立评审证据。

本计划中的界位安全测量专项以 [界位安全测量需求与实施方案](界位安全测量需求与实施方案.md) 为当前详细基线。该专项已确认采用单固件运行时切换、固定方式 5、独立安全实现和现有测量零影响方案。旧双版本资料仅作为长期参考；与本专项冲突时，以专项方案为准。

当前 host-only 实现顺序已推进到：先以唯一运行核调用点关闭 `Step -> TickObserved -> owner -> ingress -> stable -> content` 来源链，再由两阶段 ResultPort 与唯一 publication coordinator 把 stable witness 校验、完整 payload 提交、正确 gate 开放、owner 完成推进和能力退休组合为同一值级事务。该里程碑只说明主机候选的准备/提交顺序和成组输出已经实现，不得外推为产品端到端原子发布；真实端口、authority、并发/中断模型、产品入口和目标板原子性仍须另行实现与证明。

## 2. 已确认前提和待冻结边界

本计划以当前软件架构资料中的以下安全功能边界为前提：

```text
传感器安全通信协议承载的 DM4 运行数据 Profile
    -> 界位安全判断
    -> CPU2 安全状态机
    -> 4-20 mA 安全输出和 HH/H/L/LL 继电器报警输出
    -> 输出反馈诊断、故障锁存和看门狗监督
```

这是本次完整目标安全功能链，已包括 AO 和 DO1～DO4。当前纯算法/主机里程碑仍止于不可达运行核、结果值链及局部参数快照；这些已完成部分不能替代最终物理输出。输出合同/快照在批次 B 验证，真实适配与所有权在 C 实现，闭门联调在 E 取证，F 才能完成产品准入；独立安全/transition 心跳、IWDG 门禁、实际输出反馈和 2 s 总预算均是产品开放前置。

下列前提已确认；固定输出值和总响应上限按[实施记录原第 1.3 节](界位安全测量实施与验证记录.md#legacy-1-3)执行，物理通道映射、反馈、分项预算及本地恢复权限仍须由 HSI、硬件评审和目标板证据冻结：

1. CPU2 是安全功能执行主体；CPU3、显示、Modbus、HART 和日志不作为唯一安全动作通道。
2. 安全运行态只接受由传感器安全通信协议建立的会话和安全输入；会话建立或保持失败后进入定义的安全状态，不自动降级到 DM4 普通 V4、V3 或 DSM 协议。
3. 密度、水位、罐高、标定、强制运动、维护仿真和开发调试不属于本次认证安全功能。
4. 单一固件的普通运行域可以保留非安全业务，但这些业务不能直接写安全参数、清除安全故障或驱动安全输出。
5. 安全故障先使结果无效并禁止新运动，直接命令 22.0 mA 和 DO1～DO4 常开报警；普通故障电流、保持、仿真、修正和触点配置不得覆盖。正常量程/报警阈值沿用同一参数仓；SIL 未就绪也使用 22.0 mA 和 DO1～DO4 常开报警，不消费普通初始电流；人工本地恢复和诊断复验仍须通过，首版远程复位不开放。总故障响应及 HSR-0510 诊断检测＋反应均满足 2 s 总预算。

上述产品语义发生变化时，应先更新安全功能边界和模块分级，再调整构建清单和代码结构。

## 3. 当前源码事实

### 3.1 已有基础

- 传感器安全通信协议已实现现行线格式 `0x02` 的公共帧、端点与总线状态、客户端、监控、服务、传输、身份和 DM4 运行数据 Profile，集中在 `LTD_MAIN_CPU2/Services/Sensor/Protocols/SensorSafe/{Core,Runtime,Identity,Profiles}/`；退役线格式 `0x01`/运行帧 `0xA1` 的实现已物理删除，只保留历史和负向拒绝证据。
- 4-20 mA 输出已经主要收口到 `Services/AoOutput/ao_output.c`，继电器输出已经主要收口到 `Services/Relay/relay_output.c`。
- 故障处理、电机控制、编码器、参数 CRC、FRAM 双副本和传感器驱动抽象已有可复用基础。
- 已有安全协议契约、主机测试和 CPU2 集成检查工具，可作为后续回归基础。

### 3.2 尚未形成的隔离

| 范围 | 当前事实 | 主要影响 |
| --- | --- | --- |
| 构建配置 | CMake 的 `CPU2_BUILD_VARIANT=debug/release` 控制产物后缀和 USART1 RX 宏，`CMAKE_BUILD_TYPE` 独立控制优化/调试信息；CubeIDE 另有 Debug/Release 配置 | 仅写“debug/release”不能唯一标识产物，必须绑定构建系统、两个 CMake 轴、解析后宏、工具链和源码哈希 |
| USART1 构建差异 | CMake 宏由独立的 `CPU2_BUILD_VARIANT=debug/release` 解析为 `1/0`，不由 `CMAKE_BUILD_TYPE` 决定；当前四个 CubeIDE 配置均未定义该宏，按头文件缺省值解析为 1，且存在两个同名 Debug 和两个同名 Release ID | `CPU2_BUILD_VARIANT=release` 清理并关闭 USART1 RX，当前 CubeIDE 配置却启动 RX DMA；A0 必须按 configuration ID 和 recipe 分别冻结基线，明确决策与回归前不改宏、不合并身份 |
| 调试代码 | 所有 `Application/Src/service_debug/*.c` 均进入当前 CMake/CubeIDE Debug/Release 源码集合；优化/调试信息随各构建配置变化 | 调试代码仍存在于正式固件映像和依赖图中，构建配置不构成源码隔离 |
| 安全目录 | 当前已有 `Services/Safety/{Public,Internal,Core,Measure/InterfaceLevel,Input,Config,Port}` 最小候选子集 | 纯控制核、参数快照和复合输入纯校验已有所有者，但命令、资源、真实 SensorSafe/位置/运动端口、结果 gate、恢复和监督尚未接入 |
| 测量调度 | `ProcessMeasureCmd()` 同时分发现有普通测量和维护命令 | 新安全命令必须在进入该普通前置链之前分流 |
| 全局状态 | 多个 Application 和 Services 文件直接访问 `g_deviceParams`、`g_measurement` | 非安全模块可直接影响安全判断依赖的数据 |
| 参数写入 | Modbus 路径会把候选寄存器数据写入全局参数，再校验、回滚或提交 | 通信层直接接触安全参数实体，写权限未隔离 |
| 安全输出 | `AoOutput` 和 `RelayOutput` 封装普通硬件写入；普通来源保持既有维护屏蔽，协议39来源5不可用时固定报警且不受屏蔽 | 普通服务仍依赖全局配置/状态，不能被安全代码反调；真实安全owner、反馈与模式交接尚未接入 |
| 故障处理 | 故障锁存、全局状态、停机、打印和错误日志位于同一处理链 | 安全动作与非安全诊断存在控制耦合 |
| 看门狗 | TIM4 中断按节拍直接刷新 IWDG，未对主循环和完整安全周期进行健康投票 | 部分软件失效可能仍持续喂狗 |
| 传感器协议 | SensorSafe 公共核心、DM4 运行数据 Profile 和主机契约已实现；DM4 生产安全准入仍关闭，尚无生产调用入口 | 尚未形成实际安全输入链路，生产路径仍使用 DM4 普通 V4 协议 |
| UART6 | SensorSafe、DM4 普通 V4、无线 AT 配置和传感器探测共享 UART6 及其所有权切换 | 安全模式的资源优先级和禁止降级规则尚未落地 |
| 模块分级 | 已提交基线覆盖 134 个生产源码候选；当前工作树包含 12 个 Safety 生产编译单元，当前 CMake manifest 共 146 个 TU，其中 `Services/**/*.c` 为 61 个。条件无关词法清单覆盖 145 个产品 C、177 个产品头、合计 322 个产品 C/H 文件和 1322 条 include 记录 | 本轮 4 个 CMake 双轴身份分别建立了坐标换算独立编译单元后当前源树的 observed/object/final 三链，绑定 `source_hash=bc5c012e198593f40cfa146395c4dcc567d49695287160bd9853b70ebaf7001d`；4 个 CubeIDE 身份也已按当前工作树完成 cleanBuild、schema 4 双次一致采集及对象/MAP闭包。Decision 20 正式绑定保持 `open_not_approved`；目标范围仍是 6 项纳入、2 项排除，当前机器候选包纳入两个 CMake 对角身份和 4 个 CubeIDE 身份，只排除两个当前交叉轴，`proposal_hash=cd1aba1173c367ac2665ec929e2b75d1b4cd44aba37b5826370b13d7b91518f4`。六份测试配置候选均为 `unapproved_candidate_open_inputs` 且测试未执行，不构成批准、计划身份集或正式产物回执。A0 仍阻断，`production_admitted=0`，post-link/whole-image 干扰、普通 golden 和正式批准仍未完成 |

## 4. 目标架构

### 4.1 目标目录和职责

```text
LTD_MAIN_CPU2/Services/Safety/
├── Public/
│   ├── safety_fixed_frequency.h          # 候选已存在：普通域可单向复用的纯算法
│   ├── safety_position_coordinate.h      # 已存在：位置坐标换算Public纯算法合同
│   ├── safety_config_snapshot.h           # 候选已存在：不可变配置快照合同
│   ├── safety_config_source_integrity.h   # 候选已存在：参数源规范化封印
│   ├── safety_interface_measure.h
│   ├── safety_interface_types.h
│   ├── safety_command_contract.h
│   ├── safety_command_mailbox.h
│   ├── safety_runtime_domain.h
│   ├── safety_resource_ledger.h
│   ├── safety_result_gate.h
│   ├── safety_fram.h
│   ├── safety_motion.h
│   ├── safety_position.h
│   ├── safety_time.h
│   ├── safety_r65_write.h
│   └── safety_transition_handoff.h
├── Internal/                     # 不进入S2/S3 include path的S0/S1私有头
│   ├── Core/
│   │   ├── safety_deadline_internal.h     # 候选已存在：绝对deadline纯算术合同
│   │   └── safety_runtime_internal.h      # 候选已存在：安全运行核私有状态
│   ├── Arbiter/
│   ├── Measure/
│   │   └── safety_motion_protection_internal.h # 已存在：产品私有动态保护与raw余量投影合同
│   ├── Input/
│   │   ├── safety_input_snapshot_internal.h # 候选已存在：复合输入私有值合同
│   │   └── safety_fixed_frequency_input_internal.h # 已存在：方式5输入产品私有投影
│   ├── Config/
│   │   ├── safety_resolved_timing_internal.h # 候选已存在：解析后时序内容合同
│   │   └── safety_fixed_frequency_config_internal.h # 已存在：方式5配置产品私有投影
│   ├── Output/                   # 目标待创建：安全输出值快照和回执私有合同
│   ├── Port/
│   └── Diagnostics/
├── Core/
│   ├── safety_deadline.c                  # 候选已存在：受检加法和半开边界
│   ├── safety_runtime.c                   # 候选已存在：单事件/单动作纯运行核
│   ├── safety_supervisor.c
│   ├── safety_state.c
│   └── safety_fault.c
├── Arbiter/                       # S1唯一writer，优先于目录前缀分类
│   ├── safety_resource_ledger.c
│   ├── safety_runtime_gate.c
│   ├── safety_boot_incarnation.c
│   └── safety_fram_arbiter.c
├── Measure/
│   └── InterfaceLevel/
│       ├── safety_fixed_frequency.c       # 候选已存在：固定方式5纯整数控制
│       ├── safety_motion_protection.c      # 已存在：产品私有动态保护、双边余量及raw快照投影
│       ├── safety_interface_measure.c
│       ├── safety_interface_control.c
│       └── safety_interface_result.c
├── Input/
│   ├── safety_input_snapshot.c            # 候选已存在：三路复合输入纯校验
│   ├── safety_fixed_frequency_input.c      # 已存在：方式5输入产品私有唯一实现
│   ├── safety_position_coordinate.c        # 已存在：位置坐标换算产品唯一实现
│   ├── safety_sensor_input.c
│   └── safety_position_input.c
├── Config/
│   ├── safety_config_snapshot.c           # 候选已存在：共享参数冻结快照
│   ├── safety_config_source.c             # 候选已存在：Safety自有已提交参数POD镜像
│   ├── safety_fixed_frequency_config.c     # 已存在：方式5配置产品私有唯一实现
│   └── safety_resolved_timing.c            # 候选已存在：解析后时序内容快照
├── Output/                       # 目标待创建：AO/DO1～DO4受控执行与反馈诊断
├── Port/
│   ├── safety_sensor_port.c
│   ├── safety_uart6_handoff.c
│   ├── safety_restore_journal.c
│   ├── safety_r65_write_broker.c
│   ├── safety_power_port.c
│   ├── safety_motion_port.c
│   ├── safety_position_port.c
│   ├── safety_input_port.c
│   ├── safety_command_port.c
│   └── safety_time_port.c
└── Diagnostics/
    ├── safety_diagnostics.c
    └── safety_watchdog.c
```

方式 5 配置/输入、raw 位置余量和结果内容的唯一实现已位于上述产品私有目录；对应旧转发文件已取消，受控主机/候选直接使用原私有接口。传感器、位置、运动三路冻结观察到输入源的投影、解析后时序身份包络、本地限制、会话组合、运行态配置/样本投影、运行核所有者、位置坐标合同、资源台账、payload seqlock、完整结果快照、稳定结果选择和结果可见性等存续研究代码仍位于下列 host-only 边界；产品接入须完成对应来源、并发及准入要求：

```text
LTD_MAIN_CPU2/SafetyCandidateValidation/
├── candidate/
│   ├── safety_config_generation_candidate.c      # 普通持久化完成到独立安全代次的纯值映射
│   ├── safety_config_generation_candidate.h      # host-only 策略参数、状态和结果合同
│   ├── safety_motion_input_source_candidate.c
│   ├── safety_motion_input_source_candidate.h
│   ├── safety_position_coordinate_candidate.c
│   ├── safety_position_coordinate_candidate.h
│   ├── safety_position_input_binding_candidate.c
│   ├── safety_position_input_binding_candidate.h
│   ├── safety_position_input_source_candidate.c
│   ├── safety_position_input_source_candidate.h
│   ├── safety_resolved_timing_constraints_candidate.c
│   ├── safety_resolved_timing_constraints_candidate.h
│   ├── safety_resolved_timing_envelope_candidate.c
│   ├── safety_resolved_timing_envelope_candidate.h
│   ├── safety_resource_ledger_candidate.c
│   ├── safety_resource_ledger_candidate.h
│   ├── safety_result_gate_candidate.c
│   ├── safety_result_gate_candidate.h
│   ├── safety_result_invalidate_candidate.c
│   ├── safety_result_invalidate_candidate.h
│   ├── safety_result_payload_seqlock_candidate.c
│   ├── safety_result_payload_seqlock_candidate.h
│   ├── safety_result_publish_candidate.c
│   ├── safety_result_publish_candidate.h
│   ├── safety_result_update_publish_candidate.c
│   ├── safety_result_update_publish_candidate.h
│   ├── safety_result_snapshot_candidate.c
│   ├── safety_result_snapshot_candidate.h
│   ├── safety_runtime_fault_handoff_candidate.c
│   ├── safety_runtime_fault_handoff_candidate.h
│   ├── safety_runtime_fault_result_close_candidate.c
│   ├── safety_runtime_fault_result_close_candidate.h
│   ├── safety_runtime_ingress_candidate.c
│   ├── safety_runtime_ingress_candidate.h
│   ├── safety_runtime_owner_candidate.c
│   ├── safety_runtime_owner_candidate.h
│   ├── safety_runtime_projection_candidate.c
│   ├── safety_runtime_projection_candidate.h
│   ├── safety_runtime_result_binding_candidate.c
│   ├── safety_runtime_result_binding_candidate.h
│   ├── safety_runtime_result_port_candidate.c
│   ├── safety_runtime_result_port_candidate.h
│   ├── safety_sensor_input_source_candidate.c
│   ├── safety_sensor_input_source_candidate.h
│   ├── safety_session_config_candidate.c
│   ├── safety_session_config_candidate.h
│   ├── safety_stable_result_candidate.c
│   └── safety_stable_result_candidate.h
└── host/
    ├── test_sensor_safe_transaction_sequence.c
    ├── test_safety_fixed_frequency_input.c
    ├── test_safety_interface_pipeline.c
    ├── test_safety_motion_clearance.c
    ├── test_safety_motion_input_source.c
    ├── test_safety_position_coordinate.c
    ├── test_safety_position_input_binding.c
    ├── test_safety_position_input_source.c
    ├── test_safety_resolved_timing_constraints.c
    ├── test_safety_resolved_timing_envelope.c
    ├── test_safety_resource_ledger.c
    ├── test_safety_result_content.c
    ├── test_safety_result_gate.c
    ├── test_safety_result_invalidate.c
    ├── test_safety_result_payload_seqlock.c
    ├── test_safety_result_publish.c
    ├── test_safety_result_update_publish.c
    ├── test_safety_result_snapshot.c
    ├── test_safety_runtime_owner.c
    ├── test_safety_runtime_result_port.c
    ├── test_safety_sensor_input_source.c
    ├── test_safety_session_config.c
    └── test_safety_stable_result.c
```

当前 `candidate/` 与 `HOST_TESTS` 已增加独立安全配置代次、初次发布、TRACK 更新发布、结果失效协调器及传感器、位置、运动三路输入投影的独立测试，ResultPort 与 `test_safety_interface_pipeline.c` 也使用同一组两阶段/失效接口。当前清单固定为 32 个 candidate C 编译单元、64 个 candidate C/H 文件、100 个 defined symbols、35 套 `HOST_TESTS`，另有 1 个 generated ParamStorage 切片，正向本机可执行共 34 个；产品禁入清单为 102 个符号（100 个现行候选定义符号加 2 个退役符号），可编译并执行的行为变异为 37 个。上面的 `host/` 树只展开与这些 host-only 候选直接相关的程序；配置快照程序同时覆盖普通持久化完成到独立安全代次的首次映射、幂等重放、同代冲突、回退、普通代次跳号仍只推进一代、保留值和维护锁；`test_safety_result_publish.c` 覆盖初次发布，`test_safety_result_update_publish.c` 覆盖 N+1 更新，`test_safety_result_invalidate.c` 覆盖失效成组提交、幂等、重放、故障和对象边界，`test_safety_sensor_input_source.c` 作为第 30 套覆盖冻结 SensorSafe 观察到安全传感器输入源的投影，`test_safety_position_input_source.c` 作为第 31 套覆盖冻结位置观察投影，`test_safety_motion_input_source.c` 作为第 32 套覆盖冻结运动观察投影；pipeline 另覆盖三路实际输入投影、故障路由、SEARCHING 重发及 CANCEL/EXITING 交叠。完整 candidate gate 覆盖全部主机程序、155 项窄口径静态/源码变异、三路输入投影各自独立的 3 个 alias-first 前置顺序内存变体、37 个可编译行为变异、ARM 候选编译/清单和产品 ELF/MAP 排除检查；新增 9 项均不计入既有 155，这些程序仍不是产品适配器或产品入口。

`SafetyConfigGenerationCandidate_ApplyCompletion()` 实现 Decision 25 的 host-only 纯值行为候选：第一个已持久确认的 ordinary 完成事件取得调用方给定的非零安全初值；同一 ordinary generation 与同一持久内容 CRC 重放不变，同代不同 CRC 拒绝为冲突，较小 generation 拒绝为回退，任何严格较新的 ordinary generation 都只把独立 safety generation 加一，不继承普通代次跳号。调用方给定的维护阈值是第一个禁止签发的 safety generation；到达前一代后再出现新完成事件时只封印维护锁，不吸收该事件。`UINT32_MAX` ordinary generation 固定拒绝。该映射已接入 host-only 会话配置与完整结果流水线：会话只接受已初始化、未锁定且与快照 ordinary generation/持久化 CRC 一致的状态并封印独立 safety generation；START、稳定结果、结果门禁、首次发布、TRACK 更新、失效和再次发布均沿运行上下文使用该安全代次，结果链不再把它与 ordinary generation 做数值等同比较。该候选不选择产品初值、维护阈值、持久化布局、回滚锚、迁移/恢复出厂语义或 recommission authority；`Init()` 仅构造主机测试对象，不是重新投运入口。它不访问 ParamStorage、FRAM、命令或产品安全快照，不接产品安全测量入口，也不改变当前产品仍直接记录 ordinary completed generation 的事实。

`SafetySensorInputSourceCandidate_Project()` 只消费一个冻结的 `SensorSafeSnapshot + fake read receipt`，仅接受 DM4 Level/Water 功能 `0x02` 和固定 44 字节 payload。它校验 Monitor 成功结果、来源/会话/Profile、Profile 配置 CRC、安全参数 CRC、before/snapshot/after generation、流/样本序号、必需字段、频率域、公共 status 精确值、`safety_diag == 0`、半开有效期和有效年龄重算；诊断影响矩阵获批前，`LOW_SIGNAL_QUALITY`、`POWER_INVALID` 和其它任意非零诊断均失败关闭。质量只接受显式三态裁决的 `QUALITY_ACCEPTED`；`signal_quality` 与 `supply_voltage_mv` 只按线格式解码，不在本层推导产品数值、变化率或恢复阈值。checker 另以内存静态变体分别拒绝把首次 `observation` 内容读取移到别名拒绝前、把 `out_source` 清零移到别名拒绝前，以及让 overlap helper 读取对象内容；这 3 项是独立 alias-first 门禁，不计入既有 155 项窄口径。`test_safety_interface_pipeline.c` 已删除 sensor 字段直接手填并改经该投影构造，但 generation 双读、质量结论和 receipt 仍由 host fake authority 提供。该候选不调用 Monitor/Service，不签发真实 receipt，不证明供电诊断、并发或 authority，不接 UART/HAL/DMA/ISR，不进入产品构建，也不开放安全测量入口。

`SafetyPositionInputSourceCandidate_Project()` 只把一份冻结的 host fake 位置观察投影为 `SafetyInputPositionSource`。它绑定 boot/session/time domain 和 actual/expected source identity，要求 generation before/after 相等且为正常活跃值，明确拒绝 `0`、`UINT32_MAX - 1` 和 `UINT32_MAX`；同时要求 live value receipt、显式 `ACCEPTED`、零保留字段及 `capture_at_ms <= observed_at_ms < expire_at_ms`。raw 位置覆盖完整 `int32_t`，不在该候选中发明产品位置范围。精确/部分重叠在首次读写前拒绝并保持共享 arena，独立语义失败才清零输出，双向紧邻允许成功；对应 3 个 alias-first 静态变体不计入既有 155。该候选不接编码器、普通测量、真实 receipt/authority 或任何硬件，也不形成产品位置输入入口。

`SafetyMotionInputSourceCandidate_Project()` 只把一份冻结的 host fake 运动观察投影为 `SafetyInputMotionSource`。它绑定 boot/session/time domain、actual/expected source identity、fact/accepted/applied tag 及期望 tag，要求 generation before/after 相等且拒绝 `0`、`UINT32_MAX - 1` 和 `UINT32_MAX`，只接受显式 `ACCEPTED`、零保留字段和 `capture_at_ms <= observed_at_ms < expire_at_ms`；`STOPPED` 必须速度为 0，`UP/DOWN` 必须速度非 0 且不为 `UINT32_MAX`，但不定义产品最大速度。其 exact/partial/adjacent 与失败副作用合同和位置投影一致，另有 3 个 alias-first 静态变体排除在既有 155 之外。该候选不接 `MotorControl`、真实运动端口、硬件、receipt 或 authority。三路投影仍严格 host-only；真实 `SafetyInputPort`、结果门、权限以及 Monitor/Service/InputPort/UART/HAL/DMA/ISR/MotorControl 接入仍属于后续批次 C。本次不修改产品代码、普通测量、CubeMX、协议版本、A0、Decision 20 或 `production_admitted=0`，也不把批次 B/C 写为完成。

目录本身不是隔离证据。每一层还必须有明确依赖方向、数据所有权、写权限和构建门禁。`Public/` 只保存跨运行域 ABI；跨两个以上 S0/S1 编译单元的私有声明放入所属 `Internal/<层>/` 并命名为 `*_internal.h`，单文件声明保持 `static`。禁止包含 `.c`，Public 头不得包含 Internal 头或暴露私有结构，S2/S3 include path 不得包含 Internal；S0/S1 每条 internal include 也进入显式边清单。头文件规则单独验证，不计入已提交基线 134 个或当前工作树 144 个生产源文件统计。

以上目录树为目标结构，标注“已存在”的条目才代表当前源码事实。`Output/` 与 `Internal/Output/` 属于已纳入专项的待实现目录，复用同一业务参数仓和批准的底层驱动；普通 AO/Relay 保留兼容接口和既有普通行为，安全态由安全 owner 取得唯一输出执行权。`safety_watchdog.c` 承载发布所需的最小独立心跳；长期完整监督投票和自检治理另按分配需求推进，不预先创建第二套业务配置或重复诊断实现。

当前工作树只落地了未接安全测量命令和运行入口的最小候选子集：`Public/safety_fixed_frequency.h` 与 `Measure/InterfaceLevel/safety_fixed_frequency.c` 提供可由普通域单向复用的纯整数算法；普通 `ParamStorage` 已调用 `Public/safety_config_source_integrity.h` 的纯封印函数，并仅经 `Public/safety_config_snapshot.h` 的 `SafetyConfigSource_Invalidate/Stage/Activate()` 把值副本单向发布到 Safety 自有镜像，不获得 Safety 私有访问权；`Internal/Core/safety_runtime_internal.h` 与 `Core/safety_runtime.c` 保存仅安全闭包可见的运行状态，并对发布待决期间的新样本失败关闭、同步撤销内部结果、校验同一动作 applied 时刻之后的运动事实，重复外部故障也保留首故障原因和首个外部码；`Internal/Core/safety_deadline_internal.h` 与 `Core/safety_deadline.c` 提供受检 `start + duration` 和双时刻严格小于 deadline 的纯算术边界，现由产品入口不可达的候选 runtime 用于冻结动作、样本和搜索期限，但仍不验证真实时域/epoch/receipt、独立非运动回执捕获时刻或参数准入，也未接入 SensorSafe Monitor；`Internal/Measure/safety_motion_protection_internal.h` 与 `Measure/InterfaceLevel/safety_motion_protection.c` 是动态保护距离、双边 raw 余量和 `SafetyMotionClearanceProjection_Evaluate()` 的产品私有唯一实现。raw 投影只从同一份已校验输入快照的局部副本读取当前位置与 min/max 边界，再复用同模块纯算术核；它不接收或映射 UP/DOWN，不判断坐标极性、单位、位置/保护距离来源、年龄或 receipt，也不授予运动；`Config/safety_config_source.c` 持有已提交参数 POD 镜像且完全不包含 `system_parameter.h`，`Config/safety_config_snapshot.c` 只从该 Safety 自有镜像构造不可变快照，schema 1 ABI 固定为 60 字节；该依赖倒置复用现有一套参数存储，不新增 FRAM 读写，也不打开产品安全测量入口；`Internal/Config/safety_resolved_timing_internal.h` 与 `Config/safety_resolved_timing.c` 要求有效配置和调用方提供的已准入 DM4 Level/Water 合同，重算 Profile 配置摘要、完整复制八项 timing 并生成内容封印，但不查询 registry、不签 authority，也不包含尚无权威来源的目录摘要、安全参数摘要、`config_epoch` 或本地限制，因此不是完整 resolved-timing receipt；`Internal/Input/safety_input_snapshot_internal.h` 和 `Input/safety_input_snapshot.c` 以纯值方式校验三路身份/代次、年龄、全部两两偏斜、固定单位和 post-stop 屏障并生成内容封印，schema 1 ABI 固定为 240 字节。`SafetyInputSnapshot_Build()` 在首次读取组合源或清零输出前检查两个完整对象表示，精确及双向部分重叠均返回 `INVALID_ARGUMENT` 且保持整段存储不变；两个方向紧邻但不重叠仍成功，空源及其它失败继续清零独立输出。两个结构的总长度和每个字段偏移均由命名常量、`sizeof` 与逐字段 `offsetof` 静态断言约束，不改变字段或普通测量语义。

`Public/safety_position_coordinate.h` 的对外纯算法合同保持不变；本轮把 `SafetyPositionCoordinate_Convert()` 及其私有重叠检查从 `Measure/InterfaceLevel/safety_motion_protection.c` 移入 `Input/safety_position_coordinate.c`。新文件只承担 raw count 到工程坐标的受检换算；运动保护文件只保留保护距离、双边 raw 余量和快照投影。该拆分不改公开 ABI、数值规则、失败清零、普通测量调用链或产品安全测量可达性。

SensorSafe V2 当前另已收紧终止值子合同：Bus 仅允许 `transaction_seq=1..65534`，65534 是最后正常值，下一次分配在编码和 transport 发送前锁存 Bus；Frame 将控制事务全 1 和运行帧 `stream_seq/sample_counter` 全 1 作为非法终止值；Monitor 允许线序号 `0xFFFFFFFE` 作为最后正常值，并在接受任一最后正常值后置位粘滞耗尽待决，最后快照只保留原有效期，下一帧、到期、STOP/失效或重新 Arm 都返回序列耗尽；generation 的 `0xFFFFFFFD` 是最后可发布值并在 `0xFFFFFFFE` 终止值饱和，terminal reader 清零输出并失败关闭。受跟踪的 `host/test_sensor_safe_transaction_sequence.c` 还覆盖 HELLO/Arm 不可恢复、完整 Service 同一故障只推进一次 Monitor 代次、Bus 进入 `SAFE_LOCKED`、transport 进入 `DISABLED`，以及 STOP 不发送且不遗留 pending。这些只是终止值与局部收容子合同；`boot_incarnation_id` 下的唯一初始化权、未来获准恢复权威、产品 result gate/hard-stop、ISR 固定队列、真实端口和产品入口仍未完成，A0 与 `production_admitted=0` 保持不变。

`SafetyFixedFrequency_Step()` 现先检查输出指针，再在首次读取 `config`、`input`、`current_state` 内容或写入 `transition` 前，对三个非空输入与聚合输出逐对检查完整对象表示。任一精确或双向部分重叠都返回 `INVALID_ARGUMENT`，并保持涉及对象及完整测试容器不变；三个对象对的 9 个拒绝布局由 `0x1FF` 掩码锁定，3 个“一个输入为空、另一非空输入仍与输出重叠”的优先级布局由 `0x7` 掩码锁定，三个对象对的双向紧邻共 6 个布局必须成功。只有确认对象独立后才清零输出；此后的空输入、配置、状态或计算失败继续保持非空输出全零。既有 Step 四参数 ABI、结果码、结构布局和纯算法数值语义不变；Safety Public 源码 API 面新增只读 `SafetyFixedFrequency_TransitionIsCanonical(config, transition)`。产品对象会编译该入口，但当前没有产品调用入口；本轮 4 个当前 CMake 身份的最终 ELF 对 Step/validator 分别完成零命中复核，绑定 `source_hash=bc5c012e198593f40cfa146395c4dcc567d49695287160bd9853b70ebaf7001d`。两个 CMake 交叉轴属于当前稳健性观测并按计划范围排除，4 个 CubeIDE 身份也已形成当前对象/MAP闭包，但 4 个 CMake 身份才承载本段最终 ELF 符号和预处理结论；所有观测均不构成正式产物回执或产品准入。host-only 重叠布局使用 `union`，仍形成 MISRA C:2012 Rule 19.2 Advisory 偏离候选；产品 helper 已改为直接接收 `const unsigned char *`，调用点从具体对象指针到字符类型指针的转换按 Rule 11.3 字符类型例外处理，原 Rule 11.5 偏离候选已消除。helper 使用两个固定上界的线性地址扫描，最坏成本由 O(first_size * second_size) 降为 O(first_size + second_size)，固定最坏扫描成本仍须纳入目标板 WCET。validator 以 transition 自带的 `current_state/input` 调用与 Step 共用的私有 `SafetyFixedFrequency_BuildTransition()` 重建期望值，再逐一比较全部逻辑字段，不调用 Step、不写调用方对象；因此可拒绝伪造的 deadband、direction、speed 或 stable-result 字段，但不证明值的 provenance、authority，也不消除检查与使用之间的 TOCTOU。checker 先固定 raw provider 指令白名单仅现有 4 条 include 并禁止 `#if/#define`，再要求 `SafetyFixedFrequency_BuildTransition()` 恰好 1 个私有定义、Step/validator 2 个直接调用且 0 个宏或其它非直接引用，并用 host compiler `-E -P` 与本轮 4 个当前 CMake 身份各自 capture report 的 observed compile argv 驱动 `arm-none-eabi-gcc -E -P` 后再次验证 1 个定义和 2 个调用；该拓扑证据证明本轮 4 个 current CMake 身份，不外推到 4 个 CubeIDE 不同 recipe 的预处理拓扑、汇编别名或正式批准构建回执。

候选冻结配置 CRC 无域前缀，按两个配置结构的全部字段形成 13 次 U32、52 字节固定小端逻辑序列；运行状态 CRC 另以 `SRT1` 域、27 个其余 U32 状态值和 9 个 U64 时刻值形成共 28 次 U32 加 9 次 U64、184 字节固定小端逻辑序列。检查器锁定配置/状态结构字段、共享 CRC helper、状态域值、初值、末异或和两条精确更新序列，并分别在内存中删除 `maximum_position_01mm` 与 `last_now_ms` 更新，要求对应静态合同拒绝；两个变异均不落盘、不编译、不执行。现有 31 个顶层运行核用例中，第 30 个直接覆盖共享配置校验器的 1 个有效基线、9 个逐项非法不变量和 2 个合法边界，第 31 个覆盖控制 STOP 待决期间取消接管同一动作且不重复下发 STOP；外部故障用例另覆盖其与待决动作期限、样本期限、结果期限及冻结配置损坏四类同 Tick 冲突，均须保持 `EXTERNAL + TRIP`。其余用例还验证活动态把合法最大位置放宽 1 且不重封印时，下一轮以 `INVALID_CONFIG + TRIP` 失败关闭；元数据组验证已封印空闲态水位未经重封印回退后，较旧时间戳启动在发出 `SENSOR_START` 前以 `INVALID_STATE + TRIP` 失败关闭。第 29 个顶层用例锁定 `SafetyRuntime_Tick()` 四对象别名合同：`current_runtime`、`event`、`next_runtime` 和 `action` 形成 6 个无序对象对，只允许 `current_runtime` 与 `next_runtime` 精确同址；其余 5 对精确同址和全部 6 对的双向部分重叠共 17 个布局，必须在首次对象内容读写前返回 `INVALID_ARGUMENT`，并保持四个对象完整表示不变。测试以静态数组长度断言、覆盖 C-N partial 的显式 offset 约束和 18 位布局掩码锁定 17 个拒绝组合；checker 以重叠 helper 去注释/字面量并消除空白后的完整精确源码、Tick 同口径精确源码前缀和后续三个锚点顺序，锁定 helper 只比较受界字节地址且重叠拒绝早于首次参数内容读写。它先在内存中构造“把 `runtime = *current_runtime` 移到拒绝前”和“在 helper 受界循环中读取对象字节值”两个源码静态变体，要求分别被门禁拒绝，再临时写入 `tmp/` 并以真实 runtime 源集和严格选项编译成功；两个变体为避免在禁止重叠布局上主动触发无效类型读取而不执行。用于构造重叠对象的 `union` 仅存在于 host-only 测试，形成 MISRA C:2012 Rule 19.2 Advisory 偏离候选，正式合规声明前须完成项目偏离审批；正常路径的固定线性字节地址比较成本须在产品接入前纳入目标板 Tick WCET。该证据不识别完整且自洽、带有效 CRC 的旧运行快照；生产接入仍需结构体外单调 session/generation 锚。

`SafetyCandidateValidation/candidate/safety_resolved_timing_envelope_candidate.c/.h` 以 host-only S1 test-support-only 源先复制并复核完整 `SafetyResolvedTimingSnapshot`，要求其中 `profile_key`、`profile_contract_crc32`、`profile_config_crc32`、`config_crc32c` 与调用方七项身份逐值一致，再把 `profile_catalog_crc32`、`safety_param_crc32`、`config_epoch` 与完整内层快照按固定 68 字节小端序列生成外层 CRC32C+反码。身份结构固定 28 字节、包络 schema 1 固定 76 字节，并用总长度和逐字段偏移静态断言约束。新增三项只是调用方纯值；该候选不查询 registry/参数存储、不验证 authority、不冻结本地限制、不签 resolved-timing/admission receipt、不授予 arm/permit，也不接产品入口。

`SafetyCandidateValidation/candidate/safety_resolved_timing_constraints_candidate.c/.h` 继续以 host-only S1 test-support-only 源完整保留并复核上述 76 字节身份包络，再绑定 `sensor_input_max_age_ms` 和 `max_report_or_detection_ms` 两个调用方纯值，分别执行 `0 < sensor_input_max_age_ms <= timing.max_data_age_ms` 和 `max_report_or_detection_ms >= timing.max_inter_report_ms`。对象 schema 1 固定为 100 字节，以 `SRTC` 域和 96 字节逐字段小端序列生成 CRC32C+反码；失败时非空输出全清零，并支持包络或身份与输出重叠。主机向量固定 golden CRC32C `0xE37EBBA6`。这只冻结两条数值不等式，不验证限制值 authority，不定义 Monitor 检测、调度抖动和端口 WCET 的组成，不签正式 resolved-timing/admission receipt，不授予 arm/permit，也不接产品入口。

`SafetyCandidateValidation/candidate/safety_session_config_candidate.c/.h` 进一步作为 host-only S1 test-support-only 的会话配置纯值组合层。它先局部复制并复核独立安全代次状态、完整 60 字节配置快照、100 字节时序限制、期望时序身份及同代输出快照；代次状态必须有效、已初始化且未进入维护锁，`last_ordinary_generation/last_persisted_crc32` 必须与快照逐值相同，配置和时序身份的 `config_crc32c` 也必须相同。随后经 candidate 薄兼容入口调用产品私有唯一配置投影，从同一快照重新派生 24 字节方式 5 六字段配置；132 字节输出快照须经 IsValidForMeasurement 复核并完整纳入外层封印。schema 4 固定为 336 字节，顶层偏移固定为 `0/4/8/12/16/20/80/180/204`，以 `SSCC` 域和 332 字节逐字段小端序列计算 CRC32C+反码；失败清零并支持五种输入与输出重叠。`IsValidForIdentity()` 重新验证非保留安全代次、嵌套封印和六字段投影，不能用重新计算的外层 CRC 掩盖合法但来自其它投影的配置。主机向量固定 golden CRC32C `0x3DB95709`，并故意使用 ordinary `11`、safety `1`。START 与完整结果流水线都使用 `safety_config_generation`；普通代次只在会话建立时用于映射状态与配置快照一致性检查。该对象不建立 boot/session/time-domain authority、不签 authority、receipt、admission、arm 或 permit，也不接产品入口。

`Services/Safety/Config/safety_fixed_frequency_config.c` 与 `Services/Safety/Internal/Config/safety_fixed_frequency_config_internal.h` 提供产品私有唯一配置投影 `SafetyFixedFrequencyConfigProjection_Build()`：它在首次读取来源或写入输出前拒绝输入输出 exact/partial 重叠并保持完整 arena；对象独立后才复制并复核完整 `SafetyConfigSnapshot`，再且仅再映射目标频率、死区、最小/最大速度、频差满量程和稳定样本数六字段，并调用 Public 纯算法配置校验。`Services/Safety/Input/safety_fixed_frequency_input.c` 与 `Services/Safety/Internal/Input/safety_fixed_frequency_input_internal.h` 提供产品私有唯一输入投影 `SafetyFixedFrequencyInputProjection_BuildForContext()`：它先检查来源、上下文和输出全部三个无序对象对，再复核完整 `SafetyInputSnapshot`、逐值匹配 boot/session/time-domain/config generation/config CRC、拒绝时钟回拨和半开 consume deadline 到期，最后且仅再投影频率、样本序号和已确认实际运动方向。`Services/Safety/Measure/InterfaceLevel/safety_motion_protection.c` 与 `Services/Safety/Internal/Measure/safety_motion_protection_internal.h` 提供产品私有唯一 raw 位置余量投影 `SafetyMotionClearanceProjection_Evaluate()`：它先拒绝来源/输出任意字节重叠，再从同一份已校验输入快照局部副本提取当前位置和 min/max raw 边界，恰好一次复用同模块双边余量纯算术核，并把底层失败固定映射为 `SOURCE_INVALID`。三个产品私有接口均不签 receipt/permit，不把上下文或保护距离纯值解释为 authority，也不接安全测量产品入口。配置、输入和 raw 位置余量的候选转发 `.c/.h` 已于 2026-10-14 删除，受控主机/候选直接使用既有 Internal 类型、常量和接口，不新增另一份校验、映射、时间或失败处理。主机向量直接驱动原 raw 位置余量产品实现，以 `0x7` 掩码锁定精确重叠和两个方向的部分重叠及完整 arena 保持，并验证输入/输出两个方向的紧邻布局成功且相邻输入不变；保护距离仍由调用方作为纯值提供。该产品投影不读取或映射 UP/DOWN，不冻结坐标极性、单位或保护距离来源，不签 receipt/permit、不授予运动，也不接正式位置门禁。`Services/Safety/Result/safety_result_content.c` 的唯一实现完整复制已校验的 `SafetyInputSnapshot`；旧候选结果内容转发已删除，测试直接复用它，同时绑定普通非零 `closed_gate_epoch` 和显式零保留字段，并增加 `SRCC` 外层 CRC32C+反码；schema 2 固定为 264 字节，以 36 字节规范字段序列封印并用总长度和逐字段偏移静态断言约束。它拒绝 epoch 0 和保留终止值；S3 host/checker 只驱动测试。

`SafetyCandidateValidation/candidate/safety_position_coordinate_candidate.c/.h` 增加 host-only 不可变位置坐标纯值合同。definition、contract、raw sample 和 value 固定为 88、104、40 和 80 字节；合同和值分别以 `SPC1` 100 字节和 `SPV1` 76 字节规范小端序列封印。合同接受调用方明确给出的 ENCODER/MOTOR count mode、固定 64 位 source identity、禁用 auto-switch、raw baseline receipt/count、contract ID/generation、工程单位、带符号工程原点、SAME/OPPOSITE 极性、非零 `uint32_t` 有理比例、闭区间 raw/工程边界和唯一“最近半值远离零”规则；Build 同时验证两个 raw 端点的受检换算、工程范围和严格单调性。Convert 要求样本逐值匹配合同、来源和 baseline，逐样本 generation/value receipt 只要求 live 并原样传播；换算先扩宽再相减，只用 `uint64_t` 受检乘除和显式 `int64_t` 加法溢出检查。`SafetyPositionCoordinateCandidate_NarrowEngineeringValueToInt32()` 先复核合同和值的完整绑定，再要求调用方提供的非保留单位合同 ID 与值中 ID 相等，只有工程值位于 `INT32_MIN..INT32_MAX` 时才显式窄化；单位错配、越界或其它非重叠失败均清零独立输出，contract/value/output 任意重叠则在首次内容读写前拒绝并保持对象。它不读取普通参数、编码器、电机、FRAM 或硬件，不选择产品来源、值或单位含义，不做自动回退、UP/DOWN 映射、bottom correction 或 rebase，不签 authority/receipt/permit，也不连接 Input、Runtime、Result 或产品入口。

`SafetyCandidateValidation/candidate/safety_position_input_binding_candidate.c/.h` 增加 host-only 位置输入值级绑定。它先完整校验 `SafetyInputSnapshot`，只要求坐标 raw sample 的 `position_raw_count`、`position_generation` 和 `position_value_receipt_tag` 与同一快照逐值相等，再复用上述坐标 Convert；值复核接口同时验证完整合同、值封印和同一三元组。Bind 的 snapshot/contract/raw/value 四对象六种对象对及 Matches 的三输入三种对象对在精确或双向部分重叠时，都必须在首次内容访问前拒绝并保持对象；即使另一输入为空，也不得通过清零重叠输出破坏剩余输入。其它失败清零独立输出。checker 还精确冻结重叠 helper、两组对象对清单和两个入口在首次参数内容访问前的前缀，并以内存源码变体证明“提前读取 snapshot”和“helper 读取对象字节内容”都会被静态门禁拒绝。候选 helper 已直接接收 `const unsigned char *`，原候选核心 Rule 11.5 风险已消除；host 测试中为故意重叠布局保留的 Rule 11.3 直接不兼容对象指针转换和重叠布局 `union` 分别登记为 `CPU2-DEV-2026-002` 与 `CPU2-DEV-2026-001`，均为待批准且不得进入产品构建。正式合规声明前须完成验证软件范围确认、工具复核和偏离审批，产品接入前还须验证固定上界地址比较的 WCET。该模块只关闭 Input 与坐标值之间的交叉拼接缺口，不选择真实 source/count mode/baseline/工程单位，不构造 `SafetyRuntimeSample`，不写 Result，不签 receipt/permit，也不连接产品入口。

该 host-only schema 不等于 Decision 4 对应的产品坐标合同。产品接线前还必须冻结真实 source authority/receipt、产品参数值、方向映射和 rebase 语义，并明确 `engineering_unit_contract_id` 到 runtime `0.1 mm` 的映射。候选工程值为 `int64_t`，现有 `SafetyRuntimeSample.position_01mm` 为 `int32_t`；虽已实现单位匹配和可表示性检查的受检窄化候选，仍须正式选择该方案或调整 runtime ABI，禁止把候选存在写成产品决策，更禁止隐式 cast。在这些决策关闭前，继续禁止 Input -> Runtime -> Result 串接。

普通方式 5 的现状不能直接继承为安全位置合同：它消费 `g_measurement.debug_data.sensor_position`，首次搜索使用当前 `g_deviceParams.position_count_mode`；当当前为编码器且 `position_source_auto_switch == 1` 时，普通命令层会建立电机基线、切到电机记步并重新搜索。出厂默认虽是编码器且关闭自动切源，但这只是普通可变参数默认值，不是安全 authority。首版安全测量的建议基线是固定独立 Safety 端口的编码器 raw count并禁用会话内自动切源；端口须同时给出 source identity/generation、样本 receipt/捕获时刻、valid/fault，启动条件不满足即拒绝。该建议尚待 Decision 4 批准；电机局部周长线性分支和非线性卷筒模型均暂不准入首版。

编码器普通公式可作为需求取证，而不能直接复用实现：以 `g_encoder_count` 为 raw 时，当前 4096 count/rev 和周长参数对应 `position_01mm = tankHeight_01mm + raw * encoder_wheel_circumference_001mm / 409600`，极性为 SAME；但普通实现采用浮点并向零截断，候选 schema 1 使用最近半值远离零，二者不能宣称逐位等价。回零、探底修正、罐高、编码器周长、位置源或 motor baseline 变化都必须视为坐标合同换代边界；首版最简单的会话规则是关闭结果门、撤销结果和稳定链，退出后以新合同代次重入，而不是会话内热更新。

`SafetyCandidateValidation/candidate/safety_runtime_projection_candidate.c/.h` 增加 host-only 运行态纯值投影层。`BuildConfig()` 只把已校验 `SafetySessionConfigCandidate`、期望时序身份和调用方显式 limits 机械映射为 `SafetyRuntimeConfig`：方式 5 六字段来自 session，sample timeout 来自 `max_report_or_detection_ms`，result timeout 来自配置快照 search timeout，最大样本年龄来自 `sensor_input_max_age_ms`，动作超时和最大样本序号增量不设隐式默认值，位置上下界先检查 `int32_t` 可表示性。`BuildSampleForContext()` 先复用同一上下文的复合输入投影，再按消费时刻分别重算 sensor、position、motion 三路年龄，检查 post-stop 半开期限、同一快照位置三元组、单位 ID 和 `int64_t` 到 `int32_t` 的受检窄化，全部通过后才发布 `SafetyRuntimeSample`。BuildConfig 四对象的 6 个无序对和 BuildSample 五对象的 10 个无序对由精确源码合同冻结；任一重叠在首次内容读取或输出写入前拒绝并保持对象，独立语义失败清零输出，成功只一次发布。主机行为对全部单一非空对象对分别覆盖 exact、双向 partial 和双向紧邻：BuildConfig 的 18 个拒绝布局以 `0x3FFFF`、12 个成功布局以 `0xFFF` 锁定，BuildSample 的 30 个拒绝布局以 `0x3FFFFFFF`、20 个成功布局以 `0xFFFFF` 锁定；拒绝时完整 context 逐字节保持，紧邻布局由静态偏移断言证明无填充。该动态证据不穷举空参数伴随其余对象重叠或多对象同时重叠；host-only `union` 仍形成 MISRA C:2012 Rule 19.2 Advisory 偏离候选。checker 另拒绝 5 个别名前置静态变体和 1 个 fixed-bound 短路变体。

`host/test_safety_interface_pipeline.c` 以三份冻结的 host fake 观察分别经 `SafetySensorInputSourceCandidate_Project()`、`SafetyPositionInputSourceCandidate_Project()` 和 `SafetyMotionInputSourceCandidate_Project()` 构造 sensor/position/motion 源，再以合成参数、复合输入、位置合同和值串联现有运行核；三路字段均不再直接手填：START、搜索、MOVE、STOP 的顺序不变，STOP 完成后以 counter 42 的真实 owner 状态初始化 stable binding；counter 43、44、45 均只经 `SafetyRuntimeIngressCandidate` 推进。owner 在每轮恰好调用一次 `SafetyRuntime_TickObserved()`，该入口与既有 `SafetyRuntime_Tick()` 共用唯一 Tick 内核和唯一 Step 调用点；ingress 把有效 observation 的完整 transition 与本次完整 `SafetyInputSnapshot.content_crc32c` 及反码绑定后交给稳定消费者。稳定结果依次为 `NO_CONTENT`、`NO_CONTENT`、`CONTENT_READY`，counter 45 形成 content；测试不再另行调用 Step 伪造 stable transition。同轮 `RESULT_PUBLISH` 票据仍绑定 source CRC、position-value CRC 和精确 `consume_deadline_ms`。pipeline 已接入 ResultPort 两阶段接口和唯一发布协调器，并在提交后完成 snapshot 回读与 prepared 重放拒绝；严格 C11、全警告和 `-fanalyzer` 编译及执行均已通过。

host-only ResultPort 与唯一 publication coordinator 已实现。`Prepare()` 只读重验 current owner/input/position/config/stable/binding/capability/gate/slot，并纯准备 ResultPort、seqlock committed slot、OPEN gate 和故障关闭 gate；`Commit()` 先重建并逐值重验全部输入，最后一个可失败步骤才调用 ResultPort `CommitPreparedPublish()`。`OK` 成组返回推进后的 owner/capability、OPEN gate 和新 committed slot；`COMMITTED_FAULT_LOCKED` 成组返回故障推进后的 owner/capability、TRIP/TERMINAL gate 和原 slot；其它失败清零输出并保持当前 owner/capability/gate/slot。独立主机测试已用 `SafetyResultSnapshotCandidate_Read()` 读回成功值；pipeline 也已通过严格 C11、全警告和 `-fanalyzer` 编译及执行，完成 snapshot 回读并拒绝 prepared 重放。该值级边界仍不证明产品原子性、authority、并发、ISR/DMA 归属、真实端口或产品入口，普通测量、CubeMX、产品构建、A0、全部正式门禁及 `production_admitted=0` 均不改变。

`SafetyCandidateValidation/candidate/safety_stable_result_candidate.c/.h` 使用 schema 4 的 120 字节稳定绑定状态和 116 字节规范 CRC 序列，只保存调用方唯一方式 5 owner 的摘要、普通非零 `closed_gate_epoch` 和显式零保留字段，不保存第二份算法状态。`SafetyStableResultCandidate_Init()` 仍接受 pristine owner，同时新增受检 STOP 后初态：`sample_seen=1`、`last_sample_counter` 为 live 值、`stable_sample_count=0`、`result_valid=0`；初始化仅把该 last counter 保存为首个可接受样本的严格下界和 owner 摘要锚，保持 `INPUT_BOUND=0`，该初态不算 stable 已消费输入。首个消费必须证明观测 transition 的 current state 正是该摘要和 counter，并接受严格递增且不超过冻结最大增量的新 post-stop 输入；随后冻结六项 post-stop 绑定。

唯一 owner 通过 `SafetyRuntime_TickObserved()` 在真实 Step 的同一调用栈中取得完整 transition，SAMPLE ingress 再用同一完整 `SafetyInputSnapshot.content_crc32c` 及反码构造 `SafetyStableResultCandidateObservedTransition`。消费者继续复核配置、current owner、完整输入、上下文、期限、post-stop 屏障、样本序号、CRC/反码、source 投影和只读 canonical transition；它不调用 Step/Tick、不推进 owner。pipeline 由 STOP 后 counter 42 初始化，真实消费 43/44/45，依次返回 `NO_CONTENT`、`NO_CONTENT`、`CONTENT_READY`，并在 45 形成与 next binding 匹配的 content。CRC 只用于随机损坏和纯值错配检测，不证明产品 provenance、authority 或无 TOCTOU；该候选自身不签 stable witness/closed receipt，但其值已由 host-only 发布协调器与 ResultPort、gate 和 seqlock 组合复核，且不改变既有 Step/Tick ABI、普通流程、CubeMX、A0 或生产准入。

当前 candidate 源码对 `SafetyFixedFrequency_Step()` 零直接调用；产品入口不可达的 `Services/Safety/Core/safety_runtime.c` 是工作树内唯一产品源码直接 Step 调用者并消费同一 transition。runtime-owner 每轮只经一次 `SafetyRuntime_TickObserved()` 间接复用该调用点，既有四参数 `SafetyRuntime_Tick()` 与其共用唯一内核并继续作为无观测兼容入口。有效 observation 只可能来自同轮实际提交的唯一 Step；SAMPLE ingress 在同一调用链将完整 transition 与同一 `SafetyInputSnapshot` 的 content CRC/反码绑定后交给 stable-result，stable-result 不调用 Step/Tick、不推进 owner。该链仍只形成 host-only 值级证据：canonical validator 和 CRC 不证明产品 provenance、authority 或无 TOCTOU。checker 继续锁定 raw provider、预处理后 1 个 evaluator 定义与 2 个直接调用，以及第三调用、间接调用和宏生成调用的失败关闭。产品 runtime 尚未接入正式唯一入口，原始词法、host/ARM 预处理和当前构建身份也不外推未观测构建或正式批准回执。stable/content 的 closed epoch 值级绑定不等于正式 closed/input receipt；`CONTENT_READY` 不构成产品开门能力。两阶段 ResultPort 与 publication coordinator 已作为 host-only 下一层实现，剩余缺口是产品端 authority、真实端口、并发/中断模型、产品入口和原子性证据；A0、正式门禁和 `production_admitted=0` 不变。

`SafetyCandidateValidation/candidate/safety_resource_ledger_candidate.c/.h` 以 host-only S1 test-support-only 纯值模型冻结 11 项资源的 phase、live、cleanup obligation 以及操作/台账双 generation。schema 1 对象固定为 76 字节，以 `SRL1` 域和 72 字节规范小端序列计算 CRC32C；资源按 `COMMAND_DOMAIN_GATE`、`UART6_HANDOFF_BARRIER`、`MOTION_LEASE`、`R65_SNAPSHOT_FREEZE`、`UART6_HANDOFF_NEUTRAL`、`UART6_SAFE_OWNER`、`UART6_RESTORE_CAPABILITY`、`UART6_RX_DMA`、`UART6_INFLIGHT`、`SENSOR_SAFE_SESSION`、`ORDINARY_RESTORE_JOURNAL` 的固定顺序编号。`ACQUIRING` 在首个副作用前建立 cleanup obligation 但 live 为 0；`HELD` 和 `RELEASING` 的 live 均为 1，释放成功的中性事实确认前不得提前清除；`UNKNOWN_CLEANUP_REQUIRED` 保留进入未知态前的 live 事实。所有非 `NOT_HELD` phase 都必须保留 cleanup obligation。每次 `ApplyFact/ConvertUart6Role` 调用都先精确匹配两个 generation；匹配后的重复事实返回 `NO_CHANGE` 且不推进代次，实际发生变化时台账代次严格加一。台账代次全 1 时对象仍可校验并允许匹配的 `NO_CHANGE`，但拒绝新变化。`NeedsContainment()` 同样要求调用方给出的预期 operation generation 和 ledger generation 均与对象精确匹配；任一不匹配、零代次或对象无效时一律保守返回仍需收容，双代次 `UINT32_MAX` 精确匹配仍按规范对象事实判断。UART6 仅允许 `NEUTRAL -> SAFE_OWNER`、`SAFE_OWNER -> RESTORE_CAPABILITY` 和 `RESTORE_CAPABILITY -> SAFE_OWNER` 三条单次值级转换。该候选不验证物理事实、authority 或 receipt，不提供真实并发原子性；`Init()` 不能阻止重置已发布对象或复用 operation generation，查询双代次匹配也不证明预期值具有 authority。它不创建产品 Arbiter writer，也不接任何产品入口。

上述水印恢复另由 checker 运行 3 个可编译行为变异：分别让 `INPUT_PENDING` 丢失待退休样本、让 `UPDATING` 在退休前提前清除 source visibility，以及让新上下文错误保留旧样本下界。每个变体都必须在相同严格编译选项下成功生成，并复用真实 `result_gate` 主机程序得到非零退出；编译失败或编译/执行超时都不能算作命中。checker 还运行 9 个 result-binding/owner 变异，分别放行 Prepare/IsValid 重叠、owner 票据错配、外层 CRC 篡改、source input CRC 证据遗漏、deadline 证据遗漏、内嵌上下文错配、通用入口错误接受 `RESULT_PUBLISH` 和 `SRI1` 运行态逻辑 CRC 重算绕过；另有 1 个运动余量重叠防护遗漏变异、1 个运行核对象别名拒绝结果篡改变异，以及 7 个资源台账变异：绕过事实迁移代次匹配、遗漏 `BEGIN_ACQUIRE` 的 cleanup obligation、在 `BEGIN_RELEASE` 时提前清 live 位、UART6 角色转换丢弃目标角色、绕过 `NeedsContainment()` 的预期操作代次匹配、绕过预期台账代次匹配、错误拒绝 `UINT32_MAX` 精确匹配。另有 5 个 payload-seqlock 变异，分别破坏奇数写标记、跨 session 序号单调性、第二次 sequence 观测、第二次 gate 观测和 terminal 优先级；新增 8 个 result-snapshot 变异分别绕过第二次 sequence、第二次 gate、完整 payload 投影、当前时刻投影、payload 无效分类、提交时刻跨模型绑定、terminal 优先级和失败清零；deadline 另增加 3 个变异，分别删除零时长拒绝、放行结果恰为 `UINT64_MAX` 和放行 deadline 本身为 `UINT64_MAX` 的半开比较。所有变体都必须使用对应 `HOST_TESTS` 真实源集和相同严格选项成功编译；runtime Tick 变体必须以专用退出码 29 被拒绝，其余 36 个变体必须以非零退出被拒绝，编译失败、错误退出码或编译/执行超时均不能算作命中。另有 2 个 runtime Tick 源码静态变体，分别把首次状态读取提前到重叠拒绝前和在 overlap helper 中读取对象字节值；它们必须被精确源码门禁拒绝，随后临时写入 `tmp/` 并以真实 runtime 源集严格编译成功，但不得执行。运动余量层另有 3 个只在内存构造、不落盘、不编译、不执行的源码静态变体，分别提前读取 `source_input`、提前清零 `out_clearance` 和让 helper 读取对象字节内容；位置输入绑定层另有 2 个同边界的源码静态变体，分别提前读取 snapshot 和让 helper 读取对象字节内容。上述静态变体均不属于行为变异；37 个可编译行为变异源码和可执行文件只写入本机临时构建目录，不计入现有 35 套 `HOST_TESTS` 或 36 个正向可执行，不进入产品构建，也不改变正式门禁或 `production_admitted`。

方式 5、动态运动保护、方式 5 配置投影、方式 5 输入投影、raw 位置余量投影、位置输入绑定和运行态投影的 7 个对象重叠 helper 统一采用固定上界、仅比较地址的扫描；`for` 条件只保留 `index < bound`，不再把 `overlaps` 放入循环条件。这个 fixed-bound 调整不改变原有重叠判定、拒绝结果、ABI 或算法数值语义，变化只在命中重叠后不再提前结束。checker 以完整 helper 精确源码合同锁定循环，并为每个 helper 构造 1 个恢复短路条件的内存静态变体。`SafetyFixedFrequency_Step()` 的对象副作用合同则已从可能先清零重叠输出修正为“先拒绝并保持全部对象”；checker 以 4 个具名内存静态变体分别覆盖首次配置读取提前、输出清零提前、helper 读取对象内容和错误放行 `current_state` 精确别名。产品私有 `SafetyFixedFrequencyConfigProjection_Build()`（由 host-only candidate 薄适配器驱动验证）同样在首次源读取和输出写入前拒绝 exact/partial 重叠并保持完整 arena，两个方向紧邻成功；checker 以 3 个变体锁定不得提前读取源、不得提前清零输出且 helper 不得读取内容。产品私有 `SafetyFixedFrequencyInputProjection_BuildForContext()`（由 host-only candidate 薄适配器驱动验证）对三对象全部三个无序对执行同类前置拒绝，以 4 个变体锁定不得提前读取来源、不得提前读取上下文、不得提前清零输出且 helper 不得读取内容。动态运动保护的 `SafetyMotionProtection_CalculateRequiredDistance()` 另有 3 个 checker-local 静态变体，分别拒绝保护距离项提前读取、输出提前清零和 helper 内容读取；传感器、位置、运动输入源投影还各有 3 个 alias-first 静态变体；这 12 项均不计入窄口径 155。运动余量别名边界仍有 3 个内存静态变体；稳定结果别名边界为 Init 4 个、ConsumeTransition 2 个及共享 helper 1 个共 7 个变体，其中 Consume 变体分别提前首次 `observed_transition` 读取或 `out_consumption` 清零；运行态投影另有 5 个变体，分别把 BuildConfig 的首次 session 读取或输出清零、BuildSampleForContext 的首次 source 读取或输出清零移到别名拒绝前，以及让 helper 读取对象内容。矩阵字段 `currentStaticSourceNegativeMutationCount = 155` 采用窄口径：统计 21 个指定 manifest 的 155 个逻辑 mutation ID，即 44 个 alias/fixed-bound、109 个 result pipeline 和 2 个 runtime CRC；其中 153 个仅作内存静态校验，2 个 runtime Tick ordering 变体会临时落盘并编译但不执行。result pipeline 包含 result-binding 31 项、ResultPort 19 项、ResultPublish 8 项、ResultUpdatePublish 10 项、ResultInvalidate 13 项、fault-handoff 10 项和 fault-result-close 18 项；前五组在原生与 CRLF 文本形态下均须拒绝。该值不是 checker 全量 mutation 总数，明确排除 20 个 stable-result unique-owner 变体（含省略 source input CRC 绑定和 canonical transition 校验）、closed-epoch、payload-seqlock ABI/API、枚举数值、三阶段终止和 reader 顺序精确合同、result-snapshot 的 336/648 字节布局、唯一 `Read` API、观测顺序、两个既有 reader 各一次复用、跨模型绑定、失败清零和成员别名精确合同、Step/canonical source-shape，以及共享 evaluator 第三个直接调用、函数指针间接调用和两级 token-paste 及 conditional-token-paste 生成第三调用、split-token target macro（host 不生成而本轮 current ARM 身份生成第三调用），且拆分式 `-D/-U` 必须 fail closed 等拓扑套件；raw provider 的 1 定义+2 直接调用+0 宏/其它非直接引用及 host compiler `-E -P` 与本轮当前工作树的四个 CMake 双轴身份各自 capture report 的 observed compile argv 原样保留 `-D/-U`（含函数式宏）并结合 include paths/target options 驱动的 `arm-none-eabi-gcc -E -P` 后 1+2 复核也不计入 155。这些预处理结论仍为 gate-neutral。fault-result-close 的 18 项逐一锁定 296 字节 Advance、160 字节 Commit、规范 continue 无操作、非规范 Decision 失败关闭、七域规范重算（含 result-binding/result-port/result-update-publish/result-invalidate）、Decision 逐字段比较、`CloseFromTrip` 恰好一次、已准备/待执行义务掩码、异常关闭清零、禁止第二次运行推进、允许的 gate 关闭结果集合及 result-binding/result-update-publish/result-invalidate 路由重算、原 gate 封存、Commit gate 绑定、Advance 重建比较及提交义务掩码。它们不计入 37 个行为变体、35 套 `HOST_TESTS` 或 36 个正向可执行。该证据只关闭已识别的源码顺序、对象副作用和 MISRA C:2012 Rule 14.2 复合循环条件风险，不构成整体 MISRA 符合性声明。

配置快照构造另有 2 个只在检查器内存中构造、不落盘、不编译、不执行的源码静态变体：一个把首次 `source` 内容读取提前到对象重叠拒绝前，另一个让 overlap helper 读取对象字节值；`SafetyConfigSnapshot_Build()` 完整前缀和 helper 精确源码门禁必须分别拒绝。它们不增加上述 37 个行为变异、35 套 `HOST_TESTS` 或 36 个正向可执行。

复合输入快照构造同样有 2 个只在检查器内存中构造、不落盘、不编译、不执行的源码静态变体：一个把首次 `assembly` 内容读取提前到对象重叠拒绝前，另一个让 overlap helper 读取对象字节值；检查器统一 LF/CRLF 后，`SafetyInputSnapshot_Build()` 完整前缀和 helper 精确源码门禁必须分别拒绝两个等价换行版本。helper 的两个 `for` 循环均只保留 `index < size` 单一循环边界并固定遍历完整对象表示，不以 `overlaps` 参与循环条件，避免引入 MISRA C:2012 Rule 14.2 偏离。主机向量另覆盖精确重叠、两个方向的部分重叠、两个方向的紧邻对象、空输入/输出和独立失败清零。重叠布局所用 `union` 只存在于 host-only 测试，形成 MISRA C:2012 Rule 19.2 Advisory 偏离候选；正式合规声明前须审批，固定线性地址比较成本也须在产品接入前纳入目标板 WCET。该证据不增加上述 37 个行为变异、35 套 `HOST_TESTS` 或 36 个正向可执行，也不改变任何正式门禁或产品准入状态。

解析后时序快照构造按同一失败关闭原则检查 `SensorSafeProfileContract`、`SafetyConfigSnapshot` 和输出快照三个对象的全部三对组合。任一非空对象对精确同址、两个方向的部分重叠或近尾对齐重叠，都必须在首次 `contract`/`config` 内容读取以及输出清零前返回 `INVALID_ARGUMENT`，并保持整个测试容器；任一输入为空时，另一输入与输出重叠仍先执行保持性拒绝。只有三对象两两独立时，空输入及配置/Profile 后续失败才继续清零非空输出。主机向量覆盖每对 1 个精确、2 个头部部分、2 个近尾部分和 2 个双向紧邻布局，另覆盖两个“输入为空但剩余对象重叠”和空输出保持。helper 使用固定 `index < size` 单一循环边界；host-only `union` 仍登记为 MISRA C:2012 Rule 19.2 Advisory 偏离候选，目标板 WCET 保持开放。checker 在统一 LF/CRLF 后分别拒绝提前读取 `contract`、提前读取 `config` 和 helper 读取对象字节值 3 个内存源码静态变体。该加固不改变 48 字节 schema、CRC 序列、ABI、37/32/33 统计、普通测量、产品入口或生产准入状态。

`SafetyCandidateValidation/candidate/safety_result_gate_candidate.c/.h` 在上述稳定状态/内容正确配对之后，仅建立 host-only 的结果可见性纯值生命周期：全零状态只表示 `ZERO_CLOSED/epoch 0` 且不能开门；调用方纯值上下文先建立非零 `CONTEXT_CLOSED`，首次结果要求 gate、stable 和 content 三者关闭门代次相等，并按匹配上下文、稳定内容、严格偶数 payload sequence 和 `assembled_at_ms <= commit_now_ms < read_deadline_ms` 转为 `OPEN`；保留的 `expected_closed_epoch` 只执行调用方期望值与当前 gate 的乐观比较，不是 provenance 或 authority。新输入必须先使旧结果进入不可读的 `INPUT_PENDING`。`SafetyResultGateCandidateInputIdentity` 以完整 `SafetyInputSnapshot` 的 `content_crc32c`、反码和 sample counter 表示 pending 身份；`AnnounceInputPending()` 校验反码关系后写入该三元组，`BeginPendingPayloadUpdate()` 只有在 content 携带同一完整输入 CRC 对及 sample、且关闭门代次相等时才进入 `UPDATING`，准备时要求 `max(assembled_at_ms, active_committed_at_ms) <= prepare_now_ms < read_deadline_ms` 并冻结 `prepared_at_ms`，最终仅在 `prepared_at_ms <= commit_now_ms < prepared_read_deadline_ms` 时以严格递增的新偶数 sequence 重新 `OPEN`。已有最后普通 sequence 时，首次开放、宣布 pending 或准备更新在发出下一写入许可前直接进入 `TERMINAL_CLOSED`；伪造保留 sequence 的请求仍作为普通语义错误进入 TRIP。纯 reader 只对调用方预先捕获的两份 gate 状态、两份 sequence、内容和当前上下文执行一致性判断，并要求内容关闭门代次等于 gate、`assembled_at_ms <= active_committed_at_ms <= now_ms < read_deadline_ms`；时间值 0 不是哨兵，字段是否存在由 gate state 判定。它不执行真实原子读、CAS、acquire/release 或 seqlock 写入。状态 schema 2 固定 128 字节，CRC 规范序列仍为 124 字节。checker 静态冻结 identity/state 字段、schema/长度、CRC 序列、`AnnounceInputPending()` 写入和 `BeginPendingPayloadUpdate()` 比较。主机用 baseline、仅 position raw 变化、position receipt+capture 变化、motion receipts 变化构造 4 个同投影合法完整快照：4 个自配对成功，12 个有向交叉配对均以 `INPUT_IDENTITY_MISMATCH` 失败关闭。CRC 只用于随机损坏和纯值错配检测，不证明 provenance、authority 或无 TOCTOU。状态转换 API 不会从 TRIP/TERMINAL 重开，但 `Init()` 只应在对象首次上电建立时调用，host-only 模型不能阻止调用方重新初始化或替换对象，正式产品仍需 boot 生命周期 authority。`read_deadline_ms` 只是调用方已经选择的纯值上界，不等于正式产品 `valid_until` 合同；候选不签 closed/stable receipt 或 update permit，关闭门代次也只是调用方可重构的纯值，不证明 boot/session/time/config authority，不调用 FRAM、CPU3、SensorSafe 运行入口、hard-inhibit 或普通测量，也不打开产品 result gate。

`SafetyCandidateValidation/candidate/safety_result_payload_seqlock_candidate.c/.h` 进一步把 payload 槽的单写者顺序和 terminal reader 必要条件拆成独立 host-only 纯值模型。schema 2 的 72 字节 metadata 与 264 字节 content 组成 336 字节完整 payload，352 字节槽固定经过 `EMPTY -> WRITING(奇数) -> PAYLOAD_READY -> COMMITTED(普通偶数)`；writer 只有在奇数标记建立后才校验并复制完整 336 字节 payload，最后提交偶数。最后普通偶数为 `UINT32_MAX - 3`，下一次 Begin 只进入 `TERMINATING` 并发布 `UINT32_MAX - 2` 终止奇数，同时保留 payload；随后两次显式 `InvalidateTerminal` 依次清除 payload 并进入 `TERMINAL_CLEAR_READY`、再发布 `UINT32_MAX - 1` 终止偶数 `TERMINAL`。session 切换不重置序号，两个终止准备态和 TERMINAL 对普通 writer 保持吸收。504 字节 reader 观测固定消费 gate-before、sequence-before、payload、sequence-after、gate-after 五步观测，要求两份 gate、两份普通偶数 sequence、当前 context、payload context、gate epoch、CRC 反码、样本号以及 `assembled_at_ms <= committed_at_ms <= now_ms < valid_until_ms` 关系全部一致；odd、撕裂、gate 改变、trip/terminal、旧 session/config/epoch/deadline 均拒绝并清零输出。主机程序另以 5 个可编译变异锁定奇数标记、跨 session 不复位、第二次 sequence/gate 观测和 terminal 优先。完整 payload 的 metadata/content 内部绑定也由 writer/reader 复核，旧 metadata-only writer-side content 值级缺口已在该 host-only 纯值模型内关闭，但 result gate 不变。该模型只定义值级状态机，不执行 Cortex-M4 atomic load/store、acquire-release 屏障、CAS/临界区、ISR/DMA 归属，不证明真实唯一 writer、WCET、authority、receipt 或 provenance；产品 gate 与完整 payload 的共同提交、真实 reader 和目标板并发证据仍是 A0 之后的独立工作，不接普通测量、CubeMX 或产品构建，seqlock/snapshot 单模块本身不建立发布事务；下游两阶段 ResultPort 与唯一发布协调器已关闭 host-only 值链，但产品 `ResultPort -> stable witness -> gate open -> snapshot` 原子链、A0 和 `production_admitted = 0` 仍关闭。

`SafetyCandidateValidation/candidate/safety_result_snapshot_candidate.c/.h` 在上述两个既有 reader 之上增加 host-only 完整结果快照读侧组合。唯一导出接口 `SafetyResultSnapshotCandidate_Read()` 接收 648 字节观测，固定顺序为 gate-before、sequence-before、完整 payload、当前 context 与 `now_ms`、sequence-after、gate-after；输出固定为 336 字节，即 72 字节 metadata 与 264 字节 content。函数不复制整份 648 字节观测，而是在任何失败清零前于栈上构造 504 字节 seqlock 观测，因此仍允许输出与输入 `payload_snapshot` 成员同址；源码对 `SafetyResultPayloadSeqlockCandidate_Read()` 和 `SafetyResultGateCandidate_IsReadable()` 各保留一个直接调用点，读取时先调用 seqlock reader，只有其接受后才把该观测中已受保护的 content 交给 gate reader，单次路径最多各调用一次；两者接受后只再复核 metadata/gate 的 committed time，成功以一次 `memmove` 发布，失败延迟清零非空输出，完整 payload 内部绑定由 seqlock reader 负责。该组合不直接重复 content/gate validator；既有 reader 负责各自完整有效性。它不属于产品 Public ABI，不接产品入口、普通测量或 CubeMX；snapshot 直接复用 seqlock 已保护的完整 336 字节 payload，旧 metadata-only writer-side content 值级缺口只在 host-only 纯值模型内关闭，snapshot 仍只是读侧组合器。该变化保持 gate-neutral，不证明产品 atomic/acquire-release、CAS/临界区、ISR/DMA 归属、真实唯一 writer、gate/完整 payload 共同提交、authority、receipt 或 provenance，seqlock/snapshot 单模块本身不建立发布事务；下游两阶段 ResultPort 与唯一发布协调器已关闭 host-only 值链，但产品 `ResultPort -> stable witness -> gate open -> snapshot` 原子链、A0 和 `production_admitted = 0` 仍关闭。

运行核仍使用 `position_01mm`，复合输入、raw 余量、结果内容、稳定结果选择和结果可见性候选使用或绑定 `position_raw_count`。新位置坐标候选只证明固定 source、禁用 auto-switch 和调用方给定整数有理数合同的值级实现；生产接线前仍必须冻结产品 `position_count_mode`、真实 source authority/receipt、每轮计数/单位/范围和允许的电机参数、raw baseline receipt 来源、带符号原点/极性/比例值、边界判定顺序/保护距离/UP-DOWN 物理映射、bottom correction/rebase 是否重置 gate/result/stability，以及 `coordinate_contract_id`/generation 的唯一构造和单调性。未关闭这些字段前，host-only 候选不得被解释为 Input -> Runtime -> Result 已连接，坐标值或双边 `remaining > protection` 也不得被解释为物理方向运动许可。上述产品候选入口仍无产品调用链，复合输入尚未包装为唯一真实 S1 端口或授权 receipt，真实 DM4 registry 准入仍为 0。尚未出现的目录和文件仍是目标设计，不得因候选子集存在而写成已完成。

另建 `LTD_MAIN_CPU2/Services/RuntimeDomainTransition/safety_transition_coordinator.c/.h`，分类为 S2。它只驱动 ordinary owner 的非阻塞 stop/restore 适配器并调用 `Safety/Public/**`；UART6 barrier/in-flight、恢复日志双副本/CRC/phase、BOOT_RECOVERY、类型化 restore authority、resource receipt、finalize permit 和心跳均由 S1 拥有，协调器不得包含 Safety private 或 SensorSafe internal 头文件。`Safety/Arbiter/**` 是 S1 私有实现，目录分类优先于普通 `Services/` 前缀。

动态保护距离 API 另锁定输入/输出存储独立性：任何字节重叠都必须在首次内容访问前以 `INVALID_ARGUMENT` 拒绝并保持共享对象，不得通过清零输出破坏重叠输入；只有对象独立后的空输入或算术失败才清零非空输出。主机用例覆盖精确重叠，以及输出起点落入输入和输入起点落入输出的双向部分重叠。该防御只收紧产品入口不可达的候选纯函数合同，不接入现有普通测量或产品运行入口。

Init 向量还独立覆盖 config/context/owner 空输入时清零非空输出，以及空 `out_state` 时保持三个输入。共享候选 helper 已直接接收字符类型指针，原候选核心 Rule 11.5 风险已消除；host 测试中为故意重叠布局保留的 Rule 11.3 直接不兼容对象指针转换和 `union` 分别由 `CPU2-DEV-2026-002` 与 `CPU2-DEV-2026-001` 登记为待批准，正式合规声明前须完成验证软件范围确认、工具复核和偏离审批；该补充不改变 `9+3+6`；result-binding 31 项、ResultPort 19 项、ResultPublish 8 项、ResultUpdatePublish 10 项、ResultInvalidate 13 项、fault-handoff 10 项与 fault-result-close 18 项属于 155 个窄口径清单的一部分，前五组均覆盖 native 与 CRLF 文本形态。该 155 仅指 21 个指定 manifest 的逻辑 ID，不是 checker 全量总数；20 个 stable-result unique-owner（含 source input CRC 绑定省略）、closed-epoch、result-snapshot 的 336/648 字节布局、唯一 `Read` API、观测顺序、两个既有 reader 各一次复用、跨模型绑定、失败清零和成员别名精确合同、Step/canonical source-shape，以及共享 evaluator 第三个直接调用、函数指针间接调用和两级 token-paste 及 conditional-token-paste 生成第三调用、split-token target macro（host 不生成而本轮 current ARM 身份生成第三调用），且拆分式 `-D/-U` 必须 fail closed 等拓扑套件不计入；raw 与 host compiler `-E -P` 及本轮当前工作树 4 个 CMake 身份各自 capture report 的 observed compile argv 原样保留 `-D/-U`（含函数式宏）并结合 include paths/target options 驱动的 `arm-none-eabi-gcc -E -P` 后的 evaluator 1+2 复核，也不改变该窄口径；这些预处理结论仍为 gate-neutral，产品门禁状态不变。

`SafetyCandidateValidation/candidate/safety_runtime_owner_candidate.c/.h` 增加 host-only 运行核所有者候选。`Init()` 仍只允许以固定 generation 1 建立新状态；`Tick()` 在对象别名预检、局部复制及 boot/session/time/config/generation/CRC 校验后，且仅随后调用一次 `SafetyRuntime_TickObserved()`。新增 `SafetyRuntimeTickObservation` 与下一状态、动作和同轮票据共同进入一个 `Advance` 聚合值；只有唯一 Step 在该 Tick 内实际执行并提交时 `transition_valid=1`，无 Step、重复样本、故障和其它失败路径保持全零观测。既有四参数 `SafetyRuntime_Tick()` 只是同一内核的无观测包装，ABI、状态和动作语义保持不变，owner 不执行第二次 Step。

Binding 的 `SRO1`、逻辑运行态 `SRI1`、schema 2 动作票据 `SRA2`、completion fact 和既有验票/重放规则保持当前合同；票据与 completion fact 均绑定本次 `retry_generation`，通用 `BuildActionCompletedEvent()` 仍固定拒绝 `RESULT_PUBLISH`。含 raw `SafetyRuntime` 的 State/Advance 仍只能在同一构建内作为 RAM 值对象使用。observation 只关闭同一调用栈 transition 交接缺口，不构成认证、authority 或 receipt；正式 owner 仍须证明一次性 Init、不可共同回退锚、配置同源、真实端口 completion 来源和 Cortex-M4 串行或临界区。

该候选只把“完整合法旧快照”相对调用方给出的期望 generation 变成可拒绝条件，不产生不可回滚 authority；若状态、context 和外部期望 generation 一起回滚，仍无法检测。票据的 generation 表示签发代际而非必须等于当前代际：等待端口期间只允许同一个串行 owner 以 `NONE` 事件继续监督，完整 context 与 pending action id/type 必须保持一致；动作完成提交后 pending 改变，同一票据即被拒绝重放。TRIP 重发固定复用同一动作编号并表示同一幂等安全关闭义务，所以较早签发的有效 TRIP 票据可在重发期间完成；若未来真实端口合同要求区分每次物理尝试，必须在产品接入前增加 retry generation，不能把当前票据解释为逐尝试 receipt。64 位 generation 的 `UINT64_MAX-2` 仍只是防御终点，不是 owner 自行收口机制。产品提升前必须证明该终点不可达，并把 `GENERATION_EXHAUSTED` 及全部非提交结果映射到独立顶层硬故障交接。正式 owner 还须保证每个 authority 只 Init 一次、配置快照与 context CRC 同源、completion fact 来自真实端口且不能伪造，以及 Cortex-M4 上的单执行上下文或临界区。stable-result 已改为纯消费，不再推进方式 5；当前 owner 候选仍不接产品调度、真实端口、普通测量、CubeMX 或结果门，主机直接构造 transition 的测试路径也不能作为正式产品来源证明。

当前 candidate 源码仍对 `SafetyFixedFrequency_Step()` 零直接调用；产品入口不可达的 `safety_runtime.c` 是唯一产品源码直接 Step 调用者。host-only runtime-owner 经唯一一次 `SafetyRuntime_TickObserved()` 间接复用该调用点，既有 `SafetyRuntime_Tick()` 则继续作为无观测兼容入口。stable-result 只消费 owner/ingress 同调用链交接的已观测 transition；正式产品唯一入口、来源 authority 和发布事务仍须在产品接入时闭环。

`SafetyCandidateValidation/candidate/safety_runtime_ingress_candidate.c/.h` 在运行态投影与 owner 之间提供 host-only 规范入口。`AdvanceStart()` 继续组合会话配置投影、配置 generation/CRC 同源复核、规范 `START_ACCEPTED` 和恰好一次 owner Tick。`AdvanceSample()` 现返回单一 `SafetyRuntimeIngressCandidateSampleAdvance`，同时包含 owner advance 和 stable observed transition；它先完成复合输入/位置投影、完整上下文复核和规范 `SAMPLE_READY`，再恰好调用一次 owner Tick。owner observation 有效时，ingress 在同一调用链按值复制真实 transition，并绑定当前完整 `SafetyInputSnapshot.content_crc32c` 与反码；同轮若为 `RESULT_PUBLISH`，仍额外把 source CRC、position-value CRC 和精确 `consume_deadline_ms` 写入动作票据并重新封签。调用方仍显式提供 `expected_runtime_generation`，所有既有对象重叠预检、失败域映射和失败清零规则保持不变。该入口现已接 host-only stable consumer，但不保存状态、不签 authority/receipt/permit，也不接 result gate、payload seqlock、snapshot、hard-fault、真实端口、产品调度或生产准入。

`SafetyCandidateValidation/candidate/safety_runtime_result_binding_candidate.c/.h` 增加 host-only 结果绑定准备。`Prepare()` 对 owner state、动作票据、source input、输入上下文、位置合同、位置值和输出七个对象先做 21 个无序对的完整别名预检；对象独立后经 `ValidatePendingActionTicket()` 只读验票，要求 `RESULT_PUBLISH` 未使用动作字段保持规范零值，且票据的 `source_input_crc32c`、`position_value_crc32c`、`retry_generation`、`input_consume_deadline_ms` 与本次 source、位置值、当前尝试和完整输入上下文精确相等。运行核 result-valid、固定频率状态与运行态的样本计数都必须等于票据样本号，输入运动事实必须为 STOPPED/0。随后只以 owner 当前 `last_now_ms` 调用 `BuildSampleForContext()`，把同一 boot/session/time/config、frequency/sample/position、位置合同/单位及值重新投影并与票据逐项比较，再以同一 source input 和调用方给定的普通非零 `closed_gate_epoch` 构造结果内容；`closed_gate_epoch` 仍只是调用方纯值，不是可信 gate receipt。520 字节 schema 2 对象按值保存 owner 状态 CRC 摘要、112 字节 schema 2 完整动作票据、264 字节结果内容、80 字节位置值和 40 字节完整输入上下文，content/position/context 偏移固定为 136/400/480；`SRB1` 外层 CRC 以 80 字节规范序列覆盖固定外层字段、三个嵌套 CRC 对和完整上下文逻辑字段。`AdvanceRetryGeneration()` 只允许同一逻辑绑定严格推进到相邻重试代次，终点失败关闭；`IsValidForOwner()` 对 state/context/contract/binding 四对象的 6 个无序对先行拒绝，并要求调用方上下文与内嵌上下文逐逻辑字段相等后重复只读关系校验。来源、位置、重试代次、deadline 延长或缩短、任一上下文字段及载荷错配都必须拒绝。模块不再导出专用 completion builder；准备、推进重试代次和复核都不调用 `Step/Tick`、不修改 owner 或结果门。成功 `PREPARED_OK` 只表示绑定值已经准备，不是 published、committed、receipt 或 permit。CRC 只检测随机损坏，不提供来源认证。

`SafetyCandidateValidation/candidate/safety_runtime_result_port_candidate.c/.h` 增加 host-only fake result-port 私有单槽。`Init()` 只接受非零 port incarnation；`IssueCapability()` 在完整 binding 仍属于当前 owner、完整输入上下文和位置合同时签发固定 32 字节一次性 capability，并把完整 binding 按值保存到本翻译单元 `static` canonical record，不保存调用方指针。新增 `PreparePublish()` 只读重验发布输入并形成可重复的 88 字节 schema 2 准备值，不调用 Tick、不写私槽且不消费能力；capability、binding 和准备值共同绑定本次 `retry_generation`。`CommitPreparedPublish()` 再完整重验准备值和当前输入，以唯一一次 owner Tick 作为最终提交，只有 `OK` 或 `COMMITTED_FAULT_LOCKED` 才退休能力。旧 `PublishConsumeAndAdvanceOwner()` 保留为同一 host 调用内依次准备和提交的兼容入口。完成时刻仍必须满足 `owner.last_now_ms <= completed_at_ms < input_consume_deadline_ms`；重放、陈旧/损坏 capability、跨 context、跨 binding、错代次、时刻回退、deadline 等号和计数进入保留终点均失败关闭且不消费当前合法槽。32 字节能力标签 CRC32C 不是 MAC、密码学 authority、产品 receipt 或对同址任意写的防护；单槽也不证明 Cortex-M4 临界区/CAS、内存序或多 writer 线性化。

`SafetyCandidateValidation/candidate/safety_result_publish_candidate.c/.h` 增加 host-only 唯一两阶段发布协调器。`Prepare()` 在任何提交前完整校验 current owner/input/position/config/stable/binding/capability/gate/payload slot，要求 stable owner 对应当前 SFSO owner、stable content 与 binding content 相等、deadline 链与 gate epoch 一致、gate last sequence 与 slot sequence 一致；随后依次纯准备 ResultPort、seqlock Begin/Write/Commit 得到实际偶序列、OPEN gate 和预计算的 fault close，不修改 current canonical 值，并形成固定 744 字节 schema 2 prepared 对象。`Commit()` 先重建并逐值比较完整 prepared/current inputs，最后一个可失败步骤才调用 ResultPort `CommitPreparedPublish()`，此后只做不会失败的值复制。`OK` 成组返回推进后的 owner/capability、OPEN gate 和新 committed slot；`COMMITTED_FAULT_LOCKED` 成组返回故障推进后的 owner/capability、TRIP/TERMINAL gate 和原 slot；其它失败清零输出并保持当前 owner/capability/gate/slot。独立主机测试覆盖纯重复 Prepare、输入/相位/owner/gate/slot 漂移、prepared 损坏及重封后语义错配、重放、故障提交、NULL、重叠/相邻，并通过 `SafetyResultSnapshotCandidate_Read()` 回读成功值；独立程序和 pipeline 均已通过严格 C11、全警告、`-fanalyzer` 编译及运行。它仍只是单线程 host-only 值级事务，不证明产品原子性、authority、并发、ISR/DMA 归属、真实端口或产品入口。

`SafetyCandidateValidation/candidate/safety_result_update_publish_candidate.c/.h` 增加 host-only TRACK N+1 更新发布协调器，固定 872 字节 schema 2 prepared，只导出 `SafetyResultUpdatePublishCandidate_Prepare()` 和 `SafetyResultUpdatePublishCandidate_Commit()`。调用方先公开提交 `INPUT_PENDING`；协调器不调用 `SafetyResultGateCandidate_AnnounceInputPending()`。Prepare 对十一对象预检并依次形成 ResultPort Prepare、`BeginPendingPayloadUpdate()`、seqlock Begin/Write/Commit、OPEN gate 和 fault close 的纯值；Commit 对十二对象预检，重建并 `memcmp` 后调用 ResultPort Commit。成功路径保持 pending，N+1 sequence 由 2 推进到 4，先采用 committed slot，最后采用 OPEN gate；故障路径精确关闭 gate 并保留旧 slot；能力重放由 Commit 精确返回 `CAPABILITY_REPLAYED`，调用方把这次实际返回值直接交给 ResultUpdatePublish fault route 分类。独立更新测试、pipeline targeted 与完整 candidate gate 均已通过；完整门禁包含 ARM 候选编译/清单和产品 ELF/MAP 排除检查，但不构成产品准入。该 host-only 模型仍不解决 ResultPort 能力消费与 owner/gate/payload 在产品上的原子、掉电恢复或并发事务；这是后续产品门禁，A0、Decision 20 和 `production_admitted=0` 不变。

`SafetyCandidateValidation/candidate/safety_result_invalidate_candidate.c/.h` 增加 host-only `RESULT_INVALIDATE` 纯值协调边界。调用方先构造离带 TRACK 帧的完整输入身份，并在把该帧交给 runtime 前调用 `SafetyResultGateCandidate_AnnounceInputPending()`；真实 Step 随后签发规范零载荷失效票据。协调器不访问 ResultPort 或 payload seqlock，只复用通用 completion builder 和唯一 owner `Tick()`，并把 owner Advance 与 gate 后继值成组返回。普通完成把同上下文 OPEN、INPUT_PENDING 或 UPDATING gate 关闭为 `CONTEXT_CLOSED`，payload 的全部字节和偶 sequence 保持不变；调用方必须先采纳 gate、再采纳 owner。若崩溃边界只采纳了 gate，同一旧 owner、票据和完成事实对已关闭 gate 重试会得到相同 Advance，gate epoch 不再增加；owner 已采纳后的旧票据重放则失败并进入 result-invalidate fault domain。旧 reader 因 gate 已关闭或 epoch 已改变而拒绝旧 payload。后继为 SEARCHING 时，调用方在完成新的 move/stop 和新 post-stop barrier 后按新 gate epoch 重建 stable，再复用既有 `SafetyResultPublishCandidate` 重新发布；后继为 EXITING 时只丢弃 stable，不重建也不发布。该分支规则当前只在 host-only 候选/流水线中形成值级证据，不表示产品结果已经失效。

host-only 流水线另从同一离带失效点复制取消交叠分支：`RESULT_INVALIDATE` 待决期间提交 `CANCEL`，owner 保持待决票据并进入 `EXITING`；失效完成后先采纳 `CONTEXT_CLOSED` gate，再采纳 owner，随后只允许下发 `SENSOR_STOP`。该分支逐字节确认旧 payload 不变、旧 snapshot reader 被拒绝，且旧 stable 的 `closed_gate_epoch` 已落后于新 gate epoch；退出路径不调用 stable 初始化或结果发布。

`SafetyResultInvalidateCandidateAdvance` 将 `next_gate` 放在 `owner_advance` 之前，公开合同也固定“先 gate、后 owner”，但纯值返回本身不能强制两个调用方存储原子提交。本协调仍未解决失效票据不绑定 gate epoch、payload sequence 或 content identity，完成时刻也没有产品权威来源；产品接入前必须由单一 authority 实现不可绕过的采用顺序和中断/掉电恢复，并关闭唯一写者、CPU3 cache、reader 并发和 FTTI 缺口。产品入口、A0、Decision 20、普通测量、CubeMX 与 `production_admitted=0` 全部保持不变。

上述 host-only 拓扑只能冻结“候选正向路径不使用通用 `RESULT_PUBLISH` 完成入口，并经两阶段 fake port 与唯一纯值协调器一次性提交”。持有公开 `SafetyRuntimeEvent`、raw `SafetyRuntimeOwnerCandidate_Tick()` 或同址静态内存写权限的代码仍可伪造状态，因此 A0 并未形成不可伪造权限边界。正式产品准入必须由获批的可信结果端口、私有 canonical 表和唯一 issuer 落实同类一次性提交，并提供 Cortex-M4 临界区/CAS 与内存序、真实端口事实来源、正确产品 gate/closed receipt、并发与 ISR/DMA 所有权，以及源码与所选构建身份 ELF 的可达性证明，证实产品路径无法调用 raw Tick 或伪造事件；在此之前 `production_admitted=0`。

`SafetyCandidateValidation/candidate/safety_runtime_fault_handoff_candidate.c/.h` 增加 host-only 无状态纯值分类边界。七个 API 都只接收一个 `uint32_t raw_result` 并按值返回 20 字节 Decision；Decision 固定为 route、domain、raw result、failure class 和 required obligations 五个 `uint32_t` 字段，不接运行状态、上下文、`Advance`、结果门或端口对象。ingress、owner、completion、result-binding、result-port、result-update-publish、result-invalidate 分别完整分类 18、9、6、10、23、24、20 个当前定义值，超出当前枚举域的值仍以 UNKNOWN 保留原始值并失败关闭；`HANDOFF_REQUIRED` 是 route 零值。TRACK 更新重放把实际 Commit 返回值直连第六域；失效域把 `OK` 映射为 `CONTINUE_NORMAL`、`COMMITTED_FAULT_LOCKED` 映射为同名已提交故障继续，其余定义非提交值映射为失败关闭交接，未知值映射为 UNKNOWN 交接。定义非提交和未知结果携带 runtime trip、结果可见性关闭、运动 hard-inhibit、停止喂狗四项固定 obligation 标签；12 个 `CONTINUE_NORMAL` 或 `CONTINUE_COMMITTED_FAULT_LOCKED` 来源不携义务且不进入 fake sink，后者必须继续消费已经提交的合法 Advance/TRIP，禁止重复交接。主机流水线累计观察 112 次非提交/未知的恰好一次 fake sink 交接。分类器不执行外部调用；这只能证明值级分类和 host 流水线没有丢弃对应结果，不能证明真实 gate 关闭、电机禁止或停稳、SensorSafe 停流、watchdog 停喂、FTTI、产品入口可达或正式 MISRA 符合，也不形成产品独立顶层故障交接或生产准入。

`SafetyCandidateValidation/candidate/safety_runtime_fault_result_close_candidate.c/.h` 在上述 Decision 与 host-only `SafetyResultGateCandidateState` 之间增加两阶段关闭组合。`SafetyRuntimeFaultResultCloseCandidate_Apply()` 以固定 296 字节 `Advance` 聚合返回 `next_gate`、原始 source Decision、Decision 校验状态、gate 关闭结果、已准备/待执行义务、零保留字段和完整 `source_gate`。112 个规范 HANDOFF Decision 必须按其 ingress/owner/completion/result-binding/result-port/result-update-publish/result-invalidate domain 重新调用对应七路 Route API，并在 route、domain、raw result、failure class 和 required obligations 五字段全部一致后才标记 `CANONICAL_HANDOFF`，随后恰好一次调用 `SafetyResultGateCandidate_CloseFromTrip()`。12 个来源 committed/prepared 结果归一为 `CONTINUE_NORMAL` 或 `CONTINUE_COMMITTED_FAULT_LOCKED` 两种唯一规范 Decision 并保持 no-op；16 个 forged/invalid Decision 标记 `INVALID_FAIL_CLOSED`，保留原始 source 并进入相同单次关闭准备路径。`SafetyRuntimeFaultResultCloseCandidate_Commit()` 要求 current gate 与 Advance 封存的 `source_gate` 逐字节相同，再重新执行 Apply 并逐字节比较完整 Advance；错误 gate、采用后的 next gate 重放和任一准备值篡改都返回 `PREPARED_MISMATCH` 并清零独立输出。固定 160 字节 Commit 只返回独立 `next_gate`、`source_decision` 和义务掩码，不修改输入；调用方必须显式采用 next gate。Apply 保持 `modeled_prepared_obligations=0x02`、`pending_obligations=0x0F`，Commit 只结清结果可见性义务 `0x02` 并把待执行义务收窄为 `0x0D`。主机覆盖 Apply/Commit 的 NULL、别名、相邻、wrong-gate、重放与篡改；18 个 native/CRLF 静态变体锁定结构、API、重建和义务掩码。runtime trip、运动 hard-inhibit、停止喂狗和 SensorSafe 收容仍未执行；产品 authority、CAS/临界区、ISR、reader、seqlock、入口和正式 gate 发布均未证明，`production_admitted=0` 不变。

### 4.1.1 当前安全核标准化加固

当前产品入口仍关闭，普通测量入口和 CubeMX 生成面保持不变。运行配置合法性由 `safety_runtime_internal.h` 中唯一的 `static inline SafetyRuntime_IsConfigValid()` 提供，产品运行核与 host-only 运行态投影共同复用，不再各自维护同义判断。checker 固定该函数完整定义、runtime 2 次与 projection 1 次直接调用，并锁定活动态 CRC 复核、START 非法配置和投影失败关闭片段。checker 从 `SafetyRuntimeEventType` 动态取得事件集合，要求 canonicalizer 与 `SafetyRuntime_Tick()` 各自唯一的 `switch(event->type)` 具有完全一致且无重复的顶层 `case`、唯一位于首或末的 `default`，并禁止函数内条件编译。可信运行态、规范事件和单调时基校验通过后，外部故障只用一个集中保护块跳过冻结配置、待决动作期限、故障锁定普通处理以及样本/结果期限等全部会话内预检查，再由事件 switch 统一收容；checker 要求从可信时基提交到 switch 之间只有该保护块，块内固定 5 个失败关闭出口，并以 1 个 checker-local 无保护 pre-dispatch 返回变体证明块外新增早退会被拒绝。主机覆盖待决动作期限、样本期限、结果期限和冻结配置损坏四类同 Tick 冲突并要求 `EXTERNAL + TRIP`；该静态变体不计入窄口径 155。

动态运动保护的别名合同统一为“首次内容访问前拒绝并保持共享对象”。输入与输出精确或部分重叠时只返回 `INVALID_ARGUMENT`，不得通过清零输出破坏输入；只有确认对象独立后，空输入、算术溢出等失败才清零非空输出。该调整只收紧失败副作用，不改变算法数值、ABI、普通测量或产品准入状态。

### 4.2 依赖方向

```text
普通 / 开发模块
          |
          | 请求、只读配置身份、只读状态/结果
          v
      Safety API
          |
          v
Safety Core -> Safety Input / Measure / Config / Diagnostics
          |
          v
    Safety Ports
          |
          v
   受控 BSP / HAL 接口
```

安全代码不得包含现有普通测量、普通 `SensorService`、CPU2 普通 Modbus/`CPU2::Services/Modbus/hostcommu.c::HostCommuProcess`、HART、显示、日志格式化或 `service_debug` 头文件。普通代码可以通过公开的 Safety API 请求操作或读取发布快照，但不能直接写安全内部状态。反向门禁同样强制：S2/S3 只允许包含 `Safety/Public/**`，不得调用 SensorSafe internal 或 `Safety/{Internal,Core,Arbiter,Measure,Input,Config,Port,Diagnostics}` 私有符号。CPU3 在门禁域的安全控制使用 S1 固定容量的最小 Modbus ADU 子集；CPU3 固件中的同名响应解析器按独立 CPU3 合同验证，不构成 CPU2 门禁调用图的例外。

### 4.3 数据所有权

| 数据 | 唯一写入者 | 其他模块权限 |
| --- | --- | --- |
| `SafetyInterfaceConfig`（首轮） | `Safety/Config` | 从现有参数仓最近一次双槽验证成功、且源封印复核通过的提交镜像按值构造，会话内只读冻结；普通写流程不能直接改写当前会话快照 |
| `SafetyInputSnapshot` | `Safety/Input` | 只读一次性快照 |
| `SafetyState` | `Safety/Core` | 只读发布状态 |
| 安全故障锁存 | `Safety/Core` | 只允许报告故障，不允许直接清除 |
| `SafetyResourceLedger`/resource phase/cleanup obligation | `Safety/Arbiter/safety_resource_ledger.c` | S0、S2 和 Port 只提交带证据事实；S1 唯一 writer 校验 generation/authority 后签 receipt，目录外不得直写 |
| `result_valid_gate/result_gate_epoch` | `Safety/Arbiter/safety_runtime_gate.c` | S0 唯一写 payload/seqlock；只有 S1 gate writer 可开闭有效性，trip-close 优先于并发 open |
| `boot_incarnation_id` 和持久双副本计数 | `Safety/Arbiter/safety_boot_incarnation.c` | 每次 CPU2 复位经 FRAM typed transaction 单调取得；普通代码只读当前 receipt，不得清零、回退或绕过 CPU3 握手 |
| FRAM 分区、事务 capability 和 ordinary-write inhibit | `Safety/Arbiter/safety_fram_arbiter.c` | 全部生产 FRAM 调用迁入 typed transaction/兼容 facade；仅 arbiter 和批准的 BSP raw driver 可直连底层 |
| UART6 barrier/in-flight、restore journal、R65 write budget | `Safety/Port` + S1 Arbiter | S2 只提交 owner/mode/ACK/readback 事实和请求；S1 校验、持久化并签发 receipt/permit |
| 普通完整解析、parsed mailbox、pending/active/current 及 ordinary deferred parameter/report/log | 既有 ordinary 命令模块 | 生命周期、存储和收尾顺序保持现状；ordinary 已持有时仍保留 last-write-wins/切换/取消语义。所有 producer 写既有 pending 前经 S1 facade 取得一次性 permit并在写后 commit；确定未写才可 abort，结果不确定保持 ordinary-owned |
| raw framing/mailbox、ordinary admission、consumer selector、safety-start identity、门禁控制事件和启动 raw spool | `Safety/Port/safety_command_port.c` | S1 是 raw ingress、admission word、ordinary owner/write sequence及 `ordinary_idle_generation` 的唯一 writer；只做定长组帧/最小分类，不做完整 ordinary 解析。`PublishIdle` 只消费匹配 owner/generation/last-finalized-sequence 的 tagged `ACTIVE_COMPLETED/NO_SIDE_EFFECT_ABORT` terminal receipt 和 resource fact，abort 不直接开门；安全 Begin 的 CAS是 reservation，durable intent + ENTRY RAM publish才正式接受；门禁态不缓存开始命令 |
| 安全位置累计值和双缓冲快照 | `Safety/Input`/`Safety/Port` | AS5145 ISR 只投递 raw event；安全域不读写 `g_encoder_count/g_measurement/g_deviceParams` |
| 安全运动 command receipt 和反馈事实 | `Safety/Port/safety_motion_port.c` | 所有安全运动只能经 prepare/apply/submit；可逆副作只有一个 capability-aware 正常 raw writer。另有且仅有一个 ISR-safe 单调 hard-inhibit primitive 白名单例外，只能断使能/STOP且不能反向使能 |
| AO 命令与反馈 | 安全域目标 writer 为 `Safety/Output`；普通域保留兼容 writer | 安全会话冻结现有量程；只有同身份、新鲜、有效且稳定的结果可生成过程值，SIL 未就绪和故障均固定命令 22.0 mA，未就绪本身不锁存故障。域交接必须禁止普通/安全双 writer，普通故障模式、保持、仿真和修正不得覆盖；真实反馈未验证时安全入口关闭 |
| 继电器命令与反馈 | 安全域 DO1～DO4 目标 writer 为 `Safety/Output`；普通域保留兼容 writer | 正常报警阈值/回差复用原参数，安全态正常无报警常闭、故障常开；普通触点类型/维护屏蔽不得覆盖。物理 RELAY 映射及触点反馈由 HSI 冻结，DO1～DO4 均为目标安全输出，但四路各自的接线、反馈和诊断仍须取证，不能因共用算法认定已经通过 |
| 看门狗投票 | `Safety/Diagnostics` | 各受监控模块只上报健康标志 |
| `FieldStatus` | 安全核心发布，现场层汇总 | Modbus、CPU3、日志只读 |

### 4.4 地址空间与自由免干扰边界

第一版选择“单地址空间、整机干扰纳入证明”，不宣称目录、`static`、C linkage、linker section 或 receipt 提供硬件级内存隔离，也不在本专项中直接引入 MPU。所有已链接 S2/S3、ISR、DMA、栈和函数指针入口都视为潜在干扰源：

- 沿用现有 `-ffunction-sections/-fdata-sections`，按 object/symbol 的输入 section 在 map/ELF 中分类 S0/S1 code、const、mutable state 和 event buffer，并检查尺寸、落点与交叉引用；本专项不修改 CubeMX 生成 linker script，也不把输入 section 误称为专用输出区或硬隔离。
- MSP、PSP 和异常栈按整机共享资源处理：枚举全部 S0/S1 进入路径，证明最坏深度、水位/canary、异常重入和越界故障收容；未引入获批栈切换前不得声称独立 safety stack。
- 全部 DMA stream 的源/目标范围、owner、domain 和边沿清理进入机器清单；任何非批准 DMA 都不得写 Safety mutable state。
- Public API 只复制固定长度值对象，校验地址和长度，不跨 tick 保存 S2 指针。receipt 使用无指针 POD handle，authority 只在 S1 私有 canonical table 中，消费点逐字段重校。
- release 中 S3 必须从入口、命令表、callback 和函数指针图证明不可达；不能只写“调试入口关闭”。栈上界、水位/canary、HardFault/BusFault/UsageFault 路径和越界/故障注入形成发布证据。

上述措施只能证明本项目定义下的逻辑自由免干扰。若独立安全评审要求抵抗任意 S2 特权写坏内存，则必须另立 MPU + ordinary 非特权 Thread mode/SVC gateway，或批准生产链接排除设计；仅配置 section 或 MPU 而仍让 S2 特权运行不构成硬隔离。

## 5. 单固件隔离方案

### 5.1 运行域

本专项不新增 SAFETY/FIELD/DEV 产品构建。现有各获批构建身份继续生成同时包含普通功能和安全功能的同一固件；构建身份只决定可追踪的编译输入，不决定运行域，实际由命令分流和安全监督器在运行中选择：

| 运行域 | 允许内容 | 禁止内容 |
| --- | --- | --- |
| 普通运行域 | 全部现有普通测量、现场通信和受控维护 | 直接写安全状态、故障锁存或安全结果 |
| 安全运行域 | 界位安全测量、SensorSafe、批准的 S0/S1 端口和底层依赖 | 普通测量、普通 SensorService、V4/V3/DSM 回退、日志和调试调用 |
| 开发调试域 | 现有开发诊断能力 | 在安全运行态取得资源或改变安全结果 |

安全界位测量是单一入口并固定采用方式 5。全部既有测量继续属于普通运行域。

受控目标板集成使用的候选验证 image 只是证据采集产物，不是新的产品构建变体，也不改变单一生产固件的运行时切换结论。它的专用入口和链接差异必须有固定 manifest；release 产物以符号/调用图检查证明这些内容不存在。

### 5.2 构建和 CubeMX 原则

CubeIDE 观测边界：schema 4 报告面向可信本机采集，不提供恶意重封防护。精确 configuration ID 不由 recipe 唯一性单独推断，而由“单配置 `.cproject`、完整 headless import/cleanBuild 命令、workspace language-settings/prefs 双见证、stdout 实际链接命令、重新生成规则及新鲜产物”组合见证。采集器要求唯一活动 `-include objects.mk`，并对 raw link recipe 执行失败关闭的输入白名单：只允许一个 `@"objects.list"`、按序出现的 `$(USER_OBJS)`/`$(LIBS)`、一个 ELF 输出、一个链接脚本、批准的 specs 和固定标准库组；直接写入对象或外部库、额外 response file/链接脚本、`-L`、未批准 specs、链接器不一致或链接器逃逸选项均被拒绝。`compiled_object_manifest` 必须与 `objects.list` 精确对应，MAP 项目对象 Counter 必须与编译清单相等，CRT、批准标准库和 linker stubs 单独分类。报告保存命令记录、stdout/stderr 日志、退出码和 workspace 元数据原始文件的 hash；隔离 `.cproject` 以所选 `<cconfiguration>` 的规范化指纹绑定；原始命令、stdout/stderr、退出码、隔离 `.cproject` 及 workspace 元数据快照保存在不纳入 Git 的本机证据目录。该组合见证仍不是获批 authority 或正式 `BUILD_ARTIFACT_RECEIPT`，也不关闭全部计划身份、目标板和认证证据。

1. 新代码放入 `LTD_MAIN_CPU2/Services/Safety/`；现有 CMake 递归纳入 Services，CubeIDE 也已有 Services source path。
2. 不修改 `.ioc`、CubeMX USER CODE 区外、Drivers、CMake 源码规则和 `.cproject` 源码路径。首轮关闭功能骨架不改 `Core/`；受控目标板集成及产品开放仅允许按机器 manifest 逐项批准且定位到具体 source/function/USER CODE marker 的启动许可、TIM4 整段 dispatcher、SysTick/PendSV/USART/ADC dispatcher 和经证明可用的 fatal-exception trip facade。实际源码没有合适 USER CODE 边界时不得手改生成区，必须另行批准生成/启动方案或保持功能关闭。
3. 保留现有 Debug/Release 构建入口，不以多产品构建代替运行时隔离。
4. 先冻结 `BUILD_IDENTITY_RECEIPT`：`{build_system, build_configuration, build_configuration_id, cpu2_build_variant, cmake_build_type, resolved_defines, init2_branch, toolchain_id, source_hash, canonical_build_recipe_hash}` 并计算不可变 `build_identity_receipt_hash`，不适用轴显式写 `N/A`。`build_system` 只允许 `CMake-Ninja` 或 `STM32CubeIDE`。规范化固定为 RFC 8785 JCS、UTF-8、SHA-256且 hash 输入不含 hash 自身；对象键限 ASCII，值限 UTF-8 字符串、数组、对象和绝对值不大于 `2^53-1` 的整数，禁止 bool/null/浮点，完整 uint64 时间另用无前导零的规范十进制字符串。`toolchain_id` 含供应商/名称/版本/可执行文件 SHA-256，`source_hash` 覆盖按仓库相对路径排序的全部编译/链接输入，recipe hash覆盖规范化工作目录、argv、环境 allowlist、include/define 顺序、链接脚本、库及版本和 CMake cache/CubeIDE configuration ID。CubeIDE 同名 Debug/Release 必须按真实 configuration ID 区分；CMake 的 `CPU2_BUILD_VARIANT` 与 `CMAKE_BUILD_TYPE` 是两个独立轴。`build_configuration` 显示名进入回执和 hash，但不参与规范唯一键；CMake 按 `(build_system, cpu2_build_variant, cmake_build_type)` 唯一，CubeIDE 按 `(build_system, build_configuration_id)` 唯一。所有计划身份 hash 按小写 hex 字典序排列形成 `PLANNED_BUILD_IDENTITY_SET`；`planned_build_identity_set_hash` 计算时排除自身字段。A0 默认保持实际产品基线并逐身份验证，不预设修改 CubeIDE Release 的宏，相同 `evidence_id/test_configuration_path/test_configuration_hash` 的获批测试配置输入可跨身份共享；测试结果、构建产物和其它证据不得跨身份复用。

配置定义层仍只是台账：检查器从 `CMakeLists.txt`、本机构建脚本、CI workflow、`.cproject`、USART1 缺省宏和 USART1 Init2 USER CODE 块重建 2 个实际脚本/CI 选择的 CMake 对角组合及 4 个 CubeIDE configuration ID；六项仍为 `inventory_only_missing_artifact`，`identityInventory.perConfigurationIdArtifactBinding=false` 表示正式产物绑定缺失，不否定独立的门禁中立观测。本轮 4 个 CMake 身份分别建立当前工作树 `observed_current_worktree_unapproved` 的 observed/object/final；两个交叉轴只作当前稳健性观测并按计划范围排除，4 个 CubeIDE ID 已以 `verified_current_worktree` 标识为当前未批准观测。Decision 20 正式绑定仍为 `open_not_approved`；产品目标范围仍是选择两个 CMake 对角身份和 4 个 CubeIDE 身份共 6 项、排除 2 个 CMake 交叉轴，当前机器候选包已形成 6 项纳入、2 项排除，`proposal_hash=cd1aba1173c367ac2665ec929e2b75d1b4cd44aba37b5826370b13d7b91518f4`。该过渡提案不生成 `PLANNED_BUILD_IDENTITY_SET` 或正式 receipt。主机侧回执合同脚本不读取或生成真实回执，不改变 A0 阻断状态。

`Decision20测试配置候选/` 中六份配置及当前 raw SHA-256 已纳入候选包，状态统一为 `unapproved_candidate_open_inputs`，每份仍有待关闭和批准的输入，测试均未执行，候选 hash 不能写入正式 `test_configuration_hash`。通用配置实物 path/hash 合同已由 Decision 20 schema v3、`TEST_EVIDENCE_INDEX` schema v2 和 staging schema v4 实现，适用于全部六类证据；startup UART reference firmware/BIR/capture provenance 机器合同也已闭合并保持 `implemented_fail_closed_not_executed`，但三份 reference 实物、批准配置和目标板 trace 尚未形成。候选配置存在仍不等于配置已经获批或正式证据已经形成。

在该合同之上，`host/capture_cmake_build_identity_receipt.py` 每次对一个明确的 fresh CMake-Ninja 构建目录做只读观测：以 target compdb/query/deps 固定翻译单元和对象闭包，绑定仓库输入、外部工具链输入、工具版本、完整 recipe 和产物观测。坐标换算独立编译单元后，本轮对 4 个 CMake 双轴身份分别完成 schema 3 当前采集以及 observed/object/final 复核，统一绑定 `source_hash=bc5c012e198593f40cfa146395c4dcc567d49695287160bd9853b70ebaf7001d`；两个交叉轴状态为当前稳健性观测并按计划范围排除。全部观测仍为 `gate_effect=none`，不选择计划身份、不生成 `PLANNED_BUILD_IDENTITY_SET` 或正式 `BUILD_ARTIFACT_RECEIPT`，A0 与生产准入保持关闭。

`host/capture_cubeide_build_identity_receipt.py` 已实现 CubeIDE schema 4 输入身份采集合同的 host-only synthetic self-test，并以精确 configuration ID 区分两组同名 Debug/Release。本轮 4 个 ID 均在独立工程和 workspace 中先执行初始化构建，再执行第二次相同 `-cleanBuild` 形成最终证据；最终四次构建均为 0 errors、0 warnings 且退出码为 0。每项有 327 个 source manifest 条目、146 个翻译单元、42 个生成文件、146 个编译对象、146 个 retained MAP 项目对象及 19 个已分类非项目 LOAD，共 9 个产物；同一次最终 build 后的 A/B report 与 receipt 逐字节一致。证据根为 `outputs/safety-runtime-stopping-states-20261012/cubeide-r1/`。首次探索 workspace 曾出现导入后构建系统尚未就绪，原始失败见证已保留，但不进入最终四项记录。

| CubeIDE configuration ID | `build_identity_receipt_hash` | `build_capture_report_hash` | `source_hash` | 产物 |
| --- | --- | --- | --- | --- |
| `com.st.stm32cube.ide.mcu.gnu.managedbuild.config.exe.debug.1464277445` | `8bd790708ada223b5dae4109c7a382e64e07513e2464e52d83040724d3fe861f` | `87c4c8fc31a81de920e8f108bd1805395ce8c7bc4b6bf97b889ed849a8e25897` | `0e2e5035267660aec9062a8057f128c66d189ea987baad7a784cf1a453db1843` | ELF、MAP |
| `com.st.stm32cube.ide.mcu.gnu.managedbuild.config.exe.debug.257296503` | `7c4a5c9fc222464727ebd3c91e85a783efc90e3f1dfdc48f76e9e7f8b125e33a` | `bba1682aac8e9cba458b7dbb1b8efde9492990a55c9ee38508feff05e3ca4fb1` | `d01f023b2a773711c1f91f57152f955d768ac8a8509d02d4f3323a232ab6012a` | ELF、HEX、MAP |
| `com.st.stm32cube.ide.mcu.gnu.managedbuild.config.exe.release.1582222827` | `d9a8c50fd73b7e9fa99516ccadf9c6de9d406602634c50ed10f0946949f1a1e0` | `60f0b40e615f0c55b7e52ec45a9d95e0ccf3f7c4c3e55251b226ae15394497a0` | `c3ba18535f72d1403b2e88b676e940659ef7af00ef85b41e5443014616660eb6` | ELF、MAP |
| `com.st.stm32cube.ide.mcu.gnu.managedbuild.config.exe.release.1690720285` | `76b1c26c7e35ab0f1d6d318f0bc1c47bfa8f770ee9a9529ca6d23cfd0e5c1124` | `a386985ced0d40c51e27b1eb3414eebc431625b7029a2e0671a016d2d1bbf9ce` | `f60b4ee86f57f787087fa990ca3a3691d515b10dd1bdaec2fb81b07d19b41e21` | ELF、MAP |

上述 CubeIDE schema 4 记录均采自当前工作树，现标为 `observed_current_worktree_unapproved`，`currentWorktreeBinding=verified_current_worktree`。四项仍为 `gate_effect=none`，不生成正式 `BUILD_ARTIFACT_RECEIPT`，不单独证明 CMake 专属的头文件、预处理或最终 ELF 结论，也不改变 `identityInventory.perConfigurationIdArtifactBinding=false`、A0 阻断和 `production_admitted=0`。

5. 每路 schema v2 `STARTUP_UART_COMPATIBILITY_RECEIPT` 携带 `reference_build_identity_receipt_hash`、`reference_build_capture_report_hash`、`reference_firmware_artifact_sha256`，并以排除自身 hash 字段的 JCS/SHA-256 生成 `startup_uart_compatibility_receipt_hash`；四路的三项 reference hash 必须完全一致，并按 `UART4/UART5/USART1/USART2` 固定顺序组成重复该组三哈希的同 identity schema v2 `STARTUP_UART_COMPATIBILITY_SET`。测试证据使用 schema v2 `TEST_EVIDENCE_INDEX`：`evidence_id`、仓库相对 POSIX artifact 路径和 requirements 均按 UTF-8 字节序排列，记录 batch/gate/kind/result、路径及 SHA-256、`test_configuration_path` 和 `test_configuration_hash`；配置路径必须在 artifact 集合中恰好出现一次，且该项实际 SHA-256 必须等于 `test_configuration_hash`；`result=passed` 条目还必须至少索引一个非配置、非空结果实物；`test_evidence_index_hash` 排除自身字段，失败/跳过/N/A 不计为通过。构建输出另生成 `BUILD_ARTIFACT_RECEIPT {build_identity_receipt_hash, planned_build_identity_set_hash, build_capture_report_hash, elf_sha256, map_sha256, hex_or_bin_sha256, build_log_sha256, async_manifest_hash, startup_uart_compatibility_set_hash, test_evidence_index_hash, artifact_receipt_hash}`，同样采用 JCS/SHA-256并排除自身 hash；只有未产生 HEX/BIN 时 `hex_or_bin_sha256` 可显式写 `N/A`，其余产物 hash、引用 hash 和自身 hash 均必须为小写 SHA-256。结构校验允许如实保留 `NOT_EQUIVALENT` 和 failed/skipped/N/A，已记录结果状态校验只确认现有四路 UART 全部等价且现有证据全部 passed；后者不证明预期测试覆盖完整，不构成 A0 通过，正式门禁仍须把索引与外部冻结的预期 evidence ID、批次、gate、kind、requirements 和 test configuration 逐项匹配。input identity 不宣称直接包含 map/ELF/测试；每级门禁的输出和证据必须同时引用匹配 identity 与 artifact receipt，禁止只绑定 input identity。
6. 构建日志记录固件版本、完整 build identity、源码清单、Git 提交和安全范围矩阵版本。
7. 在隔离工作树执行 CubeMX 重生成对比，并分别验证 CMake 与 CubeIDE 构建。
8. 在任何 generated `MX_*_Init()` 可能运行前冻结逐调用 `PRE_MARKER_ALLOWLIST`。只有中性、幂等、保持硬件禁止且不启动 ordinary producer/resource 的生成初始化可以出现在 marker 前；为满足普通测量零影响，唯一 producer 例外是四路 UART 在 consumer 状态 `PRE_MARKER_CAPTURE_ONLY` 下执行批准的异步动作 `PRE_EARLY_CAPTURE_ONLY`，只写 raw spool，不能解析、应答或推进 ordinary 状态。前者是 consumer/启动状态，后者是 manifest action，禁止互换命名。pre-IWDG 区间依赖硬件默认安全态，不能宣称受软件 watchdog 监督。
9. 保持 CubeMX 生成的 `MX_*` 调用顺序不动。UART4、UART5、USART2以及完整构建身份解析后启用的 USART1 会在 `App_Init()` 前启动 RX DMA，USART1 未启用分支执行 IDLE/DMA/NVIC 抑制清理。不能把 enabled 分支延迟到 marker 后并用“兼容批准”接受启动静默窗口；四路 USER CODE Init 2 改为静态安全的 capture-only facade，在原时点保持批准的 DMA/IDLE/接收方向动作，只把 raw 字节、序号和错误写入固定 S1 spool。previous journal/`BOOT_ATTEMPT_OPEN` 判定后，clean boot 无空窗、无丢字节、无重复地转交到 UART1/UART5 boot capture 或 UART4/USART2 ordinary parser，BOOT_RECOVERY 丢弃并清理；USART1 未启用分支保持原清理行为。`MX_GPIO_Init()` 初值和 HAL MSP pinmux/DMA handle/NVIC 配置逐项登记 allowlist。容量、转交和四路 golden trace不能证明与同一构建身份基线可观察等价时，产品功能保持关闭。
10. raw spool 只证明收字节连续，不证明现有早期副作用等价。实现前逐端口冻结当前路径：USART1 IDLE IRQ -> `SerialCommand_RxByteFromIsr()`、UART4 IDLE IRQ -> `UART4_UpdateWeightFromFrame()`、UART5 IDLE IRQ -> PendSV/`HostCommuProcess()`、USART2 IDLE IRQ -> PendSV/`HartCommunicationProcess()`。每个端口生成并验证带自身 hash 的 schema v2 `STARTUP_UART_COMPATIBILITY_RECEIPT`，用 `build_identity_receipt_hash` 引用完整候选 `BUILD_IDENTITY_RECEIPT`，并携带四路一致的 `reference_build_identity_receipt_hash/reference_build_capture_report_hash/reference_firmware_artifact_sha256`，同时重复记录 `build_configuration_id/canonical_build_recipe_hash`、`time_domain_receipt/timestamp_unit_ns/counter_width_bits`、init/event/marker/handoff 时刻、解析后 USART1 宏/Init2 分支、现有可见行为截止点、spool 容量/峰值、`trace_digest_schema/trace_digest_algorithm/frame_and_error_digest` 和等价结论；重复字段必须与引用对象一致，四路 receipt hash 必须进入同 identity 的 `STARTUP_UART_COMPATIBILITY_SET` 并由 artifact receipt 绑定。receipt 的五个时间值使用同域完整 uint64 的无前导零十进制字符串，且同时满足 `init2_at <= first_event_at <= handoff_complete_at` 和 `init2_at <= marker_ready_at <= handoff_complete_at`；trace-pair 输入不接受 `first_event_at`，由工具按 `init2_at+候选首事件 offset_from_init2` 做 uint64 溢出与区间检查后推导。基线和候选每个事件的 offset 都必须是 uint64 规范十进制、在各自事件流内非递减，并满足 `init2_at+offset_from_init2` 不溢出 uint64。`peak_bytes` 表示场景所需的无损峰值容量，结构层允许 0 或超过 spool 容量以留存失败证据。A0 冻结 `UART_TRACE_DIGEST_V1` 网络字节序长度前缀事件流和 SHA-256，每条事件把 `u64be(offset_from_init2)` 纳入摘要。只有 `result=EQUIVALENT`、`peak_bytes > 0` 且不超过容量、handoff 在原截止点内完成，并且九类比较维度（字节、帧、错误、方向、状态、应答、重试、超时、时序）全部相等时，已记录结果状态才通过。任一端口无法证明时，该 capture-only 启动路径不得进入产品实现；另行批准的替代方案也必须先证明首个 UART Init 2 前完成可靠恢复判定且不破坏 CubeMX 边界。
11. `stm32f4xx_it.c` 的 `v4_quality_error` 声明已作为独立差异基线迁入 `PendSV_IRQn 0` USER CODE 区；静态门禁把独立块标记绑定到文件作用域、无条件编译、无宏实参包裹且未被预处理/汇编别名的唯一 `PendSV_Handler`，要求声明完整 span 和全部真实引用均位于 PendSV USER CODE 区，并以十四项内存负向变异覆盖原区外声明、引用逃逸、标记/函数伪装、跨 END 声明、宏别名/包裹和预处理伪壳；当前 Debug/Release 的 `stm32f4xx_it.c` 对象和最终 ELF 还分别要求该符号保持强全局代码类型 `T`，对象内 `.text.PendSV_Handler` 保留七个既有核心调用重定位。首次把该文件纳入真实重生成验证时，仍须用匹配版本 CubeMX 证明修复可保留且生成器所有区无非预期差异。

### 5.3 自动门禁

至少增加以下检查：

- `Services/Safety/` 中的 S0/S1 源文件不得包含普通测量、普通协议、Modbus、HART、日志或 `service_debug` 头文件。
- A0 配置台账必须逐 ID/完整轴核对 2 个由现有脚本/CI 实际选择的 CMake 对角组合、4 个已观测 CMake 双轴身份和 4 个 CubeIDE 配置；同名配置、共享输出路径、显式 `N/A` 轴及配置片段指纹必须保留。缺记录、重复/合并 ID、交叉组合被擅自提升、历史证据重绑定、逐 ID 产物伪绑定或 inventory-only 节点出现正式 receipt/hash 字段时门禁必须失败。
- A0 回执合同主机自测必须覆盖显式 `N/A`、规范身份唯一键、同名 CubeIDE configuration ID 区分、受限 JCS/SHA-256 自身字段排除、小写 hash、uint64 十进制时间、计划身份包一一覆盖、UART4/UART5/USART1/USART2 固定顺序、证据路径 POSIX 化/UTF-8 排序、结构与 pass-status 分层和跨 receipt 引用一致性；总检查器必须将具名正向检查与具名负向变异的 summary JSON 和范围矩阵精确比对。该自测只证明校验能力，不得生成真实 receipt、选择计划身份、宣称证据覆盖完整或改写 A0 状态。
- 从 `SafetyInterface_*` 入口生成的调用图和 ELF/map/nm 闭包不得出现 S2/S3 符号。
- S2/S3 对 Safety private/Internal 或 SensorSafe internal 的 include/符号依赖必须失败，RuntimeDomainTransition 不作为例外。
- `Safety/Arbiter/**` 私有台账、gate 和 FRAM 状态只能由其唯一 writer 修改；目录外链接变量或私有写接口必须失败。
- 非安全文件不得直接写 `SafetyConfig`、`SafetyState`、安全故障锁存或安全结果。
- 安全运行态不得调用 V4/V3/DSM 自动降级入口。
- 每个安全编译单元和批准的底层符号必须在代码范围矩阵中有 S0/S1 分类及纳入理由。
- `split_before_safety` 文件整文件默认拒绝，`select_for_safety` 文件只允许带来源、符号、端口、理由、评审编号和验证证据的显式白名单符号；`include_all` 也必须登记源文件版本/哈希、安全职责、评审和验证证据后才可进入闭包。S0/S1 等级本身不代表整文件准入。
- 门禁必须包含反向变异用例：故意加入一个禁止包含或符号时检查稳定失败。
- 扫描全部 raw FRAM、R65 帧构造、MotorControl/TMC 寄存器/GPIO 写入点；新增旁路 writer、缺少 capability/domain receipt 或最后硬件写前未重校 `WATCHDOG_TRIPPED/RUNTIME_TRIPPED` 时检查必须失败。
- CubeMX 差异门禁只放行异步 manifest 中逐项批准且定位到具体 source/function/USER CODE marker 的启动、IRQ/DMA/HAL callback 和 fatal-exception 单行 facade；`.ioc`、生成配置、USER CODE 区外和未列入 allowlist 的生成差异必须失败。

## 6. 能力工作流

本节 W0～W6 是能力分工，不是第二套执行顺序。唯一有约束力的实施顺序是专项文档第 13 节 `A0 -> A -> B -> C -> D -> E -> F`；任何工作流不得绕过其主批次和前置门禁。AO/DO 安全输出已纳入完整交付，不能以骨架完成替代；配置/纯值合同在 B、端口和所有权在 C、实物联调在 E、最终准入在 F。保留 `.ioc`、generator-owned 区和普通域 AO/Relay 行为，必要 USER CODE hook 仍逐项批准并验证重生成；最小独立心跳及 2 s 诊断/反应预算是产品开放前置。

| 能力工作流 | 主批次 | 允许在该批完成的边界 |
| --- | --- | --- |
| W0 边界与范围 | A | 需求、责任、Public ABI 和禁止依赖冻结；A0 未通过时按最新授权可做离线软件集成与候选研究，实际安全启动拒绝、不接真实动作、不计正式门禁通过 |
| W1 安全闭包与零影响基线 | B | 纯状态机、固定方式 5、快照、Public ABI、fake ports 和静态门禁 |
| W2 故障、监督与安全输出 | B/C/E | B 冻结输出值合同和参数快照；A0 成立后 C 实现 gate/watchdog/hard-inhibit 与唯一安全输出端口；E 证明实际电流/触点和 2 s 总预算 |
| W3 共用参数冻结快照 | B | 冻结并主机验证五字段快照、CRC/receipt；真实启动健康和持久化端口证据留在 C |
| W4 唯一安全测量状态机 | D | 把 B 中已验证核心接入 IDLE 直接进入和 ORDINARY_OWNED 受控抢占分流；不得改普通测量算法 |
| W5 SensorSafe 与 UART6 | C；闭门产品联调在 E | C 只做候选链和工程入口，E 才做 CPU2/CPU3 闭门联调 |
| W6 证据与发布 | F | validation、单项 admission、最终镜像及 release gate |

A0 是全局零影响可行性验收门禁，负责构建身份、UART、CubeMX 重生成和持久化证据。未通过时不得获得实物或生产准入；按 2026-10-13 授权，可以先编写闭门菜单、协议及软件衔接，保持实际安全启动拒绝、普通过程不变。

本轮 4 个 CMake 双轴身份分别从当前工作树重新建立 ARM observed/object/final，包括对象闭包和最终 ELF/MAP 观测，统一绑定 `source_hash=bc5c012e198593f40cfa146395c4dcc567d49695287160bd9853b70ebaf7001d`；两个交叉轴只作当前稳健性观测并按计划范围排除，4 个 CubeIDE 身份也已形成当前对象/MAP闭包。全部记录都是未批准、gate-neutral 观测，不构成正式批准集或产品可达性证明。产品私有结果内容、配置与输入投影 TU 以及既有运动保护 TU 内的 raw 余量投影仍未接安全测量产品入口；正式批准集和生产准入保持关闭。

MAP 解析夹具另覆盖 GNU ld `BYTE/SHORT/LONG/QUAD/SQUAD` 数据语句。四个身份都直接复核各自观测报告中的 ELF/MAP hash，聚合各自 144 个对象内容，并把输入身份、采集报告、对象聚合、ELF 和 MAP 纳入独立的 gate-neutral 派生摘要。末尾重读只拒绝在最终复核点仍存在的差异，不能排除中途 A-to-B-to-A 替换。四份摘要都不是正式 `BUILD_ARTIFACT_RECEIPT`，不证明 post-link relocation/veneer、archive/COMDAT/alias、whole-image S0/S1 分类、CubeIDE 身份、计划身份全集或产品准入。

普通命令语义 dump 的下一阶段工具边界已经以 `SafetyCandidateValidation/host/check_ordinary_command_semantics.py` v1 固化。当前只实现 `GCC_C_LIKE_ORIGINAL_GIMPLE_FIXTURE_V1` 的 host-only 合成解析 prototype，并由范围矩阵和总检查器双次绑定 14 项正向检查、31 项失败关闭变异及工具源码 SHA-256；它不读取产品源码、真实 dump 或构建产物，不使用获批构建身份，也不生成正式证据。prototype 只验证受控成员取址及直接/间接写、窄指针复制/转换/累计有界常量偏移、两条受控命令标量经 GIMPLE 临时值传入三个固定单参数命令入口、受控内存目标和固定单行语法；白名单内且不携受控 provenance 的本地内存调用忽略为零事件。raw node graph、变量或累计越界偏移、pointer-int-pointer、未知受控转义、括号式 designator、GIMPLE 点号临时名或含 `$` 的 GCC 扩展 designator 调用、赋值右值调用、白名单外调用、命令入口畸形参数、内存参数嵌套调用、内联汇编、GNU alias 属性、截断和未识别受控语句全部拒绝。文件作用域初始化继续由现有词法清单承担；一般跨过程 points-to、既有/伪造指针、DMA、隐藏的汇编/GNU alias/链接别名、分支覆盖和动态行为均未证明。Decision 20 获批后仍须按每个 selector 的真实编译动作、原始 argv、工具链和全部产品 TU 形成不可变输入，再实现并评审正式 original/early-GIMPLE 采集与双阶段 lowering 对账；当前 prototype 不改变 A0 或产品准入。

当前执行状态：

| 工作流 | 状态 | 已形成证据/下一动作 |
| --- | --- | --- |
| A0：零影响可行性 | 阻断，部分本机证据已完成 | 配置定义台账、回执合同 host-only 校验器、启动 UART trace-to-report host-only 构建器及正式装配器仍为 gate-neutral 工具证据。本轮 4 个 CMake 双轴身份完成坐标换算独立编译单元后的当前源树重构建和 observed/object/final 重捕获；两个交叉轴已进入当前观测分区，但继续按计划范围排除，4 个 CubeIDE configuration ID 已完成当前工作树重构建和捕获并进入当前候选分区。当前 Debug 身份的 gate-neutral 异步关系观测已绑定 146 个编译源；异步观测仍保留 12 项未决分类，不是正式异步闭包或 authority 清单。Decision 20 正式绑定仍为 `open_not_approved`；目标范围保持 6 项纳入、2 项排除，当前提案为 2 个 CMake 对角身份与 4 个 CubeIDE 身份纳入、2 个当前交叉轴排除，`proposal_hash=cd1aba1173c367ac2665ec929e2b75d1b4cd44aba37b5826370b13d7b91518f4`。六份测试配置候选均有开放输入、未获批准且测试未执行；正式 binding、计划身份集和证据覆盖仍未冻结。`feasibilityGate=blocked_not_satisfied`，仍缺六份候选配置的责任人批准和正式 hash 冻结、startup UART 获批 reference BIR/capture report/firmware 三份实物、逐身份正式产物回执、正式异步 manifest、真实四路 UART 启动 trace/回执集合、目标板测试索引、CubeMX 差异闭环、普通 golden trace、R65/FRAM 持久化决策及目标板并发/启动 I/O 时序证据；`production_admitted=0` |
| W0：边界确认和范围矩阵更新 | 部分完成 | 已提交基线 134 个生产候选和当前工作树 12 个产品 Safety 编译单元已按边界分类；host-only 候选清单新增独立安全配置代次、两阶段发布协调器和传感器、位置、运动三路输入投影后，当前精确口径为 32 个 candidate C 编译单元、64 个 candidate C/H 文件、100 个 defined symbols、35 套 `HOST_TESTS`、36 个正向可执行、37 个行为变体和 155 项窄口径静态/source 变体；产品禁入为 102 个符号（100 active + 2 retired）。方式 5 配置/输入投影由两个产品私有 TU 唯一实现，raw 位置余量投影由既有运动保护 TU 唯一实现，位置坐标换算由独立的 `Safety/Input/safety_position_coordinate.c` 唯一实现，三个 candidate 同名 TU 仅作薄兼容转发；位置坐标、传感器/位置/运动三路冻结观察到输入源的投影、运行态投影、START/SAMPLE 入口、RESULT_PUBLISH 绑定、两阶段 ResultPort、payload seqlock、结果 gate、snapshot、故障分类和唯一发布协调器已有 host-only 纯值组合，最终安全状态、复位、产品坐标与时域 authority、产品适配、真实 `SafetyInputPort`、正式 Result、运动、SensorSafe 和真实故障动作合同仍待冻结 |
| W1：安全闭包和零影响基线 | 候选研究进行中，不计门禁通过 | 已建立纯运行核、固定方式 5 算法、共享参数冻结快照、独立安全配置代次纯值映射、时序/会话配置/输入/运动保护、host-only 传感器/位置/运动三路冻结观察投影、位置坐标、位置输入三元组绑定、运行态配置/样本投影、`interface_pipeline`、资源台账、payload seqlock、完整结果快照读取组合、两阶段 ResultPort、初次与 TRACK 更新发布协调器及结果生命周期候选；配置、输入、raw 位置余量和结果内容由产品私有唯一实现提供，candidate 同名入口只作薄转发。pipeline 已从三份冻结的 host fake observation 分别调用对应 `Project()` 生成 sensor、position、motion 字段，不再直接手填；这只关闭 host 测试链路缺口。当前清单为 35 套 `HOST_TESTS`、36 个正向可执行、37 个行为变异、32 个 candidate C 编译单元、64 个 candidate C/H 文件和 100 个 defined symbols；scoped static/source 变异为 155 个逻辑 ID、21 个 manifest。本轮 4 个 CMake 身份的 observed/object/final 为当前工作树未批准观测，其中两个交叉轴按计划范围排除；4 个 CubeIDE 身份也已形成当前对象/MAP闭包。formal `approvedSources/approvedSymbols` 为空，安全测量产品入口仍未接入；真实 Monitor/Service 调用、receipt/quality authority、并发、`SafetyInputPort`、结果门、UART/HAL/DMA/ISR、`MotorControl`、全部计划身份、正式产物回执、post-link/whole-image 干扰、普通 golden、真实硬件、产品适配、产品 Tick 调度和产品调用链仍未完成，A0、决策 20 与生产准入保持关闭 |
| W2：故障与监督 | 未开始 | host-only fault-handoff 分类已证明 ingress、owner、completion、result-binding、result-port、result-update-publish 和 result-invalidate 七个候选结果域的非提交/未知值不会在测试流水线中静默丢弃。结果关闭组合先以原 gate 准备 Advance，再以原 gate 和完整重建值提交独立 Commit；错误 gate、重放和篡改失败关闭。Apply 的 `0x02/0x0F` 只表示准备，Commit 的 `0x02/0x0D` 只在 host RAM 值模型中结清结果可见性义务。受控调用 authority、产品 gate 原子发布、CAS/ISR/reader/seqlock 和产品入口未证明，真实 runtime trip、watchdog feed block、运动 hard-inhibit、SensorSafe 收容与 FTTI 均未执行；仍等待 A0 证据和批次 C 授权，W2 不提升为已开始或完成 |
| W3：共用参数冻结快照 | 候选研究进行中，不计门禁通过 | 已有五字段提交镜像、窄 Port、范围/CRC/代次复核，以及只复制已准入合同完整八项 timing 的内容快照；host-only 身份包络已把七项调用方身份值与完整 timing 共同封印并逐值复核，本地限制对象又把该包络与输入最大年龄、报告/检测上界两条不等式共同封印。会话配置候选再要求独立安全代次状态有效、已初始化且未锁定，最后 ordinary generation/持久化 CRC 与有效配置快照一致，配置快照与时序身份使用同一 config CRC，再从该快照重新派生方式 5 六字段配置，加上经同代复核的 132 字节输出快照，并以 336 字节 schema 4 对象和 332 字节 `SSCC` 规范序列共同封印；这仍只是纯值自洽，不是会话建立或运行权限。源封印按固定小端顺序绑定 `SCFG` 域、schema、五字段、请求/完成代际、持久化 CRC、双槽健康和代次耗尽并带反码，捕获和 Config 双层复核。ordinary 完成通知恢复协议30起的可执行基线：当前请求已有同值双槽确认，或至少一槽成功时由唯一 finalizer 发布一次；Safety 参数源资格独立要求无 pending、当前代次、未耗尽和双槽一致。普通同步保存Busy保持主循环待处理且不消耗确定失败预算。身份包络的目录摘要、安全参数摘要和`config_epoch`及两个本地限制仍是调用方纯值；当前已完成限制关系的值级绑定，但仍缺这些值的正式 authority、Monitor 检测/调度抖动/端口 WCET 组成和一次性 admission 语义，不能替代正式 receipt。`load_device_params()`已改为FAILED/SUCCESS/BUSY三态；上电允许装载，Host开放后只允许待机或已停机调试态且当前命令、待处理命令和电机状态均为空闲时取得所有权，安全运行态不得直接复用。门禁覆盖FRAM读取、局部候选迁移/归一化、原子发布及发布后双槽确认/必要修复；开放前及重载期间，CPU2 FC03/全部FC10统一返回`0x06`，TIM4继电器参数消费暂停。局部候选完成迁移、归一化、版本修正及元信息/CRC重建后，最终上下文/所有权/代次复核与整对象提交处于同一IRQ临界区；健康同值A/B零写确认，两个槽都需更新时先写非源槽并完整回读，再触碰原有效源槽；普通保存两槽均未确认有效且任一槽因Busy/I/O故障状态未知时保持零写，只有双槽均确定损坏才从零重建。发布后FRAM紧急预约时跳过双槽确认/修复；跳过、Busy或确定失败均不改变普通装载成功，也不污染普通测量故障，Safety保持关闭。启动装载连续100次Busy时，非终止轮次按100ms节拍重试，名义约10秒后硬故障停机；累计3次确定FAILED才恢复出厂。代码级ordinary值/代次竞态已关闭，但真实双槽I/O顺序、启动时序、UART5/Relay并发Busy和真实FRAM故障仍缺目标板证据，产品准入保持关闭；安全域活动期写入仲裁也未开始 |
| W4：唯一安全测量状态机 | 候选研究进行中，不计门禁通过 | 已有单事件/单动作纯运行核、绝对 deadline、发布待决失败关闭、状态/动作/资源不变量、固定 TRIP 重试、运动 applied/fact 回执校验和首故障保持。host-only owner 每轮经 `SafetyRuntime_TickObserved()` 复用 runtime 内唯一 Step，并把 next state、action、observation、action ticket 聚合为同一 `Advance`；旧 `SafetyRuntime_Tick()` ABI 与普通流程不变。host-only 受控抢占候选已覆盖 IDLE/ORDINARY_OWNED claim、durable preempt intent 三态、关闭新 ordinary permit、`PREEMPTING` 接受点、六项交接事实、换代回退及超时/失败/不确定完成锁存，但尚未接入真实普通停止、持久化和资源交接。SAMPLE ingress 在同一调用链将真实 transition 与完整输入 CRC/反码绑定给 stable-result；stable 可从 STOP 后 counter 42 的 owner 摘要初始化，其中 42 只是首个可接受样本的严格下界和 owner 锚，`INPUT_BOUND=0` 且不算已消费输入，随后真实消费 43/44/45 并在 45 形成 content。ResultPort `PreparePublish/CommitPreparedPublish` 和唯一 publication coordinator 已把 stable witness、owner/capability、OPEN/fault gate 与 committed/original slot 组合成 host-only 两阶段值事务；独立测试已 snapshot 回读；pipeline 已通过严格 C11、全警告和 `-fanalyzer` 编译及执行，host-only 端到端值链验证通过。该里程碑不证明产品原子性、provenance、authority、并发、ISR/DMA 归属、真实端口或无 TOCTOU。产品入口、普通测量、CubeMX、A0、全部正式门禁和 `production_admitted=0` 保持不变 |
| W5～W6 | 待开始 | 严格按主批次 C、E、F 的授权边界推进 |

W4 表中的当前调用拓扑是：candidate 不直接调用 Step；产品入口不可达的 runtime 持有唯一产品源码直接 Step 调用点，host-only runtime-owner 通过 `SafetyRuntime_TickObserved()` 间接复用，旧 `SafetyRuntime_Tick()` 保持无观测兼容入口；stable-result 只消费 owner/ingress 同调用链交付的已观测 transition，host-only publication coordinator 再组合稳定见证、两阶段 ResultPort、gate 和 seqlock。该拓扑尚未证明正式产品入口唯一性、transition provenance、authority、并发/中断所有权或产品原子发布。

当前 host-only 流水线又把已发布结果的 ResultPort capability replay 真实失败值经 fault-handoff 第五域分类后，恰好一次交给 fault-result-close。该组合用原 OPEN gate 执行 Apply，再以同一原 gate 和完整 Advance 执行 Commit；调用方显式采用独立 Commit 中的 `TRIP_CLOSED` gate，原 OPEN gate、Advance 和 payload 保持不变。以已采用 gate 重放同一 Advance 必须返回 `PREPARED_MISMATCH` 且清零输出；snapshot reader 对已采用 gate 必须失败关闭。随后流水线在独立 owner 副本上复用现有 `EXTERNAL_FAULT` 入口提交 `FAULT_LOCKED` 和 `TRIP` 动作；current owner 输入保持不变，已提交故障重新分类后不触发第二次 handoff。第二个不同的合成 external fault code 不覆盖首故障，仍以 `UINT32_MAX` 重发绑定首故障的 `TRIP`。随后 host fake 成功 completion fact 经第三故障域归类为正常继续，owner 只清除 pending `TRIP` 而继续提交 `COMMITTED_FAULT_LOCKED`；此后的规范 `RESTORE_COMMITTED` 仍不能退出锁存，首故障保持且无新动作。三个 Tick 的 current owner 输入都保持不变。合成故障码和 completion fact 仅为 host 标记，完整来源仍由 Decision 保留，不冻结产品映射或证明真实端口事实。该路径只在 host RAM 模型中结清结果可见性义务 `0x02` 并保留 `0x0D`，不表示首故障已跨复位持久化、授权复位策略已实现、产品 gate 或物理 TRIP 已提交。

专项方案决策 21 已选择可执行基线语义：协议27的双槽通知保留为历史，协议30起 ordinary `parameter_update_flag` 在已有同值双槽确认，或至少一槽写后读回成功时递增；Safety 双槽资格由独立健康字段和源封印判定。机器门禁同时拒绝把 ordinary 重新绑定到双槽条件、把单槽降级误判为失败，以及从 Safety 捕获中移除双槽、pending、代次或封印校验。该本机修复不替代 CPU2/CPU3 单槽故障注入和目标板回归。

专项方案决策 22 已以最小全局重载门禁关闭 `load_device_params()` 与 UART5 FC10 的ordinary值/代次竞态：上电允许装载，Host开放后只允许待机或已停机调试维护空闲态；取得所有权前原子拒绝pending保存、保存尝试、新请求/通知闩锁、恢复出厂、代次不空闲/耗尽和FRAM emergency，取得后撤销旧Safety健康。FRAM局部候选完成迁移、归一化、版本修正及元信息/CRC重建后，在同一IRQ临界区复核上下文、所有权和代次并整体提交。开放前及重载期间，FC03和全部FC10返回标准Busy，TIM4继电器保持既有物理输出；FC04不受影响。目标匹配槽零写；两个槽都需更新时先写非源槽，只有新镜像完整回读成功才触碰原有效源；普通保存两槽均未确认有效且任一槽因Busy/I/O故障状态未知时本轮零写，只有双槽均确定损坏才从零重建。发布后FRAM未紧急预约时才执行`mark_updated=0`确认/修复；跳过或失败不把ordinary装载成功改判失败、不污染普通测量故障，但Safety保持关闭。普通同步保存Busy保持待处理且不消耗确定失败预算。启动装载连续100次Busy时，非终止轮次按100ms节拍重试，名义约10秒后硬停；累计3次确定FAILED才恢复出厂。真实FRAM Busy/故障、启动实际时长、UART5并发和继电器保持行为仍需目标板验证，不能据此开放产品准入。

W0 当前只完成“源码范围矩阵和目标边界草案”，尚未达到全部验收标准。专项方案第 16 节对应决策闭环、危险分析和独立功能安全评审批准后，才可把 W0 改为“已完成”；后续团队不得因已提交基线 134 个文件、当前 12 个产品 Safety 候选源和 31 个 host-only 候选编译单元（64 个 `.c/.h` 文件、100 个 defined symbols）完成分类而跳过 A0 或批次 A。

### W0：边界确认和范围矩阵更新（主批次 A）

目标：为后续改造建立稳定、可审批的输入。

任务：

1. 确认第 2 节中的安全功能、输入、输出、安全状态和禁止降级规则。
2. 重新扫描当前 CPU2 源码，更新 S0/S1/S2/S3 文件矩阵。
3. 为每个 S0/S1 文件记录安全职责、依赖、输入、输出和纳入理由。
4. 标记共享文件，并决定拆分、包装或保留并记录偏离。
5. 建立安全 API 清单和禁止依赖清单。

验收标准：

- 当前所有 CPU2 生产源文件都有明确等级或明确排除理由。
- 安全功能边界与安全需求、架构资料不存在已知矛盾。
- 传感器安全通信失败后的动作、复位条件和禁止降级策略得到正式确认。

当前验收状态：第一项已满足；第二、三项尚未满足，具体未决项以专项方案第 16 节为准。

### W1：安全闭包和零影响基线（主批次 B）

目标：在不改变 CubeMX、构建配置和现有测量行为的前提下，形成可复现的安全代码边界。

任务：

1. 在 `Services/Safety/` 建立 Public、Internal、Core、Arbiter、Measure、Input、Config、Port 和 Diagnostics 骨架；把 resource ledger、runtime result gate 和 FRAM transaction arbiter 固定为 S1 私有唯一 writer。
2. 建立安全 include 白名单、调用图、ELF/map/nm 符号闭包和禁止依赖检查。
3. 建立固定方式 5 控制核和状态机的 fake port 主机测试。
4. 保存当前全部普通测量的行为和关键轨迹回归基线。
5. 保持现有 CMake、`.cproject`、`.ioc` 和 CubeMX 生成内容不变；W1/批次 B 不接入任何启动、IRQ、callback 或 fatal-exception USER CODE facade。`v4_quality_error` 的 A0 前置基线迁移已作为独立批次处理，W1/批次 B 的 `Core/` 零差异从该修复后基线开始计算。
6. 验证 CMake/CubeIDE 构建以及隔离工作树中的 CubeMX 重生成。

验收标准：

- 功能入口尚未接入时，现有普通命令行为与基线一致。
- 安全代码只依赖批准的 S0/S1 接口，任一 S2/S3 依赖都会导致门禁失败。
- 新增 `Services/Safety/` 不要求修改现有构建和工程生成规则。
- CubeMX 重生成不会删除新代码，也不要求在生成文件中保留手工修改。
- `v4_quality_error` 的 USER CODE 区外基线缺陷已完成源码迁移并有静态负向变异门禁；匹配版本 CubeMX 6.16.0 的隔离重生成已执行，但首轮在 134 项管理边界文件中产生 11 项修改并判定 `NOT_EQUIVALENT`。在这些差异关闭且复验达到零非预期差异前，仍不得宣称 `stm32f4xx_it.c` 重生成安全；第二次生成的 0 项差异只证明输出稳定。
- `Safety/Arbiter/**` 的 unique-writer、全部 raw FRAM/R65/运动 writer 扫描和双向依赖变异用例稳定失败。

### W2：故障、监督收口与安全输出（值合同在 B，端口在 C，实物在 E）

目标：建立结果失效、运动 hard-inhibit、故障锁存、watchdog 和 AO/DO1～DO4 的受控安全执行链；安全故障输出 22.0 mA/常开报警，并在同一个 2 s 总预算内完成诊断、反应和规定物理动作。

任务：

1. 冻结 `Safety/Output` 的安全 owner、输出值快照、编号命令、原子交接和真实反馈合同。正常 AO 使用同一参数仓的 0%/100% 量程；搜索等 SIL 未就绪使用 22.0 mA 和常开报警；DO1～DO4 使用每路报警阈值/回差。故障直接命令 22.0 mA 和常开报警，绕过普通保持、仿真、故障电流、修正及触点配置。B 只验证纯值/fake port；C 在 A0 成立且 HSI/输出合同冻结后实现真实适配，E 取得反馈与最坏时序证据。未完成必需反馈的目标功能不能用辅助 AO 代替后开放产品。
2. 普通模块只提交过程值、配置候选或维护请求。
3. 在 `Safety/Core` 统一安全故障锁存、状态转换和复位许可。
4. 将日志从安全动作链中分离；安全动作先完成，日志异步读取快照。
5. 先在非生成的 S1 `SafetyWatchdog` 中采集 boot、S0 和 entry/restore transition 的 domain generation、execution heartbeat、phase progress nonce 和绝对 deadline；静态零值必须是 `BOOT_GATED/PRE_EARLY_GRACE`。pre-IWDG 阶段只依赖已验证的硬件默认安全态和固定 early grace，不读取尚未建立的 HAL/session context。未接受安全开始时，ordinary 域保持当前 TIM4 刷新语义；`SafetyTransition_Begin()` 对有效 `IDLE(g)` 完成 direct-entry 正式提交，或对有效 `ORDINARY_OWNED(g)` 持久提交 preempt intent、关闭新 ordinary permit并发布 `PREEMPTING` 后，watchdog 才切到 transition 监督。上下文换代、已有 transition/safety 事务或竞争失败只返回 `BUSY/CONTEXT_REPLACED`，不建立第二监督窗口；普通域完整健康投票另立长期治理。
6. 受控目标板集成前把 TIM4 USER CODE 区的全部手工逻辑收敛为一行 S2 `RuntimeDomainAsync_Tim4DispatchFromIsr()`，不能只替换喂狗。dispatcher 先调用 Safety Public watchdog gate；监督失败时由 `SafetyRuntime_TripFromIsr()` 在同一短临界区锁存 reset-only trip 并把 result gate 关闭，再调用唯一 `MotorHardInhibit_AssertFromIsr()` 并永久停止本次上电喂狗。监督健康且为 ordinary 时，每个 TIM4 IRQ 仍按原 `RETTOBASE` 条件刷新 IWDG；只有 Relay/AO/UART recovery 业务 tail 保持原 8 分频顺序。门禁域整段 ordinary tail 不执行，divider 冻结且恢复后不补跑。
7. 建立机器可检的异步入口 manifest，扫描 startup vector、全部 handler/HAL callback、DMA 映射、PendSV producer 和函数指针入口；每项记录 `{entry_symbol, source_path, peripheral_or_stream, execution_context, priority, queue_capacity, wcet_or_max_dispatch_latency, pre_early_action, ordinary_action, gated_action, allowed_side_effects, allowed_callees, owner_generation_receipt, trip_policy, build_identity_receipt_hash, build_system, build_configuration, build_configuration_id, cpu2_build_variant, cmake_build_type, resolved_defines, init2_branch, toolchain_id, source_hash, canonical_build_recipe_hash, cube_mx_hook}`，不适用轴显式为 `N/A`。整份清单带 `ASYNC_MANIFEST_ENVELOPE {schema_version, generator_id, generator_version, generator_binary_sha256, inventory_input_hash, build_identity_receipt_hash, entry_count, entries_hash, manifest_hash}`；entries 按 `entry_symbol/source_path/peripheral_or_stream` 字典序排列，`entries_hash=SHA-256(UTF-8(JCS(sorted_entries_array)))`，`manifest_hash=SHA-256(UTF-8(JCS({envelope_without_manifest_hash,entries:sorted_entries_array})))`，计算时只排除 `manifest_hash` 且 envelope 内 entries hash 必须匹配。manifest hash 写入同一构建的 `BUILD_ARTIFACT_RECEIPT`。至少覆盖 ADC、扫描发现的全部 DMA、TIM1/SPI5、TIM4、UART1/2/4/5/6、SysTick/PendSV、安全 selector/capture 入口、UART Tx/Rx/error/abort callback 和五类 fatal exception；具体数量由扫描器计算，不硬编码。

当前已先实现 `host/discover_async_inventory.py` v3 作为门禁中立的源码关系发现层：`outputs/safety-comment-compliance-20261011/async_inventory_observation-v3.json` 绑定本轮 `cmake:debug:Debug` capture、实际执行的 validator/receipt contract/发现器字节以及 288 个仓库构建输入和 146 个编译源，观察 107 个向量槽、35 个 hook candidate（26 个 handler、9 个 callback）、10 个 PendSV producer、10 个 DMA stream、10 个 link、9 个 IRQ dispatch、427 个函数指针赋值、126 个函数指针调用和 0 个 callback registration call；按固定规则投影 18 个候选关系源，保持 `complete=false` 和 12 个 unresolved。其它 `SCB->ICSR` 写入、无法解析的异步签名、DMA handle 多 stream、孤立 link/dispatch、宏/头文件控制点和函数指针最终目标均不被提升为 authority。该报告状态固定为 `observed_unapproved_gate_neutral`，不写 `machineInventorySources` 或 `approvedHookInventory`，不替代 object/ELF/MAP retained-provider provenance，也不批准 priority、queue、WCET、副作用或 USER CODE hook；正式 manifest、A0 和产品准入仍关闭。发现器 self-test 由总检查器与范围矩阵精确绑定，不改变任何正式门禁。

当前同时实现 `host/build_startup_uart_trace_receipt.py` v2，先收口“已采集轨迹如何形成回执”，不提前修改产品启动链。输入 `STARTUP_UART_TRACE_PAIR_V2` 精确绑定完整构建身份、端口、测试配置 hash、同一时间域的 `init2_at/baseline_effect_deadline/marker_ready_at/handoff_complete_at`、spool 容量、基线/候选事件和与每个候选事件一一对应的 occupancy；输入根不含 `first_event_at`，也禁止调用方提供 digest、`result` 或 `peak_bytes`。每个事件固定为 `{sequence, offset_from_init2, direction, event_kind, payload_or_error_hex}`，其中 sequence 从 0 连续，offset 为 uint64 规范十进制并在各流内非递减，且基线和候选的每个事件都必须满足 `init2_at+offset_from_init2` 不溢出 uint64；`UART_TRACE_DIGEST_V1` 的每条记录先编码 `u64be(offset_from_init2)`，再编码方向、八类语义事件和 payload/error。工具受检推导 `first_event_at=init2_at+候选首事件偏移`，独立计算双摘要、候选峰值和单路 receipt；只有含时序的完整有序事件流相等时 receipt 摘要才同时是基线共同摘要。CLI 只通过一个 `--output` 不覆盖原子发布 `STARTUP_UART_TRACE_COMPARISON_REPORT`，schema v2 报告内嵌 schema v2 receipt，并绑定 `trace_pair_input_sha256`、`build_receipt_input_sha256`、`reference_build_receipt_input_sha256` 三份原始输入字节 hash及 `reference_build_identity_receipt_hash`、`reference_build_capture_report_hash`、`reference_firmware_artifact_sha256`、双摘要、字节/帧/错误/方向/状态/应答/重试/超时及时序九类比较维度、失败原因和 pass-status。总检查器把该构建器的 17 项正向/45 项负向合成 self-test 与范围矩阵双次精确绑定。`host/assemble_build_identity_evidence_package.py` 现以 staging schema v4 要求每个 evidence entry 显式绑定 `test_configuration_path`，并由 artifact 集合中的同一路径与实际 SHA-256 闭合 `test_configuration_hash`；普通 `result=passed` 条目还必须至少索引一个非配置、非空结果实物；单一 `startup_uart_trace_binding` 另指定 UART evidence ID、测试配置实物、`reference_build_receipt_path`、`reference_build_capture_report_path`、`reference_firmware_artifact_path` 及四路 trace/report；同一 evidence entry 的 artifact 集合必须恰好为一份配置、三份 reference 实物、四份 trace 和四份 schema v2 report。该十二工件闭包是 `STARTUP_UART_TRACE_PAIR_V2`/staging schema v4 的失败关闭合同；每个身份精确包含一份配置、一份 reference `BUILD_IDENTITY_RECEIPT`、一份 reference capture report、一份 reference firmware artifact、四份 trace pair 和四份 schema v2 comparison report。三份 reference 实物路径由 `startup_uart_trace_binding` 显式给出，`reference_build_identity_receipt_hash`、`reference_build_capture_report_hash`、`reference_firmware_artifact_sha256` 由 trace pair、comparison report、schema v2 UART receipt 和 schema v2 UART set 一致传递。此合同已实现但未执行，尚无批准配置、reference 实物或真实目标板 trace，因此不是 A0 充分条件。正式装配固定启动源码闭包由共享 receipt contract、UART trace builder 和 CMake/CubeIDE 两个 capture validator 四份仓库源码组成；正式调用固定为 `python -I -B`，非隔离正式调用在首个非内建 import 前失败关闭。正式 CLI 在任何其它仓库模块执行前，以文件不共享写入/删除、目录不共享删除的 Windows 句柄同时锁定权威矩阵、四份固定启动源码及仓库根目录以下的各级父目录（仓库根本身作为可信边界不锁定），从同一组句柄读取五份字节并完成固定路径/哈希授权；总检查器直接重算并核对固定启动源码闭包字段、固定路径和四份固定启动源码 SHA-256。首次授权通过后从冻结字节建立私有 contract/builder；第二阶段矩阵和四份固定启动源码快照必须在任何二次 `compile/exec` 前与首次锁定字节逐字节相同；两个 validator 注入同一个冻结 contract。该固定启动源码闭包不包含矩阵选择的 async manifest generator 和 ARM provenance verifier；两者仍由各自工具节点的 `executionSourceSha256` 独立授权，装配器先冻结两个源码快照并同时核对矩阵哈希，任一不符时在执行任一异步工具前失败关闭；两者当前仍未批准，不得以本闭包或候选哈希替代批准状态。总检查器在执行阶段将两份候选源码各读取一次为不可变字节，两个 `executionSourceSha256` 全部通过后，重复自测只经固定 stdin bootstrap 执行同一批冻结字节，不再重新打开活动路径；回归测试证明活动路径内容或替换不参与执行且不能影响冻结字节结果；stdin 传输字节与已授权哈希不符时失败关闭，但该一致性不产生批准状态或产品准入授权。冻结 contract 显式提供端口顺序、schema v2 逐路 receipt 校验、三项 reference hash 四路一致性和 schema v2 UART set 构造，活动路径模块及环境中的同名全局别名不参与正式链。装配器使用候选与 reference 两份 BIR 原始字节逐路重放，要求报告为唯一规范单输出、配置实物 SHA-256 与冻结 coverage 一致、四路 pass-status 与 evidence result 一致，并直接从报告内嵌 receipt 构造重复同组三项 reference hash 的 schema v2 UART set。装配器的具名正向/负向 self-test 已覆盖该链路、缺失首次锁定快照、两阶段 authority 重定向、禁止活动路径模块加载、capture validator 发布前漂移、非隔离/stdlib shadow 拒绝、锁内源码写入/替换/父目录重定向和发布竞态；Windows 正式发布保持全部输入文件、四份固定启动源码及父目录锁直到原子 rename，并验证输入写入/删除/替换、输入父目录替换/reparse swap 及提交后输入锁关闭异常，最终 package、`BUILD_ARTIFACT_RECEIPT`、`TEST_EVIDENCE_INDEX` 与 post-seal schema 不变；UART receipt/set 为 schema v2。装配器入口脚本自身属于可信启动边界，不能由已开始执行的同一文件内部自证；formal binding 为 `implemented_fail_closed_not_executed`。当前仍不消费真实目标板轨迹、没有批准配置、正式四路 set/test index/package 或 authority，因此不开放 A0。后续真实采集仍必须覆盖 USART1 探测期命令可见性、UART4 初始化前重量状态更新、UART5/USART2 PendSV 应答与方向切换、DMA/error/recovery 及连续输入；采集器本身、目标板时域和测试配置 authority 另行验证。
8. 异步 facade 静态默认动作为 `PRE_EARLY_SUPPRESS`；consumer 处于 `PRE_MARKER_CAPTURE_ONLY` 时，四路 UART 可按批准 manifest 使用唯一异步动作 `PRE_EARLY_CAPTURE_ONLY`，只向固定 S1 spool 记录 raw RX/IDLE/error，不访问 ordinary context、解析器或 recovery 状态。`PRE_MARKER_*` 只出现在 consumer/state 字段，`PRE_EARLY_*` 只出现在 action 字段。其它入口除 HAL 必需 tick 外不得访问普通 context、GPIO、FRAM 或 producer。ADC 门禁域不得进入 mixed PowerMonitor；fatal exception 必须先同步关闭结果、hard-inhibit 并停喂狗，无法证明异常栈/上下文可用时由独立硬件兜底且保持发布关闭。若 HAL handler 在 USER hook 前已有副作，必须在域边沿禁用/排空 stream 或使用 pre-HAL hook，事后 callback 校验不算隔离。
9. 软件方案不得修改 `.ioc`、生成配置或 USER CODE 区外；manifest 中每个获准钩子只增加批准的一行 facade，并以实际 CubeMX 重生成证明保留。若缺少合适钩子或 pre-IWDG 硬件默认安全态不可证明，必须批准新的启动/生成方案或保持产品功能关闭。

验收标准：

- 普通域 AO/Relay 的参数与外部可观察行为完成零影响回归；安全域仅由受控 `Safety/Output` 消费同身份结果和故障命令。域交接不存在双 writer，故障 22.0 mA/DO1～DO4 常开不被普通配置覆盖，搜索不保留旧过程值。实际电流/触点反馈、运动停稳、安全流终止和所有重试一起满足 2 s 总预算；总电源丢失按 HSR-024 验证被动输出和接线安全位。
- 停机、故障电流和继电器安全状态不依赖日志是否成功。
- boot/entry/preempt/restore/safety 门禁域的 execution heartbeat、phase deadline、输入新鲜度或状态组合任一失效时，不再持续喂狗；未接受安全开始的 ordinary 域保持现有刷新语义。ordinary active/pending 上只有 durable preempt intent 已提交、普通新准入已关闭并发布 `PREEMPTING` 的单赢家进入 transition 监督域；竞争 loser、换代或已有事务不建立第二监督窗口。
- S0、entry transition 和 ordinary restore 任一停滞都在 FTTI 内触发 ISR-safe 停机并停止刷新 IWDG；普通运行态行为无回归。
- 非安全模块不能清除已锁存的安全故障。
- `PRE_MARKER_ALLOWLIST` 中每个 generated init 的失败/卡死、四路 UART Init2 capture-only spool、clean 无缝转交/BOOT_RECOVERY 丢弃、首 IRQ 与电机初始化竞争、manifest 全部异步入口跨域换代均完成故障注入；既有 GPIO 初值和 HAL MSP 配置逐项在 allowlist 中核对。四路 schema v2 `STARTUP_UART_COMPATIBILITY_RECEIPT` 按每个获批 `build_identity_receipt_hash`，并以完全一致的 `reference_build_identity_receipt_hash/reference_build_capture_report_hash/reference_firmware_artifact_sha256` 在连续输入和最坏 marker 时间下分别证明 handoff 不晚于同一构建身份的原可见截止点，状态更新、应答、重试和超时无差异；否则 W2/批次 C 失败且 capture-only 路径停止推进。pre-IWDG 区间不被误记为软件监督证据。

### W3：安全参数和状态隔离（主批次 B，真实端口在 C）

目标：移除非安全通信对安全参数和状态的直接写权限。

任务：

1. 界位测量与普通测量共用现有一套 `DeviceParameters` 和 A/B FRAM 存储，不新增独立安全参数页、不改变结构布局或参数版本。安全启动只复制最近一次 A/B 两槽均通过读取、结构、CRC及目标内容一致性确认的 `oilLevelFrequency`、`oilLevelHysteresisThreshold`、`max_motor_speed`、`tankHeight`、`blindZone`；固定方式 5 不读取普通测量方式字段，最小速度固定为 10（0.10 m/min），稳定判据固定为连续 3 个新样本。
2. `ParamStorage` 是普通参数类型和持久化的唯一所有者；`Safety/Config/safety_config_source.c` 只持有 Safety 自有 POD，全部 Safety 文件均不包含 `system_parameter.h`。ParamStorage 在得出最终冗余结果后，以 `SCFG` 域和 schema 2 对五字段、requested/completed generation、持久化 CRC、双槽健康和代际耗尽做规范化 CRC32C+反码封印；schema 2 明确把第二个业务字段解释为固定方式 5 的连续控制滞后死区。发布仅经 Safety Public 的 `Invalidate/Stage/Activate` 三步接口单向传递值副本；三个产品写接口都必须在同一 ParamStorage IRQ 写侧临界区内串行调用。ordinary 完成通知按已有同值双槽确认或至少一槽成功独立发布，不能作为安全准入依据。Safety 捕获接口先后复核镜像修订代次：观察到写中奇数 revision 返回 `PARAM_CHANGED`，未激活返回 `PARAM_NOT_COMMITTED`，revision 耗尽或永久源故障返回 `SOURCE_STATE_ERROR`；`Safety/Config` 再独立复核源封印，然后按 pending、保存结果和双槽健康验收并构造不可变快照。参数重载在读取槽位前原子撤销旧提交健康和 Safety 镜像资格，并以全局重载门禁阻止FC03、全部FC10和TIM4继电器参数消费；上电后只允许停机维护空闲上下文。reload 释放门禁时只用 begin 阶段冻结的 `expected_generation` 激活，禁止改用结束时的可变全局代次。恢复出厂开始时在同一 IRQ 临界区置恢复标志并失效镜像；finalizer 在该标志有效期间只允许 `Stage`，恢复末尾在同一 IRQ 临界区清标志并 `Activate`，不得提前开放资格。FRAM局部候选先完成迁移、归一化、版本修正及元信息/CRC重建，再在同一IRQ临界区复核上下文/所有权/代次并整体提交；FRAM未紧急预约时才执行双槽确认或必要修复。匹配槽零写；两个槽都需更新时，明确源槽或唯一旧有效槽最后写；普通保存两槽均未确认有效且任一槽因Busy/I/O故障状态未知时保持零写，只有双槽均确定损坏才从零重建。只有最终双槽一致才可重新建立Safety资格。构造后再次复核提交身份，任一变化都失败关闭；会话内不保存 `g_deviceParams` 指针，也不接受参数热更新。该依赖倒置复用现有一套参数存储和持久化结果，不增加 FRAM 读写。

   `SafetyConfigSnapshot_Build()` 必须在首次读取源内容或清零/写入输出前检查两个完整对象表示。精确同址和两个方向的部分重叠都返回 `INVALID_ARGUMENT` 并保持重叠存储不变；helper 的两个 `for` 循环只使用 `index < size` 单一循环边界并固定遍历完整对象表示，避免 MISRA C:2012 Rule 14.2 偏离。只有源/输出独立时，空源及其它构造失败才清零非空输出。主机向量同时覆盖两个方向紧邻但不重叠的成功边界；测试 `union` 作为 MISRA C:2012 Rule 19.2 Advisory 偏离候选登记，产品接入前还须确认固定线性地址比较的目标板 WCET。
3. 建立规范化字段清单、范围校验、CRC、参数提交身份和 production admission；候选常量必须由安全需求冻结，不能仅因普通方式 5 已使用就自动准入。
4. 启动期逐值复制精确匹配且已准入的 `SensorSafeProfileContract.timing` 全部 8 个字段 `{report_period_ms, min_inter_report_ms, max_inter_report_ms, first_report_timeout_ms, stop_window_ms, bus_idle_guard_ms, silence_confirm_ms, max_data_age_ms}`，并与参数 generation/CRC、`profile_key`、各协议 CRC 和 `config_crc32c` 形成 immutable resolved timing receipt。请求期 `Preflight` 不读 FRAM、不等待保存完成、不再查询 registry；Monitor、输入年龄、运动保护和 watchdog 只消费该 receipt。不得另设第二个 `sample_period_ms`，稳定样本字段统一为 `stable_sample_count`。
5. 不提供第二套参数写 API。现有 Modbus、串口和维护入口仍按 ordinary 参数流程保存；安全域活动期间由后续 admission/写入仲裁阻止并发改参，已冻结会话不受后续参数变化影响。
6. 安全输入使用不可变快照，包含样本计数、数据年龄、状态、诊断和配置身份。
7. 唯一只读接口名称固定为 `SafetyInterface_GetStatus()` 和 `SafetyInterface_GetSnapshot()`；GetStatus 必须从 S1 admission gate 与 ordinary owner 事实的同一快照导出“可直接开始/可受控抢占/`PREEMPTING`/门禁拒绝”状态，可继续提供 `ordinary_admission_ready` 给普通调用方判断 IDLE，但不暴露 receipt/generation 且不替代 Begin CAS；GetSnapshot 必须执行完整 gate/seqlock/boot-incarnation/session/config/time-domain 读取合同，不允许另建简化 reader。

第一版配置准入流程：

```text
现有参数保存确认 A/B 两槽与同一目标镜像一致（已有同值，或本轮写后读回）
    -> ParamStorage 由唯一 finalizer 发布五字段提交镜像、当前 generation、持久化 CRC、双槽健康和源封印
    -> 安全启动原子复制并复核提交身份
    -> Safety/Config 校验类型、范围并生成规范化 config_crc32c
    -> 绑定已评审的安全常量、Profile和production admission
    -> 按值复制完整 timing 并冻结 canonical config/resolved-timing receipt
    -> 请求期 Preflight 只做固定长度 receipt/命令/参数/ordinary_context_receipt 复核
    -> Start 后只消费同一 receipt/identity，不接受运行时更新
```

验收标准：

- 只有现有普通参数写入口；没有第二套安全参数存储或写 API。安全会话只使用最后一次已验证提交镜像，不能直接读取当前可变全局对象。
- 参数 generation/持久化 CRC、源封印+反码、`config_crc32c` 和启动期完整校验可追溯；普通完成标志只在当前代际已有同值双槽确认，或至少一槽保存本次目标镜像并写后读回成功时发布一次，并保持在保存差异/元数据打印之前。Safety canonical receipt仍独立要求A/B双槽一致；pending、重载未重建、单槽降级、代际耗尽、源封印、范围、CRC、Profile 或准入不匹配时不产生 canonical receipt。请求期 Preflight 不直接访问 FRAM、不分配内存、不等待阻塞锁。
- 非安全代码只能通过正式 Public API 请求运行操作，或经 `SafetyInterface_GetStatus()`/`SafetyInterface_GetSnapshot()` 只读访问状态和结果；查询到 `ordinary_admission_ready=true` 后仍可能因新竞态收到 `BUSY`，调用方不得把该提示当作 admission receipt。
- 参数持久提交继续复用现有 A/B 流程；安全专用候选槽、独立参数页和会话内热更新不作为本专项第一版的隐含实现项。

### W4：唯一安全测量状态机（核心在 B，运行时接入在 D）

目标：把安全界位测量从通用命令分发和普通测量算法中拆出。

目标状态：

```text
IDLE
  -> VALIDATE_CONFIG
  -> ACQUIRE_RESOURCES
  -> ESTABLISH_SENSOR_SAFE
  -> SEARCH_INTERFACE
  -> TRACK_INTERFACE
  -> SAFE_EXIT
  -> RESTORE_ORDINARY_PENDING
  -> IDLE

SEARCH_INTERFACE
  --运动中要求改变方向--> STOPPING_FOR_REVERSAL
  --进入死区但尚未停稳--> STOPPING_FOR_STABILITY
TRACK_INTERFACE
  --离开死区--> 先完成 RESULT_INVALIDATE，再回 SEARCH_INTERFACE 重新决策
STOPPING_FOR_REVERSAL
  --确认停稳并记录屏障--> SEARCH_INTERFACE（require_post_stop_sample）
STOPPING_FOR_STABILITY
  --确认停稳并记录屏障--> SEARCH_INTERFACE（require_post_stop_sample）

任一安全故障 -> FAULT_LOCKED
FAULT_LOCKED --批准复位且安全收容完成--> RESTORE_ORDINARY_PENDING
RESTORE_ORDINARY_PENDING --恢复证据、RAM image和finalize permit就绪--> final fence
RESTORE_ORDINARY_PENDING --物理/证据/prepare等非CLOSED故障--> FAULT_LOCKED
RESTORE_ORDINARY_PENDING --CLOSED写/读回可重试错误--> RESTORE_ORDINARY_PENDING
RESTORE_ORDINARY_PENDING --CLOSED写预算耗尽--> RESTORE_ORDINARY_PENDING [BLOCKED: JOURNAL_CLOSE_STUCK]
final fence --durable CLOSED + 不可失败RAM publish--> IDLE

RESTORE_ORDINARY_PENDING 子相位：
RESTORE_EVIDENCE -> RAM_COMMIT_PREPARED -> JOURNAL_PROVEN
    -> JOURNAL_CLOSING -> final fence 内 CLOSED + 不可失败 RAM publish -> IDLE
```

恢复状态必须分成四类且互不混用：durable journal phase 只包含 `ENTRY_INTENT_GATED`、`ENTRY_RECOVERABLE`、`SAFETY_ACTIVE`、`FAULT_LATCHED_RESET_REQUIRED`、`RESET_AUTHORIZED_RESTORE_PENDING`、`OLD_MODE_RESTORED`、`LATE_INIT_PENDING`、`ORDINARY_PROVEN`、`ORDINARY_PROVEN_AUTHORIZED` 和 `CLOSED`；本次上电 RAM 子相位只包含 `RESTORE_EVIDENCE/RAM_COMMIT_PREPARED/JOURNAL_PROVEN/JOURNAL_CLOSING`；RAM-only 阻塞状态只有顶层 `RESTORE_ORDINARY_PENDING` 下的 `JOURNAL_CLOSE_STUCK`；`CLOSED_TOKEN_READY/RAM_COMMIT` 只存在于 final fence。掉电后丢弃 RAM image，从最后 durable phase 重建。`JOURNAL_CLOSE_STUCK` 不是 restore subphase：tick 返回 `BLOCKED + CLOSE_RETRY_BUDGET_EXHAUSTED`，持续保留 gate/consumer/authority，不形成新的持久 phase 或 operation。

任务：

1. 定义每个状态的入口条件、超时、允许动作、退出条件和故障动作。
2. 在 `Services/Safety/Measure/InterfaceLevel/` 独立实现固定方式 5，只参考现有控制规则，不调用或迁移现有方式 5 函数。
3. 保持全部现有测量为普通测量；`ProcessMeasureCmd()` 已有普通分支的内部顺序和外部可观察行为不变，共享基础设施只允许增加经 golden regression 证明等价的兼容 facade。
4. 在普通执行入口之前增加薄命令 selector 和 ordinary idle admission gate；普通命令继续使用既有完成收尾，安全恢复按 origin 处理：`RUNTIME_ACCEPTED` 退休 safety-start identity，`RUNTIME_PRE_ACCEPT_FAULT` 只消费 typed preaccept context且不发布 completion，BOOT 不制造身份；三者都不共用会改写普通仲裁的收尾。
5. 把安全活动分支放到普通后台任务之前，由主循环协作式调用安全 tick；安全态只运行受控命令入口和批准的 S0/S1 端口。
6. S1 私有 `safety_command_port` 拥有字节组帧状态、`new_command_ready` 兼容存储、raw-frame mailbox、最小 selector、admission word、ordinary owner/write sequence、consumer selector、transport ingress、Begin 正式接受后才存在的 safety-start dispatch/identity、门禁控制事件和启动 spool；它不做完整普通命令语义解析。普通完整 parser、parsed mailbox、pending/active/current和ordinary收尾仍由既有模块持有。Application/S2 只能经 `Safety/Public` 的 `RawFrameReady/TakeFrame/TakeStartCandidate/ReplyAndRetireStartCandidate/RetireStartCandidateOnInvariantFault/TakeControlEvent/ReplyAndRetireControlEvent/RetireControlEventOnInvariantFault` facade 访问 S1 ingress，不能直接读写 `new_command_ready` 或包含 Port 私有头；每个已取 start candidate/control event 必须分别恰好一次走正常 reply-retire 或固定 invariant-retire，且总是本地先退休、再尽力回包，发送失败不重放。每个 ordinary producer 在既有有界命令写临界区内依次执行 TryBeginWrite、写 pending/参数快照和 CommitOrAbort；canonical owner 同时至多一个 open permit，并发 producer 按原临界区顺序串行，嵌套 permit 或反序 finalize 失败关闭。IDLE 时竞争同一 admission word并转 ordinary-owned，已经 ordinary-owned 时仍按现有 last-write-wins/切换/取消语义获准；写后必须 commit，只有确定未写时可 abort，结果不确定保持 ordinary-owned。abort 只形成一次性 `NO_SIDE_EFFECT_ABORT` fact，不能直接发布 IDLE。ordinary 完全空闲时，`PublishIdle` 只消费匹配 owner/generation/last-finalized-sequence 的 tagged `ACTIVE_COMPLETED/NO_SIDE_EFFECT_ABORT` terminal receipt、canonical 无未完成 committed 生命周期事实和 resource fact，拒绝 stale、replay、wrong-producer及并发新 write。
7. CPU3/Modbus 入口按五路状态路由：consumer 为 `PRE_MARKER_CAPTURE_ONLY` 时只执行 manifest 动作 `PRE_EARLY_CAPTURE_ONLY`，把 UART5 raw 字节/错误写入 S1 spool且不解析/应答；`BOOT_GATED_CAPTURE_ONLY` 在 clean 判定后按原顺序形成固定 boot capture，`BOOT_RECOVERY_NO_CANDIDATE` 清 spool/capture并 BUSY/丢弃，`ORDINARY_OWNER` 由 S1 selector 只截获保留的界位安全 selector，未命中 ADU 原样交给 `CPU2::Services/Modbus/hostcommu.c::HostCommuProcess`，`ENTRY/SAFE/SAFE_EXIT/RESTORE/FAULT` 只把完整 ADU 交给 S1 固定缓冲解析器。S1 校验地址、功能码、长度、CRC、共享协议版本和冻结寄存器 allowlist；ENTRY 正式 publish 后和 SAFE 中的首次 CANCEL 返回 `ACCEPTED` 并进入对应退出，SAFE_EXIT/RESTORE 固定返回 `CURRENT_STATE`，FAULT_HANDOFF_PENDING 固定返回 `BUSY(current_state=FAULT_HANDOFF_PENDING)`，FAULT_LOCKED 固定返回 `REJECTED`；只读状态/结果由固定 reader 返回，新的普通开始或安全开始返回 `BUSY(current_state=...)`，重复/维护/调试写请求返回固定 exception且不保存。授权复位只能走独立 API。
8. 实现双路径 Begin、取消和故障锁存。Preflight 只返回调用栈上的四字段值型记录且不占 candidate 槽，Begin 是同一 admission word 的唯一 authority。`IDLE(g)->ENTRY_CLAIMED(g)` 与 `ORDINARY_OWNED(g)->PREEMPT_CLAIMED(g)` 的 CAS 都只是内部 reservation，不是对外正式接受；idle 路径只有 durable `ENTRY_INTENT_GATED` 读回并完成五字段 dispatch/identity、consumer、watchdog和 ENTRY context 的不可失败 RAM 原子 publish 后才返回 `BEGUN_GATED`。ordinary-owned 路径只有 durable preempt intent 读回、关闭新 ordinary permit并在同一短提交发布 `PREEMPTING` 后才正式接受，随后由兼容适配器请求既有取消/停止；tagged terminal、实际停稳、无 pending/deferred/open permit和资源可交接全部成立后才转 ENTRY，超时、失败或完成不确定进入 `FAULT_LOCKED` 且不得恢复被抢占测量。ENTRY/SAFE/SAFE_EXIT/RESTORE/FAULT 中所有开始请求均不形成待执行项；publish 前取消没有 ENTRY context并答 BUSY/退休，只有 publish 后的 ENTRY/SAFE 首次 `CANCEL` 返回 `ACCEPTED` 并形成一次绑定当前 context 的控制事件，SAFE_EXIT/RESTORE 固定返回 `CURRENT_STATE`，FAULT_HANDOFF_PENDING 固定返回 `BUSY(current_state=FAULT_HANDOFF_PENDING)`，FAULT_LOCKED 固定返回 `REJECTED`。S1 分类事件必须携来源、命令 generation、捕获时 domain/context receipt 和不可变分类，transition/S0 提交完整 event并重校当前 context，禁止只传 `event.kind` 或接受换代后的陈旧事件。
9. `SafetyTransition_Tick()` 与 `SafetyInterface_Tick()` 各自返回冻结的正式状态集、`ready_now` 和下一截止时间；两者都必须显式处理 `CONTEXT_REPLACED`（本轮短路并重取 context）和 `CONTEXT_INVALID`（同步 invariant-fault），未知状态失败关闭。只有 `PROGRESS/WAITING` 等获准状态才能把 generation/domain 绑定的 wait ticket 交给事件可唤醒的 S1 时间端口执行有界等待，不能因绕过普通 `HAL_Delay(50)` 而忙循环。
10. UART/CPU3 ISR 只向固定容量 ingress 投递定长 transport event；异步 facade 可以有界识别安全 selector并记录 capture-time `ordinary_context_receipt/generation`，其状态只允许 `IDLE(g)` 或绑定当前 active/pending 身份的 `ORDINARY_OWNED(g)`，但不得发送业务成功或 `BUSY`，也不得读 FRAM、动态分配、格式化日志、取得阻塞锁、重算大 CRC、改变 watchdog、直接取消普通测量或启动 transition。ordinary 主循环以只读 `SafetyInterface_RawFrameReady()` 判断 S1 冻结的 ingress 仲裁头是否为未分类 raw frame，并由 `SafetyInterface_TakeFrame()` 原子取头和最小分类，Application 不直接访问 `new_command_ready`；已分类 candidate 不报 raw-ready，安全 raw 形成 candidate 后下一轮必走 `TakeStartCandidate()`，后到 raw 不得越过。CPU3 candidate 与 raw 并存时按冻结来源优先级和 raw-burst 上限有界仲裁；查询与 take 竞态只以 take 结果为准。在下一次有界命令边界经 Public facade 消费事件一次：capture/current context 必须精确同代且同 owner；`IDLE(g)` 走 direct-entry Preflight，`ORDINARY_OWNED(g)` 走受控抢占 Preflight，换代、已有事务或竞争失败答复 `BUSY/CONTEXT_REPLACED` 并退休。Preflight 取得 `SafetyStartPreflightRecord {command, immutable_args, ordinary_context_receipt, config_and_resolved_timing_receipt}` 值副本，其中 `immutable_args` 是包含业务参数、`source_id` 和 `request_correlation` 的不可变 envelope；随后调用 `SafetyTransition_Begin()`。Begin 对共享 admission word 执行对应 CAS reservation；CAS 失败直接丢弃副本且零存储副作用。idle claim 成功后按 `ENTRY_INTENT_GATED` 路径正式接受；ordinary-owned claim 成功后按 durable preempt intent、关闭新 ordinary permit和 `PREEMPTING` 路径正式接受。intent 确定未提交时释放 claim、发布新 generation并返回 `INTENT_NOT_COMMITTED`；写入结果不确定或可能已提交时保持门禁，建立 `RUNTIME_PRE_ACCEPT_FAULT` typed context并返回 `FAULT_GATED`，不得制造 safety-start identity；durable intent 掉电后执行 `NO_CANDIDATE` 补偿，不重放开始。已经答复的 transport event 不得后来自动执行，ingress 是 transport 解耦缓冲而非命令队列。priority、capacity、overflow、WCET、最坏消费延迟和响应时限进入异步 manifest 与目标板证据。
11. 增加最小安全电源端口，安全态不调用混有日志和普通全局状态副作用的完整 `PowerMonitor_ProcessDeferred()`。
12. 控制核的样本身份只映射 `SensorSafeSnapshot.sample_counter`；`stream_seq` 由 Monitor 校验，`generation` 只做双缓冲一致性读取。稳定结果按互不重复且已通过严格递增/delta 门禁的 `sample_counter` 报告计数，同一快照跨多个 tick 只能处理一次，停止未确认不得累计。
13. S0 保存最后接受的运动方向；`SEARCHING` 中新样本要求相反方向时进入 `STOPPING_FOR_REVERSAL`，进入死区但尚未停稳时进入 `STOPPING_FOR_STABILITY`。两者分别绑定 `CONTROL_REVERSAL` 与 `CONTROL_STABILITY`，只允许同一 `MOTION_STOP` 待决；取消接管同一待决 STOP 并切为取消目的，不重复下发。两者都只在回显同一 STOP receipt 的新鲜实际零速事实后建立 post-stop 屏障、回 `SEARCHING` 并置 `require_post_stop_sample`；stop receipt 的 counter 为 PRESENT 时要求后续 counter 严格增大，为 ABSENT 时由首份合格输入建立 baseline，两分支都要求 sensor/position/motion 三路 capture time 严格晚于 stop 边沿。当前 `TRACKING` 离开死区时先失效结果并回 `SEARCHING`，不直接进入控制停止态；若以后增加 TRACK 直接 STOP，必须同步增加封印的返回状态。屏障满足前绝不重新决策、执行反向命令或累计稳定样本，S1运动端口也独立拒绝未停稳反向。
14. `FAULT_LOCKED` 保持运行域门禁并清除未提交 capture；按 origin 保留待复位对象：`RUNTIME_ACCEPTED` 是正式 safety-start identity，`RUNTIME_PRE_ACCEPT_FAULT` 是 typed preaccept receipt，BOOT 无命令身份。锁存期间所有开始请求均不保存。复位只进入 `RESTORE_ORDINARY_PENDING`，由 S2 协调器按不可变快照恢复原 ordinary 模式。只有 `RAM_COMMIT_PREPARED`、finalize permit 和 final fence 内 durable CLOSED + 不可失败 RAM publish 全部完成后才按 origin 退休相应对象、回 `IDLE` 并发布新 idle generation，不执行任何旧命令。物理/证据/prepare等非 close 故障重新锁存；CLOSED 写/读回可重试错误保留 restore authority/gate/consumer并重试，预算耗尽进入 `JOURNAL_CLOSE_STUCK`，durable CLOSED 后无失败分支。
15. 通用控制事件不接受复位；权限合同冻结前，UART1、CPU3/Modbus 外部复位请求全部拒绝，后续只能经带来源、凭据、nonce 和防重放检查的独立 API。
16. 所有异常路径在 FTTI 内进入已定义安全状态。
17. `SafetyTransition_Begin()` 是唯一 admission authority：先按 `IDLE(g)` 或 `ORDINARY_OWNED(g)` 对同一 admission word 做对应 CAS reservation，再在任何 consumer/session/resource 变化前持久提交并写后校验绑定 preflight digest/source 的 direct-entry 或 preempt intent。CAS 本身不对外接受；idle 路径只有 durable `ENTRY_INTENT_GATED` 成功且同一不可失败 RAM 原子 publish 创建 safety-start identity、五字段 dispatch并切 transition consumer/watchdog/context，才返回 `BEGUN_GATED`。ordinary-owned 路径以 durable preempt intent 提交且新 ordinary permit 已关闭为正式接纳线性化点，同一短提交发布 `PREEMPTING` 后返回接受，普通停止/停稳/资源交接跨后续 tick 推进。正式返回集必须区分 direct-entry 接受、controlled-preempt 接受、`BUSY/INTENT_NOT_COMMITTED/FAULT_GATED/CONTEXT_REPLACED`。CAS 失败不留记录；intent 确定未提交时释放 claim并发布新 generation，结果不确定时保持门禁恢复，publish 前 CANCEL只答 BUSY/退休，publish 后失败只能在门禁内补偿。只有 tagged ordinary terminal、同一 stop receipt 的实际零速、无 pending/deferred/open permit 和资源可交接全部成立后，才冻结完整 ordinary owner/mode/endpoint identity并升级日志为 `ENTRY_RECOVERABLE`，之后才能启动 UART6 barrier；超时、失败或完成不确定直接锁存且不恢复旧测量。
18. `SafetyInterface_Start()` 返回 ACCEPTED 前原子接管 command gate、motion lease、UART6 neutral owner、journal、watchdog domain 和 live ledger receipt，再切 safety consumer并发布 active；`ACQUIRE_RESOURCES` 只重校 receipts，不重新申请或伪造资源。普通域退出状态不能替代实际零速证据，确认前不得写 R65、停 ordinary 传感流、申请 UART6 或发送 HELLO/START。
19. `Safety/Arbiter/safety_resource_ledger.c` 是 resource mask/phase/cleanup obligation 的唯一 writer。S0、S2、Port 只经 Public API 提交带 generation、authority 和物理证据的 fact；任何副作用前先登记 `ACQUIRING + cleanup obligation`，不确定结果转 `UNKNOWN_CLEANUP_REQUIRED`，幂等收容证明中性后才清除。
20. normal exit、entry 补偿、批准复位和 BOOT_RECOVERY 全部只调用 `SafetyInterface_PrepareRestore(exit_snapshot)`。快照身份是按 origin 判别的联合：`RUNTIME_ACCEPTED` 必须携 `safety_start_identity=PRESENT(valid five-field receipt)`；`RUNTIME_PRE_ACCEPT_FAULT` 必须携 `safety_start_identity=ABSENT` 和 `preaccept_entry_intent_receipt=PRESENT(valid typed receipt)`；`BOOT_INIT/BOOT_RECOVERY` 不制造 safety-start identity并按日志/obligation恢复。禁止用零值 receipt 伪装缺席，也禁止把 preaccept receipt 当成正式身份。返回的 `SafetyRestoreAuthority` 必须是 `NO_UART_RESTORE_REQUIRED`、`PROBE_UNKNOWN`、`UART6_RESTORE_CAPABILITY` 或 `ALREADY_ORDINARY_PROVEN` 之一，并绑定 operation/ledger generation、phase receipt 和 authority receipt；S2 不得选择类型、调用内部 primitive、伪造 safe owner或释放不存在的 capability。
21. `PROBE_UNKNOWN` 只允许窄化 probe/neutralize；S2 以旧 authority receipt 调用 `SafetyRestore_SubmitProbeFact()` 提交证据，S1 原子消费并升级/降级为终态 authority，或返回 `RETRY_GATED/FAULT_GATED`。所有 ACK、readback、首帧和 R65 budget permit 均绑定进入前 ordinary endpoint identity `{protocol,address,sensor_id/device_identity_evidence}`；身份不匹配进入维修门禁。
22. ordinary 恢复的全部可失败检查在 `RAM_COMMIT_PREPARED` 前完成，并冻结 immutable RAM commit image。`SafetyTransition_FinalizeRestore()` 只在 finalize permit 有效时进入 `ordinary_finalize_fence`：fence阻止能修改trip/gate/consumer/domain的软件ISR、PendSV和callback，独立硬件inhibit继续有效；CLOSED 生效前的检查/写/读回失败保持门禁。验证 durable CLOSED 后必须在同一 fence 内立即调用不可失败、无到期语义的 `SafetyInterface_CompleteOrdinaryRestore()`。从 CLOSED 线性化点起唯一正式结果是 `COMPLETED`，不能返回失败、跨 tick 暴露 token或重放旧命令；fence释放后的pending fault作为ordinary线性化后的新故障，并在任何ordinary task/producer前收容。
23. `CommitBootInit()` 使用同构的 `boot_finalize_fence`，正式返回集固定为 `COMPLETED/RETRY_GATED/FAULT_GATED/CONTEXT_REPLACED`。FRAM 可用后先只读冻结 previous journal，再在独立不重叠分区写后校验 `BOOT_ATTEMPT_OPEN`；clean init COMPLETE 后冻结 immutable boot image，最终 `BOOT_ATTEMPT_CLOSED` 验证成功即在同一 fence 内不可失败地发布 raw/formal capture image、`ORDINARY_OWNER` 和新的 idle generation，中间不返回调度器。final fence 不把 boot capture 中的界位安全开始直接变成 pending/active；fence 后 raw-first、formal last-write-wins 且查询不消费 formal 的优先级保持，但两槽都先经过同一 S1 selector。安全 selector 必须重新取得当前 `ordinary_context_receipt` 并走完整 Preflight/Begin；clean boot 初始值应为 `IDLE(g)`，若在消费前已由 ordinary producer 合法转为 `ORDINARY_OWNED(g)`，则按当前精确 context 决定受控抢占或 `CONTEXT_REPLACED`，不得沿用启动捕获时的旧 receipt。ordinary 才经兼容 facade 成为既有 pending。marker CLOSED 前合法异步换代返回 `CONTEXT_REPLACED`，调用方立即短路且不使用旧 token；marker 生效后只能返回 COMPLETED。marker 前只允许 `PRE_MARKER_ALLOWLIST` 和最小安全前置；每个 ordinary init step 使用 once-only permit/progress/cleanup obligation。
24. BOOT_RECOVERY 切入时原子清空 raw/formal capture 及 receipt，并进入 `BOOT_RECOVERY_NO_CANDIDATE`。恢复期间 UART、CPU3/Modbus、internal/default producer 只返回 BUSY/丢弃；恢复完成只回 `IDLE` 并发布新的 idle generation，不制造 safety-start identity，也不发布任何 pre-fault、default 或内部候选。
25. S0 是结果 payload/seqlock 唯一 writer，S1 runtime gate 是有效性唯一 writer。新运行帧先把 OPEN 原子切为 reader 不可接受的 `INPUT_PENDING`；首次发布只能用 `CompareAndOpen(expected_closed_receipt, session_receipt, payload_even_sequence, stable_input_receipt, commit_time_receipt)`，TRACK 更新使用 pending/update permit。`valid_until_ms` 使用半开合同 `now < valid_until`，trip-close 与 open 同一 CAS/临界区且总是优先。reader 双读 gate/seqlock，并要求 payload/gate/current receipt 的 boot incarnation 与 session/config/time-domain identity 全部精确相等。
26. 每次复位先经 FRAM typed transaction 取得单调非零、写后校验的 `boot_incarnation_id`；它绑定 gate、payload、跨 CPU bridge frame和握手。CPU3/display 在链路中断或 incarnation 变化时清缓存，完成新握手前拒绝结果；epoch 0、incarnation 不可信或耗尽时 gate 保持 CLOSED。
27. AS5145/TIM1/SPI5 安全位置链采用单 raw-event queue、双 domain consumer。ISR 只记录 raw frame/error、event sequence、domain generation 和同一 64 位时域 receipt；PendSV dispatcher 在 ordinary 域调用原 Encoder facade，在门禁域只调用 Safety Public，由 S1 独立 writer 发布位置双缓冲。退出恢复时一次性把 final safety position receipt 对齐 ordinary Encoder mirror和已消费 queue sequence，未证明对齐不得进入 `RAM_COMMIT_PREPARED`。
28. FRAM 全部生产调用统一迁移到 `SafetyFram_Begin(owner, capability, range, mode, deadline)`、`SafetyFram_Read(transaction, offset, buffer, length)`、`SafetyFram_WriteChunk(transaction, offset, data, length)`、`SafetyFram_CommitAndVerify(transaction, expected_crc/readback_contract)`、`SafetyFram_Abort(transaction)` typed transaction，或经批准的等价 capability-aware 底层实现；本专项冻结为一个实现后不得混用。handle 绑定 owner/class、静态分区、range/mode、domain generation、deadline和一次性 capability；事务不得跨 ISR 返回、主循环 yield 或 domain generation，分块写失败保留 cleanup obligation。boot marker、restore/fault journal、boot-incarnation 双副本计数器、Identity nonce、R65 budget、fault-reset nonce和encoder emergency分区以static assert/扫描证明不重叠；优先级固定为hard-inhibit/fault evidence > open journal/incarnation/nonce/budget >获准emergency > ordinary。门禁边沿开启ordinary-write inhibit且只在最终ordinary RAM commit撤销，普通BUSY/错误语义必须保持。ParamStorage、Motor/Encoder persistence、SensorSafe Identity 等经兼容 facade 进入，只有 Arbiter 和批准的 BSP raw driver可直连。
29. 安全运动的正式 API 冻结为 `SafetyMotion_PrepareCommand(...) -> 预登记 state/cleanup obligation -> SafetyMotion_ApplyPrepared(command_receipt, commit_time_receipt) -> SafetyMotion_SubmitFact(...)` 两阶段合同。`Services/MotorControl/**`、`BSP/Peripherals/src/TMC5130.c/.h` 和所有调试/维护运动入口的可逆 init/config/enable/MOVE/受控 STOP 必须收敛到唯一 capability-aware 正常 raw writer；每个副作在最末端再次检查 hard-trip、motion lease、domain/generation、目标/方向/幅值、deadline 和 command receipt，不匹配时只能调用 hard-inhibit。唯一白名单例外 `MotorHardInhibit_AssertFromIsr()` 只能单调断使能/STOP，禁止反向使能；不得出现第二个正常 writer、第二个 hard-inhibit primitive 或 debug 旁路。
30. entry/restore/fault-handoff operation、permit 和 receipt 必须按 generation 终结；Lock 返回 `RETRY_GATED` 时持续重试。BOOT_RECOVERY/restore 中外部取消或开始请求只返回 BUSY，不替换、二次取消或延长原 deadline。

验收标准：

- 单一固件中只有一条界位安全测量入口，且固定方式 5。
- 状态机所有状态、事件、超时和错误出口可由测试覆盖。
- 普通命令不能抢占、绕过或清除安全状态机的故障状态。
- 安全态不执行普通后台任务、串口副作用分支或普通 FaultRecovery；`RUNTIME_ACCEPTED` 正常退出只退休正式 safety-start identity并发布安全 completion notice，`RUNTIME_PRE_ACCEPT_FAULT` 只关闭 typed context且不产生 completion，BOOT无命令身份；均不调用或清理 ordinary completion/current/pending。
- 安全态 UART 控制入口只经过 S1 原始帧 mailbox 和最小分类器；CPU3/Modbus 五路状态路由逐项验证，CPU2 gated 调用图不包含 `CPU2::Services/Modbus/hostcommu.c::HostCommuProcess`、普通参数提交、日志格式化或 `Application/Src/commands/*.c`，CPU3 同名解析器按独立合同验证。
- 普通 active/pending 时安全开始不进入普通 pending，也不排队；精确匹配当前 `ORDINARY_OWNED(g)` 的单赢家可以持久提交 preempt intent、关闭新 ordinary permit并发布 `PREEMPTING`，随后通过兼容适配器执行既有取消/停止。换代、已有 transition/safety 事务或双来源竞争 loser 返回 `BUSY/CONTEXT_REPLACED`；停止超时、失败或完成不确定进入 `FAULT_LOCKED`，不得恢复被抢占测量。
- ordinary active 状态下新普通命令仍按现有 last-write-wins/切换/取消行为写入既有 pending；一次性 write permit 的 commit、确定未写 abort、结果不确定保持 ordinary-owned，以及 `PublishIdle` 的 owner/generation/last-finalized-sequence/tagged terminal/resource receipt 均通过 stale、replay、wrong-producer、并发新 write、pending 写失败与结果不确定测试。另覆盖初始 IDLE claim -> definite abort -> 新 generation、active completion 后并发 definite abort、abort 后并发 write，以及嵌套 permit/反序 finalize 变异，证明单 open permit、实际写入顺序与 sequence 一致且 abort 不能绕过唯一 `PublishIdle`。
- Preflight/Begin全部未知枚举注入只走固定`INTERNAL_ERROR_GATED` invariant-retire并同步trip；每个已取candidate receipt恰好终结一次，未知值不回包，响应发送失败不残留 ingress、不重投也不重放开始。控制事件同样覆盖 transition/S0 Submit未知枚举、`CONTEXT_REPLACED`到current-state响应映射、重复/陈旧receipt和回包失败；每个已取event receipt恰好一次reply-retire或invariant-retire，本地退休后不得重新提交。
- tick 周期、最大等待、立即 burst、WCET、命令响应抖动和 FTTI 预算可测量，安全早分支不存在无界忙循环。
- Transition/S0 两个 Tick 的全部正式状态逐项覆盖；调用前后异步换代返回 `CONTEXT_REPLACED` 后不再使用旧 receipt/wait ticket，错误 context 返回 `CONTEXT_INVALID` 并同步失败关闭，未知枚举值同样失败关闭。
- 普通测量全量回归通过，旧方式 5 的实现和行为没有变化。
- UART1/CPU3 与普通 producer 竞争同一 idle generation 时只有一个 Begin 原子赢家；CAS loser 没有 record/identity，intent 确定未提交、`RUNTIME_PRE_ACCEPT_FAULT`（identity为ABSENT且typed receipt为PRESENT）和 durable accepted 三分支均可验证。`VALIDATE_CONFIG`/`ACQUIRE_RESOURCES` 期间的首次取消不丢失，退出边沿不存在双 consumer；进入 SAFE_EXIT 后的取消或重复取消只返回 `CURRENT_STATE`。首次 CANCEL 接受后至 restore final commit 的后到普通开始、安全开始和重复请求均 `BUSY(current_state=...)` 且不保存，final commit 发布新 generation 后只接受 fresh resend。
- 正常退出、entry 取消/拒绝、批准复位和 BOOT_RECOVERY 均经 `PrepareRestore()` 类型化 authority、ledger receipt 和模式特定证据对称恢复；主动模式含绑定原端点身份的首个有效帧，interactive/AT/idle 不误等首帧。
- `RAM_COMMIT_PREPARED`、restore/boot final fence、durable CLOSED 和不可失败 RAM publish 的线性化点可由掉电/IRQ/trip 注入证明；CLOSED 后不再返回失败或重放旧命令。
- 两阶段启动在无日志时保持原调用顺序，在各恢复 phase 中只运行 early/restore，remainder 每步只执行一次；late-init 失败或重复提交均不开 ordinary consumer。BOOT_RECOVERY 始终为 `NO_CANDIDATE`，恢复成功不发布 boot capture。
- 普通域完成既有 CANCEL 并发布 `IDLE` 后仍实际运动、反馈不可信或 entry 零速确认超时均失败关闭；零速确认前没有 HELLO/START。
- result gate 的 INPUT_PENDING、半开 `valid_until_ms`、boot incarnation和 trip-close 竞态通过测试；S0 无法直接开门或更新 gate。
- AS5145 raw queue/双 consumer/退出镜像、FRAM typed transaction、“唯一正常运动 writer + 唯一单调 hard-inhibit primitive”门禁均完成静态扫描、并发和故障注入验证。

### W5：SensorSafe 候选产品链路和 UART6 隔离（主批次 C，闭门联调在 E）

目标：在 `production_admitted=0` 下形成真实的 CPU1（DM4）到 CPU2 候选安全输入链路和准入证据；本工作流不翻转生产准入。

任务：

受控集成前置：先冻结 Level/Water `0x02` 候选合同、golden frame、主机测试和静态门禁，同时保持 `production_admitted=0`；仅在专用工程构建中通过独立、编译期封闭且不可由产品命令或量产 UI 到达的候选验证入口运行真实目标链路。该入口不修改/伪造 admission，也不改变产品 `SafetyInterface_Preflight()` 在 admission 为 0 时的拒绝行为。工程旁路、override 和 S3 测试入口不得进入 release 链接产物，目标板证据批准后才允许推进正式生产准入。

候选验证构建合同固定为：S3 Harness 源只放在未被忽略的 `LTD_MAIN_CPU2/SafetyCandidateValidation/`，构建 overlay 只放在 `cmake/safety_candidate_validation/`，目标名为 `cpu2_sensor_safe_candidate_validation`，且仅该目标定义 `SENSOR_SAFE_CANDIDATE_VALIDATION=1`。禁止复用已被 `.gitignore` 排除的 `LTD_MAIN_CPU2/tests/` 或其大小写变体，也禁止 `git add -f`。overlay 使用 exact source manifest，并把 S1 Adapter 与 S3 Harness 分开分类；不得修改产品 `CMakeLists.txt`、`.cproject`、`.ioc` 或 CubeMX 生成区。release 以 source/object/symbol/call graph 证明 Harness、override 和测试入口物理缺席；其它已链接 S3 仍按入口、callback 和函数指针图证明不可达。

1. 为安全运行态增加明确的 SensorSafe 服务入口和会话建立入口。
2. 安全输入经 SensorSafe 独立建立运行流，不经普通传感器驱动表选择。
3. 定义 UART6 安全所有权、AT 配置窗口、超时、抢占和对称恢复规则；恢复依据经 `SNAPSHOT_FREEZE` 冻结的进入前 owner/mode/endpoint identity，不能统一假定主动模式。
4. 安全运行态禁止普通 V4、V3 和 DSM 协议回退；普通运行态保持现有多协议行为。
5. 在 `SensorUart6Owner` 末尾新增独立安全 owner，并实现 stateful barrier、in-flight 台账、有界停接收、清错、静默确认和由 `PrepareRestore()` 签发的类型化 `UART6_RESTORE_CAPABILITY`；`NO_UART_RESTORE_REQUIRED`、`PROBE_UNKNOWN` 和 `ALREADY_ORDINARY_PROVEN` 使用各自受限动作，禁止一律按 safe owner 处理。
6. 固定使用现行线格式 `0x02`、运行帧 `0xA2` 和 DM4 Level/Water 功能 `0x02`；W5/批次 C～E 期间 `sensor_safe_profile_dm4.c` 中所有 `production_admitted` 均保持 0。只有批次 F 在 `validationGate=passed` 后，才允许 Level/Water `0x02` 单项翻转为 1；同表 Density/Viscosity 功能 `0x01` 继续保持 0。界位入口拒绝退役 `0x01`/`0xA1` 及密度/黏度功能 `0x01`，不协商、不回退，也不因共享同一 Profile 文件而连带开放。
7. 完整冻结端点 index/address、device ID、生产 Profile 目录 CRC、Profile 合同/配置 CRC 和 safety-param manifest/CRC；本地 `SafetyInterfaceConfig.config_crc32c/config_epoch` 与线协议 CRC 分域，禁止把前者代作 START 的 `safety_param_crc32`。
8. FRAM 可用后、首次 HELLO 前初始化 SensorSafe Identity 双副本；每次实际 HELLO 前取得一个已由持久化高水位覆盖的非零 `host_nonce`。初始化、预留、耗尽或写后校验失败时禁止 HELLO；尚未进入序列耗尽待决的 HELLO/会话失败使本次测量锁存，完整恢复 ordinary 后只有后续新安全命令可取得新 nonce 建立新流，且任何重启或后续 HELLO 均不得复用旧值。序列耗尽待决或终止锁存不得通过该路径恢复。
9. 会话恢复后重新确认端点身份、Level/Water 合同、三个线协议 CRC、序号和数据新鲜度；本地另行重新确认 config CRC/epoch，epoch 不要求传感器回显。
10. SensorSafe HELLO `host_nonce` 和故障复位授权 nonce 保持两个独立存储与验证域，不复用、不互相派生。
11. SensorSafe Service/Client/Monitor 由同一个 S1 串行 owner 推进；UART ISR/DMA 只投递固定容量 raw event queue。事件绑定 domain/session generation、SOF/complete 同域 64 位 time receipt和 cursor；队列满、半帧、归属不明或 error 无法入队必须同步关 gate并 hard-inhibit，不能静默丢弃。
12. 修改 `sensor_safe_bus.c/.h` 和 `sensor_safe_monitor.c/.h` 的生产合同：16 位本地 `transaction_seq`、32 位 Monitor/receipt generation、result gate epoch和payload seqlock都属于本次 CPU2 `boot_incarnation_id` 生命周期，安全 session或模块重初始化不得清零；16 位序号最后可签值为65534，下一值在发包前失败关闭。UART/SensorSafe ISR队列序号及AS5145 raw-event sequence固定为64位，绑定boot incarnation/domain generation，进入终止区前停止enqueue并失败关闭，不能靠容量取模低位或session重置规避ABA。
13. 外部 `stream_seq/sample_counter` 的基线只属于冻结的 `{device identity, new host_nonce, SensorSafe session, START transaction, stream_active_at}` 新流身份：每个批准新流的 `stream_seq` 首帧为1，`sample_counter`首帧为任意非零批准值，同一流严格递增且禁止重置/回绕。未进入序列耗尽待决的非耗尽故障，只能在完整恢复 ordinary 后由后续新安全命令取得新 host nonce 建立新基线；本次测量锁存后不得原地换 nonce 重建流。接受任一最后正常值后，下一帧、到期、STOP/失效或重新 Arm 均失败关闭，ordinary 恢复、新安全命令、新 nonce、新 HELLO 和会话/模块重初始化都不得重建基线。首运行帧还必须满足 `rx_sof_time >= stream_active_at` 且 `rx_start_event_seq > start_commit_event_seq`；完成回调晚到不能洗白 START 前已入队或首字节过早的帧。每个校验通过的新运行帧在发布 sensor receipt 前先把结果 gate 从 OPEN 转 `INPUT_PENDING`。
14. V4 handoff 在改变 R65 前提交双副本恢复日志，并在每次可能写前持久预留一次单调写预算；read-before-write 且相同值不写，ACK 不确定/掉电仍计消耗，重启不回退。entry 先取得 `SNAPSHOT_FREEZE`，拒绝新 permit并等待旧 permit/ACK/readback 到终态，再把 owner/mode/R65原值/endpoint identity写入 `ENTRY_RECOVERABLE`。
15. 现有在役设备不能假设“历史 R65 写次数为 0”。commissioning 必须按 `device_identity_evidence` 建立独立 lifetime record，并冻结一种批准策略：导入可追溯生产/维修已用次数；或从供应商寿命上限扣除经论证的历史最坏写入量后只开放剩余预算；无法证明上界时保持功能关闭，直到换成新身份传感器或执行经批准、可追溯的维修初始化。新身份建立独立记录，旧身份保留审计；FRAM丢失、固件降级、身份不匹配或维修工具不得清零、转借或合并预算。commissioning receipt、策略版本、保守扣减量和批准来源必须持久化并参与每次 permit 校验。
16. 恢复原主动模式时严格校验绑定同一 endpoint identity 的目标值、ACK/readback、本地 DMA 和首个有效帧；interactive/AT/idle 使用各自原值、静默、owner和本地状态证据，不误等主动首帧。身份不匹配进入维修门禁。
17. 上电在 ordinary consumer/UART 开放前读取 previous journal并冻结 receipt、建立独立 `BOOT_ATTEMPT_OPEN`，再重建 BOOT_RECOVERY；覆盖 R65 写前、待 ACK、待静默、SensorSafe 中、恢复写原值、待首帧、`RAM_COMMIT_PREPARED`、`ORDINARY_PROVEN` 和 final fence各边沿掉电。BOOT_RECOVERY 始终保持 `NO_CANDIDATE`。

受控目标板集成门禁：候选合同冻结且 `production_admitted=0`，专用工程入口不可由产品命令到达，启动/异步 manifest、目标链路和普通回归证据通过；这只授权收集目标板证据，不授权量产功能。

最终准入所需验收项（仅批次 F、`validationGate=passed` 后执行）：

- 最终量产 Safety Input 入口可以调用 SensorSafe Service，且仅 DM4 Level/Water `0x02` Profile 在最终量产镜像中完成生产准入。
- 安全通信建链失败、会话丢失、重放和数据陈旧均进入规定安全状态。
- 安全运行态不存在静默协议降级路径。
- HELLO 和 START 所需的 `SensorSafeEndpointConfig` 字段全部可由已批准配置构造，且各 CRC 的生成、传递和比较关系有测试证据。
- Identity 双副本恢复、区间预留、单调消费、重启跳段、FRAM 故障和耗尽测试通过；任何失败路径均没有 HELLO 发送。
- Bus/Monitor 的 65534/65535、generation terminal 值、deadline equality、陈旧 response、SOF 边沿、ISR 队列满/半帧和 context 换代均失败关闭；本地计数按 boot incarnation 连续且不随 session 清零。未进入序列耗尽待决时，线协议 `stream_seq/sample_counter` 只在新 host nonce + 新流身份建立新基线；接受最后正常值后，下一帧、到期、STOP/失效、重新 Arm、ordinary 恢复和新 HELLO 都不得绕过终止锁存。
- R65 `SNAPSHOT_FREEZE`、端点身份绑定、既有设备寿命迁移、更换设备独立策略和各 phase 掉电恢复通过评审与测试；没有历史写次数证据时功能不会被错误开放。

### W6：验证、证据和发布门禁（主批次 F）

目标：证明隔离规则持续有效，并建立可追踪证据。

验证范围：

- 单固件各获批 `BUILD_IDENTITY_RECEIPT` 的构建、最终源码清单和安全调用闭包；`build_identity_receipt_hash` 只绑定规范化 CMake/CubeIDE 输入身份，`BUILD_ARTIFACT_RECEIPT/artifact_receipt_hash` 再绑定 ELF/MAP/HEX、构建日志、async manifest、四路启动兼容回执集合和规范化测试证据索引；`planned_build_identity_set_hash` 证明所有计划身份包均已覆盖。
- API 和依赖方向静态检查。
- 传感器安全通信协议 golden frame、主机测试和静态分析。
- 安全状态机单元测试和状态转换覆盖。
- 参数非法写入、掉电和双副本恢复。
- CRC 错误、位翻转、截断、重放、乱序、旧会话和配置漂移。
- SensorSafe Identity 双副本冲突/损坏、nonce 预留写失败、耗尽、重启和 HELLO 失败后不复用，以及会话 nonce/复位 nonce 跨域误用。
- SensorSafe Bus/Monitor 的 transaction/stream/sample/generation 终止值、65534/65535、SOF、半开 deadline、陈旧 response和固定 ISR 队列故障。
- AD5421 写失败、诊断失败和回读不一致。
- 继电器命令与 NO/NC 反馈不一致。
- 电机停止失败、编码器异常、主循环卡死和看门狗投票缺失。
- 运动中换向未先停稳、停止确认超时、方向反馈不符和端口反向门禁拒绝。
- RESTORE/BOOT_RECOVERY 的 `PrepareRestore()` 类型化 authority、ledger receipt、`RAM_COMMIT_PREPARED`、finalize permit/final fence、durable CLOSED 后不可失败 RAM publish、两阶段 once-only init、`NO_CANDIDATE`、producer 并发及各关键 phase 掉电。
- R65 `SNAPSHOT_FREEZE`、endpoint identity、既有设备寿命迁移、写前预算/防回退/介质寿命和更换设备独立策略。
- FRAM `Begin/Read/WriteChunk/CommitAndVerify/Abort` 全 writer、分区不重叠、BUSY兼容、emergency reservation、PendSV、掉电、饥饿和优先级反转。
- result gate 的 CLOSED/INPUT_PENDING/UPDATING/OPEN、`valid_until_ms` 半开期限、boot incarnation、trip-close优先、payload seqlock和跨 CPU cache清除。
- AS5145/TIM1/SPI5 raw event queue、双 domain consumer、位置 delta/时间/代次校验和 safe-final -> ordinary Encoder mirror 对齐。
- `Services/MotorControl/**`、TMC5130 和 debug/maintenance 运动入口只有一个 capability-aware 正常 writer；另有且仅有一个只能断使能/STOP的 `MotorHardInhibit_AssertFromIsr()`。末端 hard-trip/lease/domain 二次门禁、第二writer/primitive及反向使能旁路变异测试稳定失败。
- reset 到首个 TIM4 中断、`PRE_MARKER_ALLOWLIST`、四路 UART Init2 capture-only、spool overflow、clean 无缝转交、BOOT_RECOVERY 丢弃、恢复日志检查和 `App_Init()` 卡死的 boot gate 竞态；Begin 已原子提交后的 S0/transition/restore 心跳停止时 result gate 同步关闭、ISR-safe 停机和 IWDG 停止刷新；ADC、全部 DMA、SysTick/PendSV/USART 和 fatal exception 逐项验证陈旧事件不得跨域执行，四路启动通信不得新增静默窗口、丢帧、重试或超时差异。
- durable journal、RAM-only restore subphase 和 final-fence transient label 的逐边沿掉电测试；掉电后不得恢复 `RAM_COMMIT_PREPARED` image，`JOURNAL_CLOSE_STUCK` 只映射到 `BLOCKED + CLOSE_RETRY_BUDGET_EXHAUSTED`。
- whole-image 干扰清单、全部 DMA 目标、object/symbol 输入 section 分类、共享 MSP/PSP/异常栈上界/水位/canary、异常路径、S3 release 不可达和 Public 值复制边界；不以目录、`static`、输入 section 或共享栈冒充硬隔离或专用栈。
- 真实 DM4、长线、噪声、9600 bps 时序、目标板和系统级故障注入。

每项证据应记录固件版本、共享协议版本、Git 提交、工具链、配置身份、测试前提、注入条件、观测点、预期安全状态、结果和未覆盖风险。

## 7. 当前最应该执行的工作

当前用户未接测试台，并已允许先做离线软件集成。先补全四路候选，再同步 CPU2/CPU3 菜单、共享契约、参数校验和启动拒绝路径；拒绝须发生在影响普通测量及输出之前，`production_admitted=0` 不变。A0、受控目标板、validation 和 release 仍按原依赖顺序验收，缺少的实物证据不得以离线代码代替。

在不改变上述门禁顺序的 host-only 候选研究中，“两阶段 ResultPort + publication coordinator”代码缺口已经关闭：Prepare 冻结并校验全部提交输入，Commit 重验后只在最后一步消费能力并推进 owner；成功成组输出 OPEN gate 与新 committed slot，已提交故障成组输出关闭 gate 与原 slot。pipeline 严格验证已经完成；完整 checker 对本轮 4 个当前 CMake 双轴身份分别通过定向 ARM 编译、依赖/导出清单、对象闭包和最终 ELF/MAP 检查，绑定 `source_hash=bc5c012e198593f40cfa146395c4dcc567d49695287160bd9853b70ebaf7001d`。两个 CMake 交叉轴已具备本轮当前预处理和最终 ELF/MAP 结论，但只作稳健性观测并按计划范围排除；4 个 CubeIDE schema 4 记录也已形成当前对象/MAP闭包，但不承载本段 CMake 专属的预处理和最终 ELF 符号结论。这些本机分层证据不等于单次正式产物回执。以上研究仍不得改产品入口、普通测量、CubeMX、A0 状态或 `production_admitted=0`；产品 authority、真实端口、并发/ISR/DMA 所有权和目标板原子性继续保持开放。

原因如下：

1. 用户已明确要求运行时切换、单一安全测量和现有测量不受影响，多产品构建不是当前路径。
2. 现有方式 5 深度依赖普通全局状态和普通服务，直接复用无法满足安全调用闭包。
3. SensorSafe DM4 Profile 生产准入仍关闭；主机候选不计为批次 B 正式门禁通过。允许新增明确返回未准入的产品命令及只读状态，禁止因此接通真实 SensorSafe、安全运动、过程结果发布或恢复动作。
4. 新代码放入 Services 可以保持 CMake、CubeIDE 和 CubeMX 生成边界不变；受控目标板集成/产品发布所需异步隔离若获批，只按机器 manifest 在现有 USER CODE 区接入逐项批准的启动/异步/fatal-exception 单行 facade并逐项重生成验证，不修改 `.ioc` 或 USER CODE 区外。

### 7.1 A0 通过后的派生执行清单

本清单保留 A0 -> A -> B -> C -> D -> E -> F 的正式验收依赖及 JSON `batchOrder/gateOrder/batchGateMapping`，不再将其解释为禁止提前编写离线代码。提前工作按[实施记录原第 1.3.6 节](界位安全测量实施与验证记录.md#legacy-1-3-6)授权限定，不提前标记任何门禁通过。

1. 批次 A：冻结界位命令、CPU2/CPU3 枚举和实现白名单、共享协议版本、方式 5 参数、界位结果坐标合同、运动边界、故障动作、复位条件和 Public ABI。
2. 批次 B：只建立最小 `Services/Safety/` 纯状态机、固定方式 5 控制核、配置/输入/结果快照、Public/Internal 边界和 fake ports；FRAM、R65、journal、watchdog 只冻结接口，不做真实适配。
3. 批次 B：建立双向 include、调用图、ELF/map/nm 和禁止符号门禁；S2/S3 只可调用 Safety Public，并固化普通测量 golden 基线。
4. 批次 C：接入经过 A0 证明可行的 SensorSafe Bus/Monitor、UART6 barrier/typed restore authority、R65 snapshot freeze、电源、两阶段运动、AS5145 独立位置链、时基、result gate 和 boot recovery 端口。
5. 批次 D：增加 safety selector、IDLE 直接准入、ORDINARY_OWNED 受控抢占、协作式 tick 和 final-fence 恢复；抢占先 durable intent/关闭新 ordinary permit/发布 `PREEMPTING`，再经兼容适配器停止普通测量并取得完整交接事实，失败或不确定完成锁存。ENTRY/SAFE/SAFE_EXIT/RESTORE/FAULT 与 BOOT_RECOVERY 仍不排队。clean `BOOT_GATED_CAPTURE_ONLY` 为保持既有启动捕获语义而保留的唯一例外：只保存既有 raw/formal boot capture，final fence 后仍须重新取得当前 ordinary context receipt 并走完整 Preflight/Begin，不能直接成为 pending/active。
6. 批次 E：完成 CPU2/CPU3 闭门产品集成、协议/升级降级和全异步域验证，`production_admitted` 仍为 0。
7. 批次 F：完成 validation、Level/Water 单项 admission、最终镜像、真实 UART1/CPU3 入口和 release gate；每批都复跑其影响范围内的 CubeMX、获批构建身份和普通回归。

### 7.2 第一轮完成和受控集成入口定义

满足以下条件后，只允许进入受控目标板集成和后续证据阶段；这不是产品安全功能开放门禁，生产功能仍保持关闭。产品开放的唯一判据是专项方案第 18 节以及 JSON 矩阵 `releaseGate` 全部通过，不能用本节替代待冻结决策、CPU2/CPU3 协议同步、真实 DM4/机械/长线/干扰/故障注入、R65 寿命/掉电恢复、独立心跳/IWDG 门禁、FTTI 证据和残余风险批准。

- 每个安全入口的传递依赖都有明确分类和准入理由。
- 安全闭包不包含 S2/S3、普通协议回退或普通测量符号。
- 普通代码只能经 Public API 请求或读取安全快照。
- 越界文件、头文件或调用会导致自动检查失败。
- SensorSafe DM4 Level/Water `0x02` 候选合同、golden frame、主机测试和静态门禁已冻结；`production_admitted` 仍为 0。
- 目标板仅通过不可由产品命令、普通通信或量产 UI 到达的专用工程入口运行候选合同；该入口、override 和 S3 测试入口不在 release 链接产物中。
- 机器异步 manifest 无未分类入口，获准 USER CODE facade 通过重生成验证；目标板证据将作为后续 production admission 的输入。
- 当前普通测量行为完成全量回归，未因安全功能产生已知变化。
- CubeMX 重生成及 CMake/CubeIDE 构建验证通过。

### 7.3 2026-10-10 SensorSafe Profile 强类型解码状态

SensorSafe Profile 合同已删除通用解码函数指针和 `void *decoded_payload` 接口。当前注册表只包含 DM4 候选合同；Service 在四元组查找成功并精确确认 DM4 传感器类型后，直接调用 `SensorSafeProfileDm4_DecodePayload()`。同步删除 DM4 generic wrapper、五个 host synthetic Profile 的空解码回调和对应合同字段。强类型 DM4 payload、线格式、错误码、状态机及对外 Service API 不变。

后续整改已消除上述无类型上下文：transport 平台句柄改为不透明 `SensorSafeTransportPlatformContext *`，Bus 快照失效上下文固定为 `SensorSafeMonitorContext *`，Transport 违规上下文固定为 `SensorSafeBusContext *`。不完整结构声明避免 Core/Transport 反向依赖完整 Runtime 组合类型；Transport 违规仍先禁用自身并同步锁存 Bus，相同原因的已失效 Monitor 不重复推进代次。`CPU2-DEV-2026-003` 已按代码整改消除并由静态门禁拒绝回退，但正式 MISRA 工具、真实 UART6 和目标板证据仍未完成，本状态不构成 MISRA 正式符合声明。

本轮协议契约、CPU2 集成、主机行为测试、普通传感器架构和故障合同检查均通过；完整 checker 对当前 4 个 CMake 双轴身份分别完成定向 ARM 编译、符号/重定位、对象闭包和最终 ELF/MAP 检查，绑定 `source_hash=bc5c012e198593f40cfa146395c4dcc567d49695287160bd9853b70ebaf7001d`。两个交叉轴已并入本轮当前 CMake 结论，但按计划范围排除；四个 CubeIDE 身份也已形成当前对象/MAP闭包，但未获正式批准。这些分层本机结果不等于正式产物回执，只证明当前候选实现和 4 个当前 CMake 双轴身份的证据没有发现回归；A0、Decision 20 正式 binding、目标板验证、MISRA 工具证明、SIL 认证和 `production_admitted=0` 状态均未改变。

## 8. 任务依赖和实施原则

六级门禁的状态语义统一为 `blocked_not_satisfied/passed`；“完成”或“关闭证据项”不得写成关闭门禁。后继门禁只有在全部前置门禁为 `passed` 且本级证据按 `planned_build_identity_set_hash` 覆盖每个计划身份、由各自 `artifact_receipt_hash` 绑定后才能置 `passed`，任何输入变化均重新回到 `blocked_not_satisfied`。

```text
feasibilityGate：构建身份/UART时序/CubeMX重生成/持久化零影响可行
    -> requirementsFreezeGate：批次 A 冻结安全边界、命令/参数/故障动作和 Public ABI
    -> nextGate：批次 B 完成安全闭包骨架、独立状态机、固定方式 5 和普通回归基线
    -> 批次 C：SensorSafe 与平台端口接入
    -> 批次 D：运行时分流和资源切换
    -> controlledTargetIntegrationGate：production_admitted=0 的专用工程目标板验证
    -> production_admitted=0 的 CPU2/CPU3 闭门产品集成与协议/boot-incarnation/升级降级验证
    -> validationGate：完整静态、故障注入、普通回归和系统证据
    -> Level/Water 单项生产准入
    -> 重新生成最终量产镜像与 hash，复验 UART1/CPU3 真实产品入口及 release 物理缺席
    -> releaseGate：生产安全功能开放
```

- 每个主批次保持各获批构建身份可构建、普通测量按自身 identity 执行，并由对应 `BUILD_ARTIFACT_RECEIPT` 绑定产物/manifest/启动回执集合/测试；门禁证据同时引用匹配的 `build_identity_receipt_hash` 与 `artifact_receipt_hash`，不得只绑定 input identity。`planned_build_identity_set_hash` 中的身份包必须全部覆盖，批次内变更应有明确回退点，证据不得只按 Debug/Release 名称合并。
- 先建立接口、门禁和独立实现，再接入运行入口，不迁移或重写现有普通测量系统。
- 共享底层驱动只有在接口受控、调用者受限并完成偏离评估后，才能进入安全基线。
- 任何临时兼容入口都必须有删除条件、责任人和目标版本，不能成为永久旁路。
- 构建、静态检查和主机测试只能证明对应软件活动，不代替目标硬件和 SIL 认证证据。

## 9. 主要风险

| 风险 | 影响 | 控制措施 |
| --- | --- | --- |
| 安全边界未冻结就接入代码 | 反复拆分，安全范围持续扩大 | 先批准专项需求、范围矩阵和禁止依赖 |
| 只按目录分类 | 文件移动后仍可通过全局变量和底层接口越权 | 同时控制构建、API、数据所有权和硬件写权限 |
| 一次性重写 | 引入大范围行为回归且难以定位 | 独立新增安全实现，每阶段保持普通测量回归 |
| 安全与普通协议自动回退 | 安全链路失效后继续输出可信结果 | 安全运行态禁止降级并进入故障锁存 |
| boot/entry/restore/safety 仍只按定时中断喂养 | 门禁流程或安全任务失效无法被发现 | Begin 提交后的这些域改为 generation/heartbeat/progress/deadline 联合门禁；未接受安全请求的 ordinary 域第一版保持现有刷新语义，完整 ordinary 健康投票另立长期治理 |
| 启动默认落入 ordinary 喂狗 | `App_Init` 或恢复日志检查卡死仍无限喂狗 | watchdog 零初始化为 BOOT_GATED，有限 grace 后停机并停止喂狗 |
| marker 前 generated init 或异步入口已有副作用 | 恢复日志尚未冻结就启动 ordinary producer/资源，或为门禁延迟 UART 而破坏普通启动行为 | 冻结 `PRE_MARKER_ALLOWLIST`；默认 `PRE_EARLY_SUPPRESS`，四路 UART 仅允许固定 S1 `PRE_EARLY_CAPTURE_ONLY` spool并做无缝转交/golden trace；任一安全或零影响证据不足均保持关闭 |
| R65 持久写和半事务掉电 | 写寿命耗尽或重启后传感器留在交互模式 | read-before-write、双副本 phase 日志、BOOT_RECOVERY、切换频率/寿命门禁 |
| 既有设备历史 R65 写次数未知 | 把未知历史当作零会高估剩余寿命 | 身份绑定迁移记录、保守扣减；证据不足时关闭功能、换件或维修授权初始化 |
| durable CLOSED 后仍执行可失败动作 | 已清日志但 ordinary RAM 状态未一致 | `RAM_COMMIT_PREPARED` 预校验和 final fence；CLOSED 后同步不可失败 publish，不暴露 token |
| FRAM 多 writer/抢占和分区重叠 | journal、nonce、位置保存相互破坏 | 全 writer typed transaction、静态分区断言、优先级和 ordinary-write inhibit |
| 陈旧 SensorSafe/位置/运动事件跨域发布 | 旧帧或旧位置重新打开有效结果 | generation/epoch receipt、固定 ISR 队列、SOF/半开 deadline、INPUT_PENDING和trip-close优先 |
| 调试代码仍参与单固件链接 | 意外入口、回调、函数指针或数据写入仍可能干扰 | release 中从入口/命令/callback/函数指针图证明 S3 不可达，并纳入 whole-image、DMA、栈和故障注入；若评审要求物理排除，另立获批构建方案 |
| 单地址空间中的越界写、错误 DMA 或栈破坏 | 可绕过逻辑 API/receipt 边界并损坏安全状态 | linker section/map、DMA 范围、栈水位/canary、异常和越界注入形成整机证据；强空间隔离要求另立 MPU/非特权或链接排除设计 |
| 非安全通信修改共用参数 | 未落盘、重载旧镜像、单槽或会话中途变化可能影响安全动作；代码门禁若在真实并发、FRAM Busy或启动时序下失效，仍可能发布不一致参数 | 只从最近一次 A/B 两槽均经读取、结构、CRC及目标内容一致性确认的提交镜像构造启动快照；pending、重载未重建或降级均拒绝，构造后复核源封印、generation 和 CRC，会话内冻结。加载三态、启动/停机维护空闲门禁、FC03/全部FC10 Busy、TIM4暂停、未完成保存拒绝、提交前上下文/代次原子复核、候选CRC重建、匹配槽零写、有效源最后写、未知槽零写保护和同步保存Busy保留均已实现；产品接入前补齐目标板并发、真实FRAM故障/写序、启动I/O及硬停实际时长和继电器保持证据，安全域并发写入再由admission仲裁禁止 |
| 日志阻塞安全动作 | 故障时安全状态进入延迟 | 安全动作先行，日志异步消费快照 |

## 10. 关联资料

- [界位安全测量需求与实施方案](界位安全测量需求与实施方案.md)
- [CPU2安全相关模块清单](CPU2安全相关模块清单.md)
- [CPU2安全版与现场版双版本架构方案（长期参考）](CPU2安全版与现场版双版本架构方案.html)
- [CPU2目标系统架构整理文档](CPU2目标系统架构整理文档.html)
- [ER02 软件架构设计编制工作包](ER02软件架构设计编制工作包/README.md)
- [传感器通信协议资料](../../01_协议与寄存器/传感器通信协议/README.md)
