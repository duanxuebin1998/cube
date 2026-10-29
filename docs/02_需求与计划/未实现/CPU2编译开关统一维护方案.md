# CPU2编译开关统一维护方案

更新日期：2026-10-28
状态：第一、二步已落地；第三步已移除 14 个台架专用源文件的整文件重复条件。13 项开关集中到公共配置头，4 项构建/测试身份保持专用入口；两个 Debug 目标在本轮一次干净构建中链接成功。
适用范围：CPU2 当前源码及测试中的 17 个自定义功能、调试开关。芯片型号、HAL 模块、头文件保护、协议常量和安全冻结值不在本次整理范围内。

## 1. 目标与推荐做法

将当前分散的开关整理为三个维护区域：**构建入口负责选择程序用途，公共配置头负责产品选项和日志，测试目录负责模拟与故障注入。**保留已有模块、文件名称和调用关系，先集中维护，再逐项减少没有长期价值的条件分支。

推荐先落地的最小结构是：**一份配置头、现有构建入口、一份维护清单。**不新建配置管理服务、不增加运行期模式切换、不引入新的启动门禁，也不为这次整理搬动目录。

实施分为“保持现有行为的归并”和“明确改变行为的收敛”，两者分开记录。第一步保留 12 项原取值、存在性语义和业务分支；第二步统一串口策略，明确改变了原 CubeIDE Release 的缺省接收行为。当前 `production_admitted=0`、正式准入、冻结值、信任根及测试期望保持原状态；宏整理不替代正式安全测量的投运条件。

## 2. 配置应该在哪里维护

下表中的公共配置头已经创建并通过相对路径接入。第二步补齐 CMake 的 Debug 身份，沿用 CubeIDE 原有的 Debug 身份；未增加 CubeIDE 包含路径或新的构建目标。

| 维护入口 | 管什么 | 不放什么 |
| --- | --- | --- |
| `LTD_MAIN_CPU2/CMakeLists.txt` | 普通 Debug、Release、独立台架 Debug 的目标选择、源文件清单及构建身份 | 分散的模块日志默认值、传感器资格或设备实物状态 |
| `LTD_MAIN_CPU2/.cproject` | CubeIDE 普通 Debug/Release 的构建身份与包含路径，与公共配置保持一致 | 第二份产品选项、第二份日志默认值；本轮不新增 CubeIDE 台架目标 |
| `LTD_MAIN_CPU2/Services/cpu2_build_config.h` | 已集中 13 项：产品选项、日志选项和由 Debug 身份推导的串口命令接收策略 | 工程/模拟/故障注入入口的默认定义，CRC、超时冻结值、校准和资格数据 |
| `LTD_MAIN_CPU2/tests/safety/CMakeLists.txt` | 电脑 RAM 联调和安全单元测试所需的目标定义 | 影响正式固件的全局编译定义 |
| `LTD_MAIN_CPU2/tests/safety/sensor_simulator/CMakeLists.txt` | 电脑传感器模拟器所需的协议实现与模拟定义 | 实板运动、继电器和电流输出资格 |
| 本文第 4 节清单 | 开关用途、当前值、实现负责人对应的模块、最终去留和退出条件 | 可执行配置的第二份来源 |

配置头放在既有 `Services/` 根目录，便于共用模块使用，避免让底层服务为读取配置依赖 `Application/`。只由实际使用开关的自有模块显式包含，不向全部 HAL/CMSIS 文件强制注入。

```mermaid
flowchart TD
    A[构建入口选择用途] --> B[普通 Debug 或 Release]
    A --> C[独立台架 Debug]
    A --> D[电脑模拟或测试]
    B --> E[公共配置头：产品选项与日志]
    C --> E
    B --> F[共用产品功能]
    C --> F
    D --> F
    C --> G[台架适配和维护入口]
    D --> H[RAM适配、模拟器、测试辅助]
```

## 3. 先保持的构建边界

“未定义”与数值 `0` 不混用。下表描述 CMake 现有入口需要继续保持的关系，不表示未来正式安全功能已经获准启用。

| 构建用途 | 工程宏 `CPU2_INTERFACE_LEVEL_ENGINEERING` | 模拟宏 `CPU2_INTERFACE_LEVEL_SIMULATION` | 测试宏 `SAFETY_RUNTIME_VALIDATION_HOOKS` | USART1 命令接收 |
| --- | --- | --- | --- | --- |
| 普通 Debug 固件 | 未定义 | 未定义 | 未定义 | `1` |
| 普通 Release 固件 | 未定义 | 未定义 | 未定义 | `0` |
| 独立安全界位台架 Debug 固件 | `1` | 未定义 | 未定义 | `1` |
| 电脑 RAM 测量联调 | 未定义 | `1` | 未定义 | 不适用 |
| 电脑 DM4 传感器模拟器 | 未定义 | `1` | 未定义 | 不适用 |
| 经安全测试公共创建函数建立的单元测试目标 | 未定义 | 未定义 | `1` | 不适用 |

`BASELINE_BUILD` 只用于需要旧基线对照的专用测试编译；当前普通固件、模拟器和常规构建入口不应顺带定义它。

工程目标继续保持 Debug 限定及 `EXCLUDE_FROM_ALL`。编译定义按目标设置，沿用 `target_compile_definitions(... PRIVATE ...)`；不能上移成影响整个目录的全局定义。若将来提取共用库，库与调用者必须使用一致的接口条件，不能只给调用者定义宏。

### 3.1 CubeIDE 与 CMake 的统一串口策略

调整前，CMake 显式设置普通 Debug 接收命令为 `1`、Release 为 `0`；`.cproject` 的 Debug 有 `DEBUG` 标记，Release 没有。CubeIDE 未显式声明 `CPU2_USART1_COMMAND_RX_ENABLED`，原 `serial_command.h` 的缺省值为 `1U`，因此在没有外部覆盖的情况下，CubeIDE Release 也会开启接收。

**第二步已统一为 Debug 开、Release 关。**公共配置头依据同一 `DEBUG` 身份推导数值；CubeIDE 沿用已有身份，CMake 按 `CPU2_BUILD_VARIANT` 为普通/台架 Debug 提供 `DEBUG`，Release 不提供。CMake 的业务数值定义和旧头文件兜底已移除，`serial_command.h` 通过相对路径包含公共配置头。

这一步按用户同意后的方案继续实施，单独记录 CubeIDE Release 从原缺省开启变为关闭的差异；CMake 两类固件原有的开/关关系保持。`.cproject` 文件未修改，USART1 日志发送与 UART6 传感器通信未改。当前仅完成两个 CMake Debug 目标的编译链接，Release 和 CubeIDE 构建及运行回归留在最终验证阶段。

## 4. 17 个开关的统一维护清单

“当前”指本次读取源码中的定义及构建默认情况；未实测的固件镜像不据此宣称配置一致。维护归属按模块填写，具体执行人可沿用对应模块负责人，无需为开关单独建立审批组织。

### 4.1 构建与测试隔离 5 项

| 开关 | 当前用途及状态 | 维护归属 | 第一阶段 | 最终处理及退出条件 |
| --- | --- | --- | --- | --- |
| `CPU2_INTERFACE_LEVEL_ENGINEERING` | 仅独立 Debug 定义为 `1`；控制台架入口及一部分测量、恢复接线 | CPU2 构建与界位测量 | 身份不变；已移除 14 个台架源文件的重复外层判断，头文件及共用分支保留 | 将真正产品功能迁入正式模块后继续缩小范围；整文件隔离复用构建清单，交叉接口确有需要才留宏 |
| `CPU2_INTERFACE_LEVEL_SIMULATION` | RAM 联调、电脑传感器模拟器定义为 `1` | 测试及模拟器 | 保留目标私有定义 | 电脑模拟长期保留，正式固件不定义；不复制第二份协议或测量算法 |
| `SAFETY_RUNTIME_VALIDATION_HOOKS` | 测试目标定义为 `1`，源码按“是否定义”开放内部辅助接口 | 安全测试 | 保留当前定义方式，不放入公共默认配置 | 测试长期保留，正式固件不定义；不能改成定义为 `0` |
| `BASELINE_BUILD` | FRAM 仲裁测试按是否定义选择基线兼容代码 | FRAM 测试 | 留在测试范围 | 仍需旧基线对照则保留；相关对照用例正式退出时一起删除，不改期望值绕过用例 |
| `CPU2_USART1_COMMAND_RX_ENABLED` | 已在公共头按 `DEBUG` 推导：Debug=`1`、Release=`0`，两种构建入口共用 | 调试串口与构建 | 第二步已移除旧头文件兜底和 CMake 数值定义 | 保留此产品/调试边界；关闭的是命令接收，必要诊断发送保持原样 |

### 4.2 产品功能与临时行为 4 项

| 开关 | 当前值与作用 | 维护归属 | 第一阶段 | 最终处理及退出条件 |
| --- | --- | --- | --- | --- |
| `ENABLE_SINGLE_POINT_MONITORING_PROTOTYPE` | `0U`；开启后固定点监测发布虚拟测量数据 | 固定点密度测量 | 保持 `0U`，原名迁入公共配置头 | 正式程序使用真实数据；演示代码按需留在测试侧，演示调用移出产品路径后移除该开关 |
| `GB_COMPARE_USE_STANDARD_DENSITY` | `1`；选择标准密度，另一分支使用工况密度 | 密度测量 | 保持 `1`，只集中定义 | 产品需求确定长期只用标准密度且没有依赖另一分支的有效构建时，保留标准密度算法，删除选择开关及废弃分支 |
| `MOTOR_LINEAR_SPEED_COMP_ENABLE` | `1`；运行中刷新线速度补偿 | 电机控制 | 保持 `1`，只集中定义 | 所支持产品均需要补偿时保留功能、取消开关；不因“精简宏”删除速度补偿 |
| `MULTIPARAM_V4_TEMP_FORCE_BROADCAST_TX` | `1U`；临时强制普通 V4 请求广播，并相应允许设备自身地址应答 | DM4 普通协议与无线适配 | 保持 `1U`及原名，显式登记为未收口的临时措施 | 解决无线桥本地地址应答问题并确定寻址策略后，发送地址选择和应答地址校验一起恢复/调整，再删除临时开关 |

DM4 临时项不受工程宏隔离，已经参与普通 V4 通信。不能只改发送端、遗漏 `multiparam_v4_codec.c` 的应答例外，也不能在第一阶段悄悄置 `0`。若长期确有广播需求，应把适用请求及应答规则写成正式协议行为，不将临时广播扩大成通用准入开关。

### 4.3 日志 8 项

第一阶段已统一放到公共配置头的“诊断日志”区域，保留原名字、值和打印调用，未新建日志系统。原来允许外部覆盖的数值定义仍保留 `#ifndef`；原无条件定义和未定义项也沿用原方式。

| 开关 | 当前默认值 | 控制内容 | 后续维护方式 |
| --- | --- | --- | --- |
| `CH9141_AT_VERBOSE_LOG` | `0U` | 无线模块 AT 收发详情 | 无线诊断选项，保留失败出口原有输出 |
| `DEBUG_DSM` | 未定义 | DSM 通信和解析调试详情 | 按定义存在与否控制，关闭时保持未定义 |
| `DEBUG_HOSTCOMMU` | `0` | 上位机通信详情 | 上位机通信诊断选项 |
| `DEBUG_HOSTCOMMU_MODBUS` | `0` | Modbus 通信详情 | 与上项相邻维护，不擅自合并当前选择能力 |
| `DEBUG_UART6` | `0` | UART6 细粒度收发调试信息 | 高频日志明确标为按需开启，不扩大到中断内格式化打印 |
| `DEVICE_PARAMS_BOOT_FULL_PRINT_ENABLE` | `1U` | 启动时完整打印参数 | 首轮保留 `1U`，避免静默删减当前日志；不等于所有事件的参数打印总开关 |
| `MOTOR_INIT_POSITION_DETAIL_PRINT_ENABLE` | `0U` | 电机初始化位置详情 | 电机诊断选项 |
| `WEIGHT_DEBUG` | 未定义 | 称重调试信息 | 按定义存在与否控制，关闭时保持未定义 |

后续如要归并日志等级，先保留错误、状态转换和必要业务摘要，再评估哪些详情可以共用等级。仅将现有定义集中到一个位置就能改善维护，本方案不以“必须把 8 个日志宏减成 1 个”为目标。减少开关不能造成一次开启便打印所有模块、增加串口负载，也不能改变现有错误处理。

## 5. 编写规则

### 5.1 一个开关只有一个默认值来源

构建身份由目标定义；串口策略、产品和日志选项由公共配置头定义。模块源码只读取，不再重复写自己的默认值。保留既有宏名称，不同时增加一套新名称和永久兼容别名。

只有现有构建明确需要覆盖的数值选项继续使用集中位置的 `#ifndef` 默认值；其余按原语义维护，不把所有选项改成任意外部可覆盖。不得引入通用“全部通过”“跳过检查”开关。

### 5.2 区分数值宏与存在性宏

数值宏按原写法 `#if FLAG` 或比较数值使用；存在性宏按 `#ifdef`、`#ifndef` 或 `defined()` 使用。集中维护时保留这一区别。

例如当前运行核存在：

```c
#if defined(SAFETY_RUNTIME_VALIDATION_HOOKS)
/* 仅测试目标需要的内部状态辅助接口。 */
#endif
```

因此写成 `#define SAFETY_RUNTIME_VALIDATION_HOOKS 0` 仍会编译该接口。`DEBUG_DSM`、`WEIGHT_DEBUG` 同样不能用定义为零来代替“不定义”；`BASELINE_BUILD` 还涉及反向 `#ifndef` 分支。工程和模拟身份也继续只由对应目标定义，不在公共头中批量补零。

### 5.3 整文件隔离优先复用构建清单

只被台架使用的完整 `.c` 文件留在现有测试目录，由工程目标显式选入。普通测量与台架共用的算法继续只有一份，通过已有端口接入实际设备或 RAM 适配。只在交叉声明、构建边界确有需要时保留条件编译。

当前 CMake 对 `Services/*.c` 使用递归收集。以后如新增互斥适配实现，必须明确从通用收集中排除并按目标选择，避免两个实现同时链接。不要仅将文件放入 `Services/` 就假定默认固件不会编译它。

### 5.4 注释与配置分工

新配置头使用项目要求的中文 `/* ... */` 注释，每项写明用途、当前默认值、适用目标。临时项额外写清删除条件；详细历史和决定保留在本清单，不给每个 `#if` 重复添加大段说明。旧源文件保持原编码及换行。

CRC、身份、序号、超时、运动停止、输出反馈、恢复记录完整性等必要检查继续由原模块负责。质量阈值、设备身份、标定、AO/继电器资格属于设备配置或运行状态，不转换为编译宏。

## 6. 工程调试代码如何逐步正式化

工程宏下面的代码按实际职责逐段处理，不能整体提升到正式程序。

| 内容 | 处理方向 | 当前边界 |
| --- | --- | --- |
| 界位测量的传感器、位置、运动、输出调用链及取消/退出/故障处理 | 复用已有服务和端口，将需要成为产品能力的接线逐步纳入正式模块 | 正式接入仍依据既有需求和投运决定；保留当前拒绝处理者 |
| SSB 通信试验、台架维护入口、调试观察和临时初始化接线 | 留在现有 `tests/safety/TemporaryDebug/`，按台架目标选入 | 不因功能代码迁入产品模块而一并开放 |
| RAM 设备适配、模拟数据、模拟器、测试内部辅助接口 | 留在 `tests/safety/`，继续共用真实协议和运行核 | 模拟事实不替代实物资格 |
| 仅获独立 Debug 批准的候选 Profile、收帧时限及其它试验行为 | 保持原隔离，单独标注是否已有正式采纳决定 | 不能以“公共代码复用”为由扩大批准范围 |

应优先消除完全属于独立工程文件内部的冗余包裹，再考虑共用文件中的接线。不得用一套宏改名包住所有旧代码，宣称已完成精简；也不得通过定义工程宏让 Release 获得整个台架行为。

第三步已先处理 14 个纯台架实现文件：工程入口、SensorSafe 通信试验入口，传感器/运动/输入/输出/恢复/故障端口，平台接线，以及板端协调、日志、输出、所有权和持久化适配。各文件只删除最外层 `#if` 与对应 `#endif`，合计 28 行条件语句，函数体不改。CMake 已显式将这些文件选入独立 Debug，CubeIDE 的现有源目录也不包含 `tests/`，因此构建隔离继续有效。

`app_interface_owner.c` 的实板/RAM 分支、电脑模拟实现、头文件接口条件和共用产品源中的条件仍保留；这些条件存在不同构建下的实际职责差异，尚未整体合并。未改变运行时的资格、故障或恢复检查。

## 7. 分步实施顺序

| 步骤 | 改动范围 | 保持或改变的行为 | 完成后继续做什么 |
| --- | --- | --- | --- |
| 1. 集中产品与日志定义 | 新增一个公共配置头，修改现有定义所在文件的包含及定义位置 | 保持 4 个产品选项、8 个日志选项的当前值和存在性语义；不动工程身份和串口构建差异 | 完成当前固件目标的一次编译链接，记录结果，进入下一项 |
| 2. 统一两种构建入口 | CMake Debug 身份、公共头的串口策略、旧串口兜底；CubeIDE 沿用已有身份 | 已按确认方案落实 Debug 接收开启、Release 关闭，CubeIDE Release 差异单列 | 两个 CMake Debug 目标已编译；Release/CubeIDE 构建纳入最终收尾 |
| 3. 缩小整文件工程条件包裹 | 工程专用源、交叉接口和既有源文件清单 | 先保持普通与台架各自现有行为；共用运行核不复制，模拟/测试不进入产品 | 每个独立改动项完成一次必要构建，记录剩余交叉点 |
| 4. 收敛固定算法选项 | 密度、电机等明确不需要第二实现的分支 | 仅在产品语义及有效构建用途明确后删除开关，保留当前有效算法 | 不以宏数量目标删除有效功能；缺决定的单项留待处理 |
| 5. 收口临时演示及 DM4 广播 | 演示入口、DM4 发送与应答地址策略 | 演示和真实数据分离；DM4 寻址按确认后的正式策略调整 | DM4 等行为事项未决定不阻塞步骤 1、3 |
| 6. 最后进行针对性回归 | 已改变的构建入口、普通测量、台架测量和模拟器 | 核对既有行为与明确批准的差异 | 沿用最后验证的安排；A0、正式装配、冻结复算不由本方案触发 |

当前进度：**步骤 1、2 已落地，步骤 3 已完成 14 个纯台架文件的整文件包裹精简；普通Debug、独立Debug和普通Release的CMake构建均已验证。**后续继续评估共用分支和固定算法选项；不大规模改名、搬文件或一次性删除所有工程宏。CubeIDE构建身份已沿用现有`DEBUG`定义，但本轮没有执行CubeIDE Debug/Release编译或目标板运行验证。

实施期按现有约定每轮最多执行一次必要构建并记录退出码；同一轮的相关整理合并编译，失败不围绕构建反复重试，额外复编沿用已有授权边界。第一步和本轮各执行一次构建，两个 Debug 目标均链接成功，详见第 11 节；未执行 Release/CubeIDE 构建、硬件动作或功能验证。

## 8. 已明确的原则与需要单列的决定

| 事项 | 建议 | 当前处理 |
| --- | --- | --- |
| 集中原有定义、保留原值及名字 | 第一阶段采用 | 4 项产品、8 项日志及串口接收策略共 13 项集中；另 4 项构建/测试身份保持专用入口 |
| CubeIDE Release 命令接收 | 与 CMake Release 一致，关闭接收 | 已单列落地，Release/CubeIDE 的编译与运行回归未执行 |
| 启动全量参数日志 | 第一阶段保持当前开启 | 如需精简日志，另行说明删减哪些内容，避免影响排障 |
| 标准密度与速度补偿的长期开关 | 保留当前选中的产品功能，确认不需另一分支后取消选择开关 | 不改变当前计算和运动行为 |
| DM4 临时广播 | 解决现有桥接问题后按真实设备寻址，保留协议规定的合法广播场景 | 当前维持原值；不把临时措施直接纳为长期策略 |
| 正式安全测量接入 | 逐项处理产品接线与正式适用条件 | 生产准入保持 `0`，现有实物输出和恢复记录问题继续按原主线收口 |

这些决定不要求先全部回答才能进行无行为变化的定义归并。它们只约束依赖该语义的后续改动，也不构成新的开机或运行门禁。

## 9. 日常维护办法与收敛判据

后续增加或调整开关时，在同一个改动中更新代码的唯一维护入口及本清单对应行。记录名称、类别、默认值/是否定义、适用目标、维护模块和退出条件即可；不再建立第二份 Excel、JSON 配置清单、重复审批表或独立检查系统。

| 变更类型 | 应修改的位置 |
| --- | --- |
| 只改日志详情默认值 | 公共配置头及本清单；必要时说明串口负载影响，不碰测量算法 |
| 新增电脑模拟或测试入口 | 现有测试构建入口及对应测试源，不影响固件目标 |
| 修改产品算法或协议策略 | 实际业务模块及对应需求/协议记录，不能只改宏隐藏行为变化 |
| 删除临时开关 | 同时处理原调用分支和临时适配，保留已确定的有效行为 |
| 由台架提升为正式功能 | 分清正式接线、试验行为与设备资格，按既有产品决定推进 |

收敛完成应能观察到：

1. 每个保留开关的默认值有一个明确来源，模块不再各自定义兜底。
2. 普通 Debug、Release、台架、电脑模拟和测试的用途清楚，构建定义不会跨目标泄漏。
3. 数值宏和存在性宏的行为保持正确，测试辅助不会因定义为 `0` 意外进入正式固件。
4. 普通测量、速度补偿、通信和错误输出保持约定；任何变化都对应明确的实施决定。
5. 工程专用文件优先用构建清单隔离，共用算法只有一份；没有永久新旧宏双套维护。
6. 临时广播和演示行为有明确去留，剩余未决项不冒充已经正式化。

不预设“17 个必须减少到某个数字”。第一阶段以维护入口集中、行为不变为目标；后续以实际减少重复分支和无用选择为目标。

## 10. 当前源码依据

以下位置用于本方案的 2026-10-28 现状说明；后续行号随代码调整时更新本表，不将行号变成运行或测试判据。

| 内容 | 源码位置 |
| --- | --- |
| CMake 普通 Debug/Release 构建身份 | [CMakeLists.txt:22](D:/CUBE/LTD_MAIN_CPU2/CMakeLists.txt:22)、[CMakeLists.txt:126](D:/CUBE/LTD_MAIN_CPU2/CMakeLists.txt:126) |
| 独立工程目标与工程宏 | [CMakeLists.txt:193](D:/CUBE/LTD_MAIN_CPU2/CMakeLists.txt:193)、[CMakeLists.txt:231](D:/CUBE/LTD_MAIN_CPU2/CMakeLists.txt:231) |
| CubeIDE 构建身份 | [.cproject](D:/CUBE/LTD_MAIN_CPU2/.cproject) 中各 Debug/Release 配置的 definedSymbols |
| 串口接收规则与接入 | [cpu2_build_config.h:9](D:/CUBE/LTD_MAIN_CPU2/Services/cpu2_build_config.h:9)、[serial_command.h:12](D:/CUBE/LTD_MAIN_CPU2/Application/Inc/serial_command.h:12) |
| 测试及 RAM 模拟目标定义 | [tests/safety/CMakeLists.txt:31](D:/CUBE/LTD_MAIN_CPU2/tests/safety/CMakeLists.txt:31)、[tests/safety/CMakeLists.txt:593](D:/CUBE/LTD_MAIN_CPU2/tests/safety/CMakeLists.txt:593) |
| 模拟器目标定义 | [sensor_simulator/CMakeLists.txt:19](D:/CUBE/LTD_MAIN_CPU2/tests/safety/sensor_simulator/CMakeLists.txt:19) |
| 测试宏的存在性判断 | [safety_runtime.c:1256](D:/CUBE/LTD_MAIN_CPU2/Services/Safety/Core/safety_runtime.c:1256) |
| 基线测试条件 | [test_safety_fram_arbiter.c:3](D:/CUBE/LTD_MAIN_CPU2/tests/safety/test_safety_fram_arbiter.c:3) |
| 产品选项和日志的统一定义  | [cpu2_build_config.h](D:/CUBE/LTD_MAIN_CPU2/Services/cpu2_build_config.h) |
| 固定点监测虚拟数据分支 | [measure_density_single_point.c:179](D:/CUBE/LTD_MAIN_CPU2/Application/Src/measurement/density/measure_density_single_point.c:179) |
| 密度选择 | [measure_density_commands.c:173](D:/CUBE/LTD_MAIN_CPU2/Application/Src/measurement/density/measure_density_commands.c:173) |
| 速度补偿 | [cpu2_build_config.h:29](D:/CUBE/LTD_MAIN_CPU2/Services/cpu2_build_config.h:29)、[motor_ctrl_driver_param.c:1108](D:/CUBE/LTD_MAIN_CPU2/Services/MotorControl/motor_ctrl_driver_param.c:1108) |
| 临时广播当前值、发送及应答处理 | [cpu2_build_config.h:34](D:/CUBE/LTD_MAIN_CPU2/Services/cpu2_build_config.h:34)、[multiparam_v4_interactive.c:145](D:/CUBE/LTD_MAIN_CPU2/Services/Sensor/Protocols/Dm4/V4/multiparam_v4_interactive.c:145)、[multiparam_v4_codec.c:401](D:/CUBE/LTD_MAIN_CPU2/Services/Sensor/Protocols/Dm4/V4/multiparam_v4_codec.c:401) |
| AT、DSM、UART6 日志 | [cpu2_build_config.h:39](D:/CUBE/LTD_MAIN_CPU2/Services/cpu2_build_config.h:39)、[cpu2_build_config.h:44](D:/CUBE/LTD_MAIN_CPU2/Services/cpu2_build_config.h:44)、[cpu2_build_config.h:53](D:/CUBE/LTD_MAIN_CPU2/Services/cpu2_build_config.h:53) |
| 上位机日志 | [cpu2_build_config.h:47](D:/CUBE/LTD_MAIN_CPU2/Services/cpu2_build_config.h:47)、[cpu2_build_config.h:50](D:/CUBE/LTD_MAIN_CPU2/Services/cpu2_build_config.h:50) |
| 参数、位置、称重日志 | [cpu2_build_config.h:56](D:/CUBE/LTD_MAIN_CPU2/Services/cpu2_build_config.h:56)、[cpu2_build_config.h:61](D:/CUBE/LTD_MAIN_CPU2/Services/cpu2_build_config.h:61)、[cpu2_build_config.h:66](D:/CUBE/LTD_MAIN_CPU2/Services/cpu2_build_config.h:66) |

## 11. 实施记录

| 日期 | 内容 | 状态 |
| --- | --- | --- |
| 2026-10-28 | 完成 17 项开关的归属、默认状态、构建区别、收敛顺序和维护办法整理 | 仅文档；代码、开关值和构建配置未按本方案改变 |
| 2026-10-28 | 用户同意后落地第一步：新增公共配置头，11 个旧文件移除分散定义并接入；12 项开关的当前值及条件判断方式保持 | 普通 Debug 与独立台架 Debug 在同一次构建中链接成功，退出码 0；其它步骤及运行验证未执行 |
| 2026-10-28 | 继续落实第二步及第三步的纯台架部分：统一两种构建入口的串口策略，删除 14 个台架源文件的外层重复条件，保留实质性接口和运行分支 | 一次干净构建退出码 0，普通 Debug 与独立台架 Debug 均链接；当时未执行 Release/CubeIDE 和运行回归 |
| 2026-10-29 | 按最终暂存源码收口构建入口和独立Debug台架：普通Debug/Release只由`DEBUG`选择USART1接收，独立目标显式选入SSB/ILFLOW台架；候选Profile仍保持生产准入关闭 | 普通Debug、独立Debug和普通Release均clean-first构建通过，0警告/0错误；Release接收宏预处理为`0U`、Debug为`1U`；SensorSafe合同检查、QAC prepare 10/10及主机事务序列回归通过。CubeIDE、刷机、真实UART6/RS485、电机、AO/继电器和现场验证未执行 |

第一步构建命令，工作目录 `D:/CUBE`：

```text
"C:/Program Files/CMake/bin/cmake.exe" --build build/LTD_MAIN_CPU2/Debug --target LTD_MAIN_CPU2.elf LTD_MAIN_CPU2_INTERFACE_LEVEL_ENGINEERING.elf --parallel 4 -- -k 0
```

构建时间为 2026-10-28 10:02:20 至 10:02:28（UTC+08:00），退出码 `0`。详细命令、绝对解释器路径、版本和完整输出见 [build.json](D:/CUBE/tmp/01a1393a-command17-runtime/macro-management-stage1-20261028/build.json)、[build.stdout.txt](D:/CUBE/tmp/01a1393a-command17-runtime/macro-management-stage1-20261028/build.stdout.txt) 与 [build.stderr.txt](D:/CUBE/tmp/01a1393a-command17-runtime/macro-management-stage1-20261028/build.stderr.txt)。这项记录仅证明上述两个配置可编译链接。

第二轮构建命令，工作目录 `D:/CUBE`：

```text
"C:/Program Files/CMake/bin/cmake.exe" --build build/LTD_MAIN_CPU2/Debug --clean-first --target LTD_MAIN_CPU2.elf LTD_MAIN_CPU2_INTERFACE_LEVEL_ENGINEERING.elf --parallel 4 -- -k 0
```

构建时间为 2026-10-28 10:35:22 至 10:35:46（UTC+08:00），退出码 `0`。完整记录见 [第二轮 build.json](D:/CUBE/tmp/01a1393a-command17-runtime/macro-management-stage2-20261028/build.json)、[第二轮构建输出](D:/CUBE/tmp/01a1393a-command17-runtime/macro-management-stage2-20261028/build.stdout.txt) 与 [本轮源差异](D:/CUBE/tmp/01a1393a-command17-runtime/macro-management-stage2-20261028/changes.diff)。本轮未执行 A0、自检、证据装配、冻结复算、功能验证、烧写或真机动作。

2026-10-29提交前验证使用当前索引生成隔离工作树，执行普通Debug、独立Debug和普通Release的clean-first构建；三个目标均通过且无警告。另执行SensorSafe合同检查、QAC prepare回归和`test_safety_sensor_safe_transaction_sequence.exe`主机回归，均通过。预处理结果确认普通Release的`CPU2_USART1_COMMAND_RX_ENABLED`为`0U`、普通Debug为`1U`。`check_sensor_service_architecture.py`仍匹配当前基线已经删除的旧调用字符串，属于既有检查器基线失配；本轮没有修改检查器、冻结值或期望来消除该失败。

上述证据只证明当前CMake配置、静态合同和主机事务序列。CubeIDE Debug/Release、目标板烧写、真实UART6/RS485、持久身份FRAM掉电、电机运动、AO/继电器触点和现场长时间运行仍未验证。
