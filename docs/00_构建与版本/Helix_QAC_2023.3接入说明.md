# Helix QAC 2023.3 接入说明

> 本轮提交基线说明（2026-10-29）：CPU2 V1.50.1.0继续使用CMake命令行直接定义`CPU2_USART1_COMMAND_RX_ENABLED`，Debug为1、Release为0。主工作区另有通过`DEBUG`和`cpu2_build_config.h`集中维护开关的未提交改动，不纳入本轮。下文2026-10-28的QAC工程与报告记录对应当时工作区，不能作为本次拆分提交树重新完成QAC分析的证明。

更新日期：2026-10-28

## 当前交付边界

本机 QAC 资料的统一入口为 `D:\CUBE\tools\helix_qac\`。软件实际版本为 Helix QAC 2023.3，安装目录为 `C:\Perforce\Helix-QAC-2023.3`，C 分析器为 QAC 11.3.0。

现有四套工程覆盖 CPU2 DEBUG/RELEASE 与 CPU3 Debug/Release。其中，CPU2 DEBUG 已于 2026-10-28 按当前 `V1.50.0.0` 源码和编译配置同步，纳入正式目标的 151 个 C 翻译单元。用户通过原有启动脚本重新打开 GUI 后，结果数据库确认 151 个 QAC 记录和 151 个 M3CM 记录的 `Result` 均为 `0`；这表示相应组件完成处理，不表示没有规则告警或已经达到 MISRA/SIL 合规。

CPU2 DEBUG 的 RCMA 记录也已更新至本次分析；MTA 记录仍停留在当日 13:30，不能称所有模块均在 13:50—13:51 重新执行。该工程已启用 M3CM；其 ACF、RCF、CCT 及用户设置在本次同步和整理中保留。其它三套工程仍使用 2026-10-20 的输入配置，尚未完成本轮同步或当前源码的分析验证。

此前 CLI 和最小程序测试出现过 `SIGSEGV`/返回码 `19`。本次 GUI 重开后恢复运行，具体进程或环境原因仍未确定；现有证据不要求先重装软件，也不能将调试器下的成功当作普通 CLI 自动分析已经修复。

本次整理只建立本机集中入口、配置快照和资料目录，不移动正在使用的工程，不修改固件源码、Git 暂存区或全局环境。`tools/`、`outputs/` 按项目规则保持本机维护、不纳入 Git；正式说明继续维护在 `docs/`。

## 第一次使用：打开已准备的工程

在 `D:\CUBE\tools\helix_qac\` 双击以下入口。启动脚本保持原有 `qagui.exe -P <工程目录>` 的打开方式，不自动运行分析，也不添加未经验证的运行环境设置。

| 工程 | C 文件数 | 双击打开入口 | 当前状态 |
| --- | ---: | --- | --- |
| CPU2 DEBUG | 151 | `Open_CPU2_DEBUG.cmd` | 10 月 28 日已同步；QAC、M3CM 已完成当前 151 单元处理 |
| CPU2 RELEASE | 151 | `Open_CPU2_RELEASE.cmd` | 10 月 20 日输入，待更新 |
| CPU3 Debug | 61 | `Open_CPU3_DEBUG.cmd` | 10 月 20 日输入，待更新 |
| CPU3 Release | 61 | `Open_CPU3_RELEASE.cmd` | 10 月 20 日输入，待更新 |

建议先打开 CPU2 DEBUG。工程实际位置保持在 `D:\CUBE\outputs\qac-first-analysis-20261020\` 下；旧目录中的四个 `Open_*.cmd` 入口仍可使用。也可以在 QAC 中选择 **Project → Open Project**，打开 `cpu2-debug\qac-project\prqaproject.xml`；快捷键为 `Ctrl+Alt+O`。其它工程只需替换配置目录名。

QAC 工程保存分析配置，并引用当前 `D:\CUBE` 源码；它不是冻结的源码副本。源码改动后需要重新分析；新增、删除文件或改变编译选项后，还需要重新生成编译数据库并同步工程。

## 集中资料入口

统一目录中的 `README.md` 说明日常入口，`projects.json` 提供四套工程的机器可读索引；`library/` 集中提供工程、报告、备份和证据的快捷方式，指向既有实际路径。

| 入口 | 用途 |
| --- | --- |
| `Open_QAC_Library.cmd` | 在资源管理器中打开统一资料目录 |
| `Open_CPU2_DEBUG_Reports.cmd` | 打开 CPU2 DEBUG 报告目录；现有三份 CRR 均为 2026-10-20 的历史报告 |
| `Open_QAC_Manual.cmd` | 打开本机同版本官方操作手册 |
| `outputs/qac-organize-20261028/configuration-snapshots/` | 四套工程的配置快照，用于复核和追溯；实际分析仍使用原工程配置 |
| `outputs/qac-organize-20261028/catalog.json` | 本次资料盘点与报告清单 |

报告文件存在不代表结果新鲜。当前 151 单元的成功记录来自 10 月 28 日结果数据库及复核证据，不能用 10 月 20 日 CRR 代替；新的报告需要另行生成并核对其输入和分析范围。

## 日常操作：选文件、分析、读警告、出报告

以下菜单名称已按本机 2023.3 手册核对。CPU2 DEBUG 可查看当前结果；其它三套工程应先更新输入，再进行分析和报告。

1. **选分析范围。** 在 `Files` 面板选择工程顶层目录，表示选择全部文件；首次学习也可以只选择一个 `.c` 文件。不要把只分析单个文件的结果当成整个工程的结果。
2. **运行分析。** 选择 **Analyze → File-Based Analysis of project**，或右键选择 **Analyze Selected File(s)**。该动作针对当前选中文件；完成后先检查成功、失败数量。出现解析失败、找不到头文件或进程崩溃时，先处理配置或运行问题。
3. **看一条警告。** 在 `Analysis Results / Diagnostics` 中，双击警告文字或左侧色标跳到源码；单击 `Message ID` 看诊断解释，单击 `Rule` 看对应规则说明。警告是待复核问题，不宜未经判断就批量修改代码。
4. **缩小查看范围。** 严重性为 0–9，9 最高。初看可将阈值设为 8，先查看 8–9 级；这只改变显示范围，后续仍需复核其它等级。`Rule Groups` 中可右键规则选择 `Show Only`，用 `Reset Filter` 恢复。显示过滤不会使问题自动消失或形成正式偏离批准。
5. **生成报告。** 选择 **Report → Generate report for project**，先用 `CRR` 查看代码评审概览。对话框中可勾选 `Open Report Location`；默认报告位于工程的 `prqa\configs\Initial\reports\`。正式结果不要勾选 `Ignore Dependencies`，该选项可能使报告不完整，并标记为 `Draft`。

CPU2 DEBUG 已启用 M3CM，但组件执行成功不能代替规则告警复核、适用 MISRA 版本与规则范围确认以及偏离管理。其它三套工程当前仍为基础 C 配置，不能沿用 CPU2 DEBUG 的结果或合规口径。

## 本机同版本操作手册

安装目录下的英文官方 PDF：

- 快速入门：`common\doc-en_US\doc\quick_start\pdf\Helix_QAC_Quick_Start_Guide.pdf`。
- 完整用户手册：`common\doc-en_US\doc\manual\pdf\Helix_QAC_Manual.pdf`。
- 安装说明：`common\doc-en_US\doc\installation_notes\pdf\Helix_QAC_Installation_Notes.pdf`。

先看快速入门即可。软件菜单操作的本机 HTML 依据在 `common\doc-en_US\doc\manual\html\`，主要为 `3 2 1The Project Menu.html`、`3 2 3The Analyze Menu.html`、`3 1 4Viewing and Filtering.html` 和 `3 2 4The Report Menu.html`。

## 生成分析输入

`tools/helix_qac/prepare.py` 和 `test_prepare.py` 保留为早期接入工具。脚本仍校验编译命令直接定义 `CPU2_USART1_COMMAND_RX_ENABLED` 的旧约定，与当前通过 `DEBUG` 和 `Services/cpu2_build_config.h` 推导该宏的方式不符，属于历史待适配工具。本次未修改脚本，当前不要直接以它生成新输入。

维护新输入时仍以当前 CMake 配置为来源，显式导出 `compile_commands.json`，使用独立任务构建目录并记录源文件指纹。CPU2 DEBUG 本轮输入和验证记录位于 `outputs/qac-refresh-20261028/`，对应数据库已同步到原工程关联的输入路径。

前置环境为 Python 3、CMake、Ninja、ARM GNU 工具链。执行者按根 `AGENTS.md` 先完成根目录 Snapshot，并声明最小写入租约，完成后 Compare 和关闭自己的租约。任务号保持唯一，已有输入和证据不静默覆盖。

输出布局：

| 路径 | 内容 |
| --- | --- |
| `tmp/<任务号>/build/<配置>/` | 新建 QAC 分析输入建议使用的临时 CMake 配置与原始编译数据库，例如 `tmp/qac-refresh-20261028/build/cpu2-debug/` |
| 既存 `build/LTD_MAIN_CPU2/`、`build/LTD_DISPLAY_CPU3/` 下的历史 QAC 任务目录 | 保留原位置，本次不迁移；不作为新建分析输入的建议目录 |
| `outputs/<任务号>/cpu2-debug/` 等四个目录 | 过滤后的编译数据库、源文件清单、排除清单和配置日志 |
| `outputs/<任务号>/preparation-manifest.json` | 工具版本、配置命令、输入指纹、范围、状态和未完成项 |

输入准备只执行 CMake 配置及编译器探测；完整固件编译、烧写、QAC 分析和报告均需分别记录。输入来自当前工作区，包括未提交的改动，不能将其当成已发布源码。准备前后应核对源文件和构建输入指纹，发生变化时重新生成受影响输入。

## 已核实的结构布局分析限制（2026-10-28）

CPU2 DEBUG 当前结果包含 QAC `3116`：分析器忽略 `#pragma pack(push, 1)` 和 `pack(pop)`。同一文件 `system_parameter.h` 中的继电器对齐、参数结构大小断言因此报 `1093`。项目 GNU stub 还将 `__builtin_offsetof` 展开为零指针成员地址表达式，与72条 `1096`、28条位于 `offsetof` 或其派生宏位置的 `2810` 告警有关。这些数量是本次核查快照，后续需按新结果复核。

本次查阅QAC 11.3手册、组件选项和CCT样例，未找到经验证可正确模拟局部打包及内建偏移常量的配置方案。`-skippragma`只忽略指令，基本类型全局对齐也不能替代局部打包；本轮未采用这些方法，未关闭相关消息或改写源码断言。**这项QAC内部模型适配尚未修复。**

使用CPU2 DEBUG编译数据库中的真实ARM GCC参数，对 `system_parameter.c`、`safety_config_snapshot.c`、`safety_input_snapshot.c`、`safety_result_content.c` 执行语法及编译期断言检查均返回0。独立探针核对了自然对齐、局部pack及push/pop恢复；故意写错大小和偏移的两个反例均因静态断言失败返回1。编译器对照能证明这些编译期约束在真实工具链中成立，不能据此声称QAC模型已经正确或自动批准MISRA偏离。

完整配置及结果库备份、完整命令、输入哈希、日志和最小复现资料保留在 `outputs/qac-layout-adapt-20261028/`。继续按本版分析时保留原始诊断；取得厂商可验证的适配方式后，应先通过正常/反例探针，再重分析真实工程，才能将本项标为已修复。CPU2存储布局52/1/458/682相关既有断言与期望值保持原样。

## 分析范围与配置

先按数据库 `output` 中精确的 `CMakeFiles/<目标名>.dir/` 选择 `LTD_MAIN_CPU2.elf` 或 `LTD_DISPLAY_CPU3.elf`，再保留 C 翻译单元。缺少输出目标信息时失败，不按源文件名猜测或先行去重。CPU2 的临时 `INTERFACE_LEVEL_ENGINEERING` 目标及其宏不允许混入普通固件输入；汇编启动文件记录在排除清单中，其内容不属于本次 C 静态分析范围。

保留原始编译命令、宏定义、头文件路径及目标体系结构参数。当前 CPU2 DEBUG 命令定义 `DEBUG`，RELEASE 不定义 `DEBUG`；`Services/cpu2_build_config.h` 据此将 `CPU2_USART1_COMMAND_RX_ENABLED` 分别设为 `1U`、`0U`，不再要求命令行直接定义该宏。应按完整宏名校验，避免把 `NDEBUG` 误认为 `DEBUG`。目标参数仍核对 GNU C11、Cortex-M4、Thumb、FPU 和 hard-float。

`tim.c` 和 `my_crc.c` 的 GCC 命令包含 `-fexec-charset=GBK`，已原样保存在本轮数据库中。本机 QAC 11.3 尚未确认与此执行字符集参数等效的设置；源编码 `-encoding` 不能直接当作执行字符集参数的替代。

HAL 的 C 源文件保留在分析输入中，并在清单中标识第三方文件。CMSIS/HAL 头文件仍需参与解析；后续报告阶段分别统计第三方与自编代码，不能通过删除必要头文件取得表面上的解析成功。此处的“普通固件目标”表示 CMake 目标选择，不构成安全代码隔离或生产准入结论。

## 工程同步与后续接续

1. 四套独立工程最初于 2026-10-20 使用 `sync --type JSON --generate-cct` 建立。10 月 28 日仅更新 CPU2 DEBUG；同步前完整备份工程，按当前正式目标筛选 151 个 C 单元，排除临时工程 169 条记录和正式目标的 1 个汇编文件，再核对文件、宏和头文件路径。ACF、RCF、CCT 保持用户当前配置，旧分析缓存已清理。
2. 初次导入时 CMake 将编译器记录为 `AR19DD~1.EXE`，子进程使用 `HELIX_QAC_QAINJECT_PROG=AR19DD~1=qa_gnu` 识别同一个 ARM GCC。该版本转换器会移除 `.EXE`，映射键不能带扩展名；其它机器应核对实际路径，不能照搬该短文件名，也不应为同步修改系统环境变量。
3. 既有 `generated_cct_C.cct` 记录 GCC 15.2、`arm-none-eabi`、GNU C11、Cortex-M4、Thumb、FPU 和 hard-float，`int`、`long`、指针均为 32 位。CCT 生成或当前单元完成分析，仍不能证明所有 GCC 扩展语义和执行字符集均已覆盖。
4. 用户通过原有 `Open_CPU2_DEBUG.cmd` 重开 GUI 后恢复分析；当前数据库与 10 月 28 日恢复验证记录共同确认 QAC、M3CM、RCMA 的本轮完成状态。早前隔离 CLI 故障的精确原因仍未确定，不能推定每种启动方式都已恢复。
5. 复核当前诊断和偏离记录；需要当前 CRR 时，在 QAC 中另行生成并核对时间和范围。其它三套工程按其实际编译配置更新，不能直接套用 CPU2 DEBUG 的规则配置或结果。

| 证据目录 | 用途 |
| --- | --- |
| `outputs/qac-first-analysis-20261020/` | 四套实际工程、早期导入记录和历史报告；CPU2 DEBUG 已在原位置更新 |
| `outputs/qac-c11-config-20261020/` | C11 配置调整记录及调整前备份 |
| `outputs/qac-refresh-20261028/` | CPU2 DEBUG 同步输入、完整备份、源文件指纹与验证记录 |
| `outputs/qac-error-20261028/` | 运行问题诊断和恢复记录；最新 GUI 完成证据为 `recovery-verification.json`，不能仅用早期失败日志判断当前状态 |
| `outputs/qac-organize-20261028/` | 本次集中整理记录、配置快照及 `catalog.json` 清单 |

后续 QAC 工程、缓存和报告均放入 `outputs/<任务号>/` 下的任务专用目录，不在仓库根目录或源码旁直接创建 `prqa/`。分析结果仍需人工复核，目标板测试、故障注入、FTTI/时序及 SIL 认证证据另行建立。

## 官方参考

- [官方版本历史](https://www.perforce.com/products/helix-qac/whats-new-helix-qac)：查找 2023.3 章节。
- [官方客户手册说明](https://www.perforce.com/support/perforce-customer-handbooks)：随安装提供的 PDF 手册目录与文件名。该网页示例不等于已取得 2023.3 手册。
- [官方文档入口](https://help.perforce.com/qac/)：`current` 文档随产品更新，不能作为 2023.3 精确操作依据。
