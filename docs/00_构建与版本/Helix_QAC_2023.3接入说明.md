# Helix QAC 2023.3 接入说明

## 当前交付边界

本说明配合本机工具 `tools/helix_qac/prepare.py` 使用。2026-10-20 已核对本机实际版本为 Helix QAC 2023.3，安装目录为 `C:\Perforce\Helix-QAC-2023.3`，C 分析器为 QAC 11.3.0。

当前已为 CUBE 普通固件目标建立四套 QAC 工程，覆盖 CPU2 DEBUG/RELEASE 与 CPU3 Debug/Release。许可服务器检查显示 C 分析器、Dataflow 和 M3CM 等组件可用；文件、宏定义、ARM 32 位数据模型及自动生成的 CCT 已核对。实际分析仍未完成：CUBE 首个文件和官方示例均发生 `SIGSEGV`，分析器返回 19。安装完整性检查发现 C/C++ 分析器签名状态为 `HashMismatch`，原因尚未确定。用户已要求暂不处理该故障。

当前工程使用基础 C 分析器和 `default-en_US.rcf`，尚未启用 MISRA 合规模块。安装了 M3CM 不等于项目已经配置 MISRA 检查。工程导入、许可可用和 CCT 生成不代表编译器完整适配、分析通过或 MISRA/SIL 合规。

工具不修改固件源文件、已有 CMake 配置、现有构建缓存或 Git 暂存区，不自动升版、提交、推送或修复分析告警。`tools/` 按项目规则仅本机维护，不强制加入 Git。

## 第一次使用：打开已准备的工程

本次工程和快捷入口位于 `D:\CUBE\outputs\qac-first-analysis-20261020\`：

| 工程 | C 文件数 | 双击打开入口 |
| --- | ---: | --- |
| CPU2 DEBUG | 151 | `Open_CPU2_DEBUG.cmd` |
| CPU2 RELEASE | 151 | `Open_CPU2_RELEASE.cmd` |
| CPU3 Debug | 61 | `Open_CPU3_DEBUG.cmd` |
| CPU3 Release | 61 | `Open_CPU3_RELEASE.cmd` |

建议先打开 CPU2 DEBUG。快捷入口只打开图形界面，不自动运行分析。也可以在 QAC 中选择 **Project → Open Project**，打开 `cpu2-debug\qac-project\prqaproject.xml`；快捷键为 `Ctrl+Alt+O`。其它工程的文件位置相同，仅替换配置目录名。

QAC 工程保存分析配置，并引用当前 `D:\CUBE` 源码；它不是冻结的源码副本。源码改动后需要重新分析；新增、删除文件或改变编译选项后，还需要重新生成编译数据库并同步工程。

## 日常操作：选文件、分析、读警告、出报告

以下菜单名称已按本机 2023.3 手册核对。当前可以先熟悉工程和界面；分析器故障处理完成后再执行分析、查看结果和报告步骤。

1. **选分析范围。** 在 `Files` 面板选择工程顶层目录，表示选择全部文件；首次学习也可以只选择一个 `.c` 文件。不要把只分析单个文件的结果当成整个工程的结果。
2. **运行分析。** 选择 **Analyze → File-Based Analysis of project**，或右键选择 **Analyze Selected File(s)**。该动作针对当前选中文件；完成后先检查成功、失败数量。出现解析失败、找不到头文件或进程崩溃时，先处理配置或运行问题。
3. **看一条警告。** 在 `Analysis Results / Diagnostics` 中，双击警告文字或左侧色标跳到源码；单击 `Message ID` 看诊断解释，单击 `Rule` 看对应规则说明。警告是待复核问题，不宜未经判断就批量修改代码。
4. **缩小查看范围。** 严重性为 0–9，9 最高。初看可将阈值设为 8，先查看 8–9 级；这只改变显示范围，后续仍需复核其它等级。`Rule Groups` 中可右键规则选择 `Show Only`，用 `Reset Filter` 恢复。显示过滤不会使问题自动消失或形成正式偏离批准。
5. **生成报告。** 选择 **Report → Generate report for project**，先用 `CRR` 查看代码评审概览。对话框中可勾选 `Open Report Location`；默认报告位于工程的 `prqa\configs\Initial\reports\`。正式结果不要勾选 `Ignore Dependencies`，该选项可能使报告不完整，并标记为 `Draft`。

需要 MISRA 检查时，另行确认采用的 MISRA 版本、启用相应模块和规则配置，再完整分析和复核偏离记录。当前基础 C 工程不能直接出具 MISRA 合规结论。

## 本机同版本操作手册

安装目录下的英文官方 PDF：

- 快速入门：`common\doc-en_US\doc\quick_start\pdf\Helix_QAC_Quick_Start_Guide.pdf`。
- 完整用户手册：`common\doc-en_US\doc\manual\pdf\Helix_QAC_Manual.pdf`。
- 安装说明：`common\doc-en_US\doc\installation_notes\pdf\Helix_QAC_Installation_Notes.pdf`。

先看快速入门即可。软件菜单操作的本机 HTML 依据在 `common\doc-en_US\doc\manual\html\`，主要为 `3 2 1The Project Menu.html`、`3 2 3The Analyze Menu.html`、`3 1 4Viewing and Filtering.html` 和 `3 2 4The Report Menu.html`。

## 生成分析输入

前置环境为 Python 3、CMake、Ninja、ARM GNU 工具链，相关命令需在 PATH 中可用。执行者按根 `AGENTS.md` 先完成根目录 Snapshot，并为本机工具、任务目录及两个专用构建目录声明写入租约，完成后 Compare 和关闭自己的租约。

在仓库根目录执行，任务号必须唯一，已存在的任务输出不会覆盖：

```powershell
py tools\helix_qac\prepare.py --task-id <唯一任务号>
```

输出布局：

| 路径 | 内容 |
| --- | --- |
| `build/LTD_MAIN_CPU2/<任务号>/debug/`、`release/` | CPU2 独立固件 CMake 配置与原始编译数据库 |
| `build/LTD_DISPLAY_CPU3/<任务号>/debug/`、`release/` | CPU3 独立固件 CMake 配置与原始编译数据库 |
| `outputs/<任务号>/cpu2-debug/` 等四个目录 | 过滤后的编译数据库、源文件清单、排除清单和配置日志 |
| `outputs/<任务号>/preparation-manifest.json` | 工具版本、配置命令、输入指纹、范围、状态和未完成项 |

准备过程中会执行 CMake 配置及编译器探测，不执行整套固件编译、烧写或 QAC 分析。读取的是当前工作区，包括未提交的改动，不能将其当成已经发布的源码基线。准备前后若源文件或构建输入发生变化，工具会失败并保留诊断，需换新任务号重新生成。

## 分析范围与配置

先按数据库 `output` 中精确的 `CMakeFiles/<目标名>.dir/` 选择 `LTD_MAIN_CPU2.elf` 或 `LTD_DISPLAY_CPU3.elf`，再保留 C 翻译单元。缺少输出目标信息时失败，不按源文件名猜测或先行去重。CPU2 的临时 `INTERFACE_LEVEL_ENGINEERING` 目标及其宏不允许混入普通固件输入；汇编启动文件记录在排除清单中，其内容不属于本次 C 静态分析范围。

保留原始编译命令、宏定义、头文件路径及目标体系结构参数。CPU2 DEBUG 的 `CPU2_USART1_COMMAND_RX_ENABLED` 必须为 `1`，RELEASE 必须为 `0`。四套配置均核对 GNU C11、Cortex-M4、Thumb、FPU 和 hard-float 参数。

HAL 的 C 源文件保留在分析输入中，并在清单中标识第三方文件。CMSIS/HAL 头文件仍需参与解析；后续报告阶段分别统计第三方与自编代码，不能通过删除必要头文件取得表面上的解析成功。此处的“普通固件目标”表示 CMake 目标选择，不构成安全代码隔离或生产准入结论。

## 工程同步与后续接续

1. 本次已通过 2023.3 本机 CLI 建立四个独立工程，使用 `sync --type JSON --generate-cct` 导入相应数据库。CPU2 每种配置 151 个 C 文件，CPU3 每种配置 61 个 C 文件；实际文件集合和 CPU2 DEBUG/RELEASE 宏已核对。
2. CMake 将编译器记录为 `AR19DD~1.EXE`。本次同步在子进程内设置 `HELIX_QAC_QAINJECT_PROG=AR19DD~1=qa_gnu`，使自动 CCT 生成器识别同一个 ARM GCC。该版本转换器会移除 `.EXE` 扩展名，映射键不能带该扩展名；未修改编译数据库、编译器版本或系统环境变量。其它机器应先核对实际编译器路径，不能照搬此短文件名。
3. 自动生成的 `generated_cct_C.cct` 记录 GCC 15.2、`arm-none-eabi`、GNU C11、Cortex-M4、Thumb、FPU 和 hard-float；已核对 `int`、`long`、指针均为 32 位。CCT 生成成功仍不等于 GCC 15.2.1 的扩展语义已经完整验证，后续需用实际解析结果确认覆盖。
4. 当前按用户要求暂不继续故障排查。后续恢复分析前，先处理分析器运行和安装完整性异常，并让官方示例通过；随后再验证 CUBE 文件解析、源码显示编码及四配置覆盖。官方示例也崩溃这一事实，不支持直接将故障归因于 CUBE 源码或 GCC 15。
5. 按项目选定的 MISRA 版本配置规则，执行完整分析，复核诊断并维护偏离记录，最后核对报告输出及重复运行结果。

本次证据位于 `outputs/qac-first-analysis-20261020/`：`preparation-manifest.json` 为分析前的输入准备记录，`integration-status.json` 为安装后实际导入与分析受阻状态；`binary-signatures.json` 保存签名检查，`official-sample-analysis.log`、`official-sample-legacy.log` 和 `cpu2-debug/analysis-debug.log` 保存失败记录。准备前后和导入结束时的源码输入指纹一致。

后续 QAC 工程、缓存和报告均放入 `outputs/<任务号>/` 下的任务专用目录，不在仓库根目录或源码旁直接创建 `prqa/`。分析结果仍需人工复核，目标板测试、故障注入、FTTI/时序及 SIL 认证证据另行建立。

## 官方参考

- [官方版本历史](https://www.perforce.com/products/helix-qac/whats-new-helix-qac)：查找 2023.3 章节。
- [官方客户手册说明](https://www.perforce.com/support/perforce-customer-handbooks)：随安装提供的 PDF 手册目录与文件名。该网页示例不等于已取得 2023.3 手册。
- [官方文档入口](https://help.perforce.com/qac/)：`current` 文档随产品更新，不能作为 2023.3 精确操作依据。
