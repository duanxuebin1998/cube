# DM4 CPU1 单元与集成测试报告

2026-12-08 随传感器程序接收。完整的 5 份 HTML 收录在[原始报告压缩包](VectorCAST报告汇总.rar)，压缩包大小为 1,225,181 字节，SHA-256 为 `38fc91d87b3977787fda65154e95f234670c3b2ecfff8809b7d894a9d42edc3d`。各份报告的包内路径、大小和指纹列于[报告文件清单](报告文件清单.csv)。

| 打开本机原始报告 | VectorCAST 环境 | 报告日期 | 用例通过/总数 | 期望匹配/总数 |
| --- | --- | --- | ---: | ---: |
| [单元测试](<../../../../../../VectorCAST/DM4_CPU1_V6.32/2026-12-08/VectorCAST报告汇总/单元测试报告/Unity-Full-Report.html>) | `UT632_RELEASE` | 2026-11-30 | 7,808/7,808 | 12,979/12,979 |
| [模拟量集成](<../../../../../../VectorCAST/DM4_CPU1_V6.32/2026-12-08/VectorCAST报告汇总/集成测试报告/ANALOG_integration_report.html>) | `IT632_ANALOG_FINAL` | 2026-11-26 | 3/3 | 3/3 |
| [参数存储与会话集成](<../../../../../../VectorCAST/DM4_CPU1_V6.32/2026-12-08/VectorCAST报告汇总/集成测试报告/PARAMETER_STORAGE_SESSION_integration_report.html>) | `IT632_STORE_FINAL` | 2026-11-26 | 2/2 | 2/2 |
| [安全测量有效性集成](<../../../../../../VectorCAST/DM4_CPU1_V6.32/2026-12-08/VectorCAST报告汇总/集成测试报告/SAFETY_MEASUREMENT_VALIDITY_integration_report.html>) | `IT632_SAFETY_FINAL` | 2026-11-26 | 4/4 | 4/4 |
| [扫频与密度集成](<../../../../../../VectorCAST/DM4_CPU1_V6.32/2026-12-08/VectorCAST报告汇总/集成测试报告/SWEEP_DENSITY_integration_report.html>) | `IT632_SWEEP_FINAL` | 2026-11-26 | 4/4 | 4/4 |

单元报告记录语句覆盖 5,853/5,853、分支覆盖 7,544/7,544、条件对（Pairs）覆盖 1,951/1,951。统计对应 `UT632_RELEASE` 的插桩范围，报告列有寄存器模型和测试探针。

四项集成测试合计 13/13 条用例通过，13/13 项期望匹配。每份报告列出的测试入口均为 `scenario.c` 的 `verify_scenario`，未插桩，未给出集成覆盖率。

[同批程序与指纹](<../../../2-19 源代码/DM4_CPU1_V6.32/README.md>)记录了 V6.32 终版来稿。报告未列跑测源码指纹，来件未含可重跑的测试工程或集成入口 `scenario.c`。本次登记沿用报告中的执行结果。目标板和 CPU1/CPU2 端到端试验需查对应实物记录。

表中链接打开本机 `VectorCAST/DM4_CPU1_V6.32/2026-12-08/` 下的展开件。换机后可直接解开本页原包查看全部报告。
