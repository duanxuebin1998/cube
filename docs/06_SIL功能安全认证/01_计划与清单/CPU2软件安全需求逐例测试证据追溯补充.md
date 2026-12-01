# CPU2 软件安全需求逐例测试证据追溯补充（待评审）

以下普通输出批次涉及 5 条 CPU2 软件安全需求或相关机制、276 条不同用例。原 239 条关联沿用其 1,392 条、39,813 项比较全部通过的报告。继电器访问保护新增 25 条关联，对应 1,417 条、40,358 项比较全部通过的组合回归。继电器访问故障再新增 4 条关联，对应 1,421 条、40,388 项比较全部通过的测试配置。11 月 19 日普通 AO 定时刷新访问故障新增 2 条对应关系，合并回归为 1,423 条及 40,404 项比较。普通 AO 与 AD5421 访问链另增 6 条，合并回归为 1,429 条及 40,480 项比较。原追溯稿的 185 条仍对应其原发布快照。

关联均待独立复核及需求充分性评审。CPU2 主机普通配置以模拟 SPI、GPIO 和时钟验证，SIL 硬件输出、定时和正式签署的待办条件列于相应需求。Modbus 双配置复验见本文末和执行台账，参数回归按台账当前状态跟踪。

[原 41 条需求追溯](<CPU2软件安全需求逐例测试证据追溯.md>) · [VectorCAST 原始总报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html>) · [完整原生输入和预期 TST](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/loaded.tst>) · [逐例机器索引](<../../../outputs/cpu2-output-trace-20261118-r1/ordinary-output-requirement-case-matrix.json>)

[11 月 19 日的安全报文与编译证据](#2026-11-19-安全报文与编译配置)

## 按需求查阅

| 需求 | 关联性质 | 不同用例 | 软件观测范围 |
| --- | --- | ---: | --- |
| [SWSR-DSM-033](#swsr-dsm-033) | 普通模式的受限自动恢复 | 1 | 普通输出诊断的首故障保留和恢复确认 |
| [SWSR-DSM-048](#swsr-dsm-048) | 普通模式 AO 软件子条件 | 137 | 初始化、控制回读、READFAULT、DAC 驱动和软件准入 |
| [SWSR-DSM-049](#swsr-dsm-049) | 普通继电器软件子条件 | 108 | 普通 K1～K4 报警命令、NC/NO 模拟反馈、超时、锁存、启动准入和访问保护 |
| [SWSR-DSM-064](#swsr-dsm-064) | 普通模式通信保护软件子条件 | 31 | 控制位写入回读、关闭条件及刷新调度 |
| [SWSR-DSM-080](#swsr-dsm-080) | 相关机制 | 16 | 主机装置中的直接测试状态切换、暂停恢复和请求拒绝 |

同一用例可支持多个子条件。总数按不同用例计算。

### SWSR-DSM-033

**待核证**　SIL 复位与新测量组合、故障期间禁止运动、新会话和新样本、故障记录保留。

| 子条件或验证范围 | 用例 | 原关联 |
| --- | ---: | --- |
| 普通电流诊断日志、保持与恢复 | 1 | [批次追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/ao-logs-20261118-r1/requirement-trace.json>) |

### SWSR-DSM-048

**待核证**　完整测量入口、SIL 故障响应链、实际 AD5421 和电流输出。

| 子条件或验证范围 | 用例 | 原关联 |
| --- | ---: | --- |
| 普通模式启动、控制寄存器回读、READFAULT 无故障、量程映射与实际发送的 DAC 帧 | 3 | [批次追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/ao-chain-20261118-r1/requirement-trace.json>) |
| 普通模式 DAC 写入超时后，错误码入账，最后一次成功输出仍为启动写入值 | 1 | [批次追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/ao-chain-20261118-r1/requirement-trace.json>) |
| 普通模式初始化的 7 个 SPI 环节分别超时，检查原始故障、定位阶段和测量准入 | 7 | [批次追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/ao-diagnostics-20261118-r1/requirement-trace.json>) |
| HART 从机的控制字失配与普通模式的错误日志只处理一次 | 2 | [批次追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/ao-diagnostics-20261118-r1/requirement-trace.json>) |
| READFAULT 非零状态的六类运行故障，检查错误优先级及传给故障管理器的通知 | 6 | [批次追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/ao-diagnostics-20261118-r1/requirement-trace.json>) |
| 诊断恢复后仍要等到确认时刻及实际写入成功，失败时保留原准入故障 | 5 | [批次追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/ao-diagnostics-20261118-r1/requirement-trace.json>) |
| 定时刷新、访问保护和直接测试 | 11 | [批次追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/ao-timer-direct-20261118-r1/requirement-trace.json>) |
| 普通电流诊断日志、保持与恢复 | 15 | [批次追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/ao-logs-20261118-r1/requirement-trace.json>) |
| 普通电流访问保护与故障恢复 | 20 | [批次追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/ao-guards-20261118-r1/requirement-trace.json>) |
| AD5421 定标、寄存器及驱动访问 | 59 | [批次追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/ad5421-boundaries-20261118-r1/requirement-trace.json>) |

### SWSR-DSM-049

**待核证**　实物接线与触点、HSI 时间、实际停机、SIL 四路同时联测。

| 子条件或验证范围 | 用例 | 原关联 |
| --- | ---: | --- |
| 普通继电器触点反馈及超时 | 36 | [批次追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-feedback-confirmed-20261118-r2/requirement-trace.json>) |
| 普通继电器测量报警及四路命令 | 43 | [批次追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/requirement-trace.json>) |
| 普通继电器访问保护及触点确认后再次失配 | 25 | [批次追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/requirement-trace.json>) · [逐例查阅](#继电器访问保护逐例查阅) |
| 普通继电器访问故障及拒绝后的错误登记 | 4 | [批次追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-access-faults-20261118-r1/retry-with-cache/approved-initialized/requirement-trace.json>) · [逐例查阅](#继电器访问故障逐例查阅) |

### SWSR-DSM-064

**待核证**　实际通信中断约 24 mA、1 s 设置的实测、2 s 安全动作总预算和 SIL 恢复约束。

| 子条件或验证范围 | 用例 | 原关联 |
| --- | ---: | --- |
| 启动发送 0x6800 控制字并回读，关闭时发送 0x1800 并回读，冷启动关闭不访问 SPI | 3 | [批次追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/ao-chain-20261118-r1/requirement-trace.json>) |
| 1,000 毫秒软件刷新边界和 999 毫秒不重复写入 | 2 | [批次追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/ao-chain-20261118-r1/requirement-trace.json>) |
| 关闭保护回读失败时拒绝测量，之后关闭成功也保留已锁存故障。正常关闭路径放行 | 2 | [批次追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/ao-diagnostics-20261118-r1/requirement-trace.json>) |
| 定时刷新、访问保护和直接测试 | 21 | [批次追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/ao-timer-direct-20261118-r1/requirement-trace.json>) |
| 普通电流访问保护与故障恢复 | 3 | [批次追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/ao-guards-20261118-r1/requirement-trace.json>) |

### SWSR-DSM-080

**待核证**　专用测试构建与交付固件的入口隔离、目标状态机和硬件权限。

| 子条件或验证范围 | 用例 | 原关联 |
| --- | ---: | --- |
| 定时刷新、访问保护和直接测试 | 16 | [批次追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/ao-timer-direct-20261118-r1/requirement-trace.json>) |

## 逐例查阅

点击用例名打开总报告中的通过条目。TST 行号定位当次导出的输入与预期。原始 XML 给出比较结果。

| VectorCAST 用例 | SWSR-DSM 编号 | 测试入口 | TST 行 | 匹配项 | 原始结果 |
| --- | --- | --- | ---: | ---: | --- |
| [ADB_ACCESS_RETURN_INVALID](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2336_ADB_ACCESS_RETURN_INVALID>) | 048 | ad5421.AD5421_EndAccess | 22–57 | 14 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002336.XML>) |
| [ADB_CHECKED_READ_NULL](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2326_ADB_CHECKED_READ_NULL>) | 048 | ad5421.AD5421_ReadRegChecked | 8230–8274 | 23 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002326.XML>) |
| [ADB_DIAG_GENERATION_SKIPS_ZERO](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2339_ADB_DIAG_GENERATION_SKIPS_ZERO>) | 048 | ad5421.AD5421_SaveDiagnostic | 8650–8700 | 22 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002339.XML>) |
| [ADB_FLOAT_12MA](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2287_ADB_FLOAT_12MA>) | 048 | ad5421.AD5421_SetCurrent | 8705–8738 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002287.XML>) |
| [ADB_FLOAT_20MA](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2289_ADB_FLOAT_20MA>) | 048 | ad5421.AD5421_SetCurrent | 8741–8774 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002289.XML>) |
| [ADB_FLOAT_4MA](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2286_ADB_FLOAT_4MA>) | 048 | ad5421.AD5421_SetCurrent | 8777–8810 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002286.XML>) |
| [ADB_FLOAT_HIGH](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2293_ADB_FLOAT_HIGH>) | 048 | ad5421.AD5421_SetCurrent | 8813–8846 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002293.XML>) |
| [ADB_FLOAT_LOW](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2281_ADB_FLOAT_LOW>) | 048 | ad5421.AD5421_SetCurrent | 8849–8882 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002281.XML>) |
| [ADB_FLOAT_MAX](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2291_ADB_FLOAT_MAX>) | 048 | ad5421.AD5421_SetCurrent | 8885–8918 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002291.XML>) |
| [ADB_FLOAT_MAX_MINUS_ULP](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2290_ADB_FLOAT_MAX_MINUS_ULP>) | 048 | ad5421.AD5421_SetCurrent | 8921–8954 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002290.XML>) |
| [ADB_FLOAT_MAX_PLUS_ULP](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2292_ADB_FLOAT_MAX_PLUS_ULP>) | 048 | ad5421.AD5421_SetCurrent | 8957–8990 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002292.XML>) |
| [ADB_FLOAT_MID_SPAN](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2288_ADB_FLOAT_MID_SPAN>) | 048 | ad5421.AD5421_SetCurrent | 8993–9026 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002288.XML>) |
| [ADB_FLOAT_MIN](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2284_ADB_FLOAT_MIN>) | 048 | ad5421.AD5421_SetCurrent | 9029–9062 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002284.XML>) |
| [ADB_FLOAT_MIN_MINUS_ULP](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2283_ADB_FLOAT_MIN_MINUS_ULP>) | 048 | ad5421.AD5421_SetCurrent | 9065–9098 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002283.XML>) |
| [ADB_FLOAT_MIN_PLUS_ULP](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2285_ADB_FLOAT_MIN_PLUS_ULP>) | 048 | ad5421.AD5421_SetCurrent | 9101–9134 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002285.XML>) |
| [ADB_FLOAT_NEGATIVE_MAX_FINITE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2282_ADB_FLOAT_NEGATIVE_MAX_FINITE>) | 048 | ad5421.AD5421_SetCurrent | 9137–9170 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002282.XML>) |
| [ADB_FRAME_LEDGER_BUSY_CONTROL](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2332_ADB_FRAME_LEDGER_BUSY_CONTROL>) | 048 | ad5421.WriteControlRegister | 10009–10053 | 23 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002332.XML>) |
| [ADB_FRAME_LEDGER_BUSY_READ](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2330_ADB_FRAME_LEDGER_BUSY_READ>) | 048 | ad5421.AD5421_ReadRegChecked | 8277–8325 | 24 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002330.XML>) |
| [ADB_FRAME_LEDGER_BUSY_WRITE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2331_ADB_FRAME_LEDGER_BUSY_WRITE>) | 048 | ad5421.AD5421_WriteReg | 9877–9922 | 23 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002331.XML>) |
| [ADB_INIT_X100](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2316_ADB_INIT_X100>) | 048 | ad5421.AD5421_InitCurrentX100 | 7915–7955 | 20 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002316.XML>) |
| [ADB_INIT_X1000](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2315_ADB_INIT_X1000>) | 048 | ad5421.AD5421_InitCurrentX1000 | 8003–8043 | 20 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002315.XML>) |
| [ADB_INIT_X100_SATURATES](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2317_ADB_INIT_X100_SATURATES>) | 048 | ad5421.AD5421_InitCurrentX100 | 7958–7998 | 20 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002317.XML>) |
| [ADB_LEGACY_CURRENT_READ_DIAG_ONLY](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2325_ADB_LEGACY_CURRENT_READ_DIAG_ONLY>) | 048 | ad5421.AD5421_ReadCurrent | 8139–8184 | 25 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002325.XML>) |
| [ADB_LEGACY_INIT_USES_PARAMETER](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2321_ADB_LEGACY_INIT_USES_PARAMETER>) | 048 | ad5421.Ad5421Init | 9927–9967 | 20 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002321.XML>) |
| [ADB_LEGACY_VOID_INIT](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2312_ADB_LEGACY_VOID_INIT>) | 048 | ad5421.AD5421_Init | 7879–7910 | 12 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002312.XML>) |
| [ADB_READ_CLOSED_CLEARS_OUTPUT_WITHOUT_DIAG](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2329_ADB_READ_CLOSED_CLEARS_OUTPUT_WITHOUT_DIAG>) | 048 | ad5421.AD5421_ReadRegChecked | 8328–8366 | 14 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002329.XML>) |
| [ADB_READ_COMMAND_TIMEOUT](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2327_ADB_READ_COMMAND_TIMEOUT>) | 048 | ad5421.AD5421_ReadRegChecked | 8369–8420 | 25 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002327.XML>) |
| [ADB_READ_DATA_ERROR](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2328_ADB_READ_DATA_ERROR>) | 048 | ad5421.AD5421_ReadRegChecked | 8423–8475 | 26 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002328.XML>) |
| [ADB_READ_REGISTER_ENDIAN](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2322_ADB_READ_REGISTER_ENDIAN>) | 048 | ad5421.AD5421_ReadReg | 8189–8225 | 15 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002322.XML>) |
| [ADB_RECOVER_X100](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2319_ADB_RECOVER_X100>) | 048 | ad5421.AD5421_RecoverCurrentX100 | 8480–8520 | 20 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002319.XML>) |
| [ADB_RECOVER_X1000](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2318_ADB_RECOVER_X1000>) | 048 | ad5421.AD5421_RecoverCurrentX1000 | 8568–8608 | 20 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002318.XML>) |
| [ADB_RECOVER_X100_SATURATES](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2320_ADB_RECOVER_X100_SATURATES>) | 048 | ad5421.AD5421_RecoverCurrentX100 | 8523–8563 | 20 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002320.XML>) |
| [ADB_REENTRANT_READ_NO_SECOND_FRAME](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2333_ADB_REENTRANT_READ_NO_SECOND_FRAME>) | 048 | ad5421.AD5421_SetCurrentX1000 | 9537–9584 | 26 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002333.XML>) |
| [ADB_RESET_WAIT_1](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2314_ADB_RESET_WAIT_1>) | 048 | ad5421.ResetAD5421 | 9972–10004 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002314.XML>) |
| [ADB_RESET_WAIT_10](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2313_ADB_RESET_WAIT_10>) | 048 | ad5421.AD5421_Reset | 8613–8645 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002313.XML>) |
| [ADB_SEQUENCE_CLOSED_BETWEEN_FRAMES](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2335_ADB_SEQUENCE_CLOSED_BETWEEN_FRAMES>) | 048 | ad5421.AD5421_InitProtectedCurrentX1000 | 8048–8087 | 18 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002335.XML>) |
| [ADB_SEQUENCE_LEDGER_BUSY](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2334_ADB_SEQUENCE_LEDGER_BUSY>) | 048 | ad5421.AD5421_InitProtectedCurrentX1000 | 8090–8134 | 23 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002334.XML>) |
| [ADB_SEQUENCE_RETURN_INVALID](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2337_ADB_SEQUENCE_RETURN_INVALID>) | 048 | ad5421.AD5421_EndSequence | 62–97 | 14 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002337.XML>) |
| [ADB_SNAPSHOT_NULL_NO_SIDE_EFFECT](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2338_ADB_SNAPSHOT_NULL_NO_SIDE_EFFECT>) | 048 | ad5421.AD5421_GetDiagnosticSnapshot | 102–134 | 12 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002338.XML>) |
| [ADB_STATUS_PRESERVES_RAW_LOW_BITS](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2323_ADB_STATUS_PRESERVES_RAW_LOW_BITS>) | 048 | ad5421.AD5421_GetStatus | 7791–7826 | 15 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002323.XML>) |
| [ADB_STATUS_PROPAGATES_ERROR_BITS](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2324_ADB_STATUS_PROPAGATES_ERROR_BITS>) | 048 | ad5421.AD5421_GetStatus | 7829–7874 | 25 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002324.XML>) |
| [ADB_X1000_13600](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2297_ADB_X1000_13600>) | 048 | ad5421.AD5421_SetCurrentX1000 | 9587–9620 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002297.XML>) |
| [ADB_X1000_23999](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2298_ADB_X1000_23999>) | 048 | ad5421.AD5421_SetCurrentX1000 | 9623–9656 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002298.XML>) |
| [ADB_X1000_24000](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2299_ADB_X1000_24000>) | 048 | ad5421.AD5421_SetCurrentX1000 | 9659–9692 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002299.XML>) |
| [ADB_X1000_24001](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2300_ADB_X1000_24001>) | 048 | ad5421.AD5421_SetCurrentX1000 | 9695–9728 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002300.XML>) |
| [ADB_X1000_3199](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2294_ADB_X1000_3199>) | 048 | ad5421.AD5421_SetCurrentX1000 | 9731–9764 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002294.XML>) |
| [ADB_X1000_3200](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2295_ADB_X1000_3200>) | 048 | ad5421.AD5421_SetCurrentX1000 | 9767–9800 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002295.XML>) |
| [ADB_X1000_3201](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2296_ADB_X1000_3201>) | 048 | ad5421.AD5421_SetCurrentX1000 | 9803–9836 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002296.XML>) |
| [ADB_X1000_4294967295](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2301_ADB_X1000_4294967295>) | 048 | ad5421.AD5421_SetCurrentX1000 | 9839–9872 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002301.XML>) |
| [ADB_X100_1360](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2305_ADB_X100_1360>) | 048 | ad5421.AD5421_SetCurrentX100 | 9175–9208 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002305.XML>) |
| [ADB_X100_2399](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2306_ADB_X100_2399>) | 048 | ad5421.AD5421_SetCurrentX100 | 9211–9244 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002306.XML>) |
| [ADB_X100_2400](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2307_ADB_X100_2400>) | 048 | ad5421.AD5421_SetCurrentX100 | 9247–9280 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002307.XML>) |
| [ADB_X100_2401](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2308_ADB_X100_2401>) | 048 | ad5421.AD5421_SetCurrentX100 | 9283–9316 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002308.XML>) |
| [ADB_X100_319](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2302_ADB_X100_319>) | 048 | ad5421.AD5421_SetCurrentX100 | 9319–9352 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002302.XML>) |
| [ADB_X100_320](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2303_ADB_X100_320>) | 048 | ad5421.AD5421_SetCurrentX100 | 9355–9388 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002303.XML>) |
| [ADB_X100_321](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2304_ADB_X100_321>) | 048 | ad5421.AD5421_SetCurrentX100 | 9391–9424 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002304.XML>) |
| [ADB_X100_429496729](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2309_ADB_X100_429496729>) | 048 | ad5421.AD5421_SetCurrentX100 | 9427–9460 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002309.XML>) |
| [ADB_X100_4294967295](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2311_ADB_X100_4294967295>) | 048 | ad5421.AD5421_SetCurrentX100 | 9463–9496 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002311.XML>) |
| [ADB_X100_429496730](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2310_ADB_X100_429496730>) | 048 | ad5421.AD5421_SetCurrentX100 | 9499–9532 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002310.XML>) |
| [AOC_DAC_TIMEOUT_NO_GOOD_CACHE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2115_AOC_DAC_TIMEOUT_NO_GOOD_CACHE>) | 048 | ao_output.AoOutput_Update | 30121–30188 | 32 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002115.XML>) |
| [AOC_DISABLED_COLD](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2092_AOC_DISABLED_COLD>) | 064 | ao_output.AoOutput_Init | 13530–13572 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002092.XML>) |
| [AOC_PERIODIC_REWRITE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2124_AOC_PERIODIC_REWRITE>) | 064 | ao_output.AoOutput_Update | 30856–30935 | 42 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002124.XML>) |
| [AOC_PROTECTION_CLOSE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2123_AOC_PROTECTION_CLOSE>) | 064 | ao_output.AoOutput_Update | 30938–31017 | 42 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002123.XML>) |
| [AOC_REFRESH_999MS_NO_WRITE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2125_AOC_REFRESH_999MS_NO_WRITE>) | 064 | ao_output.AoOutput_Update | 31101–31177 | 39 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002125.XML>) |
| [AOC_SENSOR_MOTOR_READY](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2100_AOC_SENSOR_MOTOR_READY>) | 048 | ao_output.AoOutput_Update | 31314–31380 | 31 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002100.XML>) |
| [AOC_TANK_MIDPOINT](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2095_AOC_TANK_MIDPOINT>) | 048、064 | ao_output.AoOutput_Update | 31666–31731 | 31 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002095.XML>) |
| [AOC_WATER_MIDPOINT](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2098_AOC_WATER_MIDPOINT>) | 048 | ao_output.AoOutput_Update | 32140–32205 | 31 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002098.XML>) |
| [AOF_DISABLE_AFTER_HEALTHY](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2152_AOF_DISABLE_AFTER_HEALTHY>) | 064 | ao_output.AoOutput_Update | 32341–32419 | 44 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002152.XML>) |
| [AOF_DISABLE_MISMATCH_THEN_CLOSE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2151_AOF_DISABLE_MISMATCH_THEN_CLOSE>) | 064 | ao_output.AoOutput_Update | 32422–32528 | 69 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002151.XML>) |
| [AOF_INIT_CONTROL_MISMATCH_HART](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2133_AOF_INIT_CONTROL_MISMATCH_HART>) | 048 | ao_output.AoOutput_Init | 13736–13800 | 32 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002133.XML>) |
| [AOF_INIT_CONTROL_READ_COMMAND_TIMEOUT](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2128_AOF_INIT_CONTROL_READ_COMMAND_TIMEOUT>) | 048 | ao_output.AoOutput_Init | 13803–13866 | 31 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002128.XML>) |
| [AOF_INIT_CONTROL_READ_DATA_TIMEOUT](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2129_AOF_INIT_CONTROL_READ_DATA_TIMEOUT>) | 048 | ao_output.AoOutput_Init | 13869–13933 | 32 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002129.XML>) |
| [AOF_INIT_CONTROL_WRITE_TIMEOUT](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2127_AOF_INIT_CONTROL_WRITE_TIMEOUT>) | 048 | ao_output.AoOutput_Init | 13936–13998 | 30 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002127.XML>) |
| [AOF_INIT_DAC_WRITE_TIMEOUT](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2130_AOF_INIT_DAC_WRITE_TIMEOUT>) | 048 | ao_output.AoOutput_Init | 14001–14066 | 33 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002130.XML>) |
| [AOF_INIT_FAULT_READ_COMMAND_TIMEOUT](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2131_AOF_INIT_FAULT_READ_COMMAND_TIMEOUT>) | 048 | ao_output.AoOutput_Init | 14211–14277 | 34 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002131.XML>) |
| [AOF_INIT_FAULT_READ_DATA_TIMEOUT](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2132_AOF_INIT_FAULT_READ_DATA_TIMEOUT>) | 048 | ao_output.AoOutput_Init | 14280–14347 | 35 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002132.XML>) |
| [AOF_INIT_MISMATCH_DEFERRED](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2134_AOF_INIT_MISMATCH_DEFERRED>) | 048 | ao_output.AoOutput_Init | 14350–14417 | 34 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002134.XML>) |
| [AOF_INIT_RESET_TIMEOUT](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2126_AOF_INIT_RESET_TIMEOUT>) | 048 | ao_output.AoOutput_Init | 14420–14481 | 29 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002126.XML>) |
| [AOF_INIT_RETRY_THEN_VERIFY](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2150_AOF_INIT_RETRY_THEN_VERIFY>) | 048 | ao_output.AoOutput_Update | 32531–32661 | 87 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002150.XML>) |
| [AOF_RECOVER_CONFIRM_DAC_TIMEOUT](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2147_AOF_RECOVER_CONFIRM_DAC_TIMEOUT>) | 048 | ao_output.AoOutput_Update | 32664–32773 | 68 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002147.XML>) |
| [AOF_RECOVER_FIRST_FAULT_STICKY](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2148_AOF_RECOVER_FIRST_FAULT_STICKY>) | 048 | ao_output.AoOutput_Update | 32776–32890 | 73 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002148.XML>) |
| [AOF_RECOVER_REINIT_STAYS_BLOCKED](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2149_AOF_RECOVER_REINIT_STAYS_BLOCKED>) | 048 | ao_output.AoOutput_Update | 32893–33016 | 81 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002149.XML>) |
| [AOF_RECOVER_THERMAL_999_1000](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2146_AOF_RECOVER_THERMAL_999_1000>) | 048 | ao_output.AoOutput_Update | 33019–33135 | 74 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002146.XML>) |
| [AOF_RUN_INTERNAL_PRIORITY](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2138_AOF_RUN_INTERNAL_PRIORITY>) | 048 | ao_output.AoOutput_Update | 33138–33231 | 58 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002138.XML>) |
| [AOF_RUN_LOOP_HIGH](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2139_AOF_RUN_LOOP_HIGH>) | 048 | ao_output.AoOutput_Update | 33234–33327 | 58 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002139.XML>) |
| [AOF_RUN_LOOP_LOW](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2140_AOF_RUN_LOOP_LOW>) | 048 | ao_output.AoOutput_Update | 33330–33423 | 58 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002140.XML>) |
| [AOF_RUN_OVERTEMP_SHUTDOWN](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2142_AOF_RUN_OVERTEMP_SHUTDOWN>) | 048 | ao_output.AoOutput_Update | 33426–33512 | 51 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002142.XML>) |
| [AOF_RUN_OVERTEMP_WARNING](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2143_AOF_RUN_OVERTEMP_WARNING>) | 048 | ao_output.AoOutput_Update | 33515–33601 | 51 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002143.XML>) |
| [AOF_RUN_VOLTAGE_LOW](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2141_AOF_RUN_VOLTAGE_LOW>) | 048 | ao_output.AoOutput_Update | 33793–33886 | 58 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002141.XML>) |
| [AOG_CLOSE_AFTER_READFAULT_BEFORE_DAC](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2245_AOG_CLOSE_AFTER_READFAULT_BEFORE_DAC>) | 048 | ao_output.AoOutput_Update | 33889–33948 | 21 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002245.XML>) |
| [AOG_CLOSE_AFTER_RESET_FRAME](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2244_AOG_CLOSE_AFTER_RESET_FRAME>) | 048、064 | ao_output.AoOutput_Init | 14484–14530 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002244.XML>) |
| [AOG_COLD_UPDATE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2243_AOG_COLD_UPDATE>) | 048 | ao_output.AoOutput_Update | 33951–33995 | 12 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002243.XML>) |
| [AOG_COMMUNICATION_DIAG_GATE_CLOSED](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2256_AOG_COMMUNICATION_DIAG_GATE_CLOSED>) | 048 | ao_output.AoOutput_ProcessCommunicationInternal | 20517–20570 | 18 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002256.XML>) |
| [AOG_DAMPING_CHANGE_PRESERVES_LAST_VALID](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2252_AOG_DAMPING_CHANGE_PRESERVES_LAST_VALID>) | 048 | ao_output.AoOutput_Update | 33998–34062 | 22 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002252.XML>) |
| [AOG_DAMPING_CHANGE_RESEEDS_FILTER](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2251_AOG_DAMPING_CHANGE_RESEEDS_FILTER>) | 048 | ao_output.AoOutput_Update | 34065–34132 | 23 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002251.XML>) |
| [AOG_DIAGNOSTIC_GATED_POLL](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2255_AOG_DIAGNOSTIC_GATED_POLL>) | 048 | ao_output.AoOutput_PollDiagnosticsThrottled | 20458–20512 | 18 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002255.XML>) |
| [AOG_DISABLED_INIT_BAD_CONTROL_ECHO](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2246_AOG_DISABLED_INIT_BAD_CONTROL_ECHO>) | 048 | ao_output.AoOutput_Init | 14533–14592 | 23 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002246.XML>) |
| [AOG_DRIVER_STATUS_PASSTHROUGH_CONDITION](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2268_AOG_DRIVER_STATUS_PASSTHROUGH_CONDITION>) | 048 | ao_output.AoOutput_RecordRuntimeDriverError | 29492–29540 | 11 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002268.XML>) |
| [AOG_DRIVER_STATUS_PASSTHROUGH_SWITCH](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2267_AOG_DRIVER_STATUS_PASSTHROUGH_SWITCH>) | 048 | ao_output.AoOutput_RecordRuntimeDriverError | 29543–29591 | 11 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002267.XML>) |
| [AOG_END_INVALID_CONFIGURATION_LOGS_REFUSAL](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2253_AOG_END_INVALID_CONFIGURATION_LOGS_REFUSAL>) | 048 | ao_output.AoOutput_EndDirectTest | 11474–11533 | 22 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002253.XML>) |
| [AOG_INVALID_LEASE_PRESERVE_EXISTING_ERROR](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2266_AOG_INVALID_LEASE_PRESERVE_EXISTING_ERROR>) | 048 | ao_output.AoOutput_LeaveUpdate | 20313–20359 | 12 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002266.XML>) |
| [AOG_INVALID_LEASE_RECORD_IF_EMPTY](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2265_AOG_INVALID_LEASE_RECORD_IF_EMPTY>) | 048 | ao_output.AoOutput_LeaveUpdate | 20362–20408 | 12 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002265.XML>) |
| [AOG_PROTECTION_STOP_CLOSED_NO_NEW_FRAME](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2280_AOG_PROTECTION_STOP_CLOSED_NO_NEW_FRAME>) | 048、064 | ao_output.AoOutput_StopCommunicationProtection | 30059–30116 | 19 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002280.XML>) |
| [AOG_RECOVERY_CANCELLED_AFTER_READFAULT](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2247_AOG_RECOVERY_CANCELLED_AFTER_READFAULT>) | 048 | ao_output.AoOutput_Update | 34135–34196 | 24 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002247.XML>) |
| [AOG_RECOVERY_PERSISTENT_SAME_ERROR](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2249_AOG_RECOVERY_PERSISTENT_SAME_ERROR>) | 048 | ao_output.AoOutput_Update | 34199–34266 | 31 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002249.XML>) |
| [AOG_RECOVERY_RESET_NEW_ERROR](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2248_AOG_RECOVERY_RESET_NEW_ERROR>) | 048 | ao_output.AoOutput_Update | 34269–34331 | 25 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002248.XML>) |
| [AOG_RECOVERY_WITHOUT_SUCCESSFUL_HISTORY](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2250_AOG_RECOVERY_WITHOUT_SUCCESSFUL_HISTORY>) | 048 | ao_output.AoOutput_Update | 34334–34402 | 30 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002250.XML>) |
| [AOG_UPDATE_DIAGNOSTIC_GATE_CLOSED](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2257_AOG_UPDATE_DIAGNOSTIC_GATE_CLOSED>) | 048 | ao_output.AoOutput_UpdateInternal | 34548–34602 | 18 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002257.XML>) |
| [AOG_VERIFY_DIAGNOSTIC_GATE_CLOSED](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2258_AOG_VERIFY_DIAGNOSTIC_GATE_CLOSED>) | 048、064 | ao_output.AoOutput_UpdateInternal | 34605–34667 | 22 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002258.XML>) |
| [AOL_INIT_BUSY_NO_SPI](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2239_AOL_INIT_BUSY_NO_SPI>) | 048 | ao_output.AoOutput_Init | 14595–14637 | 7 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002239.XML>) |
| [AOL_INIT_BUSY_RETURNS_EXISTING_ERROR](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2241_AOL_INIT_BUSY_RETURNS_EXISTING_ERROR>) | 048 | ao_output.AoOutput_Init | 14640–14684 | 7 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002241.XML>) |
| [AOL_INIT_CLOSED_NO_SPI](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2237_AOL_INIT_CLOSED_NO_SPI>) | 048 | ao_output.AoOutput_Init | 14687–14729 | 7 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002237.XML>) |
| [AOL_LOG_CHANGED_DETAIL_SAME_CODE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2231_AOL_LOG_CHANGED_DETAIL_SAME_CODE>) | 048 | ao_output.AoOutput_ProcessDeferredDiagnostics | 21390–21999 | 564 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002231.XML>) |
| [AOL_LOG_CONTROL_COMMAND_BUSY](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2226_AOL_LOG_CONTROL_COMMAND_BUSY>) | 048 | ao_output.AoOutput_ProcessDeferredDiagnostics | 22002–22321 | 281 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002226.XML>) |
| [AOL_LOG_CONTROL_DATA_TIMEOUT](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2227_AOL_LOG_CONTROL_DATA_TIMEOUT>) | 048 | ao_output.AoOutput_ProcessDeferredDiagnostics | 22324–22646 | 284 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002227.XML>) |
| [AOL_LOG_CONTROL_ECHO_MISMATCH](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2228_AOL_LOG_CONTROL_ECHO_MISMATCH>) | 048 | ao_output.AoOutput_ProcessDeferredDiagnostics | 22649–22971 | 285 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002228.XML>) |
| [AOL_LOG_CONTROL_WRITE_ERROR](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2225_AOL_LOG_CONTROL_WRITE_ERROR>) | 048 | ao_output.AoOutput_ProcessDeferredDiagnostics | 22974–23292 | 280 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002225.XML>) |
| [AOL_LOG_RECOVERY_QUEUE_ORDER](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2232_AOL_LOG_RECOVERY_QUEUE_ORDER>) | 033、048 | ao_output.AoOutput_ProcessDeferredDiagnostics | 23295–24039 | 699 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002232.XML>) |
| [AOL_LOG_REPEAT_FAULT_NO_DUPLICATE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2230_AOL_LOG_REPEAT_FAULT_NO_DUPLICATE>) | 048 | ao_output.AoOutput_ProcessDeferredDiagnostics | 24042–24378 | 292 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002230.XML>) |
| [AOL_LOG_RESET_TIMEOUT](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2224_AOL_LOG_RESET_TIMEOUT>) | 048 | ao_output.AoOutput_ProcessDeferredDiagnostics | 24381–24698 | 279 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002224.XML>) |
| [AOL_LOG_RUNTIME_FAULT](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2229_AOL_LOG_RUNTIME_FAULT>) | 048 | ao_output.AoOutput_ProcessDeferredDiagnostics | 24701–25031 | 290 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002229.XML>) |
| [AOL_UPDATE_BUSY_HEALTHY_NO_SPI](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2240_AOL_UPDATE_BUSY_HEALTHY_NO_SPI>) | 048 | ao_output.AoOutput_Update | 34405–34449 | 7 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002240.XML>) |
| [AOL_UPDATE_BUSY_SUPPRESSES_DRIVER_RETURN](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2242_AOL_UPDATE_BUSY_SUPPRESSES_DRIVER_RETURN>) | 048 | ao_output.AoOutput_Update | 34452–34496 | 7 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002242.XML>) |
| [AOL_UPDATE_CLOSED_NO_SPI](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2238_AOL_UPDATE_CLOSED_NO_SPI>) | 048 | ao_output.AoOutput_Update | 34499–34543 | 7 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002238.XML>) |
| [AOT_BEGIN_CURRENT_BLOCKED](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2176_AOT_BEGIN_CURRENT_BLOCKED>) | 080 | ao_output.AoOutput_BeginDirectTest | 10060–10136 | 43 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002176.XML>) |
| [AOT_BEGIN_GATE_CLOSED](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2174_AOT_BEGIN_GATE_CLOSED>) | 080 | ao_output.AoOutput_BeginDirectTest | 10139–10209 | 35 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002174.XML>) |
| [AOT_BEGIN_HART_BLOCKED](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2177_AOT_BEGIN_HART_BLOCKED>) | 080 | ao_output.AoOutput_BeginDirectTest | 10212–10288 | 42 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002177.XML>) |
| [AOT_BEGIN_INVALID_MODE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2178_AOT_BEGIN_INVALID_MODE>) | 080 | ao_output.AoOutput_BeginDirectTest | 10291–10367 | 42 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002178.XML>) |
| [AOT_BEGIN_IN_ISR](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2175_AOT_BEGIN_IN_ISR>) | 080 | ao_output.AoOutput_BeginDirectTest | 10370–10440 | 35 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002175.XML>) |
| [AOT_BEGIN_LEDGER_BUSY](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2173_AOT_BEGIN_LEDGER_BUSY>) | 080 | ao_output.AoOutput_BeginDirectTest | 10443–10515 | 36 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002173.XML>) |
| [AOT_BEGIN_WATCHDOG_CLOSE_FAILURE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2188_AOT_BEGIN_WATCHDOG_CLOSE_FAILURE>) | 048、080 | ao_output.AoOutput_BeginDirectTest | 10518–10598 | 45 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002188.XML>) |
| [AOT_BUSINESS_ONLY](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2154_AOT_BUSINESS_ONLY>) | 064 | ao_output.AoOutput_ProcessPendingTimerRefresh | 26943–27041 | 59 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002154.XML>) |
| [AOT_BUSINESS_THEN_COMM](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2156_AOT_BUSINESS_THEN_COMM>) | 064 | ao_output.AoOutput_ProcessPendingTimerRefresh | 27044–27159 | 73 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002156.XML>) |
| [AOT_CLOSED_GATE_DROPS_PENDING](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2172_AOT_CLOSED_GATE_DROPS_PENDING>) | 064 | ao_output.AoOutput_ProcessPendingTimerRefresh | 27162–27273 | 70 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002172.XML>) |
| [AOT_COLD_COMM_NO_TRANSPORT](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2161_AOT_COLD_COMM_NO_TRANSPORT>) | 064 | ao_output.AoOutput_ProcessPendingTimerRefresh | 27276–27345 | 35 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002161.XML>) |
| [AOT_COMM_CLOSES_WATCHDOG](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2163_AOT_COMM_CLOSES_WATCHDOG>) | 064 | ao_output.AoOutput_ProcessPendingTimerRefresh | 27348–27445 | 59 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002163.XML>) |
| [AOT_COMM_COALESCED_WITHOUT_WRITE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2157_AOT_COMM_COALESCED_WITHOUT_WRITE>) | 064 | ao_output.AoOutput_ProcessPendingTimerRefresh | 27448–27562 | 72 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002157.XML>) |
| [AOT_COMM_HART_READS_DIAGNOSTIC](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2167_AOT_COMM_HART_READS_DIAGNOSTIC>) | 064 | ao_output.AoOutput_ProcessPendingTimerRefresh | 27565–27645 | 44 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002167.XML>) |
| [AOT_COMM_INVALID_MODE_REPORTS_ERROR](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2165_AOT_COMM_INVALID_MODE_REPORTS_ERROR>) | 064 | ao_output.AoOutput_ProcessPendingTimerRefresh | 27648–27727 | 42 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002165.XML>) |
| [AOT_COMM_ONLY](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2153_AOT_COMM_ONLY>) | 064 | ao_output.AoOutput_ProcessPendingTimerRefresh | 27730–27842 | 72 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002153.XML>) |
| [AOT_COMM_PRESERVES_EARLIER_DEVICE_ERROR](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2166_AOT_COMM_PRESERVES_EARLIER_DEVICE_ERROR>) | 064 | ao_output.AoOutput_ProcessPendingTimerRefresh | 27845–27924 | 42 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002166.XML>) |
| [AOT_COMM_SPI_TIMEOUT_RETURNS_FAULT](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2169_AOT_COMM_SPI_TIMEOUT_RETURNS_FAULT>) | 048、064 | ao_output.AoOutput_ProcessPendingTimerRefresh | 27927–28009 | 46 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002169.XML>) |
| [AOT_COMM_THEN_BUSINESS](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2155_AOT_COMM_THEN_BUSINESS>) | 064 | ao_output.AoOutput_ProcessPendingTimerRefresh | 28012–28127 | 73 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002155.XML>) |
| [AOT_COMM_THERMAL_RETURNS_FAULT](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2168_AOT_COMM_THERMAL_RETURNS_FAULT>) | 048、064 | ao_output.AoOutput_ProcessPendingTimerRefresh | 28130–28228 | 60 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002168.XML>) |
| [AOT_COMM_WITH_UNREADY_DRIVER](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2164_AOT_COMM_WITH_UNREADY_DRIVER>) | 064 | ao_output.AoOutput_ProcessPendingTimerRefresh | 28231–28303 | 36 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002164.XML>) |
| [AOT_DIRECT_OWNS_SERVICE_PENDING_STAYS](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2187_AOT_DIRECT_OWNS_SERVICE_PENDING_STAYS>) | 064、080 | ao_output.AoOutput_ProcessPendingTimerRefresh | 28306–28423 | 77 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002187.XML>) |
| [AOT_DISABLED_COMM_NO_TRANSPORT](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2162_AOT_DISABLED_COMM_NO_TRANSPORT>) | 064 | ao_output.AoOutput_ProcessPendingTimerRefresh | 28426–28497 | 35 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002162.XML>) |
| [AOT_END_DISABLED_WITH_DIRECT_WRITE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2180_AOT_END_DISABLED_WITH_DIRECT_WRITE>) | 048、080 | ao_output.AoOutput_EndDirectTest | 11536–11636 | 64 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002180.XML>) |
| [AOT_END_FINAL_WRITE_FAILURE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2183_AOT_END_FINAL_WRITE_FAILURE>) | 048、080 | ao_output.AoOutput_EndDirectTest | 11639–11765 | 84 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002183.XML>) |
| [AOT_END_INVALID_CONFIG_RELEASES](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2185_AOT_END_INVALID_CONFIG_RELEASES>) | 048、080 | ao_output.AoOutput_BeginDirectTest | 10601–10702 | 63 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002185.XML>) |
| [AOT_END_ISR_REJECTS_THEN_THREAD_RELEASES](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2186_AOT_END_ISR_REJECTS_THEN_THREAD_RELEASES>) | 048、080 | ao_output.AoOutput_EndDirectTest | 11768–11884 | 77 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002186.XML>) |
| [AOT_END_REINIT_FAILURE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2182_AOT_END_REINIT_FAILURE>) | 048、080 | ao_output.AoOutput_EndDirectTest | 11887–12004 | 75 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002182.XML>) |
| [AOT_END_REJECTS_UNINITIALIZED](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2184_AOT_END_REJECTS_UNINITIALIZED>) | 048、080 | ao_output.AoOutput_EndDirectTest | 12007–12076 | 35 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002184.XML>) |
| [AOT_END_RESTORES_CURRENT](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2181_AOT_END_RESTORES_CURRENT>) | 048、080 | ao_output.AoOutput_EndDirectTest | 12079–12204 | 84 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002181.XML>) |
| [AOT_END_WITHOUT_BEGIN](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2179_AOT_END_WITHOUT_BEGIN>) | 048、080 | ao_output.AoOutput_EndDirectTest | 12207–12276 | 35 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002179.XML>) |
| [AOT_FRAME_BUSY_RETRY](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2170_AOT_FRAME_BUSY_RETRY>) | 064 | ao_output.AoOutput_ProcessPendingTimerRefresh | 28500–28598 | 61 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002170.XML>) |
| [AOT_LEDGER_BUSY_PRESERVES_REQUEST](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2171_AOT_LEDGER_BUSY_PRESERVES_REQUEST>) | 064 | ao_output.AoOutput_ProcessPendingTimerRefresh | 28601–28700 | 60 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002171.XML>) |
| [AOT_NESTED_PAUSE_PRESERVES_OLD_REQUEST](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2158_AOT_NESTED_PAUSE_PRESERVES_OLD_REQUEST>) | 064 | ao_output.AoOutput_ProcessPendingTimerRefresh | 28703–28837 | 87 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002158.XML>) |
| [AOT_PAUSE_REJECTS_NEW_REQUESTS](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2159_AOT_PAUSE_REJECTS_NEW_REQUESTS>) | 064 | ao_output.AoOutput_ProcessPendingTimerRefresh | 28840–28950 | 70 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002159.XML>) |
| [AOT_RESUME_ALREADY_ZERO](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2160_AOT_RESUME_ALREADY_ZERO>) | 064 | ao_output.AoOutput_ProcessPendingTimerRefresh | 28953–29065 | 72 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002160.XML>) |
| [RFA_ALARM_MODE_OFF](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2413_RFA_ALARM_MODE_OFF>) | 049 | relay_output.RelayOutput_Update | 42140–42219 | 39 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002413.XML>) |
| [RFA_ALL_FOUR_CHANNELS](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2390_RFA_ALL_FOUR_CHANNELS>) | 049 | relay_output.RelayOutput_Update | 42222–42400 | 99 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002390.XML>) |
| [RFA_CLEAR_PARTIAL_HIGH](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2411_RFA_CLEAR_PARTIAL_HIGH>) | 049 | relay_output.RelayOutput_Update | 42403–42531 | 75 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002411.XML>) |
| [RFA_CLEAR_PREVENTED_WHILE_ACTIVE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2410_RFA_CLEAR_PREVENTED_WHILE_ACTIVE>) | 049 | relay_output.RelayOutput_Update | 42534–42663 | 75 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002410.XML>) |
| [RFA_DISABLED_CHANNEL](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2414_RFA_DISABLED_CHANNEL>) | 049 | relay_output.RelayOutput_Update | 42666–42722 | 21 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002414.XML>) |
| [RFA_HIGH_LIMITS](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2376_RFA_HIGH_LIMITS>) | 049 | relay_output.RelayOutput_Update | 42725–42948 | 147 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002376.XML>) |
| [RFA_INVALID_ALL_ALARMS](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2406_RFA_INVALID_ALL_ALARMS>) | 049 | relay_output.RelayOutput_Update | 42951–43054 | 57 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002406.XML>) |
| [RFA_INVALID_H](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2403_RFA_INVALID_H>) | 049 | relay_output.RelayOutput_Update | 43057–43160 | 57 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002403.XML>) |
| [RFA_INVALID_HH_H](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2402_RFA_INVALID_HH_H>) | 049 | relay_output.RelayOutput_Update | 43163–43266 | 57 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002402.XML>) |
| [RFA_INVALID_L](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2404_RFA_INVALID_L>) | 049 | relay_output.RelayOutput_Update | 43269–43372 | 57 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002404.XML>) |
| [RFA_INVALID_LL_L](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2405_RFA_INVALID_LL_L>) | 049 | relay_output.RelayOutput_Update | 43375–43478 | 57 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002405.XML>) |
| [RFA_INVALID_NO_ALARM](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2401_RFA_INVALID_NO_ALARM>) | 049 | relay_output.RelayOutput_Update | 43481–43584 | 57 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002401.XML>) |
| [RFA_INVALID_REPLACES_LATCHED_STATE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2412_RFA_INVALID_REPLACES_LATCHED_STATE>) | 049 | relay_output.RelayOutput_Update | 43587–43690 | 57 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002412.XML>) |
| [RFA_INVALID_UNSELECTED_ALARM](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2407_RFA_INVALID_UNSELECTED_ALARM>) | 049 | relay_output.RelayOutput_Update | 43693–43748 | 21 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002407.XML>) |
| [RFA_LATCH_HIGH](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2408_RFA_LATCH_HIGH>) | 049 | relay_output.RelayOutput_Update | 43751–43879 | 75 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002408.XML>) |
| [RFA_LATCH_LOW](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2409_RFA_LATCH_LOW>) | 049 | relay_output.RelayOutput_Update | 43882–44010 | 75 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002409.XML>) |
| [RFA_LEVEL_AT_SURFACE_UNSTABLE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2391_RFA_LEVEL_AT_SURFACE_UNSTABLE>) | 049 | relay_output.RelayOutput_Update | 44013–44068 | 21 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002391.XML>) |
| [RFA_LEVEL_SENTINEL](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2394_RFA_LEVEL_SENTINEL>) | 049 | relay_output.RelayOutput_Update | 44071–44174 | 57 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002394.XML>) |
| [RFA_LEVEL_STABLE_AWAY](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2392_RFA_LEVEL_STABLE_AWAY>) | 049 | relay_output.RelayOutput_Update | 44177–44232 | 21 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002392.XML>) |
| [RFA_LEVEL_UNSTABLE_AWAY](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2393_RFA_LEVEL_UNSTABLE_AWAY>) | 049 | relay_output.RelayOutput_Update | 44235–44338 | 57 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002393.XML>) |
| [RFA_LOW_LIMITS](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2377_RFA_LOW_LIMITS>) | 049 | relay_output.RelayOutput_Update | 44341–44564 | 147 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002377.XML>) |
| [RFA_MAINTENANCE_CLOSED](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2418_RFA_MAINTENANCE_CLOSED>) | 049 | relay_output.RelayOutput_Update | 44567–44672 | 57 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002418.XML>) |
| [RFA_MAINTENANCE_OPEN](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2417_RFA_MAINTENANCE_OPEN>) | 049 | relay_output.RelayOutput_Update | 44675–44780 | 57 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002417.XML>) |
| [RFA_NEGATIVE_TENTH_ROUND](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2380_RFA_NEGATIVE_TENTH_ROUND>) | 049 | relay_output.RelayOutput_Update | 44783–44858 | 39 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002380.XML>) |
| [RFA_NORMALLY_CLOSED](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2389_RFA_NORMALLY_CLOSED>) | 049 | relay_output.RelayOutput_Update | 44861–44964 | 57 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002389.XML>) |
| [RFA_NO_SOURCE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2415_RFA_NO_SOURCE>) | 049 | relay_output.RelayOutput_Update | 44967–45023 | 21 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002415.XML>) |
| [RFA_POSITION_SENTINEL](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2399_RFA_POSITION_SENTINEL>) | 049 | relay_output.RelayOutput_Update | 45026–45123 | 57 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002399.XML>) |
| [RFA_POSITIVE_TENTH_ROUND](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2379_RFA_POSITIVE_TENTH_ROUND>) | 049 | relay_output.RelayOutput_Update | 45126–45201 | 39 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002379.XML>) |
| [RFA_RESERVED_SOURCE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2416_RFA_RESERVED_SOURCE>) | 049 | relay_output.RelayOutput_Update | 45204–45259 | 21 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002416.XML>) |
| [RFA_ROUTE_ANY](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2388_RFA_ROUTE_ANY>) | 049 | relay_output.RelayOutput_Update | 45262–45413 | 93 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002388.XML>) |
| [RFA_ROUTE_H](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2382_RFA_ROUTE_H>) | 049 | relay_output.RelayOutput_Update | 45416–45567 | 93 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002382.XML>) |
| [RFA_ROUTE_HH](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2383_RFA_ROUTE_HH>) | 049 | relay_output.RelayOutput_Update | 45570–45721 | 93 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002383.XML>) |
| [RFA_ROUTE_H_OR_HH](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2384_RFA_ROUTE_H_OR_HH>) | 049 | relay_output.RelayOutput_Update | 45724–45875 | 93 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002384.XML>) |
| [RFA_ROUTE_L](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2385_RFA_ROUTE_L>) | 049 | relay_output.RelayOutput_Update | 45878–46029 | 93 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002385.XML>) |
| [RFA_ROUTE_LL](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2386_RFA_ROUTE_LL>) | 049 | relay_output.RelayOutput_Update | 46032–46183 | 93 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002386.XML>) |
| [RFA_ROUTE_L_OR_LL](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2387_RFA_ROUTE_L_OR_LL>) | 049 | relay_output.RelayOutput_Update | 46186–46337 | 93 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002387.XML>) |
| [RFA_ROUTE_NONE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2381_RFA_ROUTE_NONE>) | 049 | relay_output.RelayOutput_Update | 46340–46491 | 93 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002381.XML>) |
| [RFA_SIGNED_POSITION](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2400_RFA_SIGNED_POSITION>) | 049 | relay_output.RelayOutput_Update | 46494–46569 | 39 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002400.XML>) |
| [RFA_TEMP_REALTIME_SENTINEL](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2396_RFA_TEMP_REALTIME_SENTINEL>) | 049 | relay_output.RelayOutput_Update | 46572–46669 | 57 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002396.XML>) |
| [RFA_TEMP_WIRELESS_SENTINEL](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2397_RFA_TEMP_WIRELESS_SENTINEL>) | 049 | relay_output.RelayOutput_Update | 46672–46769 | 57 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002397.XML>) |
| [RFA_TEMP_ZERO](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2395_RFA_TEMP_ZERO>) | 049 | relay_output.RelayOutput_Update | 46772–46869 | 57 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002395.XML>) |
| [RFA_WATER_SENTINEL](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2398_RFA_WATER_SENTINEL>) | 049 | relay_output.RelayOutput_Update | 46872–46969 | 57 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002398.XML>) |
| [RFA_ZERO_LAG](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2378_RFA_ZERO_LAG>) | 049 | relay_output.RelayOutput_Update | 46972–47099 | 75 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002378.XML>) |
| [RFB_ALARM_COMMAND_RECOVERY](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2357_RFB_ALARM_COMMAND_RECOVERY>) | 049 | relay_output.RelayOutput_PollFeedbackFromTim4Isr | 39404–39505 | 63 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002357.XML>) |
| [RFB_ALARM_MASK_CANNOT_BE_BYPASSED](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2360_RFB_ALARM_MASK_CANNOT_BE_BYPASSED>) | 049 | relay_output.RelayOutput_CheckMeasurementStart | 34674–34807 | 83 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002360.XML>) |
| [RFB_BOUNCE_RESTARTS_STABILITY](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2350_RFB_BOUNCE_RESTARTS_STABILITY>) | 049 | relay_output.RelayOutput_PollFeedbackFromTim4Isr | 39508–39661 | 103 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002350.XML>) |
| [RFB_BUSY_NO_NEW_SAMPLE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2375_RFB_BUSY_NO_NEW_SAMPLE>) | 049 | relay_output.RelayOutput_PollFeedbackFromTim4Isr | 39664–39766 | 63 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002375.XML>) |
| [RFB_CLOSED_NO_NEW_SAMPLE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2374_RFB_CLOSED_NO_NEW_SAMPLE>) | 049 | relay_output.RelayOutput_PollFeedbackFromTim4Isr | 39769–39871 | 63 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002374.XML>) |
| [RFB_DISABLING_FAULT_NOT_RECOVERY](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2358_RFB_DISABLING_FAULT_NOT_RECOVERY>) | 049 | relay_output.RelayOutput_PollFeedbackFromTim4Isr | 39874–40003 | 83 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002358.XML>) |
| [RFB_ENABLING_UNMONITORED_REJECTS_START](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2363_RFB_ENABLING_UNMONITORED_REJECTS_START>) | 049 | relay_output.RelayOutput_CheckMeasurementStart | 34810–34911 | 63 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002363.XML>) |
| [RFB_FAULT_BOTH_HIGH](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2353_RFB_FAULT_BOTH_HIGH>) | 049 | relay_output.RelayOutput_PollFeedbackFromTim4Isr | 40006–40081 | 43 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002353.XML>) |
| [RFB_FAULT_BOTH_LOW](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2352_RFB_FAULT_BOTH_LOW>) | 049 | relay_output.RelayOutput_PollFeedbackFromTim4Isr | 40084–40159 | 43 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002352.XML>) |
| [RFB_FAULT_TICK_WRAP](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2355_RFB_FAULT_TICK_WRAP>) | 049 | relay_output.RelayOutput_PollFeedbackFromTim4Isr | 40162–40237 | 43 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002355.XML>) |
| [RFB_FAULT_WRONG_CONTACT](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2354_RFB_FAULT_WRONG_CONTACT>) | 049 | relay_output.RelayOutput_PollFeedbackFromTim4Isr | 40240–40315 | 43 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002354.XML>) |
| [RFB_FOUR_CHANNEL_MIXED_COMMAND](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2348_RFB_FOUR_CHANNEL_MIXED_COMMAND>) | 049 | relay_output.RelayOutput_PollFeedbackFromTim4Isr | 40318–40404 | 43 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002348.XML>) |
| [RFB_FRESHNESS_500](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2361_RFB_FRESHNESS_500>) | 049 | relay_output.RelayOutput_CheckMeasurementStart | 34914–35012 | 63 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002361.XML>) |
| [RFB_FRESHNESS_501](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2362_RFB_FRESHNESS_501>) | 049 | relay_output.RelayOutput_CheckMeasurementStart | 35015–35113 | 63 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002362.XML>) |
| [RFB_NEW_COMMAND_RECONFIRM_1](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2341_RFB_NEW_COMMAND_RECONFIRM_1>) | 049 | relay_output.RelayOutput_PollFeedbackFromTim4Isr | 40407–40583 | 123 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002341.XML>) |
| [RFB_NEW_COMMAND_RECONFIRM_2](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2343_RFB_NEW_COMMAND_RECONFIRM_2>) | 049 | relay_output.RelayOutput_PollFeedbackFromTim4Isr | 40586–40762 | 123 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002343.XML>) |
| [RFB_NEW_COMMAND_RECONFIRM_3](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2345_RFB_NEW_COMMAND_RECONFIRM_3>) | 049 | relay_output.RelayOutput_PollFeedbackFromTim4Isr | 40765–40941 | 123 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002345.XML>) |
| [RFB_NEW_COMMAND_RECONFIRM_4](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2347_RFB_NEW_COMMAND_RECONFIRM_4>) | 049 | relay_output.RelayOutput_PollFeedbackFromTim4Isr | 40944–41120 | 123 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002347.XML>) |
| [RFB_NO_CHANNELS_NO_READ](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2349_RFB_NO_CHANNELS_NO_READ>) | 049 | relay_output.RelayOutput_PollFeedbackFromTim4Isr | 41123–41169 | 23 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002349.XML>) |
| [RFB_OTHER_ENABLED_CHANNEL_BLOCKS_RELEASE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2359_RFB_OTHER_ENABLED_CHANNEL_BLOCKS_RELEASE>) | 049 | relay_output.RelayOutput_PollFeedbackFromTim4Isr | 41172–41380 | 143 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002359.XML>) |
| [RFB_PENDING_COMMAND_NO_TIMEOUT_POSTPONE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2356_RFB_PENDING_COMMAND_NO_TIMEOUT_POSTPONE>) | 049 | relay_output.RelayOutput_PollFeedbackFromTim4Isr | 41383–41460 | 43 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002356.XML>) |
| [RFB_RELOAD_NO_NEW_SAMPLE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2373_RFB_RELOAD_NO_NEW_SAMPLE>) | 049 | relay_output.RelayOutput_PollFeedbackFromTim4Isr | 41463–41565 | 63 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002373.XML>) |
| [RFB_STABILITY_TICK_WRAP](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2351_RFB_STABILITY_TICK_WRAP>) | 049 | relay_output.RelayOutput_PollFeedbackFromTim4Isr | 41568–41669 | 63 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002351.XML>) |
| [RFB_STABLE_1](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2340_RFB_STABLE_1>) | 049 | relay_output.RelayOutput_PollFeedbackFromTim4Isr | 41672–41773 | 63 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002340.XML>) |
| [RFB_STABLE_2](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2342_RFB_STABLE_2>) | 049 | relay_output.RelayOutput_PollFeedbackFromTim4Isr | 41776–41877 | 63 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002342.XML>) |
| [RFB_STABLE_3](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2344_RFB_STABLE_3>) | 049 | relay_output.RelayOutput_PollFeedbackFromTim4Isr | 41880–41981 | 63 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002344.XML>) |
| [RFB_STABLE_4](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2346_RFB_STABLE_4>) | 049 | relay_output.RelayOutput_PollFeedbackFromTim4Isr | 41984–42085 | 63 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002346.XML>) |
| [RFB_UNINITIALIZED_NO_GPIO](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2372_RFB_UNINITIALIZED_NO_GPIO>) | 049 | relay_output.RelayOutput_PollFeedbackFromTim4Isr | 42088–42135 | 23 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002372.XML>) |
| [RFB_WAIT_BOUNDED_WITHOUT_SAMPLE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2364_RFB_WAIT_BOUNDED_WITHOUT_SAMPLE>) | 049 | relay_output.RelayOutput_WaitMeasurementStart | 47104–47149 | 23 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002364.XML>) |
| [RFB_WAIT_CAN_BE_CANCELLED](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2365_RFB_WAIT_CAN_BE_CANCELLED>) | 049 | relay_output.RelayOutput_WaitMeasurementStart | 47152–47198 | 23 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002365.XML>) |
| [RFB_WAIT_REFUSES_BASEPRI](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2369_RFB_WAIT_REFUSES_BASEPRI>) | 049 | relay_output.RelayOutput_WaitMeasurementStart | 47201–47246 | 23 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002369.XML>) |
| [RFB_WAIT_REFUSES_FAULTMASK](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2370_RFB_WAIT_REFUSES_FAULTMASK>) | 049 | relay_output.RelayOutput_WaitMeasurementStart | 47249–47294 | 23 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002370.XML>) |
| [RFB_WAIT_REFUSES_IRQ](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2367_RFB_WAIT_REFUSES_IRQ>) | 049 | relay_output.RelayOutput_WaitMeasurementStart | 47297–47342 | 23 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002367.XML>) |
| [RFB_WAIT_REFUSES_PRIMASK](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2368_RFB_WAIT_REFUSES_PRIMASK>) | 049 | relay_output.RelayOutput_WaitMeasurementStart | 47345–47390 | 23 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002368.XML>) |
| [RFB_WAIT_RETURNS_AFTER_ISR_CONFIRMATION](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2366_RFB_WAIT_RETURNS_AFTER_ISR_CONFIRMATION>) | 049 | relay_output.RelayOutput_WaitMeasurementStart | 47393–47443 | 23 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002366.XML>) |
| [RFB_WAIT_RETURNS_LATCHED_ERROR](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-alarm-20261118-r1/full/full-report.html#TestCase_2371_RFB_WAIT_RETURNS_LATCHED_ERROR>) | 049 | relay_output.RelayOutput_WaitMeasurementStart | 47446–47517 | 43 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-alarm-20261118-r1/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002371.XML>) |

## 继电器访问保护逐例查阅

25 条关联均指向 SWSR-DSM-049 的软件子条件，包括 17 条公开入口场景和 8 条内部防御场景。各用例在 VectorCAST 中挂接 relay_output.RelayOutput_GetStateMask，实际调用和预期见用例定义。

[1,417 条组合回归报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/full/full-report.html>) · [本次导出的 TST](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/full/loaded.tst>) · [首轮失败及原始记录](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r1/普通继电器访问保护首轮回归.md>) · [单项预期更正批准](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/user-approval.json>)

| VectorCAST 用例 | 验证范围 | TST 行 | 匹配项 | 原始结果 |
| --- | --- | ---: | ---: | --- |
| [RFG_BUSY_CLEAR_REQUEST](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/full/full-report.html#TestCase_2424_RFG_BUSY_CLEAR_REQUEST>) | 公开入口 | 39402–39457 | 22 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-guards-20261118-r2/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002424.XML>) |
| [RFG_BUSY_SET_CHANNEL](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/full/full-report.html#TestCase_2433_RFG_BUSY_SET_CHANNEL>) | 公开入口 | 39460–39505 | 21 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-guards-20261118-r2/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002433.XML>) |
| [RFG_BUSY_UPDATE_AND_CLEAR](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/full/full-report.html#TestCase_2422_RFG_BUSY_UPDATE_AND_CLEAR>) | 公开入口 | 39508–39578 | 32 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-guards-20261118-r2/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002422.XML>) |
| [RFG_CLOSED_CLEAR_REQUEST](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/full/full-report.html#TestCase_2425_RFG_CLOSED_CLEAR_REQUEST>) | 公开入口 | 39581–39636 | 22 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-guards-20261118-r2/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002425.XML>) |
| [RFG_CLOSED_SET_CHANNEL](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/full/full-report.html#TestCase_2434_RFG_CLOSED_SET_CHANNEL>) | 公开入口 | 39639–39684 | 21 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-guards-20261118-r2/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002434.XML>) |
| [RFG_CLOSED_UPDATE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/full/full-report.html#TestCase_2423_RFG_CLOSED_UPDATE>) | 公开入口 | 39687–39744 | 22 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-guards-20261118-r2/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002423.XML>) |
| [RFG_CONFIRMED_CONTACT_BREAKS](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/full/full-report.html#TestCase_2435_RFG_CONFIRMED_CONTACT_BREAKS>) | 公开入口 | 39747–39869 | 83 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-guards-20261118-r2/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002435.XML>) |
| [RFG_FAILED_RELEASE_EXISTING](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/full/full-report.html#TestCase_2440_RFG_FAILED_RELEASE_EXISTING>) | 内部防御 | 39872–39912 | 16 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-guards-20261118-r2/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002440.XML>) |
| [RFG_FAILED_RELEASE_FIRST](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/full/full-report.html#TestCase_2439_RFG_FAILED_RELEASE_FIRST>) | 内部防御 | 39915–39955 | 16 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-guards-20261118-r2/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002439.XML>) |
| [RFG_INITIALIZE_BUSY_THEN_RUN](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/full/full-report.html#TestCase_2431_RFG_INITIALIZE_BUSY_THEN_RUN>) | 公开入口 | 39958–40013 | 21 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-guards-20261118-r2/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002431.XML>) |
| [RFG_INITIALIZE_REFUSED_BASEPRI](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/full/full-report.html#TestCase_2429_RFG_INITIALIZE_REFUSED_BASEPRI>) | 公开入口 | 40016–40060 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-guards-20261118-r2/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002429.XML>) |
| [RFG_INITIALIZE_REFUSED_FAULTMASK](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/full/full-report.html#TestCase_2430_RFG_INITIALIZE_REFUSED_FAULTMASK>) | 公开入口 | 40063–40107 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-guards-20261118-r2/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002430.XML>) |
| [RFG_INITIALIZE_REFUSED_ISR](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/full/full-report.html#TestCase_2427_RFG_INITIALIZE_REFUSED_ISR>) | 公开入口 | 40110–40154 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-guards-20261118-r2/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002427.XML>) |
| [RFG_INITIALIZE_REFUSED_PRIMASK](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/full/full-report.html#TestCase_2428_RFG_INITIALIZE_REFUSED_PRIMASK>) | 公开入口 | 40157–40201 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-guards-20261118-r2/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002428.XML>) |
| [RFG_INITIALIZE_REFUSED_THREAD](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/full/full-report.html#TestCase_2426_RFG_INITIALIZE_REFUSED_THREAD>) | 公开入口 | 40204–40248 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-guards-20261118-r2/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002426.XML>) |
| [RFG_INVALID_HELPER_ARGUMENTS](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/full/full-report.html#TestCase_2438_RFG_INVALID_HELPER_ARGUMENTS>) | 内部防御 | 40251–40304 | 16 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-guards-20261118-r2/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002438.XML>) |
| [RFG_NESTED_UPDATE](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/full/full-report.html#TestCase_2421_RFG_NESTED_UPDATE>) | 公开入口 | 40307–40364 | 24 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-guards-20261118-r2/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002421.XML>) |
| [RFG_OPTIONAL_LOGICAL_RESULT_FAULT](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/full/full-report.html#TestCase_2443_RFG_OPTIONAL_LOGICAL_RESULT_FAULT>) | 内部防御 | 40367–40414 | 14 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-guards-20261118-r2/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002443.XML>) |
| [RFG_OPTIONAL_LOGICAL_RESULT_REGULAR](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/full/full-report.html#TestCase_2441_RFG_OPTIONAL_LOGICAL_RESULT_REGULAR>) | 内部防御 | 40417–40464 | 14 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-guards-20261118-r2/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002441.XML>) |
| [RFG_OPTIONAL_LOGICAL_RESULT_RESERVED](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/full/full-report.html#TestCase_2442_RFG_OPTIONAL_LOGICAL_RESULT_RESERVED>) | 内部防御 | 40467–40515 | 14 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-guards-20261118-r2/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002442.XML>) |
| [RFG_QUERY_GUARDS](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/full/full-report.html#TestCase_2436_RFG_QUERY_GUARDS>) | 内部防御 | 40518–40553 | 14 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-guards-20261118-r2/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002436.XML>) |
| [RFG_RELOAD_HOLDS](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/full/full-report.html#TestCase_2419_RFG_RELOAD_HOLDS>) | 公开入口 | 40556–40627 | 33 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-guards-20261118-r2/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002419.XML>) |
| [RFG_SET_CHANNEL_SELECTIVE_CLEAR](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/full/full-report.html#TestCase_2432_RFG_SET_CHANNEL_SELECTIVE_CLEAR>) | 公开入口 | 40630–40696 | 39 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-guards-20261118-r2/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002432.XML>) |
| [RFG_SNAPSHOT_GUARDS](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/full/full-report.html#TestCase_2437_RFG_SNAPSHOT_GUARDS>) | 内部防御 | 40699–40746 | 15 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-guards-20261118-r2/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002437.XML>) |
| [RFG_UPDATE_BEFORE_INIT](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-guards-20261118-r2/full/full-report.html#TestCase_2420_RFG_UPDATE_BEFORE_INIT>) | 公开入口 | 40749–40802 | 21 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-guards-20261118-r2/CPU2_ANALOG_RELAY_DEFAULT_R2/R-002420.XML>) |

## 继电器访问故障逐例查阅

SWSR-DSM-049 的 4 条新增关联来自启用测试接口的普通继电器主机配置。用例通过真实的访问管理检查票号耗尽及状态损坏后的拒绝与错误状态。

[1,421 条组合回归报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-access-faults-20261118-r1/retry-with-cache/approved-initialized/full/full-report.html>) · [批准的单项初始化更正](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-access-faults-20261118-r1/retry-with-cache/approved-initialized/user-approval.json>) · [首轮失败报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-access-faults-20261118-r1/retry-with-cache/source-execution/focused/full-report.html>)

| VectorCAST 用例 | 范围 | 实际结果 |
| --- | --- | --- |
| [RFL_CORRUPT_PRESERVES_ERROR](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-access-faults-20261118-r1/retry-with-cache/approved-initialized/full/full-report.html#TestCase_1419_RFL_CORRUPT_PRESERVES_ERROR>) | 内部入口 | [原始 XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-access-faults-20261118-r1/retry-with-cache/approved-initialized/CPU2_ANALOG_RELAY_DEFAULT_R2/R-001419.XML>) |
| [RFL_EXHAUSTED_REPORTS_ERROR](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-access-faults-20261118-r1/retry-with-cache/approved-initialized/full/full-report.html#TestCase_1418_RFL_EXHAUSTED_REPORTS_ERROR>) | 内部入口 | [原始 XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-access-faults-20261118-r1/retry-with-cache/approved-initialized/CPU2_ANALOG_RELAY_DEFAULT_R2/R-001418.XML>) |
| [RFL_PUBLIC_CLEAR_EXHAUSTED](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-access-faults-20261118-r1/retry-with-cache/approved-initialized/full/full-report.html#TestCase_1421_RFL_PUBLIC_CLEAR_EXHAUSTED>) | 公开入口 | [原始 XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-access-faults-20261118-r1/retry-with-cache/approved-initialized/CPU2_ANALOG_RELAY_DEFAULT_R2/R-001421.XML>) |
| [RFL_PUBLIC_UPDATE_CORRUPT](<../../../VectorCAST/reports/cpu2-batch18-20261109/relay-access-faults-20261118-r1/retry-with-cache/approved-initialized/full/full-report.html#TestCase_1422_RFL_PUBLIC_UPDATE_CORRUPT>) | 公开入口 | [原始 XML](<../../../VectorCAST/CUBE_UnitTests/build/relay-access-faults-20261118-r1/retry-with-cache/approved-initialized/CPU2_ANALOG_RELAY_DEFAULT_R2/R-001422.XML>) |


## 2026-11-19 安全报文与编译配置

现行协议示例的 4 条用例和 18 项比较已实测通过。以下关联适用于 SWSR-DSM-012 的整帧解析子条件及 SWSR-DSM-040 的运行帧完整性检查。工程版包含全部 233 条、1,914 项比较，默认版另通过 220 条、1,868 项比较。

| VectorCAST 用例 | 实际结果 | 原始数据 |
| --- | --- | --- |
| [SSC1_EXAMPLE_PROBE_ACCEPTS](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/frame-protocol-example-r1/execution-r1/full-report.html#TestCase_230_SSC1_EXAMPLE_PROBE_ACCEPTS>) | 工程版探测入口成功解码原 92 字节 0x03 快报，核对地址、会话、序号、采样计数、CRC 与载荷视图 | [原始 XML](<../../../VectorCAST/CUBE_UnitTests/build/uart6-probe-20261119-r1/rev2/fe/CPU2_FRAME/R-000230.XML>) |
| [SSC1_EXAMPLE_NORMAL_REJECTS](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/frame-protocol-example-r1/execution-r1/full-report.html#TestCase_231_SSC1_EXAMPLE_NORMAL_REJECTS>) | 工程版同一编译配置下的常规入口拒绝该 0x03 快报，输出保持，错误为 BAD_WIRE_FORMAT_VERSION | [原始 XML](<../../../VectorCAST/CUBE_UnitTests/build/uart6-probe-20261119-r1/rev2/fe/CPU2_FRAME/R-000231.XML>) |
| [SSC1_EXAMPLE_CORRUPT_PAYLOAD](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/frame-protocol-example-r1/execution-r1/full-report.html#TestCase_232_SSC1_EXAMPLE_CORRUPT_PAYLOAD>) | 修改原报文一个载荷字节并保留原 CRC，返回 BAD_CRC，输出保持 | [原始 XML](<../../../VectorCAST/CUBE_UnitTests/build/uart6-probe-20261119-r1/rev2/fe/CPU2_FRAME/R-000232.XML>) |
| [SSC1_EXAMPLE_EQUAL_ADDRESSES](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/frame-protocol-example-r1/execution-r1/full-report.html#TestCase_233_SSC1_EXAMPLE_EQUAL_ADDRESSES>) | 将源和目的设为相同并重算合法 CRC，返回 IDENTITY_CONFLICT，输出保持 | [原始 XML](<../../../VectorCAST/CUBE_UnitTests/build/uart6-probe-20261119-r1/rev2/fe/CPU2_FRAME/R-000233.XML>) |

[现行报文、固定输入与预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/frame-protocol-example-r1/specification.json>) · [两种配置的覆盖与结果](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/frame-current-reconciled-r1.json>)

SWSR-DSM-031 的启动隔离获得补充编译证据。按项目 ARM 构建参数编译的默认版 5 个、工程版 8 个对象全部通过。工程版对象存在 SSB632 字符串和从串口调试分派到台架、UART6 和帧解码的调用。默认版检查了串口命令数据、台架入口和私有 UART6、帧探测接口的隔离。该记录覆盖被选对象的程序数据和编译调用边。正常启动前置条件、调试派发整条链路的实测、可信快照撤销、目标板执行和独立审签仍待补齐。 [ARM 跨文件调用与配置记录](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/current-arm-object-chain-r2/invocation.json>)


## 2026-11-19 V6.32 首帧验收实测

对 SWSR-DSM-012 和 SWSR-DSM-040 增加首份快报软件门禁证据。真实帧、CRC32C 和 Profile 在台架验收路径中联合执行，29 条用例、232 项比较通过。测试装置提供完整 UART 事件和时钟读数。错误 CRC、会话、功能标识、配置摘要和安全参数摘要均被拒绝。必需字段缺失及质量不足也被拒绝。补测区分通用线格式有效和 DM4 固定帧长有效，前者无误的 91 字节报文仍被台架拒绝。

本配置的首帧验收函数覆盖 50/50 条语句、41/41 个分支结果。真实 UART 收字节时序、整条 HELLO/START/STOP 调度、生产程序的可信快照撤销与安全动作仍列入后续验证，需求充分性与签署待独立评审。

[29 条用例及原生结果](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/bench-v632-first-report-r1/length-guard-followup-r3/full-report.html>) · [逐项实际值和链接核对](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/bench-v632-first-report-r1/length-guard-followup-r3/qualified-execution-record.json>)


## 2026-11-19 普通 AO 定时刷新访问故障

新增两条用例关联 SWSR-DSM-048 的普通模式访问保护。在合法请求已排队时，通过测试装置使原生登记票号到达耗尽状态。实际输出访问模块锁闭并清除待办，两条均无 SPI 发送、均返回 0x00160002，原中断屏蔽恢复。

| 原生用例 | 实测设备错误 | 逐例报告 |
| --- | --- | --- |
| AOT_TICKET_EXHAUSTED_EMPTY_ERROR | 原无错误，登记 0x00160002 | [8 项原生比较](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/ordinary-ao-remaining-points-20261119-r2/execution-header-order-r2/full-report.html#TestCase_1423_AOT_TICKET_EXHAUSTED_EMPTY_ERROR>) |
| AOT_TICKET_EXHAUSTED_EXISTING_ERROR | 保留已有 0x0015000E | [8 项原生比较](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/ordinary-ao-remaining-points-20261119-r2/execution-header-order-r2/full-report.html#TestCase_1424_AOT_TICKET_EXHAUSTED_EXISTING_ERROR>) |

适用范围为 CPU2 主机普通输出，整组合并回归 1,423 条、40,404 项全部通过。目标板电流输出、适用场景完整性与独立签审继续待验证。[逐例证据索引](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/ordinary-ao-remaining-points-20261119-r2/execution-header-order-r2/requirement-trace.json>)


## 2026-11-19 UART6 工程版 STOP

SWSR-DSM-070 增加六条 CPU2 工程版局部机制记录。应答扫描能清除旧半帧并继续读取原队列，能够在前缀干扰后拼接完整 24 字节应答候选。静默阶段收到字节形成故障事件。归还 UART 的相邻时点为 699 ms 拒绝、700 ms 成功。实测六条和 97 项比较均通过。

本组使用模拟 UART 事件和时钟。上层对应答的内容核对、物理静默、取消或故障触发的生产回路及充分性评审仍待完成。[六条用例的原始数值及报告位置](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/engineering-stop-ack-current-r1/execution/requirement-and-coverage.json>)


## 2026-11-19 普通 AO 与 AD5421 访问链

SWSR-DSM-048 增六条主机用例。普通 AO 初始化和更新在登记异常时拒绝访问。AD5421 控制寄存器读超时、读回不一致和复位期间台账异常时，核对 SPI 帧、错误返回、关闭状态和芯片诊断。已有 SPI 访问票时初始化请求被拒绝，原票仍由持有者归还。两条控制故障另验证各输出一次预期格式的诊断。

六条实测及 1,429 条组合回归全部通过，共 40,480 项比较。实际 SPI 电气时序、安全配置和目标板电流输出继续待验证。[六条逐例报告锚点和实际值](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/ordinary-output-fault-chain-20261119-r1/approved-logging-r1/execution/requirement-trace.json>)



## 2026-11-23 AD5421 初始化前普通输出访问

两条主机用例补充 SWSR-DSM-048 的 AD5421 普通访问拒绝证据。实际调用支路为 AD5421_InitProtectedCurrentX1000，合并回归 1,431 条、40,510 项通过。目标板上的实物通路和独立评审另有验收项。

| 用例 | 实测行为 | 比较数 | 原始记录 |
| --- | --- | --- | --- |
| [ADB_STARTUP_PREENTRY_LEDGER_FAULT](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/ad5421-ledger-entry-20261123-r2/execution/full-report.html#TestCase_1431_ADB_STARTUP_PREENTRY_LEDGER_FAULT>) | 锁成故障，返回 0x00160002，无 SPI 发送，恢复原中断屏蔽值 | 15 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/uart6-probe-20261119-r1/rev3/ao7/CPU2_ANALOG_RELAY_DEFAULT_R2/R-001431.XML>) |
| [ADB_STARTUP_PREENTRY_NORMAL_CLOSE](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/ad5421-ledger-entry-20261123-r2/execution/full-report.html#TestCase_1432_ADB_STARTUP_PREENTRY_NORMAL_CLOSE>) | 正常关闭，返回 STATE_SWITCH，无 SPI 发送，诊断与忙标志保持 | 15 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/uart6-probe-20261119-r1/rev3/ao7/CPU2_ANALOG_RELAY_DEFAULT_R2/R-001432.XML>) |



## 2026-11-23 普通 AO 诊断期间访问关闭与对照实测

两条主机用例补充 SWSR-DSM-048 的普通输出访问与在途操作排空证据。复验使用真实 AO、AD5421 和访问台账，SPI 外设由主机装置响应。

| 用例 | 实测行为 | 比较数 | 原始记录 |
| --- | --- | --- | --- |
| [AO_CLOSE_DURING_TIMER_DIAGNOSTIC](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/ao-pending-close-20261123-r1/execution/full-report.html#TestCase_1433_AO_CLOSE_DURING_TIMER_DIAGNOSTIC>) | 诊断读取期间正常关闭普通访问，返回 STATE_SWITCH，原服务票排空，后续 DAC 写入被拒绝 | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/uart6-probe-20261119-r1/rev3/ao8/CPU2_ANALOG_RELAY_DEFAULT_R2/R-001433.XML>) |
| [AO_TIMER_DIAGNOSTIC_OPEN_CONTROL](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/ao-pending-close-20261123-r1/execution/full-report.html#TestCase_1434_AO_TIMER_DIAGNOSTIC_OPEN_CONTROL>) | 普通访问保持开启，诊断完成后确实写入 DAC，最后发送值为 16.000 mA | 13 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/uart6-probe-20261119-r1/rev3/ao8/CPU2_ANALOG_RELAY_DEFAULT_R2/R-001434.XML>) |



## 2026-11-23 台架 STOP 的 500 ms 软件事务实测

以下用例补充 SWSR-DSM-070 的上层 STOP 应答校验和截止判定证据。主机使用真实事务函数、帧编码与 CRC，通过模拟时钟和 UART 事件观测。12 条及 144 项均通过。真实 UART 时序、静默后硬件归还、整机 FTTI 和独立评审继续按各自证据验收。

| 用例 | 实测行为 | 比较数 | 原始记录 |
| --- | --- | --- | --- |
| [BENCH_STOP_TXN_CURRENT_MATCH_499](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/bench-stop-link-20261123-r3/execution/full-report.html#TestCase_1_BENCH_STOP_TXN_CURRENT_MATCH_499>) | 匹配应答在第 499 ms 内验证完成并接受 | 12 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/uart6-probe-20261119-r1/rev3/bst5/CPU2_BENCH_STOP_TRANSACTION_CURRENT_R3/R-000001.XML>) |
| [BENCH_STOP_TXN_CURRENT_MATCH_500](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/bench-stop-link-20261123-r3/execution/full-report.html#TestCase_2_BENCH_STOP_TXN_CURRENT_MATCH_500>) | 第 500 ms 完成的匹配应答超时 | 12 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/uart6-probe-20261119-r1/rev3/bst5/CPU2_BENCH_STOP_TRANSACTION_CURRENT_R3/R-000002.XML>) |
| [BENCH_STOP_TXN_CURRENT_MATCH_501](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/bench-stop-link-20261123-r3/execution/full-report.html#TestCase_3_BENCH_STOP_TXN_CURRENT_MATCH_501>) | 第 501 ms 完成的匹配应答超时 | 12 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/uart6-probe-20261119-r1/rev3/bst5/CPU2_BENCH_STOP_TRANSACTION_CURRENT_R3/R-000003.XML>) |
| [BENCH_STOP_TXN_CURRENT_NO_RESPONSE](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/bench-stop-link-20261123-r3/execution/full-report.html#TestCase_4_BENCH_STOP_TXN_CURRENT_NO_RESPONSE>) | 截止前没有应答，返回超时 | 12 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/uart6-probe-20261119-r1/rev3/bst5/CPU2_BENCH_STOP_TRANSACTION_CURRENT_R3/R-000004.XML>) |
| [BENCH_STOP_TXN_CURRENT_STALE_SOF](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/bench-stop-link-20261123-r3/execution/full-report.html#TestCase_5_BENCH_STOP_TXN_CURRENT_STALE_SOF>) | 应答首字节早于本次登记时拒绝 | 12 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/uart6-probe-20261119-r1/rev3/bst5/CPU2_BENCH_STOP_TRANSACTION_CURRENT_R3/R-000005.XML>) |
| [BENCH_STOP_TXN_CURRENT_BAD_CRC](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/bench-stop-link-20261123-r3/execution/full-report.html#TestCase_6_BENCH_STOP_TXN_CURRENT_BAD_CRC>) | 拒绝 CRC 错误的应答 | 12 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/uart6-probe-20261119-r1/rev3/bst5/CPU2_BENCH_STOP_TRANSACTION_CURRENT_R3/R-000006.XML>) |
| [BENCH_STOP_TXN_CURRENT_WRONG_SOURCE](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/bench-stop-link-20261123-r3/execution/full-report.html#TestCase_7_BENCH_STOP_TXN_CURRENT_WRONG_SOURCE>) | 拒绝源地址不匹配的应答 | 12 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/uart6-probe-20261119-r1/rev3/bst5/CPU2_BENCH_STOP_TRANSACTION_CURRENT_R3/R-000007.XML>) |
| [BENCH_STOP_TXN_CURRENT_WRONG_TRANSACTION](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/bench-stop-link-20261123-r3/execution/full-report.html#TestCase_8_BENCH_STOP_TXN_CURRENT_WRONG_TRANSACTION>) | 拒绝事务号不匹配的应答 | 12 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/uart6-probe-20261119-r1/rev3/bst5/CPU2_BENCH_STOP_TRANSACTION_CURRENT_R3/R-000008.XML>) |
| [BENCH_STOP_TXN_CURRENT_WRONG_SESSION](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/bench-stop-link-20261123-r3/execution/full-report.html#TestCase_9_BENCH_STOP_TXN_CURRENT_WRONG_SESSION>) | 拒绝会话号不匹配的应答 | 12 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/uart6-probe-20261119-r1/rev3/bst5/CPU2_BENCH_STOP_TRANSACTION_CURRENT_R3/R-000009.XML>) |
| [BENCH_STOP_TXN_CURRENT_TAIL_THEN_ACK](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/bench-stop-link-20261123-r3/execution/full-report.html#TestCase_10_BENCH_STOP_TXN_CURRENT_TAIL_THEN_ACK>) | 丢弃同会话尾随快报后接受期限内的匹配应答 | 12 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/uart6-probe-20261119-r1/rev3/bst5/CPU2_BENCH_STOP_TRANSACTION_CURRENT_R3/R-000010.XML>) |
| [BENCH_STOP_TXN_CURRENT_TAIL_WRONG_SESSION](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/bench-stop-link-20261123-r3/execution/full-report.html#TestCase_11_BENCH_STOP_TXN_CURRENT_TAIL_WRONG_SESSION>) | 拒绝来自另一会话的尾随快报 | 12 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/uart6-probe-20261119-r1/rev3/bst5/CPU2_BENCH_STOP_TRANSACTION_CURRENT_R3/R-000011.XML>) |
| [BENCH_STOP_TXN_CURRENT_TAIL_CANNOT_EXTEND](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/bench-stop-link-20261123-r3/execution/full-report.html#TestCase_12_BENCH_STOP_TXN_CURRENT_TAIL_CANNOT_EXTEND>) | 同会话尾随快报不延长 500 ms 截止 | 12 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/uart6-probe-20261119-r1/rev3/bst5/CPU2_BENCH_STOP_TRANSACTION_CURRENT_R3/R-000012.XML>) |



## 2026-11-23 AD5421 启动末段的故障保留复验

两条主机用例补充 SWSR-DSM-048 的普通输出访问结果与芯片诊断保留证据。装置先返回 0x1000，再返回 0x2000。归还异常组在真实驱动保存第二次诊断后注入台账损坏，对照组完成正常归还。

| 用例 | 实测行为 | 比较数 | 原始记录 |
| --- | --- | --- | --- |
| [ADB_STARTUP_NEW_FAULT_KEPT_ON_RELEASE_ERROR](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/ad5421-final-fault-20261123-r2/execution/full-report.html#TestCase_1435_ADB_STARTUP_NEW_FAULT_KEPT_ON_RELEASE_ERROR>) | 台账归还异常，返回 0x00160002 并保留新寄存器 0x2000 与芯片故障诊断 | 14 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/uart6-probe-20261119-r1/rev3/ao10/CPU2_ANALOG_RELAY_DEFAULT_R2/R-001435.XML>) |
| [ADB_STARTUP_NEW_FAULT_RETURNED_ON_RELEASE_OK](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/ad5421-final-fault-20261123-r2/execution/full-report.html#TestCase_1436_ADB_STARTUP_NEW_FAULT_RETURNED_ON_RELEASE_OK>) | 归还成功，返回芯片过流故障 0x0015000A，访问状态退出忙状态 | 14 | [XML](<../../../VectorCAST/CUBE_UnitTests/build/uart6-probe-20261119-r1/rev3/ao10/CPU2_ANALOG_RELAY_DEFAULT_R2/R-001436.XML>) |



## 2026-11-23 普通 AO 禁用后重启的故障锁存及复验

本用例补充 SWSR-DSM-048 的跨禁用及重新启用的运行故障保持与解除证据。SPI 及时间由主机装置模拟，普通输出、访问台账与驱动真实执行。

- [AO_DISABLE_REENABLE_THERMAL_LATCH_999_1000](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/ao-latch-cycle-20261123-r1/execution/full-report.html#TestCase_1437_AO_DISABLE_REENABLE_THERMAL_LATCH_999_1000>) 逐项验证 999/1000 ms、SPI 写入和锁存状态，36 项均通过。 [原始 XML](<../../../VectorCAST/CUBE_UnitTests/build/uart6-probe-20261119-r1/rev3/ao11/CPU2_ANALOG_RELAY_DEFAULT_R2/R-001437.XML>)

## 2026-11-23 ILFLOW632 和 SSB632PAD 的解析隔离

本轮补充 SWSR-DSM-031 的默认版与工程版解析隔离证据。两种配置各新增 17 条、34 项，通过原始 XML 核对了命令分类和正式命令字段。工程版接受精确命令，默认版归类为无效，正式命令字段均为 0。对照用例核实原正式命令 I 的分类和值。串口后的派发、服务准入和目标板行为另行核对。

- [新增用例与原始 XML 路径](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/parser-ilflow632-20261123-r2/actual-comparison-review.json>)

## 2026-11-23 Modbus 回调输出的写入后观察

该批记录普通 Modbus 软件路径及其装置回调的受控执行，可用于 SWSR-DSM-072 的非安全接口关联复核。默认版和工程版各 93 条、3,243 项比较通过。下列 4 条各在两套配置验证回调初始化之后的 15 个字段，回调前保留地址身份。所有场景的输入及原有效观察继续引用本轮原生导出。

| 用例 | 补充证据 |
| --- | --- |
| MB028、MB029、MB030 | 写入后输出结构的 15 个字段均为 0，原事件顺序及边界保留 |
| MB089 | 写入后输出结构的 15 个字段均为 0，原事件顺序及边界保留 |

SWSR-DSM-072 的全路径隔离、降级拒绝和需求充分性继续按原追溯项验证。

- [两套用例的变化及原始 XML 索引](<../../../VectorCAST/reports/cpu2-batch18-20261109/modbus3-93-observation-native-20261123-r2/actual-result-delta.json>) · [两套主机实测独立复核](<../../../VectorCAST/reports/cpu2-batch18-20261109/modbus3-93-actual-independent-20261123-r1/independent-actual-rerun-review.json>)

## 2026-11-23 Modbus 通信日志与中断上下文

13 条补测记录普通 Modbus 接收路径如何跨中断延后诊断。五类异常在接收入口排队，线程态按类型顺序打印，重复项按 1000 ms 窗口合并。ISR 和各中断屏蔽状态下延后输出，恢复线程态后消费一次。测试中的 UART、时钟和通信告警输出由主机装置模拟。

该记录可用于 SWSR-DSM-072 的普通通信机制关联复核。安全故障处理中日志对停机时延的影响和目标板中断时序仍按原计划通过实物联测验证。

- [13 条用例和预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/modbus-deferred-log-20261123-r2/test-specification.json>) · [默认版实际证据](<../../../VectorCAST/reports/cpu2-batch18-20261109/modbus-deferred-log-20261123-r2/default/invocation.json>) · [工程版实际证据](<../../../VectorCAST/reports/cpu2-batch18-20261109/modbus-deferred-log-20261123-r2/engineering/invocation.json>)

## 2026-11-23 Modbus 写入后观察的正式 Core 主机证据

SWSR-DSM-072 的普通通信关联补入原 Core 双配置复验。两套各 93 条、3,243 项比较均通过独立实际复核，MB028、MB029、MB030、MB089 在两种配置下均通过已批准的回调写入后观察。其余比较定义和对应实测结果按同一份证据保存。较早的 13 条日志补测继续引用其各 106 条报告，避免按同一旧用例重复计数。

普通通信对整条安全链的隔离、硬件时序及需求充分性仍按 SWSR-DSM-072 的后续条件跟踪。

- [原 Core 运行独立复核](<../../../VectorCAST/reports/cpu2-batch18-20261109/modbus3-93-original-core-independent-20261123-r3/independent-official-original-core-review-r3.json>) · [逐例原始结果核对](<../../../VectorCAST/reports/cpu2-batch18-20261109/modbus3-93-corrected-runtime-candidate-20261123-r1/actual-r3-orchestration/corrected-dual-core-actual-readback.json>)

## 2026-11-23 流监视默认版原用例与当前源码复验

SWSR-DSM-012、SWSR-DSM-040 的 Monitor 层沿用指定用例。MON_PUBLISH_PROFILE_PAYLOAD_NULL 核对已解码载荷的空指针拒绝，MON_PUBLISH_FIRST_LATE 核对首帧迟到，MON_READ_EXACT_EXPIRY 和 MON_READ_SLOT_GENERATION_TORN 核对截止时读取及读取到不一致的快照。107 条中 106 条含显式数值预期，24,036 项比较与此前原始记录逐项相同。该结果引用测试配置中的时限，实际 DM4 协议时限、整条采集链和目标验证分别跟踪。

- [逐例实测与历史对照](<../../../VectorCAST/reports/cpu2-batch18-20261109/monitor-default-107-20261123-r1/raw-evidence-review.json>) · [默认版报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/monitor-default-107-20261123-r1/native/full-report.html>)

## 2026-11-23 工程台架快照有效期与规则集 3 目标差异

| 软件需求 | 本批代表用例 | 主机证据及尚待验证的条件 |
| --- | --- | --- |
| SWSR-DSM-012 整帧验收、失败撤销 | MW_SSC1_WRONG_SOURCE_REVOKES、MW_SSC1_REPEAT_SEQ_REVOKES、MW_RULE3_TX_AGE_50/51 | 专用入口遇错源或重复序号均撤销旧快照。普通发布入口接受了发送前年龄 51 ms。上层年龄门禁、CRC 和生产配置按实际调用链验证。 |
| SWSR-DSM-040 独立超时及完整性 | MW_SSC1_W142_MS148/149、MW_RULE3_RECEIVE_109/110、MW_RULE3_PUBLISH_LAG_9/10、MW_RULE3_PENDING_TICK_246/269 | 现行填充工程入口的接收边界符合本批定义。普通入口对规则集 3 的 110 ms 接收、严格小于 10 ms 的发布限制及首帧未完成时的绝对截止仍有差异。 |
| SWSR-DSM-022 读取未过期快照 | MW_SSC1_PADDED_READ_698/699、MW_RULE3_RETAIN_645/646/669/670 | 工程专用入口在 699 ms 撤销；普通候选入口报告 646 ms 截止。规则集 3 在此合同和报告年龄下规定 670 ms。此组仅验证 Monitor 的读取，搜索、跟踪和停机由更高层验证。 |

工程入口 27 条全通过。目标规则的 29 条中 17 条通过、12 条保留失败，详表逐项列出 488 项预期及实测。上述关联不关闭整条需求。工作区的常规 0x02、工程 0x03 规则集 2 和拟验收的规则集 3 分别跟踪。

- [全部用例与设计依据](<../../../VectorCAST/CUBE_UnitTests/environment/CPU2_MONITOR_WIRE/用例依据.md>) · [工程入口实测](<../../../VectorCAST/reports/cpu2-batch18-20261109/monitor-wire-20261123-r1/readback/bench-results.json>) · [规则集 3 实测差异](<../../../VectorCAST/reports/cpu2-batch18-20261109/monitor-wire-20261123-r1/readback/rules3-results.json>) · [协议版本与配对边界](<../../01_协议与寄存器/传感器通信协议/传感器安全协议SIL/01_现行协议/DM4_SSC1规则集3_STOP事务时限变更.md>)

## 2026-11-23 SSC1 工程上层对年龄、到期和业务交付的联测

SWSR-DSM-012 的发送前年龄与字段质量子条件可定位至 SSC1_FLOW_SENDER_AGE_50、SSC1_FLOW_SENDER_AGE_51、SSC1_FLOW_BUSINESS_REJECTS_QUALITY_99。前两例验证工程轮询入口在 50/51 ms 的接受与拒绝。SWSR-DSM-040 的时限子条件可定位至 SSC1_FLOW_PLAIN_VALIDATION_AT_1270、SSC1_FLOW_PADDED_VALIDATION_AT_1323 和 SSC1_FLOW_PREVIOUS_EXPIRES_AT_PUBLISH。前两例的 START 应答时刻为 1,000 ms，后一例确认过期后的新帧未获发布。

SWSR-DSM-022 的样本采用与故障处置子条件可定位至 SSC1_FLOW_BUSINESS_ACCEPTS_ONE、SSC1_FLOW_BUSINESS_REJECTS_AGE_51 及 SSC1_FLOW_BUSINESS_REVOKES_PREVIOUS。实测分别覆盖交付有效样本、拒绝不合格数据和旧快照失效，并记录向外部故障与停止端口发出的请求。20 条联测的 400 项原始观察均匹配。当前结果适用于工程版主机软件；物理停机、生产规则集和安全功能最终评审另行验收。

- [用例输入与逐项预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/monitor-bench-flow-integration-20261123-r1/scenarios.json>) · [实测与已链接实现](<../../../VectorCAST/reports/cpu2-batch18-20261109/monitor-bench-flow-integration-20261123-r1/readback/raw-review.json>) · [VectorCAST 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/monitor-bench-flow-integration-20261123-r1/native/full-report.html>)

## 2026-11-23 流监视与上层联测的逐例索引

27 条工程入口、29 条目标时限和 20 条上层联测按用例编号去重，共 76 条。64 条通过，其中 59 条支持指定需求的部分条件，5 条作为诊断或对照保留；其余 12 条如实记录规则集 3 目标差异。1,379 项比较中有 1,244 项匹配、135 项不符。逐例表给出需求条款和责任层；每条可进入对应报告位置，逐字段清单保留输入、预期、实际值和 XML 对照。单条用例关联多个条款时只计一次。

- [76 条用例与需求子条件](<../../../VectorCAST/inventory/migration-candidates/monitor-case-trace-20261123-r1/逐例追溯.md>) · [完整逐字段清单](<../../../VectorCAST/inventory/migration-candidates/monitor-case-trace-20261123-r1/case-trace.json>)

## 2026-11-23 UART6 工程接收与 STOP 逐例追溯

20 条共 377 项实测比较全部匹配。原 STOP 占 6 条、97 项，新增原始字节读取占 14 条、280 项。逐例表给出 STOP 发送及静默、接收阶段限制及错误回传等子条件和实测依据。8 条仅作诊断，记录本机行为边界。原始字节捕获时刻和本地代次单列观察，整帧数据年龄、线上会话和最终安全退出继续按各自入口验证。

- [UART6 逐例追溯](<../../../VectorCAST/inventory/migration-candidates/uart6-case-trace-20261123-r1/逐例追溯.md>) · [全部原始值及报告定位](<../../../VectorCAST/inventory/migration-candidates/uart6-case-trace-20261123-r1/case-trace.json>)


## 2026-11-23 Monitor 零载荷单元接口证据

本批为 SWSR-DSM-040 的输入完整性和 SWSR-DSM-022 的快照读取边界提供辅助证据。合法非零 Profile 收到零载荷时被拒绝。测试装置提供 Profile 拒绝结果或错误帧长时，Monitor 同样清空快照。直接向 Monitor 同时提供无效零长度合同和校验成功时，零载荷快照可发布。这条诊断覆盖了原先未命中的复制分支，也明确了调用方必须先完成 Profile 验证的前置条件。生产路径的注册表校验、DM4 解码和必需字段检查按源码定位。本批保留为主机单元证据，需求整条维持原评审状态。

- [四条用例与 36 项原始比较对照](<../../../VectorCAST/reports/cpu2-batch18-20261109/monitor-zero-payload-20261123-r1/raw-coverage-review.json>) · [原生完整报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/monitor-zero-payload-20261123-r1/native/full-report.html>)

## 2026-11-23 Deadline、时序包络及约束的需求子条件

| 软件需求 | 通过的整组用例 | 可追溯的主机证据 |
| --- | --- | --- |
| SWSR-DSM-040 独立超时 | DEADLINE_ALL、TIMING07_ORDER_ALL_GROUPS | 截止点采用半开区间，同时比较事件及当前时刻。时序约束候选按数据年龄和报告间隔检查边界；实际协议时限与超时后的快照撤销继续验证。 |
| SWSR-DSM-053 防御式处理 | DEADLINE_ALL、TIMING06_ORDER_ALL_GROUPS、TIMING07_ORDER_ALL_GROUPS | 核对溢出或无效输入的拒绝与指定输出清零、时序包络身份不一致或内容损坏的拒绝，以及封印完整但三类约束值不合法时的拒绝。目标板上的安全故障处置继续验证。 |

本轮 33 条、501 项比较均通过。上表 3 条整组正常用例关联列出的子条件，30 条模拟失败仅用于核对旧测试驱动的执行、退出顺序。逐例索引记录原归档条件的行号、实际 XML 以及 Windows 进程证据。需求整条沿用原评审状态。

- [33 条用例与原始证据](<../../../VectorCAST/reports/cpu2-batch18-20261109/timing-case-trace-20261123-r1/case-trace.json>)

## 2026-11-23 生产准入的需求子条件

| 软件需求 | 已通过的整组用例 | 可追溯的主机子条件 |
| --- | --- | --- |
| SWSR-DSM-010 | REGISTRY_ALL | 生产消费要求下，真实内置未准入条目被校验拒绝 |
| SWSR-DSM-021 | REGISTRY_ALL | 生产准入检查的局部拒绝路径 |

整组正常用例执行了原始输入和产品判据，模拟首错用例用于核对原测试驱动。上述关联仅覆盖所列子条件。实际设备、完整安全流程及需求责任方评审按原计划跟踪。

- [逐例对照、原源代码位置和原始值](<../../../VectorCAST/reports/cpu2-batch18-20261109/session-binding-admission-evidence-20261123-r1/case-trace-registry.json>)

## 2026-11-23 位置输入绑定的需求子条件

| 软件需求 | 已通过的整组用例 | 可追溯的主机子条件 |
| --- | --- | --- |
| SWSR-DSM-022 | BINDING25_ORDER_ALL_GROUPS | 位置原始计数、代次和回执须同一快照，读数与换算后的值受绑定 |

整组正常用例执行了原始输入和产品判据，模拟首错用例用于核对原测试驱动。上述关联仅覆盖所列子条件。实际设备、完整安全流程及需求责任方评审按原计划跟踪。

- [逐例对照、原源代码位置和原始值](<../../../VectorCAST/reports/cpu2-batch18-20261109/session-binding-admission-evidence-20261123-r1/case-trace-binding.json>)

## 2026-11-23 会话配置的需求子条件

| 软件需求 | 已通过的整组用例 | 可追溯的主机子条件 |
| --- | --- | --- |
| SWSR-DSM-021 | SESSION08_ORDER_ALL_GROUPS | 错配配置及跨配置代次拒绝 |
| SWSR-DSM-053 | SESSION08_ORDER_ALL_GROUPS | 配置源损坏、内容损坏及封印投影不符时拒绝 |

整组正常用例执行了原始输入和产品判据，模拟首错用例用于核对原测试驱动。上述关联仅覆盖所列子条件。实际设备、完整安全流程及需求责任方评审按原计划跟踪。

- [逐例对照、原源代码位置和原始值](<../../../VectorCAST/reports/cpu2-batch18-20261109/session-binding-admission-evidence-20261123-r1/case-trace-session.json>)

## 2026-11-23 位置和运动输入投影的需求子条件

SWSR-DSM-022 的位置和运动输入核验由 PROJECTION31_ORDER_ALL_GROUPS 与 PROJECTION32_ORDER_ALL_GROUPS 提供局部主机证据。原位置用例检查源身份与时间关系，运动用例检查回执与时间关系。其余 15 条用于核对旧测试驱动的首错停止和退出。搜索、跟踪、物理运动和需求整体审查继续按原计划验证。

- [17 条用例、原条件行号和实测结果](<../../../VectorCAST/reports/cpu2-batch18-20261109/session-binding-admission-evidence-20261123-r1/projection-case-trace.json>)

## 2026-11-23 配置快照与输入快照的需求子条件

| 软件需求 | 已通过的整组用例 | 可追溯的主机子条件 |
| --- | --- | --- |
| SWSR-DSM-021 安全进入前的配置检查 | SNAPSHOT04_ORDER_ALL_GROUPS | 配置快照检查持久化提交健康和参数范围。 |
| SWSR-DSM-022 可信输入使用 | SNAPSHOT15_ORDER_ALL_GROUPS | 输入快照拒绝身份不匹配及错误代次，并检查时间、年龄和源间偏差。 |
| SWSR-DSM-053 异常输入处理 | SNAPSHOT04_ORDER_ALL_GROUPS、SNAPSHOT15_ORDER_ALL_GROUPS | 配置代次失败及维护锁定触发拒绝，输入快照按原定义拒绝无效参数并清零指定输出。 |

24 条用例的 648 项比较均通过。2 条完整正常路径关联所列子条件，22 条模拟首错用于核对原测试驱动。记录包含原条件行号、逐例原始 XML 和 Windows 退出码。实际传感器输入、运动处置和需求整体评审继续按原计划验证。

- [24 条用例与原始证据](<../../../VectorCAST/reports/cpu2-batch18-20261109/snapshot-case-trace-20261123-r1/case-trace.json>)

## 2026-11-23 运行结果端口和撤销的需求子条件

| 软件需求 | 已通过的整组用例 | 可追溯的主机子条件 |
| --- | --- | --- |
| SWSR-DSM-023 | PORT12_ORDER_ALL_GROUPS | 依次核对准备、提交与消费及空闲前后状态 |
| SWSR-DSM-023 | PORT12_ORDER_ALL_GROUPS | 重试时的代次隔离和序列关联 |
| SWSR-DSM-023 | PORT19_ORDER_ALL_GROUPS | 旧结果撤销、重复撤销幂等和旧输入重放拒绝 |
| SWSR-DSM-053 | PORT19_ORDER_ALL_GROUPS | 超时条件的原撤销结果及首错状态 |

整组通过的测试提供所列候选机制的局部主机证据。模拟首错用例仅用于核对旧测试驱动的停止和退出。正式发布入口的唯一写者、真实中断与并发读取、目标板上的安全故障处置继续按原计划验证。

- [逐例证据、原代码行与需求位置](<../../../VectorCAST/reports/cpu2-batch18-20261109/result-path-evidence-20261123-r1/port-case-trace.json>)

## 2026-11-23 结果发布及更新的需求子条件

| 软件需求 | 已通过的整组用例 | 可追溯的主机子条件 |
| --- | --- | --- |
| SWSR-DSM-023 | PUBLISH13_ORDER_ALL_GROUPS | 准备阶段保持既有发布相关状态 |
| SWSR-DSM-023 | PUBLISH13_ORDER_ALL_GROUPS | 检查准备结果损坏及回放拒绝 |
| SWSR-DSM-023 | PUBLISH14_ORDER_ALL_GROUPS | 用原稳定输入核对持续更新的发布、门控 epoch 和序号 |
| SWSR-DSM-053 | PUBLISH14_ORDER_ALL_GROUPS | 末端序号条件按原定义拒绝或结束 |

整组通过的测试提供所列候选机制的局部主机证据。模拟首错用例仅用于核对旧测试驱动的停止和退出。正式发布入口的唯一写者、真实中断与并发读取、目标板上的安全故障处置继续按原计划验证。

- [逐例证据、原代码行与需求位置](<../../../VectorCAST/reports/cpu2-batch18-20261109/result-path-evidence-20261123-r1/publish-case-trace.json>)

## 2026-11-23 稳定结果与结果门控的需求子条件

| 软件需求 | 已通过的整组用例 | 可追溯的主机子条件 |
| --- | --- | --- |
| SWSR-DSM-023 | STABLE17_ORDER_ALL_GROUPS | 稳定结果进入的阈值条件 |
| SWSR-DSM-023 | STABLE17_ORDER_ALL_GROUPS | 离开允许带后的撤销及重新建立 |
| SWSR-DSM-023 | STABLE18_ORDER_ALL_GROUPS | 比较受信输入后打开候选发布门 |
| SWSR-DSM-053 | STABLE18_ORDER_ALL_GROUPS | 拒绝错误序号和超时 |

整组通过的测试提供所列候选机制的局部主机证据。模拟首错用例仅用于核对旧测试驱动的停止和退出。正式发布入口的唯一写者、真实中断与并发读取、目标板上的安全故障处置继续按原计划验证。

- [逐例证据、原代码行与需求位置](<../../../VectorCAST/reports/cpu2-batch18-20261109/result-path-evidence-20261123-r1/stable-case-trace.json>)

## 2026-11-23 运动保护、间隙与传感器输入的原用例补证

| 需求 | VectorCAST 入口 | 核对范围 |
| --- | --- | --- |
| SWSR-DSM-022 | MOTION_SENSOR03_ORDER_ALL_GROUPS、MOTION_SENSOR23_ORDER_ALL_GROUPS、MOTION_SENSOR30_ORDER_ALL_GROUPS | 运动保护距离与余量传递、原始位置投影及传感器回执的时间和年龄条件。 |
| SWSR-DSM-053 | MOTION_SENSOR03_ORDER_ALL_GROUPS、MOTION_SENSOR23_ORDER_ALL_GROUPS、MOTION_SENSOR30_ORDER_ALL_GROUPS | 无效输入、溢出、内存重叠及错误投影的原处理判定。 |

引用执行台账同批 29 条的原始 VectorCAST 比较和 Windows 退出记录。模拟失败用于验证原程序的继续执行、首错停止和退出。目标板停机、实际传感器时序和整条需求验收继续按实施计划执行。

## 2026-11-23 SensorSafe 事务序列原程序补证

SWSR-DSM-040 的事务序列、拒绝与清除路径由 TRANSACTION29_ORDER_ALL_GROUPS 提供局部软件证据。原 12 组保持顺序，覆盖终止事务序号和代次、终止帧拒绝、传输异常锁闭与独立输出清除。另 12 条用于核对首错停止及原退出码。目标板总线时序、真实通信异常注入和整条需求验收继续执行。

## 2026-11-23 UART6 半帧接收时间与代次证据

SWSR-DSM-040 的局部组帧证据由 RX_HEADER_STALE_GENERATION、RX_HEADER_TIME_REVERSAL_PUSH、RX_HEADER_EXACT_KNOWN_WIRE_BUDGET、RX_HEADER_EXCEEDED_KNOWN_WIRE_BUDGET、RX_HEADER_EXACT_UNKNOWN_WIRE_BUDGET 和 RX_HEADER_EXCEEDED_UNKNOWN_WIRE_BUDGET 提供。逐例验证旧代次、捕获时间倒退、帧内时限极值、拒绝后缓冲清除和有效候选帧的字节保持。CRC、完整服务会话、可信快照撤销和目标 UART 时间仍引用各自验证记录。

- [原始结果和头文件覆盖](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-rx-header-boundaries-20261123-r3/header-rx-coverage-readback.json>)

## 2026-11-23 运行核配置拒绝与方向值域证据

SWSR-DSM-053 的局部防御行为由 RUNTIME_HEADER_ACTION_TIMEOUT_ZERO、RUNTIME_HEADER_AGE_ABOVE_TIMEOUT、RUNTIME_HEADER_POSITIONS_EQUAL、RUNTIME_HEADER_OUTSIDE_DIRECTION 以及同批其余配置边界用例复验。运行核配置不满足值约束时拒绝，域外方向返回无效。合法边界对照均通过。配置来源验收、会话权限及真实安全故障动作仍引用各自证据。

- [19 条原始结果和判定条件](<../../../VectorCAST/reports/cpu2-batch18-20261109/runtime-config-header-mcdc-20261123-r2/runtime-config-mcdc-readback-r2.json>)

## 2026-11-23 故障优先级和参数写入前置判定

SWSR-DSM-053 的局部主机行为由 FAULT_MACROS_ERROR_LOCAL_OVER_GLOBAL_1、FAULT_MACROS_ERROR_GLOBAL_OVER_REQUEST_0、FAULT_MACROS_SWITCH_REQUEST_OVER_RET_7 和 PARAM_POLICY_FAULT_RECOVERY_ACTIVE 等用例验证。局部错误先处理，其次为全局错误和命令切换，命令切换返回前不再求值传入表达式。测试观察并核对了停止与日志调用顺序。参数请求上下文遇到有效命令占用或故障恢复时拒绝。正式 SIL 写门禁、持久化、目标板停机与故障恢复动作保留各自验证义务。

- [故障管理宏逐例结果](<../../../VectorCAST/reports/cpu2-batch18-20261109/fault-manager-header-macros-20261123-r1/fault-manager-macro-readback.json>) · [参数条件逐例结果](<../../../VectorCAST/reports/cpu2-batch18-20261109/system-parameter-header-contract-20261123-r1/parameter-header-coverage-readback.json>)


## 2026-11-23 Modbus FC10 写入保护、回滚与保存反馈补测

作为 SWSR-DSM-072 普通通信隔离的关联证据，默认版、工程版分别保留以下真实 FC10 软件路径及预期。测试装置模拟外部写票、保存和电机应用动作。实际部件动作及 SWSR-DSM-072 完整关闭继续按原追溯项验证。

| 观察范围 | VectorCAST 用例 |
| --- | --- |
| 重复命令的确认与是否覆盖待执行命令 | MBX_REPEATED_NONINTERRUPTIBLE、MBX_REPEATED_INTERRUPTIBLE |
| 恢复出厂三阶段拒绝前置参数写入及正常对照 | MBX_PENDING_FACTORY_RESTORE、MBX_ACTIVE_FACTORY_RESTORE、MBX_FACTORY_STORAGE_IN_PROGRESS、MBX_ARGUMENT_ACCEPTED_WHILE_ACTIVE |
| 测量、自动恢复与空闲错误状态的持久写入权限 | MBX_NORMAL_WRITE_DENIED_DURING_MEASUREMENT、MBX_NORMAL_WRITE_DENIED_DURING_AUTO_RECOVERY、MBX_NORMAL_WRITE_ALLOWED_IN_IDLE_ERROR |
| 编码轮、AO 仿真、AO 和继电器参数候选拒绝 | MBX_ENCODER_ZERO_INVALID、MBX_SIMULATION_INVALID_VALUE、MBX_SIMULATION_DISABLED_OUTPUT、MBX_AO_REJECTS_CANDIDATE、MBX_RELAY_REJECTS_CANDIDATE |
| 写票失效、应用失败、保存失败和写票归还失败 | MBX_MUTATION_LOST_BEFORE_APPLY、MBX_APPLY_FAILS_RESTORE_RAM、MBX_SAVE_FAILS_RAM_RETAINED、MBX_RELEASE_FAILS_ACK_OVERRIDDEN |

- [逐例预期及各边界的检查](<../../../VectorCAST/reports/cpu2-batch18-20261109/modbus-fc10-write-paths-20261123-r1/test-specification.json>) · [双配置原始结果索引与覆盖](<../../../VectorCAST/reports/cpu2-batch18-20261109/modbus-fc10-write-paths-20261123-r1/fc10-coverage-readback.json>)


## 2026-11-23 Modbus FC10 数值边界实测及剩余覆盖审查

作为 SWSR-DSM-072 普通通信隔离的关联证据，以下新增用例在默认版和工程版均执行通过。按产品函数及原始比较追溯。实际设备动作和该需求的整体验收继续按正式计划跟踪。

| 观察范围 | VectorCAST 用例 |
| --- | --- |
| 活动命令变更与四种罐高缓存边界 | MBZ_CHANGE_ACTIVE_COMMAND，MBZ_TANK_POSITION_POSITIVE、MBZ_TANK_POSITION_NEGATIVE、MBZ_TANK_POSITION_AT_INT32_MAX、MBZ_TANK_POSITION_SATURATED |
| 电机电流操作、AO 禁用与探底方式 | MBZ_MOTOR_CURRENT_SUCCESS、MBZ_MOTOR_CURRENT_FAILED、MBZ_DISABLING_AO_CLEARS_SIMULATION、MBZ_ANGULAR_BOTTOM_DETECTION |
| 液位定时矫正与探底阈值 | MBZ_REFRESH_ENABLE_ABOVE_ONE、MBZ_REFRESH_INTERVAL_BELOW_MINIMUM、MBZ_REFRESH_INTERVAL_MINIMUM、MBZ_REFRESH_INTERVAL_MAXIMUM、MBZ_REFRESH_INTERVAL_ABOVE_MAXIMUM、MBZ_BOTTOM_THRESHOLD_AT_INT32_MAX、MBZ_BOTTOM_THRESHOLD_ABOVE_INT32_MAX |
| 单独调用的三项防御路径 | MBZ_NULL_ENCODER、MBZ_INPUT_PRESET_IGNORED、MBZ_UNKNOWN_WRONG_ADDRESS_API |

- [逐例定义](<../../../VectorCAST/reports/cpu2-batch18-20261109/modbus-fc10-limits-20261123-r1/test-specification.json>) · [双配置实际证据](<../../../VectorCAST/reports/cpu2-batch18-20261109/modbus-fc10-limits-20261123-r1/fc10-limits-readback.json>) · [剩余覆盖与复核条件](<../../../VectorCAST/reports/cpu2-batch18-20261109/modbus-fc10-limits-20261123-r1/residual-coverage-review-candidate.json>)


## 2026-11-23 TMC5130 运动保护与诊断补测

| 需求关联 | 补测用例 | 主机实测内容 |
| --- | --- | --- |
| SWSR-DSM-022、SWSR-DSM-042 | TMG_SECOND_POSITION_FRAME_FAILS、TMG_THIRD_POSITION_FRAME_FAILS、TMG_POSITION_RECOVERS_ON_THIRD_READING、TMG_MOVE_RELATIVE_POSITION_FAILS、TMG_MOVE_RELATIVE_OVERFLOW_POSITIVE、TMG_MOVE_RELATIVE_OVERFLOW_NEGATIVE | 位置样本拒绝、恢复及相对位置边界 |
| SWSR-DSM-022、SWSR-DSM-042 | TMG_WAIT_RAMPSTAT_FAIL_MASKED、TMG_WAIT_XACTUAL_FAIL_MASKED、TMG_WAIT_XTARGET_FAIL_MASKED、TMG_WAIT_DRIVER_ERROR_SLOW_STOP_FAILED、TMG_WAIT_POWER_ERROR_SLOW_STOP_FAILED、TMG_WAIT_POSITION_ERROR_SLOW_STOP_FAILED、TMG_WAIT_COLLISION_SLOW_STOP_FAILED、TMG_WAIT_POSITION_SPI_ERROR_WITH_FRESH_SNAPSHOT | 模拟故障下的慢停、故障类别与快照交接，观察中断屏蔽时的诊断输出 |
| SWSR-DSM-060 | 其余 12 条停机、目标位置、速度和电流用例 | 模拟 SPI 保持每帧预期写入顺序，阶段失败立即返回 |

实际停机响应、硬件 SPI 截止、整条安全搜索和跟踪路径及需求关闭继续按原计划验证。

- [26 条用例的逐例定义](<../../../VectorCAST/reports/cpu2-batch18-20261109/tmc5130-protection-gaps-20261123-r1/test-specification.json>) · [原始结果、覆盖及剩余项](<../../../VectorCAST/reports/cpu2-batch18-20261109/tmc5130-protection-gaps-20261123-r1/tmc5130-protection-readback.json>)


## 2026-11-23 普通 AO 与 AD5421 冷启动诊断和定时任务边界

下表为 SWSR-DSM-048 普通输出关联的主机证据。真实回路电流、硬件时序及完整需求继续按 P4 验证。

| 观察范围 | 用例 |
| --- | --- |
| 无配对开始及中断中结束直接测试的拒绝 | AO_END_DIRECT_WITHOUT_BEGIN、AO_END_DIRECT_IN_ISR_RETAINS_OWNER |
| 芯片未就绪、关闭后处理已挂起任务时无 SPI | AO_COMMUNICATION_BEFORE_CHIP_READY、AO_CLOSED_BEFORE_PENDING_REFRESH |
| 空诊断快照的两项本地防御规则 | AO_FAULT_NO_DRIVER_SNAPSHOT、AD5421_PROMOTE_NO_SNAPSHOT |

- [逐例定义和预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/ao-ad5421-boundaries-20261123-r1/specification.json>) · [原始结果和覆盖](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-probe-20261119-r1/ao-ad5421-boundaries-20261123-r1/boundary-readback.json>)

## 2026-11-23 掉电监控恢复与启动前复核逐例追溯

SWSR-DSM-043 与 SWSR-DSM-061 追加 6 条 CPU2 本地电源监控软件用例。ADC、DMA、溢出标志和中断状态由主机测试装置模拟；FRAM 观察限于普通访问锁和紧急写入申请。用例名称与报告和原始结果一致。

| 用例 | 候选需求 | 比较 | 实际验证 |
| --- | --- | ---: | --- |
| PMX_LOW_WHILE_MASKED | SWSR-DSM-043 | 8 | 低压锁存后禁止运动并锁定常规 FRAM，原中断屏蔽状态保持 |
| PMX_ARM_AFTER_ONE_RECOVERED_TICK | SWSR-DSM-043 | 8 | 原始采样已达 2482，只有 1 个稳定采样周期时仍保持低压活动，未申请紧急写入，常规 FRAM 继续锁定 |
| PMX_BELOW_RECOVER_BOUNDARY | SWSR-DSM-043、SWSR-DSM-061 | 11 | 满足前置恢复等待后，最终原始采样 2481 仍维持低压锁存及运动禁止 |
| PMX_AT_RECOVER_BOUNDARY | SWSR-DSM-043、SWSR-DSM-061 | 11 | 满足前置恢复等待后，最终原始采样 2482 通过本地电源检查，清除该模块的运动禁止 |
| PMX_DMA_STOPS_AT_FINAL_RECHECK | SWSR-DSM-043、SWSR-DSM-061 | 11 | 进入最终临界区时 DMA 停止，拒绝恢复，保留低压锁存及运动禁止 |
| PMX_ADC_OVERRUN_AT_FINAL_RECHECK | SWSR-DSM-043、SWSR-DSM-061 | 11 | 进入最终临界区时 ADC 溢出，拒绝恢复，保留低压锁存及运动禁止 |

该批覆盖本地电源软件路径。CPU1 供电诊断消费、真实电源阈值与波形、物理输出及运动禁止的全链路、批准的启动与接管条件，仍需各自的需求与验证证据。

- [VectorCAST 完整报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/power-monitor-final-recheck-20261123-r1/native/full-report.html>) · [原始结果与覆盖复算](<../../../VectorCAST/reports/cpu2-batch18-20261109/power-monitor-final-recheck-20261123-r1/power-monitor-final-recheck-readback.json>)

## 2026-11-23 FRAM 调用上下文与保留区边界逐例追溯

以下主机诊断用例补充 SWSR-DSM-044 的底层 FRAM 访问控制证据。其中两个保留区用例也补充 REQ-BOOT-001 与 REQ-JOURNAL-001 的地址隔离证据。SPI、FRAM 存储内容和中断上下文由主机装置模拟，最终参数保存许可由测试端口提供。

| 用例 | 比较 | 验证内容 |
| --- | ---: | --- |
| PFCTX_MASKED_NEW_AND_LEGACY_READ | 13 | 屏蔽中断时，新事务入口返回忙且不发票。旧兼容读仍完成，保留原中断屏蔽位 |
| PFCTX_WRITE_FROM_WRONG_ISR | 14 | 把线程取得的写票放到另一中断上下文使用时拒绝写入。回到原上下文后只写入指定两字节 |
| PFCTX_READ_AFTER_MASK_CHANGE | 14 | 屏蔽状态变化后使用原读票被拒绝，读取缓冲保持。恢复原屏蔽状态后可用原票读取 |
| PFCTX_WRONG_CONTEXT_END_LOCKS_LEDGER | 11 | 错误中断上下文归还导致仲裁故障锁闭。回到原上下文后，新读取和原票写入仍被拒绝 |
| PFCTX_CROSS_BOOT_RESERVED_EDGE | 10 | 0x11FF 的单字节普通读取成功。读取两字节并跨入 0x1200 保留区时拒绝 |
| PFCTX_CROSS_JOURNAL_RESERVED_EDGE | 10 | 0x1FFF 的单字节普通读取成功。读取两字节并跨入 0x2000 保留区时拒绝 |
| PFCTX_FINAL_SAVE_REFUSES_ISR_AND_MASK | 10 | 屏蔽中断时拒绝最终参数写入，中断上下文中拒绝最终参数读，两者均未请求上层保存许可 |

生成产物保护复验和独立复核待完成。继续按 SWSR-DSM-044 验证完整 A/B、CRC32、写后读回、SIL 运行期写入排斥及真实掉电恢复。

- [诊断报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/power-fram-context-20261123-r1/diagnostic-r4/full-report.html>) · [逐例原始观测与覆盖复算](<../../../VectorCAST/reports/cpu2-batch18-20261109/power-fram-context-20261123-r1/diagnostic-result-readback.json>)

### FRAM 逐例追溯复验补记

上列 7 条及原 18 条已在生成产物保护下完成 VectorCAST 复验。25 条、15,640 项比较全部通过，逐例结果与诊断阶段一致。生成产物保护已核实，独立复核及 SWSR-DSM-044、REQ-BOOT-001、REQ-JOURNAL-001 的剩余验证条件继续跟踪。

- [复验报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/power-fram-context-20261123-r1/native-r6/full-report.html>) · [逐项结果与覆盖复算](<../../../VectorCAST/reports/cpu2-batch18-20261109/power-fram-context-20261123-r1/power-fram-context-readback.json>)

## 2026-11-24 UART6 交接与释放条件逐例追溯

下列用例作为 SWSR-DSM-032 的局部软件证据，验证 UART6 交接、空闲观察及停流后允许归还资源的前置条件。其中工程资源快照两例验证观察的有效性和读取副作用。测试使用工程配置、真实 UART6 所有权与服务状态判定，时钟、寄存器及 HAL 由主机装置提供。

| VectorCAST 用例 | 比较 | 已验证子条件 |
| --- | ---: | --- |
| UART6_GUARD_HANDOVER_QUIET | 7 | 连续静默满 3 毫秒才成功，等待期间保持交接占用且未挂接接收 |
| UART6_GUARD_HANDOVER_CANCEL | 7 | 等待期间取消，结束等待并保留交接占用 |
| UART6_GUARD_HANDOVER_BUSY_RX | 7 | 模拟接收标志持续置位，等到 5 毫秒预算后超时 |
| UART6_GUARD_HANDOVER_DMA_ARMED | 7 | DMA 接收已使能时立即拒绝等待，保留输出时刻初值 |
| UART6_GUARD_HANDOVER_CLOCK_LOST | 7 | 等待途中时钟失效立即中止，保留最后一次有效时刻 |
| UART6_GUARD_IDLE_4_5_6MS | 10 | 帧间静默在 4 毫秒仍忙，5 和 6 毫秒满足条件 |
| UART6_GUARD_IDLE_QUEUED_OR_TIME_REVERSED | 10 | 逆序时刻拒绝，队列已有一个接收字节时仍忙，观察保留字节 |
| UART6_GUARD_IDLE_STOP_USE_LAST_IO | 10 | STOP 等待以实际最后收发时刻计算静默，未到 5 毫秒保持忙 |
| UART6_GUARD_SNAPSHOT_NULL_OR_ISR | 15 | 空指针拒绝，中断上下文拒绝且输出标记无效 |
| UART6_GUARD_SNAPSHOT_CAPTURE_WITH_QUEUED_BYTE | 15 | 有排队字节时正确报告所有权、代次和接收状态，主机装置中的数据寄存器和队列内容保留 |
| UART6_GUARD_SERVICE_STOPPED_OFFLINE_AND_READY | 5 | 控制就绪和离线两态都需要端点已确认静默 |
| UART6_GUARD_SERVICE_PENDING_OR_UNBOUND | 7 | 缺服务、接收接口不符、待办事务或监控仍在运行均拒绝归还 |

新增 12 条和原回归 20 条均通过。本批补证范围为工程配置下的 UART6 软件条件。持续跟踪主流程、普通测量启动阻断、取消记录分类、真实 CPU1 停流以及板级所有权和时序需要各自的集成或台架证据。需求充分性及签审待办。

- [原生完整报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-guards-20261124-r1/warm-execution-r2/full-report.html>) · [逐例实际值](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-guards-20261124-r1/warm-execution-r2/new-comparisons.json>) · [执行前后用例定义](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-guards-20261124-r1/warm-execution-r2/after.tst>)

## 2026-11-24 位置联测、诊断和输入防护逐例追溯

本批将 112 个不同用例关联到 5 项 SWSR 需求。Modbus 的同一组 7 个用例在默认版和工程版各执行一次，因此共记录 119 个配置执行项、1,847 项通过的比较。以下统计仅包含本批追溯收录的新增用例。需求基线为《软件安全需求规范 SWSR_DSM_V1.0》。

| 需求 | 支撑范围 | 新增用例与比较 | 主机观察 |
| --- | --- | --- | --- |
| SWSR-DSM-044 | 相关机制 | 14 个配置执行项 / 252 项 | 两套配置各全量通过 131 条、3,953 项比较。7 个新增场景核对普通 FC10 写入、两处拒绝、坐标更新后授权过期、备用周长、寄存器读取失败和驱动未初始化。授权在坐标更新后过期时返回忙，参数和保持寄存器镜像回退，跳过保存，已更新的电机步数和业务坐标保留。 [原生报告（默认）](../../../VectorCAST/reports/cpu2-batch18-20261109/modbus-position-integration-20261124-r1/approved-anchor/default/full-report.html) · [原生报告（工程）](../../../VectorCAST/reports/cpu2-batch18-20261109/modbus-position-integration-20261124-r1/approved-anchor/engineering/full-report.html) |
| SWSR-DSM-062 | 相关机制 | 57 个配置执行项 / 1,152 项 | 19 组条件各模拟线程、中断、屏蔽中断三种上下文。指定错误日志在线程态出现一次，在中断态和屏蔽中断态各出现零次。 [原生报告](../../../VectorCAST/reports/cpu2-batch18-20261109/position-interrupt-context-20261124-r1/execution/full-report.html) |
| SWSR-DSM-081 | 相关机制 | 13 个配置执行项 / 195 项 | 核对参考位置、线性和模型比较、状态一致性及寄存器读取失败。成功的比较路径更新电机调试缓存并保留业务坐标。 [原生报告](../../../VectorCAST/reports/cpu2-batch18-20261109/position-diag-20261124-r2/execution/full-report.html) |
| SWSR-DSM-051、SWSR-DSM-053 | 局部条件 | 19 个配置执行项 / 152 项 | 核对定频输入涉及的指针重叠、返回值、字节保留和限定输出范围。含 ADJACENT_CONTEXT_SOURCE_OUTPUT 的用例名称沿用原定义，其中上下文与来源仍有 8 字节重叠，只有来源与输出相邻。 [原生报告](../../../VectorCAST/reports/cpu2-batch18-20261109/fixed-input-overlap-20261124-r1/execution/full-report.html) |
| SWSR-DSM-051、SWSR-DSM-053 | 局部条件 | 16 个配置执行项 / 96 项 | 位置与运动投影各 8 条，核对完全或局部重叠、相邻缓冲区、空指针、输出清零和有效投影。 [原生报告](../../../VectorCAST/reports/cpu2-batch18-20261109/input-source-overlap-20261124-r1/projection/execution/full-report.html) |

还需验证 SIL 运行期间禁止写入与 FRAM A/B、模块整体隔离和下游安全动作、目标板中断执行上界及一致性，以及 SIL 只读观测入口的无副作用。输入投影本次登记的是位置与运动两路，传感器扩展用例未执行。需求充分性、独立评审和认证签署仍待完成。

原始执行记录、用例定义、报告指纹和逐例比较数量见[逐例索引](../../../VectorCAST/reports/cpu2-batch18-20261109/req-trace-position-and-input-20261124-r1/cpu2-requirement-case-matrix.json)。

## 2026-11-24 配置采集和发布修订边界补充追溯

双输出采集新增 14 条、126 项比较，修订边界和采集中途变化新增 15 条、120 项比较。后者回归包含前者，本节仅登记 29 个新增用例、246 项比较。

| 需求 | 局部主机证据 | 后续证据 |
| --- | --- | --- |
| SWSR-DSM-021 | 预检使用的双输出采集在未提交、激活代次错误、完整性或范围错误时拒绝，并清空独立输出。[双输出逐例](../../../VectorCAST/reports/cpu2-batch18-20261109/config-dual-capture-20261124-r1/readback.json) | 启动命令至资源取得、会话建立及运动许可的完整链路。 |
| SWSR-DSM-044 | 两个输出来自相同发布代次。采集中途状态变化时，错误分类与清零行为通过注入验证。[修订变化逐例](../../../VectorCAST/reports/cpu2-batch18-20261109/config-revision-boundaries-20261124-r1/readback.json) | 参数来源写后读回、实际 FRAM A/B、SIL 运行期写入阻断、掉电及恢复。 |
| SWSR-DSM-053 | 空指针和重叠输出拒绝且缓冲区保持，修订号耗尽后拒绝发布。[双输出逐例](../../../VectorCAST/reports/cpu2-batch18-20261109/config-dual-capture-20261124-r1/readback.json) · [修订变化逐例](../../../VectorCAST/reports/cpu2-batch18-20261109/config-revision-boundaries-20261124-r1/readback.json) | 下游故障处置和目标板真实竞态验证。 |

本节是局部主机证据，需求充分性及独立签审待办。

## 2026-11-24 运行所有者票据、完成事实与故障注入逐例追溯

按《软件安全需求规范 SWSR_DSM_V1.0》登记新增 21 个用例、71 项通过的比较。以下仅计各批新增用例。原 15 条、2,088 项回归保留原归属。SWSR-DSM-053 关联异常输入、动作票据和失败输出处置。两个同址用例同时关联 SWSR-DSM-051 的局部缓冲隔离条件，共 3 项比较，已包含在 71 项中。

| VectorCAST 用例 | 主机验证范围 | 需求 | 比较 | 已观察子条件 |
| --- | --- | --- | ---: | --- |
| [OWNERTG24_VALIDATE_NULL_STATE](<../../../VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-ticket-guards-20261124-r1/execution/full-report.html#TestCase_16_OWNERTG24_VALIDATE_NULL_STATE>) | 公开接口 | SWSR-DSM-053 | 1 | 验票入口拒绝空状态 |
| [OWNERTG24_VALIDATE_SAME_STORAGE](<../../../VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-ticket-guards-20261124-r1/execution/full-report.html#TestCase_17_OWNERTG24_VALIDATE_SAME_STORAGE>) | 公开接口 | SWSR-DSM-053、SWSR-DSM-051 | 1 | 状态与票据共享存储时拒绝 |
| [OWNERTG24_ADVANCE_NULL_OUTPUT](<../../../VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-ticket-guards-20261124-r1/execution/full-report.html#TestCase_18_OWNERTG24_ADVANCE_NULL_OUTPUT>) | 公开接口 | SWSR-DSM-053 | 1 | 重试入口拒绝空输出 |
| [OWNERTG24_ADVANCE_NULL_STATE_CLEARS_OUTPUT](<../../../VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-ticket-guards-20261124-r1/execution/full-report.html#TestCase_19_OWNERTG24_ADVANCE_NULL_STATE_CLEARS_OUTPUT>) | 公开接口 | SWSR-DSM-053 | 2 | 重试入口拒绝空状态，独立票据输出清零 |
| [OWNERTG24_ADVANCE_ALIASED_OUTPUT_PRESERVES_INPUT](<../../../VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-ticket-guards-20261124-r1/execution/full-report.html#TestCase_20_OWNERTG24_ADVANCE_ALIASED_OUTPUT_PRESERVES_INPUT>) | 公开接口 | SWSR-DSM-053、SWSR-DSM-051 | 2 | 重试输出与输入票据同址时拒绝，保留原字节 |
| [OWNERTG24_ADVANCE_INVALID_STATE_CLEARS_OUTPUT](<../../../VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-ticket-guards-20261124-r1/execution/full-report.html#TestCase_21_OWNERTG24_ADVANCE_INVALID_STATE_CLEARS_OUTPUT>) | 公开接口 | SWSR-DSM-053 | 2 | 重试入口拒绝无效状态，独立票据输出清零 |
| [OWNERTG24_BIND_NULL_STATE_CLEARS_OUTPUT](<../../../VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-ticket-guards-20261124-r1/execution/full-report.html#TestCase_22_OWNERTG24_BIND_NULL_STATE_CLEARS_OUTPUT>) | 公开接口 | SWSR-DSM-053 | 2 | 绑定入口拒绝空状态，独立票据输出清零 |
| [OWNERCF24_NONMOTION_FACT_WITH_MOTION](<../../../VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-completion-20261124-r1/execution/full-report.html#TestCase_23_OWNERCF24_NONMOTION_FACT_WITH_MOTION>) | 真实软件联测 | SWSR-DSM-053 | 4 | 非运动动作附带运动事实时拒绝，事件清零 |
| [OWNERCF24_MOVE_FACT_WITHOUT_VALID_FLAG](<../../../VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-completion-20261124-r1/execution/full-report.html#TestCase_24_OWNERCF24_MOVE_FACT_WITHOUT_VALID_FLAG>) | 真实软件联测 | SWSR-DSM-053 | 4 | 运动事实无有效标记时拒绝，事件清零 |
| [OWNERCF24_MOVE_FACT_WITH_INVERTED_TIME](<../../../VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-completion-20261124-r1/execution/full-report.html#TestCase_25_OWNERCF24_MOVE_FACT_WITH_INVERTED_TIME>) | 真实软件联测 | SWSR-DSM-053 | 4 | 运动记录时刻逆序时拒绝，事件清零 |
| [OWNERCF24_MOVE_FACT_SPEED_MISMATCH](<../../../VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-completion-20261124-r1/execution/full-report.html#TestCase_26_OWNERCF24_MOVE_FACT_SPEED_MISMATCH>) | 真实软件联测 | SWSR-DSM-053 | 4 | 运动完成速度与票据不一致时拒绝，事件清零 |
| [OWNERCF24_STOP_FACT_MOVING_DIRECTION](<../../../VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-completion-20261124-r1/execution/full-report.html#TestCase_27_OWNERCF24_STOP_FACT_MOVING_DIRECTION>) | 真实软件联测 | SWSR-DSM-053 | 4 | 停止完成仍带运动方向时拒绝，事件清零 |
| [OWNERCF24_MOTION_TICKET_SPEED_MISMATCH](<../../../VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-completion-20261124-r1/execution/full-report.html#TestCase_28_OWNERCF24_MOTION_TICKET_SPEED_MISMATCH>) | 真实软件联测 | SWSR-DSM-053 | 4 | 票据重封后速度仍不匹配时拒绝，票据原字节保持 |
| [OWNERCF24_BIND_CORRUPT_PENDING_TICKET](<../../../VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-completion-20261124-r1/execution/full-report.html#TestCase_29_OWNERCF24_BIND_CORRUPT_PENDING_TICKET>) | 真实软件联测 | SWSR-DSM-053 | 4 | 票据封印错误时拒绝绑定，输出清零 |
| [OWNERBT24_INVALID_NEXT_STATE](<../../../VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-ticket-build-20261124-r1/execution/full-report.html#TestCase_30_OWNERBT24_INVALID_NEXT_STATE>) | 私有函数单元 | SWSR-DSM-053 | 4 | 下一状态封印无效时拒绝构票，输出清零，状态保持 |
| [OWNERBT24_PENDING_ACTION_ID_MISMATCH](<../../../VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-ticket-build-20261124-r1/execution/full-report.html#TestCase_31_OWNERBT24_PENDING_ACTION_ID_MISMATCH>) | 私有函数单元 | SWSR-DSM-053 | 4 | 待决编号不一致时拒绝构票，输出清零，状态保持 |
| [OWNERBT24_PENDING_ACTION_TYPE_MISMATCH](<../../../VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-ticket-build-20261124-r1/execution/full-report.html#TestCase_32_OWNERBT24_PENDING_ACTION_TYPE_MISMATCH>) | 私有函数单元 | SWSR-DSM-053 | 4 | 待决动作类型不一致时拒绝构票，输出清零，状态保持 |
| [OWNERFI24_TRANSPARENT_CONTROL](<../../../VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-tick-fault-injection-20261124-r1/execution/full-report.html#TestCase_33_OWNERFI24_TRANSPARENT_CONTROL>) | 隔离故障注入 | SWSR-DSM-053 | 5 | 透明包装对照，输出动作、票据与待决编号一致 |
| [OWNERFI24_ACTION_ID_MISMATCH](<../../../VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-tick-fault-injection-20261124-r1/execution/full-report.html#TestCase_34_OWNERFI24_ACTION_ID_MISMATCH>) | 隔离故障注入 | SWSR-DSM-053 | 5 | 实际运行核返回后注入编号不一致，公开 Tick 拒绝且输出清零 |
| [OWNERFI24_ACTION_TYPE_MISMATCH](<../../../VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-tick-fault-injection-20261124-r1/execution/full-report.html#TestCase_35_OWNERFI24_ACTION_TYPE_MISMATCH>) | 隔离故障注入 | SWSR-DSM-053 | 5 | 实际运行核返回后注入类型不一致，公开 Tick 拒绝且输出清零 |
| [OWNERFI24_UNEXPECTED_RUNTIME_RESULT](<../../../VectorCAST/reports/cpu2-batch18-20261109/runtime-owner-tick-fault-injection-20261124-r1/execution/full-report.html#TestCase_36_OWNERFI24_UNEXPECTED_RUNTIME_RESULT>) | 隔离故障注入 | SWSR-DSM-053 | 5 | 实际运行核返回后注入异常结果，公开 Tick 拒绝且输出清零 |

隔离注入的三条故障用例先调用真实运行核，再由主机装置改变返回信息。工程接入、整机规定的安全动作及响应时限、目标板故障代表性和独立签审仍需各自证据。现有结果用于局部追溯。

- [逐例机器可读索引](<../../../VectorCAST/reports/cpu2-batch18-20261109/req-trace-runtime-owner-20261124-r1/cpu2-owner-swsr-case-trace.json>)

## 2026-11-24 结果门异常状态拒绝逐例追溯

SWSR-DSM-053 的结果门防御处理补入 10 条主机用例、76 项比较。三条覆盖不完整上下文、无上下文但携带历史序号，以及计数上限优先终止。七条覆盖可见字段、历史样本、待处理字段、预备字段、终止计数和上下文身份的单字段异常。逐例证据包含规范指纹、实际值、原始 XML、原生报告定位和命中的覆盖点。该记录覆盖候选结果门在主机上的异常拒绝与终止状态，目标板的安全响应及整条需求的验收继续按实施计划验证。

- [SWSR-DSM-053 逐例追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/result-gate-gap-20261124-r3/result-gate-swsr-trace.json>)

## 2026-11-24 稳定结果防御路径逐例追溯

软件安全需求 SWSR-DSM-053 补入稳定结果的 38 条主机用例、207 项比较，涉及输入输出重叠、状态与内容封印、绑定与样本交叉校验、内容构造异常及摘要故障下的拒绝路径。其中 35 条来自普通链接环境，3 条来自两个独立故障注入环境。逐例绑定规范、源码、原生报告定位、实测字段及原始 XML，故障注入标记保留在相应记录中。上述证据覆盖主机候选机制，目标板安全响应和整条需求验收继续按实施计划执行。

- [38 条逐例追溯记录](<../../../VectorCAST/reports/cpu2-batch18-20261109/stable-owner-digest-injection-20261124-r1/stable-result-swsr-053-trace.json>)

## 2026-11-24 受控需求与原生用例索引

对照《软件安全需求规范 SWSR_DSM V1.0》共 41 条需求，本轮汇总核对的资料中有 27 条能关联到指定 VectorCAST 通过用例。共核实 717 条报告内用例记录及 829 项需求与用例的关联，其中 603 条同时回读原始 XML。其余用例按报告定位核对通过状态，比较数沿用原逐例证据。默认版和工程版按各自报告登记，同一报告的同一用例只计一次。全部关联保留局部证据属性。

SWSR-DSM-047 增加六条明确的局部关联，观察缺少历史样本序号、缺少启动身份、配置封印异常、样本触及停止屏障、结果标志不符、内容与样本不匹配时的拒绝或关闭。定频输入重叠补测的 19 条链接接续到采用当前源码的 VectorCAST 报告，原比较值和观察阶段保持一致。

流监视规则集 3 的 12 条失败保留在索引的排除清单，见原报告及执行台账。14 条在本索引尚缺可定位的通过用例，其中多项以设计、配置、静态分析、台架或外部端点证据为主要验收依据。

| 需求 | 继续核对的证据 |
| --- | --- |
| SWSR-DSM-011 | CPU1 流启停、复位及故障静默。使用 CPU1 端点和链路记录验证。 |
| SWSR-DSM-020 | 安全与普通测量路径隔离先做软件联测。输出响应和跟随速度用目标板、台架验证。 |
| SWSR-DSM-025 | 补安全输出配置准入、越界与故障切换的软件联测。电流和触点在台架测量。 |
| SWSR-DSM-030 | 按状态转换表核对允许操作、超时、故障及退出，补齐状态间联测。 |
| SWSR-DSM-045 | 核对芯片自检库、启动与周期接口的设计及验证证据。 |
| SWSR-DSM-046 | 分通道制造进展停滞，核对首次故障和安全处置。看门狗另按接口约束核对。 |
| SWSR-DSM-050 | 归集安全生命周期、V 模型和双向追溯审签记录。 |
| SWSR-DSM-052 | 归集编码规范检查、偏离项及对应补充验证。 |
| SWSR-DSM-054 | 关联 QAC、复杂度及代码审查处置记录。 |
| SWSR-DSM-055 | 归集软件、软硬件集成及回归的范围、覆盖和验收总表。 |
| SWSR-DSM-063 | 核对软件预留的接口，对照 HSR、FMEDA 及板级看门狗验证输入。 |
| SWSR-DSM-065 | 补四路安全继电器命令与反馈的软件联测。触点、消抖和确认期限使用台架。 |
| SWSR-DSM-071 | CPU2 测试限制在数据发布、请求校验和写入阻断。显示和上传由其它范围的证据引用。 |
| SWSR-DSM-082 | 以安全发布配置、链接映像、可达入口和工程配置对照验证。 |

- [41 条需求与 VectorCAST 原始结果索引](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-swsr-evidence-matrix-20261124-r1/requirement-case-inventory.json>) · [流监视规则集 3 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/monitor-wire-20261123-r1/native/rules3/full-report.html>)

## 2026-11-24 运行核状态转换与进展监督补充追溯

沿用现行源码已执行的 VectorCAST 聚合用例 RUNTIME_OWNER10_ORDER_ALL_GROUPS。其 73 项原生比较全部通过，依次记录 34 组原断言的访问和汇总结果，未记录自然失败或注入失败。已核对真实运行核链接输入、现行源码和原始 XML，选出六组可追溯的局部观察。

| 需求 | 已执行的具体观察 | 待补证据 |
| --- | --- | --- |
| SWSR-DSM-030 | 安全进入后开始搜索，达到稳定并更新跟踪结果。移动中取消按停运动、停传感器、确认恢复的顺序返回空闲。另验证超时进入故障锁定和状态与待执行动作配对。 | 按批准的状态转换表逐项核对允许操作和拒绝路径，联测生产入口、外设反馈和实际退出路径。 |
| SWSR-DSM-046 | 动作、样本及结果超时触发相应故障和 TRIP，重复样本不续期。 | 分别验证诊断、通信、测量、运动、结果和输出的进展监督完整链路及实物安全动作。 |

原生报告将六组归入同一用例，每组的具体断言可从索引跳转到原归档源位置。结合上一份 41 条索引，已有 29 条获得可定位的局部主机证据。需求充分性仍需逐条审签。

- [运行核两条需求及六组证据](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-state-requirement-trace-20261124-r1/swsr-030-046-runtime-trace.json>) · [VectorCAST 聚合用例](<../../../VectorCAST/reports/cpu2-batch18-20261109/conversion-retest-1011-20261124-r2/full-report.html#TestCase_1_RUNTIME_OWNER10_ORDER_ALL_GROUPS>)

## 2026-11-24 SWSR-DSM-082 发布映像测试入口核对

重新核对 CPU2 V1.50.4.0 的普通 Release 候选及工程 Debug 候选的 ELF、链接映射和编译清单。专用 SensorSafe 工程入口只出现在工程映像。普通 Release 的串口分派仍保留售后测试调用，其中模拟量测试可进入 AD5421 电流设置，电源测试可请求应急持久化。五条直接调用边由实际 ARM 指令确认，涉及上述路径的源码指纹与候选构建记录一致。普通 Release 另有定频输入显式转换未反映在该历史映像，工程映像另有一处探针头文件注释改变，均在指纹清单列明。

这些映像用于既有板级验证准备。SWSR-DSM-082 仍需绑定经批准的安全发布配置及最终映像，逐项排除入口、命令表、回调和函数指针上的测试可达路径。此次核对只读取构建产物和源码，未向硬件发送测试命令。

- [双配置映像、五条直接调用边及原始反汇编索引](<../../../outputs/cpu2-release-test-entry-readback-20261124-r1/swsr-082-image-entry-evidence.json>)

## 2026-11-24 历史原生报告中的五项局部关联

将原逐例追溯表中的 SWSR-DSM-020、025、045、065、071 接回结果索引。逐项核对既有运行凭据、原生报告、加载用例指纹及报告内通过状态。SWSR-DSM-055 的四个用例另登记为验证活动举证。数据按各自执行时的历史基线使用。

- SWSR-DSM-020 关联安全运行核的测量、持续跟踪和离开稳定区行为。普通路径隔离、时延、精度和跟随能力尚需对应证据。
- SWSR-DSM-025 关联 4/20/22 mA 数值、输出目标选择与继电器回差。整条准入链、机上量程和物理输出另行验证。
- SWSR-DSM-045 关联现有配置和安全数据完整性检查。自检库、周期、栈及 MPU 证据另行核对。
- SWSR-DSM-065 增加 68 条四路反馈软件观察，包括目标对应的 NC/NO 掩码、反馈缺失及不一致。GPIO、物理触点、消抖、确认期限与故障处置正在按各自接口追踪。
- SWSR-DSM-071 关联 CPU2 结果内容、一致快照及参数命令。用户指定的 CPU2 范围下继续核对安全运行写拒绝和异常发布，CPU3 显示与上传作为外部证据。

合并前两份索引后，41 条中有 34 条登记了可定位的局部主机证据。其余七条为 SWSR-DSM-011、050、052、054、055、063、082，分别按 CPU1 端点、开发过程与验证活动、看门狗及发布配置收集证据。全部需求仍按相应验收条件审签。

- [历史原生结果回查和 68 条触点反馈用例](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-swsr-historical-evidence-20261124-r1/historical-clause-evidence.json>)


## 2026-11-25 掉电监控状态不一致及重试上限逐例追溯

补入 SWSR-DSM-043、053、061 的四条 VectorCAST 局部证据，共 37 项比较。实际运行周期监控、紧急布防、新流程准入和延后恢复入口，核对状态不一致时保留的故障或禁止，以及重试饱和后进入恢复失败。所有用例使用独立主机装置注入私有状态，保留相应原生结果、命中分支和受控需求来源。板级触发、电源波形和整条安全响应待单独验证。

- [四条用例的逐项需求关系和原始报告定位](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-power-monitor-guards-20261124-r1/swsr-043-053-061-trace.json>)

## 2026-11-25 SWSR-DSM-063 看门狗实现与台架用例

CPU2 V1.50.4.0 普通 Release 和接口工程 Debug 两份候选映像均从启动入口进行片内 IWDG 初始化，TIM4 中断是两份映像中唯一直接调用片内刷新函数的入口。刷新条件为 RETTOBASE，未检查业务进展。按分频 32、重载 4095 和 LSI 典型值 32 kHz 计算，片内超时名义值为 4.096 s。它不能独立承担 2 s 故障总预算。前台停滞且 TIM4 仍满足条件时，当前片内刷新仍可能继续。

HSI-03 要求核对外部器件 WDI/PG4 和 RESET/NRST；现行 CubeMX 配置未分配 PG4。已登记六个待执行的板级场景，待确认装配版本、SWT/SRT、旁路状态，并同步测量刷新、复位和实际安全动作。此处登记实现与台架输入证据，VectorCAST 通过用例和已验收需求数量保持原统计。

- [双配置看门狗证据及六项台架用例](<../../../outputs/cpu2-swsr-063-watchdog-20261125-r1/看门狗验证记录.md>)


## 2026-11-25 SWSR-DSM-055 测试验收证据总表

对照受控需求和实施计划，将单元、真实软件集成、软硬件集成、回归、覆盖准则及审签逐项关联。复核了 717 条原生报告中的通过状态，其中 603 条同时读取原始 XML；113 份已关联自编 C 源码均与记录指纹相符。补充证据合并后，41 条中仍有 34 条具备可定位的局部主机行为证据。SWSR-DSM-055 的 4 条电机与编码器用例作为验证活动举证，验收状态待完成。

总表含 Modbus 与位置模型的双配置联测、P4 未执行记录、SWSR-DSM-063 台架输入、37 项行为变异检出和 39 项旧动态合同。规则集 3 发布边界的两条失败、全函数及变体覆盖、适用的 MC/DC、正式门禁和独立签署均保留在对应待办。

- [测试验收证据总表](<../../../outputs/cpu2-swsr-055-acceptance-20261125-r1/测试验收证据总表.md>) · [41 条需求机器可读对照](<../../../outputs/cpu2-swsr-055-acceptance-20261125-r1/swsr-055-acceptance.json>)


## 2026-11-25 SWSR-DSM-012、040 帧解析双配置覆盖补证

工程版复验保留原 0x03 示例的四条原生用例和 18 项比较。工程入口接受合法示例，并拒绝 CRC 异常和端点地址冲突；普通入口拒绝该工程版本。均可从原生报告和 XML 定位，工程专用入口的唯一语句在 12 条用例中命中。默认版与工程版帧单元各为 152/154 个 MC/DC 条件对，CRC32C 各为 5/5。本次为帧字段、版本和校验子条件提供软件证据，实际会话状态、数据新鲜度、可信结果撤销和目标板行为仍按各自链路验收。

- [工程版逐例定位、调用与条件对](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-engineering-frame-mcdc-20261125-r1/retry/coverage-readback.json>) · [默认版原生记录](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-sensor-frame-mcdc-20261125-r1/crc-boundaries/coverage-and-bounds.json>)


## 2026-11-25 SWSR-DSM-030、045 运行核会话状态补证

| 需求 | 可定位的 VectorCAST 局部证据 | 验收边界 |
| --- | --- | --- |
| SWSR-DSM-030 | `RTSESSION25_CONTROL_EXSTOP` 保持合法退出状态。 `RTSESSION25_EX_RESTORE_SENSOR_ON`、`RTSESSION25_F_ACKED_STILL_MOVING`、`RTSESSION25_TRACK_INVALIDATE_STILL_PUBLISHED` 分别验证停流、运动及结果撤销状态矛盾时，公开 Tick 进入故障锁定并发出唯一 TRIP。 | 实际命令入口、资源交回、真实回执和执行机构反馈需与批准状态表逐项联测。 |
| SWSR-DSM-045 | `RTSESSION25_SEARCH_FUTURE_RESULT_START`、`RTSESSION25_UNSET_TIME_RESULT_DEADLINE_MS` 验证现有运行数据完整性检查能拒绝 CRC 已重算但时间字段仍矛盾的对象，并保留原输入。 | 对应现有安全数据完整性子句。程序存储器、RAM、栈自检与 MPU 仍按 HSR、FMEDA 及目标板证据验收。 |

本批 60 条合计 6,240 项比较，均有原始 XML 和逐例字段。局部证据补强原有两条需求的追溯，完整需求和签署状态待责任人验收。

- [需求原文与既有试验索引](<CPU2软件安全需求逐例测试证据追溯.md>) · [逐例原始结果与源码身份](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-session-invariants-20261125-r1/session-invariants-readback.json>)


## 2026-11-25 SWSR-DSM-046 结果进展监督的期限补证

`RTBOUNDARY25_RESULT_LAST_REPRESENTABLE` 验证结果撤销成功后，在绝对期限仍可表示时启动新一轮搜索。 `RTBOUNDARY25_RESULT_RESERVED_ENDPOINT` 与 `RTBOUNDARY25_RESULT_FIRST_OVERFLOW` 验证无法建立合法结果期限时锁定故障并发出 TRIP。 `RTBOUNDARY25_CANCEL_AT_OVERFLOW_DOES_NOT_RESTART` 验证确认取消后收到撤销回执只推进传感器停流，且不建立搜索期限。四例的结果可逐项定位至原始比较。

上述用例补强结果进展监督和运行核故障处理的局部主机证据。诊断、通信、测量、运动和输出的完整监督链，以及目标板时序和实际安全动作，仍按对应阶段实测和审签。

- [需求原文及现有追溯](<CPU2软件安全需求逐例测试证据追溯.md>) · [逐例原始结果与覆盖](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-deadline-boundaries-20261125-r1/deadline-boundaries-readback.json>)


## 2026-11-25 SWSR-DSM-022、042 位置与运动来源投影补证

| 需求 | 可定位的 VectorCAST 局部证据 | 验收边界 |
| --- | --- | --- |
| SWSR-DSM-022 | `SNAPPOS25_SOURCE_MISMATCH`、`SNAPPOS25_GENERATION_TORN`、`SNAPPOS25_AT_EXPIRATION` 核对拒绝不可信位置并清空输出。 `SNAPPOS25_ONE_MS_BEFORE_EXPIRY` 为有效边界对照。 | 还需核对实际设备当前会话的来源签发、复合输入消费、SPI 限时及故障传播。 |
| SWSR-DSM-042 | `SNAPMOTION25_ACCEPTED_TAG_MISMATCH`、`SNAPMOTION25_APPLIED_TAG_MISMATCH`、`SNAPMOTION25_STOPPED_WITH_SPEED` 拒绝矛盾运动事实并清空输出。 `SNAPMOTION25_STOPPED_ZERO_SPEED` 为合法停止事实对照。 | 需以实际命令、限位与运动反馈验证诊断动作，以及停机后是否按要求撤销位置和结果。 |

本批证据使用受控冻结副本，补强来源投影及拒绝处理的子条件。完整需求与签署状态仍待责任人核对。

- [需求原文及既有追溯](<CPU2软件安全需求逐例测试证据追溯.md>) · [逐例原始结果与产品调用](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-position-motion-projection-20261125-r1/position-motion-readback.json>)



## 2026-11-25 定频、会话配置与运动保护逐例追溯

本节从六份 VectorCAST 执行记录选取 25 条可直接定位的用例。已按记录校对执行结果、原生 XML 指纹及每例实际匹配数。复验批次含重复用例，数量按各自执行记录查阅。

| 需求与局部子条件 | VectorCAST 用例及观察 | 仍需验收的范围 |
| --- | --- | --- |
| SWSR-DSM-020、030 的定频算法与动作转换 | `FIXED_CANONICAL_CONTROL` 验证合法转换，`FIXED_SAME_DIRECTION_CONTINUES` 核对继续同向运动及输出速度，`FIXED_STATE_FULL_STABLE` 接受稳定状态与有效结果一致的转换。 [逐例结果](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fixed-frequency-mcdc-20261125-r1/canonical-readback.json>) | 系统状态及动作权限、1 s 响应、跟随能力和整机精度仍需分别验证。 |
| SWSR-DSM-022 的可信输入消费期限。关联 SWSR-DSM-040 的下游消费边界 | `FIX_INPUT_DEADLINE_ORDINARY_CONTROL`、`FIX_INPUT_DEADLINE_LAST_VALID` 验证有效窗口内投影。 `FIX_INPUT_DEADLINE_FINAL_TICK_BEFORE` 与 `FIX_INPUT_DEADLINE_FINAL_TICK_EQUAL` 在最大有效截止值前一时刻和截止时刻给出相反结果。 `FIX_INPUT_DEADLINE_RESERVED` 验证保留值被拒绝。拒绝时输出清零，所有场景保留源快照和上下文。 [逐例结果](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fixed-input-mcdc-20261125-r1/deadline-readback.json>) | 使用调用方提供的消费期限。运行帧独立超时、整帧拒绝、可信快照撤销及实际时钟继续按通信与系统试验验收。 |
| SWSR-DSM-022、042 的运动距离与余量辅助判定 | `LEG_PROTECTION_DISTANCEFEEDSCLEARANCE` 核对保护距离进入双向余量计算，`LEG_PROTECTION_CLEARANCESTRICTBOUNDARY` 核对相等时不置位。 `BOUNDARY_DISTANCE_FINAL_CEILING_OVERFLOW`、`BOUNDARY_DISTANCE_PARTIAL_SUM_OVERFLOW` 复验两个全宽溢出出口。 [逐例结果](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-motion-protection-mcdc-20261125-r1/motion-protection-readback.json>) | 实际限位、位置来源、失步、驱动超时、停止确认以及旧位置和结果撤销仍需联测。 |
| SWSR-DSM-045 的会话配置与参数完整性 | `SESS_BOUNDARY_RESERVED_GENERATION` 拒绝保留代次，`SESS_BOUNDARY_LAST_VALID_GENERATION` 接受最大有效代次。 `SESS_BOUNDARY_PERSISTED_CRC` 在普通代次一致时拒绝持久化 CRC 不匹配并清空输出。 `SESS_BOUNDARY_VALID_TIMING_OTHER_CONFIG` 在时序对象本身有效时拒绝其与会话配置 CRC 错配。 [逐例结果](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-session-config-boundaries-20261125-r1/session-config-boundaries-readback.json>) | 程序存储器、RAM、栈自检与 MPU 继续按 HSR、FMEDA 及目标板阶段验收。 |
| SWSR-DSM-045、053 的配置投影完整性与防御式输出 | `FIX_CONFIG_WRAPPER_VALID` 验证六个字段完整发布。 `FIX_CONFIG_WRAPPER_BAD_CRC` 和 `FIX_CONFIG_WRAPPER_NULL_SOURCE` 验证拒绝并清零。 `FIX_CONFIG_WRAPPER_NULL_OUTPUT` 验证空输出拒绝并保留源。 [逐例结果](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fixed-config-mcdc-20261125-r1/fixed-config-readback.json>) | 参数冻结、会话发布和故障动作按各自集成路径验收。 |
| SWSR-DSM-053 的定频拒绝路径 | `FIXED_CANONICAL_CONTROL_REQUESTED_SPEED_X100`、`FIXED_CANONICAL_NEXT_STATE_RESULT_VALID` 拒绝单个输出字段被改动。 `FIXED_STATE_FULL_STABLE_INVALID_RESULT`、`FIXED_CONFIG_ZERO_DEADBAND` 拒绝不一致状态与无效配置。 `FIXED_PRIVATE_SPEED_NULL_OUTPUT` 直调验证空输出被拒绝且六个配置字段保持。 [公开入口逐例结果](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fixed-frequency-mcdc-20261125-r1/canonical-readback.json>) · [空输出逐例结果](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fixed-frequency-mcdc-20261125-r1/guard-readback.json>) | 从算法拒绝到系统规定的故障动作，按实际调用链、资源和执行机构反馈验收。 |

本节补充软件局部证据。整条需求验收、覆盖缺口处置与 SIL 签审继续按实施计划进行。[需求原文及既有追溯](<CPU2软件安全需求逐例测试证据追溯.md>) · [CPU2 测试执行与证据台账](<CPU2测试执行与证据台账.md>)


## 2026-11-25 SWSR-DSM-040、045、053 时序合约与约束追溯

从两份 VectorCAST 原生记录核对 10 条用例、352 项实际比较。以下按时序合约构造、快照有效性、身份包络和消费约束顺序追溯。每条用例可在相应逐例记录中定位原始 XML、指纹和比较数量。

| 软件安全需求的局部子条件 | 已核对的用例与实际结果 |
| --- | --- |
| SWSR-DSM-040 的 Profile 时序输入和报告间隔 | `BUILD_TIMING_DISTINCT_LE_BYTES` 核对各时序字段及规范化字节顺序。 `VALIDITY_TIMING_MIN_EQUALS_REPORT`、`VALIDITY_TIMING_MAX_EQUALS_REPORT` 验证最小或最大报告间隔与报告周期相等时，仍接受满足其余条件的快照。 |
| SWSR-DSM-040 的合约身份与准入 | `BUILD_WRONG_KEY_PROFILE_VERSION` 拒绝错误版本。 `BUILD_REAL_LEVEL_WATER_REGISTRY_REMAINS_CLOSED` 对照实际注册表的界位与水位条目，验证当前配置下仍不准入安全时序构造。正向合约用例使用主机合成身份。 |
| SWSR-DSM-045 的安全数据完整性，SWSR-DSM-053 的异常输入拒绝 | `BUILD_PROFILE_CRC_CORRUPTED` 拒绝合约 CRC 错误。 `CORRUPT_CONTENT_CRC32C_INVERSE` 拒绝快照封印反码错误。 `RESEALED_BAD_KEY_PROFILE_VERSION` 在快照重新封印后仍拒绝错误版本。 |
| SWSR-DSM-040、053 的身份绑定和时序约束 | `TIMING06_ORDER_ALL_GROUPS` 覆盖时序包络身份不一致和内容损坏的拒绝。 `TIMING07_ORDER_ALL_GROUPS` 覆盖最大数据年龄、报告间隔及三类封印正确但约束值非法的拒绝。实际映像中，约束构造调用包络身份校验，包络构造调用时序快照校验。 |

解析时序快照在其专用环境中达到 37/37 个 MC/DC 条件，身份包络和时序约束在第 6、7 项合同环境中分别达到 24/24 和 18/18。计数以各自环境为准。首错控制的 11 条用例继续用于旧测试驱动控制路径的迁移证据。

运行帧独立超时、整帧拒绝、可信快照撤销和实际时钟仍需通信及目标板证据。SWSR-DSM-045 的自检库、RAM、栈与 MPU 以及 SWSR-DSM-053 的整链故障动作继续按各自验收条件跟踪。

- [解析时序快照逐例记录](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-timing-snapshot-mcdc-20261125-r1/timing-snapshot-readback.json>) · [包络与约束联测逐例记录](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-resolved-timing-mcdc-20261125-r1/timing-mcdc-readback.json>) · [旧程序条件追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/timing-case-trace-20261123-r1/case-trace.json>) · [需求原文](<CPU2软件安全需求逐例测试证据追溯.md>)


## 2026-11-25 SWSR-DSM-021、051 资源台账逐例追溯

将原 N15 的资源状态子条件对照当前 MC/DC 基线、七项原故障复验和第 26 项旧程序迁移记录。正常基线为 57 条、5,404 项通过。下表选取其中 4 条、3,456 项比较作为需求定位入口。

| 需求的局部子条件 | 用例与检查范围 | 比较数 |
| --- | --- | ---: |
| SWSR-DSM-021 的资源状态变更 | `VCASTLEDGER_ALLRESOURCELIFECYCLES` 验证候选台账的获取、持有和归还阶段及相关掩码。 | 2,862 |
| SWSR-DSM-021 的拒绝与清理 | `VCASTLEDGER_REJECTIONPRESERVESSTATE` 核对非法请求拒绝及状态保持，`VCASTLEDGER_UNKNOWNCLEANUP` 核对未知状态下的清理义务。 | 244 |
| SWSR-DSM-051 的 UART6 角色隔离 | `VCASTLEDGER_UART6ROLES` 核对候选台账的 UART6 角色互斥与转换。 | 350 |

七项独立复验均在对应原断言观察到预期失配。每项执行原 57 条、5,404 项，合计 399 次用例执行、37,828 项比较。以下 429 项失配是故障检出证据，计为七种故障。

| 原故障项 | 原判据定位用例 | 预期失配数 |
| --- | --- | ---: |
| 1 陈旧代次事实被接受 | `VCASTLEDGER_REJECTIONPRESERVESSTATE` | 10 |
| 2 开始获取时漏设清理义务 | `LEG_LEDGER_PHASE_0_FACT_1` | 266 |
| 3 开始归还时提前清除已持有位 | `LEG_LEDGER_PHASE_2_FACT_3` | 129 |
| 4 UART6 转换遗漏目标角色 | `VCASTLEDGER_UART6ROLES` | 15 |
| 5 收容查询接受不匹配操作代次 | `VCASTLEDGER_INIT` | 3 |
| 6 收容查询接受不匹配台账代次 | `VCASTLEDGER_INIT` | 4 |
| 7 收容查询错误拒绝最大代次 | `VCASTLEDGER_INIT` | 2 |

原故障第 2、3 项的原判据范围为标量输出。第 26 项旧程序迁移另以一个目标进程顺序执行正常路径，观察到 1,291 次判据，并用八个故障位置验证首错退出码。该记录用于原程序行为对应关系，正式门禁替代仍待批准。

现有证据适用于候选资源状态机的值与转换。SWSR-DSM-021 的公开入口、命令邮箱→电机→UART6 实际获取顺序及资源归还，以及 SWSR-DSM-051 的完整调用范围、生产权限与并发非干扰，仍需系统集成和目标板验证。资源台账 MC/DC 为 84/90，剩余六个条件的源码约束待独立复核。

- [正常基线逐例与覆盖回读](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-resource-ledger-mcdc-20261125-r1/resource-ledger-readback.json>) · [七项故障实际独立资格](<../../../VectorCAST/reports/cpu2-batch18-20261109/ledger-seven-protected-independent-summary-r1/summary.json>) · [第 26 项原程序与实际退出记录](<../../../VectorCAST/reports/cpu2-batch18-20261109/ct26-process-exits-20261123-r1/resource-ledger-legacy-source-and-runtime-index.json>) · [需求原文与原 N15 关联](<CPU2软件安全需求逐例测试证据追溯.md>)


## 2026-11-25 FRAM 地址、传输故障与最终保存逐例追溯

以下 37 条用例共新增 888 项比较。最后一次 VectorCAST 合并运行包含既有 25 条，共 62 条、16,528 项比较全部通过。表中前缀与组合规则指向对应证据中的完整用例名。每批回读逐项确认了实测值和保留的前序结果。

| VectorCAST 用例 | 需求 | 用例数/比较数 | 已验证子条件 |
| --- | --- | ---: | --- |
| `PFG_OWNER_ENCODER_EMERGENCY`、`PFG_OWNER_SENSOR_IDENTITY` | SWSR-DSM-044 | 2/36 | 专用地址允许本用途取票，跨界及无关地址拒绝 |
| `PFG_OWNER_BOOT_INCARNATION`、`PFG_OWNER_BOOT_MARKER` | SWSR-DSM-044、REQ-BOOT-001 | 2/36 | 分别校验启动代次、启动标记的 A/B 地址隔离 |
| `PFG_OWNER_RESTORE_JOURNAL` | SWSR-DSM-044、REQ-JOURNAL-001 | 1/18 | 日志 A/B 范围边界及跨区拒绝 |
| `PFG_DEVICE_SPAN_AND_ARGUMENTS` | SWSR-DSM-044 | 1/28 | 芯片末地址、零长度、地址回绕及无效所有者拒绝 |
| `PFG_READ_ONLY_TICKET_AND_SUBRANGE`、`PFG_ACTIVE_AND_RETIRED_TICKETS` | SWSR-DSM-044 | 2/42 | 读票不能写，子范围、正在使用与已归还票据约束 |
| `PFS_READ_{COMMAND,ADDRESS,DATA}_{ERROR,BUSY,TIMEOUT}` | SWSR-DSM-044 | 9/243 | 三阶段错误分类、片选释放、未更新接收缓存以及再次读取成功 |
| `PFS_WRITE_{ENABLE,COMMAND,ADDRESS,DATA}_{ERROR,BUSY,TIMEOUT}` | SWSR-DSM-044 | 12/324 | 四阶段错误分类、片选释放、模拟存储保持以及再次写入成功 |
| `PFF_{READ,WRITE}_PERMISSION_{INVALID,BUSY}` | SWSR-DSM-044 | 4/88 | 授权无效或忙时拒绝访问，恢复授权后可重试 |
| `PFF_{READ,WRITE}_PERMISSION_STATE_ERROR` | SWSR-DSM-044 | 2/32 | 状态错误后锁闭，普通读取和下一次最终参数访问仍拒绝 |
| `PFF_ARGUMENTS_AND_FINAL_RANGE`、`PFF_DRAIN_OLD_ORDINARY_WRITER` | SWSR-DSM-044 | 2/41 | 参数地址上界、旧写归还、新普通写禁止以及授权的最终写入 |

SPI 和芯片存储使用主机模型，PFF 用例的输出授权由测试接口提供。REQ-BOOT-001 与 REQ-JOURNAL-001 在本表登记的是地址隔离子条件。真正的写后读回、部分写入和掉电恢复继续按目标板验收。

- [地址和票据逐例回读](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-range-ticket-20261125-r1/readback.json>) · [SPI 故障逐例回读](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-spi-cleanup-20261125-r1/readback.json>) · [最终保存逐例回读](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-final-save-20261125-r1/readback.json>) · [62 条原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-final-save-20261125-r1/native/full-report.html>)


## 2026-11-25 SWSR-DSM-044 最终保存、A/B 有效槽及交接缺口追溯

| VectorCAST 用例 | 用例数/比较数 | 实际验证 |
| --- | ---: | --- |
| `PFR_OPEN_GATE_AND_READBACK`、`PFR_FORGED_TICKET_AND_READBACK`、`PFR_ACTIVE_OUTPUT_AND_READBACK`、`PFR_ACTIVE_MAIN_AND_READBACK` | 4/105 | 真实授权、仲裁和 SPI 驱动同一映像运行。关门、票据和资源前置条件满足后，写入并读回；归还票据后拒绝再次写入。芯片由主机模拟 |
| `SPTEAR25_{A,B}_SURVIVES_{ERROR,SHORT_SUCCESS}_IN_{B,A}`，以 A/B 互为源槽及目标槽 | 4/60 | 目标槽短写后最多重试三次，保留旧的唯一有效槽，从该槽装载并修复 |
| `SPTEAR25_NEW_A_SURVIVES_SHORT_SUCCESS_IN_OLD_B`、`SPTEAR25_NEW_B_SURVIVES_ERROR_IN_OLD_A`、`SPTEAR25_BOTH_WRITES_READ_BACK` | 3/45 | 新槽写后验证通过后才尝试更新原槽。原槽短写时装载新槽。正常对照写入并读回两槽 |
| `SPDRAIN25_INVALID_TICKET`、`SPDRAIN25_AUTHORIZATION_BUSY`、`SPDRAIN25_EMERGENCY_FRAM_RESERVED` | 3/36 | 真实参数排空入口拒绝空票，授权忙和应急保留则返回等待，均未读取或写入存储 |
| `SPDRAIN25_AUTHORIZED_ORDINARY_FRAM_{CLOSED,OPEN}` | 2/24 | 持保存票时仍走普通 FRAM 写。模拟普通写已关闭时返回未完成，保留原数据及保存请求。开放对照两槽写入并读回，推进保存代次 |

上表共 16 条、270 项比较，均符合各自预期。CPU2 Debug、Release 和工程版的现行源码分别重新编译三个 Cortex‑M4 对象，核对各配置的实际调用和重定位。`DeviceParams_ProcessFinalDrain` 进入公共保存流程后引用 `FRAM_Write`，底层对象转到 `SafetyFram_WriteOrdinary`。专用最终参数接口在仲裁对象中存在，参数对象没有引用该接口。证据含编译配置、工具、依赖指纹及相关反汇编。

该证据将现行普通写关闭后的未完成结果追溯到 SWSR-DSM-044 的最终交接子条件。按照架构记录，专用端口接线、完整交接链和目标板物理掉电恢复仍待关闭。

- [真实授权和驱动联测](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-real-save-chain-20261125-r1/readback.json>) · [A/B 短写回读](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-param-ab-partial-write-20261125-r1/readback.json>) · [排空入口回读](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-param-final-drain-20261125-r1/readback.json>) · [三种 ARM 配置调用证据](<../../../outputs/cpu2-param-drain-arm-trace-20261125-r1/arm-call-trace.json>) · [原架构 Q06](<../02_软件架构/界位安全测量需求与实施方案.md>)


### FRAM 归还故障的历史分支证据回读

针对 SWSR-DSM-044，从独立复核过的 B07 原始归档读取 7 条选定用例和 62 项比较。归档、用例及原生结果指纹相符，FRAM 仲裁源码与当前版本逐字节相同。覆盖数据库将以下命中定位到两个 `ended == SAFETY_FRAM_OK` 决策。

| 现行源码条件 | 故障用例 | 正常归还对照 |
| --- | --- | --- |
| 第 463 行普通访问归还 | `B07_FRAM_RAW_END_FAILURE_OVERRIDES_IO_0`、`B07_FRAM_RAW_END_FAILURE_OVERRIDES_IO_5` | `B07_FRAM_RAW_FAILURE_0_0`、`B07_FRAM_RAW_FAILURE_0_5` |
| 第 493 行最终参数归还 | `B07_GAP_FINAL_IO_END_FAILURE_REAL_CHAIN` | `B07_INTEGRATION_FINAL_SAVE_REAL_0`、`B07_INTEGRATION_FINAL_SAVE_REAL_1` |

两个条件的真假结果均有历史 VectorCAST 实测。B07 使用真实 FRAM 仲裁和输出权限模块，故障注入在模拟底层 I/O 边界执行。这些结果用作已验证的软件故障拒绝证据。最新独立 MC/DC 环境仍登记 122/125，原分母及缺口原样保留。第 183 行的非最终参数身份携带非空许可，在现有三个调用点均不会传入，源码论证仍待独立复核。

- [历史原生分支、逐例归还值及源码对照](<../../../outputs/cpu2-fram-return-branch-trace-20261125-r1/reconciliation.json>) · [98 条现行 MC/DC 报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-retirement-20261125-r1/native/full-report.html>)


## 2026-11-25 CPU2 输出访问余下五个条件的 Cortex-M4 复核

B07 输出访问现行 MC/DC 为 165/170。剩余五项集中在第 257、282、318、352、370 行对 `activity_phase == FAULT` 的第二次判断。现行源码与 B07 运行输入指纹一致。用 CPU2 Debug、Release、工程版的现行构建参数重新编译 7 个 Cortex-M4 对象，复核每一处条件的指令以及调用者。

三种配置均先校验状态，随后分开读取输出相位和活动相位。第一次读到输出相位为故障会跳过第二次判断。两次读取之间没有在函数内部屏蔽中断。故障锁闭在目标代码中分开写入两个相位。若状态校验后到两次读取结束期间保持稳定，原独立复核的条件不可达推导成立。若调用期间允许其他任务或中断更新状态，即使更新完整写入两个故障相位，读取仍可能在更新前后分别取得两个样本。

三种配置的 `PartDiagnostics_HandleCommand` 均调用普通准入检查，函数内没有屏蔽中断指令。工程版的 `Bench_Authority`、`Bench_ReadIdentity`、`Bench_WriteIdentity`、`Bench_FlowObserve` 也均在本函数未屏蔽中断的情况下调用活动检查。证据确认这些调用和指令顺序。实际调用上下文、允许的抢占者、瞬态注入和目标板复验继续按 SWSR-DSM-048 追踪。其他已审到的持锁调用继续沿用稳定状态前提。五项保留在覆盖分母，独立复核无条件不可达的前提现仍不足。

- [现行 MC/DC 逐例与五个条件](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-fram-b07-mcdc-20261125-r1/readback.json>) · [原独立源码与调用保护复核](<../../../VectorCAST/reports/cpu2-batch18-20261109/b07-five-branch-conditional-static-review/B07五项覆盖缺口独立静态说明.md>) · [三种现行 ARM 配置的指令和输入指纹](<../../../outputs/cpu2-output-access-interleave-20261125-r1/arm-interleave-evidence.json>)

## 2026-11-25 SWSR-DSM-012、041 的工程流独立发布时限复验

按已批准提案在 CPU2 V6.32 工程流路径增加独立发布期限。普通帧及诊断帧均在末字节至发布达到 10 ms 时拒绝。VectorCAST 原 24 条及 480 项预期逐条保留，新增 5 条，合计 29/29 条、580/580 项通过。业务路径在 9 ms 发布一次样本，在 10 ms 发出一次故障和一次停机请求，不交付新样本，已有快照失效。另核对时钟早于末字节时仍按原错误处理。

本批提供帧接收至发布、结果失效和故障请求的软件证据。完整数据新鲜度及实物安全动作待目标链路验证。

- [修正后原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-publication-fix-20261125-r1/native/full-report.html>) · [逐例回读](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-publication-fix-20261125-r1/readback.json>) · [CPU2 工程版编译链接](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-publication-fix-20261125-r1/arm-build/invocation.json>) · [首轮失败报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/monitor-flow-lag-20261124-r1/native/full-report.html>)

## 2026-11-25 SWSR-DSM-023 结果撤销票据及所有者身份补证

基础控制用例分别验证格式正确的撤销票据与合法身份可通过判定。单字段对照逐项验证非撤销动作、非空运动或结果载荷、非空故障及输入证据字段被拒绝，所有者启动、会话、时域及配置代次为零或全 1 时被拒绝，保留字段非零时被拒绝。两处辅助函数新增 9 个和 8 个 MC/DC 条件对，原结果撤销联测继续通过。正式发布入口、真实并发及目标板验证仍待对应阶段验收。

- [原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-invalidate-basis-20261125-r1/resume-r2/full-report.html>) · [逐例与产品覆盖回读](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-invalidate-basis-20261125-r1/readback.json>) · [基本路径生成记录](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-invalidate-basis-20261125-r1/generation.json>) · [输入与预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-invalidate-basis-20261125-r1/plan.json>)

## 2026-11-25 SWSR-DSM-032 的 UART6 交接资格与取时追溯

采用 2026-11-24 已执行的工程配置结果补充 SWSR-DSM-032 的局部软件证据。五条用例直接调用 UART6 准备、工程接管及接收中断入口，核对启动前的资格与取时条件，以及接管后失去原资格或时间倒退时的锁闭和收尾义务。五条各检查 18 项，均通过。

| VectorCAST 用例 | 已核实的子条件 |
| --- | --- |
| `UART6_CONTEXT_SEPARATE_CONTEXTS_ACTIVATE_AND_RECEIVE` | 时钟与资格回调收到各自对象。接收中断按 1007 ms 入队一个字节并重新挂接接收，原中断屏蔽状态恢复 |
| `UART6_CONTEXT_AUTHORITY_CONTEXT_REFUSES_ACTIVATION` | 资格回调拒绝接管，返回忙，取时和挂接接收调用均为零 |
| `UART6_CONTEXT_NULL_CLOCK_CONTEXT_FAILS_TIME_CAPTURE` | 测试时钟回调拒绝空上下文，接管被拒绝，接收仍未挂接 |
| `UART6_CONTEXT_AUTHORITY_CONTEXT_CHANGES_GENERATION` | 已接管后资格代次变化导致接收故障锁存，保留接管后的收尾义务，未入队、未重新挂接 |
| `UART6_CONTEXT_CLOCK_CONTEXT_RETURNS_EARLIER_TIME` | 中断取时倒退触发故障锁存，本次故障时间标记无效，保留收尾义务，未入队、未重新挂接 |

这五条属于原 37 条、574 项比较的一部分。HAL、时钟及中断上下文由主机装置提供。完整取消分类、失效后的安全退出及普通测量恢复，需要集成或目标板证据继续支撑。

- [原生完整报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-context-20261124-r1/resume/full-report.html>) · [五条用例的原始比较与链接入口](<../../../VectorCAST/reports/cpu2-batch18-20261109/uart6-context-20261124-r1/readback.json>)

2026-11-25 在强类型回调候选下原样复跑上述五条及同组回归，共 37 条、574 项比较，逐例实测与预期均和原版一致。维持 SWSR-DSM-032 的局部软件证据范围。[候选原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-typed-native-20261125-r1/attempt-r2/execution-r1/full-report.html>) · [原生 XML 逐例对照](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-typed-native-20261125-r1/attempt-r2/execution-r1/result-summary.json>)

## 2026-11-25 SWSR-DSM-044 最终参数排空至真实 FRAM 的同映像对照

| VectorCAST 用例 | 原生比较 | 实测观察 |
| --- | ---: | --- |
| `SPREAL_DRAIN_OUTPUT_OPEN` | 16 | 已取得原保存票，输出门仍开。排空拒绝，无数据读写，保留待处理请求。 |
| `SPREAL_DRAIN_FRAM_OPEN` | 16 | 授权且普通 FRAM 可写，完成两槽写入及读回，两槽为 202，代次推进到 6。 |
| `SPREAL_DRAIN_FRAM_CLOSED` | 16 | 普通 FRAM 写已关闭，实际读两槽、写入零次，排空未完成。两槽均为 101，代次保持 5。 |
| `SPREAL_DRAIN_EMERGENCY_RESERVED` | 16 | FRAM 紧急保留返回等待，无数据读写。 |
| `SPREAL_DRAIN_FORGED_TICKET` | 16 | 不匹配的保存票遭拒绝，无数据读写。 |
| `SPREAL_DRAIN_CLOSED_SPECIAL_CONTROL` | 16 | 先复现公开排空未完成，再以同一有效原票从专用接口写入并逐字节读回。 |

本组在同一主机映像中执行现行参数、授权、仲裁和 SPI 驱动。需求的最终交接链仍待专用接口接线及实机验证。

- [VectorCAST 完整报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-param-drain-fram-linked-20261125-r1/native-r5/full-report.html>) · [逐例结果、输入及同一映像调用证据](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-param-drain-fram-linked-20261125-r1/readback.json>)

## 2026-11-25 SWSR-DSM-044 最终保存公开入口的取票与归还

| VectorCAST 用例 | 原生比较 | 实测观察 |
| --- | ---: | --- |
| `SP_DRAIN_LIFECYCLE_UNARMED` | 19 | 活动门未关闭，拒绝取票，处理和归还均拒绝，无 SPI 数据访问。 |
| `SP_DRAIN_LIFECYCLE_WRITER_RELEASES` | 19 | 原写者在途时忙。通过正确接口归还原写者的票后取得保存票，重复申请忙。随后两槽写入并读回。 |
| `SP_DRAIN_LIFECYCLE_PERSIST_THEN_END` | 19 | 两槽保存成功，代次推进，归还后重复处理和重复归还均拒绝。 |
| `SP_DRAIN_LIFECYCLE_END_BEFORE_PROCESS` | 19 | 先归还再处理，旧票拒绝，无 SPI 数据访问。 |
| `SP_DRAIN_LIFECYCLE_FRAM_CLOSED_AND_END` | 19 | 关闭普通写后排空未完成，原票正常归还；旧票继续拒绝，原数据与待保存请求保留。 |

五套现有 ARM 链接输出都未纳入三个排空入口和两个专用 FRAM 读写入口。工程版已链接两门关闭流程。主机用例验证当前接口合同，实际交接和掉电恢复仍需对应映像及台架证据。

- [VectorCAST 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-final-drain-lifecycle-20261125-r1/native/full-report.html>) · [逐项比较和实际调用](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-final-drain-lifecycle-20261125-r1/readback.json>) · [五套 ARM 链接证据](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-final-drain-lifecycle-20261125-r1/arm-linkage.json>)

## 2026-11-25 SWSR-DSM-024、053 结果撤销返回状态逐例追溯

| 需求子条件 | VectorCAST 用例 | 实测 |
| --- | --- | --- |
| SWSR-DSM-024 候选失效处理、SWSR-DSM-053 防御式返回 | `RINV_MAP_COMPLETION_*` 7 条，每条 1 项 | 空参数、状态无效、坏票、不匹配票分别映射到独立的撤销故障码。事实无效和重试代次耗尽均映射为事实无效。另直接调用仅供失败路由使用的内部映射，误传完成成功也返回事实无效。 |
| SWSR-DSM-024 候选故障结果、SWSR-DSM-053 防御式返回 | `RINV_MAP_OWNER_*` 10 条，每条 1 项 | 普通提交保持 0，故障锁闭提交保持 1。其余七个已定义的失败值各保留对应的失败原因，未定义值 9 映射为运行故障。 |

本批直接调用主机候选协调器的两个内部映射函数。原 47 条覆盖结果撤销和结果端口的回归继续通过。真实结果撤销、停机、报警和 2 秒总预算仍需系统联测及目标板取证。

- [17 条输入和预期映射](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-invalidate-mapping-20261125-r1/plan.json>) · [原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-invalidate-mapping-20261125-r1/full-report.html>) · [逐条实测与原始 XML 索引](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-invalidate-mapping-20261125-r1/readback.json>)

## 2026-11-25 SWSR-DSM-024、053 结果撤销身份及关门复核追溯

| 用例 | 原生比较 | 实测观察 |
| --- | ---: | --- |
| `RINV_GATES_ID_*` | 6 | 启动、会话、时域、配置代次和配置 CRC 全部一致时通过。各自单独改变时均拒绝。 |
| `RINV_GATES_NORMAL_*` | 4 | 仅成功码、普通关闭状态与有效封印并存时通过。分别拒绝错误结果码、错误状态及损坏封印。 |
| `RINV_GATES_FAULT_*` | 7 | 与状态配对且封印有效的 TRIP 和 TERMINAL 通过。拒绝错配、普通成功码及封印损坏。 |
| `RINV_GATES_CRC_*` | 6 | 三种关闭状态的有效封印各通过一次。每种状态的错误 CRC 即使与反码一致仍遭拒绝。 |

补充 SWSR-DSM-024 的候选关门结果判定及 SWSR-DSM-053 的错误输入拒绝。同映像期限故障回归观察到 TRIP 和 TERMINAL 两种关门结果。现场撤销、物理报警、停机动作及 2 秒总预算仍按系统与目标板计划验证。

- [用例、输入及预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-invalidate-gates-20261125-r1/plan.json>) · [原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-invalidate-gates-20261125-r1/full-report.html>) · [逐项结果与覆盖位置](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-invalidate-gates-20261125-r1/readback.json>)

## 2026-11-25 SWSR-DSM-044 FRAM 取锁后禁写交错逐例追溯

| VectorCAST 用例 | 原生比较 | 实测观察 |
| --- | ---: | --- |
| `FRAM_POSTLOCK_ORDINARY_INHIBITED` | 15 | 取锁成功后触发禁写，返回忙，SPI 和 GPIO 操作为零，写入位置保持原值。禁写持续期间重试仍拒绝，解除后正常写入。 |
| `FRAM_POSTLOCK_EMERGENCY_OWNER` | 18 | 取得紧急所有权并保持预约，取锁后触发普通禁写，紧急地址仍完成写入。归还紧急所有权后普通写继续被禁，解除后恢复。 |
| `FRAM_POSTLOCK_ORDINARY_CONTROL` | 8 | 不触发禁写时，同长度普通数据正常写入；片选和中断屏蔽状态正确恢复。 |

这三条用例在同一主机映像中调用真实的普通接口、FRAM 仲裁与驱动。禁写事件的时点由探针确定，硬件与目标板时序继续按计划取证。

- [测试输入及预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-postlock-20261125-r1/plan-r2.json>) · [VectorCAST 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-postlock-20261125-r1/native-r2/full-report.html>) · [逐例实测及覆盖位置](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-postlock-20261125-r1/readback.json>)

## 2026-11-25 SWSR-DSM-022、042、060 等待停机的诊断匹配

| VectorCAST 用例 | 比较项 | 软件实测 |
| --- | ---: | --- |
| `TMD_RAMPSTAT_FOREIGN_SNAPSHOT`、`TMD_POSITION_FOREIGN_SNAPSHOT` | 2 条、48 项 | 状态寄存器或位置读取失败后，保留通信故障，慢停请求先于直接故障上报。跳过另一条配置丢失快照。 |
| `TMD_DRIVER_FOREIGN_SNAPSHOT`、`TMD_POWER_FOREIGN_SNAPSHOT` | 2 条、48 项 | 驱动通信和驱动未就绪保留各自的错误码，要求慢停并进入上层故障处理，错码快照未随报上传。 |
| `TMD_COLLISION_FOREIGN_SNAPSHOT` | 1 条、24 项 | 仍按防撞故障报告和保留扭力诊断输出，拒绝关联不同错误码的 TMC 快照。 |

测试执行现行 TMC5130 软件，模拟 SPI、扭力输入、慢停接口和故障接收端。目标板的停稳时间、硬件 SPI 及完整故障处置由对应台架验证。

- [输入和预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-tmc-diagnostic-interleave-20261125-r1/plan-r5.json>) · [VectorCAST 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-tmc-diagnostic-interleave-20261125-r1/native-r6/full-report.html>) · [逐项结果和软件覆盖](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-tmc-diagnostic-interleave-20261125-r1/readback.json>)

## 2026-11-25 SWSR-DSM-022、042、060 扭力故障透传与 TMC5130 快照联测

| VectorCAST 用例 | 比较项 | 软件实测 |
| --- | ---: | --- |
| `TMW_FRESH_MATCH` | 27 | 碰撞检查透传配置丢失故障，驱动先请求慢停，再随同一故障码传递新诊断快照。 |
| `TMW_STALE_MATCH` | 27 | 碰撞检查透传同一故障码，快照序号未更新，故障回调没有收到旧快照。 |
| `TMW_FRESH_FOREIGN` | 27 | 碰撞检查透传驱动禁用故障，后续诊断属于配置丢失，故障回调没有收到错码快照。 |

三例在同一主机映像调用现行扭力检查与现行 TMC5130 等待逻辑。测试装置在指定时点经真实诊断接口发布快照，观察故障处理前的慢停调用。真实并发发布、停机延时及驱动硬件由台架证据确认。

- [输入和预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-tmc-weight-propagation-20261125-r1/plan.json>) · [VectorCAST 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-tmc-weight-propagation-20261125-r1/native-r2/full-report.html>) · [逐例结果、实际链接与覆盖](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-tmc-weight-propagation-20261125-r1/readback.json>)

## 2026-11-25 SWSR-DSM-044 FRAM 仲裁归还与权限边界逐例追溯

| VectorCAST 用例 | 比较项 | 软件实测 |
| --- | ---: | --- |
| `PFA_WRONG_CONTEXT_ON_ORDINARY_END` | 12 | 已完成 4 次模拟 SPI 调用，归还前改变执行上下文，公开普通写返回无效参数。账本转入故障，拒绝下一次普通写。恢复原上下文后可退休原票，返回状态故障。 |
| `PFA_FINAL_PERMISSION_BUSY_ON_END` | 14 | 最终参数写的第 3 次许可检查发生在归还处，使用原票并收到忙。公开入口返回忙，许可恢复后用同一票重试成功。 |
| `PFA_ORDINARY_OWNER_REFUSES_FINAL_PERMISSION` | 10 | 直接调用内部入口，普通所有者携带最终参数许可时返回无效参数，不发票，也不调用权限端或 SPI。去掉该许可后首次普通票仍为 1，可正常归还。 |

三个用例分别补齐 FRAM 仲裁第 463、493、183 行的 MC/DC。默认主机同环境为 125/125，无需调整原分母。SPI、执行上下文与外部许可通过装置模拟，两个公开入口使用真实仲裁与驱动。与已有 B07 真实权限模块联测配合追溯，实际板上时序及掉电保留由台架验证。

- [用例、输入及预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-arbiter-end-20261125-r1/plan.json>) · [VectorCAST 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-arbiter-end-20261125-r1/native-r4/full-report.html>) · [逐项比较与覆盖定位](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-arbiter-end-20261125-r1/readback.json>)

## 2026-11-25 SWSR-DSM-030、045 运行核内部防御检查逐例追溯

| 用例 | 比较项 | 软件实测 |
| --- | ---: | --- |
| `RTDEF_ISSUE_REFUSES_NONE`、`RTDEF_ISSUE_REFUSES_TRIP` | 10 | 普通动作分配拒绝两个保留类型。运行对象及动作输出逐字节保持，无新动作编号。 |
| `RTDEF_ISSUE_START_CONTROL` | 10 | 普通 START 获得下一个动作编号 22，待决动作、编号反码、起始时刻、截止时刻、超时和输出一致。 |
| `RTDEF_PENDING_NONTRIP_RESERVED_ID` | 3 | 普通动作携带最大编号时拒绝；同一设置下相邻合法编号通过。 |
| `RTDEF_LIFECYCLE_UNKNOWN_ENUM` | 3 | 未知状态拒绝且输入原值可回读；合法空闲状态通过。 |
| `RTDEF_FAULT_STATE_WITH_STOP_PURPOSE` | 3 | 锁定状态携带取消停机目的时拒绝；清除目的后，合法待决 TRIP 对照通过。 |

SWSR-DSM-030 关联运行状态和动作的一致性，SWSR-DSM-045 关联非法枚举和保留值的拒绝。本批直接调用默认版主机映像内的三个私有函数，公开路径原有入口约束及 C 代码保持。公开入口可达性、工程版对应检查、硬件和 SIL 验收按原计划取证。

- [用例输入与预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-defensive-20261125-r1/plan.json>) · [原生结果和覆盖定位](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-defensive-20261125-r1/readback.json>) · [公开路径约束清单](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-defensive-20261125-r1/remaining-review.json>)

## 2026-11-25 SWSR-DSM-030、045 运行核防御检查工程版复验

沿用上一节的六个用例标识及 29 项预期，对普通动作保留类型、待决最大编号、未知状态及故障锁定状态的清场约束逐项复跑。默认版与工程版的每项实测值及比较结果一致，两版分别保留原生 XML。工程版在原 461 条之外增加这六条，原 461 条的原始 XML 相同。工程专用的两条取消路径及既有状态用例继续在其工程版配置中执行。

本批完成 SWSR-DSM-030、045 的同组内部检查在两种主机配置下的追溯。目标板的实际回执、执行机构动作、内存故障响应和签审继续按各自的验收条件取证。

- [两版逐例 XML、编译配置和覆盖对照](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-defensive-eng-20261125-r1/two-configurations.json>) · [工程版原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-runtime-defensive-eng-20261125-r1/native/full-report.html>)

## 2026-11-25 SWSR-DSM-024、053 结果撤销封印差错逐例追溯

| VectorCAST 用例 | 比较项 | 软件实测 |
| --- | ---: | --- |
| `RINV_SEAL_FAULT_TRIP_CLOSED` | 13 | 真实关门产生有效 TRIP_CLOSED。复核前破坏局部封印，公开入口返回关门拒绝，待提交结果全零，原输入保留。取消注入后提交有效 TRIP_CLOSED。 |
| `RINV_SEAL_FAULT_TERMINAL_CLOSED` | 13 | 当前门代次达到最大普通值时，真实关门产生有效 TERMINAL_CLOSED。破坏局部封印后，同样拒绝提交且保留原输入。取消注入后提交有效 TERMINAL_CLOSED。 |

两个场景均采用待决结果撤销到达截止时刻的完成事实，让运行所有者实际产生故障锁定和 TRIP。覆盖数据把两条用例定位至 `SafetyResultInvalidateCandidate_Apply` 的关门复核拒绝方向。仅验证默认主机候选接口及模拟局部封印损坏；批准的目标板接入、设备实物响应与认证签署另行取证。

- [用例输入、探针与预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-invalidate-seal-fault-20261125-r1/plan.json>) · [原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-invalidate-seal-fault-20261125-r1/native/full-report.html>) · [原始比较与调用、覆盖定位](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-result-invalidate-seal-fault-20261125-r1/readback.json>)

## 2026-11-26 SSC1 工程流中断及显式重新武装

| 需求 | 经过主机验证的子条件 | VectorCAST 原生用例 |
| --- | --- | --- |
| SWSR-DSM-012、041 | 普通帧、填充帧跨轮询保持半帧，收齐才发布 | [SSC1_GAP_PLAIN_SPLIT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-gap-recovery-20261126-r1/native/full-report.html#TestCase_30_SSC1_GAP_PLAIN_SPLIT>)、[SSC1_GAP_PADDED_SPLIT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-gap-recovery-20261126-r1/native/full-report.html#TestCase_31_SSC1_GAP_PADDED_SPLIT>) |
| SWSR-DSM-012、024 | 半帧越过接收边界后报告故障并请求停机 | [SSC1_GAP_INCOMPLETE_AT_PLUS149](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-gap-recovery-20261126-r1/native/full-report.html#TestCase_32_SSC1_GAP_INCOMPLETE_AT_PLUS149>) |
| SWSR-DSM-024、041 | 旧快照到期失效，停止交付样本并请求停机 | [SSC1_GAP_SILENT_STREAM_AT_EXPIRY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-gap-recovery-20261126-r1/native/full-report.html#TestCase_33_SSC1_GAP_SILENT_STREAM_AT_EXPIRY>) |
| SWSR-DSM-012、041 | 显式新会话武装后只发布匹配会话的新鲜数据 | [SSC1_GAP_NEW_SESSION_AFTER_EXPIRY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-gap-recovery-20261126-r1/native/full-report.html#TestCase_34_SSC1_GAP_NEW_SESSION_AFTER_EXPIRY>)、[SSC1_GAP_OLD_SESSION_AFTER_EXPLICIT_REARM](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-gap-recovery-20261126-r1/native/full-report.html#TestCase_35_SSC1_GAP_OLD_SESSION_AFTER_EXPLICIT_REARM>) |

真实接收时序、设备会话协商与运动停止继续按目标板、台架验证。[逐项原始比较及覆盖](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-gap-recovery-20261126-r1/native/invocation.json>)

## 2026-11-26 SWSR-DSM-023 默认版快照复制一致性

| VectorCAST 用例 | 返回码 | 主机实测 |
| --- | ---: | --- |
| [`MON_COPY_STABLE`](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-monitor-default-copy-probes-20261126-r1/native/full-report.html#TestCase_123_MON_COPY_STABLE>) | 0 | 复查通过。返回采样计数 125，数据有效年龄为 7 毫秒。 |
| [`MON_COPY_GENERATION_TERMINAL`](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-monitor-default-copy-probes-20261126-r1/native/full-report.html#TestCase_124_MON_COPY_GENERATION_TERMINAL>) | 31 | 拒绝终止代次，撤销武装并清零输出。 |
| [`MON_COPY_GENERATION_CHANGED`](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-monitor-default-copy-probes-20261126-r1/native/full-report.html#TestCase_125_MON_COPY_GENERATION_CHANGED>) | 28 | 拒绝复制后代次变化，清零输出。 |
| [`MON_COPY_SLOT_CHANGED`](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-monitor-default-copy-probes-20261126-r1/native/full-report.html#TestCase_126_MON_COPY_SLOT_CHANGED>) | 28 | 拒绝复制后活动槽变化，清零输出。 |
| [`MON_COPY_VALID_CLEARED`](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-monitor-default-copy-probes-20261126-r1/native/full-report.html#TestCase_127_MON_COPY_VALID_CLEARED>) | 28 | 拒绝复制后有效位清除，清零输出。 |

五条用例在默认版流监视的探针副本中实际执行，共 55 项比较。四个新增 MC/DC 条件对对应复制后终止代次、普通代次、活动槽和有效位的复查。实际中断交错和目标编译器读取行为按目标板计划验证。

- [逐项原始比较与覆盖](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-monitor-default-copy-probes-20261126-r1/readback.json>) · [输入和预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-monitor-default-copy-probes-20261126-r1/native/plan.json>)

## 2026-11-26 SWSR-DSM-047 写入和提交的序号复查

| VectorCAST 用例 | 实测 |
| --- | --- |
| [`SEQ_POSTVALID_WRITE_CONTROL`](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-payload-harness-recovery-20261126-r1/native-r4/full-report.html#TestCase_229_SEQ_POSTVALID_WRITE_CONTROL>) | 形成序号 1 的待提交槽。 |
| [`SEQ_POSTVALID_WRITE_CORRUPTION`](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-payload-harness-recovery-20261126-r1/native-r4/full-report.html#TestCase_230_SEQ_POSTVALID_WRITE_CORRUPTION>) | 状态无效，下一槽全零，原输入保留。 |
| [`SEQ_POSTVALID_COMMIT_CONTROL`](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-payload-harness-recovery-20261126-r1/native-r4/full-report.html#TestCase_231_SEQ_POSTVALID_COMMIT_CONTROL>) | 形成序号 2 的已提交槽。 |
| [`SEQ_POSTVALID_COMMIT_CORRUPTION`](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-payload-harness-recovery-20261126-r1/native-r4/full-report.html#TestCase_232_SEQ_POSTVALID_COMMIT_CORRUPTION>) | 状态无效，下一槽全零，原输入保留。 |

确定性的主机局部序号注入，覆盖两个公开入口复查时拒绝推进和清零输出。现场实际内存和并发按目标板计划取证。

- [原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-payload-harness-recovery-20261126-r1/native-r4/full-report.html>) · [用例与覆盖回读](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-payload-harness-recovery-20261126-r1/readback.json>) · [异常诊断](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-payload-harness-recovery-20261126-r1/debug-registers.stdout>)

## 2026-11-26 SWSR-DSM-023 与 047 剩余覆盖处置依据

| 需求与未覆盖条件 | 现有证据及验收边界 |
| --- | --- |
| SWSR-DSM-047，载荷反码与读后序号 | 当前稳定纯值模型中的前置约束经逐位检查。原生用例 SEQ_PUBLIC_READ_PASS 验证合法读出，SEQ_PUBLIC_READ_SEQUENCE_GATE 验证序号失配时返回 3 并清零输出。实际共享内存、抢占和故障处置在接入后验证。 |
| SWSR-DSM-023，帧长、时间先后和准入 | 默认版 MON_PUBLISH_FRAME_LENGTH、MON_PUBLISH_COMPLETE_BEFORE_SOF 和 MON_PUBLISH_NOW_BEFORE_COMPLETE 均拒绝非法输入。默认入口的未准入或证据缺项均被拒。工程版原生覆盖对用于工程入口证据。目标时基及最终消费按目标板计划留证。 |

原生覆盖计数维持原值。依据现行源码和既有结果建立处置候选，等待独立复核。

- [源码与原生证据回读](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-monitor-payload-gap-disposition-20261126-r1/disposition.json>) · [可复核检查脚本](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-monitor-payload-gap-disposition-20261126-r1/check_disposition.py>) · [目标板与台架验证实施清单](<CPU2目标板与台架验证实施清单.md>)

## 2026-11-26 SWSR-DSM-063 片内看门狗软件联测

| 主机场景 | 逐例实测 |
| --- | --- |
| 启动正常、更新标志清除 | 实际初始化设置 `0x40003000`、分频 32、重载 4095，向模拟寄存器写入刷新键 `0xAAAA`。 |
| 更新标志持续置位 | 启动错误入口被调用一次，刷新键未写入。 |
| 普通版 TIM4 中断 | ICSR 的 RETTOBASE 置位时写入刷新键。清零且其余测试位相同，模拟寄存器保留 `0x1234`。 |
| 工程版 TIM4 暂停输出 | 片内刷新继续写入。 |

六条用例为片内看门狗的局部软件证据。目标板的 Error_Handler 行为、实际复位、外部看门狗和 2 s 预算见 [WD-01 至 WD-06 台架记录](<../../../outputs/cpu2-swsr-063-watchdog-20261125-r1/看门狗验证记录.md>)，待实测与签审。

- [VectorCAST 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-watchdog-native-20261126-r1/native/full-report.html>) · [逐例证据](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-watchdog-native-20261126-r1/case-trace.json>) · [编译输入和运行记录](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-watchdog-native-20261126-r1/native/invocation.json>)

## 2026-11-26 SWSR-DSM-021 与 025 四路继电器参与矩阵

| 配置 | 原生实测 | 四路参与判定 |
| --- | --- | --- |
| 四路全开，AO 工作方式 0、1、2 | 三条均返回构造成功且测量资格有效 | 通过配置层对照 |
| 少开至少一路，AO 工作方式 0 | 15 条均返回构造成功且测量资格有效 | 与四路参与条件不符 |
| 少开至少一路，AO 工作方式 1 或 2 | 两种方式各 15 条，均返回构造成功且测量资格有效 | 与四路参与条件不符 |

执行入口调用真实 SafetyOutputConfigCandidate_Build 和 SafetyOutputConfigCandidate_IsValidForMeasurement。用例依据已确认的四路参与条件预期拒绝。保持三条对照、45 条差异及原 DO1 关闭失败。整个安全开始、实际线圈和触点反馈仍待验证。

- [VectorCAST 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-admission-matrix-20261126-r1/native/full-report.html>) · [逐例结果与源配置](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-admission-matrix-20261126-r1/matrix-readback.json>) · [固定输入与预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-admission-matrix-20261126-r1/plan.json>)

## 2026-11-26 SWSR-DSM-021 启动路径与继电器差异影响范围

普通 Release 和 Debug 在实际链接的公开入口要求生产 Profile。现行 DM4 无已准入表项，两套映像均无工程版交接。工程 Debug 的预检及交接冻结调用同一个输出配置构造，冻结在资源预约前。原生矩阵已证明该构造及复核放行 45 种少开继电器组合。当前仍需解决工程试跑与 SIL 四路条件的适用边界，并完成正式启动与实际输出验证。

- [启动路径说明](<../../../outputs/cpu2-relay-start-boundary-20261126-r1/启动路径与继电器参与核对.md>) · [三套映像调用与 Profile 原始字节](<../../../outputs/cpu2-relay-start-boundary-20261126-r1/route-evidence.json>)

## 2026-11-26 SWSR-DSM-021/025 工程公开预检实测

原四路组合问题经真实工程公开预检复现。45 个少开组合及一个全部输出关闭且缺资格的补充条件均在公开预检与交接冻结得到成功状态。冻结输出准确保留已启用继电器掩码。八个干扰或资格拒绝对照得到预期结果。

本批将未通过条件扩展到工程版预检和交接冻结两个实测入口。真实启动还须核对 Profile、资源预约与实际输出。当前普通版的生产 Profile 状态和链接边界沿用三套映像核对。

- [VectorCAST 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-coordinator-preflight-20261126-r1/native/full-report.html>) · [预检与冻结逐例结果](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-coordinator-preflight-20261126-r1/preflight-readback.json>) · [真实编译对象与输入](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-coordinator-preflight-20261126-r1/r2-support.json>)

## 2026-11-27 SWSR-DSM-033 工程版所有权人工恢复

7 条、217 项比较通过，原生分组如下。

| 子条件 | 通过的用例 |
| --- | --- |
| 同一请求、原票和时窗均匹配，完成提交才发布并清理局部状态 | [匹配请求提交](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-manual-recovery-20261126-r1/native-r3/full-report.html#TestCase_30_OWNER_MANUAL_RECOVERY_MATCHING_AUTHORITY_COMMITS_AND_RETIRES>) |
| 请求标识、票据或截止边界失配时拒绝 | [错请求标识](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-manual-recovery-20261126-r1/native-r3/full-report.html#TestCase_31_OWNER_MANUAL_RECOVERY_FOREIGN_NONCE_DENIES>) · [错票](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-manual-recovery-20261126-r1/native-r3/full-report.html#TestCase_33_OWNER_MANUAL_RECOVERY_FOREIGN_TICKET_DENIES>) · [到截止](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-manual-recovery-20261126-r1/native-r3/full-report.html#TestCase_32_OWNER_MANUAL_RECOVERY_EXACT_DEADLINE_DENIES>) |
| 授权撤销、新故障或提交失败时保留首故障与清理义务 | [授权撤销](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-manual-recovery-20261126-r1/native-r3/full-report.html#TestCase_34_OWNER_MANUAL_RECOVERY_REVOKED_AUTHORITY_PRESERVES_FAULT>) · [新故障](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-manual-recovery-20261126-r1/native-r3/full-report.html#TestCase_35_OWNER_MANUAL_RECOVERY_SECOND_FAULT_PRESERVES_FIRST>) · [提交失败](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-manual-recovery-20261126-r1/native-r3/full-report.html#TestCase_36_OWNER_MANUAL_RECOVERY_FINALIZER_FAILURE_PRESERVES_FAULT>) |

证据范围为真实所有权单元和受控板级回调。公开开始命令重新检查诊断与输出、建立新会话及验证恢复后的实体动作继续按原计划取证。 [逐项比较](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-owner-manual-recovery-20261126-r1/requirement-case-trace.json>)

## 2026-11-27 SWSR-DSM-033 工程版串口恢复请求凭据

15 条用例、405 项比较已通过，关联下列软件子条件。

| 子条件 | VectorCAST 原生用例 |
| --- | --- |
| 查询复用有效凭据，合法请求仅排队检查，到期当刻拒绝 | [查询复用](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-command-20261127-r1/native/full-report.html#TestCase_37_RECOVERY_COMMAND_QUERY_REUSES_BEFORE_EXPIRY>) · [到期前受理](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-command-20261127-r1/native/full-report.html#TestCase_38_RECOVERY_COMMAND_ACCEPT_ONE_MS_BEFORE_EXPIRY>) · [到期拒绝](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-command-20261127-r1/native/full-report.html#TestCase_39_RECOVERY_COMMAND_EXACT_EXPIRY_REJECTS_THEN_REISSUES>) |
| 重放、跨来源、权限撤销或档案未准入不授恢复资格 | [重放](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-command-20261127-r1/native/full-report.html#TestCase_46_RECOVERY_COMMAND_REPLAY_REJECTS_WITHOUT_RESTARTING_WINDOW>) · [跨来源](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-command-20261127-r1/native/full-report.html#TestCase_50_RECOVERY_COMMAND_SCREEN_PROOF_CANNOT_AUTHORIZE_HOST>) · [权限撤销](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-command-20261127-r1/native/full-report.html#TestCase_42_RECOVERY_COMMAND_REVOKED_AUTHORITY_REJECTS>) · [档案未准入](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-command-20261127-r1/native/full-report.html#TestCase_43_RECOVERY_COMMAND_PRODUCTION_ADMISSION_CLOSED>) |
| 检查期间保持首故障、结果无效和原资源清理义务 | [受理后状态](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-command-20261127-r1/native/full-report.html#TestCase_38_RECOVERY_COMMAND_ACCEPT_ONE_MS_BEFORE_EXPIRY>) · [维护拒绝](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-command-20261127-r1/native/full-report.html#TestCase_44_RECOVERY_COMMAND_NONRECOVERABLE_REQUIRES_MAINTENANCE>) |

本批运行入口是实际串口恢复子函数及协调器公开请求入口。测试由主机装入已锁存初态。故障消除检查、诊断完成、公开入口后续调度、新会话及稳定后恢复实体输出继续按原计划验收。 [全部用例及调用链](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-command-20261127-r1/case-trace.json>)

## 2026-11-27 SWSR-DSM-033 工程版人工恢复诊断轮询

13 条、403 项新增比较通过。所有用例均保留原故障、无效结果及原有清理义务。

| 软件验证子条件 | VectorCAST 原生用例 |
| --- | --- |
| 持久化请求、两次停稳观察、报警目标及诊断证据齐备后才使用原票请求恢复 | [同票诊断与恢复请求](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-poll-20261127-r1/native/full-report.html#TestCase_52_RECOVERY_POLL_QUALIFIED_ORIGINAL_TICKET_RESTORES>) |
| 到期、独立禁止、配置变化或门凭据不可用时拒绝 | [到期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-poll-20261127-r1/native/full-report.html#TestCase_53_RECOVERY_POLL_EXACT_DEADLINE_REJECTS>) · [电源禁止](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-poll-20261127-r1/native/full-report.html#TestCase_54_RECOVERY_POLL_POWER_INHIBIT_REJECTS>) · [配置变化](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-poll-20261127-r1/native/full-report.html#TestCase_55_RECOVERY_POLL_CONFIG_GENERATION_CHANGE_REJECTS>) · [FRAM 门忙](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-poll-20261127-r1/native/full-report.html#TestCase_56_RECOVERY_POLL_FRAM_CUSTODY_BUSY_REJECTS>) |
| 停稳、静默、输出和传感器任何一项未完成都不提前授恢复 | [电机错误](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-poll-20261127-r1/native/full-report.html#TestCase_57_RECOVERY_POLL_MOTOR_READ_FAILURE_RETAINS_RAW_ERROR>) · [静默待定](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-poll-20261127-r1/native/full-report.html#TestCase_58_RECOVERY_POLL_SILENCE_PENDING_DOES_NOT_DIAGNOSE>) · [输出失败](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-poll-20261127-r1/native/full-report.html#TestCase_60_RECOVERY_POLL_OUTPUT_FAILURE_REVOKES_RESET_PROOF>) · [传感器失败](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-poll-20261127-r1/native/full-report.html#TestCase_62_RECOVERY_POLL_SENSOR_FAILURE_REVOKES_RESET_PROOF>) |
| 同票匹配仍要求新传感器帧和同请求输出凭据 | [旧采样时刻](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-poll-20261127-r1/native/full-report.html#TestCase_63_RECOVERY_POLL_SENSOR_FRAME_AT_ISSUE_TICK_ROLLS_BACK>) · [错输出凭据号](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-poll-20261127-r1/native/full-report.html#TestCase_64_RECOVERY_POLL_OUTPUT_PROOF_WRONG_NONCE_ROLLS_BACK>) |

软件路径验证到两类恢复端口收到请求。介质与诊断回传由主机装置提供，新会话、恢复完成和实体动作仍待实测。 [完整逐条比较](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-poll-20261127-r1/case-trace.json>)

## 2026-11-27 SWSR-DSM-033 恢复运行核推进与 TRIP 回退

| 软件验证子条件 | VectorCAST 原生用例 |
| --- | --- |
| 待定使用原窗口，普通完成回报不能直接解除锁存 | [原窗口](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-engine-20261127-r1/native/full-report.html#TestCase_65_RECOVERY_ENGINE_PENDING_RETAINS_ORIGINAL_WINDOW>) · [无最终发布凭证](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-engine-20261127-r1/native/full-report.html#TestCase_66_RECOVERY_ENGINE_PORT_ACK_WITHOUT_FINAL_IMAGE_CANNOT_CLEAR>) |
| 经预检发布才转空闲，新故障在发布前到达则保留锁存 | [经预检发布](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-engine-20261127-r1/native/full-report.html#TestCase_67_RECOVERY_ENGINE_PREPARED_IMAGE_PUBLISHES_RECOVERED_FAULT_HISTORY>) · [新故障](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-engine-20261127-r1/native/full-report.html#TestCase_68_RECOVERY_ENGINE_FAULT_BEFORE_PUBLICATION_STAYS_LOCKED>) |
| 到期、撤销或提交失败后转同票 TRIP，错编号不能确认收容 | [截止](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-engine-20261127-r1/native/full-report.html#TestCase_70_RECOVERY_ENGINE_EXACT_RECOVERY_DEADLINE_TRIPS>) · [STOP](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-engine-20261127-r1/native/full-report.html#TestCase_73_RECOVERY_ENGINE_STOP_CANCEL_TRIPS_AND_CONTAINS>) · [错编号](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-engine-20261127-r1/native/full-report.html#TestCase_75_RECOVERY_ENGINE_WRONG_TRIP_RECEIPT_DOES_NOT_CONFIRM_CONTAINMENT>) |
| 失权、时钟倒退和维护占用截止时禁止继续原恢复动作 | [失权](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-engine-20261127-r1/native/full-report.html#TestCase_74_RECOVERY_ENGINE_LOST_AUTHORITY_DOES_NOT_CALL_PORT>) · [时钟倒退](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-engine-20261127-r1/native/full-report.html#TestCase_76_RECOVERY_ENGINE_CLOCK_RETREAT_DOES_NOT_CALL_RESTORE_PORT>) · [维护到期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-engine-20261127-r1/native/full-report.html#TestCase_71_RECOVERY_ENGINE_MAINTENANCE_CROSSES_DEADLINE_WITHOUT_RESTORE_POLL>) |

12 条、372 项比较实测通过。这里验证运行核和受控恢复动作回报。实际板级最终持久化、故障后重新建立会话及实体报警动作仍按原计划实测。 [逐例对照](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-engine-20261127-r1/case-trace.json>)


## 2026-11-27 SWSR-DSM-033 恢复日志封存与 RAM 发布

| 软件验证子条件 | VectorCAST 原生用例 |
| --- | --- |
| 标记独立回读、两槽完整回读、二次栅栏、匹配原票的 RAM 凭据依次完成 | [提交顺序](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-closed-journal-20261127-r1/recheck/native/full-report.html#TestCase_17_FRAM_CLOSED_ORDERED_INDEPENDENT_READBACK_THEN_RAM>) |
| 未到签发时间、到达同一动作截止、代次不符或发布号非法时拒绝 | [签发前](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-closed-journal-20261127-r1/recheck/native/full-report.html#TestCase_18_FRAM_CLOSED_BEFORE_ISSUE_NEVER_TOUCHES_FRAM>) · [到截止](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-closed-journal-20261127-r1/recheck/native/full-report.html#TestCase_19_FRAM_CLOSED_AT_DEADLINE_NEVER_TOUCHES_FRAM>) · [代次不符](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-closed-journal-20261127-r1/recheck/native/full-report.html#TestCase_20_FRAM_CLOSED_FOREIGN_OUTPUT_GENERATION_NEVER_TOUCHES_FRAM>) · [发布号为零](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-closed-journal-20261127-r1/recheck/native/full-report.html#TestCase_21_FRAM_CLOSED_ZERO_PUBLICATION_ID_NEVER_TOUCHES_FRAM>) · [保留发布号](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-closed-journal-20261127-r1/recheck/native/full-report.html#TestCase_22_FRAM_CLOSED_RESERVED_PUBLICATION_ID_NEVER_TOUCHES_FRAM>) |
| 标记写入后，任一复核失败即禁止 RAM 发布并保留不确定状态 | [二次栅栏拒绝](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-closed-journal-20261127-r1/recheck/native/full-report.html#TestCase_23_FRAM_CLOSED_SECOND_FENCE_REFUSAL_SUPPRESSES_RAM>) · [标记不符](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-closed-journal-20261127-r1/recheck/native/full-report.html#TestCase_24_FRAM_CLOSED_MARKER_READBACK_MISMATCH_SUPPRESSES_RAM>) · [末块读失败](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-closed-journal-20261127-r1/recheck/native/full-report.html#TestCase_25_FRAM_CLOSED_LAST_BLOCK_IO_FAILURE_SUPPRESSES_RAM>) · [另一槽 CRC 损坏](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-closed-journal-20261127-r1/recheck/native/full-report.html#TestCase_26_FRAM_CLOSED_OTHER_SLOT_CRC_FAILURE_SUPPRESSES_RAM>) · [末块不符](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-closed-journal-20261127-r1/recheck/native/full-report.html#TestCase_27_FRAM_CLOSED_LAST_BLOCK_MISMATCH_SUPPRESSES_RAM>) |

新增 11 条、297 项比较实测通过。此条确认软件日志层的发布顺序及拒绝路径，协调器最终提交、原票归还及恢复后新会话仍待联测。 [逐例原始结果](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-closed-journal-20261127-r1/recheck/native/invocation.json>)

## 2026-11-27 SWSR-DSM-033 原票归还未通过

| 软件验证子条件 | 实测状态 | VectorCAST 原生用例 |
| --- | --- | --- |
| 最终发布恢复普通门、交回原票并延后发起新会话 | 失败。屏蔽后的复核拒绝已获授权的恢复 | [正常归还](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-final-publication-20261127-r1/native/full-report.html#TestCase_77_RECOVERY_FINAL_RETIRE_ORIGINAL_TICKET_BEFORE_ENGINE_RAM>) · [原屏蔽值](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-final-publication-20261127-r1/native/full-report.html#TestCase_78_RECOVERY_FINAL_RESTORE_ALREADY_MASKED_PRIMASK>) · [无 AO 维护](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-final-publication-20261127-r1/native/full-report.html#TestCase_86_RECOVERY_FINAL_NO_AO_MAINTENANCE_WITH_VALID_PUBLICATION>) |
| 最终发布遇到独立禁止时保留保护 | 实测保持门关闭和清理义务，部分独立拒绝原因被同一原票条件先行遮蔽 | [异步故障](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-final-publication-20261127-r1/native/full-report.html#TestCase_79_RECOVERY_FINAL_LATE_ASYNC_FAULT_OVERRIDES_ORDINARY>) · [输出禁止](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-final-publication-20261127-r1/native/full-report.html#TestCase_82_RECOVERY_FINAL_INDEPENDENT_OUTPUT_FAULT_STAYS_LOCKED>) · [FRAM 禁止](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-final-publication-20261127-r1/native/full-report.html#TestCase_83_RECOVERY_FINAL_INDEPENDENT_FRAM_FAULT_STAYS_LOCKED>) · [电源禁止](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-final-publication-20261127-r1/native/full-report.html#TestCase_85_RECOVERY_FINAL_LATE_POWER_INHIBIT_STAYS_LOCKED>) |

现场和台架尚未复验。双门准备和最终发布两处复核路径均已在实际工程 ARM 映像核对，SWSR-DSM-033 的人工归还和重新建立会话仍待关闭。 [逐例证据与调用链](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-final-publication-20261127-r1/case-trace.json>) · [修正方案](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-final-publication-20261127-r1/recovery-critical-section-proposal.json>)

## 2026-11-27 SWSR-DSM-033 双门预检拒绝复现

| 软件验证子条件 | 结果 | VectorCAST 原生用例 |
| --- | --- | --- |
| 有效原票和双门票允许封存前准备 | 失败。输出门在屏蔽后拒绝，FRAM 未进入准备 | [有效人工恢复](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-preseal-gates-20261127-r1/native/full-report.html#TestCase_87_RECOVERY_PRESEAL_MATCHED_RECOVERY_PREPARES_BOTH_GATES>) |
| 同一证明在板级短临界区仍可只读核验 | 失败。同一证明屏蔽前双门均通过，屏蔽后均拒绝 | [屏蔽前后对照](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-preseal-gates-20261127-r1/native/full-report.html#TestCase_88_RECOVERY_PRESEAL_MATCHED_PROOF_ACROSS_NORMAL_AND_MASKED>) |
| 普通归还、错票和独立门锁存的对照 | 4 条通过 | [普通归还](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-preseal-gates-20261127-r1/native/full-report.html#TestCase_89_RECOVERY_PRESEAL_ORDINARY_CONTROL_PREPARES_BOTH_GATES>) · [错票](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-preseal-gates-20261127-r1/native/full-report.html#TestCase_90_RECOVERY_PRESEAL_WRONG_TICKET_REJECTED_BEFORE_GATE_CHECK>) · [输出门故障](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-preseal-gates-20261127-r1/native/full-report.html#TestCase_91_RECOVERY_PRESEAL_OUTPUT_LEDGER_FAULT_REJECTED_BEFORE_PREPARATION>) · [FRAM 门故障](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-preseal-gates-20261127-r1/native/full-report.html#TestCase_92_RECOVERY_PRESEAL_FRAM_LEDGER_FAULT_REJECTED_BEFORE_PREPARATION>) |

封存前双门准备与末端 RAM 发布的失败现均有独立软件实跑证据。原始条件与预期保留，人工恢复归还仍待修正、整链复验和台架验证。 [逐例比较](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-preseal-gates-20261127-r1/case-trace.json>)

## 2026-11-27 SWSR-DSM-033 归还后新会话受理与清理

| 软件验证子条件 | VectorCAST 原生用例 |
| --- | --- |
| 归还后至少延迟一次轮询，时钟异常或身份缺项拒绝推进 | [首次延迟与身份检查](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restart-session-20261127-r1/recheck/native/full-report.html#TestCase_93_RECOVERY_RESTART_DEFER_ONE_POLL_THEN_CHECK_IDENTITY>) · [时钟倒退](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restart-session-20261127-r1/recheck/native/full-report.html#TestCase_94_RECOVERY_RESTART_CLOCK_RETREAT_REFUSES_HANDOVER>) · [窗口无法表示](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restart-session-20261127-r1/recheck/native/full-report.html#TestCase_95_RECOVERY_RESTART_UNREPRESENTABLE_WINDOW_REFUSES_HANDOVER>) |
| 新授票才提交一次传感器 START，保留旧故障历史并等待新样本 | [新授票](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restart-session-20261127-r1/recheck/native/full-report.html#TestCase_99_RECOVERY_RESTART_NEW_TICKET_SUBMITS_START_ONCE>) · [旧会话忙](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restart-session-20261127-r1/recheck/native/full-report.html#TestCase_100_RECOVERY_RESTART_OLD_SESSION_BUSY_PRESERVES_NEW_HANDOVER_DEBT>) |
| STOP、启动拒绝、异步故障或到期时执行对应的拒绝或清理 | [STOP 优先](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restart-session-20261127-r1/recheck/native/full-report.html#TestCase_103_RECOVERY_RESTART_STOP_PREEMPTS_START_AND_TAKES_CLEANUP_TICKET>) · [档案拒绝](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restart-session-20261127-r1/recheck/native/full-report.html#TestCase_101_RECOVERY_RESTART_UNADMITTED_PROFILE_CANCELS_HANDOVER>) · [配置拒绝](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restart-session-20261127-r1/recheck/native/full-report.html#TestCase_102_RECOVERY_RESTART_CONFIG_CAPTURE_FAILURE_CANCELS_HANDOVER>) · [异步故障](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restart-session-20261127-r1/recheck/native/full-report.html#TestCase_104_RECOVERY_RESTART_ASYNC_FAULT_BEFORE_START_PRESERVES_DEBT>) · [交接到期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restart-session-20261127-r1/recheck/native/full-report.html#TestCase_105_RECOVERY_RESTART_HANDOVER_DEADLINE_PRESERVES_DEBT>) |

13 条、403 项软件比较通过。这里验证给定已归还或已授票状态时的真实协调器和运行核。已挂起的双门准备和最终发布缺陷、实际新会话及新样本仍待收口。 [逐例证据](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restart-session-20261127-r1/recheck/case-trace.json>)

## 2026-11-27 SWSR-DSM-033 重开保护的故障检出

| 注入故障 | 原用例检出的差异 | 逐例证据 |
| --- | --- | --- |
| 跳过首次延迟 | 首次轮询由待定提前变为拒绝 | [原生比较](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restart-fault-detection-20261127-r1/objects/skip_deferred_poll/native/result.json>) |
| 忽略排队的 STOP | 传感器 START 提交次数由 0 增至 1 | [原生比较](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restart-fault-detection-20261127-r1/objects/ignore_queued_stop/native/result.json>) |
| 把启动拒绝当作成功 | 旧会话占用时错误进入新会话已受理状态 | [原生比较](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restart-fault-detection-20261127-r1/objects/treat_start_refusal_as_acceptance/native/result.json>) |
| 取消仍待定却提前结束 | 恢复待处理由 1 变为 0，同票清理义务仍在 | [原生比较](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restart-fault-detection-20261127-r1/objects/drop_pending_cleanup/native/result.json>) |
| 忽略交接期间的新异步故障 | 在失败条件下多发一次 START | [原生比较](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restart-fault-detection-20261127-r1/objects/ignore_independent_asynchronous_fault/native/result.json>) |
| 错误进入截止上界 | 错误码从窗口检查拒绝变为后续交接拒绝 | [原生比较](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restart-fault-detection-20261127-r1/objects/admit_limit_of_restart_window/native/result.json>) |

六项均以原用例、原输入和原预期实际检出。双门准备和最终发布缺陷、实体新会话和新样本继续跟踪。 [完整运行及复原](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-restart-fault-detection-20261127-r1/fault-detection.json>)

## 2026-11-27 CPU2 工程版现行输出链复验

| 需求 | 本批实际复验的软件条件 | VectorCAST 原生用例 |
| --- | --- | --- |
| SWSR-DSM-024、SWSR-DSM-025 | 未就绪和 TRIP 请求四路断开报警，AO 关闭时跳过模拟量，开启时检查 22 mA 和反馈 | [未就绪](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-chain-20261127-r1/native/full-report.html#TestCase_1_OUTPUT_CHAIN_UNREADY_AO_DISABLED_AND_FOUR_ALARMS>) · [TRIP](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-chain-20261127-r1/native/full-report.html#TestCase_2_OUTPUT_CHAIN_TRIP_22MA_AND_FOUR_ALARMS>) · [旧触点观测](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-chain-20261127-r1/native/full-report.html#TestCase_11_OUTPUT_CHAIN_OLD_CONTACT_OBSERVATION_WAITS>) |
| SWSR-DSM-024、SWSR-DSM-025、SWSR-DSM-053 | 触点不符重新计稳定时间，拒绝错误 AO 控制和读取失败 | [触点不符](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-chain-20261127-r1/native/full-report.html#TestCase_10_OUTPUT_CHAIN_RELAY_MISMATCH_RESTARTS_STABILITY>) · [错误 AO 控制](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-chain-20261127-r1/native/full-report.html#TestCase_12_OUTPUT_CHAIN_BAD_CONTROL_CANNOT_CONFIRM_AO>) · [反馈故障](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-chain-20261127-r1/native/full-report.html#TestCase_14_OUTPUT_CHAIN_RAW_RELAY_FEEDBACK_FAILURE>) |
| SWSR-DSM-025、SWSR-DSM-053 | 确认后提交结果，数据变化或取消时拒绝对外读出 | [确认后提交](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-chain-20261127-r1/native/full-report.html#TestCase_3_OUTPUT_CHAIN_PROCESS_REACHES_COMMIT_AND_QUERY>) · [源值变化](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-chain-20261127-r1/native/full-report.html#TestCase_4_OUTPUT_CHAIN_QUERY_REFUSES_CHANGED_SOURCE_VALUE>) · [排队取消](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-chain-20261127-r1/native/full-report.html#TestCase_5_OUTPUT_CHAIN_QUEUED_CANCEL_HIDES_BEFORE_PROVIDER>) |
| SWSR-DSM-024、SWSR-DSM-053 | 失权或达到截止时停止推进，到期时撤销结果 | [失权](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-chain-20261127-r1/native/full-report.html#TestCase_16_OUTPUT_CHAIN_LOST_AUTHORITY_BEFORE_FEEDBACK>) · [达到截止](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-chain-20261127-r1/native/full-report.html#TestCase_18_OUTPUT_CHAIN_EXACT_DEADLINE_REFUSES_BEFORE_FEEDBACK>) · [到期撤销](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-chain-20261127-r1/native/full-report.html#TestCase_6_OUTPUT_CHAIN_MAINTENANCE_EXPIRES_AND_REVOKES_RESULT>) |

24/24 条、768/768 项均通过。继电器四路均参与，主机提供触点、模拟量及时间观测。其它参与掩码和实体反馈仍待对应验证。 [全部 24 条需求映射](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-chain-20261127-r1/requirement-case-trace.json>) · [逐项原始结果](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-chain-20261127-r1/native/invocation.json>)

## 2026-11-27 CPU2 工程版模拟量配置基本路径补测

在 SWSR-DSM-025 的软件输出配置补充验证中，核对工程版对修正与阻尼的投运限值判定。 [空配置](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-chain-20261127-r1/native-basis/full-report.html#TestCase_25_AO_CONFIG_NULL_LIMITS>) · [零修正与阻尼](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-chain-20261127-r1/native-basis/full-report.html#TestCase_26_AO_CONFIG_ZERO_CORRECTION_AND_DAMPING>) · [恰达上界](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-chain-20261127-r1/native-basis/full-report.html#TestCase_27_AO_CONFIG_EXACT_UPPER_LIMITS>) · [恰达下界](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-chain-20261127-r1/native-basis/full-report.html#TestCase_28_AO_CONFIG_EXACT_LOWER_CORRECTION>) · [修正超限](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-chain-20261127-r1/native-basis/full-report.html#TestCase_29_AO_CONFIG_ABOVE_MAXIMUM_CORRECTION>) · [阻尼超限](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-chain-20261127-r1/native-basis/full-report.html#TestCase_30_AO_CONFIG_ABOVE_MAXIMUM_DAMPING>) · [无有效合同](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-chain-20261127-r1/native-basis/full-report.html#TestCase_31_AO_CONFIG_NONZERO_WITHOUT_CONTRACT>)

7 条用例及 7 项返回值比较均通过。限值为主机样例，实际设备投运值及端子电流仍按现场或台架方案验证。 [测试输入与预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-chain-20261127-r1/ao-config-basis-plan.json>)

## 2026-11-27 CPU2 工程版现行输入与运动端口复验

| 关联需求 | 实际验证的软件条件 | 原生用例 |
| --- | --- | --- |
| SWSR-DSM-022 | 组合输入及同窗判定 | [INPUT_MOTION_ZERO_FEEDBACK_SKEW_EQUAL_ACCEPTS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-input-sensor-20261127-r1/input/native/full-report.html#TestCase_1_INPUT_MOTION_ZERO_FEEDBACK_SKEW_EQUAL_ACCEPTS>) |
| SWSR-DSM-022、SWSR-DSM-053 | 会话变化后拒绝发布 | [INPUT_MOTION_IDENTITY_CHANGES_BEFORE_POSITION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-input-sensor-20261127-r1/input/native/full-report.html#TestCase_3_INPUT_MOTION_IDENTITY_CHANGES_BEFORE_POSITION>) |

26 条、910 项比较全部通过。此处为工程版主机验证。 [逐例需求追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-input-sensor-20261127-r1/input/requirement-case-trace.json>)

## 2026-11-27 CPU2 工程版现行传感器端口与软件对端复验

| 关联需求 | 实际验证的软件条件 | 原生用例 |
| --- | --- | --- |
| SWSR-DSM-024、SWSR-DSM-030 | 原 HELLO、START、STOP 和完整静默 | [SENSOR_LIFE_START_REAL_FRAME_STOP_AND_SILENCE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-input-sensor-20261127-r1/sensor-checked/native/full-report.html#TestCase_1_SENSOR_LIFE_START_REAL_FRAME_STOP_AND_SILENCE>) |
| SWSR-DSM-030、SWSR-DSM-053 | 取消或 CRC 失败均不提交 START | [SENSOR_LIFE_CANCEL_AFTER_HELLO_NEVER_SENDS_START](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-input-sensor-20261127-r1/sensor-checked/native/full-report.html#TestCase_3_SENSOR_LIFE_CANCEL_AFTER_HELLO_NEVER_SENDS_START>) · [SENSOR_LIFE_HELLO_CRC_FAILURE_NO_START](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-input-sensor-20261127-r1/sensor-checked/native/full-report.html#TestCase_4_SENSOR_LIFE_HELLO_CRC_FAILURE_NO_START>) |

19 条、665 项比较全部通过。此处为工程版主机验证。 [逐例需求追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-input-sensor-20261127-r1/sensor-checked/requirement-case-trace.json>)

## 2026-11-27 CPU2 工程版组合输入线格式对照补测

| 关联需求 | 实际验证的软件条件 | 原生用例 |
| --- | --- | --- |
| SWSR-DSM-022、SWSR-DSM-030、SWSR-DSM-041 | 同一环路 01 在 0x02 下拒绝、在 SSC1 下发布 | [INPUT_FORMAT_LEGACY_LOOP_01_REJECTS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-input-sensor-20261127-r1/input/formats/native/full-report.html#TestCase_27_INPUT_FORMAT_LEGACY_LOOP_01_REJECTS>) · [INPUT_FORMAT_SSC1_LOOP_01_ACCEPTS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-input-sensor-20261127-r1/input/formats/native/full-report.html#TestCase_28_INPUT_FORMAT_SSC1_LOOP_01_ACCEPTS>) |
| SWSR-DSM-022、SWSR-DSM-030、SWSR-DSM-041 | 环路 10、11 及环路 01 同时供电异常均拒绝 | [INPUT_FORMAT_SSC1_LOOP_10_REJECTS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-input-sensor-20261127-r1/input/formats/native/full-report.html#TestCase_29_INPUT_FORMAT_SSC1_LOOP_10_REJECTS>) · [INPUT_FORMAT_SSC1_LOOP_11_REJECTS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-input-sensor-20261127-r1/input/formats/native/full-report.html#TestCase_30_INPUT_FORMAT_SSC1_LOOP_11_REJECTS>) · [INPUT_FORMAT_SSC1_LOOP_01_POWER_FAULT_REJECTS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-input-sensor-20261127-r1/input/formats/native/full-report.html#TestCase_31_INPUT_FORMAT_SSC1_LOOP_01_POWER_FAULT_REJECTS>) |

31 条、1085 项比较全部通过。此处为工程版主机验证。 [逐例需求追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-input-sensor-20261127-r1/input/formats/requirement-case-trace.json>)

## 2026-11-27 CPU2 工程版板级协调器直接插桩复验

| 需求 | 本轮原生结果 | 典型用例 |
| --- | --- | --- |
| SWSR-DSM-033 人工恢复后重开 | 用例通过，协调器恢复轮询和新票检查直接命中 | [延迟一次轮询](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-direct-coordinator-20261127-r1/native/full-report.html#TestCase_96_RECOVERY_RESTART_DEFER_ONE_POLL_THEN_CHECK_IDENTITY>) · [新授票只提交一次 START](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-direct-coordinator-20261127-r1/native/full-report.html#TestCase_99_RECOVERY_RESTART_NEW_TICKET_SUBMITS_START_ONCE>) |
| SWSR-DSM-033 原票与双门准备 | 屏蔽中断后授权复核拒绝，保留已知失败 | [有效原票与双门准备](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-direct-coordinator-20261127-r1/native/full-report.html#TestCase_89_RECOVERY_PRESEAL_MATCHED_RECOVERY_PREPARES_BOTH_GATES>) · [屏蔽前后授权对照](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-direct-coordinator-20261127-r1/native/full-report.html#TestCase_88_RECOVERY_PRESEAL_MATCHED_PROOF_ACROSS_NORMAL_AND_MASKED>) |
| SWSR-DSM-033 最终发布 | 预期成功的 RAM 发布无法完成，保留原票与原故障 | [最终归还原票](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-direct-coordinator-20261127-r1/native/full-report.html#TestCase_72_RECOVERY_FINAL_RETIRE_ORIGINAL_TICKET_BEFORE_ENGINE_RAM>) · [已有中断屏蔽时发布](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-direct-coordinator-20261127-r1/native/full-report.html#TestCase_71_RECOVERY_FINAL_RESTORE_ALREADY_MASKED_PRIMASK>) |

协调器已具备现行软件直接覆盖证据。上表的恢复异常仍阻止本项需求关闭。 [全部 105 条和已知失败](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-direct-coordinator-20261127-r1/requirement-case-trace.json>)

## 2026-11-27 CPU2 TIM4 启动诊断和电机参考 DAC 初始化

| 验证关联 | 软件验证内容 | 原生用例 |
| --- | --- | --- |
| SWSR-DSM-063 的启动条件辅助证据 | TIM4 调用次序，启动失败诊断与初始化失败出口 | [正常启动](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-tim4-dac-init-20261127-r1/native-protected/full-report.html#TestCase_2_CORE_INIT_TIM4_INIT>) · [启动失败](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-tim4-dac-init-20261127-r1/native-protected/full-report.html#TestCase_3_CORE_INIT_TIM4_START_ERROR>) · [启动忙](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-tim4-dac-init-20261127-r1/native-protected/full-report.html#TestCase_4_CORE_INIT_TIM4_START_BUSY>) · [启动超时](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-tim4-dac-init-20261127-r1/native-protected/full-report.html#TestCase_5_CORE_INIT_TIM4_START_TIMEOUT>) · [初始化错误出口](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-tim4-dac-init-20261127-r1/native-protected/full-report.html#TestCase_6_CORE_INIT_TIM4_BASE_ERROR>) |
| CPU2-P4-01 板级启动 | DAC 初始化后发出通道 1 的 4095 写入请求，调用失败及 GPIO 配置按现行逻辑观察 | [正常 DAC 初始化](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-tim4-dac-init-20261127-r1/native-protected/full-report.html#TestCase_12_CORE_INIT_DAC_INIT>) · [DAC 启动失败](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-tim4-dac-init-20261127-r1/native-protected/full-report.html#TestCase_13_CORE_INIT_DAC_START_ERROR>) · [DAC 通道失败](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-tim4-dac-init-20261127-r1/native-protected/full-report.html#TestCase_16_CORE_INIT_DAC_CONFIG_ERROR>) · [PA4 与时钟](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-tim4-dac-init-20261127-r1/native-protected/full-report.html#TestCase_17_CORE_INIT_DAC_MSP>) |

18 条、540 项比较均通过。夹具在 HAL 接口和模拟寄存器处读取结果。实际启动时间、片内看门狗和引脚参考电压仍由目标板验证。 [全部逐例结果](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-tim4-dac-init-20261127-r1/requirement-case-trace.json>)

## 2026-11-27 CPU2 ADC 与 DMA 上电初始化

| 关联 | 已验证的初始化条件 | 原生用例 |
| --- | --- | --- |
| SWSR-DSM-043、SWSR-DSM-061 的供电采样前置条件 | 连续采样和通道配置，ADC 初始化失败与通道配置失败进入错误出口 | [ADC 初始化](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-adc-dma-core-init-20261127-r1/native/full-report.html#TestCase_19_CORE_ADC_DMA_ADC_INIT>) · [ADC 初始化失败](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-adc-dma-core-init-20261127-r1/native/full-report.html#TestCase_20_CORE_ADC_DMA_ADC_INIT_ERROR>) · [通道配置失败](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-adc-dma-core-init-20261127-r1/native/full-report.html#TestCase_21_CORE_ADC_DMA_ADC_CHANNEL_ERROR>) |
| 同上 | ADC1 的 DMA 绑定与中断设置，DMA 初始化失败及外设退初始化 | [ADC1 外设初始化](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-adc-dma-core-init-20261127-r1/native/full-report.html#TestCase_22_CORE_ADC_DMA_ADC_MSP_INIT>) · [DMA 初始化失败](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-adc-dma-core-init-20261127-r1/native/full-report.html#TestCase_23_CORE_ADC_DMA_ADC_DMA_ERROR>) · [ADC1 退初始化](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-adc-dma-core-init-20261127-r1/native/full-report.html#TestCase_24_CORE_ADC_DMA_ADC_MSP_DEINIT>) |
| CPU2-P4-01 上电验证 | 控制器时钟、9 路 NVIC 优先级与 DMA2 Stream0 使能边界 | [DMA 控制器初始化](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-adc-dma-core-init-20261127-r1/native/full-report.html#TestCase_27_CORE_ADC_DMA_DMA_INIT>) |

用例执行当前 ADC 和 DMA 源码，通过主机装置读取配置与错误出口。实机电压、采样误差和端到端安全响应仍需台架证据。 [逐例原始结果索引](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-adc-dma-core-init-20261127-r1/requirement-case-trace.json>)

## 2026-11-27 SWSR-DSM-033 人工恢复中断上下文对照

| 项目 | 隔离候选的原生证据 |
| --- | --- |
| 允许只读复核 | [提交阶段仅 PRIMASK 置位](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-mask-denials-20261127-r1/native/full-report.html#TestCase_106_RECOVERY_CONTEXT_PRIMASK_ONLY_MATCHED>) |
| 保护限制保持 | [BASEPRI 与 PRIMASK 同时置位](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-mask-denials-20261127-r1/native/full-report.html#TestCase_107_RECOVERY_CONTEXT_BASEPRI_WITH_PRIMASK>) · [FAULTMASK 与 PRIMASK 同时置位](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-mask-denials-20261127-r1/native/full-report.html#TestCase_108_RECOVERY_CONTEXT_FAULTMASK_WITH_PRIMASK>) · [中断上下文](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-mask-denials-20261127-r1/native/full-report.html#TestCase_109_RECOVERY_CONTEXT_IPSR_WITH_PRIMASK>) |
| 普通线程限制保持 | [仅 BASEPRI 置位](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-mask-denials-20261127-r1/native/full-report.html#TestCase_110_RECOVERY_CONTEXT_BASEPRI_UNMASKED>) · [仅 FAULTMASK 置位](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-mask-denials-20261127-r1/native/full-report.html#TestCase_111_RECOVERY_CONTEXT_FAULTMASK_UNMASKED>) |
| 提交前置条件 | [关闭资源未准备](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-mask-denials-20261127-r1/native/full-report.html#TestCase_112_RECOVERY_CONTEXT_PRIMASK_WITHOUT_PREPARED_RESOURCES>) · [提交阶段之前](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-mask-denials-20261127-r1/native/full-report.html#TestCase_113_RECOVERY_CONTEXT_PRIMASK_BEFORE_COMMIT>) |

新增 240 项比较全部通过。本轮证据用于评估授权复核候选，目标板和物理资源归还继续保留验证项。 [逐例原始证据和候选指纹](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-mask-denials-20261127-r1/product-decision.json>)

## 2026-11-27 CPU2 GPIO 上电电平和引脚配置

CPU2-P4-01 上电验证与 SWSR-DSM-049 普通继电器输入前置条件补充三条主机软件证据。三种原锁存状态均检查先写电平、再配置输出模式，以及继电器的初值与反馈输入模式。台架继续验证引脚和触点的实际行为。

- [初始全低](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-gpio-startup-20261127-r1/native/full-report.html#TestCase_28_CORE_GPIO_BOOT_ALL_LOW>) · [初始全高](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-gpio-startup-20261127-r1/native/full-report.html#TestCase_29_CORE_GPIO_BOOT_ALL_HIGH>) · [初始交错](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-gpio-startup-20261127-r1/native/full-report.html#TestCase_30_CORE_GPIO_BOOT_ALTERNATING>) · [逐例追溯及原配置](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-gpio-startup-20261127-r1/requirement-case-trace.json>)

## 2026-11-27 CPU2 四路 SPI 启动与编码器 DMA

| 验证关联 | 上电软件证据 |
| --- | --- |
| CPU2-P4-01 四路总线启动 | [SPI2 电机](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-spi-startup-20261127-r1/native/normal/full-report.html#TestCase_31_CORE_SPI_BOOT_SPI2_INIT_TEARDOWN>) · [SPI3 AD5421](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-spi-startup-20261127-r1/native/normal/full-report.html#TestCase_32_CORE_SPI_BOOT_SPI3_INIT_TEARDOWN>) · [SPI4 FRAM](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-spi-startup-20261127-r1/native/normal/full-report.html#TestCase_33_CORE_SPI_BOOT_SPI4_INIT_TEARDOWN>) · [SPI5 编码器](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-spi-startup-20261127-r1/native/normal/full-report.html#TestCase_34_CORE_SPI_BOOT_SPI5_INIT_TEARDOWN>) |
| 编码器 DMA 配置前置条件 | [DMA 初始化失败退出](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-spi-startup-20261127-r1/native/normal/full-report.html#TestCase_39_CORE_SPI_BOOT_SPI5_DMA_ATTACH_ERROR>) · [DMA 退初始化返回](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-spi-startup-20261127-r1/native/normal/full-report.html#TestCase_40_CORE_SPI_BOOT_SPI5_DMA_TEARDOWN_ERROR>) |

本轮 11 条覆盖 HAL 参数和模拟时钟、引脚与 DMA 绑定，目标板继续测量 SPI 波形和 DMA 时序。 [全部逐例结果](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-spi-startup-20261127-r1/requirement-case-trace.json>)

## 2026-11-27 CPU2 启动入口、分阶段故障与停机诊断

| CPU2-P4-01 上电验证 | 主机软件证据 |
| --- | --- |
| 正常入口和错误传播 | [正常顺序](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-main-startup-20261127-r1/native/normal/full-report.html#TestCase_42_CORE_MAIN_BOOT_NORMAL>) · [时钟配置失败](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-main-startup-20261127-r1/native/normal/full-report.html#TestCase_46_CORE_MAIN_BOOT_CLOCK_CONFIG_ERROR>) · [USART1 初始化前抑制日志](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-main-startup-20261127-r1/native/normal/full-report.html#TestCase_49_CORE_MAIN_BOOT_FAIL_MX_ADC1_INIT>) |
| 失败阶段诊断 | [就绪后 SPI5 故障](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-main-startup-20261127-r1/native/normal/full-report.html#TestCase_59_CORE_MAIN_BOOT_FAIL_MX_SPI5_INIT>) · [应用初始化故障](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-main-startup-20261127-r1/native/normal/full-report.html#TestCase_66_CORE_MAIN_BOOT_APP_INIT_ERROR>) · [主循环故障](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-main-startup-20261127-r1/native/normal/full-report.html#TestCase_67_CORE_MAIN_BOOT_APP_LOOP_ERROR>) |
| 不可打印上下文 | [ISR](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-main-startup-20261127-r1/native/normal/full-report.html#TestCase_68_CORE_MAIN_BOOT_QUIET_ISR>) · [BASEPRI](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-main-startup-20261127-r1/native/normal/full-report.html#TestCase_70_CORE_MAIN_BOOT_QUIET_BASEPRI>) · [UART 复位状态](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-main-startup-20261127-r1/native/normal/full-report.html#TestCase_73_CORE_MAIN_BOOT_QUIET_UART_RESET>) |

本轮验证调用顺序、故障处理和日志格式，实体中断时序、外设状态及整机安全动作待台架验证。 [32 条逐例证据](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-main-startup-20261127-r1/requirement-case-trace.json>)

## 2026-11-27 CPU2 CRC 初始化与全局 MSP

本批补充 CRC 外设初始化与启动错误交付的主机证据。真实 CPU2 初始化代码与 STM32 HAL 初始化、停用函数共同执行，CRC 寄存器与 RCC 寄存器由主机内存承接。故障注入通过独立 HAL 返回端口实施。持久化业务的 CRC 数值及设备时钟、寄存器实际副作用继续沿用各自的用例和台架任务。

| 关联 | 核对内容 | VectorCAST 原生证据 |
| --- | --- | --- |
| SWSR-DSM-044 前置条件 | 指定 CRC 实例，开启时钟，句柄进入 READY 并解锁 | [CORE_CRC_MSP_COLD_INIT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-crc-msp-startup-20261127-r1/native/normal/full-report.html#TestCase_74_CORE_CRC_MSP_COLD_INIT>) |
| SWSR-DSM-044 前置条件 | READY 句柄沿用现有锁状态，避免重新调用底层 MSP | [CORE_CRC_MSP_READY_INIT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-crc-msp-startup-20261127-r1/native/normal/full-report.html#TestCase_75_CORE_CRC_MSP_READY_INIT>) |
| SWSR-DSM-053 局部证据 | HAL 返回错误时调用启动错误出口一次 | [CORE_CRC_MSP_HAL_INIT_REJECTED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-crc-msp-startup-20261127-r1/native/normal/full-report.html#TestCase_76_CORE_CRC_MSP_HAL_INIT_REJECTED>) |
| CRC 驱动接口 | 写入复位位、清 IDR、关闭 CRC 时钟、句柄复位并解锁 | [CORE_CRC_MSP_TEARDOWN](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-crc-msp-startup-20261127-r1/native/normal/full-report.html#TestCase_77_CORE_CRC_MSP_TEARDOWN>) |
| CRC 驱动接口 | 忙时拒绝停用，时钟、锁和寄存器保持原值 | [CORE_CRC_MSP_BUSY_TEARDOWN](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-crc-msp-startup-20261127-r1/native/normal/full-report.html#TestCase_78_CORE_CRC_MSP_BUSY_TEARDOWN>) |
| CRC 驱动接口 | HAL 初始化和停用拒绝空句柄 | [CORE_CRC_MSP_NULL_HAL_HANDLE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-crc-msp-startup-20261127-r1/native/normal/full-report.html#TestCase_79_CORE_CRC_MSP_NULL_HAL_HANDLE>) |
| CRC 驱动接口 | 外来实例无法改变目标 CRC 时钟门控 | [CORE_CRC_MSP_FOREIGN_MSP_INSTANCE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-crc-msp-startup-20261127-r1/native/normal/full-report.html#TestCase_80_CORE_CRC_MSP_FOREIGN_MSP_INSTANCE>) |
| 启动配置 | 开启 PWR 与 SYSCFG 时钟后设置 PendSV 优先级 15 和子优先级 0 | [CORE_CRC_MSP_GLOBAL_MSP_COLD](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-crc-msp-startup-20261127-r1/native/normal/full-report.html#TestCase_81_CORE_CRC_MSP_GLOBAL_MSP_COLD>) |
| 启动配置 | 重复初始化时保持已使能时钟及无关位 | [CORE_CRC_MSP_GLOBAL_MSP_ALREADY_ENABLED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-crc-msp-startup-20261127-r1/native/normal/full-report.html#TestCase_82_CORE_CRC_MSP_GLOBAL_MSP_ALREADY_ENABLED>) |

## 2026-11-27 SWSR-DSM-033 FRAM 分块服务拒绝

关联 SWSR-DSM-033 的安全归还和故障后恢复。所有场景均核对当前 RAM 无发布、原票查询清零和拒绝后不再触发存储访问。

| 逐例核对内容 | 原生证据 |
| --- | --- |
| 第一次写之前拒绝，归还写票，旧序号 1 有效，未写入新槽 | [FRAM_SERVICE_DENIED_BEFORE_INVALIDATION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-journal-service-denials-20261127-r1/native/full-report.html#TestCase_28_FRAM_SERVICE_DENIED_BEFORE_INVALIDATION>) |
| 正文部分写入后拒绝，归还写票，旧序号 1 有效，标记未封存 | [FRAM_SERVICE_DENIED_AFTER_FIRST_STAGED_WRITE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-journal-service-denials-20261127-r1/native/full-report.html#TestCase_29_FRAM_SERVICE_DENIED_AFTER_FIRST_STAGED_WRITE>) |
| 封存前回读被拒绝，归还读票，旧序号 1 有效 | [FRAM_SERVICE_DENIED_DURING_STAGED_READBACK](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-journal-service-denials-20261127-r1/native/full-report.html#TestCase_30_FRAM_SERVICE_DENIED_DURING_STAGED_READBACK>) |
| 封存前无在用票，拒绝后不进入栅栏，旧序号 1 有效 | [FRAM_SERVICE_DENIED_BEFORE_FIRST_FENCE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-journal-service-denials-20261127-r1/native/full-report.html#TestCase_31_FRAM_SERVICE_DENIED_BEFORE_FIRST_FENCE>) |
| 封存后回读另一槽被拒绝，归还读票并退出栅栏，重启可读序号 2 | [FRAM_SERVICE_DENIED_DURING_OTHER_SLOT_READBACK](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-journal-service-denials-20261127-r1/native/full-report.html#TestCase_32_FRAM_SERVICE_DENIED_DURING_OTHER_SLOT_READBACK>) |
| 封存后回读当前槽前缀被拒绝，归还读票并退出栅栏，重启可读序号 2 | [FRAM_SERVICE_DENIED_DURING_CLOSED_PREFIX_READBACK](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-journal-service-denials-20261127-r1/native/full-report.html#TestCase_33_FRAM_SERVICE_DENIED_DURING_CLOSED_PREFIX_READBACK>) |
| 第二次栅栏前无在用票，拒绝后退出栅栏，重启可读序号 2 | [FRAM_SERVICE_DENIED_BEFORE_SECOND_FENCE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-journal-service-denials-20261127-r1/native/full-report.html#TestCase_34_FRAM_SERVICE_DENIED_BEFORE_SECOND_FENCE>) |

## 2026-11-27 SWSR-DSM-033 协调器分块服务回调

关联 SWSR-DSM-033 的局部软件证据。真实协调器函数执行，时钟、独立电源禁止和 AO 维护边界由主机控制。

| 实测场景 | VectorCAST 原生证据 |
| --- | --- |
| 空上下文执行失败 | [RECOVERY_SERVICE_NULL_CONTEXT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-service-20261127-r1/native-r2/full-report.html#TestCase_106_RECOVERY_SERVICE_NULL_CONTEXT>) |
| 首故障保留，未执行 AO 维护 | [RECOVERY_SERVICE_EXISTING_FAULT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-service-20261127-r1/native-r2/full-report.html#TestCase_107_RECOVERY_SERVICE_EXISTING_FAULT>) |
| 独立电源禁止保持，未执行 AO 维护 | [RECOVERY_SERVICE_INDEPENDENT_POWER_INHIBIT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-service-20261127-r1/native-r2/full-report.html#TestCase_108_RECOVERY_SERVICE_INDEPENDENT_POWER_INHIBIT>) |
| 首次时间读取到保留值，拒绝服务 | [RECOVERY_SERVICE_INITIAL_CLOCK_INVALID](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-service-20261127-r1/native-r2/full-report.html#TestCase_109_RECOVERY_SERVICE_INITIAL_CLOCK_INVALID>) |
| 首次时间倒退，保留上次时间并拒绝服务 | [RECOVERY_SERVICE_INITIAL_CLOCK_ROLLBACK](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-service-20261127-r1/native-r2/full-report.html#TestCase_110_RECOVERY_SERVICE_INITIAL_CLOCK_ROLLBACK>) |
| 未持有输出时通过，不调用维护 | [RECOVERY_SERVICE_IDLE_WITH_NO_OUTPUT_HELD](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-service-20261127-r1/native-r2/full-report.html#TestCase_111_RECOVERY_SERVICE_IDLE_WITH_NO_OUTPUT_HELD>) |
| 恢复期达到原截止，拒绝 | [RECOVERY_SERVICE_RESTORE_EXACT_DEADLINE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-service-20261127-r1/native-r2/full-report.html#TestCase_112_RECOVERY_SERVICE_RESTORE_EXACT_DEADLINE>) |
| 普通资源就绪期超过原截止，拒绝 | [RECOVERY_SERVICE_ORDINARY_READY_AFTER_DEADLINE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-service-20261127-r1/native-r2/full-report.html#TestCase_113_RECOVERY_SERVICE_ORDINARY_READY_AFTER_DEADLINE>) |
| 提交期达到原截止，拒绝 | [RECOVERY_SERVICE_COMMIT_EXACT_DEADLINE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-service-20261127-r1/native-r2/full-report.html#TestCase_114_RECOVERY_SERVICE_COMMIT_EXACT_DEADLINE>) |
| 尚未升格的预约达到原截止，拒绝 | [RECOVERY_SERVICE_UNPROMOTED_RESERVATION_EXACT_DEADLINE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-service-20261127-r1/native-r2/full-report.html#TestCase_115_RECOVERY_SERVICE_UNPROMOTED_RESERVATION_EXACT_DEADLINE>) |
| 已升格走活动票维护，传入原票及代次 | [RECOVERY_SERVICE_PROMOTED_USES_ACTIVITY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-service-20261127-r1/native-r2/full-report.html#TestCase_116_RECOVERY_SERVICE_PROMOTED_USES_ACTIVITY>) |
| 授予尚未完成时以原预约维护 | [RECOVERY_SERVICE_GRANT_IN_PROGRESS_USES_RESERVATION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-service-20261127-r1/native-r2/full-report.html#TestCase_117_RECOVERY_SERVICE_GRANT_IN_PROGRESS_USES_RESERVATION>) |
| 未升格时以原预约维护 | [RECOVERY_SERVICE_UNPROMOTED_USES_RESERVATION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-service-20261127-r1/native-r2/full-report.html#TestCase_118_RECOVERY_SERVICE_UNPROMOTED_USES_RESERVATION>) |
| 活动票输出维护失败，立即拒绝 | [RECOVERY_SERVICE_OUTPUT_ACTIVITY_FAILURE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-service-20261127-r1/native-r2/full-report.html#TestCase_119_RECOVERY_SERVICE_OUTPUT_ACTIVITY_FAILURE>) |
| 预约输出维护失败，立即拒绝 | [RECOVERY_SERVICE_OUTPUT_HANDOVER_FAILURE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-service-20261127-r1/native-r2/full-report.html#TestCase_120_RECOVERY_SERVICE_OUTPUT_HANDOVER_FAILURE>) |
| 维护成功后时钟倒退，保留上次时间并拒绝 | [RECOVERY_SERVICE_FINAL_CLOCK_ROLLBACK](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-service-20261127-r1/native-r2/full-report.html#TestCase_121_RECOVERY_SERVICE_FINAL_CLOCK_ROLLBACK>) |
| 维护成功后时钟为保留值，拒绝 | [RECOVERY_SERVICE_FINAL_CLOCK_INVALID](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-service-20261127-r1/native-r2/full-report.html#TestCase_122_RECOVERY_SERVICE_FINAL_CLOCK_INVALID>) |


## 2026-11-27 SWSR-DSM-033 AO 维护期间跨越分块服务截止

SWSR-DSM-033 局部软件证据。首次时间 100 ms，原截止 110 ms，第二次时间来自 AO 完成后的时钟。0 表示成功，3 表示拒绝。

| 维护身份 | 完成时间 | 预期 | 实测 | 原生结果 |
| --- | ---: | ---: | ---: | --- |
| 活动票 | 109 ms | 0 | 0 | 通过 · [RECOVERY_DEADLINE_ACTIVITY_JUST_BEFORE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-service-deadline-20261127-r1/native/full-report.html#TestCase_123_RECOVERY_DEADLINE_ACTIVITY_JUST_BEFORE>) |
| 活动票 | 110 ms | 3 | 0 | 失配 · [RECOVERY_DEADLINE_ACTIVITY_AT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-service-deadline-20261127-r1/native/full-report.html#TestCase_124_RECOVERY_DEADLINE_ACTIVITY_AT>) |
| 活动票 | 111 ms | 3 | 0 | 失配 · [RECOVERY_DEADLINE_ACTIVITY_AFTER](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-service-deadline-20261127-r1/native/full-report.html#TestCase_125_RECOVERY_DEADLINE_ACTIVITY_AFTER>) |
| 未升格预约 | 109 ms | 0 | 0 | 通过 · [RECOVERY_DEADLINE_RESERVATION_JUST_BEFORE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-service-deadline-20261127-r1/native/full-report.html#TestCase_126_RECOVERY_DEADLINE_RESERVATION_JUST_BEFORE>) |
| 未升格预约 | 110 ms | 3 | 0 | 失配 · [RECOVERY_DEADLINE_RESERVATION_AT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-service-deadline-20261127-r1/native/full-report.html#TestCase_127_RECOVERY_DEADLINE_RESERVATION_AT>) |
| 未升格预约 | 111 ms | 3 | 0 | 失配 · [RECOVERY_DEADLINE_RESERVATION_AFTER](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-service-deadline-20261127-r1/native/full-report.html#TestCase_128_RECOVERY_DEADLINE_RESERVATION_AFTER>) |


## 2026-11-27 SWSR-DSM-033 分块服务截止候选复验

相同活动和预约截止均为 110 ms。候选在 AO 维护成功且正常读取时钟后重新核对入口时捕获的原截止。两个 109 ms 正常对照仍通过。

| 维护身份 | 第二次时间 | 现行返回 | 候选返回 | 原生证据 |
| --- | ---: | ---: | ---: | --- |
| 活动票 | 110 ms | 0 | 3 | [RECOVERY_DEADLINE_ACTIVITY_AT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-deadline-replay-20261127-r1/native-r2/full-report.html#TestCase_124_RECOVERY_DEADLINE_ACTIVITY_AT>) |
| 活动票 | 111 ms | 0 | 3 | [RECOVERY_DEADLINE_ACTIVITY_AFTER](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-deadline-replay-20261127-r1/native-r2/full-report.html#TestCase_125_RECOVERY_DEADLINE_ACTIVITY_AFTER>) |
| 未升格预约 | 110 ms | 0 | 3 | [RECOVERY_DEADLINE_RESERVATION_AT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-deadline-replay-20261127-r1/native-r2/full-report.html#TestCase_127_RECOVERY_DEADLINE_RESERVATION_AT>) |
| 未升格预约 | 111 ms | 0 | 3 | [RECOVERY_DEADLINE_RESERVATION_AFTER](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-deadline-replay-20261127-r1/native-r2/full-report.html#TestCase_128_RECOVERY_DEADLINE_RESERVATION_AFTER>) |


## 2026-11-27 SWSR-DSM-033 联合候选逐例复验

单独接入截止修正后仍失败的五条原用例，在同时接入受限临界区恢复候选后均通过。联合执行仍使用相同的 128 条定义。

| 原用例 | 本轮匹配预期的原失配项 | 结果 |
| --- | ---: | --- |
| [RECOVERY_FINAL_NO_AO_MAINTENANCE_WITH_VALID_PUBLICATION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-combined-20261127-r1/native-r4/full-report.html#TestCase_68_RECOVERY_FINAL_NO_AO_MAINTENANCE_WITH_VALID_PUBLICATION>) | 19 | 通过 |
| [RECOVERY_FINAL_RESTORE_ALREADY_MASKED_PRIMASK](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-combined-20261127-r1/native-r4/full-report.html#TestCase_71_RECOVERY_FINAL_RESTORE_ALREADY_MASKED_PRIMASK>) | 20 | 通过 |
| [RECOVERY_FINAL_RETIRE_ORIGINAL_TICKET_BEFORE_ENGINE_RAM](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-combined-20261127-r1/native-r4/full-report.html#TestCase_72_RECOVERY_FINAL_RETIRE_ORIGINAL_TICKET_BEFORE_ENGINE_RAM>) | 20 | 通过 |
| [RECOVERY_PRESEAL_MATCHED_PROOF_ACROSS_NORMAL_AND_MASKED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-combined-20261127-r1/native-r4/full-report.html#TestCase_88_RECOVERY_PRESEAL_MATCHED_PROOF_ACROSS_NORMAL_AND_MASKED>) | 4 | 通过 |
| [RECOVERY_PRESEAL_MATCHED_RECOVERY_PREPARES_BOTH_GATES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-combined-20261127-r1/native-r4/full-report.html#TestCase_89_RECOVERY_PRESEAL_MATCHED_RECOVERY_PREPARES_BOTH_GATES>) | 10 | 通过 |

- [原生报告与归档索引](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-recovery-combined-20261127-r1/combined-candidate-evidence.json>)


## 2026-11-27 CPU2 TIM1 初始化错误出口补测

依次在真实 TIM1 初始化调用处从 HAL 端返回 HAL_ERROR，核对设备和参数、已发生调用顺序、禁止后续调用以及进入一次主机错误出口。板上启动停机另行验证。

| 注入点 | tim.c 行号 | 比较项 | 原生结果 |
| --- | ---: | ---: | --- |
| HAL_TIM_Base_Init | 52 | 30 | [CORE_INIT_TIM1_BASE_ERROR](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-tim-dac-coverage-20261127-r1/tim1/normal/full-report.html#TestCase_83_CORE_INIT_TIM1_BASE_ERROR>) |
| HAL_TIM_ConfigClockSource | 57 | 30 | [CORE_INIT_TIM1_CLOCK_ERROR](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-tim-dac-coverage-20261127-r1/tim1/normal/full-report.html#TestCase_84_CORE_INIT_TIM1_CLOCK_ERROR>) |
| HAL_TIMEx_MasterConfigSynchronization | 63 | 30 | [CORE_INIT_TIM1_SYNC_ERROR](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-tim-dac-coverage-20261127-r1/tim1/normal/full-report.html#TestCase_85_CORE_INIT_TIM1_SYNC_ERROR>) |

- [覆盖计数及输入身份](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-tim-dac-coverage-20261127-r1/coverage-and-requirement-trace.json>)


## 2026-11-27 SWSR-DSM-012 SSC1 控制响应验收与应用时钟

同一份 SSC1 HELLO 响应在 1100 ms 收完。测试用真实应用时钟回调取得解码完成时刻。以下七条在普通版与工程版均通过。主机模拟 HAL 和传输端口。

| 验证条件 | 原生结果 |
| --- | --- |
| 截止前 3999 ms | [普通版](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-app-clock-20261127-r1/d3/full-report.html#TestCase_13_APP_SSC1_CLOCK_BEFORE>) · [工程版](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-app-clock-20261127-r1/e/full-report.html#TestCase_9_APP_SSC1_CLOCK_BEFORE>) |
| 恰达 4000 ms | [普通版](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-app-clock-20261127-r1/d3/full-report.html#TestCase_14_APP_SSC1_CLOCK_EQUAL>) · [工程版](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-app-clock-20261127-r1/e/full-report.html#TestCase_10_APP_SSC1_CLOCK_EQUAL>) |
| 超过至 4001 ms | [普通版](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-app-clock-20261127-r1/d3/full-report.html#TestCase_15_APP_SSC1_CLOCK_AFTER>) · [工程版](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-app-clock-20261127-r1/e/full-report.html#TestCase_11_APP_SSC1_CLOCK_AFTER>) |
| 验收时钟早于末字节 | [普通版](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-app-clock-20261127-r1/d3/full-report.html#TestCase_16_APP_SSC1_CLOCK_BACKWARD>) · [工程版](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-app-clock-20261127-r1/e/full-report.html#TestCase_12_APP_SSC1_CLOCK_BACKWARD>) |
| 应用时钟不可用 | [普通版](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-app-clock-20261127-r1/d3/full-report.html#TestCase_17_APP_SSC1_CLOCK_INVALID>) · [工程版](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-app-clock-20261127-r1/e/full-report.html#TestCase_13_APP_SSC1_CLOCK_INVALID>) |
| CRC 损坏 | [普通版](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-app-clock-20261127-r1/d3/full-report.html#TestCase_18_APP_SSC1_CLOCK_BAD_CRC>) · [工程版](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-app-clock-20261127-r1/e/full-report.html#TestCase_14_APP_SSC1_CLOCK_BAD_CRC>) |
| 初始化拒绝后时钟未绑定 | [普通版](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-app-clock-20261127-r1/d3/full-report.html#TestCase_20_APP_SSC1_CLOCK_BINDING_REJECTED>) · [工程版](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-app-clock-20261127-r1/e/full-report.html#TestCase_16_APP_SSC1_CLOCK_BINDING_REJECTED>) |

- [逐例归档](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-app-clock-20261127-r1/ssc1-clock-evidence.json>) · [普通帧及诊断帧的独立发布边界](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-app-clock-20261127-r1/publication-boundary-reuse.json>)


## 2026-11-27 SWSR-DSM-022、041 安全输入快照线格式和新鲜度

以同一份冻结快照、同一回执和液位频率作为基准。成功返回 0，负载拒绝返回 5，到期返回 7。所有拒绝按已定判据清零输出。

| 观测条件 | 预期返回 | 原生证据 |
| --- | ---: | --- |
| 0x02 环路 00 | 0 | [SNAPSHOT_WIRE_LEGACY_LOOP_00](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-snapshot-current-20261127-r1/native-r2/full-report.html#TestCase_91_SNAPSHOT_WIRE_LEGACY_LOOP_00>) |
| 0x02 环路 01 | 5 | [SNAPSHOT_WIRE_LEGACY_LOOP_01](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-snapshot-current-20261127-r1/native-r2/full-report.html#TestCase_92_SNAPSHOT_WIRE_LEGACY_LOOP_01>) |
| SSC1 环路 00 | 0 | [SNAPSHOT_WIRE_SSC1_LOOP_00](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-snapshot-current-20261127-r1/native-r2/full-report.html#TestCase_93_SNAPSHOT_WIRE_SSC1_LOOP_00>) |
| SSC1 环路 01 | 0 | [SNAPSHOT_WIRE_SSC1_LOOP_01](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-snapshot-current-20261127-r1/native-r2/full-report.html#TestCase_94_SNAPSHOT_WIRE_SSC1_LOOP_01>) |
| SSC1 环路 10 | 5 | [SNAPSHOT_WIRE_SSC1_LOOP_10](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-snapshot-current-20261127-r1/native-r2/full-report.html#TestCase_95_SNAPSHOT_WIRE_SSC1_LOOP_10>) |
| SSC1 环路 11 | 5 | [SNAPSHOT_WIRE_SSC1_LOOP_11](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-snapshot-current-20261127-r1/native-r2/full-report.html#TestCase_96_SNAPSHOT_WIRE_SSC1_LOOP_11>) |
| SSC1 环路 01 与供电异常 | 5 | [SNAPSHOT_WIRE_SSC1_LOOP_01_POWER_FAULT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-snapshot-current-20261127-r1/native-r2/full-report.html#TestCase_97_SNAPSHOT_WIRE_SSC1_LOOP_01_POWER_FAULT>) |
| 失效前 1 ms | 0 | [SNAPSHOT_WIRE_SSC1_LOOP_01_FRESH_BEFORE_EXPIRY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-snapshot-current-20261127-r1/native-r2/full-report.html#TestCase_98_SNAPSHOT_WIRE_SSC1_LOOP_01_FRESH_BEFORE_EXPIRY>) |
| 到达失效时刻 | 7 | [SNAPSHOT_WIRE_SSC1_LOOP_01_EXACT_EXPIRY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-snapshot-current-20261127-r1/native-r2/full-report.html#TestCase_99_SNAPSHOT_WIRE_SSC1_LOOP_01_EXACT_EXPIRY>) |

- [逐项证据](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-input-snapshot-current-20261127-r1/projection-evidence.json>)


## 2026-11-27 SWSR-DSM-025 继电器目标与反馈掩码

依据现行软件值接口核对逻辑目标、预期线圈和 NC/NO 电平及缺失或不符反馈。全部参与组合和首轮结果见证据包。四路安全测量准入继续沿用独立验收。

| 观测 | 原生证据 |
| --- | --- |
| 全关闭 | [CURRENT_TARGETS_PROCESS_MASK_00](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-targets-current-20261127-r1/native-r2/full-report.html#TestCase_205_CURRENT_TARGETS_PROCESS_MASK_00>) |
| 混合通道 | [CURRENT_TARGETS_PROCESS_MASK_09](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-targets-current-20261127-r1/native-r2/full-report.html#TestCase_214_CURRENT_TARGETS_PROCESS_MASK_09>) |
| 四路参与 | [CURRENT_TARGETS_PROCESS_MASK_0F](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-targets-current-20261127-r1/native-r2/full-report.html#TestCase_220_CURRENT_TARGETS_PROCESS_MASK_0F>) |
| 未就绪参与通道报警 | [CURRENT_TARGETS_UNREADY_MASK_0A](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-targets-current-20261127-r1/native-r2/full-report.html#TestCase_199_CURRENT_TARGETS_UNREADY_MASK_0A>) |
| 故障参与通道报警 | [CURRENT_TARGETS_FAULT_MASK_0A](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-targets-current-20261127-r1/native-r2/full-report.html#TestCase_231_CURRENT_TARGETS_FAULT_MASK_0A>) |
| 失败优先且保留缺失 | [CURRENT_TARGETS_FEEDBACK_MISMATCH_BEFORE_UNAVAILABLE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-targets-current-20261127-r1/native-r2/full-report.html#TestCase_238_CURRENT_TARGETS_FEEDBACK_MISMATCH_BEFORE_UNAVAILABLE>) |
| 关闭通道反馈忽略 | [CURRENT_TARGETS_FEEDBACK_AVAILABLE_BUT_DISABLED_CONTACTS_IGNORED](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-targets-current-20261127-r1/native-r2/full-report.html#TestCase_241_CURRENT_TARGETS_FEEDBACK_AVAILABLE_BUT_DISABLED_CONTACTS_IGNORED>) |

- [53 条用例逐项追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-targets-current-20261127-r1/current-targets-evidence.json>)


## 2026-11-27 SWSR-DSM-021、025 继电器 GPIO 访问与触点反馈

工程版现行继电器代码经过主机 GPIO 端口替身验证。真实 Profile 两例均拒绝，写端不访问 GPIO，读端不覆盖调用者已有触点快照。表中其他特定分支使用主机模拟许可。台架仍需核对实体触点、时间窗和最终安全动作。

| 观测 | 原生证据 |
| --- | --- |
| 真实 Profile 拒绝部分参与 | [CURRENT_RELAY_GPIO_REAL_PROFILE_REFUSES_05](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-gpio-current-20261127-r1/native-r3/full-report.html#TestCase_49_CURRENT_RELAY_GPIO_REAL_PROFILE_REFUSES_05>) |
| 真实 Profile 拒绝四路参与 | [CURRENT_RELAY_GPIO_REAL_PROFILE_REFUSES_0F](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-gpio-current-20261127-r1/native-r3/full-report.html#TestCase_50_CURRENT_RELAY_GPIO_REAL_PROFILE_REFUSES_0F>) |
| 只访问第 2、4 路并按路读取 NC、NO | [CURRENT_RELAY_GPIO_PARTICIPATION_0A](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-gpio-current-20261127-r1/native-r3/full-report.html#TestCase_41_CURRENT_RELAY_GPIO_PARTICIPATION_0A>) |
| 恢复请求只允许触点读取 | [CURRENT_RELAY_GPIO_RECOVERY_READ_ONLY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-gpio-current-20261127-r1/native-r3/full-report.html#TestCase_52_CURRENT_RELAY_GPIO_RECOVERY_READ_ONLY>) |
| 撤权后不开始 GPIO 访问 | [CURRENT_RELAY_GPIO_AUTHORITY_REVOKED_BEFORE_FIRST_PIN](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-gpio-current-20261127-r1/native-r3/full-report.html#TestCase_56_CURRENT_RELAY_GPIO_AUTHORITY_REVOKED_BEFORE_FIRST_PIN>) |
| 第二路前到期，只出现第一路访问 | [CURRENT_RELAY_GPIO_DEADLINE_AT_CHECK_3](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-gpio-current-20261127-r1/native-r3/full-report.html#TestCase_54_CURRENT_RELAY_GPIO_DEADLINE_AT_CHECK_3>) |
| 最终检查到期，不发布成功时间或触点快照 | [CURRENT_RELAY_GPIO_DEADLINE_AT_CHECK_4](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-gpio-current-20261127-r1/native-r3/full-report.html#TestCase_55_CURRENT_RELAY_GPIO_DEADLINE_AT_CHECK_4>) |

- [全部 27 条逐项追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-gpio-current-20261127-r1/relay-gpio-traceability.json>)

## 2026-11-27 SWSR-DSM-025 输出反馈身份和只读诊断

实测局部输出事实判定与端口诊断读回。动作完成和真实输出仍需集成及台架证据。

| 场景 | 预期 | 原生结果 |
| --- | --- | --- |
| 恰在动作开始 | 接受 | [CURRENT_FACT_AT_ACTION_START](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-facts-basis-20261127-r1/native-r2/full-report.html#TestCase_32_CURRENT_FACT_AT_ACTION_START>) |
| 恰在当前时刻 | 接受 | [CURRENT_FACT_AT_NOW](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-facts-basis-20261127-r1/native-r2/full-report.html#TestCase_33_CURRENT_FACT_AT_NOW>) |
| 活动代次不符 | 拒绝 | [CURRENT_FACT_ACTIVITY_MISMATCH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-facts-basis-20261127-r1/native-r2/full-report.html#TestCase_34_CURRENT_FACT_ACTIVITY_MISMATCH>) |
| 权限代次不符 | 拒绝 | [CURRENT_FACT_AUTHORITY_MISMATCH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-facts-basis-20261127-r1/native-r2/full-report.html#TestCase_35_CURRENT_FACT_AUTHORITY_MISMATCH>) |
| 动作编号不符 | 拒绝 | [CURRENT_FACT_ACTION_MISMATCH](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-facts-basis-20261127-r1/native-r2/full-report.html#TestCase_36_CURRENT_FACT_ACTION_MISMATCH>) |
| 早于动作开始 | 拒绝 | [CURRENT_FACT_BEFORE_ACTION](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-facts-basis-20261127-r1/native-r2/full-report.html#TestCase_37_CURRENT_FACT_BEFORE_ACTION>) |
| 晚于当前时刻 | 拒绝 | [CURRENT_FACT_AFTER_NOW](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-facts-basis-20261127-r1/native-r2/full-report.html#TestCase_38_CURRENT_FACT_AFTER_NOW>) |
| 恰达动作截止 | 拒绝 | [CURRENT_FACT_AT_DEADLINE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-facts-basis-20261127-r1/native-r2/full-report.html#TestCase_39_CURRENT_FACT_AT_DEADLINE>) |
| 读回目标为空 | 拒绝 | [CURRENT_DIAG_NULL](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-facts-basis-20261127-r1/native-r2/full-report.html#TestCase_40_CURRENT_DIAG_NULL>) |
| 端口未绑定 | 拒绝并清除旧值 | [CURRENT_DIAG_UNBOUND_ZEROES](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-facts-basis-20261127-r1/native-r2/full-report.html#TestCase_41_CURRENT_DIAG_UNBOUND_ZEROES>) |
| 端口已绑定 | 返回已保存诊断 | [CURRENT_DIAG_BOUND_COPIES_STATUS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-facts-basis-20261127-r1/native-r2/full-report.html#TestCase_42_CURRENT_DIAG_BOUND_COPIES_STATUS>) |

- [输入和实际比较](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-output-facts-basis-20261127-r1/output-facts-traceability.json>)

## 2026-11-27 SWSR-DSM-032 UART6 控制窗口静默确认

下列证据来自工程版现行 UART6 函数。时间和接收事件由主机控制，关联 STOP 退出期间的链路静默判断。正常切换、物理总线和重新启动普通测量的时序另行验收。

| 条件 | 预期 | 原生用例 |
| --- | --- | --- |
| 空闲 4 ms | 忙 | [CURRENT_UART6_IDLE_WINDOW_MINUS_1](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-idle-current-20261127-r1/native-r1/full-report.html#TestCase_38_CURRENT_UART6_IDLE_WINDOW_MINUS_1>) |
| 空闲 5 ms | 通过 | [CURRENT_UART6_IDLE_WINDOW_EXACT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-idle-current-20261127-r1/native-r1/full-report.html#TestCase_39_CURRENT_UART6_IDLE_WINDOW_EXACT>) |
| 半帧仍待接收 | 忙 | [CURRENT_UART6_IDLE_PARTIAL_FRAME_WAITING](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-idle-current-20261127-r1/native-r1/full-report.html#TestCase_43_CURRENT_UART6_IDLE_PARTIAL_FRAME_WAITING>) |
| RXNE 指示未处理字节 | 忙 | [CURRENT_UART6_IDLE_HARDWARE_RXNE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-idle-current-20261127-r1/native-r1/full-report.html#TestCase_45_CURRENT_UART6_IDLE_HARDWARE_RXNE>) |
| STOP 更新收发时刻后仅 4 ms | 忙 | [CURRENT_UART6_IDLE_STOP_ACK_LATER_BYTE_MINUS_1](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-idle-current-20261127-r1/native-r1/full-report.html#TestCase_46_CURRENT_UART6_IDLE_STOP_ACK_LATER_BYTE_MINUS_1>) |
| STOP 更新收发时刻后恰达 5 ms | 通过 | [CURRENT_UART6_IDLE_STOP_ACK_LATER_BYTE_EXACT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-idle-current-20261127-r1/native-r1/full-report.html#TestCase_47_CURRENT_UART6_IDLE_STOP_ACK_LATER_BYTE_EXACT>) |
| 核权到临界区间收到字节 | 忙 | [CURRENT_UART6_IDLE_BYTE_BETWEEN_AUTHORITY_AND_LOCK](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-idle-current-20261127-r1/native-r1/full-report.html#TestCase_59_CURRENT_UART6_IDLE_BYTE_BETWEEN_AUTHORITY_AND_LOCK>) |
| 核权到临界区间锁存故障 | 状态错误 | [CURRENT_UART6_IDLE_FAULT_BETWEEN_AUTHORITY_AND_LOCK](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-idle-current-20261127-r1/native-r1/full-report.html#TestCase_60_CURRENT_UART6_IDLE_FAULT_BETWEEN_AUTHORITY_AND_LOCK>) |

- [全部逐例结果和固定输入](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-idle-current-20261127-r1/uart6-idle-case-traceability.json>)

## 2026-11-27 SWSR-DSM-032 UART6 STOP 应答至资源释放

工程版现行 UART6 与帧解码同一主机映像实跑，实际所有权模块验证释放。以下测试夹具编排公开调用，应用任务调度、重新启动普通测量及实体时序仍按原计划验证。

| 场景 | 原生结果 |
| --- | --- |
| 正确应答、5 ms 帧间静默和 700 ms 归还 | [CURRENT_STOP_CHAIN_CLEAN_FULL_EXIT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-stop-current-20261127-r1/native-r1/full-report.html#TestCase_44_CURRENT_STOP_CHAIN_CLEAN_FULL_EXIT>) |
| CRC 失配拒绝进入静默观察 | [CURRENT_STOP_CHAIN_BAD_CRC](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-stop-current-20261127-r1/native-r1/full-report.html#TestCase_45_CURRENT_STOP_CHAIN_BAD_CRC>) |
| CRC 合格但事务号错误 | [CURRENT_STOP_CHAIN_WRONG_SEQUENCE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-stop-current-20261127-r1/native-r1/full-report.html#TestCase_46_CURRENT_STOP_CHAIN_WRONG_SEQUENCE>) |
| 归还时 RXNE 仍置位，保留所有权 | [CURRENT_STOP_CHAIN_RXNE_AT_RELEASE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-stop-current-20261127-r1/native-r1/full-report.html#TestCase_47_CURRENT_STOP_CHAIN_RXNE_AT_RELEASE>) |
| 恰达释放截止，保留所有权 | [CURRENT_STOP_CHAIN_RELEASE_AT_DEADLINE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-stop-current-20261127-r1/native-r1/full-report.html#TestCase_48_CURRENT_STOP_CHAIN_RELEASE_AT_DEADLINE>) |
| 中止接收超时，锁存并保留所有权 | [CURRENT_STOP_CHAIN_HAL_ABORT_TIMEOUT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-stop-current-20261127-r1/native-r1/full-report.html#TestCase_49_CURRENT_STOP_CHAIN_HAL_ABORT_TIMEOUT>) |
| 等待静默时再次收到字节，拒绝释放 | [CURRENT_STOP_CHAIN_BYTE_DURING_SILENCE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-stop-current-20261127-r1/native-r1/full-report.html#TestCase_50_CURRENT_STOP_CHAIN_BYTE_DURING_SILENCE>) |

- [全部现行版用例与固定输入](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-stop-current-20261127-r1/uart6-stop-traceability.json>)

## 2026-11-27 SWSR-DSM-032 现行 UART6 结构覆盖复验

在直接插桩现行 UART6 的映像重新运行已记录的 STOP 联测。保持上一轮固定期待和用例身份。

| 场景 | 现行插桩报告 |
| --- | --- |
| 应答及静默后正常归还 | [CURRENT_STOP_CHAIN_CLEAN_FULL_EXIT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-native-coverage-20261127-r1/native/full-report.html#TestCase_3_CURRENT_STOP_CHAIN_CLEAN_FULL_EXIT>) |
| 设备应答 CRC 错误 | [CURRENT_STOP_CHAIN_BAD_CRC](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-native-coverage-20261127-r1/native/full-report.html#TestCase_1_CURRENT_STOP_CHAIN_BAD_CRC>) |
| 校验合法但事务号错误 | [CURRENT_STOP_CHAIN_WRONG_SEQUENCE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-native-coverage-20261127-r1/native/full-report.html#TestCase_7_CURRENT_STOP_CHAIN_WRONG_SEQUENCE>) |
| 释放恰达截止 | [CURRENT_STOP_CHAIN_RELEASE_AT_DEADLINE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-native-coverage-20261127-r1/native/full-report.html#TestCase_5_CURRENT_STOP_CHAIN_RELEASE_AT_DEADLINE>) |
| 释放时 HAL 超时 | [CURRENT_STOP_CHAIN_HAL_ABORT_TIMEOUT](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-native-coverage-20261127-r1/native/full-report.html#TestCase_4_CURRENT_STOP_CHAIN_HAL_ABORT_TIMEOUT>) |
| 静默期出现额外字节 | [CURRENT_STOP_CHAIN_BYTE_DURING_SILENCE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-native-coverage-20261127-r1/native/full-report.html#TestCase_2_CURRENT_STOP_CHAIN_BYTE_DURING_SILENCE>) |

- [原生结构覆盖数据](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-native-coverage-20261127-r1/native/current-native-coverage.json>)

## 2026-11-27 SWSR-DSM-032 UART6 静默计时和故障观察

使用现行 UART6 原生插桩验证接收后时间重新起算、上下文拒绝和原临界区恢复。这组证据适用于主机模拟的接收接口，板上实际回调时序仍待验证。

| 观察 | 原生用例 |
| --- | --- |
| 上一帧时间晚于当前时间 | [NATIVE_CURRENT_UART6_IDLE_SOURCE_TIMESTAMP_IN_FUTURE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-idle-native-close-20261127-r1/native-r2/full-report.html#TestCase_54_NATIVE_CURRENT_UART6_IDLE_SOURCE_TIMESTAMP_IN_FUTURE>) |
| 中断环境内拒绝 | [NATIVE_CURRENT_UART6_IDLE_DENY_IPSR](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-idle-native-close-20261127-r1/native-r2/full-report.html#TestCase_65_NATIVE_CURRENT_UART6_IDLE_DENY_IPSR>) |
| 进入临界区前到达字节 | [NATIVE_CURRENT_UART6_IDLE_BYTE_BETWEEN_AUTHORITY_AND_LOCK](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-idle-native-close-20261127-r1/native-r2/full-report.html#TestCase_72_NATIVE_CURRENT_UART6_IDLE_BYTE_BETWEEN_AUTHORITY_AND_LOCK>) |
| 进入临界区前锁存故障 | [NATIVE_CURRENT_UART6_IDLE_FAULT_BETWEEN_AUTHORITY_AND_LOCK](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-idle-native-close-20261127-r1/native-r2/full-report.html#TestCase_73_NATIVE_CURRENT_UART6_IDLE_FAULT_BETWEEN_AUTHORITY_AND_LOCK>) |
| 接收回调后 4 ms 仍忙 | [NATIVE_IDLE_REAL_IRQ_REBASE_4MS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-idle-native-close-20261127-r1/native-r2/full-report.html#TestCase_74_NATIVE_IDLE_REAL_IRQ_REBASE_4MS>) |
| 接收回调后 5 ms 通过 | [NATIVE_IDLE_REAL_IRQ_REBASE_5MS](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-idle-native-close-20261127-r1/native-r2/full-report.html#TestCase_75_NATIVE_IDLE_REAL_IRQ_REBASE_5MS>) |

- [25 条用例与故障变体追溯](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-uart6-idle-native-close-20261127-r1/idle-native-traceability.json>)

## 2026-11-27 SWSR-DSM-010 Profile 线格式与注册表现行软件证据

复用 reggap25r1 的 CPU2_PROFILE_REGISTRY。新增 21 条、56 项比较调用现行的 Profile、CRC32C 及 DM4 源码，原 123 条、449 项比较按各自历史源码复跑并逐项一致。原生合并执行 144/144 条、505/505 项通过，目标进程全部正常退出。

| SWSR-DSM-010 子条件 | 现行逐例证据 |
| --- | --- |
| 线格式进入配置摘要，省略格式采用原线格式 | [默认值采用 0x02](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-profile-current-wire-registry-20261127-r1/native-r1/full-report.html#TestCase_124_CURRENT_FMTDEFAULT_CALC>) · [显式 0x02](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-profile-current-wire-registry-20261127-r1/native-r1/full-report.html#TestCase_125_CURRENT_FMT02_CALC>) · [0x03 摘要](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-profile-current-wire-registry-20261127-r1/native-r1/full-report.html#TestCase_126_CURRENT_FMT03_CALC>) |
| 拒绝不支持的线格式，查找输出清空 | [非法格式 0x04](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-profile-current-wire-registry-20261127-r1/native-r1/full-report.html#TestCase_127_CURRENT_FMT04_CALC>) · [查找拒绝非法格式](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-profile-current-wire-registry-20261127-r1/native-r1/full-report.html#TestCase_136_CURRENT_LOOKUP_BAD_FORMAT>) |
| 摘要必须与格式一致，声明准入的契约不得使用零摘要 | [0x03 沿用原摘要时拒绝](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-profile-current-wire-registry-20261127-r1/native-r1/full-report.html#TestCase_130_CURRENT_FMT03_WRONG_CRC>) · [声明准入但摘要为零时拒绝](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-profile-current-wire-registry-20261127-r1/native-r1/full-report.html#TestCase_132_CURRENT_FMT03_ADMITTED_ZERO_CRC>) |
| 歧义或超限注册表拒绝 | [重复键查找](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-profile-current-wire-registry-20261127-r1/native-r1/full-report.html#TestCase_137_CURRENT_LOOKUP_DUPLICATE>) · [目录重复键](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-profile-current-wire-registry-20261127-r1/native-r1/full-report.html#TestCase_139_CURRENT_CATALOG_DUPLICATE>) · [目录超限](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-profile-current-wire-registry-20261127-r1/native-r1/full-report.html#TestCase_140_CURRENT_CATALOG_OVER_LIMIT>) |
| 当前内置 DM4 配置拒绝生产准入，V6.32 候选绑定 0x03 | [真实表拒绝生产查找](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-profile-current-wire-registry-20261127-r1/native-r1/full-report.html#TestCase_142_CURRENT_DM4_STOCK_NO_PRODUCTION>) · [生产目录为空](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-profile-current-wire-registry-20261127-r1/native-r1/full-report.html#TestCase_143_CURRENT_DM4_STOCK_EMPTY_CATALOG>) · [V6.32 候选摘要及准入结果](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-profile-current-wire-registry-20261127-r1/native-r1/full-report.html#TestCase_144_CURRENT_DM4_V632_BOUND>) |

合法准入的正向输入采用受控的测试注册表。真实生产 START、实体链路和批准的生产 Profile 由相应联测及审批记录覆盖。此次现行单元作为支持对象链接，旧源码的 67/68 MC/DC 保留在其原配置，现行源码的原生 MC/DC 待补证。

[28 字节测试向量和独立 CRC 预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-profile-current-wire-registry-20261127-r1/native-r1/expectations.json>) · [运行、输入指纹及逐项记录](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-profile-current-wire-registry-20261127-r1/native-r1/invocation.json>)

## 2026-11-27 配置捕获、SSC1 投影与结果内容的联测追溯

复用 resbind25r1 工作区。13 条现行主机联测通过，另有 37 条历史用例逐项一致。联测调用真实配置暂存、激活和捕获接口，随后读取冻结的 SSC1 观察，执行真实投影、复合输入构造和结果内容检查。测试组将组合的传感器年龄上限设为 14 ms 以验证边界。

| 软件需求子条件 | 用例与实测结论 |
| --- | --- |
| SWSR-DSM-022 未过期可信快照 | [年龄等于上限](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-input-result-chain-20261127-r1/native-r2/full-report.html#TestCase_38_CHAIN_SSC1_MAX_AGE_ACCEPT>)通过，[超出 1 ms](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-input-result-chain-20261127-r1/native-r2/full-report.html#TestCase_39_CHAIN_SSC1_MAX_AGE_PLUS_ONE>)拒绝并清空复合输入。[冻结观察到期前](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-input-result-chain-20261127-r1/native-r2/full-report.html#TestCase_42_CHAIN_MONITOR_EXPIRY_MINUS_ONE>)可形成结果内容，[等于观察到期点](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-input-result-chain-20261127-r1/native-r2/full-report.html#TestCase_43_CHAIN_MONITOR_EXPIRY_EQUAL>)在投影阶段拒绝。 |
| SWSR-DSM-022、042 的运动一致性和停稳边界 | [停稳截止前 1 ms](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-input-result-chain-20261127-r1/native-r2/full-report.html#TestCase_40_CHAIN_STOP_DEADLINE_MINUS_ONE>)通过，[恰达截止](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-input-result-chain-20261127-r1/native-r2/full-report.html#TestCase_41_CHAIN_STOP_DEADLINE_EQUAL>)及[运动双读不一致](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-input-result-chain-20261127-r1/native-r2/full-report.html#TestCase_45_CHAIN_TORN_MOTION_REJECT>)均拒绝。夹具将拒绝后清空的复合输入送入真实结果构造，确认结果内容同样拒绝并清零。 |
| SWSR-DSM-045 参数与安全数据完整性 | [配置反码损坏](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-input-result-chain-20261127-r1/native-r2/full-report.html#TestCase_46_CHAIN_CONFIGURATION_BAD_CRC>)及[激活代次错误](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-input-result-chain-20261127-r1/native-r2/full-report.html#TestCase_47_CHAIN_CONFIGURATION_WRONG_ACTIVATION>)均令配置捕获失败，配置源和测量快照两份输出全零。 |
| SWSR-DSM-047 结果配置绑定与关闭门代次 | [换代后混用旧外层摘要](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-input-result-chain-20261127-r1/native-r2/full-report.html#TestCase_48_CHAIN_CONFIG_SWITCH_OUTER_CRC>)拒绝，两代各自生成的结果内容仍各自有效。[最大合法代次](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-input-result-chain-20261127-r1/native-r2/full-report.html#TestCase_49_CHAIN_LAST_LEGAL_GATE_EPOCH>)通过，[相邻保留代次](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-input-result-chain-20261127-r1/native-r2/full-report.html#TestCase_50_CHAIN_RESERVED_GATE_EPOCH>)拒绝并清零结果。 |

普通 Release 与接口工程 Debug 当前映像均裁掉了本联测中的 SSC1 投影、复合输入构造和结果内容接口。工程 Debug 保留配置捕获入口。本批用于关联主机软件子条件，生产结果发布、目标板通信和实体停稳证据另行验收。 [当前 ARM 链接图与源指纹](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-config-input-result-chain-20261127-r1/linked-firmware-boundary.json>)

## 2026-11-28 SSC1 帧验收至监视撤销和输入投影联测追溯

14 条现行联测各有 27 项比较。时钟与回执身份由测试装置提供，快照代次、读取状态及测量值由真实产品接口生成和核对。

| 软件需求子条件 | 用例与实测结论 |
| --- | --- |
| SWSR-DSM-012、040 帧时限与撤销 | [发布 9 ms](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-monitor-projection-20261127-r1/native-r5/full-report.html#TestCase_154_LIVE_SSC1_PUBLISH_9_MS>)和[接收 110 ms](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-monitor-projection-20261127-r1/native-r5/full-report.html#TestCase_156_LIVE_SSC1_RECEIVE_110_MS>)通过。[发布 10 ms](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-monitor-projection-20261127-r1/native-r5/full-report.html#TestCase_155_LIVE_SSC1_PUBLISH_10_MS>)和[接收 111 ms](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-monitor-projection-20261127-r1/native-r5/full-report.html#TestCase_157_LIVE_SSC1_RECEIVE_111_MS>)拒绝并清除旧快照及下游输出。 |
| SWSR-DSM-012、040 会话和连续性 | [重复序号](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-monitor-projection-20261127-r1/native-r5/full-report.html#TestCase_160_LIVE_SSC1_REPEAT_SEQUENCE>)、[采样跳号](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-monitor-projection-20261127-r1/native-r5/full-report.html#TestCase_161_LIVE_SSC1_SAMPLE_GAP>)和[会话不符](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-monitor-projection-20261127-r1/native-r5/full-report.html#TestCase_162_LIVE_SSC1_WRONG_SESSION>)拒绝并撤销。 |
| SWSR-DSM-012、041 摘要及源数据年龄 | [Profile 摘要不符](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-monitor-projection-20261127-r1/native-r5/full-report.html#TestCase_163_LIVE_SSC1_PROFILE_DIGEST>)和[参数摘要不符](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-monitor-projection-20261127-r1/native-r5/full-report.html#TestCase_164_LIVE_SSC1_PARAMETER_DIGEST>)均撤销。[源年龄 50 ms](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-monitor-projection-20261127-r1/native-r5/full-report.html#TestCase_158_LIVE_SSC1_SOURCE_AGE_50>)通过，[源年龄 51 ms](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-monitor-projection-20261127-r1/native-r5/full-report.html#TestCase_159_LIVE_SSC1_SOURCE_AGE_51>)拒绝。 |
| SWSR-DSM-022、040 快照新鲜度和代次 | [到期前 1 ms](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-monitor-projection-20261127-r1/native-r5/full-report.html#TestCase_165_LIVE_SSC1_BEFORE_EXPIRY>)仍可读，[恰达截止](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-monitor-projection-20261127-r1/native-r5/full-report.html#TestCase_166_LIVE_SSC1_TICK_EXPIRED>)经监视器 Tick 撤销。[旧快照配新回执](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-monitor-projection-20261127-r1/native-r5/full-report.html#TestCase_167_LIVE_SSC1_MIXED_GENERATION>)被投影拒绝并清零。 |

[VectorCAST 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-monitor-projection-20261127-r1/native-r5/full-report.html>) · [用例输入和逐项预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-monitor-projection-20261127-r1/native-r5/expectations.json>) · [运行与源码指纹](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-monitor-projection-20261127-r1/native-r5/invocation.json>) · [首跑报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-monitor-projection-20261127-r1/native-r4/full-report.html>) · [序号故障检出](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-monitor-projection-20261127-r1/mutation-r5/invocation.json>) · [ARM 链接核对](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ssc1-monitor-projection-20261127-r1/linked-firmware-boundary.json>)

## 2026-11-28 CPU2 新版板 ZT 回读与继电器故障追溯

| 软件需求子条件 | VectorCAST 用例与实测结论 |
| --- | --- |
| SWSR-DSM-021 四路继电器原始回读 | [第 1 路释放](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-zt-native-20261128-r1/native-r1/full-report.html#TestCase_54_BRD_ZT_CH1_RELEASED>)至[第 4 路吸合](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-zt-native-20261128-r1/native-r1/full-report.html#TestCase_61_BRD_ZT_CH4_OPERATED>)共八条逐路用例，核对 KI、ZT 的 GPIO 映射和逻辑反馈。 |
| SWSR-DSM-021 匹配、异常与启动约束 | [四路释放](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-zt-native-20261128-r1/native-r1/full-report.html#TestCase_62_BRD_ZT_TIMING_CMD0_KI1_ZT1>)及[四路吸合](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-zt-native-20261128-r1/native-r1/full-report.html#TestCase_67_BRD_ZT_TIMING_CMD1_KI0_ZT0>)在 250 ms 确认。包括[吸合时 ZT 误保持高电平](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-zt-native-20261128-r1/native-r1/full-report.html#TestCase_69_BRD_ZT_TIMING_CMD1_KI0_ZT1>)在内的六种命令与原始电平不匹配组合，均于 750 ms 锁存反馈故障并阻止普通计量。 |
| SWSR-DSM-021 工程入口约束 | [旧板](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-zt-native-20261128-r1/native-r1/full-report.html#TestCase_48_BRD_LEGACY_ENGINEERING_DENIES>)及[新版板](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-zt-native-20261128-r1/native-r1/full-report.html#TestCase_50_BRD_EXPANSION_ENGINEERING_DENIES>)的未获准入工程调用均拒绝，未访问继电器 GPIO。 |

以上是板级映射、反馈判定和准入拒绝的主机证据。正式安全测量的继电器触点、板端时限与全输出联测仍按 P4 验收。

[VectorCAST 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-zt-native-20261128-r1/native-r1/full-report.html>) · [输入与预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-zt-native-20261128-r1/native-r1/acceptance-plan.json>) · [运行与产品指纹](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-zt-native-20261128-r1/native-r1/invocation.json>) · [三套 ARM 复编证据](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-zt-native-20261128-r1/arm-replay.json>)

## 2026-11-28 新版 ZT 回读现行源码覆盖补证

SWSR-DSM-021 的板级四路回读与不匹配故障用例已在现行原生插桩对象重跑。`Cpu2Board_ReadRelayFeedback` 在同一现行映像上的覆盖为 7/7 → 7/7 条语句和 8/9 → 9/9 个分支结果。报告按用例关联每项新增命中及剩余分支。

[VectorCAST 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-zt-coverage-20261128-r1/native-r1/full-report.html>) · [逐函数、逐行和逐用例覆盖](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-zt-coverage-20261128-r1/native-r1/coverage-delta.json>) · [运行与源码指纹](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-zt-coverage-20261128-r1/native-r1/invocation.json>) · [CT34 至 CT37 原证据新鲜度](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-zt-coverage-20261128-r1/output-contract-freshness.json>)

## 2026-11-28 CPU2 继电器阈值、回差及锁存软件追溯

SWSR-DSM-025 中阈值比较及回差的相关软件子条件已通过原生实测。[高阈值回差等值](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-alarm-coverage-20261128-r1/native-r1/full-report.html#TestCase_32_RELAY_COMPARE_BP_HIGH_EQUAL_RELEASE>)和[低阈值回差等值](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-alarm-coverage-20261128-r1/native-r1/full-report.html#TestCase_34_RELAY_COMPARE_BP_LOW_EQUAL_RELEASE>)保持动作，超出回差后释放。[阈值处清锁存请求](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-alarm-coverage-20261128-r1/native-r1/full-report.html#TestCase_49_RELAY_JUDGE_LATCH_CLEAR_REASSERTS_AT_LIMIT>)被重新锁存，[退出阈值后的清除](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-alarm-coverage-20261128-r1/native-r1/full-report.html#TestCase_42_RELAY_JUDGE_BP_LATCH_CLEARS_BELOW_LIMIT>)通过。[回差相减的中间值边界](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-alarm-coverage-20261128-r1/native-r1/full-report.html#TestCase_39_RELAY_COMPARE_WIDE_SUBTRACTION>)和[回差相加的中间值边界](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-alarm-coverage-20261128-r1/native-r1/full-report.html#TestCase_40_RELAY_COMPARE_WIDE_ADDITION>)正确比较。该证据供输出联测和独立复核引用。

[VectorCAST 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-alarm-coverage-20261128-r1/native-r1/full-report.html>) · [原生语句和分支覆盖明细](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-alarm-coverage-20261128-r1/native-r1/coverage-delta.json>) · [用例输入与预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-alarm-coverage-20261128-r1/native-r1/alarm-plan.json>) · [基本路径生成记录](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-alarm-coverage-20261128-r1/basis-r2/invocation.json>)

## 2026-11-28 继电器刷新至 GPIO 与反馈的联测追溯

| 软件需求子条件 | 实跑结果 |
| --- | --- |
| SWSR-DSM-025 阈值、回差和报警组合 | [高阈值常开](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-alarm-chain-20261128-r1/native-r1/full-report.html#TestCase_54_RELAY_CHAIN_HIGH_NO>)、[低阈值常闭](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-alarm-chain-20261128-r1/native-r1/full-report.html#TestCase_55_RELAY_CHAIN_LOW_NC>)、[锁存和清除](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-alarm-chain-20261128-r1/native-r1/full-report.html#TestCase_56_RELAY_CHAIN_LATCH_AND_CLEAR>)和[四种测量源及失效策略](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-alarm-chain-20261128-r1/native-r1/full-report.html#TestCase_57_RELAY_CHAIN_SOURCE_AND_INVALID_POLICY>)均通过。 |
| SWSR-DSM-025 维护和普通域边界 | [维护抑制](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-alarm-chain-20261128-r1/native-r1/full-report.html#TestCase_59_RELAY_CHAIN_MAINTENANCE>)、[普通域缺失安全结果](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-alarm-chain-20261128-r1/native-r1/full-report.html#TestCase_60_RELAY_CHAIN_NO_SAFETY_RESULT>)和[延后刷新](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-alarm-chain-20261128-r1/native-r1/full-report.html#TestCase_62_RELAY_CHAIN_UPDATE_DEFERRED>)均通过。 |
| SWSR-DSM-021 反馈时限与故障恢复 | [新版反馈确认、超时和恢复](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-alarm-chain-20261128-r1/native-r1/full-report.html#TestCase_61_RELAY_CHAIN_EXPANSION_FEEDBACK>)在故障保持、禁止启动及恢复准入上符合预期，三个调用或写入次数比较失败。该用例状态继续保留为失败。 |

本批关联主机软件证据。重复停机请求和实体响应时间继续按故障处理与台架记录复核。

[原生运行报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-alarm-chain-20261128-r1/native-r1/full-report.html>) · [运行与失败记录](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-alarm-chain-20261128-r1/native-r1/invocation.json>) · [原用例输入与预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-alarm-chain-20261128-r1/native-r1/expectations.json>) · [通过用例的覆盖](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-alarm-chain-20261128-r1/native-r1/passing-coverage-delta.json>)

## 2026-11-28 CPU2 V1/V2 板型提示及启动边界追溯

| 关联项 | 软件实测结果 |
| --- | --- |
| CPU2-P4-01 板型识别与继电器引脚预置 | [PG3 高电平 V1](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-board-name-replay-20261128-r1/native-r3/full-report.html#TestCase_86_CORE_NAME_V1_PG3_HIGH>)和[PG3 低电平 V2](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-board-name-replay-20261128-r1/native-r3/full-report.html#TestCase_87_CORE_NAME_V2_PG3_LOW>)核对现行 main 到实际板卡选择的调用、控制脚失电预置、一次读取和对应的 GBK 串口提示。 |
| CPU2-P4-01 启动异常出口 | [振荡器失败](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-board-name-replay-20261128-r1/native-r3/full-report.html#TestCase_88_CORE_NAME_OSC_FAILURE_BEFORE_SELECT>)及[时钟配置失败](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-board-name-replay-20261128-r1/native-r3/full-report.html#TestCase_89_CORE_NAME_CLOCK_FAILURE_BEFORE_SELECT>)均进入错误停机出口，板型保持未选择，应用初始化和继电器输出未启动。 |

主机夹具模拟 HAL、PG3、串口和输出引脚。实物信号尚需目标板记录。

[VectorCAST 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-board-name-replay-20261128-r1/native-r3/full-report.html>) · [字节预期与阶段序列](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-board-name-replay-20261128-r1/native-r3/board-name-cases.json>) · [Debug 与 Release 固件核对](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-board-name-replay-20261128-r1/arm-board-name-evidence.json>) · [主工程状态](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-board-name-replay-20261128-r1/main-status.stdout>)

## 2026-11-28 CPU2 V1/V2 继电器监控及停机链路复验

| 关联项 | 软件实测结果 |
| --- | --- |
| CPU2-P4-05 V1 初始化和普通计量 | [V1 初始化与 TIM4 行为](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-v2-only-20261128-r1/native-r1/full-report.html#TestCase_52_BRD_V1_INIT_GATE_AND_NO_POLL>)通过。初始化前拒绝普通计量，初始化后不等回读。 |
| CPU2-P4-05 V2 GPIO 极性 | 四路正常释放和吸合映射均通过。[第 4 路释放](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-v2-only-20261128-r1/native-r1/full-report.html#TestCase_12_BRD_ZT_CH4_RELEASED>)、[第 4 路吸合](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-v2-only-20261128-r1/native-r1/full-report.html#TestCase_11_BRD_ZT_CH4_OPERATED>)。 |
| SWSR-DSM-021 反馈故障边界 | [采样确认和有效期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-v2-only-20261128-r1/native-r1/full-report.html#TestCase_53_BRD_V2_SAMPLE_FRESHNESS>)、[计时回绕](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-v2-only-20261128-r1/native-r1/full-report.html#TestCase_54_BRD_V2_SAMPLE_WRAP>)、[超时和稳定恢复](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-v2-only-20261128-r1/native-r1/full-report.html#TestCase_55_BRD_V2_TIMEOUT_AND_STABLE_RECOVERY>)均通过。 |
| SWSR-DSM-021 故障停机和恢复 | [恢复等待期间驱动保持禁止](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-v2-only-20261128-r1/stop-r1/full-report.html#TestCase_56_RELAY_STOP_ENN_HELD_DURING_RECOVERY>)、[AO 故障继续禁止驱动](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-v2-only-20261128-r1/stop-r1/full-report.html#TestCase_57_RELAY_STOP_AO_HOLDS_AFTER_RELAY_CLEAR>)、[首故障码保留](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-v2-only-20261128-r1/stop-r1/full-report.html#TestCase_58_RELAY_STOP_FIRST_CAUSE_RETENTION>)通过。软件观察点为真实驱动代码的 HAL 写入请求。 |

台架待验证 V2 四路 COM-NO 实体动作、故障响应和停机时间。

[板型与反馈原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-v2-only-20261128-r1/native-r1/full-report.html>) · [用例输入与期望](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-v2-only-20261128-r1/native-r1/acceptance.json>) · [覆盖明细](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-v2-only-20261128-r1/stop-r1/coverage.json>) · [普通计量命令集成回归](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-v2-only-20261128-r1/ordinary-wait.stdout>) · [三套 ARM 构建源码一致性](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-v2-only-20261128-r1/arm-source-replay/evidence.json>) · [停机链路合并原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-v2-only-20261128-r1/stop-r1/full-report.html>)

## 2026-11-28 CPU2 继电器启动等待与 TIM4 保护分支

| 关联项 | 软件实测 |
| --- | --- |
| CPU2-P4-05 启动与等待入口 | [V1 就绪](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-wait-native-20261128-r1/native-r2/full-report.html#TestCase_59_RELAY_WAIT_V1_NO_DELAY>)、[V2 无参与通道](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-wait-native-20261128-r1/native-r2/full-report.html#TestCase_60_RELAY_WAIT_V2_ALL_DISABLED_NO_DELAY>)、[中断拒绝](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-wait-native-20261128-r1/native-r2/full-report.html#TestCase_61_RELAY_WAIT_ISR_REFUSES>)和[屏蔽中断拒绝](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-wait-native-20261128-r1/native-r2/full-report.html#TestCase_62_RELAY_WAIT_PRIMASK_REFUSES>)通过。 |
| SWSR-DSM-021 反馈和等待时限 | [稳定 250 ms](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-wait-native-20261128-r1/native-r2/full-report.html#TestCase_64_RELAY_WAIT_CONFIRMED_AT_250>)、[跨回绕的 750 ms 超时](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-wait-native-20261128-r1/native-r2/full-report.html#TestCase_65_RELAY_WAIT_TIMEOUT_AT_750_ACROSS_WRAP>)、[已锁存故障即时返回](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-wait-native-20261128-r1/native-r2/full-report.html#TestCase_66_RELAY_WAIT_LATCHED_FAULT_WITHOUT_DELAY>)和[新命令抢占](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-wait-native-20261128-r1/native-r2/full-report.html#TestCase_63_RELAY_WAIT_COMMAND_PREEMPTS_AT_37>)通过。 |
| CPU2-P4-05 TIM4 软件保护 | [初始化前](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-wait-native-20261128-r1/native-r2/full-report.html#TestCase_67_RELAY_POLL_GUARD_UNINITIALIZED>)、[参数重载](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-wait-native-20261128-r1/native-r2/full-report.html#TestCase_68_RELAY_POLL_GUARD_RELOAD_ACTIVE>)和[访问忙](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-wait-native-20261128-r1/native-r2/full-report.html#TestCase_69_RELAY_POLL_GUARD_RESOURCE_BUSY>)过程中无 GPIO 访问。恢复后采样确认通过。 |

[VectorCAST 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-wait-native-20261128-r1/native-r2/full-report.html>) · [逐函数覆盖](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-wait-native-20261128-r1/native-r2/coverage.json>) · [测试输入与预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-wait-native-20261128-r1/native-r2/acceptance.json>) · [运行与源码指纹](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-wait-native-20261128-r1/native-r2/invocation.json>)

## 2026-11-28 CPU2 协调器至 FRAM 日志的分块截止联测

关联 SWSR-DSM-033 的分块维护截止、原票归还和发布约束。AO 维护和 FRAM 介质由主机装置提供。VectorCAST 实际执行日志对协调器的回调和下一块存储请求。

| 场景 | 归档基线 | 隔离修正候选 |
| --- | --- | --- |
| 原活动票或预约票，AO 在 126 ms 完成 | 正文写入，封存并发布 RAM | 两条通过 |
| 原活动票或预约票，AO 在等于 200 ms 或超过截止 1 ms 时完成 | 发生逾期正文写入。归还原票，保留旧持久序号，未发布 RAM | 四条在正文写入前拒绝并归还原票 |

候选用于软件复核。真实目标板的 FRAM 时序和 AO 持续时间仍待核验。

[现象复现原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-service-chain-20261128-r1/native-r3/full-report.html>) · [隔离候选同用例复跑](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-service-chain-20261128-r1/native-r4/full-report.html>) · [固定输入与预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-service-chain-20261128-r1/native-r3/acceptance.json>) · [对照与版本边界](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-service-chain-20261128-r1/comparison.json>)

## 2026-11-28 CPU2 协议 41 继电器安全输出回归

| 关联项 | 当前软件证据 |
| --- | --- |
| SWSR-DSM-021/025 普通域安全输出隔离 | [V1 DO1](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-sil-mode-native-20261128-r1/native-r1/full-report.html#TestCase_70_RELAY_SIL_V1_DO1_ORDINARY_ISOLATION>)、[V1 DO4](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-sil-mode-native-20261128-r1/native-r1/full-report.html#TestCase_73_RELAY_SIL_V1_DO4_ORDINARY_ISOLATION>)、[V2 DO1](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-sil-mode-native-20261128-r1/native-r1/full-report.html#TestCase_74_RELAY_SIL_V2_DO1_ORDINARY_ISOLATION>)和[V2 DO4](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-sil-mode-native-20261128-r1/native-r1/full-report.html#TestCase_77_RELAY_SIL_V2_DO4_ORDINARY_ISOLATION>)的普通计量和维护未发出安全输出吸合请求。四路均实测。 |
| SWSR-DSM-021 V2 反馈失败 | [安全输出反馈故障](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-sil-mode-native-20261128-r1/native-r1/full-report.html#TestCase_78_RELAY_SIL_V2_DO1_FEEDBACK_FAULT>)达到时限后报错，安全输出保持失电。 |
| SWSR-DSM-025 配置合同 | CT35 旧模式 2 拒绝条件触发 8 条失配。按协议 41 重新验证接纳与非法值拒绝，并保留旧报告。 |
| 非生产 Profile 局部试跑 | 本批核对的工程 Debug 映像使用四路入口。后续策略版本及其 Profile 隔离待单独复验。 |

实物安全输出动作、时序与台架故障注入继续按 CPU2-P4-05 记录。

[VectorCAST 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-sil-mode-native-20261128-r1/native-r1/full-report.html>) · [协议 41 ARM 构建核对](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-sil-mode-native-20261128-r1/arm-r2/evidence.json>) · [旧合同比较](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-sil-legacy-current-20261128-r1/raw-output-group-r1/invocation.json>) · [旧合同退出复验](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-sil-legacy-current-20261128-r1/exits-output-group-r1/invocation.json>) · [工程试跑链接边界](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-sil-mode-native-20261128-r1/trial-link-boundary/evidence.json>) · [停机联测对象复编](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-sil-mode-native-20261128-r1/stop-object-validation/evidence.json>) · [逐例输入与预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-relay-sil-mode-native-20261128-r1/native-r1/added-cases.json>)

## 2026-11-30 CPU2 现行输出参与、目标及反馈软件联测

| 关联项 | 当前软件证据 |
| --- | --- |
| REQ-OUTPUT-001 及 SWSR-DSM-021/025 的独立参与 | [全禁用](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-policy-20261130-r1/native-r2/full-report.html#TestCase_53_OUTPUT_POLICY_MASK_00>)、[混合通道](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-policy-20261130-r1/native-r2/full-report.html#TestCase_58_OUTPUT_POLICY_MASK_05>)、[全参与](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-policy-20261130-r1/native-r2/full-report.html#TestCase_68_OUTPUT_POLICY_MASK_0F>)均通过，16 种组合已逐项运行。禁用通道的缺失或异常反馈跳过。 |
| REQ-OUTPUT-001 禁止普通模式 | [DO1 普通模式](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-policy-20261130-r1/native-r2/full-report.html#TestCase_69_OUTPUT_POLICY_DO1_ORDINARY>)及[DO4 未知模式](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-policy-20261130-r1/native-r2/full-report.html#TestCase_76_OUTPUT_POLICY_DO4_UNKNOWN_MODE>)等八条返回首个错误通道并清空输出。[错误来源](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-policy-20261130-r1/native-r2/full-report.html#TestCase_77_OUTPUT_POLICY_SOURCE_INVALID>)拒绝。 |
| REQ-OUTPUT-001 报警与解除点可达 | [上限等值](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-policy-20261130-r1/native-r2/full-report.html#TestCase_80_OUTPUT_POLICY_HH_AT_MAX>)通过，[高于上限](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-policy-20261130-r1/native-r2/full-report.html#TestCase_78_OUTPUT_POLICY_HH_ABOVE_MAX>)和[解除点等于盲区界限](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-policy-20261130-r1/native-r2/full-report.html#TestCase_79_OUTPUT_POLICY_HH_RELEASE_AT_MIN>)拒绝。 |
| REQ-OUTPUT-001 AO 独立参与 | [仅 AO 安全参与](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-policy-20261130-r1/native-r2/full-report.html#TestCase_81_OUTPUT_POLICY_AO_SAFETY_DO_DISABLED>)输出 22.0 mA 故障目标，[普通 AO](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-policy-20261130-r1/native-r2/full-report.html#TestCase_82_OUTPUT_POLICY_AO_ORDINARY_DO_DISABLED>)拒绝。 |

实体输出和时序的验收继续按台架清单记录。

[VectorCAST 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-policy-20261130-r1/native-r2/full-report.html>) · [本批实际用例与输入](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-policy-20261130-r1/native-r2/acceptance.json>) · [单批运行与源码指纹](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-current-output-policy-20261130-r1/native-r2/invocation.json>)

## 2026-11-30 CPU2 工程版板型、启动参数与 Profile 联测

| 关联项 | 当前软件证据 |
| --- | --- |
| REQ-OUTPUT-001 的 V2 板型与继电器独立配置 | [V2 全禁用](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-profile-policy-20261130-r1/native-r2/full-report.html#TestCase_53_START_PROFILE_V2_MASK_00>)、[V2 部分参与](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-profile-policy-20261130-r1/native-r2/full-report.html#TestCase_58_START_PROFILE_V2_MASK_05>)、[V2 全参与](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-profile-policy-20261130-r1/native-r2/full-report.html#TestCase_68_START_PROFILE_V2_MASK_0F>)通过参数预检。16 种组合已逐项运行。[V1 全参与](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-profile-policy-20261130-r1/native-r2/full-report.html#TestCase_69_START_PROFILE_V1_ALL_ENABLED>)与[板型未知](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-profile-policy-20261130-r1/native-r2/full-report.html#TestCase_71_START_PROFILE_UNKNOWN_BOARD>)在参数读取前拒绝。 |
| REQ-OUTPUT-001 的 AO 独立参与及工程资格 | [仅 AO 合格](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-profile-policy-20261130-r1/native-r2/full-report.html#TestCase_74_START_PROFILE_AO_ONLY_QUALIFIED>)通过，[AO 诊断资格缺失](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-profile-policy-20261130-r1/native-r2/full-report.html#TestCase_75_START_PROFILE_AO_ONLY_UNQUALIFIED>)及[AO 修正非零](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-profile-policy-20261130-r1/native-r2/full-report.html#TestCase_76_START_PROFILE_AO_CORRECTION_NONZERO>)拒绝，另验证非零阻尼拒绝。 |
| REQ-CONFIG-001 的启动参数只读预检 | [同代参数捕获失败](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-profile-policy-20261130-r1/native-r2/full-report.html#TestCase_83_START_PROFILE_SOURCE_CAPTURE_FAILS>)拒绝。所有用例逐项检查协调器状态、参数捕获次数、GPIO 调用及中断写入。 |
| REQ-ENDPOINT-001 的工程候选身份与生产准入子条件 | [默认注册表路径](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-profile-policy-20261130-r1/native-r2/full-report.html#TestCase_85_START_PROFILE_DEFAULT_REGISTRY>)拒绝生产准入，[候选配置 CRC 错误](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-profile-policy-20261130-r1/native-r2/full-report.html#TestCase_87_START_PROFILE_BAD_CONFIG_CRC>)拒绝并且未返回契约。候选 Profile 查询通过的场景验证返回原契约身份和候选标志。端点地址、设备身份、目录 CRC 及完整会话仍按各自试验记录。 |

主机软件联测合计 39/39 条及 663/663 项。实物动作、接管过程及生产准入证据保持待核。

[VectorCAST 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-profile-policy-20261130-r1/native-r2/full-report.html>) · [逐例输入与预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-profile-policy-20261130-r1/native-r2/acceptance.json>) · [运行记录与源码指纹](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-profile-policy-20261130-r1/native-r2/invocation.json>) · [原生 XML 与测试映像](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-profile-policy-20261130-r1/native-r2/native-evidence.zip>)

## 2026-11-30 CPU2 实际启动请求、交接凭据与 ARM 调用链复验

| 关联项 | 当前证据 |
| --- | --- |
| REQ-SWITCH-001 的启动受理与单赢家 | [有效凭据时接受](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-command-20261130-r1/native-r3/full-report.html#TestCase_53_START_ENTRY_V2_ACCEPTED_PENDING>)及[重复请求忙碌](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-command-20261130-r1/native-r3/full-report.html#TestCase_55_START_ENTRY_ACCEPTED_REPEAT_IS_BUSY>)经实际应用入口执行。只有真实收据检查通过后才调用取消普通自动恢复并挂起当前请求。 |
| REQ-SWITCH-001、REQ-JOURNAL-001 的持久意图、关门及预约身份 | [无持久意图](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-command-20261130-r1/native-r3/full-report.html#TestCase_81_START_ENTRY_NO_INTENT_RECEIPT>)、[普通准入未关](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-command-20261130-r1/native-r3/full-report.html#TestCase_82_START_ENTRY_NOT_CLOSED>)及[预约号失配](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-command-20261130-r1/native-r3/full-report.html#TestCase_85_START_ENTRY_RESERVATION_MISMATCH>)均拒绝。主机侧由装置提供这些状态，真实 ARM 接管函数的调用顺序另有读回记录。 |
| REQ-OUTPUT-001、REQ-CONFIG-001、REQ-ENDPOINT-001 的启动前限制 | [V1 拒绝](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-command-20261130-r1/native-r3/full-report.html#TestCase_56_START_ENTRY_V1_NO_ROUTES>)、[默认 Profile 拒绝生产准入](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-command-20261130-r1/native-r3/full-report.html#TestCase_58_START_ENTRY_DEFAULT_PRODUCTION_PROFILE_CLOSED>)和[参数捕获失败](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-command-20261130-r1/native-r3/full-report.html#TestCase_71_START_ENTRY_PARAMETER_CAPTURE_FAILS>)均未调用接管。 |
| REQ-SWITCH-001 的受理时限边界 | [计算结果达保留上限](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-command-20261130-r1/native-r3/full-report.html#TestCase_76_START_ENTRY_EXACT_DEADLINE_OVERFLOW_BOUNDARY>)立即拒绝，[前一单位](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-command-20261130-r1/native-r3/full-report.html#TestCase_77_START_ENTRY_LAST_REPRESENTABLE_DEADLINE>)将该时限传给接管提供方。端到端停止、交接用时及目标板时钟精度继续按对应活动验证。 |

[VectorCAST 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-command-20261130-r1/native-r3/full-report.html>) · [逐例输入与预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-command-20261130-r1/native-r3/acceptance.json>) · [运行记录与源码指纹](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-command-20261130-r1/native-r3/invocation.json>) · [ARM 调用链核对](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-start-command-20261130-r1/arm-readback-r2/readback.json>)

## 2026-11-30 CPU2 持久交接意图与双门关闭联测

| 关联项 | 当前证据 |
| --- | --- |
| REQ-JOURNAL-001 持久意图必须先于准入变化 | [封存、回读后关闭双门](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-intent-dual-gate-20261130-r1/native-r1/full-report.html#TestCase_53_INTENT_GATES_SEALED_READBACK_THEN_BOTH_CLOSE>)通过。命令作废回调检查两槽已经重读、真实所有者已经持有日志编号 2，旧 A 槽保持。 |
| REQ-JOURNAL-001 写入与回读异常 | [正文中断](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-intent-dual-gate-20261130-r1/native-r1/full-report.html#TestCase_58_INTENT_GATES_BODY_WRITE_INTERRUPTED>)、[提交标记撕裂](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-intent-dual-gate-20261130-r1/native-r1/full-report.html#TestCase_59_INTENT_GATES_TORN_COMMIT_SEAL>)和[提交后 CRC 损坏](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-intent-dual-gate-20261130-r1/native-r1/full-report.html#TestCase_60_INTENT_GATES_CRC_CHANGED_AFTER_COMMIT>)均未取得双门凭据。注入点为模拟介质，实际复位和掉电恢复按目标板计划验证。 |
| REQ-SWITCH-001 单赢家、旧活动排空 | [旧活动归还前后](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-intent-dual-gate-20261130-r1/native-r1/full-report.html#TestCase_61_INTENT_GATES_OLD_ACTIVITY_DRAINS_WITH_BOTH_CLOSED>)验证双门均拒绝新请求，同时原活动票仍有效。原活动结束后，确认同一双门凭据及零安全活动票。 |
| REQ-SWITCH-001 作废旧请求失败 | [Modbus 作废失败](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-intent-dual-gate-20261130-r1/native-r1/full-report.html#TestCase_62_INTENT_GATES_MODBUS_DISCARD_FAILS_CLOSED>)和[串口作废失败](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-intent-dual-gate-20261130-r1/native-r1/full-report.html#TestCase_63_INTENT_GATES_SERIAL_DISCARD_FAILS_CLOSED>)均维持普通输出活动和 FRAM 写入关闭。队列回调由主机模拟，实际队列清除另需联测。 |

[VectorCAST 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-intent-dual-gate-20261130-r1/native-r1/full-report.html>) · [逐例输入与预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-intent-dual-gate-20261130-r1/native-r1/acceptance.json>) · [运行记录与源码指纹](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-intent-dual-gate-20261130-r1/native-r1/invocation.json>) · [ARM 调用链核对](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-intent-dual-gate-20261130-r1/arm-readback/readback.json>)

## 2026-11-30 CPU2 双门关闭与实际待执行命令联测

| 关联项 | 当前软件证据 |
| --- | --- |
| REQ-SWITCH-001、REQ-JOURNAL-001 先持久后作废 | [正常关门后拒绝旧启动](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-intent-command-queues-20261130-r1/native-r3/full-report.html#TestCase_54_DURABLE_QUEUE_OLD_START17_REFUSED>)同时检查待执行命令和参数清除。[意图缺失](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-intent-command-queues-20261130-r1/native-r3/full-report.html#TestCase_65_DURABLE_QUEUE_MISSING_INTENT_KEEPS_PENDING>)和[正文写失败](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-intent-command-queues-20261130-r1/native-r3/full-report.html#TestCase_66_DURABLE_QUEUE_BODY_IO_FAILURE_KEEPS_PENDING>)保留原队列，当前活跃命令参数均保持。 |
| REQ-SWITCH-001 跨门接收与旧活动排空 | [17 半帧跨关门](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-intent-command-queues-20261130-r1/native-r3/full-report.html#TestCase_63_DURABLE_QUEUE_START17_SPLIT_AT_CLOSURE>)收齐后被拒绝，[无关门半帧](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-intent-command-queues-20261130-r1/native-r3/full-report.html#TestCase_68_DURABLE_QUEUE_SPLIT_WITHOUT_CLOSURE_STAYS_ADMITTED>)维持原准入。[旧活动仍在途](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-intent-command-queues-20261130-r1/native-r3/full-report.html#TestCase_67_DURABLE_QUEUE_OLD_ACTIVITY_DRAINS_WITH_QUEUES_CLOSED>)确认新请求已拒绝而现有活动可归还。 |
| REQ-SWITCH-001 保留停机、只读及恢复文本 | [STOP](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-intent-command-queues-20261130-r1/native-r3/full-report.html#TestCase_55_DURABLE_QUEUE_OLD_STOP_REMAINS_READY>)、[只读工程查询](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-intent-command-queues-20261130-r1/native-r3/full-report.html#TestCase_59_DURABLE_QUEUE_ENGINEERING_QUERY_REMAINS_READY>)及[恢复确认文本](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-intent-command-queues-20261130-r1/native-r3/full-report.html#TestCase_61_DURABLE_QUEUE_RECOVERY_CONFIRM_REMAINS_READY>)保留待处理，后续派发与恢复授权按各自试验记录。 |

[VectorCAST 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-intent-command-queues-20261130-r1/native-r3/full-report.html>) · [逐例输入与预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-intent-command-queues-20261130-r1/native-r3/acceptance.json>) · [运行记录与源码指纹](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-intent-command-queues-20261130-r1/native-r3/invocation.json>) · [ARM 调用链核对](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-intent-command-queues-20261130-r1/arm-readback/readback.json>)

## 2026-11-30 CPU2 交接关门后串口 STOP 派发与应用取消

| 关联项 | 当前软件证据 |
| --- | --- |
| REQ-SWITCH-001 的交接期间 STOP | [PENDING 后保留接管待办](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-stop-cancel-dispatch-20261130-r1/native-r1/full-report.html#TestCase_53_SERIAL_STOP_HANDOVER_PENDING_ACK>)、[接管 OK 后清除待办](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-stop-cancel-dispatch-20261130-r1/native-r1/full-report.html#TestCase_54_SERIAL_STOP_HANDOVER_OK_ACK>)、[NOT_READY 回复 BUSY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-stop-cancel-dispatch-20261130-r1/native-r1/full-report.html#TestCase_55_SERIAL_STOP_HANDOVER_NOT_READY_BUSY>)及[接管失败回复 BUSY](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-stop-cancel-dispatch-20261130-r1/native-r1/full-report.html#TestCase_56_SERIAL_STOP_HANDOVER_FAILED_BUSY>)核对实际应用分发。各条均验证回复最多一次且普通队列保持为空。 |
| REQ-SWITCH-002 的恢复取消和锁存状态报告 | [模型故障锁存](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-stop-cancel-dispatch-20261130-r1/native-r1/full-report.html#TestCase_59_SERIAL_STOP_RECOVERY_PRIORITY_LOCKED_ACK>)与[模型空闲](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-stop-cancel-dispatch-20261130-r1/native-r1/full-report.html#TestCase_60_SERIAL_STOP_RECOVERY_PRIORITY_IDLE_ACK>)均先处理恢复取消。回复对应端口给出的锁存状态，接管与运行核取消端口均未调用。真实恢复后锁存保持另按恢复试验记录。 |
| REQ-SWITCH-001 的 STOP 帧接收与单次消费 | [STOP 跨关门收齐](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-stop-cancel-dispatch-20261130-r1/native-r1/full-report.html#TestCase_71_SERIAL_STOP_SPLIT_ACROSS_CLOSE_DISPATCHED>)通过，[屏蔽中断](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-stop-cancel-dispatch-20261130-r1/native-r1/full-report.html#TestCase_65_SERIAL_STOP_PRIMASK_NO_DISPATCH>)和[重入](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-stop-cancel-dispatch-20261130-r1/native-r1/full-report.html#TestCase_67_SERIAL_STOP_REENTRANT_NO_DISPATCH>)均保留待处理帧。 |

[VectorCAST 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-stop-cancel-dispatch-20261130-r1/native-r1/full-report.html>) · [逐例输入与预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-stop-cancel-dispatch-20261130-r1/native-r1/acceptance.json>) · [运行记录与源码指纹](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-stop-cancel-dispatch-20261130-r1/native-r1/invocation.json>) · [工程 ARM 调用链](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-stop-cancel-dispatch-20261130-r1/arm-readback/readback.json>)

## 2026-11-30 CPU2 串口 STOP 至协调器取消和故障停止服务联测

| 关联项 | 当前软件证据 |
| --- | --- |
| REQ-SWITCH-001 交接取消保留同次身份及资源义务 | [排空阶段取消](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-stop-chain-20261130-r1/native-r1/full-report.html#TestCase_53_COORD_STOP_DRAINING_CANCEL>)和[已具备授票条件阶段取消](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-stop-chain-20261130-r1/native-r1/full-report.html#TestCase_57_COORD_STOP_GRANT_READY_CANCEL>)代表已写意图的五个阶段。均撤销旧结果并保留原预约、门和资源清理记录。 |
| REQ-SWITCH-001 未产生持久副作用的取消 | [纯预约退休](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-stop-chain-20261130-r1/native-r1/full-report.html#TestCase_63_COORD_STOP_PURE_RESERVATION_RETIRED>)与[到期纯预约退休](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-stop-chain-20261130-r1/native-r1/full-report.html#TestCase_64_COORD_STOP_EXPIRED_PURE_RESERVATION_RETIRED>)均正常退出原预约，普通队列保留且无新资源清理义务。 |
| REQ-SWITCH-001、REQ-SWITCH-002 故障收容及停机请求 | [到期后延迟单次请求](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-stop-chain-20261130-r1/native-r1/full-report.html#TestCase_58_COORD_STOP_EXPIRY_DEFERRED_STOP_ONCE>)和[停止接口报错不重试](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-stop-chain-20261130-r1/native-r1/full-report.html#TestCase_67_COORD_STOP_STOP_PORT_ERROR_NOT_RETRIED>)验证实际服务。已有运行核收容及原首错分别核对。电机接口返回由装置提供，停稳和现场时限另按目标板计划验收。 |

[VectorCAST 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-stop-chain-20261130-r1/native-r1/full-report.html>) · [逐例输入与预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-stop-chain-20261130-r1/native-r1/acceptance.json>) · [运行记录与源码指纹](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-stop-chain-20261130-r1/native-r1/invocation.json>) · [工程 ARM 调用链](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-coordinator-stop-chain-20261130-r1/arm-readback-r2/readback.json>)

## 2026-11-30 CPU2 故障停止至 TMC5130 SPI 接口联测

| 关联项 | 当前软件证据 |
| --- | --- |
| REQ-FAIL-001、REQ-SWITCH-001 有界停止请求及保留资源 | [稳定负位置](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-stop-driver-spi-20261130-r1/native-r1/full-report.html#TestCase_53_MOTOR_STOP_SPI_STABLE_NEGATIVE_POSITION>)核对从零速度到锁定当前位置的全部帧。[原运行核收容](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-stop-driver-spi-20261130-r1/native-r1/full-report.html#TestCase_75_MOTOR_STOP_SPI_ENGINE_CONTAINS_ORIGINAL_FAULT>)和[已尝试停止](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-stop-driver-spi-20261130-r1/native-r1/full-report.html#TestCase_76_MOTOR_STOP_SPI_PREVIOUS_STOP_ATTEMPT>)均无新增 SPI 操作。 |
| REQ-FAIL-001 SPI 与位置异常 | [三次位置不一致](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-stop-driver-spi-20261130-r1/native-r1/full-report.html#TestCase_58_MOTOR_STOP_SPI_THREE_UNSTABLE_SAMPLES>)未写目标。[零速度写超时](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-stop-driver-spi-20261130-r1/native-r1/full-report.html#TestCase_59_MOTOR_STOP_SPI_FAIL_VMAX_WRITE>)和[目标位置写超时](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-stop-driver-spi-20261130-r1/native-r1/full-report.html#TestCase_65_MOTOR_STOP_SPI_FAIL_TARGET_WRITE>)核对原生错误、最后一帧及片选释放。各读写帧故障均单列执行。 |
| REQ-TIME-002 SPI 前置条件与 API 超时 | [SysTick 关闭](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-stop-driver-spi-20261130-r1/native-r1/full-report.html#TestCase_73_MOTOR_STOP_SPI_SYSTICK_OFF>)及[总线占用](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-stop-driver-spi-20261130-r1/native-r1/full-report.html#TestCase_74_MOTOR_STOP_SPI_SPI_ALREADY_HELD>)不触发 SPI。HAL 观察点验证每帧超时参数 5 ms。实际停止时间和总时限由目标板试验计入。 |

[VectorCAST 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-stop-driver-spi-20261130-r1/native-r1/full-report.html>) · [逐例输入与预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-stop-driver-spi-20261130-r1/native-r1/acceptance.json>) · [运行记录与源码指纹](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-stop-driver-spi-20261130-r1/native-r1/invocation.json>) · [工程 ARM 调用链](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-stop-driver-spi-20261130-r1/arm-readback-r2/readback.json>)

## 2026-11-30 CPU2 停稳寄存器反馈至交接资源申请联测

| 关联项 | 当前软件证据 |
| --- | --- |
| REQ-SWITCH-001 的停稳前置 | [四个寄存器一致](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-stopped-spi-20261130-r1/native-r1/full-report.html#TestCase_53_STOP_POLL_ALL_STOP_FACTS_VALID>)进入资源申请边界，[无 VZERO](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-stopped-spi-20261130-r1/native-r1/full-report.html#TestCase_58_STOP_POLL_VZERO_MISSING>)、[VZERO 与速度矛盾](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-stopped-spi-20261130-r1/native-r1/full-report.html#TestCase_59_STOP_POLL_POSITIVE_MOTION_VZERO_ASSERTED>)和[速度原值非零但解码为零](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-stopped-spi-20261130-r1/native-r1/full-report.html#TestCase_62_STOP_POLL_RAW_NONZERO_DECODED_ZERO>)继续等待。 |
| REQ-SWITCH-001、REQ-FAIL-001 的异常反馈 | [GSTAT 故障位](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-stopped-spi-20261130-r1/native-r1/full-report.html#TestCase_63_STOP_POLL_GSTAT_FAULT_BIT>)、[驱动状态全 1](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-stopped-spi-20261130-r1/native-r1/full-report.html#TestCase_66_STOP_POLL_DRV_STATUS_ALL_ONES>)和[最后一帧 SPI 超时](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-stopped-spi-20261130-r1/native-r1/full-report.html#TestCase_90_STOP_POLL_SPI_DRV_STATUS_DATA>)均未申请资源。真实协调器保留原预约、清理义务与关门状态。 |
| REQ-TIME-002 的停稳反馈新鲜度与交接时限 | [观测跨度达到上限](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-stopped-spi-20261130-r1/native-r1/full-report.html#TestCase_56_STOP_POLL_OBSERVATION_SPAN_EXACT_LIMIT>)通过而[超过上限](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-stopped-spi-20261130-r1/native-r1/full-report.html#TestCase_67_STOP_POLL_SPAN_OVER_LIMIT>)拒绝。[年龄达到上限](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-stopped-spi-20261130-r1/native-r1/full-report.html#TestCase_68_STOP_POLL_EXACT_AGE_LIMIT>)及[服务时达到交接截止](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-stopped-spi-20261130-r1/native-r1/full-report.html#TestCase_81_STOP_POLL_DEADLINE_DURING_SERVICE>)也拒绝。模拟时钟证据用于软件边界，实际总时限继续按目标板试验验收。 |

[VectorCAST 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-stopped-spi-20261130-r1/native-r1/full-report.html>) · [逐例输入与预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-stopped-spi-20261130-r1/native-r1/acceptance.json>) · [运行记录与源码指纹](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-stopped-spi-20261130-r1/native-r1/invocation.json>) · [工程 ARM 调用链](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-stopped-spi-20261130-r1/arm-readback-r2/readback.json>)

## 2026-11-30 CPU2 停稳后的所有权与输出资源授票联测

| 关联项 | 当前软件证据 |
| --- | --- |
| REQ-SWITCH-001 同一预约的资源绑定和业务授权 | [ACTIVE 回读后业务权限通过](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-resource-grant-20261130-r1/native-r2/full-report.html#TestCase_53_RESOURCE_GRANT_VERIFIED_ACTIVE_JOURNAL_AND_AUTHORITY>)及[取消继续沿原接管身份](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-resource-grant-20261130-r1/native-r2/full-report.html#TestCase_54_RESOURCE_GRANT_CANCELLATION_PRESERVES_HANDOVER>)通过。候选票在实际输出绑定过程中不能授权业务动作。 |
| REQ-SWITCH-001、REQ-INVARIANT-001 失配拒绝和保留清理义务 | [输出预约号不符](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-resource-grant-20261130-r1/native-r2/full-report.html#TestCase_58_RESOURCE_GRANT_OUTPUT_RESERVATION_MISMATCH>)、[UART 在移交中易主](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-resource-grant-20261130-r1/native-r2/full-report.html#TestCase_60_RESOURCE_GRANT_UART_LOST_DURING_PROMOTION>)及[移交后票号失配](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-resource-grant-20261130-r1/native-r2/full-report.html#TestCase_61_RESOURCE_GRANT_PROMOTED_RUN_TICKET_MISMATCH>)均拒绝并继续保留原清理记录。此表仅关联授票拒绝和故障锁存子条件。 |
| REQ-JOURNAL-001、REQ-TIME-002 ACTIVE 写入、独立回读与截止 | [写入失败](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-resource-grant-20261130-r1/native-r2/full-report.html#TestCase_63_RESOURCE_GRANT_ACTIVE_JOURNAL_WRITE_FAILURE>)、[回读不一致](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-resource-grant-20261130-r1/native-r2/full-report.html#TestCase_64_RESOURCE_GRANT_ACTIVE_JOURNAL_READBACK_MISMATCH>)、[移交后到期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-resource-grant-20261130-r1/native-r2/full-report.html#TestCase_65_RESOURCE_GRANT_DEADLINE_AFTER_PROMOTION>)及[提交后事实重放](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-resource-grant-20261130-r1/native-r2/full-report.html#TestCase_66_RESOURCE_GRANT_REPLAY_FACT_AFTER_PERSIST>)均锁存拒绝。ACTIVE 介质及电气执行另按后续联测和目标板试验。 |

[VectorCAST 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-resource-grant-20261130-r1/native-r2/full-report.html>) · [逐例输入与预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-resource-grant-20261130-r1/native-r2/acceptance.json>) · [运行记录与源码指纹](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-resource-grant-20261130-r1/native-r2/invocation.json>) · [工程 ARM 调用链](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-resource-grant-20261130-r1/arm-readback-r2/readback.json>) · [首轮原记录](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-resource-grant-20261130-r1/native-r1/invocation.json>)

## 2026-11-30 CPU2 ACTIVE 双槽日志与业务授票联测

| 关联项 | 当前软件证据 |
| --- | --- |
| REQ-SWITCH-001、REQ-JOURNAL-001 授票和独立回读 | [提交并回读后授票](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-active-fram-20261130-r1/native-r1/full-report.html#TestCase_53_ACTIVE_FRAM_COMMIT_READBACK_GRANTS>)、[待取消的持久身份](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-active-fram-20261130-r1/native-r1/full-report.html#TestCase_61_ACTIVE_FRAM_CANCEL_RETAINS_DURABLE_ACTIVE>)核对新增 ACTIVE 的独立回读和业务权限。[独立读超时](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-active-fram-20261130-r1/native-r1/full-report.html#TestCase_62_ACTIVE_FRAM_INDEPENDENT_OWNER_READ_TIMEOUT>)即使已经封存也拒绝业务权限，保持原普通门控和清理义务。 |
| REQ-JOURNAL-001 不完整、损坏及保留恢复意图 | [正文写超时](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-active-fram-20261130-r1/native-r1/full-report.html#TestCase_54_ACTIVE_FRAM_BODY_WRITE_TIMEOUT>)、[提交标记撕裂](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-active-fram-20261130-r1/native-r1/full-report.html#TestCase_56_ACTIVE_FRAM_TORN_COMMIT_MARKER>)、[提交后读取超时](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-active-fram-20261130-r1/native-r1/full-report.html#TestCase_57_ACTIVE_FRAM_FINAL_COMMIT_READ_TIMEOUT>)和[独立读取前损坏](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-active-fram-20261130-r1/native-r1/full-report.html#TestCase_58_ACTIVE_FRAM_CORRUPTION_BEFORE_INDEPENDENT_READ>)分别核对旧意图、拒绝损坏记录及新上下文重新读到 ACTIVE 后的恢复状态。真实掉电和复位继续按目标板计划验收。 |
| REQ-TIME-001、REQ-SWITCH-001 交接截止，待确认封存边界 | [正文写入期间达到截止](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-active-fram-20261130-r1/native-r1/full-report.html#TestCase_60_ACTIVE_FRAM_DEADLINE_DURING_ACTIVE_BODY>)的业务权限拒绝、故障锁存和保留清理义务均符合预期。该例的 6 项差异表明到期后日志仍完成提交。原用例保持失败，封存边界未关闭。[提交完成后到期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-active-fram-20261130-r1/native-r1/full-report.html#TestCase_59_ACTIVE_FRAM_PERSISTED_BUT_EXPIRED_BEFORE_INDEPENDENT_READ>)独立验证到期后拒绝授票。两项均使用模拟时钟。 |

[VectorCAST 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-active-fram-20261130-r1/native-r1/full-report.html>) · [原用例和预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-active-fram-20261130-r1/native-r1/acceptance.json>) · [运行与失败原记录](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-active-fram-20261130-r1/native-r1/invocation.json>) · [工程 ARM 对象及调用核对](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-handover-active-fram-20261130-r1/arm-readback-r2/readback.json>)

## 2026-11-30 CPU2 FRAM 双槽启动与旧凭据隔离

| 关联项 | 当前软件证据 |
| --- | --- |
| REQ-JOURNAL-001 当前入口身份与恢复隔离 | [匹配当前入口](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-live-recovery-20261130-r1/native-r5/full-report.html#TestCase_35_FRAM_RECOVERY_CURRENT_ENTRY_MATCH>)通过。[票号错误](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-live-recovery-20261130-r1/native-r5/full-report.html#TestCase_36_FRAM_RECOVERY_CURRENT_ENTRY_WRONG_TICKET>)、[代次错误](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-live-recovery-20261130-r1/native-r5/full-report.html#TestCase_37_FRAM_RECOVERY_CURRENT_ENTRY_WRONG_GENERATION>)、[实际阶段为 ACTIVE](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-live-recovery-20261130-r1/native-r5/full-report.html#TestCase_38_FRAM_RECOVERY_CURRENT_ACTIVE_IS_NOT_ENTRY>)及[另一槽未提交](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-live-recovery-20261130-r1/native-r5/full-report.html#TestCase_39_FRAM_RECOVERY_INCOMPLETE_PEER_BLOCKS_CURRENT_ENTRY>)均拒绝并清空返回凭据。 |
| REQ-BOOT-001 新启动编号与旧日志 | [旧启动身份仅作历史](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-live-recovery-20261130-r1/native-r5/full-report.html#TestCase_40_FRAM_RECOVERY_PREVIOUS_BOOT_ENTRY_STAYS_HISTORICAL>)能恢复已有日志但拒绝当作当前入口凭据。[相邻有效双副本 A/B](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-live-recovery-20261130-r1/native-r5/full-report.html#TestCase_43_FRAM_RECOVERY_ADJACENT_AB_ALLOCATES_NEXT_INTERVAL>)和[相邻有效双副本 B/A](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-live-recovery-20261130-r1/native-r5/full-report.html#TestCase_44_FRAM_RECOVERY_ADJACENT_BA_ALLOCATES_NEXT_INTERVAL>)均从较新区间继续分配。 |
| REQ-BOOT-001 副本故障和发布禁止 | [A 副本损坏](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-live-recovery-20261130-r1/native-r5/full-report.html#TestCase_41_FRAM_RECOVERY_BAD_BOOT_A_REFUSES_ALLOCATION>)、[B 副本空白](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-live-recovery-20261130-r1/native-r5/full-report.html#TestCase_42_FRAM_RECOVERY_BLANK_BOOT_B_REFUSES_ALLOCATION>)和[版本间隙](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-live-recovery-20261130-r1/native-r5/full-report.html#TestCase_45_FRAM_RECOVERY_BOOT_GENERATION_GAP_REFUSES_ALLOCATION>)均无新写入。[独立回读不符](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-live-recovery-20261130-r1/native-r5/full-report.html#TestCase_46_FRAM_RECOVERY_BOOT_FINAL_READBACK_SUPPRESSES_ID>)保留结果不确定状态并抑制编号发布。本批不覆盖物理掉电或整板门禁执行。 |

[VectorCAST 原生报告](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-live-recovery-20261130-r1/native-r5/full-report.html>) · [用例与预期](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-live-recovery-20261130-r1/plan-r5.json>) · [运行记录和覆盖](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-live-recovery-20261130-r1/native-r5/invocation.json>) · [现行参数头文件复编核对](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-live-recovery-20261130-r1/header-equivalence-r4.json>) · [首轮失败原记录](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-fram-live-recovery-20261130-r1/native-r3/full-report.html>)

## 2026-11-30 SWSR-DSM-044 FRAM 操作、所有权与故障检出追溯

| 需求子条件 | 软件测试与实测 |
| --- | --- |
| FRAM 访问操作与所有权的正向控制 | [共用操作序列](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-legacy-ct39-current-20261130-r1/native/full-report.html#TestCase_1_L39_FRAM_COMMON_9601>)和[按序核对所有权](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-legacy-ct39-current-20261130-r1/native/full-report.html#TestCase_2_L39_FRAM_OWNERSHIP_ORDERED>)保留正常序列及 72 项所有权观察。两条均在 24 条通过的正向用例中。 |
| 访问范围、无效所有权及禁写保护的故障检出 | 原 11 个故障版本覆盖票据有效性、所有权覆盖、读权限写入、跨上下文操作、普通禁写、保留区、归还失败和电源保护。各版本均在对应原断言处失败，恢复基准映像后正常控制通过。[11 项逐例记录](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-legacy-ct39-faults-20261130-r1/fault-replay.json>) |
| 失败位置与后续动作的观察有效性 | 81 个注入点分别验证首次中止，其退出码、首条诊断及中止前完成计数均匹配原记录。[81 条逐例中止记录](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-legacy-ct39-faults-20261130-r1/abort81/invocation.json>) |

主机运行使用模拟的 SPI、电源及执行上下文。实体器件写后读回、掉电断点、重新上电及数据保留的判定仍按 CPU2-P4-06 取证。[目标板与台架清单](<CPU2目标板与台架验证实施清单.md#执行项>)

## 2026-11-30 CT09 接口流水线现行配置下的需求追溯

[CT09 完整正向用例](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-legacy-ao-context-20261130-r1/raw-group-09-20-rebound-reachable/full-report.html#TestCase_1_INTERFACE_SEQLOCK09_ORDER_ALL_GROUPS>)依次执行 14 组原断言。候选采用现行安全 AO 与 SIL 继电器模式，启用与关闭 AO 的端到端用例均执行。其余 14 条用例验证对应组的预期首错及退出行为。全部 15 条用例、495 项比较和 15 条进程退出记录与原预期一致。

| 软件需求子条件 | 当前软件证据 |
| --- | --- |
| SWSR-DSM-021、022 配置及输入投影 | 检查配置投影的关联、独立代次启动、错误输入重叠、时效重算、停机后边界和错误入站。 |
| SWSR-DSM-023、024 结果发布和撤销 | 检查候选故障交接、结果票据与状态绑定，包含跟踪更新、撤销及重新发布。 |
| SWSR-DSM-025 输出参与 | 按现行配置覆盖启用与关闭 AO 两条端到端用例及输出绑定。 |

同批 CT20 的 12 条原回归全部通过。实体传感器、物理 AO 与触点、整机响应时间及生产准入仍按各自证据验收。[原生比较与退出读回](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-legacy-ao-context-20261130-r1/current-output-candidate-readback.json>)

## 2026-11-30 SWSR-DSM-021、053 会话配置封印与拒绝追溯

[CT08 完整用例](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ct08-session-crc-20261130-r1/raw-direct-08-rawvalues/full-report.html#TestCase_1_SESSION08_ORDER_ALL_GROUPS>)在现行配置下通过 13 组原观察，附带 13 条首错检查，14 条、434 项原生比较全部匹配。

| 需求子条件 | 主机实测 |
| --- | --- |
| SWSR-DSM-021 会话输入及配置身份 | 正常会话通过独立 SSCC 值、反码及身份校验。跨配置拼接即使用正确的候选校验值重封，仍拒绝。 |
| SWSR-DSM-053 候选损坏及异常输入拒绝 | 改写方式 5 投影并重封后仍拒绝。完整输出源的 260 个单字节损坏逐一被拒绝。旧 HART 模式、美式电流制式和负量程下限在现行安全配置中分别返回对应拒绝字段，并清零独立输出。 |

AO 原值保留和拒绝检查在主机运行。实际输出资格、设备参数和整机安全处置仍按软件集成及台架计划验证。[三组小端向量及退出读回](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ct08-session-crc-20261130-r1/current-ct08-readback.json>)

## 2026-11-30 SWSR-DSM-021、025 输出配置冻结与发布追溯

| 需求子条件 | CT35 主机实测 |
| --- | --- |
| SWSR-DSM-021 配置身份与发布 | 检查完整来源封印、健康状态、空指针和双向别名；执行实际失效、暂存、激活和捕获接口；新一代配置拒绝与旧测量快照混用，旧冻结输出保持原值。 |
| SWSR-DSM-025 输出配置及诊断 | 检查四路参加与停用、错误通道和字段、半格与极值量化、安全 AO 及可选关闭。正向值经同一冻结配置产生软件 AO 目标和继电器目标。 |

[CT35 九组原生用例](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ct35-current-output-contract-20261130-r1/raw-output-group-fullr2/full-report.html#TestCase_11_OUTPUT_ORDER35_ORDER_ALL_GROUPS>)与九条首错用例共完成 230 项比较。主机候选的通道停用检查验证配置及计算层语义；试跑 Profile 限定和正式四路要求仍由对应入口及台架证据验证。

## 2026-11-30 SWSR-DSM-025 继电器目标与反馈组合追溯

| 子条件 | 软件证据 |
| --- | --- |
| 四路参与时的未就绪及故障目标 | `CT37_ORDER_PASS_ALL` 验证四路均为报警断开、历史清零，启用 AO 时为 22.0 mA。仍保留全过程正常目标、坏输入和无部分结果的断言。 |
| 工程试跑的停用通道计算 | 同一用例检查 48 组目标模式组合。参与通道按模式处理，停用通道从目标和反馈比较中排除。266,240 种反馈组合覆盖缺失、不一致及混合目标。 |
| Profile 资格边界 | 普通 Debug 与工程 Debug 的链接路径分别核对。同期 Profile 主机用例检查默认生产查找及工程候选生产标志，实体通道资格与正式四路要求由相应入口和台架验收。 |

[CT37 原生用例](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ct37-output-targets-20261130-r1/raw-direct-37-current/full-report.html#TestCase_1_CT37_ORDER_PASS_ALL>) · [退出及 ARM 对照](<../../../VectorCAST/reports/cpu2-batch18-20261109/cpu2-ct37-output-targets-20261130-r1/current-ct37-readback.json>)
