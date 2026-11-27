# 传感器通信协议资料索引

更新日期：2026-11-11

本目录保存 CPU2 与传感器之间的内部通信协议资料，包括传统 DSM 通信、多参数传感器通信协议、新一代安全通信协议卷、SIL 设计理由和验证证据映射。

## 统一命名

- 协议正式名称统一为“多参数传感器通信协议”。
- `多参数传感器通信协议 V3.0`：当前用于 LTD 传感器。
- `多参数传感器通信协议V4.0`：当前用于 DM4 传感器。
- LTD、DM4是传感器类型，不是协议名称。V3.0与V4.0属于同一协议的不同版本，但参数地址和部分模式命令不兼容。
- R01只表示协议版本。当前R01为`3.0`时对应现有LTD，R01为`4.0`时对应现有DM4；以后LTD采用V4.0时，不能再用R01区分LTD和DM4。

## 文档索引

| 文档 | 内容 |
| --- | --- |
| [多参数传感器通信协议历史版本说明.md](DM4传感器协议/多参数传感器通信协议历史版本说明.md) | 汇总2020年至2026年V1.0～V4.0修订，说明当前LTD使用V3.0、当前DM4使用V4.0，以及版本识别和类型识别的边界 |
| [多参数传感器通信协议V4.0.md](DM4传感器协议/多参数传感器通信协议V4.0.md) | V4.0正式正文；当前实现对象为DM4，采用2026-10-24修订；参数地址与D/S/L/C命令不兼容V3.0，主动帧72字节，新旧V4布局不混用 |
| [DM4传感器协议/README.md](DM4传感器协议/README.md) | DM4当前采用V4.0的资料入口和原始工作簿索引；DM4是传感器类型，不作为协议正式名称 |
| [DSM传感器协议/README.md](DSM传感器协议/README.md) | CPU2 UART6 与 DSM CPU1 传感器之间的传统 `C + 单字符命令` 协议入口，包含上游自动同步副本、来源清单、CUBE 当前命令子集和适配边界 |
| [Newhall称重传感器协议/README.md](Newhall称重传感器协议/README.md) | 独立 MSP430FR2476 称重主控的 `19200 8N1` UART 协议归档，包含当前 `0x83` 全量帧、未启用 `0x81/0x82` 组包、下行查询、BCC、字段格式和联调边界；CUBE协议31已实现CPU2被动接收`0x83`重量/温度帧并由CPU3显示，真实串口和整机联调仍未完成 |
| [传感器安全协议SIL/README.md](传感器安全协议SIL/README.md) | 安全通信0x03、DM4 Profile 2及V6.32规则集2的协议、计算规范与通信示例入口 |
| [sensor_safe_protocol.json](golden_frames/sensor_safe_protocol.json) | 控制帧、92 字节 DM4 安全运行帧、退役报文格式0x01拒绝和异常注入的确定性 golden vectors |
| [sensor_safe_profiles.json](golden_frames/sensor_safe_profiles.json) | Profile 机器契约和生产准入状态；当前 `DM4运行数据Profile` 生产准入关闭 |
| [sensor_safe_dm4_params.json](golden_frames/sensor_safe_dm4_params.json) | `DM4运行数据Profile` 字段映射和安全参数摘要开放项 |
| [sensor_safe_protocol_v1.json](golden_frames/sensor_safe_protocol_v1.json) | 退役报文格式0x01的历史向量，只用于追溯和负向测试 |

安全通信对接使用[协议正文](传感器安全协议SIL/01_现行协议/传感器安全通信协议.md)、[摘要计算规范](传感器安全协议SIL/01_现行协议/DM4安全摘要计算与参数绑定规范.md)、[通信示例](传感器安全协议SIL/01_现行协议/连接与测量通信示例.md)及[适配说明](传感器安全协议SIL/01_现行协议/DM4模板白名单摘要计算与适配说明.md)，适用0x03、DM4 Profile 2和V6.32规则集2。

### 传感器安全通信检查

现有CPU2、工具和golden_frames/下JSON使用报文格式0x02，与现行0x03规范的对照见[修订记录](传感器安全协议SIL/03_实施与验证/传感器安全通信协议修订记录.md)。工具入口、VectorCAST迁移及实际检查结果按[验证记录](传感器安全协议SIL/03_实施与验证/传感器安全通信协议验证记录.md)对应日期追溯。

### 传统 DSM 协议检查

传统 DSM 协议的契约工具位于唯一真源仓库 `D:\keil_workspace\DSM_CPU1_SIL`。先在该目录运行 `py -X utf8 tools\check_dsm_protocol_contract.py`，再运行 `powershell -NoProfile -ExecutionPolicy Bypass -File .\tools\sync_dsm_sensor_protocol_to_cube.ps1 -CubeRoot D:\CUBE -Check`。两项通过只证明上游协议制品自洽且 CUBE 副本哈希一致，不能证明 CPU2 已兼容全部维护线或真实 UART/传感器行为；当前差异见 [2026-07-18 DSM 传感器协议适配复查](../../03_问题分析与整改/未处理/2026-07-18_DSM传感器协议适配复查.md)。

## 维护口径

- 本目录只维护 CPU2 与传感器之间的内部协议，不维护 CPU2/CPU3 共享寄存器协议。
- DM4现行R02、参数130以后地址及C线命令以2026-10-24工作表和正式正文为准；旧原件保留追溯，同名PDF尚未重新导出。
- 多参数传感器通信协议按版本维护；当前LTD使用V3.0，当前DM4使用V4.0。不得跨版本套用参数地址或模式命令，也不得用协议版本号长期代替传感器类型标识。
- Newhall 协议当前作为独立称重主控参考资料归档；只有后续完成 CUBE 端口、解析、故障和新鲜度适配后，才能改写为 CUBE 当前实现。
- DSM CPU1 传统串口协议正文以 `D:\keil_workspace\DSM_CPU1_SIL\docs\01_协议与接口\DSM_CPU1对外通信协议.md` 为唯一真源；CUBE 副本通过源仓库同步脚本更新，不在本目录直接修改。
- 若新协议后续暴露到 CPU3、外部 Modbus、SI7000 或 Wartsila 协议，应同步更新对应协议目录和 `../CPU2_CPU3协议变更记录.md`。
- `传感器安全协议SIL/` 是新一代安全通信协议的正式维护入口；当前 Markdown 为维护正文，同名 PDF 是阅读导出件，不作为权威正文。
- 标准名、协议字段名和命令名可保留英文；项目解释和执行计划优先使用中文。
