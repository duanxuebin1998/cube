# 传感器安全通信 Golden Frames

本目录保存传感器新一代安全通信协议的确定性测试向量，供协议实现、跨 CPU 联调和自动门禁共同使用。JSON 文件只记录可复算的字节序列、CRC 与预期结果，不登记真实设备验证结论。

## 文件

| 文件 | 用途 |
| --- | --- |
| `sensor_safe_protocol.json` | 当前 wire format 0x02 公共线格式、控制帧、A2 运行帧、CRC32C、退役格式拒绝和异常帧固定向量 |
| `sensor_safe_profiles.json` | SensorSafe Profile 注册、规范化摘要、DM4 字段和生产准入状态；当前生产目录为空 |
| `sensor_safe_dm4_params.json` | DM4 参数 0～12 运行映射，以及尚未冻结的安全参数摘要候选清单 |
| `sensor_safe_protocol_v1.json` | 已退役 V1 的历史线格式和固定向量，只用于追溯与负向测试 |
| `sensor_safe_param_digest_v1.json` | 已退役 V1 的历史参数摘要向量 |

## 生成与校验

```powershell
py -B tools\sensor_safe_contract.py
py -B tools\check_sensor_safe_contract.py
py -B tools\check_sensor_safe_host_tests.py
```

向量生成必须保持确定性；需要修改协议字段或 CRC 覆盖范围时，应先更新正式协议说明和生成器，再重新生成并通过契约检查，禁止手工只改 JSON 结果。SensorSafe 契约检查器还会解析 CPU2 SensorSafe 头文件，要求 C 侧帧常量、字段偏移、枚举、位掩码和 DM4 布局与 JSON 完全一致。

`production_admitted=false`、空生产目录和 `null` 正式摘要是当前失败关闭状态，不得用示例摘要填充后绕过。报文格式0x01仅保留历史 JSON 向量用于追溯和当前实现的负向拒绝测试；其专用生成器、检查器和产品代码均已删除，不属于当前产品发布门禁。
