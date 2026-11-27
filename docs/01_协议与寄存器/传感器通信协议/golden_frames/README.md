# 传感器安全通信Golden Frames

本目录的JSON使用安全通信报文格式0x02、DM4 Profile 2及2026-10-24版R02，保存确定性字节和预期结果。V6.32配套0x03/规则集2的对接字节见[通信示例](../传感器安全协议SIL/01_现行协议/连接与测量通信示例.md)，规范与既有实现的对照见[修订记录](../传感器安全协议SIL/03_实施与验证/传感器安全通信协议修订记录.md)。

## 文件

| 文件 | 用途 |
| --- | --- |
| `sensor_safe_protocol.json` | 旧实现wire format 0x02公共线格式、控制帧、A2 运行帧、CRC32C、退役格式拒绝和异常帧固定向量 |
| `sensor_safe_profiles.json` | SensorSafe Profile 注册、规范化摘要、DM4 字段和生产准入状态；当前生产目录为空 |
| `sensor_safe_dm4_params.json` | DM4 参数 0～12 运行映射，以及尚未冻结的安全参数摘要候选清单 |
| `sensor_safe_protocol_v1.json` | 已退役 V1 的历史线格式和固定向量，只用于追溯与负向测试 |
| `sensor_safe_param_digest_v1.json` | 已退役 V1 的历史参数摘要向量 |

## 生成与校验

已有工具入口如下，具体执行结果按[验证记录](../传感器安全协议SIL/03_实施与验证/传感器安全通信协议验证记录.md)追溯。

```powershell
py -B tools\sensor_safe_contract.py
py -B tools\check_sensor_safe_contract.py
```

第一条命令生成或覆盖三份JSON，须在已授权的机器契约实施范围内使用。契约检查器核对JSON、报文字节与CPU2头文件的常量、偏移、枚举、位掩码和DM4布局。向量按完整受控输入生成，禁止只改结果值。

## 配置与证据

JSON中的production_admitted=false、空生产目录及null正式摘要表示所选功能保持未准入。非生产参考摘要用于编码对照，正式设备使用获准配置与独立绑定记录。0x01历史JSON用于退役格式追溯及拒绝输入。

0x02健康密度状态参考值为0x00000078，液位语义参考值为0x00000099，运行负载/完整帧为44/92字节。JSON示例配置、参数清单和CRC按其自身版本解释。当前单元测试入口与迁移覆盖从验证记录及VectorCAST工程追溯。

现行SSC1/SSP1编码、84/13项清单和V6.32规则集2定义见[摘要计算规范](../传感器安全协议SIL/01_现行协议/DM4安全摘要计算与参数绑定规范.md)。
