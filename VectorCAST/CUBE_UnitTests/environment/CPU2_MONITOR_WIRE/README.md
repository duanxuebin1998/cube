# CPU2 Monitor 工程版接收时限测试

本包提供两套独立的 VectorCAST 主机测试。它们使用同一份当前 CPU2 产品源码、工程宏 `CPU2_INTERFACE_LEVEL_ENGINEERING=1` 和主机编译器 VectorCAST MinGW C。原始输入和预期见[用例依据](用例依据.md)。

| 使用哪套 | 测试对象 | 用例 / 比较 | 报告的含义 |
| --- | --- | ---: | --- |
| `bench` | V6.32 台架 SSC1 专用入口 `PublishSsc1Bench` | 27 / 491 | 验证92和142字节的台架适配、填充预算、首帧与帧间限时、失效后撤销快照 |
| `rules3` | 普通发布入口 `Publish` 对照规则集3时限 | 29 / 488 | 对照历史时限和当前 Monitor 行为，失败项保留作为差距证据 |

常规 CPU2 的线格式是0x02；V6.32 的 SSC1 线格式为0x03，原始契约使用规则集2。V6.32现行配套为0x03、Profile 2、规则集2，STOP 完整事务期限为150毫秒。rules3 用例保留历史议案的判据。本工程输入是已经解析的运行帧，未执行线格式解析、STOP事务或设备配对。两套用例应分开导入、执行、导出和统计，避免将台架入口的通过数量计为普通入口的协议通过数量。生产准入、目标机时序和现场动作需各自的证据。[规则集变更说明](../../../../docs/01_协议与寄存器/传感器通信协议/传感器安全协议SIL/01_现行协议/DM4_SSC1规则集3_STOP事务时限变更.md)

## 创建并打开独立环境

需要 Windows 版 VectorCAST/C++（带内置 MinGW C）、可用许可证和 Python 3。使用包含本目录与 CPU2 源码的完整仓库副本。在仓库根目录打开 PowerShell，通过 `$group` 选择一套。下面以 `bench` 为例；改为 `rules3` 重复操作即可创建另一套独立工作区。

```powershell
$group = 'bench'
$bundle = 'VectorCAST/CUBE_UnitTests/environment/CPU2_MONITOR_WIRE'
py -3 "$bundle/prepare.py" $group
if ($LASTEXITCODE -ne 0) { throw '工作区准备未完成' }
Set-Location -LiteralPath "VectorCAST/CUBE_UnitTests/build/monitor-wire-$group"
```

工作区保存在库内的 VectorCAST 构建目录。重复使用时直接进入先前创建的对应工作区。准备程序以自身位置解析产品源码、夹具和头文件位置，同时生成本地缓存路径。将整个仓库移到其它路径后，在新位置准备新的工作区。

在该工作区执行以下命令。`VECTORCAST_DIR` 指向本机 VectorCAST 安装目录。若尚未设置，在当前终端为它指定实际安装路径。

```powershell
$cli = Join-Path $env:VECTORCAST_DIR 'clicast.exe'
$env:PATH = "$env:VECTORCAST_DIR;$env:VECTORCAST_DIR/MinGW/bin;$env:PATH"
& $cli -lc ENvironment Build CPU2_MONITOR_WIRE.env
if ($LASTEXITCODE -ne 0) { throw 'VectorCAST 构建失败' }
& $cli -lc -e CPU2_MONITOR_WIRE ENvironment REBuild_range_data
if ($LASTEXITCODE -ne 0) { throw '参数范围准备失败' }
& $cli -lc -e CPU2_MONITOR_WIRE TESt SCript Run selected.tst
if ($LASTEXITCODE -ne 0) { throw '用例导入失败' }
& $cli -lc -e CPU2_MONITOR_WIRE TESt User Add
if ($LASTEXITCODE -ne 0) { throw '测试驱动准备失败' }
```

在 VectorCAST 图形界面打开该工作区中的 `CPU2_MONITOR_WIRE.vce`，选择 `monitor_wire_observer → Cpu2MonitorWire_Run`。确认用例名称以 `MW_SSC1_`（27条）或 `MW_RULE3_`（29条）开头，然后执行该组并分别保存执行报告。两组均启用语句与分支插桩。报告中保留每条比较、失败项和当时的源码版本。

只核对本地路径时，可在仓库根目录执行 `py -3 "$bundle/prepare.py" $group --check`。
