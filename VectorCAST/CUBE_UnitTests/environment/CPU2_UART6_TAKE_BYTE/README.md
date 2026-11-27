# CPU2 UART6 原始字节与 STOP 单元测试

本环境在工程版中运行 CPU2 串口所有权、ISR 字节入队和线程读取代码。时钟、HAL 及寄存器由主机夹具提供。14 条原始字节用例有 280 项比较，6 条原 STOP 回归有 97 项比较。每个用例在独立测试进程中执行。

| 用例前缀 | 验证内容 |
| --- | --- |
| `UART6_RAW_BYTE_` | 分辨两个字节及各自的64位捕获时刻、处理空队列、指针和线程边界、未接管、HELLO与STOP阶段、半帧、真实所有权丢失、过时代次、时钟错误和队列容量错误 |
| `UART6_STOP_CURRENT_` | STOP请求、应答候选、跨调用重同步、静默观察及所有权归还 |

`OLD_GENERATION` 用例先经 ISR 真正入队，再直接把队首字节的代次改为上一代，模拟迟到数据。其它读取用例通过串口回调和实际所有权控制函数建立起始条件。失败时使用非零的字节和时间哨兵验证调用者输出。VectorCAST 以 `SensorSafeUart6_IsActive` 为用例挂接点，用例中的观察代码直接调用被测 `SensorSafeUart6_TakeHelloProbeByte`。这套结果适用于主机上的软件机制，板端中断时序和真实UART传输须分别验证。

## 准备环境

在完整仓库根目录打开 PowerShell，使用安装了 VectorCAST/C++ 内置 MinGW C 和 Python 3.9 以上版本的 Windows 主机。设置 `VECTORCAST_DIR` 为本机 VectorCAST 安装目录。

```powershell
$bundle = 'VectorCAST/CUBE_UnitTests/environment/CPU2_UART6_TAKE_BYTE'
py -3 "$bundle/prepare.py" --check
py -3 "$bundle/prepare.py"
if ($LASTEXITCODE -ne 0) { throw '准备工作区失败' }
Set-Location -LiteralPath 'VectorCAST/CUBE_UnitTests/build/uart6-take-byte'
$cli = Join-Path $env:VECTORCAST_DIR 'clicast.exe'
$env:PATH = "$env:VECTORCAST_DIR;$env:VECTORCAST_DIR/MinGW/bin;$env:PATH"
$name = 'CPU2_UART6_PROTOCOLS_ENGINEERING_R1'
& $cli -lc ENvironment Build "$name.env"
if ($LASTEXITCODE -ne 0) { throw '构建失败' }
& $cli -lc -e $name -u sensor_safe_uart6 ENvironment Unit Appendix (Resolve-Path -LiteralPath 'appendix.inc').Path
if ($LASTEXITCODE -ne 0) { throw '观察代码安装失败' }
& $cli -lc -e $name ENvironment REBuild_range_data
if ($LASTEXITCODE -ne 0) { throw '参数范围准备失败' }
& $cli -lc -e $name TESt SCript Run (Resolve-Path -LiteralPath 'take-byte-and-stop.tst').Path
if ($LASTEXITCODE -ne 0) { throw '用例导入失败' }
& $cli -lc -e $name TESt User Add
if ($LASTEXITCODE -ne 0) { throw '测试驱动准备失败' }
& $cli -lc -e $name EXecute All execution.html
& $cli -lc -e $name Reports Custom Full full-report.html
```

每次准备均从当前仓库复制源码清单中的90份输入，源码改动后需使用新的本地测试环境并重新执行。原始 STOP 观察代码、字节读取观察代码和合并用例随库维护。编译宏为 `CPU2_INTERFACE_LEVEL_ENGINEERING=1`、`USE_HAL_DRIVER`、`STM32F429xx` 与 `__USE_MINGW_ANSI_STDIO`。模板将 HAL 支持头引用的5个源码文件解析到同次复制的源树。
