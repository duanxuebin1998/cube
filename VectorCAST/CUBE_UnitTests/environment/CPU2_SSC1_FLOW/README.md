# CPU2 工程版 SSC1 接收流程软件集成

20 条用例从模拟串口逐字节送入报文，覆盖收帧、真实 CRC32C、Frame、Profile、Monitor，以及 Bench_RunFlow 向业务运行核交付样本或报告外部故障的边界。设备时钟、串口队列、运行核接收端及运动反馈由主机提供。各用例的输入与 400 项预期值保存在 cases-and-inputs.json，VectorCAST 导入文件为 CPU2_SSC1_FLOW.tst。

## 重建

1. 在仓库根目录运行 `py -B VectorCAST/CUBE_UnitTests/environment/CPU2_SSC1_FLOW/prepare_rebuild.py`，核对 109 个产品及头文件和测试材料指纹。
2. 以相同命令附加 `--build-name ssc1-flow-replay-01`。脚本在 VectorCAST 的 build 下创建一个新工作区，复制所需产品输入，生成该目录专属的环境文件、缓存配置及主机数据对象。默认使用 C:/VCAST，可通过 `--vcast` 指定 VectorCAST 目录。
3. 在新工作区中，用 VectorCAST/C++ 的 MinGW Native 配置构建 CPU2_SSC1_FLOW.env，执行 REBuild_range_data，导入本目录的 CPU2_SSC1_FLOW.tst，执行 TESt User Add。导出加载的测试定义后运行 Execute All，再导出 Reports Custom Full。软件环境为 VectorCAST 26.sp3，已登记的版本和变更以实际运行收据为准。
4. 逐例对照 cases-and-inputs.json 中的 expected 字段、实际测试进程和运行报告。软件集成证据归入 CPU2_SSC1_FLOW，主机设施不提供实物停止成功或生产准入证明。

两份配置模板使用相对角色标记，准备脚本在新工作区替换为实际路径。flow-prefix.h 和 flow-observer.h 提供主机端口及观察，flow-trials.h 是逐字节试验数据。host_data.c 提供原工程需要的两个主机数据对象。工作区已存在或受控输入发生变化时，脚本停止并显示原因。
