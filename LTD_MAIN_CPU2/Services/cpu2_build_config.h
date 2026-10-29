/*
 * 文件职责：统一维护CPU2串口命令策略、产品选项和日志，普通Debug、Release与台架共用。
 * 维护约束：保留既有默认值及外部覆盖规则；调整取值时同步编译开关维护清单。
 * 构建边界：工程、模拟和测试辅助宏仍由对应目标定义，不在此处补零或开放准入。
 */
#ifndef CPU2_BUILD_CONFIG_H_
#define CPU2_BUILD_CONFIG_H_

/* CMake与CubeIDE共用DEBUG身份：Debug接收USART1命令，Release关闭接收。 */
#if defined(DEBUG)
#define CPU2_USART1_COMMAND_RX_ENABLED 1U
#else
#define CPU2_USART1_COMMAND_RX_ENABLED 0U
#endif

/* 产品选项：保持当前真实测量与运动行为。 */

/* 固定点监测默认读真实传感器；1为样机虚拟数据，正式程序保持0。 */
#ifndef ENABLE_SINGLE_POINT_MONITORING_PROTOTYPE
#define ENABLE_SINGLE_POINT_MONITORING_PROTOTYPE 0U
#endif

/* 国标比较默认使用标准密度；0选择工况密度，当前保持1。 */
#ifndef GB_COMPARE_USE_STANDARD_DENSITY
#define GB_COMPARE_USE_STANDARD_DENSITY 1
#endif

/* 默认保留电机运行中的线速度补偿，当前为1。 */
#ifndef MOTOR_LINEAR_SPEED_COMP_ENABLE
#define MOTOR_LINEAR_SPEED_COMP_ENABLE 1
#endif

/* 临时广播保持1；无线桥问题收口时须同步处理V4发送地址和应答地址校验。 */
#define MULTIPARAM_V4_TEMP_FORCE_BROADCAST_TX 1U

/* 诊断日志：这里只控制原有详情，不改变错误和状态处理出口。 */

/* 无线AT详情默认关闭；失败和业务摘要继续沿用原输出。 */
#ifndef CH9141_AT_VERBOSE_LOG
#define CH9141_AT_VERBOSE_LOG 0U
#endif

/* DSM详情默认未定义；按需取消下一行注释启用，定义为0仍会开启。 */
/* #define DEBUG_DSM */

/* 上位机通信详情默认关闭。 */
#define DEBUG_HOSTCOMMU 0

/* Modbus通信详情默认关闭，与上位机通用详情分别维护。 */
#define DEBUG_HOSTCOMMU_MODBUS 0

/* UART6细粒度收发详情默认关闭，避免额外串口负载。 */
#define DEBUG_UART6 0

/* 启动时完整参数打印保持开启；原打印仍在线程上下文执行。 */
#ifndef DEVICE_PARAMS_BOOT_FULL_PRINT_ENABLE
#define DEVICE_PARAMS_BOOT_FULL_PRINT_ENABLE 1U
#endif

/* 电机初始化位置详情默认关闭，避免影响启动阶段电机和SPI时序。 */
#ifndef MOTOR_INIT_POSITION_DETAIL_PRINT_ENABLE
#define MOTOR_INIT_POSITION_DETAIL_PRINT_ENABLE 0U
#endif

/* 称重详情默认未定义；按需取消下一行注释启用，定义为0仍会开启。 */
/* #define WEIGHT_DEBUG */

#endif /* CPU2_BUILD_CONFIG_H_ */
