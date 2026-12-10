/**
 * @file app_main.h
 * @brief CPU2 Application 初始化和主循环调度入口。
 *
 * app_main.h
 *
 *  Created on: Mar 13, 2025
 *      Author: 1
 */

#ifndef CUBE_CPU2_APP_MAIN_H
/* CUBE_CPU2_APP_MAIN_H 是本头文件的包含保护标记；首次展开后置位，防止重复包含造成类型或接口重复定义。 */
#define CUBE_CPU2_APP_MAIN_H

#include <stdint.h>


/**
 * @brief 按安全启动顺序初始化电源监控、参数、位置、通信、输出和电机子系统。
 *
 * 先启动 24 V 电源监控，再加载设备参数和恢复编码器位置；只有位置可信时才开放掉电紧急保存。
 * 随后初始化 HART、扭力、主机 Modbus、继电器和 AO，最后在电源门禁允许时初始化电机，并在故障信息模块就绪后重新发布启动阶段锁存的最高优先级错误。
 *
 * 主程序初始化。
 *
 * @note 电源监控或位置恢复失败会保持运动禁止；AO 初始化失败只记录辅助输出状态，不覆盖更高优先级的整机启动故障。
 */
void App_Init(void);

/**
 * @brief 主循环本身不直接做测量，它更像一个“调度器”。
 *
 * 进入主业务分派前，先在线程态处理电源监控延后故障、紧急保存报告、电机运行位置、扭力通信超时、主机通信日志和模拟量输出诊断。
 * 每轮循环只做一件最高优先级的事，优先级从高到低如下。
 * 1. 接收侧刚送进来的原始命令（new_command_ready）。
 * 2. 已经挂到 g_deviceParams.command 的正式命令。
 * 3. 测量命令失败后的自动恢复检查。
 * 4. 系统完全空闲时的错误兜底。
 * 5. 本轮尾声的参数延迟保存和统一节拍延时。
 * 最新串口原始命令和正式设备命令都会取消等待中的自动恢复，防止旧恢复动作抢在用户新命令前执行；恢复模块只决定本轮是否已处理以及是否需要重跑命令，实际命令选择与执行仍由主循环统一完成。
 * 这样设计的目的，是避免“错误态”或“后台任务”抢在新命令前面执行，从而把恢复动作、重试动作、强制运动动作卡死。
 * 恢复分支、错误兜底和普通循环尾声都会推进参数延迟保存并保留 50 ms 主循环节拍；前两类分支完成后立即返回，不再执行本轮后续业务。
 *
 * 主循环任务。
 */
void App_MainLoop(void);

/* 安全请求独立返回原因，当前不具备接受条件时不得先发送 ACK。 */
typedef enum {
    APP_INTERFACE_START_NOT_ADMITTED = 0,
    APP_INTERFACE_START_NOT_READY,
    APP_INTERFACE_START_BUSY,
    APP_INTERFACE_START_ACCEPTED
} AppInterfaceStartResult;

/*
 * 函数用途：为界位安全开始提供独立于普通 pending 队列的受检请求入口。
 * 调用场景：主循环线程解析到串口命令 17 后调用，不从中断或临界区调用。
 * 关键约束：拒绝不改变普通命令、自动恢复和硬件；未具备安全运行资格时不能报告接受。
 */
AppInterfaceStartResult App_RequestInterfaceLevelStart(void);
#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
#include "../../Services/Safety/Public/safety_output_access.h"
/* 借读线程实际原活动；存在时仍须检查result，调用方不得归还或另造替代票。 */
uint8_t App_ReadCurrentOrdinaryActivity(SafetyOutputActivityLease *activity);
/* 只读确定拒绝项；返回0不等于接受、配置合格或取得资源，短临界区内无硬件/日志操作。 */
uint8_t App_ReadInterfaceStartBlocker(AppInterfaceStartResult *reason);
/* PendSV只登记当前活动取消；返回1表示请求已登记，真实停止由主循环确认。 */
uint8_t App_QueueInterfaceLevelCancel(void);
/* 动作边界只读待处理取消；不消费，不授予运行或恢复权限。 */
uint8_t App_HasPendingInterfaceLevelCancel(void);
#endif

/* 只在真实安全活动持有期间接受取消，不冒充停止完成。 */
uint8_t App_RequestInterfaceLevelCancel(void);
uint8_t App_IsInterfaceLevelActive(void);


#endif
