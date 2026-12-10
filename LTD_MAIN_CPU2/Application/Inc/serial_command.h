/*
 * serial_command.h
 *
 * 文件职责：声明串口命令接收、线程态处理和延后报告接口。
 */

#ifndef INC_SERIAL_COMMAND_H_
/* INC_SERIAL_COMMAND_H_ 是本头文件的包含保护标记；首次展开后置位，防止重复包含造成类型或接口重复定义。 */
#define INC_SERIAL_COMMAND_H_

#include <stdint.h>
#include "../../Services/cpu2_build_config.h"
#include "../../Services/Safety/Public/safety_output_access.h"

/**
 * @brief 在 USART1 中断中记录一个调试串口接收字节。
 *
 * @details 调用场景：USART1 IDLE 中断遍历 DMA 接收块时调用。
 * @note 关键约束：中断内不打印、不阻塞、不执行命令，只记录完整帧状态。
 */
void SerialCommand_RxByteFromIsr(uint8_t byte);

/**
 * @brief 复制并处理一条已就绪的串口帧。
 *
 * @details 调用场景：主循环确认 new_command_ready 后调用。
 * @note 关键约束：先复制完整帧再开放下一帧接收，避免执行期间缓冲区被覆盖。
 */
/* activity是本轮显式原票；TEST/PWRTEST还需准入开放，查询不借用硬件权限。 */
void SerialCommand_ProcessReady(SafetyOutputActivityLease activity);

/* 在既有短临界区暂存纯查询并释放收帧槽；不切换测量，回复留到主循环，重复查询合并。 */
uint8_t SerialCommand_DeferReadOnlyReadyLocked(void);

#if defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)
/* 上次界位持久交接不清楚时，只保留只读诊断。 */
void SerialCommand_ServiceInterfaceBootLock(void);
#endif

#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
/* 仅在线程尚未持普通活动票时调用；其它命令留给原调度路径。 */
uint8_t SerialCommand_TryProcessInterfaceReady(void);
/* 真实安全关门的线程短临界区中标记已收/半帧为旧请求，不清STOP/查询或执行命令。 */
uint8_t SerialCommand_CloseOrdinaryReadyForHandoverLocked(void);
/* 安全活动动作前只在线程优先消费完整STOP；仍由原分发器决定取消归属，不直接停机或清债。 */
uint8_t SerialCommand_TryProcessInterfaceStop(void);
/* 线程只读观察完整合法STOP，不消费帧、不回复、不请求硬件；动作提交边界可调用。 */
uint8_t SerialCommand_PeekInterfaceStop(void);
/* 临界区仅查询当前帧标记/原状态；完整参数预检及拒绝回复只在线程执行。 */
uint8_t SerialCommand_InterfaceReadyMaySwitchOrdinary(void);
void SerialCommand_PrecheckInterfaceReady(void);
#endif

/**
 * @brief 严格解析并分发 CPU2 调试串口命令。
 *
 * @details 调用场景：主循环取得完整且未超长的命令后调用。
 * @note 关键约束：查询命令只读；正式业务命令只挂到主循环待执行命令。
 */
/* activity是本轮显式原票；TEST/PWRTEST还需准入开放，查询不借用硬件权限。 */
void SerialCommand_Process(const uint8_t *command, SafetyOutputActivityLease activity);

/**
 * @brief 在线程态输出中断或PendSV延后提交的调试快照。
 *
 * @details 调用场景：App_MainLoop每轮后台服务入口。
 * @note 关键约束：只消费已完成快照；不得从ISR或PendSV调用。
 */
void SerialCommand_ProcessDeferredReports(void);

/**
 * @brief 在主循环报告一条超长串口命令。
 *
 * @details 调用场景：SerialCommand_ProcessReady 检测到超长帧后在主循环调用。
 * @note 关键约束：不得在 USART1 中断内调用。
 */
void SerialCommand_ReportTooLong(void);

#endif /* INC_SERIAL_COMMAND_H_ */
