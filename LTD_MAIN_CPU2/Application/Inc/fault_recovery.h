/*
 * fault_recovery.h
 *
 * 文件职责：声明测量命令失败后的自动恢复状态和主循环轮询接口。
 */

#ifndef INC_FAULT_RECOVERY_H_
/* INC_FAULT_RECOVERY_H_ 是本头文件的包含保护标记；首次展开后置位，防止重复包含造成类型或接口重复定义。 */
#define INC_FAULT_RECOVERY_H_

#include <stdbool.h>
#include <stdint.h>
#include "system_parameter.h"

typedef struct {
    uint8_t handled;              /* 本轮主循环是否已被恢复模块接管，用于阻止空闲错误兜底抢先处理。 */
    uint8_t should_retry_command; /* 恢复检查通过后置 1，仅表示产生重试候选，不代表已经提交或计数。 */
    CommandType retry_command;    /* 待仲裁的原始命令候选；恢复模块不直接调用测量入口。 */
} FaultRecoveryResult;

/**
 * @brief 命令执行结束后更新自动恢复状态。
 *
 * 该函数只记录恢复上下文，不会立即重跑命令；恢复检查由 FaultRecovery_Poll() 周期触发。
 * @param command 刚执行完的测量命令。
 */
void FaultRecovery_UpdateAfterCommand(CommandType command);

/**
 * @brief 确认自动重跑的长运行命令已经完成首个完整有效控制周期。
 *
 * @details 调用场景：液位/水位跟随、频率/密度闭环及固定点监测完成采样、发布、动作、保护检查和可中止等待后调用。
 * @note 关键约束：函数入口或单次采样成功不代表恢复；只有活动事务、等待结果和命令均匹配，且异步槽位及全局错误均为空时，才原子结束事务并在线程态记录恢复成功。
 * @param command 当前正在运行的长驻业务命令。
 */
void FaultRecovery_ConfirmCommandRunning(CommandType command);

/**
 * @brief 在调用方已经关闭中断的最终仲裁区内提交一次恢复重试。
 *
 * @details 调用场景：主循环把命令准备和本接口包在同一个短临界区内；成功时同时发布 current_command、增加业务重试次数并设置等待结果标志。
 * @note 关键约束：调用前必须关闭中断；只允许短 RAM 读写，不打印、不调用 ErrorLog、不执行 HAL 或电机动作；原始帧、待执行正式命令、异步故障或恢复上下文变化都会拒绝提交且不留下 current_command。
 * @param command DeviceCommand_PrepareRecoveryExecutionLocked() 返回的恢复命令候选。
 * @return true 表示重试已在当前临界区完成提交；false 表示候选失效，调用方不得执行该命令。
 */
bool FaultRecovery_CommitRetryDispatchLocked(CommandType command);

/**
 * @brief 因新命令或命令切换取消当前自动恢复。
 *
 * 取消恢复是用户主动切换流程，不写错误日志，只清理恢复上下文并打印普通提示。
 * @param reason 调用侧语义说明；写入普通取消诊断，不作为错误原因。
 */
void FaultRecovery_Cancel(const char *reason);

/* 执行相同恢复清理但不打印，供取消命令在原慢停调用后汇总结果。 */
void FaultRecovery_CancelSilent(void);

/**
 * @brief 周期执行自动恢复检查。
 *
 * 自动恢复按原始失败命令决定是否继续；本函数只确认设备是否恢复，
 * 恢复成功时通过返回值通知主循环重跑命令，不直接调用测量命令入口。
 * @return handled=1 表示本轮主循环已处理恢复逻辑；should_retry_command=1 表示需要重跑 retry_command。
 */
FaultRecoveryResult FaultRecovery_Poll(void);

/**
 * @brief 查询自动故障恢复是否正在占用设备恢复流程。
 *
 * @details 调用场景：CPU2持久参数最终写门禁判断错误态是否真正空闲。
 * @note 关键约束：只读返回恢复上下文，不清故障、不取消恢复、不触发重试。
 */
bool FaultRecovery_IsActive(void);

#endif /* INC_FAULT_RECOVERY_H_ */
