#ifndef SAFETY_OUTPUT_ACCESS_INTERNAL_H_
#define SAFETY_OUTPUT_ACCESS_INTERNAL_H_

#include "../../Public/safety_output_access.h"

typedef enum {
    SAFETY_OUTPUT_CLOSE_OPEN = 0,
    SAFETY_OUTPUT_CLOSE_DRAINING,
    SAFETY_OUTPUT_CLOSE_QUIESCENT,
    SAFETY_OUTPUT_CLOSE_FAULT
} SafetyOutputCloseStatus;

/*
 * 函数用途：关闭普通输出登记并撤销待刷新请求，等待帧、序列、继电器、整次 AO 更新及主机参数事务结束。
 * 调用场景：未来已关闭普通业务准入的交接协调器；当前只由离线测试驱动。
 * 关键约束：调用者先持有 PRIMASK 短临界区；重复关闭不撤销旧登记、不重开、不写硬件。
 */
SafetyOutputCloseStatus SafetyOutputAccess_CloseOrdinary(void);

/*
 * 函数用途：读取普通访问是否排空；QUIESCENT 仅是交接的一个必要条件。
 * 调用场景：门关闭后的交接监督；当前不能代替完整资源台账、输出 owner 或恢复证明。
 * 关键约束：调用者持有 PRIMASK 短临界区；不授予安全写权限，不代表其它旧业务请求已清除。
 */
SafetyOutputCloseStatus SafetyOutputAccess_GetCloseStatus(void);

/*
 * 函数用途：仅关闭新的普通主循环和命令准入，保留旧活动及输出/参数收尾访问。
 * 调用场景：未来持久化交接意图已确认的特权协调器；当前仍只有离线测试调用。
 * 关键约束：调用者持有短临界区；不是安全启动接受点，不停硬件、不签发接管权限。
 */
SafetyOutputCloseStatus SafetyOutputAccess_CloseActivity(void);

/* 返回活动是否归还；QUIESCENT不代表输出、UART、持久化或电机已排空。 */
SafetyOutputCloseStatus SafetyOutputAccess_GetOrdinaryActivityCloseStatus(void);

#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
/* 独立工程关门身份，不是普通活动或输出票；既有单向Close不能生成此凭据。 */
typedef struct {
    SafetyOutputAccessResult result;
    const void *owner;
    uint64_t ticket;
    uint32_t generation;
} SafetyEngineeringGateLease;

/* 仅门owner在真实日志/资源/输出回读后准备，调用者布尔值不能转换成权威。 */
typedef struct {
    const void *gate_owner;
    const void *activity_owner;
    uint64_t activity_ticket;
    uint32_t activity_generation;
    uint32_t action_id;
    uint64_t operation_id;
    uint64_t durable_closed_id;
    uint64_t ram_publication_id;
    uint32_t config_generation;
    uint32_t resource_generation;
    uint32_t output_generation;
} SafetyEngineeringFinalizeReceipt;

/* 固定板级工程门实现，不由调用者自选回调；只读其私有准备事务，无I/O。 */
uint8_t SafetyEngineeringGate_IsOwner(const void *owner);
uint8_t SafetyEngineeringGate_IsFinalizePrepared(
    const SafetyEngineeringFinalizeReceipt *receipt);
uint8_t SafetyEngineeringGate_IsPublishing(const void *owner);

/* 调用者持同一短PRIMASK临界区，此处无回调/I/O；只有原双门均开时才发独立凭据。 */
SafetyEngineeringGateLease SafetyOutputAccess_EngineeringClose(const void *owner);
SafetyOutputAccessResult SafetyOutputAccess_EngineeringCheckGate(
    SafetyEngineeringGateLease lease);
SafetyOutputAccessResult SafetyOutputAccess_EngineeringCheckFinalize(
    SafetyEngineeringGateLease lease, const SafetyEngineeringFinalizeReceipt *receipt);
SafetyOutputAccessResult SafetyOutputAccess_EngineeringFinalize(
    SafetyEngineeringGateLease lease, const SafetyEngineeringFinalizeReceipt *receipt);
/* 持久CLOSED前Prepare可失败；Commit只在固定owner同一PRIMASK内发布RAM，并保留新FAULT。 */
SafetyOutputAccessResult SafetyOutputAccess_EngineeringPreparePublication(
    SafetyEngineeringGateLease lease, const SafetyEngineeringFinalizeReceipt *receipt);
void SafetyOutputAccess_EngineeringCommitPublication(void);
uint8_t SafetyOutputAccess_EngineeringFaultInhibited(void);
#endif

#if defined(SAFETY_RUNTIME_VALIDATION_HOOKS)
/* 仅离线测试重置完整状态，正式产品不编译这些入口。 */
void SafetyOutputAccess_TestReset(void);
void SafetyOutputAccess_TestSetNextTicket(uint64_t ticket);
void SafetyOutputAccess_TestCorruptState(void);
void SafetyOutputAccess_TestCorruptPendingRefresh(void);
#endif

#endif
