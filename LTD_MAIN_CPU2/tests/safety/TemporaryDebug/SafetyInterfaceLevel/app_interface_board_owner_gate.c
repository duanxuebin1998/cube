/* 实际最终门：先有真实日志/回读，后短临界区发布准入；不进入生产目标、不重置门。 */
#include "app_interface_board_owner_gate.h"

#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)

#include "app_interface_thread_context.h"

#include <stddef.h>
#include <string.h>
#include "main.h"
#include "system_parameter.h"
#include "serial_command.h"

#define BOARD_GATE_FAULT UINT32_C(0x47415445)

static AppInterfaceBoardOwnerGate *s_board_gate;

/* 比较预检证明全部字段，不依赖结构体填充。 */
static uint8_t BoardGate_SameProof(const SafetyEngineeringFinalizeReceipt *left,
    const SafetyEngineeringFinalizeReceipt *right)
{
    return (uint8_t)((left->gate_owner == right->gate_owner) &&
        (left->activity_owner == right->activity_owner) &&
        (left->activity_ticket == right->activity_ticket) &&
        (left->activity_generation == right->activity_generation) &&
        (left->action_id == right->action_id) && (left->operation_id == right->operation_id) &&
        (left->durable_closed_id == right->durable_closed_id) &&
        (left->ram_publication_id == right->ram_publication_id) &&
        (left->config_generation == right->config_generation) &&
        (left->resource_generation == right->resource_generation) &&
        (left->output_generation == right->output_generation));
}

/* 查询唯一已注册板级门owner，不发新授权。 */
uint8_t SafetyEngineeringGate_IsOwner(const void *owner)
{
    return (uint8_t)((s_board_gate != NULL) && (owner == s_board_gate) &&
        (s_board_gate->initialized == 1U) && (s_board_gate->fault_locked == 0U) &&
        (s_board_gate->owner != NULL) &&
        (s_board_gate->owner->config.domain == APP_INTERFACE_OWNER_BOARD));
}

/* 只读已准备最终门凭据，不访问持久介质。 */
uint8_t SafetyEngineeringGate_IsFinalizePrepared(
    const SafetyEngineeringFinalizeReceipt *receipt)
{
    const AppInterfaceOwnerReceipt *current;
    if ((receipt == NULL) || (SafetyEngineeringGate_IsOwner(receipt->gate_owner) != 1U) ||
        (s_board_gate->prepared != 1U) || (s_board_gate->closed != 1U) ||
        (s_board_gate->finalized != 0U) ||
        (s_board_gate->owner->phase != APP_INTERFACE_OWNER_COMMITTING) ||
        ((s_board_gate->owner->first_fault_code != 0U) && !AppInterfaceOwner_RecoveryRestoreAuthorized(s_board_gate->owner)) ||
        !BoardGate_SameProof(receipt, &s_board_gate->prepared_proof)) { return 0U; }
    current = &s_board_gate->prepared_receipt;
    return (uint8_t)((current->committed == 1U) &&
        (current->durable_closed_id != 0U) && (current->ram_publication_id != 0U) &&
        (current->domain == APP_INTERFACE_OWNER_BOARD) &&
        AppInterfaceOwner_SameTicket(&current->activity, &s_board_gate->activity));
}

/* 查询当前同栅栏发布阶段，不授普通命令权。 */
uint8_t SafetyEngineeringGate_IsPublishing(const void *owner)
{
    return (uint8_t)((s_board_gate != NULL) && (owner == s_board_gate) &&
        (s_board_gate->initialized == 1U) && (s_board_gate->prepared == 1U) &&
        (s_board_gate->publishing == 1U) && (s_board_gate->fault_locked == 0U));
}

/* 读取板级原单调时钟，失败保留关门状态。 */
static AppInterfaceOwnerResult BoardGate_ReadTime(AppInterfaceBoardOwnerGate *context,
    uint64_t *now_ms)
{
    if ((context->owner->config.Clock == NULL) ||
        (context->owner->config.Clock(context->owner->config.clock_context, now_ms) != 1U) ||
        (*now_ms == UINT64_MAX) || (*now_ms < context->last_now_ms)) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    context->last_now_ms = *now_ms;
    return APP_INTERFACE_OWNER_OK;
}

/* 故障清理不重开普通准入，两次提交之一失败也保留关闭；调用者PRIMASK临界区内只改RAM、不作I/O。 */
static AppInterfaceOwnerResult BoardGate_FailClosed(AppInterfaceBoardOwnerGate *context)
{
    context->prepared = 0U;
    context->fault_locked = 1U;
    (void)SafetyOutputAccess_CloseOrdinaryActivity();
    (void)SafetyOutputAccess_CloseOrdinary();
    (void)SafetyFram_CloseOrdinaryWrites();
    AppInterfaceOwner_LatchFault(context->owner, BOARD_GATE_FAULT);
    return APP_INTERFACE_OWNER_FAILED;
}

/* 一次性绑定真实owner/日志/输出，不操作设备。 */
AppInterfaceOwnerResult AppInterfaceBoardOwnerGate_Prepare(
    AppInterfaceBoardOwnerGate *context, AppInterfaceOwner *owner,
    AppInterfaceBoardJournal *journal, AppInterfaceBoardOutput *output)
{
    if ((context == NULL) || (owner == NULL) || (journal == NULL) || (output == NULL) ||
        (context->initialized != 0U) || (owner->initialized != 1U) ||
        (owner->config.domain != APP_INTERFACE_OWNER_BOARD) || (owner->config.Clock == NULL) ||
        (owner->first_fault_code != 0U) || (journal->initialized != 1U) ||
        (output->initialized != 1U) || (AppInterfaceContext_IsThread() != 1U) ||
        ((s_board_gate != NULL) && (s_board_gate != context))) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    if (AppInterfaceOwner_BindHandoverAuthority(owner, context) != APP_INTERFACE_OWNER_OK) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    (void)memset(context, 0, sizeof(*context));
    context->owner = owner;
    context->journal = journal;
    context->output = output;
    context->initialized = 1U;
    s_board_gate = context;
    return APP_INTERFACE_OWNER_OK;
}

/* 应用线程按真实持久意图关闭两门，缺项不改变门。 */
AppInterfaceOwnerResult AppInterfaceBoardOwnerGate_Close(
    AppInterfaceBoardOwnerGate *context)
{
    AppInterfaceOwnerResult result;
    uint32_t primask;
    uint64_t now_ms = 0U;
    AppInterfaceOwnerHandoverIntentReceipt receipt = {0};
    if ((context == NULL) || (context->initialized != 1U) ||
        (context != s_board_gate) || (context->fault_locked != 0U) ||
        (context->finalized != 0U) || (AppInterfaceContext_IsThread() != 1U)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    if (context->closed == 1U) {
        return AppInterfaceBoardOwnerGate_CheckClosed(context);
    }
    if (BoardGate_ReadTime(context, &now_ms) != APP_INTERFACE_OWNER_OK) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    result = AppInterfaceOwner_CheckHandoverIdentity(context->owner,
        &context->owner->handover, now_ms);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    if (context->owner->handover_phase != APP_INTERFACE_OWNER_HANDOVER_RESERVED) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    /* V1意图有种类化预约且无运行票；日志先重读两实际槽并核启动/绑定。 */
    result = AppInterfaceBoardJournal_ReadHandoverIntent(context->journal,
        &context->owner->handover, &receipt);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    if (receipt.authority_owner != context->journal) { return APP_INTERFACE_OWNER_NOT_READY; }
    if (BoardGate_ReadTime(context, &now_ms) != APP_INTERFACE_OWNER_OK) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    receipt.authority_owner = context;
    /* 通过登记的门权威重证已独立核对的日志；绝不把预约复制成活动票。 */
    receipt.captured_at_ms = now_ms;
    result = AppInterfaceOwner_RecordHandoverIntent(context->owner, &receipt, now_ms);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    primask = __get_PRIMASK();
    __disable_irq();
    context->handover = receipt.identity;
    context->output_gate = SafetyOutputAccess_EngineeringClose(context);
    context->fram_gate = SafetyFram_EngineeringCloseOrdinary(context);
    if ((context->output_gate.result != SAFETY_OUTPUT_ACCESS_GRANTED) ||
        (context->fram_gate.result != SAFETY_OUTPUT_ACCESS_GRANTED)) {
        result = BoardGate_FailClosed(context);
    } else {
        context->closed = 1U;
        /* 持久意图和实际关门成立的同一临界区作废旧待执行请求，不能等退出后再放它重跑。 */
        if (!DeviceCommand_DiscardPendingForSafetyHandoverLocked() ||
            SerialCommand_CloseOrdinaryReadyForHandoverLocked() != 1U) {
            result = BoardGate_FailClosed(context);
        } else { result = APP_INTERFACE_OWNER_OK; }
    }
    __set_PRIMASK(primask);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    return AppInterfaceBoardOwnerGate_CheckClosed(context);
}

/* 核原关门凭据和身份，不因故障换owner而重授。 */
AppInterfaceOwnerResult AppInterfaceBoardOwnerGate_CheckClosed(
    AppInterfaceBoardOwnerGate *context)
{
    SafetyOutputAccessResult output;
    SafetyFramStatus fram;
    AppInterfaceOwnerResult result;
    uint32_t primask;
    uint64_t now_ms = 0U;
    AppInterfaceOwnerHandoverGateReceipt receipt = {0};
    if ((context == NULL) || (context->initialized != 1U) || (context != s_board_gate) ||
        (context->fault_locked != 0U) || (context->closed != 1U) ||
        (AppInterfaceContext_IsThread() != 1U)) { return APP_INTERFACE_OWNER_NOT_READY; }
    primask = __get_PRIMASK();
    __disable_irq();
    output = SafetyOutputAccess_EngineeringCheckGate(context->output_gate);
    fram = SafetyFram_EngineeringCheckGate(context->fram_gate);
    if ((output == SAFETY_OUTPUT_ACCESS_GRANTED) && (fram == SAFETY_FRAM_OK)) {
        result = APP_INTERFACE_OWNER_OK;
    } else if (((output == SAFETY_OUTPUT_ACCESS_GRANTED) ||
                (output == SAFETY_OUTPUT_ACCESS_BUSY)) &&
               ((fram == SAFETY_FRAM_OK) || (fram == SAFETY_FRAM_BUSY))) {
        result = APP_INTERFACE_OWNER_PENDING;
    } else { result = BoardGate_FailClosed(context); }
    __set_PRIMASK(primask);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    if (context->owner->handover_phase == APP_INTERFACE_OWNER_HANDOVER_GRANTED || AppInterfaceOwner_RecoveryRestoreAuthorized(context->owner)) {
        context->activity = context->owner->activity;
        return APP_INTERFACE_OWNER_OK;
    }
    if (BoardGate_ReadTime(context, &now_ms) != APP_INTERFACE_OWNER_OK) {
        result = APP_INTERFACE_OWNER_FAILED;
    } else {
        receipt.authority_owner = context;
        receipt.identity = context->handover;
        receipt.output_gate_ticket = context->output_gate.ticket;
        receipt.output_gate_generation = context->output_gate.generation;
        receipt.fram_gate_ticket = context->fram_gate.ticket;
        receipt.fram_gate_generation = context->fram_gate.generation;
        receipt.captured_at_ms = now_ms;
        result = AppInterfaceOwner_RecordHandoverGates(context->owner, &receipt, now_ms);
    }
    if (result != APP_INTERFACE_OWNER_OK) {
        primask = __get_PRIMASK();
        __disable_irq();
        result = BoardGate_FailClosed(context);
        __set_PRIMASK(primask);
    }
    return result;
}

/* 历史重开路径继续拒绝，不能绕过联合发布。 */
AppInterfaceOwnerResult AppInterfaceBoardOwnerGate_Finalize(
    AppInterfaceBoardOwnerGate *context, const AppInterfaceOwnerTicket *ticket)
{
    if ((context == NULL) || (ticket == NULL) || (context->initialized != 1U) ||
        (context != s_board_gate) || (context->fault_locked != 0U) ||
        (context->closed != 1U) || (AppInterfaceContext_IsThread() != 1U)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    /* 缺完整普通映像/最终栅栏协调器时不发准备凭据。实际日志/资源/输出须在CLOSED前准备，双门在同次无失败RAM提交发布；CLOSED后补I/O核验再开门不等价，底层最终入口也拒绝。 */
    return APP_INTERFACE_OWNER_NOT_READY;
}

/* CLOSED前准备双门交回凭据，核真实资源和映像。 */
AppInterfaceOwnerResult AppInterfaceBoardOwnerGate_PreparePublication(
    AppInterfaceBoardOwnerGate *context, const AppInterfaceOwnerReceipt *publication)
{
    const AppInterfaceOwnerReceipt *ordinary;
    AppInterfaceOwnerResult result;
    uint32_t primask;
    if ((context == NULL) || (publication == NULL) || (context != s_board_gate) ||
        (context->owner->phase != APP_INTERFACE_OWNER_COMMITTING) ||
        ((context->owner->first_fault_code != 0U) && !AppInterfaceOwner_RecoveryRestoreAuthorized(context->owner)) ||
        (publication->domain != APP_INTERFACE_OWNER_BOARD) ||
        (publication->committed != 1U) || (publication->durable_closed_id == 0U) ||
        (publication->ram_publication_id == 0U)) { return APP_INTERFACE_OWNER_NOT_READY; }
    ordinary = &context->owner->receipt;
    if (!AppInterfaceOwner_SameTicket(&publication->activity, &context->owner->activity) ||
        (publication->action_id != ordinary->action_id) ||
        (publication->operation_id != ordinary->operation_id) ||
        (publication->issued_at_ms != ordinary->issued_at_ms) ||
        (publication->deadline_ms != ordinary->deadline_ms) ||
        (publication->config_generation != ordinary->config_generation) ||
        (publication->resource_generation != ordinary->resource_generation) ||
        (publication->output_generation != ordinary->output_generation)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    result = AppInterfaceBoardOwnerGate_CheckClosed(context);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    context->activity = publication->activity;
    context->prepared_receipt = *publication;
    (void)memset(&context->prepared_proof, 0, sizeof(context->prepared_proof));
    context->prepared_proof.gate_owner = context;
    context->prepared_proof.activity_owner = publication->activity.owner;
    context->prepared_proof.activity_ticket = publication->activity.ticket;
    context->prepared_proof.activity_generation = publication->activity.generation;
    context->prepared_proof.action_id = publication->action_id;
    context->prepared_proof.operation_id = publication->operation_id;
    context->prepared_proof.durable_closed_id = publication->durable_closed_id;
    context->prepared_proof.ram_publication_id = publication->ram_publication_id;
    context->prepared_proof.config_generation = publication->config_generation;
    context->prepared_proof.resource_generation = publication->resource_generation;
    context->prepared_proof.output_generation = publication->output_generation;
    primask = __get_PRIMASK(); __disable_irq();
    context->prepared = 1U;
    if ((SafetyOutputAccess_EngineeringPreparePublication(context->output_gate,
            &context->prepared_proof) != SAFETY_OUTPUT_ACCESS_GRANTED) ||
        (SafetyFram_EngineeringPreparePublication(context->fram_gate,
            &context->prepared_proof) != SAFETY_FRAM_OK)) {
        result = BoardGate_FailClosed(context);
    } else { result = APP_INTERFACE_OWNER_OK; }
    __set_PRIMASK(primask);
    return result;
}

/* 短临界区联合发布双门，独立禁止时继续关闭。 */
void AppInterfaceBoardOwnerGate_CommitPublication(AppInterfaceBoardOwnerGate *context,
    uint8_t allow_ordinary)
{
    /* 持久CLOSED后无I/O、读时钟或可失败收尾；两份准备账本由调用者同一短临界区发布。 */
    if (allow_ordinary == 1U) {
        context->publishing = 1U;
        SafetyOutputAccess_EngineeringCommitPublication();
        SafetyFram_EngineeringCommitPublication();
        context->closed = 0U;
    } else {
        context->fault_locked = 1U;
        (void)SafetyOutputAccess_CloseOrdinaryActivity();
        (void)SafetyOutputAccess_CloseOrdinary();
        (void)SafetyFram_CloseOrdinaryWrites();
    }
    context->publishing = 0U;
    context->prepared = 0U;
    context->finalized = 0U;
}

#endif
