/* 独立板级接线与RAM运行器共用事务owner；后端事实是权威，签票不证明恢复完成。 */
#include "app_interface_owner.h"

#if (((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))) || \
    (defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1))

#include <stddef.h>
#include <string.h>
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
#include "Safety/Public/safety_config_snapshot.h"
#endif

#define OWNER_FAULT_STATE UINT32_C(0x4F570001)
#define OWNER_FAULT_FACT UINT32_C(0x4F570002)
#define OWNER_FAULT_JOURNAL UINT32_C(0x4F570003)
#define OWNER_FAULT_RESTORE UINT32_C(0x4F570004)
#define OWNER_FAULT_RELEASE UINT32_C(0x4F570005)

/* 锁存原首故障并保留实际票/清理义务，不重开普通域。 */
void AppInterfaceOwner_LatchFault(AppInterfaceOwner *owner, uint32_t fault_code)
{
    if ((owner == NULL) || (owner->initialized != 1U)) { return; }
    if (owner->first_fault_code == 0U) {
        owner->first_fault_code = (fault_code != 0U) ? fault_code : OWNER_FAULT_STATE;
    }
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
    owner->recovery_restore_authorized = 0U;
#endif
    owner->phase = APP_INTERFACE_OWNER_FAULT_LOCKED;
    if ((owner->handover_phase >= APP_INTERFACE_OWNER_HANDOVER_INTENT_COMMITTED) &&
        (owner->handover_phase <= APP_INTERFACE_OWNER_HANDOVER_GRANTED)) {
        owner->handover_phase = APP_INTERFACE_OWNER_HANDOVER_FAULT;
        owner->cleanup_required = 1U;
    }
    /* 保留原票及全部清理义务。 */
}

/* 保留底层错误并进入故障，不将失败改成完成。 */
static AppInterfaceOwnerResult Owner_Fail(AppInterfaceOwner *owner, uint32_t code)
{
    AppInterfaceOwner_LatchFault(owner, code);
    return APP_INTERFACE_OWNER_FAILED;
}

/* 比较同一日志视图，禁止跨活动拼接恢复证明。 */
static uint8_t Owner_SameJournal(const AppInterfaceOwnerJournal *left,
    const AppInterfaceOwnerJournal *right)
{
    return (uint8_t)((left->domain == right->domain) && (left->stage == right->stage) &&
        (left->sequence == right->sequence) && (left->ticket == right->ticket) &&
        (left->generation == right->generation) && (left->action_id == right->action_id) &&
        (left->config_generation == right->config_generation) &&
        (left->resource_generation == right->resource_generation) &&
        (left->output_generation == right->output_generation) &&
        (left->issued_at_ms == right->issued_at_ms) &&
        (left->deadline_ms == right->deadline_ms));
}

/* 逐项核provider/配置/资源/输出代次，不忽略换代。 */
static uint8_t Owner_SameGenerations(const AppInterfaceOwnerFacts *left,
    const AppInterfaceOwnerFacts *right)
{
    return (uint8_t)((left->provider_generation == right->provider_generation) &&
        (left->config_generation == right->config_generation) &&
        (left->resource_generation == right->resource_generation) &&
        (left->output_generation == right->output_generation));
}

/* 每次provider I/O后刷新真实时钟；完成时间与实际完成后时钟比较，不用I/O前传入时间。 */
static AppInterfaceOwnerResult Owner_RefreshTimeMode(AppInterfaceOwner *owner,
    uint64_t *now_ms, uint8_t enforce_restore_window)
{
    uint64_t actual = *now_ms;
    if ((owner->config.Clock != NULL) &&
        (owner->config.Clock(owner->config.clock_context, &actual) != 1U)) {
        return Owner_Fail(owner, OWNER_FAULT_STATE);
    }
    if ((actual == UINT64_MAX) || (actual < *now_ms) ||
        (actual < owner->last_now_ms)) {
        return Owner_Fail(owner, OWNER_FAULT_STATE);
    }
    owner->last_now_ms = actual;
    *now_ms = actual;
    if ((enforce_restore_window != 0U) &&
        (owner->handover_phase >= APP_INTERFACE_OWNER_HANDOVER_RESERVED) &&
        (owner->handover_phase <= APP_INTERFACE_OWNER_HANDOVER_GATES_CLOSED) &&
        ((actual < owner->handover.reserved_at_ms) ||
         (actual >= owner->handover.deadline_ms))) {
        return Owner_Fail(owner, OWNER_FAULT_STATE);
    }
    if ((enforce_restore_window != 0U) && (owner->restore_submitted != 0U) &&
        (owner->phase >= APP_INTERFACE_OWNER_RESTORING) &&
        (owner->phase <= APP_INTERFACE_OWNER_RESTORED) &&
        ((actual < owner->receipt.issued_at_ms) ||
         (actual >= owner->receipt.deadline_ms))) {
        return Owner_Fail(owner, OWNER_FAULT_RESTORE);
    }
    return APP_INTERFACE_OWNER_OK;
}

/* provider操作后读取实际单调时间，不用调用前时间代替。 */
static AppInterfaceOwnerResult Owner_RefreshTime(AppInterfaceOwner *owner,
    uint64_t *now_ms)
{
    return Owner_RefreshTimeMode(owner, now_ms, 1U);
}

/* 进入owner串行操作，拒绝重入或错误上下文。 */
static AppInterfaceOwnerResult Owner_Enter(AppInterfaceOwner *owner,
    const AppInterfaceOwnerTicket *ticket, uint64_t *now_ms)
{
    if ((owner == NULL) || (owner->initialized != 1U) || (ticket == NULL)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    if (owner->phase == APP_INTERFACE_OWNER_FAULT_LOCKED) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    if ((owner->phase == APP_INTERFACE_OWNER_IDLE) ||
        !AppInterfaceOwner_SameTicket(ticket, &owner->activity) || (ticket->owner != owner) ||
        (ticket->ticket == 0U) || (ticket->generation == 0U) ||
        (ticket->domain != owner->config.domain)) {
        return Owner_Fail(owner, OWNER_FAULT_STATE);
    }
    return Owner_RefreshTime(owner, now_ms);
}

/* 按测量或收容范围读取实际owner事实，不借目标值证明。 */
static AppInterfaceOwnerResult Owner_ReadFactsMode(AppInterfaceOwner *owner,
    uint64_t *now_ms, uint32_t required, uint8_t containment,
    AppInterfaceOwnerFacts *out_facts)
{
    AppInterfaceOwnerResult result;
    uint64_t read_started_at_ms;
    (void)memset(out_facts, 0, sizeof(*out_facts));
    if (Owner_RefreshTimeMode(owner, now_ms, (uint8_t)(containment == 0U)) !=
        APP_INTERFACE_OWNER_OK) { return APP_INTERFACE_OWNER_FAILED; }
    read_started_at_ms = *now_ms;
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
    if ((containment != 0U) && (owner->config.domain == APP_INTERFACE_OWNER_BOARD)) {
        if (owner->config.ops.ReadContainmentFacts == NULL) {
            return APP_INTERFACE_OWNER_NOT_READY;
        }
        result = owner->config.ops.ReadContainmentFacts(owner->config.provider_context, out_facts);
    } else if ((owner->config.domain == APP_INTERFACE_OWNER_BOARD) &&
               (owner->config.ops.ReadRequiredFacts != NULL)) {
        result = owner->config.ops.ReadRequiredFacts(owner->config.provider_context, required, out_facts);
    } else
#endif
    {
        result = owner->config.ops.ReadFacts(owner->config.provider_context, out_facts);
    }
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    if (Owner_RefreshTimeMode(owner, now_ms, (uint8_t)(containment == 0U)) !=
        APP_INTERFACE_OWNER_OK) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    if ((out_facts->observation_sequence == 0U) ||
        (out_facts->observation_sequence <= owner->last_observation_sequence) ||
        (out_facts->captured_at_ms < read_started_at_ms) ||
        (out_facts->captured_at_ms > *now_ms) ||
        ((*now_ms - out_facts->captured_at_ms) >= owner->config.maximum_fact_age_ms) ||
        (out_facts->provider_generation == 0U) || (out_facts->config_generation == 0U) ||
        (out_facts->resource_generation == 0U) || (out_facts->output_generation == 0U) ||
        ((containment == 0U) && (out_facts->fault_code != 0U))) {
        return Owner_Fail(owner, (out_facts->fault_code != 0U) ?
            out_facts->fault_code : OWNER_FAULT_FACT);
    }
    if ((containment != 0U) && (out_facts->fault_code != 0U)) {
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
        if (!AppInterfaceOwner_RecoveryRestoreAuthorized(owner) ||
            out_facts->fault_code != owner->recovery_fault_code)
#endif
        { AppInterfaceOwner_LatchFault(owner, out_facts->fault_code); }
    }
    owner->last_observation_sequence = out_facts->observation_sequence;
    if ((out_facts->flags & required) != required) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    return APP_INTERFACE_OWNER_OK;
}

/* 转接正常事实读取，要求当前真实资格。 */
static AppInterfaceOwnerResult Owner_ReadFacts(AppInterfaceOwner *owner,
    uint64_t *now_ms, uint32_t required, AppInterfaceOwnerFacts *out_facts)
{
    return Owner_ReadFactsMode(owner, now_ms, required, 0U, out_facts);
}

/* 独立读取原日志，不能用写回显代替。 */
static AppInterfaceOwnerResult Owner_ReadJournal(AppInterfaceOwner *owner,
    uint64_t *now_ms)
{
    AppInterfaceOwnerJournal current = {0};
    AppInterfaceOwnerResult result = owner->config.ops.ReadJournal(
        owner->config.provider_context, &current);
    if ((result != APP_INTERFACE_OWNER_OK) || !Owner_SameJournal(&current, &owner->journal)) {
        return Owner_Fail(owner, OWNER_FAULT_JOURNAL);
    }
    return Owner_RefreshTime(owner, now_ms);
}

/* 一次性准备owner合同，不凭RAM事实授板级权。 */
AppInterfaceOwnerResult AppInterfaceOwner_Init(AppInterfaceOwner *owner,
    const AppInterfaceOwnerConfig *config)
{
    if ((owner == NULL) || (config == NULL) || (owner->initialized != 0U) ||
        (config->maximum_fact_age_ms == 0U) || (config->ops.ReadFacts == NULL) ||
        (config->ops.BeginOrdinaryRestore == NULL) || (config->ops.WriteJournal == NULL) ||
        (config->ops.ReadJournal == NULL) || (config->ops.ReleaseResources == NULL)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
#if defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1)
    if (config->domain != APP_INTERFACE_OWNER_RAM_SIMULATION) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
#else
    if ((config->domain != APP_INTERFACE_OWNER_BOARD) || (config->Clock == NULL) ||
        (config->ops.ReadContainmentFacts == NULL)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
#endif
    (void)memset(owner, 0, sizeof(*owner));
    owner->config = *config;
    owner->next_ticket = UINT64_C(1);
    owner->next_operation = UINT64_C(1);
    owner->next_generation = 1U;
    owner->next_handover_reservation = UINT64_C(1);
    owner->next_handover_generation = 1U;
    owner->phase = APP_INTERFACE_OWNER_IDLE;
    owner->initialized = 1U;
    return APP_INTERFACE_OWNER_OK;
}

#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
/* 比较完整交接预约，不能与运行票混用。 */
static uint8_t Owner_SameHandover(const AppInterfaceOwnerHandoverIdentity *left,
    const AppInterfaceOwnerHandoverIdentity *right)
{
    return (uint8_t)((left->owner == right->owner) &&
        (left->reservation_id == right->reservation_id) &&
        (left->generation == right->generation) && (left->domain == right->domain) &&
        (left->config_generation == right->config_generation) &&
        (left->reserved_at_ms == right->reserved_at_ms) &&
        (left->deadline_ms == right->deadline_ms));
}

/* 核BOARD实际资源事实与候选运行票的共同绑定。 */
static uint8_t Owner_BoardFactsMatch(const AppInterfaceOwner *owner,
    const AppInterfaceOwnerFacts *facts, uint8_t require_run)
{
    return (uint8_t)((facts->handover_reservation_id == owner->handover.reservation_id) &&
        (facts->handover_generation == owner->handover.generation) &&
        ((require_run == 0U) || ((facts->run_ticket == owner->activity.ticket) &&
                               (facts->run_generation == owner->activity.generation))));
}

/* 登记唯一实际关门权威，登记本身不产生授票。 */
AppInterfaceOwnerResult AppInterfaceOwner_BindHandoverAuthority(
    AppInterfaceOwner *owner, const void *authority_owner)
{
    if ((owner == NULL) || (owner->initialized != 1U) || (authority_owner == NULL) ||
        (owner->config.domain != APP_INTERFACE_OWNER_BOARD) ||
        (owner->phase != APP_INTERFACE_OWNER_IDLE) || (owner->cleanup_required != 0U) ||
        (owner->handover_phase != APP_INTERFACE_OWNER_HANDOVER_NONE) ||
        ((owner->handover_authority != NULL) && (owner->handover_authority != authority_owner))) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    owner->handover_authority = authority_owner;
    return APP_INTERFACE_OWNER_OK;
}

/* 建立纯RAM交接预约，副作用仍须后续持久意图。 */
AppInterfaceOwnerResult AppInterfaceOwner_ReserveHandover(AppInterfaceOwner *owner,
    uint32_t committed_config_generation, uint64_t now_ms, uint64_t deadline_ms,
    AppInterfaceOwnerHandoverIdentity *out_identity)
{
    SafetyConfigSnapshot snapshot = {0};
    if (out_identity == NULL) { return APP_INTERFACE_OWNER_NOT_READY; }
    (void)memset(out_identity, 0, sizeof(*out_identity));
    if ((owner == NULL) || (owner->initialized != 1U) ||
        (owner->config.domain != APP_INTERFACE_OWNER_BOARD) ||
        (owner->handover_authority == NULL) || (owner->phase != APP_INTERFACE_OWNER_IDLE) ||
        (owner->first_fault_code != 0U) || (owner->cleanup_required != 0U) ||
        ((owner->handover_phase != APP_INTERFACE_OWNER_HANDOVER_NONE) &&
         (owner->handover_phase != APP_INTERFACE_OWNER_HANDOVER_RETIRED)) ||
        (committed_config_generation == 0U)) { return APP_INTERFACE_OWNER_NOT_READY; }
    if ((SafetyConfigSnapshot_Capture(&snapshot) != SAFETY_CONFIG_SNAPSHOT_RESULT_OK) ||
        (snapshot.source_param_generation != committed_config_generation)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    if (Owner_RefreshTime(owner, &now_ms) != APP_INTERFACE_OWNER_OK) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    if (deadline_ms <= now_ms) { return APP_INTERFACE_OWNER_NOT_READY; }
    if ((owner->next_handover_reservation == UINT64_MAX) ||
        (owner->next_handover_generation == UINT32_MAX)) {
        return Owner_Fail(owner, OWNER_FAULT_STATE);
    }
    (void)memset(&owner->handover, 0, sizeof(owner->handover));
    (void)memset(&owner->handover_intent, 0, sizeof(owner->handover_intent));
    (void)memset(&owner->handover_gates, 0, sizeof(owner->handover_gates));
    owner->handover.owner = owner;
    owner->handover.reservation_id = owner->next_handover_reservation++;
    owner->handover.generation = owner->next_handover_generation++;
    owner->handover.domain = APP_INTERFACE_OWNER_BOARD;
    owner->handover.config_generation = committed_config_generation;
    owner->handover.reserved_at_ms = now_ms;
    owner->handover.deadline_ms = deadline_ms;
    owner->handover_phase = APP_INTERFACE_OWNER_HANDOVER_RESERVED;
    *out_identity = owner->handover;
    return APP_INTERFACE_OWNER_OK;
}

/* 只读核同一预约持有权，不能用作测量许可。 */
AppInterfaceOwnerResult AppInterfaceOwner_CheckHandoverIdentity(AppInterfaceOwner *owner,
    const AppInterfaceOwnerHandoverIdentity *identity, uint64_t now_ms)
{
    if ((owner == NULL) || (identity == NULL) || (owner->initialized != 1U) ||
        (owner->config.domain != APP_INTERFACE_OWNER_BOARD)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    if ((owner->first_fault_code != 0U) || (owner->phase == APP_INTERFACE_OWNER_FAULT_LOCKED) ||
        (owner->handover_phase == APP_INTERFACE_OWNER_HANDOVER_FAULT)) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    if (!Owner_SameHandover(identity, &owner->handover) ||
        (identity->owner != owner) || (identity->reservation_id == 0U) ||
        (identity->generation == 0U) || (identity->domain != APP_INTERFACE_OWNER_BOARD) ||
        (owner->handover_phase < APP_INTERFACE_OWNER_HANDOVER_RESERVED) ||
        (owner->handover_phase > APP_INTERFACE_OWNER_HANDOVER_GATES_CLOSED)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    if (Owner_RefreshTime(owner, &now_ms) != APP_INTERFACE_OWNER_OK) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    if ((now_ms < identity->reserved_at_ms) || (now_ms >= identity->deadline_ms)) {
        return Owner_Fail(owner, OWNER_FAULT_STATE);
    }
    return APP_INTERFACE_OWNER_OK;
}

/* 同一预约实际日志意图提交后才允许后续副作用。 */
AppInterfaceOwnerResult AppInterfaceOwner_RecordHandoverIntent(AppInterfaceOwner *owner,
    const AppInterfaceOwnerHandoverIntentReceipt *receipt, uint64_t now_ms)
{
    AppInterfaceOwnerResult result;
    if (receipt == NULL) { return APP_INTERFACE_OWNER_NOT_READY; }
    result = AppInterfaceOwner_CheckHandoverIdentity(owner, &receipt->identity, now_ms);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    now_ms = owner->last_now_ms;
    if ((owner->handover_phase != APP_INTERFACE_OWNER_HANDOVER_RESERVED) ||
        (receipt->authority_owner != owner->handover_authority) ||
        (receipt->boot_incarnation_id == 0U) || (receipt->durable_intent_id == 0U) ||
        (receipt->captured_at_ms < owner->handover.reserved_at_ms) ||
        (receipt->captured_at_ms > now_ms) ||
        ((now_ms - receipt->captured_at_ms) >= owner->config.maximum_fact_age_ms)) {
        return Owner_Fail(owner, OWNER_FAULT_FACT);
    }
    owner->handover_intent = *receipt;
    owner->handover_phase = APP_INTERFACE_OWNER_HANDOVER_INTENT_COMMITTED;
    owner->cleanup_required = 1U;
    return APP_INTERFACE_OWNER_OK;
}

/* 记录真实双门关闭事实，不能从预约推断已关门。 */
AppInterfaceOwnerResult AppInterfaceOwner_RecordHandoverGates(AppInterfaceOwner *owner,
    const AppInterfaceOwnerHandoverGateReceipt *receipt, uint64_t now_ms)
{
    AppInterfaceOwnerResult result;
    if (receipt == NULL) { return APP_INTERFACE_OWNER_NOT_READY; }
    result = AppInterfaceOwner_CheckHandoverIdentity(owner, &receipt->identity, now_ms);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    now_ms = owner->last_now_ms;
    if ((owner->handover_phase != APP_INTERFACE_OWNER_HANDOVER_INTENT_COMMITTED) &&
        (owner->handover_phase != APP_INTERFACE_OWNER_HANDOVER_GATES_CLOSED)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    if ((receipt->authority_owner != owner->handover_authority) ||
        (receipt->output_gate_ticket == 0U) || (receipt->output_gate_generation == 0U) ||
        (receipt->fram_gate_ticket == 0U) || (receipt->fram_gate_generation == 0U) ||
        (receipt->captured_at_ms < owner->handover_intent.captured_at_ms) ||
        (receipt->captured_at_ms > now_ms) ||
        ((now_ms - receipt->captured_at_ms) >= owner->config.maximum_fact_age_ms) ||
        ((owner->handover_phase == APP_INTERFACE_OWNER_HANDOVER_GATES_CLOSED) &&
         ((receipt->output_gate_ticket != owner->handover_gates.output_gate_ticket) ||
          (receipt->output_gate_generation != owner->handover_gates.output_gate_generation) ||
          (receipt->fram_gate_ticket != owner->handover_gates.fram_gate_ticket) ||
          (receipt->fram_gate_generation != owner->handover_gates.fram_gate_generation)))) {
        return Owner_Fail(owner, OWNER_FAULT_FACT);
    }
    owner->handover_gates = *receipt;
    owner->handover_phase = APP_INTERFACE_OWNER_HANDOVER_GATES_CLOSED;
    return APP_INTERFACE_OWNER_OK;
}

/* 仅无副作用RAM预约可直接退出，持久债务继续锁存。 */
AppInterfaceOwnerResult AppInterfaceOwner_CancelHandover(AppInterfaceOwner *owner,
    const AppInterfaceOwnerHandoverIdentity *identity, uint64_t now_ms)
{
    AppInterfaceOwnerResult result;
    if ((owner != NULL) && (identity != NULL) && (owner->initialized == 1U) &&
        (owner->config.domain == APP_INTERFACE_OWNER_BOARD) &&
        (owner->phase == APP_INTERFACE_OWNER_IDLE) && (owner->first_fault_code == 0U) &&
        (owner->handover_phase == APP_INTERFACE_OWNER_HANDOVER_RESERVED) &&
        (owner->cleanup_required == 0U) && Owner_SameHandover(identity, &owner->handover)) {
        /* 纯RAM预约到期不凭空增加物理恢复债务；此时尚无持久意图或关门副作用。 */
        result = Owner_RefreshTimeMode(owner, &now_ms, 0U);
        if (result != APP_INTERFACE_OWNER_OK) { return result; }
        owner->handover_phase = APP_INTERFACE_OWNER_HANDOVER_RETIRED;
        return APP_INTERFACE_OWNER_OK;
    }
    result = AppInterfaceOwner_CheckHandoverIdentity(owner, identity, now_ms);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    if ((owner->handover_phase != APP_INTERFACE_OWNER_HANDOVER_RESERVED) ||
        (owner->cleanup_required != 0U) || (owner->phase != APP_INTERFACE_OWNER_IDLE)) {
        return Owner_Fail(owner, OWNER_FAULT_RESTORE);
    }
    owner->handover_phase = APP_INTERFACE_OWNER_HANDOVER_RETIRED;
    return APP_INTERFACE_OWNER_OK;
}
#endif

/* 应用线程联合实际owner/日志取得运行票，部分失败保债。 */
AppInterfaceOwnerResult AppInterfaceOwner_Acquire(AppInterfaceOwner *owner,
    uint64_t now_ms, AppInterfaceOwnerTicket *out_ticket)
{
    AppInterfaceOwnerFacts facts = {0};
    AppInterfaceOwnerFacts confirmed = {0};
    AppInterfaceOwnerResult result;
    if (out_ticket == NULL) { return APP_INTERFACE_OWNER_NOT_READY; }
    (void)memset(out_ticket, 0, sizeof(*out_ticket));
    if ((owner == NULL) || (owner->initialized != 1U)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    if (owner->phase == APP_INTERFACE_OWNER_FAULT_LOCKED) { return APP_INTERFACE_OWNER_FAILED; }
    if (owner->phase != APP_INTERFACE_OWNER_IDLE) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
    if (owner->config.domain == APP_INTERFACE_OWNER_BOARD) {
        if ((owner->cleanup_required != 1U) ||
            (owner->handover_phase != APP_INTERFACE_OWNER_HANDOVER_GATES_CLOSED) ||
            (owner->config.ops.PromoteHandoverResources == NULL)) {
            return APP_INTERFACE_OWNER_NOT_READY;
        }
    } else
#endif
    if (owner->cleanup_required != 0U) { return APP_INTERFACE_OWNER_NOT_READY; }
    if (Owner_RefreshTime(owner, &now_ms) != APP_INTERFACE_OWNER_OK) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    if ((now_ms == UINT64_MAX) || (now_ms < owner->last_now_ms) ||
        (owner->next_ticket == UINT64_MAX) || (owner->next_generation == UINT32_MAX) ||
        (owner->next_operation == UINT64_MAX)) {
        return Owner_Fail(owner, OWNER_FAULT_STATE);
    }
    /* 所有实际owner事实齐备前，不改硬件或持久状态。 */
    result = Owner_ReadFacts(owner, &now_ms, APP_INTERFACE_OWNER_ACQUIRE_FACTS, &facts);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
    if ((owner->config.domain == APP_INTERFACE_OWNER_BOARD) &&
        (!Owner_BoardFactsMatch(owner, &facts, 0U) ||
         (facts.config_generation != owner->handover.config_generation))) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
#endif
    owner->last_now_ms = now_ms;
    owner->activity.owner = owner;
    owner->activity.ticket = owner->next_ticket++;
    owner->activity.generation = owner->next_generation++;
    owner->activity.domain = owner->config.domain;
    /* 日志I/O可能开始后，失败也返回同一身份以保留义务；只有OK才授该身份的使用权。 */
    *out_ticket = owner->activity;
    owner->acquired = facts;
    owner->cleanup_required = 1U;
    owner->phase = APP_INTERFACE_OWNER_ACTIVE;
    owner->restore_submitted = 0U;
    owner->commit_submitted = 0U;
    owner->release_submitted = 0U;
    owner->board_restore_prepared = 0U;
    (void)memset(&owner->receipt, 0, sizeof(owner->receipt));
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
    if (owner->config.domain == APP_INTERFACE_OWNER_BOARD) {
        owner->grant_in_progress = 1U;
        result = owner->config.ops.PromoteHandoverResources(owner->config.provider_context,
            &owner->handover, &owner->activity);
        if (result != APP_INTERFACE_OWNER_OK) { return Owner_Fail(owner, OWNER_FAULT_FACT); }
        if (Owner_RefreshTime(owner, &now_ms) != APP_INTERFACE_OWNER_OK) {
            return APP_INTERFACE_OWNER_FAILED;
        }
        result = Owner_ReadFacts(owner, &now_ms, APP_INTERFACE_OWNER_ACQUIRE_FACTS, &confirmed);
        if ((result != APP_INTERFACE_OWNER_OK) || !Owner_BoardFactsMatch(owner, &confirmed, 1U) ||
            (confirmed.provider_generation != facts.provider_generation) ||
            (confirmed.config_generation != owner->handover.config_generation)) {
            return Owner_Fail(owner, OWNER_FAULT_FACT);
        }
        facts = confirmed;
        owner->acquired = facts;
    }
#endif
    (void)memset(&owner->journal, 0, sizeof(owner->journal));
    owner->journal.domain = owner->config.domain;
    owner->journal.stage = APP_INTERFACE_OWNER_JOURNAL_ACTIVE;
    owner->journal.sequence = owner->next_operation++;
    owner->journal.ticket = owner->activity.ticket;
    owner->journal.generation = owner->activity.generation;
    owner->journal.config_generation = facts.config_generation;
    owner->journal.resource_generation = facts.resource_generation;
    owner->journal.output_generation = facts.output_generation;
    result = owner->config.ops.WriteJournal(owner->config.provider_context, &owner->journal);
    if (result != APP_INTERFACE_OWNER_OK) { return Owner_Fail(owner, OWNER_FAULT_JOURNAL); }
    if ((Owner_RefreshTime(owner, &now_ms) != APP_INTERFACE_OWNER_OK) ||
        (Owner_ReadJournal(owner, &now_ms) != APP_INTERFACE_OWNER_OK)) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    result = Owner_ReadFacts(owner, &now_ms, APP_INTERFACE_OWNER_ACQUIRE_FACTS, &confirmed);
    if ((result != APP_INTERFACE_OWNER_OK) || !Owner_SameGenerations(&facts, &confirmed)) {
        return Owner_Fail(owner, OWNER_FAULT_FACT);
    }
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
    if (owner->config.domain == APP_INTERFACE_OWNER_BOARD) {
        if (!Owner_BoardFactsMatch(owner, &confirmed, 1U)) {
            return Owner_Fail(owner, OWNER_FAULT_FACT);
        }
        owner->handover_phase = APP_INTERFACE_OWNER_HANDOVER_GRANTED;
        owner->grant_in_progress = 0U;
    }
#endif
    *out_ticket = owner->activity;
    return APP_INTERFACE_OWNER_OK;
}

/* 核当前测量活动资格，故障或失配不继续业务动作。 */
AppInterfaceOwnerResult AppInterfaceOwner_Check(AppInterfaceOwner *owner,
    const AppInterfaceOwnerTicket *ticket, uint64_t now_ms)
{
    AppInterfaceOwnerFacts facts = {0};
    const uint32_t authority_required = APP_INTERFACE_OWNER_COMMAND_CLOSED |
        APP_INTERFACE_OWNER_ORDINARY_DRAINED | APP_INTERFACE_OWNER_CONFIG_MATCH;
    uint32_t required = authority_required;
    AppInterfaceOwnerResult result = Owner_Enter(owner, ticket, &now_ms);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    if (owner->grant_in_progress != 0U) { return APP_INTERFACE_OWNER_NOT_READY; }
    if (owner->phase == APP_INTERFACE_OWNER_ACTIVE) { required = APP_INTERFACE_OWNER_ACQUIRE_FACTS; }
    else if (owner->phase >= APP_INTERFACE_OWNER_ORDINARY_READY) {
        required = APP_INTERFACE_OWNER_RESTORE_FACTS;
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
        /* 板端权限检查仍核当前配置和代次；恢复、回执及提交入口独立确认实际反馈。 */
        if ((owner->config.domain == APP_INTERFACE_OWNER_BOARD) &&
            (owner->config.ops.ReadRequiredFacts != NULL)) { required = authority_required; }
#endif
    }
    result = Owner_ReadFacts(owner, &now_ms, required, &facts);
    if ((result != APP_INTERFACE_OWNER_OK) ||
        (facts.provider_generation != owner->acquired.provider_generation) ||
        (facts.config_generation != owner->acquired.config_generation) ||
        ((owner->phase == APP_INTERFACE_OWNER_ACTIVE) &&
         !Owner_SameGenerations(&facts, &owner->acquired)) ||
        ((owner->phase >= APP_INTERFACE_OWNER_ORDINARY_READY) &&
         !Owner_SameGenerations(&facts, &owner->restored))) {
        return Owner_Fail(owner, OWNER_FAULT_FACT);
    }
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
    if ((owner->config.domain == APP_INTERFACE_OWNER_BOARD) &&
        (owner->phase == APP_INTERFACE_OWNER_ACTIVE) && !Owner_BoardFactsMatch(owner, &facts, 1U)) {
        return Owner_Fail(owner, OWNER_FAULT_FACT);
    }
#endif
    return APP_INTERFACE_OWNER_OK;
}

/* 核原票保留持有权，仅供STOP/TRIP等收容。 */
AppInterfaceOwnerResult AppInterfaceOwner_CheckContainment(AppInterfaceOwner *owner,
    const AppInterfaceOwnerTicket *ticket, uint64_t now_ms)
{
    AppInterfaceOwnerFacts facts = {0};
    uint32_t required = APP_INTERFACE_OWNER_COMMAND_CLOSED |
        APP_INTERFACE_OWNER_ORDINARY_DRAINED | APP_INTERFACE_OWNER_UART_HELD |
        APP_INTERFACE_OWNER_MOTION_HELD | APP_INTERFACE_OWNER_OUTPUT_HELD;
    AppInterfaceOwnerResult result;
    if ((owner == NULL) || (owner->initialized != 1U) || (ticket == NULL)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    if ((owner->phase == APP_INTERFACE_OWNER_IDLE) || (owner->cleanup_required != 1U) ||
        !AppInterfaceOwner_SameTicket(ticket, &owner->activity) || (ticket->owner != owner) ||
        (ticket->ticket == 0U) || (ticket->generation == 0U) ||
        (ticket->domain != owner->config.domain)) {
        return Owner_Fail(owner, OWNER_FAULT_STATE);
    }
    /* 故障或测量时窗到期不撤销实际持有权；此路只核收容持有权，故障仍锁存。 */
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
    if (owner->config.domain == APP_INTERFACE_OWNER_BOARD) {
        /* UART释放后电机/输出仍可能欠STOP/TRIP；传感器发送前独立核真实UART owner。 */
        required &= ~APP_INTERFACE_OWNER_UART_HELD;
    }
#endif
    result = Owner_ReadFactsMode(owner, &now_ms, required, 1U, &facts);
    if ((result != APP_INTERFACE_OWNER_OK) ||
        (facts.provider_generation != owner->acquired.provider_generation) ||
        (facts.resource_generation != owner->acquired.resource_generation) ||
        (facts.output_generation != owner->acquired.output_generation)) {
        return Owner_Fail(owner, OWNER_FAULT_FACT);
    }
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
    if ((owner->config.domain == APP_INTERFACE_OWNER_BOARD) &&
        !Owner_BoardFactsMatch(owner, &facts, 1U)) {
        return Owner_Fail(owner, OWNER_FAULT_FACT);
    }
#endif
    return APP_INTERFACE_OWNER_OK;
}

/* 只为同一恢复动作建立固定窗口，不开放普通命令。 */
AppInterfaceOwnerResult AppInterfaceOwner_BeginRestore(AppInterfaceOwner *owner,
    const AppInterfaceOwnerTicket *ticket, uint32_t action_id,
    uint64_t issued_at_ms, uint64_t deadline_ms, uint64_t now_ms)
{
    AppInterfaceOwnerResult result = AppInterfaceOwner_Check(owner, ticket, now_ms);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    now_ms = owner->last_now_ms;
    if (Owner_RefreshTime(owner, &now_ms) != APP_INTERFACE_OWNER_OK) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    if (((owner->phase != APP_INTERFACE_OWNER_ACTIVE)
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
         && !((owner->config.domain == APP_INTERFACE_OWNER_BOARD) &&
              (owner->phase == APP_INTERFACE_OWNER_RESTORING) && (owner->board_restore_prepared == 1U))
#endif
        ) || (owner->restore_submitted != 0U) ||
        (action_id == 0U) || (issued_at_ms > now_ms) || (deadline_ms <= now_ms)) {
        return Owner_Fail(owner, OWNER_FAULT_RESTORE);
    }
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
    if ((owner->board_restore_prepared == 1U) &&
        ((action_id != owner->receipt.action_id) ||
         (issued_at_ms != owner->receipt.issued_at_ms) ||
         (deadline_ms != owner->receipt.deadline_ms))) { return Owner_Fail(owner, OWNER_FAULT_RESTORE); }
#endif
    owner->receipt.activity = *ticket;
    owner->receipt.domain = owner->config.domain;
    owner->receipt.action_id = action_id;
    owner->receipt.operation_id = owner->journal.sequence;
    owner->receipt.issued_at_ms = issued_at_ms;
    owner->receipt.deadline_ms = deadline_ms;
    owner->restore_submitted = 1U;
    owner->phase = APP_INTERFACE_OWNER_RESTORING;
    result = owner->config.ops.BeginOrdinaryRestore(owner->config.provider_context,
        ticket, action_id, issued_at_ms, deadline_ms);
    if ((result != APP_INTERFACE_OWNER_OK) && (result != APP_INTERFACE_OWNER_PENDING)) {
        return Owner_Fail(owner, OWNER_FAULT_RESTORE);
    }
    return Owner_RefreshTime(owner, &now_ms);
}

/* 核原资源已恢复事实，不把请求原值当实际完成。 */
static AppInterfaceOwnerResult Owner_RestoreFacts(AppInterfaceOwner *owner,
    const AppInterfaceOwnerTicket *ticket, uint64_t now_ms,
    AppInterfaceOwnerFacts *facts)
{
    AppInterfaceOwnerResult result = Owner_Enter(owner, ticket, &now_ms);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    if ((now_ms < owner->receipt.issued_at_ms) || (now_ms >= owner->receipt.deadline_ms)) {
        return Owner_Fail(owner, OWNER_FAULT_RESTORE);
    }
    result = Owner_ReadFacts(owner, &now_ms, APP_INTERFACE_OWNER_RESTORE_FACTS, facts);
    if (result == APP_INTERFACE_OWNER_NOT_READY || result == APP_INTERFACE_OWNER_PENDING) {
        return APP_INTERFACE_OWNER_PENDING;
    }
    if ((result != APP_INTERFACE_OWNER_OK) ||
        (facts->captured_at_ms < owner->receipt.issued_at_ms) ||
        (facts->provider_generation != owner->acquired.provider_generation) ||
        (facts->config_generation != owner->acquired.config_generation)) {
        return Owner_Fail(owner, OWNER_FAULT_RESTORE);
    }
    return APP_INTERFACE_OWNER_OK;
}

/* 应用线程轮询真实恢复，PENDING不延长原截止。 */
AppInterfaceOwnerResult AppInterfaceOwner_PollRestore(AppInterfaceOwner *owner,
    const AppInterfaceOwnerTicket *ticket, uint64_t now_ms,
    AppInterfaceOwnerReceipt *out_receipt)
{
    AppInterfaceOwnerFacts facts = {0};
    AppInterfaceOwnerResult result;
    if (out_receipt == NULL) { return APP_INTERFACE_OWNER_NOT_READY; }
    (void)memset(out_receipt, 0, sizeof(*out_receipt));
    if ((owner != NULL) && (owner->initialized == 1U) &&
        (owner->phase == APP_INTERFACE_OWNER_FAULT_LOCKED)) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    if ((owner == NULL) || (owner->initialized != 1U) ||
        (owner->phase != APP_INTERFACE_OWNER_RESTORING)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    result = Owner_RestoreFacts(owner, ticket, now_ms, &facts);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    now_ms = owner->last_now_ms;
    owner->restored = facts;
    owner->receipt.captured_at_ms = facts.captured_at_ms;
    owner->receipt.config_generation = facts.config_generation;
    owner->receipt.resource_generation = facts.resource_generation;
    owner->receipt.output_generation = facts.output_generation;
    owner->phase = APP_INTERFACE_OWNER_ORDINARY_READY;
    *out_receipt = owner->receipt;
    return APP_INTERFACE_OWNER_OK;
}

/* 比较完整提交回执，不能跨动作复用恢复证明。 */
static uint8_t Owner_SameReceipt(const AppInterfaceOwnerReceipt *left,
    const AppInterfaceOwnerReceipt *right)
{
    return (uint8_t)(AppInterfaceOwner_SameTicket(&left->activity, &right->activity) &&
        (left->domain == right->domain) && (left->action_id == right->action_id) &&
        (left->operation_id == right->operation_id) &&
        (left->issued_at_ms == right->issued_at_ms) && (left->deadline_ms == right->deadline_ms) &&
        (left->durable_closed_id == right->durable_closed_id) &&
        (left->ram_publication_id == right->ram_publication_id) &&
        (left->config_generation == right->config_generation) &&
        (left->resource_generation == right->resource_generation) &&
        (left->output_generation == right->output_generation) &&
        (left->committed == right->committed));
}

/* 同一真实恢复证据齐备后提交原CLOSED事务。 */
AppInterfaceOwnerResult AppInterfaceOwner_BeginCommit(AppInterfaceOwner *owner,
    const AppInterfaceOwnerTicket *ticket,
    const AppInterfaceOwnerReceipt *ordinary_receipt, uint64_t now_ms)
{
    AppInterfaceOwnerResult result;
    if (ordinary_receipt == NULL) { return APP_INTERFACE_OWNER_NOT_READY; }
    result = AppInterfaceOwner_Check(owner, ticket, now_ms);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    now_ms = owner->last_now_ms;
    if (Owner_RefreshTime(owner, &now_ms) != APP_INTERFACE_OWNER_OK) {
        return APP_INTERFACE_OWNER_FAILED;
    }
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
    if ((owner->config.domain == APP_INTERFACE_OWNER_BOARD) &&
        (owner->config.ops.FinalizeBoardRestore == NULL)) {
        /* 板级不能退回RAM运行器分离的CLOSED写/读路径。 */
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    if ((owner->config.domain == APP_INTERFACE_OWNER_BOARD) &&
        (owner->publication_generation == UINT64_MAX)) {
        return Owner_Fail(owner, OWNER_FAULT_STATE);
    }
#endif
    if ((owner->phase != APP_INTERFACE_OWNER_ORDINARY_READY) ||
        (owner->commit_submitted != 0U) ||
        !Owner_SameReceipt(ordinary_receipt, &owner->receipt) ||
        (ordinary_receipt->captured_at_ms > now_ms) ||
        ((now_ms - ordinary_receipt->captured_at_ms) >= owner->config.maximum_fact_age_ms) ||
        (now_ms >= owner->receipt.deadline_ms) ||
        (owner->next_operation == UINT64_MAX)) {
        return Owner_Fail(owner, OWNER_FAULT_RESTORE);
    }
    owner->commit_submitted = 1U;
    owner->phase = APP_INTERFACE_OWNER_COMMITTING;
    owner->journal.stage = APP_INTERFACE_OWNER_JOURNAL_CLOSED;
    owner->journal.sequence = owner->next_operation++;
    owner->journal.action_id = owner->receipt.action_id;
    owner->journal.config_generation = owner->restored.config_generation;
    owner->journal.resource_generation = owner->restored.resource_generation;
    owner->journal.output_generation = owner->restored.output_generation;
    owner->journal.issued_at_ms = owner->receipt.issued_at_ms;
    owner->journal.deadline_ms = owner->receipt.deadline_ms;
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
    if (owner->config.domain == APP_INTERFACE_OWNER_BOARD) {
        result = owner->config.ops.FinalizeBoardRestore(owner->config.provider_context,
            owner, &owner->journal, &owner->receipt, owner->publication_generation + UINT64_C(1));
        if (result != APP_INTERFACE_OWNER_OK) { return Owner_Fail(owner, OWNER_FAULT_RESTORE); }
        /* provider已在同一栅栏完成持久CLOSED与准备RAM发布，其后不再加入可失败检查。 */
        return APP_INTERFACE_OWNER_OK;
    }
#endif
    result = owner->config.ops.WriteJournal(owner->config.provider_context, &owner->journal);
    if (result != APP_INTERFACE_OWNER_OK) { return Owner_Fail(owner, OWNER_FAULT_JOURNAL); }
    /* 独立读取成功前，不记录durable_closed_id或发布RAM。 */
    return Owner_RefreshTime(owner, &now_ms);
}

/* 应用线程轮询原提交，独立回读成功前不发布。 */
AppInterfaceOwnerResult AppInterfaceOwner_PollCommit(AppInterfaceOwner *owner,
    const AppInterfaceOwnerTicket *ticket, uint64_t now_ms,
    AppInterfaceOwnerReceipt *out_receipt)
{
    AppInterfaceOwnerFacts facts = {0};
    AppInterfaceOwnerResult result;
    if (out_receipt == NULL) { return APP_INTERFACE_OWNER_NOT_READY; }
    (void)memset(out_receipt, 0, sizeof(*out_receipt));
    if ((owner != NULL) && (owner->initialized == 1U) &&
        (owner->phase == APP_INTERFACE_OWNER_FAULT_LOCKED)) {
        return APP_INTERFACE_OWNER_FAILED;
    }
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
    if ((owner != NULL) && (owner->initialized == 1U) &&
        (owner->config.domain == APP_INTERFACE_OWNER_BOARD) &&
        (owner->phase == APP_INTERFACE_OWNER_RESTORED)) {
        return AppInterfaceOwner_ReadReceipt(owner, ticket, now_ms, out_receipt);
    }
#endif
    if ((owner == NULL) || (owner->initialized != 1U) ||
        (owner->phase != APP_INTERFACE_OWNER_COMMITTING)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    result = Owner_RestoreFacts(owner, ticket, now_ms, &facts);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    now_ms = owner->last_now_ms;
    if (!Owner_SameGenerations(&facts, &owner->restored)) {
        return Owner_Fail(owner, OWNER_FAULT_FACT);
    }
    if (Owner_ReadJournal(owner, &now_ms) != APP_INTERFACE_OWNER_OK) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    result = Owner_ReadFacts(owner, &now_ms, APP_INTERFACE_OWNER_RESTORE_FACTS, &facts);
    if ((result != APP_INTERFACE_OWNER_OK) ||
        !Owner_SameGenerations(&facts, &owner->restored)) {
        return Owner_Fail(owner, OWNER_FAULT_FACT);
    }
    if (owner->publication_generation == UINT64_MAX) {
        return Owner_Fail(owner, OWNER_FAULT_STATE);
    }
    owner->receipt.durable_closed_id = owner->journal.sequence;
    owner->receipt.ram_publication_id = ++owner->publication_generation;
    owner->receipt.captured_at_ms = facts.captured_at_ms;
    owner->receipt.committed = 1U;
    owner->phase = APP_INTERFACE_OWNER_RESTORED;
    *out_receipt = owner->receipt;
    return APP_INTERFACE_OWNER_OK;
}

#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
/* 纯值核原人工请求/窗口证明，不单独授测量。 */
uint8_t AppInterfaceOwner_RecoveryRestoreAuthorized(const AppInterfaceOwner *owner)
{
    return (uint8_t)((owner != NULL) && (owner->config.domain == APP_INTERFACE_OWNER_BOARD) &&
        (owner->recovery_restore_authorized == 1U) && (owner->recovery_nonce != 0U) &&
        (owner->first_fault_code == owner->recovery_fault_code) && (owner->first_fault_code != 0U) &&
        ((owner->phase == APP_INTERFACE_OWNER_RESTORING) ||
         (owner->phase == APP_INTERFACE_OWNER_ORDINARY_READY) || (owner->phase == APP_INTERFACE_OWNER_COMMITTING)) &&
        (owner->config.ops.CheckRecoveryRestore != NULL) &&
        owner->config.ops.CheckRecoveryRestore(owner->config.provider_context, &owner->activity,
            owner->recovery_nonce, owner->receipt.action_id, owner->receipt.issued_at_ms, owner->receipt.deadline_ms));
}

/* 为已通过诊断的人工请求准备恢复专用动作。 */
AppInterfaceOwnerResult AppInterfaceOwner_PrepareRecoveryRestore(AppInterfaceOwner *owner,
    const AppInterfaceOwnerTicket *ticket, uint64_t nonce, uint32_t action_id,
    uint64_t issued, uint64_t deadline, uint64_t now)
{
    if ((owner == NULL) || (ticket == NULL) || (owner->config.domain != APP_INTERFACE_OWNER_BOARD) ||
        (owner->phase != APP_INTERFACE_OWNER_FAULT_LOCKED) || (owner->first_fault_code == 0U) ||
        (owner->restore_submitted != 0U) || (owner->board_restore_prepared != 0U) ||
        (nonce == 0U) || (action_id == 0U) || (action_id == UINT32_MAX) ||
        (issued > now) || (deadline <= now) ||
        (AppInterfaceOwner_CheckContainment(owner, ticket, now) != APP_INTERFACE_OWNER_OK) ||
        (owner->config.ops.CheckRecoveryRestore == NULL) ||
        !owner->config.ops.CheckRecoveryRestore(owner->config.provider_context, ticket, nonce, action_id, issued, deadline)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    owner->receipt.activity = *ticket; owner->receipt.domain = owner->config.domain;
    owner->receipt.action_id = action_id; owner->receipt.operation_id = owner->journal.sequence;
    owner->receipt.issued_at_ms = issued; owner->receipt.deadline_ms = deadline;
    owner->recovery_nonce = nonce; owner->recovery_fault_code = owner->first_fault_code;
    owner->board_restore_prepared = 1U; owner->recovery_restore_authorized = 1U;
    owner->phase = APP_INTERFACE_OWNER_RESTORING;
    return APP_INTERFACE_OWNER_OK;
}

/* 仅最终栅栏使用；当前首故障保留在协调器与持久历史中，此处不清独立禁止或新故障。 */
void AppInterfaceOwner_PublishRecoveryCommit(AppInterfaceOwner *owner, const AppInterfaceOwnerReceipt *receipt)
{
    owner->first_fault_code = 0U;
    owner->recovery_restore_authorized = 0U;
    AppInterfaceOwner_PublishBoardCommit(owner, receipt);
}

/* CLOSED前准备板级联合恢复证明，不走分离日志后备。 */
AppInterfaceOwnerResult AppInterfaceOwner_PrepareBoardRestore(AppInterfaceOwner *owner,
    const AppInterfaceOwnerTicket *ticket, uint32_t action_id,
    uint64_t issued_at_ms, uint64_t deadline_ms, uint64_t now_ms)
{
    AppInterfaceOwnerResult result;
    if ((owner == NULL) || (owner->config.domain != APP_INTERFACE_OWNER_BOARD)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    result = AppInterfaceOwner_Check(owner, ticket, now_ms);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    now_ms = owner->last_now_ms;
    if ((owner->phase != APP_INTERFACE_OWNER_ACTIVE) || (owner->restore_submitted != 0U) ||
        (owner->board_restore_prepared != 0U) || (action_id == 0U) ||
        (issued_at_ms > now_ms) || (deadline_ms <= now_ms)) {
        return Owner_Fail(owner, OWNER_FAULT_RESTORE);
    }
    owner->receipt.activity = *ticket; owner->receipt.domain = owner->config.domain;
    owner->receipt.action_id = action_id; owner->receipt.operation_id = owner->journal.sequence;
    owner->receipt.issued_at_ms = issued_at_ms; owner->receipt.deadline_ms = deadline_ms;
    owner->board_restore_prepared = 1U;
    owner->phase = APP_INTERFACE_OWNER_RESTORING;
    return APP_INTERFACE_OWNER_OK;
}

/* 同一最终栅栏发布预检板级回执，不清独立故障。 */
void AppInterfaceOwner_PublishBoardCommit(AppInterfaceOwner *owner,
    const AppInterfaceOwnerReceipt *publication)
{
    /* 只由板级provider已预检、无失败的RAM发布调用；复制回执不清独立故障或开门。 */
    if ((owner == NULL) || (publication == NULL)) { return; }
    owner->receipt = *publication;
    owner->publication_generation = publication->ram_publication_id;
    if ((owner->phase == APP_INTERFACE_OWNER_COMMITTING) && (owner->first_fault_code == 0U)) {
        owner->phase = APP_INTERFACE_OWNER_RESTORED;
    }
}

/* 最终栅栏撤销已归还的板级借用，不执行外部检查。 */
void AppInterfaceOwner_RetireBoardCommit(AppInterfaceOwner *owner)
{
    owner->release_submitted = 1U;
    owner->grant_in_progress = 0U;
    if (owner->first_fault_code == 0U) {
        owner->cleanup_required = 0U;
        owner->handover_phase = APP_INTERFACE_OWNER_HANDOVER_RETIRED;
        owner->phase = APP_INTERFACE_OWNER_IDLE;
    } else {
        owner->cleanup_required = 1U;
        owner->handover_phase = APP_INTERFACE_OWNER_HANDOVER_FAULT;
        owner->phase = APP_INTERFACE_OWNER_FAULT_LOCKED;
    }
}
#endif

/* 只读已确认回执，不重建或刷新完成时刻。 */
AppInterfaceOwnerResult AppInterfaceOwner_ReadReceipt(AppInterfaceOwner *owner,
    const AppInterfaceOwnerTicket *ticket, uint64_t now_ms,
    AppInterfaceOwnerReceipt *out_receipt)
{
    AppInterfaceOwnerFacts facts = {0};
    AppInterfaceOwnerResult result;
    if (out_receipt == NULL) { return APP_INTERFACE_OWNER_NOT_READY; }
    (void)memset(out_receipt, 0, sizeof(*out_receipt));
    if ((owner != NULL) && (owner->initialized == 1U) &&
        (owner->phase == APP_INTERFACE_OWNER_FAULT_LOCKED)) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    if ((owner == NULL) || (owner->initialized != 1U) ||
        ((owner->phase != APP_INTERFACE_OWNER_ORDINARY_READY) &&
         (owner->phase != APP_INTERFACE_OWNER_RESTORED))) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    result = Owner_RestoreFacts(owner, ticket, now_ms, &facts);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    now_ms = owner->last_now_ms;
    if (!Owner_SameGenerations(&facts, &owner->restored)) {
        return Owner_Fail(owner, OWNER_FAULT_FACT);
    }
    if (Owner_ReadJournal(owner, &now_ms) != APP_INTERFACE_OWNER_OK) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    result = Owner_ReadFacts(owner, &now_ms, APP_INTERFACE_OWNER_RESTORE_FACTS, &facts);
    if ((result != APP_INTERFACE_OWNER_OK) ||
        !Owner_SameGenerations(&facts, &owner->restored)) {
        return Owner_Fail(owner, OWNER_FAULT_FACT);
    }
    owner->receipt.captured_at_ms = facts.captured_at_ms;
    *out_receipt = owner->receipt;
    return APP_INTERFACE_OWNER_OK;
}

/* 仅同一恢复提交成功后释放原票，未清债务拒绝。 */
AppInterfaceOwnerResult AppInterfaceOwner_Release(AppInterfaceOwner *owner,
    const AppInterfaceOwnerTicket *ticket, uint64_t now_ms)
{
    AppInterfaceOwnerReceipt current = {0};
    AppInterfaceOwnerResult result = AppInterfaceOwner_ReadReceipt(owner, ticket, now_ms, &current);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    if ((owner->phase != APP_INTERFACE_OWNER_RESTORED) ||
        (current.committed != 1U) || (current.durable_closed_id == 0U) ||
        (current.ram_publication_id == 0U) || (owner->release_submitted != 0U)) {
        return Owner_Fail(owner, OWNER_FAULT_RELEASE);
    }
    owner->release_submitted = 1U;
    result = owner->config.ops.ReleaseResources(owner->config.provider_context, ticket);
    if (result != APP_INTERFACE_OWNER_OK) { return Owner_Fail(owner, OWNER_FAULT_RELEASE); }
    if (Owner_RefreshTime(owner, &now_ms) != APP_INTERFACE_OWNER_OK) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    owner->cleanup_required = 0U;
    if (owner->handover_phase == APP_INTERFACE_OWNER_HANDOVER_GRANTED) {
        owner->handover_phase = APP_INTERFACE_OWNER_HANDOVER_RETIRED;
    }
    owner->grant_in_progress = 0U;
    (void)memset(&owner->activity, 0, sizeof(owner->activity));
    owner->phase = APP_INTERFACE_OWNER_IDLE;
    return APP_INTERFACE_OWNER_OK;
}

#endif
