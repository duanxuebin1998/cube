/*
 * 模块职责：实现结果 payload seqlock 的 host-only 纯值状态转换和五步 reader 校验。
 * 数据边界：仅操作显式值对象，不访问产品运行态、普通测量全局或硬件寄存器。
 * 权限边界：本模块不实现原子访问、内存屏障、临界区、正式 receipt 或发布 authority。
 */
#include "safety_result_payload_seqlock_candidate.h"

#include <stddef.h>
#include <string.h>

_Static_assert(sizeof(SafetyResultPayloadSeqlockCandidateContext) == 32UL,
               "payload seqlock context layout changed");
_Static_assert(sizeof(SafetyResultPayloadSeqlockCandidateMetadata) ==
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_METADATA_SIZE,
               "payload seqlock metadata layout changed");
_Static_assert(sizeof(SafetyResultPayloadSeqlockCandidatePayload) ==
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_PAYLOAD_SIZE,
               "payload seqlock payload layout changed");
_Static_assert(sizeof(SafetyResultPayloadSeqlockCandidateSlot) ==
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SLOT_SIZE,
               "payload seqlock slot layout changed");
_Static_assert(sizeof(SafetyResultPayloadSeqlockCandidateGateObservation) ==
                   56UL,
               "payload seqlock gate observation layout changed");
_Static_assert(sizeof(SafetyResultPayloadSeqlockCandidateReadObservation) ==
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_OBSERVATION_SIZE,
               "payload seqlock read observation layout changed");
_Static_assert(offsetof(SafetyResultPayloadSeqlockCandidateSlot, payload) ==
                   16UL,
               "payload seqlock slot payload offset changed");
_Static_assert(offsetof(SafetyResultPayloadSeqlockCandidatePayload, metadata) ==
                   0UL,
               "payload seqlock metadata offset changed");
_Static_assert(offsetof(SafetyResultPayloadSeqlockCandidatePayload, content) ==
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_METADATA_SIZE,
               "payload seqlock content offset changed");

/*
 * 函数用途：检查 32 位身份是否避开零值和全 1 保留值。
 * 调用场景：复核时域、配置 generation 和样本号时调用。
 * 关键约束：只判断保留值，不证明身份来源。
 */
static bool SafetyResultPayloadSeqlockCandidate_IsLiveU32(uint32_t value)
{
    return (value != 0U) && (value != UINT32_MAX);
}

/*
 * 函数用途：检查 64 位身份是否避开零值和全 1 保留值。
 * 调用场景：复核 boot incarnation 和 session 身份时调用。
 * 关键约束：只判断保留值，不查询持久化 authority。
 */
static bool SafetyResultPayloadSeqlockCandidate_IsLiveU64(uint64_t value)
{
    return (value != UINT64_C(0)) && (value != UINT64_MAX);
}

/*
 * 函数用途：复核上下文全部显式字段。
 * 调用场景：payload、gate 和当前 reader 上下文比较前调用。
 * 关键约束：config CRC 可为任意计算结果；reserved 字段必须保持为零。
 */
static bool SafetyResultPayloadSeqlockCandidate_ContextIsValid(
    const SafetyResultPayloadSeqlockCandidateContext *context)
{
    return (context != NULL) &&
           SafetyResultPayloadSeqlockCandidate_IsLiveU64(
               context->boot_incarnation_id) &&
           SafetyResultPayloadSeqlockCandidate_IsLiveU64(
               context->safety_session_epoch_id) &&
           SafetyResultPayloadSeqlockCandidate_IsLiveU32(
               context->time_domain_id) &&
           SafetyResultPayloadSeqlockCandidate_IsLiveU32(
               context->config_generation) &&
           (context->reserved_zero == 0U);
}

/*
 * 函数用途：逐字段比较两个上下文纯值。
 * 调用场景：reader 绑定当前、门和 payload 身份时调用。
 * 关键约束：不比较填充字节，不把相等值解释为 authority。
 */
static bool SafetyResultPayloadSeqlockCandidate_ContextsMatch(
    const SafetyResultPayloadSeqlockCandidateContext *left,
    const SafetyResultPayloadSeqlockCandidateContext *right)
{
    return (left->boot_incarnation_id == right->boot_incarnation_id) &&
           (left->safety_session_epoch_id ==
            right->safety_session_epoch_id) &&
           (left->time_domain_id == right->time_domain_id) &&
           (left->config_generation == right->config_generation) &&
           (left->config_crc32c == right->config_crc32c) &&
           (left->reserved_zero == right->reserved_zero);
}

/*
 * 函数用途：检查序号是否为 reader 可接受的普通非零偶数。
 * 调用场景：槽复核、提交和五步 reader 校验时调用。
 * 关键约束：终止偶数和全 1 永不作为普通值接受。
 */
static bool SafetyResultPayloadSeqlockCandidate_IsNormalEvenSequence(
    uint32_t sequence)
{
    return (sequence != 0U) &&
           (sequence <=
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_MAX_NORMAL) &&
           ((sequence & 1UL) == 0U);
}

/*
 * 函数用途：检查序号是否为一次未提交写入使用的普通奇数。
 * 调用场景：WRITING、PAYLOAD_READY 和 CommitWrite 前调用。
 * 关键约束：奇数的后继必须仍落在普通偶数范围内。
 */
static bool SafetyResultPayloadSeqlockCandidate_IsNormalOddSequence(
    uint32_t sequence)
{
    return (sequence != UINT32_MAX) &&
           ((sequence & 1UL) != 0U) &&
           (sequence <
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_MAX_NORMAL);
}

/*
 * 函数用途：判断槽是否处于尚未发布终止偶数的两个终止中间阶段。
 * 调用场景：普通 writer API 在读取其它无关输入前保持终止阶段吸收。
 * 关键约束：只分类状态标记；槽自洽性由后续规范化或完整校验负责。
 */
static bool SafetyResultPayloadSeqlockCandidate_IsTerminationPendingState(
    uint32_t state)
{
    return (state ==
            (uint32_t)
                SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINATING) ||
           (state ==
            (uint32_t)
                SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINAL_CLEAR_READY);
}

/*
 * 函数用途：判断槽是否已经携带任一终止偶数标记。
 * 调用场景：writer 在整槽复核前执行保守终止分类。
 * 关键约束：状态或序号任一命中都只能失败关闭，不能恢复普通写入。
 */
static bool SafetyResultPayloadSeqlockCandidate_HasTerminalMarker(
    const SafetyResultPayloadSeqlockCandidateSlot *slot)
{
    return (slot->state ==
            (uint32_t)SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINAL) ||
           (slot->sequence ==
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL);
}

/*
 * 函数用途：判断槽是否已经携带任一终止奇数标记。
 * 调用场景：普通 writer 在整槽复核前执行保守终止分类。
 * 关键约束：终止偶数由调用方先行分类，本函数只识别待完成的终止屏障。
 */
static bool SafetyResultPayloadSeqlockCandidate_HasTerminatingMarker(
    const SafetyResultPayloadSeqlockCandidateSlot *slot)
{
    return SafetyResultPayloadSeqlockCandidate_IsTerminationPendingState(
               slot->state) ||
           (slot->sequence ==
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL_ODD);
}

/*
 * 函数用途：把任意带终止奇数标记的槽规范化为有效待终止槽。
 * 调用场景：普通 writer 或终止失效入口遇到部分损坏终止标记时调用。
 * 关键约束：CLEAR_READY 不得回退；其它标记保留 payload 并进入 TERMINATING。
 */
static void SafetyResultPayloadSeqlockCandidate_NormalizeTerminationPending(
    SafetyResultPayloadSeqlockCandidateSlot *slot)
{
    slot->schema_version =
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SCHEMA_VERSION;
    slot->struct_size = SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SLOT_SIZE;
    slot->sequence =
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL_ODD;
    if (slot->state ==
        (uint32_t)
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINAL_CLEAR_READY) {
        (void)memset(&slot->payload, 0, sizeof(slot->payload));
    } else {
        slot->state =
            (uint32_t)
                SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINATING;
    }
}

/*
 * 函数用途：把任意带终止偶数标记的槽规范化为有效 TERMINAL 槽。
 * 调用场景：所有 writer 在整槽复核前保持终止吸收时调用。
 * 关键约束：终止偶数发布前同时清除完整 payload，不保留可见结果。
 */
static void SafetyResultPayloadSeqlockCandidate_NormalizeTerminal(
    SafetyResultPayloadSeqlockCandidateSlot *slot)
{
    slot->schema_version =
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SCHEMA_VERSION;
    slot->struct_size = SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SLOT_SIZE;
    slot->state =
        (uint32_t)SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINAL;
    slot->sequence =
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL;
    (void)memset(&slot->payload, 0, sizeof(slot->payload));
}

/*
 * 函数用途：复核完整 payload 及 metadata/content 的值级绑定。
 * 调用场景：WritePayload、槽复核和 reader 复制前调用。
 * 关键约束：摘要只作随机损坏检测；相等纯值不构成来源 authority。
 */
static bool SafetyResultPayloadSeqlockCandidate_PayloadIsValid(
    const SafetyResultPayloadSeqlockCandidatePayload *payload)
{
    const SafetyResultPayloadSeqlockCandidateMetadata *metadata;
    const SafetyResultContent *content;

    if (payload == NULL) {
        return false;
    }
    metadata = &payload->metadata;
    content = &payload->content;

    if (!SafetyResultContent_IsValid(content)) {
        return false;
    }

    return SafetyResultPayloadSeqlockCandidate_ContextIsValid(
               &metadata->context) &&
           (metadata->context.boot_incarnation_id ==
            content->source_input.boot_incarnation_id) &&
           (metadata->context.safety_session_epoch_id ==
            content->source_input.safety_session_epoch_id) &&
           (metadata->context.time_domain_id ==
            content->source_input.time_domain_id) &&
           (metadata->context.config_generation ==
            content->source_input.config_generation) &&
           (metadata->context.config_crc32c ==
            content->source_input.config_crc32c) &&
           (metadata->gate_epoch != 0U) &&
           (metadata->gate_epoch <=
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_GATE_EPOCH_MAX_NORMAL) &&
           (metadata->gate_epoch == content->closed_gate_epoch) &&
           (metadata->content_crc32c == content->content_crc32c) &&
           (metadata->content_crc32c_inverse ==
            content->content_crc32c_inverse) &&
           (metadata->content_crc32c_inverse ==
            ~metadata->content_crc32c) &&
           SafetyResultPayloadSeqlockCandidate_IsLiveU32(
               metadata->sensor_sample_counter) &&
           (metadata->sensor_sample_counter ==
            content->source_input.sensor_sample_counter) &&
           (metadata->assembled_at_ms ==
            content->source_input.assembled_at_ms) &&
           (metadata->assembled_at_ms <= metadata->committed_at_ms) &&
           (metadata->committed_at_ms < metadata->valid_until_ms);
}

/*
 * 函数用途：判断完整 payload 的固定对象表示是否全部为零。
 * 调用场景：复核 EMPTY 和 TERMINAL 槽不会保留可见内容时调用。
 * 关键约束：对象由本模块以 memset 清除；固定表示检查同时拒绝残留填充字节。
 */
static bool SafetyResultPayloadSeqlockCandidate_PayloadIsZero(
    const SafetyResultPayloadSeqlockCandidatePayload *payload)
{
    const unsigned char *bytes = (const unsigned char *)payload;
    size_t index;
    bool is_zero = true;

    for (index = 0U;
         index < SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_PAYLOAD_SIZE;
         index++) {
        if (bytes[index] != 0U) {
            is_zero = false;
        }
    }
    return is_zero;
}

/*
 * 函数用途：复核一份 OPEN 门观测。
 * 调用场景：reader 已排除 terminal 后分别校验 gate-before 和 gate-after。
 * 关键约束：只验证纯值字段，不执行真实 gate load。
 */
static bool SafetyResultPayloadSeqlockCandidate_OpenGateIsValid(
    const SafetyResultPayloadSeqlockCandidateGateObservation *gate)
{
    return (gate->gate_state ==
            (uint32_t)
                SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_GATE_OPEN) &&
           (gate->gate_epoch != 0U) &&
           (gate->gate_epoch <=
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_GATE_EPOCH_MAX_NORMAL) &&
           SafetyResultPayloadSeqlockCandidate_IsNormalEvenSequence(
               gate->payload_even_sequence) &&
           (gate->reserved_zero == 0U) &&
           SafetyResultPayloadSeqlockCandidate_ContextIsValid(
               &gate->context) &&
           (gate->valid_until_ms != UINT64_C(0));
}

/*
 * 函数用途：逐字段比较两份 gate 观测。
 * 调用场景：五步 reader 最后确认读取期间 gate 没有变化。
 * 关键约束：不比较结构填充字节。
 */
static bool SafetyResultPayloadSeqlockCandidate_GatesMatch(
    const SafetyResultPayloadSeqlockCandidateGateObservation *left,
    const SafetyResultPayloadSeqlockCandidateGateObservation *right)
{
    return (left->gate_state == right->gate_state) &&
           (left->gate_epoch == right->gate_epoch) &&
           (left->payload_even_sequence ==
            right->payload_even_sequence) &&
           (left->reserved_zero == right->reserved_zero) &&
           SafetyResultPayloadSeqlockCandidate_ContextsMatch(
               &left->context, &right->context) &&
           (left->valid_until_ms == right->valid_until_ms);
}

/*
 * 函数用途：在可写输出存在时清零失败结果。
 * 调用场景：所有 writer 参数或状态失败路径共用。
 * 关键约束：调用方必须先把可能同址的输入复制到局部变量。
 */
static void SafetyResultPayloadSeqlockCandidate_ClearSlot(
    SafetyResultPayloadSeqlockCandidateSlot *slot)
{
    if (slot != NULL) {
        (void)memset(slot, 0, sizeof(*slot));
    }
}

/*
 * 函数用途：清除 reader 输出并返回指定失败结果。
 * 调用场景：reader 完成当前路径所需的全部输入读取后统一失败关闭。
 * 关键约束：调用前不得再需要读取可能与输出同址的 payload_snapshot。
 */
static SafetyResultPayloadSeqlockCandidateResult
SafetyResultPayloadSeqlockCandidate_ClearPayloadAndReturn(
    SafetyResultPayloadSeqlockCandidatePayload *out_payload,
    SafetyResultPayloadSeqlockCandidateResult result)
{
    (void)memset(out_payload, 0, sizeof(*out_payload));
    return result;
}

/*
 * 函数用途：初始化尚未发布 payload 的候选槽。
 * 调用场景：主机纯值模型在 boot 生命周期开始时调用一次。
 * 关键约束：不提供重复初始化权限或正式 boot authority。
 */
SafetyResultPayloadSeqlockCandidateResult
SafetyResultPayloadSeqlockCandidate_Init(
    SafetyResultPayloadSeqlockCandidateSlot *out_slot)
{
    if (out_slot == NULL) {
        return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memset(out_slot, 0, sizeof(*out_slot));
    out_slot->schema_version =
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SCHEMA_VERSION;
    out_slot->struct_size =
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SLOT_SIZE;
    out_slot->state =
        (uint32_t)SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_EMPTY;
    return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK;
}

/*
 * 函数用途：复核槽的 schema、阶段、序号和 payload 字段关系。
 * 调用场景：每个 writer 边沿前后及主机故障注入后调用。
 * 关键约束：终止首步允许保留不可信 payload，后续阶段必须已经清零。
 */
bool SafetyResultPayloadSeqlockCandidate_IsValid(
    const SafetyResultPayloadSeqlockCandidateSlot *slot)
{
    bool is_valid;

    if ((slot == NULL) ||
        (slot->schema_version !=
         SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SCHEMA_VERSION) ||
        (slot->struct_size !=
         SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SLOT_SIZE)) {
        return false;
    }

    switch (slot->state) {
        case (uint32_t)SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_EMPTY:
            is_valid =
                (slot->sequence == 0U) &&
                SafetyResultPayloadSeqlockCandidate_PayloadIsZero(
                    &slot->payload);
            break;
        case (uint32_t)SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_WRITING:
            is_valid =
                SafetyResultPayloadSeqlockCandidate_IsNormalOddSequence(
                slot->sequence);
            break;
        case (uint32_t)
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_PAYLOAD_READY:
            is_valid =
                SafetyResultPayloadSeqlockCandidate_IsNormalOddSequence(
                    slot->sequence) &&
                SafetyResultPayloadSeqlockCandidate_PayloadIsValid(
                    &slot->payload);
            break;
        case (uint32_t)SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_COMMITTED:
            is_valid =
                SafetyResultPayloadSeqlockCandidate_IsNormalEvenSequence(
                    slot->sequence) &&
                SafetyResultPayloadSeqlockCandidate_PayloadIsValid(
                    &slot->payload);
            break;
        case (uint32_t)
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINATING:
            is_valid =
                slot->sequence ==
                SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL_ODD;
            break;
        case (uint32_t)
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINAL_CLEAR_READY:
            is_valid =
                (slot->sequence ==
                 SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL_ODD) &&
                SafetyResultPayloadSeqlockCandidate_PayloadIsZero(
                    &slot->payload);
            break;
        case (uint32_t)SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINAL:
            is_valid =
                (slot->sequence ==
                 SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL) &&
                SafetyResultPayloadSeqlockCandidate_PayloadIsZero(
                    &slot->payload);
            break;
        default:
            is_valid = false;
            break;
    }
    return is_valid;
}

/*
 * 函数用途：把空槽或已提交槽推进到普通奇数写入阶段。
 * 调用场景：每次完整 payload 写入开始前调用。
 * 关键约束：最后普通偶数只能进入终止奇数阶段，不能直接发布终止偶数。
 */
SafetyResultPayloadSeqlockCandidateResult
SafetyResultPayloadSeqlockCandidate_BeginWrite(
    const SafetyResultPayloadSeqlockCandidateSlot *current_slot,
    SafetyResultPayloadSeqlockCandidateSlot *next_slot)
{
    SafetyResultPayloadSeqlockCandidateSlot current;

    if ((current_slot == NULL) || (next_slot == NULL)) {
        SafetyResultPayloadSeqlockCandidate_ClearSlot(next_slot);
        return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    current = *current_slot;
    if (SafetyResultPayloadSeqlockCandidate_HasTerminalMarker(&current)) {
        SafetyResultPayloadSeqlockCandidate_NormalizeTerminal(&current);
        *next_slot = current;
        return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL;
    }
    if (SafetyResultPayloadSeqlockCandidate_HasTerminatingMarker(&current)) {
        SafetyResultPayloadSeqlockCandidate_NormalizeTerminationPending(
            &current);
        *next_slot = current;
        return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINATING;
    }
    if (!SafetyResultPayloadSeqlockCandidate_IsValid(&current)) {
        SafetyResultPayloadSeqlockCandidate_ClearSlot(next_slot);
        return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_STATE_INVALID;
    }
    if ((current.state !=
         (uint32_t)SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_EMPTY) &&
        (current.state !=
         (uint32_t)SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_COMMITTED)) {
        SafetyResultPayloadSeqlockCandidate_ClearSlot(next_slot);
        return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_STATE_INVALID;
    }
    if (current.sequence ==
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_MAX_NORMAL) {
        current.state =
            (uint32_t)
                SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINATING;
        current.sequence =
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL_ODD;
        *next_slot = current;
        return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINATING;
    }

    current.state =
        (uint32_t)SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_WRITING;
    current.sequence++;
    *next_slot = current;
    return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK;
}

/*
 * 函数用途：复制完整有效 payload 并把普通写入推进到准备提交阶段。
 * 调用场景：BeginWrite 成功后的单写者步骤。
 * 关键约束：先识别终止吸收态，再检查或读取 payload。
 */
SafetyResultPayloadSeqlockCandidateResult
SafetyResultPayloadSeqlockCandidate_WritePayload(
    const SafetyResultPayloadSeqlockCandidateSlot *current_slot,
    const SafetyResultPayloadSeqlockCandidatePayload *payload,
    SafetyResultPayloadSeqlockCandidateSlot *next_slot)
{
    SafetyResultPayloadSeqlockCandidateSlot current;

    if ((current_slot == NULL) || (next_slot == NULL)) {
        SafetyResultPayloadSeqlockCandidate_ClearSlot(next_slot);
        return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    current = *current_slot;
    if (SafetyResultPayloadSeqlockCandidate_HasTerminalMarker(&current)) {
        SafetyResultPayloadSeqlockCandidate_NormalizeTerminal(&current);
        *next_slot = current;
        return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL;
    }
    if (SafetyResultPayloadSeqlockCandidate_HasTerminatingMarker(&current)) {
        SafetyResultPayloadSeqlockCandidate_NormalizeTerminationPending(
            &current);
        *next_slot = current;
        return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINATING;
    }
    if (!SafetyResultPayloadSeqlockCandidate_IsValid(&current)) {
        SafetyResultPayloadSeqlockCandidate_ClearSlot(next_slot);
        return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_STATE_INVALID;
    }
    if (payload == NULL) {
        SafetyResultPayloadSeqlockCandidate_ClearSlot(next_slot);
        return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if ((current.state !=
         (uint32_t)SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_WRITING) ||
        !SafetyResultPayloadSeqlockCandidate_IsNormalOddSequence(
            current.sequence)) {
        SafetyResultPayloadSeqlockCandidate_ClearSlot(next_slot);
        return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_STATE_INVALID;
    }
    if (!SafetyResultPayloadSeqlockCandidate_PayloadIsValid(payload)) {
        SafetyResultPayloadSeqlockCandidate_ClearSlot(next_slot);
        return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_PAYLOAD_INVALID;
    }

    current.payload = *payload;
    current.state =
        (uint32_t)
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_PAYLOAD_READY;
    *next_slot = current;
    return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK;
}

/*
 * 函数用途：把准备提交的普通奇数写入推进为可读普通偶数。
 * 调用场景：完整 payload 写入完成后的最后一个普通提交步骤。
 * 关键约束：终止中间态和终止态均保持原值，不得被普通提交重开。
 */
SafetyResultPayloadSeqlockCandidateResult
SafetyResultPayloadSeqlockCandidate_CommitWrite(
    const SafetyResultPayloadSeqlockCandidateSlot *current_slot,
    SafetyResultPayloadSeqlockCandidateSlot *next_slot)
{
    SafetyResultPayloadSeqlockCandidateSlot current;

    if ((current_slot == NULL) || (next_slot == NULL)) {
        SafetyResultPayloadSeqlockCandidate_ClearSlot(next_slot);
        return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    current = *current_slot;
    if (SafetyResultPayloadSeqlockCandidate_HasTerminalMarker(&current)) {
        SafetyResultPayloadSeqlockCandidate_NormalizeTerminal(&current);
        *next_slot = current;
        return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL;
    }
    if (SafetyResultPayloadSeqlockCandidate_HasTerminatingMarker(&current)) {
        SafetyResultPayloadSeqlockCandidate_NormalizeTerminationPending(
            &current);
        *next_slot = current;
        return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINATING;
    }
    if (!SafetyResultPayloadSeqlockCandidate_IsValid(&current)) {
        SafetyResultPayloadSeqlockCandidate_ClearSlot(next_slot);
        return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_STATE_INVALID;
    }
    if ((current.state !=
         (uint32_t)
             SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_PAYLOAD_READY) ||
        !SafetyResultPayloadSeqlockCandidate_IsNormalOddSequence(
            current.sequence)) {
        SafetyResultPayloadSeqlockCandidate_ClearSlot(next_slot);
        return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_STATE_INVALID;
    }

    current.sequence++;
    current.state =
        (uint32_t)SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_COMMITTED;
    *next_slot = current;
    return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK;
}

/*
 * 函数用途：把完整结果组装和三个 payload 写入阶段收口到同一个纯值事务。
 * 调用场景：首次发布和连续更新共用；调用方继续独立检查门状态、稳定性和能力。
 * 关键约束：局部槽复用原就地转换，输出最后复制；不改变当前槽、门、owner 或能力。
 */
SafetyResultPayloadSeqlockCandidateResult
SafetyResultPayloadSeqlockCandidate_PrepareResult(
    const SafetyResultPayloadSeqlockCandidateSlot *current_slot,
    const SafetyResultPayloadSeqlockCandidateContext *context,
    const SafetyResultContent *content,
    uint64_t committed_at_ms,
    uint64_t valid_until_ms,
    SafetyResultPayloadSeqlockCandidateSlot *out_slot)
{
    SafetyResultPayloadSeqlockCandidateSlot prepared_slot;
    SafetyResultPayloadSeqlockCandidatePayload payload;
    SafetyResultPayloadSeqlockCandidateResult result;

    if (out_slot == NULL) {
        return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    result = SafetyResultPayloadSeqlockCandidate_BeginWrite(
        current_slot, &prepared_slot);
    if (result != SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK) {
        *out_slot = prepared_slot;
        return result;
    }
    if ((context == NULL) || (content == NULL)) {
        SafetyResultPayloadSeqlockCandidate_ClearSlot(out_slot);
        return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memset(&payload, 0, sizeof(payload));
    payload.metadata.context = *context;
    payload.content = *content;
    payload.metadata.gate_epoch = payload.content.closed_gate_epoch;
    payload.metadata.content_crc32c = payload.content.content_crc32c;
    payload.metadata.content_crc32c_inverse =
        payload.content.content_crc32c_inverse;
    payload.metadata.sensor_sample_counter =
        payload.content.source_input.sensor_sample_counter;
    payload.metadata.assembled_at_ms =
        payload.content.source_input.assembled_at_ms;
    payload.metadata.committed_at_ms = committed_at_ms;
    payload.metadata.valid_until_ms = valid_until_ms;
    result = SafetyResultPayloadSeqlockCandidate_WritePayload(
        &prepared_slot, &payload, &prepared_slot);
    if (result == SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK) {
        result = SafetyResultPayloadSeqlockCandidate_CommitWrite(
            &prepared_slot, &prepared_slot);
    }
    *out_slot = prepared_slot;
    return result;
}

/*
 * 函数用途：以最多三次显式调用完成终止奇数、payload 清除和终止偶数发布。
 * 调用场景：序号耗尽、槽损坏或 boot 生命周期终止时调用。
 * 关键约束：已有终止标记按当前阶段规范化并继续；终止偶数优先且永久吸收。
 */
SafetyResultPayloadSeqlockCandidateResult
SafetyResultPayloadSeqlockCandidate_InvalidateTerminal(
    const SafetyResultPayloadSeqlockCandidateSlot *current_slot,
    SafetyResultPayloadSeqlockCandidateSlot *next_slot)
{
    SafetyResultPayloadSeqlockCandidateSlot current;

    if ((current_slot == NULL) || (next_slot == NULL)) {
        SafetyResultPayloadSeqlockCandidate_ClearSlot(next_slot);
        return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    current = *current_slot;
    if (SafetyResultPayloadSeqlockCandidate_HasTerminalMarker(&current)) {
        SafetyResultPayloadSeqlockCandidate_NormalizeTerminal(&current);
        *next_slot = current;
        return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL;
    }
    if (SafetyResultPayloadSeqlockCandidate_IsValid(&current)) {
        if (current.state ==
            (uint32_t)
                SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINATING) {
            (void)memset(&current.payload, 0, sizeof(current.payload));
            current.state =
                (uint32_t)
                    SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINAL_CLEAR_READY;
            *next_slot = current;
            return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINATING;
        }
        if (current.state ==
            (uint32_t)
                SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINAL_CLEAR_READY) {
            current.state =
                (uint32_t)
                    SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINAL;
            current.sequence =
                SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL;
            *next_slot = current;
            return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL;
        }
    }

    SafetyResultPayloadSeqlockCandidate_NormalizeTerminationPending(&current);
    *next_slot = current;
    return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINATING;
}

/*
 * 函数用途：验证固定五步观测并只在全部值一致时复制 payload。
 * 调用场景：主机确定性交错模型模拟 terminal reader。
 * 关键约束：校验结束后才清零失败输出或重叠安全复制成功值，允许输出指向观测内的 payload 成员。
 */
SafetyResultPayloadSeqlockCandidateResult
SafetyResultPayloadSeqlockCandidate_Read(
    const SafetyResultPayloadSeqlockCandidateReadObservation *observation,
    SafetyResultPayloadSeqlockCandidatePayload *out_payload)
{
    if (out_payload == NULL) {
        return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (observation == NULL) {
        return SafetyResultPayloadSeqlockCandidate_ClearPayloadAndReturn(
            out_payload,
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_INVALID_ARGUMENT);
    }

    if ((observation->gate_before.gate_state ==
         (uint32_t)
             SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_GATE_TERMINAL_CLOSED) ||
        (observation->gate_after.gate_state ==
         (uint32_t)
             SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_GATE_TERMINAL_CLOSED) ||
        (observation->sequence_before ==
         SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL) ||
        (observation->sequence_after ==
         SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL)) {
        return SafetyResultPayloadSeqlockCandidate_ClearPayloadAndReturn(
            out_payload,
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL);
    }
    if ((observation->reserved_zero_before != 0U) ||
        (observation->reserved_zero_after != 0U)) {
        return SafetyResultPayloadSeqlockCandidate_ClearPayloadAndReturn(
            out_payload,
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_STATE_INVALID);
    }
    if (!SafetyResultPayloadSeqlockCandidate_OpenGateIsValid(
            &observation->gate_before) ||
        !SafetyResultPayloadSeqlockCandidate_OpenGateIsValid(
            &observation->gate_after)) {
        return SafetyResultPayloadSeqlockCandidate_ClearPayloadAndReturn(
            out_payload,
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_STATE_INVALID);
    }
    if (!SafetyResultPayloadSeqlockCandidate_GatesMatch(
            &observation->gate_before,
            &observation->gate_after)) {
        return SafetyResultPayloadSeqlockCandidate_ClearPayloadAndReturn(
            out_payload,
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_GATE_MISMATCH);
    }
    if (!SafetyResultPayloadSeqlockCandidate_IsNormalEvenSequence(
            observation->sequence_before) ||
        (observation->sequence_before != observation->sequence_after) ||
        (observation->sequence_before !=
         observation->gate_before.payload_even_sequence) ||
        (observation->sequence_after !=
         observation->gate_after.payload_even_sequence)) {
        return SafetyResultPayloadSeqlockCandidate_ClearPayloadAndReturn(
            out_payload,
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_SEQUENCE_INVALID);
    }
    if (!SafetyResultPayloadSeqlockCandidate_PayloadIsValid(
            &observation->payload_snapshot)) {
        return SafetyResultPayloadSeqlockCandidate_ClearPayloadAndReturn(
            out_payload,
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_PAYLOAD_INVALID);
    }
    if (!SafetyResultPayloadSeqlockCandidate_ContextIsValid(
            &observation->current_context) ||
        !SafetyResultPayloadSeqlockCandidate_ContextsMatch(
            &observation->gate_before.context,
            &observation->current_context) ||
        !SafetyResultPayloadSeqlockCandidate_ContextsMatch(
            &observation->payload_snapshot.metadata.context,
            &observation->current_context)) {
        return SafetyResultPayloadSeqlockCandidate_ClearPayloadAndReturn(
            out_payload,
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_CONTEXT_MISMATCH);
    }
    if ((observation->payload_snapshot.metadata.gate_epoch !=
         observation->gate_before.gate_epoch) ||
        (observation->payload_snapshot.metadata.valid_until_ms !=
         observation->gate_before.valid_until_ms)) {
        return SafetyResultPayloadSeqlockCandidate_ClearPayloadAndReturn(
            out_payload,
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_GATE_MISMATCH);
    }
    if ((observation->payload_snapshot.metadata.committed_at_ms >
         observation->now_ms) ||
        (observation->now_ms >=
         observation->payload_snapshot.metadata.valid_until_ms)) {
        return SafetyResultPayloadSeqlockCandidate_ClearPayloadAndReturn(
            out_payload,
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_DEADLINE_INVALID);
    }

    (void)memmove(
        out_payload,
        &observation->payload_snapshot,
        sizeof(*out_payload));
    return SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK;
}
