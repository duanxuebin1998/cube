/*
 * 模块职责：实现主机候选验证使用的安全结果可见性纯状态机。
 * 数据边界：组合既有配置、稳定状态和结果内容候选，只保存显式纯值及 CRC32C 封印。
 * 权限边界：本模块不访问产品运行态，不实现原子 CAS、内存屏障、正式 receipt 或 permit。
 */
#include "safety_result_gate_candidate.h"
#include "../../../Services/Safety/Internal/Core/safety_value_helpers_internal.h"

#include "Core/sensor_safe_crc32c.h"

#include <stddef.h>
#include <string.h>

/* SRGC 域和全部规范化状态字段组成固定 124 字节 CRC 输入。 */
#define SAFETY_RESULT_GATE_CANDIDATE_CRC_BYTE_COUNT 124UL

_Static_assert(sizeof(SafetyResultGateCandidateState) ==
                   SAFETY_RESULT_GATE_CANDIDATE_STATE_SIZE,
               "result gate candidate state schema layout changed");
_Static_assert(offsetof(SafetyResultGateCandidateState, schema_version) == 0UL,
               "result gate schema_version offset changed");
_Static_assert(offsetof(SafetyResultGateCandidateState, struct_size) == 4UL,
               "result gate struct_size offset changed");
_Static_assert(offsetof(SafetyResultGateCandidateState, state_crc32c) == 8UL,
               "result gate state_crc32c offset changed");
_Static_assert(offsetof(SafetyResultGateCandidateState,
                        state_crc32c_inverse) == 12UL,
               "result gate state_crc32c_inverse offset changed");
_Static_assert(offsetof(SafetyResultGateCandidateState, gate_state) == 16UL,
               "result gate gate_state offset changed");
_Static_assert(offsetof(SafetyResultGateCandidateState, gate_epoch) == 20UL,
               "result gate gate_epoch offset changed");
_Static_assert(offsetof(SafetyResultGateCandidateState,
                        boot_incarnation_id) == 24UL,
               "result gate boot_incarnation_id offset changed");
_Static_assert(offsetof(SafetyResultGateCandidateState,
                        safety_session_epoch_id) == 32UL,
               "result gate safety_session_epoch_id offset changed");
_Static_assert(offsetof(SafetyResultGateCandidateState, time_domain_id) == 40UL,
               "result gate time_domain_id offset changed");
_Static_assert(offsetof(SafetyResultGateCandidateState,
                        config_generation) == 44UL,
               "result gate config_generation offset changed");
_Static_assert(offsetof(SafetyResultGateCandidateState, config_crc32c) == 48UL,
               "result gate config_crc32c offset changed");
_Static_assert(offsetof(SafetyResultGateCandidateState,
                        last_sample_counter) == 52UL,
               "result gate last_sample_counter offset changed");
_Static_assert(offsetof(SafetyResultGateCandidateState,
                        last_payload_even_sequence) == 56UL,
               "result gate last payload sequence offset changed");
_Static_assert(offsetof(SafetyResultGateCandidateState,
                        active_content_crc32c) == 60UL,
               "result gate active content CRC offset changed");
_Static_assert(offsetof(SafetyResultGateCandidateState,
                        active_content_crc32c_inverse) == 64UL,
               "result gate active content inverse offset changed");
_Static_assert(offsetof(SafetyResultGateCandidateState, reserved_zero) == 68UL,
               "result gate reserved_zero offset changed");
_Static_assert(offsetof(SafetyResultGateCandidateState,
                        active_read_deadline_ms) == 72UL,
               "result gate active read deadline offset changed");
_Static_assert(offsetof(SafetyResultGateCandidateState,
                         active_committed_at_ms) == 80UL,
                "result gate active commit time offset changed");
_Static_assert(offsetof(SafetyResultGateCandidateState,
                         pending_source_input_content_crc32c) == 88UL,
               "result gate pending source input CRC offset changed");
_Static_assert(offsetof(SafetyResultGateCandidateState,
                         pending_source_input_content_crc32c_inverse) == 92UL,
               "result gate pending source input inverse offset changed");
_Static_assert(offsetof(SafetyResultGateCandidateState,
                         pending_sensor_sample_counter) == 96UL,
               "result gate pending sample counter offset changed");
_Static_assert(offsetof(SafetyResultGateCandidateState,
                         prepared_content_crc32c) == 100UL,
               "result gate prepared content CRC offset changed");
_Static_assert(offsetof(SafetyResultGateCandidateState,
                         prepared_content_crc32c_inverse) == 104UL,
               "result gate prepared content inverse offset changed");
_Static_assert(offsetof(SafetyResultGateCandidateState,
                         prepared_sensor_sample_counter) == 108UL,
               "result gate prepared sample counter offset changed");
_Static_assert(offsetof(SafetyResultGateCandidateState,
                         prepared_read_deadline_ms) == 112UL,
               "result gate prepared read deadline offset changed");
_Static_assert(offsetof(SafetyResultGateCandidateState,
                         prepared_at_ms) == 120UL,
                "result gate prepared time offset changed");

/*
 * 函数用途：按固定 SRGC 域和 schema 字段顺序计算候选状态 CRC32C。
 * 调用场景：状态提交和消费前完整性复核时调用。
 * 关键约束：不对 CRC 字段或结构填充字节计算，字段顺序和字节数必须与 schema 同步。
 */
static uint32_t SafetyResultGateCandidate_CalculateCrc(
    const SafetyResultGateCandidateState *state)
{
    uint8_t bytes[SAFETY_RESULT_GATE_CANDIDATE_CRC_BYTE_COUNT] = {0};
    size_t offset = 0U;

    bytes[offset] = (uint8_t)'S';
    offset++;
    bytes[offset] = (uint8_t)'R';
    offset++;
    bytes[offset] = (uint8_t)'G';
    offset++;
    bytes[offset] = (uint8_t)'C';
    offset++;
    SafetyValue_AppendU32Le(
        bytes, &offset, state->schema_version);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->struct_size);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->gate_state);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->gate_epoch);
    SafetyValue_AppendU64Le(
        bytes, &offset, state->boot_incarnation_id);
    SafetyValue_AppendU64Le(
        bytes, &offset, state->safety_session_epoch_id);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->time_domain_id);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->config_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->config_crc32c);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->last_sample_counter);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->last_payload_even_sequence);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->active_content_crc32c);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->active_content_crc32c_inverse);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->reserved_zero);
    SafetyValue_AppendU64Le(
        bytes, &offset, state->active_read_deadline_ms);
    SafetyValue_AppendU64Le(
        bytes, &offset, state->active_committed_at_ms);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->pending_source_input_content_crc32c);
    SafetyValue_AppendU32Le(
        bytes,
        &offset,
        state->pending_source_input_content_crc32c_inverse);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->pending_sensor_sample_counter);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->prepared_content_crc32c);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->prepared_content_crc32c_inverse);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->prepared_sensor_sample_counter);
    SafetyValue_AppendU64Le(
        bytes, &offset, state->prepared_read_deadline_ms);
    SafetyValue_AppendU64Le(
        bytes, &offset, state->prepared_at_ms);

    return SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
}

/*
 * 函数用途：按当前全部字段重新计算候选状态封印。
 * 调用场景：每个合法关闭、pending、updating 或 open 状态提交前调用。
 * 关键约束：调用前必须完成全部字段写入；本函数不发布对象或授予权限。
 */
static void SafetyResultGateCandidate_SealState(
    SafetyResultGateCandidateState *state)
{
    state->state_crc32c = SafetyResultGateCandidate_CalculateCrc(state);
    state->state_crc32c_inverse = ~state->state_crc32c;
}

/*
 * 函数用途：检查一段固定状态字节是否全部为零。
 * 调用场景：识别唯一合法的 BSS 初始 ZERO_CLOSED 状态时调用。
 * 关键约束：逐字节检查完整 128 字节，不接受部分初始化的零态变体。
 */
static bool SafetyResultGateCandidate_BytesAreZero(
    const SafetyResultGateCandidateState *state)
{
    const uint8_t *bytes = (const uint8_t *)state;
    size_t index;

    for (index = 0U; index < sizeof(*state); index++) {
        if (bytes[index] != 0U) {
            return false;
        }
    }
    return true;
}

/*
 * 函数用途：检查 32 位候选身份是否避开零值和全 1 非法值。
 * 调用场景：复核时域、配置、输入 generation、receipt 和样本号时调用。
 * 关键约束：只判断保留值，不证明该身份由正式 authority 签发。
 */
static bool SafetyResultGateCandidate_IsLiveU32(uint32_t value)
{
    return (value != 0U) && (value != UINT32_MAX);
}

/*
 * 函数用途：检查 64 位候选身份是否避开零值和全 1 非法值。
 * 调用场景：复核 boot incarnation 和 safety session 身份时调用。
 * 关键约束：只判断保留值，不查询持久化来源或运行态。
 */
static bool SafetyResultGateCandidate_IsLiveU64(uint64_t value)
{
    return (value != UINT64_C(0)) && (value != UINT64_MAX);
}

/*
 * 函数用途：检查 payload sequence 是否为可发布的普通非零偶数值。
 * 调用场景：首次打开、更新提交、状态复核和 reader 双读检查时调用。
 * 关键约束：拒绝零、奇数和终止保留区，不推导 writer 的原子性。
 */
static bool SafetyResultGateCandidate_IsNormalEvenSequence(uint32_t sequence)
{
    return (sequence != 0U) &&
           (sequence <=
            SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_MAX_NORMAL) &&
           ((sequence & 1UL) == 0U);
}

/*
 * 函数用途：检查结果门上下文纯值是否具备可比较的非保留身份。
 * 调用场景：建立关闭上下文、打开和 reader 校验前调用。
 * 关键约束：config CRC 可为任意 32 位计算结果；本函数不验证其来源。
 */
static bool SafetyResultGateCandidate_ContextIsValid(
    const SafetyResultGateCandidateContext *context)
{
    return SafetyResultGateCandidate_IsLiveU64(
               context->boot_incarnation_id) &&
           SafetyResultGateCandidate_IsLiveU64(
               context->safety_session_epoch_id) &&
           SafetyResultGateCandidate_IsLiveU32(context->time_domain_id) &&
           SafetyResultGateCandidate_IsLiveU32(context->config_generation);
}

/*
 * 函数用途：判断上下文全部业务字段是否为零。
 * 调用场景：允许无可信上下文的 TRIP_CLOSED，同时拒绝部分上下文。
 * 关键约束：不读取结构尾部填充字节。
 */
static bool SafetyResultGateCandidate_ContextIsZero(
    const SafetyResultGateCandidateContext *context)
{
    return (context->boot_incarnation_id == UINT64_C(0)) &&
           (context->safety_session_epoch_id == UINT64_C(0)) &&
           (context->time_domain_id == 0U) &&
           (context->config_generation == 0U) &&
           (context->config_crc32c == 0U);
}

/*
 * 函数用途：逐字段比较两个候选上下文。
 * 调用场景：判断 close 是否同上下文幂等，以及所有发布边沿是否仍绑定当前上下文。
 * 关键约束：不比较结构填充字节，不把相等值解释为 authority。
 */
static bool SafetyResultGateCandidate_ContextsMatch(
    const SafetyResultGateCandidateContext *left,
    const SafetyResultGateCandidateContext *right)
{
    return (left->boot_incarnation_id == right->boot_incarnation_id) &&
           (left->safety_session_epoch_id ==
            right->safety_session_epoch_id) &&
           (left->time_domain_id == right->time_domain_id) &&
           (left->config_generation == right->config_generation) &&
           (left->config_crc32c == right->config_crc32c);
}

/*
 * 函数用途：从候选状态提取上下文纯值。
 * 调用场景：状态字段复核、上下文比较和 reader 判断时调用。
 * 关键约束：只复制字段，不验证状态或签发新的身份。
 */
static void SafetyResultGateCandidate_GetContext(
    const SafetyResultGateCandidateState *state,
    SafetyResultGateCandidateContext *context)
{
    context->boot_incarnation_id = state->boot_incarnation_id;
    context->safety_session_epoch_id = state->safety_session_epoch_id;
    context->time_domain_id = state->time_domain_id;
    context->config_generation = state->config_generation;
    context->config_crc32c = state->config_crc32c;
}

/*
 * 函数用途：把上下文纯值写入候选状态。
 * 调用场景：建立新的 CONTEXT_CLOSED 状态时调用。
 * 关键约束：调用方必须先校验上下文；只复制字段，不延伸其权限含义。
 */
static void SafetyResultGateCandidate_SetContext(
    const SafetyResultGateCandidateContext *context,
    SafetyResultGateCandidateState *state)
{
    state->boot_incarnation_id = context->boot_incarnation_id;
    state->safety_session_epoch_id = context->safety_session_epoch_id;
    state->time_domain_id = context->time_domain_id;
    state->config_generation = context->config_generation;
    state->config_crc32c = context->config_crc32c;
}

/*
 * 函数用途：清除 active、pending 和 prepared 的全部可见性字段。
 * 调用场景：普通关闭、trip 和 terminal 转换时调用。
 * 关键约束：不改变历史样本号和 payload sequence；普通关闭调用方须先退休待处理样本。
 */
static void SafetyResultGateCandidate_ClearVisibility(
    SafetyResultGateCandidateState *state)
{
    state->active_content_crc32c = 0U;
    state->active_content_crc32c_inverse = 0U;
    state->active_read_deadline_ms = UINT64_C(0);
    state->active_committed_at_ms = UINT64_C(0);
    state->pending_source_input_content_crc32c = 0U;
    state->pending_source_input_content_crc32c_inverse = 0U;
    state->pending_sensor_sample_counter = 0U;
    state->prepared_content_crc32c = 0U;
    state->prepared_content_crc32c_inverse = 0U;
    state->prepared_sensor_sample_counter = 0U;
    state->prepared_read_deadline_ms = UINT64_C(0);
    state->prepared_at_ms = UINT64_C(0);
}

/*
 * 函数用途：清除 pending 和 prepared 的一次性更新字段。
 * 调用场景：首次打开和更新提交成功后调用。
 * 关键约束：不改变 active 内容绑定或历史 sequence。
 */
static void SafetyResultGateCandidate_ClearPendingAndPrepared(
    SafetyResultGateCandidateState *state)
{
    state->pending_source_input_content_crc32c = 0U;
    state->pending_source_input_content_crc32c_inverse = 0U;
    state->pending_sensor_sample_counter = 0U;
    state->prepared_content_crc32c = 0U;
    state->prepared_content_crc32c_inverse = 0U;
    state->prepared_sensor_sample_counter = 0U;
    state->prepared_read_deadline_ms = UINT64_C(0);
    state->prepared_at_ms = UINT64_C(0);
}

/*
 * 函数用途：判断全部可见性和更新字段是否已规范化清零。
 * 调用场景：复核 CONTEXT_CLOSED、TRIP_CLOSED 和 TERMINAL_CLOSED 时调用。
 * 关键约束：不包含历史样本和 sequence 字段。
 */
static bool SafetyResultGateCandidate_VisibilityIsZero(
    const SafetyResultGateCandidateState *state)
{
    return (state->active_content_crc32c == 0U) &&
           (state->active_content_crc32c_inverse == 0U) &&
           (state->active_read_deadline_ms == UINT64_C(0)) &&
           (state->active_committed_at_ms == UINT64_C(0)) &&
           (state->pending_source_input_content_crc32c == 0U) &&
           (state->pending_source_input_content_crc32c_inverse == 0U) &&
           (state->pending_sensor_sample_counter == 0U) &&
           (state->prepared_content_crc32c == 0U) &&
           (state->prepared_content_crc32c_inverse == 0U) &&
           (state->prepared_sensor_sample_counter == 0U) &&
           (state->prepared_read_deadline_ms == UINT64_C(0)) &&
           (state->prepared_at_ms == UINT64_C(0));
}

/*
 * 函数用途：复核历史样本号和 payload sequence 的保留值关系。
 * 调用场景：所有带 schema 的非终止状态字段检查时调用。
 * 关键约束：新上下文允许保留 sequence 并把样本号清零；反向组合不允许。
 */
static bool SafetyResultGateCandidate_HistoryIsValid(
    const SafetyResultGateCandidateState *state)
{
    if (state->last_payload_even_sequence == 0U) {
        return state->last_sample_counter == 0U;
    }
    if (!SafetyResultGateCandidate_IsNormalEvenSequence(
            state->last_payload_even_sequence)) {
        return false;
    }
    return (state->last_sample_counter == 0U) ||
           SafetyResultGateCandidate_IsLiveU32(
               state->last_sample_counter);
}

/*
 * 函数用途：复核 OPEN 来源的 active 内容字段组合。
 * 调用场景：检查 OPEN、INPUT_PENDING 和 UPDATING 状态时调用。
 * 关键约束：只验证封印对和半开期限；实际内容对象由发布或 reader 路径另行配对。
 */
static bool SafetyResultGateCandidate_ActiveFieldsAreValid(
    const SafetyResultGateCandidateState *state)
{
    return SafetyResultGateCandidate_IsLiveU32(
               state->last_sample_counter) &&
           SafetyResultGateCandidate_IsNormalEvenSequence(
               state->last_payload_even_sequence) &&
           (state->active_content_crc32c_inverse ==
            (~state->active_content_crc32c)) &&
           (state->active_read_deadline_ms != UINT64_C(0)) &&
           (state->active_read_deadline_ms != UINT64_MAX) &&
           (state->active_committed_at_ms <
            state->active_read_deadline_ms);
}

/*
 * 函数用途：复核 INPUT_PENDING 保存的完整输入内容身份。
 * 调用场景：检查 INPUT_PENDING 和 UPDATING 状态时调用。
 * 关键约束：新样本必须严格大于当前已发布样本，拒绝回绕和保留值。
 */
static bool SafetyResultGateCandidate_PendingFieldsAreValid(
    const SafetyResultGateCandidateState *state)
{
    return (state->pending_source_input_content_crc32c_inverse ==
            (~state->pending_source_input_content_crc32c)) &&
           SafetyResultGateCandidate_IsLiveU32(
               state->pending_sensor_sample_counter) &&
           (state->pending_sensor_sample_counter >
            state->last_sample_counter);
}

/*
 * 函数用途：复核 UPDATING 保存的待提交内容绑定。
 * 调用场景：检查 UPDATING 状态和 Commit 前置条件时调用。
 * 关键约束：待提交样本必须与 pending 样本相同，期限使用半开消费语义。
 */
static bool SafetyResultGateCandidate_PreparedFieldsAreValid(
    const SafetyResultGateCandidateState *state)
{
    return (state->prepared_content_crc32c_inverse ==
            (~state->prepared_content_crc32c)) &&
           (state->prepared_sensor_sample_counter ==
            state->pending_sensor_sample_counter) &&
           SafetyResultGateCandidate_IsLiveU32(
               state->prepared_sensor_sample_counter) &&
           (state->prepared_read_deadline_ms != UINT64_C(0)) &&
           (state->prepared_read_deadline_ms != UINT64_MAX) &&
           (state->prepared_at_ms >= state->active_committed_at_ms) &&
           (state->prepared_at_ms < state->prepared_read_deadline_ms);
}

/*
 * 函数用途：检查 pending 字段是否全部为零。
 * 调用场景：复核 OPEN 和仅准备前的状态组合时调用。
 * 关键约束：逐字段判断，不依赖结构布局或填充字节。
 */
static bool SafetyResultGateCandidate_PendingIsZero(
    const SafetyResultGateCandidateState *state)
{
    return (state->pending_source_input_content_crc32c == 0U) &&
           (state->pending_source_input_content_crc32c_inverse == 0U) &&
           (state->pending_sensor_sample_counter == 0U);
}

/*
 * 函数用途：检查 prepared 字段是否全部为零。
 * 调用场景：复核 OPEN 和 INPUT_PENDING 状态组合时调用。
 * 关键约束：逐字段判断，不把零值解释为有效内容封印。
 */
static bool SafetyResultGateCandidate_PreparedIsZero(
    const SafetyResultGateCandidateState *state)
{
    return (state->prepared_content_crc32c == 0U) &&
           (state->prepared_content_crc32c_inverse == 0U) &&
           (state->prepared_sensor_sample_counter == 0U) &&
           (state->prepared_read_deadline_ms == UINT64_C(0)) &&
           (state->prepared_at_ms == UINT64_C(0));
}

/*
 * 函数用途：复核 schema 状态除 CRC 外的全部可解释字段关系。
 * 调用场景：完整 CRC 复核前先拒绝非法状态组合。
 * 关键约束：ZERO_CLOSED 由独立全零路径处理，本函数只处理 schema 2 非零状态。
 */
static bool SafetyResultGateCandidate_FieldsAreValid(
    const SafetyResultGateCandidateState *state)
{
    SafetyResultGateCandidateContext context;

    if ((state->schema_version !=
         SAFETY_RESULT_GATE_CANDIDATE_SCHEMA_VERSION) ||
        (state->struct_size != SAFETY_RESULT_GATE_CANDIDATE_STATE_SIZE) ||
        (state->reserved_zero != 0U)) {
        return false;
    }

    SafetyResultGateCandidate_GetContext(state, &context);
    if (state->gate_state ==
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TERMINAL_CLOSED) {
        return (state->gate_epoch ==
                SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_TERMINAL) &&
               SafetyResultGateCandidate_ContextIsZero(&context) &&
               (state->last_sample_counter == 0U) &&
               (state->last_payload_even_sequence ==
                SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_TERMINAL_EVEN) &&
               SafetyResultGateCandidate_VisibilityIsZero(state);
    }

    if ((state->gate_epoch == 0U) ||
        (state->gate_epoch >
         SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_MAX_NORMAL) ||
        (!SafetyResultGateCandidate_HistoryIsValid(state))) {
        return false;
    }

    if (state->gate_state ==
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_CONTEXT_CLOSED) {
        return SafetyResultGateCandidate_ContextIsValid(&context) &&
               SafetyResultGateCandidate_VisibilityIsZero(state);
    }
    if (state->gate_state ==
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TRIP_CLOSED) {
        if ((!SafetyResultGateCandidate_ContextIsZero(&context)) &&
            (!SafetyResultGateCandidate_ContextIsValid(&context))) {
            return false;
        }
        if (SafetyResultGateCandidate_ContextIsZero(&context) &&
            ((state->last_sample_counter != 0U) ||
             (state->last_payload_even_sequence != 0U))) {
            return false;
        }
        return SafetyResultGateCandidate_VisibilityIsZero(state);
    }
    if (state->gate_state ==
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_INPUT_PENDING) {
        return SafetyResultGateCandidate_ContextIsValid(&context) &&
               SafetyResultGateCandidate_ActiveFieldsAreValid(state) &&
               SafetyResultGateCandidate_PendingFieldsAreValid(state) &&
               SafetyResultGateCandidate_PreparedIsZero(state);
    }
    if (state->gate_state ==
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_UPDATING) {
        return SafetyResultGateCandidate_ContextIsValid(&context) &&
               SafetyResultGateCandidate_ActiveFieldsAreValid(state) &&
               SafetyResultGateCandidate_PendingFieldsAreValid(state) &&
               SafetyResultGateCandidate_PreparedFieldsAreValid(state);
    }
    if (state->gate_state ==
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN) {
        return SafetyResultGateCandidate_ContextIsValid(&context) &&
               SafetyResultGateCandidate_ActiveFieldsAreValid(state) &&
               SafetyResultGateCandidate_PendingIsZero(state) &&
               SafetyResultGateCandidate_PreparedIsZero(state);
    }
    return false;
}

/*
 * 函数用途：构造唯一规范化的 TERMINAL_CLOSED 状态。
 * 调用场景：状态损坏或 gate/payload 计数进入终止保留区时调用。
 * 关键约束：丢弃所有上下文和内容绑定；终止态不能被状态转换接口解除。
 */
static void SafetyResultGateCandidate_MakeTerminal(
    SafetyResultGateCandidateState *state)
{
    (void)memset(state, 0, sizeof(*state));
    state->schema_version = SAFETY_RESULT_GATE_CANDIDATE_SCHEMA_VERSION;
    state->struct_size = SAFETY_RESULT_GATE_CANDIDATE_STATE_SIZE;
    state->gate_state =
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TERMINAL_CLOSED;
    state->gate_epoch = SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_TERMINAL;
    state->last_payload_even_sequence =
        SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_TERMINAL_EVEN;
    SafetyResultGateCandidate_SealState(state);
}

/*
 * 函数用途：把输出规范化为不可恢复的 TERMINAL_CLOSED 并返回对应结果。
 * 调用场景：gate epoch 或 payload sequence 已无下一普通可发布值时调用。
 * 关键约束：终止态丢弃上下文和历史，不能生成后续开放能力。
 */
static SafetyResultGateCandidateResult
SafetyResultGateCandidate_Terminate(
    SafetyResultGateCandidateState *next_state)
{
    SafetyResultGateCandidate_MakeTerminal(next_state);
    return SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED;
}

/*
 * 函数用途：从有效非终止状态单调进入 TRIP_CLOSED，必要时转 TERMINAL。
 * 调用场景：异步 trip 和任一普通语义失败的统一失败关闭出口。
 * 关键约束：保留可信上下文与历史计数，清除全部可见性字段；不生成可重开能力。
 */
static SafetyResultGateCandidateResult
SafetyResultGateCandidate_TransitionToTrip(
    const SafetyResultGateCandidateState *current_state,
    SafetyResultGateCandidateState *next_state)
{
    SafetyResultGateCandidateState candidate;

    if (current_state->gate_state ==
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TERMINAL_CLOSED) {
        (void)memcpy(next_state, current_state, sizeof(*next_state));
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED;
    }
    if (current_state->gate_state ==
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TRIP_CLOSED) {
        (void)memcpy(next_state, current_state, sizeof(*next_state));
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED;
    }
    if (current_state->gate_epoch >=
        SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_MAX_NORMAL) {
        SafetyResultGateCandidate_MakeTerminal(next_state);
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED;
    }

    candidate = *current_state;
    if (current_state->gate_state ==
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_ZERO_CLOSED) {
        candidate.schema_version =
            SAFETY_RESULT_GATE_CANDIDATE_SCHEMA_VERSION;
        candidate.struct_size = SAFETY_RESULT_GATE_CANDIDATE_STATE_SIZE;
    }
    candidate.gate_state =
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TRIP_CLOSED;
    candidate.gate_epoch = current_state->gate_epoch + 1U;
    candidate.reserved_zero = 0U;
    SafetyResultGateCandidate_ClearVisibility(&candidate);
    SafetyResultGateCandidate_SealState(&candidate);
    (void)memcpy(next_state, &candidate, sizeof(*next_state));
    return SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED;
}

/*
 * 函数用途：在普通语义拒绝时转入 trip，并保留原始拒绝原因。
 * 调用场景：上下文、配对、序号、期限或状态边沿检查失败时调用。
 * 关键约束：计数耗尽优先返回 TERMINAL；其它情况 next 已关闭而返回具体原因。
 */
static SafetyResultGateCandidateResult
SafetyResultGateCandidate_RejectAndTrip(
    const SafetyResultGateCandidateState *current_state,
    SafetyResultGateCandidateState *next_state,
    SafetyResultGateCandidateResult rejection)
{
    SafetyResultGateCandidateResult close_result =
        SafetyResultGateCandidate_TransitionToTrip(
            current_state,
            next_state);

    if (close_result ==
        SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED) {
        return close_result;
    }
    return rejection;
}

/*
 * 函数用途：复核配置、稳定状态和内容是否绑定当前结果门上下文。
 * 调用场景：首次打开和 pending 更新准备时调用。
 * 关键约束：复用既有稳定内容配对检查，不把候选纯值提升为正式 receipt。
 */
static bool SafetyResultGateCandidate_StableContentMatchesContext(
    const SafetyConfigSnapshot *config_snapshot,
    const SafetyStableResultCandidateState *stable_state,
    const SafetyResultContent *content,
    const SafetyResultGateCandidateContext *context)
{
    return SafetyStableResultCandidate_ContentMatchesState(
               config_snapshot,
               stable_state,
               content) &&
           (stable_state->boot_incarnation_id ==
            context->boot_incarnation_id) &&
           (stable_state->safety_session_epoch_id ==
            context->safety_session_epoch_id) &&
           (stable_state->time_domain_id == context->time_domain_id) &&
           (stable_state->config_generation ==
            context->config_generation) &&
           (stable_state->config_crc32c == context->config_crc32c) &&
           (content->source_input.boot_incarnation_id ==
            context->boot_incarnation_id) &&
           (content->source_input.safety_session_epoch_id ==
            context->safety_session_epoch_id) &&
           (content->source_input.time_domain_id ==
            context->time_domain_id) &&
           (content->source_input.config_generation ==
            context->config_generation) &&
           (content->source_input.config_crc32c ==
            context->config_crc32c);
}

/*
 * 函数用途：检查准备或提交时刻、结果读取期限和稳定链期限的半开关系。
 * 调用场景：CompareAndOpen 和 BeginPendingPayloadUpdate 复核候选时间纯值时调用。
 * 关键约束：读取期限不得晚于稳定消费期限或适用的 post-stop 期限。
 */
static bool SafetyResultGateCandidate_DeadlinesAreValid(
    const SafetyStableResultCandidateState *stable_state,
    const SafetyResultContent *content,
    uint64_t action_now_ms,
    uint64_t read_deadline_ms)
{
    if ((read_deadline_ms == UINT64_C(0)) ||
        (read_deadline_ms == UINT64_MAX) ||
        (action_now_ms < content->source_input.assembled_at_ms) ||
        (action_now_ms >= read_deadline_ms) ||
        (action_now_ms >= stable_state->consume_deadline_ms) ||
        (read_deadline_ms > stable_state->consume_deadline_ms)) {
        return false;
    }
    if ((stable_state->post_stop_required != 0U) &&
        ((action_now_ms >= stable_state->post_stop_input_deadline_ms) ||
         (read_deadline_ms >
          stable_state->post_stop_input_deadline_ms))) {
        return false;
    }
    return true;
}

/*
 * 函数用途：判断候选输入身份是否只含可用的非保留值。
 * 调用场景：OPEN 宣告新输入前调用。
 * 关键约束：上下文和三个输入字段都必须独立有效，不比较当前状态。
 */
static bool SafetyResultGateCandidate_InputIdentityIsValid(
    const SafetyResultGateCandidateInputIdentity *identity)
{
    return SafetyResultGateCandidate_ContextIsValid(&identity->context) &&
           (identity->source_input_content_crc32c_inverse ==
            (~identity->source_input_content_crc32c)) &&
           SafetyResultGateCandidate_IsLiveU32(
               identity->sensor_sample_counter);
}

/*
 * 函数用途：初始化静态零值关闭态。
 * 调用场景：主机候选验证建立本次 boot 的初始纯状态时调用。
 * 关键约束：零态不带 schema 封印，只有 CloseForContext 可建立可重开的非零 epoch。
 */
SafetyResultGateCandidateResult SafetyResultGateCandidate_Init(
    SafetyResultGateCandidateState *out_state)
{
    if (out_state == NULL) {
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    (void)memset(out_state, 0, sizeof(*out_state));
    return SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK;
}

/*
 * 函数用途：复核零态或 schema 2 候选状态的字段关系和 CRC32C 封印。
 * 调用场景：每个状态边沿前后以及主机故障注入后调用。
 * 关键约束：复制后复核，避免调用方在检查过程中修改同一对象造成自相矛盾读取。
 */
bool SafetyResultGateCandidate_IsValid(
    const SafetyResultGateCandidateState *state)
{
    SafetyResultGateCandidateState state_copy;

    if (state == NULL) {
        return false;
    }
    (void)memcpy(&state_copy, state, sizeof(state_copy));
    if (SafetyResultGateCandidate_BytesAreZero(&state_copy)) {
        return true;
    }
    if ((!SafetyResultGateCandidate_FieldsAreValid(&state_copy)) ||
        (state_copy.state_crc32c_inverse !=
         (~state_copy.state_crc32c))) {
        return false;
    }
    return state_copy.state_crc32c ==
           SafetyResultGateCandidate_CalculateCrc(&state_copy);
}

/*
 * 函数用途：为可信上下文关闭结果门，并在需要时推进 gate epoch。
 * 调用场景：进入、停止、退出或同一上下文重复关闭时调用。
 * 关键约束：同一上下文先把 pending/prepared 样本折入历史下界；支持输入输出同址。
 */
SafetyResultGateCandidateResult SafetyResultGateCandidate_CloseForContext(
    const SafetyResultGateCandidateState *current_state,
    const SafetyResultGateCandidateContext *context,
    SafetyResultGateCandidateState *next_state)
{
    SafetyResultGateCandidateState current_copy;
    SafetyResultGateCandidateState candidate;
    SafetyResultGateCandidateContext context_copy;
    SafetyResultGateCandidateContext previous_context;
    bool same_context = false;

    if (next_state == NULL) {
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (current_state == NULL) {
        (void)memset(next_state, 0, sizeof(*next_state));
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    (void)memcpy(&current_copy, current_state, sizeof(current_copy));
    if (!SafetyResultGateCandidate_IsValid(&current_copy)) {
        SafetyResultGateCandidate_MakeTerminal(next_state);
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_STATE_INVALID;
    }
    if (current_copy.gate_state ==
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TERMINAL_CLOSED) {
        (void)memcpy(next_state, &current_copy, sizeof(*next_state));
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED;
    }
    if (current_copy.gate_state ==
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TRIP_CLOSED) {
        (void)memcpy(next_state, &current_copy, sizeof(*next_state));
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED;
    }
    if (context == NULL) {
        return SafetyResultGateCandidate_RejectAndTrip(
            &current_copy,
            next_state,
            SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    }
    (void)memcpy(&context_copy, context, sizeof(context_copy));
    if (!SafetyResultGateCandidate_ContextIsValid(&context_copy)) {
        return SafetyResultGateCandidate_RejectAndTrip(
            &current_copy,
            next_state,
            SAFETY_RESULT_GATE_CANDIDATE_RESULT_CONTEXT_INVALID);
    }

    if (current_copy.gate_state !=
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_ZERO_CLOSED) {
        SafetyResultGateCandidate_GetContext(
            &current_copy,
            &previous_context);
        same_context = SafetyResultGateCandidate_ContextsMatch(
            &previous_context,
            &context_copy);
    }
    if ((current_copy.gate_state ==
         (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_CONTEXT_CLOSED) &&
        same_context) {
        (void)memcpy(next_state, &current_copy, sizeof(*next_state));
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK;
    }
    if (current_copy.gate_epoch >=
        SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_MAX_NORMAL) {
        SafetyResultGateCandidate_MakeTerminal(next_state);
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED;
    }

    candidate = current_copy;
    if (current_copy.gate_state ==
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_ZERO_CLOSED) {
        candidate.schema_version =
            SAFETY_RESULT_GATE_CANDIDATE_SCHEMA_VERSION;
        candidate.struct_size = SAFETY_RESULT_GATE_CANDIDATE_STATE_SIZE;
    }
    candidate.gate_state =
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_CONTEXT_CLOSED;
    candidate.gate_epoch = current_copy.gate_epoch + 1U;
    candidate.reserved_zero = 0U;
    SafetyResultGateCandidate_SetContext(&context_copy, &candidate);
    if (same_context) {
        if (current_copy.pending_sensor_sample_counter >
            candidate.last_sample_counter) {
            candidate.last_sample_counter =
                current_copy.pending_sensor_sample_counter;
        }
        if (current_copy.prepared_sensor_sample_counter >
            candidate.last_sample_counter) {
            candidate.last_sample_counter =
                current_copy.prepared_sensor_sample_counter;
        }
    } else {
        candidate.last_sample_counter = 0U;
    }
    SafetyResultGateCandidate_ClearVisibility(&candidate);
    SafetyResultGateCandidate_SealState(&candidate);
    (void)memcpy(next_state, &candidate, sizeof(*next_state));
    return SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK;
}

/*
 * 函数用途：无条件撤销可见性并进入不可重开的 trip 关闭态。
 * 调用场景：主机模型注入异步 trip、未知上下文故障或中间态失败时调用。
 * 关键约束：状态损坏直接规范化为 TERMINAL；有效状态按单调 epoch 关闭。
 */
SafetyResultGateCandidateResult SafetyResultGateCandidate_CloseFromTrip(
    const SafetyResultGateCandidateState *current_state,
    SafetyResultGateCandidateState *next_state)
{
    SafetyResultGateCandidateState current_copy;

    if (next_state == NULL) {
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (current_state == NULL) {
        (void)memset(next_state, 0, sizeof(*next_state));
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    (void)memcpy(&current_copy, current_state, sizeof(current_copy));
    if (!SafetyResultGateCandidate_IsValid(&current_copy)) {
        SafetyResultGateCandidate_MakeTerminal(next_state);
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_STATE_INVALID;
    }
    return SafetyResultGateCandidate_TransitionToTrip(
        &current_copy,
        next_state);
}

/*
 * 函数用途：从可信 CONTEXT_CLOSED 首次绑定稳定内容并打开结果门。
 * 调用场景：第 N 个稳定样本完成 payload 偶数提交后调用。
 * 关键约束：任一语义拒绝都先关闭为 TRIP；输入先复制以支持状态原地更新。
 */
SafetyResultGateCandidateResult SafetyResultGateCandidate_CompareAndOpen(
    const SafetyResultGateCandidateState *current_state,
    const SafetyResultGateCandidateContext *current_context,
    uint32_t expected_closed_epoch,
    const SafetyConfigSnapshot *config_snapshot,
    const SafetyStableResultCandidateState *stable_state,
    const SafetyResultContent *content,
    uint32_t payload_even_sequence,
    uint64_t commit_now_ms,
    uint64_t read_deadline_ms,
    SafetyResultGateCandidateState *next_state)
{
    SafetyResultGateCandidateState current_copy;
    SafetyResultGateCandidateState candidate;
    SafetyResultGateCandidateContext context_copy;
    SafetyResultGateCandidateContext state_context;
    SafetyConfigSnapshot config_copy;
    SafetyStableResultCandidateState stable_copy;
    SafetyResultContent content_copy;

    if (next_state == NULL) {
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (current_state == NULL) {
        (void)memset(next_state, 0, sizeof(*next_state));
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    (void)memcpy(&current_copy, current_state, sizeof(current_copy));
    if (!SafetyResultGateCandidate_IsValid(&current_copy)) {
        SafetyResultGateCandidate_MakeTerminal(next_state);
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_STATE_INVALID;
    }
    if (current_copy.gate_state ==
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TERMINAL_CLOSED) {
        (void)memcpy(next_state, &current_copy, sizeof(*next_state));
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED;
    }
    if (current_copy.gate_state ==
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TRIP_CLOSED) {
        (void)memcpy(next_state, &current_copy, sizeof(*next_state));
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED;
    }
    if ((current_context == NULL) || (config_snapshot == NULL) ||
        (stable_state == NULL) || (content == NULL)) {
        return SafetyResultGateCandidate_RejectAndTrip(
            &current_copy,
            next_state,
            SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    }
    (void)memcpy(&context_copy, current_context, sizeof(context_copy));
    (void)memcpy(&config_copy, config_snapshot, sizeof(config_copy));
    (void)memcpy(&stable_copy, stable_state, sizeof(stable_copy));
    (void)memcpy(&content_copy, content, sizeof(content_copy));

    if (current_copy.gate_state !=
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_CONTEXT_CLOSED) {
        return SafetyResultGateCandidate_RejectAndTrip(
            &current_copy,
            next_state,
            SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRANSITION_INVALID);
    }
    if (expected_closed_epoch != current_copy.gate_epoch) {
        return SafetyResultGateCandidate_RejectAndTrip(
            &current_copy,
            next_state,
            SAFETY_RESULT_GATE_CANDIDATE_RESULT_EPOCH_MISMATCH);
    }
    SafetyResultGateCandidate_GetContext(&current_copy, &state_context);
    if (!SafetyResultGateCandidate_ContextIsValid(&context_copy)) {
        return SafetyResultGateCandidate_RejectAndTrip(
            &current_copy,
            next_state,
            SAFETY_RESULT_GATE_CANDIDATE_RESULT_CONTEXT_INVALID);
    }
    if (!SafetyResultGateCandidate_ContextsMatch(
            &state_context,
            &context_copy)) {
        return SafetyResultGateCandidate_RejectAndTrip(
            &current_copy,
            next_state,
            SAFETY_RESULT_GATE_CANDIDATE_RESULT_CONTEXT_MISMATCH);
    }
    if ((!SafetyConfigSnapshot_IsValid(&config_copy)) ||
        (config_copy.config_crc32c != context_copy.config_crc32c)) {
        return SafetyResultGateCandidate_RejectAndTrip(
            &current_copy,
            next_state,
            SAFETY_RESULT_GATE_CANDIDATE_RESULT_CONFIG_INVALID);
    }
    if (!SafetyResultGateCandidate_StableContentMatchesContext(
            &config_copy,
            &stable_copy,
            &content_copy,
            &context_copy)) {
        return SafetyResultGateCandidate_RejectAndTrip(
            &current_copy,
            next_state,
            SAFETY_RESULT_GATE_CANDIDATE_RESULT_STABLE_CONTENT_MISMATCH);
    }
    if ((stable_copy.closed_gate_epoch != current_copy.gate_epoch) ||
        (content_copy.closed_gate_epoch != current_copy.gate_epoch)) {
        return SafetyResultGateCandidate_RejectAndTrip(
            &current_copy,
            next_state,
            SAFETY_RESULT_GATE_CANDIDATE_RESULT_EPOCH_MISMATCH);
    }
    if ((!SafetyResultGateCandidate_IsLiveU32(
             content_copy.source_input.sensor_sample_counter)) ||
        ((current_copy.last_sample_counter != 0U) &&
         (content_copy.source_input.sensor_sample_counter <=
          current_copy.last_sample_counter))) {
        return SafetyResultGateCandidate_RejectAndTrip(
            &current_copy,
            next_state,
            SAFETY_RESULT_GATE_CANDIDATE_RESULT_INPUT_IDENTITY_MISMATCH);
    }
    if (current_copy.last_payload_even_sequence ==
        SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_MAX_NORMAL) {
        return SafetyResultGateCandidate_Terminate(next_state);
    }
    if ((!SafetyResultGateCandidate_IsNormalEvenSequence(
             payload_even_sequence)) ||
        (payload_even_sequence <=
         current_copy.last_payload_even_sequence)) {
        return SafetyResultGateCandidate_RejectAndTrip(
            &current_copy,
            next_state,
            SAFETY_RESULT_GATE_CANDIDATE_RESULT_SEQUENCE_INVALID);
    }
    if (!SafetyResultGateCandidate_DeadlinesAreValid(
            &stable_copy,
            &content_copy,
            commit_now_ms,
            read_deadline_ms)) {
        return SafetyResultGateCandidate_RejectAndTrip(
            &current_copy,
            next_state,
            SAFETY_RESULT_GATE_CANDIDATE_RESULT_DEADLINE_INVALID);
    }

    candidate = current_copy;
    candidate.gate_state =
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN;
    candidate.last_sample_counter =
        content_copy.source_input.sensor_sample_counter;
    candidate.last_payload_even_sequence = payload_even_sequence;
    candidate.active_content_crc32c = content_copy.content_crc32c;
    candidate.active_content_crc32c_inverse =
        content_copy.content_crc32c_inverse;
    candidate.active_read_deadline_ms = read_deadline_ms;
    candidate.active_committed_at_ms = commit_now_ms;
    SafetyResultGateCandidate_ClearPendingAndPrepared(&candidate);
    SafetyResultGateCandidate_SealState(&candidate);
    (void)memcpy(next_state, &candidate, sizeof(*next_state));
    return SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK;
}

/*
 * 函数用途：在发布新输入身份时先把 OPEN 变为 reader 不可接受的 INPUT_PENDING。
 * 调用场景：TRACK 中每个通过协议检查的新运行帧到达时调用。
 * 关键约束：记录下一完整输入内容身份，不改写 active 内容；任何错误都失败关闭。
 */
SafetyResultGateCandidateResult SafetyResultGateCandidate_AnnounceInputPending(
    const SafetyResultGateCandidateState *current_state,
    const SafetyResultGateCandidateInputIdentity *input_identity,
    SafetyResultGateCandidateState *next_state)
{
    SafetyResultGateCandidateState current_copy;
    SafetyResultGateCandidateState candidate;
    SafetyResultGateCandidateInputIdentity identity_copy;
    SafetyResultGateCandidateContext state_context;

    if (next_state == NULL) {
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (current_state == NULL) {
        (void)memset(next_state, 0, sizeof(*next_state));
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    (void)memcpy(&current_copy, current_state, sizeof(current_copy));
    if (!SafetyResultGateCandidate_IsValid(&current_copy)) {
        SafetyResultGateCandidate_MakeTerminal(next_state);
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_STATE_INVALID;
    }
    if (current_copy.gate_state ==
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TERMINAL_CLOSED) {
        (void)memcpy(next_state, &current_copy, sizeof(*next_state));
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED;
    }
    if (current_copy.gate_state ==
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TRIP_CLOSED) {
        (void)memcpy(next_state, &current_copy, sizeof(*next_state));
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED;
    }
    if (input_identity == NULL) {
        return SafetyResultGateCandidate_RejectAndTrip(
            &current_copy,
            next_state,
            SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    }
    (void)memcpy(&identity_copy, input_identity, sizeof(identity_copy));
    if (current_copy.gate_state !=
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN) {
        return SafetyResultGateCandidate_RejectAndTrip(
            &current_copy,
            next_state,
            SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRANSITION_INVALID);
    }
    if (current_copy.last_payload_even_sequence ==
        SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_MAX_NORMAL) {
        return SafetyResultGateCandidate_Terminate(next_state);
    }
    if (!SafetyResultGateCandidate_InputIdentityIsValid(&identity_copy)) {
        return SafetyResultGateCandidate_RejectAndTrip(
            &current_copy,
            next_state,
            SAFETY_RESULT_GATE_CANDIDATE_RESULT_INPUT_IDENTITY_INVALID);
    }
    SafetyResultGateCandidate_GetContext(&current_copy, &state_context);
    if (!SafetyResultGateCandidate_ContextsMatch(
            &state_context,
            &identity_copy.context)) {
        return SafetyResultGateCandidate_RejectAndTrip(
            &current_copy,
            next_state,
            SAFETY_RESULT_GATE_CANDIDATE_RESULT_CONTEXT_MISMATCH);
    }
    if (identity_copy.sensor_sample_counter <=
        current_copy.last_sample_counter) {
        return SafetyResultGateCandidate_RejectAndTrip(
            &current_copy,
            next_state,
            SAFETY_RESULT_GATE_CANDIDATE_RESULT_INPUT_IDENTITY_MISMATCH);
    }

    candidate = current_copy;
    candidate.gate_state =
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_INPUT_PENDING;
    candidate.pending_source_input_content_crc32c =
        identity_copy.source_input_content_crc32c;
    candidate.pending_source_input_content_crc32c_inverse =
        identity_copy.source_input_content_crc32c_inverse;
    candidate.pending_sensor_sample_counter =
        identity_copy.sensor_sample_counter;
    candidate.prepared_content_crc32c = 0U;
    candidate.prepared_content_crc32c_inverse = 0U;
    candidate.prepared_sensor_sample_counter = 0U;
    candidate.prepared_read_deadline_ms = UINT64_C(0);
    SafetyResultGateCandidate_SealState(&candidate);
    (void)memcpy(next_state, &candidate, sizeof(*next_state));
    return SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK;
}

/*
 * 函数用途：把同一 pending 输入的稳定内容准备为不可读的 UPDATING 状态。
 * 调用场景：TRACK 样本达到稳定条件、S0 尚未提交新 payload 时调用。
 * 关键约束：pending 完整输入 CRC 对和 sample 与内容必须精确相同；任一错误都失败关闭。
 */
SafetyResultGateCandidateResult
SafetyResultGateCandidate_BeginPendingPayloadUpdate(
    const SafetyResultGateCandidateState *current_state,
    const SafetyConfigSnapshot *config_snapshot,
    const SafetyStableResultCandidateState *stable_state,
    const SafetyResultContent *content,
    uint64_t prepare_now_ms,
    uint64_t read_deadline_ms,
    SafetyResultGateCandidateState *next_state)
{
    SafetyResultGateCandidateState current_copy;
    SafetyResultGateCandidateState candidate;
    SafetyResultGateCandidateContext state_context;
    SafetyConfigSnapshot config_copy;
    SafetyStableResultCandidateState stable_copy;
    SafetyResultContent content_copy;

    if (next_state == NULL) {
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (current_state == NULL) {
        (void)memset(next_state, 0, sizeof(*next_state));
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    (void)memcpy(&current_copy, current_state, sizeof(current_copy));
    if (!SafetyResultGateCandidate_IsValid(&current_copy)) {
        SafetyResultGateCandidate_MakeTerminal(next_state);
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_STATE_INVALID;
    }
    if (current_copy.gate_state ==
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TERMINAL_CLOSED) {
        (void)memcpy(next_state, &current_copy, sizeof(*next_state));
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED;
    }
    if (current_copy.gate_state ==
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TRIP_CLOSED) {
        (void)memcpy(next_state, &current_copy, sizeof(*next_state));
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED;
    }
    if ((config_snapshot == NULL) || (stable_state == NULL) ||
        (content == NULL)) {
        return SafetyResultGateCandidate_RejectAndTrip(
            &current_copy,
            next_state,
            SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    }
    (void)memcpy(&config_copy, config_snapshot, sizeof(config_copy));
    (void)memcpy(&stable_copy, stable_state, sizeof(stable_copy));
    (void)memcpy(&content_copy, content, sizeof(content_copy));

    if (current_copy.gate_state !=
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_INPUT_PENDING) {
        return SafetyResultGateCandidate_RejectAndTrip(
            &current_copy,
            next_state,
            SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRANSITION_INVALID);
    }
    if (current_copy.last_payload_even_sequence ==
        SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_MAX_NORMAL) {
        return SafetyResultGateCandidate_Terminate(next_state);
    }
    SafetyResultGateCandidate_GetContext(&current_copy, &state_context);
    if ((!SafetyConfigSnapshot_IsValid(&config_copy)) ||
        (config_copy.config_crc32c != state_context.config_crc32c)) {
        return SafetyResultGateCandidate_RejectAndTrip(
            &current_copy,
            next_state,
            SAFETY_RESULT_GATE_CANDIDATE_RESULT_CONFIG_INVALID);
    }
    if (!SafetyResultGateCandidate_StableContentMatchesContext(
            &config_copy,
            &stable_copy,
            &content_copy,
            &state_context)) {
        return SafetyResultGateCandidate_RejectAndTrip(
            &current_copy,
            next_state,
            SAFETY_RESULT_GATE_CANDIDATE_RESULT_STABLE_CONTENT_MISMATCH);
    }
    if ((stable_copy.closed_gate_epoch != current_copy.gate_epoch) ||
        (content_copy.closed_gate_epoch != current_copy.gate_epoch)) {
        return SafetyResultGateCandidate_RejectAndTrip(
            &current_copy,
            next_state,
            SAFETY_RESULT_GATE_CANDIDATE_RESULT_EPOCH_MISMATCH);
    }
    if ((content_copy.source_input.content_crc32c !=
         current_copy.pending_source_input_content_crc32c) ||
        (content_copy.source_input.content_crc32c_inverse !=
         current_copy.pending_source_input_content_crc32c_inverse) ||
        (content_copy.source_input.sensor_sample_counter !=
         current_copy.pending_sensor_sample_counter)) {
        return SafetyResultGateCandidate_RejectAndTrip(
            &current_copy,
            next_state,
            SAFETY_RESULT_GATE_CANDIDATE_RESULT_INPUT_IDENTITY_MISMATCH);
    }
    if ((prepare_now_ms < current_copy.active_committed_at_ms) ||
        (!SafetyResultGateCandidate_DeadlinesAreValid(
            &stable_copy,
            &content_copy,
            prepare_now_ms,
            read_deadline_ms))) {
        return SafetyResultGateCandidate_RejectAndTrip(
            &current_copy,
            next_state,
            SAFETY_RESULT_GATE_CANDIDATE_RESULT_DEADLINE_INVALID);
    }

    candidate = current_copy;
    candidate.gate_state =
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_UPDATING;
    candidate.prepared_content_crc32c = content_copy.content_crc32c;
    candidate.prepared_content_crc32c_inverse =
        content_copy.content_crc32c_inverse;
    candidate.prepared_sensor_sample_counter =
        content_copy.source_input.sensor_sample_counter;
    candidate.prepared_read_deadline_ms = read_deadline_ms;
    candidate.prepared_at_ms = prepare_now_ms;
    SafetyResultGateCandidate_SealState(&candidate);
    (void)memcpy(next_state, &candidate, sizeof(*next_state));
    return SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK;
}

/*
 * 函数用途：在新 payload 偶数提交完成后，把 UPDATING 同 epoch 重新发布为 OPEN。
 * 调用场景：TRACK 的一次性候选更新完成时调用。
 * 关键约束：提交时刻等于冻结期限即超时；失败时 prepared 内容不会变为 active 可见内容。
 */
SafetyResultGateCandidateResult
SafetyResultGateCandidate_CommitOpenPayloadUpdate(
    const SafetyResultGateCandidateState *current_state,
    uint32_t payload_even_sequence,
    uint64_t commit_now_ms,
    SafetyResultGateCandidateState *next_state)
{
    SafetyResultGateCandidateState current_copy;
    SafetyResultGateCandidateState candidate;

    if (next_state == NULL) {
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (current_state == NULL) {
        (void)memset(next_state, 0, sizeof(*next_state));
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    (void)memcpy(&current_copy, current_state, sizeof(current_copy));
    if (!SafetyResultGateCandidate_IsValid(&current_copy)) {
        SafetyResultGateCandidate_MakeTerminal(next_state);
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_STATE_INVALID;
    }
    if (current_copy.gate_state ==
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TERMINAL_CLOSED) {
        (void)memcpy(next_state, &current_copy, sizeof(*next_state));
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED;
    }
    if (current_copy.gate_state ==
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TRIP_CLOSED) {
        (void)memcpy(next_state, &current_copy, sizeof(*next_state));
        return SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED;
    }
    if (current_copy.gate_state !=
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_UPDATING) {
        return SafetyResultGateCandidate_RejectAndTrip(
            &current_copy,
            next_state,
            SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRANSITION_INVALID);
    }
    if (current_copy.last_payload_even_sequence ==
        SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_MAX_NORMAL) {
        return SafetyResultGateCandidate_Terminate(next_state);
    }
    if ((!SafetyResultGateCandidate_IsNormalEvenSequence(
             payload_even_sequence)) ||
        (payload_even_sequence <=
         current_copy.last_payload_even_sequence)) {
        return SafetyResultGateCandidate_RejectAndTrip(
            &current_copy,
            next_state,
            SAFETY_RESULT_GATE_CANDIDATE_RESULT_SEQUENCE_INVALID);
    }
    if ((commit_now_ms < current_copy.prepared_at_ms) ||
        (commit_now_ms >= current_copy.prepared_read_deadline_ms)) {
        return SafetyResultGateCandidate_RejectAndTrip(
            &current_copy,
            next_state,
            SAFETY_RESULT_GATE_CANDIDATE_RESULT_DEADLINE_INVALID);
    }

    candidate = current_copy;
    candidate.gate_state =
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN;
    candidate.last_sample_counter =
        current_copy.prepared_sensor_sample_counter;
    candidate.last_payload_even_sequence = payload_even_sequence;
    candidate.active_content_crc32c =
        current_copy.prepared_content_crc32c;
    candidate.active_content_crc32c_inverse =
        current_copy.prepared_content_crc32c_inverse;
    candidate.active_read_deadline_ms =
        current_copy.prepared_read_deadline_ms;
    candidate.active_committed_at_ms = commit_now_ms;
    SafetyResultGateCandidate_ClearPendingAndPrepared(&candidate);
    SafetyResultGateCandidate_SealState(&candidate);
    (void)memcpy(next_state, &candidate, sizeof(*next_state));
    return SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK;
}

/*
 * 函数用途：按 gate/sequence 双读值、当前上下文、内容封印和半开期限判断结果是否可读。
 * 调用场景：主机模型模拟 reader 在 payload seqlock 两侧读取 gate 时调用。
 * 关键约束：只判断调用方提供的副本，不执行原子读、CAS、内存屏障或产品发布动作。
 */
bool SafetyResultGateCandidate_IsReadable(
    const SafetyResultGateCandidateState *gate_before,
    uint32_t payload_sequence_before,
    const SafetyResultContent *content,
    uint32_t payload_sequence_after,
    const SafetyResultGateCandidateState *gate_after,
    const SafetyResultGateCandidateContext *current_context,
    uint64_t now_ms)
{
    SafetyResultGateCandidateState before_copy;
    SafetyResultGateCandidateState after_copy;
    SafetyResultContent content_copy;
    SafetyResultGateCandidateContext context_copy;
    SafetyResultGateCandidateContext state_context;

    if ((gate_before == NULL) || (content == NULL) ||
        (gate_after == NULL) || (current_context == NULL)) {
        return false;
    }
    (void)memcpy(&before_copy, gate_before, sizeof(before_copy));
    (void)memcpy(&content_copy, content, sizeof(content_copy));
    (void)memcpy(&after_copy, gate_after, sizeof(after_copy));
    (void)memcpy(&context_copy, current_context, sizeof(context_copy));

    if ((!SafetyResultGateCandidate_IsValid(&before_copy)) ||
        (!SafetyResultGateCandidate_IsValid(&after_copy)) ||
        (memcmp(&before_copy, &after_copy, sizeof(before_copy)) != 0) ||
        (before_copy.gate_state !=
         (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN) ||
        (!SafetyResultContent_IsValid(&content_copy)) ||
        (!SafetyResultGateCandidate_ContextIsValid(&context_copy)) ||
        (!SafetyResultGateCandidate_IsNormalEvenSequence(
            payload_sequence_before)) ||
        (payload_sequence_before != payload_sequence_after) ||
        (payload_sequence_before !=
         before_copy.last_payload_even_sequence)) {
        return false;
    }

    SafetyResultGateCandidate_GetContext(&before_copy, &state_context);
    return SafetyResultGateCandidate_ContextsMatch(
               &state_context,
               &context_copy) &&
           (before_copy.active_content_crc32c ==
            content_copy.content_crc32c) &&
           (before_copy.active_content_crc32c_inverse ==
            content_copy.content_crc32c_inverse) &&
           (content_copy.closed_gate_epoch == before_copy.gate_epoch) &&
           (before_copy.last_sample_counter ==
            content_copy.source_input.sensor_sample_counter) &&
           (content_copy.source_input.boot_incarnation_id ==
            context_copy.boot_incarnation_id) &&
           (content_copy.source_input.safety_session_epoch_id ==
            context_copy.safety_session_epoch_id) &&
           (content_copy.source_input.time_domain_id ==
            context_copy.time_domain_id) &&
           (content_copy.source_input.config_generation ==
            context_copy.config_generation) &&
           (content_copy.source_input.config_crc32c ==
            context_copy.config_crc32c) &&
           (before_copy.active_committed_at_ms >=
            content_copy.source_input.assembled_at_ms) &&
           (now_ms >= content_copy.source_input.assembled_at_ms) &&
           (now_ms >= before_copy.active_committed_at_ms) &&
           (now_ms < before_copy.active_read_deadline_ms);
}
