/*
 * 模块职责：消费唯一方式 5 owner 的已观测转换，并绑定同次复合输入和可选结果内容。
 * 数据边界：候选状态只保存 owner 摘要，不保存第二份方式 5 算法状态。
 * 权限边界：本模块不推进算法、不签发 receipt 或 permit，也不打开结果门禁。
 */
#include "safety_stable_result_candidate.h"
#include "../../../Services/Safety/Internal/Core/safety_value_helpers_internal.h"

#include "safety_fixed_frequency_config_internal.h"
#include "Core/sensor_safe_crc32c.h"

#include <stddef.h>
#include <string.h>

/* SSRC 域和全部规范化状态字段组成固定 116 字节 CRC 输入。 */
#define SAFETY_STABLE_RESULT_CANDIDATE_CRC_BYTE_COUNT 116UL
/* SFSO 域和方式 5 状态四个显式字段组成固定 20 字节摘要输入。 */
#define SAFETY_STABLE_RESULT_OWNER_CRC_BYTE_COUNT 20UL
#define SAFETY_STABLE_RESULT_BINDING_FLAGS_MASK \
    (SAFETY_STABLE_RESULT_CANDIDATE_BINDING_FLAG_INPUT_BOUND | \
     SAFETY_STABLE_RESULT_CANDIDATE_BINDING_FLAG_CONTENT_SELECTED)

/*
 * 函数用途：判断两个非空对象的存储区间是否存在任何字节重叠。
 * 调用场景：组合推进在清零聚合输出之前验证输入输出对象独立性。
 * 关键约束：区间长度必须大于零；只比较对象表示内的有效字节地址。
 */
static bool SafetyStableResultCandidate_ObjectsOverlap(
    const unsigned char *first,
    size_t first_size,
    const unsigned char *second,
    size_t second_size)
{
    size_t first_index;
    size_t second_index;

    for (first_index = 0U; first_index < first_size; first_index++) {
        for (second_index = 0U; second_index < second_size; second_index++) {
            if (&first[first_index] == &second[second_index]) {
                return true;
            }
        }
    }
    return false;
}

_Static_assert(sizeof(SafetyStableResultCandidateState) ==
                   SAFETY_STABLE_RESULT_CANDIDATE_STATE_SIZE,
               "stable result candidate state schema layout changed");
_Static_assert(offsetof(SafetyStableResultCandidateState, schema_version) == 0UL,
               "stable result schema_version offset changed");
_Static_assert(offsetof(SafetyStableResultCandidateState, struct_size) == 4UL,
               "stable result struct_size offset changed");
_Static_assert(offsetof(SafetyStableResultCandidateState, state_crc32c) == 8UL,
               "stable result state_crc32c offset changed");
_Static_assert(offsetof(SafetyStableResultCandidateState,
                        state_crc32c_inverse) == 12UL,
               "stable result state_crc32c_inverse offset changed");
_Static_assert(offsetof(SafetyStableResultCandidateState,
                        boot_incarnation_id) == 16UL,
               "stable result boot_incarnation_id offset changed");
_Static_assert(offsetof(SafetyStableResultCandidateState,
                        safety_session_epoch_id) == 24UL,
               "stable result safety_session_epoch_id offset changed");
_Static_assert(offsetof(SafetyStableResultCandidateState,
                        consume_deadline_ms) == 32UL,
               "stable result consume_deadline_ms offset changed");
_Static_assert(offsetof(SafetyStableResultCandidateState, time_domain_id) == 40UL,
               "stable result time_domain_id offset changed");
_Static_assert(offsetof(SafetyStableResultCandidateState,
                        config_generation) == 44UL,
               "stable result config_generation offset changed");
_Static_assert(offsetof(SafetyStableResultCandidateState, config_crc32c) == 48UL,
               "stable result config_crc32c offset changed");
_Static_assert(offsetof(SafetyStableResultCandidateState,
                         closed_gate_epoch) == 52UL,
               "stable result closed gate epoch offset changed");
_Static_assert(offsetof(SafetyStableResultCandidateState,
                         maximum_sample_counter_delta) == 56UL,
               "stable result maximum_sample_counter_delta offset changed");
_Static_assert(offsetof(SafetyStableResultCandidateState,
                         owner_state_crc32c) == 60UL,
               "stable result owner state CRC offset changed");
_Static_assert(offsetof(SafetyStableResultCandidateState,
                         owner_state_crc32c_inverse) == 64UL,
               "stable result owner state inverse offset changed");
_Static_assert(offsetof(SafetyStableResultCandidateState,
                         last_consumed_sample_counter) == 68UL,
               "stable result last consumed counter offset changed");
_Static_assert(offsetof(SafetyStableResultCandidateState,
                         binding_flags) == 72UL,
               "stable result binding flags offset changed");
_Static_assert(offsetof(SafetyStableResultCandidateState,
                         selected_result_content_crc32c) == 76UL,
               "stable result selected content CRC offset changed");
_Static_assert(offsetof(SafetyStableResultCandidateState,
                         selected_result_content_crc32c_inverse) == 80UL,
               "stable result selected content inverse offset changed");
_Static_assert(offsetof(SafetyStableResultCandidateState,
                         post_stop_required) == 84UL,
               "stable result post_stop_required offset changed");
_Static_assert(offsetof(SafetyStableResultCandidateState,
                         post_stop_counter_present) == 88UL,
               "stable result post_stop_counter_present offset changed");
_Static_assert(offsetof(SafetyStableResultCandidateState,
                         post_stop_barrier_sample_counter) == 92UL,
               "stable result post_stop barrier offset changed");
_Static_assert(offsetof(SafetyStableResultCandidateState, stop_receipt_tag) == 96UL,
               "stable result stop receipt offset changed");
_Static_assert(offsetof(SafetyStableResultCandidateState,
                         reserved_zero) == 100UL,
               "stable result reserved field offset changed");
_Static_assert(offsetof(SafetyStableResultCandidateState,
                         stop_confirmed_at_ms) == 104UL,
               "stable result stop time offset changed");
_Static_assert(offsetof(SafetyStableResultCandidateState,
                         post_stop_input_deadline_ms) == 112UL,
               "stable result post-stop deadline offset changed");

/* 按固定 SFSO 域和显式字段计算唯一 owner 状态摘要。 */
static uint32_t SafetyStableResultCandidate_CalculateOwnerStateCrc(
    const SafetyFixedFrequencyState *state)
{
    uint8_t bytes[SAFETY_STABLE_RESULT_OWNER_CRC_BYTE_COUNT] = {0};
    size_t offset = 0U;

    bytes[offset] = (uint8_t)'S';
    offset++;
    bytes[offset] = (uint8_t)'F';
    offset++;
    bytes[offset] = (uint8_t)'S';
    offset++;
    bytes[offset] = (uint8_t)'O';
    offset++;
    SafetyValue_AppendU32Le(
        bytes, &offset, state->last_sample_counter);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->stable_sample_count);
    SafetyValue_AppendU32Le(
        bytes, &offset, (uint32_t)state->sample_seen);
    SafetyValue_AppendU32Le(
        bytes, &offset, (uint32_t)state->result_valid);
    return SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
}

/* 按固定 SSRC 域和 schema 字段顺序计算候选状态 CRC32C。 */
static uint32_t SafetyStableResultCandidate_CalculateCrc(
    const SafetyStableResultCandidateState *state)
{
    uint8_t bytes[SAFETY_STABLE_RESULT_CANDIDATE_CRC_BYTE_COUNT] = {0};
    size_t offset = 0U;

    bytes[offset] = (uint8_t)'S';
    offset++;
    bytes[offset] = (uint8_t)'S';
    offset++;
    bytes[offset] = (uint8_t)'R';
    offset++;
    bytes[offset] = (uint8_t)'C';
    offset++;
    SafetyValue_AppendU32Le(bytes, &offset, state->schema_version);
    SafetyValue_AppendU32Le(bytes, &offset, state->struct_size);
    SafetyValue_AppendU64Le(
        bytes, &offset, state->boot_incarnation_id);
    SafetyValue_AppendU64Le(
        bytes, &offset, state->safety_session_epoch_id);
    SafetyValue_AppendU64Le(
        bytes, &offset, state->consume_deadline_ms);
    SafetyValue_AppendU32Le(bytes, &offset, state->time_domain_id);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->config_generation);
    SafetyValue_AppendU32Le(bytes, &offset, state->config_crc32c);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->closed_gate_epoch);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->maximum_sample_counter_delta);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->owner_state_crc32c);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->owner_state_crc32c_inverse);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->last_consumed_sample_counter);
    SafetyValue_AppendU32Le(bytes, &offset, state->binding_flags);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->selected_result_content_crc32c);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->selected_result_content_crc32c_inverse);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->post_stop_required);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->post_stop_counter_present);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->post_stop_barrier_sample_counter);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->stop_receipt_tag);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->reserved_zero);
    SafetyValue_AppendU64Le(
        bytes, &offset, state->stop_confirmed_at_ms);
    SafetyValue_AppendU64Le(
        bytes, &offset, state->post_stop_input_deadline_ms);
    return SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
}

/* 按当前全部字段重新计算候选状态封印。 */
static void SafetyStableResultCandidate_SealState(
    SafetyStableResultCandidateState *state)
{
    state->state_crc32c = SafetyStableResultCandidate_CalculateCrc(state);
    state->state_crc32c_inverse = ~state->state_crc32c;
}

/* 检查 32 位候选身份是否避开零值和全 1 非法值。 */
static bool SafetyStableResultCandidate_IsLiveU32(uint32_t value)
{
    return (value != 0U) && (value != UINT32_MAX);
}

/* 检查 64 位候选身份是否避开零值和全 1 非法值。 */
static bool SafetyStableResultCandidate_IsLiveU64(uint64_t value)
{
    return (value != UINT64_C(0)) && (value != UINT64_MAX);
}

/* 检查显式 owner 初态四字段是否全部为零。 */
static bool SafetyStableResultCandidate_OwnerStateIsPristine(
    const SafetyFixedFrequencyState *state)
{
    return (state->last_sample_counter == 0U) &&
           (state->stable_sample_count == 0U) &&
           (state->sample_seen == 0U) &&
           (state->result_valid == 0U);
}

/* 检查方式 5 状态是否符合冻结配置和候选链的基本不变量。 */
static bool SafetyStableResultCandidate_OwnerStateIsValid(
    const SafetyFixedFrequencyConfig *config,
    const SafetyFixedFrequencyState *state)
{
    if ((state->sample_seen > 1U) || (state->result_valid > 1U) ||
        (state->stable_sample_count > config->stable_sample_count)) {
        return false;
    }
    if ((state->sample_seen == 0U) &&
        (!SafetyStableResultCandidate_OwnerStateIsPristine(state))) {
        return false;
    }
    if ((state->sample_seen != 0U) &&
        (!SafetyStableResultCandidate_IsLiveU32(
            state->last_sample_counter))) {
        return false;
    }
    if (((state->result_valid != 0U) &&
         (state->stable_sample_count != config->stable_sample_count)) ||
        ((state->result_valid == 0U) &&
         (state->stable_sample_count == config->stable_sample_count))) {
        return false;
    }
    return true;
}

/* 检查 owner 是否为尚未累积稳定样本的停机后初态。 */
static bool SafetyStableResultCandidate_OwnerStateIsPostStopInitial(
    const SafetyFixedFrequencyState *state)
{
    return (state->sample_seen == 1U) &&
           SafetyStableResultCandidate_IsLiveU32(
               state->last_sample_counter) &&
           (state->stable_sample_count == 0U) &&
           (state->result_valid == 0U);
}

/* 检查 owner 是否属于候选稳定链允许的两类显式初态。 */
static bool SafetyStableResultCandidate_OwnerStateIsInitial(
    const SafetyFixedFrequencyState *state)
{
    return SafetyStableResultCandidate_OwnerStateIsPristine(state) ||
           SafetyStableResultCandidate_OwnerStateIsPostStopInitial(state);
}

/* 逐字段比较已观测转换输入和从完整来源快照得到的投影。 */
static bool SafetyStableResultCandidate_InputsMatch(
    const SafetyFixedFrequencyInput *first,
    const SafetyFixedFrequencyInput *second)
{
    return (first->current_frequency_hz_x1000 ==
            second->current_frequency_hz_x1000) &&
           (first->sample_counter == second->sample_counter) &&
           (first->active_direction == second->active_direction);
}

/*
 * 复核候选状态的身份、绑定标志和 post-stop 字段关系。
 * config_generation 属于安全运行上下文；普通持久化代次只保留在配置快照中，
 * 两者由会话建立边界关联，结果链只用 config_crc32c 绑定同一配置内容。
 */
static bool SafetyStableResultCandidate_FieldsAreValid(
    const SafetyConfigSnapshot *config_snapshot,
    const SafetyStableResultCandidateState *state)
{
    SafetyFixedFrequencyState initial_owner = {0};
    uint32_t input_bound = state->binding_flags &
                           SAFETY_STABLE_RESULT_CANDIDATE_BINDING_FLAG_INPUT_BOUND;
    uint32_t content_selected = state->binding_flags &
                               SAFETY_STABLE_RESULT_CANDIDATE_BINDING_FLAG_CONTENT_SELECTED;

    if ((state->schema_version !=
         SAFETY_STABLE_RESULT_CANDIDATE_SCHEMA_VERSION) ||
        (state->struct_size != SAFETY_STABLE_RESULT_CANDIDATE_STATE_SIZE) ||
        (!SafetyStableResultCandidate_IsLiveU64(state->boot_incarnation_id)) ||
        (!SafetyStableResultCandidate_IsLiveU64(
            state->safety_session_epoch_id)) ||
        (!SafetyStableResultCandidate_IsLiveU32(state->time_domain_id)) ||
        (!SafetyStableResultCandidate_IsLiveU32(state->config_generation)) ||
        (state->config_crc32c != config_snapshot->config_crc32c) ||
        (state->closed_gate_epoch == 0U) ||
        (state->closed_gate_epoch >
         SAFETY_RESULT_CLOSED_GATE_EPOCH_MAX_NORMAL) ||
        (state->consume_deadline_ms == UINT64_C(0)) ||
        (state->consume_deadline_ms == UINT64_MAX) ||
        (state->maximum_sample_counter_delta == 0U) ||
        (state->owner_state_crc32c_inverse !=
         (~state->owner_state_crc32c)) ||
        ((state->binding_flags &
          (~SAFETY_STABLE_RESULT_BINDING_FLAGS_MASK)) != 0U) ||
        (state->post_stop_required > 1U) ||
        (state->post_stop_counter_present > 1U) ||
        (state->reserved_zero != 0U)) {
        return false;
    }

    if (input_bound == 0U) {
        if ((state->binding_flags != 0U) ||
            (state->post_stop_required != 0U) ||
            (state->post_stop_counter_present != 0U) ||
            (state->post_stop_barrier_sample_counter != 0U) ||
            (state->stop_receipt_tag != 0U) ||
            (state->stop_confirmed_at_ms != UINT64_C(0)) ||
            (state->post_stop_input_deadline_ms != UINT64_C(0))) {
            return false;
        }
        if (state->last_consumed_sample_counter != 0U) {
            if (!SafetyStableResultCandidate_IsLiveU32(
                    state->last_consumed_sample_counter)) {
                return false;
            }
            initial_owner.last_sample_counter =
                state->last_consumed_sample_counter;
            initial_owner.sample_seen = 1U;
        }
        if (state->owner_state_crc32c !=
            SafetyStableResultCandidate_CalculateOwnerStateCrc(
                &initial_owner)) {
            return false;
        }
    } else if (!SafetyStableResultCandidate_IsLiveU32(
                   state->last_consumed_sample_counter)) {
        return false;
    }

    if ((content_selected == 0U) &&
        ((state->selected_result_content_crc32c != 0U) ||
         (state->selected_result_content_crc32c_inverse != 0U))) {
        return false;
    }
    if ((content_selected != 0U) &&
        ((input_bound == 0U) ||
         (state->selected_result_content_crc32c_inverse !=
          (~state->selected_result_content_crc32c)))) {
        return false;
    }

    if (input_bound != 0U) {
        if (state->post_stop_required == 0U) {
            if ((state->post_stop_counter_present != 0U) ||
                (state->post_stop_barrier_sample_counter != 0U) ||
                (state->stop_receipt_tag != 0U) ||
                (state->stop_confirmed_at_ms != UINT64_C(0)) ||
                (state->post_stop_input_deadline_ms != UINT64_C(0))) {
                return false;
            }
        } else {
            if ((!SafetyStableResultCandidate_IsLiveU32(
                    state->stop_receipt_tag)) ||
                (state->stop_confirmed_at_ms == UINT64_MAX) ||
                (state->post_stop_input_deadline_ms == UINT64_MAX) ||
                (state->stop_confirmed_at_ms >=
                 state->post_stop_input_deadline_ms)) {
                return false;
            }
            if (state->post_stop_counter_present != 0U) {
                if ((!SafetyStableResultCandidate_IsLiveU32(
                        state->post_stop_barrier_sample_counter)) ||
                    (state->last_consumed_sample_counter <=
                     state->post_stop_barrier_sample_counter)) {
                    return false;
                }
            } else if (state->post_stop_barrier_sample_counter != 0U) {
                return false;
            }
        }
    }
    return true;
}

/* 构造当前输入投影使用的纯值上下文。 */
static void SafetyStableResultCandidate_MakeInputContext(
    const SafetyStableResultCandidateState *state,
    SafetyFixedFrequencyInputProjectionContext *context)
{
    context->boot_incarnation_id = state->boot_incarnation_id;
    context->safety_session_epoch_id = state->safety_session_epoch_id;
    context->time_domain_id = state->time_domain_id;
    context->config_generation = state->config_generation;
    context->config_crc32c = state->config_crc32c;
    context->consume_deadline_ms = state->consume_deadline_ms;
}

/* 把首个已校验输入的 post-stop 屏障绑定到候选稳定链。 */
static void SafetyStableResultCandidate_CopyPostStopBinding(
    const SafetyInputSnapshot *source,
    SafetyStableResultCandidateState *destination)
{
    destination->post_stop_required = source->post_stop_required;
    destination->post_stop_counter_present = source->post_stop_counter_present;
    destination->post_stop_barrier_sample_counter =
        source->post_stop_barrier_sample_counter;
    destination->stop_receipt_tag = source->stop_receipt_tag;
    destination->stop_confirmed_at_ms = source->stop_confirmed_at_ms;
    destination->post_stop_input_deadline_ms =
        source->post_stop_input_deadline_ms;
}

/* 检查当前输入是否仍属于候选状态冻结的 post-stop 屏障。 */
static bool SafetyStableResultCandidate_PostStopBindingMatches(
    const SafetyStableResultCandidateState *state,
    const SafetyInputSnapshot *input)
{
    return (state->post_stop_required == input->post_stop_required) &&
           (state->post_stop_counter_present ==
            input->post_stop_counter_present) &&
           (state->post_stop_barrier_sample_counter ==
            input->post_stop_barrier_sample_counter) &&
           (state->stop_receipt_tag == input->stop_receipt_tag) &&
           (state->stop_confirmed_at_ms == input->stop_confirmed_at_ms) &&
           (state->post_stop_input_deadline_ms ==
            input->post_stop_input_deadline_ms);
}

/* 从允许的显式 owner 初态初始化尚未绑定输入的候选状态。 */
SafetyStableResultCandidateResult SafetyStableResultCandidate_Init(
    const SafetyConfigSnapshot *config_snapshot,
    const SafetyFixedFrequencyInputProjectionContext *expected_context,
    uint32_t closed_gate_epoch,
    uint32_t maximum_sample_counter_delta,
    const SafetyFixedFrequencyState *initial_owner_state,
    SafetyStableResultCandidateState *out_state)
{
    SafetyConfigSnapshot config_copy;
    SafetyFixedFrequencyInputProjectionContext context_copy;
    SafetyFixedFrequencyState owner_copy;
    SafetyFixedFrequencyConfig algorithm_config;
    SafetyStableResultCandidateState candidate;

    if (out_state == NULL) {
        return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (((config_snapshot != NULL) &&
         SafetyStableResultCandidate_ObjectsOverlap(
             (const unsigned char *)out_state,
             sizeof(*out_state),
             (const unsigned char *)config_snapshot,
             sizeof(*config_snapshot))) ||
        ((expected_context != NULL) &&
         SafetyStableResultCandidate_ObjectsOverlap(
             (const unsigned char *)out_state,
             sizeof(*out_state),
             (const unsigned char *)expected_context,
             sizeof(*expected_context))) ||
        ((initial_owner_state != NULL) &&
         SafetyStableResultCandidate_ObjectsOverlap(
             (const unsigned char *)out_state,
             sizeof(*out_state),
             (const unsigned char *)initial_owner_state,
             sizeof(*initial_owner_state)))) {
        return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    (void)memset(out_state, 0, sizeof(*out_state));
    if ((config_snapshot == NULL) || (expected_context == NULL) ||
        (initial_owner_state == NULL)) {
        return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memcpy(&config_copy, config_snapshot, sizeof(config_copy));
    (void)memcpy(&context_copy, expected_context, sizeof(context_copy));
    (void)memcpy(&owner_copy, initial_owner_state, sizeof(owner_copy));
    /* 投影入口已完整验收同一局部配置，不在相邻语句重复计算完整性。 */
    if ((SafetyFixedFrequencyConfigProjection_Build(
             &config_copy, &algorithm_config) !=
         SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_OK) ||
        (!SafetyStableResultCandidate_IsLiveU64(
            context_copy.boot_incarnation_id)) ||
        (!SafetyStableResultCandidate_IsLiveU64(
            context_copy.safety_session_epoch_id)) ||
        (!SafetyStableResultCandidate_IsLiveU32(context_copy.time_domain_id)) ||
        (!SafetyStableResultCandidate_IsLiveU32(
            context_copy.config_generation)) ||
        (context_copy.config_crc32c != config_copy.config_crc32c) ||
        (context_copy.consume_deadline_ms == UINT64_C(0)) ||
        (context_copy.consume_deadline_ms == UINT64_MAX) ||
        (closed_gate_epoch == 0U) ||
        (closed_gate_epoch >
         SAFETY_RESULT_CLOSED_GATE_EPOCH_MAX_NORMAL) ||
        (maximum_sample_counter_delta == 0U) ||
        (!SafetyStableResultCandidate_OwnerStateIsInitial(&owner_copy))) {
        return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONFIG_INVALID;
    }

    (void)memset(&candidate, 0, sizeof(candidate));
    candidate.schema_version = SAFETY_STABLE_RESULT_CANDIDATE_SCHEMA_VERSION;
    candidate.struct_size = SAFETY_STABLE_RESULT_CANDIDATE_STATE_SIZE;
    candidate.boot_incarnation_id = context_copy.boot_incarnation_id;
    candidate.safety_session_epoch_id = context_copy.safety_session_epoch_id;
    candidate.consume_deadline_ms = context_copy.consume_deadline_ms;
    candidate.time_domain_id = context_copy.time_domain_id;
    candidate.config_generation = context_copy.config_generation;
    candidate.config_crc32c = context_copy.config_crc32c;
    candidate.closed_gate_epoch = closed_gate_epoch;
    candidate.maximum_sample_counter_delta = maximum_sample_counter_delta;
    candidate.owner_state_crc32c =
        SafetyStableResultCandidate_CalculateOwnerStateCrc(&owner_copy);
    candidate.owner_state_crc32c_inverse = ~candidate.owner_state_crc32c;
    candidate.last_consumed_sample_counter = owner_copy.last_sample_counter;
    SafetyStableResultCandidate_SealState(&candidate);
    (void)memcpy(out_state, &candidate, sizeof(*out_state));
    return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT;
}

/* 复核完整候选状态的配置关系、字段不变量和 CRC32C 封印。 */
bool SafetyStableResultCandidate_IsValid(
    const SafetyConfigSnapshot *config_snapshot,
    const SafetyStableResultCandidateState *state)
{
    SafetyConfigSnapshot config_copy;
    SafetyStableResultCandidateState state_copy;
    SafetyFixedFrequencyConfig algorithm_config;

    if ((config_snapshot == NULL) || (state == NULL)) {
        return false;
    }
    (void)memcpy(&config_copy, config_snapshot, sizeof(config_copy));
    (void)memcpy(&state_copy, state, sizeof(state_copy));
    /* 投影入口已完整验收同一局部配置，不在相邻语句重复计算完整性。 */
    if ((SafetyFixedFrequencyConfigProjection_Build(
             &config_copy, &algorithm_config) !=
         SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_OK) ||
        (!SafetyStableResultCandidate_FieldsAreValid(
            &config_copy, &state_copy)) ||
        (state_copy.state_crc32c_inverse != (~state_copy.state_crc32c))) {
        return false;
    }
    return state_copy.state_crc32c ==
           SafetyStableResultCandidate_CalculateCrc(&state_copy);
}

/*
 * 复核 stable witness 与 current-owner 的有效状态和既有 SFSO 摘要关系。
 * 本查询只读取纯值对象，不推进算法，也不授予发布权限。
 */
bool SafetyStableResultCandidate_OwnerStateMatches(
    const SafetyConfigSnapshot *config_snapshot,
    const SafetyStableResultCandidateState *stable_state,
    const SafetyFixedFrequencyState *owner_state)
{
    SafetyConfigSnapshot config_copy;
    SafetyStableResultCandidateState stable_copy;
    SafetyFixedFrequencyState owner_copy;
    SafetyFixedFrequencyConfig algorithm_config;

    if ((config_snapshot == NULL) || (stable_state == NULL) ||
        (owner_state == NULL)) {
        return false;
    }
    (void)memcpy(&config_copy, config_snapshot, sizeof(config_copy));
    (void)memcpy(&stable_copy, stable_state, sizeof(stable_copy));
    (void)memcpy(&owner_copy, owner_state, sizeof(owner_copy));
    if ((!SafetyStableResultCandidate_IsValid(
            &config_copy, &stable_copy)) ||
        (SafetyFixedFrequencyConfigProjection_Build(
             &config_copy, &algorithm_config) !=
         SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_OK) ||
        (!SafetyStableResultCandidate_OwnerStateIsValid(
            &algorithm_config, &owner_copy))) {
        return false;
    }
    return stable_copy.owner_state_crc32c ==
           SafetyStableResultCandidate_CalculateOwnerStateCrc(&owner_copy);
}

/* 复核候选状态与指定结果内容是否来自同一次稳定选择。 */
bool SafetyStableResultCandidate_ContentMatchesState(
    const SafetyConfigSnapshot *config_snapshot,
    const SafetyStableResultCandidateState *state,
    const SafetyResultContent *content)
{
    SafetyConfigSnapshot config_copy;
    SafetyStableResultCandidateState state_copy;
    SafetyResultContent content_copy;

    if ((config_snapshot == NULL) || (state == NULL) || (content == NULL)) {
        return false;
    }
    (void)memcpy(&config_copy, config_snapshot, sizeof(config_copy));
    (void)memcpy(&state_copy, state, sizeof(state_copy));
    (void)memcpy(&content_copy, content, sizeof(content_copy));
    if ((!SafetyStableResultCandidate_IsValid(&config_copy, &state_copy)) ||
        (!SafetyResultContent_IsValid(&content_copy)) ||
        ((state_copy.binding_flags &
          SAFETY_STABLE_RESULT_CANDIDATE_BINDING_FLAG_CONTENT_SELECTED) == 0U) ||
        (state_copy.selected_result_content_crc32c !=
         content_copy.content_crc32c) ||
        (state_copy.selected_result_content_crc32c_inverse !=
         content_copy.content_crc32c_inverse) ||
        (state_copy.closed_gate_epoch != content_copy.closed_gate_epoch)) {
        return false;
    }

    return (state_copy.boot_incarnation_id ==
            content_copy.source_input.boot_incarnation_id) &&
           (state_copy.safety_session_epoch_id ==
            content_copy.source_input.safety_session_epoch_id) &&
           (state_copy.time_domain_id ==
            content_copy.source_input.time_domain_id) &&
           (state_copy.config_generation ==
            content_copy.source_input.config_generation) &&
           (state_copy.config_crc32c ==
            content_copy.source_input.config_crc32c) &&
           (state_copy.last_consumed_sample_counter ==
            content_copy.source_input.sensor_sample_counter) &&
           (state_copy.post_stop_required ==
            content_copy.source_input.post_stop_required) &&
           (state_copy.post_stop_counter_present ==
            content_copy.source_input.post_stop_counter_present) &&
           (state_copy.post_stop_barrier_sample_counter ==
            content_copy.source_input.post_stop_barrier_sample_counter) &&
           (state_copy.stop_receipt_tag ==
            content_copy.source_input.stop_receipt_tag) &&
           (state_copy.stop_confirmed_at_ms ==
            content_copy.source_input.stop_confirmed_at_ms) &&
           (state_copy.post_stop_input_deadline_ms ==
            content_copy.source_input.post_stop_input_deadline_ms) &&
           (content_copy.source_input.motion_direction ==
            (uint32_t)SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) &&
           (content_copy.source_input.motion_speed_x100 == 0U);
}

/* 消费唯一 owner 的已观测转换，并原子发布下一绑定和可选内容。 */
SafetyStableResultCandidateResult
SafetyStableResultCandidate_ConsumeTransition(
    const SafetyConfigSnapshot *config_snapshot,
    const SafetyInputSnapshot *source_input,
    uint64_t now_ms,
    const SafetyStableResultCandidateState *current_binding,
    const SafetyStableResultCandidateObservedTransition *observed_transition,
    SafetyStableResultCandidateConsumption *out_consumption)
{
    SafetyConfigSnapshot config_copy;
    SafetyInputSnapshot input_copy;
    SafetyStableResultCandidateState binding_copy;
    SafetyStableResultCandidateObservedTransition transition_copy;
    SafetyStableResultCandidateConsumption candidate_consumption;
    SafetyFixedFrequencyConfig algorithm_config;
    SafetyFixedFrequencyInputProjectionContext input_context;
    SafetyFixedFrequencyInput projected_input;
    uint64_t now_copy = now_ms;
    uint32_t sample_delta;

    if (out_consumption == NULL) {
        return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (((config_snapshot != NULL) &&
         SafetyStableResultCandidate_ObjectsOverlap(
             (const unsigned char *)out_consumption,
             sizeof(*out_consumption),
             (const unsigned char *)config_snapshot,
             sizeof(*config_snapshot))) ||
        ((source_input != NULL) &&
         SafetyStableResultCandidate_ObjectsOverlap(
             (const unsigned char *)out_consumption,
             sizeof(*out_consumption),
             (const unsigned char *)source_input,
             sizeof(*source_input))) ||
        ((current_binding != NULL) &&
         SafetyStableResultCandidate_ObjectsOverlap(
             (const unsigned char *)out_consumption,
             sizeof(*out_consumption),
             (const unsigned char *)current_binding,
             sizeof(*current_binding))) ||
        ((observed_transition != NULL) &&
         SafetyStableResultCandidate_ObjectsOverlap(
             (const unsigned char *)out_consumption,
             sizeof(*out_consumption),
             (const unsigned char *)observed_transition,
             sizeof(*observed_transition)))) {
        return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    (void)memset(out_consumption, 0, sizeof(*out_consumption));
    if ((config_snapshot == NULL) || (source_input == NULL) ||
        (current_binding == NULL) || (observed_transition == NULL)) {
        return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    (void)memcpy(
        &transition_copy, observed_transition, sizeof(transition_copy));
    (void)memcpy(&config_copy, config_snapshot, sizeof(config_copy));
    (void)memcpy(&input_copy, source_input, sizeof(input_copy));
    (void)memcpy(&binding_copy, current_binding, sizeof(binding_copy));

    /* 投影入口已完整验收同一局部配置，不在相邻语句重复计算完整性。 */
    if ((SafetyFixedFrequencyConfigProjection_Build(
             &config_copy, &algorithm_config) !=
         SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_OK)) {
        return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONFIG_INVALID;
    }
    if ((!SafetyStableResultCandidate_IsValid(
            &config_copy, &binding_copy)) ||
        (!SafetyStableResultCandidate_OwnerStateIsValid(
            &algorithm_config, &transition_copy.transition.current_state)) ||
        (binding_copy.owner_state_crc32c !=
         SafetyStableResultCandidate_CalculateOwnerStateCrc(
             &transition_copy.transition.current_state))) {
        return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_STATE_INVALID;
    }
    if ((binding_copy.binding_flags &
         SAFETY_STABLE_RESULT_CANDIDATE_BINDING_FLAG_INPUT_BOUND) == 0U) {
        if (binding_copy.last_consumed_sample_counter == 0U) {
            if (!SafetyStableResultCandidate_OwnerStateIsPristine(
                    &transition_copy.transition.current_state)) {
                return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_STATE_INVALID;
            }
        } else if ((transition_copy.transition.current_state.sample_seen != 1U) ||
                   (transition_copy.transition.current_state
                        .last_sample_counter !=
                    binding_copy.last_consumed_sample_counter)) {
            return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_STATE_INVALID;
        }
    } else if ((transition_copy.transition.current_state.sample_seen == 0U) ||
               (transition_copy.transition.current_state.last_sample_counter !=
                binding_copy.last_consumed_sample_counter)) {
        return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_STATE_INVALID;
    }

    SafetyStableResultCandidate_MakeInputContext(&binding_copy, &input_context);
    if (SafetyFixedFrequencyInputProjection_BuildForContext(
            &input_copy,
            &input_context,
            now_copy,
            &projected_input) !=
        SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK) {
        return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INPUT_REJECTED;
    }
    if ((input_copy.post_stop_required != 0U) &&
        (now_copy >= input_copy.post_stop_input_deadline_ms)) {
        return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INPUT_REJECTED;
    }

    if ((binding_copy.binding_flags &
         SAFETY_STABLE_RESULT_CANDIDATE_BINDING_FLAG_INPUT_BOUND) != 0U) {
        if (!SafetyStableResultCandidate_PostStopBindingMatches(
                &binding_copy, &input_copy)) {
            return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INPUT_REJECTED;
        }
        if (projected_input.sample_counter <=
            binding_copy.last_consumed_sample_counter) {
            return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_SAMPLE_SEQUENCE_ERROR;
        }
        sample_delta = projected_input.sample_counter -
                       binding_copy.last_consumed_sample_counter;
        if (sample_delta > binding_copy.maximum_sample_counter_delta) {
            return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_SAMPLE_SEQUENCE_ERROR;
        }
    } else if (binding_copy.last_consumed_sample_counter != 0U) {
        if (input_copy.post_stop_required != 1U) {
            return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INPUT_REJECTED;
        }
        if (projected_input.sample_counter <=
            binding_copy.last_consumed_sample_counter) {
            return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_SAMPLE_SEQUENCE_ERROR;
        }
        sample_delta = projected_input.sample_counter -
                       binding_copy.last_consumed_sample_counter;
        if (sample_delta > binding_copy.maximum_sample_counter_delta) {
            return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_SAMPLE_SEQUENCE_ERROR;
        }
    }

    if ((transition_copy.source_input_content_crc32c !=
         input_copy.content_crc32c) ||
        (transition_copy.source_input_content_crc32c_inverse !=
         input_copy.content_crc32c_inverse) ||
        (transition_copy.source_input_content_crc32c_inverse !=
         (~transition_copy.source_input_content_crc32c)) ||
        (!SafetyStableResultCandidate_InputsMatch(
            &transition_copy.transition.input, &projected_input)) ||
        (SafetyFixedFrequency_TransitionIsCanonical(
            &algorithm_config, &transition_copy.transition) == 0U)) {
        return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_TRANSITION_INVALID;
    }

    (void)memset(&candidate_consumption, 0, sizeof(candidate_consumption));
    candidate_consumption.next_binding = binding_copy;
    if ((binding_copy.binding_flags &
         SAFETY_STABLE_RESULT_CANDIDATE_BINDING_FLAG_INPUT_BOUND) == 0U) {
        SafetyStableResultCandidate_CopyPostStopBinding(
            &input_copy, &candidate_consumption.next_binding);
    }
    candidate_consumption.next_binding.owner_state_crc32c =
        SafetyStableResultCandidate_CalculateOwnerStateCrc(
            &transition_copy.transition.next_state);
    candidate_consumption.next_binding.owner_state_crc32c_inverse =
        ~candidate_consumption.next_binding.owner_state_crc32c;
    candidate_consumption.next_binding.last_consumed_sample_counter =
        projected_input.sample_counter;
    candidate_consumption.next_binding.binding_flags =
        SAFETY_STABLE_RESULT_CANDIDATE_BINDING_FLAG_INPUT_BOUND;
    candidate_consumption.next_binding.selected_result_content_crc32c = 0U;
    candidate_consumption.next_binding
        .selected_result_content_crc32c_inverse = 0U;

    if (transition_copy.transition.control.result_valid == 0U) {
        SafetyStableResultCandidate_SealState(
            &candidate_consumption.next_binding);
        (void)memcpy(
            out_consumption,
            &candidate_consumption,
            sizeof(*out_consumption));
        return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT;
    }

    if (SafetyResultContent_Build(
            &input_copy,
            binding_copy.closed_gate_epoch,
            &candidate_consumption.content) !=
        SAFETY_RESULT_CONTENT_RESULT_OK) {
        return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONTENT_ERROR;
    }
    candidate_consumption.next_binding.binding_flags |=
        SAFETY_STABLE_RESULT_CANDIDATE_BINDING_FLAG_CONTENT_SELECTED;
    candidate_consumption.next_binding.selected_result_content_crc32c =
        candidate_consumption.content.content_crc32c;
    candidate_consumption.next_binding
        .selected_result_content_crc32c_inverse =
        candidate_consumption.content.content_crc32c_inverse;
    SafetyStableResultCandidate_SealState(
        &candidate_consumption.next_binding);
    (void)memcpy(
        out_consumption,
        &candidate_consumption,
        sizeof(*out_consumption));
    return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONTENT_READY;
}
