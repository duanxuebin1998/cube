/*
 * 模块职责：实现运行核启动和样本的主机候选规范入口。
 * 数据边界：全部外部对象先完成别名预检并复制到局部对象，提交时才发布 Advance。
 * 权限边界：上下文、期望代际、限制和单位均由调用方提供，本模块不建立产品 authority。
 */
#include "safety_runtime_ingress_candidate.h"
#include "../../../Services/Safety/Internal/Core/safety_value_helpers_internal.h"

#include <stddef.h>
#include <string.h>

/* 两个入口的外部对象数量形成固定且可审计的最坏别名扫描上界。 */
#define SAFETY_RUNTIME_INGRESS_CANDIDATE_START_OBJECT_COUNT 6UL
#define SAFETY_RUNTIME_INGRESS_CANDIDATE_SAMPLE_OBJECT_COUNT 7UL
#define SAFETY_RUNTIME_INGRESS_CANDIDATE_MAX_OBJECT_COUNT 7UL

_Static_assert(
    SAFETY_RUNTIME_INGRESS_CANDIDATE_START_OBJECT_COUNT <=
        SAFETY_RUNTIME_INGRESS_CANDIDATE_MAX_OBJECT_COUNT,
    "runtime ingress start object count exceeds maximum");
_Static_assert(
    SAFETY_RUNTIME_INGRESS_CANDIDATE_SAMPLE_OBJECT_COUNT <=
        SAFETY_RUNTIME_INGRESS_CANDIDATE_MAX_OBJECT_COUNT,
    "runtime ingress sample object count exceeds maximum");

/* 对公开入口的全部非空外部对象执行完整无序对别名预检。 */
static uint8_t SafetyRuntimeIngressCandidate_ExternalObjectsOverlap(
    const unsigned char *const objects[],
    const size_t sizes[],
    size_t object_count)
{
    size_t first_index;
    size_t second_index;
    uint8_t overlaps = 0U;

    if (object_count >
        (size_t)SAFETY_RUNTIME_INGRESS_CANDIDATE_MAX_OBJECT_COUNT) {
        overlaps = 1U;
    } else {
        for (first_index = 0U; first_index < object_count; first_index++) {
            for (second_index = first_index + 1U;
                 second_index < object_count;
                 second_index++) {
                overlaps = (uint8_t)(overlaps | SafetyValue_NonNullObjectsOverlap(
                        objects[first_index],
                        sizes[first_index],
                        objects[second_index],
                        sizes[second_index]));
            }
        }
    }

    return overlaps;
}

/* 把每个投影失败值一一映射到保留投影域的入口结果。 */
static SafetyRuntimeIngressCandidateResult
SafetyRuntimeIngressCandidate_MapProjectionFailure(
    SafetyRuntimeProjectionCandidateResult projection_result)
{
    SafetyRuntimeIngressCandidateResult result;

    switch (projection_result) {
        case SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_SESSION_CONFIG_INVALID:
            result = SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_PROJECTION_SESSION_CONFIG_INVALID;
            break;
        case SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_RUNTIME_CONFIG_INVALID:
            result = SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_PROJECTION_RUNTIME_CONFIG_INVALID;
            break;
        case SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_INPUT_INVALID:
            result = SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_PROJECTION_INPUT_INVALID;
            break;
        case SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_CONTEXT_MISMATCH:
            result = SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_PROJECTION_CONTEXT_MISMATCH;
            break;
        case SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_TIME_INVALID:
            result = SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_PROJECTION_TIME_INVALID;
            break;
        case SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_POSITION_INVALID:
            result = SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_PROJECTION_POSITION_INVALID;
            break;
        case SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_OK:
        case SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_INVALID_ARGUMENT:
        default:
            result = SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_PROJECTION_INVALID_ARGUMENT;
            break;
    }

    return result;
}

/* 把 owner 的全部结果逐项映射，只有两种提交结果允许发布 Advance。 */
static SafetyRuntimeIngressCandidateResult
SafetyRuntimeIngressCandidate_MapOwnerResult(
    SafetyRuntimeOwnerCandidateResult owner_result)
{
    SafetyRuntimeIngressCandidateResult result;

    switch (owner_result) {
        case SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK:
            result = SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_OK;
            break;
        case SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED:
            result =
                SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED;
            break;
        case SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_CONTEXT_INVALID:
            result = SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_OWNER_CONTEXT_INVALID;
            break;
        case SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_STATE_INVALID:
            result = SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_OWNER_STATE_INVALID;
            break;
        case SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_CONTEXT_MISMATCH:
            result =
                SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_OWNER_CONTEXT_MISMATCH;
            break;
        case SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_GENERATION_MISMATCH:
            result =
                SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_OWNER_GENERATION_MISMATCH;
            break;
        case SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_GENERATION_EXHAUSTED:
            result =
                SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_OWNER_GENERATION_EXHAUSTED;
            break;
        case SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_RUNTIME_ERROR:
            result = SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR;
            break;
        case SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_INVALID_ARGUMENT:
        default:
            result = SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_OWNER_INVALID_ARGUMENT;
            break;
    }

    return result;
}

/* 启动配置必须来自 owner 上下文声明的同一安全代次和配置摘要。 */
static uint8_t SafetyRuntimeIngressCandidate_ContextMatchesSession(
    const SafetyRuntimeOwnerCandidateContext *owner_context,
    const SafetySessionConfigCandidate *session_config)
{
    return (uint8_t)(
        (owner_context->config_generation ==
         session_config->safety_config_generation) &&
        (owner_context->config_crc32c ==
         session_config->config_snapshot.config_crc32c));
}

/* 样本消费上下文必须与 owner 使用同一启动、会话、时域和配置身份。 */
static uint8_t SafetyRuntimeIngressCandidate_ContextMatchesInput(
    const SafetyRuntimeOwnerCandidateContext *owner_context,
    const SafetyFixedFrequencyInputProjectionContext *input_context)
{
    return (uint8_t)(
        (owner_context->boot_incarnation_id ==
         input_context->boot_incarnation_id) &&
        (owner_context->safety_session_epoch_id ==
         input_context->safety_session_epoch_id) &&
        (owner_context->time_domain_id == input_context->time_domain_id) &&
        (owner_context->config_generation ==
         input_context->config_generation) &&
        (owner_context->config_crc32c == input_context->config_crc32c));
}

/* 以局部规范事件唯一一次推进 owner，只有提交结果才复制聚合输出。 */
static SafetyRuntimeIngressCandidateResult
SafetyRuntimeIngressCandidate_AdvanceOwner(
    const SafetyRuntimeOwnerCandidateContext *expected_owner_context,
    uint64_t expected_runtime_generation,
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetyRuntimeEvent *event,
    SafetyRuntimeOwnerCandidateAdvance *out_advance)
{
    SafetyRuntimeOwnerCandidateAdvance candidate = {0};
    SafetyRuntimeOwnerCandidateResult owner_result;
    SafetyRuntimeIngressCandidateResult result;

    owner_result = SafetyRuntimeOwnerCandidate_Tick(
        expected_owner_context,
        expected_runtime_generation,
        current_state,
        event,
        &candidate);
    result = SafetyRuntimeIngressCandidate_MapOwnerResult(owner_result);
    if ((result == SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_OK) ||
        (result ==
         SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED)) {
        (void)memcpy(out_advance, &candidate, sizeof(*out_advance));
    }

    return result;
}

/* 从同一配置身份构造启动事件，并把完整事件交给唯一 owner。 */
SafetyRuntimeIngressCandidateResult
SafetyRuntimeIngressCandidate_AdvanceStart(
    const SafetyRuntimeOwnerCandidateContext *expected_owner_context,
    uint64_t expected_runtime_generation,
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetySessionConfigCandidate *session_config,
    const SafetyResolvedTimingIdentityCandidate *expected_timing_identity,
    const SafetyRuntimeProjectionLimitsCandidate *limits,
    uint64_t now_ms,
    SafetyRuntimeOwnerCandidateAdvance *out_advance)
{
    const unsigned char
        *objects[SAFETY_RUNTIME_INGRESS_CANDIDATE_START_OBJECT_COUNT] = {
        (const unsigned char *)expected_owner_context,
        (const unsigned char *)current_state,
        (const unsigned char *)session_config,
        (const unsigned char *)expected_timing_identity,
        (const unsigned char *)limits,
        (const unsigned char *)out_advance};
    const size_t
        sizes[SAFETY_RUNTIME_INGRESS_CANDIDATE_START_OBJECT_COUNT] = {
        sizeof(*expected_owner_context),
        sizeof(*current_state),
        sizeof(*session_config),
        sizeof(*expected_timing_identity),
        sizeof(*limits),
        sizeof(*out_advance)};
    SafetyRuntimeOwnerCandidateContext context_copy;
    SafetyRuntimeOwnerCandidateState state_copy;
    SafetySessionConfigCandidate session_copy;
    SafetyResolvedTimingIdentityCandidate identity_copy;
    SafetyRuntimeProjectionLimitsCandidate limits_copy;
    SafetyRuntimeConfig runtime_config;
    SafetyRuntimeEvent event = {0};
    SafetyRuntimeProjectionCandidateResult projection_result;

    _Static_assert(
        (sizeof(objects) / sizeof(objects[0])) ==
            SAFETY_RUNTIME_INGRESS_CANDIDATE_START_OBJECT_COUNT,
        "runtime ingress start object array length changed");
    _Static_assert(
        (sizeof(sizes) / sizeof(sizes[0])) ==
            SAFETY_RUNTIME_INGRESS_CANDIDATE_START_OBJECT_COUNT,
        "runtime ingress start size array length changed");
    if (SafetyRuntimeIngressCandidate_ExternalObjectsOverlap(
            objects,
            sizes,
            SAFETY_RUNTIME_INGRESS_CANDIDATE_START_OBJECT_COUNT) != 0U) {
        return SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (out_advance == NULL) {
        return SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if ((expected_owner_context == NULL) || (current_state == NULL) ||
        (session_config == NULL) || (expected_timing_identity == NULL) ||
        (limits == NULL)) {
        (void)memset(out_advance, 0, sizeof(*out_advance));
        return SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memcpy(&context_copy, expected_owner_context, sizeof(context_copy));
    (void)memcpy(&state_copy, current_state, sizeof(state_copy));
    (void)memcpy(&session_copy, session_config, sizeof(session_copy));
    (void)memcpy(
        &identity_copy,
        expected_timing_identity,
        sizeof(identity_copy));
    (void)memcpy(&limits_copy, limits, sizeof(limits_copy));
    (void)memset(out_advance, 0, sizeof(*out_advance));

    projection_result = SafetyRuntimeProjectionCandidate_BuildConfig(
        &session_copy,
        &identity_copy,
        &limits_copy,
        &runtime_config);
    if (projection_result !=
        SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_OK) {
        return SafetyRuntimeIngressCandidate_MapProjectionFailure(
            projection_result);
    }
    if (SafetyRuntimeIngressCandidate_ContextMatchesSession(
            &context_copy, &session_copy) == 0U) {
        return SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_CONTEXT_MISMATCH;
    }

    event.type = SAFETY_RUNTIME_EVENT_START_ACCEPTED;
    event.now_ms = now_ms;
    event.start_config = runtime_config;
    return SafetyRuntimeIngressCandidate_AdvanceOwner(
        &context_copy,
        expected_runtime_generation,
        &state_copy,
        &event,
        out_advance);
}

/* 从同一上下文的完整输入构造样本事件，并把完整事件交给唯一 owner。 */
SafetyRuntimeIngressCandidateResult
SafetyRuntimeIngressCandidate_AdvanceSample(
    const SafetyRuntimeOwnerCandidateContext *expected_owner_context,
    uint64_t expected_runtime_generation,
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetyInputSnapshot *source_input,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    const SafetyPositionCoordinateCandidateValue *position_value,
    uint32_t expected_position_unit_contract_id,
    uint64_t now_ms,
    SafetyRuntimeIngressCandidateSampleAdvance *out_advance)
{
    const unsigned char
        *objects[SAFETY_RUNTIME_INGRESS_CANDIDATE_SAMPLE_OBJECT_COUNT] = {
        (const unsigned char *)expected_owner_context,
        (const unsigned char *)current_state,
        (const unsigned char *)source_input,
        (const unsigned char *)input_context,
        (const unsigned char *)position_contract,
        (const unsigned char *)position_value,
        (const unsigned char *)out_advance};
    const size_t
        sizes[SAFETY_RUNTIME_INGRESS_CANDIDATE_SAMPLE_OBJECT_COUNT] = {
        sizeof(*expected_owner_context),
        sizeof(*current_state),
        sizeof(*source_input),
        sizeof(*input_context),
        sizeof(*position_contract),
        sizeof(*position_value),
        sizeof(*out_advance)};
    SafetyRuntimeOwnerCandidateContext context_copy;
    SafetyRuntimeOwnerCandidateState state_copy;
    SafetyInputSnapshot input_copy;
    SafetyFixedFrequencyInputProjectionContext input_context_copy;
    SafetyPositionCoordinateCandidate contract_copy;
    SafetyPositionCoordinateCandidateValue position_copy;
    SafetyRuntimeSample runtime_sample;
    SafetyRuntimeEvent event = {0};
    SafetyRuntimeIngressCandidateSampleAdvance candidate;
    SafetyRuntimeOwnerCandidateActionTicket bound_ticket;
    SafetyRuntimeProjectionCandidateResult projection_result;
    SafetyRuntimeIngressCandidateResult result;

    _Static_assert(
        (sizeof(objects) / sizeof(objects[0])) ==
            SAFETY_RUNTIME_INGRESS_CANDIDATE_SAMPLE_OBJECT_COUNT,
        "runtime ingress sample object array length changed");
    _Static_assert(
        (sizeof(sizes) / sizeof(sizes[0])) ==
            SAFETY_RUNTIME_INGRESS_CANDIDATE_SAMPLE_OBJECT_COUNT,
        "runtime ingress sample size array length changed");
    if (SafetyRuntimeIngressCandidate_ExternalObjectsOverlap(
            objects,
            sizes,
            SAFETY_RUNTIME_INGRESS_CANDIDATE_SAMPLE_OBJECT_COUNT) != 0U) {
        return SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (out_advance == NULL) {
        return SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if ((expected_owner_context == NULL) || (current_state == NULL) ||
        (source_input == NULL) || (input_context == NULL) ||
        (position_contract == NULL) || (position_value == NULL)) {
        (void)memset(out_advance, 0, sizeof(*out_advance));
        return SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memcpy(&context_copy, expected_owner_context, sizeof(context_copy));
    (void)memcpy(&state_copy, current_state, sizeof(state_copy));
    (void)memcpy(&input_copy, source_input, sizeof(input_copy));
    (void)memcpy(
        &input_context_copy,
        input_context,
        sizeof(input_context_copy));
    (void)memcpy(&contract_copy, position_contract, sizeof(contract_copy));
    (void)memcpy(&position_copy, position_value, sizeof(position_copy));
    (void)memset(out_advance, 0, sizeof(*out_advance));

    projection_result = SafetyRuntimeProjectionCandidate_BuildSampleForContext(
        &input_copy,
        &input_context_copy,
        &contract_copy,
        &position_copy,
        expected_position_unit_contract_id,
        now_ms,
        &runtime_sample);
    if (projection_result !=
        SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_OK) {
        return SafetyRuntimeIngressCandidate_MapProjectionFailure(
            projection_result);
    }
    if (SafetyRuntimeIngressCandidate_ContextMatchesInput(
            &context_copy, &input_context_copy) == 0U) {
        return SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_CONTEXT_MISMATCH;
    }

    event.type = SAFETY_RUNTIME_EVENT_SAMPLE_READY;
    event.now_ms = now_ms;
    event.sample = runtime_sample;
    (void)memset(&candidate, 0, sizeof(candidate));
    result = SafetyRuntimeIngressCandidate_AdvanceOwner(
        &context_copy,
        expected_runtime_generation,
        &state_copy,
        &event,
        &candidate.owner_advance);
    if ((result != SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_OK) &&
        (result !=
         SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED)) {
        return result;
    }

    if ((candidate.owner_advance.observation.transition_valid > 1U) ||
        (candidate.owner_advance.observation.reserved_zero != 0U)) {
        return SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR;
    }
    if (candidate.owner_advance.observation.transition_valid != 0U) {
        candidate.observed_transition.transition =
            candidate.owner_advance.observation.transition;
        candidate.observed_transition.source_input_content_crc32c =
            input_copy.content_crc32c;
        candidate.observed_transition.source_input_content_crc32c_inverse =
            input_copy.content_crc32c_inverse;
        candidate.observed_transition_valid = 1U;
    }

    if (candidate.owner_advance.action.type ==
        SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) {
        if (SafetyRuntimeOwnerCandidate_BindResultInputEvidence(
                &candidate.owner_advance.next_state,
                &candidate.owner_advance.action_ticket,
                input_copy.content_crc32c,
                position_copy.value_crc32c,
                input_context_copy.consume_deadline_ms,
                &bound_ticket) == 0U) {
            return SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR;
        }
        candidate.owner_advance.action_ticket = bound_ticket;
    }

    (void)memcpy(out_advance, &candidate, sizeof(*out_advance));
    return result;
}
