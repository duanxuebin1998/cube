/*
 * 模块职责：实现安全会话配置和复合输入到运行核值对象的主机候选投影。
 * 数据边界：全部输入先复制到局部对象，成功时才一次性发布配置或样本。
 * 权限边界：本模块不调用 SafetyRuntime_Tick，不访问硬件，也不授予产品运行权限。
 */
#include "safety_runtime_projection_candidate.h"
#include "../../../Services/Safety/Internal/Core/safety_value_helpers_internal.h"

#include "safety_position_input_binding_candidate.h"

#include <stddef.h>
#include <string.h>

/* BuildConfig 的四个对象必须两两独立，避免清零输出破坏尚未读取的输入。 */
static uint8_t SafetyRuntimeProjectionCandidate_ConfigObjectsOverlap(
    const SafetySessionConfigCandidate *session_config,
    const SafetyResolvedTimingIdentityCandidate *expected_timing_identity,
    const SafetyRuntimeProjectionLimitsCandidate *limits,
    const SafetyRuntimeConfig *out_config)
{
    uint8_t overlaps = 0U;

    overlaps = (uint8_t)(overlaps | SafetyValue_NonNullObjectsOverlap(
        (const unsigned char *)session_config,
        sizeof(*session_config),
        (const unsigned char *)expected_timing_identity,
        sizeof(*expected_timing_identity)));
    overlaps = (uint8_t)(overlaps | SafetyValue_NonNullObjectsOverlap(
        (const unsigned char *)session_config,
        sizeof(*session_config),
        (const unsigned char *)limits,
        sizeof(*limits)));
    overlaps = (uint8_t)(overlaps | SafetyValue_NonNullObjectsOverlap(
        (const unsigned char *)session_config,
        sizeof(*session_config),
        (const unsigned char *)out_config,
        sizeof(*out_config)));
    overlaps = (uint8_t)(overlaps | SafetyValue_NonNullObjectsOverlap(
        (const unsigned char *)expected_timing_identity,
        sizeof(*expected_timing_identity),
        (const unsigned char *)limits,
        sizeof(*limits)));
    overlaps = (uint8_t)(overlaps | SafetyValue_NonNullObjectsOverlap(
        (const unsigned char *)expected_timing_identity,
        sizeof(*expected_timing_identity),
        (const unsigned char *)out_config,
        sizeof(*out_config)));
    overlaps = (uint8_t)(overlaps | SafetyValue_NonNullObjectsOverlap(
        (const unsigned char *)limits,
        sizeof(*limits),
        (const unsigned char *)out_config,
        sizeof(*out_config)));

    return overlaps;
}

/* BuildSampleForContext 的五个对象必须两两独立。 */
static uint8_t SafetyRuntimeProjectionCandidate_SampleObjectsOverlap(
    const SafetyInputSnapshot *source_input,
    const SafetyFixedFrequencyInputProjectionContext *expected_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    const SafetyPositionCoordinateCandidateValue *position_value,
    const SafetyRuntimeSample *out_sample)
{
    const unsigned char *objects[5] = {
        (const unsigned char *)source_input,
        (const unsigned char *)expected_context,
        (const unsigned char *)position_contract,
        (const unsigned char *)position_value,
        (const unsigned char *)out_sample};
    const size_t sizes[5] = {
        sizeof(*source_input),
        sizeof(*expected_context),
        sizeof(*position_contract),
        sizeof(*position_value),
        sizeof(*out_sample)};
    size_t first_index;
    size_t second_index;
    uint8_t overlaps = 0U;

    for (first_index = 0U; first_index < 5U; first_index++) {
        for (second_index = first_index + 1U;
             second_index < 5U;
             second_index++) {
            overlaps = (uint8_t)(overlaps | SafetyValue_NonNullObjectsOverlap(
                    objects[first_index],
                    sizes[first_index],
                    objects[second_index],
                    sizes[second_index]));
        }
    }

    return overlaps;
}

/* 按消费时刻重新计算一路输入年龄，防止排队延迟在投影中丢失。 */
static uint8_t SafetyRuntimeProjectionCandidate_GetCurrentAge(
    uint64_t source_time_ms,
    uint32_t maximum_age_ms,
    uint64_t now_ms,
    uint32_t *out_age_ms)
{
    uint64_t age_ms;
    uint8_t is_valid = 0U;

    if (now_ms >= source_time_ms) {
        age_ms = now_ms - source_time_ms;
        if ((age_ms <= (uint64_t)UINT32_MAX) &&
            (age_ms <= (uint64_t)maximum_age_ms)) {
            if (out_age_ms != NULL) {
                *out_age_ms = (uint32_t)age_ms;
            }
            is_valid = 1U;
        }
    }

    return is_valid;
}

/*
 * 把会话纯值按唯一字段来源投影为运行核配置。
 * sample timeout 取已解析报告/检测限制，result timeout 取配置搜索期限。
 */
SafetyRuntimeProjectionCandidateResult
SafetyRuntimeProjectionCandidate_BuildConfig(
    const SafetySessionConfigCandidate *session_config,
    const SafetyResolvedTimingIdentityCandidate *expected_timing_identity,
    const SafetyRuntimeProjectionLimitsCandidate *limits,
    SafetyRuntimeConfig *out_config)
{
    SafetySessionConfigCandidate session_copy;
    SafetyResolvedTimingIdentityCandidate identity_copy;
    SafetyRuntimeProjectionLimitsCandidate limits_copy;
    SafetyRuntimeConfig candidate = {0};

    if (SafetyRuntimeProjectionCandidate_ConfigObjectsOverlap(
            session_config,
            expected_timing_identity,
            limits,
            out_config) != 0U) {
        return SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (out_config == NULL) {
        return SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if ((session_config == NULL) ||
        (expected_timing_identity == NULL) ||
        (limits == NULL)) {
        (void)memset(out_config, 0, sizeof(*out_config));
        return SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memcpy(&session_copy, session_config, sizeof(session_copy));
    (void)memcpy(
        &identity_copy,
        expected_timing_identity,
        sizeof(identity_copy));
    (void)memcpy(&limits_copy, limits, sizeof(limits_copy));
    (void)memset(out_config, 0, sizeof(*out_config));

    if (!SafetySessionConfigCandidate_IsValidForIdentity(
            &session_copy,
            &identity_copy)) {
        return
            SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_SESSION_CONFIG_INVALID;
    }
    if ((session_copy.config_snapshot.position_min_01mm >
         (uint32_t)INT32_MAX) ||
        (session_copy.config_snapshot.position_max_01mm >
         (uint32_t)INT32_MAX)) {
        return
            SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_RUNTIME_CONFIG_INVALID;
    }

    candidate.fixed_frequency = session_copy.fixed_frequency;
    candidate.action_timeout_ms = limits_copy.action_timeout_ms;
    candidate.sample_timeout_ms = session_copy.resolved_timing_constraints
                                      .max_report_or_detection_ms;
    candidate.result_timeout_ms =
        session_copy.config_snapshot.search_timeout_ms;
    candidate.maximum_sample_age_ms = session_copy.resolved_timing_constraints
                                          .sensor_input_max_age_ms;
    candidate.maximum_sample_counter_delta =
        limits_copy.maximum_sample_counter_delta;
    candidate.minimum_position_01mm =
        (int32_t)session_copy.config_snapshot.position_min_01mm;
    candidate.maximum_position_01mm =
        (int32_t)session_copy.config_snapshot.position_max_01mm;

    if (SafetyRuntime_IsConfigValid(&candidate) == 0U) {
        return
            SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_RUNTIME_CONFIG_INVALID;
    }

    (void)memcpy(out_config, &candidate, sizeof(*out_config));
    return SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_OK;
}

/*
 * 把复合输入投影为运行核样本；被运行核 ABI 丢弃的信息必须在此处先完成时效检查。
 */
SafetyRuntimeProjectionCandidateResult
SafetyRuntimeProjectionCandidate_BuildSampleForContext(
    const SafetyInputSnapshot *source_input,
    const SafetyFixedFrequencyInputProjectionContext *expected_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    const SafetyPositionCoordinateCandidateValue *position_value,
    uint32_t expected_position_unit_contract_id,
    uint64_t now_ms,
    SafetyRuntimeSample *out_sample)
{
    SafetyInputSnapshot input_copy;
    SafetyFixedFrequencyInputProjectionContext context_copy;
    SafetyPositionCoordinateCandidate contract_copy;
    SafetyPositionCoordinateCandidateValue position_copy;
    SafetyFixedFrequencyInput fixed_frequency_input;
    SafetyFixedFrequencyInputProjectionResult input_result;
    SafetyPositionCoordinateCandidateResult position_result;
    SafetyRuntimeSample candidate = {0};
    uint32_t sensor_age_ms = 0U;
    uint8_t sensor_age_valid;
    uint8_t position_age_valid;
    uint8_t motion_age_valid;

    if (SafetyRuntimeProjectionCandidate_SampleObjectsOverlap(
            source_input,
            expected_context,
            position_contract,
            position_value,
            out_sample) != 0U) {
        return SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (out_sample == NULL) {
        return SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if ((source_input == NULL) || (expected_context == NULL) ||
        (position_contract == NULL) || (position_value == NULL)) {
        (void)memset(out_sample, 0, sizeof(*out_sample));
        return SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memcpy(&input_copy, source_input, sizeof(input_copy));
    (void)memcpy(&context_copy, expected_context, sizeof(context_copy));
    (void)memcpy(&contract_copy, position_contract, sizeof(contract_copy));
    (void)memcpy(&position_copy, position_value, sizeof(position_copy));
    (void)memset(out_sample, 0, sizeof(*out_sample));

    input_result = SafetyFixedFrequencyInputProjection_BuildForContext(
        &input_copy,
        &context_copy,
        now_ms,
        &fixed_frequency_input);
    if (input_result ==
        SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_SOURCE_INVALID) {
        return SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_INPUT_INVALID;
    }
    if (input_result ==
        SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_CONTEXT_MISMATCH) {
        return SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_CONTEXT_MISMATCH;
    }
    if (input_result ==
        SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_TIME_INVALID) {
        return SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_TIME_INVALID;
    }
    if (input_result != SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK) {
        return SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    sensor_age_valid = SafetyRuntimeProjectionCandidate_GetCurrentAge(
        input_copy.sensor_sample_time_ms,
        input_copy.sensor_input_max_age_ms,
        now_ms,
        &sensor_age_ms);
    position_age_valid = SafetyRuntimeProjectionCandidate_GetCurrentAge(
        input_copy.position_capture_time_ms,
        input_copy.position_max_age_ms,
        now_ms,
        NULL);
    motion_age_valid = SafetyRuntimeProjectionCandidate_GetCurrentAge(
        input_copy.motion_capture_time_ms,
        input_copy.motion_max_age_ms,
        now_ms,
        NULL);
    if ((sensor_age_valid == 0U) || (position_age_valid == 0U) ||
        (motion_age_valid == 0U) ||
        ((input_copy.post_stop_required != 0U) &&
         (now_ms >= input_copy.post_stop_input_deadline_ms))) {
        return SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_TIME_INVALID;
    }

    if (!SafetyPositionInputBindingCandidate_ValueMatchesSnapshot(
            &input_copy,
            &contract_copy,
            &position_copy)) {
        return SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_POSITION_INVALID;
    }
    position_result =
        SafetyPositionCoordinateCandidate_NarrowEngineeringValueToInt32(
            &contract_copy,
            &position_copy,
            expected_position_unit_contract_id,
            &candidate.position_01mm);
    if (position_result != SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK) {
        return SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_POSITION_INVALID;
    }
    if ((fixed_frequency_input.current_frequency_hz_x1000 == 0U) ||
        (fixed_frequency_input.sample_counter == 0U) ||
        (fixed_frequency_input.sample_counter == UINT32_MAX)) {
        return SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_INPUT_INVALID;
    }

    candidate.frequency_hz_x1000 =
        fixed_frequency_input.current_frequency_hz_x1000;
    candidate.sample_counter = fixed_frequency_input.sample_counter;
    candidate.data_age_ms = sensor_age_ms;
    candidate.quality_ok = 1U;
    (void)memcpy(out_sample, &candidate, sizeof(*out_sample));
    return SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_OK;
}
