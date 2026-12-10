/*
 * 模块职责：把 host-only SensorSafe 冻结观察薄映射到产品 Safety 唯一纯值投影。
 * 数据边界：不调用 SensorSafe Service、Monitor、UART 或全局状态，只复制调用方给出的单一值对象。
 * 权限边界：fake receipt 仅支持候选验证，不是会话、质量、读取或产品准入 authority。
 */
#include "safety_sensor_input_source_candidate.h"
#include "../../../Services/Safety/Internal/Core/safety_value_helpers_internal.h"

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

/* 把候选质量枚举机械映射到产品 Safety 内部合同。 */
static SafetySensorSourceQualityVerdict
SafetySensorInputSourceCandidate_MapQuality(
    SafetySensorInputSourceCandidateQualityVerdict quality_verdict)
{
    SafetySensorSourceQualityVerdict mapped_quality;

    switch (quality_verdict) {
        case SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_QUALITY_ACCEPTED:
            mapped_quality = SAFETY_SENSOR_SOURCE_QUALITY_ACCEPTED;
            break;
        case SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_QUALITY_REJECTED:
            mapped_quality = SAFETY_SENSOR_SOURCE_QUALITY_REJECTED;
            break;
        case SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_QUALITY_UNKNOWN:
        default:
            mapped_quality = SAFETY_SENSOR_SOURCE_QUALITY_UNKNOWN;
            break;
    }

    return mapped_quality;
}

/* 把产品投影结果逐项映射回既有 host-only 候选 ABI。 */
static SafetySensorInputSourceCandidateResult
SafetySensorInputSourceCandidate_MapResult(SafetySensorSourceResult result)
{
    SafetySensorInputSourceCandidateResult mapped_result;

    switch (result) {
        case SAFETY_SENSOR_SOURCE_RESULT_OK:
            mapped_result =
                SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_OK;
            break;
        case SAFETY_SENSOR_SOURCE_RESULT_MONITOR_REJECTED:
            mapped_result =
                SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_MONITOR_REJECTED;
            break;
        case SAFETY_SENSOR_SOURCE_RESULT_IDENTITY_MISMATCH:
            mapped_result =
                SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH;
            break;
        case SAFETY_SENSOR_SOURCE_RESULT_SNAPSHOT_INVALID:
            mapped_result =
                SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID;
            break;
        case SAFETY_SENSOR_SOURCE_RESULT_PAYLOAD_INVALID:
            mapped_result =
                SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_PAYLOAD_INVALID;
            break;
        case SAFETY_SENSOR_SOURCE_RESULT_QUALITY_REJECTED:
            mapped_result =
                SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_QUALITY_REJECTED;
            break;
        case SAFETY_SENSOR_SOURCE_RESULT_TIME_INVALID:
            mapped_result =
                SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID;
            break;
        case SAFETY_SENSOR_SOURCE_RESULT_INVALID_ARGUMENT:
        default:
            mapped_result =
                SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT;
            break;
    }

    return mapped_result;
}

/*
 * 函数用途：把冻结 SensorSafe 观察投影为 SafetyInputSensorSource。
 * 调用场景：host-only fake port 准备候选复合输入的传感器值时调用。
 * 关键约束：重叠先于内容访问拒绝；其它失败清零独立输出，完整校验只由产品函数执行。
 */
SafetySensorInputSourceCandidateResult
SafetySensorInputSourceCandidate_Project(
    const SafetySensorInputSourceCandidateObservation *observation,
    SafetyInputSensorSource *out_source)
{
    SafetySensorInputSourceCandidateObservation observation_copy;
    SafetySensorSourceObservation product_observation;
    SafetySensorSourceResult product_result;

    if (out_source == NULL) {
        return SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if ((observation != NULL) &&
        SafetyValue_ObjectsOverlap(
            (const unsigned char *)observation,
            sizeof(*observation),
            (const unsigned char *)out_source,
            sizeof(*out_source))) {
        return SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memset(out_source, 0, sizeof(*out_source));
    if (observation == NULL) {
        return SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    (void)memcpy(&observation_copy,
                 observation,
                 sizeof(observation_copy));
    (void)memset(&product_observation, 0, sizeof(product_observation));
    (void)memcpy(&product_observation.snapshot,
                 &observation_copy.snapshot,
                 sizeof(product_observation.snapshot));
    product_observation.receipt.monitor_result =
        observation_copy.receipt.monitor_result;
    product_observation.receipt.quality_verdict =
        SafetySensorInputSourceCandidate_MapQuality(
            observation_copy.receipt.quality_verdict);
    product_observation.receipt.boot_incarnation_id =
        observation_copy.receipt.boot_incarnation_id;
    product_observation.receipt.safety_session_epoch_id =
        observation_copy.receipt.safety_session_epoch_id;
    product_observation.receipt.expected_session_id =
        observation_copy.receipt.expected_session_id;
    product_observation.receipt.observed_at_ms =
        observation_copy.receipt.observed_at_ms;
    product_observation.receipt.time_domain_id =
        observation_copy.receipt.time_domain_id;
    product_observation.receipt.generation_before =
        observation_copy.receipt.generation_before;
    product_observation.receipt.generation_after =
        observation_copy.receipt.generation_after;
    product_observation.receipt.value_receipt_tag =
        observation_copy.receipt.value_receipt_tag;
    product_observation.receipt.expected_profile_config_crc32 =
        observation_copy.receipt.expected_profile_config_crc32;
    product_observation.receipt.expected_safety_param_crc32 =
        observation_copy.receipt.expected_safety_param_crc32;
    (void)memcpy(&product_observation.receipt.expected_profile_key,
                 &observation_copy.receipt.expected_profile_key,
                 sizeof(product_observation.receipt.expected_profile_key));
    product_observation.receipt.expected_source_address =
        observation_copy.receipt.expected_source_address;
    product_observation.receipt.reserved0[0] =
        observation_copy.receipt.reserved0[0];
    product_observation.receipt.reserved0[1] =
        observation_copy.receipt.reserved0[1];
    product_observation.receipt.reserved0[2] =
        observation_copy.receipt.reserved0[2];

    product_result = SafetySensorSource_Project(
        &product_observation,
        out_source);
    return SafetySensorInputSourceCandidate_MapResult(product_result);
}
