/*
 * 模块职责：把 host-only 安全位置观察薄映射到产品 Safety 唯一纯值投影。
 * 数据边界：只消费调用方提供的单一值对象，不调用位置服务、硬件接口或普通测量路径。
 * 权限边界：本实现仅形成候选主机证据，不授予 production admission、arm 或发布权限。
 */
#include "safety_position_input_source_candidate.h"
#include "../../../Services/Safety/Internal/Core/safety_value_helpers_internal.h"

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

/* 把候选有效性枚举机械映射到产品 Safety 内部合同。 */
static SafetyPositionSourceValidity
SafetyPositionInputSourceCandidate_MapValidity(
    SafetyPositionInputSourceCandidateValidity validity)
{
    SafetyPositionSourceValidity mapped_validity;

    switch (validity) {
        case SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_VALIDITY_ACCEPTED:
            mapped_validity = SAFETY_POSITION_SOURCE_VALIDITY_ACCEPTED;
            break;
        case SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_VALIDITY_REJECTED:
            mapped_validity = SAFETY_POSITION_SOURCE_VALIDITY_REJECTED;
            break;
        case SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_VALIDITY_UNKNOWN:
        default:
            mapped_validity = SAFETY_POSITION_SOURCE_VALIDITY_UNKNOWN;
            break;
    }

    return mapped_validity;
}

/* 把产品投影结果逐项映射回既有 host-only 候选 ABI。 */
static SafetyPositionInputSourceCandidateResult
SafetyPositionInputSourceCandidate_MapResult(
    SafetyPositionSourceResult result)
{
    SafetyPositionInputSourceCandidateResult mapped_result;

    switch (result) {
        case SAFETY_POSITION_SOURCE_RESULT_OK:
            mapped_result = SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_OK;
            break;
        case SAFETY_POSITION_SOURCE_RESULT_IDENTITY_INVALID:
            mapped_result =
                SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_INVALID;
            break;
        case SAFETY_POSITION_SOURCE_RESULT_SOURCE_MISMATCH:
            mapped_result =
                SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_SOURCE_MISMATCH;
            break;
        case SAFETY_POSITION_SOURCE_RESULT_GENERATION_INVALID:
            mapped_result =
                SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_GENERATION_INVALID;
            break;
        case SAFETY_POSITION_SOURCE_RESULT_RECEIPT_TAG_INVALID:
            mapped_result =
                SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_TAG_INVALID;
            break;
        case SAFETY_POSITION_SOURCE_RESULT_VALIDITY_REJECTED:
            mapped_result =
                SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_VALIDITY_REJECTED;
            break;
        case SAFETY_POSITION_SOURCE_RESULT_RESERVED_INVALID:
            mapped_result =
                SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_RESERVED_INVALID;
            break;
        case SAFETY_POSITION_SOURCE_RESULT_TIME_INVALID:
            mapped_result =
                SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID;
            break;
        case SAFETY_POSITION_SOURCE_RESULT_INVALID_ARGUMENT:
        default:
            mapped_result =
                SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT;
            break;
    }

    return mapped_result;
}

/*
 * 函数用途：把冻结安全位置观察投影为 SafetyInputPositionSource。
 * 调用场景：host-only fake port 为候选复合输入准备独立安全位置值时调用。
 * 关键约束：重叠先于内容访问拒绝；其它失败清零独立输出，成功才整体提交。
 */
SafetyPositionInputSourceCandidateResult
SafetyPositionInputSourceCandidate_Project(
    const SafetyPositionInputSourceCandidateObservation *observation,
    SafetyInputPositionSource *out_source)
{
    SafetyPositionInputSourceCandidateObservation observation_copy;
    SafetyPositionSourceObservation product_observation;
    SafetyPositionSourceResult product_result;

    if (out_source == NULL) {
        return SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if ((observation != NULL) &&
        SafetyValue_ObjectsOverlap(
            (const unsigned char *)observation,
            sizeof(*observation),
            (const unsigned char *)out_source,
            sizeof(*out_source))) {
        return SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memset(out_source, 0, sizeof(*out_source));
    if (observation == NULL) {
        return SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    (void)memcpy(&observation_copy,
                 observation,
                 sizeof(observation_copy));

    product_observation.boot_incarnation_id =
        observation_copy.boot_incarnation_id;
    product_observation.safety_session_epoch_id =
        observation_copy.safety_session_epoch_id;
    product_observation.actual_position_source_identity =
        observation_copy.actual_position_source_identity;
    product_observation.expected_position_source_identity =
        observation_copy.expected_position_source_identity;
    product_observation.capture_time_ms = observation_copy.capture_time_ms;
    product_observation.observed_at_ms = observation_copy.observed_at_ms;
    product_observation.expire_time_ms = observation_copy.expire_time_ms;
    product_observation.validity =
        SafetyPositionInputSourceCandidate_MapValidity(
            observation_copy.validity);
    product_observation.time_domain_id = observation_copy.time_domain_id;
    product_observation.generation_before = observation_copy.generation_before;
    product_observation.generation_after = observation_copy.generation_after;
    product_observation.value_receipt_tag = observation_copy.value_receipt_tag;
    product_observation.position_raw_count = observation_copy.position_raw_count;
    product_observation.reserved_zero[0] = observation_copy.reserved_zero[0];
    product_observation.reserved_zero[1] = observation_copy.reserved_zero[1];

    product_result = SafetyPositionSource_Project(
        &product_observation,
        out_source);
    return SafetyPositionInputSourceCandidate_MapResult(product_result);
}
