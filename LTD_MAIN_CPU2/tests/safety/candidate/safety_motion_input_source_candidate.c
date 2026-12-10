/*
 * 模块职责：把 host-only 冻结运动观察薄映射到产品 Safety 唯一纯值投影。
 * 数据边界：不调用运动控制、硬件或全局状态，只复制调用方给出的单一值对象。
 * 权限边界：fake receipt 仅支持候选验证，不是动作接受、动作应用或运动事实 authority。
 */
#include "safety_motion_input_source_candidate.h"
#include "../../../Services/Safety/Internal/Core/safety_value_helpers_internal.h"

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

/* 把候选有效性枚举机械映射到产品 Safety 内部合同。 */
static SafetyMotionSourceValidity
SafetyMotionInputSourceCandidate_MapValidity(
    SafetyMotionInputSourceCandidateValidity validity)
{
    SafetyMotionSourceValidity mapped_validity;

    switch (validity) {
        case SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_VALIDITY_ACCEPTED:
            mapped_validity = SAFETY_MOTION_SOURCE_VALIDITY_ACCEPTED;
            break;
        case SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_VALIDITY_REJECTED:
            mapped_validity = SAFETY_MOTION_SOURCE_VALIDITY_REJECTED;
            break;
        case SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_VALIDITY_UNKNOWN:
        default:
            mapped_validity = SAFETY_MOTION_SOURCE_VALIDITY_UNKNOWN;
            break;
    }

    return mapped_validity;
}

/* 把产品投影结果逐项映射回既有 host-only 候选 ABI。 */
static SafetyMotionInputSourceCandidateResult
SafetyMotionInputSourceCandidate_MapResult(SafetyMotionSourceResult result)
{
    SafetyMotionInputSourceCandidateResult mapped_result;

    switch (result) {
        case SAFETY_MOTION_SOURCE_RESULT_OK:
            mapped_result = SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_OK;
            break;
        case SAFETY_MOTION_SOURCE_RESULT_OBSERVATION_INVALID:
            mapped_result =
                SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_OBSERVATION_INVALID;
            break;
        case SAFETY_MOTION_SOURCE_RESULT_IDENTITY_MISMATCH:
            mapped_result =
                SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH;
            break;
        case SAFETY_MOTION_SOURCE_RESULT_SOURCE_MISMATCH:
            mapped_result =
                SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_SOURCE_MISMATCH;
            break;
        case SAFETY_MOTION_SOURCE_RESULT_GENERATION_INVALID:
            mapped_result =
                SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_GENERATION_INVALID;
            break;
        case SAFETY_MOTION_SOURCE_RESULT_RECEIPT_INVALID:
            mapped_result =
                SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_INVALID;
            break;
        case SAFETY_MOTION_SOURCE_RESULT_VALIDITY_REJECTED:
            mapped_result =
                SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_VALIDITY_REJECTED;
            break;
        case SAFETY_MOTION_SOURCE_RESULT_TIME_INVALID:
            mapped_result =
                SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID;
            break;
        case SAFETY_MOTION_SOURCE_RESULT_MOTION_INVALID:
            mapped_result =
                SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_MOTION_INVALID;
            break;
        case SAFETY_MOTION_SOURCE_RESULT_INVALID_ARGUMENT:
        default:
            mapped_result =
                SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT;
            break;
    }

    return mapped_result;
}

/*
 * 函数用途：把冻结运动观察投影为 SafetyInputMotionSource。
 * 调用场景：host-only fake port 准备候选复合输入的运动事实时调用。
 * 关键约束：重叠先于内容访问拒绝；其它失败清零独立输出，成功才整体提交。
 */
SafetyMotionInputSourceCandidateResult
SafetyMotionInputSourceCandidate_Project(
    const SafetyMotionInputSourceCandidateObservation *observation,
    SafetyInputMotionSource *out_source)
{
    SafetyMotionInputSourceCandidateObservation observation_copy;
    SafetyMotionSourceObservation product_observation;
    SafetyMotionSourceResult product_result;

    if (out_source == NULL) {
        return SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if ((observation != NULL) &&
        SafetyValue_ObjectsOverlap(
            (const unsigned char *)observation,
            sizeof(*observation),
            (const unsigned char *)out_source,
            sizeof(*out_source))) {
        return SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memset(out_source, 0, sizeof(*out_source));
    if (observation == NULL) {
        return SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    (void)memcpy(&observation_copy,
                 observation,
                 sizeof(observation_copy));

    product_observation.boot_incarnation_id =
        observation_copy.boot_incarnation_id;
    product_observation.safety_session_epoch_id =
        observation_copy.safety_session_epoch_id;
    product_observation.actual_motion_source_identity =
        observation_copy.actual_motion_source_identity;
    product_observation.expected_motion_source_identity =
        observation_copy.expected_motion_source_identity;
    product_observation.capture_time_ms = observation_copy.capture_time_ms;
    product_observation.observed_at_ms = observation_copy.observed_at_ms;
    product_observation.expire_time_ms = observation_copy.expire_time_ms;
    product_observation.time_domain_id = observation_copy.time_domain_id;
    product_observation.generation_before = observation_copy.generation_before;
    product_observation.generation_after = observation_copy.generation_after;
    product_observation.fact_receipt_tag = observation_copy.fact_receipt_tag;
    product_observation.accepted_action_receipt_tag =
        observation_copy.accepted_action_receipt_tag;
    product_observation.applied_action_receipt_tag =
        observation_copy.applied_action_receipt_tag;
    product_observation.expected_accepted_action_receipt_tag =
        observation_copy.expected_accepted_action_receipt_tag;
    product_observation.expected_applied_action_receipt_tag =
        observation_copy.expected_applied_action_receipt_tag;
    product_observation.validity =
        SafetyMotionInputSourceCandidate_MapValidity(
            observation_copy.validity);
    product_observation.actual_direction = observation_copy.actual_direction;
    product_observation.actual_speed_x100 = observation_copy.actual_speed_x100;
    product_observation.reserved0 = observation_copy.reserved0;

    product_result = SafetyMotionSource_Project(
        &product_observation,
        out_source);
    return SafetyMotionInputSourceCandidate_MapResult(product_result);
}
