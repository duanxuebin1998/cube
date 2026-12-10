/*
 * 模块职责：实现当前安全上下文约束下的方式 5 纯算法输入产品私有投影。
 * 数据边界：绑定会话、配置、时域和消费期限后，只复制频率、样本序号和实际方向。
 * 权限边界：时间和上下文均由调用方按值传入；本模块不签发 receipt、permit 或结果授权。
 */
#include <stdint.h>
#include "../Internal/Input/safety_fixed_frequency_input_internal.h"
#include "../Internal/Core/safety_value_helpers_internal.h"
#include "../Internal/Core/safety_deadline_internal.h"

#include <stddef.h>
#include <string.h>
#include "conditional_logic.h"

/*
 * 函数用途：从复合安全输入投影方式 5 纯算法所需的三个输入字段。
 * 调用场景：运行核把同一会话、配置和样本上下文交给控制核前调用。
 * 关键约束：先复制并复核完整来源，不保留指针且不读取普通运行态。
 */
SafetyFixedFrequencyInputProjectionResult
SafetyFixedFrequencyInputProjection_BuildForContext(
    const SafetyInputSnapshot *source_input,
    const SafetyFixedFrequencyInputProjectionContext *expected_context,
    uint64_t now_ms,
    SafetyFixedFrequencyInput *out_input)
{
    SafetyInputSnapshot source_copy;
    SafetyFixedFrequencyInputProjectionContext expected_copy;
    SafetyFixedFrequencyInput projection;
    SafetyFixedFrequencyInputProjectionResult result =
        SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT;
    uint8_t objects_overlap = 0U;
    uint8_t direction_is_valid = 0U;

    if (out_input != NULL) {
        if ((source_input != NULL) && (expected_context != NULL)) {
            /* 此前累计值固定为零，首次直接保存检查结果。 */
            objects_overlap =
                (SafetyValue_ObjectsOverlap(
                    (const uint8_t *)source_input,
                    sizeof(*source_input),
                    (const uint8_t *)expected_context,
                    sizeof(*expected_context))) ? 1U : 0U;
        }
        if (source_input != NULL) {
            objects_overlap |=
                (uint8_t)((SafetyValue_ObjectsOverlap(
                    (const uint8_t *)source_input,
                    sizeof(*source_input),
                    (const uint8_t *)out_input,
                    sizeof(*out_input))) ? 1U : 0U);
        }
        if (expected_context != NULL) {
            objects_overlap |=
                (uint8_t)((SafetyValue_ObjectsOverlap(
                    (const uint8_t *)expected_context,
                    sizeof(*expected_context),
                    (const uint8_t *)out_input,
                    sizeof(*out_input))) ? 1U : 0U);
        }
        if (objects_overlap == 0U) {
            (void)memset(out_input, 0, sizeof(*out_input));
            if ((source_input != NULL) && (expected_context != NULL)) {
                (void)memcpy(
                    &source_copy, source_input, sizeof(source_copy));
                (void)memcpy(
                    &expected_copy, expected_context, sizeof(expected_copy));
                if (!SafetyInputSnapshot_IsValid(&source_copy)) {
                    result =
                        SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_SOURCE_INVALID;
                } else if (
                    (source_copy.boot_incarnation_id !=
                     expected_copy.boot_incarnation_id) ||
                    (source_copy.safety_session_epoch_id !=
                     expected_copy.safety_session_epoch_id) ||
                    (source_copy.time_domain_id !=
                     expected_copy.time_domain_id) ||
                    (source_copy.config_generation !=
                     expected_copy.config_generation) ||
                    (source_copy.config_crc32c !=
                     expected_copy.config_crc32c)) {
                    result =
                        SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_CONTEXT_MISMATCH;
                } else if (
                    ((
                        (now_ms < source_copy.assembled_at_ms)) ? 1 : ((
                        (SafetyDeadline_BothTimesAreBefore(
                             source_copy.assembled_at_ms,
                             now_ms,
                             expected_copy.consume_deadline_ms) == 0U)) ? 1 : 0))) {
                    result =
                        SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_TIME_INVALID;
                } else {
                    (void)memset(&projection, 0, sizeof(projection));
                    projection.current_frequency_hz_x1000 =
                        source_copy.frequency_hz_x1000;
                    projection.sample_counter =
                        source_copy.sensor_sample_counter;
                    switch (source_copy.motion_direction) {
                    case (uint32_t)SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED:
                        projection.active_direction =
                            SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
                        direction_is_valid = 1U;
                        break;
                    case (uint32_t)SAFETY_FIXED_FREQUENCY_DIRECTION_UP:
                        projection.active_direction =
                            SAFETY_FIXED_FREQUENCY_DIRECTION_UP;
                        direction_is_valid = 1U;
                        break;
                    case (uint32_t)SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN:
                        projection.active_direction =
                            SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN;
                        direction_is_valid = 1U;
                        break;
                    default:
                        direction_is_valid = 0U;
                        break;
                    }
                    if (direction_is_valid != 0U) {
                        (void)memcpy(
                            out_input, &projection, sizeof(*out_input));
                        result =
                            SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK;
                    } else {
                        result =
                            SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_SOURCE_INVALID;
                    }
                }
            }
        }
    }

    return result;
}
