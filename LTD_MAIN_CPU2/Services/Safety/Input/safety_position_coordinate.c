/*
 * 模块职责：按固定纯值合同把 raw 位置计数换算为工程坐标。
 * 算术边界：先扩宽 raw 差值，再以受检无符号 64 位乘除和有符号加法完成换算。
 * 集成边界：本模块不读取参数、位置端口或硬件，不选择来源，也不签发 authority、receipt 或 permit。
 */
#include "../Public/safety_position_coordinate.h"
#include "../Internal/Core/safety_value_helpers_internal.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* int64_t 最小值对应的无符号幅值。 */
#define SAFETY_POSITION_COORDINATE_NEGATIVE_LIMIT_MAGNITUDE \
    (UINT64_C(1) << 63U)

/*
 * 函数用途：判断坐标换算合同与输出对象是否存在任意字节重叠。
 * 调用场景：坐标换算在首次读取输入或清零输出之前调用。
 * 关键约束：固定遍历两个对象表示且只比较有效字符地址，不读取对象内容。
 */
static uint8_t SafetyPositionCoordinate_ObjectsOverlap(
    const SafetyPositionCoordinateConversion *conversion,
    const int64_t *engineering_value)
{
    return (SafetyValue_ObjectsOverlap((const uint8_t *)conversion, sizeof(*conversion),
        (const uint8_t *)engineering_value, sizeof(*engineering_value))) ? 1U : 0U;
}

/*
 * 函数用途：按固定合同执行全整数坐标换算。
 * 调用场景：安全位置合同校验和逐样本换算，以及相同语义的普通测量复用。
 * 关键约束：最近值舍入的精确半值远离零；任何乘法或有符号加法不可表示时失败。
 */
SafetyPositionCoordinateResult SafetyPositionCoordinate_Convert(
    const SafetyPositionCoordinateConversion *conversion,
    int32_t raw_count,
    int64_t *out_engineering_value)
{
    int64_t delta_raw;
    uint64_t delta_magnitude;
    uint64_t product;
    uint64_t rounded_magnitude;
    uint64_t division_remainder;
    uint64_t denominator;
    uint64_t half_threshold;
    bool negative;

    if (out_engineering_value == NULL) {
        return SAFETY_POSITION_COORDINATE_RESULT_INVALID_ARGUMENT;
    }
    if ((conversion != NULL) &&
        (SafetyPositionCoordinate_ObjectsOverlap(
             conversion, out_engineering_value) != 0U)) {
        return SAFETY_POSITION_COORDINATE_RESULT_INVALID_ARGUMENT;
    }
    *out_engineering_value = INT64_C(0);
    if (conversion == NULL) {
        return SAFETY_POSITION_COORDINATE_RESULT_INVALID_ARGUMENT;
    }
    if (((conversion->polarity !=
          (int32_t)SAFETY_POSITION_COORDINATE_POLARITY_OPPOSITE) &&
         (conversion->polarity !=
          (int32_t)SAFETY_POSITION_COORDINATE_POLARITY_SAME)) ||
        (conversion->scale_numerator == 0U) ||
        (conversion->scale_denominator == 0U) ||
        (conversion->rounding_rule !=
         (uint32_t)
             SAFETY_POSITION_COORDINATE_ROUND_NEAREST_TIES_AWAY)) {
        return SAFETY_POSITION_COORDINATE_RESULT_INVALID_CONVERSION;
    }

    delta_raw = (int64_t)raw_count -
                (int64_t)conversion->raw_baseline_count;
    negative = delta_raw < INT64_C(0);
    delta_magnitude = negative ? (uint64_t)(-delta_raw) :
                                 (uint64_t)delta_raw;
    if (delta_magnitude >
        (UINT64_MAX / (uint64_t)conversion->scale_numerator)) {
        return SAFETY_POSITION_COORDINATE_RESULT_ARITHMETIC_OVERFLOW;
    }

    product = delta_magnitude *
              (uint64_t)conversion->scale_numerator;
    denominator = (uint64_t)conversion->scale_denominator;
    rounded_magnitude = product / denominator;
    division_remainder = product % denominator;
    half_threshold = (denominator / UINT64_C(2)) +
                     (denominator % UINT64_C(2));
    if (division_remainder >= half_threshold) {
        if (rounded_magnitude == UINT64_MAX) {
            return SAFETY_POSITION_COORDINATE_RESULT_ARITHMETIC_OVERFLOW;
        }
        rounded_magnitude++;
    }

    if ((conversion->polarity ==
         (int32_t)SAFETY_POSITION_COORDINATE_POLARITY_OPPOSITE) &&
        (rounded_magnitude != UINT64_C(0))) {
        negative = !negative;
    }

    if (!negative) {
        int64_t positive_delta;

        if (rounded_magnitude > (uint64_t)INT64_MAX) {
            return SAFETY_POSITION_COORDINATE_RESULT_ARITHMETIC_OVERFLOW;
        }
        positive_delta = (int64_t)rounded_magnitude;
        if (conversion->engineering_origin >
            (INT64_MAX - positive_delta)) {
            return SAFETY_POSITION_COORDINATE_RESULT_ARITHMETIC_OVERFLOW;
        }
        *out_engineering_value =
            conversion->engineering_origin + positive_delta;
    } else if (rounded_magnitude ==
               SAFETY_POSITION_COORDINATE_NEGATIVE_LIMIT_MAGNITUDE) {
        if (conversion->engineering_origin < INT64_C(0)) {
            return SAFETY_POSITION_COORDINATE_RESULT_ARITHMETIC_OVERFLOW;
        }
        *out_engineering_value =
            INT64_MIN + conversion->engineering_origin;
    } else {
        int64_t negative_delta;

        if (rounded_magnitude > (uint64_t)INT64_MAX) {
            return SAFETY_POSITION_COORDINATE_RESULT_ARITHMETIC_OVERFLOW;
        }
        negative_delta = -(int64_t)rounded_magnitude;
        if (conversion->engineering_origin <
            (INT64_MIN - negative_delta)) {
            return SAFETY_POSITION_COORDINATE_RESULT_ARITHMETIC_OVERFLOW;
        }
        *out_engineering_value =
            conversion->engineering_origin + negative_delta;
    }

    return SAFETY_POSITION_COORDINATE_RESULT_OK;
}
