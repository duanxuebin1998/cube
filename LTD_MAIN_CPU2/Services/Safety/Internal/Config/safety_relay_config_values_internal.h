#ifndef SAFETY_RELAY_CONFIG_VALUES_H_
#define SAFETY_RELAY_CONFIG_VALUES_H_

#include "../../Public/safety_relay_output.h"

#include <limits.h>

/* 与安全位置快照共用的罐顶保护距离，单位 0.1 mm。 */
#define SAFETY_CONFIG_POSITION_TOP_GUARD_01MM 1000UL

static inline uint32_t SafetyRelayConfigValues_SelectionMask(uint32_t source)
{
    static const uint32_t masks[] = {2U, 1U, 3U, 4U, 8U, 12U, 15U};

    return ((source >= 1U) && (source <= 7U)) ? masks[source - 1U] : 0U;
}

/* 运行和冻结复核共用同一组合顺序，只比较启用的相邻定值。 */
static inline bool SafetyRelayConfigValues_Ordered(
    const SafetyRelayOutputConfig *config, uint32_t selected)
{
    const int32_t thresholds[] = {
        config->hh_threshold_01mm, config->h_threshold_01mm,
        config->l_threshold_01mm, config->ll_threshold_01mm
    };
    int32_t previous = INT32_MAX;

    for (uint32_t level = 0U; level < 4U; ++level) {
        if ((selected & (UINT32_C(1) << level)) != 0U) {
            if (thresholds[level] > previous) {
                return false;
            }
            previous = thresholds[level];
        }
    }
    return true;
}

static inline int64_t SafetyRelayConfigValues_ReleaseBoundary(
    int32_t limit, uint32_t hysteresis, bool high)
{
    return high ? ((int64_t)limit - (int64_t)hysteresis) :
        ((int64_t)limit + (int64_t)hysteresis);
}

/* 返回首个无法在有效位置内触发或解除的已选报警位，0 表示通过。 */
static inline uint32_t SafetyRelayConfigValues_Unreachable(
    const SafetyRelayOutputConfig *config, uint32_t min_position, uint32_t max_position)
{
    const uint32_t selected = SafetyRelayConfigValues_SelectionMask(config->digital_source);
    const int32_t thresholds[] = {
        config->hh_threshold_01mm, config->h_threshold_01mm,
        config->l_threshold_01mm, config->ll_threshold_01mm
    };

    for (uint32_t level = 0U; level < 4U; ++level) {
        const uint32_t bit = UINT32_C(1) << level;
        const int32_t threshold = thresholds[level];
        const bool high = level < 2U;
        const int64_t release = SafetyRelayConfigValues_ReleaseBoundary(
            threshold, config->hysteresis_01mm, high);

        if ((selected & bit) != 0U) {
            if (high ? (((int64_t)threshold > (int64_t)max_position) ||
                        (release <= (int64_t)min_position)) :
                       (((int64_t)threshold < (int64_t)min_position) ||
                        (release >= (int64_t)max_position))) {
                return bit;
            }
        }
    }
    return 0U;
}

/* 将 binary32 毫米位模式量化为最近的 0.1 mm，半格远离零。 */
static inline bool SafetyRelayConfigValues_ToTenths(uint32_t raw, int32_t *value)
{
    const uint32_t exponent = (raw >> 23U) & 0xFFUL;
    const bool negative = (raw & 0x80000000UL) != 0U;
    const uint64_t limit = negative ? UINT64_C(2147483648) : UINT64_C(2147483647);
    uint64_t magnitude = 0U;
    bool valid = exponent != 255U;

    *value = 0;
    if (valid && (exponent != 0U)) {
        const uint64_t scaled =
            (uint64_t)((raw & 0x007FFFFFUL) | 0x00800000UL) * UINT64_C(10);

        if (exponent >= 150U) {
            const uint32_t shift = exponent - 150U;

            if ((shift > 31U) || (scaled > (limit >> shift))) {
                valid = false;
            } else {
                magnitude = scaled << shift;
            }
        } else {
            const uint32_t shift = 150U - exponent;

            /* 极小值必然不足半格；其余分支的移位量严格位于 1～63。 */
            if (shift < 64U) {
                magnitude = (scaled + (UINT64_C(1) << (shift - 1U))) >> shift;
            }
            if (magnitude > limit) {
                valid = false;
            }
        }
    }
    if (valid) {
        if (negative && (magnitude == UINT64_C(2147483648))) {
            *value = INT32_MIN;
        } else if (negative) {
            *value = -(int32_t)magnitude;
        } else {
            *value = (int32_t)magnitude;
        }
    }
    return valid;
}

typedef enum {
    SAFETY_RELAY_VALUE_OK = 0,
    SAFETY_RELAY_VALUE_HH = SAFETY_RELAY_OUTPUT_HH_MASK,
    SAFETY_RELAY_VALUE_H = SAFETY_RELAY_OUTPUT_H_MASK,
    SAFETY_RELAY_VALUE_L = SAFETY_RELAY_OUTPUT_L_MASK,
    SAFETY_RELAY_VALUE_LL = SAFETY_RELAY_OUTPUT_LL_MASK,
    SAFETY_RELAY_VALUE_HYSTERESIS = 16,
    SAFETY_RELAY_VALUE_ORDER,
    SAFETY_RELAY_VALUE_COMBINATION
} SafetyRelayValueIssue;

/* 比较已验证有限的 binary32 原值，避免量化掩盖倒序，正负零相等。 */
static inline bool SafetyRelayConfigValues_LessOrEqual(uint32_t first, uint32_t second)
{
    const bool first_negative = (first & 0x80000000UL) != 0U;
    const bool second_negative = (second & 0x80000000UL) != 0U;

    if (((first | second) & 0x7FFFFFFFUL) == 0U) {
        return true;
    }
    if (first_negative != second_negative) {
        return first_negative;
    }
    return first_negative ? (first >= second) : (first <= second);
}

/* raw 按 HH/H/L/LL 排列。只转换所选级别和共用回差，未用级别在计算副本中置零。 */
static inline SafetyRelayValueIssue SafetyRelayConfigValues_Convert(
    const uint32_t raw[4], uint32_t raw_hysteresis, SafetyRelayOutputConfig *config)
{
    const uint32_t selected = SafetyRelayConfigValues_SelectionMask(config->digital_source);
    int32_t *const thresholds[] = {
        &config->hh_threshold_01mm, &config->h_threshold_01mm,
        &config->l_threshold_01mm, &config->ll_threshold_01mm
    };
    bool ordered = true;
    int previous_level = -1;
    int32_t hysteresis = 0;

    if (selected == 0U) {
        return SAFETY_RELAY_VALUE_COMBINATION;
    }
    for (int level = 0; level < 4; ++level) {
        const uint32_t bit = UINT32_C(1) << level;
        if ((selected & bit) == 0U) {
            *thresholds[level] = 0;
            continue;
        }
        if (!SafetyRelayConfigValues_ToTenths(raw[level], thresholds[level])) {
            return (SafetyRelayValueIssue)bit;
        }
        if ((previous_level >= 0) &&
            !SafetyRelayConfigValues_LessOrEqual(raw[level], raw[previous_level])) {
            ordered = false;
        }
        previous_level = level;
    }
    if ((((raw_hysteresis & 0x80000000UL) != 0U) && ((raw_hysteresis & 0x7FFFFFFFUL) != 0U)) ||
        !SafetyRelayConfigValues_ToTenths(raw_hysteresis, &hysteresis)) {
        return SAFETY_RELAY_VALUE_HYSTERESIS;
    }
    config->hysteresis_01mm = (uint32_t)hysteresis;
    return ordered ? SAFETY_RELAY_VALUE_OK : SAFETY_RELAY_VALUE_ORDER;
}

#endif
