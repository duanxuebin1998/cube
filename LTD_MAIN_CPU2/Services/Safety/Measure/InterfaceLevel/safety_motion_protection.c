/*
 * 模块职责：以受检整数运算实现动态保护距离、双边剩余行程和同快照投影。
 * 算术边界：速度行程覆盖全宽输入，不允许回绕、饱和或未受检窄化。
 * 集成边界：本模块不访问端口、运行核、位置来源、物理方向、运动控制或结果门。
 */
#include "../../Internal/Measure/safety_motion_protection_internal.h"
#include "../../Internal/safety_value_helpers.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* 速度千分倍率的固定除数。 */
#define SAFETY_MOTION_PROTECTION_SPEED_SCALE UINT64_C(1000)

/*
 * 函数用途：判断两个非空对象的存储区间是否存在任何字节重叠。
 * 调用场景：保护距离计算在清零输出或读取输入之前检查对象独立性。
 * 关键约束：固定遍历两个对象表示且只比较有效字符地址。
 */
static uint8_t SafetyMotionProtection_ObjectsOverlap(
    const SafetyMotionProtectionTerms *terms,
    const SafetyMotionProtectionDistance *distance)
{
    return (SafetyValue_ObjectsOverlap((const unsigned char *)terms, sizeof(*terms),
        (const unsigned char *)distance, sizeof(*distance))) ? 1U : 0U;
}

/*
 * 函数用途：判断复合输入与余量输出的对象表示是否存在任意字节重叠。
 * 调用场景：同快照投影在清零输出或读取来源之前检查对象独立性。
 * 关键约束：固定遍历两个对象表示且只比较有效字符地址。
 */
static uint8_t SafetyMotionClearanceProjection_ObjectsOverlap(
    const SafetyInputSnapshot *source_input,
    const SafetyMotionProtectionClearance *out_clearance)
{
    return (SafetyValue_ObjectsOverlap((const unsigned char *)source_input, sizeof(*source_input),
        (const unsigned char *)out_clearance, sizeof(*out_clearance))) ? 1U : 0U;
}

/*
 * 函数用途：检查两个 64 位无符号数相加是否可表示并返回结果。
 * 调用场景：累加反应时间和动态保护距离各组成项时调用。
 * 关键约束：溢出时不写输出，不进行饱和或回绕计算。
 */
static bool SafetyMotionProtection_TryAddU64(
    uint64_t left,
    uint64_t right,
    uint64_t *out_sum)
{
    if (left > (UINT64_MAX - right)) {
        return false;
    }

    *out_sum = left + right;
    return true;
}

/*
 * 函数用途：检查两个 64 位无符号数相乘是否可表示并返回结果。
 * 调用场景：计算速度与反应窗口形成的行程组成项时调用。
 * 关键约束：溢出时不写输出，不进行饱和或回绕计算。
 */
static bool SafetyMotionProtection_TryMultiplyU64(
    uint64_t left,
    uint64_t right,
    uint64_t *out_product)
{
    if ((left != UINT64_C(0)) && (right > (UINT64_MAX / left))) {
        return false;
    }

    *out_product = left * right;
    return true;
}

/*
 * 函数用途：计算 ceil(speed_x1000 * horizon / 1000) 的受检行程。
 * 调用场景：根据最大速度和完整反应窗口计算动态行程时调用。
 * 关键约束：使用商余分解避免中间乘法溢出，任一不可表示即失败。
 */
static bool SafetyMotionProtection_TryCalculateTravelDistance(
    uint64_t speed_x1000,
    uint64_t reaction_horizon_ms,
    uint64_t *out_distance)
{
    const uint64_t speed_quotient =
        speed_x1000 / SAFETY_MOTION_PROTECTION_SPEED_SCALE;
    const uint64_t speed_remainder =
        speed_x1000 % SAFETY_MOTION_PROTECTION_SPEED_SCALE;
    const uint64_t horizon_quotient =
        reaction_horizon_ms / SAFETY_MOTION_PROTECTION_SPEED_SCALE;
    const uint64_t horizon_remainder =
        reaction_horizon_ms % SAFETY_MOTION_PROTECTION_SPEED_SCALE;
    uint64_t quotient_distance;
    uint64_t remainder_distance;
    uint64_t fractional_product;
    uint64_t fractional_ceiling;
    uint64_t partial_distance;

    if (!SafetyMotionProtection_TryMultiplyU64(
            speed_quotient,
            reaction_horizon_ms,
            &quotient_distance)) {
        return false;
    }
    if (!SafetyMotionProtection_TryMultiplyU64(
            speed_remainder,
            horizon_quotient,
            &remainder_distance)) {
        return false;
    }
    if (!SafetyMotionProtection_TryMultiplyU64(
            speed_remainder,
            horizon_remainder,
            &fractional_product)) {
        return false;
    }

    fractional_ceiling =
        fractional_product / SAFETY_MOTION_PROTECTION_SPEED_SCALE;
    if ((fractional_product % SAFETY_MOTION_PROTECTION_SPEED_SCALE) !=
        UINT64_C(0)) {
        fractional_ceiling += UINT64_C(1);
    }

    if (!SafetyMotionProtection_TryAddU64(
            quotient_distance,
            remainder_distance,
            &partial_distance)) {
        return false;
    }
    return SafetyMotionProtection_TryAddU64(
        partial_distance,
        fractional_ceiling,
        out_distance);
}

/*
 * 函数用途：清空动态保护距离输出的全部字段。
 * 调用场景：计算开始及无效输入或溢出失败路径上调用。
 * 关键约束：只写调用方提供的独立输出对象，不访问运行态或硬件。
 */
static void SafetyMotionProtection_ClearDistance(
    SafetyMotionProtectionDistance *distance)
{
    distance->reaction_horizon_ms = UINT64_C(0);
    distance->reaction_travel_distance_raw_count = UINT64_C(0);
    distance->required_protection_distance_raw_count = UINT64_C(0);
}

/*
 * 函数用途：清空双边剩余行程和严格保护距离判定。
 * 调用场景：边界计算开始及所有失败路径上调用。
 * 关键约束：清零后两个方向均不具备运动许可含义。
 */
static void SafetyMotionProtection_ClearClearance(
    SafetyMotionProtectionClearance *clearance)
{
    clearance->remaining_to_min_raw_count = UINT64_C(0);
    clearance->remaining_to_max_raw_count = UINT64_C(0);
    clearance->remaining_to_min_exceeds_protection = 0U;
    clearance->remaining_to_max_exceeds_protection = 0U;
}

/*
 * 函数用途：计算完整反应窗口、动态行程和最终保护距离。
 * 调用场景：安全控制在评估当前位置是否仍具备运动余量前调用。
 * 关键约束：任一加法或乘法溢出均失败关闭，输出保持全零。
 */
SafetyMotionProtectionResult SafetyMotionProtection_CalculateRequiredDistance(
    const SafetyMotionProtectionTerms *terms,
    SafetyMotionProtectionDistance *out_distance)
{
    uint64_t reaction_horizon_ms;
    uint64_t partial_horizon_ms;
    uint64_t reaction_travel_distance_raw_count;
    uint64_t partial_required_distance_raw_count;
    uint64_t required_protection_distance_raw_count;

    if (out_distance == NULL) {
        return SAFETY_MOTION_PROTECTION_RESULT_INVALID_ARGUMENT;
    }
    if (terms == NULL) {
        SafetyMotionProtection_ClearDistance(out_distance);
        return SAFETY_MOTION_PROTECTION_RESULT_INVALID_ARGUMENT;
    }
    if (SafetyMotionProtection_ObjectsOverlap(terms, out_distance) != 0U) {
        return SAFETY_MOTION_PROTECTION_RESULT_INVALID_ARGUMENT;
    }
    SafetyMotionProtection_ClearDistance(out_distance);

    if (!SafetyMotionProtection_TryAddU64(
            terms->current_input_age_ms,
            terms->max_report_or_detection_ms,
            &partial_horizon_ms)) {
        return SAFETY_MOTION_PROTECTION_RESULT_ARITHMETIC_OVERFLOW;
    }
    if (!SafetyMotionProtection_TryAddU64(
            partial_horizon_ms,
            terms->scheduler_jitter_ms,
            &reaction_horizon_ms)) {
        return SAFETY_MOTION_PROTECTION_RESULT_ARITHMETIC_OVERFLOW;
    }
    if (!SafetyMotionProtection_TryAddU64(
            reaction_horizon_ms,
            terms->motion_command_latency_ms,
            &partial_horizon_ms)) {
        return SAFETY_MOTION_PROTECTION_RESULT_ARITHMETIC_OVERFLOW;
    }
    reaction_horizon_ms = partial_horizon_ms;

    if (!SafetyMotionProtection_TryCalculateTravelDistance(
            terms->max_motion_speed_raw_count_per_ms_x1000,
            reaction_horizon_ms,
            &reaction_travel_distance_raw_count)) {
        return SAFETY_MOTION_PROTECTION_RESULT_ARITHMETIC_OVERFLOW;
    }
    if (!SafetyMotionProtection_TryAddU64(
            reaction_travel_distance_raw_count,
            terms->worst_case_stop_distance_raw_count,
            &partial_required_distance_raw_count)) {
        return SAFETY_MOTION_PROTECTION_RESULT_ARITHMETIC_OVERFLOW;
    }
    if (!SafetyMotionProtection_TryAddU64(
            partial_required_distance_raw_count,
            terms->mechanical_guard_margin_raw_count,
            &required_protection_distance_raw_count)) {
        return SAFETY_MOTION_PROTECTION_RESULT_ARITHMETIC_OVERFLOW;
    }

    out_distance->reaction_horizon_ms = reaction_horizon_ms;
    out_distance->reaction_travel_distance_raw_count =
        reaction_travel_distance_raw_count;
    out_distance->required_protection_distance_raw_count =
        required_protection_distance_raw_count;
    return SAFETY_MOTION_PROTECTION_RESULT_OK;
}

/*
 * 函数用途：计算当前位置到最小、最大边界的剩余 raw 行程。
 * 调用场景：控制核按方向判断剩余行程是否足以覆盖保护距离时调用。
 * 关键约束：只有剩余行程严格大于保护距离才置位，相等时不允许运动。
 */
SafetyMotionProtectionResult SafetyMotionProtection_EvaluateBoundaryClearance(
    int32_t current_position_raw_count,
    int32_t position_min_raw_count,
    int32_t position_max_raw_count,
    uint64_t required_protection_distance_raw_count,
    SafetyMotionProtectionClearance *out_clearance)
{
    int64_t remaining_to_min_raw_count;
    int64_t remaining_to_max_raw_count;

    if (out_clearance == NULL) {
        return SAFETY_MOTION_PROTECTION_RESULT_INVALID_ARGUMENT;
    }
    SafetyMotionProtection_ClearClearance(out_clearance);

    if (position_min_raw_count >= position_max_raw_count) {
        return SAFETY_MOTION_PROTECTION_RESULT_INVALID_POSITION_RANGE;
    }
    if ((current_position_raw_count < position_min_raw_count) ||
        (current_position_raw_count > position_max_raw_count)) {
        return SAFETY_MOTION_PROTECTION_RESULT_POSITION_OUT_OF_RANGE;
    }

    remaining_to_min_raw_count =
        (int64_t)current_position_raw_count -
        (int64_t)position_min_raw_count;
    remaining_to_max_raw_count =
        (int64_t)position_max_raw_count -
        (int64_t)current_position_raw_count;

    out_clearance->remaining_to_min_raw_count =
        (uint64_t)remaining_to_min_raw_count;
    out_clearance->remaining_to_max_raw_count =
        (uint64_t)remaining_to_max_raw_count;
    out_clearance->remaining_to_min_exceeds_protection =
        (out_clearance->remaining_to_min_raw_count >
         required_protection_distance_raw_count)
            ? 1U
            : 0U;
    out_clearance->remaining_to_max_exceeds_protection =
        (out_clearance->remaining_to_max_raw_count >
         required_protection_distance_raw_count)
            ? 1U
            : 0U;

    return SAFETY_MOTION_PROTECTION_RESULT_OK;
}

/*
 * 函数用途：从同一份已校验输入快照投影双边 raw 行程余量。
 * 调用场景：安全控制消费复合输入后建立位置保护判定值时调用。
 * 关键约束：先拒绝对象重叠，再复制和复核来源；本函数不授予运动许可。
 */
SafetyMotionClearanceProjectionResult SafetyMotionClearanceProjection_Evaluate(
    const SafetyInputSnapshot *source_input,
    uint64_t required_protection_distance_raw_count,
    SafetyMotionProtectionClearance *out_clearance)
{
    SafetyInputSnapshot source_copy;
    SafetyMotionProtectionClearance candidate;
    SafetyMotionProtectionResult evaluation_result;

    if (out_clearance == NULL) {
        return SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_INVALID_ARGUMENT;
    }
    if ((source_input != NULL) &&
        (SafetyMotionClearanceProjection_ObjectsOverlap(
             source_input,
             out_clearance) != 0U)) {
        return SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_INVALID_ARGUMENT;
    }
    (void)memset(out_clearance, 0, sizeof(*out_clearance));
    if (source_input == NULL) {
        return SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_INVALID_ARGUMENT;
    }

    (void)memcpy(&source_copy, source_input, sizeof(source_copy));
    if (!SafetyInputSnapshot_IsValid(&source_copy)) {
        return SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_SOURCE_INVALID;
    }

    (void)memset(&candidate, 0, sizeof(candidate));
    evaluation_result = SafetyMotionProtection_EvaluateBoundaryClearance(
        source_copy.position_raw_count,
        source_copy.position_min_raw_count,
        source_copy.position_max_raw_count,
        required_protection_distance_raw_count,
        &candidate);
    if (evaluation_result != SAFETY_MOTION_PROTECTION_RESULT_OK) {
        return SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_SOURCE_INVALID;
    }

    (void)memcpy(out_clearance, &candidate, sizeof(*out_clearance));
    return SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_OK;
}
