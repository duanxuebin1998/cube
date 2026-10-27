/*
 * 测试职责：验证动态保护距离候选纯算术核的向上取整、全宽计算和失败清零。
 * 执行边界：本文件是主机测试，不提供参数准入、位置门禁、运动回执或产品入口证据。
 */
#include "safety_motion_protection_internal.h"

#include <stddef.h>
#include <stdint.h>

/* 生成全部距离项为零的数学输入，不赋予这些值产品语义。 */
static SafetyMotionProtectionTerms TestSafetyMotionProtection_MakeZeroTerms(void)
{
    SafetyMotionProtectionTerms terms;

    terms.current_input_age_ms = UINT64_C(0);
    terms.max_report_or_detection_ms = UINT64_C(0);
    terms.scheduler_jitter_ms = UINT64_C(0);
    terms.motion_command_latency_ms = UINT64_C(0);
    terms.max_motion_speed_raw_count_per_ms_x1000 = UINT64_C(0);
    terms.worst_case_stop_distance_raw_count = UINT64_C(0);
    terms.mechanical_guard_margin_raw_count = UINT64_C(0);

    return terms;
}

/* 逐字段比较保护距离输入，避免把结构填充字节纳入语义判断。 */
static uint32_t TestSafetyMotionProtection_TermsAreEqual(
    const SafetyMotionProtectionTerms *left,
    const SafetyMotionProtectionTerms *right)
{
    return ((left->current_input_age_ms == right->current_input_age_ms) &&
            (left->max_report_or_detection_ms ==
             right->max_report_or_detection_ms) &&
            (left->scheduler_jitter_ms == right->scheduler_jitter_ms) &&
            (left->motion_command_latency_ms ==
             right->motion_command_latency_ms) &&
            (left->max_motion_speed_raw_count_per_ms_x1000 ==
             right->max_motion_speed_raw_count_per_ms_x1000) &&
            (left->worst_case_stop_distance_raw_count ==
             right->worst_case_stop_distance_raw_count) &&
            (left->mechanical_guard_margin_raw_count ==
             right->mechanical_guard_margin_raw_count))
               ? 1U
               : 0U;
}

/* 检查失败路径是否把三个输出字段全部清零。 */
static uint32_t TestSafetyMotionProtection_DistanceIsZero(
    const SafetyMotionProtectionDistance *distance)
{
    return ((distance->reaction_horizon_ms == UINT64_C(0)) &&
            (distance->reaction_travel_distance_raw_count == UINT64_C(0)) &&
            (distance->required_protection_distance_raw_count == UINT64_C(0)))
               ? 1U
               : 0U;
}

/* 验证空参数、空输出和全零数学输入的规范行为。 */
static uint32_t TestSafetyMotionProtection_ArgumentsAndZero(void)
{
    SafetyMotionProtectionTerms terms =
        TestSafetyMotionProtection_MakeZeroTerms();
    SafetyMotionProtectionDistance distance;

    distance.reaction_horizon_ms = UINT64_MAX;
    distance.reaction_travel_distance_raw_count = UINT64_MAX;
    distance.required_protection_distance_raw_count = UINT64_MAX;
    if ((SafetyMotionProtection_CalculateRequiredDistance(
             (const SafetyMotionProtectionTerms *)0,
             &distance) !=
         SAFETY_MOTION_PROTECTION_RESULT_INVALID_ARGUMENT) ||
        (TestSafetyMotionProtection_DistanceIsZero(&distance) == 0U)) {
        return 1U;
    }
    if (SafetyMotionProtection_CalculateRequiredDistance(
            &terms,
            (SafetyMotionProtectionDistance *)0) !=
        SAFETY_MOTION_PROTECTION_RESULT_INVALID_ARGUMENT) {
        return 1U;
    }
    if ((SafetyMotionProtection_CalculateRequiredDistance(
             &terms,
             &distance) != SAFETY_MOTION_PROTECTION_RESULT_OK) ||
        (TestSafetyMotionProtection_DistanceIsZero(&distance) == 0U)) {
        return 1U;
    }

    return 0U;
}

/* 验证千分倍率乘法在整除和非整除边界均向上取整。 */
static uint32_t TestSafetyMotionProtection_Rounding(void)
{
    typedef struct {
        uint64_t speed_x1000;
        uint64_t horizon_ms;
        uint64_t expected_distance;
    } TestVector;
    static const TestVector vectors[] = {
        {UINT64_C(1), UINT64_C(1), UINT64_C(1)},
        {UINT64_C(999), UINT64_C(1), UINT64_C(1)},
        {UINT64_C(1000), UINT64_C(1), UINT64_C(1)},
        {UINT64_C(1001), UINT64_C(1), UINT64_C(2)},
        {UINT64_C(1), UINT64_C(1000), UINT64_C(1)},
        {UINT64_C(1500), UINT64_C(100), UINT64_C(150)},
        {UINT64_C(1501), UINT64_C(100), UINT64_C(151)},
    };
    SafetyMotionProtectionTerms terms;
    SafetyMotionProtectionDistance distance;
    size_t index;

    for (index = 0U;
         index < (sizeof(vectors) / sizeof(vectors[0]));
         index++) {
        terms = TestSafetyMotionProtection_MakeZeroTerms();
        terms.current_input_age_ms = vectors[index].horizon_ms;
        terms.max_motion_speed_raw_count_per_ms_x1000 =
            vectors[index].speed_x1000;
        if ((SafetyMotionProtection_CalculateRequiredDistance(
                 &terms,
                 &distance) != SAFETY_MOTION_PROTECTION_RESULT_OK) ||
            (distance.reaction_horizon_ms != vectors[index].horizon_ms) ||
            (distance.reaction_travel_distance_raw_count !=
             vectors[index].expected_distance) ||
            (distance.required_protection_distance_raw_count !=
             vectors[index].expected_distance)) {
            return 1U;
        }
    }

    return 0U;
}

/* 验证四个反应时间项、停止距离和机械裕量只在最终结果中各计入一次。 */
static uint32_t TestSafetyMotionProtection_CommonVector(void)
{
    SafetyMotionProtectionTerms terms =
        TestSafetyMotionProtection_MakeZeroTerms();
    SafetyMotionProtectionDistance first_distance;
    SafetyMotionProtectionDistance second_distance;

    terms.current_input_age_ms = UINT64_C(10);
    terms.max_report_or_detection_ms = UINT64_C(20);
    terms.scheduler_jitter_ms = UINT64_C(30);
    terms.motion_command_latency_ms = UINT64_C(40);
    terms.max_motion_speed_raw_count_per_ms_x1000 = UINT64_C(1500);
    terms.worst_case_stop_distance_raw_count = UINT64_C(25);
    terms.mechanical_guard_margin_raw_count = UINT64_C(5);

    if ((SafetyMotionProtection_CalculateRequiredDistance(
             &terms,
             &first_distance) != SAFETY_MOTION_PROTECTION_RESULT_OK) ||
        (SafetyMotionProtection_CalculateRequiredDistance(
             &terms,
             &second_distance) != SAFETY_MOTION_PROTECTION_RESULT_OK) ||
        (first_distance.reaction_horizon_ms != UINT64_C(100)) ||
        (first_distance.reaction_travel_distance_raw_count != UINT64_C(150)) ||
        (first_distance.required_protection_distance_raw_count != UINT64_C(180)) ||
        (second_distance.reaction_horizon_ms !=
         first_distance.reaction_horizon_ms) ||
        (second_distance.reaction_travel_distance_raw_count !=
         first_distance.reaction_travel_distance_raw_count) ||
        (second_distance.required_protection_distance_raw_count !=
         first_distance.required_protection_distance_raw_count) ||
        (terms.motion_command_latency_ms != UINT64_C(40))) {
        return 1U;
    }

    return 0U;
}

/* 验证输入输出精确或双向部分重叠时先拒绝并保持共享输入对象。 */
static uint32_t TestSafetyMotionProtection_InputOutputOverlap(void)
{
    union {
        SafetyMotionProtectionTerms terms;
        SafetyMotionProtectionDistance distance;
    } exact_overlap;
    union {
        SafetyMotionProtectionTerms terms;
        struct {
            uint64_t prefix;
            SafetyMotionProtectionDistance distance;
        } shifted;
    } output_starts_inside_input;
    union {
        struct {
            uint64_t prefix;
            SafetyMotionProtectionTerms terms;
        } shifted;
        SafetyMotionProtectionDistance distance;
    } input_starts_inside_output;
    SafetyMotionProtectionTerms terms =
        TestSafetyMotionProtection_MakeZeroTerms();

    terms.current_input_age_ms = UINT64_C(10);
    terms.max_report_or_detection_ms = UINT64_C(20);
    terms.scheduler_jitter_ms = UINT64_C(30);
    terms.motion_command_latency_ms = UINT64_C(40);
    terms.max_motion_speed_raw_count_per_ms_x1000 = UINT64_C(1500);
    terms.worst_case_stop_distance_raw_count = UINT64_C(25);
    terms.mechanical_guard_margin_raw_count = UINT64_C(5);

    exact_overlap.terms = terms;
    if ((SafetyMotionProtection_CalculateRequiredDistance(
             &exact_overlap.terms,
             &exact_overlap.distance) !=
         SAFETY_MOTION_PROTECTION_RESULT_INVALID_ARGUMENT) ||
        (TestSafetyMotionProtection_TermsAreEqual(
             &exact_overlap.terms,
             &terms) == 0U)) {
        return 1U;
    }

    output_starts_inside_input.terms = terms;
    if ((SafetyMotionProtection_CalculateRequiredDistance(
             &output_starts_inside_input.terms,
             &output_starts_inside_input.shifted.distance) !=
         SAFETY_MOTION_PROTECTION_RESULT_INVALID_ARGUMENT) ||
        (TestSafetyMotionProtection_TermsAreEqual(
             &output_starts_inside_input.terms,
             &terms) == 0U)) {
        return 1U;
    }

    input_starts_inside_output.shifted.terms = terms;
    if ((SafetyMotionProtection_CalculateRequiredDistance(
             &input_starts_inside_output.shifted.terms,
             &input_starts_inside_output.distance) !=
         SAFETY_MOTION_PROTECTION_RESULT_INVALID_ARGUMENT) ||
        (TestSafetyMotionProtection_TermsAreEqual(
             &input_starts_inside_output.shifted.terms,
             &terms) == 0U)) {
        return 1U;
    }

    return 0U;
}

/* 验证商余分解覆盖直接乘法会溢出但最终缩放结果可表示的全宽输入。 */
static uint32_t TestSafetyMotionProtection_FullWidthScaledProduct(void)
{
    SafetyMotionProtectionTerms terms =
        TestSafetyMotionProtection_MakeZeroTerms();
    SafetyMotionProtectionDistance distance;

    terms.current_input_age_ms = UINT64_MAX;
    terms.max_motion_speed_raw_count_per_ms_x1000 = UINT64_C(1000);
    if ((SafetyMotionProtection_CalculateRequiredDistance(
             &terms,
             &distance) != SAFETY_MOTION_PROTECTION_RESULT_OK) ||
        (distance.reaction_travel_distance_raw_count != UINT64_MAX) ||
        (distance.required_protection_distance_raw_count != UINT64_MAX)) {
        return 1U;
    }

    terms = TestSafetyMotionProtection_MakeZeroTerms();
    terms.current_input_age_ms = UINT64_C(1000);
    terms.max_motion_speed_raw_count_per_ms_x1000 = UINT64_MAX;
    if ((SafetyMotionProtection_CalculateRequiredDistance(
             &terms,
             &distance) != SAFETY_MOTION_PROTECTION_RESULT_OK) ||
        (distance.reaction_travel_distance_raw_count != UINT64_MAX) ||
        (distance.required_protection_distance_raw_count != UINT64_MAX)) {
        return 1U;
    }

    terms = TestSafetyMotionProtection_MakeZeroTerms();
    terms.current_input_age_ms = UINT64_C(999);
    terms.max_motion_speed_raw_count_per_ms_x1000 = UINT64_MAX;
    if ((SafetyMotionProtection_CalculateRequiredDistance(
             &terms,
             &distance) != SAFETY_MOTION_PROTECTION_RESULT_OK) ||
        (distance.reaction_travel_distance_raw_count !=
         UINT64_C(18428297329635842064)) ||
        (distance.required_protection_distance_raw_count !=
         UINT64_C(18428297329635842064))) {
        return 1U;
    }

    terms = TestSafetyMotionProtection_MakeZeroTerms();
    terms.current_input_age_ms = UINT64_MAX - UINT64_C(2);
    terms.max_motion_speed_raw_count_per_ms_x1000 = UINT64_C(1000);
    terms.worst_case_stop_distance_raw_count = UINT64_C(1);
    terms.mechanical_guard_margin_raw_count = UINT64_C(1);
    if ((SafetyMotionProtection_CalculateRequiredDistance(
             &terms,
             &distance) != SAFETY_MOTION_PROTECTION_RESULT_OK) ||
        (distance.reaction_travel_distance_raw_count !=
         (UINT64_MAX - UINT64_C(2))) ||
        (distance.required_protection_distance_raw_count != UINT64_MAX)) {
        return 1U;
    }

    return 0U;
}

/* 对单个预期溢出向量执行计算并验证失败输出全零。 */
static uint32_t TestSafetyMotionProtection_ExpectOverflow(
    const SafetyMotionProtectionTerms *terms)
{
    SafetyMotionProtectionDistance distance;

    distance.reaction_horizon_ms = UINT64_MAX;
    distance.reaction_travel_distance_raw_count = UINT64_MAX;
    distance.required_protection_distance_raw_count = UINT64_MAX;
    return ((SafetyMotionProtection_CalculateRequiredDistance(
                 terms,
                 &distance) ==
             SAFETY_MOTION_PROTECTION_RESULT_ARITHMETIC_OVERFLOW) &&
            (TestSafetyMotionProtection_DistanceIsZero(&distance) != 0U))
               ? 0U
               : 1U;
}

/* 验证反应窗口、缩放行程和最终距离的每类回绕均被失败关闭。 */
static uint32_t TestSafetyMotionProtection_Overflow(void)
{
    SafetyMotionProtectionTerms terms =
        TestSafetyMotionProtection_MakeZeroTerms();

    terms.current_input_age_ms = UINT64_MAX;
    terms.max_report_or_detection_ms = UINT64_C(1);
    if (TestSafetyMotionProtection_ExpectOverflow(&terms) != 0U) {
        return 1U;
    }

    terms = TestSafetyMotionProtection_MakeZeroTerms();
    terms.current_input_age_ms = UINT64_MAX - UINT64_C(1);
    terms.max_report_or_detection_ms = UINT64_C(1);
    terms.scheduler_jitter_ms = UINT64_C(1);
    if (TestSafetyMotionProtection_ExpectOverflow(&terms) != 0U) {
        return 1U;
    }

    terms = TestSafetyMotionProtection_MakeZeroTerms();
    terms.current_input_age_ms = UINT64_MAX - UINT64_C(2);
    terms.max_report_or_detection_ms = UINT64_C(1);
    terms.scheduler_jitter_ms = UINT64_C(1);
    terms.motion_command_latency_ms = UINT64_C(1);
    if (TestSafetyMotionProtection_ExpectOverflow(&terms) != 0U) {
        return 1U;
    }

    terms = TestSafetyMotionProtection_MakeZeroTerms();
    terms.current_input_age_ms = UINT64_C(1001);
    terms.max_motion_speed_raw_count_per_ms_x1000 = UINT64_MAX;
    if (TestSafetyMotionProtection_ExpectOverflow(&terms) != 0U) {
        return 1U;
    }

    terms = TestSafetyMotionProtection_MakeZeroTerms();
    terms.current_input_age_ms = UINT64_MAX;
    terms.max_motion_speed_raw_count_per_ms_x1000 = UINT64_C(1000);
    terms.worst_case_stop_distance_raw_count = UINT64_C(1);
    if (TestSafetyMotionProtection_ExpectOverflow(&terms) != 0U) {
        return 1U;
    }

    terms = TestSafetyMotionProtection_MakeZeroTerms();
    terms.current_input_age_ms = UINT64_MAX - UINT64_C(1);
    terms.max_motion_speed_raw_count_per_ms_x1000 = UINT64_C(1000);
    terms.worst_case_stop_distance_raw_count = UINT64_C(1);
    terms.mechanical_guard_margin_raw_count = UINT64_C(1);
    if (TestSafetyMotionProtection_ExpectOverflow(&terms) != 0U) {
        return 1U;
    }

    return 0U;
}

/* 检查失败路径是否把双边剩余行程和比较结果全部清零。 */
static uint32_t TestSafetyMotionProtection_ClearanceIsZero(
    const SafetyMotionProtectionClearance *clearance)
{
    return ((clearance->remaining_to_min_raw_count == UINT64_C(0)) &&
            (clearance->remaining_to_max_raw_count == UINT64_C(0)) &&
            (clearance->remaining_to_min_exceeds_protection == 0U) &&
            (clearance->remaining_to_max_exceeds_protection == 0U))
               ? 1U
               : 0U;
}

/* 把输出预置为非零后执行预期失败向量，验证结果码和失败清零。 */
static uint32_t TestSafetyMotionProtection_ExpectClearanceFailure(
    int32_t current_position_raw_count,
    int32_t position_min_raw_count,
    int32_t position_max_raw_count,
    SafetyMotionProtectionResult expected_result)
{
    SafetyMotionProtectionClearance clearance;

    clearance.remaining_to_min_raw_count = UINT64_MAX;
    clearance.remaining_to_max_raw_count = UINT64_MAX;
    clearance.remaining_to_min_exceeds_protection = 1U;
    clearance.remaining_to_max_exceeds_protection = 1U;

    return ((SafetyMotionProtection_EvaluateBoundaryClearance(
                 current_position_raw_count,
                 position_min_raw_count,
                 position_max_raw_count,
                 UINT64_C(1),
                 &clearance) == expected_result) &&
            (TestSafetyMotionProtection_ClearanceIsZero(&clearance) != 0U))
               ? 0U
               : 1U;
}

/* 验证空输出、非法位置区间和区间外位置均失败关闭。 */
static uint32_t TestSafetyMotionProtection_ClearanceArguments(void)
{
    uint32_t failures = 0U;

    if (SafetyMotionProtection_EvaluateBoundaryClearance(
            0,
            -1,
            1,
            UINT64_C(0),
            (SafetyMotionProtectionClearance *)0) !=
        SAFETY_MOTION_PROTECTION_RESULT_INVALID_ARGUMENT) {
        failures++;
    }
    failures += TestSafetyMotionProtection_ExpectClearanceFailure(
        0,
        0,
        0,
        SAFETY_MOTION_PROTECTION_RESULT_INVALID_POSITION_RANGE);
    failures += TestSafetyMotionProtection_ExpectClearanceFailure(
        0,
        1,
        -1,
        SAFETY_MOTION_PROTECTION_RESULT_INVALID_POSITION_RANGE);
    failures += TestSafetyMotionProtection_ExpectClearanceFailure(
        -2,
        -1,
        1,
        SAFETY_MOTION_PROTECTION_RESULT_POSITION_OUT_OF_RANGE);
    failures += TestSafetyMotionProtection_ExpectClearanceFailure(
        2,
        -1,
        1,
        SAFETY_MOTION_PROTECTION_RESULT_POSITION_OUT_OF_RANGE);

    return failures;
}

/* 验证负坐标、跨零区间和重复调用得到相同的双边剩余行程。 */
static uint32_t TestSafetyMotionProtection_ClearanceCommon(void)
{
    SafetyMotionProtectionClearance first_clearance;
    SafetyMotionProtectionClearance second_clearance;

    if ((SafetyMotionProtection_EvaluateBoundaryClearance(
             -50,
             -100,
             50,
             UINT64_C(49),
             &first_clearance) != SAFETY_MOTION_PROTECTION_RESULT_OK) ||
        (SafetyMotionProtection_EvaluateBoundaryClearance(
             -50,
             -100,
             50,
             UINT64_C(49),
             &second_clearance) != SAFETY_MOTION_PROTECTION_RESULT_OK) ||
        (first_clearance.remaining_to_min_raw_count != UINT64_C(50)) ||
        (first_clearance.remaining_to_max_raw_count != UINT64_C(100)) ||
        (first_clearance.remaining_to_min_exceeds_protection != 1U) ||
        (first_clearance.remaining_to_max_exceeds_protection != 1U) ||
        (second_clearance.remaining_to_min_raw_count !=
         first_clearance.remaining_to_min_raw_count) ||
        (second_clearance.remaining_to_max_raw_count !=
         first_clearance.remaining_to_max_raw_count) ||
        (second_clearance.remaining_to_min_exceeds_protection !=
         first_clearance.remaining_to_min_exceeds_protection) ||
        (second_clearance.remaining_to_max_exceeds_protection !=
         first_clearance.remaining_to_max_exceeds_protection)) {
        return 1U;
    }

    return 0U;
}

/* 验证剩余行程小于、等于和大于保护距离时只对严格大于返回 1。 */
static uint32_t TestSafetyMotionProtection_ClearanceStrictBoundary(void)
{
    SafetyMotionProtectionClearance clearance;

    if ((SafetyMotionProtection_EvaluateBoundaryClearance(
             10,
             0,
             30,
             UINT64_C(10),
             &clearance) != SAFETY_MOTION_PROTECTION_RESULT_OK) ||
        (clearance.remaining_to_min_raw_count != UINT64_C(10)) ||
        (clearance.remaining_to_max_raw_count != UINT64_C(20)) ||
        (clearance.remaining_to_min_exceeds_protection != 0U) ||
        (clearance.remaining_to_max_exceeds_protection != 1U)) {
        return 1U;
    }
    if ((SafetyMotionProtection_EvaluateBoundaryClearance(
             10,
             0,
             30,
             UINT64_C(20),
             &clearance) != SAFETY_MOTION_PROTECTION_RESULT_OK) ||
        (clearance.remaining_to_min_exceeds_protection != 0U) ||
        (clearance.remaining_to_max_exceeds_protection != 0U)) {
        return 1U;
    }
    if ((SafetyMotionProtection_EvaluateBoundaryClearance(
             10,
             0,
             30,
             UINT64_C(9),
             &clearance) != SAFETY_MOTION_PROTECTION_RESULT_OK) ||
        (clearance.remaining_to_min_exceeds_protection != 1U) ||
        (clearance.remaining_to_max_exceeds_protection != 1U)) {
        return 1U;
    }

    return 0U;
}

/* 验证 int32 完整坐标域、端点和大于坐标域的保护距离均无截断。 */
static uint32_t TestSafetyMotionProtection_ClearanceFullWidth(void)
{
    SafetyMotionProtectionClearance clearance;

    if ((SafetyMotionProtection_EvaluateBoundaryClearance(
             INT32_MIN,
             INT32_MIN,
             INT32_MAX,
             UINT64_C(0),
             &clearance) != SAFETY_MOTION_PROTECTION_RESULT_OK) ||
        (clearance.remaining_to_min_raw_count != UINT64_C(0)) ||
        (clearance.remaining_to_max_raw_count != UINT64_C(4294967295)) ||
        (clearance.remaining_to_min_exceeds_protection != 0U) ||
        (clearance.remaining_to_max_exceeds_protection != 1U)) {
        return 1U;
    }
    if ((SafetyMotionProtection_EvaluateBoundaryClearance(
             INT32_MAX,
             INT32_MIN,
             INT32_MAX,
             UINT64_C(0),
             &clearance) != SAFETY_MOTION_PROTECTION_RESULT_OK) ||
        (clearance.remaining_to_min_raw_count != UINT64_C(4294967295)) ||
        (clearance.remaining_to_max_raw_count != UINT64_C(0)) ||
        (clearance.remaining_to_min_exceeds_protection != 1U) ||
        (clearance.remaining_to_max_exceeds_protection != 0U)) {
        return 1U;
    }
    if ((SafetyMotionProtection_EvaluateBoundaryClearance(
             0,
             INT32_MIN,
             INT32_MAX,
             UINT64_C(2147483647),
             &clearance) != SAFETY_MOTION_PROTECTION_RESULT_OK) ||
        (clearance.remaining_to_min_raw_count != UINT64_C(2147483648)) ||
        (clearance.remaining_to_max_raw_count != UINT64_C(2147483647)) ||
        (clearance.remaining_to_min_exceeds_protection != 1U) ||
        (clearance.remaining_to_max_exceeds_protection != 0U)) {
        return 1U;
    }
    if ((SafetyMotionProtection_EvaluateBoundaryClearance(
             INT32_MIN,
             INT32_MIN,
             INT32_MAX,
             UINT64_C(4294967295),
             &clearance) != SAFETY_MOTION_PROTECTION_RESULT_OK) ||
        (clearance.remaining_to_min_raw_count != UINT64_C(0)) ||
        (clearance.remaining_to_max_raw_count != UINT64_C(4294967295)) ||
        (clearance.remaining_to_min_exceeds_protection != 0U) ||
        (clearance.remaining_to_max_exceeds_protection != 0U)) {
        return 1U;
    }
    if ((SafetyMotionProtection_EvaluateBoundaryClearance(
             0,
             INT32_MIN,
             INT32_MAX,
             UINT64_MAX,
             &clearance) != SAFETY_MOTION_PROTECTION_RESULT_OK) ||
        (clearance.remaining_to_min_exceeds_protection != 0U) ||
        (clearance.remaining_to_max_exceeds_protection != 0U)) {
        return 1U;
    }

    return 0U;
}

/* 验证保护距离计算结果可以作为纯值输入，但不因此形成运动授权。 */
static uint32_t TestSafetyMotionProtection_DistanceFeedsClearance(void)
{
    SafetyMotionProtectionTerms terms =
        TestSafetyMotionProtection_MakeZeroTerms();
    SafetyMotionProtectionDistance distance;
    SafetyMotionProtectionClearance clearance;

    terms.current_input_age_ms = UINT64_C(10);
    terms.max_motion_speed_raw_count_per_ms_x1000 = UINT64_C(1000);
    terms.worst_case_stop_distance_raw_count = UINT64_C(5);

    if ((SafetyMotionProtection_CalculateRequiredDistance(
             &terms,
             &distance) != SAFETY_MOTION_PROTECTION_RESULT_OK) ||
        (distance.required_protection_distance_raw_count != UINT64_C(15)) ||
        (SafetyMotionProtection_EvaluateBoundaryClearance(
             15,
             0,
             31,
             distance.required_protection_distance_raw_count,
             &clearance) != SAFETY_MOTION_PROTECTION_RESULT_OK) ||
        (clearance.remaining_to_min_raw_count != UINT64_C(15)) ||
        (clearance.remaining_to_max_raw_count != UINT64_C(16)) ||
        (clearance.remaining_to_min_exceeds_protection != 0U) ||
        (clearance.remaining_to_max_exceeds_protection != 1U)) {
        return 1U;
    }

    return 0U;
}

/* 顺序执行动态保护距离候选纯算术核的全部主机用例。 */
int main(void)
{
    uint32_t failures = 0U;

    failures += TestSafetyMotionProtection_ArgumentsAndZero();
    failures += TestSafetyMotionProtection_Rounding();
    failures += TestSafetyMotionProtection_CommonVector();
    failures += TestSafetyMotionProtection_InputOutputOverlap();
    failures += TestSafetyMotionProtection_FullWidthScaledProduct();
    failures += TestSafetyMotionProtection_Overflow();
    failures += TestSafetyMotionProtection_ClearanceArguments();
    failures += TestSafetyMotionProtection_ClearanceCommon();
    failures += TestSafetyMotionProtection_ClearanceStrictBoundary();
    failures += TestSafetyMotionProtection_ClearanceFullWidth();
    failures += TestSafetyMotionProtection_DistanceFeedsClearance();

    return (failures == 0U) ? 0 : 1;
}
