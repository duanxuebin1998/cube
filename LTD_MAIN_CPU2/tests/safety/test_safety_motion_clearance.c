/*
 * 测试职责：验证同一复合输入内三个 raw 位置字段到双边余量的纯投影和失败清零。
 * 执行边界：仅使用内存值向量，不映射物理方向、不签发运动许可，也不接产品入口。
 */
#include "safety_motion_protection_internal.h"
#include "safety_test_input_fixture.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* 返回失败源码行，便于无测试框架环境定位。 */
#define TEST_CHECK(condition_)             \
    do {                                   \
        if (!(condition_)) {               \
            return (uint32_t)__LINE__;     \
        }                                  \
    } while (0)

/* 检查失败输出是否完整清零。 */
static bool TestSafetyMotionClearance_IsZero(
    const SafetyMotionProtectionClearance *clearance)
{
    const unsigned char *bytes = (const unsigned char *)clearance;
    size_t index;

    for (index = 0U; index < sizeof(*clearance); index++) {
        if (bytes[index] != 0U) {
            return false;
        }
    }
    return true;
}

/* 验证三个位置字段来自同一快照，并锁定严格大于保护距离的边界。 */
static uint32_t TestSafetyMotionClearance_ExactProjection(void)
{
    SafetyInputAssembly assembly =
        SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input;
    SafetyMotionProtectionClearance clearance;
    SafetyMotionProtectionClearance expected_clearance;

    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &source_input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyMotionClearanceProjection_Evaluate(
                   &source_input,
                   UINT64_C(5000),
                   &clearance) ==
               SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_OK);
    TEST_CHECK(clearance.remaining_to_min_raw_count == UINT64_C(6000));
    TEST_CHECK(clearance.remaining_to_max_raw_count == UINT64_C(5000));
    TEST_CHECK(clearance.remaining_to_min_exceeds_protection == 1U);
    TEST_CHECK(clearance.remaining_to_max_exceeds_protection == 0U);
    (void)memset(&expected_clearance, 0, sizeof(expected_clearance));
    expected_clearance.remaining_to_min_raw_count = UINT64_C(6000);
    expected_clearance.remaining_to_max_raw_count = UINT64_C(5000);
    expected_clearance.remaining_to_min_exceeds_protection = 1U;
    TEST_CHECK(memcmp(
                   &clearance,
                   &expected_clearance,
                   sizeof(clearance)) == 0);

    source_input.position_raw_count++;
    TEST_CHECK(clearance.remaining_to_min_raw_count == UINT64_C(6000));
    TEST_CHECK(clearance.remaining_to_max_raw_count == UINT64_C(5000));
    return 0U;
}

/* 验证非位置字段和实际运动方向不改变双边余量，也不选择任一物理方向。 */
static uint32_t TestSafetyMotionClearance_NoDirectionMapping(void)
{
    SafetyInputAssembly assembly =
        SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input;
    SafetyMotionProtectionClearance stopped_clearance;
    SafetyMotionProtectionClearance candidate_clearance;
    SafetyFixedFrequencyDirection direction;
    uint32_t direction_value;

    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &source_input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyMotionClearanceProjection_Evaluate(
                   &source_input,
                   UINT64_C(4999),
                   &stopped_clearance) ==
               SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_OK);

    assembly.sensor.frequency_hz_x1000++;
    assembly.sensor.generation_before++;
    assembly.sensor.generation_after++;
    assembly.sensor.value_receipt_tag++;
    for (direction_value =
             (uint32_t)SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
         direction_value <=
             (uint32_t)SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN;
         direction_value++) {
        direction = (SafetyFixedFrequencyDirection)direction_value;
        assembly.motion.actual_direction = direction;
        assembly.motion.actual_speed_x100 =
            (direction == SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) ? 0U : 50U;
        assembly.motion.generation_before = 15U + direction_value;
        assembly.motion.generation_after = 15U + direction_value;
        assembly.motion.fact_receipt_tag = 103U + direction_value;
        TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &source_input) ==
                   SAFETY_INPUT_SNAPSHOT_RESULT_OK);
        TEST_CHECK(SafetyMotionClearanceProjection_Evaluate(
                       &source_input,
                       UINT64_C(4999),
                       &candidate_clearance) ==
                   SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_OK);
        TEST_CHECK(memcmp(
                       &stopped_clearance,
                       &candidate_clearance,
                       sizeof(stopped_clearance)) == 0);
        TEST_CHECK(
            candidate_clearance.remaining_to_min_exceeds_protection == 1U);
        TEST_CHECK(
            candidate_clearance.remaining_to_max_exceeds_protection == 1U);
    }
    return 0U;
}

/* 验证完整 int32 范围的两个端点和 UINT64_MAX 保护距离均保持纯值语义。 */
static uint32_t TestSafetyMotionClearance_ExtremeRange(void)
{
    SafetyInputAssembly assembly =
        SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input;
    SafetyMotionProtectionClearance clearance;

    assembly.context.position_min_raw_count = INT32_MIN;
    assembly.context.position_max_raw_count = INT32_MAX;
    assembly.position.position_raw_count = INT32_MIN;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &source_input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyMotionClearanceProjection_Evaluate(
                   &source_input,
                   UINT64_C(0),
                   &clearance) ==
               SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_OK);
    TEST_CHECK(clearance.remaining_to_min_raw_count == UINT64_C(0));
    TEST_CHECK(clearance.remaining_to_max_raw_count == UINT64_C(4294967295));
    TEST_CHECK(clearance.remaining_to_min_exceeds_protection == 0U);
    TEST_CHECK(clearance.remaining_to_max_exceeds_protection == 1U);

    assembly.position.position_raw_count = INT32_MAX;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &source_input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyMotionClearanceProjection_Evaluate(
                   &source_input,
                   UINT64_MAX,
                   &clearance) ==
               SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_OK);
    TEST_CHECK(clearance.remaining_to_min_raw_count == UINT64_C(4294967295));
    TEST_CHECK(clearance.remaining_to_max_raw_count == UINT64_C(0));
    TEST_CHECK(clearance.remaining_to_min_exceeds_protection == 0U);
    TEST_CHECK(clearance.remaining_to_max_exceeds_protection == 0U);
    return 0U;
}

/* 验证输入输出重叠时先拒绝，并允许两个方向的紧邻对象。 */
static uint32_t TestSafetyMotionClearance_InputOutputOverlap(void)
{
    typedef union {
        SafetyInputSnapshot source;
        SafetyMotionProtectionClearance clearance;
    } TestSafetyMotionClearanceExactOverlap;
    typedef union {
        SafetyInputSnapshot source;
        struct {
            uint64_t prefix;
            SafetyMotionProtectionClearance clearance;
        } shifted;
    } TestSafetyMotionClearanceOutputInsideInput;
    typedef union {
        struct {
            uint64_t prefix;
            SafetyInputSnapshot source;
        } shifted;
        SafetyMotionProtectionClearance clearance;
    } TestSafetyMotionClearanceInputInsideOutput;
    typedef struct {
        SafetyInputSnapshot source;
        SafetyMotionProtectionClearance clearance;
    } TestSafetyMotionClearanceSourceOutputAdjacent;
    typedef struct {
        SafetyMotionProtectionClearance clearance;
        SafetyInputSnapshot source;
    } TestSafetyMotionClearanceOutputSourceAdjacent;
    SafetyInputAssembly assembly =
        SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input;
    SafetyInputSnapshot source_before;
    SafetyMotionProtectionClearance expected_clearance;
    TestSafetyMotionClearanceExactOverlap exact_overlap;
    TestSafetyMotionClearanceExactOverlap exact_before;
    TestSafetyMotionClearanceOutputInsideInput output_starts_inside_input;
    TestSafetyMotionClearanceOutputInsideInput output_inside_before;
    TestSafetyMotionClearanceInputInsideOutput input_starts_inside_output;
    TestSafetyMotionClearanceInputInsideOutput input_inside_before;
    TestSafetyMotionClearanceSourceOutputAdjacent source_output_adjacent;
    TestSafetyMotionClearanceOutputSourceAdjacent output_source_adjacent;
    uint32_t rejected_layout_mask = 0U;

    _Static_assert(
        offsetof(TestSafetyMotionClearanceOutputInsideInput,
                 shifted.clearance) > 0U,
        "shifted clearance must start inside the input object");
    _Static_assert(
        offsetof(TestSafetyMotionClearanceOutputInsideInput,
                 shifted.clearance) < sizeof(SafetyInputSnapshot),
        "shifted clearance must overlap the input object");
    _Static_assert(
        offsetof(TestSafetyMotionClearanceInputInsideOutput,
                 shifted.source) > 0U,
        "shifted input must start inside the output object");
    _Static_assert(
        offsetof(TestSafetyMotionClearanceInputInsideOutput,
                 shifted.source) < sizeof(SafetyMotionProtectionClearance),
        "shifted input must overlap the output object");
    _Static_assert(
        offsetof(TestSafetyMotionClearanceSourceOutputAdjacent, clearance) ==
            sizeof(SafetyInputSnapshot),
        "source and output must be adjacent");
    _Static_assert(
        offsetof(TestSafetyMotionClearanceOutputSourceAdjacent, source) ==
            sizeof(SafetyMotionProtectionClearance),
        "output and source must be reverse adjacent");

    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &source_input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    (void)memcpy(&source_before, &source_input, sizeof(source_before));
    TEST_CHECK(SafetyMotionClearanceProjection_Evaluate(
                   &source_input,
                   UINT64_C(1),
                   &expected_clearance) ==
               SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_OK);
    TEST_CHECK(memcmp(
                   &source_input,
                   &source_before,
                   sizeof(source_input)) == 0);

    (void)memset(&exact_overlap, 0xA5, sizeof(exact_overlap));
    exact_overlap.source = source_input;
    (void)memcpy(&exact_before, &exact_overlap, sizeof(exact_before));
    TEST_CHECK(SafetyMotionClearanceProjection_Evaluate(
                   &exact_overlap.source,
                   UINT64_C(1),
                   &exact_overlap.clearance) ==
               SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(
                   &exact_overlap,
                   &exact_before,
                   sizeof(exact_overlap)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 0U;

    (void)memset(
        &output_starts_inside_input,
        0xA5,
        sizeof(output_starts_inside_input));
    output_starts_inside_input.source = source_input;
    (void)memcpy(
        &output_inside_before,
        &output_starts_inside_input,
        sizeof(output_inside_before));
    TEST_CHECK(SafetyMotionClearanceProjection_Evaluate(
                   &output_starts_inside_input.source,
                   UINT64_C(1),
                   &output_starts_inside_input.shifted.clearance) ==
               SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(
                   &output_starts_inside_input,
                   &output_inside_before,
                   sizeof(output_starts_inside_input)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 1U;

    (void)memset(
        &input_starts_inside_output,
        0xA5,
        sizeof(input_starts_inside_output));
    input_starts_inside_output.shifted.source = source_input;
    (void)memcpy(
        &input_inside_before,
        &input_starts_inside_output,
        sizeof(input_inside_before));
    TEST_CHECK(SafetyMotionClearanceProjection_Evaluate(
                   &input_starts_inside_output.shifted.source,
                   UINT64_C(1),
                   &input_starts_inside_output.clearance) ==
               SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(
                   &input_starts_inside_output,
                   &input_inside_before,
                   sizeof(input_starts_inside_output)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 2U;
    TEST_CHECK(rejected_layout_mask == UINT32_C(0x7));

    source_output_adjacent.source = source_input;
    (void)memset(
        &source_output_adjacent.clearance,
        0xA5,
        sizeof(source_output_adjacent.clearance));
    TEST_CHECK(SafetyMotionClearanceProjection_Evaluate(
                   &source_output_adjacent.source,
                   UINT64_C(1),
                   &source_output_adjacent.clearance) ==
               SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_OK);
    TEST_CHECK(memcmp(
                   &source_output_adjacent.source,
                   &source_before,
                   sizeof(source_before)) == 0);
    TEST_CHECK(memcmp(
                   &source_output_adjacent.clearance,
                   &expected_clearance,
                   sizeof(expected_clearance)) == 0);

    output_source_adjacent.source = source_input;
    (void)memset(
        &output_source_adjacent.clearance,
        0x5A,
        sizeof(output_source_adjacent.clearance));
    TEST_CHECK(SafetyMotionClearanceProjection_Evaluate(
                   &output_source_adjacent.source,
                   UINT64_C(1),
                   &output_source_adjacent.clearance) ==
               SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_OK);
    TEST_CHECK(memcmp(
                   &output_source_adjacent.source,
                   &source_before,
                   sizeof(source_before)) == 0);
    TEST_CHECK(memcmp(
                   &output_source_adjacent.clearance,
                   &expected_clearance,
                   sizeof(expected_clearance)) == 0);
    return 0U;
}

/* 验证空参数和损坏来源失败关闭，非空输出不保留旧余量或比较结果。 */
static uint32_t TestSafetyMotionClearance_InvalidSourceAndClear(void)
{
    SafetyInputAssembly assembly =
        SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input;
    SafetyInputSnapshot source_before;
    SafetyMotionProtectionClearance clearance;

    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &source_input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    (void)memcpy(&source_before, &source_input, sizeof(source_before));
    TEST_CHECK(SafetyMotionClearanceProjection_Evaluate(
                   &source_input,
                   UINT64_C(1),
                   NULL) ==
               SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(
                   &source_input,
                   &source_before,
                   sizeof(source_input)) == 0);
    TEST_CHECK(SafetyMotionClearanceProjection_Evaluate(
                   NULL,
                   UINT64_C(1),
                   NULL) ==
               SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_INVALID_ARGUMENT);

    (void)memset(&clearance, 0xA5, sizeof(clearance));
    TEST_CHECK(SafetyMotionClearanceProjection_Evaluate(
                   NULL,
                   UINT64_C(1),
                   &clearance) ==
               SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyMotionClearance_IsZero(&clearance));

    source_input.position_raw_count++;
    (void)memcpy(&source_before, &source_input, sizeof(source_before));
    (void)memset(&clearance, 0xA5, sizeof(clearance));
    TEST_CHECK(SafetyMotionClearanceProjection_Evaluate(
                   &source_input,
                   UINT64_C(1),
                   &clearance) ==
               SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_SOURCE_INVALID);
    TEST_CHECK(TestSafetyMotionClearance_IsZero(&clearance));
    TEST_CHECK(memcmp(
                   &source_input,
                   &source_before,
                   sizeof(source_input)) == 0);
    return 0U;
}

/* 依次执行全部候选余量用例；返回首个失败源码行。 */
int main(void)
{
    uint32_t result;

    result = TestSafetyMotionClearance_ExactProjection();
    if (result == 0U) {
        result = TestSafetyMotionClearance_NoDirectionMapping();
    }
    if (result == 0U) {
        result = TestSafetyMotionClearance_ExtremeRange();
    }
    if (result == 0U) {
        result = TestSafetyMotionClearance_InputOutputOverlap();
    }
    if (result == 0U) {
        result = TestSafetyMotionClearance_InvalidSourceAndClear();
    }

    return (result == 0U) ? 0 : (int)result;
}
