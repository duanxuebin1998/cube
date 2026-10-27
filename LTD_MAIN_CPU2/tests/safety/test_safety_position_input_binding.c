/*
 * 测试职责：验证复合安全输入与位置坐标候选的三字段逐值绑定和失败关闭行为。
 * 执行边界：仅使用主机内存值，不解释真实位置源或工程单位，也不构造运行态输入或发布结果。
 */
#include "safety_position_input_binding_candidate.h"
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

#define TEST_BINDING_OBJECT_SNAPSHOT 0U
#define TEST_BINDING_OBJECT_CONTRACT 1U
#define TEST_BINDING_OBJECT_RAW_SAMPLE 2U
#define TEST_BINDING_OBJECT_VALUE 3U
#define TEST_BINDING_OBJECT_NONE 4U

typedef struct {
    uint64_t prefix;
    SafetyInputSnapshot value;
} TestSafetyPositionBindingShiftedSnapshot;

typedef struct {
    uint64_t prefix;
    SafetyPositionCoordinateCandidate value;
} TestSafetyPositionBindingShiftedContract;

typedef struct {
    uint64_t prefix;
    SafetyPositionCoordinateCandidateRawSample value;
} TestSafetyPositionBindingShiftedRawSample;

typedef struct {
    uint64_t prefix;
    SafetyPositionCoordinateCandidateValue value;
} TestSafetyPositionBindingShiftedValue;

typedef union {
    SafetyInputSnapshot snapshot;
    SafetyPositionCoordinateCandidate contract;
    SafetyPositionCoordinateCandidateRawSample raw_sample;
    SafetyPositionCoordinateCandidateValue value;
    TestSafetyPositionBindingShiftedSnapshot shifted_snapshot;
    TestSafetyPositionBindingShiftedContract shifted_contract;
    TestSafetyPositionBindingShiftedRawSample shifted_raw_sample;
    TestSafetyPositionBindingShiftedValue shifted_value;
} TestSafetyPositionBindingOverlapArena;

typedef struct {
    SafetyInputSnapshot snapshot;
    SafetyPositionCoordinateCandidate contract;
    SafetyPositionCoordinateCandidateRawSample raw_sample;
} TestSafetyPositionBindingFixture;

_Static_assert(
    offsetof(TestSafetyPositionBindingShiftedSnapshot, value) > 0UL,
    "shifted snapshot must have a positive offset");
_Static_assert(
    offsetof(TestSafetyPositionBindingShiftedContract, value) > 0UL,
    "shifted contract must have a positive offset");
_Static_assert(
    offsetof(TestSafetyPositionBindingShiftedRawSample, value) > 0UL,
    "shifted raw sample must have a positive offset");
_Static_assert(
    offsetof(TestSafetyPositionBindingShiftedValue, value) > 0UL,
    "shifted value must have a positive offset");
_Static_assert(
    offsetof(TestSafetyPositionBindingShiftedSnapshot, value) <
        sizeof(SafetyPositionCoordinateCandidateRawSample),
    "shifted snapshot must overlap every base object");
_Static_assert(
    offsetof(TestSafetyPositionBindingShiftedContract, value) <
        sizeof(SafetyPositionCoordinateCandidateRawSample),
    "shifted contract must overlap every base object");
_Static_assert(
    offsetof(TestSafetyPositionBindingShiftedRawSample, value) <
        sizeof(SafetyPositionCoordinateCandidateRawSample),
    "shifted raw sample must overlap every base object");
_Static_assert(
    offsetof(TestSafetyPositionBindingShiftedValue, value) <
        sizeof(SafetyPositionCoordinateCandidateRawSample),
    "shifted value must overlap every base object");

/* 建立不依赖产品默认值或真实单位映射的有效坐标定义。 */
static SafetyPositionCoordinateCandidateDefinition
TestSafetyPositionBinding_MakeDefinition(void)
{
    SafetyPositionCoordinateCandidateDefinition definition;

    (void)memset(&definition, 0, sizeof(definition));
    definition.position_source_identity =
        UINT64_C(0x8877665544332211);
    definition.engineering_origin = INT64_C(-100);
    definition.engineering_min = INT64_C(-20000);
    definition.engineering_max = INT64_C(20000);
    definition.coordinate_contract_id = 7U;
    definition.coordinate_contract_generation = 9U;
    definition.engineering_unit_contract_id = 11U;
    definition.position_count_mode =
        (uint32_t)
            SAFETY_POSITION_COORDINATE_CANDIDATE_COUNT_MODE_ENCODER;
    definition.position_source_auto_switch =
        SAFETY_POSITION_COORDINATE_CANDIDATE_AUTO_SWITCH_DISABLED;
    definition.raw_baseline_receipt_tag = 13U;
    definition.raw_baseline_count = 4990;
    definition.polarity =
        (int32_t)SAFETY_POSITION_COORDINATE_CANDIDATE_POLARITY_SAME;
    definition.scale_numerator = 5U;
    definition.scale_denominator = 2U;
    definition.raw_min_count = -1000;
    definition.raw_max_count = 10000;
    definition.rounding_rule =
        (uint32_t)
            SAFETY_POSITION_COORDINATE_CANDIDATE_ROUND_NEAREST_TIES_AWAY;
    return definition;
}

/* 构造互相一致的复合输入、坐标合同和 raw 样本。 */
static uint32_t TestSafetyPositionBinding_MakeFixture(
    TestSafetyPositionBindingFixture *fixture)
{
    SafetyInputAssembly assembly =
        SafetyTest_MakeInputAssembly();
    SafetyPositionCoordinateCandidateDefinition definition =
        TestSafetyPositionBinding_MakeDefinition();

    (void)memset(fixture, 0, sizeof(*fixture));
    TEST_CHECK(SafetyInputSnapshot_Build(
                   &assembly, &fixture->snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyPositionCoordinateCandidate_Build(
                   &definition, &fixture->contract) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);

    fixture->raw_sample.position_source_identity =
        fixture->contract.definition.position_source_identity;
    fixture->raw_sample.coordinate_contract_id =
        fixture->contract.definition.coordinate_contract_id;
    fixture->raw_sample.coordinate_contract_generation =
        fixture->contract.definition.coordinate_contract_generation;
    fixture->raw_sample.position_count_mode =
        fixture->contract.definition.position_count_mode;
    fixture->raw_sample.position_generation =
        fixture->snapshot.position_generation;
    fixture->raw_sample.position_value_receipt_tag =
        fixture->snapshot.position_value_receipt_tag;
    fixture->raw_sample.raw_baseline_receipt_tag =
        fixture->contract.definition.raw_baseline_receipt_tag;
    fixture->raw_sample.position_raw_count =
        fixture->snapshot.position_raw_count;
    return 0U;
}

/* 检查任意对象表示是否全部为零。 */
static bool TestSafetyPositionBinding_IsZero(
    const unsigned char *object,
    size_t size)
{
    size_t index;

    for (index = 0U; index < size; index++) {
        if (object[index] != 0U) {
            return false;
        }
    }
    return true;
}

/* 绑定失败时核对结果码和独立输出全零。 */
static uint32_t TestSafetyPositionBinding_ExpectFailure(
    const SafetyInputSnapshot *snapshot,
    const SafetyPositionCoordinateCandidate *contract,
    const SafetyPositionCoordinateCandidateRawSample *raw_sample,
    SafetyPositionCoordinateCandidateResult expected)
{
    SafetyPositionCoordinateCandidateValue value;

    (void)memset(&value, 0xA5, sizeof(value));
    TEST_CHECK(SafetyPositionInputBindingCandidate_BindAndConvert(
                   snapshot, contract, raw_sample, &value) == expected);
    TEST_CHECK(TestSafetyPositionBinding_IsZero(
        (const unsigned char *)&value, sizeof(value)));
    return 0U;
}

/* 验证同一快照三元组成功换算并可继续执行受检窄化。 */
static uint32_t TestSafetyPositionBinding_Success(void)
{
    TestSafetyPositionBindingFixture fixture;
    SafetyPositionCoordinateCandidateValue value;
    int32_t engineering_value;

    TEST_CHECK(TestSafetyPositionBinding_MakeFixture(&fixture) == 0U);
    TEST_CHECK(SafetyPositionInputBindingCandidate_BindAndConvert(
                   &fixture.snapshot,
                   &fixture.contract,
                   &fixture.raw_sample,
                   &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(value.position_raw_count ==
               fixture.snapshot.position_raw_count);
    TEST_CHECK(value.position_generation ==
               fixture.snapshot.position_generation);
    TEST_CHECK(value.position_value_receipt_tag ==
               fixture.snapshot.position_value_receipt_tag);
    TEST_CHECK(value.engineering_value == INT64_C(-75));
    TEST_CHECK(SafetyPositionInputBindingCandidate_ValueMatchesSnapshot(
        &fixture.snapshot, &fixture.contract, &value));

    engineering_value = 1;
    TEST_CHECK(
        SafetyPositionCoordinateCandidate_NarrowEngineeringValueToInt32(
            &fixture.contract,
            &value,
            fixture.contract.definition.engineering_unit_contract_id,
            &engineering_value) ==
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(engineering_value == -75);
    return 0U;
}

/* 验证 raw、generation 和 receipt 任一交叉拼接均失败关闭。 */
static uint32_t TestSafetyPositionBinding_TripleMismatch(void)
{
    TestSafetyPositionBindingFixture fixture;
    SafetyPositionCoordinateCandidateRawSample raw_sample;
    uint32_t result;

    TEST_CHECK(TestSafetyPositionBinding_MakeFixture(&fixture) == 0U);
    raw_sample = fixture.raw_sample;
    raw_sample.position_raw_count++;
    result = TestSafetyPositionBinding_ExpectFailure(
        &fixture.snapshot,
        &fixture.contract,
        &raw_sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INPUT_POSITION_MISMATCH);
    TEST_CHECK(result == 0U);

    raw_sample = fixture.raw_sample;
    raw_sample.position_generation++;
    result = TestSafetyPositionBinding_ExpectFailure(
        &fixture.snapshot,
        &fixture.contract,
        &raw_sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INPUT_POSITION_MISMATCH);
    TEST_CHECK(result == 0U);

    raw_sample = fixture.raw_sample;
    raw_sample.position_value_receipt_tag++;
    result = TestSafetyPositionBinding_ExpectFailure(
        &fixture.snapshot,
        &fixture.contract,
        &raw_sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INPUT_POSITION_MISMATCH);
    TEST_CHECK(result == 0U);
    return 0U;
}

/* 验证快照损坏及已有坐标合同错误保持原有精确失败码。 */
static uint32_t TestSafetyPositionBinding_InvalidInputs(void)
{
    TestSafetyPositionBindingFixture fixture;
    SafetyInputSnapshot snapshot;
    SafetyPositionCoordinateCandidate contract;
    SafetyPositionCoordinateCandidateRawSample raw_sample;
    uint32_t result;

    TEST_CHECK(TestSafetyPositionBinding_MakeFixture(&fixture) == 0U);

    snapshot = fixture.snapshot;
    snapshot.position_raw_count++;
    result = TestSafetyPositionBinding_ExpectFailure(
        &snapshot,
        &fixture.contract,
        &fixture.raw_sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INPUT_SNAPSHOT_INVALID);
    TEST_CHECK(result == 0U);

    contract = fixture.contract;
    contract.contract_crc32c ^= 1U;
    result = TestSafetyPositionBinding_ExpectFailure(
        &fixture.snapshot,
        &contract,
        &fixture.raw_sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_CONTRACT_INVALID);
    TEST_CHECK(result == 0U);

    raw_sample = fixture.raw_sample;
    raw_sample.position_source_identity++;
    result = TestSafetyPositionBinding_ExpectFailure(
        &fixture.snapshot,
        &fixture.contract,
        &raw_sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_SOURCE_IDENTITY_MISMATCH);
    TEST_CHECK(result == 0U);

    raw_sample = fixture.raw_sample;
    raw_sample.raw_baseline_receipt_tag++;
    result = TestSafetyPositionBinding_ExpectFailure(
        &fixture.snapshot,
        &fixture.contract,
        &raw_sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_BASELINE_RECEIPT_MISMATCH);
    TEST_CHECK(result == 0U);
    return 0U;
}

/* 验证三字段值不同的另一份有效快照不能复用旧工程值。 */
static uint32_t TestSafetyPositionBinding_ValueMatch(void)
{
    TestSafetyPositionBindingFixture fixture;
    SafetyInputAssembly assembly =
        SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot other_snapshot;
    SafetyInputSnapshot damaged_snapshot;
    SafetyPositionCoordinateCandidate damaged_contract;
    SafetyPositionCoordinateCandidateValue value;
    SafetyPositionCoordinateCandidateValue damaged_value;

    TEST_CHECK(TestSafetyPositionBinding_MakeFixture(&fixture) == 0U);
    TEST_CHECK(SafetyPositionInputBindingCandidate_BindAndConvert(
                   &fixture.snapshot,
                   &fixture.contract,
                   &fixture.raw_sample,
                   &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyPositionInputBindingCandidate_ValueMatchesSnapshot(
        &fixture.snapshot, &fixture.contract, &value));

    assembly.position.position_raw_count++;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &other_snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(!SafetyPositionInputBindingCandidate_ValueMatchesSnapshot(
        &other_snapshot, &fixture.contract, &value));

    assembly = SafetyTest_MakeInputAssembly();
    assembly.position.generation_before++;
    assembly.position.generation_after++;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &other_snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(!SafetyPositionInputBindingCandidate_ValueMatchesSnapshot(
        &other_snapshot, &fixture.contract, &value));

    assembly = SafetyTest_MakeInputAssembly();
    assembly.position.value_receipt_tag++;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &other_snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(!SafetyPositionInputBindingCandidate_ValueMatchesSnapshot(
        &other_snapshot, &fixture.contract, &value));

    damaged_snapshot = fixture.snapshot;
    damaged_snapshot.content_crc32c ^= 1U;
    TEST_CHECK(!SafetyPositionInputBindingCandidate_ValueMatchesSnapshot(
        &damaged_snapshot, &fixture.contract, &value));
    damaged_contract = fixture.contract;
    damaged_contract.contract_crc32c ^= 1U;
    TEST_CHECK(!SafetyPositionInputBindingCandidate_ValueMatchesSnapshot(
        &fixture.snapshot, &damaged_contract, &value));
    damaged_value = value;
    damaged_value.value_crc32c ^= 1U;
    TEST_CHECK(!SafetyPositionInputBindingCandidate_ValueMatchesSnapshot(
        &fixture.snapshot, &fixture.contract, &damaged_value));
    return 0U;
}

/*
 * 验证换算入口的指定对象对在精确或部分重叠时先拒绝，
 * 并保持重叠区和全部独立对象不变。
 */
static uint32_t TestSafetyPositionBinding_CheckBindOverlap(
    uint32_t left_kind,
    uint32_t right_kind,
    uint32_t shifted_kind)
{
    TestSafetyPositionBindingFixture fixture;
    TestSafetyPositionBindingFixture fixture_before;
    TestSafetyPositionBindingOverlapArena arena;
    unsigned char arena_before[sizeof(arena)];
    SafetyPositionCoordinateCandidateValue independent_value;
    SafetyPositionCoordinateCandidateValue independent_value_before;
    const SafetyInputSnapshot *snapshot;
    const SafetyPositionCoordinateCandidate *contract;
    const SafetyPositionCoordinateCandidateRawSample *raw_sample;
    SafetyPositionCoordinateCandidateValue *out_value;

    TEST_CHECK(TestSafetyPositionBinding_MakeFixture(&fixture) == 0U);
    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memset(&independent_value, 0x5A, sizeof(independent_value));
    fixture_before = fixture;
    independent_value_before = independent_value;
    (void)memcpy(arena_before, &arena, sizeof(arena_before));

    snapshot = &fixture.snapshot;
    contract = &fixture.contract;
    raw_sample = &fixture.raw_sample;
    out_value = &independent_value;

    if ((left_kind == TEST_BINDING_OBJECT_SNAPSHOT) ||
        (right_kind == TEST_BINDING_OBJECT_SNAPSHOT)) {
        snapshot = (shifted_kind == TEST_BINDING_OBJECT_SNAPSHOT) ?
            &arena.shifted_snapshot.value : &arena.snapshot;
    }
    if ((left_kind == TEST_BINDING_OBJECT_CONTRACT) ||
        (right_kind == TEST_BINDING_OBJECT_CONTRACT)) {
        contract = (shifted_kind == TEST_BINDING_OBJECT_CONTRACT) ?
            &arena.shifted_contract.value : &arena.contract;
    }
    if ((left_kind == TEST_BINDING_OBJECT_RAW_SAMPLE) ||
        (right_kind == TEST_BINDING_OBJECT_RAW_SAMPLE)) {
        raw_sample = (shifted_kind == TEST_BINDING_OBJECT_RAW_SAMPLE) ?
            &arena.shifted_raw_sample.value : &arena.raw_sample;
    }
    if ((left_kind == TEST_BINDING_OBJECT_VALUE) ||
        (right_kind == TEST_BINDING_OBJECT_VALUE)) {
        out_value = (shifted_kind == TEST_BINDING_OBJECT_VALUE) ?
            &arena.shifted_value.value : &arena.value;
    }

    TEST_CHECK(SafetyPositionInputBindingCandidate_BindAndConvert(
                   snapshot, contract, raw_sample, out_value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, arena_before, sizeof(arena)) == 0);
    TEST_CHECK(memcmp(
                   &fixture,
                   &fixture_before,
                   sizeof(fixture)) == 0);
    TEST_CHECK(memcmp(
                   &independent_value,
                   &independent_value_before,
                   sizeof(independent_value)) == 0);
    return 0U;
}

/* 验证换算入口六种对象对的精确和双向部分重叠。 */
static uint32_t TestSafetyPositionBinding_BindOverlap(void)
{
    uint32_t left_kind;
    uint32_t right_kind;
    uint32_t result;

    for (left_kind = TEST_BINDING_OBJECT_SNAPSHOT;
         left_kind < TEST_BINDING_OBJECT_NONE;
         left_kind++) {
        for (right_kind = left_kind + 1U;
             right_kind < TEST_BINDING_OBJECT_NONE;
             right_kind++) {
            result = TestSafetyPositionBinding_CheckBindOverlap(
                left_kind, right_kind, TEST_BINDING_OBJECT_NONE);
            TEST_CHECK(result == 0U);
            result = TestSafetyPositionBinding_CheckBindOverlap(
                left_kind, right_kind, left_kind);
            TEST_CHECK(result == 0U);
            result = TestSafetyPositionBinding_CheckBindOverlap(
                left_kind, right_kind, right_kind);
            TEST_CHECK(result == 0U);
        }
    }
    return 0U;
}

/* 验证值复核入口的指定对象对重叠时拒绝且不修改任何对象。 */
static uint32_t TestSafetyPositionBinding_CheckMatchOverlap(
    uint32_t left_kind,
    uint32_t right_kind,
    uint32_t shifted_kind)
{
    TestSafetyPositionBindingFixture fixture;
    TestSafetyPositionBindingFixture fixture_before;
    TestSafetyPositionBindingOverlapArena arena;
    unsigned char arena_before[sizeof(arena)];
    SafetyPositionCoordinateCandidateValue independent_value;
    SafetyPositionCoordinateCandidateValue independent_value_before;
    const SafetyInputSnapshot *snapshot;
    const SafetyPositionCoordinateCandidate *contract;
    const SafetyPositionCoordinateCandidateValue *value;

    TEST_CHECK(TestSafetyPositionBinding_MakeFixture(&fixture) == 0U);
    TEST_CHECK(SafetyPositionInputBindingCandidate_BindAndConvert(
                   &fixture.snapshot,
                   &fixture.contract,
                   &fixture.raw_sample,
                   &independent_value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    (void)memset(&arena, 0xA5, sizeof(arena));
    fixture_before = fixture;
    independent_value_before = independent_value;
    (void)memcpy(arena_before, &arena, sizeof(arena_before));

    snapshot = &fixture.snapshot;
    contract = &fixture.contract;
    value = &independent_value;
    if ((left_kind == TEST_BINDING_OBJECT_SNAPSHOT) ||
        (right_kind == TEST_BINDING_OBJECT_SNAPSHOT)) {
        snapshot = (shifted_kind == TEST_BINDING_OBJECT_SNAPSHOT) ?
            &arena.shifted_snapshot.value : &arena.snapshot;
    }
    if ((left_kind == TEST_BINDING_OBJECT_CONTRACT) ||
        (right_kind == TEST_BINDING_OBJECT_CONTRACT)) {
        contract = (shifted_kind == TEST_BINDING_OBJECT_CONTRACT) ?
            &arena.shifted_contract.value : &arena.contract;
    }
    if ((left_kind == TEST_BINDING_OBJECT_VALUE) ||
        (right_kind == TEST_BINDING_OBJECT_VALUE)) {
        value = (shifted_kind == TEST_BINDING_OBJECT_VALUE) ?
            &arena.shifted_value.value : &arena.value;
    }

    TEST_CHECK(!SafetyPositionInputBindingCandidate_ValueMatchesSnapshot(
        snapshot, contract, value));
    TEST_CHECK(memcmp(&arena, arena_before, sizeof(arena)) == 0);
    TEST_CHECK(memcmp(
                   &fixture,
                   &fixture_before,
                   sizeof(fixture)) == 0);
    TEST_CHECK(memcmp(
                   &independent_value,
                   &independent_value_before,
                   sizeof(independent_value)) == 0);
    return 0U;
}

/* 验证值复核入口三种对象对的精确和双向部分重叠。 */
static uint32_t TestSafetyPositionBinding_MatchOverlap(void)
{
    const uint32_t object_kinds[3] = {
        TEST_BINDING_OBJECT_SNAPSHOT,
        TEST_BINDING_OBJECT_CONTRACT,
        TEST_BINDING_OBJECT_VALUE};
    uint32_t left_index;
    uint32_t right_index;
    uint32_t result;

    for (left_index = 0U; left_index < 3U; left_index++) {
        for (right_index = left_index + 1U;
             right_index < 3U;
             right_index++) {
            result = TestSafetyPositionBinding_CheckMatchOverlap(
                object_kinds[left_index],
                object_kinds[right_index],
                TEST_BINDING_OBJECT_NONE);
            TEST_CHECK(result == 0U);
            result = TestSafetyPositionBinding_CheckMatchOverlap(
                object_kinds[left_index],
                object_kinds[right_index],
                object_kinds[left_index]);
            TEST_CHECK(result == 0U);
            result = TestSafetyPositionBinding_CheckMatchOverlap(
                object_kinds[left_index],
                object_kinds[right_index],
                object_kinds[right_index]);
            TEST_CHECK(result == 0U);
        }
    }
    return 0U;
}

/* 验证空参数失败关闭，独立非空输出不保留旧值。 */
static uint32_t TestSafetyPositionBinding_NullArguments(void)
{
    TestSafetyPositionBindingFixture fixture;
    SafetyPositionCoordinateCandidateValue value;
    uint32_t result;

    TEST_CHECK(TestSafetyPositionBinding_MakeFixture(&fixture) == 0U);
    TEST_CHECK(SafetyPositionInputBindingCandidate_BindAndConvert(
                   &fixture.snapshot,
                   &fixture.contract,
                   &fixture.raw_sample,
                   NULL) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);

    result = TestSafetyPositionBinding_ExpectFailure(
        NULL,
        &fixture.contract,
        &fixture.raw_sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(result == 0U);
    result = TestSafetyPositionBinding_ExpectFailure(
        &fixture.snapshot,
        NULL,
        &fixture.raw_sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(result == 0U);
    result = TestSafetyPositionBinding_ExpectFailure(
        &fixture.snapshot,
        &fixture.contract,
        NULL,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(result == 0U);

    (void)memset(&value, 0, sizeof(value));
    TEST_CHECK(!SafetyPositionInputBindingCandidate_ValueMatchesSnapshot(
        NULL, &fixture.contract, &value));
    TEST_CHECK(!SafetyPositionInputBindingCandidate_ValueMatchesSnapshot(
        &fixture.snapshot, NULL, &value));
    TEST_CHECK(!SafetyPositionInputBindingCandidate_ValueMatchesSnapshot(
        &fixture.snapshot, &fixture.contract, NULL));
    return 0U;
}

/* 验证一个输入为空时，其余非空输入与输出重叠仍在清零前拒绝。 */
static uint32_t TestSafetyPositionBinding_NullWithOverlap(void)
{
    TestSafetyPositionBindingFixture fixture;
    TestSafetyPositionBindingOverlapArena arena;
    unsigned char arena_before[sizeof(arena)];
    SafetyPositionCoordinateCandidateValue independent_value;
    SafetyPositionCoordinateCandidateValue independent_value_before;

    TEST_CHECK(TestSafetyPositionBinding_MakeFixture(&fixture) == 0U);

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(arena_before, &arena, sizeof(arena_before));
    TEST_CHECK(SafetyPositionInputBindingCandidate_BindAndConvert(
                   &arena.snapshot,
                   NULL,
                   &fixture.raw_sample,
                   &arena.value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, arena_before, sizeof(arena)) == 0);

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(arena_before, &arena, sizeof(arena_before));
    TEST_CHECK(SafetyPositionInputBindingCandidate_BindAndConvert(
                   NULL,
                   &arena.contract,
                   &fixture.raw_sample,
                   &arena.value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, arena_before, sizeof(arena)) == 0);

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(arena_before, &arena, sizeof(arena_before));
    TEST_CHECK(SafetyPositionInputBindingCandidate_BindAndConvert(
                   &fixture.snapshot,
                   NULL,
                   &arena.raw_sample,
                   &arena.value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, arena_before, sizeof(arena)) == 0);

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memset(&independent_value, 0x5A, sizeof(independent_value));
    independent_value_before = independent_value;
    (void)memcpy(arena_before, &arena, sizeof(arena_before));
    TEST_CHECK(SafetyPositionInputBindingCandidate_BindAndConvert(
                   &arena.snapshot,
                   &arena.contract,
                   NULL,
                   &independent_value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, arena_before, sizeof(arena)) == 0);
    TEST_CHECK(memcmp(
                   &independent_value,
                   &independent_value_before,
                   sizeof(independent_value)) == 0);

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memset(&independent_value, 0x5A, sizeof(independent_value));
    independent_value_before = independent_value;
    (void)memcpy(arena_before, &arena, sizeof(arena_before));
    TEST_CHECK(SafetyPositionInputBindingCandidate_BindAndConvert(
                   &arena.snapshot,
                   NULL,
                   &arena.raw_sample,
                   &independent_value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, arena_before, sizeof(arena)) == 0);
    TEST_CHECK(memcmp(
                   &independent_value,
                   &independent_value_before,
                   sizeof(independent_value)) == 0);

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memset(&independent_value, 0x5A, sizeof(independent_value));
    independent_value_before = independent_value;
    (void)memcpy(arena_before, &arena, sizeof(arena_before));
    TEST_CHECK(SafetyPositionInputBindingCandidate_BindAndConvert(
                   NULL,
                   &arena.contract,
                   &arena.raw_sample,
                   &independent_value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, arena_before, sizeof(arena)) == 0);
    TEST_CHECK(memcmp(
                   &independent_value,
                   &independent_value_before,
                   sizeof(independent_value)) == 0);
    return 0U;
}

/* 依次执行全部位置输入绑定候选用例；返回首个失败源码行。 */
int main(void)
{
    uint32_t result;

    result = TestSafetyPositionBinding_Success();
    if (result == 0U) {
        result = TestSafetyPositionBinding_TripleMismatch();
    }
    if (result == 0U) {
        result = TestSafetyPositionBinding_InvalidInputs();
    }
    if (result == 0U) {
        result = TestSafetyPositionBinding_ValueMatch();
    }
    if (result == 0U) {
        result = TestSafetyPositionBinding_BindOverlap();
    }
    if (result == 0U) {
        result = TestSafetyPositionBinding_MatchOverlap();
    }
    if (result == 0U) {
        result = TestSafetyPositionBinding_NullArguments();
    }
    if (result == 0U) {
        result = TestSafetyPositionBinding_NullWithOverlap();
    }

    return (result == 0U) ? 0 : (int)result;
}
