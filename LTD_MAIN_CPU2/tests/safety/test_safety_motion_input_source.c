/*
 * 测试目标：验证 host-only 运动观察投影的正向映射、别名先决门禁和失败关闭边界。
 * 证据边界：只使用纯值 fake receipt，不调用运动控制、硬件、全局状态或产品运行入口。
 */
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "safety_motion_input_source_candidate.h"

#define TEST_CHECK(condition)               \
    do {                                    \
        if (!(condition)) {                 \
            return (uint32_t)__LINE__;      \
        }                                   \
    } while (0)

typedef struct {
    uint64_t prefix;
    SafetyInputMotionSource value;
} TestSafetyMotionInputShiftedSource;

typedef struct {
    uint64_t prefix;
    SafetyMotionInputSourceCandidateObservation value;
} TestSafetyMotionInputShiftedObservation;

/* host-only 重叠布局使用 union，形成 MISRA C:2012 Rule 19.2 偏离候选。 */
typedef union {
    SafetyMotionInputSourceCandidateObservation observation;
    SafetyInputMotionSource source;
    TestSafetyMotionInputShiftedSource shifted_source;
    TestSafetyMotionInputShiftedObservation shifted_observation;
} TestSafetyMotionInputOverlapArena;

/* 产品内部投影的重叠保持向量独立于 host-only 候选包装层。 */
typedef union {
    SafetyMotionSourceObservation observation;
    SafetyInputMotionSource source;
} TestSafetyMotionProductInputOverlapArena;

typedef struct {
    SafetyMotionInputSourceCandidateObservation observation;
    SafetyInputMotionSource source;
} TestSafetyMotionInputAdjacentArena;

typedef struct {
    SafetyInputMotionSource source;
    SafetyMotionInputSourceCandidateObservation observation;
} TestSafetyMotionInputReverseAdjacentArena;

_Static_assert(offsetof(TestSafetyMotionInputShiftedSource, value) == 8UL,
               "shifted source offset changed");
_Static_assert(offsetof(TestSafetyMotionInputShiftedObservation, value) == 8UL,
               "shifted observation offset changed");
_Static_assert(offsetof(TestSafetyMotionInputShiftedSource, value) <
                   sizeof(SafetyMotionInputSourceCandidateObservation),
               "shifted source must overlap observation");
_Static_assert(offsetof(TestSafetyMotionInputShiftedObservation, value) <
                   sizeof(SafetyInputMotionSource),
               "shifted observation must overlap source");
_Static_assert(offsetof(TestSafetyMotionInputAdjacentArena, source) ==
                   sizeof(SafetyMotionInputSourceCandidateObservation),
               "observation and source must be adjacent");
_Static_assert(offsetof(TestSafetyMotionInputReverseAdjacentArena,
                        observation) == sizeof(SafetyInputMotionSource),
               "source and observation must be reverse adjacent");

/*
 * 函数用途：生成全部候选门禁通过的单一冻结运动观察。
 * 调用场景：各正向和失败关闭测试建立独立基线时调用。
 * 关键约束：身份、代次、标签、时间以及实际运动事实必须彼此自洽。
 */
static SafetyMotionInputSourceCandidateObservation
TestSafetyMotionInput_MakeValidObservation(void)
{
    SafetyMotionInputSourceCandidateObservation observation;

    (void)memset(&observation, 0, sizeof(observation));
    observation.boot_incarnation_id = UINT64_C(0x1122334455667788);
    observation.safety_session_epoch_id = UINT64_C(0x1020304050607080);
    observation.actual_motion_source_identity =
        UINT64_C(0x3132333435363738);
    observation.expected_motion_source_identity =
        observation.actual_motion_source_identity;
    observation.capture_time_ms = UINT64_C(1000);
    observation.observed_at_ms = UINT64_C(1010);
    observation.expire_time_ms = UINT64_C(1020);
    observation.time_domain_id = 3U;
    observation.generation_before = 11U;
    observation.generation_after = 11U;
    observation.fact_receipt_tag = 101U;
    observation.accepted_action_receipt_tag = 102U;
    observation.applied_action_receipt_tag = 103U;
    observation.expected_accepted_action_receipt_tag = 102U;
    observation.expected_applied_action_receipt_tag = 103U;
    observation.validity =
        SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_VALIDITY_ACCEPTED;
    observation.actual_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_UP;
    observation.actual_speed_x100 = 250U;
    observation.reserved0 = 0U;
    return observation;
}

/*
 * 函数用途：直接验证产品 Safety 运动输入纯值投影的成功和失败语义。
 * 调用场景：候选包装测试前先确认产品函数本身不会被包装层清零或别名门禁掩盖。
 * 关键约束：对象独立后的失败清零输出；对象重叠时必须保持完整对象表示。
 */
static uint32_t TestSafetyMotionInput_ProductProjection(void)
{
    SafetyMotionInputSourceCandidateObservation candidate_observation =
        TestSafetyMotionInput_MakeValidObservation();
    SafetyMotionSourceObservation observation;
    SafetyInputMotionSource source;
    SafetyInputMotionSource zero_source;
    TestSafetyMotionProductInputOverlapArena overlap_arena;
    TestSafetyMotionProductInputOverlapArena overlap_before;

    (void)memset(&observation, 0, sizeof(observation));
    observation.boot_incarnation_id =
        candidate_observation.boot_incarnation_id;
    observation.safety_session_epoch_id =
        candidate_observation.safety_session_epoch_id;
    observation.actual_motion_source_identity =
        candidate_observation.actual_motion_source_identity;
    observation.expected_motion_source_identity =
        candidate_observation.expected_motion_source_identity;
    observation.capture_time_ms = candidate_observation.capture_time_ms;
    observation.observed_at_ms = candidate_observation.observed_at_ms;
    observation.expire_time_ms = candidate_observation.expire_time_ms;
    observation.time_domain_id = candidate_observation.time_domain_id;
    observation.generation_before = candidate_observation.generation_before;
    observation.generation_after = candidate_observation.generation_after;
    observation.fact_receipt_tag = candidate_observation.fact_receipt_tag;
    observation.accepted_action_receipt_tag =
        candidate_observation.accepted_action_receipt_tag;
    observation.applied_action_receipt_tag =
        candidate_observation.applied_action_receipt_tag;
    observation.expected_accepted_action_receipt_tag =
        candidate_observation.expected_accepted_action_receipt_tag;
    observation.expected_applied_action_receipt_tag =
        candidate_observation.expected_applied_action_receipt_tag;
    observation.validity = SAFETY_MOTION_SOURCE_VALIDITY_ACCEPTED;
    observation.actual_direction = candidate_observation.actual_direction;
    observation.actual_speed_x100 = candidate_observation.actual_speed_x100;

    (void)memset(&source, 0xA5, sizeof(source));
    TEST_CHECK(SafetyMotionSource_Project(&observation, &source) ==
               SAFETY_MOTION_SOURCE_RESULT_OK);
    TEST_CHECK(source.fact_receipt_tag == observation.fact_receipt_tag);
    TEST_CHECK(source.actual_direction == observation.actual_direction);
    TEST_CHECK(source.actual_speed_x100 == observation.actual_speed_x100);

    (void)memset(&zero_source, 0, sizeof(zero_source));
    observation.generation_after++;
    (void)memset(&source, 0xA5, sizeof(source));
    TEST_CHECK(SafetyMotionSource_Project(&observation, &source) ==
               SAFETY_MOTION_SOURCE_RESULT_GENERATION_INVALID);
    TEST_CHECK(memcmp(&source, &zero_source, sizeof(source)) == 0);

    (void)memset(&source, 0xA5, sizeof(source));
    TEST_CHECK(SafetyMotionSource_Project(NULL, &source) ==
               SAFETY_MOTION_SOURCE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&source, &zero_source, sizeof(source)) == 0);

    (void)memset(&overlap_arena, 0xA5, sizeof(overlap_arena));
    (void)memcpy(&overlap_before, &overlap_arena, sizeof(overlap_before));
    TEST_CHECK(SafetyMotionSource_Project(
                   &overlap_arena.observation,
                   &overlap_arena.source) ==
               SAFETY_MOTION_SOURCE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(
                   &overlap_arena,
                   &overlap_before,
                   sizeof(overlap_arena)) == 0);
    return 0U;
}

/*
 * 函数用途：统一检查失败分类和独立输出清零语义。
 * 调用场景：各门禁负向向量完成单字段扰动后调用。
 * 关键约束：返回值必须精确匹配，输出对象全部字节必须为零。
 */
static uint32_t TestSafetyMotionInput_ExpectFailure(
    const SafetyMotionInputSourceCandidateObservation *observation,
    SafetyMotionInputSourceCandidateResult expected_result)
{
    SafetyInputMotionSource source;
    SafetyInputMotionSource zero_source;
    SafetyMotionInputSourceCandidateResult result;

    (void)memset(&source, 0xA5, sizeof(source));
    (void)memset(&zero_source, 0, sizeof(zero_source));
    result = SafetyMotionInputSourceCandidate_Project(observation, &source);
    if (result != expected_result) {
        return 1U;
    }
    if (memcmp(&source, &zero_source, sizeof(source)) != 0) {
        return 2U;
    }
    return 0U;
}

/*
 * 函数用途：验证成功投影逐字段绑定冻结观察。
 * 调用场景：主测试首先确认正向基线及输出字段映射时调用。
 * 关键约束：输出只包含既有 SafetyInputMotionSource 值，不携带 fake authority。
 */
static uint32_t TestSafetyMotionInput_PositiveProjection(void)
{
    SafetyMotionInputSourceCandidateObservation observation =
        TestSafetyMotionInput_MakeValidObservation();
    SafetyInputMotionSource source;

    (void)memset(&source, 0xA5, sizeof(source));
    TEST_CHECK(SafetyMotionInputSourceCandidate_Project(
                   &observation,
                   &source) ==
               SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_OK);
    TEST_CHECK(source.boot_incarnation_id ==
               observation.boot_incarnation_id);
    TEST_CHECK(source.capture_epoch_id ==
               observation.safety_session_epoch_id);
    TEST_CHECK(source.time_domain_id == observation.time_domain_id);
    TEST_CHECK(source.generation_before == observation.generation_before);
    TEST_CHECK(source.generation_after == observation.generation_after);
    TEST_CHECK(source.fact_receipt_tag == observation.fact_receipt_tag);
    TEST_CHECK(source.accepted_action_receipt_tag ==
               observation.accepted_action_receipt_tag);
    TEST_CHECK(source.applied_action_receipt_tag ==
               observation.applied_action_receipt_tag);
    TEST_CHECK(source.actual_direction == observation.actual_direction);
    TEST_CHECK(source.actual_speed_x100 == observation.actual_speed_x100);
    TEST_CHECK(source.capture_time_ms == observation.capture_time_ms);
    return 0U;
}

/*
 * 函数用途：验证参数空值、对象重叠和双向紧邻边界。
 * 调用场景：确认 Project 的 alias-first 合同和完整对象保持语义时调用。
 * 关键约束：禁止重叠不得改写 arena，两个方向的紧邻对象都必须成功。
 */
static uint32_t TestSafetyMotionInput_ArgumentAndOverlapGate(void)
{
    SafetyMotionInputSourceCandidateObservation observation =
        TestSafetyMotionInput_MakeValidObservation();
    SafetyMotionInputSourceCandidateObservation observation_before;
    TestSafetyMotionInputOverlapArena arena;
    TestSafetyMotionInputOverlapArena arena_before;
    TestSafetyMotionInputAdjacentArena adjacent;
    TestSafetyMotionInputReverseAdjacentArena reverse_adjacent;

    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   NULL,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT) ==
               0U);

    observation_before = observation;
    TEST_CHECK(SafetyMotionInputSourceCandidate_Project(
                   &observation,
                   NULL) ==
               SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&observation,
                      &observation_before,
                      sizeof(observation)) == 0);

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(&arena.observation, &observation, sizeof(observation));
    arena_before = arena;
    TEST_CHECK(SafetyMotionInputSourceCandidate_Project(
                   &arena.observation,
                   &arena.source) ==
               SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(&arena.observation, &observation, sizeof(observation));
    arena_before = arena;
    TEST_CHECK(SafetyMotionInputSourceCandidate_Project(
                   &arena.observation,
                   &arena.shifted_source.value) ==
               SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(&arena.shifted_observation.value,
                 &observation,
                 sizeof(observation));
    arena_before = arena;
    TEST_CHECK(SafetyMotionInputSourceCandidate_Project(
                   &arena.shifted_observation.value,
                   &arena.source) ==
               SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);

    (void)memset(&adjacent, 0xA5, sizeof(adjacent));
    adjacent.observation = observation;
    TEST_CHECK(SafetyMotionInputSourceCandidate_Project(
                   &adjacent.observation,
                   &adjacent.source) ==
               SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_OK);

    (void)memset(&reverse_adjacent, 0xA5, sizeof(reverse_adjacent));
    reverse_adjacent.observation = observation;
    TEST_CHECK(SafetyMotionInputSourceCandidate_Project(
                   &reverse_adjacent.observation,
                   &reverse_adjacent.source) ==
               SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_OK);
    return 0U;
}

/*
 * 函数用途：验证 boot、session、时域和实际运动来源身份门禁。
 * 调用场景：扰动每个身份值和实际/期望来源关系时调用。
 * 关键约束：零值、全 1 保留值和来源不匹配均失败关闭。
 */
static uint32_t TestSafetyMotionInput_IdentityAndSourceGates(void)
{
    SafetyMotionInputSourceCandidateObservation baseline =
        TestSafetyMotionInput_MakeValidObservation();
    SafetyMotionInputSourceCandidateObservation observation;

    observation = baseline;
    observation.boot_incarnation_id = UINT64_C(0);
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);
    observation = baseline;
    observation.boot_incarnation_id = UINT64_MAX;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);
    observation = baseline;
    observation.safety_session_epoch_id = UINT64_C(0);
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);
    observation = baseline;
    observation.safety_session_epoch_id = UINT64_MAX;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);
    observation = baseline;
    observation.time_domain_id = 0U;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);
    observation = baseline;
    observation.time_domain_id = UINT32_MAX;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);
    observation = baseline;
    observation.actual_motion_source_identity = UINT64_C(0);
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);
    observation = baseline;
    observation.expected_motion_source_identity = UINT64_MAX;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);
    observation = baseline;
    observation.actual_motion_source_identity = UINT64_MAX;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);
    observation = baseline;
    observation.expected_motion_source_identity = UINT64_C(0);
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);
    observation = baseline;
    observation.actual_motion_source_identity++;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_SOURCE_MISMATCH) ==
               0U);
    return 0U;
}

/*
 * 函数用途：验证双读代次的活动值域和稳定关系。
 * 调用场景：扰动 generation before/after 的零值、终止值和不一致值时调用。
 * 关键约束：两个代次都必须处于正常域且完全相等。
 */
static uint32_t TestSafetyMotionInput_GenerationGate(void)
{
    SafetyMotionInputSourceCandidateObservation baseline =
        TestSafetyMotionInput_MakeValidObservation();
    SafetyMotionInputSourceCandidateObservation observation;

    observation = baseline;
    observation.generation_before = 0U;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_GENERATION_INVALID) ==
               0U);
    observation = baseline;
    observation.generation_after = 0U;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_GENERATION_INVALID) ==
               0U);
    observation = baseline;
    observation.generation_before = UINT32_MAX;
    observation.generation_after = UINT32_MAX;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_GENERATION_INVALID) ==
               0U);
    observation = baseline;
    observation.generation_before = UINT32_MAX - 1U;
    observation.generation_after = UINT32_MAX - 1U;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_GENERATION_INVALID) ==
               0U);
    observation = baseline;
    observation.generation_after++;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_GENERATION_INVALID) ==
               0U);
    return 0U;
}

/*
 * 函数用途：验证事实、接受动作和应用动作 receipt 标签门禁。
 * 调用场景：扰动活动值域以及 accepted/applied 对应期望绑定时调用。
 * 关键约束：全部五个标签必须活动，两个动作标签必须分别精确匹配。
 */
static uint32_t TestSafetyMotionInput_ReceiptGate(void)
{
    SafetyMotionInputSourceCandidateObservation baseline =
        TestSafetyMotionInput_MakeValidObservation();
    SafetyMotionInputSourceCandidateObservation observation;

    observation = baseline;
    observation.fact_receipt_tag = 0U;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_INVALID) ==
               0U);
    observation = baseline;
    observation.fact_receipt_tag = UINT32_MAX;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_INVALID) ==
               0U);
    observation = baseline;
    observation.accepted_action_receipt_tag = 0U;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_INVALID) ==
               0U);
    observation = baseline;
    observation.accepted_action_receipt_tag = UINT32_MAX;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_INVALID) ==
               0U);
    observation = baseline;
    observation.applied_action_receipt_tag = 0U;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_INVALID) ==
               0U);
    observation = baseline;
    observation.applied_action_receipt_tag = UINT32_MAX;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_INVALID) ==
               0U);
    observation = baseline;
    observation.expected_accepted_action_receipt_tag = 0U;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_INVALID) ==
               0U);
    observation = baseline;
    observation.expected_accepted_action_receipt_tag = UINT32_MAX;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_INVALID) ==
               0U);
    observation = baseline;
    observation.expected_applied_action_receipt_tag = 0U;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_INVALID) ==
               0U);
    observation = baseline;
    observation.expected_applied_action_receipt_tag = UINT32_MAX;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_INVALID) ==
               0U);
    observation = baseline;
    observation.accepted_action_receipt_tag++;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_INVALID) ==
               0U);
    observation = baseline;
    observation.applied_action_receipt_tag++;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_INVALID) ==
               0U);
    return 0U;
}

/*
 * 函数用途：验证显式有效性三态和保留字段规范零值。
 * 调用场景：扰动 observation 控制字段时调用。
 * 关键约束：只有显式 ACCEPTED 且 reserved0 为零才可继续投影。
 */
static uint32_t TestSafetyMotionInput_ValidityAndReservedGates(void)
{
    SafetyMotionInputSourceCandidateObservation baseline =
        TestSafetyMotionInput_MakeValidObservation();
    SafetyMotionInputSourceCandidateObservation observation;

    observation = baseline;
    observation.validity =
        SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_VALIDITY_UNKNOWN;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_VALIDITY_REJECTED) ==
               0U);
    observation = baseline;
    observation.validity =
        SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_VALIDITY_REJECTED;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_VALIDITY_REJECTED) ==
               0U);
    observation = baseline;
    observation.validity = (SafetyMotionInputSourceCandidateValidity)3;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_VALIDITY_REJECTED) ==
               0U);
    observation = baseline;
    observation.reserved0 = 1U;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_OBSERVATION_INVALID) ==
               0U);
    return 0U;
}

/*
 * 函数用途：验证 capture、observed 和 expire 的半开时间关系。
 * 调用场景：检查相等边界、时间倒退和过期边界时调用。
 * 关键约束：capture 可等于 observed，observed 必须严格小于 expire。
 */
static uint32_t TestSafetyMotionInput_TimeGate(void)
{
    SafetyMotionInputSourceCandidateObservation baseline =
        TestSafetyMotionInput_MakeValidObservation();
    SafetyMotionInputSourceCandidateObservation observation;
    SafetyInputMotionSource source;

    observation = baseline;
    observation.capture_time_ms = observation.observed_at_ms;
    TEST_CHECK(SafetyMotionInputSourceCandidate_Project(
                   &observation,
                   &source) ==
               SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_OK);
    observation = baseline;
    observation.capture_time_ms = observation.observed_at_ms + UINT64_C(1);
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID) ==
               0U);
    observation = baseline;
    observation.observed_at_ms = observation.expire_time_ms;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID) ==
               0U);
    observation = baseline;
    observation.observed_at_ms = observation.expire_time_ms + UINT64_C(1);
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID) ==
               0U);
    return 0U;
}

/*
 * 函数用途：验证方向枚举与速度的规范化组合。
 * 调用场景：检查 STOPPED、UP、DOWN、未知方向和速度边界时调用。
 * 关键约束：本层拒绝零值和全 1 运动速度，但接受 UINT32_MAX 前一值。
 */
static uint32_t TestSafetyMotionInput_DirectionAndSpeedGate(void)
{
    SafetyMotionInputSourceCandidateObservation baseline =
        TestSafetyMotionInput_MakeValidObservation();
    SafetyMotionInputSourceCandidateObservation observation;
    SafetyInputMotionSource source;

    observation = baseline;
    observation.actual_direction =
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    observation.actual_speed_x100 = 0U;
    TEST_CHECK(SafetyMotionInputSourceCandidate_Project(
                   &observation,
                   &source) ==
               SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_OK);
    observation = baseline;
    observation.actual_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN;
    observation.actual_speed_x100 = 1U;
    TEST_CHECK(SafetyMotionInputSourceCandidate_Project(
                   &observation,
                   &source) ==
               SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_OK);
    observation = baseline;
    observation.actual_speed_x100 = UINT32_MAX - 1U;
    TEST_CHECK(SafetyMotionInputSourceCandidate_Project(
                   &observation,
                   &source) ==
               SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_OK);

    observation = baseline;
    observation.actual_direction =
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    observation.actual_speed_x100 = 1U;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_MOTION_INVALID) ==
               0U);
    observation = baseline;
    observation.actual_speed_x100 = 0U;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_MOTION_INVALID) ==
               0U);
    observation = baseline;
    observation.actual_speed_x100 = UINT32_MAX;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_MOTION_INVALID) ==
               0U);
    observation = baseline;
    observation.actual_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN;
    observation.actual_speed_x100 = 0U;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_MOTION_INVALID) ==
               0U);
    observation = baseline;
    observation.actual_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN;
    observation.actual_speed_x100 = UINT32_MAX;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_MOTION_INVALID) ==
               0U);
    observation = baseline;
    observation.actual_direction = (SafetyFixedFrequencyDirection)3;
    TEST_CHECK(TestSafetyMotionInput_ExpectFailure(
                   &observation,
                   SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_MOTION_INVALID) ==
               0U);
    return 0U;
}

/*
 * 函数用途：按固定顺序执行运动输入投影的全部主机向量。
 * 调用场景：由严格 C11 主机构建启动独立测试程序时调用。
 * 关键约束：首个失败行号用于诊断，失败返回非零，成功输出固定文本。
 */
int main(void)
{
    uint32_t failure_line;

    failure_line = TestSafetyMotionInput_ProductProjection();
    if (failure_line == 0U) {
        failure_line = TestSafetyMotionInput_PositiveProjection();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetyMotionInput_ArgumentAndOverlapGate();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetyMotionInput_IdentityAndSourceGates();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetyMotionInput_GenerationGate();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetyMotionInput_ReceiptGate();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetyMotionInput_ValidityAndReservedGates();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetyMotionInput_TimeGate();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetyMotionInput_DirectionAndSpeedGate();
    }
    if (failure_line != 0U) {
        (void)printf("safety motion input source test failed at line %lu\n",
                     (unsigned long)failure_line);
        return 1;
    }

    (void)printf("safety motion input source test passed\n");
    return 0;
}
