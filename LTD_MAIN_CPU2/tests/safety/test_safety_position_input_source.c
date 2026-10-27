/*
 * 测试目标：验证 host-only 安全位置观察投影的正向映射、别名门禁和全部失败关闭边界。
 * 证据边界：本测试只使用纯值 fake observation，不调用硬件、位置服务或产品运行入口。
 */
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "safety_position_input_source_candidate.h"

#define TEST_CHECK(condition)               \
    do {                                    \
        if (!(condition)) {                 \
            return (uint32_t)__LINE__;      \
        }                                   \
    } while (0)

typedef struct {
    uint64_t prefix;
    SafetyInputPositionSource value;
} TestSafetyPositionInputShiftedSource;

typedef struct {
    uint64_t prefix;
    SafetyPositionInputSourceCandidateObservation value;
} TestSafetyPositionInputShiftedObservation;

/* host-only 重叠布局使用 union，形成 MISRA C:2012 Rule 19.2 偏离候选。 */
typedef union {
    SafetyPositionInputSourceCandidateObservation observation;
    SafetyInputPositionSource source;
    TestSafetyPositionInputShiftedSource shifted_source;
    TestSafetyPositionInputShiftedObservation shifted_observation;
} TestSafetyPositionInputOverlapArena;

/* 产品内部投影的重叠保持向量独立于 host-only 候选包装层。 */
typedef union {
    SafetyPositionSourceObservation observation;
    SafetyInputPositionSource source;
} TestSafetyPositionProductInputOverlapArena;

typedef struct {
    SafetyPositionInputSourceCandidateObservation observation;
    SafetyInputPositionSource source;
} TestSafetyPositionInputAdjacentArena;

typedef struct {
    SafetyInputPositionSource source;
    SafetyPositionInputSourceCandidateObservation observation;
} TestSafetyPositionInputReverseAdjacentArena;

_Static_assert(offsetof(TestSafetyPositionInputShiftedSource, value) == 8UL,
               "shifted source offset changed");
_Static_assert(offsetof(TestSafetyPositionInputShiftedObservation, value) ==
                   8UL,
               "shifted observation offset changed");
_Static_assert(offsetof(TestSafetyPositionInputShiftedSource, value) <
                   sizeof(SafetyPositionInputSourceCandidateObservation),
               "shifted source must overlap observation");
_Static_assert(offsetof(TestSafetyPositionInputShiftedObservation, value) <
                   sizeof(SafetyInputPositionSource),
               "shifted observation must overlap source");
_Static_assert(offsetof(TestSafetyPositionInputAdjacentArena, source) ==
                   sizeof(SafetyPositionInputSourceCandidateObservation),
               "observation and source must be adjacent");
_Static_assert(offsetof(TestSafetyPositionInputReverseAdjacentArena,
                        observation) == sizeof(SafetyInputPositionSource),
               "source and observation must be reverse adjacent");

/*
 * 函数用途：生成全部候选门禁通过的冻结安全位置观察。
 * 调用场景：各正向和失败关闭测试建立独立基线时调用。
 * 关键约束：来源、双读代次、显式有效性和半开时间区间必须彼此自洽。
 */
static SafetyPositionInputSourceCandidateObservation
TestSafetyPositionInput_MakeValidObservation(void)
{
    SafetyPositionInputSourceCandidateObservation observation;

    (void)memset(&observation, 0, sizeof(observation));
    observation.boot_incarnation_id = UINT64_C(0x1122334455667788);
    observation.safety_session_epoch_id =
        UINT64_C(0x1020304050607080);
    observation.actual_position_source_identity =
        UINT64_C(0x2233445566778899);
    observation.expected_position_source_identity =
        observation.actual_position_source_identity;
    observation.capture_time_ms = UINT64_C(1000);
    observation.observed_at_ms = UINT64_C(1010);
    observation.expire_time_ms = UINT64_C(1011);
    observation.validity =
        SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_VALIDITY_ACCEPTED;
    observation.time_domain_id = 3U;
    observation.generation_before = 11U;
    observation.generation_after = 11U;
    observation.value_receipt_tag = 101U;
    observation.position_raw_count = -123;
    return observation;
}

/*
 * 函数用途：直接验证产品 Safety 位置输入纯值投影的成功和失败语义。
 * 调用场景：候选包装测试前先确认产品函数本身不会被包装层清零或别名门禁掩盖。
 * 关键约束：对象独立后的失败清零输出；对象重叠时必须保持完整对象表示。
 */
static uint32_t TestSafetyPositionInput_ProductProjection(void)
{
    SafetyPositionInputSourceCandidateObservation candidate_observation =
        TestSafetyPositionInput_MakeValidObservation();
    SafetyPositionSourceObservation observation;
    SafetyInputPositionSource source;
    SafetyInputPositionSource zero_source;
    TestSafetyPositionProductInputOverlapArena overlap_arena;
    TestSafetyPositionProductInputOverlapArena overlap_before;

    (void)memset(&observation, 0, sizeof(observation));
    observation.boot_incarnation_id =
        candidate_observation.boot_incarnation_id;
    observation.safety_session_epoch_id =
        candidate_observation.safety_session_epoch_id;
    observation.actual_position_source_identity =
        candidate_observation.actual_position_source_identity;
    observation.expected_position_source_identity =
        candidate_observation.expected_position_source_identity;
    observation.capture_time_ms = candidate_observation.capture_time_ms;
    observation.observed_at_ms = candidate_observation.observed_at_ms;
    observation.expire_time_ms = candidate_observation.expire_time_ms;
    observation.validity = SAFETY_POSITION_SOURCE_VALIDITY_ACCEPTED;
    observation.time_domain_id = candidate_observation.time_domain_id;
    observation.generation_before = candidate_observation.generation_before;
    observation.generation_after = candidate_observation.generation_after;
    observation.value_receipt_tag = candidate_observation.value_receipt_tag;
    observation.position_raw_count = candidate_observation.position_raw_count;

    (void)memset(&source, 0xA5, sizeof(source));
    TEST_CHECK(SafetyPositionSource_Project(&observation, &source) ==
               SAFETY_POSITION_SOURCE_RESULT_OK);
    TEST_CHECK(source.position_raw_count == observation.position_raw_count);
    TEST_CHECK(source.generation_before == observation.generation_before);
    TEST_CHECK(source.capture_time_ms == observation.capture_time_ms);

    (void)memset(&zero_source, 0, sizeof(zero_source));
    observation.generation_after++;
    (void)memset(&source, 0xA5, sizeof(source));
    TEST_CHECK(SafetyPositionSource_Project(&observation, &source) ==
               SAFETY_POSITION_SOURCE_RESULT_GENERATION_INVALID);
    TEST_CHECK(memcmp(&source, &zero_source, sizeof(source)) == 0);

    (void)memset(&source, 0xA5, sizeof(source));
    TEST_CHECK(SafetyPositionSource_Project(NULL, &source) ==
               SAFETY_POSITION_SOURCE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&source, &zero_source, sizeof(source)) == 0);

    (void)memset(&overlap_arena, 0xA5, sizeof(overlap_arena));
    (void)memcpy(&overlap_before, &overlap_arena, sizeof(overlap_before));
    TEST_CHECK(SafetyPositionSource_Project(
                   &overlap_arena.observation,
                   &overlap_arena.source) ==
               SAFETY_POSITION_SOURCE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(
                   &overlap_arena,
                   &overlap_before,
                   sizeof(overlap_arena)) == 0);
    return 0U;
}

/*
 * 函数用途：统一检查失败分类和独立输出清零语义。
 * 调用场景：各门禁负向向量完成单字段扰动后调用。
 * 关键约束：返回值必须精确匹配，输出对象的全部字节必须为零。
 */
static uint32_t TestSafetyPositionInput_ExpectFailure(
    const SafetyPositionInputSourceCandidateObservation *observation,
    SafetyPositionInputSourceCandidateResult expected_result)
{
    SafetyInputPositionSource source;
    SafetyInputPositionSource zero_source;
    SafetyPositionInputSourceCandidateResult result;

    (void)memset(&source, 0xA5, sizeof(source));
    (void)memset(&zero_source, 0, sizeof(zero_source));
    result = SafetyPositionInputSourceCandidate_Project(observation, &source);
    if (result != expected_result) {
        return 1U;
    }
    if (memcmp(&source, &zero_source, sizeof(source)) != 0) {
        return 2U;
    }
    return 0U;
}

/*
 * 函数用途：验证成功投影逐字段绑定及 raw int32 全域端点。
 * 调用场景：主测试首先确认基线、INT32_MIN 和 INT32_MAX 时调用。
 * 关键约束：raw 值不设置额外业务范围，输出填充字节由候选整体清零。
 */
static uint32_t TestSafetyPositionInput_PositiveProjection(void)
{
    SafetyPositionInputSourceCandidateObservation observation =
        TestSafetyPositionInput_MakeValidObservation();
    SafetyInputPositionSource source;

    (void)memset(&source, 0xA5, sizeof(source));
    TEST_CHECK(SafetyPositionInputSourceCandidate_Project(
                   &observation,
                   &source) ==
               SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_OK);
    TEST_CHECK(source.boot_incarnation_id ==
               observation.boot_incarnation_id);
    TEST_CHECK(source.capture_epoch_id ==
               observation.safety_session_epoch_id);
    TEST_CHECK(source.time_domain_id == observation.time_domain_id);
    TEST_CHECK(source.generation_before == observation.generation_before);
    TEST_CHECK(source.generation_after == observation.generation_after);
    TEST_CHECK(source.value_receipt_tag == observation.value_receipt_tag);
    TEST_CHECK(source.position_raw_count == observation.position_raw_count);
    TEST_CHECK(source.capture_time_ms == observation.capture_time_ms);

    observation.position_raw_count = INT32_MIN;
    TEST_CHECK(SafetyPositionInputSourceCandidate_Project(
                   &observation,
                   &source) ==
               SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_OK);
    TEST_CHECK(source.position_raw_count == INT32_MIN);

    observation.position_raw_count = INT32_MAX;
    TEST_CHECK(SafetyPositionInputSourceCandidate_Project(
                   &observation,
                   &source) ==
               SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_OK);
    TEST_CHECK(source.position_raw_count == INT32_MAX);
    return 0U;
}

/*
 * 函数用途：验证 NULL、精确重叠、双向部分重叠和双向紧邻边界。
 * 调用场景：确认 Project 的 alias-first 合同和对象保持语义时调用。
 * 关键约束：禁止重叠保持完整 arena，紧邻对象不被误判且必须成功。
 */
static uint32_t TestSafetyPositionInput_ArgumentAndOverlapGate(void)
{
    SafetyPositionInputSourceCandidateObservation observation =
        TestSafetyPositionInput_MakeValidObservation();
    SafetyPositionInputSourceCandidateObservation observation_before;
    TestSafetyPositionInputOverlapArena arena;
    TestSafetyPositionInputOverlapArena arena_before;
    TestSafetyPositionInputAdjacentArena adjacent;
    TestSafetyPositionInputReverseAdjacentArena reverse_adjacent;

    TEST_CHECK(TestSafetyPositionInput_ExpectFailure(
                   NULL,
                   SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT) ==
               0U);
    observation_before = observation;
    TEST_CHECK(SafetyPositionInputSourceCandidate_Project(
                   &observation,
                   NULL) ==
               SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&observation,
                      &observation_before,
                      sizeof(observation)) == 0);
    TEST_CHECK(SafetyPositionInputSourceCandidate_Project(NULL, NULL) ==
               SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT);

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(&arena.observation, &observation, sizeof(observation));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    TEST_CHECK(SafetyPositionInputSourceCandidate_Project(
                   &arena.observation,
                   &arena.source) ==
               SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);

    (void)memset(&arena, 0x5A, sizeof(arena));
    (void)memcpy(&arena.observation, &observation, sizeof(observation));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    TEST_CHECK(SafetyPositionInputSourceCandidate_Project(
                   &arena.observation,
                   &arena.shifted_source.value) ==
               SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);

    (void)memset(&arena, 0x3C, sizeof(arena));
    (void)memcpy(&arena.shifted_observation.value,
                 &observation,
                 sizeof(observation));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    TEST_CHECK(SafetyPositionInputSourceCandidate_Project(
                   &arena.shifted_observation.value,
                   &arena.source) ==
               SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);

    adjacent.observation = observation;
    (void)memset(&adjacent.source, 0xA5, sizeof(adjacent.source));
    TEST_CHECK(SafetyPositionInputSourceCandidate_Project(
                   &adjacent.observation,
                   &adjacent.source) ==
               SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_OK);
    TEST_CHECK(adjacent.source.position_raw_count ==
               observation.position_raw_count);

    reverse_adjacent.observation = observation;
    (void)memset(&reverse_adjacent.source,
                 0xA5,
                 sizeof(reverse_adjacent.source));
    TEST_CHECK(SafetyPositionInputSourceCandidate_Project(
                   &reverse_adjacent.observation,
                   &reverse_adjacent.source) ==
               SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_OK);
    TEST_CHECK(reverse_adjacent.source.position_raw_count ==
               observation.position_raw_count);
    return 0U;
}

/*
 * 函数用途：验证 boot、会话、时域和位置来源的活动值及精确匹配门禁。
 * 调用场景：逐字段扰动身份和 actual/expected source 时调用。
 * 关键约束：零值和全 1 身份均拒绝，不允许安全会话内隐式切换来源。
 */
static uint32_t TestSafetyPositionInput_IdentityAndSourceGates(void)
{
    SafetyPositionInputSourceCandidateObservation baseline =
        TestSafetyPositionInput_MakeValidObservation();
    SafetyPositionInputSourceCandidateObservation observation;

    observation = baseline;
    observation.boot_incarnation_id = UINT64_C(0);
    TEST_CHECK(TestSafetyPositionInput_ExpectFailure(
                   &observation,
                   SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_INVALID) ==
               0U);
    observation = baseline;
    observation.boot_incarnation_id = UINT64_MAX;
    TEST_CHECK(TestSafetyPositionInput_ExpectFailure(
                   &observation,
                   SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_INVALID) ==
               0U);
    observation = baseline;
    observation.safety_session_epoch_id = UINT64_C(0);
    TEST_CHECK(TestSafetyPositionInput_ExpectFailure(
                   &observation,
                   SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_INVALID) ==
               0U);
    observation = baseline;
    observation.safety_session_epoch_id = UINT64_MAX;
    TEST_CHECK(TestSafetyPositionInput_ExpectFailure(
                   &observation,
                   SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_INVALID) ==
               0U);
    observation = baseline;
    observation.time_domain_id = 0U;
    TEST_CHECK(TestSafetyPositionInput_ExpectFailure(
                   &observation,
                   SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_INVALID) ==
               0U);
    observation = baseline;
    observation.time_domain_id = UINT32_MAX;
    TEST_CHECK(TestSafetyPositionInput_ExpectFailure(
                   &observation,
                   SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_INVALID) ==
               0U);

    observation = baseline;
    observation.actual_position_source_identity = UINT64_C(0);
    TEST_CHECK(TestSafetyPositionInput_ExpectFailure(
                   &observation,
                   SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_SOURCE_MISMATCH) ==
               0U);
    observation = baseline;
    observation.actual_position_source_identity = UINT64_MAX;
    TEST_CHECK(TestSafetyPositionInput_ExpectFailure(
                   &observation,
                   SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_SOURCE_MISMATCH) ==
               0U);
    observation = baseline;
    observation.expected_position_source_identity = UINT64_C(0);
    TEST_CHECK(TestSafetyPositionInput_ExpectFailure(
                   &observation,
                   SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_SOURCE_MISMATCH) ==
               0U);
    observation = baseline;
    observation.expected_position_source_identity = UINT64_MAX;
    TEST_CHECK(TestSafetyPositionInput_ExpectFailure(
                   &observation,
                   SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_SOURCE_MISMATCH) ==
               0U);
    observation = baseline;
    observation.actual_position_source_identity++;
    TEST_CHECK(TestSafetyPositionInput_ExpectFailure(
                   &observation,
                   SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_SOURCE_MISMATCH) ==
               0U);
    return 0U;
}

/*
 * 函数用途：验证 generation、receipt tag、三态有效性和保留位门禁。
 * 调用场景：逐字段注入未初始化、保留值、撕裂值和拒绝结论时调用。
 * 关键约束：generation 必须正常且前后一致，只有显式 ACCEPTED 可通过。
 */
static uint32_t TestSafetyPositionInput_MetadataGates(void)
{
    SafetyPositionInputSourceCandidateObservation baseline =
        TestSafetyPositionInput_MakeValidObservation();
    SafetyPositionInputSourceCandidateObservation observation;

    observation = baseline;
    observation.generation_before = 0U;
    observation.generation_after = 0U;
    TEST_CHECK(TestSafetyPositionInput_ExpectFailure(
                   &observation,
                   SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_GENERATION_INVALID) ==
               0U);
    observation = baseline;
    observation.generation_before = UINT32_MAX;
    observation.generation_after = UINT32_MAX;
    TEST_CHECK(TestSafetyPositionInput_ExpectFailure(
                   &observation,
                   SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_GENERATION_INVALID) ==
               0U);
    observation = baseline;
    observation.generation_after++;
    TEST_CHECK(TestSafetyPositionInput_ExpectFailure(
                   &observation,
                   SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_GENERATION_INVALID) ==
               0U);

    observation = baseline;
    observation.generation_before = UINT32_MAX - 1U;
    observation.generation_after = UINT32_MAX - 1U;
    TEST_CHECK(TestSafetyPositionInput_ExpectFailure(
                   &observation,
                   SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_GENERATION_INVALID) ==
               0U);

    observation = baseline;
    observation.value_receipt_tag = 0U;
    TEST_CHECK(TestSafetyPositionInput_ExpectFailure(
                   &observation,
                   SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_TAG_INVALID) ==
               0U);
    observation = baseline;
    observation.value_receipt_tag = UINT32_MAX;
    TEST_CHECK(TestSafetyPositionInput_ExpectFailure(
                   &observation,
                   SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_TAG_INVALID) ==
               0U);

    observation = baseline;
    observation.validity =
        SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_VALIDITY_UNKNOWN;
    TEST_CHECK(TestSafetyPositionInput_ExpectFailure(
                   &observation,
                   SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_VALIDITY_REJECTED) ==
               0U);
    observation = baseline;
    observation.validity =
        SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_VALIDITY_REJECTED;
    TEST_CHECK(TestSafetyPositionInput_ExpectFailure(
                   &observation,
                   SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_VALIDITY_REJECTED) ==
               0U);
    observation = baseline;
    observation.validity =
        (SafetyPositionInputSourceCandidateValidity)3;
    TEST_CHECK(TestSafetyPositionInput_ExpectFailure(
                   &observation,
                   SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_VALIDITY_REJECTED) ==
               0U);

    observation = baseline;
    observation.reserved_zero[0] = 1U;
    TEST_CHECK(TestSafetyPositionInput_ExpectFailure(
                   &observation,
                   SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_RESERVED_INVALID) ==
               0U);
    observation = baseline;
    observation.reserved_zero[1] = UINT32_MAX;
    TEST_CHECK(TestSafetyPositionInput_ExpectFailure(
                   &observation,
                   SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_RESERVED_INVALID) ==
               0U);
    return 0U;
}

/*
 * 函数用途：验证 capture <= observed < expire 的完整边界关系。
 * 调用场景：确认相等下界、严格上界和 uint64 高端值无溢出时调用。
 * 关键约束：capture 等于 observed 可接受，observed 等于 expire 必须拒绝。
 */
static uint32_t TestSafetyPositionInput_TimeGates(void)
{
    SafetyPositionInputSourceCandidateObservation baseline =
        TestSafetyPositionInput_MakeValidObservation();
    SafetyPositionInputSourceCandidateObservation observation;
    SafetyInputPositionSource source;

    observation = baseline;
    observation.capture_time_ms = observation.observed_at_ms + UINT64_C(1);
    TEST_CHECK(TestSafetyPositionInput_ExpectFailure(
                   &observation,
                   SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID) ==
               0U);
    observation = baseline;
    observation.expire_time_ms = observation.observed_at_ms;
    TEST_CHECK(TestSafetyPositionInput_ExpectFailure(
                   &observation,
                   SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID) ==
               0U);
    observation = baseline;
    observation.expire_time_ms = observation.observed_at_ms - UINT64_C(1);
    TEST_CHECK(TestSafetyPositionInput_ExpectFailure(
                   &observation,
                   SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID) ==
               0U);

    observation = baseline;
    observation.capture_time_ms = observation.observed_at_ms;
    TEST_CHECK(SafetyPositionInputSourceCandidate_Project(
                   &observation,
                   &source) ==
               SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_OK);
    observation.capture_time_ms = UINT64_MAX - UINT64_C(1);
    observation.observed_at_ms = UINT64_MAX - UINT64_C(1);
    observation.expire_time_ms = UINT64_MAX;
    TEST_CHECK(SafetyPositionInputSourceCandidate_Project(
                   &observation,
                   &source) ==
               SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_OK);
    observation.capture_time_ms = UINT64_C(0);
    observation.observed_at_ms = UINT64_C(0);
    observation.expire_time_ms = UINT64_C(1);
    TEST_CHECK(SafetyPositionInputSourceCandidate_Project(
                   &observation,
                   &source) ==
               SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_OK);
    return 0U;
}

/*
 * 函数用途：按固定顺序执行安全位置输入投影的全部主机向量。
 * 调用场景：由定向严格 C11 命令编译并启动独立 host 测试程序时调用。
 * 关键约束：首个失败行号用于诊断输出，失败返回非零，成功输出固定文本。
 */
int main(void)
{
    uint32_t failure_line;

    failure_line = TestSafetyPositionInput_ProductProjection();
    if (failure_line == 0U) {
        failure_line = TestSafetyPositionInput_PositiveProjection();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetyPositionInput_ArgumentAndOverlapGate();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetyPositionInput_IdentityAndSourceGates();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetyPositionInput_MetadataGates();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetyPositionInput_TimeGates();
    }
    if (failure_line != 0U) {
        (void)printf("safety position input source test failed at line %lu\n",
                     (unsigned long)failure_line);
        return 1;
    }

    (void)printf("safety position input source test passed\n");
    return 0;
}
