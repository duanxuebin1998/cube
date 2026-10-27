/*
 * 测试职责：验证资源台账候选的十一项生命周期、完整 phase/fact 矩阵、代次拒绝、UART6 互斥转换和损坏关闭。
 * 执行边界：只操作本地纯值对象，不提交真实资源事实，不建立 authority 或产品入口。
 */
#include "safety_resource_ledger_candidate.h"

#include <stdbool.h>
#include <stdint.h>
#include <string.h>

/* 返回失败源码行，便于无测试框架环境定位。 */
#define TEST_CHECK(condition_)             \
    do {                                   \
        if (!(condition_)) {               \
            return (uint32_t)__LINE__;     \
        }                                  \
    } while (false)

#define TEST_RESOURCE_LEDGER_OPERATION_GENERATION 17UL
#define TEST_RESOURCE_LEDGER_INITIAL_CRC32C 0xA6939BFBUL

/* 为语义损坏向量重算完整性字段，使测试只针对对应不变量。 */
static void TestSafetyResourceLedger_Reseal(
    SafetyResourceLedgerCandidateState *state)
{
    state->state_crc32c =
        SafetyResourceLedgerCandidate_CalculateCrc(state);
    state->state_crc32c_inverse = ~state->state_crc32c;
}

/* 按调用时的当前代次提交一项事实。 */
static SafetyResourceLedgerCandidateResult TestSafetyResourceLedger_Apply(
    SafetyResourceLedgerCandidateState *state,
    SafetyResourceLedgerCandidateResource resource,
    SafetyResourceLedgerCandidateFact fact)
{
    return SafetyResourceLedgerCandidate_ApplyFact(
        state,
        state->operation_generation,
        state->ledger_generation,
        resource,
        fact);
}

/* 核对只有指定资源处于期望状态，避免其它资源或 mask 被连带污染。 */
static uint32_t TestSafetyResourceLedger_CheckOnlyResource(
    const SafetyResourceLedgerCandidateState *state,
    SafetyResourceLedgerCandidateResource resource,
    SafetyResourceLedgerCandidatePhase expected_phase,
    bool expected_live,
    bool expected_obligation)
{
    uint32_t resource_index;
    const uint32_t selected_index = (uint32_t)resource;
    const uint32_t selected_bit = UINT32_C(1) << selected_index;
    const uint32_t expected_live_mask =
        expected_live ? selected_bit : UINT32_C(0);
    const uint32_t expected_obligation_mask =
        expected_obligation ? selected_bit : UINT32_C(0);

    TEST_CHECK(state->live_acquired_resource_mask == expected_live_mask);
    TEST_CHECK(state->cleanup_obligation_mask == expected_obligation_mask);
    for (resource_index = 0U;
         resource_index <
             (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COUNT;
         resource_index++) {
        uint32_t required_phase =
            (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_NOT_HELD;

        if (resource_index == selected_index) {
            required_phase = (uint32_t)expected_phase;
        }
        TEST_CHECK(state->resource_phase[resource_index] == required_phase);
    }
    return 0U;
}

/* 验证初态、固定布局、非零封印及所有资源均无需收容。 */
static uint32_t TestSafetyResourceLedger_Init(void)
{
    SafetyResourceLedgerCandidateState state;
    SafetyResourceLedgerCandidateState before;
    uint32_t resource_index;
    uint32_t stale_ledger_generation;

    (void)memset(&state, 0xA5, sizeof(state));
    TEST_CHECK(SafetyResourceLedgerCandidate_Init(
                   TEST_RESOURCE_LEDGER_OPERATION_GENERATION,
                   &state) == SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    TEST_CHECK(sizeof(state) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_STRUCT_SIZE);
    TEST_CHECK(state.schema_version ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_SCHEMA_VERSION);
    TEST_CHECK(state.struct_size ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_STRUCT_SIZE);
    TEST_CHECK(state.operation_generation ==
               TEST_RESOURCE_LEDGER_OPERATION_GENERATION);
    TEST_CHECK(state.ledger_generation ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_INITIAL_GENERATION);
    TEST_CHECK(state.live_acquired_resource_mask == 0U);
    TEST_CHECK(state.cleanup_obligation_mask == 0U);
    TEST_CHECK(state.state_crc32c == TEST_RESOURCE_LEDGER_INITIAL_CRC32C);
    TEST_CHECK(state.state_crc32c_inverse == (~state.state_crc32c));
    TEST_CHECK(SafetyResourceLedgerCandidate_IsValid(&state));
    for (resource_index = 0U;
         resource_index <
             (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COUNT;
         resource_index++) {
        TEST_CHECK(state.resource_phase[resource_index] ==
                   (uint32_t)
                       SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_NOT_HELD);
        TEST_CHECK(!SafetyResourceLedgerCandidate_NeedsContainment(
            &state,
            state.operation_generation,
            state.ledger_generation,
            (SafetyResourceLedgerCandidateResource)resource_index));
    }
    before = state;
    TEST_CHECK(SafetyResourceLedgerCandidate_NeedsContainment(
        &state,
        state.operation_generation - 1U,
        state.ledger_generation,
        SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE));
    TEST_CHECK(SafetyResourceLedgerCandidate_NeedsContainment(
        &state,
        state.operation_generation + 1U,
        state.ledger_generation,
        SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE));
    TEST_CHECK(SafetyResourceLedgerCandidate_NeedsContainment(
        &state,
        0U,
        state.ledger_generation,
        SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE));
    TEST_CHECK(SafetyResourceLedgerCandidate_NeedsContainment(
        &state,
        state.operation_generation,
        state.ledger_generation - 1U,
        SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE));
    TEST_CHECK(SafetyResourceLedgerCandidate_NeedsContainment(
        &state,
        state.operation_generation,
        state.ledger_generation + 1U,
        SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE));
    TEST_CHECK(memcmp(&state, &before, sizeof(state)) == 0);

    stale_ledger_generation = state.ledger_generation;
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &state,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_MOTION_LEASE,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    before = state;
    TEST_CHECK(SafetyResourceLedgerCandidate_NeedsContainment(
        &state,
        state.operation_generation,
        stale_ledger_generation,
        SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE));
    TEST_CHECK(!SafetyResourceLedgerCandidate_NeedsContainment(
        &state,
        state.operation_generation,
        state.ledger_generation,
        SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE));
    TEST_CHECK(memcmp(&state, &before, sizeof(state)) == 0);

    TEST_CHECK(SafetyResourceLedgerCandidate_Init(UINT32_MAX, &state) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    before = state;
    TEST_CHECK(!SafetyResourceLedgerCandidate_NeedsContainment(
        &state,
        UINT32_MAX,
        state.ledger_generation,
        SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE));
    TEST_CHECK(SafetyResourceLedgerCandidate_NeedsContainment(
        &state,
        UINT32_MAX - 1U,
        state.ledger_generation,
        SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE));
    TEST_CHECK(SafetyResourceLedgerCandidate_NeedsContainment(
        &state,
        UINT32_MAX,
        state.ledger_generation - 1U,
        SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE));
    TEST_CHECK(memcmp(&state, &before, sizeof(state)) == 0);

    (void)memset(&state, 0xA5, sizeof(state));
    TEST_CHECK(SafetyResourceLedgerCandidate_Init(0U, &state) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT);
    for (resource_index = 0U;
         resource_index < (uint32_t)(sizeof(state));
         resource_index++) {
        const unsigned char *bytes = (const unsigned char *)&state;

        TEST_CHECK(bytes[resource_index] == 0U);
    }
    TEST_CHECK(SafetyResourceLedgerCandidate_Init(
                   TEST_RESOURCE_LEDGER_OPERATION_GENERATION,
                   NULL) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT);
    return 0U;
}

/* 验证十一项资源都遵循 acquire、held、release、neutral 完整路径。 */
static uint32_t TestSafetyResourceLedger_AllResourceLifecycles(void)
{
    uint32_t resource_index;

    for (resource_index = 0U;
         resource_index <
             (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COUNT;
         resource_index++) {
        SafetyResourceLedgerCandidateState state;
        SafetyResourceLedgerCandidateResource resource =
            (SafetyResourceLedgerCandidateResource)resource_index;

        TEST_CHECK(SafetyResourceLedgerCandidate_Init(
                       TEST_RESOURCE_LEDGER_OPERATION_GENERATION +
                           resource_index,
                       &state) ==
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
        TEST_CHECK(TestSafetyResourceLedger_Apply(
                       &state,
                       resource,
                       SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE) ==
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
        TEST_CHECK(state.resource_phase[resource_index] ==
                   (uint32_t)
                       SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_ACQUIRING);
        TEST_CHECK(TestSafetyResourceLedger_CheckOnlyResource(
                       &state,
                       resource,
                       SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_ACQUIRING,
                       false,
                       true) == 0U);
        TEST_CHECK(SafetyResourceLedgerCandidate_NeedsContainment(
            &state,
            state.operation_generation,
            state.ledger_generation,
            resource));

        TEST_CHECK(TestSafetyResourceLedger_Apply(
                       &state,
                       resource,
                       SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_HELD) ==
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
        TEST_CHECK(state.resource_phase[resource_index] ==
                   (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD);
        TEST_CHECK(TestSafetyResourceLedger_CheckOnlyResource(
                       &state,
                       resource,
                       SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD,
                       true,
                       true) == 0U);

        TEST_CHECK(TestSafetyResourceLedger_Apply(
                       &state,
                       resource,
                       SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_RELEASE) ==
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
        TEST_CHECK(state.resource_phase[resource_index] ==
                   (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_RELEASING);
        TEST_CHECK(TestSafetyResourceLedger_CheckOnlyResource(
                       &state,
                       resource,
                       SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_RELEASING,
                       true,
                       true) == 0U);

        TEST_CHECK(TestSafetyResourceLedger_Apply(
                       &state,
                       resource,
                       SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_NEUTRAL) ==
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
        TEST_CHECK(state.resource_phase[resource_index] ==
                   (uint32_t)
                       SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_NOT_HELD);
        TEST_CHECK(TestSafetyResourceLedger_CheckOnlyResource(
                       &state,
                       resource,
                       SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_NOT_HELD,
                       false,
                       false) == 0U);
        TEST_CHECK(!SafetyResourceLedgerCandidate_NeedsContainment(
            &state,
            state.operation_generation,
            state.ledger_generation,
            resource));
        TEST_CHECK(SafetyResourceLedgerCandidate_IsValid(&state));
        TEST_CHECK(state.ledger_generation ==
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_INITIAL_GENERATION + 4U);
    }

    return 0U;
}

/* 验证获取未知保留live=0、释放未知保留live=1，均只能由中性事实清除。 */
static uint32_t TestSafetyResourceLedger_UnknownCleanup(void)
{
    SafetyResourceLedgerCandidateState state;
    const SafetyResourceLedgerCandidateResource resource =
        SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_MOTION_LEASE;

    TEST_CHECK(SafetyResourceLedgerCandidate_Init(
                   TEST_RESOURCE_LEDGER_OPERATION_GENERATION,
                   &state) == SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &state,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &state,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_MARK_UNKNOWN) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    TEST_CHECK(state.resource_phase[(uint32_t)resource] ==
               (uint32_t)
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_UNKNOWN_CLEANUP_REQUIRED);
    TEST_CHECK(TestSafetyResourceLedger_CheckOnlyResource(
                   &state,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_UNKNOWN_CLEANUP_REQUIRED,
                   false,
                   true) == 0U);
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &state,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_NEUTRAL) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);

    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &state,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &state,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_HELD) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &state,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_RELEASE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &state,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_MARK_UNKNOWN) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyResourceLedger_CheckOnlyResource(
                   &state,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_UNKNOWN_CLEANUP_REQUIRED,
                   true,
                   true) == 0U);
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &state,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_RELEASE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_TRANSITION_INVALID);
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &state,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_NEUTRAL) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    TEST_CHECK(!SafetyResourceLedgerCandidate_NeedsContainment(
        &state,
        state.operation_generation,
        state.ledger_generation,
        resource));
    return 0U;
}

/* 验证重复收容事实幂等且不会消耗新的台账代次。 */
static uint32_t TestSafetyResourceLedger_Idempotence(void)
{
    SafetyResourceLedgerCandidateState state;
    SafetyResourceLedgerCandidateState before;
    const SafetyResourceLedgerCandidateResource resource =
        SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_SENSOR_SAFE_SESSION;

    TEST_CHECK(SafetyResourceLedgerCandidate_Init(
                   TEST_RESOURCE_LEDGER_OPERATION_GENERATION,
                   &state) == SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &state,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    before = state;
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &state,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_NO_CHANGE);
    TEST_CHECK(memcmp(&state, &before, sizeof(state)) == 0);

    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &state,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_HELD) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    before = state;
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &state,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_HELD) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_NO_CHANGE);
    TEST_CHECK(memcmp(&state, &before, sizeof(state)) == 0);

    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &state,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_RELEASE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    before = state;
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &state,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_RELEASE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_NO_CHANGE);
    TEST_CHECK(memcmp(&state, &before, sizeof(state)) == 0);

    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &state,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_MARK_UNKNOWN) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    before = state;
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &state,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_MARK_UNKNOWN) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_NO_CHANGE);
    TEST_CHECK(memcmp(&state, &before, sizeof(state)) == 0);

    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &state,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_NEUTRAL) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    before = state;
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &state,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_NEUTRAL) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_NO_CHANGE);
    TEST_CHECK(memcmp(&state, &before, sizeof(state)) == 0);
    return 0U;
}

/* 逐项锁定五种 phase 对五种事实的允许、幂等和拒绝结果。 */
static uint32_t TestSafetyResourceLedger_PhaseFactMatrix(void)
{
    static const SafetyResourceLedgerCandidateResult expected_result[5][5] = {
        {
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_TRANSITION_INVALID,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_TRANSITION_INVALID,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_TRANSITION_INVALID,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_NO_CHANGE
        },
        {
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_NO_CHANGE,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_TRANSITION_INVALID,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_TRANSITION_INVALID
        },
        {
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_TRANSITION_INVALID,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_NO_CHANGE,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_TRANSITION_INVALID,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_TRANSITION_INVALID
        },
        {
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_TRANSITION_INVALID,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_TRANSITION_INVALID,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_NO_CHANGE,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK
        },
        {
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_TRANSITION_INVALID,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_TRANSITION_INVALID,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_TRANSITION_INVALID,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_NO_CHANGE,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK
        }
    };
    static const SafetyResourceLedgerCandidatePhase expected_phase[5][5] = {
        {
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_ACQUIRING,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_NOT_HELD,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_NOT_HELD,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_NOT_HELD,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_NOT_HELD
        },
        {
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_ACQUIRING,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_ACQUIRING,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_UNKNOWN_CLEANUP_REQUIRED,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_ACQUIRING
        },
        {
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_RELEASING,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD
        },
        {
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_RELEASING,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_RELEASING,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_RELEASING,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_UNKNOWN_CLEANUP_REQUIRED,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_NOT_HELD
        },
        {
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_UNKNOWN_CLEANUP_REQUIRED,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_UNKNOWN_CLEANUP_REQUIRED,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_UNKNOWN_CLEANUP_REQUIRED,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_UNKNOWN_CLEANUP_REQUIRED,
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_NOT_HELD
        }
    };
    const SafetyResourceLedgerCandidateResource resource =
        SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_MOTION_LEASE;
    const uint32_t resource_bit = UINT32_C(1) << (uint32_t)resource;
    uint32_t phase_index;

    for (phase_index = 0U; phase_index < 5U; phase_index++) {
        uint32_t fact_index;

        for (fact_index = 0U; fact_index < 5U; fact_index++) {
            SafetyResourceLedgerCandidateState state;
            SafetyResourceLedgerCandidateState before;
            SafetyResourceLedgerCandidateResult result;
            SafetyResourceLedgerCandidatePhase resulting_phase;
            bool expected_live;
            bool expected_obligation;

            TEST_CHECK(SafetyResourceLedgerCandidate_Init(
                           TEST_RESOURCE_LEDGER_OPERATION_GENERATION + 1U +
                               (phase_index * 5U) + fact_index,
                           &state) ==
                       SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
            state.resource_phase[(uint32_t)resource] = phase_index;
            if (phase_index !=
                (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_NOT_HELD) {
                state.cleanup_obligation_mask = resource_bit;
            }
            if ((phase_index ==
                 (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD) ||
                (phase_index ==
                 (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_RELEASING) ||
                (phase_index ==
                 (uint32_t)
                     SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_UNKNOWN_CLEANUP_REQUIRED)) {
                state.live_acquired_resource_mask = resource_bit;
            }
            TestSafetyResourceLedger_Reseal(&state);
            TEST_CHECK(SafetyResourceLedgerCandidate_IsValid(&state));

            before = state;
            result = TestSafetyResourceLedger_Apply(
                &state,
                resource,
                (SafetyResourceLedgerCandidateFact)(fact_index + 1U));
            TEST_CHECK(result == expected_result[phase_index][fact_index]);
            if (result == SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK) {
                resulting_phase = expected_phase[phase_index][fact_index];
                expected_live =
                    (resulting_phase ==
                     SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD) ||
                    (resulting_phase ==
                     SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_RELEASING) ||
                    ((resulting_phase ==
                      SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_UNKNOWN_CLEANUP_REQUIRED) &&
                     ((before.live_acquired_resource_mask & resource_bit) != 0U));
                expected_obligation =
                    resulting_phase !=
                    SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_NOT_HELD;
                TEST_CHECK(state.ledger_generation ==
                           (before.ledger_generation + 1U));
                TEST_CHECK(TestSafetyResourceLedger_CheckOnlyResource(
                               &state,
                               resource,
                               resulting_phase,
                               expected_live,
                               expected_obligation) == 0U);
                TEST_CHECK(SafetyResourceLedgerCandidate_IsValid(&state));
            } else {
                TEST_CHECK(memcmp(&state, &before, sizeof(state)) == 0);
            }
        }
    }

    return 0U;
}

/* 验证陈旧代次、非法边沿、非法枚举和代次耗尽均保持原对象。 */
static uint32_t TestSafetyResourceLedger_RejectionPreservesState(void)
{
    SafetyResourceLedgerCandidateState state;
    SafetyResourceLedgerCandidateState replay_state;
    SafetyResourceLedgerCandidateState before;
    const SafetyResourceLedgerCandidateResource resource =
        SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE;

    TEST_CHECK(SafetyResourceLedgerCandidate_Init(
                   TEST_RESOURCE_LEDGER_OPERATION_GENERATION,
                   &state) == SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);

    replay_state = state;
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &replay_state,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    before = replay_state;
    TEST_CHECK(SafetyResourceLedgerCandidate_ApplyFact(
                   &replay_state,
                   replay_state.operation_generation,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_INITIAL_GENERATION,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_HELD) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_STALE_GENERATION);
    TEST_CHECK(memcmp(&replay_state, &before, sizeof(replay_state)) == 0);

    before = state;
    TEST_CHECK(SafetyResourceLedgerCandidate_ApplyFact(
                   &state,
                   state.operation_generation + 1U,
                   state.ledger_generation,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_STALE_GENERATION);
    TEST_CHECK(memcmp(&state, &before, sizeof(state)) == 0);
    TEST_CHECK(SafetyResourceLedgerCandidate_ApplyFact(
                   &state,
                   state.operation_generation,
                   state.ledger_generation + 1U,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_STALE_GENERATION);
    TEST_CHECK(memcmp(&state, &before, sizeof(state)) == 0);
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &state,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_HELD) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_TRANSITION_INVALID);
    TEST_CHECK(memcmp(&state, &before, sizeof(state)) == 0);
    TEST_CHECK(SafetyResourceLedgerCandidate_ApplyFact(
                   &state,
                   state.operation_generation,
                   state.ledger_generation,
                   (SafetyResourceLedgerCandidateResource)
                       SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COUNT,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(SafetyResourceLedgerCandidate_ApplyFact(
                   &state,
                   state.operation_generation,
                   state.ledger_generation,
                   (SafetyResourceLedgerCandidateResource)(-1),
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(SafetyResourceLedgerCandidate_ApplyFact(
                   &state,
                   state.operation_generation,
                   state.ledger_generation,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_UNSPECIFIED) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(SafetyResourceLedgerCandidate_ApplyFact(
                   &state,
                   state.operation_generation,
                   state.ledger_generation,
                   resource,
                   (SafetyResourceLedgerCandidateFact)(-1)) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(SafetyResourceLedgerCandidate_ApplyFact(
                   &state,
                   state.operation_generation,
                   state.ledger_generation,
                   resource,
                   (SafetyResourceLedgerCandidateFact)6) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&state, &before, sizeof(state)) == 0);

    state.ledger_generation = UINT32_MAX;
    TestSafetyResourceLedger_Reseal(&state);
    TEST_CHECK(SafetyResourceLedgerCandidate_IsValid(&state));
    before = state;
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &state,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_GENERATION_EXHAUSTED);
    TEST_CHECK(memcmp(&state, &before, sizeof(state)) == 0);

    state.state_crc32c ^= 1U;
    before = state;
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &state,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_STATE_INVALID);
    TEST_CHECK(memcmp(&state, &before, sizeof(state)) == 0);
    TEST_CHECK(SafetyResourceLedgerCandidate_ApplyFact(
                   NULL,
                   TEST_RESOURCE_LEDGER_OPERATION_GENERATION,
                   1U,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT);
    return 0U;
}

/* 取得一个 UART6 角色到 HELD，用于互斥和角色转换测试。 */
static uint32_t TestSafetyResourceLedger_HoldUart6Role(
    SafetyResourceLedgerCandidateState *state,
    SafetyResourceLedgerCandidateResource resource)
{
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   state,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   state,
                   resource,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_HELD) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    return 0U;
}

/* 验证 UART6 三角色互斥，并仅允许三条显式值级转换。 */
static uint32_t TestSafetyResourceLedger_Uart6Roles(void)
{
    SafetyResourceLedgerCandidateState state;
    SafetyResourceLedgerCandidateState conflict_state;
    SafetyResourceLedgerCandidateState before;
    uint32_t result;

    TEST_CHECK(SafetyResourceLedgerCandidate_Init(
                   TEST_RESOURCE_LEDGER_OPERATION_GENERATION,
                   &state) == SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    result = TestSafetyResourceLedger_HoldUart6Role(
        &state,
        SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_HANDOFF_NEUTRAL);
    TEST_CHECK(result == 0U);
    before = state;
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &state,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_SAFE_OWNER,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_UART6_ROLE_CONFLICT);
    TEST_CHECK(memcmp(&state, &before, sizeof(state)) == 0);

    TEST_CHECK(SafetyResourceLedgerCandidate_Init(
                   TEST_RESOURCE_LEDGER_OPERATION_GENERATION + 1U,
                   &conflict_state) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &conflict_state,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_HANDOFF_NEUTRAL,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    before = conflict_state;
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &conflict_state,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_SAFE_OWNER,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_UART6_ROLE_CONFLICT);
    TEST_CHECK(memcmp(&conflict_state, &before, sizeof(conflict_state)) == 0);
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &conflict_state,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_HANDOFF_NEUTRAL,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_MARK_UNKNOWN) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    before = conflict_state;
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &conflict_state,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_SAFE_OWNER,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_UART6_ROLE_CONFLICT);
    TEST_CHECK(memcmp(&conflict_state, &before, sizeof(conflict_state)) == 0);

    TEST_CHECK(SafetyResourceLedgerCandidate_Init(
                   TEST_RESOURCE_LEDGER_OPERATION_GENERATION + 2U,
                   &conflict_state) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    result = TestSafetyResourceLedger_HoldUart6Role(
        &conflict_state,
        SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_HANDOFF_NEUTRAL);
    TEST_CHECK(result == 0U);
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &conflict_state,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_HANDOFF_NEUTRAL,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_RELEASE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    before = conflict_state;
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &conflict_state,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_SAFE_OWNER,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_UART6_ROLE_CONFLICT);
    TEST_CHECK(memcmp(&conflict_state, &before, sizeof(conflict_state)) == 0);
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &conflict_state,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_HANDOFF_NEUTRAL,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_MARK_UNKNOWN) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    before = conflict_state;
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &conflict_state,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_SAFE_OWNER,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_UART6_ROLE_CONFLICT);
    TEST_CHECK(memcmp(&conflict_state, &before, sizeof(conflict_state)) == 0);

    before = state;

    TEST_CHECK(SafetyResourceLedgerCandidate_ConvertUart6Role(
                   &state,
                   state.operation_generation + 1U,
                   state.ledger_generation,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_UART_CONVERSION_NEUTRAL_TO_SAFE_OWNER) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_STALE_GENERATION);
    TEST_CHECK(memcmp(&state, &before, sizeof(state)) == 0);
    TEST_CHECK(SafetyResourceLedgerCandidate_ConvertUart6Role(
                   &state,
                   state.operation_generation,
                   state.ledger_generation + 1U,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_UART_CONVERSION_NEUTRAL_TO_SAFE_OWNER) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_STALE_GENERATION);
    TEST_CHECK(memcmp(&state, &before, sizeof(state)) == 0);

    TEST_CHECK(SafetyResourceLedgerCandidate_ConvertUart6Role(
                   &state,
                   state.operation_generation,
                   state.ledger_generation,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_UART_CONVERSION_NEUTRAL_TO_SAFE_OWNER) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    TEST_CHECK(state.resource_phase[
                   (uint32_t)
                       SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_HANDOFF_NEUTRAL] ==
               (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_NOT_HELD);
    TEST_CHECK(state.resource_phase[
                   (uint32_t)
                       SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_SAFE_OWNER] ==
               (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD);
    TEST_CHECK(TestSafetyResourceLedger_CheckOnlyResource(
                   &state,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_SAFE_OWNER,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD,
                   true,
                   true) == 0U);

    TEST_CHECK(SafetyResourceLedgerCandidate_ConvertUart6Role(
                   &state,
                   state.operation_generation,
                   state.ledger_generation,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_UART_CONVERSION_SAFE_OWNER_TO_RESTORE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    TEST_CHECK(state.resource_phase[
                   (uint32_t)
                       SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_RESTORE_CAPABILITY] ==
               (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD);
    TEST_CHECK(TestSafetyResourceLedger_CheckOnlyResource(
                   &state,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_RESTORE_CAPABILITY,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD,
                   true,
                   true) == 0U);
    TEST_CHECK(SafetyResourceLedgerCandidate_ConvertUart6Role(
                   &state,
                   state.operation_generation,
                   state.ledger_generation,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_UART_CONVERSION_RESTORE_TO_SAFE_OWNER) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    TEST_CHECK(state.resource_phase[
                   (uint32_t)
                       SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_SAFE_OWNER] ==
               (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD);
    TEST_CHECK(TestSafetyResourceLedger_CheckOnlyResource(
                   &state,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_SAFE_OWNER,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD,
                   true,
                   true) == 0U);
    TEST_CHECK(SafetyResourceLedgerCandidate_IsValid(&state));

    before = state;
    TEST_CHECK(SafetyResourceLedgerCandidate_ConvertUart6Role(
                   &state,
                   state.operation_generation,
                   state.ledger_generation,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_UART_CONVERSION_UNSPECIFIED) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&state, &before, sizeof(state)) == 0);
    TEST_CHECK(SafetyResourceLedgerCandidate_ConvertUart6Role(
                   &state,
                   state.operation_generation,
                   state.ledger_generation,
                   (SafetyResourceLedgerCandidateUartConversion)(-1)) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&state, &before, sizeof(state)) == 0);
    TEST_CHECK(SafetyResourceLedgerCandidate_ConvertUart6Role(
                   &state,
                   state.operation_generation,
                   state.ledger_generation,
                   (SafetyResourceLedgerCandidateUartConversion)4) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&state, &before, sizeof(state)) == 0);
    TEST_CHECK(SafetyResourceLedgerCandidate_ConvertUart6Role(
                   &state,
                   state.operation_generation,
                   state.ledger_generation,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_UART_CONVERSION_NEUTRAL_TO_SAFE_OWNER) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_TRANSITION_INVALID);
    TEST_CHECK(memcmp(&state, &before, sizeof(state)) == 0);

    state.ledger_generation = UINT32_MAX;
    TestSafetyResourceLedger_Reseal(&state);
    TEST_CHECK(SafetyResourceLedgerCandidate_IsValid(&state));
    before = state;
    TEST_CHECK(!SafetyResourceLedgerCandidate_NeedsContainment(
        &state,
        state.operation_generation,
        UINT32_MAX,
        SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE));
    TEST_CHECK(SafetyResourceLedgerCandidate_NeedsContainment(
        &state,
        state.operation_generation,
        UINT32_MAX - 1U,
        SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE));
    TEST_CHECK(memcmp(&state, &before, sizeof(state)) == 0);
    TEST_CHECK(SafetyResourceLedgerCandidate_ConvertUart6Role(
                   &state,
                   state.operation_generation,
                   state.ledger_generation,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_UART_CONVERSION_SAFE_OWNER_TO_RESTORE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_GENERATION_EXHAUSTED);
    TEST_CHECK(memcmp(&state, &before, sizeof(state)) == 0);
    TEST_CHECK(SafetyResourceLedgerCandidate_ConvertUart6Role(
                   NULL,
                   TEST_RESOURCE_LEDGER_OPERATION_GENERATION,
                   1U,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_UART_CONVERSION_NEUTRAL_TO_SAFE_OWNER) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT);
    return 0U;
}

/* 验证 CRC、mask、phase、live/obligation 和 UART6 互斥损坏均失败关闭。 */
static uint32_t TestSafetyResourceLedger_Integrity(void)
{
    SafetyResourceLedgerCandidateState baseline;
    SafetyResourceLedgerCandidateState damaged;
    SafetyResourceLedgerCandidateState semantic_state;
    const uint32_t neutral_index =
        (uint32_t)
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_HANDOFF_NEUTRAL;
    const uint32_t safe_index =
        (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_SAFE_OWNER;
    const uint32_t neutral_bit = UINT32_C(1) << neutral_index;
    const uint32_t safe_bit = UINT32_C(1) << safe_index;

    TEST_CHECK(SafetyResourceLedgerCandidate_Init(
                   TEST_RESOURCE_LEDGER_OPERATION_GENERATION,
                   &baseline) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);

    damaged = baseline;
    damaged.state_crc32c ^= 1U;
    TEST_CHECK(!SafetyResourceLedgerCandidate_IsValid(&damaged));
    damaged = baseline;
    damaged.state_crc32c_inverse ^= 1U;
    TEST_CHECK(!SafetyResourceLedgerCandidate_IsValid(&damaged));
    damaged = baseline;
    damaged.schema_version++;
    TestSafetyResourceLedger_Reseal(&damaged);
    TEST_CHECK(!SafetyResourceLedgerCandidate_IsValid(&damaged));
    damaged = baseline;
    damaged.struct_size++;
    TestSafetyResourceLedger_Reseal(&damaged);
    TEST_CHECK(!SafetyResourceLedgerCandidate_IsValid(&damaged));
    damaged = baseline;
    damaged.operation_generation = 0U;
    TestSafetyResourceLedger_Reseal(&damaged);
    TEST_CHECK(!SafetyResourceLedgerCandidate_IsValid(&damaged));
    damaged = baseline;
    damaged.ledger_generation = 0U;
    TestSafetyResourceLedger_Reseal(&damaged);
    TEST_CHECK(!SafetyResourceLedgerCandidate_IsValid(&damaged));
    damaged = baseline;
    damaged.operation_generation++;
    TEST_CHECK(!SafetyResourceLedgerCandidate_IsValid(&damaged));
    damaged = baseline;
    damaged.ledger_generation++;
    TEST_CHECK(!SafetyResourceLedgerCandidate_IsValid(&damaged));

    semantic_state = baseline;
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &semantic_state,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_MOTION_LEASE,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &semantic_state,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_MOTION_LEASE,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_HELD) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    damaged = semantic_state;
    damaged.resource_phase[(uint32_t)
        SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_MOTION_LEASE] =
        (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_RELEASING;
    TEST_CHECK(!SafetyResourceLedgerCandidate_IsValid(&damaged));

    semantic_state = baseline;
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &semantic_state,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_MOTION_LEASE,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyResourceLedger_Apply(
                   &semantic_state,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_MOTION_LEASE,
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_MARK_UNKNOWN) ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK);
    damaged = semantic_state;
    damaged.live_acquired_resource_mask |=
        UINT32_C(1) <<
        (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_MOTION_LEASE;
    TEST_CHECK(!SafetyResourceLedgerCandidate_IsValid(&damaged));

    damaged = baseline;
    damaged.live_acquired_resource_mask = UINT32_C(1) <<
        (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COUNT;
    TestSafetyResourceLedger_Reseal(&damaged);
    TEST_CHECK(!SafetyResourceLedgerCandidate_IsValid(&damaged));
    damaged = baseline;
    damaged.cleanup_obligation_mask = UINT32_C(1) <<
        (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COUNT;
    TestSafetyResourceLedger_Reseal(&damaged);
    TEST_CHECK(!SafetyResourceLedgerCandidate_IsValid(&damaged));
    damaged = baseline;
    damaged.live_acquired_resource_mask = 1U;
    TestSafetyResourceLedger_Reseal(&damaged);
    TEST_CHECK(!SafetyResourceLedgerCandidate_IsValid(&damaged));
    damaged = baseline;
    damaged.resource_phase[0] =
        (uint32_t)
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_UNKNOWN_CLEANUP_REQUIRED +
        1U;
    TestSafetyResourceLedger_Reseal(&damaged);
    TEST_CHECK(!SafetyResourceLedgerCandidate_IsValid(&damaged));
    damaged = baseline;
    damaged.resource_phase[0] =
        (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_ACQUIRING;
    damaged.live_acquired_resource_mask = 1U;
    damaged.cleanup_obligation_mask = 1U;
    TestSafetyResourceLedger_Reseal(&damaged);
    TEST_CHECK(!SafetyResourceLedgerCandidate_IsValid(&damaged));
    damaged = baseline;
    damaged.cleanup_obligation_mask = 1U;
    TestSafetyResourceLedger_Reseal(&damaged);
    TEST_CHECK(!SafetyResourceLedgerCandidate_IsValid(&damaged));
    damaged = baseline;
    damaged.live_acquired_resource_mask = 1U;
    damaged.cleanup_obligation_mask = 1U;
    TestSafetyResourceLedger_Reseal(&damaged);
    TEST_CHECK(!SafetyResourceLedgerCandidate_IsValid(&damaged));
    damaged = baseline;
    damaged.resource_phase[0] =
        (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_ACQUIRING;
    TestSafetyResourceLedger_Reseal(&damaged);
    TEST_CHECK(!SafetyResourceLedgerCandidate_IsValid(&damaged));
    damaged = baseline;
    damaged.resource_phase[0] =
        (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD;
    damaged.cleanup_obligation_mask = 1U;
    TestSafetyResourceLedger_Reseal(&damaged);
    TEST_CHECK(!SafetyResourceLedgerCandidate_IsValid(&damaged));
    damaged = baseline;
    damaged.resource_phase[0] =
        (uint32_t)
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_UNKNOWN_CLEANUP_REQUIRED;
    TestSafetyResourceLedger_Reseal(&damaged);
    TEST_CHECK(!SafetyResourceLedgerCandidate_IsValid(&damaged));
    damaged = baseline;
    damaged.resource_phase[0] =
        (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_RELEASING;
    damaged.live_acquired_resource_mask = 1U;
    TestSafetyResourceLedger_Reseal(&damaged);
    TEST_CHECK(!SafetyResourceLedgerCandidate_IsValid(&damaged));
    damaged = baseline;
    damaged.resource_phase[neutral_index] =
        (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD;
    damaged.resource_phase[safe_index] =
        (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD;
    damaged.live_acquired_resource_mask = neutral_bit | safe_bit;
    damaged.cleanup_obligation_mask = neutral_bit | safe_bit;
    TestSafetyResourceLedger_Reseal(&damaged);
    TEST_CHECK(!SafetyResourceLedgerCandidate_IsValid(&damaged));

    TEST_CHECK(!SafetyResourceLedgerCandidate_IsValid(NULL));
    TEST_CHECK(SafetyResourceLedgerCandidate_NeedsContainment(
        NULL,
        TEST_RESOURCE_LEDGER_OPERATION_GENERATION,
        SAFETY_RESOURCE_LEDGER_CANDIDATE_INITIAL_GENERATION,
        SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE));
    TEST_CHECK(SafetyResourceLedgerCandidate_NeedsContainment(
        &baseline,
        baseline.operation_generation,
        baseline.ledger_generation,
        (SafetyResourceLedgerCandidateResource)
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COUNT));
    TEST_CHECK(SafetyResourceLedgerCandidate_NeedsContainment(
        &damaged,
        damaged.operation_generation,
        damaged.ledger_generation,
        SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_SAFE_OWNER));
    return 0U;
}

/* 依次执行全部资源台账候选用例；返回首个失败源码行。 */
int main(void)
{
    uint32_t result;

    result = TestSafetyResourceLedger_Init();
    if (result == 0U) {
        result = TestSafetyResourceLedger_AllResourceLifecycles();
    }
    if (result == 0U) {
        result = TestSafetyResourceLedger_UnknownCleanup();
    }
    if (result == 0U) {
        result = TestSafetyResourceLedger_Idempotence();
    }
    if (result == 0U) {
        result = TestSafetyResourceLedger_PhaseFactMatrix();
    }
    if (result == 0U) {
        result = TestSafetyResourceLedger_RejectionPreservesState();
    }
    if (result == 0U) {
        result = TestSafetyResourceLedger_Uart6Roles();
    }
    if (result == 0U) {
        result = TestSafetyResourceLedger_Integrity();
    }

    return (result == 0U) ? 0 : (int)result;
}
