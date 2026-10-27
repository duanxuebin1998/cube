/*
 * 测试职责：验证普通 active/pending 到 PREEMPTING、ENTRY_READY 或 FAULT_LOCKED 的受控抢占准入候选。
 * 执行边界：只操作本地纯值对象，不停止真实测量、不访问 FRAM，也不建立产品 authority。
 */
#include "safety_preemption_admission_candidate.h"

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
    } while (false)

#define TEST_CONTEXT_GENERATION 41UL
#define TEST_OWNER_GENERATION 17UL
#define TEST_FINALIZED_SEQUENCE 23UL
#define TEST_OPERATION_GENERATION 53UL
#define TEST_REQUEST_DIGEST 0x7B4A21D3UL

/* 为重叠向量提供满足各成员对齐要求的类型化存储。 */
typedef union {
    SafetyPreemptionAdmissionCandidateState state;
    SafetyPreemptionAdmissionCandidateContextReceipt context_receipt;
    SafetyPreemptionAdmissionCandidateClaimReceipt claim_receipt;
    SafetyPreemptionAdmissionCandidateIntentReceipt intent_receipt;
    SafetyPreemptionAdmissionCandidateHandoffReceipt handoff_receipt;
} TestSafetyPreemptionAdmissionOverlapStorage;

typedef struct {
    uint32_t prefix;
    TestSafetyPreemptionAdmissionOverlapStorage value;
} TestSafetyPreemptionAdmissionShiftedStorage;

/* host-only 故意重叠布局使用 union，形成 MISRA C:2012 Rule 19.2 偏离候选。 */
typedef union {
    TestSafetyPreemptionAdmissionOverlapStorage direct;
    TestSafetyPreemptionAdmissionShiftedStorage shifted;
} TestSafetyPreemptionAdmissionAliasArena;

_Static_assert(offsetof(TestSafetyPreemptionAdmissionShiftedStorage, value) ==
                   sizeof(uint32_t),
               "preemption partial alias offset changed");
_Static_assert(offsetof(TestSafetyPreemptionAdmissionShiftedStorage, value) <
                   sizeof(SafetyPreemptionAdmissionCandidateClaimReceipt),
               "preemption partial alias must overlap every object");

/* 每个重叠拒绝都必须保持整个类型化 arena。 */
#define TEST_EXPECT_OVERLAP_REJECTED(arena_, before_, call_)         \
    do {                                                            \
        (void)memset(&(arena_), 0xA5, sizeof(arena_));               \
        (void)memcpy(&(before_), &(arena_), sizeof(before_));        \
        TEST_CHECK((call_) ==                                       \
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_INVALID_ARGUMENT); \
        TEST_CHECK(memcmp(&(arena_), &(before_), sizeof(arena_)) == 0); \
    } while (false)

/* 为状态语义损坏向量重算完整性字段。 */
static void TestSafetyPreemptionAdmission_ResealState(
    SafetyPreemptionAdmissionCandidateState *state)
{
    state->state_crc32c =
        SafetyPreemptionAdmissionCandidate_CalculateStateCrc(state);
    state->state_crc32c_inverse = ~state->state_crc32c;
}

/* 为 claim 错代次向量重算完整性字段。 */
static void TestSafetyPreemptionAdmission_ResealClaim(
    SafetyPreemptionAdmissionCandidateClaimReceipt *receipt)
{
    receipt->receipt_crc32c =
        SafetyPreemptionAdmissionCandidate_CalculateClaimReceiptCrc(receipt);
    receipt->receipt_crc32c_inverse = ~receipt->receipt_crc32c;
}

/* 为持久意图枚举和绑定损坏向量重算完整性字段。 */
static void TestSafetyPreemptionAdmission_ResealIntent(
    SafetyPreemptionAdmissionCandidateIntentReceipt *receipt)
{
    receipt->receipt_crc32c =
        SafetyPreemptionAdmissionCandidate_CalculateIntentReceiptCrc(receipt);
    receipt->receipt_crc32c_inverse = ~receipt->receipt_crc32c;
}

/* 为停止交接事实和绑定损坏向量重算完整性字段。 */
static void TestSafetyPreemptionAdmission_ResealHandoff(
    SafetyPreemptionAdmissionCandidateHandoffReceipt *receipt)
{
    receipt->receipt_crc32c =
        SafetyPreemptionAdmissionCandidate_CalculateHandoffReceiptCrc(receipt);
    receipt->receipt_crc32c_inverse = ~receipt->receipt_crc32c;
}

/* 建立 ordinary-owned 状态并完成单赢家 claim。 */
static uint32_t TestSafetyPreemptionAdmission_PrepareClaim(
    uint32_t context_generation,
    SafetyPreemptionAdmissionCandidateState *state,
    SafetyPreemptionAdmissionCandidateContextReceipt *context_receipt,
    SafetyPreemptionAdmissionCandidateClaimReceipt *claim_receipt)
{
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_Init(
                   context_generation,
                   TEST_OWNER_GENERATION,
                   TEST_FINALIZED_SEQUENCE,
                   true,
                   true,
                   state) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_CaptureContext(
                   state, context_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_Claim(
                   state,
                   context_receipt,
                   TEST_OPERATION_GENERATION,
                   TEST_REQUEST_DIGEST,
                   claim_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_IsValid(state));
    TEST_CHECK(state->phase ==
               (uint32_t)
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_CLAIMED);
    TEST_CHECK(state->ordinary_admission_open == 0U);
    TEST_CHECK(state->externally_accepted == 0U);
    TEST_CHECK(state->old_measurement_resume_allowed == 1U);
    return 0U;
}

/* 建立已对外接受的 PREEMPTING 状态。 */
static uint32_t TestSafetyPreemptionAdmission_PreparePreempting(
    SafetyPreemptionAdmissionCandidateState *state,
    SafetyPreemptionAdmissionCandidateClaimReceipt *claim_receipt)
{
    SafetyPreemptionAdmissionCandidateContextReceipt context_receipt;
    SafetyPreemptionAdmissionCandidateIntentReceipt intent_receipt;
    uint32_t result;

    result = TestSafetyPreemptionAdmission_PrepareClaim(
        TEST_CONTEXT_GENERATION, state, &context_receipt, claim_receipt);
    TEST_CHECK(result == 0U);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_BuildIntentReceipt(
                   claim_receipt,
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_INTENT_COMMITTED,
                   &intent_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_ResolveIntent(
                   state, claim_receipt, &intent_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_IsValid(state));
    TEST_CHECK(state->phase ==
               (uint32_t)
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_PREEMPTING);
    TEST_CHECK(state->ordinary_admission_open == 0U);
    TEST_CHECK(state->preempt_intent_committed == 1U);
    TEST_CHECK(state->externally_accepted == 1U);
    TEST_CHECK(state->old_measurement_resume_allowed == 0U);
    return 0U;
}

/* 验证对外接受点、等待幂等和六事实齐全后的入口就绪。 */
static uint32_t TestSafetyPreemptionAdmission_HappyPath(void)
{
    SafetyPreemptionAdmissionCandidateState state;
    SafetyPreemptionAdmissionCandidateState before_wait;
    SafetyPreemptionAdmissionCandidateClaimReceipt claim_receipt;
    SafetyPreemptionAdmissionCandidateHandoffReceipt handoff_receipt;
    uint32_t result;

    result = TestSafetyPreemptionAdmission_PreparePreempting(
        &state, &claim_receipt);
    TEST_CHECK(result == 0U);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_BuildHandoffReceipt(
                   &claim_receipt,
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_HANDOFF_WAITING,
                   false,
                   false,
                   false,
                   false,
                   false,
                   false,
                   &handoff_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK);
    before_wait = state;
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_SubmitHandoff(
                   &state, &claim_receipt, &handoff_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_WAITING);
    TEST_CHECK(memcmp(&state, &before_wait, sizeof(state)) == 0);

    TEST_CHECK(SafetyPreemptionAdmissionCandidate_BuildHandoffReceipt(
                   &claim_receipt,
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_HANDOFF_READY,
                   true,
                   true,
                   true,
                   true,
                   true,
                   true,
                   &handoff_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_SubmitHandoff(
                   &state, &claim_receipt, &handoff_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_IsValid(&state));
    TEST_CHECK(state.phase ==
               (uint32_t)
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_ENTRY_READY);
    TEST_CHECK(state.ordinary_active == 0U);
    TEST_CHECK(state.ordinary_pending == 0U);
    TEST_CHECK(state.ordinary_admission_open == 0U);
    TEST_CHECK(state.old_measurement_resume_allowed == 0U);
    return 0U;
}

/* 验证 claim 单赢家、失败不改状态以及确定未提交后的新代次回退。 */
static uint32_t TestSafetyPreemptionAdmission_ClaimAndAbort(void)
{
    SafetyPreemptionAdmissionCandidateState state;
    SafetyPreemptionAdmissionCandidateState before_duplicate;
    SafetyPreemptionAdmissionCandidateState before_stale;
    SafetyPreemptionAdmissionCandidateContextReceipt old_context;
    SafetyPreemptionAdmissionCandidateContextReceipt new_context;
    SafetyPreemptionAdmissionCandidateClaimReceipt claim_receipt;
    SafetyPreemptionAdmissionCandidateClaimReceipt discarded_claim;
    SafetyPreemptionAdmissionCandidateIntentReceipt intent_receipt;
    uint32_t result;

    result = TestSafetyPreemptionAdmission_PrepareClaim(
        TEST_CONTEXT_GENERATION, &state, &old_context, &claim_receipt);
    TEST_CHECK(result == 0U);
    before_duplicate = state;
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_Claim(
                   &state,
                   &old_context,
                   TEST_OPERATION_GENERATION + 1U,
                   TEST_REQUEST_DIGEST + 1U,
                   &discarded_claim) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_BUSY);
    TEST_CHECK(memcmp(&state, &before_duplicate, sizeof(state)) == 0);

    TEST_CHECK(SafetyPreemptionAdmissionCandidate_BuildIntentReceipt(
                   &claim_receipt,
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_INTENT_DEFINITELY_NOT_COMMITTED,
                   &intent_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_ResolveIntent(
                   &state, &claim_receipt, &intent_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_IsValid(&state));
    TEST_CHECK(state.phase ==
               (uint32_t)
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_ORDINARY_OWNED);
    TEST_CHECK(state.context_generation == TEST_CONTEXT_GENERATION + 1U);
    TEST_CHECK(state.ordinary_admission_open == 1U);
    TEST_CHECK(state.externally_accepted == 0U);
    TEST_CHECK(state.old_measurement_resume_allowed == 1U);

    before_stale = state;
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_Claim(
                   &state,
                   &old_context,
                   TEST_OPERATION_GENERATION + 1U,
                   TEST_REQUEST_DIGEST + 1U,
                   &discarded_claim) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_STALE_CONTEXT);
    TEST_CHECK(memcmp(&state, &before_stale, sizeof(state)) == 0);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_CaptureContext(
                   &state, &new_context) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK);
    TEST_CHECK(new_context.context_generation == TEST_CONTEXT_GENERATION + 1U);
    return 0U;
}

/* 验证持久意图未知、损坏、错绑定和代次耗尽全部失败关闭。 */
static uint32_t TestSafetyPreemptionAdmission_IntentFailures(void)
{
    SafetyPreemptionAdmissionCandidateState state;
    SafetyPreemptionAdmissionCandidateContextReceipt context_receipt;
    SafetyPreemptionAdmissionCandidateClaimReceipt claim_receipt;
    SafetyPreemptionAdmissionCandidateIntentReceipt intent_receipt;
    uint32_t result;

    result = TestSafetyPreemptionAdmission_PrepareClaim(
        TEST_CONTEXT_GENERATION, &state, &context_receipt, &claim_receipt);
    TEST_CHECK(result == 0U);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_BuildIntentReceipt(
                   &claim_receipt,
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_INTENT_UNKNOWN,
                   &intent_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_ResolveIntent(
                   &state, &claim_receipt, &intent_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_FAULT_LOCKED);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_IsValid(&state));
    TEST_CHECK(state.phase ==
               (uint32_t)
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_FAULT_LOCKED);
    TEST_CHECK(state.ordinary_admission_open == 0U);
    TEST_CHECK(state.old_measurement_resume_allowed == 0U);

    result = TestSafetyPreemptionAdmission_PrepareClaim(
        TEST_CONTEXT_GENERATION, &state, &context_receipt, &claim_receipt);
    TEST_CHECK(result == 0U);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_BuildIntentReceipt(
                   &claim_receipt,
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_INTENT_COMMITTED,
                   &intent_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK);
    intent_receipt.receipt_crc32c ^= 1U;
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_ResolveIntent(
                   &state, &claim_receipt, &intent_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_FAULT_LOCKED);
    TEST_CHECK(state.phase ==
               (uint32_t)
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_FAULT_LOCKED);

    result = TestSafetyPreemptionAdmission_PrepareClaim(
        TEST_CONTEXT_GENERATION, &state, &context_receipt, &claim_receipt);
    TEST_CHECK(result == 0U);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_BuildIntentReceipt(
                   &claim_receipt,
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_INTENT_COMMITTED,
                   &intent_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK);
    intent_receipt.request_digest++;
    TestSafetyPreemptionAdmission_ResealIntent(&intent_receipt);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_ResolveIntent(
                   &state, &claim_receipt, &intent_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_FAULT_LOCKED);

    result = TestSafetyPreemptionAdmission_PrepareClaim(
        TEST_CONTEXT_GENERATION, &state, &context_receipt, &claim_receipt);
    TEST_CHECK(result == 0U);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_BuildIntentReceipt(
                   &claim_receipt,
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_INTENT_COMMITTED,
                   &intent_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK);
    intent_receipt.outcome = 99U;
    TestSafetyPreemptionAdmission_ResealIntent(&intent_receipt);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_ResolveIntent(
                   &state, &claim_receipt, &intent_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_FAULT_LOCKED);

    result = TestSafetyPreemptionAdmission_PrepareClaim(
        UINT32_MAX, &state, &context_receipt, &claim_receipt);
    TEST_CHECK(result == 0U);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_BuildIntentReceipt(
                   &claim_receipt,
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_INTENT_DEFINITELY_NOT_COMMITTED,
                   &intent_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_ResolveIntent(
                   &state, &claim_receipt, &intent_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_GENERATION_EXHAUSTED);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_IsValid(&state));
    TEST_CHECK(state.phase ==
               (uint32_t)
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_FAULT_LOCKED);
    return 0U;
}

/* 验证 READY 六事实缺一、失败类结果、损坏和错绑定都不得进入安全入口。 */
static uint32_t TestSafetyPreemptionAdmission_HandoffFailures(void)
{
    SafetyPreemptionAdmissionCandidateState state;
    SafetyPreemptionAdmissionCandidateState before_stale;
    SafetyPreemptionAdmissionCandidateClaimReceipt claim_receipt;
    SafetyPreemptionAdmissionCandidateClaimReceipt stale_claim;
    SafetyPreemptionAdmissionCandidateHandoffReceipt handoff_receipt;
    uint32_t missing_index;
    uint32_t outcome_index;
    uint32_t result;
    const SafetyPreemptionAdmissionCandidateHandoffOutcome failure_outcomes[] = {
        SAFETY_PREEMPTION_ADMISSION_CANDIDATE_HANDOFF_FAILED,
        SAFETY_PREEMPTION_ADMISSION_CANDIDATE_HANDOFF_TIMED_OUT,
        SAFETY_PREEMPTION_ADMISSION_CANDIDATE_HANDOFF_UNCERTAIN
    };

    for (missing_index = 0U; missing_index < 6U; missing_index++) {
        result = TestSafetyPreemptionAdmission_PreparePreempting(
            &state, &claim_receipt);
        TEST_CHECK(result == 0U);
        TEST_CHECK(SafetyPreemptionAdmissionCandidate_BuildHandoffReceipt(
                       &claim_receipt,
                       SAFETY_PREEMPTION_ADMISSION_CANDIDATE_HANDOFF_READY,
                       true,
                       true,
                       true,
                       true,
                       true,
                       true,
                       &handoff_receipt) ==
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK);
        if (missing_index == 0U) {
            handoff_receipt.tagged_terminal = 0U;
        } else if (missing_index == 1U) {
            handoff_receipt.physically_stopped = 0U;
        } else if (missing_index == 2U) {
            handoff_receipt.no_pending_command = 0U;
        } else if (missing_index == 3U) {
            handoff_receipt.no_deferred_command = 0U;
        } else if (missing_index == 4U) {
            handoff_receipt.no_open_write_permit = 0U;
        } else {
            handoff_receipt.resources_transferable = 0U;
        }
        TestSafetyPreemptionAdmission_ResealHandoff(&handoff_receipt);
        TEST_CHECK(SafetyPreemptionAdmissionCandidate_SubmitHandoff(
                       &state, &claim_receipt, &handoff_receipt) ==
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_FAULT_LOCKED);
        TEST_CHECK(SafetyPreemptionAdmissionCandidate_IsValid(&state));
        TEST_CHECK(state.phase ==
                   (uint32_t)
                       SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_FAULT_LOCKED);
        TEST_CHECK(state.ordinary_admission_open == 0U);
        TEST_CHECK(state.old_measurement_resume_allowed == 0U);
    }

    for (outcome_index = 0U;
         outcome_index <
             (uint32_t)(sizeof(failure_outcomes) /
                        sizeof(failure_outcomes[0]));
         outcome_index++) {
        result = TestSafetyPreemptionAdmission_PreparePreempting(
            &state, &claim_receipt);
        TEST_CHECK(result == 0U);
        TEST_CHECK(SafetyPreemptionAdmissionCandidate_BuildHandoffReceipt(
                       &claim_receipt,
                       failure_outcomes[outcome_index],
                       false,
                       false,
                       false,
                       false,
                       false,
                       false,
                       &handoff_receipt) ==
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK);
        TEST_CHECK(SafetyPreemptionAdmissionCandidate_SubmitHandoff(
                       &state, &claim_receipt, &handoff_receipt) ==
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_FAULT_LOCKED);
        TEST_CHECK(state.phase ==
                   (uint32_t)
                       SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_FAULT_LOCKED);
    }

    result = TestSafetyPreemptionAdmission_PreparePreempting(
        &state, &claim_receipt);
    TEST_CHECK(result == 0U);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_BuildHandoffReceipt(
                   &claim_receipt,
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_HANDOFF_READY,
                   true,
                   true,
                   true,
                   true,
                   true,
                   true,
                   &handoff_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK);
    handoff_receipt.receipt_crc32c ^= 1U;
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_SubmitHandoff(
                   &state, &claim_receipt, &handoff_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_FAULT_LOCKED);

    result = TestSafetyPreemptionAdmission_PreparePreempting(
        &state, &claim_receipt);
    TEST_CHECK(result == 0U);
    stale_claim = claim_receipt;
    stale_claim.operation_generation++;
    TestSafetyPreemptionAdmission_ResealClaim(&stale_claim);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_BuildHandoffReceipt(
                   &claim_receipt,
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_HANDOFF_READY,
                   true,
                   true,
                   true,
                   true,
                   true,
                   true,
                   &handoff_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK);
    before_stale = state;
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_SubmitHandoff(
                   &state, &stale_claim, &handoff_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_STALE_CONTEXT);
    TEST_CHECK(memcmp(&state, &before_stale, sizeof(state)) == 0);

    handoff_receipt.request_digest++;
    TestSafetyPreemptionAdmission_ResealHandoff(&handoff_receipt);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_SubmitHandoff(
                   &state, &claim_receipt, &handoff_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_FAULT_LOCKED);
    return 0U;
}

/*
 * 验证每个公开多对象入口的全部对象对均先拒绝精确和双向部分重叠。
 * 调用场景：防止状态、回执或输出在别名布局下被提前读取或改写。
 * 关键约束：重叠偏移固定为 4 字节且保持类型对齐，完整 arena 必须逐字节不变。
 */
static uint32_t TestSafetyPreemptionAdmission_OverlapCoverage(void)
{
    SafetyPreemptionAdmissionCandidateState state;
    SafetyPreemptionAdmissionCandidateContextReceipt context_receipt;
    SafetyPreemptionAdmissionCandidateClaimReceipt claim_receipt;
    SafetyPreemptionAdmissionCandidateIntentReceipt intent_receipt;
    SafetyPreemptionAdmissionCandidateHandoffReceipt handoff_receipt;
    TestSafetyPreemptionAdmissionAliasArena arena;
    TestSafetyPreemptionAdmissionAliasArena arena_before;
    uint32_t result;

    result = TestSafetyPreemptionAdmission_PrepareClaim(
        TEST_CONTEXT_GENERATION,
        &state,
        &context_receipt,
        &claim_receipt);
    TEST_CHECK(result == 0U);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_BuildIntentReceipt(
                   &claim_receipt,
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_INTENT_COMMITTED,
                   &intent_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_BuildHandoffReceipt(
                   &claim_receipt,
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_HANDOFF_WAITING,
                   false,
                   false,
                   false,
                   false,
                   false,
                   false,
                   &handoff_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK);

    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_CaptureContext(
            &arena.direct.state,
            &arena.direct.context_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_CaptureContext(
            &arena.direct.state,
            &arena.shifted.value.context_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_CaptureContext(
            &arena.shifted.value.state,
            &arena.direct.context_receipt));

    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_Claim(
            &arena.direct.state,
            &arena.direct.context_receipt,
            TEST_OPERATION_GENERATION,
            TEST_REQUEST_DIGEST,
            &claim_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_Claim(
            &arena.direct.state,
            &arena.shifted.value.context_receipt,
            TEST_OPERATION_GENERATION,
            TEST_REQUEST_DIGEST,
            &claim_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_Claim(
            &arena.shifted.value.state,
            &arena.direct.context_receipt,
            TEST_OPERATION_GENERATION,
            TEST_REQUEST_DIGEST,
            &claim_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_Claim(
            &arena.direct.state,
            &context_receipt,
            TEST_OPERATION_GENERATION,
            TEST_REQUEST_DIGEST,
            &arena.direct.claim_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_Claim(
            &arena.direct.state,
            &context_receipt,
            TEST_OPERATION_GENERATION,
            TEST_REQUEST_DIGEST,
            &arena.shifted.value.claim_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_Claim(
            &arena.shifted.value.state,
            &context_receipt,
            TEST_OPERATION_GENERATION,
            TEST_REQUEST_DIGEST,
            &arena.direct.claim_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_Claim(
            &state,
            &arena.direct.context_receipt,
            TEST_OPERATION_GENERATION,
            TEST_REQUEST_DIGEST,
            &arena.direct.claim_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_Claim(
            &state,
            &arena.direct.context_receipt,
            TEST_OPERATION_GENERATION,
            TEST_REQUEST_DIGEST,
            &arena.shifted.value.claim_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_Claim(
            &state,
            &arena.shifted.value.context_receipt,
            TEST_OPERATION_GENERATION,
            TEST_REQUEST_DIGEST,
            &arena.direct.claim_receipt));

    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_BuildIntentReceipt(
            &arena.direct.claim_receipt,
            SAFETY_PREEMPTION_ADMISSION_CANDIDATE_INTENT_COMMITTED,
            &arena.direct.intent_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_BuildIntentReceipt(
            &arena.direct.claim_receipt,
            SAFETY_PREEMPTION_ADMISSION_CANDIDATE_INTENT_COMMITTED,
            &arena.shifted.value.intent_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_BuildIntentReceipt(
            &arena.shifted.value.claim_receipt,
            SAFETY_PREEMPTION_ADMISSION_CANDIDATE_INTENT_COMMITTED,
            &arena.direct.intent_receipt));

    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_ResolveIntent(
            &arena.direct.state,
            &arena.direct.claim_receipt,
            &intent_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_ResolveIntent(
            &arena.direct.state,
            &arena.shifted.value.claim_receipt,
            &intent_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_ResolveIntent(
            &arena.shifted.value.state,
            &arena.direct.claim_receipt,
            &intent_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_ResolveIntent(
            &arena.direct.state,
            &claim_receipt,
            &arena.direct.intent_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_ResolveIntent(
            &arena.direct.state,
            &claim_receipt,
            &arena.shifted.value.intent_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_ResolveIntent(
            &arena.shifted.value.state,
            &claim_receipt,
            &arena.direct.intent_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_ResolveIntent(
            &state,
            &arena.direct.claim_receipt,
            &arena.direct.intent_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_ResolveIntent(
            &state,
            &arena.direct.claim_receipt,
            &arena.shifted.value.intent_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_ResolveIntent(
            &state,
            &arena.shifted.value.claim_receipt,
            &arena.direct.intent_receipt));

    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_BuildHandoffReceipt(
            &arena.direct.claim_receipt,
            SAFETY_PREEMPTION_ADMISSION_CANDIDATE_HANDOFF_WAITING,
            false,
            false,
            false,
            false,
            false,
            false,
            &arena.direct.handoff_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_BuildHandoffReceipt(
            &arena.direct.claim_receipt,
            SAFETY_PREEMPTION_ADMISSION_CANDIDATE_HANDOFF_WAITING,
            false,
            false,
            false,
            false,
            false,
            false,
            &arena.shifted.value.handoff_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_BuildHandoffReceipt(
            &arena.shifted.value.claim_receipt,
            SAFETY_PREEMPTION_ADMISSION_CANDIDATE_HANDOFF_WAITING,
            false,
            false,
            false,
            false,
            false,
            false,
            &arena.direct.handoff_receipt));

    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_SubmitHandoff(
            &arena.direct.state,
            &arena.direct.claim_receipt,
            &handoff_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_SubmitHandoff(
            &arena.direct.state,
            &arena.shifted.value.claim_receipt,
            &handoff_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_SubmitHandoff(
            &arena.shifted.value.state,
            &arena.direct.claim_receipt,
            &handoff_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_SubmitHandoff(
            &arena.direct.state,
            &claim_receipt,
            &arena.direct.handoff_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_SubmitHandoff(
            &arena.direct.state,
            &claim_receipt,
            &arena.shifted.value.handoff_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_SubmitHandoff(
            &arena.shifted.value.state,
            &claim_receipt,
            &arena.direct.handoff_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_SubmitHandoff(
            &state,
            &arena.direct.claim_receipt,
            &arena.direct.handoff_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_SubmitHandoff(
            &state,
            &arena.direct.claim_receipt,
            &arena.shifted.value.handoff_receipt));
    TEST_EXPECT_OVERLAP_REJECTED(
        arena,
        arena_before,
        SafetyPreemptionAdmissionCandidate_SubmitHandoff(
            &state,
            &arena.shifted.value.claim_receipt,
            &arena.direct.handoff_receipt));
    return 0U;
}

/* 验证空指针、初值、状态损坏和非规范布尔值均被拒绝。 */
static uint32_t TestSafetyPreemptionAdmission_Integrity(void)
{
    SafetyPreemptionAdmissionCandidateState state;
    SafetyPreemptionAdmissionCandidateState damaged;
    SafetyPreemptionAdmissionCandidateContextReceipt context_receipt;
    SafetyPreemptionAdmissionCandidateClaimReceipt claim_receipt;

    (void)memset(&state, 0xA5, sizeof(state));
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_Init(
                   0U,
                   TEST_OWNER_GENERATION,
                   TEST_FINALIZED_SEQUENCE,
                   true,
                   false,
                   &state) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&state,
                      &(SafetyPreemptionAdmissionCandidateState){0},
                      sizeof(state)) == 0);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_Init(
                   TEST_CONTEXT_GENERATION,
                   TEST_OWNER_GENERATION,
                   TEST_FINALIZED_SEQUENCE,
                   false,
                   false,
                   &state) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_Init(
                   TEST_CONTEXT_GENERATION,
                   TEST_OWNER_GENERATION,
                   TEST_FINALIZED_SEQUENCE,
                   true,
                   false,
                   &state) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_IsValid(&state));
    TEST_CHECK(!SafetyPreemptionAdmissionCandidate_IsValid(NULL));
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_CaptureContext(
                   &state, &context_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK);
    context_receipt.receipt_crc32c ^= 1U;
    TEST_CHECK(SafetyPreemptionAdmissionCandidate_Claim(
                   &state,
                   &context_receipt,
                   TEST_OPERATION_GENERATION,
                   TEST_REQUEST_DIGEST,
                   &claim_receipt) ==
               SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_RECEIPT_INVALID);

    damaged = state;
    damaged.ordinary_admission_open = 2U;
    TestSafetyPreemptionAdmission_ResealState(&damaged);
    TEST_CHECK(!SafetyPreemptionAdmissionCandidate_IsValid(&damaged));
    damaged = state;
    damaged.state_crc32c ^= 1U;
    TEST_CHECK(!SafetyPreemptionAdmissionCandidate_IsValid(&damaged));
    damaged = state;
    damaged.phase =
        (uint32_t)SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_ENTRY_READY;
    TestSafetyPreemptionAdmission_ResealState(&damaged);
    TEST_CHECK(!SafetyPreemptionAdmissionCandidate_IsValid(&damaged));

    return 0U;
}

/* 依次执行全部受控抢占准入候选用例；返回首个失败源码行。 */
int main(void)
{
    uint32_t result;

    result = TestSafetyPreemptionAdmission_HappyPath();
    if (result == 0U) {
        result = TestSafetyPreemptionAdmission_ClaimAndAbort();
    }
    if (result == 0U) {
        result = TestSafetyPreemptionAdmission_IntentFailures();
    }
    if (result == 0U) {
        result = TestSafetyPreemptionAdmission_HandoffFailures();
    }
    if (result == 0U) {
        result = TestSafetyPreemptionAdmission_OverlapCoverage();
    }
    if (result == 0U) {
        result = TestSafetyPreemptionAdmission_Integrity();
    }

    return (result == 0U) ? 0 : (int)result;
}
