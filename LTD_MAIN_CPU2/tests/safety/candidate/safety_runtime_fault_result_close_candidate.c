/*
 * 模块职责：实现硬故障交接决策到结果门关闭后继值的主机候选组合。
 * 安全边界：本文件不拥有运行态，不调用 Tick、Step 或稳定结果接口，也不执行产品动作。
 */
#include "safety_runtime_fault_result_close_candidate.h"

#include <stddef.h>
#include <string.h>

_Static_assert(
    sizeof(SafetyRuntimeFaultResultCloseCandidateAdvance) ==
        SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_ADVANCE_SIZE,
    "fault result close advance size mismatch");
_Static_assert(
    sizeof(SafetyRuntimeFaultResultCloseCandidateCommit) ==
        SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_COMMIT_SIZE,
    "fault result close commit size mismatch");
_Static_assert(
    sizeof(SafetyResultGateCandidateState) ==
        SAFETY_RESULT_GATE_CANDIDATE_STATE_SIZE,
    "fault result close gate size mismatch");
_Static_assert(
    sizeof(SafetyRuntimeFaultHandoffCandidateDecision) ==
        SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DECISION_SIZE,
    "fault result close decision size mismatch");
_Static_assert(
    offsetof(SafetyRuntimeFaultResultCloseCandidateAdvance, next_gate) == 0U,
    "fault result close gate offset mismatch");
_Static_assert(
    offsetof(
        SafetyRuntimeFaultResultCloseCandidateAdvance,
        source_decision) == 128U,
    "fault result close source decision offset mismatch");
_Static_assert(
    offsetof(
        SafetyRuntimeFaultResultCloseCandidateAdvance,
        decision_validation) == 148U,
    "fault result close decision validation offset mismatch");
_Static_assert(
    offsetof(
        SafetyRuntimeFaultResultCloseCandidateAdvance,
        gate_close_result) == 152U,
    "fault result close result offset mismatch");
_Static_assert(
    offsetof(
        SafetyRuntimeFaultResultCloseCandidateAdvance,
        modeled_prepared_obligations) == 156U,
    "fault result close prepared obligations offset mismatch");
_Static_assert(
    offsetof(
        SafetyRuntimeFaultResultCloseCandidateAdvance,
        pending_obligations) == 160U,
    "fault result close pending obligations offset mismatch");
_Static_assert(
    offsetof(
        SafetyRuntimeFaultResultCloseCandidateAdvance,
        reserved_zero) == 164U,
    "fault result close reserved offset mismatch");
_Static_assert(
    offsetof(
        SafetyRuntimeFaultResultCloseCandidateAdvance,
        source_gate) == 168U,
    "fault result close source gate offset mismatch");
_Static_assert(
    offsetof(SafetyRuntimeFaultResultCloseCandidateCommit, next_gate) == 0U,
    "fault result close commit gate offset mismatch");
_Static_assert(
    offsetof(
        SafetyRuntimeFaultResultCloseCandidateCommit,
        source_decision) == 128U,
    "fault result close commit decision offset mismatch");
_Static_assert(
    offsetof(
        SafetyRuntimeFaultResultCloseCandidateCommit,
        committed_obligations) == 148U,
    "fault result close committed obligations offset mismatch");
_Static_assert(
    offsetof(
        SafetyRuntimeFaultResultCloseCandidateCommit,
        pending_obligations) == 152U,
    "fault result close commit pending obligations offset mismatch");
_Static_assert(
    offsetof(
        SafetyRuntimeFaultResultCloseCandidateCommit,
        reserved_zero) == 156U,
    "fault result close commit reserved offset mismatch");
_Static_assert(
    SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_MODELED_PREPARED_OBLIGATIONS ==
        UINT32_C(0x00000002),
    "fault result close prepared obligations mismatch");
_Static_assert(
    SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_PENDING_OBLIGATIONS ==
        UINT32_C(0x0000000F),
    "fault result close pending obligations mismatch");
_Static_assert(
    SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_COMMITTED_OBLIGATIONS ==
        UINT32_C(0x00000002),
    "fault result close committed obligations mismatch");
_Static_assert(
    SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_COMMITTED_PENDING_OBLIGATIONS ==
        UINT32_C(0x0000000D),
    "fault result close committed pending obligations mismatch");

/* 判断两个固定大小对象的存储区是否包含共同字节，不读取对象内容。 */
static uint32_t SafetyRuntimeFaultResultCloseCandidate_ObjectsOverlap(
    const unsigned char *first_object,
    size_t first_size,
    const unsigned char *second_object,
    size_t second_size)
{
    size_t index;
    uint32_t overlaps = 0U;

    for (index = 0U; index < first_size; index++) {
        if (&first_object[index] == second_object) {
            overlaps = 1U;
        }
    }
    for (index = 0U; index < second_size; index++) {
        if (&second_object[index] == first_object) {
            overlaps = 1U;
        }
    }

    return overlaps;
}

/* 空指针不参与重叠判断；公开入口随后单独处理空参数。 */
static uint32_t SafetyRuntimeFaultResultCloseCandidate_NonNullObjectsOverlap(
    const unsigned char *first_object,
    size_t first_size,
    const unsigned char *second_object,
    size_t second_size)
{
    uint32_t overlaps = 0U;

    if ((first_object != NULL) && (second_object != NULL)) {
        overlaps = SafetyRuntimeFaultResultCloseCandidate_ObjectsOverlap(
            first_object,
            first_size,
            second_object,
            second_size);
    }

    return overlaps;
}

/* 逐字段比较纯值决策，避免依赖结构填充字节。 */
static uint32_t SafetyRuntimeFaultResultCloseCandidate_DecisionsMatch(
    SafetyRuntimeFaultHandoffCandidateDecision first,
    SafetyRuntimeFaultHandoffCandidateDecision second)
{
    uint32_t matches = 0U;

    if ((first.route == second.route) &&
        (first.domain == second.domain) &&
        (first.raw_result == second.raw_result) &&
        (first.failure_class == second.failure_class) &&
        (first.required_obligations == second.required_obligations)) {
        matches = 1U;
    }

    return matches;
}

/* 只有 fault-handoff 分类器能够生成的两种提交形态属于合法非交接结果。 */
static uint32_t
SafetyRuntimeFaultResultCloseCandidate_IsCanonicalContinueDecision(
    SafetyRuntimeFaultHandoffCandidateDecision decision)
{
    uint32_t is_canonical = 0U;

    if ((decision.domain ==
         (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_NONE) &&
        (decision.failure_class ==
         (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_NONE) &&
        (decision.required_obligations == 0U)) {
        if ((decision.route ==
             (uint32_t)
                 SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_NORMAL) &&
            (decision.raw_result == 0U)) {
            is_canonical = 1U;
        } else if (
            (decision.route ==
             (uint32_t)
                 SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_COMMITTED_FAULT_LOCKED) &&
            (decision.raw_result == 1U)) {
            is_canonical = 1U;
        } else {
            is_canonical = 0U;
        }
    }

    return is_canonical;
}

/* 使用现有七种分类入口重算决策，不在本模块复制任何结果值域。 */
static uint32_t SafetyRuntimeFaultResultCloseCandidate_RecomputeDecision(
    SafetyRuntimeFaultHandoffCandidateDecision decision,
    SafetyRuntimeFaultHandoffCandidateDecision *canonical_decision)
{
    uint32_t domain_supported = 1U;

    if (decision.domain ==
        (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_INGRESS) {
        *canonical_decision =
            SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(
                decision.raw_result);
    } else if (
        decision.domain ==
        (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_OWNER) {
        *canonical_decision =
            SafetyRuntimeFaultHandoffCandidate_RouteOwnerResult(
                decision.raw_result);
    } else if (
        decision.domain ==
        (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_COMPLETION) {
        *canonical_decision =
            SafetyRuntimeFaultHandoffCandidate_RouteCompletionResult(
                decision.raw_result);
    } else if (
        decision.domain ==
        (uint32_t)
            SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_BINDING) {
        *canonical_decision =
            SafetyRuntimeFaultHandoffCandidate_RouteResultBindingResult(
                decision.raw_result);
    } else if (
        decision.domain ==
        (uint32_t)
            SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_PORT) {
        *canonical_decision =
            SafetyRuntimeFaultHandoffCandidate_RouteResultPortResult(
                decision.raw_result);
    } else if (
        decision.domain ==
        (uint32_t)
            SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_UPDATE_PUBLISH) {
        *canonical_decision =
            SafetyRuntimeFaultHandoffCandidate_RouteResultUpdatePublishResult(
                decision.raw_result);
    } else if (
        decision.domain ==
        (uint32_t)
            SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_INVALIDATE) {
        *canonical_decision =
            SafetyRuntimeFaultHandoffCandidate_RouteResultInvalidateResult(
                decision.raw_result);
    } else {
        domain_supported = 0U;
    }

    return domain_supported;
}

/*
 * 函数用途：验证交接决策并准备失败关闭的结果门后继值。
 * 调用场景：候选运行链返回非提交结果后，由独立 host-only 交接边界调用。
 * 关键约束：只生成纯值后继，不执行 runtime trip、运动禁止、看门狗或产品发布。
 */
SafetyRuntimeFaultResultCloseCandidateResult
SafetyRuntimeFaultResultCloseCandidate_Apply(
    SafetyRuntimeFaultHandoffCandidateDecision decision,
    const SafetyResultGateCandidateState *current_gate,
    SafetyRuntimeFaultResultCloseCandidateAdvance *out_advance)
{
    SafetyRuntimeFaultHandoffCandidateDecision canonical_decision = {0};
    SafetyResultGateCandidateState gate_copy;
    SafetyRuntimeFaultResultCloseCandidateAdvance candidate = {0};
    SafetyRuntimeFaultResultCloseCandidateResult result;
    SafetyRuntimeFaultResultCloseCandidateDecisionValidation
        decision_validation;
    SafetyResultGateCandidateResult close_result;

    if (SafetyRuntimeFaultResultCloseCandidate_NonNullObjectsOverlap(
            (const unsigned char *)current_gate,
            sizeof(*current_gate),
            (const unsigned char *)out_advance,
            sizeof(*out_advance)) != 0U) {
        return
            SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (out_advance == NULL) {
        return
            SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (current_gate == NULL) {
        (void)memcpy(out_advance, &candidate, sizeof(*out_advance));
        return
            SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if ((decision.route !=
         (uint32_t)
             SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED) &&
        (SafetyRuntimeFaultResultCloseCandidate_IsCanonicalContinueDecision(
             decision) != 0U)) {
        (void)memcpy(out_advance, &candidate, sizeof(*out_advance));
        return
            SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_DECISION_NOT_HANDOFF;
    }
    if ((decision.route ==
         (uint32_t)
             SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED) &&
        (SafetyRuntimeFaultResultCloseCandidate_RecomputeDecision(
             decision,
             &canonical_decision) != 0U) &&
        (SafetyRuntimeFaultResultCloseCandidate_DecisionsMatch(
             decision,
             canonical_decision) != 0U)) {
        decision_validation =
            SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF;
    } else {
        decision_validation =
            SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_INVALID_FAIL_CLOSED;
    }

    (void)memcpy(&gate_copy, current_gate, sizeof(gate_copy));
    close_result = SafetyResultGateCandidate_CloseFromTrip(
        &gate_copy,
        &candidate.next_gate);
    if ((close_result == SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED) &&
        (candidate.next_gate.gate_state ==
         (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TRIP_CLOSED) &&
        SafetyResultGateCandidate_IsValid(&candidate.next_gate)) {
        result =
            SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED;
    } else if (
        (close_result ==
         SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED) &&
        (candidate.next_gate.gate_state ==
         (uint32_t)
             SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TERMINAL_CLOSED) &&
        SafetyResultGateCandidate_IsValid(&candidate.next_gate)) {
        result =
            SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TERMINAL_CLOSED;
    } else if (
        (close_result == SAFETY_RESULT_GATE_CANDIDATE_RESULT_STATE_INVALID) &&
        (candidate.next_gate.gate_state ==
         (uint32_t)
             SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TERMINAL_CLOSED) &&
        SafetyResultGateCandidate_IsValid(&candidate.next_gate)) {
        result =
            SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_STATE_INVALID_TERMINAL_CLOSED;
    } else {
        candidate =
            (SafetyRuntimeFaultResultCloseCandidateAdvance){0};
        (void)memcpy(out_advance, &candidate, sizeof(*out_advance));
        return
            SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_GATE_CLOSE_UNEXPECTED;
    }

    candidate.source_decision = decision;
    candidate.decision_validation = (uint32_t)decision_validation;
    candidate.gate_close_result = (uint32_t)close_result;
    candidate.modeled_prepared_obligations =
        SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_MODELED_PREPARED_OBLIGATIONS;
    candidate.pending_obligations =
        SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_PENDING_OBLIGATIONS;
    candidate.reserved_zero = 0U;
    (void)memcpy(
        &candidate.source_gate,
        current_gate,
        sizeof(candidate.source_gate));
    (void)memcpy(out_advance, &candidate, sizeof(*out_advance));
    return result;
}

/*
 * 函数用途：把仍绑定原 gate 的完整准备值转换为 host-only 已采用纯值。
 * 调用场景：调用方准备在受控 authority 下发布结果门关闭状态之前调用。
 * 关键约束：重新执行 Apply 并逐字节核对；只结清结果可见性关闭义务。
 */
SafetyRuntimeFaultResultCloseCandidateResult
SafetyRuntimeFaultResultCloseCandidate_Commit(
    const SafetyResultGateCandidateState *current_gate,
    const SafetyRuntimeFaultResultCloseCandidateAdvance *prepared_advance,
    SafetyRuntimeFaultResultCloseCandidateCommit *out_commit)
{
    SafetyRuntimeFaultResultCloseCandidateAdvance expected_advance = {0};
    SafetyRuntimeFaultResultCloseCandidateCommit candidate = {0};
    SafetyRuntimeFaultResultCloseCandidateResult prepare_result;
    SafetyRuntimeFaultResultCloseCandidateResult commit_result;

    if ((SafetyRuntimeFaultResultCloseCandidate_NonNullObjectsOverlap(
             (const unsigned char *)current_gate,
             sizeof(*current_gate),
             (const unsigned char *)prepared_advance,
             sizeof(*prepared_advance)) != 0U) ||
        (SafetyRuntimeFaultResultCloseCandidate_NonNullObjectsOverlap(
             (const unsigned char *)current_gate,
             sizeof(*current_gate),
             (const unsigned char *)out_commit,
             sizeof(*out_commit)) != 0U) ||
        (SafetyRuntimeFaultResultCloseCandidate_NonNullObjectsOverlap(
             (const unsigned char *)prepared_advance,
             sizeof(*prepared_advance),
             (const unsigned char *)out_commit,
             sizeof(*out_commit)) != 0U)) {
        return
            SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (out_commit == NULL) {
        return
            SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if ((current_gate == NULL) || (prepared_advance == NULL)) {
        (void)memcpy(out_commit, &candidate, sizeof(*out_commit));
        return
            SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (memcmp(
            current_gate,
            &prepared_advance->source_gate,
            sizeof(*current_gate)) != 0) {
        (void)memcpy(out_commit, &candidate, sizeof(*out_commit));
        return
            SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_MISMATCH;
    }

    prepare_result = SafetyRuntimeFaultResultCloseCandidate_Apply(
        prepared_advance->source_decision,
        current_gate,
        &expected_advance);
    if (((prepare_result !=
          SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED) &&
         (prepare_result !=
          SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TERMINAL_CLOSED) &&
         (prepare_result !=
          SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_STATE_INVALID_TERMINAL_CLOSED)) ||
        (memcmp(
             prepared_advance,
             &expected_advance,
             sizeof(expected_advance)) != 0)) {
        (void)memcpy(out_commit, &candidate, sizeof(*out_commit));
        return
            SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_MISMATCH;
    }

    (void)memcpy(
        &candidate.next_gate,
        &prepared_advance->next_gate,
        sizeof(candidate.next_gate));
    candidate.source_decision = prepared_advance->source_decision;
    candidate.committed_obligations =
        SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_COMMITTED_OBLIGATIONS;
    candidate.pending_obligations =
        SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_COMMITTED_PENDING_OBLIGATIONS;
    candidate.reserved_zero = 0U;
    (void)memcpy(out_commit, &candidate, sizeof(*out_commit));

    if (prepare_result ==
        SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED) {
        commit_result =
            SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_COMMITTED_TRIP_CLOSED;
    } else {
        commit_result =
            SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_COMMITTED_TERMINAL_CLOSED;
    }

    return commit_result;
}
