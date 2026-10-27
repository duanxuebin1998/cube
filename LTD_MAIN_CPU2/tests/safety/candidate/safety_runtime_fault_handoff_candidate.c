/*
 * 模块职责：实现候选结果到独立硬故障交接义务的无状态纯值分类。
 * 安全边界：本文件不接运行对象、不调用外部函数，也不宣称产品动作已经发生。
 */
#include "safety_runtime_fault_handoff_candidate.h"

#include "safety_result_invalidate_candidate.h"
#include "safety_result_update_publish_candidate.h"
#include "safety_runtime_ingress_candidate.h"
#include "safety_runtime_owner_candidate.h"
#include "safety_runtime_result_binding_candidate.h"
#include "safety_runtime_result_port_candidate.h"

#include <stddef.h>

_Static_assert(
    sizeof(SafetyRuntimeFaultHandoffCandidateDecision) ==
        SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DECISION_SIZE,
    "fault handoff decision size mismatch");
_Static_assert(
    offsetof(SafetyRuntimeFaultHandoffCandidateDecision, route) == 0U,
    "fault handoff route offset mismatch");
_Static_assert(
    offsetof(SafetyRuntimeFaultHandoffCandidateDecision, domain) == 4U,
    "fault handoff domain offset mismatch");
_Static_assert(
    offsetof(SafetyRuntimeFaultHandoffCandidateDecision, raw_result) == 8U,
    "fault handoff raw result offset mismatch");
_Static_assert(
    offsetof(SafetyRuntimeFaultHandoffCandidateDecision, failure_class) == 12U,
    "fault handoff failure class offset mismatch");
_Static_assert(
    offsetof(
        SafetyRuntimeFaultHandoffCandidateDecision,
        required_obligations) == 16U,
    "fault handoff obligations offset mismatch");
_Static_assert(
    SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED == 0,
    "fault handoff route zero must fail closed");
_Static_assert(
    SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL ==
        UINT32_C(0x0000000F),
    "fault handoff obligation mask mismatch");
_Static_assert(
    SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_OK == 0,
    "ingress normal result changed");
_Static_assert(
    SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED == 1,
    "ingress fault-locked result changed");
_Static_assert(
    SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK == 0,
    "owner normal result changed");
_Static_assert(
    SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED == 1,
    "owner fault-locked result changed");
_Static_assert(
    SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK == 0,
    "completion normal result changed");
_Static_assert(
    SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PREPARED_OK == 0,
    "result binding prepared result changed");
_Static_assert(
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK == 0,
    "result port normal result changed");
_Static_assert(
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED == 1,
    "result port fault-locked result changed");
_Static_assert(
    SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_OK == 0,
    "result update publish normal result changed");
_Static_assert(
    SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED == 1,
    "result update publish fault-locked result changed");
_Static_assert(
    SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OK == 0,
    "result invalidate normal result changed");
_Static_assert(
    SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED == 1,
    "result invalidate fault-locked result changed");

/* 继续路线不携带失败域或未执行义务。 */
static SafetyRuntimeFaultHandoffCandidateDecision
SafetyRuntimeFaultHandoffCandidate_MakeContinue(
    uint32_t route,
    uint32_t raw_result)
{
    SafetyRuntimeFaultHandoffCandidateDecision decision;

    decision.route = route;
    decision.domain =
        (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_NONE;
    decision.raw_result = raw_result;
    decision.failure_class =
        (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_NONE;
    decision.required_obligations = 0U;
    return decision;
}

/* 交接路线总是一次性携带完整四项义务。 */
static SafetyRuntimeFaultHandoffCandidateDecision
SafetyRuntimeFaultHandoffCandidate_MakeHandoff(
    uint32_t domain,
    uint32_t raw_result,
    uint32_t failure_class)
{
    SafetyRuntimeFaultHandoffCandidateDecision decision;

    decision.route =
        (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED;
    decision.domain = domain;
    decision.raw_result = raw_result;
    decision.failure_class = failure_class;
    decision.required_obligations =
        SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL;
    return decision;
}

/*
 * 函数用途：把入口推进结果分类为继续路线或失败交接义务。
 * 调用场景：host-only ingress 返回后、调用方采用任何后继值之前调用。
 * 关键约束：只转换纯值，不执行 trip、结果关闭或端口动作。
 */
SafetyRuntimeFaultHandoffCandidateDecision
SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(uint32_t raw_result)
{
    SafetyRuntimeFaultHandoffCandidateDecision decision;

    if (raw_result ==
        (uint32_t)SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_OK) {
        decision = SafetyRuntimeFaultHandoffCandidate_MakeContinue(
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_NORMAL,
            raw_result);
    } else if (
        raw_result ==
        (uint32_t)
            SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED) {
        decision = SafetyRuntimeFaultHandoffCandidate_MakeContinue(
            (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_COMMITTED_FAULT_LOCKED,
            raw_result);
    } else if (
        raw_result <=
        (uint32_t)
            SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR) {
        decision = SafetyRuntimeFaultHandoffCandidate_MakeHandoff(
            (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_INGRESS,
            raw_result,
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_DEFINED_NONCOMMITTED);
    } else {
        decision = SafetyRuntimeFaultHandoffCandidate_MakeHandoff(
            (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_INGRESS,
            raw_result,
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_UNKNOWN);
    }
    return decision;
}

/*
 * 函数用途：把唯一 owner 推进结果分类为继续路线或失败交接义务。
 * 调用场景：host-only owner 返回后、调用方采用动作和后继状态之前调用。
 * 关键约束：已提交故障锁定只能继续其既有状态，非提交失败不得被误作成功。
 */
SafetyRuntimeFaultHandoffCandidateDecision
SafetyRuntimeFaultHandoffCandidate_RouteOwnerResult(uint32_t raw_result)
{
    SafetyRuntimeFaultHandoffCandidateDecision decision;

    if (raw_result ==
        (uint32_t)SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK) {
        decision = SafetyRuntimeFaultHandoffCandidate_MakeContinue(
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_NORMAL,
            raw_result);
    } else if (
        raw_result ==
        (uint32_t)
            SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED) {
        decision = SafetyRuntimeFaultHandoffCandidate_MakeContinue(
            (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_COMMITTED_FAULT_LOCKED,
            raw_result);
    } else if (
        raw_result <=
        (uint32_t)SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_RUNTIME_ERROR) {
        decision = SafetyRuntimeFaultHandoffCandidate_MakeHandoff(
            (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_OWNER,
            raw_result,
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_DEFINED_NONCOMMITTED);
    } else {
        decision = SafetyRuntimeFaultHandoffCandidate_MakeHandoff(
            (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_OWNER,
            raw_result,
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_UNKNOWN);
    }
    return decision;
}

/*
 * 函数用途：把动作完成事件构造结果分类为继续路线或失败交接义务。
 * 调用场景：host-only 端口完成事实经过票据校验后调用。
 * 关键约束：只有规范 OK 可以继续消费完成事件，未知值必须失败关闭。
 */
SafetyRuntimeFaultHandoffCandidateDecision
SafetyRuntimeFaultHandoffCandidate_RouteCompletionResult(uint32_t raw_result)
{
    SafetyRuntimeFaultHandoffCandidateDecision decision;

    if (raw_result ==
        (uint32_t)SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK) {
        decision = SafetyRuntimeFaultHandoffCandidate_MakeContinue(
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_NORMAL,
            raw_result);
    } else if (
        raw_result <=
        (uint32_t)
            SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_FACT_INVALID) {
        decision = SafetyRuntimeFaultHandoffCandidate_MakeHandoff(
            (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_COMPLETION,
            raw_result,
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_DEFINED_NONCOMMITTED);
    } else {
        decision = SafetyRuntimeFaultHandoffCandidate_MakeHandoff(
            (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_COMPLETION,
            raw_result,
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_UNKNOWN);
    }
    return decision;
}

/* 只有完整结果绑定准备成功可以继续，其余值携带四项独立交接义务。 */
SafetyRuntimeFaultHandoffCandidateDecision
SafetyRuntimeFaultHandoffCandidate_RouteResultBindingResult(
    uint32_t raw_result)
{
    SafetyRuntimeFaultHandoffCandidateDecision decision;

    if (raw_result ==
        (uint32_t)
            SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PREPARED_OK) {
        decision = SafetyRuntimeFaultHandoffCandidate_MakeContinue(
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_NORMAL,
            raw_result);
    } else if (
        raw_result <=
        (uint32_t)
            SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_BINDING_INVALID) {
        decision = SafetyRuntimeFaultHandoffCandidate_MakeHandoff(
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_BINDING,
            raw_result,
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_DEFINED_NONCOMMITTED);
    } else {
        decision = SafetyRuntimeFaultHandoffCandidate_MakeHandoff(
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_BINDING,
            raw_result,
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_UNKNOWN);
    }
    return decision;
}

/* 只有结果端口的两个提交结果可以继续，其余值携带四项独立交接义务。 */
SafetyRuntimeFaultHandoffCandidateDecision
SafetyRuntimeFaultHandoffCandidate_RouteResultPortResult(uint32_t raw_result)
{
    SafetyRuntimeFaultHandoffCandidateDecision decision;

    if (raw_result ==
        (uint32_t)SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK) {
        decision = SafetyRuntimeFaultHandoffCandidate_MakeContinue(
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_NORMAL,
            raw_result);
    } else if (
        raw_result ==
        (uint32_t)
            SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED) {
        decision = SafetyRuntimeFaultHandoffCandidate_MakeContinue(
            (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_COMMITTED_FAULT_LOCKED,
            raw_result);
    } else if (
        raw_result <=
        (uint32_t)
            SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR) {
        decision = SafetyRuntimeFaultHandoffCandidate_MakeHandoff(
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_PORT,
            raw_result,
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_DEFINED_NONCOMMITTED);
    } else {
        decision = SafetyRuntimeFaultHandoffCandidate_MakeHandoff(
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_PORT,
            raw_result,
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_UNKNOWN);
    }
    return decision;
}

/* 只有连续结果更新的两个提交结果可以继续，其余值携带四项独立交接义务。 */
SafetyRuntimeFaultHandoffCandidateDecision
SafetyRuntimeFaultHandoffCandidate_RouteResultUpdatePublishResult(
    uint32_t raw_result)
{
    SafetyRuntimeFaultHandoffCandidateDecision decision;

    if (raw_result ==
        (uint32_t)SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_OK) {
        decision = SafetyRuntimeFaultHandoffCandidate_MakeContinue(
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_NORMAL,
            raw_result);
    } else if (
        raw_result ==
        (uint32_t)
            SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED) {
        decision = SafetyRuntimeFaultHandoffCandidate_MakeContinue(
            (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_COMMITTED_FAULT_LOCKED,
            raw_result);
    } else if (
        raw_result <=
        (uint32_t)
            SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_PORT_COMMIT_REJECTED) {
        decision = SafetyRuntimeFaultHandoffCandidate_MakeHandoff(
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_UPDATE_PUBLISH,
            raw_result,
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_DEFINED_NONCOMMITTED);
    } else {
        decision = SafetyRuntimeFaultHandoffCandidate_MakeHandoff(
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_UPDATE_PUBLISH,
            raw_result,
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_UNKNOWN);
    }
    return decision;
}

/* 只有结果失效协调器的两个提交结果可以继续，其余值携带四项独立交接义务。 */
SafetyRuntimeFaultHandoffCandidateDecision
SafetyRuntimeFaultHandoffCandidate_RouteResultInvalidateResult(
    uint32_t raw_result)
{
    SafetyRuntimeFaultHandoffCandidateDecision decision;

    if (raw_result ==
        (uint32_t)SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OK) {
        decision = SafetyRuntimeFaultHandoffCandidate_MakeContinue(
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_NORMAL,
            raw_result);
    } else if (
        raw_result ==
        (uint32_t)
            SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED) {
        decision = SafetyRuntimeFaultHandoffCandidate_MakeContinue(
            (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_COMMITTED_FAULT_LOCKED,
            raw_result);
    } else if (
        raw_result <=
        (uint32_t)
            SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR) {
        decision = SafetyRuntimeFaultHandoffCandidate_MakeHandoff(
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_INVALIDATE,
            raw_result,
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_DEFINED_NONCOMMITTED);
    } else {
        decision = SafetyRuntimeFaultHandoffCandidate_MakeHandoff(
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_INVALIDATE,
            raw_result,
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_UNKNOWN);
    }
    return decision;
}
