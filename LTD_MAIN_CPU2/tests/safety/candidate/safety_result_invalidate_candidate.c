/*
 * 模块职责：实现 RESULT_INVALIDATE 完成、唯一 owner 推进和结果门关闭的 host-only 纯值协调。
 * 安全边界：全部后继值先在局部对象中形成；本文件不发布 payload，不保留指针或私有状态。
 */
#include "safety_result_invalidate_candidate.h"
#include "../../../Services/Safety/Internal/Core/safety_value_helpers_internal.h"

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#define SAFETY_RESULT_INVALIDATE_CANDIDATE_OBJECT_COUNT 6UL

_Static_assert(
    SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OK == 0,
    "result invalidate success value changed");
_Static_assert(
    SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED == 1,
    "result invalidate fault-locked value changed");
_Static_assert(
    SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR == 19,
    "result invalidate result range changed");

/* 在首次内容访问前检查 Apply 的六个外部对象。 */
static bool SafetyResultInvalidateCandidate_ApplyObjectsOverlap(
    const SafetyRuntimeOwnerCandidateContext *expected_owner_context,
    const SafetyRuntimeOwnerCandidateState *current_owner,
    const SafetyRuntimeOwnerCandidateActionTicket *action_ticket,
    const SafetyRuntimeOwnerCandidateCompletionFact *completion_fact,
    const SafetyResultGateCandidateState *current_gate,
    const SafetyResultInvalidateCandidateAdvance *out_advance)
{
    const SafetyValueObjectDescriptor objects
        [SAFETY_RESULT_INVALIDATE_CANDIDATE_OBJECT_COUNT] = {
            {(const unsigned char *)expected_owner_context,
             sizeof(*expected_owner_context)},
            {(const unsigned char *)current_owner,
             sizeof(*current_owner)},
            {(const unsigned char *)action_ticket,
             sizeof(*action_ticket)},
            {(const unsigned char *)completion_fact,
             sizeof(*completion_fact)},
            {(const unsigned char *)current_gate,
             sizeof(*current_gate)},
            {(const unsigned char *)out_advance,
             sizeof(*out_advance)}};

    return SafetyValue_ObjectSetOverlaps(
        objects,
        SAFETY_RESULT_INVALIDATE_CANDIDATE_OBJECT_COUNT);
}

/* 与 owner 的公开上下文合同保持相同非保留值域。 */
static bool SafetyResultInvalidateCandidate_OwnerContextIsValid(
    const SafetyRuntimeOwnerCandidateContext *context)
{
    return (context->boot_incarnation_id != UINT64_C(0)) &&
           (context->boot_incarnation_id != UINT64_MAX) &&
           (context->safety_session_epoch_id != UINT64_C(0)) &&
           (context->safety_session_epoch_id != UINT64_MAX) &&
           (context->time_domain_id != 0U) &&
           (context->time_domain_id != UINT32_MAX) &&
           (context->config_generation != 0U) &&
           (context->config_generation != UINT32_MAX) &&
           (context->reserved_zero == 0U);
}

/* 失效票据除动作身份外不得携带结果、运动、故障或输入证据载荷。 */
static bool SafetyResultInvalidateCandidate_ActionIsCanonical(
    const SafetyRuntimeOwnerCandidateActionTicket *ticket)
{
    return (ticket->action_type ==
            (uint32_t)SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE) &&
           (ticket->direction ==
            (uint32_t)SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) &&
           (ticket->speed_x100 == 0U) &&
           (ticket->frequency_hz_x1000 == 0U) &&
           (ticket->sample_counter == 0U) &&
           (ticket->position_01mm == 0) &&
           (ticket->fault_reason ==
            (uint32_t)SAFETY_RUNTIME_FAULT_NONE) &&
           (ticket->external_fault_code == 0U) &&
           (ticket->source_input_crc32c == 0U) &&
           (ticket->position_value_crc32c == 0U) &&
           (ticket->input_consume_deadline_ms == UINT64_C(0));
}

/* 结果门必须仍绑定本次 owner 的同一启动、会话、时域和配置身份。 */
static bool SafetyResultInvalidateCandidate_GateMatchesContext(
    const SafetyResultGateCandidateState *gate,
    const SafetyRuntimeOwnerCandidateContext *context)
{
    return (gate->boot_incarnation_id == context->boot_incarnation_id) &&
           (gate->safety_session_epoch_id ==
            context->safety_session_epoch_id) &&
           (gate->time_domain_id == context->time_domain_id) &&
           (gate->config_generation == context->config_generation) &&
           (gate->config_crc32c == context->config_crc32c);
}

/* 失效协调只允许从仍可能承载本上下文结果的四种可恢复状态关闭。 */
static bool SafetyResultInvalidateCandidate_GateStateIsAccepted(
    uint32_t gate_state)
{
    return (gate_state ==
            (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN) ||
           (gate_state ==
            (uint32_t)
                SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_INPUT_PENDING) ||
           (gate_state ==
            (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_UPDATING) ||
           (gate_state ==
            (uint32_t)
                SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_CONTEXT_CLOSED);
}

/* 把 owner 完成构造结果映射到本协调器的独立失败域。 */
static SafetyResultInvalidateCandidateResult
SafetyResultInvalidateCandidate_MapCompletionResult(
    SafetyRuntimeOwnerCandidateCompletionResult completion_result)
{
    SafetyResultInvalidateCandidateResult result;

    switch (completion_result) {
        case SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_INVALID_ARGUMENT:
            result =
                SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_COMPLETION_INVALID_ARGUMENT;
            break;
        case SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_STATE_INVALID:
            result =
                SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_COMPLETION_STATE_INVALID;
            break;
        case SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_TICKET_INVALID:
            result =
                SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_COMPLETION_TICKET_INVALID;
            break;
        case SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_TICKET_MISMATCH:
            result =
                SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_COMPLETION_TICKET_MISMATCH;
            break;
        case SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_FACT_INVALID:
        default:
            result =
                SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_COMPLETION_FACT_INVALID;
            break;
    }
    return result;
}

/* 把 owner Tick 结果映射到保留 raw 0/1 提交语义的统一结果域。 */
static SafetyResultInvalidateCandidateResult
SafetyResultInvalidateCandidate_MapOwnerResult(
    SafetyRuntimeOwnerCandidateResult owner_result)
{
    SafetyResultInvalidateCandidateResult result;

    switch (owner_result) {
        case SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK:
            result = SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OK;
            break;
        case SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED:
            result =
                SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED;
            break;
        case SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_INVALID_ARGUMENT:
            result =
                SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OWNER_INVALID_ARGUMENT;
            break;
        case SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_CONTEXT_INVALID:
            result =
                SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OWNER_CONTEXT_INVALID;
            break;
        case SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_STATE_INVALID:
            result =
                SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OWNER_STATE_INVALID;
            break;
        case SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_CONTEXT_MISMATCH:
            result =
                SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OWNER_CONTEXT_MISMATCH;
            break;
        case SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_GENERATION_MISMATCH:
            result =
                SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OWNER_GENERATION_MISMATCH;
            break;
        case SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_GENERATION_EXHAUSTED:
            result =
                SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OWNER_GENERATION_EXHAUSTED;
            break;
        case SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_RUNTIME_ERROR:
        default:
            result =
                SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR;
            break;
    }
    return result;
}

/* 普通关闭必须形成同上下文 CONTEXT_CLOSED，包含已关闭重试的原值。 */
static bool SafetyResultInvalidateCandidate_NormalGateIsPrepared(
    SafetyResultGateCandidateResult close_result,
    const SafetyResultGateCandidateState *gate)
{
    return (close_result == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK) &&
           (gate->gate_state ==
            (uint32_t)
                SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_CONTEXT_CLOSED) &&
           SafetyResultGateCandidate_IsValid(gate);
}

/* 故障锁定只允许采用不可重开的 TRIP 或计数终点 TERMINAL。 */
static bool SafetyResultInvalidateCandidate_FaultGateIsPrepared(
    SafetyResultGateCandidateResult close_result,
    const SafetyResultGateCandidateState *gate)
{
    bool is_prepared = false;

    if ((close_result ==
         SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED) &&
        (gate->gate_state ==
         (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TRIP_CLOSED)) {
        is_prepared = true;
    } else if (
        (close_result ==
         SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED) &&
        (gate->gate_state ==
         (uint32_t)
             SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TERMINAL_CLOSED)) {
        is_prepared = true;
    } else {
        is_prepared = false;
    }
    return is_prepared && SafetyResultGateCandidate_IsValid(gate);
}

/*
 * 函数用途：把规范 RESULT_INVALIDATE 完成事实协调为 owner 与结果门的成组后继值。
 * 调用场景：host-only 端口取得失效动作完成事实后，由串行候选 owner 调用。
 * 关键约束：输入输出对象必须独立；失败清零独立输出且不发布任何产品状态。
 */
SafetyResultInvalidateCandidateResult SafetyResultInvalidateCandidate_Apply(
    const SafetyRuntimeOwnerCandidateContext *expected_owner_context,
    uint64_t expected_runtime_generation,
    const SafetyRuntimeOwnerCandidateState *current_owner,
    const SafetyRuntimeOwnerCandidateActionTicket *action_ticket,
    const SafetyRuntimeOwnerCandidateCompletionFact *completion_fact,
    const SafetyResultGateCandidateState *current_gate,
    SafetyResultInvalidateCandidateAdvance *out_advance)
{
    SafetyRuntimeOwnerCandidateContext context_copy;
    SafetyRuntimeOwnerCandidateState owner_copy;
    SafetyRuntimeOwnerCandidateActionTicket ticket_copy;
    SafetyRuntimeOwnerCandidateCompletionFact fact_copy;
    SafetyResultGateCandidateState gate_copy;
    SafetyResultGateCandidateContext gate_context;
    SafetyResultGateCandidateState normal_gate;
    SafetyResultGateCandidateState fault_gate;
    SafetyRuntimeEvent completion_event;
    SafetyResultInvalidateCandidateAdvance candidate;
    SafetyResultGateCandidateResult normal_close_result;
    SafetyResultGateCandidateResult fault_close_result;
    SafetyRuntimeOwnerCandidateCompletionResult completion_result;
    SafetyRuntimeOwnerCandidateResult owner_result;
    SafetyResultInvalidateCandidateResult result;

    if (SafetyResultInvalidateCandidate_ApplyObjectsOverlap(
            expected_owner_context,
            current_owner,
            action_ticket,
            completion_fact,
            current_gate,
            out_advance)) {
        return SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (out_advance == NULL) {
        return SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if ((expected_owner_context == NULL) || (current_owner == NULL) ||
        (action_ticket == NULL) || (completion_fact == NULL) ||
        (current_gate == NULL)) {
        (void)memset(out_advance, 0, sizeof(*out_advance));
        return SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memcpy(
        &context_copy,
        expected_owner_context,
        sizeof(context_copy));
    (void)memcpy(&owner_copy, current_owner, sizeof(owner_copy));
    (void)memcpy(&ticket_copy, action_ticket, sizeof(ticket_copy));
    (void)memcpy(&fact_copy, completion_fact, sizeof(fact_copy));
    (void)memcpy(&gate_copy, current_gate, sizeof(gate_copy));
    (void)memset(out_advance, 0, sizeof(*out_advance));

    if (!SafetyResultInvalidateCandidate_OwnerContextIsValid(
            &context_copy)) {
        return
            SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OWNER_CONTEXT_INVALID;
    }
    if (!SafetyResultInvalidateCandidate_ActionIsCanonical(&ticket_copy)) {
        return SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_ACTION_INVALID;
    }
    if (!SafetyResultGateCandidate_IsValid(&gate_copy)) {
        return SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_GATE_INVALID;
    }
    if (!SafetyResultInvalidateCandidate_GateStateIsAccepted(
            gate_copy.gate_state)) {
        return SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_GATE_STATE_INVALID;
    }
    if (!SafetyResultInvalidateCandidate_GateMatchesContext(
            &gate_copy,
            &context_copy)) {
        return SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_CONTEXT_MISMATCH;
    }

    gate_context.boot_incarnation_id = context_copy.boot_incarnation_id;
    gate_context.safety_session_epoch_id =
        context_copy.safety_session_epoch_id;
    gate_context.time_domain_id = context_copy.time_domain_id;
    gate_context.config_generation = context_copy.config_generation;
    gate_context.config_crc32c = context_copy.config_crc32c;
    (void)memset(&normal_gate, 0, sizeof(normal_gate));
    normal_close_result = SafetyResultGateCandidate_CloseForContext(
        &gate_copy,
        &gate_context,
        &normal_gate);
    (void)memset(&fault_gate, 0, sizeof(fault_gate));
    fault_close_result = SafetyResultGateCandidate_CloseFromTrip(
        &gate_copy,
        &fault_gate);

    (void)memset(&completion_event, 0, sizeof(completion_event));
    completion_result =
        SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
            &owner_copy,
            &ticket_copy,
            &fact_copy,
            &completion_event);
    if (completion_result !=
        SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK) {
        return SafetyResultInvalidateCandidate_MapCompletionResult(
            completion_result);
    }

    (void)memset(&candidate, 0, sizeof(candidate));
    owner_result = SafetyRuntimeOwnerCandidate_Tick(
        &context_copy,
        expected_runtime_generation,
        &owner_copy,
        &completion_event,
        &candidate.owner_advance);
    result = SafetyResultInvalidateCandidate_MapOwnerResult(owner_result);
    if (result == SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OK) {
        if (!SafetyResultInvalidateCandidate_NormalGateIsPrepared(
                normal_close_result,
                &normal_gate)) {
            return
                SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_GATE_CLOSE_REJECTED;
        }
        (void)memcpy(
            &candidate.next_gate,
            &normal_gate,
            sizeof(candidate.next_gate));
    } else if (
        result ==
        SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED) {
        if (!SafetyResultInvalidateCandidate_FaultGateIsPrepared(
                fault_close_result,
                &fault_gate)) {
            return
                SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_GATE_CLOSE_REJECTED;
        }
        (void)memcpy(
            &candidate.next_gate,
            &fault_gate,
            sizeof(candidate.next_gate));
    } else {
        return result;
    }

    (void)memcpy(out_advance, &candidate, sizeof(*out_advance));
    return result;
}
