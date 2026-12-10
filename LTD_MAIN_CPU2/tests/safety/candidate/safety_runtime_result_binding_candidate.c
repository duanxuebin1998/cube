/*
 * 模块职责：准备并复核 RESULT_PUBLISH 票据、同次输入、位置、上下文和值内容的 host-only 绑定。
 * 数据边界：只消费不可变值副本并发布完整候选对象，不访问硬件、普通测量或全局状态。
 * 权限边界：成功仍未签发端口能力、执行结果发布或提交结果门，产品准入保持关闭。
 */
#include "safety_runtime_result_binding_candidate.h"
#include "../../../Services/Safety/Internal/Core/safety_value_helpers_internal.h"

#include "Core/sensor_safe_crc32c.h"

#include <stddef.h>
#include <string.h>

/* SRB1 域、外层摘要、三个嵌套 CRC 对和完整上下文字段组成八十字节序列。 */
#define SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_CRC_BYTE_COUNT 80UL
#define SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_PREPARE_OBJECT_COUNT 7UL
#define SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_VALIDATE_OBJECT_COUNT 4UL
#define SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RETRY_OBJECT_COUNT 5UL

_Static_assert(sizeof(SafetyRuntimeResultBindingCandidate) ==
                   SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_STRUCT_SIZE,
               "runtime result binding layout changed");
_Static_assert(offsetof(SafetyRuntimeResultBindingCandidate,
                        schema_version) == 0UL,
               "runtime result binding schema offset changed");
_Static_assert(offsetof(SafetyRuntimeResultBindingCandidate, struct_size) ==
                   4UL,
               "runtime result binding size offset changed");
_Static_assert(offsetof(SafetyRuntimeResultBindingCandidate,
                        binding_crc32c) == 8UL,
               "runtime result binding CRC offset changed");
_Static_assert(offsetof(SafetyRuntimeResultBindingCandidate,
                        binding_crc32c_inverse) == 12UL,
               "runtime result binding inverse offset changed");
_Static_assert(offsetof(SafetyRuntimeResultBindingCandidate,
                        prepared_owner_state_crc32c) == 16UL,
               "runtime result binding owner CRC offset changed");
_Static_assert(offsetof(SafetyRuntimeResultBindingCandidate,
                        prepared_owner_state_crc32c_inverse) == 20UL,
               "runtime result binding owner inverse offset changed");
_Static_assert(offsetof(SafetyRuntimeResultBindingCandidate,
                        action_ticket) == 24UL,
               "runtime result binding ticket offset changed");
_Static_assert(offsetof(SafetyRuntimeResultBindingCandidate,
                        result_content) == 136UL,
               "runtime result binding content offset changed");
_Static_assert(offsetof(SafetyRuntimeResultBindingCandidate,
                        position_value) == 400UL,
               "runtime result binding position offset changed");
_Static_assert(offsetof(SafetyRuntimeResultBindingCandidate,
                        input_context) == 480UL,
               "runtime result binding input context offset changed");

/* 判断两个固定大小对象是否包含共同字节，不读取任一对象内容。 */
static bool SafetyRuntimeResultBindingCandidate_ObjectsOverlap(
    const unsigned char *left_object,
    size_t left_size,
    const unsigned char *right_object,
    size_t right_size)
{
    size_t index;
    bool overlaps = false;

    for (index = 0U; index < left_size; index++) {
        if (&left_object[index] == right_object) {
            overlaps = true;
        }
    }
    for (index = 0U; index < right_size; index++) {
        if (&right_object[index] == left_object) {
            overlaps = true;
        }
    }

    return overlaps;
}

/* 对固定对象集合执行全部无序对检查；空指针留给公开入口分类。 */
static bool SafetyRuntimeResultBindingCandidate_ObjectSetOverlaps(
    const unsigned char *const *objects,
    const size_t *sizes,
    size_t object_count)
{
    size_t left_index;
    size_t right_index;
    bool overlaps = false;

    for (left_index = 0U; left_index < object_count; left_index++) {
        for (right_index = left_index + 1U;
             right_index < object_count;
             right_index++) {
            if ((objects[left_index] != NULL) &&
                (objects[right_index] != NULL) &&
                SafetyRuntimeResultBindingCandidate_ObjectsOverlap(
                    objects[left_index],
                    sizes[left_index],
                    objects[right_index],
                    sizes[right_index])) {
                overlaps = true;
            }
        }
    }

    return overlaps;
}

/* 先于任一内容访问检查 Prepare 的七个对象和二十一个无序对。 */
static bool SafetyRuntimeResultBindingCandidate_PrepareObjectsOverlap(
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetyRuntimeOwnerCandidateActionTicket *action_ticket,
    const SafetyInputSnapshot *source_input,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    const SafetyPositionCoordinateCandidateValue *position_value,
    const SafetyRuntimeResultBindingCandidate *out_binding)
{
    const unsigned char *objects
        [SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_PREPARE_OBJECT_COUNT] = {
            (const unsigned char *)current_state,
            (const unsigned char *)action_ticket,
            (const unsigned char *)source_input,
            (const unsigned char *)input_context,
            (const unsigned char *)position_contract,
            (const unsigned char *)position_value,
            (const unsigned char *)out_binding};
    const size_t sizes
        [SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_PREPARE_OBJECT_COUNT] = {
            sizeof(*current_state),
            sizeof(*action_ticket),
            sizeof(*source_input),
            sizeof(*input_context),
            sizeof(*position_contract),
            sizeof(*position_value),
            sizeof(*out_binding)};

    return SafetyRuntimeResultBindingCandidate_ObjectSetOverlaps(
        objects,
        sizes,
        SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_PREPARE_OBJECT_COUNT);
}

/* 先于任一内容访问检查复核入口的四个对象和六个无序对。 */
static bool SafetyRuntimeResultBindingCandidate_ValidateObjectsOverlap(
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    const SafetyRuntimeResultBindingCandidate *binding)
{
    const unsigned char *objects
        [SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_VALIDATE_OBJECT_COUNT] = {
            (const unsigned char *)current_state,
            (const unsigned char *)input_context,
            (const unsigned char *)position_contract,
            (const unsigned char *)binding};
    const size_t sizes
        [SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_VALIDATE_OBJECT_COUNT] = {
            sizeof(*current_state),
            sizeof(*input_context),
            sizeof(*position_contract),
            sizeof(*binding)};

    return SafetyRuntimeResultBindingCandidate_ObjectSetOverlaps(
        objects,
        sizes,
        SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_VALIDATE_OBJECT_COUNT);
}

/* 先于任一内容访问检查重试推进的五个对象和十个无序对。 */
static bool SafetyRuntimeResultBindingCandidate_RetryObjectsOverlap(
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    const SafetyRuntimeResultBindingCandidate *binding,
    const SafetyRuntimeResultBindingCandidate *out_binding)
{
    const unsigned char *objects
        [SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RETRY_OBJECT_COUNT] = {
            (const unsigned char *)current_state,
            (const unsigned char *)input_context,
            (const unsigned char *)position_contract,
            (const unsigned char *)binding,
            (const unsigned char *)out_binding};
    const size_t sizes
        [SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RETRY_OBJECT_COUNT] = {
            sizeof(*current_state),
            sizeof(*input_context),
            sizeof(*position_contract),
            sizeof(*binding),
            sizeof(*out_binding)};

    return SafetyRuntimeResultBindingCandidate_ObjectSetOverlaps(
        objects,
        sizes,
        SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RETRY_OBJECT_COUNT);
}

/* 只绑定外层摘要、三个嵌套封印和上下文字段，不计算结构填充字节。 */
static uint32_t SafetyRuntimeResultBindingCandidate_CalculateCrc(
    const SafetyRuntimeResultBindingCandidate *binding)
{
    uint8_t bytes
        [SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_CRC_BYTE_COUNT] = {0};
    size_t offset = 0U;

    bytes[offset] = (uint8_t)'S';
    offset++;
    bytes[offset] = (uint8_t)'R';
    offset++;
    bytes[offset] = (uint8_t)'B';
    offset++;
    bytes[offset] = (uint8_t)'1';
    offset++;
    SafetyValue_AppendU32Le(
        bytes, &offset, binding->schema_version);
    SafetyValue_AppendU32Le(
        bytes, &offset, binding->struct_size);
    SafetyValue_AppendU32Le(
        bytes, &offset, binding->prepared_owner_state_crc32c);
    SafetyValue_AppendU32Le(
        bytes, &offset, binding->prepared_owner_state_crc32c_inverse);
    SafetyValue_AppendU32Le(
        bytes, &offset, binding->action_ticket.ticket_crc32c);
    SafetyValue_AppendU32Le(
        bytes, &offset, binding->action_ticket.ticket_crc32c_inverse);
    SafetyValue_AppendU32Le(
        bytes, &offset, binding->result_content.content_crc32c);
    SafetyValue_AppendU32Le(
        bytes, &offset, binding->result_content.content_crc32c_inverse);
    SafetyValue_AppendU32Le(
        bytes, &offset, binding->position_value.value_crc32c);
    SafetyValue_AppendU32Le(
        bytes, &offset, binding->position_value.value_crc32c_inverse);
    SafetyValue_AppendU64Le(
        bytes, &offset, binding->input_context.boot_incarnation_id);
    SafetyValue_AppendU64Le(
        bytes, &offset, binding->input_context.safety_session_epoch_id);
    SafetyValue_AppendU32Le(
        bytes, &offset, binding->input_context.time_domain_id);
    SafetyValue_AppendU32Le(
        bytes, &offset, binding->input_context.config_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, binding->input_context.config_crc32c);
    SafetyValue_AppendU64Le(
        bytes, &offset, binding->input_context.consume_deadline_ms);

    if (offset != sizeof(bytes)) {
        return 0U;
    }
    return SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
}

/* 更新外层 CRC 及其反码。 */
static void SafetyRuntimeResultBindingCandidate_Seal(
    SafetyRuntimeResultBindingCandidate *binding)
{
    binding->binding_crc32c =
        SafetyRuntimeResultBindingCandidate_CalculateCrc(binding);
    binding->binding_crc32c_inverse = ~binding->binding_crc32c;
}

/* 把 owner 验票结果映射为结果绑定边界的失败分类。 */
static SafetyRuntimeResultBindingCandidateResult
SafetyRuntimeResultBindingCandidate_MapTicketResult(
    SafetyRuntimeOwnerCandidateCompletionResult ticket_result)
{
    SafetyRuntimeResultBindingCandidateResult result;

    switch (ticket_result) {
        case SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK:
            result =
                SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PREPARED_OK;
            break;

        case SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_STATE_INVALID:
            result =
                SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_OWNER_STATE_INVALID;
            break;

        case SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_TICKET_INVALID:
            result =
                SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_ACTION_TICKET_INVALID;
            break;

        case SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_TICKET_MISMATCH:
            result =
                SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_ACTION_TICKET_MISMATCH;
            break;

        case SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_RETRY_GENERATION_EXHAUSTED:
            result =
                SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_RETRY_GENERATION_EXHAUSTED;
            break;

        case SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_INVALID_ARGUMENT:
        case SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_FACT_INVALID:
        default:
            result =
                SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_BINDING_INVALID;
            break;
    }

    return result;
}

/* RESULT_PUBLISH 未使用字段必须保持 owner 生成动作的规范零值。 */
static bool SafetyRuntimeResultBindingCandidate_TicketPayloadIsCanonical(
    const SafetyRuntimeOwnerCandidateActionTicket *ticket)
{
    return (ticket->action_type ==
            (uint32_t)SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) &&
           (ticket->direction ==
            (uint32_t)SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) &&
           (ticket->speed_x100 == 0U) &&
           (ticket->fault_reason ==
            (uint32_t)SAFETY_RUNTIME_FAULT_NONE) &&
           (ticket->external_fault_code == 0U);
}

/* 票据身份必须直接匹配最终结果内容的同一份复合输入，不能只依赖外部上下文传递。 */
static bool SafetyRuntimeResultBindingCandidate_TicketContextMatchesInput(
    const SafetyRuntimeOwnerCandidateActionTicket *ticket,
    const SafetyInputSnapshot *input)
{
    return (ticket->boot_incarnation_id == input->boot_incarnation_id) &&
           (ticket->safety_session_epoch_id ==
            input->safety_session_epoch_id) &&
           (ticket->time_domain_id == input->time_domain_id) &&
           (ticket->config_generation == input->config_generation) &&
           (ticket->config_crc32c == input->config_crc32c);
}

/* 消费上下文按逻辑字段比较，不依赖编译器可能插入的填充字节。 */
static bool SafetyRuntimeResultBindingCandidate_InputContextsEqual(
    const SafetyFixedFrequencyInputProjectionContext *left_context,
    const SafetyFixedFrequencyInputProjectionContext *right_context)
{
    return (left_context->boot_incarnation_id ==
            right_context->boot_incarnation_id) &&
           (left_context->safety_session_epoch_id ==
            right_context->safety_session_epoch_id) &&
           (left_context->time_domain_id == right_context->time_domain_id) &&
           (left_context->config_generation ==
            right_context->config_generation) &&
           (left_context->config_crc32c == right_context->config_crc32c) &&
           (left_context->consume_deadline_ms ==
            right_context->consume_deadline_ms);
}

/* 结果票据必须绑定入口实际消费的完整输入、位置值和半开期限。 */
static bool SafetyRuntimeResultBindingCandidate_TicketEvidenceMatches(
    const SafetyRuntimeOwnerCandidateActionTicket *ticket,
    const SafetyInputSnapshot *input,
    const SafetyPositionCoordinateCandidateValue *position_value,
    const SafetyFixedFrequencyInputProjectionContext *input_context)
{
    return (ticket->source_input_crc32c == input->content_crc32c) &&
           (ticket->position_value_crc32c ==
            position_value->value_crc32c) &&
           (ticket->input_consume_deadline_ms ==
            input_context->consume_deadline_ms);
}

/* 使用当前 owner 时刻重投影嵌套内容并复核全部发布载荷关系。 */
static bool SafetyRuntimeResultBindingCandidate_CopiesAreValid(
    const SafetyRuntimeOwnerCandidateState *state,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    uint32_t expected_position_unit_contract_id,
    const SafetyRuntimeResultBindingCandidate *binding)
{
    SafetyRuntimeSample projected_sample;
    SafetyRuntimeOwnerCandidateCompletionResult ticket_result;

    if ((binding->schema_version !=
         SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_SCHEMA_VERSION) ||
        (binding->struct_size !=
         SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_STRUCT_SIZE) ||
        (binding->binding_crc32c_inverse != (~binding->binding_crc32c)) ||
        (binding->prepared_owner_state_crc32c_inverse !=
         (~binding->prepared_owner_state_crc32c)) ||
        (binding->prepared_owner_state_crc32c !=
         state->binding.state_crc32c) ||
        (binding->prepared_owner_state_crc32c_inverse !=
         state->binding.state_crc32c_inverse) ||
        (!SafetyRuntimeResultBindingCandidate_InputContextsEqual(
            input_context, &binding->input_context)) ||
        (!SafetyResultContent_IsValid(&binding->result_content)) ||
        (!SafetyRuntimeResultBindingCandidate_TicketPayloadIsCanonical(
            &binding->action_ticket)) ||
        (!SafetyRuntimeResultBindingCandidate_TicketContextMatchesInput(
            &binding->action_ticket,
            &binding->result_content.source_input)) ||
        (!SafetyRuntimeResultBindingCandidate_TicketEvidenceMatches(
            &binding->action_ticket,
            &binding->result_content.source_input,
            &binding->position_value,
            &binding->input_context))) {
        return false;
    }

    ticket_result = SafetyRuntimeOwnerCandidate_ValidatePendingActionTicket(
        state, &binding->action_ticket);
    if (ticket_result !=
        SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK) {
        return false;
    }
    if ((state->runtime.fixed_frequency_state.result_valid == 0U) ||
        (state->runtime.fixed_frequency_state.last_sample_counter !=
         binding->action_ticket.sample_counter) ||
        (state->runtime.last_observed_sample_counter !=
         binding->action_ticket.sample_counter) ||
        (binding->result_content.source_input.motion_direction !=
         (uint32_t)SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) ||
        (binding->result_content.source_input.motion_speed_x100 != 0U)) {
        return false;
    }

    if (SafetyRuntimeProjectionCandidate_BuildSampleForContext(
            &binding->result_content.source_input,
            &binding->input_context,
            position_contract,
            &binding->position_value,
            expected_position_unit_contract_id,
            state->runtime.last_now_ms,
            &projected_sample) !=
        SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_OK) {
        return false;
    }
    if ((projected_sample.frequency_hz_x1000 !=
         binding->action_ticket.frequency_hz_x1000) ||
        (projected_sample.sample_counter !=
         binding->action_ticket.sample_counter) ||
        (projected_sample.position_01mm !=
         binding->action_ticket.position_01mm)) {
        return false;
    }

    return binding->binding_crc32c ==
           SafetyRuntimeResultBindingCandidate_CalculateCrc(binding);
}

/* 准备一份只允许立即交给结果端口候选消费的完整值绑定。 */
SafetyRuntimeResultBindingCandidateResult
SafetyRuntimeResultBindingCandidate_Prepare(
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetyRuntimeOwnerCandidateActionTicket *action_ticket,
    const SafetyInputSnapshot *source_input,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    const SafetyPositionCoordinateCandidateValue *position_value,
    uint32_t expected_position_unit_contract_id,
    uint32_t closed_gate_epoch,
    SafetyRuntimeResultBindingCandidate *out_binding)
{
    SafetyRuntimeOwnerCandidateState state_copy;
    SafetyRuntimeOwnerCandidateActionTicket ticket_copy;
    SafetyInputSnapshot input_copy;
    SafetyFixedFrequencyInputProjectionContext context_copy;
    SafetyPositionCoordinateCandidate contract_copy;
    SafetyPositionCoordinateCandidateValue position_copy;
    SafetyRuntimeResultBindingCandidate candidate;
    SafetyRuntimeSample projected_sample;
    SafetyRuntimeOwnerCandidateCompletionResult ticket_result;
    SafetyRuntimeResultBindingCandidateResult mapped_result;

    if (SafetyRuntimeResultBindingCandidate_PrepareObjectsOverlap(
            current_state,
            action_ticket,
            source_input,
            input_context,
            position_contract,
            position_value,
            out_binding)) {
        return SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (out_binding == NULL) {
        return SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if ((current_state == NULL) || (action_ticket == NULL) ||
        (source_input == NULL) || (input_context == NULL) ||
        (position_contract == NULL) || (position_value == NULL)) {
        (void)memset(out_binding, 0, sizeof(*out_binding));
        return SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memcpy(&state_copy, current_state, sizeof(state_copy));
    (void)memcpy(&ticket_copy, action_ticket, sizeof(ticket_copy));
    (void)memcpy(&input_copy, source_input, sizeof(input_copy));
    (void)memcpy(&context_copy, input_context, sizeof(context_copy));
    (void)memcpy(&contract_copy, position_contract, sizeof(contract_copy));
    (void)memcpy(&position_copy, position_value, sizeof(position_copy));
    (void)memset(out_binding, 0, sizeof(*out_binding));

    ticket_result = SafetyRuntimeOwnerCandidate_ValidatePendingActionTicket(
        &state_copy, &ticket_copy);
    mapped_result =
        SafetyRuntimeResultBindingCandidate_MapTicketResult(ticket_result);
    if (mapped_result !=
        SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PREPARED_OK) {
        return mapped_result;
    }
    if (ticket_copy.action_type !=
        (uint32_t)SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) {
        return SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_ACTION_TYPE_INVALID;
    }
    if (!SafetyRuntimeResultBindingCandidate_TicketPayloadIsCanonical(
            &ticket_copy)) {
        return SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PAYLOAD_MISMATCH;
    }
    if (!SafetyRuntimeResultBindingCandidate_TicketContextMatchesInput(
            &ticket_copy, &input_copy)) {
        return SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PAYLOAD_MISMATCH;
    }
    if (!SafetyRuntimeResultBindingCandidate_TicketEvidenceMatches(
            &ticket_copy,
            &input_copy,
            &position_copy,
            &context_copy)) {
        return SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PAYLOAD_MISMATCH;
    }
    if ((state_copy.runtime.fixed_frequency_state.result_valid == 0U) ||
        (state_copy.runtime.fixed_frequency_state.last_sample_counter !=
         ticket_copy.sample_counter) ||
        (state_copy.runtime.last_observed_sample_counter !=
         ticket_copy.sample_counter) ||
        (input_copy.motion_direction !=
         (uint32_t)SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) ||
        (input_copy.motion_speed_x100 != 0U)) {
        return SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_INPUT_INVALID;
    }
    if (SafetyRuntimeProjectionCandidate_BuildSampleForContext(
            &input_copy,
            &context_copy,
            &contract_copy,
            &position_copy,
            expected_position_unit_contract_id,
            state_copy.runtime.last_now_ms,
            &projected_sample) !=
        SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_OK) {
        return SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_INPUT_INVALID;
    }
    if ((projected_sample.frequency_hz_x1000 !=
         ticket_copy.frequency_hz_x1000) ||
        (projected_sample.sample_counter != ticket_copy.sample_counter) ||
        (projected_sample.position_01mm != ticket_copy.position_01mm)) {
        return SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PAYLOAD_MISMATCH;
    }

    (void)memset(&candidate, 0, sizeof(candidate));
    candidate.schema_version =
        SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_SCHEMA_VERSION;
    candidate.struct_size =
        SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_STRUCT_SIZE;
    candidate.prepared_owner_state_crc32c =
        state_copy.binding.state_crc32c;
    candidate.prepared_owner_state_crc32c_inverse =
        state_copy.binding.state_crc32c_inverse;
    (void)memcpy(
        &candidate.action_ticket, &ticket_copy, sizeof(candidate.action_ticket));
    (void)memcpy(
        &candidate.position_value,
        &position_copy,
        sizeof(candidate.position_value));
    (void)memcpy(
        &candidate.input_context,
        &context_copy,
        sizeof(candidate.input_context));
    if (SafetyResultContent_Build(
            &input_copy, closed_gate_epoch, &candidate.result_content) !=
        SAFETY_RESULT_CONTENT_RESULT_OK) {
        return SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_CONTENT_INVALID;
    }
    SafetyRuntimeResultBindingCandidate_Seal(&candidate);
    if (!SafetyRuntimeResultBindingCandidate_CopiesAreValid(
            &state_copy,
            &context_copy,
            &contract_copy,
            expected_position_unit_contract_id,
            &candidate)) {
        return SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_BINDING_INVALID;
    }

    (void)memcpy(out_binding, &candidate, sizeof(*out_binding));
    return SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PREPARED_OK;
}

/* 只推进嵌套动作票据重试代次，并同步重封完整结果绑定。 */
SafetyRuntimeResultBindingCandidateResult
SafetyRuntimeResultBindingCandidate_AdvanceRetryGeneration(
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    uint32_t expected_position_unit_contract_id,
    const SafetyRuntimeResultBindingCandidate *binding,
    SafetyRuntimeResultBindingCandidate *out_binding)
{
    SafetyRuntimeOwnerCandidateState state_copy;
    SafetyFixedFrequencyInputProjectionContext context_copy;
    SafetyPositionCoordinateCandidate contract_copy;
    SafetyRuntimeResultBindingCandidate binding_copy;
    SafetyRuntimeResultBindingCandidate candidate;
    SafetyRuntimeOwnerCandidateActionTicket next_ticket;
    SafetyRuntimeOwnerCandidateCompletionResult ticket_result;
    SafetyRuntimeResultBindingCandidateResult mapped_result;

    if (SafetyRuntimeResultBindingCandidate_RetryObjectsOverlap(
            current_state,
            input_context,
            position_contract,
            binding,
            out_binding)) {
        return SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (out_binding == NULL) {
        return SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if ((current_state == NULL) || (input_context == NULL) ||
        (position_contract == NULL) || (binding == NULL)) {
        (void)memset(out_binding, 0, sizeof(*out_binding));
        return SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memcpy(&state_copy, current_state, sizeof(state_copy));
    (void)memcpy(&context_copy, input_context, sizeof(context_copy));
    (void)memcpy(&contract_copy, position_contract, sizeof(contract_copy));
    (void)memcpy(&binding_copy, binding, sizeof(binding_copy));
    (void)memset(out_binding, 0, sizeof(*out_binding));
    if (!SafetyRuntimeResultBindingCandidate_CopiesAreValid(
            &state_copy,
            &context_copy,
            &contract_copy,
            expected_position_unit_contract_id,
            &binding_copy)) {
        return SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_BINDING_INVALID;
    }

    ticket_result =
        SafetyRuntimeOwnerCandidate_AdvanceActionTicketRetryGeneration(
            &state_copy,
            &binding_copy.action_ticket,
            &next_ticket);
    mapped_result =
        SafetyRuntimeResultBindingCandidate_MapTicketResult(ticket_result);
    if (mapped_result !=
        SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PREPARED_OK) {
        return mapped_result;
    }

    candidate = binding_copy;
    candidate.action_ticket = next_ticket;
    SafetyRuntimeResultBindingCandidate_Seal(&candidate);
    if (!SafetyRuntimeResultBindingCandidate_CopiesAreValid(
            &state_copy,
            &context_copy,
            &contract_copy,
            expected_position_unit_contract_id,
            &candidate)) {
        return SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_BINDING_INVALID;
    }

    (void)memcpy(out_binding, &candidate, sizeof(*out_binding));
    return SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PREPARED_OK;
}

/* 复核准备值仍处于同一 owner 状态，并再次执行无副作用输入投影。 */
bool SafetyRuntimeResultBindingCandidate_IsValidForOwner(
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    uint32_t expected_position_unit_contract_id,
    const SafetyRuntimeResultBindingCandidate *binding)
{
    SafetyRuntimeOwnerCandidateState state_copy;
    SafetyFixedFrequencyInputProjectionContext context_copy;
    SafetyPositionCoordinateCandidate contract_copy;
    SafetyRuntimeResultBindingCandidate binding_copy;

    if ((current_state == NULL) || (input_context == NULL) ||
        (position_contract == NULL) || (binding == NULL) ||
        SafetyRuntimeResultBindingCandidate_ValidateObjectsOverlap(
            current_state, input_context, position_contract, binding)) {
        return false;
    }

    (void)memcpy(&state_copy, current_state, sizeof(state_copy));
    (void)memcpy(&context_copy, input_context, sizeof(context_copy));
    (void)memcpy(&contract_copy, position_contract, sizeof(contract_copy));
    (void)memcpy(&binding_copy, binding, sizeof(binding_copy));
    return SafetyRuntimeResultBindingCandidate_CopiesAreValid(
        &state_copy,
        &context_copy,
        &contract_copy,
        expected_position_unit_contract_id,
        &binding_copy);
}
