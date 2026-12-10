/*
 * 模块职责：实现主机候选验证使用的运行核单一所有者和代际绑定。
 * 数据边界：全部输入先复制到局部对象，完整推进成功后才一次性发布输出。
 * 权限边界：上下文和期望代际均由调用方提供，本模块不实现不可回滚 authority。
 */
#include "safety_runtime_owner_candidate.h"
#include "../../../Services/Safety/Internal/Core/safety_value_helpers_internal.h"

#include "Core/sensor_safe_crc32c.h"

#include <stddef.h>
#include <string.h>

/* SRO1 域和除 CRC/反码外的全部外层绑定字段固定编码为六十字节。 */
#define SAFETY_RUNTIME_OWNER_CANDIDATE_CRC_BYTE_COUNT 60UL

/* SRA2 域和除 CRC/反码外的全部动作票据字段固定编码为一百零四字节。 */
#define SAFETY_RUNTIME_OWNER_CANDIDATE_ACTION_TICKET_CRC_BYTE_COUNT 104UL

/* SRI1 域和全部运行态逻辑字段固定编码为二百四十字节。 */
#define SAFETY_RUNTIME_OWNER_CANDIDATE_RUNTIME_CRC_BYTE_COUNT 240UL

_Static_assert(sizeof(SafetyRuntimeOwnerCandidateContext) ==
                   SAFETY_RUNTIME_OWNER_CANDIDATE_CONTEXT_SIZE,
               "runtime owner context layout changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateContext,
                        boot_incarnation_id) == 0UL,
               "runtime owner context boot offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateContext,
                        safety_session_epoch_id) == 8UL,
               "runtime owner context session offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateContext,
                        time_domain_id) == 16UL,
               "runtime owner context time domain offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateContext,
                        config_generation) == 20UL,
               "runtime owner context config generation offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateContext,
                        config_crc32c) == 24UL,
               "runtime owner context config CRC offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateContext,
                        reserved_zero) == 28UL,
               "runtime owner context reserved offset changed");

_Static_assert(sizeof(SafetyRuntimeOwnerCandidateBinding) ==
                   SAFETY_RUNTIME_OWNER_CANDIDATE_BINDING_SIZE,
               "runtime owner binding layout changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateBinding,
                        schema_version) == 0UL,
               "runtime owner binding schema offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateBinding,
                        struct_size) == 4UL,
               "runtime owner binding size offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateBinding,
                        state_crc32c) == 8UL,
               "runtime owner binding CRC offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateBinding,
                        state_crc32c_inverse) == 12UL,
               "runtime owner binding inverse offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateBinding,
                        boot_incarnation_id) == 16UL,
               "runtime owner binding boot offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateBinding,
                        safety_session_epoch_id) == 24UL,
               "runtime owner binding session offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateBinding,
                        runtime_generation) == 32UL,
               "runtime owner binding runtime generation offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateBinding,
                        time_domain_id) == 40UL,
               "runtime owner binding time domain offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateBinding,
                        config_generation) == 44UL,
               "runtime owner binding config generation offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateBinding,
                        config_crc32c) == 48UL,
               "runtime owner binding config CRC offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateBinding,
                        captured_runtime_state_crc32c) == 52UL,
               "runtime owner binding runtime CRC offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateBinding,
                        captured_frozen_config_crc32c) == 56UL,
               "runtime owner binding config capture offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateBinding,
                        captured_runtime_logical_crc32c) == 60UL,
               "runtime owner binding logical CRC offset changed");

_Static_assert(offsetof(SafetyRuntimeOwnerCandidateState, runtime) == 0UL,
               "runtime owner nested runtime offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateState, binding) ==
                   sizeof(SafetyRuntime),
               "runtime owner binding placement changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateAdvance, next_state) == 0UL,
               "runtime owner next state offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateAdvance, action) ==
                   sizeof(SafetyRuntimeOwnerCandidateState),
               "runtime owner action placement changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateAdvance, observation) >=
                   (offsetof(SafetyRuntimeOwnerCandidateAdvance, action) +
                    sizeof(SafetyRuntimeAction)),
               "runtime owner observation overlaps action");
_Static_assert((offsetof(SafetyRuntimeOwnerCandidateAdvance, observation) -
                (offsetof(SafetyRuntimeOwnerCandidateAdvance, action) +
                 sizeof(SafetyRuntimeAction))) < 8UL,
               "runtime owner observation padding changed");
_Static_assert(
    sizeof(SafetyRuntimeOwnerCandidateActionTicket) ==
        SAFETY_RUNTIME_OWNER_CANDIDATE_ACTION_TICKET_SIZE,
    "runtime owner action ticket layout changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateActionTicket,
                        schema_version) == 0UL,
               "runtime owner action ticket schema offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateActionTicket,
                        struct_size) == 4UL,
               "runtime owner action ticket size offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateActionTicket,
                        ticket_crc32c) == 8UL,
               "runtime owner action ticket CRC offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateActionTicket,
                        ticket_crc32c_inverse) == 12UL,
               "runtime owner action ticket inverse offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateActionTicket,
                        boot_incarnation_id) == 16UL,
               "runtime owner action ticket boot offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateActionTicket,
                        safety_session_epoch_id) == 24UL,
               "runtime owner action ticket session offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateActionTicket,
                        runtime_generation) == 32UL,
               "runtime owner action ticket generation offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateActionTicket,
                        time_domain_id) == 40UL,
               "runtime owner action ticket time domain offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateActionTicket,
                        config_generation) == 44UL,
               "runtime owner action ticket config generation offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateActionTicket,
                        config_crc32c) == 48UL,
               "runtime owner action ticket config CRC offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateActionTicket,
                        action_type) == 52UL,
               "runtime owner action ticket type offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateActionTicket,
                        action_id) == 56UL,
               "runtime owner action ticket id offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateActionTicket,
                        direction) == 60UL,
               "runtime owner action ticket direction offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateActionTicket,
                        speed_x100) == 64UL,
               "runtime owner action ticket speed offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateActionTicket,
                        frequency_hz_x1000) == 68UL,
               "runtime owner action ticket frequency offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateActionTicket,
                        sample_counter) == 72UL,
               "runtime owner action ticket sample offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateActionTicket,
                        position_01mm) == 76UL,
               "runtime owner action ticket position offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateActionTicket,
                        fault_reason) == 80UL,
               "runtime owner action ticket fault offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateActionTicket,
                        external_fault_code) == 84UL,
               "runtime owner action ticket external fault offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateActionTicket,
                        source_input_crc32c) == 88UL,
               "runtime owner action ticket input CRC offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateActionTicket,
                        position_value_crc32c) == 92UL,
               "runtime owner action ticket position CRC offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateActionTicket,
                        retry_generation) == 96UL,
               "runtime owner action ticket retry offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateActionTicket,
                        input_consume_deadline_ms) == 104UL,
               "runtime owner action ticket deadline offset changed");
_Static_assert(
    sizeof(SafetyRuntimeOwnerCandidateCompletionFact) ==
        SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_FACT_SIZE,
    "runtime owner completion fact layout changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateCompletionFact,
                        completed_at_ms) == 0UL,
               "runtime owner completion time offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateCompletionFact,
                        motion_action_applied_at_ms) == 8UL,
               "runtime owner applied time offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateCompletionFact,
                        motion_fact_captured_at_ms) == 16UL,
               "runtime owner motion fact time offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateCompletionFact,
                        port_status) == 24UL,
               "runtime owner port status offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateCompletionFact,
                        confirmed_motion_direction) == 28UL,
               "runtime owner confirmed direction offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateCompletionFact,
                        confirmed_motion_speed_x100) == 32UL,
               "runtime owner confirmed speed offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateCompletionFact,
                        motion_action_applied_valid) == 36UL,
               "runtime owner applied valid offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateCompletionFact,
                        motion_fact_valid) == 40UL,
               "runtime owner fact valid offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateCompletionFact,
                        retry_generation) == 44UL,
               "runtime owner completion retry offset changed");
_Static_assert(offsetof(SafetyRuntimeOwnerCandidateAdvance, action_ticket) >=
                   (offsetof(SafetyRuntimeOwnerCandidateAdvance, observation) +
                    sizeof(SafetyRuntimeTickObservation)),
               "runtime owner action ticket overlaps observation");
_Static_assert((offsetof(SafetyRuntimeOwnerCandidateAdvance, action_ticket) -
                 (offsetof(SafetyRuntimeOwnerCandidateAdvance, observation) +
                  sizeof(SafetyRuntimeTickObservation))) < 8UL,
               "runtime owner action ticket padding changed");
_Static_assert(SAFETY_RUNTIME_OWNER_CANDIDATE_CRC_BYTE_COUNT ==
                   (4UL + 8UL + 16UL + 32UL),
               "runtime owner CRC sequence size changed");
_Static_assert(
    SAFETY_RUNTIME_OWNER_CANDIDATE_ACTION_TICKET_CRC_BYTE_COUNT ==
        (4UL + 8UL + 24UL + 60UL + 8UL),
    "runtime owner action ticket CRC sequence size changed");
_Static_assert(
    SAFETY_RUNTIME_OWNER_CANDIDATE_RUNTIME_CRC_BYTE_COUNT ==
        (4UL + ((13UL + 4UL + 6UL + 10UL + 8UL) * 4UL) +
         (9UL * 8UL)),
    "runtime owner logical CRC sequence size changed");

/* Init 的输入和输出必须完全独立。 */
static uint8_t SafetyRuntimeOwnerCandidate_InitObjectsOverlap(
    const SafetyRuntimeOwnerCandidateContext *context,
    const SafetyRuntimeOwnerCandidateState *out_state)
{
    return SafetyValue_NonNullObjectsOverlap(
        (const unsigned char *)context,
        sizeof(*context),
        (const unsigned char *)out_state,
        sizeof(*out_state));
}

/* Tick 的四个对象必须两两独立，防止清零输出破坏尚未复制的输入。 */
static uint8_t SafetyRuntimeOwnerCandidate_TickObjectsOverlap(
    const SafetyRuntimeOwnerCandidateContext *expected_context,
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetyRuntimeEvent *event,
    const SafetyRuntimeOwnerCandidateAdvance *out_advance)
{
    uint8_t overlaps = 0U;

    overlaps = (uint8_t)(overlaps | SafetyValue_NonNullObjectsOverlap(
        (const unsigned char *)expected_context,
        sizeof(*expected_context),
        (const unsigned char *)current_state,
        sizeof(*current_state)));
    overlaps = (uint8_t)(overlaps | SafetyValue_NonNullObjectsOverlap(
        (const unsigned char *)expected_context,
        sizeof(*expected_context),
        (const unsigned char *)event,
        sizeof(*event)));
    overlaps = (uint8_t)(overlaps | SafetyValue_NonNullObjectsOverlap(
        (const unsigned char *)expected_context,
        sizeof(*expected_context),
        (const unsigned char *)out_advance,
        sizeof(*out_advance)));
    overlaps = (uint8_t)(overlaps | SafetyValue_NonNullObjectsOverlap(
        (const unsigned char *)current_state,
        sizeof(*current_state),
        (const unsigned char *)event,
        sizeof(*event)));
    overlaps = (uint8_t)(overlaps | SafetyValue_NonNullObjectsOverlap(
        (const unsigned char *)current_state,
        sizeof(*current_state),
        (const unsigned char *)out_advance,
        sizeof(*out_advance)));
    overlaps = (uint8_t)(overlaps | SafetyValue_NonNullObjectsOverlap(
        (const unsigned char *)event,
        sizeof(*event),
        (const unsigned char *)out_advance,
        sizeof(*out_advance)));

    return overlaps;
}

/* 完成事件构造的四个对象必须两两独立。 */
static uint8_t SafetyRuntimeOwnerCandidate_CompletionObjectsOverlap(
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetyRuntimeOwnerCandidateActionTicket *action_ticket,
    const SafetyRuntimeOwnerCandidateCompletionFact *completion_fact,
    const SafetyRuntimeEvent *out_event)
{
    const unsigned char *objects[4] = {
        (const unsigned char *)current_state,
        (const unsigned char *)action_ticket,
        (const unsigned char *)completion_fact,
        (const unsigned char *)out_event};
    const size_t sizes[4] = {
        sizeof(*current_state),
        sizeof(*action_ticket),
        sizeof(*completion_fact),
        sizeof(*out_event)};
    size_t first_index;
    size_t second_index;
    uint8_t overlaps = 0U;

    for (first_index = 0U; first_index < 4U; first_index++) {
        for (second_index = first_index + 1U;
             second_index < 4U;
             second_index++) {
            overlaps = (uint8_t)(overlaps | SafetyValue_NonNullObjectsOverlap(
                objects[first_index],
                sizes[first_index],
                objects[second_index],
                sizes[second_index]));
        }
    }

    return overlaps;
}

/* 结果证据绑定的三个对象必须两两独立。 */
static uint8_t SafetyRuntimeOwnerCandidate_ResultEvidenceObjectsOverlap(
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetyRuntimeOwnerCandidateActionTicket *action_ticket,
    const SafetyRuntimeOwnerCandidateActionTicket *out_action_ticket)
{
    uint8_t overlaps = 0U;

    overlaps = (uint8_t)(overlaps | SafetyValue_NonNullObjectsOverlap(
        (const unsigned char *)current_state,
        sizeof(*current_state),
        (const unsigned char *)action_ticket,
        sizeof(*action_ticket)));
    overlaps = (uint8_t)(overlaps | SafetyValue_NonNullObjectsOverlap(
        (const unsigned char *)current_state,
        sizeof(*current_state),
        (const unsigned char *)out_action_ticket,
        sizeof(*out_action_ticket)));
    overlaps = (uint8_t)(overlaps | SafetyValue_NonNullObjectsOverlap(
        (const unsigned char *)action_ticket,
        sizeof(*action_ticket),
        (const unsigned char *)out_action_ticket,
        sizeof(*out_action_ticket)));

    return overlaps;
}

/* 按固定 SRI1 域和全部逻辑字段顺序计算运行态 CRC32C。 */
static uint32_t SafetyRuntimeOwnerCandidate_CalculateRuntimeLogicalCrc(
    const SafetyRuntime *runtime)
{
    uint8_t bytes[
        SAFETY_RUNTIME_OWNER_CANDIDATE_RUNTIME_CRC_BYTE_COUNT] = {0};
    size_t offset = 0U;

    bytes[offset] = (uint8_t)'S';
    offset++;
    bytes[offset] = (uint8_t)'R';
    offset++;
    bytes[offset] = (uint8_t)'I';
    offset++;
    bytes[offset] = (uint8_t)'1';
    offset++;

    SafetyValue_AppendU32Le(
        bytes,
        &offset,
        runtime->config.fixed_frequency.target_frequency_hz_x1000);
    SafetyValue_AppendU32Le(
        bytes, &offset, runtime->config.fixed_frequency.deadband_hz_x1000);
    SafetyValue_AppendU32Le(
        bytes, &offset, runtime->config.fixed_frequency.min_speed_x100);
    SafetyValue_AppendU32Le(
        bytes, &offset, runtime->config.fixed_frequency.max_speed_x100);
    SafetyValue_AppendU32Le(
        bytes,
        &offset,
        runtime->config.fixed_frequency.error_full_scale_hz_x1000);
    SafetyValue_AppendU32Le(
        bytes, &offset, runtime->config.fixed_frequency.stable_sample_count);
    SafetyValue_AppendU32Le(
        bytes, &offset, runtime->config.action_timeout_ms);
    SafetyValue_AppendU32Le(
        bytes, &offset, runtime->config.sample_timeout_ms);
    SafetyValue_AppendU32Le(
        bytes, &offset, runtime->config.result_timeout_ms);
    SafetyValue_AppendU32Le(
        bytes, &offset, runtime->config.maximum_sample_age_ms);
    SafetyValue_AppendU32Le(
        bytes, &offset, runtime->config.maximum_sample_counter_delta);
    SafetyValue_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->config.minimum_position_01mm);
    SafetyValue_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->config.maximum_position_01mm);

    SafetyValue_AppendU32Le(
        bytes, &offset, runtime->fixed_frequency_state.last_sample_counter);
    SafetyValue_AppendU32Le(
        bytes, &offset, runtime->fixed_frequency_state.stable_sample_count);
    SafetyValue_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->fixed_frequency_state.sample_seen);
    SafetyValue_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->fixed_frequency_state.result_valid);

    SafetyValue_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->state);
    SafetyValue_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->fault_reason);
    SafetyValue_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->pending_action);
    SafetyValue_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->motion_direction);
    SafetyValue_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->pending_direction);
    SafetyValue_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->stop_purpose);

    SafetyValue_AppendU64Le(
        bytes, &offset, runtime->last_now_ms);
    SafetyValue_AppendU64Le(
        bytes, &offset, runtime->pending_started_ms);
    SafetyValue_AppendU64Le(
        bytes, &offset, runtime->pending_deadline_ms);
    SafetyValue_AppendU64Le(
        bytes, &offset, runtime->sample_wait_started_ms);
    SafetyValue_AppendU64Le(
        bytes, &offset, runtime->last_sample_origin_ms);
    SafetyValue_AppendU64Le(
        bytes, &offset, runtime->sample_deadline_ms);
    SafetyValue_AppendU64Le(
        bytes, &offset, runtime->result_search_started_ms);
    SafetyValue_AppendU64Le(
        bytes, &offset, runtime->result_deadline_ms);
    SafetyValue_AppendU64Le(
        bytes, &offset, runtime->sample_barrier_time_ms);

    SafetyValue_AppendU32Le(
        bytes, &offset, runtime->last_action_id);
    SafetyValue_AppendU32Le(
        bytes, &offset, runtime->pending_action_id);
    SafetyValue_AppendU32Le(
        bytes, &offset, runtime->pending_timeout_ms);
    SafetyValue_AppendU32Le(
        bytes, &offset, runtime->pending_speed_x100);
    SafetyValue_AppendU32Le(
        bytes, &offset, runtime->last_observed_sample_counter);
    SafetyValue_AppendU32Le(
        bytes, &offset, runtime->sample_barrier_counter);
    SafetyValue_AppendU32Le(
        bytes, &offset, runtime->external_fault_code);
    SafetyValue_AppendU32Le(
        bytes, &offset, runtime->frozen_config_crc32c);
    SafetyValue_AppendU32Le(
        bytes, &offset, runtime->last_action_id_inverse);
    SafetyValue_AppendU32Le(
        bytes, &offset, runtime->runtime_state_crc32c);

    SafetyValue_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->time_initialized);
    SafetyValue_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->config_valid);
    SafetyValue_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->sensor_active);
    SafetyValue_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->result_published);
    SafetyValue_AppendU32Le(
        bytes,
        &offset,
        (uint32_t)runtime->result_invalidation_required);
    SafetyValue_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->cancel_requested);
    SafetyValue_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->sample_observed);
    SafetyValue_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->sample_barrier_valid);

    if (offset != sizeof(bytes)) {
        return 0U;
    }

    return SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
}

/* 按固定 SRO1 域和字段顺序计算外层绑定 CRC32C。 */
static uint32_t SafetyRuntimeOwnerCandidate_CalculateBindingCrc(
    const SafetyRuntimeOwnerCandidateBinding *binding)
{
    uint8_t bytes[SAFETY_RUNTIME_OWNER_CANDIDATE_CRC_BYTE_COUNT] = {0};
    size_t offset = 0U;

    bytes[offset] = (uint8_t)'S';
    offset++;
    bytes[offset] = (uint8_t)'R';
    offset++;
    bytes[offset] = (uint8_t)'O';
    offset++;
    bytes[offset] = (uint8_t)'1';
    offset++;
    SafetyValue_AppendU32Le(
        bytes, &offset, binding->schema_version);
    SafetyValue_AppendU32Le(
        bytes, &offset, binding->struct_size);
    SafetyValue_AppendU64Le(
        bytes, &offset, binding->boot_incarnation_id);
    SafetyValue_AppendU64Le(
        bytes, &offset, binding->safety_session_epoch_id);
    SafetyValue_AppendU64Le(
        bytes, &offset, binding->runtime_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, binding->time_domain_id);
    SafetyValue_AppendU32Le(
        bytes, &offset, binding->config_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, binding->config_crc32c);
    SafetyValue_AppendU32Le(
        bytes, &offset, binding->captured_runtime_state_crc32c);
    SafetyValue_AppendU32Le(
        bytes, &offset, binding->captured_frozen_config_crc32c);
    SafetyValue_AppendU32Le(
        bytes, &offset, binding->captured_runtime_logical_crc32c);

    if (offset != sizeof(bytes)) {
        return 0U;
    }

    return SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
}

/* 更新当前外层绑定的 CRC 及其反码。 */
static void SafetyRuntimeOwnerCandidate_SealBinding(
    SafetyRuntimeOwnerCandidateBinding *binding)
{
    binding->state_crc32c =
        SafetyRuntimeOwnerCandidate_CalculateBindingCrc(binding);
    binding->state_crc32c_inverse = ~binding->state_crc32c;
}

/* 按固定 SRA2 域和字段顺序计算动作票据 CRC32C。 */
static uint32_t SafetyRuntimeOwnerCandidate_CalculateActionTicketCrc(
    const SafetyRuntimeOwnerCandidateActionTicket *ticket)
{
    uint8_t bytes[
        SAFETY_RUNTIME_OWNER_CANDIDATE_ACTION_TICKET_CRC_BYTE_COUNT] = {0};
    size_t offset = 0U;

    bytes[offset] = (uint8_t)'S';
    offset++;
    bytes[offset] = (uint8_t)'R';
    offset++;
    bytes[offset] = (uint8_t)'A';
    offset++;
    bytes[offset] = (uint8_t)'2';
    offset++;
    SafetyValue_AppendU32Le(
        bytes, &offset, ticket->schema_version);
    SafetyValue_AppendU32Le(
        bytes, &offset, ticket->struct_size);
    SafetyValue_AppendU64Le(
        bytes, &offset, ticket->boot_incarnation_id);
    SafetyValue_AppendU64Le(
        bytes, &offset, ticket->safety_session_epoch_id);
    SafetyValue_AppendU64Le(
        bytes, &offset, ticket->runtime_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, ticket->time_domain_id);
    SafetyValue_AppendU32Le(
        bytes, &offset, ticket->config_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, ticket->config_crc32c);
    SafetyValue_AppendU32Le(
        bytes, &offset, ticket->action_type);
    SafetyValue_AppendU32Le(
        bytes, &offset, ticket->action_id);
    SafetyValue_AppendU32Le(
        bytes, &offset, ticket->direction);
    SafetyValue_AppendU32Le(
        bytes, &offset, ticket->speed_x100);
    SafetyValue_AppendU32Le(
        bytes, &offset, ticket->frequency_hz_x1000);
    SafetyValue_AppendU32Le(
        bytes, &offset, ticket->sample_counter);
    SafetyValue_AppendU32Le(
        bytes, &offset, (uint32_t)ticket->position_01mm);
    SafetyValue_AppendU32Le(
        bytes, &offset, ticket->fault_reason);
    SafetyValue_AppendU32Le(
        bytes, &offset, ticket->external_fault_code);
    SafetyValue_AppendU32Le(
        bytes, &offset, ticket->source_input_crc32c);
    SafetyValue_AppendU32Le(
        bytes, &offset, ticket->position_value_crc32c);
    SafetyValue_AppendU32Le(
        bytes, &offset, ticket->retry_generation);
    SafetyValue_AppendU64Le(
        bytes, &offset, ticket->input_consume_deadline_ms);

    if (offset != sizeof(bytes)) {
        return 0U;
    }

    return SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
}

/* 更新动作票据的 CRC 及其反码。 */
static void SafetyRuntimeOwnerCandidate_SealActionTicket(
    SafetyRuntimeOwnerCandidateActionTicket *ticket)
{
    ticket->ticket_crc32c =
        SafetyRuntimeOwnerCandidate_CalculateActionTicketCrc(ticket);
    ticket->ticket_crc32c_inverse = ~ticket->ticket_crc32c;
}

/* 检查调用方上下文的保留值，不把 config CRC 的具体值解释为权限。 */
static uint8_t SafetyRuntimeOwnerCandidate_ContextIsValid(
    const SafetyRuntimeOwnerCandidateContext *context)
{
    uint8_t is_valid = 1U;

    if ((context->boot_incarnation_id == UINT64_C(0)) ||
        (context->boot_incarnation_id == UINT64_MAX) ||
        (context->safety_session_epoch_id == UINT64_C(0)) ||
        (context->safety_session_epoch_id == UINT64_MAX) ||
        (context->time_domain_id == 0U) ||
        (context->time_domain_id == UINT32_MAX) ||
        (context->config_generation == 0U) ||
        (context->config_generation == UINT32_MAX) ||
        (context->reserved_zero != 0U)) {
        is_valid = 0U;
    }

    return is_valid;
}

/* 逐字段比较期望上下文和已封印绑定身份。 */
static uint8_t SafetyRuntimeOwnerCandidate_ContextMatchesBinding(
    const SafetyRuntimeOwnerCandidateContext *context,
    const SafetyRuntimeOwnerCandidateBinding *binding)
{
    return (uint8_t)(
        (context->boot_incarnation_id == binding->boot_incarnation_id) &&
        (context->safety_session_epoch_id ==
         binding->safety_session_epoch_id) &&
        (context->time_domain_id == binding->time_domain_id) &&
        (context->config_generation == binding->config_generation) &&
        (context->config_crc32c == binding->config_crc32c));
}

/* 检查外层固定字段、身份、代际、捕获值及规范化封印。 */
static uint8_t SafetyRuntimeOwnerCandidate_StateIsValid(
    const SafetyRuntimeOwnerCandidateState *state)
{
    SafetyRuntimeOwnerCandidateContext bound_context;
    const SafetyRuntimeOwnerCandidateBinding *binding = &state->binding;
    uint8_t is_valid = 1U;

    bound_context.boot_incarnation_id = binding->boot_incarnation_id;
    bound_context.safety_session_epoch_id = binding->safety_session_epoch_id;
    bound_context.time_domain_id = binding->time_domain_id;
    bound_context.config_generation = binding->config_generation;
    bound_context.config_crc32c = binding->config_crc32c;
    bound_context.reserved_zero = 0U;

    if ((binding->schema_version !=
         SAFETY_RUNTIME_OWNER_CANDIDATE_SCHEMA_VERSION) ||
        (binding->struct_size !=
         SAFETY_RUNTIME_OWNER_CANDIDATE_BINDING_SIZE) ||
        (SafetyRuntimeOwnerCandidate_ContextIsValid(&bound_context) == 0U) ||
        (binding->runtime_generation == UINT64_C(0)) ||
        (binding->runtime_generation >
         SAFETY_RUNTIME_OWNER_CANDIDATE_MAX_NORMAL_GENERATION) ||
        (binding->captured_runtime_state_crc32c !=
         state->runtime.runtime_state_crc32c) ||
        (binding->captured_frozen_config_crc32c !=
         state->runtime.frozen_config_crc32c) ||
        (binding->captured_runtime_logical_crc32c !=
         SafetyRuntimeOwnerCandidate_CalculateRuntimeLogicalCrc(
             &state->runtime)) ||
        (binding->state_crc32c_inverse !=
         (~binding->state_crc32c)) ||
        (binding->state_crc32c !=
         SafetyRuntimeOwnerCandidate_CalculateBindingCrc(binding))) {
        is_valid = 0U;
    }

    return is_valid;
}

/* 检查动作票据的固定字段、值域和规范化封印。 */
static uint8_t SafetyRuntimeOwnerCandidate_ActionTicketIsValid(
    const SafetyRuntimeOwnerCandidateActionTicket *ticket)
{
    SafetyRuntimeOwnerCandidateContext ticket_context;
    uint8_t result_evidence_is_valid;
    uint8_t is_valid = 1U;

    ticket_context.boot_incarnation_id = ticket->boot_incarnation_id;
    ticket_context.safety_session_epoch_id =
        ticket->safety_session_epoch_id;
    ticket_context.time_domain_id = ticket->time_domain_id;
    ticket_context.config_generation = ticket->config_generation;
    ticket_context.config_crc32c = ticket->config_crc32c;
    ticket_context.reserved_zero = 0U;

    if (ticket->action_type ==
        (uint32_t)SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) {
        if (ticket->input_consume_deadline_ms == UINT64_C(0)) {
            result_evidence_is_valid = (uint8_t)(
                (ticket->source_input_crc32c == 0U) &&
                (ticket->position_value_crc32c == 0U));
        } else {
            result_evidence_is_valid = 1U;
        }
    } else {
        result_evidence_is_valid = (uint8_t)(
            (ticket->source_input_crc32c == 0U) &&
            (ticket->position_value_crc32c == 0U) &&
            (ticket->input_consume_deadline_ms == UINT64_C(0)));
    }

    if ((ticket->schema_version !=
         SAFETY_RUNTIME_OWNER_CANDIDATE_ACTION_TICKET_SCHEMA_VERSION) ||
        (ticket->struct_size !=
         SAFETY_RUNTIME_OWNER_CANDIDATE_ACTION_TICKET_SIZE) ||
        (SafetyRuntimeOwnerCandidate_ContextIsValid(&ticket_context) == 0U) ||
        (ticket->runtime_generation == UINT64_C(0)) ||
        (ticket->runtime_generation >
         SAFETY_RUNTIME_OWNER_CANDIDATE_MAX_NORMAL_GENERATION) ||
        (ticket->retry_generation <
         SAFETY_RUNTIME_OWNER_CANDIDATE_INITIAL_RETRY_GENERATION) ||
        (ticket->retry_generation >
         SAFETY_RUNTIME_OWNER_CANDIDATE_MAX_NORMAL_RETRY_GENERATION) ||
        (ticket->action_type <= (uint32_t)SAFETY_RUNTIME_ACTION_NONE) ||
        (ticket->action_type > (uint32_t)SAFETY_RUNTIME_ACTION_TRIP) ||
        (ticket->action_id == 0U) ||
        (ticket->direction >
         (uint32_t)SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN) ||
        (ticket->fault_reason >
         (uint32_t)SAFETY_RUNTIME_FAULT_DEADLINE_OVERFLOW) ||
        (result_evidence_is_valid == 0U) ||
        (ticket->input_consume_deadline_ms == UINT64_MAX) ||
        (ticket->ticket_crc32c_inverse != (~ticket->ticket_crc32c)) ||
        (ticket->ticket_crc32c !=
         SafetyRuntimeOwnerCandidate_CalculateActionTicketCrc(ticket))) {
        is_valid = 0U;
    }

    return is_valid;
}

/*
 * 票据绑定签发代际；等待端口期间允许 owner 以 NONE 事件推进监督代际，
 * 但当前 pending action 的编号和类型必须仍与票据一致。
 */
static uint8_t SafetyRuntimeOwnerCandidate_ActionTicketMatchesState(
    const SafetyRuntimeOwnerCandidateActionTicket *ticket,
    const SafetyRuntimeOwnerCandidateState *state)
{
    const SafetyRuntimeOwnerCandidateBinding *binding = &state->binding;
    uint8_t matches;

    matches = (uint8_t)(
        (ticket->boot_incarnation_id == binding->boot_incarnation_id) &&
        (ticket->safety_session_epoch_id ==
         binding->safety_session_epoch_id) &&
        (ticket->runtime_generation <= binding->runtime_generation) &&
        (ticket->time_domain_id == binding->time_domain_id) &&
        (ticket->config_generation == binding->config_generation) &&
        (ticket->config_crc32c == binding->config_crc32c) &&
        (ticket->action_type == (uint32_t)state->runtime.pending_action) &&
        (ticket->action_id == state->runtime.pending_action_id));

    if ((matches != 0U) &&
        (ticket->action_type ==
         (uint32_t)SAFETY_RUNTIME_ACTION_MOTION_MOVE)) {
        matches = (uint8_t)(
            (ticket->direction ==
             (uint32_t)state->runtime.pending_direction) &&
            (ticket->speed_x100 == state->runtime.pending_speed_x100));
    }

    return matches;
}

/* 对已复制的独立对象执行 owner 状态、票据封印和 pending 匹配复核。 */
static SafetyRuntimeOwnerCandidateCompletionResult
SafetyRuntimeOwnerCandidate_ValidatePendingActionTicketCopies(
    const SafetyRuntimeOwnerCandidateState *state,
    const SafetyRuntimeOwnerCandidateActionTicket *ticket)
{
    if (SafetyRuntimeOwnerCandidate_StateIsValid(state) == 0U) {
        return SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_STATE_INVALID;
    }
    if (SafetyRuntimeOwnerCandidate_ActionTicketIsValid(ticket) == 0U) {
        return SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_TICKET_INVALID;
    }
    if (SafetyRuntimeOwnerCandidate_ActionTicketMatchesState(
            ticket, state) == 0U) {
        return SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_TICKET_MISMATCH;
    }

    return SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK;
}

/* 校验端口完成事实的规范载荷，不在候选层补写缺失运动证据。 */
static uint8_t SafetyRuntimeOwnerCandidate_CompletionFactIsValid(
    const SafetyRuntimeOwnerCandidateActionTicket *ticket,
    const SafetyRuntimeOwnerCandidateCompletionFact *fact)
{
    uint8_t is_motion_action;
    uint8_t is_valid = 1U;

    is_motion_action = (uint8_t)(
        (ticket->action_type ==
         (uint32_t)SAFETY_RUNTIME_ACTION_MOTION_MOVE) ||
        (ticket->action_type ==
         (uint32_t)SAFETY_RUNTIME_ACTION_MOTION_STOP));

    if ((fact->port_status <
         (uint32_t)SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED) ||
        (fact->port_status >
         (uint32_t)SAFETY_RUNTIME_PORT_STATUS_UNKNOWN) ||
        (fact->confirmed_motion_direction >
         (uint32_t)SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN) ||
        (fact->motion_action_applied_valid > 1U) ||
        (fact->motion_fact_valid > 1U) ||
        (fact->completed_at_ms == UINT64_MAX) ||
        (fact->retry_generation != ticket->retry_generation)) {
        is_valid = 0U;
    } else if ((is_motion_action != 0U) &&
               (fact->port_status ==
                (uint32_t)SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED)) {
        if ((fact->motion_action_applied_valid != 1U) ||
            (fact->motion_fact_valid != 1U) ||
            (fact->motion_action_applied_at_ms >
             fact->motion_fact_captured_at_ms) ||
            (fact->motion_fact_captured_at_ms > fact->completed_at_ms)) {
            is_valid = 0U;
        } else if (ticket->action_type ==
                   (uint32_t)SAFETY_RUNTIME_ACTION_MOTION_MOVE) {
            if ((fact->confirmed_motion_direction != ticket->direction) ||
                (fact->confirmed_motion_speed_x100 !=
                 ticket->speed_x100)) {
                is_valid = 0U;
            }
        } else if ((fact->confirmed_motion_direction !=
                    (uint32_t)SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) ||
                   (fact->confirmed_motion_speed_x100 != 0U)) {
            is_valid = 0U;
        }
    } else if ((fact->motion_action_applied_at_ms != UINT64_C(0)) ||
               (fact->motion_fact_captured_at_ms != UINT64_C(0)) ||
               (fact->confirmed_motion_direction !=
                (uint32_t)SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) ||
               (fact->confirmed_motion_speed_x100 != 0U) ||
               (fact->motion_action_applied_valid != 0U) ||
               (fact->motion_fact_valid != 0U)) {
        is_valid = 0U;
    }

    return is_valid;
}

/* 从已校验上下文、运行态和普通代际创建规范外层绑定。 */
static void SafetyRuntimeOwnerCandidate_Bind(
    const SafetyRuntimeOwnerCandidateContext *context,
    uint64_t runtime_generation,
    const SafetyRuntime *runtime,
    SafetyRuntimeOwnerCandidateBinding *binding)
{
    (void)memset(binding, 0, sizeof(*binding));
    binding->schema_version =
        SAFETY_RUNTIME_OWNER_CANDIDATE_SCHEMA_VERSION;
    binding->struct_size = SAFETY_RUNTIME_OWNER_CANDIDATE_BINDING_SIZE;
    binding->boot_incarnation_id = context->boot_incarnation_id;
    binding->safety_session_epoch_id = context->safety_session_epoch_id;
    binding->time_domain_id = context->time_domain_id;
    binding->config_generation = context->config_generation;
    binding->config_crc32c = context->config_crc32c;
    binding->runtime_generation = runtime_generation;
    binding->captured_runtime_state_crc32c =
        runtime->runtime_state_crc32c;
    binding->captured_frozen_config_crc32c =
        runtime->frozen_config_crc32c;
    binding->captured_runtime_logical_crc32c =
        SafetyRuntimeOwnerCandidate_CalculateRuntimeLogicalCrc(runtime);
    SafetyRuntimeOwnerCandidate_SealBinding(binding);
}

/* 从同轮完整下一状态和动作生成票据；NONE 表示本轮没有新动作。 */
static uint8_t SafetyRuntimeOwnerCandidate_BuildActionTicket(
    const SafetyRuntimeOwnerCandidateState *next_state,
    const SafetyRuntimeAction *action,
    SafetyRuntimeOwnerCandidateActionTicket *ticket)
{
    const SafetyRuntimeOwnerCandidateBinding *binding = &next_state->binding;

    (void)memset(ticket, 0, sizeof(*ticket));
    if (action->type == SAFETY_RUNTIME_ACTION_NONE) {
        return 1U;
    }
    if ((SafetyRuntimeOwnerCandidate_StateIsValid(next_state) == 0U) ||
        ((uint32_t)next_state->runtime.pending_action !=
         (uint32_t)action->type) ||
        (next_state->runtime.pending_action_id != action->action_id)) {
        return 0U;
    }

    ticket->schema_version =
        SAFETY_RUNTIME_OWNER_CANDIDATE_ACTION_TICKET_SCHEMA_VERSION;
    ticket->struct_size =
        SAFETY_RUNTIME_OWNER_CANDIDATE_ACTION_TICKET_SIZE;
    ticket->boot_incarnation_id = binding->boot_incarnation_id;
    ticket->safety_session_epoch_id = binding->safety_session_epoch_id;
    ticket->runtime_generation = binding->runtime_generation;
    ticket->time_domain_id = binding->time_domain_id;
    ticket->config_generation = binding->config_generation;
    ticket->config_crc32c = binding->config_crc32c;
    ticket->action_type = (uint32_t)action->type;
    ticket->action_id = action->action_id;
    ticket->direction = (uint32_t)action->direction;
    ticket->speed_x100 = action->speed_x100;
    ticket->frequency_hz_x1000 = action->frequency_hz_x1000;
    ticket->sample_counter = action->sample_counter;
    ticket->position_01mm = action->position_01mm;
    ticket->fault_reason = (uint32_t)action->fault_reason;
    ticket->external_fault_code = action->external_fault_code;
    ticket->retry_generation =
        SAFETY_RUNTIME_OWNER_CANDIDATE_INITIAL_RETRY_GENERATION;
    SafetyRuntimeOwnerCandidate_SealActionTicket(ticket);

    return SafetyRuntimeOwnerCandidate_ActionTicketIsValid(ticket);
}

/* 建立绑定到调用方上下文和普通代际的运行核初态。 */
SafetyRuntimeOwnerCandidateResult SafetyRuntimeOwnerCandidate_Init(
    const SafetyRuntimeOwnerCandidateContext *context,
    SafetyRuntimeOwnerCandidateState *out_state)
{
    SafetyRuntimeOwnerCandidateContext context_copy;
    SafetyRuntimeOwnerCandidateState candidate;
    SafetyRuntimeResult runtime_result;

    if (SafetyRuntimeOwnerCandidate_InitObjectsOverlap(context, out_state) !=
        0U) {
        return SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (out_state == NULL) {
        return SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (context == NULL) {
        (void)memset(out_state, 0, sizeof(*out_state));
        return SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memcpy(&context_copy, context, sizeof(context_copy));
    (void)memset(out_state, 0, sizeof(*out_state));
    if (SafetyRuntimeOwnerCandidate_ContextIsValid(&context_copy) == 0U) {
        return SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_CONTEXT_INVALID;
    }
    (void)memset(&candidate, 0, sizeof(candidate));
    runtime_result = SafetyRuntime_Init(&candidate.runtime);
    if (runtime_result != SAFETY_RUNTIME_RESULT_OK) {
        return SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_RUNTIME_ERROR;
    }
    SafetyRuntimeOwnerCandidate_Bind(
        &context_copy,
        SAFETY_RUNTIME_OWNER_CANDIDATE_INITIAL_GENERATION,
        &candidate.runtime,
        &candidate.binding);
    (void)memcpy(out_state, &candidate, sizeof(*out_state));
    return SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK;
}

/* 校验旧状态和期望身份后，聚合计算并发布完整下一代状态和动作。 */
SafetyRuntimeOwnerCandidateResult SafetyRuntimeOwnerCandidate_Tick(
    const SafetyRuntimeOwnerCandidateContext *expected_context,
    uint64_t expected_runtime_generation,
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetyRuntimeEvent *event,
    SafetyRuntimeOwnerCandidateAdvance *out_advance)
{
    SafetyRuntimeOwnerCandidateContext context_copy;
    SafetyRuntimeOwnerCandidateState state_copy;
    SafetyRuntimeEvent event_copy;
    SafetyRuntimeOwnerCandidateAdvance candidate;
    SafetyRuntimeResult runtime_result;

    if (SafetyRuntimeOwnerCandidate_TickObjectsOverlap(
            expected_context,
            current_state,
            event,
            out_advance) != 0U) {
        return SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (out_advance == NULL) {
        return SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if ((expected_context == NULL) || (current_state == NULL) ||
        (event == NULL)) {
        (void)memset(out_advance, 0, sizeof(*out_advance));
        return SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memcpy(&context_copy, expected_context, sizeof(context_copy));
    (void)memcpy(&state_copy, current_state, sizeof(state_copy));
    (void)memcpy(&event_copy, event, sizeof(event_copy));
    (void)memset(out_advance, 0, sizeof(*out_advance));

    if (SafetyRuntimeOwnerCandidate_ContextIsValid(&context_copy) == 0U) {
        return SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_CONTEXT_INVALID;
    }
    if (SafetyRuntimeOwnerCandidate_StateIsValid(&state_copy) == 0U) {
        return SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_STATE_INVALID;
    }
    if (SafetyRuntimeOwnerCandidate_ContextMatchesBinding(
            &context_copy, &state_copy.binding) == 0U) {
        return SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_CONTEXT_MISMATCH;
    }
    if (expected_runtime_generation !=
        state_copy.binding.runtime_generation) {
        return SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_GENERATION_MISMATCH;
    }
    if (state_copy.binding.runtime_generation ==
        SAFETY_RUNTIME_OWNER_CANDIDATE_MAX_NORMAL_GENERATION) {
        return SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_GENERATION_EXHAUSTED;
    }

    (void)memset(&candidate, 0, sizeof(candidate));
    runtime_result = SafetyRuntime_TickObserved(
        &state_copy.runtime,
        &event_copy,
        &candidate.next_state.runtime,
        &candidate.action,
        &candidate.observation);
    if ((runtime_result != SAFETY_RUNTIME_RESULT_OK) &&
        (runtime_result != SAFETY_RUNTIME_RESULT_FAULT_LOCKED)) {
        return SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_RUNTIME_ERROR;
    }

    SafetyRuntimeOwnerCandidate_Bind(
        &context_copy,
        state_copy.binding.runtime_generation + UINT64_C(1),
        &candidate.next_state.runtime,
        &candidate.next_state.binding);
    if (SafetyRuntimeOwnerCandidate_BuildActionTicket(
            &candidate.next_state,
            &candidate.action,
            &candidate.action_ticket) == 0U) {
        return SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_RUNTIME_ERROR;
    }
    (void)memcpy(out_advance, &candidate, sizeof(*out_advance));
    if (runtime_result == SAFETY_RUNTIME_RESULT_FAULT_LOCKED) {
        return SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED;
    }

    return SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK;
}

/* 复用完成边界的 owner 验票规则，不构造事件或推进状态。 */
SafetyRuntimeOwnerCandidateCompletionResult
SafetyRuntimeOwnerCandidate_ValidatePendingActionTicket(
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetyRuntimeOwnerCandidateActionTicket *action_ticket)
{
    SafetyRuntimeOwnerCandidateState state_copy;
    SafetyRuntimeOwnerCandidateActionTicket ticket_copy;

    if (SafetyValue_NonNullObjectsOverlap(
            (const unsigned char *)current_state,
            sizeof(*current_state),
            (const unsigned char *)action_ticket,
            sizeof(*action_ticket)) != 0U) {
        return
            SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_INVALID_ARGUMENT;
    }
    if ((current_state == NULL) || (action_ticket == NULL)) {
        return
            SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_INVALID_ARGUMENT;
    }

    (void)memcpy(&state_copy, current_state, sizeof(state_copy));
    (void)memcpy(&ticket_copy, action_ticket, sizeof(ticket_copy));
    return SafetyRuntimeOwnerCandidate_ValidatePendingActionTicketCopies(
        &state_copy, &ticket_copy);
}

/* 严格推进同一待决动作的一次重试代次，不允许跳号或绕过终点。 */
SafetyRuntimeOwnerCandidateCompletionResult
SafetyRuntimeOwnerCandidate_AdvanceActionTicketRetryGeneration(
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetyRuntimeOwnerCandidateActionTicket *action_ticket,
    SafetyRuntimeOwnerCandidateActionTicket *out_action_ticket)
{
    SafetyRuntimeOwnerCandidateState state_copy;
    SafetyRuntimeOwnerCandidateActionTicket ticket_copy;
    SafetyRuntimeOwnerCandidateActionTicket candidate;
    SafetyRuntimeOwnerCandidateCompletionResult ticket_result;

    if (SafetyRuntimeOwnerCandidate_ResultEvidenceObjectsOverlap(
            current_state, action_ticket, out_action_ticket) != 0U) {
        return
            SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_INVALID_ARGUMENT;
    }
    if (out_action_ticket == NULL) {
        return
            SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_INVALID_ARGUMENT;
    }
    if ((current_state == NULL) || (action_ticket == NULL)) {
        (void)memset(out_action_ticket, 0, sizeof(*out_action_ticket));
        return
            SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_INVALID_ARGUMENT;
    }

    (void)memcpy(&state_copy, current_state, sizeof(state_copy));
    (void)memcpy(&ticket_copy, action_ticket, sizeof(ticket_copy));
    (void)memset(out_action_ticket, 0, sizeof(*out_action_ticket));
    ticket_result =
        SafetyRuntimeOwnerCandidate_ValidatePendingActionTicketCopies(
            &state_copy, &ticket_copy);
    if (ticket_result !=
        SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK) {
        return ticket_result;
    }
    if (ticket_copy.retry_generation ==
        SAFETY_RUNTIME_OWNER_CANDIDATE_MAX_NORMAL_RETRY_GENERATION) {
        return SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_RETRY_GENERATION_EXHAUSTED;
    }

    candidate = ticket_copy;
    candidate.retry_generation++;
    SafetyRuntimeOwnerCandidate_SealActionTicket(&candidate);
    ticket_result =
        SafetyRuntimeOwnerCandidate_ValidatePendingActionTicketCopies(
            &state_copy, &candidate);
    if (ticket_result !=
        SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK) {
        return ticket_result;
    }

    (void)memcpy(
        out_action_ticket, &candidate, sizeof(*out_action_ticket));
    return SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK;
}

/*
 * 为当前待决结果票据绑定本次精确输入摘要和消费截止时刻。
 * 该函数只修改独立输出副本，不推进 owner 也不解释 CRC 为权限。
 */
uint8_t SafetyRuntimeOwnerCandidate_BindResultInputEvidence(
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetyRuntimeOwnerCandidateActionTicket *action_ticket,
    uint32_t source_input_crc32c,
    uint32_t position_value_crc32c,
    uint64_t input_consume_deadline_ms,
    SafetyRuntimeOwnerCandidateActionTicket *out_action_ticket)
{
    SafetyRuntimeOwnerCandidateState state_copy;
    SafetyRuntimeOwnerCandidateActionTicket ticket_copy;
    SafetyRuntimeOwnerCandidateActionTicket candidate;

    if (SafetyRuntimeOwnerCandidate_ResultEvidenceObjectsOverlap(
            current_state, action_ticket, out_action_ticket) != 0U) {
        return 0U;
    }
    if (out_action_ticket == NULL) {
        return 0U;
    }
    if ((current_state == NULL) || (action_ticket == NULL)) {
        (void)memset(out_action_ticket, 0, sizeof(*out_action_ticket));
        return 0U;
    }

    (void)memcpy(&state_copy, current_state, sizeof(state_copy));
    (void)memcpy(&ticket_copy, action_ticket, sizeof(ticket_copy));
    (void)memset(out_action_ticket, 0, sizeof(*out_action_ticket));
    if (SafetyRuntimeOwnerCandidate_ValidatePendingActionTicketCopies(
            &state_copy, &ticket_copy) !=
        SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK) {
        return 0U;
    }
    if ((ticket_copy.action_type !=
         (uint32_t)SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) ||
        (ticket_copy.source_input_crc32c != 0U) ||
        (ticket_copy.position_value_crc32c != 0U) ||
        (ticket_copy.input_consume_deadline_ms != UINT64_C(0)) ||
        (input_consume_deadline_ms == UINT64_C(0))) {
        return 0U;
    }
    if (input_consume_deadline_ms == UINT64_MAX) {
        return 0U;
    }

    candidate = ticket_copy;
    candidate.source_input_crc32c = source_input_crc32c;
    candidate.position_value_crc32c = position_value_crc32c;
    candidate.input_consume_deadline_ms = input_consume_deadline_ms;
    SafetyRuntimeOwnerCandidate_SealActionTicket(&candidate);
    if (SafetyRuntimeOwnerCandidate_ValidatePendingActionTicketCopies(
            &state_copy, &candidate) !=
        SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK) {
        return 0U;
    }

    (void)memcpy(out_action_ticket, &candidate, sizeof(*out_action_ticket));
    return 1U;
}

/* 校验当前 owner、动作票据和端口事实后构造规范完成事件。 */
SafetyRuntimeOwnerCandidateCompletionResult
SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetyRuntimeOwnerCandidateActionTicket *action_ticket,
    const SafetyRuntimeOwnerCandidateCompletionFact *completion_fact,
    SafetyRuntimeEvent *out_event)
{
    SafetyRuntimeOwnerCandidateState state_copy;
    SafetyRuntimeOwnerCandidateActionTicket ticket_copy;
    SafetyRuntimeOwnerCandidateCompletionFact fact_copy;
    SafetyRuntimeEvent candidate = {0};
    SafetyRuntimeOwnerCandidateCompletionResult ticket_result;

    if (SafetyRuntimeOwnerCandidate_CompletionObjectsOverlap(
            current_state,
            action_ticket,
            completion_fact,
            out_event) != 0U) {
        return
            SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_INVALID_ARGUMENT;
    }
    if (out_event == NULL) {
        return
            SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_INVALID_ARGUMENT;
    }
    if ((current_state == NULL) || (action_ticket == NULL) ||
        (completion_fact == NULL)) {
        (void)memset(out_event, 0, sizeof(*out_event));
        return
            SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_INVALID_ARGUMENT;
    }

    (void)memcpy(&state_copy, current_state, sizeof(state_copy));
    (void)memcpy(&ticket_copy, action_ticket, sizeof(ticket_copy));
    (void)memcpy(&fact_copy, completion_fact, sizeof(fact_copy));
    (void)memset(out_event, 0, sizeof(*out_event));

    ticket_result =
        SafetyRuntimeOwnerCandidate_ValidatePendingActionTicketCopies(
            &state_copy, &ticket_copy);
    if (ticket_result !=
        SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK) {
        return ticket_result;
    }
    if (ticket_copy.action_type ==
        (uint32_t)SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) {
        return SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_FACT_INVALID;
    }
    if (SafetyRuntimeOwnerCandidate_CompletionFactIsValid(
            &ticket_copy, &fact_copy) == 0U) {
        return SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_FACT_INVALID;
    }

    candidate.type = SAFETY_RUNTIME_EVENT_ACTION_COMPLETED;
    candidate.now_ms = fact_copy.completed_at_ms;
    candidate.action_id = ticket_copy.action_id;
    candidate.action_type = (SafetyRuntimeActionType)ticket_copy.action_type;
    candidate.port_status = (SafetyRuntimePortStatus)fact_copy.port_status;
    candidate.confirmed_motion_direction =
        (SafetyFixedFrequencyDirection)
            fact_copy.confirmed_motion_direction;
    candidate.confirmed_motion_speed_x100 =
        fact_copy.confirmed_motion_speed_x100;
    candidate.motion_action_applied_at_ms =
        fact_copy.motion_action_applied_at_ms;
    candidate.motion_fact_captured_at_ms =
        fact_copy.motion_fact_captured_at_ms;
    candidate.motion_action_applied_valid =
        (uint8_t)fact_copy.motion_action_applied_valid;
    candidate.motion_fact_valid = (uint8_t)fact_copy.motion_fact_valid;

    (void)memcpy(out_event, &candidate, sizeof(*out_event));
    return SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK;
}

#if defined(SAFETY_RUNTIME_VALIDATION_HOOKS)
/* 重算外层绑定封印，不修改嵌套运行态或任何其它绑定字段。 */
void SafetyRuntimeOwnerCandidate_ValidationSeal(
    SafetyRuntimeOwnerCandidateState *state)
{
    if (state != NULL) {
        SafetyRuntimeOwnerCandidate_SealBinding(&state->binding);
    }
}

/* 重捕获主机测试已重封的内层运行态，再封印外层绑定。 */
void SafetyRuntimeOwnerCandidate_ValidationRebindRuntime(
    SafetyRuntimeOwnerCandidateState *state)
{
    if (state != NULL) {
        state->binding.captured_runtime_state_crc32c =
            state->runtime.runtime_state_crc32c;
        state->binding.captured_frozen_config_crc32c =
            state->runtime.frozen_config_crc32c;
        state->binding.captured_runtime_logical_crc32c =
            SafetyRuntimeOwnerCandidate_CalculateRuntimeLogicalCrc(
                &state->runtime);
        SafetyRuntimeOwnerCandidate_SealBinding(&state->binding);
    }
}
#endif
