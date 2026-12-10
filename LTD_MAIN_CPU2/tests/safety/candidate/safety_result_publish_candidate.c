/*
 * 模块职责：实现 host-only 安全结果发布的纯准备和单一最终提交协调。
 * 数据边界：所有派生值均来自本次不可变副本，不保存调用方指针或产品状态。
 * 权限边界：CRC32C 和值级重验不替代正式 authority、原子发布或平台并发证明。
 */
#include "safety_result_publish_candidate.h"
#include "../../../Services/Safety/Internal/Core/safety_value_helpers_internal.h"

#include "Core/sensor_safe_crc32c.h"

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#define SAFETY_RESULT_PUBLISH_CANDIDATE_PREPARE_OBJECT_COUNT 11UL
#define SAFETY_RESULT_PUBLISH_CANDIDATE_COMMIT_OBJECT_COUNT 12UL

_Static_assert(sizeof(SafetyResultPublishCandidatePrepared) ==
                   SAFETY_RESULT_PUBLISH_CANDIDATE_PREPARED_SIZE,
               "result publish prepared layout changed");
_Static_assert(offsetof(SafetyResultPublishCandidatePrepared,
                        schema_version) == 0UL,
               "result publish schema offset changed");
_Static_assert(offsetof(SafetyResultPublishCandidatePrepared,
                        struct_size) == 4UL,
               "result publish size offset changed");
_Static_assert(offsetof(SafetyResultPublishCandidatePrepared,
                        prepared_crc32c) == 8UL,
               "result publish crc offset changed");
_Static_assert(offsetof(SafetyResultPublishCandidatePrepared,
                        prepared_crc32c_inverse) == 12UL,
               "result publish inverse offset changed");
_Static_assert(offsetof(SafetyResultPublishCandidatePrepared,
                        expected_runtime_generation) == 16UL,
               "result publish generation offset changed");
_Static_assert(offsetof(SafetyResultPublishCandidatePrepared,
                        committed_at_ms) == 24UL,
               "result publish time offset changed");
_Static_assert(offsetof(SafetyResultPublishCandidatePrepared,
                        expected_position_unit_contract_id) == 32UL,
               "result publish position unit offset changed");
_Static_assert(offsetof(SafetyResultPublishCandidatePrepared,
                        expected_gate_epoch) == 36UL,
               "result publish gate epoch offset changed");
_Static_assert(offsetof(SafetyResultPublishCandidatePrepared,
                        actual_payload_even_sequence) == 40UL,
               "result publish payload sequence offset changed");
_Static_assert(offsetof(SafetyResultPublishCandidatePrepared,
                        reserved_zero) == 44UL,
               "result publish reserved offset changed");
_Static_assert(offsetof(SafetyResultPublishCandidatePrepared,
                        port_prepared) == 48UL,
               "result publish port prepared offset changed");
_Static_assert(offsetof(SafetyResultPublishCandidatePrepared,
                        open_gate) == 136UL,
               "result publish open gate offset changed");
_Static_assert(offsetof(SafetyResultPublishCandidatePrepared,
                        fault_gate) == 264UL,
               "result publish fault gate offset changed");
_Static_assert(offsetof(SafetyResultPublishCandidatePrepared,
                        committed_payload_slot) == 392UL,
               "result publish payload slot offset changed");

/* 在首次内容访问前检查 Prepare 的十一个外部对象。 */
static bool SafetyResultPublishCandidate_PrepareObjectsOverlap(
    const SafetyRuntimeOwnerCandidateContext *expected_owner_context,
    const SafetyRuntimeOwnerCandidateState *current_owner,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    const SafetyConfigSnapshot *config_snapshot,
    const SafetyStableResultCandidateState *stable_state,
    const SafetyRuntimeResultBindingCandidate *binding,
    const SafetyRuntimeResultPortCandidateCapability *capability,
    const SafetyResultGateCandidateState *current_gate,
    const SafetyResultPayloadSeqlockCandidateSlot *current_payload_slot,
    const SafetyResultPublishCandidatePrepared *out_prepared)
{
    const SafetyValueObjectDescriptor objects
        [SAFETY_RESULT_PUBLISH_CANDIDATE_PREPARE_OBJECT_COUNT] = {
            {(const unsigned char *)expected_owner_context,
             sizeof(*expected_owner_context)},
            {(const unsigned char *)current_owner,
             sizeof(*current_owner)},
            {(const unsigned char *)input_context,
             sizeof(*input_context)},
            {(const unsigned char *)position_contract,
             sizeof(*position_contract)},
            {(const unsigned char *)config_snapshot,
             sizeof(*config_snapshot)},
            {(const unsigned char *)stable_state,
             sizeof(*stable_state)},
            {(const unsigned char *)binding, sizeof(*binding)},
            {(const unsigned char *)capability, sizeof(*capability)},
            {(const unsigned char *)current_gate, sizeof(*current_gate)},
            {(const unsigned char *)current_payload_slot,
             sizeof(*current_payload_slot)},
            {(const unsigned char *)out_prepared,
             sizeof(*out_prepared)}};

    return SafetyValue_ObjectSetOverlaps(
        objects,
        SAFETY_RESULT_PUBLISH_CANDIDATE_PREPARE_OBJECT_COUNT);
}

/* 在首次内容访问前检查 Commit 的十二个外部对象。 */
static bool SafetyResultPublishCandidate_CommitObjectsOverlap(
    const SafetyRuntimeOwnerCandidateContext *expected_owner_context,
    const SafetyRuntimeOwnerCandidateState *current_owner,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    const SafetyConfigSnapshot *config_snapshot,
    const SafetyStableResultCandidateState *stable_state,
    const SafetyRuntimeResultBindingCandidate *binding,
    const SafetyRuntimeResultPortCandidateCapability *capability,
    const SafetyResultGateCandidateState *current_gate,
    const SafetyResultPayloadSeqlockCandidateSlot *current_payload_slot,
    const SafetyResultPublishCandidatePrepared *prepared,
    const SafetyResultPublishCandidateAdvance *out_advance)
{
    const SafetyValueObjectDescriptor objects
        [SAFETY_RESULT_PUBLISH_CANDIDATE_COMMIT_OBJECT_COUNT] = {
            {(const unsigned char *)expected_owner_context,
             sizeof(*expected_owner_context)},
            {(const unsigned char *)current_owner,
             sizeof(*current_owner)},
            {(const unsigned char *)input_context,
             sizeof(*input_context)},
            {(const unsigned char *)position_contract,
             sizeof(*position_contract)},
            {(const unsigned char *)config_snapshot,
             sizeof(*config_snapshot)},
            {(const unsigned char *)stable_state,
             sizeof(*stable_state)},
            {(const unsigned char *)binding, sizeof(*binding)},
            {(const unsigned char *)capability, sizeof(*capability)},
            {(const unsigned char *)current_gate, sizeof(*current_gate)},
            {(const unsigned char *)current_payload_slot,
             sizeof(*current_payload_slot)},
            {(const unsigned char *)prepared, sizeof(*prepared)},
            {(const unsigned char *)out_advance, sizeof(*out_advance)}};

    return SafetyValue_ObjectSetOverlaps(
        objects,
        SAFETY_RESULT_PUBLISH_CANDIDATE_COMMIT_OBJECT_COUNT);
}

/* 以同一构建的规范零填充对象表示封印完整两阶段准备值。 */
static uint32_t SafetyResultPublishCandidate_CalculatePreparedCrc(
    const SafetyResultPublishCandidatePrepared *prepared)
{
    unsigned char bytes[SAFETY_RESULT_PUBLISH_CANDIDATE_PREPARED_SIZE];

    (void)memcpy(bytes, prepared, sizeof(bytes));
    (void)memset(
        &bytes[offsetof(SafetyResultPublishCandidatePrepared,
                        prepared_crc32c)],
        0,
        sizeof(uint32_t) * 2U);
    return SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
}

/* 更新准备值的完整 CRC32C 及其反码。 */
static void SafetyResultPublishCandidate_SealPrepared(
    SafetyResultPublishCandidatePrepared *prepared)
{
    prepared->prepared_crc32c =
        SafetyResultPublishCandidate_CalculatePreparedCrc(prepared);
    prepared->prepared_crc32c_inverse = ~prepared->prepared_crc32c;
}

/* 比较 owner、输入和 gate 使用的同一启动、会话、时域及配置身份。 */
static bool SafetyResultPublishCandidate_ContextsMatch(
    const SafetyRuntimeOwnerCandidateContext *owner_context,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyResultGateCandidateState *gate)
{
    return (owner_context->boot_incarnation_id ==
            input_context->boot_incarnation_id) &&
           (owner_context->safety_session_epoch_id ==
            input_context->safety_session_epoch_id) &&
           (owner_context->time_domain_id == input_context->time_domain_id) &&
           (owner_context->config_generation ==
            input_context->config_generation) &&
           (owner_context->config_crc32c == input_context->config_crc32c) &&
           (owner_context->boot_incarnation_id ==
            gate->boot_incarnation_id) &&
           (owner_context->safety_session_epoch_id ==
            gate->safety_session_epoch_id) &&
           (owner_context->time_domain_id == gate->time_domain_id) &&
           (owner_context->config_generation == gate->config_generation) &&
           (owner_context->config_crc32c == gate->config_crc32c);
}

/* 复核外层封印和三份预计算发布值的关键派生关系。 */
static bool SafetyResultPublishCandidate_PreparedIsValid(
    const SafetyResultPublishCandidatePrepared *prepared)
{
    const SafetyResultGateCandidateState *open_gate;
    const SafetyResultGateCandidateState *fault_gate;
    const SafetyResultPayloadSeqlockCandidateSlot *slot;
    const SafetyResultPayloadSeqlockCandidateMetadata *metadata;
    bool fault_gate_is_closed;

    if ((prepared->schema_version !=
         SAFETY_RESULT_PUBLISH_CANDIDATE_PREPARED_SCHEMA_VERSION) ||
        (prepared->struct_size !=
         SAFETY_RESULT_PUBLISH_CANDIDATE_PREPARED_SIZE) ||
        (prepared->reserved_zero != 0U) ||
        (prepared->prepared_crc32c_inverse !=
         (~prepared->prepared_crc32c)) ||
        (prepared->prepared_crc32c !=
         SafetyResultPublishCandidate_CalculatePreparedCrc(prepared))) {
        return false;
    }

    open_gate = &prepared->open_gate;
    fault_gate = &prepared->fault_gate;
    slot = &prepared->committed_payload_slot;
    metadata = &slot->payload.metadata;
    fault_gate_is_closed =
        (fault_gate->gate_state ==
         (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TRIP_CLOSED) ||
        (fault_gate->gate_state ==
         (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TERMINAL_CLOSED);

    if ((!SafetyResultGateCandidate_IsValid(open_gate)) ||
        (!SafetyResultGateCandidate_IsValid(fault_gate)) ||
        (!SafetyResultPayloadSeqlockCandidate_IsValid(slot)) ||
        (!fault_gate_is_closed) ||
        (open_gate->gate_state !=
         (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN) ||
        (slot->state !=
         (uint32_t)
             SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_COMMITTED) ||
        (prepared->expected_gate_epoch == 0U) ||
        (prepared->expected_gate_epoch != open_gate->gate_epoch) ||
        (prepared->expected_gate_epoch != metadata->gate_epoch) ||
        (prepared->actual_payload_even_sequence != slot->sequence) ||
        (prepared->actual_payload_even_sequence !=
         open_gate->last_payload_even_sequence) ||
        (prepared->committed_at_ms != metadata->committed_at_ms) ||
        (prepared->committed_at_ms !=
         open_gate->active_committed_at_ms) ||
        (metadata->valid_until_ms != open_gate->active_read_deadline_ms) ||
        (metadata->content_crc32c != open_gate->active_content_crc32c) ||
        (metadata->content_crc32c_inverse !=
         open_gate->active_content_crc32c_inverse) ||
        (prepared->port_prepared.schema_version !=
         SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_PREPARED_PUBLISH_SCHEMA_VERSION) ||
        (prepared->port_prepared.struct_size !=
         SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_PREPARED_PUBLISH_SIZE) ||
        (prepared->port_prepared.expected_runtime_generation !=
         prepared->expected_runtime_generation) ||
        (prepared->port_prepared.completed_at_ms !=
         prepared->committed_at_ms)) {
        return false;
    }
    return true;
}

/*
 * 从已复制输入完成所有可失败纯准备步骤。
 * 调用方保证对象独立；本函数不写 ResultPort 私有槽或任何 canonical 当前值。
 */
static SafetyResultPublishCandidateResult
SafetyResultPublishCandidate_BuildPrepared(
    const SafetyRuntimeOwnerCandidateContext *expected_owner_context,
    uint64_t expected_runtime_generation,
    const SafetyRuntimeOwnerCandidateState *current_owner,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    uint32_t expected_position_unit_contract_id,
    const SafetyConfigSnapshot *config_snapshot,
    const SafetyStableResultCandidateState *stable_state,
    const SafetyRuntimeResultBindingCandidate *binding,
    const SafetyRuntimeResultPortCandidateCapability *capability,
    const SafetyResultGateCandidateState *current_gate,
    const SafetyResultPayloadSeqlockCandidateSlot *current_payload_slot,
    uint64_t committed_at_ms,
    SafetyResultPublishCandidatePrepared *out_prepared)
{
    SafetyResultPublishCandidatePrepared candidate;
    SafetyResultPayloadSeqlockCandidateContext payload_context;
    SafetyResultGateCandidateContext gate_context;
    SafetyRuntimeResultPortCandidateResult port_result;
    SafetyResultPayloadSeqlockCandidateResult payload_result;
    SafetyResultGateCandidateResult gate_result;

    (void)memset(&candidate, 0, sizeof(candidate));
    (void)memset(&payload_context, 0, sizeof(payload_context));
    (void)memset(&gate_context, 0, sizeof(gate_context));

    port_result = SafetyRuntimeResultPortCandidate_PreparePublish(
        expected_owner_context,
        expected_runtime_generation,
        current_owner,
        input_context,
        position_contract,
        expected_position_unit_contract_id,
        binding,
        capability,
        committed_at_ms,
        &candidate.port_prepared);
    if (port_result != SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK) {
        return SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_PORT_PREPARE_REJECTED;
    }
    if ((!SafetyConfigSnapshot_IsValid(config_snapshot)) ||
        (config_snapshot->config_crc32c !=
         expected_owner_context->config_crc32c)) {
        return SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_CONFIG_INVALID;
    }
    if (!SafetyStableResultCandidate_IsValid(
            config_snapshot, stable_state)) {
        return SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_STABLE_INVALID;
    }
    if (!SafetyStableResultCandidate_OwnerStateMatches(
            config_snapshot,
            stable_state,
            &current_owner->runtime.fixed_frequency_state)) {
        return SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_STABLE_OWNER_MISMATCH;
    }
    if (!SafetyStableResultCandidate_ContentMatchesState(
            config_snapshot,
            stable_state,
            &binding->result_content)) {
        return SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_STABLE_CONTENT_MISMATCH;
    }
    if ((stable_state->consume_deadline_ms !=
         input_context->consume_deadline_ms) ||
        (stable_state->consume_deadline_ms !=
         binding->input_context.consume_deadline_ms) ||
        (stable_state->consume_deadline_ms !=
         binding->action_ticket.input_consume_deadline_ms)) {
        return SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_DEADLINE_MISMATCH;
    }
    if (!SafetyResultGateCandidate_IsValid(current_gate)) {
        return SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_GATE_INVALID;
    }
    if (current_gate->gate_state !=
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_CONTEXT_CLOSED) {
        return SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_GATE_STATE_INVALID;
    }
    if (!SafetyResultPublishCandidate_ContextsMatch(
            expected_owner_context, input_context, current_gate)) {
        return SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_CONTEXT_MISMATCH;
    }
    if ((stable_state->closed_gate_epoch != current_gate->gate_epoch) ||
        (binding->result_content.closed_gate_epoch !=
         current_gate->gate_epoch)) {
        return SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_EPOCH_MISMATCH;
    }
    if ((!SafetyResultPayloadSeqlockCandidate_IsValid(
             current_payload_slot)) ||
        ((current_payload_slot->state !=
          (uint32_t)
              SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_EMPTY) &&
         (current_payload_slot->state !=
          (uint32_t)
              SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_COMMITTED))) {
        return SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_PAYLOAD_SLOT_INVALID;
    }
    if (current_gate->last_payload_even_sequence !=
        current_payload_slot->sequence) {
        return
            SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_PAYLOAD_SEQUENCE_MISMATCH;
    }

    payload_context.boot_incarnation_id =
        expected_owner_context->boot_incarnation_id;
    payload_context.safety_session_epoch_id =
        expected_owner_context->safety_session_epoch_id;
    payload_context.time_domain_id = expected_owner_context->time_domain_id;
    payload_context.config_generation =
        expected_owner_context->config_generation;
    payload_context.config_crc32c = expected_owner_context->config_crc32c;
    payload_context.reserved_zero = 0U;
    payload_result = SafetyResultPayloadSeqlockCandidate_PrepareResult(
        current_payload_slot,
        &payload_context,
        &binding->result_content,
        committed_at_ms,
        stable_state->consume_deadline_ms,
        &candidate.committed_payload_slot);
    if (payload_result !=
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK) {
        return
            SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_PAYLOAD_PREPARE_REJECTED;
    }

    gate_context.boot_incarnation_id =
        expected_owner_context->boot_incarnation_id;
    gate_context.safety_session_epoch_id =
        expected_owner_context->safety_session_epoch_id;
    gate_context.time_domain_id = expected_owner_context->time_domain_id;
    gate_context.config_generation =
        expected_owner_context->config_generation;
    gate_context.config_crc32c = expected_owner_context->config_crc32c;
    gate_result = SafetyResultGateCandidate_CompareAndOpen(
        current_gate,
        &gate_context,
        current_gate->gate_epoch,
        config_snapshot,
        stable_state,
        &binding->result_content,
        candidate.committed_payload_slot.sequence,
        committed_at_ms,
        stable_state->consume_deadline_ms,
        &candidate.open_gate);
    if (gate_result != SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK) {
        return SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_GATE_PREPARE_REJECTED;
    }
    gate_result = SafetyResultGateCandidate_CloseFromTrip(
        current_gate, &candidate.fault_gate);
    if ((gate_result != SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED) &&
        (gate_result !=
         SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED)) {
        return
            SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_FAULT_GATE_PREPARE_REJECTED;
    }

    candidate.schema_version =
        SAFETY_RESULT_PUBLISH_CANDIDATE_PREPARED_SCHEMA_VERSION;
    candidate.struct_size = SAFETY_RESULT_PUBLISH_CANDIDATE_PREPARED_SIZE;
    candidate.expected_runtime_generation = expected_runtime_generation;
    candidate.committed_at_ms = committed_at_ms;
    candidate.expected_position_unit_contract_id =
        expected_position_unit_contract_id;
    candidate.expected_gate_epoch = current_gate->gate_epoch;
    candidate.actual_payload_even_sequence =
        candidate.committed_payload_slot.sequence;
    candidate.reserved_zero = 0U;
    SafetyResultPublishCandidate_SealPrepared(&candidate);
    if (!SafetyResultPublishCandidate_PreparedIsValid(&candidate)) {
        return SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_PREPARED_INVALID;
    }

    *out_prepared = candidate;
    return SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_OK;
}

/* 复制全部外部输入后形成不修改 canonical 状态的两阶段准备值。 */
SafetyResultPublishCandidateResult SafetyResultPublishCandidate_Prepare(
    const SafetyRuntimeOwnerCandidateContext *expected_owner_context,
    uint64_t expected_runtime_generation,
    const SafetyRuntimeOwnerCandidateState *current_owner,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    uint32_t expected_position_unit_contract_id,
    const SafetyConfigSnapshot *config_snapshot,
    const SafetyStableResultCandidateState *stable_state,
    const SafetyRuntimeResultBindingCandidate *binding,
    const SafetyRuntimeResultPortCandidateCapability *capability,
    const SafetyResultGateCandidateState *current_gate,
    const SafetyResultPayloadSeqlockCandidateSlot *current_payload_slot,
    uint64_t committed_at_ms,
    SafetyResultPublishCandidatePrepared *out_prepared)
{
    SafetyRuntimeOwnerCandidateContext owner_context_copy;
    SafetyRuntimeOwnerCandidateState owner_copy;
    SafetyFixedFrequencyInputProjectionContext input_context_copy;
    SafetyPositionCoordinateCandidate position_contract_copy;
    SafetyConfigSnapshot config_copy;
    SafetyStableResultCandidateState stable_copy;
    SafetyRuntimeResultBindingCandidate binding_copy;
    SafetyRuntimeResultPortCandidateCapability capability_copy;
    SafetyResultGateCandidateState gate_copy;
    SafetyResultPayloadSeqlockCandidateSlot slot_copy;

    if (SafetyResultPublishCandidate_PrepareObjectsOverlap(
            expected_owner_context,
            current_owner,
            input_context,
            position_contract,
            config_snapshot,
            stable_state,
            binding,
            capability,
            current_gate,
            current_payload_slot,
            out_prepared)) {
        return SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (out_prepared == NULL) {
        return SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    (void)memset(out_prepared, 0, sizeof(*out_prepared));
    if ((expected_owner_context == NULL) || (current_owner == NULL) ||
        (input_context == NULL) || (position_contract == NULL) ||
        (config_snapshot == NULL) || (stable_state == NULL) ||
        (binding == NULL) || (capability == NULL) ||
        (current_gate == NULL) || (current_payload_slot == NULL)) {
        return SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    owner_context_copy = *expected_owner_context;
    owner_copy = *current_owner;
    input_context_copy = *input_context;
    position_contract_copy = *position_contract;
    config_copy = *config_snapshot;
    stable_copy = *stable_state;
    binding_copy = *binding;
    capability_copy = *capability;
    gate_copy = *current_gate;
    slot_copy = *current_payload_slot;
    return SafetyResultPublishCandidate_BuildPrepared(
        &owner_context_copy,
        expected_runtime_generation,
        &owner_copy,
        &input_context_copy,
        &position_contract_copy,
        expected_position_unit_contract_id,
        &config_copy,
        &stable_copy,
        &binding_copy,
        &capability_copy,
        &gate_copy,
        &slot_copy,
        committed_at_ms,
        out_prepared);
}

/* 完整重验准备值，并把 ResultPort 调用保持为最后一个可失败提交步骤。 */
SafetyResultPublishCandidateResult SafetyResultPublishCandidate_Commit(
    const SafetyRuntimeOwnerCandidateContext *expected_owner_context,
    uint64_t expected_runtime_generation,
    const SafetyRuntimeOwnerCandidateState *current_owner,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    uint32_t expected_position_unit_contract_id,
    const SafetyConfigSnapshot *config_snapshot,
    const SafetyStableResultCandidateState *stable_state,
    const SafetyRuntimeResultBindingCandidate *binding,
    const SafetyRuntimeResultPortCandidateCapability *capability,
    const SafetyResultGateCandidateState *current_gate,
    const SafetyResultPayloadSeqlockCandidateSlot *current_payload_slot,
    uint64_t committed_at_ms,
    const SafetyResultPublishCandidatePrepared *prepared,
    SafetyResultPublishCandidateAdvance *out_advance)
{
    SafetyRuntimeOwnerCandidateContext owner_context_copy;
    SafetyRuntimeOwnerCandidateState owner_copy;
    SafetyFixedFrequencyInputProjectionContext input_context_copy;
    SafetyPositionCoordinateCandidate position_contract_copy;
    SafetyConfigSnapshot config_copy;
    SafetyStableResultCandidateState stable_copy;
    SafetyRuntimeResultBindingCandidate binding_copy;
    SafetyRuntimeResultPortCandidateCapability capability_copy;
    SafetyResultGateCandidateState gate_copy;
    SafetyResultPayloadSeqlockCandidateSlot slot_copy;
    SafetyResultPublishCandidatePrepared prepared_copy;
    SafetyResultPublishCandidatePrepared rebuilt;
    SafetyRuntimeResultPortCandidateAdvance port_advance;
    SafetyRuntimeResultPortCandidateResult port_result;
    SafetyResultPublishCandidateResult rebuild_result;

    if (SafetyResultPublishCandidate_CommitObjectsOverlap(
            expected_owner_context,
            current_owner,
            input_context,
            position_contract,
            config_snapshot,
            stable_state,
            binding,
            capability,
            current_gate,
            current_payload_slot,
            prepared,
            out_advance)) {
        return SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (out_advance == NULL) {
        return SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    (void)memset(out_advance, 0, sizeof(*out_advance));
    if ((expected_owner_context == NULL) || (current_owner == NULL) ||
        (input_context == NULL) || (position_contract == NULL) ||
        (config_snapshot == NULL) || (stable_state == NULL) ||
        (binding == NULL) || (capability == NULL) ||
        (current_gate == NULL) || (current_payload_slot == NULL) ||
        (prepared == NULL)) {
        return SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    owner_context_copy = *expected_owner_context;
    owner_copy = *current_owner;
    input_context_copy = *input_context;
    position_contract_copy = *position_contract;
    config_copy = *config_snapshot;
    stable_copy = *stable_state;
    binding_copy = *binding;
    capability_copy = *capability;
    gate_copy = *current_gate;
    slot_copy = *current_payload_slot;
    (void)memcpy(&prepared_copy, prepared, sizeof(prepared_copy));
    if (!SafetyResultPublishCandidate_PreparedIsValid(&prepared_copy)) {
        return SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_PREPARED_INVALID;
    }

    rebuild_result = SafetyResultPublishCandidate_BuildPrepared(
        &owner_context_copy,
        expected_runtime_generation,
        &owner_copy,
        &input_context_copy,
        &position_contract_copy,
        expected_position_unit_contract_id,
        &config_copy,
        &stable_copy,
        &binding_copy,
        &capability_copy,
        &gate_copy,
        &slot_copy,
        committed_at_ms,
        &rebuilt);
    if ((rebuild_result != SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_OK) ||
        (memcmp(&rebuilt, &prepared_copy, sizeof(rebuilt)) != 0)) {
        return SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_PREPARED_MISMATCH;
    }

    (void)memset(&port_advance, 0, sizeof(port_advance));
    port_result = SafetyRuntimeResultPortCandidate_CommitPreparedPublish(
        &owner_context_copy,
        expected_runtime_generation,
        &owner_copy,
        &input_context_copy,
        &position_contract_copy,
        expected_position_unit_contract_id,
        &binding_copy,
        &capability_copy,
        committed_at_ms,
        &prepared_copy.port_prepared,
        &port_advance);
    if (port_result == SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK) {
        out_advance->port_advance = port_advance;
        out_advance->next_gate = prepared_copy.open_gate;
        out_advance->next_payload_slot =
            prepared_copy.committed_payload_slot;
        return SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_OK;
    }
    if (port_result ==
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED) {
        out_advance->port_advance = port_advance;
        out_advance->next_gate = prepared_copy.fault_gate;
        out_advance->next_payload_slot = slot_copy;
        return
            SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED;
    }
    return SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_PORT_COMMIT_REJECTED;
}
