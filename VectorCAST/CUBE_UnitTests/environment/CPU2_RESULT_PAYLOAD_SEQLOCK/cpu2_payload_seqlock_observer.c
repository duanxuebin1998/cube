#include "cpu2_payload_seqlock_observer.h"
#include <stddef.h>
#include <string.h>
static Cpu2ReleaseObservation observed;
static uint64_t Cpu2Release_CaptureU64(uint32_t source, uint64_t left, uint64_t right)
{
    (void)source;
    if (observed.value_count < 134U) {
        observed.left[observed.value_count] = left;
        observed.right[observed.value_count] = right;
        observed.value_count++;
    } else { observed.overflow = 1U; }
    return left;
}
static int32_t Cpu2Release_CaptureI32(uint32_t source, int32_t left, int32_t right)
{
    (void)source;
    if (observed.compare_count < 128U) {
        observed.comparison[observed.compare_count] = left;
        observed.comparison_right[observed.compare_count] = right;
        observed.compare_count++;
    } else { observed.overflow = 1U; }
    return left;
}
static void Cpu2Release_CaptureBytes(uint32_t source, const void *object, size_t size)
{
    const unsigned char *bytes = (const unsigned char *)object;
    size_t index;
    (void)source;
    for (index = 0U; index < size; index++) {
        if (observed.byte_count < 5040U) {
            observed.bytes[observed.byte_count] = bytes[index];
            observed.byte_count++;
        } else { observed.overflow = 1U; }
    }
}
#define TEST_GATE_EPOCH 7UL
#define TEST_FIRST_SEQUENCE 2UL
#define TEST_SECOND_SEQUENCE 4UL
#define TEST_NOW_MS UINT64_C(140)
#define TEST_VALID_UNTIL_MS UINT64_C(200)
static SafetyResultPayloadSeqlockCandidateContext TestPayloadSeqlock_MakeContext(
    uint64_t session_epoch);
static SafetyInputAssembly TestPayloadSeqlock_MakeAssembly(
    const SafetyResultPayloadSeqlockCandidateContext *context,
    uint32_t sample_counter,
    uint32_t frequency_hz_x1000);
static SafetyResultPayloadSeqlockCandidatePayload TestPayloadSeqlock_MakePayload(
    const SafetyResultPayloadSeqlockCandidateContext *context,
    uint32_t gate_epoch,
    uint32_t sample_counter,
    uint32_t frequency_hz_x1000,
    uint64_t committed_at_ms,
    uint64_t valid_until_ms);
static SafetyResultPayloadSeqlockCandidateGateObservation TestPayloadSeqlock_MakeOpenGate(
    const SafetyResultPayloadSeqlockCandidateContext *context,
    uint32_t gate_epoch,
    uint32_t sequence,
    uint64_t valid_until_ms);
static SafetyResultPayloadSeqlockCandidateReadObservation TestPayloadSeqlock_MakeReadObservation(
    const SafetyResultPayloadSeqlockCandidatePayload *payload,
    uint32_t sequence,
    uint64_t now_ms);
static void TestPayloadSeqlock_PayloadIsZero(
    const SafetyResultPayloadSeqlockCandidatePayload *payload);
static void TestPayloadSeqlock_SlotIsZero(
    const SafetyResultPayloadSeqlockCandidateSlot *slot);
static void TestPayloadSeqlock_ExpectReadResult(
    const SafetyResultPayloadSeqlockCandidateReadObservation *observation,
    SafetyResultPayloadSeqlockCandidateResult expected_result);
static void TestPayloadSeqlock_ExpectWriterStageAbsorbed(
    const SafetyResultPayloadSeqlockCandidateSlot *stage,
    SafetyResultPayloadSeqlockCandidateResult expected_result);
static void TestPayloadSeqlock_NormalAndInPlace(void);
static void TestPayloadSeqlock_DeterministicInterleavings(void);
static void TestPayloadSeqlock_ContextEpochAndDeadline(void);
static void TestPayloadSeqlock_ReadMemberAlias(void);
static void TestPayloadSeqlock_SessionChangeDoesNotReset(void);
static void TestPayloadSeqlock_BoundaryAndTerminalAbsorption(void);
static void TestPayloadSeqlock_CorruptSlotTerminalInvalidation(void);
static void TestPayloadSeqlock_CorruptTerminalAbsorption(void);
static void TestPayloadSeqlock_CorruptTerminatingAbsorption(void);
static void TestPayloadSeqlock_FailureOutputsClear(void);
static void TestPayloadSeqlock_PrepareResultDifferential(void);
static void TestPayloadSeqlock_PrepareResultMatrix(uint32_t variant, size_t stage);
static void TestPayloadSeqlock_Layout(void);
static void TestPayloadSeqlock_IndependentGolden(void);
static SafetyResultPayloadSeqlockCandidateContext TestPayloadSeqlock_MakeContext(
    uint64_t session_epoch)
{
    SafetyResultPayloadSeqlockCandidateContext context = {0};

    context.boot_incarnation_id = UINT64_C(0x1122334455667788);
    context.safety_session_epoch_id = session_epoch;
    context.time_domain_id = 3U;
    context.config_generation = 7U;
    context.config_crc32c = 0x89ABCDEFUL;
    context.reserved_zero = 0U;
    return context;
}
static SafetyInputAssembly TestPayloadSeqlock_MakeAssembly(
    const SafetyResultPayloadSeqlockCandidateContext *context,
    uint32_t sample_counter,
    uint32_t frequency_hz_x1000)
{
    SafetyInputAssembly assembly = {0};

    (void)memset(&assembly, 0, sizeof(assembly));
    assembly.context.boot_incarnation_id = context->boot_incarnation_id;
    assembly.context.safety_session_epoch_id =
        context->safety_session_epoch_id;
    assembly.context.time_domain_id = context->time_domain_id;
    assembly.context.config_generation = context->config_generation;
    assembly.context.config_crc32c = context->config_crc32c;
    assembly.context.assembled_at_ms = UINT64_C(100);
    assembly.context.sensor_input_max_age_ms = 120U;
    assembly.context.position_max_age_ms = 110U;
    assembly.context.motion_max_age_ms = 100U;
    assembly.context.max_input_skew_ms = 20U;
    assembly.context.position_min_raw_count = -1000;
    assembly.context.position_max_raw_count = 10000;
    assembly.context.maximum_motion_speed_x100 = 200U;

    assembly.sensor.boot_incarnation_id = context->boot_incarnation_id;
    assembly.sensor.capture_epoch_id = context->safety_session_epoch_id;
    assembly.sensor.time_domain_id = context->time_domain_id;
    assembly.sensor.generation_before = 11U;
    assembly.sensor.generation_after = 11U;
    assembly.sensor.value_receipt_tag = 101U;
    assembly.sensor.sample_counter = sample_counter;
    assembly.sensor.frequency_hz_x1000 = frequency_hz_x1000;
    assembly.sensor.frequency_unit_contract_id =
        SAFETY_INPUT_FREQUENCY_UNIT_HZ_X1000;
    assembly.sensor.data_age_ms = 10U;
    assembly.sensor.rx_sof_time_ms = UINT64_C(90);
    assembly.sensor.rx_complete_time_ms = UINT64_C(95);
    assembly.sensor.quality_ok = 1U;

    assembly.position.boot_incarnation_id = context->boot_incarnation_id;
    assembly.position.capture_epoch_id = context->safety_session_epoch_id;
    assembly.position.time_domain_id = context->time_domain_id;
    assembly.position.generation_before = 13U;
    assembly.position.generation_after = 13U;
    assembly.position.value_receipt_tag = 102U;
    assembly.position.position_raw_count = 5000;
    assembly.position.capture_time_ms = UINT64_C(92);

    assembly.motion.boot_incarnation_id = context->boot_incarnation_id;
    assembly.motion.capture_epoch_id = context->safety_session_epoch_id;
    assembly.motion.time_domain_id = context->time_domain_id;
    assembly.motion.generation_before = 15U;
    assembly.motion.generation_after = 15U;
    assembly.motion.fact_receipt_tag = 103U;
    assembly.motion.accepted_action_receipt_tag = 104U;
    assembly.motion.applied_action_receipt_tag = 105U;
    assembly.motion.actual_direction =
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    assembly.motion.actual_speed_x100 = 0U;
    assembly.motion.capture_time_ms = UINT64_C(94);
    return assembly;
}
static SafetyResultPayloadSeqlockCandidatePayload TestPayloadSeqlock_MakePayload(
    const SafetyResultPayloadSeqlockCandidateContext *context,
    uint32_t gate_epoch,
    uint32_t sample_counter,
    uint32_t frequency_hz_x1000,
    uint64_t committed_at_ms,
    uint64_t valid_until_ms)
{
    SafetyInputAssembly assembly = TestPayloadSeqlock_MakeAssembly(
        context, sample_counter, frequency_hz_x1000);
    SafetyInputSnapshot input = {0};
    SafetyResultPayloadSeqlockCandidatePayload payload = {0};

    (void)memset(&payload, 0, sizeof(payload));
    (void)memset(&input, 0, sizeof(input));
    if (Cpu2Release_CaptureU64(131U, (uint64_t)(SafetyInputSnapshot_Build(&assembly, &input)), (uint64_t)SAFETY_INPUT_SNAPSHOT_RESULT_OK) !=
        SAFETY_INPUT_SNAPSHOT_RESULT_OK) {
        return payload;
    }
    if (Cpu2Release_CaptureU64(132U, (uint64_t)(SafetyResultContent_Build(
            &input, gate_epoch, &payload.content)), (uint64_t)SAFETY_RESULT_CONTENT_RESULT_OK) !=
        SAFETY_RESULT_CONTENT_RESULT_OK) {
        (void)memset(&payload, 0, sizeof(payload));
        return payload;
    }
    payload.metadata.context = *context;
    payload.metadata.gate_epoch = gate_epoch;
    payload.metadata.content_crc32c = payload.content.content_crc32c;
    payload.metadata.content_crc32c_inverse =
        payload.content.content_crc32c_inverse;
    payload.metadata.sensor_sample_counter = sample_counter;
    payload.metadata.assembled_at_ms = input.assembled_at_ms;
    payload.metadata.committed_at_ms = committed_at_ms;
    payload.metadata.valid_until_ms = valid_until_ms;
    return payload;
}
static SafetyResultPayloadSeqlockCandidateGateObservation TestPayloadSeqlock_MakeOpenGate(
    const SafetyResultPayloadSeqlockCandidateContext *context,
    uint32_t gate_epoch,
    uint32_t sequence,
    uint64_t valid_until_ms)
{
    SafetyResultPayloadSeqlockCandidateGateObservation gate = {0};

    (void)memset(&gate, 0, sizeof(gate));
    gate.gate_state =
        (uint32_t)SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_GATE_OPEN;
    gate.gate_epoch = gate_epoch;
    gate.payload_even_sequence = sequence;
    gate.context = *context;
    gate.valid_until_ms = valid_until_ms;
    return gate;
}
static SafetyResultPayloadSeqlockCandidateReadObservation TestPayloadSeqlock_MakeReadObservation(
    const SafetyResultPayloadSeqlockCandidatePayload *payload,
    uint32_t sequence,
    uint64_t now_ms)
{
    SafetyResultPayloadSeqlockCandidateReadObservation observation = {0};

    (void)memset(&observation, 0, sizeof(observation));
    observation.gate_before = TestPayloadSeqlock_MakeOpenGate(
        &payload->metadata.context,
        payload->metadata.gate_epoch,
        sequence,
        payload->metadata.valid_until_ms);
    observation.sequence_before = sequence;
    observation.payload_snapshot = *payload;
    observation.sequence_after = sequence;
    observation.gate_after = observation.gate_before;
    observation.current_context = payload->metadata.context;
    observation.now_ms = now_ms;
    return observation;
}
static void TestPayloadSeqlock_PayloadIsZero(
    const SafetyResultPayloadSeqlockCandidatePayload *payload)
{
    Cpu2Release_CaptureBytes(0U, payload, 336U);
}
static void TestPayloadSeqlock_SlotIsZero(
    const SafetyResultPayloadSeqlockCandidateSlot *slot)
{
    Cpu2Release_CaptureBytes(1U, slot, 352U);
}
static void TestPayloadSeqlock_ExpectReadResult(
    const SafetyResultPayloadSeqlockCandidateReadObservation *observation,
    SafetyResultPayloadSeqlockCandidateResult expected_result)
{
    SafetyResultPayloadSeqlockCandidatePayload output = {0};

    (void)memset(&output, 0xA5, sizeof(output));
    (void)Cpu2Release_CaptureU64(2U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_Read(
                   observation, &output)), (uint64_t)(expected_result));
    TestPayloadSeqlock_PayloadIsZero(&output);
    return;
}
static void TestPayloadSeqlock_ExpectWriterStageAbsorbed(
    const SafetyResultPayloadSeqlockCandidateSlot *stage,
    SafetyResultPayloadSeqlockCandidateResult expected_result)
{
    SafetyResultPayloadSeqlockCandidateSlot output = {0};

    (void)memset(&output, 0xA5, sizeof(output));
    (void)Cpu2Release_CaptureU64(3U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_BeginWrite(
                   stage, &output)), (uint64_t)(expected_result));
    (void)Cpu2Release_CaptureI32(4U, (int32_t)(memcmp(&output, stage, sizeof(output))), (int32_t)(0));

    (void)memset(&output, 0xA5, sizeof(output));
    (void)Cpu2Release_CaptureU64(5U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_WritePayload(
                   stage, NULL, &output)), (uint64_t)(expected_result));
    (void)Cpu2Release_CaptureI32(6U, (int32_t)(memcmp(&output, stage, sizeof(output))), (int32_t)(0));

    (void)memset(&output, 0xA5, sizeof(output));
    (void)Cpu2Release_CaptureU64(7U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_CommitWrite(
                   stage, &output)), (uint64_t)(expected_result));
    (void)Cpu2Release_CaptureI32(8U, (int32_t)(memcmp(&output, stage, sizeof(output))), (int32_t)(0));

    output = *stage;
    (void)Cpu2Release_CaptureU64(9U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_BeginWrite(
                   &output, &output)), (uint64_t)(expected_result));
    (void)Cpu2Release_CaptureI32(10U, (int32_t)(memcmp(&output, stage, sizeof(output))), (int32_t)(0));

    output = *stage;
    (void)Cpu2Release_CaptureU64(11U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_WritePayload(
                   &output, NULL, &output)), (uint64_t)(expected_result));
    (void)Cpu2Release_CaptureI32(12U, (int32_t)(memcmp(&output, stage, sizeof(output))), (int32_t)(0));

    output = *stage;
    (void)Cpu2Release_CaptureU64(13U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_CommitWrite(
                   &output, &output)), (uint64_t)(expected_result));
    (void)Cpu2Release_CaptureI32(14U, (int32_t)(memcmp(&output, stage, sizeof(output))), (int32_t)(0));
    return;
}
static void TestPayloadSeqlock_NormalAndInPlace(void)
{
    SafetyResultPayloadSeqlockCandidateContext context =
        TestPayloadSeqlock_MakeContext(UINT64_C(0x1020304050607080));
    SafetyResultPayloadSeqlockCandidatePayload first_payload =
        TestPayloadSeqlock_MakePayload(
            &context, TEST_GATE_EPOCH, 41U, 0x12345678UL,
            UINT64_C(120), TEST_VALID_UNTIL_MS);
    SafetyResultPayloadSeqlockCandidatePayload second_payload =
        TestPayloadSeqlock_MakePayload(
            &context, TEST_GATE_EPOCH, 42U, 0x87654321UL,
            UINT64_C(130), TEST_VALID_UNTIL_MS);
    SafetyResultPayloadSeqlockCandidatePayload output = {0};
    SafetyResultPayloadSeqlockCandidateReadObservation observation = {0};
    SafetyResultPayloadSeqlockCandidateSlot slot = {0};
    SafetyResultPayloadSeqlockCandidateSlot next = {0};

    (void)Cpu2Release_CaptureU64(15U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_Init(&slot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(16U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_IsValid(&slot)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(17U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_BeginWrite(&slot, &next)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(18U, (uint64_t)(next.sequence), (uint64_t)(1U));
    (void)Cpu2Release_CaptureU64(19U, (uint64_t)(next.state), (uint64_t)((uint32_t)
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_WRITING));
    (void)Cpu2Release_CaptureU64(20U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_WritePayload(
                   &next, &first_payload, &slot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(21U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_CommitWrite(&slot, &next)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(22U, (uint64_t)(next.sequence), (uint64_t)(TEST_FIRST_SEQUENCE));
    (void)Cpu2Release_CaptureU64(23U, (uint64_t)(next.state), (uint64_t)((uint32_t)
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_COMMITTED));
    (void)Cpu2Release_CaptureU64(24U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_IsValid(&next)), (uint64_t)(0U));

    observation = TestPayloadSeqlock_MakeReadObservation(
        &next.payload, next.sequence, TEST_NOW_MS);
    (void)memset(&output, 0, sizeof(output));
    (void)Cpu2Release_CaptureU64(25U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_Read(
                   &observation, &output)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureI32(26U, (int32_t)(memcmp(&output, &first_payload, sizeof(output))), (int32_t)(0));

    slot = next;
    (void)Cpu2Release_CaptureU64(27U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_BeginWrite(&slot, &slot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(28U, (uint64_t)(slot.sequence), (uint64_t)(3U));
    (void)Cpu2Release_CaptureU64(29U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_WritePayload(
                   &slot, &second_payload, &slot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(30U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_CommitWrite(&slot, &slot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(31U, (uint64_t)(slot.sequence), (uint64_t)(TEST_SECOND_SEQUENCE));
    (void)Cpu2Release_CaptureI32(32U, (int32_t)(memcmp(&slot.payload, &second_payload,
                      sizeof(second_payload))), (int32_t)(0));
    return;
}
static void TestPayloadSeqlock_DeterministicInterleavings(void)
{
    SafetyResultPayloadSeqlockCandidateContext context =
        TestPayloadSeqlock_MakeContext(UINT64_C(0x1020304050607080));
    SafetyResultPayloadSeqlockCandidatePayload payload =
        TestPayloadSeqlock_MakePayload(
            &context, TEST_GATE_EPOCH, 41U, 0x12345678UL,
            UINT64_C(120), TEST_VALID_UNTIL_MS);
    SafetyResultPayloadSeqlockCandidateReadObservation observation =
        TestPayloadSeqlock_MakeReadObservation(
            &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);

    observation.sequence_before = 3U;
    TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_SEQUENCE_INVALID);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.sequence_before =
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL_ODD;
    TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_SEQUENCE_INVALID);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.sequence_after = TEST_SECOND_SEQUENCE;
    TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_SEQUENCE_INVALID);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.gate_after.gate_epoch++;
    TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_GATE_MISMATCH);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.gate_after.gate_state =
        (uint32_t)
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_GATE_TRIP_CLOSED;
    TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_STATE_INVALID);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.gate_before.gate_state =
        (uint32_t)
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_GATE_TRIP_CLOSED;
    TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_STATE_INVALID);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.gate_before.reserved_zero = 1U;
    TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_STATE_INVALID);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.gate_after.reserved_zero = 1U;
    TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_STATE_INVALID);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.reserved_zero_before = 1U;
    TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_STATE_INVALID);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.reserved_zero_after = 1U;
    TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_STATE_INVALID);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.gate_before.gate_state =
        (uint32_t)
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_GATE_TERMINAL_CLOSED;
    TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.gate_after.gate_state =
        (uint32_t)
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_GATE_TERMINAL_CLOSED;
    TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.sequence_before =
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL;
    TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.sequence_after =
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL;
    TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.payload_snapshot.content.content_crc32c ^= 1UL;
    observation.gate_before.gate_state =
        (uint32_t)
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_GATE_TERMINAL_CLOSED;
    (void)Cpu2Release_CaptureU64(33U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_Read(
                   &observation,
                   &observation.payload_snapshot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL));
    TestPayloadSeqlock_PayloadIsZero(
        &observation.payload_snapshot);
    return;
}
static void TestPayloadSeqlock_ContextEpochAndDeadline(void)
{
    SafetyResultPayloadSeqlockCandidateContext context =
        TestPayloadSeqlock_MakeContext(UINT64_C(0x1020304050607080));
    SafetyResultPayloadSeqlockCandidatePayload payload =
        TestPayloadSeqlock_MakePayload(
            &context, TEST_GATE_EPOCH, 41U, 0x12345678UL,
            UINT64_C(120), TEST_VALID_UNTIL_MS);
    SafetyResultPayloadSeqlockCandidatePayload second_payload =
        TestPayloadSeqlock_MakePayload(
            &context, TEST_GATE_EPOCH, 42U, 0x87654321UL,
            UINT64_C(121), TEST_VALID_UNTIL_MS);
    SafetyResultPayloadSeqlockCandidateReadObservation observation = {0};

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.current_context.safety_session_epoch_id++;
    TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_CONTEXT_MISMATCH);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.payload_snapshot.metadata.gate_epoch++;
    TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_PAYLOAD_INVALID);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.payload_snapshot.metadata.valid_until_ms++;
    TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_GATE_MISMATCH);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_VALID_UNTIL_MS);
    TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_DEADLINE_INVALID);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, UINT64_C(119));
    TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_DEADLINE_INVALID);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.payload_snapshot.metadata.content_crc32c++;
    TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_PAYLOAD_INVALID);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.payload_snapshot.content.source_input.position_raw_count++;
    TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_PAYLOAD_INVALID);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.payload_snapshot.content = second_payload.content;
    TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_PAYLOAD_INVALID);
    return;
}
static void TestPayloadSeqlock_ReadMemberAlias(void)
{
    SafetyResultPayloadSeqlockCandidateContext context =
        TestPayloadSeqlock_MakeContext(UINT64_C(0x1020304050607080));
    SafetyResultPayloadSeqlockCandidatePayload payload =
        TestPayloadSeqlock_MakePayload(
            &context, TEST_GATE_EPOCH, 41U, 0x12345678UL,
            UINT64_C(120), TEST_VALID_UNTIL_MS);
    SafetyResultPayloadSeqlockCandidateReadObservation observation = {0};

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    (void)Cpu2Release_CaptureU64(34U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_Read(
                   &observation, &observation.payload_snapshot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureI32(35U, (int32_t)(memcmp(&observation.payload_snapshot, &payload,
                      sizeof(payload))), (int32_t)(0));

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.gate_after.gate_epoch++;
    (void)Cpu2Release_CaptureU64(36U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_Read(
                   &observation, &observation.payload_snapshot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_GATE_MISMATCH));
    TestPayloadSeqlock_PayloadIsZero(
        &observation.payload_snapshot);
    return;
}
static void TestPayloadSeqlock_SessionChangeDoesNotReset(void)
{
    SafetyResultPayloadSeqlockCandidateContext first_context =
        TestPayloadSeqlock_MakeContext(UINT64_C(0x1020304050607080));
    SafetyResultPayloadSeqlockCandidateContext second_context =
        TestPayloadSeqlock_MakeContext(UINT64_C(0x1020304050607081));
    SafetyResultPayloadSeqlockCandidatePayload first_payload =
        TestPayloadSeqlock_MakePayload(
            &first_context, TEST_GATE_EPOCH, 41U, 0x12345678UL,
            UINT64_C(120), TEST_VALID_UNTIL_MS);
    SafetyResultPayloadSeqlockCandidatePayload second_payload =
        TestPayloadSeqlock_MakePayload(
            &second_context, TEST_GATE_EPOCH + 1U, 1U, 0x87654321UL,
            UINT64_C(130), TEST_VALID_UNTIL_MS);
    SafetyResultPayloadSeqlockCandidatePayload output = {0};
    SafetyResultPayloadSeqlockCandidateReadObservation observation = {0};
    SafetyResultPayloadSeqlockCandidateSlot slot = {0};

    (void)Cpu2Release_CaptureU64(37U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_Init(&slot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(38U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_BeginWrite(&slot, &slot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(39U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_WritePayload(
                   &slot, &first_payload, &slot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(40U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_CommitWrite(&slot, &slot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(41U, (uint64_t)(slot.sequence), (uint64_t)(TEST_FIRST_SEQUENCE));

    (void)Cpu2Release_CaptureU64(42U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_BeginWrite(&slot, &slot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(43U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_WritePayload(
                   &slot, &second_payload, &slot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(44U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_CommitWrite(&slot, &slot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(45U, (uint64_t)(slot.sequence), (uint64_t)(TEST_SECOND_SEQUENCE));

    observation = TestPayloadSeqlock_MakeReadObservation(
        &slot.payload, slot.sequence, TEST_NOW_MS);
    (void)Cpu2Release_CaptureU64(46U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_Read(
                   &observation, &output)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    observation.current_context = first_context;
    TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_CONTEXT_MISMATCH);
    return;
}
static void TestPayloadSeqlock_BoundaryAndTerminalAbsorption(void)
{
    SafetyResultPayloadSeqlockCandidateContext context =
        TestPayloadSeqlock_MakeContext(UINT64_C(0x1020304050607080));
    SafetyResultPayloadSeqlockCandidatePayload payload =
        TestPayloadSeqlock_MakePayload(
            &context, TEST_GATE_EPOCH, 41U, 0x12345678UL,
            UINT64_C(120), TEST_VALID_UNTIL_MS);
    SafetyResultPayloadSeqlockCandidateSlot slot = {0};
    SafetyResultPayloadSeqlockCandidateSlot terminal = {0};
    SafetyResultPayloadSeqlockCandidateSlot output = {0};

    (void)Cpu2Release_CaptureU64(47U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_Init(&slot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    slot.state =
        (uint32_t)SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_COMMITTED;
    slot.sequence =
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_MAX_NORMAL - 2U;
    slot.payload = payload;
    (void)Cpu2Release_CaptureU64(48U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_IsValid(&slot)), (uint64_t)(0U));

    (void)Cpu2Release_CaptureU64(49U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_BeginWrite(&slot, &slot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(50U, (uint64_t)(slot.sequence), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_MAX_NORMAL - 1U));
    (void)Cpu2Release_CaptureU64(51U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_WritePayload(
                   &slot, &payload, &slot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(52U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_CommitWrite(&slot, &slot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(53U, (uint64_t)(slot.sequence), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_MAX_NORMAL));

    (void)Cpu2Release_CaptureU64(54U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_BeginWrite(
                   &slot, &terminal)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINATING));
    (void)Cpu2Release_CaptureU64(55U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_IsValid(&terminal)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(56U, (uint64_t)(terminal.sequence), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL_ODD));
    (void)Cpu2Release_CaptureU64(57U, (uint64_t)(terminal.state), (uint64_t)((uint32_t)
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINATING));
    (void)Cpu2Release_CaptureI32(58U, (int32_t)(memcmp(&terminal.payload, &payload, sizeof(payload))), (int32_t)(0));
    TestPayloadSeqlock_ExpectWriterStageAbsorbed(
                   &terminal,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINATING);

    (void)Cpu2Release_CaptureU64(59U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_InvalidateTerminal(
                   &terminal, &terminal)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINATING));
    (void)Cpu2Release_CaptureU64(60U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_IsValid(&terminal)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(61U, (uint64_t)(terminal.sequence), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL_ODD));
    (void)Cpu2Release_CaptureU64(62U, (uint64_t)(terminal.state), (uint64_t)((uint32_t)
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINAL_CLEAR_READY));
    TestPayloadSeqlock_PayloadIsZero(&terminal.payload);
    TestPayloadSeqlock_ExpectWriterStageAbsorbed(
                   &terminal,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINATING);

    (void)Cpu2Release_CaptureU64(63U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_InvalidateTerminal(
                   &terminal, &terminal)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL));
    (void)Cpu2Release_CaptureU64(64U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_IsValid(&terminal)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(65U, (uint64_t)(terminal.sequence), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL));
    (void)Cpu2Release_CaptureU64(66U, (uint64_t)(terminal.state), (uint64_t)((uint32_t)
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINAL));
    TestPayloadSeqlock_PayloadIsZero(&terminal.payload);
    TestPayloadSeqlock_ExpectWriterStageAbsorbed(
                   &terminal,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL);

    (void)Cpu2Release_CaptureU64(67U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_InvalidateTerminal(
                   &terminal, &output)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL));
    (void)Cpu2Release_CaptureI32(68U, (int32_t)(memcmp(&output, &terminal, sizeof(output))), (int32_t)(0));
    return;
}
static void TestPayloadSeqlock_CorruptSlotTerminalInvalidation(void)
{
    SafetyResultPayloadSeqlockCandidateContext context =
        TestPayloadSeqlock_MakeContext(UINT64_C(0x1020304050607080));
    SafetyResultPayloadSeqlockCandidatePayload payload =
        TestPayloadSeqlock_MakePayload(
            &context, TEST_GATE_EPOCH, 41U, 0x12345678UL,
            UINT64_C(120), TEST_VALID_UNTIL_MS);
    SafetyResultPayloadSeqlockCandidateSlot slot = {0};

    (void)Cpu2Release_CaptureU64(69U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_Init(&slot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    slot.schema_version = 0U;
    slot.struct_size = 0U;
    slot.state = UINT32_MAX;
    slot.sequence = 5U;
    slot.payload = payload;
    (void)Cpu2Release_CaptureU64(70U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_IsValid(&slot)), (uint64_t)(0U));

    (void)Cpu2Release_CaptureU64(71U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_InvalidateTerminal(
                   &slot, &slot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINATING));
    (void)Cpu2Release_CaptureU64(72U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_IsValid(&slot)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(73U, (uint64_t)(slot.schema_version), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SCHEMA_VERSION));
    (void)Cpu2Release_CaptureU64(74U, (uint64_t)(slot.struct_size), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SLOT_SIZE));
    (void)Cpu2Release_CaptureU64(75U, (uint64_t)(slot.state), (uint64_t)((uint32_t)
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINATING));
    (void)Cpu2Release_CaptureU64(76U, (uint64_t)(slot.sequence), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL_ODD));
    (void)Cpu2Release_CaptureI32(77U, (int32_t)(memcmp(&slot.payload, &payload, sizeof(payload))), (int32_t)(0));

    (void)Cpu2Release_CaptureU64(78U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_InvalidateTerminal(
                   &slot, &slot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINATING));
    (void)Cpu2Release_CaptureU64(79U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_IsValid(&slot)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(80U, (uint64_t)(slot.state), (uint64_t)((uint32_t)
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINAL_CLEAR_READY));
    (void)Cpu2Release_CaptureU64(81U, (uint64_t)(slot.sequence), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL_ODD));
    TestPayloadSeqlock_PayloadIsZero(&slot.payload);

    (void)Cpu2Release_CaptureU64(82U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_InvalidateTerminal(
                   &slot, &slot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL));
    (void)Cpu2Release_CaptureU64(83U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_IsValid(&slot)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(84U, (uint64_t)(slot.state), (uint64_t)((uint32_t)
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINAL));
    (void)Cpu2Release_CaptureU64(85U, (uint64_t)(slot.sequence), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL));
    TestPayloadSeqlock_PayloadIsZero(&slot.payload);
    return;
}
static void TestPayloadSeqlock_CorruptTerminalAbsorption(void)
{
    SafetyResultPayloadSeqlockCandidateContext context =
        TestPayloadSeqlock_MakeContext(UINT64_C(0x1020304050607080));
    SafetyResultPayloadSeqlockCandidatePayload payload =
        TestPayloadSeqlock_MakePayload(
            &context, TEST_GATE_EPOCH, 41U, 0x12345678UL,
            UINT64_C(120), TEST_VALID_UNTIL_MS);
    SafetyResultPayloadSeqlockCandidateSlot damaged = {0};
    SafetyResultPayloadSeqlockCandidateSlot output = {0};

    (void)memset(&damaged, 0, sizeof(damaged));
    damaged.state =
        (uint32_t)SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINAL;
    damaged.payload = payload;

    (void)Cpu2Release_CaptureU64(86U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_BeginWrite(
                   &damaged, &output)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL));
    (void)Cpu2Release_CaptureU64(87U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_IsValid(&output)), (uint64_t)(0U));
    TestPayloadSeqlock_PayloadIsZero(&output.payload);

    (void)memset(&damaged, 0, sizeof(damaged));
    damaged.sequence =
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL;
    damaged.payload = payload;
    (void)Cpu2Release_CaptureU64(88U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_WritePayload(
                   &damaged, NULL, &output)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL));
    (void)Cpu2Release_CaptureU64(89U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_IsValid(&output)), (uint64_t)(0U));

    (void)memset(&damaged, 0, sizeof(damaged));
    damaged.state =
        (uint32_t)SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINAL;
    damaged.payload = payload;
    (void)Cpu2Release_CaptureU64(90U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_CommitWrite(
                   &damaged, &output)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL));
    (void)Cpu2Release_CaptureU64(91U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_IsValid(&output)), (uint64_t)(0U));

    (void)memset(&damaged, 0, sizeof(damaged));
    damaged.state =
        (uint32_t)SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINATING;
    damaged.sequence =
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL;
    damaged.payload = payload;
    (void)Cpu2Release_CaptureU64(92U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_BeginWrite(
                   &damaged, &output)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL));
    (void)Cpu2Release_CaptureU64(93U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_IsValid(&output)), (uint64_t)(0U));
    TestPayloadSeqlock_PayloadIsZero(&output.payload);

    (void)memset(&damaged, 0, sizeof(damaged));
    damaged.sequence =
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL;
    damaged.payload = payload;
    (void)Cpu2Release_CaptureU64(94U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_InvalidateTerminal(
                   &damaged, &damaged)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL));
    (void)Cpu2Release_CaptureU64(95U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_IsValid(&damaged)), (uint64_t)(0U));
    TestPayloadSeqlock_PayloadIsZero(&damaged.payload);
    return;
}
static void TestPayloadSeqlock_CorruptTerminatingAbsorption(void)
{
    SafetyResultPayloadSeqlockCandidateContext context =
        TestPayloadSeqlock_MakeContext(UINT64_C(0x1020304050607080));
    SafetyResultPayloadSeqlockCandidatePayload payload =
        TestPayloadSeqlock_MakePayload(
            &context, TEST_GATE_EPOCH, 41U, 0x12345678UL,
            UINT64_C(120), TEST_VALID_UNTIL_MS);
    SafetyResultPayloadSeqlockCandidateSlot damaged = {0};
    SafetyResultPayloadSeqlockCandidateSlot output = {0};

    (void)memset(&damaged, 0, sizeof(damaged));
    damaged.state =
        (uint32_t)SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINATING;
    damaged.payload = payload;
    (void)Cpu2Release_CaptureU64(96U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_BeginWrite(
                   &damaged, &output)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINATING));
    (void)Cpu2Release_CaptureU64(97U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_IsValid(&output)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(98U, (uint64_t)(output.state), (uint64_t)((uint32_t)
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINATING));
    (void)Cpu2Release_CaptureI32(99U, (int32_t)(memcmp(&output.payload, &payload, sizeof(payload))), (int32_t)(0));

    (void)memset(&damaged, 0, sizeof(damaged));
    damaged.sequence =
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL_ODD;
    damaged.payload = payload;
    (void)Cpu2Release_CaptureU64(100U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_WritePayload(
                   &damaged, NULL, &output)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINATING));
    (void)Cpu2Release_CaptureU64(101U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_IsValid(&output)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(102U, (uint64_t)(output.state), (uint64_t)((uint32_t)
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINATING));
    (void)Cpu2Release_CaptureI32(103U, (int32_t)(memcmp(&output.payload, &payload, sizeof(payload))), (int32_t)(0));

    (void)memset(&damaged, 0, sizeof(damaged));
    damaged.state =
        (uint32_t)
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINAL_CLEAR_READY;
    damaged.payload = payload;
    (void)Cpu2Release_CaptureU64(104U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_CommitWrite(
                   &damaged, &output)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINATING));
    (void)Cpu2Release_CaptureU64(105U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_IsValid(&output)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(106U, (uint64_t)(output.state), (uint64_t)((uint32_t)
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINAL_CLEAR_READY));
    TestPayloadSeqlock_PayloadIsZero(&output.payload);
    return;
}
static void TestPayloadSeqlock_FailureOutputsClear(void)
{
    SafetyResultPayloadSeqlockCandidateContext context =
        TestPayloadSeqlock_MakeContext(UINT64_C(0x1020304050607080));
    SafetyResultPayloadSeqlockCandidatePayload payload =
        TestPayloadSeqlock_MakePayload(
            &context, TEST_GATE_EPOCH, 41U, 0x12345678UL,
            UINT64_C(120), TEST_VALID_UNTIL_MS);
    SafetyResultPayloadSeqlockCandidatePayload read_output = {0};
    SafetyResultPayloadSeqlockCandidateSlot slot = {0};
    SafetyResultPayloadSeqlockCandidateSlot output = {0};

    (void)Cpu2Release_CaptureU64(107U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_Init(&slot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    (void)memset(&output, 0xA5, sizeof(output));
    (void)Cpu2Release_CaptureU64(108U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_CommitWrite(
                   &slot, &output)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_STATE_INVALID));
    TestPayloadSeqlock_SlotIsZero(&output);

    (void)Cpu2Release_CaptureU64(109U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_CommitWrite(
                   &slot, &slot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_STATE_INVALID));
    TestPayloadSeqlock_SlotIsZero(&slot);

    (void)Cpu2Release_CaptureU64(110U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_Init(&slot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(111U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_BeginWrite(&slot, &slot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    slot.payload = payload;
    slot.payload.metadata.content_crc32c_inverse++;
    (void)Cpu2Release_CaptureU64(112U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_WritePayload(
                   &slot, &slot.payload, &slot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_PAYLOAD_INVALID));
    TestPayloadSeqlock_SlotIsZero(&slot);

    (void)memset(&read_output, 0xA5, sizeof(read_output));
    (void)Cpu2Release_CaptureU64(113U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_Read(
                   NULL, &read_output)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_INVALID_ARGUMENT));
    TestPayloadSeqlock_PayloadIsZero(&read_output);
    return;
}
static void TestPayloadSeqlock_PrepareResultDifferential(void)
{
    SafetyResultPayloadSeqlockCandidateContext context =
        TestPayloadSeqlock_MakeContext(UINT64_C(8));
    SafetyResultPayloadSeqlockCandidatePayload original =
        TestPayloadSeqlock_MakePayload(&context, TEST_GATE_EPOCH, 42U,
                                      100000U, TEST_NOW_MS, TEST_VALID_UNTIL_MS);
    SafetyResultPayloadSeqlockCandidateSlot empty = {0};
    SafetyResultPayloadSeqlockCandidateSlot committed = {0};
    SafetyResultPayloadSeqlockCandidateSlot actual = {0};

    (void)Cpu2Release_CaptureU64(114U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_Init(&empty)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(115U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_BeginWrite(&empty, &committed)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(116U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_WritePayload(&committed, &original, &committed)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(117U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_CommitWrite(&committed, &committed)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));

    actual = committed;
    (void)Cpu2Release_CaptureU64(122U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_PrepareResult(
                   &actual, &actual.payload.metadata.context, &actual.payload.content,
                   TEST_NOW_MS, TEST_VALID_UNTIL_MS, &actual)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(123U, (uint64_t)(actual.sequence), (uint64_t)(TEST_SECOND_SEQUENCE));
    (void)Cpu2Release_CaptureU64(124U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_IsValid(&actual)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(125U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_PrepareResult(
                   &empty, &context, &original.content, TEST_NOW_MS, TEST_VALID_UNTIL_MS, NULL)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Release_CaptureU64(126U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_PrepareResult(
                   NULL, &context, &original.content, TEST_NOW_MS, TEST_VALID_UNTIL_MS, &actual)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_INVALID_ARGUMENT));
    TestPayloadSeqlock_SlotIsZero(&actual);
    (void)Cpu2Release_CaptureU64(127U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_PrepareResult(
                   &empty, NULL, &original.content, TEST_NOW_MS, TEST_VALID_UNTIL_MS, &actual)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_INVALID_ARGUMENT));
    TestPayloadSeqlock_SlotIsZero(&actual);
    (void)Cpu2Release_CaptureU64(128U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_PrepareResult(
                   &empty, &context, NULL, TEST_NOW_MS, TEST_VALID_UNTIL_MS, &actual)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_INVALID_ARGUMENT));
    TestPayloadSeqlock_SlotIsZero(&actual);
    committed.sequence = SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_MAX_NORMAL;
    (void)Cpu2Release_CaptureU64(129U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_PrepareResult(
                   &committed, NULL, NULL, 0U, 0U, &actual)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINATING));
    committed.sequence = SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL;
    (void)Cpu2Release_CaptureU64(130U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_PrepareResult(
                   &committed, NULL, NULL, 0U, 0U, &actual)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL));
    return;
}
static void TestPayloadSeqlock_PrepareResultMatrix(uint32_t variant, size_t stage)
{
    const uint64_t times[8] = {
        UINT64_C(0), UINT64_C(80), UINT64_C(99), UINT64_C(100),
        UINT64_C(140), UINT64_C(199), UINT64_C(200), UINT64_MAX
    };
    SafetyResultPayloadSeqlockCandidateContext context =
        TestPayloadSeqlock_MakeContext(UINT64_C(8));
    SafetyResultPayloadSeqlockCandidatePayload original =
        TestPayloadSeqlock_MakePayload(&context, TEST_GATE_EPOCH, 42U,
                                      100000U, TEST_NOW_MS, TEST_VALID_UNTIL_MS);
    SafetyResultPayloadSeqlockCandidateSlot empty = {0};
    SafetyResultPayloadSeqlockCandidateSlot committed = {0};
    SafetyResultPayloadSeqlockCandidateSlot slot = {0};
    SafetyResultPayloadSeqlockCandidateSlot expected = {0};
    SafetyResultPayloadSeqlockCandidateSlot actual = {0};
    SafetyResultPayloadSeqlockCandidatePayload payload = {0};
    SafetyResultPayloadSeqlockCandidateResult expected_result = {0};
    SafetyResultPayloadSeqlockCandidateResult actual_result = {0};
    size_t commit_index;
    size_t deadline_index;

    (void)Cpu2Release_CaptureU64(114U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_Init(&empty)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(115U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_BeginWrite(&empty, &committed)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(116U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_WritePayload(&committed, &original, &committed)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(117U, (uint64_t)(SafetyResultPayloadSeqlockCandidate_CommitWrite(&committed, &committed)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK));

            for (commit_index = 0U; commit_index < 8U; commit_index++) {
                for (deadline_index = 0U; deadline_index < 8U; deadline_index++) {
                    payload = original;
                    if ((variant & 1U) != 0U) { payload.metadata.context.config_generation++; }
                    if ((variant & 2U) != 0U) { payload.metadata.context.reserved_zero = 1U; }
                    if ((variant & 4U) != 0U) { payload.content.content_crc32c ^= 1U; }
                    if ((variant & 8U) != 0U) { payload.content.source_input.sensor_sample_counter++; }
                    payload.metadata.content_crc32c = payload.content.content_crc32c;
                    payload.metadata.sensor_sample_counter = payload.content.source_input.sensor_sample_counter;
                    payload.metadata.committed_at_ms = times[commit_index];
                    payload.metadata.valid_until_ms = times[deadline_index];
                    slot = (stage == 0U) ? empty : committed;
                    if (stage == 2U) { slot.state = (uint32_t)SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_WRITING; slot.sequence = 3U; }
                    if (stage == 3U) { slot.state = (uint32_t)SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_PAYLOAD_READY; slot.sequence = 3U; }
                    if (stage == 4U) { slot.sequence = SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_MAX_NORMAL; }
                    if (stage == 5U) { slot.sequence = SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL; }
                    if (stage == 6U) { slot.schema_version = 0U; }
                    if (stage == 7U) { slot.payload.content.source_input.sensor_sample_counter++; }
                    expected_result = SafetyResultPayloadSeqlockCandidate_BeginWrite(&slot, &expected);
                    if (expected_result == SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK) {
                        expected_result = SafetyResultPayloadSeqlockCandidate_WritePayload(&expected, &payload, &expected);
                    }
                    if (expected_result == SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK) {
                        expected_result = SafetyResultPayloadSeqlockCandidate_CommitWrite(&expected, &expected);
                    }
                    actual_result = SafetyResultPayloadSeqlockCandidate_PrepareResult(
                        &slot, &payload.metadata.context, &payload.content,
                        times[commit_index], times[deadline_index], &actual);
                    (void)Cpu2Release_CaptureU64(118U, (uint64_t)(actual_result), (uint64_t)(expected_result));
                    (void)Cpu2Release_CaptureI32(119U, (int32_t)(memcmp(&actual, &expected, sizeof(actual))), (int32_t)(0));
                    actual = slot;
                    actual_result = SafetyResultPayloadSeqlockCandidate_PrepareResult(
                        &actual, &payload.metadata.context, &payload.content,
                        times[commit_index], times[deadline_index], &actual);
                    (void)Cpu2Release_CaptureU64(120U, (uint64_t)(actual_result), (uint64_t)(expected_result));
                    (void)Cpu2Release_CaptureI32(121U, (int32_t)(memcmp(&actual, &expected, sizeof(actual))), (int32_t)(0));
                }
            }
        
    return;
}
static void TestPayloadSeqlock_Layout(void)
{

    (void)Cpu2Release_CaptureU64(133U, (uint64_t)(sizeof(SafetyResultPayloadSeqlockCandidateMetadata)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_METADATA_SIZE));
    (void)Cpu2Release_CaptureU64(134U, (uint64_t)(sizeof(SafetyResultPayloadSeqlockCandidatePayload)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_PAYLOAD_SIZE));
    (void)Cpu2Release_CaptureU64(135U, (uint64_t)(sizeof(SafetyResultPayloadSeqlockCandidateSlot)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SLOT_SIZE));
    (void)Cpu2Release_CaptureU64(136U, (uint64_t)(sizeof(SafetyResultPayloadSeqlockCandidateReadObservation)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_OBSERVATION_SIZE));
    (void)Cpu2Release_CaptureU64(137U, (uint64_t)(offsetof(SafetyResultPayloadSeqlockCandidateSlot, payload)), (uint64_t)(16UL));
    (void)Cpu2Release_CaptureU64(138U, (uint64_t)(offsetof(
                   SafetyResultPayloadSeqlockCandidatePayload,
                   content)), (uint64_t)(SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_METADATA_SIZE));

    return;
}
static void TestPayloadSeqlock_IndependentGolden(void)
{
    SafetyResultPayloadSeqlockCandidateContext context = TestPayloadSeqlock_MakeContext(UINT64_C(8));
    SafetyResultPayloadSeqlockCandidatePayload payload = TestPayloadSeqlock_MakePayload(&context, 7U, 42U, 100000U, UINT64_C(140), UINT64_C(200));
    (void)Cpu2Release_CaptureU64(139U, (uint64_t)(payload.content.source_input.content_crc32c), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(140U, (uint64_t)(payload.content.source_input.content_crc32c_inverse), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(141U, (uint64_t)(payload.content.content_crc32c), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(142U, (uint64_t)(payload.content.content_crc32c_inverse), (uint64_t)(0U));
    return;
}
Cpu2ReleaseObservation Cpu2Release_Case_001(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_NormalAndInPlace();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_002(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_DeterministicInterleavings();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_003(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_ContextEpochAndDeadline();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_004(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_ReadMemberAlias();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_005(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_SessionChangeDoesNotReset();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_006(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_BoundaryAndTerminalAbsorption();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_007(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_CorruptSlotTerminalInvalidation();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_008(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_CorruptTerminalAbsorption();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_009(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_CorruptTerminatingAbsorption();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_010(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_FailureOutputsClear();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_011(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(0, 0);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_012(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(0, 1);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_013(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(0, 2);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_014(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(0, 3);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_015(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(0, 4);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_016(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(0, 5);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_017(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(0, 6);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_018(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(0, 7);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_019(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(1, 0);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_020(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(1, 1);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_021(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(1, 2);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_022(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(1, 3);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_023(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(1, 4);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_024(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(1, 5);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_025(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(1, 6);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_026(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(1, 7);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_027(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(2, 0);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_028(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(2, 1);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_029(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(2, 2);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_030(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(2, 3);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_031(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(2, 4);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_032(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(2, 5);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_033(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(2, 6);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_034(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(2, 7);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_035(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(3, 0);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_036(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(3, 1);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_037(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(3, 2);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_038(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(3, 3);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_039(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(3, 4);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_040(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(3, 5);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_041(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(3, 6);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_042(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(3, 7);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_043(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(4, 0);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_044(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(4, 1);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_045(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(4, 2);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_046(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(4, 3);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_047(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(4, 4);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_048(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(4, 5);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_049(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(4, 6);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_050(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(4, 7);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_051(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(5, 0);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_052(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(5, 1);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_053(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(5, 2);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_054(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(5, 3);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_055(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(5, 4);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_056(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(5, 5);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_057(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(5, 6);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_058(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(5, 7);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_059(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(6, 0);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_060(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(6, 1);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_061(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(6, 2);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_062(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(6, 3);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_063(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(6, 4);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_064(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(6, 5);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_065(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(6, 6);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_066(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(6, 7);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_067(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(7, 0);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_068(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(7, 1);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_069(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(7, 2);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_070(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(7, 3);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_071(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(7, 4);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_072(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(7, 5);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_073(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(7, 6);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_074(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(7, 7);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_075(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(8, 0);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_076(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(8, 1);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_077(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(8, 2);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_078(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(8, 3);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_079(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(8, 4);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_080(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(8, 5);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_081(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(8, 6);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_082(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(8, 7);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_083(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(9, 0);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_084(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(9, 1);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_085(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(9, 2);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_086(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(9, 3);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_087(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(9, 4);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_088(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(9, 5);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_089(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(9, 6);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_090(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(9, 7);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_091(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(10, 0);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_092(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(10, 1);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_093(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(10, 2);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_094(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(10, 3);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_095(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(10, 4);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_096(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(10, 5);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_097(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(10, 6);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_098(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(10, 7);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_099(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(11, 0);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_100(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(11, 1);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_101(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(11, 2);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_102(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(11, 3);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_103(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(11, 4);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_104(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(11, 5);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_105(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(11, 6);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_106(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(11, 7);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_107(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(12, 0);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_108(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(12, 1);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_109(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(12, 2);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_110(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(12, 3);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_111(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(12, 4);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_112(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(12, 5);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_113(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(12, 6);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_114(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(12, 7);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_115(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(13, 0);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_116(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(13, 1);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_117(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(13, 2);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_118(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(13, 3);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_119(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(13, 4);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_120(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(13, 5);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_121(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(13, 6);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_122(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(13, 7);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_123(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(14, 0);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_124(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(14, 1);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_125(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(14, 2);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_126(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(14, 3);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_127(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(14, 4);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_128(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(14, 5);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_129(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(14, 6);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_130(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(14, 7);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_131(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(15, 0);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_132(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(15, 1);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_133(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(15, 2);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_134(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(15, 3);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_135(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(15, 4);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_136(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(15, 5);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_137(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(15, 6);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_138(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultMatrix(15, 7);
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_139(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_PrepareResultDifferential();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_140(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_Layout();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_141(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestPayloadSeqlock_IndependentGolden();
    return observed;
}
