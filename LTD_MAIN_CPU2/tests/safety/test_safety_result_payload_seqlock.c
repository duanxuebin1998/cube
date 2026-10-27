/*
 * 测试职责：验证 host-only 结果 payload seqlock 的写入顺序、读取交错和终止边界。
 * 执行边界：仅使用固定内存值，不接产品运行态、原子指令、内存屏障或 MCU 外设。
 */
#include "safety_result_payload_seqlock_candidate.h"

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
    } while (0)

#define TEST_GATE_EPOCH 7UL
#define TEST_FIRST_SEQUENCE 2UL
#define TEST_SECOND_SEQUENCE 4UL
#define TEST_NOW_MS UINT64_C(140)
#define TEST_VALID_UNTIL_MS UINT64_C(200)

/* 生成一份非保留的固定 reader 身份。 */
static SafetyResultPayloadSeqlockCandidateContext TestPayloadSeqlock_MakeContext(
    uint64_t session_epoch)
{
    SafetyResultPayloadSeqlockCandidateContext context;

    context.boot_incarnation_id = UINT64_C(0x1122334455667788);
    context.safety_session_epoch_id = session_epoch;
    context.time_domain_id = 3U;
    context.config_generation = 7U;
    context.config_crc32c = 0x89ABCDEFUL;
    context.reserved_zero = 0U;
    return context;
}

/* 生成满足复合输入约束且与 reader 身份一致的固定测试输入。 */
static SafetyInputAssembly TestPayloadSeqlock_MakeAssembly(
    const SafetyResultPayloadSeqlockCandidateContext *context,
    uint32_t sample_counter,
    uint32_t frequency_hz_x1000)
{
    SafetyInputAssembly assembly;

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

/* 生成满足完整 content、身份和半开期限关系的固定 payload。 */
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
    SafetyInputSnapshot input;
    SafetyResultPayloadSeqlockCandidatePayload payload;

    (void)memset(&payload, 0, sizeof(payload));
    (void)memset(&input, 0, sizeof(input));
    if (SafetyInputSnapshot_Build(&assembly, &input) !=
        SAFETY_INPUT_SNAPSHOT_RESULT_OK) {
        return payload;
    }
    if (SafetyResultContent_Build(
            &input, gate_epoch, &payload.content) !=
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

/* 生成与指定 payload 提交一致的 OPEN 门观测。 */
static SafetyResultPayloadSeqlockCandidateGateObservation
TestPayloadSeqlock_MakeOpenGate(
    const SafetyResultPayloadSeqlockCandidateContext *context,
    uint32_t gate_epoch,
    uint32_t sequence,
    uint64_t valid_until_ms)
{
    SafetyResultPayloadSeqlockCandidateGateObservation gate;

    (void)memset(&gate, 0, sizeof(gate));
    gate.gate_state =
        (uint32_t)SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_GATE_OPEN;
    gate.gate_epoch = gate_epoch;
    gate.payload_even_sequence = sequence;
    gate.context = *context;
    gate.valid_until_ms = valid_until_ms;
    return gate;
}

/* 按固定五步顺序生成一份无交错的成功观测。 */
static SafetyResultPayloadSeqlockCandidateReadObservation
TestPayloadSeqlock_MakeReadObservation(
    const SafetyResultPayloadSeqlockCandidatePayload *payload,
    uint32_t sequence,
    uint64_t now_ms)
{
    SafetyResultPayloadSeqlockCandidateReadObservation observation;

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

/* 检查失败 reader 是否把全部 payload 字节清零。 */
static bool TestPayloadSeqlock_PayloadIsZero(
    const SafetyResultPayloadSeqlockCandidatePayload *payload)
{
    const uint8_t *bytes = (const uint8_t *)payload;
    size_t index;

    for (index = 0U; index < sizeof(*payload); index++) {
        if (bytes[index] != 0U) {
            return false;
        }
    }
    return true;
}

/* 检查失败 writer 是否把全部槽字节清零。 */
static bool TestPayloadSeqlock_SlotIsZero(
    const SafetyResultPayloadSeqlockCandidateSlot *slot)
{
    const uint8_t *bytes = (const uint8_t *)slot;
    size_t index;

    for (index = 0U; index < sizeof(*slot); index++) {
        if (bytes[index] != 0U) {
            return false;
        }
    }
    return true;
}

/* 执行一次期望失败的读取，并验证结果码和失败清零。 */
static uint32_t TestPayloadSeqlock_ExpectReadResult(
    const SafetyResultPayloadSeqlockCandidateReadObservation *observation,
    SafetyResultPayloadSeqlockCandidateResult expected_result)
{
    SafetyResultPayloadSeqlockCandidatePayload output;

    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_Read(
                   observation, &output) == expected_result);
    TEST_CHECK(TestPayloadSeqlock_PayloadIsZero(&output));
    return 0U;
}

/*
 * 函数用途：验证普通 writer API 对指定终止阶段保持吸收。
 * 调用场景：分别复核独立输出和原地输出的 Begin、Write、Commit。
 * 关键约束：Write 使用空 payload，证明终止阶段不会读取该无关输入。
 */
static uint32_t TestPayloadSeqlock_ExpectWriterStageAbsorbed(
    const SafetyResultPayloadSeqlockCandidateSlot *stage,
    SafetyResultPayloadSeqlockCandidateResult expected_result)
{
    SafetyResultPayloadSeqlockCandidateSlot output;

    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_BeginWrite(
                   stage, &output) == expected_result);
    TEST_CHECK(memcmp(&output, stage, sizeof(output)) == 0);

    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_WritePayload(
                   stage, NULL, &output) == expected_result);
    TEST_CHECK(memcmp(&output, stage, sizeof(output)) == 0);

    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_CommitWrite(
                   stage, &output) == expected_result);
    TEST_CHECK(memcmp(&output, stage, sizeof(output)) == 0);

    output = *stage;
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_BeginWrite(
                   &output, &output) == expected_result);
    TEST_CHECK(memcmp(&output, stage, sizeof(output)) == 0);

    output = *stage;
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_WritePayload(
                   &output, NULL, &output) == expected_result);
    TEST_CHECK(memcmp(&output, stage, sizeof(output)) == 0);

    output = *stage;
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_CommitWrite(
                   &output, &output) == expected_result);
    TEST_CHECK(memcmp(&output, stage, sizeof(output)) == 0);
    return 0U;
}

/* 验证正常 Begin、Write、Commit、Read 以及 writer 原地更新。 */
static uint32_t TestPayloadSeqlock_NormalAndInPlace(void)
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
    SafetyResultPayloadSeqlockCandidatePayload output;
    SafetyResultPayloadSeqlockCandidateReadObservation observation;
    SafetyResultPayloadSeqlockCandidateSlot slot;
    SafetyResultPayloadSeqlockCandidateSlot next;

    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_Init(&slot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_IsValid(&slot));
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_BeginWrite(&slot, &next) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    TEST_CHECK(next.sequence == 1U);
    TEST_CHECK(next.state ==
               (uint32_t)
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_WRITING);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_WritePayload(
                   &next, &first_payload, &slot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_CommitWrite(&slot, &next) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    TEST_CHECK(next.sequence == TEST_FIRST_SEQUENCE);
    TEST_CHECK(next.state ==
               (uint32_t)
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_COMMITTED);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_IsValid(&next));

    observation = TestPayloadSeqlock_MakeReadObservation(
        &next.payload, next.sequence, TEST_NOW_MS);
    (void)memset(&output, 0, sizeof(output));
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_Read(
                   &observation, &output) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    TEST_CHECK(memcmp(&output, &first_payload, sizeof(output)) == 0);

    slot = next;
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_BeginWrite(&slot, &slot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    TEST_CHECK(slot.sequence == 3U);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_WritePayload(
                   &slot, &second_payload, &slot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_CommitWrite(&slot, &slot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    TEST_CHECK(slot.sequence == TEST_SECOND_SEQUENCE);
    TEST_CHECK(memcmp(&slot.payload, &second_payload,
                      sizeof(second_payload)) == 0);
    return 0U;
}

/* 验证写入交错、序号变化、门变化及 trip 均使 reader 失败关闭。 */
static uint32_t TestPayloadSeqlock_DeterministicInterleavings(void)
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
    TEST_CHECK(TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_SEQUENCE_INVALID) ==
               0U);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.sequence_before =
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL_ODD;
    TEST_CHECK(TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_SEQUENCE_INVALID) ==
               0U);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.sequence_after = TEST_SECOND_SEQUENCE;
    TEST_CHECK(TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_SEQUENCE_INVALID) ==
               0U);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.gate_after.gate_epoch++;
    TEST_CHECK(TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_GATE_MISMATCH) ==
               0U);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.gate_after.gate_state =
        (uint32_t)
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_GATE_TRIP_CLOSED;
    TEST_CHECK(TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_STATE_INVALID) ==
               0U);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.gate_before.gate_state =
        (uint32_t)
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_GATE_TRIP_CLOSED;
    TEST_CHECK(TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_STATE_INVALID) ==
               0U);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.gate_before.reserved_zero = 1U;
    TEST_CHECK(TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_STATE_INVALID) ==
               0U);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.gate_after.reserved_zero = 1U;
    TEST_CHECK(TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_STATE_INVALID) ==
               0U);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.reserved_zero_before = 1U;
    TEST_CHECK(TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_STATE_INVALID) ==
               0U);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.reserved_zero_after = 1U;
    TEST_CHECK(TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_STATE_INVALID) ==
               0U);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.gate_before.gate_state =
        (uint32_t)
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_GATE_TERMINAL_CLOSED;
    TEST_CHECK(TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL) ==
               0U);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.gate_after.gate_state =
        (uint32_t)
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_GATE_TERMINAL_CLOSED;
    TEST_CHECK(TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL) ==
               0U);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.sequence_before =
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL;
    TEST_CHECK(TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL) ==
               0U);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.sequence_after =
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL;
    TEST_CHECK(TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL) ==
               0U);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.payload_snapshot.content.content_crc32c ^= 1UL;
    observation.gate_before.gate_state =
        (uint32_t)
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_GATE_TERMINAL_CLOSED;
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_Read(
                   &observation,
                   &observation.payload_snapshot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL);
    TEST_CHECK(TestPayloadSeqlock_PayloadIsZero(
        &observation.payload_snapshot));
    return 0U;
}

/* 验证 context、gate epoch、期限和完整 payload 绑定的关键错配。 */
static uint32_t TestPayloadSeqlock_ContextEpochAndDeadline(void)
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
    SafetyResultPayloadSeqlockCandidateReadObservation observation;

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.current_context.safety_session_epoch_id++;
    TEST_CHECK(TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_CONTEXT_MISMATCH) ==
               0U);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.payload_snapshot.metadata.gate_epoch++;
    TEST_CHECK(TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_PAYLOAD_INVALID) ==
               0U);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.payload_snapshot.metadata.valid_until_ms++;
    TEST_CHECK(TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_GATE_MISMATCH) ==
               0U);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_VALID_UNTIL_MS);
    TEST_CHECK(TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_DEADLINE_INVALID) ==
               0U);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, UINT64_C(119));
    TEST_CHECK(TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_DEADLINE_INVALID) ==
               0U);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.payload_snapshot.metadata.content_crc32c++;
    TEST_CHECK(TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_PAYLOAD_INVALID) ==
               0U);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.payload_snapshot.content.source_input.position_raw_count++;
    TEST_CHECK(TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_PAYLOAD_INVALID) ==
               0U);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.payload_snapshot.content = second_payload.content;
    TEST_CHECK(TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_PAYLOAD_INVALID) ==
               0U);
    return 0U;
}

/*
 * 函数用途：验证 reader 输出与 observation 的 payload 成员同址。
 * 调用场景：分别执行成功读取和 gate 变化失败读取。
 * 关键约束：reader 必须完成全部输入校验后，才清零或重叠安全写入成员输出。
 */
static uint32_t TestPayloadSeqlock_ReadMemberAlias(void)
{
    SafetyResultPayloadSeqlockCandidateContext context =
        TestPayloadSeqlock_MakeContext(UINT64_C(0x1020304050607080));
    SafetyResultPayloadSeqlockCandidatePayload payload =
        TestPayloadSeqlock_MakePayload(
            &context, TEST_GATE_EPOCH, 41U, 0x12345678UL,
            UINT64_C(120), TEST_VALID_UNTIL_MS);
    SafetyResultPayloadSeqlockCandidateReadObservation observation;

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_Read(
                   &observation, &observation.payload_snapshot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    TEST_CHECK(memcmp(&observation.payload_snapshot, &payload,
                      sizeof(payload)) == 0);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &payload, TEST_FIRST_SEQUENCE, TEST_NOW_MS);
    observation.gate_after.gate_epoch++;
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_Read(
                   &observation, &observation.payload_snapshot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_GATE_MISMATCH);
    TEST_CHECK(TestPayloadSeqlock_PayloadIsZero(
        &observation.payload_snapshot));
    return 0U;
}

/* 验证 session 换代只更新 payload 身份，seqlock 序号继续单调增加。 */
static uint32_t TestPayloadSeqlock_SessionChangeDoesNotReset(void)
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
    SafetyResultPayloadSeqlockCandidatePayload output;
    SafetyResultPayloadSeqlockCandidateReadObservation observation;
    SafetyResultPayloadSeqlockCandidateSlot slot;

    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_Init(&slot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_BeginWrite(&slot, &slot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_WritePayload(
                   &slot, &first_payload, &slot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_CommitWrite(&slot, &slot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    TEST_CHECK(slot.sequence == TEST_FIRST_SEQUENCE);

    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_BeginWrite(&slot, &slot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_WritePayload(
                   &slot, &second_payload, &slot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_CommitWrite(&slot, &slot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    TEST_CHECK(slot.sequence == TEST_SECOND_SEQUENCE);

    observation = TestPayloadSeqlock_MakeReadObservation(
        &slot.payload, slot.sequence, TEST_NOW_MS);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_Read(
                   &observation, &output) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    observation.current_context = first_context;
    TEST_CHECK(TestPayloadSeqlock_ExpectReadResult(
                   &observation,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_CONTEXT_MISMATCH) ==
               0U);
    return 0U;
}

/* 验证最后普通偶数后的三阶段终止写及每个阶段的普通 writer 吸收。 */
static uint32_t TestPayloadSeqlock_BoundaryAndTerminalAbsorption(void)
{
    SafetyResultPayloadSeqlockCandidateContext context =
        TestPayloadSeqlock_MakeContext(UINT64_C(0x1020304050607080));
    SafetyResultPayloadSeqlockCandidatePayload payload =
        TestPayloadSeqlock_MakePayload(
            &context, TEST_GATE_EPOCH, 41U, 0x12345678UL,
            UINT64_C(120), TEST_VALID_UNTIL_MS);
    SafetyResultPayloadSeqlockCandidateSlot slot;
    SafetyResultPayloadSeqlockCandidateSlot terminal;
    SafetyResultPayloadSeqlockCandidateSlot output;

    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_Init(&slot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    slot.state =
        (uint32_t)SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_COMMITTED;
    slot.sequence =
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_MAX_NORMAL - 2U;
    slot.payload = payload;
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_IsValid(&slot));

    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_BeginWrite(&slot, &slot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    TEST_CHECK(slot.sequence ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_MAX_NORMAL - 1U);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_WritePayload(
                   &slot, &payload, &slot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_CommitWrite(&slot, &slot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    TEST_CHECK(slot.sequence ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_MAX_NORMAL);

    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_BeginWrite(
                   &slot, &terminal) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINATING);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_IsValid(&terminal));
    TEST_CHECK(terminal.sequence ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL_ODD);
    TEST_CHECK(terminal.state ==
               (uint32_t)
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINATING);
    TEST_CHECK(memcmp(&terminal.payload, &payload, sizeof(payload)) == 0);
    TEST_CHECK(TestPayloadSeqlock_ExpectWriterStageAbsorbed(
                   &terminal,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINATING) ==
               0U);

    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_InvalidateTerminal(
                   &terminal, &terminal) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINATING);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_IsValid(&terminal));
    TEST_CHECK(terminal.sequence ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL_ODD);
    TEST_CHECK(terminal.state ==
               (uint32_t)
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINAL_CLEAR_READY);
    TEST_CHECK(TestPayloadSeqlock_PayloadIsZero(&terminal.payload));
    TEST_CHECK(TestPayloadSeqlock_ExpectWriterStageAbsorbed(
                   &terminal,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINATING) ==
               0U);

    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_InvalidateTerminal(
                   &terminal, &terminal) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_IsValid(&terminal));
    TEST_CHECK(terminal.sequence ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL);
    TEST_CHECK(terminal.state ==
               (uint32_t)
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINAL);
    TEST_CHECK(TestPayloadSeqlock_PayloadIsZero(&terminal.payload));
    TEST_CHECK(TestPayloadSeqlock_ExpectWriterStageAbsorbed(
                   &terminal,
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL) ==
               0U);

    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_InvalidateTerminal(
                   &terminal, &output) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL);
    TEST_CHECK(memcmp(&output, &terminal, sizeof(output)) == 0);
    return 0U;
}

/*
 * 函数用途：验证损坏槽仍形成规范终止吸收态。
 * 调用场景：schema、大小、状态和序号同时损坏后连续执行三次失效写。
 * 关键约束：首步保留 payload，次步清除，末步才发布终止偶数。
 */
static uint32_t TestPayloadSeqlock_CorruptSlotTerminalInvalidation(void)
{
    SafetyResultPayloadSeqlockCandidateContext context =
        TestPayloadSeqlock_MakeContext(UINT64_C(0x1020304050607080));
    SafetyResultPayloadSeqlockCandidatePayload payload =
        TestPayloadSeqlock_MakePayload(
            &context, TEST_GATE_EPOCH, 41U, 0x12345678UL,
            UINT64_C(120), TEST_VALID_UNTIL_MS);
    SafetyResultPayloadSeqlockCandidateSlot slot;

    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_Init(&slot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    slot.schema_version = 0U;
    slot.struct_size = 0U;
    slot.state = UINT32_MAX;
    slot.sequence = 5U;
    slot.payload = payload;
    TEST_CHECK(!SafetyResultPayloadSeqlockCandidate_IsValid(&slot));

    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_InvalidateTerminal(
                   &slot, &slot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINATING);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_IsValid(&slot));
    TEST_CHECK(slot.schema_version ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SCHEMA_VERSION);
    TEST_CHECK(slot.struct_size ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SLOT_SIZE);
    TEST_CHECK(slot.state ==
               (uint32_t)
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINATING);
    TEST_CHECK(slot.sequence ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL_ODD);
    TEST_CHECK(memcmp(&slot.payload, &payload, sizeof(payload)) == 0);

    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_InvalidateTerminal(
                   &slot, &slot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINATING);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_IsValid(&slot));
    TEST_CHECK(slot.state ==
               (uint32_t)
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINAL_CLEAR_READY);
    TEST_CHECK(slot.sequence ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL_ODD);
    TEST_CHECK(TestPayloadSeqlock_PayloadIsZero(&slot.payload));

    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_InvalidateTerminal(
                   &slot, &slot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_IsValid(&slot));
    TEST_CHECK(slot.state ==
               (uint32_t)
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINAL);
    TEST_CHECK(slot.sequence ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL);
    TEST_CHECK(TestPayloadSeqlock_PayloadIsZero(&slot.payload));
    return 0U;
}

/* 验证每个 raw 终止标记在其它字段损坏时仍被规范化并吸收。 */
static uint32_t TestPayloadSeqlock_CorruptTerminalAbsorption(void)
{
    SafetyResultPayloadSeqlockCandidateContext context =
        TestPayloadSeqlock_MakeContext(UINT64_C(0x1020304050607080));
    SafetyResultPayloadSeqlockCandidatePayload payload =
        TestPayloadSeqlock_MakePayload(
            &context, TEST_GATE_EPOCH, 41U, 0x12345678UL,
            UINT64_C(120), TEST_VALID_UNTIL_MS);
    SafetyResultPayloadSeqlockCandidateSlot damaged;
    SafetyResultPayloadSeqlockCandidateSlot output;

    (void)memset(&damaged, 0, sizeof(damaged));
    damaged.state =
        (uint32_t)SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINAL;
    damaged.payload = payload;

    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_BeginWrite(
                   &damaged, &output) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_IsValid(&output));
    TEST_CHECK(TestPayloadSeqlock_PayloadIsZero(&output.payload));

    (void)memset(&damaged, 0, sizeof(damaged));
    damaged.sequence =
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL;
    damaged.payload = payload;
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_WritePayload(
                   &damaged, NULL, &output) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_IsValid(&output));

    (void)memset(&damaged, 0, sizeof(damaged));
    damaged.state =
        (uint32_t)SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINAL;
    damaged.payload = payload;
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_CommitWrite(
                   &damaged, &output) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_IsValid(&output));

    (void)memset(&damaged, 0, sizeof(damaged));
    damaged.state =
        (uint32_t)SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINATING;
    damaged.sequence =
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL;
    damaged.payload = payload;
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_BeginWrite(
                   &damaged, &output) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_IsValid(&output));
    TEST_CHECK(TestPayloadSeqlock_PayloadIsZero(&output.payload));

    (void)memset(&damaged, 0, sizeof(damaged));
    damaged.sequence =
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL;
    damaged.payload = payload;
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_InvalidateTerminal(
                   &damaged, &damaged) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_IsValid(&damaged));
    TEST_CHECK(TestPayloadSeqlock_PayloadIsZero(&damaged.payload));
    return 0U;
}

/* 验证 raw 终止奇数标记被吸收且 CLEAR_READY 阶段保持单调。 */
static uint32_t TestPayloadSeqlock_CorruptTerminatingAbsorption(void)
{
    SafetyResultPayloadSeqlockCandidateContext context =
        TestPayloadSeqlock_MakeContext(UINT64_C(0x1020304050607080));
    SafetyResultPayloadSeqlockCandidatePayload payload =
        TestPayloadSeqlock_MakePayload(
            &context, TEST_GATE_EPOCH, 41U, 0x12345678UL,
            UINT64_C(120), TEST_VALID_UNTIL_MS);
    SafetyResultPayloadSeqlockCandidateSlot damaged;
    SafetyResultPayloadSeqlockCandidateSlot output;

    (void)memset(&damaged, 0, sizeof(damaged));
    damaged.state =
        (uint32_t)SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINATING;
    damaged.payload = payload;
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_BeginWrite(
                   &damaged, &output) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINATING);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_IsValid(&output));
    TEST_CHECK(output.state ==
               (uint32_t)
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINATING);
    TEST_CHECK(memcmp(&output.payload, &payload, sizeof(payload)) == 0);

    (void)memset(&damaged, 0, sizeof(damaged));
    damaged.sequence =
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL_ODD;
    damaged.payload = payload;
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_WritePayload(
                   &damaged, NULL, &output) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINATING);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_IsValid(&output));
    TEST_CHECK(output.state ==
               (uint32_t)
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINATING);
    TEST_CHECK(memcmp(&output.payload, &payload, sizeof(payload)) == 0);

    (void)memset(&damaged, 0, sizeof(damaged));
    damaged.state =
        (uint32_t)
            SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINAL_CLEAR_READY;
    damaged.payload = payload;
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_CommitWrite(
                   &damaged, &output) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINATING);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_IsValid(&output));
    TEST_CHECK(output.state ==
               (uint32_t)
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINAL_CLEAR_READY);
    TEST_CHECK(TestPayloadSeqlock_PayloadIsZero(&output.payload));
    return 0U;
}

/* 验证 writer 和 reader 的独立失败路径都不会留下部分输出。 */
static uint32_t TestPayloadSeqlock_FailureOutputsClear(void)
{
    SafetyResultPayloadSeqlockCandidateContext context =
        TestPayloadSeqlock_MakeContext(UINT64_C(0x1020304050607080));
    SafetyResultPayloadSeqlockCandidatePayload payload =
        TestPayloadSeqlock_MakePayload(
            &context, TEST_GATE_EPOCH, 41U, 0x12345678UL,
            UINT64_C(120), TEST_VALID_UNTIL_MS);
    SafetyResultPayloadSeqlockCandidatePayload read_output;
    SafetyResultPayloadSeqlockCandidateSlot slot;
    SafetyResultPayloadSeqlockCandidateSlot output;

    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_Init(&slot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_CommitWrite(
                   &slot, &output) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_STATE_INVALID);
    TEST_CHECK(TestPayloadSeqlock_SlotIsZero(&output));

    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_CommitWrite(
                   &slot, &slot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_STATE_INVALID);
    TEST_CHECK(TestPayloadSeqlock_SlotIsZero(&slot));

    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_Init(&slot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_BeginWrite(&slot, &slot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    slot.payload = payload;
    slot.payload.metadata.content_crc32c_inverse++;
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_WritePayload(
                   &slot, &slot.payload, &slot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_PAYLOAD_INVALID);
    TEST_CHECK(TestPayloadSeqlock_SlotIsZero(&slot));

    (void)memset(&read_output, 0xA5, sizeof(read_output));
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_Read(
                   NULL, &read_output) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestPayloadSeqlock_PayloadIsZero(&read_output));
    return 0U;
}

/* 依次执行全部 seqlock 纯值候选用例；返回首个失败源码行。 */
/*
 * 函数用途：将合并后的准备事务与原显式三阶段 writer 对照。
 * 调用场景：遍历身份/内容损坏、阶段、序号耗尽以及提交/截止时间边界。
 * 关键约束：参考路径只调用改前已有接口；8192 组逐字节比对结果和槽，不推定并发原子性。
 */
static uint32_t TestPayloadSeqlock_PrepareResultDifferential(void)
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
    SafetyResultPayloadSeqlockCandidateSlot empty;
    SafetyResultPayloadSeqlockCandidateSlot committed;
    SafetyResultPayloadSeqlockCandidateSlot slot;
    SafetyResultPayloadSeqlockCandidateSlot expected;
    SafetyResultPayloadSeqlockCandidateSlot actual;
    SafetyResultPayloadSeqlockCandidatePayload payload;
    SafetyResultPayloadSeqlockCandidateResult expected_result;
    SafetyResultPayloadSeqlockCandidateResult actual_result;
    uint32_t variant;
    size_t stage;
    size_t commit_index;
    size_t deadline_index;

    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_Init(&empty) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_BeginWrite(&empty, &committed) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_WritePayload(&committed, &original, &committed) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_CommitWrite(&committed, &committed) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    for (variant = 0U; variant < 16U; variant++) {
        for (stage = 0U; stage < 8U; stage++) {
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
                    TEST_CHECK(actual_result == expected_result);
                    TEST_CHECK(memcmp(&actual, &expected, sizeof(actual)) == 0);
                    actual = slot;
                    actual_result = SafetyResultPayloadSeqlockCandidate_PrepareResult(
                        &actual, &payload.metadata.context, &payload.content,
                        times[commit_index], times[deadline_index], &actual);
                    TEST_CHECK(actual_result == expected_result);
                    TEST_CHECK(memcmp(&actual, &expected, sizeof(actual)) == 0);
                }
            }
        }
    }
    actual = committed;
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_PrepareResult(
                   &actual, &actual.payload.metadata.context, &actual.payload.content,
                   TEST_NOW_MS, TEST_VALID_UNTIL_MS, &actual) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    TEST_CHECK(actual.sequence == TEST_SECOND_SEQUENCE);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_IsValid(&actual));
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_PrepareResult(
                   &empty, &context, &original.content, TEST_NOW_MS, TEST_VALID_UNTIL_MS, NULL) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_PrepareResult(
                   NULL, &context, &original.content, TEST_NOW_MS, TEST_VALID_UNTIL_MS, &actual) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestPayloadSeqlock_SlotIsZero(&actual));
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_PrepareResult(
                   &empty, NULL, &original.content, TEST_NOW_MS, TEST_VALID_UNTIL_MS, &actual) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestPayloadSeqlock_SlotIsZero(&actual));
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_PrepareResult(
                   &empty, &context, NULL, TEST_NOW_MS, TEST_VALID_UNTIL_MS, &actual) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestPayloadSeqlock_SlotIsZero(&actual));
    committed.sequence = SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_MAX_NORMAL;
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_PrepareResult(
                   &committed, NULL, NULL, 0U, 0U, &actual) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINATING);
    committed.sequence = SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL;
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_PrepareResult(
                   &committed, NULL, NULL, 0U, 0U, &actual) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL);
    return 0U;
}

int main(void)
{
    uint32_t result;

    TEST_CHECK(sizeof(SafetyResultPayloadSeqlockCandidateMetadata) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_METADATA_SIZE);
    TEST_CHECK(sizeof(SafetyResultPayloadSeqlockCandidatePayload) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_PAYLOAD_SIZE);
    TEST_CHECK(sizeof(SafetyResultPayloadSeqlockCandidateSlot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SLOT_SIZE);
    TEST_CHECK(sizeof(SafetyResultPayloadSeqlockCandidateReadObservation) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_OBSERVATION_SIZE);
    TEST_CHECK(offsetof(SafetyResultPayloadSeqlockCandidateSlot, payload) ==
               16UL);
    TEST_CHECK(offsetof(
                   SafetyResultPayloadSeqlockCandidatePayload,
                   content) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_METADATA_SIZE);

    result = TestPayloadSeqlock_NormalAndInPlace();
    if (result == 0U) {
        result = TestPayloadSeqlock_DeterministicInterleavings();
    }
    if (result == 0U) {
        result = TestPayloadSeqlock_ContextEpochAndDeadline();
    }
    if (result == 0U) {
        result = TestPayloadSeqlock_ReadMemberAlias();
    }
    if (result == 0U) {
        result = TestPayloadSeqlock_SessionChangeDoesNotReset();
    }
    if (result == 0U) {
        result = TestPayloadSeqlock_BoundaryAndTerminalAbsorption();
    }
    if (result == 0U) {
        result = TestPayloadSeqlock_CorruptSlotTerminalInvalidation();
    }
    if (result == 0U) {
        result = TestPayloadSeqlock_CorruptTerminalAbsorption();
    }
    if (result == 0U) {
        result = TestPayloadSeqlock_CorruptTerminatingAbsorption();
    }
    if (result == 0U) {
        result = TestPayloadSeqlock_FailureOutputsClear();
    }
    if (result == 0U) {
        result = TestPayloadSeqlock_PrepareResultDifferential();
    }
    return (result == 0U) ? 0 : (int)result;
}
