/*
 * 测试职责：验证 host-only 完整结果快照组合器的双 reader 复用、跨模型绑定和失败清零。
 * 执行边界：仅使用固定内存值，不接产品入口、原子指令、内存屏障或 MCU 外设。
 */
#include "safety_result_snapshot_candidate.h"

#include "Core/sensor_safe_crc32c.h"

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

#define TEST_RESULT_SNAPSHOT_GATE_EPOCH 7UL
#define TEST_RESULT_SNAPSHOT_FIRST_SEQUENCE 2UL
#define TEST_RESULT_SNAPSHOT_SECOND_SEQUENCE 4UL
#define TEST_RESULT_SNAPSHOT_CRC_BYTE_COUNT 124UL
#define TEST_RESULT_SNAPSHOT_COMMITTED_AT_MS UINT64_C(1120)
#define TEST_RESULT_SNAPSHOT_NOW_MS UINT64_C(1130)
#define TEST_RESULT_SNAPSHOT_VALID_UNTIL_MS UINT64_C(1200)

/* 生成满足全部复合输入约束的固定测试值。 */
static SafetyInputAssembly TestResultSnapshot_MakeAssembly(
    uint32_t sample_counter)
{
    SafetyInputAssembly assembly;

    (void)memset(&assembly, 0, sizeof(assembly));
    assembly.context.boot_incarnation_id = UINT64_C(0x1122334455667788);
    assembly.context.safety_session_epoch_id =
        UINT64_C(0x1020304050607080);
    assembly.context.time_domain_id = 3U;
    assembly.context.config_generation = 7U;
    assembly.context.config_crc32c = 0x89ABCDEFUL;
    assembly.context.assembled_at_ms = UINT64_C(1100);
    assembly.context.sensor_input_max_age_ms = 120U;
    assembly.context.position_max_age_ms = 110U;
    assembly.context.motion_max_age_ms = 100U;
    assembly.context.max_input_skew_ms = 20U;
    assembly.context.position_min_raw_count = -1000;
    assembly.context.position_max_raw_count = 10000;
    assembly.context.maximum_motion_speed_x100 = 200U;

    assembly.sensor.boot_incarnation_id =
        assembly.context.boot_incarnation_id;
    assembly.sensor.capture_epoch_id =
        assembly.context.safety_session_epoch_id;
    assembly.sensor.time_domain_id = assembly.context.time_domain_id;
    assembly.sensor.generation_before = 11U;
    assembly.sensor.generation_after = 11U;
    assembly.sensor.value_receipt_tag = 101U;
    assembly.sensor.sample_counter = sample_counter;
    assembly.sensor.frequency_hz_x1000 = 5200000U;
    assembly.sensor.frequency_unit_contract_id =
        SAFETY_INPUT_FREQUENCY_UNIT_HZ_X1000;
    assembly.sensor.data_age_ms = 10U;
    assembly.sensor.rx_sof_time_ms = UINT64_C(1000);
    assembly.sensor.rx_complete_time_ms = UINT64_C(1005);
    assembly.sensor.quality_ok = 1U;

    assembly.position.boot_incarnation_id =
        assembly.context.boot_incarnation_id;
    assembly.position.capture_epoch_id =
        assembly.context.safety_session_epoch_id;
    assembly.position.time_domain_id = assembly.context.time_domain_id;
    assembly.position.generation_before = 13U;
    assembly.position.generation_after = 13U;
    assembly.position.value_receipt_tag = 102U;
    assembly.position.position_raw_count = 5000;
    assembly.position.capture_time_ms = UINT64_C(995);

    assembly.motion.boot_incarnation_id =
        assembly.context.boot_incarnation_id;
    assembly.motion.capture_epoch_id =
        assembly.context.safety_session_epoch_id;
    assembly.motion.time_domain_id = assembly.context.time_domain_id;
    assembly.motion.generation_before = 15U;
    assembly.motion.generation_after = 15U;
    assembly.motion.fact_receipt_tag = 103U;
    assembly.motion.accepted_action_receipt_tag = 104U;
    assembly.motion.applied_action_receipt_tag = 105U;
    assembly.motion.actual_direction =
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    assembly.motion.actual_speed_x100 = 0U;
    assembly.motion.capture_time_ms = UINT64_C(1002);
    return assembly;
}

/* 把一个 32 位测试字段按固定小端顺序追加到规范化缓冲区。 */
static void TestResultSnapshot_AppendU32Le(
    uint8_t *bytes,
    size_t *offset,
    uint32_t value)
{
    bytes[*offset] = (uint8_t)(value & 0xFFUL);
    bytes[*offset + 1U] = (uint8_t)((value >> 8U) & 0xFFUL);
    bytes[*offset + 2U] = (uint8_t)((value >> 16U) & 0xFFUL);
    bytes[*offset + 3U] = (uint8_t)((value >> 24U) & 0xFFUL);
    *offset += 4U;
}

/* 把一个 64 位测试字段按两个小端 32 位字追加到规范化缓冲区。 */
static void TestResultSnapshot_AppendU64Le(
    uint8_t *bytes,
    size_t *offset,
    uint64_t value)
{
    TestResultSnapshot_AppendU32Le(
        bytes,
        offset,
        (uint32_t)(value & UINT64_C(0xFFFFFFFF)));
    TestResultSnapshot_AppendU32Le(
        bytes,
        offset,
        (uint32_t)(value >> 32U));
}

/* 按结果门公开 schema 字段顺序封印测试状态。 */
static void TestResultSnapshot_SealGate(
    SafetyResultGateCandidateState *state)
{
    uint8_t bytes[TEST_RESULT_SNAPSHOT_CRC_BYTE_COUNT] = {0};
    size_t offset = 0U;

    bytes[offset] = (uint8_t)'S';
    offset++;
    bytes[offset] = (uint8_t)'R';
    offset++;
    bytes[offset] = (uint8_t)'G';
    offset++;
    bytes[offset] = (uint8_t)'C';
    offset++;
    TestResultSnapshot_AppendU32Le(bytes, &offset, state->schema_version);
    TestResultSnapshot_AppendU32Le(bytes, &offset, state->struct_size);
    TestResultSnapshot_AppendU32Le(bytes, &offset, state->gate_state);
    TestResultSnapshot_AppendU32Le(bytes, &offset, state->gate_epoch);
    TestResultSnapshot_AppendU64Le(
        bytes, &offset, state->boot_incarnation_id);
    TestResultSnapshot_AppendU64Le(
        bytes, &offset, state->safety_session_epoch_id);
    TestResultSnapshot_AppendU32Le(bytes, &offset, state->time_domain_id);
    TestResultSnapshot_AppendU32Le(
        bytes, &offset, state->config_generation);
    TestResultSnapshot_AppendU32Le(bytes, &offset, state->config_crc32c);
    TestResultSnapshot_AppendU32Le(
        bytes, &offset, state->last_sample_counter);
    TestResultSnapshot_AppendU32Le(
        bytes, &offset, state->last_payload_even_sequence);
    TestResultSnapshot_AppendU32Le(
        bytes, &offset, state->active_content_crc32c);
    TestResultSnapshot_AppendU32Le(
        bytes, &offset, state->active_content_crc32c_inverse);
    TestResultSnapshot_AppendU32Le(bytes, &offset, state->reserved_zero);
    TestResultSnapshot_AppendU64Le(
        bytes, &offset, state->active_read_deadline_ms);
    TestResultSnapshot_AppendU64Le(
        bytes, &offset, state->active_committed_at_ms);
    TestResultSnapshot_AppendU32Le(
        bytes, &offset, state->pending_source_input_content_crc32c);
    TestResultSnapshot_AppendU32Le(
        bytes,
        &offset,
        state->pending_source_input_content_crc32c_inverse);
    TestResultSnapshot_AppendU32Le(
        bytes, &offset, state->pending_sensor_sample_counter);
    TestResultSnapshot_AppendU32Le(
        bytes, &offset, state->prepared_content_crc32c);
    TestResultSnapshot_AppendU32Le(
        bytes, &offset, state->prepared_content_crc32c_inverse);
    TestResultSnapshot_AppendU32Le(
        bytes, &offset, state->prepared_sensor_sample_counter);
    TestResultSnapshot_AppendU64Le(
        bytes, &offset, state->prepared_read_deadline_ms);
    TestResultSnapshot_AppendU64Le(
        bytes, &offset, state->prepared_at_ms);
    state->state_crc32c = SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
    state->state_crc32c_inverse = ~state->state_crc32c;
}

/* 由完整内容和提交元数据构造一个合法 OPEN gate。 */
static SafetyResultGateCandidateState TestResultSnapshot_MakeOpenGate(
    const SafetyResultContent *content,
    uint32_t sequence,
    uint64_t committed_at_ms,
    uint64_t valid_until_ms)
{
    SafetyResultGateCandidateState gate;

    (void)memset(&gate, 0, sizeof(gate));
    gate.schema_version = SAFETY_RESULT_GATE_CANDIDATE_SCHEMA_VERSION;
    gate.struct_size = SAFETY_RESULT_GATE_CANDIDATE_STATE_SIZE;
    gate.gate_state =
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN;
    gate.gate_epoch = content->closed_gate_epoch;
    gate.boot_incarnation_id =
        content->source_input.boot_incarnation_id;
    gate.safety_session_epoch_id =
        content->source_input.safety_session_epoch_id;
    gate.time_domain_id = content->source_input.time_domain_id;
    gate.config_generation = content->source_input.config_generation;
    gate.config_crc32c = content->source_input.config_crc32c;
    gate.last_sample_counter =
        content->source_input.sensor_sample_counter;
    gate.last_payload_even_sequence = sequence;
    gate.active_content_crc32c = content->content_crc32c;
    gate.active_content_crc32c_inverse =
        content->content_crc32c_inverse;
    gate.reserved_zero = 0U;
    gate.active_read_deadline_ms = valid_until_ms;
    gate.active_committed_at_ms = committed_at_ms;
    TestResultSnapshot_SealGate(&gate);
    return gate;
}

/* 从完整内容构造与 OPEN gate 对应的 seqlock payload 元数据。 */
static SafetyResultPayloadSeqlockCandidateMetadata
TestResultSnapshot_MakeMetadata(
    const SafetyResultContent *content,
    uint64_t committed_at_ms,
    uint64_t valid_until_ms)
{
    SafetyResultPayloadSeqlockCandidateMetadata metadata;

    (void)memset(&metadata, 0, sizeof(metadata));
    metadata.context.boot_incarnation_id =
        content->source_input.boot_incarnation_id;
    metadata.context.safety_session_epoch_id =
        content->source_input.safety_session_epoch_id;
    metadata.context.time_domain_id =
        content->source_input.time_domain_id;
    metadata.context.config_generation =
        content->source_input.config_generation;
    metadata.context.config_crc32c = content->source_input.config_crc32c;
    metadata.context.reserved_zero = 0U;
    metadata.gate_epoch = content->closed_gate_epoch;
    metadata.content_crc32c = content->content_crc32c;
    metadata.content_crc32c_inverse = content->content_crc32c_inverse;
    metadata.sensor_sample_counter =
        content->source_input.sensor_sample_counter;
    metadata.assembled_at_ms = content->source_input.assembled_at_ms;
    metadata.committed_at_ms = committed_at_ms;
    metadata.valid_until_ms = valid_until_ms;
    return metadata;
}

/* 构造一份两个既有 reader 都可接受的完整观测。 */
static uint32_t TestResultSnapshot_MakeObservation(
    uint32_t sample_counter,
    uint32_t sequence,
    uint64_t committed_at_ms,
    uint64_t valid_until_ms,
    uint64_t now_ms,
    SafetyResultSnapshotCandidateReadObservation *out_observation)
{
    SafetyInputAssembly assembly =
        TestResultSnapshot_MakeAssembly(sample_counter);
    SafetyInputSnapshot input;
    SafetyResultContent content;
    SafetyResultGateCandidateState gate;

    if (out_observation == NULL) {
        return (uint32_t)__LINE__;
    }
    if (SafetyInputSnapshot_Build(&assembly, &input) !=
        SAFETY_INPUT_SNAPSHOT_RESULT_OK) {
        return (uint32_t)__LINE__;
    }
    if (SafetyResultContent_Build(
            &input,
            TEST_RESULT_SNAPSHOT_GATE_EPOCH,
            &content) != SAFETY_RESULT_CONTENT_RESULT_OK) {
        return (uint32_t)__LINE__;
    }
    gate = TestResultSnapshot_MakeOpenGate(
        &content,
        sequence,
        committed_at_ms,
        valid_until_ms);
    if (!SafetyResultGateCandidate_IsValid(&gate)) {
        return (uint32_t)__LINE__;
    }

    (void)memset(out_observation, 0, sizeof(*out_observation));
    out_observation->gate_before = gate;
    out_observation->sequence_before = sequence;
    out_observation->payload_snapshot.metadata =
        TestResultSnapshot_MakeMetadata(
            &content,
            committed_at_ms,
            valid_until_ms);
    out_observation->payload_snapshot.content = content;
    out_observation->sequence_after = sequence;
    out_observation->gate_after = gate;
    out_observation->current_context.boot_incarnation_id =
        content.source_input.boot_incarnation_id;
    out_observation->current_context.safety_session_epoch_id =
        content.source_input.safety_session_epoch_id;
    out_observation->current_context.time_domain_id =
        content.source_input.time_domain_id;
    out_observation->current_context.config_generation =
        content.source_input.config_generation;
    out_observation->current_context.config_crc32c =
        content.source_input.config_crc32c;
    out_observation->now_ms = now_ms;
    return 0U;
}

/* 检查失败输出是否逐字节清零。 */
static bool TestResultSnapshot_OutputIsZero(
    const SafetyResultSnapshotCandidatePayload *output)
{
    const uint8_t *bytes = (const uint8_t *)output;
    size_t index;

    for (index = 0U; index < sizeof(*output); index++) {
        if (bytes[index] != 0U) {
            return false;
        }
    }
    return true;
}

/* 执行一次期望失败的读取，并复核结果码和输出清零。 */
static uint32_t TestResultSnapshot_ExpectResult(
    const SafetyResultSnapshotCandidateReadObservation *observation,
    SafetyResultSnapshotCandidateResult expected_result)
{
    SafetyResultSnapshotCandidatePayload output;

    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyResultSnapshotCandidate_Read(
                   observation, &output) == expected_result);
    TEST_CHECK(TestResultSnapshot_OutputIsZero(&output));
    return 0U;
}

/* 验证首次 OPEN、TRACK 更新、边界时刻和 payload 成员同址输出。 */
static uint32_t TestResultSnapshot_ValidReads(void)
{
    SafetyResultSnapshotCandidateReadObservation observation;
    SafetyResultSnapshotCandidatePayload expected;
    SafetyResultSnapshotCandidatePayload output;

    TEST_CHECK(TestResultSnapshot_MakeObservation(
                   41U,
                   TEST_RESULT_SNAPSHOT_FIRST_SEQUENCE,
                   TEST_RESULT_SNAPSHOT_COMMITTED_AT_MS,
                   TEST_RESULT_SNAPSHOT_VALID_UNTIL_MS,
                   TEST_RESULT_SNAPSHOT_NOW_MS,
                   &observation) == 0U);
    expected = observation.payload_snapshot;
    TEST_CHECK(SafetyResultSnapshotCandidate_Read(
                   &observation, &output) ==
               SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_OK);
    TEST_CHECK(memcmp(&output, &expected, sizeof(output)) == 0);

    TEST_CHECK(TestResultSnapshot_MakeObservation(
                   42U,
                   TEST_RESULT_SNAPSHOT_SECOND_SEQUENCE,
                   TEST_RESULT_SNAPSHOT_COMMITTED_AT_MS,
                   TEST_RESULT_SNAPSHOT_VALID_UNTIL_MS,
                   TEST_RESULT_SNAPSHOT_VALID_UNTIL_MS - UINT64_C(1),
                   &observation) == 0U);
    expected = observation.payload_snapshot;
    TEST_CHECK(SafetyResultSnapshotCandidate_Read(
                   &observation,
                   &observation.payload_snapshot) ==
               SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_OK);
    TEST_CHECK(memcmp(
                   &observation.payload_snapshot,
                   &expected,
                   sizeof(expected)) == 0);

    TEST_CHECK(TestResultSnapshot_MakeObservation(
                   43U,
                   6U,
                   UINT64_C(1100),
                   TEST_RESULT_SNAPSHOT_VALID_UNTIL_MS,
                   UINT64_C(1100),
                   &observation) == 0U);
    TEST_CHECK(SafetyResultSnapshotCandidate_Read(
                   &observation, &output) ==
               SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_OK);

    TEST_CHECK(TestResultSnapshot_MakeObservation(
                   44U,
                   8U,
                   TEST_RESULT_SNAPSHOT_COMMITTED_AT_MS,
                   TEST_RESULT_SNAPSHOT_VALID_UNTIL_MS,
                   TEST_RESULT_SNAPSHOT_NOW_MS,
                   &observation) == 0U);
    observation.gate_after.gate_epoch++;
    TEST_CHECK(SafetyResultSnapshotCandidate_Read(
                   &observation,
                   &observation.payload_snapshot) ==
               SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_SEQLOCK_REJECTED);
    TEST_CHECK(TestResultSnapshot_OutputIsZero(
        &observation.payload_snapshot));
    return 0U;
}

/* 验证空指针、seqlock 拒绝、terminal 优先和期限半开边界。 */
static uint32_t TestResultSnapshot_SeqlockAndTerminal(void)
{
    SafetyResultSnapshotCandidateReadObservation observation;
    SafetyResultSnapshotCandidatePayload output;
    uint32_t result;

    TEST_CHECK(SafetyResultSnapshotCandidate_Read(NULL, NULL) ==
               SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestResultSnapshot_MakeObservation(
                   41U,
                   TEST_RESULT_SNAPSHOT_FIRST_SEQUENCE,
                   TEST_RESULT_SNAPSHOT_COMMITTED_AT_MS,
                   TEST_RESULT_SNAPSHOT_VALID_UNTIL_MS,
                   TEST_RESULT_SNAPSHOT_NOW_MS,
                   &observation) == 0U);
    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyResultSnapshotCandidate_Read(NULL, &output) ==
               SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestResultSnapshot_OutputIsZero(&output));
    TEST_CHECK(SafetyResultSnapshotCandidate_Read(&observation, NULL) ==
               SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_INVALID_ARGUMENT);

    observation.reserved_zero_before = 1U;
    result = TestResultSnapshot_ExpectResult(
        &observation,
        SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_SEQLOCK_REJECTED);
    TEST_CHECK(result == 0U);

    TEST_CHECK(TestResultSnapshot_MakeObservation(
                   41U,
                   TEST_RESULT_SNAPSHOT_FIRST_SEQUENCE,
                   TEST_RESULT_SNAPSHOT_COMMITTED_AT_MS,
                   TEST_RESULT_SNAPSHOT_VALID_UNTIL_MS,
                   TEST_RESULT_SNAPSHOT_VALID_UNTIL_MS,
                   &observation) == 0U);
    result = TestResultSnapshot_ExpectResult(
        &observation,
        SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_SEQLOCK_REJECTED);
    TEST_CHECK(result == 0U);

    TEST_CHECK(TestResultSnapshot_MakeObservation(
                   41U,
                   TEST_RESULT_SNAPSHOT_FIRST_SEQUENCE,
                   TEST_RESULT_SNAPSHOT_COMMITTED_AT_MS,
                   TEST_RESULT_SNAPSHOT_VALID_UNTIL_MS,
                   TEST_RESULT_SNAPSHOT_NOW_MS,
                   &observation) == 0U);
    observation.sequence_before =
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL;
    result = TestResultSnapshot_ExpectResult(
        &observation,
        SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_TERMINAL);
    TEST_CHECK(result == 0U);

    TEST_CHECK(TestResultSnapshot_MakeObservation(
                   41U,
                   TEST_RESULT_SNAPSHOT_FIRST_SEQUENCE,
                   TEST_RESULT_SNAPSHOT_COMMITTED_AT_MS,
                   TEST_RESULT_SNAPSHOT_VALID_UNTIL_MS,
                   TEST_RESULT_SNAPSHOT_NOW_MS,
                   &observation) == 0U);
    observation.gate_after.gate_state =
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TERMINAL_CLOSED;
    result = TestResultSnapshot_ExpectResult(
        &observation,
        SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_TERMINAL);
    TEST_CHECK(result == 0U);

    TEST_CHECK(TestResultSnapshot_MakeObservation(
                   41U,
                   TEST_RESULT_SNAPSHOT_FIRST_SEQUENCE,
                   TEST_RESULT_SNAPSHOT_COMMITTED_AT_MS,
                   TEST_RESULT_SNAPSHOT_VALID_UNTIL_MS,
                   TEST_RESULT_SNAPSHOT_NOW_MS,
                   &observation) == 0U);
    observation.payload_snapshot.content.content_crc32c ^= 1UL;
    observation.gate_before.gate_state =
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TERMINAL_CLOSED;
    TEST_CHECK(SafetyResultSnapshotCandidate_Read(
                   &observation,
                   &observation.payload_snapshot) ==
               SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_TERMINAL);
    TEST_CHECK(TestResultSnapshot_OutputIsZero(
        &observation.payload_snapshot));

    TEST_CHECK(TestResultSnapshot_MakeObservation(
                   41U,
                   TEST_RESULT_SNAPSHOT_FIRST_SEQUENCE,
                   TEST_RESULT_SNAPSHOT_COMMITTED_AT_MS,
                   TEST_RESULT_SNAPSHOT_VALID_UNTIL_MS,
                   TEST_RESULT_SNAPSHOT_NOW_MS,
                   &observation) == 0U);
    observation.sequence_after =
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL_ODD;
    result = TestResultSnapshot_ExpectResult(
        &observation,
        SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_SEQLOCK_REJECTED);
    TEST_CHECK(result == 0U);
    return 0U;
}

/* 验证完整 gate 损坏和完整 payload 损坏分别失败关闭。 */
static uint32_t TestResultSnapshot_GateRejection(void)
{
    SafetyResultSnapshotCandidateReadObservation observation;
    uint32_t result;

    TEST_CHECK(TestResultSnapshot_MakeObservation(
                   41U,
                   TEST_RESULT_SNAPSHOT_FIRST_SEQUENCE,
                   TEST_RESULT_SNAPSHOT_COMMITTED_AT_MS,
                   TEST_RESULT_SNAPSHOT_VALID_UNTIL_MS,
                   TEST_RESULT_SNAPSHOT_NOW_MS,
                   &observation) == 0U);
    observation.gate_before.state_crc32c ^= 1UL;
    observation.gate_after = observation.gate_before;
    result = TestResultSnapshot_ExpectResult(
        &observation,
        SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_GATE_REJECTED);
    TEST_CHECK(result == 0U);

    TEST_CHECK(TestResultSnapshot_MakeObservation(
                   41U,
                   TEST_RESULT_SNAPSHOT_FIRST_SEQUENCE,
                   TEST_RESULT_SNAPSHOT_COMMITTED_AT_MS,
                   TEST_RESULT_SNAPSHOT_VALID_UNTIL_MS,
                   TEST_RESULT_SNAPSHOT_NOW_MS,
                   &observation) == 0U);
    observation.payload_snapshot.content.content_crc32c ^= 1UL;
    result = TestResultSnapshot_ExpectResult(
        &observation,
        SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_CONTENT_MISMATCH);
    TEST_CHECK(result == 0U);
    return 0U;
}

/* 验证两边各自合法但跨模型拼接的摘要、样本和时刻均被拒绝。 */
static uint32_t TestResultSnapshot_CrossBinding(void)
{
    SafetyResultSnapshotCandidateReadObservation observation;
    uint32_t result;

    TEST_CHECK(TestResultSnapshot_MakeObservation(
                   41U,
                   TEST_RESULT_SNAPSHOT_FIRST_SEQUENCE,
                   TEST_RESULT_SNAPSHOT_COMMITTED_AT_MS,
                   TEST_RESULT_SNAPSHOT_VALID_UNTIL_MS,
                   TEST_RESULT_SNAPSHOT_NOW_MS,
                   &observation) == 0U);
    observation.payload_snapshot.metadata.content_crc32c ^= 1UL;
    observation.payload_snapshot.metadata.content_crc32c_inverse =
        ~observation.payload_snapshot.metadata.content_crc32c;
    result = TestResultSnapshot_ExpectResult(
        &observation,
        SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_CONTENT_MISMATCH);
    TEST_CHECK(result == 0U);

    TEST_CHECK(TestResultSnapshot_MakeObservation(
                   41U,
                   TEST_RESULT_SNAPSHOT_FIRST_SEQUENCE,
                   TEST_RESULT_SNAPSHOT_COMMITTED_AT_MS,
                   TEST_RESULT_SNAPSHOT_VALID_UNTIL_MS,
                   TEST_RESULT_SNAPSHOT_NOW_MS,
                   &observation) == 0U);
    observation.payload_snapshot.metadata.sensor_sample_counter++;
    result = TestResultSnapshot_ExpectResult(
        &observation,
        SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_CONTENT_MISMATCH);
    TEST_CHECK(result == 0U);

    TEST_CHECK(TestResultSnapshot_MakeObservation(
                   41U,
                   TEST_RESULT_SNAPSHOT_FIRST_SEQUENCE,
                   TEST_RESULT_SNAPSHOT_COMMITTED_AT_MS,
                   TEST_RESULT_SNAPSHOT_VALID_UNTIL_MS,
                   TEST_RESULT_SNAPSHOT_NOW_MS,
                   &observation) == 0U);
    observation.payload_snapshot.metadata.assembled_at_ms++;
    result = TestResultSnapshot_ExpectResult(
        &observation,
        SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_CONTENT_MISMATCH);
    TEST_CHECK(result == 0U);

    TEST_CHECK(TestResultSnapshot_MakeObservation(
                   41U,
                   TEST_RESULT_SNAPSHOT_FIRST_SEQUENCE,
                   TEST_RESULT_SNAPSHOT_COMMITTED_AT_MS,
                   TEST_RESULT_SNAPSHOT_VALID_UNTIL_MS,
                   TEST_RESULT_SNAPSHOT_NOW_MS,
                   &observation) == 0U);
    observation.payload_snapshot.metadata.committed_at_ms--;
    result = TestResultSnapshot_ExpectResult(
        &observation,
        SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_CONTENT_MISMATCH);
    TEST_CHECK(result == 0U);
    return 0U;
}

int main(void)
{
    uint32_t result;

    TEST_CHECK(sizeof(SafetyResultSnapshotCandidatePayload) ==
               SAFETY_RESULT_SNAPSHOT_CANDIDATE_PAYLOAD_SIZE);
    TEST_CHECK(sizeof(SafetyResultSnapshotCandidateReadObservation) ==
               SAFETY_RESULT_SNAPSHOT_CANDIDATE_OBSERVATION_SIZE);
    TEST_CHECK(offsetof(SafetyResultSnapshotCandidatePayload, content) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_METADATA_SIZE);
    TEST_CHECK(offsetof(
                   SafetyResultSnapshotCandidateReadObservation,
                   payload_snapshot) == 136UL);

    result = TestResultSnapshot_ValidReads();
    TEST_CHECK(result == 0U);
    result = TestResultSnapshot_SeqlockAndTerminal();
    TEST_CHECK(result == 0U);
    result = TestResultSnapshot_GateRejection();
    TEST_CHECK(result == 0U);
    result = TestResultSnapshot_CrossBinding();
    TEST_CHECK(result == 0U);
    return 0;
}
