/*
 * 测试职责：验证 host-only TRACK 连续结果更新的准备、提交和失败关闭语义。
 * 执行边界：先走真实首次发布，再建立 N+1 INPUT_PENDING；不访问产品入口或硬件。
 */
#include "safety_test_input_fixture.h"
#include "safety_test_runtime_fixture.h"
#include "safety_test_value_helpers.h"
#include "safety_config_source_integrity.h"
#include "safety_test_config_fixture.h"
#include "safety_fixed_frequency_config_internal.h"
#include "safety_position_input_binding_candidate.h"
#include "safety_result_publish_candidate.h"
#include "safety_result_snapshot_candidate.h"
#include "safety_result_update_publish_candidate.h"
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
    } while (false)

#define TEST_UPDATE_BOOT_ID UINT64_C(0x1020304050607080)
#define TEST_UPDATE_SESSION_ID UINT64_C(0x1122334455667788)
#define TEST_UPDATE_PORT_INCARNATION UINT64_C(0x8877665544332211)
#define TEST_UPDATE_TIME_DOMAIN UINT32_C(3)
#define TEST_UPDATE_POSITION_UNIT UINT32_C(11)
#define TEST_UPDATE_POSITION_RAW 5000
#define TEST_UPDATE_POSITION_01MM 50000
#define TEST_UPDATE_POST_STOP_COUNTER UINT32_C(42)
#define TEST_UPDATE_DEADLINE_MS UINT64_C(7000)
#define TEST_UPDATE_ALIAS_SHIFT 8UL
#define TEST_UPDATE_GATE_CRC_BYTE_COUNT 124UL

/* 一次真实首次发布和 N+1 观测链产生的完整更新输入。 */
typedef struct {
    SafetyConfigSnapshot config;
    SafetyFixedFrequencyConfig algorithm_config;
    SafetyRuntimeOwnerCandidateContext owner_context;
    SafetyRuntimeOwnerCandidateState owner;
    SafetyFixedFrequencyInputProjectionContext input_context;
    SafetyPositionCoordinateCandidate position_contract;
    SafetyPositionCoordinateCandidateValue position_value;
    SafetyInputSnapshot source_input;
    SafetyStableResultCandidateState stable_state;
    SafetyResultContent stable_content;
    SafetyRuntimeOwnerCandidateActionTicket publish_ticket;
    SafetyRuntimeResultBindingCandidate binding;
    SafetyRuntimeResultPortCandidateCapability capability;
    SafetyResultGateCandidateState gate;
    SafetyResultPayloadSeqlockCandidateSlot payload_slot;
} TestSafetyResultUpdatePublishFixture;

/*
 * MISRA C:2012 Rule 19.2 偏离候选：union 只为 host-only 故意别名提供对齐存储。
 * Rule 11.5/11.3 偏离候选：无类型地址只进入预期前置拒绝的无效调用。
 */
typedef union {
    max_align_t alignment;
    unsigned char bytes[
        ((sizeof(SafetyResultUpdatePublishCandidateAdvance) >
          sizeof(SafetyResultUpdatePublishCandidatePrepared))
             ? sizeof(SafetyResultUpdatePublishCandidateAdvance)
             : sizeof(SafetyResultUpdatePublishCandidatePrepared)) +
        128U];
} TestSafetyResultUpdatePublishAliasArena;

/* 连续字段证明 gate、slot、prepared 和 advance 的相邻边界可用。 */
typedef struct {
    SafetyResultGateCandidateState gate;
    SafetyResultPayloadSeqlockCandidateSlot slot;
    SafetyResultUpdatePublishCandidatePrepared prepared;
    SafetyResultUpdatePublishCandidateAdvance advance;
} TestSafetyResultUpdatePublishAdjacentArena;

_Static_assert(sizeof(SafetyResultUpdatePublishCandidatePrepared) ==
                   SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_PREPARED_SIZE,
               "result update prepared must remain 872 bytes");
_Static_assert(
    SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_OK == 0,
    "result update normal result raw value changed");
_Static_assert(
    SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED ==
        1,
    "result update fault result raw value changed");
_Static_assert(
    offsetof(TestSafetyResultUpdatePublishAdjacentArena, slot) ==
        sizeof(SafetyResultGateCandidateState),
    "adjacent gate and slot must share one boundary");
_Static_assert(
    offsetof(TestSafetyResultUpdatePublishAdjacentArena, prepared) ==
        offsetof(TestSafetyResultUpdatePublishAdjacentArena, slot) +
            sizeof(SafetyResultPayloadSeqlockCandidateSlot),
    "adjacent slot and prepared must share one boundary");
_Static_assert(
    offsetof(TestSafetyResultUpdatePublishAdjacentArena, advance) ==
        offsetof(TestSafetyResultUpdatePublishAdjacentArena, prepared) +
            sizeof(SafetyResultUpdatePublishCandidatePrepared),
    "adjacent prepared and advance must share one boundary");

/* 对象表示只通过字符类型读取，符合字符指针例外。 */
#define TestSafetyResultUpdatePublish_IsZero(object_, object_size_) \
    SafetyTest_AreBytesZero(                     \
        (const unsigned char *)(object_), (object_size_))

/* 构造固定源、基线和工程单位的位置合同。 */
static bool TestSafetyResultUpdatePublish_MakePositionContract(
    SafetyPositionCoordinateCandidate *out_contract)
{
    SafetyPositionCoordinateCandidateDefinition definition;

    (void)memset(&definition, 0, sizeof(definition));
    definition.position_source_identity =
        UINT64_C(0x7766554433221100);
    definition.engineering_origin = INT64_C(50000);
    definition.engineering_min = INT64_C(0);
    definition.engineering_max = INT64_C(200000);
    definition.coordinate_contract_id = 7U;
    definition.coordinate_contract_generation = 9U;
    definition.engineering_unit_contract_id = TEST_UPDATE_POSITION_UNIT;
    definition.position_count_mode =
        (uint32_t)SAFETY_POSITION_COORDINATE_CANDIDATE_COUNT_MODE_ENCODER;
    definition.position_source_auto_switch =
        SAFETY_POSITION_COORDINATE_CANDIDATE_AUTO_SWITCH_DISABLED;
    definition.raw_baseline_receipt_tag = 13U;
    definition.raw_baseline_count = TEST_UPDATE_POSITION_RAW;
    definition.polarity =
        (int32_t)SAFETY_POSITION_COORDINATE_CANDIDATE_POLARITY_SAME;
    definition.scale_numerator = 1U;
    definition.scale_denominator = 1U;
    definition.raw_min_count = 0;
    definition.raw_max_count = 10000;
    definition.rounding_rule =
        (uint32_t)
            SAFETY_POSITION_COORDINATE_CANDIDATE_ROUND_NEAREST_TIES_AWAY;
    return SafetyPositionCoordinateCandidate_Build(
               &definition, out_contract) ==
           SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK;
}

/* 构造字段归零且携带类型和时刻的规范事件。 */
static SafetyRuntimeEvent TestSafetyResultUpdatePublish_MakeEvent(
    SafetyRuntimeEventType type,
    uint64_t now_ms)
{
    SafetyRuntimeEvent event;

    (void)memset(&event, 0, sizeof(event));
    event.type = type;
    event.now_ms = now_ms;
    return event;
}

/* 按 owner 动作构造规范成功完成事件。 */
static SafetyRuntimeEvent
TestSafetyResultUpdatePublish_MakeCompletionEvent(
    const SafetyRuntimeAction *action,
    uint64_t completed_at_ms)
{
    SafetyRuntimeEvent event = TestSafetyResultUpdatePublish_MakeEvent(
        SAFETY_RUNTIME_EVENT_ACTION_COMPLETED, completed_at_ms);

    event.action_id = action->action_id;
    event.action_type = action->type;
    event.port_status = SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    if ((action->type == SAFETY_RUNTIME_ACTION_MOTION_MOVE) ||
        (action->type == SAFETY_RUNTIME_ACTION_MOTION_STOP)) {
        event.confirmed_motion_direction = action->direction;
        event.confirmed_motion_speed_x100 = action->speed_x100;
        event.motion_action_applied_at_ms = completed_at_ms - UINT64_C(1);
        event.motion_fact_captured_at_ms = completed_at_ms;
        event.motion_action_applied_valid = 1U;
        event.motion_fact_valid = 1U;
    }
    return event;
}

/* 构造停机后同一时刻的三路安全输入纯值。 */
static SafetyInputAssembly TestSafetyResultUpdatePublish_MakeAssembly(
    const TestSafetyResultUpdatePublishFixture *fixture,
    uint32_t sample_counter,
    uint64_t now_ms)
{
    SafetyInputAssembly assembly;

    (void)memset(&assembly, 0, sizeof(assembly));
    assembly.context.boot_incarnation_id = TEST_UPDATE_BOOT_ID;
    assembly.context.safety_session_epoch_id = TEST_UPDATE_SESSION_ID;
    assembly.context.time_domain_id = TEST_UPDATE_TIME_DOMAIN;
    assembly.context.config_generation =
        fixture->config.source_param_generation;
    assembly.context.config_crc32c = fixture->config.config_crc32c;
    assembly.context.assembled_at_ms = now_ms;
    assembly.context.sensor_input_max_age_ms = 50U;
    assembly.context.position_max_age_ms = 100U;
    assembly.context.motion_max_age_ms = 100U;
    assembly.context.max_input_skew_ms = 0U;
    assembly.context.position_min_raw_count = 0;
    assembly.context.position_max_raw_count = 10000;
    assembly.context.maximum_motion_speed_x100 =
        fixture->algorithm_config.max_speed_x100;
    assembly.context.post_stop.required = 1U;
    assembly.context.post_stop.counter_present = 1U;
    assembly.context.post_stop.barrier_sample_counter =
        TEST_UPDATE_POST_STOP_COUNTER;
    assembly.context.post_stop.stop_receipt_tag = 9003U;
    assembly.context.post_stop.stop_confirmed_at_ms = UINT64_C(1007);
    assembly.context.post_stop.input_deadline_ms =
        TEST_UPDATE_DEADLINE_MS;

    assembly.sensor.boot_incarnation_id = TEST_UPDATE_BOOT_ID;
    assembly.sensor.capture_epoch_id = TEST_UPDATE_SESSION_ID;
    assembly.sensor.time_domain_id = TEST_UPDATE_TIME_DOMAIN;
    assembly.sensor.generation_before = 1000U + sample_counter;
    assembly.sensor.generation_after = 1000U + sample_counter;
    assembly.sensor.value_receipt_tag = 2000U + sample_counter;
    assembly.sensor.sample_counter = sample_counter;
    assembly.sensor.frequency_hz_x1000 =
        fixture->algorithm_config.target_frequency_hz_x1000;
    assembly.sensor.frequency_unit_contract_id =
        SAFETY_INPUT_FREQUENCY_UNIT_HZ_X1000;
    assembly.sensor.rx_sof_time_ms = now_ms;
    assembly.sensor.rx_complete_time_ms = now_ms;
    assembly.sensor.quality_ok = 1U;

    assembly.position.boot_incarnation_id = TEST_UPDATE_BOOT_ID;
    assembly.position.capture_epoch_id = TEST_UPDATE_SESSION_ID;
    assembly.position.time_domain_id = TEST_UPDATE_TIME_DOMAIN;
    assembly.position.generation_before = 3000U + sample_counter;
    assembly.position.generation_after = 3000U + sample_counter;
    assembly.position.value_receipt_tag = 4000U + sample_counter;
    assembly.position.position_raw_count = TEST_UPDATE_POSITION_RAW;
    assembly.position.capture_time_ms = now_ms;

    assembly.motion.boot_incarnation_id = TEST_UPDATE_BOOT_ID;
    assembly.motion.capture_epoch_id = TEST_UPDATE_SESSION_ID;
    assembly.motion.time_domain_id = TEST_UPDATE_TIME_DOMAIN;
    assembly.motion.generation_before = 5000U + sample_counter;
    assembly.motion.generation_after = 5000U + sample_counter;
    assembly.motion.fact_receipt_tag = 6000U + sample_counter;
    assembly.motion.accepted_action_receipt_tag = 7000U + sample_counter;
    assembly.motion.applied_action_receipt_tag = 8000U + sample_counter;
    assembly.motion.actual_direction =
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    assembly.motion.capture_time_ms = now_ms;
    return assembly;
}

/* 沿真实 owner 事件和 43/44/45 观测转换建立首次发布输入。 */
static uint32_t TestSafetyResultUpdatePublish_MakeInitialFixture(
    TestSafetyResultUpdatePublishFixture *fixture)
{
    SafetyRuntimeConfig runtime_config;
    SafetyRuntimeOwnerCandidateAdvance advance;
    SafetyRuntimeEvent event;
    SafetyResultGateCandidateContext gate_context;
    SafetyInputAssembly assembly;
    SafetyStableResultCandidateObservedTransition observed;
    SafetyStableResultCandidateConsumption consumption;
    SafetyRuntimeOwnerCandidateActionTicket bound_ticket;
    SafetyStableResultCandidateResult stable_result;
    uint32_t sample_counter;
    uint64_t now_ms;

    (void)memset(fixture, 0, sizeof(*fixture));
    TEST_CHECK(SafetyTest_MakePublicationConfig(&fixture->config));
    TEST_CHECK(SafetyTest_ProjectPublicationRuntimeConfig(
        &fixture->config,
        &fixture->algorithm_config,
        &runtime_config));
    TEST_CHECK(TestSafetyResultUpdatePublish_MakePositionContract(
        &fixture->position_contract));

    fixture->owner_context.boot_incarnation_id = TEST_UPDATE_BOOT_ID;
    fixture->owner_context.safety_session_epoch_id =
        TEST_UPDATE_SESSION_ID;
    fixture->owner_context.time_domain_id = TEST_UPDATE_TIME_DOMAIN;
    fixture->owner_context.config_generation =
        fixture->config.source_param_generation;
    fixture->owner_context.config_crc32c = fixture->config.config_crc32c;
    fixture->input_context.boot_incarnation_id = TEST_UPDATE_BOOT_ID;
    fixture->input_context.safety_session_epoch_id =
        TEST_UPDATE_SESSION_ID;
    fixture->input_context.time_domain_id = TEST_UPDATE_TIME_DOMAIN;
    fixture->input_context.config_generation =
        fixture->config.source_param_generation;
    fixture->input_context.config_crc32c = fixture->config.config_crc32c;
    fixture->input_context.consume_deadline_ms =
        TEST_UPDATE_DEADLINE_MS;

    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(
                   &fixture->owner_context,
                   &fixture->owner) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    event = TestSafetyResultUpdatePublish_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED, UINT64_C(1000));
    event.start_config = runtime_config;
    TEST_CHECK(SafetyTest_TickOwner(
        &fixture->owner_context, &fixture->owner, &event, &advance));
    TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_SENSOR_START);
    event = TestSafetyResultUpdatePublish_MakeCompletionEvent(
        &advance.action, UINT64_C(1001));
    TEST_CHECK(SafetyTest_TickOwner(
        &fixture->owner_context, &fixture->owner, &event, &advance));

    event = TestSafetyResultUpdatePublish_MakeEvent(
        SAFETY_RUNTIME_EVENT_SAMPLE_READY, UINT64_C(1002));
    event.sample.frequency_hz_x1000 =
        fixture->algorithm_config.target_frequency_hz_x1000 +
        fixture->algorithm_config.deadband_hz_x1000 + 1U;
    event.sample.sample_counter = 41U;
    event.sample.position_01mm = TEST_UPDATE_POSITION_01MM;
    event.sample.quality_ok = 1U;
    TEST_CHECK(SafetyTest_TickOwner(
        &fixture->owner_context, &fixture->owner, &event, &advance));
    TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_MOTION_MOVE);
    event = TestSafetyResultUpdatePublish_MakeCompletionEvent(
        &advance.action, UINT64_C(1004));
    TEST_CHECK(SafetyTest_TickOwner(
        &fixture->owner_context, &fixture->owner, &event, &advance));

    event = TestSafetyResultUpdatePublish_MakeEvent(
        SAFETY_RUNTIME_EVENT_SAMPLE_READY, UINT64_C(1005));
    event.sample.frequency_hz_x1000 =
        fixture->algorithm_config.target_frequency_hz_x1000;
    event.sample.sample_counter = TEST_UPDATE_POST_STOP_COUNTER;
    event.sample.position_01mm = TEST_UPDATE_POSITION_01MM;
    event.sample.quality_ok = 1U;
    TEST_CHECK(SafetyTest_TickOwner(
        &fixture->owner_context, &fixture->owner, &event, &advance));
    TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_MOTION_STOP);
    event = TestSafetyResultUpdatePublish_MakeCompletionEvent(
        &advance.action, UINT64_C(1007));
    TEST_CHECK(SafetyTest_TickOwner(
        &fixture->owner_context, &fixture->owner, &event, &advance));

    TEST_CHECK(SafetyResultGateCandidate_Init(&fixture->gate) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    gate_context.boot_incarnation_id = TEST_UPDATE_BOOT_ID;
    gate_context.safety_session_epoch_id = TEST_UPDATE_SESSION_ID;
    gate_context.time_domain_id = TEST_UPDATE_TIME_DOMAIN;
    gate_context.config_generation =
        fixture->config.source_param_generation;
    gate_context.config_crc32c = fixture->config.config_crc32c;
    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   &fixture->gate,
                   &gate_context,
                   &fixture->gate) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_Init(
                   &fixture->payload_slot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &fixture->config,
                   &fixture->input_context,
                   fixture->gate.gate_epoch,
                   runtime_config.maximum_sample_counter_delta,
                   &fixture->owner.runtime.fixed_frequency_state,
                   &fixture->stable_state) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);

    for (sample_counter = 43U; sample_counter <= 45U; sample_counter++) {
        now_ms = UINT64_C(965) + (uint64_t)sample_counter;
        assembly = TestSafetyResultUpdatePublish_MakeAssembly(
            fixture, sample_counter, now_ms);
        TEST_CHECK(SafetyInputSnapshot_Build(
                       &assembly,
                       &fixture->source_input) ==
                   SAFETY_INPUT_SNAPSHOT_RESULT_OK);
        event = TestSafetyResultUpdatePublish_MakeEvent(
            SAFETY_RUNTIME_EVENT_SAMPLE_READY, now_ms);
        event.sample.frequency_hz_x1000 =
            fixture->source_input.frequency_hz_x1000;
        event.sample.sample_counter =
            fixture->source_input.sensor_sample_counter;
        event.sample.data_age_ms =
            fixture->source_input.sensor_effective_age_ms;
        event.sample.position_01mm = TEST_UPDATE_POSITION_01MM;
        event.sample.quality_ok = 1U;
        TEST_CHECK(SafetyRuntimeOwnerCandidate_Tick(
                       &fixture->owner_context,
                       fixture->owner.binding.runtime_generation,
                       &fixture->owner,
                       &event,
                       &advance) ==
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
        TEST_CHECK(advance.observation.transition_valid == 1U);
        observed.transition = advance.observation.transition;
        observed.source_input_content_crc32c =
            fixture->source_input.content_crc32c;
        observed.source_input_content_crc32c_inverse =
            fixture->source_input.content_crc32c_inverse;
        stable_result = SafetyStableResultCandidate_ConsumeTransition(
            &fixture->config,
            &fixture->source_input,
            now_ms,
            &fixture->stable_state,
            &observed,
            &consumption);
        if (sample_counter < 45U) {
            TEST_CHECK(stable_result ==
                       SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);
        } else {
            TEST_CHECK(stable_result ==
                       SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONTENT_READY);
        }
        fixture->owner = advance.next_state;
        fixture->stable_state = consumption.next_binding;
        if (stable_result ==
            SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONTENT_READY) {
            fixture->stable_content = consumption.content;
            fixture->publish_ticket = advance.action_ticket;
        }
    }
    TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_RESULT_PUBLISH);
    TEST_CHECK(SafetyTest_BindPosition(
        &fixture->source_input,
        &fixture->position_contract,
        &fixture->position_value));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BindResultInputEvidence(
        &fixture->owner,
        &fixture->publish_ticket,
        fixture->source_input.content_crc32c,
        fixture->position_value.value_crc32c,
        fixture->input_context.consume_deadline_ms,
        &bound_ticket));
    fixture->publish_ticket = bound_ticket;
    TEST_CHECK(SafetyRuntimeResultBindingCandidate_Prepare(
                   &fixture->owner,
                   &fixture->publish_ticket,
                   &fixture->source_input,
                   &fixture->input_context,
                   &fixture->position_contract,
                   &fixture->position_value,
                   TEST_UPDATE_POSITION_UNIT,
                   fixture->gate.gate_epoch,
                   &fixture->binding) ==
               SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PREPARED_OK);
    TEST_CHECK(memcmp(
                   &fixture->binding.result_content,
                   &fixture->stable_content,
                   sizeof(fixture->stable_content)) == 0);

    SafetyRuntimeResultPortCandidate_ValidationReset();
    TEST_CHECK(SafetyRuntimeResultPortCandidate_Init(
                   TEST_UPDATE_PORT_INCARNATION) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &fixture->owner,
                   &fixture->input_context,
                   &fixture->position_contract,
                   TEST_UPDATE_POSITION_UNIT,
                   &fixture->binding,
                   &fixture->capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    return 0U;
}

/* 使用夹具固定字段调用首次发布协调器。 */
static uint32_t TestSafetyResultUpdatePublish_CommitInitial(
    TestSafetyResultUpdatePublishFixture *fixture)
{
    SafetyResultPublishCandidatePrepared prepared;
    SafetyResultPublishCandidateAdvance advance;
    uint64_t committed_at_ms = fixture->owner.runtime.last_now_ms;

    TEST_CHECK(SafetyResultPublishCandidate_Prepare(
                   &fixture->owner_context,
                   fixture->owner.binding.runtime_generation,
                   &fixture->owner,
                   &fixture->input_context,
                   &fixture->position_contract,
                   TEST_UPDATE_POSITION_UNIT,
                   &fixture->config,
                   &fixture->stable_state,
                   &fixture->binding,
                   &fixture->capability,
                   &fixture->gate,
                   &fixture->payload_slot,
                   committed_at_ms,
                   &prepared) ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultPublishCandidate_Commit(
                   &fixture->owner_context,
                   fixture->owner.binding.runtime_generation,
                   &fixture->owner,
                   &fixture->input_context,
                   &fixture->position_contract,
                   TEST_UPDATE_POSITION_UNIT,
                   &fixture->config,
                   &fixture->stable_state,
                   &fixture->binding,
                   &fixture->capability,
                   &fixture->gate,
                   &fixture->payload_slot,
                   committed_at_ms,
                   &prepared,
                   &advance) ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_OK);
    fixture->owner = advance.port_advance.owner_advance.next_state;
    fixture->gate = advance.next_gate;
    fixture->payload_slot = advance.next_payload_slot;
    return 0U;
}

/* 首次发布完成后，以样本 46 建立已宣布 INPUT_PENDING 的 N+1 更新输入。 */
static uint32_t TestSafetyResultUpdatePublish_MakeFixture(
    TestSafetyResultUpdatePublishFixture *fixture)
{
    SafetyInputAssembly assembly;
    SafetyRuntimeEvent event;
    SafetyRuntimeOwnerCandidateAdvance advance;
    SafetyStableResultCandidateObservedTransition observed;
    SafetyStableResultCandidateConsumption consumption;
    SafetyRuntimeOwnerCandidateActionTicket bound_ticket;
    SafetyResultGateCandidateInputIdentity identity;
    SafetyResultGateCandidateState pending_gate;
    uint64_t now_ms = UINT64_C(1011);

    TEST_CHECK(TestSafetyResultUpdatePublish_MakeInitialFixture(fixture) ==
               0U);
    TEST_CHECK(TestSafetyResultUpdatePublish_CommitInitial(fixture) == 0U);
    TEST_CHECK(fixture->gate.gate_state ==
               (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN);
    TEST_CHECK(fixture->payload_slot.sequence == 2U);

    assembly = TestSafetyResultUpdatePublish_MakeAssembly(
        fixture, 46U, now_ms);
    TEST_CHECK(SafetyInputSnapshot_Build(
                   &assembly,
                   &fixture->source_input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);

    identity.context.boot_incarnation_id =
        fixture->owner_context.boot_incarnation_id;
    identity.context.safety_session_epoch_id =
        fixture->owner_context.safety_session_epoch_id;
    identity.context.time_domain_id = fixture->owner_context.time_domain_id;
    identity.context.config_generation =
        fixture->owner_context.config_generation;
    identity.context.config_crc32c = fixture->owner_context.config_crc32c;
    identity.source_input_content_crc32c =
        fixture->source_input.content_crc32c;
    identity.source_input_content_crc32c_inverse =
        fixture->source_input.content_crc32c_inverse;
    identity.sensor_sample_counter =
        fixture->source_input.sensor_sample_counter;
    TEST_CHECK(fixture->owner.runtime.fixed_frequency_state
                   .last_sample_counter == 45U);
    TEST_CHECK(SafetyResultGateCandidate_AnnounceInputPending(
                   &fixture->gate,
                   &identity,
                   &pending_gate) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    fixture->gate = pending_gate;
    TEST_CHECK(fixture->gate.gate_state ==
               (uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_INPUT_PENDING);

    event = TestSafetyResultUpdatePublish_MakeEvent(
        SAFETY_RUNTIME_EVENT_SAMPLE_READY, now_ms);
    event.sample.frequency_hz_x1000 =
        fixture->source_input.frequency_hz_x1000;
    event.sample.sample_counter =
        fixture->source_input.sensor_sample_counter;
    event.sample.data_age_ms =
        fixture->source_input.sensor_effective_age_ms;
    event.sample.position_01mm = TEST_UPDATE_POSITION_01MM;
    event.sample.quality_ok = 1U;
    TEST_CHECK(SafetyRuntimeOwnerCandidate_Tick(
                   &fixture->owner_context,
                   fixture->owner.binding.runtime_generation,
                   &fixture->owner,
                   &event,
                   &advance) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    TEST_CHECK(advance.observation.transition_valid == 1U);
    observed.transition = advance.observation.transition;
    observed.source_input_content_crc32c =
        fixture->source_input.content_crc32c;
    observed.source_input_content_crc32c_inverse =
        fixture->source_input.content_crc32c_inverse;
    TEST_CHECK(SafetyStableResultCandidate_ConsumeTransition(
                   &fixture->config,
                   &fixture->source_input,
                   now_ms,
                   &fixture->stable_state,
                   &observed,
                   &consumption) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONTENT_READY);
    TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_RESULT_PUBLISH);
    fixture->owner = advance.next_state;
    fixture->stable_state = consumption.next_binding;
    fixture->stable_content = consumption.content;
    fixture->publish_ticket = advance.action_ticket;

    TEST_CHECK(SafetyTest_BindPosition(
        &fixture->source_input,
        &fixture->position_contract,
        &fixture->position_value));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BindResultInputEvidence(
        &fixture->owner,
        &fixture->publish_ticket,
        fixture->source_input.content_crc32c,
        fixture->position_value.value_crc32c,
        fixture->input_context.consume_deadline_ms,
        &bound_ticket));
    fixture->publish_ticket = bound_ticket;
    TEST_CHECK(SafetyRuntimeResultBindingCandidate_Prepare(
                   &fixture->owner,
                   &fixture->publish_ticket,
                   &fixture->source_input,
                   &fixture->input_context,
                   &fixture->position_contract,
                   &fixture->position_value,
                   TEST_UPDATE_POSITION_UNIT,
                   fixture->gate.gate_epoch,
                   &fixture->binding) ==
               SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PREPARED_OK);
    TEST_CHECK(memcmp(
                   &fixture->binding.result_content,
                   &fixture->stable_content,
                   sizeof(fixture->stable_content)) == 0);
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &fixture->owner,
                   &fixture->input_context,
                   &fixture->position_contract,
                   TEST_UPDATE_POSITION_UNIT,
                   &fixture->binding,
                   &fixture->capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    return 0U;
}

/* 使用固定夹具参数调用连续更新 Prepare。 */
static SafetyResultUpdatePublishCandidateResult
TestSafetyResultUpdatePublish_PrepareFixture(
    const TestSafetyResultUpdatePublishFixture *fixture,
    uint64_t committed_at_ms,
    SafetyResultUpdatePublishCandidatePrepared *out_prepared)
{
    return SafetyResultUpdatePublishCandidate_Prepare(
        &fixture->owner_context,
        fixture->owner.binding.runtime_generation,
        &fixture->owner,
        &fixture->input_context,
        &fixture->position_contract,
        TEST_UPDATE_POSITION_UNIT,
        &fixture->config,
        &fixture->stable_state,
        &fixture->binding,
        &fixture->capability,
        &fixture->gate,
        &fixture->payload_slot,
        committed_at_ms,
        out_prepared);
}

/* 使用固定夹具参数调用连续更新 Commit。 */
static SafetyResultUpdatePublishCandidateResult
TestSafetyResultUpdatePublish_CommitFixture(
    const TestSafetyResultUpdatePublishFixture *fixture,
    uint64_t committed_at_ms,
    const SafetyResultUpdatePublishCandidatePrepared *prepared,
    SafetyResultUpdatePublishCandidateAdvance *out_advance)
{
    return SafetyResultUpdatePublishCandidate_Commit(
        &fixture->owner_context,
        fixture->owner.binding.runtime_generation,
        &fixture->owner,
        &fixture->input_context,
        &fixture->position_contract,
        TEST_UPDATE_POSITION_UNIT,
        &fixture->config,
        &fixture->stable_state,
        &fixture->binding,
        &fixture->capability,
        &fixture->gate,
        &fixture->payload_slot,
        committed_at_ms,
        prepared,
        out_advance);
}

/* 按协调器完整对象表示规则重封 prepared。 */
static void TestSafetyResultUpdatePublish_SealPrepared(
    SafetyResultUpdatePublishCandidatePrepared *prepared)
{
    unsigned char bytes[
        SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_PREPARED_SIZE];

    (void)memcpy(bytes, prepared, sizeof(bytes));
    (void)memset(
        &bytes[offsetof(SafetyResultUpdatePublishCandidatePrepared,
                        prepared_crc32c)],
        0,
        sizeof(uint32_t) * 2U);
    prepared->prepared_crc32c =
        SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
    prepared->prepared_crc32c_inverse = ~prepared->prepared_crc32c;
}

/* 把 32 位测试字段按小端追加到 gate CRC 缓冲区。 */
static void TestSafetyResultUpdatePublish_AppendU32Le(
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

/* 把 64 位测试字段按两个小端字追加到 gate CRC 缓冲区。 */
static void TestSafetyResultUpdatePublish_AppendU64Le(
    uint8_t *bytes,
    size_t *offset,
    uint64_t value)
{
    TestSafetyResultUpdatePublish_AppendU32Le(
        bytes,
        offset,
        (uint32_t)(value & UINT64_C(0xFFFFFFFF)));
    TestSafetyResultUpdatePublish_AppendU32Le(
        bytes,
        offset,
        (uint32_t)(value >> 32U));
}

/* 按公开 gate schema 重封序号边界故障注入状态。 */
static void TestSafetyResultUpdatePublish_ResealGate(
    SafetyResultGateCandidateState *state)
{
    uint8_t bytes[TEST_UPDATE_GATE_CRC_BYTE_COUNT] = {0};
    size_t offset = 0U;

    bytes[offset] = (uint8_t)'S';
    offset++;
    bytes[offset] = (uint8_t)'R';
    offset++;
    bytes[offset] = (uint8_t)'G';
    offset++;
    bytes[offset] = (uint8_t)'C';
    offset++;
    TestSafetyResultUpdatePublish_AppendU32Le(
        bytes, &offset, state->schema_version);
    TestSafetyResultUpdatePublish_AppendU32Le(
        bytes, &offset, state->struct_size);
    TestSafetyResultUpdatePublish_AppendU32Le(
        bytes, &offset, state->gate_state);
    TestSafetyResultUpdatePublish_AppendU32Le(
        bytes, &offset, state->gate_epoch);
    TestSafetyResultUpdatePublish_AppendU64Le(
        bytes, &offset, state->boot_incarnation_id);
    TestSafetyResultUpdatePublish_AppendU64Le(
        bytes, &offset, state->safety_session_epoch_id);
    TestSafetyResultUpdatePublish_AppendU32Le(
        bytes, &offset, state->time_domain_id);
    TestSafetyResultUpdatePublish_AppendU32Le(
        bytes, &offset, state->config_generation);
    TestSafetyResultUpdatePublish_AppendU32Le(
        bytes, &offset, state->config_crc32c);
    TestSafetyResultUpdatePublish_AppendU32Le(
        bytes, &offset, state->last_sample_counter);
    TestSafetyResultUpdatePublish_AppendU32Le(
        bytes, &offset, state->last_payload_even_sequence);
    TestSafetyResultUpdatePublish_AppendU32Le(
        bytes, &offset, state->active_content_crc32c);
    TestSafetyResultUpdatePublish_AppendU32Le(
        bytes, &offset, state->active_content_crc32c_inverse);
    TestSafetyResultUpdatePublish_AppendU32Le(
        bytes, &offset, state->reserved_zero);
    TestSafetyResultUpdatePublish_AppendU64Le(
        bytes, &offset, state->active_read_deadline_ms);
    TestSafetyResultUpdatePublish_AppendU64Le(
        bytes, &offset, state->active_committed_at_ms);
    TestSafetyResultUpdatePublish_AppendU32Le(
        bytes, &offset, state->pending_source_input_content_crc32c);
    TestSafetyResultUpdatePublish_AppendU32Le(
        bytes,
        &offset,
        state->pending_source_input_content_crc32c_inverse);
    TestSafetyResultUpdatePublish_AppendU32Le(
        bytes, &offset, state->pending_sensor_sample_counter);
    TestSafetyResultUpdatePublish_AppendU32Le(
        bytes, &offset, state->prepared_content_crc32c);
    TestSafetyResultUpdatePublish_AppendU32Le(
        bytes, &offset, state->prepared_content_crc32c_inverse);
    TestSafetyResultUpdatePublish_AppendU32Le(
        bytes, &offset, state->prepared_sensor_sample_counter);
    TestSafetyResultUpdatePublish_AppendU64Le(
        bytes, &offset, state->prepared_read_deadline_ms);
    TestSafetyResultUpdatePublish_AppendU64Le(
        bytes, &offset, state->prepared_at_ms);
    state->state_crc32c = SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
    state->state_crc32c_inverse = ~state->state_crc32c;
}

/* 构造固定读取观测并检查当前门下的快照结果。 */
static SafetyResultSnapshotCandidateResult
TestSafetyResultUpdatePublish_ReadSnapshot(
    const TestSafetyResultUpdatePublishFixture *fixture,
    const SafetyResultGateCandidateState *gate,
    const SafetyResultPayloadSeqlockCandidateSlot *slot,
    SafetyResultSnapshotCandidatePayload *out_snapshot)
{
    SafetyResultSnapshotCandidateReadObservation observation;

    (void)memset(&observation, 0, sizeof(observation));
    observation.gate_before = *gate;
    observation.sequence_before = slot->sequence;
    observation.payload_snapshot = slot->payload;
    observation.current_context.boot_incarnation_id =
        fixture->owner_context.boot_incarnation_id;
    observation.current_context.safety_session_epoch_id =
        fixture->owner_context.safety_session_epoch_id;
    observation.current_context.time_domain_id =
        fixture->owner_context.time_domain_id;
    observation.current_context.config_generation =
        fixture->owner_context.config_generation;
    observation.current_context.config_crc32c =
        fixture->owner_context.config_crc32c;
    observation.now_ms = fixture->owner.runtime.last_now_ms;
    observation.sequence_after = slot->sequence;
    observation.gate_after = *gate;
    return SafetyResultSnapshotCandidate_Read(&observation, out_snapshot);
}

/* 使用可替换的 canonical 当前值调用 Commit，便于逐项漂移。 */
static SafetyResultUpdatePublishCandidateResult
TestSafetyResultUpdatePublish_CallCommit(
    const TestSafetyResultUpdatePublishFixture *fixture,
    uint64_t expected_runtime_generation,
    const SafetyRuntimeOwnerCandidateState *owner,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyRuntimeResultBindingCandidate *binding,
    const SafetyResultGateCandidateState *gate,
    const SafetyResultPayloadSeqlockCandidateSlot *slot,
    uint64_t committed_at_ms,
    const SafetyResultUpdatePublishCandidatePrepared *prepared,
    SafetyResultUpdatePublishCandidateAdvance *out_advance)
{
    return SafetyResultUpdatePublishCandidate_Commit(
        &fixture->owner_context,
        expected_runtime_generation,
        owner,
        input_context,
        &fixture->position_contract,
        TEST_UPDATE_POSITION_UNIT,
        &fixture->config,
        &fixture->stable_state,
        binding,
        &fixture->capability,
        gate,
        slot,
        committed_at_ms,
        prepared,
        out_advance);
}

/* N+1 Prepare 纯值可重复，pending 旧快照不可读，提交成组发布同 epoch 新槽。 */
static uint32_t TestSafetyResultUpdatePublish_NormalUpdate(void)
{
    TestSafetyResultUpdatePublishFixture fixture;
    TestSafetyResultUpdatePublishFixture before;
    SafetyResultUpdatePublishCandidatePrepared first;
    SafetyResultUpdatePublishCandidatePrepared second;
    SafetyResultUpdatePublishCandidateAdvance advance;
    SafetyResultSnapshotCandidatePayload snapshot;
    uint64_t committed_at_ms;

    TEST_CHECK(TestSafetyResultUpdatePublish_MakeFixture(&fixture) == 0U);
    before = fixture;
    committed_at_ms = fixture.owner.runtime.last_now_ms;
    TEST_CHECK(TestSafetyResultUpdatePublish_PrepareFixture(
                   &fixture, committed_at_ms, &first) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyResultUpdatePublish_PrepareFixture(
                   &fixture, committed_at_ms, &second) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_OK);
    TEST_CHECK(memcmp(&first, &second, sizeof(first)) == 0);
    TEST_CHECK(memcmp(&fixture, &before, sizeof(fixture)) == 0);
    TEST_CHECK(first.updating_gate.gate_state ==
               (uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_UPDATING);
    TEST_CHECK(first.open_gate.gate_state ==
               (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN);
    TEST_CHECK(first.open_gate.gate_epoch == fixture.gate.gate_epoch);
    TEST_CHECK(first.committed_payload_slot.sequence ==
               fixture.payload_slot.sequence + 2U);

    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    TEST_CHECK(TestSafetyResultUpdatePublish_ReadSnapshot(
                   &fixture,
                   &fixture.gate,
                   &fixture.payload_slot,
                   &snapshot) !=
               SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyResultUpdatePublish_IsZero(
        &snapshot, sizeof(snapshot)));

    TEST_CHECK(TestSafetyResultUpdatePublish_CommitFixture(
                   &fixture, committed_at_ms, &first, &advance) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_OK);
    TEST_CHECK(advance.next_gate.gate_state ==
               (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN);
    TEST_CHECK(advance.next_gate.gate_epoch == fixture.gate.gate_epoch);
    TEST_CHECK(advance.next_payload_slot.sequence == 4U);
    TEST_CHECK(memcmp(
                   &advance.next_payload_slot.payload.content,
                   &fixture.binding.result_content,
                   sizeof(fixture.binding.result_content)) == 0);
    TEST_CHECK(memcmp(
                   &advance.port_advance.published_content,
                   &fixture.binding.result_content,
                   sizeof(fixture.binding.result_content)) == 0);
    TEST_CHECK(memcmp(
                   &advance.port_advance.consumed_capability,
                   &fixture.capability,
                   sizeof(fixture.capability)) == 0);
    TEST_CHECK(TestSafetyResultUpdatePublish_ReadSnapshot(
                   &fixture,
                   &advance.next_gate,
                   &advance.next_payload_slot,
                   &snapshot) ==
               SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_OK);
    TEST_CHECK(memcmp(
                   &snapshot.content,
                   &fixture.binding.result_content,
                   sizeof(snapshot.content)) == 0);
    TEST_CHECK(memcmp(&fixture, &before, sizeof(fixture)) == 0);
    return 0U;
}

/* 当前输入漂移、prepared 损坏/语义重封和能力重放均在提交前失败关闭。 */
static uint32_t TestSafetyResultUpdatePublish_DriftDamageAndReplay(void)
{
    TestSafetyResultUpdatePublishFixture fixture;
    SafetyResultUpdatePublishCandidatePrepared prepared;
    SafetyResultUpdatePublishCandidatePrepared changed_prepared;
    SafetyResultUpdatePublishCandidateAdvance advance;
    SafetyRuntimeOwnerCandidateState changed_owner;
    SafetyFixedFrequencyInputProjectionContext changed_input;
    SafetyRuntimeResultBindingCandidate changed_binding;
    SafetyResultGateCandidateState changed_gate;
    SafetyResultPayloadSeqlockCandidateSlot changed_slot;
    uint64_t generation;
    uint64_t committed_at_ms;

    TEST_CHECK(TestSafetyResultUpdatePublish_MakeFixture(&fixture) == 0U);
    generation = fixture.owner.binding.runtime_generation;
    committed_at_ms = fixture.owner.runtime.last_now_ms;
    TEST_CHECK(TestSafetyResultUpdatePublish_PrepareFixture(
                   &fixture, committed_at_ms, &prepared) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_OK);

    changed_input = fixture.input_context;
    changed_input.consume_deadline_ms++;
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(TestSafetyResultUpdatePublish_CallCommit(
                   &fixture,
                   generation,
                   &fixture.owner,
                   &changed_input,
                   &fixture.binding,
                   &fixture.gate,
                   &fixture.payload_slot,
                   committed_at_ms,
                   &prepared,
                   &advance) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_PREPARED_MISMATCH);
    TEST_CHECK(TestSafetyResultUpdatePublish_IsZero(
        &advance, sizeof(advance)));

    changed_owner = fixture.owner;
    changed_owner.runtime.last_now_ms++;
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(TestSafetyResultUpdatePublish_CallCommit(
                   &fixture,
                   generation,
                   &changed_owner,
                   &fixture.input_context,
                   &fixture.binding,
                   &fixture.gate,
                   &fixture.payload_slot,
                   committed_at_ms,
                   &prepared,
                   &advance) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_PREPARED_MISMATCH);
    TEST_CHECK(TestSafetyResultUpdatePublish_IsZero(
        &advance, sizeof(advance)));

    changed_binding = fixture.binding;
    changed_binding.result_content.source_input.content_crc32c ^= 1U;
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(TestSafetyResultUpdatePublish_CallCommit(
                   &fixture,
                   generation,
                   &fixture.owner,
                   &fixture.input_context,
                   &changed_binding,
                   &fixture.gate,
                   &fixture.payload_slot,
                   committed_at_ms,
                   &prepared,
                   &advance) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_PREPARED_MISMATCH);
    TEST_CHECK(TestSafetyResultUpdatePublish_IsZero(
        &advance, sizeof(advance)));

    changed_gate = prepared.open_gate;
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(TestSafetyResultUpdatePublish_CallCommit(
                   &fixture,
                   generation,
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.binding,
                   &changed_gate,
                   &fixture.payload_slot,
                   committed_at_ms,
                   &prepared,
                   &advance) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_PREPARED_MISMATCH);
    TEST_CHECK(TestSafetyResultUpdatePublish_IsZero(
        &advance, sizeof(advance)));

    changed_slot = prepared.committed_payload_slot;
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(TestSafetyResultUpdatePublish_CallCommit(
                   &fixture,
                   generation,
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.binding,
                   &fixture.gate,
                   &changed_slot,
                   committed_at_ms,
                   &prepared,
                   &advance) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_PREPARED_MISMATCH);
    TEST_CHECK(TestSafetyResultUpdatePublish_IsZero(
        &advance, sizeof(advance)));

    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(TestSafetyResultUpdatePublish_CallCommit(
                   &fixture,
                   generation,
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.binding,
                   &fixture.gate,
                   &fixture.payload_slot,
                   committed_at_ms + UINT64_C(1),
                   &prepared,
                   &advance) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_PREPARED_MISMATCH);
    TEST_CHECK(TestSafetyResultUpdatePublish_IsZero(
        &advance, sizeof(advance)));

    changed_prepared = prepared;
    changed_prepared.prepared_crc32c ^= 1U;
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(TestSafetyResultUpdatePublish_CommitFixture(
                   &fixture,
                   committed_at_ms,
                   &changed_prepared,
                   &advance) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_PREPARED_INVALID);
    TEST_CHECK(TestSafetyResultUpdatePublish_IsZero(
        &advance, sizeof(advance)));

    changed_prepared = prepared;
    changed_prepared.expected_position_unit_contract_id++;
    TestSafetyResultUpdatePublish_SealPrepared(&changed_prepared);
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(TestSafetyResultUpdatePublish_CommitFixture(
                   &fixture,
                   committed_at_ms,
                   &changed_prepared,
                   &advance) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_PREPARED_MISMATCH);
    TEST_CHECK(TestSafetyResultUpdatePublish_IsZero(
        &advance, sizeof(advance)));

    TEST_CHECK(TestSafetyResultUpdatePublish_CommitFixture(
                   &fixture, committed_at_ms, &prepared, &advance) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_OK);
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(TestSafetyResultUpdatePublish_CommitFixture(
                   &fixture, committed_at_ms, &prepared, &advance) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_CAPABILITY_REPLAYED);
    TEST_CHECK(TestSafetyResultUpdatePublish_IsZero(
        &advance, sizeof(advance)));
    return 0U;
}

/* owner 在动作截止点提交故障锁定，关闭门并原样保留旧 payload 槽。 */
static uint32_t TestSafetyResultUpdatePublish_CommittedFaultLocked(void)
{
    TestSafetyResultUpdatePublishFixture fixture;
    TestSafetyResultUpdatePublishFixture before;
    SafetyResultUpdatePublishCandidatePrepared prepared;
    SafetyResultUpdatePublishCandidateAdvance advance;
    SafetyResultSnapshotCandidatePayload snapshot;
    uint64_t committed_at_ms;

    TEST_CHECK(TestSafetyResultUpdatePublish_MakeFixture(&fixture) == 0U);
    before = fixture;
    committed_at_ms = fixture.owner.runtime.pending_deadline_ms;
    TEST_CHECK(committed_at_ms < fixture.stable_state.consume_deadline_ms);
    TEST_CHECK(TestSafetyResultUpdatePublish_PrepareFixture(
                   &fixture, committed_at_ms, &prepared) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyResultUpdatePublish_CommitFixture(
                   &fixture, committed_at_ms, &prepared, &advance) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED);
    TEST_CHECK(advance.port_advance.owner_advance.next_state.runtime.state ==
               SAFETY_RUNTIME_STATE_FAULT_LOCKED);
    TEST_CHECK(TestSafetyResultUpdatePublish_IsZero(
        &advance.port_advance.published_content,
        sizeof(advance.port_advance.published_content)));
    TEST_CHECK(memcmp(
                   &advance.port_advance.consumed_capability,
                   &fixture.capability,
                   sizeof(fixture.capability)) == 0);
    TEST_CHECK(advance.next_gate.gate_state ==
               (uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TRIP_CLOSED);
    TEST_CHECK(advance.next_gate.gate_epoch ==
               (fixture.gate.gate_epoch + 1U));
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&advance.next_gate));
    TEST_CHECK(advance.next_gate.active_content_crc32c == 0U);
    TEST_CHECK(advance.next_gate.active_content_crc32c_inverse == 0U);
    TEST_CHECK(advance.next_gate.active_read_deadline_ms == UINT64_C(0));
    TEST_CHECK(advance.next_gate.active_committed_at_ms == UINT64_C(0));
    TEST_CHECK(advance.next_gate.pending_sensor_sample_counter == 0U);
    TEST_CHECK(advance.next_gate.prepared_sensor_sample_counter == 0U);
    TEST_CHECK(memcmp(
                   &advance.next_payload_slot,
                   &fixture.payload_slot,
                   sizeof(fixture.payload_slot)) == 0);
    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    TEST_CHECK(TestSafetyResultUpdatePublish_ReadSnapshot(
                   &fixture,
                   &advance.next_gate,
                   &advance.next_payload_slot,
                   &snapshot) !=
               SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyResultUpdatePublish_IsZero(
        &snapshot, sizeof(snapshot)));
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(TestSafetyResultUpdatePublish_CommitFixture(
                   &fixture, committed_at_ms, &prepared, &advance) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_CAPABILITY_REPLAYED);
    TEST_CHECK(TestSafetyResultUpdatePublish_IsZero(
        &advance, sizeof(advance)));
    TEST_CHECK(memcmp(&fixture, &before, sizeof(fixture)) == 0);
    return 0U;
}

/* 代表性空指针失败清零输出，且不得提前退休能力。 */
static uint32_t TestSafetyResultUpdatePublish_NullArguments(void)
{
    TestSafetyResultUpdatePublishFixture fixture;
    SafetyResultUpdatePublishCandidatePrepared prepared;
    SafetyResultUpdatePublishCandidatePrepared output;
    SafetyResultUpdatePublishCandidateAdvance advance;
    uint64_t committed_at_ms;

    TEST_CHECK(TestSafetyResultUpdatePublish_MakeFixture(&fixture) == 0U);
    committed_at_ms = fixture.owner.runtime.last_now_ms;
    TEST_CHECK(TestSafetyResultUpdatePublish_PrepareFixture(
                   &fixture, committed_at_ms, &prepared) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_OK);

    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyResultUpdatePublishCandidate_Prepare(
                   NULL,
                   fixture.owner.binding.runtime_generation,
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_UPDATE_POSITION_UNIT,
                   &fixture.config,
                   &fixture.stable_state,
                   &fixture.binding,
                   &fixture.capability,
                   &fixture.gate,
                   &fixture.payload_slot,
                   committed_at_ms,
                   &output) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyResultUpdatePublish_IsZero(&output, sizeof(output)));
    TEST_CHECK(SafetyResultUpdatePublishCandidate_Prepare(
                   &fixture.owner_context,
                   fixture.owner.binding.runtime_generation,
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_UPDATE_POSITION_UNIT,
                   &fixture.config,
                   &fixture.stable_state,
                   &fixture.binding,
                   &fixture.capability,
                   &fixture.gate,
                   &fixture.payload_slot,
                   committed_at_ms,
                   NULL) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_INVALID_ARGUMENT);

    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(SafetyResultUpdatePublishCandidate_Commit(
                   &fixture.owner_context,
                   fixture.owner.binding.runtime_generation,
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_UPDATE_POSITION_UNIT,
                   &fixture.config,
                   &fixture.stable_state,
                   &fixture.binding,
                   &fixture.capability,
                   &fixture.gate,
                   &fixture.payload_slot,
                   committed_at_ms,
                   NULL,
                   &advance) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyResultUpdatePublish_IsZero(
        &advance, sizeof(advance)));
    TEST_CHECK(SafetyResultUpdatePublishCandidate_Commit(
                   &fixture.owner_context,
                   fixture.owner.binding.runtime_generation,
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_UPDATE_POSITION_UNIT,
                   &fixture.config,
                   &fixture.stable_state,
                   &fixture.binding,
                   &fixture.capability,
                   &fixture.gate,
                   &fixture.payload_slot,
                   committed_at_ms,
                   &prepared,
                   NULL) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyResultUpdatePublish_CommitFixture(
                   &fixture, committed_at_ms, &prepared, &advance) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_OK);
    return 0U;
}

/* 精确及双向部分重叠先拒绝且不写 arena；正常能力随后仍可提交。 */
static uint32_t TestSafetyResultUpdatePublish_OverlapCoverage(void)
{
    TestSafetyResultUpdatePublishFixture fixture;
    SafetyResultUpdatePublishCandidatePrepared prepared;
    SafetyResultUpdatePublishCandidatePrepared output;
    SafetyResultUpdatePublishCandidateAdvance advance;
    TestSafetyResultUpdatePublishAliasArena arena;
    unsigned char before[sizeof(arena.bytes)];
    uint64_t committed_at_ms;

    TEST_CHECK(TestSafetyResultUpdatePublish_MakeFixture(&fixture) == 0U);
    committed_at_ms = fixture.owner.runtime.last_now_ms;
    TEST_CHECK(TestSafetyResultUpdatePublish_PrepareFixture(
                   &fixture, committed_at_ms, &prepared) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_OK);

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(before, arena.bytes, sizeof(before));
    TEST_CHECK(SafetyResultUpdatePublishCandidate_Prepare(
                   &fixture.owner_context,
                   fixture.owner.binding.runtime_generation,
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_UPDATE_POSITION_UNIT,
                   &fixture.config,
                   &fixture.stable_state,
                   &fixture.binding,
                   &fixture.capability,
                   (const SafetyResultGateCandidateState *)
                       &arena.bytes[0],
                   (const SafetyResultPayloadSeqlockCandidateSlot *)
                       &arena.bytes[0],
                   committed_at_ms,
                   &output) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(arena.bytes, before, sizeof(before)) == 0);

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(before, arena.bytes, sizeof(before));
    TEST_CHECK(SafetyResultUpdatePublishCandidate_Prepare(
                   &fixture.owner_context,
                   fixture.owner.binding.runtime_generation,
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_UPDATE_POSITION_UNIT,
                   &fixture.config,
                   &fixture.stable_state,
                   &fixture.binding,
                   &fixture.capability,
                   (const SafetyResultGateCandidateState *)
                       &arena.bytes[0],
                   (const SafetyResultPayloadSeqlockCandidateSlot *)
                       &arena.bytes[TEST_UPDATE_ALIAS_SHIFT],
                   committed_at_ms,
                   &output) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(arena.bytes, before, sizeof(before)) == 0);

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(before, arena.bytes, sizeof(before));
    TEST_CHECK(SafetyResultUpdatePublishCandidate_Prepare(
                   &fixture.owner_context,
                   fixture.owner.binding.runtime_generation,
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_UPDATE_POSITION_UNIT,
                   &fixture.config,
                   &fixture.stable_state,
                   &fixture.binding,
                   &fixture.capability,
                   (const SafetyResultGateCandidateState *)
                       &arena.bytes[TEST_UPDATE_ALIAS_SHIFT],
                   (const SafetyResultPayloadSeqlockCandidateSlot *)
                       &arena.bytes[0],
                   committed_at_ms,
                   &output) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(arena.bytes, before, sizeof(before)) == 0);

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(before, arena.bytes, sizeof(before));
    TEST_CHECK(TestSafetyResultUpdatePublish_CallCommit(
                   &fixture,
                   fixture.owner.binding.runtime_generation,
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.binding,
                   &fixture.gate,
                   &fixture.payload_slot,
                   committed_at_ms,
                   (const SafetyResultUpdatePublishCandidatePrepared *)
                       &arena.bytes[0],
                   (SafetyResultUpdatePublishCandidateAdvance *)
                       &arena.bytes[TEST_UPDATE_ALIAS_SHIFT]) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(arena.bytes, before, sizeof(before)) == 0);

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(before, arena.bytes, sizeof(before));
    TEST_CHECK(TestSafetyResultUpdatePublish_CallCommit(
                   &fixture,
                   fixture.owner.binding.runtime_generation,
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.binding,
                   &fixture.gate,
                   &fixture.payload_slot,
                   committed_at_ms,
                   (const SafetyResultUpdatePublishCandidatePrepared *)
                       &arena.bytes[TEST_UPDATE_ALIAS_SHIFT],
                   (SafetyResultUpdatePublishCandidateAdvance *)
                       &arena.bytes[0]) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(arena.bytes, before, sizeof(before)) == 0);
    TEST_CHECK(TestSafetyResultUpdatePublish_CommitFixture(
                   &fixture, committed_at_ms, &prepared, &advance) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_OK);
    return 0U;
}

/* 相邻对象不共享字节，应正常完成一次 N+1 更新。 */
static uint32_t TestSafetyResultUpdatePublish_AdjacentObjects(void)
{
    TestSafetyResultUpdatePublishFixture fixture;
    TestSafetyResultUpdatePublishAdjacentArena arena;
    uint64_t committed_at_ms;

    TEST_CHECK(TestSafetyResultUpdatePublish_MakeFixture(&fixture) == 0U);
    (void)memset(&arena, 0, sizeof(arena));
    arena.gate = fixture.gate;
    arena.slot = fixture.payload_slot;
    committed_at_ms = fixture.owner.runtime.last_now_ms;
    TEST_CHECK(SafetyResultUpdatePublishCandidate_Prepare(
                   &fixture.owner_context,
                   fixture.owner.binding.runtime_generation,
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_UPDATE_POSITION_UNIT,
                   &fixture.config,
                   &fixture.stable_state,
                   &fixture.binding,
                   &fixture.capability,
                   &arena.gate,
                   &arena.slot,
                   committed_at_ms,
                   &arena.prepared) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultUpdatePublishCandidate_Commit(
                   &fixture.owner_context,
                   fixture.owner.binding.runtime_generation,
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_UPDATE_POSITION_UNIT,
                   &fixture.config,
                   &fixture.stable_state,
                   &fixture.binding,
                   &fixture.capability,
                   &arena.gate,
                   &arena.slot,
                   committed_at_ms,
                   &arena.prepared,
                   &arena.advance) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_OK);
    TEST_CHECK(arena.advance.next_payload_slot.sequence == 4U);
    return 0U;
}

/* 最后一次普通更新到 MAX_NORMAL，下一次输入宣布进入吸收终止态。 */
static uint32_t TestSafetyResultUpdatePublish_TerminalSequence(void)
{
    TestSafetyResultUpdatePublishFixture fixture;
    SafetyResultUpdatePublishCandidatePrepared prepared;
    SafetyResultUpdatePublishCandidateAdvance advance;
    SafetyResultGateCandidateInputIdentity identity;
    SafetyResultGateCandidateState terminal_gate;
    uint64_t committed_at_ms;

    TEST_CHECK(TestSafetyResultUpdatePublish_MakeFixture(&fixture) == 0U);
    fixture.gate.last_payload_even_sequence =
        SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_MAX_NORMAL - 2U;
    fixture.payload_slot.sequence =
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_MAX_NORMAL - 2U;
    TestSafetyResultUpdatePublish_ResealGate(&fixture.gate);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&fixture.gate));
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_IsValid(
        &fixture.payload_slot));

    committed_at_ms = fixture.owner.runtime.last_now_ms;
    TEST_CHECK(TestSafetyResultUpdatePublish_PrepareFixture(
                   &fixture, committed_at_ms, &prepared) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_OK);
    TEST_CHECK(prepared.committed_payload_slot.sequence ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_MAX_NORMAL);
    TEST_CHECK(TestSafetyResultUpdatePublish_CommitFixture(
                   &fixture, committed_at_ms, &prepared, &advance) ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_OK);
    TEST_CHECK(advance.next_gate.last_payload_even_sequence ==
               SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_MAX_NORMAL);

    identity.context.boot_incarnation_id =
        fixture.owner_context.boot_incarnation_id;
    identity.context.safety_session_epoch_id =
        fixture.owner_context.safety_session_epoch_id;
    identity.context.time_domain_id = fixture.owner_context.time_domain_id;
    identity.context.config_generation =
        fixture.owner_context.config_generation;
    identity.context.config_crc32c = fixture.owner_context.config_crc32c;
    identity.source_input_content_crc32c =
        fixture.source_input.content_crc32c;
    identity.source_input_content_crc32c_inverse =
        fixture.source_input.content_crc32c_inverse;
    identity.sensor_sample_counter =
        fixture.source_input.sensor_sample_counter;
    TEST_CHECK(SafetyResultGateCandidate_AnnounceInputPending(
                   &advance.next_gate,
                   &identity,
                   &terminal_gate) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&terminal_gate));
    TEST_CHECK(terminal_gate.gate_state ==
               (uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TERMINAL_CLOSED);
    TEST_CHECK(terminal_gate.last_payload_even_sequence ==
               SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_TERMINAL_EVEN);
    return 0U;
}

/* 依次执行正常更新、变化拒绝、损坏重放、故障提交和边界覆盖。 */
int main(void)
{
    uint32_t result;

    result = TestSafetyResultUpdatePublish_NormalUpdate();
    if (result == 0U) {
        result = TestSafetyResultUpdatePublish_DriftDamageAndReplay();
    }
    if (result == 0U) {
        result = TestSafetyResultUpdatePublish_CommittedFaultLocked();
    }
    if (result == 0U) {
        result = TestSafetyResultUpdatePublish_NullArguments();
    }
    if (result == 0U) {
        result = TestSafetyResultUpdatePublish_OverlapCoverage();
    }
    if (result == 0U) {
        result = TestSafetyResultUpdatePublish_AdjacentObjects();
    }
    if (result == 0U) {
        result = TestSafetyResultUpdatePublish_TerminalSequence();
    }
    return (result == 0U) ? 0 : (int)result;
}
