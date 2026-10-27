/*
 * 测试职责：验证 host-only 两阶段安全结果发布的同源绑定、提交和失败关闭语义。
 * 执行边界：只使用合成纯值和进程内 fake port，不访问产品入口、硬件或正式 authority。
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

#define TEST_PUBLISH_BOOT_ID UINT64_C(0x1020304050607080)
#define TEST_PUBLISH_SESSION_ID UINT64_C(0x1122334455667788)
#define TEST_PUBLISH_PORT_INCARNATION UINT64_C(0x8877665544332211)
#define TEST_PUBLISH_TIME_DOMAIN UINT32_C(3)
#define TEST_PUBLISH_POSITION_UNIT UINT32_C(11)
#define TEST_PUBLISH_POSITION_RAW 5000
#define TEST_PUBLISH_POSITION_01MM 50000
#define TEST_PUBLISH_GATE_EPOCH UINT32_C(1)
#define TEST_PUBLISH_POST_STOP_COUNTER UINT32_C(42)
#define TEST_PUBLISH_DEADLINE_MS UINT64_C(7000)
#define TEST_PUBLISH_ALIAS_SHIFT 8UL

/* 一次真实 owner/stable 观测链产生的完整发布输入。 */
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
} TestSafetyResultPublishFixture;

/* 对 Prepare/Commit 的外部对象统一保存类型正确的调用指针。 */
typedef struct {
    const SafetyRuntimeOwnerCandidateContext *owner_context;
    const SafetyRuntimeOwnerCandidateState *owner;
    const SafetyFixedFrequencyInputProjectionContext *input_context;
    const SafetyPositionCoordinateCandidate *position_contract;
    const SafetyConfigSnapshot *config;
    const SafetyStableResultCandidateState *stable;
    const SafetyRuntimeResultBindingCandidate *binding;
    const SafetyRuntimeResultPortCandidateCapability *capability;
    const SafetyResultGateCandidateState *gate;
    const SafetyResultPayloadSeqlockCandidateSlot *slot;
    const SafetyResultPublishCandidatePrepared *prepared;
    SafetyResultPublishCandidatePrepared *out_prepared;
    SafetyResultPublishCandidateAdvance *out_advance;
} TestSafetyResultPublishArguments;

/* 外部对象编号用于穷举 exact alias 无序对。 */
typedef enum {
    TEST_PUBLISH_OBJECT_OWNER_CONTEXT = 0,
    TEST_PUBLISH_OBJECT_OWNER,
    TEST_PUBLISH_OBJECT_INPUT_CONTEXT,
    TEST_PUBLISH_OBJECT_POSITION_CONTRACT,
    TEST_PUBLISH_OBJECT_CONFIG,
    TEST_PUBLISH_OBJECT_STABLE,
    TEST_PUBLISH_OBJECT_BINDING,
    TEST_PUBLISH_OBJECT_CAPABILITY,
    TEST_PUBLISH_OBJECT_GATE,
    TEST_PUBLISH_OBJECT_SLOT,
    TEST_PUBLISH_OBJECT_PREPARED,
    TEST_PUBLISH_OBJECT_ADVANCE,
    TEST_PUBLISH_OBJECT_COUNT
} TestSafetyResultPublishObject;

/*
 * MISRA C:2012 Rule 19.2 偏离候选：union 只为 host-only 故意别名提供最大对齐存储。
 * Rule 11.5/11.3 偏离候选：void 地址只在预期前置拒绝的无效调用中转成对象指针。
 */
typedef union {
    max_align_t alignment;
    unsigned char bytes[sizeof(SafetyResultPublishCandidateAdvance) + 128U];
} TestSafetyResultPublishAliasArena;

/* 连续字段证明三个发布阶段对象的边界相邻不会被误判。 */
typedef struct {
    SafetyResultGateCandidateState gate;
    SafetyResultPayloadSeqlockCandidateSlot slot;
    SafetyResultPublishCandidatePrepared prepared;
    SafetyResultPublishCandidateAdvance advance;
} TestSafetyResultPublishAdjacentArena;

_Static_assert(sizeof(SafetyResultPublishCandidatePrepared) ==
                   SAFETY_RESULT_PUBLISH_CANDIDATE_PREPARED_SIZE,
               "result publish prepared must remain 744 bytes");
_Static_assert(
    SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_OK == 0,
    "result publish normal result raw value changed");
_Static_assert(
    SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED == 1,
    "result publish fault result raw value changed");
_Static_assert(
    offsetof(TestSafetyResultPublishAdjacentArena, slot) ==
        sizeof(SafetyResultGateCandidateState),
    "adjacent gate and slot must share one boundary");
_Static_assert(
    offsetof(TestSafetyResultPublishAdjacentArena, prepared) ==
        offsetof(TestSafetyResultPublishAdjacentArena, slot) +
            sizeof(SafetyResultPayloadSeqlockCandidateSlot),
    "adjacent slot and prepared must share one boundary");
_Static_assert(
    offsetof(TestSafetyResultPublishAdjacentArena, advance) ==
        offsetof(TestSafetyResultPublishAdjacentArena, prepared) +
            sizeof(SafetyResultPublishCandidatePrepared),
    "adjacent prepared and advance must share one boundary");
_Static_assert(
    TEST_PUBLISH_ALIAS_SHIFT < sizeof(SafetyResultGateCandidateState),
    "partial alias shift must remain inside every selected object");

/* 对象表示只通过字符类型读取，符合字符指针例外。 */
#define TestSafetyResultPublish_IsZero(object_, object_size_) \
    SafetyTest_AreBytesZero(                     \
        (const unsigned char *)(object_), (object_size_))

/* 构造固定源、固定基线和固定工程单位的位置合同。 */
static bool TestSafetyResultPublish_MakePositionContract(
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
    definition.engineering_unit_contract_id = TEST_PUBLISH_POSITION_UNIT;
    definition.position_count_mode =
        (uint32_t)SAFETY_POSITION_COORDINATE_CANDIDATE_COUNT_MODE_ENCODER;
    definition.position_source_auto_switch =
        SAFETY_POSITION_COORDINATE_CANDIDATE_AUTO_SWITCH_DISABLED;
    definition.raw_baseline_receipt_tag = 13U;
    definition.raw_baseline_count = TEST_PUBLISH_POSITION_RAW;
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
static SafetyRuntimeEvent TestSafetyResultPublish_MakeEvent(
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
static SafetyRuntimeEvent TestSafetyResultPublish_MakeCompletionEvent(
    const SafetyRuntimeAction *action,
    uint64_t completed_at_ms)
{
    SafetyRuntimeEvent event = TestSafetyResultPublish_MakeEvent(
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
static SafetyInputAssembly TestSafetyResultPublish_MakeAssembly(
    const TestSafetyResultPublishFixture *fixture,
    uint32_t sample_counter,
    uint64_t now_ms)
{
    SafetyInputAssembly assembly;

    (void)memset(&assembly, 0, sizeof(assembly));
    assembly.context.boot_incarnation_id = TEST_PUBLISH_BOOT_ID;
    assembly.context.safety_session_epoch_id = TEST_PUBLISH_SESSION_ID;
    assembly.context.time_domain_id = TEST_PUBLISH_TIME_DOMAIN;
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
        TEST_PUBLISH_POST_STOP_COUNTER;
    assembly.context.post_stop.stop_receipt_tag = 9003U;
    assembly.context.post_stop.stop_confirmed_at_ms = UINT64_C(1007);
    assembly.context.post_stop.input_deadline_ms =
        TEST_PUBLISH_DEADLINE_MS;

    assembly.sensor.boot_incarnation_id = TEST_PUBLISH_BOOT_ID;
    assembly.sensor.capture_epoch_id = TEST_PUBLISH_SESSION_ID;
    assembly.sensor.time_domain_id = TEST_PUBLISH_TIME_DOMAIN;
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

    assembly.position.boot_incarnation_id = TEST_PUBLISH_BOOT_ID;
    assembly.position.capture_epoch_id = TEST_PUBLISH_SESSION_ID;
    assembly.position.time_domain_id = TEST_PUBLISH_TIME_DOMAIN;
    assembly.position.generation_before = 3000U + sample_counter;
    assembly.position.generation_after = 3000U + sample_counter;
    assembly.position.value_receipt_tag = 4000U + sample_counter;
    assembly.position.position_raw_count = TEST_PUBLISH_POSITION_RAW;
    assembly.position.capture_time_ms = now_ms;

    assembly.motion.boot_incarnation_id = TEST_PUBLISH_BOOT_ID;
    assembly.motion.capture_epoch_id = TEST_PUBLISH_SESSION_ID;
    assembly.motion.time_domain_id = TEST_PUBLISH_TIME_DOMAIN;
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

/*
 * 沿真实 owner 事件和 43/44/45 已观测转换建立发布输入。
 * owner 与 stable 只在同轮两个结果均成功后成对提交测试值。
 */
static uint32_t TestSafetyResultPublish_MakeFixture(
    TestSafetyResultPublishFixture *fixture)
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
    TEST_CHECK(TestSafetyResultPublish_MakePositionContract(
        &fixture->position_contract));

    fixture->owner_context.boot_incarnation_id = TEST_PUBLISH_BOOT_ID;
    fixture->owner_context.safety_session_epoch_id =
        TEST_PUBLISH_SESSION_ID;
    fixture->owner_context.time_domain_id = TEST_PUBLISH_TIME_DOMAIN;
    fixture->owner_context.config_generation =
        fixture->config.source_param_generation;
    fixture->owner_context.config_crc32c = fixture->config.config_crc32c;
    fixture->input_context.boot_incarnation_id = TEST_PUBLISH_BOOT_ID;
    fixture->input_context.safety_session_epoch_id =
        TEST_PUBLISH_SESSION_ID;
    fixture->input_context.time_domain_id = TEST_PUBLISH_TIME_DOMAIN;
    fixture->input_context.config_generation =
        fixture->config.source_param_generation;
    fixture->input_context.config_crc32c = fixture->config.config_crc32c;
    fixture->input_context.consume_deadline_ms =
        TEST_PUBLISH_DEADLINE_MS;

    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(
                   &fixture->owner_context,
                   &fixture->owner) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    event = TestSafetyResultPublish_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED, UINT64_C(1000));
    event.start_config = runtime_config;
    TEST_CHECK(SafetyTest_TickOwner(
        &fixture->owner_context, &fixture->owner, &event, &advance));
    TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_SENSOR_START);
    event = TestSafetyResultPublish_MakeCompletionEvent(
        &advance.action, UINT64_C(1001));
    TEST_CHECK(SafetyTest_TickOwner(
        &fixture->owner_context, &fixture->owner, &event, &advance));

    event = TestSafetyResultPublish_MakeEvent(
        SAFETY_RUNTIME_EVENT_SAMPLE_READY, UINT64_C(1002));
    event.sample.frequency_hz_x1000 =
        fixture->algorithm_config.target_frequency_hz_x1000 +
        fixture->algorithm_config.deadband_hz_x1000 + 1U;
    event.sample.sample_counter = 41U;
    event.sample.position_01mm = TEST_PUBLISH_POSITION_01MM;
    event.sample.quality_ok = 1U;
    TEST_CHECK(SafetyTest_TickOwner(
        &fixture->owner_context, &fixture->owner, &event, &advance));
    TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_MOTION_MOVE);
    event = TestSafetyResultPublish_MakeCompletionEvent(
        &advance.action, UINT64_C(1004));
    TEST_CHECK(SafetyTest_TickOwner(
        &fixture->owner_context, &fixture->owner, &event, &advance));

    event = TestSafetyResultPublish_MakeEvent(
        SAFETY_RUNTIME_EVENT_SAMPLE_READY, UINT64_C(1005));
    event.sample.frequency_hz_x1000 =
        fixture->algorithm_config.target_frequency_hz_x1000;
    event.sample.sample_counter = TEST_PUBLISH_POST_STOP_COUNTER;
    event.sample.position_01mm = TEST_PUBLISH_POSITION_01MM;
    event.sample.quality_ok = 1U;
    TEST_CHECK(SafetyTest_TickOwner(
        &fixture->owner_context, &fixture->owner, &event, &advance));
    TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_MOTION_STOP);
    event = TestSafetyResultPublish_MakeCompletionEvent(
        &advance.action, UINT64_C(1007));
    TEST_CHECK(SafetyTest_TickOwner(
        &fixture->owner_context, &fixture->owner, &event, &advance));

    TEST_CHECK(SafetyResultGateCandidate_Init(&fixture->gate) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    gate_context.boot_incarnation_id = TEST_PUBLISH_BOOT_ID;
    gate_context.safety_session_epoch_id = TEST_PUBLISH_SESSION_ID;
    gate_context.time_domain_id = TEST_PUBLISH_TIME_DOMAIN;
    gate_context.config_generation =
        fixture->config.source_param_generation;
    gate_context.config_crc32c = fixture->config.config_crc32c;
    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   &fixture->gate,
                   &gate_context,
                   &fixture->gate) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(fixture->gate.gate_epoch == TEST_PUBLISH_GATE_EPOCH);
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
        assembly = TestSafetyResultPublish_MakeAssembly(
            fixture, sample_counter, now_ms);
        TEST_CHECK(SafetyInputSnapshot_Build(
                       &assembly,
                       &fixture->source_input) ==
                   SAFETY_INPUT_SNAPSHOT_RESULT_OK);
        event = TestSafetyResultPublish_MakeEvent(
            SAFETY_RUNTIME_EVENT_SAMPLE_READY, now_ms);
        event.sample.frequency_hz_x1000 =
            fixture->source_input.frequency_hz_x1000;
        event.sample.sample_counter =
            fixture->source_input.sensor_sample_counter;
        event.sample.data_age_ms =
            fixture->source_input.sensor_effective_age_ms;
        event.sample.position_01mm = TEST_PUBLISH_POSITION_01MM;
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
    TEST_CHECK(SafetyStableResultCandidate_OwnerStateMatches(
        &fixture->config,
        &fixture->stable_state,
        &fixture->owner.runtime.fixed_frequency_state));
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
                   TEST_PUBLISH_POSITION_UNIT,
                   fixture->gate.gate_epoch,
                   &fixture->binding) ==
               SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PREPARED_OK);
    TEST_CHECK(memcmp(
                   &fixture->binding.result_content,
                   &fixture->stable_content,
                   sizeof(fixture->stable_content)) == 0);

    SafetyRuntimeResultPortCandidate_ValidationReset();
    TEST_CHECK(SafetyRuntimeResultPortCandidate_Init(
                   TEST_PUBLISH_PORT_INCARNATION) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &fixture->owner,
                   &fixture->input_context,
                   &fixture->position_contract,
                   TEST_PUBLISH_POSITION_UNIT,
                   &fixture->binding,
                   &fixture->capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    return 0U;
}

/* 使用固定夹具参数调用 Prepare。 */
static SafetyResultPublishCandidateResult
TestSafetyResultPublish_PrepareFixture(
    const TestSafetyResultPublishFixture *fixture,
    uint64_t committed_at_ms,
    SafetyResultPublishCandidatePrepared *out_prepared)
{
    return SafetyResultPublishCandidate_Prepare(
        &fixture->owner_context,
        fixture->owner.binding.runtime_generation,
        &fixture->owner,
        &fixture->input_context,
        &fixture->position_contract,
        TEST_PUBLISH_POSITION_UNIT,
        &fixture->config,
        &fixture->stable_state,
        &fixture->binding,
        &fixture->capability,
        &fixture->gate,
        &fixture->payload_slot,
        committed_at_ms,
        out_prepared);
}

/* 使用固定夹具参数调用 Commit。 */
static SafetyResultPublishCandidateResult
TestSafetyResultPublish_CommitFixture(
    const TestSafetyResultPublishFixture *fixture,
    uint64_t committed_at_ms,
    const SafetyResultPublishCandidatePrepared *prepared,
    SafetyResultPublishCandidateAdvance *out_advance)
{
    return SafetyResultPublishCandidate_Commit(
        &fixture->owner_context,
        fixture->owner.binding.runtime_generation,
        &fixture->owner,
        &fixture->input_context,
        &fixture->position_contract,
        TEST_PUBLISH_POSITION_UNIT,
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

/* 按协调器实现的完整对象表示 CRC 规则重封测试 prepared。 */
static void TestSafetyResultPublish_SealPrepared(
    SafetyResultPublishCandidatePrepared *prepared)
{
    unsigned char bytes[SAFETY_RESULT_PUBLISH_CANDIDATE_PREPARED_SIZE];

    (void)memcpy(bytes, prepared, sizeof(bytes));
    (void)memset(
        &bytes[offsetof(SafetyResultPublishCandidatePrepared,
                        prepared_crc32c)],
        0,
        sizeof(uint32_t) * 2U);
    prepared->prepared_crc32c =
        SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
    prepared->prepared_crc32c_inverse = ~prepared->prepared_crc32c;
}

/* 从已提交 gate/slot 构造固定五步快照观测并回读完整 payload。 */
static uint32_t TestSafetyResultPublish_ReadSnapshot(
    const TestSafetyResultPublishFixture *fixture,
    const SafetyResultPublishCandidateAdvance *advance)
{
    SafetyResultSnapshotCandidateReadObservation observation;
    SafetyResultSnapshotCandidatePayload snapshot;

    (void)memset(&observation, 0, sizeof(observation));
    observation.gate_before = advance->next_gate;
    observation.sequence_before = advance->next_payload_slot.sequence;
    observation.payload_snapshot = advance->next_payload_slot.payload;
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
    observation.sequence_after = advance->next_payload_slot.sequence;
    observation.gate_after = advance->next_gate;
    TEST_CHECK(SafetyResultSnapshotCandidate_Read(
                   &observation,
                   &snapshot) ==
               SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_OK);
    TEST_CHECK(memcmp(
                   &snapshot,
                   &advance->next_payload_slot.payload,
                   sizeof(snapshot)) == 0);
    TEST_CHECK(memcmp(
                   &snapshot.content,
                   &fixture->binding.result_content,
                   sizeof(snapshot.content)) == 0);
    return 0U;
}

/* Prepare 可重复且不修改 owner、能力、gate、slot 或 ResultPort 消费状态。 */
static uint32_t TestSafetyResultPublish_PrepareIsPure(void)
{
    TestSafetyResultPublishFixture fixture;
    TestSafetyResultPublishFixture before;
    SafetyResultPublishCandidatePrepared first;
    SafetyResultPublishCandidatePrepared second;
    SafetyResultPublishCandidateAdvance advance;
    uint64_t committed_at_ms;

    TEST_CHECK(TestSafetyResultPublish_MakeFixture(&fixture) == 0U);
    before = fixture;
    committed_at_ms = fixture.owner.runtime.last_now_ms;
    TEST_CHECK(TestSafetyResultPublish_PrepareFixture(
                   &fixture, committed_at_ms, &first) ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyResultPublish_PrepareFixture(
                   &fixture, committed_at_ms, &second) ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_OK);
    TEST_CHECK(memcmp(&first, &second, sizeof(first)) == 0);
    TEST_CHECK(memcmp(&fixture, &before, sizeof(fixture)) == 0);
    TEST_CHECK(first.expected_gate_epoch == fixture.gate.gate_epoch);
    TEST_CHECK(first.actual_payload_even_sequence == 2U);

    TEST_CHECK(TestSafetyResultPublish_CommitFixture(
                   &fixture, committed_at_ms, &first, &advance) ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_OK);
    TEST_CHECK(advance.next_gate.gate_state ==
               (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN);
    TEST_CHECK(advance.next_payload_slot.state ==
               (uint32_t)
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_COMMITTED);
    TEST_CHECK(advance.next_gate.last_payload_even_sequence ==
               advance.next_payload_slot.sequence);
    TEST_CHECK(advance.port_advance.owner_advance.next_state.runtime
                   .result_published == 1U);
    TEST_CHECK(memcmp(
                   &advance.port_advance.published_content,
                   &fixture.binding.result_content,
                   sizeof(fixture.binding.result_content)) == 0);
    TEST_CHECK(TestSafetyResultPublish_ReadSnapshot(
                   &fixture, &advance) == 0U);
    return 0U;
}

/* Prepare 后任何 canonical 相位或绑定输入变化都在端口提交前被拒绝。 */
static uint32_t TestSafetyResultPublish_CurrentInputChanges(void)
{
    TestSafetyResultPublishFixture fixture;
    SafetyResultPublishCandidatePrepared prepared;
    SafetyResultPublishCandidateAdvance advance;
    SafetyRuntimeOwnerCandidateState changed_owner;
    SafetyFixedFrequencyInputProjectionContext changed_input;
    SafetyStableResultCandidateState changed_stable;
    SafetyResultGateCandidateState changed_gate;
    SafetyResultPayloadSeqlockCandidateSlot changed_slot;
    SafetyConfigSnapshot changed_config;
    uint64_t committed_at_ms;

    TEST_CHECK(TestSafetyResultPublish_MakeFixture(&fixture) == 0U);
    committed_at_ms = fixture.owner.runtime.last_now_ms;
    TEST_CHECK(TestSafetyResultPublish_PrepareFixture(
                   &fixture, committed_at_ms, &prepared) ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_OK);

    changed_owner = fixture.owner;
    changed_owner.binding.runtime_generation++;
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(SafetyResultPublishCandidate_Commit(
                   &fixture.owner_context,
                   fixture.owner.binding.runtime_generation,
                   &changed_owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PUBLISH_POSITION_UNIT,
                   &fixture.config,
                   &fixture.stable_state,
                   &fixture.binding,
                   &fixture.capability,
                   &fixture.gate,
                   &fixture.payload_slot,
                   committed_at_ms,
                   &prepared,
                   &advance) ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_PREPARED_MISMATCH);
    TEST_CHECK(TestSafetyResultPublish_IsZero(&advance, sizeof(advance)));

    changed_gate = prepared.open_gate;
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(SafetyResultPublishCandidate_Commit(
                   &fixture.owner_context,
                   fixture.owner.binding.runtime_generation,
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PUBLISH_POSITION_UNIT,
                   &fixture.config,
                   &fixture.stable_state,
                   &fixture.binding,
                   &fixture.capability,
                   &changed_gate,
                   &fixture.payload_slot,
                   committed_at_ms,
                   &prepared,
                   &advance) ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_PREPARED_MISMATCH);
    TEST_CHECK(TestSafetyResultPublish_IsZero(&advance, sizeof(advance)));

    changed_slot = prepared.committed_payload_slot;
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(SafetyResultPublishCandidate_Commit(
                   &fixture.owner_context,
                   fixture.owner.binding.runtime_generation,
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PUBLISH_POSITION_UNIT,
                   &fixture.config,
                   &fixture.stable_state,
                   &fixture.binding,
                   &fixture.capability,
                   &fixture.gate,
                   &changed_slot,
                   committed_at_ms,
                   &prepared,
                   &advance) ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_PREPARED_MISMATCH);
    TEST_CHECK(TestSafetyResultPublish_IsZero(&advance, sizeof(advance)));

    changed_input = fixture.input_context;
    changed_input.consume_deadline_ms++;
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(SafetyResultPublishCandidate_Commit(
                   &fixture.owner_context,
                   fixture.owner.binding.runtime_generation,
                   &fixture.owner,
                   &changed_input,
                   &fixture.position_contract,
                   TEST_PUBLISH_POSITION_UNIT,
                   &fixture.config,
                   &fixture.stable_state,
                   &fixture.binding,
                   &fixture.capability,
                   &fixture.gate,
                   &fixture.payload_slot,
                   committed_at_ms,
                   &prepared,
                   &advance) ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_PREPARED_MISMATCH);
    TEST_CHECK(TestSafetyResultPublish_IsZero(&advance, sizeof(advance)));

    changed_stable = fixture.stable_state;
    changed_stable.state_crc32c ^= UINT32_C(1);
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(SafetyResultPublishCandidate_Commit(
                   &fixture.owner_context,
                   fixture.owner.binding.runtime_generation,
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PUBLISH_POSITION_UNIT,
                   &fixture.config,
                   &changed_stable,
                   &fixture.binding,
                   &fixture.capability,
                   &fixture.gate,
                   &fixture.payload_slot,
                   committed_at_ms,
                   &prepared,
                   &advance) ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_PREPARED_MISMATCH);
    TEST_CHECK(TestSafetyResultPublish_IsZero(&advance, sizeof(advance)));

    changed_config = fixture.config;
    changed_config.config_crc32c ^= UINT32_C(1);
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(SafetyResultPublishCandidate_Commit(
                   &fixture.owner_context,
                   fixture.owner.binding.runtime_generation,
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PUBLISH_POSITION_UNIT,
                   &changed_config,
                   &fixture.stable_state,
                   &fixture.binding,
                   &fixture.capability,
                   &fixture.gate,
                   &fixture.payload_slot,
                   committed_at_ms,
                   &prepared,
                   &advance) ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_PREPARED_MISMATCH);
    TEST_CHECK(TestSafetyResultPublish_IsZero(&advance, sizeof(advance)));

    TEST_CHECK(TestSafetyResultPublish_CommitFixture(
                   &fixture, committed_at_ms, &prepared, &advance) ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_OK);
    return 0U;
}

/* prepared 损坏、有效重封语义错配及成功后重放均失败关闭。 */
static uint32_t TestSafetyResultPublish_PreparedDamageAndReplay(void)
{
    TestSafetyResultPublishFixture fixture;
    SafetyResultPublishCandidatePrepared prepared;
    SafetyResultPublishCandidatePrepared damaged;
    SafetyResultPublishCandidatePrepared mismatched;
    SafetyResultPublishCandidateAdvance advance;
    uint64_t committed_at_ms;
    uint32_t damage_case;

    TEST_CHECK(TestSafetyResultPublish_MakeFixture(&fixture) == 0U);
    committed_at_ms = fixture.owner.runtime.last_now_ms;
    TEST_CHECK(TestSafetyResultPublish_PrepareFixture(
                   &fixture, committed_at_ms, &prepared) ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_OK);

    for (damage_case = 0U; damage_case < 4U; damage_case++) {
        damaged = prepared;
        switch (damage_case) {
            case 0U:
                damaged.port_prepared.capability.retry_generation ^=
                    UINT32_C(1);
                break;
            case 1U:
                damaged.open_gate.state_crc32c ^= UINT32_C(1);
                break;
            case 2U:
                damaged.fault_gate.state_crc32c ^= UINT32_C(1);
                break;
            case 3U:
                damaged.committed_payload_slot.sequence ^= UINT32_C(2);
                break;
            default:
                return (uint32_t)__LINE__;
        }
        (void)memset(&advance, 0xA5, sizeof(advance));
        TEST_CHECK(TestSafetyResultPublish_CommitFixture(
                       &fixture,
                       committed_at_ms,
                       &damaged,
                       &advance) ==
                   SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_PREPARED_INVALID);
        TEST_CHECK(TestSafetyResultPublish_IsZero(
            &advance, sizeof(advance)));
    }

    mismatched = prepared;
    mismatched.expected_position_unit_contract_id++;
    TestSafetyResultPublish_SealPrepared(&mismatched);
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(TestSafetyResultPublish_CommitFixture(
                   &fixture,
                   committed_at_ms,
                   &mismatched,
                   &advance) ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_PREPARED_MISMATCH);
    TEST_CHECK(TestSafetyResultPublish_IsZero(&advance, sizeof(advance)));

    TEST_CHECK(TestSafetyResultPublish_CommitFixture(
                   &fixture, committed_at_ms, &prepared, &advance) ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_OK);
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(TestSafetyResultPublish_CommitFixture(
                   &fixture, committed_at_ms, &prepared, &advance) ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_PREPARED_MISMATCH);
    TEST_CHECK(TestSafetyResultPublish_IsZero(&advance, sizeof(advance)));
    return 0U;
}

/* owner 在动作截止点提交故障锁定时，关闭门并原样保留旧 payload 槽。 */
static uint32_t TestSafetyResultPublish_CommittedFaultLocked(void)
{
    TestSafetyResultPublishFixture fixture;
    TestSafetyResultPublishFixture before;
    SafetyResultPublishCandidatePrepared prepared;
    SafetyResultPublishCandidateAdvance advance;
    uint64_t committed_at_ms;

    TEST_CHECK(TestSafetyResultPublish_MakeFixture(&fixture) == 0U);
    before = fixture;
    committed_at_ms = fixture.owner.runtime.pending_deadline_ms;
    TEST_CHECK(committed_at_ms < fixture.stable_state.consume_deadline_ms);
    TEST_CHECK(TestSafetyResultPublish_PrepareFixture(
                   &fixture, committed_at_ms, &prepared) ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyResultPublish_CommitFixture(
                   &fixture, committed_at_ms, &prepared, &advance) ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED);
    TEST_CHECK(advance.port_advance.owner_advance.next_state.runtime.state ==
               SAFETY_RUNTIME_STATE_FAULT_LOCKED);
    TEST_CHECK(TestSafetyResultPublish_IsZero(
        &advance.port_advance.published_content,
        sizeof(advance.port_advance.published_content)));
    TEST_CHECK(memcmp(
                   &advance.port_advance.consumed_capability,
                   &fixture.capability,
                   sizeof(fixture.capability)) == 0);
    TEST_CHECK((advance.next_gate.gate_state ==
                (uint32_t)
                    SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TRIP_CLOSED) ||
               (advance.next_gate.gate_state ==
                (uint32_t)
                    SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TERMINAL_CLOSED));
    TEST_CHECK(memcmp(
                   &advance.next_payload_slot,
                   &fixture.payload_slot,
                   sizeof(fixture.payload_slot)) == 0);
    TEST_CHECK(memcmp(&fixture, &before, sizeof(fixture)) == 0);
    return 0U;
}

/* 初始化类型正确的标准调用参数。 */
static void TestSafetyResultPublish_InitArguments(
    const TestSafetyResultPublishFixture *fixture,
    const SafetyResultPublishCandidatePrepared *prepared,
    SafetyResultPublishCandidatePrepared *out_prepared,
    SafetyResultPublishCandidateAdvance *out_advance,
    TestSafetyResultPublishArguments *arguments)
{
    arguments->owner_context = &fixture->owner_context;
    arguments->owner = &fixture->owner;
    arguments->input_context = &fixture->input_context;
    arguments->position_contract = &fixture->position_contract;
    arguments->config = &fixture->config;
    arguments->stable = &fixture->stable_state;
    arguments->binding = &fixture->binding;
    arguments->capability = &fixture->capability;
    arguments->gate = &fixture->gate;
    arguments->slot = &fixture->payload_slot;
    arguments->prepared = prepared;
    arguments->out_prepared = out_prepared;
    arguments->out_advance = out_advance;
}

/* 把一个 Prepare 对象指针指向故意别名地址。 */
static void TestSafetyResultPublish_SetPrepareObject(
    TestSafetyResultPublishArguments *arguments,
    TestSafetyResultPublishObject object,
    unsigned char *address)
{
    switch (object) {
        case TEST_PUBLISH_OBJECT_OWNER_CONTEXT:
            arguments->owner_context =
                (const SafetyRuntimeOwnerCandidateContext *)address;
            break;
        case TEST_PUBLISH_OBJECT_OWNER:
            arguments->owner =
                (const SafetyRuntimeOwnerCandidateState *)address;
            break;
        case TEST_PUBLISH_OBJECT_INPUT_CONTEXT:
            arguments->input_context =
                (const SafetyFixedFrequencyInputProjectionContext *)address;
            break;
        case TEST_PUBLISH_OBJECT_POSITION_CONTRACT:
            arguments->position_contract =
                (const SafetyPositionCoordinateCandidate *)address;
            break;
        case TEST_PUBLISH_OBJECT_CONFIG:
            arguments->config = (const SafetyConfigSnapshot *)address;
            break;
        case TEST_PUBLISH_OBJECT_STABLE:
            arguments->stable =
                (const SafetyStableResultCandidateState *)address;
            break;
        case TEST_PUBLISH_OBJECT_BINDING:
            arguments->binding =
                (const SafetyRuntimeResultBindingCandidate *)address;
            break;
        case TEST_PUBLISH_OBJECT_CAPABILITY:
            arguments->capability =
                (const SafetyRuntimeResultPortCandidateCapability *)address;
            break;
        case TEST_PUBLISH_OBJECT_GATE:
            arguments->gate =
                (const SafetyResultGateCandidateState *)address;
            break;
        case TEST_PUBLISH_OBJECT_SLOT:
            arguments->slot =
                (const SafetyResultPayloadSeqlockCandidateSlot *)address;
            break;
        case TEST_PUBLISH_OBJECT_PREPARED:
            arguments->out_prepared =
                (SafetyResultPublishCandidatePrepared *)address;
            break;
        case TEST_PUBLISH_OBJECT_ADVANCE:
        case TEST_PUBLISH_OBJECT_COUNT:
        default:
            break;
    }
}

/* 把一个 Commit 对象指针指向故意别名地址。 */
static void TestSafetyResultPublish_SetCommitObject(
    TestSafetyResultPublishArguments *arguments,
    TestSafetyResultPublishObject object,
    unsigned char *address)
{
    if (object <= TEST_PUBLISH_OBJECT_SLOT) {
        TestSafetyResultPublish_SetPrepareObject(
            arguments, object, address);
    } else if (object == TEST_PUBLISH_OBJECT_PREPARED) {
        arguments->prepared =
            (const SafetyResultPublishCandidatePrepared *)address;
    } else if (object == TEST_PUBLISH_OBJECT_ADVANCE) {
        arguments->out_advance =
            (SafetyResultPublishCandidateAdvance *)address;
    } else {
        /* 非法枚举只供 default 完整性，不进入用例。 */
    }
}

/* 使用指针参数表调用 Prepare。 */
static SafetyResultPublishCandidateResult
TestSafetyResultPublish_CallPrepare(
    const TestSafetyResultPublishArguments *arguments,
    uint64_t expected_runtime_generation,
    uint64_t committed_at_ms)
{
    return SafetyResultPublishCandidate_Prepare(
        arguments->owner_context,
        expected_runtime_generation,
        arguments->owner,
        arguments->input_context,
        arguments->position_contract,
        TEST_PUBLISH_POSITION_UNIT,
        arguments->config,
        arguments->stable,
        arguments->binding,
        arguments->capability,
        arguments->gate,
        arguments->slot,
        committed_at_ms,
        arguments->out_prepared);
}

/* 使用指针参数表调用 Commit。 */
static SafetyResultPublishCandidateResult
TestSafetyResultPublish_CallCommit(
    const TestSafetyResultPublishArguments *arguments,
    uint64_t expected_runtime_generation,
    uint64_t committed_at_ms)
{
    return SafetyResultPublishCandidate_Commit(
        arguments->owner_context,
        expected_runtime_generation,
        arguments->owner,
        arguments->input_context,
        arguments->position_contract,
        TEST_PUBLISH_POSITION_UNIT,
        arguments->config,
        arguments->stable,
        arguments->binding,
        arguments->capability,
        arguments->gate,
        arguments->slot,
        committed_at_ms,
        arguments->prepared,
        arguments->out_advance);
}

/* 所有空指针均失败；非空独立输出清零且能力仍可随后提交。 */
static uint32_t TestSafetyResultPublish_NullArguments(void)
{
    TestSafetyResultPublishFixture fixture;
    SafetyResultPublishCandidatePrepared prepared;
    SafetyResultPublishCandidatePrepared output;
    SafetyResultPublishCandidateAdvance advance;
    TestSafetyResultPublishArguments arguments;
    uint64_t committed_at_ms;
    uint32_t object;

    TEST_CHECK(TestSafetyResultPublish_MakeFixture(&fixture) == 0U);
    committed_at_ms = fixture.owner.runtime.last_now_ms;
    TEST_CHECK(TestSafetyResultPublish_PrepareFixture(
                   &fixture, committed_at_ms, &prepared) ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_OK);

    for (object = 0U; object <= (uint32_t)TEST_PUBLISH_OBJECT_PREPARED;
         object++) {
        (void)memset(&output, 0xA5, sizeof(output));
        TestSafetyResultPublish_InitArguments(
            &fixture, &prepared, &output, &advance, &arguments);
        TestSafetyResultPublish_SetPrepareObject(
            &arguments,
            (TestSafetyResultPublishObject)object,
            NULL);
        TEST_CHECK(TestSafetyResultPublish_CallPrepare(
                       &arguments,
                       fixture.owner.binding.runtime_generation,
                       committed_at_ms) ==
                   SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_INVALID_ARGUMENT);
        if (object != (uint32_t)TEST_PUBLISH_OBJECT_PREPARED) {
            TEST_CHECK(TestSafetyResultPublish_IsZero(
                &output, sizeof(output)));
        }
    }

    for (object = 0U; object < (uint32_t)TEST_PUBLISH_OBJECT_COUNT;
         object++) {
        (void)memset(&advance, 0xA5, sizeof(advance));
        TestSafetyResultPublish_InitArguments(
            &fixture, &prepared, &output, &advance, &arguments);
        TestSafetyResultPublish_SetCommitObject(
            &arguments,
            (TestSafetyResultPublishObject)object,
            NULL);
        TEST_CHECK(TestSafetyResultPublish_CallCommit(
                       &arguments,
                       fixture.owner.binding.runtime_generation,
                       committed_at_ms) ==
                   SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_INVALID_ARGUMENT);
        if (object != (uint32_t)TEST_PUBLISH_OBJECT_ADVANCE) {
            TEST_CHECK(TestSafetyResultPublish_IsZero(
                &advance, sizeof(advance)));
        }
    }
    TEST_CHECK(TestSafetyResultPublish_CommitFixture(
                   &fixture, committed_at_ms, &prepared, &advance) ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_OK);
    return 0U;
}

/* 穷举 Prepare/Commit exact alias 无序对，并覆盖代表性 partial alias。 */
static uint32_t TestSafetyResultPublish_OverlapCoverage(void)
{
    TestSafetyResultPublishFixture fixture;
    TestSafetyResultPublishFixture before;
    SafetyResultPublishCandidatePrepared prepared;
    SafetyResultPublishCandidatePrepared output;
    SafetyResultPublishCandidateAdvance advance;
    TestSafetyResultPublishArguments arguments;
    TestSafetyResultPublishAliasArena arena;
    unsigned char arena_before[sizeof(arena.bytes)];
    uint64_t committed_at_ms;
    uint32_t left;
    uint32_t right;

    TEST_CHECK(TestSafetyResultPublish_MakeFixture(&fixture) == 0U);
    committed_at_ms = fixture.owner.runtime.last_now_ms;
    TEST_CHECK(TestSafetyResultPublish_PrepareFixture(
                   &fixture, committed_at_ms, &prepared) ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_OK);
    before = fixture;

    for (left = 0U; left <= (uint32_t)TEST_PUBLISH_OBJECT_PREPARED;
         left++) {
        for (right = left + 1U;
             right <= (uint32_t)TEST_PUBLISH_OBJECT_PREPARED;
             right++) {
            (void)memset(&arena, 0xA5, sizeof(arena));
            (void)memcpy(arena_before, arena.bytes, sizeof(arena_before));
            TestSafetyResultPublish_InitArguments(
                &fixture, &prepared, &output, &advance, &arguments);
            TestSafetyResultPublish_SetPrepareObject(
                &arguments,
                (TestSafetyResultPublishObject)left,
                arena.bytes);
            TestSafetyResultPublish_SetPrepareObject(
                &arguments,
                (TestSafetyResultPublishObject)right,
                arena.bytes);
            TEST_CHECK(TestSafetyResultPublish_CallPrepare(
                           &arguments,
                           fixture.owner.binding.runtime_generation,
                           committed_at_ms) ==
                       SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_INVALID_ARGUMENT);
            TEST_CHECK(memcmp(
                           arena.bytes,
                           arena_before,
                           sizeof(arena_before)) == 0);
            TEST_CHECK(memcmp(&fixture, &before, sizeof(fixture)) == 0);
        }
    }

    for (left = 0U; left < (uint32_t)TEST_PUBLISH_OBJECT_COUNT; left++) {
        for (right = left + 1U;
             right < (uint32_t)TEST_PUBLISH_OBJECT_COUNT;
             right++) {
            (void)memset(&arena, 0xA5, sizeof(arena));
            (void)memcpy(arena_before, arena.bytes, sizeof(arena_before));
            TestSafetyResultPublish_InitArguments(
                &fixture, &prepared, &output, &advance, &arguments);
            TestSafetyResultPublish_SetCommitObject(
                &arguments,
                (TestSafetyResultPublishObject)left,
                arena.bytes);
            TestSafetyResultPublish_SetCommitObject(
                &arguments,
                (TestSafetyResultPublishObject)right,
                arena.bytes);
            TEST_CHECK(TestSafetyResultPublish_CallCommit(
                           &arguments,
                           fixture.owner.binding.runtime_generation,
                           committed_at_ms) ==
                       SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_INVALID_ARGUMENT);
            TEST_CHECK(memcmp(
                           arena.bytes,
                           arena_before,
                           sizeof(arena_before)) == 0);
            TEST_CHECK(memcmp(&fixture, &before, sizeof(fixture)) == 0);
        }
    }

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(arena_before, arena.bytes, sizeof(arena_before));
    TestSafetyResultPublish_InitArguments(
        &fixture, &prepared, &output, &advance, &arguments);
    arguments.gate = (const SafetyResultGateCandidateState *)
        &arena.bytes[0];
    arguments.slot =
        (const SafetyResultPayloadSeqlockCandidateSlot *)
            &arena.bytes[TEST_PUBLISH_ALIAS_SHIFT];
    TEST_CHECK(TestSafetyResultPublish_CallPrepare(
                   &arguments,
                   fixture.owner.binding.runtime_generation,
                   committed_at_ms) ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(
                   arena.bytes, arena_before, sizeof(arena_before)) == 0);

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(arena_before, arena.bytes, sizeof(arena_before));
    TestSafetyResultPublish_InitArguments(
        &fixture, &prepared, &output, &advance, &arguments);
    arguments.prepared =
        (const SafetyResultPublishCandidatePrepared *)&arena.bytes[0];
    arguments.out_advance =
        (SafetyResultPublishCandidateAdvance *)
            &arena.bytes[TEST_PUBLISH_ALIAS_SHIFT];
    TEST_CHECK(TestSafetyResultPublish_CallCommit(
                   &arguments,
                   fixture.owner.binding.runtime_generation,
                   committed_at_ms) ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(
                   arena.bytes, arena_before, sizeof(arena_before)) == 0);

    TEST_CHECK(TestSafetyResultPublish_CommitFixture(
                   &fixture, committed_at_ms, &prepared, &advance) ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_OK);
    return 0U;
}

/* gate、slot、prepared 和 advance 精确相邻仍可正常准备和提交。 */
static uint32_t TestSafetyResultPublish_AdjacentObjects(void)
{
    TestSafetyResultPublishFixture fixture;
    TestSafetyResultPublishAdjacentArena arena;
    uint64_t committed_at_ms;

    TEST_CHECK(TestSafetyResultPublish_MakeFixture(&fixture) == 0U);
    (void)memset(&arena, 0, sizeof(arena));
    arena.gate = fixture.gate;
    arena.slot = fixture.payload_slot;
    committed_at_ms = fixture.owner.runtime.last_now_ms;
    TEST_CHECK(SafetyResultPublishCandidate_Prepare(
                   &fixture.owner_context,
                   fixture.owner.binding.runtime_generation,
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PUBLISH_POSITION_UNIT,
                   &fixture.config,
                   &fixture.stable_state,
                   &fixture.binding,
                   &fixture.capability,
                   &arena.gate,
                   &arena.slot,
                   committed_at_ms,
                   &arena.prepared) ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultPublishCandidate_Commit(
                   &fixture.owner_context,
                   fixture.owner.binding.runtime_generation,
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PUBLISH_POSITION_UNIT,
                   &fixture.config,
                   &fixture.stable_state,
                   &fixture.binding,
                   &fixture.capability,
                   &arena.gate,
                   &arena.slot,
                   committed_at_ms,
                   &arena.prepared,
                   &arena.advance) ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_OK);
    TEST_CHECK(arena.advance.next_payload_slot.sequence == 2U);
    return 0U;
}

/* 依次执行纯准备、变化拒绝、损坏重放、故障提交和边界覆盖。 */
int main(void)
{
    uint32_t result;

    result = TestSafetyResultPublish_PrepareIsPure();
    if (result == 0U) {
        result = TestSafetyResultPublish_CurrentInputChanges();
    }
    if (result == 0U) {
        result = TestSafetyResultPublish_PreparedDamageAndReplay();
    }
    if (result == 0U) {
        result = TestSafetyResultPublish_CommittedFaultLocked();
    }
    if (result == 0U) {
        result = TestSafetyResultPublish_NullArguments();
    }
    if (result == 0U) {
        result = TestSafetyResultPublish_OverlapCoverage();
    }
    if (result == 0U) {
        result = TestSafetyResultPublish_AdjacentObjects();
    }
    return (result == 0U) ? 0 : (int)result;
}
