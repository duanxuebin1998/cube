/*
 * 测试职责：验证 host-only 结果端口私有单槽、一次性能力和 owner 组合推进生命周期。
 * 执行边界：只使用合成纯值和进程内 fake port，不访问产品入口、硬件、协议或结果门。
 */
#include "safety_test_runtime_fixture.h"
#include "safety_test_value_helpers.h"
#include "safety_position_input_binding_candidate.h"
#include "safety_runtime_result_port_candidate.h"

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

#define TEST_PORT_BOOT_ID UINT64_C(0x1020304050607080)
#define TEST_PORT_SESSION_ID UINT64_C(0x1122334455667788)
#define TEST_PORT_INCARNATION_ID UINT64_C(0x8877665544332211)
#define TEST_PORT_OTHER_INCARNATION_ID UINT64_C(0x9988776655443322)
#define TEST_PORT_TIME_DOMAIN UINT32_C(3)
#define TEST_PORT_CONFIG_GENERATION UINT32_C(7)
#define TEST_PORT_CONFIG_CRC UINT32_C(0xA1B2C3D4)
#define TEST_PORT_POSITION_UNIT UINT32_C(11)
#define TEST_PORT_POSITION_RAW 5000
#define TEST_PORT_POSITION_01MM 50000
#define TEST_PORT_CLOSED_GATE_EPOCH UINT32_C(23)
#define TEST_PORT_NORMAL_DEADLINE UINT64_C(1050)
#define TEST_PORT_LONG_DEADLINE UINT64_C(2000)
#define TEST_PORT_ALIAS_SHIFT 8UL
#define TEST_PORT_PREPARED_TAG_BYTE_COUNT 92UL
#define TEST_PORT_SNAPSHOT_PADDING_OFFSET                              \
    (offsetof(SafetyInputSnapshot, sensor_data_age_ms) +              \
     sizeof(uint32_t))

/* 一个用例使用的完整 owner、输入、位置和结果绑定。 */
typedef struct {
    SafetyRuntimeOwnerCandidateContext owner_context;
    SafetyRuntimeOwnerCandidateState owner;
    SafetyFixedFrequencyInputProjectionContext input_context;
    SafetyPositionCoordinateCandidate position_contract;
    SafetyInputSnapshot source_input;
    SafetyPositionCoordinateCandidateValue position_value;
    SafetyRuntimeOwnerCandidateActionTicket publish_ticket;
    SafetyRuntimeResultBindingCandidate binding;
} TestSafetyRuntimeResultPortFixture;

/*
 * 别名测试只借用对齐字节区地址；重叠失败必须早于任何内容读取。
 * MISRA C:2012 Rule 19.2 偏离候选：union 只在 host-only 布局测试中提供对齐存储。
 * Rule 11.5/11.3 偏离候选：void 地址表和强转只用于构造故意重叠的无效调用，
 * 不进入候选实现、正向调用或产品构建。
 */
typedef union {
    max_align_t alignment;
    unsigned char bytes[
        sizeof(SafetyRuntimeResultPortCandidateAdvance) +
        sizeof(SafetyRuntimeResultPortCandidatePreparedPublish) + 128U];
} TestSafetyRuntimeResultPortAliasArena;

/* 连续字段证明合法相邻对象不会被误判为重叠。 */
typedef struct {
    SafetyRuntimeOwnerCandidateState owner;
    SafetyFixedFrequencyInputProjectionContext input_context;
    SafetyPositionCoordinateCandidate position_contract;
    SafetyRuntimeResultBindingCandidate binding;
    SafetyRuntimeResultPortCandidateCapability capability;
} TestSafetyRuntimeResultPortIssueAdjacent;

typedef struct {
    SafetyRuntimeOwnerCandidateContext owner_context;
    SafetyRuntimeOwnerCandidateState owner;
    SafetyFixedFrequencyInputProjectionContext input_context;
    SafetyPositionCoordinateCandidate position_contract;
    SafetyRuntimeResultBindingCandidate binding;
    SafetyRuntimeResultPortCandidateCapability capability;
    SafetyRuntimeResultPortCandidateAdvance advance;
} TestSafetyRuntimeResultPortConsumeAdjacent;

typedef struct {
    SafetyRuntimeOwnerCandidateContext owner_context;
    SafetyRuntimeOwnerCandidateState owner;
    SafetyFixedFrequencyInputProjectionContext input_context;
    SafetyPositionCoordinateCandidate position_contract;
    SafetyRuntimeResultBindingCandidate binding;
    SafetyRuntimeResultPortCandidateCapability capability;
    SafetyRuntimeResultPortCandidatePreparedPublish prepared_publish;
} TestSafetyRuntimeResultPortPrepareAdjacent;

typedef struct {
    SafetyRuntimeOwnerCandidateContext owner_context;
    SafetyRuntimeOwnerCandidateState owner;
    SafetyFixedFrequencyInputProjectionContext input_context;
    SafetyPositionCoordinateCandidate position_contract;
    SafetyRuntimeResultBindingCandidate binding;
    SafetyRuntimeResultPortCandidateCapability capability;
    SafetyRuntimeResultPortCandidatePreparedPublish prepared_publish;
    SafetyRuntimeResultPortCandidateAdvance advance;
} TestSafetyRuntimeResultPortCommitAdjacent;

_Static_assert(
    sizeof(SafetyRuntimeResultPortCandidateCapability) == 32UL,
    "result port capability must remain 32 bytes");
_Static_assert(
    offsetof(SafetyRuntimeResultPortCandidateCapability, type) == 0UL,
    "result port capability type offset changed");
_Static_assert(
    offsetof(SafetyRuntimeResultPortCandidateCapability, slot) == 4UL,
    "result port capability slot offset changed");
_Static_assert(
    offsetof(SafetyRuntimeResultPortCandidateCapability,
             authority_generation) == 8UL,
    "result port capability authority offset changed");
_Static_assert(
    offsetof(SafetyRuntimeResultPortCandidateCapability,
             retry_generation) == 16UL,
    "result port capability retry generation offset changed");
_Static_assert(
    offsetof(SafetyRuntimeResultPortCandidateCapability,
             reserved_zero) == 20UL,
    "result port capability reserved offset changed");
_Static_assert(
    offsetof(SafetyRuntimeResultPortCandidateCapability, integrity_tag) ==
        24UL,
    "result port capability tag offset changed");
_Static_assert(
    offsetof(SafetyRuntimeResultPortCandidateCapability,
             integrity_tag_inverse) == 28UL,
    "result port capability inverse offset changed");
_Static_assert(
    sizeof(SafetyRuntimeResultPortCandidatePreparedPublish) == 88UL,
    "result port prepared publish must remain 88 bytes");
_Static_assert(
    offsetof(SafetyRuntimeResultPortCandidatePreparedPublish,
             schema_version) == 0UL,
    "prepared publish schema offset changed");
_Static_assert(
    offsetof(SafetyRuntimeResultPortCandidatePreparedPublish,
             struct_size) == 4UL,
    "prepared publish size offset changed");
_Static_assert(
    offsetof(SafetyRuntimeResultPortCandidatePreparedPublish,
             prepared_crc32c) == 8UL,
    "prepared publish crc offset changed");
_Static_assert(
    offsetof(SafetyRuntimeResultPortCandidatePreparedPublish,
             prepared_crc32c_inverse) == 12UL,
    "prepared publish crc inverse offset changed");
_Static_assert(
    offsetof(SafetyRuntimeResultPortCandidatePreparedPublish,
             expected_runtime_generation) == 16UL,
    "prepared publish generation offset changed");
_Static_assert(
    offsetof(SafetyRuntimeResultPortCandidatePreparedPublish,
             completed_at_ms) == 24UL,
    "prepared publish time offset changed");
_Static_assert(
    offsetof(SafetyRuntimeResultPortCandidatePreparedPublish,
             retry_generation) == 32UL,
    "prepared publish retry generation offset changed");
_Static_assert(
    offsetof(SafetyRuntimeResultPortCandidatePreparedPublish,
             reserved_zero) == 36UL,
    "prepared publish reserved offset changed");
_Static_assert(
    offsetof(SafetyRuntimeResultPortCandidatePreparedPublish,
             owner_state_crc32c) == 40UL,
    "prepared publish owner crc offset changed");
_Static_assert(
    offsetof(SafetyRuntimeResultPortCandidatePreparedPublish,
             owner_state_crc32c_inverse) == 44UL,
    "prepared publish owner inverse offset changed");
_Static_assert(
    offsetof(SafetyRuntimeResultPortCandidatePreparedPublish,
             binding_crc32c) == 48UL,
    "prepared publish binding crc offset changed");
_Static_assert(
    offsetof(SafetyRuntimeResultPortCandidatePreparedPublish,
             binding_crc32c_inverse) == 52UL,
    "prepared publish binding inverse offset changed");
_Static_assert(
    offsetof(SafetyRuntimeResultPortCandidatePreparedPublish,
             capability) == 56UL,
    "prepared publish capability offset changed");
_Static_assert(
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK == 0,
    "normal result raw value changed");
_Static_assert(
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED == 1,
    "fault locked result raw value changed");
_Static_assert(
    TEST_PORT_ALIAS_SHIFT <
        sizeof(SafetyRuntimeResultPortCandidateCapability),
    "alias shift must remain smaller than every tested object");
_Static_assert(
    TEST_PORT_SNAPSHOT_PADDING_OFFSET <
        offsetof(SafetyInputSnapshot, sensor_rx_sof_time_ms),
    "snapshot test offset must remain inside alignment padding");
_Static_assert(
    (_Alignof(SafetyRuntimeOwnerCandidateContext) <=
     TEST_PORT_ALIAS_SHIFT) &&
        (_Alignof(SafetyRuntimeOwnerCandidateState) <=
         TEST_PORT_ALIAS_SHIFT) &&
        (_Alignof(SafetyRuntimeResultBindingCandidate) <=
         TEST_PORT_ALIAS_SHIFT) &&
        (_Alignof(SafetyRuntimeResultPortCandidatePreparedPublish) <=
         TEST_PORT_ALIAS_SHIFT) &&
        (_Alignof(SafetyRuntimeResultPortCandidateAdvance) <=
         TEST_PORT_ALIAS_SHIFT),
    "alias shift must preserve every tested object alignment");

_Static_assert(
    offsetof(TestSafetyRuntimeResultPortIssueAdjacent, input_context) ==
        offsetof(TestSafetyRuntimeResultPortIssueAdjacent, owner) +
            sizeof(SafetyRuntimeOwnerCandidateState),
    "issue owner and input context must be adjacent");
_Static_assert(
    offsetof(TestSafetyRuntimeResultPortIssueAdjacent, position_contract) ==
        offsetof(TestSafetyRuntimeResultPortIssueAdjacent, input_context) +
            sizeof(SafetyFixedFrequencyInputProjectionContext),
    "issue input context and contract must be adjacent");
_Static_assert(
    offsetof(TestSafetyRuntimeResultPortIssueAdjacent, binding) ==
        offsetof(TestSafetyRuntimeResultPortIssueAdjacent,
                 position_contract) +
            sizeof(SafetyPositionCoordinateCandidate),
    "issue contract and binding must be adjacent");
_Static_assert(
    offsetof(TestSafetyRuntimeResultPortIssueAdjacent, capability) ==
        offsetof(TestSafetyRuntimeResultPortIssueAdjacent, binding) +
            sizeof(SafetyRuntimeResultBindingCandidate),
    "issue binding and capability must be adjacent");

_Static_assert(
    offsetof(TestSafetyRuntimeResultPortConsumeAdjacent, owner) ==
        offsetof(TestSafetyRuntimeResultPortConsumeAdjacent, owner_context) +
            sizeof(SafetyRuntimeOwnerCandidateContext),
    "consume context and owner must be adjacent");
_Static_assert(
    offsetof(TestSafetyRuntimeResultPortConsumeAdjacent, input_context) ==
        offsetof(TestSafetyRuntimeResultPortConsumeAdjacent, owner) +
            sizeof(SafetyRuntimeOwnerCandidateState),
    "consume owner and input context must be adjacent");
_Static_assert(
    offsetof(TestSafetyRuntimeResultPortConsumeAdjacent,
             position_contract) ==
        offsetof(TestSafetyRuntimeResultPortConsumeAdjacent, input_context) +
            sizeof(SafetyFixedFrequencyInputProjectionContext),
    "consume input context and contract must be adjacent");
_Static_assert(
    offsetof(TestSafetyRuntimeResultPortConsumeAdjacent, binding) ==
        offsetof(TestSafetyRuntimeResultPortConsumeAdjacent,
                 position_contract) +
            sizeof(SafetyPositionCoordinateCandidate),
    "consume contract and binding must be adjacent");
_Static_assert(
    offsetof(TestSafetyRuntimeResultPortConsumeAdjacent, capability) ==
        offsetof(TestSafetyRuntimeResultPortConsumeAdjacent, binding) +
            sizeof(SafetyRuntimeResultBindingCandidate),
    "consume binding and capability must be adjacent");
_Static_assert(
    offsetof(TestSafetyRuntimeResultPortConsumeAdjacent, advance) ==
        offsetof(TestSafetyRuntimeResultPortConsumeAdjacent, capability) +
            sizeof(SafetyRuntimeResultPortCandidateCapability),
    "consume capability and advance must be adjacent");

_Static_assert(
    offsetof(TestSafetyRuntimeResultPortPrepareAdjacent, owner) ==
        offsetof(TestSafetyRuntimeResultPortPrepareAdjacent, owner_context) +
            sizeof(SafetyRuntimeOwnerCandidateContext),
    "prepare context and owner must be adjacent");
_Static_assert(
    offsetof(TestSafetyRuntimeResultPortPrepareAdjacent, input_context) ==
        offsetof(TestSafetyRuntimeResultPortPrepareAdjacent, owner) +
            sizeof(SafetyRuntimeOwnerCandidateState),
    "prepare owner and input context must be adjacent");
_Static_assert(
    offsetof(TestSafetyRuntimeResultPortPrepareAdjacent,
             position_contract) ==
        offsetof(TestSafetyRuntimeResultPortPrepareAdjacent, input_context) +
            sizeof(SafetyFixedFrequencyInputProjectionContext),
    "prepare input context and contract must be adjacent");
_Static_assert(
    offsetof(TestSafetyRuntimeResultPortPrepareAdjacent, binding) ==
        offsetof(TestSafetyRuntimeResultPortPrepareAdjacent,
                 position_contract) +
            sizeof(SafetyPositionCoordinateCandidate),
    "prepare contract and binding must be adjacent");
_Static_assert(
    offsetof(TestSafetyRuntimeResultPortPrepareAdjacent, capability) ==
        offsetof(TestSafetyRuntimeResultPortPrepareAdjacent, binding) +
            sizeof(SafetyRuntimeResultBindingCandidate),
    "prepare binding and capability must be adjacent");
_Static_assert(
    offsetof(TestSafetyRuntimeResultPortPrepareAdjacent, prepared_publish) ==
        offsetof(TestSafetyRuntimeResultPortPrepareAdjacent, capability) +
            sizeof(SafetyRuntimeResultPortCandidateCapability),
    "prepare capability and output must be adjacent");

_Static_assert(
    offsetof(TestSafetyRuntimeResultPortCommitAdjacent, owner) ==
        offsetof(TestSafetyRuntimeResultPortCommitAdjacent, owner_context) +
            sizeof(SafetyRuntimeOwnerCandidateContext),
    "commit context and owner must be adjacent");
_Static_assert(
    offsetof(TestSafetyRuntimeResultPortCommitAdjacent, input_context) ==
        offsetof(TestSafetyRuntimeResultPortCommitAdjacent, owner) +
            sizeof(SafetyRuntimeOwnerCandidateState),
    "commit owner and input context must be adjacent");
_Static_assert(
    offsetof(TestSafetyRuntimeResultPortCommitAdjacent,
             position_contract) ==
        offsetof(TestSafetyRuntimeResultPortCommitAdjacent, input_context) +
            sizeof(SafetyFixedFrequencyInputProjectionContext),
    "commit input context and contract must be adjacent");
_Static_assert(
    offsetof(TestSafetyRuntimeResultPortCommitAdjacent, binding) ==
        offsetof(TestSafetyRuntimeResultPortCommitAdjacent,
                 position_contract) +
            sizeof(SafetyPositionCoordinateCandidate),
    "commit contract and binding must be adjacent");
_Static_assert(
    offsetof(TestSafetyRuntimeResultPortCommitAdjacent, capability) ==
        offsetof(TestSafetyRuntimeResultPortCommitAdjacent, binding) +
            sizeof(SafetyRuntimeResultBindingCandidate),
    "commit binding and capability must be adjacent");
_Static_assert(
    offsetof(TestSafetyRuntimeResultPortCommitAdjacent, prepared_publish) ==
        offsetof(TestSafetyRuntimeResultPortCommitAdjacent, capability) +
            sizeof(SafetyRuntimeResultPortCandidateCapability),
    "commit capability and prepared value must be adjacent");
_Static_assert(
    offsetof(TestSafetyRuntimeResultPortCommitAdjacent, advance) ==
        offsetof(TestSafetyRuntimeResultPortCommitAdjacent,
                 prepared_publish) +
            sizeof(SafetyRuntimeResultPortCandidatePreparedPublish),
    "commit prepared value and advance must be adjacent");

/* 按字符表示比较测试前后对象，专用于证明别名失败完全保持。 */
static bool TestSafetyRuntimeResultPort_RepresentationsEqual(
    const unsigned char *left,
    const unsigned char *right,
    size_t object_size)
{
    size_t index;

    for (index = 0U; index < object_size; index++) {
        if (left[index] != right[index]) {
            return false;
        }
    }
    return true;
}

/* 能力按七个固定字段比较，不依赖对象表示。 */
static bool TestSafetyRuntimeResultPort_CapabilitiesEqual(
    const SafetyRuntimeResultPortCandidateCapability *left,
    const SafetyRuntimeResultPortCandidateCapability *right)
{
    return (left->type == right->type) &&
           (left->slot == right->slot) &&
           (left->authority_generation == right->authority_generation) &&
           (left->retry_generation == right->retry_generation) &&
           (left->reserved_zero == right->reserved_zero) &&
           (left->integrity_tag == right->integrity_tag) &&
           (left->integrity_tag_inverse == right->integrity_tag_inverse);
}

/* 准备值固定布局无填充，仍按全部逻辑字段比较以固定测试口径。 */
static bool TestSafetyRuntimeResultPort_PreparedPublishesEqual(
    const SafetyRuntimeResultPortCandidatePreparedPublish *left,
    const SafetyRuntimeResultPortCandidatePreparedPublish *right)
{
    return (left->schema_version == right->schema_version) &&
           (left->struct_size == right->struct_size) &&
           (left->prepared_crc32c == right->prepared_crc32c) &&
           (left->prepared_crc32c_inverse ==
            right->prepared_crc32c_inverse) &&
           (left->expected_runtime_generation ==
            right->expected_runtime_generation) &&
           (left->completed_at_ms == right->completed_at_ms) &&
           (left->retry_generation == right->retry_generation) &&
           (left->reserved_zero == right->reserved_zero) &&
           (left->owner_state_crc32c == right->owner_state_crc32c) &&
           (left->owner_state_crc32c_inverse ==
            right->owner_state_crc32c_inverse) &&
           (left->binding_crc32c == right->binding_crc32c) &&
           (left->binding_crc32c_inverse ==
            right->binding_crc32c_inverse) &&
           TestSafetyRuntimeResultPort_CapabilitiesEqual(
               &left->capability, &right->capability);
}

/* 构造一组固定 owner 身份。 */
static SafetyRuntimeOwnerCandidateContext
TestSafetyRuntimeResultPort_MakeOwnerContext(void)
{
    SafetyRuntimeOwnerCandidateContext context = {0};

    context.boot_incarnation_id = TEST_PORT_BOOT_ID;
    context.safety_session_epoch_id = TEST_PORT_SESSION_ID;
    context.time_domain_id = TEST_PORT_TIME_DOMAIN;
    context.config_generation = TEST_PORT_CONFIG_GENERATION;
    context.config_crc32c = TEST_PORT_CONFIG_CRC;
    return context;
}

/* 构造字段归零且带类型和时刻的规范事件。 */
static SafetyRuntimeEvent TestSafetyRuntimeResultPort_MakeEvent(
    SafetyRuntimeEventType type,
    uint64_t now_ms)
{
    SafetyRuntimeEvent event = {0};

    event.type = type;
    event.now_ms = now_ms;
    return event;
}

/* 按 owner 动作构造规范成功完成事件，不复用任何 completion builder。 */
static SafetyRuntimeEvent TestSafetyRuntimeResultPort_MakeCompletionEvent(
    const SafetyRuntimeAction *action,
    uint64_t completed_at_ms)
{
    SafetyRuntimeEvent event = TestSafetyRuntimeResultPort_MakeEvent(
        SAFETY_RUNTIME_EVENT_ACTION_COMPLETED, completed_at_ms);

    event.action_id = action->action_id;
    event.action_type = action->type;
    event.port_status = SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    if ((action->type == SAFETY_RUNTIME_ACTION_MOTION_MOVE) ||
        (action->type == SAFETY_RUNTIME_ACTION_MOTION_STOP)) {
        event.confirmed_motion_direction = action->direction;
        event.confirmed_motion_speed_x100 = action->speed_x100;
        event.motion_action_applied_at_ms =
            completed_at_ms - UINT64_C(1);
        event.motion_fact_captured_at_ms = completed_at_ms;
        event.motion_action_applied_valid = 1U;
        event.motion_fact_valid = 1U;
    }
    return event;
}

/* 沿真实运行核事件顺序推进到待决 RESULT_PUBLISH。 */
static uint32_t TestSafetyRuntimeResultPort_DriveToPendingResult(
    TestSafetyRuntimeResultPortFixture *fixture)
{
    SafetyRuntimeOwnerCandidateAdvance advance;
    SafetyRuntimeEvent event;
    uint32_t sample_counter;

    fixture->owner_context =
        TestSafetyRuntimeResultPort_MakeOwnerContext();
    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(
                   &fixture->owner_context,
                   &fixture->owner) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);

    event = TestSafetyRuntimeResultPort_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED, UINT64_C(1000));
    event.start_config = SafetyTest_MakeRuntimeConfig();
    TEST_CHECK(SafetyTest_TickOwner(
        &fixture->owner_context, &fixture->owner, &event, &advance));
    TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_SENSOR_START);

    event = TestSafetyRuntimeResultPort_MakeCompletionEvent(
        &advance.action, UINT64_C(1001));
    TEST_CHECK(SafetyTest_TickOwner(
        &fixture->owner_context, &fixture->owner, &event, &advance));

    event = TestSafetyRuntimeResultPort_MakeEvent(
        SAFETY_RUNTIME_EVENT_SAMPLE_READY, UINT64_C(1002));
    event.sample.frequency_hz_x1000 = UINT32_C(5215001);
    event.sample.sample_counter = UINT32_C(41);
    event.sample.position_01mm = TEST_PORT_POSITION_01MM;
    event.sample.quality_ok = 1U;
    TEST_CHECK(SafetyTest_TickOwner(
        &fixture->owner_context, &fixture->owner, &event, &advance));
    TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_MOTION_MOVE);

    event = TestSafetyRuntimeResultPort_MakeCompletionEvent(
        &advance.action, UINT64_C(1004));
    TEST_CHECK(SafetyTest_TickOwner(
        &fixture->owner_context, &fixture->owner, &event, &advance));

    event = TestSafetyRuntimeResultPort_MakeEvent(
        SAFETY_RUNTIME_EVENT_SAMPLE_READY, UINT64_C(1005));
    event.sample.frequency_hz_x1000 = UINT32_C(5200000);
    event.sample.sample_counter = UINT32_C(42);
    event.sample.position_01mm = TEST_PORT_POSITION_01MM;
    event.sample.quality_ok = 1U;
    TEST_CHECK(SafetyTest_TickOwner(
        &fixture->owner_context, &fixture->owner, &event, &advance));
    TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_MOTION_STOP);

    event = TestSafetyRuntimeResultPort_MakeCompletionEvent(
        &advance.action, UINT64_C(1007));
    TEST_CHECK(SafetyTest_TickOwner(
        &fixture->owner_context, &fixture->owner, &event, &advance));

    for (sample_counter = UINT32_C(43);
         sample_counter <= UINT32_C(45);
         sample_counter++) {
        event = TestSafetyRuntimeResultPort_MakeEvent(
            SAFETY_RUNTIME_EVENT_SAMPLE_READY,
            UINT64_C(965) + (uint64_t)sample_counter);
        event.sample.frequency_hz_x1000 = UINT32_C(5200000);
        event.sample.sample_counter = sample_counter;
        event.sample.position_01mm = TEST_PORT_POSITION_01MM;
        event.sample.quality_ok = 1U;
        TEST_CHECK(SafetyTest_TickOwner(
            &fixture->owner_context, &fixture->owner, &event, &advance));
    }

    TEST_CHECK(advance.action.type ==
               SAFETY_RUNTIME_ACTION_RESULT_PUBLISH);
    fixture->publish_ticket = advance.action_ticket;
    TEST_CHECK(fixture->publish_ticket.source_input_crc32c == 0U);
    TEST_CHECK(fixture->publish_ticket.position_value_crc32c == 0U);
    TEST_CHECK(fixture->publish_ticket.input_consume_deadline_ms ==
               UINT64_C(0));
    return 0U;
}

/* 构造固定源、固定基线和固定工程单位的位置合同。 */
static bool TestSafetyRuntimeResultPort_MakePositionContract(
    SafetyPositionCoordinateCandidate *out_contract)
{
    SafetyPositionCoordinateCandidateDefinition definition;

    (void)memset(&definition, 0, sizeof(definition));
    definition.position_source_identity = UINT64_C(0x7766554433221100);
    definition.engineering_origin = INT64_C(50000);
    definition.engineering_min = INT64_C(0);
    definition.engineering_max = INT64_C(200000);
    definition.coordinate_contract_id = 7U;
    definition.coordinate_contract_generation = 9U;
    definition.engineering_unit_contract_id = TEST_PORT_POSITION_UNIT;
    definition.position_count_mode =
        (uint32_t)SAFETY_POSITION_COORDINATE_CANDIDATE_COUNT_MODE_ENCODER;
    definition.position_source_auto_switch =
        SAFETY_POSITION_COORDINATE_CANDIDATE_AUTO_SWITCH_DISABLED;
    definition.raw_baseline_receipt_tag = 13U;
    definition.raw_baseline_count = TEST_PORT_POSITION_RAW;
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

/* 构造与 owner 最终样本同身份、同计数且已经停稳的复合输入。 */
static SafetyInputAssembly TestSafetyRuntimeResultPort_MakeAssembly(
    uint64_t input_deadline_ms)
{
    SafetyInputAssembly assembly;

    (void)memset(&assembly, 0, sizeof(assembly));
    assembly.context.boot_incarnation_id = TEST_PORT_BOOT_ID;
    assembly.context.safety_session_epoch_id = TEST_PORT_SESSION_ID;
    assembly.context.time_domain_id = TEST_PORT_TIME_DOMAIN;
    assembly.context.config_generation = TEST_PORT_CONFIG_GENERATION;
    assembly.context.config_crc32c = TEST_PORT_CONFIG_CRC;
    assembly.context.assembled_at_ms = UINT64_C(1010);
    assembly.context.sensor_input_max_age_ms = 50U;
    assembly.context.position_max_age_ms = 100U;
    assembly.context.motion_max_age_ms = 100U;
    assembly.context.max_input_skew_ms = 0U;
    assembly.context.position_min_raw_count = 0;
    assembly.context.position_max_raw_count = 10000;
    assembly.context.maximum_motion_speed_x100 = 200U;
    assembly.context.post_stop.required = 1U;
    assembly.context.post_stop.counter_present = 1U;
    assembly.context.post_stop.barrier_sample_counter = 42U;
    assembly.context.post_stop.stop_receipt_tag = 9003U;
    assembly.context.post_stop.stop_confirmed_at_ms = UINT64_C(1007);
    assembly.context.post_stop.input_deadline_ms = input_deadline_ms;

    assembly.sensor.boot_incarnation_id = TEST_PORT_BOOT_ID;
    assembly.sensor.capture_epoch_id = TEST_PORT_SESSION_ID;
    assembly.sensor.time_domain_id = TEST_PORT_TIME_DOMAIN;
    assembly.sensor.generation_before = 1045U;
    assembly.sensor.generation_after = 1045U;
    assembly.sensor.value_receipt_tag = 2045U;
    assembly.sensor.sample_counter = 45U;
    assembly.sensor.frequency_hz_x1000 = UINT32_C(5200000);
    assembly.sensor.frequency_unit_contract_id =
        SAFETY_INPUT_FREQUENCY_UNIT_HZ_X1000;
    assembly.sensor.rx_sof_time_ms = UINT64_C(1010);
    assembly.sensor.rx_complete_time_ms = UINT64_C(1010);
    assembly.sensor.quality_ok = 1U;

    assembly.position.boot_incarnation_id = TEST_PORT_BOOT_ID;
    assembly.position.capture_epoch_id = TEST_PORT_SESSION_ID;
    assembly.position.time_domain_id = TEST_PORT_TIME_DOMAIN;
    assembly.position.generation_before = 3045U;
    assembly.position.generation_after = 3045U;
    assembly.position.value_receipt_tag = 4045U;
    assembly.position.position_raw_count = TEST_PORT_POSITION_RAW;
    assembly.position.capture_time_ms = UINT64_C(1010);

    assembly.motion.boot_incarnation_id = TEST_PORT_BOOT_ID;
    assembly.motion.capture_epoch_id = TEST_PORT_SESSION_ID;
    assembly.motion.time_domain_id = TEST_PORT_TIME_DOMAIN;
    assembly.motion.generation_before = 5045U;
    assembly.motion.generation_after = 5045U;
    assembly.motion.fact_receipt_tag = 6045U;
    assembly.motion.accepted_action_receipt_tag = 7045U;
    assembly.motion.applied_action_receipt_tag = 8045U;
    assembly.motion.actual_direction =
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    assembly.motion.capture_time_ms = UINT64_C(1010);
    return assembly;
}

/* 准备一份当前 owner 可立即交给结果端口消费的完整绑定。 */
static uint32_t TestSafetyRuntimeResultPort_MakeFixture(
    uint64_t input_deadline_ms,
    TestSafetyRuntimeResultPortFixture *fixture)
{
    SafetyInputAssembly assembly;
    SafetyPositionCoordinateCandidateRawSample raw_sample;
    SafetyRuntimeOwnerCandidateActionTicket bound_ticket;

    (void)memset(fixture, 0, sizeof(*fixture));
    TEST_CHECK(TestSafetyRuntimeResultPort_DriveToPendingResult(fixture) ==
               0U);
    TEST_CHECK(TestSafetyRuntimeResultPort_MakePositionContract(
        &fixture->position_contract));
    assembly =
        TestSafetyRuntimeResultPort_MakeAssembly(input_deadline_ms);
    TEST_CHECK(SafetyInputSnapshot_Build(
                   &assembly, &fixture->source_input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);

    (void)memset(&raw_sample, 0, sizeof(raw_sample));
    raw_sample.position_source_identity =
        fixture->position_contract.definition.position_source_identity;
    raw_sample.coordinate_contract_id =
        fixture->position_contract.definition.coordinate_contract_id;
    raw_sample.coordinate_contract_generation =
        fixture->position_contract.definition.coordinate_contract_generation;
    raw_sample.position_count_mode =
        fixture->position_contract.definition.position_count_mode;
    raw_sample.position_generation =
        fixture->source_input.position_generation;
    raw_sample.position_value_receipt_tag =
        fixture->source_input.position_value_receipt_tag;
    raw_sample.raw_baseline_receipt_tag =
        fixture->position_contract.definition.raw_baseline_receipt_tag;
    raw_sample.position_raw_count =
        fixture->source_input.position_raw_count;
    TEST_CHECK(SafetyPositionInputBindingCandidate_BindAndConvert(
                   &fixture->source_input,
                   &fixture->position_contract,
                   &raw_sample,
                   &fixture->position_value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);

    fixture->input_context.boot_incarnation_id = TEST_PORT_BOOT_ID;
    fixture->input_context.safety_session_epoch_id = TEST_PORT_SESSION_ID;
    fixture->input_context.time_domain_id = TEST_PORT_TIME_DOMAIN;
    fixture->input_context.config_generation = TEST_PORT_CONFIG_GENERATION;
    fixture->input_context.config_crc32c = TEST_PORT_CONFIG_CRC;
    fixture->input_context.consume_deadline_ms = input_deadline_ms;
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BindResultInputEvidence(
        &fixture->owner,
        &fixture->publish_ticket,
        fixture->source_input.content_crc32c,
        fixture->position_value.value_crc32c,
        input_deadline_ms,
        &bound_ticket));
    fixture->publish_ticket = bound_ticket;
    TEST_CHECK(SafetyRuntimeResultBindingCandidate_Prepare(
                   &fixture->owner,
                   &fixture->publish_ticket,
                   &fixture->source_input,
                   &fixture->input_context,
                   &fixture->position_contract,
                   &fixture->position_value,
                   TEST_PORT_POSITION_UNIT,
                   TEST_PORT_CLOSED_GATE_EPOCH,
                   &fixture->binding) ==
               SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PREPARED_OK);
    return 0U;
}

/* 把三十二位字段按规范小端顺序追加到独立标签 oracle。 */
static void TestSafetyRuntimeResultPort_AppendU32Le(
    uint8_t *destination,
    size_t *offset,
    uint32_t value)
{
    destination[*offset] = (uint8_t)(value & UINT32_C(0xFF));
    *offset += 1U;
    destination[*offset] =
        (uint8_t)((value >> 8U) & UINT32_C(0xFF));
    *offset += 1U;
    destination[*offset] =
        (uint8_t)((value >> 16U) & UINT32_C(0xFF));
    *offset += 1U;
    destination[*offset] =
        (uint8_t)((value >> 24U) & UINT32_C(0xFF));
    *offset += 1U;
}

/* 把六十四位字段按规范小端顺序追加到独立标签 oracle。 */
static void TestSafetyRuntimeResultPort_AppendU64Le(
    uint8_t *destination,
    size_t *offset,
    uint64_t value)
{
    TestSafetyRuntimeResultPort_AppendU32Le(
        destination,
        offset,
        (uint32_t)(value & UINT64_C(0xFFFFFFFF)));
    TestSafetyRuntimeResultPort_AppendU32Le(
        destination, offset, (uint32_t)(value >> 32U));
}

/* 独立实现 Castagnoli 反射算法，不调用候选标签函数。 */
static uint32_t TestSafetyRuntimeResultPort_Crc32c(
    const uint8_t *data,
    size_t length)
{
    uint32_t crc = UINT32_MAX;
    size_t index;

    for (index = 0U; index < length; index++) {
        uint8_t bit;

        crc ^= (uint32_t)data[index];
        for (bit = 0U; bit < UINT8_C(8); bit++) {
            const uint32_t mask = 0U - (crc & UINT32_C(1));

            crc = (crc >> 1U) ^
                  (UINT32_C(0x82F63B78) & mask);
        }
    }
    return crc ^ UINT32_MAX;
}

/* 按 SRP1 规范序列独立计算能力标签。 */
static uint32_t TestSafetyRuntimeResultPort_CapabilityTagOracle(
    uint64_t port_incarnation_id,
    const SafetyRuntimeResultPortCandidateCapability *capability)
{
    uint8_t bytes[36] = {0};
    size_t offset = 0U;

    bytes[offset] = (uint8_t)'S';
    offset++;
    bytes[offset] = (uint8_t)'R';
    offset++;
    bytes[offset] = (uint8_t)'P';
    offset++;
    bytes[offset] = (uint8_t)'1';
    offset++;
    TestSafetyRuntimeResultPort_AppendU64Le(
        bytes, &offset, port_incarnation_id);
    TestSafetyRuntimeResultPort_AppendU32Le(
        bytes, &offset, capability->type);
    TestSafetyRuntimeResultPort_AppendU32Le(
        bytes, &offset, capability->slot);
    TestSafetyRuntimeResultPort_AppendU64Le(
        bytes, &offset, capability->authority_generation);
    TestSafetyRuntimeResultPort_AppendU32Le(
        bytes, &offset, capability->retry_generation);
    TestSafetyRuntimeResultPort_AppendU32Le(
        bytes, &offset, capability->reserved_zero);
    return TestSafetyRuntimeResultPort_Crc32c(bytes, offset);
}

/* 按 SRP2 规范序列独立计算准备值封印。 */
static uint32_t TestSafetyRuntimeResultPort_PreparedPublishCrcOracle(
    uint64_t port_incarnation_id,
    const SafetyRuntimeResultPortCandidatePreparedPublish *prepared_publish)
{
    uint8_t bytes[TEST_PORT_PREPARED_TAG_BYTE_COUNT] = {0};
    size_t offset = 0U;

    bytes[offset] = (uint8_t)'S';
    offset++;
    bytes[offset] = (uint8_t)'R';
    offset++;
    bytes[offset] = (uint8_t)'P';
    offset++;
    bytes[offset] = (uint8_t)'2';
    offset++;
    TestSafetyRuntimeResultPort_AppendU64Le(
        bytes, &offset, port_incarnation_id);
    TestSafetyRuntimeResultPort_AppendU32Le(
        bytes, &offset, prepared_publish->schema_version);
    TestSafetyRuntimeResultPort_AppendU32Le(
        bytes, &offset, prepared_publish->struct_size);
    TestSafetyRuntimeResultPort_AppendU64Le(
        bytes, &offset, prepared_publish->expected_runtime_generation);
    TestSafetyRuntimeResultPort_AppendU64Le(
        bytes, &offset, prepared_publish->completed_at_ms);
    TestSafetyRuntimeResultPort_AppendU32Le(
        bytes, &offset, prepared_publish->retry_generation);
    TestSafetyRuntimeResultPort_AppendU32Le(
        bytes, &offset, prepared_publish->reserved_zero);
    TestSafetyRuntimeResultPort_AppendU32Le(
        bytes, &offset, prepared_publish->owner_state_crc32c);
    TestSafetyRuntimeResultPort_AppendU32Le(
        bytes, &offset, prepared_publish->owner_state_crc32c_inverse);
    TestSafetyRuntimeResultPort_AppendU32Le(
        bytes, &offset, prepared_publish->binding_crc32c);
    TestSafetyRuntimeResultPort_AppendU32Le(
        bytes, &offset, prepared_publish->binding_crc32c_inverse);
    TestSafetyRuntimeResultPort_AppendU32Le(
        bytes, &offset, prepared_publish->capability.type);
    TestSafetyRuntimeResultPort_AppendU32Le(
        bytes, &offset, prepared_publish->capability.slot);
    TestSafetyRuntimeResultPort_AppendU64Le(
        bytes, &offset,
        prepared_publish->capability.authority_generation);
    TestSafetyRuntimeResultPort_AppendU32Le(
        bytes, &offset, prepared_publish->capability.retry_generation);
    TestSafetyRuntimeResultPort_AppendU32Le(
        bytes, &offset, prepared_publish->capability.reserved_zero);
    TestSafetyRuntimeResultPort_AppendU32Le(
        bytes, &offset, prepared_publish->capability.integrity_tag);
    TestSafetyRuntimeResultPort_AppendU32Le(
        bytes, &offset,
        prepared_publish->capability.integrity_tag_inverse);
    return TestSafetyRuntimeResultPort_Crc32c(bytes, offset);
}

/* 用例内以固定正常参数调用两阶段入口，避免掩盖被测对象变化。 */
static SafetyRuntimeResultPortCandidateResult
TestSafetyRuntimeResultPort_PrepareFixture(
    const TestSafetyRuntimeResultPortFixture *fixture,
    const SafetyRuntimeResultPortCandidateCapability *capability,
    uint64_t completed_at_ms,
    SafetyRuntimeResultPortCandidatePreparedPublish *out_prepared_publish)
{
    return SafetyRuntimeResultPortCandidate_PreparePublish(
        &fixture->owner_context,
        fixture->owner.binding.runtime_generation,
        &fixture->owner,
        &fixture->input_context,
        &fixture->position_contract,
        TEST_PORT_POSITION_UNIT,
        &fixture->binding,
        capability,
        completed_at_ms,
        out_prepared_publish);
}

static SafetyRuntimeResultPortCandidateResult
TestSafetyRuntimeResultPort_CommitFixture(
    const TestSafetyRuntimeResultPortFixture *fixture,
    const SafetyRuntimeResultPortCandidateCapability *capability,
    uint64_t completed_at_ms,
    const SafetyRuntimeResultPortCandidatePreparedPublish *prepared_publish,
    SafetyRuntimeResultPortCandidateAdvance *out_advance)
{
    return SafetyRuntimeResultPortCandidate_CommitPreparedPublish(
        &fixture->owner_context,
        fixture->owner.binding.runtime_generation,
        &fixture->owner,
        &fixture->input_context,
        &fixture->position_contract,
        TEST_PORT_POSITION_UNIT,
        &fixture->binding,
        capability,
        completed_at_ms,
        prepared_publish,
        out_advance);
}

/* 两阶段正向链覆盖可重复准备、唯一提交、重放和完整聚合输出。 */
static uint32_t TestSafetyRuntimeResultPort_Lifecycle(void)
{
    TestSafetyRuntimeResultPortFixture fixture;
    SafetyRuntimeResultPortCandidateCapability capability;
    SafetyRuntimeResultPortCandidateCapability busy_output;
    SafetyRuntimeResultPortCandidateCapability next_capability;
    SafetyRuntimeResultPortCandidatePreparedPublish prepared_first;
    SafetyRuntimeResultPortCandidatePreparedPublish prepared_second;
    SafetyRuntimeOwnerCandidateState owner_before;
    SafetyRuntimeResultPortCandidateAdvance result;

    SafetyRuntimeResultPortCandidate_ValidationReset();
    TEST_CHECK(SafetyRuntimeResultPortCandidate_Init(UINT64_C(0)) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(SafetyRuntimeResultPortCandidate_Init(
                   TEST_PORT_INCARNATION_ID) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyRuntimeResultPortCandidate_Init(
                   TEST_PORT_OTHER_INCARNATION_ID) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_ALREADY_INITIALIZED);
    TEST_CHECK(TestSafetyRuntimeResultPort_MakeFixture(
                   TEST_PORT_NORMAL_DEADLINE, &fixture) == 0U);

    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &fixture.binding,
                   &capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(capability.type ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_CAPABILITY_TYPE_RESULT_PUBLISH);
    TEST_CHECK(capability.slot ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_SINGLE_SLOT);
    TEST_CHECK(capability.authority_generation == UINT64_C(1));
    TEST_CHECK(capability.retry_generation ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_INITIAL_RETRY_GENERATION);
    TEST_CHECK(capability.reserved_zero == 0U);
    TEST_CHECK(capability.integrity_tag_inverse ==
               (~capability.integrity_tag));
    TEST_CHECK(capability.integrity_tag ==
               TestSafetyRuntimeResultPort_CapabilityTagOracle(
                   TEST_PORT_INCARNATION_ID, &capability));

    owner_before = fixture.owner;
    TEST_CHECK(TestSafetyRuntimeResultPort_PrepareFixture(
                   &fixture,
                   &capability,
                   fixture.owner.runtime.last_now_ms,
                   &prepared_first) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeResultPort_PrepareFixture(
                   &fixture,
                   &capability,
                   fixture.owner.runtime.last_now_ms,
                   &prepared_second) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeResultPort_PreparedPublishesEqual(
        &prepared_first, &prepared_second));
    TEST_CHECK(TestSafetyRuntimeResultPort_RepresentationsEqual(
        (const unsigned char *)&fixture.owner,
        (const unsigned char *)&owner_before,
        sizeof(owner_before)));
    TEST_CHECK(prepared_first.schema_version ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_PREPARED_PUBLISH_SCHEMA_VERSION);
    TEST_CHECK(prepared_first.struct_size ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_PREPARED_PUBLISH_SIZE);
    TEST_CHECK(prepared_first.expected_runtime_generation ==
               fixture.owner.binding.runtime_generation);
    TEST_CHECK(prepared_first.completed_at_ms ==
               fixture.owner.runtime.last_now_ms);
    TEST_CHECK(prepared_first.retry_generation ==
               capability.retry_generation);
    TEST_CHECK(prepared_first.reserved_zero == 0U);
    TEST_CHECK(prepared_first.owner_state_crc32c ==
               fixture.owner.binding.state_crc32c);
    TEST_CHECK(prepared_first.owner_state_crc32c_inverse ==
               fixture.owner.binding.state_crc32c_inverse);
    TEST_CHECK(prepared_first.binding_crc32c ==
               fixture.binding.binding_crc32c);
    TEST_CHECK(prepared_first.binding_crc32c_inverse ==
               fixture.binding.binding_crc32c_inverse);
    TEST_CHECK(TestSafetyRuntimeResultPort_CapabilitiesEqual(
        &prepared_first.capability, &capability));
    TEST_CHECK(prepared_first.prepared_crc32c_inverse ==
               (~prepared_first.prepared_crc32c));
    TEST_CHECK(prepared_first.prepared_crc32c ==
               TestSafetyRuntimeResultPort_PreparedPublishCrcOracle(
                   TEST_PORT_INCARNATION_ID, &prepared_first));

    (void)memset(&busy_output, 0xA5, sizeof(busy_output));
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &fixture.binding,
                   &busy_output) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_SLOT_BUSY);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&busy_output, sizeof(busy_output)));

    TEST_CHECK(TestSafetyRuntimeResultPort_CommitFixture(
                   &fixture,
                   &capability,
                   fixture.owner.runtime.last_now_ms,
                   &prepared_first,
                   &result) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(result.owner_advance.next_state.runtime.result_published == 1U);
    TEST_CHECK(SafetyResultContent_IsValid(
        &result.published_content));
    TEST_CHECK(result.published_content.content_crc32c ==
               fixture.binding.result_content.content_crc32c);
    TEST_CHECK(result.published_content.closed_gate_epoch ==
               fixture.binding.result_content.closed_gate_epoch);
    TEST_CHECK(TestSafetyRuntimeResultPort_CapabilitiesEqual(
        &result.consumed_capability, &capability));

    (void)memset(&result, 0xA5, sizeof(result));
    TEST_CHECK(TestSafetyRuntimeResultPort_CommitFixture(
                   &fixture,
                   &capability,
                   fixture.owner.runtime.last_now_ms,
                   &prepared_first,
                   &result) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_CAPABILITY_REPLAYED);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&result, sizeof(result)));
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &fixture.binding,
                   &next_capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(next_capability.authority_generation == UINT64_C(2));
    TEST_CHECK(next_capability.retry_generation ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_INITIAL_RETRY_GENERATION);
    return 0U;
}

/* Prepare 与 Commit 之间的 owner、binding、capability 和时刻漂移均被拒绝。 */
static uint32_t TestSafetyRuntimeResultPort_InterPhaseChanges(void)
{
    TestSafetyRuntimeResultPortFixture fixture;
    SafetyRuntimeResultPortCandidateCapability capability;
    SafetyRuntimeResultPortCandidateCapability changed_capability;
    SafetyRuntimeResultPortCandidatePreparedPublish prepared_publish;
    SafetyRuntimeResultBindingCandidate changed_binding;
    SafetyRuntimeOwnerCandidateAdvance owner_advance;
    SafetyRuntimeOwnerCandidateState changed_owner;
    SafetyRuntimeResultPortCandidateAdvance result;
    SafetyRuntimeEvent event;

    SafetyRuntimeResultPortCandidate_ValidationReset();
    TEST_CHECK(SafetyRuntimeResultPortCandidate_Init(
                   TEST_PORT_INCARNATION_ID) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeResultPort_MakeFixture(
                   TEST_PORT_NORMAL_DEADLINE, &fixture) == 0U);
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &fixture.binding,
                   &capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeResultPort_PrepareFixture(
                   &fixture,
                   &capability,
                   fixture.owner.runtime.last_now_ms,
                   &prepared_publish) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);

    event = TestSafetyRuntimeResultPort_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE, fixture.owner.runtime.last_now_ms);
    TEST_CHECK(SafetyRuntimeOwnerCandidate_Tick(
                   &fixture.owner_context,
                   fixture.owner.binding.runtime_generation,
                   &fixture.owner,
                   &event,
                   &owner_advance) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    changed_owner = owner_advance.next_state;
    (void)memset(&result, 0xA5, sizeof(result));
    TEST_CHECK(SafetyRuntimeResultPortCandidate_CommitPreparedPublish(
                   &fixture.owner_context,
                   changed_owner.binding.runtime_generation,
                   &changed_owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &fixture.binding,
                   &capability,
                   changed_owner.runtime.last_now_ms,
                   &prepared_publish,
                   &result) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_BINDING_INVALID);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&result, sizeof(result)));

    TEST_CHECK(SafetyRuntimeResultBindingCandidate_Prepare(
                   &fixture.owner,
                   &fixture.publish_ticket,
                   &fixture.source_input,
                   &fixture.input_context,
                   &fixture.position_contract,
                   &fixture.position_value,
                   TEST_PORT_POSITION_UNIT,
                   TEST_PORT_CLOSED_GATE_EPOCH + UINT32_C(1),
                   &changed_binding) ==
               SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PREPARED_OK);
    (void)memset(&result, 0xA5, sizeof(result));
    TEST_CHECK(SafetyRuntimeResultPortCandidate_CommitPreparedPublish(
                   &fixture.owner_context,
                   fixture.owner.binding.runtime_generation,
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &changed_binding,
                   &capability,
                   fixture.owner.runtime.last_now_ms,
                   &prepared_publish,
                   &result) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_BINDING_MISMATCH);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&result, sizeof(result)));

    changed_capability = capability;
    changed_capability.retry_generation++;
    changed_capability.integrity_tag =
        TestSafetyRuntimeResultPort_CapabilityTagOracle(
            TEST_PORT_INCARNATION_ID, &changed_capability);
    changed_capability.integrity_tag_inverse =
        ~changed_capability.integrity_tag;
    (void)memset(&result, 0xA5, sizeof(result));
    TEST_CHECK(SafetyRuntimeResultPortCandidate_CommitPreparedPublish(
                   &fixture.owner_context,
                   fixture.owner.binding.runtime_generation,
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &fixture.binding,
                   &changed_capability,
                   fixture.owner.runtime.last_now_ms,
                   &prepared_publish,
                   &result) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_CAPABILITY_MISMATCH);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&result, sizeof(result)));

    (void)memset(&result, 0xA5, sizeof(result));
    TEST_CHECK(TestSafetyRuntimeResultPort_CommitFixture(
                   &fixture,
                   &capability,
                   fixture.owner.runtime.last_now_ms + UINT64_C(1),
                   &prepared_publish,
                   &result) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_PREPARED_MISMATCH);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&result, sizeof(result)));

    TEST_CHECK(TestSafetyRuntimeResultPort_CommitFixture(
                   &fixture,
                   &capability,
                   fixture.owner.runtime.last_now_ms,
                   &prepared_publish,
                   &result) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    return 0U;
}

/* 损坏封印、有效重封错配和成功后的 prepared 重放都失败关闭。 */
static uint32_t TestSafetyRuntimeResultPort_PreparedDamageAndReplay(void)
{
    TestSafetyRuntimeResultPortFixture fixture;
    SafetyRuntimeResultPortCandidateCapability capability;
    SafetyRuntimeResultPortCandidatePreparedPublish prepared_publish;
    SafetyRuntimeResultPortCandidatePreparedPublish damaged;
    SafetyRuntimeResultPortCandidatePreparedPublish mismatched;
    SafetyRuntimeResultPortCandidateAdvance result;

    SafetyRuntimeResultPortCandidate_ValidationReset();
    TEST_CHECK(SafetyRuntimeResultPortCandidate_Init(
                   TEST_PORT_INCARNATION_ID) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeResultPort_MakeFixture(
                   TEST_PORT_NORMAL_DEADLINE, &fixture) == 0U);
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &fixture.binding,
                   &capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeResultPort_PrepareFixture(
                   &fixture,
                   &capability,
                   fixture.owner.runtime.last_now_ms,
                   &prepared_publish) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);

    damaged = prepared_publish;
    damaged.prepared_crc32c ^= UINT32_C(1);
    (void)memset(&result, 0xA5, sizeof(result));
    TEST_CHECK(TestSafetyRuntimeResultPort_CommitFixture(
                   &fixture,
                   &capability,
                   fixture.owner.runtime.last_now_ms,
                   &damaged,
                   &result) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_PREPARED_INVALID);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&result, sizeof(result)));

    mismatched = prepared_publish;
    mismatched.completed_at_ms++;
    mismatched.prepared_crc32c =
        TestSafetyRuntimeResultPort_PreparedPublishCrcOracle(
            TEST_PORT_INCARNATION_ID, &mismatched);
    mismatched.prepared_crc32c_inverse = ~mismatched.prepared_crc32c;
    (void)memset(&result, 0xA5, sizeof(result));
    TEST_CHECK(TestSafetyRuntimeResultPort_CommitFixture(
                   &fixture,
                   &capability,
                   fixture.owner.runtime.last_now_ms,
                   &mismatched,
                   &result) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_PREPARED_MISMATCH);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&result, sizeof(result)));

    TEST_CHECK(TestSafetyRuntimeResultPort_CommitFixture(
                   &fixture,
                   &capability,
                   fixture.owner.runtime.last_now_ms,
                   &prepared_publish,
                   &result) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    (void)memset(&result, 0xA5, sizeof(result));
    TEST_CHECK(TestSafetyRuntimeResultPort_CommitFixture(
                   &fixture,
                   &capability,
                   fixture.owner.runtime.last_now_ms,
                   &prepared_publish,
                   &result) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_CAPABILITY_REPLAYED);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&result, sizeof(result)));
    return 0U;
}

/* 旧 wrapper 与显式 Prepare/Commit 对同一初态产生完全相同的聚合输出。 */
static uint32_t TestSafetyRuntimeResultPort_WrapperCompatibility(void)
{
    TestSafetyRuntimeResultPortFixture explicit_fixture;
    TestSafetyRuntimeResultPortFixture wrapper_fixture;
    SafetyRuntimeResultPortCandidateCapability explicit_capability;
    SafetyRuntimeResultPortCandidateCapability wrapper_capability;
    SafetyRuntimeResultPortCandidatePreparedPublish prepared_publish;
    SafetyRuntimeResultPortCandidateAdvance explicit_result;
    SafetyRuntimeResultPortCandidateAdvance wrapper_result;

    SafetyRuntimeResultPortCandidate_ValidationReset();
    TEST_CHECK(SafetyRuntimeResultPortCandidate_Init(
                   TEST_PORT_INCARNATION_ID) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeResultPort_MakeFixture(
                   TEST_PORT_NORMAL_DEADLINE, &explicit_fixture) == 0U);
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &explicit_fixture.owner,
                   &explicit_fixture.input_context,
                   &explicit_fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &explicit_fixture.binding,
                   &explicit_capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeResultPort_PrepareFixture(
                   &explicit_fixture,
                   &explicit_capability,
                   explicit_fixture.owner.runtime.last_now_ms,
                   &prepared_publish) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeResultPort_CommitFixture(
                   &explicit_fixture,
                   &explicit_capability,
                   explicit_fixture.owner.runtime.last_now_ms,
                   &prepared_publish,
                   &explicit_result) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);

    SafetyRuntimeResultPortCandidate_ValidationReset();
    TEST_CHECK(SafetyRuntimeResultPortCandidate_Init(
                   TEST_PORT_INCARNATION_ID) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeResultPort_MakeFixture(
                   TEST_PORT_NORMAL_DEADLINE, &wrapper_fixture) == 0U);
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &wrapper_fixture.owner,
                   &wrapper_fixture.input_context,
                   &wrapper_fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &wrapper_fixture.binding,
                   &wrapper_capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(
        SafetyRuntimeResultPortCandidate_PublishConsumeAndAdvanceOwner(
            &wrapper_fixture.owner_context,
            wrapper_fixture.owner.binding.runtime_generation,
            &wrapper_fixture.owner,
            &wrapper_fixture.input_context,
            &wrapper_fixture.position_contract,
            TEST_PORT_POSITION_UNIT,
            &wrapper_fixture.binding,
            &wrapper_capability,
            wrapper_fixture.owner.runtime.last_now_ms,
            &wrapper_result) ==
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeResultPort_CapabilitiesEqual(
        &explicit_capability, &wrapper_capability));
    TEST_CHECK(TestSafetyRuntimeResultPort_RepresentationsEqual(
        (const unsigned char *)&explicit_result,
        (const unsigned char *)&wrapper_result,
        sizeof(explicit_result)));
    return 0U;
}

/* 半开时窗覆盖下界成功、下界前拒绝、截止相等拒绝及失败后仍可消费。 */
static uint32_t TestSafetyRuntimeResultPort_CompletionWindow(void)
{
    TestSafetyRuntimeResultPortFixture fixture;
    SafetyRuntimeResultPortCandidateCapability capability;
    SafetyRuntimeResultPortCandidateAdvance result;

    SafetyRuntimeResultPortCandidate_ValidationReset();
    TEST_CHECK(SafetyRuntimeResultPortCandidate_Init(
                   TEST_PORT_INCARNATION_ID) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeResultPort_MakeFixture(
                   TEST_PORT_NORMAL_DEADLINE, &fixture) == 0U);
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &fixture.binding,
                   &capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);

    (void)memset(&result, 0xA5, sizeof(result));
    TEST_CHECK(
        SafetyRuntimeResultPortCandidate_PublishConsumeAndAdvanceOwner(
            &fixture.owner_context,
            fixture.owner.binding.runtime_generation,
            &fixture.owner,
            &fixture.input_context,
            &fixture.position_contract,
            TEST_PORT_POSITION_UNIT,
            &fixture.binding,
            &capability,
            fixture.owner.runtime.last_now_ms - UINT64_C(1),
            &result) ==
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_COMPLETION_TIME_INVALID);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&result, sizeof(result)));

    (void)memset(&result, 0xA5, sizeof(result));
    TEST_CHECK(
        SafetyRuntimeResultPortCandidate_PublishConsumeAndAdvanceOwner(
            &fixture.owner_context,
            fixture.owner.binding.runtime_generation,
            &fixture.owner,
            &fixture.input_context,
            &fixture.position_contract,
            TEST_PORT_POSITION_UNIT,
            &fixture.binding,
            &capability,
            TEST_PORT_NORMAL_DEADLINE,
            &result) ==
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_DEADLINE_EXPIRED);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&result, sizeof(result)));

    TEST_CHECK(
        SafetyRuntimeResultPortCandidate_PublishConsumeAndAdvanceOwner(
            &fixture.owner_context,
            fixture.owner.binding.runtime_generation,
            &fixture.owner,
            &fixture.input_context,
            &fixture.position_contract,
            TEST_PORT_POSITION_UNIT,
            &fixture.binding,
            &capability,
            fixture.owner.runtime.last_now_ms,
            &result) ==
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    return 0U;
}

/* 损坏、错误上下文、跨绑定和陈旧 owner 均不得消费当前合法能力。 */
static uint32_t TestSafetyRuntimeResultPort_RejectionPreservesSlot(void)
{
    TestSafetyRuntimeResultPortFixture fixture;
    SafetyRuntimeResultPortCandidateCapability capability;
    SafetyRuntimeResultPortCandidateCapability damaged;
    SafetyRuntimeResultPortCandidateCapability mismatch;
    SafetyRuntimeResultBindingCandidate damaged_binding;
    SafetyRuntimeResultBindingCandidate alternate_binding;
    SafetyRuntimeOwnerCandidateContext changed_context;
    SafetyRuntimeOwnerCandidateAdvance owner_advance;
    SafetyRuntimeOwnerCandidateState stale_owner;
    SafetyRuntimeResultPortCandidateAdvance result;
    SafetyRuntimeEvent event;

    SafetyRuntimeResultPortCandidate_ValidationReset();
    TEST_CHECK(SafetyRuntimeResultPortCandidate_Init(
                   TEST_PORT_INCARNATION_ID) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeResultPort_MakeFixture(
                   TEST_PORT_NORMAL_DEADLINE, &fixture) == 0U);
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &fixture.binding,
                   &capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);

    damaged = capability;
    damaged.integrity_tag ^= UINT32_C(1);
    (void)memset(&result, 0xA5, sizeof(result));
    TEST_CHECK(
        SafetyRuntimeResultPortCandidate_PublishConsumeAndAdvanceOwner(
            &fixture.owner_context,
            fixture.owner.binding.runtime_generation,
            &fixture.owner,
            &fixture.input_context,
            &fixture.position_contract,
            TEST_PORT_POSITION_UNIT,
            &fixture.binding,
            &damaged,
            fixture.owner.runtime.last_now_ms,
            &result) ==
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_CAPABILITY_INVALID);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&result, sizeof(result)));

    mismatch = capability;
    mismatch.retry_generation++;
    mismatch.integrity_tag =
        TestSafetyRuntimeResultPort_CapabilityTagOracle(
            TEST_PORT_INCARNATION_ID, &mismatch);
    mismatch.integrity_tag_inverse = ~mismatch.integrity_tag;
    TEST_CHECK(
        SafetyRuntimeResultPortCandidate_PublishConsumeAndAdvanceOwner(
            &fixture.owner_context,
            fixture.owner.binding.runtime_generation,
            &fixture.owner,
            &fixture.input_context,
            &fixture.position_contract,
            TEST_PORT_POSITION_UNIT,
            &fixture.binding,
            &mismatch,
            fixture.owner.runtime.last_now_ms,
            &result) ==
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_CAPABILITY_MISMATCH);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&result, sizeof(result)));

    changed_context = fixture.owner_context;
    changed_context.safety_session_epoch_id++;
    TEST_CHECK(
        SafetyRuntimeResultPortCandidate_PublishConsumeAndAdvanceOwner(
            &changed_context,
            fixture.owner.binding.runtime_generation,
            &fixture.owner,
            &fixture.input_context,
            &fixture.position_contract,
            TEST_PORT_POSITION_UNIT,
            &fixture.binding,
            &capability,
            fixture.owner.runtime.last_now_ms,
            &result) ==
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_CONTEXT_MISMATCH);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&result, sizeof(result)));

    damaged_binding = fixture.binding;
    damaged_binding.binding_crc32c ^= UINT32_C(1);
    TEST_CHECK(
        SafetyRuntimeResultPortCandidate_PublishConsumeAndAdvanceOwner(
            &fixture.owner_context,
            fixture.owner.binding.runtime_generation,
            &fixture.owner,
            &fixture.input_context,
            &fixture.position_contract,
            TEST_PORT_POSITION_UNIT,
            &damaged_binding,
            &capability,
            fixture.owner.runtime.last_now_ms,
            &result) ==
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_BINDING_INVALID);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&result, sizeof(result)));

    TEST_CHECK(SafetyRuntimeResultBindingCandidate_Prepare(
                   &fixture.owner,
                   &fixture.publish_ticket,
                   &fixture.source_input,
                   &fixture.input_context,
                   &fixture.position_contract,
                   &fixture.position_value,
                   TEST_PORT_POSITION_UNIT,
                   TEST_PORT_CLOSED_GATE_EPOCH + UINT32_C(1),
                   &alternate_binding) ==
               SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PREPARED_OK);
    TEST_CHECK(
        SafetyRuntimeResultPortCandidate_PublishConsumeAndAdvanceOwner(
            &fixture.owner_context,
            fixture.owner.binding.runtime_generation,
            &fixture.owner,
            &fixture.input_context,
            &fixture.position_contract,
            TEST_PORT_POSITION_UNIT,
            &alternate_binding,
            &capability,
            fixture.owner.runtime.last_now_ms,
            &result) ==
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_BINDING_MISMATCH);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&result, sizeof(result)));

    event = TestSafetyRuntimeResultPort_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE, fixture.owner.runtime.last_now_ms);
    TEST_CHECK(SafetyRuntimeOwnerCandidate_Tick(
                   &fixture.owner_context,
                   fixture.owner.binding.runtime_generation,
                   &fixture.owner,
                   &event,
                   &owner_advance) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    stale_owner = owner_advance.next_state;
    TEST_CHECK(
        SafetyRuntimeResultPortCandidate_PublishConsumeAndAdvanceOwner(
            &fixture.owner_context,
            stale_owner.binding.runtime_generation,
            &stale_owner,
            &fixture.input_context,
            &fixture.position_contract,
            TEST_PORT_POSITION_UNIT,
            &fixture.binding,
            &capability,
            stale_owner.runtime.last_now_ms,
            &result) ==
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_BINDING_INVALID);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&result, sizeof(result)));

    TEST_CHECK(
        SafetyRuntimeResultPortCandidate_PublishConsumeAndAdvanceOwner(
            &fixture.owner_context,
            fixture.owner.binding.runtime_generation,
            &fixture.owner,
            &fixture.input_context,
            &fixture.position_contract,
            TEST_PORT_POSITION_UNIT,
            &fixture.binding,
            &capability,
            fixture.owner.runtime.last_now_ms,
            &result) ==
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    return 0U;
}

/* 逻辑相同 binding 的对齐填充不同不得改变 capability 授权判定。 */
static uint32_t TestSafetyRuntimeResultPort_PaddingIndependentBinding(void)
{
    TestSafetyRuntimeResultPortFixture fixture;
    SafetyRuntimeResultBindingCandidate padding_variant;
    SafetyRuntimeResultPortCandidateCapability capability;
    SafetyRuntimeResultPortCandidateAdvance result;
    unsigned char *variant_snapshot_bytes;
    unsigned char *canonical_snapshot_bytes;

    SafetyRuntimeResultPortCandidate_ValidationReset();
    TEST_CHECK(SafetyRuntimeResultPortCandidate_Init(
                   TEST_PORT_INCARNATION_ID) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeResultPort_MakeFixture(
                   TEST_PORT_NORMAL_DEADLINE, &fixture) == 0U);
    canonical_snapshot_bytes =
        (unsigned char *)&fixture.binding.result_content.source_input;
    canonical_snapshot_bytes[TEST_PORT_SNAPSHOT_PADDING_OFFSET] =
        UINT8_C(0x00);
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &fixture.binding,
                   &capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);

    padding_variant = fixture.binding;
    variant_snapshot_bytes =
        (unsigned char *)&padding_variant.result_content.source_input;
    variant_snapshot_bytes[TEST_PORT_SNAPSHOT_PADDING_OFFSET] =
        UINT8_C(0xA5);
    TEST_CHECK(
        canonical_snapshot_bytes[TEST_PORT_SNAPSHOT_PADDING_OFFSET] ==
        UINT8_C(0x00));
    TEST_CHECK(
        variant_snapshot_bytes[TEST_PORT_SNAPSHOT_PADDING_OFFSET] !=
        canonical_snapshot_bytes[TEST_PORT_SNAPSHOT_PADDING_OFFSET]);
    TEST_CHECK(SafetyRuntimeResultBindingCandidate_IsValidForOwner(
        &fixture.owner,
        &fixture.input_context,
        &fixture.position_contract,
        TEST_PORT_POSITION_UNIT,
        &padding_variant));
    TEST_CHECK(
        SafetyRuntimeResultPortCandidate_PublishConsumeAndAdvanceOwner(
            &fixture.owner_context,
            fixture.owner.binding.runtime_generation,
            &fixture.owner,
            &fixture.input_context,
            &fixture.position_contract,
            TEST_PORT_POSITION_UNIT,
            &padding_variant,
            &capability,
            fixture.owner.runtime.last_now_ms,
            &result) ==
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(result.owner_advance.next_state.runtime.result_published == 1U);
    return 0U;
}

/* 新代次替换私有槽后，旧能力、旧准备值和重复签发都不得越过端口边界。 */
static uint32_t TestSafetyRuntimeResultPort_RetryGenerationIsolation(void)
{
    TestSafetyRuntimeResultPortFixture fixture;
    SafetyRuntimeResultBindingCandidate retry_binding;
    SafetyRuntimeResultPortCandidateCapability first_capability;
    SafetyRuntimeResultPortCandidateCapability retry_capability;
    SafetyRuntimeResultPortCandidateCapability repeated_capability;
    SafetyRuntimeResultPortCandidatePreparedPublish first_prepared;
    SafetyRuntimeResultPortCandidatePreparedPublish retry_prepared;
    SafetyRuntimeResultPortCandidateAdvance advance;

    SafetyRuntimeResultPortCandidate_ValidationReset();
    TEST_CHECK(SafetyRuntimeResultPortCandidate_Init(
                   TEST_PORT_INCARNATION_ID) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeResultPort_MakeFixture(
                   TEST_PORT_NORMAL_DEADLINE, &fixture) == 0U);
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &fixture.binding,
                   &first_capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeResultPort_PrepareFixture(
                   &fixture,
                   &first_capability,
                   fixture.owner.runtime.last_now_ms,
                   &first_prepared) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);

    TEST_CHECK(SafetyRuntimeResultBindingCandidate_AdvanceRetryGeneration(
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &fixture.binding,
                   &retry_binding) ==
               SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PREPARED_OK);
    TEST_CHECK(retry_binding.action_ticket.retry_generation ==
               fixture.binding.action_ticket.retry_generation + UINT32_C(1));
    TEST_CHECK(retry_binding.binding_crc32c != fixture.binding.binding_crc32c);
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &retry_binding,
                   &retry_capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(retry_capability.authority_generation ==
               first_capability.authority_generation + UINT64_C(1));
    TEST_CHECK(retry_capability.retry_generation ==
               retry_binding.action_ticket.retry_generation);

    (void)memset(&retry_prepared, 0xA5, sizeof(retry_prepared));
    TEST_CHECK(TestSafetyRuntimeResultPort_PrepareFixture(
                   &fixture,
                   &first_capability,
                   fixture.owner.runtime.last_now_ms,
                   &retry_prepared) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_CAPABILITY_MISMATCH);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&retry_prepared, sizeof(retry_prepared)));

    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(TestSafetyRuntimeResultPort_CommitFixture(
                   &fixture,
                   &first_capability,
                   fixture.owner.runtime.last_now_ms,
                   &first_prepared,
                   &advance) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_CAPABILITY_MISMATCH);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&advance, sizeof(advance)));

    (void)memset(&repeated_capability, 0xA5, sizeof(repeated_capability));
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &retry_binding,
                   &repeated_capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_SLOT_BUSY);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&repeated_capability,
        sizeof(repeated_capability)));

    TEST_CHECK(SafetyRuntimeResultPortCandidate_PreparePublish(
                   &fixture.owner_context,
                   fixture.owner.binding.runtime_generation,
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &retry_binding,
                   &retry_capability,
                   fixture.owner.runtime.last_now_ms,
                   &retry_prepared) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyRuntimeResultPortCandidate_CommitPreparedPublish(
                   &fixture.owner_context,
                   fixture.owner.binding.runtime_generation,
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &retry_binding,
                   &retry_capability,
                   fixture.owner.runtime.last_now_ms,
                   &retry_prepared,
                   &advance) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(advance.owner_advance.next_state.runtime.result_published == 1U);

    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(SafetyRuntimeResultPortCandidate_CommitPreparedPublish(
                   &fixture.owner_context,
                   fixture.owner.binding.runtime_generation,
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &retry_binding,
                   &retry_capability,
                   fixture.owner.runtime.last_now_ms,
                   &retry_prepared,
                   &advance) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_CAPABILITY_REPLAYED);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&advance, sizeof(advance)));
    return 0U;
}

/* 端口计数终点失败关闭，最大普通值仍可签发且不回绕。 */
static uint32_t TestSafetyRuntimeResultPort_CounterExhaustion(void)
{
    TestSafetyRuntimeResultPortFixture fixture;
    SafetyRuntimeResultBindingCandidate retry_binding;
    SafetyRuntimeResultPortCandidateCapability capability;
    SafetyRuntimeResultPortCandidateAdvance advance;

    SafetyRuntimeResultPortCandidate_ValidationReset();
    TEST_CHECK(SafetyRuntimeResultPortCandidate_Init(
                   TEST_PORT_INCARNATION_ID) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeResultPort_MakeFixture(
                   TEST_PORT_NORMAL_DEADLINE, &fixture) == 0U);
    SafetyRuntimeResultPortCandidate_ValidationSetNextCounters(
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESERVED_COUNTER,
        SAFETY_RUNTIME_OWNER_CANDIDATE_INITIAL_RETRY_GENERATION);
    (void)memset(&capability, 0xA5, sizeof(capability));
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &fixture.binding,
                   &capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_COUNTER_EXHAUSTED);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&capability, sizeof(capability)));

    SafetyRuntimeResultPortCandidate_ValidationSetNextCounters(
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_MAX_NORMAL_COUNTER,
        SAFETY_RUNTIME_OWNER_CANDIDATE_INITIAL_RETRY_GENERATION);
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &fixture.binding,
                   &capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(capability.authority_generation ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_MAX_NORMAL_COUNTER);
    TEST_CHECK(capability.retry_generation ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_INITIAL_RETRY_GENERATION);
    TEST_CHECK(
        SafetyRuntimeResultPortCandidate_PublishConsumeAndAdvanceOwner(
            &fixture.owner_context,
            fixture.owner.binding.runtime_generation,
            &fixture.owner,
            &fixture.input_context,
            &fixture.position_contract,
            TEST_PORT_POSITION_UNIT,
            &fixture.binding,
            &capability,
            fixture.owner.runtime.last_now_ms,
            &advance) ==
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    (void)memset(&capability, 0xA5, sizeof(capability));
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &fixture.binding,
                   &capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_COUNTER_EXHAUSTED);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&capability, sizeof(capability)));

    SafetyRuntimeResultPortCandidate_ValidationReset();
    TEST_CHECK(SafetyRuntimeResultPortCandidate_Init(
                   TEST_PORT_INCARNATION_ID) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeResultPort_MakeFixture(
                   TEST_PORT_NORMAL_DEADLINE, &fixture) == 0U);
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &fixture.binding,
                   &capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyRuntimeResultBindingCandidate_AdvanceRetryGeneration(
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &fixture.binding,
                   &retry_binding) ==
               SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PREPARED_OK);
    SafetyRuntimeResultPortCandidate_ValidationSetNextCounters(
        UINT64_C(2),
        SAFETY_RUNTIME_OWNER_CANDIDATE_RESERVED_RETRY_GENERATION);
    (void)memset(&capability, 0xA5, sizeof(capability));
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &retry_binding,
                   &capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_COUNTER_EXHAUSTED);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&capability, sizeof(capability)));
    return 0U;
}

/* owner 在动作截止点提交故障锁定时，能力退休但不得声称内容已发布。 */
static uint32_t TestSafetyRuntimeResultPort_CommittedFaultLocked(void)
{
    TestSafetyRuntimeResultPortFixture fixture;
    SafetyRuntimeResultPortCandidateCapability capability;
    SafetyRuntimeResultPortCandidateAdvance result;

    SafetyRuntimeResultPortCandidate_ValidationReset();
    TEST_CHECK(SafetyRuntimeResultPortCandidate_Init(
                   TEST_PORT_INCARNATION_ID) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeResultPort_MakeFixture(
                   TEST_PORT_LONG_DEADLINE, &fixture) == 0U);
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &fixture.binding,
                   &capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(
        SafetyRuntimeResultPortCandidate_PublishConsumeAndAdvanceOwner(
            &fixture.owner_context,
            fixture.owner.binding.runtime_generation,
            &fixture.owner,
            &fixture.input_context,
            &fixture.position_contract,
            TEST_PORT_POSITION_UNIT,
            &fixture.binding,
            &capability,
            fixture.owner.runtime.pending_deadline_ms,
            &result) ==
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED);
    TEST_CHECK(result.owner_advance.next_state.runtime.state ==
               SAFETY_RUNTIME_STATE_FAULT_LOCKED);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&result.published_content,
        sizeof(result.published_content)));
    TEST_CHECK(TestSafetyRuntimeResultPort_CapabilitiesEqual(
        &result.consumed_capability, &capability));
    (void)memset(&result, 0xA5, sizeof(result));
    TEST_CHECK(
        SafetyRuntimeResultPortCandidate_PublishConsumeAndAdvanceOwner(
            &fixture.owner_context,
            fixture.owner.binding.runtime_generation,
            &fixture.owner,
            &fixture.input_context,
            &fixture.position_contract,
            TEST_PORT_POSITION_UNIT,
            &fixture.binding,
            &capability,
            fixture.owner.runtime.pending_deadline_ms,
            &result) ==
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_CAPABILITY_REPLAYED);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&result, sizeof(result)));
    return 0U;
}

/* 对 Issue 的十个对象对逐一验证 exact 和双向 partial alias 前置拒绝。 */
static uint32_t TestSafetyRuntimeResultPort_IssueAliasCoverage(void)
{
    TestSafetyRuntimeResultPortFixture fixture;
    TestSafetyRuntimeResultPortAliasArena arena;
    unsigned char arena_before[sizeof(arena.bytes)];
    SafetyRuntimeResultPortCandidateCapability output;
    SafetyRuntimeResultPortCandidateCapability output_before;
    unsigned char *source_addresses[5];
    unsigned char *addresses[5];
    size_t left_index;
    size_t right_index;
    size_t mode;

    SafetyRuntimeResultPortCandidate_ValidationReset();
    TEST_CHECK(SafetyRuntimeResultPortCandidate_Init(
                   TEST_PORT_INCARNATION_ID) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeResultPort_MakeFixture(
                   TEST_PORT_NORMAL_DEADLINE, &fixture) == 0U);
    source_addresses[0] = (unsigned char *)&fixture.owner;
    source_addresses[1] = (unsigned char *)&fixture.input_context;
    source_addresses[2] = (unsigned char *)&fixture.position_contract;
    source_addresses[3] = (unsigned char *)&fixture.binding;
    source_addresses[4] = (unsigned char *)&output;

    for (left_index = 0U; left_index < 5U; left_index++) {
        for (right_index = left_index + 1U;
             right_index < 5U;
             right_index++) {
            for (mode = 0U; mode < 3U; mode++) {
                (void)memcpy(
                    addresses,
                    source_addresses,
                    sizeof(source_addresses));
                (void)memset(&arena, 0xA5, sizeof(arena));
                (void)memset(&output, 0x5A, sizeof(output));
                if (mode == 0U) {
                    addresses[left_index] = &arena.bytes[0];
                    addresses[right_index] = &arena.bytes[0];
                } else if (mode == 1U) {
                    addresses[left_index] = &arena.bytes[0];
                    addresses[right_index] =
                        &arena.bytes[TEST_PORT_ALIAS_SHIFT];
                } else {
                    addresses[left_index] =
                        &arena.bytes[TEST_PORT_ALIAS_SHIFT];
                    addresses[right_index] = &arena.bytes[0];
                }
                (void)memcpy(
                    arena_before, arena.bytes, sizeof(arena_before));
                (void)memcpy(
                    &output_before, &output, sizeof(output_before));
                TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                               (const SafetyRuntimeOwnerCandidateState *)
                                   addresses[0],
                               (const SafetyFixedFrequencyInputProjectionContext *)
                                   addresses[1],
                               (const SafetyPositionCoordinateCandidate *)
                                   addresses[2],
                               TEST_PORT_POSITION_UNIT,
                               (const SafetyRuntimeResultBindingCandidate *)
                                   addresses[3],
                               (SafetyRuntimeResultPortCandidateCapability *)
                                   addresses[4]) ==
                           SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_INVALID_ARGUMENT);
                TEST_CHECK(TestSafetyRuntimeResultPort_RepresentationsEqual(
                    arena.bytes, arena_before, sizeof(arena_before)));
                TEST_CHECK(TestSafetyRuntimeResultPort_RepresentationsEqual(
                    (const unsigned char *)&output,
                    (const unsigned char *)&output_before,
                    sizeof(output)));
            }
        }
    }

    (void)memcpy(addresses, source_addresses, sizeof(source_addresses));
    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memset(&output, 0x5A, sizeof(output));
    addresses[0] = NULL;
    addresses[1] = &arena.bytes[0];
    addresses[2] = &arena.bytes[0];
    (void)memcpy(&output_before, &output, sizeof(output_before));
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   (const SafetyRuntimeOwnerCandidateState *)addresses[0],
                   (const SafetyFixedFrequencyInputProjectionContext *)
                       addresses[1],
                   (const SafetyPositionCoordinateCandidate *)addresses[2],
                   TEST_PORT_POSITION_UNIT,
                   (const SafetyRuntimeResultBindingCandidate *)addresses[3],
                   (SafetyRuntimeResultPortCandidateCapability *)addresses[4]) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyRuntimeResultPort_RepresentationsEqual(
        (const unsigned char *)&output,
        (const unsigned char *)&output_before,
        sizeof(output)));

    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &fixture.binding,
                   &output) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    return 0U;
}

/* 对 Consume 的二十一个对象对逐一验证 exact 和双向 partial alias。 */
static uint32_t TestSafetyRuntimeResultPort_ConsumeAliasCoverage(void)
{
    TestSafetyRuntimeResultPortFixture fixture;
    TestSafetyRuntimeResultPortAliasArena arena;
    unsigned char arena_before[sizeof(arena.bytes)];
    SafetyRuntimeResultPortCandidateCapability capability;
    SafetyRuntimeResultPortCandidateAdvance output;
    SafetyRuntimeResultPortCandidateAdvance output_before;
    unsigned char *source_addresses[7];
    unsigned char *addresses[7];
    size_t left_index;
    size_t right_index;
    size_t mode;

    SafetyRuntimeResultPortCandidate_ValidationReset();
    TEST_CHECK(SafetyRuntimeResultPortCandidate_Init(
                   TEST_PORT_INCARNATION_ID) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeResultPort_MakeFixture(
                   TEST_PORT_NORMAL_DEADLINE, &fixture) == 0U);
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &fixture.binding,
                   &capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    source_addresses[0] = (unsigned char *)&fixture.owner_context;
    source_addresses[1] = (unsigned char *)&fixture.owner;
    source_addresses[2] = (unsigned char *)&fixture.input_context;
    source_addresses[3] = (unsigned char *)&fixture.position_contract;
    source_addresses[4] = (unsigned char *)&fixture.binding;
    source_addresses[5] = (unsigned char *)&capability;
    source_addresses[6] = (unsigned char *)&output;

    for (left_index = 0U; left_index < 7U; left_index++) {
        for (right_index = left_index + 1U;
             right_index < 7U;
             right_index++) {
            for (mode = 0U; mode < 3U; mode++) {
                (void)memcpy(
                    addresses,
                    source_addresses,
                    sizeof(source_addresses));
                (void)memset(&arena, 0xA5, sizeof(arena));
                (void)memset(&output, 0x5A, sizeof(output));
                if (mode == 0U) {
                    addresses[left_index] = &arena.bytes[0];
                    addresses[right_index] = &arena.bytes[0];
                } else if (mode == 1U) {
                    addresses[left_index] = &arena.bytes[0];
                    addresses[right_index] =
                        &arena.bytes[TEST_PORT_ALIAS_SHIFT];
                } else {
                    addresses[left_index] =
                        &arena.bytes[TEST_PORT_ALIAS_SHIFT];
                    addresses[right_index] = &arena.bytes[0];
                }
                (void)memcpy(
                    arena_before, arena.bytes, sizeof(arena_before));
                (void)memcpy(
                    &output_before, &output, sizeof(output_before));
                TEST_CHECK(
                    SafetyRuntimeResultPortCandidate_PublishConsumeAndAdvanceOwner(
                        (const SafetyRuntimeOwnerCandidateContext *)
                            addresses[0],
                        fixture.owner.binding.runtime_generation,
                        (const SafetyRuntimeOwnerCandidateState *)
                            addresses[1],
                        (const SafetyFixedFrequencyInputProjectionContext *)
                            addresses[2],
                        (const SafetyPositionCoordinateCandidate *)
                            addresses[3],
                        TEST_PORT_POSITION_UNIT,
                        (const SafetyRuntimeResultBindingCandidate *)
                            addresses[4],
                        (const SafetyRuntimeResultPortCandidateCapability *)
                            addresses[5],
                        fixture.owner.runtime.last_now_ms,
                        (SafetyRuntimeResultPortCandidateAdvance *)
                            addresses[6]) ==
                    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_INVALID_ARGUMENT);
                TEST_CHECK(TestSafetyRuntimeResultPort_RepresentationsEqual(
                    arena.bytes, arena_before, sizeof(arena_before)));
                TEST_CHECK(TestSafetyRuntimeResultPort_RepresentationsEqual(
                    (const unsigned char *)&output,
                    (const unsigned char *)&output_before,
                    sizeof(output)));
            }
        }
    }

    TEST_CHECK(
        SafetyRuntimeResultPortCandidate_PublishConsumeAndAdvanceOwner(
            &fixture.owner_context,
            fixture.owner.binding.runtime_generation,
            &fixture.owner,
            &fixture.input_context,
            &fixture.position_contract,
            TEST_PORT_POSITION_UNIT,
            &fixture.binding,
            &capability,
            fixture.owner.runtime.last_now_ms,
            &output) ==
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    return 0U;
}

/* 对 Prepare 的二十一个对象对逐一验证 exact 和双向 partial alias。 */
static uint32_t TestSafetyRuntimeResultPort_PrepareAliasCoverage(void)
{
    TestSafetyRuntimeResultPortFixture fixture;
    TestSafetyRuntimeResultPortAliasArena arena;
    unsigned char arena_before[sizeof(arena.bytes)];
    SafetyRuntimeResultPortCandidateCapability capability;
    SafetyRuntimeResultPortCandidatePreparedPublish output;
    SafetyRuntimeResultPortCandidatePreparedPublish output_before;
    unsigned char *source_addresses[7];
    unsigned char *addresses[7];
    size_t left_index;
    size_t right_index;
    size_t mode;

    SafetyRuntimeResultPortCandidate_ValidationReset();
    TEST_CHECK(SafetyRuntimeResultPortCandidate_Init(
                   TEST_PORT_INCARNATION_ID) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeResultPort_MakeFixture(
                   TEST_PORT_NORMAL_DEADLINE, &fixture) == 0U);
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &fixture.binding,
                   &capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    source_addresses[0] = (unsigned char *)&fixture.owner_context;
    source_addresses[1] = (unsigned char *)&fixture.owner;
    source_addresses[2] = (unsigned char *)&fixture.input_context;
    source_addresses[3] = (unsigned char *)&fixture.position_contract;
    source_addresses[4] = (unsigned char *)&fixture.binding;
    source_addresses[5] = (unsigned char *)&capability;
    source_addresses[6] = (unsigned char *)&output;

    for (left_index = 0U; left_index < 7U; left_index++) {
        for (right_index = left_index + 1U;
             right_index < 7U;
             right_index++) {
            for (mode = 0U; mode < 3U; mode++) {
                (void)memcpy(
                    addresses,
                    source_addresses,
                    sizeof(source_addresses));
                (void)memset(&arena, 0xA5, sizeof(arena));
                (void)memset(&output, 0x5A, sizeof(output));
                if (mode == 0U) {
                    addresses[left_index] = &arena.bytes[0];
                    addresses[right_index] = &arena.bytes[0];
                } else if (mode == 1U) {
                    addresses[left_index] = &arena.bytes[0];
                    addresses[right_index] =
                        &arena.bytes[TEST_PORT_ALIAS_SHIFT];
                } else {
                    addresses[left_index] =
                        &arena.bytes[TEST_PORT_ALIAS_SHIFT];
                    addresses[right_index] = &arena.bytes[0];
                }
                (void)memcpy(
                    arena_before, arena.bytes, sizeof(arena_before));
                (void)memcpy(
                    &output_before, &output, sizeof(output_before));
                TEST_CHECK(SafetyRuntimeResultPortCandidate_PreparePublish(
                               (const SafetyRuntimeOwnerCandidateContext *)
                                   addresses[0],
                               fixture.owner.binding.runtime_generation,
                               (const SafetyRuntimeOwnerCandidateState *)
                                   addresses[1],
                               (const SafetyFixedFrequencyInputProjectionContext *)
                                   addresses[2],
                               (const SafetyPositionCoordinateCandidate *)
                                   addresses[3],
                               TEST_PORT_POSITION_UNIT,
                               (const SafetyRuntimeResultBindingCandidate *)
                                   addresses[4],
                               (const SafetyRuntimeResultPortCandidateCapability *)
                                   addresses[5],
                               fixture.owner.runtime.last_now_ms,
                               (SafetyRuntimeResultPortCandidatePreparedPublish *)
                                   addresses[6]) ==
                           SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_INVALID_ARGUMENT);
                TEST_CHECK(TestSafetyRuntimeResultPort_RepresentationsEqual(
                    arena.bytes, arena_before, sizeof(arena_before)));
                TEST_CHECK(TestSafetyRuntimeResultPort_RepresentationsEqual(
                    (const unsigned char *)&output,
                    (const unsigned char *)&output_before,
                    sizeof(output)));
            }
        }
    }

    TEST_CHECK(TestSafetyRuntimeResultPort_PrepareFixture(
                   &fixture,
                   &capability,
                   fixture.owner.runtime.last_now_ms,
                   &output) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    return 0U;
}

/* 对 Commit 的二十八个对象对逐一验证 exact 和双向 partial alias。 */
static uint32_t TestSafetyRuntimeResultPort_CommitAliasCoverage(void)
{
    TestSafetyRuntimeResultPortFixture fixture;
    TestSafetyRuntimeResultPortAliasArena arena;
    unsigned char arena_before[sizeof(arena.bytes)];
    SafetyRuntimeResultPortCandidateCapability capability;
    SafetyRuntimeResultPortCandidatePreparedPublish prepared_publish;
    SafetyRuntimeResultPortCandidateAdvance output;
    SafetyRuntimeResultPortCandidateAdvance output_before;
    unsigned char *source_addresses[8];
    unsigned char *addresses[8];
    size_t left_index;
    size_t right_index;
    size_t mode;

    SafetyRuntimeResultPortCandidate_ValidationReset();
    TEST_CHECK(SafetyRuntimeResultPortCandidate_Init(
                   TEST_PORT_INCARNATION_ID) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeResultPort_MakeFixture(
                   TEST_PORT_NORMAL_DEADLINE, &fixture) == 0U);
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &fixture.binding,
                   &capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeResultPort_PrepareFixture(
                   &fixture,
                   &capability,
                   fixture.owner.runtime.last_now_ms,
                   &prepared_publish) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    source_addresses[0] = (unsigned char *)&fixture.owner_context;
    source_addresses[1] = (unsigned char *)&fixture.owner;
    source_addresses[2] = (unsigned char *)&fixture.input_context;
    source_addresses[3] = (unsigned char *)&fixture.position_contract;
    source_addresses[4] = (unsigned char *)&fixture.binding;
    source_addresses[5] = (unsigned char *)&capability;
    source_addresses[6] = (unsigned char *)&prepared_publish;
    source_addresses[7] = (unsigned char *)&output;

    for (left_index = 0U; left_index < 8U; left_index++) {
        for (right_index = left_index + 1U;
             right_index < 8U;
             right_index++) {
            for (mode = 0U; mode < 3U; mode++) {
                (void)memcpy(
                    addresses,
                    source_addresses,
                    sizeof(source_addresses));
                (void)memset(&arena, 0xA5, sizeof(arena));
                (void)memset(&output, 0x5A, sizeof(output));
                if (mode == 0U) {
                    addresses[left_index] = &arena.bytes[0];
                    addresses[right_index] = &arena.bytes[0];
                } else if (mode == 1U) {
                    addresses[left_index] = &arena.bytes[0];
                    addresses[right_index] =
                        &arena.bytes[TEST_PORT_ALIAS_SHIFT];
                } else {
                    addresses[left_index] =
                        &arena.bytes[TEST_PORT_ALIAS_SHIFT];
                    addresses[right_index] = &arena.bytes[0];
                }
                (void)memcpy(
                    arena_before, arena.bytes, sizeof(arena_before));
                (void)memcpy(
                    &output_before, &output, sizeof(output_before));
                TEST_CHECK(
                    SafetyRuntimeResultPortCandidate_CommitPreparedPublish(
                        (const SafetyRuntimeOwnerCandidateContext *)
                            addresses[0],
                        fixture.owner.binding.runtime_generation,
                        (const SafetyRuntimeOwnerCandidateState *)
                            addresses[1],
                        (const SafetyFixedFrequencyInputProjectionContext *)
                            addresses[2],
                        (const SafetyPositionCoordinateCandidate *)
                            addresses[3],
                        TEST_PORT_POSITION_UNIT,
                        (const SafetyRuntimeResultBindingCandidate *)
                            addresses[4],
                        (const SafetyRuntimeResultPortCandidateCapability *)
                            addresses[5],
                        fixture.owner.runtime.last_now_ms,
                        (const SafetyRuntimeResultPortCandidatePreparedPublish *)
                            addresses[6],
                        (SafetyRuntimeResultPortCandidateAdvance *)
                            addresses[7]) ==
                    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_INVALID_ARGUMENT);
                TEST_CHECK(TestSafetyRuntimeResultPort_RepresentationsEqual(
                    arena.bytes, arena_before, sizeof(arena_before)));
                TEST_CHECK(TestSafetyRuntimeResultPort_RepresentationsEqual(
                    (const unsigned char *)&output,
                    (const unsigned char *)&output_before,
                    sizeof(output)));
            }
        }
    }

    TEST_CHECK(TestSafetyRuntimeResultPort_CommitFixture(
                   &fixture,
                   &capability,
                   fixture.owner.runtime.last_now_ms,
                   &prepared_publish,
                   &output) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    return 0U;
}

/* 连续存储中的相邻对象应正常签发和消费，不得被边界比较误拒绝。 */
static uint32_t TestSafetyRuntimeResultPort_AdjacentObjects(void)
{
    TestSafetyRuntimeResultPortFixture fixture;
    TestSafetyRuntimeResultPortIssueAdjacent issue;
    TestSafetyRuntimeResultPortConsumeAdjacent consume;
    TestSafetyRuntimeResultPortPrepareAdjacent prepare;
    TestSafetyRuntimeResultPortCommitAdjacent commit;

    SafetyRuntimeResultPortCandidate_ValidationReset();
    TEST_CHECK(SafetyRuntimeResultPortCandidate_Init(
                   TEST_PORT_INCARNATION_ID) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeResultPort_MakeFixture(
                   TEST_PORT_NORMAL_DEADLINE, &fixture) == 0U);
    issue.owner = fixture.owner;
    issue.input_context = fixture.input_context;
    issue.position_contract = fixture.position_contract;
    issue.binding = fixture.binding;
    (void)memset(&issue.capability, 0, sizeof(issue.capability));
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &issue.owner,
                   &issue.input_context,
                   &issue.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &issue.binding,
                   &issue.capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);

    consume.owner_context = fixture.owner_context;
    consume.owner = fixture.owner;
    consume.input_context = fixture.input_context;
    consume.position_contract = fixture.position_contract;
    consume.binding = fixture.binding;
    consume.capability = issue.capability;
    (void)memset(&consume.advance, 0, sizeof(consume.advance));
    TEST_CHECK(
        SafetyRuntimeResultPortCandidate_PublishConsumeAndAdvanceOwner(
            &consume.owner_context,
            consume.owner.binding.runtime_generation,
            &consume.owner,
            &consume.input_context,
            &consume.position_contract,
            TEST_PORT_POSITION_UNIT,
            &consume.binding,
            &consume.capability,
            consume.owner.runtime.last_now_ms,
            &consume.advance) ==
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);

    SafetyRuntimeResultPortCandidate_ValidationReset();
    TEST_CHECK(SafetyRuntimeResultPortCandidate_Init(
                   TEST_PORT_INCARNATION_ID) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    prepare.owner_context = fixture.owner_context;
    prepare.owner = fixture.owner;
    prepare.input_context = fixture.input_context;
    prepare.position_contract = fixture.position_contract;
    prepare.binding = fixture.binding;
    (void)memset(&prepare.capability, 0, sizeof(prepare.capability));
    (void)memset(
        &prepare.prepared_publish, 0, sizeof(prepare.prepared_publish));
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &prepare.owner,
                   &prepare.input_context,
                   &prepare.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &prepare.binding,
                   &prepare.capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyRuntimeResultPortCandidate_PreparePublish(
                   &prepare.owner_context,
                   prepare.owner.binding.runtime_generation,
                   &prepare.owner,
                   &prepare.input_context,
                   &prepare.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &prepare.binding,
                   &prepare.capability,
                   prepare.owner.runtime.last_now_ms,
                   &prepare.prepared_publish) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);

    commit.owner_context = prepare.owner_context;
    commit.owner = prepare.owner;
    commit.input_context = prepare.input_context;
    commit.position_contract = prepare.position_contract;
    commit.binding = prepare.binding;
    commit.capability = prepare.capability;
    commit.prepared_publish = prepare.prepared_publish;
    (void)memset(&commit.advance, 0, sizeof(commit.advance));
    TEST_CHECK(SafetyRuntimeResultPortCandidate_CommitPreparedPublish(
                   &commit.owner_context,
                   commit.owner.binding.runtime_generation,
                   &commit.owner,
                   &commit.input_context,
                   &commit.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &commit.binding,
                   &commit.capability,
                   commit.owner.runtime.last_now_ms,
                   &commit.prepared_publish,
                   &commit.advance) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    return 0U;
}

/* 空指针和未初始化失败必须清零独立输出，且不得隐式建立私有槽。 */
static uint32_t TestSafetyRuntimeResultPort_FailureZeroing(void)
{
    TestSafetyRuntimeResultPortFixture fixture;
    SafetyRuntimeResultPortCandidateCapability capability;
    SafetyRuntimeResultPortCandidatePreparedPublish prepared_publish;
    SafetyRuntimeResultPortCandidateAdvance advance;

    TEST_CHECK(TestSafetyRuntimeResultPort_MakeFixture(
                   TEST_PORT_NORMAL_DEADLINE, &fixture) == 0U);
    SafetyRuntimeResultPortCandidate_ValidationReset();
    (void)memset(&capability, 0xA5, sizeof(capability));
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &fixture.binding,
                   &capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_NOT_INITIALIZED);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&capability, sizeof(capability)));
    (void)memset(&prepared_publish, 0xA5, sizeof(prepared_publish));
    TEST_CHECK(TestSafetyRuntimeResultPort_PrepareFixture(
                   &fixture,
                   &capability,
                   fixture.owner.runtime.last_now_ms,
                   &prepared_publish) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_NOT_INITIALIZED);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&prepared_publish,
        sizeof(prepared_publish)));

    TEST_CHECK(SafetyRuntimeResultPortCandidate_Init(
                   TEST_PORT_INCARNATION_ID) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    (void)memset(&capability, 0xA5, sizeof(capability));
    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   NULL,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &fixture.binding,
                   &capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&capability, sizeof(capability)));

    (void)memset(&prepared_publish, 0xA5, sizeof(prepared_publish));
    TEST_CHECK(TestSafetyRuntimeResultPort_PrepareFixture(
                   &fixture,
                   &capability,
                   fixture.owner.runtime.last_now_ms,
                   &prepared_publish) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_SLOT_EMPTY);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&prepared_publish,
        sizeof(prepared_publish)));

    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(
        SafetyRuntimeResultPortCandidate_PublishConsumeAndAdvanceOwner(
            &fixture.owner_context,
            fixture.owner.binding.runtime_generation,
            &fixture.owner,
            &fixture.input_context,
            &fixture.position_contract,
            TEST_PORT_POSITION_UNIT,
            &fixture.binding,
            &capability,
            fixture.owner.runtime.last_now_ms,
            &advance) ==
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_SLOT_EMPTY);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&advance, sizeof(advance)));

    TEST_CHECK(SafetyRuntimeResultPortCandidate_IssueCapability(
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &fixture.binding,
                   &capability) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    (void)memset(&prepared_publish, 0xA5, sizeof(prepared_publish));
    TEST_CHECK(SafetyRuntimeResultPortCandidate_PreparePublish(
                   &fixture.owner_context,
                   fixture.owner.binding.runtime_generation,
                   NULL,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &fixture.binding,
                   &capability,
                   fixture.owner.runtime.last_now_ms,
                   &prepared_publish) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&prepared_publish,
        sizeof(prepared_publish)));
    TEST_CHECK(TestSafetyRuntimeResultPort_PrepareFixture(
                   &fixture,
                   &capability,
                   fixture.owner.runtime.last_now_ms,
                   &prepared_publish) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);

    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(SafetyRuntimeResultPortCandidate_CommitPreparedPublish(
                   &fixture.owner_context,
                   fixture.owner.binding.runtime_generation,
                   &fixture.owner,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &fixture.binding,
                   &capability,
                   fixture.owner.runtime.last_now_ms,
                   NULL,
                   &advance) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&advance, sizeof(advance)));
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(SafetyRuntimeResultPortCandidate_CommitPreparedPublish(
                   &fixture.owner_context,
                   fixture.owner.binding.runtime_generation,
                   NULL,
                   &fixture.input_context,
                   &fixture.position_contract,
                   TEST_PORT_POSITION_UNIT,
                   &fixture.binding,
                   &capability,
                   fixture.owner.runtime.last_now_ms,
                   &prepared_publish,
                   &advance) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(SafetyTest_AreBytesZero(
        (const unsigned char *)&advance, sizeof(advance)));
    TEST_CHECK(TestSafetyRuntimeResultPort_CommitFixture(
                   &fixture,
                   &capability,
                   fixture.owner.runtime.last_now_ms,
                   &prepared_publish,
                   &advance) ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    return 0U;
}

/* 顺序执行结果端口全部独立主机用例并返回首个失败序号。 */
int main(void)
{
    static uint32_t (*const tests[])(void) = {
        TestSafetyRuntimeResultPort_Lifecycle,
        TestSafetyRuntimeResultPort_InterPhaseChanges,
        TestSafetyRuntimeResultPort_PreparedDamageAndReplay,
        TestSafetyRuntimeResultPort_WrapperCompatibility,
        TestSafetyRuntimeResultPort_CompletionWindow,
        TestSafetyRuntimeResultPort_RejectionPreservesSlot,
        TestSafetyRuntimeResultPort_PaddingIndependentBinding,
        TestSafetyRuntimeResultPort_RetryGenerationIsolation,
        TestSafetyRuntimeResultPort_CounterExhaustion,
        TestSafetyRuntimeResultPort_CommittedFaultLocked,
        TestSafetyRuntimeResultPort_IssueAliasCoverage,
        TestSafetyRuntimeResultPort_ConsumeAliasCoverage,
        TestSafetyRuntimeResultPort_PrepareAliasCoverage,
        TestSafetyRuntimeResultPort_CommitAliasCoverage,
        TestSafetyRuntimeResultPort_AdjacentObjects,
        TestSafetyRuntimeResultPort_FailureZeroing};
    size_t test_index;

    for (test_index = 0U;
         test_index < (sizeof(tests) / sizeof(tests[0]));
         test_index++) {
        if (tests[test_index]() != 0U) {
            return ((int)test_index) + 1;
        }
    }
    return 0;
}
