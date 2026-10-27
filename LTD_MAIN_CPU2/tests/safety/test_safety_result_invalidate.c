/*
 * 测试职责：验证 host-only RESULT_INVALIDATE 协调器的成组提交、失败关闭和对象边界。
 * 执行边界：只使用内存纯值和现有候选接口，不访问 ResultPort、payload seqlock 或 MCU 外设。
 */
#include "safety_test_runtime_fixture.h"
#include "safety_test_value_helpers.h"
#include "safety_result_invalidate_candidate.h"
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

#define TEST_INVALIDATE_GATE_CRC_BYTE_COUNT 124UL
#define TEST_INVALIDATE_ALIAS_OFFSET 8UL
#define TEST_INVALIDATE_ALIAS_ARENA_SIZE 4096UL
#define TEST_INVALIDATE_OBJECT_COUNT 6UL
#define TEST_INVALIDATE_ALIAS_LAYOUT_COUNT 3UL

/* 单个夹具保存真实签发的失效票据和四种允许的同上下文结果门状态。 */
typedef struct {
    SafetyRuntimeOwnerCandidateContext context;
    uint64_t runtime_generation;
    SafetyRuntimeOwnerCandidateState owner;
    SafetyRuntimeOwnerCandidateActionTicket ticket;
    SafetyRuntimeOwnerCandidateCompletionFact fact;
    SafetyResultGateCandidateState open_gate;
    SafetyResultGateCandidateState pending_gate;
    SafetyResultGateCandidateState updating_gate;
    SafetyResultGateCandidateState closed_gate;
} TestSafetyResultInvalidateFixture;

/* Apply 的六个外部对象按公开参数顺序编号。 */
typedef enum {
    TEST_INVALIDATE_OBJECT_CONTEXT = 0,
    TEST_INVALIDATE_OBJECT_OWNER,
    TEST_INVALIDATE_OBJECT_TICKET,
    TEST_INVALIDATE_OBJECT_FACT,
    TEST_INVALIDATE_OBJECT_GATE,
    TEST_INVALIDATE_OBJECT_ADVANCE
} TestSafetyResultInvalidateObject;

/* 每个无序对象对覆盖精确和两个有向部分重叠布局。 */
typedef enum {
    TEST_INVALIDATE_ALIAS_EXACT = 0,
    TEST_INVALIDATE_ALIAS_SECOND_STARTS_INSIDE_FIRST,
    TEST_INVALIDATE_ALIAS_FIRST_STARTS_INSIDE_SECOND
} TestSafetyResultInvalidateAliasLayout;

/* union 只在主机测试内提供满足全部目标类型对齐的原始对象存储。 */
typedef union {
    SafetyRuntimeOwnerCandidateContext context;
    SafetyRuntimeOwnerCandidateState owner;
    SafetyRuntimeOwnerCandidateActionTicket ticket;
    SafetyRuntimeOwnerCandidateCompletionFact fact;
    SafetyResultGateCandidateState gate;
    SafetyResultInvalidateCandidateAdvance advance;
    uint64_t alignment;
    unsigned char bytes[TEST_INVALIDATE_ALIAS_ARENA_SIZE];
} TestSafetyResultInvalidateAliasArena;

/* 类型化指针集合用于逐对替换参数地址，不读取重叠对象内容。 */
typedef struct {
    const SafetyRuntimeOwnerCandidateContext *context;
    const SafetyRuntimeOwnerCandidateState *owner;
    const SafetyRuntimeOwnerCandidateActionTicket *ticket;
    const SafetyRuntimeOwnerCandidateCompletionFact *fact;
    const SafetyResultGateCandidateState *gate;
    SafetyResultInvalidateCandidateAdvance *advance;
} TestSafetyResultInvalidatePointers;

/* 整体快照证明重叠前置拒绝没有修改任何调用方存储。 */
typedef struct {
    TestSafetyResultInvalidateFixture fixture;
    SafetyResultInvalidateCandidateAdvance advance;
    TestSafetyResultInvalidateAliasArena arena;
} TestSafetyResultInvalidateAliasContext;

_Static_assert(
    (sizeof(SafetyRuntimeOwnerCandidateContext) %
     TEST_INVALIDATE_ALIAS_OFFSET) == 0U,
    "owner context size must preserve adjacent alignment");
_Static_assert(
    (sizeof(SafetyRuntimeOwnerCandidateState) %
     TEST_INVALIDATE_ALIAS_OFFSET) == 0U,
    "owner state size must preserve adjacent alignment");
_Static_assert(
    (sizeof(SafetyRuntimeOwnerCandidateActionTicket) %
     TEST_INVALIDATE_ALIAS_OFFSET) == 0U,
    "action ticket size must preserve adjacent alignment");
_Static_assert(
    (sizeof(SafetyRuntimeOwnerCandidateCompletionFact) %
     TEST_INVALIDATE_ALIAS_OFFSET) == 0U,
    "completion fact size must preserve adjacent alignment");
_Static_assert(
    (sizeof(SafetyResultGateCandidateState) %
     TEST_INVALIDATE_ALIAS_OFFSET) == 0U,
    "result gate size must preserve adjacent alignment");
_Static_assert(
    (sizeof(SafetyResultInvalidateCandidateAdvance) %
     TEST_INVALIDATE_ALIAS_OFFSET) == 0U,
    "result invalidate advance size must preserve adjacent alignment");
_Static_assert(
    (sizeof(SafetyResultInvalidateCandidateAdvance) +
     TEST_INVALIDATE_ALIAS_OFFSET) <=
        TEST_INVALIDATE_ALIAS_ARENA_SIZE,
    "result invalidate alias arena is too small");

/* 对象表示只通过字符类型读取，符合字符指针例外。 */
#define TestSafetyResultInvalidate_IsZero(object_, object_size_) \
    SafetyTest_AreBytesZero(                     \
        (const unsigned char *)(object_), (object_size_))

/* 构造只携带类型和时刻的规范事件。 */
static SafetyRuntimeEvent TestSafetyResultInvalidate_MakeEvent(
    SafetyRuntimeEventType type,
    uint64_t now_ms)
{
    SafetyRuntimeEvent event = {0};

    event.type = type;
    event.now_ms = now_ms;
    return event;
}

/* 原地推进测试运行核；current 和 next 精确同址是运行核允许的唯一别名。 */
static SafetyRuntimeResult TestSafetyResultInvalidate_TickRuntime(
    SafetyRuntime *runtime,
    const SafetyRuntimeEvent *event,
    SafetyRuntimeAction *action)
{
    return SafetyRuntime_Tick(runtime, event, runtime, action);
}

/* 为当前待决动作构造规范成功回执，运动动作同时携带实际应用事实。 */
static SafetyRuntimeResult TestSafetyResultInvalidate_CompleteRuntimeAction(
    SafetyRuntime *runtime,
    uint64_t now_ms,
    SafetyRuntimeAction *action)
{
    SafetyRuntimeEvent event = TestSafetyResultInvalidate_MakeEvent(
        SAFETY_RUNTIME_EVENT_ACTION_COMPLETED,
        now_ms);

    event.action_id = runtime->pending_action_id;
    event.action_type = runtime->pending_action;
    event.port_status = SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    if (runtime->pending_action == SAFETY_RUNTIME_ACTION_MOTION_MOVE) {
        event.motion_action_applied_valid = 1U;
        event.motion_action_applied_at_ms =
            runtime->pending_started_ms + UINT64_C(1);
        event.motion_fact_valid = 1U;
        event.confirmed_motion_direction = runtime->pending_direction;
        event.confirmed_motion_speed_x100 = runtime->pending_speed_x100;
        event.motion_fact_captured_at_ms = now_ms;
    } else if (
        runtime->pending_action == SAFETY_RUNTIME_ACTION_MOTION_STOP) {
        event.motion_action_applied_valid = 1U;
        event.motion_action_applied_at_ms =
            runtime->pending_started_ms + UINT64_C(1);
        event.motion_fact_valid = 1U;
        event.confirmed_motion_direction =
            SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
        event.confirmed_motion_speed_x100 = 0U;
        event.motion_fact_captured_at_ms = now_ms;
    } else {
        /* 非运动完成事实必须保持全部运动载荷为零。 */
    }
    return TestSafetyResultInvalidate_TickRuntime(runtime, &event, action);
}

/* 向测试运行核提交一份合法组合样本。 */
static SafetyRuntimeResult TestSafetyResultInvalidate_SubmitSample(
    SafetyRuntime *runtime,
    uint64_t now_ms,
    uint32_t sample_counter,
    uint32_t frequency_hz_x1000,
    SafetyRuntimeAction *action)
{
    SafetyRuntimeEvent event = TestSafetyResultInvalidate_MakeEvent(
        SAFETY_RUNTIME_EVENT_SAMPLE_READY,
        now_ms);

    event.sample.frequency_hz_x1000 = frequency_hz_x1000;
    event.sample.sample_counter = sample_counter;
    event.sample.data_age_ms = 0U;
    event.sample.position_01mm = 40000;
    event.sample.quality_ok = 1U;
    return TestSafetyResultInvalidate_TickRuntime(runtime, &event, action);
}

/*
 * 函数用途：用真实运行核时序建立一份已发布 TRACKING 状态。
 * 调用场景：夹具随后提交离带样本，由 owner 正式签发 RESULT_INVALIDATE 票据。
 * 关键约束：发布前依次完成启动、运动、停机和三个稳定新样本。
 */
static uint32_t TestSafetyResultInvalidate_ReachPublishedRuntime(
    SafetyRuntime *runtime)
{
    const SafetyRuntimeConfig config =
        SafetyTest_MakeRuntimeConfig();
    SafetyRuntimeEvent event;
    SafetyRuntimeAction action;

    TEST_CHECK(SafetyRuntime_Init(runtime) == SAFETY_RUNTIME_RESULT_OK);
    event = TestSafetyResultInvalidate_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED,
        UINT64_C(10));
    event.start_config = config;
    TEST_CHECK(TestSafetyResultInvalidate_TickRuntime(
                   runtime, &event, &action) == SAFETY_RUNTIME_RESULT_OK);
    TEST_CHECK(action.type == SAFETY_RUNTIME_ACTION_SENSOR_START);
    TEST_CHECK(TestSafetyResultInvalidate_CompleteRuntimeAction(
                   runtime, UINT64_C(11), &action) ==
               SAFETY_RUNTIME_RESULT_OK);

    TEST_CHECK(TestSafetyResultInvalidate_SubmitSample(
                   runtime,
                   UINT64_C(12),
                   1U,
                   config.fixed_frequency.target_frequency_hz_x1000 +
                       config.fixed_frequency.deadband_hz_x1000 + 1U,
                   &action) == SAFETY_RUNTIME_RESULT_OK);
    TEST_CHECK(action.type == SAFETY_RUNTIME_ACTION_MOTION_MOVE);
    TEST_CHECK(TestSafetyResultInvalidate_CompleteRuntimeAction(
                   runtime, UINT64_C(14), &action) ==
               SAFETY_RUNTIME_RESULT_OK);

    TEST_CHECK(TestSafetyResultInvalidate_SubmitSample(
                   runtime,
                   UINT64_C(15),
                   2U,
                   config.fixed_frequency.target_frequency_hz_x1000,
                   &action) == SAFETY_RUNTIME_RESULT_OK);
    TEST_CHECK(action.type == SAFETY_RUNTIME_ACTION_MOTION_STOP);
    TEST_CHECK(TestSafetyResultInvalidate_CompleteRuntimeAction(
                   runtime, UINT64_C(17), &action) ==
               SAFETY_RUNTIME_RESULT_OK);

    TEST_CHECK(TestSafetyResultInvalidate_SubmitSample(
                   runtime,
                   UINT64_C(18),
                   3U,
                   config.fixed_frequency.target_frequency_hz_x1000,
                   &action) == SAFETY_RUNTIME_RESULT_OK);
    TEST_CHECK(action.type == SAFETY_RUNTIME_ACTION_NONE);
    TEST_CHECK(TestSafetyResultInvalidate_SubmitSample(
                   runtime,
                   UINT64_C(19),
                   4U,
                   config.fixed_frequency.target_frequency_hz_x1000,
                   &action) == SAFETY_RUNTIME_RESULT_OK);
    TEST_CHECK(action.type == SAFETY_RUNTIME_ACTION_NONE);
    TEST_CHECK(TestSafetyResultInvalidate_SubmitSample(
                   runtime,
                   UINT64_C(20),
                   5U,
                   config.fixed_frequency.target_frequency_hz_x1000,
                   &action) == SAFETY_RUNTIME_RESULT_OK);
    TEST_CHECK(action.type == SAFETY_RUNTIME_ACTION_RESULT_PUBLISH);
    TEST_CHECK(TestSafetyResultInvalidate_CompleteRuntimeAction(
                   runtime, UINT64_C(21), &action) ==
               SAFETY_RUNTIME_RESULT_OK);
    TEST_CHECK(runtime->state == SAFETY_RUNTIME_STATE_TRACKING);
    TEST_CHECK(runtime->result_published != 0U);
    TEST_CHECK(runtime->result_invalidation_required != 0U);
    return 0U;
}

/* 把一个 32 位字段按固定小端顺序追加到 gate 规范化缓冲区。 */
static void TestSafetyResultInvalidate_AppendU32Le(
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

/* 把一个 64 位字段按两个小端字追加到 gate 规范化缓冲区。 */
static void TestSafetyResultInvalidate_AppendU64Le(
    uint8_t *bytes,
    size_t *offset,
    uint64_t value)
{
    TestSafetyResultInvalidate_AppendU32Le(
        bytes,
        offset,
        (uint32_t)(value & UINT64_C(0xFFFFFFFF)));
    TestSafetyResultInvalidate_AppendU32Le(
        bytes,
        offset,
        (uint32_t)(value >> 32U));
}

/* 按公开 schema 字段顺序重封主机测试构造的 gate 状态。 */
static void TestSafetyResultInvalidate_SealGate(
    SafetyResultGateCandidateState *state)
{
    uint8_t bytes[TEST_INVALIDATE_GATE_CRC_BYTE_COUNT] = {0};
    size_t offset = 0U;

    bytes[offset++] = (uint8_t)'S';
    bytes[offset++] = (uint8_t)'R';
    bytes[offset++] = (uint8_t)'G';
    bytes[offset++] = (uint8_t)'C';
    TestSafetyResultInvalidate_AppendU32Le(
        bytes, &offset, state->schema_version);
    TestSafetyResultInvalidate_AppendU32Le(
        bytes, &offset, state->struct_size);
    TestSafetyResultInvalidate_AppendU32Le(
        bytes, &offset, state->gate_state);
    TestSafetyResultInvalidate_AppendU32Le(
        bytes, &offset, state->gate_epoch);
    TestSafetyResultInvalidate_AppendU64Le(
        bytes, &offset, state->boot_incarnation_id);
    TestSafetyResultInvalidate_AppendU64Le(
        bytes, &offset, state->safety_session_epoch_id);
    TestSafetyResultInvalidate_AppendU32Le(
        bytes, &offset, state->time_domain_id);
    TestSafetyResultInvalidate_AppendU32Le(
        bytes, &offset, state->config_generation);
    TestSafetyResultInvalidate_AppendU32Le(
        bytes, &offset, state->config_crc32c);
    TestSafetyResultInvalidate_AppendU32Le(
        bytes, &offset, state->last_sample_counter);
    TestSafetyResultInvalidate_AppendU32Le(
        bytes, &offset, state->last_payload_even_sequence);
    TestSafetyResultInvalidate_AppendU32Le(
        bytes, &offset, state->active_content_crc32c);
    TestSafetyResultInvalidate_AppendU32Le(
        bytes, &offset, state->active_content_crc32c_inverse);
    TestSafetyResultInvalidate_AppendU32Le(
        bytes, &offset, state->reserved_zero);
    TestSafetyResultInvalidate_AppendU64Le(
        bytes, &offset, state->active_read_deadline_ms);
    TestSafetyResultInvalidate_AppendU64Le(
        bytes, &offset, state->active_committed_at_ms);
    TestSafetyResultInvalidate_AppendU32Le(
        bytes, &offset, state->pending_source_input_content_crc32c);
    TestSafetyResultInvalidate_AppendU32Le(
        bytes,
        &offset,
        state->pending_source_input_content_crc32c_inverse);
    TestSafetyResultInvalidate_AppendU32Le(
        bytes, &offset, state->pending_sensor_sample_counter);
    TestSafetyResultInvalidate_AppendU32Le(
        bytes, &offset, state->prepared_content_crc32c);
    TestSafetyResultInvalidate_AppendU32Le(
        bytes, &offset, state->prepared_content_crc32c_inverse);
    TestSafetyResultInvalidate_AppendU32Le(
        bytes, &offset, state->prepared_sensor_sample_counter);
    TestSafetyResultInvalidate_AppendU64Le(
        bytes, &offset, state->prepared_read_deadline_ms);
    TestSafetyResultInvalidate_AppendU64Le(
        bytes, &offset, state->prepared_at_ms);
    state->state_crc32c =
        SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
    state->state_crc32c_inverse = ~state->state_crc32c;
}

/* 从 owner 身份生成结果门上下文。 */
static SafetyResultGateCandidateContext
TestSafetyResultInvalidate_MakeGateContext(
    const SafetyRuntimeOwnerCandidateContext *owner_context)
{
    SafetyResultGateCandidateContext gate_context;

    gate_context.boot_incarnation_id =
        owner_context->boot_incarnation_id;
    gate_context.safety_session_epoch_id =
        owner_context->safety_session_epoch_id;
    gate_context.time_domain_id = owner_context->time_domain_id;
    gate_context.config_generation = owner_context->config_generation;
    gate_context.config_crc32c = owner_context->config_crc32c;
    return gate_context;
}

/* 从公开关闭接口构造 OPEN、INPUT_PENDING、UPDATING 和幂等关闭测试值。 */
static uint32_t TestSafetyResultInvalidate_PrepareGates(
    TestSafetyResultInvalidateFixture *fixture)
{
    const SafetyResultGateCandidateContext gate_context =
        TestSafetyResultInvalidate_MakeGateContext(&fixture->context);
    SafetyResultGateCandidateState zero_gate;

    TEST_CHECK(SafetyResultGateCandidate_Init(&zero_gate) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   &zero_gate,
                   &gate_context,
                   &fixture->open_gate) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);

    fixture->open_gate.gate_state =
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN;
    fixture->open_gate.last_sample_counter = 5U;
    fixture->open_gate.last_payload_even_sequence = 2U;
    fixture->open_gate.active_content_crc32c = 0x13579BDFUL;
    fixture->open_gate.active_content_crc32c_inverse =
        ~fixture->open_gate.active_content_crc32c;
    fixture->open_gate.active_read_deadline_ms = UINT64_C(1000);
    fixture->open_gate.active_committed_at_ms = UINT64_C(100);
    TestSafetyResultInvalidate_SealGate(&fixture->open_gate);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&fixture->open_gate));

    fixture->pending_gate = fixture->open_gate;
    fixture->pending_gate.gate_state =
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_INPUT_PENDING;
    fixture->pending_gate.pending_source_input_content_crc32c =
        0x2468ACE0UL;
    fixture->pending_gate.pending_source_input_content_crc32c_inverse =
        ~fixture->pending_gate.pending_source_input_content_crc32c;
    fixture->pending_gate.pending_sensor_sample_counter = 6U;
    TestSafetyResultInvalidate_SealGate(&fixture->pending_gate);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&fixture->pending_gate));

    fixture->updating_gate = fixture->pending_gate;
    fixture->updating_gate.gate_state =
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_UPDATING;
    fixture->updating_gate.prepared_content_crc32c = 0x10293847UL;
    fixture->updating_gate.prepared_content_crc32c_inverse =
        ~fixture->updating_gate.prepared_content_crc32c;
    fixture->updating_gate.prepared_sensor_sample_counter = 6U;
    fixture->updating_gate.prepared_read_deadline_ms = UINT64_C(900);
    fixture->updating_gate.prepared_at_ms = UINT64_C(200);
    TestSafetyResultInvalidate_SealGate(&fixture->updating_gate);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&fixture->updating_gate));

    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   &fixture->open_gate,
                   &gate_context,
                   &fixture->closed_gate) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&fixture->closed_gate));
    return 0U;
}

/*
 * 函数用途：建立真实 owner 失效票据和匹配 gate 测试夹具。
 * 调用场景：每个独立用例调用，避免前一用例的后继值污染当前输入。
 * 关键约束：测试 hook 只把真实运行核状态重新绑定到 host-only owner，不伪造票据。
 */
static uint32_t TestSafetyResultInvalidate_PrepareFixture(
    TestSafetyResultInvalidateFixture *fixture)
{
    const SafetyRuntimeConfig config =
        SafetyTest_MakeRuntimeConfig();
    SafetyRuntime published_runtime;
    SafetyRuntimeEvent sample_event;
    SafetyRuntimeOwnerCandidateState initial_owner;
    SafetyRuntimeOwnerCandidateAdvance issued;

    (void)memset(fixture, 0, sizeof(*fixture));
    fixture->context.boot_incarnation_id =
        UINT64_C(0x1122334455667788);
    fixture->context.safety_session_epoch_id =
        UINT64_C(0x1020304050607080);
    fixture->context.time_domain_id = 3U;
    fixture->context.config_generation = 7U;
    fixture->context.config_crc32c = 0x89ABCDEFUL;
    fixture->context.reserved_zero = 0U;
    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(
                   &fixture->context,
                   &initial_owner) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    TEST_CHECK(TestSafetyResultInvalidate_ReachPublishedRuntime(
                   &published_runtime) == 0U);
    initial_owner.runtime = published_runtime;
    SafetyRuntimeOwnerCandidate_ValidationRebindRuntime(&initial_owner);

    sample_event = TestSafetyResultInvalidate_MakeEvent(
        SAFETY_RUNTIME_EVENT_SAMPLE_READY,
        UINT64_C(22));
    sample_event.sample.frequency_hz_x1000 =
        config.fixed_frequency.target_frequency_hz_x1000 +
        config.fixed_frequency.deadband_hz_x1000 + 1U;
    sample_event.sample.sample_counter = 6U;
    sample_event.sample.data_age_ms = 0U;
    sample_event.sample.position_01mm = 40010;
    sample_event.sample.quality_ok = 1U;
    TEST_CHECK(SafetyRuntimeOwnerCandidate_Tick(
                   &fixture->context,
                   initial_owner.binding.runtime_generation,
                   &initial_owner,
                   &sample_event,
                   &issued) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    TEST_CHECK(issued.action.type ==
               SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE);
    TEST_CHECK(issued.action_ticket.action_type ==
               (uint32_t)SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE);

    fixture->owner = issued.next_state;
    fixture->runtime_generation =
        issued.next_state.binding.runtime_generation;
    fixture->ticket = issued.action_ticket;
    fixture->fact.completed_at_ms = UINT64_C(23);
    fixture->fact.port_status =
        (uint32_t)SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    fixture->fact.retry_generation = fixture->ticket.retry_generation;
    TEST_CHECK(TestSafetyResultInvalidate_PrepareGates(fixture) == 0U);
    return 0U;
}

/* 检查普通提交同时推进 owner 并关闭 gate，且保留 payload sequence。 */
static bool TestSafetyResultInvalidate_NormalAdvanceIsValid(
    const TestSafetyResultInvalidateFixture *fixture,
    const SafetyResultGateCandidateState *source_gate,
    const SafetyResultInvalidateCandidateAdvance *advance)
{
    uint32_t expected_sample_counter = source_gate->last_sample_counter;
    uint32_t expected_epoch = source_gate->gate_epoch + 1U;

    if (source_gate->pending_sensor_sample_counter > expected_sample_counter) {
        expected_sample_counter = source_gate->pending_sensor_sample_counter;
    }
    if (source_gate->prepared_sensor_sample_counter > expected_sample_counter) {
        expected_sample_counter = source_gate->prepared_sensor_sample_counter;
    }
    if (source_gate->gate_state ==
        (uint32_t)
            SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_CONTEXT_CLOSED) {
        expected_epoch = source_gate->gate_epoch;
    }
    return (advance->owner_advance.next_state.binding.runtime_generation ==
            (fixture->runtime_generation + UINT64_C(1))) &&
           (advance->owner_advance.next_state.runtime.pending_action ==
            SAFETY_RUNTIME_ACTION_NONE) &&
           (advance->owner_advance.next_state.runtime
                .result_invalidation_required == 0U) &&
           (advance->owner_advance.action.type ==
            SAFETY_RUNTIME_ACTION_NONE) &&
           SafetyResultGateCandidate_IsValid(&advance->next_gate) &&
           (advance->next_gate.gate_state ==
            (uint32_t)
                SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_CONTEXT_CLOSED) &&
           (advance->next_gate.gate_epoch == expected_epoch) &&
           (advance->next_gate.last_sample_counter ==
            expected_sample_counter) &&
           (advance->next_gate.last_payload_even_sequence ==
            source_gate->last_payload_even_sequence);
}

/* 验证四种允许 gate 均可正常关闭，已关闭 gate 重试不再推进 epoch。 */
static uint32_t TestSafetyResultInvalidate_SuccessAndIdempotence(void)
{
    TestSafetyResultInvalidateFixture fixture;
    const SafetyResultGateCandidateState *gates[4];
    SafetyResultInvalidateCandidateAdvance advance;
    size_t index;

    TEST_CHECK(TestSafetyResultInvalidate_PrepareFixture(&fixture) == 0U);
    gates[0] = &fixture.open_gate;
    gates[1] = &fixture.pending_gate;
    gates[2] = &fixture.updating_gate;
    gates[3] = &fixture.closed_gate;
    for (index = 0U; index < (sizeof(gates) / sizeof(gates[0])); index++) {
        (void)memset(&advance, 0xA5, sizeof(advance));
        TEST_CHECK(SafetyResultInvalidateCandidate_Apply(
                       &fixture.context,
                       fixture.runtime_generation,
                       &fixture.owner,
                       &fixture.ticket,
                       &fixture.fact,
                       gates[index],
                       &advance) ==
                   SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OK);
        TEST_CHECK(TestSafetyResultInvalidate_NormalAdvanceIsValid(
            &fixture, gates[index], &advance));
        if (gates[index] == &fixture.closed_gate) {
            TEST_CHECK(memcmp(
                           &advance.next_gate,
                           &fixture.closed_gate,
                           sizeof(advance.next_gate)) == 0);
        }
    }
    return 0U;
}

/* 验证整组输出采用后旧票据重放被拒绝且不留下部分后继值。 */
static uint32_t TestSafetyResultInvalidate_ReplayRejected(void)
{
    TestSafetyResultInvalidateFixture fixture;
    SafetyResultInvalidateCandidateAdvance first;
    SafetyResultInvalidateCandidateAdvance replay;

    TEST_CHECK(TestSafetyResultInvalidate_PrepareFixture(&fixture) == 0U);
    TEST_CHECK(SafetyResultInvalidateCandidate_Apply(
                   &fixture.context,
                   fixture.runtime_generation,
                   &fixture.owner,
                   &fixture.ticket,
                   &fixture.fact,
                   &fixture.open_gate,
                   &first) == SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OK);
    (void)memset(&replay, 0xA5, sizeof(replay));
    TEST_CHECK(SafetyResultInvalidateCandidate_Apply(
                   &fixture.context,
                   first.owner_advance.next_state.binding.runtime_generation,
                   &first.owner_advance.next_state,
                   &fixture.ticket,
                   &fixture.fact,
                   &first.next_gate,
                   &replay) ==
               SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_COMPLETION_TICKET_MISMATCH);
    TEST_CHECK(TestSafetyResultInvalidate_IsZero(&replay, sizeof(replay)));
    return 0U;
}

/* 验证等于动作 deadline 的完成事实提交故障锁定，并选择 TRIP/TERMINAL gate。 */
static uint32_t TestSafetyResultInvalidate_DeadlineFault(void)
{
    TestSafetyResultInvalidateFixture fixture;
    SafetyRuntimeOwnerCandidateCompletionFact deadline_fact;
    SafetyResultGateCandidateState terminal_source;
    SafetyResultInvalidateCandidateAdvance advance;

    TEST_CHECK(TestSafetyResultInvalidate_PrepareFixture(&fixture) == 0U);
    deadline_fact = fixture.fact;
    deadline_fact.completed_at_ms = fixture.owner.runtime.pending_deadline_ms;
    TEST_CHECK(SafetyResultInvalidateCandidate_Apply(
                   &fixture.context,
                   fixture.runtime_generation,
                   &fixture.owner,
                   &fixture.ticket,
                   &deadline_fact,
                   &fixture.open_gate,
                   &advance) ==
               SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED);
    TEST_CHECK(advance.owner_advance.next_state.runtime.state ==
               SAFETY_RUNTIME_STATE_FAULT_LOCKED);
    TEST_CHECK(advance.owner_advance.action.type ==
               SAFETY_RUNTIME_ACTION_TRIP);
    TEST_CHECK(advance.next_gate.gate_state ==
               (uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TRIP_CLOSED);
    TEST_CHECK(advance.next_gate.last_payload_even_sequence ==
               fixture.open_gate.last_payload_even_sequence);

    terminal_source = fixture.open_gate;
    terminal_source.gate_epoch =
        SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_MAX_NORMAL;
    TestSafetyResultInvalidate_SealGate(&terminal_source);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&terminal_source));
    TEST_CHECK(SafetyResultInvalidateCandidate_Apply(
                   &fixture.context,
                   fixture.runtime_generation,
                   &fixture.owner,
                   &fixture.ticket,
                   &deadline_fact,
                   &terminal_source,
                   &advance) ==
               SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED);
    TEST_CHECK(advance.next_gate.gate_state ==
               (uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TERMINAL_CLOSED);
    return 0U;
}

/* 验证动作、上下文、gate、完成事实和代际拒绝均返回全零独立输出。 */
static uint32_t TestSafetyResultInvalidate_InvalidInputs(void)
{
    TestSafetyResultInvalidateFixture fixture;
    SafetyRuntimeOwnerCandidateContext changed_context;
    SafetyRuntimeOwnerCandidateActionTicket changed_ticket;
    SafetyRuntimeOwnerCandidateCompletionFact changed_fact;
    SafetyResultGateCandidateState changed_gate;
    SafetyResultInvalidateCandidateAdvance advance;

    TEST_CHECK(TestSafetyResultInvalidate_PrepareFixture(&fixture) == 0U);

    changed_ticket = fixture.ticket;
    changed_ticket.action_type =
        (uint32_t)SAFETY_RUNTIME_ACTION_SENSOR_STOP;
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(SafetyResultInvalidateCandidate_Apply(
                   &fixture.context,
                   fixture.runtime_generation,
                   &fixture.owner,
                   &changed_ticket,
                   &fixture.fact,
                   &fixture.open_gate,
                   &advance) ==
               SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_ACTION_INVALID);
    TEST_CHECK(TestSafetyResultInvalidate_IsZero(&advance, sizeof(advance)));

    changed_ticket = fixture.ticket;
    changed_ticket.frequency_hz_x1000 = 1U;
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(SafetyResultInvalidateCandidate_Apply(
                   &fixture.context,
                   fixture.runtime_generation,
                   &fixture.owner,
                   &changed_ticket,
                   &fixture.fact,
                   &fixture.open_gate,
                   &advance) ==
               SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_ACTION_INVALID);
    TEST_CHECK(TestSafetyResultInvalidate_IsZero(&advance, sizeof(advance)));

    changed_context = fixture.context;
    changed_context.reserved_zero = 1U;
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(SafetyResultInvalidateCandidate_Apply(
                   &changed_context,
                   fixture.runtime_generation,
                   &fixture.owner,
                   &fixture.ticket,
                   &fixture.fact,
                   &fixture.open_gate,
                   &advance) ==
               SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OWNER_CONTEXT_INVALID);
    TEST_CHECK(TestSafetyResultInvalidate_IsZero(&advance, sizeof(advance)));

    changed_context = fixture.context;
    changed_context.config_crc32c ^= 1U;
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(SafetyResultInvalidateCandidate_Apply(
                   &changed_context,
                   fixture.runtime_generation,
                   &fixture.owner,
                   &fixture.ticket,
                   &fixture.fact,
                   &fixture.open_gate,
                   &advance) ==
               SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_CONTEXT_MISMATCH);
    TEST_CHECK(TestSafetyResultInvalidate_IsZero(&advance, sizeof(advance)));

    changed_gate = fixture.open_gate;
    changed_gate.state_crc32c ^= 1U;
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(SafetyResultInvalidateCandidate_Apply(
                   &fixture.context,
                   fixture.runtime_generation,
                   &fixture.owner,
                   &fixture.ticket,
                   &fixture.fact,
                   &changed_gate,
                   &advance) ==
               SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_GATE_INVALID);
    TEST_CHECK(TestSafetyResultInvalidate_IsZero(&advance, sizeof(advance)));

    TEST_CHECK(SafetyResultGateCandidate_CloseFromTrip(
                   &fixture.open_gate,
                   &changed_gate) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED);
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(SafetyResultInvalidateCandidate_Apply(
                   &fixture.context,
                   fixture.runtime_generation,
                   &fixture.owner,
                   &fixture.ticket,
                   &fixture.fact,
                   &changed_gate,
                   &advance) ==
               SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_GATE_STATE_INVALID);
    TEST_CHECK(TestSafetyResultInvalidate_IsZero(&advance, sizeof(advance)));

    changed_ticket = fixture.ticket;
    changed_ticket.ticket_crc32c ^= 1U;
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(SafetyResultInvalidateCandidate_Apply(
                   &fixture.context,
                   fixture.runtime_generation,
                   &fixture.owner,
                   &changed_ticket,
                   &fixture.fact,
                   &fixture.open_gate,
                   &advance) ==
               SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_COMPLETION_TICKET_INVALID);
    TEST_CHECK(TestSafetyResultInvalidate_IsZero(&advance, sizeof(advance)));

    changed_fact = fixture.fact;
    changed_fact.port_status =
        (uint32_t)SAFETY_RUNTIME_PORT_STATUS_UNSPECIFIED;
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(SafetyResultInvalidateCandidate_Apply(
                   &fixture.context,
                   fixture.runtime_generation,
                   &fixture.owner,
                   &fixture.ticket,
                   &changed_fact,
                   &fixture.open_gate,
                   &advance) ==
               SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_COMPLETION_FACT_INVALID);
    TEST_CHECK(TestSafetyResultInvalidate_IsZero(&advance, sizeof(advance)));

    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(SafetyResultInvalidateCandidate_Apply(
                   &fixture.context,
                   fixture.runtime_generation + UINT64_C(1),
                   &fixture.owner,
                   &fixture.ticket,
                   &fixture.fact,
                   &fixture.open_gate,
                   &advance) ==
               SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OWNER_GENERATION_MISMATCH);
    TEST_CHECK(TestSafetyResultInvalidate_IsZero(&advance, sizeof(advance)));

    changed_context = fixture.context;
    changed_context.config_crc32c ^= 1U;
    changed_gate = fixture.open_gate;
    changed_gate.config_crc32c = changed_context.config_crc32c;
    TestSafetyResultInvalidate_SealGate(&changed_gate);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&changed_gate));
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(SafetyResultInvalidateCandidate_Apply(
                   &changed_context,
                   fixture.runtime_generation,
                   &fixture.owner,
                   &fixture.ticket,
                   &fixture.fact,
                   &changed_gate,
                   &advance) ==
               SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OWNER_CONTEXT_MISMATCH);
    TEST_CHECK(TestSafetyResultInvalidate_IsZero(&advance, sizeof(advance)));

    changed_gate = fixture.open_gate;
    changed_gate.gate_epoch =
        SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_MAX_NORMAL;
    TestSafetyResultInvalidate_SealGate(&changed_gate);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&changed_gate));
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(SafetyResultInvalidateCandidate_Apply(
                   &fixture.context,
                   fixture.runtime_generation,
                   &fixture.owner,
                   &fixture.ticket,
                   &fixture.fact,
                   &changed_gate,
                   &advance) ==
               SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_GATE_CLOSE_REJECTED);
    TEST_CHECK(TestSafetyResultInvalidate_IsZero(&advance, sizeof(advance)));
    return 0U;
}

/* 验证每个空输入都清零独立输出，空输出只返回参数错误。 */
static uint32_t TestSafetyResultInvalidate_NullArguments(void)
{
    TestSafetyResultInvalidateFixture fixture;
    SafetyResultInvalidateCandidateAdvance advance;

    TEST_CHECK(TestSafetyResultInvalidate_PrepareFixture(&fixture) == 0U);
#define TEST_INVALIDATE_NULL_INPUT(call_)                                  \
    do {                                                                   \
        (void)memset(&advance, 0xA5, sizeof(advance));                     \
        TEST_CHECK((call_) ==                                              \
                   SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_INVALID_ARGUMENT); \
        TEST_CHECK(TestSafetyResultInvalidate_IsZero(                      \
            &advance, sizeof(advance)));                                   \
    } while (0)

    TEST_INVALIDATE_NULL_INPUT(SafetyResultInvalidateCandidate_Apply(
        NULL,
        fixture.runtime_generation,
        &fixture.owner,
        &fixture.ticket,
        &fixture.fact,
        &fixture.open_gate,
        &advance));
    TEST_INVALIDATE_NULL_INPUT(SafetyResultInvalidateCandidate_Apply(
        &fixture.context,
        fixture.runtime_generation,
        NULL,
        &fixture.ticket,
        &fixture.fact,
        &fixture.open_gate,
        &advance));
    TEST_INVALIDATE_NULL_INPUT(SafetyResultInvalidateCandidate_Apply(
        &fixture.context,
        fixture.runtime_generation,
        &fixture.owner,
        NULL,
        &fixture.fact,
        &fixture.open_gate,
        &advance));
    TEST_INVALIDATE_NULL_INPUT(SafetyResultInvalidateCandidate_Apply(
        &fixture.context,
        fixture.runtime_generation,
        &fixture.owner,
        &fixture.ticket,
        NULL,
        &fixture.open_gate,
        &advance));
    TEST_INVALIDATE_NULL_INPUT(SafetyResultInvalidateCandidate_Apply(
        &fixture.context,
        fixture.runtime_generation,
        &fixture.owner,
        &fixture.ticket,
        &fixture.fact,
        NULL,
        &advance));
#undef TEST_INVALIDATE_NULL_INPUT

    TEST_CHECK(SafetyResultInvalidateCandidate_Apply(
                   &fixture.context,
                   fixture.runtime_generation,
                   &fixture.owner,
                   &fixture.ticket,
                   &fixture.fact,
                   &fixture.open_gate,
                   NULL) ==
               SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    return 0U;
}

/* 返回公开对象编号对应的固定大小。 */
static size_t TestSafetyResultInvalidate_ObjectSize(
    TestSafetyResultInvalidateObject object)
{
    size_t size;

    switch (object) {
        case TEST_INVALIDATE_OBJECT_CONTEXT:
            size = sizeof(SafetyRuntimeOwnerCandidateContext);
            break;
        case TEST_INVALIDATE_OBJECT_OWNER:
            size = sizeof(SafetyRuntimeOwnerCandidateState);
            break;
        case TEST_INVALIDATE_OBJECT_TICKET:
            size = sizeof(SafetyRuntimeOwnerCandidateActionTicket);
            break;
        case TEST_INVALIDATE_OBJECT_FACT:
            size = sizeof(SafetyRuntimeOwnerCandidateCompletionFact);
            break;
        case TEST_INVALIDATE_OBJECT_GATE:
            size = sizeof(SafetyResultGateCandidateState);
            break;
        case TEST_INVALIDATE_OBJECT_ADVANCE:
        default:
            size = sizeof(SafetyResultInvalidateCandidateAdvance);
            break;
    }
    return size;
}

/* 把指定公开参数重定向到测试 arena 的一个自然对齐地址。 */
static void TestSafetyResultInvalidate_SetPointer(
    TestSafetyResultInvalidatePointers *pointers,
    TestSafetyResultInvalidateObject object,
    unsigned char *address)
{
    switch (object) {
        case TEST_INVALIDATE_OBJECT_CONTEXT:
            pointers->context =
                (const SafetyRuntimeOwnerCandidateContext *)
                    address;
            break;
        case TEST_INVALIDATE_OBJECT_OWNER:
            pointers->owner =
                (const SafetyRuntimeOwnerCandidateState *)
                    address;
            break;
        case TEST_INVALIDATE_OBJECT_TICKET:
            pointers->ticket =
                (const SafetyRuntimeOwnerCandidateActionTicket *)
                    address;
            break;
        case TEST_INVALIDATE_OBJECT_FACT:
            pointers->fact =
                (const SafetyRuntimeOwnerCandidateCompletionFact *)
                    address;
            break;
        case TEST_INVALIDATE_OBJECT_GATE:
            pointers->gate =
                (const SafetyResultGateCandidateState *)address;
            break;
        case TEST_INVALIDATE_OBJECT_ADVANCE:
        default:
            pointers->advance =
                (SafetyResultInvalidateCandidateAdvance *)address;
            break;
    }
}

/* 建立默认独立参数指针。 */
static TestSafetyResultInvalidatePointers
TestSafetyResultInvalidate_MakePointers(
    TestSafetyResultInvalidateAliasContext *context)
{
    TestSafetyResultInvalidatePointers pointers;

    pointers.context = &context->fixture.context;
    pointers.owner = &context->fixture.owner;
    pointers.ticket = &context->fixture.ticket;
    pointers.fact = &context->fixture.fact;
    pointers.gate = &context->fixture.open_gate;
    pointers.advance = &context->advance;
    return pointers;
}

/* 调用 Apply，统一供别名和紧邻边界向量使用。 */
static SafetyResultInvalidateCandidateResult
TestSafetyResultInvalidate_ApplyPointers(
    const TestSafetyResultInvalidatePointers *pointers,
    uint64_t runtime_generation)
{
    return SafetyResultInvalidateCandidate_Apply(
        pointers->context,
        runtime_generation,
        pointers->owner,
        pointers->ticket,
        pointers->fact,
        pointers->gate,
        pointers->advance);
}

/* 执行一个禁止的精确或有向部分重叠布局，并证明全部存储保持。 */
static uint32_t TestSafetyResultInvalidate_RunAliasCase(
    const TestSafetyResultInvalidateFixture *fixture,
    TestSafetyResultInvalidateObject first_object,
    TestSafetyResultInvalidateObject second_object,
    TestSafetyResultInvalidateAliasLayout layout)
{
    TestSafetyResultInvalidateAliasContext context;
    TestSafetyResultInvalidateAliasContext before;
    TestSafetyResultInvalidatePointers pointers;
    unsigned char *first_address = context.arena.bytes;
    unsigned char *second_address = context.arena.bytes;

    (void)memset(&context, 0xA5, sizeof(context));
    (void)memcpy(&context.fixture, fixture, sizeof(context.fixture));
    pointers = TestSafetyResultInvalidate_MakePointers(&context);
    if (layout == TEST_INVALIDATE_ALIAS_SECOND_STARTS_INSIDE_FIRST) {
        second_address += TEST_INVALIDATE_ALIAS_OFFSET;
    } else if (layout ==
               TEST_INVALIDATE_ALIAS_FIRST_STARTS_INSIDE_SECOND) {
        first_address += TEST_INVALIDATE_ALIAS_OFFSET;
    } else {
        /* 精确布局的两个对象从同一地址开始。 */
    }
    TestSafetyResultInvalidate_SetPointer(
        &pointers, first_object, first_address);
    TestSafetyResultInvalidate_SetPointer(
        &pointers, second_object, second_address);
    (void)memcpy(&before, &context, sizeof(before));
    TEST_CHECK(TestSafetyResultInvalidate_ApplyPointers(
                   &pointers,
                   fixture->runtime_generation) ==
               SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&context, &before, sizeof(context)) == 0);
    return 0U;
}

/* 验证六个对象形成的十五个无序对及每对三种重叠布局。 */
static uint32_t TestSafetyResultInvalidate_AllAliases(void)
{
    TestSafetyResultInvalidateFixture fixture;
    uint32_t first_index;
    uint32_t second_index;
    uint32_t layout;

    TEST_CHECK(TestSafetyResultInvalidate_PrepareFixture(&fixture) == 0U);
    for (first_index = 0U;
         first_index < TEST_INVALIDATE_OBJECT_COUNT;
         first_index++) {
        for (second_index = first_index + 1U;
             second_index < TEST_INVALIDATE_OBJECT_COUNT;
             second_index++) {
            for (layout = 0U;
                 layout < TEST_INVALIDATE_ALIAS_LAYOUT_COUNT;
                 layout++) {
                TEST_CHECK(TestSafetyResultInvalidate_RunAliasCase(
                               &fixture,
                               (TestSafetyResultInvalidateObject)first_index,
                               (TestSafetyResultInvalidateObject)second_index,
                               (TestSafetyResultInvalidateAliasLayout)layout) ==
                           0U);
            }
        }
    }
    return 0U;
}

/* 把一份有效输入或未提交输出表示复制到紧邻测试地址。 */
static void TestSafetyResultInvalidate_StoreObject(
    TestSafetyResultInvalidateObject object,
    unsigned char *address,
    const TestSafetyResultInvalidateFixture *fixture)
{
    switch (object) {
        case TEST_INVALIDATE_OBJECT_CONTEXT:
            (void)memcpy(address, &fixture->context, sizeof(fixture->context));
            break;
        case TEST_INVALIDATE_OBJECT_OWNER:
            (void)memcpy(address, &fixture->owner, sizeof(fixture->owner));
            break;
        case TEST_INVALIDATE_OBJECT_TICKET:
            (void)memcpy(address, &fixture->ticket, sizeof(fixture->ticket));
            break;
        case TEST_INVALIDATE_OBJECT_FACT:
            (void)memcpy(address, &fixture->fact, sizeof(fixture->fact));
            break;
        case TEST_INVALIDATE_OBJECT_GATE:
            (void)memcpy(
                address, &fixture->open_gate, sizeof(fixture->open_gate));
            break;
        case TEST_INVALIDATE_OBJECT_ADVANCE:
        default:
            (void)memset(
                address,
                0xA5,
                sizeof(SafetyResultInvalidateCandidateAdvance));
            break;
    }
}

/* 执行一个 first 尾后字节恰好等于 second 首字节的合法紧邻布局。 */
static uint32_t TestSafetyResultInvalidate_RunAdjacentCase(
    const TestSafetyResultInvalidateFixture *fixture,
    TestSafetyResultInvalidateObject first_object,
    TestSafetyResultInvalidateObject second_object)
{
    TestSafetyResultInvalidateAliasContext context;
    TestSafetyResultInvalidatePointers pointers;
    unsigned char *first_address = context.arena.bytes;
    unsigned char *second_address =
        first_address + TestSafetyResultInvalidate_ObjectSize(first_object);

    (void)memset(&context, 0xA5, sizeof(context));
    (void)memcpy(&context.fixture, fixture, sizeof(context.fixture));
    TestSafetyResultInvalidate_StoreObject(
        first_object, first_address, fixture);
    TestSafetyResultInvalidate_StoreObject(
        second_object, second_address, fixture);
    pointers = TestSafetyResultInvalidate_MakePointers(&context);
    TestSafetyResultInvalidate_SetPointer(
        &pointers, first_object, first_address);
    TestSafetyResultInvalidate_SetPointer(
        &pointers, second_object, second_address);
    TEST_CHECK(TestSafetyResultInvalidate_ApplyPointers(
                   &pointers,
                   fixture->runtime_generation) ==
               SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OK);
    return 0U;
}

/* 验证所有三十个有向紧邻边界均不被误判为重叠。 */
static uint32_t TestSafetyResultInvalidate_AllAdjacentBoundaries(void)
{
    TestSafetyResultInvalidateFixture fixture;
    uint32_t first_index;
    uint32_t second_index;

    TEST_CHECK(TestSafetyResultInvalidate_PrepareFixture(&fixture) == 0U);
    for (first_index = 0U;
         first_index < TEST_INVALIDATE_OBJECT_COUNT;
         first_index++) {
        for (second_index = 0U;
             second_index < TEST_INVALIDATE_OBJECT_COUNT;
             second_index++) {
            if (first_index != second_index) {
                TEST_CHECK(TestSafetyResultInvalidate_RunAdjacentCase(
                               &fixture,
                               (TestSafetyResultInvalidateObject)first_index,
                               (TestSafetyResultInvalidateObject)second_index) ==
                           0U);
            }
        }
    }
    return 0U;
}

/* 顺序执行 RESULT_INVALIDATE 候选全部独立主机用例。 */
int main(void)
{
    static uint32_t (*const tests[])(void) = {
        TestSafetyResultInvalidate_SuccessAndIdempotence,
        TestSafetyResultInvalidate_ReplayRejected,
        TestSafetyResultInvalidate_DeadlineFault,
        TestSafetyResultInvalidate_InvalidInputs,
        TestSafetyResultInvalidate_NullArguments,
        TestSafetyResultInvalidate_AllAliases,
        TestSafetyResultInvalidate_AllAdjacentBoundaries};
    size_t test_index;

    for (test_index = 0U;
         test_index < (sizeof(tests) / sizeof(tests[0]));
         test_index++) {
        if (tests[test_index]() != 0U) {
            return (int)(test_index + 1U);
        }
    }
    return 0;
}
