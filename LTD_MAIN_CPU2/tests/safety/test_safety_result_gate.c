/*
 * 测试职责：验证主机候选结果门的关闭、开放、更新、读取和终止边界。
 * 执行边界：仅使用内存值向量，不接产品运行核、正式 receipt、CAS 或 MCU 外设。
 */
#include "safety_test_value_helpers.h"
#include "safety_config_source_integrity.h"
#include "safety_test_config_fixture.h"
#include "safety_test_input_fixture.h"
#include "safety_fixed_frequency_config_internal.h"
#include "safety_fixed_frequency_input_internal.h"
#include "safety_result_gate_candidate.h"
#include "safety_result_invalidate_candidate.h"
#include "safety_result_update_publish_candidate.h"
#include "safety_runtime_fault_result_close_candidate.h"
#include "safety_runtime_ingress_candidate.h"
#include "safety_runtime_owner_candidate.h"
#include "safety_runtime_result_binding_candidate.h"
#include "safety_runtime_result_port_candidate.h"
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

#define TEST_GATE_NOW_MS UINT64_C(1110)
#define TEST_GATE_READ_DEADLINE_MS UINT64_C(1180)
#define TEST_GATE_STABLE_DEADLINE_MS UINT64_C(1200)
#define TEST_GATE_POST_STOP_DEADLINE_MS UINT64_C(1150)
#define TEST_GATE_MAX_COUNTER_DELTA 4UL
#define TEST_GATE_INITIAL_CLOSED_EPOCH 1UL
#define TEST_GATE_FIRST_SEQUENCE 2UL
#define TEST_GATE_SECOND_SEQUENCE 4UL
#define TEST_GATE_STATE_CRC_BYTE_COUNT 124UL

/* 一组通过现有候选接口生成的合法配置、稳定状态和结果内容。 */
typedef struct {
    SafetyConfigSnapshot config;
    SafetyInputAssembly assembly;
    SafetyFixedFrequencyConfig algorithm_config;
    SafetyFixedFrequencyState owner_state;
    SafetyStableResultCandidateState stable;
    SafetyResultContent content;
    SafetyResultGateCandidateContext context;
} TestSafetyResultGateFixture;

typedef struct {
    uint64_t prefix;
    SafetyResultGateCandidateState value;
} TestSafetyFaultResultCloseShiftedGate;

typedef struct {
    uint64_t prefix;
    SafetyRuntimeFaultResultCloseCandidateAdvance value;
} TestSafetyFaultResultCloseShiftedAdvance;

typedef struct {
    SafetyResultGateCandidateState gate;
    SafetyRuntimeFaultResultCloseCandidateAdvance advance;
} TestSafetyFaultResultCloseAdjacentArena;

typedef struct {
    SafetyRuntimeFaultResultCloseCandidateAdvance advance;
    SafetyResultGateCandidateState gate;
} TestSafetyFaultResultCloseReverseAdjacentArena;

/* host-only 重叠布局使用 union，形成 MISRA C:2012 Rule 19.2 偏离候选。 */
typedef union {
    SafetyResultGateCandidateState gate;
    SafetyRuntimeFaultResultCloseCandidateAdvance advance;
    TestSafetyFaultResultCloseShiftedGate shifted_gate;
    TestSafetyFaultResultCloseShiftedAdvance shifted_advance;
} TestSafetyFaultResultCloseOverlapArena;

/* 三种提交对象共用同一地址，用于验证任意输入输出别名均被拒绝。 */
typedef union {
    SafetyResultGateCandidateState gate;
    SafetyRuntimeFaultResultCloseCandidateAdvance advance;
    SafetyRuntimeFaultResultCloseCandidateCommit commit;
} TestSafetyFaultResultCloseCommitOverlapArena;

_Static_assert(
    offsetof(TestSafetyFaultResultCloseShiftedGate, value) == 8UL,
    "fault result close shifted gate offset changed");
_Static_assert(
    offsetof(TestSafetyFaultResultCloseShiftedAdvance, value) == 8UL,
    "fault result close shifted advance offset changed");
_Static_assert(
    offsetof(TestSafetyFaultResultCloseShiftedGate, value) <
        sizeof(SafetyRuntimeFaultResultCloseCandidateAdvance),
    "shifted gate must partially overlap fault result close output");
_Static_assert(
    offsetof(TestSafetyFaultResultCloseShiftedAdvance, value) <
        sizeof(SafetyResultGateCandidateState),
    "shifted output must partially overlap result gate");
_Static_assert(
    offsetof(TestSafetyFaultResultCloseAdjacentArena, advance) ==
        sizeof(SafetyResultGateCandidateState),
    "fault result close objects must be adjacent");
_Static_assert(
    offsetof(TestSafetyFaultResultCloseReverseAdjacentArena, gate) ==
        sizeof(SafetyRuntimeFaultResultCloseCandidateAdvance),
    "fault result close reverse objects must be adjacent");

static const SafetyRuntimeFaultResultCloseCandidateAdvance
    g_test_fault_result_close_zero_advance = {0};
static const SafetyRuntimeFaultResultCloseCandidateCommit
    g_test_fault_result_close_zero_commit = {0};

/*
 * 函数用途：从夹具身份生成结果门当前上下文。
 * 调用场景：关闭结果门及 reader 当前身份校验前调用。
 * 关键约束：字段逐值来自已构造配置和复合输入，不签发正式 receipt。
 */
static SafetyResultGateCandidateContext TestSafetyResultGate_MakeContext(
    const SafetyConfigSnapshot *config,
    const SafetyInputAssembly *assembly)
{
    SafetyResultGateCandidateContext context;

    context.boot_incarnation_id = assembly->context.boot_incarnation_id;
    context.safety_session_epoch_id =
        assembly->context.safety_session_epoch_id;
    context.time_domain_id = assembly->context.time_domain_id;
    context.config_generation = config->source_param_generation;
    context.config_crc32c = config->config_crc32c;
    return context;
}

/*
 * 函数用途：从当前配置和输入身份生成稳定链消费上下文。
 * 调用场景：夹具初始化方式 5 稳定选择状态前调用。
 * 关键约束：消费期限是测试纯值，不代表正式时域 authority。
 */
static SafetyFixedFrequencyInputProjectionContext
TestSafetyResultGate_MakeStableContext(
    const SafetyConfigSnapshot *config,
    const SafetyInputAssembly *assembly)
{
    SafetyFixedFrequencyInputProjectionContext context;

    context.boot_incarnation_id = assembly->context.boot_incarnation_id;
    context.safety_session_epoch_id =
        assembly->context.safety_session_epoch_id;
    context.time_domain_id = assembly->context.time_domain_id;
    context.config_generation = config->source_param_generation;
    context.config_crc32c = config->config_crc32c;
    context.consume_deadline_ms = TEST_GATE_STABLE_DEADLINE_MS;
    return context;
}

/*
 * 函数用途：同步配置身份并构造一份完整复合输入快照。
 * 调用场景：稳定链首批样本和每个后续 TRACK 样本进入算法前调用。
 * 关键约束：通过正式纯构造接口生成快照，不直接伪造内容 CRC。
 */
static SafetyInputSnapshotResult TestSafetyResultGate_BuildInput(
    SafetyInputAssembly *assembly,
    const SafetyConfigSnapshot *config,
    SafetyInputSnapshot *out_input)
{
    assembly->context.config_generation = config->source_param_generation;
    assembly->context.config_crc32c = config->config_crc32c;
    return SafetyInputSnapshot_Build(assembly, out_input);
}

/*
 * 函数用途：在测试夹具内生成一次方式 5 纯算法转换，再交给稳定结果纯消费者。
 * 调用场景：结果门夹具建立和 TRACK 更新生成稳定内容时调用。
 * 关键约束：夹具内 Step 仅构造测试值，不构成产品 transition provenance 或 authority；
 *           只有 Step 和纯消费者均成功时才同时提交 owner、稳定绑定和内容。
 */
static SafetyStableResultCandidateResult
TestSafetyResultGate_ConsumeStableInput(
    TestSafetyResultGateFixture *fixture,
    const SafetyInputSnapshot *input,
    uint64_t now_ms)
{
    SafetyFixedFrequencyInputProjectionContext input_context;
    SafetyFixedFrequencyInput projected_input;
    SafetyStableResultCandidateObservedTransition observed_transition;
    SafetyStableResultCandidateConsumption consumption;
    SafetyStableResultCandidateResult result;

    if ((fixture == NULL) || (input == NULL)) {
        return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    input_context.boot_incarnation_id =
        fixture->stable.boot_incarnation_id;
    input_context.safety_session_epoch_id =
        fixture->stable.safety_session_epoch_id;
    input_context.time_domain_id = fixture->stable.time_domain_id;
    input_context.config_generation = fixture->stable.config_generation;
    input_context.config_crc32c = fixture->stable.config_crc32c;
    input_context.consume_deadline_ms = fixture->stable.consume_deadline_ms;
    if (SafetyFixedFrequencyInputProjection_BuildForContext(
            input,
            &input_context,
            now_ms,
            &projected_input) !=
        SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK) {
        return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INPUT_REJECTED;
    }
    if (SafetyFixedFrequency_Step(
            &fixture->algorithm_config,
            &projected_input,
            &fixture->owner_state,
            &observed_transition.transition) !=
        SAFETY_FIXED_FREQUENCY_RESULT_OK) {
        return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_TRANSITION_INVALID;
    }
    observed_transition.source_input_content_crc32c = input->content_crc32c;
    observed_transition.source_input_content_crc32c_inverse =
        input->content_crc32c_inverse;

    result = SafetyStableResultCandidate_ConsumeTransition(
        &fixture->config,
        input,
        now_ms,
        &fixture->stable,
        &observed_transition,
        &consumption);
    if ((result == SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT) ||
        (result == SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONTENT_READY)) {
        fixture->owner_state = observed_transition.transition.next_state;
        fixture->stable = consumption.next_binding;
        fixture->content = consumption.content;
    }
    return result;
}

/*
 * 函数用途：从当前结果内容提取待处理输入身份。
 * 调用场景：OPEN 后宣布下一份 TRACK 输入前调用。
 * 关键约束：完整输入 CRC 对、样本号和上下文必须来自同一份内容对象。
 */
static SafetyResultGateCandidateInputIdentity
TestSafetyResultGate_MakeInputIdentity(
    const SafetyResultGateCandidateContext *context,
    const SafetyResultContent *content)
{
    SafetyResultGateCandidateInputIdentity identity;

    identity.context = *context;
    identity.source_input_content_crc32c =
        content->source_input.content_crc32c;
    identity.source_input_content_crc32c_inverse =
        content->source_input.content_crc32c_inverse;
    identity.sensor_sample_counter =
        content->source_input.sensor_sample_counter;
    return identity;
}

/* 对象表示只通过字符类型读取，符合字符指针例外。 */
#define TestSafetyResultGate_IsZero(object_, object_size_) \
    SafetyTest_AreBytesZero(                     \
        (const unsigned char *)(object_), (object_size_))

/*
 * 函数用途：把 32 位测试字段按小端顺序追加到规范化缓冲区。
 * 调用场景：为边界、因果错配和字段损坏向量重新封印合法状态。
 * 关键约束：调用方保证固定缓冲区剩余空间充足。
 */
static void TestSafetyResultGate_AppendU32Le(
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

/*
 * 函数用途：把 64 位测试字段按两个小端 32 位字追加到缓冲区。
 * 调用场景：边界或故障注入状态的身份和期限字段规范化时调用。
 * 关键约束：不直接依赖主机字节序或结构填充。
 */
static void TestSafetyResultGate_AppendU64Le(
    uint8_t *bytes,
    size_t *offset,
    uint64_t value)
{
    TestSafetyResultGate_AppendU32Le(
        bytes,
        offset,
        (uint32_t)(value & UINT64_C(0xFFFFFFFF)));
    TestSafetyResultGate_AppendU32Le(
        bytes,
        offset,
        (uint32_t)(value >> 32U));
}

/*
 * 函数用途：按公开 schema 字段顺序重新封印一份故障注入状态。
 * 调用场景：构造计数耗尽、跨对象因果错配和内部字段关系负例时调用。
 * 关键约束：仅用于主机测试的自洽变异，不进入 ARM 或产品构建。
 */
static void TestSafetyResultGate_ResealState(
    SafetyResultGateCandidateState *state)
{
    uint8_t bytes[TEST_GATE_STATE_CRC_BYTE_COUNT] = {0};
    size_t offset = 0U;

    bytes[offset] = (uint8_t)'S';
    offset++;
    bytes[offset] = (uint8_t)'R';
    offset++;
    bytes[offset] = (uint8_t)'G';
    offset++;
    bytes[offset] = (uint8_t)'C';
    offset++;
    TestSafetyResultGate_AppendU32Le(bytes, &offset, state->schema_version);
    TestSafetyResultGate_AppendU32Le(bytes, &offset, state->struct_size);
    TestSafetyResultGate_AppendU32Le(bytes, &offset, state->gate_state);
    TestSafetyResultGate_AppendU32Le(bytes, &offset, state->gate_epoch);
    TestSafetyResultGate_AppendU64Le(
        bytes, &offset, state->boot_incarnation_id);
    TestSafetyResultGate_AppendU64Le(
        bytes, &offset, state->safety_session_epoch_id);
    TestSafetyResultGate_AppendU32Le(bytes, &offset, state->time_domain_id);
    TestSafetyResultGate_AppendU32Le(
        bytes, &offset, state->config_generation);
    TestSafetyResultGate_AppendU32Le(bytes, &offset, state->config_crc32c);
    TestSafetyResultGate_AppendU32Le(
        bytes, &offset, state->last_sample_counter);
    TestSafetyResultGate_AppendU32Le(
        bytes, &offset, state->last_payload_even_sequence);
    TestSafetyResultGate_AppendU32Le(
        bytes, &offset, state->active_content_crc32c);
    TestSafetyResultGate_AppendU32Le(
        bytes, &offset, state->active_content_crc32c_inverse);
    TestSafetyResultGate_AppendU32Le(bytes, &offset, state->reserved_zero);
    TestSafetyResultGate_AppendU64Le(
        bytes, &offset, state->active_read_deadline_ms);
    TestSafetyResultGate_AppendU64Le(
        bytes, &offset, state->active_committed_at_ms);
    TestSafetyResultGate_AppendU32Le(
        bytes, &offset, state->pending_source_input_content_crc32c);
    TestSafetyResultGate_AppendU32Le(
        bytes,
        &offset,
        state->pending_source_input_content_crc32c_inverse);
    TestSafetyResultGate_AppendU32Le(
        bytes, &offset, state->pending_sensor_sample_counter);
    TestSafetyResultGate_AppendU32Le(
        bytes, &offset, state->prepared_content_crc32c);
    TestSafetyResultGate_AppendU32Le(
        bytes, &offset, state->prepared_content_crc32c_inverse);
    TestSafetyResultGate_AppendU32Le(
        bytes, &offset, state->prepared_sensor_sample_counter);
    TestSafetyResultGate_AppendU64Le(
        bytes, &offset, state->prepared_read_deadline_ms);
    TestSafetyResultGate_AppendU64Le(
        bytes, &offset, state->prepared_at_ms);
    state->state_crc32c = SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
    state->state_crc32c_inverse = ~state->state_crc32c;
}

/*
 * 函数用途：判断状态的全部可见、pending 和 prepared 字段是否规范清零。
 * 调用场景：精确复核 TRIP 和 TERMINAL 输出时调用。
 * 关键约束：只检查不可见字段；状态种类、epoch、上下文和历史由调用者另行检查。
 */
static bool TestSafetyResultGate_VisibilityIsZero(
    const SafetyResultGateCandidateState *state)
{
    return (state->active_content_crc32c == 0U) &&
           (state->active_content_crc32c_inverse == 0U) &&
           (state->active_read_deadline_ms == UINT64_C(0)) &&
           (state->active_committed_at_ms == UINT64_C(0)) &&
           (state->pending_source_input_content_crc32c == 0U) &&
           (state->pending_source_input_content_crc32c_inverse == 0U) &&
           (state->pending_sensor_sample_counter == 0U) &&
           (state->prepared_content_crc32c == 0U) &&
           (state->prepared_content_crc32c_inverse == 0U) &&
           (state->prepared_sensor_sample_counter == 0U) &&
           (state->prepared_read_deadline_ms == UINT64_C(0)) &&
           (state->prepared_at_ms == UINT64_C(0));
}

/*
 * 函数用途：精确复核一次普通语义拒绝产生的 TRIP 转换。
 * 调用场景：低 epoch 的 Compare、Announce、Begin、Commit 和显式 trip 失败向量。
 * 关键约束：必须推进一次 epoch，保留可信上下文及历史，并只清除可见性。
 */
static bool TestSafetyResultGate_IsTripTransitionFrom(
    const SafetyResultGateCandidateState *current,
    const SafetyResultGateCandidateState *next)
{
    return SafetyResultGateCandidate_IsValid(current) &&
           SafetyResultGateCandidate_IsValid(next) &&
           (next->gate_state ==
            (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TRIP_CLOSED) &&
           (next->gate_epoch == (current->gate_epoch + 1U)) &&
           (next->boot_incarnation_id == current->boot_incarnation_id) &&
           (next->safety_session_epoch_id ==
            current->safety_session_epoch_id) &&
           (next->time_domain_id == current->time_domain_id) &&
           (next->config_generation == current->config_generation) &&
           (next->config_crc32c == current->config_crc32c) &&
           (next->last_sample_counter == current->last_sample_counter) &&
           (next->last_payload_even_sequence ==
            current->last_payload_even_sequence) &&
           TestSafetyResultGate_VisibilityIsZero(next);
}

/*
 * 函数用途：精确复核唯一规范化的终止关闭状态。
 * 调用场景：损坏状态、epoch 耗尽或 payload sequence 耗尽向量。
 * 关键约束：终止态丢弃全部上下文和历史，只保留终止 epoch/sequence 标记。
 */
static bool TestSafetyResultGate_IsTerminalClosed(
    const SafetyResultGateCandidateState *state)
{
    return SafetyResultGateCandidate_IsValid(state) &&
           (state->gate_state ==
            (uint32_t)
                SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TERMINAL_CLOSED) &&
           (state->gate_epoch ==
            SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_TERMINAL) &&
           (state->boot_incarnation_id == UINT64_C(0)) &&
           (state->safety_session_epoch_id == UINT64_C(0)) &&
           (state->time_domain_id == 0U) &&
           (state->config_generation == 0U) &&
           (state->config_crc32c == 0U) &&
           (state->last_sample_counter == 0U) &&
           (state->last_payload_even_sequence ==
            SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_TERMINAL_EVEN) &&
           TestSafetyResultGate_VisibilityIsZero(state);
}

/*
 * 函数用途：检查同一上下文活动态到 CONTEXT_CLOSED 的普通关闭转换。
 * 调用场景：验证 INPUT_PENDING 和 UPDATING 也可在非故障退出时撤销可见性。
 * 关键约束：epoch 只推进一次，待处理样本折入历史下界后清除全部可见字段。
 */
static bool TestSafetyResultGate_IsContextCloseTransitionFrom(
    const SafetyResultGateCandidateState *current_state,
    const SafetyResultGateCandidateState *next_state)
{
    uint32_t expected_last_sample_counter =
        current_state->last_sample_counter;

    if (current_state->pending_sensor_sample_counter >
        expected_last_sample_counter) {
        expected_last_sample_counter =
            current_state->pending_sensor_sample_counter;
    }
    if (current_state->prepared_sensor_sample_counter >
        expected_last_sample_counter) {
        expected_last_sample_counter =
            current_state->prepared_sensor_sample_counter;
    }
    return SafetyResultGateCandidate_IsValid(current_state) &&
           SafetyResultGateCandidate_IsValid(next_state) &&
           (next_state->gate_state ==
            (uint32_t)
                SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_CONTEXT_CLOSED) &&
           (next_state->gate_epoch == (current_state->gate_epoch + 1U)) &&
           (next_state->boot_incarnation_id ==
            current_state->boot_incarnation_id) &&
           (next_state->safety_session_epoch_id ==
            current_state->safety_session_epoch_id) &&
           (next_state->time_domain_id == current_state->time_domain_id) &&
           (next_state->config_generation ==
            current_state->config_generation) &&
           (next_state->config_crc32c == current_state->config_crc32c) &&
           (next_state->last_sample_counter ==
            expected_last_sample_counter) &&
           (next_state->last_payload_even_sequence ==
            current_state->last_payload_even_sequence) &&
           TestSafetyResultGate_VisibilityIsZero(next_state);
}

/*
 * 函数用途：验证关闭终态吸收全部状态变更 API 且对象逐字节保持。
 * 调用场景：分别对规范 TRIP_CLOSED 和 TERMINAL_CLOSED 调用。
 * 关键约束：任何 API 都不得推进 epoch、改变历史或重新建立可见字段。
 */
static uint32_t TestSafetyResultGate_CheckAbsorbingState(
    const SafetyResultGateCandidateState *state,
    SafetyResultGateCandidateResult expected_result,
    const TestSafetyResultGateFixture *fixture,
    const SafetyResultGateCandidateInputIdentity *identity)
{
    SafetyResultGateCandidateState output;

    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   state,
                   &fixture->context,
                   &output) == expected_result);
    TEST_CHECK(memcmp(state, &output, sizeof(output)) == 0);
    TEST_CHECK(SafetyResultGateCandidate_CloseFromTrip(state, &output) ==
               expected_result);
    TEST_CHECK(memcmp(state, &output, sizeof(output)) == 0);
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   state,
                   &fixture->context,
                   state->gate_epoch,
                   &fixture->config,
                   &fixture->stable,
                   &fixture->content,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) == expected_result);
    TEST_CHECK(memcmp(state, &output, sizeof(output)) == 0);
    TEST_CHECK(SafetyResultGateCandidate_AnnounceInputPending(
                   state,
                   identity,
                   &output) == expected_result);
    TEST_CHECK(memcmp(state, &output, sizeof(output)) == 0);
    TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   state,
                   &fixture->config,
                   &fixture->stable,
                   &fixture->content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) == expected_result);
    TEST_CHECK(memcmp(state, &output, sizeof(output)) == 0);
    TEST_CHECK(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   state,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   &output) == expected_result);
    TEST_CHECK(memcmp(state, &output, sizeof(output)) == 0);
    return 0U;
}

/*
 * 函数用途：用现有候选接口构造第 N 个稳定样本及其同次结果内容。
 * 调用场景：每个结果门测试用例开始时建立独立合法夹具。
 * 关键约束：任一步失败返回源码行；不打印、不阻塞、不访问硬件。
 */
static uint32_t TestSafetyResultGate_PrepareFixture(
    TestSafetyResultGateFixture *fixture)
{
    SafetyConfigSourceSnapshot source =
        SafetyTest_MakeConfigSource();
    SafetyFixedFrequencyInputProjectionContext stable_context;
    SafetyInputSnapshot input;
    SafetyStableResultCandidateResult stable_result =
        SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    uint32_t index;

    (void)memset(fixture, 0, sizeof(*fixture));
    if (SafetyConfigSnapshot_Build(&source, &fixture->config) !=
        SAFETY_CONFIG_SNAPSHOT_RESULT_OK) {
        return (uint32_t)__LINE__;
    }
    if (SafetyFixedFrequencyConfigProjection_Build(
            &fixture->config, &fixture->algorithm_config) !=
        SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_OK) {
        return (uint32_t)__LINE__;
    }
    fixture->assembly = SafetyTest_MakeInputAssembly();
    fixture->context = TestSafetyResultGate_MakeContext(
        &fixture->config,
        &fixture->assembly);
    stable_context = TestSafetyResultGate_MakeStableContext(
        &fixture->config,
        &fixture->assembly);
    if (SafetyStableResultCandidate_Init(
            &fixture->config,
            &stable_context,
            TEST_GATE_INITIAL_CLOSED_EPOCH,
            TEST_GATE_MAX_COUNTER_DELTA,
            &fixture->owner_state,
            &fixture->stable) !=
        SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT) {
        return (uint32_t)__LINE__;
    }

    for (index = 0U; index < fixture->config.stable_sample_count; index++) {
        fixture->assembly.sensor.sample_counter = 41U + index;
        if (TestSafetyResultGate_BuildInput(
                &fixture->assembly,
                &fixture->config,
                &input) != SAFETY_INPUT_SNAPSHOT_RESULT_OK) {
            return (uint32_t)__LINE__;
        }
        stable_result = TestSafetyResultGate_ConsumeStableInput(
            fixture,
            &input,
            TEST_GATE_NOW_MS);
    }
    if (stable_result !=
        SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONTENT_READY) {
        return (uint32_t)__LINE__;
    }
    if (!SafetyStableResultCandidate_ContentMatchesState(
            &fixture->config,
            &fixture->stable,
            &fixture->content)) {
        return (uint32_t)__LINE__;
    }
    return 0U;
}

/*
 * 函数用途：为指定普通关闭门代次重新建立独立稳定链和同代次结果内容。
 * 调用场景：验证关闭推进后旧对象拒绝以及新代次自配对可正常开放。
 * 关键约束：重置唯一 owner 后使用严格前进的新样本号，不复用旧稳定状态。
 */
static uint32_t TestSafetyResultGate_RebindStableContentToEpoch(
    TestSafetyResultGateFixture *fixture,
    uint32_t closed_gate_epoch)
{
    SafetyFixedFrequencyInputProjectionContext stable_context;
    SafetyInputSnapshot input;
    SafetyStableResultCandidateResult stable_result =
        SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    uint32_t index;

    if ((closed_gate_epoch == 0U) ||
        (closed_gate_epoch >
         SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_MAX_NORMAL) ||
        (fixture->assembly.sensor.sample_counter >
         (UINT32_MAX - fixture->config.stable_sample_count))) {
        return (uint32_t)__LINE__;
    }

    stable_context = TestSafetyResultGate_MakeStableContext(
        &fixture->config,
        &fixture->assembly);
    (void)memset(&fixture->owner_state, 0, sizeof(fixture->owner_state));
    (void)memset(&fixture->stable, 0, sizeof(fixture->stable));
    (void)memset(&fixture->content, 0, sizeof(fixture->content));
    if (SafetyStableResultCandidate_Init(
            &fixture->config,
            &stable_context,
            closed_gate_epoch,
            TEST_GATE_MAX_COUNTER_DELTA,
            &fixture->owner_state,
            &fixture->stable) !=
        SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT) {
        return (uint32_t)__LINE__;
    }

    for (index = 0U; index < fixture->config.stable_sample_count; index++) {
        fixture->assembly.sensor.sample_counter++;
        if (TestSafetyResultGate_BuildInput(
                &fixture->assembly,
                &fixture->config,
                &input) != SAFETY_INPUT_SNAPSHOT_RESULT_OK) {
            return (uint32_t)__LINE__;
        }
        stable_result = TestSafetyResultGate_ConsumeStableInput(
            fixture,
            &input,
            TEST_GATE_NOW_MS);
    }
    if ((stable_result !=
         SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONTENT_READY) ||
        (fixture->stable.closed_gate_epoch != closed_gate_epoch) ||
        (fixture->content.closed_gate_epoch != closed_gate_epoch) ||
        (!SafetyStableResultCandidate_ContentMatchesState(
            &fixture->config,
            &fixture->stable,
            &fixture->content))) {
        return (uint32_t)__LINE__;
    }
    return 0U;
}

/* 后置定义的夹具推进函数仅供本文件内的关闭重放向量调用。 */
static uint32_t TestSafetyResultGate_AdvanceFixture(
    TestSafetyResultGateFixture *fixture);

static uint32_t TestSafetyResultGate_MakeOpen(
    const TestSafetyResultGateFixture *fixture,
    SafetyResultGateCandidateState *state);

/*
 * 函数用途：验证普通关闭会退休已进入门控但尚未发布的同上下文样本。
 * 调用场景：分别从 INPUT_PENDING 和 UPDATING 关闭，并覆盖同址和换上下文关闭。
 * 关键约束：同上下文退休 N+1，换上下文清零水位，严格前进的 N+2 可重新开放。
 */
static uint32_t TestSafetyResultGate_CheckRetiredPendingSource(
    bool close_from_updating)
{
    TestSafetyResultGateFixture fixture;
    SafetyResultGateCandidateInputIdentity identity;
    SafetyResultGateCandidateState opened;
    SafetyResultGateCandidateState pending;
    SafetyResultGateCandidateState updating;
    SafetyResultGateCandidateState close_source;
    SafetyResultGateCandidateState closed;
    SafetyResultGateCandidateState changed_context;
    SafetyResultGateCandidateState in_place;
    SafetyResultGateCandidateState output;
    SafetyResultGateCandidateContext next_context;
    uint32_t retired_sample_counter;
    uint32_t prepare_result =
        TestSafetyResultGate_PrepareFixture(&fixture);

    TEST_CHECK(prepare_result == 0U);
    TEST_CHECK(TestSafetyResultGate_MakeOpen(&fixture, &opened) == 0U);
    TEST_CHECK(TestSafetyResultGate_AdvanceFixture(&fixture) == 0U);
    identity = TestSafetyResultGate_MakeInputIdentity(
        &fixture.context,
        &fixture.content);
    TEST_CHECK(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &identity,
                   &pending) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);

    if (close_from_updating) {
        TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                       &pending,
                       &fixture.config,
                       &fixture.stable,
                       &fixture.content,
                       TEST_GATE_NOW_MS,
                       TEST_GATE_READ_DEADLINE_MS,
                       &updating) ==
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
        close_source = updating;
    } else {
        close_source = pending;
    }

    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   &close_source,
                   &fixture.context,
                   &closed) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyResultGate_IsContextCloseTransitionFrom(
        &close_source,
        &closed));

    next_context = fixture.context;
    next_context.safety_session_epoch_id++;
    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   &close_source,
                   &next_context,
                   &changed_context) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&changed_context));
    TEST_CHECK(changed_context.gate_state ==
               (uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_CONTEXT_CLOSED);
    TEST_CHECK(changed_context.gate_epoch ==
               (close_source.gate_epoch + 1U));
    TEST_CHECK(changed_context.boot_incarnation_id ==
               next_context.boot_incarnation_id);
    TEST_CHECK(changed_context.safety_session_epoch_id ==
               next_context.safety_session_epoch_id);
    TEST_CHECK(changed_context.time_domain_id == next_context.time_domain_id);
    TEST_CHECK(changed_context.config_generation ==
               next_context.config_generation);
    TEST_CHECK(changed_context.config_crc32c == next_context.config_crc32c);
    TEST_CHECK(changed_context.last_sample_counter == 0U);
    TEST_CHECK(changed_context.last_payload_even_sequence ==
               close_source.last_payload_even_sequence);
    TEST_CHECK(TestSafetyResultGate_VisibilityIsZero(&changed_context));

    in_place = close_source;
    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   &in_place,
                   &fixture.context,
                   &in_place) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyResultGate_IsContextCloseTransitionFrom(
        &close_source,
        &in_place));
    TEST_CHECK(memcmp(&in_place, &closed, sizeof(closed)) == 0);

    retired_sample_counter = identity.sensor_sample_counter;
    TEST_CHECK(retired_sample_counter >= fixture.config.stable_sample_count);
    TEST_CHECK(retired_sample_counter < UINT32_MAX);
    TEST_CHECK(closed.last_sample_counter == retired_sample_counter);
    fixture.assembly.sensor.sample_counter =
        retired_sample_counter - fixture.config.stable_sample_count;
    TEST_CHECK(TestSafetyResultGate_RebindStableContentToEpoch(
                   &fixture,
                   closed.gate_epoch) == 0U);
    TEST_CHECK(fixture.content.source_input.sensor_sample_counter ==
               retired_sample_counter);
    TEST_CHECK(fixture.content.source_input.content_crc32c ==
               identity.source_input_content_crc32c);
    TEST_CHECK(fixture.content.source_input.content_crc32c_inverse ==
               identity.source_input_content_crc32c_inverse);
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_INPUT_IDENTITY_MISMATCH);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&closed, &output));

    TEST_CHECK(TestSafetyResultGate_AdvanceFixture(&fixture) == 0U);
    TEST_CHECK(fixture.content.source_input.sensor_sample_counter ==
               (retired_sample_counter + 1U));
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(output.last_sample_counter == (retired_sample_counter + 1U));
    TEST_CHECK(SafetyResultGateCandidate_IsReadable(
        &output,
        TEST_GATE_SECOND_SEQUENCE,
        &fixture.content,
        TEST_GATE_SECOND_SEQUENCE,
        &output,
        &fixture.context,
        TEST_GATE_NOW_MS));
    return 0U;
}

/*
 * 函数用途：通过公开候选接口构造 assembled、commit 和 read 时刻均为零的合法夹具。
 * 调用场景：验证时间零值是有效时刻，而不是未初始化哨兵。
 * 关键约束：所有来源捕获时刻同步归零，禁止把非零 assembled 内容与零提交时刻拼接。
 */
static uint32_t TestSafetyResultGate_PrepareZeroTimeFixture(
    TestSafetyResultGateFixture *fixture)
{
    SafetyFixedFrequencyInputProjectionContext stable_context;
    SafetyInputSnapshot input;
    SafetyStableResultCandidateResult stable_result =
        SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    uint32_t index;
    uint32_t prepare_result = TestSafetyResultGate_PrepareFixture(fixture);

    if (prepare_result != 0U) {
        return prepare_result;
    }
    fixture->assembly.context.assembled_at_ms = UINT64_C(0);
    fixture->assembly.sensor.data_age_ms = 0U;
    fixture->assembly.sensor.rx_sof_time_ms = UINT64_C(0);
    fixture->assembly.sensor.rx_complete_time_ms = UINT64_C(0);
    fixture->assembly.position.capture_time_ms = UINT64_C(0);
    fixture->assembly.motion.capture_time_ms = UINT64_C(0);
    fixture->context = TestSafetyResultGate_MakeContext(
        &fixture->config,
        &fixture->assembly);
    stable_context = TestSafetyResultGate_MakeStableContext(
        &fixture->config,
        &fixture->assembly);
    (void)memset(&fixture->owner_state, 0, sizeof(fixture->owner_state));
    if (SafetyStableResultCandidate_Init(
            &fixture->config,
            &stable_context,
            TEST_GATE_INITIAL_CLOSED_EPOCH,
            TEST_GATE_MAX_COUNTER_DELTA,
            &fixture->owner_state,
            &fixture->stable) !=
        SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT) {
        return (uint32_t)__LINE__;
    }

    for (index = 0U; index < fixture->config.stable_sample_count; index++) {
        fixture->assembly.sensor.sample_counter = 41U + index;
        if (TestSafetyResultGate_BuildInput(
                &fixture->assembly,
                &fixture->config,
                &input) != SAFETY_INPUT_SNAPSHOT_RESULT_OK) {
            return (uint32_t)__LINE__;
        }
        stable_result = TestSafetyResultGate_ConsumeStableInput(
            fixture,
            &input,
            UINT64_C(0));
    }
    if ((stable_result !=
         SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONTENT_READY) ||
        (!SafetyStableResultCandidate_ContentMatchesState(
            &fixture->config,
            &fixture->stable,
            &fixture->content))) {
        return (uint32_t)__LINE__;
    }
    return 0U;
}

/*
 * 函数用途：构造启用 post-stop 屏障且拥有更早输入期限的合法稳定结果夹具。
 * 调用场景：验证结果门不得把读取期限延长到稳定链 post-stop 期限之后。
 * 关键约束：屏障、停止回执和全部来源捕获时刻来自同一份复合输入链。
 */
static uint32_t TestSafetyResultGate_PreparePostStopFixture(
    TestSafetyResultGateFixture *fixture)
{
    SafetyFixedFrequencyInputProjectionContext stable_context;
    SafetyInputSnapshot input;
    SafetyStableResultCandidateResult stable_result =
        SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    uint32_t index;
    uint32_t prepare_result = TestSafetyResultGate_PrepareFixture(fixture);

    if (prepare_result != 0U) {
        return prepare_result;
    }
    fixture->assembly.context.post_stop.required = 1U;
    fixture->assembly.context.post_stop.counter_present = 1U;
    fixture->assembly.context.post_stop.barrier_sample_counter = 40U;
    fixture->assembly.context.post_stop.stop_receipt_tag = 201U;
    fixture->assembly.context.post_stop.stop_confirmed_at_ms = UINT64_C(990);
    fixture->assembly.context.post_stop.input_deadline_ms =
        TEST_GATE_POST_STOP_DEADLINE_MS;
    fixture->assembly.sensor.rx_sof_time_ms = UINT64_C(1010);
    fixture->assembly.sensor.rx_complete_time_ms = UINT64_C(1015);
    fixture->assembly.position.capture_time_ms = UINT64_C(1001);
    fixture->assembly.motion.capture_time_ms = UINT64_C(1002);
    fixture->context = TestSafetyResultGate_MakeContext(
        &fixture->config,
        &fixture->assembly);
    stable_context = TestSafetyResultGate_MakeStableContext(
        &fixture->config,
        &fixture->assembly);
    (void)memset(&fixture->owner_state, 0, sizeof(fixture->owner_state));
    if (SafetyStableResultCandidate_Init(
            &fixture->config,
            &stable_context,
            TEST_GATE_INITIAL_CLOSED_EPOCH,
            TEST_GATE_MAX_COUNTER_DELTA,
            &fixture->owner_state,
            &fixture->stable) !=
        SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT) {
        return (uint32_t)__LINE__;
    }

    for (index = 0U; index < fixture->config.stable_sample_count; index++) {
        fixture->assembly.sensor.sample_counter = 41U + index;
        if (TestSafetyResultGate_BuildInput(
                &fixture->assembly,
                &fixture->config,
                &input) != SAFETY_INPUT_SNAPSHOT_RESULT_OK) {
            return (uint32_t)__LINE__;
        }
        stable_result = TestSafetyResultGate_ConsumeStableInput(
            fixture,
            &input,
            TEST_GATE_NOW_MS);
    }
    if ((stable_result !=
         SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONTENT_READY) ||
        (!SafetyStableResultCandidate_ContentMatchesState(
            &fixture->config,
            &fixture->stable,
            &fixture->content))) {
        return (uint32_t)__LINE__;
    }
    return 0U;
}

/*
 * 函数用途：为夹具生成下一份同上下文 TRACK 稳定内容。
 * 调用场景：验证 INPUT_PENDING 到 UPDATING 再到 OPEN 的更新路径。
 * 关键约束：样本号、源 generation 和值 receipt 均严格前进。
 */
static uint32_t TestSafetyResultGate_AdvanceFixtureAtTime(
    TestSafetyResultGateFixture *fixture,
    uint64_t step_now_ms)
{
    SafetyInputSnapshot input;

    fixture->assembly.sensor.generation_before++;
    fixture->assembly.sensor.generation_after++;
    fixture->assembly.sensor.value_receipt_tag++;
    fixture->assembly.sensor.sample_counter++;
    if (TestSafetyResultGate_BuildInput(
            &fixture->assembly,
            &fixture->config,
            &input) != SAFETY_INPUT_SNAPSHOT_RESULT_OK) {
        return (uint32_t)__LINE__;
    }
    if (TestSafetyResultGate_ConsumeStableInput(
            fixture,
            &input,
            step_now_ms) !=
        SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONTENT_READY) {
        return (uint32_t)__LINE__;
    }
    if (!SafetyStableResultCandidate_ContentMatchesState(
            &fixture->config,
            &fixture->stable,
            &fixture->content)) {
        return (uint32_t)__LINE__;
    }
    return 0U;
}

/*
 * 函数用途：按默认测试时刻生成下一份同上下文 TRACK 稳定内容。
 * 调用场景：非零时刻的普通更新和拒绝向量共用。
 * 关键约束：精确时刻边界向量应直接调用 AdvanceFixtureAtTime。
 */
static uint32_t TestSafetyResultGate_AdvanceFixture(
    TestSafetyResultGateFixture *fixture)
{
    return TestSafetyResultGate_AdvanceFixtureAtTime(
        fixture,
        TEST_GATE_NOW_MS);
}

/*
 * 函数用途：建立 CONTEXT_CLOSED 状态并返回当前关闭 epoch。
 * 调用场景：开放、期限和序号用例共用的前置步骤。
 * 关键约束：状态通过候选接口生成，不手工伪造 gate 封印。
 */
static uint32_t TestSafetyResultGate_MakeClosed(
    const SafetyResultGateCandidateContext *context,
    SafetyResultGateCandidateState *state)
{
    if (SafetyResultGateCandidate_Init(state) !=
        SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK) {
        return (uint32_t)__LINE__;
    }
    if (SafetyResultGateCandidate_CloseForContext(
            state,
            context,
            state) != SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK) {
        return (uint32_t)__LINE__;
    }
    return 0U;
}

/*
 * 函数用途：从合法关闭态开放第一份稳定内容。
 * 调用场景：读取、更新、trip 和原地推进用例建立 OPEN 前置状态。
 * 关键约束：使用固定普通偶数 sequence 和半开读取期限。
 */
static uint32_t TestSafetyResultGate_MakeOpen(
    const TestSafetyResultGateFixture *fixture,
    SafetyResultGateCandidateState *state)
{
    uint32_t result =
        TestSafetyResultGate_MakeClosed(&fixture->context, state);

    if (result != 0U) {
        return result;
    }
    if (SafetyResultGateCandidate_CompareAndOpen(
            state,
            &fixture->context,
            state->gate_epoch,
            &fixture->config,
            &fixture->stable,
            &fixture->content,
            TEST_GATE_FIRST_SEQUENCE,
            TEST_GATE_NOW_MS,
            TEST_GATE_READ_DEADLINE_MS,
            state) != SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK) {
        return (uint32_t)__LINE__;
    }
    return 0U;
}

/*
 * 函数用途：验证结构大小、静态零关闭态和初始化失败输出。
 * 调用场景：全部状态机边沿之前先冻结候选 ABI 与 BSS 零态语义。
 * 关键约束：epoch 0 只能保持关闭，不能被解释为可开放能力。
 */
static uint32_t TestSafetyResultGate_InitialState(void)
{
    SafetyResultGateCandidateState state;

    TEST_CHECK(sizeof(state) == SAFETY_RESULT_GATE_CANDIDATE_STATE_SIZE);
    (void)memset(&state, 0xA5, sizeof(state));
    TEST_CHECK(SafetyResultGateCandidate_Init(&state) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyResultGate_IsZero(&state, sizeof(state)));
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&state));
    TEST_CHECK(state.gate_state ==
               (uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_ZERO_CLOSED);
    TEST_CHECK(state.gate_epoch == 0U);
    TEST_CHECK(SafetyResultGateCandidate_Init(NULL) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(!SafetyResultGateCandidate_IsValid(NULL));
    return 0U;
}

/*
 * 函数用途：验证可信上下文关闭、同上下文幂等和上下文换代。
 * 调用场景：首次开放前以及会话身份变化时执行。
 * 关键约束：同一关闭态不重复推进 epoch，新上下文必须推进并清除旧样本身份。
 */
static uint32_t TestSafetyResultGate_ContextClose(void)
{
    TestSafetyResultGateFixture fixture;
    SafetyResultGateCandidateContext next_context;
    SafetyResultGateCandidateState initial;
    SafetyResultGateCandidateState closed;
    SafetyResultGateCandidateState opened;
    SafetyResultGateCandidateState repeated;
    SafetyResultGateCandidateState changed;
    uint32_t prepare_result =
        TestSafetyResultGate_PrepareFixture(&fixture);

    TEST_CHECK(prepare_result == 0U);
    TEST_CHECK(SafetyResultGateCandidate_Init(&initial) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   &initial,
                   &fixture.context,
                   &closed) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&closed));
    TEST_CHECK(closed.schema_version ==
               SAFETY_RESULT_GATE_CANDIDATE_SCHEMA_VERSION);
    TEST_CHECK(closed.struct_size ==
               SAFETY_RESULT_GATE_CANDIDATE_STATE_SIZE);
    TEST_CHECK(closed.gate_state ==
               (uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_CONTEXT_CLOSED);
    TEST_CHECK(closed.gate_epoch == 1U);
    TEST_CHECK(closed.boot_incarnation_id ==
               fixture.context.boot_incarnation_id);
    TEST_CHECK(closed.safety_session_epoch_id ==
               fixture.context.safety_session_epoch_id);
    TEST_CHECK(closed.time_domain_id == fixture.context.time_domain_id);
    TEST_CHECK(closed.config_generation ==
               fixture.context.config_generation);
    TEST_CHECK(closed.config_crc32c == fixture.context.config_crc32c);
    TEST_CHECK(closed.last_sample_counter == 0U);
    TEST_CHECK(closed.last_payload_even_sequence == 0U);

    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   &closed,
                   &fixture.context,
                   &repeated) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(memcmp(&closed, &repeated, sizeof(closed)) == 0);

    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &opened) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);

    next_context = fixture.context;
    next_context.safety_session_epoch_id++;
    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   &opened,
                   &next_context,
                   &changed) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&changed));
    TEST_CHECK(changed.gate_epoch == (opened.gate_epoch + 1U));
    TEST_CHECK(changed.safety_session_epoch_id ==
               next_context.safety_session_epoch_id);
    TEST_CHECK(changed.last_sample_counter == 0U);
    TEST_CHECK(changed.last_payload_even_sequence ==
               opened.last_payload_even_sequence);
    TEST_CHECK(changed.last_payload_even_sequence != 0U);
    return 0U;
}

/*
 * 函数用途：验证关闭 epoch 比较后首次开放，并绑定内容、序号和读取期限。
 * 调用场景：第 N 个稳定样本已完成偶数 payload 提交后执行。
 * 关键约束：开放不推进 gate epoch，且 reader 只能接受本次绑定内容。
 */
static uint32_t TestSafetyResultGate_CompareAndOpen(void)
{
    TestSafetyResultGateFixture fixture;
    SafetyResultGateCandidateState closed;
    SafetyResultGateCandidateState opened;
    SafetyResultGateCandidateState reclosed;
    uint32_t prepare_result =
        TestSafetyResultGate_PrepareFixture(&fixture);

    TEST_CHECK(prepare_result == 0U);
    TEST_CHECK(TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed) == 0U);
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &opened) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&opened));
    TEST_CHECK(opened.gate_state ==
               (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN);
    TEST_CHECK(opened.gate_epoch == closed.gate_epoch);
    TEST_CHECK(opened.last_sample_counter ==
               fixture.content.source_input.sensor_sample_counter);
    TEST_CHECK(opened.last_payload_even_sequence ==
               TEST_GATE_FIRST_SEQUENCE);
    TEST_CHECK(opened.active_content_crc32c ==
               fixture.content.content_crc32c);
    TEST_CHECK(opened.active_content_crc32c_inverse ==
               fixture.content.content_crc32c_inverse);
    TEST_CHECK(opened.active_read_deadline_ms ==
               TEST_GATE_READ_DEADLINE_MS);
    TEST_CHECK(opened.active_committed_at_ms == TEST_GATE_NOW_MS);
    TEST_CHECK(SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        &fixture.context,
        TEST_GATE_NOW_MS));

    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   &opened,
                   &fixture.context,
                   &reclosed) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&reclosed));
    TEST_CHECK(reclosed.gate_state ==
               (uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_CONTEXT_CLOSED);
    TEST_CHECK(reclosed.gate_epoch == (opened.gate_epoch + 1U));
    TEST_CHECK(reclosed.last_sample_counter == opened.last_sample_counter);
    TEST_CHECK(reclosed.last_payload_even_sequence ==
               opened.last_payload_even_sequence);
    TEST_CHECK(reclosed.active_content_crc32c == 0U);
    TEST_CHECK(reclosed.active_read_deadline_ms == 0U);
    TEST_CHECK(reclosed.active_committed_at_ms == 0U);
    return 0U;
}

/*
 * 函数用途：验证关闭前稳定状态和内容不能跨 gate epoch 重放或交叉拼接。
 * 调用场景：OPEN 被关闭并推进代次后，重新建立下一代稳定链再尝试开放。
 * 关键约束：旧旧配对返回代次不匹配，旧新或新旧配对返回内容不匹配，新新配对通过。
 */
static uint32_t TestSafetyResultGate_ClosedEpochReplay(void)
{
    TestSafetyResultGateFixture fixture;
    SafetyStableResultCandidateState old_stable;
    SafetyResultContent old_content;
    SafetyResultGateCandidateInputIdentity identity;
    SafetyResultGateCandidateState opened;
    SafetyResultGateCandidateState reclosed;
    SafetyResultGateCandidateState pending;
    SafetyResultGateCandidateState updating;
    SafetyResultGateCandidateState output;
    SafetyResultGateCandidateState epoch_only_gate;
    SafetyResultContent epoch_only_content;
    uint32_t prepare_result =
        TestSafetyResultGate_PrepareFixture(&fixture);

    TEST_CHECK(prepare_result == 0U);
    old_stable = fixture.stable;
    old_content = fixture.content;
    TEST_CHECK(TestSafetyResultGate_MakeOpen(&fixture, &opened) == 0U);
    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   &opened,
                   &fixture.context,
                   &reclosed) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(reclosed.gate_epoch == (opened.gate_epoch + 1U));

    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &reclosed,
                   &fixture.context,
                   reclosed.gate_epoch,
                   &fixture.config,
                   &old_stable,
                   &old_content,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_EPOCH_MISMATCH);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(
        &reclosed,
        &output));

    TEST_CHECK(TestSafetyResultGate_RebindStableContentToEpoch(
                   &fixture,
                   reclosed.gate_epoch) == 0U);
    TEST_CHECK(fixture.content.content_crc32c != old_content.content_crc32c);
    TEST_CHECK(!SafetyStableResultCandidate_ContentMatchesState(
        &fixture.config,
        &fixture.stable,
        &old_content));
    TEST_CHECK(!SafetyStableResultCandidate_ContentMatchesState(
        &fixture.config,
        &old_stable,
        &fixture.content));

    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &reclosed,
                   &fixture.context,
                   reclosed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &old_content,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_STABLE_CONTENT_MISMATCH);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(
        &reclosed,
        &output));

    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &reclosed,
                   &fixture.context,
                   reclosed.gate_epoch,
                   &fixture.config,
                   &old_stable,
                   &fixture.content,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_STABLE_CONTENT_MISMATCH);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(
        &reclosed,
        &output));

    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &reclosed,
                   &fixture.context,
                   reclosed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_IsReadable(
        &output,
        TEST_GATE_SECOND_SEQUENCE,
        &fixture.content,
        TEST_GATE_SECOND_SEQUENCE,
        &output,
        &fixture.context,
        TEST_GATE_NOW_MS));

    /* 只保留内容关闭门代次错配，独立锁定 reader 的 epoch 检查。 */
    TEST_CHECK(SafetyResultContent_Build(
                   &fixture.content.source_input,
                   opened.gate_epoch,
                   &epoch_only_content) ==
               SAFETY_RESULT_CONTENT_RESULT_OK);
    epoch_only_gate = output;
    epoch_only_gate.active_content_crc32c =
        epoch_only_content.content_crc32c;
    epoch_only_gate.active_content_crc32c_inverse =
        epoch_only_content.content_crc32c_inverse;
    TestSafetyResultGate_ResealState(&epoch_only_gate);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&epoch_only_gate));
    TEST_CHECK(epoch_only_content.source_input.sensor_sample_counter ==
               epoch_only_gate.last_sample_counter);
    TEST_CHECK(epoch_only_content.closed_gate_epoch !=
               epoch_only_gate.gate_epoch);
    TEST_CHECK(!SafetyResultGateCandidate_IsReadable(
        &epoch_only_gate,
        TEST_GATE_SECOND_SEQUENCE,
        &epoch_only_content,
        TEST_GATE_SECOND_SEQUENCE,
        &epoch_only_gate,
        &fixture.context,
        TEST_GATE_NOW_MS));
    TEST_CHECK(!SafetyResultGateCandidate_IsReadable(
        &output,
        TEST_GATE_SECOND_SEQUENCE,
        &old_content,
        TEST_GATE_SECOND_SEQUENCE,
        &output,
        &fixture.context,
        TEST_GATE_NOW_MS));

    TEST_CHECK(TestSafetyResultGate_AdvanceFixture(&fixture) == 0U);
    identity = TestSafetyResultGate_MakeInputIdentity(
        &fixture.context,
        &fixture.content);
    TEST_CHECK(SafetyResultGateCandidate_AnnounceInputPending(
                   &output,
                   &identity,
                   &pending) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &old_stable,
                   &old_content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &updating) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_EPOCH_MISMATCH);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(
        &pending,
        &updating));
    TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &updating) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyResultGate_CheckRetiredPendingSource(false) == 0U);
    TEST_CHECK(TestSafetyResultGate_CheckRetiredPendingSource(true) == 0U);
    return 0U;
}

/*
 * 函数用途：验证 TRACK 新输入按 INPUT_PENDING、UPDATING、OPEN 顺序更新。
 * 调用场景：结果已开放后到达下一份稳定运行帧时执行。
 * 关键约束：中间态均不可读，更新保持同一 gate epoch 并要求新偶数 sequence。
 */
static uint32_t TestSafetyResultGate_PendingUpdate(void)
{
    TestSafetyResultGateFixture fixture;
    SafetyResultContent previous_content;
    SafetyResultGateCandidateInputIdentity identity;
    SafetyResultGateCandidateState opened;
    SafetyResultGateCandidateState pending;
    SafetyResultGateCandidateState updating;
    SafetyResultGateCandidateState updated;
    uint32_t prepare_result =
        TestSafetyResultGate_PrepareFixture(&fixture);

    TEST_CHECK(prepare_result == 0U);
    TEST_CHECK(TestSafetyResultGate_MakeOpen(&fixture, &opened) == 0U);
    previous_content = fixture.content;
    TEST_CHECK(TestSafetyResultGate_AdvanceFixture(&fixture) == 0U);
    identity = TestSafetyResultGate_MakeInputIdentity(
        &fixture.context,
        &fixture.content);

    TEST_CHECK(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &identity,
                   &pending) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&pending));
    TEST_CHECK(pending.gate_state ==
               (uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_INPUT_PENDING);
    TEST_CHECK(pending.gate_epoch == opened.gate_epoch);
    TEST_CHECK(pending.pending_source_input_content_crc32c ==
               identity.source_input_content_crc32c);
    TEST_CHECK(pending.pending_source_input_content_crc32c_inverse ==
               identity.source_input_content_crc32c_inverse);
    TEST_CHECK(pending.pending_sensor_sample_counter ==
               identity.sensor_sample_counter);
    TEST_CHECK(!SafetyResultGateCandidate_IsReadable(
        &pending,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &pending,
        &fixture.context,
        TEST_GATE_NOW_MS));

    TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &updating) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&updating));
    TEST_CHECK(updating.gate_state ==
               (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_UPDATING);
    TEST_CHECK(updating.gate_epoch == pending.gate_epoch);
    TEST_CHECK(updating.prepared_content_crc32c ==
               fixture.content.content_crc32c);
    TEST_CHECK(updating.prepared_content_crc32c_inverse ==
               fixture.content.content_crc32c_inverse);
    TEST_CHECK(updating.prepared_sensor_sample_counter ==
               identity.sensor_sample_counter);
    TEST_CHECK(updating.prepared_read_deadline_ms ==
               TEST_GATE_READ_DEADLINE_MS);
    TEST_CHECK(updating.prepared_at_ms == TEST_GATE_NOW_MS);
    TEST_CHECK(!SafetyResultGateCandidate_IsReadable(
        &updating,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &updating,
        &fixture.context,
        TEST_GATE_NOW_MS));

    TEST_CHECK(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &updating,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   &updated) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&updated));
    TEST_CHECK(updated.gate_state ==
               (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN);
    TEST_CHECK(updated.gate_epoch == opened.gate_epoch);
    TEST_CHECK(updated.last_payload_even_sequence ==
               TEST_GATE_SECOND_SEQUENCE);
    TEST_CHECK(updated.last_sample_counter ==
               identity.sensor_sample_counter);
    TEST_CHECK(updated.active_content_crc32c ==
               fixture.content.content_crc32c);
    TEST_CHECK(updated.active_content_crc32c_inverse ==
               fixture.content.content_crc32c_inverse);
    TEST_CHECK(updated.active_read_deadline_ms ==
               TEST_GATE_READ_DEADLINE_MS);
    TEST_CHECK(updated.active_committed_at_ms == TEST_GATE_NOW_MS);
    TEST_CHECK(updated.pending_source_input_content_crc32c == 0U);
    TEST_CHECK(updated.prepared_content_crc32c == 0U);
    TEST_CHECK(SafetyResultGateCandidate_IsReadable(
        &updated,
        TEST_GATE_SECOND_SEQUENCE,
        &fixture.content,
        TEST_GATE_SECOND_SEQUENCE,
        &updated,
        &fixture.context,
        TEST_GATE_NOW_MS));
    TEST_CHECK(!SafetyResultGateCandidate_IsReadable(
        &updated,
        TEST_GATE_SECOND_SEQUENCE,
        &previous_content,
        TEST_GATE_SECOND_SEQUENCE,
        &updated,
        &fixture.context,
        TEST_GATE_NOW_MS));
    return 0U;
}

/*
 * 函数用途：验证 pending 身份绑定完整复合输入，而不只绑定传感器三元组。
 * 调用场景：同一 OPEN 状态并行构造四份方式 5 投影相同的合法 TRACK 内容后交叉配对。
 * 关键约束：四个自配对成功；其余十二个有向交叉配对全部失败关闭。
 */
static uint32_t TestSafetyResultGate_FullInputPendingBinding(void)
{
    TestSafetyResultGateFixture fixture;
    TestSafetyResultGateFixture branches[4];
    SafetyResultGateCandidateInputIdentity identities[4];
    SafetyResultGateCandidateState opened;
    SafetyResultGateCandidateState pending;
    SafetyResultGateCandidateState output;
    uint32_t index;
    uint32_t other;

    TEST_CHECK(TestSafetyResultGate_PrepareFixture(&fixture) == 0U);
    TEST_CHECK(TestSafetyResultGate_MakeOpen(&fixture, &opened) == 0U);
    for (index = 0U; index < 4U; index++) {
        branches[index] = fixture;
    }
    branches[1].assembly.position.position_raw_count++;
    branches[2].assembly.position.value_receipt_tag++;
    branches[2].assembly.position.capture_time_ms--;
    branches[3].assembly.motion.fact_receipt_tag++;
    branches[3].assembly.motion.accepted_action_receipt_tag++;
    branches[3].assembly.motion.applied_action_receipt_tag++;

    for (index = 0U; index < 4U; index++) {
        TEST_CHECK(TestSafetyResultGate_AdvanceFixture(&branches[index]) ==
                   0U);
        identities[index] = TestSafetyResultGate_MakeInputIdentity(
            &branches[index].context,
            &branches[index].content);
        TEST_CHECK(SafetyResultGateCandidate_AnnounceInputPending(
                       &opened,
                       &identities[index],
                       &pending) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
        for (other = 0U; other < 4U; other++) {
            TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                           &pending,
                           &branches[other].config,
                           &branches[other].stable,
                           &branches[other].content,
                           TEST_GATE_NOW_MS,
                           TEST_GATE_READ_DEADLINE_MS,
                           &output) ==
                       ((index == other) ?
                            SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK :
                            SAFETY_RESULT_GATE_CANDIDATE_RESULT_INPUT_IDENTITY_MISMATCH));
            if (index == other) {
                TEST_CHECK(output.gate_state ==
                           (uint32_t)
                               SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_UPDATING);
            } else {
                TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(
                    &pending,
                    &output));
            }
        }
    }

    TEST_CHECK(branches[0].content.source_input.sensor_generation ==
               branches[3].content.source_input.sensor_generation);
    TEST_CHECK(branches[0].content.source_input.sensor_value_receipt_tag ==
               branches[2].content.source_input.sensor_value_receipt_tag);
    TEST_CHECK(branches[0].content.source_input.sensor_sample_counter ==
               branches[1].content.source_input.sensor_sample_counter);
    TEST_CHECK(branches[0].content.source_input.content_crc32c !=
               branches[1].content.source_input.content_crc32c);
    TEST_CHECK(branches[0].content.source_input.content_crc32c !=
               branches[2].content.source_input.content_crc32c);
    TEST_CHECK(branches[0].content.source_input.content_crc32c !=
               branches[3].content.source_input.content_crc32c);
    return 0U;
}

/*
 * 函数用途：验证 reader 的 gate/sequence 双观测、内容身份和半开期限。
 * 调用场景：OPEN 正向向量后注入每一种读侧不一致。
 * 关键约束：任一观测变化、内容损坏、身份变化或期限等值均不可读。
 */
static uint32_t TestSafetyResultGate_ReaderDoubleObservation(void)
{
    TestSafetyResultGateFixture fixture;
    TestSafetyResultGateFixture zero_time_fixture;
    SafetyInputAssembly changed_assembly;
    SafetyInputSnapshot changed_input;
    SafetyResultGateCandidateContext changed_context;
    SafetyResultGateCandidateInputIdentity zero_identity;
    SafetyResultGateCandidateState opened;
    SafetyResultGateCandidateState changed_gate;
    SafetyResultGateCandidateState zero_closed;
    SafetyResultGateCandidateState zero_opened;
    SafetyResultGateCandidateState zero_pending;
    SafetyResultGateCandidateState zero_updating;
    SafetyResultGateCandidateState zero_updated;
    SafetyResultContent changed_content;
    uint32_t prepare_result =
        TestSafetyResultGate_PrepareFixture(&fixture);

    TEST_CHECK(prepare_result == 0U);
    TEST_CHECK(TestSafetyResultGate_MakeOpen(&fixture, &opened) == 0U);
    TEST_CHECK(SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        &fixture.context,
        TEST_GATE_READ_DEADLINE_MS - UINT64_C(1)));
    TEST_CHECK(SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        &fixture.context,
        TEST_GATE_NOW_MS));
    changed_gate = opened;
    changed_gate.active_committed_at_ms = UINT64_C(0);
    TestSafetyResultGate_ResealState(&changed_gate);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&changed_gate));
    TEST_CHECK(!SafetyResultGateCandidate_IsReadable(
        &changed_gate,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &changed_gate,
        &fixture.context,
        TEST_GATE_NOW_MS));

    TEST_CHECK(TestSafetyResultGate_PrepareZeroTimeFixture(
                   &zero_time_fixture) == 0U);
    TEST_CHECK(TestSafetyResultGate_MakeClosed(
                   &zero_time_fixture.context,
                   &zero_closed) == 0U);
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &zero_closed,
                   &zero_time_fixture.context,
                   zero_closed.gate_epoch,
                   &zero_time_fixture.config,
                   &zero_time_fixture.stable,
                   &zero_time_fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   UINT64_C(0),
                   UINT64_C(1),
                   &zero_opened) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(zero_opened.active_committed_at_ms == UINT64_C(0));
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&zero_opened));
    TEST_CHECK(SafetyResultGateCandidate_IsReadable(
        &zero_opened,
        TEST_GATE_FIRST_SEQUENCE,
        &zero_time_fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &zero_opened,
        &zero_time_fixture.context,
        UINT64_C(0)));
    TEST_CHECK(TestSafetyResultGate_AdvanceFixtureAtTime(
                   &zero_time_fixture,
                   UINT64_C(0)) == 0U);
    zero_identity = TestSafetyResultGate_MakeInputIdentity(
        &zero_time_fixture.context,
        &zero_time_fixture.content);
    TEST_CHECK(SafetyResultGateCandidate_AnnounceInputPending(
                   &zero_opened,
                   &zero_identity,
                   &zero_pending) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &zero_pending,
                   &zero_time_fixture.config,
                   &zero_time_fixture.stable,
                   &zero_time_fixture.content,
                   UINT64_C(0),
                   UINT64_C(1),
                   &zero_updating) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(zero_updating.prepared_at_ms == UINT64_C(0));
    TEST_CHECK(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &zero_updating,
                   TEST_GATE_SECOND_SEQUENCE,
                   UINT64_C(0),
                   &zero_updated) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(zero_updated.active_committed_at_ms == UINT64_C(0));
    TEST_CHECK(SafetyResultGateCandidate_IsReadable(
        &zero_updated,
        TEST_GATE_SECOND_SEQUENCE,
        &zero_time_fixture.content,
        TEST_GATE_SECOND_SEQUENCE,
        &zero_updated,
        &zero_time_fixture.context,
        UINT64_C(0)));
    TEST_CHECK(!SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        &fixture.context,
        TEST_GATE_NOW_MS - UINT64_C(1)));
    TEST_CHECK(!SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        &fixture.context,
        fixture.content.source_input.assembled_at_ms - UINT64_C(1)));
    TEST_CHECK(!SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        &fixture.context,
        TEST_GATE_READ_DEADLINE_MS));
    TEST_CHECK(!SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE + 1U,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE + 1U,
        &opened,
        &fixture.context,
        TEST_GATE_NOW_MS));
    TEST_CHECK(!SafetyResultGateCandidate_IsReadable(
        &opened,
        0U,
        &fixture.content,
        0U,
        &opened,
        &fixture.context,
        TEST_GATE_NOW_MS));
    TEST_CHECK(!SafetyResultGateCandidate_IsReadable(
        &opened,
        SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_TERMINAL_EVEN,
        &fixture.content,
        SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_TERMINAL_EVEN,
        &opened,
        &fixture.context,
        TEST_GATE_NOW_MS));
    TEST_CHECK(!SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_SECOND_SEQUENCE,
        &fixture.content,
        TEST_GATE_SECOND_SEQUENCE,
        &opened,
        &fixture.context,
        TEST_GATE_NOW_MS));
    TEST_CHECK(!SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_SECOND_SEQUENCE,
        &opened,
        &fixture.context,
        TEST_GATE_NOW_MS));

    changed_context = fixture.context;
    changed_context.boot_incarnation_id++;
    TEST_CHECK(!SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        &changed_context,
        TEST_GATE_NOW_MS));
    changed_context = fixture.context;
    changed_context.time_domain_id = 0U;
    TEST_CHECK(!SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        &changed_context,
        TEST_GATE_NOW_MS));

    changed_content = fixture.content;
    changed_content.content_crc32c ^= 1UL;
    TEST_CHECK(!SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &changed_content,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        &fixture.context,
        TEST_GATE_NOW_MS));

    changed_gate = opened;
    changed_gate.last_sample_counter++;
    TestSafetyResultGate_ResealState(&changed_gate);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&changed_gate));
    TEST_CHECK(!SafetyResultGateCandidate_IsReadable(
        &changed_gate,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &changed_gate,
        &fixture.context,
        TEST_GATE_NOW_MS));

    changed_assembly = fixture.assembly;
    changed_assembly.context.safety_session_epoch_id++;
    changed_assembly.sensor.capture_epoch_id =
        changed_assembly.context.safety_session_epoch_id;
    changed_assembly.position.capture_epoch_id =
        changed_assembly.context.safety_session_epoch_id;
    changed_assembly.motion.capture_epoch_id =
        changed_assembly.context.safety_session_epoch_id;
    TEST_CHECK(TestSafetyResultGate_BuildInput(
                   &changed_assembly,
                   &fixture.config,
                   &changed_input) == SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyResultContent_Build(
                   &changed_input,
                   opened.gate_epoch,
                   &changed_content) ==
               SAFETY_RESULT_CONTENT_RESULT_OK);
    changed_gate = opened;
    changed_gate.active_content_crc32c = changed_content.content_crc32c;
    changed_gate.active_content_crc32c_inverse =
        changed_content.content_crc32c_inverse;
    TestSafetyResultGate_ResealState(&changed_gate);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&changed_gate));
    TEST_CHECK(!SafetyResultGateCandidate_IsReadable(
        &changed_gate,
        TEST_GATE_FIRST_SEQUENCE,
        &changed_content,
        TEST_GATE_FIRST_SEQUENCE,
        &changed_gate,
        &fixture.context,
        TEST_GATE_NOW_MS));

    changed_gate = opened;
    changed_gate.state_crc32c ^= 1UL;
    TEST_CHECK(!SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &changed_gate,
        &fixture.context,
        TEST_GATE_NOW_MS));
    TEST_CHECK(!SafetyResultGateCandidate_IsReadable(
        &changed_gate,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        &fixture.context,
        TEST_GATE_NOW_MS));

    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   &opened,
                   &fixture.context,
                   &changed_gate) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&changed_gate));
    TEST_CHECK(!SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &changed_gate,
        &fixture.context,
        TEST_GATE_NOW_MS));

    TEST_CHECK(!SafetyResultGateCandidate_IsReadable(
        NULL,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        &fixture.context,
        TEST_GATE_NOW_MS));
    TEST_CHECK(!SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        NULL,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        &fixture.context,
        TEST_GATE_NOW_MS));
    TEST_CHECK(!SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        NULL,
        &fixture.context,
        TEST_GATE_NOW_MS));
    TEST_CHECK(!SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        NULL,
        TEST_GATE_NOW_MS));
    return 0U;
}

/*
 * 函数用途：验证零态和各活动状态的随机字段损坏均被完整性检查拒绝。
 * 调用场景：状态机正向路径通过后执行单字段故障注入。
 * 关键约束：每次变异都从新鲜合法状态开始，不让前一故障污染后一向量。
 */
static uint32_t TestSafetyResultGate_StateCorruption(void)
{
    TestSafetyResultGateFixture fixture;
    SafetyResultGateCandidateInputIdentity identity;
    SafetyResultGateCandidateState initial;
    SafetyResultGateCandidateState opened;
    SafetyResultGateCandidateState pending;
    SafetyResultGateCandidateState updating;
    SafetyResultGateCandidateState tampered;
    uint32_t prepare_result =
        TestSafetyResultGate_PrepareFixture(&fixture);

    TEST_CHECK(prepare_result == 0U);
    TEST_CHECK(SafetyResultGateCandidate_Init(&initial) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    tampered = initial;
    tampered.gate_epoch = 1U;
    TEST_CHECK(!SafetyResultGateCandidate_IsValid(&tampered));

    TEST_CHECK(TestSafetyResultGate_MakeOpen(&fixture, &opened) == 0U);
    tampered = opened;
    tampered.schema_version++;
    TEST_CHECK(!SafetyResultGateCandidate_IsValid(&tampered));
    tampered = opened;
    tampered.struct_size--;
    TEST_CHECK(!SafetyResultGateCandidate_IsValid(&tampered));
    tampered = opened;
    tampered.state_crc32c_inverse ^= 1UL;
    TEST_CHECK(!SafetyResultGateCandidate_IsValid(&tampered));
    tampered = opened;
    tampered.gate_state = UINT32_MAX;
    TEST_CHECK(!SafetyResultGateCandidate_IsValid(&tampered));
    tampered = opened;
    tampered.gate_epoch = 0U;
    TEST_CHECK(!SafetyResultGateCandidate_IsValid(&tampered));
    tampered = opened;
    tampered.boot_incarnation_id++;
    TEST_CHECK(!SafetyResultGateCandidate_IsValid(&tampered));
    tampered = opened;
    tampered.last_payload_even_sequence++;
    TEST_CHECK(!SafetyResultGateCandidate_IsValid(&tampered));
    tampered = opened;
    tampered.active_content_crc32c ^= 1UL;
    TEST_CHECK(!SafetyResultGateCandidate_IsValid(&tampered));
    tampered = opened;
    tampered.active_read_deadline_ms++;
    TEST_CHECK(!SafetyResultGateCandidate_IsValid(&tampered));
    tampered = opened;
    tampered.active_read_deadline_ms = UINT64_MAX;
    TestSafetyResultGate_ResealState(&tampered);
    TEST_CHECK(!SafetyResultGateCandidate_IsValid(&tampered));
    tampered = opened;
    tampered.active_committed_at_ms++;
    TEST_CHECK(!SafetyResultGateCandidate_IsValid(&tampered));
    tampered = opened;
    tampered.reserved_zero = 1U;
    TEST_CHECK(!SafetyResultGateCandidate_IsValid(&tampered));

    TEST_CHECK(TestSafetyResultGate_AdvanceFixture(&fixture) == 0U);
    identity = TestSafetyResultGate_MakeInputIdentity(
        &fixture.context,
        &fixture.content);
    TEST_CHECK(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &identity,
                   &pending) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    tampered = pending;
    tampered.pending_source_input_content_crc32c++;
    TEST_CHECK(!SafetyResultGateCandidate_IsValid(&tampered));

    TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &updating) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    tampered = updating;
    tampered.prepared_content_crc32c ^= 1UL;
    TEST_CHECK(!SafetyResultGateCandidate_IsValid(&tampered));
    tampered = updating;
    tampered.prepared_read_deadline_ms++;
    TEST_CHECK(!SafetyResultGateCandidate_IsValid(&tampered));
    tampered = updating;
    tampered.prepared_read_deadline_ms = UINT64_MAX;
    TestSafetyResultGate_ResealState(&tampered);
    TEST_CHECK(!SafetyResultGateCandidate_IsValid(&tampered));
    tampered = updating;
    tampered.prepared_at_ms++;
    TEST_CHECK(!SafetyResultGateCandidate_IsValid(&tampered));
    tampered = updating;
    tampered.prepared_at_ms =
        tampered.active_committed_at_ms - UINT64_C(1);
    TestSafetyResultGate_ResealState(&tampered);
    TEST_CHECK(!SafetyResultGateCandidate_IsValid(&tampered));
    return 0U;
}

/*
 * 函数用途：验证全部允许的状态变更接口支持 current_state 与 next_state 原地重叠。
 * 调用场景：模拟调用方只保留一份候选状态对象的最小实现。
 * 关键约束：每一步完成后立即复核封印和预期状态，禁止依赖已覆盖输入。
 */
static uint32_t TestSafetyResultGate_InPlaceTransitions(void)
{
    TestSafetyResultGateFixture fixture;
    SafetyResultGateCandidateInputIdentity identity;
    SafetyResultGateCandidateState state;
    SafetyResultGateCandidateState before_trip;
    uint32_t prepare_result =
        TestSafetyResultGate_PrepareFixture(&fixture);

    TEST_CHECK(prepare_result == 0U);
    TEST_CHECK(SafetyResultGateCandidate_Init(&state) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   &state,
                   &fixture.context,
                   &state) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &state,
                   &fixture.context,
                   state.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &state) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(state.gate_state ==
               (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN);

    TEST_CHECK(TestSafetyResultGate_AdvanceFixture(&fixture) == 0U);
    identity = TestSafetyResultGate_MakeInputIdentity(
        &fixture.context,
        &fixture.content);
    TEST_CHECK(SafetyResultGateCandidate_AnnounceInputPending(
                   &state,
                   &identity,
                   &state) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(state.gate_state ==
               (uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_INPUT_PENDING);
    TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &state,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &state) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(state.gate_state ==
               (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_UPDATING);
    TEST_CHECK(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &state,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   &state) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(state.gate_state ==
               (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&state));
    TEST_CHECK(SafetyResultGateCandidate_IsReadable(
        &state,
        TEST_GATE_SECOND_SEQUENCE,
        &fixture.content,
        TEST_GATE_SECOND_SEQUENCE,
        &state,
        &fixture.context,
        TEST_GATE_NOW_MS));
    before_trip = state;
    TEST_CHECK(SafetyResultGateCandidate_CloseFromTrip(&state, &state) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(
        &before_trip,
        &state));
    return 0U;
}

/*
 * 函数用途：验证所有状态变更接口的空参数和损坏 current 输出策略。
 * 调用场景：正向状态边沿通过后统一检查失败清理合同。
 * 关键约束：有输出对象时不得保留调用前的 0xA5 填充值或可读状态。
 */
static uint32_t TestSafetyResultGate_InvalidArgumentsAndOutput(void)
{
    TestSafetyResultGateFixture fixture;
    SafetyResultGateCandidateInputIdentity identity;
    SafetyResultGateCandidateState initial;
    SafetyResultGateCandidateState closed;
    SafetyResultGateCandidateState opened;
    SafetyResultGateCandidateState pending;
    SafetyResultGateCandidateState output;
    SafetyResultGateCandidateState damaged;
    uint32_t prepare_result =
        TestSafetyResultGate_PrepareFixture(&fixture);

    TEST_CHECK(prepare_result == 0U);
    TEST_CHECK(SafetyResultGateCandidate_Init(&initial) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed) == 0U);
    TEST_CHECK(TestSafetyResultGate_MakeOpen(&fixture, &opened) == 0U);
    identity = TestSafetyResultGate_MakeInputIdentity(
        &fixture.context,
        &fixture.content);

    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   NULL,
                   &fixture.context,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyResultGate_IsZero(&output, sizeof(output)));
    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   &initial,
                   &fixture.context,
                   NULL) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   &initial,
                   NULL,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&initial, &output));

    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyResultGateCandidate_CloseFromTrip(NULL, &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyResultGate_IsZero(&output, sizeof(output)));
    TEST_CHECK(SafetyResultGateCandidate_CloseFromTrip(&opened, NULL) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT);

    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   NULL,
                   &fixture.context,
                   1U,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyResultGate_IsZero(&output, sizeof(output)));
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &initial,
                   &fixture.context,
                   0U,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   NULL) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT);

    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   NULL,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&closed, &output));
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   NULL,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&closed, &output));
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   NULL,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&closed, &output));

    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyResultGateCandidate_AnnounceInputPending(
                   NULL,
                   &identity,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyResultGate_IsZero(&output, sizeof(output)));
    TEST_CHECK(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &identity,
                   NULL) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   NULL,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&opened, &output));

    TEST_CHECK(TestSafetyResultGate_AdvanceFixture(&fixture) == 0U);
    identity = TestSafetyResultGate_MakeInputIdentity(
        &fixture.context,
        &fixture.content);
    TEST_CHECK(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &identity,
                   &pending) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);

    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   NULL,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyResultGate_IsZero(&output, sizeof(output)));
    TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &opened,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   NULL) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   NULL,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&pending, &output));
    TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   NULL,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&pending, &output));
    TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &fixture.stable,
                   NULL,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&pending, &output));

    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   NULL,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyResultGate_IsZero(&output, sizeof(output)));
    TEST_CHECK(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &opened,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   NULL) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT);

    damaged = opened;
    damaged.state_crc32c ^= 1UL;
    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyResultGateCandidate_AnnounceInputPending(
                   &damaged,
                   &identity,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_STATE_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTerminalClosed(&output));
    TEST_CHECK(output.gate_state ==
               (uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TERMINAL_CLOSED);
    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   &damaged,
                   &fixture.context,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_STATE_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTerminalClosed(&output));
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &damaged,
                   &fixture.context,
                   damaged.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_STATE_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTerminalClosed(&output));
    TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &damaged,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_STATE_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTerminalClosed(&output));
    TEST_CHECK(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &damaged,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_STATE_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTerminalClosed(&output));
    return 0U;
}

/*
 * 函数用途：验证异步 trip 单调关闭、不可重开和 epoch 耗尽终止态。
 * 调用场景：OPEN、中间故障和计数终止区故障注入时执行。
 * 关键约束：TRIP 与 TERMINAL 均清除全部可见字段且后续调用不得解除。
 */
static uint32_t TestSafetyResultGate_TripAndTerminal(void)
{
    TestSafetyResultGateFixture fixture;
    SafetyResultGateCandidateInputIdentity identity;
    SafetyResultGateCandidateState initial;
    SafetyResultGateCandidateState opened;
    SafetyResultGateCandidateState pending;
    SafetyResultGateCandidateState updating;
    SafetyResultGateCandidateState trip;
    SafetyResultGateCandidateState repeated;
    SafetyResultGateCandidateState damaged;
    SafetyResultGateCandidateState terminal;
    SafetyResultGateCandidateState exhausted;
    uint32_t prepare_result =
        TestSafetyResultGate_PrepareFixture(&fixture);

    TEST_CHECK(prepare_result == 0U);
    TEST_CHECK(TestSafetyResultGate_MakeOpen(&fixture, &opened) == 0U);
    TEST_CHECK(SafetyResultGateCandidate_CloseFromTrip(&opened, &trip) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&opened, &trip));
    TEST_CHECK(trip.gate_state ==
               (uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TRIP_CLOSED);
    TEST_CHECK(trip.gate_epoch == (opened.gate_epoch + 1U));
    TEST_CHECK(trip.last_payload_even_sequence ==
               opened.last_payload_even_sequence);
    TEST_CHECK(trip.last_sample_counter == opened.last_sample_counter);

    TEST_CHECK(SafetyResultGateCandidate_Init(&initial) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_CloseFromTrip(&initial, &repeated) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(
        &initial,
        &repeated));
    TEST_CHECK(repeated.gate_epoch == 1U);
    TEST_CHECK(repeated.boot_incarnation_id == UINT64_C(0));

    TEST_CHECK(TestSafetyResultGate_AdvanceFixture(&fixture) == 0U);
    identity = TestSafetyResultGate_MakeInputIdentity(
        &fixture.context,
        &fixture.content);
    TEST_CHECK(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &identity,
                   &pending) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   &pending,
                   &fixture.context,
                   &repeated) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyResultGate_IsContextCloseTransitionFrom(
        &pending,
        &repeated));
    TEST_CHECK(SafetyResultGateCandidate_CloseFromTrip(
                   &pending,
                   &repeated) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(
        &pending,
        &repeated));
    TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &updating) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   &updating,
                   &fixture.context,
                   &repeated) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyResultGate_IsContextCloseTransitionFrom(
        &updating,
        &repeated));
    TEST_CHECK(SafetyResultGateCandidate_CloseFromTrip(
                   &updating,
                   &repeated) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(
        &updating,
        &repeated));

    TEST_CHECK(TestSafetyResultGate_CheckAbsorbingState(
                   &trip,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &fixture,
                   &identity) == 0U);

    exhausted = opened;
    exhausted.gate_epoch =
        SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_MAX_NORMAL - 1U;
    TestSafetyResultGate_ResealState(&exhausted);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&exhausted));
    TEST_CHECK(SafetyResultGateCandidate_CloseFromTrip(
                   &exhausted,
                   &repeated) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(
        &exhausted,
        &repeated));
    TEST_CHECK(repeated.gate_epoch ==
               SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_MAX_NORMAL);
    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   &exhausted,
                   &fixture.context,
                   &terminal) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyResultGate_IsContextCloseTransitionFrom(
        &exhausted,
        &terminal));
    TEST_CHECK(terminal.gate_epoch ==
               SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_MAX_NORMAL);

    TEST_CHECK(SafetyResultGateCandidate_CloseFromTrip(&trip, &repeated) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED);
    TEST_CHECK(memcmp(&trip, &repeated, sizeof(trip)) == 0);
    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   &trip,
                   &fixture.context,
                   &repeated) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED);
    TEST_CHECK(memcmp(&trip, &repeated, sizeof(trip)) == 0);

    damaged = opened;
    damaged.state_crc32c_inverse ^= 1UL;
    TEST_CHECK(SafetyResultGateCandidate_CloseFromTrip(
                   &damaged,
                   &terminal) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_STATE_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTerminalClosed(&terminal));
    TEST_CHECK(terminal.gate_state ==
               (uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TERMINAL_CLOSED);
    TEST_CHECK(terminal.gate_epoch ==
               SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_TERMINAL);

    exhausted = opened;
    exhausted.gate_epoch =
        SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_MAX_NORMAL;
    TestSafetyResultGate_ResealState(&exhausted);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&exhausted));
    TEST_CHECK(SafetyResultGateCandidate_CloseFromTrip(
                   &exhausted,
                   &terminal) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED);
    TEST_CHECK(terminal.gate_state ==
               (uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TERMINAL_CLOSED);
    TEST_CHECK(terminal.gate_epoch ==
               SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_TERMINAL);
    TEST_CHECK(TestSafetyResultGate_IsTerminalClosed(&terminal));

    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   &exhausted,
                   &fixture.context,
                   &repeated) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED);
    TEST_CHECK(TestSafetyResultGate_IsTerminalClosed(&repeated));
    TEST_CHECK(repeated.gate_epoch ==
               SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_TERMINAL);

    TEST_CHECK(SafetyResultGateCandidate_CloseFromTrip(
                   &terminal,
                   &repeated) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED);
    TEST_CHECK(memcmp(&terminal, &repeated, sizeof(terminal)) == 0);
    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   &terminal,
                   &fixture.context,
                   &repeated) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED);
    TEST_CHECK(memcmp(&terminal, &repeated, sizeof(terminal)) == 0);
    TEST_CHECK(TestSafetyResultGate_CheckAbsorbingState(
                   &terminal,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED,
                   &fixture,
                   &identity) == 0U);
    return 0U;
}

/*
 * 函数用途：验证首次开放对状态、epoch、上下文、配置和稳定内容配对的拒绝。
 * 调用场景：每个向量从新鲜 CONTEXT_CLOSED 开始，避免前一 trip 污染结果。
 * 关键约束：每次语义拒绝必须返回对应原因并输出规范化 TRIP_CLOSED。
 */
static uint32_t TestSafetyResultGate_OpenRejections(void)
{
    TestSafetyResultGateFixture fixture;
    SafetyResultGateCandidateContext changed_context;
    SafetyResultGateCandidateState initial;
    SafetyResultGateCandidateState closed;
    SafetyResultGateCandidateState output;
    SafetyConfigSourceSnapshot changed_source;
    SafetyConfigSnapshot changed_config;
    SafetyStableResultCandidateState changed_stable;
    uint32_t prepare_result =
        TestSafetyResultGate_PrepareFixture(&fixture);

    TEST_CHECK(prepare_result == 0U);
    TEST_CHECK(SafetyResultGateCandidate_Init(&initial) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &initial,
                   &fixture.context,
                   0U,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRANSITION_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&initial, &output));

    TEST_CHECK(TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed) == 0U);
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch + 1U,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_EPOCH_MISMATCH);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&closed, &output));

    changed_context = fixture.context;
    changed_context.safety_session_epoch_id++;
    TEST_CHECK(TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed) == 0U);
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &changed_context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_CONTEXT_MISMATCH);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&closed, &output));

    changed_context = fixture.context;
    changed_context.time_domain_id = 0U;
    TEST_CHECK(TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed) == 0U);
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &changed_context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_CONTEXT_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&closed, &output));

    changed_config = fixture.config;
    changed_config.config_crc32c ^= 1UL;
    TEST_CHECK(TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed) == 0U);
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &changed_config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_CONFIG_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&closed, &output));

    changed_source = SafetyTest_MakeConfigSource();
    changed_source.oil_level_frequency_hz++;
    SafetyTest_SealConfigSource(&changed_source);
    TEST_CHECK(SafetyConfigSnapshot_Build(
                   &changed_source,
                   &changed_config) == SAFETY_CONFIG_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyConfigSnapshot_IsValid(&changed_config));
    TEST_CHECK(changed_config.source_param_generation ==
               fixture.context.config_generation);
    TEST_CHECK(changed_config.config_crc32c != fixture.context.config_crc32c);
    TEST_CHECK(TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed) == 0U);
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &changed_config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_CONFIG_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&closed, &output));

    changed_stable = fixture.stable;
    changed_stable.selected_result_content_crc32c ^= 1UL;
    TEST_CHECK(TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed) == 0U);
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &changed_stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_STABLE_CONTENT_MISMATCH);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&closed, &output));

    TEST_CHECK(TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed) == 0U);
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   NULL,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&closed, &output));

    TEST_CHECK(TestSafetyResultGate_MakeOpen(&fixture, &output) == 0U);
    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   &output,
                   &fixture.context,
                   &closed) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_EPOCH_MISMATCH);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&closed, &output));
    TEST_CHECK(TestSafetyResultGate_AdvanceFixture(&fixture) == 0U);
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_EPOCH_MISMATCH);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&closed, &output));
    return 0U;
}

/*
 * 函数用途：验证首次开放和更新提交的普通偶数 sequence 与半开期限边界。
 * 调用场景：覆盖零、奇数、终止保留值、非递增值及期限等值。
 * 关键约束：最后普通 sequence 可发布，终止偶数值永不发布。
 */
static uint32_t TestSafetyResultGate_SequenceAndDeadline(void)
{
    TestSafetyResultGateFixture fixture;
    TestSafetyResultGateFixture post_stop_fixture;
    SafetyResultGateCandidateInputIdentity identity;
    SafetyResultGateCandidateState closed;
    SafetyResultGateCandidateState opened;
    SafetyResultGateCandidateState pending;
    SafetyResultGateCandidateState post_stop_closed;
    SafetyResultGateCandidateState updating;
    SafetyResultGateCandidateState output;
    uint32_t prepare_result =
        TestSafetyResultGate_PrepareFixture(&fixture);

    TEST_CHECK(prepare_result == 0U);
    TEST_CHECK(TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed) == 0U);
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   0U,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_SEQUENCE_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&closed, &output));

    TEST_CHECK(TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed) == 0U);
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   3U,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_SEQUENCE_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&closed, &output));

    TEST_CHECK(TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed) == 0U);
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_TERMINAL_EVEN,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_SEQUENCE_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&closed, &output));

    TEST_CHECK(TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed) == 0U);
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   fixture.content.source_input.assembled_at_ms - UINT64_C(1),
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_DEADLINE_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&closed, &output));

    TEST_CHECK(TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed) == 0U);
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_READ_DEADLINE_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_DEADLINE_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&closed, &output));

    TEST_CHECK(TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed) == 0U);
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_STABLE_DEADLINE_MS + UINT64_C(1),
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_DEADLINE_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&closed, &output));

    TEST_CHECK(TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed) == 0U);
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_STABLE_DEADLINE_MS,
                   &output) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(output.active_read_deadline_ms ==
               TEST_GATE_STABLE_DEADLINE_MS);

    TEST_CHECK(TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed) == 0U);
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_MAX_NORMAL,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &opened) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(opened.last_payload_even_sequence ==
               SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_MAX_NORMAL);
    TEST_CHECK(SafetyResultGateCandidate_IsReadable(
        &opened,
        SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_MAX_NORMAL,
        &fixture.content,
        SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_MAX_NORMAL,
        &opened,
        &fixture.context,
        TEST_GATE_NOW_MS));
    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   &opened,
                   &fixture.context,
                   &closed) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);

    TEST_CHECK(TestSafetyResultGate_AdvanceFixture(&fixture) == 0U);
    identity = TestSafetyResultGate_MakeInputIdentity(
        &fixture.context,
        &fixture.content);
    TEST_CHECK(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &identity,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED);
    TEST_CHECK(TestSafetyResultGate_IsTerminalClosed(&output));
    TEST_CHECK(TestSafetyResultGate_RebindStableContentToEpoch(
                   &fixture,
                   closed.gate_epoch) == 0U);
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &pending) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED);
    TEST_CHECK(TestSafetyResultGate_IsTerminalClosed(&pending));
    TEST_CHECK(SafetyResultGateCandidate_CloseFromTrip(&output, &updating) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED);
    TEST_CHECK(memcmp(&output, &updating, sizeof(output)) == 0);

    TEST_CHECK(TestSafetyResultGate_PrepareFixture(&fixture) == 0U);
    TEST_CHECK(TestSafetyResultGate_MakeOpen(&fixture, &opened) == 0U);
    TEST_CHECK(TestSafetyResultGate_AdvanceFixture(&fixture) == 0U);
    identity = TestSafetyResultGate_MakeInputIdentity(
        &fixture.context,
        &fixture.content);
    TEST_CHECK(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &identity,
                   &pending) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &updating) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &updating,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS - UINT64_C(1),
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_DEADLINE_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(
        &updating,
        &output));
    TEST_CHECK(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &updating,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   &opened) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(opened.active_committed_at_ms == TEST_GATE_NOW_MS);
    TEST_CHECK(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &updating,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_READ_DEADLINE_MS - UINT64_C(1),
                   &opened) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(opened.active_committed_at_ms ==
               (TEST_GATE_READ_DEADLINE_MS - UINT64_C(1)));
    TEST_CHECK(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &updating,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_DEADLINE_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(
        &updating,
        &output));

    TEST_CHECK(TestSafetyResultGate_PrepareFixture(&fixture) == 0U);
    TEST_CHECK(TestSafetyResultGate_MakeOpen(&fixture, &opened) == 0U);
    TEST_CHECK(TestSafetyResultGate_AdvanceFixture(&fixture) == 0U);
    identity = TestSafetyResultGate_MakeInputIdentity(
        &fixture.context,
        &fixture.content);
    TEST_CHECK(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &identity,
                   &pending) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &updating) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &updating,
                   SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_MAX_NORMAL,
                   TEST_GATE_NOW_MS,
                   &opened) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(opened.last_payload_even_sequence ==
               SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_MAX_NORMAL);
    TEST_CHECK(TestSafetyResultGate_AdvanceFixture(&fixture) == 0U);
    identity = TestSafetyResultGate_MakeInputIdentity(
        &fixture.context,
        &fixture.content);
    TEST_CHECK(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &identity,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED);
    TEST_CHECK(TestSafetyResultGate_IsTerminalClosed(&output));

    pending.last_payload_even_sequence =
        SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_MAX_NORMAL;
    TestSafetyResultGate_ResealState(&pending);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&pending));
    TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED);
    TEST_CHECK(TestSafetyResultGate_IsTerminalClosed(&output));

    updating.last_payload_even_sequence =
        SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_MAX_NORMAL;
    TestSafetyResultGate_ResealState(&updating);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&updating));
    TEST_CHECK(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &updating,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED);
    TEST_CHECK(TestSafetyResultGate_IsTerminalClosed(&output));

    TEST_CHECK(TestSafetyResultGate_PreparePostStopFixture(
                   &post_stop_fixture) == 0U);
    TEST_CHECK(TestSafetyResultGate_MakeClosed(
                   &post_stop_fixture.context,
                   &post_stop_closed) == 0U);
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &post_stop_closed,
                   &post_stop_fixture.context,
                   post_stop_closed.gate_epoch,
                   &post_stop_fixture.config,
                   &post_stop_fixture.stable,
                   &post_stop_fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_POST_STOP_DEADLINE_MS + UINT64_C(1),
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_DEADLINE_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(
        &post_stop_closed,
        &output));
    TEST_CHECK(SafetyResultGateCandidate_CompareAndOpen(
                   &post_stop_closed,
                   &post_stop_fixture.context,
                   post_stop_closed.gate_epoch,
                   &post_stop_fixture.config,
                   &post_stop_fixture.stable,
                   &post_stop_fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_POST_STOP_DEADLINE_MS,
                   &opened) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &post_stop_fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        &post_stop_fixture.context,
        TEST_GATE_POST_STOP_DEADLINE_MS - UINT64_C(1)));
    TEST_CHECK(!SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &post_stop_fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        &post_stop_fixture.context,
        TEST_GATE_POST_STOP_DEADLINE_MS));
    TEST_CHECK(TestSafetyResultGate_AdvanceFixture(
                   &post_stop_fixture) == 0U);
    identity = TestSafetyResultGate_MakeInputIdentity(
        &post_stop_fixture.context,
        &post_stop_fixture.content);
    TEST_CHECK(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &identity,
                   &pending) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &post_stop_fixture.config,
                   &post_stop_fixture.stable,
                   &post_stop_fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_POST_STOP_DEADLINE_MS + UINT64_C(1),
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_DEADLINE_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&pending, &output));
    TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &post_stop_fixture.config,
                   &post_stop_fixture.stable,
                   &post_stop_fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_POST_STOP_DEADLINE_MS,
                   &updating) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(updating.prepared_read_deadline_ms ==
               TEST_GATE_POST_STOP_DEADLINE_MS);
    return 0U;
}

/*
 * 函数用途：验证 pending 身份、稳定内容配对和更新状态顺序的失败关闭。
 * 调用场景：TRACK 正向更新后覆盖旧样本、错上下文、重复宣布和错误提交。
 * 关键约束：每个拒绝向量使用新鲜有效前态，失败输出必须清除 active/pending/prepared。
 */
static uint32_t TestSafetyResultGate_PendingRejections(void)
{
    TestSafetyResultGateFixture fixture;
    SafetyStableResultCandidateState previous_stable;
    SafetyResultContent previous_content;
    SafetyResultGateCandidateContext invalid_context;
    SafetyResultGateCandidateInputIdentity identity;
    SafetyResultGateCandidateInputIdentity changed_identity;
    SafetyResultGateCandidateState initial;
    SafetyResultGateCandidateState opened;
    SafetyResultGateCandidateState pending;
    SafetyResultGateCandidateState updating;
    SafetyResultGateCandidateState output;
    SafetyConfigSourceSnapshot changed_source;
    SafetyConfigSnapshot changed_config;
    SafetyStableResultCandidateState changed_stable;
    uint32_t prepare_result =
        TestSafetyResultGate_PrepareFixture(&fixture);

    TEST_CHECK(prepare_result == 0U);
    TEST_CHECK(TestSafetyResultGate_MakeOpen(&fixture, &opened) == 0U);
    previous_stable = fixture.stable;
    previous_content = fixture.content;
    TEST_CHECK(TestSafetyResultGate_AdvanceFixture(&fixture) == 0U);
    identity = TestSafetyResultGate_MakeInputIdentity(
        &fixture.context,
        &fixture.content);

    changed_identity = identity;
    changed_identity.source_input_content_crc32c = 0U;
    TEST_CHECK(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &changed_identity,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_INPUT_IDENTITY_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&opened, &output));

    changed_identity = identity;
    changed_identity.context.safety_session_epoch_id++;
    TEST_CHECK(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &changed_identity,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_CONTEXT_MISMATCH);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&opened, &output));

    changed_identity = TestSafetyResultGate_MakeInputIdentity(
        &fixture.context,
        &previous_content);
    TEST_CHECK(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &changed_identity,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_INPUT_IDENTITY_MISMATCH);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&opened, &output));

    TEST_CHECK(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &identity,
                   &pending) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_AnnounceInputPending(
                   &pending,
                   &identity,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRANSITION_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&pending, &output));

    TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS - UINT64_C(1),
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_DEADLINE_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&pending, &output));

    TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &previous_stable,
                   &previous_content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_INPUT_IDENTITY_MISMATCH);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&pending, &output));

    changed_config = fixture.config;
    changed_config.config_crc32c ^= 1UL;
    TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &changed_config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_CONFIG_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&pending, &output));

    changed_source = SafetyTest_MakeConfigSource();
    changed_source.commit.requested_generation++;
    changed_source.commit.completed_generation++;
    SafetyTest_SealConfigSource(&changed_source);
    TEST_CHECK(SafetyConfigSnapshot_Build(
                   &changed_source,
                   &changed_config) == SAFETY_CONFIG_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyConfigSnapshot_IsValid(&changed_config));
    TEST_CHECK(changed_config.source_param_generation !=
               fixture.context.config_generation);
    TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &changed_config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_CONFIG_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&pending, &output));

    changed_stable = fixture.stable;
    changed_stable.state_crc32c ^= 1UL;
    TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &changed_stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_STABLE_CONTENT_MISMATCH);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&pending, &output));

    TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_READ_DEADLINE_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_DEADLINE_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&pending, &output));

    TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &fixture.stable,
                   NULL,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&pending, &output));

    TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &opened,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRANSITION_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&opened, &output));

    TEST_CHECK(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &updating) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &updating,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_SEQUENCE_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(
        &updating,
        &output));

    TEST_CHECK(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &updating,
                   0U,
                   TEST_GATE_NOW_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_SEQUENCE_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(
        &updating,
        &output));

    TEST_CHECK(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &updating,
                   SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_TERMINAL_EVEN,
                   TEST_GATE_NOW_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_SEQUENCE_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(
        &updating,
        &output));

    TEST_CHECK(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &updating,
                   TEST_GATE_SECOND_SEQUENCE + 1U,
                   TEST_GATE_NOW_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_SEQUENCE_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(
        &updating,
        &output));

    TEST_CHECK(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &updating,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_DEADLINE_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(
        &updating,
        &output));

    TEST_CHECK(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &opened,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRANSITION_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&opened, &output));

    invalid_context = fixture.context;
    invalid_context.time_domain_id = 0U;
    TEST_CHECK(SafetyResultGateCandidate_Init(&initial) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   &initial,
                   &invalid_context,
                   &output) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_CONTEXT_INVALID);
    TEST_CHECK(TestSafetyResultGate_IsTripTransitionFrom(&initial, &output));
    return 0U;
}

/* 逐字段比较交接决策，避免测试依赖结构填充字节。 */
static bool TestSafetyFaultResultClose_DecisionsMatch(
    SafetyRuntimeFaultHandoffCandidateDecision first,
    SafetyRuntimeFaultHandoffCandidateDecision second)
{
    return (first.route == second.route) &&
           (first.domain == second.domain) &&
           (first.raw_result == second.raw_result) &&
           (first.failure_class == second.failure_class) &&
           (first.required_obligations == second.required_obligations);
}

/*
 * 函数用途：验证一次交接关闭后继值的完整聚合输出和输入保持。
 * 调用场景：七域全值域、吸收态、计数耗尽、损坏态和紧邻对象共同复用。
 * 关键约束：期望结果门通过既有 CloseFromTrip 独立生成，完整 Advance 按字节比较。
 */
static uint32_t TestSafetyFaultResultClose_ApplyAndCheck(
    SafetyRuntimeFaultHandoffCandidateDecision decision,
    const SafetyResultGateCandidateState *current_gate,
    SafetyRuntimeFaultResultCloseCandidateDecisionValidation
        expected_decision_validation,
    SafetyRuntimeFaultResultCloseCandidateResult expected_apply_result,
    SafetyResultGateCandidateResult expected_close_result,
    SafetyRuntimeFaultResultCloseCandidateAdvance *advance)
{
    SafetyResultGateCandidateState current_before;
    SafetyRuntimeFaultResultCloseCandidateAdvance expected_advance = {0};
    SafetyResultGateCandidateResult close_result;

    (void)memcpy(&current_before, current_gate, sizeof(current_before));
    close_result = SafetyResultGateCandidate_CloseFromTrip(
        current_gate,
        &expected_advance.next_gate);
    TEST_CHECK(close_result == expected_close_result);
    expected_advance.source_decision = decision;
    expected_advance.decision_validation =
        (uint32_t)expected_decision_validation;
    expected_advance.gate_close_result = (uint32_t)close_result;
    expected_advance.modeled_prepared_obligations =
        SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_MODELED_PREPARED_OBLIGATIONS;
    expected_advance.pending_obligations =
        SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_PENDING_OBLIGATIONS;
    expected_advance.reserved_zero = 0U;
    expected_advance.source_gate = *current_gate;

    (void)memset(advance, 0xA5, sizeof(*advance));
    TEST_CHECK(SafetyRuntimeFaultResultCloseCandidate_Apply(
                   decision,
                   current_gate,
                   advance) == expected_apply_result);
    TEST_CHECK(memcmp(
                   current_gate,
                   &current_before,
                   sizeof(current_before)) == 0);
    TEST_CHECK(memcmp(
                   advance,
                   &expected_advance,
                   sizeof(expected_advance)) == 0);
    TEST_CHECK(TestSafetyFaultResultClose_DecisionsMatch(
        advance->source_decision,
        decision));
    TEST_CHECK(advance->decision_validation ==
               (uint32_t)expected_decision_validation);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&advance->next_gate));
    TEST_CHECK(advance->modeled_prepared_obligations == UINT32_C(0x02));
    TEST_CHECK(advance->pending_obligations == UINT32_C(0x0F));
    TEST_CHECK(advance->reserved_zero == 0U);
    return 0U;
}

/* 验证规范 committed Decision 在读取结果门内容前保持 no-op，并清零独立输出。 */
static uint32_t TestSafetyFaultResultClose_RejectAndCheck(
    SafetyRuntimeFaultHandoffCandidateDecision decision,
    const SafetyResultGateCandidateState *current_gate,
    SafetyRuntimeFaultResultCloseCandidateResult expected_result)
{
    SafetyResultGateCandidateState current_before;
    SafetyRuntimeFaultResultCloseCandidateAdvance advance;

    (void)memcpy(&current_before, current_gate, sizeof(current_before));
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(SafetyRuntimeFaultResultCloseCandidate_Apply(
                   decision,
                   current_gate,
                   &advance) == expected_result);
    TEST_CHECK(memcmp(
                   current_gate,
                   &current_before,
                   sizeof(current_before)) == 0);
    TEST_CHECK(memcmp(
                   &advance,
                   &g_test_fault_result_close_zero_advance,
                   sizeof(advance)) == 0);
    return 0U;
}

/* 非规范 Decision 必须保留原值，并准备一份带显式无效标记的失败关闭后继值。 */
static uint32_t TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
    SafetyRuntimeFaultHandoffCandidateDecision decision,
    const SafetyResultGateCandidateState *current_gate)
{
    SafetyRuntimeFaultResultCloseCandidateAdvance advance;

    return TestSafetyFaultResultClose_ApplyAndCheck(
        decision,
        current_gate,
        SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_INVALID_FAIL_CLOSED,
        SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
        SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
        &advance);
}

/*
 * 函数用途：穷举七域规范交接决策并验证每个决策准备一个关闭后继值。
 * 调用场景：结果门基础状态机用例通过后执行组合边界正向验证。
 * 关键约束：值域只通过现有 Route API 构造，本测试不手工复制分类逻辑。
 */
static uint32_t TestSafetyFaultResultClose_CanonicalHandoffs(void)
{
    TestSafetyResultGateFixture fixture;
    SafetyResultGateCandidateState opened;
    SafetyRuntimeFaultHandoffCandidateDecision decision;
    SafetyRuntimeFaultResultCloseCandidateAdvance advance;
    uint32_t raw_result;
    uint32_t prepared_count = 0U;
    uint32_t prepare_result =
        TestSafetyResultGate_PrepareFixture(&fixture);

    TEST_CHECK(prepare_result == 0U);
    TEST_CHECK(TestSafetyResultGate_MakeOpen(&fixture, &opened) == 0U);

    for (raw_result =
             (uint32_t)
                 SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_INVALID_ARGUMENT;
         raw_result <=
         (uint32_t)
             SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR;
         raw_result++) {
        decision = SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(
            raw_result);
        TEST_CHECK(TestSafetyFaultResultClose_ApplyAndCheck(
                       decision,
                       &opened,
                       SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                       SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                       SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                       &advance) == 0U);
        prepared_count++;
    }
    decision = SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(
        (uint32_t)
            SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR +
        1U);
    TEST_CHECK(TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &opened,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance) == 0U);
    prepared_count++;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(
        UINT32_MAX);
    TEST_CHECK(TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &opened,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance) == 0U);
    prepared_count++;

    for (raw_result =
             (uint32_t)
                 SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_INVALID_ARGUMENT;
         raw_result <=
         (uint32_t)SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_RUNTIME_ERROR;
         raw_result++) {
        decision = SafetyRuntimeFaultHandoffCandidate_RouteOwnerResult(
            raw_result);
        TEST_CHECK(TestSafetyFaultResultClose_ApplyAndCheck(
                       decision,
                       &opened,
                       SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                       SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                       SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                       &advance) == 0U);
        prepared_count++;
    }
    decision = SafetyRuntimeFaultHandoffCandidate_RouteOwnerResult(
        (uint32_t)SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_RUNTIME_ERROR + 1U);
    TEST_CHECK(TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &opened,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance) == 0U);
    prepared_count++;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteOwnerResult(UINT32_MAX);
    TEST_CHECK(TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &opened,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance) == 0U);
    prepared_count++;

    for (raw_result =
             (uint32_t)
                 SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_INVALID_ARGUMENT;
         raw_result <=
         (uint32_t)
             SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_FACT_INVALID;
         raw_result++) {
        decision = SafetyRuntimeFaultHandoffCandidate_RouteCompletionResult(
            raw_result);
        TEST_CHECK(TestSafetyFaultResultClose_ApplyAndCheck(
                       decision,
                       &opened,
                       SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                       SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                       SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                       &advance) == 0U);
        prepared_count++;
    }
    decision = SafetyRuntimeFaultHandoffCandidate_RouteCompletionResult(
        (uint32_t)
            SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_FACT_INVALID +
        1U);
    TEST_CHECK(TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &opened,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance) == 0U);
    prepared_count++;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteCompletionResult(
        UINT32_MAX);
    TEST_CHECK(TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &opened,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance) == 0U);
    prepared_count++;

    for (raw_result =
             (uint32_t)
                 SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_INVALID_ARGUMENT;
         raw_result <=
         (uint32_t)
             SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_BINDING_INVALID;
         raw_result++) {
        decision =
            SafetyRuntimeFaultHandoffCandidate_RouteResultBindingResult(
                raw_result);
        TEST_CHECK(TestSafetyFaultResultClose_ApplyAndCheck(
                       decision,
                       &opened,
                       SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                       SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                       SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                       &advance) == 0U);
        prepared_count++;
    }
    decision = SafetyRuntimeFaultHandoffCandidate_RouteResultBindingResult(
        (uint32_t)
            SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_BINDING_INVALID +
        1U);
    TEST_CHECK(TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &opened,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance) == 0U);
    prepared_count++;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteResultBindingResult(
        UINT32_MAX);
    TEST_CHECK(TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &opened,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance) == 0U);
    prepared_count++;

    for (raw_result =
             (uint32_t)
                 SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_INVALID_ARGUMENT;
         raw_result <=
         (uint32_t)
             SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR;
         raw_result++) {
        decision = SafetyRuntimeFaultHandoffCandidate_RouteResultPortResult(
            raw_result);
        TEST_CHECK(TestSafetyFaultResultClose_ApplyAndCheck(
                       decision,
                       &opened,
                       SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                       SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                       SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                       &advance) == 0U);
        prepared_count++;
    }
    decision = SafetyRuntimeFaultHandoffCandidate_RouteResultPortResult(
        (uint32_t)
            SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR +
        1U);
    TEST_CHECK(TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &opened,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance) == 0U);
    prepared_count++;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteResultPortResult(
        UINT32_MAX);
    TEST_CHECK(TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &opened,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance) == 0U);
    prepared_count++;

    for (raw_result =
             (uint32_t)
                 SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_INVALID_ARGUMENT;
         raw_result <=
         (uint32_t)
             SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_PORT_COMMIT_REJECTED;
         raw_result++) {
        decision =
            SafetyRuntimeFaultHandoffCandidate_RouteResultUpdatePublishResult(
                raw_result);
        TEST_CHECK(TestSafetyFaultResultClose_ApplyAndCheck(
                       decision,
                       &opened,
                       SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                       SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                       SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                       &advance) == 0U);
        prepared_count++;
    }
    decision =
        SafetyRuntimeFaultHandoffCandidate_RouteResultUpdatePublishResult(
            (uint32_t)
                SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_PORT_COMMIT_REJECTED +
            1U);
    TEST_CHECK(TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &opened,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance) == 0U);
    prepared_count++;
    decision =
        SafetyRuntimeFaultHandoffCandidate_RouteResultUpdatePublishResult(
            UINT32_MAX);
    TEST_CHECK(TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &opened,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance) == 0U);
    prepared_count++;

    for (raw_result =
             (uint32_t)
                 SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
         raw_result <=
         (uint32_t)
             SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR;
         raw_result++) {
        decision =
            SafetyRuntimeFaultHandoffCandidate_RouteResultInvalidateResult(
                raw_result);
        TEST_CHECK(
            decision.route ==
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED);
        TEST_CHECK(
            decision.domain ==
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_INVALIDATE);
        TEST_CHECK(decision.raw_result == raw_result);
        TEST_CHECK(
            decision.failure_class ==
            (uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_DEFINED_NONCOMMITTED);
        TEST_CHECK(
            decision.required_obligations ==
            SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL);
        TEST_CHECK(TestSafetyFaultResultClose_ApplyAndCheck(
                       decision,
                       &opened,
                       SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                       SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                       SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                       &advance) == 0U);
        prepared_count++;
    }
    decision =
        SafetyRuntimeFaultHandoffCandidate_RouteResultInvalidateResult(
            (uint32_t)
                SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR +
            1U);
    TEST_CHECK(
        decision.domain ==
        (uint32_t)
            SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_INVALIDATE);
    TEST_CHECK(
        decision.failure_class ==
        (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_UNKNOWN);
    TEST_CHECK(TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &opened,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance) == 0U);
    prepared_count++;
    decision =
        SafetyRuntimeFaultHandoffCandidate_RouteResultInvalidateResult(
            UINT32_MAX);
    TEST_CHECK(
        decision.domain ==
        (uint32_t)
            SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_INVALIDATE);
    TEST_CHECK(
        decision.failure_class ==
        (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_UNKNOWN);
    TEST_CHECK(TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &opened,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance) == 0U);
    prepared_count++;

    TEST_CHECK(
        prepared_count ==
        (((uint32_t)
              SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR -
          (uint32_t)
              SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_INVALID_ARGUMENT +
          3U) +
         ((uint32_t)SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_RUNTIME_ERROR -
          (uint32_t)SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_INVALID_ARGUMENT +
          3U) +
         ((uint32_t)
              SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_FACT_INVALID -
          (uint32_t)
              SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_INVALID_ARGUMENT +
          3U) +
         ((uint32_t)
              SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_BINDING_INVALID -
          (uint32_t)
              SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_INVALID_ARGUMENT +
          3U) +
         ((uint32_t)
              SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR -
          (uint32_t)
              SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_INVALID_ARGUMENT +
          3U) +
         ((uint32_t)
              SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_PORT_COMMIT_REJECTED -
          (uint32_t)
              SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_INVALID_ARGUMENT +
          3U) +
         ((uint32_t)
              SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR -
          (uint32_t)
              SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_INVALID_ARGUMENT +
          3U)));
    return 0U;
}

/*
 * 函数用途：验证 12 个来源用例归一为 2 种唯一 canonical committed Decision，
 *           并验证十六个伪造决策仍准备失败关闭。
 * 调用场景：规范交接穷举后执行负向决策边界。
 * 关键约束：两种规范 committed 形态保持全零输出；十六个伪造形态必须从 OPEN 失败关闭。
 */
static uint32_t TestSafetyFaultResultClose_DecisionRejections(void)
{
    TestSafetyResultGateFixture fixture;
    SafetyResultGateCandidateState opened;
    SafetyResultGateCandidateState damaged;
    SafetyRuntimeFaultHandoffCandidateDecision decision;
    SafetyRuntimeFaultHandoffCandidateDecision forged;
    SafetyRuntimeFaultHandoffCandidateDecision canonical_normal;
    SafetyRuntimeFaultHandoffCandidateDecision canonical_fault_locked;
    uint32_t committed_count = 0U;
    uint32_t forged_count = 0U;
    uint32_t prepare_result =
        TestSafetyResultGate_PrepareFixture(&fixture);

    TEST_CHECK(prepare_result == 0U);
    TEST_CHECK(TestSafetyResultGate_MakeOpen(&fixture, &opened) == 0U);
    damaged = opened;
    damaged.state_crc32c_inverse ^= 1UL;
    TEST_CHECK(!SafetyResultGateCandidate_IsValid(&damaged));

    decision = SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(
        (uint32_t)SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_OK);
    canonical_normal = decision;
    TEST_CHECK(TestSafetyFaultResultClose_RejectAndCheck(
                   decision,
                   &damaged,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_DECISION_NOT_HANDOFF) ==
               0U);
    committed_count++;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(
        (uint32_t)
            SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED);
    canonical_fault_locked = decision;
    TEST_CHECK(!TestSafetyFaultResultClose_DecisionsMatch(
        canonical_normal,
        canonical_fault_locked));
    TEST_CHECK(TestSafetyFaultResultClose_RejectAndCheck(
                   decision,
                   &damaged,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_DECISION_NOT_HANDOFF) ==
               0U);
    committed_count++;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteOwnerResult(
        (uint32_t)SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    TEST_CHECK(TestSafetyFaultResultClose_DecisionsMatch(
        decision,
        canonical_normal));
    TEST_CHECK(TestSafetyFaultResultClose_RejectAndCheck(
                   decision,
                   &damaged,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_DECISION_NOT_HANDOFF) ==
               0U);
    committed_count++;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteOwnerResult(
        (uint32_t)
            SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED);
    TEST_CHECK(TestSafetyFaultResultClose_DecisionsMatch(
        decision,
        canonical_fault_locked));
    TEST_CHECK(TestSafetyFaultResultClose_RejectAndCheck(
                   decision,
                   &damaged,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_DECISION_NOT_HANDOFF) ==
               0U);
    committed_count++;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteCompletionResult(
        (uint32_t)
            SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK);
    TEST_CHECK(TestSafetyFaultResultClose_DecisionsMatch(
        decision,
        canonical_normal));
    TEST_CHECK(TestSafetyFaultResultClose_RejectAndCheck(
                   decision,
                   &damaged,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_DECISION_NOT_HANDOFF) ==
               0U);
    committed_count++;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteResultBindingResult(
        (uint32_t)
            SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PREPARED_OK);
    TEST_CHECK(TestSafetyFaultResultClose_DecisionsMatch(
        decision,
        canonical_normal));
    TEST_CHECK(TestSafetyFaultResultClose_RejectAndCheck(
                   decision,
                   &damaged,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_DECISION_NOT_HANDOFF) ==
               0U);
    committed_count++;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteResultPortResult(
        (uint32_t)SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyFaultResultClose_DecisionsMatch(
        decision,
        canonical_normal));
    TEST_CHECK(TestSafetyFaultResultClose_RejectAndCheck(
                   decision,
                   &damaged,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_DECISION_NOT_HANDOFF) ==
               0U);
    committed_count++;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteResultPortResult(
        (uint32_t)
            SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED);
    TEST_CHECK(TestSafetyFaultResultClose_DecisionsMatch(
        decision,
        canonical_fault_locked));
    TEST_CHECK(TestSafetyFaultResultClose_RejectAndCheck(
                   decision,
                   &damaged,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_DECISION_NOT_HANDOFF) ==
               0U);
    committed_count++;
    decision =
        SafetyRuntimeFaultHandoffCandidate_RouteResultUpdatePublishResult(
            (uint32_t)SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyFaultResultClose_DecisionsMatch(
        decision,
        canonical_normal));
    TEST_CHECK(TestSafetyFaultResultClose_RejectAndCheck(
                   decision,
                   &damaged,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_DECISION_NOT_HANDOFF) ==
               0U);
    committed_count++;
    decision =
        SafetyRuntimeFaultHandoffCandidate_RouteResultUpdatePublishResult(
            (uint32_t)
                SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED);
    TEST_CHECK(TestSafetyFaultResultClose_DecisionsMatch(
        decision,
        canonical_fault_locked));
    TEST_CHECK(TestSafetyFaultResultClose_RejectAndCheck(
                   decision,
                   &damaged,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_DECISION_NOT_HANDOFF) ==
               0U);
    committed_count++;
    decision =
        SafetyRuntimeFaultHandoffCandidate_RouteResultInvalidateResult(
            (uint32_t)SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyFaultResultClose_DecisionsMatch(
        decision,
        canonical_normal));
    TEST_CHECK(TestSafetyFaultResultClose_RejectAndCheck(
                   decision,
                   &damaged,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_DECISION_NOT_HANDOFF) ==
               0U);
    committed_count++;
    decision =
        SafetyRuntimeFaultHandoffCandidate_RouteResultInvalidateResult(
            (uint32_t)
                SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED);
    TEST_CHECK(TestSafetyFaultResultClose_DecisionsMatch(
        decision,
        canonical_fault_locked));
    TEST_CHECK(TestSafetyFaultResultClose_RejectAndCheck(
                   decision,
                   &damaged,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_DECISION_NOT_HANDOFF) ==
               0U);
    committed_count++;
    TEST_CHECK(committed_count == 12U);

    forged = (SafetyRuntimeFaultHandoffCandidateDecision){0};
    TEST_CHECK(TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened) ==
               0U);
    forged_count++;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(
        (uint32_t)SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_INVALID_ARGUMENT);
    forged = decision;
    forged.domain =
        (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_NONE;
    TEST_CHECK(TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened) ==
               0U);
    forged_count++;
    forged = decision;
    forged.route = UINT32_MAX;
    TEST_CHECK(TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened) ==
               0U);
    forged_count++;
    forged = decision;
    forged.route =
        (uint32_t)
            SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_NORMAL;
    TEST_CHECK(TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened) ==
               0U);
    forged_count++;
    forged = decision;
    forged.raw_result =
        (uint32_t)SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_OK;
    TEST_CHECK(TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened) ==
               0U);
    forged_count++;
    forged = decision;
    forged.failure_class =
        (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_UNKNOWN;
    TEST_CHECK(TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened) ==
               0U);
    forged_count++;
    forged = decision;
    forged.required_obligations &=
        ~SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_OBLIGATION_RESULT_VISIBILITY_CLOSE;
    TEST_CHECK(TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened) ==
               0U);
    forged_count++;
    forged = decision;
    forged.required_obligations |= UINT32_C(0x00000010);
    TEST_CHECK(TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened) ==
               0U);
    forged_count++;

    forged = SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(
        (uint32_t)SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_OK);
    forged.domain =
        (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_INGRESS;
    TEST_CHECK(TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened) ==
               0U);
    forged_count++;
    forged = SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(
        (uint32_t)SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_OK);
    forged.raw_result = 1U;
    TEST_CHECK(TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened) ==
               0U);
    forged_count++;
    forged = SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(
        (uint32_t)SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_OK);
    forged.failure_class =
        (uint32_t)
            SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_DEFINED_NONCOMMITTED;
    TEST_CHECK(TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened) ==
               0U);
    forged_count++;
    forged = SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(
        (uint32_t)SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_OK);
    forged.required_obligations =
        SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL;
    TEST_CHECK(TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened) ==
               0U);
    forged_count++;
    forged = SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(
        (uint32_t)
            SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED);
    forged.raw_result = 0U;
    TEST_CHECK(TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened) ==
               0U);
    forged_count++;

    forged = canonical_fault_locked;
    forged.domain =
        (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_INGRESS;
    TEST_CHECK(TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened) ==
               0U);
    forged_count++;
    forged = canonical_fault_locked;
    forged.failure_class =
        (uint32_t)
            SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_DEFINED_NONCOMMITTED;
    TEST_CHECK(TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened) ==
               0U);
    forged_count++;
    forged = canonical_fault_locked;
    forged.required_obligations =
        SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL;
    TEST_CHECK(TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened) ==
               0U);
    forged_count++;
    TEST_CHECK(forged_count == 16U);
    return 0U;
}

/* 验证 TRIP/TERMINAL 吸收、epoch 耗尽和损坏 gate 的结果区分。 */
static uint32_t TestSafetyFaultResultClose_GateOutcomes(void)
{
    TestSafetyResultGateFixture fixture;
    SafetyResultGateCandidateState opened;
    SafetyResultGateCandidateState trip;
    SafetyResultGateCandidateState exhausted;
    SafetyResultGateCandidateState terminal;
    SafetyResultGateCandidateState damaged;
    SafetyRuntimeFaultHandoffCandidateDecision decision;
    SafetyRuntimeFaultResultCloseCandidateAdvance advance;
    uint32_t prepare_result =
        TestSafetyResultGate_PrepareFixture(&fixture);

    TEST_CHECK(prepare_result == 0U);
    TEST_CHECK(TestSafetyResultGate_MakeOpen(&fixture, &opened) == 0U);
    decision = SafetyRuntimeFaultHandoffCandidate_RouteOwnerResult(
        (uint32_t)SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_RUNTIME_ERROR);

    TEST_CHECK(SafetyResultGateCandidate_CloseFromTrip(&opened, &trip) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED);
    TEST_CHECK(TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &trip,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance) == 0U);
    TEST_CHECK(memcmp(&advance.next_gate, &trip, sizeof(trip)) == 0);

    exhausted = opened;
    exhausted.gate_epoch =
        SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_MAX_NORMAL;
    TestSafetyResultGate_ResealState(&exhausted);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&exhausted));
    TEST_CHECK(TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &exhausted,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TERMINAL_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED,
                   &advance) == 0U);
    TEST_CHECK(TestSafetyResultGate_IsTerminalClosed(&advance.next_gate));
    terminal = advance.next_gate;

    TEST_CHECK(TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &terminal,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TERMINAL_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED,
                   &advance) == 0U);
    TEST_CHECK(memcmp(&advance.next_gate, &terminal, sizeof(terminal)) == 0);

    damaged = opened;
    damaged.state_crc32c_inverse ^= 1UL;
    TEST_CHECK(TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &damaged,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_STATE_INVALID_TERMINAL_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_STATE_INVALID,
                   &advance) == 0U);
    TEST_CHECK(TestSafetyResultGate_IsTerminalClosed(&advance.next_gate));
    return 0U;
}

/*
 * 函数用途：验证故障结果门准备值只可对原 gate 采用一次。
 * 调用场景：基础关闭语义通过后，覆盖成功、重放、篡改、NULL 和别名输入。
 * 关键约束：提交只结清结果可见性义务，且所有拒绝路径保持输入不变。
 */
static uint32_t TestSafetyFaultResultClose_CommitBinding(void)
{
    TestSafetyResultGateFixture fixture;
    SafetyResultGateCandidateState opened;
    SafetyResultGateCandidateState exhausted;
    SafetyResultGateCandidateState current_before;
    SafetyRuntimeFaultHandoffCandidateDecision decision;
    SafetyRuntimeFaultResultCloseCandidateAdvance advance;
    SafetyRuntimeFaultResultCloseCandidateAdvance advance_before;
    SafetyRuntimeFaultResultCloseCandidateAdvance tampered;
    SafetyRuntimeFaultResultCloseCandidateCommit commit;
    SafetyRuntimeFaultResultCloseCandidateCommit rejected_commit;
    TestSafetyFaultResultCloseCommitOverlapArena overlap;
    TestSafetyFaultResultCloseCommitOverlapArena overlap_before;
    uint32_t prepare_result =
        TestSafetyResultGate_PrepareFixture(&fixture);

    TEST_CHECK(prepare_result == 0U);
    TEST_CHECK(TestSafetyResultGate_MakeOpen(&fixture, &opened) == 0U);
    decision = SafetyRuntimeFaultHandoffCandidate_RouteOwnerResult(
        (uint32_t)SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_RUNTIME_ERROR);
    TEST_CHECK(SafetyRuntimeFaultResultCloseCandidate_Apply(
                   decision,
                   &opened,
                   &advance) ==
               SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED);
    current_before = opened;
    advance_before = advance;
    (void)memset(&commit, 0xA5, sizeof(commit));
    TEST_CHECK(SafetyRuntimeFaultResultCloseCandidate_Commit(
                   &opened,
                   &advance,
                   &commit) ==
               SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_COMMITTED_TRIP_CLOSED);
    TEST_CHECK(memcmp(&opened, &current_before, sizeof(opened)) == 0);
    TEST_CHECK(memcmp(&advance, &advance_before, sizeof(advance)) == 0);
    TEST_CHECK(memcmp(
                   &commit.next_gate,
                   &advance.next_gate,
                   sizeof(commit.next_gate)) == 0);
    TEST_CHECK(TestSafetyFaultResultClose_DecisionsMatch(
        commit.source_decision,
        decision));
    TEST_CHECK(commit.committed_obligations == UINT32_C(0x02));
    TEST_CHECK(commit.pending_obligations == UINT32_C(0x0D));
    TEST_CHECK(commit.reserved_zero == 0U);

    (void)memset(&rejected_commit, 0xA5, sizeof(rejected_commit));
    TEST_CHECK(SafetyRuntimeFaultResultCloseCandidate_Commit(
                   &commit.next_gate,
                   &advance,
                   &rejected_commit) ==
               SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_MISMATCH);
    TEST_CHECK(memcmp(
                   &rejected_commit,
                   &g_test_fault_result_close_zero_commit,
                   sizeof(rejected_commit)) == 0);

    tampered = advance;
    tampered.pending_obligations ^= UINT32_C(0x01);
    (void)memset(&rejected_commit, 0xA5, sizeof(rejected_commit));
    TEST_CHECK(SafetyRuntimeFaultResultCloseCandidate_Commit(
                   &opened,
                   &tampered,
                   &rejected_commit) ==
               SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_MISMATCH);
    TEST_CHECK(memcmp(
                   &rejected_commit,
                   &g_test_fault_result_close_zero_commit,
                   sizeof(rejected_commit)) == 0);
    tampered = advance;
    tampered.source_gate.state_crc32c_inverse ^= UINT32_C(0x01);
    (void)memset(&rejected_commit, 0xA5, sizeof(rejected_commit));
    TEST_CHECK(SafetyRuntimeFaultResultCloseCandidate_Commit(
                   &opened,
                   &tampered,
                   &rejected_commit) ==
               SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_MISMATCH);
    TEST_CHECK(memcmp(
                   &rejected_commit,
                   &g_test_fault_result_close_zero_commit,
                   sizeof(rejected_commit)) == 0);

    exhausted = opened;
    exhausted.gate_epoch = SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_MAX_NORMAL;
    TestSafetyResultGate_ResealState(&exhausted);
    TEST_CHECK(SafetyRuntimeFaultResultCloseCandidate_Apply(
                   decision,
                   &exhausted,
                   &advance) ==
               SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TERMINAL_CLOSED);
    TEST_CHECK(SafetyRuntimeFaultResultCloseCandidate_Commit(
                   &exhausted,
                   &advance,
                   &commit) ==
               SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_COMMITTED_TERMINAL_CLOSED);
    TEST_CHECK(TestSafetyResultGate_IsTerminalClosed(&commit.next_gate));

    (void)memset(&rejected_commit, 0xA5, sizeof(rejected_commit));
    TEST_CHECK(SafetyRuntimeFaultResultCloseCandidate_Commit(
                   NULL,
                   &advance,
                   &rejected_commit) ==
               SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(
                   &rejected_commit,
                   &g_test_fault_result_close_zero_commit,
                   sizeof(rejected_commit)) == 0);
    (void)memset(&rejected_commit, 0xA5, sizeof(rejected_commit));
    TEST_CHECK(SafetyRuntimeFaultResultCloseCandidate_Commit(
                   &exhausted,
                   NULL,
                   &rejected_commit) ==
               SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(
                   &rejected_commit,
                   &g_test_fault_result_close_zero_commit,
                   sizeof(rejected_commit)) == 0);
    TEST_CHECK(SafetyRuntimeFaultResultCloseCandidate_Commit(
                   &exhausted,
                   &advance,
                   NULL) ==
               SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT);

    overlap.advance = advance;
    overlap_before = overlap;
    TEST_CHECK(SafetyRuntimeFaultResultCloseCandidate_Commit(
                   &overlap.gate,
                   &overlap.advance,
                   &rejected_commit) ==
               SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&overlap, &overlap_before, sizeof(overlap)) == 0);
    overlap.gate = exhausted;
    overlap_before = overlap;
    TEST_CHECK(SafetyRuntimeFaultResultCloseCandidate_Commit(
                   &overlap.gate,
                   &advance,
                   &overlap.commit) ==
               SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&overlap, &overlap_before, sizeof(overlap)) == 0);
    overlap.advance = advance;
    overlap_before = overlap;
    TEST_CHECK(SafetyRuntimeFaultResultCloseCandidate_Commit(
                   &exhausted,
                   &overlap.advance,
                   &overlap.commit) ==
               SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&overlap, &overlap_before, sizeof(overlap)) == 0);
    return 0U;
}

/*
 * 函数用途：验证 NULL、精确/双向部分重叠和双向紧邻对象边界。
 * 调用场景：组合入口语义验证完成后执行地址边界故障注入。
 * 关键约束：重叠拒绝不得改写任一字节；紧邻对象必须被接受并写出完整聚合值。
 */
static uint32_t TestSafetyFaultResultClose_ArgumentsAndOverlap(void)
{
    TestSafetyResultGateFixture fixture;
    SafetyResultGateCandidateState opened;
    SafetyResultGateCandidateState opened_before;
    SafetyRuntimeFaultHandoffCandidateDecision decision;
    SafetyRuntimeFaultResultCloseCandidateAdvance advance;
    TestSafetyFaultResultCloseOverlapArena arena;
    TestSafetyFaultResultCloseOverlapArena arena_before;
    TestSafetyFaultResultCloseAdjacentArena adjacent;
    TestSafetyFaultResultCloseReverseAdjacentArena reverse_adjacent;
    uint32_t prepare_result =
        TestSafetyResultGate_PrepareFixture(&fixture);

    TEST_CHECK(prepare_result == 0U);
    TEST_CHECK(TestSafetyResultGate_MakeOpen(&fixture, &opened) == 0U);
    decision = SafetyRuntimeFaultHandoffCandidate_RouteCompletionResult(
        (uint32_t)
            SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_STATE_INVALID);

    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(SafetyRuntimeFaultResultCloseCandidate_Apply(
                   decision,
                   NULL,
                   &advance) ==
               SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(
                   &advance,
                   &g_test_fault_result_close_zero_advance,
                   sizeof(advance)) == 0);
    opened_before = opened;
    TEST_CHECK(SafetyRuntimeFaultResultCloseCandidate_Apply(
                   decision,
                   &opened,
                   NULL) ==
               SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&opened, &opened_before, sizeof(opened)) == 0);
    TEST_CHECK(SafetyRuntimeFaultResultCloseCandidate_Apply(
                   decision,
                   NULL,
                   NULL) ==
               SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT);

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(&arena.gate, &opened, sizeof(opened));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    TEST_CHECK(SafetyRuntimeFaultResultCloseCandidate_Apply(
                   decision,
                   &arena.gate,
                   &arena.advance) ==
               SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);

    (void)memset(&arena, 0x5A, sizeof(arena));
    (void)memcpy(&arena.gate, &opened, sizeof(opened));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    TEST_CHECK(SafetyRuntimeFaultResultCloseCandidate_Apply(
                   decision,
                   &arena.gate,
                   &arena.shifted_advance.value) ==
               SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);

    (void)memset(&arena, 0x3C, sizeof(arena));
    (void)memcpy(&arena.shifted_gate.value, &opened, sizeof(opened));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    TEST_CHECK(SafetyRuntimeFaultResultCloseCandidate_Apply(
                   decision,
                   &arena.shifted_gate.value,
                   &arena.advance) ==
               SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);

    adjacent.gate = opened;
    TEST_CHECK(TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &adjacent.gate,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &adjacent.advance) == 0U);
    reverse_adjacent.gate = opened;
    TEST_CHECK(TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &reverse_adjacent.gate,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &reverse_adjacent.advance) == 0U);
    return 0U;
}

/*
 * 函数用途：依次执行候选结果门的全部主机向量。
 * 调用场景：由候选检查器编译并作为独立进程启动。
 * 关键约束：不打印、不阻塞、不访问硬件；零返回值是唯一通过状态。
 */
int main(void)
{
    uint32_t result;

    result = TestSafetyResultGate_InitialState();
    if (result == 0U) {
        result = TestSafetyResultGate_ContextClose();
    }
    if (result == 0U) {
        result = TestSafetyResultGate_CompareAndOpen();
    }
    if (result == 0U) {
        result = TestSafetyResultGate_ClosedEpochReplay();
    }
    if (result == 0U) {
        result = TestSafetyResultGate_PendingUpdate();
    }
    if (result == 0U) {
        result = TestSafetyResultGate_FullInputPendingBinding();
    }
    if (result == 0U) {
        result = TestSafetyResultGate_ReaderDoubleObservation();
    }
    if (result == 0U) {
        result = TestSafetyResultGate_StateCorruption();
    }
    if (result == 0U) {
        result = TestSafetyResultGate_InPlaceTransitions();
    }
    if (result == 0U) {
        result = TestSafetyResultGate_InvalidArgumentsAndOutput();
    }
    if (result == 0U) {
        result = TestSafetyResultGate_TripAndTerminal();
    }
    if (result == 0U) {
        result = TestSafetyResultGate_OpenRejections();
    }
    if (result == 0U) {
        result = TestSafetyResultGate_SequenceAndDeadline();
    }
    if (result == 0U) {
        result = TestSafetyResultGate_PendingRejections();
    }
    if (result == 0U) {
        result = TestSafetyFaultResultClose_CanonicalHandoffs();
    }
    if (result == 0U) {
        result = TestSafetyFaultResultClose_DecisionRejections();
    }
    if (result == 0U) {
        result = TestSafetyFaultResultClose_GateOutcomes();
    }
    if (result == 0U) {
        result = TestSafetyFaultResultClose_CommitBinding();
    }
    if (result == 0U) {
        result = TestSafetyFaultResultClose_ArgumentsAndOverlap();
    }

    return (result == 0U) ? 0 : (int)result;
}
