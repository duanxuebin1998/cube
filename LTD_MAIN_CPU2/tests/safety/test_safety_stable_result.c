/*
 * 测试职责：验证稳定结果消费者只接受调用方提供的同次 owner 转换和完整输入。
 * 执行边界：仅使用内存值向量，不接运行核、普通测量、正式 receipt 或结果门禁。
 */
#include "safety_test_value_helpers.h"
#include "safety_config_source_integrity.h"
#include "safety_test_config_fixture.h"
#include "safety_test_input_fixture.h"
#include "safety_fixed_frequency_config_internal.h"
#include "safety_stable_result_candidate.h"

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

#define TEST_STABLE_RESULT_NOW_MS UINT64_C(1110)
#define TEST_STABLE_RESULT_DEADLINE_MS UINT64_C(1200)
#define TEST_STABLE_RESULT_POST_STOP_DEADLINE_MS UINT64_C(1150)
#define TEST_STABLE_RESULT_MAX_COUNTER_DELTA 4UL
#define TEST_STABLE_RESULT_CLOSED_GATE_EPOCH 7UL
#define TEST_STABLE_RESULT_INIT_STATE_CRC32C 0x6EDB1368UL
#define TEST_STABLE_RESULT_INIT_OWNER_CRC32C 0xC9B76DA7UL

/* 每个用例独占的配置、输入、唯一 owner 和绑定状态。 */
typedef struct {
    SafetyConfigSnapshot config;
    SafetyInputAssembly assembly;
    SafetyFixedFrequencyInputProjectionContext context;
    SafetyFixedFrequencyState owner_state;
    SafetyStableResultCandidateState binding;
} TestStableResultFixture;

/* 主机夹具同时保留已观测转换和消费者输出，便于核对提交关系。 */
typedef struct {
    SafetyStableResultCandidateObservedTransition observed_transition;
    SafetyStableResultCandidateState next_binding;
    SafetyResultContent content;
} TestStableResultAdvance;

/* 同步配置身份并构造完整复合输入快照。 */
static SafetyInputSnapshotResult TestStableResult_BuildInput(
    TestStableResultFixture *fixture,
    SafetyInputSnapshot *out_input)
{
    fixture->assembly.context.config_generation =
        fixture->config.source_param_generation;
    fixture->assembly.context.config_crc32c = fixture->config.config_crc32c;
    return SafetyInputSnapshot_Build(&fixture->assembly, out_input);
}

/* 对象表示只通过字符类型读取，符合字符指针例外。 */
#define TestStableResult_IsZero(object_, object_size_) \
    SafetyTest_AreBytesZero(                     \
        (const unsigned char *)(object_), (object_size_))

/* 构造有效配置、显式零 owner 初态和初始绑定。 */
static uint32_t TestStableResult_Prepare(TestStableResultFixture *fixture)
{
    SafetyConfigSourceSnapshot source = SafetyTest_MakeConfigSource();

    (void)memset(fixture, 0, sizeof(*fixture));
    if (SafetyConfigSnapshot_Build(&source, &fixture->config) !=
        SAFETY_CONFIG_SNAPSHOT_RESULT_OK) {
        return (uint32_t)__LINE__;
    }
    fixture->assembly = SafetyTest_MakeInputAssembly();
    fixture->context.boot_incarnation_id =
        fixture->assembly.context.boot_incarnation_id;
    fixture->context.safety_session_epoch_id =
        fixture->assembly.context.safety_session_epoch_id;
    fixture->context.time_domain_id = fixture->assembly.context.time_domain_id;
    fixture->context.config_generation =
        fixture->config.source_param_generation;
    fixture->context.config_crc32c = fixture->config.config_crc32c;
    fixture->context.consume_deadline_ms = TEST_STABLE_RESULT_DEADLINE_MS;
    if (SafetyStableResultCandidate_Init(
            &fixture->config,
            &fixture->context,
            TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
            TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
            &fixture->owner_state,
            &fixture->binding) !=
        SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT) {
        return (uint32_t)__LINE__;
    }
    return 0U;
}

/* 从已见指定样本但尚未累积稳定次数的 owner 状态重建初始绑定。 */
static uint32_t TestStableResult_PreparePostStopInitial(
    TestStableResultFixture *fixture,
    uint32_t last_sample_counter)
{
    if (TestStableResult_Prepare(fixture) != 0U) {
        return (uint32_t)__LINE__;
    }
    (void)memset(&fixture->owner_state, 0, sizeof(fixture->owner_state));
    fixture->owner_state.last_sample_counter = last_sample_counter;
    fixture->owner_state.sample_seen = 1U;
    if (SafetyStableResultCandidate_Init(
            &fixture->config,
            &fixture->context,
            TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
            TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
            &fixture->owner_state,
            &fixture->binding) !=
        SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT) {
        return (uint32_t)__LINE__;
    }
    return 0U;
}

/*
 * 函数用途：仅为主机夹具生成一份 canonical 已观测转换。
 * 调用场景：消费者行为测试需要有效转换输入时调用。
 * 关键约束：这里调用算法不证明产品转换的 provenance、正确性或 authority。
 */
static uint32_t TestStableResult_BuildObservedTransition(
    const TestStableResultFixture *fixture,
    const SafetyInputSnapshot *input,
    uint64_t now_ms,
    SafetyStableResultCandidateObservedTransition *out_transition)
{
    SafetyFixedFrequencyConfig algorithm_config;
    SafetyFixedFrequencyInputProjectionContext input_context;
    SafetyFixedFrequencyInput projected_input;

    input_context.boot_incarnation_id = fixture->binding.boot_incarnation_id;
    input_context.safety_session_epoch_id =
        fixture->binding.safety_session_epoch_id;
    input_context.time_domain_id = fixture->binding.time_domain_id;
    input_context.config_generation = fixture->binding.config_generation;
    input_context.config_crc32c = fixture->binding.config_crc32c;
    input_context.consume_deadline_ms = fixture->binding.consume_deadline_ms;
    if (SafetyFixedFrequencyConfigProjection_Build(
            &fixture->config, &algorithm_config) !=
        SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_OK) {
        return (uint32_t)__LINE__;
    }
    if (SafetyFixedFrequencyInputProjection_BuildForContext(
            input,
            &input_context,
            now_ms,
            &projected_input) !=
        SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK) {
        return (uint32_t)__LINE__;
    }
    if (SafetyFixedFrequency_Step(
            &algorithm_config,
            &projected_input,
            &fixture->owner_state,
            &out_transition->transition) !=
        SAFETY_FIXED_FREQUENCY_RESULT_OK) {
        return (uint32_t)__LINE__;
    }
    out_transition->source_input_content_crc32c = input->content_crc32c;
    out_transition->source_input_content_crc32c_inverse =
        input->content_crc32c_inverse;
    return 0U;
}

/* 消费一份主机夹具转换，并在成功时成对提交 owner 与下一绑定。 */
static SafetyStableResultCandidateResult
TestStableResult_ConsumeAndCommit(
    TestStableResultFixture *fixture,
    const SafetyInputSnapshot *input,
    uint64_t now_ms,
    TestStableResultAdvance *advance)
{
    SafetyStableResultCandidateResult result;
    SafetyStableResultCandidateConsumption consumption;

    (void)memset(advance, 0, sizeof(*advance));
    if (TestStableResult_BuildObservedTransition(
            fixture, input, now_ms, &advance->observed_transition) != 0U) {
        return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_TRANSITION_INVALID;
    }
    result = SafetyStableResultCandidate_ConsumeTransition(
        &fixture->config,
        input,
        now_ms,
        &fixture->binding,
        &advance->observed_transition,
        &consumption);
    if ((result == SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT) ||
        (result == SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONTENT_READY)) {
        fixture->owner_state = advance->observed_transition.transition.next_state;
        fixture->binding = consumption.next_binding;
        advance->next_binding = consumption.next_binding;
        advance->content = consumption.content;
    }
    return result;
}

/* 验证普通失败路径清零消费输出且不改写输入快照和两个调用方状态。 */
static uint32_t TestStableResult_ExpectFailure(
    TestStableResultFixture *fixture,
    const SafetyInputSnapshot *input,
    uint64_t now_ms,
    SafetyStableResultCandidateResult expected_result)
{
    SafetyFixedFrequencyState owner_before = fixture->owner_state;
    SafetyStableResultCandidateState binding_before = fixture->binding;
    SafetyInputSnapshot input_before;
    SafetyStableResultCandidateObservedTransition observed_transition;
    SafetyStableResultCandidateConsumption consumption;

    (void)memcpy(&input_before, input, sizeof(input_before));
    (void)memset(&observed_transition, 0, sizeof(observed_transition));
    observed_transition.transition.current_state = fixture->owner_state;
    (void)memset(&consumption, 0xA5, sizeof(consumption));
    TEST_CHECK(SafetyStableResultCandidate_ConsumeTransition(
                   &fixture->config,
                   input,
                   now_ms,
                   &fixture->binding,
                   &observed_transition,
                   &consumption) == expected_result);
    TEST_CHECK(TestStableResult_IsZero(
        &consumption, sizeof(consumption)));
    TEST_CHECK(memcmp(
                   &fixture->owner_state,
                   &owner_before,
                   sizeof(owner_before)) == 0);
    TEST_CHECK(memcmp(
                   &fixture->binding,
                   &binding_before,
                   sizeof(binding_before)) == 0);
    TEST_CHECK(memcmp(input, &input_before, sizeof(input_before)) == 0);
    return 0U;
}

/* 验证篡改的已观测转换被拒绝、输出清零且调用方状态保持。 */
static uint32_t TestStableResult_ExpectTransitionFailure(
    TestStableResultFixture *fixture,
    const SafetyInputSnapshot *input,
    const SafetyFixedFrequencyTransition *observed_transition,
    SafetyStableResultCandidateResult expected_result)
{
    SafetyFixedFrequencyState owner_before = fixture->owner_state;
    SafetyStableResultCandidateState binding_before = fixture->binding;
    SafetyStableResultCandidateObservedTransition observed;
    SafetyStableResultCandidateConsumption consumption;

    (void)memset(&observed, 0, sizeof(observed));
    observed.transition = *observed_transition;
    observed.source_input_content_crc32c = input->content_crc32c;
    observed.source_input_content_crc32c_inverse =
        input->content_crc32c_inverse;
    (void)memset(&consumption, 0xA5, sizeof(consumption));
    TEST_CHECK(SafetyStableResultCandidate_ConsumeTransition(
                   &fixture->config,
                   input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &fixture->binding,
                   &observed,
                   &consumption) == expected_result);
    TEST_CHECK(TestStableResult_IsZero(
        &consumption, sizeof(consumption)));
    TEST_CHECK(memcmp(
                   &fixture->owner_state,
                   &owner_before,
                   sizeof(owner_before)) == 0);
    TEST_CHECK(memcmp(
                   &fixture->binding,
                   &binding_before,
                   sizeof(binding_before)) == 0);
    return 0U;
}

/* 把测试输入改成一份有效的 post-stop 来源组合。 */
static void TestStableResult_EnablePostStop(TestStableResultFixture *fixture)
{
    fixture->assembly.context.post_stop.required = 1U;
    fixture->assembly.context.post_stop.counter_present = 1U;
    fixture->assembly.context.post_stop.barrier_sample_counter = 40U;
    fixture->assembly.context.post_stop.stop_receipt_tag = 201U;
    fixture->assembly.context.post_stop.stop_confirmed_at_ms = UINT64_C(990);
    fixture->assembly.context.post_stop.input_deadline_ms =
        TEST_STABLE_RESULT_POST_STOP_DEADLINE_MS;
    fixture->assembly.sensor.rx_sof_time_ms = UINT64_C(1010);
    fixture->assembly.sensor.rx_complete_time_ms = UINT64_C(1015);
    fixture->assembly.position.capture_time_ms = UINT64_C(1001);
    fixture->assembly.motion.capture_time_ms = UINT64_C(1002);
}

/* 验证 stable witness 只匹配合法且具有相同 SFSO 摘要的 current-owner。 */
static uint32_t TestStableResult_OwnerStateMatches(void)
{
    TestStableResultFixture fixture;
    SafetyConfigSnapshot damaged_config;
    SafetyStableResultCandidateState damaged_state;
    SafetyFixedFrequencyState mismatched_owner;
    SafetyFixedFrequencyState damaged_owner;
    SafetyInputSnapshot input;
    TestStableResultAdvance advance;

    TEST_CHECK(TestStableResult_PreparePostStopInitial(&fixture, 42U) == 0U);
    TEST_CHECK(SafetyStableResultCandidate_OwnerStateMatches(
        &fixture.config, &fixture.binding, &fixture.owner_state));

    TestStableResult_EnablePostStop(&fixture);
    fixture.assembly.context.post_stop.barrier_sample_counter = 42U;
    fixture.assembly.sensor.sample_counter = 43U;
    TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(TestStableResult_ConsumeAndCommit(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &advance) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);
    TEST_CHECK(SafetyStableResultCandidate_OwnerStateMatches(
        &fixture.config, &fixture.binding, &fixture.owner_state));

    mismatched_owner = fixture.owner_state;
    mismatched_owner.last_sample_counter = 44U;
    TEST_CHECK(!SafetyStableResultCandidate_OwnerStateMatches(
        &fixture.config, &fixture.binding, &mismatched_owner));

    damaged_owner = fixture.owner_state;
    damaged_owner.sample_seen = 2U;
    TEST_CHECK(!SafetyStableResultCandidate_OwnerStateMatches(
        &fixture.config, &fixture.binding, &damaged_owner));

    damaged_state = fixture.binding;
    damaged_state.state_crc32c ^= UINT32_C(1);
    TEST_CHECK(!SafetyStableResultCandidate_OwnerStateMatches(
        &fixture.config, &damaged_state, &fixture.owner_state));

    damaged_config = fixture.config;
    damaged_config.config_crc32c ^= UINT32_C(1);
    TEST_CHECK(!SafetyStableResultCandidate_OwnerStateMatches(
        &damaged_config, &fixture.binding, &fixture.owner_state));

    TEST_CHECK(!SafetyStableResultCandidate_OwnerStateMatches(
        NULL, &fixture.binding, &fixture.owner_state));
    TEST_CHECK(!SafetyStableResultCandidate_OwnerStateMatches(
        &fixture.config, NULL, &fixture.owner_state));
    TEST_CHECK(!SafetyStableResultCandidate_OwnerStateMatches(
        &fixture.config, &fixture.binding, NULL));
    return 0U;
}

/* 验证 schema、聚合布局、初态 golden CRC 和初始化拒绝边界。 */
static uint32_t TestStableResult_InitSchemaAndGolden(void)
{
    TestStableResultFixture fixture;
    SafetyConfigSnapshot config_before;
    SafetyFixedFrequencyInputProjectionContext context_before;
    SafetyStableResultCandidateState output;
    SafetyFixedFrequencyState invalid_owner;
    SafetyFixedFrequencyState owner_before;

    TEST_CHECK(TestStableResult_Prepare(&fixture) == 0U);
    TEST_CHECK(sizeof(SafetyStableResultCandidateState) ==
               SAFETY_STABLE_RESULT_CANDIDATE_STATE_SIZE);
    TEST_CHECK(offsetof(
                   SafetyStableResultCandidateConsumption,
                   next_binding) == 0U);
    TEST_CHECK(offsetof(
                   SafetyStableResultCandidateConsumption,
                   content) == sizeof(SafetyStableResultCandidateState));
    TEST_CHECK(fixture.binding.schema_version ==
               SAFETY_STABLE_RESULT_CANDIDATE_SCHEMA_VERSION);
    TEST_CHECK(SafetyStableResultCandidate_IsValid(
        &fixture.config, &fixture.binding));
    TEST_CHECK(fixture.binding.binding_flags == 0U);
    TEST_CHECK(fixture.binding.last_consumed_sample_counter == 0U);
    TEST_CHECK(fixture.binding.closed_gate_epoch ==
               TEST_STABLE_RESULT_CLOSED_GATE_EPOCH);
    TEST_CHECK(fixture.binding.reserved_zero == 0U);
    TEST_CHECK(fixture.binding.state_crc32c ==
               TEST_STABLE_RESULT_INIT_STATE_CRC32C);
    TEST_CHECK(fixture.binding.owner_state_crc32c ==
               TEST_STABLE_RESULT_INIT_OWNER_CRC32C);
    TEST_CHECK(fixture.binding.owner_state_crc32c_inverse ==
               (~fixture.binding.owner_state_crc32c));

    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &fixture.config,
                   &fixture.context,
                   0U,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   &fixture.owner_state,
                   &output) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONFIG_INVALID);
    TEST_CHECK(TestStableResult_IsZero(&output, sizeof(output)));

    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &fixture.config,
                   &fixture.context,
                   SAFETY_RESULT_CLOSED_GATE_EPOCH_MAX_NORMAL + 1U,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   &fixture.owner_state,
                   &output) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONFIG_INVALID);
    TEST_CHECK(TestStableResult_IsZero(&output, sizeof(output)));

    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &fixture.config,
                   &fixture.context,
                   SAFETY_RESULT_CLOSED_GATE_EPOCH_MAX_NORMAL,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   &fixture.owner_state,
                   &output) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);
    TEST_CHECK(SafetyStableResultCandidate_IsValid(
        &fixture.config,
        &output));
    TEST_CHECK(output.closed_gate_epoch ==
               SAFETY_RESULT_CLOSED_GATE_EPOCH_MAX_NORMAL);

    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   NULL,
                   &fixture.context,
                   TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   &fixture.owner_state,
                   &output) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestStableResult_IsZero(&output, sizeof(output)));

    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &fixture.config,
                   NULL,
                   TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   &fixture.owner_state,
                   &output) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestStableResult_IsZero(&output, sizeof(output)));

    invalid_owner = fixture.owner_state;
    invalid_owner.sample_seen = 1U;
    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &fixture.config,
                   &fixture.context,
                   TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   &invalid_owner,
                   &output) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONFIG_INVALID);
    TEST_CHECK(TestStableResult_IsZero(&output, sizeof(output)));

    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &fixture.config,
                   &fixture.context,
                   TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   NULL,
                   &output) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestStableResult_IsZero(&output, sizeof(output)));

    (void)memcpy(&config_before, &fixture.config, sizeof(config_before));
    (void)memcpy(&context_before, &fixture.context, sizeof(context_before));
    (void)memcpy(&owner_before, &fixture.owner_state, sizeof(owner_before));
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &fixture.config,
                   &fixture.context,
                   TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   &fixture.owner_state,
                   NULL) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&fixture.config,
                      &config_before,
                      sizeof(config_before)) == 0);
    TEST_CHECK(memcmp(&fixture.context,
                      &context_before,
                      sizeof(context_before)) == 0);
    TEST_CHECK(memcmp(&fixture.owner_state,
                      &owner_before,
                      sizeof(owner_before)) == 0);
    return 0U;
}

/* 验证停机后真实 owner 初态只能消费更新且属于 post-stop 的首个样本。 */
static uint32_t TestStableResult_PostStopInitialOwner(void)
{
    TestStableResultFixture fixture;
    SafetyFixedFrequencyState invalid_owner;
    SafetyFixedFrequencyState owner_before;
    SafetyStableResultCandidateState output;
    SafetyStableResultCandidateState binding_before;
    SafetyInputSnapshot input;
    SafetyInputSnapshot input_before;
    SafetyStableResultCandidateObservedTransition observed_transition;
    SafetyStableResultCandidateObservedTransition observed_before;
    SafetyStableResultCandidateConsumption consumption;
    TestStableResultAdvance advance;

    TEST_CHECK(TestStableResult_PreparePostStopInitial(&fixture, 42U) == 0U);
    TEST_CHECK(SafetyStableResultCandidate_IsValid(
        &fixture.config, &fixture.binding));
    TEST_CHECK(fixture.binding.binding_flags == 0U);
    TEST_CHECK(fixture.binding.last_consumed_sample_counter == 42U);
    TestStableResult_EnablePostStop(&fixture);
    fixture.assembly.context.post_stop.barrier_sample_counter = 42U;
    fixture.assembly.sensor.sample_counter = 43U;
    TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(TestStableResult_ConsumeAndCommit(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &advance) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);
    TEST_CHECK(fixture.binding.last_consumed_sample_counter == 43U);
    TEST_CHECK((fixture.binding.binding_flags &
                SAFETY_STABLE_RESULT_CANDIDATE_BINDING_FLAG_INPUT_BOUND) !=
               0U);
    TEST_CHECK(fixture.binding.post_stop_required == 1U);
    TEST_CHECK(fixture.binding.post_stop_counter_present == 1U);
    TEST_CHECK(fixture.binding.post_stop_barrier_sample_counter == 42U);

    TEST_CHECK(TestStableResult_Prepare(&fixture) == 0U);
    invalid_owner = fixture.owner_state;
    invalid_owner.last_sample_counter = 42U;
    invalid_owner.sample_seen = 1U;
    invalid_owner.result_valid = 1U;
    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &fixture.config,
                   &fixture.context,
                   TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   &invalid_owner,
                   &output) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONFIG_INVALID);
    TEST_CHECK(TestStableResult_IsZero(&output, sizeof(output)));

    invalid_owner.result_valid = 0U;
    invalid_owner.stable_sample_count = 1U;
    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &fixture.config,
                   &fixture.context,
                   TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   &invalid_owner,
                   &output) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONFIG_INVALID);
    TEST_CHECK(TestStableResult_IsZero(&output, sizeof(output)));

    invalid_owner.stable_sample_count = 0U;
    invalid_owner.last_sample_counter = UINT32_MAX;
    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &fixture.config,
                   &fixture.context,
                   TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   &invalid_owner,
                   &output) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONFIG_INVALID);
    TEST_CHECK(TestStableResult_IsZero(&output, sizeof(output)));

    TEST_CHECK(TestStableResult_PreparePostStopInitial(&fixture, 42U) == 0U);
    fixture.assembly.sensor.sample_counter = 43U;
    TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(TestStableResult_BuildObservedTransition(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &observed_transition) == 0U);
    owner_before = fixture.owner_state;
    binding_before = fixture.binding;
    input_before = input;
    observed_before = observed_transition;
    (void)memset(&consumption, 0xA5, sizeof(consumption));
    TEST_CHECK(SafetyStableResultCandidate_ConsumeTransition(
                   &fixture.config,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &fixture.binding,
                   &observed_transition,
                   &consumption) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INPUT_REJECTED);
    TEST_CHECK(TestStableResult_IsZero(&consumption, sizeof(consumption)));
    TEST_CHECK(memcmp(
                   &fixture.owner_state,
                   &owner_before,
                   sizeof(owner_before)) == 0);
    TEST_CHECK(memcmp(
                   &fixture.binding,
                   &binding_before,
                   sizeof(binding_before)) == 0);
    TEST_CHECK(memcmp(&input, &input_before, sizeof(input_before)) == 0);
    TEST_CHECK(memcmp(
                   &observed_transition,
                   &observed_before,
                   sizeof(observed_before)) == 0);

    TEST_CHECK(TestStableResult_PreparePostStopInitial(&fixture, 42U) == 0U);
    TestStableResult_EnablePostStop(&fixture);
    fixture.assembly.sensor.sample_counter = 42U;
    TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(TestStableResult_ExpectFailure(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   SAFETY_STABLE_RESULT_CANDIDATE_RESULT_SAMPLE_SEQUENCE_ERROR) ==
               0U);

    TEST_CHECK(TestStableResult_PreparePostStopInitial(&fixture, 42U) == 0U);
    TestStableResult_EnablePostStop(&fixture);
    fixture.assembly.sensor.sample_counter =
        42U + TEST_STABLE_RESULT_MAX_COUNTER_DELTA + 1U;
    TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(TestStableResult_ExpectFailure(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   SAFETY_STABLE_RESULT_CANDIDATE_RESULT_SAMPLE_SEQUENCE_ERROR) ==
               0U);
    return 0U;
}

/* 验证 N-1、N、N+1 只推进一次并选择同次输入内容。 */
static uint32_t TestStableResult_StableThreshold(void)
{
    TestStableResultFixture fixture;
    SafetyInputSnapshot input;
    TestStableResultAdvance advance;
    SafetyStableResultCandidateResult result;
    uint32_t index;
    uint32_t total_samples;

    TEST_CHECK(TestStableResult_Prepare(&fixture) == 0U);
    total_samples = fixture.config.stable_sample_count + 1U;
    for (index = 0U; index < total_samples; index++) {
        fixture.assembly.sensor.sample_counter = 41U + index;
        fixture.assembly.position.position_raw_count = 5000 + (int32_t)index;
        TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
                   SAFETY_INPUT_SNAPSHOT_RESULT_OK);
        (void)memset(&advance, 0xA5, sizeof(advance));
        result = TestStableResult_ConsumeAndCommit(
            &fixture, &input, TEST_STABLE_RESULT_NOW_MS, &advance);
        TEST_CHECK(advance.observed_transition.transition.current_state
                       .last_sample_counter ==
                   ((index == 0U) ? 0U : (40U + index)));
        TEST_CHECK(advance.observed_transition.transition.next_state
                       .last_sample_counter ==
                   input.sensor_sample_counter);
        TEST_CHECK(fixture.owner_state.last_sample_counter ==
                   input.sensor_sample_counter);
        TEST_CHECK(fixture.binding.last_consumed_sample_counter ==
                   input.sensor_sample_counter);
        if ((index + 1U) < fixture.config.stable_sample_count) {
            TEST_CHECK(result ==
                       SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);
            TEST_CHECK(TestStableResult_IsZero(
                &advance.content, sizeof(advance.content)));
            TEST_CHECK((fixture.binding.binding_flags &
                        SAFETY_STABLE_RESULT_CANDIDATE_BINDING_FLAG_CONTENT_SELECTED) ==
                       0U);
        } else {
            TEST_CHECK(result ==
                       SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONTENT_READY);
            TEST_CHECK(SafetyStableResultCandidate_ContentMatchesState(
                &fixture.config, &fixture.binding, &advance.content));
            TEST_CHECK(advance.content.closed_gate_epoch ==
                       fixture.binding.closed_gate_epoch);
            TEST_CHECK(advance.content.source_input.sensor_sample_counter ==
                       input.sensor_sample_counter);
            TEST_CHECK(advance.content.source_input.position_raw_count ==
                       input.position_raw_count);
        }
    }
    return 0U;
}

/* 执行一个单步控制向量并核对 canonical Step 的完整输出。 */
static uint32_t TestStableResult_RunControlVector(
    uint32_t frequency_hz_x1000,
    SafetyFixedFrequencyDirection active_direction,
    uint32_t active_speed_x100,
    SafetyFixedFrequencyAction expected_action,
    SafetyFixedFrequencyDirection expected_direction,
    uint32_t expected_speed_x100,
    int64_t expected_error_hz_x1000)
{
    TestStableResultFixture fixture;
    SafetyInputSnapshot input;
    TestStableResultAdvance advance;

    TEST_CHECK(TestStableResult_Prepare(&fixture) == 0U);
    fixture.assembly.sensor.frequency_hz_x1000 = frequency_hz_x1000;
    fixture.assembly.motion.actual_direction = active_direction;
    fixture.assembly.motion.actual_speed_x100 = active_speed_x100;
    TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(TestStableResult_ConsumeAndCommit(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &advance) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);
    TEST_CHECK(advance.observed_transition.transition.control.action ==
               expected_action);
    TEST_CHECK(advance.observed_transition.transition.control
                   .desired_direction ==
               expected_direction);
    TEST_CHECK(advance.observed_transition.transition.control
                   .requested_speed_x100 ==
               expected_speed_x100);
    TEST_CHECK(advance.observed_transition.transition.control
                   .frequency_error_hz_x1000 ==
               expected_error_hz_x1000);
    return 0U;
}

/* 验证 NONE、STOP、MOVE 以及最小、比例和最大速度均来自 canonical Step。 */
static uint32_t TestStableResult_ControlSemantics(void)
{
    TestStableResultFixture fixture;
    uint32_t target;
    uint32_t deadband;
    uint32_t full_scale;

    TEST_CHECK(TestStableResult_Prepare(&fixture) == 0U);
    target = fixture.config.target_frequency_hz_x1000;
    deadband = fixture.config.deadband_hz_x1000;
    full_scale = fixture.config.error_full_scale_hz_x1000;

    TEST_CHECK(TestStableResult_RunControlVector(
                   target,
                   SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED,
                   0U,
                   SAFETY_FIXED_FREQUENCY_ACTION_NONE,
                   SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED,
                   0U,
                   0LL) == 0U);
    TEST_CHECK(TestStableResult_RunControlVector(
                   target,
                   SAFETY_FIXED_FREQUENCY_DIRECTION_UP,
                   50U,
                   SAFETY_FIXED_FREQUENCY_ACTION_STOP,
                   SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED,
                   0U,
                   0LL) == 0U);
    TEST_CHECK(TestStableResult_RunControlVector(
                   target + deadband + 1U,
                   SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED,
                   0U,
                   SAFETY_FIXED_FREQUENCY_ACTION_MOVE,
                   SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN,
                   fixture.config.motion_command_min_raw,
                   (int64_t)deadband + 1LL) == 0U);
    TEST_CHECK(TestStableResult_RunControlVector(
                   target + deadband + (full_scale / 2U),
                   SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED,
                   0U,
                   SAFETY_FIXED_FREQUENCY_ACTION_MOVE,
                   SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN,
                   105U,
                   (int64_t)deadband + (int64_t)(full_scale / 2U)) == 0U);
    TEST_CHECK(TestStableResult_RunControlVector(
                   target - deadband - full_scale,
                   SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED,
                   0U,
                   SAFETY_FIXED_FREQUENCY_ACTION_MOVE,
                   SAFETY_FIXED_FREQUENCY_DIRECTION_UP,
                   fixture.config.motion_command_max_raw,
                   0LL - (int64_t)deadband - (int64_t)full_scale) == 0U);
    TEST_CHECK(TestStableResult_RunControlVector(
                   target + deadband + 1U,
                   SAFETY_FIXED_FREQUENCY_DIRECTION_UP,
                   50U,
                   SAFETY_FIXED_FREQUENCY_ACTION_STOP,
                   SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN,
                   0U,
                   (int64_t)deadband + 1LL) == 0U);
    return 0U;
}

/* 验证离带立即撤销有效结果，重新停稳后必须重新累计完整 N 个样本。 */
static uint32_t TestStableResult_OffBandRevocationAndRebuild(void)
{
    TestStableResultFixture fixture;
    SafetyInputSnapshot input;
    TestStableResultAdvance advance;
    uint32_t index;

    TEST_CHECK(TestStableResult_Prepare(&fixture) == 0U);
    for (index = 0U; index < fixture.config.stable_sample_count; index++) {
        fixture.assembly.sensor.sample_counter = 41U + index;
        TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
                   SAFETY_INPUT_SNAPSHOT_RESULT_OK);
        TEST_CHECK(TestStableResult_ConsumeAndCommit(
                       &fixture,
                       &input,
                       TEST_STABLE_RESULT_NOW_MS,
                       &advance) ==
                   (((index + 1U) == fixture.config.stable_sample_count) ?
                    SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONTENT_READY :
                    SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT));
    }
    TEST_CHECK(fixture.owner_state.result_valid == 1U);

    fixture.assembly.sensor.sample_counter++;
    fixture.assembly.sensor.frequency_hz_x1000 =
        fixture.config.target_frequency_hz_x1000 +
        fixture.config.deadband_hz_x1000 + 1U;
    TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(TestStableResult_ConsumeAndCommit(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &advance) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);
    TEST_CHECK(advance.observed_transition.transition.control.action ==
               SAFETY_FIXED_FREQUENCY_ACTION_MOVE);
    TEST_CHECK(fixture.owner_state.stable_sample_count == 0U);
    TEST_CHECK(fixture.owner_state.result_valid == 0U);
    TEST_CHECK(TestStableResult_IsZero(
        &advance.content, sizeof(advance.content)));

    fixture.assembly.sensor.frequency_hz_x1000 =
        fixture.config.target_frequency_hz_x1000;
    for (index = 0U; index < fixture.config.stable_sample_count; index++) {
        fixture.assembly.sensor.sample_counter++;
        TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
                   SAFETY_INPUT_SNAPSHOT_RESULT_OK);
        TEST_CHECK(TestStableResult_ConsumeAndCommit(
                       &fixture,
                       &input,
                       TEST_STABLE_RESULT_NOW_MS,
                       &advance) ==
                   (((index + 1U) == fixture.config.stable_sample_count) ?
                    SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONTENT_READY :
                    SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT));
    }
    TEST_CHECK(fixture.owner_state.result_valid == 1U);
    return 0U;
}

/* 验证重复、倒退、最大增量、超增量、回绕和保留计数失败关闭。 */
static uint32_t TestStableResult_CounterBoundaries(void)
{
    TestStableResultFixture fixture;
    SafetyInputSnapshot input;
    TestStableResultAdvance advance;

    TEST_CHECK(TestStableResult_Prepare(&fixture) == 0U);
    TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(TestStableResult_ConsumeAndCommit(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &advance) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);
    TEST_CHECK(TestStableResult_ExpectFailure(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   SAFETY_STABLE_RESULT_CANDIDATE_RESULT_SAMPLE_SEQUENCE_ERROR) ==
               0U);

    fixture.assembly.sensor.sample_counter = 40U;
    TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(TestStableResult_ExpectFailure(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   SAFETY_STABLE_RESULT_CANDIDATE_RESULT_SAMPLE_SEQUENCE_ERROR) ==
               0U);

    fixture.assembly.sensor.sample_counter = 45U;
    TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(TestStableResult_ConsumeAndCommit(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &advance) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);

    TEST_CHECK(TestStableResult_Prepare(&fixture) == 0U);
    TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(TestStableResult_ConsumeAndCommit(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &advance) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);
    fixture.assembly.sensor.sample_counter = 46U;
    TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(TestStableResult_ExpectFailure(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   SAFETY_STABLE_RESULT_CANDIDATE_RESULT_SAMPLE_SEQUENCE_ERROR) ==
               0U);

    TEST_CHECK(TestStableResult_Prepare(&fixture) == 0U);
    fixture.assembly.sensor.sample_counter = UINT32_MAX - 1U;
    TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(TestStableResult_ConsumeAndCommit(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &advance) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);
    fixture.assembly.sensor.sample_counter = 1U;
    TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(TestStableResult_ExpectFailure(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   SAFETY_STABLE_RESULT_CANDIDATE_RESULT_SAMPLE_SEQUENCE_ERROR) ==
               0U);

    TEST_CHECK(TestStableResult_Prepare(&fixture) == 0U);
    TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    input.sensor_sample_counter = 0U;
    TEST_CHECK(TestStableResult_ExpectFailure(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INPUT_REJECTED) == 0U);
    TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    input.sensor_sample_counter = UINT32_MAX;
    TEST_CHECK(TestStableResult_ExpectFailure(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INPUT_REJECTED) == 0U);

    return 0U;
}

/* 验证完整上下文、时钟回拨和半开消费期限。 */
static uint32_t TestStableResult_ContextAndDeadline(void)
{
    TestStableResultFixture fixture;
    SafetyInputSnapshot input;
    TestStableResultAdvance advance;

    TEST_CHECK(TestStableResult_Prepare(&fixture) == 0U);
    TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(TestStableResult_ExpectFailure(
                   &fixture,
                   &input,
                   UINT64_C(1099),
                   SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INPUT_REJECTED) == 0U);
    TEST_CHECK(TestStableResult_ExpectFailure(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_DEADLINE_MS,
                   SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INPUT_REJECTED) == 0U);
    TEST_CHECK(TestStableResult_ExpectFailure(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_DEADLINE_MS + UINT64_C(1),
                   SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INPUT_REJECTED) == 0U);
    TEST_CHECK(TestStableResult_ConsumeAndCommit(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_DEADLINE_MS - UINT64_C(1),
                   &advance) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);

    TEST_CHECK(TestStableResult_Prepare(&fixture) == 0U);
    fixture.assembly.context.safety_session_epoch_id++;
    fixture.assembly.sensor.capture_epoch_id =
        fixture.assembly.context.safety_session_epoch_id;
    fixture.assembly.position.capture_epoch_id =
        fixture.assembly.context.safety_session_epoch_id;
    fixture.assembly.motion.capture_epoch_id =
        fixture.assembly.context.safety_session_epoch_id;
    fixture.assembly.context.config_generation =
        fixture.config.source_param_generation;
    fixture.assembly.context.config_crc32c = fixture.config.config_crc32c;
    TEST_CHECK(SafetyInputSnapshot_Build(&fixture.assembly, &input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(TestStableResult_ExpectFailure(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INPUT_REJECTED) == 0U);

    TEST_CHECK(TestStableResult_Prepare(&fixture) == 0U);
    fixture.context.consume_deadline_ms = UINT64_MAX;
    (void)memset(&fixture.binding, 0xA5, sizeof(fixture.binding));
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &fixture.config,
                   &fixture.context,
                   TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   &fixture.owner_state,
                   &fixture.binding) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONFIG_INVALID);
    TEST_CHECK(TestStableResult_IsZero(
        &fixture.binding, sizeof(fixture.binding)));
    return 0U;
}

/* 验证 post-stop 有无、半开期限以及六字段冻结后的替换拒绝。 */
static uint32_t TestStableResult_PostStopBoundaries(void)
{
    TestStableResultFixture fixture;
    SafetyInputSnapshot input;
    TestStableResultAdvance advance;
    uint32_t mutation;

    TEST_CHECK(TestStableResult_Prepare(&fixture) == 0U);
    TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(TestStableResult_ConsumeAndCommit(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &advance) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);
    TEST_CHECK(fixture.binding.post_stop_required == 0U);

    TEST_CHECK(TestStableResult_Prepare(&fixture) == 0U);
    TestStableResult_EnablePostStop(&fixture);
    TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(TestStableResult_ExpectFailure(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_POST_STOP_DEADLINE_MS,
                   SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INPUT_REJECTED) == 0U);
    TEST_CHECK(TestStableResult_ExpectFailure(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_POST_STOP_DEADLINE_MS + UINT64_C(1),
                   SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INPUT_REJECTED) == 0U);
    TEST_CHECK(TestStableResult_ConsumeAndCommit(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_POST_STOP_DEADLINE_MS - UINT64_C(1),
                   &advance) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);
    TEST_CHECK(fixture.binding.post_stop_required == 1U);
    TEST_CHECK(fixture.binding.post_stop_counter_present == 1U);

    for (mutation = 0U; mutation < 6U; mutation++) {
        TEST_CHECK(TestStableResult_Prepare(&fixture) == 0U);
        TestStableResult_EnablePostStop(&fixture);
        TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
                   SAFETY_INPUT_SNAPSHOT_RESULT_OK);
        TEST_CHECK(TestStableResult_ConsumeAndCommit(
                       &fixture,
                       &input,
                       TEST_STABLE_RESULT_NOW_MS,
                       &advance) ==
                   SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);
        fixture.assembly.sensor.sample_counter++;
        switch (mutation) {
            case 0U:
                (void)memset(
                    &fixture.assembly.context.post_stop,
                    0,
                    sizeof(fixture.assembly.context.post_stop));
                break;
            case 1U:
                fixture.assembly.context.post_stop.counter_present = 0U;
                fixture.assembly.context.post_stop.barrier_sample_counter = 0U;
                break;
            case 2U:
                fixture.assembly.context.post_stop.barrier_sample_counter--;
                break;
            case 3U:
                fixture.assembly.context.post_stop.stop_receipt_tag++;
                break;
            case 4U:
                fixture.assembly.context.post_stop.stop_confirmed_at_ms--;
                break;
            default:
                fixture.assembly.context.post_stop.input_deadline_ms--;
                break;
        }
        TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
                   SAFETY_INPUT_SNAPSHOT_RESULT_OK);
        TEST_CHECK(TestStableResult_ExpectFailure(
                       &fixture,
                       &input,
                       TEST_STABLE_RESULT_NOW_MS,
                       SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INPUT_REJECTED) ==
                   0U);
    }
    return 0U;
}

/* 验证同一算法投影的多份合法完整快照只能与各自内容成对。 */
static uint32_t TestStableResult_FullSnapshotForkBinding(void)
{
    TestStableResultFixture fixture;
    TestStableResultFixture branches[4];
    SafetyInputSnapshot input;
    SafetyInputSnapshot branch_inputs[4];
    TestStableResultAdvance prefix_advance;
    TestStableResultAdvance advances[4];
    SafetyStableResultCandidateConsumption consumption;
    uint32_t index;
    uint32_t other;

    TEST_CHECK(TestStableResult_Prepare(&fixture) == 0U);
    for (index = 0U; index < 2U; index++) {
        fixture.assembly.sensor.sample_counter = 41U + index;
        TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
                   SAFETY_INPUT_SNAPSHOT_RESULT_OK);
        TEST_CHECK(TestStableResult_ConsumeAndCommit(
                       &fixture,
                       &input,
                       TEST_STABLE_RESULT_NOW_MS,
                       &prefix_advance) ==
                   SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);
    }
    for (index = 0U; index < 4U; index++) {
        branches[index] = fixture;
        branches[index].assembly.sensor.sample_counter = 43U;
    }
    branches[1].assembly.position.position_raw_count++;
    branches[2].assembly.position.value_receipt_tag++;
    branches[2].assembly.position.capture_time_ms--;
    branches[3].assembly.motion.fact_receipt_tag++;
    branches[3].assembly.motion.accepted_action_receipt_tag++;
    branches[3].assembly.motion.applied_action_receipt_tag++;

    for (index = 0U; index < 4U; index++) {
        TEST_CHECK(TestStableResult_BuildInput(
                       &branches[index], &branch_inputs[index]) ==
                   SAFETY_INPUT_SNAPSHOT_RESULT_OK);
        TEST_CHECK(TestStableResult_ConsumeAndCommit(
                       &branches[index],
                       &branch_inputs[index],
                       TEST_STABLE_RESULT_NOW_MS,
                       &advances[index]) ==
                   SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONTENT_READY);
        TEST_CHECK(SafetyStableResultCandidate_ContentMatchesState(
            &branches[index].config,
            &advances[index].next_binding,
            &advances[index].content));
    }
    for (index = 0U; index < 4U; index++) {
        for (other = 0U; other < 4U; other++) {
            if (index != other) {
                TEST_CHECK(!SafetyStableResultCandidate_ContentMatchesState(
                    &fixture.config,
                    &advances[index].next_binding,
                    &advances[other].content));
                (void)memset(&consumption, 0xA5, sizeof(consumption));
                TEST_CHECK(SafetyStableResultCandidate_ConsumeTransition(
                               &fixture.config,
                               &branch_inputs[other],
                               TEST_STABLE_RESULT_NOW_MS,
                               &fixture.binding,
                               &advances[index].observed_transition,
                               &consumption) ==
                           SAFETY_STABLE_RESULT_CANDIDATE_RESULT_TRANSITION_INVALID);
                TEST_CHECK(TestStableResult_IsZero(
                    &consumption, sizeof(consumption)));
            }
        }
    }
    TEST_CHECK(advances[0].observed_transition.transition.input
                   .current_frequency_hz_x1000 ==
               advances[1].observed_transition.transition.input
                   .current_frequency_hz_x1000);
    TEST_CHECK(advances[0].observed_transition.transition.input.sample_counter ==
               advances[3].observed_transition.transition.input.sample_counter);
    TEST_CHECK(advances[0].content.source_input.position_raw_count !=
               advances[1].content.source_input.position_raw_count);
    TEST_CHECK(advances[0].content.source_input.position_value_receipt_tag !=
               advances[2].content.source_input.position_value_receipt_tag);
    TEST_CHECK(advances[0].content.source_input.position_capture_time_ms !=
               advances[2].content.source_input.position_capture_time_ms);
    TEST_CHECK(advances[0].content.source_input.motion_fact_receipt_tag !=
               advances[3].content.source_input.motion_fact_receipt_tag);
    return 0U;
}

/* 验证配置、输入、绑定和转换篡改均清空输出且不提交状态。 */
static uint32_t TestStableResult_FailureClearingAndIntegrity(void)
{
    TestStableResultFixture fixture;
    SafetyInputSnapshot input;
    SafetyConfigSnapshot bad_config;
    SafetyStableResultCandidateState bad_binding;
    SafetyStableResultCandidateObservedTransition observed_transition;
    SafetyStableResultCandidateObservedTransition bad_observed_transition;
    SafetyFixedFrequencyTransition bad_transition;
    SafetyStableResultCandidateConsumption consumption;
    SafetyFixedFrequencyState owner_before;
    SafetyStableResultCandidateState binding_before;

    TEST_CHECK(TestStableResult_Prepare(&fixture) == 0U);
    TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(TestStableResult_BuildObservedTransition(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &observed_transition) == 0U);
    owner_before = fixture.owner_state;
    binding_before = fixture.binding;

    (void)memset(&consumption, 0xA5, sizeof(consumption));
    TEST_CHECK(SafetyStableResultCandidate_ConsumeTransition(
                   &fixture.config,
                   NULL,
                   TEST_STABLE_RESULT_NOW_MS,
                   &fixture.binding,
                   &observed_transition,
                   &consumption) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestStableResult_IsZero(
        &consumption, sizeof(consumption)));

    bad_config = fixture.config;
    bad_config.config_crc32c ^= 1U;
    (void)memset(&consumption, 0xA5, sizeof(consumption));
    TEST_CHECK(SafetyStableResultCandidate_ConsumeTransition(
                   &bad_config,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &fixture.binding,
                   &observed_transition,
                   &consumption) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONFIG_INVALID);
    TEST_CHECK(TestStableResult_IsZero(
        &consumption, sizeof(consumption)));

    bad_binding = fixture.binding;
    bad_binding.state_crc32c ^= 1U;
    (void)memset(&consumption, 0xA5, sizeof(consumption));
    TEST_CHECK(SafetyStableResultCandidate_ConsumeTransition(
                   &fixture.config,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &bad_binding,
                   &observed_transition,
                   &consumption) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_STATE_INVALID);
    TEST_CHECK(TestStableResult_IsZero(
        &consumption, sizeof(consumption)));

    bad_transition = observed_transition.transition;
    bad_transition.current_state.last_sample_counter = 1U;
    bad_transition.current_state.sample_seen = 1U;
    TEST_CHECK(TestStableResult_ExpectTransitionFailure(
                   &fixture,
                   &input,
                   &bad_transition,
                   SAFETY_STABLE_RESULT_CANDIDATE_RESULT_STATE_INVALID) == 0U);

    bad_transition = observed_transition.transition;
    bad_transition.input.current_frequency_hz_x1000++;
    TEST_CHECK(TestStableResult_ExpectTransitionFailure(
                   &fixture,
                   &input,
                   &bad_transition,
                   SAFETY_STABLE_RESULT_CANDIDATE_RESULT_TRANSITION_INVALID) ==
               0U);

    bad_transition = observed_transition.transition;
    bad_transition.next_state.last_sample_counter++;
    TEST_CHECK(TestStableResult_ExpectTransitionFailure(
                   &fixture,
                   &input,
                   &bad_transition,
                   SAFETY_STABLE_RESULT_CANDIDATE_RESULT_TRANSITION_INVALID) ==
               0U);

    bad_transition = observed_transition.transition;
    bad_transition.control.frequency_error_hz_x1000++;
    TEST_CHECK(TestStableResult_ExpectTransitionFailure(
                   &fixture,
                   &input,
                   &bad_transition,
                   SAFETY_STABLE_RESULT_CANDIDATE_RESULT_TRANSITION_INVALID) ==
               0U);

    bad_observed_transition = observed_transition;
    bad_observed_transition.source_input_content_crc32c ^= 1U;
    (void)memset(&consumption, 0xA5, sizeof(consumption));
    TEST_CHECK(SafetyStableResultCandidate_ConsumeTransition(
                   &fixture.config,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &fixture.binding,
                   &bad_observed_transition,
                   &consumption) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_TRANSITION_INVALID);
    TEST_CHECK(TestStableResult_IsZero(
        &consumption, sizeof(consumption)));

    input.content_crc32c ^= 1U;
    TEST_CHECK(TestStableResult_ExpectFailure(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INPUT_REJECTED) == 0U);
    TEST_CHECK(memcmp(
                   &fixture.owner_state,
                   &owner_before,
                   sizeof(owner_before)) == 0);
    TEST_CHECK(memcmp(
                   &fixture.binding,
                   &binding_before,
                   sizeof(binding_before)) == 0);
    TEST_CHECK(SafetyStableResultCandidate_ConsumeTransition(
                   &fixture.config,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &fixture.binding,
                   &observed_transition,
                   NULL) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    return 0U;
}

/* 验证自洽但不符合方式 5 规范算法的转换不能选择稳定内容。 */
static uint32_t TestStableResult_NonCanonicalTransitionRejected(void)
{
    TestStableResultFixture fixture;
    SafetyInputSnapshot input;
    TestStableResultAdvance advance;
    SafetyStableResultCandidateObservedTransition observed_transition;
    SafetyFixedFrequencyTransition forged_transition;
    uint32_t sample_counter;

    TEST_CHECK(TestStableResult_Prepare(&fixture) == 0U);
    for (sample_counter = 41U; sample_counter <= 42U; sample_counter++) {
        fixture.assembly.sensor.sample_counter = sample_counter;
        TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
                   SAFETY_INPUT_SNAPSHOT_RESULT_OK);
        TEST_CHECK(TestStableResult_ConsumeAndCommit(
                       &fixture,
                       &input,
                       TEST_STABLE_RESULT_NOW_MS,
                       &advance) ==
                   SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);
    }

    fixture.assembly.sensor.sample_counter = 43U;
    fixture.assembly.sensor.frequency_hz_x1000 =
        fixture.config.target_frequency_hz_x1000 +
        fixture.config.deadband_hz_x1000 + 1U;
    TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(TestStableResult_BuildObservedTransition(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &observed_transition) == 0U);

    forged_transition = observed_transition.transition;
    forged_transition.control.inside_deadband = 1U;
    forged_transition.control.desired_direction =
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    forged_transition.control.requested_speed_x100 = 0U;
    forged_transition.control.action = SAFETY_FIXED_FREQUENCY_ACTION_NONE;
    forged_transition.next_state.stable_sample_count =
        fixture.config.stable_sample_count;
    forged_transition.next_state.result_valid = 1U;
    forged_transition.control.stable_sample_count =
        fixture.config.stable_sample_count;
    forged_transition.control.result_valid = 1U;
    TEST_CHECK(TestStableResult_ExpectTransitionFailure(
                   &fixture,
                   &input,
                   &forged_transition,
                   SAFETY_STABLE_RESULT_CANDIDATE_RESULT_TRANSITION_INVALID) ==
               0U);

    forged_transition = observed_transition.transition;
    forged_transition.control.desired_direction =
        SAFETY_FIXED_FREQUENCY_DIRECTION_UP;
    TEST_CHECK(TestStableResult_ExpectTransitionFailure(
                   &fixture,
                   &input,
                   &forged_transition,
                   SAFETY_STABLE_RESULT_CANDIDATE_RESULT_TRANSITION_INVALID) ==
               0U);

    forged_transition = observed_transition.transition;
    forged_transition.control.requested_speed_x100++;
    TEST_CHECK(TestStableResult_ExpectTransitionFailure(
                   &fixture,
                   &input,
                   &forged_transition,
                   SAFETY_STABLE_RESULT_CANDIDATE_RESULT_TRANSITION_INVALID) ==
               0U);
    return 0U;
}

/* 验证初始化输出与三个输入重叠时先失败关闭，紧邻对象仍可成功。 */
static uint32_t TestStableResult_InitOutputAliasRejected(void)
{
    typedef union {
        SafetyStableResultCandidateState output;
        SafetyConfigSnapshot config;
        SafetyFixedFrequencyInputProjectionContext context;
        SafetyFixedFrequencyState owner;
        struct {
            uint64_t prefix;
            SafetyConfigSnapshot value;
        } shifted_config;
        struct {
            uint64_t prefix;
            SafetyFixedFrequencyInputProjectionContext value;
        } shifted_context;
        struct {
            uint64_t prefix;
            SafetyFixedFrequencyState value;
        } shifted_owner;
        struct {
            uint64_t prefix;
            SafetyStableResultCandidateState value;
        } shifted_output;
        uint64_t alignment;
    } TestStableResultInitAliasArena;
    typedef union {
        struct {
            SafetyStableResultCandidateState output;
            SafetyConfigSnapshot config;
        } output_then_config;
        struct {
            uint32_t prefix;
            SafetyConfigSnapshot config;
            SafetyStableResultCandidateState output;
        } config_then_output;
        struct {
            SafetyStableResultCandidateState output;
            SafetyFixedFrequencyInputProjectionContext context;
        } output_then_context;
        struct {
            SafetyFixedFrequencyInputProjectionContext context;
            SafetyStableResultCandidateState output;
        } context_then_output;
        struct {
            SafetyStableResultCandidateState output;
            SafetyFixedFrequencyState owner;
        } output_then_owner;
        struct {
            uint32_t prefix;
            SafetyFixedFrequencyState owner;
            SafetyStableResultCandidateState output;
        } owner_then_output;
        uint64_t alignment;
    } TestStableResultInitAdjacencyArena;
    _Static_assert(
        offsetof(TestStableResultInitAliasArena, shifted_config.value) > 0U,
        "shifted init config must start inside the output object");
    _Static_assert(
        offsetof(TestStableResultInitAliasArena, shifted_config.value) <
            sizeof(SafetyStableResultCandidateState),
        "shifted init config must overlap the output object");
    _Static_assert(
        offsetof(TestStableResultInitAliasArena, shifted_context.value) > 0U,
        "shifted init context must start inside the output object");
    _Static_assert(
        offsetof(TestStableResultInitAliasArena, shifted_context.value) <
            sizeof(SafetyStableResultCandidateState),
        "shifted init context must overlap the output object");
    _Static_assert(
        offsetof(TestStableResultInitAliasArena, shifted_owner.value) > 0U,
        "shifted init owner must start inside the output object");
    _Static_assert(
        offsetof(TestStableResultInitAliasArena, shifted_owner.value) <
            sizeof(SafetyStableResultCandidateState),
        "shifted init owner must overlap the output object");
    _Static_assert(
        offsetof(TestStableResultInitAliasArena, shifted_output.value) > 0U,
        "shifted init output must start inside each input object");
    _Static_assert(
        offsetof(TestStableResultInitAliasArena, shifted_output.value) <
            sizeof(SafetyConfigSnapshot),
        "shifted init output must overlap the config object");
    _Static_assert(
        offsetof(TestStableResultInitAliasArena, shifted_output.value) <
            sizeof(SafetyFixedFrequencyInputProjectionContext),
        "shifted init output must overlap the context object");
    _Static_assert(
        offsetof(TestStableResultInitAliasArena, shifted_output.value) <
            sizeof(SafetyFixedFrequencyState),
        "shifted init output must overlap the owner object");
    _Static_assert(
        offsetof(TestStableResultInitAdjacencyArena,
                 output_then_config.config) ==
            sizeof(SafetyStableResultCandidateState),
        "output and following config must be tightly adjacent");
    _Static_assert(
        offsetof(TestStableResultInitAdjacencyArena,
                 config_then_output.output) ==
            (offsetof(TestStableResultInitAdjacencyArena,
                      config_then_output.config) +
             sizeof(SafetyConfigSnapshot)),
        "config and following output must be tightly adjacent");
    _Static_assert(
        offsetof(TestStableResultInitAdjacencyArena,
                 output_then_context.context) ==
            sizeof(SafetyStableResultCandidateState),
        "output and following context must be tightly adjacent");
    _Static_assert(
        offsetof(TestStableResultInitAdjacencyArena,
                 context_then_output.output) ==
            sizeof(SafetyFixedFrequencyInputProjectionContext),
        "context and following output must be tightly adjacent");
    _Static_assert(
        offsetof(TestStableResultInitAdjacencyArena,
                 output_then_owner.owner) ==
            sizeof(SafetyStableResultCandidateState),
        "output and following owner must be tightly adjacent");
    _Static_assert(
        offsetof(TestStableResultInitAdjacencyArena,
                 owner_then_output.output) ==
            (offsetof(TestStableResultInitAdjacencyArena,
                      owner_then_output.owner) +
             sizeof(SafetyFixedFrequencyState)),
        "owner and following output must be tightly adjacent");
    TestStableResultFixture fixture;
    TestStableResultInitAliasArena alias;
    TestStableResultInitAliasArena alias_before;
    TestStableResultInitAdjacencyArena adjacent;
    uint32_t rejected_layout_mask = 0U;
    uint32_t null_overlap_mask = 0U;
    uint32_t adjacency_mask = 0U;

    TEST_CHECK(TestStableResult_Prepare(&fixture) == 0U);

    (void)memset(&alias, 0xA5, sizeof(alias));
    alias.config = fixture.config;
    (void)memcpy(&alias_before, &alias, sizeof(alias_before));
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &alias.config,
                   &fixture.context,
                   TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   &fixture.owner_state,
                   &alias.output) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&alias, &alias_before, sizeof(alias)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 0U;

    (void)memset(&alias, 0xA5, sizeof(alias));
    alias.context = fixture.context;
    (void)memcpy(&alias_before, &alias, sizeof(alias_before));
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &fixture.config,
                   &alias.context,
                   TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   &fixture.owner_state,
                   &alias.output) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&alias, &alias_before, sizeof(alias)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 1U;

    (void)memset(&alias, 0xA5, sizeof(alias));
    alias.owner = fixture.owner_state;
    (void)memcpy(&alias_before, &alias, sizeof(alias_before));
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &fixture.config,
                   &fixture.context,
                   TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   &alias.owner,
                   &alias.output) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&alias, &alias_before, sizeof(alias)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 2U;

    (void)memset(&alias, 0xA5, sizeof(alias));
    alias.shifted_config.value = fixture.config;
    (void)memcpy(&alias_before, &alias, sizeof(alias_before));
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &alias.shifted_config.value,
                   &fixture.context,
                   TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   &fixture.owner_state,
                   &alias.output) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&alias, &alias_before, sizeof(alias)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 3U;

    (void)memset(&alias, 0xA5, sizeof(alias));
    alias.shifted_context.value = fixture.context;
    (void)memcpy(&alias_before, &alias, sizeof(alias_before));
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &fixture.config,
                   &alias.shifted_context.value,
                   TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   &fixture.owner_state,
                   &alias.output) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&alias, &alias_before, sizeof(alias)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 4U;

    (void)memset(&alias, 0xA5, sizeof(alias));
    alias.shifted_owner.value = fixture.owner_state;
    (void)memcpy(&alias_before, &alias, sizeof(alias_before));
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &fixture.config,
                   &fixture.context,
                   TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   &alias.shifted_owner.value,
                   &alias.output) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&alias, &alias_before, sizeof(alias)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 5U;

    (void)memset(&alias, 0xA5, sizeof(alias));
    alias.config = fixture.config;
    (void)memcpy(&alias_before, &alias, sizeof(alias_before));
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &alias.config,
                   &fixture.context,
                   TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   &fixture.owner_state,
                   &alias.shifted_output.value) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&alias, &alias_before, sizeof(alias)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 6U;

    (void)memset(&alias, 0xA5, sizeof(alias));
    alias.context = fixture.context;
    (void)memcpy(&alias_before, &alias, sizeof(alias_before));
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &fixture.config,
                   &alias.context,
                   TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   &fixture.owner_state,
                   &alias.shifted_output.value) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&alias, &alias_before, sizeof(alias)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 7U;

    (void)memset(&alias, 0xA5, sizeof(alias));
    alias.owner = fixture.owner_state;
    (void)memcpy(&alias_before, &alias, sizeof(alias_before));
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &fixture.config,
                   &fixture.context,
                   TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   &alias.owner,
                   &alias.shifted_output.value) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&alias, &alias_before, sizeof(alias)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 8U;
    TEST_CHECK(rejected_layout_mask == UINT32_C(0x1FF));

    (void)memset(&alias, 0xA5, sizeof(alias));
    alias.context = fixture.context;
    (void)memcpy(&alias_before, &alias, sizeof(alias_before));
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   NULL,
                   &alias.context,
                   TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   &fixture.owner_state,
                   &alias.output) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&alias, &alias_before, sizeof(alias)) == 0);
    null_overlap_mask |= UINT32_C(1) << 0U;

    (void)memset(&alias, 0xA5, sizeof(alias));
    alias.owner = fixture.owner_state;
    (void)memcpy(&alias_before, &alias, sizeof(alias_before));
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &fixture.config,
                   NULL,
                   TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   &alias.owner,
                   &alias.output) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&alias, &alias_before, sizeof(alias)) == 0);
    null_overlap_mask |= UINT32_C(1) << 1U;

    (void)memset(&alias, 0xA5, sizeof(alias));
    alias.config = fixture.config;
    (void)memcpy(&alias_before, &alias, sizeof(alias_before));
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &alias.config,
                   &fixture.context,
                   TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   NULL,
                   &alias.output) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&alias, &alias_before, sizeof(alias)) == 0);
    null_overlap_mask |= UINT32_C(1) << 2U;
    TEST_CHECK(null_overlap_mask == UINT32_C(0x7));

    (void)memset(&adjacent, 0xA5, sizeof(adjacent));
    adjacent.output_then_config.config = fixture.config;
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &adjacent.output_then_config.config,
                   &fixture.context,
                   TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   &fixture.owner_state,
                   &adjacent.output_then_config.output) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);
    TEST_CHECK(memcmp(&adjacent.output_then_config.config,
                      &fixture.config,
                      sizeof(fixture.config)) == 0);
    TEST_CHECK(SafetyStableResultCandidate_IsValid(
        &adjacent.output_then_config.config,
        &adjacent.output_then_config.output));
    adjacency_mask |= UINT32_C(1) << 0U;

    (void)memset(&adjacent, 0xA5, sizeof(adjacent));
    adjacent.config_then_output.config = fixture.config;
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &adjacent.config_then_output.config,
                   &fixture.context,
                   TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   &fixture.owner_state,
                   &adjacent.config_then_output.output) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);
    TEST_CHECK(memcmp(&adjacent.config_then_output.config,
                      &fixture.config,
                      sizeof(fixture.config)) == 0);
    TEST_CHECK(SafetyStableResultCandidate_IsValid(
        &adjacent.config_then_output.config,
        &adjacent.config_then_output.output));
    adjacency_mask |= UINT32_C(1) << 1U;

    (void)memset(&adjacent, 0xA5, sizeof(adjacent));
    adjacent.output_then_context.context = fixture.context;
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &fixture.config,
                   &adjacent.output_then_context.context,
                   TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   &fixture.owner_state,
                   &adjacent.output_then_context.output) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);
    TEST_CHECK(memcmp(&adjacent.output_then_context.context,
                      &fixture.context,
                      sizeof(fixture.context)) == 0);
    TEST_CHECK(SafetyStableResultCandidate_IsValid(
        &fixture.config, &adjacent.output_then_context.output));
    adjacency_mask |= UINT32_C(1) << 2U;

    (void)memset(&adjacent, 0xA5, sizeof(adjacent));
    adjacent.context_then_output.context = fixture.context;
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &fixture.config,
                   &adjacent.context_then_output.context,
                   TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   &fixture.owner_state,
                   &adjacent.context_then_output.output) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);
    TEST_CHECK(memcmp(&adjacent.context_then_output.context,
                      &fixture.context,
                      sizeof(fixture.context)) == 0);
    TEST_CHECK(SafetyStableResultCandidate_IsValid(
        &fixture.config, &adjacent.context_then_output.output));
    adjacency_mask |= UINT32_C(1) << 3U;

    (void)memset(&adjacent, 0xA5, sizeof(adjacent));
    adjacent.output_then_owner.owner = fixture.owner_state;
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &fixture.config,
                   &fixture.context,
                   TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   &adjacent.output_then_owner.owner,
                   &adjacent.output_then_owner.output) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);
    TEST_CHECK(memcmp(&adjacent.output_then_owner.owner,
                      &fixture.owner_state,
                      sizeof(fixture.owner_state)) == 0);
    TEST_CHECK(SafetyStableResultCandidate_IsValid(
        &fixture.config, &adjacent.output_then_owner.output));
    adjacency_mask |= UINT32_C(1) << 4U;

    (void)memset(&adjacent, 0xA5, sizeof(adjacent));
    adjacent.owner_then_output.owner = fixture.owner_state;
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &fixture.config,
                   &fixture.context,
                   TEST_STABLE_RESULT_CLOSED_GATE_EPOCH,
                   TEST_STABLE_RESULT_MAX_COUNTER_DELTA,
                   &adjacent.owner_then_output.owner,
                   &adjacent.owner_then_output.output) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);
    TEST_CHECK(memcmp(&adjacent.owner_then_output.owner,
                      &fixture.owner_state,
                      sizeof(fixture.owner_state)) == 0);
    TEST_CHECK(SafetyStableResultCandidate_IsValid(
        &fixture.config, &adjacent.owner_then_output.output));
    adjacency_mask |= UINT32_C(1) << 5U;
    TEST_CHECK(adjacency_mask == UINT32_C(0x3F));
    return 0U;
}

/* 验证聚合输出与四个指针输入 exact 或 partial 重叠时均失败关闭。 */
static uint32_t TestStableResult_OutputAliasRejected(void)
{
    typedef union {
        SafetyStableResultCandidateConsumption consumption;
        SafetyConfigSnapshot config;
        SafetyInputSnapshot input;
        SafetyStableResultCandidateState binding;
        SafetyStableResultCandidateObservedTransition transition;
        struct {
            uint64_t prefix;
            SafetyConfigSnapshot value;
            uint8_t tail[sizeof(SafetyStableResultCandidateConsumption)];
        } shifted_config;
        struct {
            uint64_t prefix;
            SafetyInputSnapshot value;
            uint8_t tail[sizeof(SafetyStableResultCandidateConsumption)];
        } shifted_input;
        struct {
            uint64_t prefix;
            SafetyStableResultCandidateState value;
            uint8_t tail[sizeof(SafetyStableResultCandidateConsumption)];
        } shifted_binding;
        struct {
            uint64_t prefix;
            SafetyStableResultCandidateObservedTransition value;
            uint8_t tail[sizeof(SafetyStableResultCandidateConsumption)];
        } shifted_transition;
        struct {
            uint64_t prefix;
            SafetyStableResultCandidateConsumption value;
        } shifted_consumption;
        uint64_t alignment;
    } TestStableResultAliasArena;
    _Static_assert(
        offsetof(TestStableResultAliasArena, shifted_config.value) > 0U,
        "shifted config must start inside the output object");
    _Static_assert(
        offsetof(TestStableResultAliasArena, shifted_config.value) <
            sizeof(SafetyStableResultCandidateConsumption),
        "shifted config must overlap the output object");
    _Static_assert(
        offsetof(TestStableResultAliasArena, shifted_input.value) > 0U,
        "shifted input must start inside the output object");
    _Static_assert(
        offsetof(TestStableResultAliasArena, shifted_input.value) <
            sizeof(SafetyStableResultCandidateConsumption),
        "shifted input must overlap the output object");
    _Static_assert(
        offsetof(TestStableResultAliasArena, shifted_binding.value) > 0U,
        "shifted binding must start inside the output object");
    _Static_assert(
        offsetof(TestStableResultAliasArena, shifted_binding.value) <
            sizeof(SafetyStableResultCandidateConsumption),
        "shifted binding must overlap the output object");
    _Static_assert(
        offsetof(TestStableResultAliasArena, shifted_transition.value) > 0U,
        "shifted transition must start inside the output object");
    _Static_assert(
        offsetof(TestStableResultAliasArena, shifted_transition.value) <
            sizeof(SafetyStableResultCandidateConsumption),
        "shifted transition must overlap the output object");
    _Static_assert(
        offsetof(TestStableResultAliasArena, shifted_consumption.value) > 0U,
        "shifted output must start inside each input object");
    _Static_assert(
        offsetof(TestStableResultAliasArena, shifted_consumption.value) <
            sizeof(SafetyConfigSnapshot),
        "shifted output must overlap the config object");
    _Static_assert(
        offsetof(TestStableResultAliasArena, shifted_consumption.value) <
            sizeof(SafetyInputSnapshot),
        "shifted output must overlap the input object");
    _Static_assert(
        offsetof(TestStableResultAliasArena, shifted_consumption.value) <
            sizeof(SafetyStableResultCandidateState),
        "shifted output must overlap the binding object");
    _Static_assert(
        offsetof(TestStableResultAliasArena, shifted_consumption.value) <
            sizeof(SafetyStableResultCandidateObservedTransition),
        "shifted output must overlap the transition object");
    TestStableResultFixture fixture;
    TestStableResultAliasArena alias;
    TestStableResultAliasArena alias_before;
    SafetyInputSnapshot input;
    SafetyStableResultCandidateObservedTransition observed_transition;
    uint32_t rejected_layout_mask = 0U;

    TEST_CHECK(TestStableResult_Prepare(&fixture) == 0U);
    TEST_CHECK(TestStableResult_BuildInput(&fixture, &input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(TestStableResult_BuildObservedTransition(
                   &fixture,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &observed_transition) == 0U);

    (void)memset(&alias, 0xA5, sizeof(alias));
    alias.config = fixture.config;
    (void)memcpy(&alias_before, &alias, sizeof(alias_before));
    TEST_CHECK(SafetyStableResultCandidate_ConsumeTransition(
                   &alias.config,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &fixture.binding,
                   &observed_transition,
                   &alias.consumption) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&alias, &alias_before, sizeof(alias)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 0U;

    (void)memset(&alias, 0xA5, sizeof(alias));
    alias.input = input;
    (void)memcpy(&alias_before, &alias, sizeof(alias_before));
    TEST_CHECK(SafetyStableResultCandidate_ConsumeTransition(
                   &fixture.config,
                   &alias.input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &fixture.binding,
                   &observed_transition,
                   &alias.consumption) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&alias, &alias_before, sizeof(alias)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 1U;

    (void)memset(&alias, 0xA5, sizeof(alias));
    alias.binding = fixture.binding;
    (void)memcpy(&alias_before, &alias, sizeof(alias_before));
    TEST_CHECK(SafetyStableResultCandidate_ConsumeTransition(
                   &fixture.config,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &alias.binding,
                   &observed_transition,
                   &alias.consumption) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&alias, &alias_before, sizeof(alias)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 2U;

    (void)memset(&alias, 0xA5, sizeof(alias));
    alias.transition = observed_transition;
    (void)memcpy(&alias_before, &alias, sizeof(alias_before));
    TEST_CHECK(SafetyStableResultCandidate_ConsumeTransition(
                   &fixture.config,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &fixture.binding,
                   &alias.transition,
                   &alias.consumption) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&alias, &alias_before, sizeof(alias)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 3U;

    (void)memset(&alias, 0xA5, sizeof(alias));
    alias.shifted_config.value = fixture.config;
    (void)memcpy(&alias_before, &alias, sizeof(alias_before));
    TEST_CHECK(SafetyStableResultCandidate_ConsumeTransition(
                   &alias.shifted_config.value,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &fixture.binding,
                   &observed_transition,
                   &alias.consumption) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&alias, &alias_before, sizeof(alias)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 4U;

    (void)memset(&alias, 0xA5, sizeof(alias));
    alias.shifted_input.value = input;
    (void)memcpy(&alias_before, &alias, sizeof(alias_before));
    TEST_CHECK(SafetyStableResultCandidate_ConsumeTransition(
                   &fixture.config,
                   &alias.shifted_input.value,
                   TEST_STABLE_RESULT_NOW_MS,
                   &fixture.binding,
                   &observed_transition,
                   &alias.consumption) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&alias, &alias_before, sizeof(alias)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 5U;

    (void)memset(&alias, 0xA5, sizeof(alias));
    alias.shifted_binding.value = fixture.binding;
    (void)memcpy(&alias_before, &alias, sizeof(alias_before));
    TEST_CHECK(SafetyStableResultCandidate_ConsumeTransition(
                   &fixture.config,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &alias.shifted_binding.value,
                   &observed_transition,
                   &alias.consumption) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&alias, &alias_before, sizeof(alias)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 6U;

    (void)memset(&alias, 0xA5, sizeof(alias));
    alias.shifted_transition.value = observed_transition;
    (void)memcpy(&alias_before, &alias, sizeof(alias_before));
    TEST_CHECK(SafetyStableResultCandidate_ConsumeTransition(
                   &fixture.config,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &fixture.binding,
                   &alias.shifted_transition.value,
                   &alias.consumption) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&alias, &alias_before, sizeof(alias)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 7U;

    (void)memset(&alias, 0xA5, sizeof(alias));
    alias.config = fixture.config;
    (void)memcpy(&alias_before, &alias, sizeof(alias_before));
    TEST_CHECK(SafetyStableResultCandidate_ConsumeTransition(
                   &alias.config,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &fixture.binding,
                   &observed_transition,
                   &alias.shifted_consumption.value) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&alias, &alias_before, sizeof(alias)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 8U;

    (void)memset(&alias, 0xA5, sizeof(alias));
    alias.input = input;
    (void)memcpy(&alias_before, &alias, sizeof(alias_before));
    TEST_CHECK(SafetyStableResultCandidate_ConsumeTransition(
                   &fixture.config,
                   &alias.input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &fixture.binding,
                   &observed_transition,
                   &alias.shifted_consumption.value) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&alias, &alias_before, sizeof(alias)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 9U;

    (void)memset(&alias, 0xA5, sizeof(alias));
    alias.binding = fixture.binding;
    (void)memcpy(&alias_before, &alias, sizeof(alias_before));
    TEST_CHECK(SafetyStableResultCandidate_ConsumeTransition(
                   &fixture.config,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &alias.binding,
                   &observed_transition,
                   &alias.shifted_consumption.value) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&alias, &alias_before, sizeof(alias)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 10U;

    (void)memset(&alias, 0xA5, sizeof(alias));
    alias.transition = observed_transition;
    (void)memcpy(&alias_before, &alias, sizeof(alias_before));
    TEST_CHECK(SafetyStableResultCandidate_ConsumeTransition(
                   &fixture.config,
                   &input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &fixture.binding,
                   &alias.transition,
                   &alias.shifted_consumption.value) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&alias, &alias_before, sizeof(alias)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 11U;

    (void)memset(&alias, 0xA5, sizeof(alias));
    alias.input = input;
    (void)memcpy(&alias_before, &alias, sizeof(alias_before));
    TEST_CHECK(SafetyStableResultCandidate_ConsumeTransition(
                   NULL,
                   &alias.input,
                   TEST_STABLE_RESULT_NOW_MS,
                   &fixture.binding,
                   &observed_transition,
                   &alias.consumption) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&alias, &alias_before, sizeof(alias)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 12U;
    TEST_CHECK(rejected_layout_mask == UINT32_C(0x1FFF));
    return 0U;
}

/* 依次执行稳定结果组合器的全部主机向量。 */
int main(void)
{
    uint32_t result;

    result = TestStableResult_InitSchemaAndGolden();
    if (result == 0U) {
        result = TestStableResult_OwnerStateMatches();
    }
    if (result == 0U) {
        result = TestStableResult_PostStopInitialOwner();
    }
    if (result == 0U) {
        result = TestStableResult_InitOutputAliasRejected();
    }
    if (result == 0U) {
        result = TestStableResult_StableThreshold();
    }
    if (result == 0U) {
        result = TestStableResult_ControlSemantics();
    }
    if (result == 0U) {
        result = TestStableResult_OffBandRevocationAndRebuild();
    }
    if (result == 0U) {
        result = TestStableResult_CounterBoundaries();
    }
    if (result == 0U) {
        result = TestStableResult_ContextAndDeadline();
    }
    if (result == 0U) {
        result = TestStableResult_PostStopBoundaries();
    }
    if (result == 0U) {
        result = TestStableResult_FullSnapshotForkBinding();
    }
    if (result == 0U) {
        result = TestStableResult_FailureClearingAndIntegrity();
    }
    if (result == 0U) {
        result = TestStableResult_NonCanonicalTransitionRejected();
    }
    if (result == 0U) {
        result = TestStableResult_OutputAliasRejected();
    }
    return (result == 0U) ? 0 : (int)result;
}
