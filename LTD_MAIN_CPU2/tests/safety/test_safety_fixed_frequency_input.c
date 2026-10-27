/*
 * 测试职责：验证安全配置与当前输入上下文到方式 5 纯算法的投影、失败清零和三样本组合。
 * 执行边界：仅使用内存值向量，不接运行核、普通测量、真实端口或结果发布门禁。
 */
#include "safety_config_source_integrity.h"
#include "safety_test_config_fixture.h"
#include "safety_test_input_fixture.h"
#include "safety_fixed_frequency_config_internal.h"
#include "safety_fixed_frequency_input_internal.h"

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

/* 测试向量统一使用的半开消费截止时间。 */
#define TEST_SAFETY_FIXED_INPUT_DEADLINE_MS UINT64_C(1200)

typedef struct {
    uint64_t prefix;
    SafetyConfigSnapshot value;
} TestSafetyFixedConfigShiftedSnapshot;

typedef struct {
    uint64_t prefix;
    SafetyFixedFrequencyConfig value;
} TestSafetyFixedConfigShiftedConfig;

typedef struct {
    SafetyConfigSnapshot snapshot;
    SafetyFixedFrequencyConfig config;
} TestSafetyFixedConfigAdjacentArena;

typedef struct {
    SafetyFixedFrequencyConfig config;
    SafetyConfigSnapshot snapshot;
} TestSafetyFixedConfigReverseAdjacentArena;

/* host-only 重叠布局使用 union，形成 MISRA C:2012 Rule 19.2 偏离候选。 */
typedef union {
    SafetyConfigSnapshot snapshot;
    SafetyFixedFrequencyConfig config;
    TestSafetyFixedConfigShiftedSnapshot shifted_snapshot;
    TestSafetyFixedConfigShiftedConfig shifted_config;
} TestSafetyFixedConfigOverlapArena;

_Static_assert(offsetof(TestSafetyFixedConfigShiftedSnapshot, value) == 8UL,
               "fixed config shifted snapshot offset changed");
_Static_assert(offsetof(TestSafetyFixedConfigShiftedConfig, value) == 8UL,
               "fixed config shifted output offset changed");
_Static_assert(offsetof(TestSafetyFixedConfigShiftedSnapshot, value) <
                   sizeof(SafetyFixedFrequencyConfig),
               "shifted snapshot must partially overlap config output");
_Static_assert(offsetof(TestSafetyFixedConfigShiftedConfig, value) <
                   sizeof(SafetyConfigSnapshot),
               "shifted config output must partially overlap snapshot");
_Static_assert(offsetof(TestSafetyFixedConfigAdjacentArena, config) ==
                   sizeof(SafetyConfigSnapshot),
               "snapshot and config output must be adjacent");
_Static_assert(offsetof(TestSafetyFixedConfigReverseAdjacentArena, snapshot) ==
                   sizeof(SafetyFixedFrequencyConfig),
               "config output and snapshot must be reverse adjacent");

typedef struct {
    uint64_t prefix;
    SafetyInputSnapshot value;
} TestSafetyFixedInputShiftedSnapshot;

typedef struct {
    uint64_t prefix;
    SafetyFixedFrequencyInputProjectionContext value;
} TestSafetyFixedInputShiftedContext;

typedef struct {
    uint64_t prefix;
    SafetyFixedFrequencyInput value;
} TestSafetyFixedInputShiftedOutput;

/* host-only 重叠布局使用 union，形成 MISRA C:2012 Rule 19.2 偏离候选。 */
typedef union {
    SafetyInputSnapshot source_input;
    SafetyFixedFrequencyInputProjectionContext expected_context;
    SafetyFixedFrequencyInput out_input;
    TestSafetyFixedInputShiftedSnapshot shifted_source_input;
    TestSafetyFixedInputShiftedContext shifted_expected_context;
    TestSafetyFixedInputShiftedOutput shifted_out_input;
} TestSafetyFixedInputOverlapArena;

typedef struct {
    SafetyInputSnapshot source_input;
    SafetyFixedFrequencyInputProjectionContext expected_context;
} TestSafetyFixedInputSourceContextAdjacent;

typedef struct {
    SafetyFixedFrequencyInputProjectionContext expected_context;
    SafetyInputSnapshot source_input;
} TestSafetyFixedInputContextSourceAdjacent;

typedef struct {
    SafetyInputSnapshot source_input;
    SafetyFixedFrequencyInput out_input;
} TestSafetyFixedInputSourceOutputAdjacent;

typedef struct {
    uint32_t alignment_prefix;
    SafetyFixedFrequencyInput out_input;
    SafetyInputSnapshot source_input;
} TestSafetyFixedInputOutputSourceAdjacent;

typedef struct {
    SafetyFixedFrequencyInputProjectionContext expected_context;
    SafetyFixedFrequencyInput out_input;
} TestSafetyFixedInputContextOutputAdjacent;

typedef struct {
    uint32_t alignment_prefix;
    SafetyFixedFrequencyInput out_input;
    SafetyFixedFrequencyInputProjectionContext expected_context;
} TestSafetyFixedInputOutputContextAdjacent;

_Static_assert(offsetof(TestSafetyFixedInputShiftedSnapshot, value) == 8UL,
               "fixed input shifted snapshot offset changed");
_Static_assert(offsetof(TestSafetyFixedInputShiftedContext, value) == 8UL,
               "fixed input shifted context offset changed");
_Static_assert(offsetof(TestSafetyFixedInputShiftedOutput, value) == 8UL,
               "fixed input shifted output offset changed");
_Static_assert(offsetof(TestSafetyFixedInputShiftedSnapshot, value) <
                   sizeof(SafetyFixedFrequencyInputProjectionContext),
               "shifted snapshot must overlap context");
_Static_assert(offsetof(TestSafetyFixedInputShiftedSnapshot, value) <
                   sizeof(SafetyFixedFrequencyInput),
               "shifted snapshot must overlap output");
_Static_assert(offsetof(TestSafetyFixedInputShiftedContext, value) <
                   sizeof(SafetyInputSnapshot),
               "shifted context must overlap snapshot");
_Static_assert(offsetof(TestSafetyFixedInputShiftedContext, value) <
                   sizeof(SafetyFixedFrequencyInput),
               "shifted context must overlap output");
_Static_assert(offsetof(TestSafetyFixedInputShiftedOutput, value) <
                   sizeof(SafetyInputSnapshot),
               "shifted output must overlap snapshot");
_Static_assert(offsetof(TestSafetyFixedInputShiftedOutput, value) <
                   sizeof(SafetyFixedFrequencyInputProjectionContext),
               "shifted output must overlap context");
_Static_assert(
    offsetof(TestSafetyFixedInputSourceContextAdjacent, expected_context) ==
        sizeof(SafetyInputSnapshot),
    "snapshot and context must be adjacent");
_Static_assert(
    offsetof(TestSafetyFixedInputContextSourceAdjacent, source_input) ==
        sizeof(SafetyFixedFrequencyInputProjectionContext),
    "context and snapshot must be reverse adjacent");
_Static_assert(
    offsetof(TestSafetyFixedInputSourceOutputAdjacent, out_input) ==
        sizeof(SafetyInputSnapshot),
    "snapshot and output must be adjacent");
_Static_assert(
    offsetof(TestSafetyFixedInputOutputSourceAdjacent, source_input) ==
        (offsetof(TestSafetyFixedInputOutputSourceAdjacent, out_input) +
         sizeof(SafetyFixedFrequencyInput)),
    "output and snapshot must be reverse adjacent");
_Static_assert(
    offsetof(TestSafetyFixedInputContextOutputAdjacent, out_input) ==
        sizeof(SafetyFixedFrequencyInputProjectionContext),
    "context and output must be adjacent");
_Static_assert(
    offsetof(TestSafetyFixedInputOutputContextAdjacent, expected_context) ==
        (offsetof(TestSafetyFixedInputOutputContextAdjacent, out_input) +
         sizeof(SafetyFixedFrequencyInput)),
    "output and context must be reverse adjacent");

/* 生成三样本组合测试使用的固定方式 5 配置。 */
static SafetyFixedFrequencyConfig TestSafetyFixedInput_MakeConfig(void)
{
    SafetyFixedFrequencyConfig config;

    config.target_frequency_hz_x1000 = 5200000U;
    config.deadband_hz_x1000 = 1000U;
    config.min_speed_x100 = 10U;
    config.max_speed_x100 = 100U;
    config.error_full_scale_hz_x1000 = 10000U;
    config.stable_sample_count = 3U;
    return config;
}

/* 检查失败的配置投影是否完整清零。 */
static bool TestSafetyFixedConfig_IsZero(
    const SafetyFixedFrequencyConfig *config)
{
    const uint8_t *bytes = (const uint8_t *)config;
    size_t index;

    for (index = 0U; index < sizeof(*config); index++) {
        if (bytes[index] != 0U) {
            return false;
        }
    }
    return true;
}

/* 验证六字段精确映射、局部复制和合法上界。 */
static uint32_t TestSafetyFixedConfig_Projection(void)
{
    SafetyConfigSourceSnapshot source =
        SafetyTest_MakeConfigSource();
    SafetyConfigSnapshot snapshot;
    SafetyFixedFrequencyConfig config;

    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyFixedFrequencyConfigProjection_Build(
                   &snapshot,
                   &config) ==
               SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_OK);
    TEST_CHECK(config.target_frequency_hz_x1000 ==
               snapshot.target_frequency_hz_x1000);
    TEST_CHECK(config.deadband_hz_x1000 == snapshot.deadband_hz_x1000);
    TEST_CHECK(config.min_speed_x100 == snapshot.motion_command_min_raw);
    TEST_CHECK(config.max_speed_x100 == snapshot.motion_command_max_raw);
    TEST_CHECK(config.error_full_scale_hz_x1000 ==
               snapshot.error_full_scale_hz_x1000);
    TEST_CHECK(config.stable_sample_count == snapshot.stable_sample_count);
    TEST_CHECK(SafetyFixedFrequency_ValidateConfig(&config) ==
               SAFETY_FIXED_FREQUENCY_RESULT_OK);

    source.oil_level_frequency_hz = 6500U;
    source.oil_level_hysteresis_threshold_hz_x10 = 4500U;
    SafetyTest_SealConfigSource(&source);
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyFixedFrequencyConfigProjection_Build(
                   &snapshot,
                   &config) ==
               SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_OK);
    TEST_CHECK(config.target_frequency_hz_x1000 == 6500000U);
    TEST_CHECK(config.deadband_hz_x1000 == 450000U);
    TEST_CHECK(config.max_speed_x100 == 200U);
    return 0U;
}

/* 验证投影入口先拒绝精确及双向部分重叠，并允许双向紧邻对象。 */
static uint32_t TestSafetyFixedConfig_OverlapGate(void)
{
    SafetyConfigSourceSnapshot source =
        SafetyTest_MakeConfigSource();
    SafetyConfigSnapshot snapshot;
    SafetyConfigSnapshot snapshot_before;
    TestSafetyFixedConfigAdjacentArena adjacent;
    TestSafetyFixedConfigReverseAdjacentArena reverse_adjacent;
    TestSafetyFixedConfigOverlapArena arena;
    TestSafetyFixedConfigOverlapArena arena_before;
    uint32_t rejected_layout_mask = 0U;

    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_OK);

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(&arena.snapshot, &snapshot, sizeof(snapshot));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    TEST_CHECK(SafetyFixedFrequencyConfigProjection_Build(
                   &arena.snapshot,
                   &arena.config) ==
               SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 0U;

    (void)memset(&arena, 0x5A, sizeof(arena));
    (void)memcpy(&arena.snapshot, &snapshot, sizeof(snapshot));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    TEST_CHECK(SafetyFixedFrequencyConfigProjection_Build(
                   &arena.snapshot,
                   &arena.shifted_config.value) ==
               SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 1U;

    (void)memset(&arena, 0x3C, sizeof(arena));
    (void)memcpy(&arena.shifted_snapshot.value, &snapshot, sizeof(snapshot));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    TEST_CHECK(SafetyFixedFrequencyConfigProjection_Build(
                   &arena.shifted_snapshot.value,
                   &arena.config) ==
               SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 2U;
    TEST_CHECK(rejected_layout_mask == UINT32_C(0x7));

    adjacent.snapshot = snapshot;
    (void)memset(&adjacent.config, 0xA5, sizeof(adjacent.config));
    TEST_CHECK(SafetyFixedFrequencyConfigProjection_Build(
                   &adjacent.snapshot,
                   &adjacent.config) ==
               SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_OK);
    TEST_CHECK(SafetyFixedFrequency_ValidateConfig(&adjacent.config) ==
               SAFETY_FIXED_FREQUENCY_RESULT_OK);

    reverse_adjacent.snapshot = snapshot;
    (void)memset(
        &reverse_adjacent.config, 0xA5, sizeof(reverse_adjacent.config));
    TEST_CHECK(SafetyFixedFrequencyConfigProjection_Build(
                   &reverse_adjacent.snapshot,
                   &reverse_adjacent.config) ==
               SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_OK);
    TEST_CHECK(SafetyFixedFrequency_ValidateConfig(
                   &reverse_adjacent.config) ==
               SAFETY_FIXED_FREQUENCY_RESULT_OK);

    (void)memcpy(&snapshot_before, &snapshot, sizeof(snapshot));
    TEST_CHECK(SafetyFixedFrequencyConfigProjection_Build(&snapshot, NULL) ==
               SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(
                   &snapshot,
                   &snapshot_before,
                   sizeof(snapshot)) == 0);
    return 0U;
}

/* 验证空参数和损坏快照的确定失败及输出清零。 */
static uint32_t TestSafetyFixedConfig_InvalidSourceAndClear(void)
{
    SafetyConfigSourceSnapshot source =
        SafetyTest_MakeConfigSource();
    SafetyConfigSnapshot snapshot;
    SafetyFixedFrequencyConfig config;

    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_OK);
    (void)memset(&config, 0xA5, sizeof(config));
    TEST_CHECK(SafetyFixedFrequencyConfigProjection_Build(
                   NULL,
                   &config) ==
               SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyFixedConfig_IsZero(&config));
    TEST_CHECK(SafetyFixedFrequencyConfigProjection_Build(
                   &snapshot,
                   NULL) ==
               SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_INVALID_ARGUMENT);

    snapshot.config_crc32c ^= 1UL;
    (void)memset(&config, 0xA5, sizeof(config));
    TEST_CHECK(SafetyFixedFrequencyConfigProjection_Build(
                   &snapshot,
                   &config) ==
               SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_SOURCE_INVALID);
    TEST_CHECK(TestSafetyFixedConfig_IsZero(&config));
    return 0U;
}

/* 检查失败输出是否完整清零。 */
static bool TestSafetyFixedInput_IsZero(
    const SafetyFixedFrequencyInput *input)
{
    const uint8_t *bytes = (const uint8_t *)input;
    size_t index;

    for (index = 0U; index < sizeof(*input); index++) {
        if (bytes[index] != 0U) {
            return false;
        }
    }
    return true;
}

/* 检查成功投影是否只包含来源快照定义的三个方式 5 字段。 */
static bool TestSafetyFixedInput_MatchesSource(
    const SafetyFixedFrequencyInput *input,
    const SafetyInputSnapshot *source_input)
{
    return (input->current_frequency_hz_x1000 ==
            source_input->frequency_hz_x1000) &&
           (input->sample_counter == source_input->sensor_sample_counter) &&
           (input->active_direction ==
            (SafetyFixedFrequencyDirection)source_input->motion_direction);
}

/* 检查失败算法调用是否完整清零转换输出。 */
static bool TestSafetyFixedInput_IsTransitionZero(
    const SafetyFixedFrequencyTransition *transition)
{
    const uint8_t *bytes = (const uint8_t *)transition;
    size_t index;

    for (index = 0U; index < sizeof(*transition); index++) {
        if (bytes[index] != 0U) {
            return false;
        }
    }
    return true;
}

/* 从已构造快照生成调用方当前上下文；只用于候选主机测试。 */
static void TestSafetyFixedInput_MakeContext(
    const SafetyInputSnapshot *source_input,
    SafetyFixedFrequencyInputProjectionContext *context)
{
    (void)memset(context, 0, sizeof(*context));
    context->boot_incarnation_id = source_input->boot_incarnation_id;
    context->safety_session_epoch_id =
        source_input->safety_session_epoch_id;
    context->time_domain_id = source_input->time_domain_id;
    context->config_generation = source_input->config_generation;
    context->config_crc32c = source_input->config_crc32c;
    context->consume_deadline_ms = TEST_SAFETY_FIXED_INPUT_DEADLINE_MS;
}

/* 使用快照的组装时刻作为当前时刻，驱动默认成功路径。 */
static SafetyFixedFrequencyInputProjectionResult
TestSafetyFixedInput_BuildCurrent(
    const SafetyInputSnapshot *source_input,
    SafetyFixedFrequencyInput *out_input)
{
    SafetyFixedFrequencyInputProjectionContext context;

    TestSafetyFixedInput_MakeContext(source_input, &context);

    return SafetyFixedFrequencyInputProjection_BuildForContext(
        source_input,
        &context,
        source_input->assembled_at_ms,
        out_input);
}

/* 验证指定拒绝结果，并确认失败输出完整清零。 */
static uint32_t TestSafetyFixedInput_ExpectFailure(
    const SafetyInputSnapshot *source_input,
    const SafetyFixedFrequencyInputProjectionContext *context,
    uint64_t now_ms,
    SafetyFixedFrequencyInputProjectionResult expected_result)
{
    SafetyFixedFrequencyInput input;

    (void)memset(&input, 0xA5, sizeof(input));
    TEST_CHECK(SafetyFixedFrequencyInputProjection_BuildForContext(
                   source_input,
                   context,
                   now_ms,
                   &input) == expected_result);
    TEST_CHECK(TestSafetyFixedInput_IsZero(&input));
    return 0U;
}

/* 模拟调用方仅在投影成功后执行算法，并验证拒绝不会推进既有状态。 */
static uint32_t TestSafetyFixedInput_ExpectRejectedWithoutStep(
    const SafetyFixedFrequencyConfig *config,
    const SafetyInputSnapshot *source_input,
    const SafetyFixedFrequencyInputProjectionContext *context,
    uint64_t now_ms,
    SafetyFixedFrequencyState *state,
    SafetyFixedFrequencyInputProjectionResult expected_result)
{
    SafetyFixedFrequencyInput input;
    SafetyFixedFrequencyTransition transition;
    SafetyFixedFrequencyInputProjectionResult candidate_result;
    uint32_t last_sample_counter_before = state->last_sample_counter;
    uint32_t stable_sample_count_before = state->stable_sample_count;
    uint8_t sample_seen_before = state->sample_seen;
    uint8_t result_valid_before = state->result_valid;
    uint32_t step_call_count = 0U;

    (void)memset(&input, 0xA5, sizeof(input));
    candidate_result = SafetyFixedFrequencyInputProjection_BuildForContext(
        source_input,
        context,
        now_ms,
        &input);
    if (candidate_result ==
        SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK) {
        step_call_count++;
        TEST_CHECK(SafetyFixedFrequency_Step(
                       config,
                       &input,
                       state,
                       &transition) == SAFETY_FIXED_FREQUENCY_RESULT_OK);
        *state = transition.next_state;
    }

    TEST_CHECK(candidate_result == expected_result);
    TEST_CHECK(step_call_count == 0U);
    TEST_CHECK(state->last_sample_counter == last_sample_counter_before);
    TEST_CHECK(state->stable_sample_count == stable_sample_count_before);
    TEST_CHECK(state->sample_seen == sample_seen_before);
    TEST_CHECK(state->result_valid == result_valid_before);
    TEST_CHECK(TestSafetyFixedInput_IsZero(&input));
    return 0U;
}

/* 验证三个字段逐值投影，且合法位置变化不进入方式 5 算法输入。 */
static uint32_t TestSafetyFixedInput_Projection(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input;
    SafetyFixedFrequencyInput first_input;
    SafetyFixedFrequencyInput second_input;

    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &source_input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(TestSafetyFixedInput_BuildCurrent(
                   &source_input,
                   &first_input) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK);
    TEST_CHECK(first_input.current_frequency_hz_x1000 ==
               assembly.sensor.frequency_hz_x1000);
    TEST_CHECK(first_input.sample_counter == assembly.sensor.sample_counter);
    TEST_CHECK(first_input.active_direction ==
               SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED);
    source_input.frequency_hz_x1000++;
    TEST_CHECK(first_input.current_frequency_hz_x1000 ==
               assembly.sensor.frequency_hz_x1000);

    assembly.position.position_raw_count = 7000;
    assembly.position.generation_before++;
    assembly.position.generation_after++;
    assembly.position.value_receipt_tag++;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &source_input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(TestSafetyFixedInput_BuildCurrent(
                   &source_input,
                   &second_input) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK);
    TEST_CHECK(memcmp(&first_input, &second_input, sizeof(first_input)) == 0);
    return 0U;
}

/* 验证三对象先拒绝九类重叠、三类空参优先级，并允许六种双向紧邻布局。 */
static uint32_t TestSafetyFixedInput_OverlapGate(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input;
    SafetyInputSnapshot source_before;
    SafetyFixedFrequencyInputProjectionContext context;
    SafetyFixedFrequencyInputProjectionContext context_before;
    SafetyFixedFrequencyInput out_input;
    SafetyFixedFrequencyInput out_before;
    TestSafetyFixedInputOverlapArena arena;
    TestSafetyFixedInputOverlapArena arena_before;
    TestSafetyFixedInputSourceContextAdjacent source_context;
    TestSafetyFixedInputContextSourceAdjacent context_source;
    TestSafetyFixedInputSourceOutputAdjacent source_output;
    TestSafetyFixedInputOutputSourceAdjacent output_source;
    TestSafetyFixedInputContextOutputAdjacent context_output;
    TestSafetyFixedInputOutputContextAdjacent output_context;
    uint32_t rejected_layout_mask = 0U;
    uint32_t null_overlap_mask = 0U;

    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &source_input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TestSafetyFixedInput_MakeContext(&source_input, &context);
    source_before = source_input;
    (void)memcpy(&context_before, &context, sizeof(context_before));

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(&arena.source_input, &source_input, sizeof(source_input));
    arena_before = arena;
    (void)memset(&out_input, 0x5A, sizeof(out_input));
    out_before = out_input;
    TEST_CHECK(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &arena.source_input,
                   &arena.expected_context,
                   source_input.assembled_at_ms,
                   &out_input) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);
    TEST_CHECK(memcmp(&out_input, &out_before, sizeof(out_input)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 0U;

    (void)memset(&arena, 0x3C, sizeof(arena));
    (void)memcpy(&arena.source_input, &source_input, sizeof(source_input));
    arena_before = arena;
    out_input = out_before;
    TEST_CHECK(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &arena.source_input,
                   &arena.shifted_expected_context.value,
                   source_input.assembled_at_ms,
                   &out_input) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);
    TEST_CHECK(memcmp(&out_input, &out_before, sizeof(out_input)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 1U;

    (void)memset(&arena, 0xC3, sizeof(arena));
    (void)memcpy(&arena.expected_context, &context, sizeof(context));
    arena_before = arena;
    out_input = out_before;
    TEST_CHECK(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &arena.shifted_source_input.value,
                   &arena.expected_context,
                   source_input.assembled_at_ms,
                   &out_input) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);
    TEST_CHECK(memcmp(&out_input, &out_before, sizeof(out_input)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 2U;

    (void)memset(&arena, 0x96, sizeof(arena));
    (void)memcpy(&arena.source_input, &source_input, sizeof(source_input));
    arena_before = arena;
    TEST_CHECK(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &arena.source_input,
                   &context,
                   source_input.assembled_at_ms,
                   &arena.out_input) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);
    TEST_CHECK(memcmp(&context, &context_before, sizeof(context)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 3U;

    (void)memset(&arena, 0x69, sizeof(arena));
    (void)memcpy(&arena.source_input, &source_input, sizeof(source_input));
    arena_before = arena;
    TEST_CHECK(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &arena.source_input,
                   &context,
                   source_input.assembled_at_ms,
                   &arena.shifted_out_input.value) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);
    TEST_CHECK(memcmp(&context, &context_before, sizeof(context)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 4U;

    (void)memset(&arena, 0xA6, sizeof(arena));
    arena.out_input = out_before;
    arena_before = arena;
    TEST_CHECK(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &arena.shifted_source_input.value,
                   &context,
                   source_input.assembled_at_ms,
                   &arena.out_input) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);
    TEST_CHECK(memcmp(&context, &context_before, sizeof(context)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 5U;

    (void)memset(&arena, 0x5A, sizeof(arena));
    (void)memcpy(&arena.expected_context, &context, sizeof(context));
    arena_before = arena;
    TEST_CHECK(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &source_input,
                   &arena.expected_context,
                   source_input.assembled_at_ms,
                   &arena.out_input) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);
    TEST_CHECK(memcmp(&source_input, &source_before, sizeof(source_input)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 6U;

    (void)memset(&arena, 0x78, sizeof(arena));
    (void)memcpy(&arena.expected_context, &context, sizeof(context));
    arena_before = arena;
    TEST_CHECK(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &source_input,
                   &arena.expected_context,
                   source_input.assembled_at_ms,
                   &arena.shifted_out_input.value) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);
    TEST_CHECK(memcmp(&source_input, &source_before, sizeof(source_input)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 7U;

    (void)memset(&arena, 0x87, sizeof(arena));
    arena.out_input = out_before;
    arena_before = arena;
    TEST_CHECK(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &source_input,
                   &arena.shifted_expected_context.value,
                   source_input.assembled_at_ms,
                   &arena.out_input) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);
    TEST_CHECK(memcmp(&source_input, &source_before, sizeof(source_input)) == 0);
    rejected_layout_mask |= UINT32_C(1) << 8U;
    TEST_CHECK(rejected_layout_mask == UINT32_C(0x1FF));

    (void)memset(&arena, 0xB4, sizeof(arena));
    (void)memcpy(&arena.expected_context, &context, sizeof(context));
    arena_before = arena;
    TEST_CHECK(SafetyFixedFrequencyInputProjection_BuildForContext(
                   NULL,
                   &arena.expected_context,
                   source_input.assembled_at_ms,
                   &arena.out_input) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);
    null_overlap_mask |= UINT32_C(1) << 0U;

    (void)memset(&arena, 0x4B, sizeof(arena));
    (void)memcpy(&arena.source_input, &source_input, sizeof(source_input));
    arena_before = arena;
    TEST_CHECK(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &arena.source_input,
                   NULL,
                   source_input.assembled_at_ms,
                   &arena.out_input) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);
    null_overlap_mask |= UINT32_C(1) << 1U;

    (void)memset(&arena, 0xD2, sizeof(arena));
    (void)memcpy(&arena.source_input, &source_input, sizeof(source_input));
    arena_before = arena;
    TEST_CHECK(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &arena.source_input,
                   &arena.expected_context,
                   source_input.assembled_at_ms,
                   NULL) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);
    null_overlap_mask |= UINT32_C(1) << 2U;
    TEST_CHECK(null_overlap_mask == UINT32_C(0x7));

    source_context.source_input = source_input;
    source_context.expected_context = context;
    (void)memset(&out_input, 0xA5, sizeof(out_input));
    TEST_CHECK(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &source_context.source_input,
                   &source_context.expected_context,
                   source_input.assembled_at_ms,
                   &out_input) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK);
    TEST_CHECK(TestSafetyFixedInput_MatchesSource(
        &out_input, &source_context.source_input));

    context_source.expected_context = context;
    context_source.source_input = source_input;
    (void)memset(&out_input, 0xA5, sizeof(out_input));
    TEST_CHECK(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &context_source.source_input,
                   &context_source.expected_context,
                   source_input.assembled_at_ms,
                   &out_input) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK);
    TEST_CHECK(TestSafetyFixedInput_MatchesSource(
        &out_input, &context_source.source_input));

    source_output.source_input = source_input;
    (void)memset(&source_output.out_input, 0xA5, sizeof(out_input));
    TEST_CHECK(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &source_output.source_input,
                   &context,
                   source_input.assembled_at_ms,
                   &source_output.out_input) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK);
    TEST_CHECK(TestSafetyFixedInput_MatchesSource(
        &source_output.out_input, &source_output.source_input));

    (void)memset(&output_source, 0xA5, sizeof(output_source));
    output_source.source_input = source_input;
    TEST_CHECK(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &output_source.source_input,
                   &context,
                   source_input.assembled_at_ms,
                   &output_source.out_input) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK);
    TEST_CHECK(TestSafetyFixedInput_MatchesSource(
        &output_source.out_input, &output_source.source_input));

    context_output.expected_context = context;
    (void)memset(&context_output.out_input, 0xA5, sizeof(out_input));
    TEST_CHECK(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &source_input,
                   &context_output.expected_context,
                   source_input.assembled_at_ms,
                   &context_output.out_input) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK);
    TEST_CHECK(TestSafetyFixedInput_MatchesSource(
        &context_output.out_input, &source_input));

    (void)memset(&output_context, 0xA5, sizeof(output_context));
    output_context.expected_context = context;
    TEST_CHECK(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &source_input,
                   &output_context.expected_context,
                   source_input.assembled_at_ms,
                   &output_context.out_input) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK);
    TEST_CHECK(TestSafetyFixedInput_MatchesSource(
        &output_context.out_input, &source_input));

    TEST_CHECK(memcmp(&source_input, &source_before, sizeof(source_input)) == 0);
    TEST_CHECK(memcmp(&context, &context_before, sizeof(context)) == 0);
    return 0U;
}

/* 验证五个当前身份字段逐项错配均拒绝内容仍自洽的旧快照。 */
static uint32_t TestSafetyFixedInput_ContextIdentityMatrix(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input;
    SafetyFixedFrequencyInputProjectionContext base_context;
    SafetyFixedFrequencyInputProjectionContext context;

    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &source_input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyInputSnapshot_IsValid(&source_input));
    TestSafetyFixedInput_MakeContext(&source_input, &base_context);

    context = base_context;
    context.boot_incarnation_id ^= UINT64_C(1);
    TEST_CHECK(TestSafetyFixedInput_ExpectFailure(
                   &source_input,
                   &context,
                   source_input.assembled_at_ms,
                   SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_CONTEXT_MISMATCH) ==
               0U);

    context = base_context;
    context.safety_session_epoch_id ^= UINT64_C(1);
    TEST_CHECK(TestSafetyFixedInput_ExpectFailure(
                   &source_input,
                   &context,
                   source_input.assembled_at_ms,
                   SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_CONTEXT_MISMATCH) ==
               0U);
    TEST_CHECK(SafetyInputSnapshot_IsValid(&source_input));

    context = base_context;
    context.time_domain_id ^= 1U;
    TEST_CHECK(TestSafetyFixedInput_ExpectFailure(
                   &source_input,
                   &context,
                   source_input.assembled_at_ms,
                   SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_CONTEXT_MISMATCH) ==
               0U);

    context = base_context;
    context.config_generation ^= 1U;
    TEST_CHECK(TestSafetyFixedInput_ExpectFailure(
                   &source_input,
                   &context,
                   source_input.assembled_at_ms,
                   SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_CONTEXT_MISMATCH) ==
               0U);

    context = base_context;
    context.config_crc32c ^= 1U;
    TEST_CHECK(TestSafetyFixedInput_ExpectFailure(
                   &source_input,
                   &context,
                   source_input.assembled_at_ms,
                   SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_CONTEXT_MISMATCH) ==
               0U);
    return 0U;
}

/* 验证时钟回拨和半开消费期限的前一毫秒、等于及越界行为。 */
static uint32_t TestSafetyFixedInput_ContextTimeMatrix(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input;
    SafetyFixedFrequencyInputProjectionContext context;
    SafetyFixedFrequencyInput input;

    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &source_input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TestSafetyFixedInput_MakeContext(&source_input, &context);

    TEST_CHECK(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &source_input,
                   &context,
                   source_input.assembled_at_ms,
                   &input) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK);
    TEST_CHECK(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &source_input,
                   &context,
                   TEST_SAFETY_FIXED_INPUT_DEADLINE_MS - UINT64_C(1),
                   &input) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK);

    TEST_CHECK(TestSafetyFixedInput_ExpectFailure(
                   &source_input,
                   &context,
                   source_input.assembled_at_ms - UINT64_C(1),
                   SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_TIME_INVALID) ==
               0U);
    TEST_CHECK(TestSafetyFixedInput_ExpectFailure(
                   &source_input,
                   &context,
                   TEST_SAFETY_FIXED_INPUT_DEADLINE_MS,
                   SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_TIME_INVALID) ==
               0U);
    TEST_CHECK(TestSafetyFixedInput_ExpectFailure(
                   &source_input,
                   &context,
                   TEST_SAFETY_FIXED_INPUT_DEADLINE_MS + UINT64_C(1),
                   SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_TIME_INVALID) ==
               0U);

    context.consume_deadline_ms = source_input.assembled_at_ms;
    TEST_CHECK(TestSafetyFixedInput_ExpectFailure(
                   &source_input,
                   &context,
                   source_input.assembled_at_ms,
                   SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_TIME_INVALID) ==
               0U);
    return 0U;
}

/* 验证停止、上行和下行三个已确认实际方向均按公开枚举原样投影。 */
static uint32_t TestSafetyFixedInput_Directions(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input;
    SafetyFixedFrequencyInput input;
    SafetyFixedFrequencyDirection direction;
    uint32_t direction_value;

    for (direction_value =
             (uint32_t)SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
         direction_value <=
             (uint32_t)SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN;
         direction_value++) {
        direction = (SafetyFixedFrequencyDirection)direction_value;
        assembly.motion.actual_direction = direction;
        assembly.motion.actual_speed_x100 =
            (direction == SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) ? 0U : 50U;
        TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &source_input) ==
                   SAFETY_INPUT_SNAPSHOT_RESULT_OK);
        TEST_CHECK(TestSafetyFixedInput_BuildCurrent(
                       &source_input,
                       &input) ==
                   SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK);
        TEST_CHECK(input.active_direction == direction);
    }
    return 0U;
}

/* 验证空参数和损坏来源失败关闭，非空输出不保留旧算法输入。 */
static uint32_t TestSafetyFixedInput_InvalidSourceAndClear(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input;
    SafetyFixedFrequencyInputProjectionContext context;
    SafetyFixedFrequencyInput input;

    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &source_input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TestSafetyFixedInput_MakeContext(&source_input, &context);
    TEST_CHECK(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &source_input,
                   &context,
                   source_input.assembled_at_ms,
                   NULL) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT);

    (void)memset(&input, 0xA5, sizeof(input));
    TEST_CHECK(SafetyFixedFrequencyInputProjection_BuildForContext(
                   NULL,
                   &context,
                   source_input.assembled_at_ms,
                   &input) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyFixedInput_IsZero(&input));

    (void)memset(&input, 0xA5, sizeof(input));
    TEST_CHECK(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &source_input,
                   NULL,
                   source_input.assembled_at_ms,
                   &input) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyFixedInput_IsZero(&input));

    source_input.frequency_hz_x1000++;
    context.safety_session_epoch_id ^= UINT64_C(1);
    context.consume_deadline_ms = source_input.assembled_at_ms;
    (void)memset(&input, 0xA5, sizeof(input));
    TEST_CHECK(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &source_input,
                   &context,
                   source_input.assembled_at_ms,
                   &input) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_SOURCE_INVALID);
    TEST_CHECK(TestSafetyFixedInput_IsZero(&input));
    return 0U;
}

/* 验证来源允许的最大活跃频率和样本序号不会被收窄或错取身份字段。 */
static uint32_t TestSafetyFixedInput_ValueLimits(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input;
    SafetyFixedFrequencyInput input;

    assembly.sensor.sample_counter = UINT32_MAX - 1U;
    assembly.sensor.frequency_hz_x1000 = UINT32_MAX - 1U;
    assembly.sensor.value_receipt_tag = 17U;
    assembly.motion.actual_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN;
    assembly.motion.actual_speed_x100 = 200U;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &source_input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(TestSafetyFixedInput_BuildCurrent(
                   &source_input,
                   &input) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK);
    TEST_CHECK(input.current_frequency_hz_x1000 == UINT32_MAX - 1U);
    TEST_CHECK(input.sample_counter == UINT32_MAX - 1U);
    TEST_CHECK(input.active_direction == SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN);
    return 0U;
}

/*
 * 验证投影不把运动方向升级为许可，也不以来源 generation 替代样本去重键。
 */
static uint32_t TestSafetyFixedInput_AlgorithmBoundary(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyFixedFrequencyConfig config = TestSafetyFixedInput_MakeConfig();
    SafetyInputSnapshot source_input;
    SafetyFixedFrequencyInput input;
    SafetyFixedFrequencyState state;
    SafetyFixedFrequencyTransition transition;

    assembly.motion.actual_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_UP;
    assembly.motion.actual_speed_x100 = 50U;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &source_input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(TestSafetyFixedInput_BuildCurrent(
                   &source_input,
                   &input) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK);
    TEST_CHECK(SafetyFixedFrequency_InitState(&state) ==
               SAFETY_FIXED_FREQUENCY_RESULT_OK);
    TEST_CHECK(SafetyFixedFrequency_Step(
                   &config,
                   &input,
                   &state,
                   &transition) == SAFETY_FIXED_FREQUENCY_RESULT_OK);
    TEST_CHECK(transition.control.action ==
               SAFETY_FIXED_FREQUENCY_ACTION_STOP);
    TEST_CHECK(transition.next_state.stable_sample_count == 0U);
    TEST_CHECK(transition.next_state.result_valid == 0U);
    TEST_CHECK(transition.input.sample_counter == input.sample_counter);

    state = transition.next_state;
    assembly.sensor.generation_before++;
    assembly.sensor.generation_after++;
    assembly.sensor.value_receipt_tag++;
    assembly.motion.actual_direction =
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    assembly.motion.actual_speed_x100 = 0U;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &source_input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(TestSafetyFixedInput_BuildCurrent(
                   &source_input,
                   &input) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK);
    TEST_CHECK(SafetyFixedFrequency_Step(
                   &config,
                   &input,
                   &state,
                   &transition) ==
               SAFETY_FIXED_FREQUENCY_RESULT_DUPLICATE_SAMPLE);
    TEST_CHECK(TestSafetyFixedInput_IsTransitionZero(&transition));
    return 0U;
}

/* 验证上下文拒绝、时钟回拨和期限到达均不会触发方式 5 算法调用。 */
static uint32_t TestSafetyFixedInput_ContextFailureDoesNotAdvanceAlgorithm(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyFixedFrequencyConfig config = TestSafetyFixedInput_MakeConfig();
    SafetyInputSnapshot source_input;
    SafetyFixedFrequencyInputProjectionContext base_context;
    SafetyFixedFrequencyInputProjectionContext context;
    SafetyFixedFrequencyInput input;
    SafetyFixedFrequencyState state;
    SafetyFixedFrequencyTransition transition;

    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &source_input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TEST_CHECK(TestSafetyFixedInput_BuildCurrent(
                   &source_input,
                   &input) ==
               SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK);
    TEST_CHECK(SafetyFixedFrequency_InitState(&state) ==
               SAFETY_FIXED_FREQUENCY_RESULT_OK);
    TEST_CHECK(SafetyFixedFrequency_Step(
                   &config,
                   &input,
                   &state,
                   &transition) == SAFETY_FIXED_FREQUENCY_RESULT_OK);
    TEST_CHECK(transition.next_state.stable_sample_count == 1U);
    state = transition.next_state;

    assembly.sensor.sample_counter++;
    assembly.sensor.generation_before++;
    assembly.sensor.generation_after++;
    assembly.sensor.value_receipt_tag++;
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &source_input) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    TestSafetyFixedInput_MakeContext(&source_input, &base_context);

    context = base_context;
    context.safety_session_epoch_id ^= UINT64_C(1);
    TEST_CHECK(TestSafetyFixedInput_ExpectRejectedWithoutStep(
                   &config,
                   &source_input,
                   &context,
                   source_input.assembled_at_ms,
                   &state,
                   SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_CONTEXT_MISMATCH) ==
               0U);

    context = base_context;
    TEST_CHECK(TestSafetyFixedInput_ExpectRejectedWithoutStep(
                   &config,
                   &source_input,
                   &context,
                   source_input.assembled_at_ms - UINT64_C(1),
                   &state,
                   SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_TIME_INVALID) ==
               0U);

    context = base_context;
    context.consume_deadline_ms = source_input.assembled_at_ms;
    TEST_CHECK(TestSafetyFixedInput_ExpectRejectedWithoutStep(
                   &config,
                   &source_input,
                   &context,
                   source_input.assembled_at_ms,
                   &state,
                   SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_TIME_INVALID) ==
               0U);
    return 0U;
}

/* 验证三份合法复合输入可经纯投影连续驱动现有方式 5 稳定计数。 */
static uint32_t TestSafetyFixedInput_ThreeSampleIntegration(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyConfigSourceSnapshot source =
        SafetyTest_MakeConfigSource();
    SafetyConfigSnapshot config_snapshot;
    SafetyFixedFrequencyConfig config;
    SafetyInputSnapshot source_input;
    SafetyFixedFrequencyInput input;
    SafetyFixedFrequencyState state;
    SafetyFixedFrequencyTransition transition;
    uint32_t index;

    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &config_snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyFixedFrequencyConfigProjection_Build(
                   &config_snapshot,
                   &config) ==
               SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_OK);
    assembly.context.config_generation =
        config_snapshot.source_param_generation;
    assembly.context.config_crc32c = config_snapshot.config_crc32c;
    TEST_CHECK(SafetyFixedFrequency_InitState(&state) ==
               SAFETY_FIXED_FREQUENCY_RESULT_OK);
    for (index = 0U; index < config.stable_sample_count; index++) {
        assembly.sensor.sample_counter = 41U + index;
        assembly.sensor.generation_before = 11U + index;
        assembly.sensor.generation_after = 11U + index;
        assembly.sensor.value_receipt_tag = 101U + index;
        assembly.position.position_raw_count = 5000 + (int32_t)index;
        TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &source_input) ==
                   SAFETY_INPUT_SNAPSHOT_RESULT_OK);
        TEST_CHECK(TestSafetyFixedInput_BuildCurrent(
                       &source_input,
                       &input) ==
                   SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK);
        TEST_CHECK(SafetyFixedFrequency_Step(
                       &config,
                       &input,
                       &state,
                       &transition) == SAFETY_FIXED_FREQUENCY_RESULT_OK);
        TEST_CHECK(transition.current_state.stable_sample_count == index);
        TEST_CHECK(transition.input.sample_counter ==
                   assembly.sensor.sample_counter);
        TEST_CHECK(transition.next_state.stable_sample_count == (index + 1U));
        TEST_CHECK(transition.control.action ==
                   SAFETY_FIXED_FREQUENCY_ACTION_NONE);
        state = transition.next_state;
    }
    TEST_CHECK(state.result_valid == 1U);
    TEST_CHECK(transition.control.result_valid == 1U);
    TEST_CHECK(transition.control.inside_deadband == 1U);
    return 0U;
}

/* 顺序执行全部独立主机用例并返回进程状态。 */
int main(void)
{
    uint32_t failures = 0U;

    failures += TestSafetyFixedConfig_Projection();
    failures += TestSafetyFixedConfig_OverlapGate();
    failures += TestSafetyFixedConfig_InvalidSourceAndClear();
    failures += TestSafetyFixedInput_Projection();
    failures += TestSafetyFixedInput_OverlapGate();
    failures += TestSafetyFixedInput_ContextIdentityMatrix();
    failures += TestSafetyFixedInput_ContextTimeMatrix();
    failures += TestSafetyFixedInput_Directions();
    failures += TestSafetyFixedInput_InvalidSourceAndClear();
    failures += TestSafetyFixedInput_ValueLimits();
    failures += TestSafetyFixedInput_AlgorithmBoundary();
    failures += TestSafetyFixedInput_ContextFailureDoesNotAdvanceAlgorithm();
    failures += TestSafetyFixedInput_ThreeSampleIntegration();
    return (failures == 0U) ? 0 : 1;
}
