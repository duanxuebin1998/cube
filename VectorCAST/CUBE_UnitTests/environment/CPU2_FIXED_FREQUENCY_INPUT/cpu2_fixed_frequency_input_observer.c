#include "cpu2_fixed_frequency_input_observer.h"
#include <stddef.h>
#include <string.h>
static Cpu2FixedObservation observed;
static uint64_t Cpu2Fixed_CaptureU64(uint32_t source, uint64_t left, uint64_t right)
{
    (void)source;
    if (observed.value_count < 39U) {
        observed.left[observed.value_count] = left;
        observed.right[observed.value_count] = right;
        observed.value_count++;
    } else { observed.overflow = 1U; }
    return left;
}
static int32_t Cpu2Fixed_CaptureI32(uint32_t source, int32_t left, int32_t right)
{
    (void)source;
    if (observed.compare_count < 23U) {
        observed.comparison[observed.compare_count] = left;
        observed.comparison_right[observed.compare_count] = right;
        observed.compare_count++;
    } else { observed.overflow = 1U; }
    return left;
}
static void Cpu2Fixed_CaptureBytes(uint32_t source, const void *object, size_t size)
{
    const unsigned char *bytes = (const unsigned char *)object;
    size_t index;
    (void)source;
    for (index = 0U; index < size; index++) {
        if (observed.byte_count < 72U) {
            observed.bytes[observed.byte_count] = bytes[index];
            observed.byte_count++;
        } else { observed.overflow = 1U; }
    }
}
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


static SafetyFixedFrequencyConfig TestSafetyFixedInput_MakeConfig(void);
static void TestSafetyFixedConfig_IsZero(
    const SafetyFixedFrequencyConfig *config);
static void TestSafetyFixedConfig_Projection(void);
static void TestSafetyFixedConfig_OverlapGate(void);
static void TestSafetyFixedConfig_InvalidSourceAndClear(void);
static void TestSafetyFixedInput_IsZero(
    const SafetyFixedFrequencyInput *input);
static void TestSafetyFixedInput_MatchesSource(
    const SafetyFixedFrequencyInput *input,
    const SafetyInputSnapshot *source_input);
static void TestSafetyFixedInput_IsTransitionZero(
    const SafetyFixedFrequencyTransition *transition);
static void TestSafetyFixedInput_MakeContext(
    const SafetyInputSnapshot *source_input,
    SafetyFixedFrequencyInputProjectionContext *context);
static SafetyFixedFrequencyInputProjectionResult TestSafetyFixedInput_BuildCurrent(
    const SafetyInputSnapshot *source_input,
    SafetyFixedFrequencyInput *out_input);
static void TestSafetyFixedInput_ExpectFailure(
    const SafetyInputSnapshot *source_input,
    const SafetyFixedFrequencyInputProjectionContext *context,
    uint64_t now_ms,
    SafetyFixedFrequencyInputProjectionResult expected_result);
static void TestSafetyFixedInput_ExpectRejectedWithoutStep(
    const SafetyFixedFrequencyConfig *config,
    const SafetyInputSnapshot *source_input,
    const SafetyFixedFrequencyInputProjectionContext *context,
    uint64_t now_ms,
    SafetyFixedFrequencyState *state,
    SafetyFixedFrequencyInputProjectionResult expected_result);
static void TestSafetyFixedInput_Projection(void);
static void TestSafetyFixedInput_OverlapGate(void);
static void TestSafetyFixedInput_ContextIdentityMatrix(void);
static void TestSafetyFixedInput_ContextTimeMatrix(void);
static void TestSafetyFixedInput_Directions(void);
static void TestSafetyFixedInput_InvalidSourceAndClear(void);
static void TestSafetyFixedInput_ValueLimits(void);
static void TestSafetyFixedInput_AlgorithmBoundary(void);
static void TestSafetyFixedInput_ContextFailureDoesNotAdvanceAlgorithm(void);
static void TestSafetyFixedInput_ThreeSampleIntegration(void);
static void TestSafetyFixedInput_IndependentGolden(void);
static SafetyFixedFrequencyConfig TestSafetyFixedInput_MakeConfig(void)
{
    SafetyFixedFrequencyConfig config = {0};

    config.target_frequency_hz_x1000 = 5200000U;
    config.deadband_hz_x1000 = 1000U;
    config.min_speed_x100 = 10U;
    config.max_speed_x100 = 100U;
    config.error_full_scale_hz_x1000 = 10000U;
    config.stable_sample_count = 3U;
    return config;
}
static void TestSafetyFixedConfig_IsZero(
    const SafetyFixedFrequencyConfig *config)
{
    Cpu2Fixed_CaptureBytes(0U, config, 24U);
}
static void TestSafetyFixedConfig_Projection(void)
{
    SafetyConfigSourceSnapshot source =
        SafetyTest_MakeConfigSource();
    SafetyConfigSnapshot snapshot = {0};
    SafetyFixedFrequencyConfig config = {0};

    (void)Cpu2Fixed_CaptureU64(6U, (uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)), (uint64_t)(SAFETY_CONFIG_SNAPSHOT_RESULT_OK));
    (void)Cpu2Fixed_CaptureU64(7U, (uint64_t)(SafetyFixedFrequencyConfigProjection_Build(
                   &snapshot,
                   &config)), (uint64_t)(SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_OK));
    (void)Cpu2Fixed_CaptureU64(8U, (uint64_t)(config.target_frequency_hz_x1000), (uint64_t)(snapshot.target_frequency_hz_x1000));
    (void)Cpu2Fixed_CaptureU64(9U, (uint64_t)(config.deadband_hz_x1000), (uint64_t)(snapshot.deadband_hz_x1000));
    (void)Cpu2Fixed_CaptureU64(10U, (uint64_t)(config.min_speed_x100), (uint64_t)(snapshot.motion_command_min_raw));
    (void)Cpu2Fixed_CaptureU64(11U, (uint64_t)(config.max_speed_x100), (uint64_t)(snapshot.motion_command_max_raw));
    (void)Cpu2Fixed_CaptureU64(12U, (uint64_t)(config.error_full_scale_hz_x1000), (uint64_t)(snapshot.error_full_scale_hz_x1000));
    (void)Cpu2Fixed_CaptureU64(13U, (uint64_t)(config.stable_sample_count), (uint64_t)(snapshot.stable_sample_count));
    (void)Cpu2Fixed_CaptureU64(14U, (uint64_t)(SafetyFixedFrequency_ValidateConfig(&config)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));

    source.oil_level_frequency_hz = 6500U;
    source.oil_level_hysteresis_threshold_hz_x10 = 4500U;
    SafetyTest_SealConfigSource(&source);
    (void)Cpu2Fixed_CaptureU64(15U, (uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)), (uint64_t)(SAFETY_CONFIG_SNAPSHOT_RESULT_OK));
    (void)Cpu2Fixed_CaptureU64(16U, (uint64_t)(SafetyFixedFrequencyConfigProjection_Build(
                   &snapshot,
                   &config)), (uint64_t)(SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_OK));
    (void)Cpu2Fixed_CaptureU64(17U, (uint64_t)(config.target_frequency_hz_x1000), (uint64_t)(6500000U));
    (void)Cpu2Fixed_CaptureU64(18U, (uint64_t)(config.deadband_hz_x1000), (uint64_t)(450000U));
    (void)Cpu2Fixed_CaptureU64(19U, (uint64_t)(config.max_speed_x100), (uint64_t)(200U));
    return;
}
static void TestSafetyFixedConfig_OverlapGate(void)
{
    SafetyConfigSourceSnapshot source =
        SafetyTest_MakeConfigSource();
    SafetyConfigSnapshot snapshot = {0};
    SafetyConfigSnapshot snapshot_before = {0};
    TestSafetyFixedConfigAdjacentArena adjacent = {0};
    TestSafetyFixedConfigReverseAdjacentArena reverse_adjacent = {0};
    TestSafetyFixedConfigOverlapArena arena = {0};
    TestSafetyFixedConfigOverlapArena arena_before = {0};
    uint32_t rejected_layout_mask = 0U;

    (void)Cpu2Fixed_CaptureU64(20U, (uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)), (uint64_t)(SAFETY_CONFIG_SNAPSHOT_RESULT_OK));

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(&arena.snapshot, &snapshot, sizeof(snapshot));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    (void)Cpu2Fixed_CaptureU64(21U, (uint64_t)(SafetyFixedFrequencyConfigProjection_Build(
                   &arena.snapshot,
                   &arena.config)), (uint64_t)(SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Fixed_CaptureI32(22U, (int32_t)(memcmp(&arena, &arena_before, sizeof(arena))), (int32_t)(0));
    rejected_layout_mask |= UINT32_C(1) << 0U;

    (void)memset(&arena, 0x5A, sizeof(arena));
    (void)memcpy(&arena.snapshot, &snapshot, sizeof(snapshot));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    (void)Cpu2Fixed_CaptureU64(23U, (uint64_t)(SafetyFixedFrequencyConfigProjection_Build(
                   &arena.snapshot,
                   &arena.shifted_config.value)), (uint64_t)(SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Fixed_CaptureI32(24U, (int32_t)(memcmp(&arena, &arena_before, sizeof(arena))), (int32_t)(0));
    rejected_layout_mask |= UINT32_C(1) << 1U;

    (void)memset(&arena, 0x3C, sizeof(arena));
    (void)memcpy(&arena.shifted_snapshot.value, &snapshot, sizeof(snapshot));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    (void)Cpu2Fixed_CaptureU64(25U, (uint64_t)(SafetyFixedFrequencyConfigProjection_Build(
                   &arena.shifted_snapshot.value,
                   &arena.config)), (uint64_t)(SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Fixed_CaptureI32(26U, (int32_t)(memcmp(&arena, &arena_before, sizeof(arena))), (int32_t)(0));
    rejected_layout_mask |= UINT32_C(1) << 2U;
    (void)Cpu2Fixed_CaptureU64(27U, (uint64_t)(rejected_layout_mask), (uint64_t)(UINT32_C(0x7)));

    adjacent.snapshot = snapshot;
    (void)memset(&adjacent.config, 0xA5, sizeof(adjacent.config));
    (void)Cpu2Fixed_CaptureU64(28U, (uint64_t)(SafetyFixedFrequencyConfigProjection_Build(
                   &adjacent.snapshot,
                   &adjacent.config)), (uint64_t)(SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_OK));
    (void)Cpu2Fixed_CaptureU64(29U, (uint64_t)(SafetyFixedFrequency_ValidateConfig(&adjacent.config)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));

    reverse_adjacent.snapshot = snapshot;
    (void)memset(
        &reverse_adjacent.config, 0xA5, sizeof(reverse_adjacent.config));
    (void)Cpu2Fixed_CaptureU64(30U, (uint64_t)(SafetyFixedFrequencyConfigProjection_Build(
                   &reverse_adjacent.snapshot,
                   &reverse_adjacent.config)), (uint64_t)(SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_OK));
    (void)Cpu2Fixed_CaptureU64(31U, (uint64_t)(SafetyFixedFrequency_ValidateConfig(
                   &reverse_adjacent.config)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));

    (void)memcpy(&snapshot_before, &snapshot, sizeof(snapshot));
    (void)Cpu2Fixed_CaptureU64(32U, (uint64_t)(SafetyFixedFrequencyConfigProjection_Build(&snapshot, NULL)), (uint64_t)(SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Fixed_CaptureI32(33U, (int32_t)(memcmp(
                   &snapshot,
                   &snapshot_before,
                   sizeof(snapshot))), (int32_t)(0));
    return;
}
static void TestSafetyFixedConfig_InvalidSourceAndClear(void)
{
    SafetyConfigSourceSnapshot source =
        SafetyTest_MakeConfigSource();
    SafetyConfigSnapshot snapshot = {0};
    SafetyFixedFrequencyConfig config = {0};

    (void)Cpu2Fixed_CaptureU64(34U, (uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)), (uint64_t)(SAFETY_CONFIG_SNAPSHOT_RESULT_OK));
    (void)memset(&config, 0xA5, sizeof(config));
    (void)Cpu2Fixed_CaptureU64(35U, (uint64_t)(SafetyFixedFrequencyConfigProjection_Build(
                   NULL,
                   &config)), (uint64_t)(SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_INVALID_ARGUMENT));
    /* LEGACY_SITE_LINE 341 */ TestSafetyFixedConfig_IsZero(&config);
    (void)Cpu2Fixed_CaptureU64(36U, (uint64_t)(SafetyFixedFrequencyConfigProjection_Build(
                   &snapshot,
                   NULL)), (uint64_t)(SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_INVALID_ARGUMENT));

    snapshot.config_crc32c ^= 1UL;
    (void)memset(&config, 0xA5, sizeof(config));
    (void)Cpu2Fixed_CaptureU64(37U, (uint64_t)(SafetyFixedFrequencyConfigProjection_Build(
                   &snapshot,
                   &config)), (uint64_t)(SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_SOURCE_INVALID));
    /* LEGACY_SITE_LINE 353 */ TestSafetyFixedConfig_IsZero(&config);
    return;
}
static void TestSafetyFixedInput_IsZero(
    const SafetyFixedFrequencyInput *input)
{
    Cpu2Fixed_CaptureBytes(1U, input, 12U);
}
static void TestSafetyFixedInput_MatchesSource(
    const SafetyFixedFrequencyInput *input,
    const SafetyInputSnapshot *source_input)
{
(void)Cpu2Fixed_CaptureU64(3U, (uint64_t)(input->current_frequency_hz_x1000), (uint64_t)(source_input->frequency_hz_x1000));
(void)Cpu2Fixed_CaptureU64(4U, (uint64_t)(input->sample_counter), (uint64_t)(source_input->sensor_sample_counter));
(void)Cpu2Fixed_CaptureU64(5U, (uint64_t)(input->active_direction), (uint64_t)((SafetyFixedFrequencyDirection)source_input->motion_direction));
}
static void TestSafetyFixedInput_IsTransitionZero(
    const SafetyFixedFrequencyTransition *transition)
{
    Cpu2Fixed_CaptureBytes(2U, transition, 72U);
}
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
static SafetyFixedFrequencyInputProjectionResult TestSafetyFixedInput_BuildCurrent(
    const SafetyInputSnapshot *source_input,
    SafetyFixedFrequencyInput *out_input)
{
    SafetyFixedFrequencyInputProjectionContext context = {0};

    TestSafetyFixedInput_MakeContext(source_input, &context);

    return SafetyFixedFrequencyInputProjection_BuildForContext(
        source_input,
        &context,
        source_input->assembled_at_ms,
        out_input);
}
static void TestSafetyFixedInput_ExpectFailure(
    const SafetyInputSnapshot *source_input,
    const SafetyFixedFrequencyInputProjectionContext *context,
    uint64_t now_ms,
    SafetyFixedFrequencyInputProjectionResult expected_result)
{
    SafetyFixedFrequencyInput input = {0};

    (void)memset(&input, 0xA5, sizeof(input));
    (void)Cpu2Fixed_CaptureU64(38U, (uint64_t)(SafetyFixedFrequencyInputProjection_BuildForContext(
                   source_input,
                   context,
                   now_ms,
                   &input)), (uint64_t)(expected_result));
    /* LEGACY_SITE_LINE 446 */ TestSafetyFixedInput_IsZero(&input);
    return;
}
static void TestSafetyFixedInput_ExpectRejectedWithoutStep(
    const SafetyFixedFrequencyConfig *config,
    const SafetyInputSnapshot *source_input,
    const SafetyFixedFrequencyInputProjectionContext *context,
    uint64_t now_ms,
    SafetyFixedFrequencyState *state,
    SafetyFixedFrequencyInputProjectionResult expected_result)
{
    SafetyFixedFrequencyInput input = {0};
    SafetyFixedFrequencyTransition transition = {0};
    SafetyFixedFrequencyInputProjectionResult candidate_result = {0};
    uint32_t last_sample_counter_before = state->last_sample_counter;
    uint32_t stable_sample_count_before = state->stable_sample_count;
    uint8_t sample_seen_before = state->sample_seen;
    uint8_t result_valid_before = state->result_valid;
    uint32_t step_call_count = 0U;
    SafetyFixedFrequencyResult step_result = SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT;

    (void)memset(&input, 0xA5, sizeof(input));
    candidate_result = SafetyFixedFrequencyInputProjection_BuildForContext(
        source_input,
        context,
        now_ms,
        &input);
    if (candidate_result ==
        SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK) {
        step_call_count++;
        step_result = SafetyFixedFrequency_Step(
                       config,
                       &input,
                       state,
                       &transition);
        *state = transition.next_state;
    }
    (void)Cpu2Fixed_CaptureU64(148U, (uint64_t)(step_call_count), (uint64_t)(0U));
    (void)Cpu2Fixed_CaptureU64(149U, (uint64_t)(step_result), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));


    (void)Cpu2Fixed_CaptureU64(40U, (uint64_t)(candidate_result), (uint64_t)(expected_result));
    (void)Cpu2Fixed_CaptureU64(41U, (uint64_t)(step_call_count), (uint64_t)(0U));
    (void)Cpu2Fixed_CaptureU64(42U, (uint64_t)(state->last_sample_counter), (uint64_t)(last_sample_counter_before));
    (void)Cpu2Fixed_CaptureU64(43U, (uint64_t)(state->stable_sample_count), (uint64_t)(stable_sample_count_before));
    (void)Cpu2Fixed_CaptureU64(44U, (uint64_t)(state->sample_seen), (uint64_t)(sample_seen_before));
    (void)Cpu2Fixed_CaptureU64(45U, (uint64_t)(state->result_valid), (uint64_t)(result_valid_before));
    /* LEGACY_SITE_LINE 491 */ TestSafetyFixedInput_IsZero(&input);
    return;
}
static void TestSafetyFixedInput_Projection(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input = {0};
    SafetyFixedFrequencyInput first_input = {0};
    SafetyFixedFrequencyInput second_input = {0};

    (void)Cpu2Fixed_CaptureU64(46U, (uint64_t)(SafetyInputSnapshot_Build(&assembly, &source_input)), (uint64_t)(SAFETY_INPUT_SNAPSHOT_RESULT_OK));
    (void)Cpu2Fixed_CaptureU64(47U, (uint64_t)(TestSafetyFixedInput_BuildCurrent(
                   &source_input,
                   &first_input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK));
    (void)Cpu2Fixed_CaptureU64(48U, (uint64_t)(first_input.current_frequency_hz_x1000), (uint64_t)(assembly.sensor.frequency_hz_x1000));
    (void)Cpu2Fixed_CaptureU64(49U, (uint64_t)(first_input.sample_counter), (uint64_t)(assembly.sensor.sample_counter));
    (void)Cpu2Fixed_CaptureU64(50U, (uint64_t)(first_input.active_direction), (uint64_t)(SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED));
    source_input.frequency_hz_x1000++;
    (void)Cpu2Fixed_CaptureU64(51U, (uint64_t)(first_input.current_frequency_hz_x1000), (uint64_t)(assembly.sensor.frequency_hz_x1000));

    assembly.position.position_raw_count = 7000;
    assembly.position.generation_before++;
    assembly.position.generation_after++;
    assembly.position.value_receipt_tag++;
    (void)Cpu2Fixed_CaptureU64(52U, (uint64_t)(SafetyInputSnapshot_Build(&assembly, &source_input)), (uint64_t)(SAFETY_INPUT_SNAPSHOT_RESULT_OK));
    (void)Cpu2Fixed_CaptureU64(53U, (uint64_t)(TestSafetyFixedInput_BuildCurrent(
                   &source_input,
                   &second_input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK));
    (void)Cpu2Fixed_CaptureI32(54U, (int32_t)(memcmp(&first_input, &second_input, sizeof(first_input))), (int32_t)(0));
    return;
}
static void TestSafetyFixedInput_OverlapGate(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input = {0};
    SafetyInputSnapshot source_before = {0};
    SafetyFixedFrequencyInputProjectionContext context = {0};
    SafetyFixedFrequencyInputProjectionContext context_before = {0};
    SafetyFixedFrequencyInput out_input = {0};
    SafetyFixedFrequencyInput out_before = {0};
    TestSafetyFixedInputOverlapArena arena = {0};
    TestSafetyFixedInputOverlapArena arena_before = {0};
    TestSafetyFixedInputSourceContextAdjacent source_context = {0};
    TestSafetyFixedInputContextSourceAdjacent context_source = {0};
    TestSafetyFixedInputSourceOutputAdjacent source_output = {0};
    TestSafetyFixedInputOutputSourceAdjacent output_source = {0};
    TestSafetyFixedInputContextOutputAdjacent context_output = {0};
    TestSafetyFixedInputOutputContextAdjacent output_context = {0};
    uint32_t rejected_layout_mask = 0U;
    uint32_t null_overlap_mask = 0U;

    (void)Cpu2Fixed_CaptureU64(55U, (uint64_t)(SafetyInputSnapshot_Build(&assembly, &source_input)), (uint64_t)(SAFETY_INPUT_SNAPSHOT_RESULT_OK));
    TestSafetyFixedInput_MakeContext(&source_input, &context);
    source_before = source_input;
    (void)memcpy(&context_before, &context, sizeof(context_before));

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(&arena.source_input, &source_input, sizeof(source_input));
    arena_before = arena;
    (void)memset(&out_input, 0x5A, sizeof(out_input));
    out_before = out_input;
    (void)Cpu2Fixed_CaptureU64(56U, (uint64_t)(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &arena.source_input,
                   &arena.expected_context,
                   source_input.assembled_at_ms,
                   &out_input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Fixed_CaptureI32(57U, (int32_t)(memcmp(&arena, &arena_before, sizeof(arena))), (int32_t)(0));
    (void)Cpu2Fixed_CaptureI32(58U, (int32_t)(memcmp(&out_input, &out_before, sizeof(out_input))), (int32_t)(0));
    rejected_layout_mask |= UINT32_C(1) << 0U;

    (void)memset(&arena, 0x3C, sizeof(arena));
    (void)memcpy(&arena.source_input, &source_input, sizeof(source_input));
    arena_before = arena;
    out_input = out_before;
    (void)Cpu2Fixed_CaptureU64(59U, (uint64_t)(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &arena.source_input,
                   &arena.shifted_expected_context.value,
                   source_input.assembled_at_ms,
                   &out_input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Fixed_CaptureI32(60U, (int32_t)(memcmp(&arena, &arena_before, sizeof(arena))), (int32_t)(0));
    (void)Cpu2Fixed_CaptureI32(61U, (int32_t)(memcmp(&out_input, &out_before, sizeof(out_input))), (int32_t)(0));
    rejected_layout_mask |= UINT32_C(1) << 1U;

    (void)memset(&arena, 0xC3, sizeof(arena));
    (void)memcpy(&arena.expected_context, &context, sizeof(context));
    arena_before = arena;
    out_input = out_before;
    (void)Cpu2Fixed_CaptureU64(62U, (uint64_t)(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &arena.shifted_source_input.value,
                   &arena.expected_context,
                   source_input.assembled_at_ms,
                   &out_input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Fixed_CaptureI32(63U, (int32_t)(memcmp(&arena, &arena_before, sizeof(arena))), (int32_t)(0));
    (void)Cpu2Fixed_CaptureI32(64U, (int32_t)(memcmp(&out_input, &out_before, sizeof(out_input))), (int32_t)(0));
    rejected_layout_mask |= UINT32_C(1) << 2U;

    (void)memset(&arena, 0x96, sizeof(arena));
    (void)memcpy(&arena.source_input, &source_input, sizeof(source_input));
    arena_before = arena;
    (void)Cpu2Fixed_CaptureU64(65U, (uint64_t)(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &arena.source_input,
                   &context,
                   source_input.assembled_at_ms,
                   &arena.out_input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Fixed_CaptureI32(66U, (int32_t)(memcmp(&arena, &arena_before, sizeof(arena))), (int32_t)(0));
    (void)Cpu2Fixed_CaptureI32(67U, (int32_t)(memcmp(&context, &context_before, sizeof(context))), (int32_t)(0));
    rejected_layout_mask |= UINT32_C(1) << 3U;

    (void)memset(&arena, 0x69, sizeof(arena));
    (void)memcpy(&arena.source_input, &source_input, sizeof(source_input));
    arena_before = arena;
    (void)Cpu2Fixed_CaptureU64(68U, (uint64_t)(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &arena.source_input,
                   &context,
                   source_input.assembled_at_ms,
                   &arena.shifted_out_input.value)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Fixed_CaptureI32(69U, (int32_t)(memcmp(&arena, &arena_before, sizeof(arena))), (int32_t)(0));
    (void)Cpu2Fixed_CaptureI32(70U, (int32_t)(memcmp(&context, &context_before, sizeof(context))), (int32_t)(0));
    rejected_layout_mask |= UINT32_C(1) << 4U;

    (void)memset(&arena, 0xA6, sizeof(arena));
    arena.out_input = out_before;
    arena_before = arena;
    (void)Cpu2Fixed_CaptureU64(71U, (uint64_t)(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &arena.shifted_source_input.value,
                   &context,
                   source_input.assembled_at_ms,
                   &arena.out_input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Fixed_CaptureI32(72U, (int32_t)(memcmp(&arena, &arena_before, sizeof(arena))), (int32_t)(0));
    (void)Cpu2Fixed_CaptureI32(73U, (int32_t)(memcmp(&context, &context_before, sizeof(context))), (int32_t)(0));
    rejected_layout_mask |= UINT32_C(1) << 5U;

    (void)memset(&arena, 0x5A, sizeof(arena));
    (void)memcpy(&arena.expected_context, &context, sizeof(context));
    arena_before = arena;
    (void)Cpu2Fixed_CaptureU64(74U, (uint64_t)(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &source_input,
                   &arena.expected_context,
                   source_input.assembled_at_ms,
                   &arena.out_input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Fixed_CaptureI32(75U, (int32_t)(memcmp(&arena, &arena_before, sizeof(arena))), (int32_t)(0));
    (void)Cpu2Fixed_CaptureI32(76U, (int32_t)(memcmp(&source_input, &source_before, sizeof(source_input))), (int32_t)(0));
    rejected_layout_mask |= UINT32_C(1) << 6U;

    (void)memset(&arena, 0x78, sizeof(arena));
    (void)memcpy(&arena.expected_context, &context, sizeof(context));
    arena_before = arena;
    (void)Cpu2Fixed_CaptureU64(77U, (uint64_t)(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &source_input,
                   &arena.expected_context,
                   source_input.assembled_at_ms,
                   &arena.shifted_out_input.value)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Fixed_CaptureI32(78U, (int32_t)(memcmp(&arena, &arena_before, sizeof(arena))), (int32_t)(0));
    (void)Cpu2Fixed_CaptureI32(79U, (int32_t)(memcmp(&source_input, &source_before, sizeof(source_input))), (int32_t)(0));
    rejected_layout_mask |= UINT32_C(1) << 7U;

    (void)memset(&arena, 0x87, sizeof(arena));
    arena.out_input = out_before;
    arena_before = arena;
    (void)Cpu2Fixed_CaptureU64(80U, (uint64_t)(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &source_input,
                   &arena.shifted_expected_context.value,
                   source_input.assembled_at_ms,
                   &arena.out_input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Fixed_CaptureI32(81U, (int32_t)(memcmp(&arena, &arena_before, sizeof(arena))), (int32_t)(0));
    (void)Cpu2Fixed_CaptureI32(82U, (int32_t)(memcmp(&source_input, &source_before, sizeof(source_input))), (int32_t)(0));
    rejected_layout_mask |= UINT32_C(1) << 8U;
    (void)Cpu2Fixed_CaptureU64(83U, (uint64_t)(rejected_layout_mask), (uint64_t)(UINT32_C(0x1FF)));

    (void)memset(&arena, 0xB4, sizeof(arena));
    (void)memcpy(&arena.expected_context, &context, sizeof(context));
    arena_before = arena;
    (void)Cpu2Fixed_CaptureU64(84U, (uint64_t)(SafetyFixedFrequencyInputProjection_BuildForContext(
                   NULL,
                   &arena.expected_context,
                   source_input.assembled_at_ms,
                   &arena.out_input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Fixed_CaptureI32(85U, (int32_t)(memcmp(&arena, &arena_before, sizeof(arena))), (int32_t)(0));
    null_overlap_mask |= UINT32_C(1) << 0U;

    (void)memset(&arena, 0x4B, sizeof(arena));
    (void)memcpy(&arena.source_input, &source_input, sizeof(source_input));
    arena_before = arena;
    (void)Cpu2Fixed_CaptureU64(86U, (uint64_t)(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &arena.source_input,
                   NULL,
                   source_input.assembled_at_ms,
                   &arena.out_input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Fixed_CaptureI32(87U, (int32_t)(memcmp(&arena, &arena_before, sizeof(arena))), (int32_t)(0));
    null_overlap_mask |= UINT32_C(1) << 1U;

    (void)memset(&arena, 0xD2, sizeof(arena));
    (void)memcpy(&arena.source_input, &source_input, sizeof(source_input));
    arena_before = arena;
    (void)Cpu2Fixed_CaptureU64(88U, (uint64_t)(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &arena.source_input,
                   &arena.expected_context,
                   source_input.assembled_at_ms,
                   NULL)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Fixed_CaptureI32(89U, (int32_t)(memcmp(&arena, &arena_before, sizeof(arena))), (int32_t)(0));
    null_overlap_mask |= UINT32_C(1) << 2U;
    (void)Cpu2Fixed_CaptureU64(90U, (uint64_t)(null_overlap_mask), (uint64_t)(UINT32_C(0x7)));

    source_context.source_input = source_input;
    source_context.expected_context = context;
    (void)memset(&out_input, 0xA5, sizeof(out_input));
    (void)Cpu2Fixed_CaptureU64(91U, (uint64_t)(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &source_context.source_input,
                   &source_context.expected_context,
                   source_input.assembled_at_ms,
                   &out_input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK));
    /* LEGACY_SITE_LINE 727 */ TestSafetyFixedInput_MatchesSource(
        &out_input, &source_context.source_input);

    context_source.expected_context = context;
    context_source.source_input = source_input;
    (void)memset(&out_input, 0xA5, sizeof(out_input));
    (void)Cpu2Fixed_CaptureU64(92U, (uint64_t)(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &context_source.source_input,
                   &context_source.expected_context,
                   source_input.assembled_at_ms,
                   &out_input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK));
    /* LEGACY_SITE_LINE 739 */ TestSafetyFixedInput_MatchesSource(
        &out_input, &context_source.source_input);

    source_output.source_input = source_input;
    (void)memset(&source_output.out_input, 0xA5, sizeof(out_input));
    (void)Cpu2Fixed_CaptureU64(93U, (uint64_t)(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &source_output.source_input,
                   &context,
                   source_input.assembled_at_ms,
                   &source_output.out_input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK));
    /* LEGACY_SITE_LINE 750 */ TestSafetyFixedInput_MatchesSource(
        &source_output.out_input, &source_output.source_input);

    (void)memset(&output_source, 0xA5, sizeof(output_source));
    output_source.source_input = source_input;
    (void)Cpu2Fixed_CaptureU64(94U, (uint64_t)(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &output_source.source_input,
                   &context,
                   source_input.assembled_at_ms,
                   &output_source.out_input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK));
    /* LEGACY_SITE_LINE 761 */ TestSafetyFixedInput_MatchesSource(
        &output_source.out_input, &output_source.source_input);

    context_output.expected_context = context;
    (void)memset(&context_output.out_input, 0xA5, sizeof(out_input));
    (void)Cpu2Fixed_CaptureU64(95U, (uint64_t)(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &source_input,
                   &context_output.expected_context,
                   source_input.assembled_at_ms,
                   &context_output.out_input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK));
    /* LEGACY_SITE_LINE 772 */ TestSafetyFixedInput_MatchesSource(
        &context_output.out_input, &source_input);

    (void)memset(&output_context, 0xA5, sizeof(output_context));
    output_context.expected_context = context;
    (void)Cpu2Fixed_CaptureU64(96U, (uint64_t)(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &source_input,
                   &output_context.expected_context,
                   source_input.assembled_at_ms,
                   &output_context.out_input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK));
    /* LEGACY_SITE_LINE 783 */ TestSafetyFixedInput_MatchesSource(
        &output_context.out_input, &source_input);

    (void)Cpu2Fixed_CaptureI32(97U, (int32_t)(memcmp(&source_input, &source_before, sizeof(source_input))), (int32_t)(0));
    (void)Cpu2Fixed_CaptureI32(98U, (int32_t)(memcmp(&context, &context_before, sizeof(context))), (int32_t)(0));
    return;
}
static void TestSafetyFixedInput_ContextIdentityMatrix(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input = {0};
    SafetyFixedFrequencyInputProjectionContext base_context = {0};
    SafetyFixedFrequencyInputProjectionContext context = {0};

    (void)Cpu2Fixed_CaptureU64(99U, (uint64_t)(SafetyInputSnapshot_Build(&assembly, &source_input)), (uint64_t)(SAFETY_INPUT_SNAPSHOT_RESULT_OK));
    (void)Cpu2Fixed_CaptureU64(100U, (uint64_t)(SafetyInputSnapshot_IsValid(&source_input)), (uint64_t)(0U));
    TestSafetyFixedInput_MakeContext(&source_input, &base_context);

    context = base_context;
    context.boot_incarnation_id ^= UINT64_C(1);
    /* LEGACY_SITE_LINE 806 */ TestSafetyFixedInput_ExpectFailure(
                   &source_input,
                   &context,
                   source_input.assembled_at_ms,
                   SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_CONTEXT_MISMATCH);

    context = base_context;
    context.safety_session_epoch_id ^= UINT64_C(1);
    /* LEGACY_SITE_LINE 815 */ TestSafetyFixedInput_ExpectFailure(
                   &source_input,
                   &context,
                   source_input.assembled_at_ms,
                   SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_CONTEXT_MISMATCH);
    (void)Cpu2Fixed_CaptureU64(101U, (uint64_t)(SafetyInputSnapshot_IsValid(&source_input)), (uint64_t)(0U));

    context = base_context;
    context.time_domain_id ^= 1U;
    /* LEGACY_SITE_LINE 825 */ TestSafetyFixedInput_ExpectFailure(
                   &source_input,
                   &context,
                   source_input.assembled_at_ms,
                   SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_CONTEXT_MISMATCH);

    context = base_context;
    context.config_generation ^= 1U;
    /* LEGACY_SITE_LINE 834 */ TestSafetyFixedInput_ExpectFailure(
                   &source_input,
                   &context,
                   source_input.assembled_at_ms,
                   SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_CONTEXT_MISMATCH);

    context = base_context;
    context.config_crc32c ^= 1U;
    /* LEGACY_SITE_LINE 843 */ TestSafetyFixedInput_ExpectFailure(
                   &source_input,
                   &context,
                   source_input.assembled_at_ms,
                   SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_CONTEXT_MISMATCH);
    return;
}
static void TestSafetyFixedInput_ContextTimeMatrix(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input = {0};
    SafetyFixedFrequencyInputProjectionContext context = {0};
    SafetyFixedFrequencyInput input = {0};

    (void)Cpu2Fixed_CaptureU64(102U, (uint64_t)(SafetyInputSnapshot_Build(&assembly, &source_input)), (uint64_t)(SAFETY_INPUT_SNAPSHOT_RESULT_OK));
    TestSafetyFixedInput_MakeContext(&source_input, &context);

    (void)Cpu2Fixed_CaptureU64(103U, (uint64_t)(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &source_input,
                   &context,
                   source_input.assembled_at_ms,
                   &input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK));
    (void)Cpu2Fixed_CaptureU64(104U, (uint64_t)(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &source_input,
                   &context,
                   TEST_SAFETY_FIXED_INPUT_DEADLINE_MS - UINT64_C(1),
                   &input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK));

    /* LEGACY_SITE_LINE 877 */ TestSafetyFixedInput_ExpectFailure(
                   &source_input,
                   &context,
                   source_input.assembled_at_ms - UINT64_C(1),
                   SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_TIME_INVALID);
    /* LEGACY_SITE_LINE 883 */ TestSafetyFixedInput_ExpectFailure(
                   &source_input,
                   &context,
                   TEST_SAFETY_FIXED_INPUT_DEADLINE_MS,
                   SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_TIME_INVALID);
    /* LEGACY_SITE_LINE 889 */ TestSafetyFixedInput_ExpectFailure(
                   &source_input,
                   &context,
                   TEST_SAFETY_FIXED_INPUT_DEADLINE_MS + UINT64_C(1),
                   SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_TIME_INVALID);

    context.consume_deadline_ms = source_input.assembled_at_ms;
    /* LEGACY_SITE_LINE 897 */ TestSafetyFixedInput_ExpectFailure(
                   &source_input,
                   &context,
                   source_input.assembled_at_ms,
                   SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_TIME_INVALID);
    return;
}
static void TestSafetyFixedInput_Directions(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input = {0};
    SafetyFixedFrequencyInput input = {0};
    SafetyFixedFrequencyDirection direction = {0};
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
        (void)Cpu2Fixed_CaptureU64(105U, (uint64_t)(SafetyInputSnapshot_Build(&assembly, &source_input)), (uint64_t)(SAFETY_INPUT_SNAPSHOT_RESULT_OK));
        (void)Cpu2Fixed_CaptureU64(106U, (uint64_t)(TestSafetyFixedInput_BuildCurrent(
                       &source_input,
                       &input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK));
        (void)Cpu2Fixed_CaptureU64(107U, (uint64_t)(input.active_direction), (uint64_t)(direction));
    }
    return;
}
static void TestSafetyFixedInput_InvalidSourceAndClear(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input = {0};
    SafetyFixedFrequencyInputProjectionContext context = {0};
    SafetyFixedFrequencyInput input = {0};

    (void)Cpu2Fixed_CaptureU64(108U, (uint64_t)(SafetyInputSnapshot_Build(&assembly, &source_input)), (uint64_t)(SAFETY_INPUT_SNAPSHOT_RESULT_OK));
    TestSafetyFixedInput_MakeContext(&source_input, &context);
    (void)Cpu2Fixed_CaptureU64(109U, (uint64_t)(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &source_input,
                   &context,
                   source_input.assembled_at_ms,
                   NULL)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT));

    (void)memset(&input, 0xA5, sizeof(input));
    (void)Cpu2Fixed_CaptureU64(110U, (uint64_t)(SafetyFixedFrequencyInputProjection_BuildForContext(
                   NULL,
                   &context,
                   source_input.assembled_at_ms,
                   &input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT));
    /* LEGACY_SITE_LINE 960 */ TestSafetyFixedInput_IsZero(&input);

    (void)memset(&input, 0xA5, sizeof(input));
    (void)Cpu2Fixed_CaptureU64(111U, (uint64_t)(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &source_input,
                   NULL,
                   source_input.assembled_at_ms,
                   &input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT));
    /* LEGACY_SITE_LINE 969 */ TestSafetyFixedInput_IsZero(&input);

    source_input.frequency_hz_x1000++;
    context.safety_session_epoch_id ^= UINT64_C(1);
    context.consume_deadline_ms = source_input.assembled_at_ms;
    (void)memset(&input, 0xA5, sizeof(input));
    (void)Cpu2Fixed_CaptureU64(112U, (uint64_t)(SafetyFixedFrequencyInputProjection_BuildForContext(
                   &source_input,
                   &context,
                   source_input.assembled_at_ms,
                   &input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_SOURCE_INVALID));
    /* LEGACY_SITE_LINE 981 */ TestSafetyFixedInput_IsZero(&input);
    return;
}
static void TestSafetyFixedInput_ValueLimits(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input = {0};
    SafetyFixedFrequencyInput input = {0};

    assembly.sensor.sample_counter = UINT32_MAX - 1U;
    assembly.sensor.frequency_hz_x1000 = UINT32_MAX - 1U;
    assembly.sensor.value_receipt_tag = 17U;
    assembly.motion.actual_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN;
    assembly.motion.actual_speed_x100 = 200U;
    (void)Cpu2Fixed_CaptureU64(113U, (uint64_t)(SafetyInputSnapshot_Build(&assembly, &source_input)), (uint64_t)(SAFETY_INPUT_SNAPSHOT_RESULT_OK));
    (void)Cpu2Fixed_CaptureU64(114U, (uint64_t)(TestSafetyFixedInput_BuildCurrent(
                   &source_input,
                   &input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK));
    (void)Cpu2Fixed_CaptureU64(115U, (uint64_t)(input.current_frequency_hz_x1000), (uint64_t)(UINT32_MAX - 1U));
    (void)Cpu2Fixed_CaptureU64(116U, (uint64_t)(input.sample_counter), (uint64_t)(UINT32_MAX - 1U));
    (void)Cpu2Fixed_CaptureU64(117U, (uint64_t)(input.active_direction), (uint64_t)(SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN));
    return;
}
static void TestSafetyFixedInput_AlgorithmBoundary(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyFixedFrequencyConfig config = TestSafetyFixedInput_MakeConfig();
    SafetyInputSnapshot source_input = {0};
    SafetyFixedFrequencyInput input = {0};
    SafetyFixedFrequencyState state = {0};
    SafetyFixedFrequencyTransition transition = {0};

    assembly.motion.actual_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_UP;
    assembly.motion.actual_speed_x100 = 50U;
    (void)Cpu2Fixed_CaptureU64(118U, (uint64_t)(SafetyInputSnapshot_Build(&assembly, &source_input)), (uint64_t)(SAFETY_INPUT_SNAPSHOT_RESULT_OK));
    (void)Cpu2Fixed_CaptureU64(119U, (uint64_t)(TestSafetyFixedInput_BuildCurrent(
                   &source_input,
                   &input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK));
    (void)Cpu2Fixed_CaptureU64(120U, (uint64_t)(SafetyFixedFrequency_InitState(&state)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
    (void)Cpu2Fixed_CaptureU64(121U, (uint64_t)(SafetyFixedFrequency_Step(
                   &config,
                   &input,
                   &state,
                   &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
    (void)Cpu2Fixed_CaptureU64(122U, (uint64_t)(transition.control.action), (uint64_t)(SAFETY_FIXED_FREQUENCY_ACTION_STOP));
    (void)Cpu2Fixed_CaptureU64(123U, (uint64_t)(transition.next_state.stable_sample_count), (uint64_t)(0U));
    (void)Cpu2Fixed_CaptureU64(124U, (uint64_t)(transition.next_state.result_valid), (uint64_t)(0U));
    (void)Cpu2Fixed_CaptureU64(125U, (uint64_t)(transition.input.sample_counter), (uint64_t)(input.sample_counter));

    state = transition.next_state;
    assembly.sensor.generation_before++;
    assembly.sensor.generation_after++;
    assembly.sensor.value_receipt_tag++;
    assembly.motion.actual_direction =
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    assembly.motion.actual_speed_x100 = 0U;
    (void)Cpu2Fixed_CaptureU64(126U, (uint64_t)(SafetyInputSnapshot_Build(&assembly, &source_input)), (uint64_t)(SAFETY_INPUT_SNAPSHOT_RESULT_OK));
    (void)Cpu2Fixed_CaptureU64(127U, (uint64_t)(TestSafetyFixedInput_BuildCurrent(
                   &source_input,
                   &input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK));
    (void)Cpu2Fixed_CaptureU64(128U, (uint64_t)(SafetyFixedFrequency_Step(
                   &config,
                   &input,
                   &state,
                   &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_DUPLICATE_SAMPLE));
    /* LEGACY_SITE_LINE 1061 */ TestSafetyFixedInput_IsTransitionZero(&transition);
    return;
}
static void TestSafetyFixedInput_ContextFailureDoesNotAdvanceAlgorithm(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyFixedFrequencyConfig config = TestSafetyFixedInput_MakeConfig();
    SafetyInputSnapshot source_input = {0};
    SafetyFixedFrequencyInputProjectionContext base_context = {0};
    SafetyFixedFrequencyInputProjectionContext context = {0};
    SafetyFixedFrequencyInput input = {0};
    SafetyFixedFrequencyState state = {0};
    SafetyFixedFrequencyTransition transition = {0};

    (void)Cpu2Fixed_CaptureU64(129U, (uint64_t)(SafetyInputSnapshot_Build(&assembly, &source_input)), (uint64_t)(SAFETY_INPUT_SNAPSHOT_RESULT_OK));
    (void)Cpu2Fixed_CaptureU64(130U, (uint64_t)(TestSafetyFixedInput_BuildCurrent(
                   &source_input,
                   &input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK));
    (void)Cpu2Fixed_CaptureU64(131U, (uint64_t)(SafetyFixedFrequency_InitState(&state)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
    (void)Cpu2Fixed_CaptureU64(132U, (uint64_t)(SafetyFixedFrequency_Step(
                   &config,
                   &input,
                   &state,
                   &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
    (void)Cpu2Fixed_CaptureU64(133U, (uint64_t)(transition.next_state.stable_sample_count), (uint64_t)(1U));
    state = transition.next_state;

    assembly.sensor.sample_counter++;
    assembly.sensor.generation_before++;
    assembly.sensor.generation_after++;
    assembly.sensor.value_receipt_tag++;
    (void)Cpu2Fixed_CaptureU64(134U, (uint64_t)(SafetyInputSnapshot_Build(&assembly, &source_input)), (uint64_t)(SAFETY_INPUT_SNAPSHOT_RESULT_OK));
    TestSafetyFixedInput_MakeContext(&source_input, &base_context);

    context = base_context;
    context.safety_session_epoch_id ^= UINT64_C(1);
    /* LEGACY_SITE_LINE 1103 */ TestSafetyFixedInput_ExpectRejectedWithoutStep(
                   &config,
                   &source_input,
                   &context,
                   source_input.assembled_at_ms,
                   &state,
                   SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_CONTEXT_MISMATCH);

    context = base_context;
    /* LEGACY_SITE_LINE 1113 */ TestSafetyFixedInput_ExpectRejectedWithoutStep(
                   &config,
                   &source_input,
                   &context,
                   source_input.assembled_at_ms - UINT64_C(1),
                   &state,
                   SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_TIME_INVALID);

    context = base_context;
    context.consume_deadline_ms = source_input.assembled_at_ms;
    /* LEGACY_SITE_LINE 1124 */ TestSafetyFixedInput_ExpectRejectedWithoutStep(
                   &config,
                   &source_input,
                   &context,
                   source_input.assembled_at_ms,
                   &state,
                   SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_TIME_INVALID);
    return;
}
static void TestSafetyFixedInput_ThreeSampleIntegration(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyConfigSourceSnapshot source =
        SafetyTest_MakeConfigSource();
    SafetyConfigSnapshot config_snapshot = {0};
    SafetyFixedFrequencyConfig config = {0};
    SafetyInputSnapshot source_input = {0};
    SafetyFixedFrequencyInput input = {0};
    SafetyFixedFrequencyState state = {0};
    SafetyFixedFrequencyTransition transition = {0};
    uint32_t index;

    (void)Cpu2Fixed_CaptureU64(135U, (uint64_t)(SafetyConfigSnapshot_Build(&source, &config_snapshot)), (uint64_t)(SAFETY_CONFIG_SNAPSHOT_RESULT_OK));
    (void)Cpu2Fixed_CaptureU64(136U, (uint64_t)(SafetyFixedFrequencyConfigProjection_Build(
                   &config_snapshot,
                   &config)), (uint64_t)(SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_OK));
    assembly.context.config_generation =
        config_snapshot.source_param_generation;
    assembly.context.config_crc32c = config_snapshot.config_crc32c;
    (void)Cpu2Fixed_CaptureU64(137U, (uint64_t)(SafetyFixedFrequency_InitState(&state)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
    for (index = 0U; index < config.stable_sample_count; index++) {
        assembly.sensor.sample_counter = 41U + index;
        assembly.sensor.generation_before = 11U + index;
        assembly.sensor.generation_after = 11U + index;
        assembly.sensor.value_receipt_tag = 101U + index;
        assembly.position.position_raw_count = 5000 + (int32_t)index;
        (void)Cpu2Fixed_CaptureU64(138U, (uint64_t)(SafetyInputSnapshot_Build(&assembly, &source_input)), (uint64_t)(SAFETY_INPUT_SNAPSHOT_RESULT_OK));
        (void)Cpu2Fixed_CaptureU64(139U, (uint64_t)(TestSafetyFixedInput_BuildCurrent(
                       &source_input,
                       &input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK));
        (void)Cpu2Fixed_CaptureU64(140U, (uint64_t)(SafetyFixedFrequency_Step(
                       &config,
                       &input,
                       &state,
                       &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
        (void)Cpu2Fixed_CaptureU64(141U, (uint64_t)(transition.current_state.stable_sample_count), (uint64_t)(index));
        (void)Cpu2Fixed_CaptureU64(142U, (uint64_t)(transition.input.sample_counter), (uint64_t)(assembly.sensor.sample_counter));
        (void)Cpu2Fixed_CaptureU64(143U, (uint64_t)(transition.next_state.stable_sample_count), (uint64_t)((index + 1U)));
        (void)Cpu2Fixed_CaptureU64(144U, (uint64_t)(transition.control.action), (uint64_t)(SAFETY_FIXED_FREQUENCY_ACTION_NONE));
        state = transition.next_state;
    }
    (void)Cpu2Fixed_CaptureU64(145U, (uint64_t)(state.result_valid), (uint64_t)(1U));
    (void)Cpu2Fixed_CaptureU64(146U, (uint64_t)(transition.control.result_valid), (uint64_t)(1U));
    (void)Cpu2Fixed_CaptureU64(147U, (uint64_t)(transition.control.inside_deadband), (uint64_t)(1U));
    return;
}
static void TestSafetyFixedInput_IndependentGolden(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyConfigSourceSnapshot source = SafetyTest_MakeConfigSource();
    SafetyConfigSnapshot snapshot = {0};
    SafetyFixedFrequencyConfig config = {0};
    SafetyInputSnapshot source_input = {0};
    SafetyFixedFrequencyInput input = {0};
(void)Cpu2Fixed_CaptureU64(150U, (uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)), (uint64_t)(SAFETY_CONFIG_SNAPSHOT_RESULT_OK));
(void)Cpu2Fixed_CaptureU64(151U, (uint64_t)(SafetyFixedFrequencyConfigProjection_Build(&snapshot, &config)), (uint64_t)(SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_OK));
(void)Cpu2Fixed_CaptureU64(152U, (uint64_t)(SafetyInputSnapshot_Build(&assembly, &source_input)), (uint64_t)(SAFETY_INPUT_SNAPSHOT_RESULT_OK));
(void)Cpu2Fixed_CaptureU64(153U, (uint64_t)(TestSafetyFixedInput_BuildCurrent(&source_input, &input)), (uint64_t)(SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK));
(void)Cpu2Fixed_CaptureU64(154U, (uint64_t)(snapshot.config_crc32c), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(155U, (uint64_t)(source_input.content_crc32c), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(156U, (uint64_t)(source_input.content_crc32c_inverse), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(157U, (uint64_t)(config.target_frequency_hz_x1000), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(158U, (uint64_t)(config.deadband_hz_x1000), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(159U, (uint64_t)(config.min_speed_x100), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(160U, (uint64_t)(config.max_speed_x100), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(161U, (uint64_t)(config.error_full_scale_hz_x1000), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(162U, (uint64_t)(config.stable_sample_count), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(163U, (uint64_t)(input.current_frequency_hz_x1000), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(164U, (uint64_t)(input.sample_counter), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(165U, (uint64_t)(input.active_direction), (uint64_t)(0U));
    return;
}
Cpu2FixedObservation Cpu2Fixed_Case_001(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFixedConfig_Projection();
    return observed;
}
Cpu2FixedObservation Cpu2Fixed_Case_002(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFixedConfig_OverlapGate();
    return observed;
}
Cpu2FixedObservation Cpu2Fixed_Case_003(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFixedConfig_InvalidSourceAndClear();
    return observed;
}
Cpu2FixedObservation Cpu2Fixed_Case_004(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFixedInput_Projection();
    return observed;
}
Cpu2FixedObservation Cpu2Fixed_Case_005(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFixedInput_OverlapGate();
    return observed;
}
Cpu2FixedObservation Cpu2Fixed_Case_006(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFixedInput_ContextIdentityMatrix();
    return observed;
}
Cpu2FixedObservation Cpu2Fixed_Case_007(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFixedInput_ContextTimeMatrix();
    return observed;
}
Cpu2FixedObservation Cpu2Fixed_Case_008(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFixedInput_Directions();
    return observed;
}
Cpu2FixedObservation Cpu2Fixed_Case_009(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFixedInput_InvalidSourceAndClear();
    return observed;
}
Cpu2FixedObservation Cpu2Fixed_Case_010(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFixedInput_ValueLimits();
    return observed;
}
Cpu2FixedObservation Cpu2Fixed_Case_011(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFixedInput_AlgorithmBoundary();
    return observed;
}
Cpu2FixedObservation Cpu2Fixed_Case_012(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFixedInput_ContextFailureDoesNotAdvanceAlgorithm();
    return observed;
}
Cpu2FixedObservation Cpu2Fixed_Case_013(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFixedInput_ThreeSampleIntegration();
    return observed;
}
Cpu2FixedObservation Cpu2Fixed_Case_014(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFixedInput_IndependentGolden();
    return observed;
}
