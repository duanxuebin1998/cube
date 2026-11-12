#include "cpu2_fixed_frequency_observer.h"
#include <stddef.h>
#include <string.h>
static Cpu2FixedObservation observed;
static uint64_t Cpu2Fixed_CaptureU64(uint32_t source, uint64_t left, uint64_t right)
{
    (void)source;
    if (observed.value_count < 20U) {
        observed.left[observed.value_count] = left;
        observed.right[observed.value_count] = right;
        observed.value_count++;
    } else { observed.overflow = 1U; }
    return left;
}
static int32_t Cpu2Fixed_CaptureI32(uint32_t source, int32_t left, int32_t right)
{
    (void)source;
    if (observed.compare_count < 12U) {
        observed.comparison[observed.compare_count] = left;
        observed.comparison_right[observed.compare_count] = right;
        observed.compare_count++;
    } else { observed.overflow = 1U; }
    return left;
}
static int64_t Cpu2Fixed_CaptureI64(uint32_t source, int64_t left, int64_t right)
{
    (void)source;
    if (observed.signed_count < 2U) {
        observed.signed_left[observed.signed_count] = left;
        observed.signed_right[observed.signed_count] = right;
        observed.signed_count++;
    } else { observed.overflow = 1U; }
    return left;
}
_Static_assert(sizeof(SafetyFixedFrequencyConfig) == 24U, "config layout");
_Static_assert(sizeof(SafetyFixedFrequencyInput) == 12U, "input layout");
_Static_assert(sizeof(SafetyFixedFrequencyState) == 12U, "state layout");
_Static_assert(sizeof(SafetyFixedFrequencyTransition) == 72U, "transition layout");

static void TestSafetyFixedFrequency_IsTransitionZero(
    const SafetyFixedFrequencyTransition *transition);
static SafetyFixedFrequencyConfig TestSafetyFixedFrequency_MakeConfig(void);
static void TestSafetyFixedFrequency_ConfigValidation(void);
static void TestSafetyFixedFrequency_DirectionAndDeadband(void);
static void TestSafetyFixedFrequency_SpeedBoundaries(void);
static void TestSafetyFixedFrequency_StableAndDuplicate(void);
static void TestSafetyFixedFrequency_LeavingBandInvalidates(void);
static void TestSafetyFixedFrequency_StopBeforeReversal(void);
static void TestSafetyFixedFrequency_StateAndFailureClear(void);
static void TestSafetyFixedFrequency_InputOutputOverlap(void);
static void TestSafetyFixedFrequency_AdjacentObjects(void);
static void TestSafetyFixedFrequency_CanonicalTransition(void);
static void TestSafetyFixedFrequency_Golden_MATH_POSITIVE_FLOOR_THREE_SEVENTHS(void);
static void TestSafetyFixedFrequency_Golden_MATH_NEGATIVE_FLOOR_THREE_SEVENTHS(void);
static void TestSafetyFixedFrequency_Golden_MATH_FULL_UINT32_NEGATIVE_DIFFERENCE(void);
static void TestSafetyFixedFrequency_Golden_MATH_MAXIMUM_EQUAL_SPEED_LIMITS(void);
static void TestSafetyFixedFrequency_IsTransitionZero(
    const SafetyFixedFrequencyTransition *transition)
{
    SafetyFixedFrequencyTransition zero_transition = {0};
    (void)memset(&zero_transition, 0, sizeof(zero_transition));
(void)Cpu2Fixed_CaptureI32(0U, (int32_t)(memcmp(transition, &zero_transition, sizeof(*transition))), (int32_t)(0));
}
static SafetyFixedFrequencyConfig TestSafetyFixedFrequency_MakeConfig(void)
{
    SafetyFixedFrequencyConfig config = {0};

    config.target_frequency_hz_x1000 = 5200000U;
    config.deadband_hz_x1000 = 15000U;
    config.min_speed_x100 = 10U;
    config.max_speed_x100 = 200U;
    config.error_full_scale_hz_x1000 = 100000U;
    config.stable_sample_count = 3U;

    return config;
}
static void TestSafetyFixedFrequency_ConfigValidation(void)
{
    SafetyFixedFrequencyConfig config =
        TestSafetyFixedFrequency_MakeConfig();

    (void)Cpu2Fixed_CaptureU64(1U, (uint64_t)(SafetyFixedFrequency_ValidateConfig(&config)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
    (void)Cpu2Fixed_CaptureU64(2U, (uint64_t)(SafetyFixedFrequency_ValidateConfig((const SafetyFixedFrequencyConfig *)0)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT));

    config.target_frequency_hz_x1000 = 0U;
    (void)Cpu2Fixed_CaptureU64(3U, (uint64_t)(SafetyFixedFrequency_ValidateConfig(&config)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_INVALID_CONFIG));
    config = TestSafetyFixedFrequency_MakeConfig();
    config.deadband_hz_x1000 = config.target_frequency_hz_x1000;
    (void)Cpu2Fixed_CaptureU64(4U, (uint64_t)(SafetyFixedFrequency_ValidateConfig(&config)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_INVALID_CONFIG));
    config = TestSafetyFixedFrequency_MakeConfig();
    config.min_speed_x100 = 0U;
    (void)Cpu2Fixed_CaptureU64(5U, (uint64_t)(SafetyFixedFrequency_ValidateConfig(&config)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_INVALID_CONFIG));
    config = TestSafetyFixedFrequency_MakeConfig();
    config.max_speed_x100 = config.min_speed_x100 - 1U;
    (void)Cpu2Fixed_CaptureU64(6U, (uint64_t)(SafetyFixedFrequency_ValidateConfig(&config)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_INVALID_CONFIG));
    config = TestSafetyFixedFrequency_MakeConfig();
    config.error_full_scale_hz_x1000 = 0U;
    (void)Cpu2Fixed_CaptureU64(7U, (uint64_t)(SafetyFixedFrequency_ValidateConfig(&config)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_INVALID_CONFIG));
    config = TestSafetyFixedFrequency_MakeConfig();
    config.stable_sample_count = 0U;
    (void)Cpu2Fixed_CaptureU64(8U, (uint64_t)(SafetyFixedFrequency_ValidateConfig(&config)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_INVALID_CONFIG));

    return;
}
static void TestSafetyFixedFrequency_DirectionAndDeadband(void)
{
    SafetyFixedFrequencyConfig config =
        TestSafetyFixedFrequency_MakeConfig();
    SafetyFixedFrequencyState state = {0};
    SafetyFixedFrequencyInput input = {0};
    SafetyFixedFrequencyTransition transition = {0};

    (void)Cpu2Fixed_CaptureU64(9U, (uint64_t)(SafetyFixedFrequency_InitState(&state)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));

    input.current_frequency_hz_x1000 =
        config.target_frequency_hz_x1000 + config.deadband_hz_x1000;
    input.sample_counter = 1U;
    input.active_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    (void)Cpu2Fixed_CaptureU64(10U, (uint64_t)(SafetyFixedFrequency_Step(&config, &input, &state, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureU64(11U, (uint64_t)(transition.control.inside_deadband), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(12U, (uint64_t)(transition.control.action), (uint64_t)(SAFETY_FIXED_FREQUENCY_ACTION_NONE));
(void)Cpu2Fixed_CaptureU64(13U, (uint64_t)(transition.current_state.sample_seen), (uint64_t)(state.sample_seen));
(void)Cpu2Fixed_CaptureU64(14U, (uint64_t)(transition.input.sample_counter), (uint64_t)(input.sample_counter));

    state = transition.next_state;
    input.current_frequency_hz_x1000 =
        config.target_frequency_hz_x1000 + config.deadband_hz_x1000 + 1U;
    input.sample_counter = 2U;
    (void)Cpu2Fixed_CaptureU64(15U, (uint64_t)(SafetyFixedFrequency_Step(&config, &input, &state, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureU64(16U, (uint64_t)(transition.control.desired_direction), (uint64_t)(SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN));
(void)Cpu2Fixed_CaptureI64(17U, (int64_t)(transition.control.frequency_error_hz_x1000), (int64_t)(0LL));
(void)Cpu2Fixed_CaptureU64(18U, (uint64_t)(transition.control.action), (uint64_t)(SAFETY_FIXED_FREQUENCY_ACTION_MOVE));

    state = transition.next_state;
    input.current_frequency_hz_x1000 =
        config.target_frequency_hz_x1000 - config.deadband_hz_x1000 - 1U;
    input.sample_counter = 3U;
    (void)Cpu2Fixed_CaptureU64(19U, (uint64_t)(SafetyFixedFrequency_Step(&config, &input, &state, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureU64(20U, (uint64_t)(transition.control.desired_direction), (uint64_t)(SAFETY_FIXED_FREQUENCY_DIRECTION_UP));
(void)Cpu2Fixed_CaptureI64(21U, (int64_t)(transition.control.frequency_error_hz_x1000), (int64_t)(0LL));

    return;
}
static void TestSafetyFixedFrequency_SpeedBoundaries(void)
{
    SafetyFixedFrequencyConfig config =
        TestSafetyFixedFrequency_MakeConfig();
    SafetyFixedFrequencyState state = {0};
    SafetyFixedFrequencyInput input = {0};
    SafetyFixedFrequencyTransition transition = {0};

    (void)Cpu2Fixed_CaptureU64(22U, (uint64_t)(SafetyFixedFrequency_InitState(&state)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));

    input.current_frequency_hz_x1000 =
        config.target_frequency_hz_x1000 + config.deadband_hz_x1000 + 1U;
    input.sample_counter = 1U;
    input.active_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    (void)Cpu2Fixed_CaptureU64(23U, (uint64_t)(SafetyFixedFrequency_Step(&config, &input, &state, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureU64(24U, (uint64_t)(transition.control.requested_speed_x100), (uint64_t)(config.min_speed_x100));

    state = transition.next_state;
    input.current_frequency_hz_x1000 =
        config.target_frequency_hz_x1000 + config.deadband_hz_x1000 + 50000U;
    input.sample_counter = 2U;
    (void)Cpu2Fixed_CaptureU64(25U, (uint64_t)(SafetyFixedFrequency_Step(&config, &input, &state, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureU64(26U, (uint64_t)(transition.control.requested_speed_x100), (uint64_t)(105U));

    state = transition.next_state;
    input.current_frequency_hz_x1000 =
        config.target_frequency_hz_x1000 + config.deadband_hz_x1000 +
        config.error_full_scale_hz_x1000;
    input.sample_counter = 3U;
    (void)Cpu2Fixed_CaptureU64(27U, (uint64_t)(SafetyFixedFrequency_Step(&config, &input, &state, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureU64(28U, (uint64_t)(transition.control.requested_speed_x100), (uint64_t)(config.max_speed_x100));

    config.target_frequency_hz_x1000 = UINT32_MAX;
    config.deadband_hz_x1000 = 1U;
    config.min_speed_x100 = 1U;
    config.max_speed_x100 = UINT32_MAX;
    config.error_full_scale_hz_x1000 = UINT32_MAX;
    config.stable_sample_count = 1U;
    (void)Cpu2Fixed_CaptureU64(29U, (uint64_t)(SafetyFixedFrequency_InitState(&state)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
    input.current_frequency_hz_x1000 = 0U;
    input.sample_counter = UINT32_MAX;
    input.active_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    (void)Cpu2Fixed_CaptureU64(30U, (uint64_t)(SafetyFixedFrequency_Step(&config, &input, &state, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureU64(31U, (uint64_t)(transition.control.requested_speed_x100), (uint64_t)((UINT32_MAX - 1U)));
(void)Cpu2Fixed_CaptureI64(32U, (int64_t)(transition.control.frequency_error_hz_x1000), (int64_t)(-(int64_t)UINT32_MAX));

    return;
}
static void TestSafetyFixedFrequency_StableAndDuplicate(void)
{
    SafetyFixedFrequencyConfig config =
        TestSafetyFixedFrequency_MakeConfig();
    SafetyFixedFrequencyState state = {0};
    SafetyFixedFrequencyInput input = {0};
    SafetyFixedFrequencyTransition transition = {0};

    (void)Cpu2Fixed_CaptureU64(33U, (uint64_t)(SafetyFixedFrequency_InitState(&state)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
    input.current_frequency_hz_x1000 = config.target_frequency_hz_x1000;
    input.sample_counter = 7U;
    input.active_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN;
    (void)Cpu2Fixed_CaptureU64(34U, (uint64_t)(SafetyFixedFrequency_Step(&config, &input, &state, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureU64(35U, (uint64_t)(transition.control.action), (uint64_t)(SAFETY_FIXED_FREQUENCY_ACTION_STOP));
(void)Cpu2Fixed_CaptureU64(36U, (uint64_t)(transition.next_state.stable_sample_count), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(37U, (uint64_t)(transition.next_state.result_valid), (uint64_t)(0U));

    state = transition.next_state;
    input.sample_counter = 8U;
    input.active_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    (void)Cpu2Fixed_CaptureU64(38U, (uint64_t)(SafetyFixedFrequency_Step(&config, &input, &state, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureU64(39U, (uint64_t)(transition.next_state.stable_sample_count), (uint64_t)(1U));
(void)Cpu2Fixed_CaptureU64(40U, (uint64_t)(transition.next_state.result_valid), (uint64_t)(0U));

    state = transition.next_state;
    (void)memset(&transition, 0xA5, sizeof(transition));
    (void)Cpu2Fixed_CaptureU64(41U, (uint64_t)(SafetyFixedFrequency_Step(&config, &input, &state, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_DUPLICATE_SAMPLE));
/* LEGACY_SITE_LINE 272 */ TestSafetyFixedFrequency_IsTransitionZero(&transition);

    input.sample_counter = 9U;
    (void)Cpu2Fixed_CaptureU64(42U, (uint64_t)(SafetyFixedFrequency_Step(&config, &input, &state, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureU64(43U, (uint64_t)(transition.next_state.stable_sample_count), (uint64_t)(2U));
(void)Cpu2Fixed_CaptureU64(44U, (uint64_t)(transition.next_state.result_valid), (uint64_t)(0U));

    state = transition.next_state;
    input.sample_counter = 10U;
    (void)Cpu2Fixed_CaptureU64(45U, (uint64_t)(SafetyFixedFrequency_Step(&config, &input, &state, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureU64(46U, (uint64_t)(transition.next_state.stable_sample_count), (uint64_t)(3U));
(void)Cpu2Fixed_CaptureU64(47U, (uint64_t)(transition.next_state.result_valid), (uint64_t)(0U));

    state = transition.next_state;
    input.sample_counter = 11U;
    (void)Cpu2Fixed_CaptureU64(48U, (uint64_t)(SafetyFixedFrequency_Step(&config, &input, &state, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureU64(49U, (uint64_t)(transition.next_state.stable_sample_count), (uint64_t)(3U));
(void)Cpu2Fixed_CaptureU64(50U, (uint64_t)(transition.next_state.result_valid), (uint64_t)(0U));

    return;
}
static void TestSafetyFixedFrequency_LeavingBandInvalidates(void)
{
    SafetyFixedFrequencyConfig config =
        TestSafetyFixedFrequency_MakeConfig();
    SafetyFixedFrequencyState state = {0};
    SafetyFixedFrequencyInput input = {0};
    SafetyFixedFrequencyTransition transition = {0};
    uint32_t sample_counter;

    (void)Cpu2Fixed_CaptureU64(51U, (uint64_t)(SafetyFixedFrequency_InitState(&state)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
    input.current_frequency_hz_x1000 = config.target_frequency_hz_x1000;
    input.active_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    for (sample_counter = 1U;
         sample_counter <= config.stable_sample_count;
         sample_counter++) {
        input.sample_counter = sample_counter;
        (void)Cpu2Fixed_CaptureU64(52U, (uint64_t)(SafetyFixedFrequency_Step(
                &config, &input, &state, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
        state = transition.next_state;
    }
    (void)Cpu2Fixed_CaptureU64(53U, (uint64_t)(state.result_valid), (uint64_t)(0U));

    input.current_frequency_hz_x1000 =
        config.target_frequency_hz_x1000 + config.deadband_hz_x1000 + 1U;
    input.sample_counter = config.stable_sample_count + 1U;
    (void)Cpu2Fixed_CaptureU64(54U, (uint64_t)(SafetyFixedFrequency_Step(&config, &input, &state, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureU64(55U, (uint64_t)(transition.next_state.stable_sample_count), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(56U, (uint64_t)(transition.next_state.result_valid), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(57U, (uint64_t)(transition.control.result_valid), (uint64_t)(0U));

    return;
}
static void TestSafetyFixedFrequency_StopBeforeReversal(void)
{
    SafetyFixedFrequencyConfig config =
        TestSafetyFixedFrequency_MakeConfig();
    SafetyFixedFrequencyState state = {0};
    SafetyFixedFrequencyInput input = {0};
    SafetyFixedFrequencyTransition transition = {0};

    (void)Cpu2Fixed_CaptureU64(58U, (uint64_t)(SafetyFixedFrequency_InitState(&state)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
    input.current_frequency_hz_x1000 =
        config.target_frequency_hz_x1000 - config.deadband_hz_x1000 - 1U;
    input.sample_counter = 1U;
    input.active_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN;
    (void)Cpu2Fixed_CaptureU64(59U, (uint64_t)(SafetyFixedFrequency_Step(&config, &input, &state, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureU64(60U, (uint64_t)(transition.control.action), (uint64_t)(SAFETY_FIXED_FREQUENCY_ACTION_STOP));
(void)Cpu2Fixed_CaptureU64(61U, (uint64_t)(transition.control.desired_direction), (uint64_t)(SAFETY_FIXED_FREQUENCY_DIRECTION_UP));
(void)Cpu2Fixed_CaptureU64(62U, (uint64_t)(transition.control.requested_speed_x100), (uint64_t)(0U));

    state = transition.next_state;
    input.sample_counter = 2U;
    input.active_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    (void)Cpu2Fixed_CaptureU64(63U, (uint64_t)(SafetyFixedFrequency_Step(&config, &input, &state, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureU64(64U, (uint64_t)(transition.control.action), (uint64_t)(SAFETY_FIXED_FREQUENCY_ACTION_MOVE));
(void)Cpu2Fixed_CaptureU64(65U, (uint64_t)(transition.control.desired_direction), (uint64_t)(SAFETY_FIXED_FREQUENCY_DIRECTION_UP));
(void)Cpu2Fixed_CaptureU64(66U, (uint64_t)(transition.control.requested_speed_x100), (uint64_t)(config.min_speed_x100));

    return;
}
static void TestSafetyFixedFrequency_StateAndFailureClear(void)
{
    SafetyFixedFrequencyConfig config =
        TestSafetyFixedFrequency_MakeConfig();
    SafetyFixedFrequencyConfig config_before = {0};
    SafetyFixedFrequencyState state = {0};
    SafetyFixedFrequencyState state_before = {0};
    SafetyFixedFrequencyInput input = {0};
    SafetyFixedFrequencyInput input_before = {0};
    SafetyFixedFrequencyTransition transition = {0};

    (void)Cpu2Fixed_CaptureU64(67U, (uint64_t)(SafetyFixedFrequency_InitState(&state)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
    input.current_frequency_hz_x1000 = config.target_frequency_hz_x1000;
    input.sample_counter = 1U;
    input.active_direction = (SafetyFixedFrequencyDirection)99;
    (void)memset(&transition, 0xA5, sizeof(transition));
    (void)Cpu2Fixed_CaptureU64(68U, (uint64_t)(SafetyFixedFrequency_Step(
            &config, &input, &state, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT));
    /* LEGACY_SITE_LINE 430 */ TestSafetyFixedFrequency_IsTransitionZero(&transition);

    state.sample_seen = 1U;
    state.stable_sample_count = 0U;
    state.result_valid = 1U;
    input.active_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    (void)memset(&transition, 0xA5, sizeof(transition));
    (void)Cpu2Fixed_CaptureU64(69U, (uint64_t)(SafetyFixedFrequency_Step(
            &config, &input, &state, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_INVALID_STATE));
    /* LEGACY_SITE_LINE 444 */ TestSafetyFixedFrequency_IsTransitionZero(&transition);

    (void)Cpu2Fixed_CaptureU64(70U, (uint64_t)(SafetyFixedFrequency_InitState(&state)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
    config.target_frequency_hz_x1000 = 0U;
    (void)memset(&transition, 0xA5, sizeof(transition));
    (void)Cpu2Fixed_CaptureU64(71U, (uint64_t)(SafetyFixedFrequency_Step(&config, &input, &state, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_INVALID_CONFIG));
/* LEGACY_SITE_LINE 454 */ TestSafetyFixedFrequency_IsTransitionZero(&transition);

    config = TestSafetyFixedFrequency_MakeConfig();
    input.current_frequency_hz_x1000 = config.target_frequency_hz_x1000;
    input.sample_counter = 1U;
    input.active_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    (void)memcpy(&config_before, &config, sizeof(config_before));
    (void)memcpy(&input_before, &input, sizeof(input_before));
    (void)memcpy(&state_before, &state, sizeof(state_before));

    (void)memset(&transition, 0xA5, sizeof(transition));
    (void)Cpu2Fixed_CaptureU64(72U, (uint64_t)(SafetyFixedFrequency_Step(NULL, &input, &state, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT));
/* LEGACY_SITE_LINE 469 */ TestSafetyFixedFrequency_IsTransitionZero(&transition);
    (void)memset(&transition, 0xA5, sizeof(transition));
    (void)Cpu2Fixed_CaptureU64(73U, (uint64_t)(SafetyFixedFrequency_Step(&config, NULL, &state, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT));
/* LEGACY_SITE_LINE 475 */ TestSafetyFixedFrequency_IsTransitionZero(&transition);
    (void)memset(&transition, 0xA5, sizeof(transition));
    (void)Cpu2Fixed_CaptureU64(74U, (uint64_t)(SafetyFixedFrequency_Step(&config, &input, NULL, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT));
/* LEGACY_SITE_LINE 481 */ TestSafetyFixedFrequency_IsTransitionZero(&transition);
    (void)Cpu2Fixed_CaptureU64(75U, (uint64_t)(SafetyFixedFrequency_Step(NULL, NULL, NULL, NULL)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT));
(void)Cpu2Fixed_CaptureU64(76U, (uint64_t)(SafetyFixedFrequency_Step(&config, &input, &state, NULL)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Fixed_CaptureI32(77U, (int32_t)(memcmp(&config, &config_before, sizeof(config))), (int32_t)(0));
(void)Cpu2Fixed_CaptureI32(78U, (int32_t)(memcmp(&input, &input_before, sizeof(input))), (int32_t)(0));
(void)Cpu2Fixed_CaptureI32(79U, (int32_t)(memcmp(&state, &state_before, sizeof(state))), (int32_t)(0));

    (void)Cpu2Fixed_CaptureU64(80U, (uint64_t)(SafetyFixedFrequency_Step(
             &config, &input, &state, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureU64(81U, (uint64_t)(transition.current_state.last_sample_counter), (uint64_t)(state.last_sample_counter));
(void)Cpu2Fixed_CaptureU64(82U, (uint64_t)(transition.current_state.stable_sample_count), (uint64_t)(state.stable_sample_count));
(void)Cpu2Fixed_CaptureU64(83U, (uint64_t)(transition.input.current_frequency_hz_x1000), (uint64_t)(input.current_frequency_hz_x1000));
(void)Cpu2Fixed_CaptureU64(84U, (uint64_t)(transition.input.sample_counter), (uint64_t)(input.sample_counter));
(void)Cpu2Fixed_CaptureU64(85U, (uint64_t)(transition.input.active_direction), (uint64_t)(input.active_direction));
(void)Cpu2Fixed_CaptureU64(86U, (uint64_t)(transition.next_state.stable_sample_count), (uint64_t)(1U));
(void)Cpu2Fixed_CaptureU64(87U, (uint64_t)(transition.next_state.result_valid), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(88U, (uint64_t)(transition.control.stable_sample_count), (uint64_t)(transition.next_state.stable_sample_count));
(void)Cpu2Fixed_CaptureU64(89U, (uint64_t)(transition.control.result_valid), (uint64_t)(transition.next_state.result_valid));

    return;
}
static void TestSafetyFixedFrequency_InputOutputOverlap(void)
{
    typedef union {
        SafetyFixedFrequencyConfig config;
        SafetyFixedFrequencyInput input;
        SafetyFixedFrequencyState state;
        SafetyFixedFrequencyTransition transition;
    } TestSafetyFixedFrequencyExactOverlap;
    typedef union {
        SafetyFixedFrequencyConfig config;
        SafetyFixedFrequencyInput input;
        SafetyFixedFrequencyState state;
        struct {
            uint64_t prefix;
            SafetyFixedFrequencyTransition transition;
        } shifted;
    } TestSafetyFixedFrequencyOutputInsideInput;
    typedef union {
        SafetyFixedFrequencyTransition transition;
        struct {
            uint64_t prefix;
            SafetyFixedFrequencyConfig config;
        } shifted_config;
        struct {
            uint64_t prefix;
            SafetyFixedFrequencyInput input;
        } shifted_input;
        struct {
            uint64_t prefix;
            SafetyFixedFrequencyState state;
        } shifted_state;
    } TestSafetyFixedFrequencyInputInsideOutput;
    SafetyFixedFrequencyConfig config =
        TestSafetyFixedFrequency_MakeConfig();
    SafetyFixedFrequencyInput input = {0};
    SafetyFixedFrequencyState state = {0};
    TestSafetyFixedFrequencyExactOverlap exact_overlap = {0};
    TestSafetyFixedFrequencyExactOverlap exact_before = {0};
    TestSafetyFixedFrequencyOutputInsideInput output_inside_input = {0};
    TestSafetyFixedFrequencyOutputInsideInput output_inside_before = {0};
    TestSafetyFixedFrequencyInputInsideOutput input_inside_output = {0};
    TestSafetyFixedFrequencyInputInsideOutput input_inside_before = {0};
    uint32_t rejected_layout_mask = 0U;
    uint32_t null_overlap_mask = 0U;

    _Static_assert(
        offsetof(TestSafetyFixedFrequencyOutputInsideInput,
                 shifted.transition) < sizeof(SafetyFixedFrequencyConfig),
        "shifted output must overlap config");
    _Static_assert(
        offsetof(TestSafetyFixedFrequencyOutputInsideInput,
                 shifted.transition) < sizeof(SafetyFixedFrequencyInput),
        "shifted output must overlap input");
    _Static_assert(
        offsetof(TestSafetyFixedFrequencyOutputInsideInput,
                 shifted.transition) < sizeof(SafetyFixedFrequencyState),
        "shifted output must overlap state");
    _Static_assert(
        offsetof(TestSafetyFixedFrequencyOutputInsideInput,
                 shifted.transition) > 0U,
        "shifted output must start inside each input");
    _Static_assert(
        offsetof(TestSafetyFixedFrequencyInputInsideOutput,
                 shifted_config.config) > 0U,
        "shifted config must start inside output");
    _Static_assert(
        offsetof(TestSafetyFixedFrequencyInputInsideOutput,
                 shifted_input.input) > 0U,
        "shifted input must start inside output");
    _Static_assert(
        offsetof(TestSafetyFixedFrequencyInputInsideOutput,
                 shifted_state.state) > 0U,
        "shifted state must start inside output");
    _Static_assert(
        offsetof(TestSafetyFixedFrequencyInputInsideOutput,
                 shifted_config.config) <
            sizeof(SafetyFixedFrequencyTransition),
        "shifted config must overlap output");
    _Static_assert(
        offsetof(TestSafetyFixedFrequencyInputInsideOutput,
                 shifted_input.input) <
            sizeof(SafetyFixedFrequencyTransition),
        "shifted input must overlap output");
    _Static_assert(
        offsetof(TestSafetyFixedFrequencyInputInsideOutput,
                 shifted_state.state) <
            sizeof(SafetyFixedFrequencyTransition),
        "shifted state must overlap output");

    (void)Cpu2Fixed_CaptureU64(90U, (uint64_t)(SafetyFixedFrequency_InitState(&state)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
    input.current_frequency_hz_x1000 = config.target_frequency_hz_x1000;
    input.sample_counter = 1U;
    input.active_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;

    (void)memset(&exact_overlap, 0xA5, sizeof(exact_overlap));
    exact_overlap.config = config;
    (void)memcpy(&exact_before, &exact_overlap, sizeof(exact_before));
    (void)Cpu2Fixed_CaptureU64(91U, (uint64_t)(SafetyFixedFrequency_Step(
             &exact_overlap.config,
             &input,
             &state,
             &exact_overlap.transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT));
(void)Cpu2Fixed_CaptureI32(92U, (int32_t)(memcmp(&exact_overlap, &exact_before, sizeof(exact_overlap))), (int32_t)(0));
    rejected_layout_mask |= UINT32_C(1) << 0U;

    (void)memset(&output_inside_input, 0xA5, sizeof(output_inside_input));
    output_inside_input.config = config;
    (void)memcpy(
        &output_inside_before,
        &output_inside_input,
        sizeof(output_inside_before));
    (void)Cpu2Fixed_CaptureU64(93U, (uint64_t)(SafetyFixedFrequency_Step(
             &output_inside_input.config,
             &input,
             &state,
             &output_inside_input.shifted.transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT));
(void)Cpu2Fixed_CaptureI32(94U, (int32_t)(memcmp(
             &output_inside_input,
             &output_inside_before,
             sizeof(output_inside_input))), (int32_t)(0));
    rejected_layout_mask |= UINT32_C(1) << 1U;

    (void)memset(&input_inside_output, 0xA5, sizeof(input_inside_output));
    input_inside_output.shifted_config.config = config;
    (void)memcpy(
        &input_inside_before,
        &input_inside_output,
        sizeof(input_inside_before));
    (void)Cpu2Fixed_CaptureU64(95U, (uint64_t)(SafetyFixedFrequency_Step(
             &input_inside_output.shifted_config.config,
             &input,
             &state,
             &input_inside_output.transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT));
(void)Cpu2Fixed_CaptureI32(96U, (int32_t)(memcmp(
             &input_inside_output,
             &input_inside_before,
             sizeof(input_inside_output))), (int32_t)(0));
    rejected_layout_mask |= UINT32_C(1) << 2U;

    (void)memset(&exact_overlap, 0xA5, sizeof(exact_overlap));
    exact_overlap.input = input;
    (void)memcpy(&exact_before, &exact_overlap, sizeof(exact_before));
    (void)Cpu2Fixed_CaptureU64(97U, (uint64_t)(SafetyFixedFrequency_Step(
             &config,
             &exact_overlap.input,
             &state,
             &exact_overlap.transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT));
(void)Cpu2Fixed_CaptureI32(98U, (int32_t)(memcmp(&exact_overlap, &exact_before, sizeof(exact_overlap))), (int32_t)(0));
    rejected_layout_mask |= UINT32_C(1) << 3U;

    (void)memset(&output_inside_input, 0xA5, sizeof(output_inside_input));
    output_inside_input.input = input;
    (void)memcpy(
        &output_inside_before,
        &output_inside_input,
        sizeof(output_inside_before));
    (void)Cpu2Fixed_CaptureU64(99U, (uint64_t)(SafetyFixedFrequency_Step(
             &config,
             &output_inside_input.input,
             &state,
             &output_inside_input.shifted.transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT));
(void)Cpu2Fixed_CaptureI32(100U, (int32_t)(memcmp(
             &output_inside_input,
             &output_inside_before,
             sizeof(output_inside_input))), (int32_t)(0));
    rejected_layout_mask |= UINT32_C(1) << 4U;

    (void)memset(&input_inside_output, 0xA5, sizeof(input_inside_output));
    input_inside_output.shifted_input.input = input;
    (void)memcpy(
        &input_inside_before,
        &input_inside_output,
        sizeof(input_inside_before));
    (void)Cpu2Fixed_CaptureU64(101U, (uint64_t)(SafetyFixedFrequency_Step(
             &config,
             &input_inside_output.shifted_input.input,
             &state,
             &input_inside_output.transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT));
(void)Cpu2Fixed_CaptureI32(102U, (int32_t)(memcmp(
             &input_inside_output,
             &input_inside_before,
             sizeof(input_inside_output))), (int32_t)(0));
    rejected_layout_mask |= UINT32_C(1) << 5U;

    (void)memset(&exact_overlap, 0xA5, sizeof(exact_overlap));
    exact_overlap.state = state;
    (void)memcpy(&exact_before, &exact_overlap, sizeof(exact_before));
    (void)Cpu2Fixed_CaptureU64(103U, (uint64_t)(SafetyFixedFrequency_Step(
             &config,
             &input,
             &exact_overlap.state,
             &exact_overlap.transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT));
(void)Cpu2Fixed_CaptureI32(104U, (int32_t)(memcmp(&exact_overlap, &exact_before, sizeof(exact_overlap))), (int32_t)(0));
    rejected_layout_mask |= UINT32_C(1) << 6U;

    (void)memset(&output_inside_input, 0xA5, sizeof(output_inside_input));
    output_inside_input.state = state;
    (void)memcpy(
        &output_inside_before,
        &output_inside_input,
        sizeof(output_inside_before));
    (void)Cpu2Fixed_CaptureU64(105U, (uint64_t)(SafetyFixedFrequency_Step(
             &config,
             &input,
             &output_inside_input.state,
             &output_inside_input.shifted.transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT));
(void)Cpu2Fixed_CaptureI32(106U, (int32_t)(memcmp(
             &output_inside_input,
             &output_inside_before,
             sizeof(output_inside_input))), (int32_t)(0));
    rejected_layout_mask |= UINT32_C(1) << 7U;

    (void)memset(&input_inside_output, 0xA5, sizeof(input_inside_output));
    input_inside_output.shifted_state.state = state;
    (void)memcpy(
        &input_inside_before,
        &input_inside_output,
        sizeof(input_inside_before));
    (void)Cpu2Fixed_CaptureU64(107U, (uint64_t)(SafetyFixedFrequency_Step(
             &config,
             &input,
             &input_inside_output.shifted_state.state,
             &input_inside_output.transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT));
(void)Cpu2Fixed_CaptureI32(108U, (int32_t)(memcmp(
             &input_inside_output,
             &input_inside_before,
             sizeof(input_inside_output))), (int32_t)(0));
    rejected_layout_mask |= UINT32_C(1) << 8U;
    (void)Cpu2Fixed_CaptureU64(109U, (uint64_t)(rejected_layout_mask), (uint64_t)(UINT32_C(0x1FF)));

    (void)memset(&exact_overlap, 0xA5, sizeof(exact_overlap));
    exact_overlap.input = input;
    (void)memcpy(&exact_before, &exact_overlap, sizeof(exact_before));
    (void)Cpu2Fixed_CaptureU64(110U, (uint64_t)(SafetyFixedFrequency_Step(
             NULL,
             &exact_overlap.input,
             &state,
             &exact_overlap.transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT));
(void)Cpu2Fixed_CaptureI32(111U, (int32_t)(memcmp(&exact_overlap, &exact_before, sizeof(exact_overlap))), (int32_t)(0));
    null_overlap_mask |= UINT32_C(1) << 0U;

    (void)memset(&exact_overlap, 0xA5, sizeof(exact_overlap));
    exact_overlap.state = state;
    (void)memcpy(&exact_before, &exact_overlap, sizeof(exact_before));
    (void)Cpu2Fixed_CaptureU64(112U, (uint64_t)(SafetyFixedFrequency_Step(
             &config,
             NULL,
             &exact_overlap.state,
             &exact_overlap.transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT));
(void)Cpu2Fixed_CaptureI32(113U, (int32_t)(memcmp(&exact_overlap, &exact_before, sizeof(exact_overlap))), (int32_t)(0));
    null_overlap_mask |= UINT32_C(1) << 1U;

    (void)memset(&exact_overlap, 0xA5, sizeof(exact_overlap));
    exact_overlap.config = config;
    (void)memcpy(&exact_before, &exact_overlap, sizeof(exact_before));
    (void)Cpu2Fixed_CaptureU64(114U, (uint64_t)(SafetyFixedFrequency_Step(
             &exact_overlap.config,
             &input,
             NULL,
             &exact_overlap.transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT));
(void)Cpu2Fixed_CaptureI32(115U, (int32_t)(memcmp(&exact_overlap, &exact_before, sizeof(exact_overlap))), (int32_t)(0));
    null_overlap_mask |= UINT32_C(1) << 2U;

    (void)Cpu2Fixed_CaptureU64(116U, (uint64_t)(null_overlap_mask), (uint64_t)(UINT32_C(0x7)));
    return;
}
static void TestSafetyFixedFrequency_AdjacentObjects(void)
{
    typedef struct {
        SafetyFixedFrequencyConfig config;
        SafetyFixedFrequencyTransition transition;
    } TestSafetyFixedFrequencyConfigThenOutput;
    typedef struct {
        SafetyFixedFrequencyTransition transition;
        SafetyFixedFrequencyConfig config;
    } TestSafetyFixedFrequencyOutputThenConfig;
    typedef struct {
        uint32_t prefix;
        SafetyFixedFrequencyInput input;
        SafetyFixedFrequencyTransition transition;
    } TestSafetyFixedFrequencyInputThenOutput;
    typedef struct {
        SafetyFixedFrequencyTransition transition;
        SafetyFixedFrequencyInput input;
    } TestSafetyFixedFrequencyOutputThenInput;
    typedef struct {
        uint32_t prefix;
        SafetyFixedFrequencyState state;
        SafetyFixedFrequencyTransition transition;
    } TestSafetyFixedFrequencyStateThenOutput;
    typedef struct {
        SafetyFixedFrequencyTransition transition;
        SafetyFixedFrequencyState state;
    } TestSafetyFixedFrequencyOutputThenState;
    SafetyFixedFrequencyConfig config =
        TestSafetyFixedFrequency_MakeConfig();
    SafetyFixedFrequencyInput input = {0};
    SafetyFixedFrequencyState state = {0};
    TestSafetyFixedFrequencyConfigThenOutput config_then_output = {0};
    TestSafetyFixedFrequencyOutputThenConfig output_then_config = {0};
    TestSafetyFixedFrequencyInputThenOutput input_then_output = {0};
    TestSafetyFixedFrequencyOutputThenInput output_then_input = {0};
    TestSafetyFixedFrequencyStateThenOutput state_then_output = {0};
    TestSafetyFixedFrequencyOutputThenState output_then_state = {0};
    SafetyFixedFrequencyState state_before = {0};
    uint32_t adjacent_layout_mask = 0U;

    _Static_assert(
        offsetof(TestSafetyFixedFrequencyConfigThenOutput, transition) ==
            (offsetof(TestSafetyFixedFrequencyConfigThenOutput, config) +
             sizeof(SafetyFixedFrequencyConfig)),
        "config and following output must be adjacent");
    _Static_assert(
        offsetof(TestSafetyFixedFrequencyOutputThenConfig, config) ==
            (offsetof(TestSafetyFixedFrequencyOutputThenConfig, transition) +
             sizeof(SafetyFixedFrequencyTransition)),
        "output and following config must be adjacent");
    _Static_assert(
        offsetof(TestSafetyFixedFrequencyInputThenOutput, transition) ==
            (offsetof(TestSafetyFixedFrequencyInputThenOutput, input) +
             sizeof(SafetyFixedFrequencyInput)),
        "input and following output must be adjacent");
    _Static_assert(
        offsetof(TestSafetyFixedFrequencyOutputThenInput, input) ==
            (offsetof(TestSafetyFixedFrequencyOutputThenInput, transition) +
             sizeof(SafetyFixedFrequencyTransition)),
        "output and following input must be adjacent");
    _Static_assert(
        offsetof(TestSafetyFixedFrequencyStateThenOutput, transition) ==
            (offsetof(TestSafetyFixedFrequencyStateThenOutput, state) +
             sizeof(SafetyFixedFrequencyState)),
        "state and following output must be adjacent");
    _Static_assert(
        offsetof(TestSafetyFixedFrequencyOutputThenState, state) ==
            (offsetof(TestSafetyFixedFrequencyOutputThenState, transition) +
             sizeof(SafetyFixedFrequencyTransition)),
        "output and following state must be adjacent");

    (void)Cpu2Fixed_CaptureU64(117U, (uint64_t)(SafetyFixedFrequency_InitState(&state)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
    input.current_frequency_hz_x1000 = config.target_frequency_hz_x1000;
    input.sample_counter = 1U;
    input.active_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;

    (void)memset(&config_then_output, 0xA5, sizeof(config_then_output));
    config_then_output.config = config;
    (void)Cpu2Fixed_CaptureU64(118U, (uint64_t)(SafetyFixedFrequency_Step(
             &config_then_output.config,
             &input,
             &state,
             &config_then_output.transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureI32(119U, (int32_t)(memcmp(&config_then_output.config, &config, sizeof(config))), (int32_t)(0));
    adjacent_layout_mask |= UINT32_C(1) << 0U;

    (void)memset(&output_then_config, 0xA5, sizeof(output_then_config));
    output_then_config.config = config;
    (void)Cpu2Fixed_CaptureU64(120U, (uint64_t)(SafetyFixedFrequency_Step(
             &output_then_config.config,
             &input,
             &state,
             &output_then_config.transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureI32(121U, (int32_t)(memcmp(&output_then_config.config, &config, sizeof(config))), (int32_t)(0));
    adjacent_layout_mask |= UINT32_C(1) << 1U;

    (void)memset(&input_then_output, 0xA5, sizeof(input_then_output));
    input_then_output.prefix = UINT32_C(0x5A5A5A5A);
    input_then_output.input = input;
    (void)Cpu2Fixed_CaptureU64(122U, (uint64_t)(SafetyFixedFrequency_Step(
             &config,
             &input_then_output.input,
             &state,
             &input_then_output.transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureU64(123U, (uint64_t)(input_then_output.prefix), (uint64_t)(UINT32_C(0x5A5A5A5A)));
(void)Cpu2Fixed_CaptureI32(124U, (int32_t)(memcmp(&input_then_output.input, &input, sizeof(input))), (int32_t)(0));
    adjacent_layout_mask |= UINT32_C(1) << 2U;

    (void)memset(&output_then_input, 0xA5, sizeof(output_then_input));
    output_then_input.input = input;
    (void)Cpu2Fixed_CaptureU64(125U, (uint64_t)(SafetyFixedFrequency_Step(
             &config,
             &output_then_input.input,
             &state,
             &output_then_input.transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureI32(126U, (int32_t)(memcmp(&output_then_input.input, &input, sizeof(input))), (int32_t)(0));
    adjacent_layout_mask |= UINT32_C(1) << 3U;

    (void)memset(&state_then_output, 0xA5, sizeof(state_then_output));
    state_then_output.prefix = UINT32_C(0x5A5A5A5A);
    state_then_output.state = state;
    (void)memcpy(
        &state_before,
        &state_then_output.state,
        sizeof(state_before));
    (void)Cpu2Fixed_CaptureU64(127U, (uint64_t)(SafetyFixedFrequency_Step(
             &config,
             &input,
             &state_then_output.state,
             &state_then_output.transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureU64(128U, (uint64_t)(state_then_output.prefix), (uint64_t)(UINT32_C(0x5A5A5A5A)));
(void)Cpu2Fixed_CaptureI32(129U, (int32_t)(memcmp(
             &state_then_output.state,
             &state_before,
             sizeof(state_before))), (int32_t)(0));
    adjacent_layout_mask |= UINT32_C(1) << 4U;

    (void)memset(&output_then_state, 0xA5, sizeof(output_then_state));
    output_then_state.state = state;
    (void)memcpy(
        &state_before,
        &output_then_state.state,
        sizeof(state_before));
    (void)Cpu2Fixed_CaptureU64(130U, (uint64_t)(SafetyFixedFrequency_Step(
             &config,
             &input,
             &output_then_state.state,
             &output_then_state.transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureI32(131U, (int32_t)(memcmp(
             &output_then_state.state,
             &state_before,
             sizeof(state_before))), (int32_t)(0));
    adjacent_layout_mask |= UINT32_C(1) << 5U;

    (void)Cpu2Fixed_CaptureU64(132U, (uint64_t)(adjacent_layout_mask), (uint64_t)(UINT32_C(0x3F)));
    return;
}
static void TestSafetyFixedFrequency_CanonicalTransition(void)
{
    SafetyFixedFrequencyConfig config =
        TestSafetyFixedFrequency_MakeConfig();
    SafetyFixedFrequencyState state = {0};
    SafetyFixedFrequencyInput input = {0};
    SafetyFixedFrequencyTransition transition = {0};
    SafetyFixedFrequencyTransition mutation = {0};

    (void)Cpu2Fixed_CaptureU64(133U, (uint64_t)(SafetyFixedFrequency_InitState(&state)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
    input.current_frequency_hz_x1000 =
        config.target_frequency_hz_x1000 + config.deadband_hz_x1000 + 1U;
    input.sample_counter = 1U;
    input.active_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    (void)Cpu2Fixed_CaptureU64(134U, (uint64_t)(SafetyFixedFrequency_Step(
             &config, &input, &state, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureU64(135U, (uint64_t)(SafetyFixedFrequency_TransitionIsCanonical(
             &config, &transition)), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(136U, (uint64_t)(SafetyFixedFrequency_TransitionIsCanonical(NULL, &transition)), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(137U, (uint64_t)(SafetyFixedFrequency_TransitionIsCanonical(&config, NULL)), (uint64_t)(0U));

    mutation = transition;
    mutation.control.inside_deadband = 1U;
    (void)Cpu2Fixed_CaptureU64(138U, (uint64_t)(SafetyFixedFrequency_TransitionIsCanonical(&config, &mutation)), (uint64_t)(0U));
    mutation = transition;
    mutation.control.desired_direction =
        SAFETY_FIXED_FREQUENCY_DIRECTION_UP;
    (void)Cpu2Fixed_CaptureU64(139U, (uint64_t)(SafetyFixedFrequency_TransitionIsCanonical(&config, &mutation)), (uint64_t)(0U));
    mutation = transition;
    mutation.control.requested_speed_x100++;
    (void)Cpu2Fixed_CaptureU64(140U, (uint64_t)(SafetyFixedFrequency_TransitionIsCanonical(&config, &mutation)), (uint64_t)(0U));
    mutation = transition;
    mutation.next_state.stable_sample_count = 1U;
    mutation.control.stable_sample_count = 1U;
    (void)Cpu2Fixed_CaptureU64(141U, (uint64_t)(SafetyFixedFrequency_TransitionIsCanonical(&config, &mutation)), (uint64_t)(0U));

    return;
}
static void TestSafetyFixedFrequency_Golden_MATH_POSITIVE_FLOOR_THREE_SEVENTHS(void)
{
    SafetyFixedFrequencyConfig config = {100U, 5U, 1U, 6U, 7U, 3U};
    SafetyFixedFrequencyInput input = {108U, 41U, SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED};
    SafetyFixedFrequencyState state = {0};
    SafetyFixedFrequencyTransition transition = {0};
(void)Cpu2Fixed_CaptureU64(142U, (uint64_t)(SafetyFixedFrequency_InitState(&state)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureU64(143U, (uint64_t)(SafetyFixedFrequency_Step(&config, &input, &state, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureI64(144U, (int64_t)(transition.control.frequency_error_hz_x1000), (int64_t)(0U));
(void)Cpu2Fixed_CaptureU64(145U, (uint64_t)(transition.control.requested_speed_x100), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(146U, (uint64_t)(transition.control.action), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(147U, (uint64_t)(transition.control.desired_direction), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(148U, (uint64_t)(transition.control.inside_deadband), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(149U, (uint64_t)(transition.control.result_valid), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(150U, (uint64_t)(transition.next_state.stable_sample_count), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(151U, (uint64_t)(transition.next_state.last_sample_counter), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(152U, (uint64_t)(transition.next_state.sample_seen), (uint64_t)(0U));
    return;
}
static void TestSafetyFixedFrequency_Golden_MATH_NEGATIVE_FLOOR_THREE_SEVENTHS(void)
{
    SafetyFixedFrequencyConfig config = {100U, 5U, 1U, 6U, 7U, 3U};
    SafetyFixedFrequencyInput input = {92U, 41U, SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED};
    SafetyFixedFrequencyState state = {0};
    SafetyFixedFrequencyTransition transition = {0};
(void)Cpu2Fixed_CaptureU64(153U, (uint64_t)(SafetyFixedFrequency_InitState(&state)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureU64(154U, (uint64_t)(SafetyFixedFrequency_Step(&config, &input, &state, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureI64(155U, (int64_t)(transition.control.frequency_error_hz_x1000), (int64_t)(0U));
(void)Cpu2Fixed_CaptureU64(156U, (uint64_t)(transition.control.requested_speed_x100), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(157U, (uint64_t)(transition.control.action), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(158U, (uint64_t)(transition.control.desired_direction), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(159U, (uint64_t)(transition.control.inside_deadband), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(160U, (uint64_t)(transition.control.result_valid), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(161U, (uint64_t)(transition.next_state.stable_sample_count), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(162U, (uint64_t)(transition.next_state.last_sample_counter), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(163U, (uint64_t)(transition.next_state.sample_seen), (uint64_t)(0U));
    return;
}
static void TestSafetyFixedFrequency_Golden_MATH_FULL_UINT32_NEGATIVE_DIFFERENCE(void)
{
    SafetyFixedFrequencyConfig config = {4294967295U, 1U, 1U, 4294967295U, 4294967295U, 3U};
    SafetyFixedFrequencyInput input = {0U, 41U, SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED};
    SafetyFixedFrequencyState state = {0};
    SafetyFixedFrequencyTransition transition = {0};
(void)Cpu2Fixed_CaptureU64(164U, (uint64_t)(SafetyFixedFrequency_InitState(&state)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureU64(165U, (uint64_t)(SafetyFixedFrequency_Step(&config, &input, &state, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureI64(166U, (int64_t)(transition.control.frequency_error_hz_x1000), (int64_t)(0U));
(void)Cpu2Fixed_CaptureU64(167U, (uint64_t)(transition.control.requested_speed_x100), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(168U, (uint64_t)(transition.control.action), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(169U, (uint64_t)(transition.control.desired_direction), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(170U, (uint64_t)(transition.control.inside_deadband), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(171U, (uint64_t)(transition.control.result_valid), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(172U, (uint64_t)(transition.next_state.stable_sample_count), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(173U, (uint64_t)(transition.next_state.last_sample_counter), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(174U, (uint64_t)(transition.next_state.sample_seen), (uint64_t)(0U));
    return;
}
static void TestSafetyFixedFrequency_Golden_MATH_MAXIMUM_EQUAL_SPEED_LIMITS(void)
{
    SafetyFixedFrequencyConfig config = {2U, 1U, 4294967295U, 4294967295U, 4294967295U, 3U};
    SafetyFixedFrequencyInput input = {4294967295U, 41U, SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED};
    SafetyFixedFrequencyState state = {0};
    SafetyFixedFrequencyTransition transition = {0};
(void)Cpu2Fixed_CaptureU64(175U, (uint64_t)(SafetyFixedFrequency_InitState(&state)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureU64(176U, (uint64_t)(SafetyFixedFrequency_Step(&config, &input, &state, &transition)), (uint64_t)(SAFETY_FIXED_FREQUENCY_RESULT_OK));
(void)Cpu2Fixed_CaptureI64(177U, (int64_t)(transition.control.frequency_error_hz_x1000), (int64_t)(0U));
(void)Cpu2Fixed_CaptureU64(178U, (uint64_t)(transition.control.requested_speed_x100), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(179U, (uint64_t)(transition.control.action), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(180U, (uint64_t)(transition.control.desired_direction), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(181U, (uint64_t)(transition.control.inside_deadband), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(182U, (uint64_t)(transition.control.result_valid), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(183U, (uint64_t)(transition.next_state.stable_sample_count), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(184U, (uint64_t)(transition.next_state.last_sample_counter), (uint64_t)(0U));
(void)Cpu2Fixed_CaptureU64(185U, (uint64_t)(transition.next_state.sample_seen), (uint64_t)(0U));
    return;
}
Cpu2FixedObservation Cpu2Fixed_Case_001(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFixedFrequency_ConfigValidation();
    return observed;
}
Cpu2FixedObservation Cpu2Fixed_Case_002(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFixedFrequency_DirectionAndDeadband();
    return observed;
}
Cpu2FixedObservation Cpu2Fixed_Case_003(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFixedFrequency_SpeedBoundaries();
    return observed;
}
Cpu2FixedObservation Cpu2Fixed_Case_004(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFixedFrequency_StableAndDuplicate();
    return observed;
}
Cpu2FixedObservation Cpu2Fixed_Case_005(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFixedFrequency_LeavingBandInvalidates();
    return observed;
}
Cpu2FixedObservation Cpu2Fixed_Case_006(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFixedFrequency_StopBeforeReversal();
    return observed;
}
Cpu2FixedObservation Cpu2Fixed_Case_007(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFixedFrequency_StateAndFailureClear();
    return observed;
}
Cpu2FixedObservation Cpu2Fixed_Case_008(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFixedFrequency_InputOutputOverlap();
    return observed;
}
Cpu2FixedObservation Cpu2Fixed_Case_009(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFixedFrequency_AdjacentObjects();
    return observed;
}
Cpu2FixedObservation Cpu2Fixed_Case_010(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFixedFrequency_CanonicalTransition();
    return observed;
}
Cpu2FixedObservation Cpu2Fixed_Case_011(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFixedFrequency_Golden_MATH_POSITIVE_FLOOR_THREE_SEVENTHS();
    return observed;
}
Cpu2FixedObservation Cpu2Fixed_Case_012(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFixedFrequency_Golden_MATH_NEGATIVE_FLOOR_THREE_SEVENTHS();
    return observed;
}
Cpu2FixedObservation Cpu2Fixed_Case_013(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFixedFrequency_Golden_MATH_FULL_UINT32_NEGATIVE_DIFFERENCE();
    return observed;
}
Cpu2FixedObservation Cpu2Fixed_Case_014(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFixedFrequency_Golden_MATH_MAXIMUM_EQUAL_SPEED_LIMITS();
    return observed;
}

_Static_assert(UINTPTR_MAX <= UINT64_MAX, "raw pointer capture width");

Cpu2FixedCanonicalAliasRawObservation Cpu2Fixed_ObserveCanonicalAlias(
    const SafetyFixedFrequencyTransition *transition)
{
    Cpu2FixedCanonicalAliasRawObservation observation;
    const SafetyFixedFrequencyConfig *config =
        (const SafetyFixedFrequencyConfig *)(const void *)transition;

    observation.config_address = (uint64_t)(uintptr_t)(const void *)config;
    observation.transition_address = (uint64_t)(uintptr_t)(const void *)transition;
    observation.canonical_result =
        SafetyFixedFrequency_TransitionIsCanonical(config, transition);
    return observation;
}
