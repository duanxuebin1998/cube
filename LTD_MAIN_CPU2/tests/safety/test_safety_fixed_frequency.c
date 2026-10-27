/*
 * 测试职责：验证可复用定频纯算法的配置、方向、速度、稳定和换向边界。
 * 执行边界：本文件是主机测试，不访问 HAL、全局测量状态或真实电机。
 */
#include "safety_fixed_frequency.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* 验证失败调用没有保留任何旧转换字节。 */
static uint8_t TestSafetyFixedFrequency_IsTransitionZero(
    const SafetyFixedFrequencyTransition *transition)
{
    SafetyFixedFrequencyTransition zero_transition;

    (void)memset(&zero_transition, 0, sizeof(zero_transition));

    return (memcmp(transition, &zero_transition, sizeof(*transition)) == 0) ?
           1U : 0U;
}

/*
 * 函数用途：生成其余测试共用的一组有效定频配置。
 * 调用场景：各独立测试准备输入时调用。
 * 关键约束：测试单位与生产接口保持一致，不做隐式浮点换算。
 */
static SafetyFixedFrequencyConfig TestSafetyFixedFrequency_MakeConfig(void)
{
    SafetyFixedFrequencyConfig config;

    config.target_frequency_hz_x1000 = 5200000U;
    config.deadband_hz_x1000 = 15000U;
    config.min_speed_x100 = 10U;
    config.max_speed_x100 = 200U;
    config.error_full_scale_hz_x1000 = 100000U;
    config.stable_sample_count = 3U;

    return config;
}

/*
 * 函数用途：验证所有必需配置字段及上下界关系均被失败关闭。
 * 调用场景：主机测试入口的配置校验用例。
 * 关键约束：每次只破坏一个字段，避免用例失败原因相互遮蔽。
 */
static uint32_t TestSafetyFixedFrequency_ConfigValidation(void)
{
    SafetyFixedFrequencyConfig config =
        TestSafetyFixedFrequency_MakeConfig();

    if (SafetyFixedFrequency_ValidateConfig(&config) !=
        SAFETY_FIXED_FREQUENCY_RESULT_OK) {
        return 1U;
    }
    if (SafetyFixedFrequency_ValidateConfig((const SafetyFixedFrequencyConfig *)0) !=
        SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT) {
        return 1U;
    }

    config.target_frequency_hz_x1000 = 0U;
    if (SafetyFixedFrequency_ValidateConfig(&config) !=
        SAFETY_FIXED_FREQUENCY_RESULT_INVALID_CONFIG) {
        return 1U;
    }
    config = TestSafetyFixedFrequency_MakeConfig();
    config.deadband_hz_x1000 = config.target_frequency_hz_x1000;
    if (SafetyFixedFrequency_ValidateConfig(&config) !=
        SAFETY_FIXED_FREQUENCY_RESULT_INVALID_CONFIG) {
        return 1U;
    }
    config = TestSafetyFixedFrequency_MakeConfig();
    config.min_speed_x100 = 0U;
    if (SafetyFixedFrequency_ValidateConfig(&config) !=
        SAFETY_FIXED_FREQUENCY_RESULT_INVALID_CONFIG) {
        return 1U;
    }
    config = TestSafetyFixedFrequency_MakeConfig();
    config.max_speed_x100 = config.min_speed_x100 - 1U;
    if (SafetyFixedFrequency_ValidateConfig(&config) !=
        SAFETY_FIXED_FREQUENCY_RESULT_INVALID_CONFIG) {
        return 1U;
    }
    config = TestSafetyFixedFrequency_MakeConfig();
    config.error_full_scale_hz_x1000 = 0U;
    if (SafetyFixedFrequency_ValidateConfig(&config) !=
        SAFETY_FIXED_FREQUENCY_RESULT_INVALID_CONFIG) {
        return 1U;
    }
    config = TestSafetyFixedFrequency_MakeConfig();
    config.stable_sample_count = 0U;
    if (SafetyFixedFrequency_ValidateConfig(&config) !=
        SAFETY_FIXED_FREQUENCY_RESULT_INVALID_CONFIG) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证目标两侧的运动方向和死区闭区间语义。
 * 调用场景：主机测试入口的方向与边界用例。
 * 关键约束：死区上下边界均应停止，边界外一个最小单位才允许运动。
 */
static uint32_t TestSafetyFixedFrequency_DirectionAndDeadband(void)
{
    SafetyFixedFrequencyConfig config =
        TestSafetyFixedFrequency_MakeConfig();
    SafetyFixedFrequencyState state;
    SafetyFixedFrequencyInput input;
    SafetyFixedFrequencyTransition transition;

    if (SafetyFixedFrequency_InitState(&state) !=
        SAFETY_FIXED_FREQUENCY_RESULT_OK) {
        return 1U;
    }

    input.current_frequency_hz_x1000 =
        config.target_frequency_hz_x1000 + config.deadband_hz_x1000;
    input.sample_counter = 1U;
    input.active_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    if ((SafetyFixedFrequency_Step(&config, &input, &state, &transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_OK) ||
        (transition.control.inside_deadband == 0U) ||
        (transition.control.action != SAFETY_FIXED_FREQUENCY_ACTION_NONE) ||
        (transition.current_state.sample_seen != state.sample_seen) ||
        (transition.input.sample_counter != input.sample_counter)) {
        return 1U;
    }

    state = transition.next_state;
    input.current_frequency_hz_x1000 =
        config.target_frequency_hz_x1000 + config.deadband_hz_x1000 + 1U;
    input.sample_counter = 2U;
    if ((SafetyFixedFrequency_Step(&config, &input, &state, &transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_OK) ||
        (transition.control.desired_direction !=
         SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN) ||
        (transition.control.frequency_error_hz_x1000 <= 0LL) ||
        (transition.control.action != SAFETY_FIXED_FREQUENCY_ACTION_MOVE)) {
        return 1U;
    }

    state = transition.next_state;
    input.current_frequency_hz_x1000 =
        config.target_frequency_hz_x1000 - config.deadband_hz_x1000 - 1U;
    input.sample_counter = 3U;
    if ((SafetyFixedFrequency_Step(&config, &input, &state, &transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_OK) ||
        (transition.control.desired_direction !=
         SAFETY_FIXED_FREQUENCY_DIRECTION_UP) ||
        (transition.control.frequency_error_hz_x1000 >= 0LL)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证整数比例速度的最小值、中点、饱和和大数乘法路径。
 * 调用场景：主机测试入口的速度计算用例。
 * 关键约束：期望值按向下取整的整数线性插值计算，不使用浮点容差。
 */
static uint32_t TestSafetyFixedFrequency_SpeedBoundaries(void)
{
    SafetyFixedFrequencyConfig config =
        TestSafetyFixedFrequency_MakeConfig();
    SafetyFixedFrequencyState state;
    SafetyFixedFrequencyInput input;
    SafetyFixedFrequencyTransition transition;

    if (SafetyFixedFrequency_InitState(&state) !=
        SAFETY_FIXED_FREQUENCY_RESULT_OK) {
        return 1U;
    }

    input.current_frequency_hz_x1000 =
        config.target_frequency_hz_x1000 + config.deadband_hz_x1000 + 1U;
    input.sample_counter = 1U;
    input.active_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    if ((SafetyFixedFrequency_Step(&config, &input, &state, &transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_OK) ||
        (transition.control.requested_speed_x100 != config.min_speed_x100)) {
        return 1U;
    }

    state = transition.next_state;
    input.current_frequency_hz_x1000 =
        config.target_frequency_hz_x1000 + config.deadband_hz_x1000 + 50000U;
    input.sample_counter = 2U;
    if ((SafetyFixedFrequency_Step(&config, &input, &state, &transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_OK) ||
        (transition.control.requested_speed_x100 != 105U)) {
        return 1U;
    }

    state = transition.next_state;
    input.current_frequency_hz_x1000 =
        config.target_frequency_hz_x1000 + config.deadband_hz_x1000 +
        config.error_full_scale_hz_x1000;
    input.sample_counter = 3U;
    if ((SafetyFixedFrequency_Step(&config, &input, &state, &transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_OK) ||
        (transition.control.requested_speed_x100 != config.max_speed_x100)) {
        return 1U;
    }

    config.target_frequency_hz_x1000 = UINT32_MAX;
    config.deadband_hz_x1000 = 1U;
    config.min_speed_x100 = 1U;
    config.max_speed_x100 = UINT32_MAX;
    config.error_full_scale_hz_x1000 = UINT32_MAX;
    config.stable_sample_count = 1U;
    if (SafetyFixedFrequency_InitState(&state) !=
        SAFETY_FIXED_FREQUENCY_RESULT_OK) {
        return 1U;
    }
    input.current_frequency_hz_x1000 = 0U;
    input.sample_counter = UINT32_MAX;
    input.active_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    if ((SafetyFixedFrequency_Step(&config, &input, &state, &transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_OK) ||
        (transition.control.requested_speed_x100 != (UINT32_MAX - 1U)) ||
        (transition.control.frequency_error_hz_x1000 !=
         -(int64_t)UINT32_MAX)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证稳定计数只由不重复的新样本推进并在阈值处饱和。
 * 调用场景：主机测试入口的样本去重和结果发布用例。
 * 关键约束：重复计数器不得改变下一状态，也不得产生新的运动或停机动作。
 */
static uint32_t TestSafetyFixedFrequency_StableAndDuplicate(void)
{
    SafetyFixedFrequencyConfig config =
        TestSafetyFixedFrequency_MakeConfig();
    SafetyFixedFrequencyState state;
    SafetyFixedFrequencyInput input;
    SafetyFixedFrequencyTransition transition;

    if (SafetyFixedFrequency_InitState(&state) !=
        SAFETY_FIXED_FREQUENCY_RESULT_OK) {
        return 1U;
    }
    input.current_frequency_hz_x1000 = config.target_frequency_hz_x1000;
    input.sample_counter = 7U;
    input.active_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN;
    if ((SafetyFixedFrequency_Step(&config, &input, &state, &transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_OK) ||
        (transition.control.action != SAFETY_FIXED_FREQUENCY_ACTION_STOP) ||
        (transition.next_state.stable_sample_count != 0U) ||
        (transition.next_state.result_valid != 0U)) {
        return 1U;
    }

    state = transition.next_state;
    input.sample_counter = 8U;
    input.active_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    if ((SafetyFixedFrequency_Step(&config, &input, &state, &transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_OK) ||
        (transition.next_state.stable_sample_count != 1U) ||
        (transition.next_state.result_valid != 0U)) {
        return 1U;
    }

    state = transition.next_state;
    (void)memset(&transition, 0xA5, sizeof(transition));
    if ((SafetyFixedFrequency_Step(&config, &input, &state, &transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_DUPLICATE_SAMPLE) ||
        (TestSafetyFixedFrequency_IsTransitionZero(&transition) == 0U)) {
        return 1U;
    }

    input.sample_counter = 9U;
    if ((SafetyFixedFrequency_Step(&config, &input, &state, &transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_OK) ||
        (transition.next_state.stable_sample_count != 2U) ||
        (transition.next_state.result_valid != 0U)) {
        return 1U;
    }

    state = transition.next_state;
    input.sample_counter = 10U;
    if ((SafetyFixedFrequency_Step(&config, &input, &state, &transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_OK) ||
        (transition.next_state.stable_sample_count != 3U) ||
        (transition.next_state.result_valid == 0U)) {
        return 1U;
    }

    state = transition.next_state;
    input.sample_counter = 11U;
    if ((SafetyFixedFrequency_Step(&config, &input, &state, &transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_OK) ||
        (transition.next_state.stable_sample_count != 3U) ||
        (transition.next_state.result_valid == 0U)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证已发布结果在首个死区外新样本到达时立即失效。
 * 调用场景：主机测试入口的持续跟踪用例。
 * 关键约束：失效与运动动作在同一步完成，不允许保留旧位置有效标志。
 */
static uint32_t TestSafetyFixedFrequency_LeavingBandInvalidates(void)
{
    SafetyFixedFrequencyConfig config =
        TestSafetyFixedFrequency_MakeConfig();
    SafetyFixedFrequencyState state;
    SafetyFixedFrequencyInput input;
    SafetyFixedFrequencyTransition transition;
    uint32_t sample_counter;

    if (SafetyFixedFrequency_InitState(&state) !=
        SAFETY_FIXED_FREQUENCY_RESULT_OK) {
        return 1U;
    }
    input.current_frequency_hz_x1000 = config.target_frequency_hz_x1000;
    input.active_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    for (sample_counter = 1U;
         sample_counter <= config.stable_sample_count;
         sample_counter++) {
        input.sample_counter = sample_counter;
        if (SafetyFixedFrequency_Step(
                &config, &input, &state, &transition) !=
            SAFETY_FIXED_FREQUENCY_RESULT_OK) {
            return 1U;
        }
        state = transition.next_state;
    }
    if (state.result_valid == 0U) {
        return 1U;
    }

    input.current_frequency_hz_x1000 =
        config.target_frequency_hz_x1000 + config.deadband_hz_x1000 + 1U;
    input.sample_counter = config.stable_sample_count + 1U;
    if ((SafetyFixedFrequency_Step(&config, &input, &state, &transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_OK) ||
        (transition.next_state.stable_sample_count != 0U) ||
        (transition.next_state.result_valid != 0U) ||
        (transition.control.result_valid != 0U)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证方向翻转时先返回停止，停稳后的新样本才返回反向移动。
 * 调用场景：主机测试入口的运动互锁用例。
 * 关键约束：算法不假设停止动作已经完成，实际停稳状态必须由调用方重新传入。
 */
static uint32_t TestSafetyFixedFrequency_StopBeforeReversal(void)
{
    SafetyFixedFrequencyConfig config =
        TestSafetyFixedFrequency_MakeConfig();
    SafetyFixedFrequencyState state;
    SafetyFixedFrequencyInput input;
    SafetyFixedFrequencyTransition transition;

    if (SafetyFixedFrequency_InitState(&state) !=
        SAFETY_FIXED_FREQUENCY_RESULT_OK) {
        return 1U;
    }
    input.current_frequency_hz_x1000 =
        config.target_frequency_hz_x1000 - config.deadband_hz_x1000 - 1U;
    input.sample_counter = 1U;
    input.active_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN;
    if ((SafetyFixedFrequency_Step(&config, &input, &state, &transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_OK) ||
        (transition.control.action != SAFETY_FIXED_FREQUENCY_ACTION_STOP) ||
        (transition.control.desired_direction !=
         SAFETY_FIXED_FREQUENCY_DIRECTION_UP) ||
        (transition.control.requested_speed_x100 != 0U)) {
        return 1U;
    }

    state = transition.next_state;
    input.sample_counter = 2U;
    input.active_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    if ((SafetyFixedFrequency_Step(&config, &input, &state, &transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_OK) ||
        (transition.control.action != SAFETY_FIXED_FREQUENCY_ACTION_MOVE) ||
        (transition.control.desired_direction !=
         SAFETY_FIXED_FREQUENCY_DIRECTION_UP) ||
        (transition.control.requested_speed_x100 != config.min_speed_x100)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证非法输入、矛盾状态和对象独立后的失败均清零输出。
 * 调用场景：主机测试入口的接口防御和完整转换绑定用例。
 * 关键约束：空输出不访问输入；只有成功调用可以发布完整转换。
 */
static uint32_t TestSafetyFixedFrequency_StateAndFailureClear(void)
{
    SafetyFixedFrequencyConfig config =
        TestSafetyFixedFrequency_MakeConfig();
    SafetyFixedFrequencyConfig config_before;
    SafetyFixedFrequencyState state;
    SafetyFixedFrequencyState state_before;
    SafetyFixedFrequencyInput input;
    SafetyFixedFrequencyInput input_before;
    SafetyFixedFrequencyTransition transition;

    if (SafetyFixedFrequency_InitState(&state) !=
        SAFETY_FIXED_FREQUENCY_RESULT_OK) {
        return 1U;
    }
    input.current_frequency_hz_x1000 = config.target_frequency_hz_x1000;
    input.sample_counter = 1U;
    input.active_direction = (SafetyFixedFrequencyDirection)99;
    (void)memset(&transition, 0xA5, sizeof(transition));
    if (SafetyFixedFrequency_Step(
            &config, &input, &state, &transition) !=
        SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT) {
        return 1U;
    }
    if (TestSafetyFixedFrequency_IsTransitionZero(&transition) == 0U) {
        return 1U;
    }

    state.sample_seen = 1U;
    state.stable_sample_count = 0U;
    state.result_valid = 1U;
    input.active_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    (void)memset(&transition, 0xA5, sizeof(transition));
    if (SafetyFixedFrequency_Step(
            &config, &input, &state, &transition) !=
        SAFETY_FIXED_FREQUENCY_RESULT_INVALID_STATE) {
        return 1U;
    }
    if (TestSafetyFixedFrequency_IsTransitionZero(&transition) == 0U) {
        return 1U;
    }

    if (SafetyFixedFrequency_InitState(&state) !=
        SAFETY_FIXED_FREQUENCY_RESULT_OK) {
        return 1U;
    }
    config.target_frequency_hz_x1000 = 0U;
    (void)memset(&transition, 0xA5, sizeof(transition));
    if ((SafetyFixedFrequency_Step(&config, &input, &state, &transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_INVALID_CONFIG) ||
        (TestSafetyFixedFrequency_IsTransitionZero(&transition) == 0U)) {
        return 1U;
    }

    config = TestSafetyFixedFrequency_MakeConfig();
    input.current_frequency_hz_x1000 = config.target_frequency_hz_x1000;
    input.sample_counter = 1U;
    input.active_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    (void)memcpy(&config_before, &config, sizeof(config_before));
    (void)memcpy(&input_before, &input, sizeof(input_before));
    (void)memcpy(&state_before, &state, sizeof(state_before));

    (void)memset(&transition, 0xA5, sizeof(transition));
    if ((SafetyFixedFrequency_Step(NULL, &input, &state, &transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT) ||
        (TestSafetyFixedFrequency_IsTransitionZero(&transition) == 0U)) {
        return 1U;
    }
    (void)memset(&transition, 0xA5, sizeof(transition));
    if ((SafetyFixedFrequency_Step(&config, NULL, &state, &transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT) ||
        (TestSafetyFixedFrequency_IsTransitionZero(&transition) == 0U)) {
        return 1U;
    }
    (void)memset(&transition, 0xA5, sizeof(transition));
    if ((SafetyFixedFrequency_Step(&config, &input, NULL, &transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT) ||
        (TestSafetyFixedFrequency_IsTransitionZero(&transition) == 0U)) {
        return 1U;
    }
    if ((SafetyFixedFrequency_Step(NULL, NULL, NULL, NULL) !=
         SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT) ||
        (SafetyFixedFrequency_Step(&config, &input, &state, NULL) !=
         SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT)) {
        return 1U;
    }
    if ((memcmp(&config, &config_before, sizeof(config)) != 0) ||
        (memcmp(&input, &input_before, sizeof(input)) != 0) ||
        (memcmp(&state, &state_before, sizeof(state)) != 0)) {
        return 1U;
    }

    if ((SafetyFixedFrequency_Step(
             &config, &input, &state, &transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_OK) ||
        (transition.current_state.last_sample_counter !=
         state.last_sample_counter) ||
        (transition.current_state.stable_sample_count !=
         state.stable_sample_count) ||
        (transition.input.current_frequency_hz_x1000 !=
         input.current_frequency_hz_x1000) ||
        (transition.input.sample_counter != input.sample_counter) ||
        (transition.input.active_direction != input.active_direction) ||
        (transition.next_state.stable_sample_count != 1U) ||
        (transition.next_state.result_valid != 0U) ||
        (transition.control.stable_sample_count !=
         transition.next_state.stable_sample_count) ||
        (transition.control.result_valid !=
         transition.next_state.result_valid)) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：验证三类输入与输出发生精确或双向部分重叠时保持整个容器。
 * 调用场景：主机测试入口的别名预检和空参数优先级用例。
 * 关键约束：重叠拒绝必须发生在首次对象内容读取和输出写入之前。
 */
static uint32_t TestSafetyFixedFrequency_InputOutputOverlap(void)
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
    SafetyFixedFrequencyInput input;
    SafetyFixedFrequencyState state;
    TestSafetyFixedFrequencyExactOverlap exact_overlap;
    TestSafetyFixedFrequencyExactOverlap exact_before;
    TestSafetyFixedFrequencyOutputInsideInput output_inside_input;
    TestSafetyFixedFrequencyOutputInsideInput output_inside_before;
    TestSafetyFixedFrequencyInputInsideOutput input_inside_output;
    TestSafetyFixedFrequencyInputInsideOutput input_inside_before;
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

    if (SafetyFixedFrequency_InitState(&state) !=
        SAFETY_FIXED_FREQUENCY_RESULT_OK) {
        return 1U;
    }
    input.current_frequency_hz_x1000 = config.target_frequency_hz_x1000;
    input.sample_counter = 1U;
    input.active_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;

    (void)memset(&exact_overlap, 0xA5, sizeof(exact_overlap));
    exact_overlap.config = config;
    (void)memcpy(&exact_before, &exact_overlap, sizeof(exact_before));
    if ((SafetyFixedFrequency_Step(
             &exact_overlap.config,
             &input,
             &state,
             &exact_overlap.transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT) ||
        (memcmp(&exact_overlap, &exact_before, sizeof(exact_overlap)) != 0)) {
        return 1U;
    }
    rejected_layout_mask |= UINT32_C(1) << 0U;

    (void)memset(&output_inside_input, 0xA5, sizeof(output_inside_input));
    output_inside_input.config = config;
    (void)memcpy(
        &output_inside_before,
        &output_inside_input,
        sizeof(output_inside_before));
    if ((SafetyFixedFrequency_Step(
             &output_inside_input.config,
             &input,
             &state,
             &output_inside_input.shifted.transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT) ||
        (memcmp(
             &output_inside_input,
             &output_inside_before,
             sizeof(output_inside_input)) != 0)) {
        return 1U;
    }
    rejected_layout_mask |= UINT32_C(1) << 1U;

    (void)memset(&input_inside_output, 0xA5, sizeof(input_inside_output));
    input_inside_output.shifted_config.config = config;
    (void)memcpy(
        &input_inside_before,
        &input_inside_output,
        sizeof(input_inside_before));
    if ((SafetyFixedFrequency_Step(
             &input_inside_output.shifted_config.config,
             &input,
             &state,
             &input_inside_output.transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT) ||
        (memcmp(
             &input_inside_output,
             &input_inside_before,
             sizeof(input_inside_output)) != 0)) {
        return 1U;
    }
    rejected_layout_mask |= UINT32_C(1) << 2U;

    (void)memset(&exact_overlap, 0xA5, sizeof(exact_overlap));
    exact_overlap.input = input;
    (void)memcpy(&exact_before, &exact_overlap, sizeof(exact_before));
    if ((SafetyFixedFrequency_Step(
             &config,
             &exact_overlap.input,
             &state,
             &exact_overlap.transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT) ||
        (memcmp(&exact_overlap, &exact_before, sizeof(exact_overlap)) != 0)) {
        return 1U;
    }
    rejected_layout_mask |= UINT32_C(1) << 3U;

    (void)memset(&output_inside_input, 0xA5, sizeof(output_inside_input));
    output_inside_input.input = input;
    (void)memcpy(
        &output_inside_before,
        &output_inside_input,
        sizeof(output_inside_before));
    if ((SafetyFixedFrequency_Step(
             &config,
             &output_inside_input.input,
             &state,
             &output_inside_input.shifted.transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT) ||
        (memcmp(
             &output_inside_input,
             &output_inside_before,
             sizeof(output_inside_input)) != 0)) {
        return 1U;
    }
    rejected_layout_mask |= UINT32_C(1) << 4U;

    (void)memset(&input_inside_output, 0xA5, sizeof(input_inside_output));
    input_inside_output.shifted_input.input = input;
    (void)memcpy(
        &input_inside_before,
        &input_inside_output,
        sizeof(input_inside_before));
    if ((SafetyFixedFrequency_Step(
             &config,
             &input_inside_output.shifted_input.input,
             &state,
             &input_inside_output.transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT) ||
        (memcmp(
             &input_inside_output,
             &input_inside_before,
             sizeof(input_inside_output)) != 0)) {
        return 1U;
    }
    rejected_layout_mask |= UINT32_C(1) << 5U;

    (void)memset(&exact_overlap, 0xA5, sizeof(exact_overlap));
    exact_overlap.state = state;
    (void)memcpy(&exact_before, &exact_overlap, sizeof(exact_before));
    if ((SafetyFixedFrequency_Step(
             &config,
             &input,
             &exact_overlap.state,
             &exact_overlap.transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT) ||
        (memcmp(&exact_overlap, &exact_before, sizeof(exact_overlap)) != 0)) {
        return 1U;
    }
    rejected_layout_mask |= UINT32_C(1) << 6U;

    (void)memset(&output_inside_input, 0xA5, sizeof(output_inside_input));
    output_inside_input.state = state;
    (void)memcpy(
        &output_inside_before,
        &output_inside_input,
        sizeof(output_inside_before));
    if ((SafetyFixedFrequency_Step(
             &config,
             &input,
             &output_inside_input.state,
             &output_inside_input.shifted.transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT) ||
        (memcmp(
             &output_inside_input,
             &output_inside_before,
             sizeof(output_inside_input)) != 0)) {
        return 1U;
    }
    rejected_layout_mask |= UINT32_C(1) << 7U;

    (void)memset(&input_inside_output, 0xA5, sizeof(input_inside_output));
    input_inside_output.shifted_state.state = state;
    (void)memcpy(
        &input_inside_before,
        &input_inside_output,
        sizeof(input_inside_before));
    if ((SafetyFixedFrequency_Step(
             &config,
             &input,
             &input_inside_output.shifted_state.state,
             &input_inside_output.transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT) ||
        (memcmp(
             &input_inside_output,
             &input_inside_before,
             sizeof(input_inside_output)) != 0)) {
        return 1U;
    }
    rejected_layout_mask |= UINT32_C(1) << 8U;
    if (rejected_layout_mask != UINT32_C(0x1FF)) {
        return 1U;
    }

    (void)memset(&exact_overlap, 0xA5, sizeof(exact_overlap));
    exact_overlap.input = input;
    (void)memcpy(&exact_before, &exact_overlap, sizeof(exact_before));
    if ((SafetyFixedFrequency_Step(
             NULL,
             &exact_overlap.input,
             &state,
             &exact_overlap.transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT) ||
        (memcmp(&exact_overlap, &exact_before, sizeof(exact_overlap)) != 0)) {
        return 1U;
    }
    null_overlap_mask |= UINT32_C(1) << 0U;

    (void)memset(&exact_overlap, 0xA5, sizeof(exact_overlap));
    exact_overlap.state = state;
    (void)memcpy(&exact_before, &exact_overlap, sizeof(exact_before));
    if ((SafetyFixedFrequency_Step(
             &config,
             NULL,
             &exact_overlap.state,
             &exact_overlap.transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT) ||
        (memcmp(&exact_overlap, &exact_before, sizeof(exact_overlap)) != 0)) {
        return 1U;
    }
    null_overlap_mask |= UINT32_C(1) << 1U;

    (void)memset(&exact_overlap, 0xA5, sizeof(exact_overlap));
    exact_overlap.config = config;
    (void)memcpy(&exact_before, &exact_overlap, sizeof(exact_before));
    if ((SafetyFixedFrequency_Step(
             &exact_overlap.config,
             &input,
             NULL,
             &exact_overlap.transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT) ||
        (memcmp(&exact_overlap, &exact_before, sizeof(exact_overlap)) != 0)) {
        return 1U;
    }
    null_overlap_mask |= UINT32_C(1) << 2U;

    return (null_overlap_mask == UINT32_C(0x7)) ? 0U : 1U;
}

/*
 * 函数用途：验证三类输入与输出双向相邻时仍执行正常定频转换。
 * 调用场景：主机测试入口的别名区间边界用例。
 * 关键约束：编译期断言固定相邻边界，运行时确认相邻输入保持不变。
 */
static uint32_t TestSafetyFixedFrequency_AdjacentObjects(void)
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
    SafetyFixedFrequencyInput input;
    SafetyFixedFrequencyState state;
    TestSafetyFixedFrequencyConfigThenOutput config_then_output;
    TestSafetyFixedFrequencyOutputThenConfig output_then_config;
    TestSafetyFixedFrequencyInputThenOutput input_then_output;
    TestSafetyFixedFrequencyOutputThenInput output_then_input;
    TestSafetyFixedFrequencyStateThenOutput state_then_output;
    TestSafetyFixedFrequencyOutputThenState output_then_state;
    SafetyFixedFrequencyState state_before;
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

    if (SafetyFixedFrequency_InitState(&state) !=
        SAFETY_FIXED_FREQUENCY_RESULT_OK) {
        return 1U;
    }
    input.current_frequency_hz_x1000 = config.target_frequency_hz_x1000;
    input.sample_counter = 1U;
    input.active_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;

    (void)memset(&config_then_output, 0xA5, sizeof(config_then_output));
    config_then_output.config = config;
    if ((SafetyFixedFrequency_Step(
             &config_then_output.config,
             &input,
             &state,
             &config_then_output.transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_OK) ||
        (memcmp(&config_then_output.config, &config, sizeof(config)) != 0)) {
        return 1U;
    }
    adjacent_layout_mask |= UINT32_C(1) << 0U;

    (void)memset(&output_then_config, 0xA5, sizeof(output_then_config));
    output_then_config.config = config;
    if ((SafetyFixedFrequency_Step(
             &output_then_config.config,
             &input,
             &state,
             &output_then_config.transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_OK) ||
        (memcmp(&output_then_config.config, &config, sizeof(config)) != 0)) {
        return 1U;
    }
    adjacent_layout_mask |= UINT32_C(1) << 1U;

    (void)memset(&input_then_output, 0xA5, sizeof(input_then_output));
    input_then_output.prefix = UINT32_C(0x5A5A5A5A);
    input_then_output.input = input;
    if ((SafetyFixedFrequency_Step(
             &config,
             &input_then_output.input,
             &state,
             &input_then_output.transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_OK) ||
        (input_then_output.prefix != UINT32_C(0x5A5A5A5A)) ||
        (memcmp(&input_then_output.input, &input, sizeof(input)) != 0)) {
        return 1U;
    }
    adjacent_layout_mask |= UINT32_C(1) << 2U;

    (void)memset(&output_then_input, 0xA5, sizeof(output_then_input));
    output_then_input.input = input;
    if ((SafetyFixedFrequency_Step(
             &config,
             &output_then_input.input,
             &state,
             &output_then_input.transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_OK) ||
        (memcmp(&output_then_input.input, &input, sizeof(input)) != 0)) {
        return 1U;
    }
    adjacent_layout_mask |= UINT32_C(1) << 3U;

    (void)memset(&state_then_output, 0xA5, sizeof(state_then_output));
    state_then_output.prefix = UINT32_C(0x5A5A5A5A);
    state_then_output.state = state;
    (void)memcpy(
        &state_before,
        &state_then_output.state,
        sizeof(state_before));
    if ((SafetyFixedFrequency_Step(
             &config,
             &input,
             &state_then_output.state,
             &state_then_output.transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_OK) ||
        (state_then_output.prefix != UINT32_C(0x5A5A5A5A)) ||
        (memcmp(
             &state_then_output.state,
             &state_before,
             sizeof(state_before)) != 0)) {
        return 1U;
    }
    adjacent_layout_mask |= UINT32_C(1) << 4U;

    (void)memset(&output_then_state, 0xA5, sizeof(output_then_state));
    output_then_state.state = state;
    (void)memcpy(
        &state_before,
        &output_then_state.state,
        sizeof(state_before));
    if ((SafetyFixedFrequency_Step(
             &config,
             &input,
             &output_then_state.state,
             &output_then_state.transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_OK) ||
        (memcmp(
             &output_then_state.state,
             &state_before,
             sizeof(state_before)) != 0)) {
        return 1U;
    }
    adjacent_layout_mask |= UINT32_C(1) << 5U;

    return (adjacent_layout_mask == UINT32_C(0x3F)) ? 0U : 1U;
}

/* 验证规范转换校验复用同一算法，并拒绝控制字段的独立伪造。 */
static uint32_t TestSafetyFixedFrequency_CanonicalTransition(void)
{
    SafetyFixedFrequencyConfig config =
        TestSafetyFixedFrequency_MakeConfig();
    SafetyFixedFrequencyState state;
    SafetyFixedFrequencyInput input;
    SafetyFixedFrequencyTransition transition;
    SafetyFixedFrequencyTransition mutation;

    if (SafetyFixedFrequency_InitState(&state) !=
        SAFETY_FIXED_FREQUENCY_RESULT_OK) {
        return 1U;
    }
    input.current_frequency_hz_x1000 =
        config.target_frequency_hz_x1000 + config.deadband_hz_x1000 + 1U;
    input.sample_counter = 1U;
    input.active_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    if ((SafetyFixedFrequency_Step(
             &config, &input, &state, &transition) !=
         SAFETY_FIXED_FREQUENCY_RESULT_OK) ||
        (SafetyFixedFrequency_TransitionIsCanonical(
             &config, &transition) == 0U) ||
        (SafetyFixedFrequency_TransitionIsCanonical(NULL, &transition) != 0U) ||
        (SafetyFixedFrequency_TransitionIsCanonical(&config, NULL) != 0U)) {
        return 1U;
    }

    mutation = transition;
    mutation.control.inside_deadband = 1U;
    if (SafetyFixedFrequency_TransitionIsCanonical(&config, &mutation) != 0U) {
        return 1U;
    }
    mutation = transition;
    mutation.control.desired_direction =
        SAFETY_FIXED_FREQUENCY_DIRECTION_UP;
    if (SafetyFixedFrequency_TransitionIsCanonical(&config, &mutation) != 0U) {
        return 1U;
    }
    mutation = transition;
    mutation.control.requested_speed_x100++;
    if (SafetyFixedFrequency_TransitionIsCanonical(&config, &mutation) != 0U) {
        return 1U;
    }
    mutation = transition;
    mutation.next_state.stable_sample_count = 1U;
    mutation.control.stable_sample_count = 1U;
    if (SafetyFixedFrequency_TransitionIsCanonical(&config, &mutation) != 0U) {
        return 1U;
    }

    return 0U;
}

/*
 * 函数用途：顺序执行定频纯算法的全部独立主机用例并返回进程状态。
 * 调用场景：由主机编译器生成的测试程序入口调用。
 * 关键约束：零表示全部通过，任一非零结果统一返回失败，不依赖标准输出。
 */
int main(void)
{
    uint32_t failures = 0U;

    failures += TestSafetyFixedFrequency_ConfigValidation();
    failures += TestSafetyFixedFrequency_DirectionAndDeadband();
    failures += TestSafetyFixedFrequency_SpeedBoundaries();
    failures += TestSafetyFixedFrequency_StableAndDuplicate();
    failures += TestSafetyFixedFrequency_LeavingBandInvalidates();
    failures += TestSafetyFixedFrequency_StopBeforeReversal();
    failures += TestSafetyFixedFrequency_StateAndFailureClear();
    failures += TestSafetyFixedFrequency_InputOutputOverlap();
    failures += TestSafetyFixedFrequency_AdjacentObjects();
    failures += TestSafetyFixedFrequency_CanonicalTransition();

    return (failures == 0U) ? 0 : 1;
}
