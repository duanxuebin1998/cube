/*
 * 测试职责：验证四级阈值边界、回差历史、七种组合及退出安全域后的强制报警。
 * 证据边界：仅逻辑触点；不证明线圈电平、触点反馈、硬件失效或真实时序。
 */
#include "safety_relay_output.h"

#include <limits.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define TEST_CHECK(condition_) \
    do { if (!(condition_)) { return (uint32_t)__LINE__; } } while (0)

/* 沿完整跨阈值/释放轨迹逐点核对，等于释放边界时仍保持原报警。 */
static uint32_t TestRelayOutput_Hysteresis(void)
{
    const SafetyRelayOutputConfig config = {7U, 300, 200, 100, 0, 10U};
    static const int32_t positions[] = {150, 199, 200, 190, 189, 300, 290, 289, 100, 110, 111, 0, 10, 11, 150};
    static const uint32_t expected[] = {0U, 0U, 2U, 2U, 0U, 3U, 3U, 2U, 4U, 4U, 0U, 12U, 12U, 4U, 0U};
    uint32_t history = 0U;
    size_t index;

    for (index = 0U; index < sizeof(positions) / sizeof(positions[0]); ++index) {
        SafetyRelayOutputValue value;

        TEST_CHECK(SafetyRelayOutput_Evaluate(&config, positions[index], history, &value) ==
            SAFETY_RELAY_OUTPUT_RESULT_OK);
        TEST_CHECK(value.active_mask == expected[index]);
        TEST_CHECK(value.target == ((expected[index] == 0U) ?
            SAFETY_RELAY_OUTPUT_TARGET_CLOSED_NO_ALARM :
            SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM));
        history = value.active_mask;
    }
    return 0U;
}

/* 组合真值按人工表给定，覆盖高、低、边界和无报警区，不能颠倒旧 0=活动语义。 */
static uint32_t TestRelayOutput_Combinations(void)
{
    static const int32_t positions[5] = {350, 250, 150, 50, -50};
    static const uint32_t active_masks[5] = {3U, 2U, 0U, 4U, 12U};
    static const uint32_t alarm_by_position[7][5] = {
        {1U, 1U, 0U, 0U, 0U}, {1U, 0U, 0U, 0U, 0U},
        {1U, 1U, 0U, 0U, 0U}, {0U, 0U, 0U, 1U, 1U},
        {0U, 0U, 0U, 0U, 1U}, {0U, 0U, 0U, 1U, 1U},
        {1U, 1U, 0U, 1U, 1U}
    };
    uint32_t selector;
    size_t index;

    for (selector = 1U; selector <= 7U; ++selector) {
        SafetyRelayOutputConfig config = {selector, 300, 200, 100, 0, 10U};

        for (index = 0U; index < 5U; ++index) {
            SafetyRelayOutputValue value;

            TEST_CHECK(SafetyRelayOutput_Evaluate(&config, positions[index], 0U, &value) ==
                SAFETY_RELAY_OUTPUT_RESULT_OK);
            TEST_CHECK(value.active_mask == active_masks[index]);
            TEST_CHECK(value.target == ((alarm_by_position[selector - 1U][index] != 0U) ?
                SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM :
                SAFETY_RELAY_OUTPUT_TARGET_CLOSED_NO_ALARM));
        }
    }
    return 0U;
}

/* 相等阈值允许，零回差保留包含等于的规则，极端释放边界不得溢出。 */
static uint32_t TestRelayOutput_Boundaries(void)
{
    SafetyRelayOutputConfig config = {7U, 0, 0, 0, 0, 0U};
    SafetyRelayOutputValue value;

    TEST_CHECK(SafetyRelayOutput_Evaluate(&config, 0, 0U, &value) ==
        SAFETY_RELAY_OUTPUT_RESULT_OK);
    TEST_CHECK(value.active_mask == 15U);
    TEST_CHECK(SafetyRelayOutput_Evaluate(&config, -1, 15U, &value) ==
        SAFETY_RELAY_OUTPUT_RESULT_OK);
    TEST_CHECK(value.active_mask == 12U);
    TEST_CHECK(SafetyRelayOutput_Evaluate(&config, 1, 15U, &value) ==
        SAFETY_RELAY_OUTPUT_RESULT_OK);
    TEST_CHECK(value.active_mask == 3U);
    config.hh_threshold_01mm = INT32_MAX;
    config.h_threshold_01mm = INT32_MAX;
    config.l_threshold_01mm = INT32_MIN;
    config.ll_threshold_01mm = INT32_MIN;
    config.hysteresis_01mm = (uint32_t)INT32_MAX;
    TEST_CHECK(SafetyRelayOutput_Evaluate(&config, 0, 15U, &value) ==
        SAFETY_RELAY_OUTPUT_RESULT_OK);
    TEST_CHECK(value.active_mask == 3U);
    TEST_CHECK(SafetyRelayOutput_Evaluate(&config, -1, 15U, &value) ==
        SAFETY_RELAY_OUTPUT_RESULT_OK);
    TEST_CHECK(value.active_mask == 12U);
    return 0U;
}

/* 非法组合、倒序、损坏的位图和回差必须失败；不能伪装成有效无报警。 */
static uint32_t TestRelayOutput_Invalid(void)
{
    static const SafetyRelayOutputConfig configs[] = {
        {0U, 300, 200, 100, 0, 10U}, {8U, 300, 200, 100, 0, 10U},
        {7U, 199, 200, 100, 0, 10U}, {7U, 300, 99, 100, 0, 10U},
        {7U, 300, 200, 100, 101, 10U}, {7U, 300, 200, 100, 0, UINT32_MAX}
    };
    const SafetyRelayOutputConfig valid = {7U, 300, 200, 100, 0, 10U};
    size_t index;
    SafetyRelayOutputValue value;

    for (index = 0U; index < sizeof(configs) / sizeof(configs[0]); ++index) {
        (void)memset(&value, 0xA5, sizeof(value));
        TEST_CHECK(SafetyRelayOutput_Evaluate(&configs[index], 150, 0U, &value) ==
            SAFETY_RELAY_OUTPUT_RESULT_CONFIG_INVALID);
        TEST_CHECK((value.active_mask == 0U) &&
            (value.target == SAFETY_RELAY_OUTPUT_TARGET_INVALID));
    }
    TEST_CHECK(SafetyRelayOutput_Evaluate(&valid, 150, 16U, &value) ==
        SAFETY_RELAY_OUTPUT_RESULT_STATE_INVALID);
    TEST_CHECK(value.target == SAFETY_RELAY_OUTPUT_TARGET_INVALID);
    TEST_CHECK(SafetyRelayOutput_Evaluate(NULL, 0, 0U, &value) ==
        SAFETY_RELAY_OUTPUT_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(value.target == SAFETY_RELAY_OUTPUT_TARGET_INVALID);
    TEST_CHECK(SafetyRelayOutput_Evaluate(&valid, 0, 0U, NULL) ==
        SAFETY_RELAY_OUTPUT_RESULT_INVALID_ARGUMENT);
    return 0U;
}

/* host-only Rule 19.2 联合体夹具：完整/双向部分重叠保持字节不变，相邻输出允许。 */
static uint32_t TestRelayOutput_Alias(void)
{
    union {
        SafetyRelayOutputConfig config;
        SafetyRelayOutputValue output;
        struct { uint32_t prefix; SafetyRelayOutputConfig value; } shifted_config;
        struct { uint32_t prefix; SafetyRelayOutputValue value; } shifted_output;
    } arena;
    struct { SafetyRelayOutputConfig config; SafetyRelayOutputValue output; } adjacent;
    unsigned char before[sizeof(arena)];

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(before, &arena, sizeof(arena));
    TEST_CHECK(SafetyRelayOutput_Evaluate(&arena.config, 0, 0U, &arena.output) ==
        SAFETY_RELAY_OUTPUT_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(SafetyRelayOutput_Evaluate(&arena.config, 0, 0U, &arena.shifted_output.value) ==
        SAFETY_RELAY_OUTPUT_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(SafetyRelayOutput_Evaluate(&arena.shifted_config.value, 0, 0U, &arena.output) ==
        SAFETY_RELAY_OUTPUT_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(before, &arena, sizeof(arena)) == 0);
    adjacent.config.digital_source = 7U;
    adjacent.config.hh_threshold_01mm = 300;
    adjacent.config.h_threshold_01mm = 200;
    adjacent.config.l_threshold_01mm = 100;
    adjacent.config.ll_threshold_01mm = 0;
    adjacent.config.hysteresis_01mm = 10U;
    TEST_CHECK(SafetyRelayOutput_Evaluate(&adjacent.config, 150, 0U, &adjacent.output) ==
        SAFETY_RELAY_OUTPUT_RESULT_OK);
    TEST_CHECK(adjacent.output.target == SAFETY_RELAY_OUTPUT_TARGET_CLOSED_NO_ALARM);
    return 0U;
}

/* 普通域、未就绪和故障均忽略正常/损坏结果；未知状态拒绝且不产生隐式锁存。 */
static uint32_t TestRelayOutput_Select(void)
{
    SafetyRelayOutputTarget output;
    uint32_t value;

    for (value = 0U; value <= 3U; ++value) {
        const SafetyRelayOutputTarget process = (SafetyRelayOutputTarget)value;

        TEST_CHECK(SafetyRelayOutput_SelectTarget(
            SAFETY_RELAY_OUTPUT_MODE_ORDINARY, process, &output) ==
            SAFETY_RELAY_OUTPUT_RESULT_OK);
        TEST_CHECK(output == SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM);
        TEST_CHECK(SafetyRelayOutput_SelectTarget(
            SAFETY_RELAY_OUTPUT_MODE_UNREADY, process, &output) ==
            SAFETY_RELAY_OUTPUT_RESULT_OK);
        TEST_CHECK(output == SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM);
        TEST_CHECK(SafetyRelayOutput_SelectTarget(
            SAFETY_RELAY_OUTPUT_MODE_FAULT, process, &output) ==
            SAFETY_RELAY_OUTPUT_RESULT_OK);
        TEST_CHECK(output == SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM);
        if ((value == 1U) || (value == 2U)) {
            TEST_CHECK(SafetyRelayOutput_SelectTarget(
                SAFETY_RELAY_OUTPUT_MODE_PROCESS, process, &output) ==
                SAFETY_RELAY_OUTPUT_RESULT_OK);
            TEST_CHECK(output == process);
        } else {
            TEST_CHECK(SafetyRelayOutput_SelectTarget(
                SAFETY_RELAY_OUTPUT_MODE_PROCESS, process, &output) ==
                SAFETY_RELAY_OUTPUT_RESULT_STATE_INVALID);
            TEST_CHECK(output == SAFETY_RELAY_OUTPUT_TARGET_INVALID);
        }
    }
    TEST_CHECK(SafetyRelayOutput_SelectTarget(
        SAFETY_RELAY_OUTPUT_MODE_UNKNOWN,
        SAFETY_RELAY_OUTPUT_TARGET_CLOSED_NO_ALARM, &output) ==
        SAFETY_RELAY_OUTPUT_RESULT_MODE_INVALID);
    TEST_CHECK(output == SAFETY_RELAY_OUTPUT_TARGET_INVALID);
    TEST_CHECK(SafetyRelayOutput_SelectTarget(
        (SafetyRelayOutputMode)5,
        SAFETY_RELAY_OUTPUT_TARGET_CLOSED_NO_ALARM, &output) ==
        SAFETY_RELAY_OUTPUT_RESULT_MODE_INVALID);
    TEST_CHECK(SafetyRelayOutput_SelectTarget(
        SAFETY_RELAY_OUTPUT_MODE_ORDINARY,
        SAFETY_RELAY_OUTPUT_TARGET_CLOSED_NO_ALARM, NULL) ==
        SAFETY_RELAY_OUTPUT_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(SafetyRelayOutput_SelectTarget(
        SAFETY_RELAY_OUTPUT_MODE_FAULT,
        SAFETY_RELAY_OUTPUT_TARGET_INVALID, NULL) ==
        SAFETY_RELAY_OUTPUT_RESULT_INVALID_ARGUMENT);
    return 0U;
}

/*
 * 测试用途：四路通道从不同过程目标退出后均报警，多次调用不得保持旧闭合值。
 * 证据边界：只检验已裁决模式的纯选择；重新 PROCESS 的真实身份许可由上层保证。
 */
static uint32_t TestRelayOutput_OrdinaryExit(void)
{
    static const SafetyRelayOutputTarget prior_targets[4] = {
        SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM,
        SAFETY_RELAY_OUTPUT_TARGET_CLOSED_NO_ALARM,
        SAFETY_RELAY_OUTPUT_TARGET_CLOSED_NO_ALARM,
        SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM
    };
    size_t channel;

    for (channel = 0U; channel < (sizeof(prior_targets) / sizeof(prior_targets[0])); ++channel) {
        SafetyRelayOutputTarget output = prior_targets[channel];
        uint32_t tick;

        for (tick = 0U; tick < 3U; ++tick) {
            TEST_CHECK(SafetyRelayOutput_SelectTarget(
                SAFETY_RELAY_OUTPUT_MODE_ORDINARY,
                prior_targets[channel], &output) == SAFETY_RELAY_OUTPUT_RESULT_OK);
            TEST_CHECK(output == SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM);
        }
        TEST_CHECK(SafetyRelayOutput_SelectTarget(
            SAFETY_RELAY_OUTPUT_MODE_UNREADY,
            prior_targets[channel], &output) == SAFETY_RELAY_OUTPUT_RESULT_OK);
        TEST_CHECK(output == SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM);
        TEST_CHECK(SafetyRelayOutput_SelectTarget(
            SAFETY_RELAY_OUTPUT_MODE_PROCESS,
            prior_targets[channel], &output) == SAFETY_RELAY_OUTPUT_RESULT_OK);
        TEST_CHECK(output == prior_targets[channel]);
    }
    return 0U;
}

/* 主机入口返回具体失败行号，全部用例不访问产品全局或硬件。 */
int main(void)
{
    uint32_t result = TestRelayOutput_Hysteresis();

    if (result == 0U) { result = TestRelayOutput_Combinations(); }
    if (result == 0U) { result = TestRelayOutput_Boundaries(); }
    if (result == 0U) { result = TestRelayOutput_Invalid(); }
    if (result == 0U) { result = TestRelayOutput_Alias(); }
    if (result == 0U) { result = TestRelayOutput_Select(); }
    if (result == 0U) { result = TestRelayOutput_OrdinaryExit(); }
    return (int)result;
}
