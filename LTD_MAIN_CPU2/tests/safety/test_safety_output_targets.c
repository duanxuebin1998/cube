/*
 * 测试职责：验证同轮 AO/四路目标、强制报警、精确错误通道及全成全败。
 * 证据边界：只执行产品纯计算，不证明结果授权、硬件反馈或实际安全动作。
 */
#include "safety_output_targets.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define TEST_CHECK(condition_) \
    do { if (!(condition_)) { return (uint32_t)__LINE__; } } while (0)

/* 为四路建立独立值副本；测试数据不是持久参数或真实会话许可。 */
static SafetyOutputTargetsInput TestOutputTargets_Input(void)
{
    SafetyOutputTargetsInput input = {0};
    size_t channel;

    input.mode = SAFETY_OUTPUT_TARGETS_MODE_PROCESS;
    input.ao_participation = SAFETY_AO_PARTICIPATION_ENABLED;
    input.value_01mm = 5000;
    input.ao.range_100_01mm = 10000;
    for (channel = 0U; channel < SAFETY_OUTPUT_TARGETS_RELAY_COUNT; ++channel) {
        input.relay[channel].digital_source = (uint32_t)channel + 1U;
        input.relay[channel].hh_threshold_01mm = 9000;
        input.relay[channel].h_threshold_01mm = 4000;
        input.relay[channel].l_threshold_01mm = 3000;
        input.relay[channel].ll_threshold_01mm = 1000;
        input.relay[channel].hysteresis_01mm = 600U;
    }
    return input;
}

/* 同一输入的两种高限组合报警、另两路不报警；AO 使用同一界位。 */
static uint32_t TestOutputTargets_ProcessAndHistory(void)
{
    SafetyOutputTargetsInput input = TestOutputTargets_Input();
    SafetyOutputTargets targets;
    SafetyOutputTargetsStatus status;
    SafetyOutputRelayFeedback feedback;
    static const SafetyRelayOutputTarget expected[4] = {
        SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM, SAFETY_RELAY_OUTPUT_TARGET_CLOSED_NO_ALARM,
        SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM, SAFETY_RELAY_OUTPUT_TARGET_CLOSED_NO_ALARM
    };
    size_t channel;

    status = SafetyOutputTargets_Build(&input, &targets);
    TEST_CHECK(status.code == SAFETY_OUTPUT_TARGETS_RESULT_OK);
    TEST_CHECK((status.relay_channel == 0U) && (status.detail == 0U));
    TEST_CHECK(targets.current_mA_x1000 == 12000U);
    TEST_CHECK(targets.ao_participation == SAFETY_AO_PARTICIPATION_ENABLED);
    feedback = SafetyOutputTargets_CheckRelayFeedback(&targets, 5U, 10U, 15U);
    TEST_CHECK(feedback.code == SAFETY_OUTPUT_RELAY_FEEDBACK_MATCH);
    TEST_CHECK(feedback.expected_coil_high_mask == 10U);
    for (channel = 0U; channel < SAFETY_OUTPUT_TARGETS_RELAY_COUNT; ++channel) {
        TEST_CHECK(targets.relay[channel].target == expected[channel]);
        TEST_CHECK(targets.relay[channel].active_mask == 2U);
        input.relay[channel].digital_source = 2U;
    }
    input.value_01mm = 8500;
    input.previous_active_mask[2] = 1U;
    status = SafetyOutputTargets_Build(&input, &targets);
    TEST_CHECK(status.code == SAFETY_OUTPUT_TARGETS_RESULT_OK);
    TEST_CHECK(targets.current_mA_x1000 == 17600U);
    for (channel = 0U; channel < SAFETY_OUTPUT_TARGETS_RELAY_COUNT; ++channel) {
        TEST_CHECK(targets.relay[channel].target ==
            ((channel == 2U) ? SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM :
                              SAFETY_RELAY_OUTPUT_TARGET_CLOSED_NO_ALARM));
        TEST_CHECK(targets.relay[channel].active_mask == ((channel == 2U) ? 3U : 2U));
    }
    input.ao.range_0_01mm = 10000;
    input.ao.range_100_01mm = 0;
    TEST_CHECK(SafetyOutputTargets_Build(&input, &targets).code == SAFETY_OUTPUT_TARGETS_RESULT_OK);
    TEST_CHECK(targets.current_mA_x1000 == 6400U);
    return 0U;
}

/* 未就绪/故障忽略坏过程值、配置和历史，并清空返回的历史，不能隐式锁存。 */
static uint32_t TestOutputTargets_ForcedAndRecovery(void)
{
    static const SafetyOutputTargetsMode modes[] = {
        SAFETY_OUTPUT_TARGETS_MODE_UNREADY, SAFETY_OUTPUT_TARGETS_MODE_FAULT
    };
    SafetyOutputTargetsInput input;
    SafetyOutputTargets targets;
    SafetyOutputRelayFeedback feedback;
    size_t mode;
    size_t channel;

    for (mode = 0U; mode < sizeof(modes) / sizeof(modes[0]); ++mode) {
        (void)memset(&input, 0xFF, sizeof(input));
        input.mode = modes[mode];
        input.ao_participation = SAFETY_AO_PARTICIPATION_ENABLED;
        TEST_CHECK(SafetyOutputTargets_Build(&input, &targets).code == SAFETY_OUTPUT_TARGETS_RESULT_OK);
        TEST_CHECK(targets.current_mA_x1000 == 22000U);
        feedback = SafetyOutputTargets_CheckRelayFeedback(&targets, 15U, 0U, 15U);
        TEST_CHECK(feedback.code == SAFETY_OUTPUT_RELAY_FEEDBACK_MATCH);
        TEST_CHECK(feedback.expected_coil_high_mask == 0U);
        for (channel = 0U; channel < SAFETY_OUTPUT_TARGETS_RELAY_COUNT; ++channel) {
            TEST_CHECK(targets.relay[channel].target == SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM);
            TEST_CHECK(targets.relay[channel].active_mask == 0U);
        }
    }
    input = TestOutputTargets_Input();
    TEST_CHECK(SafetyOutputTargets_Build(&input, &targets).code == SAFETY_OUTPUT_TARGETS_RESULT_OK);
    TEST_CHECK(targets.current_mA_x1000 == 12000U);
    TEST_CHECK(targets.relay[1].target == SAFETY_RELAY_OUTPUT_TARGET_CLOSED_NO_ALARM);
    return 0U;
}

/* 第四路失败也不得泄出前三路成功结果，通道和底层原因必须原样保留。 */
static uint32_t TestOutputTargets_AllOrNothing(void)
{
    const SafetyOutputTargets zero = {0};
    SafetyOutputTargetsInput input;
    SafetyOutputTargets targets;
    SafetyOutputTargetsStatus status;
    size_t channel;
    size_t fault;

    for (channel = 0U; channel < SAFETY_OUTPUT_TARGETS_RELAY_COUNT; ++channel) {
        for (fault = 0U; fault < 2U; ++fault) {
            input = TestOutputTargets_Input();
            if (fault == 0U) { input.relay[channel].digital_source = 8U; }
            else { input.previous_active_mask[channel] = 16U; }
            (void)memset(&targets, 0xA5, sizeof(targets));
            status = SafetyOutputTargets_Build(&input, &targets);
            TEST_CHECK(status.code == SAFETY_OUTPUT_TARGETS_RESULT_RELAY_INVALID);
            TEST_CHECK(status.relay_channel == (uint32_t)channel + 1U);
            TEST_CHECK(status.detail == (uint32_t)((fault == 0U) ?
                SAFETY_RELAY_OUTPUT_RESULT_CONFIG_INVALID : SAFETY_RELAY_OUTPUT_RESULT_STATE_INVALID));
            TEST_CHECK(memcmp(&targets, &zero, sizeof(targets)) == 0);
        }
    }
    input = TestOutputTargets_Input();
    input.ao.range_100_01mm = input.ao.range_0_01mm;
    input.relay[0].digital_source = 0U;
    status = SafetyOutputTargets_Build(&input, &targets);
    TEST_CHECK(status.code == SAFETY_OUTPUT_TARGETS_RESULT_AO_INVALID);
    TEST_CHECK(status.relay_channel == 0U);
    TEST_CHECK(status.detail == (uint32_t)SAFETY_AO_OUTPUT_RESULT_CONFIG_INVALID);
    TEST_CHECK(memcmp(&targets, &zero, sizeof(targets)) == 0);
    return 0U;
}

/* 未知及普通域取值均无权接管输出；空参数只生成无效哨兵。 */
static uint32_t TestOutputTargets_Invalid(void)
{
    static const SafetyOutputTargetsMode invalid_modes[] = {
        SAFETY_OUTPUT_TARGETS_MODE_UNKNOWN, (SafetyOutputTargetsMode)4,
        (SafetyOutputTargetsMode)UINT32_MAX
    };
    const SafetyOutputTargets zero = {0};
    SafetyOutputTargetsInput input = TestOutputTargets_Input();
    SafetyOutputTargets targets;
    size_t index;

    TEST_CHECK(SafetyOutputTargets_Build(&input, NULL).code ==
        SAFETY_OUTPUT_TARGETS_RESULT_INVALID_ARGUMENT);
    (void)memset(&targets, 0xA5, sizeof(targets));
    TEST_CHECK(SafetyOutputTargets_Build(NULL, &targets).code ==
        SAFETY_OUTPUT_TARGETS_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&targets, &zero, sizeof(targets)) == 0);
    for (index = 0U; index < sizeof(invalid_modes) / sizeof(invalid_modes[0]); ++index) {
        input.mode = invalid_modes[index];
        (void)memset(&targets, 0xA5, sizeof(targets));
        TEST_CHECK(SafetyOutputTargets_Build(&input, &targets).code ==
            SAFETY_OUTPUT_TARGETS_RESULT_MODE_INVALID);
        TEST_CHECK(memcmp(&targets, &zero, sizeof(targets)) == 0);
    }
    return 0U;
}

/*
 * host-only 联合体/指针转换仅造完整、前向、反向和边界部分别名，不进入产品。
 * 被测函数必须在内容读写前拒绝；Rule 11/19 偏离候选不等于 MISRA 已获批准。
 */
static uint32_t TestOutputTargets_Alias(void)
{
    union {
        SafetyOutputTargetsInput input;
        SafetyOutputTargets targets;
        uint32_t words[(sizeof(SafetyOutputTargetsInput) +
                        sizeof(SafetyOutputTargets)) / sizeof(uint32_t)];
    } arena;
    unsigned char before[sizeof(arena)];
    struct TestOutputTargetsAdjacent {
        SafetyOutputTargetsInput input;
        SafetyOutputTargets output;
    } adjacent;
    size_t offset;

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(before, &arena, sizeof(arena));
    for (offset = 0U; offset < sizeof(SafetyOutputTargetsInput) / sizeof(uint32_t); ++offset) {
        SafetyOutputTargets *overlap = (SafetyOutputTargets *)&arena.words[offset];
        TEST_CHECK(SafetyOutputTargets_Build(&arena.input, overlap).code ==
            SAFETY_OUTPUT_TARGETS_RESULT_INVALID_ARGUMENT);
        TEST_CHECK(memcmp(before, &arena, sizeof(arena)) == 0);
    }
    for (offset = 1U; offset < sizeof(SafetyOutputTargets) / sizeof(uint32_t); ++offset) {
        const SafetyOutputTargetsInput *overlap =
            (const SafetyOutputTargetsInput *)&arena.words[offset];
        TEST_CHECK(SafetyOutputTargets_Build(overlap, &arena.targets).code ==
            SAFETY_OUTPUT_TARGETS_RESULT_INVALID_ARGUMENT);
        TEST_CHECK(memcmp(before, &arena, sizeof(arena)) == 0);
    }
    adjacent.input = TestOutputTargets_Input();
    TEST_CHECK(offsetof(struct TestOutputTargetsAdjacent, output) == sizeof(adjacent.input));
    TEST_CHECK(SafetyOutputTargets_Build(&adjacent.input, &adjacent.output).code ==
        SAFETY_OUTPUT_TARGETS_RESULT_OK);
    return 0U;
}

/*
 * 测试用途：穷举 16 种四路目标和全部可用性、NC、NO 位图，独立真值表验证每个反馈点。
 * 证据边界：65,536 个纯值组合不代表实际去抖、时序或接线测试；不增加产品等待。
 */
static uint32_t TestOutputTargets_FeedbackTruthTable(void)
{
    /* 列为 NC/NO=00、01、10、11；行分别为报警断开、正常闭合。 */
    static const uint32_t matches[2][4] = {{0U, 0U, 1U, 0U}, {0U, 1U, 0U, 0U}};
    SafetyOutputTargets targets = {0};
    SafetyOutputTargets before;
    uint32_t closed;
    uint32_t available;
    uint32_t nc;
    uint32_t no;
    uint32_t channel;

    for (closed = 0U; closed < 16U; ++closed) {
        for (channel = 0U; channel < 4U; ++channel) {
            targets.relay[channel].target = ((closed & (UINT32_C(1) << channel)) != 0U) ?
                SAFETY_RELAY_OUTPUT_TARGET_CLOSED_NO_ALARM : SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM;
        }
        before = targets;
        for (available = 0U; available < 16U; ++available) {
            for (nc = 0U; nc < 16U; ++nc) {
                for (no = 0U; no < 16U; ++no) {
                    const SafetyOutputRelayFeedback feedback =
                        SafetyOutputTargets_CheckRelayFeedback(&targets, nc, no, available);
                    uint32_t expected_mismatch = 0U;
                    SafetyOutputRelayFeedbackCode expected_code = SAFETY_OUTPUT_RELAY_FEEDBACK_MATCH;

                    for (channel = 0U; channel < 4U; ++channel) {
                        const uint32_t bit = UINT32_C(1) << channel;
                        const uint32_t row = ((closed & bit) != 0U) ? 1U : 0U;
                        const uint32_t column = (((nc & bit) != 0U) ? 2U : 0U) +
                                                (((no & bit) != 0U) ? 1U : 0U);

                        if (((available & bit) != 0U) && (matches[row][column] == 0U)) {
                            expected_mismatch |= bit;
                        }
                    }
                    if (expected_mismatch != 0U) { expected_code = SAFETY_OUTPUT_RELAY_FEEDBACK_MISMATCH; }
                    else if (available != 15U) { expected_code = SAFETY_OUTPUT_RELAY_FEEDBACK_UNAVAILABLE; }
                    else { /* 完整且逐路一致时才得到值级 MATCH。 */ }
                    TEST_CHECK(feedback.code == expected_code);
                    TEST_CHECK(feedback.invalid_target_channel == 0U);
                    TEST_CHECK(feedback.expected_coil_high_mask == closed);
                    TEST_CHECK(feedback.expected_no_high_mask == closed);
                    TEST_CHECK(feedback.expected_nc_high_mask == (15U - closed));
                    TEST_CHECK(feedback.unavailable_mask == (15U - available));
                    TEST_CHECK(feedback.mismatch_mask == expected_mismatch);
                }
            }
        }
        TEST_CHECK(memcmp(&targets, &before, sizeof(targets)) == 0);
    }
    return 0U;
}

/* 输入拒绝不留下前几路期望电平；供下方负向用例检查无可解释的部分结果。 */
static bool TestOutputTargets_FeedbackMapsAreZero(const SafetyOutputRelayFeedback *feedback)
{
    return (feedback->expected_coil_high_mask == 0U) &&
           (feedback->expected_nc_high_mask == 0U) &&
           (feedback->expected_no_high_mask == 0U) &&
           (feedback->unavailable_mask == 0U) && (feedback->mismatch_mask == 0U);
}

/* 空指针、非法目标及三个原始位图的所有高位必须明确拒绝，不默认为正常或裁剪位图。 */
static uint32_t TestOutputTargets_FeedbackInvalid(void)
{
    static const SafetyRelayOutputTarget bad_targets[] = {
        SAFETY_RELAY_OUTPUT_TARGET_INVALID, (SafetyRelayOutputTarget)3,
        (SafetyRelayOutputTarget)UINT32_MAX
    };
    SafetyOutputTargets targets = {0};
    SafetyOutputRelayFeedback feedback;
    uint32_t channel;
    uint32_t bit;
    size_t variant;

    feedback = SafetyOutputTargets_CheckRelayFeedback(NULL, 0U, 0U, 0U);
    TEST_CHECK(feedback.code == SAFETY_OUTPUT_RELAY_FEEDBACK_INVALID_ARGUMENT);
    TEST_CHECK(feedback.invalid_target_channel == 0U);
    TEST_CHECK(TestOutputTargets_FeedbackMapsAreZero(&feedback));
    for (channel = 0U; channel < 4U; ++channel) {
        targets.relay[channel].target = SAFETY_RELAY_OUTPUT_TARGET_CLOSED_NO_ALARM;
    }
    for (channel = 0U; channel < 4U; ++channel) {
        for (variant = 0U; variant < sizeof(bad_targets) / sizeof(bad_targets[0]); ++variant) {
            targets.relay[channel].target = bad_targets[variant];
            feedback = SafetyOutputTargets_CheckRelayFeedback(&targets, 0U, 15U, 15U);
            TEST_CHECK(feedback.code == SAFETY_OUTPUT_RELAY_FEEDBACK_TARGET_INVALID);
            TEST_CHECK(feedback.invalid_target_channel == (channel + 1U));
            TEST_CHECK(TestOutputTargets_FeedbackMapsAreZero(&feedback));
        }
        targets.relay[channel].target = SAFETY_RELAY_OUTPUT_TARGET_CLOSED_NO_ALARM;
    }
    targets.relay[1].target = SAFETY_RELAY_OUTPUT_TARGET_INVALID;
    targets.relay[3].target = SAFETY_RELAY_OUTPUT_TARGET_INVALID;
    feedback = SafetyOutputTargets_CheckRelayFeedback(&targets, 0U, 15U, 15U);
    TEST_CHECK(feedback.invalid_target_channel == 2U);
    TEST_CHECK(TestOutputTargets_FeedbackMapsAreZero(&feedback));
    targets.relay[1].target = SAFETY_RELAY_OUTPUT_TARGET_CLOSED_NO_ALARM;
    targets.relay[3].target = SAFETY_RELAY_OUTPUT_TARGET_CLOSED_NO_ALARM;
    for (bit = 4U; bit < 32U; ++bit) {
        const uint32_t invalid_bit = UINT32_C(1) << bit;

        for (variant = 0U; variant < 3U; ++variant) {
            const uint32_t nc = (variant == 0U) ? invalid_bit : 0U;
            const uint32_t no = 15U | ((variant == 1U) ? invalid_bit : 0U);
            const uint32_t available = 15U | ((variant == 2U) ? invalid_bit : 0U);

            feedback = SafetyOutputTargets_CheckRelayFeedback(&targets, nc, no, available);
            TEST_CHECK(feedback.code == SAFETY_OUTPUT_RELAY_FEEDBACK_BITS_INVALID);
            TEST_CHECK(feedback.invalid_target_channel == 0U);
            TEST_CHECK(TestOutputTargets_FeedbackMapsAreZero(&feedback));
        }
    }
    /* 本接口仅检查 target，不把 AO 或报警历史偶然合理视为反馈来源认证。 */
    targets.current_mA_x1000 = UINT32_MAX;
    for (channel = 0U; channel < 4U; ++channel) { targets.relay[channel].active_mask = UINT32_MAX; }
    feedback = SafetyOutputTargets_CheckRelayFeedback(&targets, 0U, 15U, 15U);
    TEST_CHECK(feedback.code == SAFETY_OUTPUT_RELAY_FEEDBACK_MATCH);
    return 0U;
}

/*
 * 测试用途：关闭 AO 后坏量程不阻断四路，未就绪/故障仍全部报警。
 * 关键约束：未知开关不等于关闭；关闭不能绕过任一路阈值或历史检查。
 */
static uint32_t TestOutputTargets_OptionalAo(void)
{
    static const SafetyAoParticipation invalid[] = {
        SAFETY_AO_PARTICIPATION_UNKNOWN, (SafetyAoParticipation)3,
        (SafetyAoParticipation)UINT32_MAX
    };
    static const SafetyOutputTargetsMode modes[] = {
        SAFETY_OUTPUT_TARGETS_MODE_PROCESS, SAFETY_OUTPUT_TARGETS_MODE_UNREADY,
        SAFETY_OUTPUT_TARGETS_MODE_FAULT
    };
    const SafetyOutputTargets zero = {0};
    SafetyOutputTargetsInput input = TestOutputTargets_Input();
    SafetyOutputTargets enabled;
    SafetyOutputTargets disabled;
    size_t index;
    size_t channel;

    TEST_CHECK(SafetyOutputTargets_Build(&input, &enabled).code == SAFETY_OUTPUT_TARGETS_RESULT_OK);
    input.ao_participation = SAFETY_AO_PARTICIPATION_DISABLED;
    input.ao.range_100_01mm = input.ao.range_0_01mm;
    TEST_CHECK(SafetyOutputTargets_Build(&input, &disabled).code == SAFETY_OUTPUT_TARGETS_RESULT_OK);
    TEST_CHECK(disabled.ao_participation == SAFETY_AO_PARTICIPATION_DISABLED);
    TEST_CHECK(disabled.current_mA_x1000 == 0U);
    TEST_CHECK(memcmp(enabled.relay, disabled.relay, sizeof(enabled.relay)) == 0);
    for (channel = 0U; channel < SAFETY_OUTPUT_TARGETS_RELAY_COUNT; ++channel) {
        const uint32_t previous_mask = input.previous_active_mask[channel];
        SafetyOutputTargetsStatus status;

        input.relay[channel].digital_source = 0U;
        status = SafetyOutputTargets_Build(&input, &disabled);
        TEST_CHECK(status.code == SAFETY_OUTPUT_TARGETS_RESULT_RELAY_INVALID);
        TEST_CHECK(status.relay_channel == (uint32_t)channel + 1U);
        TEST_CHECK(status.detail == (uint32_t)SAFETY_RELAY_OUTPUT_RESULT_CONFIG_INVALID);
        TEST_CHECK(memcmp(&disabled, &zero, sizeof(disabled)) == 0);
        input.relay[channel].digital_source = (uint32_t)channel + 1U;
        input.previous_active_mask[channel] = 16U;
        status = SafetyOutputTargets_Build(&input, &disabled);
        TEST_CHECK(status.code == SAFETY_OUTPUT_TARGETS_RESULT_RELAY_INVALID);
        TEST_CHECK(status.relay_channel == (uint32_t)channel + 1U);
        TEST_CHECK(status.detail == (uint32_t)SAFETY_RELAY_OUTPUT_RESULT_STATE_INVALID);
        TEST_CHECK(memcmp(&disabled, &zero, sizeof(disabled)) == 0);
        input.previous_active_mask[channel] = previous_mask;
    }
    for (index = 0U; index < sizeof(modes) / sizeof(modes[0]); ++index) {
        size_t invalid_index;

        input.mode = modes[index];
        TEST_CHECK(SafetyOutputTargets_Build(&input, &disabled).code == SAFETY_OUTPUT_TARGETS_RESULT_OK);
        TEST_CHECK(disabled.ao_participation == SAFETY_AO_PARTICIPATION_DISABLED);
        TEST_CHECK(disabled.current_mA_x1000 == 0U);
        if (input.mode != SAFETY_OUTPUT_TARGETS_MODE_PROCESS) {
            for (channel = 0U; channel < SAFETY_OUTPUT_TARGETS_RELAY_COUNT; ++channel) {
                TEST_CHECK(disabled.relay[channel].target == SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM);
                TEST_CHECK(disabled.relay[channel].active_mask == 0U);
            }
        }
        for (invalid_index = 0U; invalid_index < sizeof(invalid) / sizeof(invalid[0]); ++invalid_index) {
            input.ao_participation = invalid[invalid_index];
            (void)memset(&disabled, 0xA5, sizeof(disabled));
            TEST_CHECK(SafetyOutputTargets_Build(&input, &disabled).code ==
                SAFETY_OUTPUT_TARGETS_RESULT_AO_PARTICIPATION_INVALID);
            TEST_CHECK(memcmp(&disabled, &zero, sizeof(disabled)) == 0);
        }
        input.ao_participation = SAFETY_AO_PARTICIPATION_DISABLED;
    }
    return 0U;
}

/* 主机程序返回首个失败行号，不创建线程、外设请求或动态对象。 */
int main(void)
{
    uint32_t result = TestOutputTargets_ProcessAndHistory();

    if (result == 0U) { result = TestOutputTargets_ForcedAndRecovery(); }
    if (result == 0U) { result = TestOutputTargets_AllOrNothing(); }
    if (result == 0U) { result = TestOutputTargets_Invalid(); }
    if (result == 0U) { result = TestOutputTargets_Alias(); }
    if (result == 0U) { result = TestOutputTargets_FeedbackTruthTable(); }
    if (result == 0U) { result = TestOutputTargets_FeedbackInvalid(); }
    if (result == 0U) { result = TestOutputTargets_OptionalAo(); }
    return (int)result;
}
