/*
 * 模块职责：实现非锁存安全继电器报警的唯一受控纯算法。
 * 兼容边界：高限含等于、低限含等于，只有上一轮活动的级别使用回差。
 * 集成边界：不写硬件、不驱动运行状态；尚不接入产品输出协调器。
 */
#include <stdint.h>
#include "../Public/safety_relay_output.h"
#include "../Internal/safety_value_helpers.h"

#include <limits.h>
#include <stddef.h>

_Static_assert(CHAR_BIT == 8, "relay output requires eight-bit bytes");
_Static_assert(sizeof(SafetyRelayOutputConfig) == 24UL,
               "relay config layout changed");
_Static_assert(sizeof(SafetyRelayOutputValue) == 8UL,
               "relay value layout changed");

/*
 * 函数用途：以固定边界的字节地址相等比较识别完整和部分对象重叠。
 * 调用场景：任何内容读取和输出清空前；调用方已检查两个指针非空。
 * 关键约束：不比较无关指针大小、不读取对象字节、不转换成整数地址。
 */
static bool SafetyRelayOutput_Overlap(
    const SafetyRelayOutputConfig *config,
    const SafetyRelayOutputValue *output)
{
    return SafetyValue_ObjectsOverlap((const uint8_t *)config, sizeof(*config),
        (const uint8_t *)output, sizeof(*output));
}

/*
 * 函数用途：判定一个级别的含边界阈值及释放回差。
 * 调用场景：正常值计算；参数均已通过范围检查，历史活动态按值传入。
 * 关键约束：使用 int64_t 承接阈值加减，防止极端 int32_t 阈值溢出。
 */
static bool SafetyRelayOutput_Active(
    int32_t position,
    int32_t threshold,
    uint32_t hysteresis,
    bool was_active,
    bool high_limit)
{
    const int64_t lag = was_active ? (int64_t)hysteresis : INT64_C(0);
    const int64_t release = high_limit ?
        ((int64_t)threshold - lag) : ((int64_t)threshold + lag);

    return high_limit ? ((int64_t)position >= release) :
        ((int64_t)position <= release);
}

/*
 * 函数用途：计算四级报警并选择既有 1～7 报警组合，不依赖普通服务。
 * 调用场景：四路通道各调用一次，位图由上层按同一安全会话分别保存。
 * 关键约束：只有成功结果可作为正常目标；失败的 INVALID 绝非无报警。
 */
SafetyRelayOutputResult SafetyRelayOutput_Evaluate(
    const SafetyRelayOutputConfig *config,
    int32_t value_01mm,
    uint32_t previous_active_mask,
    SafetyRelayOutputValue *out_value)
{
    static const uint32_t selection_masks[7] = {2U, 1U, 3U, 4U, 8U, 12U, 15U};
    SafetyRelayOutputResult result =
        SAFETY_RELAY_OUTPUT_RESULT_INVALID_ARGUMENT;

    if ((out_value != NULL) &&
        ((config == NULL) || !SafetyRelayOutput_Overlap(config, out_value))) {
        const SafetyRelayOutputValue zero = {0};

        *out_value = zero;
        if (config != NULL) {
            result = SAFETY_RELAY_OUTPUT_RESULT_CONFIG_INVALID;
            if ((config->digital_source >= 1U) && (config->digital_source <= 7U) &&
                (config->hysteresis_01mm <= (uint32_t)INT32_MAX) &&
                (config->hh_threshold_01mm >= config->h_threshold_01mm) &&
                (config->h_threshold_01mm >= config->l_threshold_01mm) &&
                (config->l_threshold_01mm >= config->ll_threshold_01mm)) {
                result = SAFETY_RELAY_OUTPUT_RESULT_STATE_INVALID;
                if ((previous_active_mask & 0xFFFFFFF0UL) == 0U) {
                    SafetyRelayOutputValue value = {0};
                    const uint32_t lag = config->hysteresis_01mm;

                    if (SafetyRelayOutput_Active(value_01mm,
                        config->hh_threshold_01mm, lag, (previous_active_mask & 1U) != 0U, true)) {
                        value.active_mask |= SAFETY_RELAY_OUTPUT_HH_MASK;
                    }
                    if (SafetyRelayOutput_Active(value_01mm,
                        config->h_threshold_01mm, lag, (previous_active_mask & 2U) != 0U, true)) {
                        value.active_mask |= SAFETY_RELAY_OUTPUT_H_MASK;
                    }
                    if (SafetyRelayOutput_Active(value_01mm,
                        config->l_threshold_01mm, lag, (previous_active_mask & 4U) != 0U, false)) {
                        value.active_mask |= SAFETY_RELAY_OUTPUT_L_MASK;
                    }
                    if (SafetyRelayOutput_Active(value_01mm,
                        config->ll_threshold_01mm, lag, (previous_active_mask & 8U) != 0U, false)) {
                        value.active_mask |= SAFETY_RELAY_OUTPUT_LL_MASK;
                    }
                    value.target =
                        ((value.active_mask & selection_masks[config->digital_source - 1U]) != 0U) ?
                        SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM :
                        SAFETY_RELAY_OUTPUT_TARGET_CLOSED_NO_ALARM;
                    *out_value = value;
                    result = SAFETY_RELAY_OUTPUT_RESULT_OK;
                }
            }
        }
    }
    return result;
}

/*
 * 函数用途：将安全过程、未就绪、故障及普通域映射成安全界位来源的触点目标。
 * 调用场景：输出协调层已选定状态后；不存在自动复位、保持或锁存副作用。
 * 关键约束：普通域、未就绪和故障忽略旧过程目标；未知模式拒绝而非默认为正常。
 */
SafetyRelayOutputResult SafetyRelayOutput_SelectTarget(
    SafetyRelayOutputMode mode,
    SafetyRelayOutputTarget process_target,
    SafetyRelayOutputTarget *out_target)
{
    SafetyRelayOutputResult result =
        SAFETY_RELAY_OUTPUT_RESULT_INVALID_ARGUMENT;

    if (out_target != NULL) {
        *out_target = SAFETY_RELAY_OUTPUT_TARGET_INVALID;
        result = SAFETY_RELAY_OUTPUT_RESULT_MODE_INVALID;
        switch (mode) {
            /* 退出安全域即失去结果许可，旧无报警目标不能使安全界位通道闭合。 */
            case SAFETY_RELAY_OUTPUT_MODE_ORDINARY:
            case SAFETY_RELAY_OUTPUT_MODE_UNREADY:
            case SAFETY_RELAY_OUTPUT_MODE_FAULT:
                *out_target = SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM;
                result = SAFETY_RELAY_OUTPUT_RESULT_OK;
                break;
            case SAFETY_RELAY_OUTPUT_MODE_PROCESS:
                result = SAFETY_RELAY_OUTPUT_RESULT_STATE_INVALID;
                if ((process_target == SAFETY_RELAY_OUTPUT_TARGET_CLOSED_NO_ALARM) ||
                    (process_target == SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM)) {
                    *out_target = process_target;
                    result = SAFETY_RELAY_OUTPUT_RESULT_OK;
                }
                break;
            case SAFETY_RELAY_OUTPUT_MODE_UNKNOWN:
            default: /* No action. */
                break;
        }
    }
    return result;
}
