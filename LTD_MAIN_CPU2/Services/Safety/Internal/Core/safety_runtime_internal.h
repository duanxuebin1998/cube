/*
 * 模块职责：保留运行核内部配置复核和显式验证钩子。
 * 分层边界：公共值类型及运行接口统一由 Public 头提供，不复制 ABI。
 */
#ifndef SAFETY_RUNTIME_INTERNAL_H_
#define SAFETY_RUNTIME_INTERNAL_H_

#include "../../Public/safety_runtime.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 函数用途：复核运行核启动配置中可由纯值独立判断的全部不变量。
 * 调用场景：运行核接收启动事件，以及候选投影完成机械映射后调用。
 * 关键约束：调用方必须提供非空局部对象；本函数不验证来源、身份、准入或时域权限。
 */
static inline uint8_t SafetyRuntime_IsConfigValid(
    const SafetyRuntimeConfig *config)
{
    uint8_t is_valid = 1U;

    if (SafetyFixedFrequency_ValidateConfig(&config->fixed_frequency) !=
        SAFETY_FIXED_FREQUENCY_RESULT_OK) {
        is_valid = 0U;
    }
    if ((config->action_timeout_ms == 0U) ||
        (config->sample_timeout_ms == 0U) ||
        (config->result_timeout_ms == 0U) ||
        (config->maximum_sample_age_ms == 0U) ||
        (config->maximum_sample_counter_delta == 0U) ||
        (config->maximum_sample_age_ms > config->sample_timeout_ms) ||
        (config->minimum_position_01mm >= config->maximum_position_01mm)) {
        is_valid = 0U;
    }

    return is_valid;
}

#if defined(SAFETY_RUNTIME_VALIDATION_HOOKS)
/* 仅供候选主机故障注入重新封印人工构造状态；产品构建不得定义该宏。 */
void SafetyRuntime_ValidationSeal(SafetyRuntime *runtime);
#endif

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_RUNTIME_INTERNAL_H_ */
