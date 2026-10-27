/*
 * @FilePath     : \CUBE\LTD_MAIN_CPU2\tests\safety\safety_test_runtime_fixture.h
 * @Description  :
 * @Author       : Aubon
 * @Date         : 2026-10-23 14:37:56
 * @LastEditors  : Duan Xuebin
 * @LastEditTime : 2026-10-26 09:20:43
 * Copyright 2026 Aubon, All Rights Reserved.
 * 2026-10-23 14:37:56
 */
/* 共用主机运行核输入准备；不参与产品运行或替代测试的独立断言。 */
#ifndef SAFETY_TEST_RUNTIME_FIXTURE_H_
#define SAFETY_TEST_RUNTIME_FIXTURE_H_

#include "candidate/safety_runtime_owner_candidate.h"
#include "../../Services/Safety/Internal/Config/safety_fixed_frequency_config_internal.h"
#include <string.h>

/* 四组测试相同的运行核配置；保持原字段值及全零初始化。 */
static inline SafetyRuntimeConfig SafetyTest_MakeRuntimeConfig(void)
{
    SafetyRuntimeConfig config = {0};

    config.fixed_frequency.target_frequency_hz_x1000 = UINT32_C(5200000);
    config.fixed_frequency.deadband_hz_x1000 = UINT32_C(15000);
    config.fixed_frequency.min_speed_x100 = UINT32_C(10);
    config.fixed_frequency.max_speed_x100 = UINT32_C(200);
    config.fixed_frequency.error_full_scale_hz_x1000 = UINT32_C(100000);
    config.fixed_frequency.stable_sample_count = UINT32_C(3);
    config.action_timeout_ms = UINT32_C(100);
    config.sample_timeout_ms = UINT32_C(500);
    config.result_timeout_ms = UINT32_C(5000);
    config.maximum_sample_age_ms = UINT32_C(50);
    config.maximum_sample_counter_delta = UINT32_C(100);
    config.minimum_position_01mm = 0;
    config.maximum_position_01mm = 100000;
    return config;
}

/* 发布夹具投影仍经过原完整配置入口，不生成或改写任何期望值。 */
static inline bool SafetyTest_ProjectPublicationRuntimeConfig(
    const SafetyConfigSnapshot *config,
    SafetyFixedFrequencyConfig *out_algorithm_config,
    SafetyRuntimeConfig *out_runtime_config)
{
    if (SafetyFixedFrequencyConfigProjection_Build(
            config, out_algorithm_config) !=
        SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_OK) {
        return false;
    }
    (void)memset(out_runtime_config, 0, sizeof(*out_runtime_config));
    out_runtime_config->fixed_frequency = *out_algorithm_config;
    out_runtime_config->action_timeout_ms = 100U;
    out_runtime_config->sample_timeout_ms = 500U;
    out_runtime_config->result_timeout_ms = 5000U;
    out_runtime_config->maximum_sample_age_ms = 50U;
    out_runtime_config->maximum_sample_counter_delta = 10U;
    out_runtime_config->minimum_position_01mm = 0;
    out_runtime_config->maximum_position_01mm = 100000;
    return SafetyRuntime_IsConfigValid(out_runtime_config) != 0U;
}

/* 只在原提交成功结果下推进夹具状态，测试断言仍留在调用处。 */
static inline bool SafetyTest_TickOwner(
    const SafetyRuntimeOwnerCandidateContext *context,
    SafetyRuntimeOwnerCandidateState *state,
    const SafetyRuntimeEvent *event,
    SafetyRuntimeOwnerCandidateAdvance *out_advance)
{
    SafetyRuntimeOwnerCandidateResult result;

    result = SafetyRuntimeOwnerCandidate_Tick(
        context,
        state->binding.runtime_generation,
        state,
        event,
        out_advance);
    if (result != SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK) {
        return false;
    }
    *state = out_advance->next_state;
    return true;
}

#endif /* SAFETY_TEST_RUNTIME_FIXTURE_H_ */
