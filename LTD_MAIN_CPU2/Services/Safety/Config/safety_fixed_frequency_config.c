/*
 * 模块职责：实现安全配置快照到方式 5 纯算法配置的产品私有纯值投影。
 * 安全边界：只接受完整性和固定字段均有效的快照，失败时不得发布部分配置。
 * 集成边界：本文件不读取普通参数或运行态，也不执行任何硬件动作。
 */
#include <stdint.h>
#include "../Internal/Config/safety_fixed_frequency_config_internal.h"
#include "../Internal/Core/safety_value_helpers_internal.h"

#include <stddef.h>
#include <string.h>

/*
 * 函数用途：从安全配置快照逐字段构造方式 5 纯算法配置。
 * 调用场景：安全会话冻结配置后为固定定频控制核准备输入时调用。
 * 关键约束：先校验局部副本，不保留普通参数或运行态引用。
 */
SafetyFixedFrequencyConfigProjectionResult
SafetyFixedFrequencyConfigProjection_Build(
    const SafetyConfigSnapshot *source_snapshot,
    SafetyFixedFrequencyConfig *out_config)
{
    SafetyConfigSnapshot source_copy;
    SafetyFixedFrequencyConfig projection;
    SafetyFixedFrequencyConfigProjectionResult result =
        SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_INVALID_ARGUMENT;
    uint8_t objects_overlap = 0U;

    if ((out_config != NULL) && (source_snapshot != NULL)) {
        objects_overlap = (SafetyValue_ObjectsOverlap(
            (const uint8_t *)source_snapshot,
            sizeof(*source_snapshot),
            (const uint8_t *)out_config,
            sizeof(*out_config))) ? 1U : 0U;
    }
    if ((out_config != NULL) && (objects_overlap == 0U)) {
        (void)memset(out_config, 0, sizeof(*out_config));
        if (source_snapshot != NULL) {
            (void)memcpy(&source_copy, source_snapshot, sizeof(source_copy));
            result =
                SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_SOURCE_INVALID;
            if (SafetyConfigSnapshot_IsValid(&source_copy)) {
                (void)memset(&projection, 0, sizeof(projection));
                projection.target_frequency_hz_x1000 =
                    source_copy.target_frequency_hz_x1000;
                projection.deadband_hz_x1000 =
                    source_copy.deadband_hz_x1000;
                projection.min_speed_x100 =
                    source_copy.motion_command_min_raw;
                projection.max_speed_x100 =
                    source_copy.motion_command_max_raw;
                projection.error_full_scale_hz_x1000 =
                    source_copy.error_full_scale_hz_x1000;
                projection.stable_sample_count =
                    source_copy.stable_sample_count;
                if (SafetyFixedFrequency_ValidateConfig(&projection) ==
                    SAFETY_FIXED_FREQUENCY_RESULT_OK) {
                    (void)memcpy(
                        out_config, &projection, sizeof(*out_config));
                    result =
                        SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_OK;
                }
            }
        }
    }

    return result;
}

/*
 * 函数用途：把已校验快照投影为定频算法配置，复用唯一产品实现。
 * 安全边界：只投影值，不授予运行、资源或生产准入资格。
 * 关键约束：输入输出重叠时拒绝并保持对象，其它失败清空独立输出。
 */
bool SafetyConfigSnapshot_ProjectFixedFrequency(
    const SafetyConfigSnapshot *source_snapshot,
    SafetyFixedFrequencyConfig *out_config)
{
    return SafetyFixedFrequencyConfigProjection_Build(source_snapshot, out_config) ==
           SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_OK;
}
