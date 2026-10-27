/*
 * 模块职责：定义安全配置快照到方式 5 纯算法配置的产品私有投影接口。
 * 数据边界：只映射已校验安全配置快照中的六个定频算法字段。
 * 集成边界：本头文件不属于产品 Public ABI，不构造运行核配置，也不签发 receipt 或 permit。
 */
#ifndef SAFETY_FIXED_FREQUENCY_CONFIG_INTERNAL_H_
#define SAFETY_FIXED_FREQUENCY_CONFIG_INTERNAL_H_

#include "../../Public/safety_config_snapshot.h"
#include "../../Public/safety_fixed_frequency.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 配置投影结果；成功只表示纯算法配置自洽。 */
typedef enum {
    SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_OK = 0,
    SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_INVALID_ARGUMENT,
    SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_SOURCE_INVALID
} SafetyFixedFrequencyConfigProjectionResult;

/*
 * 函数用途：从完整安全配置快照机械投影方式 5 纯算法配置。
 * 调用场景：安全测量产品私有路径，以及候选主机验证对同一实现的受控复用。
 * 关键约束：输入输出重叠时先拒绝并保持对象；对象独立后先复制并校验局部
 *           快照，再映射六个字段，非空输出失败时清零。
 *           普通测量若需复用必须经后续获批的 Public 门面，不得直接包含本私有头。
 *           不转发搜索期限、位置边界、参数身份，也不构造 SafetyRuntimeConfig。
 */
SafetyFixedFrequencyConfigProjectionResult
SafetyFixedFrequencyConfigProjection_Build(
    const SafetyConfigSnapshot *source_snapshot,
    SafetyFixedFrequencyConfig *out_config);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_FIXED_FREQUENCY_CONFIG_INTERNAL_H_ */
