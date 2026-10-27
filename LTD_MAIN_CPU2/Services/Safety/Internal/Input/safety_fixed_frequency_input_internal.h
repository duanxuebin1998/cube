/*
 * 模块职责：定义当前安全上下文到方式 5 纯算法输入的产品私有投影接口。
 * 数据边界：先绑定会话、配置、时域和消费期限，再只投影频率、样本序号和实际方向。
 * 集成边界：本接口不属于产品 Public ABI，不签发 receipt、permit 或结果发布授权。
 */
#ifndef SAFETY_FIXED_FREQUENCY_INPUT_INTERNAL_H_
#define SAFETY_FIXED_FREQUENCY_INPUT_INTERNAL_H_

#include <stdint.h>

#include "../../Public/safety_fixed_frequency.h"
#include "safety_input_snapshot_internal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 输入投影结果；成功只表示来源内容自洽且三个字段已按值复制。 */
typedef enum {
    SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK = 0,
    SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_INVALID_ARGUMENT,
    SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_SOURCE_INVALID,
    SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_CONTEXT_MISMATCH,
    SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_TIME_INVALID
} SafetyFixedFrequencyInputProjectionResult;

/* 调用方冻结的当前消费上下文；deadline 仍是待正式 authority 绑定的纯值。 */
typedef struct {
    uint64_t boot_incarnation_id;
    uint64_t safety_session_epoch_id;
    uint32_t time_domain_id;
    uint32_t config_generation;
    uint32_t config_crc32c;
    uint64_t consume_deadline_ms;
} SafetyFixedFrequencyInputProjectionContext;

/*
 * 函数用途：在当前上下文和半开消费期限内投影一份方式 5 纯算法输入。
 * 调用场景：安全测量产品私有路径，以及同一纯值投影的受控主机验证。
 * 关键约束：三个非空对象任意重叠时先拒绝并保持对象；对象独立后先复制来源和
 *           上下文，非空输出在失败时清零；仅精确匹配身份并检查时间。
 *           不解释 raw 位置，不把上下文纯值当作 authority，也不签发稳定或发布许可。
 */
SafetyFixedFrequencyInputProjectionResult
SafetyFixedFrequencyInputProjection_BuildForContext(
    const SafetyInputSnapshot *source_input,
    const SafetyFixedFrequencyInputProjectionContext *expected_context,
    uint64_t now_ms,
    SafetyFixedFrequencyInput *out_input);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_FIXED_FREQUENCY_INPUT_INTERNAL_H_ */
