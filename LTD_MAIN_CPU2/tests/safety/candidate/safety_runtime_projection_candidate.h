/*
 * 模块职责：定义主机候选验证使用的会话配置和复合输入到运行核值对象的纯投影接口。
 * 数据边界：只生成 SafetyRuntimeConfig 和 SafetyRuntimeSample，不创建运行状态或端口动作。
 * 集成边界：本接口不属于产品 Public ABI，不签发 admission、receipt、permit 或运行权限。
 */
#ifndef SAFETY_RUNTIME_PROJECTION_CANDIDATE_H_
#define SAFETY_RUNTIME_PROJECTION_CANDIDATE_H_

#include <stdint.h>

#include "safety_fixed_frequency_input_internal.h"
#include "safety_position_coordinate_candidate.h"
#include "safety_runtime_internal.h"
#include "safety_session_config_candidate.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 仍须由正式 authority 冻结的运行核本地限制；候选层不提供隐式默认值。 */
typedef struct {
    uint32_t action_timeout_ms;
    uint32_t maximum_sample_counter_delta;
} SafetyRuntimeProjectionLimitsCandidate;

/* 候选投影结果只描述纯值检查，不表示产品安全测量已经获准运行。 */
typedef enum {
    SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_OK = 0,
    SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_INVALID_ARGUMENT,
    SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_SESSION_CONFIG_INVALID,
    SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_RUNTIME_CONFIG_INVALID,
    SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_INPUT_INVALID,
    SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_CONTEXT_MISMATCH,
    SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_TIME_INVALID,
    SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_POSITION_INVALID
} SafetyRuntimeProjectionCandidateResult;

/*
 * 函数用途：把同一身份下的会话配置机械投影为运行核启动配置。
 * 调用场景：主机候选验证，以及未来正式准入所有者完成来源验证后的值准备研究。
 * 关键约束：四个对象任意重叠时在首次内容访问前拒绝并保持对象；其它失败清零独立输出。
 *           action timeout 和 sample counter delta 必须显式传入，不得由候选层猜测默认值。
 */
SafetyRuntimeProjectionCandidateResult
SafetyRuntimeProjectionCandidate_BuildConfig(
    const SafetySessionConfigCandidate *session_config,
    const SafetyResolvedTimingIdentityCandidate *expected_timing_identity,
    const SafetyRuntimeProjectionLimitsCandidate *limits,
    SafetyRuntimeConfig *out_config);

/*
 * 函数用途：把当前上下文内的复合输入和已绑定位置值投影为运行核样本。
 * 调用场景：主机 fake-port 流水线验证，以及未来正式输入适配器的无权限值准备研究。
 * 关键约束：五个对象任意重叠时在首次内容访问前拒绝并保持对象；其它失败清零独立输出。
 *           投影时重新检查传感器、位置和运动当前年龄及停稳后半开期限。
 */
SafetyRuntimeProjectionCandidateResult
SafetyRuntimeProjectionCandidate_BuildSampleForContext(
    const SafetyInputSnapshot *source_input,
    const SafetyFixedFrequencyInputProjectionContext *expected_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    const SafetyPositionCoordinateCandidateValue *position_value,
    uint32_t expected_position_unit_contract_id,
    uint64_t now_ms,
    SafetyRuntimeSample *out_sample);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_RUNTIME_PROJECTION_CANDIDATE_H_ */
