/*
 * 模块职责：定义主机候选验证使用的运行核启动和样本规范入口。
 * 数据边界：入口只组合既有纯值投影与唯一运行核 owner，不保存状态或输入指针。
 * 集成边界：本接口不属于产品 Public ABI，不签发 authority、receipt、permit 或发布权限。
 */
#ifndef SAFETY_RUNTIME_INGRESS_CANDIDATE_H_
#define SAFETY_RUNTIME_INGRESS_CANDIDATE_H_

#include <stdint.h>

#include "safety_runtime_owner_candidate.h"
#include "safety_runtime_projection_candidate.h"
#include "safety_stable_result_candidate.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 结果值保留入口、投影和 owner 三个失败域；每个底层非成功结果均有唯一映射。
 * 只有 COMMITTED_OK 和 COMMITTED_FAULT_LOCKED 表示完整 Advance 已发布。
 */
typedef enum {
    SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_OK = 0,
    SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED,
    SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_INVALID_ARGUMENT,
    SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_CONTEXT_MISMATCH,
    SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_PROJECTION_INVALID_ARGUMENT,
    SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_PROJECTION_SESSION_CONFIG_INVALID,
    SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_PROJECTION_RUNTIME_CONFIG_INVALID,
    SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_PROJECTION_INPUT_INVALID,
    SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_PROJECTION_CONTEXT_MISMATCH,
    SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_PROJECTION_TIME_INVALID,
    SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_PROJECTION_POSITION_INVALID,
    SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_OWNER_INVALID_ARGUMENT,
    SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_OWNER_CONTEXT_INVALID,
    SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_OWNER_STATE_INVALID,
    SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_OWNER_CONTEXT_MISMATCH,
    SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_OWNER_GENERATION_MISMATCH,
    SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_OWNER_GENERATION_EXHAUSTED,
    SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR
} SafetyRuntimeIngressCandidateResult;

/*
 * 样本入口的原子提交值；owner 推进和稳定层观测必须来自同一次调用。
 * observed_transition_valid 为零时观测对象保持全零，不得解释为算法转换。
 */
typedef struct {
    SafetyRuntimeOwnerCandidateAdvance owner_advance;
    SafetyStableResultCandidateObservedTransition observed_transition;
    uint32_t observed_transition_valid;
    uint32_t reserved_zero;
} SafetyRuntimeIngressCandidateSampleAdvance;

/*
 * 函数用途：从同一配置身份构造规范启动事件并推进唯一 owner 一次。
 * 调用场景：主机候选流水线已经建立会话纯值和外部期望代际后调用。
 * 关键约束：六个外部对象任意重叠时在首次内容访问前拒绝并保持对象；
 *           其它失败清零独立输出，期望代际不得从当前状态反推。
 */
SafetyRuntimeIngressCandidateResult
SafetyRuntimeIngressCandidate_AdvanceStart(
    const SafetyRuntimeOwnerCandidateContext *expected_owner_context,
    uint64_t expected_runtime_generation,
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetySessionConfigCandidate *session_config,
    const SafetyResolvedTimingIdentityCandidate *expected_timing_identity,
    const SafetyRuntimeProjectionLimitsCandidate *limits,
    uint64_t now_ms,
    SafetyRuntimeOwnerCandidateAdvance *out_advance);

/*
 * 函数用途：从同一 owner 上下文的完整输入和位置值构造规范样本事件并推进一次。
 * 调用场景：主机候选流水线已经形成复合输入和绑定位置工程值后调用。
 * 关键约束：七个外部对象任意重叠时在首次内容访问前拒绝并保持对象；
 *           其它失败清零独立输出；真实 Step 观测只在本调用栈内绑定 source_input 内容 CRC，
 *           不选择产品位置单位或输入 authority。
 */
SafetyRuntimeIngressCandidateResult
SafetyRuntimeIngressCandidate_AdvanceSample(
    const SafetyRuntimeOwnerCandidateContext *expected_owner_context,
    uint64_t expected_runtime_generation,
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetyInputSnapshot *source_input,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    const SafetyPositionCoordinateCandidateValue *position_value,
    uint32_t expected_position_unit_contract_id,
    uint64_t now_ms,
    SafetyRuntimeIngressCandidateSampleAdvance *out_advance);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_RUNTIME_INGRESS_CANDIDATE_H_ */
