/*
 * 模块职责：定义 host-only RESULT_PUBLISH 票据与同次输入、位置、上下文和值内容的绑定候选。
 * 数据边界：对象按值保存 owner 票据、结果内容、位置值和完整消费上下文，不保存指针或端口状态。
 * 集成边界：本接口只准备并复核供结果端口签发能力的绑定值，不构造完成事件，也不授予产品权限。
 */
#ifndef SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_H_
#define SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_H_

#include <stdbool.h>
#include <stdint.h>

#include "safety_result_content_internal.h"
#include "safety_runtime_owner_candidate.h"
#include "safety_runtime_projection_candidate.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 固定布局只用于同一构建内的 host-only 值对象。 */
#define SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_SCHEMA_VERSION 2UL
#define SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_STRUCT_SIZE 520UL

/* PREPARED_OK 只表示当前 owner 下的载荷值已绑定，不表示端口已经发布。 */
typedef enum {
    SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PREPARED_OK = 0,
    SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_INVALID_ARGUMENT,
    SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_OWNER_STATE_INVALID,
    SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_ACTION_TICKET_INVALID,
    SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_ACTION_TICKET_MISMATCH,
    SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_ACTION_TYPE_INVALID,
    SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_INPUT_INVALID,
    SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PAYLOAD_MISMATCH,
    SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_CONTENT_INVALID,
    SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_RETRY_GENERATION_EXHAUSTED,
    SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_BINDING_INVALID
} SafetyRuntimeResultBindingCandidateResult;

/*
 * 外层只封印准备时的 owner 摘要和四个嵌套值对象。
 * CRC32C 用于随机损坏检测，不构成来源认证、authority、receipt 或发布许可。
 */
typedef struct {
    uint32_t schema_version;
    uint32_t struct_size;
    uint32_t binding_crc32c;
    uint32_t binding_crc32c_inverse;
    uint32_t prepared_owner_state_crc32c;
    uint32_t prepared_owner_state_crc32c_inverse;
    SafetyRuntimeOwnerCandidateActionTicket action_ticket;
    SafetyResultContent result_content;
    SafetyPositionCoordinateCandidateValue position_value;
    SafetyFixedFrequencyInputProjectionContext input_context;
} SafetyRuntimeResultBindingCandidate;

/*
 * 函数用途：把当前 RESULT_PUBLISH 票据与同次输入、位置值和关闭门代次准备为完整绑定。
 * 调用场景：owner 提交发布动作后、fake result sink 构造成功完成事实前立即调用。
 * 关键约束：七个对象必须两两独立；以 owner 当前时刻复用纯投影，不调用 Step/Tick、完成构造或结果门。
 *           重叠时在首次内容访问和输出写入前拒绝并保持对象；其它失败清零独立输出。
 */
SafetyRuntimeResultBindingCandidateResult
SafetyRuntimeResultBindingCandidate_Prepare(
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetyRuntimeOwnerCandidateActionTicket *action_ticket,
    const SafetyInputSnapshot *source_input,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    const SafetyPositionCoordinateCandidateValue *position_value,
    uint32_t expected_position_unit_contract_id,
    uint32_t closed_gate_epoch,
    SafetyRuntimeResultBindingCandidate *out_binding);

/*
 * 函数用途：把完整结果绑定严格推进到同一逻辑动作的下一次真实端口尝试。
 * 调用场景：前一端口尝试已经被调用方明确放弃，结果端口准备换代重发时调用。
 * 关键约束：五个对象必须两两独立；只改写嵌套票据重试代次及相关封印，终点失败关闭。
 */
SafetyRuntimeResultBindingCandidateResult
SafetyRuntimeResultBindingCandidate_AdvanceRetryGeneration(
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    uint32_t expected_position_unit_contract_id,
    const SafetyRuntimeResultBindingCandidate *binding,
    SafetyRuntimeResultBindingCandidate *out_binding);

/*
 * 函数用途：复核绑定对象仍匹配当前 owner、消费上下文和位置合同。
 * 调用场景：host-only 结果端口在签发一次性能力和提交前调用。
 * 关键约束：四个对象必须两两独立；true 只表示立即消费的纯值关系成立，不证明后续新鲜性或真实发布。
 */
bool SafetyRuntimeResultBindingCandidate_IsValidForOwner(
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    uint32_t expected_position_unit_contract_id,
    const SafetyRuntimeResultBindingCandidate *binding);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_H_ */
