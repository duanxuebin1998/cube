/*
 * 模块职责：定义主机候选验证使用的方式 5 已观测转换与结果内容绑定边界。
 * 数据边界：状态只保存 owner 摘要、调用方上下文、消费进度和选中内容 CRC 对。
 * 集成边界：消费接口不推进方式 5，不属于产品 Public ABI，也不开放结果门禁。
 */
#ifndef SAFETY_STABLE_RESULT_CANDIDATE_H_
#define SAFETY_STABLE_RESULT_CANDIDATE_H_

#include <stdbool.h>
#include <stdint.h>

#include "safety_config_snapshot.h"
#include "safety_fixed_frequency.h"
#include "safety_fixed_frequency_input_internal.h"
#include "safety_result_content_internal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 候选稳定绑定状态结构版本。 */
#define SAFETY_STABLE_RESULT_CANDIDATE_SCHEMA_VERSION 4UL
/* Schema 4 固定为 120 字节，结构布局变化必须同步升级 schema。 */
#define SAFETY_STABLE_RESULT_CANDIDATE_STATE_SIZE 120UL

/* 已消费输入以及已选择内容的显式绑定标志。 */
#define SAFETY_STABLE_RESULT_CANDIDATE_BINDING_FLAG_INPUT_BOUND 0x00000001UL
#define SAFETY_STABLE_RESULT_CANDIDATE_BINDING_FLAG_CONTENT_SELECTED \
    0x00000002UL

/* 候选消费结果；CONTENT_READY 仍只表示当前输入内容被选中。 */
typedef enum {
    SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT = 0,
    SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONTENT_READY,
    SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT,
    SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONFIG_INVALID,
    SAFETY_STABLE_RESULT_CANDIDATE_RESULT_STATE_INVALID,
    SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INPUT_REJECTED,
    SAFETY_STABLE_RESULT_CANDIDATE_RESULT_SAMPLE_SEQUENCE_ERROR,
    SAFETY_STABLE_RESULT_CANDIDATE_RESULT_TRANSITION_INVALID,
    SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONTENT_ERROR
} SafetyStableResultCandidateResult;

/*
 * 候选状态只镜像唯一方式 5 owner 的摘要，不保存第二份算法状态。
 * owner_state_crc32c 只用于检测错配和随机损坏，不构成密码学身份或 authority。
 * selected_result_content_crc32c 只绑定内容值，不构成发布许可。
 */
typedef struct {
    uint32_t schema_version;
    uint32_t struct_size;
    uint32_t state_crc32c;
    uint32_t state_crc32c_inverse;
    uint64_t boot_incarnation_id;
    uint64_t safety_session_epoch_id;
    uint64_t consume_deadline_ms;
    uint32_t time_domain_id;
    uint32_t config_generation;
    uint32_t config_crc32c;
    uint32_t closed_gate_epoch;
    uint32_t maximum_sample_counter_delta;
    uint32_t owner_state_crc32c;
    uint32_t owner_state_crc32c_inverse;
    uint32_t last_consumed_sample_counter;
    uint32_t binding_flags;
    uint32_t selected_result_content_crc32c;
    uint32_t selected_result_content_crc32c_inverse;
    uint32_t post_stop_required;
    uint32_t post_stop_counter_present;
    uint32_t post_stop_barrier_sample_counter;
    uint32_t stop_receipt_tag;
    uint32_t reserved_zero;
    uint64_t stop_confirmed_at_ms;
    uint64_t post_stop_input_deadline_ms;
} SafetyStableResultCandidateState;

/*
 * 一次候选消费的原子输出；调用方只在消费函数返回两种成功结果后提交下一绑定。
 * owner 转换由唯一运行态 owner 单独提交；任何失败均不得提交绑定或执行控制。
 * content 在 NO_CONTENT 时保持全零，在 CONTENT_READY 时绑定同一次完整输入快照。
 */
typedef struct {
    SafetyStableResultCandidateState next_binding;
    SafetyResultContent content;
} SafetyStableResultCandidateConsumption;

/*
 * 唯一 owner 在同一调用栈内冻结的已观测转换和完整输入内容标识。
 * CRC 对只绑定纯值并检测随机错配，不证明来源、时序或产品 authority。
 */
typedef struct {
    SafetyFixedFrequencyTransition transition;
    uint32_t source_input_content_crc32c;
    uint32_t source_input_content_crc32c_inverse;
} SafetyStableResultCandidateObservedTransition;

/*
 * 函数用途：从有效配置、关闭门代次、调用方上下文和显式 owner 初态初始化绑定状态。
 * 调用场景：主机候选验证开始一条新的纯值稳定链时调用。
 * 关键约束：输出必须与三个输入对象完全分离；重叠时在首次内容访问前返回且全部对象保持。
 *           对象独立后的任一失败清零非空输出；关闭门代次必须是普通非零值，
 *           owner 初态允许全零 pristine，或 sample_seen=1、计数器为 live、
 *           stable_sample_count=0、result_valid=0 的停机后状态；本函数只绑定摘要，
 *           不调用算法初始化接口，也不把初态当作已消费输入。
 */
SafetyStableResultCandidateResult SafetyStableResultCandidate_Init(
    const SafetyConfigSnapshot *config_snapshot,
    const SafetyFixedFrequencyInputProjectionContext *expected_context,
    uint32_t closed_gate_epoch,
    uint32_t maximum_sample_counter_delta,
    const SafetyFixedFrequencyState *initial_owner_state,
    SafetyStableResultCandidateState *out_state);

/*
 * 函数用途：复核候选状态的身份、owner 摘要关系和 CRC32C 封印。
 * 调用场景：每次候选消费前以及主机故障注入后调用。
 * 关键约束：返回 true 只表示纯值状态自洽，不构成稳定 receipt 或发布许可。
 */
bool SafetyStableResultCandidate_IsValid(
    const SafetyConfigSnapshot *config_snapshot,
    const SafetyStableResultCandidateState *state);

/*
 * 函数用途：复核稳定候选状态保存的 owner 摘要是否匹配指定 owner 当前状态。
 * 调用场景：主机候选发布组合在使用 stable witness 前检查 current-owner 同源关系。
 * 关键约束：只复用既有配置、状态合法性和 owner CRC 逻辑，不推进算法、不修改对象，
 *           返回 true 也不构成 transition provenance、authority 或发布许可。
 */
bool SafetyStableResultCandidate_OwnerStateMatches(
    const SafetyConfigSnapshot *config_snapshot,
    const SafetyStableResultCandidateState *stable_state,
    const SafetyFixedFrequencyState *owner_state);

/*
 * 函数用途：复核一份稳定候选状态是否绑定指定的同次结果内容。
 * 调用场景：主机验证成对保存、复制或交叉混配的状态和内容对象。
 * 关键约束：只检查纯值身份、屏障和内容封印，不构成发布许可或 authority。
 */
bool SafetyStableResultCandidate_ContentMatchesState(
    const SafetyConfigSnapshot *config_snapshot,
    const SafetyStableResultCandidateState *state,
    const SafetyResultContent *content);

/*
 * 函数用途：消费唯一运行态 owner 已给出的转换，并绑定下一状态摘要和可选内容。
 * 调用场景：主机候选验证在完整输入、冻结绑定和同次已观测转换就绪后调用。
 * 关键约束：本函数不调用方式 5 Step 或 Tick，也不推进 owner；它通过方式 5
 *           公共规范校验入口复用同一内部计算实现，逐字段拒绝非规范转换。
 *           输出必须与四个输入对象完全分离；重叠时在首次内容访问前返回且全部对象保持。
 *           对象独立后的任一失败仍将非空输出整体清零。
 *           observed_transition 必须由唯一 owner 在生成 transition 的同一调用栈内
 *           绑定完整 source_input 的内容 CRC；规范一致性和 CRC 绑定仍不证明
 *           转换来源、调用时序、一次性消费或 authority。
 *           候选成功只允许成对提交测试值；产品执行 control 仍需唯一 owner 的同栈授权。
 *           首个输入冻结 post-stop 屏障；屏障变化或其期限到期时要求重新初始化。
 */
SafetyStableResultCandidateResult
SafetyStableResultCandidate_ConsumeTransition(
    const SafetyConfigSnapshot *config_snapshot,
    const SafetyInputSnapshot *source_input,
    uint64_t now_ms,
    const SafetyStableResultCandidateState *current_binding,
    const SafetyStableResultCandidateObservedTransition *observed_transition,
    SafetyStableResultCandidateConsumption *out_consumption);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_STABLE_RESULT_CANDIDATE_H_ */
