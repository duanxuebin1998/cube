/*
 * 模块职责：定义主机候选验证使用的安全结果可见性纯状态机。
 * 数据边界：状态只保存调用方提供的上下文、输入身份、内容封印、序号和期限纯值。
 * 集成边界：本接口不属于产品 Public ABI，不实现原子 CAS、正式 receipt、permit 或发布 authority。
 */
#ifndef SAFETY_RESULT_GATE_CANDIDATE_H_
#define SAFETY_RESULT_GATE_CANDIDATE_H_

#include <stdbool.h>
#include <stdint.h>

#include "safety_config_snapshot.h"
#include "safety_result_content_internal.h"
#include "safety_stable_result_candidate.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 候选结果门状态结构版本。 */
#define SAFETY_RESULT_GATE_CANDIDATE_SCHEMA_VERSION 2UL
/* Schema 2 固定为 128 字节，结构布局变化必须同步升级 schema。 */
#define SAFETY_RESULT_GATE_CANDIDATE_STATE_SIZE 128UL
/* 普通 gate epoch 的最后可用值；其后只允许进入终止关闭值。 */
#define SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_MAX_NORMAL \
    SAFETY_RESULT_CLOSED_GATE_EPOCH_MAX_NORMAL
/* gate epoch 的终止关闭保留值；全 1 永不发布。 */
#define SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_TERMINAL \
    (UINT32_MAX - 1UL)
/* 普通 payload 偶数序号的最后可用值。 */
#define SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_MAX_NORMAL \
    (UINT32_MAX - 3UL)
/* payload sequence 的终止偶数保留值；全 1 永不发布。 */
#define SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_TERMINAL_EVEN \
    (UINT32_MAX - 1UL)

/* 零值是未建立上下文的关闭态；状态转换 API 均不可重开 TRIP 或 TERMINAL。 */
typedef enum {
    SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_ZERO_CLOSED = 0,
    SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_CONTEXT_CLOSED = 1,
    SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TRIP_CLOSED = 2,
    SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_INPUT_PENDING = 3,
    SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_UPDATING = 4,
    SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN = 5,
    SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TERMINAL_CLOSED = 6
} SafetyResultGateCandidateGateState;

/* 变更结果同时说明拒绝原因；拒绝后的 next state 按合同失败关闭。 */
typedef enum {
    SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK = 0,
    SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT,
    SAFETY_RESULT_GATE_CANDIDATE_RESULT_STATE_INVALID,
    SAFETY_RESULT_GATE_CANDIDATE_RESULT_CONTEXT_INVALID,
    SAFETY_RESULT_GATE_CANDIDATE_RESULT_CONTEXT_MISMATCH,
    SAFETY_RESULT_GATE_CANDIDATE_RESULT_EPOCH_MISMATCH,
    SAFETY_RESULT_GATE_CANDIDATE_RESULT_CONFIG_INVALID,
    SAFETY_RESULT_GATE_CANDIDATE_RESULT_STABLE_CONTENT_MISMATCH,
    SAFETY_RESULT_GATE_CANDIDATE_RESULT_INPUT_IDENTITY_INVALID,
    SAFETY_RESULT_GATE_CANDIDATE_RESULT_INPUT_IDENTITY_MISMATCH,
    SAFETY_RESULT_GATE_CANDIDATE_RESULT_SEQUENCE_INVALID,
    SAFETY_RESULT_GATE_CANDIDATE_RESULT_DEADLINE_INVALID,
    SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRANSITION_INVALID,
    SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
    SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED
} SafetyResultGateCandidateResult;

/* 调用方冻结的结果门上下文；这些字段只作为纯值，不构成正式 authority。 */
typedef struct {
    uint64_t boot_incarnation_id;
    uint64_t safety_session_epoch_id;
    uint32_t time_domain_id;
    uint32_t config_generation;
    uint32_t config_crc32c;
} SafetyResultGateCandidateContext;

/* OPEN 后新输入的待处理身份；完整输入 CRC 对和样本号必须与后续内容精确匹配。 */
typedef struct {
    SafetyResultGateCandidateContext context;
    uint32_t source_input_content_crc32c;
    uint32_t source_input_content_crc32c_inverse;
    uint32_t sensor_sample_counter;
} SafetyResultGateCandidateInputIdentity;

/*
 * 候选状态显式保存可见内容、待处理输入和待提交内容，不依赖结构填充字节封印。
 * state_crc32c 只用于随机损坏检测；反码不是第二份独立摘要。
 */
typedef struct {
    uint32_t schema_version;
    uint32_t struct_size;
    uint32_t state_crc32c;
    uint32_t state_crc32c_inverse;
    uint32_t gate_state;
    uint32_t gate_epoch;
    uint64_t boot_incarnation_id;
    uint64_t safety_session_epoch_id;
    uint32_t time_domain_id;
    uint32_t config_generation;
    uint32_t config_crc32c;
    uint32_t last_sample_counter;
    uint32_t last_payload_even_sequence;
    uint32_t active_content_crc32c;
    uint32_t active_content_crc32c_inverse;
    uint32_t reserved_zero;
    uint64_t active_read_deadline_ms;
    uint64_t active_committed_at_ms;
    uint32_t pending_source_input_content_crc32c;
    uint32_t pending_source_input_content_crc32c_inverse;
    uint32_t pending_sensor_sample_counter;
    uint32_t prepared_content_crc32c;
    uint32_t prepared_content_crc32c_inverse;
    uint32_t prepared_sensor_sample_counter;
    uint64_t prepared_read_deadline_ms;
    uint64_t prepared_at_ms;
} SafetyResultGateCandidateState;

/*
 * 函数用途：初始化静态零值关闭态。
 * 调用场景：主机候选验证仅在本次 boot 建立对象时调用一次。
 * 关键约束：零态可复核但 epoch 0 永远不能直接打开；本候选不能阻止调用方再次 Init 或替换对象，
 *           正式产品必须由 boot 生命周期 authority 禁止借重新初始化规避 TRIP/TERMINAL。
 */
SafetyResultGateCandidateResult SafetyResultGateCandidate_Init(
    SafetyResultGateCandidateState *out_state);

/*
 * 函数用途：复核零态或 schema 2 候选状态的字段关系和 CRC32C 封印。
 * 调用场景：每个状态边沿前后以及主机故障注入后调用。
 * 关键约束：返回 true 只表示纯值自洽，不证明原子发布、权限或正式时域来源。
 */
bool SafetyResultGateCandidate_IsValid(
    const SafetyResultGateCandidateState *state);

/*
 * 函数用途：为可信上下文关闭结果门，并在需要时推进 gate epoch。
 * 调用场景：进入、停止、退出或同一上下文重复关闭时调用。
 * 关键约束：current_state 可与 next_state 相同；始终保留 payload sequence；同上下文把已接纳或
 *           已进入 pending/prepared 的样本号折入历史下界，新上下文清零样本号。
 *           同上下文已关闭时幂等；TRIP/TERMINAL 不可由本接口解除。
 */
SafetyResultGateCandidateResult SafetyResultGateCandidate_CloseForContext(
    const SafetyResultGateCandidateState *current_state,
    const SafetyResultGateCandidateContext *context,
    SafetyResultGateCandidateState *next_state);

/*
 * 函数用途：无条件撤销可见性并进入不可重开的 trip 关闭态。
 * 调用场景：主机模型注入异步 trip、未知上下文故障或中间态失败时调用。
 * 关键约束：current_state 可与 next_state 相同；损坏状态和计数耗尽进入 TERMINAL。
 */
SafetyResultGateCandidateResult SafetyResultGateCandidate_CloseFromTrip(
    const SafetyResultGateCandidateState *current_state,
    SafetyResultGateCandidateState *next_state);

/*
 * 函数用途：从可信 CONTEXT_CLOSED 首次绑定稳定内容并打开结果门。
 * 调用场景：第 N 个稳定样本完成 payload 偶数提交后调用。
 * 关键约束：current_state 可与 next_state 相同；期望值、稳定状态与内容携带的关闭门代次必须与当前门精确配对。
 *           payload sequence 必须为严格递增的普通偶数值；assembled_at_ms <= commit_now_ms < read_deadline_ms。
 */
SafetyResultGateCandidateResult SafetyResultGateCandidate_CompareAndOpen(
    const SafetyResultGateCandidateState *current_state,
    const SafetyResultGateCandidateContext *current_context,
    uint32_t expected_closed_epoch,
    const SafetyConfigSnapshot *config_snapshot,
    const SafetyStableResultCandidateState *stable_state,
    const SafetyResultContent *content,
    uint32_t payload_even_sequence,
    uint64_t commit_now_ms,
    uint64_t read_deadline_ms,
    SafetyResultGateCandidateState *next_state);

/*
 * 函数用途：在发布新输入身份时先把 OPEN 变为 reader 不可接受的 INPUT_PENDING。
 * 调用场景：TRACK 中每个通过协议检查的新运行帧到达时调用。
 * 关键约束：current_state 可与 next_state 相同；输入上下文必须相同且样本号严格前进；
 *           CRC 对绑定完整输入纯值，但不证明来源、authority 或无 TOCTOU。
 */
SafetyResultGateCandidateResult SafetyResultGateCandidate_AnnounceInputPending(
    const SafetyResultGateCandidateState *current_state,
    const SafetyResultGateCandidateInputIdentity *input_identity,
    SafetyResultGateCandidateState *next_state);

/*
 * 函数用途：把同一 pending 输入的稳定内容准备为不可读的 UPDATING 状态。
 * 调用场景：TRACK 样本达到稳定条件、S0 尚未提交新 payload 时调用。
 * 关键约束：current_state 可与 next_state 相同；pending 完整输入 CRC、稳定状态和内容必须逐值配对。
 *           max(assembled_at_ms, active_committed_at_ms) <= prepare_now_ms < read_deadline_ms，
 *           且不得延长稳定链期限。
 */
SafetyResultGateCandidateResult
SafetyResultGateCandidate_BeginPendingPayloadUpdate(
    const SafetyResultGateCandidateState *current_state,
    const SafetyConfigSnapshot *config_snapshot,
    const SafetyStableResultCandidateState *stable_state,
    const SafetyResultContent *content,
    uint64_t prepare_now_ms,
    uint64_t read_deadline_ms,
    SafetyResultGateCandidateState *next_state);

/*
 * 函数用途：在新 payload 偶数提交完成后，把 UPDATING 同 epoch 重新发布为 OPEN。
 * 调用场景：TRACK 的一次性候选更新完成时调用。
 * 关键约束：current_state 可与 next_state 相同；序号必须严格递增且
 *           prepared_at_ms <= commit_now_ms < prepared_read_deadline_ms。
 */
SafetyResultGateCandidateResult
SafetyResultGateCandidate_CommitOpenPayloadUpdate(
    const SafetyResultGateCandidateState *current_state,
    uint32_t payload_even_sequence,
    uint64_t commit_now_ms,
    SafetyResultGateCandidateState *next_state);

/*
 * 函数用途：按 gate/sequence 双读值、当前上下文、内容封印和半开期限判断结果是否可读。
 * 调用场景：主机模型模拟 reader 在 payload seqlock 两侧读取 gate 时调用。
 * 关键约束：两份 gate 必须逐字节相同且均有效，两个 sequence 必须相同并等于 gate 保存的普通偶数值；
 *           assembled_at_ms <= active_committed_at_ms <= now_ms < active_read_deadline_ms。
 *           本函数不执行原子读、CAS 或内存屏障，不把 true 解释为产品发布许可。
 */
bool SafetyResultGateCandidate_IsReadable(
    const SafetyResultGateCandidateState *gate_before,
    uint32_t payload_sequence_before,
    const SafetyResultContent *content,
    uint32_t payload_sequence_after,
    const SafetyResultGateCandidateState *gate_after,
    const SafetyResultGateCandidateContext *current_context,
    uint64_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_RESULT_GATE_CANDIDATE_H_ */
