/*
 * 模块职责：定义主机候选验证使用的结果 payload seqlock 纯值模型。
 * 数据边界：对象只保存调用方提供的提交元数据和完整结果内容纯值。
 * 集成边界：本接口不属于产品 Public ABI，不实现原子访问、内存屏障、ISR 临界区或发布 authority。
 */
#ifndef SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_H_
#define SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_H_

#include <stdbool.h>
#include <stdint.h>

#include "safety_result_content_internal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 候选槽结构版本。 */
#define SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SCHEMA_VERSION 2UL
/* Schema 2 的 metadata 固定为 72 字节。 */
#define SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_METADATA_SIZE 72UL
/* Schema 2 的完整 payload 固定为 336 字节。 */
#define SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_PAYLOAD_SIZE 336UL
/* Schema 2 的槽固定为 352 字节。 */
#define SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SLOT_SIZE 352UL
/* Schema 2 的五步读取观测固定为 504 字节。 */
#define SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_OBSERVATION_SIZE 504UL
/* 最后一个可以由 reader 接受的普通偶数序号。 */
#define SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_MAX_NORMAL \
    (UINT32_MAX - 3UL)
/* 终止失效写使用的奇数序号；该阶段禁止 reader 接受 payload。 */
#define SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL_ODD \
    (UINT32_MAX - 2UL)
/* 终止偶数保留值；全 1 永不发布。 */
#define SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_SEQUENCE_TERMINAL \
    (UINT32_MAX - 1UL)
/* 最后一个普通 gate epoch；后续值由终止关闭合同保留。 */
#define SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_GATE_EPOCH_MAX_NORMAL \
    (UINT32_MAX - 2UL)

/* writer 的纯值阶段；只有 COMMITTED payload 可以被 reader 接受。 */
typedef enum {
    SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_EMPTY = 0,
    SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_WRITING = 1,
    SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_PAYLOAD_READY = 2,
    SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_COMMITTED = 3,
    SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINATING = 4,
    SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINAL_CLEAR_READY = 5,
    SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_TERMINAL = 6
} SafetyResultPayloadSeqlockCandidateState;

/* reader 使用的结果门观测状态；零值和 trip 均不可读。 */
typedef enum {
    SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_GATE_CLOSED = 0,
    SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_GATE_OPEN = 1,
    SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_GATE_TRIP_CLOSED = 2,
    SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_GATE_TERMINAL_CLOSED = 3
} SafetyResultPayloadSeqlockCandidateGateState;

/* API 结果区分终止吸收、状态、身份和时限失败。 */
typedef enum {
    SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK = 0,
    SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_INVALID_ARGUMENT = 1,
    SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_STATE_INVALID = 2,
    SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_SEQUENCE_INVALID = 3,
    SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_PAYLOAD_INVALID = 4,
    SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_CONTEXT_MISMATCH = 5,
    SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_GATE_MISMATCH = 6,
    SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_DEADLINE_INVALID = 7,
    SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINATING = 8,
    SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL = 9
} SafetyResultPayloadSeqlockCandidateResult;

/* 这些身份只作为可比较纯值，不构成正式 receipt 或 provenance。 */
typedef struct {
    uint64_t boot_incarnation_id;
    uint64_t safety_session_epoch_id;
    uint32_t time_domain_id;
    uint32_t config_generation;
    uint32_t config_crc32c;
    uint32_t reserved_zero;
} SafetyResultPayloadSeqlockCandidateContext;

/* 完整 payload 的提交元数据。 */
typedef struct {
    SafetyResultPayloadSeqlockCandidateContext context;
    uint32_t gate_epoch;
    uint32_t content_crc32c;
    uint32_t content_crc32c_inverse;
    uint32_t sensor_sample_counter;
    uint64_t assembled_at_ms;
    uint64_t committed_at_ms;
    uint64_t valid_until_ms;
} SafetyResultPayloadSeqlockCandidateMetadata;

/* writer 和 reader 共用的完整 payload；content 不再位于 seqlock 之外。 */
typedef struct {
    SafetyResultPayloadSeqlockCandidateMetadata metadata;
    SafetyResultContent content;
} SafetyResultPayloadSeqlockCandidatePayload;

/* writer 槽显式保存阶段和序号；不依赖结构填充字节封印。 */
typedef struct {
    uint32_t schema_version;
    uint32_t struct_size;
    uint32_t state;
    uint32_t sequence;
    SafetyResultPayloadSeqlockCandidatePayload payload;
} SafetyResultPayloadSeqlockCandidateSlot;

/* reader 在 payload 两侧取得的门观测。 */
typedef struct {
    uint32_t gate_state;
    uint32_t gate_epoch;
    uint32_t payload_even_sequence;
    uint32_t reserved_zero;
    SafetyResultPayloadSeqlockCandidateContext context;
    uint64_t valid_until_ms;
} SafetyResultPayloadSeqlockCandidateGateObservation;

/* 固定五步 reader 观测：gate-before、sequence-before、payload、sequence-after、gate-after。 */
typedef struct {
    SafetyResultPayloadSeqlockCandidateGateObservation gate_before;
    uint32_t sequence_before;
    uint32_t reserved_zero_before;
    SafetyResultPayloadSeqlockCandidatePayload payload_snapshot;
    uint32_t sequence_after;
    uint32_t reserved_zero_after;
    SafetyResultPayloadSeqlockCandidateGateObservation gate_after;
    SafetyResultPayloadSeqlockCandidateContext current_context;
    uint64_t now_ms;
} SafetyResultPayloadSeqlockCandidateReadObservation;

/*
 * 函数用途：初始化尚未发布 payload 的候选槽。
 * 调用场景：主机纯值模型在 boot 生命周期开始时调用一次。
 * 关键约束：本函数不能阻止调用方在产品中重复初始化；正式实现仍需 boot authority。
 */
SafetyResultPayloadSeqlockCandidateResult
SafetyResultPayloadSeqlockCandidate_Init(
    SafetyResultPayloadSeqlockCandidateSlot *out_slot);

/*
 * 函数用途：复核槽的 schema、阶段、序号和完整 payload 字段关系。
 * 调用场景：每个 writer 边沿前后及主机故障注入后调用。
 * 关键约束：true 只表示纯值自洽，不证明原子访问或并发可见性。
 */
bool SafetyResultPayloadSeqlockCandidate_IsValid(
    const SafetyResultPayloadSeqlockCandidateSlot *slot);

/*
 * 函数用途：把 EMPTY 或 COMMITTED 槽推进到奇数 WRITING 阶段。
 * 调用场景：一次 payload 写入开始前调用。
 * 关键约束：current_slot 可与 next_slot 同址；session 切换不重置序号；最后普通偶数只进入 TERMINATING。
 */
SafetyResultPayloadSeqlockCandidateResult
SafetyResultPayloadSeqlockCandidate_BeginWrite(
    const SafetyResultPayloadSeqlockCandidateSlot *current_slot,
    SafetyResultPayloadSeqlockCandidateSlot *next_slot);

/*
 * 函数用途：在奇数 WRITING 阶段复制 metadata 和 content 并进入 PAYLOAD_READY。
 * 调用场景：BeginWrite 成功后的单写者纯值步骤。
 * 关键约束：只复制内部绑定自洽的完整 payload；终止阶段不读取 payload 并保持吸收。
 */
SafetyResultPayloadSeqlockCandidateResult
SafetyResultPayloadSeqlockCandidate_WritePayload(
    const SafetyResultPayloadSeqlockCandidateSlot *current_slot,
    const SafetyResultPayloadSeqlockCandidatePayload *payload,
    SafetyResultPayloadSeqlockCandidateSlot *next_slot);

/*
 * 函数用途：把 PAYLOAD_READY 的奇数序号推进为可读普通偶数并提交。
 * 调用场景：完整 payload 写入完成后的最后一个纯值步骤。
 * 关键约束：本函数不执行 release 屏障或原子 store；正式实现必须另行证明目标平台语义。
 */
SafetyResultPayloadSeqlockCandidateResult
SafetyResultPayloadSeqlockCandidate_CommitWrite(
    const SafetyResultPayloadSeqlockCandidateSlot *current_slot,
    SafetyResultPayloadSeqlockCandidateSlot *next_slot);

/*
 * 函数用途：从完整内容和当前身份一次准备下一份已提交 payload 槽。
 * 调用场景：首次发布与 TRACK 更新完成各自门检查后共用，合并重复组装及三步写入。
 * 关键约束：只派生值副本，不打开结果门或推进 owner；失败沿用原写接口分类，
 *           终止态优先吸收。所有输入读完后才写输出，允许输出与输入槽同址。
 */
SafetyResultPayloadSeqlockCandidateResult
SafetyResultPayloadSeqlockCandidate_PrepareResult(
    const SafetyResultPayloadSeqlockCandidateSlot *current_slot,
    const SafetyResultPayloadSeqlockCandidateContext *context,
    const SafetyResultContent *content,
    uint64_t committed_at_ms,
    uint64_t valid_until_ms,
    SafetyResultPayloadSeqlockCandidateSlot *out_slot);

/*
 * 函数用途：把槽推进到终止偶数值并清除 payload。
 * 调用场景：序号耗尽、不可恢复损坏或 boot 生命周期终止时连续调用。
 * 关键约束：无终止标记时最多三步；已有标记按当前阶段规范化并继续，TERMINAL 永久吸收。
 */
SafetyResultPayloadSeqlockCandidateResult
SafetyResultPayloadSeqlockCandidate_InvalidateTerminal(
    const SafetyResultPayloadSeqlockCandidateSlot *current_slot,
    SafetyResultPayloadSeqlockCandidateSlot *next_slot);

/*
 * 函数用途：验证固定五步观测并只在全部值一致时复制完整 payload。
 * 调用场景：主机确定性交错模型模拟 terminal reader。
 * 关键约束：失败时清零输出；成功输出可以与观测内 payload_snapshot 同址；本函数不执行真实 load、屏障、CAS 或 seqlock 并发读取。
 */
SafetyResultPayloadSeqlockCandidateResult
SafetyResultPayloadSeqlockCandidate_Read(
    const SafetyResultPayloadSeqlockCandidateReadObservation *observation,
    SafetyResultPayloadSeqlockCandidatePayload *out_payload);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_H_ */
