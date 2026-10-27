/*
 * 模块职责：定义主机候选验证使用的完整安全结果快照读取组合器。
 * 数据边界：快照只组合既有 payload 元数据和完整结果内容，不重定义结果字段。
 * 集成边界：本接口不属于产品 Public ABI，不执行原子读、内存屏障、CAS 或发布动作。
 */
#ifndef SAFETY_RESULT_SNAPSHOT_CANDIDATE_H_
#define SAFETY_RESULT_SNAPSHOT_CANDIDATE_H_

#include <stdint.h>

#include "safety_result_gate_candidate.h"
#include "safety_result_payload_seqlock_candidate.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 完整快照固定包含 72 字节 payload 元数据和 264 字节结果内容。 */
#define SAFETY_RESULT_SNAPSHOT_CANDIDATE_PAYLOAD_SIZE 336UL
/* 固定观测按 reader 读取顺序保存全部值。 */
#define SAFETY_RESULT_SNAPSHOT_CANDIDATE_OBSERVATION_SIZE 648UL

/* 读取结果区分两个既有 reader、完整 payload/门绑定和终止关闭。 */
typedef enum {
    SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_OK = 0,
    SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_INVALID_ARGUMENT = 1,
    SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_SEQLOCK_REJECTED = 2,
    SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_GATE_REJECTED = 3,
    SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_CONTENT_MISMATCH = 4,
    SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_TERMINAL = 5
} SafetyResultSnapshotCandidateResult;

/* 快照直接复用 seqlock 已保护的唯一完整 payload 类型。 */
typedef SafetyResultPayloadSeqlockCandidatePayload
    SafetyResultSnapshotCandidatePayload;

/*
 * 固定读取顺序的完整观测；reserved 字段防止主机 ABI 填充被误当成有效输入。
 * 本对象只承载调用方已取得的值，不代表这些值来自原子 load 或可信 authority。
 */
typedef struct {
    SafetyResultGateCandidateState gate_before;
    uint32_t sequence_before;
    uint32_t reserved_zero_before;
    SafetyResultSnapshotCandidatePayload payload_snapshot;
    SafetyResultGateCandidateContext current_context;
    uint64_t now_ms;
    uint32_t sequence_after;
    uint32_t reserved_zero_after;
    SafetyResultGateCandidateState gate_after;
} SafetyResultSnapshotCandidateReadObservation;

/*
 * 函数用途：组合现有 gate reader 与 payload seqlock reader，返回一份完整结果快照。
 * 调用场景：主机纯值模型验证未来 SafetyInterface_GetSnapshot 的读取合同。
 * 关键约束：不在栈上复制整份观测；两个既有 reader 均接受且跨模型绑定一致后才用重叠安全复制一次发布输出。
 */
SafetyResultSnapshotCandidateResult SafetyResultSnapshotCandidate_Read(
    const SafetyResultSnapshotCandidateReadObservation *observation,
    SafetyResultSnapshotCandidatePayload *out_snapshot);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_RESULT_SNAPSHOT_CANDIDATE_H_ */
