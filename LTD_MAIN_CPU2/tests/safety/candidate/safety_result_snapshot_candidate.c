/*
 * 模块职责：组合结果 gate 和 payload seqlock 的既有 reader，形成完整快照纯值合同。
 * 数据边界：只操作调用方提供的观测副本，不访问产品运行态、普通测量全局或硬件寄存器。
 * 权限边界：本模块不实现原子读、内存屏障、CAS、正式 receipt 或读取 authority。
 */
#include "safety_result_snapshot_candidate.h"

#include <stddef.h>
#include <string.h>

_Static_assert(sizeof(SafetyResultSnapshotCandidatePayload) ==
                   SAFETY_RESULT_SNAPSHOT_CANDIDATE_PAYLOAD_SIZE,
               "result snapshot payload layout changed");
_Static_assert(sizeof(SafetyResultSnapshotCandidateReadObservation) ==
                   SAFETY_RESULT_SNAPSHOT_CANDIDATE_OBSERVATION_SIZE,
               "result snapshot observation layout changed");
_Static_assert(offsetof(SafetyResultSnapshotCandidateReadObservation,
                        payload_snapshot) == 136UL,
               "result snapshot payload offset changed");
_Static_assert(offsetof(SafetyResultSnapshotCandidateReadObservation,
                        current_context) == 472UL,
               "result snapshot current-context offset changed");
_Static_assert(offsetof(SafetyResultSnapshotCandidateReadObservation,
                        now_ms) == 504UL,
               "result snapshot now offset changed");
_Static_assert(offsetof(SafetyResultSnapshotCandidateReadObservation,
                        gate_after) == 520UL,
               "result snapshot gate-after offset changed");

/*
 * 函数用途：把完整结果门状态映射为 seqlock reader 使用的门状态。
 * 调用场景：构造既有五步 seqlock 观测时调用。
 * 关键约束：只有 OPEN、TRIP 和 TERMINAL 保留分类，其余状态统一保持关闭。
 */
static uint32_t SafetyResultSnapshotCandidate_MapGateState(
    uint32_t gate_state)
{
    uint32_t mapped_state =
        (uint32_t)SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_GATE_CLOSED;

    if (gate_state ==
        (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN) {
        mapped_state =
            (uint32_t)SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_GATE_OPEN;
    } else if (gate_state ==
               (uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TRIP_CLOSED) {
        mapped_state =
            (uint32_t)
                SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_GATE_TRIP_CLOSED;
    } else if (gate_state ==
               (uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TERMINAL_CLOSED) {
        mapped_state =
            (uint32_t)
                SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_GATE_TERMINAL_CLOSED;
    } else {
        /* 保持关闭，交给两个既有 reader 失败关闭。 */
    }
    return mapped_state;
}

/*
 * 函数用途：从完整结果门状态派生 seqlock reader 的门观测。
 * 调用场景：分别转换 gate-before 和 gate-after 局部副本。
 * 关键约束：逐字段复制，不把结构填充或 gate CRC 当成 seqlock payload。
 */
static void SafetyResultSnapshotCandidate_BuildSeqlockGate(
    const SafetyResultGateCandidateState *source,
    SafetyResultPayloadSeqlockCandidateGateObservation *destination)
{
    (void)memset(destination, 0, sizeof(*destination));
    destination->gate_state =
        SafetyResultSnapshotCandidate_MapGateState(source->gate_state);
    destination->gate_epoch = source->gate_epoch;
    destination->payload_even_sequence =
        source->last_payload_even_sequence;
    destination->reserved_zero = source->reserved_zero;
    destination->context.boot_incarnation_id =
        source->boot_incarnation_id;
    destination->context.safety_session_epoch_id =
        source->safety_session_epoch_id;
    destination->context.time_domain_id = source->time_domain_id;
    destination->context.config_generation = source->config_generation;
    destination->context.config_crc32c = source->config_crc32c;
    destination->context.reserved_zero = 0U;
    destination->valid_until_ms = source->active_read_deadline_ms;
}

/*
 * 函数用途：从结果门当前上下文派生 seqlock reader 当前上下文。
 * 调用场景：构造一次完整五步 seqlock 观测时调用。
 * 关键约束：新增的 reserved 字段固定为零，不产生新的身份值。
 */
static void SafetyResultSnapshotCandidate_BuildSeqlockContext(
    const SafetyResultGateCandidateContext *source,
    SafetyResultPayloadSeqlockCandidateContext *destination)
{
    destination->boot_incarnation_id = source->boot_incarnation_id;
    destination->safety_session_epoch_id =
        source->safety_session_epoch_id;
    destination->time_domain_id = source->time_domain_id;
    destination->config_generation = source->config_generation;
    destination->config_crc32c = source->config_crc32c;
    destination->reserved_zero = 0U;
}

/*
 * 函数用途：复核 seqlock 提交时刻与结果门提交时刻的跨模型绑定。
 * 调用场景：两个既有 reader 均接受后、发布完整快照前调用。
 * 关键约束：payload 内部绑定由 seqlock reader 唯一复核；相等时刻不构成发布 authority。
 */
static bool SafetyResultSnapshotCandidate_MetadataMatchesGate(
    const SafetyResultPayloadSeqlockCandidateMetadata *metadata,
    const SafetyResultGateCandidateState *gate)
{
    return metadata->committed_at_ms == gate->active_committed_at_ms;
}

/*
 * 函数用途：清除完整快照输出并返回指定失败结果。
 * 调用场景：组合 reader 完成当前路径所需的全部输入读取后统一失败关闭。
 * 关键约束：调用前不得再读取可能与输出同址的原始 payload_snapshot。
 */
static SafetyResultSnapshotCandidateResult
SafetyResultSnapshotCandidate_ClearOutputAndReturn(
    SafetyResultSnapshotCandidatePayload *out_snapshot,
    SafetyResultSnapshotCandidateResult result)
{
    (void)memset(out_snapshot, 0, sizeof(*out_snapshot));
    return result;
}

/*
 * 函数用途：组合两个既有 reader 并返回完整结果快照。
 * 调用场景：主机纯值模型验证未来产品读取顺序和失败关闭边界。
 * 关键约束：完整校验后才清零失败输出或重叠安全发布成功值，允许输出与 payload_snapshot 成员同址。
 */
SafetyResultSnapshotCandidateResult SafetyResultSnapshotCandidate_Read(
    const SafetyResultSnapshotCandidateReadObservation *observation,
    SafetyResultSnapshotCandidatePayload *out_snapshot)
{
    SafetyResultPayloadSeqlockCandidateReadObservation seqlock_observation;
    SafetyResultPayloadSeqlockCandidateResult seqlock_result;

    if (out_snapshot == NULL) {
        return SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (observation == NULL) {
        return SafetyResultSnapshotCandidate_ClearOutputAndReturn(
            out_snapshot,
            SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_INVALID_ARGUMENT);
    }

    (void)memset(&seqlock_observation, 0, sizeof(seqlock_observation));
    SafetyResultSnapshotCandidate_BuildSeqlockGate(
        &observation->gate_before,
        &seqlock_observation.gate_before);
    seqlock_observation.sequence_before = observation->sequence_before;
    seqlock_observation.reserved_zero_before =
        observation->reserved_zero_before;
    seqlock_observation.payload_snapshot =
        observation->payload_snapshot;
    SafetyResultSnapshotCandidate_BuildSeqlockContext(
        &observation->current_context,
        &seqlock_observation.current_context);
    seqlock_observation.now_ms = observation->now_ms;
    seqlock_observation.sequence_after = observation->sequence_after;
    seqlock_observation.reserved_zero_after =
        observation->reserved_zero_after;
    SafetyResultSnapshotCandidate_BuildSeqlockGate(
        &observation->gate_after,
        &seqlock_observation.gate_after);

    seqlock_result = SafetyResultPayloadSeqlockCandidate_Read(
        &seqlock_observation,
        &seqlock_observation.payload_snapshot);
    if (seqlock_result ==
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_TERMINAL) {
        return SafetyResultSnapshotCandidate_ClearOutputAndReturn(
            out_snapshot,
            SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_TERMINAL);
    }
    if (seqlock_result ==
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_PAYLOAD_INVALID) {
        return SafetyResultSnapshotCandidate_ClearOutputAndReturn(
            out_snapshot,
            SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_CONTENT_MISMATCH);
    }
    if (seqlock_result !=
        SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK) {
        return SafetyResultSnapshotCandidate_ClearOutputAndReturn(
            out_snapshot,
            SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_SEQLOCK_REJECTED);
    }
    if (!SafetyResultGateCandidate_IsReadable(
            &observation->gate_before,
            observation->sequence_before,
            &seqlock_observation.payload_snapshot.content,
            observation->sequence_after,
            &observation->gate_after,
            &observation->current_context,
            observation->now_ms)) {
        return SafetyResultSnapshotCandidate_ClearOutputAndReturn(
            out_snapshot,
            SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_GATE_REJECTED);
    }
    if (!SafetyResultSnapshotCandidate_MetadataMatchesGate(
            &seqlock_observation.payload_snapshot.metadata,
            &observation->gate_before)) {
        return SafetyResultSnapshotCandidate_ClearOutputAndReturn(
            out_snapshot,
            SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_CONTENT_MISMATCH);
    }

    (void)memmove(
        out_snapshot,
        &seqlock_observation.payload_snapshot,
        sizeof(*out_snapshot));
    return SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_OK;
}
