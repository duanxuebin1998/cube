/*
 * 模块职责：把硬故障交接决策组合为候选结果门的可见性关闭后继值，并验证两阶段提交。
 * 数据边界：交接决策按值传入；结果门输入、准备值与提交输出必须使用独立存储区。
 * 集成边界：提交只形成 host-only 已采用纯值，不证明产品 gate 已原子发布或其它动作已执行。
 */
#ifndef SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_H_
#define SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_H_

#include <stdint.h>

#include "safety_result_gate_candidate.h"
#include "safety_runtime_fault_handoff_candidate.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 固定布局只用于同一构建内的主机候选纯值。 */
#define SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_ADVANCE_SIZE 296UL
#define SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_COMMIT_SIZE 160UL

/* Apply 只准备结果可见性关闭；Commit 只在 host 值模型中结清该义务。 */
#define SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_MODELED_PREPARED_OBLIGATIONS \
    SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_OBLIGATION_RESULT_VISIBILITY_CLOSE
#define SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_PENDING_OBLIGATIONS \
    SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL
#define SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_COMMITTED_OBLIGATIONS \
    SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_OBLIGATION_RESULT_VISIBILITY_CLOSE
#define SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_COMMITTED_PENDING_OBLIGATIONS \
    (SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL & \
     (~SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_OBLIGATION_RESULT_VISIBILITY_CLOSE))

/* 零值结果失败关闭；Apply 仅三种 PREPARED、Commit 仅两种 COMMITTED 结果可用。 */
typedef enum {
    SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT = 0,
    SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_DECISION_NOT_HANDOFF,
    SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
    SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TERMINAL_CLOSED,
    SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_STATE_INVALID_TERMINAL_CLOSED,
    SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_GATE_CLOSE_UNEXPECTED,
    SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_COMMITTED_TRIP_CLOSED,
    SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_COMMITTED_TERMINAL_CLOSED,
    SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_MISMATCH
} SafetyRuntimeFaultResultCloseCandidateResult;

/* 决策验证零值表示无输出；非规范输入必须显式标记为失败关闭。 */
typedef enum {
    SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_UNAVAILABLE = 0,
    SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
    SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_INVALID_FAIL_CLOSED
} SafetyRuntimeFaultResultCloseCandidateDecisionValidation;

/* 聚合输出保存待发布门状态、原始决策及仍待产品 authority 执行的义务。 */
typedef struct {
    SafetyResultGateCandidateState next_gate;
    SafetyRuntimeFaultHandoffCandidateDecision source_decision;
    uint32_t decision_validation;
    uint32_t gate_close_result;
    uint32_t modeled_prepared_obligations;
    uint32_t pending_obligations;
    uint32_t reserved_zero;
    SafetyResultGateCandidateState source_gate;
} SafetyRuntimeFaultResultCloseCandidateAdvance;

/* 提交输出只关闭结果可见性义务，其余三项产品动作继续保持待处理。 */
typedef struct {
    SafetyResultGateCandidateState next_gate;
    SafetyRuntimeFaultHandoffCandidateDecision source_decision;
    uint32_t committed_obligations;
    uint32_t pending_obligations;
    uint32_t reserved_zero;
} SafetyRuntimeFaultResultCloseCandidateCommit;

/*
 * 函数用途：验证交接决策并准备一份失败关闭的结果门后继值。
 * 调用场景：入口、owner、完成构造、结果绑定、结果端口、连续结果更新或结果失效返回非提交结果后，
 *           由独立交接边界调用。
 * 关键约束：规范 HANDOFF 和非规范决策都恰好调用一次 CloseFromTrip；本函数不发布后继值，
 *           也不实现 runtime trip、运动硬禁止、看门狗停喂或任何产品 authority。
 */
SafetyRuntimeFaultResultCloseCandidateResult
SafetyRuntimeFaultResultCloseCandidate_Apply(
    SafetyRuntimeFaultHandoffCandidateDecision decision,
    const SafetyResultGateCandidateState *current_gate,
    SafetyRuntimeFaultResultCloseCandidateAdvance *out_advance);

/*
 * 函数用途：验证准备值仍绑定当前原 gate，并形成一次 host-only 提交纯值。
 * 调用场景：调用方准备原子采用结果门后继值之前执行。
 * 关键约束：错误 gate、重复采用或准备值任一字节变化都失败关闭；本函数不修改输入，
 *           不实现产品 CAS、临界区、runtime trip、运动硬禁止或看门狗停喂。
 */
SafetyRuntimeFaultResultCloseCandidateResult
SafetyRuntimeFaultResultCloseCandidate_Commit(
    const SafetyResultGateCandidateState *current_gate,
    const SafetyRuntimeFaultResultCloseCandidateAdvance *prepared_advance,
    SafetyRuntimeFaultResultCloseCandidateCommit *out_commit);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_H_ */
