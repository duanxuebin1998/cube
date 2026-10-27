/*
 * 模块职责：定义 host-only 安全结果发布的两阶段纯值协调边界。
 * 数据边界：准备值封印 ResultPort、payload seqlock 和结果门的同次派生结果。
 * 集成边界：本候选不属于产品 ABI，不实现原子提交、内存屏障、端口权限或产品准入。
 */
#ifndef SAFETY_RESULT_PUBLISH_CANDIDATE_H_
#define SAFETY_RESULT_PUBLISH_CANDIDATE_H_

#include <stdint.h>

#include "safety_result_gate_candidate.h"
#include "safety_result_payload_seqlock_candidate.h"
#include "safety_runtime_result_port_candidate.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 固定布局只服务同一构建内的 host-only 两阶段验证。 */
#define SAFETY_RESULT_PUBLISH_CANDIDATE_PREPARED_SCHEMA_VERSION 2UL
#define SAFETY_RESULT_PUBLISH_CANDIDATE_PREPARED_SIZE 744UL

/*
 * 准备值保存所有可失败纯值步骤的规范结果。
 * CRC32C 只检测随机损坏，不构成正式 receipt、authority 或发布许可。
 */
typedef struct {
    uint32_t schema_version;
    uint32_t struct_size;
    uint32_t prepared_crc32c;
    uint32_t prepared_crc32c_inverse;
    uint64_t expected_runtime_generation;
    uint64_t committed_at_ms;
    uint32_t expected_position_unit_contract_id;
    uint32_t expected_gate_epoch;
    uint32_t actual_payload_even_sequence;
    uint32_t reserved_zero;
    SafetyRuntimeResultPortCandidatePreparedPublish port_prepared;
    SafetyResultGateCandidateState open_gate;
    SafetyResultGateCandidateState fault_gate;
    SafetyResultPayloadSeqlockCandidateSlot committed_payload_slot;
} SafetyResultPublishCandidatePrepared;

/*
 * 提交输出始终成组返回 owner、能力、结果门和 payload 槽的下一值。
 * COMMITTED_FAULT_LOCKED 保留原 payload 槽，并只发布故障关闭门。
 */
typedef struct {
    SafetyRuntimeResultPortCandidateAdvance port_advance;
    SafetyResultGateCandidateState next_gate;
    SafetyResultPayloadSeqlockCandidateSlot next_payload_slot;
} SafetyResultPublishCandidateAdvance;

/* 只有前两个结果表示 ResultPort 已经提交并退休一次性能力。 */
typedef enum {
    SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_OK = 0,
    SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED = 1,
    SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_INVALID_ARGUMENT = 2,
    SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_CONTEXT_MISMATCH = 3,
    SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_CONFIG_INVALID = 4,
    SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_STABLE_INVALID = 5,
    SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_STABLE_OWNER_MISMATCH = 6,
    SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_STABLE_CONTENT_MISMATCH = 7,
    SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_DEADLINE_MISMATCH = 8,
    SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_GATE_INVALID = 9,
    SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_GATE_STATE_INVALID = 10,
    SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_EPOCH_MISMATCH = 11,
    SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_PAYLOAD_SLOT_INVALID = 12,
    SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_PAYLOAD_SEQUENCE_MISMATCH = 13,
    SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_PORT_PREPARE_REJECTED = 14,
    SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_PAYLOAD_PREPARE_REJECTED = 15,
    SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_GATE_PREPARE_REJECTED = 16,
    SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_FAULT_GATE_PREPARE_REJECTED = 17,
    SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_PREPARED_INVALID = 18,
    SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_PREPARED_MISMATCH = 19,
    SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_PORT_COMMIT_REJECTED = 20
} SafetyResultPublishCandidateResult;

/*
 * 函数用途：完成结果端口、payload seqlock、OPEN 门和故障关闭门的全部纯准备步骤。
 * 调用场景：host-only 发布协调器取得稳定内容和单次完成时刻后、任何提交前调用。
 * 关键约束：十一个外部对象全部两两独立；重叠先拒绝并保持全部对象，
 *           其它失败清零独立输出；E、D 和 S 只从 gate、stable 和 CommitWrite 派生，
 *           不推进 owner、不退休能力，也不改写当前 gate 或 payload 槽。
 */
SafetyResultPublishCandidateResult SafetyResultPublishCandidate_Prepare(
    const SafetyRuntimeOwnerCandidateContext *expected_owner_context,
    uint64_t expected_runtime_generation,
    const SafetyRuntimeOwnerCandidateState *current_owner,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    uint32_t expected_position_unit_contract_id,
    const SafetyConfigSnapshot *config_snapshot,
    const SafetyStableResultCandidateState *stable_state,
    const SafetyRuntimeResultBindingCandidate *binding,
    const SafetyRuntimeResultPortCandidateCapability *capability,
    const SafetyResultGateCandidateState *current_gate,
    const SafetyResultPayloadSeqlockCandidateSlot *current_payload_slot,
    uint64_t committed_at_ms,
    SafetyResultPublishCandidatePrepared *out_prepared);

/*
 * 函数用途：重验当前输入和准备值后，在唯一最终提交点推进 ResultPort。
 * 调用场景：Prepare 成功且调用方仍持有同一组 canonical 当前值时立即调用。
 * 关键约束：十二个外部对象全部两两独立；重叠先拒绝并保持全部对象，
 *           其它未提交失败清零独立输出；最终端口调用之后只执行确定性值复制。
 *           OK 发布 OPEN 门和新槽；COMMITTED_FAULT_LOCKED 发布 TRIP/TERMINAL 门并保留旧槽。
 */
SafetyResultPublishCandidateResult SafetyResultPublishCandidate_Commit(
    const SafetyRuntimeOwnerCandidateContext *expected_owner_context,
    uint64_t expected_runtime_generation,
    const SafetyRuntimeOwnerCandidateState *current_owner,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    uint32_t expected_position_unit_contract_id,
    const SafetyConfigSnapshot *config_snapshot,
    const SafetyStableResultCandidateState *stable_state,
    const SafetyRuntimeResultBindingCandidate *binding,
    const SafetyRuntimeResultPortCandidateCapability *capability,
    const SafetyResultGateCandidateState *current_gate,
    const SafetyResultPayloadSeqlockCandidateSlot *current_payload_slot,
    uint64_t committed_at_ms,
    const SafetyResultPublishCandidatePrepared *prepared,
    SafetyResultPublishCandidateAdvance *out_advance);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_RESULT_PUBLISH_CANDIDATE_H_ */
