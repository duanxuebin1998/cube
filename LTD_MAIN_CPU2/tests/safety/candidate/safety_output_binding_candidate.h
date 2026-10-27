/*
 * 模块职责：把同会话冻结配置、可读结果和绑定坐标接入唯一安全输出算法。
 * 数据边界：输入只保存调用期值副本，不新增参数仓、故障锁存或历史状态机。
 * 集成边界：仅作离线候选验证，不属于产品 Public ABI，不读硬件、不授予输出权限。
 */
#ifndef SAFETY_OUTPUT_BINDING_CANDIDATE_H_
#define SAFETY_OUTPUT_BINDING_CANDIDATE_H_

#include "safety_output_targets.h"
#include "safety_position_coordinate_candidate.h"
#include "safety_result_snapshot_candidate.h"
#include "safety_session_config_candidate.h"

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 一次调用的独占只读副本；调用方负责捕获真实来源及当前会话，禁止并发改写。
 * expected_position_unit_contract_id 必须由上层冻结为 0.1 mm 合同，不在这里猜测。
 * 历史位必须属于 history_context；新会话由上层显式使用本会话上下文及全零历史。
 */
typedef struct {
    SafetySessionConfigCandidate session;
    SafetyResolvedTimingIdentityCandidate timing_identity;
    uint32_t expected_position_unit_contract_id;
    SafetyPositionCoordinateCandidate position_contract;
    SafetyPositionCoordinateCandidateValue position_value;
    SafetyResultSnapshotCandidateReadObservation observation;
    SafetyResultGateCandidateContext history_context;
    uint32_t previous_active_mask[SAFETY_OUTPUT_TARGETS_RELAY_COUNT];
} SafetyOutputBindingCandidateInput;

typedef enum {
    SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_OK = 0,
    SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_INVALID_ARGUMENT,
    SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_SESSION_INVALID,
    SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_RESULT_UNREADABLE,
    SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_CONTEXT_MISMATCH,
    SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_POSITION_MISMATCH,
    SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_POSITION_NOT_REPRESENTABLE,
    SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_TARGETS_REJECTED,
    /* 原值已冻结，但 Q01 限值及修正/阻尼执行尚未落实，不是永久配置不兼容。 */
    SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_AO_POLICY_PENDING
} SafetyOutputBindingCandidateCode;

/*
 * source_detail 保留 reader 或坐标窄化原始码；其它路径为零。
 * target_status 仅在 OK 或 TARGETS_REJECTED 时解释，保留通道及底层原因。
 */
typedef struct {
    SafetyOutputBindingCandidateCode code;
    uint32_t source_detail;
    SafetyOutputTargetsStatus target_status;
} SafetyOutputBindingCandidateStatus;

/*
 * 函数用途：完整验收本轮过程结果后，生成同一界位对应的 AO 和四路继电器目标。
 * 调用场景：host-only 方式 5 流水线；不驱动端口、不复位故障、不推进测量算法。
 * 关键约束：输入输出重叠时在读取或清零前拒绝且不改写；其它失败清空独立输出。
 * 状态边界：只处理过程值；失败不当成 0 mA 命令，上层仍须独立裁决故障/未就绪目标。
 * AO 边界：启用且修正或阻尼非零时明确返回 AO_POLICY_PENDING，禁止默默忽略原值；
 *          关闭只跳过 AO 专属功能，零值纯算法成功仍不授予产品准入。
 * 时间边界：接受仅针对 observation.now_ms；真正下发前仍须重验资格和新鲜性。
 */
SafetyOutputBindingCandidateStatus SafetyOutputBindingCandidate_BuildProcess(
    const SafetyOutputBindingCandidateInput *input,
    SafetyOutputTargets *out_targets);

#ifdef __cplusplus
}
#endif

#endif
