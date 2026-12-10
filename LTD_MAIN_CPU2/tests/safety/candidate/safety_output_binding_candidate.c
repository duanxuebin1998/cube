/*
 * 模块职责：复用既有会话、结果读取、位置绑定和输出算法，拒绝跨会话拼接。
 * 实现边界：无内部状态、普通域依赖或硬件动作；计算成功不是物理输出许可。
 */
#include "safety_output_binding_candidate.h"
#include "../../../Services/Safety/Internal/Core/safety_value_helpers_internal.h"
#include "safety_position_input_binding_candidate.h"

#include <limits.h>
#include <stdbool.h>
#include <stddef.h>
#include <string.h>

_Static_assert(CHAR_BIT == 8, "output binding requires eight-bit bytes");
_Static_assert(sizeof(SafetyOutputBindingCandidateInput) == 1296UL,
               "output binding input layout changed");
_Static_assert(sizeof(SafetyOutputBindingCandidateStatus) == 20UL,
               "output binding status layout changed");
_Static_assert(SAFETY_OUTPUT_CONFIG_CANDIDATE_RELAY_COUNT ==
                   SAFETY_OUTPUT_TARGETS_RELAY_COUNT,
               "output binding relay count mismatch");

/*
 * 函数用途：仅比较固定上界内的字符地址，拒绝两个值对象的任意重叠。
 * 调用场景：两个指针非空、尚未读写内容时；不比较无关指针大小或读取对象字节。
 */
static bool SafetyOutputBindingCandidate_Overlap(
    const SafetyOutputBindingCandidateInput *input,
    const SafetyOutputTargets *output)
{
    return SafetyValue_ObjectsOverlap((const unsigned char *)input, sizeof(*input),
        (const unsigned char *)output, sizeof(*output));
}

/*
 * 函数用途：绑定结果、冻结会话及四路历史，避免旧报警位进入新会话。
 * 调用场景：会话校验与既有完整 reader 均通过后；不把这些值比较解释为来源认证。
 */
static bool SafetyOutputBindingCandidate_ContextMatches(
    const SafetyOutputBindingCandidateInput *input,
    const SafetyResultSnapshotCandidatePayload *payload)
{
    const SafetyResultPayloadSeqlockCandidateContext *current = &payload->metadata.context;
    const SafetyResultGateCandidateContext *history = &input->history_context;

    return (current->config_generation == input->session.safety_config_generation) &&
           (current->config_crc32c == input->session.config_snapshot.config_crc32c) &&
           (history->boot_incarnation_id == current->boot_incarnation_id) &&
           (history->safety_session_epoch_id == current->safety_session_epoch_id) &&
           (history->time_domain_id == current->time_domain_id) &&
           (history->config_generation == current->config_generation) &&
           (history->config_crc32c == current->config_crc32c);
}

/*
 * 函数用途：按固定顺序复用各层校验，最终只调用一次统一输出目标算法。
 * 调用场景：离线完整流水线在成功发布后的读取点；不推进 Step/Tick 或产生端口完成事件。
 * 失败约束：保留失败层和底层码，不能沿用上轮输出，也不把清零哨兵下发给硬件。
 */
SafetyOutputBindingCandidateStatus SafetyOutputBindingCandidate_BuildProcess(
    const SafetyOutputBindingCandidateInput *input,
    SafetyOutputTargets *out_targets)
{
    SafetyOutputBindingCandidateStatus status = {
        SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_INVALID_ARGUMENT, 0U,
        {SAFETY_OUTPUT_TARGETS_RESULT_INVALID_ARGUMENT, 0U, 0U}
    };

    if ((out_targets != NULL) &&
        ((input == NULL) || !SafetyOutputBindingCandidate_Overlap(input, out_targets))) {
        (void)memset(out_targets, 0, sizeof(*out_targets));
        if (input != NULL) {
            SafetyResultSnapshotCandidatePayload payload = {0};
            SafetyOutputTargetsInput targets_input = {0};
            SafetyOutputTargets targets = {0};
            size_t channel;

            status.code = SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_SESSION_INVALID;
            if (SafetySessionConfigCandidate_IsValidForIdentity(
                    &input->session, &input->timing_identity)) {
                status.code = SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_OK;
            }
            if (status.code == SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_OK) {
                const SafetyResultSnapshotCandidateResult read_result =
                    SafetyResultSnapshotCandidate_Read(&input->observation, &payload);

                if (read_result != SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_OK) {
                    status.code = SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_RESULT_UNREADABLE;
                    status.source_detail = (uint32_t)read_result;
                }
            }
            if ((status.code == SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_OK) &&
                !SafetyOutputBindingCandidate_ContextMatches(input, &payload)) {
                status.code = SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_CONTEXT_MISMATCH;
            }
            if ((status.code == SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_OK) &&
                !SafetyPositionInputBindingCandidate_ValueMatchesSnapshot(
                    &payload.content.source_input, &input->position_contract, &input->position_value)) {
                status.code = SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_POSITION_MISMATCH;
            }
            if (status.code == SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_OK) {
                const SafetyPositionCoordinateCandidateResult position_result =
                    SafetyPositionCoordinateCandidate_NarrowEngineeringValueToInt32(
                        &input->position_contract, &input->position_value,
                        input->expected_position_unit_contract_id, &targets_input.value_01mm);

                if (position_result != SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK) {
                    status.code = SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_POSITION_NOT_REPRESENTABLE;
                    status.source_detail = (uint32_t)position_result;
                }
            }
            if (status.code == SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_OK) {
                targets_input.mode = SAFETY_OUTPUT_TARGETS_MODE_PROCESS;
                /* 参与状态只取已验收会话，不能被当前普通参数或调用方临时开关覆盖。 */
                targets_input.ao_participation = input->session.output_config.ao_participation;
                targets_input.ao.range_0_01mm = input->session.output_config.ao.range_0_01mm;
                targets_input.ao.range_100_01mm = input->session.output_config.ao.range_100_01mm;
                for (channel = 0U; channel < SAFETY_OUTPUT_TARGETS_RELAY_COUNT; ++channel) {
                    targets_input.relay[channel] = input->session.output_config.relay[channel];
                    targets_input.previous_active_mask[channel] = input->previous_active_mask[channel];
                }
                /* 基础计算仅用于原输入校验；策略未落实时局部值不得作为输出目标发布。 */
                status.target_status = SafetyOutputTargets_Build(&targets_input, &targets);
                if (status.target_status.code != SAFETY_OUTPUT_TARGETS_RESULT_OK) {
                    status.code = SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_TARGETS_REJECTED;
                } else if ((input->session.output_config.ao_participation == SAFETY_AO_PARTICIPATION_ENABLED) &&
                           ((input->session.output_config.ao.current_correction_mA_x1000 != 0) ||
                            (input->session.output_config.ao.damping_x10_s != 0U))) {
                    /* 全部输入已验收，Q01 与执行仍待落实，不将非零原值默认为零策略。 */
                    status.code = SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_AO_POLICY_PENDING;
                } else {
                    *out_targets = targets;
                }
            }
        }
    }
    return status;
}
