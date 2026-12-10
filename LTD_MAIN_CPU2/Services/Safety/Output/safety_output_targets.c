/*
 * 模块职责：复用 AO 和继电器纯算法，生成一组完整逻辑目标。
 * 实现边界：无内部运行态、硬件操作或普通域依赖，不擅自判断启动/输出权限。
 */
#include <stdint.h>
#include "../Public/safety_output_targets.h"
#include "../Internal/Core/safety_value_helpers_internal.h"

#include <limits.h>
#include <stddef.h>

_Static_assert(CHAR_BIT == 8, "output targets require eight-bit bytes");
_Static_assert(sizeof(SafetyOutputTargetsInput) == 132UL, "output input layout changed");
_Static_assert(sizeof(SafetyOutputTargets) == 40UL, "output target layout changed");
_Static_assert(sizeof(SafetyOutputTargetsStatus) == 12UL, "output status layout changed");
_Static_assert(sizeof(SafetyOutputRelayFeedback) == 28UL, "relay feedback layout changed");

/*
 * 函数用途：用固定大小的地址相等比较拒绝输入与输出的完整或部分重叠。
 * 调用场景：指针非空、尚未读写内容时；不转换整数地址或比较无关指针大小。
 */
static bool SafetyOutputTargets_Overlap(
    const SafetyOutputTargetsInput *input,
    const SafetyOutputTargets *output)
{
    return SafetyValue_ObjectsOverlap((const uint8_t *)input, sizeof(*input),
        (const uint8_t *)output, sizeof(*output));
}

/*
 * 函数用途：在局部对象中完成 AO 和四路计算，全部成功后才交付完整目标。
 * 调用场景：由安全输出协调者传入已验收输入；不锁存故障、不写参数或硬件。
 * 失败约束：保留首个失败通道及底层码，独立输出始终为无效零对象。
 */
SafetyOutputTargetsStatus SafetyOutputTargets_Build(
    const SafetyOutputTargetsInput *input,
    SafetyOutputTargets *out_targets)
{
    SafetyOutputTargetsStatus status = {
        SAFETY_OUTPUT_TARGETS_RESULT_INVALID_ARGUMENT, 0U, 0U
    };

    if ((out_targets != NULL) &&
        ((input == NULL) || !SafetyOutputTargets_Overlap(input, out_targets))) {
        const SafetyOutputTargets zero = {0};

        *out_targets = zero;
        if (input != NULL) {
            SafetyOutputTargets targets = {0};
            size_t channel;

            status.code = SAFETY_OUTPUT_TARGETS_RESULT_MODE_INVALID;
            if ((input->ao_participation != SAFETY_AO_PARTICIPATION_DISABLED) &&
                (input->ao_participation != SAFETY_AO_PARTICIPATION_ENABLED)) {
                /* 未确认或损坏的开关不能按关闭处理，必须由上层维持故障收容。 */
                status.code = SAFETY_OUTPUT_TARGETS_RESULT_AO_PARTICIPATION_INVALID;
            } else if ((input->mode == SAFETY_OUTPUT_TARGETS_MODE_UNREADY) ||
                (input->mode == SAFETY_OUTPUT_TARGETS_MODE_FAULT)) {
                /* 不可用时不能依赖旧过程值、坏阈值或旧历史才能生成报警目标。 */
                const SafetyAoOutputMode ao_mode =
                    (input->mode == SAFETY_OUTPUT_TARGETS_MODE_FAULT) ?
                    SAFETY_AO_OUTPUT_MODE_FAULT : SAFETY_AO_OUTPUT_MODE_UNREADY;
                const SafetyRelayOutputMode relay_mode =
                    (input->mode == SAFETY_OUTPUT_TARGETS_MODE_FAULT) ?
                    SAFETY_RELAY_OUTPUT_MODE_FAULT : SAFETY_RELAY_OUTPUT_MODE_UNREADY;
                SafetyAoOutputResult ao_result = SAFETY_AO_OUTPUT_RESULT_OK;

                /* 仅计算已启用的物理输出目标。 */
                if (input->ao_participation == SAFETY_AO_PARTICIPATION_ENABLED) {
                    ao_result = SafetyAoOutput_SelectTarget(
                        ao_mode, 0U, &targets.current_mA_x1000);
                }

                status.code = SAFETY_OUTPUT_TARGETS_RESULT_AO_INVALID;
                status.detail = (uint32_t)ao_result;
                if (ao_result == SAFETY_AO_OUTPUT_RESULT_OK) {
                    status.code = SAFETY_OUTPUT_TARGETS_RESULT_OK;
                    for (channel = 0U; channel < SAFETY_OUTPUT_TARGETS_RELAY_COUNT; ++channel) {
                        if (input->relay[channel].digital_source == SAFETY_RELAY_OUTPUT_SOURCE_DISABLED) {
                            targets.relay[channel].target = SAFETY_RELAY_OUTPUT_TARGET_DISABLED;
                        } else if (status.code == SAFETY_OUTPUT_TARGETS_RESULT_OK) {
                            const SafetyRelayOutputResult relay_result = SafetyRelayOutput_SelectTarget(
                                relay_mode, SAFETY_RELAY_OUTPUT_TARGET_INVALID,
                                &targets.relay[channel].target);

                            if (relay_result != SAFETY_RELAY_OUTPUT_RESULT_OK) {
                                status.code = SAFETY_OUTPUT_TARGETS_RESULT_RELAY_INVALID;
                                status.relay_channel = (uint32_t)channel + 1U;
                                status.detail = (uint32_t)relay_result;
                            }
                        }
                    }
                }
            } else if (input->mode == SAFETY_OUTPUT_TARGETS_MODE_PROCESS) {
                SafetyAoOutputResult ao_result = SAFETY_AO_OUTPUT_RESULT_OK;

                /* 关闭时不让未参与的 AO 量程阻止四路正常测量目标。 */
                if (input->ao_participation == SAFETY_AO_PARTICIPATION_ENABLED) {
                    ao_result = SafetyAoOutput_MapProcess(
                        &input->ao, input->value_01mm, &targets.current_mA_x1000);
                }

                status.code = SAFETY_OUTPUT_TARGETS_RESULT_AO_INVALID;
                status.detail = (uint32_t)ao_result;
                if (ao_result == SAFETY_AO_OUTPUT_RESULT_OK) {
                    status.code = SAFETY_OUTPUT_TARGETS_RESULT_OK;
                    for (channel = 0U; channel < SAFETY_OUTPUT_TARGETS_RELAY_COUNT; ++channel) {
                        if (input->relay[channel].digital_source == SAFETY_RELAY_OUTPUT_SOURCE_DISABLED) {
                            targets.relay[channel].target = SAFETY_RELAY_OUTPUT_TARGET_DISABLED;
                        } else if (status.code == SAFETY_OUTPUT_TARGETS_RESULT_OK) {
                            const SafetyRelayOutputResult relay_result = SafetyRelayOutput_Evaluate(
                                &input->relay[channel], input->value_01mm,
                                input->previous_active_mask[channel], &targets.relay[channel]);

                            if (relay_result != SAFETY_RELAY_OUTPUT_RESULT_OK) {
                                status.code = SAFETY_OUTPUT_TARGETS_RESULT_RELAY_INVALID;
                                status.relay_channel = (uint32_t)channel + 1U;
                                status.detail = (uint32_t)relay_result;
                            }
                        }
                    }
                }
            } else {
                /* 未知或普通运行模式不能用默认分支接管 AO 和继电器。 */
            }
            if (status.code == SAFETY_OUTPUT_TARGETS_RESULT_OK) {
                targets.ao_participation = input->ao_participation;
                *out_targets = targets;
            }
        }
    }
    return status;
}

uint32_t SafetyOutputTargets_RelayMask(const SafetyOutputTargets *targets)
{
    uint32_t mask = 0U;
    uint32_t channel;
    for (channel = 0U; channel < SAFETY_OUTPUT_TARGETS_RELAY_COUNT; ++channel) {
        if (targets->relay[channel].target != SAFETY_RELAY_OUTPUT_TARGET_DISABLED) {
            mask |= UINT32_C(1) << channel;
        }
    }
    return mask;
}

/*
 * 函数用途：把参与通道的目标映射为接口期望电平，再逐位比较本轮可用的 NC/NO 反馈。
 * 调用场景：安全输出的无副作用诊断准备；不签动作回执，不等待继电器吸合或释放。
 * 关键约束：先验收全部目标，失败不泄出部分位图；不符优先于缺失但同时保留两类通道。
 */
SafetyOutputRelayFeedback SafetyOutputTargets_CheckRelayFeedback(
    const SafetyOutputTargets *targets,
    uint32_t nc_high_mask,
    uint32_t no_high_mask,
    uint32_t available_mask)
{
    SafetyOutputRelayFeedback result = {0};

    result.code = SAFETY_OUTPUT_RELAY_FEEDBACK_INVALID_ARGUMENT;
    if (targets != NULL) {
        result.code = SAFETY_OUTPUT_RELAY_FEEDBACK_BITS_INVALID;
        if (((nc_high_mask | no_high_mask | available_mask) &
             ~SAFETY_OUTPUT_TARGETS_RELAY_MASK) == 0U) {
            const uint32_t participating = SafetyOutputTargets_RelayMask(targets);
            uint32_t expected_high = 0U;
            uint32_t channel;

            result.code = SAFETY_OUTPUT_RELAY_FEEDBACK_MATCH;
            for (channel = 0U; channel < SAFETY_OUTPUT_TARGETS_RELAY_COUNT; ++channel) {
                if (((participating & (UINT32_C(1) << channel)) != 0U) &&
                    (result.code == SAFETY_OUTPUT_RELAY_FEEDBACK_MATCH)) {
                    if (targets->relay[channel].target == SAFETY_RELAY_OUTPUT_TARGET_CLOSED_NO_ALARM) {
                        expected_high |= UINT32_C(1) << channel;
                    } else if (targets->relay[channel].target != SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM) {
                        result.code = SAFETY_OUTPUT_RELAY_FEEDBACK_TARGET_INVALID;
                        result.invalid_target_channel = channel + 1U;
                    } else {
                        /* 报警断开保持线圈低电平，不从 active_mask 推导或覆盖逻辑目标。 */
                    }
                }
            }
            if (result.code == SAFETY_OUTPUT_RELAY_FEEDBACK_MATCH) {
                result.expected_coil_high_mask = expected_high;
                result.expected_no_high_mask = expected_high;
                result.expected_nc_high_mask = participating & ~expected_high;
                result.unavailable_mask = participating & ~available_mask;
                result.mismatch_mask = participating & available_mask &
                    ((nc_high_mask ^ result.expected_nc_high_mask) |
                     (no_high_mask ^ result.expected_no_high_mask));
                if (result.mismatch_mask != 0U) {
                    result.code = SAFETY_OUTPUT_RELAY_FEEDBACK_MISMATCH;
                } else if (result.unavailable_mask != 0U) {
                    result.code = SAFETY_OUTPUT_RELAY_FEEDBACK_UNAVAILABLE;
                } else {
                    /* 仅证明这一份电平值与目标一致，不能据此开放输出或宣布实物到位。 */
                }
            }
        }
    }
    return result;
}
