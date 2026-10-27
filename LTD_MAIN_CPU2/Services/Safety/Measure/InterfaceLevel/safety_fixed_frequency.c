/*
 * 模块职责：实现无全局可变状态、无硬件依赖的定频方向、速度和稳定判定。
 * 算法约束：当前频率高于目标时下行，低于目标时上行，死区边界按命中处理。
 * 安全约束：重复样本不推进状态，离开死区立即撤销结果，任何反向运动必须先停机。
 */
#include "../../Public/safety_fixed_frequency.h"
#include "../../Internal/safety_value_helpers.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

/*
 * 函数用途：校验稳定状态与当前冻结配置之间的一致性。
 * 调用场景：单步算法在样本去重和状态推进之前调用。
 * 关键约束：有效结果必须恰好对应饱和稳定计数，未见样本时不得携带历史结果。
 */
static SafetyFixedFrequencyResult SafetyFixedFrequency_ValidateState(
    const SafetyFixedFrequencyConfig *config,
    const SafetyFixedFrequencyState *state)
{
    if ((state->sample_seen > 1U) || (state->result_valid > 1U)) {
        return SAFETY_FIXED_FREQUENCY_RESULT_INVALID_STATE;
    }

    if ((state->sample_seen == 0U) &&
        ((state->stable_sample_count != 0U) || (state->result_valid != 0U))) {
        return SAFETY_FIXED_FREQUENCY_RESULT_INVALID_STATE;
    }

    if (state->stable_sample_count > config->stable_sample_count) {
        return SAFETY_FIXED_FREQUENCY_RESULT_INVALID_STATE;
    }

    if (((state->result_valid != 0U) &&
         (state->stable_sample_count != config->stable_sample_count)) ||
        ((state->result_valid == 0U) &&
         (state->stable_sample_count == config->stable_sample_count))) {
        return SAFETY_FIXED_FREQUENCY_RESULT_INVALID_STATE;
    }

    return SAFETY_FIXED_FREQUENCY_RESULT_OK;
}

/*
 * 函数用途：按超出死区的频差计算线性比例速度并限制到冻结上下限。
 * 调用场景：单步算法确认样本位于死区外且无需先停机时调用。
 * 关键约束：乘法在 uint64_t 中执行并显式检查，禁止浮点和窄类型中间溢出。
 */
static SafetyFixedFrequencyResult SafetyFixedFrequency_ComputeSpeed(
    const SafetyFixedFrequencyConfig *config,
    uint64_t absolute_error_hz_x1000,
    uint32_t *speed_x100)
{
    uint64_t excess_error;
    uint64_t speed_span;
    uint64_t scaled_speed;
    uint64_t result_speed;

    if ((speed_x100 == NULL) ||
        (absolute_error_hz_x1000 <= (uint64_t)config->deadband_hz_x1000)) {
        return SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT;
    }

    excess_error = absolute_error_hz_x1000 -
                   (uint64_t)config->deadband_hz_x1000;
    if (excess_error >= (uint64_t)config->error_full_scale_hz_x1000) {
        *speed_x100 = config->max_speed_x100;
        return SAFETY_FIXED_FREQUENCY_RESULT_OK;
    }

    speed_span = (uint64_t)config->max_speed_x100 -
                 (uint64_t)config->min_speed_x100;
    /* 已验配置保证span及满量程均为uint32_t；本分支excess小于满量程，
     * 乘积可容纳于uint64_t，插值不超max_speed，无需再设不可能触发的错误出口。 */
    scaled_speed = (speed_span * excess_error) /
                   (uint64_t)config->error_full_scale_hz_x1000;
    result_speed = (uint64_t)config->min_speed_x100 + scaled_speed;
    *speed_x100 = (uint32_t)result_speed;
    return SAFETY_FIXED_FREQUENCY_RESULT_OK;
}

/*
 * 函数用途：校验定频目标、死区、速度比例和稳定样本参数是否自洽。
 * 调用场景：安全参数快照建立后、启动任何界位运动之前调用。
 * 关键约束：只校验纯算法约束；传感器量程和电机硬件上限仍由上层快照校验。
 */
SafetyFixedFrequencyResult SafetyFixedFrequency_ValidateConfig(
    const SafetyFixedFrequencyConfig *config)
{
    if (config == NULL) {
        return SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT;
    }

    if ((config->target_frequency_hz_x1000 == 0U) ||
        (config->deadband_hz_x1000 == 0U) ||
        (config->deadband_hz_x1000 >= config->target_frequency_hz_x1000) ||
        (config->min_speed_x100 == 0U) ||
        (config->max_speed_x100 < config->min_speed_x100) ||
        (config->error_full_scale_hz_x1000 == 0U) ||
        (config->stable_sample_count == 0U)) {
        return SAFETY_FIXED_FREQUENCY_RESULT_INVALID_CONFIG;
    }

    return SAFETY_FIXED_FREQUENCY_RESULT_OK;
}

/*
 * 函数用途：把一个会话的稳定计数和样本去重状态恢复到安全初态。
 * 调用场景：首次启动、正常退出或故障清场完成后调用。
 * 关键约束：只写调用方提供的状态对象，不访问全局状态，也不执行停机动作。
 */
SafetyFixedFrequencyResult SafetyFixedFrequency_InitState(
    SafetyFixedFrequencyState *state)
{
    if (state == NULL) {
        return SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT;
    }

    state->last_sample_counter = 0U;
    state->stable_sample_count = 0U;
    state->sample_seen = 0U;
    state->result_valid = 0U;

    return SAFETY_FIXED_FREQUENCY_RESULT_OK;
}

/*
 * 函数用途：按规范算法计算一份完整方式 5 转换。
 * 调用场景：Step 发布转换，以及纯校验入口重建期望转换时共同复用。
 * 关键约束：调用方必须提供非空且互不重叠的有效对象；本函数不提交 owner 状态。
 */
static SafetyFixedFrequencyResult SafetyFixedFrequency_BuildTransition(
    const SafetyFixedFrequencyConfig *config,
    const SafetyFixedFrequencyInput *input,
    const SafetyFixedFrequencyState *current_state,
    SafetyFixedFrequencyTransition *transition)
{
    SafetyFixedFrequencyResult result;
    SafetyFixedFrequencyTransition local_transition;
    int64_t frequency_error;
    uint64_t absolute_error;

    result = SafetyFixedFrequency_ValidateConfig(config);
    if (result != SAFETY_FIXED_FREQUENCY_RESULT_OK) {
        return result;
    }

    result = SafetyFixedFrequency_ValidateState(config, current_state);
    if (result != SAFETY_FIXED_FREQUENCY_RESULT_OK) {
        return result;
    }

    if (SafetyFixedFrequency_IsDirectionValid(input->active_direction) == 0U) {
        return SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT;
    }

    (void)memset(&local_transition, 0, sizeof(local_transition));
    local_transition.current_state = *current_state;
    local_transition.input = *input;
    local_transition.next_state = *current_state;
    local_transition.control.action = SAFETY_FIXED_FREQUENCY_ACTION_NONE;
    local_transition.control.desired_direction = input->active_direction;
    local_transition.control.stable_sample_count =
        current_state->stable_sample_count;
    local_transition.control.result_valid = current_state->result_valid;

    if ((current_state->sample_seen != 0U) &&
        (input->sample_counter == current_state->last_sample_counter)) {
        return SAFETY_FIXED_FREQUENCY_RESULT_DUPLICATE_SAMPLE;
    }

    /* 两个 uint32_t 频率先提升到 int64_t，最坏差值仍在 int64_t 范围内。 */
    frequency_error = (int64_t)input->current_frequency_hz_x1000 -
                      (int64_t)config->target_frequency_hz_x1000;
    if (frequency_error < 0LL) {
        absolute_error = (uint64_t)(0LL - frequency_error);
    } else {
        absolute_error = (uint64_t)frequency_error;
    }

    local_transition.next_state.last_sample_counter = input->sample_counter;
    local_transition.next_state.sample_seen = 1U;
    local_transition.control.frequency_error_hz_x1000 = frequency_error;

    if (absolute_error <= (uint64_t)config->deadband_hz_x1000) {
        local_transition.control.inside_deadband = 1U;
        local_transition.control.desired_direction =
            SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
        if (input->active_direction !=
            SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) {
            local_transition.control.action =
                SAFETY_FIXED_FREQUENCY_ACTION_STOP;
            local_transition.next_state.stable_sample_count = 0U;
            local_transition.next_state.result_valid = 0U;
        } else {
            if (local_transition.next_state.stable_sample_count <
                config->stable_sample_count) {
                local_transition.next_state.stable_sample_count++;
            }
            if (local_transition.next_state.stable_sample_count ==
                config->stable_sample_count) {
                local_transition.next_state.result_valid = 1U;
            }
        }
    } else {
        local_transition.next_state.stable_sample_count = 0U;
        local_transition.next_state.result_valid = 0U;
        local_transition.control.desired_direction =
            (frequency_error > 0LL) ?
            SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN :
            SAFETY_FIXED_FREQUENCY_DIRECTION_UP;

        if ((input->active_direction !=
             SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) &&
            (input->active_direction !=
             local_transition.control.desired_direction)) {
            local_transition.control.action =
                SAFETY_FIXED_FREQUENCY_ACTION_STOP;
        } else {
            result = SafetyFixedFrequency_ComputeSpeed(
                config,
                absolute_error,
                &local_transition.control.requested_speed_x100);
            if (result != SAFETY_FIXED_FREQUENCY_RESULT_OK) {
                return result;
            }
            local_transition.control.action =
                SAFETY_FIXED_FREQUENCY_ACTION_MOVE;
        }
    }

    local_transition.control.stable_sample_count =
        local_transition.next_state.stable_sample_count;
    local_transition.control.result_valid =
        local_transition.next_state.result_valid;
    *transition = local_transition;

    return SAFETY_FIXED_FREQUENCY_RESULT_OK;
}

/*
 * 函数用途：逐字段比较两份方式 5 状态转换是否规范相等。
 * 调用场景：消费者重建期望转换后排除自洽但非规范的观测值。
 * 关键约束：不比较结构填充字节，不修改输入，也不授予来源 authority。
 */
static uint8_t SafetyFixedFrequency_TransitionsMatch(
    const SafetyFixedFrequencyTransition *first,
    const SafetyFixedFrequencyTransition *second)
{
    return ((first->current_state.last_sample_counter ==
             second->current_state.last_sample_counter) &&
            (first->current_state.stable_sample_count ==
             second->current_state.stable_sample_count) &&
            (first->current_state.sample_seen ==
             second->current_state.sample_seen) &&
            (first->current_state.result_valid ==
             second->current_state.result_valid) &&
            (first->input.current_frequency_hz_x1000 ==
             second->input.current_frequency_hz_x1000) &&
            (first->input.sample_counter == second->input.sample_counter) &&
            (first->input.active_direction ==
             second->input.active_direction) &&
            (first->next_state.last_sample_counter ==
             second->next_state.last_sample_counter) &&
            (first->next_state.stable_sample_count ==
             second->next_state.stable_sample_count) &&
            (first->next_state.sample_seen ==
             second->next_state.sample_seen) &&
            (first->next_state.result_valid ==
             second->next_state.result_valid) &&
            (first->control.action == second->control.action) &&
            (first->control.desired_direction ==
             second->control.desired_direction) &&
            (first->control.requested_speed_x100 ==
             second->control.requested_speed_x100) &&
            (first->control.frequency_error_hz_x1000 ==
             second->control.frequency_error_hz_x1000) &&
            (first->control.stable_sample_count ==
             second->control.stable_sample_count) &&
            (first->control.inside_deadband ==
             second->control.inside_deadband) &&
            (first->control.result_valid == second->control.result_valid)) ?
           1U : 0U;
}

/*
 * 函数用途：用同一规范算法重建期望值并逐字段复核已观测转换。
 * 调用场景：纯消费者在绑定结果前排除自洽但非规范的伪造控制字段。
 * 关键约束：不调用 Step、不写调用方对象，也不把值级一致性提升为来源证明。
 */
uint8_t SafetyFixedFrequency_TransitionIsCanonical(
    const SafetyFixedFrequencyConfig *config,
    const SafetyFixedFrequencyTransition *transition)
{
    SafetyFixedFrequencyTransition expected_transition;

    if ((config == NULL) || (transition == NULL)) {
        return 0U;
    }
    if (SafetyValue_ObjectsOverlap(
            (const unsigned char *)config,
            sizeof(*config),
            (const unsigned char *)transition,
            sizeof(*transition)) != 0U) {
        return 0U;
    }
    if (SafetyFixedFrequency_BuildTransition(
            config,
            &transition->input,
            &transition->current_state,
            &expected_transition) != SAFETY_FIXED_FREQUENCY_RESULT_OK) {
        return 0U;
    }
    return SafetyFixedFrequency_TransitionsMatch(
        &expected_transition, transition);
}

/*
 * 函数用途：消费一个新鲜频率样本并原子给出完整状态转换和单步动作。
 * 调用场景：安全或普通定频流程在完成快照一致性、时序和运动保护检查后调用。
 * 关键约束：重叠在首次内容访问和输出写入前拒绝并保持全部对象；
 *           对象独立后的失败清零非空输出，仅成功时发布完整转换。
 */
SafetyFixedFrequencyResult SafetyFixedFrequency_Step(
    const SafetyFixedFrequencyConfig *config,
    const SafetyFixedFrequencyInput *input,
    const SafetyFixedFrequencyState *current_state,
    SafetyFixedFrequencyTransition *transition)
{
    if (transition == NULL) {
        return SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT;
    }

    if (((config != NULL) &&
         (SafetyValue_ObjectsOverlap(
              (const unsigned char *)transition,
              sizeof(*transition),
              (const unsigned char *)config,
              sizeof(*config)) != 0U)) ||
        ((input != NULL) &&
         (SafetyValue_ObjectsOverlap(
              (const unsigned char *)transition,
              sizeof(*transition),
              (const unsigned char *)input,
              sizeof(*input)) != 0U)) ||
        ((current_state != NULL) &&
         (SafetyValue_ObjectsOverlap(
              (const unsigned char *)transition,
              sizeof(*transition),
              (const unsigned char *)current_state,
              sizeof(*current_state)) != 0U))) {
        return SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT;
    }

    (void)memset(transition, 0, sizeof(*transition));
    if ((config == NULL) || (input == NULL) || (current_state == NULL)) {
        return SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT;
    }

    return SafetyFixedFrequency_BuildTransition(
        config, input, current_state, transition);
}
