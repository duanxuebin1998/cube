/*
 * 模块职责：实现界位安全测量的单事件、单动作确定性运行核。
 * 失败策略：时序、样本、动作回执或端口状态异常均锁定故障并仅请求 TRIP。
 * 隔离边界：本文件无 HAL、协议、存储、日志、动态分配、浮点和全局可变状态。
 */
#include "../Internal/Core/safety_runtime_internal.h"
#include "../Internal/Core/safety_value_helpers_internal.h"
#include "../../Sensor/Protocols/SensorSafe/Core/sensor_safe_crc32c.h"
#include "../Internal/Core/safety_deadline_internal.h"

#include <stddef.h>
#include <stdint.h>
#include "conditional_logic.h"

#define SAFETY_RUNTIME_TRIP_RETRY_TIMEOUT_MS (1000U)
#define SAFETY_RUNTIME_CRC32C_POLYNOMIAL (0x82F63B78U)
#define SAFETY_RUNTIME_STATE_CRC_DOMAIN (0x53525431U)

static uint32_t SafetyRuntime_CalculateStateCrc(
    const SafetyRuntime *runtime);

/* 样本观察结果用于区分新样本、重复样本和失败关闭条件。 */
typedef enum {
    SAFETY_RUNTIME_SAMPLE_NEW = 0,
    SAFETY_RUNTIME_SAMPLE_DUPLICATE,
    SAFETY_RUNTIME_SAMPLE_INVALID,
    SAFETY_RUNTIME_SAMPLE_EXPIRED,
    SAFETY_RUNTIME_SAMPLE_TIME_ARITHMETIC
} SafetyRuntimeSampleObservation;

/*
 * 函数用途：清空本轮动作输出，建立“无动作”默认值。
 * 调用场景：每次 Tick 开始时调用，后续分支最多覆盖一次。
 * 关键约束：NONE 状态下其余载荷全部归零，调用方不得解释旧值。
 */
static void SafetyRuntime_ClearAction(SafetyRuntimeAction *action)
{
    action->type = SAFETY_RUNTIME_ACTION_NONE;
    action->action_id = 0U;
    action->direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    action->speed_x100 = 0U;
    action->frequency_hz_x1000 = 0U;
    action->sample_counter = 0U;
    action->position_01mm = 0;
    action->fault_reason = SAFETY_RUNTIME_FAULT_NONE;
    action->external_fault_code = 0U;
}

/*
 * 函数用途：清空本轮定频转换观测，建立“未执行算法”的默认值。
 * 调用场景：五参数 Tick 通过全部对象独立性检查后，以及失败提交路径调用。
 * 关键约束：整个对象表示归零，调用方不得从 transition_valid 为零的载荷解释转换。
 */
static void SafetyRuntime_ClearObservation(
    SafetyRuntimeTickObservation *observation)
{
    uint8_t *bytes = (uint8_t *)observation;
    size_t index;

    for (index = 0U; index < sizeof(*observation); index++) {
        bytes[index] = 0U;
    }
}

/*
 * 函数用途：丢弃不可信运行对象并建立只允许进入故障锁定的规范化基态。
 * 调用场景：入口完整性或冻结配置校验失败后、构造 TRIP 之前调用。
 * 关键约束：不得沿用损坏对象中的时限、动作编号、资源标志或诊断载荷。
 */
static void SafetyRuntime_ResetCorruptState(
    SafetyRuntime *runtime,
    uint64_t now_ms)
{
    SafetyRuntime reset_runtime = {0};

    reset_runtime.state = SAFETY_RUNTIME_STATE_IDLE;
    reset_runtime.motion_direction =
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    reset_runtime.pending_direction =
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    reset_runtime.stop_purpose = SAFETY_RUNTIME_STOP_PURPOSE_NONE;
    reset_runtime.last_now_ms = now_ms;
    reset_runtime.time_initialized = 1U;
    reset_runtime.last_action_id_inverse = UINT32_MAX;
    *runtime = reset_runtime;
}

/*
 * 函数用途：判断公开运行状态是否属于定义域。
 * 调用场景：每次 Tick 在解释调用方保存的状态前调用。
 * 关键约束：非法枚举不得按空闲态或搜索态继续执行。
 */
static uint8_t SafetyRuntime_IsStateValid(SafetyRuntimeState state)
{
    uint8_t is_valid;

    switch (state) {
        case SAFETY_RUNTIME_STATE_IDLE:
        case SAFETY_RUNTIME_STATE_ENTERING:
        case SAFETY_RUNTIME_STATE_SEARCHING:
        case SAFETY_RUNTIME_STATE_TRACKING:
        case SAFETY_RUNTIME_STATE_EXITING:
        case SAFETY_RUNTIME_STATE_FAULT_LOCKED:
        case SAFETY_RUNTIME_STATE_STOPPING_FOR_REVERSAL:
        case SAFETY_RUNTIME_STATE_STOPPING_FOR_STABILITY:
            is_valid = 1U;
            break;

        default:
            is_valid = 0U;
            break;
    }

    return is_valid;
}

/*
 * 函数用途：判断动作类型是否属于运行核公开定义域。
 * 调用场景：状态自检和动作回执匹配前调用。
 * 关键约束：未知动作不得作为成功回执推进状态。
 */
static uint8_t SafetyRuntime_IsActionValid(SafetyRuntimeActionType action_type)
{
    uint8_t is_valid;

    switch (action_type) {
        case SAFETY_RUNTIME_ACTION_NONE:
        case SAFETY_RUNTIME_ACTION_SENSOR_START:
        case SAFETY_RUNTIME_ACTION_MOTION_MOVE:
        case SAFETY_RUNTIME_ACTION_MOTION_STOP:
        case SAFETY_RUNTIME_ACTION_RESULT_PUBLISH:
        case SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE:
        case SAFETY_RUNTIME_ACTION_SENSOR_STOP:
        case SAFETY_RUNTIME_ACTION_RESTORE_READY:
        case SAFETY_RUNTIME_ACTION_TRIP:
            is_valid = 1U;
            break;

        default:
            is_valid = 0U;
            break;
    }

    return is_valid;
}

/*
 * 函数用途：判断停机目的是否属于反向屏障、稳定屏障或取消清场定义域。
 * 调用场景：状态自检和停机回执处理前调用。
 * 关键约束：未知目的不得决定后续运动或退出路径。
 */
static uint8_t SafetyRuntime_IsStopPurposeValid(
    SafetyRuntimeStopPurpose stop_purpose)
{
    uint8_t is_valid;

    switch (stop_purpose) {
        case SAFETY_RUNTIME_STOP_PURPOSE_NONE:
        case SAFETY_RUNTIME_STOP_PURPOSE_CONTROL_REVERSAL:
        case SAFETY_RUNTIME_STOP_PURPOSE_CANCEL:
        case SAFETY_RUNTIME_STOP_PURPOSE_CONTROL_STABILITY:
            is_valid = 1U;
            break;

        default:
            is_valid = 0U;
            break;
    }

    return is_valid;
}

/*
 * 函数用途：判断故障原因是否属于运行核公开定义域。
 * 调用场景：每次 Tick 在解释锁存故障前调用。
 * 关键约束：未知故障值不得被带入 TRIP 诊断或故障保持路径。
 */
static uint8_t SafetyRuntime_IsFaultReasonValid(
    SafetyRuntimeFaultReason fault_reason)
{
    uint8_t is_valid;

    switch (fault_reason) {
        case SAFETY_RUNTIME_FAULT_NONE:
        case SAFETY_RUNTIME_FAULT_INVALID_STATE:
        case SAFETY_RUNTIME_FAULT_INVALID_EVENT:
        case SAFETY_RUNTIME_FAULT_INVALID_CONFIG:
        case SAFETY_RUNTIME_FAULT_INVALID_SAMPLE:
        case SAFETY_RUNTIME_FAULT_CONTROL_FAILURE:
        case SAFETY_RUNTIME_FAULT_ACTION_TIMEOUT:
        case SAFETY_RUNTIME_FAULT_SAMPLE_TIMEOUT:
        case SAFETY_RUNTIME_FAULT_RESULT_TIMEOUT:
        case SAFETY_RUNTIME_FAULT_TIME_ROLLBACK:
        case SAFETY_RUNTIME_FAULT_ACTION_MISMATCH:
        case SAFETY_RUNTIME_FAULT_ACTION_ID_EXHAUSTED:
        case SAFETY_RUNTIME_FAULT_MOTION_FACT_INVALID:
        case SAFETY_RUNTIME_FAULT_POSITION_LIMIT:
        case SAFETY_RUNTIME_FAULT_PORT_FAILED:
        case SAFETY_RUNTIME_FAULT_PORT_UNKNOWN:
        case SAFETY_RUNTIME_FAULT_EXTERNAL:
        case SAFETY_RUNTIME_FAULT_DEADLINE_OVERFLOW:
            is_valid = 1U;
            break;

        default:
            is_valid = 0U;
            break;
    }

    return is_valid;
}

/*
 * 函数用途：校验生命周期状态允许持有的唯一待决动作集合。
 * 调用场景：运行对象入口自检时在处理回执或超时之前调用。
 * 关键约束：状态枚举合法仍不足以放行动作，必须同时满足可达状态矩阵。
 */
static uint8_t SafetyRuntime_IsPendingActionAllowed(
    const SafetyRuntime *runtime)
{
    uint8_t is_allowed = 0U;

    switch (runtime->state) {
        case SAFETY_RUNTIME_STATE_IDLE:
            is_allowed = (runtime->pending_action ==
                          SAFETY_RUNTIME_ACTION_NONE) ? 1U : 0U;
            break;

        case SAFETY_RUNTIME_STATE_ENTERING:
            is_allowed = (runtime->pending_action ==
                          SAFETY_RUNTIME_ACTION_SENSOR_START) ? 1U : 0U;
            break;

        case SAFETY_RUNTIME_STATE_SEARCHING:
            if ((runtime->pending_action == SAFETY_RUNTIME_ACTION_NONE) ||
                (runtime->pending_action ==
                 SAFETY_RUNTIME_ACTION_MOTION_MOVE) ||
                (runtime->pending_action ==
                 SAFETY_RUNTIME_ACTION_RESULT_PUBLISH)) {
                is_allowed = 1U;
            }
            break;

        case SAFETY_RUNTIME_STATE_STOPPING_FOR_REVERSAL:
        case SAFETY_RUNTIME_STATE_STOPPING_FOR_STABILITY:
            is_allowed = (runtime->pending_action ==
                          SAFETY_RUNTIME_ACTION_MOTION_STOP) ? 1U : 0U;
            break;

        case SAFETY_RUNTIME_STATE_TRACKING:
            if ((runtime->pending_action == SAFETY_RUNTIME_ACTION_NONE) ||
                (runtime->pending_action ==
                 SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) ||
                (runtime->pending_action ==
                 SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE)) {
                is_allowed = 1U;
            }
            break;

        case SAFETY_RUNTIME_STATE_EXITING:
            if ((runtime->pending_action != SAFETY_RUNTIME_ACTION_NONE) &&
                (runtime->pending_action != SAFETY_RUNTIME_ACTION_TRIP)) {
                is_allowed = 1U;
            }
            break;

        case SAFETY_RUNTIME_STATE_FAULT_LOCKED:
            if ((runtime->pending_action == SAFETY_RUNTIME_ACTION_NONE) ||
                (runtime->pending_action == SAFETY_RUNTIME_ACTION_TRIP)) {
                is_allowed = 1U;
            }
            break;

        default:
            is_allowed = 0U;
            break;
    }

    return is_allowed;
}

/*
 * 函数用途：校验定频算法状态与当前配置、结果有效标志之间的一致性。
 * 调用场景：每次 Tick 在解释已发布结果或消费新样本之前调用。
 * 关键约束：未配置态必须为零状态；有效结果必须对应已见样本和饱和稳定计数。
 */
static uint8_t SafetyRuntime_IsFixedFrequencyStateValid(
    const SafetyRuntime *runtime)
{
    const SafetyFixedFrequencyState *state =
        &runtime->fixed_frequency_state;
    uint8_t is_valid = 1U;

    if ((state->sample_seen > 1U) || (state->result_valid > 1U)) {
        is_valid = 0U;
    } else if (runtime->config_valid == 0U) {
        if ((state->last_sample_counter != 0U) ||
            (state->stable_sample_count != 0U) ||
            (state->sample_seen != 0U) ||
            (state->result_valid != 0U)) {
            is_valid = 0U;
        }
    } else if (((state->sample_seen == 0U) &&
                ((state->last_sample_counter != 0U) ||
                 (state->stable_sample_count != 0U) ||
                 (state->result_valid != 0U))) ||
               ((state->sample_seen != 0U) &&
                ((state->last_sample_counter == 0U) ||
                 (state->last_sample_counter == UINT32_MAX))) ||
               (state->stable_sample_count >
                runtime->config.fixed_frequency.stable_sample_count) ||
               ((state->result_valid != 0U) &&
                (state->stable_sample_count !=
                 runtime->config.fixed_frequency.stable_sample_count)) ||
               ((state->result_valid == 0U) &&
                (state->stable_sample_count ==
                 runtime->config.fixed_frequency.stable_sample_count))) {
        is_valid = 0U;
    } else {
        /* 状态满足全部关系约束。 */
    }

    return is_valid;
}

/*
 * 函数用途：复算并校验已冻结的绝对截止时间。
 * 调用场景：运行对象入口自检时核对动作、样本和搜索时限元数据。
 * 关键约束：普通截止时间必须精确匹配；仅 TRIP 重试允许用零表示溢出或命中保留终点后无可用截止点。
 */
static uint8_t SafetyRuntime_DeadlineMatches(
    uint64_t started_ms,
    uint32_t timeout_ms,
    uint64_t stored_deadline_ms,
    uint8_t allow_overflow_marker)
{
    uint64_t calculated_deadline_ms;
    SafetyDeadlineResult deadline_result = SafetyDeadline_Calculate(
        started_ms,
        (uint64_t)timeout_ms,
        &calculated_deadline_ms);
    uint8_t is_match = 0U;

    if ((deadline_result == SAFETY_DEADLINE_RESULT_OK) &&
        (stored_deadline_ms == calculated_deadline_ms)) {
        is_match = 1U;
    } else if ((deadline_result ==
                SAFETY_DEADLINE_RESULT_ARITHMETIC_OVERFLOW) &&
               (allow_overflow_marker != 0U) &&
               (stored_deadline_ms == 0ULL)) {
        is_match = 1U;
    } else {
        /* 不匹配或非许可溢出保持失败。 */
    }

    return is_match;
}

/*
 * 函数用途：校验待决动作编号、超时、方向和停机目的元数据。
 * 调用场景：每次 Tick 在动作超时检查和回执匹配之前调用。
 * 关键约束：无动作时元数据必须清零；普通动作和 TRIP 使用各自冻结时限。
 */
static uint8_t SafetyRuntime_IsPendingMetadataValid(
    const SafetyRuntime *runtime)
{
    uint8_t is_valid = 1U;

    if (runtime->pending_action == SAFETY_RUNTIME_ACTION_NONE) {
        if ((runtime->pending_action_id != 0U) ||
            (runtime->pending_started_ms != 0ULL) ||
            (runtime->pending_deadline_ms != 0ULL) ||
            (runtime->pending_timeout_ms != 0U) ||
            (runtime->pending_speed_x100 != 0U) ||
            (runtime->pending_direction !=
             SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) ||
            (runtime->stop_purpose !=
             SAFETY_RUNTIME_STOP_PURPOSE_NONE)) {
            is_valid = 0U;
        }
    } else {
        if ((runtime->pending_action_id == 0U) ||
            (runtime->time_initialized == 0U) ||
            (runtime->pending_started_ms > runtime->last_now_ms)) {
            is_valid = 0U;
        }

        if (runtime->pending_action == SAFETY_RUNTIME_ACTION_TRIP) {
            if (((((
                    ((
                        (runtime->pending_action_id != UINT32_MAX)) ? 1 : ((
                        (runtime->pending_timeout_ms !=
                         SAFETY_RUNTIME_TRIP_RETRY_TIMEOUT_MS)) ? 1 : 0))) != 0)) ? 1 : ((((
                    ((
                        ((runtime->pending_deadline_ms != 0ULL) &&
                         (runtime->pending_deadline_ms <
                          runtime->last_now_ms))) ? 1 : ((
                        (SafetyRuntime_DeadlineMatches(
                             runtime->pending_started_ms,
                             runtime->pending_timeout_ms,
                             runtime->pending_deadline_ms,
                             1U) == 0U)) ? 1 : 0))) != 0)) ? 1 : 0))) {
                is_valid = 0U;
            }
        } else if (((((
                       ((
                           (runtime->config_valid == 0U)) ? 1 : ((((
                           ((
                               (runtime->pending_action_id !=
                                runtime->last_action_id)) ? 1 : ((
                               (runtime->pending_action_id == UINT32_MAX)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : ((((
                       ((
                           (runtime->pending_timeout_ms !=
                            runtime->config.action_timeout_ms)) ? 1 : ((((
                           ((
                               (runtime->pending_deadline_ms <=
                                runtime->last_now_ms)) ? 1 : ((
                               (SafetyRuntime_DeadlineMatches(
                                    runtime->pending_started_ms,
                                    runtime->pending_timeout_ms,
                                    runtime->pending_deadline_ms,
                                    0U) == 0U)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : 0))) {
            is_valid = 0U;
        } else {
            /* 普通待决动作满足编号和冻结时限关系。 */
        }

        if (runtime->pending_action ==
            SAFETY_RUNTIME_ACTION_MOTION_MOVE) {
            if ((runtime->pending_direction ==
                 SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) ||
                (runtime->pending_speed_x100 == 0U) ||
                (runtime->pending_speed_x100 <
                 runtime->config.fixed_frequency.min_speed_x100) ||
                (runtime->pending_speed_x100 >
                 runtime->config.fixed_frequency.max_speed_x100) ||
                (runtime->stop_purpose !=
                 SAFETY_RUNTIME_STOP_PURPOSE_NONE)) {
                is_valid = 0U;
            }
        } else if ((runtime->pending_direction !=
                    SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) ||
                   (runtime->pending_speed_x100 != 0U)) {
            is_valid = 0U;
        } else if (runtime->pending_action ==
                   SAFETY_RUNTIME_ACTION_MOTION_STOP) {
            if (runtime->stop_purpose ==
                SAFETY_RUNTIME_STOP_PURPOSE_NONE) {
                is_valid = 0U;
            }
        } else if (runtime->stop_purpose !=
                   SAFETY_RUNTIME_STOP_PURPOSE_NONE) {
            is_valid = 0U;
        } else {
            /* 非运动动作无方向、速度或停机目的载荷。 */
        }
    }

    if (((runtime->stop_purpose ==
          SAFETY_RUNTIME_STOP_PURPOSE_CONTROL_REVERSAL) &&
         (runtime->state !=
          SAFETY_RUNTIME_STATE_STOPPING_FOR_REVERSAL)) ||
        ((runtime->stop_purpose ==
          SAFETY_RUNTIME_STOP_PURPOSE_CONTROL_STABILITY) &&
         (runtime->state !=
          SAFETY_RUNTIME_STATE_STOPPING_FOR_STABILITY)) ||
        ((runtime->stop_purpose ==
          SAFETY_RUNTIME_STOP_PURPOSE_CANCEL) &&
         (runtime->state != SAFETY_RUNTIME_STATE_EXITING))) {
        is_valid = 0U;
    }

    return is_valid;
}

/*
 * 函数用途：校验样本观察历史、算法历史和动作后屏障的双向关系。
 * 调用场景：每次 Tick 在接受新样本或刷新看门狗之前调用。
 * 关键约束：清除布尔标志不得遗留可重放计数；消费屏障后样本必须严格更新。
 */
static uint8_t SafetyRuntime_IsSampleHistoryValid(
    const SafetyRuntime *runtime)
{
    const SafetyFixedFrequencyState *state =
        &runtime->fixed_frequency_state;
    uint8_t is_valid = 1U;

    if (runtime->sample_observed == 0U) {
        if ((runtime->last_observed_sample_counter != 0U) ||
            (runtime->last_sample_origin_ms != 0ULL) ||
            (state->sample_seen != 0U)) {
            is_valid = 0U;
        }
    } else {
        if ((runtime->last_observed_sample_counter == 0U) ||
            (runtime->last_observed_sample_counter == UINT32_MAX) ||
            ((runtime->time_initialized != 0U) &&
             (runtime->last_sample_origin_ms > runtime->last_now_ms))) {
            is_valid = 0U;
        }
        if ((state->sample_seen != 0U) &&
            (state->last_sample_counter >
             runtime->last_observed_sample_counter)) {
            is_valid = 0U;
        }
    }

    if ((state->sample_seen != 0U) &&
        (runtime->sample_observed == 0U)) {
        is_valid = 0U;
    }

    if ((runtime->sample_barrier_counter == UINT32_MAX) ||
        ((runtime->time_initialized != 0U) &&
         (runtime->sample_barrier_time_ms > runtime->last_now_ms))) {
        is_valid = 0U;
    }

    if (runtime->sample_barrier_valid != 0U) {
        if (((runtime->sample_observed == 0U) &&
             (runtime->sample_barrier_counter != 0U)) ||
            ((runtime->sample_barrier_counter != 0U) &&
             (runtime->sample_barrier_counter >
              runtime->last_observed_sample_counter))) {
            is_valid = 0U;
        }
    } else if (runtime->sample_observed == 0U) {
        if ((runtime->sample_barrier_counter != 0U) ||
            (runtime->sample_barrier_time_ms != 0ULL)) {
            is_valid = 0U;
        }
    } else if (((runtime->sample_barrier_counter != 0U) &&
                (runtime->last_observed_sample_counter <=
                 runtime->sample_barrier_counter)) ||
               (runtime->last_sample_origin_ms <=
                runtime->sample_barrier_time_ms)) {
        is_valid = 0U;
    } else {
        /* 已消费屏障后的计数和来源时刻均严格前进。 */
    }

    return is_valid;
}

/*
 * 函数用途：校验样本流和结果搜索的绝对截止时间与当前生命周期一致。
 * 调用场景：每次 Tick 的运行对象入口自检和出口后验。
 * 关键约束：截止时间只在控制阶段有效；两类停稳状态沿用搜索阶段期限。
 */
static uint8_t SafetyRuntime_ArePhaseDeadlinesValid(
    const SafetyRuntime *runtime)
{
    uint64_t sample_reference_ms;
    uint8_t is_valid = 1U;

    if (((runtime->state == SAFETY_RUNTIME_STATE_SEARCHING) ||
         (runtime->state == SAFETY_RUNTIME_STATE_TRACKING) ||
         (runtime->state ==
          SAFETY_RUNTIME_STATE_STOPPING_FOR_REVERSAL) ||
         (runtime->state ==
          SAFETY_RUNTIME_STATE_STOPPING_FOR_STABILITY)) &&
        (runtime->sensor_active != 0U)) {
        sample_reference_ms = runtime->sample_wait_started_ms;
        if (runtime->sample_observed != 0U) {
            sample_reference_ms = runtime->last_sample_origin_ms;
        }

        if (((
                (runtime->sample_deadline_ms <= runtime->last_now_ms)) ? 1 : ((
                (SafetyRuntime_DeadlineMatches(
                     sample_reference_ms,
                     runtime->config.sample_timeout_ms,
                     runtime->sample_deadline_ms,
                     0U) == 0U)) ? 1 : 0))) {
            is_valid = 0U;
        }

        if ((runtime->state == SAFETY_RUNTIME_STATE_SEARCHING) ||
            (runtime->state ==
             SAFETY_RUNTIME_STATE_STOPPING_FOR_REVERSAL) ||
            (runtime->state ==
             SAFETY_RUNTIME_STATE_STOPPING_FOR_STABILITY)) {
            if (((
                    (runtime->result_deadline_ms <= runtime->last_now_ms)) ? 1 : ((
                    (SafetyRuntime_DeadlineMatches(
                         runtime->result_search_started_ms,
                         runtime->config.result_timeout_ms,
                         runtime->result_deadline_ms,
                         0U) == 0U)) ? 1 : 0))) {
                is_valid = 0U;
            }
        } else if ((runtime->result_search_started_ms != 0ULL) ||
                   (runtime->result_deadline_ms != 0ULL)) {
            is_valid = 0U;
        } else {
            /* 跟踪态只保留样本流截止时间。 */
        }
    } else if ((runtime->sample_deadline_ms != 0ULL) ||
               (runtime->result_search_started_ms != 0ULL) ||
               (runtime->result_deadline_ms != 0ULL)) {
        is_valid = 0U;
    } else {
        /* 非控制阶段不得携带阶段截止时间。 */
    }

    return is_valid;
}

/*
 * 函数用途：校验生命周期状态、资源事实和退出清场动作之间的可达关系。
 * 调用场景：入口先验和出口后验均调用，避免非法组合跨 Tick 存活。
 * 关键约束：RESTORE_READY 只能在结果、运动和传感器全部清场后存在。
 */
static uint8_t SafetyRuntime_IsLifecycleValid(
    const SafetyRuntime *runtime)
{
    uint8_t is_valid = 1U;

    if (SafetyRuntime_IsPendingActionAllowed(runtime) == 0U) {
        is_valid = 0U;
    }

    if (runtime->state == SAFETY_RUNTIME_STATE_IDLE) {
        if ((runtime->config_valid != 0U) ||
            (runtime->sensor_active != 0U) ||
            (runtime->result_published != 0U) ||
            (runtime->result_invalidation_required != 0U) ||
            (runtime->cancel_requested != 0U) ||
            (runtime->motion_direction !=
             SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) ||
            (runtime->sample_observed != 0U) ||
            (runtime->sample_barrier_valid != 0U) ||
            (runtime->frozen_config_crc32c != 0U)) {
            is_valid = 0U;
        }
    } else if (runtime->state == SAFETY_RUNTIME_STATE_ENTERING) {
        if ((runtime->config_valid == 0U) ||
            (runtime->sensor_active != 0U) ||
            (runtime->motion_direction !=
             SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) ||
            (runtime->result_published != 0U) ||
            (runtime->result_invalidation_required != 0U) ||
            (runtime->cancel_requested != 0U) ||
            (runtime->sample_observed != 0U) ||
            (runtime->sample_barrier_valid != 0U)) {
            is_valid = 0U;
        }
    } else if (runtime->state == SAFETY_RUNTIME_STATE_SEARCHING) {
        if ((runtime->config_valid == 0U) ||
            (runtime->sensor_active == 0U) ||
            (runtime->result_published != 0U) ||
            (runtime->cancel_requested != 0U)) {
            is_valid = 0U;
        }
    } else if (runtime->state == SAFETY_RUNTIME_STATE_TRACKING) {
        if ((runtime->config_valid == 0U) ||
            (runtime->sensor_active == 0U) ||
            (runtime->motion_direction !=
             SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) ||
            (runtime->cancel_requested != 0U) ||
            ((runtime->result_published == 0U) &&
             (runtime->pending_action !=
              SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE))) {
            is_valid = 0U;
        }
    } else if ((runtime->state ==
                SAFETY_RUNTIME_STATE_STOPPING_FOR_REVERSAL) ||
               (runtime->state ==
                SAFETY_RUNTIME_STATE_STOPPING_FOR_STABILITY)) {
        if ((runtime->config_valid == 0U) ||
            (runtime->sensor_active == 0U) ||
            (runtime->motion_direction ==
             SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) ||
            (runtime->result_published != 0U) ||
            (runtime->result_invalidation_required != 0U) ||
            (runtime->cancel_requested != 0U)) {
            is_valid = 0U;
        }
    } else if (runtime->state == SAFETY_RUNTIME_STATE_EXITING) {
        if ((runtime->config_valid == 0U) ||
            (runtime->cancel_requested == 0U) ||
            (runtime->result_published != 0U) ||
            (runtime->fixed_frequency_state.result_valid != 0U) ||
            (runtime->fixed_frequency_state.stable_sample_count != 0U)) {
            is_valid = 0U;
        }
    } else if (runtime->state == SAFETY_RUNTIME_STATE_FAULT_LOCKED) {
        if ((runtime->fault_reason == SAFETY_RUNTIME_FAULT_NONE) ||
            (runtime->result_published != 0U) ||
            (runtime->result_invalidation_required != 0U) ||
            (runtime->fixed_frequency_state.result_valid != 0U) ||
            (runtime->fixed_frequency_state.stable_sample_count != 0U) ||
            (runtime->cancel_requested != 0U) ||
            (runtime->stop_purpose !=
             SAFETY_RUNTIME_STOP_PURPOSE_NONE) ||
            ((runtime->pending_action == SAFETY_RUNTIME_ACTION_NONE) &&
             ((runtime->sensor_active != 0U) ||
              (runtime->motion_direction !=
               SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED)))) {
            is_valid = 0U;
        }
    } else {
        is_valid = 0U;
    }

    if ((runtime->state != SAFETY_RUNTIME_STATE_FAULT_LOCKED) &&
        ((runtime->fault_reason != SAFETY_RUNTIME_FAULT_NONE) ||
         (runtime->external_fault_code != 0U))) {
        is_valid = 0U;
    }
    if ((runtime->state == SAFETY_RUNTIME_STATE_FAULT_LOCKED) &&
        (runtime->fault_reason != SAFETY_RUNTIME_FAULT_EXTERNAL) &&
        (runtime->external_fault_code != 0U)) {
        is_valid = 0U;
    }

    if ((runtime->state != SAFETY_RUNTIME_STATE_EXITING) &&
        (runtime->cancel_requested != 0U)) {
        is_valid = 0U;
    }

    if (((runtime->result_published != 0U) ||
         (runtime->fixed_frequency_state.result_valid != 0U)) &&
        ((runtime->sensor_active == 0U) ||
         (runtime->motion_direction !=
          SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) ||
         (runtime->pending_action ==
          SAFETY_RUNTIME_ACTION_MOTION_MOVE) ||
         (runtime->pending_action ==
          SAFETY_RUNTIME_ACTION_MOTION_STOP))) {
        is_valid = 0U;
    }

    if (runtime->state == SAFETY_RUNTIME_STATE_EXITING) {
        if ((runtime->pending_action ==
             SAFETY_RUNTIME_ACTION_RESTORE_READY) &&
            ((runtime->sensor_active != 0U) ||
             (runtime->motion_direction !=
              SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) ||
             (runtime->result_invalidation_required != 0U))) {
            is_valid = 0U;
        }
        if ((runtime->pending_action ==
             SAFETY_RUNTIME_ACTION_SENSOR_STOP) &&
#if (((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))) || \
    (defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1))
            /* 尚未提交START的取消仍须真实静默确认；保持sensor_active=0，不编造安全流曾经启动。 */
            (((runtime->sensor_active == 0U) && (runtime->cancel_requested == 0U)) ||
#else
            ((runtime->sensor_active == 0U) ||
#endif
             (runtime->motion_direction !=
              SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) ||
             (runtime->result_invalidation_required != 0U))) {
            is_valid = 0U;
        }
        if ((runtime->pending_action ==
             SAFETY_RUNTIME_ACTION_MOTION_STOP) &&
            ((runtime->sensor_active == 0U) ||
             (runtime->motion_direction ==
              SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED
#if (((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))) || \
    (defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1))
              /* 取消已提交但尚无MOVE回执时，保留旧确认方向；待决STOP本身仍欠真实停稳回执。 */
              && runtime->cancel_requested == 0U
#endif
              ))) {
            is_valid = 0U;
        }
        if (((runtime->pending_action ==
              SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) ||
             (runtime->pending_action ==
              SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE)) &&
            ((runtime->sensor_active == 0U) ||
             (runtime->motion_direction !=
              SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) ||
             (runtime->result_invalidation_required == 0U))) {
            is_valid = 0U;
        }
    }

    return is_valid;
}

/*
 * 函数用途：检查调用方保存的运行对象是否满足全部入口和出口不变量。
 * 调用场景：每次 Tick 处理前及返回 next_runtime 前调用。
 * 关键约束：规范化 CRC、反码冗余和语义矩阵任一失败均统一进入 TRIP。
 */
static uint8_t SafetyRuntime_IsRuntimeValid(const SafetyRuntime *runtime)
{
    uint8_t is_valid = 1U;

    if (((((
            ((((
                ((((
                    ((
                        (SafetyRuntime_IsStateValid(runtime->state) == 0U)) ? 1 : ((
                        (SafetyRuntime_IsActionValid(runtime->pending_action) == 0U)) ? 1 : 0))) != 0)) ? 1 : ((((
                    ((
                        (SafetyFixedFrequency_IsDirectionValid(runtime->motion_direction) == 0U)) ? 1 : ((((
                        ((
                            (SafetyFixedFrequency_IsDirectionValid(runtime->pending_direction) == 0U)) ? 1 : ((
                            (SafetyRuntime_IsStopPurposeValid(runtime->stop_purpose) == 0U)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : ((((
                ((((
                    ((
                        (SafetyRuntime_IsFaultReasonValid(runtime->fault_reason) == 0U)) ? 1 : ((((
                        (((runtime->time_initialized > 1U)) ? 1 : (((runtime->config_valid > 1U)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : ((((
                    ((
                        (runtime->sensor_active > 1U)) ? 1 : ((((
                        ((
                            (runtime->result_published > 1U)) ? 1 : ((
                            (runtime->result_invalidation_required > 1U)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : ((((
            ((((
                ((((
                    (((runtime->cancel_requested > 1U)) ? 1 : (((runtime->sample_observed > 1U)) ? 1 : 0))) != 0)) ? 1 : ((((
                    ((
                        (runtime->sample_barrier_valid > 1U)) ? 1 : ((((
                        ((
                            (runtime->last_action_id == UINT32_MAX)) ? 1 : ((
                            (runtime->last_action_id_inverse != (~runtime->last_action_id))) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : ((((
                ((((
                    ((
                        (runtime->runtime_state_crc32c !=
                         SafetyRuntime_CalculateStateCrc(runtime))) ? 1 : ((((
                        ((
                            (SafetyRuntime_IsFixedFrequencyStateValid(runtime) == 0U)) ? 1 : ((
                            (SafetyRuntime_IsPendingMetadataValid(runtime) == 0U)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : ((((
                    ((
                        (SafetyRuntime_IsSampleHistoryValid(runtime) == 0U)) ? 1 : ((((
                        ((
                            (SafetyRuntime_ArePhaseDeadlinesValid(runtime) == 0U)) ? 1 : ((
                            (SafetyRuntime_IsLifecycleValid(runtime) == 0U)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : 0))) {
        is_valid = 0U;
    }

    if ((runtime->time_initialized == 0U) &&
        ((runtime->state != SAFETY_RUNTIME_STATE_IDLE) ||
         (runtime->last_now_ms != 0ULL) ||
         (runtime->pending_started_ms != 0ULL) ||
         (runtime->pending_deadline_ms != 0ULL) ||
         (runtime->sample_wait_started_ms != 0ULL) ||
         (runtime->last_sample_origin_ms != 0ULL) ||
         (runtime->sample_deadline_ms != 0ULL) ||
         (runtime->result_search_started_ms != 0ULL) ||
         (runtime->result_deadline_ms != 0ULL) ||
         (runtime->sample_barrier_time_ms != 0ULL))) {
        is_valid = 0U;
    }

    if ((runtime->time_initialized != 0U) &&
        ((runtime->pending_started_ms > runtime->last_now_ms) ||
         (runtime->sample_wait_started_ms > runtime->last_now_ms) ||
         (runtime->last_sample_origin_ms > runtime->last_now_ms) ||
         (runtime->result_search_started_ms > runtime->last_now_ms) ||
         (runtime->sample_barrier_time_ms > runtime->last_now_ms))) {
        is_valid = 0U;
    }

    if ((runtime->state == SAFETY_RUNTIME_STATE_SEARCHING) &&
        (runtime->sensor_active != 0U) &&
        (runtime->sample_observed == 0U) &&
        (runtime->sample_wait_started_ms !=
         runtime->result_search_started_ms)) {
        is_valid = 0U;
    }

    if ((((runtime->result_published != 0U) ||
          (runtime->fixed_frequency_state.result_valid != 0U)) &&
         (runtime->result_invalidation_required == 0U)) ||
        (((runtime->pending_action ==
           SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) ||
          (runtime->pending_action ==
           SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE)) &&
         (runtime->result_invalidation_required == 0U))) {
        is_valid = 0U;
    }

    if (((runtime->result_published != 0U) &&
         (runtime->fixed_frequency_state.result_valid == 0U)) ||
        ((runtime->fixed_frequency_state.result_valid != 0U) &&
         (runtime->result_published == 0U) &&
         (runtime->pending_action !=
          SAFETY_RUNTIME_ACTION_RESULT_PUBLISH)) ||
        ((runtime->pending_action ==
          SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE) &&
         ((runtime->result_published != 0U) ||
          (runtime->fixed_frequency_state.stable_sample_count != 0U)))) {
        is_valid = 0U;
    }

    if ((runtime->result_invalidation_required != 0U) &&
        (runtime->result_published == 0U) &&
        (runtime->pending_action !=
         SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) &&
        (runtime->pending_action !=
         SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE)) {
        is_valid = 0U;
    }

    if ((runtime->motion_direction !=
         SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) &&
        (runtime->sensor_active == 0U)) {
        is_valid = 0U;
    }

    return is_valid;
}

/*
 * 函数用途：判断端口完成状态是否为调用方显式填写的定义值。
 * 调用场景：解释 ACTION_COMPLETED 载荷之前调用。
 * 关键约束：零值 UNSPECIFIED 和未知枚举都不得被解释为成功。
 */
static uint8_t SafetyRuntime_IsPortStatusValid(
    SafetyRuntimePortStatus port_status)
{
    uint8_t is_valid;

    switch (port_status) {
        case SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED:
        case SAFETY_RUNTIME_PORT_STATUS_FAILED:
        case SAFETY_RUNTIME_PORT_STATUS_UNKNOWN:
            is_valid = 1U;
            break;

        case SAFETY_RUNTIME_PORT_STATUS_UNSPECIFIED:
        default:
            is_valid = 0U;
            break;
    }

    return is_valid;
}

/*
 * 函数用途：逐字段确认启动配置载荷全部为规范零值。
 * 调用场景：事件类型不使用 start_config 时检查载荷隔离。
 * 关键约束：不得对结构体原始内存或填充字节使用 memcmp。
 */
static uint8_t SafetyRuntime_IsConfigZero(
    const SafetyRuntimeConfig *config)
{
    uint8_t is_zero = 0U;

    if ((config->fixed_frequency.target_frequency_hz_x1000 == 0U) &&
        (config->fixed_frequency.deadband_hz_x1000 == 0U) &&
        (config->fixed_frequency.min_speed_x100 == 0U) &&
        (config->fixed_frequency.max_speed_x100 == 0U) &&
        (config->fixed_frequency.error_full_scale_hz_x1000 == 0U) &&
        (config->fixed_frequency.stable_sample_count == 0U) &&
        (config->action_timeout_ms == 0U) &&
        (config->sample_timeout_ms == 0U) &&
        (config->result_timeout_ms == 0U) &&
        (config->maximum_sample_age_ms == 0U) &&
        (config->maximum_sample_counter_delta == 0U) &&
        (config->minimum_position_01mm == 0) &&
        (config->maximum_position_01mm == 0)) {
        is_zero = 1U;
    }

    return is_zero;
}

/*
 * 函数用途：逐字段确认样本载荷全部为规范零值。
 * 调用场景：事件类型不使用 sample 时检查载荷隔离。
 * 关键约束：带符号位置也必须为零，不能只检查质量标志。
 */
static uint8_t SafetyRuntime_IsSampleZero(
    const SafetyRuntimeSample *sample)
{
    uint8_t is_zero = 0U;

    if ((sample->frequency_hz_x1000 == 0U) &&
        (sample->sample_counter == 0U) &&
        (sample->data_age_ms == 0U) &&
        (sample->position_01mm == 0) &&
        (sample->quality_ok == 0U)) {
        is_zero = 1U;
    }

    return is_zero;
}

/*
 * 函数用途：确认事件中的动作回执三字段全部为规范零值。
 * 调用场景：事件类型不使用动作回执时检查载荷隔离。
 * 关键约束：端口状态零值只能是 UNSPECIFIED，不能与成功共用表示。
 */
static uint8_t SafetyRuntime_IsActionReceiptZero(
    const SafetyRuntimeEvent *event)
{
    uint8_t is_zero = 0U;

    if ((event->action_id == 0U) &&
        (event->action_type == SAFETY_RUNTIME_ACTION_NONE) &&
        (event->port_status ==
         SAFETY_RUNTIME_PORT_STATUS_UNSPECIFIED)) {
        is_zero = 1U;
    }

    return is_zero;
}

/*
 * 函数用途：确认事件中的运动事实载荷全部为规范零值。
 * 调用场景：非运动成功回执及其它事件检查载荷隔离。
 * 关键约束：停止方向是方向字段唯一允许的零值表示。
 */
static uint8_t SafetyRuntime_IsMotionPayloadZero(
    const SafetyRuntimeEvent *event)
{
    uint8_t is_zero = 0U;

    if ((event->confirmed_motion_direction ==
         SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) &&
        (event->confirmed_motion_speed_x100 == 0U) &&
        (event->motion_action_applied_at_ms == 0ULL) &&
        (event->motion_fact_captured_at_ms == 0ULL) &&
        (event->motion_action_applied_valid == 0U) &&
        (event->motion_fact_valid == 0U)) {
        is_zero = 1U;
    }

    return is_zero;
}

/*
 * 函数用途：按事件类型逐字段验证唯一允许解释的载荷形状。
 * 调用场景：Tick 在接受事件时基、检查超时或推进状态之前调用。
 * 关键约束：未使用字段必须为规范零值；运动事实只允许出现在显式成功的 MOVE/STOP 回执中。
 */
static uint8_t SafetyRuntime_IsEventCanonical(
    const SafetyRuntimeEvent *event)
{
    uint8_t is_canonical = 0U;
    uint8_t config_is_zero = SafetyRuntime_IsConfigZero(
        &event->start_config);
    uint8_t sample_is_zero = SafetyRuntime_IsSampleZero(&event->sample);
    uint8_t action_is_zero = SafetyRuntime_IsActionReceiptZero(event);
    uint8_t motion_is_zero = SafetyRuntime_IsMotionPayloadZero(event);

    switch (event->type) {
        case SAFETY_RUNTIME_EVENT_NONE:
        case SAFETY_RUNTIME_EVENT_CANCEL:
            if ((config_is_zero != 0U) &&
                (sample_is_zero != 0U) &&
                (action_is_zero != 0U) &&
                (event->external_fault_code == 0U) &&
                (motion_is_zero != 0U)) {
                is_canonical = 1U;
            }
            break;

        case SAFETY_RUNTIME_EVENT_START_ACCEPTED:
            if ((sample_is_zero != 0U) &&
                (action_is_zero != 0U) &&
                (event->external_fault_code == 0U) &&
                (motion_is_zero != 0U)) {
                is_canonical = 1U;
            }
            break;

        case SAFETY_RUNTIME_EVENT_SAMPLE_READY:
            if ((config_is_zero != 0U) &&
                (action_is_zero != 0U) &&
                (event->external_fault_code == 0U) &&
                (motion_is_zero != 0U)) {
                is_canonical = 1U;
            }
            break;

        case SAFETY_RUNTIME_EVENT_ACTION_COMPLETED:
            if ((config_is_zero != 0U) &&
                (sample_is_zero != 0U) &&
                (event->action_id != 0U) &&
                (SafetyRuntime_IsActionValid(event->action_type) != 0U) &&
                (event->action_type != SAFETY_RUNTIME_ACTION_NONE) &&
                (event->action_type !=
                 SAFETY_RUNTIME_ACTION_RESTORE_READY) &&
                (SafetyRuntime_IsPortStatusValid(event->port_status) != 0U) &&
                (event->external_fault_code == 0U) &&
                (SafetyFixedFrequency_IsDirectionValid(
                     event->confirmed_motion_direction) != 0U) &&
                (event->motion_action_applied_valid <= 1U) &&
                (event->motion_fact_valid <= 1U)) {
                if ((((event->action_type ==
                       SAFETY_RUNTIME_ACTION_MOTION_MOVE) ||
                      (event->action_type ==
                       SAFETY_RUNTIME_ACTION_MOTION_STOP)) &&
                     (event->port_status ==
                      SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED)) ||
                    (motion_is_zero != 0U)) {
                    is_canonical = 1U;
                }
            }
            break;

        case SAFETY_RUNTIME_EVENT_RESTORE_COMMITTED:
            if ((config_is_zero != 0U) &&
                (sample_is_zero != 0U) &&
                (event->action_id != 0U) &&
                (event->action_type == SAFETY_RUNTIME_ACTION_NONE) &&
                (event->port_status ==
                 SAFETY_RUNTIME_PORT_STATUS_UNSPECIFIED) &&
                (event->external_fault_code == 0U) &&
                (motion_is_zero != 0U)) {
                is_canonical = 1U;
            }
            break;

        case SAFETY_RUNTIME_EVENT_EXTERNAL_FAULT:
            if ((config_is_zero != 0U) &&
                (sample_is_zero != 0U) &&
                (action_is_zero != 0U) &&
                (motion_is_zero != 0U)) {
                is_canonical = 1U;
            }
            break;

        default: /* No action. */
            break;
    }

    return is_canonical;
}

/*
 * 函数用途：按固定小端顺序把一个 32 位字段并入 CRC32C。
 * 调用场景：配置和运行元数据规范化计算逐字段调用。
 * 关键约束：只处理明确字段值，不对结构体原始内存计算校验。
 */
static uint32_t SafetyRuntime_UpdateCrcU32(
    uint32_t crc,
    uint32_t value)
{
    uint32_t current_crc = crc;
    current_crc = SensorSafeCrc32c_UpdateByte(
        current_crc,
        (uint8_t)(value & 0xFFU));
    current_crc = SensorSafeCrc32c_UpdateByte(
        current_crc,
        (uint8_t)((value >> 8U) & 0xFFU));
    current_crc = SensorSafeCrc32c_UpdateByte(
        current_crc,
        (uint8_t)((value >> 16U) & 0xFFU));
    current_crc = SensorSafeCrc32c_UpdateByte(
        current_crc,
        (uint8_t)(value >> 24U));
    return current_crc;
}

/*
 * 函数用途：按固定小端顺序把一个 64 位时刻字段并入 CRC32C。
 * 调用场景：运行元数据规范化计算逐字段调用。
 * 关键约束：拆成两个 uint32_t，禁止读取结构体表示或依赖处理器端序。
 */
static uint32_t SafetyRuntime_UpdateCrcU64(
    uint32_t crc,
    uint64_t value)
{
    uint32_t current_crc = crc;
    current_crc = SafetyRuntime_UpdateCrcU32(current_crc, (uint32_t)value);
    current_crc = SafetyRuntime_UpdateCrcU32(current_crc, (uint32_t)(value >> 32U));
    return current_crc;
}

/*
 * 函数用途：对运行核实际消费的全部冻结配置字段计算规范化 CRC32C。
 * 调用场景：START_ACCEPTED 保存基准值，之后每个活动 Tick 重新计算比对。
 * 关键约束：字段顺序固定，带符号位置按二进制补码转换为 uint32_t 后编码。
 */
static uint32_t SafetyRuntime_CalculateConfigCrc(
    const SafetyRuntimeConfig *config)
{
    uint32_t crc = UINT32_MAX;

    crc = SafetyRuntime_UpdateCrcU32(
        crc,
        config->fixed_frequency.target_frequency_hz_x1000);
    crc = SafetyRuntime_UpdateCrcU32(
        crc,
        config->fixed_frequency.deadband_hz_x1000);
    crc = SafetyRuntime_UpdateCrcU32(
        crc,
        config->fixed_frequency.min_speed_x100);
    crc = SafetyRuntime_UpdateCrcU32(
        crc,
        config->fixed_frequency.max_speed_x100);
    crc = SafetyRuntime_UpdateCrcU32(
        crc,
        config->fixed_frequency.error_full_scale_hz_x1000);
    crc = SafetyRuntime_UpdateCrcU32(
        crc,
        config->fixed_frequency.stable_sample_count);
    crc = SafetyRuntime_UpdateCrcU32(crc, config->action_timeout_ms);
    crc = SafetyRuntime_UpdateCrcU32(crc, config->sample_timeout_ms);
    crc = SafetyRuntime_UpdateCrcU32(crc, config->result_timeout_ms);
    crc = SafetyRuntime_UpdateCrcU32(
        crc,
        config->maximum_sample_age_ms);
    crc = SafetyRuntime_UpdateCrcU32(
        crc,
        config->maximum_sample_counter_delta);
    crc = SafetyRuntime_UpdateCrcU32(
        crc,
        (uint32_t)config->minimum_position_01mm);
    crc = SafetyRuntime_UpdateCrcU32(
        crc,
        (uint32_t)config->maximum_position_01mm);

    return crc ^ UINT32_MAX;
}

/*
 * 函数用途：对 Tick 间保存的运行元数据计算规范化 CRC32C。
 * 调用场景：入口先验比较和出口封印；配置由独立 frozen CRC 保护。
 * 关键约束：不读取 padding，不包含本字段；动作号同时受反码和本 CRC 保护。
 */
static uint32_t SafetyRuntime_CalculateStateCrc(
    const SafetyRuntime *runtime)
{
    uint32_t crc = UINT32_MAX;

    crc = SafetyRuntime_UpdateCrcU32(
        crc,
        SAFETY_RUNTIME_STATE_CRC_DOMAIN);
    crc = SafetyRuntime_UpdateCrcU32(
        crc,
        runtime->fixed_frequency_state.last_sample_counter);
    crc = SafetyRuntime_UpdateCrcU32(
        crc,
        runtime->fixed_frequency_state.stable_sample_count);
    crc = SafetyRuntime_UpdateCrcU32(
        crc,
        (uint32_t)runtime->fixed_frequency_state.sample_seen);
    crc = SafetyRuntime_UpdateCrcU32(
        crc,
        (uint32_t)runtime->fixed_frequency_state.result_valid);
    crc = SafetyRuntime_UpdateCrcU32(crc, (uint32_t)runtime->state);
    crc = SafetyRuntime_UpdateCrcU32(crc, (uint32_t)runtime->fault_reason);
    crc = SafetyRuntime_UpdateCrcU32(crc, (uint32_t)runtime->pending_action);
    crc = SafetyRuntime_UpdateCrcU32(crc, (uint32_t)runtime->motion_direction);
    crc = SafetyRuntime_UpdateCrcU32(crc, (uint32_t)runtime->pending_direction);
    crc = SafetyRuntime_UpdateCrcU32(crc, (uint32_t)runtime->stop_purpose);
    crc = SafetyRuntime_UpdateCrcU64(crc, runtime->last_now_ms);
    crc = SafetyRuntime_UpdateCrcU64(crc, runtime->pending_started_ms);
    crc = SafetyRuntime_UpdateCrcU64(crc, runtime->pending_deadline_ms);
    crc = SafetyRuntime_UpdateCrcU64(crc, runtime->sample_wait_started_ms);
    crc = SafetyRuntime_UpdateCrcU64(crc, runtime->last_sample_origin_ms);
    crc = SafetyRuntime_UpdateCrcU64(crc, runtime->sample_deadline_ms);
    crc = SafetyRuntime_UpdateCrcU64(crc, runtime->result_search_started_ms);
    crc = SafetyRuntime_UpdateCrcU64(crc, runtime->result_deadline_ms);
    crc = SafetyRuntime_UpdateCrcU64(crc, runtime->sample_barrier_time_ms);
    crc = SafetyRuntime_UpdateCrcU32(crc, runtime->last_action_id);
    crc = SafetyRuntime_UpdateCrcU32(crc, runtime->pending_action_id);
    crc = SafetyRuntime_UpdateCrcU32(crc, runtime->pending_timeout_ms);
    crc = SafetyRuntime_UpdateCrcU32(crc, runtime->pending_speed_x100);
    crc = SafetyRuntime_UpdateCrcU32(
        crc,
        runtime->last_observed_sample_counter);
    crc = SafetyRuntime_UpdateCrcU32(crc, runtime->sample_barrier_counter);
    crc = SafetyRuntime_UpdateCrcU32(crc, runtime->external_fault_code);
    crc = SafetyRuntime_UpdateCrcU32(crc, runtime->frozen_config_crc32c);
    crc = SafetyRuntime_UpdateCrcU32(crc, runtime->last_action_id_inverse);
    crc = SafetyRuntime_UpdateCrcU32(crc, (uint32_t)runtime->time_initialized);
    crc = SafetyRuntime_UpdateCrcU32(crc, (uint32_t)runtime->config_valid);
    crc = SafetyRuntime_UpdateCrcU32(crc, (uint32_t)runtime->sensor_active);
    crc = SafetyRuntime_UpdateCrcU32(crc, (uint32_t)runtime->result_published);
    crc = SafetyRuntime_UpdateCrcU32(
        crc,
        (uint32_t)runtime->result_invalidation_required);
    crc = SafetyRuntime_UpdateCrcU32(crc, (uint32_t)runtime->cancel_requested);
    crc = SafetyRuntime_UpdateCrcU32(crc, (uint32_t)runtime->sample_observed);
    crc = SafetyRuntime_UpdateCrcU32(
        crc,
        (uint32_t)runtime->sample_barrier_valid);

    return crc ^ UINT32_MAX;
}

#if defined(SAFETY_RUNTIME_VALIDATION_HOOKS)
/*
 * 函数用途：为主机验证人工构造的运行对象重算规范化完整性值。
 * 调用场景：仅由候选故障注入测试在编译期显式开启后调用。
 * 关键约束：不修复任何字段或语义关系，产品构建不得定义验证宏。
 */
void SafetyRuntime_ValidationSeal(SafetyRuntime *runtime)
{
    if (runtime != NULL) {
        runtime->runtime_state_crc32c =
            SafetyRuntime_CalculateStateCrc(runtime);
    }
}
#endif

/*
 * 函数用途：判断当前归一化事件时刻是否仍位于冻结截止时间之前。
 * 调用场景：待决动作、样本流和结果搜索的半开时间窗检查。
 * 关键约束：事件接口只有一个可信时刻，因此以同一值同时代表捕获和提交时刻；等于截止时间即失败。
 */
static uint8_t SafetyRuntime_IsBeforeDeadline(
    uint64_t now_ms,
    uint64_t deadline_ms)
{
    return SafetyDeadline_BothTimesAreBefore(
        now_ms,
        now_ms,
        deadline_ms);
}

/*
 * 函数用途：分配非零且非保留值的动作编号并记录唯一待决动作。
 * 调用场景：运行核决定启动、运动、结果、退出或 TRIP 动作时调用。
 * 关键约束：UINT32_MAX 专用于 TRIP；编号耗尽或截止时间加法溢出均返回精确故障且不修改运行对象。
 */
static SafetyRuntimeFaultReason SafetyRuntime_IssueAction(
    SafetyRuntime *runtime,
    SafetyRuntimeActionType action_type,
    uint64_t now_ms,
    SafetyRuntimeAction *action)
{
    uint32_t next_action_id;
    uint64_t pending_deadline_ms;

    if ((action_type == SAFETY_RUNTIME_ACTION_NONE) ||
        (action_type == SAFETY_RUNTIME_ACTION_TRIP)) {
        return SAFETY_RUNTIME_FAULT_INVALID_STATE;
    }
    if (runtime->last_action_id >= (UINT32_MAX - 1U)) {
        return SAFETY_RUNTIME_FAULT_ACTION_ID_EXHAUSTED;
    }
    if (SafetyDeadline_Calculate(
            now_ms,
            (uint64_t)runtime->config.action_timeout_ms,
            &pending_deadline_ms) != SAFETY_DEADLINE_RESULT_OK) {
        return SAFETY_RUNTIME_FAULT_DEADLINE_OVERFLOW;
    }

    next_action_id = runtime->last_action_id + 1U;
    runtime->last_action_id = next_action_id;
    runtime->last_action_id_inverse = ~next_action_id;
    runtime->pending_action_id = next_action_id;
    runtime->pending_action = action_type;
    runtime->pending_started_ms = now_ms;
    runtime->pending_deadline_ms = pending_deadline_ms;
    runtime->pending_timeout_ms = runtime->config.action_timeout_ms;

    action->type = action_type;
    action->action_id = next_action_id;
    if (action_type == SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) {
        runtime->result_invalidation_required = 1U;
    }

    return SAFETY_RUNTIME_FAULT_NONE;
}

/*
 * 函数用途：清除已经由匹配成功回执完成的待决动作记录。
 * 调用场景：正常动作回执和 RESTORE_COMMITTED 验收后调用。
 * 关键约束：只清理调度元数据，不自行改变传感器、运动或结果状态。
 */
static void SafetyRuntime_ClearPendingAction(SafetyRuntime *runtime)
{
    runtime->pending_action = SAFETY_RUNTIME_ACTION_NONE;
    runtime->pending_action_id = 0U;
    runtime->pending_timeout_ms = 0U;
    runtime->pending_started_ms = 0ULL;
    runtime->pending_deadline_ms = 0ULL;
    runtime->pending_speed_x100 = 0U;
    runtime->pending_direction =
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
}

/*
 * 函数用途：在动作确认点记录最新已观察样本作为重算屏障。
 * 调用场景：运动启停、结果发布或结果失效成功完成后调用。
 * 关键约束：屏障后的首个严格更新样本才允许再次推进控制算法。
 */
static void SafetyRuntime_SetSampleBarrier(
    SafetyRuntime *runtime,
    uint64_t completed_at_ms)
{
    runtime->sample_barrier_time_ms = completed_at_ms;
    runtime->sample_barrier_valid = 1U;
    if (runtime->sample_observed != 0U) {
        runtime->sample_barrier_counter =
            runtime->last_observed_sample_counter;
    } else {
        runtime->sample_barrier_counter = 0U;
    }
}

/*
 * 函数用途：清除仅在搜索或跟踪阶段有效的样本与结果截止时间。
 * 调用场景：阶段结束、故障收容或会话复位时撤销旧期限。
 * 关键约束：只清除阶段期限，不修改样本屏障、首故障或外部资源状态。
 */
static void SafetyRuntime_ClearPhaseDeadlines(SafetyRuntime *runtime)
{
    runtime->sample_deadline_ms = 0ULL;
    runtime->result_search_started_ms = 0ULL;
    runtime->result_deadline_ms = 0ULL;
}

/*
 * 函数用途：使用保留编号输出复合失败关闭 TRIP 并记录其待决回执。
 * 调用场景：首次进入故障或故障锁定期间重试 TRIP 时调用。
 * 关键约束：TRIP 恒用 UINT32_MAX，不消耗普通编号且重试不得更换编号。
 */
static void SafetyRuntime_EmitTrip(
    SafetyRuntime *runtime,
    uint64_t now_ms,
    SafetyRuntimeAction *action)
{
    uint64_t pending_deadline_ms;

    if (SafetyDeadline_Calculate(
            now_ms,
            (uint64_t)SAFETY_RUNTIME_TRIP_RETRY_TIMEOUT_MS,
            &pending_deadline_ms) != SAFETY_DEADLINE_RESULT_OK) {
        pending_deadline_ms = 0ULL;
    }

    runtime->result_invalidation_required = 0U;
    runtime->pending_action = SAFETY_RUNTIME_ACTION_TRIP;
    runtime->pending_action_id = UINT32_MAX;
    runtime->pending_started_ms = now_ms;
    runtime->pending_deadline_ms = pending_deadline_ms;
    runtime->pending_timeout_ms = SAFETY_RUNTIME_TRIP_RETRY_TIMEOUT_MS;

    action->type = SAFETY_RUNTIME_ACTION_TRIP;
    action->action_id = UINT32_MAX;
    action->fault_reason = runtime->fault_reason;
    action->external_fault_code = runtime->external_fault_code;
}

/*
 * 函数用途：同步撤销运行核内部的结果有效状态和稳定链。
 * 调用场景：取消、结果失效回执和故障锁定路径。
 * 关键约束：不清除外部门失效义务，该义务只能由失效回执或复合 TRIP 清除。
 */
static void SafetyRuntime_RevokeInternalResult(SafetyRuntime *runtime)
{
    runtime->result_published = 0U;
    runtime->fixed_frequency_state.result_valid = 0U;
    runtime->fixed_frequency_state.stable_sample_count = 0U;
}

/*
 * 函数用途：锁定首个故障并用唯一动作请求复合失败关闭端口。
 * 调用场景：任何运行不变量、时限、样本、算法或端口异常路径。
 * 关键约束：立即撤销内部结果有效态，清除原待决动作后只产生复合 TRIP，不提供软件自恢复。
 */
static SafetyRuntimeResult SafetyRuntime_EnterFault(
    SafetyRuntime *runtime,
    SafetyRuntimeFaultReason fault_reason,
    uint64_t now_ms,
    SafetyRuntimeAction *action)
{
    if (runtime->state != SAFETY_RUNTIME_STATE_FAULT_LOCKED) {
        runtime->fault_reason = fault_reason;
    } else if (runtime->fault_reason == SAFETY_RUNTIME_FAULT_NONE) {
        runtime->fault_reason = fault_reason;
    } else { /* No action. */ }

    runtime->state = SAFETY_RUNTIME_STATE_FAULT_LOCKED;
    runtime->cancel_requested = 0U;
    SafetyRuntime_RevokeInternalResult(runtime);
    SafetyRuntime_ClearPhaseDeadlines(runtime);
    runtime->stop_purpose = SAFETY_RUNTIME_STOP_PURPOSE_NONE;
    SafetyRuntime_ClearPendingAction(runtime);
    SafetyRuntime_EmitTrip(runtime, now_ms, action);

    return SAFETY_RUNTIME_RESULT_FAULT_LOCKED;
}

/*
 * 函数用途：对下一运行对象执行语义后验、失败关闭并写入规范化 CRC32C。
 * 调用场景：SafetyRuntime_Tick 的每个返回路径统一调用。
 * 关键约束：非法 next-state 不得暴露一个 Tick；TRIP 输出必须清除旧动作载荷。
 */
static SafetyRuntimeResult SafetyRuntime_FinalizeTick(
    SafetyRuntime *runtime,
    uint64_t now_ms,
    SafetyRuntimeResult result,
    SafetyRuntimeAction *action,
    SafetyRuntime *next_runtime,
    SafetyRuntimeTickObservation *observation)
{
    SafetyRuntimeResult local_result = result;
    runtime->runtime_state_crc32c = SafetyRuntime_CalculateStateCrc(runtime);
    if (SafetyRuntime_IsRuntimeValid(runtime) == 0U) {
        if (observation != NULL) {
            SafetyRuntime_ClearObservation(observation);
        }
        SafetyRuntime_ResetCorruptState(runtime, now_ms);
        SafetyRuntime_ClearAction(action);
        local_result = SafetyRuntime_EnterFault(
            runtime,
            SAFETY_RUNTIME_FAULT_INVALID_STATE,
            now_ms,
            action);
        runtime->runtime_state_crc32c =
            SafetyRuntime_CalculateStateCrc(runtime);
    }
    if ((local_result != SAFETY_RUNTIME_RESULT_OK) && (observation != NULL)) {
        SafetyRuntime_ClearObservation(observation);
    }

    *next_runtime = *runtime;
    return local_result;
}

/*
 * 函数用途：在故障锁定期间重发唯一允许的复合 TRIP 动作。
 * 调用场景：TRIP 回执失败、未知、错配或等待超时时调用。
 * 关键约束：保留首个故障原因，不产生恢复、运动或结果动作。
 */
static SafetyRuntimeResult SafetyRuntime_RetryTrip(
    SafetyRuntime *runtime,
    uint64_t now_ms,
    SafetyRuntimeAction *action)
{
    SafetyRuntime_ClearPendingAction(runtime);
    SafetyRuntime_EmitTrip(runtime, now_ms, action);

    return SAFETY_RUNTIME_RESULT_FAULT_LOCKED;
}

/*
 * 函数用途：按“结果失效、停机、停传感器、允许恢复”的顺序安排取消动作。
 * 调用场景：收到 CANCEL 或取消期间任一动作成功回执后调用。
 * 关键约束：已有待决动作时不越过回执；每次调用最多发出一个新动作。
 */
static SafetyRuntimeResult SafetyRuntime_ScheduleCancellation(
    SafetyRuntime *runtime,
    uint64_t now_ms,
    SafetyRuntimeAction *action)
{
    SafetyRuntimeFaultReason issue_fault = SAFETY_RUNTIME_FAULT_NONE;

    runtime->state = SAFETY_RUNTIME_STATE_EXITING;
    runtime->cancel_requested = 1U;
    SafetyRuntime_RevokeInternalResult(runtime);
    SafetyRuntime_ClearPhaseDeadlines(runtime);

    /* 内部结果立即失效；已下发的发布、回退、运动或停流仍须验收原回执。
     * 保留动作编号和原截止，避免迟到发布越过回退，也避免重复取消延长清理。 */
    if (runtime->pending_action != SAFETY_RUNTIME_ACTION_NONE) {
        if (runtime->pending_action ==
            SAFETY_RUNTIME_ACTION_MOTION_STOP) {
            runtime->stop_purpose = SAFETY_RUNTIME_STOP_PURPOSE_CANCEL;
        }
        return SAFETY_RUNTIME_RESULT_OK;
    }

    if (runtime->result_invalidation_required != 0U) {
        issue_fault = SafetyRuntime_IssueAction(
            runtime,
            SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE,
            now_ms,
            action);
    } else if (runtime->motion_direction !=
               SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) {
        runtime->stop_purpose = SAFETY_RUNTIME_STOP_PURPOSE_CANCEL;
        issue_fault = SafetyRuntime_IssueAction(
            runtime,
            SAFETY_RUNTIME_ACTION_MOTION_STOP,
            now_ms,
            action);
    } else if (runtime->sensor_active != 0U) {
        issue_fault = SafetyRuntime_IssueAction(
            runtime,
            SAFETY_RUNTIME_ACTION_SENSOR_STOP,
            now_ms,
            action);
    } else {
        issue_fault = SafetyRuntime_IssueAction(
            runtime,
            SAFETY_RUNTIME_ACTION_RESTORE_READY,
            now_ms,
            action);
    }

    if (issue_fault != SAFETY_RUNTIME_FAULT_NONE) {
        return SafetyRuntime_EnterFault(
            runtime,
            issue_fault,
            now_ms,
            action);
    }

    return SAFETY_RUNTIME_RESULT_OK;
}

/*
 * 函数用途：验收样本完整性、年龄、位置和计数器前向关系并保存最新观察点。
 * 调用场景：所有非故障状态收到 SAMPLE_READY 时，在决定是否运行算法前调用。
 * 关键约束：重复样本不刷新看门狗；新样本先建立并校验下一绝对截止时间，再提交观察历史。
 */
static SafetyRuntimeSampleObservation SafetyRuntime_ObserveSample(
    SafetyRuntime *runtime,
    const SafetyRuntimeSample *sample,
    uint64_t now_ms)
{
    uint32_t sample_counter_delta;
    uint64_t sample_deadline_ms = 0ULL;
    uint64_t sample_origin_ms;

    if ((runtime->config_valid == 0U) ||
        (runtime->sensor_active == 0U) ||
        (sample->quality_ok != 1U) ||
        (sample->frequency_hz_x1000 == 0U) ||
        (sample->sample_counter == 0U) ||
        (sample->sample_counter == UINT32_MAX) ||
        (sample->data_age_ms > runtime->config.maximum_sample_age_ms) ||
        ((uint64_t)sample->data_age_ms > now_ms) ||
        (sample->position_01mm < runtime->config.minimum_position_01mm) ||
        (sample->position_01mm > runtime->config.maximum_position_01mm)) {
        return SAFETY_RUNTIME_SAMPLE_INVALID;
    }

    sample_origin_ms = now_ms - (uint64_t)sample->data_age_ms;
    if (runtime->sample_observed != 0U) {
        if (sample->sample_counter ==
            runtime->last_observed_sample_counter) {
            return SAFETY_RUNTIME_SAMPLE_DUPLICATE;
        }
        if ((sample->sample_counter <
             runtime->last_observed_sample_counter) ||
            (sample_origin_ms < runtime->last_sample_origin_ms)) {
            return SAFETY_RUNTIME_SAMPLE_INVALID;
        }
        sample_counter_delta = sample->sample_counter -
                               runtime->last_observed_sample_counter;
        if (sample_counter_delta >
            runtime->config.maximum_sample_counter_delta) {
            return SAFETY_RUNTIME_SAMPLE_INVALID;
        }
    }

    if ((runtime->state == SAFETY_RUNTIME_STATE_SEARCHING) ||
        (runtime->state == SAFETY_RUNTIME_STATE_TRACKING) ||
        (runtime->state ==
         SAFETY_RUNTIME_STATE_STOPPING_FOR_REVERSAL) ||
        (runtime->state ==
         SAFETY_RUNTIME_STATE_STOPPING_FOR_STABILITY)) {
        if (SafetyDeadline_Calculate(
                sample_origin_ms,
                (uint64_t)runtime->config.sample_timeout_ms,
                &sample_deadline_ms) != SAFETY_DEADLINE_RESULT_OK) {
            return SAFETY_RUNTIME_SAMPLE_TIME_ARITHMETIC;
        }
        if (SafetyDeadline_BothTimesAreBefore(
                sample_origin_ms,
                now_ms,
                sample_deadline_ms) == 0U) {
            return SAFETY_RUNTIME_SAMPLE_EXPIRED;
        }
    }

    runtime->sample_observed = 1U;
    runtime->last_observed_sample_counter = sample->sample_counter;
    runtime->last_sample_origin_ms = sample_origin_ms;
    if ((runtime->state == SAFETY_RUNTIME_STATE_SEARCHING) ||
        (runtime->state == SAFETY_RUNTIME_STATE_TRACKING) ||
        (runtime->state ==
         SAFETY_RUNTIME_STATE_STOPPING_FOR_REVERSAL) ||
        (runtime->state ==
         SAFETY_RUNTIME_STATE_STOPPING_FOR_STABILITY)) {
        runtime->sample_deadline_ms = sample_deadline_ms;
    }

    return SAFETY_RUNTIME_SAMPLE_NEW;
}

/*
 * 函数用途：把一个严格更新样本交给定频算法并映射为单个受控动作。
 * 调用场景：搜索或跟踪状态、无待决动作且样本已通过观察校验时调用。
 * 关键约束：已发布结果离带时先失效；死区内每个新样本刷新发布；换向和死区停机只先发停机动作。
 */
static SafetyRuntimeResult SafetyRuntime_ProcessControlSample(
    SafetyRuntime *runtime,
    const SafetyRuntimeSample *sample,
    uint64_t now_ms,
    SafetyRuntimeAction *action,
    SafetyRuntimeTickObservation *observation)
{
    SafetyFixedFrequencyInput control_input;
    SafetyFixedFrequencyTransition control_transition;
    SafetyFixedFrequencyResult control_result;
    SafetyRuntimeFaultReason issue_fault;

    if (runtime->sample_barrier_valid != 0U) {
        if (((runtime->sample_barrier_counter != 0U) &&
             (sample->sample_counter <=
              runtime->sample_barrier_counter)) ||
            (runtime->last_sample_origin_ms <=
             runtime->sample_barrier_time_ms)) {
            return SafetyRuntime_EnterFault(
                runtime,
                SAFETY_RUNTIME_FAULT_INVALID_SAMPLE,
                now_ms,
                action);
        }
        runtime->sample_barrier_valid = 0U;
    }

    control_input.current_frequency_hz_x1000 =
        sample->frequency_hz_x1000;
    control_input.sample_counter = sample->sample_counter;
    control_input.active_direction = runtime->motion_direction;
    control_result = SafetyFixedFrequency_Step(
        &runtime->config.fixed_frequency,
        &control_input,
        &runtime->fixed_frequency_state,
        &control_transition);
    if (control_result != SAFETY_FIXED_FREQUENCY_RESULT_OK) {
        return SafetyRuntime_EnterFault(
            runtime,
            SAFETY_RUNTIME_FAULT_CONTROL_FAILURE,
            now_ms,
            action);
    }

    if (observation != NULL) {
        observation->transition = control_transition;
        observation->transition_valid = 1U;
        observation->reserved_zero = 0U;
    }

    runtime->fixed_frequency_state = control_transition.next_state;

    /* 已发布值离开死区时，当前 Tick 只撤销结果，禁止同时下发运动。 */
    if ((runtime->result_published != 0U) &&
        (control_transition.control.result_valid == 0U)) {
        issue_fault = SafetyRuntime_IssueAction(
            runtime,
            SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE,
            now_ms,
            action);
        if (issue_fault != SAFETY_RUNTIME_FAULT_NONE) {
            return SafetyRuntime_EnterFault(
                runtime,
                issue_fault,
                now_ms,
                action);
        }
        SafetyRuntime_RevokeInternalResult(runtime);
        return SAFETY_RUNTIME_RESULT_OK;
    }

    if (control_transition.control.action ==
        SAFETY_FIXED_FREQUENCY_ACTION_STOP) {
        if (control_transition.control.inside_deadband != 0U) {
            runtime->state =
                SAFETY_RUNTIME_STATE_STOPPING_FOR_STABILITY;
            runtime->stop_purpose =
                SAFETY_RUNTIME_STOP_PURPOSE_CONTROL_STABILITY;
        } else {
            runtime->state =
                SAFETY_RUNTIME_STATE_STOPPING_FOR_REVERSAL;
            runtime->stop_purpose =
                SAFETY_RUNTIME_STOP_PURPOSE_CONTROL_REVERSAL;
        }
        issue_fault = SafetyRuntime_IssueAction(
            runtime,
            SAFETY_RUNTIME_ACTION_MOTION_STOP,
            now_ms,
            action);
        if (issue_fault != SAFETY_RUNTIME_FAULT_NONE) {
            return SafetyRuntime_EnterFault(
                runtime,
                issue_fault,
                now_ms,
                action);
        }
    } else if (control_transition.control.action ==
               SAFETY_FIXED_FREQUENCY_ACTION_MOVE) {
        if (((control_transition.control.desired_direction ==
              SAFETY_FIXED_FREQUENCY_DIRECTION_UP) &&
             (sample->position_01mm >=
              runtime->config.maximum_position_01mm)) ||
            ((control_transition.control.desired_direction ==
              SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN) &&
             (sample->position_01mm <=
              runtime->config.minimum_position_01mm))) {
            return SafetyRuntime_EnterFault(
                runtime,
                SAFETY_RUNTIME_FAULT_POSITION_LIMIT,
                now_ms,
                action);
        }
        runtime->pending_direction =
            control_transition.control.desired_direction;
        runtime->pending_speed_x100 =
            control_transition.control.requested_speed_x100;
        issue_fault = SafetyRuntime_IssueAction(
            runtime,
            SAFETY_RUNTIME_ACTION_MOTION_MOVE,
            now_ms,
            action);
        if (issue_fault != SAFETY_RUNTIME_FAULT_NONE) {
            return SafetyRuntime_EnterFault(
                runtime,
                issue_fault,
                now_ms,
                action);
        }
        action->direction = control_transition.control.desired_direction;
        action->speed_x100 =
            control_transition.control.requested_speed_x100;
    } else if (control_transition.control.result_valid != 0U) {
        issue_fault = SafetyRuntime_IssueAction(
            runtime,
            SAFETY_RUNTIME_ACTION_RESULT_PUBLISH,
            now_ms,
            action);
        if (issue_fault != SAFETY_RUNTIME_FAULT_NONE) {
            return SafetyRuntime_EnterFault(
                runtime,
                issue_fault,
                now_ms,
                action);
        }
        action->frequency_hz_x1000 = sample->frequency_hz_x1000;
        action->sample_counter = sample->sample_counter;
        action->position_01mm = sample->position_01mm;
    } else {
        /* 本轮样本只推进稳定计数，不需要外部动作。 */
    }

    return SAFETY_RUNTIME_RESULT_OK;
}

/*
 * 函数用途：消费一个样本事件并在允许时推进定频搜索或跟踪。
 * 调用场景：非故障状态收到 SAMPLE_READY 时调用。
 * 关键约束：待决动作期间只观察样本；重复样本不推进算法也不刷新时限。
 */
static SafetyRuntimeResult SafetyRuntime_HandleSample(
    SafetyRuntime *runtime,
    const SafetyRuntimeSample *sample,
    uint64_t now_ms,
    SafetyRuntimeAction *action,
    SafetyRuntimeTickObservation *tick_observation)
{
    SafetyRuntimeSampleObservation sample_observation =
        SafetyRuntime_ObserveSample(runtime, sample, now_ms);

    if (sample_observation == SAFETY_RUNTIME_SAMPLE_INVALID) {
        return SafetyRuntime_EnterFault(
            runtime,
            SAFETY_RUNTIME_FAULT_INVALID_SAMPLE,
            now_ms,
            action);
    }

    if (sample_observation == SAFETY_RUNTIME_SAMPLE_EXPIRED) {
        return SafetyRuntime_EnterFault(
            runtime,
            SAFETY_RUNTIME_FAULT_SAMPLE_TIMEOUT,
            now_ms,
            action);
    }

    if (sample_observation == SAFETY_RUNTIME_SAMPLE_TIME_ARITHMETIC) {
        return SafetyRuntime_EnterFault(
            runtime,
            SAFETY_RUNTIME_FAULT_DEADLINE_OVERFLOW,
            now_ms,
            action);
    }

    if (sample_observation == SAFETY_RUNTIME_SAMPLE_DUPLICATE) {
        return SAFETY_RUNTIME_RESULT_OK;
    }

    if (runtime->pending_action ==
        SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) {
        return SafetyRuntime_EnterFault(
            runtime,
            SAFETY_RUNTIME_FAULT_INVALID_EVENT,
            now_ms,
            action);
    }

    if (runtime->pending_action != SAFETY_RUNTIME_ACTION_NONE) {
        return SAFETY_RUNTIME_RESULT_OK;
    }

    if ((runtime->state != SAFETY_RUNTIME_STATE_SEARCHING) &&
        (runtime->state != SAFETY_RUNTIME_STATE_TRACKING)) {
        return SafetyRuntime_EnterFault(
            runtime,
            SAFETY_RUNTIME_FAULT_INVALID_EVENT,
            now_ms,
            action);
    }

    return SafetyRuntime_ProcessControlSample(
        runtime,
        sample,
        now_ms,
        action,
        tick_observation);
}

/*
 * 函数用途：校验运动动作成功回执携带的实际方向、速度和采集时刻。
 * 调用场景：MOVE 或 STOP 的端口状态成功后、改变运行核运动状态前调用。
 * 关键约束：事实必须由端口明确标记有效，且采集时刻位于动作等待窗口内。
 */
static uint8_t SafetyRuntime_IsMotionFactValid(
    const SafetyRuntime *runtime,
    const SafetyRuntimeEvent *event)
{
    uint8_t is_valid = 1U;

    if ((event->motion_action_applied_valid != 1U) ||
        (event->motion_fact_valid != 1U) ||
        (event->motion_action_applied_at_ms <=
         runtime->pending_started_ms) ||
        (event->motion_fact_captured_at_ms <=
         event->motion_action_applied_at_ms) ||
        (event->motion_fact_captured_at_ms > event->now_ms)) {
        is_valid = 0U;
    } else if (runtime->pending_action ==
               SAFETY_RUNTIME_ACTION_MOTION_MOVE) {
        if ((event->confirmed_motion_direction !=
             runtime->pending_direction) ||
            (event->confirmed_motion_speed_x100 == 0U) ||
            (event->confirmed_motion_speed_x100 !=
             runtime->pending_speed_x100)) {
            is_valid = 0U;
        }
    } else if (runtime->pending_action ==
               SAFETY_RUNTIME_ACTION_MOTION_STOP) {
        if ((event->confirmed_motion_direction !=
             SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) ||
            (event->confirmed_motion_speed_x100 != 0U)) {
            is_valid = 0U;
        }
    } else {
        /* 非运动动作不消费运动事实。 */
    }

    return is_valid;
}

/*
 * 函数用途：消费匹配待决动作的成功或失败端口回执并安排后继状态。
 * 调用场景：非故障状态收到 ACTION_COMPLETED 时调用。
 * 关键约束：编号和类型必须同时匹配；运动成功还需物理事实，失败或未知回执直接进入 TRIP。
 */
static SafetyRuntimeResult SafetyRuntime_HandleActionCompleted(
    SafetyRuntime *runtime,
    const SafetyRuntimeEvent *event,
    SafetyRuntimeAction *action)
{
    bool return_after_switch = false;
    SafetyRuntimeResult completion_result = SAFETY_RUNTIME_RESULT_OK;
    SafetyRuntimeActionType completed_action;
    SafetyFixedFrequencyDirection completed_direction;
    SafetyRuntimeStopPurpose completed_stop_purpose;
    uint64_t completed_at_ms = event->now_ms;
    uint64_t result_deadline_ms;
    uint64_t sample_deadline_ms;

    if ((runtime->pending_action == SAFETY_RUNTIME_ACTION_NONE) ||
        (runtime->pending_action == SAFETY_RUNTIME_ACTION_RESTORE_READY) ||
        (event->action_id != runtime->pending_action_id) ||
        (event->action_type != runtime->pending_action)) {
        return SafetyRuntime_EnterFault(
            runtime,
            SAFETY_RUNTIME_FAULT_ACTION_MISMATCH,
            event->now_ms,
            action);
    }

    if (event->port_status == SAFETY_RUNTIME_PORT_STATUS_FAILED) {
        return SafetyRuntime_EnterFault(
            runtime,
            SAFETY_RUNTIME_FAULT_PORT_FAILED,
            event->now_ms,
            action);
    }
    if (event->port_status != SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED) {
        return SafetyRuntime_EnterFault(
            runtime,
            SAFETY_RUNTIME_FAULT_PORT_UNKNOWN,
            event->now_ms,
            action);
    }

    if (((runtime->pending_action == SAFETY_RUNTIME_ACTION_MOTION_MOVE) ||
         (runtime->pending_action == SAFETY_RUNTIME_ACTION_MOTION_STOP)) &&
        (SafetyRuntime_IsMotionFactValid(runtime, event) == 0U)) {
        return SafetyRuntime_EnterFault(
            runtime,
            SAFETY_RUNTIME_FAULT_MOTION_FACT_INVALID,
            event->now_ms,
            action);
    }

    completed_action = runtime->pending_action;
    completed_direction = runtime->pending_direction;
    completed_stop_purpose = runtime->stop_purpose;
    if ((completed_action == SAFETY_RUNTIME_ACTION_MOTION_MOVE) ||
        (completed_action == SAFETY_RUNTIME_ACTION_MOTION_STOP)) {
        completed_at_ms = event->motion_fact_captured_at_ms;
    }
    SafetyRuntime_ClearPendingAction(runtime);

    switch (completed_action) {
        case SAFETY_RUNTIME_ACTION_SENSOR_START:
            runtime->sensor_active = 1U;
            runtime->state = SAFETY_RUNTIME_STATE_SEARCHING;
            runtime->sample_wait_started_ms = event->now_ms;
            runtime->result_search_started_ms = event->now_ms;
            if (((
                    (SafetyDeadline_Calculate(
                                         event->now_ms,
                                         (uint64_t)runtime->config.sample_timeout_ms,
                                         &sample_deadline_ms) !=
                                     SAFETY_DEADLINE_RESULT_OK)) ? 1 : ((
                    (SafetyDeadline_Calculate(
                         event->now_ms,
                         (uint64_t)runtime->config.result_timeout_ms,
                         &result_deadline_ms) !=
                     SAFETY_DEADLINE_RESULT_OK)) ? 1 : 0))) {
                return SafetyRuntime_EnterFault(
                    runtime,
                    SAFETY_RUNTIME_FAULT_DEADLINE_OVERFLOW,
                    event->now_ms,
                    action);
            }
            runtime->sample_deadline_ms = sample_deadline_ms;
            runtime->result_deadline_ms = result_deadline_ms;
            SafetyRuntime_SetSampleBarrier(runtime, event->now_ms);
            break;

        case SAFETY_RUNTIME_ACTION_MOTION_MOVE:
            runtime->motion_direction = completed_direction;
            SafetyRuntime_SetSampleBarrier(runtime, completed_at_ms);
            break;

        case SAFETY_RUNTIME_ACTION_MOTION_STOP:
            runtime->motion_direction =
                SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
            if ((completed_stop_purpose ==
                 SAFETY_RUNTIME_STOP_PURPOSE_CONTROL_REVERSAL) ||
                (completed_stop_purpose ==
                 SAFETY_RUNTIME_STOP_PURPOSE_CONTROL_STABILITY)) {
                runtime->state = SAFETY_RUNTIME_STATE_SEARCHING;
            }
            runtime->stop_purpose = SAFETY_RUNTIME_STOP_PURPOSE_NONE;
            SafetyRuntime_SetSampleBarrier(runtime, completed_at_ms);
            break;

        case SAFETY_RUNTIME_ACTION_RESULT_PUBLISH:
            runtime->result_search_started_ms = 0ULL;
            runtime->result_deadline_ms = 0ULL;
            if (runtime->cancel_requested == 0U) {
                runtime->result_published = 1U;
                runtime->state = SAFETY_RUNTIME_STATE_TRACKING;
                SafetyRuntime_SetSampleBarrier(runtime, event->now_ms);
            } else {
                SafetyRuntime_RevokeInternalResult(runtime);
            }
            break;

        case SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE:
            SafetyRuntime_RevokeInternalResult(runtime);
            runtime->result_invalidation_required = 0U;
            SafetyRuntime_SetSampleBarrier(runtime, event->now_ms);
            if (runtime->cancel_requested == 0U) {
                runtime->state = SAFETY_RUNTIME_STATE_SEARCHING;
                runtime->result_search_started_ms = event->now_ms;
                if (SafetyDeadline_Calculate(
                        event->now_ms,
                        (uint64_t)runtime->config.result_timeout_ms,
                        &result_deadline_ms) !=
                    SAFETY_DEADLINE_RESULT_OK) {
                    return SafetyRuntime_EnterFault(
                        runtime,
                        SAFETY_RUNTIME_FAULT_DEADLINE_OVERFLOW,
                        event->now_ms,
                        action);
                }
                runtime->result_deadline_ms = result_deadline_ms;
            }
            break;

        case SAFETY_RUNTIME_ACTION_SENSOR_STOP:
            runtime->sensor_active = 0U;
            break;

        case SAFETY_RUNTIME_ACTION_NONE:
        case SAFETY_RUNTIME_ACTION_RESTORE_READY:
        case SAFETY_RUNTIME_ACTION_TRIP:
        default:
            completion_result = SafetyRuntime_EnterFault(
                runtime,
                SAFETY_RUNTIME_FAULT_INVALID_STATE,
                event->now_ms,
                action);
            return_after_switch = true;
            break;
    }

    /* 默认分支保持原无条件返回，不继续取消调度；不依赖EnterFault返回值。 */
    if (return_after_switch) {
        return completion_result;
    }
    if (runtime->cancel_requested != 0U) {
        return SafetyRuntime_ScheduleCancellation(
            runtime,
            event->now_ms,
            action);
    }

    return completion_result;
}

/*
 * 函数用途：在故障锁定态只验收 TRIP 回执或按需重发 TRIP。
 * 调用场景：Tick 完成时基校验后发现当前状态已经故障锁定。
 * 关键约束：任何事件都不得产生非 TRIP 动作；成功回执也不解除故障锁定。
 */
static SafetyRuntimeResult SafetyRuntime_HandleFaultLocked(
    SafetyRuntime *runtime,
    const SafetyRuntimeEvent *event,
    SafetyRuntimeAction *action)
{
    if ((runtime->pending_action == SAFETY_RUNTIME_ACTION_TRIP) &&
        (event->type == SAFETY_RUNTIME_EVENT_ACTION_COMPLETED)) {
        if ((event->action_id != runtime->pending_action_id) ||
            (event->action_type != SAFETY_RUNTIME_ACTION_TRIP) ||
            (event->port_status != SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED)) {
            return SafetyRuntime_RetryTrip(
                runtime,
                event->now_ms,
                action);
        }

        SafetyRuntime_ClearPendingAction(runtime);
        runtime->sensor_active = 0U;
        runtime->result_published = 0U;
        runtime->motion_direction =
            SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    }

    return SAFETY_RUNTIME_RESULT_FAULT_LOCKED;
}

/*
 * 函数用途：识别无可表示重试期限时仍可验收的匹配成功 TRIP 回执。
 * 调用场景：故障锁定态的 TRIP 重试期限加法溢出并保存零标记之后。
 * 关键约束：只放行同编号、同类型的显式成功回执；其它事件仍立即重发 TRIP。
 */
static uint8_t SafetyRuntime_IsOverflowTripCompletion(
    const SafetyRuntime *runtime,
    const SafetyRuntimeEvent *event)
{
    uint8_t is_completion = 0U;

    if ((runtime->state == SAFETY_RUNTIME_STATE_FAULT_LOCKED) &&
        (runtime->pending_action == SAFETY_RUNTIME_ACTION_TRIP) &&
        (runtime->pending_deadline_ms == 0ULL) &&
        (event->type == SAFETY_RUNTIME_EVENT_ACTION_COMPLETED) &&
        (event->action_id == runtime->pending_action_id) &&
        (event->action_type == SAFETY_RUNTIME_ACTION_TRIP) &&
        (event->port_status == SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED)) {
        is_completion = 1U;
    }

    return is_completion;
}

/*
 * 函数用途：清除已完成会话数据并保留单调时基和动作编号。
 * 调用场景：匹配 RESTORE_COMMITTED 后回到 IDLE 前调用。
 * 关键约束：旧配置、样本、结果和控制状态不得跨会话复用。
 */
static void SafetyRuntime_ResetSessionToIdle(SafetyRuntime *runtime)
{
    uint64_t last_now_ms = runtime->last_now_ms;
    uint32_t last_action_id = runtime->last_action_id;
    uint32_t last_action_id_inverse = runtime->last_action_id_inverse;
    uint8_t time_initialized = runtime->time_initialized;
    SafetyRuntime cleared_runtime = {0};

    cleared_runtime.state = SAFETY_RUNTIME_STATE_IDLE;
    cleared_runtime.motion_direction =
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    cleared_runtime.pending_direction =
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    cleared_runtime.stop_purpose = SAFETY_RUNTIME_STOP_PURPOSE_NONE;
    cleared_runtime.last_now_ms = last_now_ms;
    cleared_runtime.last_action_id = last_action_id;
    cleared_runtime.last_action_id_inverse = last_action_id_inverse;
    cleared_runtime.time_initialized = time_initialized;
    *runtime = cleared_runtime;
}

/*
 * 函数用途：把调用方提供的运行状态初始化为空闲且无历史动作的安全初态。
 * 调用场景：系统启动或完成受控复位后，在首次 Tick 前调用。
 * 关键约束：只写调用方对象，不访问全局状态，不执行任何外部动作。
 */
SafetyRuntimeResult SafetyRuntime_Init(SafetyRuntime *runtime)
{
    SafetyRuntime initial_runtime = {0};

    if (runtime == NULL) {
        return SAFETY_RUNTIME_RESULT_INVALID_ARGUMENT;
    }

    initial_runtime.state = SAFETY_RUNTIME_STATE_IDLE;
    initial_runtime.motion_direction =
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    initial_runtime.pending_direction =
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    initial_runtime.stop_purpose = SAFETY_RUNTIME_STOP_PURPOSE_NONE;
    initial_runtime.last_action_id_inverse = UINT32_MAX;
    initial_runtime.runtime_state_crc32c =
        SafetyRuntime_CalculateStateCrc(&initial_runtime);
    *runtime = initial_runtime;

    return SAFETY_RUNTIME_RESULT_OK;
}

/*
 * 函数用途：实现四参数和五参数 Tick 共用的唯一状态转换内核。
 * 调用场景：公开兼容入口和内部观测入口完成各自指针合同检查后调用。
 * 关键约束：只有 current_runtime 与 next_runtime 可精确同址；非空 observation 与其余四个对象必须独立，所有重叠在首次内容读写前拒绝。
 */
static SafetyRuntimeResult SafetyRuntime_TickCore(
    const SafetyRuntime *current_runtime,
    const SafetyRuntimeEvent *event,
    SafetyRuntime *next_runtime,
    SafetyRuntimeAction *action,
    SafetyRuntimeTickObservation *observation
#if (((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))) || \
    (defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1))
    , uint32_t unsubmitted_action_id, uint32_t submitted_motion_action_id
#endif
    )
{
    SafetyRuntime runtime;
    SafetyRuntimeResult result = SAFETY_RUNTIME_RESULT_OK;
    SafetyRuntimeFaultReason issue_fault;
    uint8_t event_is_canonical;
    uint8_t invalid_object_overlap = 0U;
    uint64_t trusted_now_ms;

    if ((current_runtime == NULL) || (event == NULL) ||
        (next_runtime == NULL) || (action == NULL)) {
        return SAFETY_RUNTIME_RESULT_INVALID_ARGUMENT;
    }

    if ((current_runtime != next_runtime) &&
        (SafetyValue_ObjectsOverlap(
             (const uint8_t *)current_runtime,
             sizeof(*current_runtime),
             (const uint8_t *)next_runtime,
             sizeof(*next_runtime)))) {
        invalid_object_overlap = 1U;
    }
    if (SafetyValue_ObjectsOverlap(
            (const uint8_t *)current_runtime,
            sizeof(*current_runtime),
            (const uint8_t *)event,
            sizeof(*event))) {
        invalid_object_overlap = 1U;
    }
    if (SafetyValue_ObjectsOverlap(
            (const uint8_t *)current_runtime,
            sizeof(*current_runtime),
            (const uint8_t *)action,
            sizeof(*action))) {
        invalid_object_overlap = 1U;
    }
    if (SafetyValue_ObjectsOverlap(
            (const uint8_t *)event,
            sizeof(*event),
            (const uint8_t *)next_runtime,
            sizeof(*next_runtime))) {
        invalid_object_overlap = 1U;
    }
    if (SafetyValue_ObjectsOverlap(
            (const uint8_t *)event,
            sizeof(*event),
            (const uint8_t *)action,
            sizeof(*action))) {
        invalid_object_overlap = 1U;
    }
    if (SafetyValue_ObjectsOverlap(
            (const uint8_t *)next_runtime,
            sizeof(*next_runtime),
            (const uint8_t *)action,
            sizeof(*action))) {
        invalid_object_overlap = 1U;
    }
    if ((observation != NULL) &&
        (SafetyValue_ObjectsOverlap(
             (const uint8_t *)current_runtime,
             sizeof(*current_runtime),
             (const uint8_t *)observation,
             sizeof(*observation)))) {
        invalid_object_overlap = 1U;
    }
    if ((observation != NULL) &&
        (SafetyValue_ObjectsOverlap(
             (const uint8_t *)event,
             sizeof(*event),
             (const uint8_t *)observation,
             sizeof(*observation)))) {
        invalid_object_overlap = 1U;
    }
    if ((observation != NULL) &&
        (SafetyValue_ObjectsOverlap(
             (const uint8_t *)next_runtime,
             sizeof(*next_runtime),
             (const uint8_t *)observation,
             sizeof(*observation)))) {
        invalid_object_overlap = 1U;
    }
    if ((observation != NULL) &&
        (SafetyValue_ObjectsOverlap(
             (const uint8_t *)action,
             sizeof(*action),
             (const uint8_t *)observation,
             sizeof(*observation)))) {
        invalid_object_overlap = 1U;
    }
    if (invalid_object_overlap != 0U) {
        return SAFETY_RUNTIME_RESULT_INVALID_ARGUMENT;
    }

    if (observation != NULL) {
        SafetyRuntime_ClearObservation(observation);
    }
    runtime = *current_runtime;
    SafetyRuntime_ClearAction(action);
    event_is_canonical = SafetyRuntime_IsEventCanonical(event);
#if (((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))) || \
    (defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1))
    /* 额外事实仅属于当前CANCEL和当前待决START/MOVE；错号/错型走原非规范事件收容。 */
    if (unsubmitted_action_id != 0U &&
        (event->type != SAFETY_RUNTIME_EVENT_CANCEL ||
         runtime.pending_action_id != unsubmitted_action_id ||
         (runtime.pending_action != SAFETY_RUNTIME_ACTION_SENSOR_START &&
          runtime.pending_action != SAFETY_RUNTIME_ACTION_MOTION_MOVE))) {
        event_is_canonical = 0U;
    }
    /* 两种提交事实互斥；已提交证明只允许同号MOVE的规范取消，不接受其它动作冒充。 */
    if (submitted_motion_action_id != 0U &&
        (unsubmitted_action_id != 0U || event->type != SAFETY_RUNTIME_EVENT_CANCEL ||
         runtime.pending_action_id != submitted_motion_action_id ||
         runtime.pending_action != SAFETY_RUNTIME_ACTION_MOTION_MOVE)) {
        event_is_canonical = 0U;
    }
#endif

    if (SafetyRuntime_IsRuntimeValid(&runtime) == 0U) {
        trusted_now_ms = (event_is_canonical != 0U) ?
            event->now_ms : 0ULL;
        SafetyRuntime_ResetCorruptState(&runtime, trusted_now_ms);
        result = SafetyRuntime_EnterFault(
            &runtime,
            SAFETY_RUNTIME_FAULT_INVALID_STATE,
            trusted_now_ms,
            action);
        return SafetyRuntime_FinalizeTick(
            &runtime,
            trusted_now_ms,
            result,
            action,
            next_runtime,
            observation);
    }

    if (event_is_canonical == 0U) {
        trusted_now_ms = (runtime.time_initialized != 0U) ?
            runtime.last_now_ms : 0ULL;
        runtime.time_initialized = 1U;
        runtime.last_now_ms = trusted_now_ms;
        result = SafetyRuntime_EnterFault(
            &runtime,
            SAFETY_RUNTIME_FAULT_INVALID_EVENT,
            trusted_now_ms,
            action);
        return SafetyRuntime_FinalizeTick(
            &runtime,
            trusted_now_ms,
            result,
            action,
            next_runtime,
            observation);
    }

    if ((runtime.time_initialized != 0U) &&
        (event->now_ms < runtime.last_now_ms)) {
        result = SafetyRuntime_EnterFault(
            &runtime,
            SAFETY_RUNTIME_FAULT_TIME_ROLLBACK,
            runtime.last_now_ms,
            action);
        return SafetyRuntime_FinalizeTick(
            &runtime,
            runtime.last_now_ms,
            result,
            action,
            next_runtime,
            observation);
    }

    runtime.time_initialized = 1U;
    runtime.last_now_ms = event->now_ms;

    /* 外部故障跳过全部会话内预分派检查，统一在事件分派中收容。 */
    if (event->type != SAFETY_RUNTIME_EVENT_EXTERNAL_FAULT) {
        /* 活动会话每轮复核冻结副本，防止内存破坏后继续沿用错误控制参数。 */
        if (((
                (runtime.state != SAFETY_RUNTIME_STATE_IDLE)) ? ((((
                ((
                    (runtime.state != SAFETY_RUNTIME_STATE_FAULT_LOCKED)) ? ((((
                    (((
                         (SafetyRuntime_IsConfigValid(&runtime.config) == 0U)) ? 1 : ((
                         (SafetyRuntime_CalculateConfigCrc(&runtime.config) !=
                          runtime.frozen_config_crc32c)) ? 1 : 0)))) != 0)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) {
            SafetyRuntime_ResetCorruptState(&runtime, event->now_ms);
            result = SafetyRuntime_EnterFault(
                &runtime,
                SAFETY_RUNTIME_FAULT_INVALID_CONFIG,
                event->now_ms,
                action);
            return SafetyRuntime_FinalizeTick(
                &runtime,
                event->now_ms,
                result,
                action,
                next_runtime,
                observation);
        }

        if (((
                (runtime.pending_action != SAFETY_RUNTIME_ACTION_NONE)) ? ((((
                ((
                    (SafetyRuntime_IsBeforeDeadline(
                         event->now_ms,
                         runtime.pending_deadline_ms) == 0U)) ? ((
                    (SafetyRuntime_IsOverflowTripCompletion(
                         &runtime,
                         event) == 0U)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) {
            if (runtime.state == SAFETY_RUNTIME_STATE_FAULT_LOCKED) {
                result = SafetyRuntime_RetryTrip(
                    &runtime,
                    event->now_ms,
                    action);
            } else {
                result = SafetyRuntime_EnterFault(
                    &runtime,
                    SAFETY_RUNTIME_FAULT_ACTION_TIMEOUT,
                    event->now_ms,
                    action);
            }
            return SafetyRuntime_FinalizeTick(
                &runtime,
                event->now_ms,
                result,
                action,
                next_runtime,
                observation);
        }

        if (runtime.state == SAFETY_RUNTIME_STATE_FAULT_LOCKED) {
            result = SafetyRuntime_HandleFaultLocked(&runtime, event, action);
            return SafetyRuntime_FinalizeTick(
                &runtime,
                event->now_ms,
                result,
                action,
                next_runtime,
                observation);
        }

        if (((runtime.state == SAFETY_RUNTIME_STATE_SEARCHING) ||
             (runtime.state == SAFETY_RUNTIME_STATE_TRACKING) ||
             (runtime.state ==
              SAFETY_RUNTIME_STATE_STOPPING_FOR_REVERSAL) ||
             (runtime.state ==
              SAFETY_RUNTIME_STATE_STOPPING_FOR_STABILITY)) &&
            (runtime.sensor_active != 0U)) {
            if (SafetyRuntime_IsBeforeDeadline(
                    event->now_ms,
                    runtime.sample_deadline_ms) == 0U) {
                result = SafetyRuntime_EnterFault(
                    &runtime,
                    SAFETY_RUNTIME_FAULT_SAMPLE_TIMEOUT,
                    event->now_ms,
                    action);
                return SafetyRuntime_FinalizeTick(
                    &runtime,
                    event->now_ms,
                    result,
                    action,
                    next_runtime,
                    observation);
            }

            if (((
                    ((runtime.state == SAFETY_RUNTIME_STATE_SEARCHING) ||
                                     (runtime.state ==
                                      SAFETY_RUNTIME_STATE_STOPPING_FOR_REVERSAL) ||
                                     (runtime.state ==
                                      SAFETY_RUNTIME_STATE_STOPPING_FOR_STABILITY))) ? ((
                    (SafetyRuntime_IsBeforeDeadline(
                         event->now_ms,
                         runtime.result_deadline_ms) == 0U)) ? 1 : 0) : 0)) {
                result = SafetyRuntime_EnterFault(
                    &runtime,
                    SAFETY_RUNTIME_FAULT_RESULT_TIMEOUT,
                    event->now_ms,
                    action);
                return SafetyRuntime_FinalizeTick(
                    &runtime,
                    event->now_ms,
                    result,
                    action,
                    next_runtime,
                    observation);
            }
        }
    }

    switch (event->type) {
        case SAFETY_RUNTIME_EVENT_NONE:
            break;

        case SAFETY_RUNTIME_EVENT_START_ACCEPTED:
            if (runtime.state != SAFETY_RUNTIME_STATE_IDLE) {
                result = SafetyRuntime_EnterFault(
                    &runtime,
                    SAFETY_RUNTIME_FAULT_INVALID_EVENT,
                    event->now_ms,
                    action);
                break;
            }
            if (SafetyRuntime_IsConfigValid(&event->start_config) == 0U) {
                result = SafetyRuntime_EnterFault(
                    &runtime,
                    SAFETY_RUNTIME_FAULT_INVALID_CONFIG,
                    event->now_ms,
                    action);
                break;
            }
            runtime.config = event->start_config;
            runtime.config_valid = 1U;
            runtime.frozen_config_crc32c =
                SafetyRuntime_CalculateConfigCrc(&runtime.config);
            runtime.fault_reason = SAFETY_RUNTIME_FAULT_NONE;
            runtime.external_fault_code = 0U;
            if (SafetyFixedFrequency_InitState(
                    &runtime.fixed_frequency_state) !=
                SAFETY_FIXED_FREQUENCY_RESULT_OK) {
                result = SafetyRuntime_EnterFault(
                    &runtime,
                    SAFETY_RUNTIME_FAULT_CONTROL_FAILURE,
                    event->now_ms,
                    action);
                break;
            }
            runtime.state = SAFETY_RUNTIME_STATE_ENTERING;
            issue_fault = SafetyRuntime_IssueAction(
                &runtime,
                SAFETY_RUNTIME_ACTION_SENSOR_START,
                event->now_ms,
                action);
            if (issue_fault != SAFETY_RUNTIME_FAULT_NONE) {
                result = SafetyRuntime_EnterFault(
                    &runtime,
                    issue_fault,
                    event->now_ms,
                    action);
            }
            break;

        case SAFETY_RUNTIME_EVENT_SAMPLE_READY:
            result = SafetyRuntime_HandleSample(
                &runtime,
                &event->sample,
                event->now_ms,
                action,
                observation);
            break;

        case SAFETY_RUNTIME_EVENT_ACTION_COMPLETED:
            result = SafetyRuntime_HandleActionCompleted(
                &runtime,
                event,
                action);
            break;

        case SAFETY_RUNTIME_EVENT_CANCEL:
            if (runtime.state == SAFETY_RUNTIME_STATE_IDLE) {
                break;
            }
#if (((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))) || \
    (defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1))
            if (unsubmitted_action_id != 0U) {
                const SafetyRuntimeActionType cancelled_type = runtime.pending_action;
                /* 只撤销未提交请求，不制造SUCCEEDED；Clear保留已用编号，迟到回执不能命中新动作。 */
                SafetyRuntime_ClearPendingAction(&runtime);
                if (cancelled_type == SAFETY_RUNTIME_ACTION_SENSOR_START) {
                    /* HELLO可能已在途，不能因为START没发就跳过实际停流/静默及后续资源交回。 */
                    issue_fault = SafetyRuntime_IssueAction(&runtime,
                        SAFETY_RUNTIME_ACTION_SENSOR_STOP, event->now_ms, action);
                    if (issue_fault != SAFETY_RUNTIME_FAULT_NONE) {
                        result = SafetyRuntime_EnterFault(&runtime, issue_fault, event->now_ms, action);
                        break;
                    }
                }
            } else if (submitted_motion_action_id != 0U) {
                const uint64_t original_window_started_ms = runtime.pending_started_ms;
                /* MOVE已真实提交但未确认目标速度；不造MOVE完成，改发新编号STOP承担同一清理义务。 */
                SafetyRuntime_ClearPendingAction(&runtime);
                /* 沿用原MOVE预算起点及冻结超时，绝对截止不后移；真实STOP提交时刻由原端口另行采集。 */
                issue_fault = SafetyRuntime_IssueAction(&runtime,
                    SAFETY_RUNTIME_ACTION_MOTION_STOP, original_window_started_ms, action);
                if (issue_fault != SAFETY_RUNTIME_FAULT_NONE) {
                    result = SafetyRuntime_EnterFault(&runtime, issue_fault, event->now_ms, action);
                    break;
                }
            }
#endif
            result = SafetyRuntime_ScheduleCancellation(
                &runtime,
                event->now_ms,
                action);
            break;

        case SAFETY_RUNTIME_EVENT_RESTORE_COMMITTED:
            if ((runtime.state != SAFETY_RUNTIME_STATE_EXITING) ||
                (runtime.pending_action !=
                 SAFETY_RUNTIME_ACTION_RESTORE_READY) ||
                (event->action_id != runtime.pending_action_id)) {
                result = SafetyRuntime_EnterFault(
                    &runtime,
                    SAFETY_RUNTIME_FAULT_ACTION_MISMATCH,
                    event->now_ms,
                    action);
                break;
            }
            SafetyRuntime_ClearPendingAction(&runtime);
            SafetyRuntime_ResetSessionToIdle(&runtime);
            break;

        case SAFETY_RUNTIME_EVENT_EXTERNAL_FAULT:
            if (runtime.state != SAFETY_RUNTIME_STATE_FAULT_LOCKED) {
                runtime.external_fault_code = event->external_fault_code;
            }
            result = SafetyRuntime_EnterFault(
                &runtime,
                SAFETY_RUNTIME_FAULT_EXTERNAL,
                event->now_ms,
                action);
            break;

        default:
            result = SafetyRuntime_EnterFault(
                &runtime,
                SAFETY_RUNTIME_FAULT_INVALID_EVENT,
                event->now_ms,
                action);
            break;
    }

    return SafetyRuntime_FinalizeTick(
        &runtime,
        event->now_ms,
        result,
        action,
        next_runtime,
        observation);
}

/*
 * 函数用途：保留既有四参数 ABI 并执行一次不导出转换观测的运行核 Tick。
 * 调用场景：现有安全测量调用方无需稳定转换证据时继续使用。
 * 关键约束：不声明或复制观测大对象，全部既有状态和动作语义由唯一内核保持。
 */
SafetyRuntimeResult SafetyRuntime_Tick(
    const SafetyRuntime *current_runtime,
    const SafetyRuntimeEvent *event,
    SafetyRuntime *next_runtime,
    SafetyRuntimeAction *action)
{
    return SafetyRuntime_TickCore(
        current_runtime,
        event,
        next_runtime,
        action,
        NULL
#if (((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))) || \
    (defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1))
        , 0U, 0U
#endif
        );
}

/*
 * 函数用途：执行一次运行核 Tick，并导出同一调用栈内实际提交的定频转换。
 * 调用场景：唯一运行状态 owner 建立真实转换来源证明时调用。
 * 关键约束：空观测指针直接拒绝；全部对象独立性由唯一内核在首次内容访问前复核并保持对象，
 *           只有通过前置检查后的无算法提交或运行失败才清零观测。
 */
SafetyRuntimeResult SafetyRuntime_TickObserved(
    const SafetyRuntime *current_runtime,
    const SafetyRuntimeEvent *event,
    SafetyRuntime *next_runtime,
    SafetyRuntimeAction *action,
    SafetyRuntimeTickObservation *out_observation)
{
    if (out_observation == NULL) {
        return SAFETY_RUNTIME_RESULT_INVALID_ARGUMENT;
    }

    return SafetyRuntime_TickCore(
        current_runtime,
        event,
        next_runtime,
        action,
        out_observation
#if (((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))) || \
    (defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1))
        , 0U, 0U
#endif
        );
}

#if (((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))) || \
    (defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1))
/*
 * 函数用途：将端口提供的同号未提交事实带入同一个Tick内核。
 * 调用场景：独立Debug正常取消；只运行一次Tick，不重初始化或直接改写运行状态。
 * 关键约束：参数/重叠/状态/时序复核仍由原核统一执行；既有公开结构、枚举和封印算法不变。
 */
SafetyRuntimeResult SafetyRuntime_TickCancelUnsubmittedObserved(
    const SafetyRuntime *current_runtime,
    const SafetyRuntimeEvent *event,
    SafetyRuntime *next_runtime,
    SafetyRuntimeAction *action,
    SafetyRuntimeTickObservation *out_observation,
    uint32_t unsubmitted_action_id)
{
    if (out_observation == NULL || unsubmitted_action_id == 0U) {
        return SAFETY_RUNTIME_RESULT_INVALID_ARGUMENT;
    }
    return SafetyRuntime_TickCore(current_runtime, event, next_runtime, action,
        out_observation, unsubmitted_action_id, 0U);
}

/*
 * 函数用途：凭同号MOVE提交成功事实，正常取消直接转入原真实停止链。
 * 调用场景：独立Debug调度器已取得同票端口记录，不等待达到旧目标速度。
 * 关键约束：只运行一次原Tick；继承旧预算、不造MOVE回执，不确定提交仍使用原故障/清理路径。
 */
SafetyRuntimeResult SafetyRuntime_TickCancelSubmittedMotionObserved(
    const SafetyRuntime *current_runtime,
    const SafetyRuntimeEvent *event,
    SafetyRuntime *next_runtime,
    SafetyRuntimeAction *action,
    SafetyRuntimeTickObservation *out_observation,
    uint32_t submitted_motion_action_id)
{
    if (out_observation == NULL || submitted_motion_action_id == 0U) {
        return SAFETY_RUNTIME_RESULT_INVALID_ARGUMENT;
    }
    return SafetyRuntime_TickCore(current_runtime, event, next_runtime, action,
        out_observation, 0U, submitted_motion_action_id);
}
#endif
