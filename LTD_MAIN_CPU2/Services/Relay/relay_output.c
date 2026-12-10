#include "relay_output.h"
#include "../Safety/Internal/Port/safety_board_output_driver_internal.h"
#include "main.h"
#include "cpu2_board.h"
#include "fault_manager.h"
#include "error_log.h"
#include "../Safety/Public/safety_output_access.h"
#include <math.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include "conditional_logic.h"
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
#include "app_interface_board_coordinator.h"
#endif

_Static_assert(RELAY_OUTPUT_COUNT == CPU2_BOARD_RELAY_COUNT, "CPU2 relay channel counts differ");

typedef enum {
    /* 继电器报警阈值的比较方向。 */
    RELAY_COMPARE_GREATER = 0U, /* 过程量大于阈值时满足报警比较条件。 */
    RELAY_COMPARE_LESS = 1U /* 过程量小于阈值时满足报警比较条件。 */
} RelayCompareType;

typedef struct {
    /* 一次继电器判定使用的测量与抑制快照；整轮四通道计算必须复用同一份输入。 */
    uint32_t maintenance_mode_active; /* 维护模式在本轮继电器判定中的快照值。 */
    uint32_t oil_level; /* 本轮继电器判定使用的油位过程量。 */
    uint32_t probe_at_liquid_level; /* 本轮继电器判定使用的探头已到液面标志。 */
    uint32_t liquid_stable; /* 本轮继电器判定使用的液面稳定标志。 */
    int32_t temperature; /* 本轮继电器判定使用的有符号温度过程量。 */
    uint32_t water_level; /* 本轮继电器判定使用的水位过程量。 */
    int32_t sensor_position; /* 本轮继电器判定使用的有符号传感器位置。 */
} RelayOutputMeasurementSnapshot;

static volatile uint8_t relay_output_initialized = 0U; /* 继电器输出 GPIO 已完成安全初始态设置的标志。 */
static volatile uint8_t relay_output_updating = 0U; /* 四路继电器输出正在整批更新的互斥标志。 */
static volatile uint8_t relay_output_state_mask = 0U; /* 四路继电器当前逻辑动作状态位掩码；低四位分别对应通道 1～4，批量更新和单路设置后均按有效通道掩码保存。 */

/* 250 ms采样下连续匹配至少250 ms，未确认窗口最多750 ms；开发值待Q02实测。 */
#define RELAY_FEEDBACK_TIMEOUT_MS (750U)
#define RELAY_FEEDBACK_MAX_AGE_MS (500U)

typedef struct {
    uint32_t pending_since;
    uint32_t matching_since;
    uint8_t pending;
    uint8_t matching;
    uint8_t confirmed;
    uint8_t target_high;
    uint8_t monitored;
} RelayFeedbackChannel;

static RelayFeedbackChannel relay_feedback_channels[RELAY_OUTPUT_COUNT];
static RelayOutputFeedbackSnapshot relay_feedback_snapshot;
static uint8_t relay_feedback_fault_mask = 0U;
static uint8_t relay_feedback_release_pending = 0U;
static volatile uint8_t relay_ordinary_command_valid = 0U;
static uint8_t relay_ordinary_enabled_mask = 0U;
static uint8_t relay_ordinary_invalid_mask = 0U;

#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
typedef struct {
    SafetyBoardOutputIoRequest request;
    uint64_t applied_at_ms;
    uint32_t issued_tick;
    uint32_t budget_ms;
    uint32_t sample_tick;
    uint32_t matching_since[RELAY_OUTPUT_COUNT];
    uint8_t participating_mask;
    uint8_t command_known_mask;
    uint8_t command_mask;
    uint8_t matching_mask;
    uint8_t confirmed_mask;
    uint8_t fault_mask;
} RelaySafetyPresentation;

static RelaySafetyPresentation relay_safety_presentation;
#endif

/*
 * 函数用途：读取普通模式已启用的继电器输出通道。
 * 调用场景：已登记的输出服务或短临界区内的就绪查询；不修改参数。
 * 关键约束：仅启用的合法通道参与回读，非法模式由安全启动拒绝。
 */
static uint8_t RelayOutput_EnabledMask(void)
{
    uint8_t mask = 0U;
    for (uint32_t channel = 0U; channel < (uint32_t)RELAY_OUTPUT_COUNT; ++channel) {
        const uint32_t mode = g_deviceParams.relayAlarm[channel].operating_mode;
        if ((mode == (uint32_t)RELAY_ALARM_OPERATING_OUTPUT_PASSIVE) ||
            (mode == (uint32_t)RELAY_ALARM_OPERATING_OUTPUT_SIL)) {
            mask |= (uint8_t)(1U << channel);
        }
    }
    return mask;
}

/*
 * 函数用途：普通触点故障时给已启用通道命令逻辑报警。
 * 调用场景：真实故障锁存后的唯一GPIO写口；不依赖错误值策略或维护抑制。
 * 关键约束：普通来源按触点配置，SIL模式和安全界位来源固定COM-NO断开；关闭通道释放。
 */
static uint8_t RelayOutput_FaultAlarmMask(void)
{
    uint8_t mask = 0U;
    for (uint32_t channel = 0U; channel < (uint32_t)RELAY_OUTPUT_COUNT; ++channel) {
        const volatile RelayAlarmConfig *cfg = &g_deviceParams.relayAlarm[channel];
        if ((cfg->operating_mode == (uint32_t)RELAY_ALARM_OPERATING_OUTPUT_PASSIVE) &&
            (cfg->alarm_source != (uint32_t)RELAY_ALARM_SOURCE_SAFE_INTERFACE) &&
            (cfg->contact_type == (uint32_t)RELAY_ALARM_CONTACT_NORMALLY_OPEN)) {
            mask |= (uint8_t)(1U << channel);
        }
    }
    return mask;
}

/*
 * 函数用途：命令改变时撤销旧确认，但不能无限延后尚未完成的确认期限。
 * 调用场景：四路命令GPIO全部写完后；已经持有整次普通服务登记。
 * 关键约束：重复同值写入不复位过滤；关闭通道不清除硬件故障锁存。
 */
static void RelayOutput_TrackCommand(uint8_t mask, uint32_t now)
{
    if (Cpu2Board_GetRevision() != CPU2_BOARD_RELAY_EXPANSION) {
        /* V1 记录驱动命令供诊断查询。 */
        relay_feedback_snapshot.command_mask = mask;
        return;
    }

    const uint8_t enabled = RelayOutput_EnabledMask();
    for (uint32_t channel = 0U; channel < (uint32_t)RELAY_OUTPUT_COUNT; ++channel) {
        RelayFeedbackChannel *state = &relay_feedback_channels[channel];
        const uint8_t required = (uint8_t)((enabled >> channel) & 1U);
        const uint8_t target = (uint8_t)((mask >> channel) & 1U);
        if (required == 0U) {
            state->monitored = 0U;
            state->pending = 0U;
            state->matching = 0U;
            state->confirmed = 0U;
        } else if ((state->monitored == 0U) || (state->target_high != target)) {
            if (state->pending == 0U) {
                state->pending_since = now;
                state->pending = 1U;
            }
            state->matching = 0U;
            state->confirmed = 0U;
            state->monitored = 1U;
        } else { /* No action. */ }
        state->target_high = target;
        if (state->confirmed == 0U) {
            /* 启动查询不能在新命令写出后继续借用旧目标的确认位。 */
            relay_feedback_snapshot.confirmed_mask &= (uint8_t)~(uint8_t)(1U << channel);
        }
    }
    relay_feedback_snapshot.command_mask = mask;
}

/**
 * @brief 把继电器报警阈值原始位模式还原为单精度浮点值。
 *
 * @param raw 继电器报警阈值快照中的 IEEE 754 Float32 原始 32 位位模式。
 * @return 计算后的业务数值。
 */
static float_t RelayOutput_RawToFloat(uint32_t raw)
{
    const uint32_t raw_bits = raw;
    float_t value;
    /* 把持久化的 uint32_t 原始位模式解释为 IEEE-754 Float32 阈值；memcpy 用于位级转换，不能改成数值强制转换。 */
    (void)memcpy((uint8_t *)&value, (const uint8_t *)&raw_bits, sizeof(value));
    return value;
}

/**
 * @brief 把继电器比较值按 0.1 单位进行符号对称的四舍五入。
 *
 * @details 调用场景：RelayOutput_Compare 比较当前值、阈值和滞回前统一量化。
 * @note 关键约束：负数使用减 0.5 后截断，避免统一加 0.5 导致负值向零偏移。
 *
 * @param value 继电器输出使用的输入数值。
 * @return 返回工程值按 0.1 单位正负对称四舍五入后的有符号整数；溢出时饱和到 INT32 边界。
 */
static int32_t RelayOutput_ToTenths(float_t value)
{
    double_t scaled;

    if ((isfinite(value) == 0)) {
        return 0;
    }
    scaled = ((double_t)value) * 10.0;
    if (scaled >= (double_t)INT32_MAX) {
        return INT32_MAX;
    }
    if (scaled <= (double_t)INT32_MIN) {
        return INT32_MIN;
    }
    const double_t rounded_value = scaled + ((scaled >= 0.0) ? 0.5 : -0.5);
    return (int32_t)rounded_value;
}

/**
 * @brief 将工程浮点值饱和并四舍五入为 0.1 单位，再按比较方向和滞回量判断阈值是否成立。
 *
 * @param current 当前继电器报警输入值。
 * @param target 本次比较、运动或写入的目标值。该浮点数是继电器报警阈值，函数按高限或低限方向与 current 比较。
 * @param hysteresis 滞回。
 * @param type 类型。
 * @return 1 表示当前 0.1 单位值按比较方向和滞回门限满足动作或释放条件；否则返回 0。
 */
static uint8_t RelayOutput_Compare(float_t current,
                                   float_t target,
                                   float_t hysteresis,
                                   RelayCompareType type)
{
    int32_t current_tenths;
    int32_t target_tenths;
    int32_t hysteresis_tenths;

    current_tenths = RelayOutput_ToTenths(current);
    target_tenths = RelayOutput_ToTenths(target);
    hysteresis_tenths = RelayOutput_ToTenths(hysteresis);

    if (type == RELAY_COMPARE_GREATER) {
        const int64_t release_threshold =
            (int64_t)target_tenths - (int64_t)hysteresis_tenths;
        return ((int64_t)current_tenths >= release_threshold) ? 1U : 0U;
    }

    {
        const int64_t release_threshold =
            (int64_t)target_tenths + (int64_t)hysteresis_tenths;
        return ((int64_t)current_tenths <= release_threshold) ? 1U : 0U;
    }
}

/**
 * @brief 进入继电器输出临界区并保存中断状态。
 * @return 返回进入继电器临界区前的 PRIMASK 中断屏蔽状态，供退出临界区时原样恢复。
 */
static uint32_t RelayOutput_EnterCritical(void)
{
    uint32_t primask = __get_PRIMASK();
    /* 进入临界区，保护继电器输出共享状态，避免中断同时修改。 */
    __disable_irq();
    return primask;
}

/**
 * @brief 恢复进入继电器输出临界区前的中断状态。
 *
 * @param primask 进入临界区前保存的中断屏蔽状态。
 */
static void RelayOutput_ExitCritical(uint32_t primask)
{
    __set_PRIMASK(primask);
}

/**
 * @brief 在短临界区内复制指定通道的完整继电器配置快照；参数无效时不输出。
 *
 * @param channel 零基通道号。合法范围为 0～3，用于选择四路继电器配置、运行态、锁存命令和物理输出。
 * @param cfg 可写单路继电器报警配置对象；函数按职责从寄存器还原或更新模式、报警源、四级阈值、滞回、阻尼及锁存清除字段。
 */
static void RelayOutput_CopyConfigSnapshot(uint32_t channel, RelayAlarmConfig *cfg)
{
    uint32_t primask;
    const volatile RelayAlarmConfig *src;

    if ((cfg == NULL) || (channel >= RELAY_ALARM_CHANNEL_COUNT)) {
        return;
    }

    src = &g_deviceParams.relayAlarm[channel];
    primask = RelayOutput_EnterCritical();
    cfg->operating_mode = src->operating_mode;
    cfg->digital_source = src->digital_source;
    cfg->contact_type = src->contact_type;
    cfg->alarm_mode = src->alarm_mode;
    cfg->error_value = src->error_value;
    cfg->alarm_source = src->alarm_source;
    cfg->HH_alarm_value = src->HH_alarm_value;
    cfg->H_alarm_value = src->H_alarm_value;
    cfg->L_alarm_value = src->L_alarm_value;
    cfg->LL_alarm_value = src->LL_alarm_value;
    cfg->alarm_hysteresis = src->alarm_hysteresis;
    cfg->damping_factor = src->damping_factor;
    cfg->clear_alarm = src->clear_alarm;
    RelayOutput_ExitCritical(primask);
}

/**
 * @brief 在短临界区内复制报警抑制状态及油位、温度、水位和浮子位置测量快照。
 *
 * @param snapshot 继电器报警计算使用的测量快照输出对象；在临界区内复制液位、温度、水位、浮子位置及各字段有效性，避免一次判定读取到跨周期数据。
 */
static void RelayOutput_CopyMeasurementSnapshot(RelayOutputMeasurementSnapshot *snapshot)
{
    uint32_t primask;

    if (snapshot == NULL) {
        return;
    }

    primask = RelayOutput_EnterCritical();
    snapshot->maintenance_mode_active = g_measurement.device_status.maintenance_mode_active;
    snapshot->oil_level = g_measurement.oil_measurement.oil_level;
    snapshot->probe_at_liquid_level = g_measurement.oil_measurement.probe_at_liquid_level;
    snapshot->liquid_stable = g_measurement.oil_measurement.liquid_stable;
    snapshot->temperature = (int32_t)g_measurement.debug_data.temperature;
    snapshot->water_level = g_measurement.water_measurement.water_level;
    snapshot->sensor_position = g_measurement.debug_data.sensor_position;
    RelayOutput_ExitCritical(primask);
}

/**
 * @brief 在短临界区内复制指定通道的报警运行态快照；参数无效时不输出。
 *
 * @param channel 零基通道号。合法范围为 0～3，用于选择四路继电器配置、运行态、锁存命令和物理输出。
 * @param state 用于接收继电器报警运行态一致快照的输出对象。
 */
static void RelayOutput_CopyRuntimeSnapshot(uint32_t channel, RelayAlarmRuntimeState *state)
{
    uint32_t primask;
    const volatile RelayAlarmRuntimeState *src;

    if ((state == NULL) || (channel >= RELAY_ALARM_CHANNEL_COUNT)) {
        return;
    }

    src = &g_measurement.relay_alarm_runtime[channel];
    primask = RelayOutput_EnterCritical();
    state->alarm_value = src->alarm_value;
    state->HH_alarm = src->HH_alarm;
    state->H_alarm = src->H_alarm;
    state->HH_H_alarm = src->HH_H_alarm;
    state->L_alarm = src->L_alarm;
    state->LL_alarm = src->LL_alarm;
    state->LL_L_alarm = src->LL_L_alarm;
    state->any_error = src->any_error;
    state->clear_alarm = src->clear_alarm;
    RelayOutput_ExitCritical(primask);
}

/**
 * @brief 在短临界区内把指定通道的本轮报警运行态原子发布到共享测量结构。
 *
 * @param channel 零基通道号。合法范围为 0～3，用于选择四路继电器配置、运行态、锁存命令和物理输出。
 * @param state 已经完成本轮判定、准备提交到共享运行态的继电器状态。
 */
static void RelayOutput_CommitRuntimeState(uint32_t channel, const RelayAlarmRuntimeState *state)
{
    uint32_t primask;
    volatile RelayAlarmRuntimeState *dst;

    if ((state == NULL) || (channel >= RELAY_ALARM_CHANNEL_COUNT)) {
        return;
    }

    dst = &g_measurement.relay_alarm_runtime[channel];
    primask = RelayOutput_EnterCritical();
    dst->alarm_value = state->alarm_value;
    dst->HH_alarm = state->HH_alarm;
    dst->H_alarm = state->H_alarm;
    dst->HH_H_alarm = state->HH_H_alarm;
    dst->L_alarm = state->L_alarm;
    dst->LL_alarm = state->LL_alarm;
    dst->LL_L_alarm = state->LL_L_alarm;
    dst->any_error = state->any_error;
    dst->clear_alarm = state->clear_alarm;
    RelayOutput_ExitCritical(primask);
}

/**
 * @brief 发布继电器报警屏蔽状态和四路最终逻辑动作位图。
 * @param alarm_inhibited 非0表示当前报警动作被手动操作或维护模式屏蔽。
 * @param logical_action_mask bit0~bit3分别表示K1~K4最终逻辑报警动作。
 */
static void RelayOutput_CommitPublishedStatus(uint8_t alarm_inhibited,
                                              uint8_t logical_action_mask)
{
    uint32_t primask = RelayOutput_EnterCritical();

    g_measurement.device_status.relay_alarm_inhibit_effective =
            (alarm_inhibited != 0U) ? 1U : 0U;
    g_measurement.device_status.relay_alarm_action_mask =
            (uint32_t)logical_action_mask & 0x0FU;
    RelayOutput_ExitCritical(primask);
}

/**
 * @brief 按报警源返回对应的无效工程值哨兵；未知来源返回 0。
 *
 * @param source 待判断或转换的数据来源枚举值。该 RelayAlarmSource 指定液位、温度、水位或浮子位置，用于选择测量无效时的报警策略。
 * @return 计算后的业务数值。
 */
static float_t RelayOutput_GetInvalidAlarmValue(uint32_t source)
{
    float_t qac_switch_result = 0.0f;

    switch (source) {
    /* 与无符号控制值保持原有数值匹配。 */ case (uint32_t)RELAY_ALARM_SOURCE_TANK_LEVEL:
        qac_switch_result = ((float_t)UNVALID_LEVEL) / 10.0f;
        break;
    case (uint32_t)RELAY_ALARM_SOURCE_LIQUID_TEMP:
        qac_switch_result = ((float_t)UNVALID_TEMPERATURE_WIRELESS) / 100.0f;
        break;
    case (uint32_t)RELAY_ALARM_SOURCE_WATER_LEVEL:
        qac_switch_result = ((float_t)LEVEL_DOWNLIMITWATER) / 10.0f;
        break;
    case (uint32_t)RELAY_ALARM_SOURCE_DISPLACER_POS:
    case (uint32_t)RELAY_ALARM_SOURCE_SAFE_INTERFACE:
        qac_switch_result = ((float_t)UNVALID_POSITION) / 10.0f;
        break;
    default: /* No action. */
        break;
    }
    return qac_switch_result;
}

/**
 * @brief 按报警源写入无效值，并把四级报警、组合报警、故障和清除请求复位为非活动态。
 *
 * @param state 待恢复为初始未激活状态的继电器运行态对象。
 * @param cfg 只读单路继电器报警配置；包含工作模式、数字源、触点与报警模式、无效值策略、报警源、四级阈值、滞回、阻尼和清除锁存命令。
 */
static void RelayOutput_ResetRuntimeState(RelayAlarmRuntimeState *state, const RelayAlarmConfig *cfg)
{
    uint32_t source = (uint32_t)RELAY_ALARM_SOURCE_NONE;

    if (state == NULL) {
        return;
    }

    if (cfg != NULL) {
        source = cfg->alarm_source;
    }

    state->alarm_value = RelayOutput_GetInvalidAlarmValue(source);
    state->HH_alarm = (uint32_t)RELAY_ALARM_STATE_INACTIVE;
    state->H_alarm = (uint32_t)RELAY_ALARM_STATE_INACTIVE;
    state->HH_H_alarm = (uint32_t)RELAY_ALARM_STATE_INACTIVE;
    state->L_alarm = (uint32_t)RELAY_ALARM_STATE_INACTIVE;
    state->LL_alarm = (uint32_t)RELAY_ALARM_STATE_INACTIVE;
    state->LL_L_alarm = (uint32_t)RELAY_ALARM_STATE_INACTIVE;
    state->any_error = (uint32_t)RELAY_ALARM_STATE_INACTIVE;
    state->clear_alarm = (uint32_t)RELAY_ALARM_CLEAR_NO;
}

/*
 * 函数用途：在任何普通继电器状态修改前，登记整次服务处理。
 * 调用场景：初始化、TIM4 刷新、直接设置及主循环清锁存请求的入口。
 * 关键约束：登记失败不得计算、发布或写 GPIO；只在短临界区记录故障，不打印、不阻塞。
 */
static SafetyOutputAccessLease RelayOutput_TryBeginService(void)
{
    const uint32_t primask = RelayOutput_EnterCritical();
    const SafetyOutputAccessLease lease =
        SafetyOutputAccess_TryBeginOrdinary(SAFETY_OUTPUT_ACCESS_RELAY);

    if (((((
            ((
                (lease.result != SAFETY_OUTPUT_ACCESS_GRANTED)) ? ((
                (lease.result != SAFETY_OUTPUT_ACCESS_BUSY)) ? 1 : 0) : 0)) != 0)) ? ((((
            ((
                (lease.result != SAFETY_OUTPUT_ACCESS_CLOSED)) ? ((
                (g_measurement.device_status.error_code == (uint32_t)NO_ERROR)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) {
        /* void 入口通过既有错误状态报告登记异常；忙或主动关闭不是故障，不在 ISR 打印。 */
        g_measurement.device_status.error_code = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    RelayOutput_ExitCritical(primask);
    return lease;
}

/*
 * 函数用途：最后一处普通状态修改完成后归还整次继电器服务登记。
 * 调用场景：所有已获准服务的统一结束位置，包括 TIM4；归还失败只记录既有错误状态。
 * 关键约束：保留首故障，不提前宣布排空；本函数不写 GPIO、不打印、不阻塞。
 */
static void RelayOutput_EndService(SafetyOutputAccessLease lease)
{
    const uint32_t primask = RelayOutput_EnterCritical();

    const SafetyOutputAccessResult result = SafetyOutputAccess_EndOrdinary(lease);
    if (result == SAFETY_OUTPUT_ACCESS_RELEASED) {
        if (relay_feedback_release_pending != 0U) {
            /* 反馈确认与服务归还均成功后只解除本来源；不使能电机或复跑命令。 */
            FaultManager_ClearAsyncError(FAULT_ASYNC_SOURCE_RELAY_OUTPUT);
            relay_feedback_fault_mask = 0U;
            relay_feedback_snapshot.fault_mask = 0U;
        }
    } else if (g_measurement.device_status.error_code == (uint32_t)NO_ERROR) {
        g_measurement.device_status.error_code = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    } else { /* No action. */ }
    relay_feedback_release_pending = 0U;
    RelayOutput_ExitCritical(primask);
}

/**
 * @brief 把四路继电器逻辑动作位掩码写入 GPIO 输出。
 * @note 仅由已取得 RELAY 整次服务登记的私有调用链使用，不另建嵌套登记。
 *       关闭时已登记处理仍可完成本批写入；最后状态提交并归还前始终属于在途。
 * @param mask 四路继电器逻辑动作位掩码，低 4 位分别对应通道 1 至 4。
 */
static void RelayOutput_WriteMask(uint8_t mask)
{
    uint8_t local_mask = mask;
    uint8_t active_mask = 0U;

    relay_ordinary_command_valid = 0U;
    relay_ordinary_invalid_mask = 0U;
    /* 硬件锁存时所有普通入口都只能重申已配置报警，不能直接设置绕过。 */
    if (relay_feedback_fault_mask != 0U) {
        local_mask = RelayOutput_FaultAlarmMask();
    }

    for (uint32_t channel = 0U; channel < (uint32_t)RELAY_OUTPUT_COUNT; channel++) {
        const uint8_t bit = (uint8_t)(1U << channel);
        const volatile RelayAlarmConfig *config = &g_deviceParams.relayAlarm[channel];
        /* 普通驱动入口只允许有效的普通来源吸合，保护禁用、安全及非法档位。 */
        if ((config->operating_mode != (uint32_t)RELAY_ALARM_OPERATING_OUTPUT_PASSIVE) ||
            (config->alarm_source == (uint32_t)RELAY_ALARM_SOURCE_SAFE_INTERFACE)) {
            local_mask &= (uint8_t)~bit;
        }
        if (config->operating_mode > (uint32_t)RELAY_ALARM_OPERATING_OUTPUT_SIL) {
            relay_ordinary_invalid_mask |= bit;
        }
        Cpu2Board_WriteRelay(channel, ((local_mask & bit) != 0U) ? 1U : 0U);
        active_mask |= bit;
    }

    relay_output_state_mask = (uint8_t)(local_mask & active_mask);
    RelayOutput_TrackCommand(relay_output_state_mask, HAL_GetTick());
    relay_ordinary_enabled_mask = RelayOutput_EnabledMask();
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
    relay_safety_presentation = (RelaySafetyPresentation){0};
#endif
    relay_ordinary_command_valid = 1U;
}

/**
 * @brief 从一致测量快照取得配置所选报警源的工程值；样本无效或液位未稳定时保留哨兵并返回失败。
 *
 * @param cfg 只读单路继电器报警配置；包含工作模式、数字源、触点与报警模式、无效值策略、报警源、四级阈值、滞回、阻尼和清除锁存命令。
 * @param snapshot 只读继电器测量一致性快照；包含液位、温度、水位和浮子位置及有效标志，用于按当前报警源取得同一周期输入值。
 * @param value 用于返回配置所选报警源的工程值。
 * @return 1 表示已取得有效报警源工程值并写入输出参数；0 表示配置、测量样本或液位稳定性不满足要求。
 */
static uint8_t RelayOutput_GetAlarmSourceValue(const RelayAlarmConfig *cfg,
                                               const RelayOutputMeasurementSnapshot *snapshot,
                                               float_t *value)
{
    if ((cfg == NULL) || (snapshot == NULL) || (value == NULL)) {
        return 0U;
    }

    *value = RelayOutput_GetInvalidAlarmValue(cfg->alarm_source);

    uint8_t qac_switch_result = 0U;

    switch (cfg->alarm_source) {
    case (uint32_t)RELAY_ALARM_SOURCE_TANK_LEVEL:
        if (snapshot->oil_level == UNVALID_LEVEL) {
            qac_switch_result = 0U;
            break;
        }
        if ((snapshot->probe_at_liquid_level == 0U) &&
            (snapshot->liquid_stable == 0U)) {
            qac_switch_result = 0U;
            break;
        }
        *value = ((float_t)snapshot->oil_level) / 10.0f;
        qac_switch_result = 1U;
        break;

    case (uint32_t)RELAY_ALARM_SOURCE_LIQUID_TEMP:
        if ((snapshot->temperature == 0) ||
            (snapshot->temperature == (int32_t)UNVALID_TEMPERATURE_REALTIME) ||
            (snapshot->temperature == (int32_t)UNVALID_TEMPERATURE_WIRELESS)) {
            qac_switch_result = 0U;
            break;
        }
        *value = ((float_t)snapshot->temperature) / 100.0f;
        qac_switch_result = 1U;
        break;

    case (uint32_t)RELAY_ALARM_SOURCE_WATER_LEVEL:
        if (snapshot->water_level == (uint32_t)LEVEL_DOWNLIMITWATER) {
            qac_switch_result = 0U;
            break;
        }
        *value = ((float_t)snapshot->water_level) / 10.0f;
        qac_switch_result = 1U;
        break;

    case (uint32_t)RELAY_ALARM_SOURCE_DISPLACER_POS:
        if (snapshot->sensor_position == (int32_t)UNVALID_POSITION) {
            qac_switch_result = 0U;
            break;
        }
        *value = ((float_t)snapshot->sensor_position) / 10.0f;
        qac_switch_result = 1U;
        break;

    default: /* No action. */
        break;
    }

    return qac_switch_result;
}

/**
 * @brief 测量源无效时清除四级模拟报警，再按 error_value 配置置位对应的故障替代状态。
 *
 * @param cfg 只读单路继电器报警配置；包含工作模式、数字源、触点与报警模式、无效值策略、报警源、四级阈值、滞回、阻尼和清除锁存命令。
 * @param state 样本无效时待更新阻尼和失效状态的继电器运行态对象。
 */
static void RelayOutput_ApplyInvalidState(const RelayAlarmConfig *cfg,
                                          RelayAlarmRuntimeState *state)
{
    if ((cfg == NULL) || (state == NULL)) {
        return;
    }

    state->alarm_value = RelayOutput_GetInvalidAlarmValue(cfg->alarm_source);
    state->HH_alarm = (uint32_t)RELAY_ALARM_STATE_INACTIVE;
    state->H_alarm = (uint32_t)RELAY_ALARM_STATE_INACTIVE;
    state->L_alarm = (uint32_t)RELAY_ALARM_STATE_INACTIVE;
    state->LL_alarm = (uint32_t)RELAY_ALARM_STATE_INACTIVE;

    switch (cfg->error_value) {
    case (uint32_t)RELAY_ALARM_ERROR_HH_H:
        state->HH_alarm = (uint32_t)RELAY_ALARM_STATE_ACTIVE;
        break;
    case (uint32_t)RELAY_ALARM_ERROR_H:
        state->H_alarm = (uint32_t)RELAY_ALARM_STATE_ACTIVE;
        break;
    case (uint32_t)RELAY_ALARM_ERROR_L:
        state->L_alarm = (uint32_t)RELAY_ALARM_STATE_ACTIVE;
        break;
    case (uint32_t)RELAY_ALARM_ERROR_LL_L:
        state->LL_alarm = (uint32_t)RELAY_ALARM_STATE_ACTIVE;
        break;
    case (uint32_t)RELAY_ALARM_ERROR_ALL_ALARMS:
        state->HH_alarm = (uint32_t)RELAY_ALARM_STATE_ACTIVE;
        state->H_alarm = (uint32_t)RELAY_ALARM_STATE_ACTIVE;
        state->L_alarm = (uint32_t)RELAY_ALARM_STATE_ACTIVE;
        state->LL_alarm = (uint32_t)RELAY_ALARM_STATE_ACTIVE;
        break;
    default: /* No action. */
        break;
    }
}

/**
 * @brief 按报警模式处理阈值、滞回和锁存清除请求，返回本级报警的新状态。
 *
 * @param current 当前继电器报警输入值。
 * @param target 本次比较、运动或写入的目标值。该浮点数是当前报警级别阈值，函数结合 hysteresis 和上次状态执行回差判定。
 * @param hysteresis 滞回。
 * @param compare_type 类型。
 * @param current_state 本轮判断前的继电器报警运行态。
 * @param mode 工作模式。
 * @param state 用于保存本轮报警、阻尼和锁存结果的继电器运行态。
 * @return 返回本轮阈值、滞回和锁存处理后的 RELAY_ALARM_STATE_ACTIVE 或 RELAY_ALARM_STATE_INACTIVE。
 */
static uint32_t RelayOutput_JudgeAlarm(float_t current,
                                       float_t target,
                                       float_t hysteresis,
                                       RelayCompareType compare_type,
                                       uint32_t current_state,
                                       uint32_t mode,
                                       RelayAlarmRuntimeState *state)
{
    const uint8_t threshold_reached = RelayOutput_Compare(current, target, 0.0f, compare_type);

    if (mode == (uint32_t)RELAY_ALARM_MODE_LATCHING) {
        if (threshold_reached != 0U) {
            state->clear_alarm = (uint32_t)RELAY_ALARM_CLEAR_NO;
            return (uint32_t)RELAY_ALARM_STATE_ACTIVE;
        }

        if (current_state == (uint32_t)RELAY_ALARM_STATE_ACTIVE) {
            if (state->clear_alarm == (uint32_t)RELAY_ALARM_CLEAR_YES) {
                return (uint32_t)RELAY_ALARM_STATE_INACTIVE;
            }
            return (uint32_t)RELAY_ALARM_STATE_ACTIVE;
        }

        return (uint32_t)RELAY_ALARM_STATE_INACTIVE;
    }

    if (mode == (uint32_t)RELAY_ALARM_MODE_ON) {
        const float_t lag = (current_state == (uint32_t)RELAY_ALARM_STATE_ACTIVE) ? hysteresis : 0.0f;
        return (uint32_t)((RelayOutput_Compare(current, target, lag, compare_type) != 0U) ?
               RELAY_ALARM_STATE_ACTIVE : RELAY_ALARM_STATE_INACTIVE);
    }

    return (uint32_t)RELAY_ALARM_STATE_INACTIVE;
}

/**
 * @brief 对有效模拟量分别计算 HH、H、L、LL 四级报警，并更新本轮报警值和各级状态。
 *
 * @param cfg 只读单路继电器报警配置；包含工作模式、数字源、触点与报警模式、无效值策略、报警源、四级阈值、滞回、阻尼和清除锁存命令。
 * @param state 样本有效时待更新报警和阻尼结果的继电器运行态对象。
 * @param value 继电器输出应用有效状态使用的输入数值。
 */
static void RelayOutput_ApplyValidState(const RelayAlarmConfig *cfg,
                                        RelayAlarmRuntimeState *state,
                                        float_t value)
{
    const float_t hysteresis = RelayOutput_RawToFloat(cfg->alarm_hysteresis);
    const uint32_t mode = cfg->alarm_mode;

    state->alarm_value = value;
    state->HH_alarm = RelayOutput_JudgeAlarm(value,
                                             RelayOutput_RawToFloat(cfg->HH_alarm_value),
                                             hysteresis,
                                             RELAY_COMPARE_GREATER,
                                             state->HH_alarm,
                                             mode,
                                             state);
    state->H_alarm = RelayOutput_JudgeAlarm(value,
                                            RelayOutput_RawToFloat(cfg->H_alarm_value),
                                            hysteresis,
                                            RELAY_COMPARE_GREATER,
                                            state->H_alarm,
                                            mode,
                                            state);
    state->L_alarm = RelayOutput_JudgeAlarm(value,
                                            RelayOutput_RawToFloat(cfg->L_alarm_value),
                                            hysteresis,
                                            RELAY_COMPARE_LESS,
                                            state->L_alarm,
                                            mode,
                                            state);
    state->LL_alarm = RelayOutput_JudgeAlarm(value,
                                             RelayOutput_RawToFloat(cfg->LL_alarm_value),
                                             hysteresis,
                                             RELAY_COMPARE_LESS,
                                             state->LL_alarm,
                                             mode,
                                             state);
}

/**
 * @brief 按 digital_source 选择单级、组合或任意故障状态；非法选择返回非活动态。
 *
 * @param cfg 只读单路继电器报警配置；包含工作模式、数字源、触点与报警模式、无效值策略、报警源、四级阈值、滞回、阻尼和清除锁存命令。
 * @param state 用于保存数字量报警源判定结果的继电器运行态。
 * @return 返回所选数字报警源的活动状态；来源非法时返回 RELAY_ALARM_STATE_INACTIVE。
 */
static uint32_t RelayOutput_SelectDigitalState(const RelayAlarmConfig *cfg,
                                               const RelayAlarmRuntimeState *state)
{
    if ((cfg == NULL) || (state == NULL)) {
        return (uint32_t)RELAY_ALARM_STATE_INACTIVE;
    }

    uint32_t qac_switch_result;

    switch (cfg->digital_source) {
    case (uint32_t)RELAY_ALARM_DIGITAL_H:
        qac_switch_result = state->H_alarm;
        break;
    case (uint32_t)RELAY_ALARM_DIGITAL_HH:
        qac_switch_result = state->HH_alarm;
        break;
    case (uint32_t)RELAY_ALARM_DIGITAL_H_OR_HH:
        qac_switch_result = state->HH_H_alarm;
        break;
    case (uint32_t)RELAY_ALARM_DIGITAL_L:
        qac_switch_result = state->L_alarm;
        break;
    case (uint32_t)RELAY_ALARM_DIGITAL_LL:
        qac_switch_result = state->LL_alarm;
        break;
    case (uint32_t)RELAY_ALARM_DIGITAL_L_OR_LL:
        qac_switch_result = state->LL_L_alarm;
        break;
    case (uint32_t)RELAY_ALARM_DIGITAL_ANY:
        qac_switch_result = state->any_error;
        break;
    default:
        qac_switch_result = (uint32_t)RELAY_ALARM_STATE_INACTIVE;
        break;
    }
    return qac_switch_result;
}

/**
 * @brief 消费指定通道的锁存报警清除命令。
 *
 * @param channel 零基通道号。合法范围为 0～3，用于选择四路继电器配置、运行态、锁存命令和物理输出。
 * @param cfg 只读单路继电器报警配置；包含工作模式、数字源、触点与报警模式、无效值策略、报警源、四级阈值、滞回、阻尼和清除锁存命令。
 * @param state 待清除锁存报警并记录消费结果的继电器运行态对象。
 */
static void RelayOutput_ConsumeClearCommand(uint32_t channel,
                                            const RelayAlarmConfig *cfg,
                                            RelayAlarmRuntimeState *state)
{
    uint32_t primask;

    if ((cfg == NULL) || (state == NULL)) {
        return;
    }

    if (cfg->clear_alarm == (uint32_t)RELAY_ALARM_CLEAR_YES) {
        state->clear_alarm = (uint32_t)RELAY_ALARM_CLEAR_YES;
        primask = RelayOutput_EnterCritical();
        g_deviceParams.relayAlarm[channel].clear_alarm = (uint32_t)RELAY_ALARM_CLEAR_NO;
        RelayOutput_ExitCritical(primask);
    }
}

/**
 * @brief 按单通道配置、数据有效性、锁存和滞回规则计算并提交继电器输出。
 *
 * @param channel 零基通道号。合法范围为 0～3，用于选择四路继电器配置、运行态、锁存命令和物理输出。
 * @param measurement 本次处理使用的测量结果对象。该只读一致性快照包含液位、温度、水位、浮子位置及各字段有效性，用于单路继电器报警计算。
 * @param alarm_inhibited 报警。
 * @param logical_action_active 用于返回本轮逻辑报警动作是否处于有效状态。
 * @return 1 表示本轮通道计算完成且输出状态有效；配置或采样无效时按安全状态处理并返回 0。
 */
static uint8_t RelayOutput_UpdateChannel(uint32_t channel,
                                         const RelayOutputMeasurementSnapshot *measurement,
                                         uint8_t alarm_inhibited,
                                         uint8_t *logical_action_active)
{
    RelayAlarmConfig cfg;
    RelayAlarmRuntimeState state;
    float_t alarm_value = 0.0f;
    uint32_t digital_state;
    uint8_t coil_active;

    RelayOutput_CopyConfigSnapshot(channel, &cfg);
    RelayOutput_CopyRuntimeSnapshot(channel, &state);

    /* 普通域没有有效安全结果，SIL模式及旧安全界位来源均命令失电报警。 */
    if ((cfg.operating_mode == (uint32_t)RELAY_ALARM_OPERATING_OUTPUT_SIL) ||
        ((cfg.operating_mode == (uint32_t)RELAY_ALARM_OPERATING_OUTPUT_PASSIVE) &&
         (cfg.alarm_source == (uint32_t)RELAY_ALARM_SOURCE_SAFE_INTERFACE))) {
        RelayOutput_ResetRuntimeState(&state, &cfg);
        state.HH_alarm = (uint32_t)RELAY_ALARM_STATE_ACTIVE;
        state.H_alarm = (uint32_t)RELAY_ALARM_STATE_ACTIVE;
        state.HH_H_alarm = (uint32_t)RELAY_ALARM_STATE_ACTIVE;
        state.L_alarm = (uint32_t)RELAY_ALARM_STATE_ACTIVE;
        state.LL_alarm = (uint32_t)RELAY_ALARM_STATE_ACTIVE;
        state.LL_L_alarm = (uint32_t)RELAY_ALARM_STATE_ACTIVE;
        state.any_error = (uint32_t)RELAY_ALARM_STATE_ACTIVE;
        RelayOutput_CommitRuntimeState(channel, &state);
        if (logical_action_active != NULL) {
            *logical_action_active = 1U;
        }
        return 0U;
    }
    if ((relay_feedback_fault_mask != 0U) &&
        (cfg.operating_mode == (uint32_t)RELAY_ALARM_OPERATING_OUTPUT_PASSIVE)) {
        /* 真实输出故障绕过无效值/维护抑制，报警清除命令不能清硬件锁存。 */
        RelayOutput_ResetRuntimeState(&state, &cfg);
        state.HH_H_alarm = (uint32_t)RELAY_ALARM_STATE_ACTIVE;
        state.H_alarm = (uint32_t)RELAY_ALARM_STATE_ACTIVE;
        state.HH_alarm = (uint32_t)RELAY_ALARM_STATE_ACTIVE;
        state.LL_L_alarm = (uint32_t)RELAY_ALARM_STATE_ACTIVE;
        state.LL_alarm = (uint32_t)RELAY_ALARM_STATE_ACTIVE;
        state.L_alarm = (uint32_t)RELAY_ALARM_STATE_ACTIVE;
        state.any_error = (uint32_t)RELAY_ALARM_STATE_ACTIVE;
        RelayOutput_CommitRuntimeState(channel, &state);
        if (logical_action_active != NULL) {
            *logical_action_active = 1U;
        }
        return (cfg.contact_type == (uint32_t)RELAY_ALARM_CONTACT_NORMALLY_OPEN) ? 1U : 0U;
    }
    RelayOutput_ConsumeClearCommand(channel, &cfg, &state);

    if (logical_action_active != NULL) {
        *logical_action_active = 0U;
    }

    if ((cfg.operating_mode != (uint32_t)RELAY_ALARM_OPERATING_OUTPUT_PASSIVE) ||
        (cfg.alarm_source >= (uint32_t)RELAY_ALARM_SOURCE_NONE)) {
        RelayOutput_ResetRuntimeState(&state, &cfg);
        RelayOutput_CommitRuntimeState(channel, &state);
        return 0U;
    }

    if (RelayOutput_GetAlarmSourceValue(&cfg, measurement, &alarm_value) != 0U) {
        RelayOutput_ApplyValidState(&cfg, &state, alarm_value);
    } else {
        RelayOutput_ApplyInvalidState(&cfg, &state);
    }

    state.HH_H_alarm = (uint32_t)(((state.HH_alarm == (uint32_t)RELAY_ALARM_STATE_ACTIVE) ||
                        (state.H_alarm == (uint32_t)RELAY_ALARM_STATE_ACTIVE)) ?
                       RELAY_ALARM_STATE_ACTIVE : RELAY_ALARM_STATE_INACTIVE);
    state.LL_L_alarm = (uint32_t)(((state.LL_alarm == (uint32_t)RELAY_ALARM_STATE_ACTIVE) ||
                        (state.L_alarm == (uint32_t)RELAY_ALARM_STATE_ACTIVE)) ?
                       RELAY_ALARM_STATE_ACTIVE : RELAY_ALARM_STATE_INACTIVE);
    state.any_error = (uint32_t)(((state.HH_H_alarm == (uint32_t)RELAY_ALARM_STATE_ACTIVE) ||
                       (state.LL_L_alarm == (uint32_t)RELAY_ALARM_STATE_ACTIVE)) ?
                      RELAY_ALARM_STATE_ACTIVE : RELAY_ALARM_STATE_INACTIVE);

    digital_state = RelayOutput_SelectDigitalState(&cfg, &state);
    /* 屏蔽期间继续计算阈值和锁存，只把最终逻辑动作压为0。 */
    coil_active = ((digital_state == (uint32_t)RELAY_ALARM_STATE_ACTIVE) &&
                   (alarm_inhibited == 0U)) ? 1U : 0U;
    if (logical_action_active != NULL) {
        *logical_action_active = coil_active;
    }

    if (cfg.contact_type == (uint32_t)RELAY_ALARM_CONTACT_NORMALLY_CLOSED) {
        coil_active = (coil_active == 0U) ? 1U : 0U;
    }

    RelayOutput_CommitRuntimeState(channel, &state);
    return coil_active;
}

/**
 * @brief 汇总四路输出、报警、锁存和无效状态位掩码。
 * @return 返回汇总四路输出、报警、锁存和无效状态位掩码对应的位掩码；各位含义由相邻枚举或宏定义。
 */
static uint8_t RelayOutput_BuildStateMask(void)
{
    RelayOutputMeasurementSnapshot measurement;
    uint8_t physical_mask = 0U;
    uint8_t logical_action_mask = 0U;
    uint8_t logical_action_active;
    uint8_t alarm_inhibited;

    RelayOutput_CopyMeasurementSnapshot(&measurement);
    alarm_inhibited = ((measurement.maintenance_mode_active != 0U) &&
                       (relay_feedback_fault_mask == 0U)) ? 1U : 0U;

    for (uint32_t channel = 0U; channel < RELAY_ALARM_CHANNEL_COUNT; channel++) {
        logical_action_active = 0U;
        if (RelayOutput_UpdateChannel(channel,
                                      &measurement,
                                      alarm_inhibited,
                                      &logical_action_active) != 0U) {
            physical_mask |= (uint8_t)(1U << channel);
        }
        if (logical_action_active != 0U) {
            logical_action_mask |= (uint8_t)(1U << channel);
        }
    }

    RelayOutput_CommitPublishedStatus(alarm_inhibited, logical_action_mask);
    return physical_mask;
}

/**
 * @brief 初始化继电器输出运行态并按安全默认值驱动四路 GPIO。
 */
void RelayOutput_Init(void)
{
    RelayAlarmConfig cfg;
    RelayAlarmRuntimeState state;
    const SafetyOutputAccessLease lease = RelayOutput_TryBeginService();

    if (lease.result != SAFETY_OUTPUT_ACCESS_GRANTED) {
        if ((__get_IPSR() == 0U) && ((__get_PRIMASK() | __get_BASEPRI() | __get_FAULTMASK()) == 0U)) {
            /* 本文件提示输出仅供观察，不参与动作或故障判断。 */ (void)printf("继电器初始化拒绝	原因：未取得普通输出登记	返回：%u\r\n", (uint_fast32_t)lease.result);
        }
        /* 未获登记时连运行态初始化也不能执行，避免关闭后重新发布普通状态。 */
        return;
    }

    for (uint32_t channel = 0U; channel < RELAY_ALARM_CHANNEL_COUNT; channel++) {
        RelayOutput_CopyConfigSnapshot(channel, &cfg);
        RelayOutput_ResetRuntimeState(&state, &cfg);
        RelayOutput_CommitRuntimeState(channel, &state);
    }
    RelayOutput_CommitPublishedStatus(0U, 0U);
    RelayOutput_WriteMask(0U);
    relay_output_initialized = 1U;
    RelayOutput_EndService(lease);
}

/*
 * 函数用途：每次固定采样推进四路实际NC/NO触点确认，不等待机械动作。
 * 调用场景：TIM4 250 ms监督；普通域关闭/忙时不读参数、GPIO或发布状态。
 * 关键约束：首次未确认时刻不随命令抖动或瞬时匹配刷新，故障仅以GPIO硬禁止停机。
 */
void RelayOutput_PollFeedbackFromTim4Isr(void)
{
    SafetyOutputAccessLease lease;
    uint8_t confirmed = 0U;
    uint8_t expired = 0U;
    uint8_t nc_mask = 0U;
    uint8_t no_mask = 0U;
    uint8_t enabled;
    uint32_t now;

    /* 只有 V2 的 KI 和 ZT 可用于继电器反馈监测。 */
    if (Cpu2Board_GetRevision() != CPU2_BOARD_RELAY_EXPANSION) {
        return;
    }
    if ((((relay_output_initialized == 0U)) ? 1 : ((DeviceParams_IsReloadInProgress()) ? 1 : 0))) {
        return;
    }
    lease = RelayOutput_TryBeginService();
    if (lease.result != SAFETY_OUTPUT_ACCESS_GRANTED) {
        return;
    }
    relay_feedback_release_pending = 0U;
    now = HAL_GetTick();
    enabled = RelayOutput_EnabledMask();
    if (relay_feedback_fault_mask != 0U) {
        RelayOutput_WriteMask(RelayOutput_BuildStateMask());
    } else {
        RelayOutput_TrackCommand(relay_output_state_mask, now);
    }
    for (uint32_t channel = 0U; channel < (uint32_t)RELAY_OUTPUT_COUNT; ++channel) {
        RelayFeedbackChannel *state = &relay_feedback_channels[channel];
        const uint8_t bit = (uint8_t)(1U << channel);
        Cpu2BoardRelayFeedback feedback;
        uint8_t match;
        if ((enabled & bit) == 0U) {
            continue;
        }
        feedback = Cpu2Board_ReadRelayFeedback(channel);
        nc_mask |= (uint8_t)(feedback.released_high << channel);
        no_mask |= (uint8_t)(feedback.operated_high << channel);
        match = ((feedback.operated_high == state->target_high) &&
                 (feedback.released_high != state->target_high)) ? 1U : 0U;
        if (match != 0U) {
            if (state->matching == 0U) {
                state->matching = 1U;
                state->matching_since = now;
            } else if ((now - state->matching_since) >= RELAY_OUTPUT_FEEDBACK_STABLE_MS) {
                state->confirmed = 1U;
                state->pending = 0U;
            } else { /* No action. */ }
        } else {
            state->confirmed = 0U;
            state->matching = 0U;
            if (state->pending == 0U) {
                state->pending = 1U;
                state->pending_since = now;
            }
        }
        if (state->confirmed != 0U) {
            confirmed |= bit;
        } else if ((state->pending != 0U) &&
                   ((now - state->pending_since) >= RELAY_FEEDBACK_TIMEOUT_MS)) {
            expired |= bit;
        } else { /* No action. */ }
    }
    relay_feedback_snapshot.sample_tick = now;
    relay_feedback_snapshot.monitored_mask = enabled;
    relay_feedback_snapshot.confirmed_mask = confirmed;
    relay_feedback_snapshot.nc_high_mask = nc_mask;
    relay_feedback_snapshot.no_high_mask = no_mask;
    if (expired != 0U) {
        relay_feedback_fault_mask |= expired;
        /* 继电器反馈超时路径禁止在 ISR 中打印；故障、确认、NC 和 NO 掩码仍可通过原诊断快照查询。 */
        /* 来源锁存立即发布错误态并GPIO禁止运动；本中断不打印、不慢停。 */
        FaultManager_LatchAsyncError(FAULT_ASYNC_SOURCE_RELAY_OUTPUT, (uint32_t)RELAY_CONTACT_FEEDBACK_ERROR);
        RelayOutput_WriteMask(RelayOutput_BuildStateMask());
    } else if ((relay_feedback_fault_mask != 0U) &&
               ((enabled & relay_feedback_fault_mask) == relay_feedback_fault_mask) &&
               ((confirmed & enabled) == enabled)) {
        /* 关闭故障通道不算恢复；原故障通道须重新启用并确认报警命令的实际触点。 */
        relay_feedback_release_pending = 1U;
    } else { /* No action. */ }
    relay_feedback_snapshot.fault_mask = relay_feedback_fault_mask;
    relay_feedback_snapshot.command_mask = relay_output_state_mask;
    RelayOutput_EndService(lease);
}

/*
 * 函数用途：新测量或维护运动前检查继电器初始化与 V2 通道反馈。
 * 调用场景：线程态启动入口；只查询，不采样、不改变目标、不清故障。
 * 关键约束：故障锁存优先。V1 的已启用通道只等待输出初始化。
 */
uint32_t RelayOutput_CheckMeasurementStart(void)
{
    const uint32_t primask = RelayOutput_EnterCritical();
    const uint8_t enabled = RelayOutput_EnabledMask();
    uint32_t result = (uint32_t)NO_ERROR;
    if (relay_feedback_fault_mask != 0U) {
        result = (uint32_t)RELAY_CONTACT_FEEDBACK_ERROR;
    } else if (enabled != 0U) {
        if (relay_output_initialized == 0U) {
            result = (uint32_t)STATE_SWITCH;
        } else if (Cpu2Board_GetRevision() != CPU2_BOARD_LEGACY) {
            const uint32_t sample_age = HAL_GetTick() - relay_feedback_snapshot.sample_tick;
            if ((relay_feedback_snapshot.monitored_mask != enabled) ||
                ((relay_feedback_snapshot.confirmed_mask & enabled) != enabled) ||
                (sample_age > RELAY_FEEDBACK_MAX_AGE_MS)) {
                /* 确认未完成时暂缓启动，反馈超时由 TIM4 监测锁存故障。 */
                result = (uint32_t)STATE_SWITCH;
            }
        } else { /* V1 的驱动初始化已经完成。 */ }
    } else { /* No action. */ }
    RelayOutput_ExitCritical(primask);
    return result;
}

/*
 * 函数用途：在原反馈稳定窗口内保留当前测量调用，避免受理命令后因暂未就绪而丢弃。
 * 调用场景：普通测量分派的线程态启动阶段；不探测传感器、不发运动或输出命令。
 * 关键约束：沿用反馈超时上限；每毫秒让出给既有中断监督，新命令或交接立即打断。
 */
uint32_t RelayOutput_WaitMeasurementStart(void)
{
    const uint32_t started = HAL_GetTick();
    uint32_t result;

    /* 屏蔽态不能等待由中断推进的反馈和时钟，按原调用条件错误返回。 */
    if ((__get_IPSR() | __get_PRIMASK() | __get_BASEPRI() | __get_FAULTMASK()) != 0U) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    for (;;) {
        result = RelayOutput_CheckMeasurementStart();
        if (result != (uint32_t)STATE_SWITCH) {
            return result;
        }
        if (HasEffectiveCommandSwitchRequest()) {
            return (uint32_t)STATE_SWITCH;
        }
        if ((HAL_GetTick() - started) >= RELAY_FEEDBACK_TIMEOUT_MS) {
            /* 监督未给出新鲜确认时有界失败，不能把缺失反馈当作已就绪。 */
            return (uint32_t)RELAY_CONTACT_FEEDBACK_ERROR;
        }
        HAL_Delay(1U);
    }
}

/*
 * 函数用途：一次复制实际触点观察及当前确认/故障掩码。
 * 调用场景：主循环诊断，只读，不授予运动或安全输出权限。
 * 关键约束：短临界区复制，保留原PRIMASK；空输出不执行。
 */
void RelayOutput_GetFeedbackSnapshot(RelayOutputFeedbackSnapshot *snapshot)
{
    uint32_t primask;
    if (snapshot == NULL) {
        return;
    }
    primask = RelayOutput_EnterCritical();
    *snapshot = relay_feedback_snapshot;
    RelayOutput_ExitCritical(primask);
}

void RelayOutput_ReadPresentation(RelayOutputPresentation *snapshot)
{
    RelayOutputPresentation result = {0};
    const uint32_t primask = RelayOutput_EnterCritical();
    const uint32_t now = HAL_GetTick();
    const SafetyOutputAccessResult admission = SafetyOutputAccess_CheckOrdinaryAdmission();

    if (admission == SAFETY_OUTPUT_ACCESS_GRANTED) {
        result.alarm_mask = (uint8_t)g_measurement.device_status.relay_alarm_action_mask;
        result.alarm_inhibited = (uint8_t)g_measurement.device_status.relay_alarm_inhibit_effective;
    } else {
        /* 兼容报警位在接管/输出命令不明时对安全通道报告报警。 */
        for (uint32_t channel = 0U; channel < RELAY_OUTPUT_COUNT; ++channel) {
            if (g_deviceParams.relayAlarm[channel].operating_mode == RELAY_ALARM_OPERATING_OUTPUT_SIL) {
                result.alarm_mask |= (uint8_t)(1U << channel);
            }
        }
    }

    if ((admission == SAFETY_OUTPUT_ACCESS_GRANTED) && (relay_output_updating == 0U) &&
        (relay_ordinary_command_valid != 0U) && (relay_output_initialized != 0U) &&
        !DeviceParams_IsReloadInProgress()) {
        result.available = 1U;
        result.enabled_mask = relay_ordinary_enabled_mask;
        result.invalid_mask = relay_ordinary_invalid_mask;
        result.command_known_mask = UINT8_C(0x0F);
        result.command_mask = relay_feedback_snapshot.command_mask;
        if (Cpu2Board_GetRevision() == CPU2_BOARD_RELAY_EXPANSION) {
            result.monitored_mask = result.enabled_mask;
            if ((now - relay_feedback_snapshot.sample_tick) <= RELAY_FEEDBACK_MAX_AGE_MS) {
                result.confirmed_mask = relay_feedback_snapshot.confirmed_mask;
            }
            result.fault_mask = (uint8_t)(relay_feedback_snapshot.fault_mask & result.enabled_mask);
        }
    }
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
    else if ((admission == SAFETY_OUTPUT_ACCESS_CLOSED) && (relay_output_updating == 0U)) {
        const AppInterfaceBoardCoordinatorPhase phase = AppInterfaceBoardCoordinator_GetPhase();
        const RelaySafetyPresentation *observed = &relay_safety_presentation;

        if ((phase == APP_INTERFACE_BOARD_COORDINATOR_RUNNING) ||
            (phase == APP_INTERFACE_BOARD_COORDINATOR_FAULT)) {
            result.available = 1U;
            result.safety_owner = 1U;
            result.enabled_mask = RelayOutput_EnabledMask();
            result.monitored_mask = result.enabled_mask;
            result.command_known_mask = observed->command_known_mask;
            result.command_mask = observed->command_mask;
            if ((now - observed->sample_tick) <= RELAY_FEEDBACK_MAX_AGE_MS) {
                result.confirmed_mask = observed->confirmed_mask;
            }
            result.fault_mask = observed->fault_mask;
            if ((observed->command_known_mask != 0U) &&
                ((now - observed->issued_tick) >= observed->budget_ms)) {
                result.fault_mask |= (uint8_t)(observed->participating_mask & ~observed->confirmed_mask);
            }
            result.alarm_mask &= (uint8_t)~result.command_mask;
        }
    }
#endif
    *snapshot = result;
    RelayOutput_ExitCritical(primask);
}

/**
 * @brief 请求清除四路继电器锁存报警。
 * @note 可由主循环调用；只写一次性运行请求，不保存到FRAM。
 */
void RelayOutput_RequestClearAllLatchedAlarms(void)
{
    const uint32_t primask = RelayOutput_EnterCritical();
    const SafetyOutputAccessLease lease = RelayOutput_TryBeginService();

    /* 保留原四路请求同一短临界区，不在关闭后留下可由旧普通更新消费的新请求。 */
    if (lease.result == SAFETY_OUTPUT_ACCESS_GRANTED) {
        for (uint32_t channel = 0U; channel < RELAY_ALARM_CHANNEL_COUNT; channel++) {
            g_deviceParams.relayAlarm[channel].clear_alarm = (uint32_t)RELAY_ALARM_CLEAR_YES;
        }
        RelayOutput_EndService(lease);
    }
    RelayOutput_ExitCritical(primask);
}


/**
 * @brief 根据最新测量值、故障和报警配置刷新四路继电器输出。
 */
void RelayOutput_Update(void)
{
    uint8_t mask;
    SafetyOutputAccessLease lease;

    /* 参数重载期间保持上一轮物理输出，避免 TIM4 读取归一化中的参数或写穿一次性清锁存字段。 */
    if (DeviceParams_IsReloadInProgress()) {
        return;
    }

    if ((((relay_output_initialized == 0U)) ? 1 : (((relay_output_updating != 0U)) ? 1 : 0))) {
        return;
    }

    lease = RelayOutput_TryBeginService();
    if (lease.result != SAFETY_OUTPUT_ACCESS_GRANTED) {
        /* 登记覆盖报警计算、清锁存消费和状态发布，不能等到写 GPIO 才登记。 */
        return;
    }
    relay_output_updating = 1U;
    mask = RelayOutput_BuildStateMask();
    RelayOutput_WriteMask(mask);
    relay_output_updating = 0U;
    RelayOutput_EndService(lease);
}

/**
 * @brief 按逻辑动作和触点类型设置指定继电器通道。
 *
 * @param channel 零基通道号。合法范围为 0～3，用于选择四路继电器配置、运行态、锁存命令和物理输出。
 * @param active 目标活动状态，true 表示活动。
 */
void RelayOutput_SetChannel(RelayOutputChannel channel, uint8_t active)
{
    uint8_t mask;
    SafetyOutputAccessLease lease;

    if ((relay_output_initialized == 0U) || (channel >= RELAY_OUTPUT_COUNT)) {
        return;
    }

    lease = RelayOutput_TryBeginService();
    if (lease.result != SAFETY_OUTPUT_ACCESS_GRANTED) {
        /* 读取旧掩码前先登记，防止普通刷新与直接设置交叉覆盖四路状态。 */
        return;
    }
    mask = relay_output_state_mask;
    if (active != 0U) {
        mask |= (uint8_t)(1U << (uint32_t)channel);
    } else {
        mask &= (uint8_t)~(uint8_t)(1U << (uint32_t)channel);
    }

    RelayOutput_WriteMask(mask);
    RelayOutput_EndService(lease);
}

/**
 * @brief 返回四路继电器当前逻辑动作的位掩码。
 * @return 返回四路继电器当前逻辑动作的位掩码对应的位掩码；各位含义由相邻枚举或宏定义。
 */
uint8_t RelayOutput_GetStateMask(void)
{
    return relay_output_state_mask;
}

/**
 * @brief 复制指定通道的继电器报警运行态快照。
 *
 * @param channel 零基通道号。合法范围为 0～3，用于选择四路继电器配置、运行态、锁存命令和物理输出。
 * @return 成功时返回指向复制指定通道的继电器报警运行态快照的指针；输入非法或未找到匹配项时返回 NULL。
 */
const volatile RelayAlarmRuntimeState *RelayOutput_GetRuntimeState(uint32_t channel)
{
    if (channel >= RELAY_ALARM_CHANNEL_COUNT) {
        return NULL;
    }
    return &g_measurement.relay_alarm_runtime[channel];
}

#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
#include "../Safety/Internal/Port/safety_output_access_internal.h"
#include "../Sensor/Protocols/SensorSafe/Profiles/sensor_safe_profile_dm4.h"
#include "../Sensor/Protocols/SensorSafe/Profiles/sensor_safe_profile.h"

static SafetyBoardOutputIoOps relay_safety_ops;
static uint8_t relay_safety_prepared;

/* 一次性绑定Debug输出核权回调，不改GPIO。 */
uint32_t RelayOutput_SafetyPrepare(const SafetyBoardOutputIoOps *ops)
{
    if ((ops == NULL) || (ops->Check == NULL) || (ops->Clock == NULL) ||
        (relay_safety_prepared != 0U)) { return SYSTEM_CALL_CONDITION_ERROR; }
    relay_safety_ops = *ops;
    relay_safety_prepared = 1U;
    return NO_ERROR;
}

/* 核原票及实际时钟窗口，失败不能继续读写触点。 */
static uint32_t RelayOutput_SafetyCheck(const SafetyBoardOutputIoRequest *request,
    uint64_t *now_ms)
{
    const SensorSafeProfileKey key = { SENSOR_SAFE_DM4_SENSOR_TYPE,
        SENSOR_SAFE_DM4_PROFILE_ID, SENSOR_SAFE_DM4_PROFILE_VERSION,
        SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER };
    const SensorSafeProfileContract *contract = NULL;
    if ((Cpu2Board_GetRevision() != CPU2_BOARD_RELAY_EXPANSION) ||
        (SensorSafeProfile_Lookup(&key, 1U, &contract) != SENSOR_SAFE_OK)) {
        return SYSTEM_CALL_CONDITION_ERROR;
    }
    if ((relay_safety_prepared == 0U) || (request == NULL) ||
        (request->owner == NULL) || (request->ticket == 0U) ||
        (request->generation == 0U) || (request->action_id == 0U) ||
        ((request->scope != SAFETY_BOARD_OUTPUT_IO_ACTION) &&
         (request->scope != SAFETY_BOARD_OUTPUT_IO_RECOVERY_READ)) ||
        ((request->scope == SAFETY_BOARD_OUTPUT_IO_RECOVERY_READ) &&
         ((request->action_id != UINT32_MAX) || (request->maintenance_sequence == 0U))) ||
        (relay_safety_ops.Check(relay_safety_ops.context, request) != 1U) ||
        (relay_safety_ops.Clock(relay_safety_ops.context, now_ms) != 1U) ||
        (*now_ms == UINT64_MAX) || (*now_ms >= request->deadline_ms)) {
        return SYSTEM_CALL_CONDITION_ERROR;
    }
    return NO_ERROR;
}

/* 线程内取得原驱动访问，普通活动票不能替代安全权。 */
static uint32_t RelayOutput_SafetyBegin(const SafetyBoardOutputIoRequest *request)
{
    uint64_t now_ms = 0U;
    uint32_t primask;
    uint32_t result = RelayOutput_SafetyCheck(request, &now_ms);
    if (result != NO_ERROR) { return result; }
    primask = __get_PRIMASK();
    if ((__get_IPSR() != 0U) || (primask != 0U) || (__get_BASEPRI() != 0U) ||
        (__get_FAULTMASK() != 0U)) { return SYSTEM_CALL_CONDITION_ERROR; }
    __disable_irq();
    if ((relay_output_updating != 0U) ||
        (SafetyOutputAccess_GetCloseStatus() != SAFETY_OUTPUT_CLOSE_QUIESCENT) ||
        (SafetyOutputAccess_GetOrdinaryActivityCloseStatus() != SAFETY_OUTPUT_CLOSE_QUIESCENT)) {
        __set_PRIMASK(primask);
        return SYSTEM_CALL_CONDITION_ERROR;
    }
    relay_output_updating = 1U;
    __set_PRIMASK(primask);
    return NO_ERROR;
}

/* 结束该次继电器驱动访问，不发布总恢复完成。 */
static void RelayOutput_SafetyEnd(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    relay_output_updating = 0U;
    __set_PRIMASK(primask);
}

/* 仅同一动作与实际写入之后的采样可更新安全输出显示。 */
static uint8_t RelayOutput_SafetyPresentationMatches(const SafetyBoardOutputIoRequest *request)
{
    const SafetyBoardOutputIoRequest *applied = &relay_safety_presentation.request;

    return (uint8_t)((request->scope == SAFETY_BOARD_OUTPUT_IO_ACTION) &&
        (request->owner == applied->owner) && (request->ticket == applied->ticket) &&
        (request->generation == applied->generation) && (request->action_id == applied->action_id));
}

static void RelayOutput_SafetyPresentFeedback(const SafetyBoardRelayObservation *feedback)
{
    RelaySafetyPresentation *snapshot = &relay_safety_presentation;
    const uint32_t now = HAL_GetTick();
    const uint32_t command = snapshot->command_mask;
    const uint32_t matches = ~((feedback->no_high_mask ^ command) |
                               (feedback->nc_high_mask ^ ~command));

    if ((now - snapshot->sample_tick) > RELAY_FEEDBACK_MAX_AGE_MS) {
        snapshot->confirmed_mask = 0U;
        snapshot->matching_mask = 0U;
    }
    for (uint32_t channel = 0U; channel < RELAY_OUTPUT_COUNT; ++channel) {
        const uint8_t bit = (uint8_t)(1U << channel);

        if ((snapshot->command_known_mask & bit) == 0U) {
            continue;
        }
        if ((matches & bit) == 0U) {
            snapshot->matching_mask &= (uint8_t)~bit;
            snapshot->confirmed_mask &= (uint8_t)~bit;
        } else if ((snapshot->matching_mask & bit) == 0U) {
            snapshot->matching_mask |= bit;
            snapshot->matching_since[channel] = now;
        } else if ((now - snapshot->matching_since[channel]) >= RELAY_OUTPUT_FEEDBACK_STABLE_MS) {
            snapshot->confirmed_mask |= bit;
        }
    }
    snapshot->sample_tick = now;
}

/* 原动作窗内只写参与的继电器，成功才返回实际时间。 */
uint32_t RelayOutput_SafetyWriteMask(const SafetyBoardOutputIoRequest *request,
    uint32_t participating_mask, uint32_t coil_high_mask, uint64_t *out_applied_at_ms)
{
    uint32_t channel;
    uint64_t now_ms = 0U;
    uint32_t result;
    if ((request == NULL) || (request->scope != SAFETY_BOARD_OUTPUT_IO_ACTION) ||
        (out_applied_at_ms == NULL) || (participating_mask == 0U) ||
        ((participating_mask & ~15UL) != 0U) || ((coil_high_mask & ~participating_mask) != 0U)) {
        return SYSTEM_CALL_CONDITION_ERROR;
    }
    *out_applied_at_ms = 0U;
    result = RelayOutput_SafetyBegin(request);
    if (result != NO_ERROR) { return result; }
    /* 交接后原普通命令和确认已不能代表实物。 */
    relay_ordinary_command_valid = 0U;
    relay_feedback_snapshot.confirmed_mask = 0U;
    (void)memset(relay_feedback_channels, 0, sizeof(relay_feedback_channels));
    relay_safety_presentation = (RelaySafetyPresentation){0};
    relay_safety_presentation.request = *request;
    relay_safety_presentation.participating_mask = (uint8_t)participating_mask;
    for (channel = 0U; channel < 4U; channel++) {
        if ((participating_mask & (1UL << channel)) == 0U) { continue; }
        result = RelayOutput_SafetyCheck(request, &now_ms);
        if (result != NO_ERROR) { break; }
        Cpu2Board_WriteRelay(channel, ((coil_high_mask & (1UL << channel)) != 0U) ? 1U : 0U);
    }
    if (result == NO_ERROR) { result = RelayOutput_SafetyCheck(request, &now_ms); }
    if (result == NO_ERROR) {
        const uint64_t remaining = request->deadline_ms - now_ms;

        *out_applied_at_ms = now_ms;
        relay_safety_presentation.applied_at_ms = now_ms;
        relay_safety_presentation.issued_tick = HAL_GetTick();
        relay_safety_presentation.budget_ms = (remaining <= UINT32_MAX) ?
            (uint32_t)remaining : UINT32_MAX;
        relay_safety_presentation.command_known_mask = (uint8_t)participating_mask;
        relay_safety_presentation.command_mask = (uint8_t)coil_high_mask;
    } else {
        relay_safety_presentation.fault_mask = (uint8_t)participating_mask;
    }
    RelayOutput_SafetyEnd();
    return result;
}

/* 只读取参与通道的真实触点反馈，忽略已关闭的输入。 */
uint32_t RelayOutput_SafetyReadFeedback(const SafetyBoardOutputIoRequest *request,
    uint32_t participating_mask, SafetyBoardRelayObservation *out_feedback)
{
    SafetyBoardRelayObservation feedback = {0};
    uint64_t now_ms = 0U;
    uint32_t channel;
    uint32_t result;
    if ((out_feedback == NULL) || (participating_mask == 0U) || ((participating_mask & ~15UL) != 0U)) {
        return SYSTEM_CALL_CONDITION_ERROR;
    }
    result = RelayOutput_SafetyBegin(request);
    if (result != NO_ERROR) { return result; }
    for (channel = 0U; channel < 4U; channel++) {
        if ((participating_mask & (1UL << channel)) == 0U) { continue; }
        result = RelayOutput_SafetyCheck(request, &now_ms);
        if (result != NO_ERROR) { break; }
        const Cpu2BoardRelayFeedback sampled = Cpu2Board_ReadRelayFeedback(channel);
        feedback.nc_high_mask |= (uint32_t)sampled.released_high << channel;
        feedback.no_high_mask |= (uint32_t)sampled.operated_high << channel;
    }
    if (result == NO_ERROR) { result = RelayOutput_SafetyCheck(request, &feedback.captured_at_ms); }
    if (RelayOutput_SafetyPresentationMatches(request) != 0U) {
        if ((result == NO_ERROR) &&
            (feedback.captured_at_ms > relay_safety_presentation.applied_at_ms) &&
            (participating_mask == relay_safety_presentation.command_known_mask)) {
            RelayOutput_SafetyPresentFeedback(&feedback);
        } else if (result != NO_ERROR) {
            relay_safety_presentation.fault_mask |= (uint8_t)participating_mask;
        } else { /* 同一时刻或不同通道集合的观察不发布。 */ }
    }
    RelayOutput_SafetyEnd();
    if (result == NO_ERROR) { *out_feedback = feedback; }
    return result;
}
#endif
