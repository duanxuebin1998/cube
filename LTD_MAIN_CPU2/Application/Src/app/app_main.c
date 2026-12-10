/*
 * @FilePath     : \CUBE\LTD_MAIN_CPU2\Application\Src\app_main.c
 * @Description  : 主函数
 * @Author       : Aubon
 * @Date         : 2026-02-03 14:06:14
 * @LastEditors  : Duan Xuebin
 * @LastEditTime : 2026-07-29 14:17:38
 * Copyright 2026 Aubon, All Rights Reserved.
 * 2026-02-03 14:06:14
 */

#include <stdint.h>
#include "app_main.h"
#include "app_interface_sensor.h"
#include "Protocols/SensorSafe/Platform/sensor_safe_uart6.h"
#include "sensor_uart6_owner.h"
#include "Protocols/Dm4/V4/multiparam_v4_communication.h"
#include "error_log.h"
#include "usart.h"
#include "stm32f4xx_it.h"
#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
#include "app_interface_engineering.h"
#include "app_interface_platform.h"
#include "app_interface_board_coordinator.h"
#include "cpu2_board.h"
#endif
#include "Protocols/SensorSafe/Core/sensor_safe_frame.h"
#include "main.h"
#include "system_parameter.h"
#include "motor_ctrl.h"
#include "measure.h"
#include "encoder.h"
#include "hart.h"
#include "hostcommu.h"

#include "ad5421.h"
#include "AoOutput/ao_output.h"
#include "sensor_service.h"

#include "Wireless/ch9141_at.h"
#include "fault_recovery.h"
#include "power_monitor.h"
#include "serial_command.h"
#include "../../Services/Relay/relay_output.h"
#include "Safety/Public/safety_runtime.h"
#if defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)
#include "Safety/Internal/Port/safety_output_access_internal.h"
#endif
#include "Protocols/SensorSafe/Profiles/sensor_safe_profile.h"
#include "Protocols/SensorSafe/Profiles/sensor_safe_profile_dm4.h"
#include "conditional_logic.h"
#include <string.h>
/**
 * @brief 判断错误码是否属于编码器故障范围。
 *
 * @param error_code 待记录、转换或判断的错误码。该整机错误码用于识别编码器类故障并选择启动或运行期处理路径。
 * @return true 表示错误码属于编码器通信、校验、就绪或持久化故障集合；否则返回 false。
 */
static uint8_t App_IsEncoderErrorCode(uint32_t error_code) {
	return Encoder_IsRuntimeFaultCode(error_code) ? 1U : 0U;
}

/* 唯一应用运行实例；值级调度不授予传感器、运动或输出硬件权限。 */
static SafetyRuntime s_interface_runtime;
static SafetyRuntimeResult s_interface_runtime_result = SAFETY_RUNTIME_RESULT_INVALID_ARGUMENT;
static uint64_t s_interface_runtime_now_ms = 0U;
static volatile uint32_t s_interface_runtime_last_tick = 0U;
static uint8_t s_interface_runtime_initialized = 0U;
static volatile uint8_t s_interface_clock_valid = 0U;
static volatile uint8_t s_interface_clock_started = 0U;
static volatile uint64_t s_interface_clock_now_ms = 0U;
static uint8_t s_interface_uart6_bound = 0U;

/* 服务上下文只由应用串行域持有；无真实配置时不调用 Init，更不触碰 UART。 */
static SensorSafeServiceContext s_interface_sensor;
/* 时钟故障独立保留原因为单调时间不可用，不归因为通信首帧超时。 */
static uint8_t s_interface_sensor_init_attempted = 0U;
#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
/* 原始帧模拟与实际UART传输分开绑定。 */
static AppInterfaceDm4Simulator s_interface_dm4_simulator;
/* 完整模拟对端与原应用服务共用控制/运行验收，不能作为板端UART或实物资格。 */
static AppInterfaceSimulationPeer s_interface_simulated_sensor;
static uint8_t s_interface_simulated_sensor_bound;
#endif
#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
static uint8_t s_interface_handover_start_pending;
/* 多个取消请求合并为当前活动的一次意图，不签发新运行身份。 */
static volatile uint8_t s_interface_cancel_pending;
/* 只保存本应用实际登记的原普通活动，供串行交接借读；不签发或转成安全运行资格。 */
static SafetyOutputActivityLease s_interface_ordinary_activity;
#endif

#if defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)
/* 普通任务只能在核实上次持久交接已关闭后启动；上电期间保持关闭。 */
static uint8_t s_interface_boot_blocked = 1U;
#endif

/* 只记录本启动期已尝试错误停机，绝不是停止成功或恢复资格。 */
static uint8_t s_ordinary_activity_fault_stop_attempted = 0U;

/*
 * 函数用途：普通活动账本失败时保留既有错误停机出口，避免门禁同时挡住慢停尝试。
 * 调用场景：普通主循环登记或归还失败后，已恢复中断且没有新业务准入。
 * 关键约束：每启动期只尝试一次；不清故障、不报告停止成功、不重开域或生成交接回执。
 */
static void App_AttemptOrdinaryActivityFaultStop(void)
{
    if (s_ordinary_activity_fault_stop_attempted == 0U) {
        s_ordinary_activity_fault_stop_attempted = 1U;
        FaultRecovery_Cancel("ordinary activity fault");
        HandleError();
    }
}

/*
 * 函数用途：解释普通活动登记或归还的实际结果，不修改账本、故障或停机动作。
 * 调用场景：主循环恢复中断并完成原停机尝试后调用；同一持续异常每5秒汇总一次。
 * 关键约束：关闭准入使用普通提示，不把安全交接当故障；恢复只说明登记恢复。
 */
static void App_ReportOrdinaryActivityResult(uint8_t ending,
    SafetyOutputAccessResult result, SafetyOutputActivityLease activity)
{
    static SafetyOutputAccessResult previous[2] = {
        SAFETY_OUTPUT_ACCESS_GRANTED, SAFETY_OUTPUT_ACCESS_RELEASED
    };
    static uint32_t repeats[2];
    static uint32_t last_print_tick[2];
    const uint8_t local_index = (ending != 0U) ? 1U : 0U;
    const SafetyOutputAccessResult expected = (ending != 0U) ?
        SAFETY_OUTPUT_ACCESS_RELEASED : SAFETY_OUTPUT_ACCESS_GRANTED;
    const uint32_t now = HAL_GetTick();
    const char *reason;
    char detail[224];

    if (result == expected) {
        if (previous[local_index] != expected) {
            /* 本文件提示输出仅供观察，不参与动作或故障判断。 */ (void)printf("普通调度\t时间：%lums\t阶段：%s恢复\t累计未完成：%lu次\t说明：仅登记恢复，不代表电机使能或测量重启\r\n",
                (uint32_t)now, (ending != 0U) ? "活动归还" : "活动登记",
                (uint32_t)repeats[local_index]);
        }
        previous[local_index] = expected;
        repeats[local_index] = 0U;
        return;
    }
    if (repeats[local_index] != UINT32_MAX) { ++repeats[local_index]; }
    if ((previous[local_index] == result) && ((now - last_print_tick[local_index]) < 5000U)) { return; }
    previous[local_index] = result;
    last_print_tick[local_index] = now;
    switch (result) {
    case SAFETY_OUTPUT_ACCESS_BUSY: reason = "已有活动在途"; break;
    case SAFETY_OUTPUT_ACCESS_CLOSED: reason = "普通任务准入已关闭"; break;
    case SAFETY_OUTPUT_ACCESS_STATE_ERROR: reason = "活动账本状态异常"; break;
    case SAFETY_OUTPUT_ACCESS_EXHAUSTED: reason = "活动编号已耗尽"; break;
    case SAFETY_OUTPUT_ACCESS_INVALID: reason = "活动凭据无效"; break;
    default: reason = "活动结果不符合当前阶段"; break;
    }
    const uint32_t log_current_command =
        (uint32_t)g_measurement.device_status.current_command;
    const uint32_t log_error_code =
        (uint32_t)g_measurement.device_status.error_code;
    (void)snprintf(detail, sizeof(detail),
        "时间=%lums，返回=%lu，原活动=%llu，累计=%lu，当前命令=%lu，原故障=0x%08lX",
        (uint32_t)now, (uint32_t)result, (uint64_t)activity.ticket,
        (uint32_t)repeats[local_index], log_current_command, log_error_code);
    if ((ending == 0U) && ((result == SAFETY_OUTPUT_ACCESS_BUSY) ||
                          (result == SAFETY_OUTPUT_ACCESS_CLOSED))) {
        (void)printf("普通调度\t阶段：等待准入\t原因：%s\t详情：%s\r\n", reason, detail);
    } else {
        /* 打印：系统活动登记/归还异常，保留实际结果、原故障和现有停止处理。 */
        (void)printf("错误\t阶段：错误报警\t模块：%s\t操作：%s\t原因：%s\t处理：%s\t详情：%s\r\n",
            ERROR_LOG_MODULE_SYSTEM,
            (ending != 0U) ? "归还普通活动" : "登记普通活动",
            reason,
            "不开始新业务，保持现有故障与停止处理",
            detail);
    }
}

/* 在首个普通后台动作前登记，短临界区不执行I/O。 */
static SafetyOutputActivityLease App_BeginOrdinaryActivity(void)
{
    const uint32_t primask = __get_PRIMASK();
    SafetyOutputActivityLease activity;

    __disable_irq();
    activity = SafetyOutputAccess_TryBeginOrdinaryActivity();
#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
    if (activity.result == SAFETY_OUTPUT_ACCESS_GRANTED) { s_interface_ordinary_activity = activity; }
#endif
    if (((
            ((activity.result == SAFETY_OUTPUT_ACCESS_STATE_ERROR) ||
                     (activity.result == SAFETY_OUTPUT_ACCESS_EXHAUSTED))) ? ((
            (g_measurement.device_status.error_code == (uint32_t)NO_ERROR)) ? 1 : 0) : 0)) {
        g_measurement.device_status.error_code = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    __set_PRIMASK(primask);
    return activity;
}

#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
/*
 * 函数用途：借读应用当前实际持有的普通活动，不申请或归还资源。
 * 调用场景：线程受理安全交接前采集旧普通运行快照。
 * 关键约束：返回1只表示存在原票，调用者仍须检查真实核权结果；错误时不能另申请替代票。
 */
uint8_t App_ReadCurrentOrdinaryActivity(SafetyOutputActivityLease *activity)
{
    const uint32_t primask = __get_PRIMASK();
    uint8_t present;
    if (activity == NULL || __get_IPSR() != 0U) { return 0U; }
    __disable_irq();
    *activity = s_interface_ordinary_activity;
    present = (uint8_t)(activity->ticket != 0U);
    if (present != 0U) { activity->result = SafetyOutputAccess_CheckOrdinaryActivity(*activity); }
    __set_PRIMASK(primask);
    return present;
}
#endif

/* 原票仍在途且新工作准入开放，才开始下一后台、恢复或业务步骤。 */
static bool App_CanStartOrdinaryWork(SafetyOutputActivityLease activity)
{
    const uint32_t primask = __get_PRIMASK();
    bool admitted;

    __disable_irq();
#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
    /* 交接受理或不确定故障收容后，只允许旧活动返回，不能因账本仍开放而开始普通恢复/保存。 */
    admitted = ((((
        ((
            (App_IsInterfaceLevelActive() == 0U)) ? ((
            (SafetyOutputAccess_CheckOrdinaryActivity(activity) ==
             SAFETY_OUTPUT_ACCESS_GRANTED)) ? 1 : 0) : 0)) != 0)) ? ((
        (SafetyOutputAccess_CheckOrdinaryAdmission() ==
         SAFETY_OUTPUT_ACCESS_GRANTED)) ? 1 : 0) : 0);
#else
    admitted = ( ((
        (SafetyOutputAccess_CheckOrdinaryActivity(activity) ==
         SAFETY_OUTPUT_ACCESS_GRANTED)) ? ((
        (SafetyOutputAccess_CheckOrdinaryAdmission() ==
         SAFETY_OUTPUT_ACCESS_GRANTED)) ? 1 : 0) : 0)) != 0;
#endif
    __set_PRIMASK(primask);
    return admitted;
}

/*
 * 函数用途：在应用串行域扩展 HAL 单调计时，供运行核及接收分发共用。
 * 调用场景：主循环和线程态传感器入口；取模差仅处理相邻采集间的一次回绕。
 * 关键约束：溢出或非法调用域使本轮失败；该软件时基尚不构成板级时序资格。
 */
/* ISR 只采集统一时钟；故障交应用线程收容，不在 ISR 操作 Service。 */
static uint8_t App_CaptureInterfaceTime(const void *context, uint64_t *now_ms)
{
    uint32_t primask;
    uint32_t tick;
    uint32_t elapsed;
    uint8_t captured = 0U;

    (void)context;
    if (now_ms == NULL) {
        return 0U;
    }
    *now_ms = 0U;
    primask = __get_PRIMASK();
    __disable_irq();
    if ((((s_interface_clock_started != 0U)) ? (((s_interface_clock_valid != 0U)) ? 1 : 0) : 0)) {
        tick = HAL_GetTick();
        elapsed = tick - s_interface_runtime_last_tick;
        if ((uint64_t)elapsed < (UINT64_MAX - s_interface_clock_now_ms)) {
            s_interface_clock_now_ms += elapsed;
            s_interface_runtime_last_tick = tick;
            *now_ms = s_interface_clock_now_ms;
            captured = 1U;
        } else {
            s_interface_clock_valid = 0U;
        }
    }
    __set_PRIMASK(primask);
    return captured;
}

/* 各真实端口显式绑定同一回调，避免各自扩展 HAL 计数形成不同时间域。 */
uint8_t App_CaptureInterfaceMonotonicClock(void *context, uint64_t *out_now_ms)
{
    return App_CaptureInterfaceTime(context, out_now_ms);
}

uint8_t App_CaptureUart6MonotonicClock(SensorSafeUart6ClockContext *context, uint64_t *out_now_ms)
{
    (void)context;
    return App_CaptureInterfaceMonotonicClock(NULL, out_now_ms);
}

static uint8_t App_CaptureSensorClientClock(SensorSafeClientClockContext *context, uint64_t *out_now_ms)
{
    (void)context;
    return App_CaptureInterfaceMonotonicClock(NULL, out_now_ms);
}

/* 主循环扩展原单调时间，错误不补造安全时刻。 */
static uint8_t App_UpdateInterfaceTime(void)
{
    uint64_t now_ms = 0U;

    if ((__get_IPSR() != 0U) || (__get_PRIMASK() != 0U)) {
        return 0U;
    }
    if (App_CaptureInterfaceTime(NULL, &now_ms) == 0U) {
        s_interface_runtime_initialized = 0U;
        s_interface_runtime_result = SAFETY_RUNTIME_RESULT_INVALID_ARGUMENT;
        SensorSafeService_Lock(&s_interface_sensor, SENSOR_SAFE_DEADLINE_EXPIRED);
        return 0U;
    }
    /* 线程值与 ISR 共用扩展器分开，避免线程撕裂读取 ISR 正在更新的 64 位值。 */
    s_interface_runtime_now_ms = now_ms;
    return 1U;
}

/* 一次 Init 尝试后不再重置上下文；无真实配置则保持未配置状态。 */
static SensorSafeResult App_ConfigureInterfaceSensorContract(
    const SensorSafeTransportOps *transport_ops,
    const SensorSafeEndpointConfig *endpoint_configs,
    size_t endpoint_count, const SensorSafeProfileContract *candidate)
{
    SensorSafeResult result;
    if (App_UpdateInterfaceTime() == 0U) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    if ((s_interface_runtime_initialized == 0U) ||
        (s_interface_runtime.state != SAFETY_RUNTIME_STATE_IDLE) ||
        (s_interface_sensor_init_attempted != 0U)) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    if ((transport_ops == NULL) || (transport_ops->send == NULL) ||
        (transport_ops->receive == NULL) || (transport_ops->platform_context == NULL) ||
        (endpoint_configs == NULL) || (endpoint_count == 0U) ||
        (endpoint_count > SENSOR_SAFE_ENDPOINT_COUNT)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
    if (candidate != NULL) {
        if (endpoint_count != 1U) { return SENSOR_SAFE_INVALID_ARGUMENT; }
        s_interface_sensor_init_attempted = 1U;
        result = SensorSafeService_InitCandidate(&s_interface_sensor, transport_ops, endpoint_configs, candidate);
    } else
#else
    (void)candidate;
#endif
    {
        s_interface_sensor_init_attempted = 1U;
        result = SensorSafeService_Init(&s_interface_sensor, transport_ops, endpoint_configs, endpoint_count);
    }
    if (result == SENSOR_SAFE_OK) {
        /* SSC1 校验完成须使用主控真实时钟。 */
        s_interface_sensor.client.read_clock = App_CaptureSensorClientClock;
    }
    return result;
}

/* 原服务入口不接收候选配置，普通固件仍走原生产服务。 */
SensorSafeResult App_ConfigureInterfaceSensor(
    const SensorSafeTransportOps *transport_ops,
    const SensorSafeEndpointConfig *endpoint_configs, size_t endpoint_count)
{
    return App_ConfigureInterfaceSensorContract(transport_ops, endpoint_configs, endpoint_count, NULL);
}

/* 真实 UART6 绑定缺少交接权威或时序预算时不配置，更不启动硬件。 */
#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
/* 只绑定应用实际已配置服务及统一时钟，不能借配置操作取得硬件权限。 */
/* 恢复动作只能释放自己的真实接收端口，不能据此宣布普通模式已恢复。 */
SensorSafeResult App_ReleaseInterfaceUart6ForRestore(
    const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *restore_action)
{
    uint64_t issued_at_ms = 0U;
    uint64_t deadline_ms = 0U;
    if ((restore_action == NULL) ||
        (restore_action->type != SAFETY_RUNTIME_ACTION_RESTORE_READY) ||
        (AppInterfaceEngineering_ReadActionWindow(activity, restore_action,
            &issued_at_ms, &deadline_ms) != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (App_UpdateInterfaceTime() == 0U) ||
        (s_interface_runtime_now_ms < issued_at_ms) ||
        (s_interface_runtime_now_ms >= deadline_ms)) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    return SensorSafeUart6_DeactivateForService(&s_interface_sensor, deadline_ms);
}

/* 初始化时准备唯一SensorSafe端口，不发送控制或启动流。 */
AppInterfaceEngineeringPortResult App_PrepareInterfaceSensorPort(
    AppInterfaceSensorPortContext *port, SensorSafeIdentityContext *identity,
    uint8_t endpoint_index,
    AppInterfaceEngineeringPortResult (*check_activity)(
        void *, const AppInterfaceEngineeringActivity *),
    void *activity_context, const AppInterfaceSensorContract *contract)
{
    if ((App_UpdateInterfaceTime() == 0U) ||
        (s_interface_sensor.initialized == 0U) ||
        (s_interface_runtime.state != SAFETY_RUNTIME_STATE_IDLE) ||
        (AppInterfaceEngineering_IsActive() != 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    return AppInterfaceSensorPort_Prepare(port, &s_interface_sensor, identity,
        endpoint_index, check_activity, activity_context,
        App_CaptureInterfaceMonotonicClock, NULL, contract);
}

#endif

#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
/* 完整模拟收发只绑定原服务的通用回调；真实START准入和资源owner不改、不另建服务。 */
SensorSafeResult App_ConfigureInterfaceSimulatedSensor(
    const AppInterfaceSimulationPeerConfig *config, const SensorSafeDm4Payload *sample)
{
    SensorSafeTransportOps ops = {0};
    SensorSafeEndpointConfig endpoint = {0};
    SensorSafeResult result;
    if (config == NULL || sample == NULL) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    if (__get_IPSR() != 0U || __get_PRIMASK() != 0U || __get_BASEPRI() != 0U || __get_FAULTMASK() != 0U ||
        s_interface_uart6_bound != 0U || SensorSafeUart6_IsActive() != 0U ||
        s_interface_dm4_simulator.enabled != 0U || s_interface_simulated_sensor_bound != 0U ||
        s_interface_sensor_init_attempted != 0U || s_interface_runtime.state != SAFETY_RUNTIME_STATE_IDLE ||
        AppInterfaceEngineering_IsActive() != 0U || App_UpdateInterfaceTime() == 0U) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    result = AppInterfaceSimulationPeer_Init(&s_interface_simulated_sensor, config, sample);
    if (result != SENSOR_SAFE_OK) { return result; }
    result = AppInterfaceSimulationPeer_BindTransport(&s_interface_simulated_sensor,
        App_CaptureInterfaceMonotonicClock, NULL, &ops);
    if (result != SENSOR_SAFE_OK) { return result; }
    /* 端点逐字段来自调用方同一份模拟配置；不生成默认身份、摘要或实物资格。 */
    endpoint.address = config->sensor_address; endpoint.sensor_type = config->key.sensor_type;
    endpoint.device_id = config->device_id; endpoint.profile_key = config->key;
    endpoint.profile_catalog_crc32 = config->catalog_crc32;
    endpoint.profile_config_crc32 = config->profile_config_crc32;
    endpoint.safety_param_crc32 = config->safety_param_crc32;
    result = App_ConfigureInterfaceSensor(&ops, &endpoint, 1U);
    if (result == SENSOR_SAFE_OK) { s_interface_simulated_sensor_bound = 1U; }
    return result;
}

/* 仅绑定模拟线数据源，不取得UART或活动所有权。 */
SensorSafeResult App_ConfigureInterfaceDm4Simulator(
    const SensorSafeRuntimeReportFields *identity, const SensorSafeDm4Payload *sample,
    uint64_t first_sof_ms, uint32_t period_ms)
{
    if ((__get_IPSR() != 0U) || (__get_PRIMASK() != 0U) ||
        (__get_BASEPRI() != 0U) || (__get_FAULTMASK() != 0U) ||
        (s_interface_uart6_bound != 0U) || (SensorSafeUart6_IsActive() != 0U) ||
        (s_interface_dm4_simulator.enabled != 0U) || (s_interface_simulated_sensor_bound != 0U) ||
        (s_interface_runtime.state != SAFETY_RUNTIME_STATE_IDLE) ||
        (AppInterfaceEngineering_IsActive() != 0U) ||
        (App_UpdateInterfaceTime() == 0U) || (first_sof_ms < s_interface_runtime_now_ms)) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    return AppInterfaceDm4Simulator_Init(&s_interface_dm4_simulator,
        identity, sample, first_sof_ms, period_ms);
}

/* 只更新Debug模拟字节源，不取得实际UART所有权。 */
SensorSafeResult App_UpdateInterfaceDm4Simulator(const SensorSafeDm4Payload *sample)
{
    if ((__get_IPSR() != 0U) || (__get_PRIMASK() != 0U) ||
        (__get_BASEPRI() != 0U) || (__get_FAULTMASK() != 0U)) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    return AppInterfaceDm4Simulator_SetSample(&s_interface_dm4_simulator, sample);
}

/* 只停止模拟源，不作为实际STOP或恢复证明。 */
void App_StopInterfaceDm4Simulator(void)
{
    if ((__get_IPSR() == 0U) && (__get_PRIMASK() == 0U) &&
        (__get_BASEPRI() == 0U) && (__get_FAULTMASK() == 0U)) {
        AppInterfaceDm4Simulator_Stop(&s_interface_dm4_simulator);
    }
}
#endif

/* 绑定原UART6时间/发送回调，仍由原资格和串口owner核权。 */
static SensorSafeResult App_ConfigureInterfaceUart6Contract(
    SensorSafeUart6AuthorityFn authority, SensorSafeUart6AuthorityContext *authority_context,
    uint32_t tx_budget_ms,
    const SensorSafeEndpointConfig *endpoint_configs, size_t endpoint_count,
    const SensorSafeProfileContract *candidate)
{
    SensorSafeTransportOps ops;
    SensorSafeResult result;

    if ((authority == NULL) || (tx_budget_ms == 0U) ||
        (tx_budget_ms == UINT32_MAX) || (endpoint_configs == NULL) ||
        (endpoint_count == 0U) || (endpoint_count > SENSOR_SAFE_ENDPOINT_COUNT)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if ((App_UpdateInterfaceTime() == 0U) ||
        (s_interface_sensor_init_attempted != 0U) ||
        (s_interface_runtime.state != SAFETY_RUNTIME_STATE_IDLE)) {
        return SENSOR_SAFE_STATE_ERROR;
    }
#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
    if (s_interface_dm4_simulator.enabled != 0U || s_interface_simulated_sensor_bound != 0U) {
        return SENSOR_SAFE_STATE_ERROR;
    }
#endif
    result = SensorSafeUart6_Prepare(&App_CaptureUart6MonotonicClock, NULL,
                                    authority, authority_context, tx_budget_ms);
    if (result == SENSOR_SAFE_OK) {
        result = SensorSafeUart6_GetOps(&ops);
    }
    if (result == SENSOR_SAFE_OK) {
        result = App_ConfigureInterfaceSensorContract(&ops, endpoint_configs, endpoint_count, candidate);
    }
    if (result == SENSOR_SAFE_OK) {
        s_interface_uart6_bound = 1U;
    }
    return result;
}

/* 原UART绑定入口保持生产服务选择，不从Debug默认配置自动放宽。 */
SensorSafeResult App_ConfigureInterfaceUart6(
    SensorSafeUart6AuthorityFn authority, SensorSafeUart6AuthorityContext *authority_context, uint32_t tx_budget_ms,
    const SensorSafeEndpointConfig *endpoint_configs, size_t endpoint_count)
{
    return App_ConfigureInterfaceUart6Contract(authority, authority_context, tx_budget_ms,
        endpoint_configs, endpoint_count, NULL);
}

#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
/* 显式候选只替换服务合同，复用原UART、时钟和一次性配置流程。 */
SensorSafeResult App_ConfigureInterfaceCandidateUart6(
    SensorSafeUart6AuthorityFn authority, SensorSafeUart6AuthorityContext *authority_context, uint32_t tx_budget_ms,
    const SensorSafeEndpointConfig *endpoint, const SensorSafeProfileContract *candidate)
{
    if (candidate == NULL || candidate->production_admitted != 0U) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    return App_ConfigureInterfaceUart6Contract(authority, authority_context, tx_budget_ms, endpoint, 1U, candidate);
}
#endif

/* 当前时间不可核实时不能把输入时间写入后续 STOP/静默窗口。 */
static SensorSafeResult App_CheckInterfaceSensorReceiveTime(
    uint64_t rx_sof_time_ms,
    uint64_t rx_complete_time_ms)
{
    if ((rx_sof_time_ms > rx_complete_time_ms) ||
        (rx_complete_time_ms > s_interface_runtime_now_ms) ||
        (rx_complete_time_ms < s_interface_sensor.last_frame_attempt_complete_ms)) {
        SensorSafeService_Lock(&s_interface_sensor, SENSOR_SAFE_INVALID_ARGUMENT);
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    return SENSOR_SAFE_OK;
}

/* 完整帧分发仍由原 Service 验证 CRC、身份、事务、会话和 Profile。 */
static SensorSafeResult App_HandleInterfaceSensorFrame(
    const uint8_t *frame,
    size_t frame_len,
    uint64_t rx_sof_time_ms,
    uint64_t rx_complete_time_ms)
{
    SensorSafeResult result;
    uint8_t candidate_len = 0U;

    if ((App_UpdateInterfaceTime() == 0U) ||
        (s_interface_sensor.initialized == 0U)) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    result = App_CheckInterfaceSensorReceiveTime(rx_sof_time_ms, rx_complete_time_ms);
    if (result != SENSOR_SAFE_OK) {
        return result;
    }
    result = SensorSafeFrame_PeekLength(frame, frame_len, &candidate_len);
    if ((result == SENSOR_SAFE_OK) && ((size_t)candidate_len != frame_len)) {
        result = SENSOR_SAFE_BAD_LENGTH;
    }
    if ((result == SENSOR_SAFE_OK) &&
        (frame[SENSOR_SAFE_CTRL_OFFSET_FRAME_TYPE] == SENSOR_SAFE_CTRL_REQ_FRAME_TYPE)) {
        result = SENSOR_SAFE_BAD_FRAME_TYPE;
    }
    if (result != SENSOR_SAFE_OK) {
        SensorSafeService_ReportReceiveError(&s_interface_sensor, result,
                                             rx_complete_time_ms);
        return result;
    }
    if (frame[SENSOR_SAFE_CTRL_OFFSET_FRAME_TYPE] == SENSOR_SAFE_CTRL_RSP_FRAME_TYPE) {
        result = SensorSafeService_HandleControlResponse(
            &s_interface_sensor, frame, frame_len, rx_complete_time_ms);
        if (result != SENSOR_SAFE_OK) {
            /* 无 pending 或迟到响应也必须使活动流失效，不能只返回错误并沿用旧快照。 */
            SensorSafeService_ReportReceiveError(&s_interface_sensor, result,
                                                 rx_complete_time_ms);
        }
        return result;
    }
    result = SensorSafeService_HandleRuntimeReport(
        &s_interface_sensor, frame, frame_len, rx_sof_time_ms,
        rx_complete_time_ms, s_interface_runtime_now_ms);
#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
    /* 取消立即关闭业务读取/结果；协议监控仍验收STOP前的在途帧，不能因主动撤armed造协议故障。 */
    /* 诊断监控仅供恢复私有流程；真实故障仍失效，两个例外均不授App_ReadInterfaceSensor或业务发布。 */
    if ((AppInterfaceEngineering_ShouldInvalidateSamples() != 0U) &&
        (AppInterfaceBinding_IsRecoveryProbeActive() != 1U) &&
        (AppInterfaceEngineering_PreserveProtocolMonitorForCancel() != 1U)) {
        (void)SensorSafeMonitor_Invalidate(&s_interface_sensor.monitor,
                                         SENSOR_SAFE_SNAPSHOT_INVALID);
    }
#endif
    return result;
}

/* 接收错误必须沿原失效路径撤销快照，不能只打印后保留旧值。 */
static SensorSafeResult App_ReportInterfaceSensorReceiveError(
    SensorSafeResult reason,
    uint64_t frame_attempt_complete_ms)
{
    SensorSafeResult local_reason = reason;
    SensorSafeResult result;
    if ((App_UpdateInterfaceTime() == 0U) ||
        (s_interface_sensor.initialized == 0U)) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    if (local_reason == SENSOR_SAFE_OK) {
        local_reason = SENSOR_SAFE_DATA_INVALID;
    }
    result = App_CheckInterfaceSensorReceiveTime(frame_attempt_complete_ms,
                                                frame_attempt_complete_ms);
    if (result != SENSOR_SAFE_OK) {
        return result;
    }
    SensorSafeService_ReportReceiveError(&s_interface_sensor, local_reason,
                                         frame_attempt_complete_ms);
    return local_reason;
}

/* 读取保持 DM4 原生产门禁，失败不留下上次输出供调用方误用。 */
SensorSafeResult App_ReadInterfaceSensor(
    SensorSafeDm4Payload *payload,
    SensorSafeSnapshot *metadata)
{
    if (payload != NULL) {
        (void)memset(payload, 0, sizeof(*payload));
    }
    if (metadata != NULL) {
        (void)memset(metadata, 0, sizeof(*metadata));
    }
    if ((payload == NULL) || (metadata == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if ((App_UpdateInterfaceTime() == 0U) ||
        (s_interface_sensor.initialized == 0U)) {
        return SENSOR_SAFE_STATE_ERROR;
    }
#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
    if ((AppInterfaceEngineering_IsActive() != 0U) &&
        (AppInterfaceEngineering_CanConsumeSamples() == 0U)) {
        return SENSOR_SAFE_SNAPSHOT_INVALID;
    }
#endif
    return SensorSafeService_ReadDm4Snapshot(
        &s_interface_sensor, s_interface_runtime_now_ms, payload, metadata);
}

/* 只推进内存截止时间；不以普通活动票或有新字节作为时限检查的前置条件。 */
static void App_ProcessInterfaceSensor(void)
{
    SensorSafeUart6Event event = {0};
    SensorSafeResult result = SENSOR_SAFE_OK;
    uint8_t source_present = 0U;
#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
    uint8_t monitor_deadline_observed = 0U;
#endif

    if (App_UpdateInterfaceTime() == 0U) {
        return;
    }
    if (s_interface_sensor.initialized == 0U) { return; }
#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
    if (s_interface_simulated_sensor_bound != 0U) {
        AppInterfaceSimulationFrame frame = {0};
        source_present = 1U;
        result = AppInterfaceSimulationPeer_TakeFrame(&s_interface_simulated_sensor,
            s_interface_runtime_now_ms, &frame);
        if (result == SENSOR_SAFE_OK) {
            /* 复用原分发入口；SOF取首字节完成，complete保留原线计划，不用轮询时刻替代。 */
            if (frame.length == 0U || frame.length > sizeof(event.frame) ||
                frame.sof_ms > UINT64_MAX - APP_INTERFACE_SIMULATION_FIRST_BYTE_MS ||
                frame.sof_ms + APP_INTERFACE_SIMULATION_FIRST_BYTE_MS > frame.complete_ms) {
                result = SENSOR_SAFE_STATE_ERROR;
            } else {
                event.kind = SENSOR_SAFE_UART6_EVENT_FRAME; event.result = SENSOR_SAFE_OK;
                event.frame_len = frame.length; (void)memcpy(event.frame, frame.bytes, frame.length);
                event.rx_sof_time_ms = frame.sof_ms + APP_INTERFACE_SIMULATION_FIRST_BYTE_MS;
                event.rx_complete_time_ms = frame.complete_ms; event.timestamp_valid = 1U;
            }
        }
    } else if (s_interface_dm4_simulator.enabled != 0U) {
        result = AppInterfaceDm4Simulator_TakeEvent(&s_interface_dm4_simulator,
            s_interface_runtime_now_ms, &event);
        source_present = 1U;
    } else
#endif
    if ((((s_interface_uart6_bound != 0U)) ? (((SensorSafeUart6_IsActive() != 0U)) ? 1 : 0) : 0)) {
        result = SensorSafeUart6_TakeEvent(&event);
        source_present = 1U;
    }
    if (source_present != 0U) {
        if (result == SENSOR_SAFE_OK) {
            if (event.timestamp_valid != 1U) {
                result = SENSOR_SAFE_STATE_ERROR;
                SensorSafeService_Lock(&s_interface_sensor, result);
            } else if (event.kind == SENSOR_SAFE_UART6_EVENT_FRAME) {
                result = App_HandleInterfaceSensorFrame(event.frame, event.frame_len,
                    event.rx_sof_time_ms, event.rx_complete_time_ms);
            } else if (event.kind == SENSOR_SAFE_UART6_EVENT_ERROR) {
                result = App_ReportInterfaceSensorReceiveError(event.result,
                    event.rx_complete_time_ms);
            } else {
                result = SENSOR_SAFE_STATE_ERROR;
                SensorSafeService_Lock(&s_interface_sensor, result);
            }
        } else if (result == SENSOR_SAFE_TIMEOUT) {
            result = SENSOR_SAFE_OK;
        } else {
            /* 时间或交接资格不明时锁住服务，不伪造一个帧完成时刻。 */
            SensorSafeService_Lock(&s_interface_sensor, result);
        }
    }
    if (result == SENSOR_SAFE_OK) {
#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
        const SensorSafeMonitorContext *monitor = &s_interface_sensor.monitor;
        /* Tick失效监控前捕获实际截止来源；帧、控制窗口或时钟故障不能继承该来源。 */
        monitor_deadline_observed = (uint8_t)(
            (s_interface_sensor.bus.state == SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY) &&
            (monitor->generation <= SENSOR_SAFE_MONITOR_GENERATION_MAX_NORMAL) &&
            (((monitor->armed != 0U) && (monitor->received_first_frame == 0U) &&
              (s_interface_runtime_now_ms >= monitor->first_frame_deadline_ms)) ||
             ((monitor->valid != 0U) &&
              (s_interface_runtime_now_ms >= monitor->snapshot_expire_time_ms))));
        result = SensorSafeService_Tick(&s_interface_sensor, s_interface_runtime_now_ms);
#else
        (void)SensorSafeService_Tick(&s_interface_sensor, s_interface_runtime_now_ms);
#endif
    }
#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
    if ((result != SENSOR_SAFE_OK) && (AppInterfaceEngineering_IsActive() != 0U)) {
        uint16_t checked_diag = 0U;
        if ((result == SENSOR_SAFE_BAD_DIAGNOSTIC) && (source_present != 0U) &&
            (event.kind == SENSOR_SAFE_UART6_EVENT_FRAME) && (event.timestamp_valid == 1U)) {
            SensorSafeRuntimeReport decoded = {0};
            if (SensorSafeFrame_DecodeRuntimeReport(event.frame, event.frame_len, &decoded) == SENSOR_SAFE_OK) {
                checked_diag = decoded.fields.safety_diag;
            }
        }
        if ((monitor_deadline_observed == 1U) && (result == SENSOR_SAFE_DEADLINE_EXPIRED)) {
            AppInterfaceEngineering_ReportSensorWatchdogTimeout();
        } else {
            AppInterfaceEngineering_ReportSensorFault(result, checked_diag);
        }
    }
#endif
}

/*
 * 函数用途：接收独立安全开始请求并在任何普通队列或硬件副作用前完成准入检查。
 * 调用场景：串口分发器在线程态收到精确命令 17 后调用。
 * 关键约束：普通固件保留原生产检查，独立Debug读取显式配置；普通活动票不授予安全调度资格，不伪造 START 成功。
 */
#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
#if defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)
/* 普通主程序先检查本地输出和普通命令，再读取真实探头。交接前会再次核对同一配置。 */
static AppInterfaceStartResult App_HostInterfaceAdmission(void)
{
#if !defined(DEBUG)
    /* 本阶段产品尚未获得真实输出和端点的生产准入。 */
    return APP_INTERFACE_START_NOT_ADMITTED;
#else
    const Cpu2BoardRevision board = Cpu2Board_GetRevision();
    if (s_interface_boot_blocked != 0U ||
        (board != CPU2_BOARD_LEGACY && board != CPU2_BOARD_RELAY_EXPANSION)) {
        return APP_INTERFACE_START_NOT_ADMITTED;
    }
    if (g_measurement.device_status.current_command != CMD_NONE ||
        g_deviceParams.command != CMD_NONE || App_IsInterfaceLevelActive() != 0U) {
        return APP_INTERFACE_START_BUSY;
    }
    if (DeviceParams_IsHostParameterAccessBlocked() || FaultManager_GetLatchedAsyncError() != NO_ERROR ||
        g_measurement.device_status.error_code != NO_ERROR ||
        g_deviceParams.sensorType != DM4_SENSOR || SensorService_IsDetectionValid() != 1U ||
        SensorService_GetDm4ProtocolMode() != SENSOR_DM4_PROTOCOL_V4) {
        return APP_INTERFACE_START_NOT_READY;
    }
    if (g_deviceParams.ao_output.work_mode != AO_WORK_MODE_DISABLED) {
        return APP_INTERFACE_START_NOT_ADMITTED;
    }
    for (size_t channel = 0U; channel < RELAY_ALARM_CHANNEL_COUNT; ++channel) {
        if (g_deviceParams.relayAlarm[channel].operating_mode != RELAY_ALARM_OPERATING_DISABLED) {
            return APP_INTERFACE_START_NOT_ADMITTED;
        }
    }
    /* 确认普通输出所有者已经应用关闭配置，旧的实发目标不能跟到本次活动。 */
    AoOutputRuntime ao = {0};
    RelayOutputPresentation relay = {0};
    AoOutput_GetRuntimeSnapshot(&ao);
    RelayOutput_ReadPresentation(&relay);
    if (ao.apply_state != AO_APPLY_DISABLED || relay.available != 1U || relay.enabled_mask != 0U ||
        relay.command_known_mask != UINT8_C(0x0F) || relay.command_mask != 0U || relay.invalid_mask != 0U) {
        return APP_INTERFACE_START_NOT_READY;
    }
    return APP_INTERFACE_START_ACCEPTED;
#endif
}
#endif

/* 只读线程所有的运行/装配状态和已安装Profile配置；短临界区可用，不调用provider，不表示接受或运行资格。 */
uint8_t App_ReadInterfaceStartBlocker(AppInterfaceStartResult *reason)
{
    const SensorSafeProfileKey key = {
        SENSOR_SAFE_DM4_SENSOR_TYPE, SENSOR_SAFE_DM4_PROFILE_ID,
        SENSOR_SAFE_DM4_PROFILE_VERSION, SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER
    };
    const SensorSafeProfileContract *contract = NULL;
    if (reason == NULL) { return 1U; }
    *reason = APP_INTERFACE_START_NOT_READY;
#if defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)
    *reason = App_HostInterfaceAdmission();
    if (*reason != APP_INTERFACE_START_ACCEPTED) { return 1U; }
    *reason = APP_INTERFACE_START_NOT_READY;
#endif
    if (s_interface_runtime_initialized == 0U) { return 1U; }
    if (s_interface_runtime.state != SAFETY_RUNTIME_STATE_IDLE || s_interface_cancel_pending != 0U) {
        *reason = APP_INTERFACE_START_BUSY; return 1U;
    }
    /* 已识别的 V1/V2 继续检查同代输出参数，未知板型在交接前拒绝。 */
    const Cpu2BoardRevision board = Cpu2Board_GetRevision();
    if (((board != CPU2_BOARD_LEGACY) && (board != CPU2_BOARD_RELAY_EXPANSION)) ||
        (AppInterfaceBoardCoordinator_LookupProfile(&key, &contract) != SENSOR_SAFE_OK)) {
        *reason = APP_INTERFACE_START_NOT_ADMITTED; return 1U;
    }
    /* 原启动/异步锁存未由来源确认恢复前不能接受新安全请求；只读，不清故障或新增禁止机制。 */
    if (FaultManager_GetLatchedAsyncError() != NO_ERROR) { return 1U; }
    if (AppInterfaceBinding_GetStage() != APP_INTERFACE_BINDING_READY) { return 1U; }
    if (s_interface_handover_start_pending != 0U || AppInterfaceBoardCoordinator_IsActive() != 0U) {
        *reason = APP_INTERFACE_START_BUSY; return 1U;
    }
    /* 没有上述确定拒绝项也不授资格；完整参数、身份、资源和窗口仍由原正式入口检查。 */
    return 0U;
}
#endif

AppInterfaceStartResult App_RequestInterfaceLevelStart(void)
{
#if (!defined(CPU2_INTERFACE_LEVEL_HOST) || CPU2_INTERFACE_LEVEL_HOST != 1) && \
    (!defined(CPU2_INTERFACE_LEVEL_ENGINEERING) || CPU2_INTERFACE_LEVEL_ENGINEERING != 1)
    const SensorSafeProfileKey profile_key = {
        SENSOR_SAFE_DM4_SENSOR_TYPE,
        SENSOR_SAFE_DM4_PROFILE_ID,
        SENSOR_SAFE_DM4_PROFILE_VERSION,
        SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER
    };
    const SensorSafeProfileContract *contract = NULL;
#endif

    if ((__get_IPSR() != 0U) || (__get_PRIMASK() != 0U) ||
        (__get_BASEPRI() != 0U) || (__get_FAULTMASK() != 0U) ||
        (s_interface_runtime_initialized == 0U)) {
        return APP_INTERFACE_START_NOT_READY;
    }
#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
    /* 拒绝预判与正式入口共用同一权威；预判无拒绝仍须完成下方真实交接。 */
    AppInterfaceStartResult blocker;
#if defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)
    blocker = App_HostInterfaceAdmission();
    if (blocker != APP_INTERFACE_START_ACCEPTED) { return blocker; }
    if (AppInterfaceBinding_GetStage() != APP_INTERFACE_BINDING_READY) {
        if (SensorUart6Owner_Get() != SENSOR_UART6_OWNER_NONE ||
            MULTIPARAM_V4_GetCommunicationMode() != MULTIPARAM_V4_COMMUNICATION_INTERACTIVE ||
            AppInterfaceBoardCoordinator_Bootstrap() != APP_INTERFACE_OWNER_OK) {
            return APP_INTERFACE_START_NOT_READY;
        }
    }
#endif
    if (App_ReadInterfaceStartBlocker(&blocker) == 1U) { return blocker; }
    if (AppInterfaceBoardCoordinator_CheckMeasurementParameters() != APP_INTERFACE_OWNER_OK) {
        return APP_INTERFACE_START_NOT_READY;
    }
    {
        const AppInterfaceBindingConfig *config = AppInterfaceBinding_GetBootConfig();
        AppInterfaceOwnerResult handover;
        uint64_t now_ms = 0U;
        uint64_t deadline_ms;
        if ((config == NULL) || (config->runtime_limits.action_timeout_ms == 0U) ||
            (App_CaptureInterfaceMonotonicClock(NULL, &now_ms) != 1U) ||
            (now_ms >= UINT64_MAX - config->runtime_limits.action_timeout_ms)) {
            return APP_INTERFACE_START_NOT_READY;
        }
        deadline_ms = now_ms + config->runtime_limits.action_timeout_ms;
        handover = AppInterfaceBoardCoordinator_BeginHandover(deadline_ms);
        if ((handover != APP_INTERFACE_OWNER_OK) &&
            (handover != APP_INTERFACE_OWNER_PENDING)) {
            return APP_INTERFACE_START_NOT_READY;
        }
        /* 只有真实持久意图和新普通准入关闭共同成立才接受；单个PENDING状态不是受理凭据。 */
        if (AppInterfaceBoardCoordinator_HasAcceptedHandover() != 1U) { return APP_INTERFACE_START_NOT_READY; }
        /* 真正受理之后撤掉旧普通自动重试；拒绝分支不扰动普通恢复，退出也不重放旧命令。 */
        FaultRecovery_Cancel("安全界位已接受");
        /* ACCEPTED只排原开始请求，不代表运行授票；只有PollHandover真实授票后才能进入Engine START。 */
        s_interface_handover_start_pending = 1U;
        return APP_INTERFACE_START_ACCEPTED;
    }
#else
    if (s_interface_runtime.state != SAFETY_RUNTIME_STATE_IDLE) { return APP_INTERFACE_START_BUSY; }
    if (SensorSafeProfile_Lookup(&profile_key, 1U, &contract) != SENSOR_SAFE_OK) {
        return APP_INTERFACE_START_NOT_ADMITTED;
    }
#endif
    /* 实际 START 仍需安全活动资格、完整会话及端口接管，不以候选值代替这些前置。 */
    return APP_INTERFACE_START_NOT_READY;
}

/*
 * 函数用途：在原普通活动票仍有效时推进应用唯一运行核的空闲纯值状态。
 * 调用场景：每轮主循环取得活动票后、普通业务及早退分支之前调用。
 * 关键约束：仅接受 IDLE/NONE；普通票不是安全运行资格，禁止据此发出 START 或执行硬件动作。
 */
/* 取消只投递给持有安全活动的工程 owner，未活动时保留原普通 STOP 路径。 */
/* 仅查询应用安全占用，不把该值当成端口写权限。 */
uint8_t App_IsInterfaceLevelActive(void)
{
#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
    return (uint8_t)((s_interface_handover_start_pending != 0U) ||
        (AppInterfaceBoardCoordinator_IsActive() != 0U) ||
        (AppInterfaceEngineering_IsActive() != 0U));
#else
    return 0U;
#endif
}

/* 应用线程先交唯一恢复owner处理取消，避免重复排运行核事件。 */
uint8_t App_RequestInterfaceLevelCancel(void)
{
#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
    if ((__get_IPSR() == 0U) && (__get_PRIMASK() == 0U) &&
        (__get_BASEPRI() == 0U) && (__get_FAULTMASK() == 0U)) {
        /* 由实际恢复owner决定取消意图、有界回退或取消下一新交接；接受后不能再向普通运行核重复排CANCEL。 */
        if (AppInterfaceBoardCoordinator_CancelRecoveryIntent() == 1U) { return 1U; }
        if (s_interface_handover_start_pending != 0U) {
            const AppInterfaceOwnerResult result = AppInterfaceBoardCoordinator_CancelHandover();
            /* PENDING继续调度原交接以取得取消清理权；不能丢邮箱，也不能另发安全START。 */
            if (result != APP_INTERFACE_OWNER_PENDING) { s_interface_handover_start_pending = 0U; }
            return (uint8_t)((result == APP_INTERFACE_OWNER_OK) ||
                (result == APP_INTERFACE_OWNER_PENDING));
        }
        return AppInterfaceEngineering_RequestCancel();
    }
#endif
    return 0U;
}

#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
/* PendSV只登记当前安全活动的取消请求；不访问参数镜像、外设或日志。 */
uint8_t App_QueueInterfaceLevelCancel(void)
{
    const uint32_t primask = __get_PRIMASK();
    uint8_t accepted;
    __disable_irq();
    accepted = App_IsInterfaceLevelActive();
    if (accepted != 0U) { s_interface_cancel_pending = 1U; }
    __set_PRIMASK(primask);
    return accepted;
}

/* 动作提交前只读同一取消标志，不消费，也不把登记当停止完成。 */
uint8_t App_HasPendingInterfaceLevelCancel(void)
{
    return s_interface_cancel_pending;
}

/* 串口和Modbus取消在原调度边界交同一处理者，当前周期的请求不带入新测量。 */
static uint8_t App_TryProcessInterfaceStop(void)
{
    const uint32_t primask = __get_PRIMASK();
    uint8_t pending;
    __disable_irq();
    pending = s_interface_cancel_pending;
    s_interface_cancel_pending = 0U;
    __set_PRIMASK(primask);
    if (pending != 0U) { (void)App_RequestInterfaceLevelCancel(); }
    if (SerialCommand_TryProcessInterfaceStop() != 0U) { return 1U; }
    return pending;
}
#endif

/* 主循环推进唯一安全运行核，缺票不驱动动作，不用固定延时饿死推进。 */
static void App_ProcessInterfaceRuntimeIdle(SafetyOutputActivityLease activity)
{
    SafetyRuntimeEvent event = {0};
    SafetyRuntimeAction action = {0};
    SafetyRuntimeTickObservation observation = {0};
    if (((
            (s_interface_runtime_initialized == 0U)) ? 1 : ((((
            ((
                (s_interface_runtime.state != SAFETY_RUNTIME_STATE_IDLE)) ? 1 : ((
                (!App_CanStartOrdinaryWork(activity))) ? 1 : 0))) != 0)) ? 1 : 0))) {
        return;
    }
    event.type = SAFETY_RUNTIME_EVENT_NONE;
    event.now_ms = s_interface_runtime_now_ms;
    s_interface_runtime_result = SafetyRuntime_TickObserved(
        &s_interface_runtime, &event, &s_interface_runtime, &action, &observation);
    /* 空闲调用不应产生动作；异常只保留失效状态，不重置运行核伪装成恢复。 */
    if ((s_interface_runtime_result != SAFETY_RUNTIME_RESULT_OK) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE) ||
        (observation.transition_valid != 0U)) {
        s_interface_runtime_initialized = 0U;
    }
}

/* 归还活动票；出错只补空白错误槽，不清除已有硬件诊断。 */
static void App_EndOrdinaryActivity(SafetyOutputActivityLease activity)
{
    const uint32_t primask = __get_PRIMASK();
    SafetyOutputAccessResult result;

    __disable_irq();
    result = SafetyOutputAccess_EndOrdinaryActivity(activity);
#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
    /* 只有应用自己的同一票真实归还成功才撤销借读记录；失败保留，不伪装排空。 */
    if (result == SAFETY_OUTPUT_ACCESS_RELEASED &&
        s_interface_ordinary_activity.ticket == activity.ticket &&
        s_interface_ordinary_activity.reserved == activity.reserved) {
        s_interface_ordinary_activity = (SafetyOutputActivityLease){0};
    }
#endif
    if (((
            (result != SAFETY_OUTPUT_ACCESS_RELEASED)) ? ((
            (g_measurement.device_status.error_code == (uint32_t)NO_ERROR)) ? 1 : 0) : 0)) {
        g_measurement.device_status.error_code = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    __set_PRIMASK(primask);
    if (result != SAFETY_OUTPUT_ACCESS_RELEASED) {
        App_AttemptOrdinaryActivityFaultStop();
    }
#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
    /* 旧代码已返回后立即消费原协调器的单次停止请求，不等下一普通节拍；原失败原因和债务保留。 */
    AppInterfaceBoardCoordinator_ServiceFaultStop();
#endif
    App_ReportOrdinaryActivityResult(1U, result, activity);
}

/*
 * 函数用途：结束同一普通活动并决定是否保留普通50毫秒节拍。
 * 调用场景：主循环的普通完成、恢复及错误兜底三个既有出口。
 * 关键约束：实际归还仍由原出口负责；有交接或收容时立即让回调度，不等待、更不代替停稳确认。
 */
static void App_FinishOrdinaryCycle(SafetyOutputActivityLease activity)
{
    App_EndOrdinaryActivity(activity);
#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
    if (App_IsInterfaceLevelActive() != 0U) { return; }
#endif
    HAL_Delay(50);
}

/**
 * @brief 执行正式测量命令并处理命令后的恢复、调试刷新和延迟保存。
 *
 * @param command 主循环已经取出的正式 CommandType 测量命令，用于选择具体测量流程。
 * @param activity 本轮原活动票；后续恢复或保存仍需逐步核验新工作准入。
 */
static void App_ExecuteMeasureCommand(CommandType command, SafetyOutputActivityLease activity) {
    uint8_t command_processed = 0U;
    const uint32_t command_started_ms = HAL_GetTick();
    if (App_CanStartOrdinaryWork(activity)) {
        (void)printf("当前命令：%d\r\n", (int_fast32_t)command);

        /* 统一命令分发入口：后续会进入 measure.c，根据命令类型执行具体业务流程。 */
        ProcessMeasureCmd(command, &command_processed);
        const uint32_t returned_device_state =
            (uint32_t)g_measurement.device_status.device_state;
        const uint32_t returned_error_code =
            (uint32_t)g_measurement.device_status.error_code;
        const uint32_t command_elapsed_ms = HAL_GetTick() - command_started_ms;
        (void)printf("命令执行返回\t命令：%u\t已分发：%u\t设备状态：0x%04lX\t故障码：0x%08lX\t耗时：%lums\t说明：返回不等于测量成功，结果以实际发布为准\r\n",
            (uint_fast32_t)command, (uint_fast32_t)command_processed,
            returned_device_state, returned_error_code, command_elapsed_ms);
    } else {
        (void)printf("命令暂未执行\t命令：%u\t原因：原活动或普通准入已关闭\t原活动：%llu\r\n",
            (uint_fast32_t)command, (uint64_t)activity.ticket);
    }
    /* 命令结束后只更新恢复上下文，不在这里嵌套重跑命令。 */
    if (App_CanStartOrdinaryWork(activity)) {
        if (command_processed != 0U) {
            FaultRecovery_UpdateAfterCommand(command);
        } else {
            /* 未启动不结算为恢复成功，也不按遗留错误重建自动重跑事务。 */
            FaultRecovery_Cancel("测量命令暂未就绪，本次未执行");
        }
    } else {
        FaultRecovery_Cancel("ordinary activity closed");
    }

    /* 命令执行完成后清掉 current_command，表示系统重新回到“无命令执行中”。 */
    g_measurement.device_status.current_command = CMD_NONE;

    /* 如果命令执行过程中触发了“延迟保存参数”，这里顺手处理一次。 */
    if (App_CanStartOrdinaryWork(activity)) { process_device_params_deferred_tasks(); }
}

/**
 * @brief 主循环空闲时处理全局错误兜底。
 * @note 只有在没有待执行命令、也没有正在执行命令时，才根据全局 error_code 挂错误态；新命令优先由主循环前面的命令分支处理。
 *
 * @return 1 表示命令槽和当前命令均为空时发现非 NO_ERROR、非 STATE_SWITCH 的残留故障，且已进入或保持错误态；0 表示未命中该故障兜底条件，本次可能仅屏蔽电机位置源模式下的编码器错误，或在故障清除后恢复待机。
 */
static uint8_t App_HandleIdleGlobalError(void) {
	uint32_t error_code = g_measurement.device_status.error_code;

	/* 电机记步源模式下，编码器只作为后台采集对象。
	 * 编码器悬空或 SSI 异常不能再把整机打进错误态。 */
	if (((
         MotorCtrl_IsPositionSourceMotor()) ? ((
         (App_IsEncoderErrorCode(error_code) != 0U)) ? 1 : 0) : 0)) {
		g_measurement.device_status.error_code = (uint32_t)NO_ERROR;
		error_code = (uint32_t)NO_ERROR;
	}

	if (((((
         ((
             (g_deviceParams.command == CMD_NONE)) ? ((
             (g_measurement.device_status.current_command == CMD_NONE)) ? 1 : 0) : 0)) != 0)) ? ((((
         (((error_code != (uint32_t)NO_ERROR)) ? (((error_code != (uint32_t)STATE_SWITCH)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) {
		/* 空闲且没有待执行命令时发现残留故障码，若尚未进入正式错误态则通过统一入口完成停机和故障现场发布。 */
		if (g_measurement.device_status.device_state != STATE_ERROR) {
            FaultManager_SetGlobalErrorState(error_code,
                                             GetShortFilename(__FILE__),
                                             __LINE__,
                                             __func__);
		} else {
			/* 已经处于错误态时不再重复慢停，避免驱动失效后刷“电机被禁止”；恢复模块会负责重新初始化。 */
			g_measurement.device_status.device_state = STATE_ERROR;
			g_measurement.device_status.zero_point_status = 1;
		}
		/* 条件判断后可能并发收到新命令，不再清除待执行命令。 */
		g_measurement.device_status.current_command = CMD_NONE;
		return 1;
	}

	/* 只有故障码已经清除且命令槽、当前命令都为空，才允许错误态回到待机，避免恢复尚未结束便重新接收业务。 */
	if (((((
         ((
             (g_measurement.device_status.device_state == STATE_ERROR)) ? ((
             (g_deviceParams.command == CMD_NONE)) ? 1 : 0) : 0)) != 0)) ? ((((
         ((
             (g_measurement.device_status.current_command == CMD_NONE)) ? ((
             (error_code == (uint32_t)NO_ERROR)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) {
		g_measurement.device_status.device_state = STATE_STANDBY;
	}

	return 0;
}
/**
 * @brief 按安全启动顺序初始化电源监控、参数、位置、通信、输出和电机子系统。
 *
 * 先启动 24 V 电源监控，再加载设备参数和恢复编码器位置；只有位置可信时才开放掉电紧急保存。
 * 随后初始化 HART、扭力、主机 Modbus、继电器和 AO，最后在电源门禁允许时初始化电机，并在故障信息模块就绪后重新发布启动阶段锁存的最高优先级错误。
 *
 * @note 电源监控或位置恢复失败会保持运动禁止；AO 失败保留运行态，由业务测量入口在电流开启时拒绝启动，不覆盖更高优先级的整机故障。
 */
void App_Init(void) {
    /*
     * 各子系统返回值保留到其初始化边界；startup_init_error汇总需要在
     * fault_info_init之后重新发布的启动故障，避免普通同步错误初始化丢掉诊断证据。
     */
    uint32_t motor_init_ret;
    uint32_t encoder_init_ret;
    uint32_t ao_init_ret;
    uint32_t sensor_detect_ret;
    CommandType power_on_command;
    uint32_t startup_init_error = (uint32_t)NO_ERROR;
    uint32_t power_monitor_start_ret;
    /* 启动只初始化一次空闲值对象；不建立安全会话、不改变普通初始化次序。 */
    s_interface_runtime_result = SafetyRuntime_Init(&s_interface_runtime);
    s_interface_runtime_initialized =
        (s_interface_runtime_result == SAFETY_RUNTIME_RESULT_OK) ? 1U : 0U;
    if (s_interface_clock_started == 0U) {
        s_interface_runtime_last_tick = HAL_GetTick();
        s_interface_clock_now_ms = s_interface_runtime_last_tick;
        s_interface_runtime_now_ms = s_interface_clock_now_ms;
        s_interface_clock_valid = 1U;
        s_interface_clock_started = 1U;
    }
    (void)Encoder_BindSampleClock(&App_CaptureInterfaceMonotonicClock, NULL);
#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
    (void)AppInterfaceEngineering_Init(&s_interface_runtime, App_CaptureInterfaceMonotonicClock, NULL);
#endif
	(void)printf("LTD重启！\n");
    /*
     * 电源监控必须先于参数、编码器和电机初始化进入默认安全状态，
     * 防止启动期在24V采样尚不可信时使能驱动或发起普通FRAM写入。
     */
    power_monitor_start_ret = PowerMonitor_Start();
    if (power_monitor_start_ret != (uint32_t)NO_ERROR) {
        startup_init_error = power_monitor_start_ret;
    }
	init_device_params(); /* 初始化设备参数 */
	/* 持久化命令不能跨重启执行；在主机通信开放前清除，后续到达的新命令不得再覆盖。 */
    {
        /* 上电清命令同样是有限参数写入，失败纳入原启动错误汇总。 */
        SafetyOutputAccessLease startup_write_lease = DeviceParams_BeginMutation();
        if (startup_write_lease.result == SAFETY_OUTPUT_ACCESS_GRANTED) {
            g_deviceParams.command = CMD_NONE;
            if ((DeviceParams_EndMutation(startup_write_lease) != SAFETY_OUTPUT_ACCESS_RELEASED) &&
                (startup_init_error == (uint32_t)NO_ERROR)) {
                startup_init_error = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
            }
        } else if (startup_init_error == (uint32_t)NO_ERROR) {
            startup_init_error = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
        } else { /* No action. */ }
    }
	/* 维护模式属于易失运行态；每次上电都必须关闭并清空对外发布状态。 */
	g_measurement.device_status.maintenance_mode_active = 0U;
	g_measurement.device_status.relay_alarm_inhibit_effective = 0U;
	g_measurement.device_status.relay_alarm_action_mask = 0U;
	encoder_init_ret = Initialize_Encoder(); /* 初始化编码器 */
	if (encoder_init_ret != (uint32_t)NO_ERROR) {
		startup_init_error = encoder_init_ret;
	}
    /*
     * 编码器已在恢复A/B后消费上次掉电回执；确认失败时升级为23-6，
     * 其优先级高于普通监控启动故障，并保持运动禁止。
     */
    if (Encoder_DidBootDetectPowerLossSaveFailure()) {
        PowerMonitor_ReportEmergencyPersistenceFailure();
        startup_init_error = (uint32_t)POWER_LOSS_POSITION_SAVE_FAILED;
    }
    /* 只有已恢复可信位置时才开放掉电保存，避免无效位置使 PendSV 持续重投。 */
    if (Encoder_HasTrustedPosition()) {
        PowerMonitor_ArmEmergencyPersistence();
    }
	/* 这 1 秒延时保留给外设稳定，但必须放在编码器启动之后，让编码器先采集首帧。 */
	HAL_Delay(1000);
#if defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)
    /* 只读上次安全活动的双槽记录，确认后才开放普通主机、输出和电机。 */
    if (AppInterfaceBoardCoordinator_CheckOrdinaryBoot() != APP_INTERFACE_OWNER_OK) {
        const uint32_t primask = __get_PRIMASK();
        __disable_irq();
        (void)SafetyOutputAccess_CloseActivity();
        (void)SafetyOutputAccess_CloseOrdinary();
        __set_PRIMASK(primask);
        FaultManager_LatchAsyncError(FAULT_ASYNC_SOURCE_STARTUP, SYSTEM_CALL_CONDITION_ERROR);
        (void)printf("安全测量上电记录未确认关闭，已禁止普通动作\r\n");
        return;
    }
    s_interface_boot_blocked = 0U;
#endif
	HartInit();
	(void)weight_init();
	(void)HostCommuInit(); /* 初始化Modbus通信 */
	RelayOutput_Init(); /* 初始化继电器报警输出，默认全部释放 */
    ao_init_ret = AoOutput_Init();
    if (ao_init_ret != (uint32_t)NO_ERROR) {
        /* 继续收集其它初始化结果；默认和外部业务命令均在测量入口复核 AO。 */
        (void)printf("AO初始化失败，电流开启时业务测量禁止启动：0x%08lX\r\n", (uint32_t)ao_init_ret);
    }
    /*
     * 电源门禁已锁存时不触碰电机驱动初始化；仍返回明确故障码，
     * 使上层进入统一故障状态而不是把“未初始化电机”误当成成功。
     */
    if (PowerMonitor_IsMotorInhibited()) {
        motor_init_ret = PowerMonitor_GetLatchedFaultCode();
        if (motor_init_ret == (uint32_t)NO_ERROR) {
            motor_init_ret = (uint32_t)POWER_MONITOR_INIT_FAILED;
        }
    } else {
        motor_init_ret = MotorCtrl_Init();
    }
	/* 电机初始化失败时保留真实驱动错误，并只在尚无启动错误时登记为首个失败；后续初始化仍继续执行以收集完整启动状态。 */
	if (motor_init_ret != (uint32_t)NO_ERROR) {
		g_measurement.device_status.error_code = motor_init_ret;
		if (startup_init_error == (uint32_t)NO_ERROR) {
			startup_init_error = motor_init_ret;
		}
		(void)printf("电机初始化失败：0x%08lX\r\n", (uint32_t)motor_init_ret);
	}
    /* 启动失败时保持原故障，不操作尚未就绪的驱动。 */
    if (MotorCtrl_IsDriverInitValid()) {
        uint32_t stop_ret = fault_info_init();
        if ((stop_ret != (uint32_t)NO_ERROR) && (startup_init_error == (uint32_t)NO_ERROR)) {
            startup_init_error = stop_ret;
        }
    }
	/*
	 * fault_info_init 只会在没有异步锁存时清普通同步错误；启动阶段汇总错误仍需
	 * 进入 STARTUP 来源槽位，既保留一次性硬件诊断，也参与统一来源优先级仲裁。
	 */
	if (startup_init_error != (uint32_t)NO_ERROR) {
		FaultManager_LatchAsyncError(FAULT_ASYNC_SOURCE_STARTUP, startup_init_error);
	}
	CH9141_AT_NotifySensorPowerOn();
	sensor_detect_ret = SensorService_Detect(); /* 检测传感器类型 */
	g_measurement.device_status.zero_point_status=1; /* 设置零点状态为需要回零点 */
	/* 保留持久化命令码的低位表示，由原映射处理未定义的默认值。 */
	const uintmax_t boot_default_raw = (uintmax_t)g_deviceParams.powerOnDefaultCommand;
	DefaultCommandType boot_default;
	(void)memcpy((uint8_t *)&boot_default, (const uint8_t *)&boot_default_raw, sizeof(boot_default));
	power_on_command = DefaultCmd_To_MeasureCmd(boot_default);
	if (power_on_command != CMD_NONE) {
		/* 启动期已有硬件初始化错误时，先保留错误码并阻止默认命令继续下发。 */
		if (startup_init_error != (uint32_t)NO_ERROR) {
			(void)printf("上电默认命令被拦截：启动初始化失败 0x%08lX\r\n",
			       (uint32_t)startup_init_error);
		} else if (sensor_detect_ret == (uint32_t)STATE_SWITCH) {
			/* 探测被新命令打断时保留新命令优先级，不能再排入上电默认命令。 */
			(void)printf("上电默认命令被拦截：传感器识别已被新命令打断\r\n");
		} else if (((
                 (Measure_CommandRequiresDetectedSensor(power_on_command) != 0U)) ? ((
                 (SensorService_IsDetectionValid() == 0U)) ? 1 : 0) : 0)) {
			/* 只有依赖传感器数据的默认命令才要求本次识别有效。 */
			(void)printf("上电默认命令被拦截：传感器识别失败 0x%08lX\r\n",
			       (uint32_t)sensor_detect_ret);
		} else if ((((!MotorCtrl_IsPositionSourceMotor())) ? (((!Encoder_IsReady())) ? 1 : 0) : 0)) {
			/* 编码轮记步模式下，上电默认命令不能早于编码器首帧有效位置。 */
			g_measurement.device_status.error_code = (uint32_t)ENCODER_FIRST_SAMPLE_TIMEOUT;
			(void)printf("上电默认命令被拦截：编码器首帧尚未就绪\r\n");
		} else {
			if (DeviceCommand_Queue(power_on_command)) {
				(void)printf("上电默认命令：%d\r\n", (int_fast32_t)power_on_command);
			} else {
				(void)printf("上电默认命令被拦截：普通命令准入已关闭\r\n");
			}
		}
	}
	/* 测试函数 */
#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
    /* 专用工程只装配显式配置；缺配置保持未接线，不发START或硬件动作。 */
    (void)AppInterfaceBoardCoordinator_Bootstrap();
    AppInterfaceBinding_Init();
#endif
    (void)printf("启动初始化完成\t启动首错：0x%08lX\tAO返回：0x%08lX\t电机返回：0x%08lX\t传感器识别：0x%08lX\r\n",
        (uint32_t)startup_init_error, (uint32_t)ao_init_ret,
        (uint32_t)motor_init_ret, (uint32_t)sensor_detect_ret);
}
/* 主循环任务 */
/**
 * @brief 主循环本身不直接做测量，它更像一个“调度器”。
 *
 * 进入主业务分派前，先在线程态处理电源监控延后故障、紧急保存报告、电机运行位置、扭力通信超时、主机通信日志和模拟量输出诊断。
 * 每轮循环只做一件最高优先级的事，优先级从高到低如下。
 * 1. 接收侧刚送进来的原始命令（new_command_ready）。
 * 2. 已经挂到 g_deviceParams.command 的正式命令。
 * 3. 测量命令失败后的自动恢复检查。
 * 4. 系统完全空闲时的错误兜底。
 * 5. 本轮尾声的参数延迟保存和统一节拍延时。
 * 串口原始帧先解析分类，只有正式控制、停止和有副作用的测试命令才取消自动恢复；只读查询和非法帧不改变恢复事务。正式设备命令始终高于旧恢复候选，实际选择与执行由主循环统一完成。
 * 这样设计的目的，是避免“错误态”或“后台任务”抢在新命令前面执行，从而把恢复动作、重试动作、强制运动动作卡死。
 * 恢复分支、错误兜底和普通循环尾声都会推进参数延迟保存并保留 50 ms 主循环节拍；前两类分支完成后立即返回，不再执行本轮后续业务。
 */
void App_MainLoop(void) {
    CommandType pending_command = CMD_NONE;
    SafetyOutputActivityLease activity;

#if defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)
    if (s_interface_boot_blocked != 0U) {
        SerialCommand_ServiceInterfaceBootLock();
        HAL_Delay(10U);
        return;
    }
#endif

#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
    /* 已收到的STOP先登记原取消意图，帧处理和下一动作不能先发布新结果或START。 */
    (void)App_TryProcessInterfaceStop();
#endif
    App_ProcessInterfaceSensor();
#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
    /* 帧/Tick先改变实际协议义务；该观察只更新唯一协调器当前账本。 */
    (void)AppInterfaceBinding_ObserveSensorResources();
    /* 恢复重开可能在原RequestStart中Tick并提交首次动作，必须独占本轮，不能先Step旧核再重开。 */
    if (AppInterfaceBoardCoordinator_IsRecoveryRestartHandover() != 0U) {
        (void)AppInterfaceBoardCoordinator_PollRecovery();
        AppInterfaceBoardCoordinator_ServiceFaultStop();
        return;
    }
    if (s_interface_handover_start_pending != 0U) {
        const AppInterfaceOwnerResult handover = AppInterfaceBoardCoordinator_PollHandover();
        if (handover == APP_INTERFACE_OWNER_OK) {
            /* STOP可能在有界交接I/O期间到达；留原pending让下一轮用同票清理，不能先发START。 */
            if (App_TryProcessInterfaceStop() == 0U) {
                s_interface_handover_start_pending = 0U;
                /* 取消交接已借同一真实票进入清理，不得再发测量START。 */
                if (AppInterfaceEngineering_IsHandoverCancel() == 0U) {
                    if (AppInterfaceEngineering_RequestStart() != APP_INTERFACE_ENGINEERING_START_ACCEPTED) {
                        const AppInterfaceOwnerResult cancelled = AppInterfaceBoardCoordinator_CancelHandover();
                        /* 已授票但START未接受时，取消仍需原轮询完成清理；不能清pending后只留下资源和债务。 */
                        if (cancelled == APP_INTERFACE_OWNER_PENDING) { s_interface_handover_start_pending = 1U; }
                    }
                    /* 正式开始内部已经尝试原Tick；成功或部分失败均不在本轮再次Step，下一轮继续取消/故障。 */
                    AppInterfaceBoardCoordinator_ServiceFaultStop();
                    return;
                }
            }
        } else if (handover != APP_INTERFACE_OWNER_PENDING) {
            /* 持久清理归协调器，物理交接不确定时绝不重开普通任务。 */
            s_interface_handover_start_pending = 0U;
        }
    }
    {
        static AppInterfaceEngineeringActivity reported_activity = {0};
        static uint32_t reported_error = NO_ERROR;
        AppInterfaceEngineeringReadback engine = {0};
        /* 复用故障管理器当前权威异步首因，不能被随后写入的普通全局错误遮住。 */
        const uint32_t async_error = FaultManager_GetLatchedAsyncError();
        const uint32_t external_error = async_error != NO_ERROR ? async_error : g_measurement.device_status.error_code;
        if ((AppInterfaceEngineering_IsActive() != 0U) && (external_error != NO_ERROR) &&
            (external_error != STATE_SWITCH) && (AppInterfaceEngineering_Readback(&engine) == 1U)) {
            /* 同一电平不能每轮抢占TRIP回执；新活动、变码或清除后重现仍作为新故障报告。 */
            if ((reported_error != external_error) || (reported_activity.owner != engine.activity.owner) ||
                (reported_activity.ticket != engine.activity.ticket) ||
                (reported_activity.generation != engine.activity.generation)) {
                reported_activity = engine.activity;
                reported_error = external_error;
                AppInterfaceEngineering_ReportFault(external_error);
            }
        } else {
            /* 这里只撤销转发边沿记忆，不清Engine锁存、全局错误或实际清理义务。 */
            reported_error = NO_ERROR;
        }
    }
    /* 交接推进期间收到的STOP同样必须在本轮Engine动作之前交给原取消owner。 */
    (void)App_TryProcessInterfaceStop();
    (void)AppInterfaceEngineering_Step();
    /* Engine有界I/O期间到达的完整STOP先取消原恢复意图，不能让恢复后的新START抢先。 */
    (void)App_TryProcessInterfaceStop();
    (void)AppInterfaceBoardCoordinator_PollRecovery();
    /* 授票前失败仍须实际请求停止；纯锁存状态不是电机停止事实，原TRIP和资源债务保持。 */
    AppInterfaceBoardCoordinator_ServiceFaultStop();
    if (App_IsInterfaceLevelActive() != 0U) {
        /* 安全 owner 尚持票或未结清时不进入普通动作，也不套用普通 50 ms 节拍。 */
        if (new_command_ready != 0U) {
            SafetyOutputActivityLease no_ordinary_activity = {0};
            SerialCommand_ProcessReady(no_ordinary_activity);
        }
        return;
    }
    /* 申请安全资格时不持普通票，防止等待自己的普通活动退出。 */
    if (SerialCommand_TryProcessInterfaceReady() != 0U) {
        return;
    }
#endif
    activity = App_BeginOrdinaryActivity();
    App_ProcessInterfaceRuntimeIdle(activity);

    if (activity.result != SAFETY_OUTPUT_ACCESS_GRANTED) {
        if ((activity.result == SAFETY_OUTPUT_ACCESS_STATE_ERROR) ||
            (activity.result == SAFETY_OUTPUT_ACCESS_EXHAUSTED)) {
            App_AttemptOrdinaryActivityFaultStop();
        }
        /* 关闭分支只处理分类后允许的查询；测试没有原活动票时明确拒绝。 */
        if (new_command_ready != 0U) {
            SerialCommand_ProcessReady(activity);
        }
        App_ReportOrdinaryActivityResult(0U, activity.result, activity);
        HAL_Delay(50);
        return;
    }
    App_ReportOrdinaryActivityResult(0U, activity.result, activity);

    /* 任一步准入失败后，只归还本轮原活动。 */
    bool ordinary_work_active = App_CanStartOrdinaryWork(activity);
    /* 电源监控在内部原子发布权威 POWER 槽位；恢复服务每轮最多执行一次局部ADC/DMA重启。 */
    if (ordinary_work_active) {
        (void)PowerMonitor_ProcessDeferred();
        ordinary_work_active = App_CanStartOrdinaryWork(activity);
    }
    /* V4主动流解析、超时确认和质量故障锁存均由定时节拍/PendSV处理，不依赖阻塞主循环。 */
    /* 先输出PendSV已完成的紧急保存快照，确保所有printf仍在线程态。 */
    if (ordinary_work_active) {
        SerialCommand_ProcessDeferredReports();
        ordinary_work_active = App_CanStartOrdinaryWork(activity);
    }
    if (ordinary_work_active) {
        (void)MotorCtrl_PollRuntimePosition();
        ordinary_work_active = App_CanStartOrdinaryWork(activity);
    }
    if (ordinary_work_active) {
        (void)Weight_CheckCommunicationTimeout();
        ordinary_work_active = App_CanStartOrdinaryWork(activity);
    }
    if (ordinary_work_active) {
        HostCommu_ProcessDeferredLogs();
        ordinary_work_active = App_CanStartOrdinaryWork(activity);
    }
    if (ordinary_work_active) {
        AoOutput_ProcessDeferredDiagnostics();
        ordinary_work_active = App_CanStartOrdinaryWork(activity);
    }

    if (ordinary_work_active) {
        /* 第一优先级：处理刚收到的原始命令。
         * 这一层通常来自调试口/串口缓存，process_command() 会把字符命令翻译成具体动作，
         * 必要时再写入 g_deviceParams.command。 */
        if (new_command_ready != 0U) {
            /* 先解析完整帧；只有解析确认的控制命令才会取消自动恢复。 */
            SerialCommand_ProcessReady(activity);
        }
        /* 第二优先级：执行已经挂起的正式命令。
         * 这类命令通常来自上位机、参数区或其他控制入口，是系统真正的业务入口。 */
        else if (DeviceCommand_TakePending(&pending_command)) {
            /* 参数命令同样打断自动恢复，主循环本轮只执行最新命令。 */
            FaultRecovery_Cancel("formal command");
            App_ExecuteMeasureCommand(pending_command, activity);
        }
        /* 第三优先级：自动恢复期间保持原错误状态，每 1 秒检查一次部件参数。
         * 恢复模块只返回是否需要重跑命令，真正执行仍留在主循环。 */
        else {
            ordinary_work_active = App_CanStartOrdinaryWork(activity);
            if (ordinary_work_active) {
                FaultRecoveryResult recovery = FaultRecovery_Poll();
                if (recovery.handled != 0U) {
                    /* 恢复模块只返回是否需要重跑命令，真正命令分发仍由主循环统一执行。 */
                    if (recovery.should_retry_command != 0U) {
                        CommandType selected_command = CMD_NONE;
                        uint32_t primask;
                        bool pending_selected;
                        bool retry_committed = false;

                        /*
                         * 参数准备、正式命令让位和恢复计数提交必须位于同一个短临界区。
                         * 该区间只做 RAM 仲裁；日志、HAL 和实际测量均在恢复中断后执行。
                         */
                        primask = __get_PRIMASK();
                        __disable_irq();
                        pending_selected = DeviceCommand_PrepareRecoveryExecutionLocked(
                            recovery.retry_command, &selected_command);
                        if ((!pending_selected) && (selected_command != CMD_NONE)) {
                            retry_committed =
                                FaultRecovery_CommitRetryDispatchLocked(selected_command);
                        }
                        __set_PRIMASK(primask);

                        if (pending_selected) {
                            /* 临界区内已消费并发布正式命令；退出后再做取消日志和业务执行。 */
                            FaultRecovery_Cancel("formal command");
                            App_ExecuteMeasureCommand(selected_command, activity);
                        } else if (retry_committed) {
                            /* 提交点之后到达的异步事件或新命令属于后续事件，由运行流程继续处理。 */
                            App_ExecuteMeasureCommand(selected_command, activity);
                        } else { /* No action. */ }
                    }
                    if (App_CanStartOrdinaryWork(activity)) { process_device_params_deferred_tasks(); }
                    /* 普通恢复保留原节拍；已经受理的安全交接立即让回主循环继续。 */
                    App_FinishOrdinaryCycle(activity);
                    return;
                }

                /* 第四优先级：没有新命令且没有自动恢复动作时，才做错误态兜底。
                 * 也就是说：自动恢复会先保持原错误状态，空闲兜底只处理未纳入恢复流程的全局错误。 */
                ordinary_work_active = App_CanStartOrdinaryWork(activity);
                if (ordinary_work_active) {
                    if (App_HandleIdleGlobalError() != 0U) {
                        if (App_CanStartOrdinaryWork(activity)) { process_device_params_deferred_tasks(); }
                        App_FinishOrdinaryCycle(activity); /* 普通错误兜底保留节拍，交接收容不额外延迟。 */
                        return;
                    }
                }
            }
        }
    }
    /* 正常到达本轮尾声时，再核验一次延迟保存准入。 */
    if (ordinary_work_active) {
        if (App_CanStartOrdinaryWork(activity)) { process_device_params_deferred_tasks(); }
    }
    App_FinishOrdinaryCycle(activity); /* 普通循环保留50毫秒，安全交接沿原独立调度继续。 */
}

#if !defined(__BYTE_ORDER__) || !defined(__ORDER_LITTLE_ENDIAN__) || \
    (__BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__)
#error "Enum byte projection requires a little-endian target"
#endif
