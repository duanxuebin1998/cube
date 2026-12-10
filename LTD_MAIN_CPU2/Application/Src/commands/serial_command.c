/*
 * serial_command.c
 *
 * 文件职责：在线程态分发查询、正式业务、维护测试和停止类串口命令。
 */

#include "serial_command.h"

#include "app_main.h"
#include "app_version.h"
#include "AS5145.h"
#include "encoder.h"
#include "error_log.h"
#include "fault_recovery.h"
#include "power_monitor.h"
#include "serial_command_parser.h"
#include "system_parameter.h"
#include "service_debug.h"

#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
#include "app_interface_engineering.h"
#include "app_interface_platform.h"
#include "app_interface_output_port.h"
#include "app_interface_board_coordinator.h"
#include "sensor_uart6_owner.h"
#endif

#include <stdio.h>
#include <string.h>
#include "conditional_logic.h"

/* 只复用同一本地完整帧的解析值；不缓存邮箱解析或替代I/O后的新STOP观察。 */
static void SerialCommand_DispatchParsed(const uint8_t *command,
    SafetyOutputActivityLease activity, SerialCommandParseResult parsed);

static uint8_t SerialCommand_IsReadOnlyTest(const uint8_t *command)
{
    const char *text = (const char *)command;

    if (text == NULL) {
        return 0U;
    }
#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
    /* 台架帮助只读，不取消正在等待的恢复流程。 */
    if (strcmp(text, "SSB?") == 0 || strcmp(text, "ILFLOW?") == 0) { return 1U; }
#endif
    if (((((
            ((
                (strcmp(text, "LF?") == 0)) ? 1 : ((((
                (((strcmp(text, "V3?") == 0)) ? 1 : (((strcmp(text, "V4?") == 0)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : ((((
            ((
                (strcmp(text, "SPC") == 0)) ? 1 : ((((
                (((strncmp(text, "V3R=", 4U) == 0)) ? 1 : (((strncmp(text, "V4R=", 4U) == 0)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : 0))) {
        return 1U;
    }
    return 0U;
}

/* 调试串口逐字节命令接收状态。 */
static SerialCommandRxState s_serial_command_rx;
/* 超长命令事件已经就绪、等待前台输出错误提示的标志。 */
static volatile uint8_t s_serial_command_too_long_ready = 0U;
/* 完整调试命令已经组帧、等待前台解析执行的标志。 */
volatile uint8_t new_command_ready = 0U;
/* 阻塞测量期间每种纯查询只保留一次回复；腾出收帧槽，后续STOP仍可到达。 */
static volatile uint8_t s_serial_deferred_query_mask;
static const struct {
    const uint8_t *text;
    SerialCommandKind kind;
} s_serial_read_only_queries[] = {
    {(const uint8_t *)"HELP", SERIAL_COMMAND_KIND_HELP},
    {(const uint8_t *)"VER?", SERIAL_COMMAND_KIND_VERSION},
    {(const uint8_t *)"STAT?", SERIAL_COMMAND_KIND_STATUS},
    {(const uint8_t *)"ERR?", SERIAL_COMMAND_KIND_ERROR},
    {(const uint8_t *)"PWR?", SERIAL_COMMAND_KIND_POWER_STATUS},
    {(const uint8_t *)"ENC?", SERIAL_COMMAND_KIND_ENCODER_STATUS}
};
#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
/* 仅标记当前完整邮箱已经在线程做过参数预检；ISR发布新帧前清零，不作资格凭据。 */
static volatile uint8_t s_interface_ready_prechecked;
/* 原入口采集交接快照时可能重入普通等待检查，不能递归受理下一条17。 */
static uint8_t s_interface_dispatching;
/* 同一帧的首字节与完成边界均须普通准入开放；安全关门会把在途帧标记为旧请求。 */
static volatile uint8_t s_ordinary_receive_admitted;
static uint8_t SerialCommand_ReadOrdinaryReceiveAdmission(void);
static uint8_t SerialCommand_IsClosedControlFrame(const uint8_t *command,
    SerialCommandParseResult parsed);
static uint8_t SerialCommand_RejectClosedControlFrame(const uint8_t *command,
    SerialCommandParseResult parsed);
#endif

/**
 * @brief 将已严格校验的正式单字母命令映射为统一业务命令枚举。
 *
 * @param command 已经通过正式命令语法校验的单字节 ASCII 命令字母。
 * @return I、G、K、R、W、O、P、Q 分别映射回零、探底、找油、分布测量、找水、空载标定、满载标定和恢复出厂命令；其他字符返回 CMD_UNKNOWN。
 */
static CommandType SerialCommand_MapFormalCommand(uint8_t command)
{
    CommandType qac_switch_result;

    switch (command) {
    case (uint8_t)'I': qac_switch_result = CMD_BACK_ZERO;
        break;
    case (uint8_t)'G': qac_switch_result = CMD_FIND_BOTTOM;
        break;
    case (uint8_t)'K': qac_switch_result = CMD_FIND_OIL;
        break;
    case (uint8_t)'R': qac_switch_result = CMD_MEASURE_DISTRIBUTED;
        break;
    case (uint8_t)'W': qac_switch_result = CMD_FIND_WATER;
        break;
    case (uint8_t)'O': qac_switch_result = CMD_SET_EMPTY_WEIGHT;
        break;
    case (uint8_t)'P': qac_switch_result = CMD_SET_FULL_WEIGHT;
        break;
    case (uint8_t)'Q': qac_switch_result = CMD_RESTORE_FACTORY;
        break;
    default:  qac_switch_result = CMD_UNKNOWN;
        break;
    }
    return qac_switch_result;
}

/**
 * @brief 打印现场可用命令族摘要，详细参数由协议卷维护。
 */
static void SerialCommand_PrintHelp(void)
{
    /* 本文件提示输出仅供观察，不参与动作或故障判断。 */ (void)printf("HELP 正式命令：I/G/K/R/W/O/P/Q，Q=恢复出厂参数\r\n");
    (void)printf("HELP 安全与查询：STOP/HELP/VER?/STAT?/ERR?/PWR?/ENC?\r\n");
    (void)printf("HELP 掉电保存测试：PWRTEST（不伪造ADC低压）\r\n");
    (void)printf("HELP 运动：A0/A+mm/A-mm/B/BE/BJ/BJP\r\n");
    (void)printf("HELP 通信与诊断：SC/SPC/SPS/SPR/SPN=<name>/V3?/V3P/V3D/V3L/V3A/V3R=xx/V3W=20..114,value;V4?/V4W=66..160,raw32/YS/YC/YT\r\n");
    (void)printf("HELP 测试：C/D/E/F/H/J/L/M/N/T0-TU/AO/X\r\n");
    (void)printf("HELP 找液位：LF/LF=<频率Hz>[,<死区Hz>]/LF?，STOP=停止\r\n");
    (void)printf("HELP 详细参数见《CPU2串口调试命令协议卷》\r\n");
}

/**
 * @brief 打印 CPU2 固件、共享协议和当前参数存储版本。
 */
static void SerialCommand_PrintVersion(void)
{
    (void)printf("VERSION cpu2=%s protocol=%lu param=%lu\r\n",
           CPU2_APP_VERSION_STRING,
           (uint32_t)DEVICE_PROTOCOL_VERSION,
           (uint32_t)g_deviceParams.param_version);
}

/**
 * @brief 打印设备状态、当前命令和待执行命令的只读快照。
 */
#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
static uint8_t SerialCommand_IsRecoveryText(const uint8_t *command)
{
    return (uint8_t)((command != NULL) &&
        ((strcmp((const char *)command, "17?") == 0) ||
         (strncmp((const char *)command, "17 ", 3U) == 0)));
}

static uint8_t SerialCommand_ReadRecoveryNumber(const char **cursor, uint64_t *number)
{
    const char *text = *cursor;
    uint64_t value = 0U;
    uint8_t digits = 0U;
    while ((*text >= '0') && (*text <= '9')) {
        uint32_t digit = (uint32_t)(*text - '0');
        if (value > (UINT64_MAX - digit) / 10U) { return 0U; }
        value = value * 10U + digit;
        digits = 1U; ++text;
    }
    if ((digits != 1U) || (value == 0U) || (value == UINT64_MAX)) { return 0U; }
    *cursor = text; *number = value;
    return 1U;
}

/* 仅独立Debug语法；裸17仍走原处理且不能复位故障。请求只排检查，不报告已复位。 */
static uint8_t SerialCommand_ProcessRecovery(const uint8_t *command)
{
    AppInterfaceOwnerResult result;
    if (SerialCommand_IsRecoveryText(command) != 1U) { return 0U; }
    if (strcmp((const char *)command, "17?") == 0) {
        AppInterfaceRecoveryChallenge challenge = {0};
        AppInterfaceBoardCoordinatorReadback recovery = {0};
        AppInterfaceEngineeringReadback runtime = {0};
        if ((AppInterfaceBoardCoordinator_Readback(&recovery) == 1U) && (recovery.recovery_pending == 1U)) {
            (void)AppInterfaceEngineering_Readback(&runtime);
            (void)printf("RECOVERY_STATUS pending=%u phase=%u error=0x%08lX started_ms=%llu deadline_ms=%llu sensor_session=%llu sensor_frame_ms=%llu output_ms=%llu runtime_fault_locked=%u recovered_fault=0x%08lX\r\n",
                (uint_fast32_t)recovery.recovery_pending, (uint_fast32_t)recovery.recovery_phase,
                (uint32_t)recovery.recovery_error,
                (uint64_t)recovery.recovery_started_at_ms,
                (uint64_t)recovery.recovery_deadline_ms,
                (uint64_t)recovery.recovery_sensor_session,
                (uint64_t)recovery.recovery_sensor_frame_ms,
                (uint64_t)recovery.recovery_output_observed_ms,
                (uint_fast32_t)(runtime.state == SAFETY_RUNTIME_STATE_FAULT_LOCKED),
                (uint32_t)runtime.recovered_fault_code);
            return 1U;
        }
        result = AppInterfaceBoardCoordinator_ReadRecoveryChallenge(APP_INTERFACE_MANUAL_HOST, &challenge);
        if (result == APP_INTERFACE_OWNER_OK) {
            (void)printf("RECOVERY_CHALLENGE boot=%llu nonce=%llu expires_ms=%llu fault_class=%u\r\n",
                (uint64_t)challenge.boot_incarnation_id, (uint64_t)challenge.nonce,
                (uint64_t)challenge.expires_at_ms, (uint_fast32_t)challenge.fault_class);
        } else {
            (void)printf("ERR cmd=17? reason=%s\r\n", (result == APP_INTERFACE_OWNER_FAILED) ?
                "MAINTENANCE_REQUIRED" : "RECOVERY_NOT_READY");
        }
    } else {
        AppInterfaceRecoveryIntent intent = {0};
        const char *cursor = (const char *)command + 3U;
        intent.source = APP_INTERFACE_MANUAL_HOST;
        if ((SerialCommand_ReadRecoveryNumber(&cursor, &intent.boot_incarnation_id) != 1U) ||
            (*cursor++ != ' ') || (SerialCommand_ReadRecoveryNumber(&cursor, &intent.nonce) != 1U) ||
            (*cursor != '\0')) {
            (void)printf("ERR cmd=17 reason=INVALID_RECOVERY_FORMAT\r\n");
            (void)printf("安全恢复请求拒绝\t原因：恢复凭据格式错误，未发起恢复\r\n"); return 1U;
        }
        result = AppInterfaceBoardCoordinator_RequestRecoveryIntent(&intent);
        if (result == APP_INTERFACE_OWNER_PENDING) {
            (void)printf("PENDING cmd=17 recovery=CHECKING\r\n");
        } else { (void)printf("ERR cmd=17 reason=STALE_OR_UNQUALIFIED_RECOVERY\r\n");
            (void)printf("安全恢复请求拒绝\t原因：凭据过期、身份不符或恢复条件未满足，保持原故障与收容状态\r\n"); }
    }
    return 1U;
}

#endif

#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
static const char *SerialCommand_InterfaceStateName(SafetyRuntimeState state)
{
    switch (state) {
    case SAFETY_RUNTIME_STATE_IDLE: return "IDLE";
    case SAFETY_RUNTIME_STATE_ENTERING: return "ENTERING";
    case SAFETY_RUNTIME_STATE_SEARCHING: return "SEARCHING";
    case SAFETY_RUNTIME_STATE_TRACKING: return "TRACKING";
    case SAFETY_RUNTIME_STATE_EXITING: return "EXITING";
    case SAFETY_RUNTIME_STATE_FAULT_LOCKED: return "FAULT_LOCKED";
    case SAFETY_RUNTIME_STATE_STOPPING_FOR_REVERSAL: return "STOPPING_FOR_REVERSAL";
    case SAFETY_RUNTIME_STATE_STOPPING_FOR_STABILITY: return "STOPPING_FOR_STABILITY";
    default: return "UNKNOWN";
    }
}
#endif

static void SerialCommand_PrintStatus(void)
{
    const uint32_t device_state =
        (uint32_t)g_measurement.device_status.device_state;
    const uint32_t current_command =
        (uint32_t)g_measurement.device_status.current_command;
    const uint32_t pending_command = (uint32_t)g_deviceParams.command;
    const uint32_t zero_point_status =
        (uint32_t)g_measurement.device_status.zero_point_status;
    const uint32_t work_mode =
        (uint32_t)g_measurement.device_status.work_mode;

    (void)printf("STATUS state=0x%04lX current=%lu pending=%lu zero=%lu work=%lu\r\n",
           device_state, current_command, pending_command,
           zero_point_status, work_mode);
#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
    {
        AppInterfaceEngineeringReadback interface_status = {0};
        AppInterfaceOutputCommittedResult interface_result = {0};
#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
        AppInterfaceOutputReadback output_status = {0};
        AppInterfaceBoardCoordinatorReadback board_status = {0};
        /* 只读同一协调器RAM，查询不触发FRAM初始化、故障清除或输出动作。 */
        if (AppInterfaceBoardCoordinator_Readback(&board_status) == 1U) {
            (void)printf("界位交接 状态=%lu 取消请求=%u 缺项=0x%08lX 身份就绪=%u 待本地初始化=%u 身份结果=%lu 存储结果=%lu\r\n",
                (uint32_t)board_status.phase, (uint_fast32_t)board_status.handover_cancel_requested,
                (uint32_t)board_status.missing_mask, (uint_fast32_t)board_status.identity_ready,
                (uint_fast32_t)board_status.identity_requires_local_initialization,
                (uint32_t)board_status.identity_result, (uint32_t)board_status.identity_storage_status);
            (void)printf("界位交接诊断 首故障=0x%08lX 待清理=%u 已取得资源=0x%08lX 待清理资源=0x%08lX 恢复阶段=%u 恢复结果=0x%08lX\r\n",
                (uint32_t)board_status.first_error, (uint_fast32_t)board_status.cleanup_required,
                (uint32_t)board_status.live_acquired_mask, (uint32_t)board_status.cleanup_mask,
                (uint_fast32_t)board_status.recovery_phase, (uint32_t)board_status.recovery_error);
            (void)printf("界位故障停机 已尝试=%u 返回=%lu 交接运动返回=%lu\r\n",
                (uint_fast32_t)board_status.fault_stop_attempted, (uint32_t)board_status.fault_stop_result,
                (uint32_t)board_status.last_motion_error);
        }
#endif
        if (AppInterfaceEngineering_Readback(&interface_status) == 1U) {
            (void)printf("INTERFACE state=%s binding=%lu active=%u fault=%lu error=%lu port=%lu action=%lu\r\n",
                   SerialCommand_InterfaceStateName(interface_status.state),
                   (uint32_t)AppInterfaceBinding_GetStage(),
                   (uint_fast32_t)interface_status.active,
                   (uint32_t)interface_status.fault_reason,
                   (uint32_t)interface_status.last_error,
                   (uint32_t)interface_status.last_port_result,
                   (uint32_t)interface_status.pending_action.action_id);
#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
            (void)printf("界位运行诊断 首故障=0x%08lX 最近内部错误=%lu 故障类别=%u 权限丢失=%u 待清理=%u 原活动=%llu\r\n",
                (uint32_t)interface_status.first_fault_code, (uint32_t)interface_status.last_error,
                (uint_fast32_t)interface_status.fault_class, (uint_fast32_t)interface_status.authority_lost,
                (uint_fast32_t)interface_status.cleanup_required, (uint64_t)interface_status.activity.ticket);
#endif
        } else {
            (void)printf("INTERFACE state=NOT_READY binding=%lu\r\n",
                   (uint32_t)AppInterfaceBinding_GetStage());
        }
        /* 只返回结果owner当前确认的发布值；请求位置和旧缓存不构成测量结果。 */
        if ((AppInterfaceOutputPort_ReadCommittedResult(&interface_result) ==
             APP_INTERFACE_ENGINEERING_PORT_OK) && (interface_result.valid == 1U)) {
            (void)printf("INTERFACE_RESULT valid=1 position_01mm=%ld frequency_hz_x1000=%lu sample=%lu generation=%lu\r\n",
                   (int32_t)interface_result.position_01mm,
                   (uint32_t)interface_result.frequency_hz_x1000,
                   (uint32_t)interface_result.sample_counter,
                   (uint32_t)interface_result.generation);
            (void)printf("INTERFACE_RESULT_ID session=%llu config=%lu safety=%lu coordinate=%lu captured_ms=%llu expires_ms=%llu\r\n",
                   (uint64_t)interface_result.session_id,
                   (uint32_t)interface_result.source_param_generation,
                   (uint32_t)interface_result.safety_config_generation,
                   (uint32_t)interface_result.coordinate_generation,
                   (uint64_t)interface_result.captured_at_ms,
                   (uint64_t)interface_result.valid_until_ms);
        } else {
            (void)printf("INTERFACE_RESULT valid=0\r\n");
        }
#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
        /* 只打印缓存事实；STAT不执行SPI，也不把已写电流声称为端子实测。 */
        if (AppInterfaceOutputPort_Readback(&output_status) == 1U) {
            const AppInterfaceOutputAoFeedback *ao = &output_status.ao_feedback;
            (void)printf("INTERFACE_AO_LAST_FEEDBACK action=%lu captured_ms=%llu failed=%u write_ok=%u written_mA_x1000=%lu diag_complete=%u path_qualified=%u\r\n",
                   (uint32_t)ao->fact.action_id,
                   (uint64_t)ao->fact.captured_at_ms,
                   (uint_fast32_t)output_status.failed,
                   (uint_fast32_t)ao->current_write_confirmed,
                   (uint32_t)ao->written_current_mA_x1000,
                   (uint_fast32_t)ao->diagnostics_complete,
                   (uint_fast32_t)ao->output_path_confirmed);
            (void)printf("INTERFACE_AO_LAST_DIAG control_ok=%u protection_1s_ok=%u faults=0x%08lX terminal_measured=%u measured_mA_x1000=%lu\r\n",
                   (uint_fast32_t)ao->control_verified,
                   (uint_fast32_t)ao->protection_1s_verified,
                   (uint32_t)ao->fault_flags,
                   (uint_fast32_t)ao->terminal_measurement_valid,
                   (uint32_t)((ao->terminal_measurement_valid == 1U) ? ao->confirmed_current_mA_x1000 : 0U));
            (void)printf("INTERFACE_AO_PROCESS base_mA_x1000=%lu target_mA_x1000=%lu limits_generation=%lu damped=%u\r\n",
                   (uint32_t)output_status.process_current_before_correction_mA_x1000,
                   (uint32_t)output_status.process_current_target_mA_x1000,
                   (uint32_t)output_status.ao_process_contract_generation,
                   (uint_fast32_t)output_status.process_damping_applied);
        }
#endif
    }
#endif
}

/**
 * @brief 打印当前错误码及统一错误名称、模块和原因。
 */
static void SerialCommand_PrintError(void)
{
    uint32_t error_code = g_measurement.device_status.error_code;

    (void)printf("ERROR code=0x%08lX name=%s module=%s reason=%s\r\n",
           (uint32_t)error_code,
           ErrorLog_GetCodeName(error_code),
           ErrorLog_GetModuleByCode(error_code),
           ErrorLog_GetReasonByCode(error_code));
}

/**
 * @brief 把编码器最近持久化结果转换为稳定的串口文本。
 *
 * @details 调用场景：ENC?状态输出。
 * @note 关键约束：只返回静态字符串，不访问硬件、不修改状态。
 *
 * @param result 编码器最近一次持久化结果枚举，用于映射为稳定串口文字。
 * @return 返回稳定的串口文本对应的只读文本首地址；内容由当前输入或语言配置选择，调用方不得修改或释放。
 */
static const char *SerialCommand_GetPersistResultName(EncoderPersistResult result)
{
    const char *qac_switch_result;

    switch (result) {
    case ENCODER_PERSIST_RESULT_OK:
        qac_switch_result = "成功";
        break;
    case ENCODER_PERSIST_RESULT_FAILED:
        qac_switch_result = "失败";
        break;
    case ENCODER_PERSIST_RESULT_NONE:
    default:
        qac_switch_result = "未发生";
        break;
    }
    return qac_switch_result;
}

/**
 * @brief 把本次上电判定的上一次掉电存储结果转换为稳定串口文本。
 *
 * @details 调用场景：ENC?状态输出。
 * @note 关键约束：结果在初始化时固定，不被本次启动后的普通保存覆盖。
 *
 * @param result 本次启动对上次掉电保存的判定结果枚举，用于映射为稳定串口文字。
 * @return 返回稳定串口文本对应的只读文本首地址；内容由当前输入或语言配置选择，调用方不得修改或释放。
 */
static const char *SerialCommand_GetPowerLossResultName(EncoderPowerLossPersistResult result)
{
    const char *qac_switch_result;

    switch (result) {
    case ENCODER_POWER_LOSS_RESULT_SUCCESS:
        qac_switch_result = "成功";
        break;
    case ENCODER_POWER_LOSS_RESULT_INCOMPLETE:
        qac_switch_result = "失败或未完成";
        break;
    case ENCODER_POWER_LOSS_RESULT_NO_RECORD:
    default:
        qac_switch_result = "无可判定记录";
        break;
    }
    return qac_switch_result;
}

/**
 * @brief 输出24V监测和紧急保存请求状态。
 *
 * @details 调用场景：线程态处理PWR?命令。
 * @note 关键约束：只读取一致RAM快照，不直接操作ADC看门狗或FRAM。
 */
static void SerialCommand_PrintPowerStatus(void)
{
    PowerMonitorDebugSnapshot snapshot;

    if (!PowerMonitor_GetDebugSnapshot(&snapshot)) {
        (void)printf("PWR 电源监测：状态=不可用\r\n");
        return;
    }
    (void)printf("PWR 电源监测：ADC=%lu，24V电压=%lu毫伏，监控状态=%u，首次故障=0x%08lX，当前故障=0x%08lX，恢复原因=0x%08lX，恢复尝试=%u/%u，低压活动=%u，电机锁存=%u，恢复计时=%u毫秒，本次上电触发=%lu，最近触发ADC=%lu，紧急布防=%u，紧急保存中=%u，DMA运行=%u，ADC过载=%u\r\n",
           (uint32_t)snapshot.adc_sample,
           (uint32_t)snapshot.millivolts_24v,
           (uint_fast32_t)snapshot.monitor_state,
           (uint32_t)snapshot.first_fault_code,
           (uint32_t)snapshot.latched_fault_code,
           (uint32_t)snapshot.recovery_cause_code,
           (uint_fast32_t)snapshot.recovery_attempts,
           (uint_fast32_t)POWER_MONITOR_RECOVERY_RETRY_LIMIT,
           (uint_fast32_t)snapshot.power_fail_active,
           (uint_fast32_t)snapshot.motor_inhibited,
           (uint_fast32_t)snapshot.recover_stable_ms,
           (uint32_t)snapshot.trip_count,
           (uint32_t)snapshot.last_trip_adc_sample,
           (uint_fast32_t)snapshot.emergency_persistence_armed,
           (uint_fast32_t)snapshot.emergency_persistence_pending,
           (uint_fast32_t)snapshot.dma_running,
           (uint_fast32_t)snapshot.adc_overrun);
}

/**
 * @brief 输出编码器当前值、已保存值和FRAM提交状态。
 *
 * @details 调用场景：线程态处理ENC?命令。
 * @note 关键约束：只读取一致RAM快照，不在查询路径访问FRAM。
 */
static void SerialCommand_PrintEncoderStatus(void)
{
    EncoderDebugSnapshot snapshot;
    AS5145DiagnosticSnapshot ssi_snapshot;
    uint64_t link_total;
    uint64_t process_total;
    uint32_t link_quality_x1000;
    uint32_t parity_quality_x1000;
    uint32_t process_quality_x1000;
    uint32_t link_bad_frames;
    uint32_t parity_bad_frames;

    if (((
            !Encoder_GetDebugSnapshot(&snapshot)) ? 1 : ((
            !AS5145_GetDiagnosticSnapshot(&ssi_snapshot)) ? 1 : 0))) {
        (void)printf("ENC 编码器：状态=不可用\r\n");
        return;
    }

    link_bad_frames = (ssi_snapshot.disconnected_pattern_count > ssi_snapshot.frame_count) ?
                      ssi_snapshot.frame_count : ssi_snapshot.disconnected_pattern_count;
    parity_bad_frames = (ssi_snapshot.parity_count > ssi_snapshot.frame_count) ?
                        ssi_snapshot.frame_count : ssi_snapshot.parity_count;
    link_total = (uint64_t)ssi_snapshot.frame_count +
                 (uint64_t)ssi_snapshot.transfer_error_count;
    process_total = link_total;
    link_quality_x1000 = (link_total == 0ULL) ? 0U :
        (uint32_t)((((uint64_t)ssi_snapshot.frame_count - link_bad_frames) * 100000ULL) /
                   link_total);
    parity_quality_x1000 = (ssi_snapshot.frame_count == 0U) ? 0U :
        (uint32_t)((((uint64_t)ssi_snapshot.frame_count - parity_bad_frames) * 100000ULL) /
                   (uint64_t)ssi_snapshot.frame_count);
    process_quality_x1000 = (process_total == 0ULL) ? 0U :
        (uint32_t)((((process_total > ssi_snapshot.queue_overrun_count) ?
                     (process_total - ssi_snapshot.queue_overrun_count) : 0ULL) * 100000ULL) /
                   process_total);

    (void)printf("ENC 编码器：当前累计=%ld，已保存=%ld，未保存差值=%ld，当前单圈=%u，已保存单圈=%u，单圈差值=%ld，位置有效=%u，普通保存中=%u，紧急保存中=%u，存储代次=%lu，活动槽=%c，最近提交=%s，上次掉电保存=%s，故障锁存=%u，锁存码=0x%08lX，最近错误=0x%08lX，同步=%u，重同步=%u，启动稳定=%u，候选增量=%d，上限=%u，间隔=%lums，拒绝原因=%u，拒绝总数=%lu，方向不一致=%lu\r\n",
           (int32_t)snapshot.encoder_count,
           (int32_t)snapshot.saved_count,
           (int32_t)snapshot.unsaved_count,
           (uint_fast32_t)snapshot.current_angle,
           (uint_fast32_t)snapshot.saved_angle,
           (int32_t)snapshot.raw_delta,
           (uint_fast32_t)snapshot.position_valid,
           (uint_fast32_t)snapshot.persistence_pending,
           (uint_fast32_t)snapshot.emergency_persistence_pending,
           (uint32_t)snapshot.generation,
           (char)snapshot.active_slot,
           SerialCommand_GetPersistResultName(snapshot.last_commit_result),
           SerialCommand_GetPowerLossResultName(snapshot.boot_power_loss_result),
           (uint_fast32_t)snapshot.fault_latched,
           (uint32_t)ssi_snapshot.latched_error_code,
           (uint32_t)ssi_snapshot.last_error_code,
           (uint_fast32_t)snapshot.angle_synchronized,
           (uint_fast32_t)snapshot.runtime_resynchronizing,
           (uint_fast32_t)snapshot.boot_stable_count,
           (int_fast32_t)snapshot.last_candidate_delta,
           (uint_fast32_t)snapshot.last_candidate_limit,
           (uint32_t)snapshot.last_candidate_dt_ms,
           (uint_fast32_t)snapshot.last_reject_reason,
           (uint32_t)snapshot.rejected_sample_count,
           (uint32_t)snapshot.direction_mismatch_count);
    (void)printf("ENC SSI：原始=%02X %02X %02X %02X，解析有效=%u，角度=%u，OCF=%u，COF=%u，LIN=%u，MagINCn=%u，MagDECn=%u，校验=%u，连续错误=0x%08lX，连续数=%u，恢复正常数=%u，帧=%lu，异常证据=%lu，溢出=%lu，超时=%lu，校验错=%lu，OCF=%lu，COF=%lu，LIN=%lu，跳变=%lu，其他=%lu，最后正常=%lu，最后异常=%lu\r\n",
           (uint_fast32_t)ssi_snapshot.raw[0],
           (uint_fast32_t)ssi_snapshot.raw[1],
           (uint_fast32_t)ssi_snapshot.raw[2],
           (uint_fast32_t)ssi_snapshot.raw[3],
           (uint_fast32_t)ssi_snapshot.parsed_valid,
           (uint_fast32_t)ssi_snapshot.parsed.angle,
           (uint_fast32_t)ssi_snapshot.parsed.OCF,
           (uint_fast32_t)ssi_snapshot.parsed.COF,
           (uint_fast32_t)ssi_snapshot.parsed.LIN,
           (uint_fast32_t)ssi_snapshot.parsed.MagINCn,
           (uint_fast32_t)ssi_snapshot.parsed.MagDECn,
           (uint_fast32_t)ssi_snapshot.parsed.parity_ok,
           (uint32_t)ssi_snapshot.consecutive_error_code,
           (uint_fast32_t)ssi_snapshot.consecutive_bad_count,
           (uint_fast32_t)ssi_snapshot.recovery_good_count,
           (uint32_t)ssi_snapshot.frame_count,
           (uint32_t)ssi_snapshot.error_count,
           (uint32_t)ssi_snapshot.queue_overrun_count,
           (uint32_t)ssi_snapshot.timeout_count,
           (uint32_t)ssi_snapshot.parity_count,
           (uint32_t)ssi_snapshot.ocf_count,
           (uint32_t)ssi_snapshot.cof_count,
           (uint32_t)ssi_snapshot.lin_count,
           (uint32_t)ssi_snapshot.position_jump_count,
           (uint32_t)ssi_snapshot.other_error_count,
           (uint32_t)ssi_snapshot.last_ok_tick,
           (uint32_t)ssi_snapshot.last_bad_tick);
    (void)printf("ENC 质量：链路=%lu.%03lu%%，校验=%lu.%03lu%%，处理=%lu.%03lu%%，传输失败=%lu，断线帧=%lu，处理溢出=%lu，统计范围=本次上电\r\n",
           (uint32_t)(link_quality_x1000 / 1000U),
           (uint32_t)(link_quality_x1000 % 1000U),
           (uint32_t)(parity_quality_x1000 / 1000U),
           (uint32_t)(parity_quality_x1000 % 1000U),
           (uint32_t)(process_quality_x1000 / 1000U),
           (uint32_t)(process_quality_x1000 % 1000U),
           (uint32_t)ssi_snapshot.transfer_error_count,
           (uint32_t)ssi_snapshot.disconnected_pattern_count,
           (uint32_t)ssi_snapshot.queue_overrun_count);
}

/**
 * @brief 请求一次不改变ADC状态的软件紧急保存测试。
 *
 * @details 调用场景：线程态处理PWRTEST命令。
 * @note 关键约束：命令只投递请求，最终提交结果由POWER_TEST_SAVE和ENC?确认。
 */
static void SerialCommand_RunPowerTest(void)
{
    PowerMonitorTestRequestResult result =
        PowerMonitor_RequestEmergencyPersistenceForTest();

    if (result == POWER_MONITOR_TEST_QUEUED) {
        (void)printf("PWRTEST 掉电保存测试：已排队=1\r\n");
    } else if (result == POWER_MONITOR_TEST_BUSY) {
        (void)printf("PWRTEST 掉电保存测试：已排队=0，原因=已有保存任务\r\n");
    } else {
        (void)printf("PWRTEST 掉电保存测试：已排队=0，原因=编码器位置无效\r\n");
    }
}

/**
 * @brief 在 UART 接收中断中把单字节写入串口命令环形缓冲区。
 *
 * @param byte UART 接收中断取得的单个原始字节，随后交给定长收帧状态机处理。
 * @note USART1 中断入口只记录字节和收帧事件，不在中断内打印或执行命令。
 */
void SerialCommand_RxByteFromIsr(uint8_t byte)
{
    SerialCommandRxEvent event;

    if (new_command_ready != 0U) {
        return;
    }

#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
    if (s_serial_command_rx.length == 0U && s_serial_command_rx.discarding == 0U && byte != '\r' && byte != '\n') {
        /* ISR仅锁存RAM准入；跨越安全会话的半帧不能在退出后升级为新控制请求。 */
        s_ordinary_receive_admitted = SerialCommand_ReadOrdinaryReceiveAdmission();
    }
#endif
    event = SerialCommandRx_PushByte(&s_serial_command_rx, byte);
    if (event == SERIAL_COMMAND_RX_READY) {
#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
        s_interface_ready_prechecked = 0U;
        s_ordinary_receive_admitted = (uint8_t)(s_ordinary_receive_admitted != 0U &&
            SerialCommand_ReadOrdinaryReceiveAdmission() != 0U);
#endif
        new_command_ready = 1U;
    } else if (event == SERIAL_COMMAND_RX_TOO_LONG) {
        s_serial_command_too_long_ready = 1U;
        new_command_ready = 1U;
    } else {
        /* 中断内只累计接收状态，未形成完整帧时不做额外处理。 */
    }
}

/* 既有命令切换检查的短临界区调用；只解析RAM，不打印或访问设备。 */
uint8_t SerialCommand_DeferReadOnlyReadyLocked(void)
{
    if ((((new_command_ready == 0U)) ? 1 : (((s_serial_command_too_long_ready != 0U)) ? 1 : 0))) {
        return 0U;
    }
    const SerialCommandParseResult parsed = SerialCommandParser_Parse(s_serial_command_rx.buffer);
    for (uint32_t loop_index = 0U; loop_index < (sizeof(s_serial_read_only_queries) / sizeof(s_serial_read_only_queries[0])); loop_index++) {
        if (parsed.kind == s_serial_read_only_queries[loop_index].kind) {
            s_serial_deferred_query_mask |= (uint8_t)(1U << loop_index);
            new_command_ready = 0U;
            return 1U;
        }
    }
    return 0U;
}

#if defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)
/* 上次安全动作未收尾时，仅在原调试串口处理只读查询，不能排入命令或清除启动故障。 */
void SerialCommand_ServiceInterfaceBootLock(void)
{
    uint8_t rejected = 0U;
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (new_command_ready != 0U && SerialCommand_DeferReadOnlyReadyLocked() == 0U) {
        s_serial_command_too_long_ready = 0U;
        new_command_ready = 0U;
        rejected = 1U;
    }
    __set_PRIMASK(primask);
    if (rejected != 0U) { (void)printf("ERR reason=INTERFACE_BOOT_LOCK\r\n"); }
    SerialCommand_ProcessDeferredReports();
}
#endif

/**
 * @brief 主循环先复制完整帧再清就绪标志，避免下一帧覆盖正在处理的文本。
 */
void SerialCommand_ProcessReady(SafetyOutputActivityLease activity)
{
    uint8_t command[SERIAL_COMMAND_RX_CAPACITY];

    if (new_command_ready == 0U) {
        return;
    }
    if (s_serial_command_too_long_ready != 0U) {
        s_serial_command_too_long_ready = 0U;
        new_command_ready = 0U;
        SerialCommand_ReportTooLong();
        return;
    }

    (void)memcpy(command, s_serial_command_rx.buffer, sizeof(command));
    command[sizeof(command) - 1U] = 0U;
    const SerialCommandParseResult parsed = SerialCommandParser_Parse(command);
#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
    if (SerialCommand_RejectClosedControlFrame(command, parsed) != 0U) { return; }
    /* 本轮普通票释放后再申请安全票；邮箱保持就绪，下一轮由独立入口消费。 */
    if ((activity.result == SAFETY_OUTPUT_ACCESS_GRANTED) &&
        (parsed.kind == SERIAL_COMMAND_KIND_INTERFACE_LEVEL_START)) {
        return;
    }
#endif
    new_command_ready = 0U;
    SerialCommand_DispatchParsed(command, activity, parsed);
}

/* 界位请求共用线回复；预检不另行授予受理，Debug仅附加绑定阶段。 */
static void SerialCommand_ReplyInterfaceStart(const uint8_t *command, AppInterfaceStartResult result)
{
    const char *reason = "NOT_READY";
    if (result == APP_INTERFACE_START_ACCEPTED) {
        (void)printf("ACK cmd=%s\r\n", (const char *)command);
#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
        (void)printf("界位启动\t阶段：请求已受理\t说明：等待资源交接，尚不代表测量已启动\r\n");
#endif
        return;
    }
    if (result == APP_INTERFACE_START_NOT_ADMITTED) { reason = "NOT_ADMITTED"; }
    else if (result == APP_INTERFACE_START_BUSY) { reason = "BUSY"; } else { /* No action. */ }
    (void)printf("ERR cmd=%s reason=%s\r\n", (const char *)command, reason);
#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
    (void)printf("界位启动\t阶段：请求被拒绝\t原因：%s\t绑定阶段：%lu\r\n",
        (result == APP_INTERFACE_START_NOT_ADMITTED) ? "安全功能尚未准入" :
        ((result == APP_INTERFACE_START_BUSY) ? "已有活动或交接尚未结束" : "初始化、配置、身份或资源尚未就绪"),
        (uint32_t)AppInterfaceBinding_GetStage());
#else
    (void)printf("界位启动\t阶段：请求被拒绝\t原因：%s\r\n",
        (result == APP_INTERFACE_START_NOT_ADMITTED) ? "安全功能尚未准入" :
        ((result == APP_INTERFACE_START_BUSY) ? "已有活动尚未结束" : "当前固件不具备完整界位启动条件"));
#endif
}

#if (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
/* ISR/线程只读当前普通准入，短临界区仅RAM，不打印、不访问设备或签发票。 */
static uint8_t SerialCommand_ReadOrdinaryReceiveAdmission(void)
{
    const uint32_t primask = __get_PRIMASK();
    uint8_t admitted;
    __disable_irq();
    admitted = (uint8_t)(SafetyOutputAccess_CheckOrdinaryAdmission() == SAFETY_OUTPUT_ACCESS_GRANTED &&
        App_IsInterfaceLevelActive() == 0U);
    __set_PRIMASK(primask);
    return admitted;
}

/* 只在线程关门的同一短临界区作废已收或未收完帧的普通准入，不清帧，不抢STOP/查询。 */
uint8_t SerialCommand_CloseOrdinaryReadyForHandoverLocked(void)
{
    if (__get_PRIMASK() == 0U || __get_IPSR() != 0U) { return 0U; }
    s_ordinary_receive_admitted = 0U;
    return 1U;
}

/* 纯分类旧控制帧；STOP、只读查询和带原nonce证明的恢复仍交原入口核验。 */
static uint8_t SerialCommand_IsClosedControlFrame(const uint8_t *command,
    SerialCommandParseResult parsed)
{
    if (s_ordinary_receive_admitted != 0U || command == NULL) { return 0U; }
    return (uint8_t)(parsed.kind == SERIAL_COMMAND_KIND_FORMAL ||
        parsed.kind == SERIAL_COMMAND_KIND_INTERFACE_LEVEL_START ||
        parsed.kind == SERIAL_COMMAND_KIND_POWER_TEST ||
        (parsed.kind == SERIAL_COMMAND_KIND_TEST && SerialCommand_IsReadOnlyTest(command) == 0U));
}

/* 线程回复旧控制帧的原BUSY语义；先复制帧再清ready，新帧到达不能覆盖该次回复。 */
static uint8_t SerialCommand_RejectClosedControlFrame(const uint8_t *command,
    SerialCommandParseResult parsed)
{
    if (SerialCommand_IsClosedControlFrame(command, parsed) == 0U) { return 0U; }
    new_command_ready = 0U;
    if (parsed.kind == SERIAL_COMMAND_KIND_INTERFACE_LEVEL_START) {
        SerialCommand_ReplyInterfaceStart(command, APP_INTERFACE_START_BUSY);
    } else { (void)printf("ERR cmd=%s reason=BUSY\r\n", (const char *)command); }
    return 1U;
}

/* 短临界区只分类；未实际受理的17不得打断旧流程，受理后的切换由原关门事实决定。 */
uint8_t SerialCommand_InterfaceReadyMaySwitchOrdinary(void)
{
    uint8_t command[SERIAL_COMMAND_RX_CAPACITY];
    if (new_command_ready == 0U) { return 0U; }
    if (s_serial_command_too_long_ready != 0U) { return 1U; }
    (void)memcpy(command, s_serial_command_rx.buffer, sizeof(command));
    command[sizeof(command) - 1U] = '\0';
    const SerialCommandParseResult parsed = SerialCommandParser_Parse(command);
    if (SerialCommand_IsClosedControlFrame(command, parsed) != 0U) { return 0U; }
    if (parsed.kind != SERIAL_COMMAND_KIND_INTERFACE_LEVEL_START) { return 1U; }
    return 0U;
}

/*
 * 函数用途：原普通等待在线程拒绝失效控制帧、预检17，并复用同一正式入口受理交接。
 * 调用场景：普通活动尚在途的既有切换检查；中断及屏蔽调度时不执行。
 * 关键约束：在途V4交互事务不重入；借读原活动只为快照，实际接受仍须持久意图和关新准入。
 */
void SerialCommand_PrecheckInterfaceReady(void)
{
    uint8_t command[SERIAL_COMMAND_RX_CAPACITY];
#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
    AppInterfaceStartResult reason;
    SafetyOutputActivityLease activity = {0};
    SensorUart6Owner uart_owner;
#endif
    if (__get_IPSR() != 0U || __get_PRIMASK() != 0U || __get_BASEPRI() != 0U || __get_FAULTMASK() != 0U ||
        s_interface_dispatching != 0U || new_command_ready == 0U || s_serial_command_too_long_ready != 0U) { return; }
    (void)memcpy(command, s_serial_command_rx.buffer, sizeof(command));
    command[sizeof(command) - 1U] = '\0';
    const SerialCommandParseResult parsed = SerialCommandParser_Parse(command);
    /* 旧普通控制帧先回复拒绝，不能等新活动结束后再执行，也不因该旧帧打断当前活动。 */
    if (SerialCommand_RejectClosedControlFrame(command, parsed) != 0U) { return; }
    if (parsed.kind != SERIAL_COMMAND_KIND_INTERFACE_LEVEL_START) { return; }
#if defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)
    /* 主程序只在普通活动归还后的主循环开始配对。活动中到达的请求立即报忙，避免打断旧测量。 */
    if (g_measurement.device_status.current_command == CMD_NONE && g_deviceParams.command == CMD_NONE) {
        return;
    }
    new_command_ready = 0U;
    SerialCommand_ReplyInterfaceStart(command, APP_INTERFACE_START_BUSY);
#else
    if (App_ReadInterfaceStartBlocker(&reason) == 0U) {
        /* 同一完整邮箱只预检一次；实际受理仍再次核验当前参数，不把标记当冻结身份。 */
        if (s_interface_ready_prechecked == 0U) {
            if (AppInterfaceBoardCoordinator_CheckMeasurementParameters() != APP_INTERFACE_OWNER_OK) {
                new_command_ready = 0U;
                SerialCommand_ReplyInterfaceStart(command, APP_INTERFACE_START_NOT_READY);
                return;
            }
            s_interface_ready_prechecked = 1U;
        }
        if (App_ReadCurrentOrdinaryActivity(&activity) == 0U ||
            activity.result != SAFETY_OUTPUT_ACCESS_GRANTED) { return; }
        uart_owner = SensorUart6Owner_Get();
        /* INTERACTIVE表示真实事务仍在途；只在无事务或已有主动流快照的边界采集，不能同owner嵌套通信。 */
        if (uart_owner != SENSOR_UART6_OWNER_NONE && uart_owner != SENSOR_UART6_OWNER_DM4_V4_ACTIVE) { return; }
        s_interface_dispatching = 1U;
        new_command_ready = 0U;
        SerialCommand_DispatchParsed(command, activity, parsed);
        s_interface_dispatching = 0U;
        return;
    }
    new_command_ready = 0U;
    SerialCommand_ReplyInterfaceStart(command, reason);
#endif
}

/*
 * 函数用途：在有界动作提交前只读观察完整STOP，避免等到本轮动作后才登记取消。
 * 调用场景：独立Debug测量线程；ready时原ISR不覆写邮箱，因此沿用同一严格解析器。
 * 关键约束：不消费、不打印、不调取消owner或硬件；实际命令处理与唯一ACK仍归原分发器。
 */
uint8_t SerialCommand_PeekInterfaceStop(void)
{
    uint8_t command[SERIAL_COMMAND_RX_CAPACITY];
    if (__get_IPSR() != 0U || __get_PRIMASK() != 0U || __get_BASEPRI() != 0U || __get_FAULTMASK() != 0U ||
        s_interface_dispatching != 0U || new_command_ready == 0U || s_serial_command_too_long_ready != 0U) {
        return 0U;
    }
    (void)memcpy(command, s_serial_command_rx.buffer, sizeof(command));
    command[sizeof(command) - 1U] = '\0';
    return (uint8_t)(SerialCommandParser_Parse(command).kind == SERIAL_COMMAND_KIND_STOP);
}

/*
 * 函数用途：安全活动调度动作之前优先消费完整STOP，复用原取消分发和唯一回复。
 * 调用场景：应用线程交接推进前、授票后准备START前以及Engine动作执行前。
 * 关键约束：只处理完整且合法的STOP，不从ISR或屏蔽调度域调用，不消费其它帧、不直接操作电机。
 */
uint8_t SerialCommand_TryProcessInterfaceStop(void)
{
    uint8_t command[SERIAL_COMMAND_RX_CAPACITY];
    SafetyOutputActivityLease no_ordinary_activity = {0};
    if (__get_IPSR() != 0U || __get_PRIMASK() != 0U || __get_BASEPRI() != 0U || __get_FAULTMASK() != 0U ||
        s_interface_dispatching != 0U || new_command_ready == 0U || s_serial_command_too_long_ready != 0U ||
        App_IsInterfaceLevelActive() == 0U) { return 0U; }
    (void)memcpy(command, s_serial_command_rx.buffer, sizeof(command));
    command[sizeof(command) - 1U] = '\0';
    const SerialCommandParseResult parsed = SerialCommandParser_Parse(command);
    if (parsed.kind != SERIAL_COMMAND_KIND_STOP) { return 0U; }
    s_interface_dispatching = 1U;
    new_command_ready = 0U;
    SerialCommand_DispatchParsed(command, no_ordinary_activity, parsed);
    s_interface_dispatching = 0U;
    return 1U;
}

/* ready期间ISR不覆写邮箱；这里只消费命令17/原恢复入口，拒绝原因仍由统一分发器处理。 */
uint8_t SerialCommand_TryProcessInterfaceReady(void)
{
    uint8_t command[SERIAL_COMMAND_RX_CAPACITY];
    SafetyOutputActivityLease no_ordinary_activity = {0};

    if ((s_interface_dispatching != 0U) || (new_command_ready == 0U) || (s_serial_command_too_long_ready != 0U)) {
        return 0U;
    }
    memcpy(command, s_serial_command_rx.buffer, sizeof(command));
    command[sizeof(command) - 1U] = '\0';
    const SerialCommandParseResult parsed = SerialCommandParser_Parse(command);
    if (parsed.kind != SERIAL_COMMAND_KIND_INTERFACE_LEVEL_START) {
#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
        if (SerialCommand_IsRecoveryText(command) == 0U) { return 0U; }
#else
        return 0U;
#endif
    }
    if (SerialCommand_RejectClosedControlFrame(command, parsed) != 0U) { return 1U; }
    new_command_ready = 0U;
    s_interface_dispatching = 1U;
    SerialCommand_DispatchParsed(command, no_ordinary_activity, parsed);
    s_interface_dispatching = 0U;
    return 1U;
}
#endif
/**
 * @brief 严格解析完整命令，并按查询、正式业务、测试和停止四类分发。
 *
 * @param command 以 NUL 结尾的完整串口命令字节串；函数先严格分类，再分发查询、正式业务、测试或停止命令。
 */
void SerialCommand_Process(const uint8_t *command, SafetyOutputActivityLease activity)
{
    SerialCommand_DispatchParsed(command, activity, SerialCommandParser_Parse(command));
}

/* 本地副本只解析一次；公开入口仍自行严格解析，实际受理和回复路径保持统一。 */
static void SerialCommand_DispatchParsed(const uint8_t *command,
    SafetyOutputActivityLease activity, SerialCommandParseResult parsed)
{
    CommandType formal_command;
#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
    if (SerialCommand_ProcessRecovery(command) == 1U) { return; }
    if ((parsed.kind == SERIAL_COMMAND_KIND_STOP) &&
        (AppInterfaceBoardCoordinator_CancelRecoveryIntent() == 1U)) {
        AppInterfaceEngineeringReadback runtime = {0};
        (void)AppInterfaceEngineering_Readback(&runtime);
        (void)printf("ACK cmd=STOP recovery=CANCEL_REQUESTED runtime_fault_locked=%u\r\n",
            (uint_fast32_t)(runtime.state == SAFETY_RUNTIME_STATE_FAULT_LOCKED)); return;
    }
#endif

    if (parsed.kind == SERIAL_COMMAND_KIND_INVALID) {
        (void)printf("ERR cmd=%s reason=INVALID_FORMAT\r\n",
               (command != NULL) ? (const char *)command : "<null>");
        (void)printf("串口命令拒绝\t原因：语法或参数格式不合法\t分类=%u\t返回位置=%s:%u\r\n", (uint_fast32_t)parsed.kind, __func__, (uint_fast32_t)__LINE__);
        return;
    }
    if (parsed.kind == SERIAL_COMMAND_KIND_UNSUPPORTED) {
        (void)printf("ERR cmd=%s reason=UNSUPPORTED\r\n", (const char *)command);
        (void)printf("串口命令拒绝\t原因：命令未实现或当前分发无映射\t分类=%u\t返回位置=%s:%u\r\n", (uint_fast32_t)parsed.kind, __func__, (uint_fast32_t)__LINE__);
        return;
    }

    /* 安全请求由独立入口拒绝或报告当前阻塞，不改普通pending或取消旧恢复，也不先行ACK。 */
    if (parsed.kind == SERIAL_COMMAND_KIND_INTERFACE_LEVEL_START) {
        const AppInterfaceStartResult result = App_RequestInterfaceLevelStart();
        SerialCommand_ReplyInterfaceStart(command, result);
        return;
    }

    if (((
            (parsed.kind == SERIAL_COMMAND_KIND_STOP)) ? ((
            (App_RequestInterfaceLevelCancel() != 0U)) ? 1 : 0) : 0)) {
        (void)printf("ACK cmd=%s\r\n", (const char *)command);
        return;
    }

    if ((App_IsInterfaceLevelActive() != 0U) &&
        ((parsed.kind == SERIAL_COMMAND_KIND_FORMAL) ||
         (parsed.kind == SERIAL_COMMAND_KIND_STOP))) {
        (void)printf("ERR cmd=%s reason=BUSY\r\n", (const char *)command);
        (void)printf("串口普通命令拒绝\t原因：安全界位活动仍在接管或收容，当前请求未登记\t返回位置=%s:%u\r\n", __func__, (uint_fast32_t)__LINE__);
        return;
    }

    if ((parsed.kind == SERIAL_COMMAND_KIND_TEST) ||
        (parsed.kind == SERIAL_COMMAND_KIND_POWER_TEST)) {
        const uint32_t primask = __get_PRIMASK();
        bool admitted;

        __disable_irq();
        admitted = (
            ((
                (SafetyOutputAccess_CheckOrdinaryActivity(activity) == SAFETY_OUTPUT_ACCESS_GRANTED)) ? ((
                (SafetyOutputAccess_CheckOrdinaryAdmission() == SAFETY_OUTPUT_ACCESS_GRANTED)) ? 1 : 0) : 0)) != 0;
        __set_PRIMASK(primask);
        if (!admitted) {
            (void)printf("ERR cmd=%s reason=BUSY\r\n", (const char *)command);
            (void)printf("串口命令未执行\t原因：普通活动凭据或准入未获准，测试未开始\t返回位置=%s:%u\r\n", __func__, (uint_fast32_t)__LINE__);
            return;
        }
    }

    if ((parsed.kind != SERIAL_COMMAND_KIND_FORMAL) &&
        (parsed.kind != SERIAL_COMMAND_KIND_STOP)) {
        (void)printf("ACK cmd=%s\r\n", (const char *)command);
    }
    switch (parsed.kind) {
    case SERIAL_COMMAND_KIND_FORMAL:
        formal_command = SerialCommand_MapFormalCommand(parsed.formal_command);
        if (formal_command == CMD_UNKNOWN) {
            (void)printf("ERR cmd=%s reason=UNSUPPORTED\r\n", (const char *)command);
            (void)printf("串口命令拒绝\t原因：命令未实现或当前分发无映射\t分类=%u\t返回位置=%s:%u\r\n", (uint_fast32_t)parsed.kind, __func__, (uint_fast32_t)__LINE__);
            break;
        }
        if (!DeviceCommand_Queue(formal_command)) {
            (void)printf("ERR cmd=%s reason=BUSY\r\n", (const char *)command);
            (void)printf("串口命令未执行\t原因：正式命令未登记成功，保留现有待执行命令\t返回位置=%s:%u\r\n", __func__, (uint_fast32_t)__LINE__);
            break;
        }
        (void)printf("ACK cmd=%s\r\n", (const char *)command);
        (void)printf("串口正式命令已登记\t命令号=%lu\t说明：等待主循环分发，不表示测量完成\r\n", (uint32_t)formal_command);
        FaultRecovery_Cancel("formal command");
        break;
    case SERIAL_COMMAND_KIND_TEST:
        if (SerialCommand_IsReadOnlyTest(command) == 0U) {
            FaultRecovery_Cancel("test command");
        }
        {
            const uint8_t debug_handled = ServiceDebug_ProcessSerialCommand(command);
            const uint32_t debug_error_code =
                (uint32_t)g_measurement.device_status.error_code;
            (void)printf("串口测试返回\t已识别=%u\t当前全局码=0x%08lX\t错误名=%s\t说明：识别不代表测试通过，具体结论见本次分项日志\t返回位置=%s:%u\r\n",
                (uint_fast32_t)debug_handled, debug_error_code,
                ErrorLog_GetCodeName(debug_error_code), __func__, (uint_fast32_t)__LINE__);
        }
        break;
    case SERIAL_COMMAND_KIND_STOP:
        if (!DeviceCommand_Queue(CMD_CANCEL_MEASUREMENT)) {
            (void)printf("ERR cmd=%s reason=BUSY\r\n", (const char *)command);
            (void)printf("串口命令未执行\t原因：停止命令未登记成功，不能将ACK等同于已停稳\t返回位置=%s:%u\r\n", __func__, (uint_fast32_t)__LINE__);
            break;
        }
        (void)printf("ACK cmd=%s\r\n", (const char *)command);
        (void)printf("串口停止请求已登记\t说明：由主循环执行取消，尚未确认电机停稳\r\n");
        FaultRecovery_Cancel("stop command");
        break;
    case SERIAL_COMMAND_KIND_HELP:
        SerialCommand_PrintHelp();
        break;
    case SERIAL_COMMAND_KIND_VERSION:
        SerialCommand_PrintVersion();
        break;
    case SERIAL_COMMAND_KIND_STATUS:
        SerialCommand_PrintStatus();
        break;
    case SERIAL_COMMAND_KIND_ERROR:
        SerialCommand_PrintError();
        break;
    case SERIAL_COMMAND_KIND_POWER_STATUS:
        SerialCommand_PrintPowerStatus();
        break;
    case SERIAL_COMMAND_KIND_ENCODER_STATUS:
        SerialCommand_PrintEncoderStatus();
        break;
    case SERIAL_COMMAND_KIND_POWER_TEST:
        FaultRecovery_Cancel("power test command");
        SerialCommand_RunPowerTest();
        break;
    default:
        (void)printf("ERR cmd=%s reason=UNSUPPORTED\r\n", (const char *)command);
        (void)printf("串口命令拒绝\t原因：命令未实现或当前分发无映射\t分类=%u\t返回位置=%s:%u\r\n", (uint_fast32_t)parsed.kind, __func__, (uint_fast32_t)__LINE__);
        break;
    }
}

/**
 * @brief 输出PendSV已完成的紧急持久化成功快照。
 *
 * @details 调用场景：App_MainLoop每轮后台服务入口。
 * @note 关键约束：仅线程态打印；完全掉电时字符可能来不及发送。
 */
void SerialCommand_ProcessDeferredReports(void)
{
    EncoderEmergencyPersistenceReport report;

    if (Encoder_TakeEmergencyPersistenceReport(&report)) {
        const char *report_name =
            (report.source == ENCODER_EMERGENCY_SOURCE_ADC) ?
                "POWER_SAVE 真实低压掉电保存" :
                "POWER_TEST_SAVE 软件测试保存";
        const char *result_name =
            (report.receipt_committed != 0U) ? "成功" : "失败";

        if ((report.source == ENCODER_EMERGENCY_SOURCE_ADC) &&
            (report.receipt_committed == 0U)) {
            PowerMonitor_ReportEmergencyPersistenceFailure();
        }
        (void)printf("%s：结果=%s，编码器A/B与回执=%s，累计编码=%ld，单圈角度=%u，存储代次=%lu，活动槽=%c\r\n",
               report_name,
               result_name,
               (report.receipt_committed != 0U) ? "已确认" : "未确认",
               (int32_t)report.encoder_count,
               (uint_fast32_t)report.angle,
               (uint32_t)report.generation,
               (char)report.active_slot);
    }

    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const uint8_t queries = s_serial_deferred_query_mask;
    s_serial_deferred_query_mask = 0U;
    __set_PRIMASK(primask);
    for (uint32_t loop_index = 0U; loop_index < (sizeof(s_serial_read_only_queries) / sizeof(s_serial_read_only_queries[0])); loop_index++) {
        if ((queries & (uint8_t)(1U << loop_index)) != 0U) {
            const SerialCommandParseResult parsed = {s_serial_read_only_queries[loop_index].kind, 0U};
            /* 查询复用原分发与回复，不借用任何硬件活动权限。 */
            const SafetyOutputActivityLease activity = {0};
            SerialCommand_DispatchParsed(s_serial_read_only_queries[loop_index].text, activity, parsed);
        }
    }
}

/**
 * @brief 在主循环统一报告超长帧，保持 USART1 中断无打印。
 */
void SerialCommand_ReportTooLong(void)
{
    (void)printf("ERR reason=CMD_TOO_LONG max=%u\r\n", (uint_fast32_t)(SERIAL_COMMAND_RX_CAPACITY - 1U));
    (void)printf("串口帧拒绝\t原因：命令超过接收容量，未进入业务分发\t最大字节=%u\t返回位置=%s:%u\r\n",
        (uint_fast32_t)(SERIAL_COMMAND_RX_CAPACITY - 1U), __func__, (uint_fast32_t)__LINE__);
}
