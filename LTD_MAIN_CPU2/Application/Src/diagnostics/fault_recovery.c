/*
 * fault_recovery.c
 *
 * 文件职责：维护可恢复命令上下文，按轮询结果通知主循环是否重试原命令。
 */

#include "fault_recovery.h"

#include <stdio.h>
#include "main.h"
#include "motor_ctrl.h"
#include "sensor_service.h"
#include "part_diagnostics.h"
#include "fault_manager.h"
#include "error_log.h"
#include "conditional_logic.h"

#define FAULT_RECOVERY_INTERVAL_MS 1000U /* 故障自动恢复参数：故障 恢复 间隔 毫秒。 */

typedef struct {
    uint8_t active;               /* 是否存在活动恢复事务；为 0 时主循环不进入恢复轮询。 */
    uint32_t recovery_id;         /* 单次恢复事务的非零递增编号，仅用于日志关联，不持久化。 */
    CommandType command;          /* 失败前正在执行的命令，恢复成功后由主循环重跑。 */
    uint32_t trigger_error_code;  /* 首次触发本轮恢复的错误码，恢复检查不得覆盖。 */
    uint32_t error_code;          /* 最近一次内部错误码，仅用于诊断和恢复前附加动作判断。 */
    DeviceState device_state;     /* 进入恢复时的设备状态，等待期反复恢复，避免空闲兜底清掉错误态。 */
    uint32_t zero_point_status;   /* 进入恢复时的零点状态，等待期保持给 CPU3/显示侧读取。 */
    uint32_t last_check_tick;     /* 上次恢复检查时刻，用于 1 秒节流，避免连续刷通信和日志。 */
    uint32_t command_retry_count; /* 已经由自动恢复触发的业务命令重跑次数。 */
    uint32_t check_failure_count; /* 连续恢复检查失败次数，仅用于诊断节流，不限制恢复轮询。 */
    uint8_t awaiting_retry_result; /* 已触发重跑后置 1，等待命令结果决定清理或继续恢复。 */
    uint8_t requires_running_confirmation; /* 本次派发的是长驻命令，必须由完整有效周期显式确认成功。 */
} FaultRecoveryContext;

/* 恢复成功提交前复制的日志字段；退出临界区后使用，避免打印读取到已清空上下文。 */
typedef struct {
    uint32_t recovery_id;
    uint32_t trigger_error_code;
    uint32_t check_error_code;
    CommandType command;
    uint32_t command_retry_count;
    uint32_t check_failure_count;
} FaultRecoverySuccessSnapshot;

/* 异步故障原子接管恢复事务时复制的日志字段。 */
typedef struct {
    uint32_t recovery_id;
    uint32_t trigger_error_code;
    uint32_t async_error_code;
    CommandType command;
    uint32_t command_retry_count;
    uint32_t check_failure_count;
} FaultRecoveryAsyncStopSnapshot;

/* 故障自动恢复状态机上下文，集中保存目标命令、故障快照、节拍和重试次数。 */
static FaultRecoveryContext s_fault_recovery = {
    .active = 0U,
    .recovery_id = 0U,
    .command = CMD_NONE,
    .trigger_error_code = (uint32_t)NO_ERROR,
    .error_code = (uint32_t)NO_ERROR,
    .device_state = STATE_ERROR,
    .zero_point_status = 0U,
    .last_check_tick = 0U,
    .command_retry_count = 0U,
    .check_failure_count = 0U,
    .awaiting_retry_result = 0U,
    .requires_running_confirmation = 0U,
};
/**
 * @brief 判断错误码是否需要在自动恢复检查前重新初始化电机驱动。
 *
 * 自动恢复是否继续只按原始命令判断；这里仅决定恢复检查前是否需要重建 TMC5130 配置。
 * @param error_code 当前恢复上下文中的错误码。
 * @return 1 表示需要先执行 MotorCtrl_Init()；0 表示直接做部件参数检查。
 */
static uint8_t FaultRecovery_IsMotorDriverError(uint32_t error_code)
{
    uint8_t qac_switch_result;

    switch (error_code) {
    /* 这些错误都可能通过重新下发 TMC5130 配置恢复，所以恢复检查前先 MotorCtrl_Init()。 */
    /* 与无符号控制值保持原有数值匹配。 */ case (uint32_t)MOTOR_TMC_COMM_ERROR:
    case (uint32_t)MOTOR_TMC_CONFIG_LOST:
    case (uint32_t)MOTOR_CHARGE_PUMP_UNDER_VOLTAGE:
    case (uint32_t)MOTOR_DISABLED:
    case (uint32_t)MOTOR_DRIVER_NOT_INITIALIZED:
    case (uint32_t)MOTOR_RUN_TIMEOUT:
    case (uint32_t)MOTOR_STOP_WAIT_TIMEOUT:
    case (uint32_t)MOTOR_ARRIVAL_WAIT_TIMEOUT:
        qac_switch_result = 1U;
        break;
    default:
        qac_switch_result = 0U;
        break;
    }
    return qac_switch_result;
}

/**
 * @brief 判断错误码是否属于确定性配置/边界错误。
 *
 * 这类错误不会通过重新初始化或重读部件参数恢复，自动重跑只会重复失败。
 * @param error_code 当前错误码。
 * @return 1 表示不进入自动恢复；0 表示继续按命令白名单判断。
 */
static uint8_t FaultRecovery_IsNonRecoverableError(uint32_t error_code)
{
    uint8_t qac_switch_result;

    switch (error_code) {
    /* 驱动保护、相线和堵转故障需要先排查硬件或机构，禁止自动重跑测量。 */
    case (uint32_t)MOTOR_UNKNOWN_FEEDBACK:
    case (uint32_t)MOTOR_OVERTEMPERATURE:
    case (uint32_t)MOTOR_STALL_ERROR:
    case (uint32_t)MOTOR_PHASE_SHORT_ERROR:
    case (uint32_t)MOTOR_PHASE_OPEN_ERROR:
    case (uint32_t)MOTOR_DRIVER_OVERTEMP_WARNING:
    case (uint32_t)ENCODER_POWERON_CHANGE:
    case (uint32_t)ENCODER_LINEARITY_WARNING:
    case (uint32_t)ENCODER_POSITION_JUMP:
    case (uint32_t)ENCODER_CIRCUMFERENCE_CALIBRATION_ERROR:
    case (uint32_t)SENSOR_IDENTITY_MISMATCH:
    case (uint32_t)SENSOR_PROTOCOL_VERSION_INCOMPATIBLE:
    case (uint32_t)SENSOR_CAPABILITY_UNSUPPORTED:
    case (uint32_t)SENSOR_COMMAND_UNSUPPORTED:
    case (uint32_t)SENSOR_ARGUMENT_REJECTED:
    case (uint32_t)SENSOR_MODE_MISMATCH:
    case (uint32_t)SENSOR_MODE_NOT_ALLOWED:
    case (uint32_t)PARAM_RANGE_ERROR:
    case (uint32_t)PARAM_CONFIG_MISSING:
    case (uint32_t)PARAM_COMBINATION_CONFLICT:
    case (uint32_t)PARAM_FEATURE_UNSUPPORTED:
    case (uint32_t)PARAM_STORAGE_SIZE_MISMATCH:
    case (uint32_t)PARAM_STORAGE_VERSION_MISMATCH:
    case (uint32_t)PARAM_STORAGE_WRITE_VERIFY_FAILED:
    /*
     * 23类电源故障拥有独立恢复状态机和新正式流程解锁边界，
     * 通用故障恢复器不得并行清码或重复启动硬件。
     */
    case (uint32_t)POWER_SUPPLY_24V_UNDERVOLTAGE:
    case (uint32_t)POWER_MONITOR_ADC_OVERRUN:
    case (uint32_t)POWER_MONITOR_DMA_STOPPED:
    case (uint32_t)POWER_MONITOR_INIT_FAILED:
    case (uint32_t)POWER_MONITOR_RECOVERY_FAILED:
    case (uint32_t)POWER_LOSS_POSITION_SAVE_FAILED:
    case (uint32_t)MEASUREMENT_TANK_HEIGHT_NOT_CONFIGURED:
    case (uint32_t)MEASUREMENT_WATER_CALIBRATION_NOT_CONFIGURED:
    case (uint32_t)MEASUREMENT_TANK_HEIGHT_RESULT_INVALID:
    case (uint32_t)MEASUREMENT_WATER_CALC_OUT_OF_RANGE:
    case (uint32_t)MEASUREMENT_DENSITY_PLAN_INVALID:
    case (uint32_t)SYSTEM_BUFFER_CAPACITY_ERROR:
    case (uint32_t)SYSTEM_CALL_CONDITION_ERROR:
    case (uint32_t)SYSTEM_CALCULATION_ERROR:
        qac_switch_result = 1U;
        break;
    default:
        qac_switch_result = 0U;
        break;
    }
    return qac_switch_result;
}

/**
 * @brief 获取故障自动恢复允许的业务重跑次数。
 *
 * 参数为0时关闭自动恢复；1~10为允许重跑次数，非法值按默认3次处理。
 * @return 允许的自动重跑次数。
 */
static uint32_t FaultRecovery_GetRetryLimit(void)
{
    uint32_t retry_limit = g_deviceParams.fault_auto_recovery_retry_limit;

    /* 持久化重试次数超过固件上限时回退到安全默认值，避免损坏参数导致恢复循环失控。 */
    if (retry_limit > FAULT_AUTO_RECOVERY_RETRY_MAX) {
        retry_limit = FAULT_AUTO_RECOVERY_RETRY_DEFAULT;
    }

    return retry_limit;
}

/**
 * @brief 判断命令失败后是否允许进入自动恢复流程。
 *
 * 当前策略先排除确定性配置/边界错误，再按命令白名单恢复，避免无效命令自动重跑。
 * @param command 失败的测量命令。
 * @return 1 表示允许自动恢复；0 表示交给普通错误态处理。
 */
static uint8_t FaultRecovery_IsRecoverableCommand(CommandType command)
{
    uint8_t qac_switch_result;

    switch (command) {
    /* 白名单只描述“这个命令是否允许自动重跑”，不描述错误类型。 */
    case CMD_BACK_ZERO:
    case CMD_FIND_OIL:
    case CMD_FIND_WATER:
    case CMD_FIND_BOTTOM:
    case CMD_MEASURE_SINGLE:
    case CMD_MONITOR_SINGLE:
    case CMD_SYNTHETIC:
    case CMD_FOLLOW_WATER:
    case CMD_RUN_TO_POSITION:
    case CMD_MEASURE_DISTRIBUTED:
    case CMD_GB_MEASURE_DISTRIBUTED:
    case CMD_MEASURE_DENSITY_METER:
    case CMD_MEASURE_DENSITY_RANGE:
    case CMD_SI_PROFILE:
    case CMD_WARTSILA_DENSITY_RANGE:
    case CMD_CALIBRATE_ZERO:
    case CMD_CALIBRATE_OIL:
    case CMD_CORRECT_OIL:
    case CMD_CALIBRATE_WATER:
    case CMD_CALIBRATE_TANKHEIGHT:
        qac_switch_result = 1U;
        break;
    default:
        qac_switch_result = 0U;
        break;
    }
    return qac_switch_result;
}

/**
 * @brief 判断自动重跑命令是否只能由长驻流程的完整有效周期确认成功。
 *
 * 这些命令正常情况下不会以 NO_ERROR 返回；通用命令收尾只能处理错误或中断，
 * 不能把首个采样/动作周期之前的提前退出误判为恢复成功。
 * @param command 已经通过主循环最终仲裁、即将重跑的业务命令。
 * @return 1 表示必须调用 FaultRecovery_ConfirmCommandRunning()；0 表示允许由命令返回值确认。
 */
static uint8_t FaultRecovery_CommandRequiresRunningConfirmation(CommandType command)
{
    uint8_t qac_switch_result;

    switch (command) {
    case CMD_FIND_OIL:
    case CMD_MONITOR_SINGLE:
    case CMD_FOLLOW_WATER:
    case CMD_CALIBRATE_OIL:
    case CMD_CORRECT_OIL:
        qac_switch_result = 1U;
        break;
    default:
        qac_switch_result = 0U;
        break;
    }
    return qac_switch_result;
}

/**
 * @brief 清空自动恢复上下文。
 *
 * 清空后主循环不再维持旧错误状态，也不会继续周期性检查恢复条件。
 */
static void FaultRecovery_ClearContext(void)
{
    s_fault_recovery.active = 0U;                  /* 清除活动事务标志，主循环不再进入本轮恢复。 */
    s_fault_recovery.recovery_id = 0U;             /* 清除上下文编号；独立分配器继续保持单调递增。 */
    s_fault_recovery.command = CMD_NONE;           /* 清除待重跑命令，避免下次误恢复旧命令。 */
    s_fault_recovery.trigger_error_code = (uint32_t)NO_ERROR; /* 清除首次触发错误码。 */
    s_fault_recovery.error_code = (uint32_t)NO_ERROR;        /* 清除恢复上下文错误码；全局错误状态由调用方决定。 */
    s_fault_recovery.device_state = STATE_ERROR;   /* 保持默认错误态，下一次启动恢复会重新覆盖。 */
    s_fault_recovery.zero_point_status = 0U;       /* 清除恢复期保持给显示侧的零点状态。 */
    s_fault_recovery.last_check_tick = 0U;         /* 清除节流时间，下一次启动时重新计时。 */
    s_fault_recovery.command_retry_count = 0U;     /* 清除自动重跑计数，新命令重新计算。 */
    s_fault_recovery.check_failure_count = 0U;     /* 清除连续检查失败计数。 */
    s_fault_recovery.awaiting_retry_result = 0U;   /* 清除等待重跑结果标志。 */
    s_fault_recovery.requires_running_confirmation = 0U; /* 清除本次派发的显式确认要求。 */
}

/*
 * 函数用途：为新自动恢复事务分配非零递增编号。
 * 调用场景：FaultRecovery_Start 创建全新事务、而不是续接同命令事务时。
 * 关键约束：编号仅用于本次上电周期的日志关联，不写入持久化存储；32位溢出后跳过保留值0。
 * 返回值：当前新事务使用的非零编号。
 */
static uint32_t FaultRecovery_AllocateId(void)
{
    static uint32_t s_fault_recovery_next_id = 0U; /* 下一个事务编号分配基线；溢出时跳过保留值 0。 */

    s_fault_recovery_next_id++;
    if (s_fault_recovery_next_id == 0U) {
        s_fault_recovery_next_id++;
    }
    return s_fault_recovery_next_id;
}

/*
 * 函数用途：在线程态发现异步故障后终止当前通用自动恢复事务。
 * 调用场景：恢复轮询、命令结果处理或长运行命令成功确认之前。
 * 关键约束：本函数会写 ErrorLog，只能在线程态调用；异步故障接管公开错误，清除旧恢复上下文但不清对应来源槽位。
 * 返回值：1表示异步故障已抢占，本轮不得继续检查或执行旧命令；0表示没有可处理的异步故障。
 */
static uint8_t FaultRecovery_StopForAsyncError(void)
{
    FaultRecoveryAsyncStopSnapshot snapshot;
    uint32_t primask;
    uint32_t async_error_code;
    uint8_t stopped = 0U;
    char detail[192];

    /*
     * 异步码选择、公开快照发布和旧上下文清理必须原子完成。
     * 否则更高优先级来源可能在读取后到达，又被旧异步码覆盖。
     */
    primask = __get_PRIMASK();
    __disable_irq();
    async_error_code = FaultManager_GetLatchedAsyncError();
    if ((s_fault_recovery.active != 0U) &&
        (async_error_code != (uint32_t)NO_ERROR) &&
        (async_error_code != (uint32_t)STATE_SWITCH)) {
        snapshot.recovery_id = s_fault_recovery.recovery_id;
        snapshot.trigger_error_code = s_fault_recovery.trigger_error_code;
        snapshot.async_error_code = async_error_code;
        snapshot.command = s_fault_recovery.command;
        snapshot.command_retry_count = s_fault_recovery.command_retry_count;
        snapshot.check_failure_count = s_fault_recovery.check_failure_count;
        g_measurement.device_status.device_state = STATE_ERROR;
        g_measurement.device_status.error_code = async_error_code;
        g_measurement.device_status.zero_point_status = 1U;
        g_measurement.device_status.current_command = CMD_NONE;
        FaultRecovery_ClearContext();
        __DMB();
        stopped = 1U;
    }
    __set_PRIMASK(primask);

    if (stopped == 0U) {
        return 0U;
    }

    (void)snprintf(detail,
                   sizeof(detail),
                   "recovery_id=%lu trigger=0x%08lX async=0x%08lX command=%lu business_retry=%lu check_failure=%lu",
                   (uint32_t)snapshot.recovery_id,
                   (uint32_t)snapshot.trigger_error_code,
                   (uint32_t)snapshot.async_error_code,
                   (uint32_t)snapshot.command,
                   (uint32_t)snapshot.command_retry_count,
                   (uint32_t)snapshot.check_failure_count);
    /* 错误日志：记录异步故障抢占恢复、首次故障码、异步故障码、命令及累计次数。 */
    ErrorLog_WarnDetail(ERROR_LOG_MODULE_SYSTEM,
                        ERROR_LOG_OP_AUTO_RECOVER,
                        ErrorLog_GetReasonByCode(snapshot.async_error_code),
                        ERROR_LOG_ACTION_STOP_MEASURE,
                        detail);
    return 1U;
}

/*
 * 函数用途：在没有异步来源接管时，以指定业务错误结束当前恢复事务。
 * 调用场景：业务重跑达到上限或返回不可恢复错误时。
 * 关键约束：异步槽位复核、公开错误发布和上下文清理在同一短临界区完成；失败后由异步抢占路径在线程态记录日志。
 * 返回值：1表示指定业务错误已经提交；0表示异步故障或上下文变化已阻止提交。
 */
static uint8_t FaultRecovery_TryFinishWithError(uint32_t error_code)
{
    uint32_t primask;
    uint32_t async_error_code;
    uint8_t committed = 0U;

    primask = __get_PRIMASK();
    __disable_irq();
    async_error_code = FaultManager_GetLatchedAsyncError();
    if ((s_fault_recovery.active != 0U) &&
        (async_error_code == (uint32_t)NO_ERROR)) {
        g_measurement.device_status.device_state = STATE_ERROR;
        g_measurement.device_status.error_code = error_code;
        g_measurement.device_status.zero_point_status = 1U;
        g_measurement.device_status.current_command = CMD_NONE;
        FaultRecovery_ClearContext();
        __DMB();
        committed = 1U;
    }
    __set_PRIMASK(primask);

    if (committed == 0U) {
        (void)FaultRecovery_StopForAsyncError();
    }
    return committed;
}

/*
 * 函数用途：原子确认一次自动重跑已经满足完整恢复成功条件。
 * 调用场景：短命令返回成功或长运行命令完成首个完整有效周期后。
 * 关键约束：在同一临界区复核恢复上下文、异步槽位和公开错误；成功时先复制日志字段再清上下文，所有打印均在退出临界区后执行。原始帧只参与派发前仲裁，不能让已经完成的命令结果永久悬挂。
 * 返回值：1表示恢复成功已经提交；0表示仍有故障、命令切换或上下文已变化，调用方不得打印恢复成功。
 */
static uint8_t FaultRecovery_TryCommitSuccess(
    CommandType command,
    uint8_t running_confirmation,
    FaultRecoverySuccessSnapshot *snapshot)
{
    uint32_t primask;
    uint32_t async_error_code;
    uint8_t committed = 0U;

    if (snapshot == NULL) {
        return 0U;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    async_error_code = FaultManager_GetLatchedAsyncError();
    if (((((
            ((
                (s_fault_recovery.active != 0U)) ? ((((
                ((
                    (s_fault_recovery.awaiting_retry_result != 0U)) ? ((
                    (s_fault_recovery.command == command)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? ((((
            ((
                ((s_fault_recovery.requires_running_confirmation == 0U) ||
                 (running_confirmation != 0U))) ? ((((
                ((
                    (async_error_code == (uint32_t)NO_ERROR)) ? ((
                    (g_measurement.device_status.error_code == (uint32_t)NO_ERROR)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) {
        snapshot->recovery_id = s_fault_recovery.recovery_id;
        snapshot->trigger_error_code = s_fault_recovery.trigger_error_code;
        snapshot->check_error_code = s_fault_recovery.error_code;
        snapshot->command = s_fault_recovery.command;
        snapshot->command_retry_count = s_fault_recovery.command_retry_count;
        snapshot->check_failure_count = s_fault_recovery.check_failure_count;
        FaultRecovery_ClearContext();
        __DMB();
        committed = 1U;
    }
    __set_PRIMASK(primask);
    return committed;
}

/*
 * 函数用途：撤销尚未完成首个有效周期的长驻命令重跑，并恢复本轮首因现场。
 * 调用场景：长驻命令因原始帧或正式命令切换提前返回，通用命令收尾看到 NO_ERROR 时。
 * 关键约束：撤销 current_command、awaiting 和本次重跑计数、恢复首因必须与异步槽位复核原子完成；异步故障到达时由统一抢占路径处理。
 * 返回值：1表示本次未完成派发已撤销且恢复事务继续保留；0表示上下文、公开错误或异步状态已经变化。
 */
static uint8_t FaultRecovery_DeferIncompleteRunningCommand(CommandType command)
{
    uint32_t primask;
    uint32_t async_error_code;
    uint8_t deferred = 0U;

    primask = __get_PRIMASK();
    __disable_irq();
    async_error_code = FaultManager_GetLatchedAsyncError();
    if (((((
            ((
                (s_fault_recovery.active != 0U)) ? ((((
                ((
                    (s_fault_recovery.awaiting_retry_result != 0U)) ? ((
                    (s_fault_recovery.command == command)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? ((((
            ((
                (s_fault_recovery.requires_running_confirmation != 0U)) ? ((((
                ((
                    (async_error_code == (uint32_t)NO_ERROR)) ? ((
                    (g_measurement.device_status.error_code == (uint32_t)NO_ERROR)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) {
        g_measurement.device_status.current_command = CMD_NONE;
        s_fault_recovery.awaiting_retry_result = 0U;
        s_fault_recovery.requires_running_confirmation = 0U;
        if (s_fault_recovery.command_retry_count > 0U) {
            s_fault_recovery.command_retry_count--;
        }
        g_measurement.device_status.device_state = s_fault_recovery.device_state;
        g_measurement.device_status.error_code = s_fault_recovery.trigger_error_code;
        g_measurement.device_status.zero_point_status = s_fault_recovery.zero_point_status;
        __DMB();
        deferred = 1U;
    }
    __set_PRIMASK(primask);
    return deferred;
}

/**
 * @brief 查询自动故障恢复是否正在占用设备恢复流程。
 *
 * @details 调用场景：CPU2持久参数最终写门禁判断错误态是否真正空闲。
 * @note 关键约束：只读返回恢复上下文，不清故障、不取消恢复、不触发重试。
 *
 * @return true 表示自动故障恢复状态机已激活，正在占用恢复流程；false 表示当前没有自动恢复事务。
 */
bool FaultRecovery_IsActive(void)
{
    return s_fault_recovery.active != 0U;
}

/**
 * @brief 确认自动重跑的长运行命令已完成首个完整有效控制周期。
 *
 * @details 调用场景：液位/水位跟随、频率/密度闭环及固定点监测完成采样、发布、动作、保护检查和可中止等待后调用。
 * @note 关键约束：只接受活动、等待结果且命令匹配的事务；异步槽位或公开错误存在时不得记录恢复成功。原始帧只参与派发前仲裁，不阻塞已完成结果结算。
 * @param command 当前正在运行的长驻业务命令。
 */
void FaultRecovery_ConfirmCommandRunning(CommandType command)
{
    uint32_t retry_limit = FaultRecovery_GetRetryLimit();
    FaultRecoverySuccessSnapshot success;
    char detail[192];

    if (FaultRecovery_StopForAsyncError() != 0U) {
        return;
    }
    if (FaultRecovery_TryCommitSuccess(command, 1U, &success) == 0U) {
        /* 提交窗口内新出现异步故障时，退出临界区后再记录抢占日志并清理旧事务。 */
        (void)FaultRecovery_StopForAsyncError();
        return;
    }

    (void)snprintf(detail,
                   sizeof(detail),
                   "recovery_id=%lu trigger=0x%08lX check=0x%08lX command=%lu business_retry=%lu check_failure=%lu",
                   (uint32_t)success.recovery_id,
                   (uint32_t)success.trigger_error_code,
                   (uint32_t)success.check_error_code,
                   (uint32_t)success.command,
                   (uint32_t)success.command_retry_count,
                   (uint32_t)success.check_failure_count);
    /* 恢复日志：记录长运行命令完成首个有效周期及本次恢复的检查、命令和计数。 */
    ErrorLog_RecoverDetail(ERROR_LOG_MODULE_SYSTEM,
                           ERROR_LOG_OP_AUTO_RECOVER,
                           ERROR_LOG_REASON_RECOVER_OK,
                           success.command_retry_count,
                           retry_limit,
                           detail);
}

/*
 * 函数用途：在主循环最终仲裁临界区内提交一次恢复业务重试。
 * 调用场景：DeviceCommand_PrepareRecoveryExecutionLocked返回恢复候选后、恢复中断屏蔽前。
 * 关键约束：调用方必须已关闭中断；这里只允许短RAM读写，禁止日志、打印、HAL和电机动作；本函数是重试是否已派发的线性化点。
 * 返回值：true表示current_command、重试计数和等待结果已同时提交；false表示原始帧、正式命令、异步故障或上下文变化使候选失效。
 */
bool FaultRecovery_CommitRetryDispatchLocked(CommandType command)
{
    if (((((
            ((
                (__get_PRIMASK() == 0U)) ? 1 : ((((
                ((
                    (s_fault_recovery.active == 0U)) ? 1 : ((
                    (s_fault_recovery.awaiting_retry_result != 0U)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : ((((
            ((((
                (((s_fault_recovery.command != command)) ? 1 : (((new_command_ready != 0U)) ? 1 : 0))) != 0)) ? 1 : ((((
                ((
                    (g_deviceParams.command != CMD_NONE)) ? 1 : ((
                    (FaultManager_GetLatchedAsyncError() != (uint32_t)NO_ERROR)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : 0))) {
        /* 恢复候选尚未提交，失败时不得对外留下“旧命令正在执行”的状态。 */
        g_measurement.device_status.current_command = CMD_NONE;
        return false;
    }

    g_measurement.device_status.current_command = command;
    s_fault_recovery.command_retry_count++;
    s_fault_recovery.requires_running_confirmation =
        FaultRecovery_CommandRequiresRunningConfirmation(command);
    s_fault_recovery.awaiting_retry_result = 1U;
    __DMB();
    return true;
}

/*
 * 函数用途：只读检查是否存在已经解析并入队的正式控制命令。
 * 调用场景：阻塞式电机初始化或部件检查返回后，恢复轮询判断是否应让位给新命令。
 * 关键约束：不消费命令，也不覆盖 new_command_ready 原始帧；原始帧必须先由串口命令解析器分类。
 */
static uint8_t FaultRecovery_HasQueuedControlCommand(void)
{
    uint32_t primask;
    uint8_t has_command;

    primask = __get_PRIMASK();
    __disable_irq();
    has_command = (g_deviceParams.command != CMD_NONE) ? 1U : 0U;
    __set_PRIMASK(primask);
    return has_command;
}

/**
 * @brief 自动恢复等待期间恢复原错误状态。
 *
 * 空闲错误兜底会根据全局状态做处理；恢复等待期必须保持原错误态，避免恢复上下文被提前清掉。
 * @return 1表示旧错误状态已原子恢复；0表示上下文失效或异步来源已接管，调用方不得继续恢复检查。
 */
static uint8_t FaultRecovery_RestoreErrorStatus(void)
{
    uint32_t primask;
    uint32_t async_error_code;
    uint8_t restored = 0U;

    /*
     * 复核异步槽位与发布旧状态必须原子完成；异步来源一旦存在，
     * 绝不能再把公开错误覆盖回本恢复事务的 trigger。
     */
    primask = __get_PRIMASK();
    __disable_irq();
    async_error_code = FaultManager_GetLatchedAsyncError();
    if ((s_fault_recovery.active != 0U) &&
        (async_error_code == (uint32_t)NO_ERROR)) {
        g_measurement.device_status.device_state = s_fault_recovery.device_state;         /* 等待恢复时继续对外呈现原错误态。 */
        g_measurement.device_status.error_code = s_fault_recovery.trigger_error_code;     /* 对外始终保持首次触发故障码，恢复检查错误仅作内部诊断。 */
        g_measurement.device_status.zero_point_status = s_fault_recovery.zero_point_status; /* 保持零点错误标志，不让空闲逻辑提前清理。 */
        g_measurement.device_status.current_command = CMD_NONE;                           /* 恢复等待期没有业务命令正在执行。 */
        __DMB();
        restored = 1U;
    }
    __set_PRIMASK(primask);

    return restored;
}

/**
 * @brief 记录本轮自动恢复检查失败后的真实错误状态。
 *
 * 恢复是否继续仍按原始命令判断；这里只更新恢复上下文中的最近检查错误，
 * 对外公开错误码继续保持首次触发故障，避免检查失败覆盖现场首因。
 * @param error_code 本轮恢复检查返回的错误码。
 * @return 1表示检查失败状态已提交；0表示无有效失败、上下文失效或异步故障已接管。
 */
static uint8_t FaultRecovery_RecordFailure(uint32_t error_code)
{
    uint32_t primask;
    uint32_t async_error_code;
    uint8_t recorded = 0U;

    /* 恢复检查返回正常或命令切换时不记录失败，命令切换由取消路径单独处理。 */
    if ((error_code == (uint32_t)NO_ERROR) || (error_code == (uint32_t)STATE_SWITCH)) {
        return 0U;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    async_error_code = FaultManager_GetLatchedAsyncError();
    if ((s_fault_recovery.active != 0U) &&
        (async_error_code == (uint32_t)NO_ERROR)) {
        g_measurement.device_status.device_state = STATE_ERROR; /* 恢复失败后仍处于错误态。 */
        g_measurement.device_status.error_code = s_fault_recovery.trigger_error_code; /* 恢复检查不得覆盖对外主故障码。 */
        g_measurement.device_status.zero_point_status = 1U;    /* 维持错误零点状态，阻止业务继续认为设备正常。 */
        g_measurement.device_status.current_command = CMD_NONE; /* 恢复检查不是测量命令，不能占用 current_command。 */
        s_fault_recovery.error_code = error_code;        /* 后续恢复检查按最新错误决定是否先初始化电机。 */
        s_fault_recovery.device_state = STATE_ERROR;     /* 上下文也同步为错误态，等待期可反复恢复。 */
        s_fault_recovery.zero_point_status = 1U;         /* 上下文同步零点错误状态，避免下一轮被覆盖。 */
        __DMB();
        recorded = 1U;
    }
    __set_PRIMASK(primask);

    if (recorded == 0U) {
        (void)FaultRecovery_StopForAsyncError();
    }
    return recorded;
}

/**
 * @brief 自动恢复重跑测量次数达到上限后停止继续重跑。
 *
 * 读取部件参数可以持续用于恢复确认，但真正业务测量不能无限次重入；
 * 达到上限后停止恢复事务；最后一次业务错误只写入日志详情，
 * 对外公开错误码仍保持首次触发故障，交给空闲错误兜底和显示侧处理。
 * @param error_code 最后一次业务测量失败的错误码。
 */
static void FaultRecovery_StopAfterMaxRetry(uint32_t error_code)
{
    uint32_t local_error_code = error_code;
    char detail[192];
    /* 防御异常调用：没有真实业务错误时，日志详情回退到最近一次内部错误。 */
    if ((local_error_code == (uint32_t)NO_ERROR) || (local_error_code == (uint32_t)STATE_SWITCH)) {
        local_error_code = s_fault_recovery.error_code;
    }

    (void)snprintf(detail,
                   sizeof(detail),
                   "recovery_id=%lu trigger=0x%08lX business=0x%08lX command=%lu business_retry=%lu check_failure=%lu",
                   (uint32_t)s_fault_recovery.recovery_id,
                   (uint32_t)s_fault_recovery.trigger_error_code,
                   (uint32_t)local_error_code,
                   (uint32_t)s_fault_recovery.command,
                   (uint32_t)s_fault_recovery.command_retry_count,
                   (uint32_t)s_fault_recovery.check_failure_count);
    /* 达到上限与异步来源竞争时，只有同一临界区仲裁胜出的故障可以结束事务。 */
    if (FaultRecovery_TryFinishWithError(
            s_fault_recovery.trigger_error_code) == 0U) {
        return;
    }
    /* 错误日志：记录业务重试达到上限、首次故障码、末次业务错误和累计次数。 */
    ErrorLog_WarnDetail(ERROR_LOG_MODULE_SYSTEM,
                        ERROR_LOG_OP_AUTO_RECOVER,
                        ERROR_LOG_REASON_AUTO_RECOVER_FAIL,
                        ERROR_LOG_ACTION_STOP_MEASURE,
                        detail);
}

/*
 * 函数用途：记录一次恢复检查失败并继续等待故障恢复。
 * 调用场景：电机初始化或PartDiagnostics_CheckAll返回真实错误后。
 * 关键约束：检查失败计数只用于诊断节流；部件检查持续执行，且不得覆盖首次触发故障码。
 */
static void FaultRecovery_HandleCheckFailure(uint32_t error_code)
{
    char detail[192];

    if (error_code != s_fault_recovery.error_code) {
        s_fault_recovery.check_failure_count = 0U;
    }
    if (s_fault_recovery.check_failure_count < 0xFFFFFFFFUL) {
        s_fault_recovery.check_failure_count++;
    }
    (void)snprintf(detail,
                   sizeof(detail),
                   "recovery_id=%lu trigger=0x%08lX check=0x%08lX command=%lu business_retry=%lu check_failure=%lu action=component_check_continue",
                   (uint32_t)s_fault_recovery.recovery_id,
                   (uint32_t)s_fault_recovery.trigger_error_code,
                   (uint32_t)error_code,
                   (uint32_t)s_fault_recovery.command,
                   (uint32_t)s_fault_recovery.command_retry_count,
                   (uint32_t)s_fault_recovery.check_failure_count);
    /* 先原子保留首次故障并更新内部错误；异步来源已接管时不再打印旧恢复重试。 */
    if (FaultRecovery_RecordFailure(error_code) == 0U) {
        return;
    }
    /* 重试日志：记录本轮部件检查失败、首次故障码、检查错误码和持续检查次数。 */
    ErrorLog_RetryDetail(ERROR_LOG_MODULE_SYSTEM,
                         ERROR_LOG_OP_AUTO_RECOVER,
                         ERROR_LOG_REASON_AUTO_RECOVER_FAIL,
                         s_fault_recovery.check_failure_count,
                         ERROR_LOG_RETRY_UNLIMITED,
                         error_code,
                         detail);
}

/**
 * @brief 测量命令失败后启动自动恢复等待。
 *
 * 这里只保存失败命令和错误上下文，不立即执行恢复动作，避免在命令收尾过程中嵌套重跑业务。
 * @param command 失败的测量命令。
 * @param error_code 命令失败后的全局错误码。
 */
static void FaultRecovery_Start(CommandType command, uint32_t error_code)
{
    uint32_t retry_count = 0U;
    uint32_t trigger_error_code = error_code;
    uint32_t recovery_id = 0U;
    char detail[192];

    /* 正常结束和命令切换都不是可恢复故障，不创建恢复事务。 */
    if ((error_code == (uint32_t)NO_ERROR) || (error_code == (uint32_t)STATE_SWITCH)) {
        return;
    }
    /* 确定性硬件、配置和边界错误必须人工处理，自动重跑没有意义。 */
    if (FaultRecovery_IsNonRecoverableError(error_code) != 0U) {
        /* 本文件提示输出仅供观察，不参与动作或故障判断。 */ (void)printf("自动恢复\t本次不重跑\t原因：当前故障需要人工处理\t命令=%lu\t原故障=0x%08lX\r\n",
            (uint32_t)command, (uint32_t)error_code);
        return;
    }
    /* 参数为 0 明确表示关闭自动恢复，不能偷偷套用默认次数。 */
    if (FaultRecovery_GetRetryLimit() == 0U) {
        (void)printf("自动恢复\t本次不重跑\t原因：配置已关闭自动恢复\t命令=%lu\t原故障=0x%08lX\r\n",
            (uint32_t)command, (uint32_t)error_code);
        return;
    }
    /* 只有经过评审的测量命令白名单允许自动重跑。 */
    if (FaultRecovery_IsRecoverableCommand(command) == 0U) {
        (void)printf("自动恢复\t本次不重跑\t原因：命令不在允许重跑范围\t命令=%lu\t原故障=0x%08lX\r\n",
            (uint32_t)command, (uint32_t)error_code);
        return;
    }

    /* 同一命令重跑失败时续接原事务，保留首因、事务号和已消耗次数。 */
    if ((s_fault_recovery.active != 0U) &&
        (s_fault_recovery.command == command)) {
        retry_count = s_fault_recovery.command_retry_count;
        trigger_error_code = s_fault_recovery.trigger_error_code;
        recovery_id = s_fault_recovery.recovery_id;
    } else {
        recovery_id = FaultRecovery_AllocateId();
    }

    /* 首次进入恢复错误态时统一停机；已在错误态则避免重复执行慢停流程。 */
    if (g_measurement.device_status.device_state != STATE_ERROR) {
        HandleError();
        g_measurement.device_status.device_state = STATE_ERROR;
        g_measurement.device_status.zero_point_status = 1U;
    }

    /* 重新建立等待上下文；公开首因与内部最近错误分开保存。 */
    s_fault_recovery.active = 1U;
    s_fault_recovery.recovery_id = recovery_id;
    s_fault_recovery.command = command;
    s_fault_recovery.trigger_error_code = trigger_error_code;
    s_fault_recovery.error_code = error_code;
    s_fault_recovery.device_state = g_measurement.device_status.device_state;
    s_fault_recovery.zero_point_status = g_measurement.device_status.zero_point_status;
    s_fault_recovery.last_check_tick = HAL_GetTick();
    s_fault_recovery.command_retry_count = retry_count;
    s_fault_recovery.check_failure_count = 0U;
    s_fault_recovery.awaiting_retry_result = 0U;
    s_fault_recovery.requires_running_confirmation = 0U;

    /* 先原子恢复首因；若异步来源已经接管，则直接结束新建的旧故障事务。 */
    if (FaultRecovery_RestoreErrorStatus() == 0U) {
        (void)FaultRecovery_StopForAsyncError();
        return;
    }
    (void)snprintf(detail,
                   sizeof(detail),
                   "recovery_id=%lu trigger=0x%08lX check=0x%08lX command=%lu business_retry=%lu check_failure=%lu",
                   (uint32_t)s_fault_recovery.recovery_id,
                   (uint32_t)s_fault_recovery.trigger_error_code,
                   (uint32_t)s_fault_recovery.error_code,
                   (uint32_t)s_fault_recovery.command,
                   (uint32_t)s_fault_recovery.command_retry_count,
                   (uint32_t)s_fault_recovery.check_failure_count);
    /* 错误日志：记录自动恢复启动、首次故障码、当前检查错误、命令和计数。 */
    ErrorLog_WarnDetail(ERROR_LOG_MODULE_SYSTEM,
                        ERROR_LOG_OP_AUTO_RECOVER,
                        ERROR_LOG_REASON_AUTO_RECOVER_START,
                        ERROR_LOG_ACTION_CONTINUE,
                        detail);
}

/**
 * @brief 在命令执行后更新故障自动恢复计数和结果。
 *
 * @param command 命令值。该 CommandType 是刚执行完成的正式测量命令，用于更新恢复状态机的成功、失败和重试归属。
 */
void FaultRecovery_UpdateAfterCommand(CommandType command)
{
    uint32_t error_code = g_measurement.device_status.error_code;
    uint32_t retry_limit = FaultRecovery_GetRetryLimit();
    FaultRecoverySuccessSnapshot success;
    char detail[192];

    if (FaultRecovery_StopForAsyncError() != 0U) {
        return;
    }
    /*
     * 长驻命令确认点可能已经清理旧恢复事务并发布异步故障。
     * 此处再次检查仍锁存的异步槽位，避免把同一异步故障当成普通业务失败新建恢复事务。
     */
    if (FaultManager_GetLatchedAsyncError() != (uint32_t)NO_ERROR) {
        return;
    }
    if (retry_limit == 0U) {
        if ((s_fault_recovery.active != 0U) ||
            ((error_code != (uint32_t)NO_ERROR) && (error_code != (uint32_t)STATE_SWITCH))) {
            (void)printf("自动恢复\t不建立或继续重跑\t原因：配置已关闭自动恢复\t命令=%lu\t本次故障=0x%08lX\r\n",
                (uint32_t)command, (uint32_t)error_code);
        }
        if (s_fault_recovery.active != 0U) {
            FaultRecovery_ClearContext();
        }
        return;
    }

    /* 只有已提交且正在等待结果的同一条恢复命令，才消费本次执行结果。 */
    if ((s_fault_recovery.active != 0U) &&
        (s_fault_recovery.awaiting_retry_result != 0U) &&
        (s_fault_recovery.command == command)) {
        if (error_code == (uint32_t)NO_ERROR) {
            /*
             * 成功判定与异步槽位、公开错误复核必须在同一临界区完成。
             * 否则刚到达的保护故障可能被随后打印的“恢复成功”覆盖。
             * 原始查询或非法帧不是业务结果，不能阻塞已经完成的成功结算。
             */
            if (FaultRecovery_TryCommitSuccess(command, 0U, &success) != 0U) {
                (void)snprintf(detail,
                               sizeof(detail),
                               "recovery_id=%lu trigger=0x%08lX check=0x%08lX command=%lu business_retry=%lu check_failure=%lu",
                               (uint32_t)success.recovery_id,
                               (uint32_t)success.trigger_error_code,
                               (uint32_t)success.check_error_code,
                               (uint32_t)success.command,
                               (uint32_t)success.command_retry_count,
                               (uint32_t)success.check_failure_count);
                /* 恢复日志：记录短命令重跑成功、首次故障码、检查错误、命令和次数。 */
                ErrorLog_RecoverDetail(ERROR_LOG_MODULE_SYSTEM,
                                       ERROR_LOG_OP_AUTO_RECOVER,
                                       ERROR_LOG_REASON_RECOVER_OK,
                                       success.command_retry_count,
                                       retry_limit,
                                       detail);
                return;
            }
            /*
             * 长驻命令没有到达显式确认点便返回时，不得由通用收尾宣布成功。
             * 撤销这次未完成派发后保留首因，原始查询/非法帧处理完仍可重新重跑；
             * 正式新命令会在主循环解析后按既有路径取消旧事务。
             */
            if (FaultRecovery_DeferIncompleteRunningCommand(command) != 0U) {
                return;
            }
            /* 提交窗口出现异步故障时，退出临界区后由统一抢占路径记录现场。 */
            if (FaultRecovery_StopForAsyncError() != 0U) {
                return;
            }
            error_code = g_measurement.device_status.error_code;
            if (error_code == (uint32_t)NO_ERROR) {
                /* 防御上下文被其它线程态路径改变；不消费不属于本事务的结果。 */
                return;
            }
        }

        /* 从这里开始本次结果已经确定为非成功，允许恢复状态机进入下一轮。 */
        s_fault_recovery.awaiting_retry_result = 0U;
        if (error_code == (uint32_t)STATE_SWITCH) {
            /* 执行中的命令主动让位，不把切换当成恢复成功或新的故障。 */
            FaultRecovery_ClearContext();
            return;
        }
        if (FaultRecovery_IsNonRecoverableError(error_code) != 0U) {
            (void)snprintf(detail,
                           sizeof(detail),
                           "recovery_id=%lu trigger=0x%08lX business=0x%08lX command=%lu business_retry=%lu check_failure=%lu",
                           (uint32_t)s_fault_recovery.recovery_id,
                           (uint32_t)s_fault_recovery.trigger_error_code,
                           (uint32_t)error_code,
                           (uint32_t)s_fault_recovery.command,
                           (uint32_t)s_fault_recovery.command_retry_count,
                           (uint32_t)s_fault_recovery.check_failure_count);
            /* 重跑暴露不可恢复故障时原子结束旧事务；并发异步故障仍拥有更高提交优先级。 */
            if (FaultRecovery_TryFinishWithError(error_code) == 0U) {
                return;
            }
            /* 错误日志：记录重跑后命中不可恢复故障、首次故障码、业务错误和次数。 */
            ErrorLog_WarnDetail(ERROR_LOG_MODULE_SYSTEM,
                                ERROR_LOG_OP_AUTO_RECOVER,
                                ErrorLog_GetReasonByCode(error_code),
                                ERROR_LOG_ACTION_STOP_MEASURE,
                                detail);
            return;
        }
        if (s_fault_recovery.command_retry_count >= retry_limit) {
            FaultRecovery_StopAfterMaxRetry(error_code);
            return;
        }
        /* 可恢复的业务失败续接同一事务，下一轮仍保留首因和已消耗次数。 */
        FaultRecovery_Start(command, error_code);
        return;
    }

    /* 普通命令首次失败时才创建恢复事务；重试结果由上面的等待分支处理。 */
    if ((error_code != (uint32_t)NO_ERROR) && (error_code != (uint32_t)STATE_SWITCH)) {
        FaultRecovery_Start(command, error_code);
        return;
    }
    /* 同命令在非等待状态正常结束，旧上下文已无继续保留的归属。 */
    if ((s_fault_recovery.active != 0U) &&
        (s_fault_recovery.command == command)) {
        FaultRecovery_ClearContext();
    }
}

/**
 * @brief 取消当前故障自动恢复流程并清理恢复状态。
 *
 * @param reason 用于诊断输出的 NUL 结尾只读原因文字；该文字补充错误发生背景，不代替函数另行记录或返回的数值错误码。
 */
static void FaultRecovery_CancelInternal(const char *reason, uint8_t print_log)
{
    /* 无活动事务时保持幂等，也避免普通查询命令产生无意义打印。 */
    if (s_fault_recovery.active == 0U) {
        return;
    }
    /* 显式取消测量由调用者在慢停后汇总；其他调用保留原取消提示。 */
    if (print_log != 0U) {
        (void)printf("自动恢复取消\t事务=%lu\t原因=%s\t首次故障=0x%08lX\t命令=%lu\t已重跑=%lu\t检查失败=%lu\r\n",
               (uint32_t)s_fault_recovery.recovery_id,
               (reason != NULL) ? reason : "unknown",
               (uint32_t)s_fault_recovery.trigger_error_code,
               (uint32_t)s_fault_recovery.command,
               (uint32_t)s_fault_recovery.command_retry_count,
               (uint32_t)s_fault_recovery.check_failure_count);
    }
    FaultRecovery_ClearContext();
}

void FaultRecovery_Cancel(const char *reason)
{
    FaultRecovery_CancelInternal(reason, 1U);
}

/* 保留原恢复清理动作，由取消命令在原慢停调用后输出摘要。 */
void FaultRecovery_CancelSilent(void)
{
    FaultRecovery_CancelInternal(NULL, 0U);
}

/**
 * @brief 轮询故障自动恢复状态机并在等待期结束后触发重试。
 *
 * 未激活恢复上下文时返回全零结果；恢复激活后立即标记本轮已经处理，并重新发布原错误状态，避免等待期间被空闲逻辑误清除。
 * 配置的重试次数为 0 时关闭恢复；其他情况按 FAULT_RECOVERY_INTERVAL_MS 节流检查，防止每轮主循环重复初始化电机、访问传感器和刷写日志。
 * 原错误属于电机驱动类或驱动初始化状态已经失效时，先重新执行 MotorCtrl_Init；随后统一读取全部部件参数，确认命令切换、传感器通信和电机位置刷新链路可用。
 * 初始化或部件检查失败时持续按间隔重试并保留首次触发故障码；检查成功后清零检查计数，并在业务重跑仍有额度时通知主循环重跑原命令。
 * 部件检查成功只代表具备重跑条件，恢复上下文保持到重跑命令结束，再由 FaultRecovery_UpdateAfterCommand 根据最终结果清除或继续恢复。
 * 返回的重试命令仅是候选，业务重试次数和等待结果标志必须由主循环最终仲裁成功后一次性提交。
 *
 * @return 恢复处理结果，包含是否已处理、是否需要重跑命令以及重跑命令号。
 */
FaultRecoveryResult FaultRecovery_Poll(void)
{
    FaultRecoveryResult result = {
        .handled = 0U,
        .should_retry_command = 0U,
        .retry_command = CMD_NONE,
    };
    uint32_t now;
    uint32_t check_ret;
    uint32_t retry_limit;
    uint8_t need_motor_init;

    if (s_fault_recovery.active == 0U) {
        return result;
    }
    /* 活动事务优先于空闲错误兜底；先标记本轮已由恢复模块接管。 */
    result.handled = 1U;
    /* 异步保护故障优先级高于恢复检查，必须在任何阻塞动作之前抢占。 */
    if (FaultRecovery_StopForAsyncError() != 0U) {
        return result;
    }
    if (FaultRecovery_RestoreErrorStatus() == 0U) {
        /* Restore 已发现异步槽位时，由统一接管路径复制现场、清上下文并在线程态记日志。 */
        (void)FaultRecovery_StopForAsyncError();
        return result;
    }

    retry_limit = FaultRecovery_GetRetryLimit();
    /* 运行期把配置改为 0 时立即停止旧恢复事务。 */
    if (retry_limit == 0U) {
        (void)printf("自动恢复停止\t原因：运行期配置关闭\t事务=%lu\t首次故障=0x%08lX\t命令=%lu\r\n",
               (uint32_t)s_fault_recovery.recovery_id,
               (uint32_t)s_fault_recovery.trigger_error_code,
               (uint32_t)s_fault_recovery.command);
        FaultRecovery_ClearContext();
        return result;
    }

    now = HAL_GetTick();
    /* 所有硬件检查统一按 1 秒节流，避免主循环高频初始化、通信和刷日志。 */
    if ((uint32_t)(now - s_fault_recovery.last_check_tick) < FAULT_RECOVERY_INTERVAL_MS) {
        return result;
    }
    s_fault_recovery.last_check_tick = now;

    /* 驱动类首因、最近错误或驱动配置失效任一成立，都先重建电机配置。 */
    need_motor_init =
        ((FaultRecovery_IsMotorDriverError(s_fault_recovery.trigger_error_code) != 0U) ||
         (FaultRecovery_IsMotorDriverError(s_fault_recovery.error_code) != 0U)) ? 1U : 0U;
    if (!MotorCtrl_IsDriverInitValid()) {
        need_motor_init = 1U;
    }
    if (need_motor_init != 0U) {
        check_ret = MotorCtrl_Init();
        /* 阻塞初始化返回后重新仲裁异步故障和正式控制命令。 */
        if (FaultRecovery_StopForAsyncError() != 0U) {
            return result;
        }
        if (FaultRecovery_HasQueuedControlCommand() != 0U) {
            FaultRecovery_Cancel("command switch");
            return result;
        }
        if (check_ret == (uint32_t)STATE_SWITCH) {
            /* 命令切换不是部件检查失败，不增加检查失败计数。 */
            (void)printf("业务流程返回\t阶段：自动恢复电机初始化\t性质：%s\t返回：0x%08lX\t错误名：%s\t后续：本轮检查取消，不累计失败，恢复事务保持\t位置：%s:%u\r\n",
                "命令切换或取消", (uint32_t)check_ret, ErrorLog_GetCodeName(check_ret), __func__, (uint_fast32_t)__LINE__);
            return result;
        }
        if (check_ret != (uint32_t)NO_ERROR) {
            FaultRecovery_HandleCheckFailure(check_ret);
            return result;
        }
    }

    /* 统一读取全部部件参数，只有整套诊断通过才具备重跑业务的条件。 */
    check_ret = PartDiagnostics_CheckAll();
    /* 阻塞诊断返回后再次检查异步抢占和正式命令，不能沿用调用前快照。 */
    if (FaultRecovery_StopForAsyncError() != 0U) {
        return result;
    }
    if (FaultRecovery_HasQueuedControlCommand() != 0U) {
        FaultRecovery_Cancel("command switch");
        return result;
    }
    if (check_ret == (uint32_t)STATE_SWITCH) {
        /* 用户切换流程不计为恢复检查失败。 */
        (void)printf("业务流程返回\t阶段：自动恢复部件检查\t性质：%s\t返回：0x%08lX\t错误名：%s\t后续：本轮检查取消，不累计失败，恢复事务保持\t位置：%s:%u\r\n",
            "命令切换或取消", (uint32_t)check_ret, ErrorLog_GetCodeName(check_ret), __func__, (uint_fast32_t)__LINE__);
        return result;
    }
    if (check_ret != (uint32_t)NO_ERROR) {
        /* 部件检查可无限按节拍继续，不消耗有限的业务命令重跑次数。 */
        FaultRecovery_HandleCheckFailure(check_ret);
        return result;
    }

    /* 本轮检查完整通过，连续检查失败计数从此处重新累计。 */
    s_fault_recovery.check_failure_count = 0U;
    if (s_fault_recovery.command_retry_count >= retry_limit) {
        FaultRecovery_StopAfterMaxRetry(s_fault_recovery.error_code);
        return result;
    }
    if (FaultRecovery_StopForAsyncError() != 0U) {
        return result;
    }

    /* 这里只发布候选；计数和 awaiting 标志在主循环 CommitLocked 成功时更新。 */
    result.should_retry_command = 1U;
    result.retry_command = s_fault_recovery.command;
    return result;
}
