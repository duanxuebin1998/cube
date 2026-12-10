/*
 * system_parameter.c
 *
 *  Created on: Feb 27, 2025
 *      Author: Duan Xuebin
 *
 * 说明:
 *  - DeviceParameters 中 command 仅用于command，不参与掉电参数校验
 *  - 从 sensorType 开始到 crc 之前的区域为持久化参数区
 */

#include <math.h>
#include "system_parameter.h"
#include "AoOutput/ao_output.h"
#include "../cpu2_build_config.h"
#include "error_log.h"
#include "app_version.h"
#include "mb85rs2m.h"
#include "my_crc.h"
#include "Safety/Public/safety_config_snapshot.h"
#include "Safety/Public/safety_output_access.h"
#include "Safety/Public/safety_config_source_integrity.h"
#include "Relay/relay_alarm_config.h"
#include "main.h"
#include "stateformodbus.h"
#include "serial_command.h"
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
#include "app_main.h"
#endif
#include <stdint.h>
#include <string.h>
#include <stdio.h>
#include <stddef.h> /* offsetof */
#include "conditional_logic.h"

volatile MeasurementResult g_measurement = {0};   /* 测量结果 */
volatile DeviceParameters  g_deviceParams = {0};  /* 设备参数 */
static volatile uint8_t g_device_params_save_pending = 0; /* Deferred save request flag */
/* 参数保存失败后的剩余自动重试次数，由前台有界递减。 */
static volatile uint8_t g_device_params_save_retry_count = 0U; /* Deferred save retry count */
static volatile uint32_t g_device_params_save_request_tick = 0; /* Last deferred save request tick */
/* 前台 FRAM 保存尝试正在使用已经锁存的参数镜像。 */
static volatile uint8_t g_device_params_save_attempt_in_progress = 0U;
/* 保存尝试锁存后又收到请求；用于代次饱和时避免 ABA 丢请求。 */
static volatile uint8_t g_device_params_save_request_during_attempt = 0U;
/* 普通参数完成通知尚未发布；独立于安全双槽健康资格。 */
static volatile uint8_t g_device_params_ordinary_update_pending = 0U;
/* 参数保存请求代次；保存开始时锁存，完成时只允许结束同一代请求。 */
static volatile uint32_t g_device_params_save_requested_generation = 0U;
/* 最近一次至少有一份目标镜像通过写后读回的代次。 */
static volatile uint32_t g_device_params_save_completed_generation = 0U;
/* 最近一次完成代次实际写入的持久化区 CRC。 */
static volatile uint32_t g_device_params_persisted_crc = 0U;
/* 最近一次当前代次保存是否成功；新请求登记时立即失败关闭。 */
static volatile uint8_t g_device_params_last_save_ok = 0U;
/* 最近一次当前代次是否确认 A/B 双槽均为同一目标镜像。 */
static volatile uint8_t g_device_params_redundancy_ok = 0U;
/* 请求代次达到上限后保持失败关闭，避免代次回绕造成 ABA 误判。 */
static volatile uint8_t g_device_params_save_generation_exhausted = 0U;
static volatile uint8_t g_device_params_write_snapshot_valid = 0U; /* 写参前快照是否有效。 */
static volatile uint8_t g_device_params_factory_restore_in_progress = 0U; /* 恢复出厂覆盖整套参数期间关闭并发写入口。 */
/* 主机参数访问只有在 HostCommuInit 明确开放后才允许，BSS 零值保持失败关闭。 */
static volatile uint8_t g_device_params_host_access_ready = 0U;
/* 运行期参数重载从取得仲裁到双槽确认结束始终置位。 */
static volatile uint8_t g_device_params_reload_in_progress = 0U;
static DeviceParameters g_device_params_write_snapshot; /* 写参前快照，供主循环延后打印差异。 */
/* 最近一次成功装载参数的来源标签，用于启动和迁移诊断日志。 */
static const char *g_device_params_last_load_source = "UNKNOWN";

/*
 * 函数用途：在共用短临界区内登记一次普通参数修改，避免各入口重复实现IRQ封装。
 * 调用场景：FC10、参数加载、恢复默认及普通传感器身份提交开始前。
 * 关键约束：退出临界区后才运行参数解析或FRAM；已有事务不得通过再次登记隐式嵌套。
 */
SafetyOutputAccessLease DeviceParams_BeginMutation(void)
{
    const uint32_t primask = __get_PRIMASK();
    SafetyOutputAccessLease lease;

    __disable_irq();
    lease = SafetyOutputAccess_TryBeginOrdinary(SAFETY_OUTPUT_ACCESS_PARAM_WRITE);
    __set_PRIMASK(primask);
    return lease;
}

/*
 * 函数用途：将新主机写入的运行准入与参数登记放在同一短临界区。
 * 调用场景：FC10解析或修改任何参数镜像之前；已进入的原票仍可按原规则完成。
 * 关键约束：普通活动关闭时不产生新写票，不影响旧普通任务内部的有限收尾事务。
 */
SafetyOutputAccessLease DeviceParams_BeginHostMutation(void)
{
    const uint32_t primask = __get_PRIMASK();
    SafetyOutputAccessLease lease = {SAFETY_OUTPUT_ACCESS_INVALID, UINT32_MAX, UINT64_C(0)};

    __disable_irq();
    lease.result = SafetyOutputAccess_CheckOrdinaryAdmission();
    if (lease.result == SAFETY_OUTPUT_ACCESS_GRANTED) {
        lease = DeviceParams_BeginMutation();
    }
    __set_PRIMASK(primask);
    return lease;
}

/*
 * 函数用途：验证资源类别并在短临界区确认同一参数票据已经归还。
 * 调用场景：各普通参数写者的所有已登记出口。
 * 关键约束：错误资源不能释放其它输出访问；恢复原PRIMASK，不进行I/O或错误打印。
 */
SafetyOutputAccessResult DeviceParams_EndMutation(SafetyOutputAccessLease lease)
{
    uint32_t primask;
    SafetyOutputAccessResult result;

    if ((lease.result != SAFETY_OUTPUT_ACCESS_GRANTED) ||
        (lease.resource != (uint32_t)SAFETY_OUTPUT_ACCESS_PARAM_WRITE)) {
        return SAFETY_OUTPUT_ACCESS_INVALID;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    result = SafetyOutputAccess_EndOrdinary(lease);
    __set_PRIMASK(primask);
    return result;
}

/*
 * 函数用途：为跨运动/等待的参数操作登记独立根票。
 * 调用场景：不能阻塞普通FC10取消、但关闭时必须等待其完整退出的操作。
 * 关键约束：只在短临界区登记，不做I/O，不占用参数短写入资源。
 */
SafetyOutputAccessLease DeviceParams_BeginOperation(void)
{
    const uint32_t primask = __get_PRIMASK();
    SafetyOutputAccessLease lease;

    __disable_irq();
    lease = SafetyOutputAccess_TryBeginOrdinary(SAFETY_OUTPUT_ACCESS_PARAM_OPERATION);
    __set_PRIMASK(primask);
    return lease;
}

/*
 * 函数用途：按原根票确认整个普通操作已经退出。
 * 调用场景：包括运动/命令切换/子操作失败在内的所有出口。
 * 关键约束：不能借用其它资源票，也不能结束仍独立在途的子票；不重开普通域。
 */
SafetyOutputAccessResult DeviceParams_EndOperation(SafetyOutputAccessLease operation)
{
    uint32_t primask;
    SafetyOutputAccessResult result;

    if ((operation.result != SAFETY_OUTPUT_ACCESS_GRANTED) ||
        (operation.resource != (uint32_t)SAFETY_OUTPUT_ACCESS_PARAM_OPERATION)) {
        return SAFETY_OUTPUT_ACCESS_INVALID;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    result = SafetyOutputAccess_EndOrdinary(operation);
    __set_PRIMASK(primask);
    return result;
}

/*
 * 函数用途：受检地为旧根操作登记一次短写入，避免跨运动长期占用FC10资源。
 * 调用场景：根票持有者在每次修改参数和保存之前调用。
 * 关键约束：验证与登记同处短临界区；返回后才做I/O，根票和子票分别归还。
 */
SafetyOutputAccessLease DeviceParams_BeginMutationInOperation(SafetyOutputAccessLease operation)
{
    const uint32_t primask = __get_PRIMASK();
    SafetyOutputAccessLease lease;

    __disable_irq();
    lease = SafetyOutputAccess_TryBeginParameterSuboperation(operation);
    __set_PRIMASK(primask);
    return lease;
}

/*
 * 函数用途：查询参数重载是否正在替换运行参数。
 * 调用场景：TIM4 普通继电器服务和主机保持寄存器入口进行无等待仲裁。
 * 关键约束：只读取单字节易失状态，不访问 FRAM，也不改变重载生命周期。
 */
bool DeviceParams_IsReloadInProgress(void)
{
    return g_device_params_reload_in_progress != 0U;
}

/*
 * 函数用途：查询主机保持寄存器参数访问是否应返回设备忙。
 * 调用场景：FC03 和 FC10 在读取或改写任何参数镜像之前调用。
 * 关键约束：恢复出厂仍沿用既有分字段仲裁，本接口只覆盖启动未开放和参数重载。
 */
bool DeviceParams_IsHostParameterAccessBlocked(void)
{
    return  ((((
                (g_device_params_host_access_ready == 0U)) ? 1 : ((
                (g_device_params_reload_in_progress != 0U)) ? 1 : 0)))) != 0;
}

/*
 * 函数用途：在主机通信正式初始化完成后单向开放参数访问。
 * 调用场景：HostCommuInit 设置从站地址后调用一次。
 * 关键约束：冷启动参数装载、启动命令清理和通信初始化完成前不得调用。
 */
void DeviceParams_EnableHostParameterAccess(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    g_device_params_host_access_ready = 1U;
    __DMB();
    __set_PRIMASK(primask);
}

/*
 * 函数用途：在中断关闭期间判断当前上下文是否允许整体替换运行参数。
 * 调用场景：reload begin 与其它保存状态一起完成单点准入。
 * 关键约束：启动阶段允许装载；运行阶段仅允许待机或已停机的调试维护上下文，安全运行态接入后必须在此追加正式域门禁。
 */
static bool device_params_reload_context_allowed_locked(void)
{
    if (g_device_params_host_access_ready == 0U) {
        return true;
    }

    return  ((((((
                ((((
                    (((
                                     (g_measurement.device_status.device_state == STATE_STANDBY)) ? 1 : ((
                                     (g_measurement.device_status.device_state == STATE_DEBUG_MODE)) ? 1 : 0)))) != 0)) ? ((
                    (g_measurement.device_status.current_command == CMD_NONE)) ? 1 : 0) : 0)) != 0)) ? ((((
                ((
                    (g_deviceParams.command == CMD_NONE)) ? ((
                    (g_measurement.debug_data.motor_state == 0U)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0))) != 0;
}

/*
 * 函数用途：原子取得一次参数重载所有权并锁存当前保存代次。
 * 调用场景：公开装载入口在读取任何 FRAM 参数槽之前调用。
 * 关键约束：不得丢弃已确认但未完成的保存或普通通知；运行期只允许维护空闲上下文；取得所有权后立即撤销旧 Safety 参数源资格。
 */
static bool device_params_try_begin_reload(uint32_t *out_generation,
                                           bool *out_boot_load)
{
    uint32_t primask;
    bool acquired = false;

    if ((out_generation == NULL) || (out_boot_load == NULL)) {
        return false;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    const uint8_t reload_in_progress = g_device_params_reload_in_progress;
    const uint8_t factory_restore_in_progress =
        g_device_params_factory_restore_in_progress;
    const uint8_t save_pending = g_device_params_save_pending;
    const uint8_t save_attempt_in_progress =
        g_device_params_save_attempt_in_progress;
    const uint8_t save_request_during_attempt =
        g_device_params_save_request_during_attempt;
    const uint8_t ordinary_update_pending =
        g_device_params_ordinary_update_pending;
    const uint8_t write_snapshot_valid = g_device_params_write_snapshot_valid;
    const uint8_t generation_exhausted =
        g_device_params_save_generation_exhausted;
    const uint32_t requested_generation =
        g_device_params_save_requested_generation;
    const uint32_t completed_generation =
        g_device_params_save_completed_generation;
    const uint8_t host_access_ready = g_device_params_host_access_ready;
    if (((((
            ((((
                (((reload_in_progress == 0U)) ? (((factory_restore_in_progress == 0U)) ? 1 : 0) : 0)) != 0)) ? ((((
                ((
                    (save_pending == 0U)) ? ((((
                    (((save_attempt_in_progress == 0U)) ? (((save_request_during_attempt == 0U)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? ((((
            ((((
                ((
                    (ordinary_update_pending == 0U)) ? ((((
                    (((write_snapshot_valid == 0U)) ? (((generation_exhausted == 0U)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? ((((
                ((
                    (requested_generation == completed_generation)) ? ((((
                    ((device_params_reload_context_allowed_locked()) ? (((!FRAM_IsEmergencyReserved())) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) {
        g_device_params_reload_in_progress = 1U;
        *out_generation = requested_generation;
        *out_boot_load = (host_access_ready == 0U);
        g_device_params_last_save_ok = 0U;
        g_device_params_redundancy_ok = 0U;
        SafetyConfigSource_Invalidate();
        __DMB();
        acquired = true;
    }
    __set_PRIMASK(primask);
    return acquired;
}

/*
 * 函数用途：在同一临界区复核重载所有权、保存代次和空闲状态后提交完整候选参数。
 * 调用场景：FRAM 局部候选完成结构、CRC、迁移和归一化后，只执行一次全局发布。
 * 关键约束：失败不得改写 g_deviceParams；继电器清锁存命令只保留重载开始前尚未消费的 RAM 请求，不从 FRAM 复活。
 */
static bool device_params_commit_reload_candidate(
    const DeviceParameters *candidate,
    uint32_t expected_generation)
{
    uint32_t primask;
    uint32_t channel;
    uint32_t clear_alarm_pending[RELAY_ALARM_CHANNEL_COUNT];
    bool committed = false;

    if (candidate == NULL) {
        return false;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    if (((((
            ((((
                ((
                    (g_device_params_reload_in_progress != 0U)) ? ((((
                    ((
                        (g_device_params_factory_restore_in_progress == 0U)) ? ((
                        (g_device_params_save_pending == 0U)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? ((((
                ((
                    (g_device_params_save_attempt_in_progress == 0U)) ? ((((
                    ((
                        (g_device_params_save_request_during_attempt == 0U)) ? ((
                        (g_device_params_ordinary_update_pending == 0U)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? ((((
            ((((
                ((
                    (g_device_params_write_snapshot_valid == 0U)) ? ((((
                    ((
                        (g_device_params_save_generation_exhausted == 0U)) ? ((
                        (g_device_params_save_requested_generation == expected_generation)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? ((((
                ((
                    (g_device_params_save_completed_generation == expected_generation)) ? ((((
                    ((device_params_reload_context_allowed_locked()) ? (((!FRAM_IsEmergencyReserved())) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) {
        for (channel = 0U; channel < RELAY_ALARM_CHANNEL_COUNT; channel++) {
            clear_alarm_pending[channel] =
                g_deviceParams.relayAlarm[channel].clear_alarm;
        }
        const AoOutputConfig previous_ao = g_deviceParams.ao_output;
        g_deviceParams = *candidate;
        if (g_device_params_host_access_ready != 0U &&
            memcmp(&previous_ao, &candidate->ao_output, sizeof(previous_ao)) != 0) {
            /* 运行期重载与FC10一样，原AO确认不能覆盖已变更的参数。 */
            AoOutput_RequestConfigApply();
        }
        for (channel = 0U; channel < RELAY_ALARM_CHANNEL_COUNT; channel++) {
            g_deviceParams.relayAlarm[channel].clear_alarm =
                (clear_alarm_pending[channel] == (uint32_t)RELAY_ALARM_CLEAR_YES) ?
                    (uint32_t)RELAY_ALARM_CLEAR_YES : (uint32_t)RELAY_ALARM_CLEAR_NO;
        }
        __DMB();
        committed = true;
    }
    __set_PRIMASK(primask);
    return committed;
}

/*
 * 函数用途：释放本次参数重载所有权。
 * 调用场景：公开装载包装器在 owned worker 的任意三态结果之后统一调用。
 * 关键约束：释放 reload 门禁后只激活开始时锁存代次的 Safety 源，不恢复旧镜像或清理新保存请求。
 */
static void device_params_end_reload(uint32_t expected_generation)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    __DMB();
    g_device_params_reload_in_progress = 0U;
    (void)SafetyConfigSource_Activate(expected_generation);
    __DMB();
    __set_PRIMASK(primask);
}

/*
 * 函数用途：登记新的参数保存请求并使旧提交健康状态立即失效。
 * 调用场景：同步保存入口和通信写参的延迟保存入口。
 * 关键约束：同步入口不预先创建延迟任务；同步保存未完成或保存期间到达的新请求必须转为有限延迟重试，代次达到上限后安全健康持续失败关闭。
 *           每个真实请求置位一次普通完成通知闩锁；只有当前尝试成功时才消费。
 */
static void device_params_register_save_request(bool queue_deferred_save)
{
    bool local_queue_deferred_save = queue_deferred_save;
    uint32_t primask;
    const uint32_t request_tick = HAL_GetTick();
    primask = __get_PRIMASK();
    __disable_irq();
    if (g_device_params_save_requested_generation < UINT32_MAX) {
        g_device_params_save_requested_generation += 1U;
    } else {
        g_device_params_save_generation_exhausted = 1U;
        /* 参数保存请求代次耗尽时，临界区禁止打印；耗尽标志及保存健康查询继续按失败处理。 */
    }
    if (g_device_params_save_attempt_in_progress != 0U) {
        g_device_params_save_request_during_attempt = 1U;
        local_queue_deferred_save = true;
    }
    if (local_queue_deferred_save) {
        g_device_params_save_pending = 1U;
        g_device_params_save_retry_count = 0U;
        g_device_params_save_request_tick = request_tick;
    }
    g_device_params_ordinary_update_pending = 1U;
    g_device_params_last_save_ok = 0U;
    g_device_params_redundancy_ok = 0U;
    SafetyConfigSource_Invalidate();
    __set_PRIMASK(primask);
}
/**
 * @brief 按事件选择完整参数、保存元数据或跳过保存摘要的输出方式。
 *
 * @param event 设备参数打印事件类型，决定日志标题和附加字段。
 * @param params 完整设备参数只读快照；包含版本、结构长度、测量与协议配置、AO、继电器以及 CRC 等持久字段，函数不会修改该快照。
 * @param reason 用于诊断输出的 NUL 结尾只读原因文字；该文字补充错误发生背景，不代替函数另行记录或返回的数值错误码。
 * @param source 用于参数保存诊断的 NUL 结尾来源标签；区分启动加载、命令保存、迁移或其它调用路径。
 */
static void print_device_params_event(DeviceParamPrintEvent event, const DeviceParameters *params, const char *reason, const char *source);

typedef struct {
    /* 命令参数原子快照；命令码、各参数值和独立代际一起复制，防止跨命令读取到混合数据。 */
    CommandType command; /* 本快照绑定的设备命令码。 */
    uint32_t values[DEVICE_COMMAND_ARG_COUNT]; /* 按 DeviceCommandArgumentField 索引保存的命令参数值数组。 */
    uint32_t generations[DEVICE_COMMAND_ARG_COUNT]; /* 各命令参数槽独立的更新代际副本；与参数值一起验证快照未被并发写入撕裂。 */
    uint8_t valid; /* 命令码、参数值和各代际前后一致、快照可以执行的标志。 */
} DeviceCommandArgumentSnapshot;

/* 串口或 Modbus 写入侧正在组装的命令参数快照。 */
static volatile DeviceCommandArgumentSnapshot g_pending_command_arguments;
/* 命令开始执行时锁存的参数快照，执行期间保持不变。 */
static DeviceCommandArgumentSnapshot g_active_command_arguments;
/* 各命令参数槽的更新代际，用于判定快照复制前后是否一致。 */
static volatile uint32_t g_command_argument_generations[DEVICE_COMMAND_ARG_COUNT];

/**
 * @brief 报告CPU2是否正在用出厂值整体覆盖运行参数。
 *
 * @details 调用场景：UART5 FC10在解析候选参数前判断七个命令参数能否写入。
 * @note 关键约束：只读取易失标志，不阻塞、不打印，可在UART5中断上下文调用。
 *
 * @return true 表示 CPU2 正在执行整份出厂参数覆盖，其他持久化写入应避让；false 表示当前没有恢复出厂事务。
 */
bool DeviceParams_IsFactoryRestoreInProgress(void)
{
    return g_device_params_factory_restore_in_progress != 0U;
}

/* 只查七个命令前置参数的寄存器首地址；超出表范围返回HOLDREGISTER_AMOUNT，不写值或持票。 */
static uint16_t DeviceCommandArguments_RegisterAddress(DeviceCommandArgumentField field)
{
    static const uint16_t addresses[DEVICE_COMMAND_ARG_COUNT] = {
        (uint16_t)HOLDREGISTER_DEVICEPARAM_CALIBRATE_OIL_LEVEL,
        (uint16_t)HOLDREGISTER_DEVICEPARAM_CALIBRATE_WATER_LEVEL,
        (uint16_t)HOLDREGISTER_DEVICEPARAM_CALIBRATE_TANK_HEIGHT,
        (uint16_t)HOLDREGISTER_DEVICEPARAM_SP_MEAS_POSITION,
        (uint16_t)HOLDREGISTER_DEVICEPARAM_SP_MONITOR_POSITION,
        (uint16_t)HOLDREGISTER_DEVICEPARAM_DENSITY_DISTRIBUTION_OIL_LEVEL,
        (uint16_t)HOLDREGISTER_DEVICEPARAM_MOTOR_COMMAND_DISTANCE
    };

    return (field < DEVICE_COMMAND_ARG_COUNT) ? addresses[field] : HOLDREGISTER_AMOUNT;
}

/**
 * @brief 从运行参数读取指定命令前置参数。
 *
 * @param field 待查询或显示的字段枚举值。该枚举指定七个 CPU2 命令前置参数之一，用于计算位掩码并消费对应确认状态。
 * @return 返回指定命令当前保存的前置参数原始值；命令不需要或无法映射前置参数时返回 0。
 */
static uint32_t DeviceCommandArguments_ReadGlobal(DeviceCommandArgumentField field)
{
    uint32_t qac_switch_result;

    switch (field) {
    case DEVICE_COMMAND_ARG_CALIBRATE_OIL_LEVEL:
        qac_switch_result = g_deviceParams.calibrateOilLevel;
        break;
    case DEVICE_COMMAND_ARG_CALIBRATE_WATER_LEVEL:
        qac_switch_result = g_deviceParams.calibrateWaterLevel;
        break;
    case DEVICE_COMMAND_ARG_CALIBRATE_TANK_HEIGHT:
        qac_switch_result = g_deviceParams.calibrateTankHeight;
        break;
    case DEVICE_COMMAND_ARG_SINGLE_POINT_MEASUREMENT_POSITION:
        qac_switch_result = g_deviceParams.singlePointMeasurementPosition;
        break;
    case DEVICE_COMMAND_ARG_SINGLE_POINT_MONITORING_POSITION:
        qac_switch_result = g_deviceParams.singlePointMonitoringPosition;
        break;
    case DEVICE_COMMAND_ARG_DENSITY_DISTRIBUTION_OIL_LEVEL:
        qac_switch_result = g_deviceParams.densityDistributionOilLevel;
        break;
    case DEVICE_COMMAND_ARG_MOTOR_COMMAND_DISTANCE:
        qac_switch_result = g_deviceParams.motorCommandDistance;
        break;
    default:
        qac_switch_result = 0U;
        break;
    }
    return qac_switch_result;
}

/**
 * @brief 把指定值写回运行参数；调用方必须持有短临界区。
 *
 * @param field 待查询或显示的字段枚举值。该枚举指定七个 CPU2 命令前置参数之一，用于计算位掩码并消费对应确认状态。
 * @param value 命令写入使用的输入数值。
 */
static void DeviceCommandArguments_WriteGlobal(DeviceCommandArgumentField field, uint32_t value)
{
    switch (field) {
    case DEVICE_COMMAND_ARG_CALIBRATE_OIL_LEVEL:
        g_deviceParams.calibrateOilLevel = value;
        break;
    case DEVICE_COMMAND_ARG_CALIBRATE_WATER_LEVEL:
        g_deviceParams.calibrateWaterLevel = value;
        break;
    case DEVICE_COMMAND_ARG_CALIBRATE_TANK_HEIGHT:
        g_deviceParams.calibrateTankHeight = value;
        break;
    case DEVICE_COMMAND_ARG_SINGLE_POINT_MEASUREMENT_POSITION:
        g_deviceParams.singlePointMeasurementPosition = value;
        break;
    case DEVICE_COMMAND_ARG_SINGLE_POINT_MONITORING_POSITION:
        g_deviceParams.singlePointMonitoringPosition = value;
        break;
    case DEVICE_COMMAND_ARG_DENSITY_DISTRIBUTION_OIL_LEVEL:
        g_deviceParams.densityDistributionOilLevel = value;
        break;
    case DEVICE_COMMAND_ARG_MOTOR_COMMAND_DISTANCE:
        g_deviceParams.motorCommandDistance = value;
        break;
    default: /* No action. */
        break;
    }
}

/**
 * @brief 在已关闭中断的短临界区内，把当前七字段绑定到待执行命令。
 *
 * @param command 已被接受、准备执行的 CommandType 命令；七个前置参数将在同一临界区内与其绑定。
 */
static void DeviceCommandArguments_CapturePendingLocked(CommandType command)
{
    /* 按既有七字段顺序取枚举；表只读，保留原索引、读取顺序与临界区。 */
    static const DeviceCommandArgumentField field_order[DEVICE_COMMAND_ARG_COUNT] = {
        DEVICE_COMMAND_ARG_CALIBRATE_OIL_LEVEL,
        DEVICE_COMMAND_ARG_CALIBRATE_WATER_LEVEL,
        DEVICE_COMMAND_ARG_CALIBRATE_TANK_HEIGHT,
        DEVICE_COMMAND_ARG_SINGLE_POINT_MEASUREMENT_POSITION,
        DEVICE_COMMAND_ARG_SINGLE_POINT_MONITORING_POSITION,
        DEVICE_COMMAND_ARG_DENSITY_DISTRIBUTION_OIL_LEVEL,
        DEVICE_COMMAND_ARG_MOTOR_COMMAND_DISTANCE
    };
    uint32_t local_index;

    g_pending_command_arguments.command = command;
    g_pending_command_arguments.valid = (command != CMD_NONE) ? 1U : 0U;
    for (local_index = 0U; local_index < (uint32_t)DEVICE_COMMAND_ARG_COUNT; local_index++) {
        g_pending_command_arguments.values[local_index] =
            DeviceCommandArguments_ReadGlobal(field_order[local_index]);
        g_pending_command_arguments.generations[local_index] =
            g_command_argument_generations[local_index];
    }
}

/**
 * @brief 恢复出厂完成后重新发布期间已经ACK的最新待执行命令。
 *
 * @details 调用场景：整套默认参数保存完成、重新开放七字段写入口之前。
 * @note 关键约束：按最终出厂值重新绑定参数；重复恢复命令仍按不可自中断规则丢弃。
 */
static uint32_t DeviceCommandArguments_RebindAfterFactoryRestore(SafetyOutputAccessLease mutation)
{
    CommandType pending_command;
    uint32_t result = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    /* 校验与本次参数/命令写入处于同一短临界区，所有分支统一恢复中断。 */
    if (DeviceParams_IsMutationActive(mutation)) {
        if (g_pending_command_arguments.valid != 0U) {
            pending_command = g_pending_command_arguments.command;
            if (pending_command == CMD_RESTORE_FACTORY) {
                g_pending_command_arguments.valid = 0U;
                if (g_deviceParams.command == CMD_RESTORE_FACTORY) {
                    g_deviceParams.command = CMD_NONE;
                }
            } else {
                g_deviceParams.command = pending_command;
                DeviceCommandArguments_CapturePendingLocked(pending_command);
            }
        }
        result = (uint32_t)NO_ERROR;
    }
    __set_PRIMASK(primask);
    if (result != (uint32_t)NO_ERROR) {
        return result;
    }
    return (uint32_t)(DeviceParams_IsMutationActive(mutation) ? NO_ERROR : SYSTEM_CALL_CONDITION_ERROR);
}

/**
 * @brief 为本次成功写入涉及的命令前置参数递增逐字段代次。
 *
 * @details 调用场景：CPU2 FC10 候选参数全部校验通过并提交到 g_deviceParams 后。
 * @note 关键约束：同值写入也必须递增，防止当前命令收尾清零覆盖下一次同值请求。
 *
 * @param start 本次连续处理范围的起始索引。该值是 CPU2 共享保持寄存器写区间的起始地址，用于记录七个命令前置参数的覆盖掩码。
 * @param count 参与本次处理的数据项数量。
 */
void DeviceCommandArguments_RecordWrite(uint16_t start, uint16_t count)
{
    /* 按既有七字段顺序取枚举；表只读，保留原索引、读取顺序与临界区。 */
    static const DeviceCommandArgumentField field_order[DEVICE_COMMAND_ARG_COUNT] = {
        DEVICE_COMMAND_ARG_CALIBRATE_OIL_LEVEL,
        DEVICE_COMMAND_ARG_CALIBRATE_WATER_LEVEL,
        DEVICE_COMMAND_ARG_CALIBRATE_TANK_HEIGHT,
        DEVICE_COMMAND_ARG_SINGLE_POINT_MEASUREMENT_POSITION,
        DEVICE_COMMAND_ARG_SINGLE_POINT_MONITORING_POSITION,
        DEVICE_COMMAND_ARG_DENSITY_DISTRIBUTION_OIL_LEVEL,
        DEVICE_COMMAND_ARG_MOTOR_COMMAND_DISTANCE
    };
    uint32_t local_index;
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    for (local_index = 0U; local_index < (uint32_t)DEVICE_COMMAND_ARG_COUNT; local_index++) {
        uint16_t address =
            DeviceCommandArguments_RegisterAddress(field_order[local_index]);
        if (LtdModbus_RangeContains(start, count, address, REG_STRIDE)) {
            g_command_argument_generations[local_index] += 1U;
        }
    }
    __set_PRIMASK(primask);
}

/**
 * @brief 把当前七字段与已经接受的待执行命令原子绑定。
 *
 * @details 调用场景：Modbus 命令寄存器写入成功后。
 * @note 关键约束：只更新 pending 快照，不得覆盖正在执行命令的 active 快照。
 *
 * @param command 已被接受、准备执行的 CommandType 命令；函数原子捕获并绑定当前七个前置参数。
 */
void DeviceCommandArguments_CapturePending(CommandType command)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    DeviceCommandArguments_CapturePendingLocked(command);
    __set_PRIMASK(primask);
}

/**
 * @brief 由 CPU2 内部路径入队正式命令并同步绑定当前七字段。
 *
 * @details 调用场景：上电默认命令、串口命令和业务内部续接命令。
 * @note 关键约束：命令值和参数快照在同一短临界区发布。
 *
 * @param command 准备写入内部待执行槽的正式 CommandType 命令。
 * @return true 表示已发布邮箱和绑定参数；false 表示命令未准入，邮箱和参数保持原值。
 */

bool DeviceCommand_Queue(CommandType command)
{
    uint32_t primask;

    /* 未准入命令不得先占 pending 槽，否则可能打断正在运行的普通测量。 */
    if (command == CMD_MEASURE_INTERFACE_LEVEL) {
        return false;
    }
    primask = __get_PRIMASK();

    __disable_irq();
    if (SafetyOutputAccess_CheckOrdinaryAdmission() != SAFETY_OUTPUT_ACCESS_GRANTED) {
        __set_PRIMASK(primask);
        return false;
    }
    g_deviceParams.command = command;
    DeviceCommandArguments_CapturePendingLocked(command);
    __set_PRIMASK(primask);
    return true;
}

#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
/*
 * 函数用途：真实安全关门后作废尚未执行的普通命令及其pending参数，防止退出后重放。
 * 调用场景：板级门已关闭新普通准入的同一线程短临界区。
 * 关键约束：只改RAM待执行槽，不清仍在途活动的active参数，不开放域、不改参数代次或持久值。
 */
bool DeviceCommand_DiscardPendingForSafetyHandoverLocked(void)
{
    if (__get_PRIMASK() == 0U || __get_IPSR() != 0U ||
        SafetyOutputAccess_CheckOrdinaryAdmission() != SAFETY_OUTPUT_ACCESS_CLOSED) { return false; }
    g_deviceParams.command = CMD_NONE;
    DeviceCommandArguments_CapturePendingLocked(CMD_NONE);
    return true;
}
#endif

/**
 * @brief 原子判断是否存在能够切换当前流程的新命令。
 *
 * @details 调用场景：阻塞测量、传感器通信和电机等待循环的既有退出检查。
 * @note 关键约束：保持原自中断白名单和重复命令规则，只防止条件清零覆盖并发到达的新命令。
 *
 * @return true 表示当前 pending 命令满足切换条件，正在运行的可打断流程应退出；false 表示没有待执行命令，或待命令与当前命令重复且不在自打断白名单。
 */
bool HasEffectiveCommandSwitchRequest(void)
{
    CommandType pending_command;
    CommandType current_command;
    uint32_t primask = __get_PRIMASK();
    bool switch_requested = false;

#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
    /* 已知拒绝的17先由原入口回复，不能仅因原始帧到达便中断普通测量；不在临界区打印。 */
    SerialCommand_PrecheckInterfaceReady();
#endif
    __disable_irq();
    pending_command = g_deviceParams.command;
    current_command = g_measurement.device_status.current_command;
    if (
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
        /* 已实际受理或进入收容时旧流程让出；单纯收到17不能视为已接受。 */
        App_IsInterfaceLevelActive() != 0U ||
#endif
        SafetyOutputAccess_CheckOrdinaryAdmission() != SAFETY_OUTPUT_ACCESS_GRANTED) {
        /* 由已有退出检查返回，不制造新命令，也不把旧邮箱清成已结案。 */
        switch_requested = true;
    } else if (pending_command != CMD_NONE) {
        if ((current_command != CMD_NONE) &&
            (pending_command == current_command) &&
            !IsSelfInterruptibleCommand(current_command)) {
            g_deviceParams.command = CMD_NONE;
            if (((
                    (g_pending_command_arguments.valid != 0U)) ? ((
                    (g_pending_command_arguments.command == pending_command)) ? 1 : 0) : 0)) {
                g_pending_command_arguments.valid = 0U;
            }
        } else {
            switch_requested = true;
        }
    } else if ((((new_command_ready != 0U)) ? (((SerialCommand_DeferReadOnlyReadyLocked() == 0U)) ? 1 : 0) : 0)) {
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
        /* 拒绝回复期间新帧可能到达；只读再判，不消费控制帧，也不在临界区调用provider。 */
        switch_requested = (SerialCommand_InterfaceReadyMaySwitchOrdinary() == 1U);
#else
        switch_requested = true;
#endif
    } else { /* No action. */ }
    __set_PRIMASK(primask);
    return switch_requested;
}

/**
 * @brief 在已关闭中断的短临界区内，把匹配的 pending 参数提升为 active 参数。
 *
 * @param command 主循环即将执行的 CommandType 命令；只有与 pending 绑定命令一致时才提升参数快照。
 */
static void DeviceCommandArguments_ActivatePendingLocked(CommandType command)
{
    /* 按既有七字段顺序取枚举；表只读，保留原索引、读取顺序与临界区。 */
    static const DeviceCommandArgumentField field_order[DEVICE_COMMAND_ARG_COUNT] = {
        DEVICE_COMMAND_ARG_CALIBRATE_OIL_LEVEL,
        DEVICE_COMMAND_ARG_CALIBRATE_WATER_LEVEL,
        DEVICE_COMMAND_ARG_CALIBRATE_TANK_HEIGHT,
        DEVICE_COMMAND_ARG_SINGLE_POINT_MEASUREMENT_POSITION,
        DEVICE_COMMAND_ARG_SINGLE_POINT_MONITORING_POSITION,
        DEVICE_COMMAND_ARG_DENSITY_DISTRIBUTION_OIL_LEVEL,
        DEVICE_COMMAND_ARG_MOTOR_COMMAND_DISTANCE
    };
    uint32_t local_index;
    /* 先确认待办参数有效，再比较所属命令，保持易变状态的读取顺序。 */
    uint8_t pending_matches =(
        (((
             (g_pending_command_arguments.valid != 0U)) ? ((
             (g_pending_command_arguments.command == command)) ? 1 : 0) : 0)) != 0) ? 1U : 0U;

    g_active_command_arguments.command = command;
    g_active_command_arguments.valid = 1U;
    for (local_index = 0U; local_index < (uint32_t)DEVICE_COMMAND_ARG_COUNT; local_index++) {
        if (pending_matches != 0U) {
            g_active_command_arguments.values[local_index] =
                g_pending_command_arguments.values[local_index];
            g_active_command_arguments.generations[local_index] =
                g_pending_command_arguments.generations[local_index];
        } else {
            g_active_command_arguments.values[local_index] =
                DeviceCommandArguments_ReadGlobal(field_order[local_index]);
            g_active_command_arguments.generations[local_index] =
                g_command_argument_generations[local_index];
        }
    }
    if (pending_matches != 0U) {
        g_pending_command_arguments.valid = 0U;
    }
}

/**
 * @brief 原子取走一个待执行正式命令，并同步把其 pending 参数提升为 active 参数。
 *
 * @details 调用场景：主循环在原始串口命令分支之后、自动恢复分支之前调用。
 * @note 关键约束：命令读取、条件清零和参数提升位于同一短临界区；不消费其它命令的 pending 快照。
 *
 * @param command 命令输出指针；成功取队列时写入待执行 CommandType，队列为空时保持调用方原值。
 * @return true 表示已原子取走一项 pending 正式命令，并把对应 pending 参数提升为 active 参数；false 表示输出指针为空、普通准入已关闭或当前没有待执行命令。
 */
bool DeviceCommand_TakePending(CommandType *command)
{
    CommandType captured_command;
    uint32_t primask;

    if (command == NULL) {
        return false;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    if (SafetyOutputAccess_CheckOrdinaryAdmission() != SAFETY_OUTPUT_ACCESS_GRANTED) {
        __set_PRIMASK(primask);
        return false;
    }
    captured_command = g_deviceParams.command;
    if (captured_command == CMD_NONE) {
        __set_PRIMASK(primask);
        return false;
    }

    g_deviceParams.command = CMD_NONE;
    DeviceCommandArguments_ActivatePendingLocked(captured_command);
    g_measurement.device_status.current_command = captured_command;
    *command = captured_command;
    __set_PRIMASK(primask);
    return true;
}

/**
 * @brief 在调用方已关闭中断的最终仲裁区内准备正式命令或恢复重试候选。
 *
 * 调用场景：FaultRecovery_Poll 产生重试候选后，由主循环与恢复重试提交接口连续调用。
 *
 * @param retry_command FaultRecovery_Poll 返回的原恢复命令候选。
 * @param selected_command 返回最终选择；等待原始帧时为 CMD_NONE，正式命令或恢复候选返回对应命令。
 * @return true 表示选中了新的 pending 命令；false 时由 selected_command 区分继续自动重试或等待原始串口帧。
 * @note 关键约束：调用前必须关闭中断；pending 命令在此消费并发布，恢复候选只准备参数，最终 current_command 和重试计数由 CommitRetryDispatchLocked 同临界区提交。
 */
bool DeviceCommand_PrepareRecoveryExecutionLocked(CommandType retry_command,
                                                  CommandType *selected_command)
{
    CommandType pending_command;
    bool pending_selected = false;

    if (selected_command == NULL) {
        return false;
    }
    *selected_command = CMD_NONE;
    /*
     * 本接口只允许在主循环统一仲裁临界区内使用。若以后出现误调用，
     * 保持 CMD_NONE 返回，不能在未受保护的时序下消费 pending 命令。
     */
    if (__get_PRIMASK() == 0U) {
        return false;
    }
    if (SafetyOutputAccess_CheckOrdinaryAdmission() != SAFETY_OUTPUT_ACCESS_GRANTED) {
        return false;
    }
    if (new_command_ready != 0U) {
        return false;
    }
    pending_command = g_deviceParams.command;
    if (pending_command != CMD_NONE) {
        /* 正式命令优先：在当前临界区内同时消费命令、提升参数并发布执行状态。 */
        g_deviceParams.command = CMD_NONE;
        DeviceCommandArguments_ActivatePendingLocked(pending_command);
        *selected_command = pending_command;
        g_measurement.device_status.current_command = pending_command;
        pending_selected = true;
    } else {
        /*
         * 恢复重试复用原命令参数；这里只完成参数准备，不提前发布
         * current_command，避免后续提交被拒绝时留下“命令正在执行”的假状态。
         */
        if ((g_active_command_arguments.valid == 0U) ||
            (g_active_command_arguments.command != retry_command)) {
            DeviceCommandArguments_ActivatePendingLocked(retry_command);
        }
        *selected_command = retry_command;
    }
    return pending_selected;
}

/**
 * @brief 返回当前命令绑定的参数值；非命令上下文返回最新全局值。
 *
 * @details 调用场景：测量、标定和电机业务消费七个前置参数时。
 * @note 关键约束：只有 active 命令与 current_command 一致时才读取快照。
 *
 * @param field 待读取的命令参数字段枚举；必须小于 DEVICE_COMMAND_ARG_COUNT。
 * @return field 越界时返回 0；活动命令快照与 current_command 一致时返回冻结参数值，否则返回对应字段的最新全局参数值。
 */
uint32_t DeviceCommandArguments_Get(DeviceCommandArgumentField field)
{
    if (field >= DEVICE_COMMAND_ARG_COUNT) {
        return 0U;
    }
    if (((
            (g_active_command_arguments.valid != 0U)) ? ((
            (g_active_command_arguments.command ==
             g_measurement.device_status.current_command)) ? 1 : 0) : 0)) {
        return g_active_command_arguments.values[field];
    }
    return DeviceCommandArguments_ReadGlobal(field);
}

/**
 * @brief 消费一次性参数后仅在该字段未被后续写入时清零全局值。
 *
 * @details 调用场景：油位或水位标定完成后的原有清零位置。
 * @note 关键约束：后续同值写入也由逐字段代次识别，不能被当前命令收尾误清。
 *
 * @param field 待查询或显示的字段枚举值。该枚举指定七个 CPU2 命令前置参数之一，用于计算位掩码并消费对应确认状态。
 */
uint32_t DeviceCommandArguments_ClearIfUnchanged(DeviceCommandArgumentField field,
                                                   SafetyOutputAccessLease mutation)
{
    uint32_t primask;
    uint32_t result = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    uint8_t active_matches;

    if ((uint32_t)field >= (uint32_t)DEVICE_COMMAND_ARG_COUNT) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    /* 校验与本次参数/命令写入处于同一短临界区，所有分支统一恢复中断。 */
    if (DeviceParams_IsMutationActive(mutation)) {
        /* 仍在活动参数有效时才比较当前命令，不扩大临界区内的读取范围。 */
        active_matches =(
            (((
                 (g_active_command_arguments.valid != 0U)) ? ((
                 (g_active_command_arguments.command ==
                  g_measurement.device_status.current_command)) ? 1 : 0) : 0)) != 0) ? 1U : 0U;
        if (((
                (active_matches == 0U)) ? 1 : ((((
                (((
                     (g_command_argument_generations[field] ==
                                   g_active_command_arguments.generations[field])) ? ((
                     (DeviceCommandArguments_ReadGlobal(field) ==
                      g_active_command_arguments.values[field])) ? 1 : 0) : 0))) != 0)) ? 1 : 0))) {
            DeviceCommandArguments_WriteGlobal(field, 0U);
            g_command_argument_generations[field] += 1U;
        }
        result = (uint32_t)NO_ERROR;
    }
    __set_PRIMASK(primask);
    if (result != (uint32_t)NO_ERROR) {
        return result;
    }
    return (uint32_t)(DeviceParams_IsMutationActive(mutation) ? NO_ERROR : SYSTEM_CALL_CONDITION_ERROR);
}
#if !defined(__BYTE_ORDER__) || !defined(__ORDER_LITTLE_ENDIAN__) || \
    (__BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__)
#error "Legacy parameter enum projection requires a little-endian target"
#endif

/* 将历史参数的低位字节按目标枚举宽度投影，保留既有未知值分支。 */
static void copy_legacy_enum_value_bytes(uint8_t *bytes, size_t size, uint32_t raw)
{
    uint32_t remaining = raw;
    for (size_t i = 0U; i < size; ++i) {
        bytes[i] = (uint8_t)remaining;
        remaining >>= 8U;
    }
}

/**
 * @brief 将继电器报警输出枚举值转换成中文打印文本，便于现场调试查看。
 *
 * @param value 待转换为现场可读文字的枚举值。
 * @return 返回继电器报警输出枚举值转换成中文打印文本，便于现场调试查看对应的只读文本首地址；内容由当前输入或语言配置选择，调用方不得修改或释放。
 */
static const char * relay_operating_mode_str(uint32_t value)
{
    const char *qac_switch_result;

    RelayAlarmOperatingMode projected = RELAY_ALARM_OPERATING_DISABLED;
    copy_legacy_enum_value_bytes((uint8_t *)&projected, sizeof(projected), value);
    switch (projected) {
    case RELAY_ALARM_OPERATING_DISABLED:
        qac_switch_result = "禁用";
        break;
    case RELAY_ALARM_OPERATING_OUTPUT_PASSIVE:
        qac_switch_result = "普通输出";
        break;
    case RELAY_ALARM_OPERATING_OUTPUT_SIL:
        qac_switch_result = "安全输出";
        break;
    default:
        qac_switch_result = "未定义";
        break;
    }
    return qac_switch_result;
}

/**
 * @brief 返回继电器数字源枚举对应的中文名称。
 *
 * @param value 待转换为现场可读文字的枚举值。
 * @return 返回继电器数字源枚举对应的中文名称对应的只读文本首地址；内容由当前输入或语言配置选择，调用方不得修改或释放。
 */
static const char * relay_digital_source_str(uint32_t value)
{
    const char *qac_switch_result;

    RelayAlarmDigitalSource projected = RELAY_ALARM_DIGITAL_NONE;
    copy_legacy_enum_value_bytes((uint8_t *)&projected, sizeof(projected), value);
    switch (projected) {
    case RELAY_ALARM_DIGITAL_NONE:
        qac_switch_result = "无";
        break;
    case RELAY_ALARM_DIGITAL_H:
        qac_switch_result = "高报";
        break;
    case RELAY_ALARM_DIGITAL_HH:
        qac_switch_result = "高高报";
        break;
    case RELAY_ALARM_DIGITAL_H_OR_HH:
        qac_switch_result = "高报或高高报";
        break;
    case RELAY_ALARM_DIGITAL_L:
        qac_switch_result = "低报";
        break;
    case RELAY_ALARM_DIGITAL_LL:
        qac_switch_result = "低低报";
        break;
    case RELAY_ALARM_DIGITAL_L_OR_LL:
        qac_switch_result = "低报或低低报";
        break;
    case RELAY_ALARM_DIGITAL_ANY:
        qac_switch_result = "任意报警";
        break;
    default:
        qac_switch_result = "未定义";
        break;
    }
    return qac_switch_result;
}

/**
 * @brief 把继电器触点类型转换为调试打印文字。
 *
 * @param value 待转换为现场可读文字的枚举值。
 * @return 返回调试打印文字对应的只读文本首地址；内容由当前输入或语言配置选择，调用方不得修改或释放。
 */
static const char * relay_contact_type_str(uint32_t value)
{
    const char *qac_switch_result;

    RelayAlarmContactType projected = RELAY_ALARM_CONTACT_NORMALLY_OPEN;
    copy_legacy_enum_value_bytes((uint8_t *)&projected, sizeof(projected), value);
    switch (projected) {
    case RELAY_ALARM_CONTACT_NORMALLY_OPEN:
        qac_switch_result = "常开";
        break;
    case RELAY_ALARM_CONTACT_NORMALLY_CLOSED:
        qac_switch_result = "常闭";
        break;
    default:
        qac_switch_result = "未定义";
        break;
    }
    return qac_switch_result;
}

/**
 * @brief 把继电器报警模式转换为调试打印文字。
 *
 * @param value 本次报警门限判断使用的实时输入值。
 * @return 返回调试打印文字对应的只读文本首地址；内容由当前输入或语言配置选择，调用方不得修改或释放。
 */
static const char * relay_alarm_mode_str(uint32_t value)
{
    const char *qac_switch_result;

    RelayAlarmMode projected = RELAY_ALARM_MODE_OFF;
    copy_legacy_enum_value_bytes((uint8_t *)&projected, sizeof(projected), value);
    switch (projected) {
    case RELAY_ALARM_MODE_OFF:
        qac_switch_result = "关";
        break;
    case RELAY_ALARM_MODE_ON:
        qac_switch_result = "开";
        break;
    case RELAY_ALARM_MODE_LATCHING:
        qac_switch_result = "锁存";
        break;
    default:
        qac_switch_result = "未定义";
        break;
    }
    return qac_switch_result;
}

/**
 * @brief 返回继电器报警源枚举对应的中文名称。
 *
 * @param value 本次报警门限判断使用的实时输入值。
 * @return 返回继电器报警源枚举对应的中文名称对应的只读文本首地址；内容由当前输入或语言配置选择，调用方不得修改或释放。
 */
static const char * relay_alarm_source_str(uint32_t value)
{
    const char *qac_switch_result;

    RelayAlarmSource projected = RELAY_ALARM_SOURCE_TANK_LEVEL;
    copy_legacy_enum_value_bytes((uint8_t *)&projected, sizeof(projected), value);
    switch (projected) {
    case RELAY_ALARM_SOURCE_TANK_LEVEL:
        qac_switch_result = "储罐液位";
        break;
    case RELAY_ALARM_SOURCE_LIQUID_TEMP:
        qac_switch_result = "液相温度";
        break;
    case RELAY_ALARM_SOURCE_WATER_LEVEL:
        qac_switch_result = "水位";
        break;
    case RELAY_ALARM_SOURCE_DISPLACER_POS:
        qac_switch_result = "浮子位置";
        break;
    case RELAY_ALARM_SOURCE_SAFE_INTERFACE:
        qac_switch_result = "安全界位";
        break;
    case RELAY_ALARM_SOURCE_NONE:
        qac_switch_result = "无";
        break;
    default:
        qac_switch_result = "未定义";
        break;
    }
    return qac_switch_result;
}

/**
 * @brief 返回继电器错误动作枚举对应的中文名称。
 *
 * @param value 待转换为现场可读文字的枚举值。
 * @return 返回继电器错误动作枚举对应的中文名称对应的只读文本首地址；内容由当前输入或语言配置选择，调用方不得修改或释放。
 */
static const char * relay_error_value_str(uint32_t value)
{
    const char *qac_switch_result;

    RelayAlarmErrorValue projected = RELAY_ALARM_ERROR_NO_ALARM;
    copy_legacy_enum_value_bytes((uint8_t *)&projected, sizeof(projected), value);
    switch (projected) {
    case RELAY_ALARM_ERROR_NO_ALARM:
        qac_switch_result = "无报警";
        break;
    case RELAY_ALARM_ERROR_HH_H:
        qac_switch_result = "高高/高";
        break;
    case RELAY_ALARM_ERROR_H:
        qac_switch_result = "高";
        break;
    case RELAY_ALARM_ERROR_L:
        qac_switch_result = "低";
        break;
    case RELAY_ALARM_ERROR_LL_L:
        qac_switch_result = "低低/低";
        break;
    case RELAY_ALARM_ERROR_ALL_ALARMS:
        qac_switch_result = "全部报警";
        break;
    default:
        qac_switch_result = "未定义";
        break;
    }
    return qac_switch_result;
}

/**
 * @brief 将继电器清锁存命令转换成中文打印文本。
 *
 * @param value 本次报警门限判断使用的实时输入值。
 * @return 返回继电器清锁存命令转换成中文打印文本对应的只读文本首地址；内容由当前输入或语言配置选择，调用方不得修改或释放。
 */
static const char * relay_clear_alarm_str(uint32_t value)
{
    const char *qac_switch_result;

    switch (value) {
    /* 与无符号控制值保持原有数值匹配。 */ case (uint32_t)RELAY_ALARM_CLEAR_NO:
        qac_switch_result = "否";
        break;
    case (uint32_t)RELAY_ALARM_CLEAR_YES:
        qac_switch_result = "是";
        break;
    default:
        qac_switch_result = "未定义";
        break;
    }
    return qac_switch_result;
}
/**
 * @brief 将继电器报警阈值的 32 位原始位模式还原为单精度浮点数。
 *
 * @param raw 旧设备参数中继电器报警值的 IEEE 754 Float32 原始 32 位位模式。
 * @return 返回与 raw 的 32 位 IEEE 754 位模式完全一致的 float 数值；不执行缩放或范围修正。
 */
static float_t relay_alarm_raw_to_float(uint32_t raw)
{
    const uint32_t raw_bits = raw;
    float_t value;
    /* 按原始位转换 IEEE754 float，避免字段打印改变协议解释口径。 */
    (void)memcpy((uint8_t *)&value, (const uint8_t *)&raw_bits, sizeof(value));
    return value;
}

#ifndef DEVICE_PARAMS_SAVE_DEBOUNCE_MS
#define DEVICE_PARAMS_SAVE_DEBOUNCE_MS 100u /* 参数存储配置：设备 PARAMS 保存 DEBOUNCE 毫秒。 */
#endif
/* 主循环延后保存连续失败上限；到达3次后清待处理标志并保留存储故障码。 */
#define DEVICE_PARAMS_SAVE_DEFERRED_RETRY_LIMIT 3U

/* param_version和 magic 常量 */
#define DEVICE_PARAM_VERSION   (3u) /* 参数存储配置：设备 参数 版本。 */
#define DEVICE_PARAM_MAGIC     (0x4C54444Du)  /* 'LTDM' */
#define DENSITY_X100_PROTOCOL_VERSION (13u) /* 密度参数从协议13开始按 x100 存储。 */

/*
 * 持久化区域说明:
 *  - command 不参与掉电参数校验
 *  - 从 sensorType 起到 crc 前为持久化参数区
 */
#define DEVICE_PARAM_PERSIST_OFFSET   (offsetof(DeviceParameters, sensorType)) /* 参数结构中参与持久化校验的起始偏移。 */
#define DEVICE_PARAM_PERSIST_LEN      (offsetof(DeviceParameters, crc) - DEVICE_PARAM_PERSIST_OFFSET) /* 参数结构中参与持久化校验的字节长度。 */
/* 参数存储配置：设备 参数 持久化 起点。 */
/* 取得参数持久化字节区起点；保持原 offsetof 和只读字符访问，不改变 CRC 范围。 */
static inline const uint8_t *DEVICE_PARAM_PERSIST_START(const DeviceParameters *p)
{
    return &((const uint8_t *)p)[DEVICE_PARAM_PERSIST_OFFSET];
}

/**
 * @brief 把继电器浮点报警阈值转换为 32 位原始位模式。
 *
 * @param value 本次报警门限判断使用的实时输入值。
 * @return 返回转换后的 IEEE 754 单精度位模式或浮点值；转换保持原始 32 位，不进行数值缩放。
 */
static uint32_t relay_alarm_float_to_raw(float_t value)
{
    const float_t value_bits = value;
    uint32_t raw;
    /* 将继电器报警浮点阈值按 IEEE-754 Float32 原始位模式保存为 uint32_t，避免数值强转改变小数含义。 */
    (void)memcpy((uint8_t *)&raw, (const uint8_t *)&value_bits, sizeof(raw));
    return raw;
}

/* ========================= 参数存储逻辑 ========================= */

/**
 * @brief 根据持久化区计算crc（不含command和crc字段）。
 *
 * @param params 完整设备参数只读快照；包含版本、结构长度、测量与协议配置、AO、继电器以及 CRC 等持久字段，函数不会修改该快照。
 * @return 返回设备参数持久化区域按冻结范围计算的 CRC32，不包含运行命令和 crc 字段本身。
 */
static uint32_t device_param_crc(const DeviceParameters *params)
{
    const uint8_t *crc_base = DEVICE_PARAM_PERSIST_START(params);
    const uint32_t crc_size = (uint32_t)DEVICE_PARAM_PERSIST_LEN;
    return CRC32_HAL((const uint8_t *)crc_base, crc_size);
}

/**
 * @brief 清除四路继电器的瞬时锁存清除命令。
 *
 * @param params 待清除运行态瞬时命令的 DeviceParameters 可写对象；函数只把四路继电器 clear_alarm 字段复位，不修改其它持久配置。
 */
static void clear_relay_alarm_runtime_commands(DeviceParameters *params)
{
    for (uint32_t channel = 0U; channel < RELAY_ALARM_CHANNEL_COUNT; channel++) {
        params->relayAlarm[channel].clear_alarm = (uint32_t)RELAY_ALARM_CLEAR_NO;
    }
}
#define MOTOR_LOCAL_CIRC_MIN_001MM  (50000u)    /* 50.000mm，和motor_count_first_loop_circumference_mm模型下限保持一致 */
#define MOTOR_LOCAL_CIRC_MAX_001MM  (5000000u)  /* 5000.000mm，防止旧 reserved 脏值被当成有效周长 */
#define MOTOR_LOCAL_CIRC_FALLBACK_001MM (600000u) /* 默认 600.000mm，用于first_loop_circumference_mm本身也异常时兜底 */
#define ENCODER_WHEEL_CIRC_FALLBACK_001MM (95000u) /* 默认95.000mm；当前机械规格尚未定义可靠上下限。 */

/**
 * @brief 根据首圈周长生成电机本地周长默认值，并对旧参数脏值执行范围兜底。
 *
 * @return 返回由首圈周长换算并限制后的电机本地周长默认值，单位 0.001 mm。
 */
static uint32_t device_params_default_motor_local_circ_001mm(
    const DeviceParameters *params)
{
    uint32_t value = params->first_loop_circumference_mm * 100U;

    if ((value < MOTOR_LOCAL_CIRC_MIN_001MM) ||
        (value > MOTOR_LOCAL_CIRC_MAX_001MM)) {
        value = MOTOR_LOCAL_CIRC_FALLBACK_001MM;
    }
    return value;
}

/**
 * @brief 把旧参数存储中的无符号密度 x10 定点值迁移为当前 x100 定点值。
 *
 * 输入 0 保持为 0；其他值乘以 DENSITY_PARAM_MIGRATE_FACTOR，乘法超出 uint32_t 范围时饱和为 UINT32_MAX。
 *
 * @param raw 旧参数存储中的无符号密度 x10 定点值。
 * @return raw 为 0 时返回 0；可表示时返回 raw 乘以 10 的 x100 定点值，乘法溢出时返回 UINT32_MAX。
 * @note 该函数只执行倍率迁移，不解释具体密度字段的业务上下限。
 */
static uint32_t density_param_scale_x10_to_x100(uint32_t raw)
{
    if (raw == 0U) {
        return 0U;
    }
    if (raw > (0xFFFFFFFFUL / DENSITY_PARAM_MIGRATE_FACTOR)) {
        return 0xFFFFFFFFUL;
    }
    return raw * DENSITY_PARAM_MIGRATE_FACTOR;
}

/**
 * @brief 以旧基准值为中心将密度修正量从 x10 换算为 x100。
 *
 * @param raw 旧参数存储中的密度修正 x10 编码，以 DENSITY_CORRECTION_OLD_BASE_RAW 为零点。
 * @return 返回以当前修正零点为基准的 x100 编码；由旧 x10 编码换算后小于 0 时返回 0，超过 uint32_t 范围时返回 UINT32_MAX。
 */
static uint32_t density_correction_scale_x10_to_x100(uint32_t raw)
{
    int64_t delta = (int64_t)raw - (int64_t)DENSITY_CORRECTION_OLD_BASE_RAW;
    int64_t value = (int64_t)DENSITY_CORRECTION_BASE_RAW +
                    (delta * (int64_t)DENSITY_PARAM_MIGRATE_FACTOR);

    if (value < 0) {
        return 0U;
    }
    if (value > 0xFFFFFFFFLL) {
        return 0xFFFFFFFFUL;
    }
    return (uint32_t)value;
}

/**
 * @brief 当 protocolVersion 小于 13 时，将密度目标、阈值、滞回量和修正量从 x10 迁移为 x100。
 *
 * @return 1 表示旧协议密度参数已从 x10 迁移为 x100；无需迁移时返回 0。
 */
static int_fast32_t migrate_density_params_runtime(DeviceParameters *params)
{
    if (params->protocolVersion >= DENSITY_X100_PROTOCOL_VERSION) {
        return 0;
    }

    params->oilLevelDensity = density_param_scale_x10_to_x100(params->oilLevelDensity);
    params->oilLevelThreshold = density_param_scale_x10_to_x100(params->oilLevelThreshold);
    params->oilLevelHysteresisThreshold = density_param_scale_x10_to_x100(params->oilLevelHysteresisThreshold);
    params->densityCorrection = density_correction_scale_x10_to_x100(params->densityCorrection);
    return 1;
}
/**
 * @brief 用当前 CPU2 固件版本覆盖 FRAM 中的历史软件版本。
 *
 * @return 1 表示 FRAM 中的软件版本已更新为当前 CPU2 固件版本；原值一致时返回 0。
 */
static int_fast32_t apply_firmware_version_runtime(volatile DeviceParameters *params)
{
    if (params->softwareVersion == CPU2_APP_VERSION_U32) {
        return 0;
    }

    params->softwareVersion = CPU2_APP_VERSION_U32;
    return 1;
}
/**
 * @brief 协议版本固定由当前固件维护。
 *
 * 旧程序没有该语义，原reserved1位置默认为0；新程序统一写入当前协议，供CPU3判断共享数据能力。
 *
 * @return 1 表示 FRAM 中的协议版本已更新为当前固件版本；原值一致时返回 0。
 */
static int_fast32_t apply_protocol_version_runtime(volatile DeviceParameters *params)
{
    uint32_t old_protocol = params->protocolVersion;

    if (old_protocol == DEVICE_PROTOCOL_VERSION) {
        return 0;
    }

    if ((old_protocol < 10U) || (old_protocol > DEVICE_PROTOCOL_VERSION)) {
        params->bottom_encoder_correction_tank_height = 0U;
        params->fault_auto_recovery_retry_limit = FAULT_AUTO_RECOVERY_RETRY_DEFAULT;
    }

    if ((old_protocol < 14U) || (old_protocol > DEVICE_PROTOCOL_VERSION)) {
        params->si_profile_first_point = 5000U;
        params->si_profile_increment = 10000U;
        params->si_profile_dwell_time = 10U;
        params->si_profile_bottom_detect_interval = 1U;
    }

    if ((old_protocol < 25U) || (old_protocol > DEVICE_PROTOCOL_VERSION)) {
        /* 协议25首次赋予reserved3水位滞后时间语义，旧槽位不得直接作为有效秒数。 */
        params->water_level_hysteresis_time_s = 0U;
    }
    /* 协议36复用两个保留槽；历史值不能解释为已启用刷新，升级不清除其它现场参数。 */
    if ((old_protocol < 36U) || (old_protocol > DEVICE_PROTOCOL_VERSION)) {
        params->liquidLevelReferenceRefreshEnable = 0U;
        params->liquidLevelReferenceRefreshIntervalMin = 1440U;
    }
    /* 协议 47 才启用这两个槽。升级保留原罐高和校尺设置，旧保留值不能作为修正量。 */
    if ((old_protocol < 47U) || (old_protocol > DEVICE_PROTOCOL_VERSION)) {
        params->cableCoordinateOffset01mm = 0;
        params->oilLevelCorrection01mm = 0;
    }
    params->protocolVersion = DEVICE_PROTOCOL_VERSION;
    return 1;
}

/* 协议19及更早版本的AO原始布局，仅用于一次性FRAM迁移。 */
typedef struct {
    /* 第 19 版 AO 历史参数布局，仅用于升级迁移，字段偏移不得改变。 */
    uint32_t range_start_01mm; /* 历史量程起点 0.1 mm 定点值，单位为 0.1 mm；该字段保存已经缩放的整数定点值，换算物理量时只能应用一次缩放。 */
    uint32_t range_end_01mm; /* 历史量程终点 0.1 mm 定点值，单位为 0.1 mm；该字段保存已经缩放的整数定点值，换算物理量时只能应用一次缩放。 */
    uint32_t normal_current_start_mA_x100; /* 历史正常量程起点电流，单位为 0.01 mA；该字段保存已经缩放的整数定点值，换算物理量时只能应用一次缩放。 */
    uint32_t normal_current_end_mA_x100; /* 历史正常量程终点电流，单位为 0.01 mA；该字段保存已经缩放的整数定点值，换算物理量时只能应用一次缩放。 */
    uint32_t alarm_high_01mm; /* 历史高报警阈值 0.1 mm 定点值，单位为 0.1 mm；该字段保存已经缩放的整数定点值，换算物理量时只能应用一次缩放。 */
    uint32_t alarm_low_01mm; /* 历史低报警阈值 0.1 mm 定点值，单位为 0.1 mm；该字段保存已经缩放的整数定点值，换算物理量时只能应用一次缩放。 */
    uint32_t initial_current_mA_x100; /* 历史上电初始电流，单位为 0.01 mA；该字段保存已经缩放的整数定点值，换算物理量时只能应用一次缩放。 */
    uint32_t high_current_mA_x100; /* 历史高端电流，单位为 0.01 mA；该字段保存已经缩放的整数定点值，换算物理量时只能应用一次缩放。 */
    uint32_t low_current_mA_x100; /* 历史低端电流，单位为 0.01 mA；该字段保存已经缩放的整数定点值，换算物理量时只能应用一次缩放。 */
    uint32_t fault_current_mA_x100; /* 故障电流，单位为 0.01 mA；该字段保存已经缩放的整数定点值，换算物理量时只能应用一次缩放。 */
    uint32_t debug_current_mA_x100; /* 调试电流，单位为 0.01 mA；该字段保存已经缩放的整数定点值，换算物理量时只能应用一次缩放。 */
    uint32_t output_enable; /* 第 19 版参数中的 AO 输出使能值，仅用于迁移到当前工作模式。 */
    uint32_t reserved27; /* 第 19 版布局中的保留字，迁移时不得解释为当前参数。 */
} AoOutputLegacyV19;

/**
 * @brief 返回输出源允许的默认量程上限，单位0.1mm。
 *
 * @param params 用于取得主罐高和水罐高的设备参数快照；传入 NULL 时返回最小安全上限 1。
 * @param source AO 过程量来源；水位来源优先使用水罐高，其他来源使用主罐高。
 * @return 返回 AO 来源对应的正向量程上限，单位 0.1 mm；水位优先使用水罐高并回退主罐高，空指针或零高度返回 1，过大值饱和为 INT32_MAX。
 */
static int32_t ao_source_range_max_01mm(const volatile DeviceParameters *params,
                                        uint32_t source)
{
    uint32_t max_01mm;

    if (params == NULL) {
        return 1;
    }

    if (source == (uint32_t)AO_PROCESS_SOURCE_WATER_LEVEL) {
        max_01mm = params->water_tank_height;
        if (max_01mm == 0U) {
            max_01mm = params->tankHeight;
        }
    } else {
        max_01mm = params->tankHeight;
    }

    if (max_01mm == 0U) {
        max_01mm = 1U;
    }
    if (max_01mm > 0x7FFFFFFFUL) {
        max_01mm = 0x7FFFFFFFUL;
    }
    return (int32_t)max_01mm;
}

/**
 * @brief 为指定输出源装载0%和100%的默认量程。
 *
 * @param params 完整设备参数只读快照；包含版本、结构长度、测量与协议配置、AO、继电器以及 CRC 等持久字段，函数不会修改该快照。
 * @param config 可写 AO 输出配置对象；函数按职责填充默认值或当前快照，字段覆盖模式、来源、量程、电流修正、阻尼、故障动作、上电电流和仿真电流。
 */
static void ao_load_default_range(const volatile DeviceParameters *params,
                                  volatile AoOutputConfig *config)
{
    if (config == NULL) {
        return;
    }
    config->range_0_01mm = 0;
    config->range_100_01mm = ao_source_range_max_01mm(params, config->output_source);
}

/**
 * @brief 建立当前AO出厂配置，供恢复默认和旧协议迁移共用。
 *
 * @param params 完整设备参数只读快照；包含版本、结构长度、测量与协议配置、AO、继电器以及 CRC 等持久字段，函数不会修改该快照。
 * @param config 可写 AO 输出配置对象；函数按职责填充默认值或当前快照，字段覆盖模式、来源、量程、电流修正、阻尼、故障动作、上电电流和仿真电流。
 */
static void ao_load_default_config(const volatile DeviceParameters *params,
                                   volatile AoOutputConfig *config)
{
    if (config == NULL) {
        return;
    }

    *config = (AoOutputConfig){0};
    config->work_mode = (uint32_t)AO_WORK_MODE_DISABLED;
    config->current_mode = (uint32_t)AO_CURRENT_MODE_NE;
    config->output_source = (uint32_t)AO_PROCESS_SOURCE_TANK_LEVEL;
    config->current_correction_mA_x1000 = 0;
    config->fixed_current_mA_x100 = 400U;
    ao_load_default_range(params, config);
    config->damping_x10_s = 0U;
    config->fault_mode = (uint32_t)AO_FAULT_ACTION_OUTPUT_CURRENT;
    config->fault_current_mA_x100 = 2200U;
    config->error_level = 0U;
    config->power_on_current_mA_x100 = 400U;
    config->simulation_current_mA_x100 = 1200U;
}

/* FC10及装载检查共用的双端量程校验，允许现场约定的反向量程。 */
static bool ao_range_is_valid(const DeviceParameters *params, const AoOutputConfig *config)
{
    const int32_t maximum = ao_source_range_max_01mm(params, config->output_source);
    return (config->range_0_01mm >= 0) && (config->range_0_01mm <= maximum) &&
           (config->range_100_01mm >= 0) && (config->range_100_01mm <= maximum) &&
           (config->range_0_01mm != config->range_100_01mm);
}

/**
 * @brief 检查当前AO配置是否满足全部枚举、范围和量程约束。
 *
 * @param params 完整设备参数只读快照；包含版本、结构长度、测量与协议配置、AO、继电器以及 CRC 等持久字段，函数不会修改该快照。
 * @param config 只读 AO 输出配置；包含工作与电流模式、过程量来源、量程、修正、阻尼、故障动作、上电电流、定点输出和仿真电流等持久参数。
 * @return 1 表示参数指针有效，工作模式、电流模式、输出源、故障模式、各电流和阻尼范围，以及 0% 或 100% 量程边界和非等值约束全部通过；0 表示指针为空，或任一枚举、数值范围、量程上限或交叉约束无效。
 */
static int_fast32_t ao_config_is_valid(const DeviceParameters *params, const AoOutputConfig *config)
{
    if ((params == NULL) || (config == NULL)) {
        return 0;
    }
    if ((config->work_mode > (uint32_t)AO_WORK_MODE_SAFETY_OUTPUT) ||
        (config->current_mode > (uint32_t)AO_CURRENT_MODE_FIXED) ||
        (config->output_source > (uint32_t)AO_PROCESS_SOURCE_SAFE_INTERFACE) ||
        (config->current_correction_mA_x1000 < AO_CURRENT_CORRECTION_MIN_MA_X1000) ||
        (config->current_correction_mA_x1000 > AO_CURRENT_CORRECTION_MAX_MA_X1000) ||
        (config->fault_mode > (uint32_t)AO_FAULT_ACTION_HOLD_LAST_VALID) ||
        (config->error_level != 0U)) {
        return 0;
    }
    if ((config->fixed_current_mA_x100 < AO_FIXED_CURRENT_MIN_MA_X100) ||
        (config->fixed_current_mA_x100 > AO_FIXED_CURRENT_MAX_MA_X100) ||
        (config->fault_current_mA_x100 < AO_FAULT_CURRENT_MIN_MA_X100) ||
        (config->fault_current_mA_x100 > AO_FAULT_CURRENT_MAX_MA_X100) ||
        (config->power_on_current_mA_x100 < AO_POWER_ON_CURRENT_MIN_MA_X100) ||
        (config->power_on_current_mA_x100 > AO_POWER_ON_CURRENT_MAX_MA_X100) ||
        (config->simulation_current_mA_x100 < AO_SIMULATION_CURRENT_MIN_MA_X100) ||
        (config->simulation_current_mA_x100 > AO_SIMULATION_CURRENT_MAX_MA_X100) ||
        (config->damping_x10_s > AO_DAMPING_MAX_X10_S)) {
        return 0;
    }

    /* 安全模式固定取值源和报警行为；普通模式不能引用安全结果。 */
    if (config->work_mode == (uint32_t)AO_WORK_MODE_SAFETY_OUTPUT) {
        if (!AoOutputConfig_SafetySettingsValid(config)) {
            return 0;
        }
    } else if (config->work_mode != (uint32_t)AO_WORK_MODE_DISABLED &&
               config->output_source == (uint32_t)AO_PROCESS_SOURCE_SAFE_INTERFACE) {
        return 0;
    }
    return ao_range_is_valid(params, config) ? 1 : 0;
}

/**
 * @brief 将协议19及更早版本的AO字段迁移为当前配置，不清除其它现场参数。
 *
 * @return 1 表示检测到协议版本早于 20，旧 AO 字段已迁移为当前配置；0 表示协议版本已是 20 或更高，无需迁移，并不表示执行失败。
 */
static int_fast32_t migrate_ao_params_runtime(DeviceParameters *params)
{
    AoOutputLegacyV19 legacy;
    AoOutputConfig migrated;
    uint32_t old_protocol = params->protocolVersion;
    int32_t range_max_01mm;

    if (old_protocol >= 20U) {
        return 0;
    }

    (void)memcpy((uint8_t *)&legacy, (const uint8_t *)&params->ao_output, sizeof(legacy));
    ao_load_default_config(params, &migrated);
    if ((old_protocol >= 10U) && (legacy.output_enable != 0U)) {
        migrated.work_mode = (uint32_t)AO_WORK_MODE_CURRENT_OUTPUT;
    }

    range_max_01mm = ao_source_range_max_01mm(params,
                                              (uint32_t)AO_PROCESS_SOURCE_TANK_LEVEL);
    if ((old_protocol >= 11U) &&
        (legacy.range_start_01mm <= (uint32_t)range_max_01mm) &&
        (legacy.range_end_01mm <= (uint32_t)range_max_01mm) &&
        (legacy.range_start_01mm != legacy.range_end_01mm)) {
        migrated.range_0_01mm = (int32_t)legacy.range_start_01mm;
        migrated.range_100_01mm = (int32_t)legacy.range_end_01mm;
    }
    if ((legacy.initial_current_mA_x100 >= AO_INITIAL_CURRENT_MIN_MA_X100) &&
        (legacy.initial_current_mA_x100 <= AO_INITIAL_CURRENT_MAX_MA_X100)) {
        migrated.power_on_current_mA_x100 = legacy.initial_current_mA_x100;
    }
    if ((legacy.fault_current_mA_x100 >= AO_FAULT_CURRENT_MIN_MA_X100) &&
        (legacy.fault_current_mA_x100 <= AO_FAULT_CURRENT_MAX_MA_X100)) {
        migrated.fault_current_mA_x100 = legacy.fault_current_mA_x100;
    }
    if ((legacy.debug_current_mA_x100 >= AO_SIMULATION_CURRENT_MIN_MA_X100) &&
        (legacy.debug_current_mA_x100 <= AO_SIMULATION_CURRENT_MAX_MA_X100)) {
        migrated.simulation_current_mA_x100 = legacy.debug_current_mA_x100;
    }

    params->ao_output = migrated;
    return 1;
}

/* 旧版 AO 故障模式枚举，仅用于迁移历史参数到当前故障动作和故障电流配置。 */
typedef enum {
    /* 旧参数版本中的 AO 故障输出模式，仅供迁移。 */
    AO_LEGACY_FAULT_MINIMUM = 0U, /* 旧版故障模式：输出该电流制式的最小故障电流。 */
    AO_LEGACY_FAULT_MAXIMUM = 1U, /* 旧版故障模式：输出该电流制式的最大故障电流。 */
    AO_LEGACY_FAULT_LAST_VALID = 2U, /* 旧版故障模式：保持最近一次有效电流。 */
    AO_LEGACY_FAULT_ACTUAL_VALUE = 3U, /* 旧版故障模式：继续输出按实际过程量换算的电流。 */
    AO_LEGACY_FAULT_SET_VALUE = 4U /* 旧版故障模式：输出单独配置的故障设定电流。 */
} AoLegacyFaultMode;

/**
 * @brief 返回协议22及更早故障最小值/最大值对应的实际电流。
 *
 * @param current_mode 协议 22 及更早版本保存的 AO 电流模式，决定兼容故障上下边界。
 * @param maximum 边界选择标志；非 0 选择最大故障电流，0 选择最小故障电流。
 * @return 按 current_mode 和 maximum 返回旧协议故障边界，单位 0.01 mA：固定模式为 4.00/22.50 mA，美标模式为 3.50/22.00 mA，其他模式为
 *         3.50/22.60 mA。
 */
static uint32_t ao_legacy_fault_boundary_mA_x100(uint32_t current_mode, uint8_t maximum)
{
    uint32_t minimum = 350U;
    uint32_t maximum_value = 2260U;

    if (current_mode == (uint32_t)AO_CURRENT_MODE_FIXED) {
        minimum = 400U;
        maximum_value = 2250U;
    } else if (current_mode == (uint32_t)AO_CURRENT_MODE_US) {
        maximum_value = 2200U;
    } else { /* No action. */ }
    return (maximum != 0U) ? maximum_value : minimum;
}

/**
 * @brief 把协议20至22的五种故障模式迁移成协议23的两种故障动作。
 *
 * @details 调用场景：FRAM旧布局迁移完成后、AO严格归一化之前调用。
 * @note 关键约束：不改变13槽位结构；旧最小/最大值固化到故障电流，旧最近有效值迁移为保持动作。
 *
 * @return 1 表示旧故障模式、电流或保留字段已迁移为协议 23 运行态；无需修改时返回 0。
 */
static int_fast32_t migrate_ao_fault_action_runtime(DeviceParameters *params)
{
    AoOutputConfig *config = &params->ao_output;
    uint32_t old_protocol = params->protocolVersion;
    uint32_t old_action = config->fault_mode;
    uint32_t old_fault_current = config->fault_current_mA_x100;
    uint32_t old_reserved = config->error_level;

    if (old_protocol == DEVICE_PROTOCOL_VERSION) {
        return 0;
    }

    if (old_protocol < 20U) {
        /* 前一步旧布局迁移已按协议23默认语义重建AO配置。 */
        config->error_level = 0U;
    } else if (old_protocol <= 22U) {
        AoLegacyFaultMode projected = AO_LEGACY_FAULT_MINIMUM;
        uint8_t *const bytes = (uint8_t *)&projected;
        uint32_t remaining = old_action;
        for (size_t i = 0U; i < sizeof(projected); ++i) {
            bytes[i] = (uint8_t)remaining;
            remaining >>= 8U;
        }
        switch (projected) {
        case AO_LEGACY_FAULT_MINIMUM:
            config->fault_mode = (uint32_t)AO_FAULT_ACTION_OUTPUT_CURRENT;
            config->fault_current_mA_x100 =
                    ao_legacy_fault_boundary_mA_x100(config->current_mode, 0U);
            break;
        case AO_LEGACY_FAULT_MAXIMUM:
            config->fault_mode = (uint32_t)AO_FAULT_ACTION_OUTPUT_CURRENT;
            config->fault_current_mA_x100 =
                    ao_legacy_fault_boundary_mA_x100(config->current_mode, 1U);
            break;
        case AO_LEGACY_FAULT_LAST_VALID:
            config->fault_mode = (uint32_t)AO_FAULT_ACTION_HOLD_LAST_VALID;
            break;
        case AO_LEGACY_FAULT_ACTUAL_VALUE:
        case AO_LEGACY_FAULT_SET_VALUE:
        default:
            config->fault_mode = (uint32_t)AO_FAULT_ACTION_OUTPUT_CURRENT;
            break;
        }
        config->error_level = 0U;
    } else if (old_protocol <= DEVICE_PROTOCOL_VERSION) {
        /* 协议23及以后已使用当前两种故障动作，升级时只清理旧预留槽。 */
        config->error_level = 0U;
    } else {
        /* 新于当前固件的未知语义按安全默认动作收敛，剩余范围交给归一化处理。 */
        config->fault_mode = (uint32_t)AO_FAULT_ACTION_OUTPUT_CURRENT;
        config->error_level = 0U;
    }

    return ((config->fault_mode != old_action) ||
            (config->fault_current_mA_x100 != old_fault_current) ||
            (config->error_level != old_reserved)) ? 1 : 0;
}

/**
 * @brief 把协议26至32的AO电流修正倍率从x100迁移为协议33的x1000。
 *
 * @details 调用场景：旧AO布局和故障动作迁移完成后、AO严格归一化之前调用。
 * @note 关键约束：只改变第4个32位槽的数值倍率，不改变参数结构尺寸、字段偏移或CRC范围。
 *
 * @return 1 表示旧倍率、旧预留或未知新版本值已转换或归零；当前协议值无需修改时返回0。
 */
static int_fast32_t migrate_ao_current_correction_scale_runtime(DeviceParameters *params)
{
    AoOutputConfig *config = &params->ao_output;
    int32_t old_value = config->current_correction_mA_x1000;
    uint32_t old_protocol = params->protocolVersion;

    if (old_protocol == DEVICE_PROTOCOL_VERSION) {
        return 0;
    }
    if ((old_protocol >= 33U) && (old_protocol <= DEVICE_PROTOCOL_VERSION)) {
        /* 协议33起均使用x1000；升级到36必须保留34/35的现场电流修正值。 */
        return 0;
    }
    if ((old_protocol >= 26U) && (old_protocol <= 32U) &&
        (old_value >= -100) && (old_value <= 100)) {
        config->current_correction_mA_x1000 = old_value * 10;
    } else {
        /* 协议25及更早为预留槽，未知新版本也不得猜测倍率。 */
        config->current_correction_mA_x1000 = 0;
    }
    return (config->current_correction_mA_x1000 != old_value) ? 1 : 0;
}
/**
 * @brief 启动加载及普通输出标定时归一化AO配置；FC10使用候选校验规则。
 *
 * @return 1 表示至少一个 AO 字段已归一化；配置未修改时返回 0。
 */
static int_fast32_t normalize_ao_params_runtime(DeviceParameters *params)
{
    AoOutputConfig normalized = params->ao_output;
    AoOutputConfig defaults;
    int_fast32_t changed = 0;

    /* 协议44的安全参数原样保留给门禁复核。不能用缺省量程使异常配置看似合格。 */
    const uint32_t safety_mode_introduced_protocol = 44U;
    if (normalized.work_mode == (uint32_t)AO_WORK_MODE_SAFETY_OUTPUT &&
        params->protocolVersion >= safety_mode_introduced_protocol) {
        return 0;
    }
    ao_load_default_config(params, &defaults);
    if (normalized.work_mode > (uint32_t)AO_WORK_MODE_HART_SLAVE_OUTPUT) {
        normalized.work_mode = defaults.work_mode;
    }
    if (normalized.current_mode > (uint32_t)AO_CURRENT_MODE_FIXED) {
        normalized.current_mode = defaults.current_mode;
    }
    if (normalized.output_source > (uint32_t)AO_PROCESS_SOURCE_SAFE_INTERFACE) {
        normalized.output_source = defaults.output_source;
    }
    if ((normalized.current_correction_mA_x1000 < AO_CURRENT_CORRECTION_MIN_MA_X1000) ||
        (normalized.current_correction_mA_x1000 > AO_CURRENT_CORRECTION_MAX_MA_X1000)) {
        /* 协议语义迁移已经处理旧倍率和未知版本；此处只收敛越界的当前倍率值。 */
        normalized.current_correction_mA_x1000 = defaults.current_correction_mA_x1000;
    }
    if ((normalized.fixed_current_mA_x100 < AO_FIXED_CURRENT_MIN_MA_X100) ||
        (normalized.fixed_current_mA_x100 > AO_FIXED_CURRENT_MAX_MA_X100)) {
        normalized.fixed_current_mA_x100 = defaults.fixed_current_mA_x100;
    }
    if (normalized.damping_x10_s > AO_DAMPING_MAX_X10_S) {
        normalized.damping_x10_s = defaults.damping_x10_s;
    }
    if (normalized.fault_mode > (uint32_t)AO_FAULT_ACTION_HOLD_LAST_VALID) {
        normalized.fault_mode = defaults.fault_mode;
    }
    if ((normalized.fault_current_mA_x100 < AO_FAULT_CURRENT_MIN_MA_X100) ||
        (normalized.fault_current_mA_x100 > AO_FAULT_CURRENT_MAX_MA_X100)) {
        normalized.fault_current_mA_x100 = defaults.fault_current_mA_x100;
    }
    if (normalized.error_level != 0U) {
        normalized.error_level = 0U;
    }
    if ((normalized.power_on_current_mA_x100 < AO_POWER_ON_CURRENT_MIN_MA_X100) ||
        (normalized.power_on_current_mA_x100 > AO_POWER_ON_CURRENT_MAX_MA_X100)) {
        normalized.power_on_current_mA_x100 = defaults.power_on_current_mA_x100;
    }
    if ((normalized.simulation_current_mA_x100 < AO_SIMULATION_CURRENT_MIN_MA_X100) ||
        (normalized.simulation_current_mA_x100 > AO_SIMULATION_CURRENT_MAX_MA_X100)) {
        normalized.simulation_current_mA_x100 = defaults.simulation_current_mA_x100;
    }
    if (!ao_range_is_valid(params, &normalized)) {
        ao_load_default_range(params, &normalized);
    }
    /* 旧普通模式的安全来源保留给现场复核；运行只给报警目标，启动门禁拒绝。 */

    if (memcmp((const uint8_t *)&normalized, (const uint8_t *)&params->ao_output, sizeof(normalized)) != 0) {
        params->ao_output = normalized;
        changed = 1;
    }
    return changed;
}

/**
 * @brief 判断本次 FC10 写区间是否触及 AO 配置或仿真开关。
 *
 * @details 调用场景：候选 AO 参数校验前区分无关写入和 AO 字段写入。
 * @note 关键约束：任一 AO 寄存器被触及时都必须执行严格配置校验。
 *
 * @param start_addr 起始位置地址。
 * @param reg_count 本次 Modbus 写请求连续覆盖的保持寄存器数量。
 * @return 1 表示 reg_count 非 0，且 FC10 半开写区间与 AO 工作模式至仿真使能的配置块相交；0 表示写入数量为 0，或写区间完全位于 AO 配置块之外。
 */
static int_fast32_t ao_write_range_touches_config(uint16_t start_addr, uint16_t reg_count)
{
    uint32_t write_end = (uint32_t)start_addr + (uint32_t)reg_count;
    uint32_t ao_end = (uint32_t)HOLDREGISTER_AO_SIMULATION_ENABLE + REG_STRIDE;

    return ((reg_count != 0U) &&
           ((uint32_t)start_addr < ao_end) &&
           (write_end > (uint32_t)HOLDREGISTER_DEVICEPARAM_AO_WORK_MODE)) ? 1 : 0;
}

/**
 * @brief 对FC10候选配置执行源切换、非法旧量程回退和严格校验。
 *
 * @param current 本次 Modbus 写入前的设备参数快照，用于识别 AO 字段变化和保持未覆盖字段。
 * @param candidate 待校验或比较的候选值。该可写设备参数副本用于合并 AO 写入字段并保持未覆盖字段，确认后再提交。
 * @param start_addr 起始位置地址。
 * @param reg_count 本次待提交 AO 参数写请求覆盖的保持寄存器数量。
 * @return 0 表示 FC10 候选 AO 配置已完成源切换处理并通过严格校验；地址、范围或配置非法时返回 -1。
 */
int_fast32_t prepare_ao_params_for_write(const DeviceParameters *current,
                                DeviceParameters *candidate,
                                uint16_t start_addr,
                                uint16_t reg_count)
{
    int32_t current_range_max_01mm;
    int32_t candidate_range_max_01mm;
    int_fast32_t ao_write_touched;

    if ((current == NULL) || (candidate == NULL) || (reg_count == 0U)) {
        return -1;
    }
    ao_write_touched = ao_write_range_touches_config(start_addr, reg_count);
    const AoOutputConfig *previous = &current->ao_output;
    const AoOutputConfig *next = &candidate->ao_output;
    const bool safety = next->work_mode == (uint32_t)AO_WORK_MODE_SAFETY_OUTPUT;
    const bool range_pair_written = LtdModbus_RangeContains(start_addr, reg_count,
        (uint16_t)HOLDREGISTER_DEVICEPARAM_AO_RANGE_0_01MM, 2U * REG_STRIDE);
    const bool range_changed = (next->range_0_01mm != previous->range_0_01mm) ||
        (next->range_100_01mm != previous->range_100_01mm);
    const bool enter_safety = safety && (previous->work_mode != (uint32_t)AO_WORK_MODE_SAFETY_OUTPUT);
    const bool leave_safety_for_ordinary = !safety &&
        (next->work_mode != (uint32_t)AO_WORK_MODE_DISABLED) &&
        (next->output_source != (uint32_t)AO_PROCESS_SOURCE_SAFE_INTERFACE) &&
        ((previous->work_mode == (uint32_t)AO_WORK_MODE_SAFETY_OUTPUT) ||
         (previous->output_source == (uint32_t)AO_PROCESS_SOURCE_SAFE_INTERFACE));
    const uint16_t ao_config_count = (uint16_t)(HOLDREGISTER_AO_SIMULATION_ENABLE -
        HOLDREGISTER_DEVICEPARAM_AO_WORK_MODE);

    /* 明确禁用只修改工作模式，保留待修草稿，可退出错误安全配置。 */
    if ((start_addr == (uint16_t)HOLDREGISTER_DEVICEPARAM_AO_WORK_MODE) &&
        (reg_count == REG_STRIDE) && (next->work_mode == (uint32_t)AO_WORK_MODE_DISABLED)) {
        return 0;
    }
    /* 进入安全模式及改回普通源时，所有持久字段须来自同一笔FC10。 */
    if ((enter_safety || leave_safety_for_ordinary) &&
        !LtdModbus_RangeContains(start_addr, reg_count,
             (uint16_t)HOLDREGISTER_DEVICEPARAM_AO_WORK_MODE, ao_config_count)) {
        return -1;
    }
    if (safety && range_changed && !range_pair_written) {
        return -1;
    }
    if (next->output_source != previous->output_source) {
        /* 普通单写来源可沿用旧行为；同帧两个量程端点按实参校验。 */
        if (!range_pair_written) {
            ao_load_default_range(candidate, &candidate->ao_output);
        }
    } else {
        current_range_max_01mm = ao_source_range_max_01mm(current,
                                                          current->ao_output.output_source);
        candidate_range_max_01mm = ao_source_range_max_01mm(candidate,
                                                            candidate->ao_output.output_source);
        if (!safety && !range_pair_written && !range_changed &&
            (candidate_range_max_01mm != current_range_max_01mm) &&
            ((candidate->ao_output.range_0_01mm < 0) ||
             (candidate->ao_output.range_100_01mm < 0) ||
             (candidate->ao_output.range_0_01mm > candidate_range_max_01mm) ||
             (candidate->ao_output.range_100_01mm > candidate_range_max_01mm) ||
             (candidate->ao_output.range_0_01mm == candidate->ao_output.range_100_01mm))) {
            /* 单独改罐高且旧量程已非法时才成对回默认，保留仍有效的自定义量程。 */
            ao_load_default_range(candidate, &candidate->ao_output);
        }
        if (((
                (ao_write_touched == 0)) ? ((((
                ((
                    (candidate_range_max_01mm == current_range_max_01mm)) ? ((
                    (memcmp((const uint8_t *)&candidate->ao_output,
                            (const uint8_t *)&current->ao_output,
                            sizeof(candidate->ao_output)) == 0)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) {
            /*
             * 仅未触及 AO 且动态上限未变化时放行无关写入；
             * AO 同值写入仍执行严格校验，不能掩盖历史非法配置。
             */
            return 0;
        }
    }
    return (ao_config_is_valid(candidate, &candidate->ao_output) != 0) ? 0 : -1;
}

/*
 * 函数用途：把协议32至34曾使用的DM4类型15迁移为统一物理类型14。
 * 调用场景：FRAM局部候选完成校验后、通用参数归一化之前调用。
 * 关键约束：只修改既有sensorType槽位，不改变结构大小、参数版本或CRC范围。
 */
static int_fast32_t migrate_dm4_sensor_type_runtime(DeviceParameters *params)
{
    const uint32_t legacy_dm4_sensor_type = 15U;

    if (params->sensorType != legacy_dm4_sensor_type) {
        return 0;
    }
    params->sensorType = (uint32_t)DM4_SENSOR;
    return 1;
}

/**
 * @brief 修正新增参数的非法值。
 *
 * reserved6/reserved7 复用为position_count_mode和motor_count_first_loop_circumference_mm后，旧 FRAM 里可能残留任意非
 * 0 值。
 * 这里修正局部候选，并把是否修正返回给 load_device_params()，由加载流程决定是否写回 FRAM。
 *
 * @return 1 表示至少一个新增设备参数非法值已修正；全部合法时返回 0。
 */

static int_fast32_t normalize_device_params_runtime(DeviceParameters *params)
{
    int_fast32_t changed = 0;
    uint32_t relay_changed_mask;
    uint32_t relay_invalid_mask;

    /* 当前协议的损坏值保守恢复为关闭和默认周期，不允许短周期反复离面。 */
    if ((params->liquidLevelReferenceRefreshEnable > 1U) ||
        (params->liquidLevelReferenceRefreshIntervalMin < 60U) ||
        (params->liquidLevelReferenceRefreshIntervalMin > 10080U)) {
        params->liquidLevelReferenceRefreshEnable = 0U;
        params->liquidLevelReferenceRefreshIntervalMin = 1440U;
        changed = 1;
    }

    if ((params->position_count_mode != POSITION_COUNT_MODE_ENCODER) &&
        (params->position_count_mode != POSITION_COUNT_MODE_MOTOR)) {
        params->position_count_mode = POSITION_COUNT_MODE_ENCODER;
        changed = 1;
    }

    if (params->encoder_wheel_circumference_mm == 0U) {
        /* 零周长会同时破坏位置换算和20m/min动态门限，上电时恢复为既有出厂值。 */
        params->encoder_wheel_circumference_mm =
            ENCODER_WHEEL_CIRC_FALLBACK_001MM;
        changed = 1;
    }

    if ((params->position_source_auto_switch != POSITION_SOURCE_AUTO_SWITCH_DISABLE) &&
        (params->position_source_auto_switch != POSITION_SOURCE_AUTO_SWITCH_ENABLE)) {
        params->position_source_auto_switch = POSITION_SOURCE_AUTO_SWITCH_DISABLE;
        changed = 1;
    }

    if ((params->bottom_encoder_correction_enable != BOTTOM_ENCODER_CORRECTION_DISABLE) &&
        (params->bottom_encoder_correction_enable != BOTTOM_ENCODER_CORRECTION_ENABLE)) {
        params->bottom_encoder_correction_enable = BOTTOM_ENCODER_CORRECTION_DISABLE;
        changed = 1;
    }

    if (params->bottom_detect_mode > 1U) {
        params->bottom_detect_mode = 0U;
        changed = 1;
    }

    if ((params->motor_current < MOTOR_CURRENT_MIN) ||
        (params->motor_current > MOTOR_CURRENT_MAX)) {
        params->motor_current = MOTOR_CURRENT_DEFAULT;
        changed = 1;
    }

    if (normalize_ao_params_runtime(params) != 0) {
        changed = 1;
    }

    /* 自动恢复次数超过固件允许上限时恢复默认值并标记参数已归一化，后续由保存流程修复持久化记录。 */
    if (params->fault_auto_recovery_retry_limit > FAULT_AUTO_RECOVERY_RETRY_MAX) {
        params->fault_auto_recovery_retry_limit = FAULT_AUTO_RECOVERY_RETRY_DEFAULT;
        changed = 1;
    }

    if ((params->motor_count_first_loop_circumference_mm < MOTOR_LOCAL_CIRC_MIN_001MM) ||
        (params->motor_count_first_loop_circumference_mm > MOTOR_LOCAL_CIRC_MAX_001MM)) {
        params->motor_count_first_loop_circumference_mm =
            device_params_default_motor_local_circ_001mm(params);
        changed = 1;
    }

    /* 旧版本该位置为 reserved17，可能读到 0；这里补默认值，避免监测阈值过小。 */
    if (params->water_lag_cap_threshold == 0U) {
        params->water_lag_cap_threshold = 15000U;
        changed = 1;
    }

    /* Out-of-range old reserved22 values fall back to the new default: no bottom detect. */
    if (params->wartsila_bottom_detect_interval > 100U) {
        params->wartsila_bottom_detect_interval = 0U;
        changed = 1;
    }


    if (params->si_profile_first_point == 0U) {
        params->si_profile_first_point = 5000U;
        changed = 1;
    }
    if (params->water_level_hysteresis_time_s > 3600U) {
        params->water_level_hysteresis_time_s = 0U;
        changed = 1;
    }

    if (params->si_profile_increment == 0U) {
        params->si_profile_increment = 10000U;
        changed = 1;
    }
    if ((params->si_profile_dwell_time == 0U) ||
        (params->si_profile_dwell_time > 3600U)) {
        params->si_profile_dwell_time = 10U;
        changed = 1;
    }
    if ((params->si_profile_bottom_detect_interval == 0U) ||
        (params->si_profile_bottom_detect_interval > 1000U)) {
        params->si_profile_bottom_detect_interval = 1U;
        changed = 1;
    }
    relay_changed_mask = RelayAlarmConfig_Normalize(params, &relay_invalid_mask);
    if (relay_changed_mask != 0U) {
        changed = 1;
    }
    if (relay_invalid_mask != 0U) {
        /* 本文件提示输出仅供观察，不参与动作或故障判断。 */ (void)printf("[参数][上电][修复] 继电器非法配置已隔离 | 通道掩码=0x%02lX\r\n",
               (uint32_t)relay_invalid_mask);
    }

    return changed;
}

/*
 * 罐高和坐标修正量按同一份标定结果读取；可在中断或已有临界区内调用。
 * 该基准减去原始尺带长度，得到与物理罐高匹配的探头位置。
 */
int64_t DeviceParams_GetCableCoordinateHeight01mm(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const int64_t height =
        (int64_t)g_deviceParams.tankHeight - (int64_t)g_deviceParams.cableCoordinateOffset01mm;
    __set_PRIMASK(primask);
    return height;
}

/* 电机和板间缓存共用同一位置换算，防止有符号长度运算越界。 */
int32_t DeviceParams_PositionFromCableLength01mm(int32_t cable_length_01mm)
{
    const int64_t position = DeviceParams_GetCableCoordinateHeight01mm() - cable_length_01mm;
    if (position > INT32_MAX) {
        return INT32_MAX;
    }
    if (position < INT32_MIN) {
        return INT32_MIN;
    }
    return (int32_t)position;
}

/*
 * 在候选上修改罐高，沿用直接写参的普通继电器定值检查。
 * 安全 AO 在当前输出源上限变化时校验原端点，水罐高不影响安全界位量程。
 */
static uint32_t prepare_calibrated_tank_height(DeviceParameters *candidate,
                                               bool water_tank,
                                               uint32_t height_01mm)
{
    const uint32_t source = candidate->ao_output.output_source;
    const int32_t previous_maximum = ao_source_range_max_01mm(candidate, source);
    if (water_tank) {
        candidate->water_tank_height = height_01mm;
    } else {
        candidate->tankHeight = height_01mm;
    }

    const uint16_t height_register = water_tank ?
        HOLDREGISTER_DEVICEPARAM_WATER_TANK_HEIGHT : HOLDREGISTER_DEVICEPARAM_TANKHEIGHT;
    if (!RelayAlarmConfig_WriteCandidateIsValid(candidate, height_register, REG_STRIDE)) {
        const uint32_t affected_source = water_tank ?
            RELAY_ALARM_SOURCE_WATER_LEVEL : RELAY_ALARM_SOURCE_TANK_LEVEL;
        for (uint32_t channel = 0U; channel < RELAY_ALARM_CHANNEL_COUNT; ++channel) {
            const RelayAlarmConfig *config = &candidate->relayAlarm[channel];
            if ((config->operating_mode == RELAY_ALARM_OPERATING_OUTPUT_PASSIVE) &&
                (config->alarm_source == affected_source) &&
                !RelayAlarmConfig_IsValid(candidate, config)) {
                (void)printf("罐高标定拒绝：K%lu 普通报警定值与新罐高 %lu(0.1mm) 不匹配\r\n",
                    (unsigned long)(channel + 1U), (unsigned long)height_01mm);
                break;
            }
        }
        return (uint32_t)PARAM_RANGE_ERROR;
    }

    const int32_t maximum = ao_source_range_max_01mm(candidate, source);
    if ((candidate->ao_output.work_mode == (uint32_t)AO_WORK_MODE_SAFETY_OUTPUT) &&
        (maximum != previous_maximum) &&
        (ao_config_is_valid(candidate, &candidate->ao_output) == 0)) {
        (void)printf("罐高标定拒绝：安全AO配置校验未通过 | 量程0%%点=%ld | 量程100%%点=%ld | 允许范围=0..%ld (0.1mm)，端点须不同\r\n",
                     (long)candidate->ao_output.range_0_01mm,
                     (long)candidate->ao_output.range_100_01mm,
                     (long)maximum);
        return (uint32_t)PARAM_RANGE_ERROR;
    }
    return (uint32_t)NO_ERROR;
}

/* 实测罐高非零时，在同一次提交中更新液位罐高、标定记录和下次校尺基准。 */
static uint32_t apply_calibrated_height_in_mutation(SafetyOutputAccessLease mutation,
                                                    bool water_tank,
                                                    uint32_t height_01mm,
                                                    uint32_t measured_bottom_height_01mm)
{
    if (!DeviceParams_IsMutationActive(mutation)) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }

    DeviceParameters candidate = g_deviceParams;
    const uint32_t result = prepare_calibrated_tank_height(&candidate, water_tank, height_01mm);
    if (result != (uint32_t)NO_ERROR) {
        return result;
    }

    if (measured_bottom_height_01mm != 0U) {
        const int64_t target_cable_length =
            (int64_t)measured_bottom_height_01mm - (int64_t)(int32_t)candidate.liquid_sensor_distance_diff;
        if ((measured_bottom_height_01mm > (uint32_t)INT32_MAX) ||
            (height_01mm > (uint32_t)INT32_MAX) ||
            (target_cable_length < 0) || (target_cable_length > (int64_t)INT32_MAX)) {
            (void)printf("罐高标定拒绝：罐高或目标尺带超出位置范围\r\n");
            return (uint32_t)PARAM_RANGE_ERROR;
        }
        const uint32_t deviation = (measured_bottom_height_01mm >= height_01mm) ?
            (measured_bottom_height_01mm - height_01mm) : (height_01mm - measured_bottom_height_01mm);
        if ((candidate.maxTankHeightDeviation != 0U) &&
            (deviation > candidate.maxTankHeightDeviation)) {
            (void)printf("罐高标定拒绝：实测罐高=%lu，标定罐高=%lu，最大允许偏差=%lu (0.1mm)\r\n",
                (unsigned long)measured_bottom_height_01mm, (unsigned long)height_01mm,
                (unsigned long)candidate.maxTankHeightDeviation);
            return (uint32_t)PARAM_RANGE_ERROR;
        }
    }

    /* 普通输出和禁用沿用标定的旧量程归一化，安全输出保留原端点。 */
    const bool ao_changed =
        (candidate.ao_output.work_mode != (uint32_t)AO_WORK_MODE_SAFETY_OUTPUT) &&
        (normalize_ao_params_runtime(&candidate) != 0);
    if ((measured_bottom_height_01mm != 0U) && HasEffectiveCommandSwitchRequest()) {
        return (uint32_t)STATE_SWITCH;
    }
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (!DeviceParams_IsMutationActive(mutation)) {
        __set_PRIMASK(primask);
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }

    if (water_tank) {
        g_deviceParams.water_tank_height = candidate.water_tank_height;
    } else {
        g_deviceParams.tankHeight = candidate.tankHeight;
        if (measured_bottom_height_01mm != 0U) {
            g_deviceParams.initialTankHeight = measured_bottom_height_01mm;
            g_deviceParams.currentTankHeight = height_01mm;
            /* 立即统一位置换算，普通探底日后只把尺带校回这次可信实测坐标。 */
            g_deviceParams.bottom_encoder_correction_tank_height = measured_bottom_height_01mm;
            g_deviceParams.cableCoordinateOffset01mm =
                (int32_t)((int64_t)height_01mm - (int64_t)measured_bottom_height_01mm);
            g_measurement.height_measurement.current_real_height = measured_bottom_height_01mm;
        }
        g_measurement.debug_data.sensor_position =
            DeviceParams_PositionFromCableLength01mm(g_measurement.debug_data.cable_length);
    }
    if (ao_changed) {
        g_deviceParams.ao_output = candidate.ao_output;
        AoOutput_RequestConfigApply();
    }
    __set_PRIMASK(primask);
    return (uint32_t)NO_ERROR;
}

uint32_t DeviceParams_ApplyCalibratedTankHeightInMutation(SafetyOutputAccessLease mutation,
                                                        bool water_tank,
                                                        uint32_t height_01mm)
{
    return apply_calibrated_height_in_mutation(mutation, water_tank, height_01mm, 0U);
}

uint32_t DeviceParams_ApplyBottomCalibrationInMutation(SafetyOutputAccessLease mutation,
                                                      uint32_t measured_height_01mm,
                                                      uint32_t calibrated_height_01mm)
{
    if ((measured_height_01mm == 0U) || (calibrated_height_01mm == 0U)) {
        return (uint32_t)PARAM_RANGE_ERROR;
    }
    return apply_calibrated_height_in_mutation(mutation, false, calibrated_height_01mm,
                                               measured_height_01mm);
}

/* 单个参数存储槽的装载判定；区分有效记录、未初始化、结构/版本不兼容、CRC 错误和底层读写错误。 */
typedef enum {
    /* 参数双槽中单个槽位的装载校验结果。 */
    DEVICE_PARAM_SLOT_VALID = 0, /* 槽位记录的魔术字、版本、长度和 CRC 均有效。 */
    DEVICE_PARAM_SLOT_UNINITIALIZED, /* 槽位为空白或尚未写入有效魔术字。 */
    DEVICE_PARAM_SLOT_SIZE_MISMATCH, /* 槽位记录的结构长度与当前固件不一致。 */
    DEVICE_PARAM_SLOT_VERSION_MISMATCH, /* 槽位记录版本不受当前迁移逻辑支持。 */
    DEVICE_PARAM_SLOT_CRC_ERROR, /* 槽位记录 CRC 校验失败。 */
    DEVICE_PARAM_SLOT_BUSY, /* FRAM 已被紧急保存或另一个事务占用，应稍后重试。 */
    DEVICE_PARAM_SLOT_IO_ERROR /* 读取槽位时底层 FRAM 操作失败。 */
} DeviceParamSlotLoadResult;

/* reload 修复必须先写非源槽，只有新镜像验证成功后才允许更新原始有效源槽。 */
typedef enum {
    DEVICE_PARAM_SOURCE_NONE = 0,
    DEVICE_PARAM_SOURCE_A,
    DEVICE_PARAM_SOURCE_B
} DeviceParamSourceSlot;

typedef struct {
    DeviceParamSourceSlot first;
    DeviceParamSourceSlot second;
    bool allow_second_after_first_failure;
} DeviceParamWritePlan;

/*
 * 函数用途：为两个都不匹配目标的参数槽生成保留旧有效镜像的写入顺序。
 * 调用场景：普通保存和reload确认共用；调用方仍负责逐槽写后完整读回。
 * 关键约束：明确源槽或唯一旧有效槽必须最后写；存在任何旧有效槽时第一槽失败后禁止触碰第二槽。
 */
static DeviceParamWritePlan device_params_build_write_plan(
    DeviceParamSourceSlot protected_source,
    int_fast32_t slot_a_valid,
    int_fast32_t slot_b_valid)
{
    DeviceParamWritePlan plan;

    if ((protected_source == DEVICE_PARAM_SOURCE_A) ||
        ((protected_source == DEVICE_PARAM_SOURCE_NONE) &&
         (slot_a_valid != 0) && (slot_b_valid == 0))) {
        plan.first = DEVICE_PARAM_SOURCE_B;
        plan.second = DEVICE_PARAM_SOURCE_A;
    } else {
        plan.first = DEVICE_PARAM_SOURCE_A;
        plan.second = DEVICE_PARAM_SOURCE_B;
    }
    plan.allow_second_after_first_failure =
        ((protected_source == DEVICE_PARAM_SOURCE_NONE) &&
         (slot_a_valid == 0) && (slot_b_valid == 0));
    return plan;
}

/*
 * 函数用途：判断普通保存是否必须保留两个当前均无法确认有效性的槽。
 * 调用场景：A/B 初始读取完成、任何写入开始之前。
 * 关键约束：只有无明确reload源、两槽均未确认有效且至少一槽因BUSY或I/O故障状态未知时返回true；确定损坏的双槽允许重建。
 */
static bool device_params_should_preserve_unknown_slots(
    DeviceParamSourceSlot protected_source,
    int_fast32_t slot_a_valid,
    int_fast32_t slot_b_valid,
    DeviceParamSlotLoadResult slot_a_result,
    DeviceParamSlotLoadResult slot_b_result)
{
    return ((protected_source == DEVICE_PARAM_SOURCE_NONE) &&
            (slot_a_valid == 0) && (slot_b_valid == 0) &&
            ((slot_a_result == DEVICE_PARAM_SLOT_BUSY) ||
             (slot_a_result == DEVICE_PARAM_SLOT_IO_ERROR) ||
             (slot_b_result == DEVICE_PARAM_SLOT_BUSY) ||
             (slot_b_result == DEVICE_PARAM_SLOT_IO_ERROR)));
}

/**
 * @brief 读取并校验一个 FRAM 参数槽的魔术字、结构大小、版本和 CRC。
 *
 * 1. 统一对 FRAM 槽位做 magic/version/CRC 校验；同时额外核对结构大小，只有全部通过时才把槽位镜像视为有效参数。
 * 2. verbose=0 时用于静默判重，避免因为每次保存前判重而打大量日志。
 * 3. verbose=1 时用于正常加载诊断，保留详细失败原因。详细原因覆盖 FRAM 读取、结构字段和 CRC 各个校验阶段。
 *
 * @param base_addr 基址地址。
 * @param out 参数槽镜像输出对象；仅当 FRAM 读取和魔术字、大小、版本、CRC 校验全部通过时可作为有效参数使用。
 * @param slot_name 用于诊断日志的 FRAM 参数槽名称，例如 A 槽或 B 槽。
 * @param verbose true 表示输出调试过程日志，false 表示静默执行。
 * @return 返回参数槽校验结果；DEVICE_PARAM_SLOT_VALID 表示镜像可用，其他值分别表示未初始化、结构大小不匹配、版本不匹配、CRC 错误或 FRAM 读取失败。
 */
static DeviceParamSlotLoadResult load_device_params_from_slot_impl(uint32_t base_addr,
                                                                   DeviceParameters *out,
                                                                   const char *slot_name,
                                                                   int_fast32_t verbose)
{
    DeviceParameters temp;
    FRAM_Status fram_status;
    char detail[128];

    fram_status = FRAM_Read((uint8_t *)&temp,
                            base_addr,
                            sizeof(DeviceParameters));
    if (fram_status == FRAM_STATUS_BUSY) {
        return DEVICE_PARAM_SLOT_BUSY;
    }
    if (fram_status != FRAM_STATUS_OK) {
        if (verbose != 0) {
            (void)printf("参数[%s]FRAM读取失败\r\n", slot_name);
        }
        return DEVICE_PARAM_SLOT_IO_ERROR;
    }

    if (temp.magic != DEVICE_PARAM_MAGIC)
    {
        if (verbose != 0) {
            (void)printf("参数[%s]魔术字不匹配: 0x%08lX\r\n", slot_name, (uint32_t)temp.magic);
        }
        if (verbose != 0) {
            (void)snprintf(detail, sizeof(detail),
                     "分区：%s,魔术字：0x%08lX,期望：0x%08lX",
                     slot_name,
                     (uint32_t)temp.magic,
                     (uint32_t)DEVICE_PARAM_MAGIC);
            ErrorLog_WarnDetail(ERROR_LOG_MODULE_PARAM,
                                ERROR_LOG_OP_PARAM_VALIDATE,
                                ERROR_LOG_REASON_PARAM_MAGIC,
                                ERROR_LOG_ACTION_CONTINUE,
                                detail);
        }
        return DEVICE_PARAM_SLOT_UNINITIALIZED;
    }

    if (temp.struct_size != sizeof(DeviceParameters))
    {
        if (verbose != 0) {
            (void)printf("参数[%s]结构体大小不匹配: FRAM=%lu, 当前：%lu\r\n",
                   slot_name,
                   (uint32_t)temp.struct_size,
                   (uint32_t)sizeof(DeviceParameters));
        }
        if (verbose != 0) {
            (void)snprintf(detail, sizeof(detail),
                     "分区：%s,FRAM大小：%lu,当前大小：%lu",
                     slot_name,
                     (uint32_t)temp.struct_size,
                     (uint32_t)sizeof(DeviceParameters));
            ErrorLog_WarnDetail(ERROR_LOG_MODULE_PARAM,
                                ERROR_LOG_OP_PARAM_VALIDATE,
                                ERROR_LOG_REASON_PARAM_SIZE,
                                ERROR_LOG_ACTION_CONTINUE,
                                detail);
        }
        return DEVICE_PARAM_SLOT_SIZE_MISMATCH;
    }

    if (temp.param_version != DEVICE_PARAM_VERSION)
    {
        if (verbose != 0) {
            (void)printf("参数[%s]版本不匹配: FRAM=%lu, 当前：%lu\r\n",
                   slot_name,
                   (uint32_t)temp.param_version,
                   (uint32_t)DEVICE_PARAM_VERSION);
        }
        if (verbose != 0) {
            (void)snprintf(detail, sizeof(detail),
                     "分区：%s,FRAM版本：%lu,当前版本：%lu",
                     slot_name,
                     (uint32_t)temp.param_version,
                     (uint32_t)DEVICE_PARAM_VERSION);
            ErrorLog_WarnDetail(ERROR_LOG_MODULE_PARAM,
                                ERROR_LOG_OP_PARAM_VALIDATE,
                                ERROR_LOG_REASON_PARAM_VERSION,
                                ERROR_LOG_ACTION_CONTINUE,
                                detail);
        }
        return DEVICE_PARAM_SLOT_VERSION_MISMATCH;
    }

    {
        const uint32_t calc_crc = device_param_crc(&temp);
        if (calc_crc != temp.crc)
        {
            if (verbose != 0) {
                (void)printf("参数[%s] CRC不匹配: 计算=0x%08lX, FRAM=0x%08lX\r\n",
                       slot_name,
                       (uint32_t)calc_crc,
                       (uint32_t)temp.crc);
            }
            if (verbose != 0) {
                (void)snprintf(detail, sizeof(detail),
                         "分区：%s,计算CRC：0x%08lX,FRAMCRC：0x%08lX",
                         slot_name,
                         (uint32_t)calc_crc,
                         (uint32_t)temp.crc);
                ErrorLog_WarnDetail(ERROR_LOG_MODULE_PARAM,
                                    ERROR_LOG_OP_PARAM_VALIDATE,
                                    ERROR_LOG_REASON_PARAM_CRC,
                                    ERROR_LOG_ACTION_CONTINUE,
                                    detail);
            }
            return DEVICE_PARAM_SLOT_CRC_ERROR;
        }
    }

    *out = temp;
    return DEVICE_PARAM_SLOT_VALID;
}

/**
 * @brief 两个参数分区均不可用时，优先返回能够直接定位的校验原因。
 *
 * @param slot_a_result 槽位结果。
 * @param slot_b_result 槽位结果。
 * @return 返回两个 FRAM 参数槽共同失败时最具定位价值的整机错误码，优先区分 CRC、结构大小、版本、未初始化和介质访问失败。
 */
static uint32_t device_param_error_from_slot_results(DeviceParamSlotLoadResult slot_a_result,
                                                     DeviceParamSlotLoadResult slot_b_result)
{
    if ((slot_a_result == DEVICE_PARAM_SLOT_CRC_ERROR) ||
        (slot_b_result == DEVICE_PARAM_SLOT_CRC_ERROR)) {
        return (uint32_t)PARAM_CRC_ERROR;
    }

    if ((slot_a_result == DEVICE_PARAM_SLOT_SIZE_MISMATCH) ||
        (slot_b_result == DEVICE_PARAM_SLOT_SIZE_MISMATCH)) {
        return (uint32_t)PARAM_STORAGE_SIZE_MISMATCH;
    }

    if ((slot_a_result == DEVICE_PARAM_SLOT_VERSION_MISMATCH) ||
        (slot_b_result == DEVICE_PARAM_SLOT_VERSION_MISMATCH)) {
        return (uint32_t)PARAM_STORAGE_VERSION_MISMATCH;
    }

    if ((slot_a_result == DEVICE_PARAM_SLOT_UNINITIALIZED) &&
        (slot_b_result == DEVICE_PARAM_SLOT_UNINITIALIZED)) {
        return (uint32_t)PARAM_UNINITIALIZED;
    }

    return (uint32_t)PARAM_EEPROM_FAIL;
}

/* 一次保存尝试锁存的代次和实际持久化结果。 */
typedef struct {
    uint32_t generation;
    uint32_t persisted_crc;
    uint32_t oil_level_frequency_hz;
    uint32_t oil_level_hysteresis_threshold_hz_x10;
    uint32_t max_motor_speed_m_min_x100;
    uint32_t tank_height_01mm;
    uint32_t blind_zone_01mm;
    uint32_t source_integrity_crc32c;
    uint32_t source_integrity_crc32c_inverse;
    uint8_t redundancy_ok;
    uint8_t generation_exhausted;
    uint8_t publish_ordinary_update;
    uint8_t attempt_started;
    SafetyOutputSourceValues output;
} DeviceParamSaveOutcome;

/*
 * 函数用途：从本次已锁存的持久化镜像复制 AO 和四路继电器原始配置值。
 * 调用场景：保存镜像清除瞬时继电器命令后，封印本次安全参数源之前。
 * 关键约束：只读取独立镜像，不补读运行参数，不转换浮点位或裁决安全准入。
 */
static void device_params_capture_output_source_values(
    const DeviceParameters *params,
    SafetyOutputSourceValues *out_output)
{
    uint32_t channel;

    _Static_assert(RELAY_ALARM_CHANNEL_COUNT == SAFETY_CONFIG_OUTPUT_RELAY_COUNT,
                   "safety output relay count mismatch");
    out_output->ao.work_mode = params->ao_output.work_mode;
    out_output->ao.current_mode = params->ao_output.current_mode;
    out_output->ao.output_source = params->ao_output.output_source;
    out_output->ao.current_correction_mA_x1000 =
        params->ao_output.current_correction_mA_x1000;
    out_output->ao.fixed_current_mA_x100 = params->ao_output.fixed_current_mA_x100;
    out_output->ao.range_0_01mm = params->ao_output.range_0_01mm;
    out_output->ao.range_100_01mm = params->ao_output.range_100_01mm;
    out_output->ao.damping_x10_s = params->ao_output.damping_x10_s;
    out_output->ao.fault_mode = params->ao_output.fault_mode;
    out_output->ao.fault_current_mA_x100 = params->ao_output.fault_current_mA_x100;
    out_output->ao.error_level = params->ao_output.error_level;
    out_output->ao.power_on_current_mA_x100 =
        params->ao_output.power_on_current_mA_x100;
    out_output->ao.simulation_current_mA_x100 =
        params->ao_output.simulation_current_mA_x100;

    for (channel = 0U; channel < SAFETY_CONFIG_OUTPUT_RELAY_COUNT; channel++) {
        out_output->relay[channel].operating_mode =
            params->relayAlarm[channel].operating_mode;
        out_output->relay[channel].digital_source =
            params->relayAlarm[channel].digital_source;
        out_output->relay[channel].contact_type =
            params->relayAlarm[channel].contact_type;
        out_output->relay[channel].alarm_mode =
            params->relayAlarm[channel].alarm_mode;
        out_output->relay[channel].error_value =
            params->relayAlarm[channel].error_value;
        out_output->relay[channel].alarm_source =
            params->relayAlarm[channel].alarm_source;
        out_output->relay[channel].HH_alarm_value =
            params->relayAlarm[channel].HH_alarm_value;
        out_output->relay[channel].H_alarm_value =
            params->relayAlarm[channel].H_alarm_value;
        out_output->relay[channel].L_alarm_value =
            params->relayAlarm[channel].L_alarm_value;
        out_output->relay[channel].LL_alarm_value =
            params->relayAlarm[channel].LL_alarm_value;
        out_output->relay[channel].alarm_hysteresis =
            params->relayAlarm[channel].alarm_hysteresis;
        out_output->relay[channel].damping_factor =
            params->relayAlarm[channel].damping_factor;
        out_output->relay[channel].clear_alarm =
            params->relayAlarm[channel].clear_alarm;
    }
}

/*
 * 函数用途：在写后校验得出最终冗余结果后封印本次安全参数源。
 * 调用场景：同值双槽确认或至少一槽新镜像写后验证成功时。
 * 关键约束：封印绑定请求/完成代次、持久化 CRC、双槽健康和代次耗尽状态。
 */
static void device_params_seal_save_outcome(DeviceParamSaveOutcome *outcome)
{
    SafetyConfigSourceIntegrityPayload integrity_payload;

    integrity_payload.oil_level_frequency_hz =
        outcome->oil_level_frequency_hz;
    integrity_payload.oil_level_hysteresis_threshold_hz_x10 =
        outcome->oil_level_hysteresis_threshold_hz_x10;
    integrity_payload.max_motor_speed_m_min_x100 =
        outcome->max_motor_speed_m_min_x100;
    integrity_payload.tank_height_01mm = outcome->tank_height_01mm;
    integrity_payload.blind_zone_01mm = outcome->blind_zone_01mm;
    integrity_payload.requested_generation = outcome->generation;
    integrity_payload.completed_generation = outcome->generation;
    integrity_payload.persisted_crc = outcome->persisted_crc;
    integrity_payload.redundancy_ok =
        (uint32_t)outcome->redundancy_ok;
    integrity_payload.generation_exhausted =
        (uint32_t)outcome->generation_exhausted;
    integrity_payload.output = outcome->output;
    outcome->source_integrity_crc32c =
        SafetyConfigSourceIntegrity_Calculate(&integrity_payload);
    outcome->source_integrity_crc32c_inverse =
        ~outcome->source_integrity_crc32c;
}

/**
 * @brief 把当前内存里的 g_deviceParams 整理成“准备写入 FRAM 的完整镜像”。
 *
 * 这一步会顺手补齐 version/size/magic/crc，保证后面的“判断是否需要保存”与“真正写入的内容”完全一致。
 *
 * @param out 准备写入 FRAM 的完整 DeviceParameters 输出镜像；函数从当前运行参数复制并补齐版本、长度和 CRC 字段。
 * @param outcome 与参数镜像在同一临界区锁存的请求代次及安全参数源字段。
 * @return true 表示取得本次保存尝试所有权并完成镜像锁存；false 表示已有保存尝试在途。
 */
static bool build_saved_device_params(DeviceParameters *out,
                                      DeviceParamSaveOutcome *outcome)
{
    uint32_t primask;

    (void)apply_firmware_version_runtime(&g_deviceParams);
    (void)apply_protocol_version_runtime(&g_deviceParams);

    primask = __get_PRIMASK();
    __disable_irq();
    if (g_device_params_save_attempt_in_progress != 0U) {
        __set_PRIMASK(primask);
        return false;
    }
    g_device_params_save_attempt_in_progress = 1U;
    g_device_params_save_request_during_attempt = 0U;
    *out = g_deviceParams;
    outcome->generation = g_device_params_save_requested_generation;
    outcome->generation_exhausted =
        g_device_params_save_generation_exhausted;
    outcome->attempt_started = 1U;
    __set_PRIMASK(primask);

    clear_relay_alarm_runtime_commands(out);
    out->param_version = DEVICE_PARAM_VERSION;
    out->struct_size   = (uint32_t)sizeof(DeviceParameters);
    out->magic         = DEVICE_PARAM_MAGIC;
    out->crc           = device_param_crc(out);
    outcome->persisted_crc = out->crc;
    outcome->oil_level_frequency_hz = out->oilLevelFrequency;
    outcome->oil_level_hysteresis_threshold_hz_x10 = out->oilLevelHysteresisThreshold;
    outcome->max_motor_speed_m_min_x100 = out->max_motor_speed;
    outcome->tank_height_01mm = out->tankHeight;
    outcome->blind_zone_01mm = out->blindZone;
    device_params_capture_output_source_values(out, &outcome->output);
    return true;
}

void DeviceParams_GetSaveSnapshot(DeviceParameterSaveSnapshot *out)
{
    const uint32_t primask = __get_PRIMASK();
    DeviceParameterSaveSnapshot current = {0};

    __disable_irq();
    current.requested_generation = g_device_params_save_requested_generation;
    current.completed_generation = g_device_params_save_completed_generation;
    current.pending = (g_device_params_save_pending != 0U) ||
        (g_device_params_save_attempt_in_progress != 0U) ||
        (g_device_params_reload_in_progress != 0U) ||
        (g_device_params_factory_restore_in_progress != 0U);
    current.verified = !current.pending &&
        (g_device_params_save_generation_exhausted == 0U) &&
        (current.requested_generation != 0U) &&
        (current.requested_generation == current.completed_generation) &&
        (g_device_params_last_save_ok != 0U) && (g_device_params_redundancy_ok != 0U);
    current.failed = (g_device_params_save_generation_exhausted != 0U) ||
        (!current.pending && !current.verified && (current.requested_generation != 0U));
    __set_PRIMASK(primask);
    *out = current;
}

/*
 * 函数用途：按保存开始时锁存的代次发布一次保存尝试结果。
 * 调用场景：同步保存、延迟保存和启动双槽修复完成后调用。
 * 关键约束：旧代次或锁存后到达的新请求不得被清除；同步保存不得丢失既有延迟任务。
 *           普通完成通知不依赖安全双槽健康；安全资格仍由独立健康字段判定。
 *           存储 BUSY 不消耗确定失败重试预算，保持待处理直到资源恢复。
 */
static void device_params_finalize_save_attempt(const DeviceParamSaveOutcome *outcome,
                                                bool save_ok,
                                                bool storage_busy,
                                                bool retry_on_failure,
                                                bool preserve_deferred_on_incomplete)
{
    SafetyConfigSourceSnapshot safety_source;
    uint32_t primask;
    uint32_t retry_tick = 0U;
    bool current_attempt;
    bool ordinary_update_ready = false;

    if ((outcome == NULL) || (outcome->attempt_started != 1U)) {
        return;
    }
    if ((!save_ok) && retry_on_failure) {
        retry_tick = HAL_GetTick();
    }

    primask = __get_PRIMASK();
    __disable_irq();

    if (save_ok) {
        g_device_params_save_completed_generation = outcome->generation;
        g_device_params_persisted_crc = outcome->persisted_crc;
    }

    current_attempt = (
        (((
             (g_device_params_save_requested_generation == outcome->generation)) ? ((
             (g_device_params_save_request_during_attempt == 0U)) ? 1 : 0) : 0))) != 0;
    ordinary_update_ready = (
        (((((
             ((current_attempt) ? ((save_ok) ? 1 : 0) : 0)) != 0)) ? ((((
             ((
                 (outcome->publish_ordinary_update != 0U)) ? ((
                 (g_device_params_ordinary_update_pending != 0U)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0))) != 0;
    if (current_attempt) {
        if (save_ok) {
            if (g_device_params_save_generation_exhausted == 0U) {
                g_device_params_last_save_ok = 1U;
                g_device_params_redundancy_ok = outcome->redundancy_ok;
            } else {
                g_device_params_last_save_ok = 0U;
                g_device_params_redundancy_ok = 0U;
            }
            g_deviceParams.param_version = DEVICE_PARAM_VERSION;
            g_deviceParams.struct_size = (uint32_t)sizeof(DeviceParameters);
            g_deviceParams.magic = DEVICE_PARAM_MAGIC;
            g_deviceParams.crc = outcome->persisted_crc;
            if (((
                    (!preserve_deferred_on_incomplete)) ? 1 : ((((
                    (((g_device_params_save_pending == 0U)) ? 1 : (((outcome->redundancy_ok != 0U)) ? 1 : 0))) != 0)) ? 1 : 0))) {
                g_device_params_save_pending = 0U;
                g_device_params_save_retry_count = 0U;
            }
        } else {
            g_device_params_last_save_ok = 0U;
            g_device_params_redundancy_ok = 0U;
            if (storage_busy && retry_on_failure) {
                g_device_params_save_pending = 1U;
                g_device_params_save_request_tick = retry_tick;
            } else if ((((!preserve_deferred_on_incomplete)) ? 1 : (((g_device_params_save_pending == 0U)) ? 1 : 0))) {
                if (((
                        retry_on_failure) ? ((
                        (g_device_params_save_retry_count <
                         DEVICE_PARAMS_SAVE_DEFERRED_RETRY_LIMIT)) ? 1 : 0) : 0)) {
                    g_device_params_save_retry_count += 1U;
                    if (g_device_params_save_retry_count <
                        DEVICE_PARAMS_SAVE_DEFERRED_RETRY_LIMIT) {
                        g_device_params_save_pending = 1U;
                        g_device_params_save_request_tick = retry_tick;
                    } else {
                        g_device_params_save_pending = 0U;
                    }
                } else {
                    g_device_params_save_pending = 0U;
                }
            } else { /* No action. */ }
        }
    }

    g_device_params_save_attempt_in_progress = 0U;
    g_device_params_save_request_during_attempt = 0U;
    if (ordinary_update_ready) {
        g_device_params_ordinary_update_pending = 0U;
        g_measurement.device_status.parameter_update_flag += 1U;
    }

    /*
     * 只有当前代次、双槽健康且没有后续保存时才向 Safety 暂存值副本。
     * 受控重载在释放 reload 门禁后再激活，普通保存则在同一临界区内激活。
     */
    const uint8_t committed_save_pending = g_device_params_save_pending;
    const uint8_t committed_last_save_ok = g_device_params_last_save_ok;
    const uint8_t committed_redundancy_ok = g_device_params_redundancy_ok;
    const uint8_t committed_generation_exhausted =
        g_device_params_save_generation_exhausted;
    const uint32_t committed_requested_generation =
        g_device_params_save_requested_generation;
    const uint32_t committed_completed_generation =
        g_device_params_save_completed_generation;
    const uint32_t committed_persisted_crc = g_device_params_persisted_crc;
    if (current_attempt && save_ok &&
        (committed_save_pending == 0U) &&
        (committed_last_save_ok == 1U) &&
        (committed_redundancy_ok == 1U) &&
        (committed_generation_exhausted == 0U) &&
        (committed_requested_generation == committed_completed_generation)) {
        safety_source.oil_level_frequency_hz =
            outcome->oil_level_frequency_hz;
        safety_source.oil_level_hysteresis_threshold_hz_x10 =
            outcome->oil_level_hysteresis_threshold_hz_x10;
        safety_source.max_motor_speed_m_min_x100 =
            outcome->max_motor_speed_m_min_x100;
        safety_source.tank_height_01mm = outcome->tank_height_01mm;
        safety_source.blind_zone_01mm = outcome->blind_zone_01mm;
        safety_source.source_integrity_crc32c =
            outcome->source_integrity_crc32c;
        safety_source.source_integrity_crc32c_inverse =
            outcome->source_integrity_crc32c_inverse;
        safety_source.output = outcome->output;
        safety_source.commit.requested_generation =
            committed_requested_generation;
        safety_source.commit.completed_generation =
            committed_completed_generation;
        safety_source.commit.persisted_crc = committed_persisted_crc;
        safety_source.commit.save_pending = 0U;
        safety_source.commit.last_save_ok = committed_last_save_ok;
        safety_source.commit.redundancy_ok = committed_redundancy_ok;
        safety_source.commit.generation_exhausted =
            committed_generation_exhausted;
        if (((
                SafetyConfigSource_Stage(&safety_source)) ? ((((
                ((
                    (g_device_params_reload_in_progress == 0U)) ? ((
                    (g_device_params_factory_restore_in_progress == 0U)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) {
            (void)SafetyConfigSource_Activate(
                safety_source.commit.requested_generation);
        }
    }

    __set_PRIMASK(primask);
}

/**
 * @brief 只比较持久化参数区（sensorType ~ crc 之前）。
 *
 * @param lhs 持久化参数比较左侧的设备参数快照。
 * @param rhs 持久化参数比较右侧的设备参数快照。
 * @return 1 表示两份设备参数在 sensorType 至 crc 前的持久化区域逐字节一致；存在差异时返回 0。
 * @note command 属于运行态指令，不在持久化比较范围内，命令变化不得触发整个参数区重写。
 */
static int_fast32_t device_param_persist_equal(const DeviceParameters *lhs, const DeviceParameters *rhs)
{
    return (memcmp(DEVICE_PARAM_PERSIST_START(lhs),
                  DEVICE_PARAM_PERSIST_START(rhs),
                  DEVICE_PARAM_PERSIST_LEN) == 0) ? 1 : 0;
}

/**
 * @brief 清除写参前快照，避免一次写参的快照串到后续保存场景。
 */
static void clear_device_params_write_snapshot(void)
{
    g_device_params_write_snapshot_valid = 0U;
}

/**
 * @brief 打印本次保存的参数差异：Modbus 批量写参优先使用写入前快照，其它业务保存使用 FRAM 有效槽作为旧值。
 *
 * 该函数只在真正准备写 FRAM 前调用，保存跳过或自修复场景不会输出误导性差异。
 *
 * @param new_params 待提交的新设备参数快照。
 * @param slot_a A 槽中最近一次有效的设备参数快照；无有效快照时传入 NULL。
 * @param slot_a_valid 槽位有效。
 * @param slot_b B 槽中最近一次有效的设备参数快照；无有效快照时传入 NULL。
 * @param slot_b_valid 槽位有效。
 * @param mark_updated 标记更新。
 * @note Modbus 批量写参优先使用写入前快照；其他保存路径使用 FRAM 有效槽作为旧值基线。
 */
static void print_device_params_save_diff(const DeviceParameters *new_params,
                                          const DeviceParameters *slot_a,
                                          int_fast32_t slot_a_valid,
                                          const DeviceParameters *slot_b,
                                          int_fast32_t slot_b_valid,
                                          int_fast32_t mark_updated)
{
    const DeviceParameters *old_params = NULL;

    if (new_params == NULL) {
        clear_device_params_write_snapshot();
        return;
    }

    if (mark_updated != 0) {
        if (g_device_params_write_snapshot_valid != 0U) {
            old_params = &g_device_params_write_snapshot;
        } else if ((slot_a_valid != 0) && (slot_a != NULL)) {
            old_params = slot_a;
        } else if ((slot_b_valid != 0) && (slot_b != NULL)) {
            old_params = slot_b;
        } else { /* No action. */ }
    }

    if (old_params != NULL) {
        DeviceParams_PrintDiff(old_params, new_params);
    }

    clear_device_params_write_snapshot();
}

/* 每个A/B参数槽在一次保存轮次内允许的“写入+完整读回”尝试次数。 */
#define DEVICE_PARAM_SAVE_RETRY_LIMIT 3U

/**
 * @brief 对单个参数槽执行写入、读回和内容校验。
 *
 * @details 调用场景：参数保存和单槽冗余修复。
 * @note 关键约束：每次最多尝试 3 次，只有完整镜像一致才返回成功。
 *
 * @param address 设备参数 FRAM 槽的绝对字节地址；写入后从同一地址回读完整结构并逐字节核对。
 * @param params 完整设备参数只读快照；包含版本、结构长度、测量与协议配置、AO、继电器以及 CRC 等持久字段，函数不会修改该快照。
 * @param verify 用于接收参数槽写后完整读回镜像的输出对象。
 * @param verify_result 用于返回 FRAM 写后回读得到的完整参数槽校验结果。
 * @return 1 表示参数槽写入、回读和完整内容比较全部通过；任一步失败时返回 0。
 */
static int_fast32_t write_and_verify_device_param_slot(uint32_t address,
                                              const DeviceParameters *params,
                                              DeviceParameters *verify,
                                              DeviceParamSlotLoadResult *verify_result)
{
    uint32_t attempt;
    FRAM_Status write_status;

    *verify_result = DEVICE_PARAM_SLOT_IO_ERROR;
    for (attempt = 0U; attempt < DEVICE_PARAM_SAVE_RETRY_LIMIT; attempt++) {
        write_status = FRAM_Write((const uint8_t *)params,
                                  address,
                                  sizeof(DeviceParameters));
        if (write_status == FRAM_STATUS_BUSY) {
            *verify_result = DEVICE_PARAM_SLOT_BUSY;
            return 0;
        }
        if (write_status != FRAM_STATUS_OK) {
            if ((__get_IPSR() == 0U) && ((__get_PRIMASK() | __get_BASEPRI() | __get_FAULTMASK()) == 0U)) {
                (void)printf("参数保存重试	阶段：FRAM实际写入失败	槽地址：0x%08lX	尝试：%lu/%u	原返回：%u\r\n",
                    (uint32_t)address, (uint32_t)(attempt + 1U),
                    (uint_fast32_t)DEVICE_PARAM_SAVE_RETRY_LIMIT, (uint_fast32_t)write_status);
            } else {
                /* 参数 FRAM 写入失败时，中断或屏蔽态禁止打印；错误返回仍逐层传递。 */
            }
            continue;
        }
        *verify_result = load_device_params_from_slot_impl(address, verify, "", 0);
        if (*verify_result == DEVICE_PARAM_SLOT_BUSY) {
            return 0;
        }
        if (((
                (*verify_result == DEVICE_PARAM_SLOT_VALID)) ? ((
                (memcmp((const uint8_t *)verify, (const uint8_t *)params, sizeof(DeviceParameters)) == 0)) ? 1 : 0) : 0)) {
            return 1;
        }
        if ((__get_IPSR() == 0U) && ((__get_PRIMASK() | __get_BASEPRI() | __get_FAULTMASK()) == 0U)) {
            (void)printf("参数保存重试	阶段：写后回读验证失败	槽地址：0x%08lX	尝试：%lu/%u	回读类别：%u	原因：%s\r\n",
                (uint32_t)address, (uint32_t)(attempt + 1U),
                (uint_fast32_t)DEVICE_PARAM_SAVE_RETRY_LIMIT, (uint_fast32_t)*verify_result,
                (*verify_result == DEVICE_PARAM_SLOT_VALID) ? "CRC有效但内容与目标镜像不同" : "读取或参数格式、版本、CRC校验未通过");
        }
    }
    return 0;
}

/**
 * @brief 统一的参数保存入口：mark_updated=1：说明这是一次“真正的参数变更”，写入并回读校验成功后递增。
 *
 * parameter_update_flag，让 CPU3 检测到持久化完成并补读保持寄存器。
 * force_write=1：忽略判重，强制回写 FRAM，主要用于 A/B 分区自修复这种场景。
 *
 * @param mark_updated =1：说明这是一次“真正的参数变更”，写入并回读校验成功后递增。
 * @param force_write =1：忽略判重，强制回写 FRAM，主要用于 A/B 分区自修复这种场景。
 * @param retry_on_failure 保存失败时是否按延迟保存策略安排重试。
 * @param preserve_deferred_on_incomplete 同步保存单槽降级时是否保留已有延迟请求。
 * @param protected_source reload 时装载候选的原始有效槽；非源槽验证成功前不得改写该槽。
 * @param report_operational_failure true 表示确定的双槽 I/O 失败进入整机故障；reload 确认只关闭 Safety 资格并记录诊断。
 * @return true 表示 A/B 原已与目标一致，或至少一份新参数镜像已通过写后读回；false 表示结构超过槽容量、FRAM 写入/读回失败、两个槽均无有效目标镜像，或最终内容校验不一致。
 */
static bool save_device_params_internal(int_fast32_t mark_updated,
                                        int_fast32_t force_write,
                                        bool retry_on_failure,
                                        bool preserve_deferred_on_incomplete,
                                        DeviceParamSourceSlot protected_source,
                                        bool report_operational_failure)
{
    DeviceParameters params;
    DeviceParamSaveOutcome outcome;
    DeviceParameters slot_a;
    DeviceParameters slot_b;
    DeviceParameters verify_a;
    DeviceParameters verify_b;
    DeviceParamSlotLoadResult slot_a_result;
    DeviceParamSlotLoadResult slot_b_result;
    DeviceParamSlotLoadResult verify_a_result;
    DeviceParamSlotLoadResult verify_b_result;
    DeviceParamWritePlan write_plan;
    int_fast32_t slot_a_valid;
    int_fast32_t slot_b_valid;
    int_fast32_t slot_a_matches;
    int_fast32_t slot_b_matches;
    int_fast32_t verify_a_valid;
    int_fast32_t verify_b_valid;
    int_fast32_t first_write_valid;
    bool storage_busy;
    bool preserve_unknown_slots;
    char detail[128];

    outcome.generation = 0U;
    outcome.persisted_crc = 0U;
    outcome.oil_level_frequency_hz = 0U;
    outcome.oil_level_hysteresis_threshold_hz_x10 = 0U;
    outcome.max_motor_speed_m_min_x100 = 0U;
    outcome.tank_height_01mm = 0U;
    outcome.blind_zone_01mm = 0U;
    outcome.source_integrity_crc32c = 0U;
    outcome.source_integrity_crc32c_inverse = 0U;
    outcome.redundancy_ok = 0U;
    outcome.generation_exhausted = 0U;
    outcome.publish_ordinary_update = (mark_updated != 0) ? 1U : 0U;
    outcome.attempt_started = 0U;
    (void)memset(&outcome.output, 0, sizeof(outcome.output));
    if (!build_saved_device_params(&params, &outcome)) {
        device_params_finalize_save_attempt(&outcome,
                                            false,
                                            false,
                                            retry_on_failure,
                                            preserve_deferred_on_incomplete);
        return false;
    }

    if (sizeof(DeviceParameters) > FRAM_PARAM_SLOT_SIZE)
    {
        (void)printf("参数大小超出分区容量: 大小=%lu, 分区：%lu\r\n",
               (uint32_t)sizeof(DeviceParameters),
               (uint32_t)FRAM_PARAM_SLOT_SIZE);
        g_measurement.device_status.error_code = (uint32_t)SYSTEM_BUFFER_CAPACITY_ERROR;
        clear_device_params_write_snapshot();
        device_params_finalize_save_attempt(&outcome,
                                            false,
                                            false,
                                            retry_on_failure,
                                            preserve_deferred_on_incomplete);
        return false;
    }

    slot_a_result = load_device_params_from_slot_impl(FRAM_PARAM_A_ADDRESS, &slot_a, "A", 0);
    slot_b_result = load_device_params_from_slot_impl(FRAM_PARAM_B_ADDRESS, &slot_b, "B", 0);
    slot_a_valid = (slot_a_result == DEVICE_PARAM_SLOT_VALID) ? 1 : 0;
    slot_b_valid = (slot_b_result == DEVICE_PARAM_SLOT_VALID) ? 1 : 0;
    /* 仍在不强制写且槽有效后才比较参数，保持原FRAM写入策略。 */
    slot_a_matches =( (((
                          ((force_write == 0))) ? ((((
                          (((slot_a_valid != 0)) ? (((device_param_persist_equal(&slot_a, &params) != 0)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0) ? 1 : 0;
    slot_b_matches =( (((
                          ((force_write == 0))) ? ((((
                          (((slot_b_valid != 0)) ? (((device_param_persist_equal(&slot_b, &params) != 0)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0) ? 1 : 0;
    verify_a_valid = slot_a_matches;
    verify_b_valid = slot_b_matches;
    verify_a_result = slot_a_result;
    verify_b_result = slot_b_result;
    preserve_unknown_slots = device_params_should_preserve_unknown_slots(
        protected_source,
        slot_a_valid,
        slot_b_valid,
        slot_a_result,
        slot_b_result);

    /* 两槽都已是目标镜像时只确认，不消耗写寿命。 */
    if ((slot_a_matches != 0) && (slot_b_matches != 0))
    {
        /* A/B已与请求值一致也属于持久化确认完成，保证同值写入仍有可等待的完成标志。 */
        clear_device_params_write_snapshot();
        outcome.redundancy_ok = 1U;
        device_params_seal_save_outcome(&outcome);
        device_params_finalize_save_attempt(&outcome,
                                            true,
                                            false,
                                            retry_on_failure,
                                            preserve_deferred_on_incomplete);
        print_device_params_event(PARAM_PRINT_SAVE_SKIP, &params, NULL, NULL);
        return true;
    }

    /*
     * 已匹配目标的槽保持零写。两个槽都需更新时，先写非源或原本无效的槽；
     * 只有第一槽的新镜像完整回读成功，才允许触碰仍保存旧有效镜像的第二槽。
     */
    if (preserve_unknown_slots) {
        /* 任一槽只是不确定可读时不得覆盖潜在最后有效副本；等待重试或报告确定I/O故障。 */
    } else if ((verify_a_valid == 0) && (verify_b_valid == 0)) {
        write_plan = device_params_build_write_plan(protected_source,
                                                    slot_a_valid,
                                                    slot_b_valid);
        if (write_plan.first == DEVICE_PARAM_SOURCE_A) {
            verify_a_valid = write_and_verify_device_param_slot(
                FRAM_PARAM_A_ADDRESS, &params, &verify_a, &verify_a_result);
            first_write_valid = verify_a_valid;
        } else if (write_plan.first == DEVICE_PARAM_SOURCE_B) {
            verify_b_valid = write_and_verify_device_param_slot(
                FRAM_PARAM_B_ADDRESS, &params, &verify_b, &verify_b_result);
            first_write_valid = verify_b_valid;
        } else {
            first_write_valid = 0;
        }

        if ((first_write_valid != 0) ||
            write_plan.allow_second_after_first_failure) {
            if (write_plan.second == DEVICE_PARAM_SOURCE_A) {
                verify_a_valid = write_and_verify_device_param_slot(
                    FRAM_PARAM_A_ADDRESS, &params, &verify_a, &verify_a_result);
            } else if (write_plan.second == DEVICE_PARAM_SOURCE_B) {
                verify_b_valid = write_and_verify_device_param_slot(
                    FRAM_PARAM_B_ADDRESS, &params, &verify_b, &verify_b_result);
            } else {
                /* 写入计划只允许 A/B；异常枚举保持不写。 */
            }
        }
    } else if (verify_a_valid == 0) {
        verify_a_valid = write_and_verify_device_param_slot(
            FRAM_PARAM_A_ADDRESS, &params, &verify_a, &verify_a_result);
    } else {
        /* 双槽匹配已返回；此处 A 匹配、B 不匹配，仍只修复 B 槽。 */
        verify_b_valid = write_and_verify_device_param_slot(
            FRAM_PARAM_B_ADDRESS, &params, &verify_b, &verify_b_result);
    }

    /*
     * 一份新镜像已验证有效时允许降级继续，同一保存轮次已对另一槽完成有限修复尝试。
     * 只有两槽经过写入、读回和修复尝试后仍全部失败，才锁存 0x0011000C。
     */

    if ((verify_a_valid == 0) && (verify_b_valid == 0)) {
        storage_busy = ((verify_a_result == DEVICE_PARAM_SLOT_BUSY) ||
                        (verify_b_result == DEVICE_PARAM_SLOT_BUSY));
        if (preserve_unknown_slots) {
            (void)snprintf(detail, sizeof(detail),
                     "A读取结果：%u,B读取结果：%u,存在未知槽，本轮零写",
                     (uint_fast32_t)verify_a_result,
                     (uint_fast32_t)verify_b_result);
        } else {
            (void)snprintf(detail, sizeof(detail),
                     "A读取结果：%u,B读取结果：%u,每槽尝试：%u次",
                     (uint_fast32_t)verify_a_result,
                     (uint_fast32_t)verify_b_result,
                     (uint_fast32_t)DEVICE_PARAM_SAVE_RETRY_LIMIT);
        }
        if (storage_busy) {
            ErrorLog_WarnDetail(ERROR_LOG_MODULE_PARAM,
                                ERROR_LOG_OP_PARAM_VALIDATE,
                                "参数存储仲裁忙，保存未完成",
                                ERROR_LOG_ACTION_CONTINUE,
                                detail);
        } else if (report_operational_failure) {
            ErrorLog_WarnDetail(ERROR_LOG_MODULE_PARAM,
                                ERROR_LOG_OP_PARAM_VALIDATE,
                                ErrorLog_GetReasonByCode((uint32_t)PARAM_STORAGE_WRITE_VERIFY_FAILED),
                                ERROR_LOG_ACTION_STOP_MEASURE,
                                detail);
            if (g_measurement.device_status.error_code == (uint32_t)NO_ERROR) {
                g_measurement.device_status.error_code = (uint32_t)PARAM_STORAGE_WRITE_VERIFY_FAILED;
            }
        } else {
            ErrorLog_WarnDetail(ERROR_LOG_MODULE_PARAM,
                                ERROR_LOG_OP_PARAM_VALIDATE,
                                "参数重载后的冗余确认失败，Safety资格保持关闭",
                                ERROR_LOG_ACTION_CONTINUE,
                                detail);
        }
        clear_device_params_write_snapshot();
        device_params_finalize_save_attempt(&outcome,
                                            false,
                                            storage_busy,
                                            retry_on_failure,
                                            preserve_deferred_on_incomplete);
        return false;
    }

    if ((verify_a_valid == 0) || (verify_b_valid == 0)) {
        (void)snprintf(detail, sizeof(detail),
                 "A有效：%u,B有效：%u,已保留单槽新镜像并完成修复尝试",
                 (uint_fast32_t)verify_a_valid,
                 (uint_fast32_t)verify_b_valid);
        ErrorLog_WarnDetail(ERROR_LOG_MODULE_PARAM,
                            ERROR_LOG_OP_PARAM_VALIDATE,
                            "参数冗余槽降级",
                            ERROR_LOG_ACTION_CONTINUE,
                            detail);
    }

    /* 仅清除上一轮写后校验故障，不覆盖测量、电机或传感器等其它故障。 */
    if (g_measurement.device_status.error_code == (uint32_t)PARAM_STORAGE_WRITE_VERIFY_FAILED) {
        g_measurement.device_status.error_code = (uint32_t)NO_ERROR;
    }

    /* 至少一份新镜像写后回读一致即完成普通通知；安全资格仍单独要求双槽一致。 */
    outcome.redundancy_ok =
        ((verify_a_valid != 0) && (verify_b_valid != 0)) ? 1U : 0U;
    device_params_seal_save_outcome(&outcome);
    device_params_finalize_save_attempt(&outcome,
                                        true,
                                        false,
                                        retry_on_failure,
                                        preserve_deferred_on_incomplete);
    print_device_params_save_diff(&params, &slot_a, slot_a_valid, &slot_b, slot_b_valid, mark_updated);
    print_device_params_event(PARAM_PRINT_SAVE_META,
                              &params,
                              NULL,
                              ((verify_a_valid != 0) &&
                               (verify_b_valid != 0)) ? "FRAM A/B" : "FRAM 单槽降级");
    return true;
}

/**
 * @brief 读取指定 FRAM 参数槽并输出可直接定位失败阶段的校验结果。
 *
 * @param base_addr 基址地址。
 * @param out 指定 FRAM 参数槽的 DeviceParameters 输出对象；返回 VALID 时内容已经通过全部结构和 CRC 校验。
 * @param slot_name 用于校验失败日志的 FRAM 参数槽名称，例如 A 槽或 B 槽。
 * @return 返回参数槽校验结果；DEVICE_PARAM_SLOT_VALID 表示镜像可用，其他值分别表示未初始化、结构大小不匹配、版本不匹配、CRC 错误或 FRAM 读取失败。
 */
static DeviceParamSlotLoadResult load_device_params_from_slot(uint32_t base_addr,
                                                              DeviceParameters *out,
                                                              const char *slot_name)
{
    return load_device_params_from_slot_impl(base_addr, out, slot_name, 1);
}

/*
 * 函数用途：核验调用者显式传入的参数票据，避免把其它资源或旧票当作嵌套权限。
 * 调用场景：已登记事务内的同步保存与延后保存请求。
 * 关键约束：只在短临界区核验账本；不复制所有权、不做I/O，不依赖隐式全局嵌套计数。
 */
bool DeviceParams_IsMutationActive(SafetyOutputAccessLease mutation)
{
    uint32_t primask;
    SafetyOutputAccessResult result;

    if ((mutation.result != SAFETY_OUTPUT_ACCESS_GRANTED) ||
        (mutation.resource != (uint32_t)SAFETY_OUTPUT_ACCESS_PARAM_WRITE)) {
        return false;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    result = SafetyOutputAccess_CheckOrdinary(mutation);
    __set_PRIMASK(primask);
    return result == SAFETY_OUTPUT_ACCESS_GRANTED;
}

/*
 * 函数用途：为独立持久化轮次取得专用登记，保留普通主机写入的原并发策略。
 * 调用场景：公共保存或延后worker尚未开始构造保存镜像时。
 * 关键约束：与参数写入资源独立但同受关闭/排空；短临界区不执行I/O。
 */
static SafetyOutputAccessLease device_params_begin_persistence(void)
{
    const uint32_t primask = __get_PRIMASK();
    SafetyOutputAccessLease lease;

    __disable_irq();
    lease = SafetyOutputAccess_TryBeginOrdinary(SAFETY_OUTPUT_ACCESS_PARAM_SAVE);
    __set_PRIMASK(primask);
    return lease;
}

/*
 * 函数用途：确认专用持久化轮次结束，不借用或释放参数写者票据。
 * 调用场景：独立公共保存和延后保存的所有已登记出口。
 * 关键约束：错误类别不能清除其它在途记录，关闭后旧票仍须确认归还。
 */
static SafetyOutputAccessResult device_params_end_persistence(SafetyOutputAccessLease lease)
{
    uint32_t primask;
    SafetyOutputAccessResult result;

    if ((lease.result != SAFETY_OUTPUT_ACCESS_GRANTED) ||
        (lease.resource != (uint32_t)SAFETY_OUTPUT_ACCESS_PARAM_SAVE)) {
        return SAFETY_OUTPUT_ACCESS_INVALID;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    result = SafetyOutputAccess_EndOrdinary(lease);
    __set_PRIMASK(primask);
    return result;
}

/*
 * 函数用途：执行原同步保存策略，避免在两个所有权入口复制存储策略。
 * 调用场景：已核验的参数子操作，或已取得独立持久化登记的公共包装。
 * 关键约束：私有函数不取得嵌套票据；调用者保持对应登记直至尝试结束。
 */
static void device_params_save_registered(void)
{
    device_params_register_save_request(false);
    (void)save_device_params_internal(1,
                                      0,
                                      true,
                                      true,
                                      DEVICE_PARAM_SOURCE_NONE,
                                      true);
}

/* 只保留最终SAVE票；普通活动的关闭及持久化意图仍由特权协调器负责。 */
SafetyOutputAccessLease DeviceParams_BeginFinalDrain(void)
{
    const uint32_t primask = __get_PRIMASK();
    SafetyOutputAccessLease persistence;

    __disable_irq();
    persistence = SafetyOutputAccess_TryBeginFinalPersistence();
    __set_PRIMASK(primask);
    return persistence;
}

/* 归还调用方一直持有的SAVE票，不把归还结果当作双槽或硬件证明。 */
SafetyOutputAccessResult DeviceParams_EndFinalDrain(SafetyOutputAccessLease persistence)
{
    return device_params_end_persistence(persistence);
}

/* 复制后在临界区外整理完整持久镜像，CRC外设沿用原串行保护；不写全局参数。 */
static bool device_params_capture_final_crc(SafetyOutputAccessLease persistence, uint32_t *crc)
{
    DeviceParameters params;
    const uint32_t primask = __get_PRIMASK();

    __disable_irq();
    if (SafetyOutputAccess_CheckFinalPersistence(persistence) != SAFETY_OUTPUT_ACCESS_GRANTED) {
        __set_PRIMASK(primask);
        return false;
    }
    params = g_deviceParams;
    __set_PRIMASK(primask);

    (void)apply_firmware_version_runtime(&params);
    (void)apply_protocol_version_runtime(&params);
    clear_relay_alarm_runtime_commands(&params);
    params.param_version = DEVICE_PARAM_VERSION;
    params.struct_size = (uint32_t)sizeof(DeviceParameters);
    params.magic = DEVICE_PARAM_MAGIC;
    *crc = device_param_crc(&params);
    return true;
}

/* 失败时撤销本轮参数源资格；不清请求、代次、重试计数或具体硬件故障。 */
static void device_params_invalidate_final_drain(void)
{
    const uint32_t primask = __get_PRIMASK();

    __disable_irq();
    g_device_params_last_save_ok = 0U;
    g_device_params_redundancy_ok = 0U;
    SafetyConfigSource_Invalidate();
    __set_PRIMASK(primask);
}

/*
 * 函数用途：只推进原代次的一轮最终保存，保留原A/B写后校验和最后有效槽保护策略。
 * 关键约束：不自行循环、不重建请求、不借CRC生成权限；调用者在返回前不得归还原票。
 */
DeviceParamDrainResult DeviceParams_ProcessFinalDrain(SafetyOutputAccessLease persistence)
{
    uint32_t primask;
    uint32_t generation;
    uint32_t completed;
    uint32_t committed_crc;
    uint32_t target_crc;
    uint32_t after_crc;
    SafetyOutputAccessResult access;
    bool saved;
    bool complete;
    bool changed;

    if ((__get_IPSR() != 0U) || (__get_PRIMASK() != 0U)) {
        return DEVICE_PARAM_DRAIN_REJECTED;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    access = SafetyOutputAccess_CheckFinalPersistence(persistence);
    if (access != SAFETY_OUTPUT_ACCESS_GRANTED) {
        __set_PRIMASK(primask);
        return (access == SAFETY_OUTPUT_ACCESS_BUSY) ? DEVICE_PARAM_DRAIN_WAITING : DEVICE_PARAM_DRAIN_REJECTED;
    }
    if (((((
            ((
                (g_device_params_reload_in_progress != 0U)) ? 1 : ((
                (g_device_params_factory_restore_in_progress != 0U)) ? 1 : 0))) != 0)) ? 1 : ((((
            ((
                (g_device_params_save_attempt_in_progress != 0U)) ? 1 : ((((
                ((
                    (g_device_params_save_request_during_attempt != 0U)) ? 1 : ((
                    FRAM_IsEmergencyReserved()) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : 0))) {
        __set_PRIMASK(primask);
        return DEVICE_PARAM_DRAIN_WAITING;
    }
    generation = g_device_params_save_requested_generation;
    completed = g_device_params_save_completed_generation;
    committed_crc = g_device_params_persisted_crc;
    if ((g_device_params_save_generation_exhausted != 0U) || (generation < completed)) {
        __set_PRIMASK(primask);
        device_params_invalidate_final_drain();
        return DEVICE_PARAM_DRAIN_CHANGED;
    }
    __set_PRIMASK(primask);

    if (!device_params_capture_final_crc(persistence, &target_crc)) {
        device_params_invalidate_final_drain();
        return DEVICE_PARAM_DRAIN_REJECTED;
    }
    if ((generation == completed) && (target_crc != committed_crc)) {
        device_params_invalidate_final_drain();
        return DEVICE_PARAM_DRAIN_CHANGED;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    access = SafetyOutputAccess_CheckFinalPersistence(persistence);
    complete = ( ((((
                   ((((
                       ((
                           (access == SAFETY_OUTPUT_ACCESS_GRANTED)) ? ((
                           (g_device_params_save_requested_generation == generation)) ? 1 : 0) : 0)) != 0)) ? ((((
                       ((
                           (g_device_params_save_completed_generation == completed)) ? ((
                           (g_device_params_save_generation_exhausted == 0U)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? ((((
                   ((((
                       ((
                           (g_device_params_save_attempt_in_progress == 0U)) ? ((
                           (g_device_params_reload_in_progress == 0U)) ? 1 : 0) : 0)) != 0)) ? ((((
                       ((
                           (g_device_params_factory_restore_in_progress == 0U)) ? ((
                           !FRAM_IsEmergencyReserved()) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0;
    __set_PRIMASK(primask);
    if (!complete) {
        device_params_invalidate_final_drain();
        return DEVICE_PARAM_DRAIN_CHANGED;
    }

    saved = save_device_params_internal(1, 0, false, true, DEVICE_PARAM_SOURCE_NONE, false);
    if (!device_params_capture_final_crc(persistence, &after_crc)) {
        device_params_invalidate_final_drain();
        return DEVICE_PARAM_DRAIN_REJECTED;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    changed = ( ((((
                  ((
                      (after_crc != target_crc)) ? 1 : ((
                      (g_device_params_save_requested_generation != generation)) ? 1 : 0))) != 0)) ? 1 : ((((
                  ((
                      (g_device_params_save_generation_exhausted != 0U)) ? 1 : ((((
                      (((saved) ? (((g_device_params_persisted_crc != target_crc)) ? 1 : 0) : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0;
    complete = ( ((((
                   ((((
                       ((((
                           ((saved) ? ((!changed) ? 1 : 0) : 0)) != 0)) ? ((((
                           ((
                               (SafetyOutputAccess_CheckFinalPersistence(persistence) == SAFETY_OUTPUT_ACCESS_GRANTED)) ? 1 : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? ((((
                       ((((
                           ((
                               (g_device_params_save_requested_generation == generation)) ? ((
                               (g_device_params_save_completed_generation == generation)) ? 1 : 0) : 0)) != 0)) ? ((((
                           ((
                               (g_device_params_persisted_crc == target_crc)) ? ((((
                               (((g_device_params_save_pending == 0U)) ? (((g_device_params_last_save_ok == 1U)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? ((((
                   ((((
                       ((((
                           ((
                               (g_device_params_redundancy_ok == 1U)) ? ((
                               (g_device_params_save_generation_exhausted == 0U)) ? 1 : 0) : 0)) != 0)) ? ((((
                           ((
                               (g_device_params_save_attempt_in_progress == 0U)) ? ((
                               (g_device_params_save_request_during_attempt == 0U)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? ((((
                       ((((
                           ((
                               (g_device_params_ordinary_update_pending == 0U)) ? ((
                               (g_device_params_write_snapshot_valid == 0U)) ? 1 : 0) : 0)) != 0)) ? ((((
                           ((
                               (g_device_params_reload_in_progress == 0U)) ? ((((
                               ((
                                   (g_device_params_factory_restore_in_progress == 0U)) ? ((
                                   !FRAM_IsEmergencyReserved()) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0;
    __set_PRIMASK(primask);
    if (!complete) {
        device_params_invalidate_final_drain();
        return changed ? DEVICE_PARAM_DRAIN_CHANGED : DEVICE_PARAM_DRAIN_INCOMPLETE;
    }
    return DEVICE_PARAM_DRAIN_PERSISTED;
}

/*
 * 函数用途：在同一有效参数事务内执行原同步保存策略。
 * 调用场景：独立保存包装、恢复默认及身份提交。
 * 关键约束：被拒绝时不登记保存请求；允许主动关闭前的在途事务完成，不把尝试当作双槽成功。
 */
uint32_t DeviceParams_SaveInMutation(SafetyOutputAccessLease mutation)
{
    if (!DeviceParams_IsMutationActive(mutation)) {
        /* 只在线程且恢复中断后补原因，通信中断的拒绝由原消费者报告。 */
        if ((__get_IPSR() == 0U) && (__get_PRIMASK() == 0U)) {
            (void)printf("参数操作拒绝\t原因：保存参数：原写入事务已失效\t函数：%s\t行：%u\r\n", __func__, (uint_fast32_t)__LINE__);
        }
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    device_params_save_registered();
    return (uint32_t)NO_ERROR;
}

/*
 * 函数用途：独立保存入口取得一次普通参数登记并确认归还。
 * 调用场景：尚未持有事务的普通业务保存；已有票据的调用者必须使用显式子操作接口。
 * 关键约束：保存失败仍按原有限重试策略处理，返回值只报告事务拒绝或归还失败。
 */
uint32_t save_device_params(void)
{
    SafetyOutputAccessLease mutation = device_params_begin_persistence();

    if (mutation.result != SAFETY_OUTPUT_ACCESS_GRANTED) {
        /* 只在线程且恢复中断后补原因，通信中断的拒绝由原消费者报告。 */
        if ((__get_IPSR() == 0U) && (__get_PRIMASK() == 0U)) {
            (void)printf("参数操作拒绝\t原因：保存参数：未取得持久化许可\t函数：%s\t行：%u\r\n", __func__, (uint_fast32_t)__LINE__);
        }
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    device_params_save_registered();
    if (device_params_end_persistence(mutation) != SAFETY_OUTPUT_ACCESS_RELEASED) {
        if ((__get_IPSR() == 0U) && (__get_PRIMASK() == 0U)) {
            (void)printf("参数操作失败\t阶段：完成或归还原事务\t函数：%s\t行：%u\t处理：保留原失败返回\r\n", __func__, (uint_fast32_t)__LINE__);
        }
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    return (uint32_t)NO_ERROR;
}


/**
 * @brief 登记一次延迟参数保存请求，不在通信中断路径写 FRAM。
 */
uint32_t DeviceParams_RequestSaveInMutation(SafetyOutputAccessLease mutation)
{
    if (!DeviceParams_IsMutationActive(mutation)) {
        /* 只在线程且恢复中断后补原因，通信中断的拒绝由原消费者报告。 */
        if ((__get_IPSR() == 0U) && (__get_PRIMASK() == 0U)) {
            (void)printf("参数操作拒绝\t原因：登记延迟保存：原参数事务已失效\t函数：%s\t行：%u\r\n", __func__, (uint_fast32_t)__LINE__);
        }
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    device_params_register_save_request(true);
    return (uint32_t)NO_ERROR;
}

/*
 * 函数用途：独立登记延迟保存请求并核验事务归还。
 * 调用场景：未持有参数票据的普通业务；FC10使用显式在途子操作。
 * 关键约束：关闭时不新登记请求，拒绝不清除既有请求，不把投递成功当作保存成功。
 */
uint32_t request_device_params_save(void)
{
    SafetyOutputAccessLease mutation = DeviceParams_BeginMutation();
    uint32_t result;

    if (mutation.result != SAFETY_OUTPUT_ACCESS_GRANTED) {
        /* 只在线程且恢复中断后补原因，通信中断的拒绝由原消费者报告。 */
        if ((__get_IPSR() == 0U) && (__get_PRIMASK() == 0U)) {
            (void)printf("参数操作拒绝\t原因：登记延迟保存：未取得参数许可\t函数：%s\t行：%u\r\n", __func__, (uint_fast32_t)__LINE__);
        }
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    result = DeviceParams_RequestSaveInMutation(mutation);
    if (DeviceParams_EndMutation(mutation) != SAFETY_OUTPUT_ACCESS_RELEASED) {
        if ((__get_IPSR() == 0U) && (__get_PRIMASK() == 0U)) {
            (void)printf("参数操作失败\t阶段：完成或归还原事务\t函数：%s\t行：%u\t处理：保留原失败返回\r\n", __func__, (uint_fast32_t)__LINE__);
        }
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    return result;
}


/**
 * @brief 在主循环中执行待处理的参数保存并按策略重试。
 */
void process_device_params_deferred_tasks(void)
{
    uint32_t now;
    SafetyOutputAccessLease mutation;
    static uint8_t waiting_reason;

    if ((g_device_params_save_pending == 0U))
    {
        return;
    }

    now = HAL_GetTick();
    if ((now - g_device_params_save_request_tick) < DEVICE_PARAMS_SAVE_DEBOUNCE_MS)
    {
        return;
    }

    if (FRAM_IsEmergencyReserved()) {
        /* 掉电紧急保存优先；等待期间不累计参数保存失败次数。 */
        if (waiting_reason != 1U) {
            (void)printf("延迟保存等待\t原因：掉电紧急保存优先\t处理：保留原请求，不累计介质失败\r\n");
            waiting_reason = 1U;
        }
        return;
    }

    mutation = device_params_begin_persistence();
    if (mutation.result != SAFETY_OUTPUT_ACCESS_GRANTED) {
        /* 关闭或忙时保留原请求和重试计数，未来协调器仍须受控处理最终存储排空。 */
        if (waiting_reason != 2U) {
            (void)printf("延迟保存等待\t原因：参数保存许可未取得\t返回：%u\t处理：保留原请求和重试计数\r\n", (uint_fast32_t)mutation.result);
            waiting_reason = 2U;
        }
        return;
    }
    if (waiting_reason != 0U) {
        (void)printf("延迟保存继续\t原因：已重新取得原保存许可\t说明：尚不代表保存已完成\r\n");
        waiting_reason = 0U;
    }
    (void)save_device_params_internal(1,
                                      0,
                                      true,
                                      false,
                                      DEVICE_PARAM_SOURCE_NONE,
                                      true);
    if (device_params_end_persistence(mutation) != SAFETY_OUTPUT_ACCESS_RELEASED) {
        const uint32_t primask = __get_PRIMASK();

        /* 检查与写入同处短临界区，避免覆盖中断刚发布的其它业务错误。 */
        __disable_irq();
        if (g_measurement.device_status.error_code == (uint32_t)NO_ERROR) {
            g_measurement.device_status.error_code = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
        }
        __set_PRIMASK(primask);
        (void)printf("延迟保存失败\t阶段：归还保存事务\t错误码：0x%08lX\t处理：保留原故障状态\r\n",
            (uint32_t)g_measurement.device_status.error_code);
    }
}
/*
 * 函数用途：在已经取得 reload 所有权后读取、提交并确认设备参数。
 * 调用场景：load_device_params 的受控 worker；调用方统一负责释放 reload 门禁。
 * 关键约束：BUSY 或 FAILED 必须发生在整体提交之前；普通装载成功不依赖 Safety 双槽修复成功。
 */
static DeviceParamLoadResult device_params_load_owned(uint32_t expected_generation,
                                                      bool boot_load)
{
    DeviceParameters temp;
    DeviceParamSlotLoadResult slot_a_result;
    DeviceParamSlotLoadResult slot_b_result;
    DeviceParamSourceSlot source_slot = DEVICE_PARAM_SOURCE_NONE;
    int_fast32_t loaded_from_a = 0;

    if (sizeof(DeviceParameters) > FRAM_PARAM_SLOT_SIZE)
    {
        (void)printf("设备参数超出单分区容量: 大小=%lu, 分区：%lu\r\n", (uint32_t)sizeof(DeviceParameters), (uint32_t)FRAM_PARAM_SLOT_SIZE);
        g_measurement.device_status.error_code = (uint32_t)SYSTEM_BUFFER_CAPACITY_ERROR;
        return DEVICE_PARAM_LOAD_FAILED;
    }

    slot_a_result = load_device_params_from_slot(FRAM_PARAM_A_ADDRESS, &temp, "A");
    if (slot_a_result == DEVICE_PARAM_SLOT_BUSY) {
        return DEVICE_PARAM_LOAD_BUSY;
    }
    if (slot_a_result == DEVICE_PARAM_SLOT_VALID)
    {
        loaded_from_a = 1;
        source_slot = DEVICE_PARAM_SOURCE_A;
    }
    else
    {
        slot_b_result = load_device_params_from_slot(FRAM_PARAM_B_ADDRESS, &temp, "B");
        if (slot_b_result == DEVICE_PARAM_SLOT_BUSY) {
            return DEVICE_PARAM_LOAD_BUSY;
        }
        if (slot_b_result == DEVICE_PARAM_SLOT_VALID) {
            source_slot = DEVICE_PARAM_SOURCE_B;
            ErrorLog_Recover(ERROR_LOG_MODULE_PARAM,
                             ERROR_LOG_OP_FRAM_FALLBACK,
                             ERROR_LOG_REASON_FRAM_FALLBACK,
                             1U,
                             1U);
        } else {
            g_measurement.device_status.error_code =
                device_param_error_from_slot_results(slot_a_result, slot_b_result);
            if ((__get_IPSR() == 0U) && ((__get_PRIMASK() | __get_BASEPRI() | __get_FAULTMASK()) == 0U)) {
                (void)printf("参数装载失败	原因：A/B槽均无可用镜像	A/B读取类别：%u/%u	原错误码：0x%08lX\r\n",
                    (uint_fast32_t)slot_a_result, (uint_fast32_t)slot_b_result,
                    (uint32_t)g_measurement.device_status.error_code);
            }
            return DEVICE_PARAM_LOAD_FAILED;
        }
    }

    temp.command = boot_load ? temp.powerOnDefaultCommand : CMD_NONE;
    uint32_t migrated_fields = 0U;
    if (migrate_density_params_runtime(&temp) != 0) { migrated_fields |= (1UL << 0U); }
    if (migrate_ao_params_runtime(&temp) != 0) { migrated_fields |= (1UL << 1U); }
    if (migrate_ao_fault_action_runtime(&temp) != 0) { migrated_fields |= (1UL << 2U); }
    if (migrate_ao_current_correction_scale_runtime(&temp) != 0) { migrated_fields |= (1UL << 3U); }
    if (migrate_dm4_sensor_type_runtime(&temp) != 0) { migrated_fields |= (1UL << 4U); }
    if (normalize_device_params_runtime(&temp) != 0) { migrated_fields |= (1UL << 5U); }
    if (apply_firmware_version_runtime(&temp) != 0) { migrated_fields |= (1UL << 6U); }
    if (apply_protocol_version_runtime(&temp) != 0) { migrated_fields |= (1UL << 7U); }
    temp.param_version = DEVICE_PARAM_VERSION;
    temp.struct_size = (uint32_t)sizeof(DeviceParameters);
    temp.magic = DEVICE_PARAM_MAGIC;
    temp.crc = device_param_crc(&temp);

    if (!device_params_commit_reload_candidate(&temp, expected_generation)) {
        return DEVICE_PARAM_LOAD_BUSY;
    }

    if (migrated_fields != 0U) {
        (void)printf("参数迁移已应用\t变更掩码：0x%02lX\t位0-7：密度/AO模式/故障动作/电流校正/传感器类型/范围归一化/固件版本/协议版本\r\n",
            (uint32_t)migrated_fields);
    }
    /*
     * 同值双槽只执行读取确认；单槽、差异或归一化结果才写入修复。
     * mark_updated=0 保证启动和维护重载均不发布普通参数更新通知。
     */
    if (!FRAM_IsEmergencyReserved()) {
        (void)save_device_params_internal(0,
                                          0,
                                          false,
                                          false,
                                          source_slot,
                                          false);
    }

    g_device_params_last_load_source = (loaded_from_a != 0) ? "FRAM A" : "FRAM B";
    (void)printf("[参数][%s][加载] 设备参数加载成功 | 来源=%s\r\n",
        boot_load ? "上电" : "维护重载", g_device_params_last_load_source);
    return DEVICE_PARAM_LOAD_SUCCESS;
}

/*
 * 函数用途：在已核验的外层参数事务内执行原私有reload轮次。
 * 调用场景：公开装载包装或复合存储维护显式传入尚在途的原票据。
 * 关键约束：不取新票也不归还外层票；原仲裁拒绝和三态返回保持，不把BUSY当介质失败。
 */
DeviceParamLoadResult DeviceParams_LoadInMutation(SafetyOutputAccessLease mutation)
{
    DeviceParamLoadResult result;
    uint32_t expected_generation = 0U;
    bool boot_load = false;

    if (!DeviceParams_IsMutationActive(mutation)) {
        return DEVICE_PARAM_LOAD_BUSY;
    }
    if (!device_params_try_begin_reload(&expected_generation, &boot_load)) {
        return DEVICE_PARAM_LOAD_BUSY;
    }
    result = device_params_load_owned(expected_generation, boot_load);
    device_params_end_reload(expected_generation);
    return result;
}

/*
 * 函数用途：独立取得参数事务后调用原装载内核并确认归还。
 * 调用场景：启动及未持有参数票据的普通装载请求。
 * 关键约束：所有已登记出口均归还，失败返回BUSY；不改变SUCCESS/FAILED/BUSY含义。
 */
DeviceParamLoadResult load_device_params(void)
{
    DeviceParamLoadResult result;
    SafetyOutputAccessLease mutation = DeviceParams_BeginMutation();

    if (mutation.result != SAFETY_OUTPUT_ACCESS_GRANTED) {
        return DEVICE_PARAM_LOAD_BUSY;
    }
    result = DeviceParams_LoadInMutation(mutation);
    if (DeviceParams_EndMutation(mutation) != SAFETY_OUTPUT_ACCESS_RELEASED) {
        return DEVICE_PARAM_LOAD_BUSY;
    }
    return result;
}

/* ========================= 参数初始化 ========================= */

/* 启动期连续仲裁忙达到100次；非终止轮次按100ms节拍重试，名义约10秒后保持主机参数门禁关闭并硬停。 */
#define DEVICE_PARAM_BOOT_BUSY_RETRY_LIMIT 100U
#define DEVICE_PARAM_BOOT_RETRY_DELAY_MS 100U

/**
 * @brief 初始化设备参数模块：累计 3 次确定读取失败才恢复出厂；仲裁忙不计入该失败次数。
 */
void init_device_params(void)
{
    const int_fast32_t MAX_RETRY = 3;
    uint32_t load_error_code = (uint32_t)PARAM_EEPROM_FAIL;
    DeviceParamLoadResult load_result;
    int_fast32_t storage_failure_count = 0;
    uint32_t consecutive_busy_count = 0U;
    int_fast32_t ok = 0;
    char detail[192];

    /* 成功分支设置 ok 后立即 break；循环条件只需保留失败次数上限。 */
    while (storage_failure_count < MAX_RETRY)
    {
        load_result = load_device_params();
        if (load_result == DEVICE_PARAM_LOAD_SUCCESS)
        {
            ok = 1;
            /* 上电成功读取参数后固定打印一次完整参数表，
             * 不再依赖保存、A/B 修复或恢复出厂等附带路径。 */
            print_device_params_event(PARAM_PRINT_BOOT_FULL, NULL, "上电参数加载完成", g_device_params_last_load_source);
            break;
        }
        if (load_result == DEVICE_PARAM_LOAD_FAILED) {
            consecutive_busy_count = 0U;
            storage_failure_count++;
            load_error_code = g_measurement.device_status.error_code;
            ErrorLog_Retry(ERROR_LOG_MODULE_PARAM,
                           ERROR_LOG_OP_FRAM_FALLBACK,
                           ErrorLog_GetReasonByCode(load_error_code),
                           (uint32_t)storage_failure_count,
                           (uint32_t)MAX_RETRY,
                           load_error_code);
        } else {
            consecutive_busy_count++;
            if (consecutive_busy_count == 1U) {
                (void)printf("参数启动装载等待\t原因：存储或参数仲裁忙\t重试间隔：%lums\t上限：%lu次\r\n",
                    (uint32_t)DEVICE_PARAM_BOOT_RETRY_DELAY_MS, (uint32_t)DEVICE_PARAM_BOOT_BUSY_RETRY_LIMIT);
            }
            if (consecutive_busy_count >= DEVICE_PARAM_BOOT_BUSY_RETRY_LIMIT) {
                g_measurement.device_status.error_code = (uint32_t)PARAM_EEPROM_FAIL;
                g_measurement.device_status.device_state = STATE_ERROR;
                (void)snprintf(detail, sizeof(detail),
                    "阶段：上电参数装载,连续仲裁忙：%lu/%lu,读取失败次数：%u",
                    (uint32_t)consecutive_busy_count,
                    (uint32_t)DEVICE_PARAM_BOOT_BUSY_RETRY_LIMIT,
                    (uint_fast32_t)storage_failure_count);
                /* 最终报错：上电参数装载持续忙达到上限，保持通信门禁并进入故障停机，附阶段和等待次数。 */
                (void)printf("错误\t阶段：最终报错\t模块：%s\t操作：%s\t原因：%s\t错误码：0x%08lX\t错误名：%s\t处理：%s\t详情：%s\r\n",
            ERROR_LOG_MODULE_PARAM,
            "上电装载参数",
            "参数或存储仲裁持续忙，等待次数已达上限",
            (uint32_t)(PARAM_EEPROM_FAIL),
            ErrorLog_GetCodeName((uint32_t)PARAM_EEPROM_FAIL),
            "保持通信门禁，进入故障停机",
            detail);
                Error_Handler();
                return;
            }
        }
        /* BUSY 只等待当前保存或紧急事务结束，不得累计为介质损坏或触发恢复出厂。 */
        HAL_Delay(DEVICE_PARAM_BOOT_RETRY_DELAY_MS);
    }

    if (ok == 0)
    {
        /* 累计确定失败 3 次 -> 恢复出厂参数并保存 */
        const uint32_t factory_result = RestoreFactoryParamsConfig();
        if (factory_result != (uint32_t)NO_ERROR) {
            g_measurement.device_status.error_code = factory_result;
            g_measurement.device_status.device_state = STATE_ERROR;
            (void)snprintf(detail, sizeof(detail),
                "阶段：上电读取失败后的恢复出厂,读取失败次数：%u,原读取故障码：0x%08lX,本次恢复故障码：0x%08lX",
                (uint_fast32_t)storage_failure_count,
                (uint32_t)load_error_code, (uint32_t)factory_result);
            /* 最终报错：上电读取失败后的恢复出厂失败，附本次真实故障码、原读取故障码和阶段，随后进入故障停机。 */
            (void)printf("错误\t阶段：最终报错\t模块：%s\t操作：%s\t原因：%s\t错误码：0x%08lX\t错误名：%s\t处理：%s\t详情：%s\r\n",
            ERROR_LOG_MODULE_PARAM,
            "上电恢复出厂参数",
            ErrorLog_GetReasonByCode(factory_result),
            (uint32_t)(factory_result),
            ErrorLog_GetCodeName(factory_result),
            "进入故障停机",
            detail);
            Error_Handler();
            return;
        }

        g_measurement.device_status.error_code = load_error_code;
        ErrorLog_Warn(ERROR_LOG_MODULE_PARAM,
                      ERROR_LOG_OP_FRAM_FALLBACK,
                      ErrorLog_GetReasonByCode(load_error_code),
                      ERROR_LOG_ACTION_USE_DEFAULT_PARAM);
    }
}
/* ========================= 恢复出厂参数 ========================= */

/**
 * @brief 恢复出厂参数配置。
 *
 * 函数先置位恢复进行标志，关闭七个命令参数写入口，再整体清零 DeviceParameters，防止历史保留字段或并发已应答的新参数混入默认镜像。
 * 随后逐项重建设备命令、传感器身份与版本、故障策略、电机和编码器、扭力、零点、油位、水位、罐高、密度修正、分布测量、瓦锡兰、SI Profile、三路继电器、4~20 mA 及命令参数默认值。
 * 继电器通道使用同一套禁用和零阈值配置初始化；AO 配置通过 ao_load_default_config 按当前 DeviceParameters 结构生成，避免手工字段与 AO 模块默认规则分叉。
 * 全部业务字段完成后写入参数版本、结构长度和 magic，清零待计算 CRC，并调用 save_device_params 把默认镜像持久化到 FRAM。
 * 保存调用返回后重新绑定命令参数快照，开放写入口并打印完整恢复事件；该函数会同时覆盖 RAM 运行参数和 FRAM 参数镜像，不是只恢复某一参数组。
 *
 * @note 这里设置的是默认值, 可根据实际项目需要调整。
 * @note 恢复期间发生复位或 FRAM 保存失败可能留下默认值写入未完成的镜像；调用场景必须允许后续启动校验和双槽回退处理。
 */
uint32_t RestoreFactoryParamsConfig(void)
{
    uint32_t primask;
    uint32_t save_result;
    SafetyOutputAccessLease mutation = DeviceParams_BeginMutation();

    if (mutation.result != SAFETY_OUTPUT_ACCESS_GRANTED) {
        /* 只在线程且恢复中断后补原因，通信中断的拒绝由原消费者报告。 */
        if ((__get_IPSR() == 0U) && (__get_PRIMASK() == 0U)) {
            (void)printf("参数操作拒绝\t原因：恢复出厂：未取得参数许可\t函数：%s\t行：%u\r\n", __func__, (uint_fast32_t)__LINE__);
        }
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }

    /* 先关闭七个命令参数写入口，避免已ACK的新值随后被整体默认值覆盖。 */
    primask = __get_PRIMASK();
    __disable_irq();
    g_device_params_factory_restore_in_progress = 1U;
    SafetyConfigSource_Invalidate();
    __DMB();
    __set_PRIMASK(primask);
    /* 整体清零, 保证保留字段等为 0 */
    g_deviceParams = (DeviceParameters){0};

    /* ---------------- 指令类字段 ---------------- */
    g_deviceParams.command               = CMD_NONE;
    g_deviceParams.powerOnDefaultCommand = CMD_NONE;

    /* ---------------- 基础参数 ---------------- */
    g_deviceParams.sensorType            = (uint32_t)DSM_SENSOR;
    g_deviceParams.sensorID              = 1234567;
    g_deviceParams.sensorSoftwareVersion = 0x00010001;
    g_deviceParams.softwareVersion       = CPU2_APP_VERSION_U32;
    g_deviceParams.protocolVersion      = DEVICE_PROTOCOL_VERSION;
    g_deviceParams.error_auto_back_zero  = 0;   /* 默认关闭 */
    g_deviceParams.error_stop_measurement= 1;   /* 默认: 报错停止测量 */
    g_deviceParams.fault_auto_recovery_retry_limit = FAULT_AUTO_RECOVERY_RETRY_DEFAULT; /* 默认: 故障自动恢复最多重跑3次 */
    g_deviceParams.water_level_hysteresis_time_s = 0U; /* 预留参数默认0s，当前不参与水位流程 */
    g_deviceParams.position_source_auto_switch = POSITION_SOURCE_AUTO_SWITCH_DISABLE; /* 默认关闭 */

    /* ---------------- 电机与编码器参数 ---------------- */
    g_deviceParams.encoder_wheel_circumference_mm = 95000;  /* 0.001mm */
    g_deviceParams.max_motor_speed                = 200;    /* 0.01m/min */
    g_deviceParams.first_loop_circumference_mm    = 6000; /* 0.1mm */
    g_deviceParams.tape_thickness_mm              = 200;    /* 0.001mm */
    g_deviceParams.motor_current                 = MOTOR_CURRENT_DEFAULT; /* TMC5130 IRUN */
    g_deviceParams.position_count_mode                        = POSITION_COUNT_MODE_ENCODER; /* 默认编码轮记步 */
    g_deviceParams.motor_count_first_loop_circumference_mm =
        g_deviceParams.first_loop_circumference_mm * 100U; /* 0.001mm */

    /* ---------------- 扭力参数 ---------------- */
    g_deviceParams.empty_weight             = 0;
    g_deviceParams.empty_weight_upper_limit = 5000;
    g_deviceParams.empty_weight_lower_limit = 0;

    g_deviceParams.full_weight              = 5000;
    g_deviceParams.full_weight_upper_limit  = 30000;
    g_deviceParams.full_weight_lower_limit  = 1000;

    g_deviceParams.weight_upper_limit_ratio = 80;
    g_deviceParams.weight_lower_limit_ratio = 80;

    /* ---------------- 零点测量 ---------------- */
    g_deviceParams.zero_weight_threshold_ratio                 = 50;   /* 按算法需要调整 */
    g_deviceParams.weight_ignore_zone          = 1000; /* 0.1mm => 100mm */
    g_deviceParams.max_zero_deviation_distance = 1000;  /* 零点区域最大偏差值 0.1mm => 20mm */
    g_deviceParams.findZeroDownDistance        = 1000; /* 0.1mm => 100mm */

    /* ---------------- 液位测量 ---------------- */
    g_deviceParams.tankHeight                  = 200000; /* 0.1mm => 20000mm */
    g_deviceParams.liquid_sensor_distance_diff = 1500; /* 0.1mm => 150mm */
    g_deviceParams.blindZone                   = 3000; /* 0.1mm => 300mm */

    g_deviceParams.oilLevelThreshold                     = 150;     /* 项目自定义倍率/单位 */
    g_deviceParams.oilLevelHysteresisThreshold = 200;     /* 项目自定义倍率/单位 */
    g_deviceParams.liquidLevelMeasurementMethod= 0;		/* 0 空气+液体频率/2 1：按设置频率步进跟随 2 密度连续跟随 3.根据振动管跟随 4 连续相对频率 5 连续定频 */
    g_deviceParams.oilLevelFrequency                = 5200;      /* oilLevelFrequency */
    g_deviceParams.liquidLevelReferenceRefreshEnable = 0U;
    g_deviceParams.liquidLevelReferenceRefreshIntervalMin = 1440U;
    g_deviceParams.oilLevelDensity                = 0;      /* oilLevelDensity */

    /* ---------------- 水位测量参数 ---------------- */
    g_deviceParams.water_tank_height                = 200000; /* 0.1mm */
    g_deviceParams.water_level_mode                      = 0;      /* 0:慢速 */
    g_deviceParams.waterBlindZone                   = 300;    /* 0.1mm => 30mm */
    g_deviceParams.water_cap_threshold                      = 20000;      /* x1000 => 20.000pF */
    g_deviceParams.water_find_cap_threshold                      = 10000;      /* x1000 => 10.000pF */
    g_deviceParams.maxDownDistance                  = 3000;   /* 0.1mm => 300mm */
    g_deviceParams.zero_cap                         = 0;      /* 0.1pf */
    g_deviceParams.water_stable_threshold                      = 500;      /* 0.1mm */
    g_deviceParams.water_lag_cap_threshold  = 15000;  /* x1000 => 15.000pF */

    /* ---------------- 罐高/罐底测量 ---------------- */
    g_deviceParams.bottom_detect_mode      = 0;    /* 0=按项目定义 */
    g_deviceParams.bottom_angle_threshold  = 12;    /* 单位(度）/倍率*1 */
    g_deviceParams.bottom_weight_threshold = 500; /* 原参数改为触底减重量，保留出厂数值。 */

    g_deviceParams.refreshTankHeightFlag   = 0;  /* 不自动刷新 */
    g_deviceParams.maxTankHeightDeviation  = 1000; /* 0.1mm => 100mm */
    g_deviceParams.initialTankHeight       = 0;
    g_deviceParams.currentTankHeight       = 0;
    g_deviceParams.cableCoordinateOffset01mm = 0;
    g_deviceParams.oilLevelCorrection01mm = 0;
    g_deviceParams.bottom_encoder_correction_enable = BOTTOM_ENCODER_CORRECTION_DISABLE; /* 默认: 罐底测量后不修正编码器 */

    /* ---------------- 密度/温度修正 ---------------- */
    g_deviceParams.densityCorrection       = DENSITY_CORRECTION_BASE_RAW;
    g_deviceParams.temperatureCorrection   = 1000;

    /* ---------------- 分布/区间测量参数 ---------------- */
    g_deviceParams.requireBottomMeasurement                   = 0;
    g_deviceParams.requireWaterMeasurement                   = 0;
    g_deviceParams.requireSinglePointDensity               = 0;

    g_deviceParams.spreadMeasurementOrder                   = 0;
    g_deviceParams.spreadMeasurementMode                   = 0;
    g_deviceParams.spreadMeasurementCount                   = 5;
    g_deviceParams.spreadMeasurementDistance                   = 10000; /* 0.1mm */
    g_deviceParams.spreadTopLimit              = 1000;  /* 0.1mm => 100mm */
    g_deviceParams.spreadBottomLimit           = 3000;  /* 0.1mm => 300mm */
    g_deviceParams.spreadPointHoverTime               = 10;

    g_deviceParams.intervalMeasurementTopLimit    = 0; /* 0.1mm */
    g_deviceParams.intervalMeasurementBottomLimit = 0; /* 0.1mm */

    /* ---------------- Wartsila 密度区间 ---------------- */
    g_deviceParams.wartsila_upper_density_limit      = 38000;
    g_deviceParams.wartsila_lower_density_limit      = 500;
    g_deviceParams.wartsila_density_interval         = 1000;
    g_deviceParams.wartsila_max_height_above_surface = 200; /* 0.1mm 或按定义 */
    g_deviceParams.wartsila_bottom_detect_interval  = 0; /* 0: no bottom detect, N: every N measurements */
    g_deviceParams.bottom_encoder_correction_tank_height = 0; /* 0: 编码器修正沿用液位罐高 */


    /* ---------------- SI Profile参数 ---------------- */
    g_deviceParams.si_profile_first_point = 5000U;
    g_deviceParams.si_profile_increment = 10000U;
    g_deviceParams.si_profile_dwell_time = 10U;
    g_deviceParams.si_profile_bottom_detect_interval = 1U;
    /* ---------------- 继电器报警输出（旧阈值兼容字段） ---------------- */

    /* ---------------- 继电器报警输出配置（三路） ---------------- */
    for (uint32_t channel = 0U; channel < RELAY_ALARM_CHANNEL_COUNT; channel++) {
        volatile RelayAlarmConfig *cfg = &g_deviceParams.relayAlarm[channel];
        cfg->operating_mode = (uint32_t)RELAY_ALARM_OPERATING_DISABLED;
        cfg->digital_source = (uint32_t)RELAY_ALARM_DIGITAL_NONE;
        cfg->contact_type = (uint32_t)RELAY_ALARM_CONTACT_NORMALLY_OPEN;
        cfg->alarm_mode = (uint32_t)RELAY_ALARM_MODE_OFF;
        cfg->error_value = (uint32_t)RELAY_ALARM_ERROR_NO_ALARM;
        cfg->alarm_source = (uint32_t)RELAY_ALARM_SOURCE_TANK_LEVEL;
        cfg->HH_alarm_value = relay_alarm_float_to_raw(0.0f);
        cfg->H_alarm_value = relay_alarm_float_to_raw(0.0f);
        cfg->L_alarm_value = relay_alarm_float_to_raw(0.0f);
        cfg->LL_alarm_value = relay_alarm_float_to_raw(0.0f);
        cfg->alarm_hysteresis = relay_alarm_float_to_raw(0.0f);
        cfg->damping_factor = 0U;
        cfg->clear_alarm = (uint32_t)RELAY_ALARM_CLEAR_NO;
    }

    /* ---------------- 4~20mA 输出 ---------------- */
    primask = __get_PRIMASK();
    __disable_irq();
    ao_load_default_config(&g_deviceParams, &g_deviceParams.ao_output);
    if (g_device_params_host_access_ready != 0U) {
        AoOutput_RequestConfigApply();
    }
    __set_PRIMASK(primask);

    /* ---------------- 指令参数 ---------------- */
    g_deviceParams.calibrateOilLevel                      = 0;
    g_deviceParams.calibrateWaterLevel                      = 0;
    g_deviceParams.calibrateTankHeight           = 0;
    g_deviceParams.singlePointMeasurementPosition = 0;
    g_deviceParams.singlePointMonitoringPosition  = 0;
    g_deviceParams.densityDistributionOilLevel                = 0;
    g_deviceParams.motorCommandDistance                    = 0;

    g_deviceParams.oilLevelHysteresisTime                    = 0;
    g_deviceParams.waterLevelCorrection                      = 0;
    g_deviceParams.lastOilCorrectionLevel                = 0;
    g_deviceParams.tankGasPhaseTemperature                        = 0;
    g_deviceParams.tapeExpansionCoefficient                      = 0;
    g_deviceParams.tapeCalibrationTemperature                    = 0;

    /* ---------------- 元信息与校验字段 ---------------- */
    g_deviceParams.param_version = DEVICE_PARAM_VERSION;
    g_deviceParams.struct_size   = (uint32_t)sizeof(DeviceParameters);
    g_deviceParams.magic         = DEVICE_PARAM_MAGIC;
    g_deviceParams.crc           = 0; /* save_device_params 内更新 */

    save_result = DeviceParams_SaveInMutation(mutation);
    if (save_result == (uint32_t)NO_ERROR) {
        save_result = DeviceCommandArguments_RebindAfterFactoryRestore(mutation);
    }
    /* 默认值已写入RAM且保存已尝试；清除覆盖标志，持久化健康仍单独判定。 */
    primask = __get_PRIMASK();
    __disable_irq();
    /* 重绑定恢复中断后可能被打断，重开写入口和激活源前再次确认。 */
    if ((((save_result == (uint32_t)NO_ERROR)) ? ((DeviceParams_IsMutationActive(mutation)) ? 1 : 0) : 0)) {
        g_device_params_factory_restore_in_progress = 0U;
        /* 外层已同时确认保存成功和原事务有效，按原顺序激活配置来源。 */
        (void)SafetyConfigSource_Activate(
            g_device_params_save_requested_generation);
    } else if (save_result == (uint32_t)NO_ERROR) {
        save_result = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    } else { /* No action. */ }
    __DMB();
    __set_PRIMASK(primask);
    if (DeviceParams_EndMutation(mutation) != SAFETY_OUTPUT_ACCESS_RELEASED) {
        if ((__get_IPSR() == 0U) && (__get_PRIMASK() == 0U)) {
            (void)printf("参数操作失败\t阶段：完成或归还原事务\t函数：%s\t行：%u\t处理：保留原失败返回\r\n", __func__, (uint_fast32_t)__LINE__);
        }
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    if (save_result != (uint32_t)NO_ERROR) {
        return save_result;
    }
    print_device_params_event(PARAM_PRINT_FACTORY_RESET_FULL, NULL, "恢复出厂默认参数", NULL);
    return (uint32_t)NO_ERROR;
}

/* ========================= 参数打印 ========================= */

typedef enum {
    /* 参数诊断打印项的格式和缩放规则。 */
    PARAM_PRINT_TYPE_U32 = 0, /* 按无符号 32 位整数打印。 */
    PARAM_PRINT_TYPE_I32, /* 按有符号 32 位整数打印。 */
    PARAM_PRINT_TYPE_U32_UNIT, /* 按无符号 32 位整数并追加单位打印。 */
    PARAM_PRINT_TYPE_I32_UNIT, /* 按有符号 32 位整数并追加单位打印。 */
    PARAM_PRINT_TYPE_HEX32, /* 按 8 位十六进制数打印。 */
    PARAM_PRINT_TYPE_VERSION_TEXT, /* 把 32 位版本编码拆分为点分版本文本。 */
    PARAM_PRINT_TYPE_U32_01MM, /* 按 0.1 mm 缩放打印无符号值。 */
    PARAM_PRINT_TYPE_I32_01MM, /* 按 0.1 mm 缩放打印有符号值。 */
    PARAM_PRINT_TYPE_U32_001MM, /* 按 0.001 mm 缩放打印无符号值。 */
    PARAM_PRINT_TYPE_U32_01M_PER_MIN, /* 按 0.01 m/min 缩放打印速度。 */
    PARAM_PRINT_TYPE_U32_01MA, /* 按 0.01 mA 缩放打印电流。 */
    PARAM_PRINT_TYPE_U32_001PF, /* 按 0.001 pF 缩放打印电容。 */
    PARAM_PRINT_TYPE_U32_01PF, /* 按 0.1 pF 缩放打印电容。 */
    PARAM_PRINT_TYPE_U32_DENSITY, /* 按 0.01 kg/m3 缩放打印密度。 */
    PARAM_PRINT_TYPE_U32_OIL_LEVEL_THRESHOLD, /* 按液位频率阈值的既定缩放打印。 */
    PARAM_PRINT_TYPE_U32_DENSITY_OFFSET, /* 按有符号密度修正值的既定编码打印。 */
    PARAM_PRINT_TYPE_U32_TEMP_OFFSET, /* 按有符号 0.1 ℃ 温度修正值打印。 */
    PARAM_PRINT_TYPE_U32_01C, /* 按 0.1 ℃ 或 0.1 s 的字段约定打印。 */
    PARAM_PRINT_TYPE_U32_000001_RATIO, /* 按 0.000001 比率缩放打印尺带伸缩系数。 */
    PARAM_PRINT_TYPE_RELAY_BLOCK /* 展开并打印四路继电器参数块。 */
} ParamPrintType;

typedef struct {
    /* 设备参数诊断打印表项；给出分组、名称、结构偏移、格式和单位。 */
    const char *group; /* 参数诊断输出的中文分组名称。 */
    const char *name; /* 设备参数的中文诊断名称。 */
    uint16_t offset; /* 结构字段或协议映射使用的字节/寄存器偏移，具体单位由所属类型规定。 */
    ParamPrintType type; /* 表项格式类型，决定读取目标字段后采用的解释和打印方式。 */
    const char *unit; /* 直接工程单位或原始存储倍率，仅用于统一打印格式。 */
} ParamPrintItem;

typedef enum {
    /* 继电器参数诊断打印项的底层解释方式。 */
    RELAY_PARAM_PRINT_U32 = 0, /* 按无符号 32 位整数解释继电器参数。 */
    RELAY_PARAM_PRINT_FLOAT_RAW /* 把 32 位原始位模式解释为单精度浮点数。 */
} RelayParamPrintType;

typedef struct {
    /* 单路继电器参数诊断打印表项；给出名称、结构偏移和底层解释方式。 */
    const char *name; /* 继电器参数的中文诊断名称。 */
    uint16_t offset; /* 结构字段或协议映射使用的字节/寄存器偏移，具体单位由所属类型规定。 */
    RelayParamPrintType type; /* 表项格式类型，决定读取目标字段后采用的解释和打印方式。 */
} RelayParamPrintItem;

/* 构造普通 DeviceParameters 字段的打印描述项；自动记录组名、项目名、结构体偏移、显示类型和单位，字段名参数只求偏移不取值。 */
#define DEVICE_PARAM_ITEM(group_name, item_name, field_name, item_type, item_unit) \
    { (group_name), (item_name), (uint16_t)offsetof(DeviceParameters, field_name), (item_type), (item_unit) }
/* 构造一个继电器报警配置块的顶层打印描述项；块内字段由专用继电器表展开，顶层偏移固定为 0。 */
#define DEVICE_PARAM_RELAY_ITEM(group_name) \
    { (group_name), "继电器报警", 0U, PARAM_PRINT_TYPE_RELAY_BLOCK, NULL }
/* 构造 RelayAlarmConfig 单个字段的打印描述项；使用 offsetof 记录字段偏移，避免结构布局变化后手工地址失配。 */
#define RELAY_PARAM_ITEM(item_name, field_name, item_type) \
    { (item_name), (uint16_t)offsetof(RelayAlarmConfig, field_name), (item_type) }

/* 设备参数诊断打印表，按结构偏移和格式遍历输出当前配置。 */
static const ParamPrintItem g_device_param_print_table[] = {
    DEVICE_PARAM_ITEM("指令", "当前指令", command, PARAM_PRINT_TYPE_U32, NULL),
    DEVICE_PARAM_ITEM("指令", "上电默认指令", powerOnDefaultCommand, PARAM_PRINT_TYPE_U32, NULL),
    DEVICE_PARAM_ITEM("基础参数", "传感器类型", sensorType, PARAM_PRINT_TYPE_U32, NULL),
    DEVICE_PARAM_ITEM("基础参数", "传感器编号", sensorID, PARAM_PRINT_TYPE_U32, NULL),
    DEVICE_PARAM_ITEM("基础参数", "传感器软件版本", sensorSoftwareVersion, PARAM_PRINT_TYPE_HEX32, NULL),
    DEVICE_PARAM_ITEM("基础参数", "软件版本", softwareVersion, PARAM_PRINT_TYPE_HEX32, NULL),
    DEVICE_PARAM_ITEM("基础参数", "软件版本文本", softwareVersion, PARAM_PRINT_TYPE_VERSION_TEXT, NULL),
    DEVICE_PARAM_ITEM("基础参数", "协议版本", protocolVersion, PARAM_PRINT_TYPE_U32, NULL),
    DEVICE_PARAM_ITEM("基础参数", "故障自动回零", error_auto_back_zero, PARAM_PRINT_TYPE_U32, NULL),
    DEVICE_PARAM_ITEM("基础参数", "故障停止测量", error_stop_measurement, PARAM_PRINT_TYPE_U32, NULL),
    DEVICE_PARAM_ITEM("基础参数", "故障自动恢复重跑次数", fault_auto_recovery_retry_limit, PARAM_PRINT_TYPE_U32_UNIT, "次"),
    DEVICE_PARAM_ITEM("基础参数", "位置源自动切换", position_source_auto_switch, PARAM_PRINT_TYPE_U32, NULL),
    DEVICE_PARAM_ITEM("电机与编码器", "编码轮周长", encoder_wheel_circumference_mm, PARAM_PRINT_TYPE_U32_001MM, "0.001mm"),
    DEVICE_PARAM_ITEM("电机与编码器", "电机限速", max_motor_speed, PARAM_PRINT_TYPE_U32_01M_PER_MIN, "0.01m/min"),
    DEVICE_PARAM_ITEM("电机与编码器", "电机运行电流", motor_current, PARAM_PRINT_TYPE_U32_UNIT, "IRUN"),
    DEVICE_PARAM_ITEM("电机与编码器", "首圈周长", first_loop_circumference_mm, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("电机与编码器", "尺带厚度", tape_thickness_mm, PARAM_PRINT_TYPE_U32_001MM, "0.001mm"),
    DEVICE_PARAM_ITEM("电机与编码器", "记步模式", position_count_mode, PARAM_PRINT_TYPE_U32, NULL),
    DEVICE_PARAM_ITEM("电机与编码器", "电机局部周长", motor_count_first_loop_circumference_mm, PARAM_PRINT_TYPE_U32_001MM, "0.001mm"),
    DEVICE_PARAM_ITEM("扭力参数", "空载扭力", empty_weight, PARAM_PRINT_TYPE_I32_UNIT, "计数"),
    DEVICE_PARAM_ITEM("扭力参数", "空载扭力上限", empty_weight_upper_limit, PARAM_PRINT_TYPE_U32_UNIT, "计数"),
    DEVICE_PARAM_ITEM("扭力参数", "空载扭力下限", empty_weight_lower_limit, PARAM_PRINT_TYPE_U32_UNIT, "计数"),
    DEVICE_PARAM_ITEM("扭力参数", "满载扭力", full_weight, PARAM_PRINT_TYPE_U32_UNIT, "计数"),
    DEVICE_PARAM_ITEM("扭力参数", "满载扭力上限", full_weight_upper_limit, PARAM_PRINT_TYPE_U32_UNIT, "计数"),
    DEVICE_PARAM_ITEM("扭力参数", "满载扭力下限", full_weight_lower_limit, PARAM_PRINT_TYPE_U32_UNIT, "计数"),
    DEVICE_PARAM_ITEM("扭力参数", "碰撞上限比率", weight_upper_limit_ratio, PARAM_PRINT_TYPE_U32_UNIT, "%"),
    DEVICE_PARAM_ITEM("扭力参数", "碰撞下限比率", weight_lower_limit_ratio, PARAM_PRINT_TYPE_U32_UNIT, "%"),
    DEVICE_PARAM_ITEM("零点参数", "零点阈值比例", zero_weight_threshold_ratio, PARAM_PRINT_TYPE_U32_UNIT, "%"),
    DEVICE_PARAM_ITEM("零点参数", "扭力忽略区", weight_ignore_zone, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("零点参数", "零点最大偏差", max_zero_deviation_distance, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("零点参数", "找零下行距离", findZeroDownDistance, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("液位参数", "液位罐高", tankHeight, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("液位参数", "液位探头距差", liquid_sensor_distance_diff, PARAM_PRINT_TYPE_I32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("液位参数", "液位盲区", blindZone, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("液位参数", "液位找液阈值", oilLevelThreshold, PARAM_PRINT_TYPE_U32_OIL_LEVEL_THRESHOLD, NULL),
    DEVICE_PARAM_ITEM("液位参数", "液位滞后阈值", oilLevelHysteresisThreshold, PARAM_PRINT_TYPE_U32_OIL_LEVEL_THRESHOLD, NULL),
    DEVICE_PARAM_ITEM("液位参数", "液位测量方式", liquidLevelMeasurementMethod, PARAM_PRINT_TYPE_U32, NULL),
    DEVICE_PARAM_ITEM("液位参数", "液位跟随频率", oilLevelFrequency, PARAM_PRINT_TYPE_U32_UNIT, "Hz"),
    DEVICE_PARAM_ITEM("液位参数", "液位定时矫正开关", liquidLevelReferenceRefreshEnable, PARAM_PRINT_TYPE_U32, NULL),
    DEVICE_PARAM_ITEM("液位参数", "液位定时矫正周期", liquidLevelReferenceRefreshIntervalMin, PARAM_PRINT_TYPE_U32_UNIT, "min"),
    DEVICE_PARAM_ITEM("液位参数", "液位跟随密度", oilLevelDensity, PARAM_PRINT_TYPE_U32_DENSITY, "0.01kg/m3"),
    DEVICE_PARAM_ITEM("液位参数", "液位滞后时间", oilLevelHysteresisTime, PARAM_PRINT_TYPE_U32_UNIT, "s"),
    DEVICE_PARAM_ITEM("水位参数", "水位罐高", water_tank_height, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("水位参数", "水位测量方式", water_level_mode, PARAM_PRINT_TYPE_U32, NULL),
    DEVICE_PARAM_ITEM("水位参数", "水位盲区", waterBlindZone, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("水位参数", "水位电容阈值", water_cap_threshold, PARAM_PRINT_TYPE_U32_001PF, "0.001pF"),
    DEVICE_PARAM_ITEM("水位参数", "水位寻找电容阈值", water_find_cap_threshold, PARAM_PRINT_TYPE_U32_001PF, "0.001pF"),
    DEVICE_PARAM_ITEM("水位参数", "水位最大下行距离", maxDownDistance, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("水位参数", "水位零点电容", zero_cap, PARAM_PRINT_TYPE_U32_01PF, "0.1pF"),
    DEVICE_PARAM_ITEM("水位参数", "水位稳定阈值", water_stable_threshold, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("水位参数", "水位滞后电容阈值", water_lag_cap_threshold, PARAM_PRINT_TYPE_U32_001PF, "0.001pF"),
    DEVICE_PARAM_ITEM("水位参数", "水位滞后时间", water_level_hysteresis_time_s, PARAM_PRINT_TYPE_U32_UNIT, "s"),
    DEVICE_PARAM_ITEM("水位参数", "水位修正值", waterLevelCorrection, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("罐底/罐高参数", "罐底检测模式", bottom_detect_mode, PARAM_PRINT_TYPE_U32, NULL),
    DEVICE_PARAM_ITEM("罐底/罐高参数", "探底角度阈值", bottom_angle_threshold, PARAM_PRINT_TYPE_U32_UNIT, "deg"),
    DEVICE_PARAM_ITEM("罐底/罐高参数", "探底扭力阈值", bottom_weight_threshold, PARAM_PRINT_TYPE_U32_UNIT, "计数"),
    DEVICE_PARAM_ITEM("罐底/罐高参数", "更新罐高标志", refreshTankHeightFlag, PARAM_PRINT_TYPE_U32, NULL),
    DEVICE_PARAM_ITEM("罐底/罐高参数", "实测罐高最大偏差", maxTankHeightDeviation, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("罐底/罐高参数", "实测罐高", initialTankHeight, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("罐底/罐高参数", "标定罐高", currentTankHeight, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("罐底/罐高参数", "罐底后编码器修正", bottom_encoder_correction_enable, PARAM_PRINT_TYPE_U32, NULL),
    DEVICE_PARAM_ITEM("修正参数", "密度修正值", densityCorrection, PARAM_PRINT_TYPE_U32_DENSITY_OFFSET, "0.01kg/m3"),
    DEVICE_PARAM_ITEM("修正参数", "温度修正值", temperatureCorrection, PARAM_PRINT_TYPE_U32_TEMP_OFFSET, "0.1C"),
    DEVICE_PARAM_ITEM("分布/区间参数", "是否测罐底", requireBottomMeasurement, PARAM_PRINT_TYPE_U32, NULL),
    DEVICE_PARAM_ITEM("分布/区间参数", "是否测水位", requireWaterMeasurement, PARAM_PRINT_TYPE_U32, NULL),
    DEVICE_PARAM_ITEM("分布/区间参数", "是否测单点密度", requireSinglePointDensity, PARAM_PRINT_TYPE_U32, NULL),
    DEVICE_PARAM_ITEM("分布/区间参数", "分布测顺序", spreadMeasurementOrder, PARAM_PRINT_TYPE_U32, NULL),
    DEVICE_PARAM_ITEM("分布/区间参数", "分布测模式", spreadMeasurementMode, PARAM_PRINT_TYPE_U32, NULL),
    DEVICE_PARAM_ITEM("分布/区间参数", "分布测点数", spreadMeasurementCount, PARAM_PRINT_TYPE_U32_UNIT, "点"),
    DEVICE_PARAM_ITEM("分布/区间参数", "分布点间距", spreadMeasurementDistance, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("分布/区间参数", "最高点距液面", spreadTopLimit, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("分布/区间参数", "最低点距罐底", spreadBottomLimit, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("分布/区间参数", "分布点悬停时间", spreadPointHoverTime, PARAM_PRINT_TYPE_U32_UNIT, "s"),
    DEVICE_PARAM_ITEM("分布/区间参数", "区间测量上限", intervalMeasurementTopLimit, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("分布/区间参数", "区间测量下限", intervalMeasurementBottomLimit, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("瓦锡兰参数", "最高密度点", wartsila_upper_density_limit, PARAM_PRINT_TYPE_U32_UNIT, "mm"),
    DEVICE_PARAM_ITEM("瓦锡兰参数", "最低密度点", wartsila_lower_density_limit, PARAM_PRINT_TYPE_U32_UNIT, "mm"),
    DEVICE_PARAM_ITEM("瓦锡兰参数", "密度点间距", wartsila_density_interval, PARAM_PRINT_TYPE_U32_UNIT, "mm"),
    DEVICE_PARAM_ITEM("瓦锡兰参数", "最高点液面距", wartsila_max_height_above_surface, PARAM_PRINT_TYPE_U32_UNIT, "mm"),
    DEVICE_PARAM_ITEM("瓦锡兰参数", "瓦锡兰探底间隔", wartsila_bottom_detect_interval, PARAM_PRINT_TYPE_U32_UNIT, "次"),
    DEVICE_PARAM_ITEM("瓦锡兰参数", "探底修正罐高", bottom_encoder_correction_tank_height, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_RELAY_ITEM("继电器报警输出参数"),
    DEVICE_PARAM_ITEM("4-20mA/AO参数", "工作模式", ao_output.work_mode, PARAM_PRINT_TYPE_U32, NULL),
    DEVICE_PARAM_ITEM("4-20mA/AO参数", "电流模式", ao_output.current_mode, PARAM_PRINT_TYPE_U32, NULL),
    DEVICE_PARAM_ITEM("4-20mA/AO参数", "输出源", ao_output.output_source, PARAM_PRINT_TYPE_U32, NULL),
    DEVICE_PARAM_ITEM("4-20mA/AO参数", "电流修正", ao_output.current_correction_mA_x1000, PARAM_PRINT_TYPE_I32_UNIT, "0.001mA"),
    DEVICE_PARAM_ITEM("4-20mA/AO参数", "固定电流", ao_output.fixed_current_mA_x100, PARAM_PRINT_TYPE_U32_01MA, "0.01mA"),
    DEVICE_PARAM_ITEM("4-20mA/AO参数", "0%量程", ao_output.range_0_01mm, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("4-20mA/AO参数", "100%量程", ao_output.range_100_01mm, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("4-20mA/AO参数", "阻尼", ao_output.damping_x10_s, PARAM_PRINT_TYPE_U32_01C, "0.1s"),
    DEVICE_PARAM_ITEM("4-20mA/AO参数", "故障动作", ao_output.fault_mode, PARAM_PRINT_TYPE_U32, NULL),
    DEVICE_PARAM_ITEM("4-20mA/AO参数", "故障电流", ao_output.fault_current_mA_x100, PARAM_PRINT_TYPE_U32_01MA, "0.01mA"),
    DEVICE_PARAM_ITEM("4-20mA/AO参数", "隐藏预留", ao_output.error_level, PARAM_PRINT_TYPE_U32, NULL),
    DEVICE_PARAM_ITEM("4-20mA/AO参数", "初始电流", ao_output.power_on_current_mA_x100, PARAM_PRINT_TYPE_U32_01MA, "0.01mA"),
    DEVICE_PARAM_ITEM("4-20mA/AO参数", "仿真电流", ao_output.simulation_current_mA_x100, PARAM_PRINT_TYPE_U32_01MA, "0.01mA"),
    DEVICE_PARAM_ITEM("指令参数", "标定液位值", calibrateOilLevel, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("指令参数", "标定水位值", calibrateWaterLevel, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("指令参数", "标定罐高值", calibrateTankHeight, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("指令参数", "单点测量位置", singlePointMeasurementPosition, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("指令参数", "单点监测位置", singlePointMonitoringPosition, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("指令参数", "密度分布测量液位", densityDistributionOilLevel, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("指令参数", "电机指令距离", motorCommandDistance, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("尺带补偿参数", "上次液位修正液位", lastOilCorrectionLevel, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("尺带补偿参数", "气相温度", tankGasPhaseTemperature, PARAM_PRINT_TYPE_U32_01C, "0.1C"),
    DEVICE_PARAM_ITEM("尺带补偿参数", "尺带伸缩率", tapeExpansionCoefficient, PARAM_PRINT_TYPE_U32_000001_RATIO, "0.000001"),
    DEVICE_PARAM_ITEM("尺带补偿参数", "尺带标定温度", tapeCalibrationTemperature, PARAM_PRINT_TYPE_U32_01C, "0.1C"),
    DEVICE_PARAM_ITEM("SI参数", "Profile首点", si_profile_first_point, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("SI参数", "Profile步距", si_profile_increment, PARAM_PRINT_TYPE_U32_01MM, "0.1mm"),
    DEVICE_PARAM_ITEM("SI参数", "Profile停留", si_profile_dwell_time, PARAM_PRINT_TYPE_U32_UNIT, "s"),
    DEVICE_PARAM_ITEM("SI参数", "Profile探底频次", si_profile_bottom_detect_interval, PARAM_PRINT_TYPE_U32_UNIT, "次"),
    DEVICE_PARAM_ITEM("元信息/CRC", "参数版本号", param_version, PARAM_PRINT_TYPE_U32, NULL),
    DEVICE_PARAM_ITEM("元信息/CRC", "结构体大小", struct_size, PARAM_PRINT_TYPE_U32, NULL),
    DEVICE_PARAM_ITEM("元信息/CRC", "魔术字", magic, PARAM_PRINT_TYPE_HEX32, NULL),
    DEVICE_PARAM_ITEM("元信息/CRC", "参数CRC32", crc, PARAM_PRINT_TYPE_HEX32, NULL)
};

/* 单路继电器参数诊断打印表，复用于四个通道。 */
static const RelayParamPrintItem g_relay_param_print_table[] = {
    RELAY_PARAM_ITEM("模式", operating_mode, RELAY_PARAM_PRINT_U32),
    RELAY_PARAM_ITEM("报警位", digital_source, RELAY_PARAM_PRINT_U32),
    RELAY_PARAM_ITEM("接点", contact_type, RELAY_PARAM_PRINT_U32),
    RELAY_PARAM_ITEM("报警模式", alarm_mode, RELAY_PARAM_PRINT_U32),
    RELAY_PARAM_ITEM("无效值", error_value, RELAY_PARAM_PRINT_U32),
    RELAY_PARAM_ITEM("报警源", alarm_source, RELAY_PARAM_PRINT_U32),
    RELAY_PARAM_ITEM("HH", HH_alarm_value, RELAY_PARAM_PRINT_FLOAT_RAW),
    RELAY_PARAM_ITEM("H", H_alarm_value, RELAY_PARAM_PRINT_FLOAT_RAW),
    RELAY_PARAM_ITEM("L", L_alarm_value, RELAY_PARAM_PRINT_FLOAT_RAW),
    RELAY_PARAM_ITEM("LL", LL_alarm_value, RELAY_PARAM_PRINT_FLOAT_RAW),
    RELAY_PARAM_ITEM("滞回", alarm_hysteresis, RELAY_PARAM_PRINT_FLOAT_RAW),
    RELAY_PARAM_ITEM("阻尼", damping_factor, RELAY_PARAM_PRINT_U32),
    RELAY_PARAM_ITEM("清锁存", clear_alarm, RELAY_PARAM_PRINT_U32)
};

/**
 * @brief 按打印表偏移读取 32 位无符号字段，并单独处理实际类型不同的命令字段。
 *
 * @param params 完整设备参数只读快照；包含版本、结构长度、测量与协议配置、AO、继电器以及 CRC 等持久字段，函数不会修改该快照。
 * @param item 待显示或判断的菜单项元数据。该参数指向设备参数打印表项，包含字段偏移、名称、数值类型、枚举描述和输出策略。
 * @return 返回参数打印表目标字段的 32 位无符号原始值；命令类字段按其实际存储类型转换。
 */
static uint32_t device_param_item_read_u32(const DeviceParameters *params, const ParamPrintItem *item)
{
    uint32_t value;
    const uint8_t *base;

    if ((params == NULL) || (item == NULL)) {
        return 0U;
    }

    if (item->offset == (uint16_t)offsetof(DeviceParameters, command)) {
        return (uint32_t)params->command;
    }
    if (item->offset == (uint16_t)offsetof(DeviceParameters, powerOnDefaultCommand)) {
        return (uint32_t)params->powerOnDefaultCommand;
    }

    base = (const uint8_t *)params;
    (void)memcpy((uint8_t *)&value, &base[item->offset], sizeof(value));
    return value;
}

/**
 * @brief 按打印表偏移读取一个 32 位有符号参数字段。
 *
 * @param params 完整设备参数只读快照；包含版本、结构长度、测量与协议配置、AO、继电器以及 CRC 等持久字段，函数不会修改该快照。
 * @param item 待显示或判断的菜单项元数据。该参数指向设备参数打印表项，包含字段偏移、名称、数值类型、枚举描述和输出策略。
 * @return 返回参数打印表目标字段的 32 位有符号原始值。
 */
static int32_t device_param_item_read_i32(const DeviceParameters *params, const ParamPrintItem *item)
{
    int32_t value;
    const uint8_t *base = (const uint8_t *)params;
    (void)memcpy((uint8_t *)&value, &base[item->offset], sizeof(value));
    return value;
}

/**
 * @brief 按继电器打印表偏移读取一个 32 位原始字段。
 *
 * @param cfg 只读单路继电器报警配置；包含工作模式、数字源、触点与报警模式、无效值策略、报警源、四级阈值、滞回、阻尼和清除锁存命令。
 * @param item 待显示或判断的菜单项元数据。该参数指向继电器参数打印表项，包含通道内字段偏移、名称、位模式解释和枚举描述。
 * @return 返回指定继电器通道配置字段的 32 位原始值。
 */
static uint32_t relay_param_item_read_u32(const RelayAlarmConfig *cfg, const RelayParamPrintItem *item)
{
    uint32_t value;
    const uint8_t *base = (const uint8_t *)cfg;
    (void)memcpy((uint8_t *)&value, &base[item->offset], sizeof(value));
    return value;
}

/**
 * @brief 返回继电器配置字段的枚举含义。
 *
 * @details 调用场景：继电器参数 diff 打印，和全量打印保持同一套中文解释。
 * @note 关键约束：只解释枚举字段，阈值和阻尼等数值字段返回 NULL。
 *
 * @param item 待显示或判断的菜单项元数据。该参数指向继电器参数打印表项，包含通道内字段偏移、名称、位模式解释和枚举描述。
 * @param value 待转换为现场可读文字的枚举值。
 * @return 成功时返回指向继电器配置字段的枚举含义的指针；输入非法或未找到匹配项时返回 NULL。
 */
static const char *relay_param_value_desc(const RelayParamPrintItem *item, uint32_t value)
{
    if (item == NULL) {
        return NULL;
    }

    const char *qac_switch_result;

    switch (item->offset) {
    case (uint16_t)offsetof(RelayAlarmConfig, operating_mode):
        qac_switch_result = relay_operating_mode_str(value);
        break;
    case (uint16_t)offsetof(RelayAlarmConfig, digital_source):
        qac_switch_result = relay_digital_source_str(value);
        break;
    case (uint16_t)offsetof(RelayAlarmConfig, contact_type):
        qac_switch_result = relay_contact_type_str(value);
        break;
    case (uint16_t)offsetof(RelayAlarmConfig, alarm_mode):
        qac_switch_result = relay_alarm_mode_str(value);
        break;
    case (uint16_t)offsetof(RelayAlarmConfig, error_value):
        qac_switch_result = relay_error_value_str(value);
        break;
    case (uint16_t)offsetof(RelayAlarmConfig, alarm_source):
        qac_switch_result = relay_alarm_source_str(value);
        break;
    case (uint16_t)offsetof(RelayAlarmConfig, clear_alarm):
        qac_switch_result = relay_clear_alarm_str(value);
        break;
    default:
        qac_switch_result = NULL;
        break;
    }
    return qac_switch_result;
}
/**
 * @brief 排除命令和持久化元数据，只允许业务字段参与参数差异统计。
 *
 * @param item 待显示或判断的菜单项元数据。该参数指向设备参数打印表项，包含字段偏移、名称、数值类型、枚举描述和输出策略。
 * @return 1 表示目标字段属于可参与参数差异统计的业务持久化字段；命令或存储元数据字段返回 0。
 */
static int_fast32_t device_param_item_can_diff(const ParamPrintItem *item)
{
    if (item == NULL) {
        return 0;
    }
    if ((item->type == PARAM_PRINT_TYPE_RELAY_BLOCK) ||
        (item->type == PARAM_PRINT_TYPE_VERSION_TEXT)) {
        return 0;
    }
    if ((item->offset == (uint16_t)offsetof(DeviceParameters, command)) ||
        (item->offset == (uint16_t)offsetof(DeviceParameters, param_version)) ||
        (item->offset == (uint16_t)offsetof(DeviceParameters, struct_size)) ||
        (item->offset == (uint16_t)offsetof(DeviceParameters, magic)) ||
        (item->offset == (uint16_t)offsetof(DeviceParameters, crc))) {
        return 0;
    }
    return 1;
}

/**
 * @brief 逐通道打印继电器报警配置及枚举含义。
 *
 * @param params 完整设备参数只读快照；包含版本、结构长度、测量与协议配置、AO、继电器以及 CRC 等持久字段，函数不会修改该快照。
 */
static void print_relay_alarm_params(const DeviceParameters *params)
{
    for (uint32_t channel = 0U; channel < RELAY_ALARM_CHANNEL_COUNT; channel++) {
        const RelayAlarmConfig *cfg = &params->relayAlarm[channel];
        (void)printf("  继电器%lu报警\r\n", (uint32_t)(channel + 1U));
        (void)printf("    输出配置 : 模式=%lu(%s) 接点=%lu(%s)\r\n",
               (uint32_t)cfg->operating_mode,
               relay_operating_mode_str(cfg->operating_mode),
               (uint32_t)cfg->contact_type,
               relay_contact_type_str(cfg->contact_type));
        (void)printf("    报警配置 : 报警源=%lu(%s) 报警位=%lu(%s) 报警模式=%lu(%s) 无效值=%lu(%s)\r\n",
               (uint32_t)cfg->alarm_source,
               relay_alarm_source_str(cfg->alarm_source),
               (uint32_t)cfg->digital_source,
               relay_digital_source_str(cfg->digital_source),
               (uint32_t)cfg->alarm_mode,
               relay_alarm_mode_str(cfg->alarm_mode),
               (uint32_t)cfg->error_value,
               relay_error_value_str(cfg->error_value));
        (void)printf("    阈值配置 : HH=%.1f H=%.1f L=%.1f LL=%.1f 滞回=%.1f 阻尼=%lu\r\n",
               relay_alarm_raw_to_float(cfg->HH_alarm_value),
               relay_alarm_raw_to_float(cfg->H_alarm_value),
               relay_alarm_raw_to_float(cfg->L_alarm_value),
               relay_alarm_raw_to_float(cfg->LL_alarm_value),
               relay_alarm_raw_to_float(cfg->alarm_hysteresis),
               (uint32_t)cfg->damping_factor);
        (void)printf("    运行命令 : 清锁存=%lu(%s)\r\n",
               (uint32_t)cfg->clear_alarm,
               relay_clear_alarm_str(cfg->clear_alarm));
    }
}

/**
 * @brief 返回设备参数兼容迁移使用的频率阈值。
 *
 * @param raw_threshold 设备参数中的兼容频率阈值 x10 定点值，单位 0.1 Hz；0 表示未配置。
 * @return raw_threshold 为 0 时返回 0；否则把 0.1 Hz 定点兼容值四舍五入换算为整数 Hz。
 */
static uint32_t device_param_frequency_compat_threshold_hz(uint32_t raw_threshold)
{
    if (raw_threshold == 0U) {
        return 0U;
    }
    return (raw_threshold + (DENSITY_PARAM_MIGRATE_FACTOR / 2U)) / DENSITY_PARAM_MIGRATE_FACTOR;
}

/**
 * @brief 判断设备参数是否选择密度液位测量方式。
 *
 * @param params 待检查的设备参数对象；传入 NULL 时判定为未选择密度液位方式。
 * @return params 非空且 liquidLevelMeasurementMethod 等于 2 时返回 1；空指针或其他测量方式返回 0。
 */
static int_fast32_t device_param_is_density_level_method(const DeviceParameters *params)
{
    return ((params != NULL) && (params->liquidLevelMeasurementMethod == 2U)) ? 1 : 0;
}

/**
 * @brief 返回和 CPU3 参数菜单一致的枚举含义。
 *
 * @details 调用场景：设备参数全量打印和写参差异打印。
 * @note 关键约束：只解释数值，不修改参数，不参与参数范围归一化。
 *
 * @param item 待显示或判断的菜单项元数据。该参数指向设备参数打印表项，包含字段偏移、名称、数值类型、枚举描述和输出策略。
 * @param value 待转换为现场可读文字的枚举值。
 * @return 成功时返回指向和 CPU3 参数菜单一致的枚举含义的指针；输入非法或未找到匹配项时返回 NULL。
 */
static const char *device_param_value_desc(const ParamPrintItem *item, uint32_t value)
{
    if (item == NULL) {
        return NULL;
    }

    const char *qac_switch_result;

    switch (item->offset) {
    case (uint16_t)offsetof(DeviceParameters, sensorType):
        if (value == (uint32_t)DSM_SENSOR) {
            qac_switch_result = "一体机传感器";
            break;
        }
        if (value == (uint32_t)LTD_SENSOR) {
            qac_switch_result = "LTD传感器";
            break;
        }
        if (value == (uint32_t)DM4_SENSOR) {
            qac_switch_result = "DM4传感器";
            break;
        }
        qac_switch_result = "非法配置";
        break;
    case (uint16_t)offsetof(DeviceParameters, command):
        switch (value) {
        case (uint32_t)CMD_NONE:
            qac_switch_result = "无命令";
            break;
        case (uint32_t)CMD_BACK_ZERO:
            qac_switch_result = "回零点";
            break;
        case (uint32_t)CMD_FIND_OIL:
            qac_switch_result = "寻找液位";
            break;
        case (uint32_t)CMD_FIND_WATER:
            qac_switch_result = "寻找水位";
            break;
        case (uint32_t)CMD_FIND_BOTTOM:
            qac_switch_result = "寻找罐底";
            break;
        case (uint32_t)CMD_MEASURE_SINGLE:
            qac_switch_result = "单点测量";
            break;
        case (uint32_t)CMD_MONITOR_SINGLE:
            qac_switch_result = "单点监测";
            break;
        case (uint32_t)CMD_SYNTHETIC:
            qac_switch_result = "综合测量";
            break;
        case (uint32_t)CMD_FOLLOW_WATER:
            qac_switch_result = "水位跟随";
            break;
        case (uint32_t)CMD_RUN_TO_POSITION:
            qac_switch_result = "运行到指定位置";
            break;
        case (uint32_t)CMD_MEASURE_DISTRIBUTED:
            qac_switch_result = "普通分布测量";
            break;
        case (uint32_t)CMD_GB_MEASURE_DISTRIBUTED:
            qac_switch_result = "国标分布测量";
            break;
        case (uint32_t)CMD_MEASURE_DENSITY_METER:
            qac_switch_result = "密度每米测量";
            break;
        case (uint32_t)CMD_MEASURE_DENSITY_RANGE:
            qac_switch_result = "区间密度测量";
            break;
        case (uint32_t)CMD_WARTSILA_DENSITY_RANGE:
            qac_switch_result = "瓦锡兰区间密度测量";
            break;
        case (uint32_t)CMD_READ_PART_PARAMS:
            qac_switch_result = "读取部件参数";
            break;
        case (uint32_t)CMD_CANCEL_MEASUREMENT:
            qac_switch_result = "取消当前测量";
            break;
        case (uint32_t)CMD_DEBUG_MODE:
            qac_switch_result = "调试模式";
            break;
        case (uint32_t)CMD_CALIBRATE_ZERO:
            qac_switch_result = "标定零点";
            break;
        case (uint32_t)CMD_CALIBRATE_OIL:
            qac_switch_result = "标定液位";
            break;
        case (uint32_t)CMD_CORRECT_OIL:
            qac_switch_result = "修正液位";
            break;
        case (uint32_t)CMD_MOVE_UP:
            qac_switch_result = "上行";
            break;
        case (uint32_t)CMD_MOVE_DOWN:
            qac_switch_result = "下行";
            break;
        case (uint32_t)CMD_SET_EMPTY_WEIGHT:
            qac_switch_result = "设置空载扭力";
            break;
        case (uint32_t)CMD_SET_FULL_WEIGHT:
            qac_switch_result = "设置满载扭力";
            break;
        case (uint32_t)CMD_RESTORE_FACTORY:
            qac_switch_result = "恢复出厂设置";
            break;
        case (uint32_t)CMD_MAINTENANCE_MODE:
            qac_switch_result = "开启维护模式";
            break;
        case (uint32_t)CMD_CALIBRATE_TANKHEIGHT:
            qac_switch_result = "标定罐高";
            break;
        case (uint32_t)CMD_FORCE_MOVE_UP:
            qac_switch_result = "强制上行";
            break;
        case (uint32_t)CMD_FORCE_MOVE_DOWN:
            qac_switch_result = "强制下行";
            break;
        case (uint32_t)CMD_CALIBRATE_WATER:
            qac_switch_result = "标定水位";
            break;
        case (uint32_t)CMD_PAIR_NEAREST_WIRELESS_SLIPRING:
            qac_switch_result = "匹配最近无线滑环";
            break;
        case (uint32_t)CMD_MAINTENANCE_EXIT:
            qac_switch_result = "退出维护模式";
            break;
        case (uint32_t)CMD_CLEAR_ALL_RELAY_LATCHED_ALARMS:
            qac_switch_result = "清除全部继电器锁存报警";
            break;
        case (uint32_t)CMD_UNKNOWN:
            qac_switch_result = "未知命令";
            break;
        default:
            qac_switch_result = "非法配置";
            break;
        }
        break;
    case (uint16_t)offsetof(DeviceParameters, powerOnDefaultCommand):
        switch (value) {
        case (uint32_t)CMD_NONE_DEF:
            qac_switch_result = "无";
            break;
        case (uint32_t)CMD_BACK_ZERO_DEF:
            qac_switch_result = "回零点";
            break;
        case (uint32_t)CMD_FIND_OIL_DEF:
            qac_switch_result = "寻找液位";
            break;
        case (uint32_t)CMD_MONITOR_SINGLE_DEF:
            qac_switch_result = "单点监测";
            break;
        case (uint32_t)CMD_FOLLOW_WATER_DEF:
            qac_switch_result = "水位跟随";
            break;
        default:
            qac_switch_result = "非法配置";
            break;
        }
        break;
    case (uint16_t)offsetof(DeviceParameters, error_auto_back_zero):
    case (uint16_t)offsetof(DeviceParameters, error_stop_measurement):
    case (uint16_t)offsetof(DeviceParameters, refreshTankHeightFlag):
    case (uint16_t)offsetof(DeviceParameters, bottom_encoder_correction_enable):
    case (uint16_t)offsetof(DeviceParameters, requireBottomMeasurement):
    case (uint16_t)offsetof(DeviceParameters, requireWaterMeasurement):
    case (uint16_t)offsetof(DeviceParameters, requireSinglePointDensity):
        if (value == 0U) {
            qac_switch_result = "否";
            break;
        }
        if (value == 1U) {
            qac_switch_result = "是";
            break;
        }
        qac_switch_result = "非法配置";
        break;
    case (uint16_t)offsetof(DeviceParameters, position_source_auto_switch):
        if (value == 0U) {
            qac_switch_result = "禁用";
            break;
        }
        if (value == 1U) {
            qac_switch_result = "启用";
            break;
        }
        qac_switch_result = "非法配置";
        break;
    case (uint16_t)offsetof(DeviceParameters, position_count_mode):
        if (value == 0U) {
            qac_switch_result = "编码器";
            break;
        }
        if (value == 1U) {
            qac_switch_result = "电机";
            break;
        }
        qac_switch_result = "非法配置";
        break;
    case (uint16_t)offsetof(DeviceParameters, liquidLevelMeasurementMethod):
        switch (value) {
        case 0U:
            qac_switch_result = "相对频率";
            break;
        case 1U:
            qac_switch_result = "定频";
            break;
        case 2U:
            qac_switch_result = "密度找液位";
            break;
        case 3U:
            qac_switch_result = "超声预留";
            break;
        case 4U:
            qac_switch_result = "连续相对频率";
            break;
        case 5U:
            qac_switch_result = "连续定频";
            break;
        default:
            qac_switch_result = "非法配置";
            break;
        }
        break;
    case (uint16_t)offsetof(DeviceParameters, water_level_mode):
        qac_switch_result = (value == 0U) ? "低速模式" : "快速模式";
        break;
    case (uint16_t)offsetof(DeviceParameters, bottom_detect_mode):
        if (value == 0U) {
            qac_switch_result = "扭力";
            break;
        }
        if (value == 1U) {
            qac_switch_result = "角度";
            break;
        }
        qac_switch_result = "非法配置";
        break;
    case (uint16_t)offsetof(DeviceParameters, spreadMeasurementOrder):
        if (value == 0U) {
            qac_switch_result = "向上";
            break;
        }
        if (value == 1U) {
            qac_switch_result = "向下";
            break;
        }
        qac_switch_result = "非法配置";
        break;
    case (uint16_t)offsetof(DeviceParameters, spreadMeasurementMode):
        switch (value) {
        case 0U:
            qac_switch_result = "分布测量";
            break;
        case 1U:
            qac_switch_result = "国标测量";
            break;
        case 2U:
            qac_switch_result = "每米测量";
            break;
        case 3U:
            qac_switch_result = "区间测量";
            break;
        default:
            qac_switch_result = "非法配置";
            break;
        }
        break;
    case (uint16_t)offsetof(DeviceParameters, ao_output.work_mode):
        if (value == 0U) {
            qac_switch_result = "禁用";
            break;
        }
        if (value == 1U) {
            qac_switch_result = "4-20mA输出";
            break;
        }
        if (value == 2U) {
            qac_switch_result = "HART从站+输出";
            break;
        }
        qac_switch_result = "非法配置";
        break;
    default:
        qac_switch_result = NULL;
        break;
    }
    return qac_switch_result;
}

/**
 * @brief 把带枚举含义的参数格式化为“值(含义)”。
 *
 * @details 调用场景：复用在全量打印和 diff 打印中，保证同一字段显示一致。
 * @note 关键约束：缓冲区不足时由 snprintf 截断，不影响主流程执行。
 *
 * @param item 待显示或判断的菜单项元数据。该参数指向设备参数打印表项，包含字段偏移、名称、数值类型、枚举描述和输出策略。
 * @param value 待处理的带枚举含义的参数。
 * @param buffer 接收无符号参数格式化文本的可写字符缓冲区。
 * @param buffer_size buffer 的总容量，单位字节，包含字符串结尾的空字符空间。
 */
static void format_device_param_u32_value(const ParamPrintItem *item, uint32_t value, char *buffer, size_t buffer_size)
{
    const char *desc;

    if ((buffer == NULL) || (buffer_size == 0U)) {
        return;
    }

    desc = device_param_value_desc(item, value);
    if (desc != NULL) {
        (void)snprintf(buffer, buffer_size, "%lu(%s)", (uint32_t)value, desc);
    } else {
        (void)snprintf(buffer, buffer_size, "%lu", (uint32_t)value);
    }
}

/**
 * @brief 把带单位的参数格式化为工程值。
 *
 * @details 调用场景：普通 U32_UNIT 参数打印，补充电机电流和重跑次数的现场含义。
 * @note 关键约束：只做显示换算，不改变实际 IRUN 档位或重跑次数。
 *
 * @param item 待显示或判断的菜单项元数据。该参数指向设备参数打印表项，包含字段偏移、名称、数值类型、枚举描述和输出策略。
 * @param value 待处理的带单位的参数。
 * @param buffer 接收带工程单位参数文本的可写字符缓冲区。
 * @param buffer_size buffer 的总容量，单位字节，包含字符串结尾的空字符空间。
 */
static void format_device_param_u32_unit_value(const ParamPrintItem *item, uint32_t value, char *buffer, size_t buffer_size)
{
    static const uint16_t motor_current_rms_ma_table[] = {
        84U, 127U, 169U, 211U, 253U, 296U, 338U, 380U,
        422U, 465U, 507U, 549U, 591U, 634U, 676U, 718U,
        760U, 803U, 845U, 887U, 929U, 972U, 1014U, 1056U,
        1098U, 1141U, 1183U, 1225U, 1267U, 1310U, 1352U,
    };
    uint32_t rms_ma;

    if ((buffer == NULL) || (buffer_size == 0U)) {
        return;
    }
    if (item == NULL) {
        (void)snprintf(buffer, buffer_size, "%lu", (uint32_t)value);
        return;
    }

    if (item->offset == (uint16_t)offsetof(DeviceParameters, motor_current)) {
        if ((value >= MOTOR_CURRENT_MIN) && (value <= MOTOR_CURRENT_MAX)) {
            rms_ma = motor_current_rms_ma_table[value - MOTOR_CURRENT_MIN];
            (void)snprintf(buffer,
                           buffer_size,
                           "%lu IRUN(%.2f A)",
                           (uint32_t)value,
                           ((double_t)rms_ma) / 1000.0);
        } else {
            (void)snprintf(buffer, buffer_size, "%lu IRUN(非法配置)", (uint32_t)value);
        }
        return;
    }

    if (item->offset == (uint16_t)offsetof(DeviceParameters, fault_auto_recovery_retry_limit)) {
        if (value == 0U) {
            (void)snprintf(buffer, buffer_size, "0 次(关闭自动重跑)");
        } else {
            (void)snprintf(buffer, buffer_size, "%lu 次", (uint32_t)value);
        }
        return;
    }

    if (item->unit != NULL) {
        (void)snprintf(buffer, buffer_size, "%lu %s", (uint32_t)value, item->unit);
    } else {
        format_device_param_u32_value(item, value, buffer, buffer_size);
    }
}

/**
 * @brief 组合设备参数调试打印使用的分组与字段标签。
 *
 * @param item 待显示或判断的菜单项元数据。该参数指向设备参数打印表项，包含字段偏移、名称、数值类型、枚举描述和输出策略。
 * @param fallback_unit 参数元数据未提供单位时使用的只读兜底单位文本；允许为空字符串。
 * @param label 用于接收“参数分组.字段名”调试标签的目标字符缓冲区。
 * @param label_size 参数打印标签目标缓存的容量，单位字节。
 */
static void build_device_param_print_label(const ParamPrintItem *item, const char *fallback_unit, char *label, size_t label_size)
{
    (void)fallback_unit;

    if ((item == NULL) || (label == NULL) || (label_size == 0U)) {
        return;
    }

    (void)snprintf(label, label_size, "%s", item->name);
}

/**
 * @brief 按字段类型和工程单位打印一个设备参数项。
 *
 * @param params 完整设备参数只读快照；包含版本、结构长度、测量与协议配置、AO、继电器以及 CRC 等持久字段，函数不会修改该快照。
 * @param item 待显示或判断的菜单项元数据。该参数指向设备参数打印表项，包含字段偏移、名称、数值类型、枚举描述和输出策略。
 */
static void print_device_param_item(const DeviceParameters *params, const ParamPrintItem *item)
{
    uint32_t raw;
    int32_t signed_raw;
    char label[80];
    char value_text[96];

    if ((params == NULL) || (item == NULL)) {
        return;
    }

    if (item->type == PARAM_PRINT_TYPE_RELAY_BLOCK) {
        print_relay_alarm_params(params);
        return;
    }

    build_device_param_print_label(item, NULL, label, sizeof(label));

    switch (item->type) {
    case PARAM_PRINT_TYPE_U32:
        raw = device_param_item_read_u32(params, item);
        format_device_param_u32_value(item, raw, value_text, sizeof(value_text));
        (void)printf("  %-32s : %s\r\n", label, value_text);
        break;
    case PARAM_PRINT_TYPE_I32:
        signed_raw = device_param_item_read_i32(params, item);
        (void)printf("  %-32s : %ld\r\n", label, (int32_t)signed_raw);
        break;
    case PARAM_PRINT_TYPE_U32_UNIT:
        raw = device_param_item_read_u32(params, item);
        format_device_param_u32_unit_value(item, raw, value_text, sizeof(value_text));
        (void)printf("  %-32s : %s\r\n", label, value_text);
        break;
    case PARAM_PRINT_TYPE_I32_UNIT:
        signed_raw = device_param_item_read_i32(params, item);
        (void)printf("  %-32s : %ld %s\r\n", label, (int32_t)signed_raw, item->unit);
        break;
    case PARAM_PRINT_TYPE_HEX32:
        raw = device_param_item_read_u32(params, item);
        (void)printf("  %-32s : 0x%08lX\r\n", label, (uint32_t)raw);
        break;
    case PARAM_PRINT_TYPE_VERSION_TEXT:
        raw = device_param_item_read_u32(params, item);
        (void)printf("  %-32s : V%lu.%lu.%lu.%lu\r\n",
               label,
               (uint32_t)(raw >> 24),
               (uint32_t)((raw >> 16) & 0xFFU),
               (uint32_t)((raw >> 8) & 0xFFU),
               (uint32_t)(raw & 0xFFU));
        break;
    case PARAM_PRINT_TYPE_U32_01MM:
        raw = device_param_item_read_u32(params, item);
        (void)printf("  %-32s : %.1f mm\r\n", label, ((double_t)raw) / 10.0);
        break;
    case PARAM_PRINT_TYPE_I32_01MM:
        signed_raw = device_param_item_read_i32(params, item);
        (void)printf("  %-32s : %.1f mm\r\n", label, ((double_t)signed_raw) / 10.0);
        break;
    case PARAM_PRINT_TYPE_U32_001MM:
        raw = device_param_item_read_u32(params, item);
        (void)printf("  %-32s : %.3f mm\r\n", label, ((double_t)raw) / 1000.0);
        break;
    case PARAM_PRINT_TYPE_U32_01M_PER_MIN:
        raw = device_param_item_read_u32(params, item);
        (void)printf("  %-32s : %.2f m/min\r\n", label, ((double_t)raw) / 100.0);
        break;
    case PARAM_PRINT_TYPE_U32_01MA:
        raw = device_param_item_read_u32(params, item);
        (void)printf("  %-32s : %.2f mA\r\n", label, ((double_t)raw) / 100.0);
        break;
    case PARAM_PRINT_TYPE_U32_001PF:
        raw = device_param_item_read_u32(params, item);
        (void)printf("  %-32s : %.3f pF\r\n", label, ((double_t)raw) / 1000.0);
        break;
    case PARAM_PRINT_TYPE_U32_01PF:
        raw = device_param_item_read_u32(params, item);
        (void)printf("  %-32s : %.1f pF\r\n", label, ((double_t)raw) / 10.0);
        break;
    case PARAM_PRINT_TYPE_U32_DENSITY:
        raw = device_param_item_read_u32(params, item);
        (void)printf("  %-32s : %.2f kg/m3\r\n", label, ((double_t)raw) / 100.0);
        break;
    case PARAM_PRINT_TYPE_U32_OIL_LEVEL_THRESHOLD:
        raw = device_param_item_read_u32(params, item);
        if (device_param_is_density_level_method(params) != 0) {
            (void)printf("  %-32s : %.2f kg/m3\r\n", label, ((double_t)raw) / 100.0);
        } else {
            (void)printf("  %-32s : %lu Hz\r\n", label, (uint32_t)device_param_frequency_compat_threshold_hz(raw));
        }
        break;
    case PARAM_PRINT_TYPE_U32_DENSITY_OFFSET:
        raw = device_param_item_read_u32(params, item);
        (void)printf("  %-32s : %.2f kg/m3\r\n",
               label,
               (((double_t)raw) - (double_t)DENSITY_CORRECTION_BASE_RAW) / 100.0);
        break;
    case PARAM_PRINT_TYPE_U32_TEMP_OFFSET:
        raw = device_param_item_read_u32(params, item);
        (void)printf("  %-32s : %.1f C\r\n", label, (((double_t)raw) - 1000.0) / 10.0);
        break;
    case PARAM_PRINT_TYPE_U32_01C:
        raw = device_param_item_read_u32(params, item);
        (void)printf("  %-32s : %.1f C\r\n", label, ((double_t)raw) / 10.0);
        break;
    case PARAM_PRINT_TYPE_U32_000001_RATIO:
        raw = device_param_item_read_u32(params, item);
        (void)printf("  %-32s : %.6f\r\n", label, ((double_t)raw) / 1000000.0);
        break;
    default: /* No action. */
        break;
    }
}
/**
 * @brief 按打印表顺序分组输出允许完整展示的设备参数。
 *
 * @param params 完整设备参数只读快照；包含版本、结构长度、测量与协议配置、AO、继电器以及 CRC 等持久字段，函数不会修改该快照。
 */
static void print_device_params_items(const DeviceParameters *params)
{
    const char *current_group = NULL;
    uint32_t item_count = (uint32_t)(sizeof(g_device_param_print_table) / sizeof(g_device_param_print_table[0]));

    for (uint32_t loop_index = 0U; loop_index < item_count; loop_index++) {
        const ParamPrintItem *item = &g_device_param_print_table[loop_index];
        if ((((current_group == NULL)) ? 1 : (((strcmp(current_group, item->group) != 0)) ? 1 : 0))) {
            current_group = item->group;
            (void)printf("\r\n-- %s --\r\n", current_group);
        }
        print_device_param_item(params, item);
    }
}

/**
 * @brief 逐通道逐字段统计两份继电器报警配置的原始值差异。
 *
 * @param old_params 更新前的设备参数快照。
 * @param new_params 待提交的新设备参数快照。
 * @return 返回两份四路继电器报警配置中原始值不同的字段总数。
 */
static uint32_t count_relay_alarm_diff(const DeviceParameters *old_params, const DeviceParameters *new_params)
{
    uint32_t count = 0U;
    uint32_t item_count = (uint32_t)(sizeof(g_relay_param_print_table) / sizeof(g_relay_param_print_table[0]));

    for (uint32_t channel = 0U; channel < RELAY_ALARM_CHANNEL_COUNT; channel++) {
        const RelayAlarmConfig *old_cfg = &old_params->relayAlarm[channel];
        const RelayAlarmConfig *new_cfg = &new_params->relayAlarm[channel];
        for (uint32_t loop_index = 0U; loop_index < item_count; loop_index++) {
            const RelayParamPrintItem *item = &g_relay_param_print_table[loop_index];
            if (relay_param_item_read_u32(old_cfg, item) != relay_param_item_read_u32(new_cfg, item)) {
                count++;
            }
        }
    }
    return count;
}

/**
 * @brief 统计两份参数快照中可比较业务字段和继电器配置的差异。
 *
 * @param old_params 更新前的设备参数快照。
 * @param new_params 待提交的新设备参数快照。
 * @return 返回两份设备参数快照中业务字段及继电器配置的差异总数。
 */
static uint32_t count_device_params_diff(const DeviceParameters *old_params, const DeviceParameters *new_params)
{
    uint32_t count = 0U;
    uint32_t item_count = (uint32_t)(sizeof(g_device_param_print_table) / sizeof(g_device_param_print_table[0]));

    for (uint32_t loop_index = 0U; loop_index < item_count; loop_index++) {
        const ParamPrintItem *item = &g_device_param_print_table[loop_index];
        if (item->type == PARAM_PRINT_TYPE_RELAY_BLOCK) {
            count += count_relay_alarm_diff(old_params, new_params);
        } else if (device_param_item_can_diff(item) != 0) {
            if ((item->type == PARAM_PRINT_TYPE_I32) ||
                (item->type == PARAM_PRINT_TYPE_I32_UNIT) ||
                (item->type == PARAM_PRINT_TYPE_I32_01MM)) {
                if (device_param_item_read_i32(old_params, item) != device_param_item_read_i32(new_params, item)) {
                    count++;
                }
            } else if (device_param_item_read_u32(old_params, item) != device_param_item_read_u32(new_params, item)) {
                count++;
            } else { /* No action. */ }
        } else { /* No action. */ }
    }
    return count;
}

/**
 * @brief 按字段类型和工程单位打印单个参数的旧值与新值。
 *
 * @param old_params 更新前的设备参数快照。
 * @param new_params 待提交的新设备参数快照。
 * @param item 待显示或判断的菜单项元数据。该参数指向设备参数打印表项，包含字段偏移、名称、数值类型、枚举描述和输出策略。
 */
static void print_device_param_diff_item(const DeviceParameters *old_params, const DeviceParameters *new_params, const ParamPrintItem *item)
{
    uint32_t old_raw;
    uint32_t new_raw;
    int32_t old_signed;
    int32_t new_signed;
    char label[80];
    char old_text[96];
    char new_text[96];

    build_device_param_print_label(item, NULL, label, sizeof(label));

    if ((item->type == PARAM_PRINT_TYPE_I32) ||
        (item->type == PARAM_PRINT_TYPE_I32_UNIT) ||
        (item->type == PARAM_PRINT_TYPE_I32_01MM)) {
        old_signed = device_param_item_read_i32(old_params, item);
        new_signed = device_param_item_read_i32(new_params, item);
        if (item->type == PARAM_PRINT_TYPE_I32_01MM) {
            (void)printf("  %-32s : %.1f mm -> %.1f mm\r\n",
                   label,
                   ((double_t)old_signed) / 10.0,
                   ((double_t)new_signed) / 10.0);
        } else if (item->type == PARAM_PRINT_TYPE_I32_UNIT) {
            (void)printf("  %-32s : %ld %s -> %ld %s\r\n",
                   label,
                   (int32_t)old_signed,
                   item->unit,
                   (int32_t)new_signed,
                   item->unit);
        } else {
            (void)printf("  %-32s : %ld -> %ld\r\n", label, (int32_t)old_signed, (int32_t)new_signed);
        }
        return;
    }

    old_raw = device_param_item_read_u32(old_params, item);
    new_raw = device_param_item_read_u32(new_params, item);

    switch (item->type) {
    case PARAM_PRINT_TYPE_U32:
        format_device_param_u32_value(item, old_raw, old_text, sizeof(old_text));
        format_device_param_u32_value(item, new_raw, new_text, sizeof(new_text));
        (void)printf("  %-32s : %s -> %s\r\n", label, old_text, new_text);
        break;
    case PARAM_PRINT_TYPE_U32_UNIT:
        format_device_param_u32_unit_value(item, old_raw, old_text, sizeof(old_text));
        format_device_param_u32_unit_value(item, new_raw, new_text, sizeof(new_text));
        (void)printf("  %-32s : %s -> %s\r\n", label, old_text, new_text);
        break;
    case PARAM_PRINT_TYPE_HEX32:
        (void)printf("  %-32s : 0x%08lX -> 0x%08lX\r\n", label, (uint32_t)old_raw, (uint32_t)new_raw);
        break;
    case PARAM_PRINT_TYPE_U32_01MM:
        (void)printf("  %-32s : %.1f mm -> %.1f mm\r\n",
               label,
               ((double_t)old_raw) / 10.0,
               ((double_t)new_raw) / 10.0);
        break;
    case PARAM_PRINT_TYPE_U32_001MM:
        (void)printf("  %-32s : %.3f mm -> %.3f mm\r\n",
               label,
               ((double_t)old_raw) / 1000.0,
               ((double_t)new_raw) / 1000.0);
        break;
    case PARAM_PRINT_TYPE_U32_01M_PER_MIN:
        (void)printf("  %-32s : %.2f m/min -> %.2f m/min\r\n",
               label,
               ((double_t)old_raw) / 100.0,
               ((double_t)new_raw) / 100.0);
        break;
    case PARAM_PRINT_TYPE_U32_01MA:
        (void)printf("  %-32s : %.2f mA -> %.2f mA\r\n",
               label,
               ((double_t)old_raw) / 100.0,
               ((double_t)new_raw) / 100.0);
        break;
    case PARAM_PRINT_TYPE_U32_001PF:
        (void)printf("  %-32s : %.3f pF -> %.3f pF\r\n",
               label,
               ((double_t)old_raw) / 1000.0,
               ((double_t)new_raw) / 1000.0);
        break;
    case PARAM_PRINT_TYPE_U32_01PF:
        (void)printf("  %-32s : %.1f pF -> %.1f pF\r\n",
               label,
               ((double_t)old_raw) / 10.0,
               ((double_t)new_raw) / 10.0);
        break;
    case PARAM_PRINT_TYPE_U32_DENSITY:
        (void)printf("  %-32s : %.2f kg/m3 -> %.2f kg/m3\r\n",
               label,
               ((double_t)old_raw) / 100.0,
               ((double_t)new_raw) / 100.0);
        break;
    case PARAM_PRINT_TYPE_U32_OIL_LEVEL_THRESHOLD:
        if (device_param_is_density_level_method(new_params) != 0) {
            (void)printf("  %-32s : %.2f kg/m3 -> %.2f kg/m3\r\n",
                   label,
                   ((double_t)old_raw) / 100.0,
                   ((double_t)new_raw) / 100.0);
        } else {
            (void)printf("  %-32s : %lu Hz -> %lu Hz\r\n",
                   label,
                   (uint32_t)device_param_frequency_compat_threshold_hz(old_raw),
                   (uint32_t)device_param_frequency_compat_threshold_hz(new_raw));
        }
        break;
    case PARAM_PRINT_TYPE_U32_DENSITY_OFFSET:
        (void)printf("  %-32s : %.2f kg/m3 -> %.2f kg/m3\r\n",
               label,
               (((double_t)old_raw) - (double_t)DENSITY_CORRECTION_BASE_RAW) / 100.0,
               (((double_t)new_raw) - (double_t)DENSITY_CORRECTION_BASE_RAW) / 100.0);
        break;
    case PARAM_PRINT_TYPE_U32_TEMP_OFFSET:
        (void)printf("  %-32s : %.1f C -> %.1f C\r\n",
               label,
               (((double_t)old_raw) - 1000.0) / 10.0,
               (((double_t)new_raw) - 1000.0) / 10.0);
        break;
    case PARAM_PRINT_TYPE_U32_01C:
        (void)printf("  %-32s : %.1f C -> %.1f C\r\n",
               label,
               ((double_t)old_raw) / 10.0,
               ((double_t)new_raw) / 10.0);
        break;
    case PARAM_PRINT_TYPE_U32_000001_RATIO:
        (void)printf("  %-32s : %.6f -> %.6f\r\n",
               label,
               ((double_t)old_raw) / 1000000.0,
               ((double_t)new_raw) / 1000000.0);
        break;
    default:
        format_device_param_u32_value(item, old_raw, old_text, sizeof(old_text));
        format_device_param_u32_value(item, new_raw, new_text, sizeof(new_text));
        (void)printf("  %-32s : %s -> %s\r\n", label, old_text, new_text);
        break;
    }
}
/**
 * @brief 逐通道打印发生变化的继电器字段及枚举含义。
 *
 * @param old_params 更新前的设备参数快照。
 * @param new_params 待提交的新设备参数快照。
 */
static void print_relay_alarm_diff(const DeviceParameters *old_params, const DeviceParameters *new_params)
{
    uint32_t item_count = (uint32_t)(sizeof(g_relay_param_print_table) / sizeof(g_relay_param_print_table[0]));

    for (uint32_t channel = 0U; channel < RELAY_ALARM_CHANNEL_COUNT; channel++) {
        const RelayAlarmConfig *old_cfg = &old_params->relayAlarm[channel];
        const RelayAlarmConfig *new_cfg = &new_params->relayAlarm[channel];
        for (uint32_t loop_index = 0U; loop_index < item_count; loop_index++) {
            const RelayParamPrintItem *item = &g_relay_param_print_table[loop_index];
            uint32_t old_raw = relay_param_item_read_u32(old_cfg, item);
            uint32_t new_raw = relay_param_item_read_u32(new_cfg, item);
            if (old_raw == new_raw) {
                continue;
            }
            if (item->type == RELAY_PARAM_PRINT_FLOAT_RAW) {
                (void)printf("  继电器%lu.%-18s : %.1f -> %.1f\r\n",
                       (uint32_t)(channel + 1U),
                       item->name,
                       relay_alarm_raw_to_float(old_raw),
                       relay_alarm_raw_to_float(new_raw));
            } else {
                const char *old_desc = relay_param_value_desc(item, old_raw);
                const char *new_desc = relay_param_value_desc(item, new_raw);
                if ((old_desc != NULL) || (new_desc != NULL)) {
                    (void)printf("  继电器%lu.%-18s : %lu(%s) -> %lu(%s)\r\n",
                           (uint32_t)(channel + 1U),
                           item->name,
                           (uint32_t)old_raw,
                           (old_desc != NULL) ? old_desc : "未定义",
                           (uint32_t)new_raw,
                           (new_desc != NULL) ? new_desc : "未定义");
                } else {
                    (void)printf("  继电器%lu.%-18s : %lu -> %lu\r\n",
                           (uint32_t)(channel + 1U),
                           item->name,
                           (uint32_t)old_raw,
                           (uint32_t)new_raw);
                }
            }
        }
    }
}

/**
 * @brief 把参数打印场景转换成中文标签。
 *
 * @details 调用场景：上电、恢复出厂和人工全量打印的标题/结束行。
 * @note 关键约束：只影响串口打印文本，不改变参数内容和保存流程。
 *
 * @param stage 用于诊断日志或参数保存记录的 NUL 结尾阶段名称；标识本次输出对应的加载、比较、写入、回读或协议处理阶段。
 * @return 返回选中的参数打印场景转换成中文标签首地址；结果可能直接别名引用调用方输入，调用方继续持有其存储并负责保证生命周期。
 */
static const char *device_param_print_stage_name(const char *stage)
{
    if (stage == NULL) {
        return "人工";
    }
    if (strcmp(stage, "BOOT") == 0) {
        return "上电";
    }
    if (strcmp(stage, "FACTORY_RESET") == 0) {
        return "恢复出厂";
    }
    if (strcmp(stage, "MANUAL") == 0) {
        return "人工";
    }
    return stage;
}
/**
 * @brief 打印指定参数快照的上下文、完整字段表和结束标记。
 *
 * @param snapshot 已经通过校验的完整设备参数只读快照；用于按保存阶段打印关键字段和元数据，不会修改持久参数。
 * @param stage 用于诊断日志或参数保存记录的 NUL 结尾阶段名称；标识本次输出对应的加载、比较、写入、回读或协议处理阶段。
 * @param reason 用于诊断输出的 NUL 结尾只读原因文字；该文字补充错误发生背景，不代替函数另行记录或返回的数值错误码。
 * @param source 用于参数保存诊断的 NUL 结尾来源标签；区分启动加载、命令保存、迁移或其它调用路径。
 */
static void print_device_params_full(const DeviceParameters *snapshot,
                                     const char *stage,
                                     const char *reason,
                                     const char *source)
{
    DeviceParameters params;
    if (snapshot != NULL) {
        params = *snapshot;
    } else {
        params = g_deviceParams;
    }

    (void)printf("\r\n========================================\r\n");
    (void)printf("[参数][%s][全量] 设备参数全量打印\r\n", device_param_print_stage_name(stage));
    if (reason != NULL) {
        (void)printf("原因       : %s\r\n", reason);
    }
    if (source != NULL) {
        (void)printf("参数来源   : %s\r\n", source);
    }
    (void)printf("              设备参数\r\n");
    (void)printf("========================================\r\n");
    print_device_params_items(&params);
    (void)printf("========================================\r\n");
    (void)printf("[参数][%s][全量] 设备参数打印结束\r\n", device_param_print_stage_name(stage));
    (void)printf("========================================\r\n");
}

/**
 * @brief 打印保存来源以及参数版本、结构长度和 CRC。
 *
 * @param params 完整设备参数只读快照；包含版本、结构长度、测量与协议配置、AO、继电器以及 CRC 等持久字段，函数不会修改该快照。
 * @param source 用于参数保存诊断的 NUL 结尾来源标签；区分启动加载、命令保存、迁移或其它调用路径。
 */
static void print_device_params_save_meta(const DeviceParameters *params, const char *source)
{
    DeviceParameters snapshot;
    const DeviceParameters *print_params = params;

    if (print_params == NULL) {
        snapshot = g_deviceParams;
        print_params = &snapshot;
    }

    (void)printf("[参数][保存][成功] 保存结果=成功 | 位置=%s | 版本=%lu | 大小=%lu | CRC32=0x%08lX\r\n",
           (source != NULL) ? source : "未知",
           (uint32_t)print_params->param_version,
           (uint32_t)print_params->struct_size,
           (uint32_t)print_params->crc);
}

/**
 * @brief 按事件选择完整参数、保存元数据或跳过保存摘要的输出方式。
 *
 * @param event 设备参数打印事件类型，决定日志标题和附加字段。
 * @param params 完整设备参数只读快照；包含版本、结构长度、测量与协议配置、AO、继电器以及 CRC 等持久字段，函数不会修改该快照。
 * @param reason 用于诊断输出的 NUL 结尾只读原因文字；该文字补充错误发生背景，不代替函数另行记录或返回的数值错误码。
 * @param source 用于参数保存诊断的 NUL 结尾来源标签；区分启动加载、命令保存、迁移或其它调用路径。
 */
static void print_device_params_event(DeviceParamPrintEvent event, const DeviceParameters *params, const char *reason, const char *source)
{
    switch (event) {
    case PARAM_PRINT_BOOT_FULL:
#if DEVICE_PARAMS_BOOT_FULL_PRINT_ENABLE
        print_device_params_full(params, "BOOT", reason, source);
#endif
        break;
    case PARAM_PRINT_FACTORY_RESET_FULL:
        print_device_params_full(params, "FACTORY_RESET", reason, source);
        break;
    case PARAM_PRINT_MANUAL_FULL:
        print_device_params_full(params, "MANUAL", reason, source);
        break;
    case PARAM_PRINT_SAVE_META:
        print_device_params_save_meta(params, source);
        break;
    case PARAM_PRINT_SAVE_SKIP:
        (void)printf("[参数][保存][跳过] 设备参数未变化，跳过保存\r\n");
        break;
    default: /* No action. */
        break;
    }
}

/**
 * @brief 按统一场景入口打印设备参数。
 *
 * @details 调用场景：上电、恢复出厂、保存摘要和人工调试入口。
 * @note 关键约束：该函数会直接 printf，不应在中断上下文调用。
 *
 * @param event 设备参数打印事件类型，决定日志标题和附加字段。
 */
static void DeviceParams_PrintEvent(DeviceParamPrintEvent event)
{
    print_device_params_event(event, NULL, NULL, NULL);
}

/**
 * @brief 打印两份设备参数之间的差异。
 *
 * @details 调用场景：保存入口拿到旧参数快照和新参数镜像后统一输出。
 * @note 关键约束：该函数只打印、不修改参数、不写 FRAM。
 *
 * @param old_params 更新前的设备参数快照。
 * @param new_params 待提交的新设备参数快照。
 */
void DeviceParams_PrintDiff(const DeviceParameters *old_params, const DeviceParameters *new_params)
{
    uint32_t total_count;
    uint32_t item_count;

    if ((old_params == NULL) || (new_params == NULL)) {
        return;
    }

    total_count = count_device_params_diff(old_params, new_params);
    if (total_count == 0U) {
        return;
    }

    (void)printf("[参数][写入][成功] 参数写入完成，变更 %lu 项\r\n", (uint32_t)total_count);
    item_count = (uint32_t)(sizeof(g_device_param_print_table) / sizeof(g_device_param_print_table[0]));
    for (uint32_t loop_index = 0U; loop_index < item_count; loop_index++) {
        const ParamPrintItem *item = &g_device_param_print_table[loop_index];
        if (item->type == PARAM_PRINT_TYPE_RELAY_BLOCK) {
            print_relay_alarm_diff(old_params, new_params);
        } else if (device_param_item_can_diff(item) != 0) {
            if ((item->type == PARAM_PRINT_TYPE_I32) ||
                (item->type == PARAM_PRINT_TYPE_I32_UNIT)) {
                if (device_param_item_read_i32(old_params, item) != device_param_item_read_i32(new_params, item)) {
                    print_device_param_diff_item(old_params, new_params, item);
                }
            } else if (device_param_item_read_u32(old_params, item) != device_param_item_read_u32(new_params, item)) {
                print_device_param_diff_item(old_params, new_params, item);
            } else { /* No action. */ }
        } else { /* No action. */ }
    }
}

/**
 * @brief 记录 Modbus 写参前的设备参数快照。
 *
 * @details 调用场景：0x10 写入持久化参数区之前调用，供主循环延后保存时打印差异。
 * @note 关键约束：该函数只复制内存，不打印、不写 FRAM。
 *
 * @param params 完整设备参数只读快照；包含版本、结构长度、测量与协议配置、AO、继电器以及 CRC 等持久字段，函数不会修改该快照。
 */
void DeviceParams_CaptureWriteSnapshot(const DeviceParameters *params)
{
    if ((g_device_params_write_snapshot_valid == 0U) && (params != NULL)) {
        (void)memcpy(&g_device_params_write_snapshot, params, sizeof(DeviceParameters));
        g_device_params_write_snapshot_valid = 1U;
    }
}

/**
 * @brief 按业务分组完整打印当前设备参数快照。
 */
void print_device_params(void)
{
    DeviceParams_PrintEvent(PARAM_PRINT_MANUAL_FULL);
}
/* ========================= 测量结果打印（可选） ========================= */
/* 注: 该部分与参数结构无强耦合，仅保留你现有打印习惯；如果不需要可移除 */

/**
 * @brief 打印单个密度测点信息
 * @param title 输出标题
 * @param d     密度测点数据指针
 */
static void PrintDensity(const char *title, const DensityMeasurement *d)
{
    if ((d == NULL)) { return; }

    (void)printf("  [%s]\r\n", title);
    (void)printf("    温度: %lu\r\n", (uint32_t)d->temperature);
    (void)printf("    密度: %lu\r\n", (uint32_t)d->density);
    (void)printf("    标准密度: %lu\r\n", (uint32_t)d->standard_density);
    (void)printf("    VCF20: %lu\r\n", (uint32_t)d->vcf20);
    (void)printf("    计重密度: %lu\r\n", (uint32_t)d->weight_density);
    (void)printf("    温度位置: %lu\r\n", (uint32_t)d->temperature_position);
}

/**
 * @brief 打印完整测量结果。
 *
 * 空指针直接返回；有效快照按设备状态、调试数据、液位、水位、实高、单点测量、单点监测、密度分布和继电器报警运行态分区输出。
 * 密度分布同时打印平均值、点数和测量时液位；单点明细最多输出前十项，避免完整 200 点结果长时间占用调试串口。
 * 继电器部分逐通道打印报警输入值、HH、H、HH_H、L、LL、LL_L、综合故障和清除状态，便于将配置判断与实际输出链路对照。
 *
 * @param m 测量结果指针；指向待打印的完整快照，传入 NULL 时函数直接返回且不输出。
 */
void PrintMeasurementResult(const MeasurementResult *m)
{
    if ((m == NULL)) { return; }

    (void)printf("\r\n=====================【设备实时测量结果】=====================\r\n");

    /* 1. 设备状态 */
    (void)printf("【设备状态】\r\n");
    (void)printf("  工作模式: %lu\r\n", (uint32_t)m->device_status.work_mode);
    (void)printf("  设备状态: %d\r\n",  (int_fast32_t)m->device_status.device_state);
    (void)printf("  错误代码: %lu\r\n", (uint32_t)m->device_status.error_code);
    (void)printf("  当前指令: %d\r\n",  (int_fast32_t)m->device_status.current_command);
    (void)printf("  零点状态: %lu\r\n", (uint32_t)m->device_status.zero_point_status);

    (void)printf("--------------------------------------------------------------\r\n");

    /* 2. 调试数据 */
    (void)printf("【调试数据】\r\n");
    (void)printf("  编码值: %ld\r\n",        (int32_t)m->debug_data.current_encoder_value);
    (void)printf("  传感器位置: %ld mm\r\n", (int32_t)m->debug_data.sensor_position);
    (void)printf("  尺带长度: %ld mm\r\n",   (int32_t)m->debug_data.cable_length);
    (void)printf("  电机步进: %ld\r\n",      (int32_t)m->debug_data.motor_step);
    (void)printf("  电机距离: %ld (0.1mm)\r\n",(int32_t)m->debug_data.motor_distance);

    (void)printf("  当前频率: %lu Hz\r\n",   (uint32_t)m->debug_data.frequency);
    (void)printf("  温度: %.2f ℃\r\n",       (float_t)m->debug_data.temperature / 100.0f);
    (void)printf("  空气中频率: %lu Hz\r\n", (uint32_t)m->debug_data.air_frequency);
    (void)printf("  幅值: %lu\r\n",          (uint32_t)m->debug_data.current_amplitude);
    (void)printf("  水位电容快照(0.1pF): %lu\r\n",(uint32_t)m->debug_data.water_capacitance_x10);

    (void)printf("  当前扭力值: %lu\r\n",    (uint32_t)m->debug_data.current_weight);
    (void)printf("  扭力模块温度位模式: 0x%08lX\r\n",
           (uint32_t)m->debug_data.torque_temperature_bits);

    (void)printf("  X角度: %ld\r\n", (int32_t)m->debug_data.angle_x);
    (void)printf("  Y角度: %ld\r\n", (int32_t)m->debug_data.angle_y);

    (void)printf("  电机速度(0.01m/min): %lu\r\n", (uint32_t)m->debug_data.motor_speed);
    (void)printf("  电机状态: %lu (%s)\r\n",
           (uint32_t)m->debug_data.motor_state,
           (m->debug_data.motor_state == 0U) ? "停止" :
           ((m->debug_data.motor_state == 1U) ? "上行" :
           ((m->debug_data.motor_state == 2U) ? "下行" : "未知")));
    (void)printf("  磁零点电压: %.6f V\r\n", (double_t)m->debug_data.magnetic_zero_voltage);
    (void)printf("  动力黏度: %.6f cP\r\n", (double_t)m->debug_data.dynamic_viscosity_cp);
    (void)printf("  运动黏度: %.6f cSt\r\n", (double_t)m->debug_data.kinematic_viscosity_cst);
    (void)printf("  传感器供电电压: %.6f V\r\n", (double_t)m->debug_data.supply_voltage_v);

    (void)printf("--------------------------------------------------------------\r\n");

    /* 3. 液位测量 */
    (void)printf("【液位测量】\r\n");
    (void)printf("  跟随液位: %lu mm\r\n",   (uint32_t)m->oil_measurement.oil_level);
    (void)printf("  空气频率: %lu Hz\r\n",   (uint32_t)m->oil_measurement.air_frequency);
    (void)printf("  油中频率: %lu Hz\r\n",   (uint32_t)m->oil_measurement.oil_frequency);
    (void)printf("  跟随频率: %lu Hz\r\n",   (uint32_t)m->oil_measurement.follow_frequency);
    (void)printf("  当前频率: %lu Hz\r\n",   (uint32_t)m->oil_measurement.current_frequency);

    (void)printf("--------------------------------------------------------------\r\n");

    /* 4. 水位测量 */
    (void)printf("【水位测量】\r\n");
    (void)printf("  水位值: %lu mm\r\n", (uint32_t)m->water_measurement.water_level);
    (void)printf("  零点电容: %.3f\r\n", m->water_measurement.zero_capacitance);
    (void)printf("  油区电容: %.3f\r\n", m->water_measurement.oil_capacitance);
    (void)printf("  当前电容: %.3f\r\n", m->water_measurement.current_capacitance);

    (void)printf("--------------------------------------------------------------\r\n");

    /* 5. 实高测量 */
    (void)printf("【实高测量】\r\n");
    (void)printf("  标定液位实高: %lu mm\r\n", (uint32_t)m->height_measurement.calibrated_liquid_level);
    (void)printf("  当前实高: %lu mm\r\n",     (uint32_t)m->height_measurement.current_real_height);

    (void)printf("--------------------------------------------------------------\r\n");

    /* 6. 单点密度测量 */
    (void)printf("【单点密度测量】\r\n");
    PrintDensity("单点测量", &m->single_point_measurement);

    /* 7. 单点监测 */
    (void)printf("【单点监测】\r\n");
    PrintDensity("单点监测", &m->single_point_monitoring);

    (void)printf("--------------------------------------------------------------\r\n");

    /* 8. 密度分布（概要） */
    (void)printf("【密度分布】\r\n");
    (void)printf("  平均温度: %lu\r\n",     (uint32_t)m->density_distribution.average_temperature);
    (void)printf("  平均密度: %lu\r\n",     (uint32_t)m->density_distribution.average_density);
    (void)printf("  平均计重密度: %lu\r\n", (uint32_t)m->density_distribution.average_weight_density);
    (void)printf("  测量点数: %lu\r\n",         (uint32_t)m->density_distribution.measurement_points);
    (void)printf("  测量时液位(0.1mm): %lu\r\n",(uint32_t)m->density_distribution.Density_oil_level);
    (void)printf("  测量时液位(实际): %.1f mm\r\n",
           (double_t)m->density_distribution.Density_oil_level / 10.0);

    (void)printf("  --- 单点数据（仅打印前10个）---\r\n");
    for (uint32_t i = 0; (i < 10U) && (i < m->density_distribution.measurement_points); i++)
    {
        const DensityMeasurement *d = &m->density_distribution.single_density_data[i];
        (void)printf("    [%02lu] 温度=%lu 密度=%lu 标密=%lu VCF=%lu 重量密度=%lu 位置=%lu\r\n",
               (uint32_t)i,
               (uint32_t)d->temperature,
               (uint32_t)d->density,
               (uint32_t)d->standard_density,
               (uint32_t)d->vcf20,
               (uint32_t)d->weight_density,
               (uint32_t)d->temperature_position);
    }

    (void)printf("--------------------------------------------------------------\r\n");
    (void)printf("【继电器报警输出运行态】\r\n");
    for (uint32_t channel = 0U; channel < RELAY_ALARM_CHANNEL_COUNT; channel++) {
        const RelayAlarmRuntimeState *state = &m->relay_alarm_runtime[channel];
        (void)printf("  继电器%lu: value=%.1f HH=%lu H=%lu HH_H=%lu L=%lu LL=%lu LL_L=%lu any=%lu clear=%lu\r\n",
               (uint32_t)(channel + 1U),
               (double_t)state->alarm_value,
               (uint32_t)state->HH_alarm,
               (uint32_t)state->H_alarm,
               (uint32_t)state->HH_H_alarm,
               (uint32_t)state->L_alarm,
               (uint32_t)state->LL_alarm,
               (uint32_t)state->LL_L_alarm,
               (uint32_t)state->any_error,
               (uint32_t)state->clear_alarm);
    }

    (void)printf("========================【打印结束】========================\r\n");
}
/**
 * @brief 将上电默认指令枚举映射为实际测量命令枚举。
 * @param def_cmd 待映射的上电默认指令枚举值。
 * @return 返回对应的 CommandType 测量命令；默认指令未定义或未建立映射时返回 CMD_UNKNOWN。
 */
CommandType DefaultCmd_To_MeasureCmd(DefaultCommandType def_cmd)
{
    CommandType qac_switch_result;

    switch (def_cmd) {

    case CMD_NONE_DEF:
        qac_switch_result = CMD_NONE;
        break;

    case CMD_BACK_ZERO_DEF:
        qac_switch_result = CMD_BACK_ZERO;
        break;

    case CMD_FIND_OIL_DEF:
        qac_switch_result = CMD_FIND_OIL;
        break;

    case CMD_MONITOR_SINGLE_DEF:
        qac_switch_result = CMD_MONITOR_SINGLE;
        break;

    case CMD_FOLLOW_WATER_DEF:
        qac_switch_result = CMD_FOLLOW_WATER;
        break;

    default:
        qac_switch_result = CMD_NONE;
        break;
    }
    return qac_switch_result;
}
