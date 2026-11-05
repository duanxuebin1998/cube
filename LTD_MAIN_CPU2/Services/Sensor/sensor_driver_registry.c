/*
 * 模块职责：把上层统一传感器操作映射到DSM、V3和DM4-V4实现。
 * 流程边界：本文件只做能力分派和协议适配，不负责上电识别、错误锁存或测量状态机。
 * DM4约束：类型14代表唯一物理身份，独立安全通信报文格式0x02（V2）由独立服务负责。
 */
#include <math.h>
#include "sensor_driver_registry.h"


#include "Protocols/Dsm/dsm_sensor_communication.h"
#include "Protocols/MultiparamV3/multiparam_v3_communication.h"
#include "Protocols/Dm4/V4/multiparam_v4_communication.h"
#include "Protocols/Dm4/V4/multiparam_v4_measurement.h"
#include "system_parameter.h"
#include "error_log.h"
#include <stdio.h>
#include "conditional_logic.h"
#include <string.h>
/*
 * 函数用途：把统一的密度模式操作适配到DSM协议实现。
 * 调用场景：SensorService通过DSM驱动操作表切换模式。
 * 关键约束：只转换返回类型，不增加重试、等待或错误翻译。
 */
static uint32_t SensorDriverDsm_EnableDensityMode(void)
{
    return (uint32_t)DSM_EnableDensityMode();
}

/*
 * 函数用途：把统一的液位模式操作适配到DSM协议实现。
 * 调用场景：SensorService通过DSM驱动操作表切换模式。
 * 关键约束：电机停稳和模式稳定等待由服务层负责，本函数不重复处理。
 */
static uint32_t SensorDriverDsm_EnableLevelMode(void)
{
    return (uint32_t)DSM_EnableLevelMode();
}

/*
 * 函数用途：把统一的密度组合量读取适配到DSM协议实现。
 * 调用场景：密度测量或部件诊断选择DSM驱动时。
 * 关键约束：输出顺序保持频率、密度、温度，不在驱动层应用整机修正。
 */
static uint32_t SensorDriverDsm_ReadDensity(float_t *frequency_hz,
                                            float_t *density_kg_m3,
                                            float_t *temperature_c)
{
    return (uint32_t)DSM_Read_Frequency_Density_Temp(frequency_hz,
                                                     density_kg_m3,
                                                     temperature_c);
}

/*
 * 函数用途：把统一的密度模式操作适配到多参数V3协议。
 * 调用场景：V3密度测量和部件诊断准备阶段。
 * 关键约束：只调用协议切换，不承担三秒稳定等待。
 */
static uint32_t SensorDriverV3_EnableDensityMode(void)
{
    return (uint32_t)MULTIPARAM_V3_SwitchToDensityMode();
}

/*
 * 函数用途：把统一的液位模式操作适配到多参数V3协议。
 * 调用场景：V3液位搜索、跟随和恢复阶段。
 * 关键约束：电机停稳和稳定等待由SensorService统一处理。
 */
static uint32_t SensorDriverV3_EnableLevelMode(void)
{
    return (uint32_t)MULTIPARAM_V3_SwitchToLevelMode();
}

/*
 * 函数用途：把统一的液位频率读取适配到多参数V3协议。
 * 调用场景：可靠液位频率读取选择V3驱动时。
 * 关键约束：不在适配层过滤0或6500Hz以上值，业务校验由服务层完成。
 */
static uint32_t SensorDriverV3_ReadLevelFrequency(uint32_t *frequency_hz)
{
    return (uint32_t)MULTIPARAM_V3_Read_LevelFrequency(frequency_hz);
}
/*
 * 函数用途：按旧V3顺序组合读取温度、密度和密度频率。
 * 调用场景：统一密度读取选择多参数V3驱动时。
 * 关键约束：温度、密度、频率依次执行，首个错误立即返回且不输出部分成功结果。
 */
static uint32_t SensorDriverV3_ReadDensity(float_t *frequency_hz,
                                           float_t *density_kg_m3,
                                           float_t *temperature_c)
{
    float_t frequency_45 = 0.0f;
    float_t frequency_22_5 = 0.0f;
    uint32_t result;

    /* 保留原V3部件参数读取顺序：温度 -> 密度 -> 三组频率，首个错误立即返回。 */
    result = (uint32_t)MULTIPARAM_V3_Read_Temperature(temperature_c);
    if (result == (uint32_t)NO_ERROR) {
        result = (uint32_t)MULTIPARAM_V3_Read_Density(density_kg_m3);
    }
    if (result == (uint32_t)NO_ERROR) {
        result = (uint32_t)MULTIPARAM_V3_Read_DensityFrequency(frequency_hz,
                                                               &frequency_45,
                                                               &frequency_22_5);
    }
    return result;
}

/*
 * 函数用途：在DM4主动上发期间取得一次交互窗口并执行模式命令。
 * 调用场景：驱动操作表切换密度或液位模式。
 * 关键约束：无论命令成功与否都尝试恢复原主动通信方式。
 */
static uint32_t SensorDriverV4_RunModeCommand(uint32_t (*command)(void))
{
    multiparam_v4_communication_mode_t original_mode;
    uint32_t command_result;
    uint32_t restore_result;

    if (command == NULL) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    original_mode = MULTIPARAM_V4_GetCommunicationMode();
    if (original_mode == MULTIPARAM_V4_COMMUNICATION_INTERACTIVE) {
        return command();
    }
    if (original_mode != MULTIPARAM_V4_COMMUNICATION_ACTIVE) {
        return (uint32_t)SENSOR_STREAM_STATE_ERROR;
    }
    command_result = MULTIPARAM_V4_EnterInteractive();
    if (command_result != (uint32_t)NO_ERROR) {
        return command_result;
    }
    command_result = command();
    /* 即使模式命令失败也恢复主动上发，避免诊断失败后UART6长期停在交互态。 */
    restore_result = MULTIPARAM_V4_EnterActive();
    if ((restore_result != (uint32_t)NO_ERROR) && (restore_result != (uint32_t)STATE_SWITCH)) {
        /* 本文件提示输出仅供观察，不参与动作或故障判断。 */ (void)printf("DM4模式事务收尾失败：命令结果=0x%08lX，主动接收恢复结果=0x%08lX，原因=%s\r\n",
            (uint32_t)command_result, (uint32_t)restore_result, ErrorLog_GetReasonByCode(restore_result));
    }
    return (command_result != (uint32_t)NO_ERROR) ? command_result : restore_result;
}

/*
 * 函数用途：通过V4交互窗口切换DM4到密度模式。
 * 调用场景：统一服务层请求DM4密度模式时。
 * 关键约束：由RunModeCommand负责主动/交互切换及失败后的主动流恢复。
 */
static uint32_t SensorDriverV4_EnableDensityMode(void)
{
    return SensorDriverV4_RunModeCommand(&MULTIPARAM_V4_SelectDensityMode);
}

/*
 * 函数用途：通过V4交互窗口切换DM4到液位模式。
 * 调用场景：统一服务层请求DM4液位模式时。
 * 关键约束：D/S只调整测量模式；测水和零点霍尔仍由各自独立开关维护。
 */
static uint32_t SensorDriverV4_EnableLevelMode(void)
{
    return SensorDriverV4_RunModeCommand(&MULTIPARAM_V4_SelectLevelMode);
}

/*
 * 函数用途：根据最新主动快照判断指定独立功能是否已经处于期望状态。
 * 调用场景：发送L/C功能命令前避免重复翻转非幂等开关。
 * 关键约束：快照必须新鲜且通信处于主动模式；功能开关不依赖当前测量模式。
 */
static uint8_t SensorDriverV4_ActiveFeatureMatches(uint8_t water_feature,
                                                   uint8_t enabled)
{
    multiparam_v4_snapshot_t snapshot;
    uint8_t actual_enabled;

    if (MULTIPARAM_V4_GetCommunicationMode() != MULTIPARAM_V4_COMMUNICATION_ACTIVE) {
        return 0U;
    }
    if (((
            (MULTIPARAM_V4_CopyLatestSnapshot(&snapshot) != (uint32_t)NO_ERROR)) ? 1 : ((
            ((HAL_GetTick() - snapshot.received_tick) > MULTIPARAM_V4_ACTIVE_TIMEOUT_MS)) ? 1 : 0))) {
        return 0U;
    }
    actual_enabled = (water_feature != 0U)
                         ? snapshot.water_enabled
                         : snapshot.magnetic_zero_enabled;
    return ((actual_enabled == ((enabled != 0U) ? 1U : 0U)) ? 1U : 0U);
}

/*
 * 函数用途：在V4主动上发期间取得交互窗口并执行一次功能状态调整。
 * 调用场景：水位电容或零点霍尔需要使能、关闭时。
 * 关键约束：功能命令结果优先返回；无论成功失败都尝试恢复原主动通信方式。
 */
static uint32_t SensorDriverV4_RunFeatureCommand(uint32_t (*command)(uint8_t feature_enabled),
                                                 uint8_t enabled)
{
    multiparam_v4_communication_mode_t original_mode;
    uint32_t command_result;
    uint32_t restore_result;

    if (command == NULL) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    original_mode = MULTIPARAM_V4_GetCommunicationMode();
    if (original_mode == MULTIPARAM_V4_COMMUNICATION_INTERACTIVE) {
        return command(enabled);
    }
    if (original_mode != MULTIPARAM_V4_COMMUNICATION_ACTIVE) {
        return (uint32_t)SENSOR_STREAM_STATE_ERROR;
    }
    command_result = MULTIPARAM_V4_EnterInteractive();
    if (command_result != (uint32_t)NO_ERROR) {
        return command_result;
    }
    command_result = command(enabled);
    /* 功能开关在传感器端保持；这里只恢复通信方式，不在读取完成后关闭功能。 */
    restore_result = MULTIPARAM_V4_EnterActive();
    if ((restore_result != (uint32_t)NO_ERROR) && (restore_result != (uint32_t)STATE_SWITCH)) {
        (void)printf("DM4功能事务收尾失败：命令结果=0x%08lX，主动接收恢复结果=0x%08lX，原因=%s\r\n",
            (uint32_t)command_result, (uint32_t)restore_result, ErrorLog_GetReasonByCode(restore_result));
    }
    return (command_result != (uint32_t)NO_ERROR) ? command_result : restore_result;
}

/*
 * 函数用途：把DM4测水功能调整为明确状态并避免无效重复命令。
 * 调用场景：读取水位电容前或维护调试显式设置功能时。
 * 关键约束：目标状态先由主动快照确认；不改变测量模式或另一个独立功能。
 */
static uint32_t SensorDriverV4_SetWaterEnabled(uint8_t enabled)
{
    uint8_t target = (enabled != 0U) ? 1U : 0U;

    if (SensorDriverV4_ActiveFeatureMatches(1U, target) != 0U) {
        return (uint32_t)NO_ERROR;
    }
    return SensorDriverV4_RunFeatureCommand(&MULTIPARAM_V4_EnsureWaterEnabled, target);
}

/*
 * 函数用途：把DM4零点霍尔功能调整为明确状态并避免无效重复命令。
 * 调用场景：读取磁零点电压前或维护调试显式设置功能时。
 * 关键约束：目标状态先由主动快照确认；不改变测量模式或另一个独立功能。
 */
static uint32_t SensorDriverV4_SetMagneticZeroEnabled(uint8_t enabled)
{
    uint8_t target = (enabled != 0U) ? 1U : 0U;

    if (SensorDriverV4_ActiveFeatureMatches(0U, target) != 0U) {
        return (uint32_t)NO_ERROR;
    }
    return SensorDriverV4_RunFeatureCommand(&MULTIPARAM_V4_EnsureMagneticZeroEnabled, target);
}

/*
 * 函数用途：在功能刚使能后等待读取器返回首个非陈旧值。
 * 调用场景：DM4水位电容和零点霍尔读取。
 * 关键约束：只重试SENSOR_DATA_STALE；命令切换立即退出，等待总时长受主动帧超时限制。
 */
static uint32_t SensorDriverV4_WaitForValue(uint32_t (*reader)(float_t *sample_value), float_t *value)
{
    uint32_t start_tick = HAL_GetTick();
    uint32_t result;
    bool retry;

    do {
        /* 使能后的旧快照可能还没有目标字段，等待第一帧新鲜有效值后再返回。 */
        result = reader(value);
        retry = false;
        if (result == (uint32_t)SENSOR_DATA_STALE) {
            /* 先处理命令切换，再检查超时；其他读数或错误直接返回。 */
            if (HasEffectiveCommandSwitchRequest()) {
                return (uint32_t)STATE_SWITCH;
            }
            retry = (HAL_GetTick() - start_tick) < MULTIPARAM_V4_ACTIVE_TIMEOUT_MS;
            if (retry) {
                HAL_Delay(MULTIPARAM_V4_ACTIVE_COMMAND_GUARD_MS);
            }
        }
    } while (retry);
    return result;
}

/*
 * 函数用途：确保DM4测水开启并读取首个新鲜水位电容值。
 * 调用场景：SensorService读取DM4水位电容。
 * 关键约束：读取结束后保持测水开启；使能或等待失败时传播原错误。
 */
static uint32_t SensorDriverV4_ReadWaterCapacitance(float_t *capacitance_pf)
{
    /* 协议层会先关闭零点霍尔再开启水位，保证两个密度模式功能不同时开启。 */
    uint32_t result = SensorDriverV4_SetWaterEnabled(1U);

    if (result == (uint32_t)NO_ERROR) {
        result = SensorDriverV4_WaitForValue(
            &MULTIPARAM_V4_MeasurementReadWaterCapacitance,
            capacitance_pf);
    }
    return result;
}

/*
 * 函数用途：确保DM4零点霍尔开启并读取首个新鲜电压值。
 * 调用场景：SensorService读取DM4磁零点辅助量。
 * 关键约束：读取结束后保持零点霍尔开启；协议层会先关闭互斥的测水功能。
 */
static uint32_t SensorDriverV4_ReadMagneticZeroVoltage(float_t *voltage_v)
{
    /* 协议层会先关闭水位再开启零点霍尔，功能阶段结束后保持零点霍尔开启。 */
    uint32_t result = SensorDriverV4_SetMagneticZeroEnabled(1U);

    if (result == (uint32_t)NO_ERROR) {
        result = SensorDriverV4_WaitForValue(
            &MULTIPARAM_V4_MeasurementReadMagneticZeroVoltage,
            voltage_v);
    }
    return result;
}

/*
 * 函数用途：读取DM4主动快照中的频率、密度、温度并执行物理范围校验。
 * 调用场景：统一密度读取选择DM4-V4驱动时。
 * 关键约束：无效浮点值由测量适配层处理；有限但越界的值返回响应格式异常。
 */
static uint32_t SensorDriverV4_ReadDensity(float_t *frequency_hz,
                                           float_t *density_kg_m3,
                                           float_t *temperature_c)
{
    uint32_t result = MULTIPARAM_V4_MeasurementReadDensity(frequency_hz,
                                                           density_kg_m3,
                                                           temperature_c);
    if ((result == (uint32_t)NO_ERROR) &&
        ((*frequency_hz < 0.0f) || (*frequency_hz > 6600.0f) ||
         (*density_kg_m3 < 0.0f) || (*density_kg_m3 > 3000.0f) ||
         (*temperature_c < -200.0f) || (*temperature_c > 300.0f))) {
        result = (uint32_t)SENSOR_RESP_FORMAT_ERROR;
    }
    return result;
}

/*
 * 函数用途：读取驱动的固定能力或运行时动态能力。
 * 调用场景：SensorService和部件诊断调用可选操作之前。
 * 关键约束：空驱动返回无能力；存在get_capabilities时以动态结果为准而非做并集。
 */
static uint32_t SensorDriver_GetCapabilities(const SensorDriverOps *driver)
{
    /* 驱动使用注册表中的固定能力位；独立报文格式0x02不经普通业务表分派。 */
    if (driver == NULL) {
        return (uint32_t)SENSOR_CAP_NONE;
    }
    return (driver->get_capabilities != NULL)
               ? driver->get_capabilities()
               : driver->capabilities;
}

/*
 * 函数用途：判断驱动是否完整具备指定能力位集合。
 * 调用场景：调用水位、姿态、供电或扩展诊断操作之前。
 * 关键约束：要求所有请求位都存在；空驱动通过GetCapabilities自然返回不支持。
 */
uint8_t SensorDriver_HasCapability(const SensorDriverOps *driver, uint32_t capability)
{
    return ((SensorDriver_GetCapabilities(driver) & capability) == capability) ? 1U : 0U;
}

/*
 * 函数用途：根据物理传感器类型返回唯一普通业务驱动操作表。
 * 调用场景：SensorRuntime每次分派业务操作或查询驱动类别时。
 * 关键约束：DM4物理类型固定为14；独立报文格式0x02不复用普通DM4驱动表。
 */
const SensorDriverOps *SensorDriverRegistry_Resolve(uint32_t sensor_type)
{
    /* 未识别状态的空驱动；所有能力关闭且没有协议回调。 */
    static const SensorDriverOps s_none_driver = {
        .kind = SENSOR_DRIVER_NONE,
        .capabilities = (uint32_t)SENSOR_CAP_NONE
    };

    /* DSM一代文本协议驱动表；能力与原DSM接口保持一致。 */
    static const SensorDriverOps s_dsm_driver = {
        .kind = SENSOR_DRIVER_DSM,
        .capabilities = (uint32_t)SENSOR_CAP_DENSITY | (uint32_t)SENSOR_CAP_LEVEL | (uint32_t)SENSOR_CAP_WATER |
                        (uint32_t)SENSOR_CAP_GYRO | (uint32_t)SENSOR_CAP_SUPPLY_VOLTAGE |
                        (uint32_t)SENSOR_CAP_DENSITY_ANALYSIS,
        .enable_density_mode = &SensorDriverDsm_EnableDensityMode,
        .enable_level_mode = &SensorDriverDsm_EnableLevelMode,
        .read_density = &SensorDriverDsm_ReadDensity,
        .read_level_frequency = &Read_Level_Frequency,
        .read_water_capacitance = &Read_Water_Capacitance,
        .read_gyro = &Read_Gyro_Angle,
        .read_supply_voltage = &Read_Sensor_Voltage,
        .read_density_analysis = &DSM_ReadDensityAnalysis
    };

    /* 多参数V3固定帧驱动表。 */
    static const SensorDriverOps s_v3_driver = {
        .kind = SENSOR_DRIVER_MULTIPARAM_V3,
        .capabilities = (uint32_t)SENSOR_CAP_DENSITY | (uint32_t)SENSOR_CAP_LEVEL,
        .enable_density_mode = &SensorDriverV3_EnableDensityMode,
        .enable_level_mode = &SensorDriverV3_EnableLevelMode,
        .read_density = &SensorDriverV3_ReadDensity,
        .read_level_frequency = &SensorDriverV3_ReadLevelFrequency
    };

    /* DM4普通V4协议驱动表，支持主动/交互以及密度模式互斥功能。 */
    static const SensorDriverOps s_v4_driver = {
        .kind = SENSOR_DRIVER_DM4,
        .capabilities = (uint32_t)SENSOR_CAP_DENSITY | (uint32_t)SENSOR_CAP_LEVEL | (uint32_t)SENSOR_CAP_WATER |
                        (uint32_t)SENSOR_CAP_GYRO | (uint32_t)SENSOR_CAP_MAGNETIC_ZERO |
                        (uint32_t)SENSOR_CAP_ACTIVE_REPORT,
        .enable_density_mode = &SensorDriverV4_EnableDensityMode,
        .enable_level_mode = &SensorDriverV4_EnableLevelMode,
        .read_density = &SensorDriverV4_ReadDensity,
        .read_level_frequency = &MULTIPARAM_V4_MeasurementReadLevelFrequency,
        .read_water_capacitance = &SensorDriverV4_ReadWaterCapacitance,
        .read_gyro = &MULTIPARAM_V4_MeasurementReadGyro,
        .read_magnetic_zero_voltage = &SensorDriverV4_ReadMagneticZeroVoltage
    };

    /* 未识别或保留类型统一返回空驱动，调用方通过能力位和空操作指针拒绝业务调用。 */
    const SensorDriverOps *qac_switch_result;

    /* 保留现有目标枚举宽度的低位投影及未识别传感器兜底。 */
    const uintmax_t sensor_code = sensor_type;
    SENSOR_TYPE selected_sensor;
    (void)memcpy((uint8_t *)&selected_sensor, (const uint8_t *)&sensor_code, sizeof(selected_sensor));
    switch (selected_sensor) {
    case DSM_SENSOR:
        qac_switch_result = &s_dsm_driver;
        break;
    case LTD_SENSOR:
        qac_switch_result = &s_v3_driver;
        break;
    case DM4_SENSOR:
        qac_switch_result = &s_v4_driver;
        break;
    default:
        qac_switch_result = &s_none_driver;
        break;
    }
    return qac_switch_result;
}

#if !defined(__BYTE_ORDER__) || !defined(__ORDER_LITTLE_ENDIAN__) || \
    (__BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__)
#error "Enum byte projection requires a little-endian target"
#endif
