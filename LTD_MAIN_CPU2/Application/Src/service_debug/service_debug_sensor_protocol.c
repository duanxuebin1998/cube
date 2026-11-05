/**
 * @file service_debug_sensor_protocol.c
 * @brief CPU2 串口维护命令的 V3/V4 传感器协议读取、写入和诊断实现。
 */

#include <stdint.h>
#include <math.h>
#include "service_debug_internal.h"
#include "Protocols/MultiparamV3/multiparam_v3_communication.h"
#include "Protocols/Dm4/V4/multiparam_v4_communication.h"
#include "sensor_service.h"
#include "sensor_runtime.h"
#include "system_parameter.h"

#include <stdio.h>
/* 维护提示尽力输出；输出返回值不参与动作或故障判断。 */
#include <stdlib.h>
#include <errno.h>
#include <string.h>
#include "conditional_logic.h"

/* 按原始位模式解释IEEE754单精度值，避免调试输出改变NaN/Inf语义。 */
/* 返回V4通信方式的现场可读名称。 */
static const char *TestCommand_V4CommunicationModeName(
    multiparam_v4_communication_mode_t mode)
{
    const char *qac_switch_result;

    switch (mode) {
    case MULTIPARAM_V4_COMMUNICATION_ACTIVE:
        qac_switch_result = "主动";
        break;
    case MULTIPARAM_V4_COMMUNICATION_INTERACTIVE:
        qac_switch_result = "交互";
        break;
    default:
        qac_switch_result = "未知";
        break;
    }
    return qac_switch_result;
}

/* 返回V4测量方式的现场可读名称。 */
static const char *TestCommand_V4MeasurementModeName(
    multiparam_v4_measurement_mode_t mode)
{
    const char *qac_switch_result;

    switch (mode) {
    case MULTIPARAM_V4_MEASUREMENT_DENSITY:
        qac_switch_result = "密度";
        break;
    case MULTIPARAM_V4_MEASUREMENT_LEVEL:
        qac_switch_result = "液位";
        break;
    default:
        qac_switch_result = "无效";
        break;
    }
    return qac_switch_result;
}


/**
 * @brief 将 V4 参数的 32 位原始字按单精度浮点格式还原。
 * @param raw 传感器参数帧中的原始 32 位字。
 * @return 返回按原始位模式解释得到的浮点值，不执行量程或有效性修正。
 */
static float_t TestCommand_V4RawToFloat(uint32_t raw)
{
    const uint32_t raw_bits = raw;
    float_t value;

    (void)memcpy((uint8_t *)&value, (const uint8_t *)&raw_bits, sizeof(value));
    return value;
}

/* 输出最近主动帧原包、头字段和P0至P14的三种原始解释。 */
static void TestCommand_PrintV4ActiveSnapshot(void)
{
    static const char *const parameter_names[MULTIPARAM_V4_ACTIVE_PARAMETER_COUNT] = {
        "软件版本", "协议版本", "状态字", "磁零点电压", "测量频率",
        "水电容", "温度", "密度", "动力粘度", "运动粘度",
        "供电电压", "X角", "Y角", "45度扫频周期平方均值",
        "22.5度扫频周期平方均值"
    };
    multiparam_v4_snapshot_t snapshot;
    uint32_t result = MULTIPARAM_V4_CopyLatestSnapshot(&snapshot);

    MULTIPARAM_V4_PrintActiveProbePacket("主动帧调试", result);
    if (result != (uint32_t)NO_ERROR) {
        (void)printf("V4主动帧\t解包失败\t错误码=0x%08lX\r\n",
               (uint32_t)result);
        return;
    }

    (void)printf("V4主动帧\t解包成功\t地址=%u\t序号=%u\t代次=%lu\t年龄=%lu ms"
           "\t模式=%s\t测水=%u\t磁零点=%u\t快扫完成=%u\t状态=0x%08lX\r\n",
           (uint_fast32_t)snapshot.address,
           (uint_fast32_t)snapshot.sequence,
           (uint32_t)snapshot.generation,
           (uint32_t)MULTIPARAM_V4_GetSnapshotAgeMs(),
           TestCommand_V4MeasurementModeName(snapshot.measurement_mode),
           (uint_fast32_t)snapshot.water_enabled,
           (uint_fast32_t)snapshot.magnetic_zero_enabled,
           (uint_fast32_t)snapshot.fast_sweep_completed,
           (uint32_t)snapshot.status_word);
    for (uint32_t loop_index = 0U; loop_index < MULTIPARAM_V4_ACTIVE_PARAMETER_COUNT; loop_index++) {
        uint32_t raw = snapshot.raw_parameter[loop_index];
        (void)printf("V4主动帧\tP%02lu=%s\tRAW=0x%08lX\tU32=%lu\tI32=%ld\tFLOAT=%.9g\r\n",
               (uint32_t)loop_index,
               parameter_names[loop_index],
               (uint32_t)raw,
               (uint32_t)raw,
               (int32_t)((int32_t)raw),
               (double_t)TestCommand_V4RawToFloat(raw));
    }
}

/* 输出V4主动接收、帧校验、序号和交互事务累计诊断。 */
static void TestCommand_PrintV4Diagnostics(void)
{
    multiparam_v4_diagnostics_t diagnostics;
    multiparam_v4_abnormal_frame_t abnormal_frame;
    uint32_t age = MULTIPARAM_V4_GetSnapshotAgeMs();
    uint32_t expected_frames;
    uint32_t loss_basis_points;

    MULTIPARAM_V4_GetDiagnostics(&diagnostics);
    MULTIPARAM_V4_GetLastAbnormalFrame(&abnormal_frame);
    expected_frames = (diagnostics.valid_frames > (UINT32_MAX - diagnostics.lost_frames))
                          ? UINT32_MAX
                          : (diagnostics.valid_frames + diagnostics.lost_frames);
    loss_basis_points = (expected_frames == 0U)
                            ? 0U
                            : (uint32_t)(((uint64_t)diagnostics.lost_frames * 10000U) /
                                         expected_frames);
    (void)printf("V4诊断\t通信=%s\t主动接收=%u\t快照年龄=%s",
           TestCommand_V4CommunicationModeName(MULTIPARAM_V4_GetCommunicationMode()),
           (uint_fast32_t)MULTIPARAM_V4_IsActiveReceiverRunning(),
           (age == UINT32_MAX) ? "无" : "有效");
    if (age != UINT32_MAX) {
        (void)printf("(%lu ms)", (uint32_t)age);
    }
    (void)printf("\r\n");
    (void)printf("V4诊断\t接收字节=%lu\t接收事件=%lu\t候选帧=%lu\t有效帧=%lu"
           "\t无线补零帧=%lu\tCRC错=%lu\t固定字段错=%lu\t地址错=%lu"
           "\t数值错=%lu\r\n",
           (uint32_t)diagnostics.received_bytes,
           (uint32_t)diagnostics.receive_events,
           (uint32_t)diagnostics.frames_seen,
           (uint32_t)diagnostics.valid_frames,
           (uint32_t)diagnostics.wireless_zero_padding_frames,
           (uint32_t)diagnostics.crc_errors,
           (uint32_t)diagnostics.fixed_field_errors,
           (uint32_t)diagnostics.address_errors,
           (uint32_t)diagnostics.value_errors);
    (void)printf("V4诊断\t短接收=%lu\t重同步=%lu\t重复帧=%lu\t乱序帧=%lu"
           "\t丢帧=%lu\t序号复位=%lu\t流溢出=%lu\r\n",
           (uint32_t)diagnostics.short_receive_events,
           (uint32_t)diagnostics.resync_events,
           (uint32_t)diagnostics.duplicate_frames,
           (uint32_t)diagnostics.out_of_order_frames,
           (uint32_t)diagnostics.lost_frames,
           (uint32_t)diagnostics.sequence_resets,
           (uint32_t)diagnostics.stream_overflows);
    (void)printf("V4诊断\tUART错=%lu\t接收重启错=%lu\t主动超时=%lu"
           "\t交互事务=%lu\t交互错误=%lu\r\n",
           (uint32_t)diagnostics.uart_errors,
           (uint32_t)diagnostics.receive_restart_errors,
           (uint32_t)diagnostics.timeout_events,
           (uint32_t)diagnostics.interactive_transactions,
           (uint32_t)diagnostics.interactive_errors);
    (void)printf("V4质量\t有效包=%lu\t预计包=%lu\t丢包=%lu\t丢包率=%lu.%02lu%%"
           "\t异常包/缺口=%lu\t连续异常=%lu\t最大连续=%lu\t告警次数=%lu\r\n",
           (uint32_t)diagnostics.valid_frames,
           (uint32_t)expected_frames,
           (uint32_t)diagnostics.lost_frames,
           (uint32_t)(loss_basis_points / 100U),
           (uint32_t)(loss_basis_points % 100U),
           (uint32_t)diagnostics.abnormal_frames,
           (uint32_t)diagnostics.consecutive_abnormal_frames,
           (uint32_t)diagnostics.max_consecutive_abnormal_frames,
           (uint32_t)diagnostics.quality_alarm_events);
    if (abnormal_frame.valid == 0U) {
        (void)printf("V4异常包\t无\r\n");
        return;
    }
    (void)printf("V4异常包\t错误码=0x%08lX\t错误名=%s\t长度=%u\t年龄=%lu ms\tHEX=",
           (uint32_t)abnormal_frame.error_code,
           ErrorLog_GetCodeName(abnormal_frame.error_code),
           (uint_fast32_t)abnormal_frame.length,
           (uint32_t)(HAL_GetTick() - abnormal_frame.received_tick));
    if (abnormal_frame.length == 0U) {
        (void)printf("<无原包>");
    } else {
        for (uint16_t loop_index = 0U; loop_index < abnormal_frame.length; loop_index++) {
            (void)printf("%02X%s", abnormal_frame.data[loop_index],
                   ((loop_index + 1U) < abnormal_frame.length) ? " " : "");
        }
    }
    (void)printf("\r\n");
}

/* 输出V4调试命令现场帮助。 */
static void TestCommand_PrintV4Help(void)
{
    (void)printf("V4调试\tV4P=广播探测R01，V4I/V4A=交互/主动通信，V4D/V4S=密度/液位模式\r\n");
    (void)printf("V4调试\tV4L=0|1=测水关闭/开启，V4M=0|1=磁零点关闭/开启（传感器C命令），V4O=解码R02\r\n");
    (void)printf("V4调试\tV4R=<0..25|65..160>=原始参数读取，V4W=<66..160>,<raw32> V4F=主动帧原包与P0-P14解包\r\n");
    (void)printf("V4调试\tV4G=通信质量与最近异常包，V4C=清零质量诊断；交互操作会打印每次TX/RX原包\r\n");
}

/* Check the runtime identity before executing protocol-specific diagnostics. */
static uint8_t TestCommand_RequireSensorProtocol(const uint8_t *command,
                                                  uint8_t require_v4)
{
    if (SensorRuntime_IsDetectionValid() == 0U) {
        (void)printf("ERR cmd=%s reason=DETECTION_INVALID\r\n",
               (const char *)command);
        (void)printf("传感器协议维护\t请求被拒绝\t原因：本次传感器身份未确认\r\n");
        return 0U;
    }

    if (require_v4 == 0U) {
        if (g_deviceParams.sensorType != (uint32_t)LTD_SENSOR) {
            (void)printf("ERR cmd=%s reason=NOT_V3_SENSOR type=%lu\r\n",
                   (const char *)command,
                   (uint32_t)g_deviceParams.sensorType);
            (void)printf("传感器协议维护\t请求被拒绝\t原因：当前传感器不支持V3维护\r\n");
            return 0U;
        }
        return 1U;
    }

    /* DM4普通协议诊断只校验持久化设备类型；SensorSafe报文格式0x02由独立服务管理。 */
    if (g_deviceParams.sensorType != (uint32_t)DM4_SENSOR) {
        (void)printf("ERR cmd=%s reason=NOT_V4_SENSOR type=%lu\r\n",
               (const char *)command,
               (uint32_t)g_deviceParams.sensorType);
        (void)printf("传感器协议维护\t请求被拒绝\t原因：当前传感器不支持V4维护\r\n");
        return 0U;
    }
    return 1U;
}
/**
 * @brief 按 V3 参数号执行只读诊断并打印原始结果。
 * @param parameter V3 参数号；仅支持维护命令白名单中的参数。
 * @return 传感器读取结果；不支持的参数返回 SYSTEM_CALL_CONDITION_ERROR。
 */
static int_fast32_t TestCommand_ReadV3Parameter(uint32_t parameter)
{
    int_fast32_t result = (int32_t)SYSTEM_CALL_CONDITION_ERROR;
    float_t float_value = 0.0f;
    int32_t int_value = 0;
    uint32_t frequency = 0U;

    switch (parameter) {
    case 0UL:
        result = MULTIPARAM_V3_Read_SoftwareVersion(&float_value);
        break;
    case 4UL:
        result = MULTIPARAM_V3_Read_LevelFrequency(&frequency);
        break;
    case 6UL:
        result = MULTIPARAM_V3_Read_Temperature(&float_value);
        break;
    case 7UL:
        result = MULTIPARAM_V3_Read_Density(&float_value);
        break;
    case 8UL:
        result = MULTIPARAM_V3_Read_DynamicViscosity(&float_value);
        break;
    case 9UL:
        result = MULTIPARAM_V3_Read_KinematicViscosity(&float_value);
        break;
    case 17UL:
        result = MULTIPARAM_V3_Read_MeanSquare45(&float_value);
        break;
    case 18UL:
        result = MULTIPARAM_V3_Read_MeanSquare22p5(&float_value);
        break;
    case 22UL:
        /* Keep zero as a valid debug value; this is a raw compatibility read. */
        result = MULTIPARAM_V3_Read_IntParam(0x16U, &int_value);
        break;
    default: /* No action. */
        break;
    }

    (void)printf("V3 result R%02lu=0x%08lX",
           parameter,
           (uint32_t)result);
    if (result == (int32_t)NO_ERROR) {
        if (parameter == 4UL) {
            (void)printf(" VALUE=%lu", (uint32_t)frequency);
        } else if (parameter == 22UL) {
            (void)printf(" VALUE=%ld", (int32_t)int_value);
        } else {
            (void)printf(" VALUE=%.9g", (double_t)float_value);
        }
    }
    (void)printf("\r\n");
    return result;
}

/**
 * @brief 判断 V3 参数在线路上是否按 32 位整数解释。
 * @param parameter V3 参数号。
 * @return 整数参数返回 1，浮点参数返回 0。
 */
static uint8_t TestCommand_V3ParamIsInteger(uint32_t parameter)
{
    return ((((parameter >= 20UL) && (parameter <= 24UL)) ||
                     (parameter == 107UL) ||
                     (parameter == 108UL)) ? 1U : 0U);
}

/**
 * @brief 回读刚写入的 V3 参数并打印类型、数值和原始位模式。
 * @param parameter 已完成写入的 V3 参数号。
 * @return 参数回读结果。
 */
static int_fast32_t TestCommand_VerifyV3Write(uint32_t parameter)
{
    int_fast32_t result;
    uint32_t raw_value = 0U;

    if (TestCommand_V3ParamIsInteger(parameter) != 0U) {
        int32_t value = 0;
        result = MULTIPARAM_V3_Read_IntParam((uint8_t)parameter, &value);
        raw_value = (uint32_t)value;
        (void)printf("V3 verify param=%lu type=int value=%ld raw=0x%08lX result=0x%08lX\r\n",
               parameter,
               (int32_t)value,
               (uint32_t)raw_value,
               (uint32_t)result);
    } else {
        float_t value = 0.0f;
        result = MULTIPARAM_V3_Read_FloatParam((uint8_t)parameter, &value);
        (void)memcpy((uint8_t *)&raw_value, (const uint8_t *)&value, sizeof(raw_value));
        (void)printf("V3 verify param=%lu type=float value=%.9g raw=0x%08lX result=0x%08lX\r\n",
               parameter,
               (double_t)value,
               (uint32_t)raw_value,
               (uint32_t)result);
    }
    return result;
}

/**
 * @brief 解析并执行 V3W 直接写参数维护命令，成功写入后立即回读复核。
 * @param command 已通过串口命令语法校验、以 NUL 结尾的命令文本。
 * @return 命令已消费返回 1；格式、范围或传感器错误通过日志报告。
 * @note 本函数会真实改写传感器参数，仅允许在受控维护场景调用。
 */
static uint8_t TestCommand_HandleV3Write(const uint8_t *command)
{
    const char *cursor;
    char *end;
    uint32_t parameter;
    double_t parsed_value;
    uint32_t raw_value;
    int_fast32_t result;

    cursor = (const char *)&command[4];
    errno = 0;
    parameter = strtoul(cursor, &end, 10);
    if ((errno != 0) || (end == cursor) || (*end != ',')) {
        (void)printf("ERR cmd=%s reason=WRITE_FORMAT\r\n", (const char *)command);
        (void)printf("传感器协议维护\t请求被拒绝\t原因：写参数格式不正确\r\n");
        return 1U;
    }
    cursor = &end[1];
    bool value_valid = false;
    errno = 0;
    parsed_value = strtod(cursor, &end);
    /* 转换错误先判定，只有格式完整才调用有限性检查。 */
    if (errno == 0) {
        if ((end != cursor) && (*end == '\0')) {
            value_valid = (isfinite(parsed_value) != 0);
        }
    }
    if (!value_valid) {
        (void)printf("ERR cmd=%s reason=WRITE_VALUE_INVALID\r\n", (const char *)command);
        (void)printf("传感器协议维护\t请求被拒绝\t原因：写入数值无效\r\n");
        return 1U;
    }

    if (TestCommand_V3ParamIsInteger(parameter) != 0U) {
        if (((
                (parsed_value < -2147483648.0)) ? 1 : ((((
                (((parsed_value > 4294967295.0)) ? 1 : (((floor(parsed_value) != parsed_value)) ? 1 : 0))) != 0)) ? 1 : 0))) {
            (void)printf("ERR cmd=%s reason=WRITE_VALUE_RANGE\r\n", (const char *)command);
            (void)printf("传感器协议维护\t请求被拒绝\t原因：写入数值超出允许范围\r\n");
            return 1U;
        }
        raw_value = (uint32_t)(int64_t)parsed_value;
    } else {
        float_t float_value = (float_t)parsed_value;
        if ((isfinite(float_value) == 0)) {
            (void)printf("ERR cmd=%s reason=WRITE_VALUE_RANGE\r\n", (const char *)command);
            (void)printf("传感器协议维护\t请求被拒绝\t原因：写入数值超出允许范围\r\n");
            return 1U;
        }
        (void)memcpy((uint8_t *)&raw_value, (const uint8_t *)&float_value, sizeof(raw_value));
    }

    (void)printf("V3 write direct param=%lu raw=0x%08lX\r\n",
           parameter,
           (uint32_t)raw_value);
    result = MULTIPARAM_V3_WriteRawParam((uint8_t)parameter, raw_value);
    (void)printf("V3 write result=0x%08lX\r\n", (uint32_t)result);
    (void)printf("V3参数维护\t写入调用返回=0x%08lX\t参数=%lu\t原始值=0x%08lX\r\n",
        (uint32_t)result, parameter, (uint32_t)raw_value);
    if (result == (int32_t)NO_ERROR) {
        result = TestCommand_VerifyV3Write(parameter);
        if (result != (int32_t)NO_ERROR) {
            (void)printf("V3 write verify failed result=0x%08lX\r\n", (uint32_t)result);
        }
    }
    return 1U;
}
/**
 * @brief 打印 V3 维护命令的紧凑帮助文本。
 */
static void TestCommand_PrintV3Help(void)
{
    (void)printf("V3维护帮助\tV3P探测，V3D切密度，V3L切液位，V3A读取全部，V3R读指定参数，V3W写参数后回读\r\n");
    (void)printf("V3 debug: V3P=probe V3D=density V3L=level V3A=all reads V3R=... V3W=20..114,value\r\n");
}

/**
 * @brief 分派 V3 探测、模式切换、参数读取和参数写入维护命令。
 * @param command 已完成基础收帧和语法分类的命令文本。
 * @return V3 命令已消费返回 1，非 V3 命令返回 0。
 */
uint8_t TestCommand_HandleV3(const uint8_t *command)
{
    uint32_t parameter;
    const char *cursor;
    static const uint32_t all_parameters[] = { 0UL, 4UL, 6UL, 7UL, 8UL, 9UL, 17UL, 18UL, 22UL };

    if ((command == NULL) || (command[0] != (uint8_t)'V') || (command[1] != (uint8_t)'3')) {
        return 0U;
    }
    if (command[2] == (uint8_t)'?') {
        TestCommand_PrintV3Help();
        return 1U;
    }
    if (TestCommand_RequireSensorProtocol(command, 0U) == 0U) {
        return 1U;
    }

    if (command[2] == (uint8_t)'W') {
        (void)TestCommand_HandleV3Write(command);
        return 1U;
    }
    if (command[2] == (uint8_t)'P') {
        int32_t sensor_id = 0;
        int_fast32_t result = MULTIPARAM_V3_Read_IntParam(0x16U, &sensor_id);
        (void)printf("V3 probe result=0x%08lX sensor_id=%ld\r\n",
               (uint32_t)result,
               (int32_t)sensor_id);
        (void)printf("V3协议维护\t探测返回=0x%08lX\t识别编号=%ld\r\n",
            (uint32_t)result, (int32_t)sensor_id);
        return 1U;
    }
    if (command[2] == (uint8_t)'D') {
        int_fast32_t result = MULTIPARAM_V3_SwitchToDensityMode();
        (void)printf("V3 mode=density result=0x%08lX\r\n", (uint32_t)result);
        (void)printf("V3协议维护\t切换密度模式返回=0x%08lX\r\n", (uint32_t)result);
        return 1U;
    }
    if (command[2] == (uint8_t)'L') {
        int_fast32_t result = MULTIPARAM_V3_SwitchToLevelMode();
        (void)printf("V3 mode=level result=0x%08lX\r\n", (uint32_t)result);
        (void)printf("V3协议维护\t切换液位模式返回=0x%08lX\r\n", (uint32_t)result);
        return 1U;
    }
    if (command[2] == (uint8_t)'A') {
        for (uint32_t loop_index = 0U;
             loop_index < (sizeof(all_parameters) / sizeof(all_parameters[0]));
             loop_index++) {
            (void)TestCommand_ReadV3Parameter(all_parameters[loop_index]);
        }
        return 1U;
    }
    if (command[2] == (uint8_t)'R') {
        cursor = (const char *)&command[4];
        char *end;
        errno = 0;
        parameter = strtoul(cursor, &end, 10);
        if ((errno != 0) || (end == cursor)) {
            (void)printf("传感器协议维护\t读取参数编号无效\r\n");
            return 1U;
        }
        (void)TestCommand_ReadV3Parameter(parameter);
        return 1U;
    }
    return 1U;
}

/**
 * @brief 按 32 位线路原值写入一个 V4 参数，并立即回读验证。
 * @param command 已通过串口命令语法校验、以 NUL 结尾的 V4W 命令文本。
 * @return 命令已消费返回 1；写入、回读或比对失败通过日志报告。
 * @note 写入前要求 V4 处于交互通信模式，本函数会真实改写传感器参数。
 */
static uint8_t TestCommand_HandleV4Write(const uint8_t *command)
{
    const char *cursor;
    char *end;
    uint32_t parameter;
    uint64_t parsed_raw;
    uint32_t raw_value;
    uint32_t readback = 0U;
    uint32_t result;
    uint32_t verify_result;

    if (MULTIPARAM_V4_GetCommunicationMode() !=
        MULTIPARAM_V4_COMMUNICATION_INTERACTIVE) {
        (void)printf("ERR cmd=%s reason=NOT_INTERACTIVE\r\n",
               (const char *)command);
        (void)printf("传感器协议维护\t请求被拒绝\t原因：当前通信方式不是交互模式\r\n");
        return 1U;
    }

    cursor = (const char *)&command[4];
    errno = 0;
    parameter = strtoul(cursor, &end, 10);
    if ((errno != 0) || (end == cursor) || (*end != ',')) {
        (void)printf("ERR cmd=%s reason=WRITE_FORMAT\r\n", (const char *)command);
        (void)printf("传感器协议维护\t请求被拒绝\t原因：写参数格式不正确\r\n");
        return 1U;
    }
    /* 新版末项为参数160；R65仍由通信模式切换入口管理。 */
    if ((parameter < 66UL) || (parameter > 160UL)) {
        (void)printf("ERR cmd=%s reason=WRITE_PARAMETER_RANGE\r\n", (const char *)command);
        (void)printf("传感器协议维护\t请求被拒绝\t原因：参数编号不在允许写入范围\r\n");
        return 1U;
    }

    cursor = &end[1];
    /* 先以 64 位解析再检查线路 32 位上限，避免 32 位 strtoul 先饱和而使检查失效。 */
    errno = 0;
    parsed_raw = strtoull(cursor, &end, 10);
    if ((errno != 0) || (end == cursor) || (*end != '\0') || (parsed_raw > (uint64_t)UINT32_MAX)) {
        (void)printf("ERR cmd=%s reason=WRITE_VALUE_RANGE\r\n", (const char *)command);
        (void)printf("传感器协议维护\t请求被拒绝\t原因：写入数值超出允许范围\r\n");
        return 1U;
    }
    raw_value = (uint32_t)parsed_raw;

    (void)printf("V4 write direct param=%lu raw=0x%08lX\r\n",
           parameter,
           (uint32_t)raw_value);
    MULTIPARAM_V4_SetProbeTraceEnabled(1U);
    result = MULTIPARAM_V4_WriteParamRaw((uint8_t)parameter, raw_value);
    verify_result = result;
    if (result == (uint32_t)NO_ERROR) {
        verify_result = MULTIPARAM_V4_ReadParamRaw((uint8_t)parameter, &readback);
        if (verify_result == (uint32_t)NO_ERROR) {
            (void)printf("V4 write verify param=%lu raw=0x%08lX result=0x%08lX\r\n",
                   parameter,
                   (uint32_t)readback,
                   (uint32_t)((readback == raw_value) ? NO_ERROR : SENSOR_RESP_FORMAT_ERROR));
            if (readback != raw_value) {
                verify_result = (uint32_t)SENSOR_RESP_FORMAT_ERROR;
            }
        } else {
            (void)printf("V4 write verify param=%lu result=0x%08lX\r\n",
                   parameter,
                   (uint32_t)verify_result);
        }
    }
    MULTIPARAM_V4_SetProbeTraceEnabled(0U);
    (void)printf("V4 write result=0x%08lX\r\n", (uint32_t)verify_result);
    (void)printf("V4参数维护\t写入及回读结束\t参数=%lu\t写入返回=0x%08lX\t复核返回=0x%08lX\r\n",
        parameter, (uint32_t)result, (uint32_t)verify_result);
    return 1U;
}

/**
 * @brief 分派 V4 探测、模式控制、功能控制、参数读写和状态读取维护命令。
 * @param command 已完成基础收帧和语法分类的命令文本。
 * @return V4 命令已消费返回 1，非 V4 命令返回 0。
 */
uint8_t TestCommand_HandleV4(const uint8_t *command)
{
    uint32_t result = (uint32_t)NO_ERROR;
    uint32_t raw = 0U;
    uint32_t status_word = 0U;
    uint32_t parameter = 0UL;
    float_t protocol_version = 0.0f;
    multiparam_v4_operating_state_t operating_state = {0};
    const char *operation = "未指定";
    uint8_t print_active_after = 0U;

    if ((command == NULL) || (command[0] != (uint8_t)'V') || (command[1] != (uint8_t)'4')) {
        return 0U;
    }
    if (command[2] == (uint8_t)'?') {
        TestCommand_PrintV4Help();
        return 1U;
    }
    if (TestCommand_RequireSensorProtocol(command, 1U) == 0U) {
        return 1U;
    }
    if (command[2] == (uint8_t)'W') {
        (void)TestCommand_HandleV4Write(command);
        return 1U;
    }
    if (command[2] == (uint8_t)'F') {
        TestCommand_PrintV4ActiveSnapshot();
        return 1U;
    }
    if (command[2] == (uint8_t)'G') {
        TestCommand_PrintV4Diagnostics();
        return 1U;
    }
    if (command[2] == (uint8_t)'C') {
        MULTIPARAM_V4_ClearDiagnostics();
        (void)printf("V4诊断\t累计计数、连续异常和异常包已清零，通信方式、主动接收和最近快照保持不变\r\n");
        TestCommand_PrintV4Diagnostics();
        return 1U;
    }

    if (command[2] == (uint8_t)'P') {
        operation = "广播探测R01";
        MULTIPARAM_V4_Deinit();
        MULTIPARAM_V4_Init(MULTIPARAM_V4_ANY_ADDRESS);
    }
    MULTIPARAM_V4_SetProbeTraceEnabled(1U);
    switch (command[2]) {
    case (uint8_t)'P':
        result = MULTIPARAM_V4_ProbeProtocolVersion(&protocol_version);
        break;
    case (uint8_t)'I':
        operation = "切换交互通信";
        result = MULTIPARAM_V4_EnterInteractive();
        break;
    case (uint8_t)'A':
        operation = "切换主动通信";
        result = MULTIPARAM_V4_EnterActive();
        print_active_after = 1U;
        break;
    case (uint8_t)'D':
        operation = "切换密度模式";
        result = MULTIPARAM_V4_SelectDensityMode();
        break;
    case (uint8_t)'S':
        operation = "切换液位模式";
        result = MULTIPARAM_V4_SelectLevelMode();
        break;
    case (uint8_t)'L': {
        operation = (command[4] == (uint8_t)'1') ? "开启测水" : "关闭测水";
        const int32_t enable_digit = (int32_t)command[4] - (int32_t)'0';
        result = MULTIPARAM_V4_EnsureWaterEnabled((uint8_t)enable_digit);
        break;
    }
    case (uint8_t)'M': {
        operation = (command[4] == (uint8_t)'1') ? "开启磁零点" : "关闭磁零点";
        const int32_t enable_digit = (int32_t)command[4] - (int32_t)'0';
        result = MULTIPARAM_V4_EnsureMagneticZeroEnabled((uint8_t)enable_digit);
        break;
    }
    case (uint8_t)'O':
        operation = "读取并解码R02";
        result = MULTIPARAM_V4_ReadOperatingState(&status_word, &operating_state);
        break;
    case (uint8_t)'R': {
        const char *parameter_text = (const char *)&command[4];
        char *end;
        operation = "读取原始参数";
        errno = 0;
        parameter = strtoul(parameter_text, &end, 10);
        if ((errno != 0) || (end == parameter_text)) {
            result = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
        } else {
            result = MULTIPARAM_V4_ReadParamRaw((uint8_t)parameter, &raw);
        }
        break;
    }
    default:
        result = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
        break;
    }
    MULTIPARAM_V4_SetProbeTraceEnabled(0U);

    (void)printf("V4调试\t操作=%s\t结果=0x%08lX\t通信=%s\t主动接收=%u\r\n",
           operation,
           (uint32_t)result,
           TestCommand_V4CommunicationModeName(MULTIPARAM_V4_GetCommunicationMode()),
           (uint_fast32_t)MULTIPARAM_V4_IsActiveReceiverRunning());
    if (((
            (result == (uint32_t)SENSOR_STREAM_STATE_ERROR)) ? ((
            (MULTIPARAM_V4_GetCommunicationMode() == MULTIPARAM_V4_COMMUNICATION_ACTIVE)) ? 1 : 0) : 0)) {
        (void)printf("V4调试\t当前处于主动通信，请先发送V4I取得交互窗口\r\n");
    }
    if ((command[2] == (uint8_t)'P') && (result == (uint32_t)NO_ERROR)) {
        (void)printf("V4调试\tR01协议版本=%.3f\r\n", (double_t)protocol_version);
    } else if ((command[2] == (uint8_t)'O') && (result == (uint32_t)NO_ERROR)) {
        (void)printf("V4状态\tR02=0x%08lX\t模式=%s\t测水=%u\t磁零点=%u"
               "\t扫频阶段=%u\t驱动阶段=%u\t温度新值=%u\t密度新值=%u\t粘度新值=%u"
               "\t姿态诊断=%u\t测水诊断=%u\t自激环路诊断=%u\t电压异常=%u\r\n",
               (uint32_t)status_word,
               TestCommand_V4MeasurementModeName(operating_state.measurement_mode),
               (uint_fast32_t)operating_state.water_enabled,
               (uint_fast32_t)operating_state.magnetic_zero_enabled,
               (uint_fast32_t)operating_state.sweep_stage,
               (uint_fast32_t)operating_state.drive_stage,
               (uint_fast32_t)((status_word >> 9U) & 1U),
               (uint_fast32_t)((status_word >> 10U) & 1U),
               (uint_fast32_t)((status_word >> 11U) & 1U),
               (uint_fast32_t)((status_word >> 12U) & 3U),
               (uint_fast32_t)((status_word >> 14U) & 3U),
               (uint_fast32_t)((status_word >> 16U) & 3U),
               (uint_fast32_t)((status_word >> 18U) & 1U));
    } else if ((command[2] == (uint8_t)'R') && (result == (uint32_t)NO_ERROR)) {
        (void)printf("V4参数\tR%02lu\tRAW=0x%08lX\tU32=%lu\tI32=%ld\tFLOAT=%.9g\r\n",
               parameter,
               (uint32_t)raw,
               (uint32_t)raw,
               (int32_t)((int32_t)raw),
               (double_t)TestCommand_V4RawToFloat(raw));
    } else { /* No action. */ }
    if ((print_active_after != 0U) && (result == (uint32_t)NO_ERROR)) {
        TestCommand_PrintV4ActiveSnapshot();
    }
    return 1U;
}
