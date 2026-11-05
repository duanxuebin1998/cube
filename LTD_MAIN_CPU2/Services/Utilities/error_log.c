#include "error_log.h"

#include "main.h"
#include "system_parameter.h"
#include <stdio.h>
#include "conditional_logic.h"

#define ERROR_LOG_RECENT_REPORT_WINDOW_MS 200U /* 错误日志重复上报抑制窗口，单位 ms。 */
#define ERROR_LOG_RETRY_VERBOSE_LIMIT 3U /* 重试日志详细打印次数上限。 */
#define ERROR_LOG_RETRY_PERIODIC_INTERVAL 60U /* 持续重试日志每 60 次保留一条。 */

static uint8_t s_error_log_recent_report_valid = 0U; /* 最近一次最终报错抑制记录是否有效；仅在已登记真实故障码和时间戳后置位。 */
static uint32_t s_error_log_recent_report_code = 0U; /* 最近一次已经输出最终报错的错误码，用于在短窗口内识别上下层重复上报。 */
static uint32_t s_error_log_recent_report_tick = 0U; /* 最近一次最终报错的 HAL 毫秒时刻，与错误码共同判断 ERROR_LOG_RECENT_REPORT_WINDOW_MS 抑制窗口。 */
/**
 * @brief 判断当前重试次数是否需要打印。
 * @note 短重试保留每次打印，长重试只打印首次和末次，避免现场日志刷屏。
 *
 * @param attempt 当前重试序号。
 * @param max 本次操作计划的最大尝试次数，用于判断首轮、末轮和限频日志是否应输出。
 * @return 1 表示当前重试次数需要打印；0 表示当前重试次数不需要打印。
 */
static uint8_t ErrorLog_ShouldPrintRetry(uint32_t attempt, uint32_t max)
{
    if (max == ERROR_LOG_RETRY_UNLIMITED) {
        return ((attempt <= 1U) ||
                ((attempt % ERROR_LOG_RETRY_PERIODIC_INTERVAL) == 0U)) ? 1U : 0U;
    }

    /* 短重试打印每一次；长重试只保留首轮和末轮，在保留恢复时间线的同时限制串口日志量。 */
    if ((max <= ERROR_LOG_RETRY_VERBOSE_LIMIT) || (attempt <= 1U) || (attempt >= max)) {
        return 1U;
    }

    return 0U;
}

/**
 * @brief 标记刚刚已经输出过的最终报错。
 * @note 用于短时间内抑制同一个错误码的重复最终报错日志。
 *
 * @param code 待判断、转换或上报的状态码。该值使用整机模块-原因编码，函数按职责映射模块、原因、名称或记录最近一次报告。
 */
static void ErrorLog_MarkRecentReport(uint32_t code)
{
    /* 正常结果和命令切换会清空最近报错标记，不能进入真实故障的重复抑制窗口。 */
    if ((code == (uint32_t)NO_ERROR) || (code == (uint32_t)STATE_SWITCH)) {
        s_error_log_recent_report_valid = 0U;
        return;
    }

    s_error_log_recent_report_code = code;
    s_error_log_recent_report_tick = HAL_GetTick();
    s_error_log_recent_report_valid = 1U;
}

/**
 * @brief 判断最近一次最终报错标记。
 *
 * @param code 待判断、转换或上报的状态码。该值使用整机模块-原因编码，函数按职责映射模块、原因、名称或记录最近一次报告。
 * @return 1 表示指定错误码刚刚已经打印过；0 表示需要继续打印。
 */
uint8_t ErrorLog_TakeRecentReport(uint32_t code)
{
    /* 尚未登记最近报错时直接判定为未重复，避免读取无效的错误码和时间戳。 */
    if (s_error_log_recent_report_valid == 0U) {
        return 0U;
    }

    /* 仅同一错误码且仍在 200 ms 抑制窗口内才视为重复；超时或换码后清除标记，允许新的最终报错输出。 */
    if (((
            (s_error_log_recent_report_code == code)) ? ((
            ((HAL_GetTick() - s_error_log_recent_report_tick) <= ERROR_LOG_RECENT_REPORT_WINDOW_MS)) ? 1 : 0) : 0)) {
        return 1U;
    }

    s_error_log_recent_report_valid = 0U;
    return 0U;
}

/**
 * @brief 保护普通文本字段，避免传入空指针导致 printf 异常。
 *
 * @param text 待规范化的 NUL 结尾诊断文字；空指针或空字符串按当前字段的默认占位文字处理。
 * @return 返回保护普通文本字段，避免传入空指针导致 printf 异常对应的只读文本首地址；内容由当前输入或语言配置选择，调用方不得修改或释放。
 */
static const char *ErrorLog_NonNull(const char *text)
{
    return (text != NULL) ? text : ERROR_LOG_TEXT_UNKNOWN;
}

/**
 * @brief 保护模块名字段，空指针时输出“未知”模块。
 *
 * @param text 待规范化的 NUL 结尾诊断文字；空指针或空字符串按当前字段的默认占位文字处理。
 * @return 返回保护模块名字段，空指针时输出“未知”模块对应的只读文本首地址；内容由当前输入或语言配置选择，调用方不得修改或释放。
 */
static const char *ErrorLog_ModuleText(const char *text)
{
    return (text != NULL) ? text : ERROR_LOG_MODULE_UNKNOWN;
}

/**
 * @brief 保护原因字段，空指针时输出“未知原因”。
 *
 * @param text 待规范化的 NUL 结尾诊断文字；空指针或空字符串按当前字段的默认占位文字处理。
 * @return 返回保护原因字段，空指针时输出“未知原因”对应的只读文本首地址；内容由当前输入或语言配置选择，调用方不得修改或释放。
 */
static const char *ErrorLog_ReasonText(const char *text)
{
    return (text != NULL) ? text : ERROR_LOG_REASON_UNKNOWN;
}

/**
 * @brief 保护处理动作字段，空指针时输出“未知处理”。
 *
 * @param text 待规范化的 NUL 结尾诊断文字；空指针或空字符串按当前字段的默认占位文字处理。
 * @return 返回保护处理动作字段，空指针时输出“未知处理”对应的只读文本首地址；内容由当前输入或语言配置选择，调用方不得修改或释放。
 */
static const char *ErrorLog_ActionText(const char *text)
{
    return (text != NULL) ? text : ERROR_LOG_ACTION_UNKNOWN;
}

/* 特定故障码到日志模块名称的覆盖映射；用于替代仅按故障码高字节推导出的默认模块名。 */
typedef struct {
    /* 故障码到日志模块名称的覆盖表项。 */
    uint32_t code; /* 需要覆盖默认模块归属的完整故障码。 */
    const char *module; /* 该故障码应显示和记录的中文模块名称。 */
} ErrorLogModuleOverride;

/**
 * @brief 根据逐码责任域和编号高位返回中文模块名。
 *
 * @param code 待判断、转换或上报的状态码。该值使用整机模块-原因编码，函数按职责映射模块、原因、名称或记录最近一次报告。
 * @return 返回根据逐码责任域和编号高位返回中文模块名对应的只读文本首地址；内容由当前输入或语言配置选择，调用方不得修改或释放。
 */
const char *ErrorLog_GetModuleByCode(uint32_t code)
{
    /**
     * @brief 登记不能仅按编号高位判断的主责任模块。
     *
     * @details 调用场景：最终报错需要区分无线通信、软件内部和模拟量输出时使用。
     * @note 关键约束：无线专用码仍显示滑环通信模块，其余故障按新版编号责任域归类。
     */
    static const ErrorLogModuleOverride s_error_log_module_overrides[] = {
        {(uint32_t)SLIPRING_COMM_FAIL, ERROR_LOG_MODULE_SLIPRING_COMM},
        {(uint32_t)SLIPRING_SIGNAL_WEAK, ERROR_LOG_MODULE_SLIPRING_COMM},
        {(uint32_t)WIRELESS_HOST_COMM_TIMEOUT, ERROR_LOG_MODULE_SLIPRING_COMM},
        {(uint32_t)WIRELESS_SLAVE_COMM_TIMEOUT, ERROR_LOG_MODULE_SLIPRING_COMM},
        {(uint32_t)WIRELESS_RESP_FORMAT_ERROR, ERROR_LOG_MODULE_SLIPRING_COMM},
    };

    uint32_t local_index;

    for (local_index = 0U;
         local_index < (uint32_t)(sizeof(s_error_log_module_overrides) / sizeof(s_error_log_module_overrides[0]));
         local_index++) {
        if (s_error_log_module_overrides[local_index].code == code) {
            return s_error_log_module_overrides[local_index].module;
        }
    }

    const char *qac_switch_result;

    switch (code & 0xFFFF0000UL) {
    case 0x000B0000UL:
        qac_switch_result = ERROR_LOG_MODULE_MOTOR;
        break;
    case 0x000C0000UL:
        qac_switch_result = ERROR_LOG_MODULE_ENCODER;
        break;
    case 0x000D0000UL:
        qac_switch_result = ERROR_LOG_MODULE_SENSOR;
        break;
    case 0x000E0000UL:
    case 0x000F0000UL:
        qac_switch_result = ERROR_LOG_MODULE_MEASURE;
        break;
    case 0x00110000UL:
        qac_switch_result = ERROR_LOG_MODULE_PARAM;
        break;
    case 0x00120000UL:
        qac_switch_result = ERROR_LOG_MODULE_WEIGHT;
        break;
    case 0x00140000UL:
        qac_switch_result = ERROR_LOG_MODULE_COMM;
        break;
    case 0x00150000UL:
        qac_switch_result = ERROR_LOG_MODULE_AO_OUTPUT;
        break;
    case 0x00160000UL:
    case 0x00170000UL:
        qac_switch_result = ERROR_LOG_MODULE_SYSTEM;
        break;
    default:
        qac_switch_result = ERROR_LOG_MODULE_UNKNOWN;
        break;
    }
    return qac_switch_result;
}

/**
 * @brief 根据具体错误码返回中文故障原因。
 * @note 优先匹配具体错误码，未覆盖时再按错误大类兜底。
 *
 * @param code 待判断、转换或上报的状态码。该值使用整机模块-原因编码，函数按职责映射模块、原因、名称或记录最近一次报告。
 * @return 返回根据具体错误码返回中文故障原因对应的只读文本首地址；内容由当前输入或语言配置选择，调用方不得修改或释放。
 */
const char *ErrorLog_GetReasonByCode(uint32_t code)
{
    const char *qac_switch_result = ERROR_LOG_REASON_UNKNOWN;
    uint8_t qac_switch_result_ready = 0U;

    switch (code) { /* 错误码常量按接口原有无符号类型匹配。 */

    case (uint32_t)MOTOR_TMC_COMM_ERROR:
        qac_switch_result = "TMC5130寄存器通信失败";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MOTOR_DISABLED:
        qac_switch_result = "电机驱动输出未使能";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MOTOR_UNKNOWN_FEEDBACK:
        qac_switch_result = "电机反馈状态无法识别";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MOTOR_STEP_ERROR:
    case (uint32_t)ENCODER_LOST_STEP:
    case (uint32_t)ENCODER_DIFF_EXCESS:
        qac_switch_result = ERROR_LOG_REASON_LOST_STEP;
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MOTOR_CHARGE_PUMP_UNDER_VOLTAGE:
        qac_switch_result = ERROR_LOG_REASON_DRIVER_UV;
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MOTOR_OVERTEMPERATURE:
        qac_switch_result = "电机驱动已过温关断";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MOTOR_RUN_TIMEOUT:
        qac_switch_result = "电机整段运行超时";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MOTOR_TMC_CONFIG_LOST:
        qac_switch_result = "TMC5130运行期复位或关键配置丢失";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MOTOR_STALL_ERROR:
        qac_switch_result = "电机堵转或负载阻力过大";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MOTOR_PHASE_SHORT_ERROR:
        qac_switch_result = "电机相线检测到短路";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MOTOR_PHASE_OPEN_ERROR:
        qac_switch_result = "电机相线断路或接触不良";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MOTOR_DRIVER_OVERTEMP_WARNING:
        qac_switch_result = "电机驱动温度接近保护值";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MOTOR_DRIVER_NOT_INITIALIZED:
        qac_switch_result = "电机驱动尚未完成初始化";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MOTOR_STOP_WAIT_TIMEOUT:
        qac_switch_result = "停止命令后电机未在规定时间停稳";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MOTOR_ARRIVAL_WAIT_TIMEOUT:
        qac_switch_result = "电机未在规定时间到达目标位置";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)ENCODER_TIMEOUT:
        qac_switch_result = "编码器SPI或DMA采集接口异常";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)ENCODER_PARITY_ERROR:
        qac_switch_result = "编码器校验失败";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)ENCODER_POWERON_FAIL:
        qac_switch_result = ERROR_LOG_REASON_INIT_FAIL;
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)ENCODER_POWERON_CHANGE:
        qac_switch_result = "编码器上电状态变化";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)ENCODER_CORDIC_OVERFLOW:
        qac_switch_result = "编码器内部角度运算溢出";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)ENCODER_LINEARITY_WARNING:
        qac_switch_result = "编码器线性度报警";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)ENCODER_OCF_INCOMPLETE:
        qac_switch_result = "编码器角度计算尚未完成";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)ENCODER_FIRST_SAMPLE_TIMEOUT:
        qac_switch_result = "启动后未收到首个有效位置";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)ENCODER_CIRCUMFERENCE_CALIBRATION_ERROR:
        qac_switch_result = "编码轮周长标定结果不可信";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)ENCODER_POSITION_JUMP:
        qac_switch_result = "编码器运行位置变化超过物理上限";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_BCC_ERROR:
        qac_switch_result = "传感器数据校验失败";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SONIC_FREQ_ABNORMAL:
        qac_switch_result = ERROR_LOG_REASON_FREQ_ABNORMAL;
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_DEVICE_COMM_TIMEOUT:
        qac_switch_result = "传感器无响应";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_INTERNAL_CPU_COMM_TIMEOUT:
        qac_switch_result = "传感器内部处理单元通信超时";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_GYRO_ANGLE_ERROR:
        qac_switch_result = "传感器姿态角异常";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_INTERNAL_COMM_CHECK_ERROR:
        qac_switch_result = "传感器内部通信校验异常";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_NO_RESONANCE:
        qac_switch_result = "传感器未检测到谐振信号";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)DENSITY_INVALID:
        qac_switch_result = ERROR_LOG_REASON_DENSITY_INVALID;
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_RESP_FORMAT_ERROR:
        qac_switch_result = "传感器响应内容不符合协议";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_POWER_SUPPLY_ERROR:
        qac_switch_result = "传感器供电电压异常";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_GYRO_COMM_TIMEOUT:
        qac_switch_result = "传感器姿态模块通信超时";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_SELF_TEST_FAILED:
        qac_switch_result = "传感器自检未通过";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_IDENTITY_MISMATCH:
        qac_switch_result = "传感器身份信息与当前设备配置不一致";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_PROTOCOL_VERSION_INCOMPATIBLE:
        qac_switch_result = "传感器通信协议版本不兼容";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_MODE_NOT_READY:
        qac_switch_result = "传感器测量模式尚未准备完成";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_CONFIG_EPOCH_MISMATCH:
        qac_switch_result = "传感器配置代次与当前会话不一致";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_STREAM_STATE_ERROR:
        qac_switch_result = "传感器周期上报状态与当前记录不一致";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_DATA_STALE:
        qac_switch_result = "传感器数据超过允许更新时间";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_TEMPERATURE_RANGE_ERROR:
        qac_switch_result = "传感器温度超出工作范围";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_REMOTE_INTERNAL_ERROR:
        qac_switch_result = "传感器远端内部故障";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_ADDRESS_MISMATCH:
        qac_switch_result = "传感器响应地址与目标地址不一致";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_SESSION_INVALID:
        qac_switch_result = "传感器通信会话已失效";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_SEQUENCE_ERROR:
        qac_switch_result = "传感器报文序号不连续或不符合预期";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_HANDSHAKE_REQUIRED:
        qac_switch_result = "传感器要求重新建立通信会话";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_REPLAY_DETECTED:
        qac_switch_result = "检测到传感器重复或过期报文";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_CAPABILITY_UNSUPPORTED:
        qac_switch_result = "传感器不支持当前设备要求的功能";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_COMMAND_UNSUPPORTED:
        qac_switch_result = "传感器不支持本次命令";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_ARGUMENT_REJECTED:
        qac_switch_result = "传感器拒绝本次命令参数";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_MODE_MISMATCH:
        qac_switch_result = "传感器返回的测量模式与请求不一致";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_MODE_NOT_ALLOWED:
        qac_switch_result = "传感器当前状态不允许执行本次操作";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_TRANSACTION_PENDING:
        qac_switch_result = "上一笔传感器通信事务尚未完成";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_DEVICE_BUSY:
        qac_switch_result = "传感器正在处理其它任务";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_PARAM_CRC_ERROR:
        qac_switch_result = "传感器参数内容校验失败";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_SAMPLE_COUNTER_ERROR:
        qac_switch_result = "传感器采样计数停滞或跳变异常";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_STREAM_STOPPED:
        qac_switch_result = "传感器周期上报意外停止";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_STREAM_NOT_ACTIVE:
        qac_switch_result = "传感器周期上报尚未启动";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_STREAM_ALREADY_ACTIVE:
        qac_switch_result = "传感器周期上报已在运行";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SENSOR_STREAM_EXIT_FAILED:
        qac_switch_result = "传感器周期上报退出失败";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MEASUREMENT_ZERO_OUT_OF_RANGE:
        qac_switch_result = ERROR_LOG_REASON_ZERO_RANGE;
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MEASUREMENT_ZERO_REPEAT_FAIL:
    case (uint32_t)MEASUREMENT_HEIGHT_DEVIATION:
        qac_switch_result = ERROR_LOG_REASON_VALIDATE_FAIL;
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)POSITION_DATA_INVALID:
        qac_switch_result = "当前位置数据无效";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)POSITION_TARGET_OVERRUN:
        qac_switch_result = "运动越过目标位置";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)POSITION_ARRIVAL_DEVIATION:
        qac_switch_result = "停止后实际位置与目标偏差过大";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)POSITION_MOTOR_NOT_STOPPED:
        qac_switch_result = "提交测量结果时电机仍未停止";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MEASUREMENT_OILLEVEL_HIGH:
        qac_switch_result = "液位测量结果超过罐高";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MEASUREMENT_OVERSPEED:
        qac_switch_result = ERROR_LOG_REASON_LEVEL_OVERSPEED;
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MEASUREMENT_OILLEVEL_LOW:
        qac_switch_result = "下行测量未找到液位";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MEASUREMENT_OILLEVEL_NOTFOUND:
        qac_switch_result = "上行测量未找到液位";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MEASUREMENT_WEIGHT_DOWN_FAIL:
        qac_switch_result = "下行寻重失败";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MEASUREMENT_WEIGHT_UP_FAIL:
        qac_switch_result = "上行寻重失败";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MEASUREMENT_WATERLEVEL_LOW:
        qac_switch_result = "下行测量未找到水位";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MEASUREMENT_DENSITY_NO_VALID_POINT:
        qac_switch_result = "密度分布测量无有效测点";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MEASUREMENT_DENSITY_SURFACE_NOTFOUND:
        qac_switch_result = "密度分布测量未找到油面";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MEASUREMENT_DENSITY_LEVEL_TIMEOUT:
        qac_switch_result = "密度闭环找液位超时";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MEASUREMENT_FREQUENCY_LEVEL_TIMEOUT:
        qac_switch_result = "频率闭环找液位超时";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MEASUREMENT_LEVEL_REFERENCE_REFRESH_FAILED:
        qac_switch_result = "液位定时矫正失败或无法恢复有效液位";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MEASUREMENT_BOTTOM_RELEASE_FAIL:
        qac_switch_result = "粗找罐底前上行后仍处于触底状态";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MEASUREMENT_TANK_HEIGHT_NOT_CONFIGURED:
        qac_switch_result = "罐高标定值未设置";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MEASUREMENT_WATER_CALIBRATION_NOT_CONFIGURED:
        qac_switch_result = "水位标定值未设置";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MEASUREMENT_DENSITY_PLAN_INVALID:
        qac_switch_result = "密度测点范围、步距或数量无法形成有效计划";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MEASUREMENT_TANK_HEIGHT_RESULT_INVALID:
        qac_switch_result = "罐高测量未得到有效实高";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)MEASUREMENT_WATER_CALC_OUT_OF_RANGE:
        qac_switch_result = "水位标定计算结果超出允许范围";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)PARAM_EEPROM_FAIL:
        qac_switch_result = ERROR_LOG_REASON_FRAM_ERROR;
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)PARAM_UNINITIALIZED:
        qac_switch_result = ERROR_LOG_REASON_PARAM_UNINIT;
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)PARAM_RANGE_ERROR:
        qac_switch_result = ERROR_LOG_REASON_PARAM_RANGE;
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)PARAM_CRC_ERROR:
        qac_switch_result = ERROR_LOG_REASON_PARAM_CRC;
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)PARAM_CONFIG_MISSING:
        qac_switch_result = "执行当前功能所需配置缺失";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)PARAM_COMBINATION_CONFLICT:
        qac_switch_result = "多个参数组合互相冲突";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)PARAM_FEATURE_UNSUPPORTED:
        qac_switch_result = "当前传感器、方法或模式不支持所选功能";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)PARAM_STORAGE_SIZE_MISMATCH:
        qac_switch_result = "参数存储结构大小与当前程序不一致";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)PARAM_STORAGE_VERSION_MISMATCH:
        qac_switch_result = "参数存储版本与当前程序不一致";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)PARAM_STORAGE_WRITE_VERIFY_FAILED:
        qac_switch_result = "参数写入后读回内容不一致";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)AD5421_INIT_ERROR:
        qac_switch_result = "AD5421初始化失败且未取得更具体原因";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)AD5421_READBACK_ERROR:
        qac_switch_result = "AD5421控制寄存器回读不一致";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)AD5421_INTERNAL_COMM_ERROR:
        qac_switch_result = "AD5421内部通信异常";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)AD5421_LOOP_CURRENT_HIGH:
        qac_switch_result = "模拟输出环路电流过高";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)AD5421_LOOP_CURRENT_LOW:
        qac_switch_result = "模拟输出环路电流过低或断环";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)AD5421_LOOP_VOLTAGE_LOW:
        qac_switch_result = "模拟输出环路供电电压不足";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)AD5421_SPI_TRANSFER_ERROR:
        qac_switch_result = "AD5421与主控之间SPI传输失败";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)AD5421_ACCESS_BUSY:
        qac_switch_result = "AD5421访问冲突或前一操作未结束";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)AD5421_OVERTEMP_SHUTDOWN:
        qac_switch_result = "AD5421过温并停止输出";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)AD5421_OVERTEMP_WARNING:
        qac_switch_result = "AD5421温度接近保护值";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)RELAY_CONTACT_FEEDBACK_ERROR:
        qac_switch_result = "已启用继电器的NC/NO触点反馈未按时与命令一致";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)COMM_UART_TRANSFER_ERROR:
        qac_switch_result = "串口或DMA传输异常";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SLIPRING_COMM_FAIL:
        qac_switch_result = "滑环设备应答失败";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SLIPRING_SIGNAL_WEAK:
        qac_switch_result = "滑环信号弱";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)WIRELESS_HOST_COMM_TIMEOUT:
        qac_switch_result = "蓝牙主机无响应";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)WIRELESS_SLAVE_COMM_TIMEOUT:
        qac_switch_result = "蓝牙从机未连接";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)WIRELESS_RESP_FORMAT_ERROR:
        qac_switch_result = "无线模块响应格式异常";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)WIRELESS_SCAN_NO_DEVICE:
        qac_switch_result = "无线扫描未发现任何候选设备";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)WIRELESS_NAME_NOT_UNIQUE:
        qac_switch_result = "扫描到两个及以上同名无线设备，无法确定连接目标";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)WIRELESS_NAME_NOT_FOUND:
        qac_switch_result = "扫描到候选无线设备，但没有找到指定名称";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)WIRELESS_NAME_INVALID:
        qac_switch_result = "无线设备名称为空、过长或格式无效";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)WIRELESS_NOT_HOST_MODE:
        qac_switch_result = "无线模块未处于主机模式";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)WEIGHT_OUT_OF_RANGE:
    case (uint32_t)WEIGHT_UNDER_RANGE:
        qac_switch_result = ERROR_LOG_REASON_WEIGHT_LIMIT;
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)WEIGHT_COLLISION_DETECTED:
        qac_switch_result = ERROR_LOG_REASON_COLLISION;
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)WEIGHT_DRIFT_ERROR:
        qac_switch_result = ERROR_LOG_REASON_WEIGHT_DRIFT;
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)WEIGHT_SENSOR_SATURATION:
        qac_switch_result = ERROR_LOG_REASON_WEIGHT_SATURATION;
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)WEIGHT_COMM_TIMEOUT:
        qac_switch_result = "扭力模块无响应";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SYSTEM_BUFFER_CAPACITY_ERROR:
        qac_switch_result = "内部缓冲区或存储分区容量不足";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SYSTEM_CALL_CONDITION_ERROR:
        qac_switch_result = "内部调用参数或前置条件异常";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)SYSTEM_CALCULATION_ERROR:
        qac_switch_result = "内部计算无法得到有效结果";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)POWER_SUPPLY_24V_UNDERVOLTAGE:
        qac_switch_result = "整机24V供电低于20V安全阈值";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)POWER_MONITOR_ADC_OVERRUN:
        qac_switch_result = "24V监控ADC数据溢出，采样时效无法确认";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)POWER_MONITOR_DMA_STOPPED:
        qac_switch_result = "24V监控DMA停止，采样值可能已经陈旧";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)POWER_MONITOR_INIT_FAILED:
        qac_switch_result = "24V电源监控启动或首次采样失败";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)POWER_MONITOR_RECOVERY_FAILED:
        qac_switch_result = "24V电源监控连续三次局部恢复失败";
        qac_switch_result_ready = 1U;
        break;
    case (uint32_t)POWER_LOSS_POSITION_SAVE_FAILED:
        qac_switch_result = "低压期间编码器位置和回执未完成可靠提交";
        qac_switch_result_ready = 1U;
        break;
    default: /* No action. */
        break;
    }
    if (qac_switch_result_ready != 0U) {
        return qac_switch_result;
    }

    switch (code & 0xFFFF0000UL) {
    case 0x000B0000UL:
        qac_switch_result = ERROR_LOG_REASON_DRIVER_ERROR;
        break;
    case 0x000C0000UL:
    case 0x000D0000UL:
    case 0x00120000UL:
    case 0x00150000UL:
        qac_switch_result = ERROR_LOG_REASON_DEVICE_ERROR;
        break;
    case 0x000E0000UL:
    case 0x000F0000UL:
        qac_switch_result = ERROR_LOG_REASON_SEARCH_FAIL;
        break;
    case 0x00110000UL:
        qac_switch_result = ERROR_LOG_REASON_VALIDATE_FAIL;
        break;
    case 0x00140000UL:
        qac_switch_result = ERROR_LOG_REASON_COMM_FAIL;
        break;
    case 0x00160000UL:
        qac_switch_result = ERROR_LOG_REASON_UNKNOWN_FAULT;
        break;
    case 0x00170000UL:
        qac_switch_result = "整机供电或电源监控异常";
        break;
    default:
        qac_switch_result = ERROR_LOG_REASON_UNKNOWN;
        break;
    }
    return qac_switch_result;
}

/**
 * @brief 根据错误码返回中文错误名称。
 *
 * @param code 待判断、转换或上报的状态码。该值使用整机模块-原因编码，函数按职责映射模块、原因、名称或记录最近一次报告。
 * @return 返回根据错误码返回中文错误名称对应的只读文本首地址；内容由当前输入或语言配置选择，调用方不得修改或释放。
 */
const char *ErrorLog_GetCodeName(uint32_t code)
{
    const char *qac_switch_result;

    switch (code) { /* 错误码常量按接口原有无符号类型匹配。 */

    case (uint32_t)NO_ERROR:
        qac_switch_result = "正常";
        break;
    case (uint32_t)STATE_SWITCH:
        qac_switch_result = "状态切换";
        break;
    case (uint32_t)MOTOR_TMC_COMM_ERROR:
        qac_switch_result = "TMC5130通信异常";
        break;
    case (uint32_t)MOTOR_DISABLED:
        qac_switch_result = "电机驱动电流未建立";
        break;
    case (uint32_t)MOTOR_UNKNOWN_FEEDBACK:
        qac_switch_result = "电机驱动故障类型未知";
        break;
    case (uint32_t)MOTOR_STEP_ERROR:
        qac_switch_result = "电机无有效位移";
        break;
    case (uint32_t)MOTOR_CHARGE_PUMP_UNDER_VOLTAGE:
        qac_switch_result = "电机驱动内部升压不足";
        break;
    case (uint32_t)MOTOR_OVERTEMPERATURE:
        qac_switch_result = "电机驱动过温关断";
        break;
    case (uint32_t)MOTOR_RUN_TIMEOUT:
        qac_switch_result = "电机运行超时";
        break;
    case (uint32_t)MOTOR_TMC_CONFIG_LOST:
        qac_switch_result = "电机驱动配置丢失";
        break;
    case (uint32_t)MOTOR_STALL_ERROR:
        qac_switch_result = "电机堵转";
        break;
    case (uint32_t)MOTOR_PHASE_SHORT_ERROR:
        qac_switch_result = "电机相线短路";
        break;
    case (uint32_t)MOTOR_PHASE_OPEN_ERROR:
        qac_switch_result = "电机相线断路";
        break;
    case (uint32_t)MOTOR_DRIVER_OVERTEMP_WARNING:
        qac_switch_result = "电机驱动过温预警";
        break;
    case (uint32_t)MOTOR_DRIVER_NOT_INITIALIZED:
        qac_switch_result = "电机驱动未初始化";
        break;
    case (uint32_t)MOTOR_STOP_WAIT_TIMEOUT:
        qac_switch_result = "电机未按时停下";
        break;
    case (uint32_t)MOTOR_ARRIVAL_WAIT_TIMEOUT:
        qac_switch_result = "电机未按时到位";
        break;
    case (uint32_t)ENCODER_TIMEOUT:
        qac_switch_result = "编码器没有有效位置数据";
        break;
    case (uint32_t)ENCODER_PARITY_ERROR:
        qac_switch_result = "编码器数据校验失败";
        break;
    case (uint32_t)ENCODER_LOST_STEP:
        qac_switch_result = "编码器记录位移不足";
        break;
    case (uint32_t)ENCODER_POWERON_FAIL:
        qac_switch_result = "编码器位置记录不可用";
        break;
    case (uint32_t)ENCODER_POWERON_CHANGE:
        qac_switch_result = "编码器上电位置跳变";
        break;
    case (uint32_t)ENCODER_DIFF_EXCESS:
        qac_switch_result = "编码轮周长标定值过大";
        break;
    case (uint32_t)ENCODER_CORDIC_OVERFLOW:
        qac_switch_result = "编码器角度计算超限";
        break;
    case (uint32_t)ENCODER_LINEARITY_WARNING:
        qac_switch_result = "编码器角度线性异常";
        break;
    case (uint32_t)ENCODER_OCF_INCOMPLETE:
        qac_switch_result = "编码器角度计算未完成";
        break;
    case (uint32_t)ENCODER_FIRST_SAMPLE_TIMEOUT:
        qac_switch_result = "编码器首帧超时";
        break;
    case (uint32_t)ENCODER_CIRCUMFERENCE_CALIBRATION_ERROR:
        qac_switch_result = "编码轮周长标定异常";
        break;
    case (uint32_t)ENCODER_POSITION_JUMP:
        qac_switch_result = "编码器运行位置跳变";
        break;
    case (uint32_t)SENSOR_BCC_ERROR:
        qac_switch_result = "传感器校验错误";
        break;
    case (uint32_t)SONIC_FREQ_ABNORMAL:
        qac_switch_result = "振动管频率异常";
        break;
    case (uint32_t)SENSOR_DEVICE_COMM_TIMEOUT:
        qac_switch_result = "传感器通信超时";
        break;
    case (uint32_t)SENSOR_INTERNAL_CPU_COMM_TIMEOUT:
        qac_switch_result = "传感器内部通信超时";
        break;
    case (uint32_t)SENSOR_GYRO_ANGLE_ERROR:
        qac_switch_result = "传感器姿态角异常";
        break;
    case (uint32_t)SENSOR_INTERNAL_COMM_CHECK_ERROR:
        qac_switch_result = "传感器内部通信校验失败";
        break;
    case (uint32_t)SENSOR_NO_RESONANCE:
        qac_switch_result = "传感器无谐振";
        break;
    case (uint32_t)DENSITY_INVALID:
        qac_switch_result = "密度值超出有效范围";
        break;
    case (uint32_t)SENSOR_RESP_FORMAT_ERROR:
        qac_switch_result = "传感器响应格式异常";
        break;
    case (uint32_t)SENSOR_POWER_SUPPLY_ERROR:
        qac_switch_result = "传感器供电异常";
        break;
    case (uint32_t)SENSOR_GYRO_COMM_TIMEOUT:
        qac_switch_result = "姿态模块通信超时";
        break;
    case (uint32_t)SENSOR_SELF_TEST_FAILED:
        qac_switch_result = "传感器自检失败";
        break;
    case (uint32_t)SENSOR_IDENTITY_MISMATCH:
        qac_switch_result = "传感器身份不匹配";
        break;
    case (uint32_t)SENSOR_PROTOCOL_VERSION_INCOMPATIBLE:
        qac_switch_result = "传感器协议版本不兼容";
        break;
    case (uint32_t)SENSOR_MODE_NOT_READY:
        qac_switch_result = "传感器模式未就绪";
        break;
    case (uint32_t)SENSOR_CONFIG_EPOCH_MISMATCH:
        qac_switch_result = "传感器配置批次不一致";
        break;
    case (uint32_t)SENSOR_STREAM_STATE_ERROR:
        qac_switch_result = "传感器上报状态不一致";
        break;
    case (uint32_t)SENSOR_DATA_STALE:
        qac_switch_result = "传感器数据过期";
        break;
    case (uint32_t)SENSOR_TEMPERATURE_RANGE_ERROR:
        qac_switch_result = "传感器温度超限";
        break;
    case (uint32_t)SENSOR_REMOTE_INTERNAL_ERROR:
        qac_switch_result = "传感器内部故障";
        break;
    case (uint32_t)SENSOR_ADDRESS_MISMATCH:
        qac_switch_result = "传感器地址不匹配";
        break;
    case (uint32_t)SENSOR_SESSION_INVALID:
        qac_switch_result = "传感器连接状态失效";
        break;
    case (uint32_t)SENSOR_SEQUENCE_ERROR:
        qac_switch_result = "传感器应答序号不一致";
        break;
    case (uint32_t)SENSOR_HANDSHAKE_REQUIRED:
        qac_switch_result = "传感器需要重新确认连接";
        break;
    case (uint32_t)SENSOR_REPLAY_DETECTED:
        qac_switch_result = "收到重复的传感器数据";
        break;
    case (uint32_t)SENSOR_CAPABILITY_UNSUPPORTED:
        qac_switch_result = "传感器不支持所需功能";
        break;
    case (uint32_t)SENSOR_COMMAND_UNSUPPORTED:
        qac_switch_result = "传感器命令不支持";
        break;
    case (uint32_t)SENSOR_ARGUMENT_REJECTED:
        qac_switch_result = "传感器不接受当前参数";
        break;
    case (uint32_t)SENSOR_MODE_MISMATCH:
        qac_switch_result = "传感器模式不一致";
        break;
    case (uint32_t)SENSOR_MODE_NOT_ALLOWED:
        qac_switch_result = "传感器当前模式不允许操作";
        break;
    case (uint32_t)SENSOR_TRANSACTION_PENDING:
        qac_switch_result = "上一次传感器操作尚未完成";
        break;
    case (uint32_t)SENSOR_DEVICE_BUSY:
        qac_switch_result = "传感器设备忙";
        break;
    case (uint32_t)SENSOR_PARAM_CRC_ERROR:
        qac_switch_result = "传感器参数校验失败";
        break;
    case (uint32_t)SENSOR_SAMPLE_COUNTER_ERROR:
        qac_switch_result = "传感器采样序号异常";
        break;
    case (uint32_t)SENSOR_STREAM_STOPPED:
        qac_switch_result = "传感器周期上报停止";
        break;
    case (uint32_t)SENSOR_STREAM_NOT_ACTIVE:
        qac_switch_result = "传感器周期上报未启动";
        break;
    case (uint32_t)SENSOR_STREAM_ALREADY_ACTIVE:
        qac_switch_result = "传感器周期上报重复启动";
        break;
    case (uint32_t)SENSOR_STREAM_EXIT_FAILED:
        qac_switch_result = "传感器周期上报退出失败";
        break;
    case (uint32_t)MEASUREMENT_ZERO_OUT_OF_RANGE:
        qac_switch_result = "零点位置超出允许范围";
        break;
    case (uint32_t)MEASUREMENT_ZERO_REPEAT_FAIL:
        qac_switch_result = "陀螺仪基准不稳定";
        break;
    case (uint32_t)POSITION_DATA_INVALID:
        qac_switch_result = "位置数据无效";
        break;
    case (uint32_t)POSITION_TARGET_OVERRUN:
        qac_switch_result = "运动越过目标";
        break;
    case (uint32_t)POSITION_ARRIVAL_DEVIATION:
        qac_switch_result = "电机到位偏差过大";
        break;
    case (uint32_t)POSITION_MOTOR_NOT_STOPPED:
        qac_switch_result = "电机未停止";
        break;
    case (uint32_t)MEASUREMENT_OILLEVEL_HIGH:
        qac_switch_result = "上行找液位到达位置上限";
        break;
    case (uint32_t)MEASUREMENT_OVERSPEED:
        qac_switch_result = "液位变化过快";
        break;
    case (uint32_t)MEASUREMENT_HEIGHT_DEVIATION:
        qac_switch_result = "实高偏差过大";
        break;
    case (uint32_t)MEASUREMENT_OILLEVEL_LOW:
        qac_switch_result = "下行未找到液位";
        break;
    case (uint32_t)MEASUREMENT_OILLEVEL_NOTFOUND:
        qac_switch_result = "上行未找到液位";
        break;
    case (uint32_t)MEASUREMENT_WEIGHT_DOWN_FAIL:
        qac_switch_result = "下行未找到罐底";
        break;
    case (uint32_t)MEASUREMENT_WEIGHT_UP_FAIL:
        qac_switch_result = "上行未找到零点";
        break;
    case (uint32_t)MEASUREMENT_WATERLEVEL_LOW:
        qac_switch_result = "下行未找到水位";
        break;
    case (uint32_t)MEASUREMENT_DENSITY_NO_VALID_POINT:
        qac_switch_result = "密度测量无有效点";
        break;
    case (uint32_t)MEASUREMENT_DENSITY_SURFACE_NOTFOUND:
        qac_switch_result = "密度测量未找到油面";
        break;
    case (uint32_t)MEASUREMENT_DENSITY_LEVEL_TIMEOUT:
        qac_switch_result = "密度找液位超时";
        break;
    case (uint32_t)MEASUREMENT_FREQUENCY_LEVEL_TIMEOUT:
        qac_switch_result = "频率找液位超时";
        break;
    case (uint32_t)MEASUREMENT_LEVEL_REFERENCE_REFRESH_FAILED:
        qac_switch_result = "液位定时矫正失败";
        break;
    case (uint32_t)MEASUREMENT_BOTTOM_RELEASE_FAIL:
        qac_switch_result = "探底前未能离开罐底";
        break;
    case (uint32_t)MEASUREMENT_TANK_HEIGHT_NOT_CONFIGURED:
        qac_switch_result = "未设置罐高标定值";
        break;
    case (uint32_t)MEASUREMENT_WATER_CALIBRATION_NOT_CONFIGURED:
        qac_switch_result = "未设置水位标定值";
        break;
    case (uint32_t)MEASUREMENT_DENSITY_PLAN_INVALID:
        qac_switch_result = "密度测点规划失败";
        break;
    case (uint32_t)MEASUREMENT_TANK_HEIGHT_RESULT_INVALID:
        qac_switch_result = "罐高测量结果无效";
        break;
    case (uint32_t)MEASUREMENT_WATER_CALC_OUT_OF_RANGE:
        qac_switch_result = "水位标定计算超限";
        break;
    case (uint32_t)PARAM_EEPROM_FAIL:
        qac_switch_result = "参数存储读写失败";
        break;
    case (uint32_t)PARAM_UNINITIALIZED:
        qac_switch_result = "参数未初始化";
        break;
    case (uint32_t)PARAM_RANGE_ERROR:
        qac_switch_result = "参数值超出范围";
        break;
    case (uint32_t)PARAM_CRC_ERROR:
        qac_switch_result = "参数完整性校验失败";
        break;
    case (uint32_t)PARAM_CONFIG_MISSING:
        qac_switch_result = "关键参数未设置";
        break;
    case (uint32_t)PARAM_COMBINATION_CONFLICT:
        qac_switch_result = "参数组合冲突";
        break;
    case (uint32_t)PARAM_FEATURE_UNSUPPORTED:
        qac_switch_result = "功能不支持";
        break;
    case (uint32_t)PARAM_STORAGE_SIZE_MISMATCH:
        qac_switch_result = "参数存储结构不匹配";
        break;
    case (uint32_t)PARAM_STORAGE_VERSION_MISMATCH:
        qac_switch_result = "参数存储版本不匹配";
        break;
    case (uint32_t)PARAM_STORAGE_WRITE_VERIFY_FAILED:
        qac_switch_result = "参数存储写入校验失败";
        break;
    case (uint32_t)AD5421_INIT_ERROR:
        qac_switch_result = "模拟输出初始化失败";
        break;
    case (uint32_t)AD5421_READBACK_ERROR:
        qac_switch_result = "模拟输出控制回读不一致";
        break;
    case (uint32_t)AD5421_INTERNAL_COMM_ERROR:
        qac_switch_result = "模拟输出内部通信异常";
        break;
    case (uint32_t)AD5421_LOOP_CURRENT_HIGH:
        qac_switch_result = "模拟输出电流过高";
        break;
    case (uint32_t)AD5421_LOOP_CURRENT_LOW:
        qac_switch_result = "模拟输出电流过低";
        break;
    case (uint32_t)AD5421_LOOP_VOLTAGE_LOW:
        qac_switch_result = "模拟输出环路电压低";
        break;
    case (uint32_t)AD5421_SPI_TRANSFER_ERROR:
        qac_switch_result = "主控与模拟量输出模块通信失败";
        break;
    case (uint32_t)AD5421_ACCESS_BUSY:
        qac_switch_result = "模拟输出访问冲突";
        break;
    case (uint32_t)AD5421_OVERTEMP_SHUTDOWN:
        qac_switch_result = "模拟输出过温关断";
        break;
    case (uint32_t)AD5421_OVERTEMP_WARNING:
        qac_switch_result = "模拟输出过温预警";
        break;
    case (uint32_t)RELAY_CONTACT_FEEDBACK_ERROR:
        qac_switch_result = "继电器反馈异常";
        break;
    case (uint32_t)COMM_UART_TRANSFER_ERROR:
        qac_switch_result = "串口传输异常";
        break;
    case (uint32_t)SLIPRING_COMM_FAIL:
        qac_switch_result = "无线滑环通信失败";
        break;
    case (uint32_t)SLIPRING_SIGNAL_WEAK:
        qac_switch_result = "无线配对信号不达标";
        break;
    case (uint32_t)WIRELESS_HOST_COMM_TIMEOUT:
        qac_switch_result = "蓝牙主机通信超时";
        break;
    case (uint32_t)WIRELESS_SLAVE_COMM_TIMEOUT:
        qac_switch_result = "蓝牙从机未连接";
        break;
    case (uint32_t)WIRELESS_RESP_FORMAT_ERROR:
        qac_switch_result = "无线响应格式异常";
        break;
    case (uint32_t)WIRELESS_SCAN_NO_DEVICE:
        qac_switch_result = "无线扫描未发现设备";
        break;
    case (uint32_t)WIRELESS_NAME_NOT_UNIQUE:
        qac_switch_result = "无线名称重复";
        break;
    case (uint32_t)WIRELESS_NAME_NOT_FOUND:
        qac_switch_result = "无线名称未找到";
        break;
    case (uint32_t)WIRELESS_NAME_INVALID:
        qac_switch_result = "无线名称无效";
        break;
    case (uint32_t)WIRELESS_NOT_HOST_MODE:
        qac_switch_result = "无线非主机模式";
        break;
    case (uint32_t)WEIGHT_OUT_OF_RANGE:
        qac_switch_result = "满载标定扭力超过上限";
        break;
    case (uint32_t)WEIGHT_UNDER_RANGE:
        qac_switch_result = "满载标定扭力低于下限";
        break;
    case (uint32_t)WEIGHT_COLLISION_DETECTED:
        qac_switch_result = "扭力碰撞与限位保护";
        break;
    case (uint32_t)WEIGHT_DRIFT_ERROR:
        qac_switch_result = "空载标定扭力偏离零点";
        break;
    case (uint32_t)WEIGHT_SENSOR_SATURATION:
        qac_switch_result = "扭力传感器饱和";
        break;
    case (uint32_t)WEIGHT_COMM_TIMEOUT:
        qac_switch_result = "扭力通信超时";
        break;
    case (uint32_t)SYSTEM_BUFFER_CAPACITY_ERROR:
        qac_switch_result = "内部数据空间不足";
        break;
    case (uint32_t)SYSTEM_CALL_CONDITION_ERROR:
        qac_switch_result = "系统调用条件异常";
        break;
    case (uint32_t)SYSTEM_CALCULATION_ERROR:
        qac_switch_result = "系统计算异常";
        break;
    case (uint32_t)POWER_SUPPLY_24V_UNDERVOLTAGE:
        qac_switch_result = "整机24V欠压";
        break;
    case (uint32_t)POWER_MONITOR_ADC_OVERRUN:
        qac_switch_result = "电源采样数据处理不及时";
        break;
    case (uint32_t)POWER_MONITOR_DMA_STOPPED:
        qac_switch_result = "电源采样传输意外停止";
        break;
    case (uint32_t)POWER_MONITOR_INIT_FAILED:
        qac_switch_result = "电源采样启动失败";
        break;
    case (uint32_t)POWER_MONITOR_RECOVERY_FAILED:
        qac_switch_result = "电源采样连续恢复失败";
        break;
    case (uint32_t)POWER_LOSS_POSITION_SAVE_FAILED:
        qac_switch_result = "掉电位置保存失败";
        break;
    default:
        qac_switch_result = ERROR_LOG_TEXT_UNKNOWN;
        break;
    }
    return qac_switch_result;
}

/**
 * @brief 打印“错误重试”阶段错误日志。
 *
 * @param module 用于日志分类的只读模块名称。该 NUL 结尾标签标识传感器、电机、电源或存储等来源，写入结构化日志前缀。
 * @param op 用于标识当前失败、重试或恢复操作的只读文字。
 * @param reason 用于诊断输出的 NUL 结尾只读原因文字；该文字补充错误发生背景，不代替函数另行记录或返回的数值错误码。
 * @param attempt 当前重试序号。
 * @param max 本次操作允许的总尝试次数，用于格式化“当前次数/总次数”的重试日志。
 * @param code 待判断、转换或上报的状态码。该值使用整机模块-原因编码，函数按职责映射模块、原因、名称或记录最近一次报告。
 */
void ErrorLog_Retry(const char *module,
                    const char *op,
                    const char *reason,
                    uint32_t attempt,
                    uint32_t max,
                    uint32_t code)
{
    ErrorLog_RetryDetail(module, op, reason, attempt, max, code, NULL);
}

/**
 * @brief 打印带详情的“错误重试”阶段错误日志。
 *
 * @param module 用于日志分类的只读模块名称。该 NUL 结尾标签标识传感器、电机、电源或存储等来源，写入结构化日志前缀。
 * @param op 用于标识当前失败、重试或恢复操作的只读文字。
 * @param reason 用于诊断输出的 NUL 结尾只读原因文字；该文字补充错误发生背景，不代替函数另行记录或返回的数值错误码。
 * @param attempt 当前重试序号。
 * @param max 本次操作允许的总尝试次数，用于带详情重试日志的次数显示。
 * @param code 待判断、转换或上报的状态码。该值使用整机模块-原因编码，函数按职责映射模块、原因、名称或记录最近一次报告。
 * @param detail 错误或诊断记录使用的详细信息。
 */
void ErrorLog_RetryDetail(const char *module,
                          const char *op,
                          const char *reason,
                          uint32_t attempt,
                          uint32_t max,
                          uint32_t code,
                          const char *detail)
{
    /* 正常结果和命令切换都不是故障，避免进入“错误”打印链路。 */
    if ((code == (uint32_t)NO_ERROR) || (code == (uint32_t)STATE_SWITCH)) {
        return;
    }

    /* 当前尝试不在日志保留点时直接返回，重试动作本身仍由调用方继续执行。 */
    if (ErrorLog_ShouldPrintRetry(attempt, max) == 0U) {
        return;
    }

    if (max == ERROR_LOG_RETRY_UNLIMITED) {
        if (detail != NULL) {
            /* 本文件提示输出仅供观察，不参与动作或故障判断。 */ (void)printf("错误\t阶段：错误重试\t模块：%s\t操作：%s\t原因：%s\t尝试：%lu/持续\t错误码：0x%08lX\t错误名：%s\t详情：%s\r\n",
                   ErrorLog_ModuleText(module),
                   ErrorLog_NonNull(op),
                   ErrorLog_ReasonText(reason),
                   (uint32_t)attempt,
                   (uint32_t)code,
                   ErrorLog_GetCodeName(code),
                   detail);
        } else {
            (void)printf("错误\t阶段：错误重试\t模块：%s\t操作：%s\t原因：%s\t尝试：%lu/持续\t错误码：0x%08lX\t错误名：%s\r\n",
                   ErrorLog_ModuleText(module),
                   ErrorLog_NonNull(op),
                   ErrorLog_ReasonText(reason),
                   (uint32_t)attempt,
                   (uint32_t)code,
                   ErrorLog_GetCodeName(code));
        }
        return;
    }

    if (detail != NULL) {
        (void)printf("错误\t阶段：错误重试\t模块：%s\t操作：%s\t原因：%s\t尝试：%lu/%lu\t错误码：0x%08lX\t错误名：%s\t详情：%s\r\n",
               ErrorLog_ModuleText(module),
               ErrorLog_NonNull(op),
               ErrorLog_ReasonText(reason),
               (uint32_t)attempt,
               (uint32_t)max,
               (uint32_t)code,
               ErrorLog_GetCodeName(code),
               detail);
        return;
    }

    (void)printf("错误\t阶段：错误重试\t模块：%s\t操作：%s\t原因：%s\t尝试：%lu/%lu\t错误码：0x%08lX\t错误名：%s\r\n",
           ErrorLog_ModuleText(module),
           ErrorLog_NonNull(op),
           ErrorLog_ReasonText(reason),
           (uint32_t)attempt,
           (uint32_t)max,
           (uint32_t)code,
           ErrorLog_GetCodeName(code));
}

/**
 * @brief 打印“重试成功”阶段错误日志。
 *
 * @param module 用于日志分类的只读模块名称。该 NUL 结尾标签标识传感器、电机、电源或存储等来源，写入结构化日志前缀。
 * @param op 用于标识当前失败、重试或恢复操作的只读文字。
 * @param reason 用于诊断输出的 NUL 结尾只读原因文字；该文字补充错误发生背景，不代替函数另行记录或返回的数值错误码。
 * @param attempt 当前重试序号。
 * @param max 本次操作允许的总尝试次数，用于恢复成功日志的次数显示。
 */
void ErrorLog_Recover(const char *module,
                      const char *op,
                      const char *reason,
                      uint32_t attempt,
                      uint32_t max)
{
    ErrorLog_RecoverDetail(module, op, reason, attempt, max, NULL);
}

/**
 * @brief 打印带详情的“重试成功”阶段错误日志。
 *
 * @param module 用于日志分类的只读模块名称。该 NUL 结尾标签标识传感器、电机、电源或存储等来源，写入结构化日志前缀。
 * @param op 用于标识当前失败、重试或恢复操作的只读文字。
 * @param reason 用于诊断输出的 NUL 结尾只读原因文字；该文字补充错误发生背景，不代替函数另行记录或返回的数值错误码。
 * @param attempt 当前重试序号。
 * @param max 本次操作允许的总尝试次数，用于带详情恢复日志的次数显示。
 * @param detail 错误或诊断记录使用的详细信息。
 */
void ErrorLog_RecoverDetail(const char *module,
                            const char *op,
                            const char *reason,
                            uint32_t attempt,
                            uint32_t max,
                            const char *detail)
{
    if (detail != NULL) {
        (void)printf("错误\t阶段：重试成功\t模块：%s\t操作：%s\t原因：%s\t尝试：%lu/%lu\t详情：%s\r\n",
               ErrorLog_ModuleText(module),
               ErrorLog_NonNull(op),
               ErrorLog_ReasonText(reason),
               (uint32_t)attempt,
               (uint32_t)max,
               detail);
        return;
    }

    (void)printf("错误\t阶段：重试成功\t模块：%s\t操作：%s\t原因：%s\t尝试：%lu/%lu\r\n",
           ErrorLog_ModuleText(module),
           ErrorLog_NonNull(op),
           ErrorLog_ReasonText(reason),
           (uint32_t)attempt,
           (uint32_t)max);
}


/**
 * @brief 打印最终报错日志，带额外详情字段。
 *
 * @param module 用于日志分类的只读模块名称。该 NUL 结尾标签标识传感器、电机、电源或存储等来源，写入结构化日志前缀。
 * @param op 用于标识当前失败、重试或恢复操作的只读文字。
 * @param reason 用于诊断输出的 NUL 结尾只读原因文字；该文字补充错误发生背景，不代替函数另行记录或返回的数值错误码。
 * @param code 待判断、转换或上报的状态码。该值使用整机模块-原因编码，函数按职责映射模块、原因、名称或记录最近一次报告。
 * @param action 故障日志中记录的后续处置或恢复动作文字。
 * @param detail 错误或诊断记录使用的详细信息。
 */
void ErrorLog_ReportDetail(const char *module,
                           const char *op,
                           const char *reason,
                           uint32_t code,
                           const char *action,
                           const char *detail)
{
    int_fast32_t printed;

    /* 正常结果和命令切换都不是故障，避免进入“错误”打印链路。 */
    if ((code == (uint32_t)NO_ERROR) || (code == (uint32_t)STATE_SWITCH)) {
        return;
    }

    /* 禁止上下文的底层输出会按约定丢弃，不能据此登记已成功打印。 */
    if ((__get_IPSR() | __get_PRIMASK() | __get_BASEPRI() | __get_FAULTMASK()) != 0U) {
        return;
    }
    /* 隔离以前的stdio错误位；不清缓冲、不重发旧日志。 */
    clearerr(stdout);

    if (detail != NULL) {
        printed = printf("错误\t阶段：最终报错\t模块：%s\t操作：%s\t原因：%s\t错误码：0x%08lX\t错误名：%s\t处理：%s\t详情：%s\r\n",
                   ErrorLog_ModuleText(module),
               ErrorLog_NonNull(op),
               ErrorLog_ReasonText(reason),
               (uint32_t)code,
               ErrorLog_GetCodeName(code),
               ErrorLog_ActionText(action),
               detail);
    } else {
        printed = printf("错误\t阶段：最终报错\t模块：%s\t操作：%s\t原因：%s\t错误码：0x%08lX\t错误名：%s\t处理：%s\r\n",
           ErrorLog_ModuleText(module),
           ErrorLog_NonNull(op),
           ErrorLog_ReasonText(reason),
           (uint32_t)code,
           ErrorLog_GetCodeName(code),
           ErrorLog_ActionText(action));
    }
    /* printf可能只接受了缓冲；本次刷新且错误位正常才登记去重，失败不重试。 */
    if (((
            (printed >= 0)) ? ((((
            (((fflush(stdout) == 0)) ? (((ferror(stdout) == 0)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) {
        ErrorLog_MarkRecentReport(code);
    }
}

/**
 * @brief 打印“错误报警”阶段错误日志，不带额外详情。
 *
 * @param module 用于日志分类的只读模块名称。该 NUL 结尾标签标识传感器、电机、电源或存储等来源，写入结构化日志前缀。
 * @param op 用于标识当前失败、重试或恢复操作的只读文字。
 * @param reason 用于诊断输出的 NUL 结尾只读原因文字；该文字补充错误发生背景，不代替函数另行记录或返回的数值错误码。
 * @param action 故障日志中记录的后续处置或恢复动作文字。
 */
void ErrorLog_Warn(const char *module,
                   const char *op,
                   const char *reason,
                   const char *action)
{
    ErrorLog_WarnDetail(module, op, reason, action, NULL);
}

/**
 * @brief 打印“错误报警”阶段错误日志，带额外详情字段。
 *
 * @param module 用于日志分类的只读模块名称。该 NUL 结尾标签标识传感器、电机、电源或存储等来源，写入结构化日志前缀。
 * @param op 用于标识当前失败、重试或恢复操作的只读文字。
 * @param reason 用于诊断输出的 NUL 结尾只读原因文字；该文字补充错误发生背景，不代替函数另行记录或返回的数值错误码。
 * @param action 故障日志中记录的后续处置或恢复动作文字。
 * @param detail 错误或诊断记录使用的详细信息。
 */
void ErrorLog_WarnDetail(const char *module,
                         const char *op,
                         const char *reason,
                         const char *action,
                         const char *detail)
{
    if (detail != NULL) {
        (void)printf("错误\t阶段：错误报警\t模块：%s\t操作：%s\t原因：%s\t处理：%s\t详情：%s\r\n",
                   ErrorLog_ModuleText(module),
               ErrorLog_NonNull(op),
               ErrorLog_ReasonText(reason),
               ErrorLog_ActionText(action),
               detail);
        return;
    }

    (void)printf("错误\t阶段：错误报警\t模块：%s\t操作：%s\t原因：%s\t处理：%s\r\n",
           ErrorLog_ModuleText(module),
           ErrorLog_NonNull(op),
           ErrorLog_ReasonText(reason),
           ErrorLog_ActionText(action));
}
