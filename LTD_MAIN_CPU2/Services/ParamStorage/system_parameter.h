/*
 * @FilePath     : \CUBE\LTD_MAIN_CPU2\Services\ParamStorage\system_parameter.h
 * @Description  :
 * @Author       : Aubon
 * @Date         : 2025-07-15 11:01:57
 * @LastEditors  : Duan Xuebin
 * @LastEditTime : 2026-07-02 08:32:30
 * Copyright 2025 Aubon, All Rights Reserved.
 * 2025-07-15 11:01:57
 */
#ifndef CUBE_CPU2_SYSTEM_PARAMETER_H
/* CUBE_CPU2_SYSTEM_PARAMETER_H 是本头文件的包含保护标记；首次展开后置位，防止重复包含造成类型或接口重复定义。 */
#define CUBE_CPU2_SYSTEM_PARAMETER_H

#include <math.h>

#include <stdint.h>
#include <stddef.h>
#include <stdbool.h>
#include "../Safety/Public/safety_output_access.h"
/* 无效值 */
#define UNVALID_LEVEL 999999u /* 液位无效值 */
#define UNVALID_CURRENT 3.5 /* 无效电流哨兵值，单位 mA。 */
#define LEVEL_DOWNLIMIT 100u               /* 盲区液位值 */
#define UNVALID_TEMPERATURE_REALTIME 99999 /* 实时温度无效值 */
#define UNVALID_TEMPERATURE_WIRELESS 9999  /* 无线温度无效值 */
#define UNVALID_POSITION 0                 /* 位置无效值 */
#define UNVALID_DENSITY 0                  /* 密度无效值 */
#define LEVEL_DOWNLIMITWATER 0             /* 盲区水位值 */
#define UNVALID_VCF 1                      /* VCF无效值 */
#define UNVALID_TOV 0                      /* 体积无效值 */
#define UNVALID_GSW 0                      /* 质量无效值 */

#define MAX_MEASUREMENT_POINTS 200 /* 密度分布测量最大点数。 */
#define DEVICE_PROTOCOL_VERSION 48u /* 安全继电器按报警组合校验定值。 */
#define FAULT_AUTO_RECOVERY_RETRY_DEFAULT 3u /* 故障自动恢复默认重试次数。 */
#define FAULT_AUTO_RECOVERY_RETRY_MAX 10u /* 故障自动恢复最大重试次数。 */

/* AO 关闭状态使用的硬件目标电流 3.40 mA，线值单位为 0.01 mA；该值低于正常 4 mA 量程起点，用于表达禁用而非有效过程量。 */
#define AO_DISABLED_CURRENT_MA_X100        340U
#define AO_SAFETY_ALARM_CURRENT_MA_X100   2200U
/* AO 上电初始电流允许下限 3.40 mA，线值单位为 0.01 mA；参数校验和旧结构迁移必须使用同一边界。 */
#define AO_INITIAL_CURRENT_MIN_MA_X100     340U
/* AO 上电初始电流允许上限 22.60 mA，线值单位为 0.01 mA；超过该值的持久化参数必须判无效或归一化。 */
#define AO_INITIAL_CURRENT_MAX_MA_X100     2260U
/* AO 上电电流下限的语义别名；与初始电流下限保持一致，避免 CPU2/CPU3 参数校验使用不同范围。 */
#define AO_POWER_ON_CURRENT_MIN_MA_X100    AO_INITIAL_CURRENT_MIN_MA_X100
/* AO 上电电流上限的语义别名；与初始电流上限保持一致，修改基础边界时该别名自动同步。 */
#define AO_POWER_ON_CURRENT_MAX_MA_X100    AO_INITIAL_CURRENT_MAX_MA_X100
/* AO 固定输出模式允许的最小电流 4.00 mA，线值单位为 0.01 mA。 */
#define AO_FIXED_CURRENT_MIN_MA_X100       400U
/* AO 固定输出模式允许的最大电流 22.50 mA，线值单位为 0.01 mA。 */
#define AO_FIXED_CURRENT_MAX_MA_X100       2250U
/* AO 故障电流模式允许的最小电流 3.40 mA，线值单位为 0.01 mA。 */
#define AO_FAULT_CURRENT_MIN_MA_X100       340U
/* AO 故障电流模式允许的最大电流 22.60 mA，线值单位为 0.01 mA。 */
#define AO_FAULT_CURRENT_MAX_MA_X100       2260U
/* AO 调试模拟输出允许的最小电流 3.40 mA，线值单位为 0.01 mA。 */
#define AO_SIMULATION_CURRENT_MIN_MA_X100  340U
/* AO 调试模拟输出允许的最大电流 23.00 mA，线值单位为 0.01 mA；模拟模式仍不能越过硬件保护范围。 */
#define AO_SIMULATION_CURRENT_MAX_MA_X100  2300U
/* AO 电流校正量允许下限 -1.000 mA，线值单位为 0.001 mA；该值是有符号修正量，不是绝对输出电流。 */
#define AO_CURRENT_CORRECTION_MIN_MA_X1000  (-1000)
/* AO 电流校正量允许上限 +1.000 mA，线值单位为 0.001 mA；校正后结果仍需经过硬件电流限幅。 */
#define AO_CURRENT_CORRECTION_MAX_MA_X1000  1000
/* AO 阻尼时间允许上限 999.9 s，线值单位为 0.1 s；用于限制持久化参数和菜单输入，防止时间换算溢出。 */
#define AO_DAMPING_MAX_X10_S               9999U

/* 模拟量输出工作模式；区分关闭、4～20 mA 电流输出和 HART 从站输出，CPU2 与 CPU3 的枚举数值必须保持一致。 */
typedef enum {
    /* AO 工作模式，CPU2 与 CPU3 的数值约定必须一致。 */
    AO_WORK_MODE_DISABLED = 0U, /* 关闭 AO 输出服务并进入安全关闭路径。 */
    AO_WORK_MODE_CURRENT_OUTPUT = 1U, /* 启用 4～20 mA 电流输出路径。 */
    AO_WORK_MODE_HART_SLAVE_OUTPUT = 2U, /* 启用 HART 从站输出路径。 */
    AO_WORK_MODE_SAFETY_OUTPUT = 3U /* 安全4～20 mA，不启用HART。 */
} AoWorkMode;

typedef enum {
    /* AO 电流制式及固定输出模式选择。 */
    AO_CURRENT_MODE_NE = 0U, /* 采用 NAMUR NE43 电流制式边界。 */
    AO_CURRENT_MODE_US = 1U, /* 采用美国习惯电流制式边界。 */
    AO_CURRENT_MODE_NORMAL = 2U, /* 采用普通 4～20 mA 电流制式。 */
    AO_CURRENT_MODE_FIXED = 3U /* 忽略过程量并输出配置的固定电流。 */
} AoCurrentMode;

typedef enum {
    /* AO 过程量来源选择，决定 0%～100% 量程换算使用的输入值。 */
    AO_PROCESS_SOURCE_TANK_LEVEL = 0U, /* 以储罐油位作为 AO 过程量。 */
    AO_PROCESS_SOURCE_SENSOR_POSITION = 1U, /* 以传感器位置作为 AO 过程量。 */
    AO_PROCESS_SOURCE_WATER_LEVEL = 2U, /* 以水位作为 AO 过程量。 */
    AO_PROCESS_SOURCE_SAFE_INTERFACE = 3U /* 安全输出的固定取值源。 */
} AoProcessSource;

typedef enum {
    /* AO 进入故障状态后的输出动作。 */
    AO_FAULT_ACTION_OUTPUT_CURRENT = 0U, /* 故障时输出配置的故障电流。 */
    AO_FAULT_ACTION_HOLD_LAST_VALID = 1U /* 故障时保持最近一次已经确认有效的电流。 */
} AoFaultAction;

/*
 * AO 配置在协议20中按菜单语义映射到原连续13个槽位。
 * 旧协议布局由启动迁移函数按原始字节解释，结构总尺寸保持不变。
 */
typedef struct {
    /* AO 核心工作配置；CPU2 消费该结构决定工作模式、电流制式、过程量来源及电流零点修正。 */
    uint32_t work_mode; /* AO 工作模式，取值遵循 AoWorkMode。 */
    uint32_t current_mode; /* AO 电流制式或固定输出模式，取值遵循 AoCurrentMode。 */
    uint32_t output_source; /* AO 过程量来源，决定量程换算使用油位、位置或水位。 */
    int32_t current_correction_mA_x1000;     /* 电流修正值，单位0.001mA，复用原SIL/WHG预留槽 */
    uint32_t fixed_current_mA_x100; /* AO 固定电流模式的目标值，单位为 0.01 mA。 */
    int32_t range_0_01mm; /* AO 过程量量程的 0% 端点，单位为 0.1 mm。 */
    int32_t range_100_01mm; /* AO 过程量量程的 100% 端点，单位为 0.1 mm。 */
    uint32_t damping_x10_s; /* AO 阻尼时间的十倍定点值，单位为 0.1 s。 */
    uint32_t fault_mode;                    /* 故障动作：0输出故障电流，1保持上次有效过程电流 */
    uint32_t fault_current_mA_x100; /* 故障电流，单位为 0.01 mA；该字段保存已经缩放的整数定点值，换算物理量时只能应用一次缩放。 */
    uint32_t error_level;                   /* 隐藏预留槽位，固定为0 */
    uint32_t power_on_current_mA_x100;      /* 初始电流，保留原字段名和槽位 */
    uint32_t simulation_current_mA_x100; /* AO 仿真模式目标电流，单位为 0.01 mA。 */
} AoOutputConfig;

/*
 * 函数用途：校验当前安全输出批准的固定字段。
 * 调用场景：参数写入、报警待机来源判定和工程门禁。
 * 关键约束：无外设访问；量程和会话资格由原校验负责。
 */
static inline bool AoOutputConfig_SafetySettingsValid(const AoOutputConfig *config)
{
    return config->work_mode == (uint32_t)AO_WORK_MODE_SAFETY_OUTPUT &&
           config->current_mode == (uint32_t)AO_CURRENT_MODE_NORMAL &&
           config->output_source == (uint32_t)AO_PROCESS_SOURCE_SAFE_INTERFACE &&
           config->current_correction_mA_x1000 == 0 &&
           config->damping_x10_s == 0U &&
           config->fault_mode == (uint32_t)AO_FAULT_ACTION_OUTPUT_CURRENT &&
           config->fault_current_mA_x100 == AO_SAFETY_ALARM_CURRENT_MA_X100 &&
           config->power_on_current_mA_x100 == AO_SAFETY_ALARM_CURRENT_MA_X100;
}

/* AO下发状态，与电流来源分开。本机和LTD使用同一组值。 */
typedef enum {
    AO_APPLY_UNCONFIRMED = 0U,
    AO_APPLY_PENDING = 1U,
    AO_APPLY_DISABLED = 2U,
    AO_APPLY_ORDINARY = 3U,
    AO_APPLY_STANDBY = 4U,
    AO_APPLY_HANDOVER = 5U,
    AO_APPLY_SAFETY_OWNED = 6U,
    AO_APPLY_FAULT = 7U,
    AO_APPLY_CONFIG_INVALID = 8U
} AoApplyState;



/* 密度剖面结果来源；用于标记标准分布、国标、仪表、区间、Wartsila 或 SI 流程，CPU2 与 CPU3 必须使用相同数值。 */
typedef enum {
    /* 剖面测量结果来源；用于跨 CPU 判断点阵布局、完成条件和对外协议投影。 */
    PROFILE_SOURCE_NONE = 0u, /* 结果来源为没有有效剖面来源。 */
    PROFILE_SOURCE_STANDARD = 1u, /* 结果来源为标准密度分布流程。 */
    PROFILE_SOURCE_GB = 2u, /* 结果来源为国标密度分布流程。 */
    PROFILE_SOURCE_METER = 3u, /* 结果来源为仪表直接提供的剖面。 */
    PROFILE_SOURCE_INTERVAL = 4u, /* 结果来源为区间密度测量流程。 */
    PROFILE_SOURCE_WARTSILA = 5u, /* 结果来源为Wartsila 剖面流程。 */
    PROFILE_SOURCE_SI = 6u /* 结果来源为SI Profile 流程。 */
} ProfileSource;

/* SI Profile生命周期阶段，CPU2和CPU3协议18保持相同枚举值。 */
typedef enum {
    /* SI 剖面测量阶段；CPU3 以该阶段配合周期和完成计数判定快照是否可发布。 */
    SI_PROFILE_PHASE_IDLE = 0u, /* 空闲，当前没有 SI 剖面任务。 */
    SI_PROFILE_PHASE_PREPARING = 1u, /* 准备阶段，尚未产生有效点阵。 */
    SI_PROFILE_PHASE_MEASURING = 2u, /* 逐点测量阶段。 */
    SI_PROFILE_PHASE_RETURNING_LEVEL = 3u, /* 测量结束后返回液面阶段。 */
    SI_PROFILE_PHASE_COMPLETE = 4u, /* 完整剖面已经提交。 */
    SI_PROFILE_PHASE_ABORTED = 5u, /* 流程被上层主动中止。 */
    SI_PROFILE_PHASE_FAILED = 6u /* 流程因故障终止。 */
} SiProfilePhase;

#define RELAY_ALARM_CHANNEL_COUNT 4u /* 当前项目只使用 RELAY1~RELAY4 */
#define RELAY_ALARM_FIELD_COUNT   13u /* 每路继电器报警输出配置占用的 32 位字段数 */

typedef enum {
    RELAY_ALARM_OPERATING_DISABLED = 0u,       /* 禁用 */
    RELAY_ALARM_OPERATING_OUTPUT_PASSIVE = 1u, /* 无源输出 */
    RELAY_ALARM_OPERATING_OUTPUT_SIL = 2u,     /* SIL模式 */
    RELAY_ALARM_OPERATING_INVALID = 3u         /* 非法配置隔离标记，不接受写入 */
} RelayAlarmOperatingMode;

typedef enum {
    RELAY_ALARM_DIGITAL_NONE = 0u,       /* 无 */
    RELAY_ALARM_DIGITAL_H = 1u,          /* 高报 */
    RELAY_ALARM_DIGITAL_HH = 2u,         /* 高高报 */
    RELAY_ALARM_DIGITAL_H_OR_HH = 3u,    /* 高报或高高报 */
    RELAY_ALARM_DIGITAL_L = 4u,          /* 低报 */
    RELAY_ALARM_DIGITAL_LL = 5u,         /* 低低报 */
    RELAY_ALARM_DIGITAL_L_OR_LL = 6u,    /* 低报或低低报 */
    RELAY_ALARM_DIGITAL_ANY = 7u         /* 任意报警 */
} RelayAlarmDigitalSource;

typedef enum {
    RELAY_ALARM_CONTACT_NORMALLY_OPEN = 0u,    /* 常开 */
    RELAY_ALARM_CONTACT_NORMALLY_CLOSED = 1u   /* 常闭 */
} RelayAlarmContactType;

typedef enum {
    RELAY_ALARM_MODE_OFF = 0u,       /* 关 */
    RELAY_ALARM_MODE_ON = 1u,        /* 开 */
    RELAY_ALARM_MODE_LATCHING = 2u   /* 锁存 */
} RelayAlarmMode;

typedef enum {
    RELAY_ALARM_ERROR_NO_ALARM = 0u,       /* 无报警 */
    RELAY_ALARM_ERROR_HH_H = 1u,           /* 高高/高报警 */
    RELAY_ALARM_ERROR_H = 2u,              /* 高报警 */
    RELAY_ALARM_ERROR_L = 3u,              /* 低报警 */
    RELAY_ALARM_ERROR_LL_L = 4u,           /* 低低/低报警 */
    RELAY_ALARM_ERROR_ALL_ALARMS = 5u      /* 全部报警 */
} RelayAlarmErrorValue;

typedef enum {
    RELAY_ALARM_SOURCE_TANK_LEVEL = 0u,        /* 储罐液位 */
    RELAY_ALARM_SOURCE_LIQUID_TEMP = 1u,       /* 液相温度 */
    RELAY_ALARM_SOURCE_WATER_LEVEL = 2u,       /* 水位 */
    RELAY_ALARM_SOURCE_DISPLACER_POS = 3u,     /* 浮子位置 */
    RELAY_ALARM_SOURCE_NONE = 4u,              /* 无；保留旧编号 */
    RELAY_ALARM_SOURCE_SAFE_INTERFACE = 5u     /* 安全界位；无安全结果时报警 */
} RelayAlarmSource;

typedef enum {
    RELAY_ALARM_STATE_ACTIVE = 0u,     /* 激活，保持参考程序 0=激活 的语义 */
    RELAY_ALARM_STATE_INACTIVE = 1u    /* 未激活 */
} RelayAlarmState;

/* 继电器锁存报警清除命令值；该字段按瞬时命令处理，CPU2 消费后不得长期保持为“清除”。 */
typedef enum {
    /* 继电器锁存报警清除请求；YES 为一次性动作，消费后应恢复为 NO。 */
    RELAY_ALARM_CLEAR_NO = 0u, /* 不请求清除继电器锁存报警。 */
    RELAY_ALARM_CLEAR_YES = 1u /* 请求一次清除继电器锁存报警；CPU2 消费后复位。 */
} RelayAlarmClearCommand;

#pragma pack(push, 1) /* 继电器子结构必须按1字节对齐，避免父结构中的非对齐访问。 */
typedef struct {
    uint32_t operating_mode;     /* 工作模式 */
    uint32_t digital_source;     /* 数字量源 */
    uint32_t contact_type;       /* 接点类型 */
    uint32_t alarm_mode;         /* 报警模式 */
    uint32_t error_value;        /* 报警值无效时的故障值策略 */
    uint32_t alarm_source;       /* 报警值源 */
    uint32_t HH_alarm_value;     /* 高高报警值，IEEE754 float 原始位 */
    uint32_t H_alarm_value;      /* 高报警值，IEEE754 float 原始位 */
    uint32_t L_alarm_value;      /* 低报警值，IEEE754 float 原始位 */
    uint32_t LL_alarm_value;     /* 低低报警值，IEEE754 float 原始位 */
    uint32_t alarm_hysteresis;   /* 报警滞回值，IEEE754 float 原始位 */
    uint32_t damping_factor;     /* 阻尼因子，预留给后续滤波 */
    uint32_t clear_alarm;        /* 清除锁存报警命令，CPU2 消费后清零 */
} RelayAlarmConfig;
#pragma pack(pop)

/* 模式枚举 */
typedef enum {
	DSM_SENSOR = 12,   /* 一体机传感器 */
	LTD_SENSOR = 13,   /* LTD传感器 */
	DM4_SENSOR = 14,   /* DM4物理传感器；普通运行走V4，安全模式走Safe协议 */
} SENSOR_TYPE;

/* 温度存储到寄存器 */
/* 按原单精度运算顺序和偏移编码温度；只做数值换算，不访问存储。 */
static inline uint32_t TEMP_TO_RAW(float_t t)
{
    const float_t raw_temperature = (t * 100.0f) + 20000.0f;
    return (uint32_t)raw_temperature;
}
#define DENSITY_RAW_SCALE 100U /* 密度内部原始值倍率，单位 0.01kg/m3。 */
#define DENSITY_EXTERNAL_SCALE_X10 10U /* 旧外部协议密度倍率，单位 0.1kg/m3。 */
#define DENSITY_PARAM_MIGRATE_FACTOR 10U /* 旧 x10 密度参数迁移到 x100 的倍率。 */
#define DENSITY_CORRECTION_OLD_BASE_RAW 10000U /* 旧密度修正零点，单位 0.1kg/m3。 */
#define DENSITY_CORRECTION_BASE_RAW 100000U /* 密度修正零点，单位 0.01kg/m3。 */
/* 密度存储到寄存器 */
/* 按原单精度倍率和舍入顺序编码密度；不改变协议精度。 */
static inline uint32_t DENSITY_TO_RAW(float_t d)
{
    const float_t rounded_density = (d * 100.0f) + 0.5f;
    return (uint32_t)rounded_density;
}
/* 寄存器原始温度值转换为工程温度。 */
/* 保留先转有符号数、再减偏移和单精度除法的温度解码顺序。 */
static inline float_t RAW_TO_TEMP(uint32_t raw)
{
    const int32_t signed_temperature = (int32_t)raw - 20000;
    return (float_t)signed_temperature / 100.0f;
}
/* 寄存器原始密度值转换为工程密度。 */
/* 按原单精度除法解码密度原始值，不访问外设或参数存储。 */
static inline float_t RAW_TO_DENSITY(uint32_t raw)
{
    return (((float_t)raw) / 100.0f);
}
/**
 * @brief 系统错误码定义（2025-10修正版）
 * @note  错误码格式：0x00TT000N
 */

/**
 * @brief 系统错误码定义（2025-10 修正版）
 * @note  错误码格式: 0x00TT000N
 */

typedef enum {
    /* ==================== 正常状态 ==================== */
    NO_ERROR = 0,                    /* 正常状态 */
    STATE_SWITCH = 1,                /* 状态切换（非故障） */

    /* ==================== 11 电机驱动故障 (0x000B0000 - 0x000BFFFF) ==================== */
    MOTOR_TMC_COMM_ERROR = 0x000B0002,            /* 电机驱动寄存器通信异常 */
    MOTOR_DISABLED = 0x000B0004,                  /*电机驱动电流未建立*/
    MOTOR_UNKNOWN_FEEDBACK = 0x000B0005,          /*电机驱动故障类型未知*/
    MOTOR_STEP_ERROR = 0x000B000A,                /* 电机运动无有效位移 */
    MOTOR_CHARGE_PUMP_UNDER_VOLTAGE = 0x000B0010, /*电机驱动内部升压不足*/
    MOTOR_OVERTEMPERATURE = 0x000B0011,           /* 电机驱动过温关断 */
    MOTOR_RUN_TIMEOUT = 0x000B0012,               /* 电机整段运行超时 */
    MOTOR_TMC_CONFIG_LOST = 0x000B0003,           /* 电机驱动运行期复位或关键配置丢失 */
    MOTOR_STALL_ERROR = 0x000B000B,               /* 电机堵转 */
    MOTOR_PHASE_SHORT_ERROR = 0x000B0013,         /* 电机相线短路 */
    MOTOR_PHASE_OPEN_ERROR = 0x000B0014,          /* 电机相线断路 */
    MOTOR_DRIVER_OVERTEMP_WARNING = 0x000B0015,   /* 电机驱动过温预警 */
    MOTOR_DRIVER_NOT_INITIALIZED = 0x000B0016,    /* 电机驱动未初始化 */
    MOTOR_STOP_WAIT_TIMEOUT = 0x000B0017,         /*电机未按时停下*/
    MOTOR_ARRIVAL_WAIT_TIMEOUT = 0x000B0018,      /*电机未按时到位*/

    /* ==================== 12 编码器故障 (0x000C0000 - 0x000CFFFF) ==================== */
    ENCODER_TIMEOUT = 0x000C0001,                 /*编码器没有有效位置数据*/
    ENCODER_PARITY_ERROR = 0x000C0002,            /*编码器数据校验失败*/
    ENCODER_LOST_STEP = 0x000C0003,               /*编码器记录位移不足*/
    ENCODER_POWERON_FAIL = 0x000C0005,            /*编码器位置记录不可用*/
    ENCODER_POWERON_CHANGE = 0x000C0006,          /*编码器上电位置跳变*/
    ENCODER_DIFF_EXCESS = 0x000C000A,             /*编码轮周长标定值过大*/
    ENCODER_CORDIC_OVERFLOW = 0x000C000C,         /*编码器角度计算超限*/
    ENCODER_LINEARITY_WARNING = 0x000C000D,       /*编码器角度线性异常（保留定义，当前仅诊断）*/
    ENCODER_OCF_INCOMPLETE = 0x000C000E,          /*编码器角度计算未完成*/
    ENCODER_FIRST_SAMPLE_TIMEOUT = 0x000C000F,    /* 启动后首个有效位置等待超时 */
    ENCODER_CIRCUMFERENCE_CALIBRATION_ERROR = 0x000C0010, /* 编码轮周长标定异常 */
    ENCODER_POSITION_JUMP = 0x000C0011,           /* 编码器运行位置跳变 */

    /* ==================== 13 传感器与密度故障 (0x000D0000 - 0x000DFFFF) ==================== */
    SENSOR_BCC_ERROR = 0x000D0001,                /* 传感器数据校验失败 */
    SONIC_FREQ_ABNORMAL = 0x000D0002,             /*振动管频率异常*/
    SENSOR_DEVICE_COMM_TIMEOUT = 0x000D0003,      /* 传感器设备通信超时 */
    SENSOR_INTERNAL_CPU_COMM_TIMEOUT = 0x000D0005, /* 传感器内部处理单元通信超时 */
    SENSOR_GYRO_ANGLE_ERROR = 0x000D000E,         /* 传感器姿态角异常 */
    SENSOR_INTERNAL_COMM_CHECK_ERROR = 0x000D0010, /*传感器内部通信校验失败*/
    SENSOR_NO_RESONANCE = 0x000D0015,             /* 传感器无谐振 */
    DENSITY_INVALID = 0x000D001A,                 /*密度值超出有效范围*/
    SENSOR_RESP_FORMAT_ERROR = 0x000D001B,        /* 传感器响应格式异常 */
    SENSOR_POWER_SUPPLY_ERROR = 0x000D001C,       /* 传感器供电异常 */
    SENSOR_GYRO_COMM_TIMEOUT = 0x000D001D,        /* 传感器姿态模块通信超时 */
    SENSOR_SELF_TEST_FAILED = 0x000D001E,         /* 传感器自检失败 */
    SENSOR_IDENTITY_MISMATCH = 0x000D001F,        /* 传感器身份不匹配 */
    SENSOR_PROTOCOL_VERSION_INCOMPATIBLE = 0x000D0020, /* 传感器协议版本不兼容 */
    SENSOR_MODE_NOT_READY = 0x000D0021,           /* 传感器模式未就绪 */
    SENSOR_CONFIG_EPOCH_MISMATCH = 0x000D0022,    /*传感器配置批次不一致*/
    SENSOR_STREAM_STATE_ERROR = 0x000D0023,       /* 传感器周期上报状态不一致 */
    SENSOR_DATA_STALE = 0x000D0024,               /* 传感器数据已过期 */
    SENSOR_TEMPERATURE_RANGE_ERROR = 0x000D0025,  /* 传感器温度超出工作范围 */
    SENSOR_REMOTE_INTERNAL_ERROR = 0x000D0026,    /* 传感器远端内部故障 */
    SENSOR_ADDRESS_MISMATCH = 0x000D0027,         /* 传感器通信地址不匹配 */
    SENSOR_SESSION_INVALID = 0x000D0028,          /*传感器连接状态失效*/
    SENSOR_SEQUENCE_ERROR = 0x000D0029,           /*传感器应答序号不一致*/
    SENSOR_HANDSHAKE_REQUIRED = 0x000D002A,       /*传感器需要重新确认连接*/
    SENSOR_REPLAY_DETECTED = 0x000D002B,          /*收到重复的传感器数据*/
    SENSOR_CAPABILITY_UNSUPPORTED = 0x000D002C,   /*传感器不支持所需功能*/
    SENSOR_COMMAND_UNSUPPORTED = 0x000D002D,      /* 传感器命令不支持 */
    SENSOR_ARGUMENT_REJECTED = 0x000D002E,        /*传感器不接受当前参数*/
    SENSOR_MODE_MISMATCH = 0x000D002F,            /* 传感器测量模式不一致 */
    SENSOR_MODE_NOT_ALLOWED = 0x000D0030,         /*传感器当前模式不允许操作*/
    SENSOR_TRANSACTION_PENDING = 0x000D0031,      /*上一次传感器操作尚未完成*/
    SENSOR_DEVICE_BUSY = 0x000D0032,              /* 传感器设备忙 */
    SENSOR_PARAM_CRC_ERROR = 0x000D0033,          /* 传感器参数校验失败 */
    SENSOR_SAMPLE_COUNTER_ERROR = 0x000D0034,     /*传感器采样序号异常*/
    SENSOR_STREAM_STOPPED = 0x000D0035,           /* 传感器周期上报意外停止 */
    SENSOR_STREAM_NOT_ACTIVE = 0x000D0036,        /* 传感器周期上报未启动 */
    SENSOR_STREAM_ALREADY_ACTIVE = 0x000D0037,    /*传感器周期上报重复启动*/
    SENSOR_STREAM_EXIT_FAILED = 0x000D0038,       /* 传感器周期上报退出失败 */

    /* ==================== 14 零点与位置检测故障 (0x000E0000 - 0x000EFFFF) ==================== */
    MEASUREMENT_ZERO_OUT_OF_RANGE = 0x000E0009,   /*零点位置超出允许范围*/
    MEASUREMENT_ZERO_REPEAT_FAIL = 0x000E000B,    /*陀螺仪基准不稳定*/
    POSITION_DATA_INVALID = 0x000E000C,           /* 当前位置数据无效 */
    POSITION_TARGET_OVERRUN = 0x000E000D,         /* 运动越过目标位置 */
    POSITION_ARRIVAL_DEVIATION = 0x000E000E,      /*电机到位偏差过大*/
    POSITION_MOTOR_NOT_STOPPED = 0x000E000F,      /* 结果提交时电机仍未停止 */

    /* ==================== 15 测量过程故障 (0x000F0000 - 0x000FFFFF) ==================== */
    MEASUREMENT_OILLEVEL_HIGH = 0x000F0006,       /*上行找液位到达位置上限*/
    MEASUREMENT_OVERSPEED = 0x000F000F,           /* 液位变化速度异常 */
    MEASUREMENT_HEIGHT_DEVIATION = 0x000F0010,    /* 实高偏差过大，保留 */
    MEASUREMENT_OILLEVEL_LOW = 0x000F0012,        /* 下行未找到液位 */
    MEASUREMENT_OILLEVEL_NOTFOUND = 0x000F0013,   /* 上行未找到液位 */
    MEASUREMENT_WEIGHT_DOWN_FAIL = 0x000F0014,    /*下行未找到罐底*/
    MEASUREMENT_WEIGHT_UP_FAIL = 0x000F0015,      /*上行未找到零点*/
    MEASUREMENT_WATERLEVEL_LOW = 0x000F0016,      /* 下行未找到水位 */
    MEASUREMENT_DENSITY_NO_VALID_POINT = 0x000F0017, /* 密度测量无有效测点 */
    MEASUREMENT_DENSITY_SURFACE_NOTFOUND = 0x000F0018, /* 密度测量未找到油面 */
    MEASUREMENT_DENSITY_LEVEL_TIMEOUT = 0x000F0011, /* 密度闭环找液位超时 */
    MEASUREMENT_FREQUENCY_LEVEL_TIMEOUT = 0x000F0019, /* 频率闭环找液位超时 */
    MEASUREMENT_BOTTOM_RELEASE_FAIL = 0x000F001A, /*探底前未能离开罐底*/
    MEASUREMENT_TANK_HEIGHT_NOT_CONFIGURED = 0x000F001B, /* 未设置罐高标定值 */
    MEASUREMENT_WATER_CALIBRATION_NOT_CONFIGURED = 0x000F001C, /* 未设置水位标定值 */
    MEASUREMENT_DENSITY_PLAN_INVALID = 0x000F001D, /* 密度测点规划失败 */
    MEASUREMENT_TANK_HEIGHT_RESULT_INVALID = 0x000F001E, /* 罐高测量结果无效 */
    MEASUREMENT_WATER_CALC_OUT_OF_RANGE = 0x000F001F, /* 水位标定计算结果越界 */
    MEASUREMENT_LEVEL_REFERENCE_REFRESH_FAILED = 0x000F0022, /* 液位定时矫正失败；15-32/33为历史冻结编号。 */

    /* ==================== 17 参数与存储故障 (0x00110000 - 0x0011FFFF) ==================== */
    PARAM_EEPROM_FAIL = 0x00110001,               /* 参数存储读写失败 */
    PARAM_UNINITIALIZED = 0x00110002,             /* 参数存储未初始化 */
    PARAM_RANGE_ERROR = 0x00110005,               /* 单个参数值超出允许范围 */
    PARAM_CRC_ERROR = 0x00110006,                 /* 参数完整性校验失败 */
    PARAM_CONFIG_MISSING = 0x00110007,            /*关键参数未设置*/
    PARAM_COMBINATION_CONFLICT = 0x00110008,      /* 参数组合互相冲突 */
    PARAM_FEATURE_UNSUPPORTED = 0x00110009,       /* 当前配置不支持所选功能 */
    PARAM_STORAGE_SIZE_MISMATCH = 0x0011000A,     /* 参数存储结构大小不匹配 */
    PARAM_STORAGE_VERSION_MISMATCH = 0x0011000B,  /* 参数存储版本不匹配 */
    PARAM_STORAGE_WRITE_VERIFY_FAILED = 0x0011000C, /* 参数写入后校验失败 */

    /* ==================== 18 扭力检测故障 (0x00120000 - 0x0012FFFF) ==================== */
    WEIGHT_OUT_OF_RANGE = 0x00120001,             /*满载标定扭力超过上限*/
    WEIGHT_UNDER_RANGE = 0x00120002,              /*满载标定扭力低于下限*/
    WEIGHT_COLLISION_DETECTED = 0x00120003,       /*扭力碰撞与限位保护*/
    WEIGHT_DRIFT_ERROR = 0x00120004,              /*空载标定扭力偏离零点*/
    WEIGHT_SENSOR_SATURATION = 0x00120005,        /* 扭力传感器饱和，保留 */
    WEIGHT_COMM_TIMEOUT = 0x00120006,             /* 扭力通信超时 */

    /* ==================== 20 设备通信链路故障 (0x00140000 - 0x0014FFFF) ==================== */
    COMM_UART_TRANSFER_ERROR = 0x00140001,        /* 串口或DMA传输异常 */
    SLIPRING_COMM_FAIL = 0x00140002,              /*无线滑环通信失败*/
    SLIPRING_SIGNAL_WEAK = 0x00140003,            /*无线配对信号不达标*/
    WIRELESS_HOST_COMM_TIMEOUT = 0x00140004,      /* 无线主机通信超时 */
    WIRELESS_SLAVE_COMM_TIMEOUT = 0x00140005,     /* 无线从机未连接或无响应 */
    WIRELESS_RESP_FORMAT_ERROR = 0x00140006,      /* 无线模块响应格式异常 */
    WIRELESS_SCAN_NO_DEVICE = 0x00140008,         /*无线扫描未发现设备*/
    WIRELESS_NAME_NOT_UNIQUE = 0x00140009,        /* 无线名称重复 */
    WIRELESS_NAME_INVALID = 0x0014000A,           /* 无线名称参数无效 */
    WIRELESS_NOT_HOST_MODE = 0x0014000B,          /* 无线模块未处于主机模式 */
    WIRELESS_NAME_NOT_FOUND = 0x0014000C,         /* 无线名称未找到 */

    /* ==================== 21 模拟输出与自检故障 (0x00150000 - 0x0015FFFF) ==================== */
    AD5421_INIT_ERROR = 0x00150002,               /* 模拟输出芯片初始化兜底失败 */
    AD5421_READBACK_ERROR = 0x00150006,           /* 模拟输出控制寄存器回读不一致 */
    AD5421_INTERNAL_COMM_ERROR = 0x00150009,      /* 模拟输出芯片内部通信异常 */
    AD5421_LOOP_CURRENT_HIGH = 0x0015000A,        /* 模拟输出环路电流过高 */
    AD5421_LOOP_CURRENT_LOW = 0x0015000B,         /* 模拟输出环路电流过低或断环 */
    AD5421_LOOP_VOLTAGE_LOW = 0x0015000C,         /* 模拟输出环路供电电压不足 */
    AD5421_SPI_TRANSFER_ERROR = 0x0015000D,       /*主控与模拟量输出模块通信失败*/
    AD5421_ACCESS_BUSY = 0x0015000E,              /* 模拟输出访问冲突 */
    AD5421_OVERTEMP_SHUTDOWN = 0x0015000F,        /* 模拟输出芯片过温关断 */
    AD5421_OVERTEMP_WARNING = 0x00150010,         /* 模拟输出芯片过温预警 */
    RELAY_CONTACT_FEEDBACK_ERROR = 0x00150011,   /* 已启用继电器触点反馈未按时确认 */

    /* ==================== 22 系统与软件故障 (0x00160000 - 0x0016FFFF) ==================== */
    SYSTEM_BUFFER_CAPACITY_ERROR = 0x00160001,    /*内部数据空间不足*/
    SYSTEM_CALL_CONDITION_ERROR = 0x00160002,     /* 内部调用参数或前置条件异常 */
    SYSTEM_CALCULATION_ERROR = 0x00160003,        /* 内部计算无法得到有效结果 */

    /* ==================== 23 整机供电与电源监控故障 (0x00170000 - 0x0017FFFF) ==================== */
    POWER_SUPPLY_24V_UNDERVOLTAGE = 0x00170001,   /* 整机24V供电低于安全阈值 */
    POWER_MONITOR_ADC_OVERRUN = 0x00170002,       /*电源采样数据处理不及时*/
    POWER_MONITOR_DMA_STOPPED = 0x00170003,       /*电源采样传输意外停止*/
    POWER_MONITOR_INIT_FAILED = 0x00170004,       /*电源采样启动失败*/
    POWER_MONITOR_RECOVERY_FAILED = 0x00170005,   /*电源采样连续恢复失败*/
    POWER_LOSS_POSITION_SAVE_FAILED = 0x00170006  /* 低压紧急位置保存未完成 */

} ErrorCode;

/* 测量命令 */
/* 测量命令 */
typedef enum {

    /* ======================= 基础 ======================= */
    CMD_NONE                       = 0,    /* 无命令 */

    /* ======================= 普通指令（测量类 1~99） ======================= */

    /* --- 基础测量动作 --- */
    CMD_BACK_ZERO                  = 1,    /* 回零点 */
    CMD_FIND_OIL                   = 2,    /* 寻找液位 */
    CMD_FIND_WATER                 = 3,    /* 寻找水位 */
    CMD_FIND_BOTTOM                = 4,    /* 寻找罐底 */

    CMD_MEASURE_SINGLE             = 5,    /* 单点测量 */
    CMD_MONITOR_SINGLE             = 6,    /* 单点监测 */
    CMD_SYNTHETIC                  = 7,    /* 综合测量 */

    /* --- 跟随 / 运动控制类（新增，建议 8~9 占位） --- */
    CMD_FOLLOW_WATER               = 8,    /* 水位跟随（新增） */
    CMD_RUN_TO_POSITION            = 9,    /* 电机运行到指定位置（新增） */

    /* --- 密度分布测量（整个系列，与普通液位分布区分） --- */
    CMD_MEASURE_DISTRIBUTED        = 10,   /* 普通分布测量 */
    CMD_GB_MEASURE_DISTRIBUTED     = 11,   /* 国标分布测量 */

    CMD_MEASURE_DENSITY_METER      = 12,   /* 密度每米测量 */
    CMD_MEASURE_DENSITY_RANGE      = 13,   /* 区间密度测量 */
    CMD_WARTSILA_DENSITY_RANGE     = 14,   /* 瓦西莱密度区间测量 */

    /* --- 参数读取类（新增，放在 15，避免占用你后续密度扩展） --- */
    CMD_READ_PART_PARAMS           = 15,   /* 读取部件参数（新增） */
    CMD_CANCEL_MEASUREMENT         = 16,   /* 取消当前测量并进入待机 */
    CMD_MEASURE_INTERFACE_LEVEL    = 17,   /* 安全界位；离线集成阶段禁止启动 */

    /* 普通指令预留 */
    CMD_SI_PROFILE             = 20,
    CMD_RESERVED_CMD2              = 21,
    CMD_RESERVED_CMD3              = 22,

    /* ======================= 调试/强制指令（100~199） ======================= */

    CMD_DEBUG_MODE                 = 100,  /* 进入调试模式 */

    CMD_CALIBRATE_ZERO             = 101,  /* 标定零点 */
    CMD_CALIBRATE_OIL              = 102,  /* 标定液位 */
    CMD_CORRECT_OIL                = 103,  /* 修正液位 */

    CMD_MOVE_UP                    = 104,  /* 上行 */
    CMD_MOVE_DOWN                  = 105,  /* 下行 */

    CMD_SET_EMPTY_WEIGHT           = 106,  /* 设置空载扭力 */
    CMD_SET_FULL_WEIGHT            = 107,  /* 设置满载扭力 */
    CMD_RESTORE_FACTORY            = 108,  /* 恢复出厂设置 */
    CMD_MAINTENANCE_MODE           = 109,  /* 维护模式 */

    /* --- 强制运动 / 强制位置类（新增） --- */
    CMD_FORCE_MOVE_UP              = 113,  /* 电机强制上行（新增） */
    CMD_FORCE_MOVE_DOWN            = 114,  /* 电机强制下行（新增） */
    CMD_RESERVED_CMD7              = 115,  /* reserved */

    /* --- 水位标定（新增，建议归类到标定类） --- */
    CMD_CALIBRATE_WATER            = 116,  /* 水位标定（新增） */

    /* 调试预留 */
    CMD_CALIBRATE_TANKHEIGHT       = 110,  /* 罐高标定 */
    CMD_RESERVED_CMD5              = 111,
    CMD_RESERVED_CMD6              = 112,
    CMD_PAIR_NEAREST_WIRELESS_SLIPRING = 117, /* 匹配最近无线滑环 */
    CMD_MAINTENANCE_EXIT           = 118,  /* 退出维护模式 */
    CMD_CLEAR_ALL_RELAY_LATCHED_ALARMS = 119,  /* 清除全部继电器锁存报警 */

    /* ======================= 其他 ======================= */
    CMD_UNKNOWN                    = 255   /* 未知命令 */

} CommandType;
typedef enum {
    CMD_NONE_DEF                       = 0,    /* 无命令 */
    CMD_BACK_ZERO_DEF                  = 1,    /* 回零点 */
    CMD_FIND_OIL_DEF                   = 2,    /* 寻找液位 */
    CMD_MONITOR_SINGLE_DEF             = 3,    /* 单点监测 */
    CMD_FOLLOW_WATER_DEF               = 4,    /* 水位跟随（新增） */
} DefaultCommandType;

/* 设备状态 */
typedef enum {
    STATE_STANDBY = 0x0000,                   /* 待机状态 */
    STATE_INIT = 0x0001,                      /* 初始化状态 */
    STATE_BACKZEROING = 0x0002,               /* 回零点中 */
    STATE_FINDZEROING = 0x0010,               /* 标定零点中 */
    STATE_SINGLEPOINTING = 0x0011,            /* 单点测量中 */
    STATE_RUNTOPOINTING = 0x0012,             /* 运行到测量点中 */
    STATE_GB_SPREADPOINTING = 0x0013,         /* 国标分布测量中 */
    STATE_SPREADPOINTING = 0x0014,            /* 分布测量中 */
    STATE_CALIBRATIONOILING = 0x0015,         /* 标定液位 */
    STATE_READPARAMETERING = 0x0016,          /* 读取参数中 */
    STATE_RUNUPING = 0x0017,                  /* 向上运行中 */
    STATE_RUNDOWNING = 0x0018,                /* 向下运行中 */
    STATE_SETZEROCIRCLING = 0x0019,           /* 设置零点编码值 */
    STATE_SETZEROANGLING = 0x001A,            /* 设置零点编码值 */
    STATE_EFACTORYSETTING_RESTORING = 0x001B, /* 恢复出厂设置中 */
    STATE_BACKUPING = 0x001C,                 /* 备份配置文件中 */
    STATE_RESTORYING = 0x001D,                /* 恢复配置文件中 */
    STATE_FINDOIL = 0x001E,                   /* 寻找液位中 */
    STATE_FINDWATER = 0x001F,                 /* 寻找水位中 */
    STATE_FINDBOTTOM = 0x0020,                /* 寻找罐底中 */
    STATE_FORCEZERO = 0x0021,                 /* 设置电机零点中 */
    STATE_ONTANKOPRATIONING = 0x0022,         /* 罐上仪表操作中 */
    STATE_SYNTHETICING = 0x0023,              /* 综合指令中 */

    /* ===================== LTD / 新增测量中状态（顺延） ===================== */
    STATE_FOLLOW_WATER_POINT_SEARCHING = 0x0024, /* 寻找水位跟随点中 */
    STATE_METER_DENSITY = 0x0025,              /* 密度每米测量中 */
    STATE_INTERVAL_DENSITY = 0x0026,           /* 液位区间测量中 */
    STATE_GET_FULLWEIGHT = 0x0027,             /* 获取满载扭力中 */
    STATE_GET_EMPTYWEIGHT = 0x0028,            /* 获取空载扭力中 */
    STATE_MAINTENANCEMODE = 0x0029,            /* 维护模式中 */
    STATE_WARTSILA_DENSITY_START = 0x002A,     /* 瓦西莱密度梯度测量开始 */
    STATE_WARTSILA_DENSITY_MEASURING = 0x002B, /* 瓦西莱密度梯度测量中 */
    STATE_RUN_TO_POSITIONING = 0x002C,         /* 运行到指定位置中 */
    STATE_FORCE_RUNUPING = 0x002D,             /* 电机强制上行中 */
    STATE_FORCE_RUNDOWNING = 0x002E,           /* 电机强制下行中 */
    STATE_RESERVED_002F = 0x002F,              /* reserved */
    STATE_CALIBRATE_WATERING = 0x0030,         /* 水位标定中 */
    STATE_CALIBRATE_TANKHEIGHTING = 0x0031,     /* 罐高标定中 */
    STATE_WIRELESS_PAIRING = 0x0032,             /* 无线滑环匹配中 */
    STATE_DEBUG_MODE = 0x0033,                   /* 调试模式中 */

    /* ===================== 完成态（0x80xx） ===================== */
    STATE_FINDZEROOVER = 0x8010,               /* 标定零点完成 */
    STATE_SINGLEPOINTOVER = 0x8011,            /* 单点测量完成 */
    STATE_SPTESTING = 0x8012,                  /* 正在单点检测 */
    STATE_GB_SPREADPOINTOVER = 0x8013,         /* 国标分布测量完成 */
    STATE_SPREADPOINTOVER = 0x8014,            /* 分布测量完成 */
    STATE_FINDOILOVER = 0x8015,                /* 标定液位完成 */
    STATE_READPARAMETEROVER = 0x8016,          /* 读取参数完成 */
    STATE_RUNUPOVER = 0x8017,                  /* 向上运行完成 */
    STATE_RUNDOWNOVER = 0x8018,                /* 向下运行完成 */
    STATE_SETZEROCIRCLOVER = 0x8019,           /* 设置零点编码值完成 */
    STATE_SETZEROANGLOVER = 0x801A,            /* 设置零点编码值完成 */
    STATE_EFACTORYSETTING_RESTOROVER = 0x801B, /* 恢复出厂设置完成 */
    STATE_BACKUPOVER = 0x801C,                 /* 备份配置文件完成 */
    STATE_RESTORYOVER = 0x801D,                /* 恢复配置文件完成 */
    STATE_FLOWOIL = 0x801E,                    /* 液位跟随中（旧逻辑） */
    STATE_FINDWATER_OVER = 0x801F,             /* 寻找水位完成 */
    STATE_FINDBOTTOM_OVER = 0x8020,            /* 寻找罐底完成 */
    STATE_FORCEZERO_OVER = 0x8021,             /* 设置电机零点完成 */
    STATE_ONTANKOPRATIONCOMPLATE = 0x8022,     /* 罐上仪表操作完成 */
    STATE_SYNTHETICING_OVER = 0x8023,          /* 综合指令完成 */

    /* ===================== LTD / 新增完成态 ===================== */
    STATE_FOLLOW_WATERING = 0x8024,            /* 水位跟随中（沿用0x80xx状态码） */
    STATE_COM_METER_DENSITY_OVER = 0x8025,      /* 密度每米测量完成 */
    STATE_INTERVAL_DENSITY_OVER = 0x8026,       /* 液位区间测量完成 */
    STATE_GET_FULLWEIGHT_OVER = 0x8027,         /* 获取满载扭力完成 */
    STATE_GET_EMPTYWEIGHT_OVER = 0x8028,        /* 获取空载扭力完成 */
    STATE_WARTSILA_DENSITY_OVER = 0x8029,       /* 瓦西莱密度梯度测量完成 */
    STATE_RUN_TO_POSITION_OVER = 0x802C,        /* 运行到指定位置完成 */
    STATE_FORCE_RUNUP_OVER = 0x802D,            /* 强制上行完成 */
    STATE_FORCE_RUNDOWN_OVER = 0x802E,          /* 强制下行完成 */
    STATE_RESERVED_802F = 0x802F,              /* reserved */
    STATE_CALIBRATE_WATER_OVER = 0x8030,        /* 水位标定完成 */
    STATE_CALIBRATE_TANKHEIGHT_OVER = 0x8031,   /* 罐高标定完成 */
    STATE_WIRELESS_PAIRING_OVER = 0x8032,        /* 无线滑环匹配完成 */

    STATE_ERROR = 0xFFFF                        /* 故障 */
} DeviceState;

/**
 * @brief 判断当前设备状态是否允许尝试写入CPU2持久参数。
 *
 * @details 调用场景：CPU2最终写门禁和CPU3菜单、外部协议预检查。
 * @note 关键约束：只列出已确认空闲的完成态；持续态、预留态和未来新增状态默认拒绝。
 *
 * @param state 待检查的 CPU2 设备状态；函数按共享持久参数写白名单决定是否允许写入。
 * @return true 表示当前设备状态允许尝试写入CPU2持久参数；false 表示当前设备状态不允许尝试写入CPU2持久参数。
 */
static inline bool DeviceState_AllowsPersistentParamWrite(DeviceState state)
{
    bool is_allowed;

    switch (state) {
    case STATE_STANDBY:
    case STATE_FINDZEROOVER:
    case STATE_SINGLEPOINTOVER:
    case STATE_GB_SPREADPOINTOVER:
    case STATE_SPREADPOINTOVER:
    case STATE_RUNUPOVER:
    case STATE_RUNDOWNOVER:
    case STATE_FINDWATER_OVER:
    case STATE_FINDBOTTOM_OVER:
    case STATE_SYNTHETICING_OVER:
    case STATE_COM_METER_DENSITY_OVER:
    case STATE_INTERVAL_DENSITY_OVER:
    case STATE_GET_FULLWEIGHT_OVER:
    case STATE_GET_EMPTYWEIGHT_OVER:
    case STATE_RUN_TO_POSITION_OVER:
    case STATE_FORCE_RUNUP_OVER:
    case STATE_FORCE_RUNDOWN_OVER:
    case STATE_CALIBRATE_WATER_OVER:
    case STATE_CALIBRATE_TANKHEIGHT_OVER:
    case STATE_WIRELESS_PAIRING_OVER:
    case STATE_ERROR:
        is_allowed = true;
        break;
    default:
        is_allowed = false;
        break;
    }
    return is_allowed;
}

/**
 * @brief 根据CPU2完整运行上下文判断持久参数写入权限。
 *
 * @details 调用场景：FC10最终门禁和主机策略矩阵测试。
 * @note 关键约束：错误态忽略错误码但必须停止自动恢复；普通完成态必须无错误。
 *
 * @param state CPU2 当前设备状态；函数还会结合当前命令、待执行命令、故障码和恢复活动态共同判权。
 * @param current_command 当前值命令。
 * @param pending_command 命令。
 * @param error_code 待记录、转换或判断的错误码。该值是当前整机故障状态，参数写门禁结合设备状态和恢复活动态决定是否放行。
 * @param fault_recovery_active true 表示当前处于故障恢复流程，false 表示普通运行流程。
 * @return true 表示设备处于允许写参数的稳定上下文；自动恢复未占用，且当前/待命令和错误状态满足白名单；false 表示恢复正在运行、业务命令占用，设备状态不允许写入，或存在未清故障。
 */
static inline bool DeviceContext_AllowsPersistentParamWrite(
    DeviceState state,
    CommandType current_command,
    CommandType pending_command,
    uint32_t error_code,
    bool fault_recovery_active)
{
    if (!DeviceState_AllowsPersistentParamWrite(state)) {
        return false;
    }
    if ((current_command != CMD_NONE) || (pending_command != CMD_NONE)) {
        return false;
    }
    if (state == STATE_ERROR) {
        return !fault_recovery_active;
    }
    return error_code == (uint32_t)NO_ERROR;
}


/* 设备状态结构体 */
typedef struct {
	/* ---- 设备核心状态 ---- */
	uint32_t work_mode;          /* 工作模式（0:工作模式 1.调试模式 78.解锁模式） */
	DeviceState device_state;    /* 设备运行状态 */
	uint32_t error_code;         /* 当前错误码（0表示无错误） */
	CommandType current_command; /* 当前指令 */

	/* ---- 标志位 ---- */
	uint32_t zero_point_status; /* 零点状态（0-正常 1-需要回零） */
	uint32_t parameter_update_flag; /* 普通参数完成代次，同值双槽已确认或至少一槽写后读回成功即递增；安全资格另判 */
    uint32_t loading_unloading_active;        /* /< 装卸液过程标志，供 CPU3/SI 判断工况 */
    uint32_t manual_alarm_inhibit;            /* /< 协议兼容保留字段，固定为0，当前无业务消费者 */
    uint32_t maintenance_mode_active;         /* /< 非阻塞维护模式，非持久化且不覆盖主运行状态 */
    uint32_t relay_alarm_inhibit_effective;   /* /< 维护模式造成的继电器最终动作屏蔽状态 */
    uint32_t relay_alarm_action_mask;         /* /< bit0~bit3为K1~K4最终逻辑报警动作 */
} DeviceStatus;
/* 单点密度数据 */
typedef struct {
	uint32_t temperature;          /* /< 温度 */
	uint32_t density;              /* /< 密度 */
	uint32_t temperature_position; /* /< 温度密度位置 */
	uint32_t standard_density;     /* /< 标准密度 */
	uint32_t vcf20;                /* /< 体积修正系数 (VCF20) */
	uint32_t weight_density;       /* /< 计重密度 */
} DensityMeasurement;
/**
 * @brief 密度分布数据
 */
typedef struct {
	uint32_t average_temperature;                                   /* /< 温度 */
	uint32_t average_density;                                       /* /< 密度 */
	uint32_t average_standard_density;                              /* /< 标准密度 */
	uint32_t average_vcf20;                                         /* /< 体积修正系数 (VCF20) */
	uint32_t average_weight_density;                                /* /< 计重密度 */
	uint32_t measurement_points;                                    /* /< 实际测量点数 */
	uint32_t Density_oil_level;                                     /* 密度分布测量时的液位值(0.1mm) */
    uint32_t profile_complete_latched;        /* /< 分布测量完成锁存，失败或命令切换不置位 */
    uint32_t profile_complete_counter;        /* /< 分布测量完成计数，CPU3 用于锁存 profile 时间戳 */
    uint32_t profile_source;                  /* profile result source: 0=none, 1=standard, 2=GB, 3=meter, 4=interval, 5=Wartsila, 6=SI */
    uint32_t profile_blocked_by_process;      /* /< 分布测量被当前工况阻止标志 */
    uint32_t profile_temp_deviation_alarm;    /* /< 分布温度偏差报警状态 */
    uint32_t profile_density_deviation_alarm; /* /< 分布密度偏差报警状态 */
	DensityMeasurement single_density_data[MAX_MEASUREMENT_POINTS]; /* 200个点的密度测量数据 */

} DensityDistribution;

/* SI Profile独立运行态，避免普通分布结果整结构赋值破坏生命周期代次。 */
typedef struct {
    /* SI 剖面流程对外发布的最小运行态；阶段、周期计数和已完成点数必须来自同一次快照。 */
    uint32_t phase; /* 当前剖面或状态机阶段；消费者必须按对应枚举解释。 */
    uint32_t cycle_counter; /* 剖面测量周期计数；每开始一个新周期递增，用于区分不同点阵。 */
    uint32_t progress_points; /* 当前周期已经完成并可报告的剖面测点数。 */
} SiProfileRuntime;

/**
 * @brief  调试数据
 */
typedef struct {
    /* 位置相关 */
	int32_t current_encoder_value; /* /< 当前编码值 */
	int32_t sensor_position;       /* /< 传感器位置 */
	int32_t cable_length;          /* /< 尺带长度; */
	int32_t motor_step;            /* /< 电机步进值 */
	int32_t motor_distance;        /* /< 电机距离值(单位: 0.1mm) */

    /* 频率与温度、电压 */
	uint32_t frequency;            /* /< 当前频率 */
	uint32_t temperature;          /* /< 温度 (单位: 0.01°C) */
	uint32_t air_frequency;        /* /< 空气中频率 */
	uint32_t current_amplitude;    /* /< 当前幅值 */
	uint32_t water_capacitance_x10; /* /< 水位电容快照(单位: 0.1pF) */

    /* 扭力相关 */
    uint32_t current_weight;       /* /< 当前扭力值 */
    uint32_t torque_temperature_bits; /* /< 扭力模块温度IEEE754原始位 */

    /* 姿态角 */
    int32_t  angle_x;              /* /< X 轴角度 */
    int32_t  angle_y;              /* /< Y 轴角度 */

    /* 电机状态相关 */
    uint32_t motor_speed;          /* /< 电机速度（0.01m/min） */
    uint32_t  motor_state;          /* /< 电机状态: 0 停止, 1 上行, 2 下行 */

    /* 多参数传感器调试测量结果 */
    float_t magnetic_zero_voltage;   /* /< 磁零点电压，单位 V */
    float_t dynamic_viscosity_cp;    /* /< 动力黏度，单位 cP */
    float_t kinematic_viscosity_cst; /* /< 运动黏度，单位 cSt */
    float_t supply_voltage_v;        /* /< 传感器供电电压，单位 V */
} DebugData;


/**
 * @brief  实高测量数据
 */
typedef struct {
	uint32_t calibrated_liquid_level; /* /< 标定液位时实高 */
	uint32_t current_real_height;     /* /< 当前实高 */
    uint32_t bottom_reference_valid;  /* /< 探底参考位置是否有效，供 CPU3 映射 SI Bottom Reference */
} ActualHeightMeasurement;

/**
 * @brief  液位测量数据
 */
typedef struct {
	uint32_t oil_level;                          /* /< 液位跟随液位值 */
	uint32_t air_frequency;		/* 空气中频率 */
	uint32_t oil_frequency;		/* 油中频率 */
	uint32_t follow_frequency;		/* 液位跟随频率 */
	uint32_t current_frequency;	/* 当前频率 */
    uint32_t probe_at_liquid_level;       /* /< 探头是否位于液位点，找液位成功后置位 */
    uint32_t liquid_stable;               /* /< 液体稳定标志，找液位成功后置位 */
    uint32_t manual_level_update_inhibit; /* /< 人工/强制动作期间发布的兼容状态，当前无业务消费者 */
} OilMeasurement;

/**
 * @brief  液位测量数据
 */
typedef struct {
	uint32_t water_level;                        /* /< 测量水位的值 */
	float_t zero_capacitance;
	/* 水位测量过程中用于比较油相基准和当前位置的电容结果。 */
	float_t oil_capacitance; /* 进入水位判定前锁存的油相基准电容。 */
	float_t current_capacitance; /* 当前位置最新测得的水位探头电容。 */
} WaterMeasurement;

typedef enum {
    WIRELESS_PAIRING_RESULT_NONE = 0U,      /* 未执行或无结果 */
    WIRELESS_PAIRING_RESULT_RUNNING = 1U,   /* 正在匹配 */
    WIRELESS_PAIRING_RESULT_SUCCESS = 2U,   /* 匹配成功 */
    WIRELESS_PAIRING_RESULT_FAILED = 3U     /* 匹配失败 */
} WirelessPairingResult;

typedef struct {
    float_t alarm_value;        /* 当前报警值，参考程序 alarm_para_onlyread.alarm_value */
    uint32_t HH_alarm;        /* 高高报警，0=激活，1=未激活 */
    uint32_t H_alarm;         /* 高报警，0=激活，1=未激活 */
    uint32_t HH_H_alarm;      /* 高高或高报警，0=激活，1=未激活 */
    uint32_t L_alarm;         /* 低报警，0=激活，1=未激活 */
    uint32_t LL_alarm;        /* 低低报警，0=激活，1=未激活 */
    uint32_t LL_L_alarm;      /* 低低或低报警，0=激活，1=未激活 */
    uint32_t any_error;       /* 任意报警，0=激活，1=未激活 */
    uint32_t clear_alarm;     /* 清除锁存报警命令运行态，参考程序不存储类参数 */
} RelayAlarmRuntimeState;

typedef struct {
    uint32_t result;                         /* 无线滑环匹配结果 */
    uint32_t mac_valid;                      /* MAC 是否有效 */
    uint32_t mac_high;                       /* AA:BB */
    /* CPU2/CPU3 共享的无线配对状态字段。 */
    uint32_t mac_mid;                        /* CC:DD */
    uint32_t mac_low;                        /* EE:FF */
    uint32_t error_code;                     /* 失败时的 CPU2 错误码 */
    uint32_t update_counter;                 /* CPU2 每次状态变化递增 */
    uint32_t connection_valid;               /* 当前蓝牙连接是否有效 */
    uint32_t rssi_valid;                     /* 当前蓝牙 RSSI 是否有效 */
    int32_t rssi;                            /* 当前蓝牙 RSSI，单位 dB */
    uint32_t connection_error_code;          /* 当前连接/RSSI 查询错误码 */
    uint32_t rssi_update_counter;            /* CPU2 每次 RSSI 快照查询递增 */
} WirelessPairingStatus;

/* 测量结果结构体，输入寄存器 */
typedef struct {
	DeviceStatus device_status;                  /* /< 设备状态 */
	DebugData debug_data;                        /* /< 调试数据 */
	OilMeasurement oil_measurement;                /* /< 液位测量数据 */
	WaterMeasurement water_measurement;          /* /< 水位测量数据 */
	ActualHeightMeasurement height_measurement;  /* /< 实高测量数据 */
	DensityMeasurement single_point_measurement; /* /< 单点测量数据 */
	DensityMeasurement single_point_monitoring;  /* /< 单点监测数据 */
	DensityDistribution density_distribution;    /* /< 密度分布测量数据 */
    SiProfileRuntime si_profile_runtime;            /* /< SI Profile生命周期运行态 */
    WirelessPairingStatus wireless_pairing_status; /* /< 无线滑环匹配状态 */
    RelayAlarmRuntimeState relay_alarm_runtime[RELAY_ALARM_CHANNEL_COUNT]; /* /< 继电器报警输出每路运行态 */
    uint32_t measurement_complete_counter;      /* /< 单点测量真实稳定结果代际 */
    uint32_t monitoring_sample_counter;         /* /< 固定点监测真实稳定样本代际 */

} MeasurementResult;

/* 设备参数结构体 */
#pragma pack(push, 1) /* 确保结构体紧凑对齐（防止编译器填充） */
typedef struct {
    /* 指令 */
    CommandType command;                  /* 当前指令 */

    /* ===================== 基础参数 ===================== */
    uint32_t sensorType;                  /* 传感器类型 */
    uint32_t sensorID;                    /* 传感器编号 */
    uint32_t sensorSoftwareVersion;       /* 传感器软件版本 */
    uint32_t softwareVersion;             /* LTD 软件版本 */
    CommandType powerOnDefaultCommand;    /* 上电默认指令 */
    uint32_t error_auto_back_zero;        /* 错误自动回零标志，取值为 0 或 1。 */
    uint32_t error_stop_measurement;      /* 错误停止测量标志，取值为 0 或 1。 */

    uint32_t protocolVersion;             /* CPU2/CPU3共享协议版本，旧程序该字段默认为0 */
    uint32_t fault_auto_recovery_retry_limit; /* 故障自动恢复重跑次数上限：0关闭，1~10为最多重跑次数 */
    uint32_t water_level_hysteresis_time_s; /* 水位滞后时间预留参数，单位s，当前不参与运行逻辑 */

    /* ===================== 电机与编码器参数 ===================== */
    uint32_t position_source_auto_switch;       /* 位置源自动切换(0=不切换,1=自动切换) */
    uint32_t motor_current;              /* 电机运行电流(1~31，异常恢复为16) */
    uint32_t encoder_wheel_circumference_mm; /* 编码轮周长(0.001mm) */
    uint32_t max_motor_speed;                 /* 最大电机速度，单位为 0.01m/min。 */
    uint32_t first_loop_circumference_mm;     /* 尺带首圈周长(0.1mm) */
    uint32_t tape_thickness_mm;               /* 尺带厚度(0.001mm) */
    uint32_t position_count_mode;          /* 当前记步模式(0=编码轮,1=电机步进) */
    uint32_t motor_count_first_loop_circumference_mm; /* 电机记步局部首圈周长(0.001mm) */

    /* ===================== 扭力参数 ===================== */
    int32_t empty_weight;                /* 空载扭力 */
    uint32_t empty_weight_upper_limit;    /* 空载扭力上限 */
    uint32_t empty_weight_lower_limit;    /* 空载扭力下限 */
    uint32_t full_weight;                 /* 满载扭力 */
    uint32_t full_weight_upper_limit;     /* 满载扭力上限 */
    uint32_t full_weight_lower_limit;     /* 满载扭力下限 */
    uint32_t weight_upper_limit_ratio;    /* 扭力变化量检测上限比例 */
    uint32_t weight_lower_limit_ratio;    /* 扭力变化量检测下限比例 */

    uint32_t reserved8;                   /* 预留 */
    uint32_t reserved9;                   /* 预留（新增） */

    /* ===================== 零点测量 ===================== */
    uint32_t zero_weight_threshold_ratio;     /* 零点扭力阈值比例 */
    uint32_t weight_ignore_zone;              /* 零点下扭力不检测区域(建议 0.1mm) */
    uint32_t max_zero_deviation_distance;     /* 零点最大偏差距离(建议 0.1mm) */
    uint32_t findZeroDownDistance;            /* 找零点完成后下行距离(0.1mm) */

    uint32_t liquidLevelReferenceRefreshEnable; /* 液位定时矫正开关，0关闭/1启用，原reserved10。 */
    uint32_t liquidLevelReferenceRefreshIntervalMin; /* 刷新周期，60..10080分钟，默认1440，原reserved11。 */

    /* ===================== 液位测量 ===================== */
    uint32_t tankHeight;                     /* 液位罐高(0.1mm) */
    uint32_t liquid_sensor_distance_diff;    /* 液位传感器距离差(0.1mm) */
    uint32_t blindZone;                      /* 液位盲区(0.1mm) */
    uint32_t oilLevelThreshold;              /* 液位找液阈值 */
    uint32_t oilLevelHysteresisThreshold;    /* 液位滞后阈值 */
    uint32_t liquidLevelMeasurementMethod;   /* 液位测量方式 0 空气+液体频率/2 1：按设置频率步进跟随 2 密度连续跟随 4 连续相对频率 5 连续定频 */
    uint32_t oilLevelFrequency;              /* 液位跟随频率 */
    uint32_t oilLevelDensity;                /* 液位跟随密度 */
    uint32_t oilLevelHysteresisTime;         /* oil level hysteresis time */

    /* ===================== 水位测量参数 ===================== */
    uint32_t water_tank_height;                 /* 水位罐高(0.1mm) */
    uint32_t water_level_mode;                  /* 水位测量方式 */
    uint32_t waterBlindZone;                    /* 水位盲区(0.1mm) */
    uint32_t water_cap_threshold;               /* 水位电容阈值（建议明确倍率，如 x1000） */
    uint32_t water_find_cap_threshold;              /* 水位寻找电容阈值（建议明确倍率，如 x1000） */
    uint32_t maxDownDistance;                   /* 水位/罐底测量水位最大下行距离，单位为 0.1mm。 */
    uint32_t zero_cap;                          /* 零点电容值 */
    uint32_t water_stable_threshold;            /* 水位稳定阈值 */
    uint32_t waterLevelCorrection;              /* 水位修正值 */

    /* ===================== 罐高/罐底测量 ===================== */
    uint32_t bottom_detect_mode;          /* 罐底测量模式 */
    uint32_t bottom_angle_threshold;      /* 探底角度阈值（务必明确单位/倍率） */
    uint32_t bottom_weight_threshold;     /* 触底减重量，候选下限=入口基准-本值；探底时须为1..INT32_MAX。 */
    uint32_t refreshTankHeightFlag;       /* 是否更新液位罐高 */
    uint32_t maxTankHeightDeviation;      /* 实测罐高最大偏差 */
    uint32_t initialTankHeight;           /* 罐高标定保存的实测罐高 */
    uint32_t currentTankHeight;           /* 罐高标定保存的标定罐高 */
    uint32_t bottom_encoder_correction_enable; /* 罐底后编码器修正(0=不修正,1=修正) */
    uint32_t water_lag_cap_threshold;  /* 水位滞后电容阈值(x1000)，稳定监测中偏离目标超过该值后返回跟随 */

    /* ===================== 密度和温度修正参数 ===================== */
    uint32_t densityCorrection;           /* 密度修正值、磁通量D */
    uint32_t temperatureCorrection;       /* 温度修正值、磁通量T */

    /* 保留原槽和高字在前的共享镜像，标定命令独占这两项的写入。 */
    union {
        uint32_t reserved18;
        int32_t cableCoordinateOffset01mm; /* 换算尺带长度时加上的探底标定差值。 */
    };
    union {
        uint32_t reserved19;
        int32_t oilLevelCorrection01mm; /* 只加到普通液位输出。 */
    };

    /* ===================== 分布/区间测量参数 ===================== */
    uint32_t requireBottomMeasurement;         /* 是否测罐底 */
    uint32_t requireWaterMeasurement;          /* 是否测水位 */
    uint32_t requireSinglePointDensity;        /* 是否测单点密度 */
    uint32_t spreadMeasurementOrder;           /* 分布测量顺序 */
    uint32_t spreadMeasurementMode;            /* 分布测量模式 */
    uint32_t spreadMeasurementCount;           /* 分布测量数量 */
    uint32_t spreadMeasurementDistance;        /* 分布测量间距 */
    uint32_t spreadTopLimit;                   /* 最高点距液面（0.1mm） */
    uint32_t spreadBottomLimit;                /* 最低点距罐底（，0.1mm） */
    uint32_t spreadPointHoverTime;             /* 第一测量点悬停时间 */
    uint32_t intervalMeasurementTopLimit;      /* 区间测量上限（距液面，0.1mm） */
    uint32_t intervalMeasurementBottomLimit;   /* 区间测量下限（距罐底，0.1mm） */

    uint32_t reserved20;                 /* 预留 */
    uint32_t reserved21;                 /* 预留（新增） */

    /* ===================== Wartsila 密度区间测量参数 ===================== */
    uint32_t wartsila_upper_density_limit;        /* 上限 */
    uint32_t wartsila_lower_density_limit;        /* 下限 */
    uint32_t wartsila_density_interval;           /* 步进 */
    uint32_t wartsila_max_height_above_surface;   /* 最高测点距液面距离(0.1mm 或按定义) */

    uint32_t wartsila_bottom_detect_interval; /* 瓦锡兰探底间隔：0不探底，N表示每N次测量后探底一次，范围0~100 */
    uint32_t bottom_encoder_correction_tank_height; /* 探底修正罐高，仅用于罐底后编码器修正，0表示沿用液位罐高 */


    /* ===================== 4-20mA 输出 ===================== */
    AoOutputConfig ao_output;            /* AO 配置；固定为 13 个连续 32 位槽位 */

    /* ===================== 指令参数 ===================== */
    uint32_t calibrateOilLevel;              /* 标定液位值 */
    uint32_t calibrateWaterLevel;            /* 水位标定值 */
    uint32_t calibrateTankHeight;           /* 罐高标定值 */
    uint32_t singlePointMeasurementPosition; /* 单点测量位置 */
    uint32_t singlePointMonitoringPosition;  /* 单点监测位置 */
    uint32_t densityDistributionOilLevel;    /* 电机指令的运行位置 */
    uint32_t motorCommandDistance;           /* 电机指令的运行距离 */

    uint32_t reserved28;                 /* 预留 */
    uint32_t reserved29;                 /* 预留（新增） */

    /* ===================== Tape compensation ===================== */
    uint32_t lastOilCorrectionLevel;     /* 上次液位修正液位 */
    uint32_t tankGasPhaseTemperature;    /* tank gas phase temperature */
    /* 设备参数结构末尾的尺带温度补偿字段。 */
    uint32_t tapeExpansionCoefficient;   /* tape expansion coefficient */
    uint32_t tapeCalibrationTemperature; /* tape calibration temperature */

    uint32_t si_profile_first_point;              /* SI profile首个停点，单位0.1mm */
    uint32_t si_profile_increment;                /* SI profile点间距，单位0.1mm */
    uint32_t si_profile_dwell_time;               /* SI profile每点停稳等待时间，单位s */
    uint32_t si_profile_bottom_detect_interval;   /* SI profile探底频次，1表示每次探底 */

    /* ===================== 继电器报警输出配置（四路） ===================== */
    RelayAlarmConfig relayAlarm[RELAY_ALARM_CHANNEL_COUNT];

    /* ===================== 元信息与校验 ===================== */
    uint32_t param_version;              /* 参数结构版本号 */
    uint32_t struct_size;                /* DeviceParameters 结构的字节大小。 */
    uint32_t magic;                      /* 0x4C54444D = 'LTDM' */
    uint32_t crc;                        /* CRC32 */
} DeviceParameters;
#pragma pack(pop)

_Static_assert(sizeof(RelayAlarmConfig) == 52U, "RelayAlarmConfig layout changed");
_Static_assert(_Alignof(RelayAlarmConfig) == 1U, "RelayAlarmConfig alignment changed");
#if defined(__arm__) || defined(__thumb__)
_Static_assert(offsetof(DeviceParameters, relayAlarm) == 458U, "DeviceParameters relayAlarm offset changed");
_Static_assert(sizeof(DeviceParameters) == 682U, "DeviceParameters size changed");
#endif

/* 设备参数打印场景。 */
typedef enum {
    /* 触发参数诊断输出的业务事件。 */
    PARAM_PRINT_BOOT_FULL = 0, /* 上电装载完成后打印完整参数清单。 */
    PARAM_PRINT_FACTORY_RESET_FULL, /* 恢复出厂参数后打印完整参数清单。 */
    PARAM_PRINT_SAVE_META, /* 参数保存时仅打印版本、长度、魔术字和 CRC 摘要。 */
    PARAM_PRINT_MANUAL_FULL, /* 收到人工诊断命令后打印完整参数清单。 */
    PARAM_PRINT_SAVE_SKIP /* 高频保存路径跳过详细参数打印。 */
} DeviceParamPrintEvent;

#define FRAM_PARAM_A_ADDRESS 0x0000u /* 参数存储 A 分区 FRAM 起始地址。 */
#define FRAM_PARAM_SLOT_SIZE 0x0800u /* 参数存储单个分区大小。 */
#define FRAM_PARAM_B_ADDRESS (FRAM_PARAM_A_ADDRESS + FRAM_PARAM_SLOT_SIZE) /* 参数存储 B 分区 FRAM 起始地址。 */
#define FRAM_PARAM_ADDRESS FRAM_PARAM_A_ADDRESS /* 兼容旧代码 */
#define CRC_SEED 0xFFFFFFFF       /* CRC初始值 */

/* 位置记步来源：0 使用编码轮，1 使用 TMC5130 XACTUAL 电机步进。 */
#define POSITION_COUNT_MODE_ENCODER 0u /* 位置计数模式：使用编码器。 */
#define POSITION_COUNT_MODE_MOTOR   1u /* 位置计数模式：使用电机步数。 */
/* 流程是否允许自动切换位置源：0=不切换，1=自动切换。 */
#define POSITION_SOURCE_AUTO_SWITCH_DISABLE 0u /* 位置计数配置枚举值：位置 来源 自动 切换 禁止。 */
#define POSITION_SOURCE_AUTO_SWITCH_ENABLE  1u /* 位置来源自动切换：启用。 */
/* 罐底测量完成后是否修正编码器当前值：0=不修正，1=修正。 */
#define BOTTOM_ENCODER_CORRECTION_DISABLE 0u /* 罐底编码器校正：禁用。 */
#define BOTTOM_ENCODER_CORRECTION_ENABLE  1u /* 罐底编码器校正：启用。 */
/* TMC5130 电机运行电流编码值，异常值恢复为 16。 */
#define MOTOR_CURRENT_DEFAULT       12u /* 电机控制参数：电机 当前 默认值。 */
#define MOTOR_CURRENT_MIN           1u /* TMC5130 电机运行电流编码最小值。 */
#define MOTOR_CURRENT_MAX           31u /* TMC5130 电机运行电流编码最大值。 */

/* **************** 全局变量 *************************** */

/*
 * 参数装载结果必须显式区分介质失败和暂时仲裁冲突。
 * BUSY 的数值不是 false，调用方禁止把该枚举直接作为布尔条件使用。
 */
typedef enum {
    DEVICE_PARAM_LOAD_FAILED = 0,
    DEVICE_PARAM_LOAD_SUCCESS = 1,
    DEVICE_PARAM_LOAD_BUSY = 2
} DeviceParamLoadResult;

extern volatile MeasurementResult g_measurement; /* 测量结果 */
extern volatile DeviceParameters g_deviceParams; /* 设备参数 */

/* 命令前置参数字段；顺序同时用于运行快照和逐字段写入代次。 */
typedef enum {
    /* 命令参数快照数组的字段索引；每一项拥有独立代际，防止命令与参数错配。 */
    DEVICE_COMMAND_ARG_CALIBRATE_OIL_LEVEL = 0, /* 标定油位命令使用的目标油位参数槽。 */
    DEVICE_COMMAND_ARG_CALIBRATE_WATER_LEVEL, /* 标定水位命令使用的目标水位参数槽。 */
    DEVICE_COMMAND_ARG_CALIBRATE_TANK_HEIGHT, /* 标定罐高命令使用的目标罐高参数槽。 */
    DEVICE_COMMAND_ARG_SINGLE_POINT_MEASUREMENT_POSITION, /* 单点密度测量命令使用的位置参数槽。 */
    DEVICE_COMMAND_ARG_SINGLE_POINT_MONITORING_POSITION, /* 单点监测命令使用的位置参数槽。 */
    DEVICE_COMMAND_ARG_DENSITY_DISTRIBUTION_OIL_LEVEL, /* 密度分布命令使用的液位参数槽。 */
    DEVICE_COMMAND_ARG_MOTOR_COMMAND_DISTANCE, /* 电机运动命令使用的距离参数槽。 */
    DEVICE_COMMAND_ARG_COUNT /* 命令参数槽总数，仅用于数组容量和边界检查。 */
} DeviceCommandArgumentField;

/**
 * @brief 记录命令前置参数写入、绑定待执行命令，并为当前执行或自动重试选择稳定参数快照。
 *
 * @details 调用场景：CPU2 FC10 成功提交、内部命令入队以及主循环真正执行命令前。
 * @note 关键约束：只固定参数生命周期，不改变任何命令的打断、重复执行或状态切换规则。
 */
void DeviceCommandArguments_RecordWrite(uint16_t start, uint16_t count);
/**
 * @brief 把当前七字段与已经接受的待执行命令原子绑定。
 *
 * @details 调用场景：Modbus 命令寄存器写入成功后。
 * @note 关键约束：只更新 pending 快照，不得覆盖正在执行命令的 active 快照。
 *
 * @param command 已被接受、准备执行的 CommandType 命令；函数原子捕获并绑定当前七个前置参数。
 */
void DeviceCommandArguments_CapturePending(CommandType command);
/**
 * @brief 由 CPU2 内部路径入队正式命令并同步绑定当前七字段。
 *
 * @details 调用场景：上电默认命令、串口命令和业务内部续接命令。
 * @note 关键约束：命令值和参数快照在同一短临界区发布。
 *
 * @param command 准备写入内部待执行槽的正式 CommandType 命令。
 */
bool DeviceCommand_Queue(CommandType command);
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
/* 已真实关闭准入的线程短临界区内作废旧pending；不清在途active参数、不改持久参数。 */
bool DeviceCommand_DiscardPendingForSafetyHandoverLocked(void);
#endif
/**
 * @brief 原子取走一个待执行正式命令，并同步把其 pending 参数提升为 active 参数。
 *
 * @details 调用场景：主循环在原始串口命令分支之后、自动恢复分支之前调用。
 * @note 关键约束：命令读取、条件清零和参数提升位于同一短临界区；不消费其它命令的 pending 快照。
 *
 * @param command 命令输出指针；成功取队列时写入待执行 CommandType，队列为空时保持调用方原值。
 * @return true 表示已原子取走一项 pending 正式命令，并把对应 pending 参数提升为 active 参数；false 表示输出指针为空或当前没有待执行命令。
 */
bool DeviceCommand_TakePending(CommandType *command);
/**
 * @brief 在调用方已关闭中断的最终仲裁区内准备正式命令或恢复重试候选。
 *
 * @details 调用场景：FaultRecovery_Poll 产生重试候选后，由主循环与 FaultRecovery_CommitRetryDispatchLocked() 在同一个短临界区内调用。
 *
 * @param retry_command FaultRecovery_Poll() 返回的原恢复命令候选。
 * @param selected_command 返回最终选择；原始帧待解析或前置条件不满足时为 CMD_NONE，正式 pending 命令和恢复候选分别返回对应命令。
 * @return true 表示选中了新的 pending 命令；false 时由 selected_command 区分继续自动重试或等待原始串口帧。
 * @note 关键约束：调用前必须关闭中断；原始串口帧最高优先；pending 命令在本函数内消费并发布 current_command；恢复候选只准备参数，不发布 current_command、不增加计数，必须由 CommitRetryDispatchLocked 成功后才可执行。
 */
bool DeviceCommand_PrepareRecoveryExecutionLocked(CommandType retry_command,
                                                  CommandType *selected_command);
/**
 * @brief 返回当前命令绑定的参数值；非命令上下文返回最新全局值。
 *
 * @details 调用场景：测量、标定和电机业务消费七个前置参数时。
 * @note 关键约束：只有 active 命令与 current_command 一致时才读取快照。
 *
 * @param field 待读取的命令参数字段枚举；必须小于 DEVICE_COMMAND_ARG_COUNT。
 * @return field 越界时返回 0；活动命令快照与 current_command 一致时返回冻结参数值，否则返回对应字段的最新全局参数值。
 */
uint32_t DeviceCommandArguments_Get(DeviceCommandArgumentField field);
/**
 * @brief 消费一次性参数后仅在该字段未被后续写入时清零全局值。
 *
 * @details 调用场景：油位或水位标定完成后的原有清零位置。
 * @note 关键约束：后续同值写入也由逐字段代次识别，不能被当前命令收尾误清。
 *
 * @param field 待查询或显示的字段枚举值。该枚举指定七个 CPU2 命令前置参数之一，用于计算位掩码并消费对应确认状态。
 */
uint32_t DeviceCommandArguments_ClearIfUnchanged(DeviceCommandArgumentField field,
                                                   SafetyOutputAccessLease mutation);
/**
 * @brief 仅对白名单命令开放“自身打断自身”，其他命令仍保持重复下发无效。
 *
 * @param cmd 命令值。该值是 CPU2 业务命令枚举；函数按该命令判断必需前置参数、发送条件、自中断能力或板间确认关系。
 * @return true 表示命令位于允许重复下发后重新启动自身流程的白名单；false 表示同命令重复请求应被忽略，不能打断当前实例。
 */
static inline bool IsSelfInterruptibleCommand(CommandType cmd)
{
    bool is_allowed;

    switch (cmd) {
    case CMD_CALIBRATE_OIL:
    case CMD_CORRECT_OIL:
    case CMD_CALIBRATE_WATER:
    case CMD_MONITOR_SINGLE:
    case CMD_SI_PROFILE:
        is_allowed = true;
        break;
    default:
        is_allowed = false;
        break;
    }
    return is_allowed;
}
/**
 * @brief 原子判断是否存在能够切换当前流程的新命令。
 *
 * @details 调用场景：阻塞测量、传感器通信和电机等待循环的既有退出检查。
 * @note 关键约束：保持原自中断白名单和重复命令规则，只防止条件清零覆盖并发到达的新命令。
 */
bool HasEffectiveCommandSwitchRequest(void);
/*
 * 函数用途：串行化一次普通参数修改并纳入普通域的关闭/排空。
 * 调用场景：主机镜像事务和直接内部写者在读取或修改受管参数前取得同一资源。
 * 关键约束：只有GRANTED可继续；不执行I/O，不开放安全权限，不支持隐式嵌套。
 */
SafetyOutputAccessLease DeviceParams_BeginMutation(void);
SafetyOutputAccessLease DeviceParams_BeginHostMutation(void);

/*
 * 函数用途：确认同一参数事务归还，保留调用者原中断屏蔽状态。
 * 调用场景：已取得参数lease的成功、拒绝和失败出口。
 * 关键约束：只接受参数资源票据；归还失败不得宣称事务成功或已回滚。
 */
SafetyOutputAccessResult DeviceParams_EndMutation(SafetyOutputAccessLease lease);

/*
 * 函数用途：登记跨运动/等待的普通参数操作，不长期占用主机短写入资源。
 * 调用场景：参数临时修改、移动和提交需要在同一排空范围内的维护操作。
 * 关键约束：不授予安全权限；所有已登记出口均归还，普通关闭后不新发根票。
 */
SafetyOutputAccessLease DeviceParams_BeginOperation(void);
SafetyOutputAccessResult DeviceParams_EndOperation(SafetyOutputAccessLease operation);

/*
 * 函数用途：在同一仍在途的操作内取得短参数写入票。
 * 调用场景：跨运动操作的有限写入、持久化和恢复阶段。
 * 关键约束：原票必须有效，关闭后只完成旧操作；子票用EndMutation归还，不得隐式借用其它资源。
 */
SafetyOutputAccessLease DeviceParams_BeginMutationInOperation(SafetyOutputAccessLease operation);

/*
 * 函数用途：核验调用者显式保留的参数票据，不新建或归还访问。
 * 调用场景：复合维护在下一次直接改写前确认原事务仍有效。
 * 关键约束：主动关闭允许旧事务完成，旧票、错资源及故障关闭返回false。
 */
bool DeviceParams_IsMutationActive(SafetyOutputAccessLease mutation);

/**
 * @brief 保存系统参数中的 save_device_params 逻辑。
 */
uint32_t save_device_params(void); /* 先取得普通事务再尝试保存；返回值不代替持久化健康。 */

/* 最终排空只报告本轮持久化，不授予参数范围、输出、时限或生产准入资格。 */
typedef enum {
    DEVICE_PARAM_DRAIN_PERSISTED = 0,
    DEVICE_PARAM_DRAIN_WAITING,
    DEVICE_PARAM_DRAIN_REJECTED,
    DEVICE_PARAM_DRAIN_INCOMPLETE,
    DEVICE_PARAM_DRAIN_CHANGED
} DeviceParamDrainResult;

/*
 * 函数用途：关闭活动且旧写者结束后保留原SAVE票，再由协调器关闭输出并等待其它资源。
 * 关键约束：本入口不改变门状态；未确认持久化交接意图时不得调用协调器关闭接口。
 */
SafetyOutputAccessLease DeviceParams_BeginFinalDrain(void);

/*
 * 函数用途：凭同一原SAVE票执行一次有限保存/回读，只有双槽同代一致才返回PERSISTED。
 * 关键约束：仅线程且中断开放；调用方全程持有原票，不重入、不重发代次、不清失败请求。
 * 不回滚已经发生的I/O；返回后仍须捕获Safety自有参数源并执行全部进入资格检查。
 */
DeviceParamDrainResult DeviceParams_ProcessFinalDrain(SafetyOutputAccessLease persistence);
SafetyOutputAccessResult DeviceParams_EndFinalDrain(SafetyOutputAccessLease persistence);

/*
 * 函数用途：在调用者尚未归还的参数事务内尝试保存，不再次取得同一资源。
 * 调用场景：恢复默认及身份提交已经持有参数lease时显式传递原票据。
 * 关键约束：只接受仍在途的参数票据；返回NO_ERROR只表示已尝试，FRAM成功资格沿用原状态。
 */
uint32_t DeviceParams_SaveInMutation(SafetyOutputAccessLease mutation);

/*
 * 函数用途：在同一已登记事务内投递保存请求，不访问FRAM。
 * 调用场景：FC10提交修改后仍持有原票据，先登记请求再归还事务。
 * 关键约束：仅核验活跃参数票据，不延长所有权；NO_ERROR不表示已经持久化。
 */
uint32_t DeviceParams_RequestSaveInMutation(SafetyOutputAccessLease mutation);

typedef struct {
    uint32_t requested_generation;
    uint32_t completed_generation;
    bool pending;
    bool verified;
    bool failed;
} DeviceParameterSaveSnapshot;

/* 同一临界区读取保存代次和双槽写后校验结果。 */
void DeviceParams_GetSaveSnapshot(DeviceParameterSaveSnapshot *out);
/**
 * @brief 保存系统参数中的 request_device_params_save 逻辑。
 */
uint32_t request_device_params_save(void); /* 独立取得事务后投递；关闭/忙/归还失败返回条件错误。 */
/* 读取同一组罐高与探底标定差值，返回尺带坐标中的罐高，单位 0.1 mm。 */
int64_t DeviceParams_GetCableCoordinateHeight01mm(void);
/* 用尺带坐标计算探头位置，按有符号接口范围饱和。 */
int32_t DeviceParams_PositionFromCableLength01mm(int32_t cable_length_01mm);
/* 在已有票据内校验并发布主罐高或水罐高，越界返回 PARAM_RANGE_ERROR。 */
uint32_t DeviceParams_ApplyCalibratedTankHeightInMutation(SafetyOutputAccessLease mutation,
                                                        bool water_tank,
                                                        uint32_t height_01mm);
/* 抬升后校验并发布实测罐高、标定罐高、液位罐高和下次校尺基准。 */
uint32_t DeviceParams_ApplyBottomCalibrationInMutation(SafetyOutputAccessLease mutation,
                                                      uint32_t measured_height_01mm,
                                                      uint32_t calibrated_height_01mm);
/**
 * @brief 对候选 AO 配置执行源切换、非法旧量程回退和严格范围校验。
 *
 * @details 调用场景：CPU2 接收 FC10 写参后、提交全局参数前调用。
 * @note 关键约束：AO 字段写入始终严格校验；未触及 AO 且动态上限未变化时允许无关写入。
 */
int_fast32_t prepare_ao_params_for_write(const DeviceParameters *current,
                                DeviceParameters *candidate,
                                uint16_t start_addr,
                                uint16_t reg_count);
/**
 * @brief 处理系统参数中的 process_device_params_deferred_tasks 逻辑。
 */
void process_device_params_deferred_tasks(void); /* Run deferred save tasks in the main loop */
/**
 * @brief 在启动或维护空闲上下文校验 FRAM A/B 参数槽，选择有效副本并修复冗余槽。
 * @details 主机访问开放后仅允许待机或已停机的调试维护上下文调用；普通命令、运动和未来安全运行态均不得直接复用。成功装载后按需确认或修复双槽，但不发布普通参数更新通知。
 * @return SUCCESS 表示普通 RAM 运行参数已整体装载；FAILED 表示提交前确定的参数槽错误；BUSY 表示上下文不空闲、已有保存/重载/恢复出厂或 FRAM 紧急事务，应稍后重试。提交后的确认或修复失败不改返 BUSY，Safety 参数源资格保持关闭。
 */
DeviceParamLoadResult load_device_params(void);

/*
 * 函数用途：在同一有效参数事务内执行原三态装载及reload仲裁。
 * 调用场景：复合维护已经持有参数票据，不得隐式再次登记同一资源。
 * 关键约束：不归还外层票据；拒绝返回BUSY，私有装载仲裁和存储资格保持原规则。
 */
DeviceParamLoadResult DeviceParams_LoadInMutation(SafetyOutputAccessLease mutation); /* 加载设备参数 */
/**
 * @brief 查询参数重载是否正在替换和归一化运行参数。
 * @note 该只读标志供异步普通服务跳过本轮参数访问，不等待、不访问 FRAM。
 */
bool DeviceParams_IsReloadInProgress(void);
/**
 * @brief 查询主机保持寄存器访问是否尚未开放或正被参数重载占用。
 * @note 恢复出厂的既有分字段仲裁保持独立，不由本接口扩大语义。
 */
bool DeviceParams_IsHostParameterAccessBlocked(void);
/**
 * @brief 在主机通信正式初始化完成后单向开放保持寄存器参数访问。
 * @note 仅由 HostCommuInit 调用；冷启动零值保持失败关闭。
 */
void DeviceParams_EnableHostParameterAccess(void);
/**
 * @brief 初始化系统参数；累计三次确定失败才恢复出厂，连续100次 BUSY 按100ms节拍重试并在名义约十秒后保持通信门禁关闭、进入硬故障停机。
 */
void init_device_params(void); /* 初始化设备参数 */
/**
 * @brief 按既有保存策略恢复默认值，拒绝关闭域或未确认归还的事务。
 * @return NO_ERROR表示本次事务完成；SYSTEM_CALL_CONDITION_ERROR表示拒绝或归还失败。
 * @note 返回成功不新增FRAM写入成功保证，保存资格仍由原保存状态独立报告。
 */
uint32_t RestoreFactoryParamsConfig(void); /* 恢复出厂默认参数配置 */
/**
 * @brief 查询恢复出厂是否正在整体覆盖运行参数。
 *
 * @details 调用场景：CPU2 Modbus写入口保护命令前置参数不被恢复过程覆盖。
 * @note 关键约束：只读易失运行标志，不改变恢复出厂或命令业务逻辑。
 */
bool DeviceParams_IsFactoryRestoreInProgress(void);
/**
 * @brief 按业务分组完整打印当前设备参数快照。
 */
void print_device_params(void); /* 打印设备参数 */
/**
 * @brief 打印两份设备参数之间的差异。
 * @note 只负责格式化输出，不修改参数、不保存 FRAM；调用方负责提供稳定的旧值和新值快照。
 */
void DeviceParams_PrintDiff(const DeviceParameters *old_params, const DeviceParameters *new_params);
/**
 * @brief 记录 Modbus 写参前的设备参数快照。
 * @note 该函数只复制内存，不打印、不写 FRAM，可在通信写参路径调用；差异在主循环延后保存时统一打印。
 */
void DeviceParams_CaptureWriteSnapshot(const DeviceParameters *params);
/**
 * @brief 将上电默认指令枚举映射为实际测量命令枚举。
 * @param def_cmd 待映射的上电默认指令枚举值。
 * @return 返回对应的 CommandType 测量命令；默认指令未定义或未建立映射时返回 CMD_UNKNOWN。
 */
CommandType DefaultCmd_To_MeasureCmd(DefaultCommandType def_cmd);
/**
 * @brief 打印完整测量结果，供串口调试和现场排查使用。
 * @param m 测量结果结构指针。
 */
void PrintMeasurementResult(const MeasurementResult *m); /* 打印完整测量结果 */
#endif
