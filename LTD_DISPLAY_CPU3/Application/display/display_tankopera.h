#ifndef __DISPLAY_TANKOPERA_H
/* __DISPLAY_TANKOPERA_H 是本头文件的包含保护标记；首次展开后置位，防止重复包含造成类型或接口重复定义。 */
#define __DISPLAY_TANKOPERA_H 
#include "main.h"

/* CPU3 参数菜单固定密码 1009；与显示模块入口校验保持一致，仅用于防误操作，不属于安全认证。 */
#define FIXPASSWORD         1009

struct KeyMenu {
	/* 单个菜单页的四键回调和按键权限配置。 */
	void (*back_opera)(); /* 返回键回调；用于退出当前菜单或返回上一级页面。 */
	void (*up_opera)(); /* 上键回调；用于移动选项或增加当前编辑值。 */
	void (*down_opera)(); /* 下键回调；用于移动选项或减小当前编辑值。 */
	void (*sure_opera)(); /* 确认键回调；用于进入子页、提交参数或触发命令。 */
	int keyauthority;           /* 按键权限 */
	void (*execute_opera)();    /* 执行本次操作 */
};
extern struct KeyMenu keymenu[];
/**
  * @brief 向 CPU2 提交取消当前测量的命令。
 * @return true 表示无需取消或取消命令获得合法响应，false 表示通信失败。
 */
bool Display_RequestCancelMeasurement(void);
/**
 * @brief 判断当前页面和设备状态是否允许进入取消测量确认页。
 * @return true 表示当前页面和设备状态允许进入取消测量确认页；false 表示当前页面和设备状态不允许进入取消测量确认页。
 */
bool Display_CanEnterCancelMeasurementConfirm(void);
/**
  * @brief 进入取消测量确认页并保存返回位置。
 * @return true 表示条件满足或处理成功，false 表示条件不满足或处理失败。
 */
bool Display_EnterCancelMeasurementConfirm(void);
/**
 * @brief 判断当前前景页是否为纯电机指令运行监控页。
 * @return true 表示当前前景页是电机运行监控页。
 */
bool DisplayTankOpera_IsMotorRunMonitorActive(void);
/**
 * @brief 判断当前前景页是否为扭力获取等待页。
 * @return true 表示当前前景页是扭力获取等待页。
 */
bool DisplayTankOpera_IsDebugWeightWaitActive(void);
/**
 * @brief 判断当前前景页是否为 AO 运行状态页。
 * @return true 表示 AO 运行状态页需要跟随输入寄存器周期刷新。
 */
bool DisplayTankOpera_IsAoRuntimeActive(void);
bool DisplayTankOpera_IsRelayRuntimeActive(void);
/**
 * @brief 判断当前前景页是否为CPU2通讯计数页。
 * @return true表示页面需要随屏幕刷新周期更新RAM计数。
 */
bool DisplayTankOpera_IsCpu2CommHealthActive(void);
/**
 * @brief 判断当前前景菜单页是否允许空闲超时后自动退出。
 * @return true 表示允许自动退出到状态页，false 表示应继续保持当前业务等待页。
 */
bool DisplayTankOpera_CanIdleExit(void);

/* 菜单索引号 */
typedef enum {

    /* ===== 入口/主菜单/测量/维护 ===== */
    KEYNUM_IF_ENTER_MAINMENU = 0,        /* 是否进入主菜单 */
    KEYNUM_MAINMENU,                     /* 主菜单 */
    KEYNUM_IF_EXIT_MAINMENU,             /* 是否退出主菜单 */
    KEYNUM_MEASURE_MAINMENU,             /* 普通测量指令主菜单 */
    KEYNUM_MEASURE_WATER,                /* 测量命令 - 水位测量 */
    KEYNUM_MEASURE_DENSITY_SINGLE,       /* 测量命令 - 密度单点测量 */
    KEYNUM_MEASURE_DENSITY_DISTRIBUTION, /* 测量命令 - 密度分布测量 */
    KEYNUM_MENU_PARACFG_MAIN,            /* 参数配置主菜单（新） */
    KEYNUM_MENU_CMD_MAIN,                /* 维护/调试指令主菜单 */
    KEYNUM_DEBUG_FLOAT_MOTION,           /* 调试指令 - 浮子运动控制 */
    KEYNUM_DEBUG_CALIBRATION,            /* 调试指令 - 标定修正 */
    KEYNUM_DEBUG_WEIGHT,                 /* 调试指令 - 扭力标定 */
    KEYNUM_DEBUG_WIRELESS,               /* 调试指令 - 无线维护 */
    KEYNUM_DEBUG_SYSTEM,                 /* 调试指令 - 系统维护 */
    KEYNUM_IFSENDCMD,                    /* 是否下发指令或参数 */
    KEYNUM_IF_PARAM_PROTECT_CONFIRM,     /* 保护参数二次确认 */
    KEYNUM_INPUTCMDPARA,                 /* 输入参数值(带参指令) */
    KEYNUM_DISPLAY_PARA,                 /* 参数显示(读写类参数) */
    KEYNUM_WORDSELECT,                   /* 隐藏信息选择 */
    KEYNUM_TAPE_THICKNESS_SELECT,        /* 尺带厚度型号选择 */

    /* ===== 界面显示类（如果你还有单独“语言”页） ===== */
    KEYNUM_MENU_LANGUAGE,                /* 显示设置 - 语言 */

    /* ===== 参数配置（新分组页面） ===== */
    KEYNUM_MENU_PARA_MEASURE_CONFIG,     /* 测量参数主菜单 */
    KEYNUM_MENU_PARA_RUN_POLICY,         /* 运行策略参数 */
    KEYNUM_MENU_PARA_DEV_INFO,           /* 设备信息参数 */
    KEYNUM_MENU_PARA_MECH,               /* 机械参数 */
    KEYNUM_MENU_PARA_WEIGHT,             /* 扭力参数（如果你确实有此页） */
    KEYNUM_MENU_PARA_ZERO,               /* 零点参数 */
    KEYNUM_MENU_PARA_LIQUID,             /* 液位参数（如果你确实有此页） */
    KEYNUM_MENU_PARA_WATER,              /* 水位参数（如果你确实有此页） */
    KEYNUM_MENU_PARA_BOTTOM_TANKH,       /* 罐底/罐高参数（如果你确实有此页） */
    KEYNUM_MENU_PARA_CORR,               /* 修正参数（磁通量/温度/密度修正） */
    KEYNUM_MENU_PARA_POLICY,             /* 策略/分布/区间参数 */
    KEYNUM_MENU_PARA_WARTSILA,           /* Wartsila 参数（如果你确实有此页） */
    KEYNUM_MENU_PARA_DO,                 /* 继电器报警输出参数入口 */
    KEYNUM_MENU_PARA_AO,                 /* AO 五分组入口 */
    KEYNUM_MENU_AO_CHANNEL,              /* AO 基本设置 */
    KEYNUM_MENU_AO_RANGE,                /* AO 量程设置 */
    KEYNUM_MENU_AO_FAULT,                /* AO 故障设置 */
    KEYNUM_MENU_AO_RUNTIME,              /* AO 运行状态 */
    KEYNUM_MENU_AO_DIAGNOSTIC,           /* AO 诊断仿真 */
    KEYNUM_AO_SIMULATION_SWITCH,         /* AO 非持久化仿真开关 */
    KEYNUM_MENU_PARA_CAL_SP,             /* 标定/单点参数 */
    KEYNUM_MENU_PARA_PARAM_CHECK,        /* 参数校验信息 */
    KEYNUM_MENU_OUTPUT_CONFIG,           /* 输出配置主菜单 */
    KEYNUM_MENU_RELAY1_MAIN,             /* K1 继电器配置 */
    KEYNUM_MENU_RELAY1_CHANNEL,          /* K1 通道设置 */
    KEYNUM_MENU_RELAY1_ALARM,            /* K1 报警配置 */
    KEYNUM_MENU_RELAY1_STATUS,           /* K1 报警状态 */
    KEYNUM_MENU_RELAY2_MAIN,             /* K2 继电器配置 */
    KEYNUM_MENU_RELAY2_CHANNEL,          /* K2 通道设置 */
    KEYNUM_MENU_RELAY2_ALARM,            /* K2 报警配置 */
    KEYNUM_MENU_RELAY2_STATUS,           /* K2 报警状态 */
    KEYNUM_MENU_RELAY3_MAIN,             /* K3 继电器配置 */
    KEYNUM_MENU_RELAY3_CHANNEL,          /* K3 通道设置 */
    KEYNUM_MENU_RELAY3_ALARM,            /* K3 报警配置 */
    KEYNUM_MENU_RELAY3_STATUS,           /* K3 报警状态 */
    KEYNUM_MENU_RELAY4_MAIN,             /* K4 继电器配置 */
    KEYNUM_MENU_RELAY4_CHANNEL,          /* K4 通道设置 */
    KEYNUM_MENU_RELAY4_ALARM,            /* K4 报警配置 */
    KEYNUM_MENU_RELAY4_STATUS,           /* K4 报警状态 */
    KEYNUM_MENU_COMM_CONFIG,             /* 通信设置主菜单 */
    KEYNUM_MENU_DISPLAY_CONFIG,          /* 显示设置主菜单 */
    KEYNUM_MENU_DISPLAY_BASE,            /* 显示基础参数 */
    KEYNUM_MENU_DISPLAY_DATA,            /* 数据源与手输值主菜单 */
    KEYNUM_MENU_DISPLAY_DATA_OIL,        /* 液位数据源与手输值 */
    KEYNUM_MENU_DISPLAY_DATA_WATER,      /* 水位数据源与手输值 */
    KEYNUM_MENU_DISPLAY_DATA_DENSITY,    /* 密度数据源与手输值 */
    KEYNUM_MENU_DISPLAY_DATA_TEMP,       /* 温度数据源与手输值 */
    KEYNUM_MENU_MAINT_CONFIG,            /* 维护设置主菜单 */
    KEYNUM_MENU_RTC_DATETIME,            /* RTC 日期时间设置 */
    KEYNUM_MENU_CPU2_COMM_HEALTH,         /* CPU2 通讯健康计数 */

    /* ===== CPU3（拆分页面） ===== */
    KEYNUM_MENU_CPU3_BASE,               /* CPU3 - 基本参数 */
    KEYNUM_MENU_CPU3_SOURCE,             /* CPU3 - 数据源 */
    KEYNUM_MENU_CPU3_INPUT,              /* CPU3 - 手输值 */
    KEYNUM_MENU_CPU3_SCREEN,             /* CPU3 - 屏幕参数 */
    KEYNUM_MENU_CPU3_COM1,               /* CPU3 - COM1 */
    KEYNUM_MENU_CPU3_COM2,               /* CPU3 - COM2 */
    KEYNUM_MENU_CPU3_COM3,               /* CPU3 - COM3 */
    KEYNUM_IF_CANCEL_MEASUREMENT,        /* 是否取消当前测量 */
    KEYNUM_MOTOR_RUN_MONITOR,            /* 电机运行监控页 */
    KEYNUM_DEBUG_WEIGHT_WAIT,            /* 扭力获取等待页 */
    KEYNUM_ERROR_REASON,                 /* 故障原因查看页 */
    KEYNUM_MENU_SI_CONFIG,           /* SI 参数主菜单 */
    KEYNUM_MENU_SI_PROFILE,              /* SI Profile 参数 */
    KEYNUM_MENU_SI_AUTO_PROFILE,         /* SI 自动 Profile 参数 */
    KEYNUM_MENU_SI_ALARM,                /* SI 报警限值参数 */

    KEYNUM_MEASURE_INTERFACE_CLOSED,     /* 界位测量未准入说明；只读，不发启动命令 */
    KEYNUM_RELAY_SETUP,
    KEYNUM_AO_SETUP,
    KEYNUM_END
} keymenuNumber;


typedef enum {
    MENU_GRP_DEV_INFO = 0,      /* 传感器类型/编号/版本/软件版本/协议版本 */
    MENU_GRP_RUN_POLICY,        /* 上电默认/故障策略/自动恢复 */
    MENU_GRP_MECH,              /* 编码轮周长/首圈周长/尺带厚度/电机速度等 */
    MENU_GRP_WEIGHT,            /* 空载/满载/上下限/比例 */
    MENU_GRP_ZERO,              /* 零点阈值/忽略区/最大偏差/找零下行距离 */
    MENU_GRP_LIQUID,            /* 罐高/液位距差/盲区/阈值/滞后/测量方式 */
    MENU_GRP_WATER,             /* 水罐高/盲区/电容阈值/滞回/滞后时间/水位最大下行距离 */
    MENU_GRP_BOTTOM_TANKH,      /* 罐底模式/角度阈值/扭力阈值/更新罐高标志/实高偏差/初始/当前 */
    MENU_GRP_CORR,              /* 密度修正/温度修正 */
    MENU_GRP_POLICY,            /* 是否测罐底/是否测水/是否测单点/顺序/模式/点数/间距/悬停/上下限 */
    MENU_GRP_WARTSILA,          /* Wartsila 上下限/步进/最高点液面距 */
    MENU_GRP_SI_PROFILE,        /* SI Profile 首点/步距/停留/探底频次 */
    MENU_GRP_CPU3_SI_AUTO,      /* SI 自动 Profile 调度 */
    MENU_GRP_CPU3_SI_ALARM,     /* SI 报警限值 */
    MENU_GRP_DO_ALARM,          /* 继电器报警输出 */
    MENU_GRP_AO_CHANNEL,        /* AO 基本设置：工作模式/电流模式/输出源 */
    MENU_GRP_AO_RANGE,          /* AO 电流修正/固定电流/量程/阻尼 */
    MENU_GRP_AO_FAULT,          /* AO 故障动作/故障电流/初始电流 */
    MENU_GRP_AO_RUNTIME,        /* AO 输出状态/输入值/输入百分比/输出电流，只读运行态 */
    MENU_GRP_AO_DIAGNOSTIC,     /* AO 输出仿真/仿真电流 */
    MENU_GRP_AO_RESERVED,       /* AO 错误等级与 DAC 回读隐藏预留 */
    MENU_GRP_CAL_SP,            /* 标定液位(油/水)/单点位置/监测位置/分布液位/电机运行距离 */
    MENU_GRP_PARAM_CHECK,       /* ParamVer/StructSize/Magic/CRC */
    MENU_GRP_CPU3_BASE,         /* LedVer/语言 */
    MENU_GRP_CPU3_SOURCE,       /* SrcOil/SrcWater/SrcD/SrcT */
    /* CPU3 本机显示、输入和串口设置菜单组；枚举顺序参与菜单元数据索引。 */
    MENU_GRP_CPU3_INPUT,        /* InOil/InWater/InD/InDSw/InT */
    MENU_GRP_CPU3_SCREEN,       /* Decimal/密码/息屏 */
    MENU_GRP_CPU3_COM1, /* CPU3 COM1 串口通信参数菜单组。 */
    MENU_GRP_CPU3_COM2, /* CPU3 COM2 串口通信参数菜单组。 */
    MENU_GRP_CPU3_COM3, /* CPU3 COM3 串口通信参数菜单组。 */
} MenuGroup;

/**
 * @brief CPU3 显示通信单元 操作码（OperatingNumber）
 *
 * 设计目的：
 *  1) 操作码用于 UI 菜单项、参数表 param_meta[]、以及与 CPU2/CPU3 通讯时的“功能选择”索引。
 *  2) 本枚举分为：指令类（无参/带参）、参数配置类（CPU2 参数 / CPU3 本机参数）、密码类。
 *
 * 约束与约定：
 *  - CPU2 参数区（COM_NUM_PARA_DEBUG_START ~ COM_NUM_PARA_DEBUG_END）顺序需与 CPU2 的
 *    HOLDREGISTER_DEVICEPARAM_*（新 HOLD 表）保持一致，否则会出现“写错寄存器地址/显示错位”。
 *  - 本枚举未显式赋值，默认从 0 递增；若需要兼容历史版本，可在关键项上显式赋值固定编号。
 */

typedef enum
{
    /* =======================================================================
     * 0) 空操作
     * ======================================================================= */
    COM_NUM_NOOPERA = 0,             /* 无指令（且无特殊跳转） */

    /* =======================================================================
     * 1) 不带参指令（线圈/命令类）- 开始
     * ======================================================================= */
    COM_NUM_NOPARACMD_START,         /* 不带参指令类 - 开始 */

    /* ----------------------- 1.1 普通模式：无参测量指令 ----------------------- */
    COM_NUM_NOPARACMD_NORMAL_START,  /* 普通无参测量指令 - 开始 */

    COM_NUM_BACK_ZERO,               /* 回零点（CMD_BACK_ZERO） */
    COM_NUM_FIND_OIL,                /* 寻找液位（CMD_FIND_OIL） */
    COM_NUM_FIND_WATER,              /* 寻找水位（CMD_FIND_WATER） */
    COM_NUM_FIND_BOTTOM,             /* 寻找罐底（CMD_FIND_BOTTOM） */
    COM_NUM_SYNTHETIC,               /* 综合测量（CMD_SYNTHETIC） */
    COM_NUM_FOLLOW_WATER,            /* 水位跟随（CMD_FOLLOW_WATER） */
    COM_NUM_SPREADPOINTS,         	 /* 分布测量（CMD_MEASURE_DISTRIBUTED / 你现有映射） */
    COM_NUM_SPREADPOINTS_GB,         /* 国标分布测量 */
    COM_NUM_METER_DENSITY,           /* 密度每米测量（CMD_MEASURE_DENSITY_METER） */
    COM_NUM_INTERVAL_DENSITY,        /* 区间密度测量（CMD_MEASURE_DENSITY_RANGE） */
    COM_NUM_WARTSILA_DENSITY,        /* Wartsila 密度区间测量（CMD_WARTSILA_DENSITY_RANGE） */
    COM_NUM_SI_PROFILE,              /* SI Profile（CMD_SI_PROFILE） */
	COM_NUM_READ_PART_PARAMS,        /* 读取部件参数（CMD_READ_PART_PARAMS / READ_COMPONENT_PARAMS） */

    COM_NUM_NOPARACMD_NORMAL_STOP,   /* 普通无参测量指令 - 结束 */

    /* ----------------------- 1.2 调试模式：无参指令 ----------------------- */
    COM_NUM_DEBUGCMD_START,          /* 调试模式无参指令 - 开始 */

    COM_NUM_FIND_ZERO,               /* 标定零点（通常对应 CMD_CALIBRATE_ZERO 或旧流程） */
    COM_NUM_RESERVED_CMD7,            /* 保留：原115菜单已删除 */
    COM_NUM_SET_EMPTY_WEIGHT,        /* 设置空载扭力 */
    COM_NUM_SET_FULL_WEIGHT,         /* 设置满载扭力 */
    COM_NUM_RESTOR_EFACTORYSETTING,  /* 恢复出厂设置 */
    COM_NUM_MAINTENANCE_MODE,        /* 维护模式 */
    COM_NUM_PAIR_NEAREST_WIRELESS_SLIPRING = 1000, /* 匹配最近无线滑环；显式编号，不改变既有连续操作码 */
    COM_NUM_AO_SIMULATION_ENABLE = 1001,    /* AO 非持久化仿真开关，仅用于 CPU3 菜单 */
    COM_NUM_AO_RUNTIME_PROCESS_VALUE = 1002,/* AO 输入值，只读运行态 */
    COM_NUM_AO_RUNTIME_PERCENT = 1003,      /* AO 输入百分比，只读运行态 */
    COM_NUM_AO_RUNTIME_OUTPUT_CURRENT = 1004, /* AO 最近成功下发电流，只读运行态 */
    COM_NUM_MAINTENANCE_EXIT = 1005,        /* 退出维护模式；CPU3 屏幕操作码，不等同于 CPU2 命令号 */
    COM_NUM_CLEAR_ALL_RELAY_LATCHED_ALARMS = 1006, /* 清全部继电器锁存；CPU3 屏幕操作码 */

    COM_NUM_DEBUGCMD_STOP = COM_NUM_MAINTENANCE_MODE + 1, /* 调试模式无参指令 - 结束 */

    COM_NUM_NOPARACMD_END,           /* 不带参指令类 - 结束 */

    /* =======================================================================
     * 2) 工作模式：带一个参数的指令（例如需要“位置/高度/距离”等）
     * ======================================================================= */
    COM_NUM_ONEPARACMD_START,        /* 工作模式带参指令 - 开始 */

    COM_NUM_SINGLE_POINT,            /* 单点测量（CMD_MEASURE_SINGLE，参数：单点测量位置） */
    COM_NUM_SP_TEST,                 /* 单点监测（CMD_MONITOR_SINGLE，参数：单点监测位置） */
    COM_NUM_RUN_TO_POSITION,         /* 电机运行到指定位置（CMD_RUN_TO_POSITION） */

    COM_NUM_ONEPARACMD_END,          /* 工作模式带参指令 - 结束 */

    /* =======================================================================
     * 3) 调试模式：带一个参数的指令
     * ======================================================================= */
    COM_NUM_ONEPARA_DEBUGCMD_START,  /* 调试模式带参指令 - 开始 */

    COM_NUM_CAL_OIL,                 /* 液位标定（CMD_CALIBRATE_OIL，参数：标定值或位置） */
    COM_NUM_CORRECTION_OIL,          /* 修正液位（CMD_CORRECT_OIL，参数：修正值） */
    COM_NUM_CALIBRATE_WATER,         /* 水位标定（CMD_CALIBRATE_WATER） */
    COM_NUM_CALIBRATE_TANKHEIGHT,    /* 罐高标定（CMD_CALIBRATE_TANKHEIGHT） */
    COM_NUM_RUNUP,                   /* 向上运行（CMD_MOVE_UP，参数：距离） */
    COM_NUM_RUNDOWN,                 /* 向下运行（CMD_MOVE_DOWN，参数：距离） */
    COM_NUM_FORCE_RUNUP,             /* 电机强制上行（CMD_FORCE_MOVE_UP） */
    COM_NUM_FORCE_RUNDOWN,           /* 电机强制下行（CMD_FORCE_MOVE_DOWN） */
    COM_NUM_NOPARA_DEBUGCMD_END,     /* 调试模式带参指令 - 结束 */

    /* =======================================================================
     * 4) 参数配置类 - 开始
     * ======================================================================= */
    COM_NUM_PARACONFIG_START,        /* 参数配置类 - 开始 */

    /* =======================================================================
     * 4.1 CPU2 基础参数（CPU2 存储参数，顺序必须与新 HOLDREGISTER_DEVICEPARAM_* 一致）
     * ======================================================================= */
    COM_NUM_PARA_DEBUG_START,        /* CPU2 基础参数 - 开始 */

    COM_NUM_DEVICEPARAM_COMMAND,     /* 指令寄存器（HOLDREGISTER_DEVICEPARAM_COMMAND） */

    /* ---------------- 基础参数 ---------------- */
    COM_NUM_DEVICEPARAM_SENSORTYPE,                     /* 传感器类型 */
    COM_NUM_DEVICEPARAM_SENSORID,                       /* 传感器编号 */
    COM_NUM_DEVICEPARAM_SENSOR_SOFTWARE_VERSION,        /* 传感器软件版本 */
    COM_NUM_DEVICEPARAM_SOFTWAREVERSION,                /* 主程序软件版本 */
    COM_NUM_DEVICEPARAM_POWER_ON_DEFAULT_COMMAND,       /* 上电默认指令 */
    COM_NUM_DEVICEPARAM_ERROR_AUTO_BACK_ZERO,           /* 故障自动回零开关/策略 */
    COM_NUM_DEVICEPARAM_ERROR_STOP_MEASUREMENT,         /* 故障停止测量开关/策略 */

    COM_NUM_DEVICEPARAM_PROTOCOL_VERSION,               /* CPU2/CPU3协议版本，旧程序该位置默认为0 */
    COM_NUM_DEVICEPARAM_RESERVED2,                      /* 故障自动恢复重跑上限 */
    COM_NUM_DEVICEPARAM_WATER_LEVEL_HYSTERESIS_TIME,    /* 水位滞后时间预留参数 */
    COM_NUM_DEVICEPARAM_POSITION_SOURCE_AUTO_SWITCH,    /* 位置源自动切换 */

    /* ---------------- 电机与编码器参数 ---------------- */
    COM_NUM_DEVICEPARAM_MOTOR_CURRENT,                  /* 电机运行电流 */
    COM_NUM_DEVICEPARAM_ENCODER_WHEEL_CIRCUMFERENCE_MM, /* 编码轮周长 */
    COM_NUM_DEVICEPARAM_MAX_MOTOR_SPEED,                /* 最大电机速度 */
    COM_NUM_DEVICEPARAM_FIRST_LOOP_CIRCUMFERENCE_MM,    /* 尺带首圈周长 */
    COM_NUM_DEVICEPARAM_TAPE_THICKNESS_MM,              /* 尺带厚度 */

    COM_NUM_DEVICEPARAM_POSITION_COUNT_MODE,           /* 当前记步模式 */
    COM_NUM_DEVICEPARAM_MOTOR_COUNT_FIRST_LOOP_CIRC,    /* 电机记步局部首圈周长 */

    /* ---------------- 扭力参数 ---------------- */
    COM_NUM_DEVICEPARAM_EMPTY_WEIGHT,                   /* 空载扭力 */
    COM_NUM_DEVICEPARAM_EMPTY_WEIGHT_UPPER_LIMIT,       /* 空载扭力上限 */
    COM_NUM_DEVICEPARAM_EMPTY_WEIGHT_LOWER_LIMIT,       /* 空载扭力下限 */
    COM_NUM_DEVICEPARAM_FULL_WEIGHT,                    /* 满载扭力 */
    COM_NUM_DEVICEPARAM_FULL_WEIGHT_UPPER_LIMIT,        /* 满载扭力上限 */
    COM_NUM_DEVICEPARAM_FULL_WEIGHT_LOWER_LIMIT,        /* 满载扭力下限 */
    COM_NUM_DEVICEPARAM_WEIGHT_UPPER_LIMIT_RATIO,       /* 扭力上限比例 */
    COM_NUM_DEVICEPARAM_WEIGHT_LOWER_LIMIT_RATIO,       /* 扭力下限比例 */

    COM_NUM_DEVICEPARAM_RESERVED8,                      /* 保留 8 */
    COM_NUM_DEVICEPARAM_RESERVED9,                      /* 保留 9 */

    /* ---------------- 零点测量参数 ---------------- */
    COM_NUM_DEVICEPARAM_ZERO_WEIGHT_THRESHOLD_RATIO,    /* 零点扭力阈值比例 */
    COM_NUM_DEVICEPARAM_WEIGHT_IGNORE_ZONE,             /* 扭力忽略区间（抗抖/滤波区） */
    COM_NUM_DEVICEPARAM_MAX_ZERO_DEVIATION_DISTANCE,    /* 零点最大偏差距离 */
    COM_NUM_DEVICEPARAM_FINDZERO_DOWN_DISTANCE,         /* 找零点下行距离 */

    COM_NUM_DEVICEPARAM_LEVEL_REFERENCE_REFRESH_ENABLE, /* 液位定时矫正开关，复用原保留10。 */
    COM_NUM_DEVICEPARAM_LEVEL_REFERENCE_REFRESH_INTERVAL_MIN, /* 刷新周期分钟数，复用原保留11。 */

    /* ---------------- 液位测量参数 ---------------- */
    COM_NUM_DEVICEPARAM_TANKHEIGHT,                     /* 罐高 */
    COM_NUM_DEVICEPARAM_LIQUID_SENSOR_DISTANCE_DIFF,    /* 液位传感器距离差/安装偏差 */
    COM_NUM_DEVICEPARAM_BLINDZONE,                      /* 液位盲区 */
    COM_NUM_DEVICEPARAM_OILLEVELTHRESHOLD,              /* 液位阈值 */
    COM_NUM_DEVICEPARAM_OILLEVEL_HYSTERESIS_THRESHOLD,  /* 液位滞回阈值 */
    COM_NUM_DEVICEPARAM_LIQUIDLEVELMEASUREMENTMETHOD,   /* 液位测量方式 */
    COM_NUM_DEVICEPARAM_OILLEVEL_FREQUENCY,             /* 液位跟随频率值 */
    COM_NUM_DEVICEPARAM_OILLEVEL_DENSITY,               /* 液位跟随密度值 */

    COM_NUM_DEVICEPARAM_OILLEVEL_HYSTERESIS_TIME,      /* 液位滞后时间 */

    /* ---------------- 水位测量参数 ---------------- */
    COM_NUM_DEVICEPARAM_WATER_TANK_HEIGHT,              /* 水罐高/水参考高度 */
    COM_NUM_DEVICEPARAM_WATER_LEVEL_MODE, /* 水位传感器距离差/安装偏差 */
    COM_NUM_DEVICEPARAM_WATER_BLINDZONE,                /* 水位盲区 */
    COM_NUM_DEVICEPARAM_WATER_CAP_THRESHOLD,            /* 水位电容阈值 */
    COM_NUM_DEVICEPARAM_WATER_FIND_CAP_THRESHOLD,           /* 水位寻找电容阈值 */
    COM_NUM_DEVICEPARAM_MAXDOWNDISTANCE,                /* 水位最大下行距离 */
    COM_NUM_DEVICEPARAM_ZERO_CAP,                     /* 保留 14 */
    COM_NUM_DEVICEPARAM_WATER_STABLE_THRESHOLD,                     /* 保留 15 */
    COM_NUM_DEVICEPARAM_WATER_LEVEL_CORRECTION,        /* 水位修正值 */

    /* ---------------- 罐底/罐高测量参数 ---------------- */
    COM_NUM_DEVICEPARAM_BOTTOM_DETECT_MODE,             /* 罐底检测模式 */
    COM_NUM_DEVICEPARAM_BOTTOM_ANGLE_THRESHOLD,         /* 探底角度阈值 */
    COM_NUM_DEVICEPARAM_BOTTOM_WEIGHT_THRESHOLD,        /* 探底扭力阈值，按触底减重量解释 */
    COM_NUM_DEVICEPARAM_REFRESH_TANKHEIGHT_FLAG,        /* 刷新罐高标志 */
    COM_NUM_DEVICEPARAM_MAX_TANKHEIGHT_DEVIATION,       /* 罐高最大偏差 */
    COM_NUM_DEVICEPARAM_INITIAL_TANKHEIGHT,             /* 实测罐高 */
    COM_NUM_DEVICEPARAM_CURRENT_TANKHEIGHT,             /* 标定罐高 */

    COM_NUM_DEVICEPARAM_BOTTOM_ENCODER_CORRECTION_ENABLE, /* 罐底后编码器修正 */
    COM_NUM_DEVICEPARAM_WATER_LAG_CAP_THRESHOLD, /* 水位滞后电容阈值 */

    /* ---------------- 密度与温度修正 ---------------- */
    COM_NUM_DEVICEPARAM_DENSITYCORRECTION,              /* 密度修正 */
    COM_NUM_DEVICEPARAM_TEMPERATURECORRECTION,          /* 温度修正 */

    COM_NUM_DEVICEPARAM_RESERVED18,                     /* 保留 18 */
    COM_NUM_DEVICEPARAM_RESERVED19,                     /* 保留 19 */

    /* ---------------- 分布/区间测量参数 ---------------- */
    COM_NUM_DEVICEPARAM_REQUIREBOTTOMMEASUREMENT,       /* 是否测罐底 */
    COM_NUM_DEVICEPARAM_REQUIREWATERMEASUREMENT,        /* 是否测水位 */
    COM_NUM_DEVICEPARAM_REQUIRESINGLEPOINTDENSITY,      /* 是否测单点密度 */
    COM_NUM_DEVICEPARAM_SPREADMEASUREMENTORDER,         /* 分布测量顺序 */
    COM_NUM_DEVICEPARAM_SPREADMEASUREMENTMODE,          /* 分布测量模式 */
    COM_NUM_DEVICEPARAM_SPREADMEASUREMENTCOUNT,         /* 分布测量点数 */
    COM_NUM_DEVICEPARAM_SPREADMEASUREMENTDISTANCE,      /* 分布测量间距 */
    COM_NUM_DEVICEPARAM_SPREADTOPLIMIT,                 /* 分布上限（距液面） */
    COM_NUM_DEVICEPARAM_SPREADBOTTOMLIMIT,              /* 分布下限（距罐底） */
    COM_NUM_DEVICEPARAM_SPREAD_POINT_HOVER_TIME,        /* 首点悬停时间 */
    COM_NUM_DEVICEPARAM_INTERVAL_TOPLIMIT,              /* 区间上限 */
    COM_NUM_DEVICEPARAM_INTERVAL_BOTTOMLIMIT,           /* 区间下限 */

    COM_NUM_DEVICEPARAM_RESERVED20,                     /* 保留 20 */
    COM_NUM_DEVICEPARAM_RESERVED21,                     /* 保留 21 */

    /* ---------------- Wartsila 区间密度测量参数 ---------------- */
    COM_NUM_DEVICEPARAM_WARTSILA_UPPER_DENSITY_LIMIT,   /* Wartsila 上限密度 */
    COM_NUM_DEVICEPARAM_WARTSILA_LOWER_DENSITY_LIMIT,   /* Wartsila 下限密度 */
    COM_NUM_DEVICEPARAM_WARTSILA_DENSITY_INTERVAL,      /* Wartsila 密度步进 */
    COM_NUM_DEVICEPARAM_WARTSILA_MAX_HEIGHT_ABOVE_SURFACE, /* 最高测点距液面 */

    COM_NUM_DEVICEPARAM_WARTSILA_BOTTOM_DETECT_INTERVAL, /* 瓦锡兰测量后探底频率：0不探底，N表示每N次测量后探底一次，范围0~100 */
    COM_NUM_DEVICEPARAM_BOTTOM_ENCODER_CORRECTION_TANK_HEIGHT, /* 探底修正罐高 */

    /* ---------------- 协议20 AO配置，顺序对应连续13个共享槽位 ---------------- */
    COM_NUM_DEVICEPARAM_AO_WORK_MODE,                   /* AO工作模式 */
    COM_NUM_DEVICEPARAM_AO_CURRENT_MODE,                /* AO电流模式 */
    COM_NUM_DEVICEPARAM_AO_OUTPUT_SOURCE,               /* AO输出源 */
    COM_NUM_DEVICEPARAM_AO_CURRENT_CORRECTION_MA_X1000, /* AO电流修正，单位0.001mA */
    COM_NUM_DEVICEPARAM_AO_FIXED_CURRENT_MA_X100,       /* AO固定电流 */
    COM_NUM_DEVICEPARAM_AO_RANGE_0_01MM,                /* AO 0%对应值 */
    COM_NUM_DEVICEPARAM_AO_RANGE_100_01MM,              /* AO 100%对应值 */
    COM_NUM_DEVICEPARAM_AO_DAMPING_X10_S,               /* AO阻尼 */
    COM_NUM_DEVICEPARAM_AO_FAULT_MODE,                  /* AO故障动作，保留原槽位 */
    COM_NUM_DEVICEPARAM_AO_FAULT_CURRENT_MA_X100,       /* AO故障电流 */
    COM_NUM_DEVICEPARAM_AO_ERROR_LEVEL,                 /* AO隐藏预留槽位，固定为0 */
    COM_NUM_DEVICEPARAM_AO_POWER_ON_CURRENT_MA_X100,    /* AO初始电流，保留原槽位 */
    COM_NUM_DEVICEPARAM_AO_SIMULATION_CURRENT_MA_X100,  /* AO仿真电流 */

    /* ---------------- 指令参数（用于带参命令） ---------------- */
    COM_NUM_DEVICEPARAM_CALIBRATE_OIL_LEVEL,            /* 液位标定值 */
    COM_NUM_DEVICEPARAM_CALIBRATE_WATER_LEVEL,          /* 水位标定值 */
    COM_NUM_DEVICEPARAM_CALIBRATE_TANK_HEIGHT,          /* 罐高标定值 */
    COM_NUM_DEVICEPARAM_SP_MEAS_POSITION,               /* 单点测量位置 */
    COM_NUM_DEVICEPARAM_SP_MONITOR_POSITION,            /* 单点监测位置 */
    COM_NUM_DEVICEPARAM_DENSITY_DISTRIBUTION_OIL_LEVEL, /* 密度分布测量液位 */
    COM_NUM_DEVICEPARAM_MOTOR_COMMAND_DISTANCE,         /* 电机指令运行距离 */

    COM_NUM_DEVICEPARAM_RESERVED28,                     /* 保留 28 */
    COM_NUM_DEVICEPARAM_RESERVED29,                     /* 保留 29 */
    COM_NUM_DEVICEPARAM_LAST_OIL_CORRECTION_LEVEL,     /* 上次液位修正时液位值 */
    COM_NUM_DEVICEPARAM_TANK_GAS_PHASE_TEMPERATURE,    /* 储罐内气相温度 */
    COM_NUM_DEVICEPARAM_TAPE_EXPANSION_COEFFICIENT,    /* 尺带膨胀系数 */
    COM_NUM_DEVICEPARAM_TAPE_CALIBRATION_TEMPERATURE,  /* 标定尺带时温度 */

    COM_NUM_DEVICEPARAM_SI_PROFILE_FIRST_POINT,     /* SI Profile首点 */
    COM_NUM_DEVICEPARAM_SI_PROFILE_INCREMENT,       /* SI Profile步距 */
    COM_NUM_DEVICEPARAM_SI_PROFILE_DWELL_TIME,      /* SI Profile停留时间 */
    COM_NUM_DEVICEPARAM_SI_PROFILE_BOTTOM_DETECT_INTERVAL, /* SI Profile探底频次 */

    COM_NUM_DEVICEPARAM_RESERVED30 = COM_NUM_DEVICEPARAM_SI_PROFILE_FIRST_POINT,
    COM_NUM_DEVICEPARAM_RESERVED31 = COM_NUM_DEVICEPARAM_SI_PROFILE_INCREMENT,
    COM_NUM_DEVICEPARAM_RESERVED32 = COM_NUM_DEVICEPARAM_SI_PROFILE_DWELL_TIME,
    COM_NUM_DEVICEPARAM_RESERVED33 = COM_NUM_DEVICEPARAM_SI_PROFILE_BOTTOM_DETECT_INTERVAL,

    /* ---------------- 继电器报警输出配置（四路） ---------------- */
    COM_NUM_DEVICEPARAM_RELAY1_OPERATING_MODE,
    COM_NUM_DEVICEPARAM_RELAY1_DIGITAL_SOURCE,
    COM_NUM_DEVICEPARAM_RELAY1_CONTACT_TYPE,
    COM_NUM_DEVICEPARAM_RELAY1_ALARM_MODE,
    COM_NUM_DEVICEPARAM_RELAY1_ERROR_VALUE,
    COM_NUM_DEVICEPARAM_RELAY1_ALARM_SOURCE,
    COM_NUM_DEVICEPARAM_RELAY1_HH_ALARM_VALUE,
    COM_NUM_DEVICEPARAM_RELAY1_H_ALARM_VALUE,
    COM_NUM_DEVICEPARAM_RELAY1_L_ALARM_VALUE,
    COM_NUM_DEVICEPARAM_RELAY1_LL_ALARM_VALUE,
    COM_NUM_DEVICEPARAM_RELAY1_ALARM_HYSTERESIS,
    COM_NUM_DEVICEPARAM_RELAY1_DAMPING_FACTOR,
    COM_NUM_DEVICEPARAM_RELAY1_CLEAR_ALARM,
    COM_NUM_DEVICEPARAM_RELAY2_OPERATING_MODE,
    COM_NUM_DEVICEPARAM_RELAY2_DIGITAL_SOURCE,
    COM_NUM_DEVICEPARAM_RELAY2_CONTACT_TYPE,
    COM_NUM_DEVICEPARAM_RELAY2_ALARM_MODE,
    COM_NUM_DEVICEPARAM_RELAY2_ERROR_VALUE,
    COM_NUM_DEVICEPARAM_RELAY2_ALARM_SOURCE,
    COM_NUM_DEVICEPARAM_RELAY2_HH_ALARM_VALUE,
    COM_NUM_DEVICEPARAM_RELAY2_H_ALARM_VALUE,
    COM_NUM_DEVICEPARAM_RELAY2_L_ALARM_VALUE,
    COM_NUM_DEVICEPARAM_RELAY2_LL_ALARM_VALUE,
    COM_NUM_DEVICEPARAM_RELAY2_ALARM_HYSTERESIS,
    COM_NUM_DEVICEPARAM_RELAY2_DAMPING_FACTOR,
    COM_NUM_DEVICEPARAM_RELAY2_CLEAR_ALARM,
    COM_NUM_DEVICEPARAM_RELAY3_OPERATING_MODE,
    COM_NUM_DEVICEPARAM_RELAY3_DIGITAL_SOURCE,
    COM_NUM_DEVICEPARAM_RELAY3_CONTACT_TYPE,
    COM_NUM_DEVICEPARAM_RELAY3_ALARM_MODE,
    COM_NUM_DEVICEPARAM_RELAY3_ERROR_VALUE,
    COM_NUM_DEVICEPARAM_RELAY3_ALARM_SOURCE,
    COM_NUM_DEVICEPARAM_RELAY3_HH_ALARM_VALUE,
    COM_NUM_DEVICEPARAM_RELAY3_H_ALARM_VALUE,
    COM_NUM_DEVICEPARAM_RELAY3_L_ALARM_VALUE,
    COM_NUM_DEVICEPARAM_RELAY3_LL_ALARM_VALUE,
    COM_NUM_DEVICEPARAM_RELAY3_ALARM_HYSTERESIS,
    COM_NUM_DEVICEPARAM_RELAY3_DAMPING_FACTOR,
    COM_NUM_DEVICEPARAM_RELAY3_CLEAR_ALARM,
    COM_NUM_DEVICEPARAM_RELAY4_OPERATING_MODE,
    COM_NUM_DEVICEPARAM_RELAY4_DIGITAL_SOURCE,
    COM_NUM_DEVICEPARAM_RELAY4_CONTACT_TYPE,
    COM_NUM_DEVICEPARAM_RELAY4_ALARM_MODE,
    COM_NUM_DEVICEPARAM_RELAY4_ERROR_VALUE,
    COM_NUM_DEVICEPARAM_RELAY4_ALARM_SOURCE,
    COM_NUM_DEVICEPARAM_RELAY4_HH_ALARM_VALUE,
    COM_NUM_DEVICEPARAM_RELAY4_H_ALARM_VALUE,
    COM_NUM_DEVICEPARAM_RELAY4_L_ALARM_VALUE,
    COM_NUM_DEVICEPARAM_RELAY4_LL_ALARM_VALUE,
    COM_NUM_DEVICEPARAM_RELAY4_ALARM_HYSTERESIS,
    COM_NUM_DEVICEPARAM_RELAY4_DAMPING_FACTOR,
    COM_NUM_DEVICEPARAM_RELAY4_CLEAR_ALARM,

    /* ---------------- 元信息与校验 ---------------- */
    COM_NUM_DEVICEPARAM_PARAM_VERSION,                  /* 参数版本号 */
    COM_NUM_DEVICEPARAM_STRUCT_SIZE,                    /* 结构体大小 */
    COM_NUM_DEVICEPARAM_MAGIC,                          /* 魔术字 */
    COM_NUM_DEVICEPARAM_CRC,                            /* CRC 校验 */

    COM_NUM_PARA_DEBUG_END,                             /* CPU2 基础参数 - 结束 */

    /* =======================================================================
     * 4.2 CPU3 本机参数（CPU3 存储参数，通常只影响显示/通讯口配置等）
     * ======================================================================= */
    COM_NUM_PARA_LOCAL_START,         /* CPU3 本机参数 - 开始 */

    COM_NUM_PARA_LOCAL_LEDVERSION,    /* 屏幕程序版本 */
    COM_NUM_PARA_LANG,                /* 语言 */

    /* 数据源配置（显示取值来源） */
    COM_NUM_SOURCE_START,
    COM_NUM_SCREEN_SOURCE_OIL,        /* 液位来源 */
    COM_NUM_SCREEN_SOURCE_WATER,      /* 水位来源 */
    COM_NUM_SCREEN_SOURCE_D,          /* 密度来源 */
    COM_NUM_SCREEN_SOURCE_T,          /* 温度来源 */
    COM_NUM_SCREEN_INPUT_OIL,         /* 手工输入液位 */
    COM_NUM_SCREEN_INPUT_WATER,       /* 手工输入水位 */
    COM_NUM_SCREEN_INPUT_D,           /* 手工输入密度 */
    COM_NUM_SCREEN_INPUT_D_SWITCH,    /* 密度上传开关 */
    COM_NUM_SCREEN_INPUT_T,           /* 手工输入温度 */
    COM_NUM_SOURCE_STOP,

    /* 界面显示类参数 */
    COM_NUM_SCREEN_STR,               /* 字符串/显示控制（保留用） */
    COM_NUM_SCREEN_DECIMAL,           /* 小数位设置 */
    COM_NUM_SCREEN_PASSWARD,          /* 密码 */
    COM_NUM_SCREEN_OFF,               /* 熄屏时间 */
    COM_NUM_SCREEN_STP,               /* 其他显示/步进参数（保留） */

    /* CPU3 通信口参数（本机参数的一部分） */
    COM_NUM_CPU3_COM1_BAUDRATE,
    COM_NUM_CPU3_COM1_DATABITS,
    COM_NUM_CPU3_COM1_PARITY,
    COM_NUM_CPU3_COM1_STOPBITS,
    COM_NUM_CPU3_COM1_PROTOCOL,

    COM_NUM_CPU3_COM2_BAUDRATE,
    COM_NUM_CPU3_COM2_DATABITS,
    COM_NUM_CPU3_COM2_PARITY,
    COM_NUM_CPU3_COM2_STOPBITS,
    COM_NUM_CPU3_COM2_PROTOCOL,

    COM_NUM_CPU3_COM3_BAUDRATE,
    COM_NUM_CPU3_COM3_DATABITS,
    COM_NUM_CPU3_COM3_PARITY,
    COM_NUM_CPU3_COM3_STOPBITS,
    COM_NUM_CPU3_COM3_PROTOCOL,

    COM_NUM_SCREEN_BRIGHTNESS,        /* 屏幕亮度挡位 */

    COM_NUM_CPU3_SI_AUTO_PROFILE_INTERVAL,          /* SI 自动 Profile 周期 */
    COM_NUM_CPU3_SI_AUTO_PROFILE_ENABLE,            /* SI 自动 Profile 使能 */
    COM_NUM_CPU3_SI_AUTO_PROFILE_HOUR,              /* SI 自动 Profile 起始小时 */
    COM_NUM_CPU3_SI_AUTO_PROFILE_MINUTE,            /* SI 自动 Profile 起始分钟 */
    COM_NUM_CPU3_SI_LOW_DENSITY_SETPOINT,           /* SI 低密度限值 */
    COM_NUM_CPU3_SI_HIGH_DENSITY_SETPOINT,          /* SI 高密度限值 */
    COM_NUM_CPU3_SI_LOW_TEMPERATURE_SETPOINT,       /* SI 低温限值 */
    COM_NUM_CPU3_SI_HIGH_TEMPERATURE_SETPOINT,      /* SI 高温限值 */
    COM_NUM_CPU3_SI_LL_LEVEL_SETPOINT,              /* SI LL 液位限值 */
    COM_NUM_CPU3_SI_HH_LEVEL_SETPOINT,              /* SI HH 液位限值 */
    COM_NUM_CPU3_SI_LOW_LEVEL_SETPOINT,             /* SI 低液位限值 */
    COM_NUM_CPU3_SI_HIGH_LEVEL_SETPOINT,            /* SI 高液位限值 */
    COM_NUM_CPU3_SI_TEMP_DEVIATION_SETPOINT,        /* SI Profile 温差限值 */
    COM_NUM_CPU3_SI_DENSITY_DEVIATION_SETPOINT,     /* SI Profile 密差限值 */

    COM_NUM_PARA_LOCAL_STOP,          /* CPU3 本机参数 - 结束 */

    COM_NUM_PARACONFIG_END,           /* 参数配置类 - 结束 */

    /* =======================================================================
     * 5) 密码类
     * ======================================================================= */
    COM_NUM_PASSWORD_START,           /* 密码类 - 开始 */
    COM_NUM_PASSWORD_ENTER_PARA,      /* 进入参数配置的密码 */
    COM_NUM_PASSWORD_ENTER_CMD,       /* 进入调试指令的密码 */
    COM_NUM_PASSWORD_END,             /* 密码类 - 结束 */

    /* =======================================================================
     * 6) 结束
     * ======================================================================= */
    COM_NUM_END                        /* 操作码结束标志 */
} OperatingNumber;

/* 历史参数操作号 RESERVED3 的兼容别名；当前明确映射到水位回差时间，旧调用继续使用同一操作号。 */
#define COM_NUM_DEVICEPARAM_RESERVED3 COM_NUM_DEVICEPARAM_WATER_LEVEL_HYSTERESIS_TIME

struct ParaContent {
	/* 当前参数编辑值的显示精度、单位和存储位宽描述。 */
	int val; /* 当前参数的协议原始值；显示时再按小数位和单位元数据进行格式化。 */
	int points; /* 参数显示小数位数，不改变底层协议原始值。 */
	uint8_t *unit; /* 只读单位字符串；无单位时为 NULL。 */
	uint8_t bits; /* 参数有效位宽，用于数值掩码、符号扩展和编辑范围限制。 */
};
struct MenuData {
	/* 菜单项名称、操作码、确认回调和读写属性。 */
	uint8_t *operaName; /* 菜单项主显示名称。 */
	int operaNum; /* 菜单项操作码，用于定位参数元数据或命令处理入口。 */
	void (*sureopera)(); /* 确认键处理回调；无确认动作时可以为空。 */
	int rorw; /* 菜单项读写属性，取值遵循 CommandOpera。 */
	uint8_t *operaName2; /* 菜单项第二行或补充显示名称。 */
};
/* 指令中读写操作 */
typedef enum {
	/* 菜单项的读写属性；区分只展示、读取参数和写入参数三种操作。 */
	COMMANE_NORW = 0, /* 该菜单项只显示或执行本地动作，不读写 CPU2 参数。 */ COMMAND_READ = 1, /* 从 CPU2 读取参数并刷新当前菜单值。 */ COMMAND_WRITE = 2, /* 将当前菜单值写入 CPU2 参数。 */
} CommandOpera;

extern struct ParaContent now_Para_CT;

/**
 * @brief 按键操作处理。
 *
 * @param keypress 本次待分发的按键位掩码。
 * @return true 表示按键已分发给当前页面回调；无权限、无回调或菜单索引非法时返回 false。
 */
bool KeyProcess(uint8_t keypress);
/**
 * @brief 判断菜单当前状态是否允许处理新的按键事件。
 *
 * @param keypress 本次待分发的按键位掩码。
 * @return true 表示菜单索引有效、按键已获授权且存在对应回调；否则返回 false。
 */
bool DisplayTankOpera_CanProcessKey(uint8_t keypress);
/**
  * @brief 按当前菜单层级和选中项重绘页面。
 * @return true 表示条件满足或处理成功，false 表示条件不满足或处理失败。
 */
bool DisplayTankOpera_RedrawCurrentPage(void);
/**
 * @brief 记录一次有效按键活动并重启菜单空闲计时器。
 */
void useKey(void);
/**
 * @brief 停止罐上操作定时器并清理显示分页状态，显示退出提示后交还普通状态页。
 */
void exitTankOpera(void);
/**
 * @brief 返回通讯方式文字信息。
 *
 * @return 返回通讯方式文字信息对应的只读文本首地址；内容由当前输入或语言配置选择，调用方不得修改或释放。
 */
uint8_t* ret_arr_word(void);
/**
 * @brief 清零菜单分页、光标和选项缓存，准备构建新页面。
 */
void ClearPageNum(void);

#endif
