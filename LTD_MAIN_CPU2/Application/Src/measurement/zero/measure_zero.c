/**
 * @file measure_zero.c
 * @brief 零点粗找、精找、偏差校验和位置基准重建实现。
 *
 * measure_zero.c
 *
 *  用于测量和校准设备的零点位置
 *  包含粗略和精确两步寻找零点的过程
 *  依赖外部的扭力传感器和电机控制接口
 */

#include <stdint.h>
#include <math.h>
#include "weight.h"
#include <stdio.h>
#include <stdlib.h>
#include "measure_zero.h"
#include "system_parameter.h"
#include "motor_ctrl.h"
#include "measure_tank_height.h"
#include "measure_water_level.h"
#include "encoder.h"
#include "error_log.h"
#include "sensor_service.h"
#include "conditional_logic.h"

#define ZERO_SEARCH_RETRY_MAX  3  /* 可通过宏配置最大重试次数 */
#define ZERO_ROUGH_SLOW_DISTANCE_01MM     2000  /* 粗找零点提前 200mm 降到低速 */
#define ZERO_ROUGH_SLOW_SPEED_X100         50    /* 粗找接近零点后降到 0.50m/min */
#define ZERO_PRECISE_MEDIUM_DISTANCE_01MM 6000  /* 精找零点提前 600mm 降到中速 */
#define ZERO_PRECISE_SLOW_DISTANCE_01MM   1000  /* 精找零点提前 100mm 降到低速 */

/* 全局变量，记录零点的编码器数值 */
static int32_t zero_position; /* 最近一次找零确认的电机零点位置计数，供后续位置换算使用。 */

/* 内部函数声明：粗略和精确寻找零点 */
static int_fast32_t SearchZeroRough(void);
static int_fast32_t SearchZeroPrecise(void);
static uint32_t Zero_MoveDownWithoutWeightGuard(const char *phase_name, float_t distance_mm);

/**
 * @brief 在明确跳过扭力保护的场景下向下移动传感器。
 *
 * @param phase_name 用于日志标识当前阶段的只读文字。
 * @param distance_mm 距离。
 * @return 返回 MotorCtrl_MoveAndWait 的实际结果；NO_ERROR 表示无扭力保护下行完成，其他值为命令切换、参数、驱动、位置或到位错误。
 */
static uint32_t Zero_MoveDownWithoutWeightGuard(const char *phase_name, float_t distance_mm)
{
    uint32_t ret;

    /* 本文件提示输出仅供观察，不参与动作或故障判断。 */ (void)printf("零点测量    %s开始    下行距离=%.1fmm    当前扭力=%ld", phase_name, (double_t)distance_mm, (int32_t)weight_parament.current_weight);
    MotorCtrl_PrintPositionRefs();
    (void)printf("\r\n");
    ret = MotorCtrl_MoveBlockingNoDetectQuiet(distance_mm,
                                          MOTOR_DIRECTION_DOWN,
                                          MotorCtrl_GetDefaultSpeedX100());
    if (ret == (uint32_t)NO_ERROR) {
        Weight_RebaseStableWeight();
        (void)printf("零点测量    %s完成    下行距离=%.1fmm    当前扭力=%ld", phase_name, (double_t)distance_mm, (int32_t)weight_parament.current_weight);
        MotorCtrl_PrintPositionRefs();
        (void)printf("\r\n");
    }
    return ret;
}


/**
 * @brief 电机记步时，零点位置由 XACTUAL/电机基准维护，不再用编码轮零点偏差报警。
 *
 * 标定零点流程本身也跳过该检查，避免标定过程被旧零点拦截。
 *
 * @return 1 表示当前使用编码轮位置源且不在找零状态，需要执行零点偏差检查；否则返回 0。
 */
static uint8_t Zero_ShouldCheckDeviation(void)
{
	/* 先判断位置来源，仅在需要时读取回零状态，保持原判定顺序。 */
	return ((((
             (!MotorCtrl_IsPositionSourceMotor())) ? ((
             (g_measurement.device_status.device_state != STATE_FINDZEROING)) ? 1 : 0) : 0)) != 0) ? 1U : 0U;
}

/**
 * @brief 回零内部重试只处理搜索类失败；电机驱动掉电/复位交给外层自动恢复重新初始化。
 *
 * @param error_code 待记录、转换或判断的错误码。该值用于判断零点流程失败是否属于允许执行电机驱动恢复的错误集合。
 * @return 1 表示错误码属于 TMC 通信、配置丢失、欠压、禁用、未初始化，或运行、停止、到位等待超时，应交给外层电机驱动恢复；0 表示不属于该恢复集合，仍由回零内部或其它上层逻辑处理。
 */
static uint8_t Zero_IsMotorDriverRecoveryError(uint32_t error_code)
{
    uint8_t qac_switch_result;

    switch (error_code) {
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
 * @brief 在有限重试次数内依次执行零点粗找和精找，成功后重建编码器及卷筒位置基准。
 *
 * 初始扭力过大时先下行脱离零点；粗找和精找分别最多尝试 ZERO_SEARCH_RETRY_MAX 次，并记录失败重试、恢复成功及驱动恢复错误。
 * 最终校验零点偏差后，保存编码器零点、重置电机卷筒参考，按配置切回编码轮位置源，再下行脱离并在传感器支持时保存水位零电容和陀螺仪零基准。
 *
 * @return NO_ERROR 表示粗找、精找、零点保存及后续脱离动作全部完成；STATE_SWITCH
 *         表示被新命令正常打断；其他值为运动、驱动、丢步、零点范围、位置保存或可选传感器基准读取错误码。
 */
int_fast32_t SearchZero(void) {
	uint32_t ret;
	uint8_t try_times = 0;

	ret = fault_info_init();
	if (ret != (uint32_t)NO_ERROR) {
	    return (int32_t)ret;
	}
	(void)printf("零点测量    开始\r\n");

	if (weight_parament.stable_weight >(weight_parament.full_weight+2000)) { /* 如果当前超重 */
		ret = Zero_MoveDownWithoutWeightGuard("初始脱离零点", 100.0f);
		CHECK_ERROR_SIGNED(ret);
	}

	(void)printf("零点测量    初始扭力：%d\r\n", weight_parament.stable_weight);

    /* ************** 粗找阶段 - 带重试机制 ************** */
    try_times = 0;
    while (try_times < (uint8_t)ZERO_SEARCH_RETRY_MAX) {
        try_times++;
        ret = fault_info_init();
        if (ret != (uint32_t)NO_ERROR) {
            return (int32_t)ret;
        }

        ret = (uint32_t)SearchZeroRough();
        CHECK_COMMAND_SWITCH_SIGNED(ret);

        if (ret == (uint32_t)NO_ERROR) {
            const int32_t rough_cable_length =
                g_measurement.debug_data.cable_length;
            const uint32_t rough_deviation_limit =
                g_deviceParams.max_zero_deviation_distance;
            if (((
                    ((uint32_t)abs(rough_cable_length) > rough_deviation_limit)) ? ((
                    (Zero_ShouldCheckDeviation() != 0U)) ? 1 : 0) : 0)) {
                (void)printf("零点测量    粗找后零点偏差超过阈值 | cable=%ld | limit=%lu\r\n",
                       rough_cable_length, rough_deviation_limit);
                ret = (uint32_t)MEASUREMENT_ZERO_OUT_OF_RANGE;
            } else {
                /* SearchZeroRough() 已经在检测到 ZERO 后停机；粗找只负责进入零点区域，
                 * 后续精找会再次确认，不再用 3 秒后的扭力波动否定本次粗找。 */
                break;
            }
        }

        /* 保持原有粗找重试语义：粗找失败或偏差超限都先记录重试，再执行一次退让动作。 */
        ErrorLog_Retry(ERROR_LOG_MODULE_MEASURE,
                       ERROR_LOG_OP_SEARCH_ZERO_ROUGH,
                       ERROR_LOG_REASON_SEARCH_FAIL,
                       (uint32_t)try_times,
                       (uint32_t)ZERO_SEARCH_RETRY_MAX,
                       ret);

        /* 粗找遇到电机驱动类故障时不继续位置退让和测量重试，立即退出本轮命令，交由自动恢复重新初始化驱动。 */
        if (Zero_IsMotorDriverRecoveryError(ret) != 0U) {
            (void)printf("零点测量    粗找检测到电机驱动故障，退出本轮命令等待自动恢复 | 错误码=0x%08lX\r\n",
                   (uint32_t)ret);
            return (int_fast32_t)ret;
        }
        if (try_times >= (uint8_t)ZERO_SEARCH_RETRY_MAX) {
            /* 成功已在上方退出循环；耗尽重试时只可能携带原粗找错误。 */
            return (int32_t)FaultManager_HandleCheckError(ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
        }

        ret = Zero_MoveDownWithoutWeightGuard("粗找退让", 100.0f);
        CHECK_ERROR_SIGNED(ret);
    }
    /* 粗找失败已在重试耗尽时返回；到达此处沿用原成功收尾。 */
	if (try_times > 1U) {
		ErrorLog_Recover(ERROR_LOG_MODULE_MEASURE,
		                 ERROR_LOG_OP_SEARCH_ZERO_ROUGH,
		                 ERROR_LOG_REASON_RECOVER_OK,
		                 (uint32_t)try_times,
		                 (uint32_t)ZERO_SEARCH_RETRY_MAX);
	}

	/* ************** 精找阶段 - 第一次精确找零点 ************** */
	ret = Zero_MoveDownWithoutWeightGuard("精找前退让", 200.0f);
	CHECK_ERROR_SIGNED(ret);

	try_times = 0;
	while (try_times < (uint8_t)ZERO_SEARCH_RETRY_MAX) {
		try_times++;
		ret = (uint32_t)SearchZeroPrecise();

		/* 成功或命令切换均结束重试，仅成功时记录恢复。 */
		if ((ret == (uint32_t)NO_ERROR) || (ret == (uint32_t)STATE_SWITCH)) {
			if ((ret == (uint32_t)NO_ERROR) && (try_times > 1U)) {
				ErrorLog_Recover(ERROR_LOG_MODULE_MEASURE,
				                 ERROR_LOG_OP_SEARCH_ZERO_PRECISE,
				                 ERROR_LOG_REASON_RECOVER_OK,
				                 (uint32_t)try_times,
				                 (uint32_t)ZERO_SEARCH_RETRY_MAX);
			}
			break;
		}
		ErrorLog_Retry(ERROR_LOG_MODULE_MEASURE,
		               ERROR_LOG_OP_SEARCH_ZERO_PRECISE,
		               ERROR_LOG_REASON_SEARCH_FAIL,
		               (uint32_t)try_times,
		               (uint32_t)ZERO_SEARCH_RETRY_MAX,
		               ret);
		/* 精找遇到电机驱动类故障同样立即退出；只有普通测量失败才允许执行退让后再次尝试。 */
		if (Zero_IsMotorDriverRecoveryError(ret) != 0U) {
			(void)printf("零点测量    精找检测到电机驱动故障，退出本轮命令等待自动恢复 | 错误码=0x%08lX\r\n",
			       (uint32_t)ret);
			return (int_fast32_t)ret;
		}
		if (try_times < (uint8_t)ZERO_SEARCH_RETRY_MAX) {
			ret = Zero_MoveDownWithoutWeightGuard("精找退让", 100.0f);
			CHECK_ERROR_SIGNED(ret);
			HAL_Delay(1000);
		}
	}
	CHECK_ERROR_SIGNED(ret);

	/* ************** 最终校验与记录 ************** */
	(void)printf("零点测量完成     当前编码值     %ld\r\n", g_encoder_count);
	(void)printf("{zero_value}%ld mm", g_measurement.debug_data.cable_length); MotorCtrl_PrintPositionRefs(); (void)printf("\r\n");

	const int32_t final_cable_length = g_measurement.debug_data.cable_length;
	const uint32_t final_deviation_limit = g_deviceParams.max_zero_deviation_distance;
	if (((
         ((uint32_t)abs(final_cable_length) > final_deviation_limit)) ? ((
         (Zero_ShouldCheckDeviation() != 0U)) ? 1 : 0) : 0)) {
		/* 固定故障码非零，直接执行原返回出口。 */ return (int32_t)FaultManager_HandleReturnError((uint32_t)MEASUREMENT_ZERO_OUT_OF_RANGE, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
	} else {
		ret = set_encoder_zero();
		CHECK_ERROR_SIGNED(ret);
		ret = MotorCtrl_ResetDrumReferenceForZeroCalibration();
		CHECK_ERROR_SIGNED(ret);
		if (g_deviceParams.position_source_auto_switch == POSITION_SOURCE_AUTO_SWITCH_ENABLE) {
			ret = MotorCtrl_SwitchPositionSourceToEncoder();
			CHECK_ERROR_SIGNED(ret);
			(void)printf("零点测量    编码器零点设置成功，已清除电机记步并切回编码轮记步\r\n");
		} else {
			(void)printf("零点测量    编码器零点设置成功，按参数保持当前记步模式\r\n");
		}
		ret = Zero_MoveDownWithoutWeightGuard("标零后脱离", 10.0f); /* 脱离零点 */
		CHECK_ERROR_SIGNED(ret);
		ret = Zero_MoveDownWithoutWeightGuard("标零后下行", (float_t)g_deviceParams.findZeroDownDistance/10.0f);
		CHECK_ERROR_SIGNED(ret);
		if (SensorService_SupportsWaterCapChannel() != 0) {
			/* 零点电容仅在传感器声明水位电容能力时读取，不支持时不能阻断回零点。 */
			ret = read_zero_capacitance(); /* 读取零点电容值 */
			CHECK_ERROR_SIGNED(ret);
		} else {
			(void)printf("零点测量    当前传感器类型不支持零点电容读取，已跳过\r\n");
		}
		if (g_deviceParams.bottom_detect_mode == (uint32_t)BOTTOM_DET_BY_GYRO) {
			if (SensorService_SupportsGyroChannel() != 0) {
				/* 陀螺仪基准仅在传感器声明姿态能力时读取，不支持时不阻断回零点。 */
				ret = Bottom_SaveGyroZeroRef(); /* 保存陀螺仪零点参考 */
				CHECK_ERROR_SIGNED(ret);
			} else {
				(void)printf("零点测量    当前传感器类型不支持陀螺仪基准读取，已跳过\r\n");
			}
		}
		(void)printf("零点测量    电机下行完成，流程结束\r\n");
	}

	g_measurement.device_status.zero_point_status = 0;
	return (int32_t)NO_ERROR;
}


/**
 * @brief 粗略寻找零点
 *        电机上行，直到扭力状态为ZERO
 *        记录此时编码器值为零点
 * @return 总是返回0
 */
static int_fast32_t SearchZeroRough(void) {
    uint32_t ret;
    uint32_t speed_x100;
    int32_t distance_to_zero_01mm;
    uint32_t last_speed_x100 = 0U;

    /* 循环直到扭力状态为ZERO */
    MotorCtrl_LostStepInit(); /* 重置丢步检测计数器 */
    while (check_zero_point_status() != ZERO) {
        ret = MotorCtrl_PollRuntimePosition(); /* 循环中同步运行期位置，同时识别 TMC 掉电或配置丢失。 */
        CHECK_ERROR_SIGNED(ret);
        speed_x100 = MotorCtrl_GetDefaultSpeedX100();
        distance_to_zero_01mm = abs(g_measurement.debug_data.cable_length);
        /* 靠近零点时降低粗找速度，减少撞零点后的惯性冲击。 */
        if (distance_to_zero_01mm < ZERO_ROUGH_SLOW_DISTANCE_01MM) {
            speed_x100 = ZERO_ROUGH_SLOW_SPEED_X100;
        }
        if (speed_x100 != last_speed_x100) {
            (void)printf("零点测量    粗找速度切换 | 距零点：%.1fmm | speed=%.2f m/min\r\n",
                   (double_t)distance_to_zero_01mm / 10.0,
                   (double_t)speed_x100 / 100.0);
            last_speed_x100 = speed_x100;
        }

        ret = MotorCtrl_MoveUp(speed_x100);
        CHECK_ERROR_SIGNED(ret);
        /* 丢步检测 */
        ret = MotorCtrl_CheckLostStepAutoTiming(g_measurement.debug_data.cable_length);
        CHECK_ERROR_SIGNED(ret);
        /* 实时打印编码器和扭力信息 */
        (void)printf("零点测量    长距离寻找零点    {传感器位置}%.1f", (float_t) (g_measurement.debug_data.sensor_position) / 10.0); MotorCtrl_PrintPositionRefs(); (void)printf("    距零点：%.1fmm    速度(0.01m/min)=%lu    ", (double_t)distance_to_zero_01mm / 10.0, (uint32_t)speed_x100);
    }
    zero_position = g_measurement.debug_data.cable_length;
    ret = MotorCtrl_QuickStop(); /* 到达零点后快速停止电机 */
    CHECK_ERROR_SIGNED(ret); /* 检查快速停止是否成功 */
    return (int32_t)NO_ERROR; /* 返回无错误状态 */
}

/**
 * @brief 精确寻找零点
 *        电机上行，靠近零点时逐步降低速度，提高精度
 *        记录此时编码器值为零点
 * @return 总是返回0
 */
static int_fast32_t SearchZeroPrecise(void) {
	uint32_t ret;
    uint32_t speed_x100;
    MotorCtrl_LostStepInit(); /* 重置丢步检测计数器 */
	while (check_zero_point_status() != ZERO) {
        ret = MotorCtrl_PollRuntimePosition(); /* 循环中同步运行期位置，同时识别 TMC 掉电或配置丢失。 */
        CHECK_ERROR_SIGNED(ret);
        speed_x100 = MotorCtrl_GetDefaultSpeedX100();
        if ((g_measurement.debug_data.cable_length - zero_position) < ZERO_PRECISE_SLOW_DISTANCE_01MM) {
            speed_x100 = 40;
        }
        else if ((g_measurement.debug_data.cable_length - zero_position) < ZERO_PRECISE_MEDIUM_DISTANCE_01MM) {
            speed_x100 = 100;
        } else { /* No action. */ }

		ret = MotorCtrl_MoveUp(speed_x100);  /* 启动电机向下运动 */
		CHECK_ERROR_SIGNED(ret); /* 检查上行是否成功 */

		const int32_t precise_cable_length = g_measurement.debug_data.cable_length;
		const uint32_t precise_deviation_limit = g_deviceParams.max_zero_deviation_distance;
		if (((
          (precise_cable_length < (zero_position - (int32_t)precise_deviation_limit))) ? ((
          (Zero_ShouldCheckDeviation() != 0U)) ? 1 : 0) : 0)) {
			(void)printf("精找零点超出范围    尺带长度    %ld", precise_cable_length); MotorCtrl_PrintPositionRefs(); (void)printf("\r\n");
			ret = MotorCtrl_QuickStop(); /* 到达零点后快速停止电机 */
			CHECK_ERROR_SIGNED(ret); /* 检查快速停止是否成功 */
			/* 固定故障码非零，直接执行原返回出口。 */ return (int32_t)FaultManager_HandleReturnError((uint32_t)MEASUREMENT_WEIGHT_UP_FAIL, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__); /* 检查快速停止是否成功 */
		}
		ret = MotorCtrl_CheckLostStepAutoTiming(g_measurement.debug_data.cable_length);
		CHECK_ERROR_SIGNED(ret); /* 检查丢步检测是否成功 */

		(void)printf("零点测量    精确寻找零点    {传感器位置}%.1f", (float_t)(g_measurement.debug_data.sensor_position) / 10.0f); MotorCtrl_PrintPositionRefs(); (void)printf("    速度(0.01m/min)    %lu    ", (uint32_t)g_measurement.debug_data.motor_speed);
	}
	(void)printf("精找零点完成    尺带长度    %ld", g_measurement.debug_data.cable_length); MotorCtrl_PrintPositionRefs(); (void)printf("\r\n");
	zero_position = g_measurement.debug_data.cable_length;
	ret = MotorCtrl_QuickStop(); /* 到达零点后快速停止电机 */
	CHECK_ERROR_SIGNED(ret); /* 检查快速停止是否成功 */

	const int32_t measured_zero_length = g_measurement.debug_data.cable_length;
	const uint32_t measured_zero_limit = g_deviceParams.max_zero_deviation_distance;
	if (((
         ((uint32_t)abs(measured_zero_length) > measured_zero_limit)) ? ((
         (Zero_ShouldCheckDeviation() != 0U)) ? 1 : 0) : 0)) {
		(void)printf("零点测量    零点偏差超过阈值：%ld(0.1mm)\r\n", (int32_t)measured_zero_limit);
		ret = (uint32_t)MEASUREMENT_ZERO_OUT_OF_RANGE;
		return (int32_t)FaultManager_HandleCheckError((uint32_t)ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
	}

	return (int32_t)NO_ERROR; /* 返回无错误状态 */
}
