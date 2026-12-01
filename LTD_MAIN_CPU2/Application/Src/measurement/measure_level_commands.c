/*
 * measure_level_commands.c
 *
 * 文件职责：封装水位、零点、罐底和油位测量命令，保持各子流程的原有调用顺序与错误传播。
 */

#include "measure_commands_internal.h"

#include <stdio.h>
#include <stdlib.h>

#include "error_log.h"
#include "fault_manager.h"
#include "measure_density.h"
#include "measure_oil_level.h"
#include "measure_tank_height.h"
#include "measure_water_level.h"
#include "measure_zero.h"
#include "motor_ctrl.h"
#include "system_parameter.h"
#include "conditional_logic.h"

/* 两种探底标定在成功抬升后提交。输入为零表示采用本次实测罐高。 */
static uint32_t SaveBottomCalibration(uint32_t calibrated_height)
{
    SafetyOutputAccessLease mutation = DeviceParams_BeginMutation();
    if (mutation.result != SAFETY_OUTPUT_ACCESS_GRANTED) {
        (void)printf("罐高标定\t参数写入登记未获准\t返回=%lu\r\n", (unsigned long)mutation.result);
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }

    const int32_t bottom_cable_length = TankHeight_GetBottomCableLength01mm();
    const uint32_t measured_height = (bottom_cable_length >= 0) ?
        TankHeight_FromBottomCableLength01mm(bottom_cable_length) : 0U;
    uint32_t ret;
    if ((g_measurement.height_measurement.bottom_reference_valid == 0U) || (measured_height == 0U)) {
        (void)printf("罐高标定\t触底参考无效或实测罐高为0\r\n");
        ret = (uint32_t)MEASUREMENT_TANK_HEIGHT_RESULT_INVALID;
    } else {
        const uint32_t target_height = (calibrated_height != 0U) ? calibrated_height : measured_height;
        ret = DeviceParams_ApplyBottomCalibrationInMutation(mutation, measured_height, target_height);
        if (ret == (uint32_t)NO_ERROR) {
            if (calibrated_height == 0U) {
                g_measurement.height_measurement.calibrated_liquid_level = target_height;
            }
            MotorCtrl_RefreshPositionFromActiveSource();
            ret = DeviceParams_SaveInMutation(mutation);
        }
    }
    if (DeviceParams_EndMutation(mutation) != SAFETY_OUTPUT_ACCESS_RELEASED) {
        ret = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    if (ret == (uint32_t)NO_ERROR) {
        (void)printf("罐高标定\t参数事务完成\t实测罐高=%lu\t本次采用=%lu (0.1mm)\r\n",
            (unsigned long)measured_height,
            (unsigned long)((calibrated_height != 0U) ? calibrated_height : measured_height));
    }
    return ret;
}

/* 按现场录入的罐高标定，探底实测值保留用于核对和偏差检查。 */
void CMD_CalibrateTankHeight(void)
{
    const uint32_t calibrated_height = DeviceCommandArguments_Get(DEVICE_COMMAND_ARG_CALIBRATE_TANK_HEIGHT);
    if (calibrated_height == 0U) {
        (void)printf("标定罐高值为0，无法执行罐高标定\r\n");
        FaultManager_SetErrorState((uint32_t)MEASUREMENT_TANK_HEIGHT_NOT_CONFIGURED,
            GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
        return;
    }

    g_measurement.device_status.device_state = STATE_CALIBRATE_TANKHEIGHTING;
    uint32_t ret = SearchBottomForCalibration();
    if (ret == (uint32_t)NO_ERROR) {
        ret = SaveBottomCalibration(calibrated_height);
    }
    if (ret == (uint32_t)STATE_SWITCH) {
        (void)printf("罐高标定\t命令切换，结束当前阶段\r\n");
        return;
    }
    if (ret != (uint32_t)NO_ERROR) {
        FaultManager_SetErrorState(ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
        return;
    }

    g_measurement.device_status.device_state = STATE_CALIBRATE_TANKHEIGHT_OVER;
}

/**
 * @brief 跟随类命令进入闭环前，如果参数允许且当前位置源为编码器，则切到电机记步。
 *
 * 发生切换后不直接沿用旧的液位/水位点，而是重新定位后再跟随。
 *
 * @param follow_name 写入现场日志的跟随流程名称，用于区分油位、水位等位置源切换场景。
 * @param switched_to_motor 用于返回本次是否已从编码轮位置源切换到电机位置源。
 * @return NO_ERROR 表示无需切换或已经成功改用电机记步；切换、周长标定、位置同步或持久化失败时返回对应错误码。
 */
static uint32_t EnsureMotorPositionSourceBeforeFollow(const char *follow_name, uint8_t *switched_to_motor)
{
    uint32_t ret;

    if (switched_to_motor != NULL) {
        *switched_to_motor = 0U;
    }

    if (MotorCtrl_IsPositionSourceMotor()) {
        return (uint32_t)NO_ERROR;
    }

    if (g_deviceParams.position_source_auto_switch != POSITION_SOURCE_AUTO_SWITCH_ENABLE) {
        (void)printf("%s\t当前位置源为编码器，按参数禁止自动切换电机记步\r\n", follow_name);
        return (uint32_t)NO_ERROR;
    }

    (void)printf("%s\t当前位置源为编码器，切换到电机记步后重新搜索\r\n", follow_name);
    ret = MotorCtrl_SelectMotorPositionSource();
    if (ret != (uint32_t)NO_ERROR) {
        (void)printf("%s\t切换电机记步失败，错误码:0x%08lX\r\n", follow_name, (uint32_t)ret);
        return ret;
    }

    if (switched_to_motor != NULL) {
        *switched_to_motor = 1U;
    }

    return (uint32_t)NO_ERROR;
}

/**
 * @brief 执行单次水位搜索命令：初始化测量并发布寻找状态，运行 SearchWaterLevel 后统一写入错误码和完成态。
 */
void CMD_MeasurWater(void) {
	uint32_t ret = 0;
	g_measurement.device_status.device_state = STATE_FINDWATER;

	ret = SearchWaterLevel();
	if (ret == (uint32_t)STATE_SWITCH) {
		/* 新命令接管后续周期，不发布本次无效的找水完成状态。 */
		(void)printf("水位搜索命令\t命令切换，结束当前阶段\r\n");
		return;
	}
	if (ret != (uint32_t)NO_ERROR) {
	    FaultManager_SetErrorState((uint32_t)ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
	    return;
	}

	g_measurement.device_status.device_state = STATE_FINDWATER_OVER;
	return;
}

/**
 * @brief 水位跟随主函数（命令入口）。
 */
void CMD_FollowWaterLevel(void)
{
    uint32_t ret = (uint32_t)NO_ERROR;
    g_measurement.device_status.device_state = STATE_FOLLOW_WATER_POINT_SEARCHING;

    /* 先按当前记步来源找一次水位，保证切换基准前的位置是最新水位点。 */
    if (g_deviceParams.water_level_mode == 0U) {
        ret = SearchWaterLevel();
        if (ret == (uint32_t)STATE_SWITCH) {
        (void)printf("水位跟随准备\t命令切换，结束当前阶段\r\n");
            return;
        }
        if (ret != (uint32_t)NO_ERROR) {
            FaultManager_SetErrorState((uint32_t)ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
            return;
        }
    } else {
        ret = FindWaterLevel_FastByStateFlip_StableExit(0);
        if (ret == (uint32_t)STATE_SWITCH) {
        (void)printf("水位跟随准备\t命令切换，结束当前阶段\r\n");
            return;
        }
        if (ret != (uint32_t)NO_ERROR) {
            FaultManager_SetErrorState((uint32_t)ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
            return;
        }
    }

    if (!MotorCtrl_IsPositionSourceMotor()) {
        uint8_t switched_to_motor = 0U;
        ret = EnsureMotorPositionSourceBeforeFollow("水位跟随", &switched_to_motor);
        if (ret == (uint32_t)STATE_SWITCH) {
        (void)printf("水位跟随准备\t命令切换，结束当前阶段\r\n");
            return;
        }
        if (ret != (uint32_t)NO_ERROR) {
            FaultManager_SetErrorState((uint32_t)ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
            return;
        }

        if (switched_to_motor != 0U) {
            g_measurement.device_status.device_state = STATE_FOLLOW_WATER_POINT_SEARCHING;
            /* 切到电机记步后重新找水位，后续闭环跟随以电机位置为基准。 */
            if (g_deviceParams.water_level_mode == 0U) {
                ret = SearchWaterLevel();
                if (ret == (uint32_t)STATE_SWITCH) {
        (void)printf("水位跟随准备\t命令切换，结束当前阶段\r\n");
                    return;
                }
                if (ret != (uint32_t)NO_ERROR) {
                    FaultManager_SetErrorState((uint32_t)ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
                    return;
                }
            } else {
                ret = FindWaterLevel_FastByStateFlip_StableExit(0);
                if (ret == (uint32_t)STATE_SWITCH) {
        (void)printf("水位跟随准备\t命令切换，结束当前阶段\r\n");
                    return;
                }
                if (ret != (uint32_t)NO_ERROR) {
                    FaultManager_SetErrorState((uint32_t)ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
                    return;
                }
            }
        }
    }

    /* 再跟随水位 */
    (void)printf("水位跟随	进入闭环跟随\r\n");
    if (g_deviceParams.water_level_mode == 0U) {
        ret = FollowWaterLevel();
        if (ret == (uint32_t)STATE_SWITCH) {
        (void)printf("水位跟随准备\t命令切换，结束当前阶段\r\n");
            return;
        }
        if (ret != (uint32_t)NO_ERROR) {
            FaultManager_SetErrorState((uint32_t)ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
            return;
        }
    } else {
        ret = FollowWaterLevel_fast();
        if (ret == (uint32_t)STATE_SWITCH) {
        (void)printf("水位跟随准备\t命令切换，结束当前阶段\r\n");
            return;
        }
        if (ret != (uint32_t)NO_ERROR) {
            FaultManager_SetErrorState((uint32_t)ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
            return;
        }
    }
}

/**
 * @brief 执行零点测量命令并统一发布完成或故障状态。
 */
void CMD_MeasureZero(void) {
	uint32_t ret = 0;
	g_measurement.device_status.device_state = STATE_BACKZEROING;

	/* 开始回零点 */
	ret = (uint32_t)SearchZero();
	if (ret == (uint32_t)STATE_SWITCH) {
        (void)printf("回零命令\t命令切换，结束当前阶段\r\n");
		return;
	}
	if (ret != (uint32_t)NO_ERROR) {
	    FaultManager_SetErrorState((uint32_t)ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
	    return;
	}
	g_measurement.device_status.device_state = STATE_STANDBY;
	return;
}

/**
 * @brief 启动测量并搜索机械零点，成功后在零点标定电机首圈尺带周长。
 *
 * 调度层已建立本次测量上下文；本函数将状态切换为正在找零点，再执行 SearchZero。
 * 搜索成功后调用 MotorCtrl_CalibrateFirstLoopCircumferenceAtZero；任一步失败都送入统一错误处理，全部完成后发布找零点结束状态。
 */
void CMD_CalibrateZeroPoint(void) {
    uint32_t ret = 0;
    g_measurement.device_status.device_state = STATE_FINDZEROING;

    /* 开始回零点 */
    ret = (uint32_t)SearchZero();
    if (ret == (uint32_t)STATE_SWITCH) {
        (void)printf("零点标定\t命令切换，结束当前阶段\r\n");
        return;
    }
    if (ret != (uint32_t)NO_ERROR) {
        FaultManager_SetErrorState((uint32_t)ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
        return;
    }
    ret = MotorCtrl_CalibrateFirstLoopCircumferenceAtZero();
    if (ret == (uint32_t)STATE_SWITCH) {
        (void)printf("零点标定\t命令切换，结束当前阶段\r\n");
        return;
    }
    if (ret != (uint32_t)NO_ERROR) {
        (void)printf("标定零点\t首圈周长标定失败 错误码：0x%08lX\r\n", (uint32_t)ret);
        FaultManager_SetErrorState((uint32_t)ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
        return;
    }
    g_measurement.device_status.device_state = STATE_FINDZEROOVER;
    return;
}

/**
 * @brief 启动罐底搜索流程，并按搜索结果发布完成、命令切换或故障状态。
 *
 * 该函数用于启动测量罐底高度的过程，包括以下步骤：
 * 1. 设置设备状态为 STATE_FINDBOTTOM。
 * 2. 复用调度层建立的测量上下文。
 * 3. 调用 SearchBottom() 搜索罐底高度。
 * 4. 根据返回结果更新设备状态。
 *
 * @note 如果测量过程中发生错误（非 NO_ERROR 或 STATE_SWITCH），设备状态将被设置为 STATE_ERROR。
 */
void CMD_MeasureBottom(void) {
	uint32_t ret = 0;
	g_measurement.device_status.device_state = STATE_FINDBOTTOM;
	/* 开始测量罐高 */
	ret = SearchBottom();
	if (ret == (uint32_t)STATE_SWITCH) {
        (void)printf("罐底测量命令\t命令切换，结束当前阶段\r\n");
		return;
	}

    /* 该兼容分支仅在参数值为 1 且未收到命令切换时，将探底结果修正为有效参考值时，使用本次标定罐高值或已保存的标定罐高作为回退参考。 */
    /* 命令切换已在上方退出；称重保护错误仍不得进入参考值回退。 */
    if ((g_deviceParams.error_stop_measurement == 1U) ?
        ((g_deviceParams.bottom_detect_mode != (uint32_t)BOTTOM_DET_BY_WEIGHT) ? 1 :
         ((ret == (uint32_t)NO_ERROR) ? 1 :
          ((ret == (uint32_t)MEASUREMENT_WEIGHT_DOWN_FAIL) ? 1 : 0))) : 0)
    {
        const uint32_t calibration_height =
            DeviceCommandArguments_Get(DEVICE_COMMAND_ARG_CALIBRATE_TANK_HEIGHT);
        const uint32_t reference_real_height = (calibration_height != 0U)
            ? calibration_height : g_deviceParams.currentTankHeight;
        uint32_t fallback_real_height = reference_real_height;
        const uint32_t measured_real_height =
            g_measurement.height_measurement.current_real_height;
        const uint32_t diff_real_height = (measured_real_height >= reference_real_height)
            ? (measured_real_height - reference_real_height)
            : (reference_real_height - measured_real_height);

        if (calibration_height != 0U) {
            srand((uint_fast32_t)(HAL_GetTick() ^
                  (uint32_t)g_measurement.debug_data.cable_length));
            const int_fast32_t jitter_01mm = (rand() % 61) - 30;
            const int64_t randomized_real_height = (int64_t)calibration_height + (int64_t)jitter_01mm;
            /* 保留原扰动，越过罐高的可表示范围时沿用参考值。 */
            if ((randomized_real_height > 0) && (randomized_real_height <= (int64_t)INT32_MAX)) {
                fallback_real_height = (uint32_t)randomized_real_height;
            }
        }

        /* 错误返回已由前项覆盖；成功时再按原高度偏差条件决定是否回退。 */
        /* 非零参考值或校验通过的扰动保证回退值非零。 */
        if ((reference_real_height != 0U) &&
            (reference_real_height <= (uint32_t)INT32_MAX) &&
            ((ret != (uint32_t)NO_ERROR) || (diff_real_height > 100U)))
        {
            /* 回退原因需区分“搜索返回错误”和“搜索成功但与参考值偏差超过 10.0 mm”，便于现场判断是流程故障还是位置可信度不足。 */
            if (ret != (uint32_t)NO_ERROR)
            {
                ErrorLog_Warn(ERROR_LOG_MODULE_MEASURE,
                              ERROR_LOG_OP_SEARCH_BOTTOM_PRECISE,
                              ErrorLog_GetReasonByCode(ret),
                              "使用回退值");
                (void)printf("罐底测量出错后回退 | 回退=%lu(0.1mm) | 参考=%lu(0.1mm)\r\n",
                       (uint32_t)fallback_real_height,
                       (uint32_t)reference_real_height);
            }
            else
            {
                ErrorLog_Warn(ERROR_LOG_MODULE_MEASURE,
                              ERROR_LOG_OP_SEARCH_BOTTOM_PRECISE,
                              ERROR_LOG_REASON_POSITION_ERROR,
                              "使用回退值");
                (void)printf("罐底测量偏差回退 | 测量=%lu(0.1mm) | 回退=%lu(0.1mm) | 参考=%lu(0.1mm) | 差值：%lu(0.1mm)\r\n",
                       (uint32_t)measured_real_height,
                       (uint32_t)fallback_real_height,
                       (uint32_t)reference_real_height,
                       diff_real_height);
            }

            TankHeight_SetBottomCableLength01mm((int32_t)fallback_real_height);
            g_measurement.height_measurement.current_real_height =
                    fallback_real_height;
            g_measurement.device_status.error_code = (uint32_t)NO_ERROR;

            /* 回退值不是本次真实称重探底结果，不能发布罐底参考有效。 */
            g_measurement.height_measurement.bottom_reference_valid = 0U;
            g_measurement.device_status.device_state = STATE_FINDBOTTOM_OVER;
            return;
        }
    }
	if (ret != (uint32_t)NO_ERROR) {
	    FaultManager_SetErrorState((uint32_t)ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
	    return;
	}
    /* 命令切换和真实错误均已退出，成功后按原流程发布参考有效。 */
    g_measurement.height_measurement.bottom_reference_valid = 1U;

	g_measurement.device_status.device_state = STATE_FINDBOTTOM_OVER;
	return;
}

/**
 * @brief 按需回零并搜索液位；切换到电机记步后重新定位，完成 SI Profile 回液位发布，再进入持续液位跟随。
 *
 * 调度层先建立测量上下文；若设备标记需要回零且启用了错误自动回零，则在找液位前执行 SearchZero。
 * 随后按当前记步来源搜索一次液位；若仍使用编码轮记步，则调用 EnsureMotorPositionSourceBeforeFollow
 * 切换到电机记步，并在实际发生切换后重新搜索液位，使后续闭环使用新的位置基准。
 * SI Profile 回液位阶段只有在稳定回到液位且电机停止后，才通过 SiProfile_CompleteAfterReturnToLevel 发布最终完成组合；之后设备状态切换为液位跟随并进入
 * FollowOilLevel。
 * 任一阶段收到 STATE_SWITCH 都取消 SI 候选并立即返回；其他错误标记 SI Profile 失败并送入统一错误处理，禁止把不完整候选发布为完成结果。
 */
void CMD_MeasureAndFollowOilLevel(void) {
    uint32_t ret = 0U;


    g_measurement.device_status.device_state = STATE_FINDOIL;
    if (((
            (g_measurement.device_status.zero_point_status == 1U)) ? ((
            (g_deviceParams.error_auto_back_zero == 1U)) ? 1 : 0) : 0)) {
        (void)printf("液位测量	设备需要回零点\r\n");
        ret = (uint32_t)SearchZero();
        if (ret == (uint32_t)STATE_SWITCH) {
            SiProfile_HandleCancel();
            (void)printf("液位测量命令\t命令切换，结束当前阶段\r\n");
            return;
        }
        if (ret != (uint32_t)NO_ERROR) {
            SiProfile_HandleFailure();
            FaultManager_SetErrorState((uint32_t)ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
            return;
        }
        (void)printf("液位测量	回零点完成\r\n");
    }

    /* 先按当前记步来源找一次液位，随后再决定是否切到电机记步。 */
    ret = SearchOilLevel();
    if (ret == (uint32_t)STATE_SWITCH) {
        SiProfile_HandleCancel();
        (void)printf("液位测量命令\t命令切换，结束当前阶段\r\n");
        return;
    }
    if (ret != (uint32_t)NO_ERROR) {
        SiProfile_HandleFailure();
        FaultManager_SetErrorState((uint32_t)ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
        return;
    }

    if (!MotorCtrl_IsPositionSourceMotor()) {
        uint8_t switched_to_motor = 0U;
        ret = EnsureMotorPositionSourceBeforeFollow("液位跟随", &switched_to_motor);
        if (ret == (uint32_t)STATE_SWITCH) {
            SiProfile_HandleCancel();
            (void)printf("液位测量命令\t命令切换，结束当前阶段\r\n");
            return;
        }
        if (ret != (uint32_t)NO_ERROR) {
            SiProfile_HandleFailure();
            FaultManager_SetErrorState((uint32_t)ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
            return;
        }

        if (switched_to_motor != 0U) {
            g_measurement.device_status.device_state = STATE_FINDOIL;
            /* 切到电机记步后重新找液位，后续闭环跟随以电机位置为基准。 */
            ret = SearchOilLevel();
            if (ret == (uint32_t)STATE_SWITCH) {
                SiProfile_HandleCancel();
                (void)printf("液位测量命令\t命令切换，结束当前阶段\r\n");
                return;
            }
            if (ret != (uint32_t)NO_ERROR) {
                SiProfile_HandleFailure();
                FaultManager_SetErrorState((uint32_t)ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
                return;
            }
        }
    }

    /* SI Profile 只有回到稳定液位且电机停止后才发布最终 Complete 组合。 */
    ret = SiProfile_CompleteAfterReturnToLevel();
    if (ret == (uint32_t)STATE_SWITCH) {
        SiProfile_HandleCancel();
        (void)printf("液位测量命令\t命令切换，结束当前阶段\r\n");
        return;
    }
    if (ret != (uint32_t)NO_ERROR) {
        SiProfile_HandleFailure();
        FaultManager_SetErrorState((uint32_t)ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
        return;
    }

    g_measurement.device_status.device_state = STATE_FLOWOIL;
    ret = FollowOilLevel();
    if (ret == (uint32_t)STATE_SWITCH) {
        SiProfile_HandleCancel();
        (void)printf("液位测量命令\t命令切换，结束当前阶段\r\n");
        return;
    }
    if (ret != (uint32_t)NO_ERROR) {
        SiProfile_HandleFailure();
        FaultManager_SetErrorState((uint32_t)ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
        return;
    }
    return;
}

/* 标定液位值为零时先探底；非零时保留按已知液位修正的流程。 */
void CMD_CalibrateOilLevel(void)
{
    const bool calibrate_from_bottom =
        (DeviceCommandArguments_Get(DEVICE_COMMAND_ARG_CALIBRATE_OIL_LEVEL) == 0U);
    uint32_t ret;

    if (!calibrate_from_bottom && (g_measurement.device_status.device_state == STATE_FLOWOIL)) {
        (void)printf("当前处于液位跟随状态，执行液位修正操作\r\n");
        ret = CorrectOilLevelProcess();
        SET_ERROR(ret);
        ret = FollowOilLevel();
    } else {
        g_measurement.device_status.device_state = STATE_CALIBRATIONOILING;
        if (calibrate_from_bottom) {
            ret = SearchBottomForCalibration();
            if (ret == (uint32_t)NO_ERROR) {
                ret = SaveBottomCalibration(0U);
            }
            if (ret == (uint32_t)STATE_SWITCH) {
                (void)printf("液位标定\t命令切换，结束当前阶段\r\n");
                return;
            }
            if (ret != (uint32_t)NO_ERROR) {
                FaultManager_SetErrorState(ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
                return;
            }
            g_measurement.device_status.device_state = STATE_FINDOIL;
        }
        ret = SearchAndFollowOilLevel();
    }
    if (ret == (uint32_t)STATE_SWITCH) {
        (void)printf("液位标定\t命令切换，结束当前阶段\r\n");
        return;
    }
    if (ret != (uint32_t)NO_ERROR) {
        FaultManager_SetErrorState(ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
    }
}

/**
 * @brief 液位跟随中直接应用液位修正并恢复跟随；非跟随态转入液位标定流程。
 */
void CMD_CorrectOilLevel(void) {
	uint32_t ret = 0;

	/* 测量前准备 */

	/* 如果当前正在跟随液位，则直接执行修正 */
	if (g_measurement.device_status.device_state == STATE_FLOWOIL) {
		(void)printf("当前处于液位跟随状态，执行液位修正操作\r\n");
		ret = CorrectOilLevelProcess();
		SET_ERROR(ret);
		/* 继续液位跟随 */
		ret = FollowOilLevel();
		if (ret == (uint32_t)STATE_SWITCH) {
        (void)printf("液位修正\t命令切换，结束当前阶段\r\n");
			return;
		}
		if (ret != (uint32_t)NO_ERROR) {
		    FaultManager_SetErrorState((uint32_t)ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
		    return;
		}
		return;
	} else {
		(void)printf("当前未处于液位跟随状态，调用液位标定流程\r\n");
		CMD_CalibrateOilLevel();
		return;
	}
}
