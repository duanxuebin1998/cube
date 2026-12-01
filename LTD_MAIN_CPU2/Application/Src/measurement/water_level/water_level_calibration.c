/**
 * @file water_level_calibration.c
 * @brief 水位真值标定流程，负责反算水位罐高、持久化参数并恢复原跟随状态。
 */
#include "water_level_internal.h"
#include "system_parameter.h"
#include "../measure_commands_internal.h"
#include "error_log.h"
#include "fault_manager.h"
#include "AoOutput/ao_output.h"

#include <stdio.h>
/**
 * @brief 用当前尺带长度和命令修正量计算水罐高度，校验后同步水位并持久化。
 *
 * @return NO_ERROR表示本次参数提交和票据归还完成；实际持久化健康仍由存储状态独立报告，输入或事务失败返回对应错误码。
 */
static uint32_t CorrectWaterTankHeightProcess(void)
{
    const int32_t cable_length = g_measurement.debug_data.cable_length;
    const uint32_t requested_level = DeviceCommandArguments_Get(DEVICE_COMMAND_ARG_CALIBRATE_WATER_LEVEL);
    SafetyOutputAccessLease mutation;
    uint32_t save_result;
    uint8_t save_attempted = 0U;
    SafetyOutputAccessResult released;

    /* 本文件提示输出仅供观察，不参与动作或故障判断。 */ (void)printf("水位标定\t开始\r\n");
    (void)printf("水位标定\t当前缆长=%.1fmm  标定真值=%.1fmm\r\n",
           (float_t)cable_length / 10.0f, (float_t)requested_level / 10.0f);

    /* 保留无符号标定真值，先在宽类型完成计算，再校验后转回存储类型。 */
    const int64_t new_height = (int64_t)cable_length + (int64_t)requested_level;
    if ((cable_length < 0) || (new_height <= 0) || (new_height > INT64_C(5000000))) {
        (void)printf("水位标定\t计算超范围：尺带=%ld，标定水位=%lu(0.1mm)\r\n",
            (long)cable_length, (unsigned long)requested_level);
        /* 固定故障码非零，直接执行原返回出口。 */ return (uint32_t)FaultManager_HandleReturnError((uint32_t)MEASUREMENT_WATER_CALC_OUT_OF_RANGE, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
    }

    /* 只登记有限参数提交，水面搜索与跟随不占用此票据。 */
    mutation = DeviceParams_BeginMutation();
    if (mutation.result != SAFETY_OUTPUT_ACCESS_GRANTED) {
        (void)printf("水位标定\t参数写入登记未获准\t返回=%lu\r\n", (unsigned long)mutation.result);
        /* 固定故障码非零，直接执行原返回出口。 */ return (uint32_t)FaultManager_HandleReturnError((uint32_t)SYSTEM_CALL_CONDITION_ERROR, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
    }
    save_result = DeviceParams_ApplyCalibratedTankHeightInMutation(mutation, true, (uint32_t)new_height);
    if (save_result != (uint32_t)NO_ERROR) {
        (void)printf("水位标定\t水罐高未提交\t返回=0x%08lX\r\n", (unsigned long)save_result);
    } else {
        WaterLevel_SyncFromCable();
        /* 标定完成后清零，防止重复触发 */
        save_result = DeviceCommandArguments_ClearIfUnchanged(DEVICE_COMMAND_ARG_CALIBRATE_WATER_LEVEL, mutation);
        if (save_result != (uint32_t)NO_ERROR) {
            (void)printf("水位标定\t标定命令参数清理未完成\t返回=0x%08lX\r\n", (unsigned long)save_result);
        } else {
            save_attempted = 1U;
            save_result = DeviceParams_SaveInMutation(mutation);
        }
    }
    /* 只归还一次；早期业务失败保留原码，保存阶段仍由归还错误优先。 */
    released = DeviceParams_EndMutation(mutation);
    if (released != SAFETY_OUTPUT_ACCESS_RELEASED) {
        (void)printf("水位标定\t参数事务归还未确认，不报告标定完成\r\n");
        if (save_attempted != 0U) { /* 固定故障码非零，直接执行原返回出口。 */ return (uint32_t)FaultManager_HandleReturnError((uint32_t)SYSTEM_CALL_CONDITION_ERROR, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__); }
    }
    if (save_attempted == 0U) { return save_result; }
    if (save_result != (uint32_t)NO_ERROR) {
        /* 外层已确认同一错误码非零，直接保留原故障处理和返回类型。 */
        return (uint32_t)FaultManager_HandleReturnError(
            (uint32_t)save_result,
            GetShortFilename(__FILE__),
            (uint32_t)__LINE__,
            __func__);
    }

    (void)printf("水位标定\t完成 水位罐高=%.1fmm\r\n",
           (float_t)g_deviceParams.water_tank_height / 10.0f);

    return (uint32_t)NO_ERROR;
}
 /**
  * @brief 按用户给出的水位真值修正水罐高度；非跟随态先重找水位，跟随态修正后恢复原跟随模式。
  *
  * 标定真值为 0 时立即报告未配置错误；非跟随态调用 SearchWaterLevel 精确定位水面，命令切换时禁止继续使用旧位置修正参数。
  * 定位或沿用跟随位置后调用 CorrectWaterTankHeightProcess 计算并保存水罐高度；原先处于跟随态时按 water_level_mode 恢复普通或快速跟随。
  */
 void CMD_CalibrateWaterLevel(void)
{
    uint32_t ret = (uint32_t)NO_ERROR;
    uint8_t  resume_follow = 0;


    resume_follow = ((g_measurement.device_status.device_state == STATE_FOLLOW_WATERING)) ? 1U : 0U;

    /*
     * 无论当前是否处于跟随态，水位标定都依赖用户给出的真值。
     * 若真值为 0，则无法反推 water_tank_height。
     */
    if (DeviceCommandArguments_Get(DEVICE_COMMAND_ARG_CALIBRATE_WATER_LEVEL) == 0U) {
        (void)printf("水位标定\t未设置标定水位真值(标定水位=0)，无法标定\r\n");
        { /* 固定故障码不含正常或命令切换，保留原故障发布和退出。 */ FaultManager_SetErrorState((uint32_t)MEASUREMENT_WATER_CALIBRATION_NOT_CONFIGURED, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__); return; }
    }

    g_measurement.device_status.device_state = STATE_CALIBRATE_WATERING;

    if (resume_follow != 0U)
    {
		(void)printf("水位标定\t当前处于水位跟随状态\t修正后继续跟随\r\n");
    }
    else
	{
		(void)printf("水位标定\t当前状态需要重新寻找水位\r\n");

		/* 先找并精确定位水位界面 */
		ret = SearchWaterLevel();
        if (ret == (uint32_t)STATE_SWITCH)
        {
            /* 新命令属于正常切换，立即退出标定，禁止继续修正和保存旧标定结果。 */
            return;
        }
		if (ret != (uint32_t)NO_ERROR) {
		    FaultManager_SetErrorState((uint32_t)ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
		    return;
		}
	}
    /*
     * SearchWaterLevel() 成功后：
     * - 探头在水位界面附近
     * - g_measurement.debug_data.cable_length 已更新
     */
    ret = CorrectWaterTankHeightProcess();
    if (ret == (uint32_t)STATE_SWITCH)
    {
        /* 新命令接管后不得继续跟随，也不得发布标定完成状态。 */
        return;
    }
    if (ret != (uint32_t)NO_ERROR) {
        FaultManager_SetErrorState((uint32_t)ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
        return;
    }

    if (resume_follow != 0U)
    {
        (void)printf("水位标定\t修正完成，恢复水位跟随\r\n");
        g_measurement.device_status.device_state = STATE_FOLLOW_WATERING;

        if (g_deviceParams.water_level_mode == 0U) {
            ret = FollowWaterLevel();
        } else {
            ret = FollowWaterLevel_fast();
        }
        if (ret == (uint32_t)STATE_SWITCH) {
            return;
        }
        if (ret != (uint32_t)NO_ERROR) {
            FaultManager_SetErrorState((uint32_t)ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
            return;
        }
        return;
    }

    g_measurement.device_status.device_state = STATE_CALIBRATE_WATER_OVER;

    return;
}
