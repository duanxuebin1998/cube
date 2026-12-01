/*
 * 文件职责：液位标定入口和设备参数持久化。
 * 本文件负责标定参数校验、位置刷新和保存，不实现液位搜索算法。
 * 结果发布和 AO 处理统一由 oil_level_runtime.c 提供，本文件不重复实现。
 */
#include "oil_level_internal.h"
#include "motor_ctrl.h"
#include "system_parameter.h"
#include <stdint.h>
#include <stdio.h>

/*
 * 用已知液位调整普通液位输出；在同一参数票内读取罐底坐标、校验和保存修正。
 * 刷新位置使用未加普通液位修正的探头坐标，重复标定不会累加修正量。
 */
uint32_t CorrectOilLevelProcess(void)
{
    const uint32_t requested_level = DeviceCommandArguments_Get(DEVICE_COMMAND_ARG_CALIBRATE_OIL_LEVEL);
    const SafetyOutputAccessLease mutation = DeviceParams_BeginMutation();
    if (mutation.result != SAFETY_OUTPUT_ACCESS_GRANTED) {
        (void)printf("液位修正\t参数写入登记未获准\t返回=%lu\r\n", (unsigned long)mutation.result);
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }

    MotorCtrl_RefreshPositionFromActiveSource();
    const int32_t position = g_measurement.debug_data.sensor_position;
    const uint32_t tank_height = g_deviceParams.tankHeight;
    uint32_t ret;
    if ((position < 0) || (g_measurement.debug_data.cable_length < 0) ||
        (tank_height == 0U) || ((uint32_t)position > tank_height) ||
        (requested_level > tank_height) || (requested_level > (uint32_t)INT32_MAX) ||
        (requested_level == UNVALID_LEVEL) || ((uint32_t)position == UNVALID_LEVEL)) {
        (void)printf("液位修正拒绝：探头位置=%ld | 输入=%lu | 液位罐高=%lu (0.1mm)\r\n",
            (long)position, (unsigned long)requested_level, (unsigned long)tank_height);
        ret = (uint32_t)PARAM_RANGE_ERROR;
    } else {
        const int32_t correction = (int32_t)requested_level - position;
        ret = DeviceCommandArguments_ClearIfUnchanged(DEVICE_COMMAND_ARG_CALIBRATE_OIL_LEVEL, mutation);
        if (ret == (uint32_t)NO_ERROR) {
            const uint32_t primask = __get_PRIMASK();
            __disable_irq();
            if (DeviceParams_IsMutationActive(mutation)) {
                g_deviceParams.oilLevelCorrection01mm = correction;
            } else {
                ret = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
            }
            __set_PRIMASK(primask);
        }
        if (ret == (uint32_t)NO_ERROR) {
            OilLevel_SyncCurrentPositionToResult("液位修正");
            ret = DeviceParams_SaveInMutation(mutation);
        }
    }

    if (DeviceParams_EndMutation(mutation) != SAFETY_OUTPUT_ACCESS_RELEASED) {
        (void)printf("液位修正\t参数事务归还未确认\r\n");
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    if (ret == (uint32_t)NO_ERROR) {
        (void)printf("液位修正\t参数提交完成 | 普通液位修正量=%ld (0.1mm)\r\n",
            (long)g_deviceParams.oilLevelCorrection01mm);
    }
    return ret;
}
