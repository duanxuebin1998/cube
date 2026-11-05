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

/**
 * @brief 根据当前尺带长度和校准命令更新罐高。
 *
 * @details 校验候选罐高后同步 AO、当前位置和持久化参数；测量运动由液位搜索流程负责。
 *
 * @note 命令快照无效或候选罐高越界时不写入设备参数。
 */

uint32_t CorrectOilLevelProcess(void) {
    SafetyOutputAccessLease mutation;
    uint32_t ret = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    uint32_t release_error = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    /* 本文件提示输出仅供观察，不参与动作或故障判断。 */ (void)printf("液位流程\t开始标定液位\r\n");
    int64_t tank_height = (int64_t)g_measurement.debug_data.cable_length +
                          (int64_t)DeviceCommandArguments_Get(DEVICE_COMMAND_ARG_CALIBRATE_OIL_LEVEL);

    if (tank_height < 0) {
        (void)printf("液位流程\t修正后罐高非法：%ld(0.1mm)，取消修正，保留原罐高和修正参数\r\n",
               (int32_t)tank_height);
        return (uint32_t)NO_ERROR;
    }
    if (tank_height > (int64_t)UINT32_MAX) {
        /* 保留原拒绝出口，记录超出量，避免把越界罐高打印为负值。 */
        const int64_t excess_height = tank_height - (int64_t)UINT32_MAX;
        (void)printf("液位流程\t修正后罐高超上限：超出%lu(0.1mm)，取消修正，保留原罐高和修正参数\r\n",
               (uint32_t)excess_height);
        return (uint32_t)NO_ERROR;
    }
    /* 有限写回前登记，搜索运动不占用参数事务。 */
    mutation = DeviceParams_BeginMutation();
    if (mutation.result != SAFETY_OUTPUT_ACCESS_GRANTED) {
        (void)printf("液位标定\t参数写入登记未获准\t返回=%lu\r\n", (uint32_t)mutation.result);
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    g_deviceParams.tankHeight = (uint32_t)tank_height;
    /* 只在前一步成功时推进提交；所有已登记路径仍在下方归还一次。 */
    if (normalize_ao_params_after_write(mutation) < 0) {
        (void)printf("液位标定\t模拟量量程同步未完成，终止本次提交\r\n");
    } else {
        ret = DeviceCommandArguments_ClearIfUnchanged(DEVICE_COMMAND_ARG_CALIBRATE_OIL_LEVEL, mutation);
        if (ret != (uint32_t)NO_ERROR) {
            (void)printf("液位标定\t标定命令参数清理未完成\t返回=0x%08lX\r\n", (uint32_t)ret);
            /* 保留原清理失败码；保存阶段仍沿用事务归还失败优先。 */
            release_error = ret;
        } else { /* 未被后续写入时清零 */
            MotorCtrl_RefreshPositionFromActiveSource();
            OilLevel_SyncCurrentPositionToResult("液位修正");
            ret = DeviceParams_SaveInMutation(mutation);
            if (ret != (uint32_t)NO_ERROR) {
                (void)printf("液位标定\t参数保存调用未完成\t返回=0x%08lX\r\n", (uint32_t)ret);
            }
        }
    }
    if (DeviceParams_EndMutation(mutation) != SAFETY_OUTPUT_ACCESS_RELEASED) {
        (void)printf("液位标定\t参数事务归还未确认，不报告标定完成\r\n");
        return release_error;
    }
    if (ret != (uint32_t)NO_ERROR) { return ret; }
    (void)printf("液位流程\t标定完成，罐高设置为：%lu(0.1mm)\r\n", (uint32_t)g_deviceParams.tankHeight);
    return (uint32_t)NO_ERROR;
}
