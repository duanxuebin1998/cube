/*
 * 文件职责：液位跟随入口和运行方式选择。
 * 本文件负责选择配置的算法族，不重复实现各算法的闭环细节。
 * 结果发布和 AO 处理统一由 oil_level_runtime.c 提供，本文件不重复实现。
 */
#include "oil_level_internal.h"
#include "oil_level_reference_refresh.h"
#include "abortable_delay.h"
#include "fault_manager.h"
#include "fault_recovery.h"
#include "system_parameter.h"
#include <math.h>
#include <stdint.h>
#include <stdio.h>

/**
 * @brief 液位跟随函数，用于持续监测并跟踪液位变化
 *
 * 该函数通过超声波频率信号实现液位的实时监测与跟随。当液位稳定时，电机保持静止；
 * 当检测到液位变动时，重新执行精确搜索并调整传感器位置，确保液位值准确更新。
 *
 * @return uint32_t 返回操作状态码：
 *             - NO_ERROR: 操作成功
 *             - 其他错误码: 具体错误状态
 *
 * @note 函数内部包含无限循环，持续监测液位状态，仅在发生错误时退出
 * @note 液位稳定判断基于频率波动阈值（oilLevelHysteresisThreshold）
 * @note 当液位过低进入盲区时，会调用 OilLevel_WaitForBlindZone 等待液位恢复
 */
static uint32_t FollowOilLevelConfigured(void) {
	uint32_t ret;
	/* 切换到跟随状态 */
	g_measurement.device_status.device_state = STATE_FLOWOIL;

	    OilLevelStrategySelection selection;

    OilLevelStrategy_Select(g_deviceParams.liquidLevelMeasurementMethod, &selection);
    /* 本文件提示输出仅供观察，不参与动作或故障判断。 */ (void)printf("液位跟随\t选择算法\t配置方法=%lu\t算法=%s\t固定频率=%u\r\n",
        (uint32_t)selection.raw_method,
        (selection.family == OIL_LEVEL_ALGORITHM_FREQUENCY_CLOSED_LOOP) ? "频率连续闭环" :
        ((selection.family == OIL_LEVEL_ALGORITHM_DENSITY_CLOSED_LOOP) ? "密度连续闭环" :
         ((selection.family == OIL_LEVEL_ALGORITHM_UNSUPPORTED) ? "预留未支持" : "频率步进")),
        (uint_fast32_t)selection.fixed_frequency_target);
    uint8_t qac_switch_result_ready = 0U;

    switch (selection.family) {
    case OIL_LEVEL_ALGORITHM_FREQUENCY_CLOSED_LOOP:
        if (selection.fixed_frequency_target != 0U) {
            ret = FrequencyLevel_RunFixedClosedLoop((uint32_t)OIL_LEVEL_CLOSED_LOOP_FOLLOW);
            qac_switch_result_ready = 1U;
            break;
        }
        ret = FrequencyLevel_RunClosedLoop((uint32_t)OIL_LEVEL_CLOSED_LOOP_FOLLOW);
        qac_switch_result_ready = 1U;
        break;
    case OIL_LEVEL_ALGORITHM_DENSITY_CLOSED_LOOP:
        ret = DensityLevel_RunClosedLoop((uint32_t)OIL_LEVEL_CLOSED_LOOP_FOLLOW);
        qac_switch_result_ready = 1U;
        break;
    case OIL_LEVEL_ALGORITHM_UNSUPPORTED:
        (void)printf("液位跟随\t方式3为超声预留\r\n");
        ret = (uint32_t)PARAM_FEATURE_UNSUPPORTED;
        qac_switch_result_ready = 1U;
        break;
    default: /* No action. */
        break;
    }
    if (qac_switch_result_ready != 0U) {
        return ret;
    }

	/* 液位跟随主循环 */

	while (1) {
		(void)printf("液位跟随\t");
		ret = OilLevelReferenceRefresh_Poll(false);
		if (ret != (uint32_t)NO_ERROR) { return ret; }

		/* 获取当前频率 */
		ret = OilLevel_ReadValidatedFrequency(&g_measurement.oil_measurement.current_frequency);
		CHECK_ERROR(ret);  /* 检查开启液位模式是否成功 */
		/* 稳定性判断（频率波动在阈值内） */
		if (fabs(OilLevel_GetFrequencyDifference()) < (double_t)FrequencyLevel_GetCompatThresholdHz(g_deviceParams.oilLevelHysteresisThreshold)) {
			ret = OilLevelReferenceRefresh_Poll(g_measurement.oil_measurement.liquid_stable != 0U);
			if (ret != (uint32_t)NO_ERROR) { return ret; }
			/* 液位稳定时电机不动作，直接打印寄存器中保存的液位值 */
			(void)printf("液位稳定,电机不动作\t");
			(void)printf("液位跟随\t液位值为%ld (0.1mm)", g_measurement.oil_measurement.oil_level);
			ret = AbortableDelay_CommandSwitch(3000U, 100U);
			CHECK_COMMAND_SWITCH(ret);
		} else {
			/* 检测到液位变动，先按滞后时间确认，避免瞬时波动触发重找。 */
			(void)printf("识别到液位变动\t");
			if (OilLevel_ConfirmFollowDeviation(&ret) == 0U) {
				CHECK_COMMAND_SWITCH(ret);
				CHECK_ERROR(ret);
				continue;
			}
			/* 0/1跟随重找期间保持跟随态，按设计允许中间液位继续发布到 AO 和继电器。 */
			ret = (uint32_t)SearchOilPrecise(100.0f);
			if (ret != (uint32_t)NO_ERROR) {
				return OilLevel_StopBeforeReturn((uint32_t)ret, "液位流程故障");
			} else {
				ret = OilLevel_UpdatePositionAndCheckBounds();
				if (ret == (uint32_t)MEASUREMENT_OILLEVEL_LOW) {
					/* 处理盲区状态 */
					ret = OilLevel_WaitForBlindZone();
					CHECK_COMMAND_SWITCH(ret);
					CHECK_ERROR(ret);
				} else {
					CHECK_ERROR(ret);
				}
			}
		}
		FaultRecovery_ConfirmCommandRunning(g_measurement.device_status.current_command);
		if (g_measurement.device_status.error_code != (uint32_t)NO_ERROR) {
			/* 异步保护已经接管错误码，仍需统一停机并使本轮 AO 样本失效。 */
			return OilLevel_StopBeforeReturn(g_measurement.device_status.error_code,
			                                 "异步故障接管");
		}
	}
}

/* 所有方法共用刷新生命周期；任何返回都解除保持并丢弃本轮候选，取消不累计失败。 */
uint32_t FollowOilLevel(void)
{
    uint32_t ret;
    OilLevelReferenceRefresh_EnterFollow();
    ret = FollowOilLevelConfigured();
    ret = OilLevelReferenceRefresh_LeaveFollow(ret);
    (void)printf("液位跟随\t本轮跟随退出\t原因=%s\t返回=0x%08lX\r\n",
        (ret == (uint32_t)STATE_SWITCH) ? "命令切换" : ((ret == (uint32_t)NO_ERROR) ? "正常结束" : "故障返回"),
        (uint32_t)ret);
    return ret;
}
