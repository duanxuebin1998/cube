/*
 * 文件职责：液位搜索总入口和测量方式分流。
 * 本文件负责搜索流程编排，不重复实现结果字段和 AO 发布。
 * 结果发布和 AO 处理统一由 oil_level_runtime.c 提供，本文件不重复实现。
 */
#include "oil_level_internal.h"
#include "error_log.h"
#include "fault_manager.h"
#include "measure_zero.h"
#include "motor_ctrl.h"
#include "sensor_service.h"
#include "stm32f4xx_hal.h"
#include "system_parameter.h"
#include "weight.h"
#include <stdint.h>
#include <stdio.h>
#include "conditional_logic.h"

/**
 * @brief 搜索并跟随液位
 *
 * 该函数执行液位测量的完整流程，包括回零点检查、液位搜索和液位跟随。
 * 首先检查设备是否需要回零点，如需要则先执行回零点操作。
 * 然后进行液位搜索，最多尝试3次。搜索成功后，根据设备状态执行液位位置修正。
 * 最后进入液位跟随状态，同样最多尝试3次，完成液位的持续跟踪。
 *
 * @return uint32_t 返回状态码：
 *                  - NO_ERROR: 操作成功完成
 *                  - 其他错误码: 操作失败，具体错误码由 SearchZero、SearchOilLevel 或 FollowOilLevel 返回
 *
 * @note 函数执行流程：
 *       1. 检查并执行回零点操作（如果设备需要）
 *       2. 搜索液位（最多3次尝试）
 *       3. 修正液位位置（如果处于校准状态）
 *       4. 跟随液位（最多3次尝试）
 *
 * @note 每次失败后会延迟1秒后重试，如果检测到状态切换（STATE_SWITCH）则中止当前步骤
 */
uint32_t SearchAndFollowOilLevel(void) {
	uint32_t ret;
	uint8_t try_times;
	/* 本文件提示输出仅供观察，不参与动作或故障判断。 */ (void)printf("液位测量\t开始\r\n");
	/* 设备标记需要回零且启用了故障自动回零时，必须先重建零点基准，再开始液位搜索和跟随。 */
	if (((
         (g_measurement.device_status.zero_point_status == 1U)) ? ((
         (g_deviceParams.error_auto_back_zero==1U)) ? 1 : 0) : 0)){
		(void)printf("液位测量\t设备需要回零点\r\n");
		ret = (uint32_t)SearchZero();  /* 如果设备需要回零点，先执行回零点测量 */
		CHECK_ERROR(ret);  /* 检查回零点是否成功 */
		(void)printf("液位测量\t回零点完成\r\n");
	}
	(void)printf("液位测量\t初始扭力：%d\r\n", weight_parament.stable_weight);
	/* ************** 步骤 1: 搜索液位 ************** */
	try_times = 0;
	while (try_times < 3U) {
		try_times++;

		ret = SearchOilLevel();

		if (ret == (uint32_t)NO_ERROR) {
			if (try_times > 1U) {
				ErrorLog_Recover(ERROR_LOG_MODULE_MEASURE,
				                 ERROR_LOG_OP_SEARCH_OIL_LEVEL,
				                 ERROR_LOG_REASON_RECOVER_OK,
				                 try_times,
				                 3U);
			}
			break;
		} else if (ret == (uint32_t)STATE_SWITCH) {
			/* 命令切换是正常打断，直接向上透传，不参与故障重试。 */
			(void)printf("液位搜索与跟随\t命令切换，结束当前阶段\r\n");
			return (uint32_t)STATE_SWITCH;
		} else {
			ErrorLog_Retry(ERROR_LOG_MODULE_MEASURE,
			               ERROR_LOG_OP_SEARCH_OIL_LEVEL,
			               ERROR_LOG_REASON_SEARCH_FAIL,
			               try_times,
			               3U,
			               ret);
			(void)MotorCtrl_SlowStop();
			HAL_Delay(1000);
		}
	}
	if (ret != (uint32_t)NO_ERROR) {
		return (uint32_t)FaultManager_HandleCheckError((uint32_t)ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
	}
	/* 修正液位位置 */
	if (g_measurement.device_status.device_state == STATE_CALIBRATIONOILING) {
		ret = CorrectOilLevelProcess();
		CHECK_ERROR(ret);
	}
	/* ************** 步骤 2: 跟随液位 ************** */
	g_measurement.device_status.device_state = STATE_FLOWOIL; /* 切换到液位跟随状态 */
	try_times = 0;
	while (try_times < 3U) {
		try_times++;

		ret = FollowOilLevel();

		if (ret == (uint32_t)NO_ERROR) {
			if (try_times > 1U) {
				ErrorLog_Recover(ERROR_LOG_MODULE_MEASURE,
				                 ERROR_LOG_OP_FOLLOW_OIL_LEVEL,
				                 ERROR_LOG_REASON_RECOVER_OK,
				                 try_times,
				                 3U);
			}
			break;
		} else if (ret == (uint32_t)STATE_SWITCH) {
			/* 命令切换是正常打断，直接向上透传，不参与故障重试。 */
			(void)printf("液位搜索与跟随\t命令切换，结束当前阶段\r\n");
			return (uint32_t)STATE_SWITCH;
		} else {
			ErrorLog_Retry(ERROR_LOG_MODULE_MEASURE,
			               ERROR_LOG_OP_FOLLOW_OIL_LEVEL,
			               ERROR_LOG_REASON_FOLLOW_FAIL,
			               try_times,
			               3U,
			               ret);
			HAL_Delay(1000);
		}
	}
	if (ret != (uint32_t)NO_ERROR) {
		return (uint32_t)FaultManager_HandleCheckError((uint32_t)ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
	}

	(void)printf("液位流程\t全部完成\r\n");
	return (uint32_t)NO_ERROR;
}

/**
 * @brief 清理单次找液位开始前的命中和稳定状态。
 *
 * @details 调用场景：SearchOilLevel() 的方法 0/1/4/未知路径，以及方法 5 直接闭环入口。
 * @note 关键约束：只清运行态标志和故障缓存，不修改目标频率和测量方法。
 */
uint32_t OilLevel_ResetSearchRuntimeState(void)
{
    OilLevelRuntime_ClearStableState();
    return fault_info_init();
}

/**
 * @brief 处理不需要空气/油中粗找的直接找液位方式。
 *
 * @details 调用场景：SearchOilLevel() 入口按测量方法分流方法 2、3、5 时调用。
 * @note 关键约束：方法 5 保持固定频率速度闭环，方法 0/1/4 继续交给后续粗找和精找。
 *
 * @param handled 用于返回当前液位查找方式是否已由直接查找分支处理。
 * @return SYSTEM_CALL_CONDITION_ERROR 表示当前系统状态不允许执行；NO_ERROR 表示操作成功。
 */
static uint32_t OilLevel_TryRunDirectSearchMethod(uint8_t *handled)
{
    OilLevelStrategySelection selection;

    if (handled == NULL) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }

    OilLevelStrategy_Select(g_deviceParams.liquidLevelMeasurementMethod, &selection);
    *handled = selection.direct_search;
    if (selection.direct_search == 0U) {
        return (uint32_t)NO_ERROR;
    }

    uint32_t qac_switch_result;

    switch (selection.family) {
    case OIL_LEVEL_ALGORITHM_DENSITY_CLOSED_LOOP:
        g_measurement.device_status.device_state = STATE_FINDOIL;
        qac_switch_result = DensityLevel_RunClosedLoop((uint32_t)OIL_LEVEL_CLOSED_LOOP_SEARCH);
        break;
    case OIL_LEVEL_ALGORITHM_UNSUPPORTED:
        (void)printf("液位测量\t方式3为超声预留\r\n");
        qac_switch_result = (uint32_t)PARAM_FEATURE_UNSUPPORTED;
        break;
    case OIL_LEVEL_ALGORITHM_FREQUENCY_CLOSED_LOOP:
        if (selection.fixed_frequency_target == 0U) {
            qac_switch_result = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
            break;
        }
        g_measurement.device_status.device_state = STATE_FINDOIL;
        uint32_t reset_ret = OilLevel_ResetSearchRuntimeState();
        if (reset_ret != (uint32_t)NO_ERROR) {
            qac_switch_result = reset_ret;
            break;
        }
        qac_switch_result = FrequencyLevel_RunFixedClosedLoop((uint32_t)OIL_LEVEL_CLOSED_LOOP_SEARCH);
        break;
    default:
        *handled = 0U;
        qac_switch_result = (uint32_t)NO_ERROR;
        break;
    }
    return qac_switch_result;
}

/**
 * @brief 按既有重试策略启用液位模式。
 *
 * @details 调用场景：SearchOilLevel() 中方法 0/1/4/未知路径进入频率粗找前调用。
 * @note 关键约束：命令切换直接透传；普通错误在本函数内按 CHECK_ERROR 统一出口处理。
 *
 * @return NO_ERROR 表示液位模式在允许次数内启用成功；STATE_SWITCH 表示重试等待被新命令打断，重试耗尽时返回最后一次模式切换或传感器通信错误。
 */
static uint32_t OilLevel_EnableLevelModeWithRetry(void)
{
    uint32_t ret = (uint32_t)MEASUREMENT_OILLEVEL_NOTFOUND;
    int_fast32_t mode_try_times = 0;

    while (mode_try_times < 3) {
        mode_try_times++;

        ret = SensorService_EnableLevelMode();
        if (ret == (uint32_t)NO_ERROR) {
            if (mode_try_times > 1) {
                ErrorLog_Recover(ERROR_LOG_MODULE_SENSOR,
                                 ERROR_LOG_OP_ENABLE_LEVEL_MODE,
                                 ERROR_LOG_REASON_RECOVER_OK,
                                 (uint32_t)mode_try_times,
                                 3U);
            }
            break;
        } else if (ret == (uint32_t)STATE_SWITCH) {
            /* 命令切换是正常打断，直接向上透传，不参与故障重试。 */
            return (uint32_t)STATE_SWITCH;
        } else {
            ErrorLog_Retry(ERROR_LOG_MODULE_SENSOR,
                           ERROR_LOG_OP_ENABLE_LEVEL_MODE,
                           ERROR_LOG_REASON_MODE_FAIL,
                           (uint32_t)mode_try_times,
                           3U,
                           ret);
            HAL_Delay(500);
        }
    }

    if (ret != (uint32_t)NO_ERROR) {
        return (uint32_t)FaultManager_HandleCheckError((uint32_t)ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
    }

    return (uint32_t)NO_ERROR;
}

/**
 * @brief 完成方法 0/1/4/未知路径共用的空气/油中端点粗找。
 *
 * @details 调用场景：SearchOilLevel() 启用液位模式成功后调用。
 * @note 关键约束：入口读频率失败最多重试 3 次；运动安全错误和端点搜索错误保持原有 CHECK_ERROR 出口。
 *
 * @return NO_ERROR 表示空气端和油中端的粗找频率均已确认；STATE_SWITCH 表示用户命令切换，其他传感器、运动或边界错误由粗找检查宏原样返回。
 */
static uint32_t OilLevel_RunFrequencyCoarseSearch(void)
{
    uint32_t ret;
    uint8_t coarse_found = 0U;
    int_fast32_t coarse_try_times = 0;

    while ((coarse_try_times < 3) && (coarse_found == 0U)) {
        coarse_try_times++;
        ret = fault_info_init();
        if (ret != (uint32_t)NO_ERROR) {
            return ret;
        }
        ret = OilLevel_ReadAverageFrequency(&g_measurement.oil_measurement.current_frequency);
        if (ret == (uint32_t)STATE_SWITCH) {
            /* 命令切换是正常打断，直接向上透传，不参与故障重试。 */
            return (uint32_t)STATE_SWITCH;
        }
        if (ret != (uint32_t)NO_ERROR) {
            ErrorLog_Retry(ERROR_LOG_MODULE_SENSOR,
                           ERROR_LOG_OP_READ_LEVEL_FREQ,
                           ErrorLog_GetReasonByCode(ret),
                           (uint32_t)coarse_try_times,
                           3U,
                           ret);
            HAL_Delay(500);
            continue;
        }
        if (OilLevel_IsCurrentFrequencyInOil() != 0U) {
            /* 当前传感器在盲区以上 100mm 时，先下行确保传感器完全在油中。 */
            const int32_t sensor_position = g_measurement.debug_data.sensor_position;
            const uint32_t blind_zone = g_deviceParams.blindZone;
            if ((int64_t)sensor_position > ((int64_t)blind_zone + 1000LL)) {
                ret = MotorCtrl_MoveAndWait(100.0f, MOTOR_DIRECTION_DOWN, MotorCtrl_GetDefaultSpeedX100());
                CHECK_ERROR(ret);
            }

            ret = OilLevel_ReadAverageFrequencyWithRetry(&g_measurement.oil_measurement.oil_frequency, "油中端点");
            CHECK_ERROR(ret);
            (void)printf("液位测量\t油中频率：%ld\r\n", g_measurement.oil_measurement.oil_frequency);

            (void)printf("液位测量\t传感器已在液位中，向上寻找空气\r\n");
            ret = (uint32_t)SearchAir();
            CHECK_ERROR(ret);
            coarse_found = 1U;
        } else if (OilLevel_IsCurrentFrequencyInAir() != 0U) {
            (void)printf("液位测量\t传感器在空气中，向下寻找液位\r\n");
            ret = (uint32_t)SearchOil();
            CHECK_ERROR(ret);
            coarse_found = 1U;
        } else { /* No action. */ }
    }

    /* 最后一轮读取失败时保留传感器错误；读取成功但无法分类时返回未找到。 */
    if (coarse_found == 0U) {
        if (ret != (uint32_t)NO_ERROR) {
            /* 外层已确认同一错误码非零，直接保留原故障处理和返回类型。 */
            return (uint32_t)FaultManager_HandleReturnError(
                (uint32_t)ret,
                GetShortFilename(__FILE__),
                (uint32_t)__LINE__,
                __func__);
        }
        /* 固定故障码非零，直接执行原返回出口。 */ return (uint32_t)FaultManager_HandleReturnError((uint32_t)MEASUREMENT_OILLEVEL_NOTFOUND, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
    }
    if (coarse_try_times > 1) {
        ErrorLog_Recover(ERROR_LOG_MODULE_MEASURE,
                         ERROR_LOG_OP_SEARCH_OIL_LEVEL,
                         ERROR_LOG_REASON_RECOVER_OK,
                         (uint32_t)coarse_try_times,
                         3U);
    }
    (void)printf("液位测量\t粗找液位完成\r\n");

    return (uint32_t)NO_ERROR;
}

/**
 * @brief 根据测量方法解析本次找液位目标频率。
 *
 * @details 调用场景：SearchOilLevel() 粗找空气/油中端点完成后调用。
 * @note 关键约束：方法 0/4 使用端点中点；方法 1 保持固定目标但仍走步进精找。
 */
static void OilLevel_ResolveSearchTargetFrequency(void)
{
    switch (g_deviceParams.liquidLevelMeasurementMethod) {
    /* 与无符号控制值保持原有数值匹配。 */ case (uint32_t)OIL_LEVEL_METHOD_RELATIVE_FREQ:
    case (uint32_t)OIL_LEVEL_METHOD_CONTINUOUS_RELATIVE_FREQ: {
        const uint32_t air_frequency =
            g_measurement.oil_measurement.air_frequency;
        const uint32_t oil_frequency =
            g_measurement.oil_measurement.oil_frequency;
        g_measurement.oil_measurement.follow_frequency =
            (air_frequency + oil_frequency) / 2U;
        break;
    }
    case (uint32_t)OIL_LEVEL_METHOD_FIXED_FREQ:
        /* 方法1固定频率步进法：目标固定，但仍使用 SearchOilPrecise 步进精找。 */
        g_measurement.oil_measurement.follow_frequency = g_deviceParams.oilLevelFrequency;
        break;
    default:
        g_measurement.oil_measurement.follow_frequency = g_deviceParams.oilLevelFrequency;
        break;
    }
    (void)printf("液位查找\t目标频率：%lu Hz\r\n",
           (uint32_t)g_measurement.oil_measurement.follow_frequency);
}

/**
 * @brief 按解析后的目标执行精找或相对频率速度闭环搜索。
 *
 * @details 调用场景：SearchOilLevel() 目标频率确定后调用。
 * @note 关键约束：方法 4 的闭环函数会自行记录结果；方法 0/1 继续使用 SearchOilPrecise 离散步进。
 *
 * @param result_recorded 用于返回本轮液位查找结果是否已写入测量状态。
 * @return NO_ERROR 表示选定的步进精找或频率闭环搜索完成；STATE_SWITCH 表示新命令打断，其他值为目标频率、传感器读取、位置边界或电机运动错误。
 */
static uint32_t OilLevel_RunResolvedSearchMethod(uint8_t *result_recorded)
{
    uint32_t ret;

    if (result_recorded == NULL) {
        /* 固定故障码非零，直接执行原返回出口。 */ return (uint32_t)FaultManager_HandleReturnError((uint32_t)SYSTEM_CALL_CONDITION_ERROR, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
    }
    *result_recorded = 0U;

    switch (g_deviceParams.liquidLevelMeasurementMethod) {
    case (uint32_t)OIL_LEVEL_METHOD_CONTINUOUS_RELATIVE_FREQ:
        ret = FrequencyLevel_RunClosedLoop((uint32_t)OIL_LEVEL_CLOSED_LOOP_SEARCH);
        if (ret != (uint32_t)NO_ERROR) {
            return (uint32_t)FaultManager_HandleCheckError((uint32_t)ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
        }
        *result_recorded = 1U;
        break;
    case (uint32_t)OIL_LEVEL_METHOD_RELATIVE_FREQ:
    case (uint32_t)OIL_LEVEL_METHOD_FIXED_FREQ:
    default:
        ret = (uint32_t)SearchOilPrecise(100.0f);
        /* 方法0/1为旧步进频率方式，保留 SearchOilPrecise 离散步进路径。 */
        if (ret != (uint32_t)NO_ERROR) {
            return (uint32_t)FaultManager_HandleCheckError((uint32_t)ret, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
        }
        break;
    }

    return (uint32_t)NO_ERROR;
}

/**
 * @brief 提交传统步进找液位流程找到的最终位置。
 *
 * @details 共享运行时服务统一更新测量结果、密度
 * 缓存、SI 标志和 AO 样本；找液位专用诊断信息
 * 保留在本模块中，使本模块只负责找液位过程的日志输出。
 *
 * @return 始终返回 NO_ERROR；AO 刷新失败由运行时服务记录，
 *         不改变原有找液位流程的返回约定。
 */
static uint32_t OilLevel_RecordSearchResult(void)
{
    /* 找液位流程已经到达稳定位置。 */
    OilLevelRuntime_CommitLevel(g_measurement.debug_data.sensor_position, "液位测量");
    (void)printf("液位测量\t液位：%lu(0.1mm)\r\n",
           (uint32_t)g_measurement.oil_measurement.oil_level);

    return (uint32_t)NO_ERROR;
}
/**
 * @brief 搜索液位高度
 *
 * 该函数通过粗找和精找两个阶段完成液位高度的测量。粗找阶段判断传感器当前状态（在油中或在空气中），
 * 并执行相应的搜索操作；精找阶段根据设定的目标频率进行精确液位定位。
 *
 * @return uint32_t 返回状态码：
 *                  - NO_ERROR: 液位测量成功
 *                  - MEASUREMENT_WEIGHT_DOWN_FAIL: 粗找液位失败（超过最大尝试次数）
 *                  - 其他错误码: 具体错误状态
 *
 * @note 函数执行流程：
 *       1. 方法 2/3/5 先直接分流：密度速度闭环、超声预留、固定频率速度闭环
 *       2. 方法 0/1/4/未知配置复位运行态并启用液位模式
 *       3. 粗找阶段：判断传感器在油中或空气中，执行 SearchAir() 或 SearchOil()
 *       4. 解析目标频率：相对法取端点中点，固定频率步进法取参数频率
 *       5. 执行搜索：方法 4 走频率速度闭环，方法 0/1 走 SearchOilPrecise() 离散步进
 *       6. 步进路径记录最终液位位置；速度闭环路径由闭环函数记录结果
 *
 * @note 依赖函数：
 *       - OilLevel_TryRunDirectSearchMethod(): 处理方法 2/3/5 直接入口
 *       - OilLevel_EnableLevelModeWithRetry(): 启用液位模式并保留重试
 *       - OilLevel_RunFrequencyCoarseSearch(): 执行空气/油中端点粗找
 *       - OilLevel_ResolveSearchTargetFrequency(): 解析本次目标频率
 *       - OilLevel_RunResolvedSearchMethod(): 执行步进精找或方法 4 速度闭环
 *       - OilLevel_RecordSearchResult(): 记录步进精找成功结果
 */
uint32_t SearchOilLevel(void)
{
    uint32_t ret;
    uint8_t direct_handled = 0U;
    uint8_t result_recorded = 0U;

    const uint32_t measurement_method =
        g_deviceParams.liquidLevelMeasurementMethod;
    const int32_t sensor_position = g_measurement.debug_data.sensor_position;
    (void)printf("液位搜索\t开始本轮定位\t配置方法=%lu\t当前位置=%ld(0.1mm)\r\n",
        measurement_method, sensor_position);
    /* 新一轮搜索开始即失效旧液位，只有成功记录结果后才重新发布。 */
    OilLevelRuntime_InvalidateLevelSample();
    ret = OilLevel_TryRunDirectSearchMethod(&direct_handled);
    if ((ret != (uint32_t)NO_ERROR) || (direct_handled != 0U)) {
        if (ret != (uint32_t)NO_ERROR) {
            (void)printf("业务流程返回\t阶段：液位直接闭环定位\t性质：%s\t返回：0x%08lX\t错误名：%s\t后续：退出本子流程，返回上层命令流程\t位置：%s:%u\r\n",
                (ret == (uint32_t)STATE_SWITCH) ? "命令切换或取消" : "故障", (uint32_t)ret, ErrorLog_GetCodeName(ret), __func__, (uint_fast32_t)__LINE__);
        }
        return ret;
    }

    ret = OilLevel_ResetSearchRuntimeState();
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }

    ret = OilLevel_EnableLevelModeWithRetry();
    if (ret != (uint32_t)NO_ERROR) {
        (void)printf("业务流程返回\t阶段：切换液位模式\t性质：%s\t返回：0x%08lX\t错误名：%s\t后续：退出本子流程，返回上层命令流程\t位置：%s:%u\r\n",
            (ret == (uint32_t)STATE_SWITCH) ? "命令切换或取消" : "故障", (uint32_t)ret, ErrorLog_GetCodeName(ret), __func__, (uint_fast32_t)__LINE__);
        return ret;
    }

    ret = OilLevel_RunFrequencyCoarseSearch();
    if (ret != (uint32_t)NO_ERROR) {
        (void)printf("业务流程返回\t阶段：液位频率粗找\t性质：%s\t返回：0x%08lX\t错误名：%s\t后续：退出本子流程，返回上层命令流程\t位置：%s:%u\r\n",
            (ret == (uint32_t)STATE_SWITCH) ? "命令切换或取消" : "故障", (uint32_t)ret, ErrorLog_GetCodeName(ret), __func__, (uint_fast32_t)__LINE__);
        return ret;
    }

    OilLevel_ResolveSearchTargetFrequency();

    ret = OilLevel_RunResolvedSearchMethod(&result_recorded);
    if (ret != (uint32_t)NO_ERROR) {
        (void)printf("业务流程返回\t阶段：液位精找或闭环方法\t性质：%s\t返回：0x%08lX\t错误名：%s\t后续：退出本子流程，返回上层命令流程\t位置：%s:%u\r\n",
            (ret == (uint32_t)STATE_SWITCH) ? "命令切换或取消" : "故障", (uint32_t)ret, ErrorLog_GetCodeName(ret), __func__, (uint_fast32_t)__LINE__);
        return ret;
    }
    if (result_recorded != 0U) {
        return (uint32_t)NO_ERROR;
    }

    return OilLevel_RecordSearchResult();
}
