/*
 * 模块职责：执行DM4-V4的8字节读写事务、模式切换和密度模式功能开关。
 * 半双工约束：任意V4事务退出后至少等待30ms才发送下一请求；主动帧结束后
 * 还需至少等待15ms才可发送切换指令。过晚则放弃当前窗口，等待下一主动帧重新计时。
 * 停流事务中若主动帧抢占，必须先保存该帧再重试。
 * 重试边界：只有读操作和明确值写入可按幂等策略重试，L/C翻转命令不得盲目重发。
 */
#include "../../../../Utilities/cube_register_access.h"
#include "multiparam_v4_internal.h"

#include "error_log.h"
#include "main.h"
#include "my_crc.h"
#include "sensor_transport_config.h"
#include "sensor_uart6_owner.h"
#include "system_parameter.h"
#include "usart.h"

#include <math.h>
#include <stdio.h>
#include <string.h>

static uint32_t s_last_v4_transaction_end_tick = 0U;
static uint8_t s_last_v4_transaction_end_valid = 0U;
#if (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
static multiparam_v4_engineering_wait_service_t s_engineering_wait_service;
static void *s_engineering_wait_context;
static uint32_t s_engineering_wait_error;
/* 仅专用停流调用的动态范围持有真实交接核验器，不是普通事务的通用越权开关。 */
static multiparam_v4_engineering_wait_service_t s_engineering_handover_check;
static void *s_engineering_handover_context;
/* 仅退出恢复期间绑定同一恢复票的逐次核验器，与进入停流互斥。 */
static multiparam_v4_engineering_wait_service_t s_engineering_restore_check;
static void *s_engineering_restore_context;
/* 仅Debug线程绑定有界等待维护回调，不授串口或动作权。 */
uint8_t MULTIPARAM_V4_SetEngineeringWaitService(
    multiparam_v4_engineering_wait_service_t service, void *context)
{
    if ((service == NULL) || (context == NULL) || (__get_IPSR() != 0U) ||
        ((__get_PRIMASK() | __get_BASEPRI() | __get_FAULTMASK()) != 0U) ||
        ((s_engineering_wait_service != NULL) &&
         ((s_engineering_wait_service != service) || (s_engineering_wait_context != context)))) {
        return 0U;
    }
    s_engineering_wait_service = service; s_engineering_wait_context = context;
    return 1U;
}
#endif

/* 原有界等待间服务既有义务，避免重入且不改变协议响应判定。 */
#if (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
static uint32_t MULTIPARAM_V4_ServiceEngineeringWait(void)
{
    if (s_engineering_wait_error != NO_ERROR) { return s_engineering_wait_error; }
    if (s_engineering_handover_check != NULL) {
        const uint32_t authority = s_engineering_handover_check(s_engineering_handover_context);
        if (authority != NO_ERROR) {
            s_engineering_wait_error = authority;
            (void)HAL_UART_DMAStop(&huart6);
            return authority;
        }
    }
    if (s_engineering_restore_check != NULL) {
        const uint32_t authority = s_engineering_restore_check(s_engineering_restore_context);
        if (authority != NO_ERROR) {
            s_engineering_wait_error = authority;
            (void)HAL_UART_DMAStop(&huart6);
            return authority;
        }
    }
    if (s_engineering_wait_service != NULL) {
        uint32_t result = s_engineering_wait_service(s_engineering_wait_context);
        if (result != NO_ERROR) {
            s_engineering_wait_error = result;
            (void)HAL_UART_DMAStop(&huart6);
            return result;
        }
    }
    return (uint32_t)NO_ERROR;
}
#endif

#if (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
/* 原普通事务切换保持；真实恢复窗口内的必要收尾逐次核原恢复资格，而非借已关闭普通准入运行。 */
static uint8_t MULTIPARAM_V4_OrdinarySwitchRequested(void)
{
    if (s_engineering_restore_check != NULL) {
        return (uint8_t)(MULTIPARAM_V4_ServiceEngineeringWait() != NO_ERROR);
    }
    return (uint8_t)HasEffectiveCommandSwitchRequest();
}
#else
/* 非Debug仍直接使用原普通命令切换入口。 */
#define MULTIPARAM_V4_OrdinarySwitchRequested HasEffectiveCommandSwitchRequest
#endif

/*
 * 函数用途：判断上一笔V4事务结束后是否已满足最小帧间隔。
 * 调用场景：普通交互发送前的等待以及主动转交互安全窗口判定。
 * 关键约束：首笔事务直接允许；时间差使用无符号减法以兼容滴答回绕。
 */
static uint8_t MULTIPARAM_V4_IsInterFrameGapElapsed(void)
{
    if (s_last_v4_transaction_end_valid == 0U) {
        return 1U;
    }
    return ((HAL_GetTick() - s_last_v4_transaction_end_tick) >=
            MULTIPARAM_V4_INTER_FRAME_GAP_MS) ? 1U : 0U;
}

/*
 * 函数用途：在下一笔V4请求前等待最小帧间隔。
 * 调用场景：所有普通V4交互事务申请UART6所有权之前。
 * 关键约束：只能在线程态调用；允许命令切换的调用可在等待期间退出。
 */
static uint32_t MULTIPARAM_V4_WaitInterFrameGap(uint8_t check_command_switch)
{
    while (MULTIPARAM_V4_IsInterFrameGapElapsed() == 0U) {
        if (check_command_switch != 0U) {
            if (MULTIPARAM_V4_OrdinarySwitchRequested()) {
                return (uint32_t)STATE_SWITCH;
            }
        }
#if (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
        if (MULTIPARAM_V4_ServiceEngineeringWait() != (uint32_t)NO_ERROR) {
            return (uint32_t)SENSOR_MODE_NOT_READY;
        }
#endif
        HAL_Delay(1U);
    }
    return (uint32_t)NO_ERROR;
}

/*
 * 函数用途：记录本笔V4事务退出的时刻。
 * 调用场景：普通交互事务和停止主动上报事务返回后。
 * 关键约束：无论有效应答、异常帧或超时都重新起算30ms间隔。
 */
static void MULTIPARAM_V4_MarkTransactionEnd(void)
{
    s_last_v4_transaction_end_tick = HAL_GetTick();
    s_last_v4_transaction_end_valid = 1U;
}
/*
 * 函数用途：返回V4交互请求使用的总线地址。
 * 调用场景：普通V4读写、模式控制和识别阶段R67读取。
 * 关键约束：当前为规避无线桥本地地址应答而临时强制广播；现场问题解决后把临时开关改为0恢复锁定地址。
 */
static uint8_t MULTIPARAM_V4_GetRequestAddress(void)
{
#if (MULTIPARAM_V4_TEMP_FORCE_BROADCAST_TX != 0U)
    return MULTIPARAM_V4_BROADCAST_ADDRESS;
#else
    return (s_expected_address == MULTIPARAM_V4_ANY_ADDRESS) ?
        MULTIPARAM_V4_BROADCAST_ADDRESS : s_expected_address;
#endif
}

/*
 * 函数用途：在停止主动上报的写事务中区分8字节应答和64字节优先主动帧。
 * 调用场景：主动模式写参数65为1的唯一事务。
 * 关键约束：主动帧必须收满、保留并恢复常驻接收；调用方随后等待下一安全窗口重试。
 */
static uint32_t MULTIPARAM_V4_TransceiveStopActiveOwned(const uint8_t request[8],
                                                        uint8_t reply[8],
                                                        uint32_t timeout_ms,
                                                        uint8_t *active_preempted)
{
    uint8_t receive_buffer[MULTIPARAM_V4_WIRELESS_PADDED_FRAME_SIZE];
    uint8_t canonical_frame[MULTIPARAM_V4_ACTIVE_FRAME_SIZE];
    multiparam_v4_snapshot_t candidate;
    uint32_t start_tick;
    uint32_t result;
    uint16_t received_length;
    uint16_t active_consumed_length;
    uint8_t wireless_padding_used;
    multiparam_v4_active_candidate_state_t candidate_state;
    const char *stage;

    if ((request == NULL) || (reply == NULL) || (active_preempted == NULL)) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    *active_preempted = 0U;
#if (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
    if (s_engineering_handover_check != NULL) {
        result = MULTIPARAM_V4_ServiceEngineeringWait();
        if (result != NO_ERROR) { return result; }
    }
#endif
    (void)memset(receive_buffer, 0, sizeof(receive_buffer));
    (void)memset(reply, 0, 8U);
    (void)HAL_UART_DMAStop(&huart6);
    { /* 沿用HAL读SR再读DR清ORE的原序列，保留易变访问次数。 */
        volatile uint32_t discarded_uart6_data = 0U;
        discarded_uart6_data = huart6.Instance->SR;
        discarded_uart6_data = huart6.Instance->DR;
        (void)discarded_uart6_data;
    }
    huart6.ErrorCode = HAL_UART_ERROR_NONE;
    start_tick = HAL_GetTick();
    MULTIPARAM_V4_BeginTransactionDiagnostic(request);

    if (HAL_UART_Receive_DMA(&huart6, receive_buffer,
                             MULTIPARAM_V4_WIRELESS_PADDED_FRAME_SIZE) != HAL_OK) {
        MULTIPARAM_V4_RecordTransactionDiagnostic(
            receive_buffer, 0U, start_tick, "接收DMA启动");
        return (uint32_t)COMM_UART_TRANSFER_ERROR;
    }
    if (HAL_UART_Transmit_DMA(&huart6, request, 8U) != HAL_OK) {
        MULTIPARAM_V4_RecordTransactionDiagnostic(
            receive_buffer, 0U, start_tick, "发送DMA启动");
        (void)HAL_UART_DMAStop(&huart6);
        return (uint32_t)COMM_UART_TRANSFER_ERROR;
    }
    if (s_probe_trace_enabled != 0U) {
        s_probe_trace_transaction++;
        MULTIPARAM_V4_PrintProbePacket(request, "TX", request, 8U,
                                       (uint32_t)NO_ERROR, "发送DMA已启动");
    }

    start_tick = HAL_GetTick();
    while ((HAL_GetTick() - start_tick) < timeout_ms) {
        received_length = (huart6.hdmarx == NULL)
                              ? 0U
                              : (uint16_t)(MULTIPARAM_V4_WIRELESS_PADDED_FRAME_SIZE -
                                           CubeRegister_Read32(&((huart6.hdmarx)->Instance->NDTR)));
#if (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
        if (s_engineering_handover_check != NULL) {
            /* 原普通活动已经排空；每次以真实交接核验替代普通任务切换，仍受原截止及故障约束。 */
            result = MULTIPARAM_V4_ServiceEngineeringWait();
            if (result != NO_ERROR) { return result; }
        } else
#endif
        if (MULTIPARAM_V4_OrdinarySwitchRequested()) {
            stage = "命令切换";
            MULTIPARAM_V4_RecordTransactionDiagnostic(
                receive_buffer, received_length, start_tick, stage);
            (void)HAL_UART_DMAStop(&huart6);
            MULTIPARAM_V4_PrintProbePacket(request, "RX", receive_buffer,
                                           received_length, (uint32_t)STATE_SWITCH, stage);
            return (uint32_t)STATE_SWITCH;
        }
        if (huart6.ErrorCode != HAL_UART_ERROR_NONE) {
            stage = "UART错误";
            MULTIPARAM_V4_RecordTransactionDiagnostic(
                receive_buffer, received_length, start_tick, stage);
            (void)HAL_UART_DMAStop(&huart6);
            MULTIPARAM_V4_PrintProbePacket(
                request, "RX", receive_buffer, received_length,
                (uint32_t)COMM_UART_TRANSFER_ERROR, stage);
            return (uint32_t)COMM_UART_TRANSFER_ERROR;
        }
        if ((received_length >= 2U) &&
            (receive_buffer[0] == MULTIPARAM_V4_ACTIVE_HEADER0) &&
            (receive_buffer[1] == MULTIPARAM_V4_ACTIVE_HEADER1)) {
            candidate_state = MULTIPARAM_V4_DecodeActiveCandidate(
                receive_buffer, received_length, &candidate, canonical_frame,
                &active_consumed_length, &wireless_padding_used, &result);
            if (candidate_state == MULTIPARAM_V4_ACTIVE_CANDIDATE_NEED_MORE) {
#if (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
                if (MULTIPARAM_V4_ServiceEngineeringWait() != (uint32_t)NO_ERROR) {
            return (uint32_t)SENSOR_MODE_NOT_READY;
        }
#endif
        HAL_Delay(1U);
                continue;
            }
            /* 停流窗口收到完整主动帧时，以该帧结束时刻重新计算15ms保护期。 */
            MULTIPARAM_V4_MarkActiveFrameEnd();
            (void)HAL_UART_DMAStop(&huart6);
            stage = (candidate_state == MULTIPARAM_V4_ACTIVE_CANDIDATE_VALID)
                        ? ((wireless_padding_used != 0U)
                               ? "主动帧抢占-无线补零已还原"
                               : "主动帧抢占")
                        : "主动帧校验失败";
            MULTIPARAM_V4_RecordTransactionDiagnostic(
                receive_buffer, received_length, start_tick, stage);
            MULTIPARAM_V4_PrintProbePacket(request, "RX", receive_buffer,
                                           received_length, result, stage);
            if (candidate_state != MULTIPARAM_V4_ACTIVE_CANDIDATE_VALID) {
                MULTIPARAM_V4_RecordQualityAnomaly(
                    result, 1U, receive_buffer, received_length);
                s_diagnostics.interactive_transactions++;
                s_diagnostics.interactive_errors++;
                return result;
            }
            if (wireless_padding_used != 0U) {
                s_diagnostics.wireless_zero_padding_frames++;
            }
            result = MULTIPARAM_V4_ResumeActiveReceivePreservingSnapshot();
            MULTIPARAM_V4_FeedBytes(canonical_frame,
                                    MULTIPARAM_V4_ACTIVE_FRAME_SIZE);
            *active_preempted = 1U;
            s_diagnostics.interactive_transactions++;
            return result;
        }
        if ((received_length >= 8U) && (huart6.gState == HAL_UART_STATE_READY)) {
            (void)HAL_UART_DMAStop(&huart6);
            (void)memcpy(reply, receive_buffer, 8U);
            result = MULTIPARAM_V4_ValidateReply(request, reply);
            stage = (result == (uint32_t)NO_ERROR) ? "校验通过" : "应答校验失败";
            MULTIPARAM_V4_RecordTransactionDiagnostic(
                reply, 8U, start_tick, stage);
            MULTIPARAM_V4_PrintProbePacket(request, "RX", reply, 8U,
                                           result, stage);
            s_diagnostics.interactive_transactions++;
            if (result != (uint32_t)NO_ERROR) {
                s_diagnostics.interactive_errors++;
            }
            return result;
        }
#if (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
        if (MULTIPARAM_V4_ServiceEngineeringWait() != (uint32_t)NO_ERROR) {
            return (uint32_t)SENSOR_MODE_NOT_READY;
        }
#endif
        HAL_Delay(1U);
    }

    received_length = (huart6.hdmarx == NULL)
                          ? 0U
                          : (uint16_t)(MULTIPARAM_V4_WIRELESS_PADDED_FRAME_SIZE -
                                       CubeRegister_Read32(&((huart6.hdmarx)->Instance->NDTR)));
    stage = (received_length == 0U) ? "零字节超时" : "响应长度不足";
    result = (uint32_t)((received_length == 0U) ? SENSOR_DEVICE_COMM_TIMEOUT
                                     : SENSOR_RESP_FORMAT_ERROR);
    MULTIPARAM_V4_RecordTransactionDiagnostic(
        receive_buffer, received_length, start_tick, stage);
    (void)HAL_UART_DMAStop(&huart6);
    MULTIPARAM_V4_PrintProbePacket(request, "RX", receive_buffer,
                                   received_length, result, stage);
    s_diagnostics.interactive_transactions++;
    s_diagnostics.interactive_errors++;
    return result;
}

/*
 * 函数用途：停止其它V4 DMA后完成一次8字节请求和8字节应答事务。
 * 调用场景：交互读取、明确值写入、模式选择和L/M单次翻转。
 * 关键约束：函数不自动重试；幂等性策略由上层按命令类别决定。
 */
static uint32_t MULTIPARAM_V4_TransceiveStopActiveOnce(const uint8_t request[8],
                                                        uint8_t reply[8],
                                                        uint32_t timeout_ms,
                                                        uint8_t *active_preempted)
{
    uint32_t result;

    /* 主动DMA已停，但仍需独占UART6，防止AT或Safe事务插入停流窗口。 */
    if (SensorUart6Owner_Acquire(SENSOR_UART6_OWNER_DM4_V4_INTERACTIVE) == 0U) {
        return (uint32_t)SENSOR_MODE_NOT_READY;
    }
    result = MULTIPARAM_V4_TransceiveStopActiveOwned(
        request, reply, timeout_ms, active_preempted);
    MULTIPARAM_V4_MarkTransactionEnd();
    if (SensorUart6Owner_Is(SENSOR_UART6_OWNER_DM4_V4_INTERACTIVE) != 0U) {
        (void)SensorUart6Owner_Release(SENSOR_UART6_OWNER_DM4_V4_INTERACTIVE);
    }
    return result;
}

/*
 * 函数用途：在已持有UART6交互所有权时完成一次八字节请求应答事务。
 * 调用场景：普通读写、模式命令和停流后的事实恢复。
 * 关键约束：会启动DMA并轮询等待，只能在线程态调用；是否允许命令打断及地址策略由参数决定。
 */
static uint32_t MULTIPARAM_V4_TransceiveOnceOwned(
    const uint8_t request[8],
    uint8_t reply[8],
    uint32_t timeout_ms,
    uint8_t check_command_switch,
    multiparam_v4_reply_address_policy_t address_policy)
{
    uint32_t start_tick;
    uint32_t result;
    uint16_t received_length;
    const char *stage;

    if ((request == NULL) || (reply == NULL)) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    (void)memset(reply, 0, 8U);
    (void)HAL_UART_DMAStop(&huart6);
    { /* 沿用HAL读SR再读DR清ORE的原序列，保留易变访问次数。 */
        volatile uint32_t discarded_uart6_data = 0U;
        discarded_uart6_data = huart6.Instance->SR;
        discarded_uart6_data = huart6.Instance->DR;
        (void)discarded_uart6_data;
    }
    huart6.ErrorCode = HAL_UART_ERROR_NONE;
    start_tick = HAL_GetTick();
    MULTIPARAM_V4_BeginTransactionDiagnostic(request);

    if (HAL_UART_Receive_DMA(&huart6, reply, 8U) != HAL_OK) {
        MULTIPARAM_V4_RecordTransactionDiagnostic(
            reply, 0U, start_tick, "接收DMA启动");
        return (uint32_t)COMM_UART_TRANSFER_ERROR;
    }
    if (HAL_UART_Transmit_DMA(&huart6, request, 8U) != HAL_OK) {
        MULTIPARAM_V4_RecordTransactionDiagnostic(
            reply, 0U, start_tick, "发送DMA启动");
        (void)HAL_UART_DMAStop(&huart6);
        return (uint32_t)COMM_UART_TRANSFER_ERROR;
    }
    if (s_probe_trace_enabled != 0U) {
        s_probe_trace_transaction++;
        MULTIPARAM_V4_PrintProbePacket(request, "TX", request, 8U,
                                       (uint32_t)NO_ERROR, "发送DMA已启动");
    }

    start_tick = HAL_GetTick();
    while ((HAL_GetTick() - start_tick) < timeout_ms) {
        received_length = (huart6.hdmarx == NULL)
                              ? 0U
                              : (uint16_t)(8U - CubeRegister_Read32(&((huart6.hdmarx)->Instance->NDTR)));
        if (check_command_switch != 0U) {
            if (MULTIPARAM_V4_OrdinarySwitchRequested()) {
                MULTIPARAM_V4_RecordTransactionDiagnostic(
                    reply, received_length, start_tick, "命令切换");
                (void)HAL_UART_DMAStop(&huart6);
                MULTIPARAM_V4_PrintProbePacket(request, "RX", reply,
                                               received_length, (uint32_t)STATE_SWITCH,
                                               "命令切换");
                return (uint32_t)STATE_SWITCH;
            }
        }
        if (huart6.ErrorCode != HAL_UART_ERROR_NONE) {
            MULTIPARAM_V4_RecordTransactionDiagnostic(
                reply, received_length, start_tick, "UART错误");
            (void)HAL_UART_DMAStop(&huart6);
            MULTIPARAM_V4_PrintProbePacket(request, "RX", reply,
                                           received_length,
                                           (uint32_t)COMM_UART_TRANSFER_ERROR,
                                           "UART错误");
            return (uint32_t)COMM_UART_TRANSFER_ERROR;
        }
        if ((received_length >= 8U) && (huart6.gState == HAL_UART_STATE_READY)) {
            result = MULTIPARAM_V4_ValidateReplyInternal(
                request, reply, address_policy, &stage);
            MULTIPARAM_V4_RecordTransactionDiagnostic(reply, received_length,
                                                       start_tick, stage);
            (void)HAL_UART_DMAStop(&huart6);
            MULTIPARAM_V4_PrintProbePacket(request, "RX", reply,
                                           received_length, result, stage);
            s_diagnostics.interactive_transactions++;
            return result;
        }
#if (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
        if (MULTIPARAM_V4_ServiceEngineeringWait() != (uint32_t)NO_ERROR) {
            return (uint32_t)SENSOR_MODE_NOT_READY;
        }
#endif
        HAL_Delay(1U);
    }

    received_length = (huart6.hdmarx == NULL)
                          ? 0U
                          : (uint16_t)(8U - CubeRegister_Read32(&((huart6.hdmarx)->Instance->NDTR)));
    if (received_length == 0U) {
        stage = "零字节超时";
    } else if (received_length < 8U) {
        stage = "响应长度不足";
    } else {
        stage = "事务等待超时";
    }
    MULTIPARAM_V4_RecordTransactionDiagnostic(reply, received_length,
                                               start_tick, stage);
    (void)HAL_UART_DMAStop(&huart6);
    MULTIPARAM_V4_PrintProbePacket(
        request, "RX", reply, received_length,
        (uint32_t)((received_length == 0U) ? SENSOR_DEVICE_COMM_TIMEOUT
                                : SENSOR_RESP_FORMAT_ERROR),
        stage);
    s_diagnostics.interactive_transactions++;
    s_diagnostics.interactive_errors++;
    return (uint32_t)((received_length == 0U) ? SENSOR_DEVICE_COMM_TIMEOUT : SENSOR_RESP_FORMAT_ERROR);
}

/*
 * 函数用途：申请UART6交互所有权后执行一次可配置的底层事务。
 * 调用场景：普通交互请求和R65恢复主动模式的必要收尾。
 * 关键约束：始终配对释放所有权；普通事务允许命令打断，R65收尾可禁止打断。
 */
static uint32_t MULTIPARAM_V4_TransceiveOnceInternal(
    const uint8_t request[8],
    uint8_t reply[8],
    uint32_t timeout_ms,
    uint8_t check_command_switch,
    multiparam_v4_reply_address_policy_t address_policy)
{
    uint32_t result;

    /* 间隔等待或所有权申请失败时没有实际发包，先清除旧事务避免上层误打印旧包。 */
    MULTIPARAM_V4_BeginTransactionDiagnostic(NULL);
#if (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
    if (MULTIPARAM_V4_ServiceEngineeringWait() != (uint32_t)NO_ERROR) { return (uint32_t)SENSOR_MODE_NOT_READY; }
#endif
    result = MULTIPARAM_V4_WaitInterFrameGap(check_command_switch);
    if (result != (uint32_t)NO_ERROR) {
        return result;
    }
    /* 普通交互事务同样必须串行占用UART6，失败时不启动任何DMA。 */
    if (SensorUart6Owner_Acquire(SENSOR_UART6_OWNER_DM4_V4_INTERACTIVE) == 0U) {
        return (uint32_t)SENSOR_MODE_NOT_READY;
    }
    result = MULTIPARAM_V4_TransceiveOnceOwned(
        request, reply, timeout_ms, check_command_switch, address_policy);
    MULTIPARAM_V4_MarkTransactionEnd();
    (void)SensorUart6Owner_Release(SENSOR_UART6_OWNER_DM4_V4_INTERACTIVE);
    return result;
}

/*
 * 函数用途：以严格地址校验和可命令打断策略执行一次普通交互事务。
 * 调用场景：生产读写、模式和功能命令的单次发送。
 * 关键约束：本函数不重试；调用方必须按命令幂等性决定是否允许再次发送。
 */
static uint32_t MULTIPARAM_V4_TransceiveOnce(const uint8_t request[8],
                                             uint8_t reply[8],
                                             uint32_t timeout_ms)
{
    return MULTIPARAM_V4_TransceiveOnceInternal(
        request, reply, timeout_ms, 1U, MULTIPARAM_V4_REPLY_ADDRESS_STRICT);
}

/* 只有总线传输或应答完整性错误允许重试；状态、配置和远端明确报错直接返回。 */
static uint8_t MULTIPARAM_V4_IsRetryableTransactionError(uint32_t result)
{
    return (((result == (uint32_t)SENSOR_DEVICE_COMM_TIMEOUT) ||
                     (result == (uint32_t)COMM_UART_TRANSFER_ERROR) ||
                     (result == (uint32_t)SENSOR_RESP_FORMAT_ERROR) ||
                     (result == (uint32_t)SENSOR_BCC_ERROR) ||
                     (result == (uint32_t)SENSOR_ADDRESS_MISMATCH)) ? 1U : 0U);
}
/*
 * 幂等V4事务仅重试通信错误并保留原包；状态、配置和远端错误立即返回，L/M非幂等命令禁止调用。
 */
static uint32_t MULTIPARAM_V4_TransceiveIdempotent(const uint8_t request[8], uint8_t reply[8])
{
    uint32_t last_error = (uint32_t)SENSOR_DEVICE_COMM_TIMEOUT, last_retry_error = (uint32_t)NO_ERROR;
    for (uint32_t attempt = 0U; attempt < MULTIPARAM_V4_MAX_RETRY; attempt++) {
        last_error = MULTIPARAM_V4_TransceiveOnce(request, reply, MULTIPARAM_V4_TRANSACTION_TIMEOUT_MS);
        if ((last_error == (uint32_t)NO_ERROR) && (last_retry_error != (uint32_t)NO_ERROR)) {
            /* 错误 阶段：重试成功 模块：传感器 操作：V4协议事务 原因：最近一次通信错误。 */
            ErrorLog_Recover(ERROR_LOG_MODULE_SENSOR, "V4协议事务", ErrorLog_GetReasonByCode(last_retry_error), attempt + 1U, MULTIPARAM_V4_MAX_RETRY);
        }
        if ((last_error == (uint32_t)NO_ERROR) || (last_error == (uint32_t)STATE_SWITCH) ||
            (MULTIPARAM_V4_IsRetryableTransactionError(last_error) == 0U)) {
            return last_error;
        }
        last_retry_error = last_error;
        MULTIPARAM_V4_PrintTransactionFailureAttempt(last_error, attempt + 1U, MULTIPARAM_V4_MAX_RETRY);
        /* 错误 阶段：错误重试 模块：传感器 操作：V4协议事务 原因：本次通信错误。 */
        ErrorLog_Retry(ERROR_LOG_MODULE_SENSOR, "V4协议事务", ErrorLog_GetReasonByCode(last_error), attempt + 1U, MULTIPARAM_V4_MAX_RETRY, last_error);
        if ((attempt + 1U) < MULTIPARAM_V4_MAX_RETRY) {
            uint32_t wait_ms;
            for (wait_ms = 0U; wait_ms < (uint32_t)DSM_BCC_DELAY; ++wait_ms) {
#if (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
                if (MULTIPARAM_V4_ServiceEngineeringWait() != (uint32_t)NO_ERROR) { return (uint32_t)SENSOR_MODE_NOT_READY; }
#endif
                HAL_Delay(1U);
            }
        }
    }
    return last_error;
}
/*
 * 函数用途：不经过通信方式门禁读取一个V4参数原始值。
 * 调用场景：普通交互读取和参数65写应答丢失后的事实恢复。
 * 关键约束：调用方决定是否重试及超时；参数必须属于可读范围，成功后才写输出。
 */
static uint32_t MULTIPARAM_V4_ReadParamRawInternal(uint8_t parameter,
                                                   uint32_t *raw_value,
                                                   uint8_t retry_allowed,
                                                   uint32_t timeout_ms)
{
    uint8_t request[8];
    uint8_t reply[8];
    uint32_t result;

    if (raw_value == NULL) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    if (MULTIPARAM_V4_IsReadableParameter(parameter) == 0U) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    MULTIPARAM_V4_BuildRequestFrame(MULTIPARAM_V4_GetRequestAddress(),
                                    MULTIPARAM_V4_FUNCTION_READ,
                                    0U,
                                    parameter,
                                    request);
    result = (retry_allowed != 0U)
                 ? MULTIPARAM_V4_TransceiveIdempotent(request, reply)
                 : MULTIPARAM_V4_TransceiveOnce(request, reply, timeout_ms);
    if (result == (uint32_t)NO_ERROR) {
        *raw_value = MULTIPARAM_V4_DecodeU32Le(&reply[2U]);
    }
    return result;
}

/*
 * 函数用途：在交互模式下按幂等重试策略读取一个V4参数原始值。
 * 调用场景：整数、浮点、状态字和功能确认等上层读取入口。
 * 关键约束：主动接收仍运行时拒绝事务，避免同一UART6同时存在主动DMA和交互DMA。
 */
uint32_t MULTIPARAM_V4_ReadParamRaw(uint8_t parameter, uint32_t *raw_value)
{
    if (s_active_receive_requested != 0U) {
        return (uint32_t)SENSOR_STREAM_STATE_ERROR;
    }
    return MULTIPARAM_V4_ReadParamRawInternal(parameter,
                                              raw_value,
                                              1U,
                                              MULTIPARAM_V4_TRANSACTION_TIMEOUT_MS);
}

/*
 * 函数用途：读取一个V4参数并按有符号32位整数解释数据区。
 * 调用场景：R67编号、R02状态字及其它整数寄存器读取。
 * 关键约束：只在通信成功后写输出；不额外判断具体寄存器的业务范围。
 */
uint32_t MULTIPARAM_V4_ReadIntParam(uint8_t parameter, int32_t *value)
{
    uint32_t raw;
    uint32_t result;

    if (value == NULL) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    result = MULTIPARAM_V4_ReadParamRaw(parameter, &raw);
    if (result == (uint32_t)NO_ERROR) {
        *value = (int32_t)raw;
    }
    return result;
}

/*
 * 函数用途：读取多参数传感器通信协议 V4.0 的 R67 传感器号。
 * 调用场景：CPU2 已确认 V4 协议并处于交互通信后读取物理传感器编号。
 * 关键约束：V4 的 R22 是密度扫频原始量，不能沿用 V3.0 的 R22 编号语义；编号0表示未初始化且仍为合法编号，负数无效。
 */
uint32_t MULTIPARAM_V4_ReadSensorID(uint32_t *sensor_id)
{
    int32_t value;
    uint32_t result;

    if (sensor_id == NULL) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    result = MULTIPARAM_V4_ReadIntParam(MULTIPARAM_V4_PARAM_SENSOR_ID, &value);
    if (result != (uint32_t)NO_ERROR) {
        return result;
    }
    if (value < 0) {
        return (uint32_t)SENSOR_RESP_FORMAT_ERROR;
    }
    *sensor_id = (uint32_t)value;
    return (uint32_t)NO_ERROR;
}

/*
 * 函数用途：读取一个V4参数并按IEEE 754单精度浮点解释数据区。
 * 调用场景：交互模式读取温度、密度、频率和扩展量。
 * 关键约束：NaN表示数据未就绪并返回STALE；无穷值返回格式异常，均不写输出。
 */
uint32_t MULTIPARAM_V4_ReadFloatParam(uint8_t parameter, float_t *value)
{
    uint32_t raw;
    uint32_t result;

    if (value == NULL) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    result = MULTIPARAM_V4_ReadParamRaw(parameter, &raw);
    if (result == (uint32_t)NO_ERROR) {
        float_t parsed = MULTIPARAM_V4_RawToFloat(raw);
        if ((isnan(parsed) != 0)) {
            /* 传感器以NaN表示当前参数尚无有效值，按数据未就绪上报而不是协议格式错误。 */
            return (uint32_t)SENSOR_DATA_STALE;
        }
        if ((isfinite(parsed) == 0)) {
            return (uint32_t)SENSOR_RESP_FORMAT_ERROR;
        }
        *value = parsed;
    }
    return result;
}

/*
 * 函数用途：以单次短事务读取一个有限浮点参数。
 * 调用场景：交互核心测量完成后的非关键调试量刷新。
 * 关键约束：不重试，避免附加量缺失时把业务流程阻塞数秒。
 */
uint32_t MULTIPARAM_V4_ReadFloatParamOnce(uint8_t parameter, float_t *value)
{
    uint32_t raw;
    uint32_t result;

    if (value == NULL) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    if (s_active_receive_requested != 0U) {
        return (uint32_t)SENSOR_STREAM_STATE_ERROR;
    }
    result = MULTIPARAM_V4_ReadParamRawInternal(parameter,
                                                &raw,
                                                0U,
                                                MULTIPARAM_V4_ACTIVE_RESPONSE_TIMEOUT_MS);
    if (result == (uint32_t)NO_ERROR) {
        float_t parsed = MULTIPARAM_V4_RawToFloat(raw);
        if ((isfinite(parsed) == 0)) {
            return (uint32_t)SENSOR_RESP_FORMAT_ERROR;
        }
        *value = parsed;
    }
    return result;
}

/*
 * 函数用途：读取R02，统一返回测量模式、独立功能开关和运行阶段。
 * 调用场景：交互测量读取参数以及模式、功能命令状态确认之前。
 * 关键约束：测水和磁零点按Bit3/Bit4解码；预留模式不进入测量或功能控制。
 */
uint32_t MULTIPARAM_V4_ReadOperatingState(uint32_t *status_word,
                                          multiparam_v4_operating_state_t *operating_state)
{
    uint32_t raw_status;
    uint32_t result;

    if ((status_word == NULL) || (operating_state == NULL)) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    result = MULTIPARAM_V4_ReadParamRaw(MULTIPARAM_V4_PARAM_STATUS, &raw_status);
    if (result != (uint32_t)NO_ERROR) {
        return result;
    }
    MULTIPARAM_V4_DecodeOperatingState(raw_status, operating_state);
    *status_word = raw_status;
    /* 保留原始R02供诊断，操作入口只接受协议明确支持的密度和液位模式。 */
    return (uint32_t)((operating_state->measurement_mode == MULTIPARAM_V4_MEASUREMENT_INVALID)
               ? SENSOR_MODE_MISMATCH : NO_ERROR);
}

/*
 * 函数用途：向允许写入的V4参数写入明确32位值，并在应答丢失时读回确认事实。
 * 调用场景：交互维护命令写配置参数，不包括R65通信方式。
 * 关键约束：主动接收运行时拒绝；写命令只发一次，后续重试仅用于幂等读回而非盲目重写。
 */
uint32_t MULTIPARAM_V4_WriteParamRaw(uint8_t parameter, uint32_t raw_value)
{
    uint8_t request[8];
    uint8_t reply[8];
    uint32_t readback = 0U;
    uint32_t result;

    /* 原始寄存器写只允许已建立交互窗口内调用；R65和活动流时序仍归EnterInteractive/EnterActive。 */
    if (s_communication_mode != MULTIPARAM_V4_COMMUNICATION_INTERACTIVE) {
        return (uint32_t)SENSOR_STREAM_STATE_ERROR;
    }
    if (parameter < 65U) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    if (parameter > MULTIPARAM_V4_PARAM_MAX) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    if (parameter == MULTIPARAM_V4_PARAM_COMMUNICATION_MODE) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    if (s_active_receive_requested != 0U) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    if (s_expected_address == MULTIPARAM_V4_ANY_ADDRESS) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    if (s_expected_address == MULTIPARAM_V4_BROADCAST_ADDRESS) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    /* 即使读使用广播，写仍强制使用已学习的单播地址。 */
    MULTIPARAM_V4_BuildRequestFrame(s_expected_address,
                                    MULTIPARAM_V4_FUNCTION_WRITE,
                                    raw_value,
                                    parameter,
                                    request);
    result = MULTIPARAM_V4_TransceiveOnce(request, reply, MULTIPARAM_V4_TRANSACTION_TIMEOUT_MS);
    if (result == (uint32_t)NO_ERROR) {
        return (uint32_t)NO_ERROR;
    }

    if (MULTIPARAM_V4_ReadParamRawInternal(parameter,
                                           &readback,
                                           1U,
                                           MULTIPARAM_V4_TRANSACTION_TIMEOUT_MS) == (uint32_t)NO_ERROR) {
        if (readback == raw_value) {
            return (uint32_t)NO_ERROR;
        }
    }
    return result;
}

/*
 * 函数用途：用广播R01探测V4协议版本并锁定应答中的实际设备地址。
 * 调用场景：自动识别在主动帧监听未命中后区分V3和V4。
 * 关键约束：仅4.0返回成功；探测允许广播请求地址与应答地址不同，普通事务仍严格校验地址。
 */
uint32_t MULTIPARAM_V4_ProbeProtocolVersion(float_t *protocol_version)
{
    uint8_t request[8];
    uint8_t reply[8];
    uint32_t raw;
    uint32_t result;
    float_t value;

    if (protocol_version == NULL) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    if (s_active_receive_requested != 0U) {
        return (uint32_t)SENSOR_STREAM_STATE_ERROR;
    }
    MULTIPARAM_V4_BuildRequestFrame(MULTIPARAM_V4_BROADCAST_ADDRESS,
                                    MULTIPARAM_V4_FUNCTION_READ,
                                    0U,
                                    MULTIPARAM_V4_PARAM_PROTOCOL_VERSION,
                                    request);
    result = MULTIPARAM_V4_TransceiveOnceInternal(
        request, reply, MULTIPARAM_V4_ACTIVE_RESPONSE_TIMEOUT_MS, 1U,
        MULTIPARAM_V4_REPLY_ADDRESS_PROTOCOL_PROBE);
    if (result != (uint32_t)NO_ERROR) {
        if (result != (uint32_t)STATE_SWITCH) {
            MULTIPARAM_V4_LogProtocolProbeFailure(result);
        }
        return result;
    }
    raw = MULTIPARAM_V4_DecodeU32Le(&reply[2U]);
    value = MULTIPARAM_V4_RawToFloat(raw);
    if ((isfinite(value) == 0)) {
        s_last_transaction_diagnostic.stage = "R01数值校验";
        MULTIPARAM_V4_LogProtocolProbeFailure((uint32_t)SENSOR_PROTOCOL_VERSION_INCOMPATIBLE);
        return (uint32_t)SENSOR_PROTOCOL_VERSION_INCOMPATIBLE;
    }
    *protocol_version = value;
    if (fabsf(value - MULTIPARAM_V4_PROTOCOL_VERSION_VALUE) > 0.01f) {
        /* 向自动识别层保留实际R01值，由其判断是否继续按V3.0读取R22。 */
        return (uint32_t)SENSOR_PROTOCOL_VERSION_INCOMPATIBLE;
    }
    /* V4广播R01应答携带实际设备地址；后续R67和普通交互必须定向到该地址。 */
    s_expected_address = reply[0];
    s_communication_mode = MULTIPARAM_V4_COMMUNICATION_INTERACTIVE;
    return (uint32_t)NO_ERROR;
}

/*
 * 函数用途：把D/S测量模式调整到目标状态，并用状态字Bits2:0确认最终模式。
 * 调用场景：交互通信模式下切换密度或液位测量过程。
 * 关键约束：模式命令不要求测水和磁零点关闭，已到目标模式时不得重复发送。
 */
static uint32_t MULTIPARAM_V4_SelectMeasurementMode(uint8_t function,
                                                    multiparam_v4_measurement_mode_t expected_mode)
{
    uint8_t request[8];
    uint8_t reply[8];
    uint32_t status_word;
    multiparam_v4_operating_state_t operating_state;
    uint32_t result;

    if (s_active_receive_requested != 0U) {
        return (uint32_t)SENSOR_STREAM_STATE_ERROR;
    }
    result = MULTIPARAM_V4_ReadOperatingState(&status_word, &operating_state);
    if (result != (uint32_t)NO_ERROR) {
        return result;
    }
    if (operating_state.measurement_mode == expected_mode) {
        return (uint32_t)NO_ERROR;
    }
    MULTIPARAM_V4_BuildRequestFrame(MULTIPARAM_V4_GetRequestAddress(), function, 0U, 0U, request);
    result = MULTIPARAM_V4_TransceiveIdempotent(request, reply);
    if (result != (uint32_t)NO_ERROR) {
        return result;
    }
    result = MULTIPARAM_V4_ReadOperatingState(&status_word, &operating_state);
    if (result != (uint32_t)NO_ERROR) {
        return result;
    }
    return (uint32_t)((operating_state.measurement_mode == expected_mode)
               ? NO_ERROR
               : SENSOR_STREAM_STATE_ERROR);
}

/*
 * 函数用途：把V4传感器调整到密度测量模式。
 * 调用场景：密度业务以及启用水位或零点霍尔功能之前。
 * 关键约束：复用状态确认逻辑；已经处于密度模式时不重复发送D，避免关闭保持中的功能。
 */
uint32_t MULTIPARAM_V4_SelectDensityMode(void)
{
    return MULTIPARAM_V4_SelectMeasurementMode(MULTIPARAM_V4_FUNCTION_DENSITY,
                                               MULTIPARAM_V4_MEASUREMENT_DENSITY);
}

/*
 * 函数用途：把V4传感器调整到液位测量模式。
 * 调用场景：液位搜索、跟随和模式恢复。
 * 关键约束：最终状态必须为液位且无附加功能；传感器进入液位时会自动关闭L/M功能。
 */
uint32_t MULTIPARAM_V4_SelectLevelMode(void)
{
    return MULTIPARAM_V4_SelectMeasurementMode(MULTIPARAM_V4_FUNCTION_LEVEL,
                                               MULTIPARAM_V4_MEASUREMENT_LEVEL);
}

/*
 * 函数用途：读取指定独立功能开关的当前状态。
 * 调用场景：L/C翻转命令发送前后核对目标功能，不影响另一个开关。
 * 关键约束：function只接受测水L或磁零点C命令。
 */
static uint8_t MULTIPARAM_V4_GetFeatureEnabled(
    const multiparam_v4_operating_state_t *operating_state,
    uint8_t function)
{
    return (function == MULTIPARAM_V4_FUNCTION_WATER)
               ? operating_state->water_enabled
               : operating_state->magnetic_zero_enabled;
}

/*
 * 函数用途：按V4固定8字节控制帧发送一次非幂等L/C翻转命令并读取R02恢复事实。
 * 调用场景：目标开关状态与当前状态不同，且UART6处于交互通信模式时。
 * 关键约束：控制帧数据区和参数码均为0；应答丢失后禁止直接重发，先确认目标位。
 */
static uint32_t MULTIPARAM_V4_ToggleFeatureOnce(uint8_t function,
                                                uint8_t expected_enabled)
{
    uint8_t request[8];
    uint8_t reply[8];
    uint32_t command_result;
    uint32_t status_word;
    multiparam_v4_operating_state_t operating_state;
    uint32_t read_result;

    MULTIPARAM_V4_BuildRequestFrame(MULTIPARAM_V4_GetRequestAddress(), function, 0U, 0U, request);
    command_result = MULTIPARAM_V4_TransceiveOnce(request,
                                                  reply,
                                                  MULTIPARAM_V4_TRANSACTION_TIMEOUT_MS);
    read_result = MULTIPARAM_V4_ReadOperatingState(&status_word, &operating_state);
    if (read_result != (uint32_t)NO_ERROR) {
        return (command_result == (uint32_t)NO_ERROR) ? read_result : command_result;
    }
    if (MULTIPARAM_V4_GetFeatureEnabled(&operating_state, function) == expected_enabled) {
        return (uint32_t)NO_ERROR;
    }
    return (command_result == (uint32_t)NO_ERROR) ? (uint32_t)SENSOR_STREAM_STATE_ERROR : command_result;
}

/*
 * 函数用途：把测水或磁零点独立开关调整到明确目标状态。
 * 调用场景：业务层请求使能或关闭功能，不允许业务层直接盲发翻转命令。
 * 关键约束：两个开关允许同时开启并适用于两种测量模式，只修改目标功能位。
 */
static uint32_t MULTIPARAM_V4_EnsureFeature(uint8_t enabled,
                                           uint8_t target_function)
{
    uint32_t status_word;
    multiparam_v4_operating_state_t operating_state;
    uint8_t expected_enabled = (enabled != 0U) ? 1U : 0U;
    uint32_t result;

    if (s_active_receive_requested != 0U) {
        return (uint32_t)SENSOR_STREAM_STATE_ERROR;
    }
    result = MULTIPARAM_V4_ReadOperatingState(&status_word, &operating_state);
    if (result != (uint32_t)NO_ERROR) {
        return result;
    }
    if (MULTIPARAM_V4_GetFeatureEnabled(&operating_state, target_function) == expected_enabled) {
        return (uint32_t)NO_ERROR;
    }
    return MULTIPARAM_V4_ToggleFeatureOnce(target_function, expected_enabled);
}

/*
 * 函数用途：把V4测水功能调整为调用方要求的明确状态。
 * 调用场景：水位电容读取前使能或串口调试关闭。
 * 关键约束：只翻转测水Bit3，不改变测量模式和磁零点Bit4。
 */
uint32_t MULTIPARAM_V4_EnsureWaterEnabled(uint8_t enabled)
{
    return MULTIPARAM_V4_EnsureFeature(enabled, MULTIPARAM_V4_FUNCTION_WATER);
}

#if (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
/* 恢复普通传感器状态时，根据实读版本使用对应的磁零点指令。 */
static uint32_t MULTIPARAM_V4_EnsureMagneticZeroForRestore(uint8_t enabled)
{
    uint32_t version = 0U;
    const uint32_t result = MULTIPARAM_V4_ReadParamRaw(0U, &version);
    if (result != NO_ERROR) { return result; }
    /* V6.32台架的磁零点翻转使用M，仍由原流程读R02确认目标状态。 */
    if (version == UINT32_C(0x40CA3D71)) {
        return MULTIPARAM_V4_EnsureFeature(enabled, (uint8_t)'M');
    }
    return MULTIPARAM_V4_EnsureFeature(enabled, MULTIPARAM_V4_FUNCTION_MAGNETIC_ZERO);
}
#endif

/*
 * 函数用途：把V4零点霍尔功能调整为调用方要求的明确状态。
 * 调用场景：磁零点电压读取前使能或串口调试关闭。
 * 关键约束：只翻转磁零点Bit4，不改变测量模式和测水Bit3。
 */
uint32_t MULTIPARAM_V4_EnsureMagneticZeroEnabled(uint8_t enabled)
{
#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
    return MULTIPARAM_V4_EnsureMagneticZeroForRestore(enabled);
#else
    return MULTIPARAM_V4_EnsureFeature(enabled, MULTIPARAM_V4_FUNCTION_MAGNETIC_ZERO);
#endif
}

/*
 * 函数用途：在主动帧后的安全窗口内写R65=1，把V4从主动上发切到交互通信。
 * 调用场景：模式切换、功能控制和交互参数读取需要暂时停流时。
 * 关键约束：完整主动帧后至少等待15ms且不晚于100ms；主动帧抢占时保存帧并重新等待窗口。
 */
uint32_t MULTIPARAM_V4_EnterInteractive(void)
{
    uint8_t request[8];
    uint8_t reply[8];
    uint32_t result;
    uint32_t readback = 0U;
    uint32_t operation_start;
    uint32_t restore_result;
    uint8_t active_preempted;

    if (s_communication_mode == MULTIPARAM_V4_COMMUNICATION_INTERACTIVE) {
        if (s_active_receive_requested == 0U) {
            return (uint32_t)NO_ERROR;
        }
    }
    if (s_active_receive_requested == 0U) {
        return (uint32_t)SENSOR_STREAM_STATE_ERROR;
    }

    operation_start = HAL_GetTick();
    for (;;) {
        uint32_t event_age;

        MULTIPARAM_V4_Service();
        if (s_last_active_frame_end_valid != 0U) {
            event_age = HAL_GetTick() - s_last_active_frame_end_tick;
            /* 15ms是最早发送边界；100ms是本周期最晚边界，超出后等待下一帧以免撞帧。 */
            if ((event_age >= MULTIPARAM_V4_ACTIVE_COMMAND_GUARD_MS) &&
                (event_age <= MULTIPARAM_V4_ACTIVE_WINDOW_LATEST_MS)) {
                if (MULTIPARAM_V4_IsInterFrameGapElapsed() != 0U) {
                    MULTIPARAM_V4_StopActiveReceive();
                    /* 停止DMA前可能刚完成另一帧解析，发送前再次执行15ms半双工门禁。 */
                    MULTIPARAM_V4_WaitActiveFrameGuard();
                    MULTIPARAM_V4_BuildRequestFrame(MULTIPARAM_V4_GetRequestAddress(),
                                                    MULTIPARAM_V4_FUNCTION_WRITE,
                                                    1U,
                                                    MULTIPARAM_V4_PARAM_COMMUNICATION_MODE,
                                                    request);
                    result = MULTIPARAM_V4_TransceiveStopActiveOnce(
                        request, reply, MULTIPARAM_V4_ACTIVE_RESPONSE_TIMEOUT_MS,
                        &active_preempted);
                    if (active_preempted != 0U) {
                        if (result != (uint32_t)NO_ERROR) {
                            return result;
                        }
                        /* 主动帧优先，保留该帧后等待它的15ms保护期再重试停流。 */
                        continue;
                    }
                    break;
                }
            }
        }
        if ((HAL_GetTick() - operation_start) >=
            MULTIPARAM_V4_STOP_ACTIVE_TOTAL_TIMEOUT_MS) {
            /* 异常分析打印：原保护及收尾后只在线程输出，不改变原返回。 */
            const uint32_t context_ipsr = __get_IPSR();
            const uint32_t context_primask = __get_PRIMASK();
            const uint32_t context_basepri = __get_BASEPRI();
            const uint32_t context_faultmask = __get_FAULTMASK();
            if ((context_ipsr | context_primask | context_basepri | context_faultmask) == 0U) {
                const uint32_t elapsed_ms = HAL_GetTick() - operation_start;
                const uint8_t frame_end_valid = s_last_active_frame_end_valid;
                const uint32_t frame_end_tick = s_last_active_frame_end_tick;
                const uint8_t receive_requested = s_active_receive_requested;
                /* 本文件提示输出仅供观察，不参与动作或故障判断。 */ (void)printf("V4切换退出分析：阶段=等待停流发送窗口超时，返回=0x%08lX，经过=%lums，主动帧结束有效=%u，最近结束时刻=%lums，主动接收请求=%u\r\n",
                    (uint32_t)SENSOR_DEVICE_COMM_TIMEOUT, elapsed_ms,
                    (uint_fast32_t)frame_end_valid, frame_end_tick,
                    (uint_fast32_t)receive_requested);
            }
            /* 异常分析打印结束。 */
            return (uint32_t)SENSOR_DEVICE_COMM_TIMEOUT;
        }
#if (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
        if (MULTIPARAM_V4_ServiceEngineeringWait() != (uint32_t)NO_ERROR) {
            return (uint32_t)SENSOR_MODE_NOT_READY;
        }
#endif
        HAL_Delay(1U);
    }

#if (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
    if (MULTIPARAM_V4_ServiceEngineeringWait() != (uint32_t)NO_ERROR) { return (uint32_t)SENSOR_MODE_NOT_READY; }
#endif
    if (result == (uint32_t)NO_ERROR) {
        s_communication_mode = MULTIPARAM_V4_COMMUNICATION_INTERACTIVE;
        return (uint32_t)NO_ERROR;
    }
    if (result == (uint32_t)STATE_SWITCH) {
        /* 新命令优先：只恢复原主动接收，不再追加读回事务。 */
        restore_result = MULTIPARAM_V4_ResumeActiveReceivePreservingSnapshot();
        return (restore_result == (uint32_t)NO_ERROR) ? (uint32_t)STATE_SWITCH : restore_result;
    }

    /* 失败事务若刚收到主动帧，读回通信方式前仍需满足同一半双工保护期。 */
    MULTIPARAM_V4_WaitActiveFrameGuard();
    if ((MULTIPARAM_V4_ReadParamRawInternal(MULTIPARAM_V4_PARAM_COMMUNICATION_MODE,
                                            &readback,
                                            0U,
                                            MULTIPARAM_V4_ACTIVE_RESPONSE_TIMEOUT_MS) == (uint32_t)NO_ERROR) &&
        (readback == 1U)) {
        s_communication_mode = MULTIPARAM_V4_COMMUNICATION_INTERACTIVE;
        return (uint32_t)NO_ERROR;
    }

    if (MULTIPARAM_V4_StartActiveReceive() != (uint32_t)NO_ERROR) {
        /* 异常分析打印：原保护及收尾后只在线程输出，不改变原返回。 */
        if ((__get_IPSR() | __get_PRIMASK() | __get_BASEPRI() | __get_FAULTMASK()) == 0U) {
            (void)printf("V4切换退出分析：阶段=交互切换失败后恢复主动接收失败，原事务返回=0x%08lX，本次返回=0x%08lX，通信方式=%u\r\n",
                (uint32_t)result, (uint32_t)COMM_UART_TRANSFER_ERROR, (uint_fast32_t)s_communication_mode);
        }
        /* 异常分析打印结束。 */
        return (uint32_t)COMM_UART_TRANSFER_ERROR;
    }
    /* 异常分析打印：原保护及收尾后只在线程输出，不改变原返回。 */
    if ((__get_IPSR() | __get_PRIMASK() | __get_BASEPRI() | __get_FAULTMASK()) == 0U) {
        (void)printf("V4切换退出分析：阶段=交互确认失败且已恢复主动接收，返回=0x%08lX，通信方式=%u，主动接收请求=%u\r\n",
            (uint32_t)result, (uint_fast32_t)s_communication_mode, (uint_fast32_t)s_active_receive_requested);
    }
    /* 异常分析打印结束。 */
    return result;
}

#if (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
/*
 * 函数用途：在原交接权威逐次核验下复用R65停流事务，避免被同一次普通关门自行打断。
 * 调用场景：独立Debug协调器已持久意图、排空旧活动并取得输出维护交接后。
 * 关键约束：只停原主动流；不签发UART或测量票，不改应答判定，不允许重入或其它注册上下文借用。
 */
uint32_t MULTIPARAM_V4_EnterInteractiveForHandover(
    multiparam_v4_engineering_wait_service_t check, void *context)
{
    uint32_t result;
    uint32_t checked;
    if (check == NULL || context == NULL || context != s_engineering_wait_context ||
        s_engineering_wait_service == NULL || s_engineering_handover_check != NULL ||
        s_engineering_restore_check != NULL ||
        __get_IPSR() != 0U || (__get_PRIMASK() | __get_BASEPRI() | __get_FAULTMASK()) != 0U) {
        return SYSTEM_CALL_CONDITION_ERROR;
    }
    checked = check(context);
    if (checked != NO_ERROR) { return checked; }
    s_engineering_handover_check = check;
    s_engineering_handover_context = context;
    result = MULTIPARAM_V4_EnterInteractive();
    /* 操作期间所有耗时计入原交接窗口；成功应答也不能掩盖随后失权、超时或维护失败。 */
    checked = check(context);
    s_engineering_handover_check = NULL;
    s_engineering_handover_context = NULL;
    if (s_engineering_wait_error != NO_ERROR) { return s_engineering_wait_error; }
    return result == NO_ERROR ? checked : result;
}
#endif

/*
 * 函数用途：写R65=0并重新建立V4主动上发常驻接收。
 * 调用场景：交互模式命令或功能操作完成后的统一收尾。
 * 关键约束：恢复属于必要收尾，不被已到达的新命令提前取消；应答丢失时用首个主动帧确认事实。
 */
uint32_t MULTIPARAM_V4_EnterActive(void)
{
    uint8_t request[8];
    uint8_t reply[8];
    uint32_t result;
    uint32_t start_result;
    uint32_t start_tick;
    uint32_t previous_generation = s_latest_snapshot.generation;

    if (s_communication_mode == MULTIPARAM_V4_COMMUNICATION_ACTIVE) {
        if (s_active_receive_requested != 0U) {
            return (uint32_t)NO_ERROR;
        }
    }
    if (s_active_receive_requested != 0U) {
        return (uint32_t)SENSOR_STREAM_STATE_ERROR;
    }

    MULTIPARAM_V4_BuildRequestFrame(MULTIPARAM_V4_GetRequestAddress(),
                                    MULTIPARAM_V4_FUNCTION_WRITE,
                                    0U,
                                    MULTIPARAM_V4_PARAM_COMMUNICATION_MODE,
                                    request);
    /* 恢复原主动通信属于必要收尾，不能被已经到达的新命令在发送前打断。 */
    result = MULTIPARAM_V4_TransceiveOnceInternal(
        request, reply, MULTIPARAM_V4_TRANSACTION_TIMEOUT_MS, 0U,
        MULTIPARAM_V4_REPLY_ADDRESS_STRICT);
#if (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
    if (MULTIPARAM_V4_ServiceEngineeringWait() != (uint32_t)NO_ERROR) { return (uint32_t)SENSOR_MODE_NOT_READY; }
#endif
    start_result = MULTIPARAM_V4_StartActiveReceive();
    if (start_result != (uint32_t)NO_ERROR) {
        return start_result;
    }
    /* 写入已确认时，主动接收启动后即可让位给新命令；帧接收继续由中断链推进。 */
    if (result == (uint32_t)NO_ERROR) {
        if (MULTIPARAM_V4_OrdinarySwitchRequested()) {
            return (uint32_t)STATE_SWITCH;
        }
    }
    /* 应答丢失时仍等待首帧恢复事实，避免把未确认的通信方式当作主动模式。 */
    start_tick = HAL_GetTick();
    while ((HAL_GetTick() - start_tick) < MULTIPARAM_V4_ACTIVE_TIMEOUT_MS) {
        if (result == (uint32_t)NO_ERROR) {
            if (MULTIPARAM_V4_OrdinarySwitchRequested()) {
                return (uint32_t)STATE_SWITCH;
            }
        }
        MULTIPARAM_V4_Service();
        if (s_latest_snapshot.generation != previous_generation) {
            return (uint32_t)NO_ERROR;
        }
#if (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
        if (MULTIPARAM_V4_ServiceEngineeringWait() != (uint32_t)NO_ERROR) {
            return (uint32_t)SENSOR_MODE_NOT_READY;
        }
#endif
        HAL_Delay(1U);
    }
    /* 异常分析打印：原保护及收尾后只在线程输出，不改变原返回。 */
    if ((__get_IPSR() | __get_PRIMASK() | __get_BASEPRI() | __get_FAULTMASK()) == 0U) {
        (void)printf("V4切换退出分析：阶段=主动接收启动后未等到新代次，写入事务返回=0x%08lX，本次返回=0x%08lX，起始/当前代次=%lu/%lu，等待=%lums\r\n",
            (uint32_t)result, (uint32_t)((result == (uint32_t)NO_ERROR) ? (uint32_t)SENSOR_DEVICE_COMM_TIMEOUT : result),
            (uint32_t)previous_generation, (uint32_t)s_latest_snapshot.generation,
            (uint32_t)(HAL_GetTick() - start_tick));
    }
    /* 异常分析打印结束。 */
    return (result == (uint32_t)NO_ERROR) ? (uint32_t)SENSOR_DEVICE_COMM_TIMEOUT : result;
}

#if (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
/*
 * 函数用途：原恢复owner核权下重用模式/功能选择、身份及R65回读，并交回原通信模式。
 * 调用场景：安全流实际静默且UART已交回中立后，普通域仍关闭的受控退出。
 * 关键约束：每笔原事务及等待继续核原固定恢复窗口；不发业务测量、不放普通准入、不合成回读证明。
 */
uint32_t MULTIPARAM_V4_RestoreForEngineering(uint32_t expected_mode,
    uint32_t expected_sensor_id, multiparam_v4_communication_mode_t communication_mode,
    multiparam_v4_engineering_wait_service_t check, void *context)
{
    uint32_t result, checked, status = 0U, sensor_id = 0U, r65 = 0U;
    multiparam_v4_operating_state_t operating = {0};
    if (check == NULL || context == NULL || context != s_engineering_wait_context ||
        s_engineering_wait_service == NULL || s_engineering_handover_check != NULL ||
        s_engineering_restore_check != NULL || (expected_mode & ~UINT32_C(7)) != 0U ||
        (communication_mode != MULTIPARAM_V4_COMMUNICATION_ACTIVE &&
         communication_mode != MULTIPARAM_V4_COMMUNICATION_INTERACTIVE) ||
        __get_IPSR() != 0U || (__get_PRIMASK() | __get_BASEPRI() | __get_FAULTMASK()) != 0U) {
        return SYSTEM_CALL_CONDITION_ERROR;
    }
    checked = check(context);
    if (checked != NO_ERROR) { return checked; }
    s_engineering_restore_check = check;
    s_engineering_restore_context = context;
    result = (expected_mode & 1U) != 0U ? MULTIPARAM_V4_SelectLevelMode() : MULTIPARAM_V4_SelectDensityMode();
    if (result == NO_ERROR) { result = MULTIPARAM_V4_EnsureWaterEnabled((uint8_t)((expected_mode >> 1U) & 1U)); }
    if (result == NO_ERROR) { result = MULTIPARAM_V4_EnsureMagneticZeroForRestore((uint8_t)((expected_mode >> 2U) & 1U)); }
    if (result == NO_ERROR) { result = MULTIPARAM_V4_ReadOperatingState(&status, &operating); }
    if (result == NO_ERROR) { result = MULTIPARAM_V4_ReadSensorID(&sensor_id); }
    if (result == NO_ERROR) { result = MULTIPARAM_V4_ReadParamRaw(0x41U, &r65); }
    if (result == NO_ERROR && (sensor_id != expected_sensor_id || r65 != 1U ||
        MULTIPARAM_V4_GetRestoreMode(status) != expected_mode)) {
        result = SENSOR_MODE_NOT_READY;
    }
    if (result == NO_ERROR) {
        result = communication_mode == MULTIPARAM_V4_COMMUNICATION_ACTIVE ?
            MULTIPARAM_V4_EnterActive() : MULTIPARAM_V4_EnterInteractive();
    }
    checked = check(context);
    s_engineering_restore_check = NULL;
    s_engineering_restore_context = NULL;
    if (s_engineering_wait_error != NO_ERROR) { return s_engineering_wait_error; }
    return result == NO_ERROR ? checked : result;
}
#endif
