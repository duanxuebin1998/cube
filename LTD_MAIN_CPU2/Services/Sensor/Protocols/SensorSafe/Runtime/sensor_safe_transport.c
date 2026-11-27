/*
 * 模块职责：实现 SensorSafe 传输模式门禁并转发到平台提供的收发回调。
 * 故障约束：RX-only 的任何发送尝试都会被本地阻断，并同步禁用传输和通知总线锁存。
 * 执行边界：本模块只在 SensorSafe 串行任务域运行，ISR/DMA 只采集数据和错误，不直接调用本模块。
 */
#include "Runtime/sensor_safe_transport.h"

#include <string.h>

#include "Core/sensor_safe_frame.h"

/*
 * 函数用途：饱和增加传输诊断计数，避免长稳运行后回绕。
 * 调用场景：发送、接收、门禁阻断和平台错误路径内部调用。
 * 关键约束：空指针不操作，达到 UINT32_MAX 后保持饱和。
 */
static void SensorSafeTransport_Increment(uint32_t *counter)
{
    if ((counter != NULL) && (*counter != UINT32_MAX)) {
        (*counter)++;
    }
}

/*
 * 函数用途：检查待发字节是否是当前传输模式允许的完整 SensorSafe 控制请求。
 * 调用场景：调用平台 send 前执行硬门禁。
 * 关键约束：不接受运行帧、响应帧、退役线格式 0x01 帧或恢复模式下的 START。
 */
static uint8_t SensorSafeTransport_IsSendAllowed(
    const SensorSafeTransportContext *context,
    const uint8_t *frame,
    size_t frame_len)
{
    SensorSafeControlFrame decoded;
    SensorSafeResult result;
    uint8_t command;
    const SensorSafeBusContext *bus;

    if ((context == NULL) || (frame == NULL)) {
        return 0U;
    }
    /* 发送门禁使用本次事务已选端点，与编码器共用线格式；不依据帧头放宽。 */
    bus = context->violation_bus_context;
    if ((bus != NULL) && (bus->pending.active != 0U) &&
        (bus->pending.endpoint_index < SENSOR_SAFE_ENDPOINT_COUNT) &&
        (bus->endpoints[bus->pending.endpoint_index].config.wire_format_version ==
            SENSOR_SAFE_SSC1_WIRE_VERSION)) {
        result = SensorSafeFrame_DecodeSsc1Control(frame, frame_len, &decoded);
    } else {
        result = SensorSafeFrame_DecodeControl(frame, frame_len, &decoded);
    }
    if ((result != SENSOR_SAFE_OK) ||
        (decoded.fields.frame_type != SENSOR_SAFE_CTRL_REQ_FRAME_TYPE) ||
        (decoded.fields.src_id != SENSOR_SAFE_CPU2_ADDRESS) ||
        (decoded.fields.dst_id == 0U) ||
        (decoded.fields.dst_id == SENSOR_SAFE_CPU2_ADDRESS) ||
        (decoded.fields.dst_id == 0xFFU)) {
        return 0U;
    }
    command = decoded.fields.command;
    if (context->mode == SENSOR_SAFE_TRANSPORT_CONTROL_TXRX) {
        return (((command == (uint8_t)SENSOR_SAFE_CMD_HELLO) ||
                         (command == (uint8_t)SENSOR_SAFE_CMD_START_STREAM) ||
                         (command == (uint8_t)SENSOR_SAFE_CMD_STOP_STREAM)) ? 1U : 0U);
    }
    if (context->mode == SENSOR_SAFE_TRANSPORT_RECOVERY_CONTROL) {
        return (((command == (uint8_t)SENSOR_SAFE_CMD_HELLO) ||
                         (command == (uint8_t)SENSOR_SAFE_CMD_STOP_STREAM)) ? 1U : 0U);
    }
    return 0U;
}

/*
 * 函数用途：初始化平台无关回调和默认 CONTROL_TXRX 模式。
 * 调用场景：SensorSafe service 初始化时调用，不直接初始化或修改 UART6。
 * 关键约束：send 和 receive 必须由平台层提供，回调不得绕过本模块直接发送安全帧。
 */
SensorSafeResult SensorSafeTransport_Init(
    SensorSafeTransportContext *context,
    const SensorSafeTransportOps *ops)
{
    if ((context == NULL) || (ops == NULL) ||
        (ops->send == NULL) || (ops->receive == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    (void)memset(context, 0, sizeof(*context));
    context->ops = *ops;
    context->mode = SENSOR_SAFE_TRANSPORT_CONTROL_TXRX;
    context->last_result = SENSOR_SAFE_OK;
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：绑定本地发送门禁违规时需要锁存的唯一 SensorSafe 总线。
 * 调用场景：service 完成 bus 和 transport 初始化后调用一次。
 * 关键约束：回调不得重入 Send；违规时 transport 会先禁用自身，再同步通知 bus。
 */
void SensorSafeTransport_BindViolationCallback(
    SensorSafeTransportContext *context,
    SensorSafeTransportViolationFn callback,
    SensorSafeBusContext *bus_context)
{
    if (context == NULL) {
        return;
    }
    context->violation_callback = callback;
    context->violation_bus_context = bus_context;
}

/*
 * 函数用途：由总线管理器切换控制、RX-only、恢复或禁用模式。
 * 调用场景：状态转换完成后由 client/service 同步传输权限。
 * 关键约束：普通业务层不得直接借此绕过 RX-only 门禁。
 */
SensorSafeResult SensorSafeTransport_SetMode(
    SensorSafeTransportContext *context,
    SensorSafeTransportMode mode)
{
    if ((context == NULL) || (mode > SENSOR_SAFE_TRANSPORT_DISABLED)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    context->mode = mode;
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：在模式门禁通过后调用平台回调实际发送一个完整控制帧。
 * 调用场景：client 已分配新事务号并完成逐字段编码后调用。
 * 关键约束：仅串行任务上下文可调用，不得从 ISR/DMA 直接进入；RX-only 和 disabled 硬拒绝，恢复模式只允许 HELLO 或 STOP。
 */
SensorSafeResult SensorSafeTransport_Send(
    SensorSafeTransportContext *context,
    const uint8_t *frame,
    size_t frame_len)
{
    SensorSafeResult result;

    if ((context == NULL) || (frame == NULL) || (frame_len == 0U)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    /* 已绑定 service 时，任何本地门禁违规都先禁用传输，再同步锁存总线。 */
    if (SensorSafeTransport_IsSendAllowed(context, frame, frame_len) == 0U) {
        SensorSafeTransport_Increment(&context->tx_blocked_count);
        context->last_result = SENSOR_SAFE_TX_BLOCKED;
        if (context->violation_callback != NULL) {
            context->mode = SENSOR_SAFE_TRANSPORT_DISABLED;
            (void)context->violation_callback(
                context->violation_bus_context, SENSOR_SAFE_TX_BLOCKED);
        }
        return SENSOR_SAFE_TX_BLOCKED;
    }

    result = context->ops.send(context->ops.platform_context, frame, frame_len);
    context->last_result = result;
    if (result == SENSOR_SAFE_OK) {
        SensorSafeTransport_Increment(&context->tx_count);
    } else {
        SensorSafeTransport_Increment(&context->platform_error_count);
    }
    return result;
}

/*
 * 函数用途：通过平台回调读取一个完整候选帧，不解释或生成时间戳。
 * 调用场景：控制响应轮询或平台接收适配器使用。
 * 关键约束：仅串行任务上下文可调用，平台回调可在 timeout_ms 内等待，不得从 ISR/DMA 直接进入；调用方必须另外提供同帧 SOF 和 complete 时间。
 */
SensorSafeResult SensorSafeTransport_Receive(
    SensorSafeTransportContext *context,
    uint8_t *frame,
    size_t frame_capacity,
    size_t *frame_len,
    uint32_t timeout_ms)
{
    SensorSafeResult result;

    if ((context == NULL) || (frame == NULL) || (frame_len == NULL) ||
        (frame_capacity == 0U) || (timeout_ms == 0U)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    *frame_len = 0U;
    /* 禁用态不允许接收路径暗中恢复通信。 */
    if (context->mode == SENSOR_SAFE_TRANSPORT_DISABLED) {
        context->last_result = SENSOR_SAFE_STATE_ERROR;
        return SENSOR_SAFE_STATE_ERROR;
    }
    result = context->ops.receive(context->ops.platform_context, frame,
                                  frame_capacity, frame_len, timeout_ms);
    context->last_result = result;
    if (result == SENSOR_SAFE_OK) {
        /* 平台声称成功却给出非法长度属于适配层故障，清零长度避免上层误用缓冲区。 */
        if ((*frame_len == 0U) || (*frame_len > frame_capacity)) {
            *frame_len = 0U;
            SensorSafeTransport_Increment(&context->platform_error_count);
            context->last_result = SENSOR_SAFE_BAD_LENGTH;
            return SENSOR_SAFE_BAD_LENGTH;
        }
        SensorSafeTransport_Increment(&context->rx_count);
    } else if (result != SENSOR_SAFE_TIMEOUT) {
        SensorSafeTransport_Increment(&context->platform_error_count);
    } else { /* No action. */ }
    return result;
}
