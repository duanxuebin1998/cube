/* 共用USART6 9600/8N1纯字节组帧器，无HAL/资源访问。每字节由调用者提供实际接收完成捕获时间；Init绑定既有接收代次不授票，仅串口线程消费，ISR仍只入字节队列。 */
#ifndef SENSOR_SAFE_UART6_RX_H_
#define SENSOR_SAFE_UART6_RX_H_

#include "Platform/sensor_safe_uart6.h"
#include "Core/sensor_safe_frame.h"

#include <string.h>

typedef struct {
    uint8_t partial[SENSOR_SAFE_MAX_FRAME_LEN];
    uint64_t partial_sof_ms;
    uint64_t partial_last_byte_ms;
    size_t partial_length;
    uint32_t generation;
    uint32_t baud_rate;
    uint8_t expected_length;
    uint8_t faulted;
    uint8_t wire_format_version;
} SensorSafeUart6RxAssembler;

/* 串口线程清本地半帧暂存，不清服务会话或硬件owner。 */
static inline void SensorSafeUart6Rx_ClearPartial(SensorSafeUart6RxAssembler *receiver)
{
    if (receiver != NULL) {
        (void)memset(receiver->partial, 0, sizeof(receiver->partial));
        receiver->partial_length = 0U;
        receiver->expected_length = 0U;
        receiver->partial_sof_ms = 0U;
        receiver->partial_last_byte_ms = 0U;
    }
}

/* 绑定既有接收代次，只初始化纯字节对象，不生成活动票。 */
static inline SensorSafeResult SensorSafeUart6Rx_Init(
    SensorSafeUart6RxAssembler *receiver, uint32_t baud_rate, uint32_t generation)
{
    if ((receiver == NULL) || (baud_rate != 9600U) || (generation == 0U)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    (void)memset(receiver, 0, sizeof(*receiver));
    receiver->baud_rate = baud_rate;
    receiver->generation = generation;
    return SENSOR_SAFE_OK;
}

/* 按原9600/8N1字节时长计算有界组帧预算，不反推SOF。 */
static inline uint64_t SensorSafeUart6Rx_WireBudget(
    const SensorSafeUart6RxAssembler *receiver)
{
    const size_t length = (receiver->expected_length != 0U) ?
        (size_t)receiver->expected_length : (size_t)SENSOR_SAFE_MAX_FRAME_LEN;
    const uint64_t wire_ms = (((uint64_t)length * 10ULL * 1000ULL) +
        (uint64_t)receiver->baud_rate - 1ULL) / (uint64_t)receiver->baud_rate;

    /* SSC1 使用合同定义的整帧上限，线格式从端点装配传入，不从收到的帧推断。 */
    if (receiver->wire_format_version == SENSOR_SAFE_SSC1_WIRE_VERSION) {
        return ((wire_ms + 19ULL) / 10ULL) * 10ULL;
    }
    return wire_ms;
}

/* 保留组帧事件错误并清半帧，不制造完整帧。 */
static inline SensorSafeResult SensorSafeUart6Rx_Fail(
    SensorSafeUart6RxAssembler *receiver, SensorSafeResult reason,
    uint64_t captured_at_ms, SensorSafeUart6Event *event)
{
    (void)memset(event, 0, sizeof(*event));
    event->kind = SENSOR_SAFE_UART6_EVENT_ERROR;
    event->result = reason;
    event->generation = receiver->generation;
    event->timestamp_valid = ((captured_at_ms != UINT64_MAX) ? 1U : 0U);
    if (event->timestamp_valid != 0U) {
        event->rx_complete_time_ms = captured_at_ms;
    }
    receiver->faulted = 1U;
    SensorSafeUart6Rx_ClearPartial(receiver);
    return reason;
}

/* TIMEOUT表示尚无完整事件，OK交候选完整帧；CRC/Profile/会话仍归原SensorSafe消费者。SOF取首个SOF0字节实际接收完成捕获，不反推。 */
static inline SensorSafeResult SensorSafeUart6Rx_PushByte(
    SensorSafeUart6RxAssembler *receiver, uint8_t byte,
    uint64_t captured_at_ms, uint32_t generation, SensorSafeUart6Event *event)
{
    SensorSafeResult result;

    if ((receiver == NULL) || (event == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    (void)memset(event, 0, sizeof(*event));
    if ((receiver->baud_rate != 9600U) || (receiver->generation == 0U) ||
        (receiver->faulted != 0U) || (generation != receiver->generation) ||
        (captured_at_ms == UINT64_MAX) ||
        (receiver->partial_length >= SENSOR_SAFE_MAX_FRAME_LEN) ||
        ((receiver->partial_length != 0U) &&
         (captured_at_ms < receiver->partial_last_byte_ms))) {
        return SensorSafeUart6Rx_Fail(receiver, SENSOR_SAFE_STATE_ERROR,
            captured_at_ms, event);
    }
    if ((receiver->wire_format_version == SENSOR_SAFE_SSC1_WIRE_VERSION) &&
        (receiver->partial_length != 0U) &&
        ((captured_at_ms - receiver->partial_last_byte_ms) > SENSOR_SAFE_SSC1_INTERBYTE_MS)) {
        return SensorSafeUart6Rx_Fail(receiver, SENSOR_SAFE_DEADLINE_EXPIRED, captured_at_ms, event);
    }
    if (receiver->partial_length == 0U) {
        if (byte != SENSOR_SAFE_SOF0) {
            return SensorSafeUart6Rx_Fail(receiver, SENSOR_SAFE_BAD_SOF,
                captured_at_ms, event);
        }
        receiver->partial_sof_ms = captured_at_ms;
    } else if ((receiver->partial_length == 1U) && (byte != SENSOR_SAFE_SOF1)) {
        return SensorSafeUart6Rx_Fail(receiver, SENSOR_SAFE_BAD_SOF,
            captured_at_ms, event);
    } else { /* No action. */ }
    receiver->partial[receiver->partial_length] = byte;
    receiver->partial_length++;
    receiver->partial_last_byte_ms = captured_at_ms;
    if (receiver->partial_length == 4U) {
        result = SensorSafeFrame_PeekLength(receiver->partial,
            receiver->partial_length, &receiver->expected_length);
        if (result != SENSOR_SAFE_OK) {
            return SensorSafeUart6Rx_Fail(receiver, result, captured_at_ms, event);
        }
    }
    if ((captured_at_ms - receiver->partial_sof_ms) >
        SensorSafeUart6Rx_WireBudget(receiver)) {
        return SensorSafeUart6Rx_Fail(receiver, SENSOR_SAFE_DEADLINE_EXPIRED,
            captured_at_ms, event);
    }
    if ((receiver->expected_length != 0U) &&
        (receiver->partial_length == (size_t)receiver->expected_length)) {
        event->kind = SENSOR_SAFE_UART6_EVENT_FRAME;
        event->result = SENSOR_SAFE_OK;
        event->generation = generation;
        event->frame_len = receiver->partial_length;
        (void)memcpy(event->frame, receiver->partial, receiver->partial_length);
        event->rx_sof_time_ms = receiver->partial_sof_ms;
        event->rx_complete_time_ms = captured_at_ms;
        event->timestamp_valid = 1U;
        SensorSafeUart6Rx_ClearPartial(receiver);
        return SENSOR_SAFE_OK;
    }
    return SENSOR_SAFE_TIMEOUT;
}

/* 线程轮询只检查半帧截止，不能制造SOF。 */
static inline SensorSafeResult SensorSafeUart6Rx_Poll(
    SensorSafeUart6RxAssembler *receiver, uint64_t now_ms,
    SensorSafeUart6Event *event)
{
    if ((receiver == NULL) || (event == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    (void)memset(event, 0, sizeof(*event));
    if ((receiver->baud_rate != 9600U) || (receiver->generation == 0U) ||
        (receiver->faulted != 0U) || (now_ms == UINT64_MAX)) {
        return SensorSafeUart6Rx_Fail(receiver, SENSOR_SAFE_STATE_ERROR, now_ms, event);
    }
    if ((receiver->partial_length != 0U) &&
        ((now_ms < receiver->partial_last_byte_ms) ||
         ((receiver->wire_format_version == SENSOR_SAFE_SSC1_WIRE_VERSION) &&
          ((now_ms - receiver->partial_last_byte_ms) > SENSOR_SAFE_SSC1_INTERBYTE_MS)) ||
         ((now_ms - receiver->partial_sof_ms) > SensorSafeUart6Rx_WireBudget(receiver)))) {
        return SensorSafeUart6Rx_Fail(receiver, SENSOR_SAFE_DEADLINE_EXPIRED,
            now_ms, event);
    }
    return SENSOR_SAFE_TIMEOUT;
}

#endif /* SENSOR_SAFE_UART6_RX_H_头文件保护结束。 */
