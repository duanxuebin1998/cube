/*
 * 模块职责：固定内存的 USART6 SensorSafe 软件端口，不拥有生产或交接资格。
 * 执行边界：ISR只记录字节、取时、重挂接收和锁存错误；组帧及Service均在线程。
 * 限制：同步 TX 预算由实际资格提供方约束；当前未获准时不执行任何硬件访问。
 */
#include "Platform/sensor_safe_uart6.h"
#include "Platform/sensor_safe_uart6_rx.h"
#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
#include "app_sensor_safe_hello_probe.h"
#endif
#if (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
#include "Profiles/sensor_safe_profile_dm4.h"
#endif

#include "Core/sensor_safe_frame.h"
#include "Profiles/sensor_safe_profile.h"
#include "sensor_uart6_owner.h"
#include "usart.h"

#include <string.h>
#include "conditional_logic.h"

#define SENSOR_SAFE_UART6_BYTE_QUEUE_CAPACITY 256U

#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
typedef enum {
    SENSOR_SAFE_PROBE_RECEIVE_NORMAL = 0,
    SENSOR_SAFE_PROBE_RECEIVE_STOP_ACK,
    SENSOR_SAFE_PROBE_RECEIVE_STOP_SILENCE
} SensorSafeProbeReceiveMode;
#endif

typedef struct {
    uint64_t captured_at_ms;
    uint32_t generation;
    uint8_t byte;
} SensorSafeUart6CapturedByte;

struct SensorSafeTransportPlatformContext {
    SensorSafeUart6ClockFn clock;
    SensorSafeUart6ClockContext *clock_context;
    SensorSafeUart6AuthorityFn authority;
    SensorSafeUart6AuthorityContext *authority_context;
    const SensorSafeProfileContract *contract;
    uint32_t tx_budget_ms;
    uint32_t generation;
#if (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
    uint8_t candidate_communication;
#endif
#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
    uint8_t hello_probe_active;
    uint8_t hello_probe_allow_start;
    uint64_t hello_probe_last_io_ms;
    SensorSafeProbeReceiveMode hello_probe_receive_mode;
    uint64_t hello_probe_stop_sof_ms;
    uint8_t hello_probe_stop_used;
    uint8_t hello_probe_stop_frame[24];
#endif
    uint64_t last_capture_ms;
    SensorSafeUart6Event event;
    SensorSafeUart6CapturedByte byte_queue[SENSOR_SAFE_UART6_BYTE_QUEUE_CAPACITY];
    volatile uint16_t byte_head;
    volatile uint16_t byte_tail;
    volatile uint16_t byte_count;
    uint32_t wire_baud_rate;
    SensorSafeUart6RxAssembler receive;
    uint8_t rx_byte;
    volatile uint8_t event_ready;
    volatile uint8_t prepared;
    volatile uint8_t active;
    volatile uint8_t rx_armed;
    volatile uint8_t faulted;
};

static SensorSafeTransportPlatformContext s_uart6;

/* 线程收发不能在阻断 HAL 时基的执行域内调用。 */
static uint8_t SensorSafeUart6_IsThread(void)
{
    return (((__get_IPSR() == 0U) && (__get_PRIMASK() == 0U) &&
                     (__get_BASEPRI() == 0U) && (__get_FAULTMASK() == 0U)) ? 1U : 0U);
}

/* 首先检查不可变生产合同，未准入时不读取 owner 或 UART 寄存器。 */
static SensorSafeResult SensorSafeUart6_CheckAdmission(void)
{
#if (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
    /* 候选只由显式测量或台架接管设置；仍须原真实UART所有权及每次代次核验。 */
    if (s_uart6.candidate_communication == 1U && s_uart6.contract != NULL &&
        s_uart6.contract->production_admitted == 0U) { return SENSOR_SAFE_OK; }
#endif
    if ((s_uart6.contract == NULL) ||
        (s_uart6.contract->production_admitted != 1U)) {
        return SENSOR_SAFE_PROFILE_NOT_ADMITTED;
    }
    return SENSOR_SAFE_OK;
}

/* 已接管后每次访问都向实际权威复核同一代次，不在此签发权限。 */
static SensorSafeResult SensorSafeUart6_CheckAccess(void)
{
    uint32_t generation = 0U;
    SensorSafeResult result = SensorSafeUart6_CheckAdmission();

    if (result != SENSOR_SAFE_OK) {
        return result;
    }
    if ((s_uart6.active == 0U) || (s_uart6.faulted != 0U) ||
        (s_uart6.authority == NULL) || (s_uart6.generation == 0U)) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    result = s_uart6.authority(s_uart6.authority_context,
                               s_uart6.generation, &generation);
    if (result != SENSOR_SAFE_OK) {
        return result;
    }
    if (((((
            ((((
                (((generation != s_uart6.generation)) ? 1 : (((generation == 0U)) ? 1 : 0))) != 0)) ? 1 : ((((
                ((
                    (SensorUart6Owner_Is(SENSOR_UART6_OWNER_SENSOR_SAFE) == 0U)) ? 1 : ((((
                    ((
                        (s_uart6.wire_baud_rate != 9600U)) ? 1 : ((
                        (huart6.Init.BaudRate != s_uart6.wire_baud_rate)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : ((((
            ((((
                ((
                    (huart6.Init.WordLength != UART_WORDLENGTH_8B)) ? 1 : ((
                    (huart6.Init.StopBits != UART_STOPBITS_1)) ? 1 : 0))) != 0)) ? 1 : ((((
                ((
                    (huart6.Init.Parity != UART_PARITY_NONE)) ? 1 : ((((
                    (((s_uart6.active == 0U)) ? 1 : (((s_uart6.faulted != 0U)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : 0))) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    return SENSOR_SAFE_OK;
}

/* 同帧时间只来自共享时钟；失败不拿线程时间反推或填补 SOF。 */
static uint8_t SensorSafeUart6_CaptureTime(uint64_t *now_ms)
{
    uint64_t captured = 0U;
    uint32_t primask;
    uint8_t valid = 0U;

    primask = __get_PRIMASK();
    __disable_irq();
    /* 时钟回调只读RAM且ISR-safe；防止线程取时后被ISR抢占再误判为回退。 */
    if (((((
            (((now_ms != NULL)) ? (((s_uart6.clock != NULL)) ? 1 : 0) : 0)) != 0)) ? ((((
            ((
                (s_uart6.clock(s_uart6.clock_context, &captured) == 1U)) ? ((((
                (((captured != UINT64_MAX)) ? (((captured >= s_uart6.last_capture_ms)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) {
        valid = 1U;
        s_uart6.last_capture_ms = captured;
        *now_ms = captured;
    }
    __set_PRIMASK(primask);
    return valid;
}

/* 首错废弃未消费字节；ISR不改线程的半帧对象，也不填补失效时间。 */
static void SensorSafeUart6_LatchError(SensorSafeResult result, uint64_t now_ms,
    uint8_t timestamp_valid)
{
    const uint32_t primask = __get_PRIMASK();

    __disable_irq();
    if (s_uart6.faulted == 0U) {
        (void)memset(&s_uart6.event, 0, sizeof(s_uart6.event));
        s_uart6.event.kind = SENSOR_SAFE_UART6_EVENT_ERROR;
        s_uart6.event.result = result;
        s_uart6.event.generation = s_uart6.generation;
        s_uart6.event.timestamp_valid = timestamp_valid;
        if (timestamp_valid == 1U) {
            s_uart6.event.rx_complete_time_ms = now_ms;
        }
        s_uart6.event_ready = 1U;
    }
    s_uart6.byte_head = 0U;
    s_uart6.byte_tail = 0U;
    s_uart6.byte_count = 0U;
    /* 故障只关闭访问，不结清已经接管的 owner/RX/TX 收尾义务。 */
    s_uart6.rx_armed = 0U;
    s_uart6.faulted = 1U;
    __set_PRIMASK(primask);
    /* 中断路径禁止打印。串口关闭时可观察本次异常、事件就绪状态、代次、时钟有效性、观测时间、接收挂接状态和访问故障。
     * 待取事件结果仅在 event_ready 为 1 时有效。 */
}

/* HAL 单字节 IT 已在完成回调前恢复 READY；只有原资格仍有效才重挂。 */
static SensorSafeResult SensorSafeUart6_ArmReceive(void)
{
    SensorSafeResult result = SensorSafeUart6_CheckAccess();

    if (result != SENSOR_SAFE_OK) {
        return result;
    }
    s_uart6.rx_armed = 1U;
    if (HAL_UART_Receive_IT(&huart6, &s_uart6.rx_byte, 1U) != HAL_OK) {
        s_uart6.rx_armed = 0U;
        return SENSOR_SAFE_STATE_ERROR;
    }
    return SENSOR_SAFE_OK;
}

/* 同步发送返回 OK 才表示 HAL 已确认 TC，不把 IT 排队当作真实发送完成。 */
static SensorSafeResult SensorSafeUart6_Send(
    SensorSafeTransportPlatformContext *context,
    const uint8_t *frame, size_t frame_len)
{
    SensorSafeResult result;
    HAL_StatusTypeDef status;
    uint64_t now_ms = 0U;

    if ((context != &s_uart6) || (frame == NULL) || (frame_len == 0U) ||
        (frame_len > SENSOR_SAFE_CTRL_MAX_FRAME_LEN)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    result = SensorSafeUart6_CheckAdmission();
    if (result != SENSOR_SAFE_OK) {
        return result;
    }
    if ((SensorSafeUart6_IsThread() == 0U) || (s_uart6.tx_budget_ms == 0U) ||
        (s_uart6.tx_budget_ms == HAL_MAX_DELAY)) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    result = SensorSafeUart6_CheckAccess();
    if (result != SENSOR_SAFE_OK) {
        return result;
    }
    status = HAL_UART_Transmit(&huart6, frame, (uint16_t)frame_len,
                               s_uart6.tx_budget_ms);
    result = (status == HAL_OK) ? SENSOR_SAFE_OK :
             ((status == HAL_TIMEOUT) ? SENSOR_SAFE_TIMEOUT : SENSOR_SAFE_STATE_ERROR);
    if (result == SENSOR_SAFE_OK) {
        result = SensorSafeUart6_CheckAccess();
    }
    if (result != SENSOR_SAFE_OK) {
        const uint8_t timestamp_valid = SensorSafeUart6_CaptureTime(&now_ms);
        SensorSafeUart6_LatchError(result, now_ms, timestamp_valid);
    }
    return result;
}

/* 仅消费已经完整封存的事件，不轮询等待，不用调用时刻充当 SOF。 */
static SensorSafeResult SensorSafeUart6_Receive(
    SensorSafeTransportPlatformContext *context,
    uint8_t *frame, size_t frame_capacity, size_t *frame_len,
    uint32_t timeout_ms)
{
    SensorSafeUart6Event event;
    SensorSafeResult result;

    if (frame_len != NULL) {
        *frame_len = 0U;
    }
    if ((context != &s_uart6) || (frame == NULL) || (frame_len == NULL) ||
        (frame_capacity == 0U) || (timeout_ms == 0U)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    result = SensorSafeUart6_CheckAdmission();
    if (result != SENSOR_SAFE_OK) {
        return result;
    }
    result = SensorSafeUart6_TakeEvent(&event);
    if (result != SENSOR_SAFE_OK) {
        return result;
    }
    if (event.kind == SENSOR_SAFE_UART6_EVENT_ERROR) {
        return event.result;
    }
    if ((event.kind != SENSOR_SAFE_UART6_EVENT_FRAME) ||
        (event.frame_len > frame_capacity)) {
        return SENSOR_SAFE_BUFFER_TOO_SMALL;
    }
    (void)memcpy(frame, event.frame, event.frame_len);
    *frame_len = event.frame_len;
    return SENSOR_SAFE_OK;
}

SensorSafeResult SensorSafeUart6_Prepare(
    SensorSafeUart6ClockFn read_clock, SensorSafeUart6ClockContext *clock_context,
    SensorSafeUart6AuthorityFn authority, SensorSafeUart6AuthorityContext *authority_context,
    uint32_t tx_budget_ms)
{
    if ((read_clock == NULL) || (s_uart6.prepared != 0U)) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    (void)memset(&s_uart6, 0, sizeof(s_uart6));
    s_uart6.clock = read_clock;
    s_uart6.clock_context = clock_context;
    s_uart6.authority = authority;
    s_uart6.authority_context = authority_context;
    s_uart6.tx_budget_ms = tx_budget_ms;
    s_uart6.prepared = 1U;
    return SENSOR_SAFE_OK;
}

SensorSafeResult SensorSafeUart6_GetOps(SensorSafeTransportOps *ops)
{
    if ((ops == NULL) || (s_uart6.prepared == 0U)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    ops->send = &SensorSafeUart6_Send;
    ops->receive = &SensorSafeUart6_Receive;
    ops->platform_context = &s_uart6;
    return SENSOR_SAFE_OK;
}

SensorSafeResult SensorSafeUart6_GetTxBudget(uint32_t *out_budget_ms)
{
    if (out_budget_ms == NULL) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    *out_budget_ms = 0U;
    if ((s_uart6.prepared == 0U) || (s_uart6.tx_budget_ms == 0U) ||
        (s_uart6.tx_budget_ms == HAL_MAX_DELAY)) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    *out_budget_ms = s_uart6.tx_budget_ms;
    return SENSOR_SAFE_OK;
}

/* 原生产接管和显式台架通信共用同一所有权、HAL接收及收尾实现。 */
static SensorSafeResult SensorSafeUart6_ActivateContract(
    const SensorSafeProfileContract *contract, uint8_t candidate_communication)
{
    uint32_t generation = 0U;
    uint64_t now_ms = 0U;
    SensorSafeResult result;
    if ((SensorSafeUart6_IsThread() == 0U) || (s_uart6.prepared == 0U) ||
        (s_uart6.active != 0U) || (s_uart6.faulted != 0U) ||
        (s_uart6.authority == NULL) || (s_uart6.tx_budget_ms == 0U) ||
        (s_uart6.tx_budget_ms == HAL_MAX_DELAY)) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    result = s_uart6.authority(s_uart6.authority_context, 0U, &generation);
    if ((result != SENSOR_SAFE_OK) || (generation == 0U)) {
        return (result == SENSOR_SAFE_OK) ? SENSOR_SAFE_STATE_ERROR : result;
    }
    if (SensorSafeUart6_CaptureTime(&now_ms) == 0U) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    /* 当前SensorSafe线合同为USART6 9600/8N1；不重配外设，也不接收未知格式。 */
    if ((huart6.Instance != USART6) || (huart6.Init.BaudRate != 9600U) ||
        (huart6.Init.WordLength != UART_WORDLENGTH_8B) ||
        (huart6.Init.StopBits != UART_STOPBITS_1) ||
        (huart6.Init.Parity != UART_PARITY_NONE)) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    result = SensorSafeUart6Rx_Init(&s_uart6.receive, huart6.Init.BaudRate, generation);
    if (result != SENSOR_SAFE_OK) {
        return result;
    }
    s_uart6.receive.wire_format_version = contract->wire_format_version;
#if (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
    /* 实际预留交接在深度一提升为安全owner；调用入口已分别核生产或候选合同，上方已核真实权威。 */
    if (SensorUart6Owner_Transition(SENSOR_UART6_OWNER_ENGINEERING_HANDOVER,
                                  SENSOR_UART6_OWNER_SENSOR_SAFE) == 0U) {
        return SENSOR_SAFE_BUSY;
    }
#else
    if (SensorUart6Owner_Acquire(SENSOR_UART6_OWNER_SENSOR_SAFE) == 0U) {
        return SENSOR_SAFE_BUSY;
    }
#endif
    s_uart6.contract = contract;
#if (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
    s_uart6.candidate_communication = candidate_communication;
#else
    (void)candidate_communication;
#endif
#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
    s_uart6.hello_probe_active = 0U;
    s_uart6.hello_probe_allow_start = 0U;
    s_uart6.hello_probe_last_io_ms = now_ms;
#endif
    s_uart6.wire_baud_rate = huart6.Init.BaudRate;
    s_uart6.generation = generation;
    s_uart6.active = 1U;
    result = SensorSafeUart6_ArmReceive();
    if (result != SENSOR_SAFE_OK) {
        SensorSafeUart6_LatchError(result, now_ms, 1U);
    }
    return result;
}

/* 原入口仍先查生产准入；拒绝时不访问owner或外设。 */
SensorSafeResult SensorSafeUart6_Activate(const SensorSafeProfileKey *profile_key)
{
    const SensorSafeProfileContract *contract = NULL;
    SensorSafeResult result = SensorSafeProfile_Lookup(profile_key, 1U, &contract);
    return (result == SENSOR_SAFE_OK) ? SensorSafeUart6_ActivateContract(contract, 0U) : result;
}

#if (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
/* 通信台架和完整测量共用同一清理；只处理旧接收状态，不重置已锁存故障。 */
SensorSafeResult SensorSafeUart6_PrepareHandover(
    uint32_t idle_guard_ms, uint32_t budget_ms, uint64_t *now_ms, bool (*cancelled)(void))
{
    const uint32_t flags = USART_SR_RXNE | USART_SR_ORE | USART_SR_NE | USART_SR_FE | USART_SR_PE | USART_SR_IDLE;
    uint64_t started, quiet_since;
    uint32_t generation = 0U;
    if (now_ms == NULL || idle_guard_ms == 0U || budget_ms <= idle_guard_ms || budget_ms == UINT32_MAX ||
        SensorSafeUart6_IsThread() != 1U || s_uart6.prepared != 1U || s_uart6.active != 0U ||
        s_uart6.faulted != 0U || s_uart6.authority == NULL ||
        s_uart6.authority(s_uart6.authority_context, 0U, &generation) != SENSOR_SAFE_OK || generation == 0U ||
        SensorUart6Owner_Is(SENSOR_UART6_OWNER_ENGINEERING_HANDOVER) != 1U ||
        huart6.Instance != USART6 || huart6.gState != HAL_UART_STATE_READY || huart6.RxState != HAL_UART_STATE_READY ||
        (huart6.Instance->CR3 & (USART_CR3_DMAR | USART_CR3_DMAT | USART_CR3_EIE)) != 0U ||
        (huart6.Instance->CR1 & (USART_CR1_RXNEIE | USART_CR1_PEIE | USART_CR1_IDLEIE)) != 0U ||
        SensorSafeUart6_CaptureTime(now_ms) != 1U) { return SENSOR_SAFE_STATE_ERROR; }
    started = *now_ms; quiet_since = started;
    while (*now_ms - started < budget_ms) {
        const uint32_t status = huart6.Instance->SR;
        if ((status & flags) != 0U) {
            /* SR后读DR清旧RXNE/ORE/NE/FE/PE/IDLE；此时没有活动RX/DMA。 */
            const volatile uint32_t discarded_data = huart6.Instance->DR;
            (void)discarded_data;
            quiet_since = *now_ms;
        }
        if (cancelled != NULL && cancelled()) { return SENSOR_SAFE_BUSY; }
        if (*now_ms - quiet_since >= idle_guard_ms) { return SENSOR_SAFE_OK; }
        HAL_Delay(1U);
        if (SensorSafeUart6_CaptureTime(now_ms) != 1U) { return SENSOR_SAFE_STATE_ERROR; }
    }
    return SENSOR_SAFE_TIMEOUT;
}

/*
 * HELLO清场和STOP共用真实帧间判断：上一完整帧已结束不代表下一帧尚未开始。
 * 只读队列、半帧和RXNE；调用方继续消费原接收事件，并遵守原动作截止及STOP窗口。
 */
SensorSafeResult SensorSafeUart6_CheckControlIdle(
    uint64_t last_frame_complete_ms, uint64_t now_ms)
{
    SensorSafeResult result;
    uint32_t primask;
    if (SensorSafeUart6_IsThread() != 1U || now_ms < last_frame_complete_ms) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    result = SensorSafeUart6_CheckAccess();
    if (result != SENSOR_SAFE_OK) { return result; }
    primask = __get_PRIMASK();
    __disable_irq();
#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
    if (s_uart6.hello_probe_receive_mode == SENSOR_SAFE_PROBE_RECEIVE_STOP_ACK &&
        s_uart6.hello_probe_last_io_ms > last_frame_complete_ms) {
        last_frame_complete_ms = s_uart6.hello_probe_last_io_ms;
    }
#endif
    if (s_uart6.faulted != 0U) {
        result = SENSOR_SAFE_STATE_ERROR;
    } else if (s_uart6.byte_count != 0U || s_uart6.receive.partial_length != 0U ||
               s_uart6.event_ready != 0U || (huart6.Instance->SR & USART_SR_RXNE) != 0U ||
               now_ms < last_frame_complete_ms ||
               now_ms - last_frame_complete_ms < s_uart6.contract->timing.bus_idle_guard_ms) {
        result = SENSOR_SAFE_BUSY;
    }
    __set_PRIMASK(primask);
    return result;
}

#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
/* 仅独立Debug显式通信入口；不改变生产Profile，不签发运动或输出资格。 */
SensorSafeResult SensorSafeUart6_ActivateCandidate(const SensorSafeProfileKey *profile_key)
{
    const SensorSafeProfileContract *contract = NULL;
    SensorSafeResult result = SensorSafeProfile_Lookup(profile_key, 0U, &contract);
    return (result == SENSOR_SAFE_OK) ? SensorSafeUart6_ActivateCandidateContract(contract) : result;
}
#endif

/* 显式测量选定的候选契约仍要通过一致性和真实线路归属检查。 */
SensorSafeResult SensorSafeUart6_ActivateCandidateContract(const SensorSafeProfileContract *contract)
{
    SensorSafeResult result;

    if ((contract == NULL) || (contract->production_admitted != 0U)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
#if defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)
    result = SensorSafeProfileDm4_CheckMeasurementContract(contract);
#else
    result = SensorSafeProfile_ValidateContract(contract, 0U);
#endif
    return (result == SENSOR_SAFE_OK) ? SensorSafeUart6_ActivateContract(contract, 1U) : result;
}
#endif

/* 函数用途：报告尚未结清的接管状态；不做 owner 或硬件访问。 */
uint8_t SensorSafeUart6_IsActive(void)
{
    return (((s_uart6.prepared != 0U) && (s_uart6.active != 0U)) ? 1U : 0U);
}

#if (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
/* 应用线程短临界区读取真实UART资源，不消费SR/DR、不取票、不等待或打印。 */
SensorSafeResult SensorSafeUart6_ReadEngineeringResourceSnapshot(
    SensorSafeUart6EngineeringResourceSnapshot *out_snapshot)
{
    uint32_t primask;
    if (out_snapshot == NULL) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    (void)memset(out_snapshot, 0, sizeof(*out_snapshot));
    if (SensorSafeUart6_IsThread() == 0U) { return SENSOR_SAFE_STATE_ERROR; }

    primask = __get_PRIMASK();
    __disable_irq();
    if ((s_uart6.prepared != 1U) || (huart6.Instance != USART6)) {
        __set_PRIMASK(primask);
        return SENSOR_SAFE_STATE_ERROR;
    }
    /* 同时观察IT接收与DMA控制位；无DMA或单次空队列不能证明释放完成。 */
    out_snapshot->prepared = s_uart6.prepared;
    out_snapshot->active = s_uart6.active;
    out_snapshot->rx_armed = s_uart6.rx_armed;
    out_snapshot->faulted = s_uart6.faulted;
    out_snapshot->generation = s_uart6.generation;
    out_snapshot->uart_owner = (uint32_t)SensorUart6Owner_Get();
    out_snapshot->byte_count = s_uart6.byte_count;
    out_snapshot->event_ready = s_uart6.event_ready;
    out_snapshot->partial_length = s_uart6.receive.partial_length;
    out_snapshot->hal_gstate = (uint32_t)huart6.gState;
    out_snapshot->hal_rxstate = (uint32_t)huart6.RxState;
    out_snapshot->usart_cr1 = huart6.Instance->CR1;
    out_snapshot->usart_cr3 = huart6.Instance->CR3;
    out_snapshot->observation_valid = 1U;
    __set_PRIMASK(primask);
    return SENSOR_SAFE_OK;
}
#endif

#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
/* 显式探测接管复用原真实owner和接收器。只有完整台架通信入口允许功能2 START。 */
SensorSafeResult SensorSafeUart6_ActivateHelloProbe(
    const SensorSafeProfileKey *profile_key, uint8_t allow_start)
{
    SensorSafeResult result = SensorSafeUart6_ActivateCandidate(profile_key);
    uint64_t now_ms = 0U;
    uint32_t primask;
    if (result == SENSOR_SAFE_OK) {
        if (SensorSafeUart6_CaptureTime(&now_ms) == 0U) { return SENSOR_SAFE_STATE_ERROR; }
        primask = __get_PRIMASK(); __disable_irq();
        s_uart6.hello_probe_last_io_ms = now_ms;
        s_uart6.hello_probe_active = 1U;
        s_uart6.hello_probe_allow_start = allow_start;
        s_uart6.hello_probe_receive_mode = SENSOR_SAFE_PROBE_RECEIVE_NORMAL;
        __set_PRIMASK(primask);
    }
    return result;
}

/* 保留UART故障和原字节队列，只结束功能2快报的组帧。 */
SensorSafeResult SensorSafeUart6_BeginHelloProbeStop(void)
{
    if (SensorSafeUart6_IsThread() == 0U || s_uart6.hello_probe_active != 1U ||
        s_uart6.hello_probe_allow_start != 1U ||
        SensorSafeUart6_CheckAccess() != SENSOR_SAFE_OK) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    SensorSafeUart6Rx_ClearPartial(&s_uart6.receive);
    s_uart6.hello_probe_allow_start = 0U;
    s_uart6.hello_probe_stop_used = 0U;
    s_uart6.hello_probe_receive_mode = SENSOR_SAFE_PROBE_RECEIVE_STOP_ACK;
    return SENSOR_SAFE_OK;
}

/* 上层完成STOP应答校验后，任何后续实收字节都使静默观察失败。 */
SensorSafeResult SensorSafeUart6_ObserveHelloProbeStopSilence(void)
{
    if (SensorSafeUart6_IsThread() == 0U ||
        s_uart6.hello_probe_receive_mode != SENSOR_SAFE_PROBE_RECEIVE_STOP_ACK ||
        SensorSafeUart6_CheckAccess() != SENSOR_SAFE_OK) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    s_uart6.hello_probe_receive_mode = SENSOR_SAFE_PROBE_RECEIVE_STOP_SILENCE;
    return SENSOR_SAFE_OK;
}

/* 只提取定长控制应答候选，快报残余数据不进入测量解码。 */
static SensorSafeResult SensorSafeUart6_ScanProbeStopAck(const SensorSafeUart6CapturedByte *captured,
    SensorSafeUart6Event *event)
{
    static const uint8_t prefix[] = {SENSOR_SAFE_SOF0, SENSOR_SAFE_SOF1, SENSOR_SAFE_CTRL_RSP_FRAME_TYPE, 24U};
    uint8_t used = s_uart6.hello_probe_stop_used;
    if (used < sizeof(prefix) && captured->byte != prefix[used]) { used = 0U; }
    if (used == 0U && captured->byte != SENSOR_SAFE_SOF0) {
        s_uart6.hello_probe_stop_used = 0U;
        return SENSOR_SAFE_TIMEOUT;
    }
    if (used == 0U) { s_uart6.hello_probe_stop_sof_ms = captured->captured_at_ms; }
    s_uart6.hello_probe_stop_frame[used++] = captured->byte;
    s_uart6.hello_probe_stop_used = used;
    if (used < sizeof(s_uart6.hello_probe_stop_frame)) { return SENSOR_SAFE_TIMEOUT; }

    s_uart6.hello_probe_stop_used = 0U;
    event->kind = SENSOR_SAFE_UART6_EVENT_FRAME;
    event->generation = captured->generation;
    event->timestamp_valid = 1U;
    event->rx_sof_time_ms = s_uart6.hello_probe_stop_sof_ms;
    event->rx_complete_time_ms = captured->captured_at_ms;
    event->frame_len = sizeof(s_uart6.hello_probe_stop_frame);
    (void)memcpy(event->frame, s_uart6.hello_probe_stop_frame, event->frame_len);
    return SENSOR_SAFE_OK;
}

/* 按台架入口限定0x03命令、长度和功能，复用真实owner与有界发送。 */
SensorSafeResult SensorSafeUart6_SendHelloProbeControl(const uint8_t *frame, size_t frame_len)
{
    SensorSafeResult result;
    uint64_t now_ms = 0U;
    uint32_t primask;
    if (SensorSafeUart6_IsThread() == 0U || s_uart6.hello_probe_active != 1U ||
        frame == NULL || (frame_len != 32U && frame_len != 24U && frame_len != 36U) || frame[3] != frame_len ||
        frame[0] != SENSOR_SAFE_SOF0 || frame[1] != SENSOR_SAFE_SOF1 ||
        frame[2] != SENSOR_SAFE_CTRL_REQ_FRAME_TYPE || frame[4] != SENSOR_SAFE_CPU2_ADDRESS ||
        frame[5] == 0U || frame[5] == SENSOR_SAFE_CPU2_ADDRESS || frame[5] == 0xFFU ||
        frame[6] != SENSOR_SAFE_SSC1_PROBE_WIRE_VERSION ||
        (s_uart6.hello_probe_receive_mode != SENSOR_SAFE_PROBE_RECEIVE_NORMAL &&
         (s_uart6.hello_probe_receive_mode != SENSOR_SAFE_PROBE_RECEIVE_STOP_ACK ||
          frame[7] != (uint8_t)SENSOR_SAFE_CMD_STOP_STREAM)) ||
        !((frame[7] == (uint8_t)SENSOR_SAFE_CMD_HELLO && frame_len == 32U) ||
          (frame[7] == (uint8_t)SENSOR_SAFE_CMD_STOP_STREAM && frame_len == 24U) ||
          (s_uart6.hello_probe_allow_start == 1U && frame_len == 36U &&
           frame[7] == (uint8_t)SENSOR_SAFE_CMD_START_STREAM &&
           frame[23] == SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER))) {
        return SENSOR_SAFE_TX_BLOCKED;
    }
    s_uart6.hello_probe_stop_used = 0U;
    result = SensorSafeUart6_Send(&s_uart6, frame, frame_len);
    if (result == SENSOR_SAFE_OK && SensorSafeUart6_CaptureTime(&now_ms) == 1U) {
        primask = __get_PRIMASK(); __disable_irq();
        if (now_ms > s_uart6.hello_probe_last_io_ms) { s_uart6.hello_probe_last_io_ms = now_ms; }
        __set_PRIMASK(primask);
    } else if (result == SENSOR_SAFE_OK) { result = SENSOR_SAFE_STATE_ERROR; }
    return result;
}

#endif

/* 只读取持有本端口Ops的实际服务；远端静默和本地关闭是分别完成的义务。 */
static uint8_t SensorSafeUart6_ServiceStopped(const SensorSafeServiceContext *service)
{
    size_t local_index;
    if ((service == NULL) || (service->initialized == 0U) ||
        (service->transport.ops.platform_context != &s_uart6) ||
        (service->transport.ops.send != &SensorSafeUart6_Send) ||
        (service->transport.ops.receive != &SensorSafeUart6_Receive) ||
        ((service->bus.state != SENSOR_SAFE_BUS_CONTROL_READY)
#if (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
         /* 沿原STOP完成的OFFLINE静默事实交回；不能单凭枚举值释放资源。 */
         && (service->bus.state != SENSOR_SAFE_BUS_OFFLINE)
#endif
        ) ||
        (service->bus.active_endpoint_index != SENSOR_SAFE_ENDPOINT_NONE) ||
        (service->bus.pending.active != 0U) || (service->bus.silence_pending != 0U) ||
        (service->monitor.valid != 0U) || (service->monitor.armed != 0U)) {
        return 0U;
    }
    for (local_index = 0U; local_index < SENSOR_SAFE_ENDPOINT_COUNT; local_index++) {
        if ((service->bus.endpoints[local_index].configured != 0U) &&
            (service->bus.endpoints[local_index].silent_confirmed == 0U)) {
            return 0U;
        }
    }
    return 1U;
}

/* 普通服务仍凭原停止事实；独立探测从不发START，仅按实际最后收发后700ms静默归还借用。 */
static uint8_t SensorSafeUart6_ReleaseReady(const SensorSafeServiceContext *service)
{
#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
    if (s_uart6.hello_probe_active == 1U) {
        uint64_t now_ms = 0U;
        return (uint8_t)(service == NULL && SensorSafeUart6_CaptureTime(&now_ms) == 1U &&
            now_ms >= s_uart6.hello_probe_last_io_ms && now_ms - s_uart6.hello_probe_last_io_ms >= 700U);
    }
#endif
    return SensorSafeUart6_ServiceStopped(service);
}

/* 应用线程在原恢复截止内释放已证明静默的IT接收；不清SR/DR、不伪造普通恢复成功。 */
static SensorSafeResult SensorSafeUart6_DeactivateChecked(
    const SensorSafeServiceContext *service, uint64_t absolute_deadline_ms)
{
    const uint32_t receive_flags = USART_SR_RXNE | USART_SR_ORE | USART_SR_NE |
                                   USART_SR_FE | USART_SR_PE;
    uint32_t primask;
    uint64_t now_ms = 0U;
    HAL_StatusTypeDef hal_result;
    SensorSafeResult result = SensorSafeUart6_CheckAdmission();

    if (result != SENSOR_SAFE_OK) { return result; }
#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
    if (service == NULL && s_uart6.hello_probe_active == 1U && SensorSafeUart6_ReleaseReady(NULL) == 0U) {
        return SENSOR_SAFE_BUSY;
    }
#endif
    if ((SensorSafeUart6_IsThread() == 0U) || (absolute_deadline_ms == 0U) ||
        (absolute_deadline_ms == UINT64_MAX) ||
        (SensorSafeUart6_ReleaseReady(service) == 0U)) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    result = SensorSafeUart6_CheckAccess();
    if (result != SENSOR_SAFE_OK) { return result; }
    primask = __get_PRIMASK();
    __disable_irq();
    result = SensorSafeUart6_CheckAccess();
    if ((result != SENSOR_SAFE_OK) || (s_uart6.event_ready != 0U) ||
        (s_uart6.byte_count != 0U) ||
        (s_uart6.receive.partial_length != 0U) ||
        (SensorSafeUart6_ReleaseReady(service) == 0U)) {
        __set_PRIMASK(primask);
        return (result != SENSOR_SAFE_OK) ? result : SENSOR_SAFE_BUSY;
    }
    if ((SensorSafeUart6_CaptureTime(&now_ms) == 0U) ||
        (now_ms >= absolute_deadline_ms)) {
        __set_PRIMASK(primask);
        return SENSOR_SAFE_DEADLINE_EXPIRED;
    }
    /* 本端口只用IT；发现DMA、发送在途或未消费硬件字节时不尝试清掉证据。 */
    if (((huart6.Instance->CR3 & (USART_CR3_DMAR | USART_CR3_DMAT)) != 0U) ||
        (huart6.gState != HAL_UART_STATE_READY) ||
        ((huart6.Instance->SR & receive_flags) != 0U)) {
        __set_PRIMASK(primask);
        return SENSOR_SAFE_BUSY;
    }
    /* 在已排除DMA的本IT路径，HAL只关闭接收中断并同步恢复RxState，不清SR/DR。 */
    hal_result = HAL_UART_AbortReceive(&huart6);
    if ((hal_result != HAL_OK) || (huart6.RxState != HAL_UART_STATE_READY) ||
        ((huart6.Instance->CR1 & (USART_CR1_RXNEIE | USART_CR1_PEIE | USART_CR1_IDLEIE)) != 0U) ||
        ((huart6.Instance->CR3 & (USART_CR3_DMAR | USART_CR3_EIE)) != 0U) ||
        ((huart6.Instance->SR & receive_flags) != 0U)) {
        s_uart6.rx_armed = 0U;
        s_uart6.faulted = 1U;
        __set_PRIMASK(primask);
        return (hal_result == HAL_TIMEOUT) ? SENSOR_SAFE_TIMEOUT : SENSOR_SAFE_STATE_ERROR;
    }
    if (((
            (SensorSafeUart6_CaptureTime(&now_ms) == 0U)) ? 1 : ((((
            ((
                (now_ms >= absolute_deadline_ms)) ? 1 : ((
                (SensorSafeUart6_CheckAccess() != SENSOR_SAFE_OK)) ? 1 : 0))) != 0)) ? 1 : 0))) {
        s_uart6.rx_armed = 0U;
        s_uart6.faulted = 1U;
        __set_PRIMASK(primask);
        return SENSOR_SAFE_STATE_ERROR;
    }
    if (((
            (SensorUart6Owner_Release(SENSOR_UART6_OWNER_SENSOR_SAFE) == 0U)) ? 1 : ((
            (SensorUart6Owner_Get() != SENSOR_UART6_OWNER_NONE)) ? 1 : 0))) {
        s_uart6.rx_armed = 0U;
        s_uart6.faulted = 1U;
        __set_PRIMASK(primask);
        return SENSOR_SAFE_STATE_ERROR;
    }
    s_uart6.rx_armed = 0U;
    s_uart6.active = 0U;
#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
    s_uart6.hello_probe_active = 0U;
    s_uart6.hello_probe_allow_start = 0U;
    s_uart6.hello_probe_receive_mode = SENSOR_SAFE_PROBE_RECEIVE_NORMAL;
#endif
    __set_PRIMASK(primask);
    return SENSOR_SAFE_OK;
}

/* 生产/既有服务入口仍要求实际服务对象，不接受探测静默代替停止回执。 */
SensorSafeResult SensorSafeUart6_DeactivateForService(
    const SensorSafeServiceContext *service, uint64_t absolute_deadline_ms)
{
    if (service == NULL) { return SENSOR_SAFE_STATE_ERROR; }
    return SensorSafeUart6_DeactivateChecked(service, absolute_deadline_ms);
}

#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
/* 仅显式探测接管可用；队列/半帧/HAL和owner归还继续共用原实现。 */
SensorSafeResult SensorSafeUart6_DeactivateHelloProbe(uint64_t absolute_deadline_ms)
{
    if (s_uart6.hello_probe_active != 1U) { return SENSOR_SAFE_STATE_ERROR; }
    return SensorSafeUart6_DeactivateChecked(NULL, absolute_deadline_ms);
}
#endif

/* 以下半帧对象只由线程操作；ISR只拥有字节队列及首错槽。 */
static void SensorSafeUart6_ClearPartial(void)
{
    SensorSafeUart6Rx_ClearPartial(&s_uart6.receive);
}

static SensorSafeResult SensorSafeUart6_TakeLatchedError(SensorSafeUart6Event *event)
{
    uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (s_uart6.event_ready == 0U) {
        __set_PRIMASK(primask);
        SensorSafeUart6_ClearPartial();
        return SENSOR_SAFE_STATE_ERROR;
    }
    *event = s_uart6.event;
    (void)memset(&s_uart6.event, 0, sizeof(s_uart6.event));
    s_uart6.event_ready = 0U;
    __set_PRIMASK(primask);
    SensorSafeUart6_ClearPartial();
    /* 无真实完成时间时直接让上层锁住服务，不提交一个假的帧尝试时间。 */
    return (event->timestamp_valid == 1U) ? SENSOR_SAFE_OK : SENSOR_SAFE_STATE_ERROR;
}

static SensorSafeResult SensorSafeUart6_ThreadError(SensorSafeResult result,
    uint64_t captured_at_ms, uint8_t timestamp_valid, SensorSafeUart6Event *event)
{
    SensorSafeUart6_LatchError(result, captured_at_ms, timestamp_valid);
    return SensorSafeUart6_TakeLatchedError(event);
}

/* 返回0表示队列暂空，2表示首错已经使队列失效。 */
static uint8_t SensorSafeUart6_PopByte(SensorSafeUart6CapturedByte *captured)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    if (s_uart6.faulted != 0U) {
        __set_PRIMASK(primask);
        return 2U;
    }
    if (s_uart6.byte_count == 0U) {
        __set_PRIMASK(primask);
        return 0U;
    }
    *captured = s_uart6.byte_queue[s_uart6.byte_tail];
    s_uart6.byte_tail = (uint16_t)((s_uart6.byte_tail + 1U) % SENSOR_SAFE_UART6_BYTE_QUEUE_CAPACITY);
    s_uart6.byte_count -= 1U;
    __set_PRIMASK(primask);
    return 1U;
}

#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
/* 独立台架按真实捕获时刻取原字节，仍使用同一 UART 所有权和接收代次。 */
SensorSafeResult SensorSafeUart6_TakeHelloProbeByte(uint8_t *byte, uint64_t *captured_at_ms)
{
    SensorSafeUart6CapturedByte captured;
    uint8_t popped;

    if (byte == NULL || captured_at_ms == NULL || SensorSafeUart6_IsThread() == 0U ||
        s_uart6.hello_probe_active != 1U ||
        s_uart6.hello_probe_allow_start != 1U ||
        s_uart6.hello_probe_receive_mode != SENSOR_SAFE_PROBE_RECEIVE_NORMAL ||
        s_uart6.receive.partial_length != 0U) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    popped = SensorSafeUart6_PopByte(&captured);
    if (popped == 2U) {
        SensorSafeUart6Event error;
        SensorSafeResult result = SensorSafeUart6_TakeLatchedError(&error);
        return result == SENSOR_SAFE_OK ? error.result : result;
    }
    if (SensorSafeUart6_CheckAccess() != SENSOR_SAFE_OK) { return SENSOR_SAFE_STATE_ERROR; }
    if (popped == 0U) { return SENSOR_SAFE_TIMEOUT; }
    if (captured.generation != s_uart6.generation) { return SENSOR_SAFE_STATE_ERROR; }
    *byte = captured.byte;
    *captured_at_ms = captured.captured_at_ms;
    return SENSOR_SAFE_OK;
}
#endif

SensorSafeResult SensorSafeUart6_TakeEvent(SensorSafeUart6Event *event)
{
    SensorSafeUart6CapturedByte captured = {0};
    SensorSafeResult result;
    uint64_t now_ms = 0U;
    uint32_t primask;
    uint8_t popped;

    if (event == NULL) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    (void)memset(event, 0, sizeof(*event));
    if (SensorSafeUart6_IsThread() == 0U) { return SENSOR_SAFE_STATE_ERROR; }
    result = SensorSafeUart6_CheckAdmission();
    if (result != SENSOR_SAFE_OK) { return result; }
    if (s_uart6.faulted != 0U) { return SensorSafeUart6_TakeLatchedError(event); }
    result = SensorSafeUart6_CheckAccess();
    if (result != SENSOR_SAFE_OK) {
        const uint8_t valid = SensorSafeUart6_CaptureTime(&now_ms);
        return SensorSafeUart6_ThreadError(result, now_ms, valid, event);
    }
    for (;;) {
        /* 每次循环入口只出队一次，TIMEOUT继续时仍重新取下一个字节。 */
        popped = SensorSafeUart6_PopByte(&captured);
        if (popped == 0U) { break; }
        if (popped == 2U) { return SensorSafeUart6_TakeLatchedError(event); }
#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
        if (s_uart6.hello_probe_receive_mode == SENSOR_SAFE_PROBE_RECEIVE_STOP_SILENCE) {
            return SensorSafeUart6_ThreadError(SENSOR_SAFE_STATE_ERROR, captured.captured_at_ms, 1U, event);
        }
        if (s_uart6.hello_probe_receive_mode == SENSOR_SAFE_PROBE_RECEIVE_STOP_ACK) {
            result = SensorSafeUart6_ScanProbeStopAck(&captured, event);
        } else
#endif
        {
            /* 软件DM4源复用该纯字节接收器。 */
            result = SensorSafeUart6Rx_PushByte(&s_uart6.receive, captured.byte,
                captured.captured_at_ms, captured.generation, event);
        }
        if (result == SENSOR_SAFE_TIMEOUT) { continue; }
        if (result != SENSOR_SAFE_OK) {
            return SensorSafeUart6_ThreadError(result,
                captured.captured_at_ms, 1U, event);
        }
        if (event->kind == SENSOR_SAFE_UART6_EVENT_FRAME) {
            if (SensorSafeUart6_CaptureTime(&now_ms) == 0U) {
                return SensorSafeUart6_ThreadError(SENSOR_SAFE_STATE_ERROR, 0U, 0U, event);
            }
            primask = __get_PRIMASK();
            __disable_irq();
            result = SensorSafeUart6_CheckAccess();
            __set_PRIMASK(primask);
            if (result != SENSOR_SAFE_OK) {
                return SensorSafeUart6_ThreadError(result, now_ms, 1U, event);
            }
            return SENSOR_SAFE_OK;
        }
    }
    if (SensorSafeUart6_CaptureTime(&now_ms) == 0U) {
        return SensorSafeUart6_ThreadError(SENSOR_SAFE_STATE_ERROR, 0U, 0U, event);
    }
    if (s_uart6.faulted != 0U) { return SensorSafeUart6_TakeLatchedError(event); }
    result = SensorSafeUart6Rx_Poll(&s_uart6.receive, now_ms, event);
    if (result != SENSOR_SAFE_TIMEOUT) {
        return SensorSafeUart6_ThreadError(result, now_ms, 1U, event);
    }
    return SENSOR_SAFE_TIMEOUT;
}

uint8_t SensorSafeUart6_OnRxCompleteFromIsr(void)
{
    uint64_t now_ms = 0U;
    SensorSafeResult result;
    uint32_t primask;

    if ((SensorSafeUart6_CheckAdmission() != SENSOR_SAFE_OK) ||
        (s_uart6.active == 0U)) { return 0U; }
    /* 时间就是本字节真实完成回调的时刻；不补偏移、不延迟到线程取时。 */
    if (SensorSafeUart6_CaptureTime(&now_ms) == 0U) {
        SensorSafeUart6_LatchError(SENSOR_SAFE_STATE_ERROR, 0U, 0U);
        return 1U;
    }
    result = SensorSafeUart6_CheckAccess();
    if ((result != SENSOR_SAFE_OK) || (s_uart6.rx_armed == 0U)) {
        const uint8_t handled = SensorUart6Owner_Is(SENSOR_UART6_OWNER_SENSOR_SAFE);
        SensorSafeUart6_LatchError(
            (result == SENSOR_SAFE_OK) ? SENSOR_SAFE_STATE_ERROR : result, now_ms, 1U);
        return handled;
    }
    s_uart6.rx_armed = 0U;
    primask = __get_PRIMASK();
    __disable_irq();
    if (s_uart6.byte_count >= SENSOR_SAFE_UART6_BYTE_QUEUE_CAPACITY) {
        __set_PRIMASK(primask);
        SensorSafeUart6_LatchError(SENSOR_SAFE_BUFFER_TOO_SMALL, now_ms, 1U);
        return 1U;
    }
#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
    if (s_uart6.hello_probe_active == 1U) { s_uart6.hello_probe_last_io_ms = now_ms; }
#endif
    s_uart6.byte_queue[s_uart6.byte_head].byte = s_uart6.rx_byte;
    s_uart6.byte_queue[s_uart6.byte_head].captured_at_ms = now_ms;
    s_uart6.byte_queue[s_uart6.byte_head].generation = s_uart6.generation;
    s_uart6.byte_head = (uint16_t)((s_uart6.byte_head + 1U) % SENSOR_SAFE_UART6_BYTE_QUEUE_CAPACITY);
    s_uart6.byte_count += 1U;
    __set_PRIMASK(primask);
    result = SensorSafeUart6_ArmReceive();
    if (result != SENSOR_SAFE_OK) { SensorSafeUart6_LatchError(result, now_ms, 1U); }
    return 1U;
}

/* 硬件错误和异步终止均废弃当前候选；不借错误回调恢复普通或安全接收。 */
uint8_t SensorSafeUart6_OnErrorFromIsr(void)
{
    uint64_t now_ms = 0U;
    SensorSafeResult result;
    uint8_t handled;

    if ((SensorSafeUart6_CheckAdmission() != SENSOR_SAFE_OK) ||
        (s_uart6.active == 0U)) {
        return 0U;
    }
    result = SensorSafeUart6_CheckAccess();
    handled = SensorUart6Owner_Is(SENSOR_UART6_OWNER_SENSOR_SAFE);
    const uint8_t timestamp_valid = SensorSafeUart6_CaptureTime(&now_ms);
    SensorSafeUart6_LatchError(
        (result == SENSOR_SAFE_OK) ? SENSOR_SAFE_STATE_ERROR : result, now_ms, timestamp_valid);
    return handled;
}

/* 意外 abort 不是成功收帧或交接证明，保持故障关闭。 */
uint8_t SensorSafeUart6_OnAbortCompleteFromIsr(void)
{
    return SensorSafeUart6_OnErrorFromIsr();
}
