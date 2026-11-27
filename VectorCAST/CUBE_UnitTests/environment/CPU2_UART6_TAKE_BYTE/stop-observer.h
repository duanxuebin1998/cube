#include <stdio.h>
/* VectorCAST-only clock and HAL boundary for the current real UART6 module. */
static uint64_t Probe_Observed[27];
static uint64_t Probe_Now;
static uint32_t Probe_Tx;
static uint32_t Probe_Rx;
static uint32_t Probe_Abort;
static uint32_t Probe_Timeout;
static uint16_t Probe_Length;
static uint8_t Probe_Opcode;
static uint8_t Probe_ClockValid;
static uint8_t *Probe_RxStore;
static HAL_StatusTypeDef Probe_TxStatus;
static HAL_StatusTypeDef Probe_AbortStatus;

static uint8_t Probe_Clock(void *context, uint64_t *time)
{
    (void)context;
    if (Probe_ClockValid != 1U) { return 0U; }
    *time = Probe_Now;
    return 1U;
}

static SensorSafeResult Probe_Authority(void *context, uint32_t expected, uint32_t *value)
{
    (void)context;
    *value = 7U;
    return (expected == 0U || expected == 7U) ? SENSOR_SAFE_OK : SENSOR_SAFE_STATE_ERROR;
}

static HAL_StatusTypeDef Probe_Receive(UART_HandleTypeDef *port, uint8_t *bytes, uint16_t count)
{
    if (port != &huart6 || bytes == NULL || count != 1U) { return HAL_ERROR; }
    ++Probe_Rx;
    Probe_RxStore = bytes;
    port->RxState = HAL_UART_STATE_BUSY_RX;
    port->Instance->CR1 |= USART_CR1_RXNEIE;
    return HAL_OK;
}

static HAL_StatusTypeDef Probe_Transmit(UART_HandleTypeDef *port, const uint8_t *bytes, uint16_t count, uint32_t timeout)
{
    if (port != &huart6 || bytes == NULL) { return HAL_ERROR; }
    ++Probe_Tx;
    Probe_Length = count;
    Probe_Opcode = bytes[7U];
    Probe_Timeout = timeout;
    return Probe_TxStatus;
}

static HAL_StatusTypeDef Probe_AbortReceive(UART_HandleTypeDef *port)
{
    if (port != &huart6) { return HAL_ERROR; }
    ++Probe_Abort;
    if (Probe_AbortStatus != HAL_OK) { return Probe_AbortStatus; }
    port->RxState = HAL_UART_STATE_READY;
    port->Instance->CR1 &= ~(USART_CR1_RXNEIE | USART_CR1_PEIE | USART_CR1_IDLEIE);
    port->Instance->CR3 &= ~(USART_CR3_DMAR | USART_CR3_EIE);
    return HAL_OK;
}

static SensorSafeResult Probe_Prepare(void)
{
    (void)memset(Probe_Observed, 0, sizeof(Probe_Observed));
    Probe_Now = 1000U;
    Probe_ClockValid = 1U;
    Probe_TxStatus = HAL_OK;
    Probe_AbortStatus = HAL_OK;
    Probe_RxStore = NULL;
    Probe_Abort = 0U;
    Probe_Tx = 0U;
    Probe_Rx = 0U;
    Probe_Length = 0U;
    Probe_Opcode = 0U;
    Probe_Timeout = 0U;
    Uart6Ports_Reset();
    (void)memset(&huart6, 0, sizeof(huart6));
    (void)memset(&Uart6Ports_Usart6, 0, sizeof(Uart6Ports_Usart6));
    huart6.Instance = &Uart6Ports_Usart6;
    huart6.Init.BaudRate = 9600U;
    huart6.Init.WordLength = UART_WORDLENGTH_8B;
    huart6.Init.Parity = UART_PARITY_NONE;
    huart6.Init.StopBits = UART_STOPBITS_1;
    huart6.RxState = HAL_UART_STATE_READY;
    huart6.gState = HAL_UART_STATE_READY;
    Uart6Ports_GetHooks()->HAL_UART_Receive_IT = &Probe_Receive;
    Uart6Ports_GetHooks()->HAL_UART_Transmit = &Probe_Transmit;
    Uart6Ports_GetHooks()->HAL_UART_AbortReceive = &Probe_AbortReceive;
    return SensorSafeUart6_Prepare(&Probe_Clock, NULL, &Probe_Authority, NULL, 12U);
}


static const uint8_t Stop_Request[24] = { 0xa5U, 0x5aU, 0xc1U, 0x18U, 0x01U, 0x10U, 0x03U, 0x21U, 0x03U, 0x00U, 0x00U, 0x00U, 0xd4U, 0xc3U, 0xb2U, 0xa1U, 0x04U, 0x03U, 0x02U, 0x01U, 0xd0U, 0x50U, 0xccU, 0x9fU };
static const uint8_t Stop_Ack[24] = { 0xa5U, 0x5aU, 0xc2U, 0x18U, 0x10U, 0x01U, 0x03U, 0x21U, 0x03U, 0x00U, 0x00U, 0x00U, 0xd4U, 0xc3U, 0xb2U, 0xa1U, 0x04U, 0x03U, 0x02U, 0x01U, 0xdbU, 0x68U, 0x55U, 0x69U };
static const uint8_t Stop_Start[36] = { 0xa5U, 0x5aU, 0xc1U, 0x24U, 0x01U, 0x10U, 0x03U, 0x20U, 0x02U, 0x00U, 0x00U, 0x00U, 0xd4U, 0xc3U, 0xb2U, 0xa1U, 0x04U, 0x03U, 0x02U, 0x01U, 0x01U, 0x01U, 0x02U, 0x02U, 0xcbU, 0x7eU, 0x97U, 0x90U, 0x1bU, 0x58U, 0x17U, 0xaaU, 0x03U, 0x3aU, 0x57U, 0x4aU };
static const uint8_t Stop_Hello[32] = { 0xa5U, 0x5aU, 0xc1U, 0x20U, 0x01U, 0x10U, 0x03U, 0x01U, 0x01U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x00U, 0x01U, 0x01U, 0x00U, 0x00U, 0x04U, 0x03U, 0x02U, 0x01U, 0x36U, 0xd9U, 0x79U, 0xb3U };

static const SensorSafeProfileKey Stop_Profile = {1U, 1U, 2U, 2U};

static void Stop_Begin(uint8_t allow_start)
{
    Probe_Observed[0] = Probe_Prepare();
    Probe_Observed[1] = SensorUart6Owner_Acquire(SENSOR_UART6_OWNER_ENGINEERING_HANDOVER);
    Probe_Observed[2] = SensorSafeUart6_ActivateHelloProbe(&Stop_Profile, allow_start);
}

static unsigned int Stop_ReceiveBytes(const uint8_t *bytes, size_t count, uint64_t first_ms)
{
    unsigned int handled = 0U;
    size_t index;
    for (index = 0U; index < count; ++index) {
        if (Probe_RxStore == NULL) { break; }
        Probe_Now = first_ms + index;
        *Probe_RxStore = bytes[index];
        huart6.RxState = HAL_UART_STATE_READY;
        Uart6Ports_GetCpuContext()->ipsr = 53U;
        handled += SensorSafeUart6_OnRxCompleteFromIsr();
        Uart6Ports_GetCpuContext()->ipsr = 0U;
    }
    return handled;
}

static void Stop_SnapshotEvent(const SensorSafeUart6Event *event, size_t index)
{
    Probe_Observed[index] = event->kind;
    Probe_Observed[index + 1U] = event->frame_len;
    Probe_Observed[index + 2U] = event->generation;
    Probe_Observed[index + 3U] = event->timestamp_valid;
    Probe_Observed[index + 4U] = event->rx_sof_time_ms;
    Probe_Observed[index + 5U] = event->rx_complete_time_ms;
    Probe_Observed[index + 6U] = (event->frame_len == sizeof(Stop_Ack) &&
        memcmp(event->frame, Stop_Ack, sizeof(Stop_Ack)) == 0) ? 1U : 0U;
}

static void Stop_RejectHelloOnly(void)
{
    Stop_Begin(0U);
    Probe_Observed[3] = SensorSafeUart6_ObserveHelloProbeStopSilence();
    Probe_Observed[4] = SensorSafeUart6_BeginHelloProbeStop();
    Probe_Observed[5] = Probe_Tx;
    Probe_Observed[6] = SensorUart6Owner_Get();
}

static void Stop_TxPhase(void)
{
    Stop_Begin(1U);
    Uart6Ports_GetCpuContext()->ipsr = 53U;
    Probe_Observed[3] = SensorSafeUart6_BeginHelloProbeStop();
    Uart6Ports_GetCpuContext()->ipsr = 0U;
    Probe_Observed[4] = SensorSafeUart6_BeginHelloProbeStop();
    Probe_Observed[5] = SensorSafeUart6_BeginHelloProbeStop();
    Probe_Observed[6] = SensorSafeUart6_SendHelloProbeControl(Stop_Start, sizeof(Stop_Start));
    Probe_Observed[7] = SensorSafeUart6_SendHelloProbeControl(Stop_Hello, sizeof(Stop_Hello));
    Probe_Now = 1100U;
    Probe_Observed[8] = SensorSafeUart6_SendHelloProbeControl(Stop_Request, sizeof(Stop_Request));
    Probe_Observed[9] = Probe_Tx;
    Probe_Observed[10] = Probe_Length;
    Probe_Observed[11] = Probe_Timeout;
    Probe_Observed[12] = Probe_Opcode;
}

static void Stop_QueuedTailAndRelease(void)
{
    static const uint8_t partial[] = {0xa5U, 0x5aU};
    static const uint8_t tail[] = {0xa2U, 0x5cU, 0x02U};
    SensorSafeUart6Event event;
    Stop_Begin(1U);
    Probe_Observed[3] = Stop_ReceiveBytes(partial, sizeof(partial), 1020U);
    Probe_Observed[4] = SensorSafeUart6_TakeEvent(&event);
    Probe_Observed[5] = s_uart6.receive.partial_length;
    Probe_Observed[6] = Stop_ReceiveBytes(tail, sizeof(tail), 1022U);
    Probe_Observed[7] = SensorSafeUart6_BeginHelloProbeStop();
    Probe_Observed[8] = s_uart6.receive.partial_length;
    Probe_Observed[9] = s_uart6.byte_count;
    Probe_Now = 1100U;
    Probe_Observed[10] = SensorSafeUart6_SendHelloProbeControl(Stop_Request, sizeof(Stop_Request));
    Probe_Observed[11] = Stop_ReceiveBytes(Stop_Ack, sizeof(Stop_Ack), 1110U);
    Probe_Observed[12] = SensorSafeUart6_TakeEvent(&event);
    Stop_SnapshotEvent(&event, 13U);
    Probe_Observed[20] = SensorSafeUart6_ObserveHelloProbeStopSilence();
    Probe_Now = 1832U;
    Probe_Observed[21] = SensorSafeUart6_DeactivateHelloProbe(2000U);
    Probe_Observed[22] = SensorUart6Owner_Get();
    Probe_Observed[23] = Probe_Abort;
    Probe_Now = 1833U;
    Probe_Observed[24] = SensorSafeUart6_DeactivateHelloProbe(2000U);
    Probe_Observed[25] = SensorUart6Owner_Get();
    Probe_Observed[26] = Probe_Abort;
}

static void Stop_ResyncAcrossCalls(void)
{
    static const uint8_t rejected[] = {0xa5U, 0x5aU, 0xa2U, 0x5cU,
                                       0xa5U, 0x5aU, 0xc2U, 0x19U, 0xa5U};
    SensorSafeUart6Event event;
    Stop_Begin(1U);
    Probe_Observed[3] = SensorSafeUart6_BeginHelloProbeStop();
    Probe_Observed[4] = Stop_ReceiveBytes(rejected, sizeof(rejected), 1100U);
    Probe_Observed[5] = SensorSafeUart6_TakeEvent(&event);
    Probe_Observed[6] = event.kind;
    Probe_Observed[7] = Stop_ReceiveBytes(Stop_Ack, 8U, 1110U);
    Probe_Observed[8] = SensorSafeUart6_TakeEvent(&event);
    Probe_Observed[9] = event.kind;
    Probe_Observed[10] = Stop_ReceiveBytes(Stop_Ack + 8U, sizeof(Stop_Ack) - 8U, 1118U);
    Probe_Observed[11] = SensorSafeUart6_TakeEvent(&event);
    Stop_SnapshotEvent(&event, 12U);
    Probe_Observed[19] = SensorSafeUart6_TakeEvent(&event);
}

static void Stop_NoByteWhileSilent(void)
{
    SensorSafeUart6Event event;
    Stop_Begin(1U);
    Probe_Observed[3] = SensorSafeUart6_BeginHelloProbeStop();
    Probe_Observed[4] = Stop_ReceiveBytes(Stop_Ack, sizeof(Stop_Ack), 1100U);
    Probe_Observed[5] = SensorSafeUart6_TakeEvent(&event);
    Probe_Observed[6] = SensorSafeUart6_ObserveHelloProbeStopSilence();
    Probe_Observed[7] = SensorSafeUart6_ObserveHelloProbeStopSilence();
    Probe_Observed[8] = SensorSafeUart6_SendHelloProbeControl(Stop_Request, sizeof(Stop_Request));
    Probe_Now = 1300U;
    Probe_Observed[9] = SensorSafeUart6_TakeEvent(&event);
    Probe_Observed[10] = event.kind;
    Probe_Observed[11] = s_uart6.faulted;
    Probe_Observed[12] = SensorUart6Owner_Get();
}

static void Stop_ByteWhileSilent(void)
{
    static const uint8_t violation[] = {0xa5U};
    SensorSafeUart6Event event;
    Stop_Begin(1U);
    Probe_Observed[3] = SensorSafeUart6_BeginHelloProbeStop();
    Probe_Observed[4] = Stop_ReceiveBytes(Stop_Ack, sizeof(Stop_Ack), 1100U);
    Probe_Observed[5] = SensorSafeUart6_TakeEvent(&event);
    Probe_Observed[6] = SensorSafeUart6_ObserveHelloProbeStopSilence();
    Probe_Observed[7] = Stop_ReceiveBytes(violation, sizeof(violation), 1124U);
    Probe_Observed[8] = SensorSafeUart6_TakeEvent(&event);
    Probe_Observed[9] = event.kind;
    Probe_Observed[10] = event.result;
    Probe_Observed[11] = event.timestamp_valid;
    Probe_Observed[12] = event.rx_complete_time_ms;
    Probe_Observed[13] = s_uart6.faulted;
    Probe_Now = 1824U;
    Probe_Observed[14] = SensorSafeUart6_DeactivateHelloProbe(2000U);
    Probe_Observed[15] = SensorUart6Owner_Get();
    Probe_Observed[16] = Probe_Abort;
}

static void Probe_Emit(const char *name,uint64_t actual,uint64_t expected)
{
    char detail[120];
    (void)sprintf(detail,"actual=%llu expected=%llu",(unsigned long long)actual,(unsigned long long)expected);
    vCAST_UC_WRITE_EXPECTED("",name,actual==expected,detail);
}
