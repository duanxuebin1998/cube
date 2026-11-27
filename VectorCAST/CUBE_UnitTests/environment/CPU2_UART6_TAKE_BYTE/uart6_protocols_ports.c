#include "uart6_protocols_ports.h"
/* Real product declarations and SDK types. Each case initializes all participating state explicitly. */
volatile MeasurementResult g_measurement = {0};
UART_HandleTypeDef huart6 = {0};
volatile int32_t ITM_RxBuffer = ITM_RXBUFFER_EMPTY;
USART_TypeDef Uart6Ports_Usart6 = {0};
DMA_Stream_TypeDef Uart6Ports_DmaRxStream = {0};
DMA_Stream_TypeDef Uart6Ports_DmaTxStream = {0};
DMA_HandleTypeDef Uart6Ports_DmaRxHandle = {0};
DMA_HandleTypeDef Uart6Ports_DmaTxHandle = {0};
typedef struct {
    Uart6PortHooks hooks;
    Uart6CpuContext cpu;
    Uart6PortEventSink event_sink;
    Uart6PortFormatSink format_sink;
    Uart6PortSnprintfSink snprintf_sink;
    uint32_t total_calls;
    uint32_t unconfiguredCalls;
} Uart6PortState;

static Uart6PortState *Uart6Ports_State(void)
{
    static Uart6PortState state = {0};
    return &state;
}

static void Uart6Ports_Enter(uint32_t boundary_id)
{
    Uart6PortState *state = Uart6Ports_State();
    state->total_calls++;
    if (state->event_sink != NULL) {
        state->event_sink(boundary_id);
    }
}

Uart6PortHooks *Uart6Ports_GetHooks(void) { return &Uart6Ports_State()->hooks; }
Uart6CpuContext *Uart6Ports_GetCpuContext(void) { return &Uart6Ports_State()->cpu; }
void Uart6Ports_Reset(void)
{
    /* Product state, UART/DMA pointers and vendor RAM remain explicit per-case setup obligations. */
    memset(Uart6Ports_State(), 0, sizeof(Uart6PortState));
}
void Uart6Ports_SetEventSink(Uart6PortEventSink sink) { Uart6Ports_State()->event_sink = sink; }
void Uart6Ports_SetFormatSink(Uart6PortFormatSink sink) { Uart6Ports_State()->format_sink = sink; }
void Uart6Ports_SetSnprintfSink(Uart6PortSnprintfSink sink) { Uart6Ports_State()->snprintf_sink = sink; }
uint32_t Uart6Ports_GetUnconfiguredCalls(void) { return Uart6Ports_State()->unconfiguredCalls; }
uint32_t Uart6Ports_GetTotalCalls(void) { return Uart6Ports_State()->total_calls; }

int Uart6Ports_Printf(const char *format, ...)
{
    Uart6PortState *state = Uart6Ports_State();
    int result;
    va_list arguments;
    va_start(arguments, format);
    if (state->format_sink != NULL) {
        result = state->format_sink(format, arguments);
    } else {
        state->unconfiguredCalls++;
        result = -1;
    }
    va_end(arguments);
    return result;
}

int Uart6Ports_Snprintf(char *destination, size_t capacity, const char *format, ...)
{
    Uart6PortState *state = Uart6Ports_State();
    int result;
    va_list arguments;
    va_start(arguments, format);
    if (state->snprintf_sink != NULL) {
        result = state->snprintf_sink(destination, capacity, format, arguments);
    } else {
        state->unconfiguredCalls++;
        result = -1;
    }
    va_end(arguments);
    return result;
}
uint32_t Uart6Ports_GetPrimask(void)
{
    Uart6CpuContext *cpu = &Uart6Ports_State()->cpu;
    Uart6Ports_Enter(16U);
    return cpu->primask;
}

void Uart6Ports_DisableIrq(void)
{
    Uart6CpuContext *cpu = &Uart6Ports_State()->cpu;
    Uart6Ports_Enter(17U);
    cpu->primask = 1U;
}

void Uart6Ports_EnableIrq(void)
{
    Uart6CpuContext *cpu = &Uart6Ports_State()->cpu;
    Uart6Ports_Enter(18U);
    cpu->primask = 0U;
}

uint32_t Uart6Ports_GetIpsr(void)
{
    Uart6CpuContext *cpu = &Uart6Ports_State()->cpu;
    Uart6Ports_Enter(19U);
    return cpu->ipsr;
}

uint32_t Uart6Ports_GetBasepri(void)
{
    Uart6CpuContext *cpu = &Uart6Ports_State()->cpu;
    Uart6Ports_Enter(20U);
    return cpu->basepri;
}

uint32_t Uart6Ports_GetFaultmask(void)
{
    Uart6CpuContext *cpu = &Uart6Ports_State()->cpu;
    Uart6Ports_Enter(21U);
    return cpu->faultmask;
}

void Uart6Ports_SetPrimask(uint32_t value)
{
    Uart6CpuContext *cpu = &Uart6Ports_State()->cpu;
    Uart6Ports_Enter(22U);
    cpu->primask = value;
}

uint32_t HAL_GetTick(void)
{
    Uart6PortState *state = Uart6Ports_State();
    Uart6Ports_Enter(0U);
    if (state->hooks.HAL_GetTick != NULL) {
        return state->hooks.HAL_GetTick();
    }
    state->unconfiguredCalls++;
    return (uint32_t){0};
}

void HAL_Delay(uint32_t Delay)
{
    Uart6PortState *state = Uart6Ports_State();
    Uart6Ports_Enter(1U);
    if (state->hooks.HAL_Delay != NULL) {
        state->hooks.HAL_Delay(Delay);
        return;
    }
    state->unconfiguredCalls++;
    return;
}

HAL_StatusTypeDef HAL_UART_Receive(UART_HandleTypeDef *huart, uint8_t *pData, uint16_t Size, uint32_t Timeout)
{
    Uart6PortState *state = Uart6Ports_State();
    Uart6Ports_Enter(2U);
    if (state->hooks.HAL_UART_Receive != NULL) {
        return state->hooks.HAL_UART_Receive(huart, pData, Size, Timeout);
    }
    state->unconfiguredCalls++;
    return HAL_ERROR;
}

HAL_StatusTypeDef HAL_UART_DMAStop(UART_HandleTypeDef *huart)
{
    Uart6PortState *state = Uart6Ports_State();
    Uart6Ports_Enter(3U);
    if (state->hooks.HAL_UART_DMAStop != NULL) {
        return state->hooks.HAL_UART_DMAStop(huart);
    }
    state->unconfiguredCalls++;
    return HAL_ERROR;
}

HAL_StatusTypeDef HAL_UART_Receive_DMA(UART_HandleTypeDef *huart, uint8_t *pData, uint16_t Size)
{
    Uart6PortState *state = Uart6Ports_State();
    Uart6Ports_Enter(4U);
    if (state->hooks.HAL_UART_Receive_DMA != NULL) {
        return state->hooks.HAL_UART_Receive_DMA(huart, pData, Size);
    }
    state->unconfiguredCalls++;
    return HAL_ERROR;
}

HAL_StatusTypeDef HAL_UART_Transmit_DMA(UART_HandleTypeDef *huart, const uint8_t *pData, uint16_t Size)
{
    Uart6PortState *state = Uart6Ports_State();
    Uart6Ports_Enter(5U);
    if (state->hooks.HAL_UART_Transmit_DMA != NULL) {
        return state->hooks.HAL_UART_Transmit_DMA(huart, pData, Size);
    }
    state->unconfiguredCalls++;
    return HAL_ERROR;
}

HAL_StatusTypeDef HAL_UART_Receive_IT(UART_HandleTypeDef *huart, uint8_t *pData, uint16_t Size)
{
    Uart6PortState *state = Uart6Ports_State();
    Uart6Ports_Enter(6U);
    if (state->hooks.HAL_UART_Receive_IT != NULL) {
        return state->hooks.HAL_UART_Receive_IT(huart, pData, Size);
    }
    state->unconfiguredCalls++;
    return HAL_ERROR;
}

HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *huart, const uint8_t *pData, uint16_t Size, uint32_t Timeout)
{
    Uart6PortState *state = Uart6Ports_State();
    Uart6Ports_Enter(7U);
    if (state->hooks.HAL_UART_Transmit != NULL) {
        return state->hooks.HAL_UART_Transmit(huart, pData, Size, Timeout);
    }
    state->unconfiguredCalls++;
    return HAL_ERROR;
}

HAL_StatusTypeDef HAL_UART_AbortReceive(UART_HandleTypeDef *huart)
{
    Uart6PortState *state = Uart6Ports_State();
    Uart6Ports_Enter(8U);
    if (state->hooks.HAL_UART_AbortReceive != NULL) {
        return state->hooks.HAL_UART_AbortReceive(huart);
    }
    state->unconfiguredCalls++;
    return HAL_ERROR;
}

bool HasEffectiveCommandSwitchRequest(void)
{
    Uart6PortState *state = Uart6Ports_State();
    Uart6Ports_Enter(9U);
    if (state->hooks.HasEffectiveCommandSwitchRequest != NULL) {
        return state->hooks.HasEffectiveCommandSwitchRequest();
    }
    state->unconfiguredCalls++;
    return (bool){0};
}

CH9141Uart6LinkState CH9141_AT_GetUart6LinkState(void)
{
    Uart6PortState *state = Uart6Ports_State();
    Uart6Ports_Enter(10U);
    if (state->hooks.CH9141_AT_GetUart6LinkState != NULL) {
        return state->hooks.CH9141_AT_GetUart6LinkState();
    }
    state->unconfiguredCalls++;
    return (CH9141Uart6LinkState){0};
}

uint32_t CH9141_AT_RecoverRssiQuery(void)
{
    Uart6PortState *state = Uart6Ports_State();
    Uart6Ports_Enter(11U);
    if (state->hooks.CH9141_AT_RecoverRssiQuery != NULL) {
        return state->hooks.CH9141_AT_RecoverRssiQuery();
    }
    state->unconfiguredCalls++;
    return (uint32_t){0};
}

void ErrorLog_Recover(const char *module,
                      const char *op,
                      const char *reason,
                      uint32_t attempt,
                      uint32_t max)
{
    Uart6PortState *state = Uart6Ports_State();
    Uart6Ports_Enter(12U);
    if (state->hooks.ErrorLog_Recover != NULL) {
        state->hooks.ErrorLog_Recover(module, op, reason, attempt, max);
        return;
    }
    state->unconfiguredCalls++;
    return;
}

void ErrorLog_Retry(const char *module,
                    const char *op,
                    const char *reason,
                    uint32_t attempt,
                    uint32_t max,
                    uint32_t code)
{
    Uart6PortState *state = Uart6Ports_State();
    Uart6Ports_Enter(13U);
    if (state->hooks.ErrorLog_Retry != NULL) {
        state->hooks.ErrorLog_Retry(module, op, reason, attempt, max, code);
        return;
    }
    state->unconfiguredCalls++;
    return;
}

const char *ErrorLog_GetReasonByCode(uint32_t code)
{
    Uart6PortState *state = Uart6Ports_State();
    Uart6Ports_Enter(14U);
    if (state->hooks.ErrorLog_GetReasonByCode != NULL) {
        return state->hooks.ErrorLog_GetReasonByCode(code);
    }
    state->unconfiguredCalls++;
    return (const char *){0};
}

void ErrorLog_RetryDetail(const char *module,
                          const char *op,
                          const char *reason,
                          uint32_t attempt,
                          uint32_t max,
                          uint32_t code,
                          const char *detail)
{
    Uart6PortState *state = Uart6Ports_State();
    Uart6Ports_Enter(15U);
    if (state->hooks.ErrorLog_RetryDetail != NULL) {
        state->hooks.ErrorLog_RetryDetail(module, op, reason, attempt, max, code, detail);
        return;
    }
    state->unconfiguredCalls++;
    return;
}
