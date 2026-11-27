#include "stm32f4xx_hal.h"
#include "system_parameter.h"

volatile int32_t ITM_RxBuffer = ITM_RXBUFFER_EMPTY;
volatile DeviceParameters g_deviceParams;
