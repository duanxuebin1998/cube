#ifndef UART6_PROTOCOLS_HOST_PREFIX_H
#define UART6_PROTOCOLS_HOST_PREFIX_H
#include "main.h"
#include "uart6_protocols_ports.h"
/* Load original complete declarations before binding host instruction and peripheral boundaries. */
#undef __get_PRIMASK
#define __get_PRIMASK() Uart6Ports_GetPrimask()
#undef __disable_irq
#define __disable_irq() Uart6Ports_DisableIrq()
#undef __enable_irq
#define __enable_irq() Uart6Ports_EnableIrq()
#undef __get_IPSR
#define __get_IPSR() Uart6Ports_GetIpsr()
#undef __get_BASEPRI
#define __get_BASEPRI() Uart6Ports_GetBasepri()
#undef __get_FAULTMASK
#define __get_FAULTMASK() Uart6Ports_GetFaultmask()
#undef __set_PRIMASK
#define __set_PRIMASK(value) Uart6Ports_SetPrimask(value)
#undef USART6
#define USART6 (&Uart6Ports_Usart6)
#define printf Uart6Ports_Printf
#define snprintf Uart6Ports_Snprintf
#endif
