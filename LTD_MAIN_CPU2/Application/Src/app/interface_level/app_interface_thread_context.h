/* 只共用独立Debug中完全相同的线程要求；ISR可调用端口继续保留自己的合同。 */
#ifndef APP_INTERFACE_THREAD_CONTEXT_H_
#define APP_INTERFACE_THREAD_CONTEXT_H_

#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
#include <stdint.h>
#include "stm32f4xx.h"

static inline uint8_t AppInterfaceContext_IsThread(void)
{
    return (uint8_t)((__get_IPSR() == 0U) && (__get_PRIMASK() == 0U) &&
        (__get_BASEPRI() == 0U) && (__get_FAULTMASK() == 0U));
}
#endif

#endif /* APP_INTERFACE_THREAD_CONTEXT_H_ */
