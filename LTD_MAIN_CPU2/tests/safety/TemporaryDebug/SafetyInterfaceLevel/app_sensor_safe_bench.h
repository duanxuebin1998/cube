/* 独立Debug的SSB通信与ILFLOW测量流程台架；试跑不授产品安全准入或AO/DO资格。 */
#ifndef APP_SENSOR_SAFE_BENCH_H_
#define APP_SENSOR_SAFE_BENCH_H_

#include <stdint.h>

#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
#include "Protocols/SensorSafe/Core/sensor_safe_endpoint.h"

/* 独立 Debug 空闲 V4 交互态读取 V6.32 配对数据，由安全 HELLO 和 START 独立核验。 */
SensorSafeResult AppSensorSafeBench_ReadV632Endpoint(
    SensorSafeEndpointConfig *endpoint, SensorSafeProfileContract *profile);

/* 纯RAM读取，可在线程或TIM4调用，不执行I/O或授票。 */
uint8_t AppSensorSafeBench_OutputsSuspended(void);
/* SSB只通信；ILFLOW运行真实测量/运动，AO/DO暂停；ILFLOWOFF恢复后台输出。 */
uint8_t AppSensorSafeBench_ProcessCommand(const uint8_t *command);
#endif

#endif
