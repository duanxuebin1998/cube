#ifndef APP_INTERFACE_DM4_PAIR_H_
#define APP_INTERFACE_DM4_PAIR_H_

#include "Protocols/SensorSafe/Core/sensor_safe_endpoint.h"

/* 读取一个 V6.32 实际端点和参数摘要，只在完整配对成功后写入两个输出。 */
SensorSafeResult AppInterfaceDm4Pair_ReadV632Endpoint(
    SensorSafeEndpointConfig *endpoint, SensorSafeProfileContract *out_profile);

#endif
