/*
 * 模块职责：声明物理传感器类型到唯一普通业务驱动操作表的解析接口。
 * 类型边界：DSM、V3和DM4互斥；SensorSafe安全通信报文格式0x02（V2）不复用普通业务驱动表。
 * 生命周期：返回只读静态操作表，调用方不得修改或释放。
 */
#ifndef SENSOR_DRIVER_REGISTRY_H_
/* 本头文件的包含保护标记。 */
#define SENSOR_DRIVER_REGISTRY_H_

#include <stdint.h>

#include "sensor_driver.h"

/*
 * 函数用途：根据物理传感器类型返回唯一普通业务驱动操作表。
 * 调用场景：SensorRuntime刷新当前运行驱动时调用。
 * 关键约束：DM4始终使用类型14；SensorSafe报文格式0x02不参与普通上电协议探测。
 */
const SensorDriverOps *SensorDriverRegistry_Resolve(uint32_t sensor_type);

#endif /* SENSOR_DRIVER_REGISTRY_H_ */
