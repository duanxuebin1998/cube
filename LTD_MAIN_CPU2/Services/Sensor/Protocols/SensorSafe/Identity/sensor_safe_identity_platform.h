/*
 * 模块职责：声明 SensorSafe 会话序号存储与 CPU2 FRAM 的平台绑定入口。
 * 调用边界：本层只提供完整读写回调，不解释序号或会话语义。
 */
#ifndef SENSOR_SAFE_IDENTITY_PLATFORM_H_
#define SENSOR_SAFE_IDENTITY_PLATFORM_H_

#include "Identity/sensor_safe_identity.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 函数用途：组装 SensorSafe 会话序号模块使用的 FRAM 平台回调。
 * 调用场景：CPU2 SensorSafe 服务初始化之前。
 * 关键约束：只填写函数表，不读取或修改 FRAM。
 */
void SensorSafeIdentityPlatform_GetOps(SensorSafeIdentityOps *ops);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_SAFE_IDENTITY_PLATFORM_H_ */
