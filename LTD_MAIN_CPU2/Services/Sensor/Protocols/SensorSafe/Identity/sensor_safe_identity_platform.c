/*
 * 模块职责：把 SensorSafe 会话序号双副本接入 CPU2 的统一 FRAM 事务入口。
 * 并发边界：调用方必须在任务上下文执行，不得从 UART 或 DMA ISR 写 FRAM。
 */
#include "Identity/sensor_safe_identity_platform.h"

#include <limits.h>
#include <string.h>

#include "mb85rs2m.h"

/*
 * 函数用途：通过统一 FRAM 接口完整读取 SensorSafe 会话序号记录。
 * 调用场景：会话序号初始化和写后回读。
 * 关键约束：非法长度或底层事务失败均返回失败，不提供部分记录。
 */
static uint8_t SensorSafeIdentityPlatform_Read(uint32_t address,
                                                 uint8_t *data,
                                                 size_t length)
{
    if ((data == NULL) || (length == 0U) || (length > (uint32_t)UINT16_MAX)) {
        return 0U;
    }
    return (uint8_t)((FRAM_Read(data, address, (uint32_t)length) ==
                      FRAM_STATUS_OK) ? 1U : 0U);
}

/*
 * 函数用途：通过统一 FRAM 接口完整写入 SensorSafe 会话序号记录。
 * 调用场景：会话序号模块预留新的高水位区间。
 * 关键约束：非法长度或底层事务失败均返回失败，由上层禁止 HELLO。
 */
static uint8_t SensorSafeIdentityPlatform_Write(uint32_t address,
                                                  const uint8_t *data,
                                                  size_t length)
{
    if ((data == NULL) || (length == 0U) || (length > (uint32_t)UINT16_MAX)) {
        return 0U;
    }
    return (uint8_t)((FRAM_Write(data, address, (uint32_t)length) ==
                      FRAM_STATUS_OK) ? 1U : 0U);
}

/*
 * 函数用途：提供 SensorSafe 会话序号模块使用的 CPU2 FRAM 操作表。
 * 调用场景：服务初始化并准备恢复持久化 host_nonce 区间时调用。
 * 关键约束：只绑定统一 FRAM 接口，不执行 I/O；必须在任务上下文使用返回回调。
 */
void SensorSafeIdentityPlatform_GetOps(SensorSafeIdentityOps *ops)
{
    if (ops == NULL) {
        return;
    }
    (void)memset(ops, 0, sizeof(*ops));
    ops->read = &SensorSafeIdentityPlatform_Read;
    ops->write = &SensorSafeIdentityPlatform_Write;
}
