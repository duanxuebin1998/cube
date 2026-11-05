/*
 * 模块职责：按Castagnoli反射多项式计算Safe协议统一使用的CRC32C。
 * 调用边界：只处理连续字节序列，不访问硬件、不分配内存，也不解释帧字段。
 * 兼容约束：初值、多项式、反射方向和末异或均属于冻结线协议，禁止单独修改。
 */
#include "Core/sensor_safe_crc32c.h"

/* 安全协议 CRC32C 初始余数 0xFFFFFFFF。 */
#define SENSOR_SAFE_CRC32C_INIT            0xFFFFFFFFUL
/* 安全协议 CRC32C 最终异或值 0xFFFFFFFF。 */
#define SENSOR_SAFE_CRC32C_XOR_OUT         0xFFFFFFFFUL
/* 安全协议 CRC32C 反射多项式 0x82F63B78；与逐字节低位优先算法配套，不能替换为普通 CRC32 多项式。 */
#define SENSOR_SAFE_CRC32C_REFLECTED_POLY  0x82F63B78UL

/* 接续尚未末异或的CRC余数；初值、末异或及序列化范围仍由原格式决定。 */
uint32_t SensorSafeCrc32c_UpdateByte(uint32_t crc, uint8_t value)
{
    uint8_t bit; uint32_t current_crc = crc;
    current_crc ^= (uint32_t)value;
    for (bit = 0U; bit < 8U; bit++) {
        const uint32_t mask = ((current_crc & 1U) != 0U) ? UINT32_MAX : 0U;
        current_crc = (current_crc >> 1U) ^ (SENSOR_SAFE_CRC32C_REFLECTED_POLY & mask);
    }
    return current_crc;
}

/*
 * 函数用途：按 Castagnoli 反射多项式计算安全通信报文格式 0x02 的 CRC32C。
 * 调用场景：控制帧、快报帧和身份记录在编码或验收前调用。
 * 关键约束：空数据只允许长度为零；本函数不分配内存且不访问硬件。
 */
uint32_t SensorSafeCrc32c_Calculate(const uint8_t *data, size_t length)
{
    uint32_t crc = SENSOR_SAFE_CRC32C_INIT;
    size_t index;

    /* 非零长度却没有数据地址属于调用契约错误，固定返回 0 使上层校验失败。 */
    if ((data == NULL) && (length != 0U)) {
        return 0U;
    }

    for (index = 0U; index < length; index++) {
        crc = SensorSafeCrc32c_UpdateByte(crc, data[index]);
    }

    return crc ^ SENSOR_SAFE_CRC32C_XOR_OUT;
}
