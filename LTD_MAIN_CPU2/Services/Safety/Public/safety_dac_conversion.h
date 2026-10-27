#ifndef SAFETY_DAC_CONVERSION_H
#define SAFETY_DAC_CONVERSION_H

#include <stdint.h>

#define SAFETY_DAC_CURRENT_MIN_MA_X1000 UINT32_C(3200)
#define SAFETY_DAC_CURRENT_MAX_MA_X1000 UINT32_C(24000)
#define SAFETY_DAC_FULL_SCALE UINT32_C(65535)

/*
 * 函数用途：把微安整数电流限幅并舍入为 AD5421 的 16 位 DAC 码。
 * 调用场景：普通驱动与安全部分共用的纯换算；不阻塞、不打印、不访问硬件。
 * 关键约束：3.2～24 mA 限幅沿用原驱动规则，不验证安全目标或授予输出权限。
 */
uint16_t SafetyDacConversion_CurrentToCode(uint32_t current_mA_x1000);

#endif
