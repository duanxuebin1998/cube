/* 32 位外设寄存器访问：保留原 HAL 宏的 volatile 访问次数和读改写语义。 */
#ifndef CUBE_REGISTER_ACCESS_H_
#define CUBE_REGISTER_ACCESS_H_

#include <stdbool.h>
#include <stdint.h>

/* 读取一次寄存器；可用于中断上下文，不等待、不打印。 */
static inline uint32_t CubeRegister_Read32(const volatile uint32_t *reg)
{
    return *reg;
}

/* 清除掩码位；保持一次读取和一次写入，不额外提供跨上下文原子性。 */
static inline void CubeRegister_ClearBits32(volatile uint32_t *reg, uint32_t mask)
{
    *reg &= ~mask;
}

/* 设置掩码位；保持原 HAL 读改写顺序，可在既有外设操作上下文调用。 */
static inline void CubeRegister_SetBits32(volatile uint32_t *reg, uint32_t mask)
{
    *reg |= mask;
}

/* 直接写入一次寄存器；ADC 状态清除必须写入取反掩码，不能改为读改写。 */
static inline void CubeRegister_Write32(volatile uint32_t *reg, uint32_t value)
{
    *reg = value;
}

/* 单次读取后判断掩码是否全部置位，不清除或重读状态寄存器。 */
static inline bool CubeRegister_HasAllBits32(const volatile uint32_t *reg, uint32_t mask)
{
    return ((*reg & mask) == mask);
}

#endif /* CUBE_REGISTER_ACCESS_H_ */
