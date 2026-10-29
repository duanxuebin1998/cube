#ifndef CUBE_CPU2_DATAANALYSIS_MODBUS_H
/* CUBE_CPU2_DATAANALYSIS_MODBUS_H 是本头文件的包含保护标记；首次展开后置位，防止重复包含造成类型或接口重复定义。 */
#define CUBE_CPU2_DATAANALYSIS_MODBUS_H

#include <stdint.h>
#include <stdbool.h>
#include "system_parameter.h"

#define RETURN_OK 0 /* 运行正常 */
#define RETURN_EXEFAIL -1 /* 发生故障 */
#define RETURN_UNSUPPORTED -2 /* 不支持的操作 */
#define RETURN_UNDEFADDRESS -3 /* 非法数据地址 */


/**
 * @brief 将 g_deviceParams 写入保持寄存器数组。
 *
 * HoldingRegisterArray: 外部保持寄存器缓存区, 元素类型为 uint16_t。
 *
 * @param HoldingRegisterArray 外部保持寄存器缓存区, 元素类型为 uint16_t。
 */
void WriteDeviceParamsToHoldingRegisters(uint16_t *HoldingRegisterArray);
/* 只解码寄存器到独立候选对象；调用方先保留未映射字段，全部校验后才应用。 */
uint32_t ReadDeviceParamsFromHoldingRegisters(const uint16_t *HoldingRegisterArray,
                                               DeviceParameters *candidate);
/**
 * @brief 将当前测量结果按 Modbus 输入寄存器布局写入缓存。
 * @param regs 输入寄存器缓存首地址。
 */
void write_measurement_result_to_InputRegisters(uint16_t *regs); /* 将测量结果写入输入寄存器数组 */













#endif



