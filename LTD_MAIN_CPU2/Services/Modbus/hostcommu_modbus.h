#ifndef CUBE_CPU2_HOSTCOMMU_MODBUS_H
/* CUBE_CPU2_HOSTCOMMU_MODBUS_H 是本头文件的包含保护标记；首次展开后置位，防止重复包含造成类型或接口重复定义。 */
#define CUBE_CPU2_HOSTCOMMU_MODBUS_H


#include "../cpu2_build_config.h"

#include <stdbool.h>  /* 提供布尔类型支持 */
#include <stdint.h>   /* 提供固定宽度整数类型支持 */

/* 全局变量：当前Modbus从站地址 */
extern int_fast32_t SlaveAddress;

/**
 * @brief 检查接收帧中的地址是否匹配本机地址
 *
 * @param revframe 接收到的Modbus帧数据
 * @param framelen 帧长度
 * @return true 地址匹配（本机地址）
 * @return false 地址不匹配
 */
bool SlaveCheckAddress(uint8_t  const *revframe, int_fast32_t framelen);

/**
 * @brief 设置Modbus从站地址
 *
 * @param address 新的从站地址
 */
void SetSlaveaddress(int_fast32_t address);

/**
 * @brief 处理Modbus功能码03（读保持寄存器）请求
 *
 * @param revframe 接收到的Modbus帧数据
 * @param sendframe 待发送的响应帧缓冲区
 * @return int 响应帧长度
 */
int_fast32_t Response03Process(const uint8_t  *revframe, uint8_t  *sendframe);

/**
 * @brief 处理Modbus功能码04（读输入寄存器）请求
 *
 * @param revframe 接收到的Modbus帧数据
 * @param sendframe 待发送的响应帧缓冲区
 * @return int 响应帧长度
 */
int_fast32_t Response04Process(const uint8_t  *revframe, uint8_t  *sendframe);

/* 功能码0x05未实现，不公开无定义接口；现有分派仍仅支持0x03、0x04、0x10。 */

/**
 * @brief 处理Modbus功能码16（写多个寄存器）请求
 *
 * @param revframe 接收到的Modbus帧数据
 * @param sendframe 待发送的响应帧缓冲区
 * @return int 响应帧长度
 */
int_fast32_t Response10Process(uint8_t  const *revframe, uint8_t  *sendframe);

/**
 * @brief 生成功能码错误响应（非法功能码）
 *
 * @param sendframe 待发送的错误响应帧缓冲区
 * @param framelength 返回的错误帧长度
 * @return true 成功生成错误响应
 */
bool FunctionCheckIllPack(uint8_t  *sendframe, int_fast32_t *framelength);

/**
 * @brief 生成数据地址错误响应（非法数据地址）
 *
 * @param sendframe 待发送的错误响应帧缓冲区
 * @param framelength 返回的错误帧长度
 * @return true 成功生成错误响应
 */
bool IllegalDataAddressPack(uint8_t  *sendframe, int_fast32_t  *framelength);

/**
 * @brief 更新接收参数状态（用于调试或状态跟踪）
 *
 * @param funccode 接收到的功能码
 * @param startadd 起始地址
 * @param registercnt 寄存器数量
 */
void UpdateRcvPara(int_fast32_t funccode, int_fast32_t startadd, int_fast32_t registercnt);

#endif
