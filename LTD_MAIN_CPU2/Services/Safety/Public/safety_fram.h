/*
 * 模块职责：为既有FRAM读写提供受检兼容入口，保留底层忙和故障分类。
 * 权限边界：普通接口不签发保留区权限，传输核验只检查当前原票。
 */
#ifndef SAFETY_FRAM_H_
#define SAFETY_FRAM_H_

#include <stdint.h>
#include "safety_output_access.h"

typedef enum {
    SAFETY_FRAM_OK = 0,
    SAFETY_FRAM_INVALID_ARGUMENT,
    SAFETY_FRAM_OUT_OF_RANGE,
    SAFETY_FRAM_BUSY,
    SAFETY_FRAM_TIMEOUT,
    SAFETY_FRAM_IO_ERROR,
    SAFETY_FRAM_STATE_ERROR,
    SAFETY_FRAM_EXHAUSTED
} SafetyFramStatus;

/* 原FRAM_Read兼容门面；每次登记一笔原票，返回前必须核验归还。 */
SafetyFramStatus SafetyFram_ReadOrdinary(uint8_t *data, uint32_t address, uint32_t length);

/* 原FRAM_Write兼容门面；普通关闭后拒绝新写，不冒充紧急或日志owner。 */
SafetyFramStatus SafetyFram_WriteOrdinary(const uint8_t *data, uint32_t address, uint32_t length);

/* 仅供BSP raw传输入口核验原票、当前执行上下文和本次子范围；不开始事务。 */
SafetyFramStatus SafetyFram_CheckTransfer(uint64_t ticket, uint32_t address, uint32_t length, uint32_t writing);

/* 最终参数读只凭同一受检SAVE5原票进入参数A/B区域；不归还该原票。 */
SafetyFramStatus SafetyFram_ReadFinalParameter(SafetyOutputAccessLease persistence, uint8_t *data, uint32_t address, uint32_t length);

/* 普通写关闭后仍核验原SAVE5、当前上下文与参数范围；不重开门，不绕过电源/预约。 */
SafetyFramStatus SafetyFram_WriteFinalParameter(SafetyOutputAccessLease persistence, const uint8_t *data, uint32_t address, uint32_t length);

#endif /* SAFETY_FRAM_H_ */
