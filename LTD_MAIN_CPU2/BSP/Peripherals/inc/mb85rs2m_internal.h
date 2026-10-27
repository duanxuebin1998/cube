/* 模块职责：限定S1 FRAM仲裁器可调用的BSP raw传输边界。 */
#ifndef MB85RS2M_INTERNAL_H_
#define MB85RS2M_INTERNAL_H_

#include "mb85rs2m.h"

/* 只执行已有有界硬件写；必须先经S1当前票核验，保留电源及紧急预约门禁。 */
FRAM_Status FRAM_RawWrite(const uint8_t *data, uint32_t address, uint32_t length, uint64_t ticket);

/* 只执行已有有界硬件读；必须先经S1当前票核验。 */
FRAM_Status FRAM_RawRead(uint8_t *data, uint32_t address, uint32_t length, uint64_t ticket);

/* 只读原紧急owner标志；兼容层不因调用者自报owner获得紧急资格。 */
uint32_t FRAM_RawEmergencyOwnerActive(void);

#endif /* MB85RS2M_INTERNAL_H_ */
