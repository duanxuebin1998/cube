#ifndef SAFETY_BOARD_OUTPUT_DRIVER_INTERNAL_H_
#define SAFETY_BOARD_OUTPUT_DRIVER_INTERNAL_H_

#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
#include "safety_board_output_io_internal.h"

/* 仅RAM绑定；实际调用独立核准入Profile、普通门排空和当前同票RAM权限。 */
uint32_t AD5421_SafetyPrepare(const SafetyBoardOutputIoOps *ops);
/* CONTROL及FAULT各命令/数据共四个SPI帧，预算查询只读RAM。 */
uint32_t AD5421_SafetyDiagnosticMinimumBudgetMs(void);
/* 交回后普通owner须新取合法普通帧票，不能转换安全票。 */
uint32_t AD5421_OrdinaryDisableProtectionBefore(uint64_t deadline_ms,
    uint8_t (*clock_fn)(void *context, uint64_t *now_ms), void *clock_context,
    uint64_t *out_closed_at_ms);
uint32_t AD5421_OrdinaryReadDiagnosticBefore(uint64_t deadline_ms,
    uint8_t (*clock_fn)(void *context, uint64_t *now_ms), void *clock_context,
    SafetyBoardAoDiagnostic *out_diagnostic);
uint32_t AD5421_SafetyWriteCurrent(const SafetyBoardOutputIoRequest *request,
    uint32_t current_mA_x1000, uint64_t *out_applied_at_ms);
uint32_t AD5421_SafetyDisableProtection(const SafetyBoardOutputIoRequest *request);
uint32_t AD5421_SafetyReadDiagnostic(const SafetyBoardOutputIoRequest *request,
    SafetyBoardAoDiagnostic *out_diagnostic);

uint32_t RelayOutput_SafetyPrepare(const SafetyBoardOutputIoOps *ops);
uint32_t RelayOutput_SafetyWriteMask(const SafetyBoardOutputIoRequest *request,
    uint32_t participating_mask, uint32_t coil_high_mask, uint64_t *out_applied_at_ms);
uint32_t RelayOutput_SafetyReadFeedback(const SafetyBoardOutputIoRequest *request,
    uint32_t participating_mask, SafetyBoardRelayObservation *out_feedback);

#endif
#endif
