/* 实际工程输出访问的同票合同，不能作为普通访问权。 */
#ifndef SAFETY_BOARD_OUTPUT_IO_H_
#define SAFETY_BOARD_OUTPUT_IO_H_

#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
#include <stdint.h>

#define SAFETY_BOARD_OUTPUT_IO_ACTION UINT8_C(0)
#define SAFETY_BOARD_OUTPUT_IO_AO_MAINTENANCE UINT8_C(1)
/* 人工恢复只读范围，禁止DAC、CONTROL或GPIO写入。 */
#define SAFETY_BOARD_OUTPUT_IO_RECOVERY_READ UINT8_C(2)

typedef struct {
    const void *owner;
    uint64_t ticket;
    uint32_t generation;
    uint32_t action_id;
    uint64_t issued_at_ms;
    uint64_t deadline_ms;
    /* 维护为独立单调序号/固定窗口的只读范围；action_id必须为零，不能借旧动作号。 */
    uint64_t maintenance_sequence;
    uint8_t scope;
    uint8_t containment;
} SafetyBoardOutputIoRequest;

/* Check仅核当前RAM权限，Clock取板级单调时钟；回调均不签票、不作I/O、不等待或打印。 */
typedef struct {
    uint8_t (*Check)(void *context, const SafetyBoardOutputIoRequest *request);
    uint8_t (*Clock)(void *context, uint64_t *now_ms);
    void *context;
} SafetyBoardOutputIoOps;

typedef struct {
    uint16_t control_register;
    uint16_t fault_register;
    uint32_t fault_flags;
    uint64_t captured_at_ms;
} SafetyBoardAoDiagnostic;

typedef struct {
    /* Independent release/operate indications. The expansion board supplies KI/ZT. */
    uint32_t nc_high_mask;
    uint32_t no_high_mask;
    uint64_t captured_at_ms;
} SafetyBoardRelayObservation;

#endif
#endif
