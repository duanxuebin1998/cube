/* 模块职责：定义S1专有FRAM事务与保留区，普通域不得自行取得保留区票。 */
#ifndef SAFETY_FRAM_INTERNAL_H_
#define SAFETY_FRAM_INTERNAL_H_

#include "../../Public/safety_fram.h"

#define SAFETY_FRAM_CAPACITY UINT32_C(0x40000)
#define SAFETY_FRAM_BOOT_INCARNATION_A UINT32_C(0x1200)
#define SAFETY_FRAM_BOOT_INCARNATION_B UINT32_C(0x1240)
#define SAFETY_FRAM_BOOT_INCARNATION_SLOT_SIZE UINT32_C(0x40)
#define SAFETY_FRAM_BOOT_MARKER_A UINT32_C(0x1300)
#define SAFETY_FRAM_BOOT_MARKER_B UINT32_C(0x1380)
#define SAFETY_FRAM_BOOT_MARKER_SLOT_SIZE UINT32_C(0x80)
#define SAFETY_FRAM_RESTORE_JOURNAL_A UINT32_C(0x2000)
#define SAFETY_FRAM_RESTORE_JOURNAL_B UINT32_C(0x3000)
#define SAFETY_FRAM_RESTORE_JOURNAL_SLOT_SIZE UINT32_C(0x1000)

typedef enum {
    SAFETY_FRAM_OWNER_ORDINARY = 1,
    SAFETY_FRAM_OWNER_ENCODER_EMERGENCY,
    SAFETY_FRAM_OWNER_BOOT_INCARNATION,
    SAFETY_FRAM_OWNER_BOOT_MARKER,
    SAFETY_FRAM_OWNER_RESTORE_JOURNAL,
    SAFETY_FRAM_OWNER_SENSOR_IDENTITY,
    SAFETY_FRAM_OWNER_FINAL_PARAMETER
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
    , SAFETY_FRAM_OWNER_ENGINEERING_LEGACY_READ
#endif
} SafetyFramOwner;

typedef enum { SAFETY_FRAM_READ = 1, SAFETY_FRAM_WRITE = 2 } SafetyFramMode;

typedef struct {
    SafetyFramStatus status;
    uint32_t reserved;
    uint64_t ticket;
} SafetyFramTransaction;

/* 在短临界区取得唯一原票，不执行I/O、不等待；调用者须有对应S1业务权限。 */
SafetyFramTransaction SafetyFram_Begin(SafetyFramOwner owner, uint32_t address, uint32_t length, SafetyFramMode mode);

/* 同一票及执行上下文中的有界子范围读；不把读取成功解释为持久提交。 */
SafetyFramStatus SafetyFram_Read(SafetyFramTransaction transaction, uint32_t offset, uint8_t *data, uint32_t length);

/* 同一写票中的有界子范围写；底层电源禁止和紧急预约始终生效。 */
SafetyFramStatus SafetyFram_WriteChunk(SafetyFramTransaction transaction, uint32_t offset, const uint8_t *data, uint32_t length);

/* 归还必须使用原票；错误归还锁闭账本且不释放未知在途者。 */
SafetyFramStatus SafetyFram_End(SafetyFramTransaction transaction);

/* S1交接端关闭新普通写，允许已登记事务收尾；此接口不开放或改变电源禁止。 */
SafetyFramStatus SafetyFram_CloseOrdinaryWrites(void);

#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
#include "../Port/safety_output_access_internal.h"
/* 与普通输出门相同的工程域合同；这些入口只改仲裁准入，不清BSP电源禁止。 */
SafetyEngineeringGateLease SafetyFram_EngineeringCloseOrdinary(const void *owner);
SafetyFramStatus SafetyFram_EngineeringCheckGate(SafetyEngineeringGateLease lease);
SafetyFramStatus SafetyFram_EngineeringCheckFinalize(SafetyEngineeringGateLease lease,
    const SafetyEngineeringFinalizeReceipt *receipt);
SafetyFramStatus SafetyFram_EngineeringFinalize(SafetyEngineeringGateLease lease,
    const SafetyEngineeringFinalizeReceipt *receipt);
SafetyFramStatus SafetyFram_EngineeringPreparePublication(SafetyEngineeringGateLease lease,
    const SafetyEngineeringFinalizeReceipt *receipt);
void SafetyFram_EngineeringCommitPublication(void);
uint8_t SafetyFram_EngineeringFaultInhibited(void);
#endif

#ifdef SAFETY_RUNTIME_VALIDATION_HOOKS
/* 仅主机验证使用，不编入产品固件。 */
void SafetyFram_TestReset(void);
void SafetyFram_TestCorrupt(void);
void SafetyFram_TestExhaust(void);
#endif

#endif /* SAFETY_FRAM_INTERNAL_H_头文件保护结束。 */
