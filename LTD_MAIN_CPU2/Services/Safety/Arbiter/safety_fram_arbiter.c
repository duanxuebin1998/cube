/*
 * 模块职责：统一登记普通兼容写者及S1保留区事务，核验原票后调用唯一BSP raw入口。
 * 并发边界：只在短临界区修改账本；I/O恢复原中断状态后执行，不等待、不抢断旧事务。
 * 证据边界：票据和反码只用于生命周期及随机损坏检查，不构成MPU或物理持久化证明。
 */
#include "../Internal/Arbiter/safety_fram_internal.h"
#include "../../../BSP/Peripherals/inc/mb85rs2m_internal.h"

#include <stddef.h>
#include "conditional_logic.h"

#define SAFETY_FRAM_OPEN 0U
#define SAFETY_FRAM_CLOSED 1U
#define SAFETY_FRAM_FAULT 2U
#define SAFETY_FRAM_INITIAL_STATE {UINT64_C(1), ~UINT64_C(1), UINT64_C(0), ~UINT64_C(0), \
    UINT64_C(0), ~UINT64_C(0), 0U, ~0U, 0U, ~0U, 0U, ~0U, 0U, ~0U, 0U, ~0U, SAFETY_FRAM_OPEN, ~SAFETY_FRAM_OPEN}

typedef struct {
    uint64_t next, next_inverse, active, active_inverse;
    uint64_t final_save, final_save_inverse;
    uint32_t owner, owner_inverse, address, address_inverse, length, length_inverse;
    uint32_t mode, mode_inverse, context, context_inverse, phase, phase_inverse;
} SafetyFramState;

static SafetyFramState safety_fram_state = SAFETY_FRAM_INITIAL_STATE;

_Static_assert(SAFETY_FRAM_BOOT_INCARNATION_A >= 0x1198U, "FRAM power receipt overlap");
_Static_assert((SAFETY_FRAM_BOOT_INCARNATION_A + SAFETY_FRAM_BOOT_INCARNATION_SLOT_SIZE) <= SAFETY_FRAM_BOOT_INCARNATION_B, "FRAM incarnation overlap");
_Static_assert((SAFETY_FRAM_BOOT_INCARNATION_B + SAFETY_FRAM_BOOT_INCARNATION_SLOT_SIZE) <= SAFETY_FRAM_BOOT_MARKER_A, "FRAM incarnation marker overlap");
_Static_assert((SAFETY_FRAM_BOOT_MARKER_A + SAFETY_FRAM_BOOT_MARKER_SLOT_SIZE) <= SAFETY_FRAM_BOOT_MARKER_B, "FRAM marker overlap");
_Static_assert((SAFETY_FRAM_BOOT_MARKER_B + SAFETY_FRAM_BOOT_MARKER_SLOT_SIZE) <= SAFETY_FRAM_RESTORE_JOURNAL_A, "FRAM marker journal overlap");
_Static_assert((SAFETY_FRAM_RESTORE_JOURNAL_A + SAFETY_FRAM_RESTORE_JOURNAL_SLOT_SIZE) <= SAFETY_FRAM_RESTORE_JOURNAL_B, "FRAM journal overlap");
_Static_assert((SAFETY_FRAM_RESTORE_JOURNAL_B + SAFETY_FRAM_RESTORE_JOURNAL_SLOT_SIZE) <= SAFETY_FRAM_CAPACITY, "FRAM journal capacity");
_Static_assert(SAFETY_FRAM_CAPACITY == FRAM_CAPACITY_BYTES, "FRAM capacity mismatch");

/* 以减法检查半开子范围，避免地址相加溢出。 */
static uint32_t SafetyFram_Within(uint32_t address, uint32_t length, uint32_t base, uint32_t size)
{
    return ((length != 0U) && (address >= base) && ((address - base) < size) && (length <= (size - (address - base)))) ? 1U : 0U;
}

/* 校验固定owner的范围；普通兼容访问不得进入新日志、marker或incarnation保留区。 */
static uint32_t SafetyFram_RangeAllowed(uint32_t owner, uint32_t address, uint32_t length)
{
    if ((SafetyFram_Within(address, length, 0U, SAFETY_FRAM_CAPACITY) == 0U)) { return 0U; }
    uint32_t qac_switch_result;

    switch (owner) {
    /* 与无符号控制值保持原有数值匹配。 */ case (uint32_t)SAFETY_FRAM_OWNER_ORDINARY:
        qac_switch_result = (!(((address < 0x1400U) && (length > ((address < 0x1200U) ? (0x1200U - address) : 0U))) ||
                 ((address < 0x4000U) && (length > ((address < 0x2000U) ? (0x2000U - address) : 0U))))) ? 1U : 0U;
        break;
    case (uint32_t)SAFETY_FRAM_OWNER_ENCODER_EMERGENCY:
        qac_switch_result = ((SafetyFram_Within(address, length, 0x1000U, 0x80U) != 0U) || (SafetyFram_Within(address, length, 0x1180U, 24U) != 0U)) ? 1U : 0U;
        break;
    case (uint32_t)SAFETY_FRAM_OWNER_BOOT_INCARNATION:
        qac_switch_result = ((SafetyFram_Within(address, length, SAFETY_FRAM_BOOT_INCARNATION_A, SAFETY_FRAM_BOOT_INCARNATION_SLOT_SIZE) != 0U) ||
               (SafetyFram_Within(address, length, SAFETY_FRAM_BOOT_INCARNATION_B, SAFETY_FRAM_BOOT_INCARNATION_SLOT_SIZE) != 0U)) ? 1U : 0U;
        break;
    case (uint32_t)SAFETY_FRAM_OWNER_BOOT_MARKER:
        qac_switch_result = ((SafetyFram_Within(address, length, SAFETY_FRAM_BOOT_MARKER_A, SAFETY_FRAM_BOOT_MARKER_SLOT_SIZE) != 0U) ||
               (SafetyFram_Within(address, length, SAFETY_FRAM_BOOT_MARKER_B, SAFETY_FRAM_BOOT_MARKER_SLOT_SIZE) != 0U)) ? 1U : 0U;
        break;
    case (uint32_t)SAFETY_FRAM_OWNER_RESTORE_JOURNAL:
        qac_switch_result = ((SafetyFram_Within(address, length, SAFETY_FRAM_RESTORE_JOURNAL_A, SAFETY_FRAM_RESTORE_JOURNAL_SLOT_SIZE) != 0U) ||
               (SafetyFram_Within(address, length, SAFETY_FRAM_RESTORE_JOURNAL_B, SAFETY_FRAM_RESTORE_JOURNAL_SLOT_SIZE) != 0U)) ? 1U : 0U;
        break;
    case (uint32_t)SAFETY_FRAM_OWNER_FINAL_PARAMETER:
        qac_switch_result = SafetyFram_Within(address, length, 0U, 0x1000U);
        break;
    case (uint32_t)SAFETY_FRAM_OWNER_SENSOR_IDENTITY:
        qac_switch_result = ((SafetyFram_Within(address, length, 0x1100U, 0x40U) != 0U) || (SafetyFram_Within(address, length, 0x1140U, 0x40U) != 0U)) ? 1U : 0U;
        break;
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
    /* 台架迁移只读备份旧审计双槽；此owner不能申请写票。 */
    case SAFETY_FRAM_OWNER_ENGINEERING_LEGACY_READ:
        qac_switch_result = SafetyFram_Within(address, length, 0x1100U, 0x200U);
        break;
#endif
    default: qac_switch_result = 0U;
        break;
    }
    return qac_switch_result;
}

/* 全账本检查；空闲时不得遗留任何owner、范围或执行上下文。 */
static uint32_t SafetyFram_StateValid(void)
{
    const SafetyFramState *s = &safety_fram_state;
    if ((s->next_inverse != ~s->next) || (s->active_inverse != ~s->active) ||
        (s->final_save_inverse != ~s->final_save) ||
        (s->owner_inverse != ~s->owner) || (s->address_inverse != ~s->address) ||
        (s->length_inverse != ~s->length) || (s->mode_inverse != ~s->mode) ||
        (s->context_inverse != ~s->context) || (s->phase_inverse != ~s->phase) ||
        (s->next == UINT64_C(0)) || (s->phase > SAFETY_FRAM_FAULT)) { return 0U; }
    if (s->active == UINT64_C(0)) {
        return ((s->owner == 0U) && (s->address == 0U) && (s->length == 0U) && (s->mode == 0U) && (s->context == 0U) && (s->final_save == UINT64_C(0))) ? 1U : 0U;
    }
    return (((s->owner == (uint32_t)SAFETY_FRAM_OWNER_FINAL_PARAMETER) ?
            ((s->final_save != UINT64_C(0)) && (s->final_save != UINT64_MAX)) :
            (s->final_save == UINT64_C(0))) &&
           (s->active < s->next) && ((s->mode == (uint32_t)SAFETY_FRAM_READ) || (s->mode == (uint32_t)SAFETY_FRAM_WRITE)) &&
           (SafetyFram_RangeAllowed(s->owner, s->address, s->length) != 0U)) ? 1U : 0U;
}

/* 故障只锁门，不清除未知在途者；无自动重置入口。 */
static void SafetyFram_LockFault(void)
{
    safety_fram_state.phase = SAFETY_FRAM_FAULT;
    safety_fram_state.phase_inverse = ~SAFETY_FRAM_FAULT;
}

/* 调用方持短临界区；只接受S0本次原票及双方关闭、其它资源已退出的真实账本事实。 */
static SafetyFramStatus SafetyFram_CheckFinalSave(SafetyOutputAccessLease persistence)
{
    SafetyOutputAccessResult checked = SafetyOutputAccess_CheckFinalPersistence(persistence);
    if (checked == SAFETY_OUTPUT_ACCESS_GRANTED) { return SAFETY_FRAM_OK; }
    if (checked == SAFETY_OUTPUT_ACCESS_BUSY) { return SAFETY_FRAM_BUSY; }
    if (checked == SAFETY_OUTPUT_ACCESS_INVALID) { return SAFETY_FRAM_INVALID_ARGUMENT; }
    SafetyFram_LockFault();
    return SAFETY_FRAM_STATE_ERROR;
}

/* 帧账本只保存已核验的原SAVE票号；不读取参数全局量或制造新的S0许可。 */
static SafetyFramStatus SafetyFram_CheckBoundFinalSave(void)
{
    const SafetyOutputAccessLease original = {
        SAFETY_OUTPUT_ACCESS_GRANTED, (uint32_t)SAFETY_OUTPUT_ACCESS_PARAM_SAVE,
        safety_fram_state.final_save
    };
    return SafetyFram_CheckFinalSave(original);
}

/* 只转换底层错误分类，不把任何错误报告为持久提交成功。 */
static SafetyFramStatus SafetyFram_Map(FRAM_Status status)
{
    SafetyFramStatus qac_switch_result;

    switch (status) {
    case FRAM_STATUS_OK: qac_switch_result = SAFETY_FRAM_OK;
        break;
    case FRAM_STATUS_INVALID_ARGUMENT: qac_switch_result = SAFETY_FRAM_INVALID_ARGUMENT;
        break;
    case FRAM_STATUS_OUT_OF_RANGE: qac_switch_result = SAFETY_FRAM_OUT_OF_RANGE;
        break;
    case FRAM_STATUS_BUSY: qac_switch_result = SAFETY_FRAM_BUSY;
        break;
    case FRAM_STATUS_TIMEOUT: qac_switch_result = SAFETY_FRAM_TIMEOUT;
        break;
    default: qac_switch_result = SAFETY_FRAM_IO_ERROR;
        break;
    }
    return qac_switch_result;
}

/* 单赢家登记原票；保留既有兼容调用的中断上下文，新S1业务不得屏蔽中断执行HAL。 */
static SafetyFramTransaction SafetyFram_BeginImpl(SafetyFramOwner owner, uint32_t address, uint32_t length, SafetyFramMode mode, uint32_t legacy_context, const SafetyOutputAccessLease *persistence)
{
    SafetyFramTransaction transaction = {SAFETY_FRAM_BUSY, 0U, UINT64_C(0)};
    const uint32_t primask = __get_PRIMASK();
    SafetyFramStatus final_permission = SAFETY_FRAM_INVALID_ARGUMENT;
    __disable_irq();
    if ((SafetyFram_StateValid() == 0U) || (safety_fram_state.phase == SAFETY_FRAM_FAULT)) {
        SafetyFram_LockFault(); transaction.status = SAFETY_FRAM_STATE_ERROR;
    } else if ((SafetyFram_RangeAllowed((uint32_t)owner, address, length) == 0U) ||
               ((mode != SAFETY_FRAM_READ) && (mode != SAFETY_FRAM_WRITE))
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
               || ((owner == SAFETY_FRAM_OWNER_ENGINEERING_LEGACY_READ) && (mode != SAFETY_FRAM_READ))
#endif
               ) {
        transaction.status = SAFETY_FRAM_OUT_OF_RANGE;
    } else {
        uint32_t admission_allowed = 1U;
        /* 原状态和范围检查通过后，仍在临界区内核对最终保存原票。 */
        if (owner == SAFETY_FRAM_OWNER_FINAL_PARAMETER) {
            if (persistence != NULL) {
                final_permission = SafetyFram_CheckFinalSave(*persistence);
            }
            if (final_permission != SAFETY_FRAM_OK) {
                transaction.status = final_permission;
                admission_allowed = 0U;
            }
        } else if (persistence != NULL) {
            transaction.status = SAFETY_FRAM_INVALID_ARGUMENT;
            admission_allowed = 0U;
        } else {
            /* 非最终保存事务未提供票据，继续按原忙闲及状态条件判定。 */
        }
        if (admission_allowed != 0U) {
            if (((primask != 0U) && (legacy_context == 0U)) || (safety_fram_state.active != UINT64_C(0)) ||
                       ((owner == SAFETY_FRAM_OWNER_ORDINARY) && (mode == SAFETY_FRAM_WRITE) && (safety_fram_state.phase != SAFETY_FRAM_OPEN))) {
                /* 忙、关闭或中断被屏蔽时不等待、不发票，不抢断已登记事务。 */
            } else if (safety_fram_state.next == UINT64_MAX) {
                SafetyFram_LockFault(); transaction.status = SAFETY_FRAM_EXHAUSTED;
            } else {
                transaction.status = SAFETY_FRAM_OK; transaction.ticket = safety_fram_state.next;
                safety_fram_state.next++; safety_fram_state.next_inverse = ~safety_fram_state.next;
                safety_fram_state.active = transaction.ticket; safety_fram_state.active_inverse = ~transaction.ticket;
                safety_fram_state.final_save = (persistence != NULL) ? persistence->ticket : UINT64_C(0);
                safety_fram_state.final_save_inverse = ~safety_fram_state.final_save;
                safety_fram_state.owner = (uint32_t)owner; safety_fram_state.owner_inverse = ~(uint32_t)owner;
                safety_fram_state.address = address; safety_fram_state.address_inverse = ~address;
                safety_fram_state.length = length; safety_fram_state.length_inverse = ~length;
                safety_fram_state.mode = (uint32_t)mode; safety_fram_state.mode_inverse = ~(uint32_t)mode;
                safety_fram_state.context = __get_IPSR() | (primask << 16U); safety_fram_state.context_inverse = ~safety_fram_state.context;
            }
        }
    }
    __set_PRIMASK(primask);
    return transaction;
}

/* 新S1业务原票要求中断开放；兼容旧上下文只由内部旧接口门面选择。 */
SafetyFramTransaction SafetyFram_Begin(SafetyFramOwner owner, uint32_t address, uint32_t length, SafetyFramMode mode)
{
    return SafetyFram_BeginImpl(owner, address, length, mode, 0U, NULL);
}

/* BSP只验证本票、原执行上下文和原范围；已关闭的新写准入不撤销旧票。 */
SafetyFramStatus SafetyFram_CheckTransfer(uint64_t ticket, uint32_t address, uint32_t length, uint32_t writing)
{
    const uint32_t primask = __get_PRIMASK();
    SafetyFramStatus result = SAFETY_FRAM_INVALID_ARGUMENT;
    __disable_irq();
    if ((SafetyFram_StateValid() == 0U) || (safety_fram_state.phase == SAFETY_FRAM_FAULT)) {
        SafetyFram_LockFault(); result = SAFETY_FRAM_STATE_ERROR;
    } else if ((ticket != UINT64_C(0)) && (ticket == safety_fram_state.active) &&
               (safety_fram_state.context == (__get_IPSR() | (primask << 16U))) && (writing <= 1U) &&
               ((writing == 0U) || (safety_fram_state.mode == (uint32_t)SAFETY_FRAM_WRITE)) &&
               (SafetyFram_Within(address, length, safety_fram_state.address, safety_fram_state.length) != 0U)) {
        result = (safety_fram_state.owner == (uint32_t)SAFETY_FRAM_OWNER_FINAL_PARAMETER) ?
                 SafetyFram_CheckBoundFinalSave() : SAFETY_FRAM_OK;
    } else { /* No action. */ }
    __set_PRIMASK(primask);
    return result;
}

/* 子范围先做减法校验，再沿原票到唯一BSP raw入口；地址加法只发生在已校验范围内。 */
static SafetyFramStatus SafetyFram_Transfer(SafetyFramTransaction transaction, uint32_t offset, uint8_t *read_data, const uint8_t *write_data, uint32_t length, uint32_t writing)
{
    uint32_t address = 0U;
    const uint32_t primask = __get_PRIMASK();
    SafetyFramStatus checked = SAFETY_FRAM_INVALID_ARGUMENT;
    if ((((writing != 0U) ? write_data : read_data) == NULL) || (length == 0U) || (length > (uint32_t)UINT16_MAX) || (transaction.status != SAFETY_FRAM_OK) || (transaction.reserved != 0U)) { return checked; }
    __disable_irq();
    if ((SafetyFram_StateValid() == 0U) || (safety_fram_state.phase == SAFETY_FRAM_FAULT)) {
        SafetyFram_LockFault(); checked = SAFETY_FRAM_STATE_ERROR;
    } else if ((transaction.ticket != UINT64_C(0)) && (transaction.ticket == safety_fram_state.active) &&
               (offset < safety_fram_state.length) && (length <= (safety_fram_state.length - offset))) {
        address = safety_fram_state.address + offset; checked = SAFETY_FRAM_OK;
    } else { /* No action. */ }
    __set_PRIMASK(primask);
    if (checked != SAFETY_FRAM_OK) { return checked; }
    return SafetyFram_Map((writing != 0U) ? FRAM_RawWrite(write_data, address, length, transaction.ticket) :
                                   FRAM_RawRead(read_data, address, length, transaction.ticket));
}

/* 写票也允许在同一范围内回读，数据完整性和最终commit语义由对应owner验证。 */
SafetyFramStatus SafetyFram_Read(SafetyFramTransaction transaction, uint32_t offset, uint8_t *data, uint32_t length)
{
    return SafetyFram_Transfer(transaction, offset, data, NULL, length, 0U);
}

/* 单次写沿用BSP原有WREN、分阶段5ms超时和统一cleanup。 */
SafetyFramStatus SafetyFram_WriteChunk(SafetyFramTransaction transaction, uint32_t offset, const uint8_t *data, uint32_t length)
{
    return SafetyFram_Transfer(transaction, offset, NULL, data, length, 1U);
}

/* 错票不能释放当前owner；故障下合法原票可退休，但仍返回故障并保持锁门。 */
SafetyFramStatus SafetyFram_End(SafetyFramTransaction transaction)
{
    const uint32_t primask = __get_PRIMASK();
    SafetyFramStatus result = SAFETY_FRAM_STATE_ERROR;
    __disable_irq();
    if ((SafetyFram_StateValid() == 0U)) {
        SafetyFram_LockFault();
    } else if ((transaction.status != SAFETY_FRAM_OK) || (transaction.reserved != 0U) || (transaction.ticket == UINT64_C(0)) ||
               (transaction.ticket != safety_fram_state.active) || (safety_fram_state.context != (__get_IPSR() | (primask << 16U)))) {
        SafetyFram_LockFault(); result = SAFETY_FRAM_INVALID_ARGUMENT;
    } else {
        result = (safety_fram_state.phase == SAFETY_FRAM_FAULT) ? SAFETY_FRAM_STATE_ERROR : SAFETY_FRAM_OK;
        if ((result == SAFETY_FRAM_OK) && (safety_fram_state.owner == (uint32_t)SAFETY_FRAM_OWNER_FINAL_PARAMETER)) {
            result = SafetyFram_CheckBoundFinalSave();
        }
        safety_fram_state.active = UINT64_C(0); safety_fram_state.active_inverse = ~UINT64_C(0);
        safety_fram_state.final_save = UINT64_C(0); safety_fram_state.final_save_inverse = ~UINT64_C(0);
        safety_fram_state.owner = 0U; safety_fram_state.owner_inverse = ~0U;
        safety_fram_state.address = 0U; safety_fram_state.address_inverse = ~0U;
        safety_fram_state.length = 0U; safety_fram_state.length_inverse = ~0U;
        safety_fram_state.mode = 0U; safety_fram_state.mode_inverse = ~0U;
        safety_fram_state.context = 0U; safety_fram_state.context_inverse = ~0U;
    }
    __set_PRIMASK(primask);
    return result;
}

/* 关闭新普通写时不触碰电源禁止，也不将未归还的旧普通写报告为排空。 */
SafetyFramStatus SafetyFram_CloseOrdinaryWrites(void)
{
    const uint32_t primask = __get_PRIMASK();
    SafetyFramStatus result = SAFETY_FRAM_OK;
    __disable_irq();
    if ((SafetyFram_StateValid() == 0U) || (safety_fram_state.phase == SAFETY_FRAM_FAULT)) {
        SafetyFram_LockFault(); result = SAFETY_FRAM_STATE_ERROR;
    } else {
        safety_fram_state.phase = SAFETY_FRAM_CLOSED; safety_fram_state.phase_inverse = ~SAFETY_FRAM_CLOSED;
        if ((safety_fram_state.active != UINT64_C(0)) && (safety_fram_state.owner == (uint32_t)SAFETY_FRAM_OWNER_ORDINARY) &&
            (safety_fram_state.mode == (uint32_t)SAFETY_FRAM_WRITE)) { result = SAFETY_FRAM_BUSY; }
    }
    __set_PRIMASK(primask);
    return result;
}

#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
/* 与普通/最终SAVE事务及BSP电源禁止分离；门owner持这些凭据，调用者串行提交双门。 */
static const void *s_engineering_fram_gate_owner;
static uint64_t s_engineering_fram_gate_next = UINT64_C(1);
static uint64_t s_engineering_fram_gate_ticket;
static uint64_t s_engineering_fram_gate_ticket_inverse = UINT64_MAX;
static uint32_t s_engineering_fram_gate_generation;
static uint32_t s_engineering_fram_gate_generation_inverse = UINT32_MAX;
static uint64_t s_engineering_fram_prepared_ticket;
static uint32_t s_engineering_fram_prepared_generation;

/* 核固定工程门身份，不接受普通FRAM事务票替代。 */
static uint32_t SafetyFram_EngineeringGateValid(void)
{
    return (s_engineering_fram_gate_next != UINT64_C(0)) &&
        (s_engineering_fram_gate_ticket_inverse == ~s_engineering_fram_gate_ticket) &&
        (s_engineering_fram_gate_generation_inverse == ~s_engineering_fram_gate_generation) &&
        (s_engineering_fram_gate_ticket < s_engineering_fram_gate_next) &&
        ((s_engineering_fram_gate_ticket == UINT64_C(0)) ==
         (s_engineering_fram_gate_owner == NULL));
}

/* 同一关门临界区关闭普通FRAM准入，保留独立电源禁止。 */
SafetyEngineeringGateLease SafetyFram_EngineeringCloseOrdinary(const void *owner)
{
    SafetyEngineeringGateLease lease = {SAFETY_OUTPUT_ACCESS_INVALID, NULL,
        UINT64_C(0), 0U};
    if ((owner == NULL) || (SafetyEngineeringGate_IsOwner(owner) != 1U)) { return lease; }
    if ((SafetyFram_StateValid() == 0U) || (SafetyFram_EngineeringGateValid() == 0U) ||
        (safety_fram_state.phase == SAFETY_FRAM_FAULT)) {
        SafetyFram_LockFault(); lease.result = SAFETY_OUTPUT_ACCESS_STATE_ERROR;
    } else if (s_engineering_fram_gate_ticket != UINT64_C(0)) {
        if (s_engineering_fram_gate_owner == owner) {
            lease.result = SAFETY_OUTPUT_ACCESS_GRANTED;
            lease.owner = owner; lease.ticket = s_engineering_fram_gate_ticket;
            lease.generation = s_engineering_fram_gate_generation;
        }
    } else if (safety_fram_state.phase != SAFETY_FRAM_OPEN) {
        lease.result = SAFETY_OUTPUT_ACCESS_CLOSED;
    } else if ((s_engineering_fram_gate_next == UINT64_MAX) ||
               (s_engineering_fram_gate_generation == UINT32_MAX)) {
        SafetyFram_LockFault(); lease.result = SAFETY_OUTPUT_ACCESS_EXHAUSTED;
    } else {
        s_engineering_fram_gate_owner = owner;
        s_engineering_fram_gate_ticket = s_engineering_fram_gate_next++;
        s_engineering_fram_gate_ticket_inverse = ~s_engineering_fram_gate_ticket;
        s_engineering_fram_gate_generation++;
        s_engineering_fram_gate_generation_inverse = ~s_engineering_fram_gate_generation;
        safety_fram_state.phase = SAFETY_FRAM_CLOSED;
        safety_fram_state.phase_inverse = ~SAFETY_FRAM_CLOSED;
        lease.result = SAFETY_OUTPUT_ACCESS_GRANTED;
        lease.owner = owner; lease.ticket = s_engineering_fram_gate_ticket;
        lease.generation = s_engineering_fram_gate_generation;
    }
    return lease;
}

/* 只核已关闭门的原凭据，不发新访问权。 */
SafetyFramStatus SafetyFram_EngineeringCheckGate(SafetyEngineeringGateLease lease)
{
    if ((SafetyFram_StateValid() == 0U) || (SafetyFram_EngineeringGateValid() == 0U)) {
        SafetyFram_LockFault(); return SAFETY_FRAM_STATE_ERROR;
    }
    if (safety_fram_state.phase == SAFETY_FRAM_FAULT) { return SAFETY_FRAM_STATE_ERROR; }
    if ((lease.result != SAFETY_OUTPUT_ACCESS_GRANTED) || (lease.owner == NULL) ||
        (lease.owner != s_engineering_fram_gate_owner) || (lease.ticket == UINT64_C(0)) ||
        (lease.ticket != s_engineering_fram_gate_ticket) || (lease.generation == 0U) ||
        (lease.generation != s_engineering_fram_gate_generation) ||
        (safety_fram_state.phase != SAFETY_FRAM_CLOSED) ||
        (SafetyEngineeringGate_IsOwner(lease.owner) != 1U)) {
        return SAFETY_FRAM_INVALID_ARGUMENT;
    }
    return (safety_fram_state.active == UINT64_C(0)) ? SAFETY_FRAM_OK : SAFETY_FRAM_BUSY;
}

/* CLOSED前核准备交回证明，未知或独立禁止拒绝。 */
SafetyFramStatus SafetyFram_EngineeringCheckFinalize(SafetyEngineeringGateLease lease,
    const SafetyEngineeringFinalizeReceipt *receipt)
{
    SafetyFramStatus result = SafetyFram_EngineeringCheckGate(lease);
    if (result != SAFETY_FRAM_OK) { return result; }
    if ((receipt == NULL) || (receipt->gate_owner != lease.owner) ||
        (SafetyEngineeringGate_IsFinalizePrepared(receipt) != 1U)) {
        return SAFETY_FRAM_INVALID_ARGUMENT;
    }
    return SAFETY_FRAM_OK;
}

/* 历史单调用交回不开放，必须走共同最终栅栏。 */
SafetyFramStatus SafetyFram_EngineeringFinalize(SafetyEngineeringGateLease lease,
    const SafetyEngineeringFinalizeReceipt *receipt)
{
    (void)lease; (void)receipt;
    return SAFETY_FRAM_INVALID_ARGUMENT;
}

/* 持久CLOSED前准备RAM交回，实际资格由固定协调器提供。 */
SafetyFramStatus SafetyFram_EngineeringPreparePublication(SafetyEngineeringGateLease lease,
    const SafetyEngineeringFinalizeReceipt *receipt)
{
    SafetyFramStatus result = SafetyFram_EngineeringCheckFinalize(lease, receipt);
    if (result != SAFETY_FRAM_OK) { return result; }
    s_engineering_fram_prepared_ticket = lease.ticket;
    s_engineering_fram_prepared_generation = lease.generation;
    return SAFETY_FRAM_OK;
}

/* 共同PRIMASK临界区发布预检FRAM门，不清独立故障。 */
void SafetyFram_EngineeringCommitPublication(void)
{
    /* CLOSED后无I/O、新授权、读时钟或可失败事务；独立FRAM故障/电源禁止仍由原owner保留。 */
    if ((SafetyEngineeringGate_IsPublishing(s_engineering_fram_gate_owner) == 1U) &&
        (s_engineering_fram_prepared_ticket == s_engineering_fram_gate_ticket) &&
        (s_engineering_fram_prepared_generation == s_engineering_fram_gate_generation) &&
        (s_engineering_fram_prepared_ticket != 0U) &&
        (safety_fram_state.phase == SAFETY_FRAM_CLOSED)) {
        safety_fram_state.phase = SAFETY_FRAM_OPEN;
        safety_fram_state.phase_inverse = ~SAFETY_FRAM_OPEN;
        s_engineering_fram_gate_owner = NULL;
        s_engineering_fram_gate_ticket = UINT64_C(0);
        s_engineering_fram_gate_ticket_inverse = UINT64_MAX;
    }
    s_engineering_fram_prepared_ticket = 0U;
    s_engineering_fram_prepared_generation = 0U;
}

/* 纯RAM查询独立FRAM故障/电源禁止，不执行恢复。 */
uint8_t SafetyFram_EngineeringFaultInhibited(void)
{
    return (uint8_t)((SafetyFram_StateValid() == 0U) ||
        (SafetyFram_EngineeringGateValid() == 0U) ||
        (safety_fram_state.phase == SAFETY_FRAM_FAULT));
}
#endif

/* 旧调用者只能走普通票；紧急资格读取原驱动owner状态，保留原地址/长度错误优先级。 */
static SafetyFramStatus SafetyFram_OrdinaryTransfer(uint8_t *read_data, const uint8_t *write_data, uint32_t address, uint32_t length, uint32_t writing)
{
    SafetyFramTransaction transaction;
    SafetyFramStatus result;
    SafetyFramStatus ended;
    if ((((writing != 0U) ? write_data : read_data) == NULL) || (length == 0U) || (length > (uint32_t)UINT16_MAX)) { return SAFETY_FRAM_INVALID_ARGUMENT; }
    if ((SafetyFram_Within(address, length, 0U, SAFETY_FRAM_CAPACITY) == 0U)) { return SAFETY_FRAM_OUT_OF_RANGE; }
    transaction = SafetyFram_BeginImpl((FRAM_RawEmergencyOwnerActive() != 0U) ? SAFETY_FRAM_OWNER_ENCODER_EMERGENCY : SAFETY_FRAM_OWNER_ORDINARY,
                                 address, length, (writing != 0U) ? SAFETY_FRAM_WRITE : SAFETY_FRAM_READ, 1U, NULL);
    if (transaction.status != SAFETY_FRAM_OK) { return transaction.status; }
    result = SafetyFram_Transfer(transaction, 0U, read_data, write_data, length, writing);
    ended = SafetyFram_End(transaction);
    return (ended == SAFETY_FRAM_OK) ? result : ended;
}

/* 普通兼容读取不自行获得保留区或日志资格。 */
SafetyFramStatus SafetyFram_ReadOrdinary(uint8_t *data, uint32_t address, uint32_t length)
{
    return SafetyFram_OrdinaryTransfer(data, NULL, address, length, 0U);
}

/* 普通兼容写入沿用底层具体故障；未知归还失败不能报告写入成功。 */
SafetyFramStatus SafetyFram_WriteOrdinary(const uint8_t *data, uint32_t address, uint32_t length)
{
    return SafetyFram_OrdinaryTransfer(NULL, data, address, length, 1U);
}

/* 原SAVE票按值传入，帧入相、raw入口及归还均核验；不消费或替换S0原票。 */
static SafetyFramStatus SafetyFram_FinalParameterTransfer(SafetyOutputAccessLease persistence,
    uint8_t *read_data, const uint8_t *write_data, uint32_t address, uint32_t length, uint32_t writing)
{
    const SafetyOutputAccessLease persistence_snapshot = persistence;
    SafetyFramTransaction transaction;
    SafetyFramStatus result;
    SafetyFramStatus ended;
    if ((((writing != 0U) ? write_data : read_data) == NULL) || (length == 0U) || (length > (uint32_t)UINT16_MAX)) { return SAFETY_FRAM_INVALID_ARGUMENT; }
    if ((__get_PRIMASK() != 0U) || (__get_IPSR() != 0U)) { return SAFETY_FRAM_INVALID_ARGUMENT; }
    transaction = SafetyFram_BeginImpl(SAFETY_FRAM_OWNER_FINAL_PARAMETER, address, length,
                                     (writing != 0U) ? SAFETY_FRAM_WRITE : SAFETY_FRAM_READ, 0U, &persistence_snapshot);
    if (transaction.status != SAFETY_FRAM_OK) { return transaction.status; }
    result = SafetyFram_Transfer(transaction, 0U, read_data, write_data, length, writing);
    ended = SafetyFram_End(transaction);
    return (ended == SAFETY_FRAM_OK) ? result : ended;
}

/* 参数A/B回读沿同一原票，保留S1及BSP全部忙、故障和上下文约束。 */
SafetyFramStatus SafetyFram_ReadFinalParameter(SafetyOutputAccessLease persistence, uint8_t *data, uint32_t address, uint32_t length)
{
    return SafetyFram_FinalParameterTransfer(persistence, data, NULL, address, length, 0U);
}

/* 参数A/B写入只授予本次帧；持久化同代资格仍由原参数保存/读回流程完成。 */
SafetyFramStatus SafetyFram_WriteFinalParameter(SafetyOutputAccessLease persistence, const uint8_t *data, uint32_t address, uint32_t length)
{
    return SafetyFram_FinalParameterTransfer(persistence, NULL, data, address, length, 1U);
}

#ifdef SAFETY_RUNTIME_VALIDATION_HOOKS
/* 仅主机模型复位账本，产品不生成本入口。 */
void SafetyFram_TestReset(void) { const SafetyFramState initial = SAFETY_FRAM_INITIAL_STATE; safety_fram_state = initial; }
/* 仅主机模型注入反码损坏。 */
void SafetyFram_TestCorrupt(void) { safety_fram_state.active_inverse ^= UINT64_C(1); }
/* 仅主机模型注入票号耗尽。 */
void SafetyFram_TestExhaust(void) { safety_fram_state.next = UINT64_MAX; safety_fram_state.next_inverse = ~UINT64_MAX; }
#endif
