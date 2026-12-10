/*
 * 模块职责：登记普通主循环活动、输出及参数修改在途访问、合并普通 AO 待刷新请求，并提供单向关闭和排空观测。
 * 分层边界：不依赖普通业务、HAL、日志或持久参数；不签发安全输出权限。
 * 并发约束：全部接口由调用者的 PRIMASK 短临界区串行化；临界区内不执行实际 I/O。
 */
#include "../Internal/Port/safety_output_access_internal.h"
#include <stddef.h>
#include "conditional_logic.h"

#define SAFETY_OUTPUT_ACCESS_RESOURCE_COUNT 7U
#define SAFETY_OUTPUT_ACCESS_PHASE_OPEN 1U
#define SAFETY_OUTPUT_ACCESS_PHASE_CLOSING 2U
#define SAFETY_OUTPUT_ACCESS_PHASE_FAULT 3U

typedef struct {
    uint32_t phase;
    uint32_t phase_inverse;
    uint32_t ao_refresh_pending;
    uint32_t ao_refresh_pending_inverse;
    uint64_t next_ticket;
    uint64_t next_ticket_inverse;
    uint64_t active[SAFETY_OUTPUT_ACCESS_RESOURCE_COUNT];
    uint64_t active_inverse[SAFETY_OUTPUT_ACCESS_RESOURCE_COUNT];
    uint32_t activity_phase;
    uint32_t activity_phase_inverse;
    uint64_t activity_ticket;
    uint64_t activity_ticket_inverse;
} SafetyOutputAccessState;

static volatile SafetyOutputAccessState safety_output_access_state = {
    SAFETY_OUTPUT_ACCESS_PHASE_OPEN, ~SAFETY_OUTPUT_ACCESS_PHASE_OPEN,
    0U, UINT32_MAX,
    UINT64_C(1), ~UINT64_C(1),
    {UINT64_C(0), UINT64_C(0), UINT64_C(0), UINT64_C(0), UINT64_C(0), UINT64_C(0), UINT64_C(0)},
    {UINT64_MAX, UINT64_MAX, UINT64_MAX, UINT64_MAX, UINT64_MAX, UINT64_MAX, UINT64_MAX},
    SAFETY_OUTPUT_ACCESS_PHASE_OPEN, ~SAFETY_OUTPUT_ACCESS_PHASE_OPEN,
    UINT64_C(0), UINT64_MAX
};

_Static_assert(sizeof(SafetyOutputAccessLease) == 16UL, "output lease layout changed");
_Static_assert(sizeof(SafetyOutputActivityLease) == 16UL, "activity lease layout changed");

/* 在调用者临界区内检查字段及反码，零初始化或票号倒置不能解释为可用状态。 */
static uint32_t SafetyOutputAccess_StateIsValid(void)
{
    uint32_t valid = 1U;
    uint32_t index;
    const uint32_t phase = safety_output_access_state.phase;
    const uint32_t pending = safety_output_access_state.ao_refresh_pending;
    const uint64_t next_ticket = safety_output_access_state.next_ticket;
    const uint32_t activity_phase = safety_output_access_state.activity_phase;
    const uint64_t activity_ticket = safety_output_access_state.activity_ticket;

    if (((((
            ((((
                ((
                    ((phase != SAFETY_OUTPUT_ACCESS_PHASE_OPEN) &&
                             (phase != SAFETY_OUTPUT_ACCESS_PHASE_CLOSING) &&
                             (phase != SAFETY_OUTPUT_ACCESS_PHASE_FAULT))) ? 1 : ((((
                    (((safety_output_access_state.phase_inverse != ~phase)) ? 1 : (((pending > 1U)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : ((((
                ((
                    (safety_output_access_state.ao_refresh_pending_inverse != ~pending)) ? 1 : ((((
                    ((
                        ((phase != SAFETY_OUTPUT_ACCESS_PHASE_OPEN) && (pending != 0U))) ? 1 : ((
                        (next_ticket == UINT64_C(0))) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : ((((
            ((((
                ((
                    (safety_output_access_state.next_ticket_inverse != ~next_ticket)) ? 1 : ((((
                    ((
                        ((activity_phase != SAFETY_OUTPUT_ACCESS_PHASE_OPEN) &&
                         (activity_phase != SAFETY_OUTPUT_ACCESS_PHASE_CLOSING) &&
                         (activity_phase != SAFETY_OUTPUT_ACCESS_PHASE_FAULT))) ? 1 : ((
                        (safety_output_access_state.activity_phase_inverse != ~activity_phase)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : ((((
                ((
                    ((phase == SAFETY_OUTPUT_ACCESS_PHASE_FAULT) !=
                     (activity_phase == SAFETY_OUTPUT_ACCESS_PHASE_FAULT))) ? 1 : ((((
                    ((
                        (safety_output_access_state.activity_ticket_inverse != ~activity_ticket)) ? 1 : ((
                        (activity_ticket >= next_ticket)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : 0))) {
        valid = 0U;
    }
    for (index = 0U; index < SAFETY_OUTPUT_ACCESS_RESOURCE_COUNT; ++index) {
        const uint64_t active = safety_output_access_state.active[index];

        if ((safety_output_access_state.active_inverse[index] != ~active) ||
            (active >= next_ticket)) {
            valid = 0U;
        }
    }
    return valid;
}

/* 临界区内撤销尚未执行的合并请求；不能据此结束已经登记的 AO 更新。 */
static void SafetyOutputAccess_ClearAoRefresh(void)
{
    safety_output_access_state.ao_refresh_pending = 0U;
    safety_output_access_state.ao_refresh_pending_inverse = UINT32_MAX;
}

/* 锁定关闭并撤销待刷新请求，但不伪造任何旧访问已经结束的事实。 */
static void SafetyOutputAccess_LockFault(void)
{
    SafetyOutputAccess_ClearAoRefresh();
    safety_output_access_state.phase = SAFETY_OUTPUT_ACCESS_PHASE_FAULT;
    safety_output_access_state.phase_inverse = ~SAFETY_OUTPUT_ACCESS_PHASE_FAULT;
    safety_output_access_state.activity_phase = SAFETY_OUTPUT_ACCESS_PHASE_FAULT;
    safety_output_access_state.activity_phase_inverse = ~SAFETY_OUTPUT_ACCESS_PHASE_FAULT;
}

/* 按资源发放唯一普通访问票；64 位耗尽时关闭，绝不回绕复用旧票。 */
SafetyOutputAccessLease SafetyOutputAccess_TryBeginOrdinary(
    SafetyOutputAccessResource resource)
{
    SafetyOutputAccessLease lease = {SAFETY_OUTPUT_ACCESS_INVALID, UINT32_MAX, UINT64_C(0)};
    const uint32_t index = (uint32_t)resource;

    if (index < SAFETY_OUTPUT_ACCESS_RESOURCE_COUNT) {
        if (SafetyOutputAccess_StateIsValid() == 0U) {
            SafetyOutputAccess_LockFault();
            lease.result = SAFETY_OUTPUT_ACCESS_STATE_ERROR;
        } else if (safety_output_access_state.phase == SAFETY_OUTPUT_ACCESS_PHASE_FAULT) {
            /* 故障锁闭不是主动取消，后续调用仍必须收到真实失败。 */
            lease.result = SAFETY_OUTPUT_ACCESS_STATE_ERROR;
        } else if (safety_output_access_state.phase == SAFETY_OUTPUT_ACCESS_PHASE_CLOSING) {
            lease.result = SAFETY_OUTPUT_ACCESS_CLOSED;
        } else if (safety_output_access_state.active[index] != UINT64_C(0)) {
            lease.result = SAFETY_OUTPUT_ACCESS_BUSY;
        } else if (safety_output_access_state.next_ticket == UINT64_MAX) {
            SafetyOutputAccess_LockFault();
            lease.result = SAFETY_OUTPUT_ACCESS_EXHAUSTED;
        } else {
            const uint64_t ticket = safety_output_access_state.next_ticket;
            const uint64_t next_ticket = ticket + UINT64_C(1);

            safety_output_access_state.active[index] = ticket;
            safety_output_access_state.active_inverse[index] = ~ticket;
            safety_output_access_state.next_ticket = next_ticket;
            safety_output_access_state.next_ticket_inverse = ~next_ticket;
            lease.resource = index;
            lease.ticket = ticket;
            lease.result = SAFETY_OUTPUT_ACCESS_GRANTED;
        }
    }
    return lease;
}

/*
 * 函数用途：由唯一在途操作票登记短写入，不因普通关闭而截断旧操作的参数收尾。
 * 调用场景：调用者持有短临界区，长操作在运动前后分段取得参数资源。
 * 关键约束：必须验证原资源/票号；故障和耗尽拒绝，旧根票归还后不能再派生；子票仍独立参加排空。
 */
SafetyOutputAccessLease SafetyOutputAccess_TryBeginParameterSuboperation(
    SafetyOutputAccessLease operation)
{
    SafetyOutputAccessLease lease = {SAFETY_OUTPUT_ACCESS_INVALID, UINT32_MAX, UINT64_C(0)};
    const uint32_t index = (uint32_t)SAFETY_OUTPUT_ACCESS_PARAM_WRITE;

    if (SafetyOutputAccess_StateIsValid() == 0U) {
        SafetyOutputAccess_LockFault();
        lease.result = SAFETY_OUTPUT_ACCESS_STATE_ERROR;
    } else if (safety_output_access_state.phase == SAFETY_OUTPUT_ACCESS_PHASE_FAULT) {
        lease.result = SAFETY_OUTPUT_ACCESS_STATE_ERROR;
    } else if (((((
                   ((
                       (operation.result != SAFETY_OUTPUT_ACCESS_GRANTED)) ? 1 : ((
                       (operation.resource != (uint32_t)SAFETY_OUTPUT_ACCESS_PARAM_OPERATION)) ? 1 : 0))) != 0)) ? 1 : ((((
                   ((
                       (operation.ticket == UINT64_C(0))) ? 1 : ((((
                       ((
                           (operation.ticket == UINT64_MAX)) ? 1 : ((
                           (safety_output_access_state.active[SAFETY_OUTPUT_ACCESS_PARAM_OPERATION] != operation.ticket)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : 0))) {
        /* 不把其它资源或已归还的操作票解释为跨关闭权限。 */
    } else if (safety_output_access_state.active[index] != UINT64_C(0)) {
        lease.result = SAFETY_OUTPUT_ACCESS_BUSY;
    } else if (safety_output_access_state.next_ticket == UINT64_MAX) {
        SafetyOutputAccess_LockFault();
        lease.result = SAFETY_OUTPUT_ACCESS_EXHAUSTED;
    } else {
        const uint64_t ticket = safety_output_access_state.next_ticket;
        const uint64_t next_ticket = ticket + UINT64_C(1);

        safety_output_access_state.active[index] = ticket;
        safety_output_access_state.active_inverse[index] = ~ticket;
        safety_output_access_state.next_ticket = next_ticket;
        safety_output_access_state.next_ticket_inverse = ~next_ticket;
        lease.result = SAFETY_OUTPUT_ACCESS_GRANTED;
        lease.resource = index;
        lease.ticket = ticket;
    }
    return lease;
}

/* 关闭或耗尽后仍允许已登记访问归还；旧票、错资源与重复归还均不清在途记录。 */
SafetyOutputAccessResult SafetyOutputAccess_EndOrdinary(SafetyOutputAccessLease lease)
{
    SafetyOutputAccessResult result = SAFETY_OUTPUT_ACCESS_INVALID;

    if (SafetyOutputAccess_StateIsValid() == 0U) {
        SafetyOutputAccess_LockFault();
        result = SAFETY_OUTPUT_ACCESS_STATE_ERROR;
    } else if ((lease.result == SAFETY_OUTPUT_ACCESS_GRANTED) &&
               (lease.resource < SAFETY_OUTPUT_ACCESS_RESOURCE_COUNT) &&
               (lease.ticket != UINT64_C(0)) && (lease.ticket != UINT64_MAX)) {
        if (safety_output_access_state.active[lease.resource] == lease.ticket) {
            safety_output_access_state.active[lease.resource] = UINT64_C(0);
            safety_output_access_state.active_inverse[lease.resource] = UINT64_MAX;
            /* 有效旧票可以结束，但故障锁闭不能被归还动作变成普通成功。 */
            result = (safety_output_access_state.phase == SAFETY_OUTPUT_ACCESS_PHASE_FAULT) ?
                     SAFETY_OUTPUT_ACCESS_STATE_ERROR : SAFETY_OUTPUT_ACCESS_RELEASED;
        }
    } else { /* No action. */ }
    return result;
}

/*
 * 函数用途：只读核验已登记的唯一票号，供同一普通事务的显式子操作使用。
 * 调用场景：调用者持有短临界区，在读写参数保存状态前检查原访问仍在途。
 * 关键约束：不延长、不归还、不新建票据；主动关闭允许旧票完成，损坏或故障关闭拒绝。
 */
SafetyOutputAccessResult SafetyOutputAccess_CheckOrdinary(SafetyOutputAccessLease lease)
{
    SafetyOutputAccessResult result = SAFETY_OUTPUT_ACCESS_INVALID;

    if (SafetyOutputAccess_StateIsValid() == 0U) {
        SafetyOutputAccess_LockFault();
        result = SAFETY_OUTPUT_ACCESS_STATE_ERROR;
    } else if (safety_output_access_state.phase == SAFETY_OUTPUT_ACCESS_PHASE_FAULT) {
        result = SAFETY_OUTPUT_ACCESS_STATE_ERROR;
    } else if (((((
                   ((
                       (lease.result == SAFETY_OUTPUT_ACCESS_GRANTED)) ? ((
                       (lease.resource < SAFETY_OUTPUT_ACCESS_RESOURCE_COUNT)) ? 1 : 0) : 0)) != 0)) ? ((((
                   ((
                       (lease.ticket != UINT64_C(0))) ? ((((
                       ((
                           (lease.ticket != UINT64_MAX)) ? ((
                           (safety_output_access_state.active[lease.resource] == lease.ticket)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) {
        result = SAFETY_OUTPUT_ACCESS_GRANTED;
    } else { /* No action. */ }
    return result;
}

/*
 * 函数用途：核验当前是否允许发布或消费新的普通命令，不借用已有输出或参数票据。
 * 调用场景：命令仲裁与实际邮箱操作处于调用者同一短临界区。
 * 关键约束：资源忙不关闭命令准入；损坏、故障及唯一票号耗尽均不能解释为开放。
 */
SafetyOutputAccessResult SafetyOutputAccess_CheckOrdinaryAdmission(void)
{
    SafetyOutputAccessResult result;

    if (SafetyOutputAccess_StateIsValid() == 0U) {
        SafetyOutputAccess_LockFault();
        result = SAFETY_OUTPUT_ACCESS_STATE_ERROR;
    } else if (((
                   (safety_output_access_state.phase == SAFETY_OUTPUT_ACCESS_PHASE_FAULT)) ? 1 : ((
                   (safety_output_access_state.activity_phase == SAFETY_OUTPUT_ACCESS_PHASE_FAULT)) ? 1 : 0))) {
        result = SAFETY_OUTPUT_ACCESS_STATE_ERROR;
    } else if (((
                   (safety_output_access_state.phase == SAFETY_OUTPUT_ACCESS_PHASE_CLOSING)) ? 1 : ((
                   (safety_output_access_state.activity_phase == SAFETY_OUTPUT_ACCESS_PHASE_CLOSING)) ? 1 : 0))) {
        result = SAFETY_OUTPUT_ACCESS_CLOSED;
    } else if (safety_output_access_state.next_ticket == UINT64_MAX) {
        SafetyOutputAccess_LockFault();
        result = SAFETY_OUTPUT_ACCESS_EXHAUSTED;
    } else {
        result = SAFETY_OUTPUT_ACCESS_GRANTED;
    }
    return result;
}

/* 在首个普通动作前取得唯一活动票；与七种资源共享不回绕的票号空间。 */
SafetyOutputActivityLease SafetyOutputAccess_TryBeginOrdinaryActivity(void)
{
    SafetyOutputActivityLease activity = {SAFETY_OUTPUT_ACCESS_INVALID, UINT32_MAX, UINT64_C(0)};

    if (SafetyOutputAccess_StateIsValid() == 0U) {
        SafetyOutputAccess_LockFault();
        activity.result = SAFETY_OUTPUT_ACCESS_STATE_ERROR;
    } else if (((
                   (safety_output_access_state.phase == SAFETY_OUTPUT_ACCESS_PHASE_FAULT)) ? 1 : ((
                   (safety_output_access_state.activity_phase == SAFETY_OUTPUT_ACCESS_PHASE_FAULT)) ? 1 : 0))) {
        activity.result = SAFETY_OUTPUT_ACCESS_STATE_ERROR;
    } else if (((
                   (safety_output_access_state.phase == SAFETY_OUTPUT_ACCESS_PHASE_CLOSING)) ? 1 : ((
                   (safety_output_access_state.activity_phase == SAFETY_OUTPUT_ACCESS_PHASE_CLOSING)) ? 1 : 0))) {
        activity.result = SAFETY_OUTPUT_ACCESS_CLOSED;
    } else if (safety_output_access_state.activity_ticket != UINT64_C(0)) {
        activity.result = SAFETY_OUTPUT_ACCESS_BUSY;
    } else if (safety_output_access_state.next_ticket == UINT64_MAX) {
        SafetyOutputAccess_LockFault();
        activity.result = SAFETY_OUTPUT_ACCESS_EXHAUSTED;
    } else {
        const uint64_t ticket = safety_output_access_state.next_ticket;
        const uint64_t next_ticket = ticket + UINT64_C(1);

        safety_output_access_state.activity_ticket = ticket;
        safety_output_access_state.activity_ticket_inverse = ~ticket;
        safety_output_access_state.next_ticket = next_ticket;
        safety_output_access_state.next_ticket_inverse = ~next_ticket;
        activity.result = SAFETY_OUTPUT_ACCESS_GRANTED;
        activity.reserved = 0U;
        activity.ticket = ticket;
    }
    return activity;
}

/* 只核验原活动票；关闭后核验成功仍不能用于准入新的后台或调试步骤。 */
SafetyOutputAccessResult SafetyOutputAccess_CheckOrdinaryActivity(SafetyOutputActivityLease activity)
{
    SafetyOutputAccessResult result = SAFETY_OUTPUT_ACCESS_INVALID;

    if (SafetyOutputAccess_StateIsValid() == 0U) {
        SafetyOutputAccess_LockFault();
        result = SAFETY_OUTPUT_ACCESS_STATE_ERROR;
    } else if (((
                   (safety_output_access_state.phase == SAFETY_OUTPUT_ACCESS_PHASE_FAULT)) ? 1 : ((
                   (safety_output_access_state.activity_phase == SAFETY_OUTPUT_ACCESS_PHASE_FAULT)) ? 1 : 0))) {
        result = SAFETY_OUTPUT_ACCESS_STATE_ERROR;
    } else if (((((
                   (((activity.result == SAFETY_OUTPUT_ACCESS_GRANTED)) ? (((activity.reserved == 0U)) ? 1 : 0) : 0)) != 0)) ? ((((
                   ((
                       (activity.ticket != UINT64_C(0))) ? ((((
                       ((
                           (activity.ticket != UINT64_MAX)) ? ((
                           (safety_output_access_state.activity_ticket == activity.ticket)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) {
        result = SAFETY_OUTPUT_ACCESS_GRANTED;
    } else { /* No action. */ }
    return result;
}

/* 原活动返回后归还唯一票据，不能凭错票提前报告旧代码已经退出。 */
SafetyOutputAccessResult SafetyOutputAccess_EndOrdinaryActivity(SafetyOutputActivityLease activity)
{
    SafetyOutputAccessResult result = SAFETY_OUTPUT_ACCESS_INVALID;

    if (SafetyOutputAccess_StateIsValid() == 0U) {
        SafetyOutputAccess_LockFault();
        result = SAFETY_OUTPUT_ACCESS_STATE_ERROR;
    } else if (((((
                   (((activity.result == SAFETY_OUTPUT_ACCESS_GRANTED)) ? (((activity.reserved == 0U)) ? 1 : 0) : 0)) != 0)) ? ((((
                   ((
                       (activity.ticket != UINT64_C(0))) ? ((((
                       ((
                           (activity.ticket != UINT64_MAX)) ? ((
                           (safety_output_access_state.activity_ticket == activity.ticket)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) {
        safety_output_access_state.activity_ticket = UINT64_C(0);
        safety_output_access_state.activity_ticket_inverse = UINT64_MAX;
        /* 归还票据后任一相位有故障仍返回状态错误，保持原锁闭语义。 */
        result =( (((
                      (safety_output_access_state.phase == SAFETY_OUTPUT_ACCESS_PHASE_FAULT)) ? 1 : ((
                      (safety_output_access_state.activity_phase == SAFETY_OUTPUT_ACCESS_PHASE_FAULT)) ? 1 : 0))) != 0) ?
                 SAFETY_OUTPUT_ACCESS_STATE_ERROR : SAFETY_OUTPUT_ACCESS_RELEASED;
    } else {
        /* 活动归还失败不能留下可重用的空账本；不释放未知活动，锁闭等待受检恢复。 */
        SafetyOutputAccess_LockFault();
    }
    return result;
}

/* 观察活动票是否归还；既不清理旧邮箱，也不证明任何硬件到位。 */
SafetyOutputCloseStatus SafetyOutputAccess_GetOrdinaryActivityCloseStatus(void)
{
    SafetyOutputCloseStatus status = SAFETY_OUTPUT_CLOSE_FAULT;

    if (SafetyOutputAccess_StateIsValid() == 0U) {
        SafetyOutputAccess_LockFault();
    } else if (((
                   (safety_output_access_state.phase == SAFETY_OUTPUT_ACCESS_PHASE_FAULT)) ? 1 : ((
                   (safety_output_access_state.activity_phase == SAFETY_OUTPUT_ACCESS_PHASE_FAULT)) ? 1 : 0))) {
        status = SAFETY_OUTPUT_CLOSE_FAULT;
    } else if (((
                   (safety_output_access_state.phase == SAFETY_OUTPUT_ACCESS_PHASE_OPEN)) ? ((
                   (safety_output_access_state.activity_phase == SAFETY_OUTPUT_ACCESS_PHASE_OPEN)) ? 1 : 0) : 0)) {
        status = SAFETY_OUTPUT_CLOSE_OPEN;
    } else {
        status = (safety_output_access_state.activity_ticket == UINT64_C(0)) ?
                 SAFETY_OUTPUT_CLOSE_QUIESCENT : SAFETY_OUTPUT_CLOSE_DRAINING;
    }
    return status;
}

/* 只有已确认持久化意图的协调器才可调用；当前产品尚无调用点。 */
SafetyOutputCloseStatus SafetyOutputAccess_CloseActivity(void)
{
    if (SafetyOutputAccess_StateIsValid() == 0U) {
        SafetyOutputAccess_LockFault();
    } else if (safety_output_access_state.activity_phase == SAFETY_OUTPUT_ACCESS_PHASE_OPEN) {
        safety_output_access_state.activity_phase = SAFETY_OUTPUT_ACCESS_PHASE_CLOSING;
        safety_output_access_state.activity_phase_inverse = ~SAFETY_OUTPUT_ACCESS_PHASE_CLOSING;
    } else {
        /* 重复关闭不重开，不结束旧活动，也不触碰七种输出或参数访问。 */
    }
    return SafetyOutputAccess_GetOrdinaryActivityCloseStatus();
}

/* 关闭活动并等旧写者结束后保留原SAVE票；此时输出门尚未关闭。 */
SafetyOutputAccessLease SafetyOutputAccess_TryBeginFinalPersistence(void)
{
    SafetyOutputAccessLease persistence = {SAFETY_OUTPUT_ACCESS_INVALID, UINT32_MAX, UINT64_C(0)};

    if (SafetyOutputAccess_StateIsValid() == 0U) {
        SafetyOutputAccess_LockFault();
        persistence.result = SAFETY_OUTPUT_ACCESS_STATE_ERROR;
    } else if (safety_output_access_state.phase == SAFETY_OUTPUT_ACCESS_PHASE_FAULT) {
        persistence.result = SAFETY_OUTPUT_ACCESS_STATE_ERROR;
    } else if (((
                   (safety_output_access_state.phase != SAFETY_OUTPUT_ACCESS_PHASE_OPEN)) ? 1 : ((
                   (safety_output_access_state.activity_phase != SAFETY_OUTPUT_ACCESS_PHASE_CLOSING)) ? 1 : 0))) {
        /* 必须由协调器先关闭活动；不补做任何相位变化。 */
    } else if (((
                   (safety_output_access_state.activity_ticket != UINT64_C(0))) ? 1 : ((((
                   ((
                       (safety_output_access_state.active[SAFETY_OUTPUT_ACCESS_PARAM_WRITE] != UINT64_C(0))) ? 1 : ((
                       (safety_output_access_state.active[SAFETY_OUTPUT_ACCESS_PARAM_OPERATION] != UINT64_C(0))) ? 1 : 0))) != 0)) ? 1 : 0))) {
        persistence.result = SAFETY_OUTPUT_ACCESS_BUSY;
    } else {
        persistence = SafetyOutputAccess_TryBeginOrdinary(SAFETY_OUTPUT_ACCESS_PARAM_SAVE);
    }
    return persistence;
}

/* 只允许原SAVE票在其它资源全部退出后执行最终排空，不新发关闭后的票。 */
SafetyOutputAccessResult SafetyOutputAccess_CheckFinalPersistence(SafetyOutputAccessLease persistence)
{
    uint32_t index;
    SafetyOutputAccessResult result = SAFETY_OUTPUT_ACCESS_INVALID;

    if (SafetyOutputAccess_StateIsValid() == 0U) {
        SafetyOutputAccess_LockFault();
        result = SAFETY_OUTPUT_ACCESS_STATE_ERROR;
    } else if (safety_output_access_state.phase == SAFETY_OUTPUT_ACCESS_PHASE_FAULT) {
        result = SAFETY_OUTPUT_ACCESS_STATE_ERROR;
    } else if (((((
                   ((
                       (persistence.result == SAFETY_OUTPUT_ACCESS_GRANTED)) ? ((((
                       ((
                           (persistence.resource == (uint32_t)SAFETY_OUTPUT_ACCESS_PARAM_SAVE)) ? ((
                           (persistence.ticket != UINT64_C(0))) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? ((((
                   ((((
                       ((
                           (persistence.ticket != UINT64_MAX)) ? ((
                           (safety_output_access_state.active[SAFETY_OUTPUT_ACCESS_PARAM_SAVE] == persistence.ticket)) ? 1 : 0) : 0)) != 0)) ? ((((
                       ((
                           (safety_output_access_state.phase == SAFETY_OUTPUT_ACCESS_PHASE_CLOSING)) ? ((
                           (safety_output_access_state.activity_phase == SAFETY_OUTPUT_ACCESS_PHASE_CLOSING)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) {
        result = (safety_output_access_state.activity_ticket == UINT64_C(0)) ?
                 SAFETY_OUTPUT_ACCESS_GRANTED : SAFETY_OUTPUT_ACCESS_BUSY;
        for (index = 0U; index < SAFETY_OUTPUT_ACCESS_RESOURCE_COUNT; index++) {
            if (((
                    (index != (uint32_t)SAFETY_OUTPUT_ACCESS_PARAM_SAVE)) ? ((
                    (safety_output_access_state.active[index] != UINT64_C(0))) ? 1 : 0) : 0)) {
                result = SAFETY_OUTPUT_ACCESS_BUSY;
            }
        }
    } else { /* No action. */ }
    return result;
}

/* TIM4 在短临界区内合并请求；门关闭时不能重新留下待刷新的普通工作。 */
uint32_t SafetyOutputAccess_RequestOrdinaryAoRefresh(void)
{
    uint32_t requested = 0U;

    if (SafetyOutputAccess_StateIsValid() == 0U) {
        SafetyOutputAccess_LockFault();
    } else if (safety_output_access_state.phase == SAFETY_OUTPUT_ACCESS_PHASE_OPEN) {
        safety_output_access_state.ao_refresh_pending = 1U;
        safety_output_access_state.ao_refresh_pending_inverse = ~UINT32_C(1);
        requested = 1U;
    } else {
        /* 普通关闭或故障关闭均不重新排队；实际输出仍由独立登记保护。 */
    }
    return requested;
}

/* 恢复或消费路径在短临界区内查询；只报告请求存在，不签发访问票。 */
uint32_t SafetyOutputAccess_HasPendingOrdinaryAoRefresh(void)
{
    uint32_t pending = 0U;

    if (SafetyOutputAccess_StateIsValid() == 0U) {
        SafetyOutputAccess_LockFault();
    } else if (safety_output_access_state.phase == SAFETY_OUTPUT_ACCESS_PHASE_OPEN) {
        pending = safety_output_access_state.ao_refresh_pending;
    } else {
        /* 关闭后即使 PendSV 已被挂起，也不能把它解释为一个新的 AO 请求。 */
    }
    return pending;
}

/* PendSV 在同一短临界区内取得整次更新登记再消费请求；忙时不丢掉合并请求。 */
SafetyOutputAccessLease SafetyOutputAccess_TakeOrdinaryAoRefresh(void)
{
    SafetyOutputAccessLease lease = {SAFETY_OUTPUT_ACCESS_INVALID, UINT32_MAX, UINT64_C(0)};

    if (SafetyOutputAccess_StateIsValid() == 0U) {
        SafetyOutputAccess_LockFault();
        lease.result = SAFETY_OUTPUT_ACCESS_STATE_ERROR;
    } else if (safety_output_access_state.phase == SAFETY_OUTPUT_ACCESS_PHASE_FAULT) {
        /* 不因故障状态反码已一致，就把它降格为正常关闭。 */
        lease.result = SAFETY_OUTPUT_ACCESS_STATE_ERROR;
    } else if (safety_output_access_state.phase == SAFETY_OUTPUT_ACCESS_PHASE_CLOSING) {
        lease.result = SAFETY_OUTPUT_ACCESS_CLOSED;
    } else if (safety_output_access_state.ao_refresh_pending != 0U) {
        lease = SafetyOutputAccess_TryBeginOrdinary(SAFETY_OUTPUT_ACCESS_AO_SERVICE);
        if (lease.result == SAFETY_OUTPUT_ACCESS_GRANTED) {
            SafetyOutputAccess_ClearAoRefresh();
        }
    } else {
        /* 无请求不建立访问票，也不占用 AO 服务窗口。 */
    }
    return lease;
}

/* 读取在途状态，损坏时锁定关闭；调用方持有短临界区，排空不代表完整安全接管。 */
SafetyOutputCloseStatus SafetyOutputAccess_GetCloseStatus(void)
{
    SafetyOutputCloseStatus status = SAFETY_OUTPUT_CLOSE_FAULT;

    if (SafetyOutputAccess_StateIsValid() == 0U) {
        SafetyOutputAccess_LockFault();
    } else if (safety_output_access_state.phase == SAFETY_OUTPUT_ACCESS_PHASE_OPEN) {
        status = SAFETY_OUTPUT_CLOSE_OPEN;
    } else if (safety_output_access_state.phase == SAFETY_OUTPUT_ACCESS_PHASE_CLOSING) {
        uint32_t index;

        status = (safety_output_access_state.activity_ticket == UINT64_C(0)) ?
                 SAFETY_OUTPUT_CLOSE_QUIESCENT : SAFETY_OUTPUT_CLOSE_DRAINING;
        for (index = 0U; index < SAFETY_OUTPUT_ACCESS_RESOURCE_COUNT; ++index) {
            if (safety_output_access_state.active[index] != UINT64_C(0)) {
                status = SAFETY_OUTPUT_CLOSE_DRAINING;
            }
        }
    } else {
        /* 故障关闭即使没有在途访问，也不能报告正常交接已排空。 */
        status = SAFETY_OUTPUT_CLOSE_FAULT;
    }
    return status;
}

/* 单向关闭新登记，保留旧访问直到归还；本步没有普通重开或安全写授权接口。 */
SafetyOutputCloseStatus SafetyOutputAccess_CloseOrdinary(void)
{
    if (SafetyOutputAccess_StateIsValid() == 0U) {
        SafetyOutputAccess_LockFault();
    } else if (safety_output_access_state.phase == SAFETY_OUTPUT_ACCESS_PHASE_OPEN) {
        SafetyOutputAccess_ClearAoRefresh();
        safety_output_access_state.phase = SAFETY_OUTPUT_ACCESS_PHASE_CLOSING;
        safety_output_access_state.phase_inverse = ~SAFETY_OUTPUT_ACCESS_PHASE_CLOSING;
    } else {
        /* 重复关闭保持原相位和在途票号，不能借此清除故障或结束旧写入。 */
    }
    return SafetyOutputAccess_GetCloseStatus();
}

#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
/* 工程准入独立生命周期；普通旧票不能重开原单向门，所有调用共用调用者PRIMASK。 */
static const void *s_engineering_gate_owner;
static uint64_t s_engineering_gate_next = UINT64_C(1);
static uint64_t s_engineering_gate_ticket;
static uint64_t s_engineering_gate_ticket_inverse = UINT64_MAX;
static uint32_t s_engineering_gate_generation;
static uint32_t s_engineering_gate_generation_inverse = UINT32_MAX;
static uint64_t s_engineering_prepared_ticket;
static uint32_t s_engineering_prepared_generation;

/* 核固定工程门身份及状态，不借普通输出访问票。 */
static uint32_t SafetyOutputAccess_EngineeringStateValid(void)
{
    return (s_engineering_gate_next != UINT64_C(0)) &&
        (s_engineering_gate_ticket_inverse == ~s_engineering_gate_ticket) &&
        (s_engineering_gate_generation_inverse == ~s_engineering_gate_generation) &&
        (s_engineering_gate_ticket < s_engineering_gate_next) &&
        ((s_engineering_gate_ticket == UINT64_C(0)) ==
         (s_engineering_gate_owner == NULL));
}

/* 同一短临界区关闭原输出准入，保留原故障锁存。 */
SafetyEngineeringGateLease SafetyOutputAccess_EngineeringClose(const void *owner)
{
    SafetyEngineeringGateLease lease = {SAFETY_OUTPUT_ACCESS_INVALID, NULL,
        UINT64_C(0), 0U};
    if ((owner == NULL) || (SafetyEngineeringGate_IsOwner(owner) != 1U)) { return lease; }
    if ((SafetyOutputAccess_StateIsValid() == 0U) ||
        (SafetyOutputAccess_EngineeringStateValid() == 0U) ||
        (safety_output_access_state.phase == SAFETY_OUTPUT_ACCESS_PHASE_FAULT) ||
        (safety_output_access_state.activity_phase == SAFETY_OUTPUT_ACCESS_PHASE_FAULT)) {
        SafetyOutputAccess_LockFault(); lease.result = SAFETY_OUTPUT_ACCESS_STATE_ERROR;
    } else if (s_engineering_gate_ticket != UINT64_C(0)) {
        if (s_engineering_gate_owner == owner) {
            lease.result = SAFETY_OUTPUT_ACCESS_GRANTED;
            lease.owner = owner; lease.ticket = s_engineering_gate_ticket;
            lease.generation = s_engineering_gate_generation;
        }
    } else if ((safety_output_access_state.phase != SAFETY_OUTPUT_ACCESS_PHASE_OPEN) ||
               (safety_output_access_state.activity_phase != SAFETY_OUTPUT_ACCESS_PHASE_OPEN)) {
        /* 历史单向关闭不产生工程恢复能力。 */
        lease.result = SAFETY_OUTPUT_ACCESS_CLOSED;
    } else if ((s_engineering_gate_next == UINT64_MAX) ||
               (s_engineering_gate_generation == UINT32_MAX)) {
        SafetyOutputAccess_LockFault(); lease.result = SAFETY_OUTPUT_ACCESS_EXHAUSTED;
    } else {
        s_engineering_gate_owner = owner;
        s_engineering_gate_ticket = s_engineering_gate_next++;
        s_engineering_gate_ticket_inverse = ~s_engineering_gate_ticket;
        s_engineering_gate_generation++;
        s_engineering_gate_generation_inverse = ~s_engineering_gate_generation;
        (void)SafetyOutputAccess_CloseActivity();
        (void)SafetyOutputAccess_CloseOrdinary();
        lease.result = SAFETY_OUTPUT_ACCESS_GRANTED;
        lease.owner = owner; lease.ticket = s_engineering_gate_ticket;
        lease.generation = s_engineering_gate_generation;
    }
    return lease;
}

/* 只读核原关门凭据，不重新开启或授输出权。 */
SafetyOutputAccessResult SafetyOutputAccess_EngineeringCheckGate(
    SafetyEngineeringGateLease lease)
{
    SafetyOutputCloseStatus status;
    if ((SafetyOutputAccess_StateIsValid() == 0U) ||
        (SafetyOutputAccess_EngineeringStateValid() == 0U)) {
        SafetyOutputAccess_LockFault(); return SAFETY_OUTPUT_ACCESS_STATE_ERROR;
    }
    if ((safety_output_access_state.phase == SAFETY_OUTPUT_ACCESS_PHASE_FAULT) ||
        (safety_output_access_state.activity_phase == SAFETY_OUTPUT_ACCESS_PHASE_FAULT)) {
        return SAFETY_OUTPUT_ACCESS_STATE_ERROR;
    }
    if ((lease.result != SAFETY_OUTPUT_ACCESS_GRANTED) || (lease.owner == NULL) ||
        (lease.owner != s_engineering_gate_owner) ||
        (lease.ticket == UINT64_C(0)) || (lease.ticket != s_engineering_gate_ticket) ||
        (lease.generation == 0U) || (lease.generation != s_engineering_gate_generation) ||
        (safety_output_access_state.phase != SAFETY_OUTPUT_ACCESS_PHASE_CLOSING) ||
        (safety_output_access_state.activity_phase != SAFETY_OUTPUT_ACCESS_PHASE_CLOSING) ||
        (SafetyEngineeringGate_IsOwner(lease.owner) != 1U)) {
        return SAFETY_OUTPUT_ACCESS_INVALID;
    }
    status = SafetyOutputAccess_GetCloseStatus();
    if (status == SAFETY_OUTPUT_CLOSE_QUIESCENT) { return SAFETY_OUTPUT_ACCESS_GRANTED; }
    return (status == SAFETY_OUTPUT_CLOSE_DRAINING) ?
        SAFETY_OUTPUT_ACCESS_BUSY : SAFETY_OUTPUT_ACCESS_STATE_ERROR;
}

/* CLOSED前核联合准备证明，不能从调用者布尔值授重开。 */
SafetyOutputAccessResult SafetyOutputAccess_EngineeringCheckFinalize(
    SafetyEngineeringGateLease lease, const SafetyEngineeringFinalizeReceipt *receipt)
{
    SafetyOutputAccessResult result = SafetyOutputAccess_EngineeringCheckGate(lease);
    if (result != SAFETY_OUTPUT_ACCESS_GRANTED) { return result; }
    if ((receipt == NULL) || (receipt->gate_owner != lease.owner) ||
        (SafetyEngineeringGate_IsFinalizePrepared(receipt) != 1U)) {
        return SAFETY_OUTPUT_ACCESS_INVALID;
    }
    return SAFETY_OUTPUT_ACCESS_GRANTED;
}

/* 历史分离最终入口继续拒绝，不能绕过共同发布。 */
SafetyOutputAccessResult SafetyOutputAccess_EngineeringFinalize(
    SafetyEngineeringGateLease lease, const SafetyEngineeringFinalizeReceipt *receipt)
{
    /* CLOSED前准备证明不等于持久发布；只有固定板级栅栏独立的无返回发布入口可开双门。 */
    (void)lease; (void)receipt;
    return SAFETY_OUTPUT_ACCESS_INVALID;
}

/* 持久CLOSED前准备输出门交回，缺实际共同证明拒绝。 */
SafetyOutputAccessResult SafetyOutputAccess_EngineeringPreparePublication(
    SafetyEngineeringGateLease lease, const SafetyEngineeringFinalizeReceipt *receipt)
{
    SafetyOutputAccessResult result = SafetyOutputAccess_EngineeringCheckFinalize(lease, receipt);
    if (result != SAFETY_OUTPUT_ACCESS_GRANTED) { return result; }
    s_engineering_prepared_ticket = lease.ticket;
    s_engineering_prepared_generation = lease.generation;
    return SAFETY_OUTPUT_ACCESS_GRANTED;
}

/* 同一最终PRIMASK段发布预检门状态，独立FAULT继续保留。 */
void SafetyOutputAccess_EngineeringCommitPublication(void)
{
    /* 协调器只在核实持久CLOSED后发布该能力，重开不能覆盖独立锁存FAULT。 */
    if ((SafetyEngineeringGate_IsPublishing(s_engineering_gate_owner) == 1U) &&
        (s_engineering_prepared_ticket == s_engineering_gate_ticket) &&
        (s_engineering_prepared_generation == s_engineering_gate_generation) &&
        (s_engineering_prepared_ticket != 0U) &&
        (safety_output_access_state.phase == SAFETY_OUTPUT_ACCESS_PHASE_CLOSING) &&
        (safety_output_access_state.activity_phase == SAFETY_OUTPUT_ACCESS_PHASE_CLOSING)) {
        SafetyOutputAccess_ClearAoRefresh();
        safety_output_access_state.phase = SAFETY_OUTPUT_ACCESS_PHASE_OPEN;
        safety_output_access_state.phase_inverse = ~SAFETY_OUTPUT_ACCESS_PHASE_OPEN;
        safety_output_access_state.activity_phase = SAFETY_OUTPUT_ACCESS_PHASE_OPEN;
        safety_output_access_state.activity_phase_inverse = ~SAFETY_OUTPUT_ACCESS_PHASE_OPEN;
        s_engineering_gate_owner = NULL;
        s_engineering_gate_ticket = UINT64_C(0);
        s_engineering_gate_ticket_inverse = UINT64_MAX;
    }
    s_engineering_prepared_ticket = 0U;
    s_engineering_prepared_generation = 0U;
}

/* 纯RAM查询独立输出版禁止，不调用输出设备。 */
uint8_t SafetyOutputAccess_EngineeringFaultInhibited(void)
{
    return (uint8_t)((SafetyOutputAccess_StateIsValid() == 0U) ||
        (SafetyOutputAccess_EngineeringStateValid() == 0U) ||
        (safety_output_access_state.phase == SAFETY_OUTPUT_ACCESS_PHASE_FAULT) ||
        (safety_output_access_state.activity_phase == SAFETY_OUTPUT_ACCESS_PHASE_FAULT));
}
#endif

#if defined(SAFETY_RUNTIME_VALIDATION_HOOKS)
/* 仅测试重建上电状态；正式产品绝不能借此重开已关闭的普通输出。 */
void SafetyOutputAccess_TestReset(void)
{
    const SafetyOutputAccessState initial = {
        SAFETY_OUTPUT_ACCESS_PHASE_OPEN, ~SAFETY_OUTPUT_ACCESS_PHASE_OPEN,
        0U, UINT32_MAX,
        UINT64_C(1), ~UINT64_C(1),
        {UINT64_C(0), UINT64_C(0), UINT64_C(0), UINT64_C(0), UINT64_C(0), UINT64_C(0), UINT64_C(0)},
        {UINT64_MAX, UINT64_MAX, UINT64_MAX, UINT64_MAX, UINT64_MAX, UINT64_MAX, UINT64_MAX},
        SAFETY_OUTPUT_ACCESS_PHASE_OPEN, ~SAFETY_OUTPUT_ACCESS_PHASE_OPEN,
        UINT64_C(0), UINT64_MAX
    };
    safety_output_access_state = initial;
}

/* 仅测试终止票号，不作为业务设置入口。 */
void SafetyOutputAccess_TestSetNextTicket(uint64_t ticket)
{
    safety_output_access_state.next_ticket = ticket;
    safety_output_access_state.next_ticket_inverse = ~ticket;
}

/* 仅测试反码损坏后的失败关闭。 */
void SafetyOutputAccess_TestCorruptState(void)
{
    safety_output_access_state.next_ticket_inverse ^= UINT64_C(1);
}

/* 仅测试待刷新状态损坏后的失败关闭，不向产品提供请求注入后门。 */
void SafetyOutputAccess_TestCorruptPendingRefresh(void)
{
    safety_output_access_state.ao_refresh_pending_inverse ^= UINT32_C(1);
}
#endif
