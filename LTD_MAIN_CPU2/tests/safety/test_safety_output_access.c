/*
 * 测试职责：覆盖普通输出登记、关闭排空、旧票拒绝、终止值和损坏状态。
 * 证据边界：串行调用模拟调用者短临界区，不证明目标板抢占时序或安全输出到位。
 */
#include "../../Services/Safety/Internal/Port/safety_output_access_internal.h"

#include <stddef.h>

#define TEST_CHECK(condition_) do { if (!(condition_)) { return (uint32_t)__LINE__; } } while (0)

/* 穷举七种资源的全部在途组合，关闭撤销排队项但不提前结束任何在途访问。 */
static uint32_t TestSafetyOutputAccess_Drain(void)
{
    uint32_t mask;

    for (mask = 0U; mask < 128U; ++mask) {
        SafetyOutputAccessLease leases[7];
        uint32_t active = mask;
        uint32_t index;

        SafetyOutputAccess_TestReset();
        TEST_CHECK(SafetyOutputAccess_GetCloseStatus() == SAFETY_OUTPUT_CLOSE_OPEN);
        for (index = 0U; index < 7U; ++index) {
            if ((mask & (1U << index)) != 0U) {
                leases[index] = SafetyOutputAccess_TryBeginOrdinary((SafetyOutputAccessResource)index);
                TEST_CHECK(leases[index].result == SAFETY_OUTPUT_ACCESS_GRANTED);
                TEST_CHECK(leases[index].ticket != UINT64_C(0));
                TEST_CHECK(SafetyOutputAccess_TryBeginOrdinary((SafetyOutputAccessResource)index).result ==
                           SAFETY_OUTPUT_ACCESS_BUSY);
            }
        }
        TEST_CHECK(SafetyOutputAccess_RequestOrdinaryAoRefresh() == 1U);
        TEST_CHECK(SafetyOutputAccess_HasPendingOrdinaryAoRefresh() == 1U);
        TEST_CHECK(SafetyOutputAccess_CloseOrdinary() ==
                   ((mask == 0U) ? SAFETY_OUTPUT_CLOSE_QUIESCENT : SAFETY_OUTPUT_CLOSE_DRAINING));
        TEST_CHECK(SafetyOutputAccess_HasPendingOrdinaryAoRefresh() == 0U);
        TEST_CHECK(SafetyOutputAccess_RequestOrdinaryAoRefresh() == 0U);
        TEST_CHECK(SafetyOutputAccess_TakeOrdinaryAoRefresh().result == SAFETY_OUTPUT_ACCESS_CLOSED);
        for (index = 0U; index < 7U; ++index) {
            TEST_CHECK(SafetyOutputAccess_TryBeginOrdinary((SafetyOutputAccessResource)index).result ==
                       SAFETY_OUTPUT_ACCESS_CLOSED);
            if ((mask & (1U << index)) != 0U) {
                TEST_CHECK(SafetyOutputAccess_EndOrdinary(leases[index]) == SAFETY_OUTPUT_ACCESS_RELEASED);
                TEST_CHECK(SafetyOutputAccess_EndOrdinary(leases[index]) == SAFETY_OUTPUT_ACCESS_INVALID);
                active &= ~(1U << index);
            }
            TEST_CHECK(SafetyOutputAccess_CloseOrdinary() ==
                       ((active == 0U) ? SAFETY_OUTPUT_CLOSE_QUIESCENT : SAFETY_OUTPUT_CLOSE_DRAINING));
        }
    }
    return 0U;
}

/* 旧票及错资源归还不能清掉较新的访问，七种资源共享唯一票号。 */
static uint32_t TestSafetyOutputAccess_StaleLease(void)
{
    SafetyOutputAccessLease old;
    SafetyOutputAccessLease current;
    SafetyOutputAccessLease other;
    SafetyOutputAccessLease invalid;

    SafetyOutputAccess_TestReset();
    old = SafetyOutputAccess_TryBeginOrdinary(SAFETY_OUTPUT_ACCESS_AO_FRAME);
    TEST_CHECK(SafetyOutputAccess_EndOrdinary(old) == SAFETY_OUTPUT_ACCESS_RELEASED);
    current = SafetyOutputAccess_TryBeginOrdinary(SAFETY_OUTPUT_ACCESS_AO_FRAME);
    other = SafetyOutputAccess_TryBeginOrdinary(SAFETY_OUTPUT_ACCESS_RELAY);
    TEST_CHECK((old.ticket < current.ticket) && (current.ticket < other.ticket));
    TEST_CHECK(SafetyOutputAccess_EndOrdinary(old) == SAFETY_OUTPUT_ACCESS_INVALID);
    invalid = current;
    invalid.resource = other.resource;
    TEST_CHECK(SafetyOutputAccess_EndOrdinary(invalid) == SAFETY_OUTPUT_ACCESS_INVALID);
    invalid = current;
    invalid.result = SAFETY_OUTPUT_ACCESS_INVALID;
    TEST_CHECK(SafetyOutputAccess_EndOrdinary(invalid) == SAFETY_OUTPUT_ACCESS_INVALID);
    invalid = current;
    invalid.ticket = UINT64_C(0);
    TEST_CHECK(SafetyOutputAccess_EndOrdinary(invalid) == SAFETY_OUTPUT_ACCESS_INVALID);
    invalid.ticket = UINT64_MAX;
    TEST_CHECK(SafetyOutputAccess_EndOrdinary(invalid) == SAFETY_OUTPUT_ACCESS_INVALID);
    invalid = current;
    invalid.resource = UINT32_MAX;
    TEST_CHECK(SafetyOutputAccess_EndOrdinary(invalid) == SAFETY_OUTPUT_ACCESS_INVALID);
    TEST_CHECK(SafetyOutputAccess_TryBeginOrdinary((SafetyOutputAccessResource)7).result ==
               SAFETY_OUTPUT_ACCESS_INVALID);
    TEST_CHECK(SafetyOutputAccess_TryBeginOrdinary((SafetyOutputAccessResource)-1).result ==
               SAFETY_OUTPUT_ACCESS_INVALID);
    TEST_CHECK(SafetyOutputAccess_CloseOrdinary() == SAFETY_OUTPUT_CLOSE_DRAINING);
    TEST_CHECK(SafetyOutputAccess_EndOrdinary(current) == SAFETY_OUTPUT_ACCESS_RELEASED);
    TEST_CHECK(SafetyOutputAccess_GetCloseStatus() == SAFETY_OUTPUT_CLOSE_DRAINING);
    TEST_CHECK(SafetyOutputAccess_EndOrdinary(other) == SAFETY_OUTPUT_ACCESS_RELEASED);
    TEST_CHECK(SafetyOutputAccess_GetCloseStatus() == SAFETY_OUTPUT_CLOSE_QUIESCENT);
    return 0U;
}

/* 耗尽和内容损坏都失败关闭；不可把故障关闭或零票解释为正常排空。 */
static uint32_t TestSafetyOutputAccess_FailClosed(void)
{
    SafetyOutputAccessLease last;

    SafetyOutputAccess_TestReset();
    SafetyOutputAccess_TestSetNextTicket(UINT64_MAX - UINT64_C(1));
    last = SafetyOutputAccess_TryBeginOrdinary(SAFETY_OUTPUT_ACCESS_AO_SEQUENCE);
    TEST_CHECK(last.result == SAFETY_OUTPUT_ACCESS_GRANTED);
    TEST_CHECK(last.ticket == (UINT64_MAX - UINT64_C(1)));
    TEST_CHECK(SafetyOutputAccess_TryBeginOrdinary(SAFETY_OUTPUT_ACCESS_AO_FRAME).result ==
               SAFETY_OUTPUT_ACCESS_EXHAUSTED);
    TEST_CHECK(SafetyOutputAccess_CloseOrdinary() == SAFETY_OUTPUT_CLOSE_FAULT);
    TEST_CHECK(SafetyOutputAccess_EndOrdinary(last) == SAFETY_OUTPUT_ACCESS_STATE_ERROR);
    TEST_CHECK(SafetyOutputAccess_EndOrdinary(last) == SAFETY_OUTPUT_ACCESS_INVALID);
    TEST_CHECK(SafetyOutputAccess_GetCloseStatus() == SAFETY_OUTPUT_CLOSE_FAULT);
    TEST_CHECK(SafetyOutputAccess_TryBeginOrdinary(SAFETY_OUTPUT_ACCESS_RELAY).result ==
               SAFETY_OUTPUT_ACCESS_STATE_ERROR);
    TEST_CHECK(SafetyOutputAccess_TakeOrdinaryAoRefresh().result == SAFETY_OUTPUT_ACCESS_STATE_ERROR);
    SafetyOutputAccess_TestReset();
    last = SafetyOutputAccess_TryBeginOrdinary(SAFETY_OUTPUT_ACCESS_RELAY);
    SafetyOutputAccess_TestCorruptState();
    TEST_CHECK(SafetyOutputAccess_EndOrdinary(last) == SAFETY_OUTPUT_ACCESS_STATE_ERROR);
    TEST_CHECK(SafetyOutputAccess_TryBeginOrdinary(SAFETY_OUTPUT_ACCESS_AO_FRAME).result ==
               SAFETY_OUTPUT_ACCESS_STATE_ERROR);
    TEST_CHECK(SafetyOutputAccess_GetCloseStatus() == SAFETY_OUTPUT_CLOSE_FAULT);
    SafetyOutputAccess_TestReset();
    SafetyOutputAccess_TestSetNextTicket(UINT64_C(0));
    TEST_CHECK(SafetyOutputAccess_CloseOrdinary() == SAFETY_OUTPUT_CLOSE_FAULT);
    return 0U;
}

/* 合并请求只在取得 AO 服务登记后消费；帧已结束而上层仍在提交时不能报排空。 */
static uint32_t TestSafetyOutputAccess_AoRefresh(void)
{
    SafetyOutputAccessLease foreground;
    SafetyOutputAccessLease deferred;
    SafetyOutputAccessLease frame;

    SafetyOutputAccess_TestReset();
    TEST_CHECK(SafetyOutputAccess_HasPendingOrdinaryAoRefresh() == 0U);
    TEST_CHECK(SafetyOutputAccess_TakeOrdinaryAoRefresh().result == SAFETY_OUTPUT_ACCESS_INVALID);
    TEST_CHECK(SafetyOutputAccess_RequestOrdinaryAoRefresh() == 1U);
    TEST_CHECK(SafetyOutputAccess_RequestOrdinaryAoRefresh() == 1U);
    foreground = SafetyOutputAccess_TryBeginOrdinary(SAFETY_OUTPUT_ACCESS_AO_SERVICE);
    TEST_CHECK(foreground.result == SAFETY_OUTPUT_ACCESS_GRANTED);
    TEST_CHECK(SafetyOutputAccess_TakeOrdinaryAoRefresh().result == SAFETY_OUTPUT_ACCESS_BUSY);
    TEST_CHECK(SafetyOutputAccess_HasPendingOrdinaryAoRefresh() == 1U);
    TEST_CHECK(SafetyOutputAccess_EndOrdinary(foreground) == SAFETY_OUTPUT_ACCESS_RELEASED);
    deferred = SafetyOutputAccess_TakeOrdinaryAoRefresh();
    TEST_CHECK(deferred.result == SAFETY_OUTPUT_ACCESS_GRANTED);
    TEST_CHECK(deferred.resource == (uint32_t)SAFETY_OUTPUT_ACCESS_AO_SERVICE);
    TEST_CHECK(SafetyOutputAccess_HasPendingOrdinaryAoRefresh() == 0U);
    TEST_CHECK(SafetyOutputAccess_TakeOrdinaryAoRefresh().result == SAFETY_OUTPUT_ACCESS_INVALID);
    TEST_CHECK(SafetyOutputAccess_EndOrdinary(foreground) == SAFETY_OUTPUT_ACCESS_INVALID);
    frame = SafetyOutputAccess_TryBeginOrdinary(SAFETY_OUTPUT_ACCESS_AO_FRAME);
    TEST_CHECK(frame.result == SAFETY_OUTPUT_ACCESS_GRANTED);
    TEST_CHECK(SafetyOutputAccess_EndOrdinary(frame) == SAFETY_OUTPUT_ACCESS_RELEASED);
    TEST_CHECK(SafetyOutputAccess_RequestOrdinaryAoRefresh() == 1U);
    TEST_CHECK(SafetyOutputAccess_CloseOrdinary() == SAFETY_OUTPUT_CLOSE_DRAINING);
    TEST_CHECK(SafetyOutputAccess_HasPendingOrdinaryAoRefresh() == 0U);
    TEST_CHECK(SafetyOutputAccess_EndOrdinary(deferred) == SAFETY_OUTPUT_ACCESS_RELEASED);
    TEST_CHECK(SafetyOutputAccess_GetCloseStatus() == SAFETY_OUTPUT_CLOSE_QUIESCENT);

    SafetyOutputAccess_TestReset();
    TEST_CHECK(SafetyOutputAccess_RequestOrdinaryAoRefresh() == 1U);
    SafetyOutputAccess_TestCorruptPendingRefresh();
    TEST_CHECK(SafetyOutputAccess_HasPendingOrdinaryAoRefresh() == 0U);
    TEST_CHECK(SafetyOutputAccess_GetCloseStatus() == SAFETY_OUTPUT_CLOSE_FAULT);
    TEST_CHECK(SafetyOutputAccess_RequestOrdinaryAoRefresh() == 0U);
    TEST_CHECK(SafetyOutputAccess_TakeOrdinaryAoRefresh().result == SAFETY_OUTPUT_ACCESS_STATE_ERROR);

    SafetyOutputAccess_TestReset();
    TEST_CHECK(SafetyOutputAccess_RequestOrdinaryAoRefresh() == 1U);
    SafetyOutputAccess_TestSetNextTicket(UINT64_MAX);
    TEST_CHECK(SafetyOutputAccess_TakeOrdinaryAoRefresh().result == SAFETY_OUTPUT_ACCESS_EXHAUSTED);
    TEST_CHECK(SafetyOutputAccess_HasPendingOrdinaryAoRefresh() == 0U);
    TEST_CHECK(SafetyOutputAccess_GetCloseStatus() == SAFETY_OUTPUT_CLOSE_FAULT);
    return 0U;
}

/*
 * 函数用途：验证子操作只能使用同一在途票据，检查本身不发票、不归还。
 * 调用场景：遍历七种资源、关闭前后、旧票、错误字段以及损坏和终止票号。
 * 关键约束：关闭允许已有票据继续，故障关闭拒绝，即使反码已经一致也不能借旧票恢复。
 */
static uint32_t TestSafetyOutputAccess_Check(void)
{
    uint32_t index;

    for (index = 0U; index < 7U; ++index) {
        SafetyOutputAccessLease lease;
        SafetyOutputAccessLease invalid;
        SafetyOutputAccessLease current;

        SafetyOutputAccess_TestReset();
        lease = SafetyOutputAccess_TryBeginOrdinary((SafetyOutputAccessResource)index);
        TEST_CHECK(SafetyOutputAccess_CheckOrdinary(lease) == SAFETY_OUTPUT_ACCESS_GRANTED);
        TEST_CHECK(SafetyOutputAccess_TryBeginOrdinary((SafetyOutputAccessResource)index).result == SAFETY_OUTPUT_ACCESS_BUSY);
        invalid = lease; invalid.ticket = UINT64_C(0);
        TEST_CHECK(SafetyOutputAccess_CheckOrdinary(invalid) == SAFETY_OUTPUT_ACCESS_INVALID);
        invalid.ticket = UINT64_MAX;
        TEST_CHECK(SafetyOutputAccess_CheckOrdinary(invalid) == SAFETY_OUTPUT_ACCESS_INVALID);
        invalid = lease; invalid.result = SAFETY_OUTPUT_ACCESS_INVALID;
        TEST_CHECK(SafetyOutputAccess_CheckOrdinary(invalid) == SAFETY_OUTPUT_ACCESS_INVALID);
        invalid = lease; invalid.resource = (index + 1U) % 7U;
        TEST_CHECK(SafetyOutputAccess_CheckOrdinary(invalid) == SAFETY_OUTPUT_ACCESS_INVALID);
        invalid = lease; invalid.resource = UINT32_MAX;
        TEST_CHECK(SafetyOutputAccess_CheckOrdinary(invalid) == SAFETY_OUTPUT_ACCESS_INVALID);
        TEST_CHECK(SafetyOutputAccess_EndOrdinary(lease) == SAFETY_OUTPUT_ACCESS_RELEASED);
        TEST_CHECK(SafetyOutputAccess_CheckOrdinary(lease) == SAFETY_OUTPUT_ACCESS_INVALID);
        current = SafetyOutputAccess_TryBeginOrdinary((SafetyOutputAccessResource)index);
        TEST_CHECK(current.ticket > lease.ticket);
        TEST_CHECK(SafetyOutputAccess_CheckOrdinary(lease) == SAFETY_OUTPUT_ACCESS_INVALID);
        TEST_CHECK(SafetyOutputAccess_CloseOrdinary() == SAFETY_OUTPUT_CLOSE_DRAINING);
        TEST_CHECK(SafetyOutputAccess_CheckOrdinary(current) == SAFETY_OUTPUT_ACCESS_GRANTED);
        TEST_CHECK(SafetyOutputAccess_CloseOrdinary() == SAFETY_OUTPUT_CLOSE_DRAINING);
        TEST_CHECK(SafetyOutputAccess_EndOrdinary(current) == SAFETY_OUTPUT_ACCESS_RELEASED);
        TEST_CHECK(SafetyOutputAccess_CheckOrdinary(current) == SAFETY_OUTPUT_ACCESS_INVALID);
        TEST_CHECK(SafetyOutputAccess_GetCloseStatus() == SAFETY_OUTPUT_CLOSE_QUIESCENT);

        SafetyOutputAccess_TestReset();
        lease = SafetyOutputAccess_TryBeginOrdinary((SafetyOutputAccessResource)index);
        SafetyOutputAccess_TestCorruptState();
        TEST_CHECK(SafetyOutputAccess_CheckOrdinary(lease) == SAFETY_OUTPUT_ACCESS_STATE_ERROR);
        TEST_CHECK(SafetyOutputAccess_CheckOrdinary(lease) == SAFETY_OUTPUT_ACCESS_STATE_ERROR);
        TEST_CHECK(SafetyOutputAccess_GetCloseStatus() == SAFETY_OUTPUT_CLOSE_FAULT);

        SafetyOutputAccess_TestReset();
        lease = SafetyOutputAccess_TryBeginOrdinary((SafetyOutputAccessResource)index);
        SafetyOutputAccess_TestSetNextTicket(UINT64_MAX);
        TEST_CHECK(SafetyOutputAccess_TryBeginOrdinary((SafetyOutputAccessResource)((index + 1U) % 7U)).result == SAFETY_OUTPUT_ACCESS_EXHAUSTED);
        TEST_CHECK(SafetyOutputAccess_CheckOrdinary(lease) == SAFETY_OUTPUT_ACCESS_STATE_ERROR);
        TEST_CHECK(SafetyOutputAccess_GetCloseStatus() == SAFETY_OUTPUT_CLOSE_FAULT);
    }
    return 0U;
}

/*
 * 函数用途：验证跨运动根票的子操作只在原根票存活期间可登记，关闭后不新发根票。
 * 调用场景：普通主机并行、关闭、错票/旧票、子票忙、损坏和耗尽的串行模型。
 * 关键约束：根与子独立排空，不为其它资源提供通用关闭旁路。
 */
static uint32_t TestSafetyOutputAccess_ParameterSuboperation(void)
{
    SafetyOutputAccessLease operation;
    SafetyOutputAccessLease ordinary;
    SafetyOutputAccessLease child;
    SafetyOutputAccessLease invalid;
    uint32_t index;

    SafetyOutputAccess_TestReset();
    operation = SafetyOutputAccess_TryBeginOrdinary(SAFETY_OUTPUT_ACCESS_PARAM_OPERATION);
    ordinary = SafetyOutputAccess_TryBeginOrdinary(SAFETY_OUTPUT_ACCESS_PARAM_WRITE);
    TEST_CHECK(operation.result == SAFETY_OUTPUT_ACCESS_GRANTED && ordinary.result == SAFETY_OUTPUT_ACCESS_GRANTED);
    TEST_CHECK(SafetyOutputAccess_TryBeginParameterSuboperation(operation).result == SAFETY_OUTPUT_ACCESS_BUSY);
    TEST_CHECK(SafetyOutputAccess_EndOrdinary(ordinary) == SAFETY_OUTPUT_ACCESS_RELEASED);
    child = SafetyOutputAccess_TryBeginParameterSuboperation(operation);
    TEST_CHECK(child.result == SAFETY_OUTPUT_ACCESS_GRANTED && child.resource == SAFETY_OUTPUT_ACCESS_PARAM_WRITE && child.ticket > operation.ticket);
    TEST_CHECK(SafetyOutputAccess_CloseOrdinary() == SAFETY_OUTPUT_CLOSE_DRAINING);
    TEST_CHECK(SafetyOutputAccess_EndOrdinary(child) == SAFETY_OUTPUT_ACCESS_RELEASED);
    TEST_CHECK(SafetyOutputAccess_GetCloseStatus() == SAFETY_OUTPUT_CLOSE_DRAINING);
    child = SafetyOutputAccess_TryBeginParameterSuboperation(operation);
    TEST_CHECK(child.result == SAFETY_OUTPUT_ACCESS_GRANTED);
    TEST_CHECK(SafetyOutputAccess_EndOrdinary(operation) == SAFETY_OUTPUT_ACCESS_RELEASED);
    TEST_CHECK(SafetyOutputAccess_GetCloseStatus() == SAFETY_OUTPUT_CLOSE_DRAINING);
    TEST_CHECK(SafetyOutputAccess_TryBeginParameterSuboperation(operation).result == SAFETY_OUTPUT_ACCESS_INVALID);
    TEST_CHECK(SafetyOutputAccess_EndOrdinary(child) == SAFETY_OUTPUT_ACCESS_RELEASED);
    TEST_CHECK(SafetyOutputAccess_GetCloseStatus() == SAFETY_OUTPUT_CLOSE_QUIESCENT);
    TEST_CHECK(SafetyOutputAccess_TryBeginOrdinary(SAFETY_OUTPUT_ACCESS_PARAM_OPERATION).result == SAFETY_OUTPUT_ACCESS_CLOSED);

    for (index = 0U; index < 6U; ++index) {
        SafetyOutputAccess_TestReset();
        ordinary = SafetyOutputAccess_TryBeginOrdinary((SafetyOutputAccessResource)index);
        TEST_CHECK(ordinary.result == SAFETY_OUTPUT_ACCESS_GRANTED);
        TEST_CHECK(SafetyOutputAccess_TryBeginParameterSuboperation(ordinary).result == SAFETY_OUTPUT_ACCESS_INVALID);
        TEST_CHECK(SafetyOutputAccess_EndOrdinary(ordinary) == SAFETY_OUTPUT_ACCESS_RELEASED);
    }
    SafetyOutputAccess_TestReset();
    operation = SafetyOutputAccess_TryBeginOrdinary(SAFETY_OUTPUT_ACCESS_PARAM_OPERATION);
    invalid = operation; invalid.ticket = UINT64_C(0);
    TEST_CHECK(SafetyOutputAccess_TryBeginParameterSuboperation(invalid).result == SAFETY_OUTPUT_ACCESS_INVALID);
    invalid.ticket = UINT64_MAX;
    TEST_CHECK(SafetyOutputAccess_TryBeginParameterSuboperation(invalid).result == SAFETY_OUTPUT_ACCESS_INVALID);
    invalid = operation; invalid.result = SAFETY_OUTPUT_ACCESS_INVALID;
    TEST_CHECK(SafetyOutputAccess_TryBeginParameterSuboperation(invalid).result == SAFETY_OUTPUT_ACCESS_INVALID);
    TEST_CHECK(SafetyOutputAccess_EndOrdinary(operation) == SAFETY_OUTPUT_ACCESS_RELEASED);
    ordinary = SafetyOutputAccess_TryBeginOrdinary(SAFETY_OUTPUT_ACCESS_PARAM_OPERATION);
    TEST_CHECK(SafetyOutputAccess_TryBeginParameterSuboperation(operation).result == SAFETY_OUTPUT_ACCESS_INVALID);
    TEST_CHECK(SafetyOutputAccess_EndOrdinary(ordinary) == SAFETY_OUTPUT_ACCESS_RELEASED);

    SafetyOutputAccess_TestReset();
    operation = SafetyOutputAccess_TryBeginOrdinary(SAFETY_OUTPUT_ACCESS_PARAM_OPERATION);
    SafetyOutputAccess_TestCorruptState();
    TEST_CHECK(SafetyOutputAccess_TryBeginParameterSuboperation(operation).result == SAFETY_OUTPUT_ACCESS_STATE_ERROR);
    TEST_CHECK(SafetyOutputAccess_GetCloseStatus() == SAFETY_OUTPUT_CLOSE_FAULT);
    SafetyOutputAccess_TestReset();
    operation = SafetyOutputAccess_TryBeginOrdinary(SAFETY_OUTPUT_ACCESS_PARAM_OPERATION);
    SafetyOutputAccess_TestSetNextTicket(UINT64_MAX);
    TEST_CHECK(SafetyOutputAccess_TryBeginParameterSuboperation(operation).result == SAFETY_OUTPUT_ACCESS_EXHAUSTED);
    TEST_CHECK(SafetyOutputAccess_GetCloseStatus() == SAFETY_OUTPUT_CLOSE_FAULT);
    TEST_CHECK(SafetyOutputAccess_EndOrdinary(operation) == SAFETY_OUTPUT_ACCESS_STATE_ERROR);
    return 0U;
}

/* 准入查询不占资源或消费票号；关闭、损坏、故障及耗尽不能开放新命令。 */
static uint32_t TestSafetyOutputAccess_Admission(void)
{
    uint32_t mask;
    for (mask = 0U; mask < 128U; ++mask) {
        uint32_t index;
        SafetyOutputAccessLease leases[7];
        SafetyOutputAccess_TestReset();
        for (index = 0U; index < 7U; ++index) {
            if ((mask & (1U << index)) != 0U) {
                leases[index] = SafetyOutputAccess_TryBeginOrdinary((SafetyOutputAccessResource)index);
            }
        }
        TEST_CHECK(SafetyOutputAccess_CheckOrdinaryAdmission() == SAFETY_OUTPUT_ACCESS_GRANTED);
        TEST_CHECK(SafetyOutputAccess_CheckOrdinaryAdmission() == SAFETY_OUTPUT_ACCESS_GRANTED);
        for (index = 0U; index < 7U; ++index) {
            if ((mask & (1U << index)) != 0U) {
                TEST_CHECK(SafetyOutputAccess_CheckOrdinary(leases[index]) == SAFETY_OUTPUT_ACCESS_GRANTED);
            }
        }
        (void)SafetyOutputAccess_CloseOrdinary();
        TEST_CHECK(SafetyOutputAccess_CheckOrdinaryAdmission() == SAFETY_OUTPUT_ACCESS_CLOSED);
    }
    SafetyOutputAccess_TestReset();
    TEST_CHECK(SafetyOutputAccess_CheckOrdinaryAdmission() == SAFETY_OUTPUT_ACCESS_GRANTED);
    TEST_CHECK(SafetyOutputAccess_TryBeginOrdinary(SAFETY_OUTPUT_ACCESS_PARAM_WRITE).ticket == UINT64_C(1));
    SafetyOutputAccess_TestCorruptState();
    TEST_CHECK(SafetyOutputAccess_CheckOrdinaryAdmission() == SAFETY_OUTPUT_ACCESS_STATE_ERROR);
    TEST_CHECK(SafetyOutputAccess_CheckOrdinaryAdmission() == SAFETY_OUTPUT_ACCESS_STATE_ERROR);
    SafetyOutputAccess_TestReset();
    SafetyOutputAccess_TestCorruptPendingRefresh();
    TEST_CHECK(SafetyOutputAccess_CheckOrdinaryAdmission() == SAFETY_OUTPUT_ACCESS_STATE_ERROR);
    SafetyOutputAccess_TestReset();
    SafetyOutputAccess_TestSetNextTicket(UINT64_MAX);
    TEST_CHECK(SafetyOutputAccess_CheckOrdinaryAdmission() == SAFETY_OUTPUT_ACCESS_EXHAUSTED);
    TEST_CHECK(SafetyOutputAccess_CheckOrdinaryAdmission() == SAFETY_OUTPUT_ACCESS_STATE_ERROR);
    TEST_CHECK(SafetyOutputAccess_GetCloseStatus() == SAFETY_OUTPUT_CLOSE_FAULT);
    return 0U;
}

/* 活动关闭先停止新业务；旧活动与参数票分别归还，不能提前宣称整个输出账本排空。 */
static uint32_t TestSafetyOutputAccess_Activity(void)
{
    SafetyOutputActivityLease activity;
    SafetyOutputActivityLease stale;
    SafetyOutputAccessLease parameter;

    SafetyOutputAccess_TestReset();
    activity = SafetyOutputAccess_TryBeginOrdinaryActivity();
    TEST_CHECK(activity.result == SAFETY_OUTPUT_ACCESS_GRANTED);
    TEST_CHECK(SafetyOutputAccess_TryBeginOrdinaryActivity().result == SAFETY_OUTPUT_ACCESS_BUSY);
    parameter = SafetyOutputAccess_TryBeginOrdinary(SAFETY_OUTPUT_ACCESS_PARAM_WRITE);
    TEST_CHECK(parameter.result == SAFETY_OUTPUT_ACCESS_GRANTED);
    TEST_CHECK(activity.ticket != parameter.ticket);
    TEST_CHECK(SafetyOutputAccess_CloseOrdinaryActivity() == SAFETY_OUTPUT_CLOSE_DRAINING);
    TEST_CHECK(SafetyOutputAccess_CheckOrdinaryAdmission() == SAFETY_OUTPUT_ACCESS_CLOSED);
    TEST_CHECK(SafetyOutputAccess_TryBeginOrdinaryActivity().result == SAFETY_OUTPUT_ACCESS_CLOSED);
    TEST_CHECK(SafetyOutputAccess_CheckOrdinaryActivity(activity) == SAFETY_OUTPUT_ACCESS_GRANTED);
    TEST_CHECK(SafetyOutputAccess_CheckOrdinary(parameter) == SAFETY_OUTPUT_ACCESS_GRANTED);
    TEST_CHECK(SafetyOutputAccess_GetCloseStatus() == SAFETY_OUTPUT_CLOSE_OPEN);
    TEST_CHECK(SafetyOutputAccess_EndOrdinaryActivity(activity) == SAFETY_OUTPUT_ACCESS_RELEASED);
    TEST_CHECK(SafetyOutputAccess_GetOrdinaryActivityCloseStatus() == SAFETY_OUTPUT_CLOSE_QUIESCENT);
    TEST_CHECK(SafetyOutputAccess_CloseOrdinary() == SAFETY_OUTPUT_CLOSE_DRAINING);
    TEST_CHECK(SafetyOutputAccess_EndOrdinary(parameter) == SAFETY_OUTPUT_ACCESS_RELEASED);
    TEST_CHECK(SafetyOutputAccess_GetCloseStatus() == SAFETY_OUTPUT_CLOSE_QUIESCENT);

    SafetyOutputAccess_TestReset();
    stale = SafetyOutputAccess_TryBeginOrdinaryActivity();
    TEST_CHECK(SafetyOutputAccess_EndOrdinaryActivity(stale) == SAFETY_OUTPUT_ACCESS_RELEASED);
    activity = SafetyOutputAccess_TryBeginOrdinaryActivity();
    TEST_CHECK(SafetyOutputAccess_CheckOrdinaryActivity(stale) == SAFETY_OUTPUT_ACCESS_INVALID);
    TEST_CHECK(SafetyOutputAccess_CloseOrdinary() == SAFETY_OUTPUT_CLOSE_DRAINING);
    TEST_CHECK(SafetyOutputAccess_EndOrdinaryActivity(activity) == SAFETY_OUTPUT_ACCESS_RELEASED);
    TEST_CHECK(SafetyOutputAccess_GetCloseStatus() == SAFETY_OUTPUT_CLOSE_QUIESCENT);

    SafetyOutputAccess_TestReset();
    stale = SafetyOutputAccess_TryBeginOrdinaryActivity();
    TEST_CHECK(SafetyOutputAccess_EndOrdinaryActivity(stale) == SAFETY_OUTPUT_ACCESS_RELEASED);
    activity = SafetyOutputAccess_TryBeginOrdinaryActivity();
    TEST_CHECK(SafetyOutputAccess_EndOrdinaryActivity(stale) == SAFETY_OUTPUT_ACCESS_INVALID);
    TEST_CHECK(SafetyOutputAccess_GetOrdinaryActivityCloseStatus() == SAFETY_OUTPUT_CLOSE_FAULT);
    TEST_CHECK(SafetyOutputAccess_EndOrdinaryActivity(activity) == SAFETY_OUTPUT_ACCESS_STATE_ERROR);
    TEST_CHECK(SafetyOutputAccess_GetCloseStatus() == SAFETY_OUTPUT_CLOSE_FAULT);
    return 0U;
}

/* 最终保存必须沿用关闭前的SAVE票，且等其它资源退出后才具备执行条件。 */
static uint32_t TestSafetyOutputAccess_FinalPersistence(void)
{
    SafetyOutputActivityLease activity;
    SafetyOutputAccessLease save;
    SafetyOutputAccessLease relay;
    SafetyOutputAccessLease stale;

    SafetyOutputAccess_TestReset();
    TEST_CHECK(SafetyOutputAccess_TryBeginFinalPersistence().result == SAFETY_OUTPUT_ACCESS_INVALID);
    activity = SafetyOutputAccess_TryBeginOrdinaryActivity();
    (void)SafetyOutputAccess_CloseOrdinaryActivity();
    TEST_CHECK(SafetyOutputAccess_TryBeginFinalPersistence().result == SAFETY_OUTPUT_ACCESS_BUSY);
    TEST_CHECK(SafetyOutputAccess_EndOrdinaryActivity(activity) == SAFETY_OUTPUT_ACCESS_RELEASED);
    relay = SafetyOutputAccess_TryBeginOrdinary(SAFETY_OUTPUT_ACCESS_RELAY);
    save = SafetyOutputAccess_TryBeginFinalPersistence();
    TEST_CHECK(save.result == SAFETY_OUTPUT_ACCESS_GRANTED);
    TEST_CHECK(SafetyOutputAccess_CheckFinalPersistence(save) == SAFETY_OUTPUT_ACCESS_INVALID);
    TEST_CHECK(SafetyOutputAccess_CloseOrdinary() == SAFETY_OUTPUT_CLOSE_DRAINING);
    TEST_CHECK(SafetyOutputAccess_CheckFinalPersistence(save) == SAFETY_OUTPUT_ACCESS_BUSY);
    TEST_CHECK(SafetyOutputAccess_EndOrdinary(relay) == SAFETY_OUTPUT_ACCESS_RELEASED);
    TEST_CHECK(SafetyOutputAccess_CheckFinalPersistence(save) == SAFETY_OUTPUT_ACCESS_GRANTED);
    stale = save;
    stale.ticket += UINT64_C(1);
    TEST_CHECK(SafetyOutputAccess_CheckFinalPersistence(stale) == SAFETY_OUTPUT_ACCESS_INVALID);
    TEST_CHECK(SafetyOutputAccess_CheckFinalPersistence(save) == SAFETY_OUTPUT_ACCESS_GRANTED);
    TEST_CHECK(SafetyOutputAccess_EndOrdinary(save) == SAFETY_OUTPUT_ACCESS_RELEASED);
    TEST_CHECK(SafetyOutputAccess_CheckFinalPersistence(save) == SAFETY_OUTPUT_ACCESS_INVALID);
    TEST_CHECK(SafetyOutputAccess_GetCloseStatus() == SAFETY_OUTPUT_CLOSE_QUIESCENT);
    TEST_CHECK(SafetyOutputAccess_TryBeginFinalPersistence().result == SAFETY_OUTPUT_ACCESS_INVALID);

    SafetyOutputAccess_TestReset();
    (void)SafetyOutputAccess_CloseOrdinaryActivity();
    SafetyOutputAccess_TestCorruptState();
    TEST_CHECK(SafetyOutputAccess_TryBeginFinalPersistence().result == SAFETY_OUTPUT_ACCESS_STATE_ERROR);
    TEST_CHECK(SafetyOutputAccess_CheckFinalPersistence(save) == SAFETY_OUTPUT_ACCESS_STATE_ERROR);
    return 0U;
}

/* 主机测试入口，返回失败行号；不访问硬件或任何产品全局参数。 */
int main(void)
{
    uint32_t result = TestSafetyOutputAccess_Drain();

    if (result == 0U) { result = TestSafetyOutputAccess_StaleLease(); }
    if (result == 0U) { result = TestSafetyOutputAccess_FailClosed(); }
    if (result == 0U) { result = TestSafetyOutputAccess_AoRefresh(); }
    if (result == 0U) { result = TestSafetyOutputAccess_Check(); }
    if (result == 0U) { result = TestSafetyOutputAccess_ParameterSuboperation(); }
    if (result == 0U) { result = TestSafetyOutputAccess_Admission(); }
    if (result == 0U) { result = TestSafetyOutputAccess_Activity(); }
    if (result == 0U) { result = TestSafetyOutputAccess_FinalPersistence(); }
    return (int)result;
}
