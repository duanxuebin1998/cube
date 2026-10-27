/*
 * 模块职责：实现界位安全测量绝对截止时间的候选纯算术核。
 * 算术边界：截止时间使用先检查后相加，时间窗口固定采用严格小于的半开规则。
 * 集成边界：本模块不访问时钟、运行状态、端口、协议、参数仓或结果门。
 */
#include "../Internal/Core/safety_deadline_internal.h"

#include <stddef.h>
#include <stdint.h>

/*
 * 函数用途：以受检加法计算非零时长对应的绝对截止时间。
 * 调用场景：运行核冻结动作、样本和结果搜索期限时调用。
 * 关键约束：保留终点和算术溢出均失败关闭，失败输出保持为零。
 */
SafetyDeadlineResult SafetyDeadline_Calculate(
    uint64_t start_time_ms,
    uint64_t duration_ms,
    uint64_t *out_deadline_ms)
{
    if (out_deadline_ms == NULL) {
        return SAFETY_DEADLINE_RESULT_INVALID_ARGUMENT;
    }
    *out_deadline_ms = UINT64_C(0);

    if (duration_ms == UINT64_C(0)) {
        return SAFETY_DEADLINE_RESULT_INVALID_ARGUMENT;
    }
    if (start_time_ms >= (UINT64_MAX - duration_ms)) {
        return SAFETY_DEADLINE_RESULT_ARITHMETIC_OVERFLOW;
    }

    *out_deadline_ms = start_time_ms + duration_ms;
    return SAFETY_DEADLINE_RESULT_OK;
}

/*
 * 函数用途：判断事件时刻和当前时刻是否都位于同一截止时间之前。
 * 调用场景：运行核同时核对回执捕获时间和处理时间是否仍在窗口内。
 * 关键约束：采用严格半开区间，UINT64_MAX 不作为合法绝对截止时间。
 */
uint8_t SafetyDeadline_BothTimesAreBefore(
    uint64_t event_capture_time_ms,
    uint64_t current_time_ms,
    uint64_t deadline_ms)
{
    return ((deadline_ms != UINT64_MAX) &&
            (event_capture_time_ms < deadline_ms) &&
            (current_time_ms < deadline_ms))
               ? 1U
               : 0U;
}
