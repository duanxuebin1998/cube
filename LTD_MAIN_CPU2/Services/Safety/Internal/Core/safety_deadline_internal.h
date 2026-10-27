/*
 * 模块职责：定义界位安全测量绝对截止时间的候选纯算术接口。
 * 算术边界：只接受非零时长和非保留终点，并按半开区间比较两个已归一化时刻。
 * 集成边界：本接口不验证时域、epoch、事件先后或来源，也不签发 receipt、permit 或动作授权。
 */
#ifndef SAFETY_DEADLINE_INTERNAL_H_
#define SAFETY_DEADLINE_INTERNAL_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 截止时间计算结果；成功表示非零时长可形成非保留终点，不表示时限已获准入。 */
typedef enum {
    SAFETY_DEADLINE_RESULT_OK = 0,
    SAFETY_DEADLINE_RESULT_INVALID_ARGUMENT,
    SAFETY_DEADLINE_RESULT_ARITHMETIC_OVERFLOW
} SafetyDeadlineResult;

/*
 * 函数用途：以受检无符号加法计算一次绝对截止时间。
 * 调用场景：由已验证时基和已冻结时长建立动作、样本或搜索截止时间时调用。
 * 关键约束：时长必须非零，结果必须严格小于 UINT64_MAX；调用方必须检查 RESULT_OK，失败时的零输出不能作为截止时间使用。
 */
SafetyDeadlineResult SafetyDeadline_Calculate(
    uint64_t start_time_ms,
    uint64_t duration_ms,
    uint64_t *out_deadline_ms);

/*
 * 函数用途：判断事件捕获时刻和当前提交时刻是否都严格早于同一截止时间。
 * 调用场景：上层完成同域、同代际、同操作和时钟连续性校验之后执行半开边界检查。
 * 关键约束：deadline 为 UINT64_MAX 或任一时刻等于/晚于 deadline 时返回 0；本函数不判断两个输入时刻的先后关系，也不授予任何业务副作用权限。
 */
uint8_t SafetyDeadline_BothTimesAreBefore(
    uint64_t event_capture_time_ms,
    uint64_t current_time_ms,
    uint64_t deadline_ms);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_DEADLINE_INTERNAL_H_ */
