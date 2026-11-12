/*
 * 测试职责：验证绝对截止时间候选纯算术核的受检加法、失败清零和半开边界。
 * 执行边界：本文件是主机测试，不提供时域、epoch、receipt、参数准入或产品入口证据。
 */
#include "safety_deadline_internal.h"

#include <stddef.h>
#include <stdint.h>

/* 验证空输出、零时长、普通加法和保留终点拒绝。 */
static uint32_t TestSafetyDeadline_CalculateBoundaries(void)
{
    uint64_t deadline_ms = UINT64_MAX;

    if (SafetyDeadline_Calculate(
            UINT64_C(0),
            UINT64_C(0),
            (uint64_t *)0) != SAFETY_DEADLINE_RESULT_INVALID_ARGUMENT) {
        return 1U;
    }
    if ((SafetyDeadline_Calculate(
             UINT64_C(0),
             UINT64_C(0),
             &deadline_ms) != SAFETY_DEADLINE_RESULT_INVALID_ARGUMENT) ||
        (deadline_ms != UINT64_C(0))) {
        return 1U;
    }
    if ((SafetyDeadline_Calculate(
             UINT64_C(100),
             UINT64_C(25),
             &deadline_ms) != SAFETY_DEADLINE_RESULT_OK) ||
        (deadline_ms != UINT64_C(125))) {
        return 1U;
    }
    if ((SafetyDeadline_Calculate(
             UINT64_MAX - UINT64_C(10),
             UINT64_C(9),
             &deadline_ms) != SAFETY_DEADLINE_RESULT_OK) ||
        (deadline_ms != (UINT64_MAX - UINT64_C(1)))) {
        return 1U;
    }
    if ((SafetyDeadline_Calculate(
             UINT64_MAX - UINT64_C(10),
             UINT64_C(10),
             &deadline_ms) !=
         SAFETY_DEADLINE_RESULT_ARITHMETIC_OVERFLOW) ||
        (deadline_ms != UINT64_C(0))) {
        return 1U;
    }

    return 0U;
}

/* 对单个真实加法溢出向量执行计算并验证失败输出清零。 */
static uint32_t TestSafetyDeadline_ExpectOverflow(
    uint64_t start_time_ms,
    uint64_t duration_ms)
{
    uint64_t deadline_ms = UINT64_MAX;

    return ((SafetyDeadline_Calculate(
                 start_time_ms,
                 duration_ms,
                 &deadline_ms) ==
             SAFETY_DEADLINE_RESULT_ARITHMETIC_OVERFLOW) &&
            (deadline_ms == UINT64_C(0)))
               ? 0U
               : 1U;
}

/* 验证跨越 UINT64_MAX 的两类加法均失败关闭。 */
static uint32_t TestSafetyDeadline_Overflow(void)
{
    uint32_t failures = 0U;

    failures += TestSafetyDeadline_ExpectOverflow(
        UINT64_MAX,
        UINT64_C(1));
    failures += TestSafetyDeadline_ExpectOverflow(
        UINT64_MAX - UINT64_C(3),
        UINT64_C(4));

    return failures;
}

/* 验证事件时刻和当前时刻在小于、等于及晚于截止时间时的完整组合。 */
static uint32_t TestSafetyDeadline_HalfOpenMatrix(void)
{
    typedef struct {
        uint64_t event_capture_time_ms;
        uint64_t current_time_ms;
        uint64_t deadline_ms;
        uint8_t expected_before;
    } TestVector;
    static const TestVector vectors[] = {
        {UINT64_C(99), UINT64_C(99), UINT64_C(100), 1U},
        {UINT64_C(100), UINT64_C(99), UINT64_C(100), 0U},
        {UINT64_C(101), UINT64_C(99), UINT64_C(100), 0U},
        {UINT64_C(99), UINT64_C(100), UINT64_C(100), 0U},
        {UINT64_C(99), UINT64_C(101), UINT64_C(100), 0U},
        {UINT64_C(90), UINT64_C(80), UINT64_C(100), 1U},
        {UINT64_C(0), UINT64_C(0), UINT64_C(0), 0U},
        {UINT64_MAX - UINT64_C(1),
         UINT64_MAX - UINT64_C(1),
         UINT64_MAX,
         0U},
        {UINT64_MAX, UINT64_MAX - UINT64_C(1), UINT64_MAX, 0U},
        {UINT64_MAX - UINT64_C(1), UINT64_MAX, UINT64_MAX, 0U},
    };
    size_t index;

    for (index = 0U;
         index < (sizeof(vectors) / sizeof(vectors[0]));
         index++) {
        if (SafetyDeadline_BothTimesAreBefore(
                vectors[index].event_capture_time_ms,
                vectors[index].current_time_ms,
                vectors[index].deadline_ms) !=
            vectors[index].expected_before) {
            return 1U;
        }
    }

    return 0U;
}

/* 顺序执行绝对截止时间候选纯算术核的全部主机用例。 */
int main(void)
{
    uint32_t failures = 0U;

    failures += TestSafetyDeadline_CalculateBoundaries();
    failures += TestSafetyDeadline_Overflow();
    failures += TestSafetyDeadline_HalfOpenMatrix();

    return (failures == 0U) ? 0 : 1;
}
