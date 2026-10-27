/*
 * 测试职责：验证安全 AO 一次线性换算、微安精度、别名与未就绪/故障固定目标。
 * 证据边界：不证明结果许可、AD5421 诊断、实际电流、整机精度或真实响应时间。
 */
#include "safety_ao_output.h"
#include "safety_dac_conversion.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define TEST_CHECK(condition_) \
    do { if (!(condition_)) { return (uint32_t)__LINE__; } } while (0)

/* 以独立手算锚点覆盖舍入、正反量程、限幅和 int32_t 极值。 */
static uint32_t TestSafetyAoOutput_MapVectors(void)
{
    static const struct {
        SafetyAoOutputConfig config;
        int32_t value;
        uint32_t expected;
    } cases[] = {
        {{0, 10000}, 0, 4000U}, {{0, 10000}, 5000, 12000U},
        {{0, 10000}, 10000, 20000U}, {{0, 10000}, 6, 4010U},
        {{0, 11}, 9, 17091U}, {{0, 10000}, -1, 4000U},
        {{0, 10000}, 10001, 20000U}, {{10000, 0}, 0, 20000U},
        {{10000, 0}, 10000, 4000U}, {{10000, 0}, 9994, 4010U},
        {{0, 32000}, 1, 4001U}, {{0, 32001}, 1, 4000U},
        {{INT32_MIN, INT32_MAX}, INT32_MIN, 4000U},
        {{INT32_MIN, INT32_MAX}, INT32_MAX, 20000U},
        {{INT32_MIN, INT32_MAX}, -1, 12000U},
        {{INT32_MIN, INT32_MAX}, 0, 12000U},
        {{INT32_MAX, INT32_MIN}, INT32_MIN, 20000U},
        {{INT32_MAX, INT32_MIN}, INT32_MAX, 4000U},
        {{0, 1}, INT32_MAX, 20000U}, {{0, 1}, INT32_MIN, 4000U},
        {{0, -1}, INT32_MAX, 4000U}, {{0, -1}, INT32_MIN, 20000U}
    };
    size_t index;

    for (index = 0U; index < sizeof(cases) / sizeof(cases[0]); ++index) {
        uint32_t current = UINT32_MAX;

        TEST_CHECK(SafetyAoOutput_MapProcess(
            &cases[index].config, cases[index].value, &current) ==
            SAFETY_AO_OUTPUT_RESULT_OK);
        TEST_CHECK(current == cases[index].expected);
    }
    return 0U;
}

/* 用交叉相乘检查误差上界而非复制舍入公式；同一量程所有刻度都需单调。 */
static uint32_t TestSafetyAoOutput_Precision(void)
{
    const SafetyAoOutputConfig config = {0, 10000};
    uint32_t previous = 4000U;
    int32_t position;

    for (position = 0; position <= 10000; ++position) {
        uint32_t current = 0U;
        int64_t error;

        TEST_CHECK(SafetyAoOutput_MapProcess(&config, position, &current) ==
            SAFETY_AO_OUTPUT_RESULT_OK);
        TEST_CHECK((current >= previous) && (current >= 4000U) && (current <= 20000U));
        error = ((int64_t)current - INT64_C(4000)) * INT64_C(10000) -
                (int64_t)position * INT64_C(16000);
        if (error < INT64_C(0)) { error = -error; }
        TEST_CHECK(error * INT64_C(2) <= INT64_C(10000));
        previous = current;
    }
    return 0U;
}

/* 零跨度和空指针拒绝且清空独立输出，零不是可下发的物理命令。 */
static uint32_t TestSafetyAoOutput_Invalid(void)
{
    static const SafetyAoOutputConfig configs[] = {
        {0, 0}, {100, 100}, {INT32_MIN, INT32_MIN}, {INT32_MAX, INT32_MAX}
    };
    size_t index;
    uint32_t current = UINT32_MAX;

    for (index = 0U; index < sizeof(configs) / sizeof(configs[0]); ++index) {
        TEST_CHECK(SafetyAoOutput_MapProcess(&configs[index], 5000, &current) ==
            SAFETY_AO_OUTPUT_RESULT_CONFIG_INVALID);
        TEST_CHECK(current == 0U);
    }
    TEST_CHECK(SafetyAoOutput_MapProcess(NULL, 0, &current) ==
        SAFETY_AO_OUTPUT_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(current == 0U);
    TEST_CHECK(SafetyAoOutput_MapProcess(&configs[0], 0, NULL) ==
        SAFETY_AO_OUTPUT_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(SafetyAoOutput_SelectTarget(
        SAFETY_AO_OUTPUT_MODE_FAULT, 0U, NULL) ==
        SAFETY_AO_OUTPUT_RESULT_INVALID_ARGUMENT);
    return 0U;
}

/* host-only 联合体用于完整/字段别名，不进入产品闭包；Rule 19.2 偏离候选。 */
static uint32_t TestSafetyAoOutput_AliasFirst(void)
{
    union {
        struct { SafetyAoOutputConfig config; uint32_t tail; } payload;
        uint32_t words[3];
    } arena;
    unsigned char before[sizeof(arena)];
    size_t index;

    (void)memset(&arena, 0, sizeof(arena));
    arena.payload.config.range_100_01mm = 10000;
    (void)memcpy(before, &arena, sizeof(arena));
    for (index = 0U; index < 2U; ++index) {
        TEST_CHECK(SafetyAoOutput_MapProcess(
            &arena.payload.config, 5000, &arena.words[index]) ==
            SAFETY_AO_OUTPUT_RESULT_INVALID_ARGUMENT);
        TEST_CHECK(memcmp(before, &arena, sizeof(arena)) == 0);
    }
    TEST_CHECK(SafetyAoOutput_MapProcess(
        &arena.payload.config, 5000, &arena.payload.tail) ==
        SAFETY_AO_OUTPUT_RESULT_OK);
    TEST_CHECK(arena.payload.tail == 12000U);
    TEST_CHECK(memcmp(before, &arena.payload.config, sizeof(arena.payload.config)) == 0);
    arena.payload.config.range_100_01mm = 0;
    (void)memcpy(before, &arena, sizeof(arena));
    TEST_CHECK(SafetyAoOutput_MapProcess(
        &arena.payload.config, 0, &arena.words[0]) ==
        SAFETY_AO_OUTPUT_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(before, &arena, sizeof(arena)) == 0);
    return 0U;
}

/* 未就绪和故障固定报警，正常值限于 4～20 mA；恢复正常不由本接口锁存。 */
static uint32_t TestSafetyAoOutput_SelectStates(void)
{
    static const uint32_t values[] = {0U, 3999U, 4000U, 12000U, 20000U, 20001U, 22000U, UINT32_MAX};
    static const SafetyAoOutputMode forced[] = {
        SAFETY_AO_OUTPUT_MODE_UNREADY,
        SAFETY_AO_OUTPUT_MODE_FAULT
    };
    size_t index;
    size_t mode;
    uint32_t current = 0U;

    for (index = 0U; index < sizeof(values) / sizeof(values[0]); ++index) {
        for (mode = 0U; mode < sizeof(forced) / sizeof(forced[0]); ++mode) {
            TEST_CHECK(SafetyAoOutput_SelectTarget(forced[mode], values[index], &current) ==
                SAFETY_AO_OUTPUT_RESULT_OK);
            TEST_CHECK(current == 22000U);
        }
        if ((values[index] >= 4000U) && (values[index] <= 20000U)) {
            TEST_CHECK(SafetyAoOutput_SelectTarget(
                SAFETY_AO_OUTPUT_MODE_PROCESS, values[index], &current) ==
                SAFETY_AO_OUTPUT_RESULT_OK);
            TEST_CHECK(current == values[index]);
        } else {
            TEST_CHECK(SafetyAoOutput_SelectTarget(
                SAFETY_AO_OUTPUT_MODE_PROCESS, values[index], &current) ==
                SAFETY_AO_OUTPUT_RESULT_CURRENT_INVALID);
            TEST_CHECK(current == 0U);
        }
    }
    TEST_CHECK(SafetyAoOutput_SelectTarget(
        SAFETY_AO_OUTPUT_MODE_UNKNOWN, 12000U, &current) ==
        SAFETY_AO_OUTPUT_RESULT_MODE_INVALID);
    TEST_CHECK(current == 0U);
    TEST_CHECK(SafetyAoOutput_SelectTarget(
        (SafetyAoOutputMode)4, 12000U, &current) ==
        SAFETY_AO_OUTPUT_RESULT_MODE_INVALID);
    TEST_CHECK(current == 0U);
    TEST_CHECK(SafetyAoOutput_SelectTarget(
        SAFETY_AO_OUTPUT_MODE_UNREADY, 12000U, &current) ==
        SAFETY_AO_OUTPUT_RESULT_OK);
    TEST_CHECK(SafetyAoOutput_SelectTarget(
        SAFETY_AO_OUTPUT_MODE_PROCESS, 12000U, &current) ==
        SAFETY_AO_OUTPUT_RESULT_OK);
    TEST_CHECK(current == 12000U);
    return 0U;
}

/* 验证共享 DAC 换算的端点、半码舍入、全部有效整数电流及越界饱和。 */
static uint32_t TestSafetyAoOutput_DacConversion(void)
{
    static const struct { uint32_t current; uint16_t expected; } cases[] = {
        {0U, 0U}, {3199U, 0U}, {3200U, 0U}, {3201U, 3U},
        {4000U, 2521U}, {12000U, 27726U}, {13600U, 32768U},
        {20000U, 52932U}, {22000U, 59234U}, {24000U, 65535U},
        {24001U, 65535U}, {UINT32_MAX, 65535U}
    };
    size_t index;
    uint32_t current;
    uint16_t previous = 0U;

    for (index = 0U; index < sizeof(cases) / sizeof(cases[0]); ++index) {
        TEST_CHECK(SafetyDacConversion_CurrentToCode(cases[index].current) ==
                   cases[index].expected);
    }
    for (current = 0U; current <= 24000U; ++current) {
        const uint16_t code = SafetyDacConversion_CurrentToCode(current);

        TEST_CHECK(code >= previous);
        if (current < 3200U) {
            TEST_CHECK(code == 0U);
        } else {
            /* 交叉相乘检查半码误差界，避免复制被测函数的除法公式。 */
            const int64_t error = (int64_t)code * INT64_C(20800) -
                ((int64_t)current - INT64_C(3200)) * INT64_C(65535);

            TEST_CHECK((error > -INT64_C(10400)) && (error <= INT64_C(10400)));
        }
        previous = code;
    }
    return 0U;
}

/* 主机入口返回失败行号；不依赖外设、动态分配或实际状态机。 */
int main(void)
{
    uint32_t result = TestSafetyAoOutput_MapVectors();

    if (result == 0U) { result = TestSafetyAoOutput_Precision(); }
    if (result == 0U) { result = TestSafetyAoOutput_Invalid(); }
    if (result == 0U) { result = TestSafetyAoOutput_AliasFirst(); }
    if (result == 0U) { result = TestSafetyAoOutput_SelectStates(); }
    if (result == 0U) { result = TestSafetyAoOutput_DacConversion(); }
    return (int)result;
}
