/*
 * 模块职责：实现安全界位 AO 目标计算及可供普通驱动复用的整数 DAC 换算。
 * 分层边界：不调用普通 AO、存储、通信、日志、硬件或产品调度代码。
 * 验证边界：仅 DAC 换算被普通驱动复用；安全目标尚未接产品调度，不证明物理输出到位。
 */
#include <stdint.h>
#include "../Public/safety_ao_output.h"
#include "../Internal/Core/safety_value_helpers_internal.h"
#include "../Public/safety_dac_conversion.h"

#include <limits.h>
#include <stddef.h>

_Static_assert(CHAR_BIT == 8, "safety AO requires eight-bit bytes");
_Static_assert(sizeof(uint32_t) == 4UL, "safety AO current size changed");
_Static_assert(sizeof(SafetyAoOutputConfig) == 8UL,
               "safety AO config size changed");
_Static_assert(SAFETY_DAC_CURRENT_MAX_MA_X1000 > SAFETY_DAC_CURRENT_MIN_MA_X1000,
               "shared DAC current span must be positive");
_Static_assert(SAFETY_DAC_FULL_SCALE == (uint32_t)UINT16_MAX,
               "shared DAC code must fit uint16_t");
_Static_assert((SAFETY_DAC_CURRENT_MAX_MA_X1000 - SAFETY_DAC_CURRENT_MIN_MA_X1000) <=
               ((UINT32_MAX - ((SAFETY_DAC_CURRENT_MAX_MA_X1000 -
                               SAFETY_DAC_CURRENT_MIN_MA_X1000) / UINT32_C(2))) /
                SAFETY_DAC_FULL_SCALE),
               "shared DAC rounded numerator must fit uint32_t");

/*
 * 函数用途：复用原 AD5421 整数换算，保持端点限幅和半码向上舍入规则。
 * 调用场景：普通驱动写 DAC 前，或安全部分已校验目标后的纯数值转换。
 * 关键约束：先限幅，分子上界 1363138400 已编译断言；无状态、硬件、阻塞和打印。
 */
uint16_t SafetyDacConversion_CurrentToCode(uint32_t current_mA_x1000)
{
    const uint32_t span_mA_x1000 =
        SAFETY_DAC_CURRENT_MAX_MA_X1000 - SAFETY_DAC_CURRENT_MIN_MA_X1000;
    uint32_t bounded_current = current_mA_x1000;
    uint32_t offset_mA_x1000;

    /* 限幅只是兼容旧驱动的数值规则，不把越界输入认定为有效安全目标。 */
    if (bounded_current < SAFETY_DAC_CURRENT_MIN_MA_X1000) {
        bounded_current = SAFETY_DAC_CURRENT_MIN_MA_X1000;
    }
    if (bounded_current > SAFETY_DAC_CURRENT_MAX_MA_X1000) {
        bounded_current = SAFETY_DAC_CURRENT_MAX_MA_X1000;
    }
    offset_mA_x1000 = bounded_current - SAFETY_DAC_CURRENT_MIN_MA_X1000;
    return (uint16_t)(((offset_mA_x1000 * SAFETY_DAC_FULL_SCALE) +
                       (span_mA_x1000 / UINT32_C(2))) /
                      span_mA_x1000);
}

/*
 * 函数用途：在固定 8/4 字节边界内检查配置和输出对象是否重叠。
 * 调用场景：MapProcess 的任何内容读写之前；两个指针均已确认非空。
 * 关键约束：只比较对象内字节地址相等，不比较无关指针大小或转换整数地址。
 */
static uint32_t SafetyAoOutput_ConfigOutputOverlap(
    const SafetyAoOutputConfig *config,
    const uint32_t *out_current_mA_x1000)
{
    return (SafetyValue_ObjectsOverlap((const uint8_t *)config, sizeof(*config),
        (const uint8_t *)out_current_mA_x1000, sizeof(*out_current_mA_x1000))) ? 1U : 0U;
}

/*
 * 函数用途：以冻结量程直接换算 4～20 mA 的微安整数目标，不授予输出许可。
 * 调用场景：仅在上层已验证结果有效性后使用；本函数无阻塞和副作用端口。
 * 关键约束：量程内最大差值乘 16000 仍在 int64_t 内，只做一次最近舍入。
 */
SafetyAoOutputResult SafetyAoOutput_MapProcess(
    const SafetyAoOutputConfig *config,
    int32_t value_01mm,
    uint32_t *out_current_mA_x1000)
{
    SafetyAoOutputResult result =
        SAFETY_AO_OUTPUT_RESULT_INVALID_ARGUMENT;

    if ((config == NULL) || (out_current_mA_x1000 == NULL)) {
        if (out_current_mA_x1000 != NULL) {
            *out_current_mA_x1000 = 0U;
        }
    } else if (SafetyAoOutput_ConfigOutputOverlap(
                   config, out_current_mA_x1000) != 0U) {
        /* 重叠输出可能就是配置本身，拒绝时不能清零或读取配置字段。 */
        result = SAFETY_AO_OUTPUT_RESULT_INVALID_ARGUMENT;
    } else {
        int64_t range_span =
            (int64_t)config->range_100_01mm - (int64_t)config->range_0_01mm;
        int64_t offset = (int64_t)value_01mm - (int64_t)config->range_0_01mm;

        *out_current_mA_x1000 = 0U;
        result = SAFETY_AO_OUTPUT_RESULT_CONFIG_INVALID;
        if (range_span != INT64_C(0)) {
            uint32_t current;

            /* 反向量程转换为正跨度，两个 int32_t 差值取反不越 int64_t 边界。 */
            if (range_span < INT64_C(0)) {
                range_span = -range_span;
                offset = -offset;
            }
            if (offset <= INT64_C(0)) {
                current = SAFETY_AO_OUTPUT_CURRENT_MIN_MA_X1000;
            } else if (offset >= range_span) {
                current = SAFETY_AO_OUTPUT_CURRENT_MAX_MA_X1000;
            } else {
                const int64_t scaled =
                    ((offset * INT64_C(16000)) + (range_span / INT64_C(2))) /
                    range_span;

                current = 4000U + (uint32_t)scaled;
            }
            *out_current_mA_x1000 = current;
            result = SAFETY_AO_OUTPUT_RESULT_OK;
        }
    }
    return result;
}

/*
 * 函数用途：选择状态目标；未就绪和故障均使用固定报警电流。
 * 调用场景：上层协调层已把首故障优先于正常和未就绪状态归一化之后。
 * 关键约束：只校验正常过程值；未就绪和故障不受普通参数或无效过程值阻止。
 */
SafetyAoOutputResult SafetyAoOutput_SelectTarget(
    SafetyAoOutputMode mode,
    uint32_t process_current_mA_x1000,
    uint32_t *out_current_mA_x1000)
{
    SafetyAoOutputResult result =
        SAFETY_AO_OUTPUT_RESULT_INVALID_ARGUMENT;

    if (out_current_mA_x1000 != NULL) {
        uint32_t selected_current = 0U;

        *out_current_mA_x1000 = 0U;
        result = SAFETY_AO_OUTPUT_RESULT_MODE_INVALID;
        switch (mode) {
            case SAFETY_AO_OUTPUT_MODE_FAULT:
            case SAFETY_AO_OUTPUT_MODE_UNREADY:
                selected_current =
                    SAFETY_AO_OUTPUT_FAULT_CURRENT_MA_X1000;
                result = SAFETY_AO_OUTPUT_RESULT_OK;
                break;
            case SAFETY_AO_OUTPUT_MODE_PROCESS:
                selected_current = process_current_mA_x1000;
                result = SAFETY_AO_OUTPUT_RESULT_CURRENT_INVALID;
                break;
            case SAFETY_AO_OUTPUT_MODE_UNKNOWN:
            default: /* No action. */
                break;
        }
        if ((result == SAFETY_AO_OUTPUT_RESULT_CURRENT_INVALID) &&
            (selected_current >=
             SAFETY_AO_OUTPUT_CURRENT_MIN_MA_X1000) &&
            (selected_current <=
             SAFETY_AO_OUTPUT_CURRENT_MAX_MA_X1000)) {
            result = SAFETY_AO_OUTPUT_RESULT_OK;
        }
        if (result == SAFETY_AO_OUTPUT_RESULT_OK) {
            *out_current_mA_x1000 = selected_current;
        }
    }
    return result;
}
