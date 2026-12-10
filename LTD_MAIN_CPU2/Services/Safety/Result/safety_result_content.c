/*
 * 模块职责：构造并复核界位安全测量结果内容的产品私有纯值对象。
 * 数据边界：完整复制已校验 SafetyInputSnapshot，并绑定生成时的关闭门代次。
 * 权限边界：本模块不建立 stable/valid/valid-until，不读写运行核、seqlock 或 result gate。
 */
#include "../Internal/Result/safety_result_content_internal.h"
#include "../Internal/Core/safety_value_helpers_internal.h"

#include "../../Sensor/Protocols/SensorSafe/Core/sensor_safe_crc32c.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "conditional_logic.h"

/* SRCC 域、四项外层字段和四项内层封印字段组成固定 36 字节 CRC 输入。 */
#define SAFETY_RESULT_CONTENT_CRC_BYTE_COUNT 36UL

_Static_assert(sizeof(SafetyResultContent) ==
                   SAFETY_RESULT_CONTENT_STRUCT_SIZE,
               "result content schema layout changed");
_Static_assert(offsetof(SafetyResultContent, schema_version) == 0UL,
               "result content schema_version offset changed");
_Static_assert(offsetof(SafetyResultContent, struct_size) == 4UL,
               "result content struct_size offset changed");
_Static_assert(offsetof(SafetyResultContent, content_crc32c) == 8UL,
               "result content CRC offset changed");
_Static_assert(offsetof(SafetyResultContent,
                        content_crc32c_inverse) == 12UL,
               "result content inverse offset changed");
_Static_assert(offsetof(SafetyResultContent, closed_gate_epoch) == 16UL,
               "result content closed gate epoch offset changed");
_Static_assert(offsetof(SafetyResultContent, reserved_zero) == 20UL,
               "result content reserved field offset changed");
_Static_assert(offsetof(SafetyResultContent, source_input) == 24UL,
               "result content source input offset changed");

/*
 * 函数用途：按固定 SRCC 域和嵌套封印计算结果内容 CRC32C。
 * 调用场景：结果内容构造和后续完整性复核共用该计算时调用。
 * 关键约束：不包含外层 CRC 字段自身，不把内容完整性提升为有效授权。
 */
static uint32_t SafetyResultContent_CalculateCrc(
    const SafetyResultContent *content)
{
    uint8_t bytes[SAFETY_RESULT_CONTENT_CRC_BYTE_COUNT];
    size_t offset = 0U;

    bytes[offset] = (uint8_t)'S';
    offset++;
    bytes[offset] = (uint8_t)'R';
    offset++;
    bytes[offset] = (uint8_t)'C';
    offset++;
    bytes[offset] = (uint8_t)'C';
    offset++;
    SafetyValue_AppendU32Le(
        bytes, &offset, content->schema_version);
    SafetyValue_AppendU32Le(
        bytes, &offset, content->struct_size);
    SafetyValue_AppendU32Le(
        bytes, &offset, content->closed_gate_epoch);
    SafetyValue_AppendU32Le(
        bytes, &offset, content->reserved_zero);
    SafetyValue_AppendU32Le(
        bytes, &offset, content->source_input.schema_version);
    SafetyValue_AppendU32Le(
        bytes, &offset, content->source_input.struct_size);
    SafetyValue_AppendU32Le(
        bytes, &offset, content->source_input.content_crc32c);
    SafetyValue_AppendU32Le(
        bytes,
        &offset,
        content->source_input.content_crc32c_inverse);

    return SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
}

/*
 * 函数用途：从完整输入快照构造带关闭门代次的结果内容对象。
 * 调用场景：稳定结果协调器准备尚未对外可见的候选结果时调用。
 * 关键约束：校验局部字节副本后才一次写出；不建立 stable、valid 或 gate。
 */
SafetyResultContentResult SafetyResultContent_Build(
    const SafetyInputSnapshot *source_input,
    uint32_t closed_gate_epoch,
    SafetyResultContent *out_content)
{
    SafetyResultContent content;

    if (out_content == NULL) {
        return SAFETY_RESULT_CONTENT_RESULT_INVALID_ARGUMENT;
    }
    if (source_input == NULL) {
        (void)memset(out_content, 0, sizeof(*out_content));
        return SAFETY_RESULT_CONTENT_RESULT_INVALID_ARGUMENT;
    }

    (void)memset(&content, 0, sizeof(content));
    (void)memcpy(
        &content.source_input,
        source_input,
        sizeof(content.source_input));
    if ((!SafetyInputSnapshot_IsValid(&content.source_input)) ||
        (closed_gate_epoch == 0U) ||
        (closed_gate_epoch > SAFETY_RESULT_CLOSED_GATE_EPOCH_MAX_NORMAL)) {
        (void)memset(out_content, 0, sizeof(*out_content));
        return SAFETY_RESULT_CONTENT_RESULT_SOURCE_INVALID;
    }

    content.schema_version = SAFETY_RESULT_CONTENT_SCHEMA_VERSION;
    content.struct_size = SAFETY_RESULT_CONTENT_STRUCT_SIZE;
    content.closed_gate_epoch = closed_gate_epoch;
    content.reserved_zero = 0U;
    content.content_crc32c = SafetyResultContent_CalculateCrc(&content);
    content.content_crc32c_inverse = ~content.content_crc32c;
    (void)memcpy(out_content, &content, sizeof(*out_content));
    return SAFETY_RESULT_CONTENT_RESULT_OK;
}

/*
 * 函数用途：复核结果内容的外层封印、代次范围和完整内嵌输入。
 * 调用场景：结果链在绑定或发布候选内容前执行值级自校验时调用。
 * 关键约束：只证明对象自洽，不提升为稳定、有效或可发布授权。
 */
bool SafetyResultContent_IsValid(const SafetyResultContent *content)
{
    if (((((
            ((((
                ((
                    (content == NULL)) ? 1 : ((
                    (content->schema_version != SAFETY_RESULT_CONTENT_SCHEMA_VERSION)) ? 1 : 0))) != 0)) ? 1 : ((((
                ((
                    (content->struct_size != SAFETY_RESULT_CONTENT_STRUCT_SIZE)) ? 1 : ((
                    (content->closed_gate_epoch == 0U)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : ((((
            ((((
                ((
                    (content->closed_gate_epoch >
                     SAFETY_RESULT_CLOSED_GATE_EPOCH_MAX_NORMAL)) ? 1 : ((
                    (content->reserved_zero != 0U)) ? 1 : 0))) != 0)) ? 1 : ((((
                ((
                    (content->content_crc32c_inverse != (~content->content_crc32c))) ? 1 : ((
                    (!SafetyInputSnapshot_IsValid(&content->source_input))) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : 0))) {
        return false;
    }

    return content->content_crc32c ==
           SafetyResultContent_CalculateCrc(content);
}
