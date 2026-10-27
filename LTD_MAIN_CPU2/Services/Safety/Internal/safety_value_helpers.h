/* 安全模块共用的纯值操作；调用方仍负责对象独立性政策和固定序列化顺序。 */
#ifndef SAFETY_VALUE_HELPERS_H_
#define SAFETY_VALUE_HELPERS_H_

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

/* 仅比较有效对象表示内的字符地址，不排序或相减无关对象指针。 */
static inline bool SafetyValue_ObjectsOverlap(const unsigned char *first_object,
    size_t first_size, const unsigned char *second_object, size_t second_size)
{
    size_t index;
    bool overlaps = false;
    for (index = 0U; index < first_size; index++) {
        if (&first_object[index] == second_object) { overlaps = true; }
    }
    for (index = 0U; index < second_size; index++) {
        if (&second_object[index] == first_object) { overlaps = true; }
    }
    return overlaps;
}

/* 空指针留给公开入口分类；本函数只判断非空对象是否重叠。 */
static inline bool SafetyValue_NonNullObjectsOverlap(
    const unsigned char *first_object, size_t first_size,
    const unsigned char *second_object, size_t second_size)
{
    return (first_object != NULL) && (second_object != NULL) &&
           SafetyValue_ObjectsOverlap(first_object, first_size, second_object, second_size);
}

/* 描述符只用于首次内容访问前的区间预检，不保存被检查对象。 */
typedef struct {
    const unsigned char *bytes;
    size_t size;
} SafetyValueObjectDescriptor;

/* 对所有无序对象对共用区间判断；对象集和空参数政策仍由入口确定。 */
static inline bool SafetyValue_ObjectSetOverlaps(
    const SafetyValueObjectDescriptor *objects, size_t object_count)
{
    size_t left_index;
    size_t right_index;

    for (left_index = 0U; left_index < object_count; left_index++) {
        for (right_index = left_index + 1U; right_index < object_count; right_index++) {
            if (SafetyValue_NonNullObjectsOverlap(
                    objects[left_index].bytes, objects[left_index].size,
                    objects[right_index].bytes, objects[right_index].size)) {
                return true;
            }
        }
    }
    return false;
}

/* 固定小端写值；调用方保证剩余容量，不编码结构填充或改变字段宽度。 */
static inline void SafetyValue_WriteU16Le(uint8_t *destination, uint16_t value)
{
    destination[0] = (uint8_t)value;
    destination[1] = (uint8_t)(value >> 8U);
}

static inline void SafetyValue_WriteU32Le(uint8_t *destination, uint32_t value)
{
    destination[0] = (uint8_t)value;
    destination[1] = (uint8_t)(value >> 8U);
    destination[2] = (uint8_t)(value >> 16U);
    destination[3] = (uint8_t)(value >> 24U);
}

static inline void SafetyValue_WriteU64Le(uint8_t *destination, uint64_t value)
{
    SafetyValue_WriteU32Le(destination, (uint32_t)value);
    SafetyValue_WriteU32Le(destination + 4U, (uint32_t)(value >> 32U));
}

/* 追加只推进固定字段宽度；布局、CRC覆盖范围和容量仍由各模块确定。 */
static inline void SafetyValue_AppendU16Le(uint8_t *destination, size_t *offset, uint16_t value)
{
    SafetyValue_WriteU16Le(&destination[*offset], value);
    *offset += 2U;
}

static inline void SafetyValue_AppendU32Le(uint8_t *destination, size_t *offset, uint32_t value)
{
    SafetyValue_WriteU32Le(&destination[*offset], value);
    *offset += 4U;
}

static inline void SafetyValue_AppendU64Le(uint8_t *destination, size_t *offset, uint64_t value)
{
    SafetyValue_WriteU64Le(&destination[*offset], value);
    *offset += 8U;
}

#endif /* SAFETY_VALUE_HELPERS_H_ */
