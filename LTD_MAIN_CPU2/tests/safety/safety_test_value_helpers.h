/* 测试观察只读对象字节；独立参考算法、期望值和负例仍由各测试持有。 */
#ifndef SAFETY_TEST_VALUE_HELPERS_H_
#define SAFETY_TEST_VALUE_HELPERS_H_

#include <stdbool.h>
#include <stddef.h>

/* 用字符类型观察完整对象表示，不依赖被测实现的清零函数。 */
static inline bool SafetyTest_AreBytesZero(const unsigned char *bytes, size_t object_size)
{
    size_t index;

    for (index = 0U; index < object_size; index++) {
        if (bytes[index] != 0U) {
            return false;
        }
    }
    return true;
}

#endif /* SAFETY_TEST_VALUE_HELPERS_H_ */
