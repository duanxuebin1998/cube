/*
 * 模块职责：定义安全测量与普通测量可共同复用的位置坐标纯算法接口。
 * 算术边界：raw 计数先扩宽到有符号 64 位，再以受检无符号 64 位乘除完成换算。
 * 集成边界：本接口不读取参数、位置端口或硬件，不签发来源收据、运动许可或结果发布许可。
 */
#ifndef SAFETY_POSITION_COORDINATE_H_
#define SAFETY_POSITION_COORDINATE_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 纯坐标换算结果；成功只表示输入合同有效且算术可表示。 */
typedef enum {
    SAFETY_POSITION_COORDINATE_RESULT_OK = 0,
    SAFETY_POSITION_COORDINATE_RESULT_INVALID_ARGUMENT,
    SAFETY_POSITION_COORDINATE_RESULT_INVALID_CONVERSION,
    SAFETY_POSITION_COORDINATE_RESULT_ARITHMETIC_OVERFLOW
} SafetyPositionCoordinateResult;

/* raw 增量与工程坐标增量的固定方向关系。 */
typedef enum {
    SAFETY_POSITION_COORDINATE_POLARITY_OPPOSITE = -1,
    SAFETY_POSITION_COORDINATE_POLARITY_SAME = 1
} SafetyPositionCoordinatePolarity;

/* 首版只允许最近值舍入，精确半值远离零。 */
typedef enum {
    SAFETY_POSITION_COORDINATE_ROUND_NEAREST_TIES_AWAY = 0
} SafetyPositionCoordinateRounding;

/* 一次换算所需的最小不可变纯值合同。 */
typedef struct {
    int64_t engineering_origin;
    int32_t raw_baseline_count;
    int32_t polarity;
    uint32_t scale_numerator;
    uint32_t scale_denominator;
    uint32_t rounding_rule;
} SafetyPositionCoordinateConversion;

/*
 * 函数用途：按固定基线、原点、极性和有理数比例把 raw 计数换算为工程坐标。
 * 调用场景：安全位置合同校验及换算；普通流程需要完全相同语义时也可直接复用。
 * 关键约束：舍入固定为最近值且精确半值远离零；输入输出任意字节重叠时在首次
 *           内容访问和输出写入前拒绝并保持对象；对象独立后的失败清零非空输出。
 */
SafetyPositionCoordinateResult SafetyPositionCoordinate_Convert(
    const SafetyPositionCoordinateConversion *conversion,
    int32_t raw_count,
    int64_t *out_engineering_value);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_POSITION_COORDINATE_H_ */
