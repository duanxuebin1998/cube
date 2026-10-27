/*
 * 模块职责：定义界位安全测量动态保护距离、双边剩余行程和同快照投影接口。
 * 算术边界：保护距离使用受检无符号 64 位运算，位置差先扩宽到有符号 64 位再转换。
 * 集成边界：本接口不映射物理方向、不签发 receipt，也不允许运动或打开结果门。
 */
#ifndef SAFETY_MOTION_PROTECTION_INTERNAL_H_
#define SAFETY_MOTION_PROTECTION_INTERNAL_H_

#include <stdint.h>

#include "../Input/safety_input_snapshot_internal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 动态保护距离计算结果；成功只表示算术可表示，不表示参数已获准入。 */
typedef enum {
    SAFETY_MOTION_PROTECTION_RESULT_OK = 0,
    SAFETY_MOTION_PROTECTION_RESULT_INVALID_ARGUMENT,
    SAFETY_MOTION_PROTECTION_RESULT_ARITHMETIC_OVERFLOW,
    SAFETY_MOTION_PROTECTION_RESULT_INVALID_POSITION_RANGE,
    SAFETY_MOTION_PROTECTION_RESULT_POSITION_OUT_OF_RANGE
} SafetyMotionProtectionResult;

/* 同快照余量投影结果；成功只表示三个 raw 位置值来自同一有效快照。 */
typedef enum {
    SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_OK = 0,
    SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_INVALID_ARGUMENT,
    SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_SOURCE_INVALID
} SafetyMotionClearanceProjectionResult;

/* 单次运动决策需要的保守时延、速度和静态距离项。 */
typedef struct {
    uint64_t current_input_age_ms;
    uint64_t max_report_or_detection_ms;
    uint64_t scheduler_jitter_ms;
    uint64_t motion_command_latency_ms;
    uint64_t max_motion_speed_raw_count_per_ms_x1000;
    uint64_t worst_case_stop_distance_raw_count;
    uint64_t mechanical_guard_margin_raw_count;
} SafetyMotionProtectionTerms;

/* 受检计算得到的反应窗口、窗口内行程和最终保护距离。 */
typedef struct {
    uint64_t reaction_horizon_ms;
    uint64_t reaction_travel_distance_raw_count;
    uint64_t required_protection_distance_raw_count;
} SafetyMotionProtectionDistance;

/* 到最小、最大坐标边界的剩余距离及其相对保护距离的严格比较结果。 */
typedef struct {
    uint64_t remaining_to_min_raw_count;
    uint64_t remaining_to_max_raw_count;
    uint8_t remaining_to_min_exceeds_protection;
    uint8_t remaining_to_max_exceeds_protection;
} SafetyMotionProtectionClearance;

/*
 * 函数用途：按千分倍率速度、完整反应窗口、停止距离和机械裕量计算保护距离。
 * 调用场景：候选主机验证，以及未来方向相关位置门禁完成参数来源复核之后调用。
 * 关键约束：零值仅作为数学输入允许；参数准入由上层负责。输出与输入任意字节重叠时在首次内容访问前返回 INVALID_ARGUMENT 并保持共享对象；对象独立时的失败输出清零。调用方必须检查 RESULT_OK，失败清零值不能作为保护距离使用。
 */
SafetyMotionProtectionResult SafetyMotionProtection_CalculateRequiredDistance(
    const SafetyMotionProtectionTerms *terms,
    SafetyMotionProtectionDistance *out_distance);

/*
 * 函数用途：计算当前位置到两个坐标边界的剩余行程，并分别执行 remaining > protection 的严格比较。
 * 调用场景：未来唯一位置/运动门禁完成坐标、来源和保护距离复核之后调用，再由已冻结合同把物理方向映射到其中一侧。
 * 关键约束：本函数不接收 UP/DOWN，不验证单位、位置新鲜度、receipt 或参数准入；RESULT_OK 和 exceeds_protection 只描述纯值关系，不构成运动许可。失败时输出全零。
 */
SafetyMotionProtectionResult SafetyMotionProtection_EvaluateBoundaryClearance(
    int32_t current_position_raw_count,
    int32_t position_min_raw_count,
    int32_t position_max_raw_count,
    uint64_t required_protection_distance_raw_count,
    SafetyMotionProtectionClearance *out_clearance);

/*
 * 函数用途：从一份已校验复合输入计算当前位置到两个 raw 边界的余量。
 * 调用场景：安全测量私有位置门禁，以及候选主机验证对同一实现的受控复用。
 * 关键约束：输入输出重叠时先拒绝并保持对象；对象独立后复制并校验完整来源，
 *           再且仅再读取同一局部副本中的当前位置和两侧边界。
 *           保护距离来源、当前会话及时效、物理方向和运动许可仍由上层复核。
 */
SafetyMotionClearanceProjectionResult SafetyMotionClearanceProjection_Evaluate(
    const SafetyInputSnapshot *source_input,
    uint64_t required_protection_distance_raw_count,
    SafetyMotionProtectionClearance *out_clearance);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_MOTION_PROTECTION_INTERNAL_H_ */
