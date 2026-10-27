/*
 * 模块职责：定义 host-only 运动事实观察到安全运动输入值的候选投影接口。
 * 数据边界：只消费调用方提供的冻结观察，不访问运动控制、硬件、全局状态或产品入口。
 * 权限边界：成功只证明候选值关系自洽，不授予动作接受、动作应用或运行权限。
 */
#ifndef SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_H_
#define SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_H_

#include <stdint.h>

#include "safety_input_snapshot_internal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* fake motion receipt 的显式有效性结论；未知和拒绝都必须失败关闭。 */
typedef enum {
    SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_VALIDITY_UNKNOWN = 0,
    SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_VALIDITY_ACCEPTED,
    SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_VALIDITY_REJECTED
} SafetyMotionInputSourceCandidateValidity;

/* 候选投影结果；分类只用于主机取证，不替代产品故障码。 */
typedef enum {
    SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_OK = 0,
    SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT,
    SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_OBSERVATION_INVALID,
    SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH,
    SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_SOURCE_MISMATCH,
    SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_GENERATION_INVALID,
    SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_INVALID,
    SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_VALIDITY_REJECTED,
    SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID,
    SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_MOTION_INVALID
} SafetyMotionInputSourceCandidateResult;

/* 单一冻结运动观察；全部 expected 字段必须由 fake port 在调用前冻结。 */
typedef struct {
    uint64_t boot_incarnation_id;
    uint64_t safety_session_epoch_id;
    uint64_t actual_motion_source_identity;
    uint64_t expected_motion_source_identity;
    uint64_t capture_time_ms;
    uint64_t observed_at_ms;
    uint64_t expire_time_ms;
    uint32_t time_domain_id;
    uint32_t generation_before;
    uint32_t generation_after;
    uint32_t fact_receipt_tag;
    uint32_t accepted_action_receipt_tag;
    uint32_t applied_action_receipt_tag;
    uint32_t expected_accepted_action_receipt_tag;
    uint32_t expected_applied_action_receipt_tag;
    SafetyMotionInputSourceCandidateValidity validity;
    SafetyFixedFrequencyDirection actual_direction;
    uint32_t actual_speed_x100;
    uint32_t reserved0;
} SafetyMotionInputSourceCandidateObservation;

/*
 * 函数用途：把一次完整冻结运动观察机械投影为复合输入所需的运动值副本。
 * 调用场景：host-only fake port 准备 SafetyInputAssembly 的 motion 成员时。
 * 关键约束：任意重叠先于内容读写拒绝；其它失败清零独立输出，成功才整体提交。
 */
SafetyMotionInputSourceCandidateResult
SafetyMotionInputSourceCandidate_Project(
    const SafetyMotionInputSourceCandidateObservation *observation,
    SafetyInputMotionSource *out_source);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_H_ */
