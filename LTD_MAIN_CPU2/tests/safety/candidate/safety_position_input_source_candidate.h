/*
 * 模块职责：定义 host-only 安全位置观察到 SafetyInputPositionSource 的候选投影接口。
 * 数据边界：只接收调用方冻结的纯值观察，不读取编码器、普通测量对象或任何全局状态。
 * 权限边界：成功只证明输入值关系自洽，不授予 production admission、arm 或结果发布权限。
 */
#ifndef SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_H_
#define SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_H_

#include <stdint.h>

#include "safety_input_snapshot_internal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 安全位置 fake port 的显式有效性结论；未知和拒绝都必须失败关闭。 */
typedef enum {
    SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_VALIDITY_UNKNOWN = 0,
    SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_VALIDITY_ACCEPTED,
    SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_VALIDITY_REJECTED
} SafetyPositionInputSourceCandidateValidity;

/* 候选投影结果；分类只用于主机取证，不替代产品故障码。 */
typedef enum {
    SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_OK = 0,
    SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT,
    SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_INVALID,
    SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_SOURCE_MISMATCH,
    SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_GENERATION_INVALID,
    SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_TAG_INVALID,
    SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_VALIDITY_REJECTED,
    SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_RESERVED_INVALID,
    SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID
} SafetyPositionInputSourceCandidateResult;

/*
 * 一次安全位置读取的冻结观察；actual/expected source 必须精确绑定。
 * generation_before/after 包围读取，时间采用 capture <= observed < expire 合同。
 */
typedef struct {
    uint64_t boot_incarnation_id;
    uint64_t safety_session_epoch_id;
    uint64_t actual_position_source_identity;
    uint64_t expected_position_source_identity;
    uint64_t capture_time_ms;
    uint64_t observed_at_ms;
    uint64_t expire_time_ms;
    SafetyPositionInputSourceCandidateValidity validity;
    uint32_t time_domain_id;
    uint32_t generation_before;
    uint32_t generation_after;
    uint32_t value_receipt_tag;
    int32_t position_raw_count;
    uint32_t reserved_zero[2];
} SafetyPositionInputSourceCandidateObservation;

/*
 * 函数用途：把一次冻结安全位置观察机械投影为复合输入构造所需的位置值副本。
 * 调用场景：host-only fake port 为候选 SafetyInputAssembly 准备独立位置输入时。
 * 关键约束：观察与输出任意重叠时先于内容读写拒绝并保持对象；其它失败清零独立输出。
 */
SafetyPositionInputSourceCandidateResult
SafetyPositionInputSourceCandidate_Project(
    const SafetyPositionInputSourceCandidateObservation *observation,
    SafetyInputPositionSource *out_source);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_H_ */
