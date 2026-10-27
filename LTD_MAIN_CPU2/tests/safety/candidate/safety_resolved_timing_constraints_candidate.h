/*
 * 模块职责：定义主机候选验证使用的解析后时序本地限制值对象。
 * 数据边界：完整保留已校验的时序身份包络，并绑定输入年龄和报告检测两个本地限制。
 * 集成边界：本接口不属于产品 Public ABI，不验证限制来源、不签 admission receipt，也不授予 arm 或 permit。
 */
#ifndef SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_H_
#define SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_H_

#include <stdbool.h>
#include <stdint.h>

#include "safety_resolved_timing_envelope_candidate.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 主机候选本地限制对象结构版本。 */
#define SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_SCHEMA_VERSION 1UL
/* Schema 1 固定包含十六字节外层头、七十六字节包络和两个四字节限制。 */
#define SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_STRUCT_SIZE 100UL

/* 候选构造结果；成功只表示纯值自洽，不表示限制值具有正式 authority。 */
typedef enum {
    SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_OK = 0,
    SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_INVALID_ARGUMENT,
    SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_SOURCE_OR_IDENTITY_INVALID,
    SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_SENSOR_INPUT_MAX_AGE_INVALID,
    SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_MAX_REPORT_OR_DETECTION_INVALID
} SafetyResolvedTimingConstraintsCandidateResult;

/*
 * 候选对象完整保留来源包络并绑定两个调用方限制值。
 * constraints_crc32c 按固定小端逻辑字段序列计算，不读取结构体填充字节。
 */
typedef struct {
    uint32_t schema_version;
    uint32_t struct_size;
    uint32_t constraints_crc32c;
    uint32_t constraints_crc32c_inverse;
    SafetyResolvedTimingEnvelopeCandidate resolved_timing_envelope;
    uint32_t sensor_input_max_age_ms;
    uint32_t max_report_or_detection_ms;
} SafetyResolvedTimingConstraintsCandidate;

/*
 * 函数用途：把有效时序身份包络和两个满足已冻结不等式的本地限制绑定为候选值对象。
 * 调用场景：主机候选验证，以及未来正式 admission owner 的无权限值准备研究。
 * 关键约束：非空输出在失败时清零；先局部复制来源和身份，允许输入与输出存储重叠。
 *           年龄必须满足 0 < age <= max_data_age，检测限制必须不小于 max_inter_report。
 */
SafetyResolvedTimingConstraintsCandidateResult
SafetyResolvedTimingConstraintsCandidate_Build(
    const SafetyResolvedTimingEnvelopeCandidate *source_envelope,
    const SafetyResolvedTimingIdentityCandidate *expected_identity,
    uint32_t sensor_input_max_age_ms,
    uint32_t max_report_or_detection_ms,
    SafetyResolvedTimingConstraintsCandidate *out_candidate);

/*
 * 函数用途：复核候选对象、完整内嵌包络、当前期望身份和两个本地限制关系。
 * 调用场景：主机复制、重放和逐字段损坏验证。
 * 关键约束：true 只表示纯值自洽；不证明限制来源、Monitor 组成、admission 或产品可用性。
 */
bool SafetyResolvedTimingConstraintsCandidate_IsValidForIdentity(
    const SafetyResolvedTimingConstraintsCandidate *candidate,
    const SafetyResolvedTimingIdentityCandidate *expected_identity);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_H_ */
