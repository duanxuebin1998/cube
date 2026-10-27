/*
 * 模块职责：定义主机候选验证使用的解析后时序身份包络。
 * 数据边界：完整保留已校验时序快照，并按值绑定方案规定的七项配置身份。
 * 集成边界：本接口不属于产品 Public ABI，不查询权威来源、不签 receipt，也不授予 arm 或 permit。
 */
#ifndef SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_H_
#define SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_H_

#include <stdbool.h>
#include <stdint.h>

#include "safety_resolved_timing_internal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 主机候选身份包络结构版本。 */
#define SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_SCHEMA_VERSION 1UL
/* Schema 1 固定布局大小；变化时必须升级 schema。 */
#define SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_STRUCT_SIZE 76UL

/* 七项身份的纯值集合；字段值本身不证明来源权威。 */
typedef struct {
    SensorSafeProfileKey profile_key;
    uint32_t profile_contract_crc32;
    uint32_t profile_config_crc32;
    uint32_t profile_catalog_crc32;
    uint32_t safety_param_crc32;
    uint32_t config_crc32c;
    uint32_t config_epoch;
} SafetyResolvedTimingIdentityCandidate;

/* 候选包络构造结果；失败不发布部分对象。 */
typedef enum {
    SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_RESULT_OK = 0,
    SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_RESULT_INVALID_ARGUMENT,
    SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_RESULT_SOURCE_INVALID,
    SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_RESULT_IDENTITY_MISMATCH
} SafetyResolvedTimingEnvelopeCandidateResult;

/*
 * 候选对象完整保存原内容快照；新增三项身份与外层封印不改变原对象。
 * envelope_crc32c 按固定小端字段序列计算，不覆盖结构体填充字节。
 */
typedef struct {
    uint32_t schema_version;
    uint32_t struct_size;
    uint32_t envelope_crc32c;
    uint32_t envelope_crc32c_inverse;
    SafetyResolvedTimingSnapshot resolved_timing;
    uint32_t profile_catalog_crc32;
    uint32_t safety_param_crc32;
    uint32_t config_epoch;
} SafetyResolvedTimingEnvelopeCandidate;

/*
 * 函数用途：把已校验的八项时序内容与调用方给出的七项身份绑定为不可变候选值对象。
 * 调用场景：主机候选验证，以及未来正式 admission owner 的无权限内容准备研究。
 * 关键约束：非空输出在失败时清零；已有四项身份必须与来源逐值一致；新增三项只按值封印，不证明来源权威。
 */
SafetyResolvedTimingEnvelopeCandidateResult
SafetyResolvedTimingEnvelopeCandidate_Build(
    const SafetyResolvedTimingSnapshot *source_timing,
    const SafetyResolvedTimingIdentityCandidate *identity,
    SafetyResolvedTimingEnvelopeCandidate *out_envelope);

/*
 * 函数用途：复核候选包络内容封印，并与期望七项身份逐值匹配。
 * 调用场景：主机复制、重放和逐字段损坏验证。
 * 关键约束：true 只表示纯值自洽且与调用方期望值相同；不查询 registry、不验证 authority，也不签发 receipt。
 */
bool SafetyResolvedTimingEnvelopeCandidate_IsValidForIdentity(
    const SafetyResolvedTimingEnvelopeCandidate *envelope,
    const SafetyResolvedTimingIdentityCandidate *expected_identity);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_H_ */
