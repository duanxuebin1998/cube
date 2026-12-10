/*
 * 模块职责：实现解析后时序和七项配置身份的主机候选值包络。
 * 数据边界：来源先复制到局部对象并复核，外层 CRC32C 只按规范化字段序列计算。
 * 权限边界：本模块不查询 registry 或参数存储，不建立正式 authority、receipt、arm 或 permit。
 */
#include "safety_resolved_timing_envelope_candidate.h"
#include "../../../Services/Safety/Internal/Core/safety_value_helpers_internal.h"

#include "Core/sensor_safe_crc32c.h"

#include <stddef.h>
#include <string.h>

/* 外层 CRC 排除自身 CRC 和反码，规范化字段序列固定为六十八字节。 */
#define SAFETY_RESOLVED_TIMING_ENVELOPE_CRC_BYTE_COUNT 68UL

_Static_assert(sizeof(SafetyResolvedTimingIdentityCandidate) == 28UL,
               "resolved timing identity candidate layout changed");
_Static_assert(offsetof(SafetyResolvedTimingIdentityCandidate,
                        profile_key) == 0UL,
               "resolved timing identity profile_key offset changed");
_Static_assert(offsetof(SafetyResolvedTimingIdentityCandidate,
                        profile_contract_crc32) == 4UL,
               "resolved timing identity contract CRC offset changed");
_Static_assert(offsetof(SafetyResolvedTimingIdentityCandidate,
                        profile_config_crc32) == 8UL,
               "resolved timing identity config CRC offset changed");
_Static_assert(offsetof(SafetyResolvedTimingIdentityCandidate,
                        profile_catalog_crc32) == 12UL,
               "resolved timing identity catalog CRC offset changed");
_Static_assert(offsetof(SafetyResolvedTimingIdentityCandidate,
                        safety_param_crc32) == 16UL,
               "resolved timing identity safety CRC offset changed");
_Static_assert(offsetof(SafetyResolvedTimingIdentityCandidate,
                        config_crc32c) == 20UL,
               "resolved timing identity local CRC offset changed");
_Static_assert(offsetof(SafetyResolvedTimingIdentityCandidate,
                        config_epoch) == 24UL,
               "resolved timing identity epoch offset changed");

_Static_assert(sizeof(SafetyResolvedTimingEnvelopeCandidate) ==
                   SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_STRUCT_SIZE,
               "resolved timing envelope candidate layout changed");
_Static_assert(offsetof(SafetyResolvedTimingEnvelopeCandidate,
                        schema_version) == 0UL,
               "resolved timing envelope schema offset changed");
_Static_assert(offsetof(SafetyResolvedTimingEnvelopeCandidate,
                        struct_size) == 4UL,
               "resolved timing envelope size offset changed");
_Static_assert(offsetof(SafetyResolvedTimingEnvelopeCandidate,
                        envelope_crc32c) == 8UL,
               "resolved timing envelope CRC offset changed");
_Static_assert(offsetof(SafetyResolvedTimingEnvelopeCandidate,
                        envelope_crc32c_inverse) == 12UL,
               "resolved timing envelope inverse offset changed");
_Static_assert(offsetof(SafetyResolvedTimingEnvelopeCandidate,
                        resolved_timing) == 16UL,
               "resolved timing envelope content offset changed");
_Static_assert(offsetof(SafetyResolvedTimingEnvelopeCandidate,
                        profile_catalog_crc32) == 64UL,
               "resolved timing envelope catalog offset changed");
_Static_assert(offsetof(SafetyResolvedTimingEnvelopeCandidate,
                        safety_param_crc32) == 68UL,
               "resolved timing envelope safety param offset changed");
_Static_assert(offsetof(SafetyResolvedTimingEnvelopeCandidate,
                        config_epoch) == 72UL,
               "resolved timing envelope epoch offset changed");

/*
 * 函数用途：逐字段比较两个 Profile 键。
 * 调用场景：构造和校验候选身份包络时避免依赖结构体字节布局。
 * 关键约束：两个参数均由调用方保证非空；不解释键的生产准入状态。
 */
static bool SafetyResolvedTimingEnvelopeCandidate_ProfileKeyEqual(
    const SensorSafeProfileKey *left,
    const SensorSafeProfileKey *right)
{
    return (left->sensor_type == right->sensor_type) &&
           (left->profile_id == right->profile_id) &&
           (left->profile_version == right->profile_version) &&
           (left->safety_function_id == right->safety_function_id);
}

/*
 * 函数用途：检查来源快照中已有四项身份是否与完整身份值逐项一致。
 * 调用场景：构造候选包络和复核当前期望身份时调用。
 * 关键约束：不检查新增三项的权威来源；只执行确定性值比较。
 */
static bool SafetyResolvedTimingEnvelopeCandidate_SourceMatchesIdentity(
    const SafetyResolvedTimingSnapshot *source,
    const SafetyResolvedTimingIdentityCandidate *identity)
{
    return SafetyResolvedTimingEnvelopeCandidate_ProfileKeyEqual(
               &source->profile_key,
               &identity->profile_key) &&
           (source->profile_contract_crc32 ==
            identity->profile_contract_crc32) &&
           (source->profile_config_crc32 ==
            identity->profile_config_crc32) &&
           (source->config_crc32c == identity->config_crc32c);
}

/*
 * 函数用途：按固定小端字段序列计算候选包络 CRC32C。
 * 调用场景：构造成功和后续内容复核时调用。
 * 关键约束：完整编码内层快照全部字段及新增三项身份；不读取结构体填充字节。
 */
static uint32_t SafetyResolvedTimingEnvelopeCandidate_CalculateCrc(
    const SafetyResolvedTimingEnvelopeCandidate *envelope)
{
    const SafetyResolvedTimingSnapshot *source = &envelope->resolved_timing;
    uint8_t bytes[SAFETY_RESOLVED_TIMING_ENVELOPE_CRC_BYTE_COUNT] = {0};
    size_t offset = 0U;

    SafetyValue_AppendU32Le(
        bytes, &offset, envelope->schema_version);
    SafetyValue_AppendU32Le(
        bytes, &offset, envelope->struct_size);
    SafetyValue_AppendU32Le(
        bytes, &offset, source->schema_version);
    SafetyValue_AppendU32Le(
        bytes, &offset, source->struct_size);
    SafetyValue_AppendU32Le(
        bytes, &offset, source->content_crc32c);
    SafetyValue_AppendU32Le(
        bytes, &offset, source->content_crc32c_inverse);
    SafetyValue_AppendU32Le(
        bytes, &offset, source->config_crc32c);
    bytes[offset] = source->profile_key.sensor_type;
    offset++;
    bytes[offset] = source->profile_key.profile_id;
    offset++;
    bytes[offset] = source->profile_key.profile_version;
    offset++;
    bytes[offset] = source->profile_key.safety_function_id;
    offset++;
    SafetyValue_AppendU32Le(
        bytes, &offset, source->profile_contract_crc32);
    SafetyValue_AppendU32Le(
        bytes, &offset, source->profile_config_crc32);
    SafetyValue_AppendU16Le(
        bytes, &offset, source->timing.report_period_ms);
    SafetyValue_AppendU16Le(
        bytes, &offset, source->timing.min_inter_report_ms);
    SafetyValue_AppendU16Le(
        bytes, &offset, source->timing.max_inter_report_ms);
    SafetyValue_AppendU16Le(
        bytes, &offset, source->timing.first_report_timeout_ms);
    SafetyValue_AppendU16Le(
        bytes, &offset, source->timing.stop_window_ms);
    SafetyValue_AppendU16Le(
        bytes, &offset, source->timing.bus_idle_guard_ms);
    SafetyValue_AppendU16Le(
        bytes, &offset, source->timing.silence_confirm_ms);
    SafetyValue_AppendU16Le(
        bytes, &offset, source->timing.max_data_age_ms);
    SafetyValue_AppendU32Le(
        bytes, &offset, envelope->profile_catalog_crc32);
    SafetyValue_AppendU32Le(
        bytes, &offset, envelope->safety_param_crc32);
    SafetyValue_AppendU32Le(
        bytes, &offset, envelope->config_epoch);

    return SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
}

/*
 * 函数用途：把有效解析后时序与七项身份构造为带外层封印的候选包络。
 * 调用场景：主机候选验证，不进入产品配置或 SensorSafe 启动路径。
 * 关键约束：先复制两个来源再清空输出，允许输入与输出存储重叠；新增三项只作为调用方纯值保存。
 */
SafetyResolvedTimingEnvelopeCandidateResult
SafetyResolvedTimingEnvelopeCandidate_Build(
    const SafetyResolvedTimingSnapshot *source_timing,
    const SafetyResolvedTimingIdentityCandidate *identity,
    SafetyResolvedTimingEnvelopeCandidate *out_envelope)
{
    SafetyResolvedTimingSnapshot source_copy;
    SafetyResolvedTimingIdentityCandidate identity_copy;
    SafetyResolvedTimingEnvelopeCandidate candidate = {0};

    if (out_envelope == NULL) {
        return SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if ((source_timing == NULL) || (identity == NULL)) {
        (void)memset(out_envelope, 0, sizeof(*out_envelope));
        return SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memcpy(&source_copy, source_timing, sizeof(source_copy));
    (void)memcpy(&identity_copy, identity, sizeof(identity_copy));
    (void)memset(out_envelope, 0, sizeof(*out_envelope));
    if (!SafetyResolvedTimingSnapshot_IsValid(&source_copy)) {
        return SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_RESULT_SOURCE_INVALID;
    }
    if (!SafetyResolvedTimingEnvelopeCandidate_SourceMatchesIdentity(
            &source_copy,
            &identity_copy)) {
        return SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_RESULT_IDENTITY_MISMATCH;
    }

    candidate.schema_version =
        SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_SCHEMA_VERSION;
    candidate.struct_size =
        SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_STRUCT_SIZE;
    candidate.resolved_timing = source_copy;
    candidate.profile_catalog_crc32 = identity_copy.profile_catalog_crc32;
    candidate.safety_param_crc32 = identity_copy.safety_param_crc32;
    candidate.config_epoch = identity_copy.config_epoch;
    candidate.envelope_crc32c =
        SafetyResolvedTimingEnvelopeCandidate_CalculateCrc(&candidate);
    candidate.envelope_crc32c_inverse = ~candidate.envelope_crc32c;
    (void)memcpy(out_envelope, &candidate, sizeof(*out_envelope));
    return SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_RESULT_OK;
}

/*
 * 函数用途：复核候选包络、内层时序内容及当前期望七项身份。
 * 调用场景：主机值级复制、损坏、错配和重放向量验证。
 * 关键约束：所有读取先进入局部副本；成功不代表期望身份由正式 authority 签发。
 */
bool SafetyResolvedTimingEnvelopeCandidate_IsValidForIdentity(
    const SafetyResolvedTimingEnvelopeCandidate *envelope,
    const SafetyResolvedTimingIdentityCandidate *expected_identity)
{
    SafetyResolvedTimingEnvelopeCandidate envelope_copy;
    SafetyResolvedTimingIdentityCandidate identity_copy;

    if ((envelope == NULL) || (expected_identity == NULL)) {
        return false;
    }
    (void)memcpy(&envelope_copy, envelope, sizeof(envelope_copy));
    (void)memcpy(
        &identity_copy, expected_identity, sizeof(identity_copy));

    if ((envelope_copy.schema_version !=
         SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_SCHEMA_VERSION) ||
        (envelope_copy.struct_size !=
         SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_STRUCT_SIZE) ||
        (envelope_copy.envelope_crc32c_inverse !=
         (~envelope_copy.envelope_crc32c)) ||
        (!SafetyResolvedTimingSnapshot_IsValid(
            &envelope_copy.resolved_timing)) ||
        (!SafetyResolvedTimingEnvelopeCandidate_SourceMatchesIdentity(
            &envelope_copy.resolved_timing,
            &identity_copy)) ||
        (envelope_copy.profile_catalog_crc32 !=
         identity_copy.profile_catalog_crc32) ||
        (envelope_copy.safety_param_crc32 !=
         identity_copy.safety_param_crc32) ||
        (envelope_copy.config_epoch != identity_copy.config_epoch)) {
        return false;
    }

    return envelope_copy.envelope_crc32c ==
           SafetyResolvedTimingEnvelopeCandidate_CalculateCrc(
               &envelope_copy);
}
