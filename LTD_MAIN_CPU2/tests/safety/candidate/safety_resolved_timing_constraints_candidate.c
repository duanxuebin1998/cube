/*
 * 模块职责：构造并复核解析后时序包络及两个本地限制的主机候选值对象。
 * 数据边界：来源先复制到局部对象，外层 CRC32C 只按规范化小端字段序列计算。
 * 权限边界：本模块不查询限制 authority，不定义 Monitor 时延组成，也不签 admission、arm 或 permit。
 */
#include "safety_resolved_timing_constraints_candidate.h"
#include "../../../Services/Safety/Internal/Core/safety_value_helpers_internal.h"

#include "Core/sensor_safe_crc32c.h"

#include <stddef.h>
#include <string.h>

/* SRTC 域、外层元数据、完整包络逻辑字段和两个限制固定编码为九十六字节。 */
#define SAFETY_RESOLVED_TIMING_CONSTRAINTS_CRC_BYTE_COUNT 96UL

_Static_assert(sizeof(SafetyResolvedTimingConstraintsCandidate) ==
                   SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_STRUCT_SIZE,
               "resolved timing constraints candidate layout changed");
_Static_assert(offsetof(SafetyResolvedTimingConstraintsCandidate,
                        schema_version) == 0UL,
               "resolved timing constraints schema offset changed");
_Static_assert(offsetof(SafetyResolvedTimingConstraintsCandidate,
                        struct_size) == 4UL,
               "resolved timing constraints size offset changed");
_Static_assert(offsetof(SafetyResolvedTimingConstraintsCandidate,
                        constraints_crc32c) == 8UL,
               "resolved timing constraints CRC offset changed");
_Static_assert(offsetof(SafetyResolvedTimingConstraintsCandidate,
                        constraints_crc32c_inverse) == 12UL,
               "resolved timing constraints inverse offset changed");
_Static_assert(offsetof(SafetyResolvedTimingConstraintsCandidate,
                        resolved_timing_envelope) == 16UL,
               "resolved timing constraints envelope offset changed");
_Static_assert(offsetof(SafetyResolvedTimingConstraintsCandidate,
                        sensor_input_max_age_ms) == 92UL,
               "resolved timing constraints age offset changed");
_Static_assert(offsetof(SafetyResolvedTimingConstraintsCandidate,
                        max_report_or_detection_ms) == 96UL,
               "resolved timing constraints detection offset changed");

/*
 * 函数用途：把完整七十六字节包络的逻辑字段逐项编码到规范化缓冲区。
 * 调用场景：外层本地限制封印计算。
 * 关键约束：包含包络自身封印和完整内层时序，不直接复制结构体表示或填充字节。
 */
static void SafetyResolvedTimingConstraintsCandidate_AppendEnvelope(
    uint8_t *destination,
    size_t *offset,
    const SafetyResolvedTimingEnvelopeCandidate *envelope)
{
    const SafetyResolvedTimingSnapshot *timing = &envelope->resolved_timing;

    SafetyValue_AppendU32Le(
        destination, offset, envelope->schema_version);
    SafetyValue_AppendU32Le(
        destination, offset, envelope->struct_size);
    SafetyValue_AppendU32Le(
        destination, offset, envelope->envelope_crc32c);
    SafetyValue_AppendU32Le(
        destination, offset, envelope->envelope_crc32c_inverse);
    SafetyValue_AppendU32Le(
        destination, offset, timing->schema_version);
    SafetyValue_AppendU32Le(
        destination, offset, timing->struct_size);
    SafetyValue_AppendU32Le(
        destination, offset, timing->content_crc32c);
    SafetyValue_AppendU32Le(
        destination, offset, timing->content_crc32c_inverse);
    SafetyValue_AppendU32Le(
        destination, offset, timing->config_crc32c);
    destination[*offset] = timing->profile_key.sensor_type;
    *offset += 1U;
    destination[*offset] = timing->profile_key.profile_id;
    *offset += 1U;
    destination[*offset] = timing->profile_key.profile_version;
    *offset += 1U;
    destination[*offset] = timing->profile_key.safety_function_id;
    *offset += 1U;
    SafetyValue_AppendU32Le(
        destination, offset, timing->profile_contract_crc32);
    SafetyValue_AppendU32Le(
        destination, offset, timing->profile_config_crc32);
    SafetyValue_AppendU16Le(
        destination, offset, timing->timing.report_period_ms);
    SafetyValue_AppendU16Le(
        destination, offset, timing->timing.min_inter_report_ms);
    SafetyValue_AppendU16Le(
        destination, offset, timing->timing.max_inter_report_ms);
    SafetyValue_AppendU16Le(
        destination, offset, timing->timing.first_report_timeout_ms);
    SafetyValue_AppendU16Le(
        destination, offset, timing->timing.stop_window_ms);
    SafetyValue_AppendU16Le(
        destination, offset, timing->timing.bus_idle_guard_ms);
    SafetyValue_AppendU16Le(
        destination, offset, timing->timing.silence_confirm_ms);
    SafetyValue_AppendU16Le(
        destination, offset, timing->timing.max_data_age_ms);
    SafetyValue_AppendU32Le(
        destination, offset, envelope->profile_catalog_crc32);
    SafetyValue_AppendU32Le(
        destination, offset, envelope->safety_param_crc32);
    SafetyValue_AppendU32Le(
        destination, offset, envelope->config_epoch);
}

/*
 * 函数用途：检查两个本地限制与同一解析后时序的已冻结不等式。
 * 调用场景：构造和完整性复核共用同一纯值判断。
 * 关键约束：只检查数值关系，不解释调用方限制值的来源或检测时延组成。
 */
static bool SafetyResolvedTimingConstraintsCandidate_LimitsAreValid(
    const SafetyResolvedTimingEnvelopeCandidate *envelope,
    uint32_t sensor_input_max_age_ms,
    uint32_t max_report_or_detection_ms)
{
    return (sensor_input_max_age_ms > 0U) &&
           (sensor_input_max_age_ms <=
            (uint32_t)envelope->resolved_timing.timing.max_data_age_ms) &&
           (max_report_or_detection_ms >=
            (uint32_t)envelope->resolved_timing.timing.max_inter_report_ms);
}

/*
 * 函数用途：按固定 SRTC 域和逐字段小端序列计算候选外层 CRC32C。
 * 调用场景：构造成功和后续内容复核时调用。
 * 关键约束：完整编码内嵌包络及两个限制，不读取任何结构体填充字节。
 */
static uint32_t SafetyResolvedTimingConstraintsCandidate_CalculateCrc(
    const SafetyResolvedTimingConstraintsCandidate *candidate)
{
    uint8_t bytes[SAFETY_RESOLVED_TIMING_CONSTRAINTS_CRC_BYTE_COUNT] = {0};
    size_t offset = 0U;

    bytes[offset] = (uint8_t)'S';
    offset++;
    bytes[offset] = (uint8_t)'R';
    offset++;
    bytes[offset] = (uint8_t)'T';
    offset++;
    bytes[offset] = (uint8_t)'C';
    offset++;
    SafetyValue_AppendU32Le(
        bytes, &offset, candidate->schema_version);
    SafetyValue_AppendU32Le(
        bytes, &offset, candidate->struct_size);
    SafetyResolvedTimingConstraintsCandidate_AppendEnvelope(
        bytes, &offset, &candidate->resolved_timing_envelope);
    SafetyValue_AppendU32Le(
        bytes, &offset, candidate->sensor_input_max_age_ms);
    SafetyValue_AppendU32Le(
        bytes, &offset, candidate->max_report_or_detection_ms);

    return SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
}

/*
 * 函数用途：构造包络及两个本地限制的不可变候选值对象。
 * 调用场景：主机候选验证，不进入产品配置、Monitor 或 SensorSafe 启动路径。
 * 关键约束：先复制两个指针输入再清空输出；限制失败不发布部分对象。
 */
SafetyResolvedTimingConstraintsCandidateResult
SafetyResolvedTimingConstraintsCandidate_Build(
    const SafetyResolvedTimingEnvelopeCandidate *source_envelope,
    const SafetyResolvedTimingIdentityCandidate *expected_identity,
    uint32_t sensor_input_max_age_ms,
    uint32_t max_report_or_detection_ms,
    SafetyResolvedTimingConstraintsCandidate *out_candidate)
{
    SafetyResolvedTimingEnvelopeCandidate envelope_copy;
    SafetyResolvedTimingIdentityCandidate identity_copy;
    SafetyResolvedTimingConstraintsCandidate candidate = {0};

    if (out_candidate == NULL) {
        return SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if ((source_envelope == NULL) || (expected_identity == NULL)) {
        (void)memset(out_candidate, 0, sizeof(*out_candidate));
        return SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memcpy(&envelope_copy, source_envelope, sizeof(envelope_copy));
    (void)memcpy(&identity_copy, expected_identity, sizeof(identity_copy));
    (void)memset(out_candidate, 0, sizeof(*out_candidate));
    if (!SafetyResolvedTimingEnvelopeCandidate_IsValidForIdentity(
            &envelope_copy,
            &identity_copy)) {
        return SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_SOURCE_OR_IDENTITY_INVALID;
    }
    if ((sensor_input_max_age_ms == 0U) ||
        (sensor_input_max_age_ms >
         (uint32_t)envelope_copy.resolved_timing.timing.max_data_age_ms)) {
        return SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_SENSOR_INPUT_MAX_AGE_INVALID;
    }
    if (max_report_or_detection_ms <
        (uint32_t)envelope_copy.resolved_timing.timing.max_inter_report_ms) {
        return SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_MAX_REPORT_OR_DETECTION_INVALID;
    }

    candidate.schema_version =
        SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_SCHEMA_VERSION;
    candidate.struct_size =
        SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_STRUCT_SIZE;
    candidate.resolved_timing_envelope = envelope_copy;
    candidate.sensor_input_max_age_ms = sensor_input_max_age_ms;
    candidate.max_report_or_detection_ms = max_report_or_detection_ms;
    candidate.constraints_crc32c =
        SafetyResolvedTimingConstraintsCandidate_CalculateCrc(&candidate);
    candidate.constraints_crc32c_inverse = ~candidate.constraints_crc32c;
    (void)memcpy(out_candidate, &candidate, sizeof(*out_candidate));
    return SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_OK;
}

/*
 * 函数用途：复核候选对象、内嵌包络、期望身份、限制关系和外层封印。
 * 调用场景：主机复制、重放和故障注入后的纯值校验。
 * 关键约束：所有指针输入先复制到局部对象；成功不提升任何值的授权含义。
 */
bool SafetyResolvedTimingConstraintsCandidate_IsValidForIdentity(
    const SafetyResolvedTimingConstraintsCandidate *candidate,
    const SafetyResolvedTimingIdentityCandidate *expected_identity)
{
    SafetyResolvedTimingConstraintsCandidate candidate_copy;
    SafetyResolvedTimingIdentityCandidate identity_copy;

    if ((candidate == NULL) || (expected_identity == NULL)) {
        return false;
    }
    (void)memcpy(&candidate_copy, candidate, sizeof(candidate_copy));
    (void)memcpy(&identity_copy, expected_identity, sizeof(identity_copy));

    if ((candidate_copy.schema_version !=
         SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_SCHEMA_VERSION) ||
        (candidate_copy.struct_size !=
         SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_STRUCT_SIZE) ||
        (candidate_copy.constraints_crc32c_inverse !=
         (~candidate_copy.constraints_crc32c)) ||
        (!SafetyResolvedTimingEnvelopeCandidate_IsValidForIdentity(
            &candidate_copy.resolved_timing_envelope,
            &identity_copy)) ||
        (!SafetyResolvedTimingConstraintsCandidate_LimitsAreValid(
            &candidate_copy.resolved_timing_envelope,
            candidate_copy.sensor_input_max_age_ms,
            candidate_copy.max_report_or_detection_ms))) {
        return false;
    }

    return candidate_copy.constraints_crc32c ==
           SafetyResolvedTimingConstraintsCandidate_CalculateCrc(
               &candidate_copy);
}
