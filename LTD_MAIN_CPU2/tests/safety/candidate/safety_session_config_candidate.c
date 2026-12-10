/*
 * 模块职责：组合并复核安全测量会话所需的独立代次和四个不可变纯值合同。
 * 数据边界：输入先复制到局部对象，外层 CRC32C 只按规范化小端逻辑字段序列计算。
 * 权限边界：本模块不捕获参数、不访问硬件，不签发 admission、arm、receipt 或 permit。
 */
#include "safety_session_config_candidate.h"
#include "../../../Services/Safety/Internal/Core/safety_value_helpers_internal.h"

#include "safety_fixed_frequency_config_internal.h"

#include "Core/sensor_safe_crc32c.h"

#include <stddef.h>
#include <string.h>

/* SSCC 域、外层元数据、安全代次和四个完整嵌套对象固定编码为三百八十字节。 */
#define SAFETY_SESSION_CONFIG_CRC_BYTE_COUNT 380UL

_Static_assert(SAFETY_SESSION_CONFIG_CRC_BYTE_COUNT ==
                   (4UL + 8UL + sizeof(uint32_t) +
                    SAFETY_CONFIG_SNAPSHOT_STRUCT_SIZE +
                    SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_STRUCT_SIZE +
                    sizeof(SafetyFixedFrequencyConfig) +
                    SAFETY_OUTPUT_CONFIG_CANDIDATE_STRUCT_SIZE),
               "session config CRC sequence size changed");

_Static_assert(sizeof(SafetyFixedFrequencyConfig) == 24UL,
               "fixed-frequency config layout changed");
_Static_assert(sizeof(SafetySessionConfigCandidate) ==
                   SAFETY_SESSION_CONFIG_CANDIDATE_STRUCT_SIZE,
               "session config candidate layout changed");
_Static_assert(offsetof(SafetySessionConfigCandidate, schema_version) == 0UL,
               "session config schema offset changed");
_Static_assert(offsetof(SafetySessionConfigCandidate, struct_size) == 4UL,
               "session config size offset changed");
_Static_assert(offsetof(SafetySessionConfigCandidate,
                        session_config_crc32c) == 8UL,
               "session config CRC offset changed");
_Static_assert(offsetof(SafetySessionConfigCandidate,
                        session_config_crc32c_inverse) == 12UL,
               "session config inverse offset changed");
_Static_assert(offsetof(SafetySessionConfigCandidate,
                         safety_config_generation) == 16UL,
               "session config generation offset changed");
_Static_assert(offsetof(SafetySessionConfigCandidate,
                         config_snapshot) == 20UL,
               "session config snapshot offset changed");
_Static_assert(offsetof(SafetySessionConfigCandidate,
                         resolved_timing_constraints) == 80UL,
               "session config timing offset changed");
_Static_assert(offsetof(SafetySessionConfigCandidate,
                         fixed_frequency) == 180UL,
               "session config projection offset changed");
_Static_assert(offsetof(SafetySessionConfigCandidate, output_config) == 204UL,
               "session config output offset changed");

/*
 * 函数用途：逐字段编码完整安全配置快照。
 * 调用场景：会话配置外层封印计算。
 * 关键约束：包含快照自身 CRC，不直接复制结构体表示或填充字节。
 */
static void SafetySessionConfigCandidate_AppendConfig(
    uint8_t *destination,
    size_t *offset,
    const SafetyConfigSnapshot *config)
{
    SafetyValue_AppendU32Le(
        destination, offset, config->schema_version);
    SafetyValue_AppendU32Le(
        destination, offset, config->struct_size);
    SafetyValue_AppendU32Le(
        destination, offset, config->config_crc32c);
    SafetyValue_AppendU32Le(
        destination, offset, config->source_param_generation);
    SafetyValue_AppendU32Le(
        destination, offset, config->source_param_crc);
    SafetyValue_AppendU32Le(
        destination, offset, config->measurement_method);
    SafetyValue_AppendU32Le(
        destination, offset, config->target_frequency_hz_x1000);
    SafetyValue_AppendU32Le(
        destination, offset, config->deadband_hz_x1000);
    SafetyValue_AppendU32Le(
        destination, offset, config->error_full_scale_hz_x1000);
    SafetyValue_AppendU32Le(
        destination, offset, config->stable_sample_count);
    SafetyValue_AppendU32Le(
        destination, offset, config->motion_command_min_raw);
    SafetyValue_AppendU32Le(
        destination, offset, config->motion_command_max_raw);
    SafetyValue_AppendU32Le(
        destination, offset, config->search_timeout_ms);
    SafetyValue_AppendU32Le(
        destination, offset, config->position_min_01mm);
    SafetyValue_AppendU32Le(
        destination, offset, config->position_max_01mm);
}

/*
 * 函数用途：逐字段编码完整解析后时序限制对象。
 * 调用场景：会话配置外层封印计算。
 * 关键约束：覆盖两层自身封印、全部身份字段、八项时序和两个本地限制。
 */
static void SafetySessionConfigCandidate_AppendTimingConstraints(
    uint8_t *destination,
    size_t *offset,
    const SafetyResolvedTimingConstraintsCandidate *constraints)
{
    const SafetyResolvedTimingEnvelopeCandidate *envelope =
        &constraints->resolved_timing_envelope;
    const SafetyResolvedTimingSnapshot *timing = &envelope->resolved_timing;

    SafetyValue_AppendU32Le(
        destination, offset, constraints->schema_version);
    SafetyValue_AppendU32Le(
        destination, offset, constraints->struct_size);
    SafetyValue_AppendU32Le(
        destination, offset, constraints->constraints_crc32c);
    SafetyValue_AppendU32Le(
        destination, offset, constraints->constraints_crc32c_inverse);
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
    SafetyValue_AppendU32Le(
        destination, offset, constraints->sensor_input_max_age_ms);
    SafetyValue_AppendU32Le(
        destination, offset, constraints->max_report_or_detection_ms);
}

/*
 * 函数用途：逐字段编码方式 5 纯算法配置。
 * 调用场景：会话配置外层封印计算。
 * 关键约束：只编码六个公开算法字段，不引入运行状态或位置转换。
 */
static void SafetySessionConfigCandidate_AppendFixedFrequency(
    uint8_t *destination,
    size_t *offset,
    const SafetyFixedFrequencyConfig *config)
{
    SafetyValue_AppendU32Le(
        destination, offset, config->target_frequency_hz_x1000);
    SafetyValue_AppendU32Le(
        destination, offset, config->deadband_hz_x1000);
    SafetyValue_AppendU32Le(
        destination, offset, config->min_speed_x100);
    SafetyValue_AppendU32Le(
        destination, offset, config->max_speed_x100);
    SafetyValue_AppendU32Le(
        destination, offset, config->error_full_scale_hz_x1000);
    SafetyValue_AppendU32Le(
        destination, offset, config->stable_sample_count);
}

/*
 * 函数用途：把同代输出配置的全部字段纳入会话封印，防止输出值被独立替换。
 * 调用场景：组合及复核时编码外层 CRC；不重复实现输出配置兼容检查。
 * 关键约束：固定四路和四十五字段，AO 十三原值全纳入，不复制结构填充。
 */
static void SafetySessionConfigCandidate_AppendOutput(
    uint8_t *destination,
    size_t *offset,
    const SafetyOutputConfigCandidate *config)
{
    size_t channel;

    SafetyValue_AppendU32Le(destination, offset, config->schema_version);
    SafetyValue_AppendU32Le(destination, offset, config->struct_size);
    SafetyValue_AppendU32Le(destination, offset, config->source_param_generation);
    SafetyValue_AppendU32Le(destination, offset, config->source_param_crc);
    SafetyValue_AppendU32Le(destination, offset, config->measurement_config_crc32c);
    SafetyValue_AppendU32Le(destination, offset, config->content_crc32c);
    SafetyValue_AppendU32Le(destination, offset, config->content_crc32c_inverse);
    SafetyValue_AppendU32Le(destination, offset, (uint32_t)config->ao_participation);
    /* 有符号原值按标准模转换编码；保留修正和阻尼不代表执行功能已落实。 */
    SafetyValue_AppendU32Le(destination, offset, config->ao.work_mode);
    SafetyValue_AppendU32Le(destination, offset, config->ao.current_mode);
    SafetyValue_AppendU32Le(destination, offset, config->ao.output_source);
    SafetyValue_AppendU32Le(destination, offset,
        (uint32_t)config->ao.current_correction_mA_x1000);
    SafetyValue_AppendU32Le(destination, offset, config->ao.fixed_current_mA_x100);
    SafetyValue_AppendU32Le(destination, offset, (uint32_t)config->ao.range_0_01mm);
    SafetyValue_AppendU32Le(destination, offset, (uint32_t)config->ao.range_100_01mm);
    SafetyValue_AppendU32Le(destination, offset, config->ao.damping_x10_s);
    SafetyValue_AppendU32Le(destination, offset, config->ao.fault_mode);
    SafetyValue_AppendU32Le(destination, offset, config->ao.fault_current_mA_x100);
    SafetyValue_AppendU32Le(destination, offset, config->ao.error_level);
    SafetyValue_AppendU32Le(destination, offset, config->ao.power_on_current_mA_x100);
    SafetyValue_AppendU32Le(destination, offset, config->ao.simulation_current_mA_x100);
    for (channel = 0U; channel < SAFETY_OUTPUT_CONFIG_CANDIDATE_RELAY_COUNT; ++channel) {
        const SafetyOutputRelayConfigCandidate *relay = &config->relay[channel];

        SafetyValue_AppendU32Le(destination, offset, relay->digital_source);
        SafetyValue_AppendU32Le(destination, offset, (uint32_t)relay->hh_threshold_01mm);
        SafetyValue_AppendU32Le(destination, offset, (uint32_t)relay->h_threshold_01mm);
        SafetyValue_AppendU32Le(destination, offset, (uint32_t)relay->l_threshold_01mm);
        SafetyValue_AppendU32Le(destination, offset, (uint32_t)relay->ll_threshold_01mm);
        SafetyValue_AppendU32Le(destination, offset, relay->hysteresis_01mm);
    }
}

/*
 * 函数用途：按固定 SSCC 域和逐字段小端序列计算候选外层 CRC32C。
 * 调用场景：组合成功和后续完整性复核时调用。
 * 关键约束：覆盖四个完整嵌套对象，不读取任何结构体填充字节。
 */
#if defined(SAFETY_RUNTIME_VALIDATION_HOOKS)
uint32_t SafetySessionConfigCandidate_CalculateCrc(
#else
static uint32_t SafetySessionConfigCandidate_CalculateCrc(
#endif
    const SafetySessionConfigCandidate *candidate)
{
    uint8_t bytes[SAFETY_SESSION_CONFIG_CRC_BYTE_COUNT] = {0};
    size_t offset = 0U;

    bytes[offset] = (uint8_t)'S';
    offset++;
    bytes[offset] = (uint8_t)'S';
    offset++;
    bytes[offset] = (uint8_t)'C';
    offset++;
    bytes[offset] = (uint8_t)'C';
    offset++;
    SafetyValue_AppendU32Le(
        bytes, &offset, candidate->schema_version);
    SafetyValue_AppendU32Le(
        bytes, &offset, candidate->struct_size);
    SafetyValue_AppendU32Le(
        bytes, &offset, candidate->safety_config_generation);
    SafetySessionConfigCandidate_AppendConfig(
        bytes, &offset, &candidate->config_snapshot);
    SafetySessionConfigCandidate_AppendTimingConstraints(
        bytes, &offset, &candidate->resolved_timing_constraints);
    SafetySessionConfigCandidate_AppendFixedFrequency(
        bytes, &offset, &candidate->fixed_frequency);
    SafetySessionConfigCandidate_AppendOutput(
        bytes, &offset, &candidate->output_config);

    if (offset != sizeof(bytes)) {
        return 0UL;
    }

    return SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
}

/*
 * 函数用途：逐字段比较实际方式 5 配置与从快照重新投影的期望配置。
 * 调用场景：读取复核时防止仅重封印已篡改投影对象。
 * 关键约束：六个字段必须全部相同，不依赖结构体填充字节。
 */
static bool SafetySessionConfigCandidate_FixedFrequencyMatches(
    const SafetyFixedFrequencyConfig *actual,
    const SafetyFixedFrequencyConfig *expected)
{
    return (actual->target_frequency_hz_x1000 ==
            expected->target_frequency_hz_x1000) &&
           (actual->deadband_hz_x1000 ==
            expected->deadband_hz_x1000) &&
           (actual->min_speed_x100 == expected->min_speed_x100) &&
           (actual->max_speed_x100 == expected->max_speed_x100) &&
           (actual->error_full_scale_hz_x1000 ==
            expected->error_full_scale_hz_x1000) &&
           (actual->stable_sample_count == expected->stable_sample_count);
}

/*
 * 函数用途：把独立安全代次和同一提交身份下的测量、时序及输出值组成会话。
 * 调用场景：主机候选验证，不进入产品启动、运动或结果发布路径。
 * 关键约束：先复制五个指针输入再清空输出；任一检查失败均不发布部分对象。
 */
SafetySessionConfigCandidateResult SafetySessionConfigCandidate_Compose(
    const SafetyConfigSnapshot *config_snapshot,
    const SafetyConfigGenerationCandidateState *generation_state,
    const SafetyResolvedTimingConstraintsCandidate *timing_constraints,
    const SafetyResolvedTimingIdentityCandidate *expected_timing_identity,
    const SafetyOutputConfigCandidate *output_config,
    SafetySessionConfigCandidate *out_candidate)
{
    SafetyConfigSnapshot config_copy;
    SafetyConfigGenerationCandidateState generation_copy;
    SafetyResolvedTimingConstraintsCandidate timing_copy;
    SafetyResolvedTimingIdentityCandidate identity_copy;
    SafetyOutputConfigCandidate output_copy;
    SafetySessionConfigCandidate candidate = {0};

    if (out_candidate == NULL) {
        return SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if ((config_snapshot == NULL) || (generation_state == NULL) ||
        (timing_constraints == NULL) ||
        (expected_timing_identity == NULL) || (output_config == NULL)) {
        (void)memset(out_candidate, 0, sizeof(*out_candidate));
        return SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memcpy(&config_copy, config_snapshot, sizeof(config_copy));
    (void)memcpy(
        &generation_copy,
        generation_state,
        sizeof(generation_copy));
    (void)memcpy(&timing_copy, timing_constraints, sizeof(timing_copy));
    (void)memcpy(
        &identity_copy,
        expected_timing_identity,
        sizeof(identity_copy));
    (void)memcpy(&output_copy, output_config, sizeof(output_copy));
    (void)memset(out_candidate, 0, sizeof(*out_candidate));

    if (!SafetyConfigSnapshot_IsValid(&config_copy)) {
        return SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_CONFIG_INVALID;
    }
    if ((!SafetyConfigGenerationCandidate_IsValid(&generation_copy)) ||
        (generation_copy.eligibility !=
         SAFETY_CONFIG_GENERATION_CANDIDATE_ELIGIBILITY_ELIGIBLE) ||
        (generation_copy.maintenance_locked != 0U)) {
        return SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_GENERATION_INVALID;
    }
    if ((generation_copy.last_ordinary_generation !=
         config_copy.source_param_generation) ||
        (generation_copy.last_persisted_crc32 !=
         config_copy.source_param_crc)) {
        return
            SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_GENERATION_SOURCE_MISMATCH;
    }
    if (!SafetyResolvedTimingConstraintsCandidate_IsValidForIdentity(
            &timing_copy,
            &identity_copy)) {
        return SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_TIMING_OR_IDENTITY_INVALID;
    }
    if (config_copy.config_crc32c != identity_copy.config_crc32c) {
        return SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_CONFIG_IDENTITY_MISMATCH;
    }
    /* 输出配置必须来自同一次已提交参数；不能用新测量参数配旧报警阈值。 */
    if (!SafetyOutputConfigCandidate_IsValidForMeasurement(&output_copy, &config_copy)) {
        return SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_OUTPUT_CONFIG_INVALID;
    }

    candidate.schema_version = SAFETY_SESSION_CONFIG_CANDIDATE_SCHEMA_VERSION;
    candidate.struct_size = SAFETY_SESSION_CONFIG_CANDIDATE_STRUCT_SIZE;
    candidate.safety_config_generation = generation_copy.safety_generation;
    (void)memcpy(
        &candidate.config_snapshot,
        &config_copy,
        sizeof(candidate.config_snapshot));
    (void)memcpy(
        &candidate.resolved_timing_constraints,
        &timing_copy,
        sizeof(candidate.resolved_timing_constraints));
    candidate.output_config = output_copy;
    if (SafetyFixedFrequencyConfigProjection_Build(
            &config_copy,
            &candidate.fixed_frequency) !=
        SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_OK) {
        return SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_PROJECTION_INVALID;
    }

    candidate.session_config_crc32c =
        SafetySessionConfigCandidate_CalculateCrc(&candidate);
    candidate.session_config_crc32c_inverse =
        ~candidate.session_config_crc32c;
    (void)memcpy(out_candidate, &candidate, sizeof(*out_candidate));
    return SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_OK;
}

/*
 * 函数用途：复核会话配置候选的嵌套封印、身份关系、机械投影和外层封印。
 * 调用场景：主机复制、重放和损坏注入验证。
 * 关键约束：全部检查只使用局部副本；不查询任何可变全局来源。
 */
bool SafetySessionConfigCandidate_IsValidForIdentity(
    const SafetySessionConfigCandidate *candidate,
    const SafetyResolvedTimingIdentityCandidate *expected_timing_identity)
{
    SafetySessionConfigCandidate candidate_copy;
    SafetyResolvedTimingIdentityCandidate identity_copy;
    SafetyFixedFrequencyConfig expected_fixed_frequency;

    if ((candidate == NULL) || (expected_timing_identity == NULL)) {
        return false;
    }

    (void)memcpy(&candidate_copy, candidate, sizeof(candidate_copy));
    (void)memcpy(
        &identity_copy,
        expected_timing_identity,
        sizeof(identity_copy));
    if ((candidate_copy.schema_version !=
         SAFETY_SESSION_CONFIG_CANDIDATE_SCHEMA_VERSION) ||
        (candidate_copy.struct_size !=
         SAFETY_SESSION_CONFIG_CANDIDATE_STRUCT_SIZE) ||
        (candidate_copy.safety_config_generation == 0U) ||
        (candidate_copy.safety_config_generation == UINT32_MAX) ||
        (candidate_copy.session_config_crc32c_inverse !=
         (~candidate_copy.session_config_crc32c)) ||
        (!SafetyConfigSnapshot_IsValid(&candidate_copy.config_snapshot)) ||
        (!SafetyOutputConfigCandidate_IsValidForMeasurement(
            &candidate_copy.output_config, &candidate_copy.config_snapshot)) ||
        (!SafetyResolvedTimingConstraintsCandidate_IsValidForIdentity(
            &candidate_copy.resolved_timing_constraints,
            &identity_copy)) ||
        (candidate_copy.config_snapshot.config_crc32c !=
         identity_copy.config_crc32c)) {
        return false;
    }

    if (SafetyFixedFrequencyConfigProjection_Build(
            &candidate_copy.config_snapshot,
            &expected_fixed_frequency) !=
        SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_OK) {
        return false;
    }
    if (!SafetySessionConfigCandidate_FixedFrequencyMatches(
            &candidate_copy.fixed_frequency,
            &expected_fixed_frequency)) {
        return false;
    }

    return candidate_copy.session_config_crc32c ==
           SafetySessionConfigCandidate_CalculateCrc(&candidate_copy);
}
