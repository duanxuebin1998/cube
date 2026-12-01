/*
 * 模块职责：从唯一完整参数源冻结输出值，拒绝跨代次、未提交和不可表示的数据。
 * 实现边界：阈值位模式只用整数解码；不依赖普通输出服务、浮点库或硬件。
 * 集成边界：候选值算法，尚不接入参数 finalizer、产品命令或物理输出。
 */
#include "safety_output_config_candidate.h"
#include "../../../Services/Safety/Internal/safety_value_helpers.h"
#include "../../../Services/Safety/Internal/safety_relay_config_values.h"
#include "Core/sensor_safe_crc32c.h"

#include <limits.h>
#include <stddef.h>
#include <string.h>

/* 持久参数的工作模式编码；工程候选只消费提交快照。 */
#define SAFETY_OUTPUT_CONFIG_CANDIDATE_AO_MODE_SAFETY 3U
#define SAFETY_OUTPUT_CONFIG_CANDIDATE_RELAY_MODE_DISABLED 0U
#define SAFETY_OUTPUT_CONFIG_CANDIDATE_RELAY_MODE_SIL     2U

/* 外层七词及 AO 十三原字段、四路冻结配置各六词，包含独立域标签。 */
#define SAFETY_OUTPUT_CONFIG_VALUE_WORD_COUNT \
    (20UL + (6UL * SAFETY_OUTPUT_CONFIG_CANDIDATE_RELAY_COUNT))

_Static_assert(CHAR_BIT == 8, "output config requires eight-bit bytes");
_Static_assert(sizeof(SafetyConfigCommitHealth) == 16UL,
               "output commit health layout changed");
_Static_assert(sizeof(SafetyRelayConfigSourceValues) == 52UL,
               "relay source must contain all thirteen original fields");
_Static_assert(SAFETY_OUTPUT_CONFIG_CANDIDATE_RELAY_COUNT ==
                   SAFETY_CONFIG_OUTPUT_RELAY_COUNT,
               "complete source must preserve all four relays");
_Static_assert(sizeof(SafetyOutputConfigCandidate) ==
                   SAFETY_OUTPUT_CONFIG_CANDIDATE_STRUCT_SIZE,
               "output config layout changed");

/*
 * 函数用途：用对象内字符地址的相等比较识别完整或部分重叠。
 * 调用场景：Build 首次读取或清空对象前；调用方保证两个地址均非空。
 * 关键约束：固定对象大小限制循环，不读取内容，不比较无关指针的大小。
 */
static bool SafetyOutputConfigCandidate_Overlap(
    const unsigned char *first,
    size_t first_size,
    const unsigned char *second,
    size_t second_size)
{
    size_t index;
    bool overlap = false;

    for (index = 0U; index < first_size; ++index) {
        if (&first[index] == second) {
            overlap = true;
        }
    }
    for (index = 0U; index < second_size; ++index) {
        if (&second[index] == first) {
            overlap = true;
        }
    }
    return overlap;
}

/*
 * 函数用途：封印整数输出快照及其测量配置身份。
 * 调用场景：构造成功前和每次复核；指针已经检查，字段均已初始化。
 * 关键约束：SOCP 域标签、版本和长度一并封印，CRC 两字段不参与自身计算。
 */
static uint32_t SafetyOutputConfigCandidate_ContentCrc(
    const SafetyOutputConfigCandidate *config)
{
    uint8_t bytes[SAFETY_OUTPUT_CONFIG_VALUE_WORD_COUNT * 4UL];
    size_t offset = 0U;
    size_t channel;

    SafetyValue_AppendU32Le(bytes, &offset, 0x50434F53UL);
    SafetyValue_AppendU32Le(bytes, &offset, config->schema_version);
    SafetyValue_AppendU32Le(bytes, &offset, config->struct_size);
    SafetyValue_AppendU32Le(bytes, &offset, config->source_param_generation);
    SafetyValue_AppendU32Le(bytes, &offset, config->source_param_crc);
    SafetyValue_AppendU32Le(bytes, &offset, config->measurement_config_crc32c);
    SafetyValue_AppendU32Le(bytes, &offset, (uint32_t)config->ao_participation);
    SafetyValue_AppendU32Le(bytes, &offset, config->ao.work_mode);
    SafetyValue_AppendU32Le(bytes, &offset, config->ao.current_mode);
    SafetyValue_AppendU32Le(bytes, &offset, config->ao.output_source);
    SafetyValue_AppendU32Le(bytes, &offset, (uint32_t)config->ao.current_correction_mA_x1000);
    SafetyValue_AppendU32Le(bytes, &offset, config->ao.fixed_current_mA_x100);
    SafetyValue_AppendU32Le(bytes, &offset, (uint32_t)config->ao.range_0_01mm);
    SafetyValue_AppendU32Le(bytes, &offset, (uint32_t)config->ao.range_100_01mm);
    SafetyValue_AppendU32Le(bytes, &offset, config->ao.damping_x10_s);
    SafetyValue_AppendU32Le(bytes, &offset, config->ao.fault_mode);
    SafetyValue_AppendU32Le(bytes, &offset, config->ao.fault_current_mA_x100);
    SafetyValue_AppendU32Le(bytes, &offset, config->ao.error_level);
    SafetyValue_AppendU32Le(bytes, &offset, config->ao.power_on_current_mA_x100);
    SafetyValue_AppendU32Le(bytes, &offset, config->ao.simulation_current_mA_x100);
    for (channel = 0U; channel < SAFETY_OUTPUT_CONFIG_CANDIDATE_RELAY_COUNT; ++channel) {
        const SafetyOutputRelayConfigCandidate *relay = &config->relay[channel];

        SafetyValue_AppendU32Le(bytes, &offset, relay->digital_source);
        SafetyValue_AppendU32Le(bytes, &offset, (uint32_t)relay->hh_threshold_01mm);
        SafetyValue_AppendU32Le(bytes, &offset, (uint32_t)relay->h_threshold_01mm);
        SafetyValue_AppendU32Le(bytes, &offset, (uint32_t)relay->l_threshold_01mm);
        SafetyValue_AppendU32Le(bytes, &offset, (uint32_t)relay->ll_threshold_01mm);
        SafetyValue_AppendU32Le(bytes, &offset, relay->hysteresis_01mm);
    }
    return SensorSafeCrc32c_Calculate(bytes, offset);
}

/*
 * 函数用途：比较两个已经确认有限的 binary32 阈值，保留量化前的顺序。
 * 调用场景：四级阈值转换成功后；防止倒序的小差值因四舍五入而被掩盖。
 * 关键约束：正负零相等；负数的位模式顺序与数值顺序相反。
 */
static bool SafetyOutputConfigCandidate_LessOrEqual(uint32_t first, uint32_t second)
{
    const bool first_negative = (first & 0x80000000UL) != 0U;
    const bool second_negative = (second & 0x80000000UL) != 0U;
    bool ordered;

    if (((first | second) & 0x7FFFFFFFUL) == 0U) {
        ordered = true;
    } else if (first_negative != second_negative) {
        ordered = first_negative;
    } else {
        ordered = first_negative ? (first >= second) : (first <= second);
    }
    return ordered;
}

/*
 * 函数用途：校验参与安全测量的一路安全输出，返回首个不兼容字段。
 * 调用场景：入口冻结前，显式禁用通道由调用方跳过。
 * 关键约束：参与通道须为安全输出，并满足安全界位来源和报警参数约束。
 */
static SafetyOutputConfigCandidateField SafetyOutputConfigCandidate_CheckRelay(
    const SafetyRelayConfigSourceValues *input)
{
    SafetyOutputConfigCandidateField field = SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_NONE;

    if (input->operating_mode != SAFETY_OUTPUT_CONFIG_CANDIDATE_RELAY_MODE_SIL) {
        field = SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_WORK_MODE;
    } else if (input->alarm_source != SAFETY_OUTPUT_CONFIG_CANDIDATE_RELAY_SOURCE_INTERFACE) {
        field = SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_SOURCE;
    } else if (input->contact_type != 1U) {
        field = SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_CONTACT;
    } else if (input->alarm_mode != 1U) {
        field = SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_ALARM_MODE;
    } else if ((input->digital_source == 0U) || (input->digital_source > 7U)) {
        field = SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_DIGITAL;
    } else if (input->error_value != 5U) {
        field = SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_ERROR_VALUE;
    } else if (input->damping_factor != 0U) {
        field = SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_DAMPING;
    } else if (input->clear_alarm != 0U) {
        field = SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_CLEAR;
    } else {
        /* 仅配置兼容；物理触点、故障优先级和权限由后续受控端口确认。 */
    }
    return field;
}

/*
 * 函数用途：转换一条通道的阈值和回差，保留普通参数的舍入规则。
 * 调用场景：配置选项兼容后；失败仅污染局部候选，不发布半份快照。
 * 关键约束：拒绝非有限数、负回差、越界和原始阈值倒序，不归零或饱和纠错。
 */
static SafetyOutputConfigCandidateField SafetyOutputConfigCandidate_ConvertRelay(
    const SafetyRelayConfigSourceValues *input,
    SafetyOutputRelayConfigCandidate *output)
{
    SafetyOutputConfigCandidateField field = SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_NONE;
    int32_t hysteresis = 0;

    output->digital_source = input->digital_source;
    if (!SafetyRelayConfigValues_ToTenths(input->HH_alarm_value, &output->hh_threshold_01mm)) {
        field = SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_HH;
    } else if (!SafetyRelayConfigValues_ToTenths(input->H_alarm_value, &output->h_threshold_01mm)) {
        field = SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_H;
    } else if (!SafetyRelayConfigValues_ToTenths(input->L_alarm_value, &output->l_threshold_01mm)) {
        field = SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_L;
    } else if (!SafetyRelayConfigValues_ToTenths(input->LL_alarm_value, &output->ll_threshold_01mm)) {
        field = SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_LL;
    } else if ((((input->alarm_hysteresis & 0x80000000UL) != 0U) &&
                ((input->alarm_hysteresis & 0x7FFFFFFFUL) != 0U)) ||
               !SafetyRelayConfigValues_ToTenths(input->alarm_hysteresis, &hysteresis)) {
        field = SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_HYSTERESIS;
    } else if (!SafetyOutputConfigCandidate_LessOrEqual(input->H_alarm_value, input->HH_alarm_value) ||
               !SafetyOutputConfigCandidate_LessOrEqual(input->L_alarm_value, input->H_alarm_value) ||
               !SafetyOutputConfigCandidate_LessOrEqual(input->LL_alarm_value, input->L_alarm_value)) {
        field = SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_THRESHOLD_ORDER;
    } else {
        output->hysteresis_01mm = (uint32_t)hysteresis;
    }
    return field;
}

/*
 * 函数用途：按原工作模式显式映射参与状态，并检查已确认的 AO 参数约束。
 * 调用场景：完整来源验收后的冻结，以及冻结对象的消费前复核。
 * 关键约束：关闭只跳过 AO 专属字段；修正、阻尼和校准限值仍由 Q01 验证。
 */
static SafetyOutputConfigCandidateField SafetyOutputConfigCandidate_CheckAo(
    const SafetyAoConfigSourceValues *ao, uint32_t tank_height_01mm,
    SafetyAoParticipation *participation)
{
    SafetyOutputConfigCandidateField field = SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_NONE;

    *participation = SAFETY_AO_PARTICIPATION_UNKNOWN;
    if (ao->work_mode == 0U) {
        *participation = SAFETY_AO_PARTICIPATION_DISABLED;
    } else if (ao->work_mode == SAFETY_OUTPUT_CONFIG_CANDIDATE_AO_MODE_SAFETY) {
        *participation = SAFETY_AO_PARTICIPATION_ENABLED;
        if (ao->current_mode != 2U) {
            field = SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_CURRENT_MODE;
        } else if (ao->output_source != 3U) {
            field = SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_SOURCE;
        } else if (ao->fault_mode != 0U) {
            field = SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_FAULT_MODE;
        } else if (ao->power_on_current_mA_x100 != 2200U) {
            field = SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_INITIAL_CURRENT;
        } else if (ao->fault_current_mA_x100 != 2200U) {
            field = SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_FAULT_CURRENT;
        } else if ((ao->range_0_01mm < 0) || (ao->range_100_01mm < 0) ||
                   ((uint32_t)ao->range_0_01mm > tank_height_01mm) ||
                   ((uint32_t)ao->range_100_01mm > tank_height_01mm) ||
                   (ao->range_0_01mm == ao->range_100_01mm)) {
            field = SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_RANGE;
        } else {
            /* 仅已确认的基础参数兼容，不表示 Q01 或实际仿真/硬件资格通过。 */
        }
    } else {
        field = SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_WORK_MODE;
    }
    return field;
}

/*
 * 函数用途：检查 AO 业务值和四条继电器原配置，返回具体通道及字段。
 * 调用场景：身份与源完整性通过之后；同一次失败只返回确定的首个原因。
 * 关键约束：仅显式关闭的输出免除专属参数检查；公共身份检查保持有效。
 */
static SafetyOutputConfigCandidateResult SafetyOutputConfigCandidate_ConvertValues(
    const SafetyConfigSourceSnapshot *source,
    const SafetyConfigSnapshot *measurement,
    SafetyOutputConfigCandidate *candidate)
{
    SafetyOutputConfigCandidateResult result = {
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_VALUE_INVALID, 0U,
        SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_NONE
    };
    size_t channel;

    result.field = SafetyOutputConfigCandidate_CheckAo(
        &source->output.ao, source->tank_height_01mm, &candidate->ao_participation);
    if (result.field != SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_NONE) {
        result.code = (result.field == SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_RANGE) ?
            SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_VALUE_INVALID :
            SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_AO_INCOMPATIBLE;
    } else {
        candidate->ao = source->output.ao;
        result.code = SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK;
        for (channel = 0U;
             (result.code == SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK) &&
             (channel < SAFETY_OUTPUT_CONFIG_CANDIDATE_RELAY_COUNT);
             ++channel) {
            const SafetyRelayConfigSourceValues *input = &source->output.relay[channel];

            if (input->operating_mode == SAFETY_OUTPUT_CONFIG_CANDIDATE_RELAY_MODE_DISABLED) {
                candidate->relay[channel].digital_source = SAFETY_RELAY_OUTPUT_SOURCE_DISABLED;
                continue;
            }
            result.field = SafetyOutputConfigCandidate_CheckRelay(input);
            if (result.field != SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_NONE) {
                result.code = SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_RELAY_INCOMPATIBLE;
            } else {
                result.field = SafetyOutputConfigCandidate_ConvertRelay(input, &candidate->relay[channel]);
                if (result.field == SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_NONE) {
                    const uint32_t level = SafetyRelayConfigValues_Unreachable(
                        &candidate->relay[channel], measurement->position_min_01mm,
                        measurement->position_max_01mm);

                    switch (level) {
                    case SAFETY_RELAY_OUTPUT_HH_MASK:
                        result.field = SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_HH;
                        break;
                    case SAFETY_RELAY_OUTPUT_H_MASK:
                        result.field = SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_H;
                        break;
                    case SAFETY_RELAY_OUTPUT_L_MASK:
                        result.field = SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_L;
                        break;
                    case SAFETY_RELAY_OUTPUT_LL_MASK:
                        result.field = SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_LL;
                        break;
                    default:
                        break;
                    }
                }
                if (result.field != SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_NONE) {
                    result.code = SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_VALUE_INVALID;
                }
            }
            if (result.code != SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK) {
                result.relay_channel = (uint32_t)channel + 1U;
            }
        }
    }
    return result;
}

/*
 * 函数用途：保留完整来源构造的健康优先错误类别，不重复实现提交或 CRC 校验。
 * 调用场景：唯一真实测量构造返回后，映射为输出准备结果。
 * 关键约束：仅纯值分类；未知码失败关闭，不生成可使用的输出配置。
 */
static SafetyOutputConfigCandidateCode SafetyOutputConfigCandidate_MapSourceResult(
    SafetyConfigSnapshotResult source_result)
{
    SafetyOutputConfigCandidateCode code = SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_SOURCE_INTEGRITY;

    switch (source_result) {
        case SAFETY_CONFIG_SNAPSHOT_RESULT_OK:
            code = SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK;
            break;
        case SAFETY_CONFIG_SNAPSHOT_RESULT_INVALID_ARGUMENT:
            code = SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_INVALID_ARGUMENT;
            break;
        case SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_NOT_COMMITTED:
        case SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_REDUNDANCY_DEGRADED:
            code = SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_NOT_COMMITTED;
            break;
        case SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_RANGE_ERROR:
            code = SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_VALUE_INVALID;
            break;
        case SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_CHANGED:
            code = SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_CONFIG_MISMATCH;
            break;
        case SAFETY_CONFIG_SNAPSHOT_RESULT_INTEGRITY_ERROR:
        case SAFETY_CONFIG_SNAPSHOT_RESULT_SOURCE_STATE_ERROR:
        default:
            break;
    }
    return code;
}

/*
 * 函数用途：完成输出参数的来源校验、测量身份绑定、整数转换和一次性发布。
 * 调用场景：安全进入前纯值准备；不访问全局参数、FRAM、端口或产品运行态。
 * 关键约束：先检查别名，再清空独立输出；失败值绝不能作为物理输出命令。
 */
SafetyOutputConfigCandidateResult SafetyOutputConfigCandidate_Build(
    const SafetyConfigSourceSnapshot *source,
    const SafetyConfigSnapshot *measurement_config,
    SafetyOutputConfigCandidate *out_config)
{
    SafetyOutputConfigCandidateResult result = {
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_INVALID_ARGUMENT, 0U,
        SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_NONE
    };
    bool output_overlap = false;

    if ((source != NULL) && (out_config != NULL)) {
        output_overlap = SafetyOutputConfigCandidate_Overlap(
            (const unsigned char *)source, sizeof(*source),
            (const unsigned char *)out_config, sizeof(*out_config));
    }
    if ((measurement_config != NULL) && (out_config != NULL)) {
        output_overlap = SafetyOutputConfigCandidate_Overlap(
            (const unsigned char *)measurement_config, sizeof(*measurement_config),
            (const unsigned char *)out_config, sizeof(*out_config)) || output_overlap;
    }
    if ((out_config != NULL) && !output_overlap) {
        const SafetyOutputConfigCandidate zero = {0};

        *out_config = zero;
        if ((source != NULL) && (measurement_config != NULL)) {
            const SafetyConfigSourceSnapshot source_copy = *source;
            const SafetyConfigSnapshot measurement_copy = *measurement_config;
            SafetyConfigSnapshot rebuilt;

            /* 从同一局部完整源重建测量，防止相同代次/摘要掩盖不同测量原值。 */
            result.code = SafetyOutputConfigCandidate_MapSourceResult(
                SafetyConfigSnapshot_Build(&source_copy, &rebuilt));
            if (result.code != SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK) {
                /* 健康、完整性或范围失败保留真实构造的分类，独立输出已经全零。 */
            } else if ((source_copy.commit.requested_generation == 0U) ||
                       (source_copy.commit.requested_generation == UINT32_MAX)) {
                result.code = SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_NOT_COMMITTED;
            } else if (memcmp(&rebuilt, &measurement_copy, sizeof(rebuilt)) != 0) {
                result.code = SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_CONFIG_MISMATCH;
            } else {
                SafetyOutputConfigCandidate candidate = {0};

                result = SafetyOutputConfigCandidate_ConvertValues(&source_copy, &rebuilt, &candidate);
                if (result.code == SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK) {
                    candidate.schema_version = SAFETY_OUTPUT_CONFIG_CANDIDATE_SCHEMA_VERSION;
                    candidate.struct_size = SAFETY_OUTPUT_CONFIG_CANDIDATE_STRUCT_SIZE;
                    candidate.source_param_generation = rebuilt.source_param_generation;
                    candidate.source_param_crc = rebuilt.source_param_crc;
                    candidate.measurement_config_crc32c = rebuilt.config_crc32c;
                    candidate.content_crc32c = SafetyOutputConfigCandidate_ContentCrc(&candidate);
                    candidate.content_crc32c_inverse = ~candidate.content_crc32c;
                    *out_config = candidate;
                }
            }
        }
    }
    return result;
}

/*
 * 函数用途：防止冻结输出配置被替换、损坏或跨测量配置重用。
 * 调用场景：候选协调层每次消费输出值前；仅给出值对象是否自洽的结论。
 * 关键约束：组合和回差仍复核合法范围；普通初始电流不进入安全配置。
 */
bool SafetyOutputConfigCandidate_IsValidForMeasurement(
    const SafetyOutputConfigCandidate *config,
    const SafetyConfigSnapshot *measurement_config)
{
    bool valid = false;

    if ((config != NULL) && (measurement_config != NULL)) {
        size_t channel;
        SafetyAoParticipation expected_participation;
        const SafetyOutputConfigCandidateField ao_field =
            SafetyOutputConfigCandidate_CheckAo(&config->ao,
                measurement_config->position_max_01mm + SAFETY_CONFIG_POSITION_TOP_GUARD_01MM,
                &expected_participation);

        valid = SafetyConfigSnapshot_IsValid(measurement_config) &&
            (config->schema_version == SAFETY_OUTPUT_CONFIG_CANDIDATE_SCHEMA_VERSION) &&
            (config->struct_size == SAFETY_OUTPUT_CONFIG_CANDIDATE_STRUCT_SIZE) &&
            (config->source_param_generation == measurement_config->source_param_generation) &&
            (config->source_param_crc == measurement_config->source_param_crc) &&
            (config->measurement_config_crc32c == measurement_config->config_crc32c) &&
            (ao_field == SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_NONE) &&
            (config->ao_participation == expected_participation) &&
            (config->content_crc32c_inverse == ~config->content_crc32c) &&
            (config->content_crc32c == SafetyOutputConfigCandidate_ContentCrc(config));
        for (channel = 0U;
             valid && (channel < SAFETY_OUTPUT_CONFIG_CANDIDATE_RELAY_COUNT);
             ++channel) {
            const SafetyOutputRelayConfigCandidate *relay = &config->relay[channel];

            if (relay->digital_source == SAFETY_RELAY_OUTPUT_SOURCE_DISABLED) {
                valid = (relay->hh_threshold_01mm == 0) && (relay->h_threshold_01mm == 0) &&
                    (relay->l_threshold_01mm == 0) && (relay->ll_threshold_01mm == 0) &&
                    (relay->hysteresis_01mm == 0U);
                continue;
            }
            valid = (relay->digital_source >= 1U) && (relay->digital_source <= 7U) &&
                (relay->hysteresis_01mm <= (uint32_t)INT32_MAX) &&
                (relay->hh_threshold_01mm >= relay->h_threshold_01mm) &&
                (relay->h_threshold_01mm >= relay->l_threshold_01mm) &&
                (relay->l_threshold_01mm >= relay->ll_threshold_01mm) &&
                (SafetyRelayConfigValues_Unreachable(relay, measurement_config->position_min_01mm,
                    measurement_config->position_max_01mm) == 0U);
        }
    }
    return valid;
}
