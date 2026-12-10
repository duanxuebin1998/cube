/*
 * 模块职责：实现安全位置坐标的 host-only 不可变纯值合同并复用产品整数换算。
 * 数据边界：只消费调用方提供的固定值对象，不访问参数、位置端口、FRAM 或硬件。
 * 权限边界：CRC32C 只检测随机损坏，不签发 authority、receipt、运动许可或结果发布许可。
 */
#include "safety_position_coordinate_candidate.h"
#include "../../../Services/Safety/Internal/Core/safety_value_helpers_internal.h"

#include "Core/sensor_safe_crc32c.h"
#include "safety_position_coordinate.h"

#include <stddef.h>
#include <string.h>

/* SPC1 和 SPV1 分别冻结合同与结果的规范化小端 CRC 输入长度。 */
#define SAFETY_POSITION_COORDINATE_CANDIDATE_CONTRACT_CRC_BYTE_COUNT 100UL
#define SAFETY_POSITION_COORDINATE_CANDIDATE_VALUE_CRC_BYTE_COUNT 76UL

_Static_assert(
    SAFETY_POSITION_COORDINATE_CANDIDATE_COUNT_MODE_ENCODER == 0,
    "position coordinate encoder mode encoding changed");
_Static_assert(
    SAFETY_POSITION_COORDINATE_CANDIDATE_COUNT_MODE_MOTOR == 1,
    "position coordinate motor mode encoding changed");
_Static_assert(
    SAFETY_POSITION_COORDINATE_CANDIDATE_POLARITY_OPPOSITE == -1,
    "position coordinate opposite polarity encoding changed");
_Static_assert(
    SAFETY_POSITION_COORDINATE_CANDIDATE_POLARITY_SAME == 1,
    "position coordinate same polarity encoding changed");
_Static_assert(
    SAFETY_POSITION_COORDINATE_CANDIDATE_ROUND_NEAREST_TIES_AWAY == 0,
    "position coordinate rounding encoding changed");
_Static_assert(
    sizeof(SafetyPositionCoordinateCandidateDefinition) ==
        SAFETY_POSITION_COORDINATE_CANDIDATE_DEFINITION_SIZE,
    "position coordinate definition layout changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateDefinition,
             position_source_identity) == 0UL,
    "position coordinate source identity offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateDefinition,
             engineering_origin) == 8UL,
    "position coordinate origin offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateDefinition,
             engineering_min) == 16UL,
    "position coordinate engineering minimum offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateDefinition,
             engineering_max) == 24UL,
    "position coordinate engineering maximum offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateDefinition,
             coordinate_contract_id) == 32UL,
    "position coordinate contract ID offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateDefinition,
             coordinate_contract_generation) == 36UL,
    "position coordinate contract generation offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateDefinition,
             engineering_unit_contract_id) == 40UL,
    "position coordinate unit ID offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateDefinition,
             position_count_mode) == 44UL,
    "position coordinate count mode offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateDefinition,
             position_source_auto_switch) == 48UL,
    "position coordinate auto switch offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateDefinition,
             raw_baseline_receipt_tag) == 52UL,
    "position coordinate baseline receipt offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateDefinition,
             raw_baseline_count) == 56UL,
    "position coordinate raw baseline offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateDefinition, polarity) == 60UL,
    "position coordinate polarity offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateDefinition,
             scale_numerator) == 64UL,
    "position coordinate scale numerator offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateDefinition,
             scale_denominator) == 68UL,
    "position coordinate scale denominator offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateDefinition,
             raw_min_count) == 72UL,
    "position coordinate raw minimum offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateDefinition,
             raw_max_count) == 76UL,
    "position coordinate raw maximum offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateDefinition,
             rounding_rule) == 80UL,
    "position coordinate rounding offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateDefinition,
             reserved_zero) == 84UL,
    "position coordinate definition reserved offset changed");

_Static_assert(sizeof(SafetyPositionCoordinateCandidate) ==
                   SAFETY_POSITION_COORDINATE_CANDIDATE_CONTRACT_SIZE,
               "position coordinate contract layout changed");
_Static_assert(offsetof(SafetyPositionCoordinateCandidate, schema_version) ==
                   0UL,
               "position coordinate schema offset changed");
_Static_assert(offsetof(SafetyPositionCoordinateCandidate, struct_size) ==
                   4UL,
               "position coordinate size offset changed");
_Static_assert(offsetof(SafetyPositionCoordinateCandidate, contract_crc32c) ==
                   8UL,
               "position coordinate CRC offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidate, contract_crc32c_inverse) ==
        12UL,
    "position coordinate inverse offset changed");
_Static_assert(offsetof(SafetyPositionCoordinateCandidate, definition) ==
                   16UL,
               "position coordinate definition offset changed");

_Static_assert(sizeof(SafetyPositionCoordinateCandidateRawSample) ==
                   SAFETY_POSITION_COORDINATE_CANDIDATE_RAW_SAMPLE_SIZE,
               "position coordinate raw sample layout changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateRawSample,
             position_source_identity) == 0UL,
    "position coordinate sample source offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateRawSample,
             coordinate_contract_id) == 8UL,
    "position coordinate sample contract ID offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateRawSample,
             coordinate_contract_generation) == 12UL,
    "position coordinate sample contract generation offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateRawSample,
             position_count_mode) == 16UL,
    "position coordinate sample count mode offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateRawSample,
             position_generation) == 20UL,
    "position coordinate sample generation offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateRawSample,
             position_value_receipt_tag) == 24UL,
    "position coordinate sample receipt offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateRawSample,
             raw_baseline_receipt_tag) == 28UL,
    "position coordinate sample baseline receipt offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateRawSample,
             position_raw_count) == 32UL,
    "position coordinate sample raw offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateRawSample, reserved_zero) ==
        36UL,
    "position coordinate sample reserved offset changed");

_Static_assert(sizeof(SafetyPositionCoordinateCandidateValue) ==
                   SAFETY_POSITION_COORDINATE_CANDIDATE_VALUE_SIZE,
               "position coordinate value layout changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateValue, schema_version) == 0UL,
    "position coordinate value schema offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateValue, struct_size) == 4UL,
    "position coordinate value size offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateValue, value_crc32c) == 8UL,
    "position coordinate value CRC offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateValue, value_crc32c_inverse) ==
        12UL,
    "position coordinate value inverse offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateValue,
             position_source_identity) == 16UL,
    "position coordinate value source offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateValue, engineering_value) ==
        24UL,
    "position coordinate engineering value offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateValue,
             coordinate_contract_id) == 32UL,
    "position coordinate value contract ID offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateValue,
             coordinate_contract_generation) == 36UL,
    "position coordinate value contract generation offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateValue,
             coordinate_contract_crc32c) == 40UL,
    "position coordinate value contract CRC offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateValue,
             engineering_unit_contract_id) == 44UL,
    "position coordinate value unit offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateValue, position_count_mode) ==
        48UL,
    "position coordinate value count mode offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateValue, position_generation) ==
        52UL,
    "position coordinate value generation offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateValue,
             position_value_receipt_tag) == 56UL,
    "position coordinate value receipt offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateValue,
             raw_baseline_receipt_tag) == 60UL,
    "position coordinate value baseline receipt offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateValue, position_raw_count) ==
        64UL,
    "position coordinate value raw offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateValue, rounding_rule) == 68UL,
    "position coordinate value rounding offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateValue, reserved_zero_a) ==
        72UL,
    "position coordinate value reserved A offset changed");
_Static_assert(
    offsetof(SafetyPositionCoordinateCandidateValue, reserved_zero_b) ==
        76UL,
    "position coordinate value reserved B offset changed");

/* 比较两个完整对象表示是否存在任意字节重叠，不读取对象内容。 */
static bool SafetyPositionCoordinateCandidate_ObjectsOverlap(
    const unsigned char *left_object,
    size_t left_size,
    const unsigned char *right_object,
    size_t right_size)
{
    size_t left_index;
    size_t right_index;

    for (left_index = 0U; left_index < left_size; left_index++) {
        for (right_index = 0U; right_index < right_size; right_index++) {
            if (&left_object[left_index] == &right_object[right_index]) {
                return true;
            }
        }
    }
    return false;
}

/* 检查一般 32 位身份是否避开未建立值和全 1 保留值。 */
static bool SafetyPositionCoordinateCandidate_IsLiveU32(uint32_t value)
{
    return (value != 0U) && (value != UINT32_MAX);
}

/* 检查 generation 是否同时避开终止值和全 1 保留值。 */
static bool SafetyPositionCoordinateCandidate_IsLiveGeneration(
    uint32_t value)
{
    return SafetyPositionCoordinateCandidate_IsLiveU32(value) &&
           (value !=
            SAFETY_POSITION_COORDINATE_CANDIDATE_GENERATION_TERMINAL);
}

/* 检查 64 位位置源身份是否避开未建立值和全 1 保留值。 */
static bool SafetyPositionCoordinateCandidate_IsLiveU64(uint64_t value)
{
    return (value != UINT64_C(0)) && (value != UINT64_MAX);
}

/* 检查计数模式是否属于当前两种冻结编码。 */
static bool SafetyPositionCoordinateCandidate_CountModeIsValid(
    uint32_t count_mode)
{
    return (count_mode ==
            (uint32_t)
                SAFETY_POSITION_COORDINATE_CANDIDATE_COUNT_MODE_ENCODER) ||
           (count_mode ==
            (uint32_t)
                SAFETY_POSITION_COORDINATE_CANDIDATE_COUNT_MODE_MOTOR);
}

/*
 * 把候选合同的最小算术字段投影到产品 Safety 唯一坐标换算实现。
 * 候选层继续负责身份、来源、边界和 CRC，不复制产品换算公式。
 */
static bool SafetyPositionCoordinateCandidate_ConvertArithmetic(
    const SafetyPositionCoordinateCandidateDefinition *definition,
    int32_t raw_count,
    int64_t *engineering_value)
{
    SafetyPositionCoordinateConversion conversion;

    conversion.engineering_origin = definition->engineering_origin;
    conversion.raw_baseline_count = definition->raw_baseline_count;
    conversion.polarity = definition->polarity;
    conversion.scale_numerator = definition->scale_numerator;
    conversion.scale_denominator = definition->scale_denominator;
    conversion.rounding_rule = definition->rounding_rule;

    return SafetyPositionCoordinate_Convert(
               &conversion, raw_count, engineering_value) ==
           SAFETY_POSITION_COORDINATE_RESULT_OK;
}

/* 校验合同定义以及两个 raw 端点的完整可换算性。 */
static SafetyPositionCoordinateCandidateResult
SafetyPositionCoordinateCandidate_ValidateDefinition(
    const SafetyPositionCoordinateCandidateDefinition *definition)
{
    int64_t converted_min;
    int64_t converted_max;

    if ((!SafetyPositionCoordinateCandidate_CountModeIsValid(
             definition->position_count_mode)) ||
        (definition->position_source_auto_switch !=
         SAFETY_POSITION_COORDINATE_CANDIDATE_AUTO_SWITCH_DISABLED)) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_SOURCE_POLICY_INVALID;
    }
    if ((!SafetyPositionCoordinateCandidate_IsLiveU64(
             definition->position_source_identity)) ||
        (!SafetyPositionCoordinateCandidate_IsLiveU32(
             definition->coordinate_contract_id)) ||
        (!SafetyPositionCoordinateCandidate_IsLiveGeneration(
             definition->coordinate_contract_generation)) ||
        (!SafetyPositionCoordinateCandidate_IsLiveU32(
             definition->engineering_unit_contract_id))) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_IDENTITY_INVALID;
    }
    if ((!SafetyPositionCoordinateCandidate_IsLiveU32(
             definition->raw_baseline_receipt_tag)) ||
        (definition->raw_baseline_count < definition->raw_min_count) ||
        (definition->raw_baseline_count > definition->raw_max_count) ||
        (definition->engineering_origin < definition->engineering_min) ||
        (definition->engineering_origin > definition->engineering_max)) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_BASELINE_INVALID;
    }
    if (((definition->polarity !=
          (int32_t)
              SAFETY_POSITION_COORDINATE_CANDIDATE_POLARITY_OPPOSITE) &&
         (definition->polarity !=
          (int32_t)
              SAFETY_POSITION_COORDINATE_CANDIDATE_POLARITY_SAME)) ||
        (definition->scale_numerator == 0U) ||
        (definition->scale_denominator == 0U) ||
        (definition->rounding_rule !=
         (uint32_t)
             SAFETY_POSITION_COORDINATE_CANDIDATE_ROUND_NEAREST_TIES_AWAY) ||
        (definition->reserved_zero != 0U)) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_CONVERSION_INVALID;
    }
    if ((definition->raw_min_count >= definition->raw_max_count) ||
        (definition->engineering_min >= definition->engineering_max)) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_BOUNDS_INVALID;
    }
    if ((!SafetyPositionCoordinateCandidate_ConvertArithmetic(
             definition, definition->raw_min_count, &converted_min)) ||
        (!SafetyPositionCoordinateCandidate_ConvertArithmetic(
             definition, definition->raw_max_count, &converted_max))) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_ARITHMETIC_OVERFLOW;
    }
    if ((converted_min < definition->engineering_min) ||
        (converted_min > definition->engineering_max) ||
        (converted_max < definition->engineering_min) ||
        (converted_max > definition->engineering_max)) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_ENGINEERING_OUT_OF_RANGE;
    }
    if (((definition->polarity ==
          (int32_t)SAFETY_POSITION_COORDINATE_CANDIDATE_POLARITY_SAME) &&
         (converted_min >= converted_max)) ||
        ((definition->polarity ==
          (int32_t)
              SAFETY_POSITION_COORDINATE_CANDIDATE_POLARITY_OPPOSITE) &&
         (converted_min <= converted_max))) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_CONVERSION_INVALID;
    }

    return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK;
}

/* 按 SPC1 域和固定逻辑字段顺序计算合同 CRC32C。 */
static uint32_t SafetyPositionCoordinateCandidate_CalculateContractCrcValue(
    const SafetyPositionCoordinateCandidate *contract)
{
    uint8_t bytes[
        SAFETY_POSITION_COORDINATE_CANDIDATE_CONTRACT_CRC_BYTE_COUNT];
    size_t offset = 0U;
    const SafetyPositionCoordinateCandidateDefinition *definition =
        &contract->definition;

    bytes[offset] = (uint8_t)'S';
    offset++;
    bytes[offset] = (uint8_t)'P';
    offset++;
    bytes[offset] = (uint8_t)'C';
    offset++;
    bytes[offset] = (uint8_t)'1';
    offset++;
    SafetyValue_AppendU32Le(
        bytes, &offset, contract->schema_version);
    SafetyValue_AppendU32Le(
        bytes, &offset, contract->struct_size);
    SafetyValue_AppendU64Le(
        bytes, &offset, definition->position_source_identity);
    SafetyValue_AppendU64Le(
        bytes, &offset, (uint64_t)definition->engineering_origin);
    SafetyValue_AppendU64Le(
        bytes, &offset, (uint64_t)definition->engineering_min);
    SafetyValue_AppendU64Le(
        bytes, &offset, (uint64_t)definition->engineering_max);
    SafetyValue_AppendU32Le(
        bytes, &offset, definition->coordinate_contract_id);
    SafetyValue_AppendU32Le(
        bytes, &offset, definition->coordinate_contract_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, definition->engineering_unit_contract_id);
    SafetyValue_AppendU32Le(
        bytes, &offset, definition->position_count_mode);
    SafetyValue_AppendU32Le(
        bytes, &offset, definition->position_source_auto_switch);
    SafetyValue_AppendU32Le(
        bytes, &offset, definition->raw_baseline_receipt_tag);
    SafetyValue_AppendU32Le(
        bytes, &offset, (uint32_t)definition->raw_baseline_count);
    SafetyValue_AppendU32Le(
        bytes, &offset, (uint32_t)definition->polarity);
    SafetyValue_AppendU32Le(
        bytes, &offset, definition->scale_numerator);
    SafetyValue_AppendU32Le(
        bytes, &offset, definition->scale_denominator);
    SafetyValue_AppendU32Le(
        bytes, &offset, (uint32_t)definition->raw_min_count);
    SafetyValue_AppendU32Le(
        bytes, &offset, (uint32_t)definition->raw_max_count);
    SafetyValue_AppendU32Le(
        bytes, &offset, definition->rounding_rule);
    SafetyValue_AppendU32Le(
        bytes, &offset, definition->reserved_zero);

    return SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
}

/* 按 SPV1 域和固定逻辑字段顺序计算工程值 CRC32C。 */
static uint32_t SafetyPositionCoordinateCandidate_CalculateValueCrcValue(
    const SafetyPositionCoordinateCandidateValue *value)
{
    uint8_t bytes[
        SAFETY_POSITION_COORDINATE_CANDIDATE_VALUE_CRC_BYTE_COUNT];
    size_t offset = 0U;

    bytes[offset] = (uint8_t)'S';
    offset++;
    bytes[offset] = (uint8_t)'P';
    offset++;
    bytes[offset] = (uint8_t)'V';
    offset++;
    bytes[offset] = (uint8_t)'1';
    offset++;
    SafetyValue_AppendU32Le(
        bytes, &offset, value->schema_version);
    SafetyValue_AppendU32Le(
        bytes, &offset, value->struct_size);
    SafetyValue_AppendU64Le(
        bytes, &offset, value->position_source_identity);
    SafetyValue_AppendU64Le(
        bytes, &offset, (uint64_t)value->engineering_value);
    SafetyValue_AppendU32Le(
        bytes, &offset, value->coordinate_contract_id);
    SafetyValue_AppendU32Le(
        bytes, &offset, value->coordinate_contract_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, value->coordinate_contract_crc32c);
    SafetyValue_AppendU32Le(
        bytes, &offset, value->engineering_unit_contract_id);
    SafetyValue_AppendU32Le(
        bytes, &offset, value->position_count_mode);
    SafetyValue_AppendU32Le(
        bytes, &offset, value->position_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, value->position_value_receipt_tag);
    SafetyValue_AppendU32Le(
        bytes, &offset, value->raw_baseline_receipt_tag);
    SafetyValue_AppendU32Le(
        bytes, &offset, (uint32_t)value->position_raw_count);
    SafetyValue_AppendU32Le(
        bytes, &offset, value->rounding_rule);
    SafetyValue_AppendU32Le(
        bytes, &offset, value->reserved_zero_a);
    SafetyValue_AppendU32Le(
        bytes, &offset, value->reserved_zero_b);

    return SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
}

/* 检查 raw 样本的保留字段和逐样本身份。 */
static bool SafetyPositionCoordinateCandidate_SampleIsSemanticallyValid(
    const SafetyPositionCoordinateCandidateRawSample *sample)
{
    return SafetyPositionCoordinateCandidate_IsLiveU64(
               sample->position_source_identity) &&
           SafetyPositionCoordinateCandidate_IsLiveU32(
               sample->coordinate_contract_id) &&
           SafetyPositionCoordinateCandidate_IsLiveGeneration(
               sample->coordinate_contract_generation) &&
           SafetyPositionCoordinateCandidate_CountModeIsValid(
               sample->position_count_mode) &&
           SafetyPositionCoordinateCandidate_IsLiveGeneration(
               sample->position_generation) &&
           SafetyPositionCoordinateCandidate_IsLiveU32(
               sample->position_value_receipt_tag) &&
           SafetyPositionCoordinateCandidate_IsLiveU32(
               sample->raw_baseline_receipt_tag) &&
           (sample->reserved_zero == 0U);
}

/* 检查工程值自身的固定字段、身份和内容封印。 */
static bool SafetyPositionCoordinateCandidate_ValueIsValid(
    const SafetyPositionCoordinateCandidateValue *value)
{
    if ((value->schema_version !=
         SAFETY_POSITION_COORDINATE_CANDIDATE_SCHEMA_VERSION) ||
        (value->struct_size !=
         SAFETY_POSITION_COORDINATE_CANDIDATE_VALUE_SIZE) ||
        (!SafetyPositionCoordinateCandidate_IsLiveU64(
             value->position_source_identity)) ||
        (!SafetyPositionCoordinateCandidate_IsLiveU32(
             value->coordinate_contract_id)) ||
        (!SafetyPositionCoordinateCandidate_IsLiveGeneration(
             value->coordinate_contract_generation)) ||
        (!SafetyPositionCoordinateCandidate_IsLiveU32(
             value->engineering_unit_contract_id)) ||
        (!SafetyPositionCoordinateCandidate_CountModeIsValid(
             value->position_count_mode)) ||
        (!SafetyPositionCoordinateCandidate_IsLiveGeneration(
             value->position_generation)) ||
        (!SafetyPositionCoordinateCandidate_IsLiveU32(
             value->position_value_receipt_tag)) ||
        (!SafetyPositionCoordinateCandidate_IsLiveU32(
             value->raw_baseline_receipt_tag)) ||
        (value->rounding_rule !=
         (uint32_t)
             SAFETY_POSITION_COORDINATE_CANDIDATE_ROUND_NEAREST_TIES_AWAY) ||
        (value->reserved_zero_a != 0U) ||
        (value->reserved_zero_b != 0U) ||
        (value->value_crc32c_inverse != (~value->value_crc32c))) {
        return false;
    }

    return value->value_crc32c ==
           SafetyPositionCoordinateCandidate_CalculateValueCrcValue(value);
}

/* 校验定义并构造不可变候选合同。 */
SafetyPositionCoordinateCandidateResult
SafetyPositionCoordinateCandidate_Build(
    const SafetyPositionCoordinateCandidateDefinition *definition,
    SafetyPositionCoordinateCandidate *out_contract)
{
    SafetyPositionCoordinateCandidateDefinition definition_copy;
    SafetyPositionCoordinateCandidate candidate;
    SafetyPositionCoordinateCandidateResult result;

    if (out_contract == NULL) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if ((definition != NULL) &&
        SafetyPositionCoordinateCandidate_ObjectsOverlap(
            (const unsigned char *)definition,
            sizeof(*definition),
            (const unsigned char *)out_contract,
            sizeof(*out_contract))) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (definition == NULL) {
        (void)memset(out_contract, 0, sizeof(*out_contract));
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memcpy(&definition_copy, definition, sizeof(definition_copy));
    (void)memset(out_contract, 0, sizeof(*out_contract));
    result = SafetyPositionCoordinateCandidate_ValidateDefinition(
        &definition_copy);
    if (result != SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK) {
        return result;
    }

    (void)memset(&candidate, 0, sizeof(candidate));
    candidate.schema_version =
        SAFETY_POSITION_COORDINATE_CANDIDATE_SCHEMA_VERSION;
    candidate.struct_size =
        SAFETY_POSITION_COORDINATE_CANDIDATE_CONTRACT_SIZE;
    candidate.definition = definition_copy;
    candidate.contract_crc32c =
        SafetyPositionCoordinateCandidate_CalculateContractCrcValue(
            &candidate);
    candidate.contract_crc32c_inverse = ~candidate.contract_crc32c;
    (void)memcpy(out_contract, &candidate, sizeof(*out_contract));
    return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK;
}

/* 复核合同语义和固定内容封印。 */
bool SafetyPositionCoordinateCandidate_IsValid(
    const SafetyPositionCoordinateCandidate *contract)
{
    SafetyPositionCoordinateCandidate contract_copy;

    if (contract == NULL) {
        return false;
    }
    (void)memcpy(&contract_copy, contract, sizeof(contract_copy));
    if ((contract_copy.schema_version !=
         SAFETY_POSITION_COORDINATE_CANDIDATE_SCHEMA_VERSION) ||
        (contract_copy.struct_size !=
         SAFETY_POSITION_COORDINATE_CANDIDATE_CONTRACT_SIZE) ||
        (SafetyPositionCoordinateCandidate_ValidateDefinition(
             &contract_copy.definition) !=
         SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK) ||
        (contract_copy.contract_crc32c_inverse !=
         (~contract_copy.contract_crc32c))) {
        return false;
    }

    return contract_copy.contract_crc32c ==
           SafetyPositionCoordinateCandidate_CalculateContractCrcValue(
               &contract_copy);
}

/* 按合同转换一个 raw 样本并完整传播逐样本身份。 */
SafetyPositionCoordinateCandidateResult
SafetyPositionCoordinateCandidate_Convert(
    const SafetyPositionCoordinateCandidate *contract,
    const SafetyPositionCoordinateCandidateRawSample *sample,
    SafetyPositionCoordinateCandidateValue *out_value)
{
    SafetyPositionCoordinateCandidate contract_copy;
    SafetyPositionCoordinateCandidateRawSample sample_copy;
    SafetyPositionCoordinateCandidateValue candidate;
    int64_t engineering_value;

    if (out_value == NULL) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (((contract != NULL) && (sample != NULL) &&
         SafetyPositionCoordinateCandidate_ObjectsOverlap(
             (const unsigned char *)contract,
             sizeof(*contract),
             (const unsigned char *)sample,
             sizeof(*sample))) ||
        ((contract != NULL) &&
         SafetyPositionCoordinateCandidate_ObjectsOverlap(
             (const unsigned char *)contract,
             sizeof(*contract),
             (const unsigned char *)out_value,
             sizeof(*out_value))) ||
        ((sample != NULL) &&
         SafetyPositionCoordinateCandidate_ObjectsOverlap(
             (const unsigned char *)sample,
             sizeof(*sample),
             (const unsigned char *)out_value,
             sizeof(*out_value)))) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if ((contract == NULL) || (sample == NULL)) {
        (void)memset(out_value, 0, sizeof(*out_value));
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memcpy(&contract_copy, contract, sizeof(contract_copy));
    (void)memcpy(&sample_copy, sample, sizeof(sample_copy));
    (void)memset(out_value, 0, sizeof(*out_value));
    if (!SafetyPositionCoordinateCandidate_IsValid(&contract_copy)) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_CONTRACT_INVALID;
    }
    if (!SafetyPositionCoordinateCandidate_SampleIsSemanticallyValid(
            &sample_copy)) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_SAMPLE_IDENTITY_INVALID;
    }
    if ((sample_copy.coordinate_contract_id !=
         contract_copy.definition.coordinate_contract_id) ||
        (sample_copy.coordinate_contract_generation !=
         contract_copy.definition.coordinate_contract_generation)) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_CONTRACT_IDENTITY_MISMATCH;
    }
    if ((sample_copy.position_count_mode !=
         contract_copy.definition.position_count_mode) ||
        (sample_copy.position_source_identity !=
         contract_copy.definition.position_source_identity)) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_SOURCE_IDENTITY_MISMATCH;
    }
    if (sample_copy.raw_baseline_receipt_tag !=
        contract_copy.definition.raw_baseline_receipt_tag) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_BASELINE_RECEIPT_MISMATCH;
    }
    if ((sample_copy.position_raw_count <
         contract_copy.definition.raw_min_count) ||
        (sample_copy.position_raw_count >
         contract_copy.definition.raw_max_count)) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_RAW_OUT_OF_RANGE;
    }
    if (!SafetyPositionCoordinateCandidate_ConvertArithmetic(
            &contract_copy.definition,
            sample_copy.position_raw_count,
            &engineering_value)) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_ARITHMETIC_OVERFLOW;
    }
    if ((engineering_value < contract_copy.definition.engineering_min) ||
        (engineering_value > contract_copy.definition.engineering_max)) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_ENGINEERING_OUT_OF_RANGE;
    }

    (void)memset(&candidate, 0, sizeof(candidate));
    candidate.schema_version =
        SAFETY_POSITION_COORDINATE_CANDIDATE_SCHEMA_VERSION;
    candidate.struct_size =
        SAFETY_POSITION_COORDINATE_CANDIDATE_VALUE_SIZE;
    candidate.position_source_identity =
        sample_copy.position_source_identity;
    candidate.engineering_value = engineering_value;
    candidate.coordinate_contract_id =
        sample_copy.coordinate_contract_id;
    candidate.coordinate_contract_generation =
        sample_copy.coordinate_contract_generation;
    candidate.coordinate_contract_crc32c =
        contract_copy.contract_crc32c;
    candidate.engineering_unit_contract_id =
        contract_copy.definition.engineering_unit_contract_id;
    candidate.position_count_mode = sample_copy.position_count_mode;
    candidate.position_generation = sample_copy.position_generation;
    candidate.position_value_receipt_tag =
        sample_copy.position_value_receipt_tag;
    candidate.raw_baseline_receipt_tag =
        sample_copy.raw_baseline_receipt_tag;
    candidate.position_raw_count = sample_copy.position_raw_count;
    candidate.rounding_rule = contract_copy.definition.rounding_rule;
    candidate.value_crc32c =
        SafetyPositionCoordinateCandidate_CalculateValueCrcValue(&candidate);
    candidate.value_crc32c_inverse = ~candidate.value_crc32c;
    if (!SafetyPositionCoordinateCandidate_ValueMatches(
            &contract_copy, &candidate)) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_VALUE_INVALID;
    }

    (void)memcpy(out_value, &candidate, sizeof(*out_value));
    return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK;
}

/* 复核工程值封印、合同身份和 raw 重算结果。 */
bool SafetyPositionCoordinateCandidate_ValueMatches(
    const SafetyPositionCoordinateCandidate *contract,
    const SafetyPositionCoordinateCandidateValue *value)
{
    SafetyPositionCoordinateCandidate contract_copy;
    SafetyPositionCoordinateCandidateValue value_copy;
    int64_t engineering_value;

    if ((contract == NULL) || (value == NULL) ||
        SafetyPositionCoordinateCandidate_ObjectsOverlap(
            (const unsigned char *)contract,
            sizeof(*contract),
            (const unsigned char *)value,
            sizeof(*value))) {
        return false;
    }

    (void)memcpy(&contract_copy, contract, sizeof(contract_copy));
    (void)memcpy(&value_copy, value, sizeof(value_copy));
    if ((!SafetyPositionCoordinateCandidate_IsValid(&contract_copy)) ||
        (!SafetyPositionCoordinateCandidate_ValueIsValid(&value_copy))) {
        return false;
    }
    if ((value_copy.coordinate_contract_id !=
         contract_copy.definition.coordinate_contract_id) ||
        (value_copy.coordinate_contract_generation !=
         contract_copy.definition.coordinate_contract_generation) ||
        (value_copy.coordinate_contract_crc32c !=
         contract_copy.contract_crc32c) ||
        (value_copy.engineering_unit_contract_id !=
         contract_copy.definition.engineering_unit_contract_id) ||
        (value_copy.position_count_mode !=
         contract_copy.definition.position_count_mode) ||
        (value_copy.position_source_identity !=
         contract_copy.definition.position_source_identity) ||
        (value_copy.raw_baseline_receipt_tag !=
         contract_copy.definition.raw_baseline_receipt_tag) ||
        (value_copy.rounding_rule !=
         contract_copy.definition.rounding_rule) ||
        (value_copy.position_raw_count <
         contract_copy.definition.raw_min_count) ||
        (value_copy.position_raw_count >
         contract_copy.definition.raw_max_count)) {
        return false;
    }
    if ((!SafetyPositionCoordinateCandidate_ConvertArithmetic(
             &contract_copy.definition,
             value_copy.position_raw_count,
             &engineering_value)) ||
        (engineering_value != value_copy.engineering_value) ||
        (engineering_value < contract_copy.definition.engineering_min) ||
        (engineering_value > contract_copy.definition.engineering_max)) {
        return false;
    }

    return true;
}

/* 复核单位合同和 int32_t 可表示性后执行显式受检窄化。 */
SafetyPositionCoordinateCandidateResult
SafetyPositionCoordinateCandidate_NarrowEngineeringValueToInt32(
    const SafetyPositionCoordinateCandidate *contract,
    const SafetyPositionCoordinateCandidateValue *value,
    uint32_t expected_engineering_unit_contract_id,
    int32_t *out_engineering_value)
{
    SafetyPositionCoordinateCandidate contract_copy;
    SafetyPositionCoordinateCandidateValue value_copy;

    if (out_engineering_value == NULL) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (((contract != NULL) && (value != NULL) &&
         SafetyPositionCoordinateCandidate_ObjectsOverlap(
             (const unsigned char *)contract,
             sizeof(*contract),
             (const unsigned char *)value,
             sizeof(*value))) ||
        ((contract != NULL) &&
         SafetyPositionCoordinateCandidate_ObjectsOverlap(
             (const unsigned char *)contract,
             sizeof(*contract),
             (const unsigned char *)out_engineering_value,
             sizeof(*out_engineering_value))) ||
        ((value != NULL) &&
         SafetyPositionCoordinateCandidate_ObjectsOverlap(
             (const unsigned char *)value,
             sizeof(*value),
             (const unsigned char *)out_engineering_value,
             sizeof(*out_engineering_value)))) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if ((contract == NULL) || (value == NULL)) {
        *out_engineering_value = 0;
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memcpy(&contract_copy, contract, sizeof(contract_copy));
    (void)memcpy(&value_copy, value, sizeof(value_copy));
    *out_engineering_value = 0;
    if (!SafetyPositionCoordinateCandidate_ValueMatches(
            &contract_copy, &value_copy)) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_VALUE_INVALID;
    }
    if ((!SafetyPositionCoordinateCandidate_IsLiveU32(
             expected_engineering_unit_contract_id)) ||
        (value_copy.engineering_unit_contract_id !=
         expected_engineering_unit_contract_id)) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_UNIT_CONTRACT_MISMATCH;
    }
    if ((value_copy.engineering_value < (int64_t)INT32_MIN) ||
        (value_copy.engineering_value > (int64_t)INT32_MAX)) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INT32_OUT_OF_RANGE;
    }

    *out_engineering_value = (int32_t)value_copy.engineering_value;
    return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK;
}

#if defined(SAFETY_RUNTIME_VALIDATION_HOOKS)
/* 暴露合同规范 CRC 仅用于主机故障注入后的重封测试。 */
uint32_t SafetyPositionCoordinateCandidate_CalculateContractCrc(
    const SafetyPositionCoordinateCandidate *contract)
{
    if (contract == NULL) {
        return 0U;
    }
    return SafetyPositionCoordinateCandidate_CalculateContractCrcValue(
        contract);
}

/* 暴露工程值规范 CRC 仅用于主机故障注入后的重封测试。 */
uint32_t SafetyPositionCoordinateCandidate_CalculateValueCrc(
    const SafetyPositionCoordinateCandidateValue *value)
{
    if (value == NULL) {
        return 0U;
    }
    return SafetyPositionCoordinateCandidate_CalculateValueCrcValue(value);
}
#endif
