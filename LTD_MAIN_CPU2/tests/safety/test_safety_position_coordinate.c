/*
 * 测试职责：验证安全位置坐标候选的固定身份、整数换算、边界和对象重叠合同。
 * 执行边界：仅使用主机内存值，不读取普通位置源，不签 authority，也不接产品入口。
 */
#include "safety_position_coordinate_candidate.h"
#include "safety_position_coordinate.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* 固定向量的 SPC1 和 SPV1 golden CRC32C。 */
#define TEST_SAFETY_POSITION_CONTRACT_GOLDEN_CRC32C 0xA029D241UL
#define TEST_SAFETY_POSITION_VALUE_GOLDEN_CRC32C 0x8ED9FC6BUL

/* 返回失败源码行，便于无测试框架环境定位。 */
#define TEST_CHECK(condition_)             \
    do {                                   \
        if (!(condition_)) {               \
            return (uint32_t)__LINE__;     \
        }                                  \
    } while (0)

typedef struct {
    uint64_t prefix;
    SafetyPositionCoordinateCandidateDefinition value;
} TestSafetyPositionShiftedDefinition;

typedef struct {
    uint64_t prefix;
    SafetyPositionCoordinateCandidate value;
} TestSafetyPositionShiftedContract;

typedef struct {
    uint64_t prefix;
    SafetyPositionCoordinateCandidateRawSample value;
} TestSafetyPositionShiftedSample;

typedef struct {
    uint64_t prefix;
    SafetyPositionCoordinateCandidateValue value;
} TestSafetyPositionShiftedValue;

typedef union {
    SafetyPositionCoordinateCandidateDefinition definition;
    SafetyPositionCoordinateCandidate contract;
    TestSafetyPositionShiftedDefinition shifted_definition;
    TestSafetyPositionShiftedContract shifted_contract;
} TestSafetyPositionBuildOverlapArena;

typedef union {
    SafetyPositionCoordinateCandidate contract;
    SafetyPositionCoordinateCandidateRawSample sample;
    SafetyPositionCoordinateCandidateValue value;
    TestSafetyPositionShiftedContract shifted_contract;
    TestSafetyPositionShiftedSample shifted_sample;
    TestSafetyPositionShiftedValue shifted_value;
} TestSafetyPositionConvertOverlapArena;

typedef union {
    SafetyPositionCoordinateConversion conversion;
    int64_t engineering_value;
} TestSafetyPositionProductOverlapArena;

typedef struct {
    size_t offset;
    size_t size;
} TestSafetyPositionFieldRange;

_Static_assert(offsetof(TestSafetyPositionShiftedDefinition, value) > 0UL,
               "shifted definition must have a positive offset");
_Static_assert(
    offsetof(TestSafetyPositionShiftedDefinition, value) <
        sizeof(SafetyPositionCoordinateCandidate),
    "shifted definition must overlap a contract at offset zero");
_Static_assert(offsetof(TestSafetyPositionShiftedContract, value) > 0UL,
               "shifted contract must have a positive offset");
_Static_assert(
    offsetof(TestSafetyPositionShiftedContract, value) <
        sizeof(SafetyPositionCoordinateCandidateDefinition),
    "shifted contract must overlap a definition at offset zero");
_Static_assert(
    offsetof(TestSafetyPositionShiftedContract, value) <
        sizeof(SafetyPositionCoordinateCandidateRawSample),
    "shifted contract must overlap a sample at offset zero");
_Static_assert(
    offsetof(TestSafetyPositionShiftedContract, value) <
        sizeof(SafetyPositionCoordinateCandidateValue),
    "shifted contract must overlap a value at offset zero");
_Static_assert(offsetof(TestSafetyPositionShiftedSample, value) > 0UL,
               "shifted sample must have a positive offset");
_Static_assert(
    offsetof(TestSafetyPositionShiftedSample, value) <
        sizeof(SafetyPositionCoordinateCandidateValue),
    "shifted sample must overlap a value at offset zero");
_Static_assert(
    offsetof(TestSafetyPositionShiftedSample, value) <
        sizeof(SafetyPositionCoordinateCandidate),
    "shifted sample must overlap a contract at offset zero");
_Static_assert(offsetof(TestSafetyPositionShiftedValue, value) > 0UL,
               "shifted value must have a positive offset");
_Static_assert(
    offsetof(TestSafetyPositionShiftedValue, value) <
        sizeof(SafetyPositionCoordinateCandidateRawSample),
    "shifted value must overlap a sample at offset zero");
_Static_assert(
    offsetof(TestSafetyPositionShiftedValue, value) <
        sizeof(SafetyPositionCoordinateCandidate),
    "shifted value must overlap a contract at offset zero");

/* 建立一份不依赖产品默认值的有效坐标定义。 */
static SafetyPositionCoordinateCandidateDefinition
TestSafetyPosition_MakeDefinition(void)
{
    SafetyPositionCoordinateCandidateDefinition definition;

    (void)memset(&definition, 0, sizeof(definition));
    definition.position_source_identity =
        UINT64_C(0x1122334455667788);
    definition.engineering_origin = INT64_C(-100);
    definition.engineering_min = INT64_C(-10000);
    definition.engineering_max = INT64_C(10000);
    definition.coordinate_contract_id = 7U;
    definition.coordinate_contract_generation = 9U;
    definition.engineering_unit_contract_id = 11U;
    definition.position_count_mode =
        (uint32_t)
            SAFETY_POSITION_COORDINATE_CANDIDATE_COUNT_MODE_ENCODER;
    definition.position_source_auto_switch =
        SAFETY_POSITION_COORDINATE_CANDIDATE_AUTO_SWITCH_DISABLED;
    definition.raw_baseline_receipt_tag = 13U;
    definition.raw_baseline_count = -10;
    definition.polarity =
        (int32_t)SAFETY_POSITION_COORDINATE_CANDIDATE_POLARITY_SAME;
    definition.scale_numerator = 5U;
    definition.scale_denominator = 2U;
    definition.raw_min_count = -100;
    definition.raw_max_count = 100;
    definition.rounding_rule =
        (uint32_t)
            SAFETY_POSITION_COORDINATE_CANDIDATE_ROUND_NEAREST_TIES_AWAY;
    return definition;
}

/* 从合同建立一份逐样本身份完整的 raw 输入。 */
static SafetyPositionCoordinateCandidateRawSample
TestSafetyPosition_MakeSample(
    const SafetyPositionCoordinateCandidate *contract,
    int32_t raw_count)
{
    SafetyPositionCoordinateCandidateRawSample sample;

    (void)memset(&sample, 0, sizeof(sample));
    sample.position_source_identity =
        contract->definition.position_source_identity;
    sample.coordinate_contract_id =
        contract->definition.coordinate_contract_id;
    sample.coordinate_contract_generation =
        contract->definition.coordinate_contract_generation;
    sample.position_count_mode =
        contract->definition.position_count_mode;
    sample.position_generation = 17U;
    sample.position_value_receipt_tag = 19U;
    sample.raw_baseline_receipt_tag =
        contract->definition.raw_baseline_receipt_tag;
    sample.position_raw_count = raw_count;
    return sample;
}

/* 直接验证产品 Safety 坐标纯算法，避免候选合同掩盖公共 API 的失败语义。 */
static uint32_t TestSafetyPosition_ProductArithmetic(void)
{
    SafetyPositionCoordinateConversion conversion;
    TestSafetyPositionProductOverlapArena overlap_arena;
    TestSafetyPositionProductOverlapArena overlap_before;
    int64_t engineering_value;

    conversion.engineering_origin = INT64_C(10);
    conversion.raw_baseline_count = 0;
    conversion.polarity =
        (int32_t)SAFETY_POSITION_COORDINATE_POLARITY_SAME;
    conversion.scale_numerator = 1U;
    conversion.scale_denominator = 2U;
    conversion.rounding_rule =
        (uint32_t)
            SAFETY_POSITION_COORDINATE_ROUND_NEAREST_TIES_AWAY;

    TEST_CHECK(SafetyPositionCoordinate_Convert(
                   &conversion, 1, &engineering_value) ==
               SAFETY_POSITION_COORDINATE_RESULT_OK);
    TEST_CHECK(engineering_value == INT64_C(11));
    TEST_CHECK(SafetyPositionCoordinate_Convert(
                   &conversion, -1, &engineering_value) ==
               SAFETY_POSITION_COORDINATE_RESULT_OK);
    TEST_CHECK(engineering_value == INT64_C(9));

    conversion.polarity =
        (int32_t)SAFETY_POSITION_COORDINATE_POLARITY_OPPOSITE;
    TEST_CHECK(SafetyPositionCoordinate_Convert(
                   &conversion, 1, &engineering_value) ==
               SAFETY_POSITION_COORDINATE_RESULT_OK);
    TEST_CHECK(engineering_value == INT64_C(9));

    engineering_value = INT64_C(123);
    TEST_CHECK(SafetyPositionCoordinate_Convert(
                   NULL, 0, &engineering_value) ==
               SAFETY_POSITION_COORDINATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(engineering_value == INT64_C(0));
    TEST_CHECK(SafetyPositionCoordinate_Convert(
                   &conversion, 0, NULL) ==
               SAFETY_POSITION_COORDINATE_RESULT_INVALID_ARGUMENT);

    conversion.polarity = 0;
    engineering_value = INT64_C(123);
    TEST_CHECK(SafetyPositionCoordinate_Convert(
                   &conversion, 0, &engineering_value) ==
               SAFETY_POSITION_COORDINATE_RESULT_INVALID_CONVERSION);
    TEST_CHECK(engineering_value == INT64_C(0));

    conversion.polarity =
        (int32_t)SAFETY_POSITION_COORDINATE_POLARITY_SAME;
    conversion.engineering_origin = INT64_MAX;
    conversion.scale_denominator = 1U;
    engineering_value = INT64_C(123);
    TEST_CHECK(SafetyPositionCoordinate_Convert(
                   &conversion, 1, &engineering_value) ==
               SAFETY_POSITION_COORDINATE_RESULT_ARITHMETIC_OVERFLOW);
    TEST_CHECK(engineering_value == INT64_C(0));

    (void)memset(&overlap_arena, 0xA5, sizeof(overlap_arena));
    (void)memcpy(&overlap_before, &overlap_arena, sizeof(overlap_before));
    TEST_CHECK(SafetyPositionCoordinate_Convert(
                   &overlap_arena.conversion,
                   0,
                   &overlap_arena.engineering_value) ==
               SAFETY_POSITION_COORDINATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(
                   &overlap_arena,
                   &overlap_before,
                   sizeof(overlap_arena)) == 0);

    return 0U;
}

/* 检查指定字节序列是否全部为零。 */
static bool TestSafetyPosition_AreBytesZero(
    const unsigned char *bytes,
    size_t size)
{
    size_t index;

    for (index = 0U; index < size; index++) {
        if (bytes[index] != 0U) {
            return false;
        }
    }
    return true;
}

/* 对象表示只通过字符类型读取，符合字符指针例外。 */
#define TestSafetyPosition_IsZero(object_, size_) \
    TestSafetyPosition_AreBytesZero(              \
        (const unsigned char *)(object_), (size_))

/* 比较任意对象表示，专用于重叠拒绝后的完整保持检查。 */
static bool TestSafetyPosition_ByteSequencesEqual(
    const unsigned char *left,
    const unsigned char *right,
    size_t size)
{
    return memcmp(left, right, size) == 0;
}

/* 两个对象表示都只通过字符类型读取。 */
#define TestSafetyPosition_BytesEqual(left_, right_, size_) \
    TestSafetyPosition_ByteSequencesEqual(                  \
        (const unsigned char *)(left_),                     \
        (const unsigned char *)(right_),                    \
        (size_))

/* 构造失败时核对结果码和独立输出全零。 */
static uint32_t TestSafetyPosition_ExpectBuildFailure(
    const SafetyPositionCoordinateCandidateDefinition *definition,
    SafetyPositionCoordinateCandidateResult expected)
{
    SafetyPositionCoordinateCandidate contract;

    (void)memset(&contract, 0xA5, sizeof(contract));
    TEST_CHECK(SafetyPositionCoordinateCandidate_Build(
                   definition, &contract) == expected);
    TEST_CHECK(TestSafetyPosition_IsZero(&contract, sizeof(contract)));
    return 0U;
}

/* 转换失败时核对结果码和独立输出全零。 */
static uint32_t TestSafetyPosition_ExpectConvertFailure(
    const SafetyPositionCoordinateCandidate *contract,
    const SafetyPositionCoordinateCandidateRawSample *sample,
    SafetyPositionCoordinateCandidateResult expected)
{
    SafetyPositionCoordinateCandidateValue value;

    (void)memset(&value, 0xA5, sizeof(value));
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   contract, sample, &value) == expected);
    TEST_CHECK(TestSafetyPosition_IsZero(&value, sizeof(value)));
    return 0U;
}

/* 受检窄化失败时核对结果码和独立输出清零。 */
static uint32_t TestSafetyPosition_ExpectNarrowFailure(
    const SafetyPositionCoordinateCandidate *contract,
    const SafetyPositionCoordinateCandidateValue *value,
    uint32_t expected_unit_contract_id,
    SafetyPositionCoordinateCandidateResult expected)
{
    int32_t engineering_value = INT32_C(0x5A5A5A5A);

    TEST_CHECK(
        SafetyPositionCoordinateCandidate_NarrowEngineeringValueToInt32(
            contract,
            value,
            expected_unit_contract_id,
            &engineering_value) == expected);
    TEST_CHECK(engineering_value == 0);
    return 0U;
}

/* 锁定四个结构布局、两类规范 CRC 和一份完整身份传播向量。 */
static uint32_t TestSafetyPosition_LayoutGoldenAndBinding(void)
{
    SafetyPositionCoordinateCandidateDefinition definition =
        TestSafetyPosition_MakeDefinition();
    SafetyPositionCoordinateCandidate contract;
    SafetyPositionCoordinateCandidateRawSample sample;
    SafetyPositionCoordinateCandidateValue value;

    TEST_CHECK(sizeof(definition) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_DEFINITION_SIZE);
    TEST_CHECK(sizeof(contract) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_CONTRACT_SIZE);
    TEST_CHECK(sizeof(sample) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RAW_SAMPLE_SIZE);
    TEST_CHECK(sizeof(value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_VALUE_SIZE);
    TEST_CHECK(SafetyPositionCoordinateCandidate_Build(
                   &definition, &contract) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyPositionCoordinateCandidate_IsValid(&contract));
    TEST_CHECK(contract.contract_crc32c ==
               TEST_SAFETY_POSITION_CONTRACT_GOLDEN_CRC32C);
    TEST_CHECK(contract.contract_crc32c_inverse ==
               (~contract.contract_crc32c));
    TEST_CHECK(
        SafetyPositionCoordinateCandidate_CalculateContractCrc(&contract) ==
        contract.contract_crc32c);

    sample = TestSafetyPosition_MakeSample(&contract, -9);
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &contract, &sample, &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(value.value_crc32c ==
               TEST_SAFETY_POSITION_VALUE_GOLDEN_CRC32C);
    TEST_CHECK(value.value_crc32c_inverse == (~value.value_crc32c));
    TEST_CHECK(SafetyPositionCoordinateCandidate_CalculateValueCrc(&value) ==
               value.value_crc32c);
    TEST_CHECK(value.engineering_value == INT64_C(-97));
    TEST_CHECK(value.position_raw_count == -9);
    TEST_CHECK(value.position_generation == sample.position_generation);
    TEST_CHECK(value.position_value_receipt_tag ==
               sample.position_value_receipt_tag);
    TEST_CHECK(value.coordinate_contract_crc32c ==
               contract.contract_crc32c);
    TEST_CHECK(SafetyPositionCoordinateCandidate_ValueMatches(
        &contract, &value));
    return 0U;
}

/* 逐字节扰动全部规范字段，证明 SPC1/SPV1 不遗漏逻辑字段或高位字节。 */
static uint32_t TestSafetyPosition_CrcFieldCoverage(void)
{
    const TestSafetyPositionFieldRange contract_ranges[] = {
        {offsetof(SafetyPositionCoordinateCandidate, schema_version), 4U},
        {offsetof(SafetyPositionCoordinateCandidate, struct_size), 4U},
        {offsetof(SafetyPositionCoordinateCandidate, definition) +
             offsetof(SafetyPositionCoordinateCandidateDefinition,
                      position_source_identity),
         8U},
        {offsetof(SafetyPositionCoordinateCandidate, definition) +
             offsetof(SafetyPositionCoordinateCandidateDefinition,
                      engineering_origin),
         8U},
        {offsetof(SafetyPositionCoordinateCandidate, definition) +
             offsetof(SafetyPositionCoordinateCandidateDefinition,
                      engineering_min),
         8U},
        {offsetof(SafetyPositionCoordinateCandidate, definition) +
             offsetof(SafetyPositionCoordinateCandidateDefinition,
                      engineering_max),
         8U},
        {offsetof(SafetyPositionCoordinateCandidate, definition) +
             offsetof(SafetyPositionCoordinateCandidateDefinition,
                      coordinate_contract_id),
         4U},
        {offsetof(SafetyPositionCoordinateCandidate, definition) +
             offsetof(SafetyPositionCoordinateCandidateDefinition,
                      coordinate_contract_generation),
         4U},
        {offsetof(SafetyPositionCoordinateCandidate, definition) +
             offsetof(SafetyPositionCoordinateCandidateDefinition,
                      engineering_unit_contract_id),
         4U},
        {offsetof(SafetyPositionCoordinateCandidate, definition) +
             offsetof(SafetyPositionCoordinateCandidateDefinition,
                      position_count_mode),
         4U},
        {offsetof(SafetyPositionCoordinateCandidate, definition) +
             offsetof(SafetyPositionCoordinateCandidateDefinition,
                      position_source_auto_switch),
         4U},
        {offsetof(SafetyPositionCoordinateCandidate, definition) +
             offsetof(SafetyPositionCoordinateCandidateDefinition,
                      raw_baseline_receipt_tag),
         4U},
        {offsetof(SafetyPositionCoordinateCandidate, definition) +
             offsetof(SafetyPositionCoordinateCandidateDefinition,
                      raw_baseline_count),
         4U},
        {offsetof(SafetyPositionCoordinateCandidate, definition) +
             offsetof(SafetyPositionCoordinateCandidateDefinition,
                      polarity),
         4U},
        {offsetof(SafetyPositionCoordinateCandidate, definition) +
             offsetof(SafetyPositionCoordinateCandidateDefinition,
                      scale_numerator),
         4U},
        {offsetof(SafetyPositionCoordinateCandidate, definition) +
             offsetof(SafetyPositionCoordinateCandidateDefinition,
                      scale_denominator),
         4U},
        {offsetof(SafetyPositionCoordinateCandidate, definition) +
             offsetof(SafetyPositionCoordinateCandidateDefinition,
                      raw_min_count),
         4U},
        {offsetof(SafetyPositionCoordinateCandidate, definition) +
             offsetof(SafetyPositionCoordinateCandidateDefinition,
                      raw_max_count),
         4U},
        {offsetof(SafetyPositionCoordinateCandidate, definition) +
             offsetof(SafetyPositionCoordinateCandidateDefinition,
                      rounding_rule),
         4U},
        {offsetof(SafetyPositionCoordinateCandidate, definition) +
             offsetof(SafetyPositionCoordinateCandidateDefinition,
                      reserved_zero),
         4U}};
    const TestSafetyPositionFieldRange value_ranges[] = {
        {offsetof(SafetyPositionCoordinateCandidateValue, schema_version),
         4U},
        {offsetof(SafetyPositionCoordinateCandidateValue, struct_size), 4U},
        {offsetof(SafetyPositionCoordinateCandidateValue,
                  position_source_identity),
         8U},
        {offsetof(SafetyPositionCoordinateCandidateValue, engineering_value),
         8U},
        {offsetof(SafetyPositionCoordinateCandidateValue,
                  coordinate_contract_id),
         4U},
        {offsetof(SafetyPositionCoordinateCandidateValue,
                  coordinate_contract_generation),
         4U},
        {offsetof(SafetyPositionCoordinateCandidateValue,
                  coordinate_contract_crc32c),
         4U},
        {offsetof(SafetyPositionCoordinateCandidateValue,
                  engineering_unit_contract_id),
         4U},
        {offsetof(SafetyPositionCoordinateCandidateValue,
                  position_count_mode),
         4U},
        {offsetof(SafetyPositionCoordinateCandidateValue,
                  position_generation),
         4U},
        {offsetof(SafetyPositionCoordinateCandidateValue,
                  position_value_receipt_tag),
         4U},
        {offsetof(SafetyPositionCoordinateCandidateValue,
                  raw_baseline_receipt_tag),
         4U},
        {offsetof(SafetyPositionCoordinateCandidateValue,
                  position_raw_count),
         4U},
        {offsetof(SafetyPositionCoordinateCandidateValue, rounding_rule),
         4U},
        {offsetof(SafetyPositionCoordinateCandidateValue, reserved_zero_a),
         4U},
        {offsetof(SafetyPositionCoordinateCandidateValue, reserved_zero_b),
         4U}};
    SafetyPositionCoordinateCandidateDefinition definition =
        TestSafetyPosition_MakeDefinition();
    SafetyPositionCoordinateCandidate contract;
    SafetyPositionCoordinateCandidate changed_contract;
    SafetyPositionCoordinateCandidateRawSample sample;
    SafetyPositionCoordinateCandidateValue value;
    SafetyPositionCoordinateCandidateValue changed_value;
    unsigned char *bytes;
    size_t field_index;
    size_t byte_index;
    size_t covered_bytes = 0U;

    TEST_CHECK(SafetyPositionCoordinateCandidate_Build(
                   &definition, &contract) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    sample = TestSafetyPosition_MakeSample(&contract, -9);
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &contract, &sample, &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);

    for (field_index = 0U;
         field_index <
             (sizeof(contract_ranges) / sizeof(contract_ranges[0]));
         field_index++) {
        covered_bytes += contract_ranges[field_index].size;
        for (byte_index = 0U;
             byte_index < contract_ranges[field_index].size;
             byte_index++) {
            changed_contract = contract;
            bytes = (unsigned char *)&changed_contract;
            bytes[contract_ranges[field_index].offset + byte_index] =
                (unsigned char)(
                    bytes[contract_ranges[field_index].offset + byte_index] ^
                    (unsigned char)1U);
            TEST_CHECK(
                SafetyPositionCoordinateCandidate_CalculateContractCrc(
                    &changed_contract) != contract.contract_crc32c);
        }
    }
    TEST_CHECK(covered_bytes == 96U);

    covered_bytes = 0U;
    for (field_index = 0U;
         field_index < (sizeof(value_ranges) / sizeof(value_ranges[0]));
         field_index++) {
        covered_bytes += value_ranges[field_index].size;
        for (byte_index = 0U;
             byte_index < value_ranges[field_index].size;
             byte_index++) {
            changed_value = value;
            bytes = (unsigned char *)&changed_value;
            bytes[value_ranges[field_index].offset + byte_index] =
                (unsigned char)(
                    bytes[value_ranges[field_index].offset + byte_index] ^
                    (unsigned char)1U);
            TEST_CHECK(SafetyPositionCoordinateCandidate_CalculateValueCrc(
                           &changed_value) != value.value_crc32c);
        }
    }
    TEST_CHECK(covered_bytes == 72U);
    return 0U;
}

/* 验证两种计数模式和两个极性均只由合同值决定。 */
static uint32_t TestSafetyPosition_ModesAndPolarities(void)
{
    SafetyPositionCoordinateCandidateDefinition definition =
        TestSafetyPosition_MakeDefinition();
    SafetyPositionCoordinateCandidate contract;
    SafetyPositionCoordinateCandidateRawSample sample;
    SafetyPositionCoordinateCandidateValue value;

    TEST_CHECK(SafetyPositionCoordinateCandidate_Build(
                   &definition, &contract) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    sample = TestSafetyPosition_MakeSample(&contract, -11);
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &contract, &sample, &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(value.engineering_value == INT64_C(-103));

    definition.position_count_mode =
        (uint32_t)SAFETY_POSITION_COORDINATE_CANDIDATE_COUNT_MODE_MOTOR;
    definition.polarity =
        (int32_t)SAFETY_POSITION_COORDINATE_CANDIDATE_POLARITY_OPPOSITE;
    definition.coordinate_contract_generation++;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Build(
                   &definition, &contract) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    sample = TestSafetyPosition_MakeSample(&contract, -11);
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &contract, &sample, &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(value.engineering_value == INT64_C(-97));
    TEST_CHECK(value.position_count_mode ==
               (uint32_t)
                   SAFETY_POSITION_COORDINATE_CANDIDATE_COUNT_MODE_MOTOR);
    return 0U;
}

/* 锁定偶数/奇数分母、正负方向和全宽比例的舍入。 */
static uint32_t TestSafetyPosition_NegativeRounding(void)
{
    SafetyPositionCoordinateCandidateDefinition definition =
        TestSafetyPosition_MakeDefinition();
    SafetyPositionCoordinateCandidate contract;
    SafetyPositionCoordinateCandidateRawSample sample;
    SafetyPositionCoordinateCandidateValue value;
    const int32_t raw_values[7] = {-3, -2, -1, 0, 1, 2, 3};
    const int64_t expected_values[7] = {
        INT64_C(-1), INT64_C(-1), INT64_C(0), INT64_C(0),
        INT64_C(0), INT64_C(1), INT64_C(1)};
    uint32_t index;

    definition.engineering_origin = INT64_C(0);
    definition.engineering_min = INT64_C(-10);
    definition.engineering_max = INT64_C(10);
    definition.raw_baseline_count = 0;
    definition.raw_min_count = -4;
    definition.raw_max_count = 4;
    definition.scale_numerator = 1U;
    definition.scale_denominator = 4U;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Build(
                   &definition, &contract) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    for (index = 0U; index < 7U; index++) {
        sample = TestSafetyPosition_MakeSample(
            &contract, raw_values[index]);
        TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                       &contract, &sample, &value) ==
                   SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
        TEST_CHECK(value.engineering_value == expected_values[index]);
    }

    definition.scale_denominator = 2U;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Build(
                   &definition, &contract) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    sample = TestSafetyPosition_MakeSample(&contract, 1);
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &contract, &sample, &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(value.engineering_value == INT64_C(1));
    sample.position_raw_count = -1;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &contract, &sample, &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(value.engineering_value == INT64_C(-1));

    definition.scale_denominator = 3U;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Build(
                   &definition, &contract) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    sample = TestSafetyPosition_MakeSample(&contract, -2);
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &contract, &sample, &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(value.engineering_value == INT64_C(-1));
    sample.position_raw_count = -1;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &contract, &sample, &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(value.engineering_value == INT64_C(0));
    sample.position_raw_count = 1;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &contract, &sample, &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(value.engineering_value == INT64_C(0));
    sample.position_raw_count = 2;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &contract, &sample, &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(value.engineering_value == INT64_C(1));

    definition.raw_min_count = -1;
    definition.raw_max_count = 1;
    definition.scale_numerator = UINT32_MAX;
    definition.scale_denominator = UINT32_MAX;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Build(
                   &definition, &contract) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    sample = TestSafetyPosition_MakeSample(&contract, -1);
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &contract, &sample, &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(value.engineering_value == INT64_C(-1));
    sample.position_raw_count = 1;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &contract, &sample, &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(value.engineering_value == INT64_C(1));
    return 0U;
}

/* 覆盖完整 int32 raw 端点、闭区间和有符号算术溢出。 */
static uint32_t TestSafetyPosition_ExtremesAndBounds(void)
{
    SafetyPositionCoordinateCandidateDefinition definition =
        TestSafetyPosition_MakeDefinition();
    SafetyPositionCoordinateCandidate contract;
    SafetyPositionCoordinateCandidateRawSample sample;
    SafetyPositionCoordinateCandidateValue value;
    uint32_t result;

    definition.engineering_origin = INT64_C(0);
    definition.engineering_min = INT64_C(-2147483648);
    definition.engineering_max = INT64_C(2147483647);
    definition.raw_baseline_count = 0;
    definition.raw_min_count = INT32_MIN;
    definition.raw_max_count = INT32_MAX;
    definition.scale_numerator = 1U;
    definition.scale_denominator = 1U;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Build(
                   &definition, &contract) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    sample = TestSafetyPosition_MakeSample(&contract, INT32_MIN);
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &contract, &sample, &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(value.engineering_value == INT64_C(-2147483648));
    sample.position_raw_count = INT32_MAX;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &contract, &sample, &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(value.engineering_value == INT64_C(2147483647));

    definition.raw_baseline_count = INT32_MAX;
    definition.scale_numerator = UINT32_MAX;
    definition.engineering_min = INT64_MIN;
    definition.engineering_max = INT64_MAX;
    result = TestSafetyPosition_ExpectBuildFailure(
        &definition,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_ARITHMETIC_OVERFLOW);
    TEST_CHECK(result == 0U);

    definition = TestSafetyPosition_MakeDefinition();
    definition.engineering_origin = INT64_MAX;
    definition.engineering_min = INT64_MAX - INT64_C(2);
    definition.engineering_max = INT64_MAX;
    definition.raw_baseline_count = 0;
    definition.raw_min_count = -1;
    definition.raw_max_count = 1;
    definition.scale_numerator = 1U;
    definition.scale_denominator = 1U;
    result = TestSafetyPosition_ExpectBuildFailure(
        &definition,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_ARITHMETIC_OVERFLOW);
    TEST_CHECK(result == 0U);

    definition.engineering_origin = INT64_MIN;
    definition.engineering_min = INT64_MIN;
    definition.engineering_max = INT64_MIN + INT64_C(2);
    result = TestSafetyPosition_ExpectBuildFailure(
        &definition,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_ARITHMETIC_OVERFLOW);
    TEST_CHECK(result == 0U);

    definition = TestSafetyPosition_MakeDefinition();
    definition.engineering_origin = INT64_C(0);
    definition.engineering_min = INT64_C(-1);
    definition.engineering_max = INT64_C(1);
    definition.raw_baseline_count = 0;
    definition.raw_min_count = -1;
    definition.raw_max_count = 1;
    definition.scale_numerator = 2U;
    definition.scale_denominator = 1U;
    result = TestSafetyPosition_ExpectBuildFailure(
        &definition,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_ENGINEERING_OUT_OF_RANGE);
    TEST_CHECK(result == 0U);

    definition = TestSafetyPosition_MakeDefinition();
    definition.engineering_min = INT64_C(-325);
    definition.engineering_max = INT64_C(175);
    TEST_CHECK(SafetyPositionCoordinateCandidate_Build(
                   &definition, &contract) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    sample = TestSafetyPosition_MakeSample(
        &contract, definition.raw_min_count);
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &contract, &sample, &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(value.engineering_value == definition.engineering_min);
    sample.position_raw_count = definition.raw_max_count;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &contract, &sample, &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(value.engineering_value == definition.engineering_max);
    sample.position_raw_count = definition.raw_min_count - 1;
    result = TestSafetyPosition_ExpectConvertFailure(
        &contract,
        &sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_RAW_OUT_OF_RANGE);
    TEST_CHECK(result == 0U);
    sample.position_raw_count = definition.raw_max_count + 1;
    result = TestSafetyPosition_ExpectConvertFailure(
        &contract,
        &sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_RAW_OUT_OF_RANGE);
    TEST_CHECK(result == 0U);
    return 0U;
}

/* 验证非法合同字段逐类失败且不留下部分合同。 */
static uint32_t TestSafetyPosition_InvalidDefinitions(void)
{
    SafetyPositionCoordinateCandidateDefinition definition;
    uint32_t result;

    definition = TestSafetyPosition_MakeDefinition();
    definition.position_count_mode = 2U;
    result = TestSafetyPosition_ExpectBuildFailure(
        &definition,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_SOURCE_POLICY_INVALID);
    TEST_CHECK(result == 0U);
    definition = TestSafetyPosition_MakeDefinition();
    definition.position_source_auto_switch = 1U;
    result = TestSafetyPosition_ExpectBuildFailure(
        &definition,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_SOURCE_POLICY_INVALID);
    TEST_CHECK(result == 0U);

    definition = TestSafetyPosition_MakeDefinition();
    definition.position_source_identity = UINT64_C(0);
    result = TestSafetyPosition_ExpectBuildFailure(
        &definition,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_IDENTITY_INVALID);
    TEST_CHECK(result == 0U);
    definition = TestSafetyPosition_MakeDefinition();
    definition.position_source_identity = UINT64_MAX;
    result = TestSafetyPosition_ExpectBuildFailure(
        &definition,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_IDENTITY_INVALID);
    TEST_CHECK(result == 0U);
    definition = TestSafetyPosition_MakeDefinition();
    definition.coordinate_contract_id = 0U;
    result = TestSafetyPosition_ExpectBuildFailure(
        &definition,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_IDENTITY_INVALID);
    TEST_CHECK(result == 0U);
    definition = TestSafetyPosition_MakeDefinition();
    definition.coordinate_contract_id = UINT32_MAX;
    result = TestSafetyPosition_ExpectBuildFailure(
        &definition,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_IDENTITY_INVALID);
    TEST_CHECK(result == 0U);
    definition = TestSafetyPosition_MakeDefinition();
    definition.coordinate_contract_generation = 0U;
    result = TestSafetyPosition_ExpectBuildFailure(
        &definition,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_IDENTITY_INVALID);
    TEST_CHECK(result == 0U);
    definition = TestSafetyPosition_MakeDefinition();
    definition.coordinate_contract_generation =
        SAFETY_POSITION_COORDINATE_CANDIDATE_GENERATION_TERMINAL;
    result = TestSafetyPosition_ExpectBuildFailure(
        &definition,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_IDENTITY_INVALID);
    TEST_CHECK(result == 0U);
    definition = TestSafetyPosition_MakeDefinition();
    definition.coordinate_contract_generation = UINT32_MAX;
    result = TestSafetyPosition_ExpectBuildFailure(
        &definition,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_IDENTITY_INVALID);
    TEST_CHECK(result == 0U);
    definition = TestSafetyPosition_MakeDefinition();
    definition.engineering_unit_contract_id = 0U;
    result = TestSafetyPosition_ExpectBuildFailure(
        &definition,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_IDENTITY_INVALID);
    TEST_CHECK(result == 0U);
    definition = TestSafetyPosition_MakeDefinition();
    definition.engineering_unit_contract_id = UINT32_MAX;
    result = TestSafetyPosition_ExpectBuildFailure(
        &definition,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_IDENTITY_INVALID);
    TEST_CHECK(result == 0U);

    definition = TestSafetyPosition_MakeDefinition();
    definition.raw_baseline_receipt_tag = 0U;
    result = TestSafetyPosition_ExpectBuildFailure(
        &definition,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_BASELINE_INVALID);
    TEST_CHECK(result == 0U);
    definition = TestSafetyPosition_MakeDefinition();
    definition.raw_baseline_receipt_tag = UINT32_MAX;
    result = TestSafetyPosition_ExpectBuildFailure(
        &definition,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_BASELINE_INVALID);
    TEST_CHECK(result == 0U);
    definition = TestSafetyPosition_MakeDefinition();
    definition.raw_baseline_count = definition.raw_min_count - 1;
    result = TestSafetyPosition_ExpectBuildFailure(
        &definition,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_BASELINE_INVALID);
    TEST_CHECK(result == 0U);
    definition = TestSafetyPosition_MakeDefinition();
    definition.engineering_origin = definition.engineering_max + INT64_C(1);
    result = TestSafetyPosition_ExpectBuildFailure(
        &definition,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_BASELINE_INVALID);
    TEST_CHECK(result == 0U);

    definition = TestSafetyPosition_MakeDefinition();
    definition.polarity = 0;
    result = TestSafetyPosition_ExpectBuildFailure(
        &definition,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_CONVERSION_INVALID);
    TEST_CHECK(result == 0U);
    definition = TestSafetyPosition_MakeDefinition();
    definition.scale_numerator = 0U;
    result = TestSafetyPosition_ExpectBuildFailure(
        &definition,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_CONVERSION_INVALID);
    TEST_CHECK(result == 0U);
    definition = TestSafetyPosition_MakeDefinition();
    definition.scale_denominator = 0U;
    result = TestSafetyPosition_ExpectBuildFailure(
        &definition,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_CONVERSION_INVALID);
    TEST_CHECK(result == 0U);
    definition = TestSafetyPosition_MakeDefinition();
    definition.rounding_rule = 1U;
    result = TestSafetyPosition_ExpectBuildFailure(
        &definition,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_CONVERSION_INVALID);
    TEST_CHECK(result == 0U);
    definition = TestSafetyPosition_MakeDefinition();
    definition.reserved_zero = 1U;
    result = TestSafetyPosition_ExpectBuildFailure(
        &definition,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_CONVERSION_INVALID);
    TEST_CHECK(result == 0U);

    definition = TestSafetyPosition_MakeDefinition();
    definition.raw_min_count = definition.raw_max_count;
    definition.raw_baseline_count = definition.raw_max_count;
    result = TestSafetyPosition_ExpectBuildFailure(
        &definition,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_BOUNDS_INVALID);
    TEST_CHECK(result == 0U);
    definition = TestSafetyPosition_MakeDefinition();
    definition.engineering_min = definition.engineering_max;
    definition.engineering_origin = definition.engineering_max;
    result = TestSafetyPosition_ExpectBuildFailure(
        &definition,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_BOUNDS_INVALID);
    TEST_CHECK(result == 0U);
    return 0U;
}

/* 验证合同、位置源和基线身份错配，以及逐样本 generation/receipt 传播。 */
static uint32_t TestSafetyPosition_IdentityAndPropagation(void)
{
    SafetyPositionCoordinateCandidateDefinition definition =
        TestSafetyPosition_MakeDefinition();
    SafetyPositionCoordinateCandidate contract;
    SafetyPositionCoordinateCandidate damaged_contract;
    SafetyPositionCoordinateCandidateRawSample sample;
    SafetyPositionCoordinateCandidateValue value;
    uint32_t result;

    TEST_CHECK(SafetyPositionCoordinateCandidate_Build(
                   &definition, &contract) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    sample = TestSafetyPosition_MakeSample(&contract, 0);

    sample.coordinate_contract_id++;
    result = TestSafetyPosition_ExpectConvertFailure(
        &contract,
        &sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_CONTRACT_IDENTITY_MISMATCH);
    TEST_CHECK(result == 0U);
    sample = TestSafetyPosition_MakeSample(&contract, 0);
    sample.coordinate_contract_generation++;
    result = TestSafetyPosition_ExpectConvertFailure(
        &contract,
        &sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_CONTRACT_IDENTITY_MISMATCH);
    TEST_CHECK(result == 0U);
    sample = TestSafetyPosition_MakeSample(&contract, 0);
    sample.position_count_mode =
        (uint32_t)SAFETY_POSITION_COORDINATE_CANDIDATE_COUNT_MODE_MOTOR;
    result = TestSafetyPosition_ExpectConvertFailure(
        &contract,
        &sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_SOURCE_IDENTITY_MISMATCH);
    TEST_CHECK(result == 0U);
    sample = TestSafetyPosition_MakeSample(&contract, 0);
    sample.position_source_identity++;
    result = TestSafetyPosition_ExpectConvertFailure(
        &contract,
        &sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_SOURCE_IDENTITY_MISMATCH);
    TEST_CHECK(result == 0U);
    sample = TestSafetyPosition_MakeSample(&contract, 0);
    sample.raw_baseline_receipt_tag++;
    result = TestSafetyPosition_ExpectConvertFailure(
        &contract,
        &sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_BASELINE_RECEIPT_MISMATCH);
    TEST_CHECK(result == 0U);

    sample = TestSafetyPosition_MakeSample(&contract, 0);
    sample.position_generation = 0U;
    result = TestSafetyPosition_ExpectConvertFailure(
        &contract,
        &sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_SAMPLE_IDENTITY_INVALID);
    TEST_CHECK(result == 0U);
    sample = TestSafetyPosition_MakeSample(&contract, 0);
    sample.position_generation =
        SAFETY_POSITION_COORDINATE_CANDIDATE_GENERATION_TERMINAL;
    result = TestSafetyPosition_ExpectConvertFailure(
        &contract,
        &sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_SAMPLE_IDENTITY_INVALID);
    TEST_CHECK(result == 0U);
    sample = TestSafetyPosition_MakeSample(&contract, 0);
    sample.position_generation = UINT32_MAX;
    result = TestSafetyPosition_ExpectConvertFailure(
        &contract,
        &sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_SAMPLE_IDENTITY_INVALID);
    TEST_CHECK(result == 0U);
    sample = TestSafetyPosition_MakeSample(&contract, 0);
    sample.position_source_identity = UINT64_C(0);
    result = TestSafetyPosition_ExpectConvertFailure(
        &contract,
        &sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_SAMPLE_IDENTITY_INVALID);
    TEST_CHECK(result == 0U);
    sample = TestSafetyPosition_MakeSample(&contract, 0);
    sample.position_source_identity = UINT64_MAX;
    result = TestSafetyPosition_ExpectConvertFailure(
        &contract,
        &sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_SAMPLE_IDENTITY_INVALID);
    TEST_CHECK(result == 0U);
    sample = TestSafetyPosition_MakeSample(&contract, 0);
    sample.coordinate_contract_id = 0U;
    result = TestSafetyPosition_ExpectConvertFailure(
        &contract,
        &sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_SAMPLE_IDENTITY_INVALID);
    TEST_CHECK(result == 0U);
    sample = TestSafetyPosition_MakeSample(&contract, 0);
    sample.coordinate_contract_id = UINT32_MAX;
    result = TestSafetyPosition_ExpectConvertFailure(
        &contract,
        &sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_SAMPLE_IDENTITY_INVALID);
    TEST_CHECK(result == 0U);
    sample = TestSafetyPosition_MakeSample(&contract, 0);
    sample.coordinate_contract_generation = 0U;
    result = TestSafetyPosition_ExpectConvertFailure(
        &contract,
        &sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_SAMPLE_IDENTITY_INVALID);
    TEST_CHECK(result == 0U);
    sample = TestSafetyPosition_MakeSample(&contract, 0);
    sample.coordinate_contract_generation =
        SAFETY_POSITION_COORDINATE_CANDIDATE_GENERATION_TERMINAL;
    result = TestSafetyPosition_ExpectConvertFailure(
        &contract,
        &sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_SAMPLE_IDENTITY_INVALID);
    TEST_CHECK(result == 0U);
    sample = TestSafetyPosition_MakeSample(&contract, 0);
    sample.coordinate_contract_generation = UINT32_MAX;
    result = TestSafetyPosition_ExpectConvertFailure(
        &contract,
        &sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_SAMPLE_IDENTITY_INVALID);
    TEST_CHECK(result == 0U);
    sample = TestSafetyPosition_MakeSample(&contract, 0);
    sample.position_count_mode = 2U;
    result = TestSafetyPosition_ExpectConvertFailure(
        &contract,
        &sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_SAMPLE_IDENTITY_INVALID);
    TEST_CHECK(result == 0U);
    sample = TestSafetyPosition_MakeSample(&contract, 0);
    sample.position_value_receipt_tag = 0U;
    result = TestSafetyPosition_ExpectConvertFailure(
        &contract,
        &sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_SAMPLE_IDENTITY_INVALID);
    TEST_CHECK(result == 0U);
    sample = TestSafetyPosition_MakeSample(&contract, 0);
    sample.position_value_receipt_tag = UINT32_MAX;
    result = TestSafetyPosition_ExpectConvertFailure(
        &contract,
        &sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_SAMPLE_IDENTITY_INVALID);
    TEST_CHECK(result == 0U);
    sample = TestSafetyPosition_MakeSample(&contract, 0);
    sample.raw_baseline_receipt_tag = 0U;
    result = TestSafetyPosition_ExpectConvertFailure(
        &contract,
        &sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_SAMPLE_IDENTITY_INVALID);
    TEST_CHECK(result == 0U);
    sample = TestSafetyPosition_MakeSample(&contract, 0);
    sample.raw_baseline_receipt_tag = UINT32_MAX;
    result = TestSafetyPosition_ExpectConvertFailure(
        &contract,
        &sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_SAMPLE_IDENTITY_INVALID);
    TEST_CHECK(result == 0U);
    sample = TestSafetyPosition_MakeSample(&contract, 0);
    sample.reserved_zero = 1U;
    result = TestSafetyPosition_ExpectConvertFailure(
        &contract,
        &sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_SAMPLE_IDENTITY_INVALID);
    TEST_CHECK(result == 0U);

    sample = TestSafetyPosition_MakeSample(&contract, 0);
    sample.position_generation = 29U;
    sample.position_value_receipt_tag = 31U;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &contract, &sample, &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(value.position_generation == 29U);
    TEST_CHECK(value.position_value_receipt_tag == 31U);

    damaged_contract = contract;
    damaged_contract.definition.scale_numerator++;
    result = TestSafetyPosition_ExpectConvertFailure(
        &damaged_contract,
        &sample,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_CONTRACT_INVALID);
    TEST_CHECK(result == 0U);
    return 0U;
}

/* 验证单位合同匹配和 int64_t 到 int32_t 的显式可表示性边界。 */
static uint32_t TestSafetyPosition_CheckedInt32Narrowing(void)
{
    SafetyPositionCoordinateCandidateDefinition definition =
        TestSafetyPosition_MakeDefinition();
    SafetyPositionCoordinateCandidate contract;
    SafetyPositionCoordinateCandidate damaged_contract;
    SafetyPositionCoordinateCandidateRawSample sample;
    SafetyPositionCoordinateCandidateValue value;
    SafetyPositionCoordinateCandidateValue damaged_value;
    TestSafetyPositionConvertOverlapArena arena;
    TestSafetyPositionConvertOverlapArena before;
    int32_t engineering_value;
    uint32_t result;

    TEST_CHECK(SafetyPositionCoordinateCandidate_Build(
                   &definition, &contract) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    sample = TestSafetyPosition_MakeSample(&contract, -9);
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &contract, &sample, &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    engineering_value = 0;
    TEST_CHECK(
        SafetyPositionCoordinateCandidate_NarrowEngineeringValueToInt32(
            &contract,
            &value,
            definition.engineering_unit_contract_id,
            &engineering_value) ==
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(engineering_value == -97);

    result = TestSafetyPosition_ExpectNarrowFailure(
        &contract,
        &value,
        definition.engineering_unit_contract_id + 1U,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_UNIT_CONTRACT_MISMATCH);
    TEST_CHECK(result == 0U);
    result = TestSafetyPosition_ExpectNarrowFailure(
        &contract,
        &value,
        0U,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_UNIT_CONTRACT_MISMATCH);
    TEST_CHECK(result == 0U);
    result = TestSafetyPosition_ExpectNarrowFailure(
        &contract,
        &value,
        UINT32_MAX,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_UNIT_CONTRACT_MISMATCH);
    TEST_CHECK(result == 0U);

    damaged_value = value;
    damaged_value.engineering_value++;
    result = TestSafetyPosition_ExpectNarrowFailure(
        &contract,
        &damaged_value,
        definition.engineering_unit_contract_id,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_VALUE_INVALID);
    TEST_CHECK(result == 0U);
    damaged_contract = contract;
    damaged_contract.contract_crc32c++;
    result = TestSafetyPosition_ExpectNarrowFailure(
        &damaged_contract,
        &value,
        definition.engineering_unit_contract_id,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_VALUE_INVALID);
    TEST_CHECK(result == 0U);

    definition = TestSafetyPosition_MakeDefinition();
    definition.engineering_origin = (int64_t)INT32_MAX;
    definition.engineering_min = (int64_t)INT32_MIN;
    definition.engineering_max = (int64_t)INT32_MAX;
    definition.raw_baseline_count = -10;
    definition.raw_min_count = -11;
    definition.raw_max_count = -10;
    definition.scale_numerator = 1U;
    definition.scale_denominator = 1U;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Build(
                   &definition, &contract) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    sample = TestSafetyPosition_MakeSample(&contract, -10);
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &contract, &sample, &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    engineering_value = 0;
    TEST_CHECK(
        SafetyPositionCoordinateCandidate_NarrowEngineeringValueToInt32(
            &contract,
            &value,
            definition.engineering_unit_contract_id,
            &engineering_value) ==
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(engineering_value == INT32_MAX);

    definition.engineering_origin = (int64_t)INT32_MIN;
    definition.raw_baseline_count = -10;
    definition.raw_min_count = -10;
    definition.raw_max_count = -9;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Build(
                   &definition, &contract) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    sample = TestSafetyPosition_MakeSample(&contract, -10);
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &contract, &sample, &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    engineering_value = 0;
    TEST_CHECK(
        SafetyPositionCoordinateCandidate_NarrowEngineeringValueToInt32(
            &contract,
            &value,
            definition.engineering_unit_contract_id,
            &engineering_value) ==
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(engineering_value == INT32_MIN);

    definition.engineering_origin = (int64_t)INT32_MAX + INT64_C(1);
    definition.engineering_min = definition.engineering_origin;
    definition.engineering_max = definition.engineering_origin + INT64_C(1);
    definition.raw_baseline_count = 0;
    definition.raw_min_count = 0;
    definition.raw_max_count = 1;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Build(
                   &definition, &contract) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    sample = TestSafetyPosition_MakeSample(&contract, 0);
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &contract, &sample, &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    result = TestSafetyPosition_ExpectNarrowFailure(
        &contract,
        &value,
        definition.engineering_unit_contract_id,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INT32_OUT_OF_RANGE);
    TEST_CHECK(result == 0U);

    definition.engineering_origin = (int64_t)INT32_MIN - INT64_C(1);
    definition.engineering_min = definition.engineering_origin - INT64_C(1);
    definition.engineering_max = definition.engineering_origin;
    definition.raw_baseline_count = 1;
    definition.raw_min_count = 0;
    definition.raw_max_count = 1;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Build(
                   &definition, &contract) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    sample = TestSafetyPosition_MakeSample(&contract, 1);
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &contract, &sample, &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    result = TestSafetyPosition_ExpectNarrowFailure(
        &contract,
        &value,
        definition.engineering_unit_contract_id,
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INT32_OUT_OF_RANGE);
    TEST_CHECK(result == 0U);

    TEST_CHECK(
        SafetyPositionCoordinateCandidate_NarrowEngineeringValueToInt32(
            &contract,
            &value,
            definition.engineering_unit_contract_id,
            NULL) ==
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    engineering_value = INT32_C(0x12345678);
    TEST_CHECK(
        SafetyPositionCoordinateCandidate_NarrowEngineeringValueToInt32(
            NULL,
            &value,
            definition.engineering_unit_contract_id,
            &engineering_value) ==
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(engineering_value == 0);
    engineering_value = INT32_C(0x12345678);
    TEST_CHECK(
        SafetyPositionCoordinateCandidate_NarrowEngineeringValueToInt32(
            &contract,
            NULL,
            definition.engineering_unit_contract_id,
            &engineering_value) ==
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(engineering_value == 0);

    (void)memset(&arena, 0x5D, sizeof(arena));
    before = arena;
    engineering_value = INT32_C(0x12345678);
    TEST_CHECK(
        SafetyPositionCoordinateCandidate_NarrowEngineeringValueToInt32(
            &arena.contract,
            &arena.value,
            definition.engineering_unit_contract_id,
            &engineering_value) ==
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyPosition_BytesEqual(&arena, &before, sizeof(arena)));
    TEST_CHECK(engineering_value == INT32_C(0x12345678));

    (void)memset(&arena, 0x6B, sizeof(arena));
    before = arena;
    TEST_CHECK(
        SafetyPositionCoordinateCandidate_NarrowEngineeringValueToInt32(
            &arena.contract,
            &value,
            definition.engineering_unit_contract_id,
            &arena.contract.definition.raw_baseline_count) ==
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyPosition_BytesEqual(&arena, &before, sizeof(arena)));

    (void)memset(&arena, 0x7C, sizeof(arena));
    before = arena;
    TEST_CHECK(
        SafetyPositionCoordinateCandidate_NarrowEngineeringValueToInt32(
            &contract,
            &arena.value,
            definition.engineering_unit_contract_id,
            &arena.value.position_raw_count) ==
        SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyPosition_BytesEqual(&arena, &before, sizeof(arena)));
    return 0U;
}

/* 验证未重封和人工重封后的合同或结果语义损坏均被拒绝。 */
static uint32_t TestSafetyPosition_IntegrityAndSemanticDamage(void)
{
    SafetyPositionCoordinateCandidateDefinition definition =
        TestSafetyPosition_MakeDefinition();
    SafetyPositionCoordinateCandidate contract;
    SafetyPositionCoordinateCandidate damaged_contract;
    SafetyPositionCoordinateCandidateRawSample sample;
    SafetyPositionCoordinateCandidateValue value;
    SafetyPositionCoordinateCandidateValue damaged_value;

    TEST_CHECK(SafetyPositionCoordinateCandidate_Build(
                   &definition, &contract) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    sample = TestSafetyPosition_MakeSample(&contract, 1);
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &contract, &sample, &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);

    damaged_contract = contract;
    damaged_contract.definition.raw_baseline_count++;
    TEST_CHECK(!SafetyPositionCoordinateCandidate_IsValid(
        &damaged_contract));
    damaged_contract = contract;
    damaged_contract.definition.position_source_auto_switch = 1U;
    damaged_contract.contract_crc32c =
        SafetyPositionCoordinateCandidate_CalculateContractCrc(
            &damaged_contract);
    damaged_contract.contract_crc32c_inverse =
        ~damaged_contract.contract_crc32c;
    TEST_CHECK(!SafetyPositionCoordinateCandidate_IsValid(
        &damaged_contract));

    damaged_value = value;
    damaged_value.engineering_value++;
    TEST_CHECK(!SafetyPositionCoordinateCandidate_ValueMatches(
        &contract, &damaged_value));
    damaged_value = value;
    damaged_value.engineering_value++;
    damaged_value.value_crc32c =
        SafetyPositionCoordinateCandidate_CalculateValueCrc(&damaged_value);
    damaged_value.value_crc32c_inverse = ~damaged_value.value_crc32c;
    TEST_CHECK(!SafetyPositionCoordinateCandidate_ValueMatches(
        &contract, &damaged_value));
    damaged_value = value;
    damaged_value.coordinate_contract_id++;
    damaged_value.value_crc32c =
        SafetyPositionCoordinateCandidate_CalculateValueCrc(&damaged_value);
    damaged_value.value_crc32c_inverse = ~damaged_value.value_crc32c;
    TEST_CHECK(!SafetyPositionCoordinateCandidate_ValueMatches(
        &contract, &damaged_value));
    damaged_value = value;
    damaged_value.reserved_zero_a = 1U;
    damaged_value.value_crc32c =
        SafetyPositionCoordinateCandidate_CalculateValueCrc(&damaged_value);
    damaged_value.value_crc32c_inverse = ~damaged_value.value_crc32c;
    TEST_CHECK(!SafetyPositionCoordinateCandidate_ValueMatches(
        &contract, &damaged_value));
    return 0U;
}

/* 验证 Build 的精确和双向部分重叠在首次对象内容读写前拒绝。 */
static uint32_t TestSafetyPosition_BuildOverlap(void)
{
    TestSafetyPositionBuildOverlapArena arena;
    TestSafetyPositionBuildOverlapArena before;

    (void)memset(&arena, 0x5A, sizeof(arena));
    before = arena;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Build(
                   &arena.definition, &arena.contract) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyPosition_BytesEqual(
        &arena, &before, sizeof(arena)));

    (void)memset(&arena, 0xA5, sizeof(arena));
    before = arena;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Build(
                   &arena.definition,
                   &arena.shifted_contract.value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyPosition_BytesEqual(
        &arena, &before, sizeof(arena)));

    (void)memset(&arena, 0x3C, sizeof(arena));
    before = arena;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Build(
                   &arena.shifted_definition.value,
                   &arena.contract) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyPosition_BytesEqual(
        &arena, &before, sizeof(arena)));
    return 0U;
}

/* 验证 Convert 三个无序对象对的精确和双向部分重叠均完整保持。 */
static uint32_t TestSafetyPosition_ConvertOverlap(void)
{
    TestSafetyPositionConvertOverlapArena arena;
    TestSafetyPositionConvertOverlapArena before;
    SafetyPositionCoordinateCandidate contract;
    SafetyPositionCoordinateCandidateRawSample sample;
    SafetyPositionCoordinateCandidateValue value;
    SafetyPositionCoordinateCandidateDefinition definition =
        TestSafetyPosition_MakeDefinition();
    SafetyPositionCoordinateCandidateRawSample sample_before;
    SafetyPositionCoordinateCandidateValue value_before;
    SafetyPositionCoordinateCandidate contract_before;

    TEST_CHECK(SafetyPositionCoordinateCandidate_Build(
                   &definition, &contract) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    sample = TestSafetyPosition_MakeSample(&contract, 0);
    (void)memset(&value, 0xC3, sizeof(value));

    (void)memset(&arena, 0x11, sizeof(arena));
    before = arena;
    value_before = value;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &arena.contract, &arena.sample, &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyPosition_BytesEqual(&arena, &before, sizeof(arena)));
    TEST_CHECK(TestSafetyPosition_BytesEqual(
        &value, &value_before, sizeof(value)));

    (void)memset(&arena, 0x22, sizeof(arena));
    before = arena;
    value_before = value;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &arena.contract,
                   &arena.shifted_sample.value,
                   &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyPosition_BytesEqual(&arena, &before, sizeof(arena)));
    TEST_CHECK(TestSafetyPosition_BytesEqual(
        &value, &value_before, sizeof(value)));

    (void)memset(&arena, 0x33, sizeof(arena));
    before = arena;
    value_before = value;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &arena.shifted_contract.value,
                   &arena.sample,
                   &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyPosition_BytesEqual(&arena, &before, sizeof(arena)));
    TEST_CHECK(TestSafetyPosition_BytesEqual(
        &value, &value_before, sizeof(value)));

    (void)memset(&arena, 0x44, sizeof(arena));
    before = arena;
    sample_before = sample;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &arena.contract, &sample, &arena.value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyPosition_BytesEqual(&arena, &before, sizeof(arena)));
    TEST_CHECK(TestSafetyPosition_BytesEqual(
        &sample, &sample_before, sizeof(sample)));

    (void)memset(&arena, 0x55, sizeof(arena));
    before = arena;
    sample_before = sample;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &arena.contract,
                   &sample,
                   &arena.shifted_value.value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyPosition_BytesEqual(&arena, &before, sizeof(arena)));
    TEST_CHECK(TestSafetyPosition_BytesEqual(
        &sample, &sample_before, sizeof(sample)));

    (void)memset(&arena, 0x66, sizeof(arena));
    before = arena;
    sample_before = sample;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &arena.shifted_contract.value,
                   &sample,
                   &arena.value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyPosition_BytesEqual(&arena, &before, sizeof(arena)));
    TEST_CHECK(TestSafetyPosition_BytesEqual(
        &sample, &sample_before, sizeof(sample)));

    (void)memset(&arena, 0x77, sizeof(arena));
    before = arena;
    contract_before = contract;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &contract, &arena.sample, &arena.value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyPosition_BytesEqual(&arena, &before, sizeof(arena)));
    TEST_CHECK(TestSafetyPosition_BytesEqual(
        &contract, &contract_before, sizeof(contract)));

    (void)memset(&arena, 0x88, sizeof(arena));
    before = arena;
    contract_before = contract;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &contract,
                   &arena.sample,
                   &arena.shifted_value.value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyPosition_BytesEqual(&arena, &before, sizeof(arena)));
    TEST_CHECK(TestSafetyPosition_BytesEqual(
        &contract, &contract_before, sizeof(contract)));

    (void)memset(&arena, 0x99, sizeof(arena));
    before = arena;
    contract_before = contract;
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &contract,
                   &arena.shifted_sample.value,
                   &arena.value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyPosition_BytesEqual(&arena, &before, sizeof(arena)));
    TEST_CHECK(TestSafetyPosition_BytesEqual(
        &contract, &contract_before, sizeof(contract)));
    return 0U;
}

/* 验证 ValueMatches 的两个输入精确和双向部分重叠均拒绝。 */
static uint32_t TestSafetyPosition_ValueMatchesOverlap(void)
{
    TestSafetyPositionConvertOverlapArena arena;
    TestSafetyPositionConvertOverlapArena before;

    (void)memset(&arena, 0x19, sizeof(arena));
    before = arena;
    TEST_CHECK(!SafetyPositionCoordinateCandidate_ValueMatches(
        &arena.contract, &arena.value));
    TEST_CHECK(TestSafetyPosition_BytesEqual(&arena, &before, sizeof(arena)));

    (void)memset(&arena, 0x29, sizeof(arena));
    before = arena;
    TEST_CHECK(!SafetyPositionCoordinateCandidate_ValueMatches(
        &arena.contract, &arena.shifted_value.value));
    TEST_CHECK(TestSafetyPosition_BytesEqual(&arena, &before, sizeof(arena)));

    (void)memset(&arena, 0x39, sizeof(arena));
    before = arena;
    TEST_CHECK(!SafetyPositionCoordinateCandidate_ValueMatches(
        &arena.shifted_contract.value, &arena.value));
    TEST_CHECK(TestSafetyPosition_BytesEqual(&arena, &before, sizeof(arena)));
    return 0U;
}

/* 验证空参数和非重叠失败路径清零独立输出。 */
static uint32_t TestSafetyPosition_NullAndFailureClearing(void)
{
    SafetyPositionCoordinateCandidateDefinition definition =
        TestSafetyPosition_MakeDefinition();
    SafetyPositionCoordinateCandidate contract;
    SafetyPositionCoordinateCandidateRawSample sample;
    SafetyPositionCoordinateCandidateValue value;

    TEST_CHECK(SafetyPositionCoordinateCandidate_Build(
                   &definition, NULL) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    (void)memset(&contract, 0xA5, sizeof(contract));
    TEST_CHECK(SafetyPositionCoordinateCandidate_Build(NULL, &contract) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyPosition_IsZero(&contract, sizeof(contract)));
    TEST_CHECK(!SafetyPositionCoordinateCandidate_IsValid(NULL));

    TEST_CHECK(SafetyPositionCoordinateCandidate_Build(
                   &definition, &contract) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    sample = TestSafetyPosition_MakeSample(&contract, 0);
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &contract, &sample, NULL) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    (void)memset(&value, 0xA5, sizeof(value));
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   NULL, &sample, &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyPosition_IsZero(&value, sizeof(value)));
    (void)memset(&value, 0xA5, sizeof(value));
    TEST_CHECK(SafetyPositionCoordinateCandidate_Convert(
                   &contract, NULL, &value) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyPosition_IsZero(&value, sizeof(value)));
    TEST_CHECK(!SafetyPositionCoordinateCandidate_ValueMatches(NULL, &value));
    TEST_CHECK(!SafetyPositionCoordinateCandidate_ValueMatches(
        &contract, NULL));
    return 0U;
}

/* 依次执行全部坐标合同用例并返回首个失败源码行。 */
int main(void)
{
    uint32_t result;

    result = TestSafetyPosition_ProductArithmetic();
    if (result == 0U) {
        result = TestSafetyPosition_LayoutGoldenAndBinding();
    }
    if (result == 0U) {
        result = TestSafetyPosition_CrcFieldCoverage();
    }
    if (result == 0U) {
        result = TestSafetyPosition_ModesAndPolarities();
    }
    if (result == 0U) {
        result = TestSafetyPosition_NegativeRounding();
    }
    if (result == 0U) {
        result = TestSafetyPosition_ExtremesAndBounds();
    }
    if (result == 0U) {
        result = TestSafetyPosition_InvalidDefinitions();
    }
    if (result == 0U) {
        result = TestSafetyPosition_IdentityAndPropagation();
    }
    if (result == 0U) {
        result = TestSafetyPosition_CheckedInt32Narrowing();
    }
    if (result == 0U) {
        result = TestSafetyPosition_IntegrityAndSemanticDamage();
    }
    if (result == 0U) {
        result = TestSafetyPosition_BuildOverlap();
    }
    if (result == 0U) {
        result = TestSafetyPosition_ConvertOverlap();
    }
    if (result == 0U) {
        result = TestSafetyPosition_ValueMatchesOverlap();
    }
    if (result == 0U) {
        result = TestSafetyPosition_NullAndFailureClearing();
    }

    return (result == 0U) ? 0 : (int)result;
}
