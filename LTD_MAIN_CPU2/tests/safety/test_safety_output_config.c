/*
 * 测试职责：验证共用参数的严格兼容拒绝、同代冻结、数值转换和损坏封锁。
 * 证据边界：仅主机值对象；不访问 FRAM、菜单、GPIO 或 AD5421，不授予产品准入。
 */
#include "safety_output_config_candidate.h"
#include "safety_config_source_integrity.h"
#include "safety_ao_output.h"
#include "safety_relay_output.h"
#include "safety_output_targets.h"

#include <limits.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define TEST_CHECK(condition_) \
    do { if (!(condition_)) { return (uint32_t)__LINE__; } } while (0)

static const SafetyOutputConfigCandidate g_test_zero_output_config = {0};

_Static_assert(SAFETY_OUTPUT_CONFIG_CANDIDATE_RELAY_COUNT == 4UL,
               "all four safety relay channels must be covered");
_Static_assert(SAFETY_OUTPUT_CONFIG_CANDIDATE_RELAY_COUNT == SAFETY_OUTPUT_TARGETS_RELAY_COUNT,
               "output target composition must not omit a configured relay");

/* 模拟唯一参数发布方封印完整原值；语义用例必须先重封再调用真实构造。 */
static void TestOutputConfig_Seal(SafetyConfigSourceSnapshot *source)
{
    SafetyConfigSourceIntegrityPayload payload = {0};

    payload.oil_level_frequency_hz = source->oil_level_frequency_hz;
    payload.oil_level_hysteresis_threshold_hz_x10 = source->oil_level_hysteresis_threshold_hz_x10;
    payload.max_motor_speed_m_min_x100 = source->max_motor_speed_m_min_x100;
    payload.tank_height_01mm = source->tank_height_01mm;
    payload.blind_zone_01mm = source->blind_zone_01mm;
    payload.output = source->output;
    payload.requested_generation = source->commit.requested_generation;
    payload.completed_generation = source->commit.completed_generation;
    payload.persisted_crc = source->commit.persisted_crc;
    payload.redundancy_ok = source->commit.redundancy_ok;
    payload.generation_exhausted = source->commit.generation_exhausted;
    source->source_integrity_crc32c = SafetyConfigSourceIntegrity_Calculate(&payload);
    source->source_integrity_crc32c_inverse = ~source->source_integrity_crc32c;
}

/* 先填唯一完整源再封印并重建测量，不另签缩减输出源或伪造测量 CRC。 */
static bool TestOutputConfig_Fixture(
    SafetyConfigSourceSnapshot *source,
    SafetyConfigSnapshot *measurement)
{
    const SafetyConfigSourceSnapshot zero = {0};
    size_t channel;

    *source = zero;
    source->oil_level_frequency_hz = 5200U;
    source->oil_level_hysteresis_threshold_hz_x10 = 151U;
    source->max_motor_speed_m_min_x100 = 200U;
    source->tank_height_01mm = 200000U;
    source->blind_zone_01mm = 3000U;
    source->commit.requested_generation = 7U;
    source->commit.completed_generation = 7U;
    source->commit.persisted_crc = 0x12345678UL;
    source->commit.last_save_ok = 1U;
    source->commit.redundancy_ok = 1U;
    source->output.ao.work_mode = 1U;
    source->output.ao.current_mode = 2U;
    source->output.ao.output_source = 3U;
    source->output.ao.power_on_current_mA_x100 = 2200U;
    source->output.ao.fault_current_mA_x100 = 2200U;
    source->output.ao.range_0_01mm = 0;
    source->output.ao.range_100_01mm = 550000;
    for (channel = 0U; channel < SAFETY_OUTPUT_CONFIG_CANDIDATE_RELAY_COUNT; ++channel) {
        static const uint32_t selectors[4] = {3U, 6U, 1U, 4U};
        SafetyRelayConfigSourceValues *relay = &source->output.relay[channel];

        relay->operating_mode = 1U;
        relay->digital_source = selectors[channel];
        relay->contact_type = 1U;
        relay->alarm_mode = 1U;
        relay->error_value = 5U;
        relay->alarm_source = SAFETY_OUTPUT_CONFIG_CANDIDATE_RELAY_SOURCE_INTERFACE;
        relay->HH_alarm_value = 0x41480000UL;
        relay->H_alarm_value = 0x41200000UL;
        relay->L_alarm_value = 0xC1200000UL;
        relay->LL_alarm_value = 0xC1480000UL;
        relay->alarm_hysteresis = 0x3E800000UL;
    }
    TestOutputConfig_Seal(source);
    return SafetyConfigSnapshot_Build(source, measurement) == SAFETY_CONFIG_SNAPSHOT_RESULT_OK;
}

/* 验证失败原因准确、独立输出清零，而且不改写任何原参数。 */
static uint32_t TestOutputConfig_Reject(
    SafetyConfigSourceSnapshot *source,
    const SafetyConfigSnapshot *measurement,
    SafetyOutputConfigCandidateCode code,
    uint32_t channel,
    SafetyOutputConfigCandidateField field)
{
    SafetyOutputConfigCandidate output;
    SafetyConfigSourceSnapshot before;
    SafetyOutputConfigCandidateResult result;

    TestOutputConfig_Seal(source);
    before = *source;
    (void)memset(&output, 0xA5, sizeof(output));
    result = SafetyOutputConfigCandidate_Build(source, measurement, &output);
    TEST_CHECK(result.code == code);
    TEST_CHECK(result.relay_channel == channel);
    TEST_CHECK(result.field == field);
    TEST_CHECK(memcmp(&output, &g_test_zero_output_config, sizeof(output)) == 0);
    TEST_CHECK(memcmp(source, &before, sizeof(before)) == 0);
    return 0U;
}

/* 有效快照可用于 AO 值计算，但输入后来被编辑不会热更新当前会话。 */
static uint32_t TestOutputConfig_ValidAndFrozen(void)
{
    SafetyConfigSourceSnapshot source;
    SafetyConfigSnapshot measurement;
    SafetyOutputConfigCandidate output;
    SafetyOutputConfigCandidateResult result;
    SafetyAoOutputConfig ao;
    SafetyRelayOutputValue relay;
    uint32_t current = 0U;
    SafetyOutputTargetsInput target_input = {0};
    SafetyOutputTargets targets;
    size_t channel;

    TEST_CHECK(TestOutputConfig_Fixture(&source, &measurement));
    result = SafetyOutputConfigCandidate_Build(&source, &measurement, &output);
    TEST_CHECK(result.code == SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK);
    TEST_CHECK(result.relay_channel == 0U);
    TEST_CHECK(result.field == SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_NONE);
    TEST_CHECK(SafetyOutputConfigCandidate_IsValidForMeasurement(&output, &measurement));
    TEST_CHECK(output.relay[0].hh_threshold_01mm == 125);
    TEST_CHECK(output.relay[0].h_threshold_01mm == 100);
    TEST_CHECK(output.relay[0].l_threshold_01mm == -100);
    TEST_CHECK(output.relay[0].ll_threshold_01mm == -125);
    TEST_CHECK(output.relay[0].hysteresis_01mm == 3U);
    TEST_CHECK(output.relay[1].digital_source == 6U);
    TEST_CHECK(output.relay[2].digital_source == 1U);
    TEST_CHECK(output.relay[3].digital_source == 4U);
    source.output.ao.range_100_01mm = 123000;
    source.output.relay[0].alarm_mode = 0U;
    TEST_CHECK(output.ao.range_100_01mm == 550000);
    TEST_CHECK(SafetyOutputConfigCandidate_IsValidForMeasurement(&output, &measurement));
    ao.range_0_01mm = output.ao.range_0_01mm;
    ao.range_100_01mm = output.ao.range_100_01mm;
    TEST_CHECK(SafetyAoOutput_MapProcess(&ao, 275000, &current) ==
               SAFETY_AO_OUTPUT_RESULT_OK);
    TEST_CHECK(current == 12000U);
    TEST_CHECK(SafetyAoOutput_SelectTarget(
        SAFETY_AO_OUTPUT_MODE_FAULT, current, &current) ==
        SAFETY_AO_OUTPUT_RESULT_OK);
    TEST_CHECK(current == 22000U);
    /* 同一冻结配置只投影值字段，目标组合不重读后来已被编辑的参数源。 */
    target_input.mode = SAFETY_OUTPUT_TARGETS_MODE_PROCESS;
    target_input.ao_participation = output.ao_participation;
    target_input.value_01mm = 125;
    target_input.ao.range_0_01mm = output.ao.range_0_01mm;
    target_input.ao.range_100_01mm = output.ao.range_100_01mm;
    for (channel = 0U; channel < SAFETY_OUTPUT_TARGETS_RELAY_COUNT; ++channel) {
        target_input.relay[channel] = output.relay[channel];
    }
    TEST_CHECK(SafetyOutputTargets_Build(&target_input, &targets).code ==
        SAFETY_OUTPUT_TARGETS_RESULT_OK);
    TEST_CHECK(targets.current_mA_x1000 == 4004U);
    TEST_CHECK(targets.relay[0].target == SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM);
    TEST_CHECK(targets.relay[1].target == SAFETY_RELAY_OUTPUT_TARGET_CLOSED_NO_ALARM);
    TEST_CHECK(targets.relay[2].target == SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM);
    TEST_CHECK(targets.relay[3].target == SAFETY_RELAY_OUTPUT_TARGET_CLOSED_NO_ALARM);
    TEST_CHECK(SafetyRelayOutput_Evaluate(&output.relay[0], 125, 0U, &relay) ==
        SAFETY_RELAY_OUTPUT_RESULT_OK);
    TEST_CHECK(relay.target == SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM);
    TEST_CHECK(SafetyRelayOutput_Evaluate(&output.relay[1], 125, 0U, &relay) ==
        SAFETY_RELAY_OUTPUT_RESULT_OK);
    TEST_CHECK(relay.target == SAFETY_RELAY_OUTPUT_TARGET_CLOSED_NO_ALARM);
    TEST_CHECK(SafetyRelayOutput_SelectTarget(
        SAFETY_RELAY_OUTPUT_MODE_UNREADY, relay.target, &relay.target) ==
        SAFETY_RELAY_OUTPUT_RESULT_OK);
    TEST_CHECK(relay.target == SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM);
    TEST_CHECK(SafetyAoOutput_SelectTarget(
        SAFETY_AO_OUTPUT_MODE_UNREADY, UINT32_MAX, &current) ==
        SAFETY_AO_OUTPUT_RESULT_OK);
    TEST_CHECK(current == 22000U);
    return 0U;
}

/* 对四个通道分别注入旧选项、未知枚举和命令残留，拒绝位置不能串通道。 */
static uint32_t TestOutputConfig_Incompatible(void)
{
    static const struct {
        size_t offset;
        uint32_t bad;
        SafetyOutputConfigCandidateField field;
    } cases[] = {
        {offsetof(SafetyRelayConfigSourceValues, operating_mode), 0U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_WORK_MODE},
        {offsetof(SafetyRelayConfigSourceValues, operating_mode), 2U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_WORK_MODE},
        {offsetof(SafetyRelayConfigSourceValues, alarm_source), 0U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_SOURCE},
        {offsetof(SafetyRelayConfigSourceValues, alarm_source), 1U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_SOURCE},
        {offsetof(SafetyRelayConfigSourceValues, alarm_source), 2U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_SOURCE},
        {offsetof(SafetyRelayConfigSourceValues, alarm_source), 3U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_SOURCE},
        {offsetof(SafetyRelayConfigSourceValues, alarm_source), 4U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_SOURCE},
        {offsetof(SafetyRelayConfigSourceValues, alarm_source), 6U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_SOURCE},
        {offsetof(SafetyRelayConfigSourceValues, alarm_source), UINT32_MAX, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_SOURCE},
        {offsetof(SafetyRelayConfigSourceValues, contact_type), 0U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_CONTACT},
        {offsetof(SafetyRelayConfigSourceValues, contact_type), 2U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_CONTACT},
        {offsetof(SafetyRelayConfigSourceValues, alarm_mode), 0U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_ALARM_MODE},
        {offsetof(SafetyRelayConfigSourceValues, alarm_mode), 2U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_ALARM_MODE},
        {offsetof(SafetyRelayConfigSourceValues, alarm_mode), UINT32_MAX, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_ALARM_MODE},
        {offsetof(SafetyRelayConfigSourceValues, digital_source), 0U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_DIGITAL},
        {offsetof(SafetyRelayConfigSourceValues, digital_source), 8U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_DIGITAL},
        {offsetof(SafetyRelayConfigSourceValues, error_value), 0U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_ERROR_VALUE},
        {offsetof(SafetyRelayConfigSourceValues, error_value), 1U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_ERROR_VALUE},
        {offsetof(SafetyRelayConfigSourceValues, error_value), 2U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_ERROR_VALUE},
        {offsetof(SafetyRelayConfigSourceValues, error_value), 3U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_ERROR_VALUE},
        {offsetof(SafetyRelayConfigSourceValues, error_value), 4U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_ERROR_VALUE},
        {offsetof(SafetyRelayConfigSourceValues, error_value), 6U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_ERROR_VALUE},
        {offsetof(SafetyRelayConfigSourceValues, damping_factor), 1U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_DAMPING},
        {offsetof(SafetyRelayConfigSourceValues, clear_alarm), 1U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_CLEAR},
        {offsetof(SafetyRelayConfigSourceValues, clear_alarm), UINT32_MAX, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_CLEAR}
    };
    size_t channel;
    size_t index;

    for (channel = 0U; channel < SAFETY_OUTPUT_CONFIG_CANDIDATE_RELAY_COUNT; ++channel) {
        for (index = 0U; index < (sizeof(cases) / sizeof(cases[0])); ++index) {
            SafetyConfigSourceSnapshot source;
            SafetyConfigSnapshot measurement;
            unsigned char *bytes;

            TEST_CHECK(TestOutputConfig_Fixture(&source, &measurement));
            bytes = (unsigned char *)&source.output.relay[channel];
            (void)memcpy(&bytes[cases[index].offset], &cases[index].bad, sizeof(uint32_t));
            TEST_CHECK(TestOutputConfig_Reject(&source, &measurement,
                SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_RELAY_INCOMPATIBLE,
                (uint32_t)channel + 1U, cases[index].field) == 0U);
        }
    }
    return 0U;
}

/* 有限值边界、负数半格、正负零及微小倒序均按明确规则处理。 */
static uint32_t TestOutputConfig_Numeric(void)
{
    static const struct { uint32_t raw; int32_t expected; bool valid; } cases[] = {
        {0U, 0, true}, {0x80000000UL, 0, true},
        {1U, 0, true}, {0x80000001UL, 0, true},
        {0x3E800000UL, 3, true}, {0xBE800000UL, -3, true},
        {0x3F000000UL, 5, true}, {0xBF000000UL, -5, true},
        {0x4D4CCCCCUL, 2147483520, true},
        {0xCD4CCCCCUL, -2147483520, true},
        {0x4D4CCCCDUL, 0, false}, {0xCD4CCCCDUL, 0, false},
        {0x7F800000UL, 0, false}, {0xFF800000UL, 0, false},
        {0x7FC00000UL, 0, false}, {0x7F7FFFFFUL, 0, false}
    };
    size_t index;
    SafetyConfigSourceSnapshot source;
    SafetyConfigSnapshot measurement;
    SafetyOutputConfigCandidate output;

    for (index = 0U; index < (sizeof(cases) / sizeof(cases[0])); ++index) {
        SafetyOutputConfigCandidateResult result;

        TEST_CHECK(TestOutputConfig_Fixture(&source, &measurement));
        source.output.relay[0].HH_alarm_value = cases[index].raw;
        source.output.relay[0].H_alarm_value = cases[index].raw;
        source.output.relay[0].L_alarm_value = cases[index].raw;
        source.output.relay[0].LL_alarm_value = cases[index].raw;
        TestOutputConfig_Seal(&source);
        result = SafetyOutputConfigCandidate_Build(&source, &measurement, &output);
        if (cases[index].valid) {
            TEST_CHECK(result.code == SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK);
            TEST_CHECK(output.relay[0].hh_threshold_01mm == cases[index].expected);
        } else {
            TEST_CHECK(result.code == SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_VALUE_INVALID);
            TEST_CHECK(result.field == SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_HH);
        }
    }
    TEST_CHECK(TestOutputConfig_Fixture(&source, &measurement));
    source.output.relay[1].HH_alarm_value = 0x41200000UL;
    source.output.relay[1].H_alarm_value = 0x41200001UL;
    TEST_CHECK(TestOutputConfig_Reject(&source, &measurement,
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_VALUE_INVALID, 2U,
        SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_THRESHOLD_ORDER) == 0U);
    TEST_CHECK(TestOutputConfig_Fixture(&source, &measurement));
    source.output.relay[1].alarm_hysteresis = 0x80000001UL;
    TEST_CHECK(TestOutputConfig_Reject(&source, &measurement,
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_VALUE_INVALID, 2U,
        SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_HYSTERESIS) == 0U);
    source.output.relay[1].alarm_hysteresis = 0x80000000UL;
    TestOutputConfig_Seal(&source);
    TEST_CHECK(SafetyOutputConfigCandidate_Build(&source, &measurement, &output).code ==
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK);
    source.output.ao.range_100_01mm = source.output.ao.range_0_01mm;
    TEST_CHECK(TestOutputConfig_Reject(&source, &measurement,
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_VALUE_INVALID, 0U,
        SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_RANGE) == 0U);
    source.output.ao.range_100_01mm = -100;
    TestOutputConfig_Seal(&source);
    TEST_CHECK(SafetyOutputConfigCandidate_Build(&source, &measurement, &output).code ==
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK);
    return 0U;
}

/* 提交健康、源身份和输出封印独立检查；全部单比特损坏必须拒绝。 */
static uint32_t TestOutputConfig_Integrity(void)
{
    SafetyConfigSourceSnapshot source;
    SafetyConfigSnapshot measurement;
    SafetyOutputConfigCandidate output;
    size_t bit;
    uint32_t index;

    for (index = 0U; index < 10U; ++index) {
        TEST_CHECK(TestOutputConfig_Fixture(&source, &measurement));
        switch (index) {
        case 0U: source.commit.save_pending = 1U; break;
        case 1U: source.commit.last_save_ok = 0U; break;
        case 2U: source.commit.last_save_ok = 2U; break;
        case 3U: source.commit.redundancy_ok = 0U; break;
        case 4U: source.commit.redundancy_ok = 2U; break;
        case 5U: source.commit.generation_exhausted = 1U; break;
        case 6U: source.commit.requested_generation = 0U; break;
        case 7U: source.commit.requested_generation = UINT32_MAX; break;
        case 8U: source.commit.requested_generation = 8U; break;
        default: source.commit.save_pending = 2U; break;
        }
        TEST_CHECK(TestOutputConfig_Reject(&source, &measurement,
            ((index == 2U) || (index == 4U) || (index == 9U)) ?
                SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_SOURCE_INTEGRITY :
                SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_NOT_COMMITTED, 0U,
            SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_NONE) == 0U);
    }
    TEST_CHECK(TestOutputConfig_Fixture(&source, &measurement));
    source.commit.persisted_crc ^= 1U;
    TEST_CHECK(TestOutputConfig_Reject(&source, &measurement,
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_CONFIG_MISMATCH, 0U,
        SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_NONE) == 0U);
    TEST_CHECK(TestOutputConfig_Fixture(&source, &measurement));
    source.commit.requested_generation = 8U;
    source.commit.completed_generation = 8U;
    TEST_CHECK(TestOutputConfig_Reject(&source, &measurement,
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_CONFIG_MISMATCH, 0U,
        SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_NONE) == 0U);
    TEST_CHECK(TestOutputConfig_Fixture(&source, &measurement));
    for (bit = 0U; bit < sizeof(source) * CHAR_BIT; ++bit) {
        SafetyConfigSourceSnapshot corrupt = source;
        unsigned char *bytes = (unsigned char *)&corrupt;

        bytes[bit / CHAR_BIT] ^= (unsigned char)(1U << (bit % CHAR_BIT));
        /* 真实构造先判健康，损坏可能返回未提交或完整性错误，但绝不能接受。 */
        TEST_CHECK(SafetyOutputConfigCandidate_Build(&corrupt, &measurement, &output).code !=
            SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK);
        TEST_CHECK(memcmp(&output, &g_test_zero_output_config, sizeof(output)) == 0);
    }
    TEST_CHECK(SafetyOutputConfigCandidate_Build(&source, &measurement, &output).code ==
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK);
    for (bit = 0U; bit < sizeof(output) * CHAR_BIT; ++bit) {
        SafetyOutputConfigCandidate corrupt = output;
        unsigned char *bytes = (unsigned char *)&corrupt;

        bytes[bit / CHAR_BIT] ^= (unsigned char)(1U << (bit % CHAR_BIT));
        TEST_CHECK(!SafetyOutputConfigCandidate_IsValidForMeasurement(&corrupt, &measurement));
    }
    measurement.config_crc32c ^= 1U;
    TEST_CHECK(!SafetyOutputConfigCandidate_IsValidForMeasurement(&output, &measurement));
    TEST_CHECK(TestOutputConfig_Reject(&source, &measurement,
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_CONFIG_MISMATCH, 0U,
        SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_NONE) == 0U);
    return 0U;
}

/* host-only 联合体只用于构造真实重叠地址，作为 Rule 19.2 偏离候选记录。 */
typedef union {
    SafetyConfigSourceSnapshot source;
    SafetyOutputConfigCandidate output;
    SafetyConfigSnapshot measurement;
    struct { uint64_t prefix; SafetyOutputConfigCandidate value; } shifted_output;
    struct { uint64_t prefix; SafetyConfigSourceSnapshot value; } shifted_source;
} TestOutputConfigOverlap;

/* 空指针失败清零，完整和双向部分别名保持所有原始字节不变；相邻对象允许。 */
static uint32_t TestOutputConfig_Arguments(void)
{
    SafetyConfigSourceSnapshot source;
    SafetyConfigSnapshot measurement;
    SafetyOutputConfigCandidate output;
    TestOutputConfigOverlap arena;
    unsigned char saved[sizeof(arena)];
    struct {
        SafetyConfigSourceSnapshot source;
        SafetyOutputConfigCandidate output;
    } adjacent;

    TEST_CHECK(TestOutputConfig_Fixture(&source, &measurement));
    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyOutputConfigCandidate_Build(NULL, &measurement, &output).code ==
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&output, &g_test_zero_output_config, sizeof(output)) == 0);
    TEST_CHECK(SafetyOutputConfigCandidate_Build(&source, NULL, &output).code ==
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(SafetyOutputConfigCandidate_Build(&source, &measurement, NULL).code ==
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(!SafetyOutputConfigCandidate_IsValidForMeasurement(NULL, &measurement));
    TEST_CHECK(!SafetyOutputConfigCandidate_IsValidForMeasurement(&output, NULL));
    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(saved, &arena, sizeof(arena));
    TEST_CHECK(SafetyOutputConfigCandidate_Build(&arena.source, &measurement, &arena.output).code ==
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(saved, &arena, sizeof(arena)) == 0);
    TEST_CHECK(SafetyOutputConfigCandidate_Build(&arena.source, &measurement, &arena.shifted_output.value).code ==
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(saved, &arena, sizeof(arena)) == 0);
    TEST_CHECK(SafetyOutputConfigCandidate_Build(&arena.shifted_source.value, &measurement, &arena.output).code ==
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(saved, &arena, sizeof(arena)) == 0);
    TEST_CHECK(SafetyOutputConfigCandidate_Build(&source, &arena.measurement, &arena.output).code ==
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(saved, &arena, sizeof(arena)) == 0);
    adjacent.source = source;
    TEST_CHECK(SafetyOutputConfigCandidate_Build(&adjacent.source, &measurement, &adjacent.output).code ==
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK);
    return 0U;
}

/*
 * 测试用途：只从完整封印源冻结可选 AO，关闭只免除 AO 专属量程检查。
 * 关键约束：所有四路、提交健康和测量身份仍必需；开关损坏或未知必须拒绝。
 */
static uint32_t TestOutputConfig_OptionalAo(void)
{
    static const uint32_t invalid[] = {3U, UINT32_MAX};
    SafetyConfigSourceSnapshot source;
    SafetyConfigSnapshot measurement;
    SafetyOutputConfigCandidate output;
    size_t channel;
    size_t index;

    TEST_CHECK(TestOutputConfig_Fixture(&source, &measurement));
    source.output.ao.work_mode = 0U;
    source.output.ao.range_100_01mm = source.output.ao.range_0_01mm;
    source.output.ao.current_mode = UINT32_MAX;
    source.output.ao.output_source = UINT32_MAX;
    source.output.ao.fault_mode = UINT32_MAX;
    source.output.ao.power_on_current_mA_x100 = 0U;
    source.output.ao.fault_current_mA_x100 = 0U;
    source.output.ao.current_correction_mA_x1000 = INT32_MIN;
    source.output.ao.damping_x10_s = UINT32_MAX;
    TestOutputConfig_Seal(&source);
    TEST_CHECK(SafetyOutputConfigCandidate_Build(&source, &measurement, &output).code ==
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK);
    TEST_CHECK(output.ao_participation == SAFETY_AO_PARTICIPATION_DISABLED);
    TEST_CHECK(SafetyOutputConfigCandidate_IsValidForMeasurement(&output, &measurement));
    for (channel = 0U; channel < SAFETY_OUTPUT_CONFIG_CANDIDATE_RELAY_COUNT; ++channel) {
        source.output.relay[channel].alarm_source = 0U;
        TEST_CHECK(TestOutputConfig_Reject(&source, &measurement,
            SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_RELAY_INCOMPATIBLE, (uint32_t)channel + 1U,
            SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_SOURCE) == 0U);
        source.output.relay[channel].alarm_source = SAFETY_OUTPUT_CONFIG_CANDIDATE_RELAY_SOURCE_INTERFACE;
    }
    source.commit.save_pending = 1U;
    TEST_CHECK(TestOutputConfig_Reject(&source, &measurement,
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_NOT_COMMITTED, 0U,
        SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_NONE) == 0U);
    source.commit.save_pending = 0U;
    source.commit.persisted_crc ^= 1U;
    TEST_CHECK(TestOutputConfig_Reject(&source, &measurement,
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_CONFIG_MISMATCH, 0U,
        SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_NONE) == 0U);
    source.commit.persisted_crc ^= 1U;
    for (index = 0U; index < sizeof(invalid) / sizeof(invalid[0]); ++index) {
        source.output.ao.work_mode = invalid[index];
        TEST_CHECK(TestOutputConfig_Reject(&source, &measurement,
            SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_AO_INCOMPATIBLE, 0U,
            SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_WORK_MODE) == 0U);
    }
    TEST_CHECK(TestOutputConfig_Fixture(&source, &measurement));
    source.output.ao.range_100_01mm = source.output.ao.range_0_01mm;
    TEST_CHECK(TestOutputConfig_Reject(&source, &measurement,
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_VALUE_INVALID, 0U,
        SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_RANGE) == 0U);
    return 0U;
}

/* 冻结全部 AO 原值；已知选项精确拒绝，非零修正和阻尼不被私自禁用。 */
static uint32_t TestOutputConfig_AoCompatibilityAndFrozen(void)
{
    static const struct {
        size_t offset;
        uint32_t value;
        SafetyOutputConfigCandidateField field;
    } bad[] = {
        {offsetof(SafetyAoConfigSourceValues, work_mode), 3U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_WORK_MODE},
        {offsetof(SafetyAoConfigSourceValues, current_mode), 3U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_CURRENT_MODE},
        {offsetof(SafetyAoConfigSourceValues, current_mode), UINT32_MAX, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_CURRENT_MODE},
        {offsetof(SafetyAoConfigSourceValues, output_source), 0U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_SOURCE},
        {offsetof(SafetyAoConfigSourceValues, output_source), 1U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_SOURCE},
        {offsetof(SafetyAoConfigSourceValues, output_source), 2U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_SOURCE},
        {offsetof(SafetyAoConfigSourceValues, output_source), UINT32_MAX, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_SOURCE},
        {offsetof(SafetyAoConfigSourceValues, fault_mode), 1U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_FAULT_MODE},
        {offsetof(SafetyAoConfigSourceValues, fault_mode), UINT32_MAX, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_FAULT_MODE},
        {offsetof(SafetyAoConfigSourceValues, power_on_current_mA_x100), 2199U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_INITIAL_CURRENT},
        {offsetof(SafetyAoConfigSourceValues, power_on_current_mA_x100), 2201U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_INITIAL_CURRENT},
        {offsetof(SafetyAoConfigSourceValues, power_on_current_mA_x100), 22000U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_INITIAL_CURRENT},
        {offsetof(SafetyAoConfigSourceValues, fault_current_mA_x100), 2199U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_FAULT_CURRENT},
        {offsetof(SafetyAoConfigSourceValues, fault_current_mA_x100), 2201U, SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_FAULT_CURRENT}
    };
    SafetyConfigSourceSnapshot source;
    SafetyConfigSnapshot measurement;
    SafetyOutputConfigCandidate output;
    SafetyAoConfigSourceValues frozen;
    uint32_t work_mode;
    uint32_t current_mode;
    size_t index;

    for (index = 0U; index < sizeof(bad) / sizeof(bad[0]); index++) {
        unsigned char *bytes;

        TEST_CHECK(TestOutputConfig_Fixture(&source, &measurement));
        bytes = (unsigned char *)&source.output.ao;
        (void)memcpy(&bytes[bad[index].offset], &bad[index].value, sizeof(uint32_t));
        TEST_CHECK(TestOutputConfig_Reject(&source, &measurement,
            SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_AO_INCOMPATIBLE, 0U, bad[index].field) == 0U);
    }
    for (work_mode = 1U; work_mode <= 2U; work_mode++) {
        for (current_mode = 0U; current_mode <= 2U; current_mode++) {
            TEST_CHECK(TestOutputConfig_Fixture(&source, &measurement));
            source.output.ao.work_mode = work_mode;
            source.output.ao.current_mode = current_mode;
            source.output.ao.current_correction_mA_x1000 = -123;
            source.output.ao.damping_x10_s = 456U;
            source.output.ao.fixed_current_mA_x100 = 1678U;
            source.output.ao.simulation_current_mA_x100 = 1987U;
            source.output.ao.error_level = 73U;
            frozen = source.output.ao;
            TestOutputConfig_Seal(&source);
            TEST_CHECK(SafetyOutputConfigCandidate_Build(&source, &measurement, &output).code ==
                SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK);
            TEST_CHECK(output.ao_participation == SAFETY_AO_PARTICIPATION_ENABLED);
            TEST_CHECK(memcmp(&output.ao, &frozen, sizeof(frozen)) == 0);
            (void)memset(&source, 0xA5, sizeof(source));
            TEST_CHECK(memcmp(&output.ao, &frozen, sizeof(frozen)) == 0);
            TEST_CHECK(SafetyOutputConfigCandidate_IsValidForMeasurement(&output, &measurement));
        }
    }
    return 0U;
}

/* 同代次和持久摘要不能掩盖不同测量原值；六十五输出字段均受唯一源封印覆盖。 */
static uint32_t TestOutputConfig_CompleteSourceBinding(void)
{
    static const struct { size_t offset; uint32_t value; } changed_measurement[] = {
        {offsetof(SafetyConfigSourceSnapshot, oil_level_frequency_hz), 5100U},
        {offsetof(SafetyConfigSourceSnapshot, oil_level_hysteresis_threshold_hz_x10), 152U},
        {offsetof(SafetyConfigSourceSnapshot, max_motor_speed_m_min_x100), 199U},
        {offsetof(SafetyConfigSourceSnapshot, tank_height_01mm), 199999U},
        {offsetof(SafetyConfigSourceSnapshot, blind_zone_01mm), 2999U}
    };
    SafetyConfigSourceSnapshot source;
    SafetyConfigSnapshot measurement;
    SafetyOutputConfigCandidate output;
    size_t field;

    for (field = 0U; field < sizeof(changed_measurement) / sizeof(changed_measurement[0]); field++) {
        unsigned char *bytes;

        TEST_CHECK(TestOutputConfig_Fixture(&source, &measurement));
        bytes = (unsigned char *)&source;
        (void)memcpy(&bytes[changed_measurement[field].offset], &changed_measurement[field].value,
                     sizeof(uint32_t));
        TEST_CHECK(TestOutputConfig_Reject(&source, &measurement,
            SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_CONFIG_MISMATCH, 0U,
            SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_NONE) == 0U);
    }
    for (field = 0U; field < 65U; field++) {
        unsigned char *bytes;

        TEST_CHECK(TestOutputConfig_Fixture(&source, &measurement));
        bytes = (unsigned char *)&source.output;
        bytes[field * sizeof(uint32_t)] ^= 1U;
        (void)memset(&output, 0xA5, sizeof(output));
        TEST_CHECK(SafetyOutputConfigCandidate_Build(&source, &measurement, &output).code ==
            SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_SOURCE_INTEGRITY);
        TEST_CHECK(memcmp(&output, &g_test_zero_output_config, sizeof(output)) == 0);
    }
    return 0U;
}

/*
 * 函数用途：串联真实暂存、激活、完整捕获和输出构造，不替换源发布 API。
 * 调用场景：已提交完整值在 Safety 自有镜像与冻结配置之间的主机集成验证。
 * 关键约束：测量与输出只取同一份 captured；旧值自洽不等于当前输出许可。
 */
static uint32_t TestOutputConfig_PublishedSourceChain(void)
{
    const SafetyConfigSourceSnapshot zero_source = {0};
    SafetyConfigSourceSnapshot source;
    SafetyConfigSourceSnapshot captured;
    SafetyConfigSourceSnapshot captured_again;
    SafetyConfigSourceSnapshot next_source;
    SafetyConfigSnapshot measurement;
    SafetyConfigSnapshot next_measurement;
    SafetyOutputConfigCandidate output;
    SafetyOutputConfigCandidate frozen;
    unsigned char frozen_bytes[sizeof(frozen)];
    size_t channel;

    TEST_CHECK(TestOutputConfig_Fixture(&source, &measurement));
    source.output.ao.work_mode = 2U;
    source.output.ao.current_correction_mA_x1000 = -127;
    source.output.ao.damping_x10_s = 83U;
    source.output.ao.fixed_current_mA_x100 = 1567U;
    source.output.ao.simulation_current_mA_x100 = 1789U;
    source.output.relay[3U].HH_alarm_value = 0x41C80000UL;
    TestOutputConfig_Seal(&source);
    SafetyConfigSource_Invalidate();
    TEST_CHECK(SafetyConfigSource_Stage(&source));
    TEST_CHECK(SafetyConfigSource_Activate(source.commit.completed_generation));
    TEST_CHECK(SafetyConfigSource_Capture(&captured) == SAFETY_CONFIG_SNAPSHOT_RESULT_OK);
    TEST_CHECK(memcmp(&captured, &source, sizeof(source)) == 0);
    TEST_CHECK(SafetyConfigSnapshot_Build(&captured, &measurement) ==
        SAFETY_CONFIG_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyOutputConfigCandidate_Build(&captured, &measurement, &output).code ==
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK);
    TEST_CHECK(memcmp(&output.ao, &captured.output.ao, sizeof(output.ao)) == 0);
    for (channel = 0U; channel < SAFETY_OUTPUT_CONFIG_CANDIDATE_RELAY_COUNT; channel++) {
        TEST_CHECK(output.relay[channel].digital_source == captured.output.relay[channel].digital_source);
        TEST_CHECK(output.relay[channel].hh_threshold_01mm == ((channel == 3U) ? 250 : 125));
        TEST_CHECK(output.relay[channel].h_threshold_01mm == 100);
        TEST_CHECK(output.relay[channel].l_threshold_01mm == -100);
        TEST_CHECK(output.relay[channel].ll_threshold_01mm == -125);
        TEST_CHECK(output.relay[channel].hysteresis_01mm == 3U);
    }
    frozen = output;
    (void)memcpy(frozen_bytes, &frozen, sizeof(frozen_bytes));
    (void)memset(&source, 0xA5, sizeof(source));
    TEST_CHECK(SafetyConfigSource_Capture(&captured_again) == SAFETY_CONFIG_SNAPSHOT_RESULT_OK);
    TEST_CHECK(memcmp(&captured_again, &captured, sizeof(captured)) == 0);
    TEST_CHECK(memcmp(&output, &frozen, sizeof(frozen)) == 0);

    SafetyConfigSource_Invalidate();
    (void)memset(&captured_again, 0xA5, sizeof(captured_again));
    TEST_CHECK(SafetyConfigSource_Capture(&captured_again) ==
        SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_NOT_COMMITTED);
    TEST_CHECK(memcmp(&captured_again, &zero_source, sizeof(captured_again)) == 0);
    /* 此 true 仅证明旧冻结值自身未损坏，失效后不能据此恢复任何输出许可。 */
    TEST_CHECK(SafetyOutputConfigCandidate_IsValidForMeasurement(&frozen, &measurement));

    next_source = captured;
    next_source.commit.requested_generation++;
    next_source.commit.completed_generation++;
    next_source.commit.persisted_crc = 0x89ABCDEFUL;
    next_source.oil_level_frequency_hz = 5100U;
    next_source.output.ao.current_correction_mA_x1000 = -315;
    next_source.output.ao.range_100_01mm = 600000;
    next_source.output.relay[3U].digital_source = 7U;
    TestOutputConfig_Seal(&next_source);
    TEST_CHECK(SafetyConfigSource_Stage(&next_source));
    TEST_CHECK(SafetyConfigSource_Activate(next_source.commit.completed_generation));
    TEST_CHECK(SafetyConfigSource_Capture(&captured_again) == SAFETY_CONFIG_SNAPSHOT_RESULT_OK);
    TEST_CHECK(memcmp(&captured_again, &next_source, sizeof(next_source)) == 0);
    TEST_CHECK(SafetyConfigSnapshot_Build(&captured_again, &next_measurement) ==
        SAFETY_CONFIG_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyOutputConfigCandidate_Build(&captured_again, &measurement, &output).code ==
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_CONFIG_MISMATCH);
    TEST_CHECK(memcmp(&output, &g_test_zero_output_config, sizeof(output)) == 0);
    TEST_CHECK(SafetyOutputConfigCandidate_Build(&captured_again, &next_measurement, &output).code ==
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK);
    TEST_CHECK(output.ao.current_correction_mA_x1000 == -315);
    TEST_CHECK(output.ao.range_100_01mm == 600000);
    TEST_CHECK(output.relay[3U].digital_source == 7U);
    TEST_CHECK(frozen.ao.current_correction_mA_x1000 == -127);
    TEST_CHECK(frozen.ao.range_100_01mm == 550000);
    TEST_CHECK(frozen.relay[3U].digital_source == 4U);
    TEST_CHECK(memcmp(&frozen, frozen_bytes, sizeof(frozen)) == 0);
    TEST_CHECK(measurement.source_param_generation == 7U);
    TEST_CHECK(next_measurement.source_param_generation == 8U);
    SafetyConfigSource_Invalidate();
    return 0U;
}

/* 独立运行所有行为组；失败返回源码行，便于严格主机编译环境定位。 */
int main(void)
{
    uint32_t result = TestOutputConfig_ValidAndFrozen();

    if (result == 0U) { result = TestOutputConfig_Incompatible(); }
    if (result == 0U) { result = TestOutputConfig_Numeric(); }
    if (result == 0U) { result = TestOutputConfig_Integrity(); }
    if (result == 0U) { result = TestOutputConfig_Arguments(); }
    if (result == 0U) { result = TestOutputConfig_OptionalAo(); }
    if (result == 0U) { result = TestOutputConfig_AoCompatibilityAndFrozen(); }
    if (result == 0U) { result = TestOutputConfig_CompleteSourceBinding(); }
    if (result == 0U) { result = TestOutputConfig_PublishedSourceChain(); }
    return (int)result;
}
