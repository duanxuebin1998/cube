/*
 * 测试职责：验证解析后时序包络与两个本地限制的候选绑定、边界、封印和失败清零。
 * 执行边界：只使用本地合成纯值，不查询产品 authority，不签 admission receipt 或授予 SensorSafe 权限。
 */
#include "safety_test_value_helpers.h"
#include "safety_config_snapshot.h"
#include "safety_test_config_fixture.h"
#include "safety_config_source_integrity.h"
#include "safety_resolved_timing_constraints_candidate.h"

#include "Profiles/sensor_safe_profile.h"
#include "Profiles/sensor_safe_profile_dm4.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* 返回失败源码行，便于无测试框架环境定位。 */
#define TEST_CHECK(condition_)             \
    do {                                   \
        if (!(condition_)) {               \
            return (uint32_t)__LINE__;     \
        }                                  \
    } while (0)

/* 正向向量的外层 CRC32C；由固定规范化字段序列生成。 */
#define TEST_SAFETY_RESOLVED_TIMING_CONSTRAINTS_EXPECTED_CRC32C 0x13AEA88AUL

/* 三个负向向量保持外层 CRC 自洽，只违反已冻结的本地限制关系。 */
#define TEST_SAFETY_RESOLVED_TIMING_CONSTRAINTS_AGE_ZERO_CRC32C 0x6FD8B99CUL
#define TEST_SAFETY_RESOLVED_TIMING_CONSTRAINTS_AGE_ABOVE_CRC32C 0xC8EA2FE3UL
#define TEST_SAFETY_RESOLVED_TIMING_CONSTRAINTS_DETECTION_BELOW_CRC32C \
    0xCEEB0232UL

/* 测试夹具同时保存内容快照、期望身份和有效身份包络。 */
typedef struct {
    SafetyResolvedTimingSnapshot source;
    SafetyResolvedTimingIdentityCandidate identity;
    SafetyResolvedTimingEnvelopeCandidate envelope;
} TestSafetyResolvedTimingConstraintsFixture;

/*
 * 函数用途：生成通过现有内容层校验的八项解析后时序快照。
 * 调用场景：建立所有本地限制候选用例的共同内容基线。
 * 关键约束：正向 Profile 只在本地合成并置准入位，不修改真实注册表。
 */
static bool TestSafetyResolvedTimingConstraints_MakeSource(
    SafetyResolvedTimingSnapshot *out_source)
{
    SafetyConfigSourceSnapshot config_source = {0};
    SafetyConfigSnapshot config;
    SensorSafeProfileContract contract;
    uint32_t profile_config_crc32 = 0U;

    config_source.oil_level_frequency_hz = 5200U;
    config_source.oil_level_hysteresis_threshold_hz_x10 = 151U;
    config_source.max_motor_speed_m_min_x100 = 200U;
    config_source.tank_height_01mm = 200000U;
    config_source.blind_zone_01mm = 3000U;
    config_source.commit.requested_generation = 11U;
    config_source.commit.completed_generation = 11U;
    config_source.commit.persisted_crc = 0x32547698UL;
    config_source.commit.save_pending = 0U;
    config_source.commit.last_save_ok = 1U;
    config_source.commit.redundancy_ok = 1U;
    config_source.commit.generation_exhausted = 0U;
    SafetyTest_SealConfigSource(&config_source);
    if (SafetyConfigSnapshot_Build(&config_source, &config) !=
        SAFETY_CONFIG_SNAPSHOT_RESULT_OK) {
        return false;
    }

    (void)memset(&contract, 0, sizeof(contract));
    contract.key.sensor_type = SENSOR_SAFE_DM4_SENSOR_TYPE;
    contract.key.profile_id = SENSOR_SAFE_DM4_PROFILE_ID;
    contract.key.profile_version = SENSOR_SAFE_DM4_PROFILE_VERSION;
    contract.key.safety_function_id =
        SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER;
    contract.payload_len = SENSOR_SAFE_DM4_PAYLOAD_LEN;
    contract.required_field_mask = SENSOR_SAFE_DM4_LEVEL_REQUIRED_MASK;
    contract.timing.report_period_ms = 500U;
    contract.timing.min_inter_report_ms = 451U;
    contract.timing.max_inter_report_ms = 557U;
    contract.timing.first_report_timeout_ms = 163U;
    contract.timing.stop_window_ms = 173U;
    contract.timing.bus_idle_guard_ms = 7U;
    contract.timing.silence_confirm_ms = 709U;
    contract.timing.max_data_age_ms = 761U;
    contract.max_sample_counter_delta = 3U;
    contract.profile_contract_crc32 = 0x6B4192D5UL;
    contract.whole_frame_reject_diag_mask = 0U;
    contract.safety_param_manifest_version = 1U;
    contract.admission_evidence = SENSOR_SAFE_ADMISSION_REQUIRED_MASK;
    contract.production_admitted = 1U;
    contract.name = "HOST_SYNTHETIC_LEVEL_WATER_CONSTRAINTS";
    if (SensorSafeProfile_CalculateConfigCrc(
            &contract,
            &profile_config_crc32) != SENSOR_SAFE_OK) {
        return false;
    }
    contract.profile_config_crc32 = profile_config_crc32;
    if (SensorSafeProfile_ValidateContract(&contract, 1U) !=
        SENSOR_SAFE_OK) {
        return false;
    }

    return SafetyResolvedTimingSnapshot_Build(
               &contract,
               &config,
               out_source) ==
           SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_OK;
}

/*
 * 函数用途：从内容快照生成七项身份的确定测试向量。
 * 调用场景：所有正向、错配和损坏用例准备期望身份时调用。
 * 关键约束：已有四项逐值复制；新增三项只使用独立固定测试值。
 */
static SafetyResolvedTimingIdentityCandidate
TestSafetyResolvedTimingConstraints_MakeIdentity(
    const SafetyResolvedTimingSnapshot *source)
{
    SafetyResolvedTimingIdentityCandidate identity;

    (void)memset(&identity, 0, sizeof(identity));
    identity.profile_key = source->profile_key;
    identity.profile_contract_crc32 = source->profile_contract_crc32;
    identity.profile_config_crc32 = source->profile_config_crc32;
    identity.profile_catalog_crc32 = 0xA1B2C3D4UL;
    identity.safety_param_crc32 = 0x13579BDFUL;
    identity.config_crc32c = source->config_crc32c;
    identity.config_epoch = 0x2468ACE0UL;
    return identity;
}

/*
 * 函数用途：建立完整有效的解析后时序身份包络夹具。
 * 调用场景：每个测试用例独立准备不可变基线。
 * 关键约束：只组合既有候选，不把合成身份解释为正式 authority。
 */
static bool TestSafetyResolvedTimingConstraints_MakeFixture(
    TestSafetyResolvedTimingConstraintsFixture *out_fixture)
{
    if (!TestSafetyResolvedTimingConstraints_MakeSource(
            &out_fixture->source)) {
        return false;
    }
    out_fixture->identity =
        TestSafetyResolvedTimingConstraints_MakeIdentity(
            &out_fixture->source);
    return SafetyResolvedTimingEnvelopeCandidate_Build(
               &out_fixture->source,
               &out_fixture->identity,
               &out_fixture->envelope) ==
           SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_RESULT_OK;
}

/*
 * 函数用途：检查本地限制候选对象的每个字节是否为零。
 * 调用场景：所有失败路径验证输出不残留旧包络、身份或限制。
 * 关键约束：只读完整对象表示，不解释字段语义。
 */
static bool TestSafetyResolvedTimingConstraints_IsZero(
    const SafetyResolvedTimingConstraintsCandidate *candidate)
{
    return SafetyTest_AreBytesZero((const unsigned char *)candidate, sizeof(*candidate));
}

/*
 * 函数用途：验证完整来源复制、两个限制、确定封印和重复构造一致性。
 * 调用场景：本地限制候选的主机正向基线。
 * 关键约束：成功只证明纯值绑定，不证明限制来源或 admission 有效。
 */
static uint32_t TestSafetyResolvedTimingConstraints_ValidBuild(void)
{
    TestSafetyResolvedTimingConstraintsFixture fixture;
    SafetyResolvedTimingConstraintsCandidate candidate;
    SafetyResolvedTimingConstraintsCandidate second;
    uint32_t sensor_input_max_age_ms;
    uint32_t max_report_or_detection_ms;

    TEST_CHECK(TestSafetyResolvedTimingConstraints_MakeFixture(&fixture));
    sensor_input_max_age_ms =
        (uint32_t)fixture.source.timing.max_data_age_ms;
    max_report_or_detection_ms =
        (uint32_t)fixture.source.timing.max_inter_report_ms;
    TEST_CHECK(SafetyResolvedTimingConstraintsCandidate_Build(
                   &fixture.envelope,
                   &fixture.identity,
                   sensor_input_max_age_ms,
                   max_report_or_detection_ms,
                   &candidate) ==
               SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_OK);
    TEST_CHECK(candidate.schema_version == 1U);
    TEST_CHECK(candidate.struct_size ==
               SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_STRUCT_SIZE);
    TEST_CHECK(memcmp(
                   &candidate.resolved_timing_envelope,
                   &fixture.envelope,
                   sizeof(fixture.envelope)) == 0);
    TEST_CHECK(candidate.sensor_input_max_age_ms ==
               sensor_input_max_age_ms);
    TEST_CHECK(candidate.max_report_or_detection_ms ==
               max_report_or_detection_ms);
    TEST_CHECK(candidate.constraints_crc32c_inverse ==
               (~candidate.constraints_crc32c));
    TEST_CHECK(candidate.constraints_crc32c ==
               TEST_SAFETY_RESOLVED_TIMING_CONSTRAINTS_EXPECTED_CRC32C);
    TEST_CHECK(
        SafetyResolvedTimingConstraintsCandidate_IsValidForIdentity(
            &candidate,
            &fixture.identity));

    TEST_CHECK(SafetyResolvedTimingConstraintsCandidate_Build(
                   &fixture.envelope,
                   &fixture.identity,
                   sensor_input_max_age_ms,
                   max_report_or_detection_ms,
                   &second) ==
               SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_OK);
    TEST_CHECK(memcmp(&candidate, &second, sizeof(candidate)) == 0);
    return 0U;
}

/*
 * 函数用途：验证两个已冻结不等式的等值边界、合法全宽上界和拒绝边界。
 * 调用场景：本地年龄和报告检测限制的边界分析主机用例。
 * 关键约束：每个失败用例先填充输出，再证明返回分类和全对象清零。
 */
static uint32_t TestSafetyResolvedTimingConstraints_LimitBoundaries(void)
{
    TestSafetyResolvedTimingConstraintsFixture fixture;
    SafetyResolvedTimingConstraintsCandidate candidate;
    uint32_t max_data_age_ms;
    uint32_t max_inter_report_ms;

    TEST_CHECK(TestSafetyResolvedTimingConstraints_MakeFixture(&fixture));
    max_data_age_ms = (uint32_t)fixture.source.timing.max_data_age_ms;
    max_inter_report_ms =
        (uint32_t)fixture.source.timing.max_inter_report_ms;

    TEST_CHECK(SafetyResolvedTimingConstraintsCandidate_Build(
                   &fixture.envelope,
                   &fixture.identity,
                   1U,
                   max_inter_report_ms,
                   &candidate) ==
               SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_OK);
    TEST_CHECK(
        SafetyResolvedTimingConstraintsCandidate_IsValidForIdentity(
            &candidate,
            &fixture.identity));
    TEST_CHECK(SafetyResolvedTimingConstraintsCandidate_Build(
                   &fixture.envelope,
                   &fixture.identity,
                   max_data_age_ms,
                   UINT32_MAX,
                   &candidate) ==
               SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_OK);
    TEST_CHECK(
        SafetyResolvedTimingConstraintsCandidate_IsValidForIdentity(
            &candidate,
            &fixture.identity));

    (void)memset(&candidate, 0xA5, sizeof(candidate));
    TEST_CHECK(SafetyResolvedTimingConstraintsCandidate_Build(
                   &fixture.envelope,
                   &fixture.identity,
                   0U,
                   max_inter_report_ms,
                   &candidate) ==
               SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_SENSOR_INPUT_MAX_AGE_INVALID);
    TEST_CHECK(TestSafetyResolvedTimingConstraints_IsZero(&candidate));

    (void)memset(&candidate, 0xA5, sizeof(candidate));
    TEST_CHECK(SafetyResolvedTimingConstraintsCandidate_Build(
                   &fixture.envelope,
                   &fixture.identity,
                   max_data_age_ms + 1U,
                   max_inter_report_ms,
                   &candidate) ==
               SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_SENSOR_INPUT_MAX_AGE_INVALID);
    TEST_CHECK(TestSafetyResolvedTimingConstraints_IsZero(&candidate));

    (void)memset(&candidate, 0xA5, sizeof(candidate));
    TEST_CHECK(SafetyResolvedTimingConstraintsCandidate_Build(
                   &fixture.envelope,
                   &fixture.identity,
                   max_data_age_ms,
                   max_inter_report_ms - 1U,
                   &candidate) ==
               SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_MAX_REPORT_OR_DETECTION_INVALID);
    TEST_CHECK(TestSafetyResolvedTimingConstraints_IsZero(&candidate));
    return 0U;
}

/*
 * 函数用途：验证期望身份错配以及包络内外层损坏在构造前失败关闭。
 * 调用场景：跨配置重放和嵌套封印故障注入。
 * 关键约束：每次只改变一个来源事实，输出不得保留任何部分对象。
 */
static uint32_t TestSafetyResolvedTimingConstraints_SourceFailure(void)
{
    TestSafetyResolvedTimingConstraintsFixture fixture;
    SafetyResolvedTimingIdentityCandidate changed_identity;
    SafetyResolvedTimingEnvelopeCandidate damaged_envelope;
    SafetyResolvedTimingConstraintsCandidate candidate;

    TEST_CHECK(TestSafetyResolvedTimingConstraints_MakeFixture(&fixture));
    changed_identity = fixture.identity;
    changed_identity.config_epoch ^= 1UL;
    (void)memset(&candidate, 0xA5, sizeof(candidate));
    TEST_CHECK(SafetyResolvedTimingConstraintsCandidate_Build(
                   &fixture.envelope,
                   &changed_identity,
                   1U,
                   (uint32_t)fixture.source.timing.max_inter_report_ms,
                   &candidate) ==
               SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_SOURCE_OR_IDENTITY_INVALID);
    TEST_CHECK(TestSafetyResolvedTimingConstraints_IsZero(&candidate));

    damaged_envelope = fixture.envelope;
    damaged_envelope.envelope_crc32c ^= 1UL;
    (void)memset(&candidate, 0xA5, sizeof(candidate));
    TEST_CHECK(SafetyResolvedTimingConstraintsCandidate_Build(
                   &damaged_envelope,
                   &fixture.identity,
                   1U,
                   (uint32_t)fixture.source.timing.max_inter_report_ms,
                   &candidate) ==
               SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_SOURCE_OR_IDENTITY_INVALID);
    TEST_CHECK(TestSafetyResolvedTimingConstraints_IsZero(&candidate));

    damaged_envelope = fixture.envelope;
    damaged_envelope.resolved_timing.content_crc32c ^= 1UL;
    (void)memset(&candidate, 0xA5, sizeof(candidate));
    TEST_CHECK(SafetyResolvedTimingConstraintsCandidate_Build(
                   &damaged_envelope,
                   &fixture.identity,
                   1U,
                   (uint32_t)fixture.source.timing.max_inter_report_ms,
                   &candidate) ==
               SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_SOURCE_OR_IDENTITY_INVALID);
    TEST_CHECK(TestSafetyResolvedTimingConstraints_IsZero(&candidate));
    return 0U;
}

/*
 * 函数用途：验证候选元数据、嵌套包络和两个限制字段的未封印变化均被拒绝。
 * 调用场景：候选对象复制后的逐层随机损坏模型。
 * 关键约束：两个限制变异仍保持不等式成立，以单独证明外层 CRC 覆盖这些字段。
 */
static uint32_t TestSafetyResolvedTimingConstraints_ContentCorruption(void)
{
    TestSafetyResolvedTimingConstraintsFixture fixture;
    SafetyResolvedTimingIdentityCandidate changed_identity;
    SafetyResolvedTimingConstraintsCandidate baseline;
    SafetyResolvedTimingConstraintsCandidate damaged;

    TEST_CHECK(TestSafetyResolvedTimingConstraints_MakeFixture(&fixture));
    TEST_CHECK(SafetyResolvedTimingConstraintsCandidate_Build(
                   &fixture.envelope,
                   &fixture.identity,
                   (uint32_t)fixture.source.timing.max_data_age_ms,
                   (uint32_t)fixture.source.timing.max_inter_report_ms,
                   &baseline) ==
               SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_OK);

    damaged = baseline;
    damaged.schema_version++;
    TEST_CHECK(
        !SafetyResolvedTimingConstraintsCandidate_IsValidForIdentity(
            &damaged,
            &fixture.identity));
    damaged = baseline;
    damaged.struct_size++;
    TEST_CHECK(
        !SafetyResolvedTimingConstraintsCandidate_IsValidForIdentity(
            &damaged,
            &fixture.identity));
    damaged = baseline;
    damaged.constraints_crc32c ^= 1UL;
    TEST_CHECK(
        !SafetyResolvedTimingConstraintsCandidate_IsValidForIdentity(
            &damaged,
            &fixture.identity));
    damaged = baseline;
    damaged.constraints_crc32c_inverse ^= 1UL;
    TEST_CHECK(
        !SafetyResolvedTimingConstraintsCandidate_IsValidForIdentity(
            &damaged,
            &fixture.identity));
    damaged = baseline;
    damaged.resolved_timing_envelope.envelope_crc32c ^= 1UL;
    TEST_CHECK(
        !SafetyResolvedTimingConstraintsCandidate_IsValidForIdentity(
            &damaged,
            &fixture.identity));
    damaged = baseline;
    damaged.resolved_timing_envelope.resolved_timing.content_crc32c ^= 1UL;
    TEST_CHECK(
        !SafetyResolvedTimingConstraintsCandidate_IsValidForIdentity(
            &damaged,
            &fixture.identity));

    damaged = baseline;
    damaged.sensor_input_max_age_ms--;
    TEST_CHECK(damaged.sensor_input_max_age_ms > 0U);
    TEST_CHECK(
        !SafetyResolvedTimingConstraintsCandidate_IsValidForIdentity(
            &damaged,
            &fixture.identity));
    damaged = baseline;
    damaged.max_report_or_detection_ms++;
    TEST_CHECK(
        !SafetyResolvedTimingConstraintsCandidate_IsValidForIdentity(
            &damaged,
            &fixture.identity));

    changed_identity = fixture.identity;
    changed_identity.profile_catalog_crc32 ^= 1UL;
    TEST_CHECK(
        !SafetyResolvedTimingConstraintsCandidate_IsValidForIdentity(
            &baseline,
            &changed_identity));
    return 0U;
}

/*
 * 函数用途：验证外层 CRC 正确时，读取校验仍独立拒绝三个非法限制关系。
 * 调用场景：防止构造期检查掩盖复制、持久化或重放对象的语义复核缺失。
 * 关键约束：固定夹具值与预计算 CRC 成对锁定；每个对象仅违反一个不等式。
 */
static uint32_t
TestSafetyResolvedTimingConstraints_SealedSemanticFailure(void)
{
    TestSafetyResolvedTimingConstraintsFixture fixture;
    SafetyResolvedTimingConstraintsCandidate baseline;
    SafetyResolvedTimingConstraintsCandidate invalid;

    TEST_CHECK(TestSafetyResolvedTimingConstraints_MakeFixture(&fixture));
    TEST_CHECK(fixture.source.timing.max_data_age_ms == 761U);
    TEST_CHECK(fixture.source.timing.max_inter_report_ms == 557U);
    TEST_CHECK(SafetyResolvedTimingConstraintsCandidate_Build(
                   &fixture.envelope,
                   &fixture.identity,
                   (uint32_t)fixture.source.timing.max_data_age_ms,
                   (uint32_t)fixture.source.timing.max_inter_report_ms,
                   &baseline) ==
               SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_OK);

    invalid = baseline;
    invalid.sensor_input_max_age_ms = 0U;
    invalid.constraints_crc32c =
        TEST_SAFETY_RESOLVED_TIMING_CONSTRAINTS_AGE_ZERO_CRC32C;
    invalid.constraints_crc32c_inverse = ~invalid.constraints_crc32c;
    TEST_CHECK(
        !SafetyResolvedTimingConstraintsCandidate_IsValidForIdentity(
            &invalid,
            &fixture.identity));

    invalid = baseline;
    invalid.sensor_input_max_age_ms =
        (uint32_t)fixture.source.timing.max_data_age_ms + 1U;
    invalid.constraints_crc32c =
        TEST_SAFETY_RESOLVED_TIMING_CONSTRAINTS_AGE_ABOVE_CRC32C;
    invalid.constraints_crc32c_inverse = ~invalid.constraints_crc32c;
    TEST_CHECK(
        !SafetyResolvedTimingConstraintsCandidate_IsValidForIdentity(
            &invalid,
            &fixture.identity));

    invalid = baseline;
    invalid.max_report_or_detection_ms =
        (uint32_t)fixture.source.timing.max_inter_report_ms - 1U;
    invalid.constraints_crc32c =
        TEST_SAFETY_RESOLVED_TIMING_CONSTRAINTS_DETECTION_BELOW_CRC32C;
    invalid.constraints_crc32c_inverse = ~invalid.constraints_crc32c;
    TEST_CHECK(
        !SafetyResolvedTimingConstraintsCandidate_IsValidForIdentity(
            &invalid,
            &fixture.identity));
    return 0U;
}

/*
 * 函数用途：验证空参数失败清零以及来源包络或身份与输出存储重叠。
 * 调用场景：候选构造 API 的防御性边界和原地复用场景。
 * 关键约束：实现必须在清空输出前完整复制所有指针输入。
 */
static uint32_t TestSafetyResolvedTimingConstraints_FailureAndOverlap(void)
{
    union {
        SafetyResolvedTimingEnvelopeCandidate envelope;
        SafetyResolvedTimingConstraintsCandidate candidate;
    } envelope_overlap;
    union {
        SafetyResolvedTimingIdentityCandidate identity;
        SafetyResolvedTimingConstraintsCandidate candidate;
    } identity_overlap;
    TestSafetyResolvedTimingConstraintsFixture fixture;
    SafetyResolvedTimingConstraintsCandidate candidate;
    uint32_t max_data_age_ms;
    uint32_t max_inter_report_ms;

    TEST_CHECK(TestSafetyResolvedTimingConstraints_MakeFixture(&fixture));
    max_data_age_ms = (uint32_t)fixture.source.timing.max_data_age_ms;
    max_inter_report_ms =
        (uint32_t)fixture.source.timing.max_inter_report_ms;

    TEST_CHECK(SafetyResolvedTimingConstraintsCandidate_Build(
                   &fixture.envelope,
                   &fixture.identity,
                   max_data_age_ms,
                   max_inter_report_ms,
                   NULL) ==
               SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_INVALID_ARGUMENT);
    (void)memset(&candidate, 0xA5, sizeof(candidate));
    TEST_CHECK(SafetyResolvedTimingConstraintsCandidate_Build(
                   NULL,
                   &fixture.identity,
                   max_data_age_ms,
                   max_inter_report_ms,
                   &candidate) ==
               SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyResolvedTimingConstraints_IsZero(&candidate));
    (void)memset(&candidate, 0xA5, sizeof(candidate));
    TEST_CHECK(SafetyResolvedTimingConstraintsCandidate_Build(
                   &fixture.envelope,
                   NULL,
                   max_data_age_ms,
                   max_inter_report_ms,
                   &candidate) ==
               SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyResolvedTimingConstraints_IsZero(&candidate));
    TEST_CHECK(
        !SafetyResolvedTimingConstraintsCandidate_IsValidForIdentity(
            NULL,
            &fixture.identity));
    TEST_CHECK(
        !SafetyResolvedTimingConstraintsCandidate_IsValidForIdentity(
            &candidate,
            NULL));

    envelope_overlap.envelope = fixture.envelope;
    TEST_CHECK(SafetyResolvedTimingConstraintsCandidate_Build(
                   &envelope_overlap.envelope,
                   &fixture.identity,
                   max_data_age_ms,
                   max_inter_report_ms,
                   &envelope_overlap.candidate) ==
               SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_OK);
    TEST_CHECK(
        SafetyResolvedTimingConstraintsCandidate_IsValidForIdentity(
            &envelope_overlap.candidate,
            &fixture.identity));

    identity_overlap.identity = fixture.identity;
    TEST_CHECK(SafetyResolvedTimingConstraintsCandidate_Build(
                   &fixture.envelope,
                   &identity_overlap.identity,
                   max_data_age_ms,
                   max_inter_report_ms,
                   &identity_overlap.candidate) ==
               SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_OK);
    TEST_CHECK(
        SafetyResolvedTimingConstraintsCandidate_IsValidForIdentity(
            &identity_overlap.candidate,
            &fixture.identity));
    return 0U;
}

/*
 * 函数用途：依次执行全部解析后时序本地限制候选用例。
 * 调用场景：独立主机可执行程序入口。
 * 关键约束：返回首个失败类别，不执行产品端口、registry 写入或硬件副作用。
 */
int main(void)
{
    uint32_t result;

    result = TestSafetyResolvedTimingConstraints_ValidBuild();
    if (result == 0U) {
        result = TestSafetyResolvedTimingConstraints_LimitBoundaries();
    }
    if (result == 0U) {
        result = TestSafetyResolvedTimingConstraints_SourceFailure();
    }
    if (result == 0U) {
        result = TestSafetyResolvedTimingConstraints_ContentCorruption();
    }
    if (result == 0U) {
        result =
            TestSafetyResolvedTimingConstraints_SealedSemanticFailure();
    }
    if (result == 0U) {
        result = TestSafetyResolvedTimingConstraints_FailureAndOverlap();
    }

    return (result == 0U) ? 0 : 1;
}
