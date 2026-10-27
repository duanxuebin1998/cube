/*
 * 测试职责：验证八项解析后时序与七项身份的候选包络、封印、错配拒绝和失败清零。
 * 执行边界：只使用本地合成的纯值身份，不查询或伪造产品 authority，不授予 SensorSafe 启动权限。
 */
#include "safety_config_snapshot.h"
#include "safety_test_config_fixture.h"
#include "safety_config_source_integrity.h"
#include "safety_resolved_timing_envelope_candidate.h"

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

/*
 * 函数用途：生成通过现有内容层校验的八项解析后时序快照。
 * 调用场景：本文件所有包络用例建立共同基线时调用。
 * 关键约束：正向 Profile 只在本地合成并置准入位，不修改真实注册表。
 */
static bool TestSafetyResolvedTimingEnvelope_MakeSource(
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
    contract.name = "HOST_SYNTHETIC_LEVEL_WATER_ENVELOPE";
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
TestSafetyResolvedTimingEnvelope_MakeIdentity(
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
 * 函数用途：检查候选包络的每个字节是否为零。
 * 调用场景：失败路径验证非空输出不会残留旧身份或时序。
 * 关键约束：只读完整对象表示，不解释任何字段语义。
 */
static bool TestSafetyResolvedTimingEnvelope_IsZero(
    const SafetyResolvedTimingEnvelopeCandidate *envelope)
{
    const uint8_t *bytes = (const uint8_t *)envelope;
    size_t index;

    for (index = 0U; index < sizeof(*envelope); index++) {
        if (bytes[index] != 0U) {
            return false;
        }
    }
    return true;
}

/*
 * 函数用途：验证完整来源复制、三项新增身份和确定的外层封印。
 * 调用场景：包络候选的主机正向基线。
 * 关键约束：成功仅证明值级绑定，不把本地合成身份解释为 authority。
 */
static uint32_t TestSafetyResolvedTimingEnvelope_ValidBuild(void)
{
    SafetyResolvedTimingSnapshot source;
    SafetyResolvedTimingIdentityCandidate identity;
    SafetyResolvedTimingEnvelopeCandidate envelope;
    SafetyResolvedTimingEnvelopeCandidate second;

    TEST_CHECK(TestSafetyResolvedTimingEnvelope_MakeSource(&source));
    identity = TestSafetyResolvedTimingEnvelope_MakeIdentity(&source);
    TEST_CHECK(SafetyResolvedTimingEnvelopeCandidate_Build(
                   &source,
                   &identity,
                   &envelope) ==
               SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_RESULT_OK);
    TEST_CHECK(envelope.schema_version == 1U);
    TEST_CHECK(envelope.struct_size ==
               SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_STRUCT_SIZE);
    TEST_CHECK(memcmp(
                   &envelope.resolved_timing,
                   &source,
                   sizeof(source)) == 0);
    TEST_CHECK(envelope.profile_catalog_crc32 ==
               identity.profile_catalog_crc32);
    TEST_CHECK(envelope.safety_param_crc32 ==
               identity.safety_param_crc32);
    TEST_CHECK(envelope.config_epoch == identity.config_epoch);
    TEST_CHECK(envelope.envelope_crc32c_inverse ==
               (~envelope.envelope_crc32c));
    TEST_CHECK(envelope.envelope_crc32c == 0x6BD41A2AUL);
    TEST_CHECK(SafetyResolvedTimingEnvelopeCandidate_IsValidForIdentity(
        &envelope,
        &identity));
    TEST_CHECK(SafetyResolvedTimingEnvelopeCandidate_Build(
                   &source,
                   &identity,
                   &second) ==
               SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_RESULT_OK);
    TEST_CHECK(memcmp(&envelope, &second, sizeof(envelope)) == 0);
    return 0U;
}

/*
 * 函数用途：验证期望七项身份任一变化都会拒绝既有包络。
 * 调用场景：配置重放、跨目录、跨参数和跨 epoch 负向测试。
 * 关键约束：只改变一个身份字段，不修改包络或重新封印。
 */
static uint32_t TestSafetyResolvedTimingEnvelope_IdentityMismatch(void)
{
    SafetyResolvedTimingSnapshot source;
    SafetyResolvedTimingIdentityCandidate identity;
    SafetyResolvedTimingIdentityCandidate changed;
    SafetyResolvedTimingEnvelopeCandidate envelope;
    uint32_t index;

    TEST_CHECK(TestSafetyResolvedTimingEnvelope_MakeSource(&source));
    identity = TestSafetyResolvedTimingEnvelope_MakeIdentity(&source);
    TEST_CHECK(SafetyResolvedTimingEnvelopeCandidate_Build(
                   &source,
                   &identity,
                   &envelope) ==
               SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_RESULT_OK);

    for (index = 0U; index < 10U; index++) {
        changed = identity;
        switch (index) {
        case 0U:
            changed.profile_key.sensor_type ^= 1U;
            break;
        case 1U:
            changed.profile_key.profile_id ^= 1U;
            break;
        case 2U:
            changed.profile_key.profile_version ^= 1U;
            break;
        case 3U:
            changed.profile_key.safety_function_id ^= 1U;
            break;
        case 4U:
            changed.profile_contract_crc32 ^= 1UL;
            break;
        case 5U:
            changed.profile_config_crc32 ^= 1UL;
            break;
        case 6U:
            changed.profile_catalog_crc32 ^= 1UL;
            break;
        case 7U:
            changed.safety_param_crc32 ^= 1UL;
            break;
        case 8U:
            changed.config_crc32c ^= 1UL;
            break;
        default:
            changed.config_epoch ^= 1UL;
            break;
        }
        TEST_CHECK(
            !SafetyResolvedTimingEnvelopeCandidate_IsValidForIdentity(
                &envelope,
                &changed));
    }
    TEST_CHECK(!SafetyResolvedTimingEnvelopeCandidate_IsValidForIdentity(
        NULL,
        &identity));
    TEST_CHECK(!SafetyResolvedTimingEnvelopeCandidate_IsValidForIdentity(
        &envelope,
        NULL));
    return 0U;
}

/*
 * 函数用途：验证外层元数据、内层内容及新增身份损坏均被拒绝。
 * 调用场景：候选对象复制后的逐层故障注入。
 * 关键约束：新增身份同时改变期望值时仍须由外层 CRC 检出未封印修改。
 */
static uint32_t TestSafetyResolvedTimingEnvelope_ContentCorruption(void)
{
    SafetyResolvedTimingSnapshot source;
    SafetyResolvedTimingIdentityCandidate identity;
    SafetyResolvedTimingIdentityCandidate changed_identity;
    SafetyResolvedTimingEnvelopeCandidate baseline;
    SafetyResolvedTimingEnvelopeCandidate damaged;

    TEST_CHECK(TestSafetyResolvedTimingEnvelope_MakeSource(&source));
    identity = TestSafetyResolvedTimingEnvelope_MakeIdentity(&source);
    TEST_CHECK(SafetyResolvedTimingEnvelopeCandidate_Build(
                   &source,
                   &identity,
                   &baseline) ==
               SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_RESULT_OK);

    damaged = baseline;
    damaged.schema_version++;
    TEST_CHECK(!SafetyResolvedTimingEnvelopeCandidate_IsValidForIdentity(
        &damaged,
        &identity));
    damaged = baseline;
    damaged.struct_size++;
    TEST_CHECK(!SafetyResolvedTimingEnvelopeCandidate_IsValidForIdentity(
        &damaged,
        &identity));
    damaged = baseline;
    damaged.envelope_crc32c ^= 1UL;
    TEST_CHECK(!SafetyResolvedTimingEnvelopeCandidate_IsValidForIdentity(
        &damaged,
        &identity));
    damaged = baseline;
    damaged.envelope_crc32c_inverse ^= 1UL;
    TEST_CHECK(!SafetyResolvedTimingEnvelopeCandidate_IsValidForIdentity(
        &damaged,
        &identity));
    damaged = baseline;
    damaged.resolved_timing.timing.max_data_age_ms++;
    TEST_CHECK(!SafetyResolvedTimingEnvelopeCandidate_IsValidForIdentity(
        &damaged,
        &identity));

    damaged = baseline;
    changed_identity = identity;
    damaged.profile_catalog_crc32++;
    changed_identity.profile_catalog_crc32++;
    TEST_CHECK(!SafetyResolvedTimingEnvelopeCandidate_IsValidForIdentity(
        &damaged,
        &changed_identity));
    damaged = baseline;
    changed_identity = identity;
    damaged.safety_param_crc32++;
    changed_identity.safety_param_crc32++;
    TEST_CHECK(!SafetyResolvedTimingEnvelopeCandidate_IsValidForIdentity(
        &damaged,
        &changed_identity));
    damaged = baseline;
    changed_identity = identity;
    damaged.config_epoch++;
    changed_identity.config_epoch++;
    TEST_CHECK(!SafetyResolvedTimingEnvelopeCandidate_IsValidForIdentity(
        &damaged,
        &changed_identity));
    return 0U;
}

/*
 * 函数用途：验证空参数、损坏来源和来源身份错配均失败并清零输出。
 * 调用场景：候选构造 API 的失败关闭与重叠存储测试。
 * 关键约束：输入输出重叠时必须先完整复制来源，不允许部分发布。
 */
static uint32_t TestSafetyResolvedTimingEnvelope_FailureAndOverlap(void)
{
    union {
        SafetyResolvedTimingSnapshot source;
        SafetyResolvedTimingEnvelopeCandidate envelope;
    } overlap;
    SafetyResolvedTimingSnapshot source;
    SafetyResolvedTimingIdentityCandidate identity;
    SafetyResolvedTimingEnvelopeCandidate envelope;

    TEST_CHECK(TestSafetyResolvedTimingEnvelope_MakeSource(&source));
    identity = TestSafetyResolvedTimingEnvelope_MakeIdentity(&source);
    TEST_CHECK(SafetyResolvedTimingEnvelopeCandidate_Build(
                   &source,
                   &identity,
                   NULL) ==
               SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_RESULT_INVALID_ARGUMENT);

    (void)memset(&envelope, 0xA5, sizeof(envelope));
    TEST_CHECK(SafetyResolvedTimingEnvelopeCandidate_Build(
                   NULL,
                   &identity,
                   &envelope) ==
               SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyResolvedTimingEnvelope_IsZero(&envelope));
    (void)memset(&envelope, 0xA5, sizeof(envelope));
    TEST_CHECK(SafetyResolvedTimingEnvelopeCandidate_Build(
                   &source,
                   NULL,
                   &envelope) ==
               SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyResolvedTimingEnvelope_IsZero(&envelope));

    source.content_crc32c ^= 1UL;
    (void)memset(&envelope, 0xA5, sizeof(envelope));
    TEST_CHECK(SafetyResolvedTimingEnvelopeCandidate_Build(
                   &source,
                   &identity,
                   &envelope) ==
               SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_RESULT_SOURCE_INVALID);
    TEST_CHECK(TestSafetyResolvedTimingEnvelope_IsZero(&envelope));

    TEST_CHECK(TestSafetyResolvedTimingEnvelope_MakeSource(&source));
    identity = TestSafetyResolvedTimingEnvelope_MakeIdentity(&source);
    identity.config_crc32c ^= 1UL;
    (void)memset(&envelope, 0xA5, sizeof(envelope));
    TEST_CHECK(SafetyResolvedTimingEnvelopeCandidate_Build(
                   &source,
                   &identity,
                   &envelope) ==
               SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_RESULT_IDENTITY_MISMATCH);
    TEST_CHECK(TestSafetyResolvedTimingEnvelope_IsZero(&envelope));

    identity = TestSafetyResolvedTimingEnvelope_MakeIdentity(&source);
    overlap.source = source;
    TEST_CHECK(SafetyResolvedTimingEnvelopeCandidate_Build(
                   &overlap.source,
                   &identity,
                   &overlap.envelope) ==
               SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResolvedTimingEnvelopeCandidate_IsValidForIdentity(
        &overlap.envelope,
        &identity));
    return 0U;
}

/*
 * 函数用途：锁定新增三项身份只按完整 32 位纯值封印的候选边界。
 * 调用场景：证明本候选未擅自声明零值或最大值的 authority 语义。
 * 关键约束：接受边界值不等于正式合同批准；未来 owner 仍须在构造前完成来源校验。
 */
static uint32_t TestSafetyResolvedTimingEnvelope_CallerValueBoundary(void)
{
    SafetyResolvedTimingSnapshot source;
    SafetyResolvedTimingIdentityCandidate identity;
    SafetyResolvedTimingEnvelopeCandidate envelope;

    TEST_CHECK(TestSafetyResolvedTimingEnvelope_MakeSource(&source));
    identity = TestSafetyResolvedTimingEnvelope_MakeIdentity(&source);
    identity.profile_catalog_crc32 = 0U;
    identity.safety_param_crc32 = 0U;
    identity.config_epoch = 0U;
    TEST_CHECK(SafetyResolvedTimingEnvelopeCandidate_Build(
                   &source,
                   &identity,
                   &envelope) ==
               SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResolvedTimingEnvelopeCandidate_IsValidForIdentity(
        &envelope,
        &identity));

    identity.profile_catalog_crc32 = UINT32_MAX;
    identity.safety_param_crc32 = UINT32_MAX;
    identity.config_epoch = UINT32_MAX;
    TEST_CHECK(SafetyResolvedTimingEnvelopeCandidate_Build(
                   &source,
                   &identity,
                   &envelope) ==
               SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResolvedTimingEnvelopeCandidate_IsValidForIdentity(
        &envelope,
        &identity));
    return 0U;
}

/*
 * 函数用途：依次执行全部解析后时序身份包络候选用例。
 * 调用场景：独立主机可执行程序入口。
 * 关键约束：返回首个失败类别，不执行产品端口、registry 写入或硬件副作用。
 */
int main(void)
{
    uint32_t result;

    result = TestSafetyResolvedTimingEnvelope_ValidBuild();
    if (result == 0U) {
        result = TestSafetyResolvedTimingEnvelope_IdentityMismatch();
    }
    if (result == 0U) {
        result = TestSafetyResolvedTimingEnvelope_ContentCorruption();
    }
    if (result == 0U) {
        result = TestSafetyResolvedTimingEnvelope_FailureAndOverlap();
    }
    if (result == 0U) {
        result = TestSafetyResolvedTimingEnvelope_CallerValueBoundary();
    }

    return (result == 0U) ? 0 : 1;
}
