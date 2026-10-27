/*
 * 测试职责：验证安全会话配置候选的同源绑定、机械投影、封印、损坏拒绝和失败清零。
 * 执行边界：只使用本地合成纯值，不查询产品 authority，不建立会话，也不授予 SensorSafe 权限。
 */
#include "safety_test_value_helpers.h"
#include "safety_config_source_integrity.h"
#include "safety_test_config_fixture.h"
#include "safety_session_config_candidate.h"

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
    } while (false)

/* 正向向量和重封印投影变异的外层 CRC32C；由固定规范化字段序列生成。 */
#define TEST_SAFETY_SESSION_CONFIG_EXPECTED_CRC32C 0x6798065CUL
#define TEST_SAFETY_SESSION_CONFIG_CHANGED_PROJECTION_CRC32C 0x1B53BDAEUL
#define TEST_SAFETY_SESSION_CONFIG_CROSS_CONFIG_CRC32C 0xB76DDA34UL

/* 测试夹具保存同一配置身份下的快照、时序身份和本地限制对象。 */
typedef struct {
    SafetyConfigSnapshot config;
    SafetyConfigGenerationCandidateState generation;
    SafetyResolvedTimingIdentityCandidate timing_identity;
    SafetyResolvedTimingConstraintsCandidate timing_constraints;
    SafetyOutputConfigCandidate output_config;
    SafetyConfigSourceSnapshot source;
} TestSafetySessionConfigFixture;

/*
 * 函数用途：填齐同一次提交的测量、AO 和四路 DO 原值并封印完整源。
 * 调用场景：会话配置夹具准备和交叉配置测试。
 * 关键约束：variant 只改变仍然有效的配置内容和提交身份。
 */
static void TestSafetySessionConfig_MakeSource(
    uint32_t variant,
    SafetyConfigSourceSnapshot *out_source)
{
    SafetyConfigSourceSnapshot source = {0};
    size_t channel;

    source.oil_level_frequency_hz = 5200U - (variant * 100U);
    source.oil_level_hysteresis_threshold_hz_x10 = 151U + variant;
    source.max_motor_speed_m_min_x100 = 200U - variant;
    source.tank_height_01mm = 200000U - (variant * 1000U);
    source.blind_zone_01mm = 3000U + (variant * 100U);
    source.commit.requested_generation = 11U + variant;
    source.commit.completed_generation = 11U + variant;
    source.commit.persisted_crc = 0x32547698UL ^ variant;
    source.commit.save_pending = 0U;
    source.commit.last_save_ok = 1U;
    source.commit.redundancy_ok = 1U;
    source.commit.generation_exhausted = 0U;
    source.output.ao.work_mode = 1U;
    source.output.ao.current_mode = 2U;
    source.output.ao.output_source = 3U;
    source.output.ao.range_0_01mm = 0;
    source.output.ao.range_100_01mm = 200000;
    source.output.ao.fault_mode = 0U;
    source.output.ao.fault_current_mA_x100 = 2200U;
    source.output.ao.power_on_current_mA_x100 = 2200U;
    for (channel = 0U; channel < SAFETY_CONFIG_OUTPUT_RELAY_COUNT; ++channel) {
        SafetyRelayConfigSourceValues *relay = &source.output.relay[channel];

        relay->operating_mode = 1U;
        relay->digital_source = 7U;
        relay->contact_type = 1U;
        relay->alarm_mode = 1U;
        relay->error_value = 5U;
        relay->alarm_source = SAFETY_OUTPUT_CONFIG_CANDIDATE_RELAY_SOURCE_INTERFACE;
        relay->HH_alarm_value = 0x43FA0000UL; /* 500 mm */
        relay->H_alarm_value = 0x43C80000UL; /* 400 mm */
        relay->L_alarm_value = 0x43480000UL; /* 200 mm */
        relay->LL_alarm_value = 0x42C80000UL; /* 100 mm */
        relay->alarm_hysteresis = 0x41200000UL; /* 10 mm */
    }
    SafetyTest_SealConfigSource(&source);
    *out_source = source;
}

/*
 * 函数用途：从给定配置建立通过现有内容层校验的八项解析后时序快照。
 * 调用场景：会话配置夹具准备。
 * 关键约束：正向 Profile 只在本地合成并置准入位，不修改真实注册表。
 */
static bool TestSafetySessionConfig_MakeTiming(
    const SafetyConfigSnapshot *config,
    SafetyResolvedTimingSnapshot *out_timing)
{
    SensorSafeProfileContract contract;
    uint32_t profile_config_crc32 = 0U;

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
    contract.name = "HOST_SYNTHETIC_LEVEL_WATER_SESSION_CONFIG";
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
               config,
               out_timing) ==
           SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_OK;
}

/*
 * 函数用途：建立同一配置身份下的完整会话配置测试夹具。
 * 调用场景：每个测试用例独立准备不可变基线。
 * 关键约束：config_epoch 只作为纯值传入，不赋予 authority 或保留值语义。
 */
static bool TestSafetySessionConfig_MakeFixture(
    uint32_t variant,
    uint32_t config_epoch,
    TestSafetySessionConfigFixture *out_fixture)
{
    SafetyConfigGenerationCandidateCompletion completion;
    SafetyConfigGenerationCandidateCommissioningReceipt receipt;
    SafetyResolvedTimingSnapshot timing;
    SafetyResolvedTimingEnvelopeCandidate envelope;
    TestSafetySessionConfig_MakeSource(variant, &out_fixture->source);
    if ((SafetyConfigSnapshot_Build(
             &out_fixture->source,
             &out_fixture->config) != SAFETY_CONFIG_SNAPSHOT_RESULT_OK) ||
        !TestSafetySessionConfig_MakeTiming(
            &out_fixture->config,
            &timing)) {
        return false;
    }

    /* 测量与输出消费同一份 SCFG 封印完整源，不再单独构造或重签缩减输出源。 */
    if (SafetyOutputConfigCandidate_Build(&out_fixture->source, &out_fixture->config,
            &out_fixture->output_config).code != SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK) {
        return false;
    }

    completion.ordinary_generation =
        out_fixture->config.source_param_generation;
    completion.persisted_crc32 = out_fixture->config.source_param_crc;
    receipt.local_authority_receipt_tag = 0x11111111UL ^ variant;
    receipt.commissioning_audit_receipt_tag = 0x22222222UL ^ variant;
    receipt.coordinate_baseline_receipt_tag = 0x33333333UL ^ variant;
    if ((SafetyConfigGenerationCandidate_Init(
             SAFETY_CONFIG_GENERATION_CANDIDATE_FIRST_GENERATION,
             1000U,
             &out_fixture->generation) !=
         SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_OK) ||
        (SafetyConfigGenerationCandidate_ApplyCommissioning(
             &out_fixture->generation,
             completion,
             receipt,
             false) !=
         SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_OK)) {
        return false;
    }

    (void)memset(
        &out_fixture->timing_identity,
        0,
        sizeof(out_fixture->timing_identity));
    out_fixture->timing_identity.profile_key = timing.profile_key;
    out_fixture->timing_identity.profile_contract_crc32 =
        timing.profile_contract_crc32;
    out_fixture->timing_identity.profile_config_crc32 =
        timing.profile_config_crc32;
    out_fixture->timing_identity.profile_catalog_crc32 =
        0xA1B2C3D4UL ^ variant;
    out_fixture->timing_identity.safety_param_crc32 =
        0x13579BDFUL ^ variant;
    out_fixture->timing_identity.config_crc32c = timing.config_crc32c;
    out_fixture->timing_identity.config_epoch = config_epoch;
    if (SafetyResolvedTimingEnvelopeCandidate_Build(
            &timing,
            &out_fixture->timing_identity,
            &envelope) !=
        SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_RESULT_OK) {
        return false;
    }

    return SafetyResolvedTimingConstraintsCandidate_Build(
               &envelope,
               &out_fixture->timing_identity,
               (uint32_t)timing.timing.max_data_age_ms,
               (uint32_t)timing.timing.max_inter_report_ms,
               &out_fixture->timing_constraints) ==
           SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_OK;
}

/*
 * 函数用途：检查会话配置候选对象的每个字节是否为零。
 * 调用场景：所有失败路径验证输出不残留旧配置、时序或投影。
 * 关键约束：只读完整对象表示，不解释字段语义。
 */
static bool TestSafetySessionConfig_IsZero(
    const SafetySessionConfigCandidate *candidate)
{
    return SafetyTest_AreBytesZero((const unsigned char *)candidate, sizeof(*candidate));
}

/*
 * 函数用途：验证完整来源复制、方式 5 投影、确定封印和重复组合一致性。
 * 调用场景：会话配置候选的主机正向基线。
 * 关键约束：成功只证明纯值绑定，不证明会话、准入或端口可用。
 */
static uint32_t TestSafetySessionConfig_ValidCompose(void)
{
    TestSafetySessionConfigFixture fixture;
    SafetySessionConfigCandidate candidate;
    SafetySessionConfigCandidate second;

    TEST_CHECK(TestSafetySessionConfig_MakeFixture(
        0U, 0x2468ACE0UL, &fixture));
    TEST_CHECK(SafetySessionConfigCandidate_Compose(
                   &fixture.config,
                   &fixture.generation,
                   &fixture.timing_constraints,
                   &fixture.timing_identity,
                   &fixture.output_config,
                   &candidate) ==
               SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_OK);
    TEST_CHECK(sizeof(candidate) ==
               SAFETY_SESSION_CONFIG_CANDIDATE_STRUCT_SIZE);
    TEST_CHECK(candidate.schema_version == 6U);
    TEST_CHECK(candidate.struct_size ==
               SAFETY_SESSION_CONFIG_CANDIDATE_STRUCT_SIZE);
    TEST_CHECK(candidate.safety_config_generation ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_FIRST_GENERATION);
    TEST_CHECK(candidate.safety_config_generation !=
               candidate.config_snapshot.source_param_generation);
    TEST_CHECK(memcmp(
                   &candidate.config_snapshot,
                   &fixture.config,
                   sizeof(fixture.config)) == 0);
    TEST_CHECK(memcmp(&candidate.output_config, &fixture.output_config,
        sizeof(fixture.output_config)) == 0);
    TEST_CHECK(sizeof(candidate.output_config.ao) == 52U);
    TEST_CHECK(memcmp(&candidate.output_config.ao, &fixture.source.output.ao,
        sizeof(fixture.source.output.ao)) == 0);
    TEST_CHECK(memcmp(
                   &candidate.resolved_timing_constraints,
                   &fixture.timing_constraints,
                   sizeof(fixture.timing_constraints)) == 0);
    TEST_CHECK(candidate.fixed_frequency.target_frequency_hz_x1000 ==
               fixture.config.target_frequency_hz_x1000);
    TEST_CHECK(candidate.fixed_frequency.deadband_hz_x1000 ==
               fixture.config.deadband_hz_x1000);
    TEST_CHECK(candidate.fixed_frequency.min_speed_x100 ==
               fixture.config.motion_command_min_raw);
    TEST_CHECK(candidate.fixed_frequency.max_speed_x100 ==
               fixture.config.motion_command_max_raw);
    TEST_CHECK(candidate.fixed_frequency.error_full_scale_hz_x1000 ==
               fixture.config.error_full_scale_hz_x1000);
    TEST_CHECK(candidate.fixed_frequency.stable_sample_count ==
               fixture.config.stable_sample_count);
    TEST_CHECK(candidate.session_config_crc32c_inverse ==
               (~candidate.session_config_crc32c));
    TEST_CHECK(candidate.session_config_crc32c ==
               TEST_SAFETY_SESSION_CONFIG_EXPECTED_CRC32C);
    TEST_CHECK(SafetySessionConfigCandidate_IsValidForIdentity(
        &candidate, &fixture.timing_identity));

    TEST_CHECK(SafetySessionConfigCandidate_Compose(
                   &fixture.config,
                   &fixture.generation,
                   &fixture.timing_constraints,
                   &fixture.timing_identity,
                   &fixture.output_config,
                   &second) ==
               SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_OK);
    TEST_CHECK(memcmp(&candidate, &second, sizeof(candidate)) == 0);
    return 0U;
}

/*
 * 函数用途：验证两份各自有效但配置身份不同的对象不能交叉组合。
 * 调用场景：参数更新后旧时序重放和跨会话拼接故障注入。
 * 关键约束：时序对象先对自身身份保持有效，再由最外层配置 CRC 关系拒绝。
 */
static uint32_t TestSafetySessionConfig_CrossConfigRejected(void)
{
    TestSafetySessionConfigFixture first;
    TestSafetySessionConfigFixture second;
    SafetySessionConfigCandidate candidate;
    SafetySessionConfigCandidate first_candidate;
    SafetySessionConfigCandidate second_candidate;
    SafetySessionConfigCandidate sealed_mixed_candidate;

    TEST_CHECK(TestSafetySessionConfig_MakeFixture(
        0U, 0x2468ACE0UL, &first));
    TEST_CHECK(TestSafetySessionConfig_MakeFixture(
        1U, 0x2468ACE1UL, &second));
    (void)memset(&candidate, 0xA5, sizeof(candidate));
    TEST_CHECK(SafetySessionConfigCandidate_Compose(
                   &first.config,
                   &first.generation,
                   &second.timing_constraints,
                   &second.timing_identity,
                   &first.output_config,
                   &candidate) ==
               SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_CONFIG_IDENTITY_MISMATCH);
    TEST_CHECK(TestSafetySessionConfig_IsZero(&candidate));
    (void)memset(&candidate, 0xA5, sizeof(candidate));
    TEST_CHECK(SafetySessionConfigCandidate_Compose(
                   &second.config,
                   &second.generation,
                   &first.timing_constraints,
                   &first.timing_identity,
                   &second.output_config,
                   &candidate) ==
               SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_CONFIG_IDENTITY_MISMATCH);
    TEST_CHECK(TestSafetySessionConfig_IsZero(&candidate));

    TEST_CHECK(SafetySessionConfigCandidate_Compose(
                   &first.config,
                   &first.generation,
                   &first.timing_constraints,
                   &first.timing_identity,
                   &first.output_config,
                   &first_candidate) ==
               SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetySessionConfigCandidate_Compose(
                   &second.config,
                   &second.generation,
                   &second.timing_constraints,
                   &second.timing_identity,
                   &second.output_config,
                   &second_candidate) ==
               SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_OK);
    sealed_mixed_candidate = first_candidate;
    sealed_mixed_candidate.config_snapshot = second_candidate.config_snapshot;
    sealed_mixed_candidate.fixed_frequency = second_candidate.fixed_frequency;
    TEST_CHECK(SafetySessionConfigCandidate_CalculateCrc(
                   &sealed_mixed_candidate) ==
               TEST_SAFETY_SESSION_CONFIG_CROSS_CONFIG_CRC32C);
    sealed_mixed_candidate.session_config_crc32c =
        TEST_SAFETY_SESSION_CONFIG_CROSS_CONFIG_CRC32C;
    sealed_mixed_candidate.session_config_crc32c_inverse =
        ~sealed_mixed_candidate.session_config_crc32c;
    TEST_CHECK(!SafetySessionConfigCandidate_IsValidForIdentity(
        &sealed_mixed_candidate, &first.timing_identity));
    return 0U;
}

/*
 * 函数用途：验证会话只接受已投运、未撤销、未锁定且同源的安全代次。
 * 调用场景：代次损坏、未投运、恢复出厂撤销、维护锁和跨配置混配故障注入。
 * 关键约束：所有拒绝路径必须清零输出，普通参数代次与安全代次允许数值不同。
 */
static uint32_t TestSafetySessionConfig_GenerationBinding(void)
{
    TestSafetySessionConfigFixture first;
    TestSafetySessionConfigFixture second;
    SafetyConfigGenerationCandidateState generation;
    SafetyConfigGenerationCandidateCompletion completion;
    SafetyConfigGenerationCandidateCommissioningReceipt receipt;
    SafetySessionConfigCandidate candidate;

    TEST_CHECK(TestSafetySessionConfig_MakeFixture(
        0U, 0x2468ACE0UL, &first));
    TEST_CHECK(TestSafetySessionConfig_MakeFixture(
        1U, 0x2468ACE1UL, &second));

    (void)memset(&candidate, 0xA5, sizeof(candidate));
    TEST_CHECK(SafetySessionConfigCandidate_Compose(
                   &first.config,
                   &second.generation,
                   &first.timing_constraints,
                   &first.timing_identity,
                   &first.output_config,
                   &candidate) ==
               SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_GENERATION_SOURCE_MISMATCH);
    TEST_CHECK(TestSafetySessionConfig_IsZero(&candidate));

    generation = first.generation;
    generation.state_crc32c ^= 1UL;
    (void)memset(&candidate, 0xA5, sizeof(candidate));
    TEST_CHECK(SafetySessionConfigCandidate_Compose(
                   &first.config,
                   &generation,
                   &first.timing_constraints,
                   &first.timing_identity,
                   &first.output_config,
                   &candidate) ==
               SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_GENERATION_INVALID);
    TEST_CHECK(TestSafetySessionConfig_IsZero(&candidate));

    TEST_CHECK(SafetyConfigGenerationCandidate_Init(
                   SAFETY_CONFIG_GENERATION_CANDIDATE_FIRST_GENERATION,
                   1000U,
                   &generation) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_OK);
    (void)memset(&candidate, 0xA5, sizeof(candidate));
    TEST_CHECK(SafetySessionConfigCandidate_Compose(
                   &first.config,
                   &generation,
                   &first.timing_constraints,
                   &first.timing_identity,
                   &first.output_config,
                   &candidate) ==
               SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_GENERATION_INVALID);
    TEST_CHECK(TestSafetySessionConfig_IsZero(&candidate));

    generation = first.generation;
    TEST_CHECK(SafetyConfigGenerationCandidate_RevokeForFactoryReset(
                   &generation, 0x77777777UL, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_OK);
    (void)memset(&candidate, 0xA5, sizeof(candidate));
    TEST_CHECK(SafetySessionConfigCandidate_Compose(
                   &first.config,
                   &generation,
                   &first.timing_constraints,
                   &first.timing_identity,
                   &first.output_config,
                   &candidate) ==
               SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_GENERATION_INVALID);
    TEST_CHECK(TestSafetySessionConfig_IsZero(&candidate));

    TEST_CHECK(SafetyConfigGenerationCandidate_Init(
                   SAFETY_CONFIG_GENERATION_CANDIDATE_FIRST_GENERATION,
                   2U,
                   &generation) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_OK);
    completion.ordinary_generation = first.config.source_param_generation;
    completion.persisted_crc32 = first.config.source_param_crc;
    receipt.local_authority_receipt_tag = 0x11111111UL;
    receipt.commissioning_audit_receipt_tag = 0x22222222UL;
    receipt.coordinate_baseline_receipt_tag = 0x33333333UL;
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCommissioning(
                   &generation,
                   completion,
                   receipt,
                   false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_OK);
    completion.ordinary_generation++;
    completion.persisted_crc32 ^= 1UL;
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCompletion(
                   &generation,
                   completion,
                   false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_MAINTENANCE_LOCK_APPLIED);
    (void)memset(&candidate, 0xA5, sizeof(candidate));
    TEST_CHECK(SafetySessionConfigCandidate_Compose(
                   &first.config,
                   &generation,
                   &first.timing_constraints,
                   &first.timing_identity,
                   &first.output_config,
                   &candidate) ==
               SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_GENERATION_INVALID);
    TEST_CHECK(TestSafetySessionConfig_IsZero(&candidate));
    return 0U;
}

/*
 * 函数用途：验证时序身份任一组成字段错配均失败关闭并清零输出。
 * 调用场景：目录、参数、配置代次或 Profile 身份错配故障注入。
 * 关键约束：每次只改变一个期望身份事实，不修改已封印时序对象。
 */
static uint32_t TestSafetySessionConfig_TimingIdentityMismatch(void)
{
    TestSafetySessionConfigFixture fixture;
    SafetyResolvedTimingIdentityCandidate changed;
    SafetySessionConfigCandidate candidate;

    TEST_CHECK(TestSafetySessionConfig_MakeFixture(
        0U, 0x2468ACE0UL, &fixture));

#define TEST_REJECT_CHANGED_IDENTITY(change_)                                      \
    do {                                                                            \
        changed = fixture.timing_identity;                                           \
        (change_);                                                                   \
        (void)memset(&candidate, 0xA5, sizeof(candidate));                           \
        TEST_CHECK(SafetySessionConfigCandidate_Compose(                             \
                       &fixture.config,                                              \
                       &fixture.generation,                                          \
                       &fixture.timing_constraints,                                  \
                       &changed,                                                     \
                       &fixture.output_config, \
                       &candidate) ==                                                \
                   SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_TIMING_OR_IDENTITY_INVALID); \
        TEST_CHECK(TestSafetySessionConfig_IsZero(&candidate));                     \
    } while (false)

    TEST_REJECT_CHANGED_IDENTITY(changed.profile_key.sensor_type ^= 1U);
    TEST_REJECT_CHANGED_IDENTITY(changed.profile_key.profile_id ^= 1U);
    TEST_REJECT_CHANGED_IDENTITY(changed.profile_key.profile_version ^= 1U);
    TEST_REJECT_CHANGED_IDENTITY(
        changed.profile_key.safety_function_id ^= 1U);
    TEST_REJECT_CHANGED_IDENTITY(changed.profile_contract_crc32 ^= 1UL);
    TEST_REJECT_CHANGED_IDENTITY(changed.profile_config_crc32 ^= 1UL);
    TEST_REJECT_CHANGED_IDENTITY(changed.profile_catalog_crc32 ^= 1UL);
    TEST_REJECT_CHANGED_IDENTITY(changed.safety_param_crc32 ^= 1UL);
    TEST_REJECT_CHANGED_IDENTITY(changed.config_crc32c ^= 1UL);
    TEST_REJECT_CHANGED_IDENTITY(changed.config_epoch ^= 1UL);

#undef TEST_REJECT_CHANGED_IDENTITY

    return 0U;
}

/*
 * 函数用途：验证输入嵌套对象损坏在组合前被各自校验器拒绝。
 * 调用场景：配置快照和解析后时序限制的随机损坏模型。
 * 关键约束：输出预填非零，失败后必须完整清零。
 */
static uint32_t TestSafetySessionConfig_SourceCorruption(void)
{
    TestSafetySessionConfigFixture fixture;
    SafetyConfigSnapshot damaged_config;
    SafetyResolvedTimingConstraintsCandidate damaged_timing;
    SafetySessionConfigCandidate candidate;

    TEST_CHECK(TestSafetySessionConfig_MakeFixture(
        0U, 0x2468ACE0UL, &fixture));

    damaged_config = fixture.config;
    damaged_config.target_frequency_hz_x1000++;
    (void)memset(&candidate, 0xA5, sizeof(candidate));
    TEST_CHECK(SafetySessionConfigCandidate_Compose(
                   &damaged_config,
                   &fixture.generation,
                   &fixture.timing_constraints,
                   &fixture.timing_identity,
                   &fixture.output_config,
                   &candidate) ==
               SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_CONFIG_INVALID);
    TEST_CHECK(TestSafetySessionConfig_IsZero(&candidate));

    damaged_timing = fixture.timing_constraints;
    damaged_timing.constraints_crc32c ^= 1UL;
    (void)memset(&candidate, 0xA5, sizeof(candidate));
    TEST_CHECK(SafetySessionConfigCandidate_Compose(
                   &fixture.config,
                   &fixture.generation,
                   &damaged_timing,
                   &fixture.timing_identity,
                   &fixture.output_config,
                   &candidate) ==
               SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_TIMING_OR_IDENTITY_INVALID);
    TEST_CHECK(TestSafetySessionConfig_IsZero(&candidate));
    return 0U;
}

/*
 * 函数用途：验证外层元数据、嵌套对象和机械投影的未封印变化均被拒绝。
 * 调用场景：候选对象复制后的逐层随机损坏模型。
 * 关键约束：每次从同一有效基线只修改一个字段。
 */
static uint32_t TestSafetySessionConfig_ContentCorruption(void)
{
    TestSafetySessionConfigFixture fixture;
    SafetyResolvedTimingIdentityCandidate changed_identity;
    SafetySessionConfigCandidate baseline;
    SafetySessionConfigCandidate damaged;

    TEST_CHECK(TestSafetySessionConfig_MakeFixture(
        0U, 0x2468ACE0UL, &fixture));
    TEST_CHECK(SafetySessionConfigCandidate_Compose(
                   &fixture.config,
                   &fixture.generation,
                   &fixture.timing_constraints,
                   &fixture.timing_identity,
                   &fixture.output_config,
                   &baseline) ==
               SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_OK);

    damaged = baseline;
    damaged.schema_version++;
    TEST_CHECK(!SafetySessionConfigCandidate_IsValidForIdentity(
        &damaged, &fixture.timing_identity));
    damaged = baseline;
    damaged.struct_size++;
    TEST_CHECK(!SafetySessionConfigCandidate_IsValidForIdentity(
        &damaged, &fixture.timing_identity));
    damaged = baseline;
    damaged.session_config_crc32c ^= 1UL;
    TEST_CHECK(!SafetySessionConfigCandidate_IsValidForIdentity(
        &damaged, &fixture.timing_identity));
    damaged = baseline;
    damaged.session_config_crc32c_inverse ^= 1UL;
    TEST_CHECK(!SafetySessionConfigCandidate_IsValidForIdentity(
        &damaged, &fixture.timing_identity));
    damaged = baseline;
    damaged.safety_config_generation++;
    TEST_CHECK(!SafetySessionConfigCandidate_IsValidForIdentity(
        &damaged, &fixture.timing_identity));
    damaged = baseline;
    damaged.config_snapshot.config_crc32c ^= 1UL;
    TEST_CHECK(!SafetySessionConfigCandidate_IsValidForIdentity(
        &damaged, &fixture.timing_identity));
    damaged = baseline;
    damaged.resolved_timing_constraints.constraints_crc32c ^= 1UL;
    TEST_CHECK(!SafetySessionConfigCandidate_IsValidForIdentity(
        &damaged, &fixture.timing_identity));
    damaged = baseline;
    damaged.fixed_frequency.stable_sample_count++;
    TEST_CHECK(!SafetySessionConfigCandidate_IsValidForIdentity(
        &damaged, &fixture.timing_identity));

    changed_identity = fixture.timing_identity;
    changed_identity.config_epoch ^= 1UL;
    TEST_CHECK(!SafetySessionConfigCandidate_IsValidForIdentity(
        &baseline, &changed_identity));
    return 0U;
}

/*
 * 函数用途：验证外层 CRC 自洽时仍独立拒绝与快照不一致的合法算法配置。
 * 调用场景：防止攻击者或复制故障以重封印绕过机械投影复核。
 * 关键约束：变异后的算法配置本身有效，仅违反从同一快照重新派生的六字段关系。
 */
static uint32_t TestSafetySessionConfig_SealedProjectionMismatch(void)
{
    TestSafetySessionConfigFixture fixture;
    SafetySessionConfigCandidate candidate;

    TEST_CHECK(TestSafetySessionConfig_MakeFixture(
        0U, 0x2468ACE0UL, &fixture));
    TEST_CHECK(SafetySessionConfigCandidate_Compose(
                   &fixture.config,
                   &fixture.generation,
                   &fixture.timing_constraints,
                   &fixture.timing_identity,
                   &fixture.output_config,
                   &candidate) ==
               SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_OK);

    candidate.fixed_frequency.min_speed_x100++;
    TEST_CHECK(SafetyFixedFrequency_ValidateConfig(
                   &candidate.fixed_frequency) ==
               SAFETY_FIXED_FREQUENCY_RESULT_OK);
    TEST_CHECK(SafetySessionConfigCandidate_CalculateCrc(&candidate) ==
               TEST_SAFETY_SESSION_CONFIG_CHANGED_PROJECTION_CRC32C);
    candidate.session_config_crc32c =
        TEST_SAFETY_SESSION_CONFIG_CHANGED_PROJECTION_CRC32C;
    candidate.session_config_crc32c_inverse =
        ~candidate.session_config_crc32c;
    TEST_CHECK(!SafetySessionConfigCandidate_IsValidForIdentity(
        &candidate, &fixture.timing_identity));
    return 0U;
}

/*
 * 函数用途：验证 config_epoch 的边界纯值不会被本层误解释为保留身份。
 * 调用场景：保持与现有时序包络候选相同的纯值语义。
 * 关键约束：通过不表示这些值已由正式 authority 签发。
 */
static uint32_t TestSafetySessionConfig_ConfigEpochPureValues(void)
{
    TestSafetySessionConfigFixture fixture;
    SafetySessionConfigCandidate candidate;

    TEST_CHECK(TestSafetySessionConfig_MakeFixture(0U, 0U, &fixture));
    TEST_CHECK(SafetySessionConfigCandidate_Compose(
                   &fixture.config,
                   &fixture.generation,
                   &fixture.timing_constraints,
                   &fixture.timing_identity,
                   &fixture.output_config,
                   &candidate) ==
               SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetySessionConfigCandidate_IsValidForIdentity(
        &candidate, &fixture.timing_identity));

    TEST_CHECK(TestSafetySessionConfig_MakeFixture(
        0U, UINT32_MAX, &fixture));
    TEST_CHECK(SafetySessionConfigCandidate_Compose(
                   &fixture.config,
                   &fixture.generation,
                   &fixture.timing_constraints,
                   &fixture.timing_identity,
                   &fixture.output_config,
                   &candidate) ==
               SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetySessionConfigCandidate_IsValidForIdentity(
        &candidate, &fixture.timing_identity));
    return 0U;
}

/*
 * 函数用途：验证空参数失败清零以及既有四种来源与输出存储重叠。
 * 调用场景：候选组合 API 的防御性边界和原地复用场景。
 * 关键约束：实现必须在清空输出前完整复制全部指针输入。
 */
static uint32_t TestSafetySessionConfig_FailureAndOverlap(void)
{
    union {
        SafetyConfigSnapshot config;
        SafetySessionConfigCandidate candidate;
    } config_overlap;
    union {
        SafetyResolvedTimingConstraintsCandidate constraints;
        SafetySessionConfigCandidate candidate;
    } timing_overlap;
    union {
        SafetyConfigGenerationCandidateState generation;
        SafetySessionConfigCandidate candidate;
    } generation_overlap;
    union {
        SafetyResolvedTimingIdentityCandidate identity;
        SafetySessionConfigCandidate candidate;
    } identity_overlap;
    TestSafetySessionConfigFixture fixture;
    SafetySessionConfigCandidate candidate;

    TEST_CHECK(TestSafetySessionConfig_MakeFixture(
        0U, 0x2468ACE0UL, &fixture));
    TEST_CHECK(SafetySessionConfigCandidate_Compose(
                   &fixture.config,
                   &fixture.generation,
                   &fixture.timing_constraints,
                   &fixture.timing_identity,
                   &fixture.output_config,
                   NULL) ==
               SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_INVALID_ARGUMENT);

    (void)memset(&candidate, 0xA5, sizeof(candidate));
    TEST_CHECK(SafetySessionConfigCandidate_Compose(
                   NULL,
                   &fixture.generation,
                   &fixture.timing_constraints,
                   &fixture.timing_identity,
                   &fixture.output_config,
                   &candidate) ==
               SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetySessionConfig_IsZero(&candidate));
    (void)memset(&candidate, 0xA5, sizeof(candidate));
    TEST_CHECK(SafetySessionConfigCandidate_Compose(
                   &fixture.config,
                   NULL,
                   &fixture.timing_constraints,
                   &fixture.timing_identity,
                   &fixture.output_config,
                   &candidate) ==
               SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetySessionConfig_IsZero(&candidate));
    (void)memset(&candidate, 0xA5, sizeof(candidate));
    TEST_CHECK(SafetySessionConfigCandidate_Compose(
                   &fixture.config,
                   &fixture.generation,
                   NULL,
                   &fixture.timing_identity,
                   &fixture.output_config,
                   &candidate) ==
               SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetySessionConfig_IsZero(&candidate));
    (void)memset(&candidate, 0xA5, sizeof(candidate));
    TEST_CHECK(SafetySessionConfigCandidate_Compose(
                   &fixture.config,
                   &fixture.generation,
                   &fixture.timing_constraints,
                   NULL,
                   &fixture.output_config,
                   &candidate) ==
               SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetySessionConfig_IsZero(&candidate));
    TEST_CHECK(!SafetySessionConfigCandidate_IsValidForIdentity(
        NULL, &fixture.timing_identity));
    TEST_CHECK(!SafetySessionConfigCandidate_IsValidForIdentity(
        &candidate, NULL));

    config_overlap.config = fixture.config;
    TEST_CHECK(SafetySessionConfigCandidate_Compose(
                   &config_overlap.config,
                   &fixture.generation,
                   &fixture.timing_constraints,
                   &fixture.timing_identity,
                   &fixture.output_config,
                   &config_overlap.candidate) ==
               SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetySessionConfigCandidate_IsValidForIdentity(
        &config_overlap.candidate, &fixture.timing_identity));

    generation_overlap.generation = fixture.generation;
    TEST_CHECK(SafetySessionConfigCandidate_Compose(
                   &fixture.config,
                   &generation_overlap.generation,
                   &fixture.timing_constraints,
                   &fixture.timing_identity,
                   &fixture.output_config,
                   &generation_overlap.candidate) ==
               SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetySessionConfigCandidate_IsValidForIdentity(
        &generation_overlap.candidate, &fixture.timing_identity));

    timing_overlap.constraints = fixture.timing_constraints;
    TEST_CHECK(SafetySessionConfigCandidate_Compose(
                   &fixture.config,
                   &fixture.generation,
                   &timing_overlap.constraints,
                   &fixture.timing_identity,
                   &fixture.output_config,
                   &timing_overlap.candidate) ==
               SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetySessionConfigCandidate_IsValidForIdentity(
        &timing_overlap.candidate, &fixture.timing_identity));

    identity_overlap.identity = fixture.timing_identity;
    TEST_CHECK(SafetySessionConfigCandidate_Compose(
                   &fixture.config,
                   &fixture.generation,
                   &fixture.timing_constraints,
                   &identity_overlap.identity,
                   &fixture.output_config,
                   &identity_overlap.candidate) ==
               SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetySessionConfigCandidate_IsValidForIdentity(
        &identity_overlap.candidate, &fixture.timing_identity));
    return 0U;
}

/*
 * 函数用途：验证输出配置是同代会话的必需输入，独立内外封印均不可省略。
 * 调用场景：原配置不兼容、跨代、旧布局重放和完整对象逐位损坏测试。
 * 关键约束：只验证纯值接线；详细拒绝字段仍由原配置检查接口返回。
 */
static uint32_t TestSafetySessionConfig_OutputBinding(void)
{
    TestSafetySessionConfigFixture first, second;
    SafetyOutputConfigCandidate output;
    SafetyOutputConfigCandidateResult error;
    SafetySessionConfigCandidate baseline, candidate;
    size_t byte_index;
    size_t channel;
    uint32_t bit;

    TEST_CHECK(TestSafetySessionConfig_MakeFixture(0U, 0x2468ACE0UL, &first));
    TEST_CHECK(TestSafetySessionConfig_MakeFixture(1U, 0x2468ACE1UL, &second));
    TEST_CHECK(SafetySessionConfigCandidate_Compose(&first.config, &first.generation,
        &first.timing_constraints, &first.timing_identity, &first.output_config, &baseline) ==
        SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_OK);
    (void)memset(&candidate, 0xA5, sizeof(candidate));
    TEST_CHECK(SafetySessionConfigCandidate_Compose(&first.config, &first.generation,
        &first.timing_constraints, &first.timing_identity, NULL, &candidate) ==
        SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetySessionConfig_IsZero(&candidate));
    TEST_CHECK(SafetySessionConfigCandidate_Compose(&first.config, &first.generation,
        &first.timing_constraints, &first.timing_identity, &second.output_config, &candidate) ==
        SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_OUTPUT_CONFIG_INVALID);
    TEST_CHECK(TestSafetySessionConfig_IsZero(&candidate));

    /* 四路中任一路来源错误都禁止组成会话，必须准确报告 DO3/DO4 而非只检查前两路。 */
    for (channel = 0U; channel < SAFETY_OUTPUT_CONFIG_CANDIDATE_RELAY_COUNT; ++channel) {
        SafetyConfigSourceSnapshot bad_source = first.source;
        SafetyConfigSnapshot bad_measurement;

        bad_source.output.relay[channel].alarm_source = 0U;
        SafetyTest_SealConfigSource(&bad_source);
        TEST_CHECK(SafetyConfigSnapshot_Build(&bad_source, &bad_measurement) ==
            SAFETY_CONFIG_SNAPSHOT_RESULT_OK);
        error = SafetyOutputConfigCandidate_Build(&bad_source, &bad_measurement, &output);
        TEST_CHECK(error.code == SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_RELAY_INCOMPATIBLE);
        TEST_CHECK((error.relay_channel == (uint32_t)channel + 1U) &&
            (error.field == SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_SOURCE));
        TEST_CHECK(SafetySessionConfigCandidate_Compose(&first.config, &first.generation,
            &first.timing_constraints, &first.timing_identity, &output, &candidate) ==
            SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_OUTPUT_CONFIG_INVALID);
        TEST_CHECK(TestSafetySessionConfig_IsZero(&candidate));
    }

    /* 整个四路输出输入的单比特损坏均在组合时拒绝，不发布部分会话。 */
    for (byte_index = 0U; byte_index < sizeof(output); ++byte_index) {
        for (bit = 0U; bit < 8U; ++bit) {
            unsigned char *bytes;
            output = first.output_config;
            bytes = (unsigned char *)&output;
            bytes[byte_index] ^= (unsigned char)(1U << bit);
            TEST_CHECK(SafetySessionConfigCandidate_Compose(&first.config, &first.generation,
                &first.timing_constraints, &first.timing_identity, &output, &candidate) ==
                SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_OUTPUT_CONFIG_INVALID);
            TEST_CHECK(TestSafetySessionConfig_IsZero(&candidate));
        }
    }
    /* 完整会话逐位校验包含新增输出值；没有改变字段的对象仍须保持有效。 */
    for (byte_index = 0U; byte_index < sizeof(candidate); ++byte_index) {
        for (bit = 0U; bit < 8U; ++bit) {
            unsigned char *bytes;
            candidate = baseline;
            bytes = (unsigned char *)&candidate;
            bytes[byte_index] ^= (unsigned char)(1U << bit);
            TEST_CHECK(!SafetySessionConfigCandidate_IsValidForIdentity(
                &candidate, &first.timing_identity));
        }
    }
    candidate = baseline;
    candidate.output_config = second.output_config;
    candidate.session_config_crc32c = SafetySessionConfigCandidate_CalculateCrc(&candidate);
    candidate.session_config_crc32c_inverse = ~candidate.session_config_crc32c;
    TEST_CHECK(!SafetySessionConfigCandidate_IsValidForIdentity(&candidate, &first.timing_identity));

    /* 内层自洽、同身份的新输出值不能在会话中未重封印地替换旧配置。 */
    first.source.output.ao.range_100_01mm = 180000;
    SafetyTest_SealConfigSource(&first.source);
    TEST_CHECK(SafetyConfigSnapshot_Build(&first.source, &first.config) ==
        SAFETY_CONFIG_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyOutputConfigCandidate_Build(&first.source, &first.config, &output).code ==
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK);
    candidate = baseline;
    candidate.output_config = output;
    TEST_CHECK(!SafetySessionConfigCandidate_IsValidForIdentity(&candidate, &first.timing_identity));
    candidate = baseline;
    candidate.schema_version = 2U;
    candidate.struct_size = 204U;
    candidate.session_config_crc32c = SafetySessionConfigCandidate_CalculateCrc(&candidate);
    candidate.session_config_crc32c_inverse = ~candidate.session_config_crc32c;
    TEST_CHECK(!SafetySessionConfigCandidate_IsValidForIdentity(&candidate, &first.timing_identity));
    candidate = baseline;
    candidate.schema_version = 3U;
    candidate.struct_size = 288U;
    candidate.session_config_crc32c = SafetySessionConfigCandidate_CalculateCrc(&candidate);
    candidate.session_config_crc32c_inverse = ~candidate.session_config_crc32c;
    TEST_CHECK(!SafetySessionConfigCandidate_IsValidForIdentity(&candidate, &first.timing_identity));
    TEST_CHECK(SafetySessionConfigCandidate_IsValidForIdentity(&baseline, &first.timing_identity));
    return 0U;
}

/*
 * 函数用途：验证新增输出输入与会话输出完整及双向部分重叠时先复制后清空。
 * 调用场景：host-only 联合体别名夹具，沿用原会话接口允许别名的合同。
 * 关键约束：Rule 19.2 偏离候选只存在于主机测试，不进入产品实现。
 */
static uint32_t TestSafetySessionConfig_OutputOverlap(void)
{
    union {
        SafetyOutputConfigCandidate output;
        SafetySessionConfigCandidate session;
        struct { uint32_t prefix; SafetyOutputConfigCandidate value; } shifted_output;
        struct { uint32_t prefix; SafetySessionConfigCandidate value; } shifted_session;
    } arena;
    TestSafetySessionConfigFixture fixture;

    TEST_CHECK(TestSafetySessionConfig_MakeFixture(0U, 0x2468ACE0UL, &fixture));
    arena.output = fixture.output_config;
    TEST_CHECK(SafetySessionConfigCandidate_Compose(&fixture.config, &fixture.generation,
        &fixture.timing_constraints, &fixture.timing_identity, &arena.output, &arena.session) ==
        SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetySessionConfigCandidate_IsValidForIdentity(&arena.session, &fixture.timing_identity));
    arena.shifted_output.value = fixture.output_config;
    TEST_CHECK(SafetySessionConfigCandidate_Compose(&fixture.config, &fixture.generation,
        &fixture.timing_constraints, &fixture.timing_identity, &arena.shifted_output.value, &arena.session) ==
        SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetySessionConfigCandidate_IsValidForIdentity(&arena.session, &fixture.timing_identity));
    arena.output = fixture.output_config;
    TEST_CHECK(SafetySessionConfigCandidate_Compose(&fixture.config, &fixture.generation,
        &fixture.timing_constraints, &fixture.timing_identity, &arena.output, &arena.shifted_session.value) ==
        SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetySessionConfigCandidate_IsValidForIdentity(
        &arena.shifted_session.value, &fixture.timing_identity));
    return 0U;
}

/*
 * 测试用途：AO 关闭成为不可变会话的一部分，不能未重封印地热改开关。
 * 关键约束：仅组合纯值；旧 schema 和任一被替换内层仍必须失败关闭。
 */
static uint32_t TestSafetySessionConfig_OptionalAo(void)
{
    TestSafetySessionConfigFixture fixture;
    SafetySessionConfigCandidate enabled, disabled, changed;
    SafetyOutputConfigCandidate output;

    TEST_CHECK(TestSafetySessionConfig_MakeFixture(0U, 0x2468ACE0UL, &fixture));
    TEST_CHECK(SafetySessionConfigCandidate_Compose(&fixture.config, &fixture.generation,
        &fixture.timing_constraints, &fixture.timing_identity, &fixture.output_config, &enabled) ==
        SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_OK);
    fixture.source.output.ao.work_mode = 0U;
    fixture.source.output.ao.range_100_01mm = fixture.source.output.ao.range_0_01mm;
    SafetyTest_SealConfigSource(&fixture.source);
    TEST_CHECK(SafetyConfigSnapshot_Build(&fixture.source, &fixture.config) ==
        SAFETY_CONFIG_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyOutputConfigCandidate_Build(&fixture.source, &fixture.config, &output).code ==
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetySessionConfigCandidate_Compose(&fixture.config, &fixture.generation,
        &fixture.timing_constraints, &fixture.timing_identity, &output, &disabled) ==
        SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_OK);
    TEST_CHECK(disabled.output_config.ao_participation == SAFETY_AO_PARTICIPATION_DISABLED);
    TEST_CHECK(memcmp(&disabled.output_config.ao, &fixture.source.output.ao,
        sizeof(fixture.source.output.ao)) == 0);
    TEST_CHECK(disabled.session_config_crc32c != enabled.session_config_crc32c);
    TEST_CHECK(SafetySessionConfigCandidate_IsValidForIdentity(&disabled, &fixture.timing_identity));
    fixture.source.output.ao.work_mode = 1U;
    TEST_CHECK(disabled.output_config.ao_participation == SAFETY_AO_PARTICIPATION_DISABLED);
    TEST_CHECK(SafetySessionConfigCandidate_IsValidForIdentity(&disabled, &fixture.timing_identity));
    changed = disabled;
    changed.output_config = enabled.output_config;
    TEST_CHECK(!SafetySessionConfigCandidate_IsValidForIdentity(&changed, &fixture.timing_identity));
    changed = disabled;
    changed.output_config.ao_participation = SAFETY_AO_PARTICIPATION_ENABLED;
    changed.session_config_crc32c = SafetySessionConfigCandidate_CalculateCrc(&changed);
    changed.session_config_crc32c_inverse = ~changed.session_config_crc32c;
    TEST_CHECK(!SafetySessionConfigCandidate_IsValidForIdentity(&changed, &fixture.timing_identity));
    changed = enabled;
    changed.schema_version = 4U;
    changed.struct_size = 336U;
    changed.session_config_crc32c = SafetySessionConfigCandidate_CalculateCrc(&changed);
    changed.session_config_crc32c_inverse = ~changed.session_config_crc32c;
    TEST_CHECK(!SafetySessionConfigCandidate_IsValidForIdentity(&changed, &fixture.timing_identity));
    changed = enabled;
    changed.schema_version = 5U;
    changed.struct_size = 340U;
    changed.session_config_crc32c = SafetySessionConfigCandidate_CalculateCrc(&changed);
    changed.session_config_crc32c_inverse = ~changed.session_config_crc32c;
    TEST_CHECK(!SafetySessionConfigCandidate_IsValidForIdentity(&changed, &fixture.timing_identity));
    return 0U;
}

/*
 * 函数用途：验证 AO 十三原字段完整冻结，含非零修正、阻尼和未消费业务值。
 * 调用场景：完整源迁移后的会话复制与源损坏回归。
 * 关键约束：冻结原值不授予 PROCESS 修正或阻尼策略；源变更先 SCFG 重封并重建测量。
 */
static uint32_t TestSafetySessionConfig_AoRawValues(void)
{
    TestSafetySessionConfigFixture fixture;
    SafetySessionConfigCandidate session;
    SafetyOutputConfigCandidate output;
    SafetyConfigSourceSnapshot damaged_source;
    SafetyAoConfigSourceValues frozen_ao;
    size_t byte_index;

    TEST_CHECK(TestSafetySessionConfig_MakeFixture(0U, 0x2468ACE0UL, &fixture));
    fixture.source.output.ao.work_mode = 2U;
    fixture.source.output.ao.current_mode = 1U;
    fixture.source.output.ao.current_correction_mA_x1000 = -137;
    fixture.source.output.ao.fixed_current_mA_x100 = 1234U;
    fixture.source.output.ao.range_0_01mm = -12345;
    fixture.source.output.ao.range_100_01mm = 180321;
    fixture.source.output.ao.damping_x10_s = 23U;
    fixture.source.output.ao.error_level = 9U;
    fixture.source.output.ao.simulation_current_mA_x100 = 1842U;
    SafetyTest_SealConfigSource(&fixture.source);
    TEST_CHECK(SafetyConfigSnapshot_Build(&fixture.source, &fixture.config) ==
        SAFETY_CONFIG_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyOutputConfigCandidate_Build(&fixture.source, &fixture.config,
        &output).code == SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK);
    TEST_CHECK(sizeof(output.ao) == 52U);
    TEST_CHECK(memcmp(&output.ao, &fixture.source.output.ao, sizeof(output.ao)) == 0);
    TEST_CHECK(SafetySessionConfigCandidate_Compose(&fixture.config, &fixture.generation,
        &fixture.timing_constraints, &fixture.timing_identity, &output, &session) ==
        SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_OK);
    frozen_ao = fixture.source.output.ao;
    TEST_CHECK(memcmp(&session.output_config.ao, &frozen_ao, sizeof(frozen_ao)) == 0);
    TEST_CHECK(SafetySessionConfigCandidate_IsValidForIdentity(&session, &fixture.timing_identity));

    /* 所有 65 项输出原值都在唯一 SCFG 封印中，单字节损坏不能生成新输出。 */
    TEST_CHECK(sizeof(fixture.source.output) == 260U);
    for (byte_index = 0U; byte_index < sizeof(fixture.source.output); ++byte_index) {
        unsigned char *bytes;

        damaged_source = fixture.source;
        bytes = (unsigned char *)&damaged_source.output;
        bytes[byte_index] ^= 1U;
        (void)memset(&output, 0xA5, sizeof(output));
        TEST_CHECK(SafetyOutputConfigCandidate_Build(&damaged_source, &fixture.config,
            &output).code == SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_SOURCE_INTEGRITY);
        TEST_CHECK(memcmp(&session.output_config.ao, &frozen_ao, sizeof(frozen_ao)) == 0);
        TEST_CHECK(SafetySessionConfigCandidate_IsValidForIdentity(&session, &fixture.timing_identity));
    }
    return 0U;
}

/*
 * 函数用途：依次执行全部安全会话配置候选用例。
 * 调用场景：独立主机可执行程序入口。
 * 关键约束：返回首个失败类别，不执行产品端口、注册表写入或硬件副作用。
 */
int main(void)
{
    uint32_t result;

    result = TestSafetySessionConfig_ValidCompose();
    if (result == 0U) {
        result = TestSafetySessionConfig_CrossConfigRejected();
    }
    if (result == 0U) {
        result = TestSafetySessionConfig_GenerationBinding();
    }
    if (result == 0U) {
        result = TestSafetySessionConfig_TimingIdentityMismatch();
    }
    if (result == 0U) {
        result = TestSafetySessionConfig_SourceCorruption();
    }
    if (result == 0U) {
        result = TestSafetySessionConfig_ContentCorruption();
    }
    if (result == 0U) {
        result = TestSafetySessionConfig_SealedProjectionMismatch();
    }
    if (result == 0U) {
        result = TestSafetySessionConfig_ConfigEpochPureValues();
    }
    if (result == 0U) {
        result = TestSafetySessionConfig_FailureAndOverlap();
    }
    if (result == 0U) {
        result = TestSafetySessionConfig_OutputBinding();
    }
    if (result == 0U) {
        result = TestSafetySessionConfig_OutputOverlap();
    }
    if (result == 0U) {
        result = TestSafetySessionConfig_OptionalAo();
    }
    if (result == 0U) {
        result = TestSafetySessionConfig_AoRawValues();
    }

    return (result == 0U) ? 0 : 1;
}
