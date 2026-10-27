/*
 * 测试职责：验证候选解析后时序的生产准入门禁、完整字段复制、内容封印和失败清零。
 * 执行边界：正向用本地合成合同验证纯内容；真实 DM4 注册表保持未准入且不得被覆盖。
 */
#include "safety_config_snapshot.h"
#include "safety_test_config_fixture.h"
#include "safety_config_source_integrity.h"
#include "safety_resolved_timing_internal.h"

#include "Profiles/sensor_safe_profile.h"
#include "Profiles/sensor_safe_profile_dm4.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

typedef struct {
    uint64_t prefix;
    SensorSafeProfileContract value;
} TestSafetyResolvedTimingShiftedContract;

typedef struct {
    uint64_t prefix;
    SafetyConfigSnapshot value;
} TestSafetyResolvedTimingShiftedConfig;

typedef struct {
    uint64_t prefix;
    SafetyResolvedTimingSnapshot value;
} TestSafetyResolvedTimingShiftedSnapshot;

typedef struct {
    uint32_t prefix[(sizeof(SensorSafeProfileContract) /
                     sizeof(uint32_t)) - 1UL];
    SafetyConfigSnapshot value;
} TestSafetyResolvedTimingTailConfigAfterContract;

typedef struct {
    uint64_t prefix[(sizeof(SafetyConfigSnapshot) /
                     sizeof(uint64_t))];
    SensorSafeProfileContract value;
} TestSafetyResolvedTimingTailContractAfterConfig;

typedef struct {
    uint32_t prefix[(sizeof(SensorSafeProfileContract) /
                     sizeof(uint32_t)) - 1UL];
    SafetyResolvedTimingSnapshot value;
} TestSafetyResolvedTimingTailSnapshotAfterContract;

typedef struct {
    uint64_t prefix[(sizeof(SafetyResolvedTimingSnapshot) /
                     sizeof(uint64_t)) - 1UL];
    SensorSafeProfileContract value;
} TestSafetyResolvedTimingTailContractAfterSnapshot;

typedef struct {
    uint32_t prefix[(sizeof(SafetyConfigSnapshot) /
                     sizeof(uint32_t)) - 1UL];
    SafetyResolvedTimingSnapshot value;
} TestSafetyResolvedTimingTailSnapshotAfterConfig;

typedef struct {
    uint32_t prefix[(sizeof(SafetyResolvedTimingSnapshot) /
                     sizeof(uint32_t)) - 1UL];
    SafetyConfigSnapshot value;
} TestSafetyResolvedTimingTailConfigAfterSnapshot;

/* host-only 重叠布局使用 union，形成 MISRA C:2012 Rule 19.2 偏离候选。 */
typedef union {
    SensorSafeProfileContract contract;
    SafetyConfigSnapshot config;
    SafetyResolvedTimingSnapshot snapshot;
    TestSafetyResolvedTimingShiftedContract shifted_contract;
    TestSafetyResolvedTimingShiftedConfig shifted_config;
    TestSafetyResolvedTimingShiftedSnapshot shifted_snapshot;
    TestSafetyResolvedTimingTailConfigAfterContract
        tail_config_after_contract;
    TestSafetyResolvedTimingTailContractAfterConfig
        tail_contract_after_config;
    TestSafetyResolvedTimingTailSnapshotAfterContract
        tail_snapshot_after_contract;
    TestSafetyResolvedTimingTailContractAfterSnapshot
        tail_contract_after_snapshot;
    TestSafetyResolvedTimingTailSnapshotAfterConfig tail_snapshot_after_config;
    TestSafetyResolvedTimingTailConfigAfterSnapshot tail_config_after_snapshot;
} TestSafetyResolvedTimingOverlapArena;

typedef struct {
    TestSafetyResolvedTimingOverlapArena arena;
    SensorSafeProfileContract contract;
    SafetyConfigSnapshot config;
    SafetyResolvedTimingSnapshot snapshot;
} TestSafetyResolvedTimingOverlapCase;

typedef struct {
    SensorSafeProfileContract contract;
    SafetyConfigSnapshot config;
} TestSafetyResolvedTimingContractConfigAdjacent;

typedef struct {
    uint32_t prefix;
    SafetyConfigSnapshot config;
    SensorSafeProfileContract contract;
} TestSafetyResolvedTimingConfigContractAdjacent;

typedef struct {
    SensorSafeProfileContract contract;
    SafetyResolvedTimingSnapshot snapshot;
} TestSafetyResolvedTimingContractSnapshotAdjacent;

typedef struct {
    SafetyResolvedTimingSnapshot snapshot;
    SensorSafeProfileContract contract;
} TestSafetyResolvedTimingSnapshotContractAdjacent;

typedef struct {
    SafetyConfigSnapshot config;
    SafetyResolvedTimingSnapshot snapshot;
} TestSafetyResolvedTimingConfigSnapshotAdjacent;

typedef struct {
    SafetyResolvedTimingSnapshot snapshot;
    SafetyConfigSnapshot config;
} TestSafetyResolvedTimingSnapshotConfigAdjacent;

_Static_assert(offsetof(TestSafetyResolvedTimingShiftedContract, value) == 8UL,
               "resolved timing shifted contract offset changed");
_Static_assert(offsetof(TestSafetyResolvedTimingShiftedConfig, value) == 8UL,
               "resolved timing shifted config offset changed");
_Static_assert(offsetof(TestSafetyResolvedTimingShiftedSnapshot, value) == 8UL,
               "resolved timing shifted snapshot offset changed");
_Static_assert((sizeof(SensorSafeProfileContract) % sizeof(uint64_t)) == 0UL,
               "resolved timing contract size must preserve tail overlap");
_Static_assert((sizeof(SafetyConfigSnapshot) % sizeof(uint32_t)) == 0UL,
               "resolved timing config size must preserve tail overlap");
_Static_assert((sizeof(SafetyResolvedTimingSnapshot) % sizeof(uint64_t)) == 0UL,
               "resolved timing snapshot size must preserve tail overlap");
_Static_assert(offsetof(
                   TestSafetyResolvedTimingTailConfigAfterContract,
                   value) ==
                   (sizeof(SensorSafeProfileContract) - sizeof(uint32_t)),
               "resolved timing tail config offset changed");
_Static_assert(offsetof(
                   TestSafetyResolvedTimingTailContractAfterConfig,
                   value) ==
                   (sizeof(SafetyConfigSnapshot) - sizeof(uint32_t)),
               "resolved timing tail contract after config offset changed");
_Static_assert(offsetof(
                   TestSafetyResolvedTimingTailSnapshotAfterContract,
                   value) ==
                   (sizeof(SensorSafeProfileContract) - sizeof(uint32_t)),
               "resolved timing tail snapshot offset changed");
_Static_assert(offsetof(
                   TestSafetyResolvedTimingTailContractAfterSnapshot,
                   value) ==
                   (sizeof(SafetyResolvedTimingSnapshot) - sizeof(uint64_t)),
               "resolved timing tail contract after snapshot offset changed");
_Static_assert(offsetof(
                   TestSafetyResolvedTimingTailSnapshotAfterConfig,
                   value) ==
                   (sizeof(SafetyConfigSnapshot) - sizeof(uint32_t)),
               "resolved timing tail snapshot after config offset changed");
_Static_assert(offsetof(
                   TestSafetyResolvedTimingTailConfigAfterSnapshot,
                   value) ==
                   (sizeof(SafetyResolvedTimingSnapshot) - sizeof(uint32_t)),
               "resolved timing tail config after snapshot offset changed");
_Static_assert(offsetof(TestSafetyResolvedTimingContractConfigAdjacent, config) ==
                   sizeof(SensorSafeProfileContract),
               "resolved timing contract/config adjacency changed");
_Static_assert(offsetof(TestSafetyResolvedTimingConfigContractAdjacent, contract) ==
                   (offsetof(TestSafetyResolvedTimingConfigContractAdjacent,
                             config) + sizeof(SafetyConfigSnapshot)),
               "resolved timing config/contract adjacency changed");
_Static_assert(offsetof(
                   TestSafetyResolvedTimingContractSnapshotAdjacent,
                   snapshot) == sizeof(SensorSafeProfileContract),
               "resolved timing contract/snapshot adjacency changed");
_Static_assert(offsetof(
                   TestSafetyResolvedTimingSnapshotContractAdjacent,
                   contract) == sizeof(SafetyResolvedTimingSnapshot),
               "resolved timing snapshot/contract adjacency changed");
_Static_assert(offsetof(
                   TestSafetyResolvedTimingConfigSnapshotAdjacent,
                   snapshot) == sizeof(SafetyConfigSnapshot),
               "resolved timing config/snapshot adjacency changed");
_Static_assert(offsetof(
                   TestSafetyResolvedTimingSnapshotConfigAdjacent,
                   config) == sizeof(SafetyResolvedTimingSnapshot),
               "resolved timing snapshot/config adjacency changed");

/* 返回失败源码行，便于无测试框架环境定位。 */
#define TEST_CHECK(condition_)             \
    do {                                   \
        if (!(condition_)) {               \
            return (uint32_t)__LINE__;     \
        }                                  \
    } while (0)

/* 生成已通过现有配置快照门禁的测试对象。 */
static bool TestSafetyResolvedTiming_MakeValidConfig(
    SafetyConfigSnapshot *config)
{
    SafetyConfigSourceSnapshot source = {0};

    source.oil_level_frequency_hz = 5200U;
    source.oil_level_hysteresis_threshold_hz_x10 = 151U;
    source.max_motor_speed_m_min_x100 = 200U;
    source.tank_height_01mm = 200000U;
    source.blind_zone_01mm = 3000U;
    source.commit.requested_generation = 11U;
    source.commit.completed_generation = 11U;
    source.commit.persisted_crc = 0x32547698UL;
    source.commit.save_pending = 0U;
    source.commit.last_save_ok = 1U;
    source.commit.redundancy_ok = 1U;
    source.commit.generation_exhausted = 0U;
    SafetyTest_SealConfigSource(&source);
    return SafetyConfigSnapshot_Build(&source, config) ==
           SAFETY_CONFIG_SNAPSHOT_RESULT_OK;
}

/* 生成只用于主机纯内容正向验证的本地合成已准入合同。 */
static bool TestSafetyResolvedTiming_MakeAdmittedContract(
    SensorSafeProfileContract *contract)
{
    uint32_t profile_config_crc32 = 0U;

    (void)memset(contract, 0, sizeof(*contract));
    contract->key.sensor_type = SENSOR_SAFE_DM4_SENSOR_TYPE;
    contract->key.profile_id = SENSOR_SAFE_DM4_PROFILE_ID;
    contract->key.profile_version = SENSOR_SAFE_DM4_PROFILE_VERSION;
    contract->key.safety_function_id =
        SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER;
    contract->payload_len = SENSOR_SAFE_DM4_PAYLOAD_LEN;
    contract->required_field_mask = SENSOR_SAFE_DM4_LEVEL_REQUIRED_MASK;
    contract->timing.report_period_ms = 500U;
    contract->timing.min_inter_report_ms = 451U;
    contract->timing.max_inter_report_ms = 557U;
    contract->timing.first_report_timeout_ms = 163U;
    contract->timing.stop_window_ms = 173U;
    contract->timing.bus_idle_guard_ms = 7U;
    contract->timing.silence_confirm_ms = 709U;
    contract->timing.max_data_age_ms = 761U;
    contract->max_sample_counter_delta = 3U;
    contract->profile_contract_crc32 = 0x6B4192D5UL;
    contract->whole_frame_reject_diag_mask = 0U;
    contract->safety_param_manifest_version = 1U;
    contract->admission_evidence = SENSOR_SAFE_ADMISSION_REQUIRED_MASK;
    contract->production_admitted = 1U;
    contract->name = "HOST_SYNTHETIC_LEVEL_WATER";
    if (SensorSafeProfile_CalculateConfigCrc(
            contract,
            &profile_config_crc32) != SENSOR_SAFE_OK) {
        return false;
    }
    contract->profile_config_crc32 = profile_config_crc32;
    return SensorSafeProfile_ValidateContract(contract, 1U) ==
           SENSOR_SAFE_OK;
}

/* 检查失败输出是否已完整清零。 */
static bool TestSafetyResolvedTiming_IsZero(
    const SafetyResolvedTimingSnapshot *snapshot)
{
    const uint8_t *bytes = (const uint8_t *)snapshot;
    size_t index;

    for (index = 0U; index < sizeof(*snapshot); index++) {
        if (bytes[index] != 0U) {
            return false;
        }
    }
    return true;
}

/* 初始化一个完整测试容器，确保所有填充字节也可参与保持性比较。 */
static void TestSafetyResolvedTiming_PrepareOverlapCase(
    TestSafetyResolvedTimingOverlapCase *overlap_case,
    uint8_t fill,
    const SensorSafeProfileContract *contract,
    const SafetyConfigSnapshot *config)
{
    (void)memset(overlap_case, (int)fill, sizeof(*overlap_case));
    overlap_case->contract = *contract;
    overlap_case->config = *config;
}

/* 验证别名拒绝不会改写重叠区或任一独立对象。 */
static bool TestSafetyResolvedTiming_RejectsOverlapAndPreserves(
    const SensorSafeProfileContract *contract,
    const SafetyConfigSnapshot *config,
    SafetyResolvedTimingSnapshot *out_snapshot,
    const TestSafetyResolvedTimingOverlapCase *overlap_case,
    const TestSafetyResolvedTimingOverlapCase *before)
{
    SafetyResolvedTimingSnapshotResult result;

    result = SafetyResolvedTimingSnapshot_Build(
        contract, config, out_snapshot);
    return (result ==
            SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_INVALID_ARGUMENT) &&
           (memcmp(overlap_case, before, sizeof(*overlap_case)) == 0);
}

/*
 * 验证三个对象的全部对象对在首次内容访问前拒绝精确、双向和近尾重叠。
 */
static uint32_t TestSafetyResolvedTiming_BuildOverlapGate(void)
{
    SafetyConfigSnapshot config;
    SensorSafeProfileContract contract;
    SafetyResolvedTimingSnapshot snapshot;
    TestSafetyResolvedTimingOverlapCase overlap_case;
    TestSafetyResolvedTimingOverlapCase before;
    TestSafetyResolvedTimingContractConfigAdjacent contract_config;
    TestSafetyResolvedTimingConfigContractAdjacent config_contract;
    TestSafetyResolvedTimingContractSnapshotAdjacent contract_snapshot;
    TestSafetyResolvedTimingSnapshotContractAdjacent snapshot_contract;
    TestSafetyResolvedTimingConfigSnapshotAdjacent config_snapshot;
    TestSafetyResolvedTimingSnapshotConfigAdjacent snapshot_config;

    TEST_CHECK(TestSafetyResolvedTiming_MakeValidConfig(&config));
    TEST_CHECK(TestSafetyResolvedTiming_MakeAdmittedContract(&contract));

    TestSafetyResolvedTiming_PrepareOverlapCase(
        &overlap_case, 0xA5U, &contract, &config);
    (void)memcpy(
        &overlap_case.arena.contract, &contract, sizeof(contract));
    before = overlap_case;
    TEST_CHECK(TestSafetyResolvedTiming_RejectsOverlapAndPreserves(
        &overlap_case.arena.contract,
        &overlap_case.arena.config,
        &overlap_case.snapshot,
        &overlap_case,
        &before));

    TestSafetyResolvedTiming_PrepareOverlapCase(
        &overlap_case, 0x5AU, &contract, &config);
    (void)memcpy(
        &overlap_case.arena.contract, &contract, sizeof(contract));
    before = overlap_case;
    TEST_CHECK(TestSafetyResolvedTiming_RejectsOverlapAndPreserves(
        &overlap_case.arena.contract,
        &overlap_case.config,
        &overlap_case.arena.snapshot,
        &overlap_case,
        &before));

    TestSafetyResolvedTiming_PrepareOverlapCase(
        &overlap_case, 0x3CU, &contract, &config);
    (void)memcpy(&overlap_case.arena.config, &config, sizeof(config));
    before = overlap_case;
    TEST_CHECK(TestSafetyResolvedTiming_RejectsOverlapAndPreserves(
        &overlap_case.contract,
        &overlap_case.arena.config,
        &overlap_case.arena.snapshot,
        &overlap_case,
        &before));

    TestSafetyResolvedTiming_PrepareOverlapCase(
        &overlap_case, 0xC3U, &contract, &config);
    (void)memcpy(
        &overlap_case.arena.contract, &contract, sizeof(contract));
    before = overlap_case;
    TEST_CHECK(TestSafetyResolvedTiming_RejectsOverlapAndPreserves(
        &overlap_case.arena.contract,
        &overlap_case.arena.shifted_config.value,
        &overlap_case.snapshot,
        &overlap_case,
        &before));

    TestSafetyResolvedTiming_PrepareOverlapCase(
        &overlap_case, 0x96U, &contract, &config);
    (void)memcpy(
        &overlap_case.arena.shifted_contract.value,
        &contract,
        sizeof(contract));
    before = overlap_case;
    TEST_CHECK(TestSafetyResolvedTiming_RejectsOverlapAndPreserves(
        &overlap_case.arena.shifted_contract.value,
        &overlap_case.arena.config,
        &overlap_case.snapshot,
        &overlap_case,
        &before));

    TestSafetyResolvedTiming_PrepareOverlapCase(
        &overlap_case, 0x69U, &contract, &config);
    (void)memcpy(
        &overlap_case.arena.contract, &contract, sizeof(contract));
    before = overlap_case;
    TEST_CHECK(TestSafetyResolvedTiming_RejectsOverlapAndPreserves(
        &overlap_case.arena.contract,
        &overlap_case.config,
        &overlap_case.arena.shifted_snapshot.value,
        &overlap_case,
        &before));

    TestSafetyResolvedTiming_PrepareOverlapCase(
        &overlap_case, 0xAAU, &contract, &config);
    (void)memcpy(
        &overlap_case.arena.shifted_contract.value,
        &contract,
        sizeof(contract));
    before = overlap_case;
    TEST_CHECK(TestSafetyResolvedTiming_RejectsOverlapAndPreserves(
        &overlap_case.arena.shifted_contract.value,
        &overlap_case.config,
        &overlap_case.arena.snapshot,
        &overlap_case,
        &before));

    TestSafetyResolvedTiming_PrepareOverlapCase(
        &overlap_case, 0x55U, &contract, &config);
    (void)memcpy(&overlap_case.arena.config, &config, sizeof(config));
    before = overlap_case;
    TEST_CHECK(TestSafetyResolvedTiming_RejectsOverlapAndPreserves(
        &overlap_case.contract,
        &overlap_case.arena.config,
        &overlap_case.arena.shifted_snapshot.value,
        &overlap_case,
        &before));

    TestSafetyResolvedTiming_PrepareOverlapCase(
        &overlap_case, 0x0FU, &contract, &config);
    (void)memcpy(
        &overlap_case.arena.shifted_config.value,
        &config,
        sizeof(config));
    before = overlap_case;
    TEST_CHECK(TestSafetyResolvedTiming_RejectsOverlapAndPreserves(
        &overlap_case.contract,
        &overlap_case.arena.shifted_config.value,
        &overlap_case.arena.snapshot,
        &overlap_case,
        &before));

    TestSafetyResolvedTiming_PrepareOverlapCase(
        &overlap_case, 0xF0U, &contract, &config);
    (void)memcpy(
        &overlap_case.arena.contract, &contract, sizeof(contract));
    before = overlap_case;
    TEST_CHECK(TestSafetyResolvedTiming_RejectsOverlapAndPreserves(
        &overlap_case.arena.contract,
        &overlap_case.arena.tail_config_after_contract.value,
        &overlap_case.snapshot,
        &overlap_case,
        &before));

    TestSafetyResolvedTiming_PrepareOverlapCase(
        &overlap_case, 0x87U, &contract, &config);
    (void)memcpy(
        &overlap_case.arena.tail_contract_after_config.value,
        &contract,
        sizeof(contract));
    before = overlap_case;
    TEST_CHECK(TestSafetyResolvedTiming_RejectsOverlapAndPreserves(
        &overlap_case.arena.tail_contract_after_config.value,
        &overlap_case.arena.config,
        &overlap_case.snapshot,
        &overlap_case,
        &before));

    TestSafetyResolvedTiming_PrepareOverlapCase(
        &overlap_case, 0x78U, &contract, &config);
    (void)memcpy(
        &overlap_case.arena.contract, &contract, sizeof(contract));
    before = overlap_case;
    TEST_CHECK(TestSafetyResolvedTiming_RejectsOverlapAndPreserves(
        &overlap_case.arena.contract,
        &overlap_case.config,
        &overlap_case.arena.tail_snapshot_after_contract.value,
        &overlap_case,
        &before));

    TestSafetyResolvedTiming_PrepareOverlapCase(
        &overlap_case, 0x1EU, &contract, &config);
    (void)memcpy(
        &overlap_case.arena.tail_contract_after_snapshot.value,
        &contract,
        sizeof(contract));
    before = overlap_case;
    TEST_CHECK(TestSafetyResolvedTiming_RejectsOverlapAndPreserves(
        &overlap_case.arena.tail_contract_after_snapshot.value,
        &overlap_case.config,
        &overlap_case.arena.snapshot,
        &overlap_case,
        &before));

    TestSafetyResolvedTiming_PrepareOverlapCase(
        &overlap_case, 0xE1U, &contract, &config);
    (void)memcpy(&overlap_case.arena.config, &config, sizeof(config));
    before = overlap_case;
    TEST_CHECK(TestSafetyResolvedTiming_RejectsOverlapAndPreserves(
        &overlap_case.contract,
        &overlap_case.arena.config,
        &overlap_case.arena.tail_snapshot_after_config.value,
        &overlap_case,
        &before));

    TestSafetyResolvedTiming_PrepareOverlapCase(
        &overlap_case, 0xB4U, &contract, &config);
    (void)memcpy(
        &overlap_case.arena.tail_config_after_snapshot.value,
        &config,
        sizeof(config));
    before = overlap_case;
    TEST_CHECK(TestSafetyResolvedTiming_RejectsOverlapAndPreserves(
        &overlap_case.contract,
        &overlap_case.arena.tail_config_after_snapshot.value,
        &overlap_case.arena.snapshot,
        &overlap_case,
        &before));

    TestSafetyResolvedTiming_PrepareOverlapCase(
        &overlap_case, 0x4BU, &contract, &config);
    (void)memcpy(&overlap_case.arena.config, &config, sizeof(config));
    before = overlap_case;
    TEST_CHECK(TestSafetyResolvedTiming_RejectsOverlapAndPreserves(
        NULL,
        &overlap_case.arena.config,
        &overlap_case.arena.snapshot,
        &overlap_case,
        &before));

    TestSafetyResolvedTiming_PrepareOverlapCase(
        &overlap_case, 0xD2U, &contract, &config);
    (void)memcpy(
        &overlap_case.arena.contract, &contract, sizeof(contract));
    before = overlap_case;
    TEST_CHECK(TestSafetyResolvedTiming_RejectsOverlapAndPreserves(
        &overlap_case.arena.contract,
        NULL,
        &overlap_case.arena.snapshot,
        &overlap_case,
        &before));

    TestSafetyResolvedTiming_PrepareOverlapCase(
        &overlap_case, 0x2DU, &contract, &config);
    before = overlap_case;
    TEST_CHECK(SafetyResolvedTimingSnapshot_Build(
                   &overlap_case.contract,
                   &overlap_case.config,
                   NULL) ==
               SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&overlap_case, &before, sizeof(overlap_case)) == 0);

    contract_config.contract = contract;
    contract_config.config = config;
    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    TEST_CHECK(SafetyResolvedTimingSnapshot_Build(
                   &contract_config.contract,
                   &contract_config.config,
                   &snapshot) ==
               SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyResolvedTimingSnapshot_IsValid(&snapshot));

    config_contract.config = config;
    config_contract.contract = contract;
    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    TEST_CHECK(SafetyResolvedTimingSnapshot_Build(
                   &config_contract.contract,
                   &config_contract.config,
                   &snapshot) ==
               SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyResolvedTimingSnapshot_IsValid(&snapshot));

    contract_snapshot.contract = contract;
    (void)memset(
        &contract_snapshot.snapshot, 0xA5, sizeof(contract_snapshot.snapshot));
    TEST_CHECK(SafetyResolvedTimingSnapshot_Build(
                   &contract_snapshot.contract,
                   &config,
                   &contract_snapshot.snapshot) ==
               SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyResolvedTimingSnapshot_IsValid(
        &contract_snapshot.snapshot));

    (void)memset(
        &snapshot_contract.snapshot, 0xA5, sizeof(snapshot_contract.snapshot));
    snapshot_contract.contract = contract;
    TEST_CHECK(SafetyResolvedTimingSnapshot_Build(
                   &snapshot_contract.contract,
                   &config,
                   &snapshot_contract.snapshot) ==
               SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyResolvedTimingSnapshot_IsValid(
        &snapshot_contract.snapshot));

    config_snapshot.config = config;
    (void)memset(
        &config_snapshot.snapshot, 0xA5, sizeof(config_snapshot.snapshot));
    TEST_CHECK(SafetyResolvedTimingSnapshot_Build(
                   &contract,
                   &config_snapshot.config,
                   &config_snapshot.snapshot) ==
               SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyResolvedTimingSnapshot_IsValid(
        &config_snapshot.snapshot));

    (void)memset(
        &snapshot_config.snapshot, 0xA5, sizeof(snapshot_config.snapshot));
    snapshot_config.config = config;
    TEST_CHECK(SafetyResolvedTimingSnapshot_Build(
                   &contract,
                   &snapshot_config.config,
                   &snapshot_config.snapshot) ==
               SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyResolvedTimingSnapshot_IsValid(
        &snapshot_config.snapshot));
    return 0U;
}

/* 验证有效合成合同完整复制八个时序字段并生成确定内容封印。 */
static uint32_t TestSafetyResolvedTiming_ValidBuild(void)
{
    SafetyConfigSnapshot config;
    SensorSafeProfileContract contract;
    SafetyResolvedTimingSnapshot snapshot;

    TEST_CHECK(TestSafetyResolvedTiming_MakeValidConfig(&config));
    TEST_CHECK(TestSafetyResolvedTiming_MakeAdmittedContract(&contract));
    TEST_CHECK(SafetyResolvedTimingSnapshot_Build(
                   &contract,
                   &config,
                   &snapshot) ==
               SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_OK);
    TEST_CHECK(snapshot.schema_version == 1U);
    TEST_CHECK(snapshot.struct_size ==
               SAFETY_RESOLVED_TIMING_SNAPSHOT_STRUCT_SIZE);
    TEST_CHECK(snapshot.config_crc32c == config.config_crc32c);
    TEST_CHECK(snapshot.profile_key.sensor_type ==
               SENSOR_SAFE_DM4_SENSOR_TYPE);
    TEST_CHECK(snapshot.profile_key.profile_id ==
               SENSOR_SAFE_DM4_PROFILE_ID);
    TEST_CHECK(snapshot.profile_key.profile_version ==
               SENSOR_SAFE_DM4_PROFILE_VERSION);
    TEST_CHECK(snapshot.profile_key.safety_function_id ==
               SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER);
    TEST_CHECK(snapshot.profile_contract_crc32 ==
               contract.profile_contract_crc32);
    TEST_CHECK(snapshot.profile_config_crc32 ==
               contract.profile_config_crc32);
    TEST_CHECK(snapshot.timing.report_period_ms == 500U);
    TEST_CHECK(snapshot.timing.min_inter_report_ms == 451U);
    TEST_CHECK(snapshot.timing.max_inter_report_ms == 557U);
    TEST_CHECK(snapshot.timing.first_report_timeout_ms == 163U);
    TEST_CHECK(snapshot.timing.stop_window_ms == 173U);
    TEST_CHECK(snapshot.timing.bus_idle_guard_ms == 7U);
    TEST_CHECK(snapshot.timing.silence_confirm_ms == 709U);
    TEST_CHECK(snapshot.timing.max_data_age_ms == 761U);
    TEST_CHECK(snapshot.content_crc32c == 0xA4B2C20AUL);
    TEST_CHECK(snapshot.content_crc32c_inverse ==
               (~snapshot.content_crc32c));
    TEST_CHECK(SafetyResolvedTimingSnapshot_IsValid(&snapshot));
    return 0U;
}

/* 验证真实产品注册表仍保持 Level/Water 生产准入关闭。 */
static uint32_t TestSafetyResolvedTiming_RealRegistryRemainsClosed(void)
{
    const SensorSafeProfileKey key = {
        SENSOR_SAFE_DM4_SENSOR_TYPE,
        SENSOR_SAFE_DM4_PROFILE_ID,
        SENSOR_SAFE_DM4_PROFILE_VERSION,
        SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER
    };
    const SensorSafeProfileContract *contract = NULL;
    SafetyConfigSnapshot config;
    SafetyResolvedTimingSnapshot snapshot;

    TEST_CHECK(TestSafetyResolvedTiming_MakeValidConfig(&config));
    TEST_CHECK(SensorSafeProfile_Lookup(&key, 0U, &contract) ==
               SENSOR_SAFE_OK);
    TEST_CHECK(contract != NULL);
    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    TEST_CHECK(SafetyResolvedTimingSnapshot_Build(
                   contract,
                   &config,
                   &snapshot) ==
               SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_PROFILE_NOT_ADMITTED);
    TEST_CHECK(TestSafetyResolvedTiming_IsZero(&snapshot));
    contract = NULL;
    TEST_CHECK(SensorSafeProfile_Lookup(&key, 1U, &contract) ==
               SENSOR_SAFE_PROFILE_NOT_ADMITTED);
    TEST_CHECK(contract == NULL);
    return 0U;
}

/* 验证空指针、损坏配置和错误功能键均失败并清零输出。 */
static uint32_t TestSafetyResolvedTiming_ArgumentsAndConfig(void)
{
    SafetyConfigSnapshot config;
    SensorSafeProfileContract contract;
    SafetyResolvedTimingSnapshot snapshot;

    TEST_CHECK(TestSafetyResolvedTiming_MakeValidConfig(&config));
    TEST_CHECK(TestSafetyResolvedTiming_MakeAdmittedContract(&contract));
    TEST_CHECK(SafetyResolvedTimingSnapshot_Build(
                   &contract,
                   &config,
                   NULL) ==
               SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_INVALID_ARGUMENT);
    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    TEST_CHECK(SafetyResolvedTimingSnapshot_Build(
                   NULL,
                   &config,
                   &snapshot) ==
               SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyResolvedTiming_IsZero(&snapshot));
    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    TEST_CHECK(SafetyResolvedTimingSnapshot_Build(
                   &contract,
                   NULL,
                   &snapshot) ==
               SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyResolvedTiming_IsZero(&snapshot));

    config.config_crc32c ^= 1UL;
    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    TEST_CHECK(SafetyResolvedTimingSnapshot_Build(
                   &contract,
                   &config,
                   &snapshot) ==
               SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_CONFIG_INVALID);
    TEST_CHECK(TestSafetyResolvedTiming_IsZero(&snapshot));

    TEST_CHECK(TestSafetyResolvedTiming_MakeValidConfig(&config));
    contract.key.safety_function_id =
        SENSOR_SAFE_DM4_FUNCTION_DENSITY_VISCOSITY;
    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    TEST_CHECK(SafetyResolvedTimingSnapshot_Build(
                   &contract,
                   &config,
                   &snapshot) ==
               SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_PROFILE_KEY_MISMATCH);
    TEST_CHECK(TestSafetyResolvedTiming_IsZero(&snapshot));
    return 0U;
}

/* 验证 Profile 结构或摘要损坏不会生成部分内容。 */
static uint32_t TestSafetyResolvedTiming_ProfileFailures(void)
{
    SafetyConfigSnapshot config;
    SensorSafeProfileContract contract;
    SafetyResolvedTimingSnapshot snapshot;

    TEST_CHECK(TestSafetyResolvedTiming_MakeValidConfig(&config));
    TEST_CHECK(TestSafetyResolvedTiming_MakeAdmittedContract(&contract));
    contract.profile_config_crc32 ^= 1UL;
    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    TEST_CHECK(SafetyResolvedTimingSnapshot_Build(
                   &contract,
                   &config,
                   &snapshot) ==
               SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_PROFILE_CONFIG_MISMATCH);
    TEST_CHECK(TestSafetyResolvedTiming_IsZero(&snapshot));

    TEST_CHECK(TestSafetyResolvedTiming_MakeAdmittedContract(&contract));
    contract.timing.stop_window_ms = 0U;
    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    TEST_CHECK(SafetyResolvedTimingSnapshot_Build(
                   &contract,
                   &config,
                   &snapshot) ==
               SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_PROFILE_INVALID);
    TEST_CHECK(TestSafetyResolvedTiming_IsZero(&snapshot));
    return 0U;
}

/* 验证 schema、内容 CRC、全部身份和每个时序字段的破坏均被拒绝。 */
static uint32_t TestSafetyResolvedTiming_ContentCorruption(void)
{
    SafetyConfigSnapshot config;
    SensorSafeProfileContract contract;
    SafetyResolvedTimingSnapshot baseline;
    SafetyResolvedTimingSnapshot damaged;
    uint32_t index;

    TEST_CHECK(TestSafetyResolvedTiming_MakeValidConfig(&config));
    TEST_CHECK(TestSafetyResolvedTiming_MakeAdmittedContract(&contract));
    TEST_CHECK(SafetyResolvedTimingSnapshot_Build(
                   &contract,
                   &config,
                   &baseline) ==
               SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_OK);

    damaged = baseline;
    damaged.schema_version++;
    TEST_CHECK(!SafetyResolvedTimingSnapshot_IsValid(&damaged));
    damaged = baseline;
    damaged.struct_size++;
    TEST_CHECK(!SafetyResolvedTimingSnapshot_IsValid(&damaged));
    damaged = baseline;
    damaged.content_crc32c ^= 1UL;
    TEST_CHECK(!SafetyResolvedTimingSnapshot_IsValid(&damaged));
    damaged = baseline;
    damaged.content_crc32c_inverse ^= 1UL;
    TEST_CHECK(!SafetyResolvedTimingSnapshot_IsValid(&damaged));
    damaged = baseline;
    damaged.config_crc32c ^= 1UL;
    TEST_CHECK(!SafetyResolvedTimingSnapshot_IsValid(&damaged));
    damaged = baseline;
    damaged.profile_key.sensor_type ^= 1U;
    TEST_CHECK(!SafetyResolvedTimingSnapshot_IsValid(&damaged));
    damaged = baseline;
    damaged.profile_key.profile_id ^= 1U;
    TEST_CHECK(!SafetyResolvedTimingSnapshot_IsValid(&damaged));
    damaged = baseline;
    damaged.profile_key.profile_version ^= 1U;
    TEST_CHECK(!SafetyResolvedTimingSnapshot_IsValid(&damaged));
    damaged = baseline;
    damaged.profile_key.safety_function_id ^= 1U;
    TEST_CHECK(!SafetyResolvedTimingSnapshot_IsValid(&damaged));
    damaged = baseline;
    damaged.profile_contract_crc32 ^= 1UL;
    TEST_CHECK(!SafetyResolvedTimingSnapshot_IsValid(&damaged));
    damaged = baseline;
    damaged.profile_config_crc32 ^= 1UL;
    TEST_CHECK(!SafetyResolvedTimingSnapshot_IsValid(&damaged));

    for (index = 0U; index < 8U; index++) {
        damaged = baseline;
        switch (index) {
        case 0U:
            damaged.timing.report_period_ms++;
            break;
        case 1U:
            damaged.timing.min_inter_report_ms++;
            break;
        case 2U:
            damaged.timing.max_inter_report_ms++;
            break;
        case 3U:
            damaged.timing.first_report_timeout_ms++;
            break;
        case 4U:
            damaged.timing.stop_window_ms++;
            break;
        case 5U:
            damaged.timing.bus_idle_guard_ms++;
            break;
        case 6U:
            damaged.timing.silence_confirm_ms++;
            break;
        default:
            damaged.timing.max_data_age_ms++;
            break;
        }
        TEST_CHECK(!SafetyResolvedTimingSnapshot_IsValid(&damaged));
    }
    TEST_CHECK(!SafetyResolvedTimingSnapshot_IsValid(NULL));
    return 0U;
}

int main(void)
{
    uint32_t failure_line;

    failure_line = TestSafetyResolvedTiming_ValidBuild();
    if (failure_line == 0U) {
        failure_line = TestSafetyResolvedTiming_BuildOverlapGate();
    }
    if (failure_line == 0U) {
        failure_line =
            TestSafetyResolvedTiming_RealRegistryRemainsClosed();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetyResolvedTiming_ArgumentsAndConfig();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetyResolvedTiming_ProfileFailures();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetyResolvedTiming_ContentCorruption();
    }
    if (failure_line != 0U) {
        return 1;
    }
    return 0;
}
