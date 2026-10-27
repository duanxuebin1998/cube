/*
 * 测试职责：验证安全配置快照的持久化健康门禁、精确单位换算、范围和防撕裂复核。
 * 执行边界：本文件直接验证 Safety 自有镜像事务，不访问普通参数、FRAM 或 MCU 外设。
 */
#include "safety_config_snapshot.h"
#include "safety_config_source_integrity.h"
#include "safety_config_generation_candidate.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

typedef struct {
    uint64_t prefix;
    SafetyConfigSourceSnapshot value;
} TestSafetyConfigShiftedSource;

typedef struct {
    uint64_t prefix;
    SafetyConfigSnapshot value;
} TestSafetyConfigShiftedSnapshot;

typedef struct {
    SafetyConfigSourceSnapshot source;
    SafetyConfigSnapshot snapshot;
} TestSafetyConfigAdjacentArena;

typedef struct {
    SafetyConfigSnapshot snapshot;
    SafetyConfigSourceSnapshot source;
} TestSafetyConfigReverseAdjacentArena;

/* host-only 重叠布局使用 union，形成 MISRA C:2012 Rule 19.2 偏离候选。 */
typedef union {
    SafetyConfigSourceSnapshot source;
    SafetyConfigSnapshot snapshot;
    TestSafetyConfigShiftedSource shifted_source;
    TestSafetyConfigShiftedSnapshot shifted_snapshot;
} TestSafetyConfigOverlapArena;

_Static_assert(offsetof(TestSafetyConfigShiftedSource, value) == 8UL,
               "config overlap shifted source offset changed");
_Static_assert(offsetof(TestSafetyConfigShiftedSnapshot, value) == 8UL,
               "config overlap shifted snapshot offset changed");
_Static_assert(offsetof(TestSafetyConfigShiftedSource, value) <
                   sizeof(SafetyConfigSnapshot),
               "config shifted source must partially overlap snapshot");
_Static_assert(offsetof(TestSafetyConfigShiftedSnapshot, value) <
                   sizeof(SafetyConfigSourceSnapshot),
               "config shifted snapshot must partially overlap source");
_Static_assert(offsetof(TestSafetyConfigAdjacentArena, snapshot) ==
                   sizeof(SafetyConfigSourceSnapshot),
               "config adjacent objects must not overlap");
_Static_assert(offsetof(TestSafetyConfigReverseAdjacentArena, source) ==
                   sizeof(SafetyConfigSnapshot),
               "config reverse adjacent objects must not overlap");

static const SafetyConfigSnapshot g_test_zero_snapshot = {0};
static const SafetyConfigSourceSnapshot g_test_zero_source = {0};
static const SafetyConfigGenerationCandidateState
    g_test_zero_generation_state = {0};

/* 按产品代码相同的规范化字段顺序封印一份参数源测试向量。 */
static void TestSafetyConfig_SealSource(SafetyConfigSourceSnapshot *source)
{
    SafetyConfigSourceIntegrityPayload payload;

    payload.oil_level_frequency_hz = source->oil_level_frequency_hz;
    payload.oil_level_hysteresis_threshold_hz_x10 =
        source->oil_level_hysteresis_threshold_hz_x10;
    payload.max_motor_speed_m_min_x100 =
        source->max_motor_speed_m_min_x100;
    payload.tank_height_01mm = source->tank_height_01mm;
    payload.blind_zone_01mm = source->blind_zone_01mm;
    payload.requested_generation = source->commit.requested_generation;
    payload.completed_generation = source->commit.completed_generation;
    payload.persisted_crc = source->commit.persisted_crc;
    payload.redundancy_ok = (uint32_t)source->commit.redundancy_ok;
    payload.generation_exhausted =
        (uint32_t)source->commit.generation_exhausted;
    payload.output = source->output;
    source->source_integrity_crc32c =
        SafetyConfigSourceIntegrity_Calculate(&payload);
    source->source_integrity_crc32c_inverse =
        ~source->source_integrity_crc32c;
}

/* 生成所有用例共用的有效参数源。 */
static SafetyConfigSourceSnapshot TestSafetyConfig_MakeValidSource(void)
{
    SafetyConfigSourceSnapshot source = {0};

    source.oil_level_frequency_hz = 5200U;
    source.oil_level_hysteresis_threshold_hz_x10 = 151U;
    source.max_motor_speed_m_min_x100 = 200U;
    source.tank_height_01mm = 200000U;
    source.blind_zone_01mm = 3000U;
    source.commit.requested_generation = 7U;
    source.commit.completed_generation = 7U;
    source.commit.persisted_crc = 0x12345678UL;
    source.commit.save_pending = 0U;
    source.commit.last_save_ok = 1U;
    source.commit.redundancy_ok = 1U;
    source.commit.generation_exhausted = 0U;
    TestSafetyConfig_SealSource(&source);
    return source;
}

/* 返回失败源码行，便于无测试框架环境定位。 */
#define TEST_CHECK(condition_)             \
    do {                                   \
        if (!(condition_)) {               \
            return (uint32_t)__LINE__;     \
        }                                  \
    } while (0)

/* 验证有效参数的精确单位换算、固定方式和候选安全常量。 */
static uint32_t TestSafetyConfig_ValidBuild(void)
{
    SafetyConfigSourceSnapshot source = TestSafetyConfig_MakeValidSource();
    SafetyConfigSnapshot snapshot;

    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_OK);
    TEST_CHECK(snapshot.measurement_method == 5U);
    TEST_CHECK(snapshot.target_frequency_hz_x1000 == 5200000U);
    TEST_CHECK(snapshot.deadband_hz_x1000 == 15100U);
    TEST_CHECK(snapshot.error_full_scale_hz_x1000 == 450000U);
    TEST_CHECK(snapshot.stable_sample_count == 3U);
    TEST_CHECK(snapshot.motion_command_min_raw == 10U);
    TEST_CHECK(snapshot.motion_command_max_raw == 200U);
    TEST_CHECK(snapshot.search_timeout_ms == 600000U);
    TEST_CHECK(snapshot.position_min_01mm == 3000U);
    TEST_CHECK(snapshot.position_max_01mm == 199000U);
    TEST_CHECK(snapshot.source_param_generation == 7U);
    TEST_CHECK(snapshot.source_param_crc == 0x12345678UL);
    TEST_CHECK(SafetyConfigSnapshot_IsValid(&snapshot));

    snapshot.target_frequency_hz_x1000++;
    TEST_CHECK(!SafetyConfigSnapshot_IsValid(&snapshot));
    return 0U;
}

/* 验证未落盘、代次不一致和单槽降级均不能生成安全快照。 */
static uint32_t TestSafetyConfig_CommitHealthGate(void)
{
    SafetyConfigSourceSnapshot source = TestSafetyConfig_MakeValidSource();
    SafetyConfigSnapshot snapshot;

    source.commit.save_pending = 1U;
    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_NOT_COMMITTED);
    TEST_CHECK(memcmp(
                   &snapshot,
                   &g_test_zero_snapshot,
                   sizeof(snapshot)) == 0);

    source = TestSafetyConfig_MakeValidSource();
    source.commit.completed_generation--;
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_NOT_COMMITTED);

    source = TestSafetyConfig_MakeValidSource();
    source.commit.last_save_ok = 0U;
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_NOT_COMMITTED);

    source = TestSafetyConfig_MakeValidSource();
    source.commit.redundancy_ok = 0U;
    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_REDUNDANCY_DEGRADED);
    TEST_CHECK(memcmp(
                   &snapshot,
                   &g_test_zero_snapshot,
                   sizeof(snapshot)) == 0);

    source = TestSafetyConfig_MakeValidSource();
    source.commit.last_save_ok = 2U;
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_INTEGRITY_ERROR);

    source = TestSafetyConfig_MakeValidSource();
    source.commit.generation_exhausted = 1U;
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_NOT_COMMITTED);

    source = TestSafetyConfig_MakeValidSource();
    source.commit.generation_exhausted = 2U;
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_INTEGRITY_ERROR);
    return 0U;
}

/* 验证源参数范围和位置关系采用失败关闭。 */
static uint32_t TestSafetyConfig_RangeGate(void)
{
    SafetyConfigSourceSnapshot source = TestSafetyConfig_MakeValidSource();
    SafetyConfigSnapshot snapshot;

    source.oil_level_frequency_hz = 0U;
    TestSafetyConfig_SealSource(&source);
    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_RANGE_ERROR);
    TEST_CHECK(memcmp(
                   &snapshot,
                   &g_test_zero_snapshot,
                   sizeof(snapshot)) == 0);
    source = TestSafetyConfig_MakeValidSource();
    source.oil_level_frequency_hz = 6501U;
    TestSafetyConfig_SealSource(&source);
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_RANGE_ERROR);
    source = TestSafetyConfig_MakeValidSource();
    source.oil_level_hysteresis_threshold_hz_x10 = 4501U;
    TestSafetyConfig_SealSource(&source);
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_RANGE_ERROR);
    source = TestSafetyConfig_MakeValidSource();
    source.max_motor_speed_m_min_x100 = 0U;
    TestSafetyConfig_SealSource(&source);
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_RANGE_ERROR);
    source = TestSafetyConfig_MakeValidSource();
    source.max_motor_speed_m_min_x100 = 201U;
    TestSafetyConfig_SealSource(&source);
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_RANGE_ERROR);
    source = TestSafetyConfig_MakeValidSource();
    source.tank_height_01mm = 1000U;
    TestSafetyConfig_SealSource(&source);
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_RANGE_ERROR);
    source = TestSafetyConfig_MakeValidSource();
    source.blind_zone_01mm = 199000U;
    TestSafetyConfig_SealSource(&source);
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_RANGE_ERROR);
    source = TestSafetyConfig_MakeValidSource();
    source.blind_zone_01mm = (uint32_t)INT32_MAX + 1U;
    TestSafetyConfig_SealSource(&source);
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_RANGE_ERROR);
    source = TestSafetyConfig_MakeValidSource();
    source.tank_height_01mm = (uint32_t)INT32_MAX + 1001U;
    TestSafetyConfig_SealSource(&source);
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_RANGE_ERROR);
    return 0U;
}

/* 验证参数源 CRC32C 固定向量及每个身份字段的单点破坏都失败关闭。 */
static uint32_t TestSafetyConfig_SourceIntegrity(void)
{
    SafetyConfigSourceSnapshot source = TestSafetyConfig_MakeValidSource();
    SafetyConfigSnapshot snapshot;

    /* 标准 CRC32C 独立参考：schema 3 的 308 字节，新增输出六十五词全零。 */
    TEST_CHECK(source.source_integrity_crc32c == 0x545B0856UL);
    TEST_CHECK(source.source_integrity_crc32c_inverse ==
               (~0x545B0856UL));
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_OK);

    source = TestSafetyConfig_MakeValidSource();
    source.max_motor_speed_m_min_x100 = 100U;
    TestSafetyConfig_SealSource(&source);
    source.max_motor_speed_m_min_x100 ^= 0x10UL;
    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_INTEGRITY_ERROR);
    TEST_CHECK(memcmp(
                   &snapshot,
                   &g_test_zero_snapshot,
                   sizeof(snapshot)) == 0);

    source = TestSafetyConfig_MakeValidSource();
    source.oil_level_frequency_hz ^= 1UL;
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_INTEGRITY_ERROR);

    source = TestSafetyConfig_MakeValidSource();
    source.oil_level_hysteresis_threshold_hz_x10 ^= 1UL;
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_INTEGRITY_ERROR);

    source = TestSafetyConfig_MakeValidSource();
    source.tank_height_01mm ^= 1UL;
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_INTEGRITY_ERROR);

    source = TestSafetyConfig_MakeValidSource();
    source.blind_zone_01mm ^= 1UL;
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_INTEGRITY_ERROR);

    source = TestSafetyConfig_MakeValidSource();
    source.commit.requested_generation++;
    source.commit.completed_generation++;
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_INTEGRITY_ERROR);

    source = TestSafetyConfig_MakeValidSource();
    source.commit.redundancy_ok = 0U;
    TestSafetyConfig_SealSource(&source);
    source.commit.redundancy_ok = 1U;
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_INTEGRITY_ERROR);

    source = TestSafetyConfig_MakeValidSource();
    source.commit.generation_exhausted = 1U;
    TestSafetyConfig_SealSource(&source);
    source.commit.generation_exhausted = 0U;
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_INTEGRITY_ERROR);

    source = TestSafetyConfig_MakeValidSource();
    source.commit.persisted_crc ^= 1UL;
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_INTEGRITY_ERROR);

    source = TestSafetyConfig_MakeValidSource();
    source.source_integrity_crc32c ^= 1UL;
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_INTEGRITY_ERROR);

    source = TestSafetyConfig_MakeValidSource();
    source.source_integrity_crc32c_inverse ^= 1UL;
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_INTEGRITY_ERROR);

    return 0U;
}

/* 验证构造入口在任何内容访问前拒绝精确及双向部分重叠。 */
static uint32_t TestSafetyConfig_BuildOverlapGate(void)
{
    SafetyConfigSourceSnapshot source = TestSafetyConfig_MakeValidSource();
    SafetyConfigSourceSnapshot source_before;
    SafetyConfigSnapshot snapshot;
    TestSafetyConfigAdjacentArena adjacent;
    TestSafetyConfigReverseAdjacentArena reverse_adjacent;
    TestSafetyConfigOverlapArena arena;
    TestSafetyConfigOverlapArena arena_before;

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(&arena.source, &source, sizeof(source));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    TEST_CHECK(SafetyConfigSnapshot_Build(
                   &arena.source, &arena.snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);

    (void)memset(&arena, 0x5A, sizeof(arena));
    (void)memcpy(&arena.source, &source, sizeof(source));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    TEST_CHECK(SafetyConfigSnapshot_Build(
                   &arena.source, &arena.shifted_snapshot.value) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);

    (void)memset(&arena, 0x3C, sizeof(arena));
    (void)memcpy(&arena.shifted_source.value, &source, sizeof(source));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    TEST_CHECK(SafetyConfigSnapshot_Build(
                   &arena.shifted_source.value, &arena.snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);

    adjacent.source = source;
    (void)memset(&adjacent.snapshot, 0xA5, sizeof(adjacent.snapshot));
    TEST_CHECK(SafetyConfigSnapshot_Build(
                   &adjacent.source, &adjacent.snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyConfigSnapshot_IsValid(&adjacent.snapshot));

    reverse_adjacent.source = source;
    (void)memset(
        &reverse_adjacent.snapshot, 0xA5, sizeof(reverse_adjacent.snapshot));
    TEST_CHECK(SafetyConfigSnapshot_Build(
                   &reverse_adjacent.source,
                   &reverse_adjacent.snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyConfigSnapshot_IsValid(&reverse_adjacent.snapshot));

    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    TEST_CHECK(SafetyConfigSnapshot_Build(NULL, &snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(
                   &snapshot,
                   &g_test_zero_snapshot,
                   sizeof(snapshot)) == 0);

    (void)memcpy(&source_before, &source, sizeof(source));
    TEST_CHECK(SafetyConfigSnapshot_Build(&source, NULL) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&source, &source_before, sizeof(source)) == 0);
    return 0U;
}

/* 验证 Safety 自有参数镜像的失效、暂存、激活和封印门禁。 */
static uint32_t TestSafetyConfig_SourcePublicationLifecycle(void)
{
    SafetyConfigSourceSnapshot source = TestSafetyConfig_MakeValidSource();
    SafetyConfigSnapshot snapshot;

    SafetyConfigSource_Invalidate();
    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    TEST_CHECK(SafetyConfigSnapshot_Capture(&snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_NOT_COMMITTED);
    TEST_CHECK(memcmp(&snapshot, &g_test_zero_snapshot, sizeof(snapshot)) == 0);

    TEST_CHECK(SafetyConfigSource_Stage(&source));
    TEST_CHECK(SafetyConfigSnapshot_Capture(&snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_NOT_COMMITTED);
    TEST_CHECK(!SafetyConfigSource_Activate(
        source.commit.requested_generation + 1U));
    TEST_CHECK(SafetyConfigSnapshot_Capture(&snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_NOT_COMMITTED);
    TEST_CHECK(SafetyConfigSource_Activate(
        source.commit.requested_generation));
    TEST_CHECK(SafetyConfigSnapshot_Capture(&snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_OK);
    TEST_CHECK(SafetyConfigSnapshot_IsValid(&snapshot));

    source.oil_level_frequency_hz++;
    TEST_CHECK(snapshot.target_frequency_hz_x1000 == 5200000UL);
    SafetyConfigSource_Invalidate();
    TEST_CHECK(SafetyConfigSnapshot_Capture(&snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_NOT_COMMITTED);
    TEST_CHECK(snapshot.schema_version == 0U);

    source = TestSafetyConfig_MakeValidSource();
    source.commit.last_save_ok = 2U;
    TEST_CHECK(SafetyConfigSource_Stage(&source));
    TEST_CHECK(!SafetyConfigSource_Activate(
        source.commit.requested_generation));
    TEST_CHECK(SafetyConfigSnapshot_Capture(&snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_NOT_COMMITTED);

    source = TestSafetyConfig_MakeValidSource();
    source.source_integrity_crc32c ^= 1UL;
    TEST_CHECK(SafetyConfigSource_Stage(&source));
    TEST_CHECK(SafetyConfigSource_Activate(
        source.commit.requested_generation));
    TEST_CHECK(SafetyConfigSnapshot_Capture(&snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_INTEGRITY_ERROR);
    TEST_CHECK(snapshot.schema_version == 0U);

    TEST_CHECK(!SafetyConfigSource_Stage(NULL));
    TEST_CHECK(SafetyConfigSnapshot_Capture(&snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_NOT_COMMITTED);
    return 0U;
}

/*
 * 函数用途：生成独立 CRC 黄金向量，输出原值不代表兼容安全配置。
 * 调用场景：完整源封印和逐字段复制测试；四路每个字段使用不同位模式。
 * 关键约束：故意保留负修正和负量程，不通过归一化掩盖未复制字段。
 */
static void TestSafetyConfig_SetOutputVector(SafetyConfigSourceSnapshot *source)
{
    size_t channel;

    source->output.ao.work_mode = 1U;
    source->output.ao.current_mode = 2U;
    source->output.ao.output_source = 3U;
    source->output.ao.current_correction_mA_x1000 = -125;
    source->output.ao.fixed_current_mA_x100 = 1250U;
    source->output.ao.range_0_01mm = -250;
    source->output.ao.range_100_01mm = 123456;
    source->output.ao.damping_x10_s = 321U;
    source->output.ao.fault_mode = 0U;
    source->output.ao.fault_current_mA_x100 = 2200U;
    source->output.ao.error_level = 0U;
    source->output.ao.power_on_current_mA_x100 = 2200U;
    source->output.ao.simulation_current_mA_x100 = 1450U;
    for (channel = 0U; channel < SAFETY_CONFIG_OUTPUT_RELAY_COUNT; channel++) {
        SafetyRelayConfigSourceValues *relay = &source->output.relay[channel];
        const uint32_t base = 0x10000000UL + ((uint32_t)channel * 0x100UL);

        relay->operating_mode = base + 1U;
        relay->digital_source = base + 2U;
        relay->contact_type = base + 3U;
        relay->alarm_mode = base + 4U;
        relay->error_value = base + 5U;
        relay->alarm_source = base + 6U;
        relay->HH_alarm_value = base + 7U;
        relay->H_alarm_value = base + 8U;
        relay->L_alarm_value = base + 9U;
        relay->LL_alarm_value = base + 10U;
        relay->alarm_hysteresis = base + 11U;
        relay->damping_factor = base + 12U;
        relay->clear_alarm = base + 13U;
    }
    TestSafetyConfig_SealSource(source);
}

/*
 * 函数用途：逐个破坏新增六十五字段，验证构造和完整捕获都拒绝旧封印。
 * 调用场景：主机测试真正产品函数的参数损坏传播。
 * 关键约束：只通过字符访问修改对象表示；任何失败都必须清空全部独立输出。
 */
static uint32_t TestSafetyConfig_CompleteOutputIntegrity(void)
{
    SafetyConfigSourceSnapshot source = TestSafetyConfig_MakeValidSource();
    SafetyConfigSourceSnapshot changed;
    SafetyConfigSourceSnapshot captured;
    SafetyConfigSnapshot snapshot;
    size_t field;

    TestSafetyConfig_SetOutputVector(&source);
    /* 两种独立 CRC32C 参考交叉核对，字段顺序不能用被测实现生成期望。 */
    TEST_CHECK(source.source_integrity_crc32c == 0x379E33B4UL);
    TEST_CHECK(source.source_integrity_crc32c_inverse == (~0x379E33B4UL));
    for (field = 0U; field < 65U; field++) {
        unsigned char *output_bytes;

        changed = source;
        output_bytes = (unsigned char *)&changed.output;
        output_bytes[field * sizeof(uint32_t)] ^= 1U;
        (void)memset(&snapshot, 0xA5, sizeof(snapshot));
        TEST_CHECK(SafetyConfigSnapshot_Build(&changed, &snapshot) ==
                   SAFETY_CONFIG_SNAPSHOT_RESULT_INTEGRITY_ERROR);
        TEST_CHECK(memcmp(&snapshot, &g_test_zero_snapshot, sizeof(snapshot)) == 0);
        TEST_CHECK(SafetyConfigSource_Stage(&changed));
        TEST_CHECK(SafetyConfigSource_Activate(changed.commit.completed_generation));
        (void)memset(&captured, 0xA5, sizeof(captured));
        TEST_CHECK(SafetyConfigSource_Capture(&captured) ==
                   SAFETY_CONFIG_SNAPSHOT_RESULT_INTEGRITY_ERROR);
        TEST_CHECK(memcmp(&captured, &g_test_zero_source, sizeof(captured)) == 0);
        (void)memset(&snapshot, 0xA5, sizeof(snapshot));
        TEST_CHECK(SafetyConfigSnapshot_Capture(&snapshot) ==
                   SAFETY_CONFIG_SNAPSHOT_RESULT_INTEGRITY_ERROR);
        TEST_CHECK(memcmp(&snapshot, &g_test_zero_snapshot, sizeof(snapshot)) == 0);
    }
    return 0U;
}

/*
 * 函数用途：验证完整同代复制、失效、换代和旧测量快照语义。
 * 调用场景：参数发布的真实 Stage/Activate/Capture API 回归。
 * 关键约束：只冻原值；测量范围非法时完整源也失败，不授予输出兼容资格。
 */
static uint32_t TestSafetyConfig_CompleteSourceLifecycle(void)
{
    SafetyConfigSourceSnapshot source = TestSafetyConfig_MakeValidSource();
    SafetyConfigSourceSnapshot expected;
    SafetyConfigSourceSnapshot captured;
    SafetyConfigSourceSnapshot frozen;
    SafetyConfigSnapshot snapshot;
    SafetyConfigSnapshot first_snapshot;

    TestSafetyConfig_SetOutputVector(&source);
    expected = source;
    SafetyConfigSource_Invalidate();
    (void)memset(&captured, 0xA5, sizeof(captured));
    TEST_CHECK(SafetyConfigSource_Capture(&captured) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_NOT_COMMITTED);
    TEST_CHECK(memcmp(&captured, &g_test_zero_source, sizeof(captured)) == 0);
    TEST_CHECK(SafetyConfigSource_Capture(NULL) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(SafetyConfigSource_Stage(&source));
    TEST_CHECK(SafetyConfigSource_Capture(&captured) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_NOT_COMMITTED);
    TEST_CHECK(!SafetyConfigSource_Activate(source.commit.completed_generation + 1U));
    TEST_CHECK(SafetyConfigSource_Capture(&captured) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_NOT_COMMITTED);
    TEST_CHECK(SafetyConfigSource_Activate(source.commit.completed_generation));
    (void)memset(&source, 0xA5, sizeof(source));
    TEST_CHECK(SafetyConfigSource_Capture(&captured) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_OK);
    TEST_CHECK(memcmp(&captured, &expected, sizeof(captured)) == 0);
    frozen = captured;
    TEST_CHECK(SafetyConfigSnapshot_Capture(&first_snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_OK);
    TEST_CHECK(first_snapshot.schema_version == 1U);
    TEST_CHECK(first_snapshot.struct_size == 60U);
    TEST_CHECK(first_snapshot.target_frequency_hz_x1000 == 5200000U);
    TEST_CHECK(first_snapshot.source_param_generation == captured.commit.completed_generation);
    TEST_CHECK(first_snapshot.source_param_crc == captured.commit.persisted_crc);

    source = expected;
    source.commit.requested_generation++;
    source.commit.completed_generation++;
    source.commit.persisted_crc = 0x89ABCDEFUL;
    source.oil_level_frequency_hz = 5100U;
    source.output.ao.current_correction_mA_x1000 = INT32_MIN;
    source.output.ao.range_0_01mm = INT32_MAX;
    source.output.ao.range_100_01mm = INT32_MIN;
    source.output.relay[3U].clear_alarm = 1U;
    TestSafetyConfig_SealSource(&source);
    SafetyConfigSource_Invalidate();
    TEST_CHECK(SafetyConfigSource_Capture(&captured) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_NOT_COMMITTED);
    TEST_CHECK(memcmp(&captured, &g_test_zero_source, sizeof(captured)) == 0);
    TEST_CHECK(SafetyConfigSource_Stage(&source));
    TEST_CHECK(!SafetyConfigSource_Activate(expected.commit.completed_generation));
    TEST_CHECK(SafetyConfigSource_Capture(&captured) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_NOT_COMMITTED);
    TEST_CHECK(SafetyConfigSource_Activate(source.commit.completed_generation));
    TEST_CHECK(SafetyConfigSource_Capture(&captured) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_OK);
    TEST_CHECK(memcmp(&captured, &source, sizeof(captured)) == 0);
    TEST_CHECK(memcmp(&frozen, &expected, sizeof(frozen)) == 0);
    TEST_CHECK(SafetyConfigSnapshot_Capture(&snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_OK);
    TEST_CHECK(snapshot.target_frequency_hz_x1000 == 5100000U);
    TEST_CHECK(snapshot.source_param_generation == 8U);
    TEST_CHECK(first_snapshot.target_frequency_hz_x1000 == 5200000U);
    TEST_CHECK(first_snapshot.source_param_generation == 7U);

    source.oil_level_frequency_hz = 0U;
    TestSafetyConfig_SealSource(&source);
    TEST_CHECK(SafetyConfigSource_Stage(&source));
    TEST_CHECK(SafetyConfigSource_Activate(source.commit.completed_generation));
    (void)memset(&captured, 0xA5, sizeof(captured));
    TEST_CHECK(SafetyConfigSource_Capture(&captured) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_RANGE_ERROR);
    TEST_CHECK(memcmp(&captured, &g_test_zero_source, sizeof(captured)) == 0);
    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    TEST_CHECK(SafetyConfigSnapshot_Capture(&snapshot) ==
               SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_RANGE_ERROR);
    TEST_CHECK(memcmp(&snapshot, &g_test_zero_snapshot, sizeof(snapshot)) == 0);
    return 0U;
}

/* 验证投运前 ordinary 保存不授予资格，投运后才驱动独立 safety generation。 */
static uint32_t TestSafetyConfig_IndependentGenerationMapping(void)
{
    SafetyConfigGenerationCandidateCompletion completion;
    SafetyConfigGenerationCandidateCommissioningReceipt receipt;
    SafetyConfigGenerationCandidateCommissioningReceipt replacement_receipt;
    SafetyConfigGenerationCandidateState state;
    SafetyConfigGenerationCandidateState state_before;

    TEST_CHECK(SafetyConfigGenerationCandidate_Init(
                   SAFETY_CONFIG_GENERATION_CANDIDATE_FIRST_GENERATION,
                   4U,
                   &state) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyConfigGenerationCandidate_IsValid(&state));
    TEST_CHECK(state.eligibility ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_ELIGIBILITY_UNCOMMISSIONED);
    TEST_CHECK(state.safety_generation == 0U);
    TEST_CHECK(state.first_safety_generation ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_FIRST_GENERATION);
    TEST_CHECK(state.state_crc32c == 0x2C2A789AUL);
    TEST_CHECK(state.state_crc32c_inverse == (~0x2C2A789AUL));

    completion.ordinary_generation = 4U;
    completion.persisted_crc32 = 0U;
    receipt.local_authority_receipt_tag = 0x11111111UL;
    receipt.commissioning_audit_receipt_tag = 0x22222222UL;
    receipt.coordinate_baseline_receipt_tag = 0x33333333UL;
    replacement_receipt.local_authority_receipt_tag = 0x44444444UL;
    replacement_receipt.commissioning_audit_receipt_tag = 0x55555555UL;
    replacement_receipt.coordinate_baseline_receipt_tag = 0x66666666UL;

    state_before = state;
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCompletion(
                   &state, completion, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_COMMISSIONING_REQUIRED);
    TEST_CHECK(memcmp(&state, &state_before, sizeof(state)) == 0);
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCommissioning(
                   &state, completion, receipt, true) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_ACTIVE_SESSION);
    TEST_CHECK(memcmp(&state, &state_before, sizeof(state)) == 0);
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCommissioning(
                   &state, completion, receipt, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_OK);
    TEST_CHECK(state.eligibility ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_ELIGIBILITY_ELIGIBLE);
    TEST_CHECK(state.last_ordinary_generation == 4U);
    TEST_CHECK(state.last_persisted_crc32 == 0U);
    TEST_CHECK(state.safety_generation == 1U);
    TEST_CHECK(state.local_authority_receipt_tag ==
               receipt.local_authority_receipt_tag);
    TEST_CHECK(state.commissioning_audit_receipt_tag ==
               receipt.commissioning_audit_receipt_tag);
    TEST_CHECK(state.coordinate_baseline_receipt_tag ==
               receipt.coordinate_baseline_receipt_tag);
    TEST_CHECK(SafetyConfigGenerationCandidate_IsValid(&state));

    state_before = state;
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCommissioning(
                   &state, completion, receipt, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_ALREADY_ELIGIBLE);
    TEST_CHECK(memcmp(&state, &state_before, sizeof(state)) == 0);
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCompletion(
                   &state, completion, true) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_ACTIVE_SESSION);
    TEST_CHECK(memcmp(&state, &state_before, sizeof(state)) == 0);
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCompletion(
                   &state, completion, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_NO_CHANGE);
    TEST_CHECK(memcmp(&state, &state_before, sizeof(state)) == 0);

    completion.persisted_crc32 = 1U;
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCompletion(
                   &state, completion, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_ORDINARY_CONFLICT);
    TEST_CHECK(memcmp(&state, &state_before, sizeof(state)) == 0);

    completion.ordinary_generation = 3U;
    completion.persisted_crc32 = 0x11111111UL;
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCompletion(
                   &state, completion, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_ORDINARY_ROLLBACK);
    TEST_CHECK(memcmp(&state, &state_before, sizeof(state)) == 0);

    completion.ordinary_generation = 100U;
    completion.persisted_crc32 = 0x22222222UL;
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCompletion(
                   &state, completion, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_OK);
    TEST_CHECK(state.last_ordinary_generation == 100U);
    TEST_CHECK(state.safety_generation == 2U);

    state_before = state;
    TEST_CHECK(SafetyConfigGenerationCandidate_RevokeForFactoryReset(
                   &state, 0U, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_FACTORY_RESET_AUDIT_INVALID);
    TEST_CHECK(memcmp(&state, &state_before, sizeof(state)) == 0);
    TEST_CHECK(SafetyConfigGenerationCandidate_RevokeForFactoryReset(
                   &state, 0x77777777UL, true) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_ACTIVE_SESSION);
    TEST_CHECK(memcmp(&state, &state_before, sizeof(state)) == 0);
    TEST_CHECK(SafetyConfigGenerationCandidate_RevokeForFactoryReset(
                   &state, 0x77777777UL, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_OK);
    TEST_CHECK(state.eligibility ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_ELIGIBILITY_REVOKED);
    TEST_CHECK(state.safety_generation == 2U);
    TEST_CHECK(state.last_ordinary_generation == 100U);
    TEST_CHECK(state.local_authority_receipt_tag ==
               receipt.local_authority_receipt_tag);
    TEST_CHECK(state.factory_reset_audit_receipt_tag == 0x77777777UL);

    state_before = state;
    completion.ordinary_generation = 101U;
    completion.persisted_crc32 = 0x33333333UL;
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCompletion(
                   &state, completion, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_ELIGIBILITY_REVOKED);
    TEST_CHECK(memcmp(&state, &state_before, sizeof(state)) == 0);
    TEST_CHECK(SafetyConfigGenerationCandidate_RevokeForFactoryReset(
                   &state, 0x77777777UL, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_NO_CHANGE);
    TEST_CHECK(memcmp(&state, &state_before, sizeof(state)) == 0);
    TEST_CHECK(SafetyConfigGenerationCandidate_RevokeForFactoryReset(
                   &state, 0x88888888UL, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_FACTORY_RESET_AUDIT_CONFLICT);
    TEST_CHECK(memcmp(&state, &state_before, sizeof(state)) == 0);

    completion.ordinary_generation = 3U;
    completion.persisted_crc32 = 0x99999999UL;
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCommissioning(
                   &state, completion, replacement_receipt, true) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_ACTIVE_SESSION);
    TEST_CHECK(memcmp(&state, &state_before, sizeof(state)) == 0);
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCommissioning(
                   &state, completion, replacement_receipt, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_OK);
    TEST_CHECK(state.eligibility ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_ELIGIBILITY_ELIGIBLE);
    TEST_CHECK(state.safety_generation == 3U);
    TEST_CHECK(state.last_ordinary_generation == 3U);
    TEST_CHECK(state.last_persisted_crc32 == 0x99999999UL);
    TEST_CHECK(state.local_authority_receipt_tag ==
               replacement_receipt.local_authority_receipt_tag);
    TEST_CHECK(state.factory_reset_audit_receipt_tag == 0x77777777UL);
    TEST_CHECK(SafetyConfigGenerationCandidate_IsValid(&state));

    state_before = state;
    TEST_CHECK(SafetyConfigGenerationCandidate_RevokeForFactoryReset(
                   &state, 0x77777777UL, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_FACTORY_RESET_AUDIT_CONFLICT);
    TEST_CHECK(memcmp(&state, &state_before, sizeof(state)) == 0);

    completion.ordinary_generation = 4U;
    completion.persisted_crc32 = 0x44444444UL;
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCompletion(
                   &state, completion, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_MAINTENANCE_LOCK_APPLIED);
    TEST_CHECK(state.maintenance_locked == 1U);
    TEST_CHECK(state.last_ordinary_generation == 3U);
    TEST_CHECK(state.safety_generation == 3U);
    TEST_CHECK(SafetyConfigGenerationCandidate_IsValid(&state));

    state_before = state;
    completion.ordinary_generation = 5U;
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCompletion(
                   &state, completion, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_ALREADY_LOCKED);
    TEST_CHECK(memcmp(&state, &state_before, sizeof(state)) == 0);
    return 0U;
}

/* 验证非法策略、收据、保留 ordinary 值和候选状态损坏均失败关闭。 */
static uint32_t TestSafetyConfig_GenerationFailureClosure(void)
{
    SafetyConfigGenerationCandidateCompletion completion;
    SafetyConfigGenerationCandidateCommissioningReceipt receipt;
    SafetyConfigGenerationCandidateState state;
    SafetyConfigGenerationCandidateState state_before;

    (void)memset(&state, 0xA5, sizeof(state));
    TEST_CHECK(SafetyConfigGenerationCandidate_Init(0U, 4U, &state) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_POLICY_INVALID);
    TEST_CHECK(memcmp(
                   &state,
                   &g_test_zero_generation_state,
                   sizeof(state)) == 0);
    TEST_CHECK(SafetyConfigGenerationCandidate_Init(2U, 4U, &state) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_POLICY_INVALID);
    TEST_CHECK(SafetyConfigGenerationCandidate_Init(
                   SAFETY_CONFIG_GENERATION_CANDIDATE_FIRST_GENERATION,
                   UINT32_MAX,
                   &state) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_POLICY_INVALID);
    TEST_CHECK(SafetyConfigGenerationCandidate_Init(
                   SAFETY_CONFIG_GENERATION_CANDIDATE_FIRST_GENERATION,
                   4U,
                   NULL) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_INVALID_ARGUMENT);

    TEST_CHECK(SafetyConfigGenerationCandidate_Init(
                   SAFETY_CONFIG_GENERATION_CANDIDATE_FIRST_GENERATION,
                   4U,
                   &state) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_OK);
    state_before = state;
    completion.ordinary_generation = UINT32_MAX;
    completion.persisted_crc32 = 0x55555555UL;
    receipt.local_authority_receipt_tag = 0x11111111UL;
    receipt.commissioning_audit_receipt_tag = 0x22222222UL;
    receipt.coordinate_baseline_receipt_tag = 0x33333333UL;
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCompletion(
                   &state, completion, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_COMPLETION_INVALID);
    TEST_CHECK(memcmp(&state, &state_before, sizeof(state)) == 0);
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCompletion(
                   NULL, completion, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCommissioning(
                   NULL, completion, receipt, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(SafetyConfigGenerationCandidate_RevokeForFactoryReset(
                   NULL, 1U, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_INVALID_ARGUMENT);

    completion.ordinary_generation = 1U;
    receipt.local_authority_receipt_tag = 0U;
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCommissioning(
                   &state, completion, receipt, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_COMMISSIONING_RECEIPT_INVALID);
    TEST_CHECK(memcmp(&state, &state_before, sizeof(state)) == 0);
    receipt.local_authority_receipt_tag = 0x11111111UL;
    receipt.coordinate_baseline_receipt_tag = UINT32_MAX;
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCommissioning(
                   &state, completion, receipt, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_COMMISSIONING_RECEIPT_INVALID);
    TEST_CHECK(memcmp(&state, &state_before, sizeof(state)) == 0);

    state.eligibility = 3U;
    state.state_crc32c =
        SafetyConfigGenerationCandidate_CalculateCrc(&state);
    state.state_crc32c_inverse = ~state.state_crc32c;
    TEST_CHECK(!SafetyConfigGenerationCandidate_IsValid(&state));
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCompletion(
                   &state, completion, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_STATE_INVALID);

    state = state_before;
    state.local_authority_receipt_tag = 1U;
    state.state_crc32c =
        SafetyConfigGenerationCandidate_CalculateCrc(&state);
    state.state_crc32c_inverse = ~state.state_crc32c;
    TEST_CHECK(!SafetyConfigGenerationCandidate_IsValid(&state));

    state = state_before;
    receipt.coordinate_baseline_receipt_tag = 0x33333333UL;
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCommissioning(
                   &state, completion, receipt, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_OK);
    state.local_authority_receipt_tag = 0U;
    state.state_crc32c =
        SafetyConfigGenerationCandidate_CalculateCrc(&state);
    state.state_crc32c_inverse = ~state.state_crc32c;
    TEST_CHECK(!SafetyConfigGenerationCandidate_IsValid(&state));

    state = state_before;
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCommissioning(
                   &state, completion, receipt, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_OK);
    state.eligibility =
        SAFETY_CONFIG_GENERATION_CANDIDATE_ELIGIBILITY_REVOKED;
    state.factory_reset_audit_receipt_tag = 0U;
    state.state_crc32c =
        SafetyConfigGenerationCandidate_CalculateCrc(&state);
    state.state_crc32c_inverse = ~state.state_crc32c;
    TEST_CHECK(!SafetyConfigGenerationCandidate_IsValid(&state));

    state = state_before;
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCommissioning(
                   &state, completion, receipt, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_OK);
    state.factory_reset_audit_receipt_tag = UINT32_MAX;
    state.state_crc32c =
        SafetyConfigGenerationCandidate_CalculateCrc(&state);
    state.state_crc32c_inverse = ~state.state_crc32c;
    TEST_CHECK(!SafetyConfigGenerationCandidate_IsValid(&state));

    state = state_before;
    state.state_crc32c ^= 1UL;
    TEST_CHECK(!SafetyConfigGenerationCandidate_IsValid(&state));
    state = state_before;
    state.state_crc32c_inverse ^= 1UL;
    TEST_CHECK(!SafetyConfigGenerationCandidate_IsValid(&state));
    TEST_CHECK(!SafetyConfigGenerationCandidate_IsValid(NULL));
    return 0U;
}

/* 验证撤销态在最后可签发代次上只能进入维护锁，不能恢复安全资格。 */
static uint32_t TestSafetyConfig_RecommissioningMaintenanceLock(void)
{
    SafetyConfigGenerationCandidateCompletion completion;
    SafetyConfigGenerationCandidateCommissioningReceipt receipt;
    SafetyConfigGenerationCandidateState state;
    SafetyConfigGenerationCandidateState state_before;

    completion.ordinary_generation = 1U;
    completion.persisted_crc32 = 0x01020304UL;
    receipt.local_authority_receipt_tag = 0x11111111UL;
    receipt.commissioning_audit_receipt_tag = 0x22222222UL;
    receipt.coordinate_baseline_receipt_tag = 0x33333333UL;
    TEST_CHECK(SafetyConfigGenerationCandidate_Init(
                   SAFETY_CONFIG_GENERATION_CANDIDATE_FIRST_GENERATION,
                   3U,
                   &state) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCommissioning(
                   &state, completion, receipt, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyConfigGenerationCandidate_RevokeForFactoryReset(
                   &state, 0x44444444UL, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_OK);
    state_before = state;
    completion.ordinary_generation = 2U;
    completion.persisted_crc32 = 0x05060708UL;
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCommissioning(
                   &state, completion, receipt, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_COMMISSIONING_RECEIPT_INVALID);
    TEST_CHECK(memcmp(&state, &state_before, sizeof(state)) == 0);
    receipt.commissioning_audit_receipt_tag = 0x66666666UL;
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCommissioning(
                   &state, completion, receipt, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_OK);
    TEST_CHECK(state.safety_generation == 2U);
    TEST_CHECK(SafetyConfigGenerationCandidate_RevokeForFactoryReset(
                   &state, 0x55555555UL, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_OK);
    completion.ordinary_generation = 0U;
    completion.persisted_crc32 = 0x090A0B0CUL;
    receipt.commissioning_audit_receipt_tag = 0x77777777UL;
    TEST_CHECK(SafetyConfigGenerationCandidate_ApplyCommissioning(
                   &state, completion, receipt, false) ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_MAINTENANCE_LOCK_APPLIED);
    TEST_CHECK(state.maintenance_locked == 1U);
    TEST_CHECK(state.eligibility ==
               SAFETY_CONFIG_GENERATION_CANDIDATE_ELIGIBILITY_REVOKED);
    TEST_CHECK(state.safety_generation == 2U);
    TEST_CHECK(state.last_ordinary_generation == 2U);
    TEST_CHECK(SafetyConfigGenerationCandidate_IsValid(&state));
    return 0U;
}

int main(void)
{
    uint32_t failure_line;

    failure_line = TestSafetyConfig_ValidBuild();
    if (failure_line == 0U) {
        failure_line = TestSafetyConfig_CommitHealthGate();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetyConfig_RangeGate();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetyConfig_SourceIntegrity();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetyConfig_BuildOverlapGate();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetyConfig_SourcePublicationLifecycle();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetyConfig_CompleteOutputIntegrity();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetyConfig_CompleteSourceLifecycle();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetyConfig_IndependentGenerationMapping();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetyConfig_GenerationFailureClosure();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetyConfig_RecommissioningMaintenanceLock();
    }
    if (failure_line != 0U) {
        return 1;
    }

    return 0;
}
