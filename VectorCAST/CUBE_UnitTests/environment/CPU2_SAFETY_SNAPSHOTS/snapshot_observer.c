#include "snapshot_observer.h"

#include <string.h>


#include "safety_config_snapshot.h"
#include "safety_config_source_integrity.h"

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




#include "safety_input_snapshot_internal.h"


#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

typedef struct {
    uint64_t prefix;
    SafetyInputAssembly value;
} TestSafetyInputShiftedAssembly;

typedef struct {
    uint64_t prefix;
    SafetyInputSnapshot value;
} TestSafetyInputShiftedSnapshot;

typedef struct {
    uint64_t prefix[(sizeof(SafetyInputAssembly) / sizeof(uint64_t)) - 1UL];
    SafetyInputSnapshot value;
} TestSafetyInputTailShiftedSnapshot;

typedef struct {
    uint64_t prefix[(sizeof(SafetyInputSnapshot) / sizeof(uint64_t)) - 1UL];
    SafetyInputAssembly value;
} TestSafetyInputTailShiftedAssembly;

typedef struct {
    SafetyInputAssembly assembly;
    SafetyInputSnapshot snapshot;
} TestSafetyInputAdjacentArena;

typedef struct {
    SafetyInputSnapshot snapshot;
    SafetyInputAssembly assembly;
} TestSafetyInputReverseAdjacentArena;


typedef union {
    SafetyInputAssembly assembly;
    SafetyInputSnapshot snapshot;
    TestSafetyInputShiftedAssembly shifted_assembly;
    TestSafetyInputShiftedSnapshot shifted_snapshot;
    TestSafetyInputTailShiftedAssembly tail_shifted_assembly;
    TestSafetyInputTailShiftedSnapshot tail_shifted_snapshot;
} TestSafetyInputOverlapArena;

_Static_assert(offsetof(TestSafetyInputShiftedAssembly, value) == 8UL,
               "input overlap shifted assembly offset changed");
_Static_assert(offsetof(TestSafetyInputShiftedSnapshot, value) == 8UL,
               "input overlap shifted snapshot offset changed");
_Static_assert((sizeof(SafetyInputAssembly) % sizeof(uint64_t)) == 0UL,
               "input assembly size must preserve aligned tail overlap");
_Static_assert((sizeof(SafetyInputSnapshot) % sizeof(uint64_t)) == 0UL,
               "input snapshot size must preserve aligned tail overlap");
_Static_assert(offsetof(TestSafetyInputTailShiftedSnapshot, value) ==
                   (sizeof(SafetyInputAssembly) - sizeof(uint64_t)),
               "input tail-shifted snapshot offset changed");
_Static_assert(offsetof(TestSafetyInputTailShiftedAssembly, value) ==
                   (sizeof(SafetyInputSnapshot) - sizeof(uint64_t)),
               "input tail-shifted assembly offset changed");
_Static_assert(offsetof(TestSafetyInputShiftedAssembly, value) <
                   sizeof(SafetyInputSnapshot),
               "input shifted assembly must partially overlap snapshot");
_Static_assert(offsetof(TestSafetyInputShiftedSnapshot, value) <
                   sizeof(SafetyInputAssembly),
               "input shifted snapshot must partially overlap assembly");
_Static_assert(offsetof(TestSafetyInputAdjacentArena, snapshot) ==
                   sizeof(SafetyInputAssembly),
               "input adjacent objects must not overlap");
_Static_assert(offsetof(TestSafetyInputReverseAdjacentArena, assembly) ==
                   sizeof(SafetyInputSnapshot),
               "input reverse adjacent objects must not overlap");



static inline SafetyInputAssembly SafetyTest_MakeInputAssembly(void)
{
    SafetyInputAssembly assembly;

    (void)memset(&assembly, 0, sizeof(assembly));
    assembly.context.boot_incarnation_id = UINT64_C(0x1122334455667788);
    assembly.context.safety_session_epoch_id = UINT64_C(0x1020304050607080);
    assembly.context.time_domain_id = 3U;
    assembly.context.config_generation = 7U;
    assembly.context.config_crc32c = 0x89ABCDEFUL;
    assembly.context.assembled_at_ms = UINT64_C(1100);
    assembly.context.sensor_input_max_age_ms = 120U;
    assembly.context.position_max_age_ms = 110U;
    assembly.context.motion_max_age_ms = 100U;
    assembly.context.max_input_skew_ms = 20U;
    assembly.context.position_min_raw_count = -1000;
    assembly.context.position_max_raw_count = 10000;
    assembly.context.maximum_motion_speed_x100 = 200U;

    assembly.sensor.boot_incarnation_id =
        assembly.context.boot_incarnation_id;
    assembly.sensor.capture_epoch_id =
        assembly.context.safety_session_epoch_id;
    assembly.sensor.time_domain_id = assembly.context.time_domain_id;
    assembly.sensor.generation_before = 11U;
    assembly.sensor.generation_after = 11U;
    assembly.sensor.value_receipt_tag = 101U;
    assembly.sensor.sample_counter = 41U;
    assembly.sensor.frequency_hz_x1000 = 5200000U;
    assembly.sensor.frequency_unit_contract_id =
        SAFETY_INPUT_FREQUENCY_UNIT_HZ_X1000;
    assembly.sensor.data_age_ms = 10U;
    assembly.sensor.rx_sof_time_ms = UINT64_C(1000);
    assembly.sensor.rx_complete_time_ms = UINT64_C(1005);
    assembly.sensor.quality_ok = 1U;

    assembly.position.boot_incarnation_id =
        assembly.context.boot_incarnation_id;
    assembly.position.capture_epoch_id =
        assembly.context.safety_session_epoch_id;
    assembly.position.time_domain_id = assembly.context.time_domain_id;
    assembly.position.generation_before = 13U;
    assembly.position.generation_after = 13U;
    assembly.position.value_receipt_tag = 102U;
    assembly.position.position_raw_count = 5000;
    assembly.position.capture_time_ms = UINT64_C(995);

    assembly.motion.boot_incarnation_id =
        assembly.context.boot_incarnation_id;
    assembly.motion.capture_epoch_id =
        assembly.context.safety_session_epoch_id;
    assembly.motion.time_domain_id = assembly.context.time_domain_id;
    assembly.motion.generation_before = 15U;
    assembly.motion.generation_after = 15U;
    assembly.motion.fact_receipt_tag = 103U;
    assembly.motion.accepted_action_receipt_tag = 104U;
    assembly.motion.applied_action_receipt_tag = 105U;
    assembly.motion.actual_direction =
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    assembly.motion.actual_speed_x100 = 0U;
    assembly.motion.capture_time_ms = UINT64_C(1002);
    return assembly;
}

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

static SnapshotObservation g_observation;

static void SnapshotCapture(uint64_t value)
{
    if (g_observation.count < SNAPSHOT_OBSERVATION_CAPACITY) {
        g_observation.values[g_observation.count] = value;
    } else {
        g_observation.overflow = 1U;
    }
    g_observation.count++;
}


static void TestSafetyConfig_ValidBuild(void)
{
    SafetyConfigSourceSnapshot source = TestSafetyConfig_MakeValidSource();
    SafetyConfigSnapshot snapshot = {0};

    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));
    SnapshotCapture((uint64_t)(snapshot.measurement_method));
    SnapshotCapture((uint64_t)(snapshot.target_frequency_hz_x1000));
    SnapshotCapture((uint64_t)(snapshot.deadband_hz_x1000));
    SnapshotCapture((uint64_t)(snapshot.error_full_scale_hz_x1000));
    SnapshotCapture((uint64_t)(snapshot.stable_sample_count));
    SnapshotCapture((uint64_t)(snapshot.motion_command_min_raw));
    SnapshotCapture((uint64_t)(snapshot.motion_command_max_raw));
    SnapshotCapture((uint64_t)(snapshot.search_timeout_ms));
    SnapshotCapture((uint64_t)(snapshot.position_min_01mm));
    SnapshotCapture((uint64_t)(snapshot.position_max_01mm));
    SnapshotCapture((uint64_t)(snapshot.source_param_generation));
    SnapshotCapture((uint64_t)(snapshot.source_param_crc));
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_IsValid(&snapshot)));

    snapshot.target_frequency_hz_x1000++;
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_IsValid(&snapshot)));
    return;
}


SnapshotObservation VcastConfig_ValidBuild(void)
{
    (void)memset(&g_observation, 0, sizeof(g_observation));
    TestSafetyConfig_ValidBuild();
    return g_observation;
}


static void TestSafetyConfig_CommitHealthGate(void)
{
    SafetyConfigSourceSnapshot source = TestSafetyConfig_MakeValidSource();
    SafetyConfigSnapshot snapshot = {0};

    source.commit.save_pending = 1U;
    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));
    SnapshotCapture((uint64_t)(memcmp( &snapshot, &g_test_zero_snapshot, sizeof(snapshot))));

    source = TestSafetyConfig_MakeValidSource();
    source.commit.completed_generation--;
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));

    source = TestSafetyConfig_MakeValidSource();
    source.commit.last_save_ok = 0U;
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));

    source = TestSafetyConfig_MakeValidSource();
    source.commit.redundancy_ok = 0U;
    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));
    SnapshotCapture((uint64_t)(memcmp( &snapshot, &g_test_zero_snapshot, sizeof(snapshot))));

    source = TestSafetyConfig_MakeValidSource();
    source.commit.last_save_ok = 2U;
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));

    source = TestSafetyConfig_MakeValidSource();
    source.commit.generation_exhausted = 1U;
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));

    source = TestSafetyConfig_MakeValidSource();
    source.commit.generation_exhausted = 2U;
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));
    return;
}


SnapshotObservation VcastConfig_CommitHealthGate(void)
{
    (void)memset(&g_observation, 0, sizeof(g_observation));
    TestSafetyConfig_CommitHealthGate();
    return g_observation;
}


static void TestSafetyConfig_RangeGate(void)
{
    SafetyConfigSourceSnapshot source = TestSafetyConfig_MakeValidSource();
    SafetyConfigSnapshot snapshot = {0};

    source.oil_level_frequency_hz = 0U;
    TestSafetyConfig_SealSource(&source);
    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));
    SnapshotCapture((uint64_t)(memcmp( &snapshot, &g_test_zero_snapshot, sizeof(snapshot))));
    source = TestSafetyConfig_MakeValidSource();
    source.oil_level_frequency_hz = 6501U;
    TestSafetyConfig_SealSource(&source);
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));
    source = TestSafetyConfig_MakeValidSource();
    source.oil_level_hysteresis_threshold_hz_x10 = 4501U;
    TestSafetyConfig_SealSource(&source);
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));
    source = TestSafetyConfig_MakeValidSource();
    source.max_motor_speed_m_min_x100 = 0U;
    TestSafetyConfig_SealSource(&source);
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));
    source = TestSafetyConfig_MakeValidSource();
    source.max_motor_speed_m_min_x100 = 201U;
    TestSafetyConfig_SealSource(&source);
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));
    source = TestSafetyConfig_MakeValidSource();
    source.tank_height_01mm = 1000U;
    TestSafetyConfig_SealSource(&source);
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));
    source = TestSafetyConfig_MakeValidSource();
    source.blind_zone_01mm = 199000U;
    TestSafetyConfig_SealSource(&source);
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));
    source = TestSafetyConfig_MakeValidSource();
    source.blind_zone_01mm = (uint32_t)INT32_MAX + 1U;
    TestSafetyConfig_SealSource(&source);
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));
    source = TestSafetyConfig_MakeValidSource();
    source.tank_height_01mm = (uint32_t)INT32_MAX + 1001U;
    TestSafetyConfig_SealSource(&source);
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));
    return;
}


SnapshotObservation VcastConfig_RangeGate(void)
{
    (void)memset(&g_observation, 0, sizeof(g_observation));
    TestSafetyConfig_RangeGate();
    return g_observation;
}


static void TestSafetyConfig_SourceIntegrity(void)
{
    SafetyConfigSourceSnapshot source = TestSafetyConfig_MakeValidSource();
    SafetyConfigSnapshot snapshot = {0};

    /* 标准 CRC32C 独立参考：schema 3 的 308 字节，新增输出六十五词全零。 */
    SnapshotCapture((uint64_t)(source.source_integrity_crc32c));
    SnapshotCapture((uint64_t)(source.source_integrity_crc32c_inverse));
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));

    source = TestSafetyConfig_MakeValidSource();
    source.max_motor_speed_m_min_x100 = 100U;
    TestSafetyConfig_SealSource(&source);
    source.max_motor_speed_m_min_x100 ^= 0x10UL;
    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));
    SnapshotCapture((uint64_t)(memcmp( &snapshot, &g_test_zero_snapshot, sizeof(snapshot))));

    source = TestSafetyConfig_MakeValidSource();
    source.oil_level_frequency_hz ^= 1UL;
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));

    source = TestSafetyConfig_MakeValidSource();
    source.oil_level_hysteresis_threshold_hz_x10 ^= 1UL;
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));

    source = TestSafetyConfig_MakeValidSource();
    source.tank_height_01mm ^= 1UL;
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));

    source = TestSafetyConfig_MakeValidSource();
    source.blind_zone_01mm ^= 1UL;
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));

    source = TestSafetyConfig_MakeValidSource();
    source.commit.requested_generation++;
    source.commit.completed_generation++;
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));

    source = TestSafetyConfig_MakeValidSource();
    source.commit.redundancy_ok = 0U;
    TestSafetyConfig_SealSource(&source);
    source.commit.redundancy_ok = 1U;
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));

    source = TestSafetyConfig_MakeValidSource();
    source.commit.generation_exhausted = 1U;
    TestSafetyConfig_SealSource(&source);
    source.commit.generation_exhausted = 0U;
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));

    source = TestSafetyConfig_MakeValidSource();
    source.commit.persisted_crc ^= 1UL;
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));

    source = TestSafetyConfig_MakeValidSource();
    source.source_integrity_crc32c ^= 1UL;
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));

    source = TestSafetyConfig_MakeValidSource();
    source.source_integrity_crc32c_inverse ^= 1UL;
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, &snapshot)));

    return;
}


SnapshotObservation VcastConfig_SourceIntegrity(void)
{
    (void)memset(&g_observation, 0, sizeof(g_observation));
    TestSafetyConfig_SourceIntegrity();
    return g_observation;
}


static void TestSafetyConfig_BuildOverlapGate(void)
{
    SafetyConfigSourceSnapshot source = TestSafetyConfig_MakeValidSource();
    SafetyConfigSourceSnapshot source_before = {0};
    SafetyConfigSnapshot snapshot = {0};
    TestSafetyConfigAdjacentArena adjacent;
    TestSafetyConfigReverseAdjacentArena reverse_adjacent;
    TestSafetyConfigOverlapArena arena;
    TestSafetyConfigOverlapArena arena_before;

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(&arena.source, &source, sizeof(source));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build( &arena.source, &arena.snapshot)));
    SnapshotCapture((uint64_t)(memcmp(&arena, &arena_before, sizeof(arena))));

    (void)memset(&arena, 0x5A, sizeof(arena));
    (void)memcpy(&arena.source, &source, sizeof(source));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build( &arena.source, &arena.shifted_snapshot.value)));
    SnapshotCapture((uint64_t)(memcmp(&arena, &arena_before, sizeof(arena))));

    (void)memset(&arena, 0x3C, sizeof(arena));
    (void)memcpy(&arena.shifted_source.value, &source, sizeof(source));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build( &arena.shifted_source.value, &arena.snapshot)));
    SnapshotCapture((uint64_t)(memcmp(&arena, &arena_before, sizeof(arena))));

    adjacent.source = source;
    (void)memset(&adjacent.snapshot, 0xA5, sizeof(adjacent.snapshot));
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build( &adjacent.source, &adjacent.snapshot)));
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_IsValid(&adjacent.snapshot)));

    reverse_adjacent.source = source;
    (void)memset(
        &reverse_adjacent.snapshot, 0xA5, sizeof(reverse_adjacent.snapshot));
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build( &reverse_adjacent.source, &reverse_adjacent.snapshot)));
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_IsValid(&reverse_adjacent.snapshot)));

    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(NULL, &snapshot)));
    SnapshotCapture((uint64_t)(memcmp( &snapshot, &g_test_zero_snapshot, sizeof(snapshot))));

    (void)memcpy(&source_before, &source, sizeof(source));
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&source, NULL)));
    SnapshotCapture((uint64_t)(memcmp(&source, &source_before, sizeof(source))));
    return;
}


SnapshotObservation VcastConfig_BuildOverlapGate(void)
{
    (void)memset(&g_observation, 0, sizeof(g_observation));
    TestSafetyConfig_BuildOverlapGate();
    return g_observation;
}


static void TestSafetyConfig_SourcePublicationLifecycle(void)
{
    SafetyConfigSourceSnapshot source = TestSafetyConfig_MakeValidSource();
    SafetyConfigSnapshot snapshot = {0};

    SafetyConfigSource_Invalidate();
    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Capture(&snapshot)));
    SnapshotCapture((uint64_t)(memcmp(&snapshot, &g_test_zero_snapshot, sizeof(snapshot))));

    SnapshotCapture((uint64_t)(SafetyConfigSource_Stage(&source)));
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Capture(&snapshot)));
    SnapshotCapture((uint64_t)(SafetyConfigSource_Activate( source.commit.requested_generation + 1U)));
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Capture(&snapshot)));
    SnapshotCapture((uint64_t)(SafetyConfigSource_Activate( source.commit.requested_generation)));
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Capture(&snapshot)));
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_IsValid(&snapshot)));

    source.oil_level_frequency_hz++;
    SnapshotCapture((uint64_t)(snapshot.target_frequency_hz_x1000));
    SafetyConfigSource_Invalidate();
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Capture(&snapshot)));
    SnapshotCapture((uint64_t)(snapshot.schema_version));

    source = TestSafetyConfig_MakeValidSource();
    source.commit.last_save_ok = 2U;
    SnapshotCapture((uint64_t)(SafetyConfigSource_Stage(&source)));
    SnapshotCapture((uint64_t)(SafetyConfigSource_Activate( source.commit.requested_generation)));
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Capture(&snapshot)));

    source = TestSafetyConfig_MakeValidSource();
    source.source_integrity_crc32c ^= 1UL;
    SnapshotCapture((uint64_t)(SafetyConfigSource_Stage(&source)));
    SnapshotCapture((uint64_t)(SafetyConfigSource_Activate( source.commit.requested_generation)));
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Capture(&snapshot)));
    SnapshotCapture((uint64_t)(snapshot.schema_version));

    SnapshotCapture((uint64_t)(SafetyConfigSource_Stage(NULL)));
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Capture(&snapshot)));
    return;
}


SnapshotObservation VcastConfig_SourcePublicationLifecycle(void)
{
    (void)memset(&g_observation, 0, sizeof(g_observation));
    TestSafetyConfig_SourcePublicationLifecycle();
    return g_observation;
}


static void TestSafetyConfig_CompleteOutputIntegrity(void)
{
    SafetyConfigSourceSnapshot source = TestSafetyConfig_MakeValidSource();
    SafetyConfigSourceSnapshot changed;
    SafetyConfigSourceSnapshot captured = {0};
    SafetyConfigSnapshot snapshot = {0};
    size_t field;

    TestSafetyConfig_SetOutputVector(&source);
    /* 两种独立 CRC32C 参考交叉核对，字段顺序不能用被测实现生成期望。 */
    SnapshotCapture((uint64_t)(source.source_integrity_crc32c));
    SnapshotCapture((uint64_t)(source.source_integrity_crc32c_inverse));
    for (field = 0U; field < 65U; field++) {
        unsigned char *output_bytes;

        changed = source;
        output_bytes = (unsigned char *)&changed.output;
        output_bytes[field * sizeof(uint32_t)] ^= 1U;
        (void)memset(&snapshot, 0xA5, sizeof(snapshot));
        SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Build(&changed, &snapshot)));
        SnapshotCapture((uint64_t)(memcmp(&snapshot, &g_test_zero_snapshot, sizeof(snapshot))));
        SnapshotCapture((uint64_t)(SafetyConfigSource_Stage(&changed)));
        SnapshotCapture((uint64_t)(SafetyConfigSource_Activate(changed.commit.completed_generation)));
        (void)memset(&captured, 0xA5, sizeof(captured));
        SnapshotCapture((uint64_t)(SafetyConfigSource_Capture(&captured)));
        SnapshotCapture((uint64_t)(memcmp(&captured, &g_test_zero_source, sizeof(captured))));
        (void)memset(&snapshot, 0xA5, sizeof(snapshot));
        SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Capture(&snapshot)));
        SnapshotCapture((uint64_t)(memcmp(&snapshot, &g_test_zero_snapshot, sizeof(snapshot))));
    }
    return;
}


SnapshotObservation VcastConfig_CompleteOutputIntegrity(void)
{
    (void)memset(&g_observation, 0, sizeof(g_observation));
    TestSafetyConfig_CompleteOutputIntegrity();
    return g_observation;
}


static void TestSafetyConfig_CompleteSourceLifecycle(void)
{
    SafetyConfigSourceSnapshot source = TestSafetyConfig_MakeValidSource();
    SafetyConfigSourceSnapshot expected = {0};
    SafetyConfigSourceSnapshot captured = {0};
    SafetyConfigSourceSnapshot frozen = {0};
    SafetyConfigSnapshot snapshot = {0};
    SafetyConfigSnapshot first_snapshot = {0};

    TestSafetyConfig_SetOutputVector(&source);
    expected = source;
    SafetyConfigSource_Invalidate();
    (void)memset(&captured, 0xA5, sizeof(captured));
    SnapshotCapture((uint64_t)(SafetyConfigSource_Capture(&captured)));
    SnapshotCapture((uint64_t)(memcmp(&captured, &g_test_zero_source, sizeof(captured))));
    SnapshotCapture((uint64_t)(SafetyConfigSource_Capture(NULL)));
    SnapshotCapture((uint64_t)(SafetyConfigSource_Stage(&source)));
    SnapshotCapture((uint64_t)(SafetyConfigSource_Capture(&captured)));
    SnapshotCapture((uint64_t)(SafetyConfigSource_Activate(source.commit.completed_generation + 1U)));
    SnapshotCapture((uint64_t)(SafetyConfigSource_Capture(&captured)));
    SnapshotCapture((uint64_t)(SafetyConfigSource_Activate(source.commit.completed_generation)));
    (void)memset(&source, 0xA5, sizeof(source));
    SnapshotCapture((uint64_t)(SafetyConfigSource_Capture(&captured)));
    SnapshotCapture((uint64_t)(memcmp(&captured, &expected, sizeof(captured))));
    frozen = captured;
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Capture(&first_snapshot)));
    SnapshotCapture((uint64_t)(first_snapshot.schema_version));
    SnapshotCapture((uint64_t)(first_snapshot.struct_size));
    SnapshotCapture((uint64_t)(first_snapshot.target_frequency_hz_x1000));
    SnapshotCapture((uint64_t)(first_snapshot.source_param_generation));
    SnapshotCapture((uint64_t)(first_snapshot.source_param_crc));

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
    SnapshotCapture((uint64_t)(SafetyConfigSource_Capture(&captured)));
    SnapshotCapture((uint64_t)(memcmp(&captured, &g_test_zero_source, sizeof(captured))));
    SnapshotCapture((uint64_t)(SafetyConfigSource_Stage(&source)));
    SnapshotCapture((uint64_t)(SafetyConfigSource_Activate(expected.commit.completed_generation)));
    SnapshotCapture((uint64_t)(SafetyConfigSource_Capture(&captured)));
    SnapshotCapture((uint64_t)(SafetyConfigSource_Activate(source.commit.completed_generation)));
    SnapshotCapture((uint64_t)(SafetyConfigSource_Capture(&captured)));
    SnapshotCapture((uint64_t)(memcmp(&captured, &source, sizeof(captured))));
    SnapshotCapture((uint64_t)(memcmp(&frozen, &expected, sizeof(frozen))));
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Capture(&snapshot)));
    SnapshotCapture((uint64_t)(snapshot.target_frequency_hz_x1000));
    SnapshotCapture((uint64_t)(snapshot.source_param_generation));
    SnapshotCapture((uint64_t)(first_snapshot.target_frequency_hz_x1000));
    SnapshotCapture((uint64_t)(first_snapshot.source_param_generation));

    source.oil_level_frequency_hz = 0U;
    TestSafetyConfig_SealSource(&source);
    SnapshotCapture((uint64_t)(SafetyConfigSource_Stage(&source)));
    SnapshotCapture((uint64_t)(SafetyConfigSource_Activate(source.commit.completed_generation)));
    (void)memset(&captured, 0xA5, sizeof(captured));
    SnapshotCapture((uint64_t)(SafetyConfigSource_Capture(&captured)));
    SnapshotCapture((uint64_t)(memcmp(&captured, &g_test_zero_source, sizeof(captured))));
    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    SnapshotCapture((uint64_t)(SafetyConfigSnapshot_Capture(&snapshot)));
    SnapshotCapture((uint64_t)(memcmp(&snapshot, &g_test_zero_snapshot, sizeof(snapshot))));
    return;
}


SnapshotObservation VcastConfig_CompleteSourceLifecycle(void)
{
    (void)memset(&g_observation, 0, sizeof(g_observation));
    TestSafetyConfig_CompleteSourceLifecycle();
    return g_observation;
}


static void TestSafetyInput_ValidBuild(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot snapshot = {0};

    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    SnapshotCapture((uint64_t)(snapshot.sensor_sample_time_ms));
    SnapshotCapture((uint64_t)(snapshot.sensor_effective_age_ms));
    SnapshotCapture((uint64_t)(snapshot.position_age_ms));
    SnapshotCapture((uint64_t)(snapshot.motion_age_ms));
    SnapshotCapture((uint64_t)(snapshot.frequency_unit_contract_id));
    SnapshotCapture((uint64_t)(snapshot.position_raw_count));
    SnapshotCapture((uint64_t)(snapshot.struct_size));
    SnapshotCapture((uint64_t)(snapshot.content_crc32c));
    SnapshotCapture((uint64_t)(snapshot.content_crc32c_inverse));
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_IsValid(&snapshot)));
    return;
}


SnapshotObservation VcastInput_ValidBuild(void)
{
    (void)memset(&g_observation, 0, sizeof(g_observation));
    TestSafetyInput_ValidBuild();
    return g_observation;
}


static void TestSafetyInput_InvalidArgumentAndClear(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot snapshot = {0};
    const uint8_t *bytes = (const uint8_t *)&snapshot;
    size_t index;

    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(NULL, &snapshot)));
    for (index = 0U; index < sizeof(snapshot); index++) {
        SnapshotCapture((uint64_t)(bytes[index]));
    }
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, NULL)));

    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    assembly.sensor.quality_ok = 0U;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    for (index = 0U; index < sizeof(snapshot); index++) {
        SnapshotCapture((uint64_t)(bytes[index]));
    }
    return;
}


SnapshotObservation VcastInput_InvalidArgumentAndClear(void)
{
    (void)memset(&g_observation, 0, sizeof(g_observation));
    TestSafetyInput_InvalidArgumentAndClear();
    return g_observation;
}


static void TestSafetyInput_BuildOverlapGate(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputAssembly assembly_before;
    SafetyInputSnapshot snapshot = {0};
    TestSafetyInputAdjacentArena adjacent;
    TestSafetyInputReverseAdjacentArena reverse_adjacent;
    TestSafetyInputOverlapArena arena;
    TestSafetyInputOverlapArena arena_before;

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(&arena.assembly, &assembly, sizeof(assembly));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build( &arena.assembly, &arena.snapshot)));
    SnapshotCapture((uint64_t)(memcmp(&arena, &arena_before, sizeof(arena))));

    (void)memset(&arena, 0x5A, sizeof(arena));
    (void)memcpy(&arena.assembly, &assembly, sizeof(assembly));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build( &arena.assembly, &arena.shifted_snapshot.value)));
    SnapshotCapture((uint64_t)(memcmp(&arena, &arena_before, sizeof(arena))));

    (void)memset(&arena, 0x3C, sizeof(arena));
    (void)memcpy(
        &arena.shifted_assembly.value, &assembly, sizeof(assembly));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build( &arena.shifted_assembly.value, &arena.snapshot)));
    SnapshotCapture((uint64_t)(memcmp(&arena, &arena_before, sizeof(arena))));

    (void)memset(&arena, 0xC3, sizeof(arena));
    (void)memcpy(&arena.assembly, &assembly, sizeof(assembly));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build( &arena.assembly, &arena.tail_shifted_snapshot.value)));
    SnapshotCapture((uint64_t)(memcmp(&arena, &arena_before, sizeof(arena))));

    (void)memset(&arena, 0x3C, sizeof(arena));
    (void)memcpy(
        &arena.tail_shifted_assembly.value,
        &assembly,
        sizeof(assembly));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build( &arena.tail_shifted_assembly.value, &arena.snapshot)));
    SnapshotCapture((uint64_t)(memcmp(&arena, &arena_before, sizeof(arena))));

    adjacent.assembly = assembly;
    (void)memset(&adjacent.snapshot, 0xA5, sizeof(adjacent.snapshot));
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build( &adjacent.assembly, &adjacent.snapshot)));
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_IsValid(&adjacent.snapshot)));

    reverse_adjacent.assembly = assembly;
    (void)memset(
        &reverse_adjacent.snapshot,
        0xA5,
        sizeof(reverse_adjacent.snapshot));
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build( &reverse_adjacent.assembly, &reverse_adjacent.snapshot)));
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_IsValid(&reverse_adjacent.snapshot)));

    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(NULL, &snapshot)));
    SnapshotCapture((uint64_t)(snapshot.schema_version));

    (void)memcpy(&assembly_before, &assembly, sizeof(assembly));
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, NULL)));
    SnapshotCapture((uint64_t)(memcmp( &assembly, &assembly_before, sizeof(assembly))));
    return;
}


SnapshotObservation VcastInput_BuildOverlapGate(void)
{
    (void)memset(&g_observation, 0, sizeof(g_observation));
    TestSafetyInput_BuildOverlapGate();
    return g_observation;
}


static void TestSafetyInput_IdentityGate(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot snapshot = {0};

    assembly.sensor.time_domain_id++;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    assembly = SafetyTest_MakeInputAssembly();
    assembly.position.capture_epoch_id++;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    assembly = SafetyTest_MakeInputAssembly();
    assembly.motion.boot_incarnation_id++;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    assembly = SafetyTest_MakeInputAssembly();
    assembly.context.config_generation = UINT32_MAX;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    assembly = SafetyTest_MakeInputAssembly();
    assembly.context.safety_session_epoch_id = UINT64_MAX;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    return;
}


SnapshotObservation VcastInput_IdentityGate(void)
{
    (void)memset(&g_observation, 0, sizeof(g_observation));
    TestSafetyInput_IdentityGate();
    return g_observation;
}


static void TestSafetyInput_GenerationGate(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot snapshot = {0};

    assembly.sensor.generation_after++;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    assembly = SafetyTest_MakeInputAssembly();
    assembly.position.generation_before = 0U;
    assembly.position.generation_after = 0U;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    assembly = SafetyTest_MakeInputAssembly();
    assembly.sensor.generation_before = UINT32_MAX - 1U;
    assembly.sensor.generation_after = UINT32_MAX - 1U;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    assembly = SafetyTest_MakeInputAssembly();
    assembly.motion.generation_before = UINT32_MAX;
    assembly.motion.generation_after = UINT32_MAX;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    assembly = SafetyTest_MakeInputAssembly();
    assembly.sensor.sample_counter = UINT32_MAX - 1U;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    return;
}


SnapshotObservation VcastInput_GenerationGate(void)
{
    (void)memset(&g_observation, 0, sizeof(g_observation));
    TestSafetyInput_GenerationGate();
    return g_observation;
}


static void TestSafetyInput_ValueGate(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot snapshot = {0};

    assembly.sensor.frequency_unit_contract_id++;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    assembly = SafetyTest_MakeInputAssembly();
    assembly.sensor.value_receipt_tag = 0U;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    assembly = SafetyTest_MakeInputAssembly();
    assembly.position.position_raw_count = 10001;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    assembly = SafetyTest_MakeInputAssembly();
    assembly.motion.actual_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_UP;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    assembly.motion.actual_speed_x100 = 201U;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    assembly.motion.actual_speed_x100 = 200U;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    return;
}


SnapshotObservation VcastInput_ValueGate(void)
{
    (void)memset(&g_observation, 0, sizeof(g_observation));
    TestSafetyInput_ValueGate();
    return g_observation;
}


static void TestSafetyInput_TimeGate(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot snapshot = {0};

    assembly.sensor.data_age_ms = 1001U;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    assembly = SafetyTest_MakeInputAssembly();
    assembly.sensor.rx_complete_time_ms = 999U;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    assembly = SafetyTest_MakeInputAssembly();
    assembly.context.assembled_at_ms = 1001U;
    assembly.motion.capture_time_ms = 1002U;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    return;
}


SnapshotObservation VcastInput_TimeGate(void)
{
    (void)memset(&g_observation, 0, sizeof(g_observation));
    TestSafetyInput_TimeGate();
    return g_observation;
}


static void TestSafetyInput_AgeGate(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot snapshot = {0};

    assembly.context.sensor_input_max_age_ms = 110U;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    assembly.context.sensor_input_max_age_ms = 109U;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    assembly = SafetyTest_MakeInputAssembly();
    assembly.context.position_max_age_ms = 104U;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    assembly = SafetyTest_MakeInputAssembly();
    assembly.context.motion_max_age_ms = 97U;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    return;
}


SnapshotObservation VcastInput_AgeGate(void)
{
    (void)memset(&g_observation, 0, sizeof(g_observation));
    TestSafetyInput_AgeGate();
    return g_observation;
}


static void TestSafetyInput_AllPairSkewGate(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot snapshot = {0};

    assembly.context.max_input_skew_ms = 4U;
    assembly.context.assembled_at_ms = UINT64_C(1090);
    assembly.motion.capture_time_ms = 992U;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));

    assembly = SafetyTest_MakeInputAssembly();
    assembly.context.max_input_skew_ms = 11U;
    assembly.position.capture_time_ms = 991U;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));

    assembly = SafetyTest_MakeInputAssembly();
    assembly.context.max_input_skew_ms = 6U;
    assembly.sensor.data_age_ms = 1U;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    return;
}


SnapshotObservation VcastInput_AllPairSkewGate(void)
{
    (void)memset(&g_observation, 0, sizeof(g_observation));
    TestSafetyInput_AllPairSkewGate();
    return g_observation;
}


static void TestSafetyInput_PostStopBarrier(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot snapshot = {0};

    assembly.context.post_stop.required = 1U;
    assembly.context.post_stop.counter_present = 1U;
    assembly.context.post_stop.barrier_sample_counter = 40U;
    assembly.context.post_stop.stop_receipt_tag = 106U;
    assembly.context.post_stop.stop_confirmed_at_ms = UINT64_C(980);
    assembly.context.post_stop.input_deadline_ms = UINT64_C(1101);
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));

    assembly.context.post_stop.barrier_sample_counter = 41U;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    assembly = SafetyTest_MakeInputAssembly();
    assembly.context.post_stop.required = 1U;
    assembly.context.post_stop.counter_present = 0U;
    assembly.context.post_stop.barrier_sample_counter = 0U;
    assembly.context.post_stop.stop_receipt_tag = 106U;
    assembly.context.post_stop.stop_confirmed_at_ms = UINT64_C(980);
    assembly.context.post_stop.input_deadline_ms = UINT64_C(1101);
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));

    assembly.context.post_stop.barrier_sample_counter = 1U;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    assembly = SafetyTest_MakeInputAssembly();
    assembly.context.post_stop.required = 1U;
    assembly.context.post_stop.stop_receipt_tag = 106U;
    assembly.context.post_stop.stop_confirmed_at_ms = UINT64_C(990);
    assembly.context.post_stop.input_deadline_ms = UINT64_C(1101);
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    assembly.context.post_stop.stop_confirmed_at_ms = UINT64_C(980);
    assembly.context.post_stop.input_deadline_ms = UINT64_C(1100);
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    return;
}


SnapshotObservation VcastInput_PostStopBarrier(void)
{
    (void)memset(&g_observation, 0, sizeof(g_observation));
    TestSafetyInput_PostStopBarrier();
    return g_observation;
}


static void TestSafetyInput_CanonicalAndIntegrity(void)
{
    SafetyInputAssembly assembly = SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot snapshot = {0};

    assembly.context.post_stop.stop_receipt_tag = 1U;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    assembly = SafetyTest_MakeInputAssembly();
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    snapshot.position_raw_count++;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_IsValid(&snapshot)));
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &snapshot)));
    snapshot.content_crc32c_inverse ^= 1UL;
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_IsValid(&snapshot)));
    SnapshotCapture((uint64_t)(SafetyInputSnapshot_IsValid(NULL)));
    return;
}


SnapshotObservation VcastInput_CanonicalAndIntegrity(void)
{
    (void)memset(&g_observation, 0, sizeof(g_observation));
    TestSafetyInput_CanonicalAndIntegrity();
    return g_observation;
}

