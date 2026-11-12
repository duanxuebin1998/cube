#include "projection_observer.h"
#include <string.h>
#include <stddef.h>
#include <stdbool.h>

static LegacyObservation g_capture;
static void CaptureValue(uint64_t value)
{
    if (g_capture.count < LEGACY_OBSERVATION_CAPACITY) {
        g_capture.values[g_capture.count] = value;
    } else {
        g_capture.overflow = 1U;
    }
    g_capture.count++;
}

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#include <string.h>

#include "safety_sensor_input_source_candidate.h"



#define TEST_REQUIRED_STATUS \
    (SENSOR_SAFE_STATUS_SNAPSHOT_COHERENT | \
     SENSOR_SAFE_STATUS_DATA_VALID | \
     SENSOR_SAFE_STATUS_MODE_MATCH | \
     SENSOR_SAFE_STATUS_STREAM_ACTIVE | \
     SENSOR_SAFE_STATUS_CONFIG_MATCH | \
     SENSOR_SAFE_STATUS_SELF_TEST_OK | \
     SENSOR_SAFE_STATUS_MEASURE_STABLE)

typedef struct {
    uint64_t prefix;
    SafetyInputSensorSource value;
} TestSafetySensorInputShiftedSource;

typedef struct {
    uint64_t prefix;
    SafetySensorInputSourceCandidateObservation value;
} TestSafetySensorInputShiftedObservation;


typedef union {
    SafetySensorInputSourceCandidateObservation observation;
    SafetyInputSensorSource source;
    TestSafetySensorInputShiftedSource shifted_source;
    TestSafetySensorInputShiftedObservation shifted_observation;
} TestSafetySensorInputOverlapArena;


typedef union {
    SafetySensorSourceObservation observation;
    SafetyInputSensorSource source;
} TestSafetySensorProductInputOverlapArena;

typedef struct {
    SafetySensorInputSourceCandidateObservation observation;
    SafetyInputSensorSource source;
} TestSafetySensorInputAdjacentArena;

typedef struct {
    SafetyInputSensorSource source;
    SafetySensorInputSourceCandidateObservation observation;
} TestSafetySensorInputReverseAdjacentArena;

_Static_assert(offsetof(TestSafetySensorInputShiftedSource, value) == 8UL,
               "shifted source offset changed");
_Static_assert(offsetof(TestSafetySensorInputShiftedObservation, value) == 8UL,
               "shifted observation offset changed");
_Static_assert(offsetof(TestSafetySensorInputShiftedSource, value) <
                   sizeof(SafetySensorInputSourceCandidateObservation),
               "shifted source must overlap observation");
_Static_assert(offsetof(TestSafetySensorInputShiftedObservation, value) <
                   sizeof(SafetyInputSensorSource),
               "shifted observation must overlap source");
_Static_assert(offsetof(TestSafetySensorInputAdjacentArena, source) ==
                   sizeof(SafetySensorInputSourceCandidateObservation),
               "observation and source must be adjacent");
_Static_assert(offsetof(TestSafetySensorInputReverseAdjacentArena,
                        observation) == sizeof(SafetyInputSensorSource),
               "source and observation must be reverse adjacent");



static SensorSafeDm4Payload TestSafetySensorInput_MakePayload(void)
{
    SensorSafeDm4Payload payload;

    (void)memset(&payload, 0, sizeof(payload));
    payload.field_valid_mask = SENSOR_SAFE_DM4_LEVEL_REQUIRED_MASK;
    payload.signal_quality = 0U;
    payload.software_version_x100 = 101U;
    payload.storage_version_x100 = 202U;
    
    payload.dm4_status_raw = UINT32_C(0x00000099);
    payload.magnetic_zero_mv = -123;
    payload.level_frequency_hz_x1000 = 5200000U;
    payload.water_capacitance_pf_x1000 = 33000U;
    payload.temperature_c_x100 = 2350;
    payload.supply_voltage_mv = 24000U;
    payload.angle_x_deg_x100 = -100;
    payload.angle_y_deg_x100 = 200;
    return payload;
}
static SafetySensorInputSourceCandidateObservation
TestSafetySensorInput_MakeValidObservation(void)
{
    SafetySensorInputSourceCandidateObservation observation;
    SensorSafeDm4Payload payload = TestSafetySensorInput_MakePayload();
    SensorSafeResult encode_result;
    size_t fixture_byte;

    (void)memset(&observation, 0, sizeof(observation));
    observation.snapshot.profile_key.sensor_type =
        SENSOR_SAFE_DM4_SENSOR_TYPE;
    observation.snapshot.profile_key.profile_id =
        SENSOR_SAFE_DM4_PROFILE_ID;
    observation.snapshot.profile_key.profile_version =
        SENSOR_SAFE_DM4_PROFILE_VERSION;
    observation.snapshot.profile_key.safety_function_id =
        SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER;
    observation.snapshot.session_id = UINT64_C(0x0102030405060708);
    observation.snapshot.rx_sof_time_ms = UINT64_C(1000);
    observation.snapshot.rx_complete_time_ms = UINT64_C(1005);
    observation.snapshot.expire_time_ms = UINT64_C(1500);
    observation.snapshot.stream_seq = 7U;
    observation.snapshot.sample_counter = 41U;
    observation.snapshot.profile_config_crc32 = UINT32_C(0x12345678);
    observation.snapshot.safety_param_crc32 = UINT32_C(0x89ABCDEF);
    observation.snapshot.effective_age_ms = 110U;
    observation.snapshot.data_age_ms = 10U;
    observation.snapshot.safety_status = TEST_REQUIRED_STATUS;
    observation.snapshot.safety_diag = 0U;
    observation.snapshot.source_address = 0x11U;
    observation.snapshot.profile_payload_len = SENSOR_SAFE_DM4_PAYLOAD_LEN;
    observation.snapshot.generation = 11U;

    encode_result = SensorSafeProfileDm4_EncodePayload(
        &payload,
        observation.snapshot.profile_payload);
    CaptureValue((uint64_t)encode_result);
    for (fixture_byte = 0U; fixture_byte < 44U; fixture_byte++) {
        CaptureValue((uint64_t)observation.snapshot.profile_payload[fixture_byte]);
    }
    if (encode_result != SENSOR_SAFE_OK) {
        (void)memset(&observation, 0, sizeof(observation));
        return observation;
    }

    observation.receipt.monitor_result = SENSOR_SAFE_OK;
    observation.receipt.quality_verdict =
        SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_QUALITY_ACCEPTED;
    observation.receipt.boot_incarnation_id =
        UINT64_C(0x1122334455667788);
    observation.receipt.safety_session_epoch_id =
        UINT64_C(0x1020304050607080);
    observation.receipt.expected_session_id =
        observation.snapshot.session_id;
    observation.receipt.observed_at_ms = UINT64_C(1100);
    observation.receipt.time_domain_id = 3U;
    observation.receipt.generation_before = observation.snapshot.generation;
    observation.receipt.generation_after = observation.snapshot.generation;
    observation.receipt.value_receipt_tag = 101U;
    observation.receipt.expected_profile_config_crc32 =
        observation.snapshot.profile_config_crc32;
    observation.receipt.expected_safety_param_crc32 =
        observation.snapshot.safety_param_crc32;
    observation.receipt.expected_profile_key =
        observation.snapshot.profile_key;
    observation.receipt.expected_source_address =
        observation.snapshot.source_address;
    return observation;
}
static SafetySensorSourceObservation
TestSafetySensorInput_MakeProductObservation(
    const SafetySensorInputSourceCandidateObservation *candidate_observation)
{
    SafetySensorSourceObservation observation;

    (void)memset(&observation, 0, sizeof(observation));
    (void)memcpy(&observation.snapshot,
                 &candidate_observation->snapshot,
                 sizeof(observation.snapshot));
    observation.receipt.monitor_result =
        candidate_observation->receipt.monitor_result;
    observation.receipt.quality_verdict =
        SAFETY_SENSOR_SOURCE_QUALITY_ACCEPTED;
    observation.receipt.boot_incarnation_id =
        candidate_observation->receipt.boot_incarnation_id;
    observation.receipt.safety_session_epoch_id =
        candidate_observation->receipt.safety_session_epoch_id;
    observation.receipt.expected_session_id =
        candidate_observation->receipt.expected_session_id;
    observation.receipt.observed_at_ms =
        candidate_observation->receipt.observed_at_ms;
    observation.receipt.time_domain_id =
        candidate_observation->receipt.time_domain_id;
    observation.receipt.generation_before =
        candidate_observation->receipt.generation_before;
    observation.receipt.generation_after =
        candidate_observation->receipt.generation_after;
    observation.receipt.value_receipt_tag =
        candidate_observation->receipt.value_receipt_tag;
    observation.receipt.expected_profile_config_crc32 =
        candidate_observation->receipt.expected_profile_config_crc32;
    observation.receipt.expected_safety_param_crc32 =
        candidate_observation->receipt.expected_safety_param_crc32;
    (void)memcpy(&observation.receipt.expected_profile_key,
                 &candidate_observation->receipt.expected_profile_key,
                 sizeof(observation.receipt.expected_profile_key));
    observation.receipt.expected_source_address =
        candidate_observation->receipt.expected_source_address;
    return observation;
}
static void ObserveSensorFailure(const SafetySensorInputSourceCandidateObservation *observation, SafetySensorInputSourceCandidateResult expected_result)
{
    SafetyInputSensorSource source;
    SafetyInputSensorSource zero_source;
    SafetySensorInputSourceCandidateResult result;
    (void)memset(&source, 0xA5, sizeof(source));
    (void)memset(&zero_source, 0, sizeof(zero_source));
    result = SafetySensorInputSourceCandidate_Project(observation, &source);
    CaptureValue((uint64_t)result);
    CaptureValue((uint64_t)expected_result);
    CaptureValue((uint64_t)memcmp(&source, &zero_source, sizeof(source)));
}


#include <stddef.h>
#include <stdint.h>

#include <string.h>

#include "safety_position_input_source_candidate.h"



typedef struct {
    uint64_t prefix;
    SafetyInputPositionSource value;
} TestSafetyPositionInputShiftedSource;

typedef struct {
    uint64_t prefix;
    SafetyPositionInputSourceCandidateObservation value;
} TestSafetyPositionInputShiftedObservation;


typedef union {
    SafetyPositionInputSourceCandidateObservation observation;
    SafetyInputPositionSource source;
    TestSafetyPositionInputShiftedSource shifted_source;
    TestSafetyPositionInputShiftedObservation shifted_observation;
} TestSafetyPositionInputOverlapArena;


typedef union {
    SafetyPositionSourceObservation observation;
    SafetyInputPositionSource source;
} TestSafetyPositionProductInputOverlapArena;

typedef struct {
    SafetyPositionInputSourceCandidateObservation observation;
    SafetyInputPositionSource source;
} TestSafetyPositionInputAdjacentArena;

typedef struct {
    SafetyInputPositionSource source;
    SafetyPositionInputSourceCandidateObservation observation;
} TestSafetyPositionInputReverseAdjacentArena;

_Static_assert(offsetof(TestSafetyPositionInputShiftedSource, value) == 8UL,
               "shifted source offset changed");
_Static_assert(offsetof(TestSafetyPositionInputShiftedObservation, value) ==
                   8UL,
               "shifted observation offset changed");
_Static_assert(offsetof(TestSafetyPositionInputShiftedSource, value) <
                   sizeof(SafetyPositionInputSourceCandidateObservation),
               "shifted source must overlap observation");
_Static_assert(offsetof(TestSafetyPositionInputShiftedObservation, value) <
                   sizeof(SafetyInputPositionSource),
               "shifted observation must overlap source");
_Static_assert(offsetof(TestSafetyPositionInputAdjacentArena, source) ==
                   sizeof(SafetyPositionInputSourceCandidateObservation),
               "observation and source must be adjacent");
_Static_assert(offsetof(TestSafetyPositionInputReverseAdjacentArena,
                        observation) == sizeof(SafetyInputPositionSource),
               "source and observation must be reverse adjacent");



static SafetyPositionInputSourceCandidateObservation
TestSafetyPositionInput_MakeValidObservation(void)
{
    SafetyPositionInputSourceCandidateObservation observation;

    (void)memset(&observation, 0, sizeof(observation));
    observation.boot_incarnation_id = UINT64_C(0x1122334455667788);
    observation.safety_session_epoch_id =
        UINT64_C(0x1020304050607080);
    observation.actual_position_source_identity =
        UINT64_C(0x2233445566778899);
    observation.expected_position_source_identity =
        observation.actual_position_source_identity;
    observation.capture_time_ms = UINT64_C(1000);
    observation.observed_at_ms = UINT64_C(1010);
    observation.expire_time_ms = UINT64_C(1011);
    observation.validity =
        SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_VALIDITY_ACCEPTED;
    observation.time_domain_id = 3U;
    observation.generation_before = 11U;
    observation.generation_after = 11U;
    observation.value_receipt_tag = 101U;
    observation.position_raw_count = -123;
    return observation;
}
static void ObservePositionFailure(const SafetyPositionInputSourceCandidateObservation *observation, SafetyPositionInputSourceCandidateResult expected_result)
{
    SafetyInputPositionSource source;
    SafetyInputPositionSource zero_source;
    SafetyPositionInputSourceCandidateResult result;
    (void)memset(&source, 0xA5, sizeof(source));
    (void)memset(&zero_source, 0, sizeof(zero_source));
    result = SafetyPositionInputSourceCandidate_Project(observation, &source);
    CaptureValue((uint64_t)result);
    CaptureValue((uint64_t)expected_result);
    CaptureValue((uint64_t)memcmp(&source, &zero_source, sizeof(source)));
}


#include <stddef.h>
#include <stdint.h>

#include <string.h>

#include "safety_motion_input_source_candidate.h"



typedef struct {
    uint64_t prefix;
    SafetyInputMotionSource value;
} TestSafetyMotionInputShiftedSource;

typedef struct {
    uint64_t prefix;
    SafetyMotionInputSourceCandidateObservation value;
} TestSafetyMotionInputShiftedObservation;


typedef union {
    SafetyMotionInputSourceCandidateObservation observation;
    SafetyInputMotionSource source;
    TestSafetyMotionInputShiftedSource shifted_source;
    TestSafetyMotionInputShiftedObservation shifted_observation;
} TestSafetyMotionInputOverlapArena;


typedef union {
    SafetyMotionSourceObservation observation;
    SafetyInputMotionSource source;
} TestSafetyMotionProductInputOverlapArena;

typedef struct {
    SafetyMotionInputSourceCandidateObservation observation;
    SafetyInputMotionSource source;
} TestSafetyMotionInputAdjacentArena;

typedef struct {
    SafetyInputMotionSource source;
    SafetyMotionInputSourceCandidateObservation observation;
} TestSafetyMotionInputReverseAdjacentArena;

_Static_assert(offsetof(TestSafetyMotionInputShiftedSource, value) == 8UL,
               "shifted source offset changed");
_Static_assert(offsetof(TestSafetyMotionInputShiftedObservation, value) == 8UL,
               "shifted observation offset changed");
_Static_assert(offsetof(TestSafetyMotionInputShiftedSource, value) <
                   sizeof(SafetyMotionInputSourceCandidateObservation),
               "shifted source must overlap observation");
_Static_assert(offsetof(TestSafetyMotionInputShiftedObservation, value) <
                   sizeof(SafetyInputMotionSource),
               "shifted observation must overlap source");
_Static_assert(offsetof(TestSafetyMotionInputAdjacentArena, source) ==
                   sizeof(SafetyMotionInputSourceCandidateObservation),
               "observation and source must be adjacent");
_Static_assert(offsetof(TestSafetyMotionInputReverseAdjacentArena,
                        observation) == sizeof(SafetyInputMotionSource),
               "source and observation must be reverse adjacent");



static SafetyMotionInputSourceCandidateObservation
TestSafetyMotionInput_MakeValidObservation(void)
{
    SafetyMotionInputSourceCandidateObservation observation;

    (void)memset(&observation, 0, sizeof(observation));
    observation.boot_incarnation_id = UINT64_C(0x1122334455667788);
    observation.safety_session_epoch_id = UINT64_C(0x1020304050607080);
    observation.actual_motion_source_identity =
        UINT64_C(0x3132333435363738);
    observation.expected_motion_source_identity =
        observation.actual_motion_source_identity;
    observation.capture_time_ms = UINT64_C(1000);
    observation.observed_at_ms = UINT64_C(1010);
    observation.expire_time_ms = UINT64_C(1020);
    observation.time_domain_id = 3U;
    observation.generation_before = 11U;
    observation.generation_after = 11U;
    observation.fact_receipt_tag = 101U;
    observation.accepted_action_receipt_tag = 102U;
    observation.applied_action_receipt_tag = 103U;
    observation.expected_accepted_action_receipt_tag = 102U;
    observation.expected_applied_action_receipt_tag = 103U;
    observation.validity =
        SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_VALIDITY_ACCEPTED;
    observation.actual_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_UP;
    observation.actual_speed_x100 = 250U;
    observation.reserved0 = 0U;
    return observation;
}
static void ObserveMotionFailure(const SafetyMotionInputSourceCandidateObservation *observation, SafetyMotionInputSourceCandidateResult expected_result)
{
    SafetyInputMotionSource source;
    SafetyInputMotionSource zero_source;
    SafetyMotionInputSourceCandidateResult result;
    (void)memset(&source, 0xA5, sizeof(source));
    (void)memset(&zero_source, 0, sizeof(zero_source));
    result = SafetyMotionInputSourceCandidate_Project(observation, &source);
    CaptureValue((uint64_t)result);
    CaptureValue((uint64_t)expected_result);
    CaptureValue((uint64_t)memcmp(&source, &zero_source, sizeof(source)));
}

static void TestSafetySensorInput_ProductProjection(void)
{
    SafetySensorInputSourceCandidateObservation candidate_observation =
        TestSafetySensorInput_MakeValidObservation();
    SafetySensorSourceObservation observation =
        TestSafetySensorInput_MakeProductObservation(&candidate_observation);
    SafetyInputSensorSource source = {0};
    SafetyInputSensorSource zero_source = {0};
    TestSafetySensorProductInputOverlapArena overlap_arena;
    TestSafetySensorProductInputOverlapArena overlap_before;

    (void)memset(&source, 0xA5, sizeof(source));
    CaptureValue((uint64_t)(SafetySensorSource_Project(&observation, &source)));
    CaptureValue((uint64_t)(source.sample_counter));
    CaptureValue((uint64_t)(observation.snapshot.sample_counter));
    CaptureValue((uint64_t)(source.frequency_hz_x1000));
    CaptureValue((uint64_t)(source.quality_ok));

    (void)memset(&zero_source, 0, sizeof(zero_source));
    observation.receipt.generation_after++;
    (void)memset(&source, 0xA5, sizeof(source));
    CaptureValue((uint64_t)(SafetySensorSource_Project(&observation, &source)));
    CaptureValue((uint64_t)(memcmp(&source, &zero_source, sizeof(source))));

    (void)memset(&source, 0xA5, sizeof(source));
    CaptureValue((uint64_t)(SafetySensorSource_Project(NULL, &source)));
    CaptureValue((uint64_t)(memcmp(&source, &zero_source, sizeof(source))));

    (void)memset(&overlap_arena, 0xA5, sizeof(overlap_arena));
    (void)memcpy(&overlap_before, &overlap_arena, sizeof(overlap_before));
    CaptureValue((uint64_t)(SafetySensorSource_Project( &overlap_arena.observation, &overlap_arena.source)));
    CaptureValue((uint64_t)(memcmp( &overlap_arena, &overlap_before, sizeof(overlap_arena))));
    return;
}
LegacyObservation VcastProjection_SensorInput_ProductProjection(void)
{
    (void)memset(&g_capture, 0, sizeof(g_capture));
    TestSafetySensorInput_ProductProjection();
    return g_capture;
}

static void TestSafetySensorInput_PositiveProjection(void)
{
    SafetySensorInputSourceCandidateObservation observation =
        TestSafetySensorInput_MakeValidObservation();
    SafetyInputSensorSource source = {0};

    (void)memset(&source, 0xA5, sizeof(source));
    CaptureValue((uint64_t)(SafetySensorInputSourceCandidate_Project( &observation, &source)));
    CaptureValue((uint64_t)(source.boot_incarnation_id));
    CaptureValue((uint64_t)(observation.receipt.boot_incarnation_id));
    CaptureValue((uint64_t)(source.capture_epoch_id));
    CaptureValue((uint64_t)(observation.receipt.safety_session_epoch_id));
    CaptureValue((uint64_t)(source.time_domain_id));
    CaptureValue((uint64_t)(observation.receipt.time_domain_id));
    CaptureValue((uint64_t)(source.generation_before));
    CaptureValue((uint64_t)(observation.receipt.generation_before));
    CaptureValue((uint64_t)(source.generation_after));
    CaptureValue((uint64_t)(observation.receipt.generation_after));
    CaptureValue((uint64_t)(source.value_receipt_tag));
    CaptureValue((uint64_t)(observation.receipt.value_receipt_tag));
    CaptureValue((uint64_t)(source.sample_counter));
    CaptureValue((uint64_t)(observation.snapshot.sample_counter));
    CaptureValue((uint64_t)(source.frequency_hz_x1000));
    CaptureValue((uint64_t)(source.frequency_unit_contract_id));
    CaptureValue((uint64_t)(source.data_age_ms));
    CaptureValue((uint64_t)(observation.snapshot.data_age_ms));
    CaptureValue((uint64_t)(source.rx_sof_time_ms));
    CaptureValue((uint64_t)(observation.snapshot.rx_sof_time_ms));
    CaptureValue((uint64_t)(source.rx_complete_time_ms));
    CaptureValue((uint64_t)(observation.snapshot.rx_complete_time_ms));
    CaptureValue((uint64_t)(source.quality_ok));

    
    observation.snapshot.profile_payload[SENSOR_SAFE_DM4_OFFSET_SIGNAL_QUALITY] =
        100U;
    CaptureValue((uint64_t)(SafetySensorInputSourceCandidate_Project( &observation, &source)));
    CaptureValue((uint64_t)(source.frequency_hz_x1000));
    return;
}
LegacyObservation VcastProjection_SensorInput_PositiveProjection(void)
{
    (void)memset(&g_capture, 0, sizeof(g_capture));
    TestSafetySensorInput_PositiveProjection();
    return g_capture;
}

static void TestSafetySensorInput_ArgumentAndOverlapGate(void)
{
    SafetySensorInputSourceCandidateObservation observation =
        TestSafetySensorInput_MakeValidObservation();
    TestSafetySensorInputOverlapArena arena;
    TestSafetySensorInputOverlapArena arena_before;
    TestSafetySensorInputAdjacentArena adjacent;
    TestSafetySensorInputReverseAdjacentArena reverse_adjacent;

    ObserveSensorFailure(NULL, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    CaptureValue((uint64_t)(SafetySensorInputSourceCandidate_Project( &observation, NULL)));

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(&arena.observation, &observation, sizeof(observation));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    CaptureValue((uint64_t)(SafetySensorInputSourceCandidate_Project( &arena.observation, &arena.source)));
    CaptureValue((uint64_t)(memcmp(&arena, &arena_before, sizeof(arena))));

    (void)memset(&arena, 0x5A, sizeof(arena));
    (void)memcpy(&arena.observation, &observation, sizeof(observation));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    CaptureValue((uint64_t)(SafetySensorInputSourceCandidate_Project( &arena.observation, &arena.shifted_source.value)));
    CaptureValue((uint64_t)(memcmp(&arena, &arena_before, sizeof(arena))));

    (void)memset(&arena, 0x3C, sizeof(arena));
    (void)memcpy(&arena.shifted_observation.value,
                 &observation,
                 sizeof(observation));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    CaptureValue((uint64_t)(SafetySensorInputSourceCandidate_Project( &arena.shifted_observation.value, &arena.source)));
    CaptureValue((uint64_t)(memcmp(&arena, &arena_before, sizeof(arena))));

    adjacent.observation = observation;
    (void)memset(&adjacent.source, 0xA5, sizeof(adjacent.source));
    CaptureValue((uint64_t)(SafetySensorInputSourceCandidate_Project( &adjacent.observation, &adjacent.source)));

    reverse_adjacent.observation = observation;
    (void)memset(&reverse_adjacent.source,
                 0xA5,
                 sizeof(reverse_adjacent.source));
    CaptureValue((uint64_t)(SafetySensorInputSourceCandidate_Project( &reverse_adjacent.observation, &reverse_adjacent.source)));
    return;
}
LegacyObservation VcastProjection_SensorInput_ArgumentAndOverlapGate(void)
{
    (void)memset(&g_capture, 0, sizeof(g_capture));
    TestSafetySensorInput_ArgumentAndOverlapGate();
    return g_capture;
}

static void TestSafetySensorInput_IdentityAndCrcGates(void)
{
    SafetySensorInputSourceCandidateObservation baseline =
        TestSafetySensorInput_MakeValidObservation();
    SafetySensorInputSourceCandidateObservation observation = {0};

    observation = baseline;
    observation.receipt.expected_profile_key.safety_function_id =
        SENSOR_SAFE_DM4_FUNCTION_DENSITY_VISCOSITY;
    observation.snapshot.profile_key = observation.receipt.expected_profile_key;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);

    observation = baseline;
    observation.receipt.expected_profile_key.sensor_type = 0x02U;
    observation.snapshot.profile_key = observation.receipt.expected_profile_key;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);
    observation = baseline;
    observation.receipt.expected_profile_key.profile_id = 0x02U;
    observation.snapshot.profile_key = observation.receipt.expected_profile_key;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);
    observation = baseline;
    observation.receipt.expected_profile_key.profile_version = 0x01U;
    observation.snapshot.profile_key = observation.receipt.expected_profile_key;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);

    observation = baseline;
    observation.snapshot.profile_key.safety_function_id =
        SENSOR_SAFE_DM4_FUNCTION_DENSITY_VISCOSITY;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);

    observation = baseline;
    observation.snapshot.profile_key.sensor_type = 0x02U;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);
    observation = baseline;
    observation.snapshot.profile_key.profile_id = 0x02U;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);
    observation = baseline;
    observation.snapshot.profile_key.profile_version = 0x01U;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);

    observation = baseline;
    observation.snapshot.source_address++;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);
    observation = baseline;
    observation.receipt.expected_source_address = SENSOR_SAFE_CPU2_ADDRESS;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);
    observation = baseline;
    observation.receipt.expected_source_address = 0xFFU;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);
    observation = baseline;
    observation.receipt.expected_source_address = 0U;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);
    observation = baseline;
    observation.snapshot.session_id++;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);
    observation = baseline;
    observation.receipt.expected_session_id = UINT64_C(0);
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);
    observation = baseline;
    observation.snapshot.profile_config_crc32 ^= 1U;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);
    observation = baseline;
    observation.snapshot.safety_param_crc32 ^= 1U;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);
    observation = baseline;
    observation.receipt.boot_incarnation_id = UINT64_MAX;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);
    observation = baseline;
    observation.receipt.safety_session_epoch_id = UINT64_C(0);
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);
    observation = baseline;
    observation.receipt.time_domain_id = UINT32_MAX;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);
    return;
}
LegacyObservation VcastProjection_SensorInput_IdentityAndCrcGates(void)
{
    (void)memset(&g_capture, 0, sizeof(g_capture));
    TestSafetySensorInput_IdentityAndCrcGates();
    return g_capture;
}

static void TestSafetySensorInput_PayloadGates(void)
{
    SafetySensorInputSourceCandidateObservation baseline =
        TestSafetySensorInput_MakeValidObservation();
    SafetySensorInputSourceCandidateObservation observation = {0};
    SensorSafeDm4Payload payload = {0};

    observation = baseline;
    observation.snapshot.profile_payload[SENSOR_SAFE_DM4_OFFSET_FIELD_VALID_MASK] &=
        (uint8_t)(~(uint8_t)(1U << 4U));
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_PAYLOAD_INVALID);

    observation = baseline;
    payload = TestSafetySensorInput_MakePayload();
    payload.level_frequency_hz_x1000 = 0U;
    CaptureValue((uint64_t)(SensorSafeProfileDm4_EncodePayload( &payload, observation.snapshot.profile_payload)));
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_PAYLOAD_INVALID);

    observation = baseline;
    payload = TestSafetySensorInput_MakePayload();
    payload.level_frequency_hz_x1000 = UINT32_MAX;
    CaptureValue((uint64_t)(SensorSafeProfileDm4_EncodePayload( &payload, observation.snapshot.profile_payload)));
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_PAYLOAD_INVALID);

    observation = baseline;
    observation.snapshot.profile_payload_len--;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID);
    observation = baseline;
    observation.snapshot.profile_payload[SENSOR_SAFE_DM4_OFFSET_RESERVED0] = 1U;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_PAYLOAD_INVALID);
    observation = baseline;
    observation.snapshot.profile_payload[SENSOR_SAFE_DM4_OFFSET_SIGNAL_QUALITY] =
        101U;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_PAYLOAD_INVALID);
    observation = baseline;
    observation.snapshot.profile_payload[SENSOR_SAFE_DM4_PAYLOAD_LEN] = 1U;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID);
    return;
}
LegacyObservation VcastProjection_SensorInput_PayloadGates(void)
{
    (void)memset(&g_capture, 0, sizeof(g_capture));
    TestSafetySensorInput_PayloadGates();
    return g_capture;
}

static void TestSafetySensorInput_CounterAndGenerationGates(void)
{
    SafetySensorInputSourceCandidateObservation baseline =
        TestSafetySensorInput_MakeValidObservation();
    SafetySensorInputSourceCandidateObservation observation = {0};
    SafetyInputSensorSource source = {0};

    observation = baseline;
    observation.snapshot.stream_seq = SENSOR_SAFE_RUNTIME_SEQUENCE_INVALID;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID);
    observation = baseline;
    observation.snapshot.stream_seq = SENSOR_SAFE_RUNTIME_SEQUENCE_TERMINAL;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID);
    observation = baseline;
    observation.snapshot.sample_counter = 0U;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID);
    observation = baseline;
    observation.snapshot.sample_counter =
        SENSOR_SAFE_RUNTIME_SEQUENCE_TERMINAL;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID);
    observation = baseline;
    observation.receipt.generation_before = 0U;
    observation.receipt.generation_after = 0U;
    observation.snapshot.generation = 0U;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID);
    observation = baseline;
    observation.receipt.generation_after++;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID);
    observation = baseline;
    observation.snapshot.generation++;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID);
    observation = baseline;
    observation.receipt.generation_before =
        SENSOR_SAFE_MONITOR_GENERATION_TERMINAL;
    observation.receipt.generation_after =
        SENSOR_SAFE_MONITOR_GENERATION_TERMINAL;
    observation.snapshot.generation =
        SENSOR_SAFE_MONITOR_GENERATION_TERMINAL;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID);
    observation = baseline;
    observation.receipt.generation_before = UINT32_MAX;
    observation.receipt.generation_after = UINT32_MAX;
    observation.snapshot.generation = UINT32_MAX;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID);

    observation = baseline;
    observation.snapshot.stream_seq =
        SENSOR_SAFE_RUNTIME_SEQUENCE_MAX_NORMAL;
    observation.snapshot.sample_counter =
        SENSOR_SAFE_RUNTIME_SEQUENCE_MAX_NORMAL;
    observation.receipt.generation_before =
        SENSOR_SAFE_MONITOR_GENERATION_MAX_NORMAL;
    observation.receipt.generation_after =
        SENSOR_SAFE_MONITOR_GENERATION_MAX_NORMAL;
    observation.snapshot.generation =
        SENSOR_SAFE_MONITOR_GENERATION_MAX_NORMAL;
    CaptureValue((uint64_t)(SafetySensorInputSourceCandidate_Project( &observation, &source)));
    return;
}
LegacyObservation VcastProjection_SensorInput_CounterAndGenerationGates(void)
{
    (void)memset(&g_capture, 0, sizeof(g_capture));
    TestSafetySensorInput_CounterAndGenerationGates();
    return g_capture;
}

static void TestSafetySensorInput_ReceiptAndQualityGates(void)
{
    SafetySensorInputSourceCandidateObservation baseline =
        TestSafetySensorInput_MakeValidObservation();
    SafetySensorInputSourceCandidateObservation observation = {0};

    observation = baseline;
    observation.receipt.monitor_result = SENSOR_SAFE_DATA_STALE;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_MONITOR_REJECTED);
    observation = baseline;
    observation.receipt.value_receipt_tag = 0U;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID);
    observation = baseline;
    observation.receipt.value_receipt_tag = UINT32_MAX;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID);
    observation = baseline;
    observation.receipt.value_receipt_tag =
        SENSOR_SAFE_MONITOR_GENERATION_TERMINAL;
    {
        SafetyInputSensorSource source;

        CaptureValue((uint64_t)(SafetySensorInputSourceCandidate_Project( &observation, &source)));
        CaptureValue((uint64_t)(source.value_receipt_tag));
    }
    observation = baseline;
    observation.receipt.reserved0[1] = 1U;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID);
    observation = baseline;
    observation.receipt.quality_verdict =
        SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_QUALITY_UNKNOWN;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_QUALITY_REJECTED);
    observation = baseline;
    observation.receipt.quality_verdict =
        SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_QUALITY_REJECTED;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_QUALITY_REJECTED);
    observation = baseline;
    observation.receipt.quality_verdict =
        (SafetySensorInputSourceCandidateQualityVerdict)3;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_QUALITY_REJECTED);
    return;
}
LegacyObservation VcastProjection_SensorInput_ReceiptAndQualityGates(void)
{
    (void)memset(&g_capture, 0, sizeof(g_capture));
    TestSafetySensorInput_ReceiptAndQualityGates();
    return g_capture;
}

static void TestSafetySensorInput_StatusAndDiagnosticGates(void)
{
    SafetySensorInputSourceCandidateObservation baseline =
        TestSafetySensorInput_MakeValidObservation();
    SafetySensorInputSourceCandidateObservation observation = {0};

    observation = baseline;
    observation.snapshot.safety_status &=
        (uint16_t)(~SENSOR_SAFE_STATUS_MEASURE_STABLE);
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID);
    observation = baseline;
    observation.snapshot.safety_status |= (uint16_t)(1U << 15U);
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID);
    observation = baseline;
    observation.snapshot.safety_diag =
        (uint16_t)SENSOR_SAFE_DIAG_LOW_SIGNAL_QUALITY;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID);
    observation = baseline;
    observation.snapshot.safety_diag =
        (uint16_t)SENSOR_SAFE_DIAG_POWER_INVALID;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID);
    observation = baseline;
    observation.snapshot.safety_diag |= (uint16_t)(1U << 15U);
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID);
    return;
}
LegacyObservation VcastProjection_SensorInput_StatusAndDiagnosticGates(void)
{
    (void)memset(&g_capture, 0, sizeof(g_capture));
    TestSafetySensorInput_StatusAndDiagnosticGates();
    return g_capture;
}

static void TestSafetySensorInput_TimeAndAgeGates(void)
{
    SafetySensorInputSourceCandidateObservation baseline =
        TestSafetySensorInput_MakeValidObservation();
    SafetySensorInputSourceCandidateObservation observation = {0};

    observation = baseline;
    observation.snapshot.rx_sof_time_ms =
        observation.snapshot.rx_complete_time_ms + UINT64_C(1);
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID);
    observation = baseline;
    observation.receipt.observed_at_ms =
        observation.snapshot.rx_complete_time_ms - UINT64_C(1);
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID);
    observation = baseline;
    observation.receipt.observed_at_ms =
        observation.snapshot.expire_time_ms;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID);
    observation = baseline;
    observation.receipt.observed_at_ms =
        observation.snapshot.expire_time_ms + UINT64_C(1);
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID);
    observation = baseline;
    observation.snapshot.effective_age_ms++;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID);

    observation = baseline;
    observation.snapshot.rx_sof_time_ms = UINT64_C(9);
    observation.snapshot.rx_complete_time_ms = UINT64_C(10);
    observation.receipt.observed_at_ms = UINT64_C(20);
    observation.snapshot.expire_time_ms = UINT64_C(21);
    observation.snapshot.effective_age_ms = 21U;
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID);

    observation = baseline;
    observation.snapshot.data_age_ms = 0U;
    observation.snapshot.rx_sof_time_ms = UINT64_C(1);
    observation.snapshot.rx_complete_time_ms = UINT64_C(1);
    observation.receipt.observed_at_ms =
        (uint64_t)UINT32_MAX + UINT64_C(2);
    observation.snapshot.expire_time_ms =
        observation.receipt.observed_at_ms + UINT64_C(1);
    ObserveSensorFailure(&observation, SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID);
    return;
}
LegacyObservation VcastProjection_SensorInput_TimeAndAgeGates(void)
{
    (void)memset(&g_capture, 0, sizeof(g_capture));
    TestSafetySensorInput_TimeAndAgeGates();
    return g_capture;
}

static void TestSafetyPositionInput_ProductProjection(void)
{
    SafetyPositionInputSourceCandidateObservation candidate_observation =
        TestSafetyPositionInput_MakeValidObservation();
    SafetyPositionSourceObservation observation = {0};
    SafetyInputPositionSource source = {0};
    SafetyInputPositionSource zero_source = {0};
    TestSafetyPositionProductInputOverlapArena overlap_arena;
    TestSafetyPositionProductInputOverlapArena overlap_before;

    (void)memset(&observation, 0, sizeof(observation));
    observation.boot_incarnation_id =
        candidate_observation.boot_incarnation_id;
    observation.safety_session_epoch_id =
        candidate_observation.safety_session_epoch_id;
    observation.actual_position_source_identity =
        candidate_observation.actual_position_source_identity;
    observation.expected_position_source_identity =
        candidate_observation.expected_position_source_identity;
    observation.capture_time_ms = candidate_observation.capture_time_ms;
    observation.observed_at_ms = candidate_observation.observed_at_ms;
    observation.expire_time_ms = candidate_observation.expire_time_ms;
    observation.validity = SAFETY_POSITION_SOURCE_VALIDITY_ACCEPTED;
    observation.time_domain_id = candidate_observation.time_domain_id;
    observation.generation_before = candidate_observation.generation_before;
    observation.generation_after = candidate_observation.generation_after;
    observation.value_receipt_tag = candidate_observation.value_receipt_tag;
    observation.position_raw_count = candidate_observation.position_raw_count;

    (void)memset(&source, 0xA5, sizeof(source));
    CaptureValue((uint64_t)(SafetyPositionSource_Project(&observation, &source)));
    CaptureValue((uint64_t)(source.position_raw_count));
    CaptureValue((uint64_t)(observation.position_raw_count));
    CaptureValue((uint64_t)(source.generation_before));
    CaptureValue((uint64_t)(observation.generation_before));
    CaptureValue((uint64_t)(source.capture_time_ms));
    CaptureValue((uint64_t)(observation.capture_time_ms));

    (void)memset(&zero_source, 0, sizeof(zero_source));
    observation.generation_after++;
    (void)memset(&source, 0xA5, sizeof(source));
    CaptureValue((uint64_t)(SafetyPositionSource_Project(&observation, &source)));
    CaptureValue((uint64_t)(memcmp(&source, &zero_source, sizeof(source))));

    (void)memset(&source, 0xA5, sizeof(source));
    CaptureValue((uint64_t)(SafetyPositionSource_Project(NULL, &source)));
    CaptureValue((uint64_t)(memcmp(&source, &zero_source, sizeof(source))));

    (void)memset(&overlap_arena, 0xA5, sizeof(overlap_arena));
    (void)memcpy(&overlap_before, &overlap_arena, sizeof(overlap_before));
    CaptureValue((uint64_t)(SafetyPositionSource_Project( &overlap_arena.observation, &overlap_arena.source)));
    CaptureValue((uint64_t)(memcmp( &overlap_arena, &overlap_before, sizeof(overlap_arena))));
    return;
}
LegacyObservation VcastProjection_PositionInput_ProductProjection(void)
{
    (void)memset(&g_capture, 0, sizeof(g_capture));
    TestSafetyPositionInput_ProductProjection();
    return g_capture;
}

static void TestSafetyPositionInput_PositiveProjection(void)
{
    SafetyPositionInputSourceCandidateObservation observation =
        TestSafetyPositionInput_MakeValidObservation();
    SafetyInputPositionSource source = {0};

    (void)memset(&source, 0xA5, sizeof(source));
    CaptureValue((uint64_t)(SafetyPositionInputSourceCandidate_Project( &observation, &source)));
    CaptureValue((uint64_t)(source.boot_incarnation_id));
    CaptureValue((uint64_t)(observation.boot_incarnation_id));
    CaptureValue((uint64_t)(source.capture_epoch_id));
    CaptureValue((uint64_t)(observation.safety_session_epoch_id));
    CaptureValue((uint64_t)(source.time_domain_id));
    CaptureValue((uint64_t)(observation.time_domain_id));
    CaptureValue((uint64_t)(source.generation_before));
    CaptureValue((uint64_t)(observation.generation_before));
    CaptureValue((uint64_t)(source.generation_after));
    CaptureValue((uint64_t)(observation.generation_after));
    CaptureValue((uint64_t)(source.value_receipt_tag));
    CaptureValue((uint64_t)(observation.value_receipt_tag));
    CaptureValue((uint64_t)(source.position_raw_count));
    CaptureValue((uint64_t)(observation.position_raw_count));
    CaptureValue((uint64_t)(source.capture_time_ms));
    CaptureValue((uint64_t)(observation.capture_time_ms));

    observation.position_raw_count = INT32_MIN;
    CaptureValue((uint64_t)(SafetyPositionInputSourceCandidate_Project( &observation, &source)));
    CaptureValue((uint64_t)(source.position_raw_count));

    observation.position_raw_count = INT32_MAX;
    CaptureValue((uint64_t)(SafetyPositionInputSourceCandidate_Project( &observation, &source)));
    CaptureValue((uint64_t)(source.position_raw_count));
    return;
}
LegacyObservation VcastProjection_PositionInput_PositiveProjection(void)
{
    (void)memset(&g_capture, 0, sizeof(g_capture));
    TestSafetyPositionInput_PositiveProjection();
    return g_capture;
}

static void TestSafetyPositionInput_ArgumentAndOverlapGate(void)
{
    SafetyPositionInputSourceCandidateObservation observation =
        TestSafetyPositionInput_MakeValidObservation();
    SafetyPositionInputSourceCandidateObservation observation_before = {0};
    TestSafetyPositionInputOverlapArena arena;
    TestSafetyPositionInputOverlapArena arena_before;
    TestSafetyPositionInputAdjacentArena adjacent;
    TestSafetyPositionInputReverseAdjacentArena reverse_adjacent;

    ObservePositionFailure(NULL, SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    observation_before = observation;
    CaptureValue((uint64_t)(SafetyPositionInputSourceCandidate_Project( &observation, NULL)));
    CaptureValue((uint64_t)(memcmp(&observation, &observation_before, sizeof(observation))));
    CaptureValue((uint64_t)(SafetyPositionInputSourceCandidate_Project(NULL, NULL)));

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(&arena.observation, &observation, sizeof(observation));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    CaptureValue((uint64_t)(SafetyPositionInputSourceCandidate_Project( &arena.observation, &arena.source)));
    CaptureValue((uint64_t)(memcmp(&arena, &arena_before, sizeof(arena))));

    (void)memset(&arena, 0x5A, sizeof(arena));
    (void)memcpy(&arena.observation, &observation, sizeof(observation));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    CaptureValue((uint64_t)(SafetyPositionInputSourceCandidate_Project( &arena.observation, &arena.shifted_source.value)));
    CaptureValue((uint64_t)(memcmp(&arena, &arena_before, sizeof(arena))));

    (void)memset(&arena, 0x3C, sizeof(arena));
    (void)memcpy(&arena.shifted_observation.value,
                 &observation,
                 sizeof(observation));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    CaptureValue((uint64_t)(SafetyPositionInputSourceCandidate_Project( &arena.shifted_observation.value, &arena.source)));
    CaptureValue((uint64_t)(memcmp(&arena, &arena_before, sizeof(arena))));

    adjacent.observation = observation;
    (void)memset(&adjacent.source, 0xA5, sizeof(adjacent.source));
    CaptureValue((uint64_t)(SafetyPositionInputSourceCandidate_Project( &adjacent.observation, &adjacent.source)));
    CaptureValue((uint64_t)(adjacent.source.position_raw_count));
    CaptureValue((uint64_t)(observation.position_raw_count));

    reverse_adjacent.observation = observation;
    (void)memset(&reverse_adjacent.source,
                 0xA5,
                 sizeof(reverse_adjacent.source));
    CaptureValue((uint64_t)(SafetyPositionInputSourceCandidate_Project( &reverse_adjacent.observation, &reverse_adjacent.source)));
    CaptureValue((uint64_t)(reverse_adjacent.source.position_raw_count));
    CaptureValue((uint64_t)(observation.position_raw_count));
    return;
}
LegacyObservation VcastProjection_PositionInput_ArgumentAndOverlapGate(void)
{
    (void)memset(&g_capture, 0, sizeof(g_capture));
    TestSafetyPositionInput_ArgumentAndOverlapGate();
    return g_capture;
}

static void TestSafetyPositionInput_IdentityAndSourceGates(void)
{
    SafetyPositionInputSourceCandidateObservation baseline =
        TestSafetyPositionInput_MakeValidObservation();
    SafetyPositionInputSourceCandidateObservation observation = {0};

    observation = baseline;
    observation.boot_incarnation_id = UINT64_C(0);
    ObservePositionFailure(&observation, SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_INVALID);
    observation = baseline;
    observation.boot_incarnation_id = UINT64_MAX;
    ObservePositionFailure(&observation, SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_INVALID);
    observation = baseline;
    observation.safety_session_epoch_id = UINT64_C(0);
    ObservePositionFailure(&observation, SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_INVALID);
    observation = baseline;
    observation.safety_session_epoch_id = UINT64_MAX;
    ObservePositionFailure(&observation, SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_INVALID);
    observation = baseline;
    observation.time_domain_id = 0U;
    ObservePositionFailure(&observation, SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_INVALID);
    observation = baseline;
    observation.time_domain_id = UINT32_MAX;
    ObservePositionFailure(&observation, SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_INVALID);

    observation = baseline;
    observation.actual_position_source_identity = UINT64_C(0);
    ObservePositionFailure(&observation, SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_SOURCE_MISMATCH);
    observation = baseline;
    observation.actual_position_source_identity = UINT64_MAX;
    ObservePositionFailure(&observation, SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_SOURCE_MISMATCH);
    observation = baseline;
    observation.expected_position_source_identity = UINT64_C(0);
    ObservePositionFailure(&observation, SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_SOURCE_MISMATCH);
    observation = baseline;
    observation.expected_position_source_identity = UINT64_MAX;
    ObservePositionFailure(&observation, SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_SOURCE_MISMATCH);
    observation = baseline;
    observation.actual_position_source_identity++;
    ObservePositionFailure(&observation, SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_SOURCE_MISMATCH);
    return;
}
LegacyObservation VcastProjection_PositionInput_IdentityAndSourceGates(void)
{
    (void)memset(&g_capture, 0, sizeof(g_capture));
    TestSafetyPositionInput_IdentityAndSourceGates();
    return g_capture;
}

static void TestSafetyPositionInput_MetadataGates(void)
{
    SafetyPositionInputSourceCandidateObservation baseline =
        TestSafetyPositionInput_MakeValidObservation();
    SafetyPositionInputSourceCandidateObservation observation = {0};

    observation = baseline;
    observation.generation_before = 0U;
    observation.generation_after = 0U;
    ObservePositionFailure(&observation, SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_GENERATION_INVALID);
    observation = baseline;
    observation.generation_before = UINT32_MAX;
    observation.generation_after = UINT32_MAX;
    ObservePositionFailure(&observation, SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_GENERATION_INVALID);
    observation = baseline;
    observation.generation_after++;
    ObservePositionFailure(&observation, SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_GENERATION_INVALID);

    observation = baseline;
    observation.generation_before = UINT32_MAX - 1U;
    observation.generation_after = UINT32_MAX - 1U;
    ObservePositionFailure(&observation, SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_GENERATION_INVALID);

    observation = baseline;
    observation.value_receipt_tag = 0U;
    ObservePositionFailure(&observation, SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_TAG_INVALID);
    observation = baseline;
    observation.value_receipt_tag = UINT32_MAX;
    ObservePositionFailure(&observation, SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_TAG_INVALID);

    observation = baseline;
    observation.validity =
        SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_VALIDITY_UNKNOWN;
    ObservePositionFailure(&observation, SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_VALIDITY_REJECTED);
    observation = baseline;
    observation.validity =
        SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_VALIDITY_REJECTED;
    ObservePositionFailure(&observation, SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_VALIDITY_REJECTED);
    observation = baseline;
    observation.validity =
        (SafetyPositionInputSourceCandidateValidity)3;
    ObservePositionFailure(&observation, SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_VALIDITY_REJECTED);

    observation = baseline;
    observation.reserved_zero[0] = 1U;
    ObservePositionFailure(&observation, SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_RESERVED_INVALID);
    observation = baseline;
    observation.reserved_zero[1] = UINT32_MAX;
    ObservePositionFailure(&observation, SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_RESERVED_INVALID);
    return;
}
LegacyObservation VcastProjection_PositionInput_MetadataGates(void)
{
    (void)memset(&g_capture, 0, sizeof(g_capture));
    TestSafetyPositionInput_MetadataGates();
    return g_capture;
}

static void TestSafetyPositionInput_TimeGates(void)
{
    SafetyPositionInputSourceCandidateObservation baseline =
        TestSafetyPositionInput_MakeValidObservation();
    SafetyPositionInputSourceCandidateObservation observation = {0};
    SafetyInputPositionSource source = {0};

    observation = baseline;
    observation.capture_time_ms = observation.observed_at_ms + UINT64_C(1);
    ObservePositionFailure(&observation, SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID);
    observation = baseline;
    observation.expire_time_ms = observation.observed_at_ms;
    ObservePositionFailure(&observation, SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID);
    observation = baseline;
    observation.expire_time_ms = observation.observed_at_ms - UINT64_C(1);
    ObservePositionFailure(&observation, SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID);

    observation = baseline;
    observation.capture_time_ms = observation.observed_at_ms;
    CaptureValue((uint64_t)(SafetyPositionInputSourceCandidate_Project( &observation, &source)));
    observation.capture_time_ms = UINT64_MAX - UINT64_C(1);
    observation.observed_at_ms = UINT64_MAX - UINT64_C(1);
    observation.expire_time_ms = UINT64_MAX;
    CaptureValue((uint64_t)(SafetyPositionInputSourceCandidate_Project( &observation, &source)));
    observation.capture_time_ms = UINT64_C(0);
    observation.observed_at_ms = UINT64_C(0);
    observation.expire_time_ms = UINT64_C(1);
    CaptureValue((uint64_t)(SafetyPositionInputSourceCandidate_Project( &observation, &source)));
    return;
}
LegacyObservation VcastProjection_PositionInput_TimeGates(void)
{
    (void)memset(&g_capture, 0, sizeof(g_capture));
    TestSafetyPositionInput_TimeGates();
    return g_capture;
}

static void TestSafetyMotionInput_ProductProjection(void)
{
    SafetyMotionInputSourceCandidateObservation candidate_observation =
        TestSafetyMotionInput_MakeValidObservation();
    SafetyMotionSourceObservation observation = {0};
    SafetyInputMotionSource source = {0};
    SafetyInputMotionSource zero_source = {0};
    TestSafetyMotionProductInputOverlapArena overlap_arena;
    TestSafetyMotionProductInputOverlapArena overlap_before;

    (void)memset(&observation, 0, sizeof(observation));
    observation.boot_incarnation_id =
        candidate_observation.boot_incarnation_id;
    observation.safety_session_epoch_id =
        candidate_observation.safety_session_epoch_id;
    observation.actual_motion_source_identity =
        candidate_observation.actual_motion_source_identity;
    observation.expected_motion_source_identity =
        candidate_observation.expected_motion_source_identity;
    observation.capture_time_ms = candidate_observation.capture_time_ms;
    observation.observed_at_ms = candidate_observation.observed_at_ms;
    observation.expire_time_ms = candidate_observation.expire_time_ms;
    observation.time_domain_id = candidate_observation.time_domain_id;
    observation.generation_before = candidate_observation.generation_before;
    observation.generation_after = candidate_observation.generation_after;
    observation.fact_receipt_tag = candidate_observation.fact_receipt_tag;
    observation.accepted_action_receipt_tag =
        candidate_observation.accepted_action_receipt_tag;
    observation.applied_action_receipt_tag =
        candidate_observation.applied_action_receipt_tag;
    observation.expected_accepted_action_receipt_tag =
        candidate_observation.expected_accepted_action_receipt_tag;
    observation.expected_applied_action_receipt_tag =
        candidate_observation.expected_applied_action_receipt_tag;
    observation.validity = SAFETY_MOTION_SOURCE_VALIDITY_ACCEPTED;
    observation.actual_direction = candidate_observation.actual_direction;
    observation.actual_speed_x100 = candidate_observation.actual_speed_x100;

    (void)memset(&source, 0xA5, sizeof(source));
    CaptureValue((uint64_t)(SafetyMotionSource_Project(&observation, &source)));
    CaptureValue((uint64_t)(source.fact_receipt_tag));
    CaptureValue((uint64_t)(observation.fact_receipt_tag));
    CaptureValue((uint64_t)(source.actual_direction));
    CaptureValue((uint64_t)(observation.actual_direction));
    CaptureValue((uint64_t)(source.actual_speed_x100));
    CaptureValue((uint64_t)(observation.actual_speed_x100));

    (void)memset(&zero_source, 0, sizeof(zero_source));
    observation.generation_after++;
    (void)memset(&source, 0xA5, sizeof(source));
    CaptureValue((uint64_t)(SafetyMotionSource_Project(&observation, &source)));
    CaptureValue((uint64_t)(memcmp(&source, &zero_source, sizeof(source))));

    (void)memset(&source, 0xA5, sizeof(source));
    CaptureValue((uint64_t)(SafetyMotionSource_Project(NULL, &source)));
    CaptureValue((uint64_t)(memcmp(&source, &zero_source, sizeof(source))));

    (void)memset(&overlap_arena, 0xA5, sizeof(overlap_arena));
    (void)memcpy(&overlap_before, &overlap_arena, sizeof(overlap_before));
    CaptureValue((uint64_t)(SafetyMotionSource_Project( &overlap_arena.observation, &overlap_arena.source)));
    CaptureValue((uint64_t)(memcmp( &overlap_arena, &overlap_before, sizeof(overlap_arena))));
    return;
}
LegacyObservation VcastProjection_MotionInput_ProductProjection(void)
{
    (void)memset(&g_capture, 0, sizeof(g_capture));
    TestSafetyMotionInput_ProductProjection();
    return g_capture;
}

static void TestSafetyMotionInput_PositiveProjection(void)
{
    SafetyMotionInputSourceCandidateObservation observation =
        TestSafetyMotionInput_MakeValidObservation();
    SafetyInputMotionSource source = {0};

    (void)memset(&source, 0xA5, sizeof(source));
    CaptureValue((uint64_t)(SafetyMotionInputSourceCandidate_Project( &observation, &source)));
    CaptureValue((uint64_t)(source.boot_incarnation_id));
    CaptureValue((uint64_t)(observation.boot_incarnation_id));
    CaptureValue((uint64_t)(source.capture_epoch_id));
    CaptureValue((uint64_t)(observation.safety_session_epoch_id));
    CaptureValue((uint64_t)(source.time_domain_id));
    CaptureValue((uint64_t)(observation.time_domain_id));
    CaptureValue((uint64_t)(source.generation_before));
    CaptureValue((uint64_t)(observation.generation_before));
    CaptureValue((uint64_t)(source.generation_after));
    CaptureValue((uint64_t)(observation.generation_after));
    CaptureValue((uint64_t)(source.fact_receipt_tag));
    CaptureValue((uint64_t)(observation.fact_receipt_tag));
    CaptureValue((uint64_t)(source.accepted_action_receipt_tag));
    CaptureValue((uint64_t)(observation.accepted_action_receipt_tag));
    CaptureValue((uint64_t)(source.applied_action_receipt_tag));
    CaptureValue((uint64_t)(observation.applied_action_receipt_tag));
    CaptureValue((uint64_t)(source.actual_direction));
    CaptureValue((uint64_t)(observation.actual_direction));
    CaptureValue((uint64_t)(source.actual_speed_x100));
    CaptureValue((uint64_t)(observation.actual_speed_x100));
    CaptureValue((uint64_t)(source.capture_time_ms));
    CaptureValue((uint64_t)(observation.capture_time_ms));
    return;
}
LegacyObservation VcastProjection_MotionInput_PositiveProjection(void)
{
    (void)memset(&g_capture, 0, sizeof(g_capture));
    TestSafetyMotionInput_PositiveProjection();
    return g_capture;
}

static void TestSafetyMotionInput_ArgumentAndOverlapGate(void)
{
    SafetyMotionInputSourceCandidateObservation observation =
        TestSafetyMotionInput_MakeValidObservation();
    SafetyMotionInputSourceCandidateObservation observation_before = {0};
    TestSafetyMotionInputOverlapArena arena;
    TestSafetyMotionInputOverlapArena arena_before;
    TestSafetyMotionInputAdjacentArena adjacent;
    TestSafetyMotionInputReverseAdjacentArena reverse_adjacent;

    ObserveMotionFailure(NULL, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT);

    observation_before = observation;
    CaptureValue((uint64_t)(SafetyMotionInputSourceCandidate_Project( &observation, NULL)));
    CaptureValue((uint64_t)(memcmp(&observation, &observation_before, sizeof(observation))));

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(&arena.observation, &observation, sizeof(observation));
    arena_before = arena;
    CaptureValue((uint64_t)(SafetyMotionInputSourceCandidate_Project( &arena.observation, &arena.source)));
    CaptureValue((uint64_t)(memcmp(&arena, &arena_before, sizeof(arena))));

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(&arena.observation, &observation, sizeof(observation));
    arena_before = arena;
    CaptureValue((uint64_t)(SafetyMotionInputSourceCandidate_Project( &arena.observation, &arena.shifted_source.value)));
    CaptureValue((uint64_t)(memcmp(&arena, &arena_before, sizeof(arena))));

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(&arena.shifted_observation.value,
                 &observation,
                 sizeof(observation));
    arena_before = arena;
    CaptureValue((uint64_t)(SafetyMotionInputSourceCandidate_Project( &arena.shifted_observation.value, &arena.source)));
    CaptureValue((uint64_t)(memcmp(&arena, &arena_before, sizeof(arena))));

    (void)memset(&adjacent, 0xA5, sizeof(adjacent));
    adjacent.observation = observation;
    CaptureValue((uint64_t)(SafetyMotionInputSourceCandidate_Project( &adjacent.observation, &adjacent.source)));

    (void)memset(&reverse_adjacent, 0xA5, sizeof(reverse_adjacent));
    reverse_adjacent.observation = observation;
    CaptureValue((uint64_t)(SafetyMotionInputSourceCandidate_Project( &reverse_adjacent.observation, &reverse_adjacent.source)));
    return;
}
LegacyObservation VcastProjection_MotionInput_ArgumentAndOverlapGate(void)
{
    (void)memset(&g_capture, 0, sizeof(g_capture));
    TestSafetyMotionInput_ArgumentAndOverlapGate();
    return g_capture;
}

static void TestSafetyMotionInput_IdentityAndSourceGates(void)
{
    SafetyMotionInputSourceCandidateObservation baseline =
        TestSafetyMotionInput_MakeValidObservation();
    SafetyMotionInputSourceCandidateObservation observation = {0};

    observation = baseline;
    observation.boot_incarnation_id = UINT64_C(0);
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);
    observation = baseline;
    observation.boot_incarnation_id = UINT64_MAX;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);
    observation = baseline;
    observation.safety_session_epoch_id = UINT64_C(0);
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);
    observation = baseline;
    observation.safety_session_epoch_id = UINT64_MAX;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);
    observation = baseline;
    observation.time_domain_id = 0U;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);
    observation = baseline;
    observation.time_domain_id = UINT32_MAX;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);
    observation = baseline;
    observation.actual_motion_source_identity = UINT64_C(0);
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);
    observation = baseline;
    observation.expected_motion_source_identity = UINT64_MAX;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);
    observation = baseline;
    observation.actual_motion_source_identity = UINT64_MAX;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);
    observation = baseline;
    observation.expected_motion_source_identity = UINT64_C(0);
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH);
    observation = baseline;
    observation.actual_motion_source_identity++;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_SOURCE_MISMATCH);
    return;
}
LegacyObservation VcastProjection_MotionInput_IdentityAndSourceGates(void)
{
    (void)memset(&g_capture, 0, sizeof(g_capture));
    TestSafetyMotionInput_IdentityAndSourceGates();
    return g_capture;
}

static void TestSafetyMotionInput_GenerationGate(void)
{
    SafetyMotionInputSourceCandidateObservation baseline =
        TestSafetyMotionInput_MakeValidObservation();
    SafetyMotionInputSourceCandidateObservation observation = {0};

    observation = baseline;
    observation.generation_before = 0U;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_GENERATION_INVALID);
    observation = baseline;
    observation.generation_after = 0U;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_GENERATION_INVALID);
    observation = baseline;
    observation.generation_before = UINT32_MAX;
    observation.generation_after = UINT32_MAX;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_GENERATION_INVALID);
    observation = baseline;
    observation.generation_before = UINT32_MAX - 1U;
    observation.generation_after = UINT32_MAX - 1U;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_GENERATION_INVALID);
    observation = baseline;
    observation.generation_after++;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_GENERATION_INVALID);
    return;
}
LegacyObservation VcastProjection_MotionInput_GenerationGate(void)
{
    (void)memset(&g_capture, 0, sizeof(g_capture));
    TestSafetyMotionInput_GenerationGate();
    return g_capture;
}

static void TestSafetyMotionInput_ReceiptGate(void)
{
    SafetyMotionInputSourceCandidateObservation baseline =
        TestSafetyMotionInput_MakeValidObservation();
    SafetyMotionInputSourceCandidateObservation observation = {0};

    observation = baseline;
    observation.fact_receipt_tag = 0U;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_INVALID);
    observation = baseline;
    observation.fact_receipt_tag = UINT32_MAX;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_INVALID);
    observation = baseline;
    observation.accepted_action_receipt_tag = 0U;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_INVALID);
    observation = baseline;
    observation.accepted_action_receipt_tag = UINT32_MAX;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_INVALID);
    observation = baseline;
    observation.applied_action_receipt_tag = 0U;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_INVALID);
    observation = baseline;
    observation.applied_action_receipt_tag = UINT32_MAX;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_INVALID);
    observation = baseline;
    observation.expected_accepted_action_receipt_tag = 0U;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_INVALID);
    observation = baseline;
    observation.expected_accepted_action_receipt_tag = UINT32_MAX;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_INVALID);
    observation = baseline;
    observation.expected_applied_action_receipt_tag = 0U;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_INVALID);
    observation = baseline;
    observation.expected_applied_action_receipt_tag = UINT32_MAX;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_INVALID);
    observation = baseline;
    observation.accepted_action_receipt_tag++;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_INVALID);
    observation = baseline;
    observation.applied_action_receipt_tag++;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_RECEIPT_INVALID);
    return;
}
LegacyObservation VcastProjection_MotionInput_ReceiptGate(void)
{
    (void)memset(&g_capture, 0, sizeof(g_capture));
    TestSafetyMotionInput_ReceiptGate();
    return g_capture;
}

static void TestSafetyMotionInput_ValidityAndReservedGates(void)
{
    SafetyMotionInputSourceCandidateObservation baseline =
        TestSafetyMotionInput_MakeValidObservation();
    SafetyMotionInputSourceCandidateObservation observation = {0};

    observation = baseline;
    observation.validity =
        SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_VALIDITY_UNKNOWN;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_VALIDITY_REJECTED);
    observation = baseline;
    observation.validity =
        SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_VALIDITY_REJECTED;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_VALIDITY_REJECTED);
    observation = baseline;
    observation.validity = (SafetyMotionInputSourceCandidateValidity)3;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_VALIDITY_REJECTED);
    observation = baseline;
    observation.reserved0 = 1U;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_OBSERVATION_INVALID);
    return;
}
LegacyObservation VcastProjection_MotionInput_ValidityAndReservedGates(void)
{
    (void)memset(&g_capture, 0, sizeof(g_capture));
    TestSafetyMotionInput_ValidityAndReservedGates();
    return g_capture;
}

static void TestSafetyMotionInput_TimeGate(void)
{
    SafetyMotionInputSourceCandidateObservation baseline =
        TestSafetyMotionInput_MakeValidObservation();
    SafetyMotionInputSourceCandidateObservation observation = {0};
    SafetyInputMotionSource source = {0};

    observation = baseline;
    observation.capture_time_ms = observation.observed_at_ms;
    CaptureValue((uint64_t)(SafetyMotionInputSourceCandidate_Project( &observation, &source)));
    observation = baseline;
    observation.capture_time_ms = observation.observed_at_ms + UINT64_C(1);
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID);
    observation = baseline;
    observation.observed_at_ms = observation.expire_time_ms;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID);
    observation = baseline;
    observation.observed_at_ms = observation.expire_time_ms + UINT64_C(1);
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID);
    return;
}
LegacyObservation VcastProjection_MotionInput_TimeGate(void)
{
    (void)memset(&g_capture, 0, sizeof(g_capture));
    TestSafetyMotionInput_TimeGate();
    return g_capture;
}

static void TestSafetyMotionInput_DirectionAndSpeedGate(void)
{
    SafetyMotionInputSourceCandidateObservation baseline =
        TestSafetyMotionInput_MakeValidObservation();
    SafetyMotionInputSourceCandidateObservation observation = {0};
    SafetyInputMotionSource source = {0};

    observation = baseline;
    observation.actual_direction =
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    observation.actual_speed_x100 = 0U;
    CaptureValue((uint64_t)(SafetyMotionInputSourceCandidate_Project( &observation, &source)));
    observation = baseline;
    observation.actual_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN;
    observation.actual_speed_x100 = 1U;
    CaptureValue((uint64_t)(SafetyMotionInputSourceCandidate_Project( &observation, &source)));
    observation = baseline;
    observation.actual_speed_x100 = UINT32_MAX - 1U;
    CaptureValue((uint64_t)(SafetyMotionInputSourceCandidate_Project( &observation, &source)));

    observation = baseline;
    observation.actual_direction =
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    observation.actual_speed_x100 = 1U;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_MOTION_INVALID);
    observation = baseline;
    observation.actual_speed_x100 = 0U;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_MOTION_INVALID);
    observation = baseline;
    observation.actual_speed_x100 = UINT32_MAX;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_MOTION_INVALID);
    observation = baseline;
    observation.actual_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN;
    observation.actual_speed_x100 = 0U;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_MOTION_INVALID);
    observation = baseline;
    observation.actual_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN;
    observation.actual_speed_x100 = UINT32_MAX;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_MOTION_INVALID);
    observation = baseline;
    observation.actual_direction = (SafetyFixedFrequencyDirection)3;
    ObserveMotionFailure(&observation, SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_MOTION_INVALID);
    return;
}
LegacyObservation VcastProjection_MotionInput_DirectionAndSpeedGate(void)
{
    (void)memset(&g_capture, 0, sizeof(g_capture));
    TestSafetyMotionInput_DirectionAndSpeedGate();
    return g_capture;
}
