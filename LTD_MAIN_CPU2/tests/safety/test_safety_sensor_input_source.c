/*
 * 测试目标：验证 host-only SensorSafe 观察投影的正向映射、别名先决门禁和全部失败关闭边界。
 * 证据边界：本测试只使用纯值 fake receipt，不调用 Service、Monitor、UART、硬件或产品运行入口。
 */
#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>

#include "safety_sensor_input_source_candidate.h"

#define TEST_CHECK(condition)               \
    do {                                    \
        if (!(condition)) {                 \
            return (uint32_t)__LINE__;      \
        }                                   \
    } while (0)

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

/* host-only 重叠布局使用 union，形成 MISRA C:2012 Rule 19.2 偏离候选。 */
typedef union {
    SafetySensorInputSourceCandidateObservation observation;
    SafetyInputSensorSource source;
    TestSafetySensorInputShiftedSource shifted_source;
    TestSafetySensorInputShiftedObservation shifted_observation;
} TestSafetySensorInputOverlapArena;

/* 产品内部投影的重叠保持向量独立于 host-only 候选包装层。 */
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

/*
 * 函数用途：生成固定的 DM4 Level/Water 测试负载。
 * 调用场景：构造正向观察和负载字段变异的公共基线时调用。
 * 关键约束：signal_quality 固定为零，用于证明投影层不自行定义质量阈值。
 */
static SensorSafeDm4Payload TestSafetySensorInput_MakePayload(void)
{
    SensorSafeDm4Payload payload;

    (void)memset(&payload, 0, sizeof(payload));
    payload.field_valid_mask = SENSOR_SAFE_DM4_LEVEL_REQUIRED_MASK;
    payload.signal_quality = 0U;
    payload.software_version_x100 = 101U;
    payload.storage_version_x100 = 202U;
    /* Profile 2采用新版液位正常状态；旧0x00040000已表示电压故障。 */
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

/*
 * 函数用途：生成全部候选门禁通过的单一冻结观察对象。
 * 调用场景：各正向和失败关闭测试建立独立基线时调用。
 * 关键约束：快照、receipt、DM4 负载及有效年龄必须彼此自洽。
 */
static SafetySensorInputSourceCandidateObservation
TestSafetySensorInput_MakeValidObservation(void)
{
    SafetySensorInputSourceCandidateObservation observation;
    SensorSafeDm4Payload payload = TestSafetySensorInput_MakePayload();
    SensorSafeResult encode_result;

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

/* 把候选基线观察机械映射为产品 Safety 内部观察。 */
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

/*
 * 函数用途：直接验证产品 Safety 传感器输入纯值投影的成功和失败语义。
 * 调用场景：候选包装测试前先确认产品函数不会被包装层清零或别名门禁掩盖。
 * 关键约束：对象独立后的失败清零输出；对象重叠时必须保持完整对象表示。
 */
static uint32_t TestSafetySensorInput_ProductProjection(void)
{
    SafetySensorInputSourceCandidateObservation candidate_observation =
        TestSafetySensorInput_MakeValidObservation();
    SafetySensorSourceObservation observation =
        TestSafetySensorInput_MakeProductObservation(&candidate_observation);
    SafetyInputSensorSource source;
    SafetyInputSensorSource zero_source;
    TestSafetySensorProductInputOverlapArena overlap_arena;
    TestSafetySensorProductInputOverlapArena overlap_before;

    (void)memset(&source, 0xA5, sizeof(source));
    TEST_CHECK(SafetySensorSource_Project(&observation, &source) ==
               SAFETY_SENSOR_SOURCE_RESULT_OK);
    TEST_CHECK(source.sample_counter == observation.snapshot.sample_counter);
    TEST_CHECK(source.frequency_hz_x1000 == 5200000U);
    TEST_CHECK(source.quality_ok == 1U);

    (void)memset(&zero_source, 0, sizeof(zero_source));
    observation.receipt.generation_after++;
    (void)memset(&source, 0xA5, sizeof(source));
    TEST_CHECK(SafetySensorSource_Project(&observation, &source) ==
               SAFETY_SENSOR_SOURCE_RESULT_SNAPSHOT_INVALID);
    TEST_CHECK(memcmp(&source, &zero_source, sizeof(source)) == 0);

    (void)memset(&source, 0xA5, sizeof(source));
    TEST_CHECK(SafetySensorSource_Project(NULL, &source) ==
               SAFETY_SENSOR_SOURCE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&source, &zero_source, sizeof(source)) == 0);

    (void)memset(&overlap_arena, 0xA5, sizeof(overlap_arena));
    (void)memcpy(&overlap_before, &overlap_arena, sizeof(overlap_before));
    TEST_CHECK(SafetySensorSource_Project(
                   &overlap_arena.observation,
                   &overlap_arena.source) ==
               SAFETY_SENSOR_SOURCE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(
                   &overlap_arena,
                   &overlap_before,
                   sizeof(overlap_arena)) == 0);
    return 0U;
}

/*
 * 函数用途：统一检查失败分类和独立输出清零语义。
 * 调用场景：各门禁负向向量完成单字段扰动后调用。
 * 关键约束：返回值必须精确匹配，输出对象的全部字节必须为零。
 */
static uint32_t TestSafetySensorInput_ExpectFailure(
    const SafetySensorInputSourceCandidateObservation *observation,
    SafetySensorInputSourceCandidateResult expected_result)
{
    SafetyInputSensorSource source;
    SafetyInputSensorSource zero_source;
    SafetySensorInputSourceCandidateResult result;

    (void)memset(&source, 0xA5, sizeof(source));
    (void)memset(&zero_source, 0, sizeof(zero_source));
    result = SafetySensorInputSourceCandidate_Project(observation, &source);
    if (result != expected_result) {
        return 1U;
    }
    if (memcmp(&source, &zero_source, sizeof(source)) != 0) {
        return 2U;
    }
    return 0U;
}

/*
 * 函数用途：验证成功投影逐字段绑定快照和 fake read receipt。
 * 调用场景：主测试首先确认正向基线及质量策略边界时调用。
 * 关键约束：signal_quality 两端值不改变显式 QUALITY_ACCEPTED 的结论。
 */
static uint32_t TestSafetySensorInput_PositiveProjection(void)
{
    SafetySensorInputSourceCandidateObservation observation =
        TestSafetySensorInput_MakeValidObservation();
    SafetyInputSensorSource source;

    (void)memset(&source, 0xA5, sizeof(source));
    TEST_CHECK(SafetySensorInputSourceCandidate_Project(
                   &observation,
                   &source) ==
               SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_OK);
    TEST_CHECK(source.boot_incarnation_id ==
               observation.receipt.boot_incarnation_id);
    TEST_CHECK(source.capture_epoch_id ==
               observation.receipt.safety_session_epoch_id);
    TEST_CHECK(source.time_domain_id == observation.receipt.time_domain_id);
    TEST_CHECK(source.generation_before ==
               observation.receipt.generation_before);
    TEST_CHECK(source.generation_after ==
               observation.receipt.generation_after);
    TEST_CHECK(source.value_receipt_tag ==
               observation.receipt.value_receipt_tag);
    TEST_CHECK(source.sample_counter == observation.snapshot.sample_counter);
    TEST_CHECK(source.frequency_hz_x1000 == 5200000U);
    TEST_CHECK(source.frequency_unit_contract_id ==
               SAFETY_INPUT_FREQUENCY_UNIT_HZ_X1000);
    TEST_CHECK(source.data_age_ms == observation.snapshot.data_age_ms);
    TEST_CHECK(source.rx_sof_time_ms == observation.snapshot.rx_sof_time_ms);
    TEST_CHECK(source.rx_complete_time_ms ==
               observation.snapshot.rx_complete_time_ms);
    TEST_CHECK(source.quality_ok == 1U);

    /* 0/100 两端 signal_quality 不在本层形成数值阈值策略。 */
    observation.snapshot.profile_payload[SENSOR_SAFE_DM4_OFFSET_SIGNAL_QUALITY] =
        100U;
    TEST_CHECK(SafetySensorInputSourceCandidate_Project(
                   &observation,
                   &source) ==
               SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_OK);
    TEST_CHECK(source.frequency_hz_x1000 == 5200000U);
    return 0U;
}

/*
 * 函数用途：验证参数空值、对象重叠和紧邻边界。
 * 调用场景：确认 Project 的 alias-first 合同和对象保持语义时调用。
 * 关键约束：所有禁止重叠必须保持 arena，双向紧邻对象必须成功。
 */
static uint32_t TestSafetySensorInput_ArgumentAndOverlapGate(void)
{
    SafetySensorInputSourceCandidateObservation observation =
        TestSafetySensorInput_MakeValidObservation();
    TestSafetySensorInputOverlapArena arena;
    TestSafetySensorInputOverlapArena arena_before;
    TestSafetySensorInputAdjacentArena adjacent;
    TestSafetySensorInputReverseAdjacentArena reverse_adjacent;

    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   NULL,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT) ==
               0U);
    TEST_CHECK(SafetySensorInputSourceCandidate_Project(
                   &observation,
                   NULL) ==
               SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT);

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(&arena.observation, &observation, sizeof(observation));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    TEST_CHECK(SafetySensorInputSourceCandidate_Project(
                   &arena.observation,
                   &arena.source) ==
               SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);

    (void)memset(&arena, 0x5A, sizeof(arena));
    (void)memcpy(&arena.observation, &observation, sizeof(observation));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    TEST_CHECK(SafetySensorInputSourceCandidate_Project(
                   &arena.observation,
                   &arena.shifted_source.value) ==
               SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);

    (void)memset(&arena, 0x3C, sizeof(arena));
    (void)memcpy(&arena.shifted_observation.value,
                 &observation,
                 sizeof(observation));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    TEST_CHECK(SafetySensorInputSourceCandidate_Project(
                   &arena.shifted_observation.value,
                   &arena.source) ==
               SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(&arena, &arena_before, sizeof(arena)) == 0);

    adjacent.observation = observation;
    (void)memset(&adjacent.source, 0xA5, sizeof(adjacent.source));
    TEST_CHECK(SafetySensorInputSourceCandidate_Project(
                   &adjacent.observation,
                   &adjacent.source) ==
               SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_OK);

    reverse_adjacent.observation = observation;
    (void)memset(&reverse_adjacent.source,
                 0xA5,
                 sizeof(reverse_adjacent.source));
    TEST_CHECK(SafetySensorInputSourceCandidate_Project(
                   &reverse_adjacent.observation,
                   &reverse_adjacent.source) ==
               SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_OK);
    return 0U;
}

/*
 * 函数用途：验证 Profile、端点、会话和双 CRC 身份门禁。
 * 调用场景：逐字段扰动冻结身份并检查失败关闭时调用。
 * 关键约束：Profile 四元组两侧分别覆盖，禁用来源地址不得通过。
 */
static uint32_t TestSafetySensorInput_IdentityAndCrcGates(void)
{
    SafetySensorInputSourceCandidateObservation baseline =
        TestSafetySensorInput_MakeValidObservation();
    SafetySensorInputSourceCandidateObservation observation;

    observation = baseline;
    observation.receipt.expected_profile_key.safety_function_id =
        SENSOR_SAFE_DM4_FUNCTION_DENSITY_VISCOSITY;
    observation.snapshot.profile_key = observation.receipt.expected_profile_key;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);

    observation = baseline;
    observation.receipt.expected_profile_key.sensor_type = 0x02U;
    observation.snapshot.profile_key = observation.receipt.expected_profile_key;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);
    observation = baseline;
    observation.receipt.expected_profile_key.profile_id = 0x02U;
    observation.snapshot.profile_key = observation.receipt.expected_profile_key;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);
    observation = baseline;
    observation.receipt.expected_profile_key.profile_version = 0x01U;
    observation.snapshot.profile_key = observation.receipt.expected_profile_key;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);

    observation = baseline;
    observation.snapshot.profile_key.safety_function_id =
        SENSOR_SAFE_DM4_FUNCTION_DENSITY_VISCOSITY;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);

    observation = baseline;
    observation.snapshot.profile_key.sensor_type = 0x02U;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);
    observation = baseline;
    observation.snapshot.profile_key.profile_id = 0x02U;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);
    observation = baseline;
    observation.snapshot.profile_key.profile_version = 0x01U;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);

    observation = baseline;
    observation.snapshot.source_address++;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);
    observation = baseline;
    observation.receipt.expected_source_address = SENSOR_SAFE_CPU2_ADDRESS;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);
    observation = baseline;
    observation.receipt.expected_source_address = 0xFFU;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);
    observation = baseline;
    observation.receipt.expected_source_address = 0U;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);
    observation = baseline;
    observation.snapshot.session_id++;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);
    observation = baseline;
    observation.receipt.expected_session_id = UINT64_C(0);
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);
    observation = baseline;
    observation.snapshot.profile_config_crc32 ^= 1U;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);
    observation = baseline;
    observation.snapshot.safety_param_crc32 ^= 1U;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);
    observation = baseline;
    observation.receipt.boot_incarnation_id = UINT64_MAX;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);
    observation = baseline;
    observation.receipt.safety_session_epoch_id = UINT64_C(0);
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);
    observation = baseline;
    observation.receipt.time_domain_id = UINT32_MAX;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH) ==
               0U);
    return 0U;
}

/*
 * 函数用途：验证 DM4 必需字段、频率、长度和保留字节门禁。
 * 调用场景：对已编码负载及快照缓冲区执行单项变异时调用。
 * 关键约束：任一机械解码或规范化失败均不得产生部分输出。
 */
static uint32_t TestSafetySensorInput_PayloadGates(void)
{
    SafetySensorInputSourceCandidateObservation baseline =
        TestSafetySensorInput_MakeValidObservation();
    SafetySensorInputSourceCandidateObservation observation;
    SensorSafeDm4Payload payload;

    observation = baseline;
    observation.snapshot.profile_payload[SENSOR_SAFE_DM4_OFFSET_FIELD_VALID_MASK] &=
        (uint8_t)(~(uint8_t)(1U << 4U));
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_PAYLOAD_INVALID) ==
               0U);

    observation = baseline;
    payload = TestSafetySensorInput_MakePayload();
    payload.level_frequency_hz_x1000 = 0U;
    TEST_CHECK(SensorSafeProfileDm4_EncodePayload(
                   &payload,
                   observation.snapshot.profile_payload) == SENSOR_SAFE_OK);
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_PAYLOAD_INVALID) ==
               0U);

    observation = baseline;
    payload = TestSafetySensorInput_MakePayload();
    payload.level_frequency_hz_x1000 = UINT32_MAX;
    TEST_CHECK(SensorSafeProfileDm4_EncodePayload(
                   &payload,
                   observation.snapshot.profile_payload) == SENSOR_SAFE_OK);
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_PAYLOAD_INVALID) ==
               0U);

    observation = baseline;
    observation.snapshot.profile_payload_len--;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID) ==
               0U);
    observation = baseline;
    observation.snapshot.profile_payload[SENSOR_SAFE_DM4_OFFSET_RESERVED0] = 1U;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_PAYLOAD_INVALID) ==
               0U);
    observation = baseline;
    observation.snapshot.profile_payload[SENSOR_SAFE_DM4_OFFSET_SIGNAL_QUALITY] =
        101U;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_PAYLOAD_INVALID) ==
               0U);
    observation = baseline;
    observation.snapshot.profile_payload[SENSOR_SAFE_DM4_PAYLOAD_LEN] = 1U;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID) ==
               0U);
    return 0U;
}

/*
 * 函数用途：验证 stream、sample 和 generation 的计数域。
 * 调用场景：覆盖零值、保留值、正常上界和双读撕裂时调用。
 * 关键约束：只有各自正常域内且 generation 三方一致的观察可通过。
 */
static uint32_t TestSafetySensorInput_CounterAndGenerationGates(void)
{
    SafetySensorInputSourceCandidateObservation baseline =
        TestSafetySensorInput_MakeValidObservation();
    SafetySensorInputSourceCandidateObservation observation;
    SafetyInputSensorSource source;

    observation = baseline;
    observation.snapshot.stream_seq = SENSOR_SAFE_RUNTIME_SEQUENCE_INVALID;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID) ==
               0U);
    observation = baseline;
    observation.snapshot.stream_seq = SENSOR_SAFE_RUNTIME_SEQUENCE_TERMINAL;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID) ==
               0U);
    observation = baseline;
    observation.snapshot.sample_counter = 0U;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID) ==
               0U);
    observation = baseline;
    observation.snapshot.sample_counter =
        SENSOR_SAFE_RUNTIME_SEQUENCE_TERMINAL;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID) ==
               0U);
    observation = baseline;
    observation.receipt.generation_before = 0U;
    observation.receipt.generation_after = 0U;
    observation.snapshot.generation = 0U;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID) ==
               0U);
    observation = baseline;
    observation.receipt.generation_after++;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID) ==
               0U);
    observation = baseline;
    observation.snapshot.generation++;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID) ==
               0U);
    observation = baseline;
    observation.receipt.generation_before =
        SENSOR_SAFE_MONITOR_GENERATION_TERMINAL;
    observation.receipt.generation_after =
        SENSOR_SAFE_MONITOR_GENERATION_TERMINAL;
    observation.snapshot.generation =
        SENSOR_SAFE_MONITOR_GENERATION_TERMINAL;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID) ==
               0U);
    observation = baseline;
    observation.receipt.generation_before = UINT32_MAX;
    observation.receipt.generation_after = UINT32_MAX;
    observation.snapshot.generation = UINT32_MAX;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID) ==
               0U);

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
    TEST_CHECK(SafetySensorInputSourceCandidate_Project(
                   &observation,
                   &source) ==
               SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_OK);
    return 0U;
}

/*
 * 函数用途：验证 Monitor 结果、receipt 标签、保留位和质量三态。
 * 调用场景：扰动 fake receipt 的非身份控制字段时调用。
 * 关键约束：UNKNOWN 和 REJECTED 均失败，只有显式 ACCEPTED 可通过。
 */
static uint32_t TestSafetySensorInput_ReceiptAndQualityGates(void)
{
    SafetySensorInputSourceCandidateObservation baseline =
        TestSafetySensorInput_MakeValidObservation();
    SafetySensorInputSourceCandidateObservation observation;

    observation = baseline;
    observation.receipt.monitor_result = SENSOR_SAFE_DATA_STALE;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_MONITOR_REJECTED) ==
               0U);
    observation = baseline;
    observation.receipt.value_receipt_tag = 0U;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID) ==
               0U);
    observation = baseline;
    observation.receipt.value_receipt_tag = UINT32_MAX;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID) ==
               0U);
    observation = baseline;
    observation.receipt.value_receipt_tag =
        SENSOR_SAFE_MONITOR_GENERATION_TERMINAL;
    {
        SafetyInputSensorSource source;

        TEST_CHECK(SafetySensorInputSourceCandidate_Project(
                       &observation,
                       &source) ==
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_OK);
        TEST_CHECK(source.value_receipt_tag ==
                   SENSOR_SAFE_MONITOR_GENERATION_TERMINAL);
    }
    observation = baseline;
    observation.receipt.reserved0[1] = 1U;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID) ==
               0U);
    observation = baseline;
    observation.receipt.quality_verdict =
        SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_QUALITY_UNKNOWN;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_QUALITY_REJECTED) ==
               0U);
    observation = baseline;
    observation.receipt.quality_verdict =
        SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_QUALITY_REJECTED;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_QUALITY_REJECTED) ==
               0U);
    observation = baseline;
    observation.receipt.quality_verdict =
        (SafetySensorInputSourceCandidateQualityVerdict)3;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_QUALITY_REJECTED) ==
               0U);
    return 0U;
}

/*
 * 函数用途：验证公共 status 和 diag 位编码门禁。
 * 调用场景：检查必需状态缺失、额外状态位和任意非零诊断位时调用。
 * 关键约束：status 必须精确；诊断影响矩阵获批前 diag 必须为零。
 */
static uint32_t TestSafetySensorInput_StatusAndDiagnosticGates(void)
{
    SafetySensorInputSourceCandidateObservation baseline =
        TestSafetySensorInput_MakeValidObservation();
    SafetySensorInputSourceCandidateObservation observation;

    observation = baseline;
    observation.snapshot.safety_status &=
        (uint16_t)(~SENSOR_SAFE_STATUS_MEASURE_STABLE);
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID) ==
               0U);
    observation = baseline;
    observation.snapshot.safety_status |= (uint16_t)(1U << 15U);
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID) ==
               0U);
    observation = baseline;
    observation.snapshot.safety_diag =
        (uint16_t)SENSOR_SAFE_DIAG_LOW_SIGNAL_QUALITY;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID) ==
               0U);
    observation = baseline;
    observation.snapshot.safety_diag =
        (uint16_t)SENSOR_SAFE_DIAG_POWER_INVALID;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID) ==
               0U);
    observation = baseline;
    observation.snapshot.safety_diag |= (uint16_t)(1U << 15U);
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID) ==
               0U);
    return 0U;
}

/*
 * 函数用途：验证接收时间顺序、过期边界和有效年龄重算。
 * 调用场景：扰动快照与 receipt 的时间字段时调用。
 * 关键约束：有效期采用半开区间，有效年龄必须一致且不超过 uint32_t。
 */
static uint32_t TestSafetySensorInput_TimeAndAgeGates(void)
{
    SafetySensorInputSourceCandidateObservation baseline =
        TestSafetySensorInput_MakeValidObservation();
    SafetySensorInputSourceCandidateObservation observation;

    observation = baseline;
    observation.snapshot.rx_sof_time_ms =
        observation.snapshot.rx_complete_time_ms + UINT64_C(1);
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID) ==
               0U);
    observation = baseline;
    observation.receipt.observed_at_ms =
        observation.snapshot.rx_complete_time_ms - UINT64_C(1);
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID) ==
               0U);
    observation = baseline;
    observation.receipt.observed_at_ms =
        observation.snapshot.expire_time_ms;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID) ==
               0U);
    observation = baseline;
    observation.receipt.observed_at_ms =
        observation.snapshot.expire_time_ms + UINT64_C(1);
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID) ==
               0U);
    observation = baseline;
    observation.snapshot.effective_age_ms++;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID) ==
               0U);

    observation = baseline;
    observation.snapshot.rx_sof_time_ms = UINT64_C(9);
    observation.snapshot.rx_complete_time_ms = UINT64_C(10);
    observation.receipt.observed_at_ms = UINT64_C(20);
    observation.snapshot.expire_time_ms = UINT64_C(21);
    observation.snapshot.effective_age_ms = 21U;
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID) ==
               0U);

    observation = baseline;
    observation.snapshot.data_age_ms = 0U;
    observation.snapshot.rx_sof_time_ms = UINT64_C(1);
    observation.snapshot.rx_complete_time_ms = UINT64_C(1);
    observation.receipt.observed_at_ms =
        (uint64_t)UINT32_MAX + UINT64_C(2);
    observation.snapshot.expire_time_ms =
        observation.receipt.observed_at_ms + UINT64_C(1);
    TEST_CHECK(TestSafetySensorInput_ExpectFailure(
                   &observation,
                   SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID) ==
               0U);
    return 0U;
}

/*
 * 函数用途：按固定顺序执行传感器输入投影全部主机向量。
 * 调用场景：由候选检查器编译并启动独立 host 测试程序时调用。
 * 关键约束：首个失败行号用于诊断输出，失败返回非零，成功输出固定文本。
 */
int main(void)
{
    uint32_t failure_line;

    failure_line = TestSafetySensorInput_ProductProjection();
    if (failure_line == 0U) {
        failure_line = TestSafetySensorInput_PositiveProjection();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetySensorInput_ArgumentAndOverlapGate();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetySensorInput_IdentityAndCrcGates();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetySensorInput_PayloadGates();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetySensorInput_CounterAndGenerationGates();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetySensorInput_ReceiptAndQualityGates();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetySensorInput_StatusAndDiagnosticGates();
    }
    if (failure_line == 0U) {
        failure_line = TestSafetySensorInput_TimeAndAgeGates();
    }
    if (failure_line != 0U) {
        (void)printf("safety sensor input source test failed at line %lu\n",
                     (unsigned long)failure_line);
        return 1;
    }

    (void)printf("safety sensor input source test passed\n");
    return 0;
}
