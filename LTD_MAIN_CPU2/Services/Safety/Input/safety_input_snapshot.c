/*
 * 模块职责：校验传感器、位置和运动观察，并以纯整数运算构造和复核界位安全测量候选复合输入。
 * 时间边界：三路值必须来自同一 boot/session/time-domain，并在组合时满足年龄和两两偏斜上限。
 * 集成边界：本模块只解码冻结 SensorSafe 值，不调用 Monitor、编码器、电机或硬件，不签发具有授权含义的 receipt。
 */
#include "../Internal/Input/safety_input_snapshot_internal.h"
#include "../Internal/Core/safety_value_helpers_internal.h"

#include "../../Sensor/Protocols/SensorSafe/Core/sensor_safe_crc32c.h"
#include "../../Sensor/Protocols/SensorSafe/Profiles/sensor_safe_profile_dm4.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "conditional_logic.h"

/* CRC 规范化序列包含三十四个 32 位字段和十个 64 位字段。 */
#define SAFETY_INPUT_CRC_U32_COUNT 34UL
#define SAFETY_INPUT_CRC_U64_COUNT 10UL
#define SAFETY_INPUT_CRC_BYTE_COUNT \
    ((SAFETY_INPUT_CRC_U32_COUNT * 4UL) + \
     (SAFETY_INPUT_CRC_U64_COUNT * 8UL))
/* 本地 generation 的倒数第二个值只用于失效终态，不得签发可消费快照。 */
#define SAFETY_INPUT_GENERATION_TERMINAL (UINT32_MAX - 1U)
#define SAFETY_SENSOR_SOURCE_REQUIRED_STATUS \
    (SENSOR_SAFE_STATUS_SNAPSHOT_COHERENT | \
     SENSOR_SAFE_STATUS_DATA_VALID | \
     SENSOR_SAFE_STATUS_MODE_MATCH | \
     SENSOR_SAFE_STATUS_STREAM_ACTIVE | \
     SENSOR_SAFE_STATUS_CONFIG_MATCH | \
     SENSOR_SAFE_STATUS_SELF_TEST_OK | \
     SENSOR_SAFE_STATUS_MEASURE_STABLE)

_Static_assert(sizeof(SafetyInputSnapshot) ==
                   SAFETY_INPUT_SNAPSHOT_STRUCT_SIZE,
               "safety input snapshot schema layout changed");
_Static_assert(offsetof(SafetyInputSnapshot, schema_version) == 0UL,
               "safety input schema_version offset changed");
_Static_assert(offsetof(SafetyInputSnapshot, struct_size) == 4UL,
               "safety input struct_size offset changed");
_Static_assert(offsetof(SafetyInputSnapshot, content_crc32c) == 8UL,
               "safety input content_crc32c offset changed");
_Static_assert(offsetof(SafetyInputSnapshot, content_crc32c_inverse) == 12UL,
               "safety input content_crc32c_inverse offset changed");
_Static_assert(offsetof(SafetyInputSnapshot, config_generation) == 16UL,
               "safety input config_generation offset changed");
_Static_assert(offsetof(SafetyInputSnapshot, config_crc32c) == 20UL,
               "safety input config_crc32c offset changed");
_Static_assert(offsetof(SafetyInputSnapshot, boot_incarnation_id) == 24UL,
               "safety input boot_incarnation_id offset changed");
_Static_assert(offsetof(SafetyInputSnapshot,
                        safety_session_epoch_id) == 32UL,
               "safety input safety_session_epoch_id offset changed");
_Static_assert(offsetof(SafetyInputSnapshot, time_domain_id) == 40UL,
               "safety input time_domain_id offset changed");
_Static_assert(offsetof(SafetyInputSnapshot, sensor_generation) == 44UL,
               "safety input sensor_generation offset changed");
_Static_assert(offsetof(SafetyInputSnapshot,
                        sensor_value_receipt_tag) == 48UL,
               "safety input sensor_value_receipt_tag offset changed");
_Static_assert(offsetof(SafetyInputSnapshot, sensor_sample_counter) == 52UL,
               "safety input sensor_sample_counter offset changed");
_Static_assert(offsetof(SafetyInputSnapshot, frequency_hz_x1000) == 56UL,
               "safety input frequency_hz_x1000 offset changed");
_Static_assert(offsetof(SafetyInputSnapshot,
                        frequency_unit_contract_id) == 60UL,
               "safety input frequency_unit_contract_id offset changed");
_Static_assert(offsetof(SafetyInputSnapshot, sensor_data_age_ms) == 64UL,
               "safety input sensor_data_age_ms offset changed");
_Static_assert(offsetof(SafetyInputSnapshot, sensor_rx_sof_time_ms) == 72UL,
               "safety input sensor_rx_sof_time_ms offset changed");
_Static_assert(offsetof(SafetyInputSnapshot,
                        sensor_rx_complete_time_ms) == 80UL,
               "safety input sensor_rx_complete_time_ms offset changed");
_Static_assert(offsetof(SafetyInputSnapshot, sensor_sample_time_ms) == 88UL,
               "safety input sensor_sample_time_ms offset changed");
_Static_assert(offsetof(SafetyInputSnapshot,
                        sensor_effective_age_ms) == 96UL,
               "safety input sensor_effective_age_ms offset changed");
_Static_assert(offsetof(SafetyInputSnapshot, position_raw_count) == 100UL,
               "safety input position_raw_count offset changed");
_Static_assert(offsetof(SafetyInputSnapshot, position_generation) == 104UL,
               "safety input position_generation offset changed");
_Static_assert(offsetof(SafetyInputSnapshot,
                        position_value_receipt_tag) == 108UL,
               "safety input position_value_receipt_tag offset changed");
_Static_assert(offsetof(SafetyInputSnapshot,
                        position_capture_time_ms) == 112UL,
               "safety input position_capture_time_ms offset changed");
_Static_assert(offsetof(SafetyInputSnapshot, position_age_ms) == 120UL,
               "safety input position_age_ms offset changed");
_Static_assert(offsetof(SafetyInputSnapshot, motion_generation) == 124UL,
               "safety input motion_generation offset changed");
_Static_assert(offsetof(SafetyInputSnapshot, motion_fact_receipt_tag) == 128UL,
               "safety input motion_fact_receipt_tag offset changed");
_Static_assert(offsetof(SafetyInputSnapshot,
                        motion_accepted_action_receipt_tag) == 132UL,
               "safety input motion_accepted_action_receipt_tag offset changed");
_Static_assert(offsetof(SafetyInputSnapshot,
                        motion_applied_action_receipt_tag) == 136UL,
               "safety input motion_applied_action_receipt_tag offset changed");
_Static_assert(offsetof(SafetyInputSnapshot, motion_direction) == 140UL,
               "safety input motion_direction offset changed");
_Static_assert(offsetof(SafetyInputSnapshot, motion_speed_x100) == 144UL,
               "safety input motion_speed_x100 offset changed");
_Static_assert(offsetof(SafetyInputSnapshot,
                        motion_capture_time_ms) == 152UL,
               "safety input motion_capture_time_ms offset changed");
_Static_assert(offsetof(SafetyInputSnapshot, motion_age_ms) == 160UL,
               "safety input motion_age_ms offset changed");
_Static_assert(offsetof(SafetyInputSnapshot, assembled_at_ms) == 168UL,
               "safety input assembled_at_ms offset changed");
_Static_assert(offsetof(SafetyInputSnapshot,
                        sensor_input_max_age_ms) == 176UL,
               "safety input sensor_input_max_age_ms offset changed");
_Static_assert(offsetof(SafetyInputSnapshot, position_max_age_ms) == 180UL,
               "safety input position_max_age_ms offset changed");
_Static_assert(offsetof(SafetyInputSnapshot, motion_max_age_ms) == 184UL,
               "safety input motion_max_age_ms offset changed");
_Static_assert(offsetof(SafetyInputSnapshot, max_input_skew_ms) == 188UL,
               "safety input max_input_skew_ms offset changed");
_Static_assert(offsetof(SafetyInputSnapshot,
                        position_min_raw_count) == 192UL,
               "safety input position_min_raw_count offset changed");
_Static_assert(offsetof(SafetyInputSnapshot,
                        position_max_raw_count) == 196UL,
               "safety input position_max_raw_count offset changed");
_Static_assert(offsetof(SafetyInputSnapshot,
                        maximum_motion_speed_x100) == 200UL,
               "safety input maximum_motion_speed_x100 offset changed");
_Static_assert(offsetof(SafetyInputSnapshot, post_stop_required) == 204UL,
               "safety input post_stop_required offset changed");
_Static_assert(offsetof(SafetyInputSnapshot,
                        post_stop_counter_present) == 208UL,
               "safety input post_stop_counter_present offset changed");
_Static_assert(offsetof(SafetyInputSnapshot,
                        post_stop_barrier_sample_counter) == 212UL,
               "safety input post_stop_barrier_sample_counter offset changed");
_Static_assert(offsetof(SafetyInputSnapshot, stop_receipt_tag) == 216UL,
               "safety input stop_receipt_tag offset changed");
_Static_assert(offsetof(SafetyInputSnapshot, stop_confirmed_at_ms) == 224UL,
               "safety input stop_confirmed_at_ms offset changed");
_Static_assert(offsetof(SafetyInputSnapshot,
                        post_stop_input_deadline_ms) == 232UL,
               "safety input post_stop_input_deadline_ms offset changed");

/* 复合输入校验时使用的派生时间值。 */
typedef struct {
    uint64_t sensor_sample_time_ms;
    uint32_t sensor_effective_age_ms;
    uint32_t position_age_ms;
    uint32_t motion_age_ms;
} SafetyInputDerivedTimes;

/*
 * 函数用途：计算两个同域无符号时刻的绝对差。
 * 调用场景：复合输入校验三路捕获时刻两两偏斜时调用。
 * 关键约束：先比较后相减以避免下溢；调用方先保证时域身份一致。
 */
static uint64_t SafetyInputSnapshot_AbsoluteDifference(
    uint64_t left,
    uint64_t right)
{
    return (left >= right) ? (left - right) : (right - left);
}

/*
 * 函数用途：检查 32 位身份或序号是否避开未初始化值和全 1 非法值。
 * 调用场景：校验时域、代次、样本序号和回执标签时调用。
 * 关键约束：只判断保留值，不证明该值由正式 authority 签发。
 */
static bool SafetyInputSnapshot_IsLiveU32(uint32_t value)
{
    return (value != 0U) && (value != UINT32_MAX);
}

/*
 * 函数用途：检查 64 位 boot/session 身份是否避开未初始化值和耗尽终值。
 * 调用场景：校验组合上下文与三路来源身份前调用。
 * 关键约束：只判断保留值，不证明身份的新鲜度或签发权威。
 */
static bool SafetyInputSnapshot_IsLiveU64(uint64_t value)
{
    return (value != UINT64_C(0)) && (value != UINT64_MAX);
}

/*
 * 函数用途：校验单个来源的 boot/session/time-domain 是否匹配组合上下文。
 * 调用场景：分别复核传感器、位置和运动来源身份时调用。
 * 关键约束：三项必须逐值相等；不接受隐式转换或跨上下文复用。
 */
static bool SafetyInputSnapshot_SourceIdentityMatches(
    const SafetyInputAssemblyContext *context,
    uint64_t boot_incarnation_id,
    uint64_t capture_epoch_id,
    uint32_t time_domain_id)
{
    return (boot_incarnation_id == context->boot_incarnation_id) &&
           (capture_epoch_id == context->safety_session_epoch_id) &&
           (time_domain_id == context->time_domain_id);
}

/*
 * 函数用途：校验双读 generation 属于同一份稳定且未耗尽的来源副本。
 * 调用场景：复核三路来源读取未发生撕裂时调用。
 * 关键约束：代次必须非保留值、非终止值且前后完全相等。
 */
static bool SafetyInputSnapshot_GenerationIsStable(
    uint32_t generation_before,
    uint32_t generation_after)
{
    return SafetyInputSnapshot_IsLiveU32(generation_before) &&
           (generation_before != SAFETY_INPUT_GENERATION_TERMINAL) &&
           (generation_before == generation_after);
}

/*
 * 函数用途：检查 Monitor 本地代次是否处于正常域。
 * 调用场景：校验传感器回执双读代次和快照 generation 时调用。
 * 关键约束：零值和大于 Monitor 正常上界的值均失败关闭。
 */
static bool SafetySensorSource_IsNormalLocalCounter(uint32_t value)
{
    return (value != 0U) &&
           (value <= SENSOR_SAFE_MONITOR_GENERATION_MAX_NORMAL);
}

/*
 * 函数用途：检查 SensorSafe 运行流计数是否处于正常域。
 * 调用场景：校验 stream_seq 和 sample_counter 时调用。
 * 关键约束：零值、终止值及超过正常上界的值均不得投影。
 */
static bool SafetySensorSource_IsNormalStreamCounter(uint32_t value)
{
    return (value != SENSOR_SAFE_RUNTIME_SEQUENCE_INVALID) &&
           (value <= SENSOR_SAFE_RUNTIME_SEQUENCE_MAX_NORMAL);
}

/*
 * 函数用途：检查期望端点地址可作为独立传感器来源。
 * 调用场景：绑定回执与 SensorSafe 快照来源地址前调用。
 * 关键约束：零地址、CPU2 本机地址和广播地址均拒绝。
 */
static bool SafetySensorSource_SourceAddressIsValid(uint8_t source_address)
{
    return (source_address != 0U) &&
           (source_address != SENSOR_SAFE_CPU2_ADDRESS) &&
           (source_address != 0xFFU);
}

/*
 * 函数用途：检查 Profile 键是否精确指向 DM4 Level/Water 合同。
 * 调用场景：验证回执冻结的期望 Profile 身份时调用。
 * 关键约束：四个键字段必须全部精确匹配，不接受兼容或回退 Profile。
 */
static bool SafetySensorSource_ProfileIsLevelWater(
    const SensorSafeProfileKey *profile_key)
{
    return (profile_key->sensor_type == SENSOR_SAFE_DM4_SENSOR_TYPE) &&
           (profile_key->profile_id == SENSOR_SAFE_DM4_PROFILE_ID) &&
           (profile_key->profile_version ==
            SENSOR_SAFE_DM4_PROFILE_VERSION) &&
           (profile_key->safety_function_id ==
            SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER);
}

/*
 * 函数用途：比较两个四字段 Profile 键是否完全相同。
 * 调用场景：绑定 Monitor 快照与冻结回执时调用。
 * 关键约束：sensor type、profile id、版本和安全功能号均须一致。
 */
static bool SafetySensorSource_ProfileKeysEqual(
    const SensorSafeProfileKey *left_key,
    const SensorSafeProfileKey *right_key)
{
    return (left_key->sensor_type == right_key->sensor_type) &&
           (left_key->profile_id == right_key->profile_id) &&
           (left_key->profile_version == right_key->profile_version) &&
           (left_key->safety_function_id ==
            right_key->safety_function_id);
}

/*
 * 函数用途：检查固定 DM4 负载之后的快照尾部是否规范化为零。
 * 调用场景：在解码 44 字节 Level/Water 负载前调用。
 * 关键约束：扫描完整剩余缓冲区且不因首个非零字节提前退出。
 */
static bool SafetySensorSource_PayloadTailIsZero(
    const SensorSafeSnapshot *snapshot)
{
    size_t local_index;
    bool tail_is_zero = true;

    for (local_index = SENSOR_SAFE_DM4_PAYLOAD_LEN;
         local_index < SENSOR_SAFE_MAX_PROFILE_PAYLOAD_LEN;
         local_index++) {
        if (snapshot->profile_payload[local_index] != 0U) {
            tail_is_zero = false;
        }
    }

    return tail_is_zero;
}

/*
 * 函数用途：校验冻结 Monitor 回执的结果、质量、身份和双读代次。
 * 调用场景：投影函数复制单一观察值后首先调用。
 * 关键约束：仅显式 QUALITY_ACCEPTED 可通过，generation 必须前后一致。
 */
static SafetySensorSourceResult SafetySensorSource_ValidateReceipt(
    const SafetySensorSourceReadReceipt *receipt)
{
    if (receipt->monitor_result != SENSOR_SAFE_OK) {
        return SAFETY_SENSOR_SOURCE_RESULT_MONITOR_REJECTED;
    }
    if ((receipt->reserved0[0] != 0U) ||
        (receipt->reserved0[1] != 0U) ||
        (receipt->reserved0[2] != 0U)) {
        return SAFETY_SENSOR_SOURCE_RESULT_SNAPSHOT_INVALID;
    }
    if (receipt->quality_verdict !=
        SAFETY_SENSOR_SOURCE_QUALITY_ACCEPTED) {
        return SAFETY_SENSOR_SOURCE_RESULT_QUALITY_REJECTED;
    }
    if ((!SafetyInputSnapshot_IsLiveU64(
            receipt->boot_incarnation_id)) ||
        (!SafetyInputSnapshot_IsLiveU64(
            receipt->safety_session_epoch_id)) ||
        (!SafetyInputSnapshot_IsLiveU64(
            receipt->expected_session_id)) ||
        (!SafetyInputSnapshot_IsLiveU32(receipt->time_domain_id)) ||
        (!SafetySensorSource_SourceAddressIsValid(
            receipt->expected_source_address))) {
        return SAFETY_SENSOR_SOURCE_RESULT_IDENTITY_MISMATCH;
    }
    if ((!SafetySensorSource_IsNormalLocalCounter(
            receipt->generation_before)) ||
        (receipt->generation_before != receipt->generation_after) ||
        (!SafetyInputSnapshot_IsLiveU32(receipt->value_receipt_tag))) {
        return SAFETY_SENSOR_SOURCE_RESULT_SNAPSHOT_INVALID;
    }

    return SAFETY_SENSOR_SOURCE_RESULT_OK;
}

/*
 * 函数用途：校验 SensorSafe 快照与冻结回执的身份和运行状态绑定。
 * 调用场景：回执自身通过后、时间及负载校验前调用。
 * 关键约束：Profile、来源、会话、双 CRC、序号、状态和 generation 全部精确；诊断矩阵获批前只接受零诊断。
 */
static SafetySensorSourceResult SafetySensorSource_ValidateSnapshotIdentity(
    const SensorSafeSnapshot *snapshot,
    const SafetySensorSourceReadReceipt *receipt)
{
    if ((!SafetySensorSource_ProfileIsLevelWater(
            &receipt->expected_profile_key)) ||
        (!SafetySensorSource_ProfileKeysEqual(
            &snapshot->profile_key,
            &receipt->expected_profile_key)) ||
        (snapshot->source_address != receipt->expected_source_address) ||
        (snapshot->session_id != receipt->expected_session_id) ||
        (snapshot->profile_config_crc32 !=
         receipt->expected_profile_config_crc32) ||
        (snapshot->safety_param_crc32 !=
         receipt->expected_safety_param_crc32)) {
        return SAFETY_SENSOR_SOURCE_RESULT_IDENTITY_MISMATCH;
    }
    if ((!SafetySensorSource_IsNormalStreamCounter(
            snapshot->stream_seq)) ||
        (!SafetySensorSource_IsNormalStreamCounter(
            snapshot->sample_counter)) ||
        (snapshot->generation != receipt->generation_before) ||
        (!SafetySensorSource_IsNormalLocalCounter(snapshot->generation)) ||
        (snapshot->profile_payload_len != SENSOR_SAFE_DM4_PAYLOAD_LEN) ||
        (!SafetySensorSource_PayloadTailIsZero(snapshot)) ||
        (snapshot->safety_status !=
         SAFETY_SENSOR_SOURCE_REQUIRED_STATUS) ||
        (snapshot->safety_diag != 0U)) {
        return SAFETY_SENSOR_SOURCE_RESULT_SNAPSHOT_INVALID;
    }

    return SAFETY_SENSOR_SOURCE_RESULT_OK;
}

/*
 * 函数用途：重算快照有效年龄并检查接收时间顺序和半开过期边界。
 * 调用场景：身份绑定通过后、DM4 负载解码前调用。
 * 关键约束：有效年龄必须可表示为 uint32_t 且与快照冻结值完全相同。
 */
static SafetySensorSourceResult SafetySensorSource_ValidateTime(
    const SensorSafeSnapshot *snapshot,
    const SafetySensorSourceReadReceipt *receipt)
{
    uint64_t local_age_ms;
    uint64_t effective_age_ms;

    if ((snapshot->rx_sof_time_ms < (uint64_t)snapshot->data_age_ms) ||
        (snapshot->rx_sof_time_ms > snapshot->rx_complete_time_ms) ||
        (snapshot->rx_complete_time_ms > receipt->observed_at_ms) ||
        (receipt->observed_at_ms >= snapshot->expire_time_ms)) {
        return SAFETY_SENSOR_SOURCE_RESULT_TIME_INVALID;
    }

    local_age_ms = receipt->observed_at_ms - snapshot->rx_sof_time_ms;
    effective_age_ms = local_age_ms + (uint64_t)snapshot->data_age_ms;
    if ((effective_age_ms > UINT32_MAX) ||
        ((uint32_t)effective_age_ms != snapshot->effective_age_ms)) {
        return SAFETY_SENSOR_SOURCE_RESULT_TIME_INVALID;
    }

    return SAFETY_SENSOR_SOURCE_RESULT_OK;
}

/*
 * 函数用途：机械解码 DM4 负载并校验 Level/Water 必需字段。
 * 调用场景：回执、身份和时间门禁全部通过后调用。
 * 关键约束：只接受固定线格式，频率零值和全 1 保留值均拒绝。
 */
static SafetySensorSourceResult SafetySensorSource_DecodePayload(
    const SensorSafeSnapshot *snapshot,
    SensorSafeDm4Payload *payload)
{
    SensorSafeResult decode_result;

    (void)memset(payload, 0, sizeof(*payload));
    decode_result = SensorSafeProfileDm4_DecodePayload(
        snapshot->profile_payload,
        (size_t)snapshot->profile_payload_len,
        payload);
    if (((((
            ((
                (decode_result != SENSOR_SAFE_OK)) ? 1 : ((
                (SensorSafeProfileDm4_CheckStatusForFormat(payload,
                    SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER, snapshot->wire_format_version) != SENSOR_SAFE_OK)) ? 1 : 0))) != 0)) ? 1 : ((((
            ((
                ((payload->field_valid_mask & SENSOR_SAFE_DM4_LEVEL_REQUIRED_MASK) !=
                 SENSOR_SAFE_DM4_LEVEL_REQUIRED_MASK)) ? 1 : ((((
                ((
                    (payload->level_frequency_hz_x1000 == 0U)) ? 1 : ((
                    (payload->level_frequency_hz_x1000 == UINT32_MAX)) ? 1 : 0))) != 0)) ? 1 : 0))) != 0)) ? 1 : 0))) {
        return SAFETY_SENSOR_SOURCE_RESULT_PAYLOAD_INVALID;
    }

    return SAFETY_SENSOR_SOURCE_RESULT_OK;
}

/*
 * 函数用途：校验并投影一次冻结 SensorSafe 观察。
 * 调用场景：安全传感器端口完成 Monitor 双读后构造复合输入的传感器值副本。
 * 关键约束：只消费调用方冻结值；不读取 Monitor、Service、UART 或硬件，不签发 receipt。
 */
SafetySensorSourceResult SafetySensorSource_Project(
    const SafetySensorSourceObservation *observation,
    SafetyInputSensorSource *out_source)
{
    SafetySensorSourceObservation observation_copy;
    SafetyInputSensorSource candidate;
    SensorSafeDm4Payload payload;
    SafetySensorSourceResult result;

    if (out_source == NULL) {
        return SAFETY_SENSOR_SOURCE_RESULT_INVALID_ARGUMENT;
    }
    if ((observation != NULL) &&
        SafetyValue_ObjectsOverlap(
            (const uint8_t *)observation,
            sizeof(*observation),
            (const uint8_t *)out_source,
            sizeof(*out_source))) {
        return SAFETY_SENSOR_SOURCE_RESULT_INVALID_ARGUMENT;
    }

    (void)memset(out_source, 0, sizeof(*out_source));
    if (observation == NULL) {
        return SAFETY_SENSOR_SOURCE_RESULT_INVALID_ARGUMENT;
    }
    (void)memcpy(&observation_copy, observation, sizeof(observation_copy));

    result = SafetySensorSource_ValidateReceipt(&observation_copy.receipt);
    if (result != SAFETY_SENSOR_SOURCE_RESULT_OK) {
        return result;
    }
    result = SafetySensorSource_ValidateSnapshotIdentity(
        &observation_copy.snapshot,
        &observation_copy.receipt);
    if (result != SAFETY_SENSOR_SOURCE_RESULT_OK) {
        return result;
    }
    result = SafetySensorSource_ValidateTime(
        &observation_copy.snapshot,
        &observation_copy.receipt);
    if (result != SAFETY_SENSOR_SOURCE_RESULT_OK) {
        return result;
    }
    result = SafetySensorSource_DecodePayload(
        &observation_copy.snapshot,
        &payload);
    if (result != SAFETY_SENSOR_SOURCE_RESULT_OK) {
        return result;
    }

    (void)memset(&candidate, 0, sizeof(candidate));
    candidate.boot_incarnation_id =
        observation_copy.receipt.boot_incarnation_id;
    candidate.capture_epoch_id =
        observation_copy.receipt.safety_session_epoch_id;
    candidate.time_domain_id = observation_copy.receipt.time_domain_id;
    candidate.generation_before =
        observation_copy.receipt.generation_before;
    candidate.generation_after =
        observation_copy.receipt.generation_after;
    candidate.value_receipt_tag =
        observation_copy.receipt.value_receipt_tag;
    candidate.sample_counter = observation_copy.snapshot.sample_counter;
    candidate.frequency_hz_x1000 = payload.level_frequency_hz_x1000;
    candidate.frequency_unit_contract_id =
        SAFETY_INPUT_FREQUENCY_UNIT_HZ_X1000;
    candidate.data_age_ms = (uint32_t)observation_copy.snapshot.data_age_ms;
    candidate.rx_sof_time_ms = observation_copy.snapshot.rx_sof_time_ms;
    candidate.rx_complete_time_ms =
        observation_copy.snapshot.rx_complete_time_ms;
    candidate.quality_ok = 1U;

    (void)memcpy(out_source, &candidate, sizeof(candidate));
    return SAFETY_SENSOR_SOURCE_RESULT_OK;
}

/*
 * 函数用途：校验并投影一次冻结安全位置观察。
 * 调用场景：安全位置端口完成来源双读后构造复合输入的位置值副本。
 * 关键约束：只消费调用方纯值；不读取编码器、普通测量对象或全局状态，不签发 receipt。
 */
SafetyPositionSourceResult SafetyPositionSource_Project(
    const SafetyPositionSourceObservation *observation,
    SafetyInputPositionSource *out_source)
{
    SafetyPositionSourceObservation observation_copy;
    SafetyInputPositionSource candidate;

    if (out_source == NULL) {
        return SAFETY_POSITION_SOURCE_RESULT_INVALID_ARGUMENT;
    }
    if ((observation != NULL) &&
        SafetyValue_ObjectsOverlap(
            (const uint8_t *)observation,
            sizeof(*observation),
            (const uint8_t *)out_source,
            sizeof(*out_source))) {
        return SAFETY_POSITION_SOURCE_RESULT_INVALID_ARGUMENT;
    }

    (void)memset(out_source, 0, sizeof(*out_source));
    if (observation == NULL) {
        return SAFETY_POSITION_SOURCE_RESULT_INVALID_ARGUMENT;
    }
    (void)memcpy(&observation_copy, observation, sizeof(observation_copy));

    if ((!SafetyInputSnapshot_IsLiveU64(
            observation_copy.boot_incarnation_id)) ||
        (!SafetyInputSnapshot_IsLiveU64(
            observation_copy.safety_session_epoch_id)) ||
        (!SafetyInputSnapshot_IsLiveU32(observation_copy.time_domain_id))) {
        return SAFETY_POSITION_SOURCE_RESULT_IDENTITY_INVALID;
    }
    if ((!SafetyInputSnapshot_IsLiveU64(
            observation_copy.actual_position_source_identity)) ||
        (!SafetyInputSnapshot_IsLiveU64(
            observation_copy.expected_position_source_identity)) ||
        (observation_copy.actual_position_source_identity !=
         observation_copy.expected_position_source_identity)) {
        return SAFETY_POSITION_SOURCE_RESULT_SOURCE_MISMATCH;
    }
    if (!SafetyInputSnapshot_GenerationIsStable(
            observation_copy.generation_before,
            observation_copy.generation_after)) {
        return SAFETY_POSITION_SOURCE_RESULT_GENERATION_INVALID;
    }
    if (!SafetyInputSnapshot_IsLiveU32(
            observation_copy.value_receipt_tag)) {
        return SAFETY_POSITION_SOURCE_RESULT_RECEIPT_TAG_INVALID;
    }
    if (observation_copy.validity !=
        SAFETY_POSITION_SOURCE_VALIDITY_ACCEPTED) {
        return SAFETY_POSITION_SOURCE_RESULT_VALIDITY_REJECTED;
    }
    if ((observation_copy.reserved_zero[0] != 0U) ||
        (observation_copy.reserved_zero[1] != 0U)) {
        return SAFETY_POSITION_SOURCE_RESULT_RESERVED_INVALID;
    }
    if ((observation_copy.capture_time_ms >
         observation_copy.observed_at_ms) ||
        (observation_copy.observed_at_ms >=
         observation_copy.expire_time_ms)) {
        return SAFETY_POSITION_SOURCE_RESULT_TIME_INVALID;
    }

    (void)memset(&candidate, 0, sizeof(candidate));
    candidate.boot_incarnation_id = observation_copy.boot_incarnation_id;
    candidate.capture_epoch_id = observation_copy.safety_session_epoch_id;
    candidate.time_domain_id = observation_copy.time_domain_id;
    candidate.generation_before = observation_copy.generation_before;
    candidate.generation_after = observation_copy.generation_after;
    candidate.value_receipt_tag = observation_copy.value_receipt_tag;
    candidate.position_raw_count = observation_copy.position_raw_count;
    candidate.capture_time_ms = observation_copy.capture_time_ms;
    (void)memcpy(out_source, &candidate, sizeof(candidate));
    return SAFETY_POSITION_SOURCE_RESULT_OK;
}

/*
 * 函数用途：校验并投影一次冻结安全运动观察。
 * 调用场景：安全运动端口完成事实双读和动作标签绑定后构造复合输入的运动值副本。
 * 关键约束：只消费调用方纯值；不读取运动控制、硬件或全局状态，不签发动作 authority。
 */
SafetyMotionSourceResult SafetyMotionSource_Project(
    const SafetyMotionSourceObservation *observation,
    SafetyInputMotionSource *out_source)
{
    SafetyMotionSourceObservation observation_copy;
    SafetyInputMotionSource candidate;

    if (out_source == NULL) {
        return SAFETY_MOTION_SOURCE_RESULT_INVALID_ARGUMENT;
    }
    if ((observation != NULL) &&
        SafetyValue_ObjectsOverlap(
            (const uint8_t *)observation,
            sizeof(*observation),
            (const uint8_t *)out_source,
            sizeof(*out_source))) {
        return SAFETY_MOTION_SOURCE_RESULT_INVALID_ARGUMENT;
    }

    (void)memset(out_source, 0, sizeof(*out_source));
    if (observation == NULL) {
        return SAFETY_MOTION_SOURCE_RESULT_INVALID_ARGUMENT;
    }
    (void)memcpy(&observation_copy, observation, sizeof(observation_copy));

    if (observation_copy.reserved0 != 0U) {
        return SAFETY_MOTION_SOURCE_RESULT_OBSERVATION_INVALID;
    }
    if (observation_copy.validity !=
        SAFETY_MOTION_SOURCE_VALIDITY_ACCEPTED) {
        return SAFETY_MOTION_SOURCE_RESULT_VALIDITY_REJECTED;
    }
    if ((!SafetyInputSnapshot_IsLiveU64(
            observation_copy.boot_incarnation_id)) ||
        (!SafetyInputSnapshot_IsLiveU64(
            observation_copy.safety_session_epoch_id)) ||
        (!SafetyInputSnapshot_IsLiveU32(observation_copy.time_domain_id)) ||
        (!SafetyInputSnapshot_IsLiveU64(
            observation_copy.actual_motion_source_identity)) ||
        (!SafetyInputSnapshot_IsLiveU64(
            observation_copy.expected_motion_source_identity))) {
        return SAFETY_MOTION_SOURCE_RESULT_IDENTITY_MISMATCH;
    }
    if (observation_copy.actual_motion_source_identity !=
        observation_copy.expected_motion_source_identity) {
        return SAFETY_MOTION_SOURCE_RESULT_SOURCE_MISMATCH;
    }
    if (!SafetyInputSnapshot_GenerationIsStable(
            observation_copy.generation_before,
            observation_copy.generation_after)) {
        return SAFETY_MOTION_SOURCE_RESULT_GENERATION_INVALID;
    }
    if ((!SafetyInputSnapshot_IsLiveU32(
            observation_copy.fact_receipt_tag)) ||
        (!SafetyInputSnapshot_IsLiveU32(
            observation_copy.accepted_action_receipt_tag)) ||
        (!SafetyInputSnapshot_IsLiveU32(
            observation_copy.applied_action_receipt_tag)) ||
        (!SafetyInputSnapshot_IsLiveU32(
            observation_copy.expected_accepted_action_receipt_tag)) ||
        (!SafetyInputSnapshot_IsLiveU32(
            observation_copy.expected_applied_action_receipt_tag)) ||
        (observation_copy.accepted_action_receipt_tag !=
         observation_copy.expected_accepted_action_receipt_tag) ||
        (observation_copy.applied_action_receipt_tag !=
         observation_copy.expected_applied_action_receipt_tag)) {
        return SAFETY_MOTION_SOURCE_RESULT_RECEIPT_INVALID;
    }
    if ((observation_copy.capture_time_ms >
         observation_copy.observed_at_ms) ||
        (observation_copy.observed_at_ms >=
         observation_copy.expire_time_ms)) {
        return SAFETY_MOTION_SOURCE_RESULT_TIME_INVALID;
    }
    if (observation_copy.actual_direction ==
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) {
        if (observation_copy.actual_speed_x100 != 0U) {
            return SAFETY_MOTION_SOURCE_RESULT_MOTION_INVALID;
        }
    } else if ((observation_copy.actual_direction ==
                SAFETY_FIXED_FREQUENCY_DIRECTION_UP) ||
               (observation_copy.actual_direction ==
                SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN)) {
        if ((observation_copy.actual_speed_x100 == 0U) ||
            (observation_copy.actual_speed_x100 == UINT32_MAX)) {
            return SAFETY_MOTION_SOURCE_RESULT_MOTION_INVALID;
        }
    } else {
        return SAFETY_MOTION_SOURCE_RESULT_MOTION_INVALID;
    }

    (void)memset(&candidate, 0, sizeof(candidate));
    candidate.boot_incarnation_id = observation_copy.boot_incarnation_id;
    candidate.capture_epoch_id = observation_copy.safety_session_epoch_id;
    candidate.time_domain_id = observation_copy.time_domain_id;
    candidate.generation_before = observation_copy.generation_before;
    candidate.generation_after = observation_copy.generation_after;
    candidate.fact_receipt_tag = observation_copy.fact_receipt_tag;
    candidate.accepted_action_receipt_tag =
        observation_copy.accepted_action_receipt_tag;
    candidate.applied_action_receipt_tag =
        observation_copy.applied_action_receipt_tag;
    candidate.actual_direction = observation_copy.actual_direction;
    candidate.actual_speed_x100 = observation_copy.actual_speed_x100;
    candidate.capture_time_ms = observation_copy.capture_time_ms;
    (void)memcpy(out_source, &candidate, sizeof(candidate));
    return SAFETY_MOTION_SOURCE_RESULT_OK;
}

/*
 * 函数用途：校验冻结边界、来源标签和运动事实的值域关系。
 * 调用场景：完整身份和时间校验前，对复合输入纯值做基础复核。
 * 关键约束：不读取外部状态；任一非法值立即返回明确失败结果。
 */
static SafetyInputSnapshotResult SafetyInputSnapshot_ValidateValues(
    const SafetyInputAssembly *assembly)
{
    const SafetyInputAssemblyContext *context = &assembly->context;
    const SafetyInputSensorSource *sensor = &assembly->sensor;
    const SafetyInputPositionSource *position = &assembly->position;
    const SafetyInputMotionSource *motion = &assembly->motion;

    if ((sensor->quality_ok > 1U) ||
        (context->post_stop.required > 1U) ||
        (context->post_stop.counter_present > 1U)) {
        return SAFETY_INPUT_SNAPSHOT_RESULT_VALUE_ERROR;
    }
    if ((sensor->quality_ok == 0U) ||
        (!SafetyInputSnapshot_IsLiveU32(sensor->sample_counter)) ||
        (!SafetyInputSnapshot_IsLiveU32(sensor->value_receipt_tag)) ||
        (!SafetyInputSnapshot_IsLiveU32(position->value_receipt_tag)) ||
        (!SafetyInputSnapshot_IsLiveU32(motion->fact_receipt_tag)) ||
        (!SafetyInputSnapshot_IsLiveU32(
            motion->accepted_action_receipt_tag)) ||
        (!SafetyInputSnapshot_IsLiveU32(
            motion->applied_action_receipt_tag)) ||
        (sensor->frequency_hz_x1000 == 0U) ||
        (sensor->frequency_hz_x1000 == UINT32_MAX) ||
        (sensor->frequency_unit_contract_id !=
         SAFETY_INPUT_FREQUENCY_UNIT_HZ_X1000) ||
        (context->sensor_input_max_age_ms == 0U) ||
        (context->sensor_input_max_age_ms == UINT32_MAX) ||
        (context->position_max_age_ms == 0U) ||
        (context->position_max_age_ms == UINT32_MAX) ||
        (context->motion_max_age_ms == 0U) ||
        (context->motion_max_age_ms == UINT32_MAX) ||
        (context->max_input_skew_ms == UINT32_MAX) ||
        (context->maximum_motion_speed_x100 == 0U) ||
        (context->maximum_motion_speed_x100 == UINT32_MAX) ||
        (context->position_min_raw_count >=
         context->position_max_raw_count) ||
        (position->position_raw_count <
         context->position_min_raw_count) ||
        (position->position_raw_count >
         context->position_max_raw_count)) {
        return SAFETY_INPUT_SNAPSHOT_RESULT_VALUE_ERROR;
    }

    if ((motion->actual_direction !=
         SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) &&
        (motion->actual_direction !=
         SAFETY_FIXED_FREQUENCY_DIRECTION_UP) &&
        (motion->actual_direction !=
         SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN)) {
        return SAFETY_INPUT_SNAPSHOT_RESULT_VALUE_ERROR;
    }
    if (((motion->actual_direction ==
          SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) &&
         (motion->actual_speed_x100 != 0U)) ||
        ((motion->actual_direction !=
          SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) &&
         ((motion->actual_speed_x100 == 0U) ||
          (motion->actual_speed_x100 >
           context->maximum_motion_speed_x100)))) {
        return SAFETY_INPUT_SNAPSHOT_RESULT_VALUE_ERROR;
    }

    return SAFETY_INPUT_SNAPSHOT_RESULT_OK;
}

/*
 * 函数用途：校验来源身份、双读代次、三路时间关系和停稳后屏障。
 * 调用场景：构造快照以及消费前重建语义复核时共同调用。
 * 关键约束：所有 deadline 采用半开边界；失败不得产生部分派生结果。
 */
static SafetyInputSnapshotResult SafetyInputSnapshot_ValidateAssembly(
    const SafetyInputAssembly *assembly,
    SafetyInputDerivedTimes *derived)
{
    const SafetyInputAssemblyContext *context = &assembly->context;
    const SafetyInputSensorSource *sensor = &assembly->sensor;
    const SafetyInputPositionSource *position = &assembly->position;
    const SafetyInputMotionSource *motion = &assembly->motion;
    uint64_t sensor_age;
    uint64_t position_age;
    uint64_t motion_age;
    SafetyInputSnapshotResult result;

    if ((!SafetyInputSnapshot_IsLiveU64(context->boot_incarnation_id)) ||
        (!SafetyInputSnapshot_IsLiveU64(
            context->safety_session_epoch_id)) ||
        (!SafetyInputSnapshot_IsLiveU32(context->time_domain_id)) ||
        (!SafetyInputSnapshot_IsLiveU32(context->config_generation)) ||
        (!SafetyInputSnapshot_SourceIdentityMatches(
            context,
            sensor->boot_incarnation_id,
            sensor->capture_epoch_id,
            sensor->time_domain_id)) ||
        (!SafetyInputSnapshot_SourceIdentityMatches(
            context,
            position->boot_incarnation_id,
            position->capture_epoch_id,
            position->time_domain_id)) ||
        (!SafetyInputSnapshot_SourceIdentityMatches(
            context,
            motion->boot_incarnation_id,
            motion->capture_epoch_id,
            motion->time_domain_id))) {
        return SAFETY_INPUT_SNAPSHOT_RESULT_IDENTITY_ERROR;
    }

    if ((!SafetyInputSnapshot_GenerationIsStable(
            sensor->generation_before,
            sensor->generation_after)) ||
        (!SafetyInputSnapshot_GenerationIsStable(
            position->generation_before,
            position->generation_after)) ||
        (!SafetyInputSnapshot_GenerationIsStable(
            motion->generation_before,
            motion->generation_after))) {
        return SAFETY_INPUT_SNAPSHOT_RESULT_SOURCE_TORN;
    }

    result = SafetyInputSnapshot_ValidateValues(assembly);
    if (result != SAFETY_INPUT_SNAPSHOT_RESULT_OK) {
        return result;
    }

    if ((sensor->rx_sof_time_ms < (uint64_t)sensor->data_age_ms) ||
        (sensor->rx_complete_time_ms < sensor->rx_sof_time_ms) ||
        (context->assembled_at_ms < sensor->rx_complete_time_ms) ||
        (context->assembled_at_ms < position->capture_time_ms) ||
        (context->assembled_at_ms < motion->capture_time_ms)) {
        return SAFETY_INPUT_SNAPSHOT_RESULT_TIME_ERROR;
    }

    derived->sensor_sample_time_ms =
        sensor->rx_sof_time_ms - (uint64_t)sensor->data_age_ms;
    sensor_age = context->assembled_at_ms -
                 derived->sensor_sample_time_ms;
    position_age = context->assembled_at_ms - position->capture_time_ms;
    motion_age = context->assembled_at_ms - motion->capture_time_ms;
    if ((sensor_age > (uint64_t)context->sensor_input_max_age_ms) ||
        (position_age > (uint64_t)context->position_max_age_ms) ||
        (motion_age > (uint64_t)context->motion_max_age_ms)) {
        return SAFETY_INPUT_SNAPSHOT_RESULT_STALE;
    }

    if ((SafetyInputSnapshot_AbsoluteDifference(
            derived->sensor_sample_time_ms,
            position->capture_time_ms) >
         (uint64_t)context->max_input_skew_ms) ||
        (SafetyInputSnapshot_AbsoluteDifference(
            derived->sensor_sample_time_ms,
            motion->capture_time_ms) >
         (uint64_t)context->max_input_skew_ms) ||
        (SafetyInputSnapshot_AbsoluteDifference(
            position->capture_time_ms,
            motion->capture_time_ms) >
         (uint64_t)context->max_input_skew_ms)) {
        return SAFETY_INPUT_SNAPSHOT_RESULT_SKEW;
    }

    if (context->post_stop.required == 0U) {
        if ((context->post_stop.counter_present != 0U) ||
            (context->post_stop.barrier_sample_counter != 0U) ||
            (context->post_stop.stop_receipt_tag != 0U) ||
            (context->post_stop.stop_confirmed_at_ms != UINT64_C(0)) ||
            (context->post_stop.input_deadline_ms != UINT64_C(0))) {
            return SAFETY_INPUT_SNAPSHOT_RESULT_POST_STOP_REJECTED;
        }
    } else {
        if ((!SafetyInputSnapshot_IsLiveU32(
                context->post_stop.stop_receipt_tag)) ||
            (context->post_stop.stop_confirmed_at_ms == UINT64_MAX) ||
            (context->post_stop.input_deadline_ms == UINT64_MAX) ||
            (context->post_stop.stop_confirmed_at_ms >=
             context->post_stop.input_deadline_ms) ||
            (context->assembled_at_ms >=
             context->post_stop.input_deadline_ms) ||
            (derived->sensor_sample_time_ms <=
             context->post_stop.stop_confirmed_at_ms) ||
            (position->capture_time_ms <=
             context->post_stop.stop_confirmed_at_ms) ||
            (motion->capture_time_ms <=
             context->post_stop.stop_confirmed_at_ms)) {
            return SAFETY_INPUT_SNAPSHOT_RESULT_POST_STOP_REJECTED;
        }
        if (context->post_stop.counter_present != 0U) {
            if ((!SafetyInputSnapshot_IsLiveU32(
                    context->post_stop.barrier_sample_counter)) ||
                (sensor->sample_counter <=
                 context->post_stop.barrier_sample_counter)) {
                return SAFETY_INPUT_SNAPSHOT_RESULT_POST_STOP_REJECTED;
            }
        } else if (context->post_stop.barrier_sample_counter != 0U) {
            return SAFETY_INPUT_SNAPSHOT_RESULT_POST_STOP_REJECTED;
        } else { /* No action. */ }
    }

    derived->sensor_effective_age_ms = (uint32_t)sensor_age;
    derived->position_age_ms = (uint32_t)position_age;
    derived->motion_age_ms = (uint32_t)motion_age;
    return SAFETY_INPUT_SNAPSHOT_RESULT_OK;
}

/*
 * 函数用途：按冻结字段顺序计算复合输入内容 CRC32C。
 * 调用场景：快照构造封印和消费前完整性复核时调用。
 * 关键约束：不计算结构填充字节；字段顺序和字节数必须与 schema 同步。
 */
static uint32_t SafetyInputSnapshot_CalculateCrc(
    const SafetyInputSnapshot *snapshot)
{
    uint8_t bytes[SAFETY_INPUT_CRC_BYTE_COUNT];
    size_t offset = 0U;

    SafetyValue_AppendU32Le(bytes, &offset, snapshot->schema_version);
    SafetyValue_AppendU32Le(bytes, &offset, snapshot->struct_size);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->config_generation);
    SafetyValue_AppendU32Le(bytes, &offset, snapshot->config_crc32c);
    SafetyValue_AppendU64Le(
        bytes, &offset, snapshot->boot_incarnation_id);
    SafetyValue_AppendU64Le(
        bytes, &offset, snapshot->safety_session_epoch_id);
    SafetyValue_AppendU32Le(bytes, &offset, snapshot->time_domain_id);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->sensor_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->sensor_value_receipt_tag);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->sensor_sample_counter);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->frequency_hz_x1000);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->frequency_unit_contract_id);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->sensor_data_age_ms);
    SafetyValue_AppendU64Le(
        bytes, &offset, snapshot->sensor_rx_sof_time_ms);
    SafetyValue_AppendU64Le(
        bytes, &offset, snapshot->sensor_rx_complete_time_ms);
    SafetyValue_AppendU64Le(
        bytes, &offset, snapshot->sensor_sample_time_ms);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->sensor_effective_age_ms);
    SafetyValue_AppendU32Le(
        bytes, &offset, (uint32_t)snapshot->position_raw_count);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->position_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->position_value_receipt_tag);
    SafetyValue_AppendU64Le(
        bytes, &offset, snapshot->position_capture_time_ms);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->position_age_ms);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->motion_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->motion_fact_receipt_tag);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->motion_accepted_action_receipt_tag);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->motion_applied_action_receipt_tag);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->motion_direction);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->motion_speed_x100);
    SafetyValue_AppendU64Le(
        bytes, &offset, snapshot->motion_capture_time_ms);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->motion_age_ms);
    SafetyValue_AppendU64Le(
        bytes, &offset, snapshot->assembled_at_ms);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->sensor_input_max_age_ms);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->position_max_age_ms);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->motion_max_age_ms);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->max_input_skew_ms);
    SafetyValue_AppendU32Le(
        bytes, &offset, (uint32_t)snapshot->position_min_raw_count);
    SafetyValue_AppendU32Le(
        bytes, &offset, (uint32_t)snapshot->position_max_raw_count);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->maximum_motion_speed_x100);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->post_stop_required);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->post_stop_counter_present);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->post_stop_barrier_sample_counter);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->stop_receipt_tag);
    SafetyValue_AppendU64Le(
        bytes, &offset, snapshot->stop_confirmed_at_ms);
    SafetyValue_AppendU64Le(
        bytes, &offset, snapshot->post_stop_input_deadline_ms);

    return SensorSafeCrc32c_Calculate(bytes, offset);
}

/*
 * 函数用途：从冻结快照重建纯校验输入并复用构造期语义规则。
 * 调用场景：`SafetyInputSnapshot_IsValid()` 在 CRC 复核前调用。
 * 关键约束：只使用快照局部值，不读取端口、普通全局或硬件状态。
 */
static SafetyInputSnapshotResult SafetyInputSnapshot_RevalidateFields(
    const SafetyInputSnapshot *snapshot)
{
    SafetyInputAssembly assembly;
    SafetyInputDerivedTimes derived;
    SafetyFixedFrequencyDirection actual_direction;
    SafetyInputSnapshotResult result;

    if ((snapshot->schema_version !=
         SAFETY_INPUT_SNAPSHOT_SCHEMA_VERSION) ||
        (snapshot->struct_size != SAFETY_INPUT_SNAPSHOT_STRUCT_SIZE) ||
        (snapshot->post_stop_required > 1U) ||
        (snapshot->post_stop_counter_present > 1U)) {
        return SAFETY_INPUT_SNAPSHOT_RESULT_INTEGRITY_ERROR;
    }

    if (snapshot->motion_direction ==
        (uint32_t)SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) {
        actual_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    } else if (snapshot->motion_direction ==
               (uint32_t)SAFETY_FIXED_FREQUENCY_DIRECTION_UP) {
        actual_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_UP;
    } else if (snapshot->motion_direction ==
               (uint32_t)SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN) {
        actual_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN;
    } else {
        return SAFETY_INPUT_SNAPSHOT_RESULT_INTEGRITY_ERROR;
    }

    (void)memset(&assembly, 0, sizeof(assembly));
    assembly.context.boot_incarnation_id = snapshot->boot_incarnation_id;
    assembly.context.safety_session_epoch_id =
        snapshot->safety_session_epoch_id;
    assembly.context.time_domain_id = snapshot->time_domain_id;
    assembly.context.config_generation = snapshot->config_generation;
    assembly.context.config_crc32c = snapshot->config_crc32c;
    assembly.context.assembled_at_ms = snapshot->assembled_at_ms;
    assembly.context.sensor_input_max_age_ms =
        snapshot->sensor_input_max_age_ms;
    assembly.context.position_max_age_ms = snapshot->position_max_age_ms;
    assembly.context.motion_max_age_ms = snapshot->motion_max_age_ms;
    assembly.context.max_input_skew_ms = snapshot->max_input_skew_ms;
    assembly.context.position_min_raw_count =
        snapshot->position_min_raw_count;
    assembly.context.position_max_raw_count =
        snapshot->position_max_raw_count;
    assembly.context.maximum_motion_speed_x100 =
        snapshot->maximum_motion_speed_x100;
    assembly.context.post_stop.required =
        (uint8_t)snapshot->post_stop_required;
    assembly.context.post_stop.counter_present =
        (uint8_t)snapshot->post_stop_counter_present;
    assembly.context.post_stop.barrier_sample_counter =
        snapshot->post_stop_barrier_sample_counter;
    assembly.context.post_stop.stop_receipt_tag = snapshot->stop_receipt_tag;
    assembly.context.post_stop.stop_confirmed_at_ms =
        snapshot->stop_confirmed_at_ms;
    assembly.context.post_stop.input_deadline_ms =
        snapshot->post_stop_input_deadline_ms;

    assembly.sensor.boot_incarnation_id = snapshot->boot_incarnation_id;
    assembly.sensor.capture_epoch_id = snapshot->safety_session_epoch_id;
    assembly.sensor.time_domain_id = snapshot->time_domain_id;
    assembly.sensor.generation_before = snapshot->sensor_generation;
    assembly.sensor.generation_after = snapshot->sensor_generation;
    assembly.sensor.value_receipt_tag = snapshot->sensor_value_receipt_tag;
    assembly.sensor.sample_counter = snapshot->sensor_sample_counter;
    assembly.sensor.frequency_hz_x1000 = snapshot->frequency_hz_x1000;
    assembly.sensor.frequency_unit_contract_id =
        snapshot->frequency_unit_contract_id;
    assembly.sensor.data_age_ms = snapshot->sensor_data_age_ms;
    assembly.sensor.rx_sof_time_ms = snapshot->sensor_rx_sof_time_ms;
    assembly.sensor.rx_complete_time_ms =
        snapshot->sensor_rx_complete_time_ms;
    assembly.sensor.quality_ok = 1U;

    assembly.position.boot_incarnation_id = snapshot->boot_incarnation_id;
    assembly.position.capture_epoch_id = snapshot->safety_session_epoch_id;
    assembly.position.time_domain_id = snapshot->time_domain_id;
    assembly.position.generation_before = snapshot->position_generation;
    assembly.position.generation_after = snapshot->position_generation;
    assembly.position.value_receipt_tag =
        snapshot->position_value_receipt_tag;
    assembly.position.position_raw_count = snapshot->position_raw_count;
    assembly.position.capture_time_ms = snapshot->position_capture_time_ms;

    assembly.motion.boot_incarnation_id = snapshot->boot_incarnation_id;
    assembly.motion.capture_epoch_id = snapshot->safety_session_epoch_id;
    assembly.motion.time_domain_id = snapshot->time_domain_id;
    assembly.motion.generation_before = snapshot->motion_generation;
    assembly.motion.generation_after = snapshot->motion_generation;
    assembly.motion.fact_receipt_tag = snapshot->motion_fact_receipt_tag;
    assembly.motion.accepted_action_receipt_tag =
        snapshot->motion_accepted_action_receipt_tag;
    assembly.motion.applied_action_receipt_tag =
        snapshot->motion_applied_action_receipt_tag;
    assembly.motion.actual_direction = actual_direction;
    assembly.motion.actual_speed_x100 = snapshot->motion_speed_x100;
    assembly.motion.capture_time_ms = snapshot->motion_capture_time_ms;

    result = SafetyInputSnapshot_ValidateAssembly(&assembly, &derived);
    if (result != SAFETY_INPUT_SNAPSHOT_RESULT_OK) {
        return result;
    }
    if ((snapshot->sensor_sample_time_ms !=
         derived.sensor_sample_time_ms) ||
        (snapshot->sensor_effective_age_ms !=
         derived.sensor_effective_age_ms) ||
        (snapshot->position_age_ms != derived.position_age_ms) ||
        (snapshot->motion_age_ms != derived.motion_age_ms)) {
        return SAFETY_INPUT_SNAPSHOT_RESULT_INTEGRITY_ERROR;
    }

    return SAFETY_INPUT_SNAPSHOT_RESULT_OK;
}

/*
 * 函数用途：校验三路来源并构造一份完整、带内容封印的复合输入。
 * 调用场景：候选 S1 输入组合边界接收冻结来源副本时调用。
 * 关键约束：源与输出重叠时在内容访问前拒绝并保持完整对象表示；其它失败清空独立输出。
 */
SafetyInputSnapshotResult SafetyInputSnapshot_Build(
    const SafetyInputAssembly *assembly,
    SafetyInputSnapshot *out_snapshot)
{
    SafetyInputSnapshot candidate;
    SafetyInputDerivedTimes derived;
    SafetyInputSnapshotResult result;

    if (out_snapshot == NULL) {
        return SAFETY_INPUT_SNAPSHOT_RESULT_INVALID_ARGUMENT;
    }
    if ((assembly != NULL) &&
        SafetyValue_ObjectsOverlap(
            (const uint8_t *)assembly,
            sizeof(*assembly),
            (const uint8_t *)out_snapshot,
            sizeof(*out_snapshot))) {
        return SAFETY_INPUT_SNAPSHOT_RESULT_INVALID_ARGUMENT;
    }

    (void)memset(out_snapshot, 0, sizeof(*out_snapshot));
    if (assembly == NULL) {
        return SAFETY_INPUT_SNAPSHOT_RESULT_INVALID_ARGUMENT;
    }

    result = SafetyInputSnapshot_ValidateAssembly(assembly, &derived);
    if (result != SAFETY_INPUT_SNAPSHOT_RESULT_OK) {
        return result;
    }

    (void)memset(&candidate, 0, sizeof(candidate));
    candidate.schema_version = SAFETY_INPUT_SNAPSHOT_SCHEMA_VERSION;
    candidate.struct_size = SAFETY_INPUT_SNAPSHOT_STRUCT_SIZE;
    candidate.config_generation = assembly->context.config_generation;
    candidate.config_crc32c = assembly->context.config_crc32c;
    candidate.boot_incarnation_id = assembly->context.boot_incarnation_id;
    candidate.safety_session_epoch_id =
        assembly->context.safety_session_epoch_id;
    candidate.time_domain_id = assembly->context.time_domain_id;
    candidate.sensor_generation = assembly->sensor.generation_before;
    candidate.sensor_value_receipt_tag = assembly->sensor.value_receipt_tag;
    candidate.sensor_sample_counter = assembly->sensor.sample_counter;
    candidate.frequency_hz_x1000 = assembly->sensor.frequency_hz_x1000;
    candidate.frequency_unit_contract_id =
        assembly->sensor.frequency_unit_contract_id;
    candidate.sensor_data_age_ms = assembly->sensor.data_age_ms;
    candidate.sensor_rx_sof_time_ms = assembly->sensor.rx_sof_time_ms;
    candidate.sensor_rx_complete_time_ms =
        assembly->sensor.rx_complete_time_ms;
    candidate.sensor_sample_time_ms = derived.sensor_sample_time_ms;
    candidate.sensor_effective_age_ms = derived.sensor_effective_age_ms;
    candidate.position_raw_count = assembly->position.position_raw_count;
    candidate.position_generation = assembly->position.generation_before;
    candidate.position_value_receipt_tag =
        assembly->position.value_receipt_tag;
    candidate.position_capture_time_ms = assembly->position.capture_time_ms;
    candidate.position_age_ms = derived.position_age_ms;
    candidate.motion_generation = assembly->motion.generation_before;
    candidate.motion_fact_receipt_tag = assembly->motion.fact_receipt_tag;
    candidate.motion_accepted_action_receipt_tag =
        assembly->motion.accepted_action_receipt_tag;
    candidate.motion_applied_action_receipt_tag =
        assembly->motion.applied_action_receipt_tag;
    candidate.motion_direction = (uint32_t)assembly->motion.actual_direction;
    candidate.motion_speed_x100 = assembly->motion.actual_speed_x100;
    candidate.motion_capture_time_ms = assembly->motion.capture_time_ms;
    candidate.motion_age_ms = derived.motion_age_ms;
    candidate.assembled_at_ms = assembly->context.assembled_at_ms;
    candidate.sensor_input_max_age_ms =
        assembly->context.sensor_input_max_age_ms;
    candidate.position_max_age_ms = assembly->context.position_max_age_ms;
    candidate.motion_max_age_ms = assembly->context.motion_max_age_ms;
    candidate.max_input_skew_ms = assembly->context.max_input_skew_ms;
    candidate.position_min_raw_count =
        assembly->context.position_min_raw_count;
    candidate.position_max_raw_count =
        assembly->context.position_max_raw_count;
    candidate.maximum_motion_speed_x100 =
        assembly->context.maximum_motion_speed_x100;
    candidate.post_stop_required =
        (uint32_t)assembly->context.post_stop.required;
    candidate.post_stop_counter_present =
        (uint32_t)assembly->context.post_stop.counter_present;
    candidate.post_stop_barrier_sample_counter =
        assembly->context.post_stop.barrier_sample_counter;
    candidate.stop_receipt_tag = assembly->context.post_stop.stop_receipt_tag;
    candidate.stop_confirmed_at_ms =
        assembly->context.post_stop.stop_confirmed_at_ms;
    candidate.post_stop_input_deadline_ms =
        assembly->context.post_stop.input_deadline_ms;
    candidate.content_crc32c = SafetyInputSnapshot_CalculateCrc(&candidate);
    candidate.content_crc32c_inverse = ~candidate.content_crc32c;

    *out_snapshot = candidate;
    return SAFETY_INPUT_SNAPSHOT_RESULT_OK;
}

/*
 * 函数用途：复核冻结快照的语义关系和规范化内容封印。
 * 调用场景：候选投影、结果封装或稳定选择消费快照前调用。
 * 关键约束：自洽内容不等于 authority、时效许可或正式 composite receipt。
 */
bool SafetyInputSnapshot_IsValid(const SafetyInputSnapshot *snapshot)
{
    if (((
            (snapshot == NULL)) ? 1 : ((((
            ((
                (snapshot->content_crc32c_inverse !=
                 (~snapshot->content_crc32c))) ? 1 : ((
                (SafetyInputSnapshot_RevalidateFields(snapshot) !=
                 SAFETY_INPUT_SNAPSHOT_RESULT_OK)) ? 1 : 0))) != 0)) ? 1 : 0))) {
        return false;
    }

    return snapshot->content_crc32c ==
           SafetyInputSnapshot_CalculateCrc(snapshot);
}
