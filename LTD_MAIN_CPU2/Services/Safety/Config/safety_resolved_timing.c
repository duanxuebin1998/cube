/*
 * 模块职责：构造并复核界位安全测量候选解析后时序内容快照。
 * 数据边界：只消费调用方已取得的不可变 Profile 合同和安全配置快照，不读取注册表或全局状态。
 * 权限边界：本模块不建立正式 receipt，不启动 SensorSafe，也不签发 arm、permit 或任何副作用权限。
 */
#include "../Internal/Config/safety_resolved_timing_internal.h"
#include "../Internal/safety_value_helpers.h"

#include "../../Sensor/Protocols/SensorSafe/Core/sensor_safe_crc32c.h"
#include "../../Sensor/Protocols/SensorSafe/Profiles/sensor_safe_profile.h"
#include "../../Sensor/Protocols/SensorSafe/Profiles/sensor_safe_profile_dm4.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* CRC 输入排除内容 CRC 及其反码，按字段规范化后固定为四十字节。 */
#define SAFETY_RESOLVED_TIMING_CRC_BYTE_COUNT 40UL

_Static_assert(sizeof(SafetyResolvedTimingSnapshot) ==
                   SAFETY_RESOLVED_TIMING_SNAPSHOT_STRUCT_SIZE,
               "resolved timing snapshot schema layout changed");

/*
 * 函数用途：检查 Profile 键是否精确指向 DM4 Level/Water 安全功能。
 * 调用场景：构造或复核解析后时序快照前调用。
 * 关键约束：四个身份字段必须全部匹配，不执行协商、降级或默认补值。
 */
static bool SafetyResolvedTimingSnapshot_ProfileKeyIsExpected(
    const SensorSafeProfileKey *key)
{
    return (key->sensor_type == SENSOR_SAFE_DM4_SENSOR_TYPE) &&
           (key->profile_id == SENSOR_SAFE_DM4_PROFILE_ID) &&
           (key->profile_version == SENSOR_SAFE_DM4_PROFILE_VERSION) &&
           (key->safety_function_id ==
            SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER);
}

/*
 * 函数用途：校验快照中按值冻结的完整时序关系。
 * 调用场景：复核已构造时序快照的字段范围和相对次序时调用。
 * 关键约束：所有时长必须非零，报告周期必须落在最小和最大间隔内。
 */
static bool SafetyResolvedTimingSnapshot_TimingIsValid(
    const SensorSafeProfileTiming *timing)
{
    return (timing->report_period_ms != 0U) &&
           (timing->min_inter_report_ms != 0U) &&
           (timing->max_inter_report_ms != 0U) &&
           (timing->first_report_timeout_ms != 0U) &&
           (timing->stop_window_ms != 0U) &&
           (timing->bus_idle_guard_ms != 0U) &&
           (timing->silence_confirm_ms != 0U) &&
           (timing->max_data_age_ms != 0U) &&
           (timing->min_inter_report_ms <= timing->report_period_ms) &&
           (timing->report_period_ms <= timing->max_inter_report_ms);
}

/*
 * 函数用途：按固定字段和小端顺序计算解析后时序内容 CRC32C。
 * 调用场景：快照构造和后续完整性复核共用同一规范化计算时调用。
 * 关键约束：不包含 CRC 字段自身，不读取结构填充字节或外部状态。
 */
static uint32_t SafetyResolvedTimingSnapshot_CalculateCrc(
    const SafetyResolvedTimingSnapshot *snapshot)
{
    uint8_t bytes[SAFETY_RESOLVED_TIMING_CRC_BYTE_COUNT];
    size_t offset = 0U;

    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->schema_version);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->struct_size);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->config_crc32c);
    bytes[offset] = snapshot->profile_key.sensor_type;
    offset++;
    bytes[offset] = snapshot->profile_key.profile_id;
    offset++;
    bytes[offset] = snapshot->profile_key.profile_version;
    offset++;
    bytes[offset] = snapshot->profile_key.safety_function_id;
    offset++;
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->profile_contract_crc32);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->profile_config_crc32);
    SafetyValue_AppendU16Le(
        bytes, &offset, snapshot->timing.report_period_ms);
    SafetyValue_AppendU16Le(
        bytes, &offset, snapshot->timing.min_inter_report_ms);
    SafetyValue_AppendU16Le(
        bytes, &offset, snapshot->timing.max_inter_report_ms);
    SafetyValue_AppendU16Le(
        bytes, &offset, snapshot->timing.first_report_timeout_ms);
    SafetyValue_AppendU16Le(
        bytes, &offset, snapshot->timing.stop_window_ms);
    SafetyValue_AppendU16Le(
        bytes, &offset, snapshot->timing.bus_idle_guard_ms);
    SafetyValue_AppendU16Le(
        bytes, &offset, snapshot->timing.silence_confirm_ms);
    SafetyValue_AppendU16Le(
        bytes, &offset, snapshot->timing.max_data_age_ms);

    return SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
}

/*
 * 函数用途：把 Profile 校验结果映射为本模块的失败关闭结果。
 * 调用场景：Profile 合同校验或配置 CRC 计算失败后调用。
 * 关键约束：只保留可区分的未准入和配置不匹配，其余错误统一拒绝。
 */
static SafetyResolvedTimingSnapshotResult
SafetyResolvedTimingSnapshot_MapProfileResult(SensorSafeResult result)
{
    if (result == SENSOR_SAFE_PROFILE_NOT_ADMITTED) {
        return SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_PROFILE_NOT_ADMITTED;
    }
    if (result == SENSOR_SAFE_BAD_PROFILE_CONFIG) {
        return SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_PROFILE_CONFIG_MISMATCH;
    }
    return SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_PROFILE_INVALID;
}

/*
 * 函数用途：从已准入 Profile 合同和安全配置构造解析后时序内容快照。
 * 调用场景：安全会话准备阶段冻结后续控制使用的协议时序时调用。
 * 关键约束：别名失败保持对象，其它失败清零独立输出；不建立 authority。
 */
SafetyResolvedTimingSnapshotResult SafetyResolvedTimingSnapshot_Build(
    const SensorSafeProfileContract *contract,
    const SafetyConfigSnapshot *config,
    SafetyResolvedTimingSnapshot *out_snapshot)
{
    SafetyResolvedTimingSnapshot candidate = {0};
    SensorSafeResult profile_result;
    bool invalid_object_overlap = false;

    if (out_snapshot == NULL) {
        return SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_INVALID_ARGUMENT;
    }
    if ((contract != NULL) && (config != NULL) &&
        SafetyValue_ObjectsOverlap(
            (const unsigned char *)contract,
            sizeof(*contract),
            (const unsigned char *)config,
            sizeof(*config))) {
        invalid_object_overlap = true;
    }
    if ((contract != NULL) &&
        SafetyValue_ObjectsOverlap(
            (const unsigned char *)contract,
            sizeof(*contract),
            (const unsigned char *)out_snapshot,
            sizeof(*out_snapshot))) {
        invalid_object_overlap = true;
    }
    if ((config != NULL) &&
        SafetyValue_ObjectsOverlap(
            (const unsigned char *)config,
            sizeof(*config),
            (const unsigned char *)out_snapshot,
            sizeof(*out_snapshot))) {
        invalid_object_overlap = true;
    }
    if (invalid_object_overlap) {
        return SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_INVALID_ARGUMENT;
    }

    (void)memset(out_snapshot, 0, sizeof(*out_snapshot));
    if ((contract == NULL) || (config == NULL)) {
        return SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_INVALID_ARGUMENT;
    }
    if (!SafetyConfigSnapshot_IsValid(config)) {
        return SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_CONFIG_INVALID;
    }
    if (!SafetyResolvedTimingSnapshot_ProfileKeyIsExpected(&contract->key)) {
        return SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_PROFILE_KEY_MISMATCH;
    }

    /* 已准入合约的完整验证同时核对配置CRC；同次只读合约不再重复计算。 */
    profile_result = SensorSafeProfile_ValidateContract(contract, 1U);
    if (profile_result != SENSOR_SAFE_OK) {
        return SafetyResolvedTimingSnapshot_MapProfileResult(profile_result);
    }

    candidate.schema_version =
        SAFETY_RESOLVED_TIMING_SNAPSHOT_SCHEMA_VERSION;
    candidate.struct_size = SAFETY_RESOLVED_TIMING_SNAPSHOT_STRUCT_SIZE;
    candidate.config_crc32c = config->config_crc32c;
    candidate.profile_key = contract->key;
    candidate.profile_contract_crc32 = contract->profile_contract_crc32;
    candidate.profile_config_crc32 = contract->profile_config_crc32;
    candidate.timing = contract->timing;
    candidate.content_crc32c =
        SafetyResolvedTimingSnapshot_CalculateCrc(&candidate);
    candidate.content_crc32c_inverse = ~candidate.content_crc32c;
    *out_snapshot = candidate;
    return SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_OK;
}

/*
 * 函数用途：复核解析后时序快照的内容关系和完整性封印。
 * 调用场景：纯消费者使用冻结时序前进行值级自校验时调用。
 * 关键约束：不重新读取配置、Profile 注册表或任何权威来源。
 */
bool SafetyResolvedTimingSnapshot_IsValid(
    const SafetyResolvedTimingSnapshot *snapshot)
{
    if ((snapshot == NULL) ||
        (snapshot->schema_version !=
         SAFETY_RESOLVED_TIMING_SNAPSHOT_SCHEMA_VERSION) ||
        (snapshot->struct_size !=
         SAFETY_RESOLVED_TIMING_SNAPSHOT_STRUCT_SIZE) ||
        (!SafetyResolvedTimingSnapshot_ProfileKeyIsExpected(
            &snapshot->profile_key)) ||
        (!SafetyResolvedTimingSnapshot_TimingIsValid(&snapshot->timing)) ||
        (snapshot->content_crc32c_inverse !=
         (~snapshot->content_crc32c))) {
        return false;
    }

    return snapshot->content_crc32c ==
           SafetyResolvedTimingSnapshot_CalculateCrc(snapshot);
}
