/*
 * 模块职责：把普通持久参数转换为安全界位测量使用的不可变整数配置。
 * 安全边界：只接收双槽健康的已提交代次；构造后的代次复核由 Safety Config 源镜像完成。
 * 算法边界：本模块不读取普通测量方式、不启动电机，也不访问传感器或 FRAM。
 */
#include "../Public/safety_config_snapshot.h"
#include "../Internal/safety_value_helpers.h"
#include "../Public/safety_config_source_integrity.h"

#include "../../Sensor/Protocols/SensorSafe/Core/sensor_safe_crc32c.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* 安全定频控制允许的最高目标频率，单位 Hz。 */
#define SAFETY_CONFIG_TARGET_FREQUENCY_MAX_HZ 6500UL
/* 安全死区允许的最大参数原始值，单位 0.1 Hz。 */
#define SAFETY_CONFIG_DEADBAND_MAX_HZ_X10 4500UL
/* 安全定频控制固定的最小速度指令，单位 0.01 m/min。 */
#define SAFETY_CONFIG_MOTION_COMMAND_MIN_RAW 10UL
/* 当前电机配置允许进入安全快照的最大速度指令，单位 0.01 m/min。 */
#define SAFETY_CONFIG_MOTION_COMMAND_MAX_RAW 200UL
/* 超出死区后的线性调速满量程频差，单位 0.001 Hz。 */
#define SAFETY_CONFIG_ERROR_FULL_SCALE_HZ_X1000 450000UL
/* 连续命中死区后确认结果的样本数。 */
#define SAFETY_CONFIG_STABLE_SAMPLE_COUNT 3UL
/* 候选搜索超时；生产运行态准入接入前必须由安全需求冻结确认。 */
#define SAFETY_CONFIG_SEARCH_TIMEOUT_CANDIDATE_MS 600000UL
/* 罐顶保留距离，单位 0.1 mm；沿用现有普通测量的 100 mm 保护距离。 */
#define SAFETY_CONFIG_POSITION_TOP_GUARD_01MM 1000UL
/* 运行核位置类型为 int32_t，快照边界不得超出其正值范围。 */
#define SAFETY_CONFIG_POSITION_MAX_01MM ((uint32_t)INT32_MAX)
/* CRC 规范化数据包含除 config_crc32c 外的十四个 32 位字段。 */
#define SAFETY_CONFIG_CRC_WORD_COUNT 14UL
#define SAFETY_CONFIG_CRC_BYTE_COUNT (SAFETY_CONFIG_CRC_WORD_COUNT * 4UL)
/* 参数源完整性域标签，按小端编码为 ASCII "SCFG"。 */
#define SAFETY_CONFIG_SOURCE_INTEGRITY_DOMAIN 0x47464353UL
/* 参数源完整性规范版本。 */
#define SAFETY_CONFIG_SOURCE_INTEGRITY_SCHEMA_VERSION 3UL
/* 原十二词之后追加 AO 十三词及 DO1～DO4 各十三词，不计算结构体填充。 */
#define SAFETY_CONFIG_SOURCE_INTEGRITY_WORD_COUNT \
    (12UL + (13UL * (1UL + SAFETY_CONFIG_OUTPUT_RELAY_COUNT)))
#define SAFETY_CONFIG_SOURCE_INTEGRITY_BYTE_COUNT \
    (SAFETY_CONFIG_SOURCE_INTEGRITY_WORD_COUNT * 4UL)

_Static_assert(sizeof(SafetyConfigSnapshot) ==
                   SAFETY_CONFIG_SNAPSHOT_STRUCT_SIZE,
               "safety config snapshot schema layout changed");
_Static_assert(offsetof(SafetyConfigSnapshot, schema_version) == 0UL,
               "safety config schema_version offset changed");
_Static_assert(offsetof(SafetyConfigSnapshot, struct_size) == 4UL,
               "safety config struct_size offset changed");
_Static_assert(offsetof(SafetyConfigSnapshot, config_crc32c) == 8UL,
               "safety config config_crc32c offset changed");
_Static_assert(offsetof(SafetyConfigSnapshot, source_param_generation) == 12UL,
               "safety config source_param_generation offset changed");
_Static_assert(offsetof(SafetyConfigSnapshot, source_param_crc) == 16UL,
               "safety config source_param_crc offset changed");
_Static_assert(offsetof(SafetyConfigSnapshot, measurement_method) == 20UL,
               "safety config measurement_method offset changed");
_Static_assert(offsetof(SafetyConfigSnapshot,
                        target_frequency_hz_x1000) == 24UL,
               "safety config target_frequency_hz_x1000 offset changed");
_Static_assert(offsetof(SafetyConfigSnapshot, deadband_hz_x1000) == 28UL,
               "safety config deadband_hz_x1000 offset changed");
_Static_assert(offsetof(SafetyConfigSnapshot,
                        error_full_scale_hz_x1000) == 32UL,
               "safety config error_full_scale_hz_x1000 offset changed");
_Static_assert(offsetof(SafetyConfigSnapshot, stable_sample_count) == 36UL,
               "safety config stable_sample_count offset changed");
_Static_assert(offsetof(SafetyConfigSnapshot, motion_command_min_raw) == 40UL,
               "safety config motion_command_min_raw offset changed");
_Static_assert(offsetof(SafetyConfigSnapshot, motion_command_max_raw) == 44UL,
               "safety config motion_command_max_raw offset changed");
_Static_assert(offsetof(SafetyConfigSnapshot, search_timeout_ms) == 48UL,
               "safety config search_timeout_ms offset changed");
_Static_assert(offsetof(SafetyConfigSnapshot, position_min_01mm) == 52UL,
               "safety config position_min_01mm offset changed");
_Static_assert(offsetof(SafetyConfigSnapshot, position_max_01mm) == 56UL,
               "safety config position_max_01mm offset changed");
_Static_assert(sizeof(SafetyAoConfigSourceValues) == 52UL,
               "safety ao source must preserve thirteen fields");
_Static_assert(sizeof(SafetyRelayConfigSourceValues) == 52UL,
               "safety relay source must preserve thirteen fields");
_Static_assert(sizeof(SafetyOutputSourceValues) == 260UL,
               "safety output source layout changed");
_Static_assert(sizeof(SafetyConfigSourceSnapshot) == 304UL,
               "safety complete source layout changed");
_Static_assert(offsetof(SafetyConfigSourceSnapshot, commit) == 28UL,
               "safety source commit offset changed");
_Static_assert(offsetof(SafetyConfigSourceSnapshot, output) == 44UL,
               "safety source output must follow original source fields");
_Static_assert(sizeof(SafetyConfigSourceIntegrityPayload) == 300UL,
               "safety source integrity payload layout changed");
_Static_assert(offsetof(SafetyConfigSourceIntegrityPayload, output) == 40UL,
               "safety source integrity output offset changed");

/*
 * 函数用途：按规范化字段顺序计算共享参数提交镜像 CRC32C。
 * 调用场景：参数保存发布和安全配置构造前的独立完整性校验。
 * 关键约束：NULL 输入返回零；调用方仍须同时校验 CRC 反码。
 */
uint32_t SafetyConfigSourceIntegrity_Calculate(
    const SafetyConfigSourceIntegrityPayload *payload)
{
    uint8_t bytes[SAFETY_CONFIG_SOURCE_INTEGRITY_BYTE_COUNT];
    size_t offset = 0U;
    size_t channel;

    if (payload == NULL) {
        return 0U;
    }

    SafetyValue_AppendU32Le(
        bytes,
        &offset,
        SAFETY_CONFIG_SOURCE_INTEGRITY_DOMAIN);
    SafetyValue_AppendU32Le(
        bytes,
        &offset,
        SAFETY_CONFIG_SOURCE_INTEGRITY_SCHEMA_VERSION);
    SafetyValue_AppendU32Le(
        bytes, &offset, payload->oil_level_frequency_hz);
    SafetyValue_AppendU32Le(
        bytes, &offset, payload->oil_level_hysteresis_threshold_hz_x10);
    SafetyValue_AppendU32Le(
        bytes, &offset, payload->max_motor_speed_m_min_x100);
    SafetyValue_AppendU32Le(
        bytes, &offset, payload->tank_height_01mm);
    SafetyValue_AppendU32Le(
        bytes, &offset, payload->blind_zone_01mm);
    SafetyValue_AppendU32Le(
        bytes, &offset, payload->requested_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, payload->completed_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, payload->persisted_crc);
    SafetyValue_AppendU32Le(
        bytes, &offset, payload->redundancy_ok);
    SafetyValue_AppendU32Le(
        bytes, &offset, payload->generation_exhausted);

    /* 有符号 AO 原值按标准模转换编码，保留负修正和反向量程。 */
    SafetyValue_AppendU32Le(bytes, &offset, payload->output.ao.work_mode);
    SafetyValue_AppendU32Le(bytes, &offset, payload->output.ao.current_mode);
    SafetyValue_AppendU32Le(bytes, &offset, payload->output.ao.output_source);
    SafetyValue_AppendU32Le(bytes, &offset,
        (uint32_t)payload->output.ao.current_correction_mA_x1000);
    SafetyValue_AppendU32Le(bytes, &offset, payload->output.ao.fixed_current_mA_x100);
    SafetyValue_AppendU32Le(bytes, &offset,
        (uint32_t)payload->output.ao.range_0_01mm);
    SafetyValue_AppendU32Le(bytes, &offset,
        (uint32_t)payload->output.ao.range_100_01mm);
    SafetyValue_AppendU32Le(bytes, &offset, payload->output.ao.damping_x10_s);
    SafetyValue_AppendU32Le(bytes, &offset, payload->output.ao.fault_mode);
    SafetyValue_AppendU32Le(bytes, &offset, payload->output.ao.fault_current_mA_x100);
    SafetyValue_AppendU32Le(bytes, &offset, payload->output.ao.error_level);
    SafetyValue_AppendU32Le(bytes, &offset, payload->output.ao.power_on_current_mA_x100);
    SafetyValue_AppendU32Le(bytes, &offset, payload->output.ao.simulation_current_mA_x100);
    for (channel = 0U; channel < SAFETY_CONFIG_OUTPUT_RELAY_COUNT; channel++) {
        const SafetyRelayConfigSourceValues *relay = &payload->output.relay[channel];

        SafetyValue_AppendU32Le(bytes, &offset, relay->operating_mode);
        SafetyValue_AppendU32Le(bytes, &offset, relay->digital_source);
        SafetyValue_AppendU32Le(bytes, &offset, relay->contact_type);
        SafetyValue_AppendU32Le(bytes, &offset, relay->alarm_mode);
        SafetyValue_AppendU32Le(bytes, &offset, relay->error_value);
        SafetyValue_AppendU32Le(bytes, &offset, relay->alarm_source);
        SafetyValue_AppendU32Le(bytes, &offset, relay->HH_alarm_value);
        SafetyValue_AppendU32Le(bytes, &offset, relay->H_alarm_value);
        SafetyValue_AppendU32Le(bytes, &offset, relay->L_alarm_value);
        SafetyValue_AppendU32Le(bytes, &offset, relay->LL_alarm_value);
        SafetyValue_AppendU32Le(bytes, &offset, relay->alarm_hysteresis);
        SafetyValue_AppendU32Le(bytes, &offset, relay->damping_factor);
        SafetyValue_AppendU32Le(bytes, &offset, relay->clear_alarm);
    }

    return SensorSafeCrc32c_Calculate(bytes, offset);
}

/*
 * 函数用途：校验参数提交镜像 CRC32C 与反码。
 * 调用场景：安全配置快照接受普通域值副本之前。
 * 关键约束：先校验反码，再重算载荷 CRC，任一失败都返回 false。
 */
bool SafetyConfigSourceIntegrity_IsValid(
    const SafetyConfigSourceIntegrityPayload *payload,
    uint32_t integrity_crc32c,
    uint32_t integrity_crc32c_inverse)
{
    if ((payload == NULL) ||
        (integrity_crc32c_inverse != (~integrity_crc32c))) {
        return false;
    }

    return integrity_crc32c ==
           SafetyConfigSourceIntegrity_Calculate(payload);
}

/*
 * 函数用途：按冻结字段顺序计算配置快照 CRC32C。
 * 调用场景：构造快照和校验已有快照。
 * 关键约束：不对结构体内存直接计算，避免填充和主机字节序影响结果。
 */
static uint32_t SafetyConfigSnapshot_CalculateCrc(
    const SafetyConfigSnapshot *snapshot)
{
    uint8_t bytes[SAFETY_CONFIG_CRC_BYTE_COUNT];
    size_t offset = 0U;

    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->schema_version);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->struct_size);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->source_param_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->source_param_crc);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->measurement_method);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->target_frequency_hz_x1000);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->deadband_hz_x1000);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->error_full_scale_hz_x1000);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->stable_sample_count);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->motion_command_min_raw);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->motion_command_max_raw);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->search_timeout_ms);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->position_min_01mm);
    SafetyValue_AppendU32Le(
        bytes, &offset, snapshot->position_max_01mm);

    return SensorSafeCrc32c_Calculate(bytes, offset);
}

/*
 * 函数用途：校验快照中固定安全常量和字段关系。
 * 调用场景：构造完成及后续完整性复核。
 * 关键约束：任何单位、常量或上下界不一致均失败关闭。
 */
static bool SafetyConfigSnapshot_AreFieldsValid(
    const SafetyConfigSnapshot *snapshot)
{
    if ((snapshot->schema_version != SAFETY_CONFIG_SNAPSHOT_SCHEMA_VERSION) ||
        (snapshot->struct_size != SAFETY_CONFIG_SNAPSHOT_STRUCT_SIZE) ||
        (snapshot->measurement_method !=
         SAFETY_CONFIG_MEASUREMENT_METHOD_FIXED_FREQUENCY) ||
        (snapshot->target_frequency_hz_x1000 == 0U) ||
        (snapshot->target_frequency_hz_x1000 >
         (SAFETY_CONFIG_TARGET_FREQUENCY_MAX_HZ * 1000UL)) ||
        (snapshot->deadband_hz_x1000 == 0U) ||
        (snapshot->deadband_hz_x1000 >=
         snapshot->target_frequency_hz_x1000) ||
        (snapshot->error_full_scale_hz_x1000 !=
         SAFETY_CONFIG_ERROR_FULL_SCALE_HZ_X1000) ||
        (snapshot->stable_sample_count != SAFETY_CONFIG_STABLE_SAMPLE_COUNT) ||
        (snapshot->motion_command_min_raw !=
         SAFETY_CONFIG_MOTION_COMMAND_MIN_RAW) ||
        (snapshot->motion_command_max_raw <
         snapshot->motion_command_min_raw) ||
        (snapshot->motion_command_max_raw >
         SAFETY_CONFIG_MOTION_COMMAND_MAX_RAW) ||
        (snapshot->search_timeout_ms !=
         SAFETY_CONFIG_SEARCH_TIMEOUT_CANDIDATE_MS) ||
        (snapshot->position_min_01mm >
         SAFETY_CONFIG_POSITION_MAX_01MM) ||
        (snapshot->position_max_01mm >
         SAFETY_CONFIG_POSITION_MAX_01MM) ||
        (snapshot->position_min_01mm >= snapshot->position_max_01mm)) {
        return false;
    }

    return true;
}

/*
 * 函数用途：从一份原子参数源副本构造并校验安全配置快照。
 * 调用场景：启动预检和主机测试。
 * 关键约束：源与输出重叠时在内容访问前拒绝并保持完整对象表示；其它失败清空独立输出。
 */
SafetyConfigSnapshotResult SafetyConfigSnapshot_Build(
    const SafetyConfigSourceSnapshot *source,
    SafetyConfigSnapshot *out_snapshot)
{
    SafetyConfigSnapshot candidate;
    SafetyConfigSourceIntegrityPayload source_integrity;

    if (out_snapshot == NULL) {
        return SAFETY_CONFIG_SNAPSHOT_RESULT_INVALID_ARGUMENT;
    }
    if ((source != NULL) &&
        SafetyValue_ObjectsOverlap(
            (const unsigned char *)source,
            sizeof(*source),
            (const unsigned char *)out_snapshot,
            sizeof(*out_snapshot))) {
        return SAFETY_CONFIG_SNAPSHOT_RESULT_INVALID_ARGUMENT;
    }

    (void)memset(out_snapshot, 0, sizeof(*out_snapshot));
    if (source == NULL) {
        return SAFETY_CONFIG_SNAPSHOT_RESULT_INVALID_ARGUMENT;
    }

    if ((source->commit.save_pending > 1U) ||
        (source->commit.last_save_ok > 1U) ||
        (source->commit.redundancy_ok > 1U) ||
        (source->commit.generation_exhausted > 1U)) {
        return SAFETY_CONFIG_SNAPSHOT_RESULT_INTEGRITY_ERROR;
    }

    if ((source->commit.generation_exhausted != 0U) ||
        (source->commit.save_pending != 0U) ||
        (source->commit.last_save_ok == 0U) ||
        (source->commit.requested_generation !=
         source->commit.completed_generation)) {
        return SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_NOT_COMMITTED;
    }
    if (source->commit.redundancy_ok == 0U) {
        return SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_REDUNDANCY_DEGRADED;
    }

    source_integrity.oil_level_frequency_hz =
        source->oil_level_frequency_hz;
    source_integrity.oil_level_hysteresis_threshold_hz_x10 =
        source->oil_level_hysteresis_threshold_hz_x10;
    source_integrity.max_motor_speed_m_min_x100 =
        source->max_motor_speed_m_min_x100;
    source_integrity.tank_height_01mm = source->tank_height_01mm;
    source_integrity.blind_zone_01mm = source->blind_zone_01mm;
    source_integrity.requested_generation =
        source->commit.requested_generation;
    source_integrity.completed_generation =
        source->commit.completed_generation;
    source_integrity.persisted_crc = source->commit.persisted_crc;
    source_integrity.redundancy_ok =
        (uint32_t)source->commit.redundancy_ok;
    source_integrity.generation_exhausted =
        (uint32_t)source->commit.generation_exhausted;
    source_integrity.output = source->output;
    if (!SafetyConfigSourceIntegrity_IsValid(
            &source_integrity,
            source->source_integrity_crc32c,
            source->source_integrity_crc32c_inverse)) {
        return SAFETY_CONFIG_SNAPSHOT_RESULT_INTEGRITY_ERROR;
    }

    /* 6500 Hz及4500个死区原值的业务上界已保证下方乘法可容纳于uint32_t。 */
    if ((source->oil_level_frequency_hz == 0U) ||
        (source->oil_level_frequency_hz >
         SAFETY_CONFIG_TARGET_FREQUENCY_MAX_HZ) ||
        (source->oil_level_hysteresis_threshold_hz_x10 == 0U) ||
        (source->oil_level_hysteresis_threshold_hz_x10 >
         SAFETY_CONFIG_DEADBAND_MAX_HZ_X10) ||
        (source->max_motor_speed_m_min_x100 <
         SAFETY_CONFIG_MOTION_COMMAND_MIN_RAW) ||
        (source->max_motor_speed_m_min_x100 >
         SAFETY_CONFIG_MOTION_COMMAND_MAX_RAW) ||
        (source->tank_height_01mm <= SAFETY_CONFIG_POSITION_TOP_GUARD_01MM) ||
        (source->blind_zone_01mm > SAFETY_CONFIG_POSITION_MAX_01MM) ||
        ((source->tank_height_01mm -
          SAFETY_CONFIG_POSITION_TOP_GUARD_01MM) >
         SAFETY_CONFIG_POSITION_MAX_01MM)) {
        return SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_RANGE_ERROR;
    }

    (void)memset(&candidate, 0, sizeof(candidate));
    candidate.schema_version = SAFETY_CONFIG_SNAPSHOT_SCHEMA_VERSION;
    candidate.struct_size = SAFETY_CONFIG_SNAPSHOT_STRUCT_SIZE;
    candidate.source_param_generation = source->commit.completed_generation;
    candidate.source_param_crc = source->commit.persisted_crc;
    candidate.measurement_method =
        SAFETY_CONFIG_MEASUREMENT_METHOD_FIXED_FREQUENCY;
    candidate.target_frequency_hz_x1000 =
        source->oil_level_frequency_hz * 1000UL;
    candidate.deadband_hz_x1000 =
        source->oil_level_hysteresis_threshold_hz_x10 * 100UL;
    candidate.error_full_scale_hz_x1000 =
        SAFETY_CONFIG_ERROR_FULL_SCALE_HZ_X1000;
    candidate.stable_sample_count = SAFETY_CONFIG_STABLE_SAMPLE_COUNT;
    candidate.motion_command_min_raw = SAFETY_CONFIG_MOTION_COMMAND_MIN_RAW;
    candidate.motion_command_max_raw =
        source->max_motor_speed_m_min_x100;
    candidate.search_timeout_ms = SAFETY_CONFIG_SEARCH_TIMEOUT_CANDIDATE_MS;
    candidate.position_min_01mm = source->blind_zone_01mm;
    candidate.position_max_01mm =
        source->tank_height_01mm - SAFETY_CONFIG_POSITION_TOP_GUARD_01MM;

    if (!SafetyConfigSnapshot_AreFieldsValid(&candidate)) {
        return SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_RANGE_ERROR;
    }

    candidate.config_crc32c = SafetyConfigSnapshot_CalculateCrc(&candidate);
    *out_snapshot = candidate;
    return SAFETY_CONFIG_SNAPSHOT_RESULT_OK;
}

/*
 * 函数用途：校验已有快照的固定字段、范围关系和 CRC32C。
 * 调用场景：会话内关键阶段切换前复核不可变配置。
 * 关键约束：不访问任何全局配置或硬件状态。
 */
bool SafetyConfigSnapshot_IsValid(const SafetyConfigSnapshot *snapshot)
{
    if ((snapshot == NULL) ||
        (!SafetyConfigSnapshot_AreFieldsValid(snapshot))) {
        return false;
    }

    return snapshot->config_crc32c ==
           SafetyConfigSnapshot_CalculateCrc(snapshot);
}
