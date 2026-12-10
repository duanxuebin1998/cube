/*
 * 模块职责：持有 Safety Config 自有的已提交参数值镜像，并为启动预检生成不可变快照。
 * 分层边界：普通参数模块只能通过 Safety Public 单向发布 POD；本文件不包含普通模块头文件。
 * 安全边界：写侧由调用方在同一 IRQ 临界区串行化；捕获前后复核修订代次，变化时失败关闭。
 */
#include "../Public/safety_config_snapshot.h"
#include "../Internal/Core/safety_value_helpers_internal.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>
#include "conditional_logic.h"

/* 修订代次每次事务消耗两个值，奇数表示写侧进行中。 */
static volatile uint32_t g_safety_config_source_revision;
/* 修订代次耗尽或检测到重入写侧后永久失败关闭。 */
static volatile uint8_t g_safety_config_source_revision_exhausted;
/* 暂存和激活分离，保证受控重载期间不提前开放准入。 */
static volatile uint8_t g_safety_config_source_staged;
static volatile uint8_t g_safety_config_source_active;
static volatile SafetyConfigSourceSnapshot g_safety_config_source;

/*
 * 函数用途：开始一次有界参数镜像写事务。
 * 调用场景：失效、暂存和激活公开接口内部共用。
 * 关键约束：发布者应串行化写侧；重入或计数耗尽时永久失败关闭。
 */
static bool SafetyConfigSource_BeginWrite(uint32_t *write_revision)
{
    uint32_t current_revision;

    if (write_revision == NULL) {
        return false;
    }

    current_revision = g_safety_config_source_revision;
    if ((g_safety_config_source_revision_exhausted != 0U) ||
        ((current_revision & 1UL) != 0UL) ||
        (current_revision > (UINT32_MAX - 2UL))) {
        g_safety_config_source_revision_exhausted = 1U;
        g_safety_config_source_active = 0U;
        g_safety_config_source_staged = 0U;
        return false;
    }

    current_revision++;
    g_safety_config_source_revision = current_revision;
    g_safety_config_source_active = 0U;
    *write_revision = current_revision;
    return true;
}

/*
 * 函数用途：结束一次镜像写事务并发布稳定的偶数修订代次。
 * 调用场景：写侧完成所有字段修改之后。
 * 关键约束：修订代次或耗尽状态变化说明发生重入，必须保持准入关闭。
 */
static bool SafetyConfigSource_EndWrite(uint32_t write_revision)
{
    if (((((
            ((
                (g_safety_config_source_revision_exhausted != 0U)) ? 1 : ((
                (g_safety_config_source_revision != write_revision)) ? 1 : 0))) != 0)) ? 1 : ((((
            ((((write_revision & 1UL) == 0UL)) ? 1 : (((write_revision == UINT32_MAX)) ? 1 : 0))) != 0)) ? 1 : 0))) {
        g_safety_config_source_revision_exhausted = 1U;
        g_safety_config_source_active = 0U;
        g_safety_config_source_staged = 0U;
        return false;
    }

    g_safety_config_source_revision = write_revision + 1UL;
    return true;
}

/*
 * 函数用途：逐字段把 Safety 镜像复制到非 volatile 局部对象。
 * 调用场景：快照捕获的修订代次复核之间。
 * 关键约束：禁止对 volatile 对象使用 memcpy 或丢弃限定符。
 */
static void SafetyConfigSource_CopySource(
    SafetyConfigSourceSnapshot *destination)
{
    size_t channel;

    destination->oil_level_frequency_hz =
        g_safety_config_source.oil_level_frequency_hz;
    destination->oil_level_hysteresis_threshold_hz_x10 =
        g_safety_config_source.oil_level_hysteresis_threshold_hz_x10;
    destination->max_motor_speed_m_min_x100 =
        g_safety_config_source.max_motor_speed_m_min_x100;
    destination->tank_height_01mm =
        g_safety_config_source.tank_height_01mm;
    destination->blind_zone_01mm =
        g_safety_config_source.blind_zone_01mm;
    destination->source_integrity_crc32c =
        g_safety_config_source.source_integrity_crc32c;
    destination->source_integrity_crc32c_inverse =
        g_safety_config_source.source_integrity_crc32c_inverse;
    destination->commit.requested_generation =
        g_safety_config_source.commit.requested_generation;
    destination->commit.completed_generation =
        g_safety_config_source.commit.completed_generation;
    destination->commit.persisted_crc =
        g_safety_config_source.commit.persisted_crc;
    destination->commit.save_pending =
        g_safety_config_source.commit.save_pending;
    destination->commit.last_save_ok =
        g_safety_config_source.commit.last_save_ok;
    destination->commit.redundancy_ok =
        g_safety_config_source.commit.redundancy_ok;
    destination->commit.generation_exhausted =
        g_safety_config_source.commit.generation_exhausted;

    destination->output.ao.work_mode = g_safety_config_source.output.ao.work_mode;
    destination->output.ao.current_mode = g_safety_config_source.output.ao.current_mode;
    destination->output.ao.output_source = g_safety_config_source.output.ao.output_source;
    destination->output.ao.current_correction_mA_x1000 =
        g_safety_config_source.output.ao.current_correction_mA_x1000;
    destination->output.ao.fixed_current_mA_x100 =
        g_safety_config_source.output.ao.fixed_current_mA_x100;
    destination->output.ao.range_0_01mm = g_safety_config_source.output.ao.range_0_01mm;
    destination->output.ao.range_100_01mm = g_safety_config_source.output.ao.range_100_01mm;
    destination->output.ao.damping_x10_s = g_safety_config_source.output.ao.damping_x10_s;
    destination->output.ao.fault_mode = g_safety_config_source.output.ao.fault_mode;
    destination->output.ao.fault_current_mA_x100 =
        g_safety_config_source.output.ao.fault_current_mA_x100;
    destination->output.ao.error_level = g_safety_config_source.output.ao.error_level;
    destination->output.ao.power_on_current_mA_x100 =
        g_safety_config_source.output.ao.power_on_current_mA_x100;
    destination->output.ao.simulation_current_mA_x100 =
        g_safety_config_source.output.ao.simulation_current_mA_x100;
    for (channel = 0U; channel < SAFETY_CONFIG_OUTPUT_RELAY_COUNT; channel++) {
        SafetyRelayConfigSourceValues *relay = &destination->output.relay[channel];
        const volatile SafetyRelayConfigSourceValues *source =
            &g_safety_config_source.output.relay[channel];

        relay->operating_mode = source->operating_mode;
        relay->digital_source = source->digital_source;
        relay->contact_type = source->contact_type;
        relay->alarm_mode = source->alarm_mode;
        relay->error_value = source->error_value;
        relay->alarm_source = source->alarm_source;
        relay->HH_alarm_value = source->HH_alarm_value;
        relay->H_alarm_value = source->H_alarm_value;
        relay->L_alarm_value = source->L_alarm_value;
        relay->LL_alarm_value = source->LL_alarm_value;
        relay->alarm_hysteresis = source->alarm_hysteresis;
        relay->damping_factor = source->damping_factor;
        relay->clear_alarm = source->clear_alarm;
    }
}

/*
 * 函数用途：立即撤销当前 Safety 参数镜像的准入资格。
 * 调用场景：新写参请求登记和受控参数重载开始。
 * 关键约束：失效同时丢弃未激活的暂存值，不保留旧权限。
 */
void SafetyConfigSource_Invalidate(void)
{
    uint32_t write_revision;

    if (SafetyConfigSource_BeginWrite(&write_revision)) {
        g_safety_config_source_staged = 0U;
        (void)SafetyConfigSource_EndWrite(write_revision);
    }
}

/*
 * 函数用途：逐字段暂存一份已持久化参数源副本。
 * 调用场景：普通参数 finalizer 确认当前代次双槽健康后。
 * 关键约束：本函数只复制值并保持准入关闭；完整性与范围由捕获边界独立复核。
 */
bool SafetyConfigSource_Stage(const SafetyConfigSourceSnapshot *source)
{
    uint32_t write_revision;
    size_t channel;

    if (source == NULL) {
        SafetyConfigSource_Invalidate();
        return false;
    }
    if (!SafetyConfigSource_BeginWrite(&write_revision)) {
        return false;
    }

    g_safety_config_source.oil_level_frequency_hz =
        source->oil_level_frequency_hz;
    g_safety_config_source.oil_level_hysteresis_threshold_hz_x10 =
        source->oil_level_hysteresis_threshold_hz_x10;
    g_safety_config_source.max_motor_speed_m_min_x100 =
        source->max_motor_speed_m_min_x100;
    g_safety_config_source.tank_height_01mm = source->tank_height_01mm;
    g_safety_config_source.blind_zone_01mm = source->blind_zone_01mm;
    g_safety_config_source.source_integrity_crc32c =
        source->source_integrity_crc32c;
    g_safety_config_source.source_integrity_crc32c_inverse =
        source->source_integrity_crc32c_inverse;
    g_safety_config_source.commit.requested_generation =
        source->commit.requested_generation;
    g_safety_config_source.commit.completed_generation =
        source->commit.completed_generation;
    g_safety_config_source.commit.persisted_crc =
        source->commit.persisted_crc;
    g_safety_config_source.commit.save_pending =
        source->commit.save_pending;
    g_safety_config_source.commit.last_save_ok =
        source->commit.last_save_ok;
    g_safety_config_source.commit.redundancy_ok =
        source->commit.redundancy_ok;
    g_safety_config_source.commit.generation_exhausted =
        source->commit.generation_exhausted;

    /* 输出原值和测量字段共享同一次写事务，不先公布半份参数源。 */
    g_safety_config_source.output.ao.work_mode = source->output.ao.work_mode;
    g_safety_config_source.output.ao.current_mode = source->output.ao.current_mode;
    g_safety_config_source.output.ao.output_source = source->output.ao.output_source;
    g_safety_config_source.output.ao.current_correction_mA_x1000 =
        source->output.ao.current_correction_mA_x1000;
    g_safety_config_source.output.ao.fixed_current_mA_x100 =
        source->output.ao.fixed_current_mA_x100;
    g_safety_config_source.output.ao.range_0_01mm = source->output.ao.range_0_01mm;
    g_safety_config_source.output.ao.range_100_01mm = source->output.ao.range_100_01mm;
    g_safety_config_source.output.ao.damping_x10_s = source->output.ao.damping_x10_s;
    g_safety_config_source.output.ao.fault_mode = source->output.ao.fault_mode;
    g_safety_config_source.output.ao.fault_current_mA_x100 =
        source->output.ao.fault_current_mA_x100;
    g_safety_config_source.output.ao.error_level = source->output.ao.error_level;
    g_safety_config_source.output.ao.power_on_current_mA_x100 =
        source->output.ao.power_on_current_mA_x100;
    g_safety_config_source.output.ao.simulation_current_mA_x100 =
        source->output.ao.simulation_current_mA_x100;
    for (channel = 0U; channel < SAFETY_CONFIG_OUTPUT_RELAY_COUNT; channel++) {
        const SafetyRelayConfigSourceValues *input = &source->output.relay[channel];
        volatile SafetyRelayConfigSourceValues *relay =
            &g_safety_config_source.output.relay[channel];

        relay->operating_mode = input->operating_mode;
        relay->digital_source = input->digital_source;
        relay->contact_type = input->contact_type;
        relay->alarm_mode = input->alarm_mode;
        relay->error_value = input->error_value;
        relay->alarm_source = input->alarm_source;
        relay->HH_alarm_value = input->HH_alarm_value;
        relay->H_alarm_value = input->H_alarm_value;
        relay->L_alarm_value = input->L_alarm_value;
        relay->LL_alarm_value = input->LL_alarm_value;
        relay->alarm_hysteresis = input->alarm_hysteresis;
        relay->damping_factor = input->damping_factor;
        relay->clear_alarm = input->clear_alarm;
    }
    g_safety_config_source_staged = 1U;

    return SafetyConfigSource_EndWrite(write_revision);
}

/*
 * 函数用途：在完整代次和提交健康匹配时激活暂存镜像。
 * 调用场景：普通保存收尾，或受控重载释放门禁之后。
 * 关键约束：任一健康字段异常均保持准入关闭，不自动回退旧镜像。
 */
bool SafetyConfigSource_Activate(uint32_t expected_generation)
{
    uint32_t write_revision;
    bool source_ready;

    if (!SafetyConfigSource_BeginWrite(&write_revision)) {
        return false;
    }

    source_ready = (
        (((((
             ((
                 (g_safety_config_source_staged == 1U)) ? ((((
                 ((
                     (g_safety_config_source.commit.requested_generation ==
                      expected_generation)) ? ((
                     (g_safety_config_source.commit.completed_generation ==
                      expected_generation)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? ((((
             ((((
                 ((
                     (g_safety_config_source.commit.save_pending == 0U)) ? ((
                     (g_safety_config_source.commit.last_save_ok == 1U)) ? 1 : 0) : 0)) != 0)) ? ((((
                 ((
                     (g_safety_config_source.commit.redundancy_ok == 1U)) ? ((
                     (g_safety_config_source.commit.generation_exhausted == 0U)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0))) != 0;
    g_safety_config_source_active = source_ready ? 1U : 0U;
    if (!SafetyConfigSource_EndWrite(write_revision)) {
        return false;
    }

    return source_ready;
}

/*
 * 函数用途：在同一次修订内捕获完整源并构造既有测量快照。
 * 调用场景：预检同时消费源和测量值，单输出入口也复用本次完整验证。
 * 关键约束：重叠输出先拒绝且不写对象；独立输出在变化或失败时清空。
 */
SafetyConfigSnapshotResult SafetyConfigSource_CaptureWithMeasurement(
    SafetyConfigSourceSnapshot *out_source,
    SafetyConfigSnapshot *out_snapshot)
{
    SafetyConfigSnapshotResult result;
    uint32_t initial_revision;

    if ((out_source == NULL) || (out_snapshot == NULL) ||
        SafetyValue_ObjectsOverlap((const uint8_t *)out_source, sizeof(*out_source),
            (const uint8_t *)out_snapshot, sizeof(*out_snapshot))) {
        return SAFETY_CONFIG_SNAPSHOT_RESULT_INVALID_ARGUMENT;
    }

    (void)memset(out_source, 0, sizeof(*out_source));
    (void)memset(out_snapshot, 0, sizeof(*out_snapshot));
    initial_revision = g_safety_config_source_revision;
    if (g_safety_config_source_revision_exhausted != 0U) {
        return SAFETY_CONFIG_SNAPSHOT_RESULT_SOURCE_STATE_ERROR;
    }
    if ((initial_revision & 1UL) != 0UL) {
        return SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_CHANGED;
    }
    if ((((g_safety_config_source_staged != 1U)) ? 1 : (((g_safety_config_source_active != 1U)) ? 1 : 0))) {
        if (g_safety_config_source_revision_exhausted != 0U) {
            return SAFETY_CONFIG_SNAPSHOT_RESULT_SOURCE_STATE_ERROR;
        }
        if (g_safety_config_source_revision != initial_revision) {
            return SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_CHANGED;
        }
        return SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_NOT_COMMITTED;
    }

    SafetyConfigSource_CopySource(out_source);
    if (((
            (g_safety_config_source_revision != initial_revision)) ? 1 : ((
            (g_safety_config_source_active != 1U)) ? 1 : 0))) {
        (void)memset(out_source, 0, sizeof(*out_source));
        if (g_safety_config_source_revision_exhausted != 0U) {
            return SAFETY_CONFIG_SNAPSHOT_RESULT_SOURCE_STATE_ERROR;
        }
        return SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_CHANGED;
    }

    result = SafetyConfigSnapshot_Build(out_source, out_snapshot);
    if (((
            (g_safety_config_source_revision != initial_revision)) ? 1 : ((((
            ((
                (g_safety_config_source_revision_exhausted != 0U)) ? 1 : ((
                (g_safety_config_source_active != 1U)) ? 1 : 0))) != 0)) ? 1 : 0))) {
        /* 失效优先于纯值错误分类，任何旧代捕获都不能带回完整输出参数。 */
        (void)memset(out_source, 0, sizeof(*out_source));
        (void)memset(out_snapshot, 0, sizeof(*out_snapshot));
        if (g_safety_config_source_revision_exhausted != 0U) {
            return SAFETY_CONFIG_SNAPSHOT_RESULT_SOURCE_STATE_ERROR;
        }
        return SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_CHANGED;
    }

    if (result != SAFETY_CONFIG_SNAPSHOT_RESULT_OK) {
        (void)memset(out_source, 0, sizeof(*out_source));
    }
    return result;
}

/*
 * 函数用途：返回测量和完整输出参数的同代受检副本。
 * 调用场景：安全进入前冻结共用参数，不读取普通全局参数或硬件。
 * 关键约束：既有测量范围一并复核；原 AO 修正和阻尼值保持，不授予输出资格。
 */
SafetyConfigSnapshotResult SafetyConfigSource_Capture(
    SafetyConfigSourceSnapshot *out_source)
{
    SafetyConfigSnapshot snapshot;

    return SafetyConfigSource_CaptureWithMeasurement(out_source, &snapshot);
}

/*
 * 函数用途：返回原 schema 1 测量快照，复用完整源的同次验证。
 * 调用场景：安全界位测量启动预检以及原候选测试。
 * 关键约束：仍只返回六十字节测量配置，发布变化或错误时清空输出。
 */
SafetyConfigSnapshotResult SafetyConfigSnapshot_Capture(
    SafetyConfigSnapshot *out_snapshot)
{
    SafetyConfigSourceSnapshot source;

    return SafetyConfigSource_CaptureWithMeasurement(&source, out_snapshot);
}
