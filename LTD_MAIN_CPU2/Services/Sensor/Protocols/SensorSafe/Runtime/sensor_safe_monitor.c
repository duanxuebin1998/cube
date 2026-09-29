/*
 * 模块职责：实现 SensorSafe 运行快照的失败关闭门禁、双缓冲发布和独立截止时间。
 * 故障约束：任何门禁失败都撤销旧快照；只有完整通过的帧才能刷新截止时间。
 */
#include "Runtime/sensor_safe_monitor.h"

#include <string.h>

#define SENSOR_SAFE_REQUIRED_COMMON_STATUS \
    (SENSOR_SAFE_STATUS_SNAPSHOT_COHERENT | \
     SENSOR_SAFE_STATUS_DATA_VALID | \
     SENSOR_SAFE_STATUS_MODE_MATCH | \
     SENSOR_SAFE_STATUS_STREAM_ACTIVE | \
     SENSOR_SAFE_STATUS_CONFIG_MATCH | \
     SENSOR_SAFE_STATUS_SELF_TEST_OK | \
     SENSOR_SAFE_STATUS_MEASURE_STABLE)

#define SENSOR_SAFE_MONITOR_UART_BAUD       9600ULL
#define SENSOR_SAFE_MONITOR_BITS_PER_BYTE   10ULL
#define SENSOR_SAFE_MONITOR_MS_PER_SECOND   1000ULL

/*
 * 函数用途：饱和增加 monitor 诊断计数，避免长稳运行后回绕。
 * 调用场景：发布和撤销路径内部调用。
 * 关键约束：空指针不操作，达到 UINT32_MAX 后保持饱和。
 */
static void SensorSafeMonitor_Increment(uint32_t *counter)
{
    if ((counter != NULL) && (*counter != UINT32_MAX)) {
        (*counter)++;
    }
}

/*
 * 函数用途：比较运行帧 Profile 键与 START 契约是否逐字段一致。
 * 调用场景：公共头通过 CRC 后、任何业务载荷采用前调用。
 * 关键约束：必须精确匹配四元组，禁止按长度猜测 Profile。
 */
static uint8_t SensorSafeMonitor_ProfileKeyEqual(
    const SensorSafeProfileKey *left,
    const SensorSafeProfileKey *right)
{
    if ((left == NULL) || (right == NULL)) {
        return 0U;
    }
    return (uint8_t)((left->sensor_type == right->sensor_type) &&
                     (left->profile_id == right->profile_id) &&
                     (left->profile_version == right->profile_version) &&
                     (left->safety_function_id == right->safety_function_id));
}

/*
 * 函数用途：以失败关闭方式撤销快照并返回原始错误。
 * 调用场景：Publish 的任一门禁失败分支使用。
 * 关键约束：不压缩具体原因，便于 service 和恢复状态机保留故障归因。
 */
static SensorSafeResult SensorSafeMonitor_Fail(
    SensorSafeMonitorContext *context,
    SensorSafeResult reason)
{
    SensorSafeMonitor_Invalidate(context, reason);
    return reason;
}

/*
 * 函数用途：初始化双缓冲、截止时间和失效代际。
 * 调用场景：SensorSafe 服务启动以及服务整体重置时调用。
 * 关键约束：初始化后没有可读快照，必须重新 START 并接收合法首帧。
 */
void SensorSafeMonitor_Init(SensorSafeMonitorContext *context)
{
    if (context == NULL) {
        return;
    }
    (void)memset(context, 0, sizeof(*context));
    context->invalid_reason = SENSOR_SAFE_SNAPSHOT_INVALID;
}

/*
 * 函数用途：按 START 成功响应完成时间武装首帧截止时间和期望摘要。
 * 调用场景：client 完整验收 START 响应且切入 RX-only 前调用。
 * 关键约束：每次武装都撤销旧快照；Profile 必须完成生产准入。
 */
SensorSafeResult SensorSafeMonitor_Arm(
    SensorSafeMonitorContext *context,
    uint8_t source_address,
    uint64_t session_id,
    const SensorSafeProfileContract *contract,
    uint32_t safety_param_crc32,
    uint64_t start_response_complete_ms)
{
    if ((context == NULL) || (contract == NULL) ||
        (source_address == 0U) || (source_address == SENSOR_SAFE_CPU2_ADDRESS) ||
        (source_address == 0xFFU) || (session_id == 0U) ||
        (contract->timing.first_report_timeout_ms == 0U) ||
        (start_response_complete_ms >
         (UINT64_MAX - (uint64_t)contract->timing.first_report_timeout_ms))) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if ((contract->production_admitted == 0U) ||
        ((contract->admission_evidence & SENSOR_SAFE_ADMISSION_REQUIRED_MASK) !=
         SENSOR_SAFE_ADMISSION_REQUIRED_MASK)) {
        return SENSOR_SAFE_PROFILE_NOT_ADMITTED;
    }

    SensorSafeMonitor_Invalidate(context, SENSOR_SAFE_SNAPSHOT_INVALID);
    context->contract = contract;
    context->expected_session_id = session_id;
    context->expected_profile_config_crc32 = contract->profile_config_crc32;
    context->expected_safety_param_crc32 = safety_param_crc32;
    context->expected_source_address = source_address;
    context->start_response_complete_ms = start_response_complete_ms;
    context->first_frame_deadline_ms = start_response_complete_ms +
                                       (uint64_t)contract->timing.first_report_timeout_ms;
    context->snapshot_expire_time_ms = 0U;
    context->last_sof_time_ms = 0U;
    context->last_stream_seq = 0U;
    context->last_sample_counter = 0U;
    context->received_first_frame = 0U;
    context->armed = 1U;
    context->invalid_reason = SENSOR_SAFE_SNAPSHOT_INVALID;
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：执行公共运行帧全部门禁并通过双缓冲发布完整原始 Profile 载荷。
 * 调用场景：帧层和具体 Profile 解析均成功后由 service 调用。
 * 关键约束：SOF 与 complete 时间必须来自同一候选帧；任一失败立即撤销旧快照，调用方负责读写并发保护。
 */
SensorSafeResult SensorSafeMonitor_Publish(
    SensorSafeMonitorContext *context,
    const SensorSafeRuntimeReport *frame,
    SensorSafeResult profile_result,
    uint64_t rx_sof_time_ms,
    uint64_t rx_complete_time_ms,
    uint64_t now_ms)
{
    const SensorSafeRuntimeReportFields *fields;
    SensorSafeSnapshot *target;
    uint64_t frame_interval_deadline;
    uint64_t max_wire_time_ms;
    uint64_t data_age_budget;
    uint64_t data_age_deadline;
    uint64_t expire_time;
    uint64_t interval_ms;
    uint32_t sample_delta;
    uint64_t local_age_ms;
    uint64_t effective_age_ms;
    uint8_t next_slot;

    if ((context == NULL) || (frame == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    /* 未武装、线时长异常或 Profile 解析失败都撤销旧快照，坏帧不能刷新截止时间。 */
    if ((context->armed == 0U) || (context->contract == NULL)) {
        return SensorSafeMonitor_Fail(context, SENSOR_SAFE_STATE_ERROR);
    }
    if ((frame->frame_len != (uint8_t)(SENSOR_SAFE_RUNTIME_REPORT_HEADER_LEN +
                                      frame->fields.profile_payload_len +
                                      SENSOR_SAFE_CRC_LEN)) ||
        (frame->frame_len > SENSOR_SAFE_RUNTIME_REPORT_MAX_FRAME_LEN)) {
        return SensorSafeMonitor_Fail(context, SENSOR_SAFE_BAD_LENGTH);
    }
    if ((rx_complete_time_ms < rx_sof_time_ms) || (now_ms < rx_complete_time_ms)) {
        return SensorSafeMonitor_Fail(context, SENSOR_SAFE_BAD_LENGTH);
    }
    max_wire_time_ms =
        (((uint64_t)frame->frame_len * SENSOR_SAFE_MONITOR_BITS_PER_BYTE *
          SENSOR_SAFE_MONITOR_MS_PER_SECOND) +
         SENSOR_SAFE_MONITOR_UART_BAUD - 1ULL) /
        SENSOR_SAFE_MONITOR_UART_BAUD;
    if ((rx_complete_time_ms - rx_sof_time_ms) > max_wire_time_ms) {
        return SensorSafeMonitor_Fail(context,
                                       SENSOR_SAFE_DEADLINE_EXPIRED);
    }
    if (profile_result != SENSOR_SAFE_OK) {
        return SensorSafeMonitor_Fail(context, profile_result);
    }

    /* 来源、会话、契约摘要和状态诊断必须全部绑定当前 START，不接受部分有效帧。 */
    fields = &frame->fields;
    if (fields->src_id != context->expected_source_address) {
        return SensorSafeMonitor_Fail(context, SENSOR_SAFE_WRONG_SOURCE);
    }
    if ((fields->dst_id != SENSOR_SAFE_CPU2_ADDRESS) ||
        (fields->session_id != context->expected_session_id)) {
        return SensorSafeMonitor_Fail(context, SENSOR_SAFE_BAD_SESSION);
    }
    if ((SensorSafeMonitor_ProfileKeyEqual(&fields->profile_key,
                                             &context->contract->key) == 0U) ||
        (fields->profile_payload_len != context->contract->payload_len) ||
        ((fields->profile_payload_len != 0U) && (fields->profile_payload == NULL))) {
        return SensorSafeMonitor_Fail(context, SENSOR_SAFE_BAD_PROFILE);
    }
    if (fields->profile_config_crc32 != context->expected_profile_config_crc32) {
        return SensorSafeMonitor_Fail(context, SENSOR_SAFE_BAD_PROFILE_CONFIG);
    }
    if (fields->safety_param_crc32 != context->expected_safety_param_crc32) {
        return SensorSafeMonitor_Fail(context, SENSOR_SAFE_BAD_SAFETY_PARAM);
    }
    if (((fields->safety_status & SENSOR_SAFE_STATUS_ALLOWED_MASK) !=
         SENSOR_SAFE_REQUIRED_COMMON_STATUS) ||
        ((fields->safety_status & (uint16_t)(~SENSOR_SAFE_STATUS_ALLOWED_MASK)) != 0U)) {
        return SensorSafeMonitor_Fail(context, SENSOR_SAFE_BAD_STATUS);
    }
    if (((fields->safety_diag & (uint16_t)(~SENSOR_SAFE_DIAG_ALLOWED_MASK)) != 0U) ||
        ((fields->safety_diag & context->contract->whole_frame_reject_diag_mask) != 0U)) {
        return SensorSafeMonitor_Fail(context, SENSOR_SAFE_BAD_DIAGNOSTIC);
    }

    /* 首帧必须从序号一开始；后续帧必须保持严格递增并落在冻结时间窗内。 */
    if (context->received_first_frame == 0U) {
        if ((fields->stream_seq != 1U) || (fields->sample_counter == 0U)) {
            return SensorSafeMonitor_Fail(context, SENSOR_SAFE_BAD_SEQUENCE);
        }
        if ((rx_sof_time_ms < context->start_response_complete_ms) ||
            (rx_sof_time_ms > context->first_frame_deadline_ms)) {
            return SensorSafeMonitor_Fail(context, SENSOR_SAFE_DEADLINE_EXPIRED);
        }
    } else {
        sample_delta = fields->sample_counter - context->last_sample_counter;
        if ((context->last_stream_seq == UINT32_MAX) ||
            (fields->stream_seq != (context->last_stream_seq + 1U)) ||
            (fields->sample_counter <= context->last_sample_counter) ||
            (context->contract->max_sample_counter_delta == 0U) ||
            (sample_delta > context->contract->max_sample_counter_delta)) {
            return SensorSafeMonitor_Fail(context, SENSOR_SAFE_BAD_SEQUENCE);
        }
        interval_ms = rx_sof_time_ms - context->last_sof_time_ms;
        if ((rx_sof_time_ms < context->last_sof_time_ms) ||
            (interval_ms < context->contract->timing.min_inter_report_ms) ||
            (interval_ms > context->contract->timing.max_inter_report_ms)) {
            return SensorSafeMonitor_Fail(context, SENSOR_SAFE_DEADLINE_EXPIRED);
        }
    }

    /* 传感器报告年龄和本地传输年龄合并计算，任一溢出或超限都按陈旧数据处理。 */
    if (fields->data_age_ms >= context->contract->timing.max_data_age_ms) {
        return SensorSafeMonitor_Fail(context, SENSOR_SAFE_DATA_STALE);
    }
    local_age_ms = now_ms - rx_sof_time_ms;
    if ((rx_sof_time_ms > now_ms) ||
        (local_age_ms > (UINT64_MAX - (uint64_t)fields->data_age_ms))) {
        return SensorSafeMonitor_Fail(context, SENSOR_SAFE_DATA_STALE);
    }
    effective_age_ms = local_age_ms + (uint64_t)fields->data_age_ms;
    if (effective_age_ms >= context->contract->timing.max_data_age_ms) {
        return SensorSafeMonitor_Fail(context, SENSOR_SAFE_DATA_STALE);
    }
    if (rx_sof_time_ms >
        (UINT64_MAX - (uint64_t)context->contract->timing.max_inter_report_ms)) {
        return SensorSafeMonitor_Fail(context, SENSOR_SAFE_DEADLINE_EXPIRED);
    }
    data_age_budget = (uint64_t)context->contract->timing.max_data_age_ms -
                      (uint64_t)fields->data_age_ms;
    if (rx_sof_time_ms > (UINT64_MAX - data_age_budget)) {
        return SensorSafeMonitor_Fail(context, SENSOR_SAFE_DEADLINE_EXPIRED);
    }
    frame_interval_deadline = rx_sof_time_ms +
                              (uint64_t)context->contract->timing.max_inter_report_ms;
    data_age_deadline = rx_sof_time_ms + data_age_budget;
    expire_time = (frame_interval_deadline < data_age_deadline) ?
                  frame_interval_deadline : data_age_deadline;
    if (now_ms >= expire_time) {
        return SensorSafeMonitor_Fail(context, SENSOR_SAFE_DEADLINE_EXPIRED);
    }

    next_slot = (uint8_t)(context->active_slot ^ 1U);
    target = &context->slots[next_slot];
    (void)memset(target, 0, sizeof(*target));
    target->profile_key = fields->profile_key;
    target->session_id = fields->session_id;
    target->rx_sof_time_ms = rx_sof_time_ms;
    target->rx_complete_time_ms = rx_complete_time_ms;
    target->expire_time_ms = expire_time;
    target->stream_seq = fields->stream_seq;
    target->sample_counter = fields->sample_counter;
    target->profile_config_crc32 = fields->profile_config_crc32;
    target->safety_param_crc32 = fields->safety_param_crc32;
    target->effective_age_ms = (uint32_t)effective_age_ms;
    target->data_age_ms = fields->data_age_ms;
    target->safety_status = fields->safety_status;
    target->safety_diag = fields->safety_diag;
    target->source_address = fields->src_id;
    target->profile_payload_len = fields->profile_payload_len;
    if (fields->profile_payload_len != 0U) {
        (void)memcpy(target->profile_payload, fields->profile_payload,
                     fields->profile_payload_len);
    }
    context->generation++;
    if (context->generation == 0U) {
        context->generation = 1U;
    }
    target->generation = context->generation;
    context->snapshot_expire_time_ms = expire_time;
    context->last_sof_time_ms = rx_sof_time_ms;
    context->last_stream_seq = fields->stream_seq;
    context->last_sample_counter = fields->sample_counter;
    context->received_first_frame = 1U;
    context->active_slot = next_slot;
    context->valid = 1U;
    context->invalid_reason = SENSOR_SAFE_OK;
    SensorSafeMonitor_Increment(&context->publish_count);
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：读取仍在独立截止时间内的一致快照。
 * 调用场景：业务层消费当前安全测量值时调用。
 * 关键约束：读取侧重新核对代际和本地年龄，失败时清零输出且不返回旧数据。
 */
SensorSafeResult SensorSafeMonitor_Read(
    SensorSafeMonitorContext *context,
    uint64_t now_ms,
    SensorSafeSnapshot *snapshot)
{
    uint32_t generation_before;
    uint32_t generation_after;
    uint64_t local_age_ms;
    uint64_t effective_age_ms;
    uint8_t slot;

    if ((context == NULL) || (snapshot == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    /* 失效、过期或并发代际变化时先清零输出，禁止调用方沿用旧快照。 */
    if (context->valid == 0U) {
        (void)memset(snapshot, 0, sizeof(*snapshot));
        return context->invalid_reason;
    }
    if (now_ms >= context->snapshot_expire_time_ms) {
        SensorSafeMonitor_Invalidate(context, SENSOR_SAFE_DEADLINE_EXPIRED);
        (void)memset(snapshot, 0, sizeof(*snapshot));
        return SENSOR_SAFE_DEADLINE_EXPIRED;
    }

    generation_before = context->generation;
    slot = context->active_slot;
    *snapshot = context->slots[slot];
    generation_after = context->generation;
    if ((generation_before != generation_after) ||
        (snapshot->generation != generation_after) ||
        (slot != context->active_slot) || (context->valid == 0U)) {
        (void)memset(snapshot, 0, sizeof(*snapshot));
        return SENSOR_SAFE_SNAPSHOT_INVALID;
    }
    if (now_ms < snapshot->rx_sof_time_ms) {
        SensorSafeMonitor_Invalidate(context, SENSOR_SAFE_DATA_STALE);
        (void)memset(snapshot, 0, sizeof(*snapshot));
        return SENSOR_SAFE_DATA_STALE;
    }
    local_age_ms = now_ms - snapshot->rx_sof_time_ms;
    effective_age_ms = local_age_ms + (uint64_t)snapshot->data_age_ms;
    if ((effective_age_ms > UINT32_MAX) ||
        (effective_age_ms >= context->contract->timing.max_data_age_ms)) {
        SensorSafeMonitor_Invalidate(context, SENSOR_SAFE_DATA_STALE);
        (void)memset(snapshot, 0, sizeof(*snapshot));
        return SENSOR_SAFE_DATA_STALE;
    }
    snapshot->effective_age_ms = (uint32_t)effective_age_ms;
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：立即撤销已发布快照并保存首个具体失效原因。
 * 调用场景：任何帧、流、总线、退出或发送门禁错误时调用。
 * 关键约束：推进代际后再清 valid，调用路径不打印、不阻塞。
 */
void SensorSafeMonitor_Invalidate(SensorSafeMonitorContext *context,
                                    SensorSafeResult reason)
{
    if (context == NULL) {
        return;
    }
    context->generation++;
    if (context->generation == 0U) {
        context->generation = 1U;
    }
    if ((context->valid != 0U) ||
        (context->invalid_reason == SENSOR_SAFE_SNAPSHOT_INVALID) ||
        (context->invalid_reason == SENSOR_SAFE_OK)) {
        context->invalid_reason = (reason == SENSOR_SAFE_OK) ?
                                  SENSOR_SAFE_SNAPSHOT_INVALID : reason;
    }
    context->valid = 0U;
    context->armed = 0U;
    SensorSafeMonitor_Increment(&context->invalidate_count);
}

/*
 * 函数用途：执行独立于 UART 收帧事件的首帧和快照截止时间检查。
 * 调用场景：主循环或安全定时任务周期调用。
 * 关键约束：到期即撤销快照并返回 DEADLINE_EXPIRED，坏帧不能刷新截止时间。
 */
SensorSafeResult SensorSafeMonitor_Tick(
    SensorSafeMonitorContext *context,
    uint64_t now_ms)
{
    if (context == NULL) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    /* 独立定时检查确保无新字节到达时也能在截止点立即失败关闭。 */
    if ((context->armed != 0U) &&
        (context->received_first_frame == 0U) &&
        (now_ms >= context->first_frame_deadline_ms)) {
        SensorSafeMonitor_Invalidate(context, SENSOR_SAFE_DEADLINE_EXPIRED);
        return SENSOR_SAFE_DEADLINE_EXPIRED;
    }
    if ((context->valid != 0U) &&
        (now_ms >= context->snapshot_expire_time_ms)) {
        SensorSafeMonitor_Invalidate(context, SENSOR_SAFE_DEADLINE_EXPIRED);
        return SENSOR_SAFE_DEADLINE_EXPIRED;
    }
    return SENSOR_SAFE_OK;
}
