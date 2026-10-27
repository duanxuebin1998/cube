/* 纯RAM生命周期模型，复用公开值接口，不持有硬件。 */
#include "app_interface_simulation.h"

#if defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1)

#include <limits.h>
#include <stddef.h>
#include <string.h>
#include "serial_command_parser.h"

#define APP_INTERFACE_SIMULATION_FAULT_PROTOCOL 0x53494D01UL
#define APP_INTERFACE_SIMULATION_FAULT_MODEL 0x53494D02UL

/* 读取该RAM运行的显式虚拟时钟，不授板级时间权。 */
static uint8_t AppInterfaceSimulation_OwnerClock(void *provider, uint64_t *now_ms)
{
    AppInterfaceSimulation *context = (AppInterfaceSimulation *)provider;
    if ((context == NULL) || (now_ms == NULL)) { return 0U; }
    *now_ms = context->now_ms;
    return 1U;
}

/* provider只读RAM模型，票和日志均携带域；这些回调不能装入板级provider。 */
static AppInterfaceOwnerResult AppInterfaceSimulation_ReadFacts(void *provider,
    AppInterfaceOwnerFacts *facts)
{
    AppInterfaceSimulation *context = (AppInterfaceSimulation *)provider;
    if ((context == NULL) || (facts == NULL) ||
        (context->fact_sequence == UINT64_MAX)) { return APP_INTERFACE_OWNER_FAILED; }
    (void)memset(facts, 0, sizeof(*facts));
    facts->captured_at_ms = context->now_ms;
    facts->observation_sequence = ++context->fact_sequence;
    facts->provider_generation = 1U;
    facts->config_generation = 1U;
    facts->resource_generation = 1U;
    facts->output_generation = 1U;
    facts->flags = APP_INTERFACE_OWNER_COMMAND_CLOSED |
        APP_INTERFACE_OWNER_ORDINARY_DRAINED | APP_INTERFACE_OWNER_CONFIG_MATCH;
    if (context->model_resources_held != 0U) {
        facts->flags |= APP_INTERFACE_OWNER_UART_HELD | APP_INTERFACE_OWNER_MOTION_HELD |
            APP_INTERFACE_OWNER_PERSISTENCE_READY;
        if (context->config.deny_model_output_resource == 0U) {
            facts->flags |= APP_INTERFACE_OWNER_OUTPUT_HELD;
        }
    }
    if ((context->speed_x100 == 0U) &&
        (context->direction == SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED)) {
        facts->flags |= APP_INTERFACE_OWNER_MOTION_STOPPED;
    }
    if ((context->sensor_stopped != 0U) &&
        (context->peer.state != APP_INTERFACE_SIMULATION_PEER_STREAMING)) {
        facts->flags |= APP_INTERFACE_OWNER_SENSOR_STOPPED;
    }
    if (context->model_ordinary_restored != 0U) {
        facts->flags |= APP_INTERFACE_OWNER_MODE_ORDINARY |
            APP_INTERFACE_OWNER_RESOURCES_ORDINARY | APP_INTERFACE_OWNER_UART_ORDINARY;
        if ((context->outputs_safe != 0U) && (context->result_valid == 0U)) {
            facts->flags |= APP_INTERFACE_OWNER_OUTPUTS_ORDINARY;
        }
    }
    return APP_INTERFACE_OWNER_OK;
}

/* 只恢复RAM模型普通域，不能调用真实普通owner。 */
static AppInterfaceOwnerResult AppInterfaceSimulation_BeginOrdinary(void *provider,
    const AppInterfaceOwnerTicket *ticket, uint32_t action_id,
    uint64_t issued_at_ms, uint64_t deadline_ms)
{
    AppInterfaceSimulation *context = (AppInterfaceSimulation *)provider;
    (void)issued_at_ms;
    if ((ticket == NULL) || (ticket->domain != APP_INTERFACE_OWNER_RAM_SIMULATION) ||
        (action_id == 0U) || (context->now_ms >= deadline_ms) ||
        (context->speed_x100 != 0U) || (context->result_valid != 0U) ||
        (context->outputs_safe == 0U) || (context->sensor_stopped == 0U) ||
        (context->peer.state == APP_INTERFACE_SIMULATION_PEER_STREAMING) ||
        (context->service.bus.pending.active != 0U)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    context->model_ordinary_restored = 1U;
    return APP_INTERFACE_OWNER_OK;
}

/* 写同一RAM模型日志，票域始终为模拟。 */
static AppInterfaceOwnerResult AppInterfaceSimulation_WriteJournal(void *provider,
    const AppInterfaceOwnerJournal *record)
{
    AppInterfaceSimulation *context = (AppInterfaceSimulation *)provider;
    if ((record == NULL) || (record->domain != APP_INTERFACE_OWNER_RAM_SIMULATION)) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    context->stored_journal = *record;
    context->journal_present = 1U;
    return APP_INTERFACE_OWNER_OK;
}

/* 独立读取RAM日志副本，不生成实际FRAM证明。 */
static AppInterfaceOwnerResult AppInterfaceSimulation_ReadJournal(void *provider,
    AppInterfaceOwnerJournal *record)
{
    AppInterfaceSimulation *context = (AppInterfaceSimulation *)provider;
    if ((record == NULL) || (context->journal_present == 0U)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    *record = context->stored_journal;
    return APP_INTERFACE_OWNER_OK;
}

/* 仅释放模型资源标志，不释放任何硬件owner。 */
static AppInterfaceOwnerResult AppInterfaceSimulation_ReleaseResources(void *provider,
    const AppInterfaceOwnerTicket *ticket)
{
    AppInterfaceSimulation *context = (AppInterfaceSimulation *)provider;
    if ((ticket == NULL) || (ticket->domain != APP_INTERFACE_OWNER_RAM_SIMULATION) ||
        (context->model_ordinary_restored == 0U) ||
        (context->model_resources_held == 0U)) { return APP_INTERFACE_OWNER_FAILED; }
    context->model_resources_held = 0U;
    return APP_INTERFACE_OWNER_OK;
}

/* 有界推进虚拟时间，溢出直接拒绝。 */
static uint8_t AppInterfaceSimulation_AddTime(uint64_t now_ms, uint32_t delay_ms,
    uint64_t *deadline)
{
    if (now_ms > UINT64_MAX - (uint64_t)delay_ms) { return 0U; }
    *deadline = now_ms + (uint64_t)delay_ms;
    return 1U;
}

/* 锁存模型错误，后续仍由原运行核安排TRIP。 */
static void AppInterfaceSimulation_Fail(AppInterfaceSimulation *context,
    SensorSafeResult result)
{
    if (context->protocol_result == SENSOR_SAFE_OK) {
        context->protocol_result = result;
    }
    if (context->fault_requested == 0U) {
        context->fault_code = APP_INTERFACE_SIMULATION_FAULT_PROTOCOL;
    }
    context->fault_requested = 1U;
    context->sample_valid = 0U;
    context->result_valid = 0U;
    context->published_result.valid = 0U;
    if (context->initialized == 1U) { context->active = 1U; }
}

/* 从模型位置计算源频率，不能替代真实传感器。 */
static SensorSafeResult AppInterfaceSimulation_Frequency(
    AppInterfaceSimulation *context)
{
    int64_t delta = (int64_t)context->position_01mm -
        (int64_t)context->config.interface_position_01mm;
    int64_t gain = (int64_t)context->config.frequency_gain_hz_x1000_per_01mm;
    int64_t frequency;
    if ((delta > 0 && delta > (INT64_MAX -
         context->config.runtime.fixed_frequency.target_frequency_hz_x1000) / gain) ||
        (delta < 0 && delta < INT64_MIN / gain)) {
        return SENSOR_SAFE_DATA_INVALID;
    }
    frequency = (int64_t)context->config.runtime.fixed_frequency.target_frequency_hz_x1000 +
        delta * gain;
    if ((frequency <= 0) || (frequency > UINT32_MAX)) {
        return SENSOR_SAFE_DATA_INVALID;
    }
    context->frequency_hz_x1000 = (uint32_t)frequency;
    return SENSOR_SAFE_OK;
}

/* 按显式模型时间积分位置，原始轨迹越界拒绝。 */
static SensorSafeResult AppInterfaceSimulation_Integrate(
    AppInterfaceSimulation *context, uint64_t target_ms)
{
    uint64_t elapsed;
    uint64_t magnitude;
    int64_t numerator;
    if (target_ms < context->model_time_ms) { return SENSOR_SAFE_DEADLINE_EXPIRED; }
    elapsed = target_ms - context->model_time_ms;
    if ((context->speed_x100 != 0U) &&
        (elapsed > (uint64_t)INT64_MAX / context->speed_x100)) {
        return SENSOR_SAFE_DATA_INVALID;
    }
    magnitude = elapsed * context->speed_x100;
    numerator = context->position_numerator;
    if (context->direction == SAFETY_FIXED_FREQUENCY_DIRECTION_UP) {
        if (numerator > INT64_MAX - (int64_t)magnitude) { return SENSOR_SAFE_DATA_INVALID; }
        numerator += (int64_t)magnitude;
    } else if (context->direction == SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN) {
        if (numerator < INT64_MIN + (int64_t)magnitude) { return SENSOR_SAFE_DATA_INVALID; }
        numerator -= (int64_t)magnitude;
    }
    if ((numerator / 600LL < context->config.runtime.minimum_position_01mm) ||
        (numerator / 600LL > context->config.runtime.maximum_position_01mm)) {
        return SENSOR_SAFE_DATA_INVALID;
    }
    context->position_numerator = numerator;
    context->position_01mm = (int32_t)(numerator / 600LL);
    context->model_time_ms = target_ms;
    return AppInterfaceSimulation_Frequency(context);
}

/* 在动作真实模型生效时刻分段积分。 */
static SensorSafeResult AppInterfaceSimulation_AdvanceModel(
    AppInterfaceSimulation *context, uint64_t target_ms)
{
    SensorSafeResult result;
    if ((context->pending.type != SAFETY_RUNTIME_ACTION_NONE) &&
        (context->action_applied == 0U) &&
        /* 新取消/故障已到达时不再让尚未生效的MOVE生效，旧运动仍按原轨迹积分至当前。 */
        !((context->pending.type == SAFETY_RUNTIME_ACTION_MOTION_MOVE) &&
          (context->cancel_requested != 0U || context->runtime.cancel_requested != 0U ||
           context->fault_requested != 0U)) &&
        (context->action_apply_at_ms <= target_ms)) {
        result = AppInterfaceSimulation_Integrate(context, context->action_apply_at_ms);
        if (result != SENSOR_SAFE_OK) { return result; }
        if (context->pending.type == SAFETY_RUNTIME_ACTION_MOTION_MOVE) {
            context->direction = context->pending.direction;
            context->speed_x100 = context->pending.speed_x100;
        } else if ((context->pending.type == SAFETY_RUNTIME_ACTION_MOTION_STOP) ||
                   (context->pending.type == SAFETY_RUNTIME_ACTION_TRIP)) {
            context->direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
            context->speed_x100 = 0U;
        }
        if (context->pending.type == SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) {
            context->result_valid = 1U;
            context->outputs_safe = 0U;
            context->published_result.captured_at_ms = context->action_apply_at_ms;
            context->published_result.position_01mm = context->pending.position_01mm;
            context->published_result.frequency_hz_x1000 = context->pending.frequency_hz_x1000;
            context->published_result.sample_counter = context->pending.sample_counter;
            context->published_result.valid = 1U;
        } else if ((context->pending.type == SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE) ||
                   (context->pending.type == SAFETY_RUNTIME_ACTION_TRIP)) {
            context->result_valid = 0U;
            context->outputs_safe = 1U;
            context->published_result.valid = 0U;
        }
        context->action_applied = 1U;
    }
    return AppInterfaceSimulation_Integrate(context, target_ms);
}

/* 完整控制事务交原Service/Client处理，原动作截止不续期。 */
static SensorSafeResult AppInterfaceSimulation_QueueControl(
    AppInterfaceSimulation *context, uint8_t command, uint64_t now_ms)
{
    uint64_t remaining;
    if (context->service.bus.pending.active != 0U) { return SENSOR_SAFE_BUSY; }
    if (now_ms >= context->runtime.pending_deadline_ms) { return SENSOR_SAFE_DEADLINE_EXPIRED; }
    remaining = context->runtime.pending_deadline_ms - now_ms;
    if (command == (uint8_t)SENSOR_SAFE_CMD_HELLO) {
        if (context->host_nonce == UINT32_MAX) { return SENSOR_SAFE_SEQUENCE_EXHAUSTED; }
        ++context->host_nonce;
        return SensorSafeService_Hello(&context->service, 0U, context->host_nonce,
            now_ms, (uint32_t)remaining);
    }
    if (command == (uint8_t)SENSOR_SAFE_CMD_START_STREAM) {
        /* 已提交的START即使响应未回也可能启流，清理债务不能等待ACK才登记。 */
        context->sensor_stopped = 0U;
        return SensorSafeService_StartRamSimulation(&context->service,
            context->config.peer.safety_param_crc32, now_ms, (uint32_t)remaining);
    }
    return SensorSafeService_Stop(&context->service, now_ms, (uint32_t)remaining);
}

/* 传输层只提供原字节和线时，事务匹配、会话与状态提交统一由原服务完成。 */
static SensorSafeResult AppInterfaceSimulation_ProcessControl(
    AppInterfaceSimulation *context, uint64_t now_ms)
{
    SensorSafeResult result;
    uint8_t command = context->service.bus.pending.command;
    if (context->sensor_fault == APP_INTERFACE_SIMULATION_SENSOR_OFFLINE) { return SENSOR_SAFE_OK; }
    result = SensorSafeTransport_Receive(&context->service.transport, context->response.bytes,
        sizeof(context->response.bytes), &context->response.length, 1U);
    if (result == SENSOR_SAFE_TIMEOUT) { return SENSOR_SAFE_OK; }
    if (result != SENSOR_SAFE_OK) { return result; }
    context->response.sof_ms = context->peer.transport_received.sof_ms;
    context->response.complete_ms = context->peer.transport_received.complete_ms;
    result = SensorSafeService_HandleControlResponse(&context->service,
        context->response.bytes, context->response.length, context->response.complete_ms);
    if (result != SENSOR_SAFE_OK) { return result; }
    if (command == (uint8_t)SENSOR_SAFE_CMD_HELLO) {
        context->sensor_stopped = 1U;
        context->frame_frozen = 0U;
        context->sample_valid = 0U;
    } else if (command == (uint8_t)SENSOR_SAFE_CMD_STOP_STREAM) {
        /* STOP响应只启动原服务的静默确认，不能提前记为停止完成。 */
        context->frame_frozen = 0U;
        context->sample_valid = 0U;
    }
    if ((command == (uint8_t)SENSOR_SAFE_CMD_HELLO) &&
        (context->pending.type == SAFETY_RUNTIME_ACTION_SENSOR_START) &&
        context->cancel_requested == 0U && context->runtime.cancel_requested == 0U &&
        context->fault_requested == 0U &&
        context->runtime.state != SAFETY_RUNTIME_STATE_EXITING &&
        context->runtime.state != SAFETY_RUNTIME_STATE_FAULT_LOCKED) {
        return AppInterfaceSimulation_QueueControl(context,
            (uint8_t)SENSOR_SAFE_CMD_START_STREAM, now_ms);
    }
    return SENSOR_SAFE_OK;
}

/* 运行帧共用原Service的CRC、身份、序号、诊断、时序和快照发布；这里只组合RAM位置。 */
static SensorSafeResult AppInterfaceSimulation_DecodeRuntime(
    AppInterfaceSimulation *context, const AppInterfaceSimulationFrame *frame,
    uint64_t now_ms)
{
    SensorSafeDm4Payload payload;
    SensorSafeSnapshot metadata;
    SensorSafeResult result = SensorSafeService_HandleRuntimeReport(&context->service,
        frame->bytes, frame->length, frame->sof_ms, frame->complete_ms, now_ms);
    if (result != SENSOR_SAFE_OK) { return result; }
    result = SensorSafeService_ReadDm4Snapshot(&context->service, now_ms, &payload, &metadata);
    if (result != SENSOR_SAFE_OK) { return result; }
    if (metadata.effective_age_ms > context->config.runtime.maximum_sample_age_ms) {
        return SENSOR_SAFE_DATA_STALE;
    }
    context->frame_count = context->service.accepted_frame_count;
    (void)memset(&context->pending_sample, 0, sizeof(context->pending_sample));
    context->pending_sample.frequency_hz_x1000 = payload.level_frequency_hz_x1000;
    context->pending_sample.sample_counter = metadata.sample_counter;
    context->pending_sample.data_age_ms = metadata.effective_age_ms;
    context->pending_sample.position_01mm = context->frame_position_01mm;
    context->pending_sample.quality_ok = 1U;
    context->sample_valid = 1U;
    context->rx_sof_ms = metadata.rx_sof_time_ms;
    context->rx_complete_ms = metadata.rx_complete_time_ms;
    context->effective_age_ms = metadata.effective_age_ms;
    return SENSOR_SAFE_OK;
}

/* 复用真实UART6字节组帧器；虚拟捕获为字节接收完成时间，发送起点与接收SOF相差2ms。 */
static SensorSafeResult AppInterfaceSimulation_ReceiveBytes(
    AppInterfaceSimulation *context, AppInterfaceSimulationFrame *frame,
    uint64_t now_ms)
{
    SensorSafeUart6Event event;
    SensorSafeRuntimeReport report;
    SensorSafeResult result = SENSOR_SAFE_TIMEOUT;
    size_t index;
    if ((context->sensor_fault == APP_INTERFACE_SIMULATION_SENSOR_CRC) &&
        (context->sensor_fault_consumed == 0U)) {
        frame->bytes[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_PROFILE_PAYLOAD + 16U] ^= 1U;
        context->sensor_fault_consumed = 1U;
    } else if ((context->sensor_fault == APP_INTERFACE_SIMULATION_SENSOR_QUALITY) &&
               (context->sensor_fault_consumed == 0U)) {
        result = SensorSafeFrame_DecodeRuntimeReport(frame->bytes, frame->length, &report);
        if (result != SENSOR_SAFE_OK) { return result; }
        report.fields.safety_diag |= SENSOR_SAFE_DIAG_LOW_SIGNAL_QUALITY;
        /* 重编码会真实重算CRC；本项注入的是诊断故障。 */
        {
            uint8_t payload[SENSOR_SAFE_DM4_PAYLOAD_LEN];
            (void)memcpy(payload, report.fields.profile_payload, sizeof(payload));
            payload[SENSOR_SAFE_DM4_OFFSET_SIGNAL_QUALITY] = 0U;
            report.fields.profile_payload = payload;
            result = SensorSafeFrame_EncodeRuntimeReport(&report.fields,
                frame->bytes, sizeof(frame->bytes), &frame->length);
        }
        if (result != SENSOR_SAFE_OK) { return result; }
        context->sensor_fault_consumed = 1U;
    }
    for (index = 0U; index < frame->length; index++) {
        uint64_t capture_ms = frame->sof_ms +
            (((uint64_t)(index + 1U) * 10000ULL + 9599ULL) / 9600ULL);
        result = SensorSafeUart6Rx_PushByte(&context->receiver,
            frame->bytes[index], capture_ms, 1U, &event);
        if ((result != SENSOR_SAFE_OK) && (result != SENSOR_SAFE_TIMEOUT)) {
            SensorSafeService_ReportReceiveError(&context->service, result, capture_ms);
            return result;
        }
        if ((result == SENSOR_SAFE_OK) && (index + 1U != frame->length)) {
            return SENSOR_SAFE_BAD_LENGTH;
        }
    }
    if ((result != SENSOR_SAFE_OK) || (event.timestamp_valid != 1U) ||
        (event.frame_len != SENSOR_SAFE_DM4_FRAME_LEN)) {
        SensorSafeService_ReportReceiveError(&context->service, SENSOR_SAFE_BAD_LENGTH, frame->complete_ms);
        return SENSOR_SAFE_BAD_LENGTH;
    }
    (void)memcpy(frame->bytes, event.frame, event.frame_len);
    frame->sof_ms = event.rx_sof_time_ms;
    frame->complete_ms = event.rx_complete_time_ms;
    context->rx_sof_ms = frame->sof_ms;
    context->rx_complete_ms = frame->complete_ms;
    context->effective_age_ms = (uint32_t)(now_ms - frame->sof_ms +
        APP_INTERFACE_SIMULATION_FIRST_BYTE_MS);
    return AppInterfaceSimulation_DecodeRuntime(context, frame, now_ms);
}

/* SOF时冻结载荷/坐标，模拟9600/8N1链路全部92字节完成后才交付同一原始帧。 */
static SensorSafeResult AppInterfaceSimulation_ReceiveRuntime(
    AppInterfaceSimulation *context, uint64_t now_ms)
{
    AppInterfaceSimulationFrame frame;
    SensorSafeDm4Payload payload;
    SensorSafeResult result;
    uint64_t sof_ms;
    uint64_t skip;
    uint8_t delivered = 0U;
    if ((context->sensor_fault == APP_INTERFACE_SIMULATION_SENSOR_TIMEOUT) ||
        (context->sensor_fault == APP_INTERFACE_SIMULATION_SENSOR_OFFLINE)) {
        /* 注入丢帧只丢接收字节；已排入虚拟线的帧按原完成时刻消耗，不能永久占住在途标记。 */
        if ((context->frame_frozen != 0U) &&
            (now_ms >= context->frame_sof_ms + APP_INTERFACE_SIMULATION_RUNTIME_WIRE_MS)) {
            result = AppInterfaceSimulationPeer_TakeRuntime(&context->peer,
                context->frame_sof_ms + APP_INTERFACE_SIMULATION_RUNTIME_WIRE_MS, &frame);
            if (result != SENSOR_SAFE_OK) { return result; }
            context->frame_frozen = 0U;
        }
        return SENSOR_SAFE_OK;
    }
    if ((context->frame_frozen != 0U) &&
        (now_ms >= context->frame_sof_ms + APP_INTERFACE_SIMULATION_RUNTIME_WIRE_MS)) {
        result = AppInterfaceSimulationPeer_TakeRuntime(&context->peer,
            context->frame_sof_ms + APP_INTERFACE_SIMULATION_RUNTIME_WIRE_MS, &frame);
        if (result != SENSOR_SAFE_OK) { return result; }
        result = AppInterfaceSimulation_ReceiveBytes(context, &frame, now_ms);
        context->frame_frozen = 0U;
        if (result != SENSOR_SAFE_OK) { return result; }
        delivered = 1U;
    }
    if ((context->peer.state == APP_INTERFACE_SIMULATION_PEER_STREAMING) &&
        (context->frame_frozen == 0U) && (context->peer.next_sof_ms <= now_ms)) {
        sof_ms = context->peer.next_sof_ms;
        skip = (now_ms - sof_ms) / context->config.peer.report_period_ms;
        sof_ms += skip * context->config.peer.report_period_ms;
        result = AppInterfaceSimulation_AdvanceModel(context, sof_ms);
        if (result != SENSOR_SAFE_OK) { return result; }
        payload = context->config.initial_sample;
        payload.level_frequency_hz_x1000 = context->frequency_hz_x1000;
        result = AppInterfaceSimulationPeer_SetSample(&context->peer, &payload);
        if (result != SENSOR_SAFE_OK) { return result; }
        result = AppInterfaceSimulationPeer_FreezeRuntimeAtSof(&context->peer, sof_ms);
        if (result != SENSOR_SAFE_OK) { return result; }
        context->frame_sof_ms = sof_ms;
        context->frame_position_01mm = context->position_01mm;
        context->frame_frozen = 1U;
        if ((delivered == 0U) &&
            (sof_ms <= UINT64_MAX - APP_INTERFACE_SIMULATION_RUNTIME_WIRE_MS) &&
            (now_ms >= sof_ms + APP_INTERFACE_SIMULATION_RUNTIME_WIRE_MS)) {
            result = AppInterfaceSimulationPeer_TakeRuntime(&context->peer,
                sof_ms + APP_INTERFACE_SIMULATION_RUNTIME_WIRE_MS, &frame);
            if (result != SENSOR_SAFE_OK) { return result; }
            result = AppInterfaceSimulation_ReceiveBytes(context, &frame, now_ms);
            context->frame_frozen = 0U;
            if (result != SENSOR_SAFE_OK) { return result; }
        }
    }
    return SENSOR_SAFE_OK;
}

/* 按模型生效时刻排原动作，不提前生成完成事件。 */
static SensorSafeResult AppInterfaceSimulation_BeginAction(
    AppInterfaceSimulation *context, const SafetyRuntimeAction *action, uint64_t now_ms)
{
    if ((context->qualification_granted == 0U) ||
        (((action->type == SAFETY_RUNTIME_ACTION_MOTION_MOVE) ||
          (action->type == SAFETY_RUNTIME_ACTION_RESULT_PUBLISH)) &&
         (AppInterfaceOwner_Check(&context->owner, &context->owner_ticket, now_ms) !=
          APP_INTERFACE_OWNER_OK))) { return SENSOR_SAFE_STATE_ERROR; }
    context->pending = *action;
    context->action_started_ms = now_ms;
    context->action_applied = 0U;
    context->sample_valid = 0U;
    if (AppInterfaceSimulation_AddTime(now_ms, context->config.action_apply_delay_ms,
            &context->action_apply_at_ms) == 0U ||
        AppInterfaceSimulation_AddTime(context->action_apply_at_ms,
            context->config.motion_confirm_delay_ms,
            &context->action_confirm_at_ms) == 0U) { return SENSOR_SAFE_DEADLINE_EXPIRED; }
    if (action->type == SAFETY_RUNTIME_ACTION_SENSOR_START) {
        context->sensor_stopped = 1U;
        return AppInterfaceSimulation_QueueControl(context,
            (uint8_t)SENSOR_SAFE_CMD_HELLO, now_ms);
    }
    if (action->type == SAFETY_RUNTIME_ACTION_RESTORE_READY) {
        context->owner_restore_phase = 0U;
        if (AppInterfaceOwner_BeginRestore(&context->owner, &context->owner_ticket,
                action->action_id, now_ms, context->runtime.pending_deadline_ms,
                now_ms) != APP_INTERFACE_OWNER_OK) { return SENSOR_SAFE_STATE_ERROR; }
    }
    return SENSOR_SAFE_OK;
}

/* 正常退出复用原STOP/静默确认；会话失效复用新HELLO清场，不直接停对端或改服务状态。 */
static SensorSafeResult AppInterfaceSimulation_ContainSensor(
    AppInterfaceSimulation *context, uint64_t now_ms)
{
    SensorSafeResult result;
    uint64_t last = context->service.last_frame_attempt_complete_ms;
    if ((context->service.bus.pending.active != 0U) ||
        (context->service.bus.silence_pending != 0U)) { return SENSOR_SAFE_OK; }
    if ((context->sensor_stopped == 1U) &&
        (context->peer.state != APP_INTERFACE_SIMULATION_PEER_STREAMING) &&
        (context->peer.state != APP_INTERFACE_SIMULATION_PEER_FAILED)) { return SENSOR_SAFE_OK; }
    if (context->service.bus.state == SENSOR_SAFE_BUS_SAFE_LOCKED) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    if (context->frame_frozen != 0U) { return SENSOR_SAFE_OK; }
    if (now_ms < last) { return SENSOR_SAFE_DEADLINE_EXPIRED; }
    if (now_ms - last < context->service.ram_candidate_contract.timing.bus_idle_guard_ms) {
        return SENSOR_SAFE_OK;
    }
    result = AppInterfaceSimulation_QueueControl(context,
        (uint8_t)(SensorSafeService_IsActive(&context->service) != 0U ?
            SENSOR_SAFE_CMD_STOP_STREAM : SENSOR_SAFE_CMD_HELLO), now_ms);
    return result;
}

/* 由已发生的模型事实生成同动作完成，不从请求直接确认。 */
static uint8_t AppInterfaceSimulation_MakeCompletion(
    AppInterfaceSimulation *context, uint64_t now_ms, SafetyRuntimeEvent *event)
{
    if ((context->pending.type == SAFETY_RUNTIME_ACTION_NONE) ||
        (context->action_applied == 0U) || (now_ms < context->action_confirm_at_ms)) { return 0U; }
    if (context->pending.type == SAFETY_RUNTIME_ACTION_SENSOR_START) {
        if ((context->service.bus.pending.active != 0U) ||
            (SensorSafeService_IsActive(&context->service) == 0U) ||
            (context->sensor_stopped != 0U)) { return 0U; }
    }
    if ((context->pending.type == SAFETY_RUNTIME_ACTION_SENSOR_STOP) ||
        (context->pending.type == SAFETY_RUNTIME_ACTION_TRIP)) {
        if ((context->service.bus.pending.active != 0U) ||
            (context->sensor_stopped == 0U) ||
            (context->peer.state == APP_INTERFACE_SIMULATION_PEER_STREAMING) ||
            (context->peer.state == APP_INTERFACE_SIMULATION_PEER_FAILED) ||
            (context->service.bus.silence_pending != 0U)) { return 0U; }
    }
    if (context->pending.type == SAFETY_RUNTIME_ACTION_RESTORE_READY) {
        if ((context->speed_x100 != 0U) ||
            (context->direction != SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) ||
            (context->result_valid != 0U) || (context->outputs_safe != 1U) ||
            (context->sensor_stopped != 1U) ||
            (context->peer.state == APP_INTERFACE_SIMULATION_PEER_STREAMING) ||
            (context->service.bus.pending.active != 0U)) { return 0U; }
        if (context->owner_restore_phase == 0U) {
            AppInterfaceOwnerResult restored = AppInterfaceOwner_PollRestore(
                &context->owner, &context->owner_ticket, now_ms, &context->restore_receipt);
            if (restored == APP_INTERFACE_OWNER_PENDING) { return 0U; }
            if (restored != APP_INTERFACE_OWNER_OK) {
                AppInterfaceSimulation_Fail(context, SENSOR_SAFE_STATE_ERROR);
                return 0U;
            }
            if (AppInterfaceOwner_BeginCommit(&context->owner, &context->owner_ticket,
                    &context->restore_receipt, now_ms) != APP_INTERFACE_OWNER_OK) {
                AppInterfaceSimulation_Fail(context, SENSOR_SAFE_STATE_ERROR);
                return 0U;
            }
            context->owner_restore_phase = 1U;
            return 0U;
        }
        {
            AppInterfaceOwnerResult committed = AppInterfaceOwner_PollCommit(
                &context->owner, &context->owner_ticket, now_ms, &context->restore_receipt);
            if (committed == APP_INTERFACE_OWNER_PENDING) { return 0U; }
            if (committed != APP_INTERFACE_OWNER_OK) {
                AppInterfaceSimulation_Fail(context, SENSOR_SAFE_STATE_ERROR);
                return 0U;
            }
        }
        event->type = SAFETY_RUNTIME_EVENT_RESTORE_COMMITTED;
    } else {
        event->type = SAFETY_RUNTIME_EVENT_ACTION_COMPLETED;
        event->action_type = context->pending.type;
        event->port_status = SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    }
    event->action_id = context->pending.action_id;
    if ((context->pending.type == SAFETY_RUNTIME_ACTION_MOTION_MOVE) ||
        (context->pending.type == SAFETY_RUNTIME_ACTION_MOTION_STOP)) {
        event->confirmed_motion_direction = context->direction;
        event->confirmed_motion_speed_x100 = context->speed_x100;
        event->motion_action_applied_at_ms = context->action_apply_at_ms;
        event->motion_fact_captured_at_ms = context->action_confirm_at_ms;
        event->motion_action_applied_valid = 1U;
        event->motion_fact_valid = 1U;
    }
    return 1U;
}

/* 每步仅推进一次原运行核，保持真实值API语义。 */
static SensorSafeResult AppInterfaceSimulation_Tick(AppInterfaceSimulation *context,
    SafetyRuntimeEvent *event)
{
    SafetyRuntimeAction action;
    SensorSafeResult result;
    uint8_t completed = (uint8_t)((event->type == SAFETY_RUNTIME_EVENT_ACTION_COMPLETED) ||
        (event->type == SAFETY_RUNTIME_EVENT_RESTORE_COMMITTED));
    /* 仅本模型同号事实可选撤销入口；已排入线上的START仍欠真实模型响应和STOP。 */
    if (event->type == SAFETY_RUNTIME_EVENT_CANCEL && context->pending.action_id != 0U &&
        context->pending.action_id == context->runtime.pending_action_id &&
        context->pending.type == context->runtime.pending_action &&
        ((context->pending.type == SAFETY_RUNTIME_ACTION_MOTION_MOVE && context->action_applied == 0U) ||
         (context->pending.type == SAFETY_RUNTIME_ACTION_SENSOR_START &&
          context->runtime.sensor_active == 0U && context->sensor_stopped == 1U &&
          context->peer.state != APP_INTERFACE_SIMULATION_PEER_STREAMING &&
          context->peer.state != APP_INTERFACE_SIMULATION_PEER_FAILED &&
          (context->service.bus.pending.active == 0U ||
           context->service.bus.pending.command == (uint8_t)SENSOR_SAFE_CMD_HELLO)))) {
        context->runtime_result = SafetyRuntime_TickCancelUnsubmittedObserved(
            &context->runtime, event, &context->runtime, &action, &context->observation,
            context->pending.action_id);
    } else if (event->type == SAFETY_RUNTIME_EVENT_CANCEL &&
        context->pending.type == SAFETY_RUNTIME_ACTION_MOTION_MOVE && context->action_applied == 1U &&
        context->pending.type == context->runtime.pending_action &&
        context->pending.action_id == context->runtime.pending_action_id) {
        /* 模型MOVE已生效但未完成确认：沿原核新编号STOP和旧截止，不造达速回执。 */
        context->runtime_result = SafetyRuntime_TickCancelSubmittedMotionObserved(
            &context->runtime, event, &context->runtime, &action, &context->observation,
            context->pending.action_id);
    } else {
        context->runtime_result = SafetyRuntime_TickObserved(&context->runtime, event,
            &context->runtime, &action, &context->observation);
    }
    if (context->runtime_result == SAFETY_RUNTIME_RESULT_INVALID_ARGUMENT) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    if (completed != 0U) { (void)memset(&context->pending, 0, sizeof(context->pending)); }
    if (action.type != SAFETY_RUNTIME_ACTION_NONE) {
        result = AppInterfaceSimulation_BeginAction(context, &action, event->now_ms);
        if (result != SENSOR_SAFE_OK) { AppInterfaceSimulation_Fail(context, result); }
    }
    if ((context->runtime.state == SAFETY_RUNTIME_STATE_EXITING) ||
        (context->runtime.state == SAFETY_RUNTIME_STATE_FAULT_LOCKED)) {
        context->sample_valid = 0U;
        /* 立即撤销活RAM数据；模型/实际输出回退仍是有独立生效时刻、须确认的动作。 */
        context->result_valid = 0U;
        context->published_result.valid = 0U;
    }
    if (context->runtime.state == SAFETY_RUNTIME_STATE_FAULT_LOCKED) {
        AppInterfaceOwner_LatchFault(&context->owner,
            (uint32_t)context->runtime.fault_reason);
    }
    if (context->runtime.state == SAFETY_RUNTIME_STATE_IDLE) {
        context->active = 0U;
        if (event->type == SAFETY_RUNTIME_EVENT_RESTORE_COMMITTED) {
            if (AppInterfaceOwner_Release(&context->owner, &context->owner_ticket,
                    event->now_ms) != APP_INTERFACE_OWNER_OK) {
                AppInterfaceSimulation_Fail(context, SENSOR_SAFE_STATE_ERROR);
                return SENSOR_SAFE_STATE_ERROR;
            }
            context->restored = 1U;
            context->qualification_granted = 0U;
        }
    }
    return SENSOR_SAFE_OK;
}

/* RAM运行参数形成模型契约和真实协议CRC；不提升注册表准入，也不写冻结声明。 */
static SensorSafeResult AppInterfaceSimulation_BuildSensorContract(
    const AppInterfaceSimulationConfig *config, SensorSafeProfileContract *profile)
{
    const SensorSafeProfileContract *candidate;
    SensorSafeResult result = SensorSafeProfile_Lookup(&config->peer.key, 0U, &candidate);
    if (result != SENSOR_SAFE_OK) { return result; }
    if ((config->peer.report_period_ms > UINT16_MAX) ||
        (config->runtime.action_timeout_ms > UINT16_MAX) ||
        (config->runtime.sample_timeout_ms > UINT16_MAX) ||
        (config->stop_silence_ms > UINT16_MAX)) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    *profile = *candidate;
    profile->timing.report_period_ms = (uint16_t)config->peer.report_period_ms;
    profile->timing.min_inter_report_ms = (uint16_t)APP_INTERFACE_SIMULATION_RUNTIME_WIRE_MS;
    profile->timing.max_inter_report_ms = (uint16_t)config->runtime.sample_timeout_ms;
    profile->timing.first_report_timeout_ms = (uint16_t)config->runtime.sample_timeout_ms;
    profile->timing.stop_window_ms = (uint16_t)config->runtime.action_timeout_ms;
    profile->timing.silence_confirm_ms = (uint16_t)config->stop_silence_ms;
    /* 协议保流截止与组合样本年龄分开；组合样本仍用原maximum_sample_age_ms。 */
    profile->timing.max_data_age_ms = (uint16_t)config->runtime.sample_timeout_ms;
    profile->max_sample_counter_delta = config->runtime.maximum_sample_counter_delta;
    profile->whole_frame_reject_diag_mask = SENSOR_SAFE_DIAG_ALLOWED_MASK;
    return SensorSafeProfile_CalculateConfigCrc(profile, &profile->profile_config_crc32);
}

/* 初始化独立未用RAM上下文，不清已有故障运行。 */
SensorSafeResult AppInterfaceSimulation_Init(AppInterfaceSimulation *context,
    const AppInterfaceSimulationConfig *config)
{
    AppInterfaceSimulation initial;
    SensorSafeProfileContract profile;
    SensorSafeResult result;
    if ((context == NULL) || (config == NULL)) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    if (context->initialized != 0U) { return SENSOR_SAFE_STATE_ERROR; }
    if ((SafetyFixedFrequency_ValidateConfig(&config->runtime.fixed_frequency) !=
         SAFETY_FIXED_FREQUENCY_RESULT_OK) ||
        (config->runtime.action_timeout_ms == 0U) ||
        (config->runtime.sample_timeout_ms == 0U) ||
        (config->runtime.result_timeout_ms == 0U) ||
        (config->runtime.maximum_sample_age_ms < APP_INTERFACE_SIMULATION_RUNTIME_WIRE_MS) ||
        (config->runtime.maximum_sample_age_ms > config->runtime.sample_timeout_ms) ||
        (config->runtime.maximum_sample_counter_delta == 0U) ||
        (config->runtime.minimum_position_01mm >= config->runtime.maximum_position_01mm) ||
        (config->initial_position_01mm < config->runtime.minimum_position_01mm) ||
        (config->initial_position_01mm > config->runtime.maximum_position_01mm) ||
        (config->interface_position_01mm < config->runtime.minimum_position_01mm) ||
        (config->interface_position_01mm > config->runtime.maximum_position_01mm) ||
        (config->frequency_gain_hz_x1000_per_01mm == 0U) ||
        (config->action_apply_delay_ms == 0U) ||
        (config->motion_confirm_delay_ms == 0U) ||
        (config->stop_silence_ms < APP_INTERFACE_SIMULATION_RUNTIME_WIRE_MS)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    (void)memset(&initial, 0, sizeof(initial));
    initial.config = *config;
    result = AppInterfaceSimulation_BuildSensorContract(config, &profile);
    if (result != SENSOR_SAFE_OK) { return result; }
    /* 零值仅在显式RAM模型配置中表示生成摘要；显式非零摘要不匹配仍拒绝。 */
    if ((config->peer.profile_config_crc32 != 0U) &&
        (config->peer.profile_config_crc32 != profile.profile_config_crc32)) {
        return SENSOR_SAFE_BAD_PROFILE_CONFIG;
    }
    initial.config.peer.profile_config_crc32 = profile.profile_config_crc32;
    initial.position_01mm = config->initial_position_01mm;
    initial.position_numerator = (int64_t)initial.position_01mm * 600LL;
    initial.direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    initial.outputs_safe = 1U;
    initial.sensor_stopped = 1U;
    initial.protocol_result = SENSOR_SAFE_OK;
    initial.runtime_result = SafetyRuntime_Init(&initial.runtime);
    if (initial.runtime_result != SAFETY_RUNTIME_RESULT_OK) { return SENSOR_SAFE_STATE_ERROR; }
    result = AppInterfaceSimulation_Frequency(&initial);
    if (result != SENSOR_SAFE_OK) { return result; }
    initial.config.initial_sample.level_frequency_hz_x1000 = initial.frequency_hz_x1000;
    result = AppInterfaceSimulationPeer_Init(&initial.peer, &initial.config.peer,
        &initial.config.initial_sample);
    if (result != SENSOR_SAFE_OK) { return result; }
    initial.initialized = 1U;
    result = SensorSafeUart6Rx_Init(&initial.receiver, 9600U, 1U);
    if (result != SENSOR_SAFE_OK) { return result; }
    *context = initial;
    {
        SensorSafeTransportOps transport_ops = {0};
        SensorSafeEndpointConfig endpoint = {0};
        endpoint.address = context->config.peer.sensor_address;
        endpoint.sensor_type = context->config.peer.key.sensor_type;
        endpoint.device_id = context->config.peer.device_id;
        endpoint.profile_key = context->config.peer.key;
        endpoint.profile_catalog_crc32 = context->config.peer.catalog_crc32;
        endpoint.profile_config_crc32 = context->config.peer.profile_config_crc32;
        endpoint.safety_param_crc32 = context->config.peer.safety_param_crc32;
        result = AppInterfaceSimulationPeer_BindTransport(&context->peer,
            AppInterfaceSimulation_OwnerClock, context, &transport_ops);
        if (result != SENSOR_SAFE_OK) { context->initialized = 0U; return result; }
        result = SensorSafeService_InitRamSimulation(&context->service, &transport_ops, &endpoint, &profile);
        if (result != SENSOR_SAFE_OK) { context->initialized = 0U; return result; }
    }
    {
        AppInterfaceOwnerConfig owner_config = {0};
        owner_config.domain = APP_INTERFACE_OWNER_RAM_SIMULATION;
        owner_config.maximum_fact_age_ms = config->runtime.maximum_sample_age_ms;
        owner_config.Clock = AppInterfaceSimulation_OwnerClock;
        owner_config.clock_context = context;
        owner_config.provider_context = context;
        owner_config.ops.ReadFacts = AppInterfaceSimulation_ReadFacts;
        owner_config.ops.BeginOrdinaryRestore = AppInterfaceSimulation_BeginOrdinary;
        owner_config.ops.WriteJournal = AppInterfaceSimulation_WriteJournal;
        owner_config.ops.ReadJournal = AppInterfaceSimulation_ReadJournal;
        owner_config.ops.ReleaseResources = AppInterfaceSimulation_ReleaseResources;
        if (AppInterfaceOwner_Init(&context->owner, &owner_config) != APP_INTERFACE_OWNER_OK) {
            context->initialized = 0U;
            return SENSOR_SAFE_STATE_ERROR;
        }
    }
    return SENSOR_SAFE_OK;
}

/* 仅启动本RAM运行器，不能跨域获得板级资格。 */
SensorSafeResult AppInterfaceSimulation_Start(AppInterfaceSimulation *context,
    uint64_t now_ms)
{
    SafetyRuntimeEvent event;
    if (context == NULL) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    if (context->initialized != 1U) { return SENSOR_SAFE_STATE_ERROR; }
    if ((context->active != 0U) || (context->runtime.state != SAFETY_RUNTIME_STATE_IDLE)) {
        return SENSOR_SAFE_BUSY;
    }
    if ((context->clock_seen != 0U) && (now_ms < context->now_ms)) {
        return SENSOR_SAFE_DEADLINE_EXPIRED;
    }
    context->now_ms = now_ms;
    context->model_time_ms = now_ms;
    context->clock_seen = 1U;
    context->model_resources_held = 1U;
    if (AppInterfaceOwner_Acquire(&context->owner, now_ms, &context->owner_ticket) !=
        APP_INTERFACE_OWNER_OK) {
        if ((context->owner_ticket.ticket != 0U) || (context->owner.cleanup_required != 0U)) {
            /* 日志事务部分完成只表示义务，不授权限。 */
            context->active = 1U;
            AppInterfaceSimulation_Fail(context, SENSOR_SAFE_STATE_ERROR);
        } else { context->model_resources_held = 0U; }
        return SENSOR_SAFE_STATE_ERROR;
    }
    context->active = 1U;
    /* 模拟授票不能被任何硬件端口接受。 */
    context->qualification_granted = 1U;
    context->cancel_requested = 0U;
    context->fault_requested = 0U;
    context->restored = 0U;
    context->sample_valid = 0U;
    context->frame_frozen = 0U;
    context->protocol_result = SENSOR_SAFE_OK;
    (void)memset(&event, 0, sizeof(event));
    event.type = SAFETY_RUNTIME_EVENT_START_ACCEPTED;
    event.now_ms = now_ms;
    event.start_config = context->config.runtime;
    return AppInterfaceSimulation_Tick(context, &event);
}

/* 推进虚拟线数据与原核，不操作串口或设备。 */
SensorSafeResult AppInterfaceSimulation_Step(AppInterfaceSimulation *context,
    uint64_t now_ms)
{
    SafetyRuntimeEvent event;
    SensorSafeResult result;
    uint8_t completion = 0U;
    if (context == NULL) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    if (context->initialized != 1U) { return SENSOR_SAFE_STATE_ERROR; }
    if ((context->clock_seen != 0U) && (now_ms < context->now_ms)) {
        AppInterfaceSimulation_Fail(context, SENSOR_SAFE_DEADLINE_EXPIRED);
        now_ms = context->now_ms;
    }
    context->clock_seen = 1U;
    context->now_ms = now_ms;
    context->sample_valid = 0U;
    if (context->active == 0U) { return SENSOR_SAFE_OK; }
    result = AppInterfaceSimulation_ProcessControl(context, now_ms);
    if (result != SENSOR_SAFE_OK) { AppInterfaceSimulation_Fail(context, result); }
    /* 取消/故障后仍交付在途字节，不能靠停读制造静默；仅新动作被原运行核禁止。 */
    result = AppInterfaceSimulation_ReceiveRuntime(context, now_ms);
    if (result != SENSOR_SAFE_OK) { AppInterfaceSimulation_Fail(context, result); }
    result = SensorSafeService_Tick(&context->service, now_ms);
    if (result != SENSOR_SAFE_OK) {
        if ((result == SENSOR_SAFE_DEADLINE_EXPIRED) && (context->runtime.sensor_active != 0U) &&
            (now_ms >= context->runtime.sample_deadline_ms) &&
            ((context->runtime.state == SAFETY_RUNTIME_STATE_SEARCHING) ||
             (context->runtime.state == SAFETY_RUNTIME_STATE_TRACKING) ||
             (context->runtime.state == SAFETY_RUNTIME_STATE_STOPPING_FOR_REVERSAL) ||
             (context->runtime.state == SAFETY_RUNTIME_STATE_STOPPING_FOR_STABILITY))) {
            /* 同步到期由本步原运行核锁存SAMPLE_TIMEOUT，保留协议原因，不叠加第二种外部故障分类。 */
            if (context->protocol_result == SENSOR_SAFE_OK) { context->protocol_result = result; }
            context->sample_valid = 0U;
            context->result_valid = 0U;
            context->published_result.valid = 0U;
        } else { AppInterfaceSimulation_Fail(context, result); }
    }
    if ((context->service.bus.state == SENSOR_SAFE_BUS_OFFLINE) &&
        (context->service.bus.pending.active == 0U) && (context->service.bus.silence_pending == 0U)) {
        context->sensor_stopped = 1U;
    }
    if ((context->pending.type == SAFETY_RUNTIME_ACTION_SENSOR_STOP) ||
        (context->pending.type == SAFETY_RUNTIME_ACTION_TRIP)) {
        result = AppInterfaceSimulation_ContainSensor(context, now_ms);
        if (result != SENSOR_SAFE_OK) { AppInterfaceSimulation_Fail(context, result); }
    }
    result = AppInterfaceSimulation_AdvanceModel(context, now_ms);
    if (result != SENSOR_SAFE_OK) {
        AppInterfaceSimulation_Fail(context, result);
        context->fault_code = APP_INTERFACE_SIMULATION_FAULT_MODEL;
        /* 轨迹不可表达时停止积分，由运行核另行安排须确认的TRIP动作。 */
        context->direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
        context->speed_x100 = 0U;
        context->model_time_ms = now_ms;
    }
    (void)memset(&event, 0, sizeof(event));
    event.now_ms = now_ms;
    if (context->fault_requested != 0U) {
        event.type = SAFETY_RUNTIME_EVENT_EXTERNAL_FAULT;
        event.external_fault_code = context->fault_code;
        context->fault_requested = 0U;
    } else if (context->cancel_requested != 0U) {
        event.type = SAFETY_RUNTIME_EVENT_CANCEL;
        context->cancel_requested = 0U;
    } else {
        completion = AppInterfaceSimulation_MakeCompletion(context, now_ms, &event);
        /* 发布待确认时保留同一结果来源；继续收帧与截止推进，仅暂缓投递新样本。 */
        if ((completion == 0U) && (context->sample_valid != 0U) &&
            (context->runtime.pending_action != SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) &&
            (context->runtime.sensor_active != 0U) &&
            ((context->runtime.state == SAFETY_RUNTIME_STATE_SEARCHING) ||
             (context->runtime.state == SAFETY_RUNTIME_STATE_TRACKING) ||
             (context->runtime.state == SAFETY_RUNTIME_STATE_STOPPING_FOR_REVERSAL) ||
             (context->runtime.state == SAFETY_RUNTIME_STATE_STOPPING_FOR_STABILITY))) {
            uint64_t origin_ms = now_ms - context->pending_sample.data_age_ms;
            if ((context->runtime.sample_barrier_valid == 0U) ||
                ((origin_ms > context->runtime.sample_barrier_time_ms) &&
                 (context->pending_sample.sample_counter > context->runtime.sample_barrier_counter))) {
                event.type = SAFETY_RUNTIME_EVENT_SAMPLE_READY;
                event.sample = context->pending_sample;
            }
        }
    }
    context->sample_valid = 0U;
    return AppInterfaceSimulation_Tick(context, &event);
}

/* 复用现有命令解析，只授模拟域执行。 */
SensorSafeResult AppInterfaceSimulation_Command(AppInterfaceSimulation *context,
    const uint8_t *command, uint64_t now_ms)
{
    SerialCommandParseResult parsed;
    if ((context == NULL) || (command == NULL)) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    parsed = SerialCommandParser_Parse(command);
    if (parsed.kind == SERIAL_COMMAND_KIND_INTERFACE_LEVEL_START) {
        return AppInterfaceSimulation_Start(context, now_ms);
    }
    if (parsed.kind == SERIAL_COMMAND_KIND_STOP) {
        return AppInterfaceSimulation_RequestCancel(context);
    }
    return SENSOR_SAFE_INVALID_ARGUMENT;
}

/* 取模型已提交结果，不产生产品测量证明。 */
SensorSafeResult AppInterfaceSimulation_TakeResult(AppInterfaceSimulation *context,
    AppInterfaceSimulationResult *result)
{
    if ((context == NULL) || (result == NULL)) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    (void)memset(result, 0, sizeof(*result));
    if ((context->runtime.state != SAFETY_RUNTIME_STATE_TRACKING) ||
        (context->result_valid == 0U) || (context->published_result.valid == 0U) ||
        (context->runtime.pending_action != SAFETY_RUNTIME_ACTION_NONE) ||
        (AppInterfaceOwner_Check(&context->owner, &context->owner_ticket,
            context->now_ms) != APP_INTERFACE_OWNER_OK)) { return SENSOR_SAFE_TIMEOUT; }
    context->returned_result = context->published_result;
    *result = context->returned_result;
    return SENSOR_SAFE_OK;
}

/* 向原运行核提交正常退出事件，不直接清状态。 */
SensorSafeResult AppInterfaceSimulation_RequestExit(AppInterfaceSimulation *context)
{
    if ((context == NULL) || (context->returned_result.valid != 1U)) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    /* 原运行核只处理同一套须确认的CANCEL/EXIT清理序列。 */
    return AppInterfaceSimulation_RequestCancel(context);
}

/* 仅向模型源注入已选故障，不改测试期望。 */
SensorSafeResult AppInterfaceSimulation_InjectSensorFault(AppInterfaceSimulation *context,
    AppInterfaceSimulationSensorFault fault)
{
    if ((context == NULL) || (context->active == 0U) ||
        (fault <= APP_INTERFACE_SIMULATION_SENSOR_OK) ||
        (fault > APP_INTERFACE_SIMULATION_SENSOR_OFFLINE) ||
        (context->sensor_fault != APP_INTERFACE_SIMULATION_SENSOR_OK)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    context->sensor_fault = fault;
    context->sample_valid = 0U;
    return SENSOR_SAFE_OK;
}

/* 将取消交给原运行核，保留原清理序列。 */
SensorSafeResult AppInterfaceSimulation_RequestCancel(AppInterfaceSimulation *context)
{
    if (context == NULL) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    if (context->initialized != 1U) { return SENSOR_SAFE_STATE_ERROR; }
    if (context->runtime.state == SAFETY_RUNTIME_STATE_FAULT_LOCKED) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    context->cancel_requested = 1U;
    context->sample_valid = 0U;
    context->result_valid = 0U;
    context->published_result.valid = 0U;
    return SENSOR_SAFE_OK;
}

/* 将模型故障提交原核，不跳过原TRIP动作。 */
SensorSafeResult AppInterfaceSimulation_ReportFault(AppInterfaceSimulation *context,
    uint32_t fault_code)
{
    if ((context == NULL) || (fault_code == 0U)) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    if (context->initialized != 1U) { return SENSOR_SAFE_STATE_ERROR; }
    if (context->fault_requested == 0U) { context->fault_code = fault_code; }
    context->fault_requested = 1U;
    context->sample_valid = 0U;
    context->result_valid = 0U;
    context->published_result.valid = 0U;
    return SENSOR_SAFE_OK;
}

/* 只读模型状态/结果/时间，不执行下一步。 */
SensorSafeResult AppInterfaceSimulation_Readback(const AppInterfaceSimulation *context,
    AppInterfaceSimulationReadback *readback)
{
    if ((context == NULL) || (readback == NULL)) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    (void)memset(readback, 0, sizeof(*readback));
    readback->state = context->runtime.state;
    readback->action = context->pending.type;
    readback->fault_reason = context->runtime.fault_reason;
    readback->protocol_result = context->protocol_result;
    readback->runtime_result = context->runtime_result;
    readback->now_ms = context->now_ms;
    readback->position_01mm = context->position_01mm;
    readback->frequency_hz_x1000 = context->frequency_hz_x1000;
    readback->action_id = context->pending.action_id;
    readback->frame_count = context->frame_count;
    readback->rx_sof_ms = context->rx_sof_ms;
    readback->rx_complete_ms = context->rx_complete_ms;
    readback->effective_age_ms = context->effective_age_ms;
    readback->returned_result = context->returned_result;
    readback->qualification_granted = context->qualification_granted;
    readback->restore_pending = (uint8_t)((context->active != 0U) &&
        (context->runtime.state == SAFETY_RUNTIME_STATE_FAULT_LOCKED));
    readback->result_valid = context->result_valid;
    readback->outputs_safe = context->outputs_safe;
    readback->streaming = (uint8_t)(context->peer.state == APP_INTERFACE_SIMULATION_PEER_STREAMING);
    readback->restored = context->restored;
    readback->initialized = context->initialized;
    readback->active = context->active;
    return SENSOR_SAFE_OK;
}

#endif
