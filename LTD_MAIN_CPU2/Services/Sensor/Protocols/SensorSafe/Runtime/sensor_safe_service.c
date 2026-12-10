/*
 * 模块职责：实现 SensorSafe 状态栈的统一业务入口、运行帧门禁和截止时间编排。
 * 故障约束：任何接收或发送异常都先撤销快照，再进入端点恢复、总线恢复或安全锁存。
 * 并发约束：全部入口由同一串行调度域调用，不提供跨 ISR/任务的无锁同步语义。
 */
#include "Runtime/sensor_safe_service.h"

#include "Core/sensor_safe_bus.h"
#include "Core/sensor_safe_frame.h"
#include "Profiles/sensor_safe_profile.h"
#include "Profiles/sensor_safe_profile_dm4.h"
#include "Runtime/sensor_safe_monitor.h"
#include "Runtime/sensor_safe_transport.h"

#include <string.h>

/*
 * 函数用途：饱和增加服务诊断计数，避免长稳运行后回绕。
 * 调用场景：运行帧接受和拒绝路径内部调用。
 * 关键约束：空指针不操作，达到 UINT32_MAX 后保持饱和。
 */
static void SensorSafeService_Increment(uint32_t *counter)
{
    if ((counter != NULL) && (*counter != UINT32_MAX)) {
        (*counter)++;
    }
}

/*
 * 函数用途：把 bus 的统一失效事件转发到 monitor 快照代际。
 * 调用场景：bus 退出、恢复、错源、超时或锁存时同步调用。
 * 关键约束：相同原因的已失效快照不重复推进代次；不打印、不阻塞、不发通信。
 */
static SensorSafeResult SensorSafeService_InvalidateCallback(
    SensorSafeMonitorContext *monitor,
    SensorSafeResult reason)
{
    if (monitor == NULL) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if ((monitor->valid != 0U) ||
        (monitor->armed != 0U) ||
        (monitor->invalid_reason != reason)) {
        (void)SensorSafeMonitor_Invalidate(monitor, reason);
    }
    if (monitor->generation > SENSOR_SAFE_MONITOR_GENERATION_MAX_NORMAL) {
        return (monitor->invalid_reason == SENSOR_SAFE_SEQUENCE_EXHAUSTED) ?
               SENSOR_SAFE_SEQUENCE_EXHAUSTED :
               SENSOR_SAFE_MONITOR_GENERATION_EXHAUSTED;
    }
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：按失败原因选择可恢复流失效或不可恢复本地代次锁存。
 * 调用场景：Monitor 发布、定时检查或读取失败后统一调用。
 * 关键约束：线端或本地序列耗尽都必须禁用传输并锁住总线，不能进入端点恢复。
 */
static SensorSafeResult SensorSafeService_ContainMonitorFailure(
    SensorSafeServiceContext *context,
    SensorSafeResult reason)
{
    SensorSafeResult result;

    if ((reason == SENSOR_SAFE_SEQUENCE_EXHAUSTED) ||
        (reason == SENSOR_SAFE_MONITOR_GENERATION_EXHAUSTED) ||
        (context->monitor.generation >
         SENSOR_SAFE_MONITOR_GENERATION_MAX_NORMAL)) {
        result = SensorSafeBus_Lock(&context->bus, reason);
    } else if (reason == SENSOR_SAFE_WRONG_SOURCE) {
        result = SensorSafeBus_InvalidateBus(&context->bus, reason);
    } else {
        result = SensorSafeBus_InvalidateStream(&context->bus, reason);
    }
    if (context->bus.state == SENSOR_SAFE_BUS_SAFE_LOCKED) {
        (void)SensorSafeTransport_SetMode(
            &context->transport, SENSOR_SAFE_TRANSPORT_DISABLED);
    }
    return result;
}

/*
 * 函数用途：失败关闭当前活动帧并按错源或普通流错误选择恢复级别。
 * 调用场景：运行帧解码、Profile 或 monitor 任一门禁失败时调用。
 * 关键约束：错源属于总线级故障，其它错误不得保留故障前快照。
 */
static SensorSafeResult SensorSafeService_RejectRuntimeReport(
    SensorSafeServiceContext *context,
    SensorSafeResult reason)
{
    SensorSafeService_Increment(&context->rejected_frame_count);
    SensorSafeResult local_reason = SensorSafeService_ContainMonitorFailure(context, reason);
    context->last_result = local_reason;
    return local_reason;
}

/*
 * 函数用途：初始化完整 SensorSafe 服务并配置最多两个固定端点。
 * 调用场景：平台已经准备好收发回调、但尚未发送任何安全协议帧时调用。
 * 关键约束：不修改现有 UART6，全程固定内存且任一配置冲突都使初始化失败。
 */
SensorSafeResult SensorSafeService_Init(
    SensorSafeServiceContext *context,
    const SensorSafeTransportOps *transport_ops,
    const SensorSafeEndpointConfig *endpoint_configs,
    size_t endpoint_count)
{
    size_t local_index;
    SensorSafeResult result;

    if ((context == NULL) || (transport_ops == NULL) ||
        (endpoint_configs == NULL) || (endpoint_count == 0U) ||
        (endpoint_count > SENSOR_SAFE_ENDPOINT_COUNT)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    (void)memset(context, 0, sizeof(*context));
    SensorSafeBus_Init(&context->bus);
    SensorSafeMonitor_Init(&context->monitor);
    result = SensorSafeTransport_Init(&context->transport, transport_ops);
    if (result != SENSOR_SAFE_OK) {
        return result;
    }
    for (local_index = 0U; local_index < endpoint_count; local_index++) {
        result = SensorSafeBus_ConfigureEndpoint(
            &context->bus, (uint8_t)local_index, &endpoint_configs[local_index]);
        if (result != SENSOR_SAFE_OK) {
            return result;
        }
    }
    SensorSafeBus_BindInvalidator(&context->bus,
                                   &SensorSafeService_InvalidateCallback,
                                   &context->monitor);
    SensorSafeTransport_BindViolationCallback(
        &context->transport, &SensorSafeBus_Lock, &context->bus);
    result = SensorSafeClient_Init(&context->client, &context->bus,
                                     &context->monitor, &context->transport);
    if (result != SENSOR_SAFE_OK) {
        return result;
    }
    context->last_result = SENSOR_SAFE_OK;
    context->initialized = 1U;
    return SENSOR_SAFE_OK;
}

#if (defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
/* 显式测量联调持有候选副本；生产服务初始化不设置该指针。 */
SensorSafeResult SensorSafeService_InitCandidate(
    SensorSafeServiceContext *context,
    const SensorSafeTransportOps *transport_ops,
    const SensorSafeEndpointConfig *endpoint_config,
    const SensorSafeProfileContract *candidate_contract)
{
    SensorSafeResult result;
    if ((candidate_contract == NULL) || (candidate_contract->production_admitted != 0U)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
#if defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)
    result = SensorSafeProfileDm4_CheckMeasurementContract(candidate_contract);
#else
    result = SensorSafeProfile_ValidateContract(candidate_contract, 0U);
#endif
    if (result != SENSOR_SAFE_OK) { return result; }
    result = SensorSafeService_Init(context, transport_ops, endpoint_config, 1U);
    if (result != SENSOR_SAFE_OK) { return result; }
    context->candidate_contract = *candidate_contract;
    context->client.candidate_contract = &context->candidate_contract;
    return SENSOR_SAFE_OK;
}

/* 显式候选入口复用原client事务，正常Start仍执行生产准入。 */
SensorSafeResult SensorSafeService_StartCandidate(
    SensorSafeServiceContext *context,
    uint32_t safety_param_crc32,
    uint64_t now_ms,
    uint32_t timeout_ms)
{
    if ((context == NULL) || (context->initialized == 0U) ||
        (context->client.candidate_contract != &context->candidate_contract)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    context->last_result = SensorSafeClient_SendCandidateStart(&context->client,
        0U, safety_param_crc32, now_ms, timeout_ms);
    return context->last_result;
}

/* 运行帧只能匹配已由本服务候选入口启动的契约，不能替换活动Profile。 */
static SensorSafeResult SensorSafeService_LookupCandidate(
    SensorSafeServiceContext *context, const SensorSafeProfileKey *key,
    const SensorSafeProfileContract **contract)
{
    const SensorSafeProfileContract *candidate = &context->candidate_contract;
    *contract = NULL;
    if ((candidate->key.sensor_type != key->sensor_type) ||
        (candidate->key.profile_id != key->profile_id) ||
        (candidate->key.profile_version != key->profile_version) ||
        (candidate->key.safety_function_id != key->safety_function_id)) {
        return SENSOR_SAFE_BAD_PROFILE;
    }
    *contract = candidate;
    return SensorSafeProfile_ValidateContract(candidate, 0U);
}
#endif

/*
 * 函数用途：使用已持久化提交的非零 host_nonce 对指定端点执行 HELLO。
 * 调用场景：上电清场、恢复或切换端点前由业务编排层调用。
 * 关键约束：本服务不生成 host_nonce，持久化失败时调用方不得调用本入口。
 */
SensorSafeResult SensorSafeService_Hello(
    SensorSafeServiceContext *context,
    uint8_t endpoint_index,
    uint32_t committed_host_nonce,
    uint64_t now_ms,
    uint32_t timeout_ms)
{
    if ((context == NULL) || (context->initialized == 0U)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    context->last_result = SensorSafeClient_SendHello(
        &context->client, endpoint_index, committed_host_nonce, now_ms, timeout_ms);
    return context->last_result;
}

/*
 * 函数用途：对指定端点和生产 Profile 发起唯一 START_STREAM。
 * 调用场景：HELLO 响应完成且其它端点静默证据齐全后调用。
 * 关键约束：当前候选 DM4 未生产准入时返回 PROFILE_NOT_ADMITTED 且不发送。
 */
SensorSafeResult SensorSafeService_Start(
    SensorSafeServiceContext *context,
    uint8_t endpoint_index,
    const SensorSafeProfileKey *profile_key,
    uint32_t safety_param_crc32,
    uint64_t now_ms,
    uint32_t timeout_ms)
{
    if ((context == NULL) || (context->initialized == 0U)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    context->last_result = SensorSafeClient_SendStart(
        &context->client, endpoint_index, profile_key, safety_param_crc32,
        now_ms, timeout_ms);
    return context->last_result;
}

/*
 * 函数用途：在当前帧尝试结束后的受控窗口请求停止唯一活动端点。
 * 调用场景：退出安全测量或切换端点时调用。
 * 关键约束：先撤销快照，STOP 成功后仍需等待连续静默确认。
 */
SensorSafeResult SensorSafeService_Stop(
    SensorSafeServiceContext *context,
    uint64_t now_ms,
    uint32_t timeout_ms)
{
    if ((context == NULL) || (context->initialized == 0U)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    context->last_result = SensorSafeClient_SendStop(
        &context->client, now_ms, context->last_frame_attempt_complete_ms,
        timeout_ms);
    return context->last_result;
}

/*
 * 函数用途：把完整控制响应交给当前唯一 pending 事务验收。
 * 调用场景：平台接收层取得一帧控制响应及其 complete 时间后调用。
 * 关键约束：响应时间由上层显式提供；重复或迟到响应不得作为当前事务结果推进，静默期收到候选帧必须撤销静默并进入总线恢复。
 */
SensorSafeResult SensorSafeService_HandleControlResponse(
    SensorSafeServiceContext *context,
    const uint8_t *frame,
    size_t frame_len,
    uint64_t response_complete_ms)
{
    uint8_t pending_command;

    if ((context == NULL) || (context->initialized == 0U)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    pending_command = (context->bus.pending.active != 0U) ?
                      context->bus.pending.command : 0U;
    context->last_result = SensorSafeClient_HandleResponse(
        &context->client, frame, frame_len, response_complete_ms);
    if ((context->last_result == SENSOR_SAFE_OK) &&
        (pending_command == (uint8_t)SENSOR_SAFE_CMD_START_STREAM)) {
        context->last_frame_attempt_complete_ms = response_complete_ms;
    }
    return context->last_result;
}

/*
 * 函数用途：验收一帧 SensorSafe 主动上报并在全部公共与 Profile 门禁通过后发布。
 * 调用场景：平台接收层把同一候选帧的字节、SOF、complete 和当前时间一起提交。
 * 关键约束：退役线格式 0x01/帧类型 0xA1、错源、坏序号、年龄或摘要错误均立即撤销快照并进入恢复。
 */
SensorSafeResult SensorSafeService_HandleRuntimeReport(
    SensorSafeServiceContext *context,
    const uint8_t *frame,
    size_t frame_len,
    uint64_t rx_sof_time_ms,
    uint64_t rx_complete_time_ms,
    uint64_t now_ms)
{
    SensorSafeRuntimeReport runtime_report;
    const SensorSafeProfileContract *contract = NULL;
    SensorSafeResult result;
    uint8_t require_production_admission = 1U;

    if ((context == NULL) || (context->initialized == 0U) || (frame == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    /* 时间戳无法证明来自同一完整候选帧时，按当前状态撤销流或整条总线。 */
    if ((rx_complete_time_ms < rx_sof_time_ms) || (now_ms < rx_complete_time_ms)) {
        if (context->bus.state == SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY) {
            return SensorSafeService_RejectRuntimeReport(
                context, SENSOR_SAFE_INVALID_ARGUMENT);
        }
        SensorSafeService_Increment(&context->rejected_frame_count);
        result = SensorSafeBus_InvalidateBus(
            &context->bus, SENSOR_SAFE_INVALID_ARGUMENT);
        if (context->bus.state == SENSOR_SAFE_BUS_SAFE_LOCKED) {
            (void)SensorSafeTransport_SetMode(
                &context->transport, SENSOR_SAFE_TRANSPORT_DISABLED);
        }
        context->last_result = result;
        return result;
    }
    context->last_frame_attempt_complete_ms = rx_complete_time_ms;
    /* 非 RX-only 状态出现运行快报意味着发送互斥已破坏，不能只丢弃该帧。 */
    if (context->bus.state != SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY) {
        SensorSafeService_Increment(&context->rejected_frame_count);
        result = SensorSafeBus_InvalidateBus(
            &context->bus, SENSOR_SAFE_STATE_ERROR);
        if (context->bus.state == SENSOR_SAFE_BUS_SAFE_LOCKED) {
            (void)SensorSafeTransport_SetMode(
                &context->transport, SENSOR_SAFE_TRANSPORT_DISABLED);
        }
        context->last_result = result;
        return result;
    }
    /* 帧、来源、生产 Profile、具体负载和 monitor 门禁必须连续通过后才能发布。 */
    if (context->bus.active_endpoint_index >= SENSOR_SAFE_ENDPOINT_COUNT) {
        return SensorSafeService_RejectRuntimeReport(context, SENSOR_SAFE_STATE_ERROR);
    }
    result = (context->bus.endpoints[context->bus.active_endpoint_index].config.wire_format_version ==
        SENSOR_SAFE_SSC1_WIRE_VERSION) ?
        SensorSafeFrame_DecodeSsc1Runtime(frame, frame_len, &runtime_report) :
        SensorSafeFrame_DecodeRuntimeReport(frame, frame_len, &runtime_report);
    if (result != SENSOR_SAFE_OK) {
        return SensorSafeService_RejectRuntimeReport(context, result);
    }
    result = SensorSafeBus_NoteSourceActivity(&context->bus,
                                                runtime_report.fields.src_id);
    if (result != SENSOR_SAFE_OK) {
        SensorSafeService_Increment(&context->rejected_frame_count);
        if (context->bus.state == SENSOR_SAFE_BUS_SAFE_LOCKED) {
            (void)SensorSafeTransport_SetMode(
                &context->transport, SENSOR_SAFE_TRANSPORT_DISABLED);
        }
        context->last_result = result;
        return result;
    }
#if (defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
    if ((context->client.candidate_contract == &context->candidate_contract) &&
        (context->monitor.contract == &context->candidate_contract)) {
        require_production_admission = 0U;
        result = SensorSafeService_LookupCandidate(context,
            &runtime_report.fields.profile_key, &contract);
    } else
#endif
    {
    result = SensorSafeProfile_Lookup(&runtime_report.fields.profile_key, 1U,
                                        &contract);
    }
    if ((result == SENSOR_SAFE_OK) &&
        (contract->key.sensor_type == SENSOR_SAFE_DM4_SENSOR_TYPE)) {
        result = SensorSafeProfileDm4_DecodePayload(
            runtime_report.fields.profile_payload,
            runtime_report.fields.profile_payload_len,
            &context->decode_scratch);
    } else if (result == SENSOR_SAFE_OK) {
        /* 未显式分配强类型解码对象的 Profile 不能借用字节数组规避有效类型规则。 */
        result = SENSOR_SAFE_BAD_PROFILE;
    } else { /* No action. */ }
    if (result == SENSOR_SAFE_OK) {
        result = SensorSafeProfileDm4_CheckRequiredFields(
            contract, &context->decode_scratch, require_production_admission);
    }
    /* SSC1 发布预算从最后一个字节起算，包含实际耗费的解码和字段检查时间。 */
    if ((result == SENSOR_SAFE_OK) &&
        (contract->wire_format_version == SENSOR_SAFE_SSC1_WIRE_VERSION) &&
        (context->client.read_clock != NULL)) {
        uint64_t checked_ms = 0U;
        if ((context->client.read_clock(context->client.clock_context, &checked_ms) != 1U) ||
            (checked_ms < now_ms)) {
            return SensorSafeService_RejectRuntimeReport(context, SENSOR_SAFE_DEADLINE_EXPIRED);
        }
        now_ms = checked_ms;
    }
    result = SensorSafeMonitor_Publish(&context->monitor, &runtime_report,
                                         result, rx_sof_time_ms,
                                         rx_complete_time_ms, now_ms);
    if (result != SENSOR_SAFE_OK) {
        return SensorSafeService_RejectRuntimeReport(context, result);
    }
    SensorSafeService_Increment(&context->accepted_frame_count);
    context->last_result = SENSOR_SAFE_OK;
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：报告与当前候选帧绑定的 UART、DMA 或时间戳接收错误。
 * 调用场景：平台层检测 framing、noise、overrun、溢出、覆盖或 SOF 时间丢失时调用。
 * 关键约束：仅记录本次尝试完成时间供后续控制窗口/空闲保护使用，不刷新 monitor 数据有效期或静默确认截止时间；活动流立即撤销并恢复。
 */
void SensorSafeService_ReportReceiveError(
    SensorSafeServiceContext *context,
    SensorSafeResult reason,
    uint64_t frame_attempt_complete_ms)
{
    SensorSafeResult result;

    if ((context == NULL) || (context->initialized == 0U)) {
        return;
    }
    context->last_frame_attempt_complete_ms = frame_attempt_complete_ms;
    /* 静默确认期的接收错误破坏总线退出证据，活动流错误则撤销当前流。 */
    if (context->bus.silence_pending != 0U) {
        result = SensorSafeBus_InvalidateBus(
            &context->bus,
            (reason == SENSOR_SAFE_OK) ? SENSOR_SAFE_DATA_INVALID : reason);
        if (context->bus.state == SENSOR_SAFE_BUS_SAFE_LOCKED) {
            (void)SensorSafeTransport_SetMode(
                &context->transport, SENSOR_SAFE_TRANSPORT_DISABLED);
        }
        context->last_result = result;
    } else if (context->bus.state == SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY) {
        (void)SensorSafeService_RejectRuntimeReport(
            context,
            (reason == SENSOR_SAFE_OK) ? SENSOR_SAFE_DATA_INVALID : reason);
    } else { /* No action. */ }
}

/*
 * 函数用途：驱动首帧、帧间隔、年龄、控制事务和静默确认独立截止时间。
 * 调用场景：安全定时任务以本地单调 64 位毫秒时钟周期调用。
 * 关键约束：不依赖新字节到达，任何到期都立即撤销快照并更新恢复状态。
 */
SensorSafeResult SensorSafeService_Tick(
    SensorSafeServiceContext *context,
    uint64_t now_ms)
{
    SensorSafeResult monitor_result;
    SensorSafeResult client_result;

    if ((context == NULL) || (context->initialized == 0U)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    monitor_result = SensorSafeMonitor_Tick(&context->monitor, now_ms);
    /* monitor 独立到期时同步推动总线进入端点恢复，避免状态仍显示活动。 */
    if ((monitor_result == SENSOR_SAFE_SEQUENCE_EXHAUSTED) ||
        (monitor_result == SENSOR_SAFE_MONITOR_GENERATION_EXHAUSTED) ||
        ((monitor_result != SENSOR_SAFE_OK) &&
         (context->bus.state == SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY))) {
        monitor_result = SensorSafeService_ContainMonitorFailure(
            context, monitor_result);
    }
    client_result = SensorSafeClient_Tick(&context->client, now_ms);
    context->last_result = (monitor_result != SENSOR_SAFE_OK) ?
                           monitor_result : client_result;
    return context->last_result;
}

/*
 * 函数用途：读取当前唯一活动流仍然新鲜的一致快照。
 * 调用场景：业务测量路径消费安全数据时调用。
 * 关键约束：只有 RUNTIME_REPORT_RX_ONLY 可读，失败时输出清零且不能沿用故障前缓存。
 */
SensorSafeResult SensorSafeService_ReadSnapshot(
    SensorSafeServiceContext *context,
    uint64_t now_ms,
    SensorSafeSnapshot *snapshot)
{
    if (snapshot == NULL) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if ((context == NULL) || (context->initialized == 0U)) {
        /* 服务不可用也要撤销调用方旧内容，不能只返回错误而留下有效快照。 */
        (void)memset(snapshot, 0, sizeof(*snapshot));
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    /* 只有唯一 RX-only 活动态允许读快照，其它状态先清零输出。 */
    if (context->bus.state != SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY) {
        (void)memset(snapshot, 0, sizeof(*snapshot));
        return SENSOR_SAFE_STATE_ERROR;
    }
    context->last_result = SensorSafeMonitor_Read(&context->monitor,
                                                    now_ms, snapshot);
    if (context->last_result != SENSOR_SAFE_OK) {
        context->last_result = SensorSafeService_ContainMonitorFailure(
            context, context->last_result);
    }
    return context->last_result;
}

/*
 * 函数用途：查询服务是否处于唯一端点 RX-only 活动态。
 * 调用场景：sensor runtime 或协议 registry 判断 SensorSafe 是否拥有当前测量输入时调用。
 * 关键约束：只有状态和活动索引同时有效才返回 1，不以缓存或会话存在代替活动态。
 */
uint8_t SensorSafeService_IsActive(
    const SensorSafeServiceContext *context)
{
    if ((context == NULL) || (context->initialized == 0U)) {
        return 0U;
    }
    return (((context->bus.state == SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY) &&
                     (context->bus.active_endpoint_index <
                      SENSOR_SAFE_ENDPOINT_COUNT)) ? 1U : 0U);
}

/*
 * 函数用途：读取当前活动端点索引、静态身份和 Profile 四元组。
 * 调用场景：业务适配器选择解析和诊断展示路径时调用。
 * 关键约束：非 RX-only 活动态不写任何输出并返回 STATE_ERROR。
 */
SensorSafeResult SensorSafeService_GetActiveIdentity(
    const SensorSafeServiceContext *context,
    uint8_t *endpoint_index,
    SensorSafeEndpointConfig *endpoint_config)
{
    uint8_t active_index;

    if ((context == NULL) || (endpoint_index == NULL) ||
        (endpoint_config == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if (SensorSafeService_IsActive(context) == 0U) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    active_index = context->bus.active_endpoint_index;
    *endpoint_index = active_index;
    *endpoint_config = context->bus.endpoints[active_index].config;
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：读取并解码当前已发布的 DM4 安全快照。
 * 调用场景：DM4 业务适配器需要固定点测量值及可选公共元数据时调用。
 * 关键约束：失败时清零非空输出；非 DM4 只拒绝，DM4 契约、负载或必需字段失败撤流。
 */
SensorSafeResult SensorSafeService_ReadDm4Snapshot(
    SensorSafeServiceContext *context,
    uint64_t now_ms,
    SensorSafeDm4Payload *payload,
    SensorSafeSnapshot *metadata)
{
    SensorSafeSnapshot snapshot;
    const SensorSafeProfileContract *contract = NULL;
    SensorSafeResult result;
    uint8_t require_production_admission = 1U;

    /* 必需参数缺失时也清理仍可写的输出，不把旧负载或元数据留给调用方。 */
    if (payload != NULL) {
        (void)memset(payload, 0, sizeof(*payload));
    }
    if (metadata != NULL) {
        (void)memset(metadata, 0, sizeof(*metadata));
    }
    if ((context == NULL) || (payload == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    result = SensorSafeService_ReadSnapshot(context, now_ms, &snapshot);
    if (result != SENSOR_SAFE_OK) {
        return result;
    }
    /* 非 DM4 快照不属于本接口且不改变原流；DM4 解析或契约失败才撤销已发布流。 */
    if (snapshot.profile_key.sensor_type != SENSOR_SAFE_DM4_SENSOR_TYPE) {
        return SENSOR_SAFE_BAD_PROFILE;
    }
#if (defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
    if ((context->client.candidate_contract == &context->candidate_contract) &&
        (context->monitor.contract == &context->candidate_contract)) {
        require_production_admission = 0U;
        result = SensorSafeService_LookupCandidate(context,
            &snapshot.profile_key, &contract);
    } else
#endif
    {
    result = SensorSafeProfile_Lookup(&snapshot.profile_key, 1U, &contract);
    }
    if (result == SENSOR_SAFE_OK) {
        result = SensorSafeProfileDm4_DecodePayload(snapshot.profile_payload,
                                                      snapshot.profile_payload_len,
                                                      payload);
    }
    if (result == SENSOR_SAFE_OK) {
        result = SensorSafeProfileDm4_CheckRequiredFields(
            contract, payload, require_production_admission);
    }
    if (result != SENSOR_SAFE_OK) {
        (void)memset(payload, 0, sizeof(*payload));
        result = SensorSafeBus_InvalidateStream(&context->bus, result);
        if (context->bus.state == SENSOR_SAFE_BUS_SAFE_LOCKED) {
            (void)SensorSafeTransport_SetMode(
                &context->transport, SENSOR_SAFE_TRANSPORT_DISABLED);
        }
        context->last_result = result;
        return result;
    }
    if (metadata != NULL) {
        *metadata = snapshot;
    }
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：由上层明确触发不可自动恢复的安全锁存。
 * 调用场景：整机 SRS 条件、无法隔离发送或实现完整性故障时调用。
 * 关键约束：立即撤销快照、禁用 transport 并等待外部恢复批准。
 */
void SensorSafeService_Lock(SensorSafeServiceContext *context,
                              SensorSafeResult reason)
{
    SensorSafeResult lock_result;

    if ((context == NULL) || (context->initialized == 0U)) {
        return;
    }
    lock_result = SensorSafeBus_Lock(&context->bus, reason);
    (void)SensorSafeTransport_SetMode(&context->transport,
                                       SENSOR_SAFE_TRANSPORT_DISABLED);
    context->last_result = lock_result;
}
