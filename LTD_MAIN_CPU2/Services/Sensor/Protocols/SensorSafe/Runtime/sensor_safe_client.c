/*
 * 模块职责：实现 SensorSafe 三条控制命令的单事务发送、严格响应匹配和状态提交。
 * 故障约束：控制结果不确定时禁止原字节重发，立即撤销快照并进入恢复。
 */
#include "Runtime/sensor_safe_client.h"

#include <string.h>

#include "Core/sensor_safe_endpoint.h"
#include "Core/sensor_safe_frame.h"
#include "Profiles/sensor_safe_profile.h"

/*
 * 函数用途：饱和增加 client 诊断计数，避免长稳运行后回绕。
 * 调用场景：发送、响应和模糊结果路径内部调用。
 * 关键约束：空指针不操作，达到 UINT32_MAX 后保持饱和。
 */
static void SensorSafeClient_Increment(uint32_t *counter)
{
    if ((counter != NULL) && (*counter != UINT32_MAX)) {
        (*counter)++;
    }
}

/*
 * 函数用途：根据 bus 状态同步 transport 的硬发送权限。
 * 调用场景：每次状态提交、错误恢复和 Tick 后调用。
 * 关键约束：RX-only 只能映射到 RUNTIME_REPORT_RX_ONLY，恢复态不允许 START。
 */
static SensorSafeResult SensorSafeClient_SyncTransportMode(
    const SensorSafeClientContext *context)
{
    SensorSafeTransportMode mode;

    if ((context == NULL) || (context->bus == NULL) ||
        (context->transport == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    switch (context->bus->state) {
    case SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY:
        mode = SENSOR_SAFE_TRANSPORT_RUNTIME_REPORT_RX_ONLY;
        break;
    case SENSOR_SAFE_BUS_EXITING_RX_ONLY:
    case SENSOR_SAFE_BUS_ENDPOINT_RECOVERING:
    case SENSOR_SAFE_BUS_RECOVERING:
        mode = SENSOR_SAFE_TRANSPORT_RECOVERY_CONTROL;
        break;
    case SENSOR_SAFE_BUS_SAFE_LOCKED:
        mode = SENSOR_SAFE_TRANSPORT_DISABLED;
        break;
    case SENSOR_SAFE_BUS_OFFLINE:
    case SENSOR_SAFE_BUS_CONTROL_READY:
    default:
        mode = SENSOR_SAFE_TRANSPORT_CONTROL_TXRX;
        break;
    }
    return SensorSafeTransport_SetMode(context->transport, mode);
}

/*
 * 函数用途：按绑定的端点选择控制帧解析，不从应答猜测线格式。
 * 调用场景：控制应答和 STOP 静默期间收到的候选帧。
 */
static SensorSafeResult SensorSafeClient_DecodeControl(
    const SensorSafeEndpointConfig *config, const uint8_t *frame, size_t length,
    SensorSafeControlFrame *decoded)
{
    return (config->wire_format_version == SENSOR_SAFE_SSC1_WIRE_VERSION) ?
        SensorSafeFrame_DecodeSsc1Control(frame, length, decoded) :
        SensorSafeFrame_DecodeControl(frame, length, decoded);
}

/* 明确选择 SSC1 才使用 V6.32 固定时限，调用方只能缩短事务预算。 */
static uint32_t SensorSafeClient_BoundTimeout(const SensorSafeEndpointConfig *config,
    uint32_t requested_ms, uint32_t ssc1_ms)
{
    return ((config->wire_format_version == SENSOR_SAFE_SSC1_WIRE_VERSION) &&
        (requested_ms > ssc1_ms)) ? ssc1_ms : requested_ms;
}

/*
 * 函数用途：编码并实际发送一个已建立 pending 的控制请求。
 * 调用场景：HELLO、START 和 STOP 的公共尾部路径调用。
 * 关键约束：发送失败即作为结果不确定结束事务，不保留请求字节用于重发。
 */
static SensorSafeResult SensorSafeClient_SendControl(
    SensorSafeClientContext *context,
    const SensorSafeControlFields *fields)
{
    uint8_t frame[SENSOR_SAFE_CTRL_MAX_FRAME_LEN];
    size_t frame_len = 0U;
    SensorSafeResult result;

    const SensorSafeEndpointConfig *config =
        &context->bus->endpoints[context->bus->pending.endpoint_index].config;

    result = (config->wire_format_version == SENSOR_SAFE_SSC1_WIRE_VERSION) ?
        SensorSafeFrame_EncodeSsc1Control(fields, frame, sizeof(frame), &frame_len) :
        SensorSafeFrame_EncodeControl(fields, frame, sizeof(frame), &frame_len);
    if (result == SENSOR_SAFE_OK) {
        result = SensorSafeTransport_Send(context->transport, frame, frame_len);
    }
    if (result != SENSOR_SAFE_OK) {
        SensorSafeClient_Increment(&context->ambiguous_count);
        result = SensorSafeBus_AbortTransaction(context->bus, result);
        (void)SensorSafeClient_SyncTransportMode(context);
        context->last_result = result;
        return result;
    }
    SensorSafeClient_Increment(&context->send_count);
    context->last_result = SENSOR_SAFE_OK;
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：比较 START 成功响应是否逐字节回显本次请求语义。
 * 调用场景：START 响应负载解码后、切入 RX-only 前调用。
 * 关键约束：不接受传感器隐式夹紧、替换 Profile 或替换任一摘要。
 */
static uint8_t SensorSafeClient_StartPayloadEqual(
    const SensorSafeStartPayload *left,
    const SensorSafeStartPayload *right)
{
    if ((left == NULL) || (right == NULL)) {
        return 0U;
    }
    return (((left->payload_version == right->payload_version) &&
                     (left->profile_id == right->profile_id) &&
                     (left->profile_version == right->profile_version) &&
                     (left->safety_function_id == right->safety_function_id) &&
                     (left->profile_config_crc32 == right->profile_config_crc32) &&
                     (left->safety_param_crc32 == right->safety_param_crc32)) ? 1U : 0U);
}

/*
 * 函数用途：绑定 client 使用的唯一 bus、monitor 和 transport 上下文。
 * 调用场景：service 初始化全部底层对象后调用一次。
 * 关键约束：三个上下文在 client 生命周期内必须保持有效且不能被其它 client 共享写入。
 */
SensorSafeResult SensorSafeClient_Init(
    SensorSafeClientContext *context,
    SensorSafeBusContext *bus,
    SensorSafeMonitorContext *monitor,
    SensorSafeTransportContext *transport)
{
    if ((context == NULL) || (bus == NULL) ||
        (monitor == NULL) || (transport == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    (void)memset(context, 0, sizeof(*context));
    context->bus = bus;
    context->monitor = monitor;
    context->transport = transport;
    context->last_result = SENSOR_SAFE_OK;
    context->initialized = 1U;
    return SensorSafeClient_SyncTransportMode(context);
}

/*
 * 函数用途：使用调用方已可靠持久化的 host_nonce 发送一次新 HELLO。
 * 调用场景：初始清场、会话恢复或 START/STOP 结果不确定后调用。
 * 关键约束：host_nonce 必须显式传入且非零，本模块不生成随机数或持久化序号。
 */
SensorSafeResult SensorSafeClient_SendHello(
    SensorSafeClientContext *context,
    uint8_t endpoint_index,
    uint32_t committed_host_nonce,
    uint64_t now_ms,
    uint32_t timeout_ms)
{
    SensorSafeHelloRequest hello;
    SensorSafeControlFields fields;
    const SensorSafeEndpointContext *endpoint;
    uint8_t payload[SENSOR_SAFE_HELLO_REQ_PAYLOAD_LEN];
    uint16_t transaction_seq;
    SensorSafeResult result;

    if ((context == NULL) || (context->initialized == 0U) ||
        (endpoint_index >= SENSOR_SAFE_ENDPOINT_COUNT) ||
        (committed_host_nonce == 0U)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    endpoint = &context->bus->endpoints[endpoint_index];
    if (endpoint->configured == 0U) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    (void)SensorSafeClient_SyncTransportMode(context);
    result = SensorSafeBus_BeginTransaction(context->bus, endpoint_index,
                                               SENSOR_SAFE_CMD_HELLO, 0U,
                                               committed_host_nonce, now_ms,
                                               SensorSafeClient_BoundTimeout(&endpoint->config,
                                                   timeout_ms, SENSOR_SAFE_SSC1_HELLO_TIMEOUT_MS),
                                               &transaction_seq);
    if (result != SENSOR_SAFE_OK) {
        (void)SensorSafeClient_SyncTransportMode(context);
        return result;
    }
    hello.payload_version = SENSOR_SAFE_PAYLOAD_VERSION;
    hello.expected_sensor_type = endpoint->config.sensor_type;
    hello.host_nonce = committed_host_nonce;
    result = SensorSafeFrame_EncodeHelloRequestPayload(&hello, payload);
    if (result != SENSOR_SAFE_OK) {
        /* 事务号已被消耗，编码失败也必须撤销 pending，禁止复用同一请求。 */
        result = SensorSafeBus_AbortTransaction(context->bus, result);
        (void)SensorSafeClient_SyncTransportMode(context);
        return result;
    }
    (void)memset(&fields, 0, sizeof(fields));
    fields.frame_type = SENSOR_SAFE_CTRL_REQ_FRAME_TYPE;
    fields.src_id = SENSOR_SAFE_CPU2_ADDRESS;
    fields.dst_id = endpoint->config.address;
    fields.command = (uint8_t)SENSOR_SAFE_CMD_HELLO;
    fields.transaction_seq = transaction_seq;
    fields.session_id = 0U;
    fields.payload = payload;
    fields.payload_len = SENSOR_SAFE_HELLO_REQ_PAYLOAD_LEN;
    return SensorSafeClient_SendControl(context, &fields);
}

/*
 * 函数用途：复用同一 START 编码、事务和发送过程。
 * 调用场景：生产入口完成注册表准入，或非生产候选入口绑定自有契约之后。
 * 关键约束：端点身份、会话、静默和摘要始终检查；生产入口不得采用非生产候选契约。
 */
static SensorSafeResult SensorSafeClient_BeginStart(
    SensorSafeClientContext *context,
    uint8_t endpoint_index,
    const SensorSafeProfileContract *contract,
    uint32_t safety_param_crc32,
    uint64_t now_ms,
    uint32_t timeout_ms)
{
    SensorSafeControlFields fields;
    const SensorSafeEndpointContext *endpoint = &context->bus->endpoints[endpoint_index];
    uint8_t payload[SENSOR_SAFE_START_PAYLOAD_LEN];
    uint16_t transaction_seq;
    SensorSafeResult result;

#if (defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
    if (contract == context->candidate_contract) {
        result = SensorSafeEndpoint_CheckStartReadyCandidate(endpoint, contract,
            safety_param_crc32);
    } else
#endif
    {
        result = SensorSafeEndpoint_CheckStartReady(endpoint, contract, safety_param_crc32);
    }
    if (result != SENSOR_SAFE_OK) {
        return result;
    }
    context->pending_start_payload.payload_version = SENSOR_SAFE_PAYLOAD_VERSION;
    context->pending_start_payload.profile_id = contract->key.profile_id;
    context->pending_start_payload.profile_version = contract->key.profile_version;
    context->pending_start_payload.safety_function_id = contract->key.safety_function_id;
    context->pending_start_payload.profile_config_crc32 = contract->profile_config_crc32;
    context->pending_start_payload.safety_param_crc32 = safety_param_crc32;
    result = SensorSafeFrame_EncodeStartPayload(&context->pending_start_payload,
                                                  payload);
    if (result != SENSOR_SAFE_OK) {
        return result;
    }
    result = SensorSafeBus_BeginTransaction(context->bus, endpoint_index,
                                               SENSOR_SAFE_CMD_START_STREAM,
                                               endpoint->session_id, 0U, now_ms,
                                               SensorSafeClient_BoundTimeout(&endpoint->config,
                                                   timeout_ms, SENSOR_SAFE_SSC1_START_TIMEOUT_MS),
                                               &transaction_seq);
    if (result != SENSOR_SAFE_OK) {
        (void)SensorSafeClient_SyncTransportMode(context);
        return result;
    }
    context->pending_start_contract = contract;
    (void)memset(&fields, 0, sizeof(fields));
    fields.frame_type = SENSOR_SAFE_CTRL_REQ_FRAME_TYPE;
    fields.src_id = SENSOR_SAFE_CPU2_ADDRESS;
    fields.dst_id = endpoint->config.address;
    fields.command = (uint8_t)SENSOR_SAFE_CMD_START_STREAM;
    fields.transaction_seq = transaction_seq;
    fields.session_id = endpoint->session_id;
    fields.payload = payload;
    fields.payload_len = SENSOR_SAFE_START_PAYLOAD_LEN;
    return SensorSafeClient_SendControl(context, &fields);
}

/* 原生产入口仍从已准入注册表取得契约，再复用同一发送实现。 */
SensorSafeResult SensorSafeClient_SendStart(
    SensorSafeClientContext *context,
    uint8_t endpoint_index,
    const SensorSafeProfileKey *profile_key,
    uint32_t safety_param_crc32,
    uint64_t now_ms,
    uint32_t timeout_ms)
{
    const SensorSafeProfileContract *contract;
    SensorSafeResult result;
    if ((context == NULL) || (context->initialized == 0U) ||
        (profile_key == NULL) || (endpoint_index >= SENSOR_SAFE_ENDPOINT_COUNT)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    result = SensorSafeProfile_Lookup(profile_key, 1U, &contract);
    if (result != SENSOR_SAFE_OK) { return result; }
    return SensorSafeClient_BeginStart(context, endpoint_index, contract,
        safety_param_crc32, now_ms, timeout_ms);
}

#if (defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
/* 仅使用服务自有候选契约；不改注册表，也不把候选指针传入原生产入口。 */
SensorSafeResult SensorSafeClient_SendCandidateStart(
    SensorSafeClientContext *context,
    uint8_t endpoint_index,
    uint32_t safety_param_crc32,
    uint64_t now_ms,
    uint32_t timeout_ms)
{
    if ((context == NULL) || (context->initialized == 0U) ||
        (context->candidate_contract == NULL) ||
        (endpoint_index >= SENSOR_SAFE_ENDPOINT_COUNT)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    return SensorSafeClient_BeginStart(context, endpoint_index,
        context->candidate_contract, safety_param_crc32, now_ms, timeout_ms);
}
#endif

/*
 * 函数用途：在受控停止窗口内撤销快照并发送一次 STOP_STREAM。
 * 调用场景：退出或切换唯一活动端点时调用。
 * 关键约束：必须先满足总线空闲保护且未超过停止窗口，失败不得启动其它端点。
 */
SensorSafeResult SensorSafeClient_SendStop(
    SensorSafeClientContext *context,
    uint64_t now_ms,
    uint64_t last_frame_attempt_complete_ms,
    uint32_t timeout_ms)
{
    SensorSafeControlFields fields;
    const SensorSafeEndpointContext *endpoint;
    const SensorSafeProfileContract *contract;
    uint64_t elapsed_ms;
    uint16_t transaction_seq;
    uint8_t endpoint_index;
    SensorSafeResult result;

    if ((context == NULL) || (context->initialized == 0U) ||
        (context->monitor->contract == NULL) ||
        (context->bus->active_endpoint_index >= SENSOR_SAFE_ENDPOINT_COUNT) ||
        (now_ms < last_frame_attempt_complete_ms)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    endpoint_index = context->bus->active_endpoint_index;
    endpoint = &context->bus->endpoints[endpoint_index];
    contract = context->monitor->contract;
    elapsed_ms = now_ms - last_frame_attempt_complete_ms;
    /* 过早发送会与最后快报重叠，超过停止窗口则已无法证明受控退出。 */
    if (elapsed_ms < contract->timing.bus_idle_guard_ms) {
        return SENSOR_SAFE_BUSY;
    }
    if (elapsed_ms > contract->timing.stop_window_ms) {
        result = SensorSafeBus_InvalidateBus(
            context->bus, SENSOR_SAFE_DEADLINE_EXPIRED);
        (void)SensorSafeClient_SyncTransportMode(context);
        return result;
    }
    result = SensorSafeBus_RequestExit(context->bus);
    (void)SensorSafeClient_SyncTransportMode(context);
    if (result != SENSOR_SAFE_OK) {
        return result;
    }
    result = SensorSafeBus_BeginTransaction(context->bus, endpoint_index,
                                               SENSOR_SAFE_CMD_STOP_STREAM,
                                               endpoint->session_id, 0U, now_ms,
                                               SensorSafeClient_BoundTimeout(&endpoint->config,
                                                   timeout_ms, SENSOR_SAFE_SSC1_STOP_TIMEOUT_MS),
                                               &transaction_seq);
    if (result != SENSOR_SAFE_OK) {
        /* 已进入退出态却未能建立唯一 STOP 事务时，总线状态不再可确定。 */
        result = SensorSafeBus_InvalidateBus(context->bus, result);
        (void)SensorSafeClient_SyncTransportMode(context);
        return result;
    }
    (void)memset(&fields, 0, sizeof(fields));
    fields.frame_type = SENSOR_SAFE_CTRL_REQ_FRAME_TYPE;
    fields.src_id = SENSOR_SAFE_CPU2_ADDRESS;
    fields.dst_id = endpoint->config.address;
    fields.command = (uint8_t)SENSOR_SAFE_CMD_STOP_STREAM;
    fields.transaction_seq = transaction_seq;
    fields.session_id = endpoint->session_id;
    return SensorSafeClient_SendControl(context, &fields);
}

/*
 * 函数用途：完整解码并匹配当前唯一 pending 控制响应。
 * 调用场景：平台接收器取得完整响应并锁存 complete 时间后调用。
 * 关键约束：异常响应不得作为事务结果推进状态；静默确认期的任何完整候选必须撤销静默证据并进入总线恢复。
 */
SensorSafeResult SensorSafeClient_HandleResponse(
    SensorSafeClientContext *context,
    const uint8_t *frame,
    size_t frame_len,
    uint64_t response_complete_ms)
{
    SensorSafeControlFrame response;
    SensorSafeHelloResponse hello_response;
    SensorSafeStartPayload start_response;
    SensorSafeEndpointContext *endpoint;
    uint8_t endpoint_index;
    uint8_t command;
    uint32_t host_nonce;
    SensorSafeResult result;

    if ((context == NULL) || (context->initialized == 0U) ||
        (frame == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    /* STOP 后任何控制候选都证明总线并未静默；坏帧也必须以具体原因撤销静默证据。 */
    if (context->bus->silence_pending != 0U) {
        if (context->bus->active_endpoint_index < SENSOR_SAFE_ENDPOINT_COUNT) {
            endpoint = &context->bus->endpoints[context->bus->active_endpoint_index];
            result = SensorSafeClient_DecodeControl(&endpoint->config, frame, frame_len, &response);
        } else {
            result = SENSOR_SAFE_STATE_ERROR;
        }
        if (result == SENSOR_SAFE_OK) {
            result = SensorSafeBus_NoteSourceActivity(
                context->bus, response.fields.src_id);
        } else {
            result = SensorSafeBus_InvalidateBus(context->bus, result);
        }
        (void)SensorSafeClient_SyncTransportMode(context);
        context->last_result = result;
        return result;
    }
    if ((context->bus->pending.active == 0U) ||
        (context->bus->pending.endpoint_index >= SENSOR_SAFE_ENDPOINT_COUNT)) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    /* 时间倒退或响应到期后才完成都无法证明属于有效事务窗口，按模糊结果恢复。 */
    if (response_complete_ms < context->bus->pending.request_start_ms) {
        SensorSafeClient_Increment(&context->ambiguous_count);
        result = SensorSafeBus_AbortTransaction(
            context->bus, SENSOR_SAFE_DEADLINE_EXPIRED);
        (void)SensorSafeClient_SyncTransportMode(context);
        context->last_result = result;
        return result;
    }
    if (response_complete_ms >= context->bus->pending.deadline_ms) {
        SensorSafeClient_Increment(&context->ambiguous_count);
        result = SensorSafeBus_AbortTransaction(context->bus,
                                                SENSOR_SAFE_TIMEOUT);
        (void)SensorSafeClient_SyncTransportMode(context);
        context->last_result = result;
        return result;
    }
    endpoint_index = context->bus->pending.endpoint_index;
    command = context->bus->pending.command;
    host_nonce = context->bus->pending.host_nonce;
    endpoint = &context->bus->endpoints[endpoint_index];

    /* 解码和唯一 pending 绑定必须连续通过，任一失败都不能采纳部分响应。 */
    result = SensorSafeClient_DecodeControl(&endpoint->config, frame, frame_len, &response);
    if (result == SENSOR_SAFE_OK) {
        result = SensorSafeBus_ValidateResponse(context->bus, endpoint_index,
                                                  &response);
    }
    /* 目标板在完成校验后重新读时钟，避免排队或解码迟到却仍按末字节时刻受理。 */
    if ((result == SENSOR_SAFE_OK) &&
        (endpoint->config.wire_format_version == SENSOR_SAFE_SSC1_WIRE_VERSION) &&
        (context->read_clock != NULL)) {
        uint64_t checked_ms = 0U;
        if ((context->read_clock(context->clock_context, &checked_ms) != 1U) ||
            (checked_ms < response_complete_ms)) {
            result = SENSOR_SAFE_DEADLINE_EXPIRED;
        } else if (checked_ms >= context->bus->pending.deadline_ms) {
            result = SENSOR_SAFE_TIMEOUT;
        }
    }
    if (result != SENSOR_SAFE_OK) {
        SensorSafeClient_Increment(&context->ambiguous_count);
        result = SensorSafeBus_AbortTransaction(context->bus, result);
        (void)SensorSafeClient_SyncTransportMode(context);
        context->last_result = result;
        return result;
    }
    /* 对端错误响应不授予任何状态，结束事务后撤销现有流。 */
    if (response.fields.result_code != (uint8_t)SENSOR_SAFE_WIRE_OK) {
        SensorSafeBus_EndTransaction(context->bus);
        result = SensorSafeBus_InvalidateStream(
            context->bus, SENSOR_SAFE_BAD_RESULT_CODE);
        (void)SensorSafeClient_SyncTransportMode(context);
        context->last_result = result;
        return result;
    }

    /* 三类成功响应分别提交会话、活动流或静默确认，禁止共用隐式状态转换。 */
    if (command == (uint8_t)SENSOR_SAFE_CMD_HELLO) {
        result = (endpoint->config.wire_format_version == SENSOR_SAFE_SSC1_WIRE_VERSION) ?
            SensorSafeFrame_DecodeSsc1HelloResponsePayload(
                response.fields.payload, response.fields.payload_len, &hello_response) :
            SensorSafeFrame_DecodeHelloResponsePayload(
                response.fields.payload, response.fields.payload_len, &hello_response);
        if (result == SENSOR_SAFE_OK) {
            result = SensorSafeEndpoint_AcceptHello(endpoint, host_nonce,
                                                       response.fields.session_id,
                                                       &hello_response);
        }
        if (result == SENSOR_SAFE_OK) {
            SensorSafeBus_EndTransaction(context->bus);
            result = SensorSafeBus_CompleteHello(context->bus, endpoint_index);
        }
    } else if (command == (uint8_t)SENSOR_SAFE_CMD_START_STREAM) {
        result = SensorSafeFrame_DecodeStartPayload(response.fields.payload,
                                                      response.fields.payload_len,
                                                      &start_response);
        if ((result == SENSOR_SAFE_OK) &&
            (SensorSafeClient_StartPayloadEqual(
                 &start_response, &context->pending_start_payload) == 0U)) {
            result = SENSOR_SAFE_BAD_PROFILE_CONFIG;
        }
        if (result == SENSOR_SAFE_OK) {
            SensorSafeBus_EndTransaction(context->bus);
#if (defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
            if (context->pending_start_contract == context->candidate_contract) {
                result = SensorSafeMonitor_ArmCandidate(
                    context->monitor, endpoint->config.address, endpoint->session_id,
                    context->pending_start_contract,
                    context->pending_start_payload.safety_param_crc32, response_complete_ms);
            } else
#endif
            {
            result = SensorSafeMonitor_Arm(
                context->monitor, endpoint->config.address, endpoint->session_id,
                context->pending_start_contract,
                context->pending_start_payload.safety_param_crc32,
                response_complete_ms);
            }
        }
        if (result == SENSOR_SAFE_OK) {
            result = SensorSafeBus_ActivateEndpoint(context->bus, endpoint_index);
        }
    } else if (command == (uint8_t)SENSOR_SAFE_CMD_STOP_STREAM) {
        if (response.fields.payload_len != SENSOR_SAFE_STOP_PAYLOAD_LEN) {
            result = SENSOR_SAFE_BAD_LENGTH;
        } else {
            SensorSafeBus_EndTransaction(context->bus);
            result = SensorSafeBus_BeginSilenceConfirmation(
                context->bus, response_complete_ms,
                context->monitor->contract->timing.silence_confirm_ms);
        }
    } else {
        result = SENSOR_SAFE_BAD_COMMAND;
    }

    /* 状态提交途中失败时按 pending、STOP 或活动流层级选择最保守的失效范围。 */
    if (result != SENSOR_SAFE_OK) {
        SensorSafeClient_Increment(&context->ambiguous_count);
        if (result == SENSOR_SAFE_MONITOR_GENERATION_EXHAUSTED) {
            result = SensorSafeBus_Lock(context->bus, result);
        } else if (context->bus->pending.active != 0U) {
            result = SensorSafeBus_AbortTransaction(context->bus, result);
        } else if (command == (uint8_t)SENSOR_SAFE_CMD_STOP_STREAM) {
            result = SensorSafeBus_InvalidateBus(context->bus, result);
        } else {
            result = SensorSafeBus_InvalidateStream(context->bus, result);
        }
    } else {
        SensorSafeClient_Increment(&context->response_count);
    }
    (void)SensorSafeClient_SyncTransportMode(context);
    context->last_result = result;
    return result;
}

/*
 * 函数用途：驱动控制事务超时和 transport 模式与 bus 状态保持一致。
 * 调用场景：service 的独立安全定时任务周期调用。
 * 关键约束：超时结束当前事务但不重发旧请求；后续恢复必须使用新 HELLO。
 */
SensorSafeResult SensorSafeClient_Tick(
    SensorSafeClientContext *context,
    uint64_t now_ms)
{
    SensorSafeResult result;

    if ((context == NULL) || (context->initialized == 0U)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    result = SensorSafeBus_Tick(context->bus, now_ms);
    (void)SensorSafeClient_SyncTransportMode(context);
    context->last_result = result;
    return result;
}
