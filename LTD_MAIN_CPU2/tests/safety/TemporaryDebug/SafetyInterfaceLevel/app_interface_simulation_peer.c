/* 独立软件传感器；全部协议字节经生产编解码器。 */
#include "app_interface_simulation_peer.h"

#if (defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))

#include <limits.h>
#include <string.h>

/* 保留RAM传感器首错误，不改实际设备状态。 */
static SensorSafeResult AppInterfaceSimulationPeer_Fail(
    AppInterfaceSimulationPeer *context, SensorSafeResult reason)
{
    if (context != NULL) {
        /* 耗尽是终态，后续普通错误不能把它变成可由HELLO恢复的故障。 */
        if (reason == SENSOR_SAFE_SEQUENCE_EXHAUSTED) { context->sequence_exhausted = 1U; }
        context->state = APP_INTERFACE_SIMULATION_PEER_FAILED;
        context->next_sof_ms = 0U;
        context->runtime_pending = 0U;
        (void)memset(&context->pending_runtime, 0, sizeof(context->pending_runtime));
        context->last_result = reason;
    }
    return reason;
}

/* 观察虚拟时间并拒绝回退，不自动重置模型。 */
static SensorSafeResult AppInterfaceSimulationPeer_ObserveTime(
    AppInterfaceSimulationPeer *context, uint64_t now_ms)
{
    if ((now_ms == UINT64_MAX) ||
        ((context->clock_seen != 0U) && (now_ms < context->last_now_ms))) {
        return AppInterfaceSimulationPeer_Fail(context, SENSOR_SAFE_STATE_ERROR);
    }
    context->clock_seen = 1U;
    context->last_now_ms = now_ms;
    return SENSOR_SAFE_OK;
}

/* 经生产编解码器编码模型样本，真实计算CRC。 */
static SensorSafeResult AppInterfaceSimulationPeer_EncodeSample(
    const SensorSafeDm4Payload *sample,
    uint8_t payload[SENSOR_SAFE_DM4_PAYLOAD_LEN])
{
    SensorSafeResult result = SensorSafeProfileDm4_EncodePayload(sample, payload);
    if (result != SENSOR_SAFE_OK) { return result; }
    if ((sample->field_valid_mask & SENSOR_SAFE_DM4_LEVEL_REQUIRED_MASK) !=
        SENSOR_SAFE_DM4_LEVEL_REQUIRED_MASK) {
        return SENSOR_SAFE_DATA_INVALID;
    }
    return SENSOR_SAFE_OK;
}

/* 经原线格式编码控制响应，保持原事务身份。 */
static SensorSafeResult AppInterfaceSimulationPeer_EncodeResponse(
    const AppInterfaceSimulationPeer *context,
    const SensorSafeControlFields *request, uint8_t wire_result,
    uint64_t session_id, const uint8_t *payload, uint8_t payload_len,
    uint64_t request_complete_ms, AppInterfaceSimulationFrame *response)
{
    SensorSafeControlFields fields;
    SensorSafeResult result;
    uint64_t wire_ms;
    (void)memset(&fields, 0, sizeof(fields));
    fields.frame_type = SENSOR_SAFE_CTRL_RSP_FRAME_TYPE;
    fields.src_id = context->config.sensor_address;
    fields.dst_id = SENSOR_SAFE_CPU2_ADDRESS;
    fields.command = request->command;
    fields.transaction_seq = request->transaction_seq;
    fields.result_code = wire_result;
    fields.session_id = session_id;
    fields.payload = payload;
    fields.payload_len = payload_len;
    result = SensorSafeFrame_EncodeControl(&fields, response->bytes,
        sizeof(response->bytes), &response->length);
    if (result != SENSOR_SAFE_OK) { return result; }
    wire_ms = ((uint64_t)response->length * 10U * 1000U +
        APP_INTERFACE_SIMULATION_BAUDRATE - 1U) / APP_INTERFACE_SIMULATION_BAUDRATE;
    if (request_complete_ms >= (UINT64_MAX - wire_ms)) {
        return SENSOR_SAFE_DEADLINE_EXPIRED;
    }
    response->sof_ms = request_complete_ms;
    response->complete_ms = request_complete_ms + wire_ms;
    return SENSOR_SAFE_OK;
}

/* 合法错误响应也表示线交换完成，不是本地API调用失败。 */
static SensorSafeResult AppInterfaceSimulationPeer_ErrorResponse(
    AppInterfaceSimulationPeer *context, const SensorSafeControlFields *request,
    uint8_t wire_result, SensorSafeResult reason, uint64_t now_ms,
    AppInterfaceSimulationFrame *response)
{
    SensorSafeResult result;
    uint64_t session_id = (request->command == (uint8_t)SENSOR_SAFE_CMD_HELLO) ?
        0U : request->session_id;
    result = AppInterfaceSimulationPeer_EncodeResponse(context, request,
        wire_result, session_id, NULL, 0U, now_ms, response);
    if (result != SENSOR_SAFE_OK) {
        (void)memset(response, 0, sizeof(*response));
        return AppInterfaceSimulationPeer_Fail(context, result);
    }
    if (request->transaction_seq > context->last_transaction_seq) {
        context->last_transaction_seq = request->transaction_seq;
    }
    (void)AppInterfaceSimulationPeer_Fail(context, reason);
    return SENSOR_SAFE_OK;
}

/* 初始化独立RAM对端，身份/摘要必须显式给出。 */
SensorSafeResult AppInterfaceSimulationPeer_Init(
    AppInterfaceSimulationPeer *context,
    const AppInterfaceSimulationPeerConfig *config,
    const SensorSafeDm4Payload *sample)
{
    uint8_t payload[SENSOR_SAFE_DM4_PAYLOAD_LEN];
    SensorSafeResult result;
    if (context == NULL) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    (void)memset(context, 0, sizeof(*context));
    if ((config == NULL) || (sample == NULL)) {
        return AppInterfaceSimulationPeer_Fail(context, SENSOR_SAFE_INVALID_ARGUMENT);
    }
    if ((config->sensor_address == 0U) || (config->sensor_address == 0xFFU) ||
        (config->sensor_address == SENSOR_SAFE_CPU2_ADDRESS) ||
        (config->device_id == 0U)) {
        return AppInterfaceSimulationPeer_Fail(context, SENSOR_SAFE_IDENTITY_CONFLICT);
    }
    if ((config->sensor_nonce == 0U) ||
        (config->report_period_ms < APP_INTERFACE_SIMULATION_RUNTIME_WIRE_MS) ||
        (config->report_period_ms == UINT32_MAX)) {
        return AppInterfaceSimulationPeer_Fail(context, SENSOR_SAFE_INVALID_ARGUMENT);
    }
    if ((config->key.sensor_type != SENSOR_SAFE_DM4_SENSOR_TYPE) ||
        (config->key.profile_id != SENSOR_SAFE_DM4_PROFILE_ID) ||
        (config->key.profile_version != SENSOR_SAFE_DM4_PROFILE_VERSION) ||
        (config->key.safety_function_id != SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER)) {
        return AppInterfaceSimulationPeer_Fail(context, SENSOR_SAFE_BAD_PROFILE);
    }
    result = AppInterfaceSimulationPeer_EncodeSample(sample, payload);
    if (result != SENSOR_SAFE_OK) {
        return AppInterfaceSimulationPeer_Fail(context, result);
    }
    context->config = *config;
    context->sample = *sample;
    context->next_sensor_nonce = config->sensor_nonce;
    context->state = APP_INTERFACE_SIMULATION_PEER_UNIDENTIFIED;
    context->last_result = SENSOR_SAFE_OK;
    context->initialized = 1U;
    return SENSOR_SAFE_OK;
}

/* 按真实协议处理完整模型控制帧，不改板级服务。 */
SensorSafeResult AppInterfaceSimulationPeer_HandleControl(
    AppInterfaceSimulationPeer *context,
    const uint8_t *request, size_t request_len,
    uint64_t request_complete_ms, AppInterfaceSimulationFrame *response)
{
    SensorSafeControlFrame decoded;
    SensorSafeHelloRequest hello;
    SensorSafeHelloResponse hello_response;
    SensorSafeStartPayload start;
    SensorSafeResult result;
    uint8_t payload[SENSOR_SAFE_HELLO_RSP_PAYLOAD_LEN];
    uint64_t new_session;
    if (response != NULL) { (void)memset(response, 0, sizeof(*response)); }
    if ((context == NULL) || (request == NULL) || (response == NULL)) {
        return AppInterfaceSimulationPeer_Fail(context, SENSOR_SAFE_INVALID_ARGUMENT);
    }
    if (context->initialized != 1U) { return SENSOR_SAFE_STATE_ERROR; }
    result = AppInterfaceSimulationPeer_ObserveTime(context, request_complete_ms);
    if (result != SENSOR_SAFE_OK) { return result; }
    result = SensorSafeFrame_DecodeControl(request, request_len, &decoded);
    if (result != SENSOR_SAFE_OK) {
        return AppInterfaceSimulationPeer_Fail(context, result);
    }
    if ((decoded.fields.frame_type != SENSOR_SAFE_CTRL_REQ_FRAME_TYPE) ||
        (decoded.fields.src_id != SENSOR_SAFE_CPU2_ADDRESS) ||
        (decoded.fields.dst_id != context->config.sensor_address)) {
        return AppInterfaceSimulationPeer_Fail(context, SENSOR_SAFE_WRONG_SOURCE);
    }
    /* 新HELLO用持久host_nonce证明跨重启新鲜度；普通控制仍要求事务号前进。 */
    if (((decoded.fields.command != (uint8_t)SENSOR_SAFE_CMD_HELLO) &&
         (decoded.fields.transaction_seq <= context->last_transaction_seq)) ||
        (context->last_transaction_seq == SENSOR_SAFE_TRANSACTION_SEQ_MAX_NORMAL)) {
        return AppInterfaceSimulationPeer_ErrorResponse(context, &decoded.fields,
            (uint8_t)SENSOR_SAFE_WIRE_INVALID_STATE, SENSOR_SAFE_BAD_TRANSACTION_SEQ,
            request_complete_ms, response);
    }
    /* 普通协议故障可由合法新HELLO停流并重建；运行序列耗尽绝不走此恢复路径。 */
    if ((context->sequence_exhausted != 0U) ||
        ((context->state == APP_INTERFACE_SIMULATION_PEER_FAILED) &&
         (decoded.fields.command != (uint8_t)SENSOR_SAFE_CMD_HELLO))) {
        return AppInterfaceSimulationPeer_ErrorResponse(context, &decoded.fields,
            (uint8_t)SENSOR_SAFE_WIRE_INTERNAL_FAULT,
            (context->sequence_exhausted != 0U) ? SENSOR_SAFE_SEQUENCE_EXHAUSTED : context->last_result,
            request_complete_ms, response);
    }

    if (decoded.fields.command == (uint8_t)SENSOR_SAFE_CMD_HELLO) {
        result = SensorSafeFrame_DecodeHelloRequestPayload(decoded.fields.payload,
            decoded.fields.payload_len, &hello);
        if (result != SENSOR_SAFE_OK) {
            return AppInterfaceSimulationPeer_Fail(context, result);
        }
        /* 现行V2的合法新HELLO先停旧流再建会话，不能因旧流仍在运行而拒绝清场。 */
        if (hello.expected_sensor_type != context->config.key.sensor_type) {
            return AppInterfaceSimulationPeer_ErrorResponse(context, &decoded.fields,
                (uint8_t)SENSOR_SAFE_WIRE_IDENTITY_MISMATCH,
                SENSOR_SAFE_IDENTITY_CONFLICT, request_complete_ms, response);
        }
        if ((hello.host_nonce <= context->last_host_nonce) ||
            (context->sensor_nonce_exhausted != 0U)) {
            return AppInterfaceSimulationPeer_ErrorResponse(context, &decoded.fields,
                (uint8_t)SENSOR_SAFE_WIRE_INVALID_STATE, SENSOR_SAFE_BAD_SESSION,
                request_complete_ms, response);
        }
        new_session = ((uint64_t)hello.host_nonce << 32U) |
            context->next_sensor_nonce;
        (void)memset(&hello_response, 0, sizeof(hello_response));
        hello_response.payload_version = SENSOR_SAFE_PAYLOAD_VERSION;
        hello_response.sensor_type = context->config.key.sensor_type;
        hello_response.sensor_state = 0x01U;
        hello_response.device_id = context->config.device_id;
        hello_response.profile_catalog_crc32 = context->config.catalog_crc32;
        result = SensorSafeFrame_EncodeHelloResponsePayload(&hello_response, payload);
        if (result == SENSOR_SAFE_OK) {
            result = AppInterfaceSimulationPeer_EncodeResponse(context, &decoded.fields,
                (uint8_t)SENSOR_SAFE_WIRE_OK, new_session, payload,
                SENSOR_SAFE_HELLO_RSP_PAYLOAD_LEN, request_complete_ms, response);
        }
        if (result == SENSOR_SAFE_OK) {
            context->session_id = new_session;
            context->last_host_nonce = hello.host_nonce;
            if (context->next_sensor_nonce == UINT32_MAX) {
                context->sensor_nonce_exhausted = 1U;
            } else { context->next_sensor_nonce++; }
            context->state = APP_INTERFACE_SIMULATION_PEER_READY;
            context->start_used = 0U;
            context->sequence_exhausted = 0U;
            context->next_sof_ms = 0U;
            context->runtime_pending = 0U;
            (void)memset(&context->pending_runtime, 0, sizeof(context->pending_runtime));
        }
    } else if (decoded.fields.session_id != context->session_id) {
        return AppInterfaceSimulationPeer_ErrorResponse(context, &decoded.fields,
            (uint8_t)SENSOR_SAFE_WIRE_SESSION_MISMATCH, SENSOR_SAFE_BAD_SESSION,
            request_complete_ms, response);
    } else if (decoded.fields.command == (uint8_t)SENSOR_SAFE_CMD_START_STREAM) {
        if ((context->state != APP_INTERFACE_SIMULATION_PEER_READY) ||
            (context->start_used != 0U)) {
            return AppInterfaceSimulationPeer_ErrorResponse(context, &decoded.fields,
                (uint8_t)SENSOR_SAFE_WIRE_INVALID_STATE, SENSOR_SAFE_STATE_ERROR,
                request_complete_ms, response);
        }
        result = SensorSafeFrame_DecodeStartPayload(decoded.fields.payload,
            decoded.fields.payload_len, &start);
        if (result != SENSOR_SAFE_OK) {
            return AppInterfaceSimulationPeer_Fail(context, result);
        }
        if ((start.profile_id != context->config.key.profile_id) ||
            (start.profile_version != context->config.key.profile_version) ||
            (start.safety_function_id != context->config.key.safety_function_id)) {
            return AppInterfaceSimulationPeer_ErrorResponse(context, &decoded.fields,
                (uint8_t)SENSOR_SAFE_WIRE_PROFILE_MISMATCH, SENSOR_SAFE_BAD_PROFILE,
                request_complete_ms, response);
        }
        if ((start.profile_config_crc32 != context->config.profile_config_crc32) ||
            (start.safety_param_crc32 != context->config.safety_param_crc32)) {
            return AppInterfaceSimulationPeer_ErrorResponse(context, &decoded.fields,
                (uint8_t)SENSOR_SAFE_WIRE_CONFIG_MISMATCH,
                SENSOR_SAFE_BAD_PROFILE_CONFIG, request_complete_ms, response);
        }
        result = SensorSafeFrame_EncodeStartPayload(&start, payload);
        if (result == SENSOR_SAFE_OK) {
            result = AppInterfaceSimulationPeer_EncodeResponse(context, &decoded.fields,
                (uint8_t)SENSOR_SAFE_WIRE_OK, context->session_id, payload,
                SENSOR_SAFE_START_PAYLOAD_LEN, request_complete_ms, response);
        }
        if (result == SENSOR_SAFE_OK) {
            context->state = APP_INTERFACE_SIMULATION_PEER_STREAMING;
            context->start_used = 1U;
            context->stream_seq = 1U;
            context->sample_counter = 1U;
            context->next_sof_ms = response->complete_ms;
            context->sequence_exhausted = 0U;
            context->runtime_pending = 0U;
        }
    } else {
        if (context->state != APP_INTERFACE_SIMULATION_PEER_STREAMING) {
            return AppInterfaceSimulationPeer_ErrorResponse(context, &decoded.fields,
                (uint8_t)SENSOR_SAFE_WIRE_INVALID_STATE, SENSOR_SAFE_STATE_ERROR,
                request_complete_ms, response);
        }
        result = AppInterfaceSimulationPeer_EncodeResponse(context, &decoded.fields,
            (uint8_t)SENSOR_SAFE_WIRE_OK, context->session_id, NULL,
            SENSOR_SAFE_STOP_PAYLOAD_LEN, request_complete_ms, response);
        if (result == SENSOR_SAFE_OK) {
            context->state = APP_INTERFACE_SIMULATION_PEER_STOPPED;
            context->next_sof_ms = 0U;
            context->runtime_pending = 0U;
            (void)memset(&context->pending_runtime, 0, sizeof(context->pending_runtime));
        }
    }
    if (result != SENSOR_SAFE_OK) {
        (void)memset(response, 0, sizeof(*response));
        return AppInterfaceSimulationPeer_Fail(context, result);
    }
    context->last_transaction_seq = decoded.fields.transaction_seq;
    context->last_result = SENSOR_SAFE_OK;
    return SENSOR_SAFE_OK;
}

/* 设置下一模型样本来源，不触发实际采样。 */
SensorSafeResult AppInterfaceSimulationPeer_SetSample(
    AppInterfaceSimulationPeer *context, const SensorSafeDm4Payload *sample)
{
    uint8_t payload[SENSOR_SAFE_DM4_PAYLOAD_LEN];
    SensorSafeResult result;
    if (context == NULL) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    if (context->initialized != 1U) { return SENSOR_SAFE_STATE_ERROR; }
    if (context->state == APP_INTERFACE_SIMULATION_PEER_FAILED) {
        return context->last_result;
    }
    result = AppInterfaceSimulationPeer_EncodeSample(sample, payload);
    if (result != SENSOR_SAFE_OK) {
        return AppInterfaceSimulationPeer_Fail(context, result);
    }
    context->sample = *sample;
    context->last_result = SENSOR_SAFE_OK;
    return SENSOR_SAFE_OK;
}

/* 在计划SOF冻结载荷和CRC，完成时不能换样本。 */
SensorSafeResult AppInterfaceSimulationPeer_FreezeRuntimeAtSof(
    AppInterfaceSimulationPeer *context, uint64_t sof_ms)
{
    SensorSafeRuntimeReportFields fields;
    SensorSafeDm4Payload prepared_sample;
    SensorSafeResult result;
    uint8_t payload[SENSOR_SAFE_DM4_PAYLOAD_LEN];
    uint64_t complete_ms;
    uint64_t skipped;
    uint32_t sequence;
    uint32_t sample_counter;
    uint8_t exhausted;
    AppInterfaceSimulationFrame encoded;
    if (context == NULL) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    if (context->initialized != 1U) { return SENSOR_SAFE_STATE_ERROR; }
    result = AppInterfaceSimulationPeer_ObserveTime(context, sof_ms);
    if (result != SENSOR_SAFE_OK) { return result; }
    if (context->state == APP_INTERFACE_SIMULATION_PEER_FAILED) {
        return context->last_result;
    }
    if (context->state != APP_INTERFACE_SIMULATION_PEER_STREAMING) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    if (context->runtime_pending != 0U) { return SENSOR_SAFE_BUSY; }
    if (context->sequence_exhausted != 0U) {
        return AppInterfaceSimulationPeer_Fail(context, SENSOR_SAFE_SEQUENCE_EXHAUSTED);
    }
    if ((sof_ms < context->next_sof_ms) ||
        (((sof_ms - context->next_sof_ms) % context->config.report_period_ms) != 0U)) {
        return AppInterfaceSimulationPeer_Fail(context, SENSOR_SAFE_STATE_ERROR);
    }
    if (sof_ms >= (UINT64_MAX - APP_INTERFACE_SIMULATION_RUNTIME_WIRE_MS)) {
        return AppInterfaceSimulationPeer_Fail(context, SENSOR_SAFE_DEADLINE_EXPIRED);
    }
    complete_ms = sof_ms + APP_INTERFACE_SIMULATION_RUNTIME_WIRE_MS;
    skipped = (sof_ms - context->next_sof_ms) / context->config.report_period_ms;
    if ((skipped > (SENSOR_SAFE_RUNTIME_SEQUENCE_MAX_NORMAL - context->stream_seq)) ||
        (skipped > (SENSOR_SAFE_RUNTIME_SEQUENCE_MAX_NORMAL - context->sample_counter))) {
        return AppInterfaceSimulationPeer_Fail(context, SENSOR_SAFE_SEQUENCE_EXHAUSTED);
    }
    sequence = context->stream_seq + (uint32_t)skipped;
    sample_counter = context->sample_counter + (uint32_t)skipped;
    exhausted = (uint8_t)((sequence == SENSOR_SAFE_RUNTIME_SEQUENCE_MAX_NORMAL) ||
        (sample_counter == SENSOR_SAFE_RUNTIME_SEQUENCE_MAX_NORMAL));
    if ((exhausted == 0U) &&
        (sof_ms >= (UINT64_MAX - context->config.report_period_ms))) {
        return AppInterfaceSimulationPeer_Fail(context, SENSOR_SAFE_DEADLINE_EXPIRED);
    }
    (void)memset(&fields, 0, sizeof(fields));
    fields.src_id = context->config.sensor_address;
    fields.dst_id = SENSOR_SAFE_CPU2_ADDRESS;
    fields.profile_key = context->config.key;
    fields.session_id = context->session_id;
    fields.stream_seq = sequence;
    fields.sample_counter = sample_counter;
    /* 模型样本以发送起点计时，接收SOF是首字节完成捕获；远端年龄含2ms量化偏移，使接收SOF减年龄仍指向同一位置/频率采样时刻。其余线传时间按SensorSafeMonitor_Publish计本地年龄。 */
    fields.data_age_ms = APP_INTERFACE_SIMULATION_FIRST_BYTE_MS;
    fields.profile_config_crc32 = context->config.profile_config_crc32;
    fields.safety_param_crc32 = context->config.safety_param_crc32;
    fields.safety_status = SENSOR_SAFE_STATUS_ALLOWED_MASK;
    /* 同一SOF样本先映射R02再编码；诊断帧仍发送，交接收链撤销快照。 */
    prepared_sample = context->sample;
    result = SensorSafeProfileDm4_ApplyStatus(&prepared_sample,
        fields.profile_key.safety_function_id, &fields.safety_status, &fields.safety_diag);
    if (result == SENSOR_SAFE_OK) {
        result = SensorSafeProfileDm4_EncodePayload(&prepared_sample, payload);
    }
    if (result != SENSOR_SAFE_OK) {
        return AppInterfaceSimulationPeer_Fail(context, result);
    }
    fields.profile_payload = payload;
    fields.profile_payload_len = SENSOR_SAFE_DM4_PAYLOAD_LEN;
    (void)memset(&encoded, 0, sizeof(encoded));
    result = SensorSafeFrame_EncodeRuntimeReport(&fields, encoded.bytes,
        sizeof(encoded.bytes), &encoded.length);
    if ((result != SENSOR_SAFE_OK) || (encoded.length != SENSOR_SAFE_DM4_FRAME_LEN)) {
        return AppInterfaceSimulationPeer_Fail(context,
            (result == SENSOR_SAFE_OK) ? SENSOR_SAFE_BAD_LENGTH : result);
    }
    encoded.sof_ms = sof_ms;
    encoded.complete_ms = complete_ms;
    context->pending_runtime = encoded;
    context->runtime_pending = 1U;
    context->sequence_exhausted = exhausted;
    if (exhausted == 0U) {
        context->stream_seq = sequence + 1U;
        context->sample_counter = sample_counter + 1U;
        context->next_sof_ms = sof_ms + context->config.report_period_ms;
    }
    context->last_result = SENSOR_SAFE_OK;
    return SENSOR_SAFE_OK;
}

/* 只交付一帧已完整传输的模型数据，不提前送入。 */
SensorSafeResult AppInterfaceSimulationPeer_TakeRuntime(
    AppInterfaceSimulationPeer *context, uint64_t now_ms,
    AppInterfaceSimulationFrame *frame)
{
    SensorSafeResult result;
    if (frame != NULL) { (void)memset(frame, 0, sizeof(*frame)); }
    if ((context == NULL) || (frame == NULL)) {
        return AppInterfaceSimulationPeer_Fail(context, SENSOR_SAFE_INVALID_ARGUMENT);
    }
    if (context->initialized != 1U) { return SENSOR_SAFE_STATE_ERROR; }
    result = AppInterfaceSimulationPeer_ObserveTime(context, now_ms);
    if (result != SENSOR_SAFE_OK) { return result; }
    if (context->state == APP_INTERFACE_SIMULATION_PEER_FAILED) {
        return context->last_result;
    }
    if ((context->state != APP_INTERFACE_SIMULATION_PEER_STREAMING) ||
        (context->runtime_pending == 0U) ||
        (now_ms < context->pending_runtime.complete_ms)) {
        return SENSOR_SAFE_TIMEOUT;
    }
    *frame = context->pending_runtime;
    context->runtime_pending = 0U;
    (void)memset(&context->pending_runtime, 0, sizeof(context->pending_runtime));
    context->last_result = SENSOR_SAFE_OK;
    return SENSOR_SAFE_OK;
}

/* 仅停止RAM对端流，不能作为实际释放证明。 */
SensorSafeResult AppInterfaceSimulationPeer_Stop(AppInterfaceSimulationPeer *context)
{
    if (context == NULL) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    if (context->initialized != 1U) { return SENSOR_SAFE_STATE_ERROR; }
    context->next_sof_ms = 0U;
    context->runtime_pending = 0U;
    (void)memset(&context->pending_runtime, 0, sizeof(context->pending_runtime));
    if (context->state != APP_INTERFACE_SIMULATION_PEER_FAILED) {
        context->state = APP_INTERFACE_SIMULATION_PEER_STOPPED;
        context->last_result = SENSOR_SAFE_OK;
    }
    return SENSOR_SAFE_OK;
}


/* 传输轮询只观察同一时钟，不替调用者推进时间，也不阻塞等待未来帧。 */
static SensorSafeResult PeerTransport_Time(AppInterfaceSimulationPeer *context, uint64_t *now_ms)
{
    if (context == NULL || now_ms == NULL || context->initialized != 1U ||
        context->transport_bound != 1U || context->transport_clock == NULL ||
        context->transport_clock(context->transport_clock_context, now_ms) != 1U ||
        *now_ms == UINT64_MAX || (context->transport_clock_seen != 0U &&
        *now_ms < context->transport_now_ms)) { return SENSOR_SAFE_STATE_ERROR; }
    context->transport_now_ms = *now_ms; context->transport_clock_seen = 1U;
    return SENSOR_SAFE_OK;
}

/* 共用SensorSafe发送回调；受理只排原字节，完整请求的线时到达后才交对端处理。 */
static SensorSafeResult PeerTransport_Send(SensorSafeTransportPlatformContext *opaque,
    const uint8_t *frame, size_t length)
{
    AppInterfaceSimulationPeer *context = (AppInterfaceSimulationPeer *)opaque;
    uint64_t now_ms = 0U, wire_ms;
    SensorSafeResult result = PeerTransport_Time(context, &now_ms);
    if (result != SENSOR_SAFE_OK) { return result; }
    if (frame == NULL || length == 0U || length > sizeof(context->transport_request)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if (context->state == APP_INTERFACE_SIMULATION_PEER_FAILED) { return context->last_result; }
    if (context->transport_request_pending != 0U || context->transport_response_pending != 0U) {
        return SENSOR_SAFE_BUSY;
    }
    wire_ms = ((uint64_t)length * 10U * 1000U + APP_INTERFACE_SIMULATION_BAUDRATE - 1U) /
        APP_INTERFACE_SIMULATION_BAUDRATE;
    if (now_ms >= UINT64_MAX - wire_ms) { return SENSOR_SAFE_DEADLINE_EXPIRED; }
    (void)memcpy(context->transport_request, frame, length);
    context->transport_request_len = length;
    context->transport_request_complete_ms = now_ms + wire_ms;
    context->transport_request_pending = 1U;
    return SENSOR_SAFE_OK;
}

/* 完整控制帧沿既有对端编解码；失败不伪造响应，也不重新生成同一请求。 */
SensorSafeResult AppInterfaceSimulationPeer_TakeControl(AppInterfaceSimulationPeer *context,
    uint64_t now_ms, AppInterfaceSimulationFrame *frame)
{
    SensorSafeResult result;
    if (frame != NULL) { (void)memset(frame, 0, sizeof(*frame)); }
    if (context == NULL || frame == NULL) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    if (context->initialized != 1U || context->transport_bound != 1U || now_ms == UINT64_MAX ||
        (context->transport_clock_seen != 0U && now_ms < context->transport_now_ms)) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    context->transport_now_ms = now_ms; context->transport_clock_seen = 1U;
    /* 对端可能在生成错误响应后锁存失败；已排入线上的响应仍须按原完整线时交付，不能被本地失败标志截断。 */
    if (context->state == APP_INTERFACE_SIMULATION_PEER_FAILED &&
        context->transport_response_pending == 0U) { return context->last_result; }
    if (context->transport_request_pending != 0U && now_ms >= context->transport_request_complete_ms) {
        context->transport_request_pending = 0U;
        result = AppInterfaceSimulationPeer_HandleControl(context, context->transport_request,
            context->transport_request_len, context->transport_request_complete_ms, &context->transport_response);
        if (result != SENSOR_SAFE_OK) { return result; }
        context->transport_response_pending = 1U;
    }
    if (context->transport_response_pending == 0U || now_ms < context->transport_response.complete_ms) {
        return SENSOR_SAFE_TIMEOUT;
    }
    *frame = context->transport_response;
    context->transport_received = *frame;
    context->transport_response_pending = 0U;
    return SENSOR_SAFE_OK;
}

/* 控制优先；运行帧SOF冻结样本和CRC，迟到轮询按实际线计划跳帧，不把轮询时刻伪装为采样时刻。 */
SensorSafeResult AppInterfaceSimulationPeer_TakeFrame(AppInterfaceSimulationPeer *context,
    uint64_t now_ms, AppInterfaceSimulationFrame *frame)
{
    uint64_t sof_ms;
    SensorSafeResult result = AppInterfaceSimulationPeer_TakeControl(context, now_ms, frame);
    if (result != SENSOR_SAFE_TIMEOUT) { return result; }
    if (context->transport_request_pending != 0U || context->transport_response_pending != 0U ||
        context->state != APP_INTERFACE_SIMULATION_PEER_STREAMING) { return SENSOR_SAFE_TIMEOUT; }
    if (context->runtime_pending == 0U && context->next_sof_ms <= now_ms) {
        sof_ms = context->next_sof_ms + ((now_ms - context->next_sof_ms) /
            context->config.report_period_ms) * context->config.report_period_ms;
        result = AppInterfaceSimulationPeer_FreezeRuntimeAtSof(context, sof_ms);
        if (result != SENSOR_SAFE_OK) { return result; }
    }
    if (context->runtime_pending == 0U || now_ms < context->pending_runtime.complete_ms) {
        return SENSOR_SAFE_TIMEOUT;
    }
    /* 对端时间以这帧实际完成为锚；调用者迟到不改变已冻结帧的原始时间。 */
    result = AppInterfaceSimulationPeer_TakeRuntime(context, context->pending_runtime.complete_ms, frame);
    if (result == SENSOR_SAFE_OK) { context->transport_received = *frame; }
    return result;
}

/* 通用Receive只交控制响应；异步运行字节由TakeFrame或原SOF冻结调用链接入。 */
static SensorSafeResult PeerTransport_Receive(SensorSafeTransportPlatformContext *opaque,
    uint8_t *bytes, size_t capacity, size_t *length, uint32_t timeout_ms)
{
    AppInterfaceSimulationPeer *context = (AppInterfaceSimulationPeer *)opaque;
    AppInterfaceSimulationFrame frame = {0};
    uint64_t now_ms = 0U;
    SensorSafeResult result;
    if (length != NULL) { *length = 0U; }
    if (bytes == NULL || length == NULL || timeout_ms == 0U || capacity < SENSOR_SAFE_CTRL_MAX_FRAME_LEN) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    result = PeerTransport_Time(context, &now_ms);
    if (result != SENSOR_SAFE_OK) { return result; }
    result = AppInterfaceSimulationPeer_TakeControl(context, now_ms, &frame);
    if (result != SENSOR_SAFE_OK) { return result; }
    (void)memcpy(bytes, frame.bytes, frame.length); *length = frame.length;
    return SENSOR_SAFE_OK;
}

/* 绑定已有对端到同一通用传输接口；没有硬件、普通票或生产准入的替代物。 */
SensorSafeResult AppInterfaceSimulationPeer_BindTransport(AppInterfaceSimulationPeer *context,
    uint8_t (*clock)(void *, uint64_t *), void *clock_context, SensorSafeTransportOps *ops)
{
    if (ops != NULL) { (void)memset(ops, 0, sizeof(*ops)); }
    if (context == NULL || ops == NULL || clock == NULL || context->initialized != 1U ||
        context->transport_bound != 0U || context->state != APP_INTERFACE_SIMULATION_PEER_UNIDENTIFIED) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    context->transport_clock = clock; context->transport_clock_context = clock_context;
    context->transport_bound = 1U;
    ops->send = PeerTransport_Send; ops->receive = PeerTransport_Receive;
    ops->platform_context = (SensorSafeTransportPlatformContext *)context;
    return SENSOR_SAFE_OK;
}

#endif
