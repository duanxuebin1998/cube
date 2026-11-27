/*
 * 模块职责：实现传感器安全通信协议 控制帧、运行帧和固定控制负载编解码。
 * 完整性边界：CRC32C 从偏移 2 的 frame_type 覆盖到负载末字节，不覆盖 SOF 和 CRC 字段。
 * 防御约束：长度、版本、命令、保留字段和固定负载必须全部通过后才返回解码视图。
 */
#include "Core/sensor_safe_frame.h"

#include <string.h>

#include "Core/sensor_safe_crc32c.h"

/*
 * 函数用途：按小端读取 16 位无符号整数。
 * 调用场景：控制帧、运行帧和固定负载逐字段解码。
 * 关键约束：调用方保证至少有两个可读字节；禁止未对齐指针强制转换。
 */
static uint16_t SensorSafeFrame_ReadU16(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8U));
}

/*
 * 函数用途：按小端读取 32 位无符号整数。
 * 调用场景：解码序号、摘要、计数器和 CRC 字段。
 * 关键约束：调用方保证至少有四个可读字节；禁止依赖目标机对齐和端序。
 */
static uint32_t SensorSafeFrame_ReadU32(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8U) |
           ((uint32_t)data[2] << 16U) |
           ((uint32_t)data[3] << 24U);
}

/*
 * 函数用途：按小端读取 64 位会话标识。
 * 调用场景：控制帧和运行帧公共头解码。
 * 关键约束：调用方保证至少有八个可读字节；结果不做会话有效性判定。
 */
static uint64_t SensorSafeFrame_ReadU64(const uint8_t *data)
{
    return (uint64_t)SensorSafeFrame_ReadU32(data) |
           ((uint64_t)SensorSafeFrame_ReadU32(&data[4]) << 32U);
}

/*
 * 函数用途：按小端写入 16 位无符号整数。
 * 调用场景：控制帧、运行帧和固定负载逐字段编码。
 * 关键约束：调用方保证至少有两个可写字节；禁止未对齐指针强制转换。
 */
static void SensorSafeFrame_WriteU16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)(value & 0xFFU);
    data[1] = (uint8_t)(value >> 8U);
}

/*
 * 函数用途：按小端写入 32 位无符号整数。
 * 调用场景：编码序号、摘要、计数器和 CRC 字段。
 * 关键约束：调用方保证至少有四个可写字节；结果固定为协议小端序。
 */
static void SensorSafeFrame_WriteU32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)(value & 0xFFU);
    data[1] = (uint8_t)((value >> 8U) & 0xFFU);
    data[2] = (uint8_t)((value >> 16U) & 0xFFU);
    data[3] = (uint8_t)(value >> 24U);
}

/*
 * 函数用途：按小端写入 64 位会话标识。
 * 调用场景：控制帧和运行帧公共头编码。
 * 关键约束：调用方保证至少有八个可写字节；不在此处生成或修改会话值。
 */
static void SensorSafeFrame_WriteU64(uint8_t *data, uint64_t value)
{
    SensorSafeFrame_WriteU32(data, (uint32_t)(value & 0xFFFFFFFFULL));
    SensorSafeFrame_WriteU32(&data[4], (uint32_t)(value >> 32U));
}

/*
 * 函数用途：判断控制命令是否属于 SensorSafe 冻结命令集合。
 * 调用场景：计算固定负载长度和校验控制字段前调用。
 * 关键约束：未知命令必须返回否，不能按相近命令或负载长度猜测。
 */
static uint8_t SensorSafeFrame_IsKnownCommand(uint8_t command)
{
    return (((command == (uint8_t)SENSOR_SAFE_CMD_HELLO) ||
                     (command == (uint8_t)SENSOR_SAFE_CMD_START_STREAM) ||
                     (command == (uint8_t)SENSOR_SAFE_CMD_STOP_STREAM)) ? 1U : 0U);
}

/*
 * 函数用途：根据方向、命令和结果码取得唯一合法控制负载长度。
 * 调用场景：控制帧编码和解码共用字段校验时调用。
 * 关键约束：失败响应必须是空负载，未知命令、帧类型或结果码立即拒绝。
 */
static SensorSafeResult SensorSafeFrame_GetExpectedControlPayloadLength(
    const SensorSafeControlFields *fields, uint8_t wire_version,
    uint8_t *expected_len)
{
    if ((fields == NULL) || (expected_len == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    /* 未知命令没有可推导的负载语义，必须在解析任何负载前拒绝。 */
    if (SensorSafeFrame_IsKnownCommand(fields->command) == 0U) {
        return SENSOR_SAFE_BAD_COMMAND;
    }
    if (fields->frame_type == SENSOR_SAFE_CTRL_REQ_FRAME_TYPE) {
        if (fields->result_code != (uint8_t)SENSOR_SAFE_WIRE_OK) {
            return SENSOR_SAFE_BAD_RESULT_CODE;
        }
        if (fields->command == (uint8_t)SENSOR_SAFE_CMD_HELLO) {
            *expected_len = SENSOR_SAFE_HELLO_REQ_PAYLOAD_LEN;
        } else if (fields->command == (uint8_t)SENSOR_SAFE_CMD_START_STREAM) {
            *expected_len = SENSOR_SAFE_START_PAYLOAD_LEN;
        } else {
            *expected_len = SENSOR_SAFE_STOP_PAYLOAD_LEN;
        }
        return SENSOR_SAFE_OK;
    }
    /* 响应结果码同时决定负载长度；错误响应携带负载会造成状态歧义。 */
    if (fields->frame_type != SENSOR_SAFE_CTRL_RSP_FRAME_TYPE) {
        return SENSOR_SAFE_BAD_FRAME_TYPE;
    }
    if (fields->result_code > (uint8_t)SENSOR_SAFE_WIRE_RESERVED_NONZERO) {
        return SENSOR_SAFE_BAD_RESULT_CODE;
    }
    if (fields->result_code != (uint8_t)SENSOR_SAFE_WIRE_OK) {
        *expected_len = 0U;
    } else if (fields->command == (uint8_t)SENSOR_SAFE_CMD_HELLO) {
        *expected_len = (wire_version == SENSOR_SAFE_SSC1_WIRE_VERSION) ?
            SENSOR_SAFE_SSC1_HELLO_RSP_PAYLOAD_LEN : SENSOR_SAFE_HELLO_RSP_PAYLOAD_LEN;
    } else if (fields->command == (uint8_t)SENSOR_SAFE_CMD_START_STREAM) {
        *expected_len = SENSOR_SAFE_START_PAYLOAD_LEN;
    } else {
        *expected_len = SENSOR_SAFE_STOP_PAYLOAD_LEN;
    }
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：校验控制头、会话语义和固定负载组合。
 * 调用场景：控制帧编码前及 CRC 通过后的解码路径共用。
 * 关键约束：身份、序号、会话和负载必须全成或全败，不接受部分字段有效。
 */
static SensorSafeResult SensorSafeFrame_ValidateControlFields(
    const SensorSafeControlFields *fields, uint8_t wire_version)
{
    SensorSafeResult result;
    uint8_t expected_len = 0U;

    if (fields == NULL) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    /* 地址和事务号共同绑定唯一通信双方与事务，任一无效都不能继续验收。 */
    if ((fields->src_id == 0U) || (fields->dst_id == 0U) ||
        (fields->src_id == 0xFFU) || (fields->dst_id == 0xFFU) ||
        (fields->src_id == fields->dst_id)) {
        return SENSOR_SAFE_IDENTITY_CONFLICT;
    }
    if ((fields->transaction_seq == SENSOR_SAFE_TRANSACTION_SEQ_INVALID) ||
        (fields->transaction_seq == SENSOR_SAFE_TRANSACTION_SEQ_TERMINAL)) {
        return SENSOR_SAFE_BAD_TRANSACTION_SEQ;
    }
    result = SensorSafeFrame_GetExpectedControlPayloadLength(fields, wire_version, &expected_len);
    if (result != SENSOR_SAFE_OK) {
        return result;
    }
    if (fields->payload_len != expected_len) {
        return SENSOR_SAFE_BAD_LENGTH;
    }
    if ((fields->payload_len != 0U) && (fields->payload == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    /* HELLO 尚无会话，其它命令必须绑定既有会话，禁止混用会话形态。 */
    if (fields->frame_type == SENSOR_SAFE_CTRL_REQ_FRAME_TYPE) {
        if ((fields->command == (uint8_t)SENSOR_SAFE_CMD_HELLO) &&
            (fields->session_id != 0ULL)) {
            return SENSOR_SAFE_BAD_SESSION;
        }
        if ((fields->command != (uint8_t)SENSOR_SAFE_CMD_HELLO) &&
            (fields->session_id == 0ULL)) {
            return SENSOR_SAFE_BAD_SESSION;
        }
    } else if ((fields->result_code == (uint8_t)SENSOR_SAFE_WIRE_OK) &&
               (fields->session_id == 0ULL)) {
        return SENSOR_SAFE_BAD_SESSION;
    } else { /* No action. */ }

    /* 错误响应不得通过解析负载间接授权会话或活动流。 */
    if (fields->result_code != (uint8_t)SENSOR_SAFE_WIRE_OK) {
        return SENSOR_SAFE_OK;
    }
    if (fields->command == (uint8_t)SENSOR_SAFE_CMD_HELLO) {
        if (fields->frame_type == SENSOR_SAFE_CTRL_REQ_FRAME_TYPE) {
            SensorSafeHelloRequest hello_request;
            return SensorSafeFrame_DecodeHelloRequestPayload(fields->payload,
                                                               fields->payload_len,
                                                               &hello_request);
        }
        {
            SensorSafeHelloResponse hello_response;
            return (wire_version == SENSOR_SAFE_SSC1_WIRE_VERSION) ?
                SensorSafeFrame_DecodeSsc1HelloResponsePayload(fields->payload,
                    fields->payload_len, &hello_response) :
                SensorSafeFrame_DecodeHelloResponsePayload(fields->payload,
                    fields->payload_len, &hello_response);
        }
    }
    if (fields->command == (uint8_t)SENSOR_SAFE_CMD_START_STREAM) {
        SensorSafeStartPayload start_payload;
        return SensorSafeFrame_DecodeStartPayload(fields->payload,
                                                    fields->payload_len,
                                                    &start_payload);
    }
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：校验运行帧公共字段和允许的状态、诊断位。
 * 调用场景：运行帧编码前和 CRC 通过后的解码路径共用。
 * 关键约束：公共层不猜测具体 Profile 语义，保留位或非法标识一律失败关闭。
 */
static SensorSafeResult SensorSafeFrame_ValidateRuntimeReportFields(
    const SensorSafeRuntimeReportFields *fields)
{
    if (fields == NULL) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    /* 公共身份与 Profile 四元组必须完整，禁止靠帧长或默认值猜测来源。 */
    if ((fields->src_id == 0U) || (fields->dst_id == 0U) ||
        (fields->src_id == 0xFFU) || (fields->dst_id == 0xFFU) ||
        (fields->src_id == fields->dst_id)) {
        return SENSOR_SAFE_IDENTITY_CONFLICT;
    }
    if ((fields->profile_key.sensor_type == 0U) ||
        (fields->profile_key.sensor_type >= 0xF0U) ||
        (fields->profile_key.profile_id == 0U) ||
        (fields->profile_key.profile_version == 0U) ||
        (fields->profile_key.safety_function_id == 0U)) {
        return SENSOR_SAFE_BAD_PROFILE;
    }
    /* 会话、序号和载荷边界共同保证快报可唯一归属且可完整处理。 */
    if (fields->session_id == 0ULL) {
        return SENSOR_SAFE_BAD_SESSION;
    }
    if ((fields->stream_seq == SENSOR_SAFE_RUNTIME_SEQUENCE_TERMINAL) ||
        (fields->sample_counter == SENSOR_SAFE_RUNTIME_SEQUENCE_TERMINAL)) {
        return SENSOR_SAFE_SEQUENCE_EXHAUSTED;
    }
    if ((fields->stream_seq == SENSOR_SAFE_RUNTIME_SEQUENCE_INVALID) ||
        (fields->sample_counter == SENSOR_SAFE_RUNTIME_SEQUENCE_INVALID)) {
        return SENSOR_SAFE_BAD_SEQUENCE;
    }
    if (fields->profile_payload_len > SENSOR_SAFE_MAX_PROFILE_PAYLOAD_LEN) {
        return SENSOR_SAFE_BAD_LENGTH;
    }
    if ((fields->profile_payload_len != 0U) && (fields->profile_payload == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    /* 未定义状态或诊断位可能改变安全含义，因此不能按向前兼容忽略。 */
    if ((fields->safety_status & (uint16_t)(~SENSOR_SAFE_STATUS_ALLOWED_MASK)) != 0U) {
        return SENSOR_SAFE_BAD_RESERVED;
    }
    if ((fields->safety_diag & (uint16_t)(~SENSOR_SAFE_DIAG_ALLOWED_MASK)) != 0U) {
        return SENSOR_SAFE_BAD_RESERVED;
    }
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：从同步头后的长度字段读取候选整帧长度。
 * 调用场景：接收器积累到至少四字节后，用于决定还需等待多少字节。
 * 关键约束：这里只校验同步头、帧类型和长度范围；线格式版本由完整解码接口校验。
 */
SensorSafeResult SensorSafeFrame_PeekLength(const uint8_t *buffer,
                                                size_t available_len,
                                                uint8_t *frame_len)
{
    uint8_t candidate_len;

    if ((buffer == NULL) || (frame_len == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if (available_len < 4U) {
        return SENSOR_SAFE_BUFFER_TOO_SMALL;
    }
    if ((buffer[0] != SENSOR_SAFE_SOF0) || (buffer[1] != SENSOR_SAFE_SOF1)) {
        return SENSOR_SAFE_BAD_SOF;
    }
    candidate_len = buffer[SENSOR_SAFE_CTRL_OFFSET_FRAME_LEN];
    /* 这里只按现行帧类型限定候选长度；版本 0x01/未知版本在完整解码时拒绝。 */
    if ((buffer[SENSOR_SAFE_CTRL_OFFSET_FRAME_TYPE] ==
         SENSOR_SAFE_CTRL_REQ_FRAME_TYPE) ||
        (buffer[SENSOR_SAFE_CTRL_OFFSET_FRAME_TYPE] ==
         SENSOR_SAFE_CTRL_RSP_FRAME_TYPE)) {
        if ((candidate_len < SENSOR_SAFE_CTRL_MIN_FRAME_LEN) ||
            (candidate_len > SENSOR_SAFE_CTRL_MAX_FRAME_LEN)) {
            return SENSOR_SAFE_BAD_LENGTH;
        }
    } else if (buffer[SENSOR_SAFE_CTRL_OFFSET_FRAME_TYPE] ==
               SENSOR_SAFE_RUNTIME_REPORT_FRAME_TYPE) {
        if ((candidate_len < SENSOR_SAFE_RUNTIME_REPORT_MIN_FRAME_LEN) ||
            (candidate_len > SENSOR_SAFE_RUNTIME_REPORT_MAX_FRAME_LEN)) {
            return SENSOR_SAFE_BAD_LENGTH;
        }
    } else {
        return SENSOR_SAFE_BAD_FRAME_TYPE;
    }
    *frame_len = candidate_len;
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：把已校验的控制字段编码为完整 SensorSafe 控制帧。
 * 调用场景：客户端发送控制请求或传感器端生成控制响应时。
 * 关键约束：不接受长度或会话语义不一致的字段，编码成功后才发布实际帧长。
 */
static SensorSafeResult SensorSafeFrame_EncodeControlVersion(const SensorSafeControlFields *fields,
                                                   uint8_t *buffer,
                                                   size_t buffer_size,
                                                   size_t *encoded_len, uint8_t wire_version)
{
    SensorSafeResult result;
    size_t frame_len;
    uint32_t crc;

    if ((buffer == NULL) || (encoded_len == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    result = SensorSafeFrame_ValidateControlFields(fields, wire_version);
    if (result != SENSOR_SAFE_OK) {
        return result;
    }
    frame_len = SENSOR_SAFE_CTRL_HEADER_LEN + (size_t)fields->payload_len +
                SENSOR_SAFE_CRC_LEN;
    if ((frame_len > SENSOR_SAFE_CTRL_MAX_FRAME_LEN) || (buffer_size < frame_len)) {
        return SENSOR_SAFE_BUFFER_TOO_SMALL;
    }

    buffer[0] = SENSOR_SAFE_SOF0;
    buffer[1] = SENSOR_SAFE_SOF1;
    buffer[SENSOR_SAFE_CTRL_OFFSET_FRAME_TYPE] = fields->frame_type;
    buffer[SENSOR_SAFE_CTRL_OFFSET_FRAME_LEN] = (uint8_t)frame_len;
    buffer[SENSOR_SAFE_CTRL_OFFSET_SRC_ID] = fields->src_id;
    buffer[SENSOR_SAFE_CTRL_OFFSET_DST_ID] = fields->dst_id;
    buffer[SENSOR_SAFE_CTRL_OFFSET_WIRE_FORMAT_VERSION] = wire_version;
    buffer[SENSOR_SAFE_CTRL_OFFSET_COMMAND] = fields->command;
    SensorSafeFrame_WriteU16(&buffer[SENSOR_SAFE_CTRL_OFFSET_TRANSACTION_SEQ],
                               fields->transaction_seq);
    buffer[SENSOR_SAFE_CTRL_OFFSET_RESULT_CODE] = fields->result_code;
    buffer[SENSOR_SAFE_CTRL_OFFSET_RESERVED0] = 0U;
    SensorSafeFrame_WriteU64(&buffer[SENSOR_SAFE_CTRL_OFFSET_SESSION_ID],
                               fields->session_id);
    if (fields->payload_len != 0U) {
        (void)memmove(&buffer[SENSOR_SAFE_CTRL_OFFSET_PAYLOAD],
                      fields->payload,
                      fields->payload_len);
    }
    crc = SensorSafeCrc32c_Calculate(&buffer[SENSOR_SAFE_CTRL_OFFSET_FRAME_TYPE],
                                     frame_len - 2U - SENSOR_SAFE_CRC_LEN);
    SensorSafeFrame_WriteU32(&buffer[frame_len - SENSOR_SAFE_CRC_LEN], crc);
    *encoded_len = frame_len;
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：完整校验并解码一个 SensorSafe 控制帧。
 * 调用场景：接收器交付完整控制候选帧后调用。
 * 关键约束：先验收边界、CRC、版本和保留位，再写出解码视图；失败不得留下半有效结果。
 */
static SensorSafeResult SensorSafeFrame_DecodeControlVersion(const uint8_t *buffer,
                                                   size_t frame_len,
                                                   SensorSafeControlFrame *frame, uint8_t wire_version)
{
    SensorSafeControlFields fields;
    SensorSafeResult result;
    uint32_t expected_crc;
    uint32_t received_crc;

    if ((buffer == NULL) || (frame == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if ((frame_len < SENSOR_SAFE_CTRL_MIN_FRAME_LEN) ||
        (frame_len > SENSOR_SAFE_CTRL_MAX_FRAME_LEN)) {
        return SENSOR_SAFE_BAD_LENGTH;
    }
    if ((buffer[0] != SENSOR_SAFE_SOF0) || (buffer[1] != SENSOR_SAFE_SOF1)) {
        return SENSOR_SAFE_BAD_SOF;
    }
    if ((buffer[SENSOR_SAFE_CTRL_OFFSET_FRAME_TYPE] !=
         SENSOR_SAFE_CTRL_REQ_FRAME_TYPE) &&
        (buffer[SENSOR_SAFE_CTRL_OFFSET_FRAME_TYPE] !=
         SENSOR_SAFE_CTRL_RSP_FRAME_TYPE)) {
        return SENSOR_SAFE_BAD_FRAME_TYPE;
    }
    if (buffer[SENSOR_SAFE_CTRL_OFFSET_FRAME_LEN] != (uint8_t)frame_len) {
        return SENSOR_SAFE_BAD_LENGTH;
    }
    /* 先验收整帧 CRC，再解释版本、保留位和业务字段，避免发布损坏视图。 */
    received_crc = SensorSafeFrame_ReadU32(&buffer[frame_len - SENSOR_SAFE_CRC_LEN]);
    expected_crc = SensorSafeCrc32c_Calculate(&buffer[SENSOR_SAFE_CTRL_OFFSET_FRAME_TYPE],
                                              frame_len - 2U -
                                                  SENSOR_SAFE_CRC_LEN);
    if (received_crc != expected_crc) {
        return SENSOR_SAFE_BAD_CRC;
    }
    /* 线格式 0x01 已退役，未知版本和非零保留位均不得进入现行语义。 */
    if (buffer[SENSOR_SAFE_CTRL_OFFSET_WIRE_FORMAT_VERSION] !=
        wire_version) {
        return SENSOR_SAFE_BAD_WIRE_FORMAT_VERSION;
    }
    if (buffer[SENSOR_SAFE_CTRL_OFFSET_RESERVED0] != 0U) {
        return SENSOR_SAFE_BAD_RESERVED;
    }

    (void)memset(&fields, 0, sizeof(fields));
    fields.frame_type = buffer[SENSOR_SAFE_CTRL_OFFSET_FRAME_TYPE];
    fields.src_id = buffer[SENSOR_SAFE_CTRL_OFFSET_SRC_ID];
    fields.dst_id = buffer[SENSOR_SAFE_CTRL_OFFSET_DST_ID];
    fields.command = buffer[SENSOR_SAFE_CTRL_OFFSET_COMMAND];
    fields.transaction_seq =
        SensorSafeFrame_ReadU16(&buffer[SENSOR_SAFE_CTRL_OFFSET_TRANSACTION_SEQ]);
    fields.result_code = buffer[SENSOR_SAFE_CTRL_OFFSET_RESULT_CODE];
    fields.session_id = SensorSafeFrame_ReadU64(
        &buffer[SENSOR_SAFE_CTRL_OFFSET_SESSION_ID]);
    fields.payload_len = (uint8_t)(frame_len - SENSOR_SAFE_CTRL_HEADER_LEN -
                                   SENSOR_SAFE_CRC_LEN);
    if (fields.payload_len == 0U) {
        fields.payload = NULL;
    } else {
        fields.payload = &buffer[SENSOR_SAFE_CTRL_OFFSET_PAYLOAD];
    }
    result = SensorSafeFrame_ValidateControlFields(&fields, wire_version);
    if (result != SENSOR_SAFE_OK) {
        return result;
    }

    frame->fields = fields;
    frame->frame_len = (uint8_t)frame_len;
    frame->received_crc32c = received_crc;
    return SENSOR_SAFE_OK;
}

/* 原0x02调用与显式SSC1调用共用边界校验，各自严格匹配自己的版本。 */
SensorSafeResult SensorSafeFrame_EncodeControl(const SensorSafeControlFields *fields,
    uint8_t *buffer, size_t buffer_size, size_t *encoded_len)
{
    return SensorSafeFrame_EncodeControlVersion(fields, buffer, buffer_size, encoded_len,
        SENSOR_SAFE_WIRE_FORMAT_VERSION);
}

SensorSafeResult SensorSafeFrame_DecodeControl(const uint8_t *buffer,
    size_t frame_len, SensorSafeControlFrame *frame)
{
    return SensorSafeFrame_DecodeControlVersion(buffer, frame_len, frame,
        SENSOR_SAFE_WIRE_FORMAT_VERSION);
}

SensorSafeResult SensorSafeFrame_EncodeSsc1Control(const SensorSafeControlFields *fields,
    uint8_t *buffer, size_t buffer_size, size_t *encoded_len)
{
    return SensorSafeFrame_EncodeControlVersion(fields, buffer, buffer_size, encoded_len,
        SENSOR_SAFE_SSC1_WIRE_VERSION);
}

SensorSafeResult SensorSafeFrame_DecodeSsc1Control(const uint8_t *buffer,
    size_t frame_len, SensorSafeControlFrame *frame)
{
    return SensorSafeFrame_DecodeControlVersion(buffer, frame_len, frame,
        SENSOR_SAFE_SSC1_WIRE_VERSION);
}

/*
 * 函数用途：把公共运行字段和固定 Profile 载荷编码为完整运行帧。
 * 调用场景：传感器端从同一采样快照生成周期快报时。
 * 关键约束：公共字段必须先通过门禁，Profile 载荷长度不得超过协议上限。
 */
SensorSafeResult SensorSafeFrame_EncodeRuntimeReport(const SensorSafeRuntimeReportFields *fields,
                                                  uint8_t *buffer,
                                                  size_t buffer_size,
                                                  size_t *encoded_len)
{
    SensorSafeResult result;
    size_t frame_len;
    uint32_t crc;

    if ((buffer == NULL) || (encoded_len == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    result = SensorSafeFrame_ValidateRuntimeReportFields(fields);
    if (result != SENSOR_SAFE_OK) {
        return result;
    }
    frame_len = SENSOR_SAFE_RUNTIME_REPORT_HEADER_LEN + (size_t)fields->profile_payload_len +
                SENSOR_SAFE_CRC_LEN;
    if ((frame_len > SENSOR_SAFE_RUNTIME_REPORT_MAX_FRAME_LEN) || (buffer_size < frame_len)) {
        return SENSOR_SAFE_BUFFER_TOO_SMALL;
    }

    buffer[0] = SENSOR_SAFE_SOF0;
    buffer[1] = SENSOR_SAFE_SOF1;
    buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_FRAME_TYPE] = SENSOR_SAFE_RUNTIME_REPORT_FRAME_TYPE;
    buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_FRAME_LEN] = (uint8_t)frame_len;
    buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_SRC_ID] = fields->src_id;
    buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_DST_ID] = fields->dst_id;
    buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_WIRE_FORMAT_VERSION] = SENSOR_SAFE_WIRE_FORMAT_VERSION;
    buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_SENSOR_TYPE] = fields->profile_key.sensor_type;
    buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_PROFILE_ID] = fields->profile_key.profile_id;
    buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_PROFILE_VERSION] =
        fields->profile_key.profile_version;
    buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_SAFETY_FUNCTION] =
        fields->profile_key.safety_function_id;
    buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_HEADER_FLAGS] = 0U;
    SensorSafeFrame_WriteU64(&buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_SESSION_ID],
                               fields->session_id);
    SensorSafeFrame_WriteU32(&buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_STREAM_SEQ],
                               fields->stream_seq);
    SensorSafeFrame_WriteU32(&buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_SAMPLE_COUNTER],
                               fields->sample_counter);
    SensorSafeFrame_WriteU16(&buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_DATA_AGE_MS],
                               fields->data_age_ms);
    SensorSafeFrame_WriteU16(&buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_RESERVED0], 0U);
    SensorSafeFrame_WriteU32(&buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_PROFILE_CONFIG],
                               fields->profile_config_crc32);
    SensorSafeFrame_WriteU32(&buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_SAFETY_PARAM],
                               fields->safety_param_crc32);
    SensorSafeFrame_WriteU16(&buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_SAFETY_STATUS],
                               fields->safety_status);
    SensorSafeFrame_WriteU16(&buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_SAFETY_DIAG],
                               fields->safety_diag);
    if (fields->profile_payload_len != 0U) {
        (void)memmove(&buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_PROFILE_PAYLOAD],
                      fields->profile_payload,
                      fields->profile_payload_len);
    }
    crc = SensorSafeCrc32c_Calculate(&buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_FRAME_TYPE],
                                     frame_len - 2U - SENSOR_SAFE_CRC_LEN);
    SensorSafeFrame_WriteU32(&buffer[frame_len - SENSOR_SAFE_CRC_LEN], crc);
    *encoded_len = frame_len;
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：完整校验并解码运行帧公共头与原始 Profile 载荷视图。
 * 调用场景：服务层收到完整周期快报后、查找 Profile 契约之前调用。
 * 关键约束：CRC、版本、保留位和公共字段任一失败都不得交付载荷，业务门禁由 Profile 层继续执行。
 */
static SensorSafeResult SensorSafeFrame_DecodeRuntimeReportVersion(
    const uint8_t *buffer, size_t frame_len, SensorSafeRuntimeReport *frame,
    uint8_t wire_format_version)
{
    SensorSafeRuntimeReportFields fields;
    SensorSafeResult result;
    uint32_t expected_crc;
    uint32_t received_crc;

    if ((buffer == NULL) || (frame == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if ((frame_len < SENSOR_SAFE_RUNTIME_REPORT_MIN_FRAME_LEN) ||
        (frame_len > SENSOR_SAFE_RUNTIME_REPORT_MAX_FRAME_LEN)) {
        return SENSOR_SAFE_BAD_LENGTH;
    }
    if ((buffer[0] != SENSOR_SAFE_SOF0) || (buffer[1] != SENSOR_SAFE_SOF1)) {
        return SENSOR_SAFE_BAD_SOF;
    }
    if (buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_FRAME_TYPE] !=
        SENSOR_SAFE_RUNTIME_REPORT_FRAME_TYPE) {
        return SENSOR_SAFE_BAD_FRAME_TYPE;
    }
    if (buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_FRAME_LEN] != (uint8_t)frame_len) {
        return SENSOR_SAFE_BAD_LENGTH;
    }
    /* 先验收整帧 CRC，再解释版本、保留位和 Profile 公共字段。 */
    received_crc = SensorSafeFrame_ReadU32(&buffer[frame_len - SENSOR_SAFE_CRC_LEN]);
    expected_crc = SensorSafeCrc32c_Calculate(&buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_FRAME_TYPE],
                                              frame_len - 2U -
                                                  SENSOR_SAFE_CRC_LEN);
    if (received_crc != expected_crc) {
        return SENSOR_SAFE_BAD_CRC;
    }
    /* 线格式 0x01 已退役，未知版本和任一非零保留字段均失败关闭。 */
    if (buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_WIRE_FORMAT_VERSION] !=
        wire_format_version) {
        return SENSOR_SAFE_BAD_WIRE_FORMAT_VERSION;
    }
    if ((buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_HEADER_FLAGS] != 0U) ||
        (SensorSafeFrame_ReadU16(&buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_RESERVED0]) != 0U)) {
        return SENSOR_SAFE_BAD_RESERVED;
    }

    (void)memset(&fields, 0, sizeof(fields));
    fields.src_id = buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_SRC_ID];
    fields.dst_id = buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_DST_ID];
    fields.profile_key.sensor_type = buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_SENSOR_TYPE];
    fields.profile_key.profile_id = buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_PROFILE_ID];
    fields.profile_key.profile_version =
        buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_PROFILE_VERSION];
    fields.profile_key.safety_function_id =
        buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_SAFETY_FUNCTION];
    fields.session_id = SensorSafeFrame_ReadU64(
        &buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_SESSION_ID]);
    fields.stream_seq = SensorSafeFrame_ReadU32(
        &buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_STREAM_SEQ]);
    fields.sample_counter = SensorSafeFrame_ReadU32(
        &buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_SAMPLE_COUNTER]);
    fields.data_age_ms = SensorSafeFrame_ReadU16(
        &buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_DATA_AGE_MS]);
    fields.profile_config_crc32 = SensorSafeFrame_ReadU32(
        &buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_PROFILE_CONFIG]);
    fields.safety_param_crc32 = SensorSafeFrame_ReadU32(
        &buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_SAFETY_PARAM]);
    fields.safety_status = SensorSafeFrame_ReadU16(
        &buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_SAFETY_STATUS]);
    fields.safety_diag = SensorSafeFrame_ReadU16(
        &buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_SAFETY_DIAG]);
    fields.profile_payload_len = (uint8_t)(frame_len -
                                           SENSOR_SAFE_RUNTIME_REPORT_HEADER_LEN -
                                           SENSOR_SAFE_CRC_LEN);
    if (fields.profile_payload_len == 0U) {
        fields.profile_payload = NULL;
    } else {
        fields.profile_payload = &buffer[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_PROFILE_PAYLOAD];
    }
    result = SensorSafeFrame_ValidateRuntimeReportFields(&fields);
    if (result != SENSOR_SAFE_OK) {
        return result;
    }

    frame->fields = fields;
    frame->frame_len = (uint8_t)frame_len;
    frame->received_crc32c = received_crc;
    return SENSOR_SAFE_OK;
}

/* 原有服务和测试继续只接受已绑定的0x02。 */
SensorSafeResult SensorSafeFrame_DecodeRuntimeReport(
    const uint8_t *buffer, size_t frame_len, SensorSafeRuntimeReport *frame)
{
    return SensorSafeFrame_DecodeRuntimeReportVersion(buffer, frame_len, frame,
        SENSOR_SAFE_WIRE_FORMAT_VERSION);
}

/* SSC1快报遵循同一公共报头和原始CRC，不授予端点或测量权限。 */
SensorSafeResult SensorSafeFrame_DecodeSsc1Runtime(
    const uint8_t *buffer, size_t frame_len, SensorSafeRuntimeReport *frame)
{
    return SensorSafeFrame_DecodeRuntimeReportVersion(buffer, frame_len, frame,
        SENSOR_SAFE_SSC1_WIRE_VERSION);
}

/*
 * 函数用途：编码 HELLO 请求的固定负载。
 * 调用场景：客户端以已持久化的非零 host_nonce 发起新会话时。
 * 关键约束：负载版本固定，能力保留位必须为零，不生成或修正 host_nonce。
 */
SensorSafeResult SensorSafeFrame_EncodeHelloRequestPayload(
    const SensorSafeHelloRequest *payload,
    uint8_t buffer[SENSOR_SAFE_HELLO_REQ_PAYLOAD_LEN])
{
    if ((payload == NULL) || (buffer == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if (payload->payload_version != SENSOR_SAFE_PAYLOAD_VERSION) {
        return SENSOR_SAFE_BAD_WIRE_FORMAT_VERSION;
    }
    if ((payload->expected_sensor_type == 0U) ||
        (payload->expected_sensor_type >= 0xF0U)) {
        return SENSOR_SAFE_BAD_PROFILE;
    }
    if (payload->host_nonce == 0U) {
        return SENSOR_SAFE_BAD_SESSION;
    }
    (void)memset(buffer, 0, SENSOR_SAFE_HELLO_REQ_PAYLOAD_LEN);
    buffer[0] = payload->payload_version;
    buffer[1] = payload->expected_sensor_type;
    SensorSafeFrame_WriteU32(&buffer[4], payload->host_nonce);
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：解码并校验 HELLO 请求的固定负载。
 * 调用场景：传感器端完整验收 HELLO 控制帧后调用。
 * 关键约束：长度、版本、非零 host_nonce 和能力保留位必须全部通过。
 */
SensorSafeResult SensorSafeFrame_DecodeHelloRequestPayload(
    const uint8_t *buffer,
    size_t payload_len,
    SensorSafeHelloRequest *payload)
{
    if ((buffer == NULL) || (payload == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if (payload_len != SENSOR_SAFE_HELLO_REQ_PAYLOAD_LEN) {
        return SENSOR_SAFE_BAD_LENGTH;
    }
    /* 固定负载版本、保留位和 host_nonce 共同定义 HELLO 请求，不能部分接受。 */
    if (buffer[0] != SENSOR_SAFE_PAYLOAD_VERSION) {
        return SENSOR_SAFE_BAD_WIRE_FORMAT_VERSION;
    }
    if ((buffer[1] == 0U) || (buffer[1] >= 0xF0U)) {
        return SENSOR_SAFE_BAD_PROFILE;
    }
    if (SensorSafeFrame_ReadU16(&buffer[2]) != 0U) {
        return SENSOR_SAFE_BAD_RESERVED;
    }
    if (SensorSafeFrame_ReadU32(&buffer[4]) == 0U) {
        return SENSOR_SAFE_BAD_SESSION;
    }
    payload->payload_version = buffer[0];
    payload->expected_sensor_type = buffer[1];
    payload->host_nonce = SensorSafeFrame_ReadU32(&buffer[4]);
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：编码 HELLO 成功响应的固定身份与会话负载。
 * 调用场景：传感器端完成身份、目录和会话建立后生成成功响应。
 * 关键约束：会话号、传感器身份和目录条目数必须有效，不在此处填补缺失字段。
 */
SensorSafeResult SensorSafeFrame_EncodeHelloResponsePayload(
    const SensorSafeHelloResponse *payload,
    uint8_t buffer[SENSOR_SAFE_HELLO_RSP_PAYLOAD_LEN])
{
    if ((payload == NULL) || (buffer == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if (payload->payload_version != SENSOR_SAFE_PAYLOAD_VERSION) {
        return SENSOR_SAFE_BAD_WIRE_FORMAT_VERSION;
    }
    if ((payload->sensor_type == 0U) || (payload->sensor_type >= 0xF0U)) {
        return SENSOR_SAFE_BAD_PROFILE;
    }
    if (payload->sensor_state != 0x01U) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    if (payload->device_id == 0ULL) {
        return SENSOR_SAFE_IDENTITY_CONFLICT;
    }
    (void)memset(buffer, 0, SENSOR_SAFE_HELLO_RSP_PAYLOAD_LEN);
    buffer[0] = payload->payload_version;
    buffer[1] = payload->sensor_type;
    buffer[2] = payload->sensor_state;
    SensorSafeFrame_WriteU64(&buffer[4], payload->device_id);
    SensorSafeFrame_WriteU32(&buffer[12], payload->profile_catalog_crc32);
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：解码并校验 HELLO 成功响应的固定负载。
 * 调用场景：客户端匹配 HELLO 响应后、建立端点会话之前调用。
 * 关键约束：任何身份、会话、版本或目录字段非法都必须拒绝整项响应。
 */
static SensorSafeResult SensorSafeFrame_DecodeHelloIdentity(
    const uint8_t *buffer,
    size_t payload_len,
    size_t expected_length,
    SensorSafeHelloResponse *payload)
{
    if ((buffer == NULL) || (payload == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if (payload_len != expected_length) {
        return SENSOR_SAFE_BAD_LENGTH;
    }
    /* 身份、状态、保留位和设备编号任一非法都不能建立部分有效会话。 */
    if (buffer[0] != SENSOR_SAFE_PAYLOAD_VERSION) {
        return SENSOR_SAFE_BAD_WIRE_FORMAT_VERSION;
    }
    if ((buffer[1] == 0U) || (buffer[1] >= 0xF0U)) {
        return SENSOR_SAFE_BAD_PROFILE;
    }
    if (buffer[2] != 0x01U) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    if (buffer[3] != 0U) {
        return SENSOR_SAFE_BAD_RESERVED;
    }
    if (SensorSafeFrame_ReadU64(&buffer[4]) == 0ULL) {
        return SENSOR_SAFE_IDENTITY_CONFLICT;
    }
    payload->payload_version = buffer[0];
    payload->sensor_type = buffer[1];
    payload->sensor_state = buffer[2];
    payload->device_id = SensorSafeFrame_ReadU64(&buffer[4]);
    payload->profile_catalog_crc32 = (expected_length == SENSOR_SAFE_HELLO_RSP_PAYLOAD_LEN) ?
        SensorSafeFrame_ReadU32(&buffer[12]) : 0U;
    return SENSOR_SAFE_OK;
}

/* 原 0x02 测试和模拟端点仍验收它们固定的目录字段及长度。 */
SensorSafeResult SensorSafeFrame_DecodeHelloResponsePayload(
    const uint8_t *buffer, size_t payload_len, SensorSafeHelloResponse *payload)
{
    return SensorSafeFrame_DecodeHelloIdentity(buffer, payload_len,
        SENSOR_SAFE_HELLO_RSP_PAYLOAD_LEN, payload);
}

/* SSC1 只取收到的身份字段；上层在 START 验收配置。 */
SensorSafeResult SensorSafeFrame_DecodeSsc1HelloResponsePayload(
    const uint8_t *buffer, size_t payload_len, SensorSafeHelloResponse *payload)
{
    return SensorSafeFrame_DecodeHelloIdentity(buffer, payload_len,
        SENSOR_SAFE_SSC1_HELLO_RSP_PAYLOAD_LEN, payload);
}

/*
 * 函数用途：编码 START_STREAM 请求或成功响应的 Profile 契约负载。
 * 调用场景：客户端申请活动流，或传感器端回显已接受契约时。
 * 关键约束：Profile 四元组和摘要由调用方先冻结确认，本函数不做隐式替换。
 */
SensorSafeResult SensorSafeFrame_EncodeStartPayload(
    const SensorSafeStartPayload *payload,
    uint8_t buffer[SENSOR_SAFE_START_PAYLOAD_LEN])
{
    if ((payload == NULL) || (buffer == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if (payload->payload_version != SENSOR_SAFE_PAYLOAD_VERSION) {
        return SENSOR_SAFE_BAD_WIRE_FORMAT_VERSION;
    }
    if ((payload->profile_id == 0U) || (payload->profile_version == 0U) ||
        (payload->safety_function_id == 0U)) {
        return SENSOR_SAFE_BAD_PROFILE;
    }
    buffer[0] = payload->payload_version;
    buffer[1] = payload->profile_id;
    buffer[2] = payload->profile_version;
    buffer[3] = payload->safety_function_id;
    SensorSafeFrame_WriteU32(&buffer[4], payload->profile_config_crc32);
    SensorSafeFrame_WriteU32(&buffer[8], payload->safety_param_crc32);
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：解码并校验 START_STREAM 固定 Profile 契约负载。
 * 调用场景：请求端或响应端完成控制帧校验后提取 START 语义。
 * 关键约束：长度、负载版本和 Profile 标识必须有效，摘要一致性由注册表继续核对。
 */
SensorSafeResult SensorSafeFrame_DecodeStartPayload(const uint8_t *buffer,
                                                        size_t payload_len,
                                                        SensorSafeStartPayload *payload)
{
    if ((buffer == NULL) || (payload == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if (payload_len != SENSOR_SAFE_START_PAYLOAD_LEN) {
        return SENSOR_SAFE_BAD_LENGTH;
    }
    /* 未知负载版本或空 Profile 标识没有冻结语义，必须拒绝整项 START。 */
    if (buffer[0] != SENSOR_SAFE_PAYLOAD_VERSION) {
        return SENSOR_SAFE_BAD_WIRE_FORMAT_VERSION;
    }
    if ((buffer[1] == 0U) || (buffer[2] == 0U) || (buffer[3] == 0U)) {
        return SENSOR_SAFE_BAD_PROFILE;
    }
    payload->payload_version = buffer[0];
    payload->profile_id = buffer[1];
    payload->profile_version = buffer[2];
    payload->safety_function_id = buffer[3];
    payload->profile_config_crc32 = SensorSafeFrame_ReadU32(&buffer[4]);
    payload->safety_param_crc32 = SensorSafeFrame_ReadU32(&buffer[8]);
    return SENSOR_SAFE_OK;
}
