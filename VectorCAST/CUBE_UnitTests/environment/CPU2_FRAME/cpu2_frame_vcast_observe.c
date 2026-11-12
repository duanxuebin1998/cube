/* Input/observation adapters contain no product-result comparisons. */
#include "cpu2_frame_vcast_observe.h"
#include "Core/sensor_safe_crc32c.h"
#include <string.h>

static Cpu2FrameLegacyObservation g_frame_observation;

static void Cpu2FrameCapture(uint64_t actual)
{
    if (g_frame_observation.count < 128U) {
        g_frame_observation.values[g_frame_observation.count] = actual;
    } else {
        g_frame_observation.overflow = 1U;
    }
    g_frame_observation.count++;
}

static Cpu2FrameCodecObservation Cpu2FrameObservation_Initialize(void)
{
    Cpu2FrameCodecObservation observation = {0};
    (void)memset(observation.bytes, 0xA6, sizeof(observation.bytes));
    observation.encoded_len = 999U;
    observation.peek_len = 0xA6U;
    return observation;
}

Cpu2FrameCodecObservation Cpu2FrameVcast_Peek(const uint8_t *buffer, size_t available_len, uint8_t nulls)
{
    Cpu2FrameCodecObservation observation = Cpu2FrameObservation_Initialize();
    observation.result = SensorSafeFrame_PeekLength((nulls & 1U) ? NULL : buffer,
        available_len, (nulls & 2U) ? NULL : &observation.peek_len);
    return observation;
}

Cpu2FrameCodecObservation Cpu2FrameVcast_EncodeControl(SensorSafeControlFields fields, size_t buffer_size, uint8_t nulls)
{
    Cpu2FrameCodecObservation observation = Cpu2FrameObservation_Initialize();
    observation.result = SensorSafeFrame_EncodeControl((nulls & 1U) ? NULL : &fields,
        (nulls & 2U) ? NULL : observation.bytes, buffer_size,
        (nulls & 4U) ? NULL : &observation.encoded_len);
    return observation;
}

Cpu2FrameCodecObservation Cpu2FrameVcast_EncodeRuntime(SensorSafeRuntimeReportFields fields, size_t buffer_size, uint8_t nulls)
{
    Cpu2FrameCodecObservation observation = Cpu2FrameObservation_Initialize();
    observation.result = SensorSafeFrame_EncodeRuntimeReport((nulls & 1U) ? NULL : &fields,
        (nulls & 2U) ? NULL : observation.bytes, buffer_size,
        (nulls & 4U) ? NULL : &observation.encoded_len);
    return observation;
}

Cpu2FrameCodecObservation Cpu2FrameVcast_DecodeControl(const uint8_t *buffer, size_t frame_len, uint8_t nulls)
{
    Cpu2FrameCodecObservation observation = Cpu2FrameObservation_Initialize();
    SensorSafeControlFrame decoded;
    (void)memset(&decoded, 0xA6, sizeof(decoded));
    observation.result = SensorSafeFrame_DecodeControl((nulls & 1U) ? NULL : buffer,
        frame_len, (nulls & 2U) ? NULL : &decoded);
    observation.frame_len = decoded.frame_len;
    observation.received_crc32c = decoded.received_crc32c;
    observation.src_id = decoded.fields.src_id;
    observation.dst_id = decoded.fields.dst_id;
    observation.command = decoded.fields.command;
    observation.transaction_seq = decoded.fields.transaction_seq;
    observation.result_code = decoded.fields.result_code;
    observation.session_id = decoded.fields.session_id;
    observation.payload_len = decoded.fields.payload_len;
    return observation;
}

Cpu2FrameCodecObservation Cpu2FrameVcast_DecodeRuntime(const uint8_t *buffer, size_t frame_len, uint8_t nulls)
{
    Cpu2FrameCodecObservation observation = Cpu2FrameObservation_Initialize();
    SensorSafeRuntimeReport decoded;
    (void)memset(&decoded, 0xA6, sizeof(decoded));
    observation.result = SensorSafeFrame_DecodeRuntimeReport((nulls & 1U) ? NULL : buffer,
        frame_len, (nulls & 2U) ? NULL : &decoded);
    observation.frame_len = decoded.frame_len;
    observation.received_crc32c = decoded.received_crc32c;
    observation.src_id = decoded.fields.src_id;
    observation.dst_id = decoded.fields.dst_id;
    observation.session_id = decoded.fields.session_id;
    observation.payload_len = decoded.fields.profile_payload_len;
    observation.sensor_type = decoded.fields.profile_key.sensor_type;
    observation.profile_id = decoded.fields.profile_key.profile_id;
    observation.profile_version = decoded.fields.profile_key.profile_version;
    observation.safety_function_id = decoded.fields.profile_key.safety_function_id;
    observation.profile_config_crc32 = decoded.fields.profile_config_crc32;
    observation.safety_param_crc32 = decoded.fields.safety_param_crc32;
    observation.stream_seq = decoded.fields.stream_seq;
    observation.sample_counter = decoded.fields.sample_counter;
    observation.data_age_ms = decoded.fields.data_age_ms;
    observation.safety_status = decoded.fields.safety_status;
    observation.safety_diag = decoded.fields.safety_diag;
    return observation;
}

Cpu2FrameCodecObservation Cpu2FrameVcast_EncodeHelloRequest(SensorSafeHelloRequest payload, uint8_t nulls)
{
    Cpu2FrameCodecObservation observation = Cpu2FrameObservation_Initialize();
    observation.result = SensorSafeFrame_EncodeHelloRequestPayload((nulls & 1U) ? NULL : &payload,
        (nulls & 2U) ? NULL : observation.bytes);
    return observation;
}

Cpu2FrameCodecObservation Cpu2FrameVcast_DecodeHelloRequest(const uint8_t *buffer, size_t payload_len, uint8_t nulls)
{
    Cpu2FrameCodecObservation observation = Cpu2FrameObservation_Initialize();
    SensorSafeHelloRequest decoded;
    (void)memset(&decoded, 0xA6, sizeof(decoded));
    observation.result = SensorSafeFrame_DecodeHelloRequestPayload((nulls & 1U) ? NULL : buffer,
        payload_len, (nulls & 2U) ? NULL : &decoded);
    observation.payload_version = decoded.payload_version;
    observation.sensor_type = decoded.expected_sensor_type;
    observation.host_nonce = decoded.host_nonce;
    return observation;
}

Cpu2FrameCodecObservation Cpu2FrameVcast_EncodeHelloResponse(SensorSafeHelloResponse payload, uint8_t nulls)
{
    Cpu2FrameCodecObservation observation = Cpu2FrameObservation_Initialize();
    observation.result = SensorSafeFrame_EncodeHelloResponsePayload((nulls & 1U) ? NULL : &payload,
        (nulls & 2U) ? NULL : observation.bytes);
    return observation;
}

Cpu2FrameCodecObservation Cpu2FrameVcast_DecodeHelloResponse(const uint8_t *buffer, size_t payload_len, uint8_t nulls)
{
    Cpu2FrameCodecObservation observation = Cpu2FrameObservation_Initialize();
    SensorSafeHelloResponse decoded;
    (void)memset(&decoded, 0xA6, sizeof(decoded));
    observation.result = SensorSafeFrame_DecodeHelloResponsePayload((nulls & 1U) ? NULL : buffer,
        payload_len, (nulls & 2U) ? NULL : &decoded);
    observation.payload_version = decoded.payload_version;
    observation.sensor_type = decoded.sensor_type;
    observation.sensor_state = decoded.sensor_state;
    observation.device_id = decoded.device_id;
    observation.profile_catalog_crc32 = decoded.profile_catalog_crc32;
    return observation;
}

Cpu2FrameCodecObservation Cpu2FrameVcast_EncodeStart(SensorSafeStartPayload payload, uint8_t nulls)
{
    Cpu2FrameCodecObservation observation = Cpu2FrameObservation_Initialize();
    observation.result = SensorSafeFrame_EncodeStartPayload((nulls & 1U) ? NULL : &payload,
        (nulls & 2U) ? NULL : observation.bytes);
    return observation;
}

Cpu2FrameCodecObservation Cpu2FrameVcast_DecodeStart(const uint8_t *buffer, size_t payload_len, uint8_t nulls)
{
    Cpu2FrameCodecObservation observation = Cpu2FrameObservation_Initialize();
    SensorSafeStartPayload decoded;
    (void)memset(&decoded, 0xA6, sizeof(decoded));
    observation.result = SensorSafeFrame_DecodeStartPayload((nulls & 1U) ? NULL : buffer,
        payload_len, (nulls & 2U) ? NULL : &decoded);
    observation.payload_version = decoded.payload_version;
    observation.profile_id = decoded.profile_id;
    observation.profile_version = decoded.profile_version;
    observation.safety_function_id = decoded.safety_function_id;
    observation.profile_config_crc32 = decoded.profile_config_crc32;
    observation.safety_param_crc32 = decoded.safety_param_crc32;
    return observation;
}

static void TestSensorSafe_WriteU16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)(value & 0xFFU);
    data[1] = (uint8_t)((value >> 8U) & 0xFFU);
}

/* 按小端写入 32 位测试值。 */
static void TestSensorSafe_WriteU32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)(value & 0xFFU);
    data[1] = (uint8_t)((value >> 8U) & 0xFFU);
    data[2] = (uint8_t)((value >> 16U) & 0xFFU);
    data[3] = (uint8_t)((value >> 24U) & 0xFFU);
}

/* 在故障注入修改后重算控制帧 CRC。 */
/* Bounds protect fixture memory. Native expectations judge product values. */
static uint8_t TestSensorSafe_RefreshControlCrc(uint8_t *frame, size_t frame_len, size_t capacity)
{
    uint32_t crc;
    if ((frame == NULL) || (frame_len < 6U) || (frame_len > capacity)) {
        return 0U;
    }
    crc = SensorSafeCrc32c_Calculate(&frame[2], frame_len - 6U);
    TestSensorSafe_WriteU32(&frame[frame_len - SENSOR_SAFE_CRC_LEN], crc);
    return 1U;
}

/* 在故障注入修改后重算运行帧 CRC。 */
/* Bounds protect fixture memory. Native expectations judge product values. */
static uint8_t TestSensorSafe_RefreshActiveCrc(uint8_t *frame, size_t frame_len, size_t capacity)
{
    uint32_t crc;
    if ((frame == NULL) || (frame_len < 6U) || (frame_len > capacity)) {
        return 0U;
    }
    crc = SensorSafeCrc32c_Calculate(&frame[2], frame_len - 6U);
    TestSensorSafe_WriteU32(&frame[frame_len - SENSOR_SAFE_CRC_LEN], crc);
    return 1U;
}

/* 构造并编码合法 HELLO 请求，供多个拒绝路径复用。 */
static size_t TestSensorSafe_BuildHelloRequest(uint8_t *frame, size_t capacity)
{
    SensorSafeHelloRequest hello = {
        SENSOR_SAFE_PAYLOAD_VERSION,
        0x01U,
        0x11223344UL
    };
    SensorSafeControlFields fields;
    uint8_t payload[SENSOR_SAFE_HELLO_REQ_PAYLOAD_LEN] = {0};
    size_t encoded_len = 0U;

    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_EncodeHelloRequestPayload(&hello, payload)));
    (void)memset(&fields, 0, sizeof(fields));
    fields.frame_type = SENSOR_SAFE_CTRL_REQ_FRAME_TYPE;
    fields.src_id = 0x01U;
    fields.dst_id = 0x10U;
    fields.command = (uint8_t)SENSOR_SAFE_CMD_HELLO;
    fields.transaction_seq = 0x1234U;
    fields.payload = payload;
    fields.payload_len = sizeof(payload);
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_EncodeControl(&fields,
                                              frame,
                                              capacity,
                                              &encoded_len)));
    return encoded_len;
}

/* 验证 HELLO、START、STOP 的固定负载和精确整帧长度。 */
static void TestSensorSafe_ControlFrames(void)
{
    uint8_t frame[SENSOR_SAFE_CTRL_MAX_FRAME_LEN] = {0};
    uint8_t payload[SENSOR_SAFE_HELLO_RSP_PAYLOAD_LEN] = {0};
    SensorSafeControlFields fields;
    SensorSafeControlFrame decoded = {0};
    SensorSafeHelloRequest hello_request = {0};
    SensorSafeHelloResponse hello_response = {0};
    SensorSafeStartPayload start_payload = {0};
    size_t encoded_len;

    encoded_len = TestSensorSafe_BuildHelloRequest(frame, sizeof(frame));
    Cpu2FrameCapture((uint64_t)(encoded_len));
    if ((encoded_len < 32U) || (encoded_len > sizeof(frame))) {
        return;
    }
    Cpu2FrameCapture((uint64_t)(frame[2]));
    Cpu2FrameCapture((uint64_t)(frame[3]));
    Cpu2FrameCapture((uint64_t)(frame[6]));
    Cpu2FrameCapture((uint64_t)(frame[8]));
    Cpu2FrameCapture((uint64_t)(frame[9]));
    Cpu2FrameCapture((uint64_t)(frame[20]));
    Cpu2FrameCapture((uint64_t)(frame[24]));
    Cpu2FrameCapture((uint64_t)(frame[28]));
    Cpu2FrameCapture((uint64_t)(frame[29]));
    Cpu2FrameCapture((uint64_t)(frame[30]));
    Cpu2FrameCapture((uint64_t)(frame[31]));
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_DecodeControl(frame, encoded_len, &decoded)));
    Cpu2FrameCapture((uint64_t)(decoded.fields.session_id));
    Cpu2FrameCapture((uint64_t)(decoded.fields.payload_len));
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_DecodeHelloRequestPayload(decoded.fields.payload,
                                                           decoded.fields.payload_len,
                                                           &hello_request)));
    Cpu2FrameCapture((uint64_t)(hello_request.host_nonce));

    hello_response.payload_version = SENSOR_SAFE_PAYLOAD_VERSION;
    hello_response.sensor_type = 0x01U;
    hello_response.sensor_state = 0x01U;
    hello_response.device_id = 0x8877665544332211ULL;
    hello_response.profile_catalog_crc32 = 0xA1B2C3D4UL;
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_EncodeHelloResponsePayload(&hello_response, payload)));
    (void)memset(&fields, 0, sizeof(fields));
    fields.frame_type = SENSOR_SAFE_CTRL_RSP_FRAME_TYPE;
    fields.src_id = 0x10U;
    fields.dst_id = 0x01U;
    fields.command = (uint8_t)SENSOR_SAFE_CMD_HELLO;
    fields.transaction_seq = 0x1234U;
    fields.session_id = 0x1122334455667788ULL;
    fields.payload = payload;
    fields.payload_len = SENSOR_SAFE_HELLO_RSP_PAYLOAD_LEN;
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_EncodeControl(&fields,
                                              frame,
                                              sizeof(frame),
                                              &encoded_len)));
    Cpu2FrameCapture((uint64_t)(encoded_len));
    if ((encoded_len < SENSOR_SAFE_CTRL_MIN_FRAME_LEN) || (encoded_len > sizeof(frame))) {
        return;
    }
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_DecodeControl(frame, encoded_len, &decoded)));
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_DecodeHelloResponsePayload(decoded.fields.payload,
                                                            decoded.fields.payload_len,
                                                            &hello_response)));
    Cpu2FrameCapture((uint64_t)(hello_response.device_id));

    start_payload.payload_version = SENSOR_SAFE_PAYLOAD_VERSION;
    start_payload.profile_id = 0x01U;
    start_payload.profile_version = 0x01U;
    start_payload.safety_function_id = 0x02U;
    start_payload.profile_config_crc32 = 0x10203040UL;
    start_payload.safety_param_crc32 = 0x50607080UL;
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_EncodeStartPayload(&start_payload, payload)));
    fields.frame_type = SENSOR_SAFE_CTRL_REQ_FRAME_TYPE;
    fields.command = (uint8_t)SENSOR_SAFE_CMD_START_STREAM;
    fields.transaction_seq = 0x1235U;
    fields.session_id = 0x1122334455667788ULL;
    fields.payload = payload;
    fields.payload_len = SENSOR_SAFE_START_PAYLOAD_LEN;
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_EncodeControl(&fields,
                                              frame,
                                              sizeof(frame),
                                              &encoded_len)));
    Cpu2FrameCapture((uint64_t)(encoded_len));
    if ((encoded_len < SENSOR_SAFE_CTRL_MIN_FRAME_LEN) || (encoded_len > sizeof(frame))) {
        return;
    }
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_DecodeControl(frame, encoded_len, &decoded)));
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_DecodeStartPayload(decoded.fields.payload,
                                                    decoded.fields.payload_len,
                                                    &start_payload)));
    Cpu2FrameCapture((uint64_t)(start_payload.safety_function_id));

    fields.command = (uint8_t)SENSOR_SAFE_CMD_STOP_STREAM;
    fields.transaction_seq = 0x1236U;
    fields.payload = NULL;
    fields.payload_len = 0U;
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_EncodeControl(&fields,
                                              frame,
                                              sizeof(frame),
                                              &encoded_len)));
    Cpu2FrameCapture((uint64_t)(encoded_len));
    if ((encoded_len < SENSOR_SAFE_CTRL_MIN_FRAME_LEN) || (encoded_len > sizeof(frame))) {
        return;
    }
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_DecodeControl(frame, encoded_len, &decoded)));

    fields.frame_type = SENSOR_SAFE_CTRL_RSP_FRAME_TYPE;
    fields.result_code = (uint8_t)SENSOR_SAFE_WIRE_PROFILE_MISMATCH;
    fields.command = (uint8_t)SENSOR_SAFE_CMD_START_STREAM;
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_EncodeControl(&fields,
                                              frame,
                                              sizeof(frame),
                                              &encoded_len)));
    Cpu2FrameCapture((uint64_t)(encoded_len));
    if ((encoded_len < SENSOR_SAFE_CTRL_MIN_FRAME_LEN) || (encoded_len > sizeof(frame))) {
        return;
    }
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_DecodeControl(frame, encoded_len, &decoded)));
    Cpu2FrameCapture((uint64_t)(decoded.fields.result_code));
}

/* 验证控制帧拒绝坏长度、退役线格式 0x01 类型、保留位、错误 CRC 和非法固定字段。 */
static void TestSensorSafe_ControlRejections(void)
{
    uint8_t frame[SENSOR_SAFE_CTRL_MAX_FRAME_LEN] = {0};
    SensorSafeControlFrame decoded = {0};
    uint8_t peek_len = 0U;
    size_t frame_len = TestSensorSafe_BuildHelloRequest(frame, sizeof(frame));

    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_PeekLength(frame, 4U, &peek_len)));
    Cpu2FrameCapture((uint64_t)(peek_len));
    if ((frame_len < 1U) || (frame_len > sizeof(frame))) {
        return;
    }
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_DecodeControl(frame, frame_len - 1U, &decoded)));

    frame[0] = 0U;
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_DecodeControl(frame, frame_len, &decoded)));

    frame_len = TestSensorSafe_BuildHelloRequest(frame, sizeof(frame));
    frame[2] = 0xA1U;
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_PeekLength(frame, 4U, &peek_len)));
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_DecodeControl(frame, frame_len, &decoded)));

    frame_len = TestSensorSafe_BuildHelloRequest(frame, sizeof(frame));
    frame[SENSOR_SAFE_CTRL_OFFSET_RESERVED0] = 1U;
    if (TestSensorSafe_RefreshControlCrc(frame, frame_len, sizeof(frame)) == 0U) {
        return;
    }
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_DecodeControl(frame, frame_len, &decoded)));

    frame_len = TestSensorSafe_BuildHelloRequest(frame, sizeof(frame));
    frame[SENSOR_SAFE_CTRL_OFFSET_PAYLOAD + 2U] = 1U;
    if (TestSensorSafe_RefreshControlCrc(frame, frame_len, sizeof(frame)) == 0U) {
        return;
    }
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_DecodeControl(frame, frame_len, &decoded)));

    frame_len = TestSensorSafe_BuildHelloRequest(frame, sizeof(frame));
    frame[SENSOR_SAFE_CTRL_OFFSET_WIRE_FORMAT_VERSION] = 1U;
    if (TestSensorSafe_RefreshControlCrc(frame, frame_len, sizeof(frame)) == 0U) {
        return;
    }
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_DecodeControl(frame, frame_len, &decoded)));

    frame_len = TestSensorSafe_BuildHelloRequest(frame, sizeof(frame));
    TestSensorSafe_WriteU16(&frame[SENSOR_SAFE_CTRL_OFFSET_TRANSACTION_SEQ], 0U);
    if (TestSensorSafe_RefreshControlCrc(frame, frame_len, sizeof(frame)) == 0U) {
        return;
    }
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_DecodeControl(frame, frame_len, &decoded)));

    frame_len = TestSensorSafe_BuildHelloRequest(frame, sizeof(frame));
    if ((frame_len < 1U) || (frame_len > sizeof(frame))) {
        return;
    }
    frame[frame_len - 1U] ^= 0x80U;
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_DecodeControl(frame, frame_len, &decoded)));
}

/* 初始化一组合法运行公共字段。 */
static void TestSensorSafe_InitRuntimeReportFields(SensorSafeRuntimeReportFields *fields,
                                              const uint8_t *payload,
                                              uint8_t payload_len)
{
    (void)memset(fields, 0, sizeof(*fields));
    fields->src_id = 0x10U;
    fields->dst_id = 0x01U;
    fields->profile_key.sensor_type = 0x01U;
    fields->profile_key.profile_id = 0x01U;
    fields->profile_key.profile_version = 0x01U;
    fields->profile_key.safety_function_id = 0x01U;
    fields->session_id = 0x1122334455667788ULL;
    fields->stream_seq = 1U;
    fields->sample_counter = 123U;
    fields->data_age_ms = 25U;
    fields->profile_config_crc32 = 0x10203040UL;
    fields->safety_param_crc32 = 0x50607080UL;
    fields->safety_status = (uint16_t)(SENSOR_SAFE_STATUS_SNAPSHOT_COHERENT |
                                       SENSOR_SAFE_STATUS_DATA_VALID |
                                       SENSOR_SAFE_STATUS_MODE_MATCH |
                                       SENSOR_SAFE_STATUS_STREAM_ACTIVE |
                                       SENSOR_SAFE_STATUS_CONFIG_MATCH |
                                       SENSOR_SAFE_STATUS_SELF_TEST_OK |
                                       SENSOR_SAFE_STATUS_MEASURE_STABLE);
    fields->profile_payload = payload;
    fields->profile_payload_len = payload_len;
}

/* 验证 44 字节公共头、最大 120 字节帧及运行帧严格拒绝规则。 */
static void TestSensorSafe_RuntimeReports(void)
{
    uint8_t frame[SENSOR_SAFE_MAX_FRAME_LEN] = {0};
    uint8_t payload[SENSOR_SAFE_MAX_PROFILE_PAYLOAD_LEN] = {0};
    SensorSafeRuntimeReportFields fields;
    SensorSafeRuntimeReport decoded = {0};
    uint8_t peek_len = 0U;
    size_t frame_len = 0U;
    size_t index;

    for (index = 0U; index < sizeof(payload); index++) {
        payload[index] = (uint8_t)index;
    }
    TestSensorSafe_InitRuntimeReportFields(&fields, payload, sizeof(payload));
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_EncodeRuntimeReport(&fields,
                                             frame,
                                             sizeof(frame),
                                             &frame_len)));
    Cpu2FrameCapture((uint64_t)(frame_len));
    if ((frame_len < (SENSOR_SAFE_RUNTIME_REPORT_OFFSET_PROFILE_PAYLOAD + sizeof(payload))) ||
        (frame_len > sizeof(frame))) {
        return;
    }
    Cpu2FrameCapture((uint64_t)(frame[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_PROFILE_PAYLOAD]));
    Cpu2FrameCapture((uint64_t)(frame[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_PROFILE_PAYLOAD + 71U]));
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_PeekLength(frame, 4U, &peek_len)));
    Cpu2FrameCapture((uint64_t)(peek_len));
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_DecodeRuntimeReport(frame, frame_len, &decoded)));
    Cpu2FrameCapture((uint64_t)(decoded.fields.profile_payload_len));
    Cpu2FrameCapture((uint64_t)(decoded.fields.session_id));
    Cpu2FrameCapture((uint64_t)(decoded.fields.stream_seq));
    Cpu2FrameCapture((uint64_t)(decoded.fields.sample_counter));

    frame[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_HEADER_FLAGS] = 1U;
    if (TestSensorSafe_RefreshActiveCrc(frame, frame_len, sizeof(frame)) == 0U) {
        return;
    }
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_DecodeRuntimeReport(frame, frame_len, &decoded)));

    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_EncodeRuntimeReport(&fields,
                                             frame,
                                             sizeof(frame),
                                             &frame_len)));
    TestSensorSafe_WriteU16(&frame[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_RESERVED0], 1U);
    if (TestSensorSafe_RefreshActiveCrc(frame, frame_len, sizeof(frame)) == 0U) {
        return;
    }
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_DecodeRuntimeReport(frame, frame_len, &decoded)));

    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_EncodeRuntimeReport(&fields,
                                             frame,
                                             sizeof(frame),
                                             &frame_len)));
    TestSensorSafe_WriteU16(&frame[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_SAFETY_STATUS],
                              0x8000U);
    if (TestSensorSafe_RefreshActiveCrc(frame, frame_len, sizeof(frame)) == 0U) {
        return;
    }
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_DecodeRuntimeReport(frame, frame_len, &decoded)));

    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_EncodeRuntimeReport(&fields,
                                             frame,
                                             sizeof(frame),
                                             &frame_len)));
    TestSensorSafe_WriteU16(&frame[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_SAFETY_DIAG],
                              0x4000U);
    if (TestSensorSafe_RefreshActiveCrc(frame, frame_len, sizeof(frame)) == 0U) {
        return;
    }
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_DecodeRuntimeReport(frame, frame_len, &decoded)));

    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_EncodeRuntimeReport(&fields,
                                             frame,
                                             sizeof(frame),
                                             &frame_len)));
    if ((frame_len < 2U) || (frame_len > sizeof(frame))) {
        return;
    }
    frame[frame_len - 2U] ^= 1U;
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_DecodeRuntimeReport(frame, frame_len, &decoded)));

    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_EncodeRuntimeReport(&fields,
                                             frame,
                                             sizeof(frame),
                                             &frame_len)));
    frame[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_FRAME_TYPE] = 0xA1U;
    if (TestSensorSafe_RefreshActiveCrc(frame, frame_len, sizeof(frame)) == 0U) {
        return;
    }
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_DecodeRuntimeReport(frame, frame_len, &decoded)));

    fields.stream_seq = 0U;
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_EncodeRuntimeReport(&fields,
                                             frame,
                                             sizeof(frame),
                                             &frame_len)));
    fields.stream_seq = 1U;
    fields.dst_id = 0xFFU;
    Cpu2FrameCapture((uint64_t)(SensorSafeFrame_EncodeRuntimeReport(&fields,
                                             frame,
                                             sizeof(frame),
                                             &frame_len)));
}

/* 运行全部 SensorSafe 帧层主机测试。 */

Cpu2FrameLegacyObservation Cpu2FrameLegacy_ControlFrames(void)
{
    (void)memset(&g_frame_observation, 0, sizeof(g_frame_observation));
    TestSensorSafe_ControlFrames();
    return g_frame_observation;
}

Cpu2FrameLegacyObservation Cpu2FrameLegacy_ControlRejections(void)
{
    (void)memset(&g_frame_observation, 0, sizeof(g_frame_observation));
    TestSensorSafe_ControlRejections();
    return g_frame_observation;
}

Cpu2FrameLegacyObservation Cpu2FrameLegacy_RuntimeReports(void)
{
    (void)memset(&g_frame_observation, 0, sizeof(g_frame_observation));
    TestSensorSafe_RuntimeReports();
    return g_frame_observation;
}
