/*
 * 模块职责：电脑串口模拟器的窄C接口，复用既有SensorSafe对端和产品编解码。
 * 边界：仅编入主机动态库；无HAL、产品准入修改、运动或输出接口。
 * 时间：真实串口线程安排发送，不能再叠加RAM对端的虚拟线传输等待。
 */
#include "app_interface_simulation_peer.h"
#include "Protocols/SensorSafe/Core/sensor_safe_crc32c.h"

#include <stdlib.h>
#include <string.h>

#if defined(_WIN32)
#define SIM_API __declspec(dllexport)
#else
#define SIM_API __attribute__((visibility("default")))
#endif

typedef struct {
    AppInterfaceSimulationPeer peer;
    SensorSafeDm4Payload sample;
} SerialSimulator;

/* 建立独立传感器对象；配置数组依次为地址、目录摘要、nonce、周期及两个START摘要。 */
SIM_API void *sim_create(const uint32_t config[6], uint64_t device_id,
    const uint8_t payload[SENSOR_SAFE_DM4_PAYLOAD_LEN], int *error)
{
    SerialSimulator *sim;
    SensorSafeDm4Payload seed;
    AppInterfaceSimulationPeerConfig settings = {0};
    SensorSafeResult result;
    if (error == NULL) { return NULL; }
    *error = SENSOR_SAFE_INVALID_ARGUMENT;
    if ((config == NULL) || (payload == NULL) || (config[0] > UINT8_MAX)) { return NULL; }
    sim = (SerialSimulator *)calloc(1U, sizeof(*sim));
    if (sim == NULL) { return NULL; }
    result = SensorSafeProfileDm4_DecodePayload(payload, SENSOR_SAFE_DM4_PAYLOAD_LEN, &sim->sample);
    if (result == SENSOR_SAFE_OK) {
        settings.sensor_address = (uint8_t)config[0];
        settings.device_id = device_id;
        settings.catalog_crc32 = config[1];
        settings.sensor_nonce = config[2];
        settings.report_period_ms = config[3];
        settings.profile_config_crc32 = config[4];
        settings.safety_param_crc32 = config[5];
        settings.key.sensor_type = SENSOR_SAFE_DM4_SENSOR_TYPE;
        settings.key.profile_id = SENSOR_SAFE_DM4_PROFILE_ID;
        settings.key.profile_version = SENSOR_SAFE_DM4_PROFILE_VERSION;
        settings.key.safety_function_id = SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER;
        seed = sim->sample;
        /* RAM对端启动基准合法；实际发送仍使用用户样本，可故意清有效位做接收端联调。 */
        seed.field_valid_mask |= SENSOR_SAFE_DM4_LEVEL_REQUIRED_MASK;
        result = AppInterfaceSimulationPeer_Init(&sim->peer, &settings, &seed);
    }
    *error = (int)result;
    if (result != SENSOR_SAFE_OK) { free(sim); return NULL; }
    return sim;
}

/* 串口线程结束后销毁电脑对象；没有板端状态复位或故障清除副作用。 */
SIM_API void sim_destroy(void *opaque)
{
    free(opaque);
}

/* 只替换下一帧的完整采样值；非法编辑返回错误，保留前一份有效配置。 */
SIM_API int sim_set_sample(void *opaque, const uint8_t payload[SENSOR_SAFE_DM4_PAYLOAD_LEN])
{
    SerialSimulator *sim = (SerialSimulator *)opaque;
    SensorSafeDm4Payload sample;
    SensorSafeResult result;
    if ((sim == NULL) || (payload == NULL)) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    result = SensorSafeProfileDm4_DecodePayload(payload, SENSOR_SAFE_DM4_PAYLOAD_LEN, &sample);
    if (result == SENSOR_SAFE_OK) { sim->sample = sample; }
    return (int)result;
}

/* 复用原HELLO/START/STOP及会话校验；返回响应长度，失败返回负的原错误码。 */
SIM_API int sim_control(void *opaque, const uint8_t *request, size_t length,
    uint64_t now_ms, uint8_t output[SENSOR_SAFE_MAX_FRAME_LEN])
{
    SerialSimulator *sim = (SerialSimulator *)opaque;
    AppInterfaceSimulationFrame response;
    SensorSafeResult result;
    if ((sim == NULL) || (output == NULL)) { return -(int)SENSOR_SAFE_INVALID_ARGUMENT; }
    result = AppInterfaceSimulationPeer_HandleControl(&sim->peer, request, length, now_ms, &response);
    if (result != SENSOR_SAFE_OK) { return -(int)result; }
    (void)memcpy(output, response.bytes, response.length);
    return (int)response.length;
}

/*
 * 在实际串口发送起点生成一帧；身份与计数沿用原对端，仅线时由真实串口承担。
 * quality_fault仅注入低质量；坏CRC/停止发送在电脑传输层操作，不改生产校验器。
 */
SIM_API int sim_runtime(void *opaque, uint16_t age_ms, uint16_t status,
    uint16_t diagnostics, uint8_t quality_fault, uint8_t output[SENSOR_SAFE_MAX_FRAME_LEN])
{
    SerialSimulator *sim = (SerialSimulator *)opaque;
    SensorSafeRuntimeReportFields fields = {0};
    SensorSafeDm4Payload sample;
    uint8_t payload[SENSOR_SAFE_DM4_PAYLOAD_LEN];
    size_t length = 0U;
    SensorSafeResult result;
    if ((sim == NULL) || (output == NULL)) { return -(int)SENSOR_SAFE_INVALID_ARGUMENT; }
    if (sim->peer.state != APP_INTERFACE_SIMULATION_PEER_STREAMING) { return 0; }
    if (sim->peer.sequence_exhausted != 0U) { return -(int)SENSOR_SAFE_SEQUENCE_EXHAUSTED; }
    fields.src_id = sim->peer.config.sensor_address;
    fields.dst_id = SENSOR_SAFE_CPU2_ADDRESS;
    fields.profile_key = sim->peer.config.key;
    fields.session_id = sim->peer.session_id;
    fields.stream_seq = sim->peer.stream_seq;
    fields.sample_counter = sim->peer.sample_counter;
    fields.data_age_ms = age_ms;
    fields.profile_config_crc32 = sim->peer.config.profile_config_crc32;
    fields.safety_param_crc32 = sim->peer.config.safety_param_crc32;
    fields.safety_status = status;
    fields.safety_diag = diagnostics;
    sample = sim->sample;
    if (quality_fault != 0U) {
        sample.signal_quality = 0U;
        fields.safety_diag |= SENSOR_SAFE_DIAG_LOW_SIGNAL_QUALITY;
        fields.safety_status &= (uint16_t)~(SENSOR_SAFE_STATUS_DATA_VALID | SENSOR_SAFE_STATUS_MEASURE_STABLE);
    }
    result = SensorSafeProfileDm4_ApplyStatus(&sample, fields.profile_key.safety_function_id,
        &fields.safety_status, &fields.safety_diag);
    if (result == SENSOR_SAFE_OK) { result = SensorSafeProfileDm4_EncodePayload(&sample, payload); }
    fields.profile_payload = payload;
    fields.profile_payload_len = SENSOR_SAFE_DM4_PAYLOAD_LEN;
    if (result == SENSOR_SAFE_OK) {
        result = SensorSafeFrame_EncodeRuntimeReport(&fields, output, SENSOR_SAFE_MAX_FRAME_LEN, &length);
    }
    if (result != SENSOR_SAFE_OK) { return -(int)result; }
    if ((sim->peer.stream_seq == SENSOR_SAFE_RUNTIME_SEQUENCE_MAX_NORMAL) ||
        (sim->peer.sample_counter == SENSOR_SAFE_RUNTIME_SEQUENCE_MAX_NORMAL)) {
        sim->peer.sequence_exhausted = 1U;
    } else {
        ++sim->peer.stream_seq;
        ++sim->peer.sample_counter;
    }
    return (int)length;
}

/* 窗口只查询状态；不授板端资格，也不把发送成功解释为CPU2接受测量。 */
SIM_API int sim_status(void *opaque, uint64_t output[6])
{
    SerialSimulator *sim = (SerialSimulator *)opaque;
    if ((sim == NULL) || (output == NULL)) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    output[0] = (uint64_t)sim->peer.state;
    output[1] = sim->peer.session_id;
    output[2] = (uint64_t)sim->peer.last_result;
    output[3] = sim->peer.stream_seq;
    output[4] = sim->peer.sample_counter;
    output[5] = sim->peer.last_transaction_seq;
    return SENSOR_SAFE_OK;
}

/* 帧重组只取候选长度，完整帧仍须经过原解码器验CRC、保留位和地址。 */
SIM_API int sim_peek_length(const uint8_t *bytes, size_t length)
{
    uint8_t expected = 0U;
    SensorSafeResult result = SensorSafeFrame_PeekLength(bytes, length, &expected);
    return (result == SENSOR_SAFE_OK) ? (int)expected : -(int)result;
}

/* 主机离线检查复用原解码器；不读写任何串口。 */
SIM_API int sim_validate_frame(const uint8_t *bytes, size_t length)
{
    SensorSafeControlFrame control;
    SensorSafeRuntimeReport report;
    if ((bytes == NULL) || (length < 3U)) { return SENSOR_SAFE_BAD_LENGTH; }
    if (bytes[2] == SENSOR_SAFE_RUNTIME_REPORT_FRAME_TYPE) {
        return (int)SensorSafeFrame_DecodeRuntimeReport(bytes, length, &report);
    }
    return (int)SensorSafeFrame_DecodeControl(bytes, length, &control);
}

/* 构造电脑内对端请求时使用同一CRC算法，不新增算法副本。 */
SIM_API uint32_t sim_crc32c(const uint8_t *bytes, size_t length)
{
    return SensorSafeCrc32c_Calculate(bytes, length);
}
