#ifndef CPU2_FRAME_VCAST_OBSERVE_H
#define CPU2_FRAME_VCAST_OBSERVE_H
#include "Core/sensor_safe_frame.h"

typedef struct {
    uint64_t values[128];
    uint32_t count;
    uint8_t overflow;
} Cpu2FrameLegacyObservation;

typedef struct {
    SensorSafeResult result;
    size_t encoded_len;
    uint8_t bytes[120];
    uint8_t peek_len;
    uint8_t frame_len;
    uint32_t received_crc32c;
    uint8_t src_id;
    uint8_t dst_id;
    uint8_t command;
    uint16_t transaction_seq;
    uint8_t result_code;
    uint64_t session_id;
    uint8_t payload_len;
    uint8_t payload_version;
    uint8_t sensor_type;
    uint8_t sensor_state;
    uint32_t host_nonce;
    uint64_t device_id;
    uint32_t profile_catalog_crc32;
    uint8_t profile_id;
    uint8_t profile_version;
    uint8_t safety_function_id;
    uint32_t profile_config_crc32;
    uint32_t safety_param_crc32;
    uint32_t stream_seq;
    uint32_t sample_counter;
    uint16_t data_age_ms;
    uint16_t safety_status;
    uint16_t safety_diag;
} Cpu2FrameCodecObservation;

Cpu2FrameLegacyObservation Cpu2FrameLegacy_ControlFrames(void);
Cpu2FrameLegacyObservation Cpu2FrameLegacy_ControlRejections(void);
Cpu2FrameLegacyObservation Cpu2FrameLegacy_RuntimeReports(void);
Cpu2FrameCodecObservation Cpu2FrameVcast_Peek(const uint8_t *buffer, size_t available_len, uint8_t nulls);
Cpu2FrameCodecObservation Cpu2FrameVcast_EncodeControl(SensorSafeControlFields fields, size_t buffer_size, uint8_t nulls);
Cpu2FrameCodecObservation Cpu2FrameVcast_DecodeControl(const uint8_t *buffer, size_t frame_len, uint8_t nulls);
Cpu2FrameCodecObservation Cpu2FrameVcast_EncodeRuntime(SensorSafeRuntimeReportFields fields, size_t buffer_size, uint8_t nulls);
Cpu2FrameCodecObservation Cpu2FrameVcast_DecodeRuntime(const uint8_t *buffer, size_t frame_len, uint8_t nulls);
Cpu2FrameCodecObservation Cpu2FrameVcast_EncodeHelloRequest(SensorSafeHelloRequest payload, uint8_t nulls);
Cpu2FrameCodecObservation Cpu2FrameVcast_DecodeHelloRequest(const uint8_t *buffer, size_t payload_len, uint8_t nulls);
Cpu2FrameCodecObservation Cpu2FrameVcast_EncodeHelloResponse(SensorSafeHelloResponse payload, uint8_t nulls);
Cpu2FrameCodecObservation Cpu2FrameVcast_DecodeHelloResponse(const uint8_t *buffer, size_t payload_len, uint8_t nulls);
Cpu2FrameCodecObservation Cpu2FrameVcast_EncodeStart(SensorSafeStartPayload payload, uint8_t nulls);
Cpu2FrameCodecObservation Cpu2FrameVcast_DecodeStart(const uint8_t *buffer, size_t payload_len, uint8_t nulls);
#endif /* CPU2_FRAME_VCAST_OBSERVE_H */
