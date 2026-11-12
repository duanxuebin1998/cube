#ifndef CPU2_MONITOR_OBSERVER_H_
#define CPU2_MONITOR_OBSERVER_H_
#include <stdint.h>
#include "Runtime/sensor_safe_monitor.h"
typedef struct {
    SensorSafeSnapshot slots[2];
    uint64_t expected_session_id;
    uint64_t start_response_complete_ms;
    uint64_t first_frame_deadline_ms;
    uint64_t snapshot_expire_time_ms;
    uint64_t last_sof_time_ms;
    uint32_t expected_profile_config_crc32;
    uint32_t expected_safety_param_crc32;
    uint32_t last_stream_seq;
    uint32_t last_sample_counter;
    uint32_t generation;
    uint32_t publish_count;
    uint32_t invalidate_count;
    SensorSafeResult invalid_reason;
    uint8_t expected_source_address;
    uint8_t active_slot;
    uint8_t armed;
    uint8_t valid;
    uint8_t received_first_frame;
    uint8_t sequence_exhaustion_pending;
    uint64_t contract_address;
} Cpu2MonitorStateObservation;
typedef struct {
    uint8_t action;
    uint8_t null_context;
    uint8_t null_contract;
    uint8_t null_frame;
    uint8_t null_snapshot;
    uint8_t null_payload;
    uint8_t context_contract_null;
    SensorSafeProfileContract contract;
    SensorSafeMonitorContext context;
    SensorSafeRuntimeReportFields fields;
    uint8_t payload[SENSOR_SAFE_MAX_PROFILE_PAYLOAD_LEN];
    uint8_t frame_len;
    uint32_t frame_crc32;
    uint8_t source_address;
    uint64_t session_id;
    uint32_t safety_param_crc32;
    uint64_t start_ms;
    uint64_t sof_ms;
    uint64_t complete_ms;
    uint64_t now_ms;
    SensorSafeResult profile_result;
    SensorSafeResult reason;
} Cpu2MonitorPlan;
typedef struct {
    SensorSafeResult result;
    Cpu2MonitorStateObservation state;
    SensorSafeSnapshot snapshot;
    uint8_t snapshot_bytes[144];
} Cpu2MonitorObservation;
typedef struct {
    uint32_t count;
    uint32_t overflow;
    uint64_t values[64];
} Cpu2MonitorLegacyObservation;
Cpu2MonitorObservation Cpu2Monitor_Run(Cpu2MonitorPlan plan);
Cpu2MonitorLegacyObservation Cpu2Monitor_Legacy(void);
typedef struct {
    SensorSafeResult arm_result;
    SensorSafeResult publish_result;
    SensorSafeResult read_result;
    Cpu2MonitorStateObservation state;
    SensorSafeSnapshot snapshot;
} Cpu2MonitorSequenceObservation;
Cpu2MonitorSequenceObservation Cpu2Monitor_Sequence(Cpu2MonitorPlan plan);
#endif /* CPU2_MONITOR_OBSERVER_H_ */
