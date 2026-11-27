#include "monitor_wire_observer.h"
#include "app_sensor_safe_hello_probe.h"

#include <string.h>

enum { WIRE_ARM_TIME = 1000, WIRE_SEED_SOF = 1020, WIRE_TEST_SOURCE = 0x11 };

static SensorSafeProfileContract Wire_Contract(unsigned int admitted)
{
    SensorSafeProfileContract contract = {0};
    const SensorSafeProfileTiming timing = {500U, 450U, 550U, 150U, 150U, 5U, 700U, 750U};

    contract.key.sensor_type = SENSOR_SAFE_DM4_SENSOR_TYPE;
    contract.key.profile_id = SENSOR_SAFE_DM4_PROFILE_ID;
    contract.key.profile_version = SENSOR_SAFE_DM4_PROFILE_VERSION;
    contract.key.safety_function_id = SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER;
    contract.payload_len = SENSOR_SAFE_DM4_PAYLOAD_LEN;
    contract.timing = timing;
    contract.max_sample_counter_delta = 1U;
    contract.profile_config_crc32 = 0x12345678U;
    contract.whole_frame_reject_diag_mask = SENSOR_SAFE_DIAG_ALLOWED_MASK;
    contract.production_admitted = (uint8_t)admitted;
    contract.admission_evidence = admitted ? SENSOR_SAFE_ADMISSION_REQUIRED_MASK : 0U;
    return contract;
}

static SensorSafeResult Wire_Publish(SensorSafeMonitorContext *context,
    const SensorSafeRuntimeReport *frame, unsigned int bench, size_t bytes,
    uint64_t sof, unsigned int receive_ms, unsigned int delay_ms)
{
    uint64_t last_byte = sof + receive_ms;
    uint64_t now = last_byte + delay_ms;
    if (bench != 0U) {
        return SensorSafeMonitor_PublishSsc1Bench(context, frame, sof, last_byte, now, bytes);
    }
    return SensorSafeMonitor_Publish(context, frame, SENSOR_SAFE_OK, sof, last_byte, now);
}

Cpu2MonitorWireResult Cpu2MonitorWire_Run(Cpu2MonitorWirePlan plan)
{
    Cpu2MonitorWireResult out = {0};
    SensorSafeProfileContract contract = Wire_Contract(plan.admitted);
    SensorSafeMonitorContext monitor;
    SensorSafeRuntimeReport frame = {0};
    SensorSafeSnapshot snapshot;
    uint8_t payload[SENSOR_SAFE_DM4_PAYLOAD_LEN];
    const uint64_t session = 0x102030409abcdef1ULL;
    const uint32_t param_crc = 0x76543210U;
    uint64_t sof = (uint64_t)WIRE_ARM_TIME + plan.sof_from_start;
    uint64_t read_at = sof + plan.read_from_sof;
    unsigned int i;

    SensorSafeMonitor_Init(&monitor);
    out.arm_status = 999U;
    out.seed_status = 999U;
    if (plan.unarmed == 0U) {
        if (plan.admitted != 0U) {
            out.arm_status = (unsigned int)SensorSafeMonitor_Arm(&monitor, WIRE_TEST_SOURCE,
                session, &contract, param_crc, WIRE_ARM_TIME);
        } else {
            out.arm_status = (unsigned int)SensorSafeMonitor_ArmCandidate(&monitor, WIRE_TEST_SOURCE,
                session, &contract, param_crc, WIRE_ARM_TIME);
        }
    }

    frame.fields.profile_key = contract.key;
    frame.fields.src_id = WIRE_TEST_SOURCE;
    frame.fields.dst_id = SENSOR_SAFE_CPU2_ADDRESS;
    frame.fields.session_id = session;
    frame.fields.stream_seq = 1U;
    frame.fields.sample_counter = 1U;
    frame.fields.profile_config_crc32 = contract.profile_config_crc32;
    frame.fields.safety_param_crc32 = param_crc;
    frame.fields.safety_status = SENSOR_SAFE_STATUS_ALLOWED_MASK;
    frame.fields.profile_payload_len = SENSOR_SAFE_DM4_PAYLOAD_LEN;
    frame.fields.profile_payload = payload;
    frame.frame_len = SENSOR_SAFE_DM4_FRAME_LEN;
    for (i = 0U; i < sizeof(payload); ++i) {
        payload[i] = (uint8_t)(1U + i);
    }
    if (plan.seed_frame != 0U) {
        out.seed_status = (unsigned int)Wire_Publish(&monitor, &frame,
            0U, SENSOR_SAFE_DM4_FRAME_LEN, WIRE_SEED_SOF, 96U, 0U);
        frame.fields.stream_seq = plan.repeat_seq != 0U ? 1U : 2U;
        frame.fields.sample_counter = 2U;
        for (i = 0U; i < sizeof(payload); ++i) {
            payload[i] = (uint8_t)(51U + i);
        }
    }
    if (plan.tick_only != 0U) {
        read_at = (uint64_t)WIRE_ARM_TIME + plan.tick_from_start;
        out.action_status = (unsigned int)SensorSafeMonitor_Tick(&monitor, read_at);
    } else {
        frame.fields.data_age_ms = (uint16_t)plan.reported_age;
        frame.frame_len = (uint8_t)plan.decoded_bytes;
        if (plan.wrong_source != 0U) {
            frame.fields.src_id = WIRE_TEST_SOURCE + 1U;
        }
        out.action_status = (unsigned int)Wire_Publish(&monitor, &frame, plan.bench_entry,
            plan.wire_bytes, sof, plan.receive_ms, plan.publish_delay_ms);
    }
    out.action_ok = (out.action_status == SENSOR_SAFE_OK);
    /* Poison both the caller's buffer and the observation. A successful read must own its copy. */
    (void)memset(payload, 0xEE, sizeof(payload));
    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    out.read_status = (unsigned int)SensorSafeMonitor_Read(&monitor, read_at, &snapshot);
    out.read_ok = (out.read_status == SENSOR_SAFE_OK);
    out.valid = monitor.valid;
    out.armed = monitor.armed;
    out.publish_count = monitor.publish_count;
    out.invalidations = monitor.invalidate_count;
    out.snapshot_sof = (unsigned int)snapshot.rx_sof_time_ms;
    out.snapshot_last_byte = (unsigned int)snapshot.rx_complete_time_ms;
    out.snapshot_expiry = (unsigned int)snapshot.expire_time_ms;
    out.snapshot_age = snapshot.effective_age_ms;
    out.stream_seq = snapshot.stream_seq;
    out.payload_len = snapshot.profile_payload_len;
    for (i = 0U; i < sizeof(payload); ++i) {
        out.payload_sum += snapshot.profile_payload[i];
    }
    out.payload_first = snapshot.profile_payload[0];
    out.payload_last = snapshot.profile_payload[sizeof(payload) - 1U];
    return out;
}
