#include "cpu2_monitor_observer.h"
#include "Profiles/sensor_safe_profile_dm4.h"
#include <string.h>
_Static_assert(sizeof(SensorSafeSnapshot) == 144U, "snapshot observer layout");

/* The fixture owns every referenced contract and payload for the entire call. */
Cpu2MonitorObservation Cpu2Monitor_Run(Cpu2MonitorPlan plan)
{
    Cpu2MonitorObservation actual = {0};
    SensorSafeProfileContract contract = plan.contract;
    SensorSafeMonitorContext context = plan.context;
    SensorSafeRuntimeReport frame = {0};
    SensorSafeSnapshot snapshot;
    SensorSafeMonitorContext *context_argument;
    contract.name = "TEST_ONLY";
    context.contract = plan.context_contract_null ? NULL : &contract;
    context_argument = plan.null_context ? NULL : &context;
    frame.fields = plan.fields;
    frame.fields.profile_payload = plan.null_payload ? NULL : plan.payload;
    frame.frame_len = plan.frame_len;
    frame.received_crc32c = plan.frame_crc32;
    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    switch (plan.action) {
    case 0:
        SensorSafeMonitor_Init(context_argument);
        break;
    case 1:
        actual.result = SensorSafeMonitor_Arm(context_argument, plan.source_address,
            plan.session_id, plan.null_contract ? NULL : &contract,
            plan.safety_param_crc32, plan.start_ms);
        break;
    case 2:
        actual.result = SensorSafeMonitor_Publish(context_argument,
            plan.null_frame ? NULL : &frame, plan.profile_result,
            plan.sof_ms, plan.complete_ms, plan.now_ms);
        break;
    case 3:
        actual.result = SensorSafeMonitor_Read(context_argument, plan.now_ms,
            plan.null_snapshot ? NULL : &snapshot);
        break;
    case 4:
        actual.result = SensorSafeMonitor_Invalidate(context_argument, plan.reason);
        break;
    case 5:
        actual.result = SensorSafeMonitor_Tick(context_argument, plan.now_ms);
        break;
    default:
        actual.result = SENSOR_SAFE_INVALID_ARGUMENT;
        break;
    }
    actual.state.slots[0] = context.slots[0];
    actual.state.slots[1] = context.slots[1];
    actual.state.expected_session_id = context.expected_session_id;
    actual.state.start_response_complete_ms = context.start_response_complete_ms;
    actual.state.first_frame_deadline_ms = context.first_frame_deadline_ms;
    actual.state.snapshot_expire_time_ms = context.snapshot_expire_time_ms;
    actual.state.last_sof_time_ms = context.last_sof_time_ms;
    actual.state.expected_profile_config_crc32 = context.expected_profile_config_crc32;
    actual.state.expected_safety_param_crc32 = context.expected_safety_param_crc32;
    actual.state.last_stream_seq = context.last_stream_seq;
    actual.state.last_sample_counter = context.last_sample_counter;
    actual.state.generation = context.generation;
    actual.state.publish_count = context.publish_count;
    actual.state.invalidate_count = context.invalidate_count;
    actual.state.invalid_reason = context.invalid_reason;
    actual.state.expected_source_address = context.expected_source_address;
    actual.state.active_slot = context.active_slot;
    actual.state.armed = context.armed;
    actual.state.valid = context.valid;
    actual.state.received_first_frame = context.received_first_frame;
    actual.state.sequence_exhaustion_pending = context.sequence_exhaustion_pending;
    actual.state.contract_address = (uint64_t)(uintptr_t)context.contract;
    actual.snapshot = snapshot;
    (void)memcpy(actual.snapshot_bytes, &snapshot, sizeof(snapshot));
    return actual;
}
static Cpu2MonitorLegacyObservation legacy_observation;
static void Cpu2Monitor_Capture(uint64_t value)
{
    if (legacy_observation.count < 64U) {
        legacy_observation.values[legacy_observation.count] = value;
        legacy_observation.count++;
    } else {
        legacy_observation.overflow = 1U;
    }
}
static SensorSafeProfileContract make_test_contract(void)
{
    SensorSafeProfileContract contract;

    (void)memset(&contract, 0, sizeof(contract));
    contract.key.sensor_type = SENSOR_SAFE_DM4_SENSOR_TYPE;
    contract.key.profile_id = SENSOR_SAFE_DM4_PROFILE_ID;
    contract.key.profile_version = SENSOR_SAFE_DM4_PROFILE_VERSION;
    contract.key.safety_function_id =
        SENSOR_SAFE_DM4_FUNCTION_DENSITY_VISCOSITY;
    contract.payload_len = 4U;
    contract.required_field_mask = 1U;
    contract.timing.report_period_ms = 100U;
    contract.timing.min_inter_report_ms = 90U;
    contract.timing.max_inter_report_ms = 110U;
    contract.timing.first_report_timeout_ms = 50U;
    contract.timing.stop_window_ms = 40U;
    contract.timing.bus_idle_guard_ms = 5U;
    contract.timing.silence_confirm_ms = 30U;
    contract.timing.max_data_age_ms = 200U;
    contract.profile_contract_crc32 = 0x10203040UL;
    contract.profile_config_crc32 = 0x2468ACE0UL;
    contract.max_sample_counter_delta = 4U;
    contract.whole_frame_reject_diag_mask = SENSOR_SAFE_DIAG_ALLOWED_MASK;
    contract.admission_evidence = SENSOR_SAFE_ADMISSION_REQUIRED_MASK;
    contract.production_admitted = 1U;
    contract.name = "TEST_ONLY";
    return contract;
}
static SensorSafeRuntimeReport make_runtime_report(const uint8_t *payload,
                                                 uint32_t stream_seq,
                                                 uint32_t sample_counter)
{
    SensorSafeRuntimeReport frame;

    (void)memset(&frame, 0, sizeof(frame));
    frame.fields.src_id = 0x10U;
    frame.fields.dst_id = SENSOR_SAFE_CPU2_ADDRESS;
    frame.fields.profile_key.sensor_type = SENSOR_SAFE_DM4_SENSOR_TYPE;
    frame.fields.profile_key.profile_id = SENSOR_SAFE_DM4_PROFILE_ID;
    frame.fields.profile_key.profile_version = SENSOR_SAFE_DM4_PROFILE_VERSION;
    frame.fields.profile_key.safety_function_id =
        SENSOR_SAFE_DM4_FUNCTION_DENSITY_VISCOSITY;
    frame.fields.session_id = 0x0102030405060708ULL;
    frame.fields.stream_seq = stream_seq;
    frame.fields.sample_counter = sample_counter;
    frame.fields.data_age_ms = 10U;
    frame.fields.profile_config_crc32 = 0x2468ACE0UL;
    frame.fields.safety_param_crc32 = 0x13579BDFUL;
    frame.fields.safety_status = SENSOR_SAFE_STATUS_ALLOWED_MASK;
    frame.fields.safety_diag = 0U;
    frame.fields.profile_payload = payload;
    frame.fields.profile_payload_len = 4U;
    frame.frame_len = 52U;
    return frame;
}
Cpu2MonitorLegacyObservation Cpu2Monitor_Legacy(void)
{
    (void)memset(&legacy_observation, 0, sizeof(legacy_observation));
    SensorSafeMonitorContext monitor = {0};
    SensorSafeProfileContract contract = make_test_contract();
    SensorSafeSnapshot snapshot = {0};
    uint8_t payload[4] = {1U, 2U, 3U, 4U};
    SensorSafeRuntimeReport frame = make_runtime_report(payload, 1U, 1U);

    SensorSafeMonitor_Init(&monitor);
    Cpu2Monitor_Capture((uint64_t)(SensorSafeMonitor_Arm(&monitor, 0x10U, frame.fields.session_id, &contract, 0x13579BDFUL, 1000U)));
    Cpu2Monitor_Capture((uint64_t)(SensorSafeMonitor_Publish(&monitor, &frame, SENSOR_SAFE_OK, 1010U, 1015U, 1015U)));
    Cpu2Monitor_Capture((uint64_t)(SensorSafeMonitor_Read(&monitor, 1020U, &snapshot)));
    Cpu2Monitor_Capture((uint64_t)snapshot.stream_seq);
    Cpu2Monitor_Capture((uint64_t)snapshot.effective_age_ms);

    frame.fields.stream_seq = 2U;
    frame.fields.sample_counter = 2U;
    Cpu2Monitor_Capture((uint64_t)(SensorSafeMonitor_Publish(&monitor, &frame, SENSOR_SAFE_OK, 1110U, 1115U, 1115U)));
    frame.fields.stream_seq = 4U;
    frame.fields.sample_counter = 3U;
    Cpu2Monitor_Capture((uint64_t)(SensorSafeMonitor_Publish(&monitor, &frame, SENSOR_SAFE_OK, 1210U, 1215U, 1215U)));
    Cpu2Monitor_Capture((uint64_t)(monitor.valid));

    frame = make_runtime_report(payload, 1U, 1U);
    Cpu2Monitor_Capture((uint64_t)(SensorSafeMonitor_Arm(&monitor, 0x10U, frame.fields.session_id, &contract, 0x13579BDFUL, 2000U)));
    frame.fields.profile_config_crc32++;
    Cpu2Monitor_Capture((uint64_t)(SensorSafeMonitor_Publish(&monitor, &frame, SENSOR_SAFE_OK, 2010U, 2015U, 2015U)));
    Cpu2Monitor_Capture((uint64_t)(monitor.valid));

    frame = make_runtime_report(payload, 1U, 1U);
    Cpu2Monitor_Capture((uint64_t)(SensorSafeMonitor_Arm(&monitor, 0x10U, frame.fields.session_id, &contract, 0x13579BDFUL, 3000U)));
    frame.fields.data_age_ms = contract.timing.max_data_age_ms;
    Cpu2Monitor_Capture((uint64_t)(SensorSafeMonitor_Publish(&monitor, &frame, SENSOR_SAFE_OK, 3010U, 3015U, 3015U)));

    frame = make_runtime_report(payload, 1U, 1U);
    Cpu2Monitor_Capture((uint64_t)(SensorSafeMonitor_Arm(&monitor, 0x10U, frame.fields.session_id, &contract, 0x13579BDFUL, 4000U)));
    Cpu2Monitor_Capture((uint64_t)(SensorSafeMonitor_Tick(&monitor, 4050U)));
    Cpu2Monitor_Capture((uint64_t)(monitor.valid));

    frame = make_runtime_report(payload, 1U, 1U);
    Cpu2Monitor_Capture((uint64_t)(SensorSafeMonitor_Arm(&monitor, 0x10U, frame.fields.session_id, &contract, 0x13579BDFUL, 5000U)));
    frame.fields.src_id = 0x11U;
    Cpu2Monitor_Capture((uint64_t)(SensorSafeMonitor_Publish(&monitor, &frame, SENSOR_SAFE_OK, 5010U, 5015U, 5015U)));

    frame = make_runtime_report(payload, 1U, 1U);
    Cpu2Monitor_Capture((uint64_t)(SensorSafeMonitor_Arm(&monitor, 0x10U, frame.fields.session_id, &contract, 0x13579BDFUL, 6000U)));
    Cpu2Monitor_Capture((uint64_t)(SensorSafeMonitor_Publish(&monitor, &frame, SENSOR_SAFE_OK, 6010U, 6070U, 6070U)));

    frame = make_runtime_report(payload, 1U, 1U);
    Cpu2Monitor_Capture((uint64_t)(SensorSafeMonitor_Arm(&monitor, 0x10U, frame.fields.session_id, &contract, 0x13579BDFUL, 7000U)));
    Cpu2Monitor_Capture((uint64_t)(SensorSafeMonitor_Publish(&monitor, &frame, SENSOR_SAFE_OK, 7010U, 7015U, 7015U)));
    frame.fields.stream_seq = 2U;
    frame.fields.sample_counter = 6U;
    Cpu2Monitor_Capture((uint64_t)(SensorSafeMonitor_Publish(&monitor, &frame, SENSOR_SAFE_OK, 7110U, 7115U, 7115U)));
    return legacy_observation;
}

/* Caller-validated decoded inputs are supplied by the fixture at this boundary. */
Cpu2MonitorSequenceObservation Cpu2Monitor_Sequence(Cpu2MonitorPlan plan)
{
    Cpu2MonitorSequenceObservation actual={0};
    SensorSafeMonitorContext context={0};
    SensorSafeProfileContract contract=plan.contract;
    SensorSafeRuntimeReport frame={0};
    contract.name="TEST_ONLY";
    frame.fields=plan.fields;
    frame.fields.profile_payload=plan.payload;
    frame.frame_len=plan.frame_len;
    frame.received_crc32c=plan.frame_crc32;
    SensorSafeMonitor_Init(&context);
    actual.arm_result=SensorSafeMonitor_Arm(&context,plan.source_address,
        plan.session_id,&contract,plan.safety_param_crc32,plan.start_ms);
    actual.publish_result=SensorSafeMonitor_Publish(&context,&frame,
        plan.profile_result,plan.sof_ms,plan.complete_ms,plan.complete_ms);
    actual.read_result=SensorSafeMonitor_Read(&context,plan.now_ms,&actual.snapshot);
    actual.state.slots[0]=context.slots[0];
    actual.state.slots[1]=context.slots[1];
    actual.state.expected_session_id=context.expected_session_id;
    actual.state.start_response_complete_ms=context.start_response_complete_ms;
    actual.state.first_frame_deadline_ms=context.first_frame_deadline_ms;
    actual.state.snapshot_expire_time_ms=context.snapshot_expire_time_ms;
    actual.state.last_sof_time_ms=context.last_sof_time_ms;
    actual.state.expected_profile_config_crc32=context.expected_profile_config_crc32;
    actual.state.expected_safety_param_crc32=context.expected_safety_param_crc32;
    actual.state.last_stream_seq=context.last_stream_seq;
    actual.state.last_sample_counter=context.last_sample_counter;
    actual.state.generation=context.generation;
    actual.state.publish_count=context.publish_count;
    actual.state.invalidate_count=context.invalidate_count;
    actual.state.invalid_reason=context.invalid_reason;
    actual.state.expected_source_address=context.expected_source_address;
    actual.state.active_slot=context.active_slot;
    actual.state.armed=context.armed;
    actual.state.valid=context.valid;
    actual.state.received_first_frame=context.received_first_frame;
    actual.state.sequence_exhaustion_pending=context.sequence_exhaustion_pending;
    actual.state.contract_address=(uint64_t)(uintptr_t)context.contract;
    return actual;
}
