#include "cpu2_result_observer.h"
#include <stddef.h>
#include <string.h>
_Static_assert(sizeof(SafetyResultContent)==264U,"result observer layout");
_Static_assert(sizeof(SafetyInputSnapshot)==240U,"input observer layout");
static Cpu2ResultLegacyObservation observation;
static void Cpu2Result_Capture(uint64_t value)
{
    if (observation.count<1200U) {
        observation.values[observation.count]=value;
        observation.count++;
    } else {
        observation.overflow=1U;
    }
}
static void Cpu2Result_CaptureBytes(const void *address, size_t count)
{
    const unsigned char *bytes=(const unsigned char *)address;
    size_t index;
    for (index=0U;index<count;index++) {
        Cpu2Result_Capture((uint64_t)bytes[index]);
    }
}
Cpu2ResultBuildObservation Cpu2Result_Build(SafetyInputSnapshot input,
    uint32_t epoch, uint8_t null_input, uint8_t null_output)
{
    Cpu2ResultBuildObservation actual={0};
    SafetyResultContent output;
    (void)memset(&output,0xA5,sizeof(output));
    actual.result=SafetyResultContent_Build(null_input?NULL:&input,epoch,
        null_output?NULL:&output);
    actual.valid_after=(uint8_t)SafetyResultContent_IsValid(&output);
    actual.content=output;
    actual.input_after=input;
    (void)memcpy(actual.output_bytes,&output,sizeof(output));
    return actual;
}
uint8_t Cpu2Result_Inspect(SafetyResultContent content, uint8_t null_content)
{
    return (uint8_t)SafetyResultContent_IsValid(null_content?NULL:&content);
}
static inline SafetyInputAssembly SafetyTest_MakeInputAssembly(void)
{
    SafetyInputAssembly assembly;

    (void)memset(&assembly, 0, sizeof(assembly));
    assembly.context.boot_incarnation_id = UINT64_C(0x1122334455667788);
    assembly.context.safety_session_epoch_id = UINT64_C(0x1020304050607080);
    assembly.context.time_domain_id = 3U;
    assembly.context.config_generation = 7U;
    assembly.context.config_crc32c = 0x89ABCDEFUL;
    assembly.context.assembled_at_ms = UINT64_C(1100);
    assembly.context.sensor_input_max_age_ms = 120U;
    assembly.context.position_max_age_ms = 110U;
    assembly.context.motion_max_age_ms = 100U;
    assembly.context.max_input_skew_ms = 20U;
    assembly.context.position_min_raw_count = -1000;
    assembly.context.position_max_raw_count = 10000;
    assembly.context.maximum_motion_speed_x100 = 200U;

    assembly.sensor.boot_incarnation_id =
        assembly.context.boot_incarnation_id;
    assembly.sensor.capture_epoch_id =
        assembly.context.safety_session_epoch_id;
    assembly.sensor.time_domain_id = assembly.context.time_domain_id;
    assembly.sensor.generation_before = 11U;
    assembly.sensor.generation_after = 11U;
    assembly.sensor.value_receipt_tag = 101U;
    assembly.sensor.sample_counter = 41U;
    assembly.sensor.frequency_hz_x1000 = 5200000U;
    assembly.sensor.frequency_unit_contract_id =
        SAFETY_INPUT_FREQUENCY_UNIT_HZ_X1000;
    assembly.sensor.data_age_ms = 10U;
    assembly.sensor.rx_sof_time_ms = UINT64_C(1000);
    assembly.sensor.rx_complete_time_ms = UINT64_C(1005);
    assembly.sensor.quality_ok = 1U;

    assembly.position.boot_incarnation_id =
        assembly.context.boot_incarnation_id;
    assembly.position.capture_epoch_id =
        assembly.context.safety_session_epoch_id;
    assembly.position.time_domain_id = assembly.context.time_domain_id;
    assembly.position.generation_before = 13U;
    assembly.position.generation_after = 13U;
    assembly.position.value_receipt_tag = 102U;
    assembly.position.position_raw_count = 5000;
    assembly.position.capture_time_ms = UINT64_C(995);

    assembly.motion.boot_incarnation_id =
        assembly.context.boot_incarnation_id;
    assembly.motion.capture_epoch_id =
        assembly.context.safety_session_epoch_id;
    assembly.motion.time_domain_id = assembly.context.time_domain_id;
    assembly.motion.generation_before = 15U;
    assembly.motion.generation_after = 15U;
    assembly.motion.fact_receipt_tag = 103U;
    assembly.motion.accepted_action_receipt_tag = 104U;
    assembly.motion.applied_action_receipt_tag = 105U;
    assembly.motion.actual_direction =
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    assembly.motion.actual_speed_x100 = 0U;
    assembly.motion.capture_time_ms = UINT64_C(1002);
    return assembly;
}
#define TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH 7UL
Cpu2ResultLegacyObservation Cpu2Result_ValidBuild(void)
{
    (void)memset(&observation,0,sizeof(observation));
    SafetyInputAssembly assembly =
        SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input = {0};
    SafetyResultContent candidate = {0};

    Cpu2Result_Capture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &source_input)));
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_Build( &source_input, TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH, &candidate)));
    Cpu2Result_Capture((uint64_t)(candidate.schema_version));
    Cpu2Result_Capture((uint64_t)(candidate.struct_size));
    Cpu2Result_Capture((uint64_t)(sizeof(candidate)));
    Cpu2Result_Capture((uint64_t)(candidate.closed_gate_epoch));
    Cpu2Result_Capture((uint64_t)(candidate.reserved_zero));
    Cpu2Result_Capture((uint64_t)(memcmp( &candidate.source_input, &source_input, sizeof(source_input))));
    Cpu2Result_Capture((uint64_t)(candidate.content_crc32c));
    Cpu2Result_Capture((uint64_t)(candidate.content_crc32c_inverse));
    Cpu2Result_Capture((uint64_t)(candidate.content_crc32c));
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_IsValid(&candidate)));

    source_input.position_raw_count++;
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_IsValid(&candidate)));
    Cpu2Result_Capture((uint64_t)(candidate.source_input.position_raw_count));

    Cpu2Result_Capture((uint64_t)(SafetyResultContent_Build( &candidate.source_input, candidate.closed_gate_epoch, &candidate)));
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_IsValid(&candidate)));
    Cpu2Result_Capture((uint64_t)(candidate.source_input.position_raw_count));
    return observation;
}
Cpu2ResultLegacyObservation Cpu2Result_InvalidSourceAndClear(void)
{
    (void)memset(&observation,0,sizeof(observation));
    SafetyInputAssembly assembly =
        SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input = {0};
    SafetyResultContent candidate = {0};

    Cpu2Result_Capture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &source_input)));
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_Build( &source_input, TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH, NULL)));

    (void)memset(&candidate, 0xA5, sizeof(candidate));
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_Build( NULL, TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH, &candidate)));
    Cpu2Result_CaptureBytes(&candidate,sizeof(candidate));

    (void)memset(&candidate, 0xA5, sizeof(candidate));
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_Build( &source_input, 0U, &candidate)));
    Cpu2Result_CaptureBytes(&candidate,sizeof(candidate));

    (void)memset(&candidate, 0xA5, sizeof(candidate));
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_Build( &source_input, SAFETY_RESULT_CLOSED_GATE_EPOCH_MAX_NORMAL + 1U, &candidate)));
    Cpu2Result_CaptureBytes(&candidate,sizeof(candidate));

    source_input.frequency_hz_x1000++;
    (void)memset(&candidate, 0xA5, sizeof(candidate));
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_Build( &source_input, TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH, &candidate)));
    Cpu2Result_CaptureBytes(&candidate,sizeof(candidate));
    return observation;
}
Cpu2ResultLegacyObservation Cpu2Result_Integrity(void)
{
    (void)memset(&observation,0,sizeof(observation));
    SafetyInputAssembly assembly =
        SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input = {0};
    SafetyResultContent candidate = {0};

    Cpu2Result_Capture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &source_input)));
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_Build( &source_input, TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH, &candidate)));
    candidate.closed_gate_epoch++;
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_IsValid(&candidate)));

    Cpu2Result_Capture((uint64_t)(SafetyResultContent_Build( &source_input, TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH, &candidate)));
    candidate.reserved_zero = 1U;
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_IsValid(&candidate)));

    Cpu2Result_Capture((uint64_t)(SafetyResultContent_Build( &source_input, TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH, &candidate)));
    candidate.schema_version++;
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_IsValid(&candidate)));

    Cpu2Result_Capture((uint64_t)(SafetyResultContent_Build( &source_input, TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH, &candidate)));
    candidate.struct_size--;
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_IsValid(&candidate)));

    Cpu2Result_Capture((uint64_t)(SafetyResultContent_Build( &source_input, TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH, &candidate)));
    candidate.content_crc32c_inverse ^= 1UL;
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_IsValid(&candidate)));

    Cpu2Result_Capture((uint64_t)(SafetyResultContent_Build( &source_input, TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH, &candidate)));
    candidate.content_crc32c ^= 1UL;
    candidate.content_crc32c_inverse = ~candidate.content_crc32c;
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_IsValid(&candidate)));

    Cpu2Result_Capture((uint64_t)(SafetyResultContent_Build( &source_input, TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH, &candidate)));
    candidate.source_input.position_raw_count++;
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_IsValid(&candidate)));

    Cpu2Result_Capture((uint64_t)(SafetyResultContent_Build( &source_input, TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH, &candidate)));
    candidate.source_input.content_crc32c ^= 1UL;
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_IsValid(&candidate)));
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_IsValid(NULL)));
    return observation;
}
Cpu2ResultLegacyObservation Cpu2Result_NoStabilityClaim(void)
{
    (void)memset(&observation,0,sizeof(observation));
    SafetyInputAssembly assembly =
        SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input = {0};
    SafetyResultContent candidate = {0};

    assembly.motion.actual_direction =
        SAFETY_FIXED_FREQUENCY_DIRECTION_UP;
    assembly.motion.actual_speed_x100 = 100U;
    Cpu2Result_Capture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &source_input)));
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_Build( &source_input, TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH, &candidate)));
    Cpu2Result_Capture((uint64_t)(candidate.source_input.motion_direction));
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_IsValid(&candidate)));
    return observation;
}
Cpu2ResultLegacyObservation Cpu2Result_RawPositionExtremes(void)
{
    (void)memset(&observation,0,sizeof(observation));
    SafetyInputAssembly assembly =
        SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input = {0};
    SafetyResultContent candidate = {0};

    assembly.context.position_min_raw_count = INT32_MIN;
    assembly.context.position_max_raw_count = INT32_MAX;
    assembly.position.position_raw_count = INT32_MIN;
    Cpu2Result_Capture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &source_input)));
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_Build( &source_input, TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH, &candidate)));
    Cpu2Result_Capture((uint64_t)(candidate.source_input.position_raw_count));

    assembly.position.position_raw_count = INT32_MAX;
    Cpu2Result_Capture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &source_input)));
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_Build( &source_input, TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH, &candidate)));
    Cpu2Result_Capture((uint64_t)(candidate.source_input.position_raw_count));
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_IsValid(&candidate)));
    return observation;
}
Cpu2ResultLegacyObservation Cpu2Result_IdentityFieldsPreserved(void)
{
    (void)memset(&observation,0,sizeof(observation));
    SafetyInputAssembly first =
        SafetyTest_MakeInputAssembly();
    SafetyInputAssembly second = first;
    SafetyInputSnapshot first_input = {0};
    SafetyInputSnapshot second_input = {0};
    SafetyResultContent first_candidate = {0};
    SafetyResultContent second_candidate = {0};

    second.context.safety_session_epoch_id++;
    second.context.config_generation++;
    second.sensor.capture_epoch_id = second.context.safety_session_epoch_id;
    second.sensor.sample_counter++;
    second.position.capture_epoch_id = second.context.safety_session_epoch_id;
    second.motion.capture_epoch_id = second.context.safety_session_epoch_id;

    Cpu2Result_Capture((uint64_t)(SafetyInputSnapshot_Build(&first, &first_input)));
    Cpu2Result_Capture((uint64_t)(SafetyInputSnapshot_Build(&second, &second_input)));
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_Build( &first_input, TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH, &first_candidate)));
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_Build( &second_input, TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH, &second_candidate)));
    Cpu2Result_Capture((uint64_t)(first_candidate.source_input.safety_session_epoch_id));
    Cpu2Result_Capture((uint64_t)(first.context.safety_session_epoch_id));
    Cpu2Result_Capture((uint64_t)(second_candidate.source_input.safety_session_epoch_id));
    Cpu2Result_Capture((uint64_t)(second.context.safety_session_epoch_id));
    Cpu2Result_Capture((uint64_t)(first_candidate.source_input.config_generation));
    Cpu2Result_Capture((uint64_t)(first.context.config_generation));
    Cpu2Result_Capture((uint64_t)(second_candidate.source_input.config_generation));
    Cpu2Result_Capture((uint64_t)(second.context.config_generation));
    Cpu2Result_Capture((uint64_t)(first_candidate.source_input.sensor_sample_counter));
    Cpu2Result_Capture((uint64_t)(first.sensor.sample_counter));
    Cpu2Result_Capture((uint64_t)(second_candidate.source_input.sensor_sample_counter));
    Cpu2Result_Capture((uint64_t)(second.sensor.sample_counter));
    Cpu2Result_Capture((uint64_t)(memcmp( &first_candidate, &second_candidate, sizeof(first_candidate))));
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_IsValid(&first_candidate)));
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_IsValid(&second_candidate)));
    return observation;
}
Cpu2ResultLegacyObservation Cpu2Result_ClosedGateEpochBinding(void)
{
    (void)memset(&observation,0,sizeof(observation));
    SafetyInputAssembly assembly =
        SafetyTest_MakeInputAssembly();
    SafetyInputSnapshot source_input = {0};
    SafetyResultContent first_candidate = {0};
    SafetyResultContent second_candidate = {0};

    Cpu2Result_Capture((uint64_t)(SafetyInputSnapshot_Build(&assembly, &source_input)));
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_Build( &source_input, TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH, &first_candidate)));
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_Build( &source_input, TEST_SAFETY_RESULT_CONTENT_CLOSED_GATE_EPOCH + 1U, &second_candidate)));
    Cpu2Result_Capture((uint64_t)(memcmp( &first_candidate.source_input, &second_candidate.source_input, sizeof(source_input))));
    Cpu2Result_Capture((uint64_t)(first_candidate.closed_gate_epoch));
    Cpu2Result_Capture((uint64_t)(second_candidate.closed_gate_epoch));
    Cpu2Result_Capture((uint64_t)(first_candidate.content_crc32c));
    Cpu2Result_Capture((uint64_t)(second_candidate.content_crc32c));
    Cpu2Result_Capture((uint64_t)(memcmp( &first_candidate, &second_candidate, sizeof(first_candidate))));

    Cpu2Result_Capture((uint64_t)(SafetyResultContent_Build( &source_input, SAFETY_RESULT_CLOSED_GATE_EPOCH_MAX_NORMAL, &second_candidate)));
    Cpu2Result_Capture((uint64_t)(second_candidate.closed_gate_epoch));
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_IsValid(&first_candidate)));
    Cpu2Result_Capture((uint64_t)(SafetyResultContent_IsValid(&second_candidate)));
    return observation;
}
