/* 共用相同的测试输入构造；负向变异、断言和独立期望仍留在各测试。 */
#ifndef SAFETY_TEST_INPUT_FIXTURE_H_
#define SAFETY_TEST_INPUT_FIXTURE_H_

#include "../../Services/Safety/Internal/Input/safety_input_snapshot_internal.h"
#include "candidate/safety_position_input_binding_candidate.h"
#include <string.h>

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

/* 位置输入准备复用同一字段绑定；预期换算值仍由各用例独立指定。 */
static inline bool SafetyTest_BindPosition(
    const SafetyInputSnapshot *source_input,
    const SafetyPositionCoordinateCandidate *position_contract,
    SafetyPositionCoordinateCandidateValue *out_position)
{
    SafetyPositionCoordinateCandidateRawSample raw_sample;

    (void)memset(&raw_sample, 0, sizeof(raw_sample));
    raw_sample.position_source_identity =
        position_contract->definition.position_source_identity;
    raw_sample.coordinate_contract_id =
        position_contract->definition.coordinate_contract_id;
    raw_sample.coordinate_contract_generation =
        position_contract->definition.coordinate_contract_generation;
    raw_sample.position_count_mode =
        position_contract->definition.position_count_mode;
    raw_sample.position_generation = source_input->position_generation;
    raw_sample.position_value_receipt_tag =
        source_input->position_value_receipt_tag;
    raw_sample.raw_baseline_receipt_tag =
        position_contract->definition.raw_baseline_receipt_tag;
    raw_sample.position_raw_count = source_input->position_raw_count;
    return SafetyPositionInputBindingCandidate_BindAndConvert(
               source_input,
               position_contract,
               &raw_sample,
               out_position) ==
           SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK;
}

#endif /* SAFETY_TEST_INPUT_FIXTURE_H_ */
