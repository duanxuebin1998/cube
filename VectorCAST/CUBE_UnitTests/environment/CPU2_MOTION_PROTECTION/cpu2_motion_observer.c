#include "cpu2_motion_observer.h"
#include <stddef.h>
#include <string.h>
_Static_assert(sizeof(SafetyMotionProtectionTerms) == 56U, "terms layout");
_Static_assert(sizeof(SafetyMotionProtectionDistance) == 24U, "distance layout");
_Static_assert(sizeof(SafetyMotionProtectionClearance) == 24U, "clearance layout");
_Static_assert(sizeof(SafetyInputSnapshot) == 240U, "input snapshot layout");
static Cpu2MotionObservation observed;
static void Cpu2Motion_ObserveU64(uint64_t left, uint64_t right)
{
    if (observed.value_count < CPU2_MOTION_VALUE_CAPACITY) {
        observed.left[observed.value_count] = left;
        observed.right[observed.value_count] = right;
        observed.value_count++;
    } else { observed.overflow = 1U; }
}
static void Cpu2Motion_ObserveCompare(int32_t left, int32_t right)
{
    if (observed.compare_count < CPU2_MOTION_COMPARE_CAPACITY) {
        observed.comparison[observed.compare_count] = left;
        observed.comparison_right[observed.compare_count] = right;
        observed.compare_count++;
    } else { observed.overflow = 1U; }
}
static void Cpu2Motion_ObserveZeroBytes(const void *object, size_t size)
{
    const unsigned char *bytes = (const unsigned char *)object;
    size_t index;
    for (index = 0U; index < size; index++) {
        if (observed.byte_count < CPU2_MOTION_BYTE_CAPACITY) {
            observed.bytes[observed.byte_count] = bytes[index];
            observed.byte_count++;
        } else { observed.overflow = 1U; }
    }
}
static void Cpu2Motion_ObserveTerms(const SafetyMotionProtectionTerms *left, const SafetyMotionProtectionTerms *right)
{
    Cpu2Motion_ObserveU64(left->current_input_age_ms, right->current_input_age_ms);
    Cpu2Motion_ObserveU64(left->max_report_or_detection_ms, right->max_report_or_detection_ms);
    Cpu2Motion_ObserveU64(left->scheduler_jitter_ms, right->scheduler_jitter_ms);
    Cpu2Motion_ObserveU64(left->motion_command_latency_ms, right->motion_command_latency_ms);
    Cpu2Motion_ObserveU64(left->max_motion_speed_raw_count_per_ms_x1000, right->max_motion_speed_raw_count_per_ms_x1000);
    Cpu2Motion_ObserveU64(left->worst_case_stop_distance_raw_count, right->worst_case_stop_distance_raw_count);
    Cpu2Motion_ObserveU64(left->mechanical_guard_margin_raw_count, right->mechanical_guard_margin_raw_count);
}
static void Cpu2Motion_ObserveDistanceZero(const SafetyMotionProtectionDistance *value)
{
    Cpu2Motion_ObserveU64(value->reaction_horizon_ms, 0U);
    Cpu2Motion_ObserveU64(value->reaction_travel_distance_raw_count, 0U);
    Cpu2Motion_ObserveU64(value->required_protection_distance_raw_count, 0U);
}
static void Cpu2Motion_ObserveClearanceZero(const SafetyMotionProtectionClearance *value)
{
    Cpu2Motion_ObserveU64(value->remaining_to_min_raw_count, 0U);
    Cpu2Motion_ObserveU64(value->remaining_to_max_raw_count, 0U);
    Cpu2Motion_ObserveU64(value->remaining_to_min_exceeds_protection, 0U);
    Cpu2Motion_ObserveU64(value->remaining_to_max_exceeds_protection, 0U);
}
static void Cpu2Motion_ObserveOverflow(const SafetyMotionProtectionTerms *terms)
{
    SafetyMotionProtectionDistance distance = {UINT64_MAX, UINT64_MAX, UINT64_MAX};
    Cpu2Motion_ObserveU64((uint64_t)SafetyMotionProtection_CalculateRequiredDistance(terms, &distance),
        (uint64_t)SAFETY_MOTION_PROTECTION_RESULT_ARITHMETIC_OVERFLOW);
    Cpu2Motion_ObserveDistanceZero(&distance);
}
static void Cpu2Motion_ObserveClearanceFailure(int32_t current, int32_t minimum,
    int32_t maximum, SafetyMotionProtectionResult expected_result)
{
    SafetyMotionProtectionClearance clearance = {UINT64_MAX, UINT64_MAX, 1U, 1U};
    Cpu2Motion_ObserveU64((uint64_t)SafetyMotionProtection_EvaluateBoundaryClearance(
        current, minimum, maximum, UINT64_C(1), &clearance), (uint64_t)expected_result);
    Cpu2Motion_ObserveClearanceZero(&clearance);
}
static SafetyInputAssembly Cpu2Motion_MakeAssembly(void)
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
static SafetyMotionProtectionTerms Cpu2Motion_MakeZeroTerms(void)
{
    SafetyMotionProtectionTerms terms;

    terms.current_input_age_ms = UINT64_C(0);
    terms.max_report_or_detection_ms = UINT64_C(0);
    terms.scheduler_jitter_ms = UINT64_C(0);
    terms.motion_command_latency_ms = UINT64_C(0);
    terms.max_motion_speed_raw_count_per_ms_x1000 = UINT64_C(0);
    terms.worst_case_stop_distance_raw_count = UINT64_C(0);
    terms.mechanical_guard_margin_raw_count = UINT64_C(0);

    return terms;
}
Cpu2MotionObservation Cpu2Motion_Protection_ArgumentsAndZero(void)
{
    (void)memset(&observed, 0, sizeof(observed));

    SafetyMotionProtectionTerms terms =
        Cpu2Motion_MakeZeroTerms();
    SafetyMotionProtectionDistance distance = {0};

    distance.reaction_horizon_ms = UINT64_MAX;
    distance.reaction_travel_distance_raw_count = UINT64_MAX;
    distance.required_protection_distance_raw_count = UINT64_MAX;
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionProtection_CalculateRequiredDistance(
             (const SafetyMotionProtectionTerms *)0,
             &distance)), (uint64_t)(SAFETY_MOTION_PROTECTION_RESULT_INVALID_ARGUMENT));
    Cpu2Motion_ObserveDistanceZero(&distance);
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionProtection_CalculateRequiredDistance(
            &terms,
            (SafetyMotionProtectionDistance *)0)), (uint64_t)(SAFETY_MOTION_PROTECTION_RESULT_INVALID_ARGUMENT));
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionProtection_CalculateRequiredDistance(
             &terms,
             &distance)), (uint64_t)(SAFETY_MOTION_PROTECTION_RESULT_OK));
    Cpu2Motion_ObserveDistanceZero(&distance);

    return observed;
}

Cpu2MotionObservation Cpu2Motion_Protection_Rounding(void)
{
    (void)memset(&observed, 0, sizeof(observed));

    typedef struct {
        uint64_t speed_x1000;
        uint64_t horizon_ms;
        uint64_t expected_distance;
    } TestVector;
    static const TestVector vectors[] = {
        {UINT64_C(1), UINT64_C(1), UINT64_C(1)},
        {UINT64_C(999), UINT64_C(1), UINT64_C(1)},
        {UINT64_C(1000), UINT64_C(1), UINT64_C(1)},
        {UINT64_C(1001), UINT64_C(1), UINT64_C(2)},
        {UINT64_C(1), UINT64_C(1000), UINT64_C(1)},
        {UINT64_C(1500), UINT64_C(100), UINT64_C(150)},
        {UINT64_C(1501), UINT64_C(100), UINT64_C(151)},
    };
    SafetyMotionProtectionTerms terms;
    SafetyMotionProtectionDistance distance = {0};
    size_t index;

    for (index = 0U;
         index < (sizeof(vectors) / sizeof(vectors[0]));
         index++) {
        terms = Cpu2Motion_MakeZeroTerms();
        terms.current_input_age_ms = vectors[index].horizon_ms;
        terms.max_motion_speed_raw_count_per_ms_x1000 =
            vectors[index].speed_x1000;
        Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionProtection_CalculateRequiredDistance(
                 &terms,
                 &distance)), (uint64_t)(SAFETY_MOTION_PROTECTION_RESULT_OK));
        Cpu2Motion_ObserveU64((uint64_t)(distance.reaction_horizon_ms), (uint64_t)(vectors[index].horizon_ms));
        Cpu2Motion_ObserveU64((uint64_t)(distance.reaction_travel_distance_raw_count), (uint64_t)(vectors[index].expected_distance));
        Cpu2Motion_ObserveU64((uint64_t)(distance.required_protection_distance_raw_count), (uint64_t)(vectors[index].expected_distance));
    }

    return observed;
}

Cpu2MotionObservation Cpu2Motion_Protection_CommonVector(void)
{
    (void)memset(&observed, 0, sizeof(observed));

    SafetyMotionProtectionTerms terms =
        Cpu2Motion_MakeZeroTerms();
    SafetyMotionProtectionDistance first_distance = {0};
    SafetyMotionProtectionDistance second_distance = {0};

    terms.current_input_age_ms = UINT64_C(10);
    terms.max_report_or_detection_ms = UINT64_C(20);
    terms.scheduler_jitter_ms = UINT64_C(30);
    terms.motion_command_latency_ms = UINT64_C(40);
    terms.max_motion_speed_raw_count_per_ms_x1000 = UINT64_C(1500);
    terms.worst_case_stop_distance_raw_count = UINT64_C(25);
    terms.mechanical_guard_margin_raw_count = UINT64_C(5);

    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionProtection_CalculateRequiredDistance(
             &terms,
             &first_distance)), (uint64_t)(SAFETY_MOTION_PROTECTION_RESULT_OK));
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionProtection_CalculateRequiredDistance(
             &terms,
             &second_distance)), (uint64_t)(SAFETY_MOTION_PROTECTION_RESULT_OK));
    Cpu2Motion_ObserveU64((uint64_t)(first_distance.reaction_horizon_ms), (uint64_t)(UINT64_C(100)));
    Cpu2Motion_ObserveU64((uint64_t)(first_distance.reaction_travel_distance_raw_count), (uint64_t)(UINT64_C(150)));
    Cpu2Motion_ObserveU64((uint64_t)(first_distance.required_protection_distance_raw_count), (uint64_t)(UINT64_C(180)));
    Cpu2Motion_ObserveU64((uint64_t)(second_distance.reaction_horizon_ms), (uint64_t)(first_distance.reaction_horizon_ms));
    Cpu2Motion_ObserveU64((uint64_t)(second_distance.reaction_travel_distance_raw_count), (uint64_t)(first_distance.reaction_travel_distance_raw_count));
    Cpu2Motion_ObserveU64((uint64_t)(second_distance.required_protection_distance_raw_count), (uint64_t)(first_distance.required_protection_distance_raw_count));
    Cpu2Motion_ObserveU64((uint64_t)(terms.motion_command_latency_ms), (uint64_t)(UINT64_C(40)));

    return observed;
}

Cpu2MotionObservation Cpu2Motion_Protection_InputOutputOverlap(void)
{
    (void)memset(&observed, 0, sizeof(observed));

    union {
        SafetyMotionProtectionTerms terms;
        SafetyMotionProtectionDistance distance;
    } exact_overlap = {0};
    union {
        SafetyMotionProtectionTerms terms;
        struct {
            uint64_t prefix;
            SafetyMotionProtectionDistance distance;
        } shifted;
    } output_starts_inside_input = {0};
    union {
        struct {
            uint64_t prefix;
            SafetyMotionProtectionTerms terms;
        } shifted;
        SafetyMotionProtectionDistance distance;
    } input_starts_inside_output = {0};
    SafetyMotionProtectionTerms terms =
        Cpu2Motion_MakeZeroTerms();

    terms.current_input_age_ms = UINT64_C(10);
    terms.max_report_or_detection_ms = UINT64_C(20);
    terms.scheduler_jitter_ms = UINT64_C(30);
    terms.motion_command_latency_ms = UINT64_C(40);
    terms.max_motion_speed_raw_count_per_ms_x1000 = UINT64_C(1500);
    terms.worst_case_stop_distance_raw_count = UINT64_C(25);
    terms.mechanical_guard_margin_raw_count = UINT64_C(5);

    exact_overlap.terms = terms;
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionProtection_CalculateRequiredDistance(
             &exact_overlap.terms,
             &exact_overlap.distance)), (uint64_t)(SAFETY_MOTION_PROTECTION_RESULT_INVALID_ARGUMENT));
    Cpu2Motion_ObserveTerms(&exact_overlap.terms, &terms);

    output_starts_inside_input.terms = terms;
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionProtection_CalculateRequiredDistance(
             &output_starts_inside_input.terms,
             &output_starts_inside_input.shifted.distance)), (uint64_t)(SAFETY_MOTION_PROTECTION_RESULT_INVALID_ARGUMENT));
    Cpu2Motion_ObserveTerms(&output_starts_inside_input.terms, &terms);

    input_starts_inside_output.shifted.terms = terms;
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionProtection_CalculateRequiredDistance(
             &input_starts_inside_output.shifted.terms,
             &input_starts_inside_output.distance)), (uint64_t)(SAFETY_MOTION_PROTECTION_RESULT_INVALID_ARGUMENT));
    Cpu2Motion_ObserveTerms(&input_starts_inside_output.shifted.terms, &terms);

    return observed;
}

Cpu2MotionObservation Cpu2Motion_Protection_FullWidthScaledProduct(void)
{
    (void)memset(&observed, 0, sizeof(observed));

    SafetyMotionProtectionTerms terms =
        Cpu2Motion_MakeZeroTerms();
    SafetyMotionProtectionDistance distance = {0};

    terms.current_input_age_ms = UINT64_MAX;
    terms.max_motion_speed_raw_count_per_ms_x1000 = UINT64_C(1000);
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionProtection_CalculateRequiredDistance(
             &terms,
             &distance)), (uint64_t)(SAFETY_MOTION_PROTECTION_RESULT_OK));
    Cpu2Motion_ObserveU64((uint64_t)(distance.reaction_travel_distance_raw_count), (uint64_t)(UINT64_MAX));
    Cpu2Motion_ObserveU64((uint64_t)(distance.required_protection_distance_raw_count), (uint64_t)(UINT64_MAX));

    terms = Cpu2Motion_MakeZeroTerms();
    terms.current_input_age_ms = UINT64_C(1000);
    terms.max_motion_speed_raw_count_per_ms_x1000 = UINT64_MAX;
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionProtection_CalculateRequiredDistance(
             &terms,
             &distance)), (uint64_t)(SAFETY_MOTION_PROTECTION_RESULT_OK));
    Cpu2Motion_ObserveU64((uint64_t)(distance.reaction_travel_distance_raw_count), (uint64_t)(UINT64_MAX));
    Cpu2Motion_ObserveU64((uint64_t)(distance.required_protection_distance_raw_count), (uint64_t)(UINT64_MAX));

    terms = Cpu2Motion_MakeZeroTerms();
    terms.current_input_age_ms = UINT64_C(999);
    terms.max_motion_speed_raw_count_per_ms_x1000 = UINT64_MAX;
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionProtection_CalculateRequiredDistance(
             &terms,
             &distance)), (uint64_t)(SAFETY_MOTION_PROTECTION_RESULT_OK));
    Cpu2Motion_ObserveU64((uint64_t)(distance.reaction_travel_distance_raw_count), (uint64_t)(UINT64_C(18428297329635842064)));
    Cpu2Motion_ObserveU64((uint64_t)(distance.required_protection_distance_raw_count), (uint64_t)(UINT64_C(18428297329635842064)));

    terms = Cpu2Motion_MakeZeroTerms();
    terms.current_input_age_ms = UINT64_MAX - UINT64_C(2);
    terms.max_motion_speed_raw_count_per_ms_x1000 = UINT64_C(1000);
    terms.worst_case_stop_distance_raw_count = UINT64_C(1);
    terms.mechanical_guard_margin_raw_count = UINT64_C(1);
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionProtection_CalculateRequiredDistance(
             &terms,
             &distance)), (uint64_t)(SAFETY_MOTION_PROTECTION_RESULT_OK));
    Cpu2Motion_ObserveU64((uint64_t)(distance.reaction_travel_distance_raw_count), (uint64_t)((UINT64_MAX - UINT64_C(2))));
    Cpu2Motion_ObserveU64((uint64_t)(distance.required_protection_distance_raw_count), (uint64_t)(UINT64_MAX));

    return observed;
}

Cpu2MotionObservation Cpu2Motion_Protection_Overflow(void)
{
    (void)memset(&observed, 0, sizeof(observed));

    SafetyMotionProtectionTerms terms =
        Cpu2Motion_MakeZeroTerms();

    terms.current_input_age_ms = UINT64_MAX;
    terms.max_report_or_detection_ms = UINT64_C(1);
    Cpu2Motion_ObserveOverflow(&terms);

    terms = Cpu2Motion_MakeZeroTerms();
    terms.current_input_age_ms = UINT64_MAX - UINT64_C(1);
    terms.max_report_or_detection_ms = UINT64_C(1);
    terms.scheduler_jitter_ms = UINT64_C(1);
    Cpu2Motion_ObserveOverflow(&terms);

    terms = Cpu2Motion_MakeZeroTerms();
    terms.current_input_age_ms = UINT64_MAX - UINT64_C(2);
    terms.max_report_or_detection_ms = UINT64_C(1);
    terms.scheduler_jitter_ms = UINT64_C(1);
    terms.motion_command_latency_ms = UINT64_C(1);
    Cpu2Motion_ObserveOverflow(&terms);

    terms = Cpu2Motion_MakeZeroTerms();
    terms.current_input_age_ms = UINT64_C(1001);
    terms.max_motion_speed_raw_count_per_ms_x1000 = UINT64_MAX;
    Cpu2Motion_ObserveOverflow(&terms);

    terms = Cpu2Motion_MakeZeroTerms();
    terms.current_input_age_ms = UINT64_MAX;
    terms.max_motion_speed_raw_count_per_ms_x1000 = UINT64_C(1000);
    terms.worst_case_stop_distance_raw_count = UINT64_C(1);
    Cpu2Motion_ObserveOverflow(&terms);

    terms = Cpu2Motion_MakeZeroTerms();
    terms.current_input_age_ms = UINT64_MAX - UINT64_C(1);
    terms.max_motion_speed_raw_count_per_ms_x1000 = UINT64_C(1000);
    terms.worst_case_stop_distance_raw_count = UINT64_C(1);
    terms.mechanical_guard_margin_raw_count = UINT64_C(1);
    Cpu2Motion_ObserveOverflow(&terms);

    return observed;
}

Cpu2MotionObservation Cpu2Motion_Protection_ClearanceArguments(void)
{
    (void)memset(&observed, 0, sizeof(observed));


    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionProtection_EvaluateBoundaryClearance(
            0,
            -1,
            1,
            UINT64_C(0),
            (SafetyMotionProtectionClearance *)0)), (uint64_t)(SAFETY_MOTION_PROTECTION_RESULT_INVALID_ARGUMENT));
    Cpu2Motion_ObserveClearanceFailure(0, 0, 0, SAFETY_MOTION_PROTECTION_RESULT_INVALID_POSITION_RANGE);
    Cpu2Motion_ObserveClearanceFailure(0, 1, -1, SAFETY_MOTION_PROTECTION_RESULT_INVALID_POSITION_RANGE);
    Cpu2Motion_ObserveClearanceFailure(-2, -1, 1, SAFETY_MOTION_PROTECTION_RESULT_POSITION_OUT_OF_RANGE);
    Cpu2Motion_ObserveClearanceFailure(2, -1, 1, SAFETY_MOTION_PROTECTION_RESULT_POSITION_OUT_OF_RANGE);

    return observed;
}

Cpu2MotionObservation Cpu2Motion_Protection_ClearanceCommon(void)
{
    (void)memset(&observed, 0, sizeof(observed));

    SafetyMotionProtectionClearance first_clearance = {0};
    SafetyMotionProtectionClearance second_clearance = {0};

    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionProtection_EvaluateBoundaryClearance(
             -50,
             -100,
             50,
             UINT64_C(49),
             &first_clearance)), (uint64_t)(SAFETY_MOTION_PROTECTION_RESULT_OK));
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionProtection_EvaluateBoundaryClearance(
             -50,
             -100,
             50,
             UINT64_C(49),
             &second_clearance)), (uint64_t)(SAFETY_MOTION_PROTECTION_RESULT_OK));
    Cpu2Motion_ObserveU64((uint64_t)(first_clearance.remaining_to_min_raw_count), (uint64_t)(UINT64_C(50)));
    Cpu2Motion_ObserveU64((uint64_t)(first_clearance.remaining_to_max_raw_count), (uint64_t)(UINT64_C(100)));
    Cpu2Motion_ObserveU64((uint64_t)(first_clearance.remaining_to_min_exceeds_protection), (uint64_t)(1U));
    Cpu2Motion_ObserveU64((uint64_t)(first_clearance.remaining_to_max_exceeds_protection), (uint64_t)(1U));
    Cpu2Motion_ObserveU64((uint64_t)(second_clearance.remaining_to_min_raw_count), (uint64_t)(first_clearance.remaining_to_min_raw_count));
    Cpu2Motion_ObserveU64((uint64_t)(second_clearance.remaining_to_max_raw_count), (uint64_t)(first_clearance.remaining_to_max_raw_count));
    Cpu2Motion_ObserveU64((uint64_t)(second_clearance.remaining_to_min_exceeds_protection), (uint64_t)(first_clearance.remaining_to_min_exceeds_protection));
    Cpu2Motion_ObserveU64((uint64_t)(second_clearance.remaining_to_max_exceeds_protection), (uint64_t)(first_clearance.remaining_to_max_exceeds_protection));

    return observed;
}

Cpu2MotionObservation Cpu2Motion_Protection_ClearanceStrictBoundary(void)
{
    (void)memset(&observed, 0, sizeof(observed));

    SafetyMotionProtectionClearance clearance = {0};

    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionProtection_EvaluateBoundaryClearance(
             10,
             0,
             30,
             UINT64_C(10),
             &clearance)), (uint64_t)(SAFETY_MOTION_PROTECTION_RESULT_OK));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_min_raw_count), (uint64_t)(UINT64_C(10)));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_max_raw_count), (uint64_t)(UINT64_C(20)));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_min_exceeds_protection), (uint64_t)(0U));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_max_exceeds_protection), (uint64_t)(1U));
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionProtection_EvaluateBoundaryClearance(
             10,
             0,
             30,
             UINT64_C(20),
             &clearance)), (uint64_t)(SAFETY_MOTION_PROTECTION_RESULT_OK));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_min_exceeds_protection), (uint64_t)(0U));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_max_exceeds_protection), (uint64_t)(0U));
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionProtection_EvaluateBoundaryClearance(
             10,
             0,
             30,
             UINT64_C(9),
             &clearance)), (uint64_t)(SAFETY_MOTION_PROTECTION_RESULT_OK));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_min_exceeds_protection), (uint64_t)(1U));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_max_exceeds_protection), (uint64_t)(1U));

    return observed;
}

Cpu2MotionObservation Cpu2Motion_Protection_ClearanceFullWidth(void)
{
    (void)memset(&observed, 0, sizeof(observed));

    SafetyMotionProtectionClearance clearance = {0};

    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionProtection_EvaluateBoundaryClearance(
             INT32_MIN,
             INT32_MIN,
             INT32_MAX,
             UINT64_C(0),
             &clearance)), (uint64_t)(SAFETY_MOTION_PROTECTION_RESULT_OK));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_min_raw_count), (uint64_t)(UINT64_C(0)));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_max_raw_count), (uint64_t)(UINT64_C(4294967295)));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_min_exceeds_protection), (uint64_t)(0U));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_max_exceeds_protection), (uint64_t)(1U));
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionProtection_EvaluateBoundaryClearance(
             INT32_MAX,
             INT32_MIN,
             INT32_MAX,
             UINT64_C(0),
             &clearance)), (uint64_t)(SAFETY_MOTION_PROTECTION_RESULT_OK));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_min_raw_count), (uint64_t)(UINT64_C(4294967295)));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_max_raw_count), (uint64_t)(UINT64_C(0)));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_min_exceeds_protection), (uint64_t)(1U));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_max_exceeds_protection), (uint64_t)(0U));
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionProtection_EvaluateBoundaryClearance(
             0,
             INT32_MIN,
             INT32_MAX,
             UINT64_C(2147483647),
             &clearance)), (uint64_t)(SAFETY_MOTION_PROTECTION_RESULT_OK));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_min_raw_count), (uint64_t)(UINT64_C(2147483648)));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_max_raw_count), (uint64_t)(UINT64_C(2147483647)));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_min_exceeds_protection), (uint64_t)(1U));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_max_exceeds_protection), (uint64_t)(0U));
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionProtection_EvaluateBoundaryClearance(
             INT32_MIN,
             INT32_MIN,
             INT32_MAX,
             UINT64_C(4294967295),
             &clearance)), (uint64_t)(SAFETY_MOTION_PROTECTION_RESULT_OK));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_min_raw_count), (uint64_t)(UINT64_C(0)));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_max_raw_count), (uint64_t)(UINT64_C(4294967295)));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_min_exceeds_protection), (uint64_t)(0U));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_max_exceeds_protection), (uint64_t)(0U));
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionProtection_EvaluateBoundaryClearance(
             0,
             INT32_MIN,
             INT32_MAX,
             UINT64_MAX,
             &clearance)), (uint64_t)(SAFETY_MOTION_PROTECTION_RESULT_OK));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_min_exceeds_protection), (uint64_t)(0U));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_max_exceeds_protection), (uint64_t)(0U));

    return observed;
}

Cpu2MotionObservation Cpu2Motion_Protection_DistanceFeedsClearance(void)
{
    (void)memset(&observed, 0, sizeof(observed));

    SafetyMotionProtectionTerms terms =
        Cpu2Motion_MakeZeroTerms();
    SafetyMotionProtectionDistance distance = {0};
    SafetyMotionProtectionClearance clearance = {0};

    terms.current_input_age_ms = UINT64_C(10);
    terms.max_motion_speed_raw_count_per_ms_x1000 = UINT64_C(1000);
    terms.worst_case_stop_distance_raw_count = UINT64_C(5);

    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionProtection_CalculateRequiredDistance(
             &terms,
             &distance)), (uint64_t)(SAFETY_MOTION_PROTECTION_RESULT_OK));
    Cpu2Motion_ObserveU64((uint64_t)(distance.required_protection_distance_raw_count), (uint64_t)(UINT64_C(15)));
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionProtection_EvaluateBoundaryClearance(
             15,
             0,
             31,
             distance.required_protection_distance_raw_count,
             &clearance)), (uint64_t)(SAFETY_MOTION_PROTECTION_RESULT_OK));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_min_raw_count), (uint64_t)(UINT64_C(15)));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_max_raw_count), (uint64_t)(UINT64_C(16)));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_min_exceeds_protection), (uint64_t)(0U));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_max_exceeds_protection), (uint64_t)(1U));

    return observed;
}

Cpu2MotionObservation Cpu2Motion_Projection_ExactProjection(void)
{
    (void)memset(&observed, 0, sizeof(observed));

    SafetyInputAssembly assembly =
        Cpu2Motion_MakeAssembly();
    SafetyInputSnapshot source_input = {0};
    SafetyMotionProtectionClearance clearance = {0};
    SafetyMotionProtectionClearance expected_clearance = {0};

    Cpu2Motion_ObserveU64((uint64_t)(SafetyInputSnapshot_Build(&assembly, &source_input)), (uint64_t)(SAFETY_INPUT_SNAPSHOT_RESULT_OK));
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionClearanceProjection_Evaluate(
                   &source_input,
                   UINT64_C(5000),
                   &clearance)), (uint64_t)(SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_OK));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_min_raw_count), (uint64_t)(UINT64_C(6000)));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_max_raw_count), (uint64_t)(UINT64_C(5000)));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_min_exceeds_protection), (uint64_t)(1U));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_max_exceeds_protection), (uint64_t)(0U));
    (void)memset(&expected_clearance, 0, sizeof(expected_clearance));
    expected_clearance.remaining_to_min_raw_count = UINT64_C(6000);
    expected_clearance.remaining_to_max_raw_count = UINT64_C(5000);
    expected_clearance.remaining_to_min_exceeds_protection = 1U;
    Cpu2Motion_ObserveCompare((int32_t)(memcmp(
                   &clearance,
                   &expected_clearance,
                   sizeof(clearance))), (int32_t)(0));

    source_input.position_raw_count++;
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_min_raw_count), (uint64_t)(UINT64_C(6000)));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_max_raw_count), (uint64_t)(UINT64_C(5000)));
    return observed;
}

Cpu2MotionObservation Cpu2Motion_Projection_NoDirectionMapping(void)
{
    (void)memset(&observed, 0, sizeof(observed));

    SafetyInputAssembly assembly =
        Cpu2Motion_MakeAssembly();
    SafetyInputSnapshot source_input = {0};
    SafetyMotionProtectionClearance stopped_clearance = {0};
    SafetyMotionProtectionClearance candidate_clearance = {0};
    SafetyFixedFrequencyDirection direction;
    uint32_t direction_value;

    Cpu2Motion_ObserveU64((uint64_t)(SafetyInputSnapshot_Build(&assembly, &source_input)), (uint64_t)(SAFETY_INPUT_SNAPSHOT_RESULT_OK));
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionClearanceProjection_Evaluate(
                   &source_input,
                   UINT64_C(4999),
                   &stopped_clearance)), (uint64_t)(SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_OK));

    assembly.sensor.frequency_hz_x1000++;
    assembly.sensor.generation_before++;
    assembly.sensor.generation_after++;
    assembly.sensor.value_receipt_tag++;
    for (direction_value =
             (uint32_t)SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
         direction_value <=
             (uint32_t)SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN;
         direction_value++) {
        direction = (SafetyFixedFrequencyDirection)direction_value;
        assembly.motion.actual_direction = direction;
        assembly.motion.actual_speed_x100 =
            (direction == SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) ? 0U : 50U;
        assembly.motion.generation_before = 15U + direction_value;
        assembly.motion.generation_after = 15U + direction_value;
        assembly.motion.fact_receipt_tag = 103U + direction_value;
        Cpu2Motion_ObserveU64((uint64_t)(SafetyInputSnapshot_Build(&assembly, &source_input)), (uint64_t)(SAFETY_INPUT_SNAPSHOT_RESULT_OK));
        Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionClearanceProjection_Evaluate(
                       &source_input,
                       UINT64_C(4999),
                       &candidate_clearance)), (uint64_t)(SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_OK));
        Cpu2Motion_ObserveCompare((int32_t)(memcmp(
                       &stopped_clearance,
                       &candidate_clearance,
                       sizeof(stopped_clearance))), (int32_t)(0));
        Cpu2Motion_ObserveU64((uint64_t)(candidate_clearance.remaining_to_min_exceeds_protection), (uint64_t)(1U));
        Cpu2Motion_ObserveU64((uint64_t)(candidate_clearance.remaining_to_max_exceeds_protection), (uint64_t)(1U));
    }
    return observed;
}

Cpu2MotionObservation Cpu2Motion_Projection_ExtremeRange(void)
{
    (void)memset(&observed, 0, sizeof(observed));

    SafetyInputAssembly assembly =
        Cpu2Motion_MakeAssembly();
    SafetyInputSnapshot source_input = {0};
    SafetyMotionProtectionClearance clearance = {0};

    assembly.context.position_min_raw_count = INT32_MIN;
    assembly.context.position_max_raw_count = INT32_MAX;
    assembly.position.position_raw_count = INT32_MIN;
    Cpu2Motion_ObserveU64((uint64_t)(SafetyInputSnapshot_Build(&assembly, &source_input)), (uint64_t)(SAFETY_INPUT_SNAPSHOT_RESULT_OK));
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionClearanceProjection_Evaluate(
                   &source_input,
                   UINT64_C(0),
                   &clearance)), (uint64_t)(SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_OK));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_min_raw_count), (uint64_t)(UINT64_C(0)));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_max_raw_count), (uint64_t)(UINT64_C(4294967295)));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_min_exceeds_protection), (uint64_t)(0U));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_max_exceeds_protection), (uint64_t)(1U));

    assembly.position.position_raw_count = INT32_MAX;
    Cpu2Motion_ObserveU64((uint64_t)(SafetyInputSnapshot_Build(&assembly, &source_input)), (uint64_t)(SAFETY_INPUT_SNAPSHOT_RESULT_OK));
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionClearanceProjection_Evaluate(
                   &source_input,
                   UINT64_MAX,
                   &clearance)), (uint64_t)(SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_OK));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_min_raw_count), (uint64_t)(UINT64_C(4294967295)));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_max_raw_count), (uint64_t)(UINT64_C(0)));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_min_exceeds_protection), (uint64_t)(0U));
    Cpu2Motion_ObserveU64((uint64_t)(clearance.remaining_to_max_exceeds_protection), (uint64_t)(0U));
    return observed;
}

Cpu2MotionObservation Cpu2Motion_Projection_InputOutputOverlap(void)
{
    (void)memset(&observed, 0, sizeof(observed));

    typedef union {
        SafetyInputSnapshot source;
        SafetyMotionProtectionClearance clearance;
    } TestSafetyMotionClearanceExactOverlap;
    typedef union {
        SafetyInputSnapshot source;
        struct {
            uint64_t prefix;
            SafetyMotionProtectionClearance clearance;
        } shifted;
    } TestSafetyMotionClearanceOutputInsideInput;
    typedef union {
        struct {
            uint64_t prefix;
            SafetyInputSnapshot source;
        } shifted;
        SafetyMotionProtectionClearance clearance;
    } TestSafetyMotionClearanceInputInsideOutput;
    typedef struct {
        SafetyInputSnapshot source;
        SafetyMotionProtectionClearance clearance;
    } TestSafetyMotionClearanceSourceOutputAdjacent;
    typedef struct {
        SafetyMotionProtectionClearance clearance;
        SafetyInputSnapshot source;
    } TestSafetyMotionClearanceOutputSourceAdjacent;
    SafetyInputAssembly assembly =
        Cpu2Motion_MakeAssembly();
    SafetyInputSnapshot source_input = {0};
    SafetyInputSnapshot source_before = {0};
    SafetyMotionProtectionClearance expected_clearance = {0};
    TestSafetyMotionClearanceExactOverlap exact_overlap;
    TestSafetyMotionClearanceExactOverlap exact_before;
    TestSafetyMotionClearanceOutputInsideInput output_starts_inside_input;
    TestSafetyMotionClearanceOutputInsideInput output_inside_before;
    TestSafetyMotionClearanceInputInsideOutput input_starts_inside_output;
    TestSafetyMotionClearanceInputInsideOutput input_inside_before;
    TestSafetyMotionClearanceSourceOutputAdjacent source_output_adjacent;
    TestSafetyMotionClearanceOutputSourceAdjacent output_source_adjacent;
    uint32_t rejected_layout_mask = 0U;

    _Static_assert(
        offsetof(TestSafetyMotionClearanceOutputInsideInput,
                 shifted.clearance) > 0U,
        "shifted clearance must start inside the input object");
    _Static_assert(
        offsetof(TestSafetyMotionClearanceOutputInsideInput,
                 shifted.clearance) < sizeof(SafetyInputSnapshot),
        "shifted clearance must overlap the input object");
    _Static_assert(
        offsetof(TestSafetyMotionClearanceInputInsideOutput,
                 shifted.source) > 0U,
        "shifted input must start inside the output object");
    _Static_assert(
        offsetof(TestSafetyMotionClearanceInputInsideOutput,
                 shifted.source) < sizeof(SafetyMotionProtectionClearance),
        "shifted input must overlap the output object");
    _Static_assert(
        offsetof(TestSafetyMotionClearanceSourceOutputAdjacent, clearance) ==
            sizeof(SafetyInputSnapshot),
        "source and output must be adjacent");
    _Static_assert(
        offsetof(TestSafetyMotionClearanceOutputSourceAdjacent, source) ==
            sizeof(SafetyMotionProtectionClearance),
        "output and source must be reverse adjacent");

    Cpu2Motion_ObserveU64((uint64_t)(SafetyInputSnapshot_Build(&assembly, &source_input)), (uint64_t)(SAFETY_INPUT_SNAPSHOT_RESULT_OK));
    (void)memcpy(&source_before, &source_input, sizeof(source_before));
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionClearanceProjection_Evaluate(
                   &source_input,
                   UINT64_C(1),
                   &expected_clearance)), (uint64_t)(SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_OK));
    Cpu2Motion_ObserveCompare((int32_t)(memcmp(
                   &source_input,
                   &source_before,
                   sizeof(source_input))), (int32_t)(0));

    (void)memset(&exact_overlap, 0xA5, sizeof(exact_overlap));
    exact_overlap.source = source_input;
    (void)memcpy(&exact_before, &exact_overlap, sizeof(exact_before));
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionClearanceProjection_Evaluate(
                   &exact_overlap.source,
                   UINT64_C(1),
                   &exact_overlap.clearance)), (uint64_t)(SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_INVALID_ARGUMENT));
    Cpu2Motion_ObserveCompare((int32_t)(memcmp(
                   &exact_overlap,
                   &exact_before,
                   sizeof(exact_overlap))), (int32_t)(0));
    rejected_layout_mask |= UINT32_C(1) << 0U;

    (void)memset(
        &output_starts_inside_input,
        0xA5,
        sizeof(output_starts_inside_input));
    output_starts_inside_input.source = source_input;
    (void)memcpy(
        &output_inside_before,
        &output_starts_inside_input,
        sizeof(output_inside_before));
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionClearanceProjection_Evaluate(
                   &output_starts_inside_input.source,
                   UINT64_C(1),
                   &output_starts_inside_input.shifted.clearance)), (uint64_t)(SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_INVALID_ARGUMENT));
    Cpu2Motion_ObserveCompare((int32_t)(memcmp(
                   &output_starts_inside_input,
                   &output_inside_before,
                   sizeof(output_starts_inside_input))), (int32_t)(0));
    rejected_layout_mask |= UINT32_C(1) << 1U;

    (void)memset(
        &input_starts_inside_output,
        0xA5,
        sizeof(input_starts_inside_output));
    input_starts_inside_output.shifted.source = source_input;
    (void)memcpy(
        &input_inside_before,
        &input_starts_inside_output,
        sizeof(input_inside_before));
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionClearanceProjection_Evaluate(
                   &input_starts_inside_output.shifted.source,
                   UINT64_C(1),
                   &input_starts_inside_output.clearance)), (uint64_t)(SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_INVALID_ARGUMENT));
    Cpu2Motion_ObserveCompare((int32_t)(memcmp(
                   &input_starts_inside_output,
                   &input_inside_before,
                   sizeof(input_starts_inside_output))), (int32_t)(0));
    rejected_layout_mask |= UINT32_C(1) << 2U;
    Cpu2Motion_ObserveU64((uint64_t)(rejected_layout_mask), (uint64_t)(UINT32_C(0x7)));

    source_output_adjacent.source = source_input;
    (void)memset(
        &source_output_adjacent.clearance,
        0xA5,
        sizeof(source_output_adjacent.clearance));
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionClearanceProjection_Evaluate(
                   &source_output_adjacent.source,
                   UINT64_C(1),
                   &source_output_adjacent.clearance)), (uint64_t)(SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_OK));
    Cpu2Motion_ObserveCompare((int32_t)(memcmp(
                   &source_output_adjacent.source,
                   &source_before,
                   sizeof(source_before))), (int32_t)(0));
    Cpu2Motion_ObserveCompare((int32_t)(memcmp(
                   &source_output_adjacent.clearance,
                   &expected_clearance,
                   sizeof(expected_clearance))), (int32_t)(0));

    output_source_adjacent.source = source_input;
    (void)memset(
        &output_source_adjacent.clearance,
        0x5A,
        sizeof(output_source_adjacent.clearance));
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionClearanceProjection_Evaluate(
                   &output_source_adjacent.source,
                   UINT64_C(1),
                   &output_source_adjacent.clearance)), (uint64_t)(SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_OK));
    Cpu2Motion_ObserveCompare((int32_t)(memcmp(
                   &output_source_adjacent.source,
                   &source_before,
                   sizeof(source_before))), (int32_t)(0));
    Cpu2Motion_ObserveCompare((int32_t)(memcmp(
                   &output_source_adjacent.clearance,
                   &expected_clearance,
                   sizeof(expected_clearance))), (int32_t)(0));
    return observed;
}

Cpu2MotionObservation Cpu2Motion_Projection_InvalidSourceAndClear(void)
{
    (void)memset(&observed, 0, sizeof(observed));

    SafetyInputAssembly assembly =
        Cpu2Motion_MakeAssembly();
    SafetyInputSnapshot source_input = {0};
    SafetyInputSnapshot source_before = {0};
    SafetyMotionProtectionClearance clearance = {0};

    Cpu2Motion_ObserveU64((uint64_t)(SafetyInputSnapshot_Build(&assembly, &source_input)), (uint64_t)(SAFETY_INPUT_SNAPSHOT_RESULT_OK));
    (void)memcpy(&source_before, &source_input, sizeof(source_before));
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionClearanceProjection_Evaluate(
                   &source_input,
                   UINT64_C(1),
                   NULL)), (uint64_t)(SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_INVALID_ARGUMENT));
    Cpu2Motion_ObserveCompare((int32_t)(memcmp(
                   &source_input,
                   &source_before,
                   sizeof(source_input))), (int32_t)(0));
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionClearanceProjection_Evaluate(
                   NULL,
                   UINT64_C(1),
                   NULL)), (uint64_t)(SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_INVALID_ARGUMENT));

    (void)memset(&clearance, 0xA5, sizeof(clearance));
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionClearanceProjection_Evaluate(
                   NULL,
                   UINT64_C(1),
                   &clearance)), (uint64_t)(SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_INVALID_ARGUMENT));
    Cpu2Motion_ObserveZeroBytes(&clearance, sizeof(*&clearance));

    source_input.position_raw_count++;
    (void)memcpy(&source_before, &source_input, sizeof(source_before));
    (void)memset(&clearance, 0xA5, sizeof(clearance));
    Cpu2Motion_ObserveU64((uint64_t)(SafetyMotionClearanceProjection_Evaluate(
                   &source_input,
                   UINT64_C(1),
                   &clearance)), (uint64_t)(SAFETY_MOTION_CLEARANCE_PROJECTION_RESULT_SOURCE_INVALID));
    Cpu2Motion_ObserveZeroBytes(&clearance, sizeof(*&clearance));
    Cpu2Motion_ObserveCompare((int32_t)(memcmp(
                   &source_input,
                   &source_before,
                   sizeof(source_input))), (int32_t)(0));
    return observed;
}

Cpu2MotionAdjacentObservation Cpu2Motion_ObserveDistanceAdjacency(void)
{
    typedef struct {
        SafetyMotionProtectionTerms terms;
        SafetyMotionProtectionDistance distance;
    } ForwardAdjacent;
    typedef struct {
        SafetyMotionProtectionDistance distance;
        SafetyMotionProtectionTerms terms;
    } ReverseAdjacent;
    _Static_assert(offsetof(ForwardAdjacent, distance) == sizeof(SafetyMotionProtectionTerms), "forward adjacency");
    _Static_assert(offsetof(ReverseAdjacent, terms) == sizeof(SafetyMotionProtectionDistance), "reverse adjacency");
    ForwardAdjacent forward = {0};
    ReverseAdjacent reverse = {0};
    Cpu2MotionAdjacentObservation actual = {0};
    forward.terms.current_input_age_ms = UINT64_C(10);
    forward.terms.max_report_or_detection_ms = UINT64_C(20);
    forward.terms.scheduler_jitter_ms = UINT64_C(30);
    forward.terms.motion_command_latency_ms = UINT64_C(40);
    forward.terms.max_motion_speed_raw_count_per_ms_x1000 = UINT64_C(1500);
    forward.terms.worst_case_stop_distance_raw_count = UINT64_C(25);
    forward.terms.mechanical_guard_margin_raw_count = UINT64_C(5);
    reverse.terms = forward.terms;
    (void)memset(&forward.distance, 0xA5, sizeof(forward.distance));
    (void)memset(&reverse.distance, 0x5A, sizeof(reverse.distance));
    actual.forward_result = SafetyMotionProtection_CalculateRequiredDistance(&forward.terms, &forward.distance);
    actual.reverse_result = SafetyMotionProtection_CalculateRequiredDistance(&reverse.terms, &reverse.distance);
    actual.forward_terms_after = forward.terms;
    actual.reverse_terms_after = reverse.terms;
    actual.forward_distance = forward.distance;
    actual.reverse_distance = reverse.distance;
    return actual;
}
