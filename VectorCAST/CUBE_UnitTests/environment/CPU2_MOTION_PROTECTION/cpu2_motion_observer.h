#ifndef CPU2_MOTION_OBSERVER_H_
#define CPU2_MOTION_OBSERVER_H_
#include <stdint.h>
#include "safety_motion_protection_internal.h"
#define CPU2_MOTION_VALUE_CAPACITY 256U
#define CPU2_MOTION_COMPARE_CAPACITY 64U
#define CPU2_MOTION_BYTE_CAPACITY 512U
typedef struct {
    uint32_t value_count;
    uint32_t compare_count;
    uint32_t byte_count;
    uint32_t overflow;
    uint64_t left[CPU2_MOTION_VALUE_CAPACITY];
    uint64_t right[CPU2_MOTION_VALUE_CAPACITY];
    int32_t comparison[CPU2_MOTION_COMPARE_CAPACITY];
    int32_t comparison_right[CPU2_MOTION_COMPARE_CAPACITY];
    uint8_t bytes[CPU2_MOTION_BYTE_CAPACITY];
} Cpu2MotionObservation;
Cpu2MotionObservation Cpu2Motion_Protection_ArgumentsAndZero(void);
Cpu2MotionObservation Cpu2Motion_Protection_Rounding(void);
Cpu2MotionObservation Cpu2Motion_Protection_CommonVector(void);
Cpu2MotionObservation Cpu2Motion_Protection_InputOutputOverlap(void);
Cpu2MotionObservation Cpu2Motion_Protection_FullWidthScaledProduct(void);
Cpu2MotionObservation Cpu2Motion_Protection_Overflow(void);
Cpu2MotionObservation Cpu2Motion_Protection_ClearanceArguments(void);
Cpu2MotionObservation Cpu2Motion_Protection_ClearanceCommon(void);
Cpu2MotionObservation Cpu2Motion_Protection_ClearanceStrictBoundary(void);
Cpu2MotionObservation Cpu2Motion_Protection_ClearanceFullWidth(void);
Cpu2MotionObservation Cpu2Motion_Protection_DistanceFeedsClearance(void);
Cpu2MotionObservation Cpu2Motion_Projection_ExactProjection(void);
Cpu2MotionObservation Cpu2Motion_Projection_NoDirectionMapping(void);
Cpu2MotionObservation Cpu2Motion_Projection_ExtremeRange(void);
Cpu2MotionObservation Cpu2Motion_Projection_InputOutputOverlap(void);
Cpu2MotionObservation Cpu2Motion_Projection_InvalidSourceAndClear(void);
typedef struct {
    SafetyMotionProtectionResult forward_result;
    SafetyMotionProtectionResult reverse_result;
    SafetyMotionProtectionTerms forward_terms_after;
    SafetyMotionProtectionTerms reverse_terms_after;
    SafetyMotionProtectionDistance forward_distance;
    SafetyMotionProtectionDistance reverse_distance;
} Cpu2MotionAdjacentObservation;
Cpu2MotionAdjacentObservation Cpu2Motion_ObserveDistanceAdjacency(void);
#endif /* CPU2_MOTION_OBSERVER_H_ */
