#ifndef CPU2_FIXED_FREQUENCY_OBSERVER_H_
#define CPU2_FIXED_FREQUENCY_OBSERVER_H_
#include <stdint.h>
#include "safety_fixed_frequency.h"
typedef struct {
    uint32_t value_count;
    uint32_t compare_count;
    uint32_t signed_count;
    uint32_t byte_count;
    uint32_t overflow;
    uint64_t left[20];
    uint64_t right[20];
    int32_t comparison[12];
    int32_t comparison_right[12];
    int64_t signed_left[2];
    int64_t signed_right[2];
    uint8_t bytes[1];
} Cpu2FixedObservation;
Cpu2FixedObservation Cpu2Fixed_Case_001(void);
Cpu2FixedObservation Cpu2Fixed_Case_002(void);
Cpu2FixedObservation Cpu2Fixed_Case_003(void);
Cpu2FixedObservation Cpu2Fixed_Case_004(void);
Cpu2FixedObservation Cpu2Fixed_Case_005(void);
Cpu2FixedObservation Cpu2Fixed_Case_006(void);
Cpu2FixedObservation Cpu2Fixed_Case_007(void);
Cpu2FixedObservation Cpu2Fixed_Case_008(void);
Cpu2FixedObservation Cpu2Fixed_Case_009(void);
Cpu2FixedObservation Cpu2Fixed_Case_010(void);
Cpu2FixedObservation Cpu2Fixed_Case_011(void);
Cpu2FixedObservation Cpu2Fixed_Case_012(void);
Cpu2FixedObservation Cpu2Fixed_Case_013(void);
Cpu2FixedObservation Cpu2Fixed_Case_014(void);

typedef struct {
    uint8_t canonical_result;
    uint64_t config_address;
    uint64_t transition_address;
} Cpu2FixedCanonicalAliasRawObservation;

Cpu2FixedCanonicalAliasRawObservation Cpu2Fixed_ObserveCanonicalAlias(
    const SafetyFixedFrequencyTransition *transition);
#endif
