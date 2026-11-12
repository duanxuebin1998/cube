#ifndef CPU2_RESULT_OBSERVER_H_
#define CPU2_RESULT_OBSERVER_H_
#include <stdint.h>
#include "safety_result_content_internal.h"
typedef struct {
    uint32_t count;
    uint32_t overflow;
    uint64_t values[1200];
} Cpu2ResultLegacyObservation;
typedef struct {
    SafetyResultContentResult result;
    uint8_t valid_after;
    SafetyResultContent content;
    SafetyInputSnapshot input_after;
    uint8_t output_bytes[264];
} Cpu2ResultBuildObservation;
Cpu2ResultBuildObservation Cpu2Result_Build(SafetyInputSnapshot input,
    uint32_t epoch, uint8_t null_input, uint8_t null_output);
uint8_t Cpu2Result_Inspect(SafetyResultContent content, uint8_t null_content);
Cpu2ResultLegacyObservation Cpu2Result_ValidBuild(void);
Cpu2ResultLegacyObservation Cpu2Result_InvalidSourceAndClear(void);
Cpu2ResultLegacyObservation Cpu2Result_Integrity(void);
Cpu2ResultLegacyObservation Cpu2Result_NoStabilityClaim(void);
Cpu2ResultLegacyObservation Cpu2Result_RawPositionExtremes(void);
Cpu2ResultLegacyObservation Cpu2Result_IdentityFieldsPreserved(void);
Cpu2ResultLegacyObservation Cpu2Result_ClosedGateEpochBinding(void);
#endif /* CPU2_RESULT_OBSERVER_H_ */
