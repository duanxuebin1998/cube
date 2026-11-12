#ifndef LEGACY_NATIVE_OBSERVER_H_
#define LEGACY_NATIVE_OBSERVER_H_
#include <stdint.h>
#define LEGACY_OBSERVATION_CAPACITY 1024U
typedef struct {
    uint32_t count;
    uint32_t overflow;
    uint64_t values[LEGACY_OBSERVATION_CAPACITY];
} LegacyObservation;
LegacyObservation VcastGeneration_IndependentGenerationMapping(void);
LegacyObservation VcastGeneration_GenerationFailureClosure(void);
LegacyObservation VcastGeneration_RecommissioningMaintenanceLock(void);
#endif /* LEGACY_NATIVE_OBSERVER_H_ */
