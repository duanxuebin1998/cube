#ifndef SNAPSHOT_OBSERVER_H_
#define SNAPSHOT_OBSERVER_H_
#include <stdint.h>
#include "safety_config_snapshot.h"
#include "safety_config_source_integrity.h"
#include "safety_input_snapshot_internal.h"
#define SNAPSHOT_OBSERVATION_CAPACITY 1024U
typedef struct {
    uint32_t count;
    uint32_t overflow;
    uint64_t values[SNAPSHOT_OBSERVATION_CAPACITY];
} SnapshotObservation;
SnapshotObservation VcastConfig_ValidBuild(void);
SnapshotObservation VcastConfig_CommitHealthGate(void);
SnapshotObservation VcastConfig_RangeGate(void);
SnapshotObservation VcastConfig_SourceIntegrity(void);
SnapshotObservation VcastConfig_BuildOverlapGate(void);
SnapshotObservation VcastConfig_SourcePublicationLifecycle(void);
SnapshotObservation VcastConfig_CompleteOutputIntegrity(void);
SnapshotObservation VcastConfig_CompleteSourceLifecycle(void);
SnapshotObservation VcastInput_ValidBuild(void);
SnapshotObservation VcastInput_InvalidArgumentAndClear(void);
SnapshotObservation VcastInput_BuildOverlapGate(void);
SnapshotObservation VcastInput_IdentityGate(void);
SnapshotObservation VcastInput_GenerationGate(void);
SnapshotObservation VcastInput_ValueGate(void);
SnapshotObservation VcastInput_TimeGate(void);
SnapshotObservation VcastInput_AgeGate(void);
SnapshotObservation VcastInput_AllPairSkewGate(void);
SnapshotObservation VcastInput_PostStopBarrier(void);
SnapshotObservation VcastInput_CanonicalAndIntegrity(void);
#endif /* SNAPSHOT_OBSERVER_H_ */
