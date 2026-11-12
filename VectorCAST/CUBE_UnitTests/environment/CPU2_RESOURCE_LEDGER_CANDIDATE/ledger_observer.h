#ifndef LEDGER_OBSERVER_H_
#define LEDGER_OBSERVER_H_
#include <stdint.h>
#include "safety_resource_ledger_candidate.h"
#define LEDGER_EVENT_CAPACITY 1024U
typedef struct {
    uint32_t site_id;
    uint32_t parent_id;
    uint64_t left;
    uint64_t right;
} LedgerRawEvent;
typedef struct {
    uint32_t count;
    uint32_t overflow;
    LedgerRawEvent events[LEDGER_EVENT_CAPACITY];
} LedgerObservation;
typedef struct {
    uint32_t init_result;
    uint32_t valid_before;
    uint32_t result;
    uint32_t valid_after;
    int32_t raw_memcmp;
    SafetyResourceLedgerCandidateState before;
    SafetyResourceLedgerCandidateState after;
} LedgerMatrixObservation;
typedef struct {
    uint32_t init_result;
    uint32_t valid_before;
    uint32_t first_result;
    uint32_t second_result;
    uint32_t valid_after;
    uint32_t containment;
    int32_t unchanged;
    SafetyResourceLedgerCandidateState before;
    SafetyResourceLedgerCandidateState first;
    SafetyResourceLedgerCandidateState after;
} LedgerTerminalObservation;
LedgerObservation VcastLedger_Init(void);
LedgerObservation VcastLedger_AllResourceLifecycles(void);
LedgerObservation VcastLedger_UnknownCleanup(void);
LedgerObservation VcastLedger_Idempotence(void);
LedgerObservation VcastLedger_RejectionPreservesState(void);
LedgerObservation VcastLedger_Uart6Roles(void);
LedgerObservation VcastLedger_Integrity(void);
LedgerMatrixObservation VcastLedger_PhaseFact(uint32_t phase, uint32_t fact);
LedgerTerminalObservation VcastLedger_TerminalAdvance(void);
#endif /* LEDGER_OBSERVER_H_ */
