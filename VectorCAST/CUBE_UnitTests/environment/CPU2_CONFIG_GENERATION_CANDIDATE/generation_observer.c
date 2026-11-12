#include "generation_observer.h"
#include <string.h>
#include <stddef.h>
#include <stdbool.h>

static LegacyObservation g_capture;
static void CaptureValue(uint64_t value)
{
    if (g_capture.count < LEGACY_OBSERVATION_CAPACITY) {
        g_capture.values[g_capture.count] = value;
    } else {
        g_capture.overflow = 1U;
    }
    g_capture.count++;
}
#include "safety_config_generation_candidate.h"
static const SafetyConfigGenerationCandidateState g_test_zero_generation_state = {0};

static void TestSafetyConfig_IndependentGenerationMapping(void)
{
    SafetyConfigGenerationCandidateCompletion completion = {0};
    SafetyConfigGenerationCandidateCommissioningReceipt receipt = {0};
    SafetyConfigGenerationCandidateCommissioningReceipt replacement_receipt = {0};
    SafetyConfigGenerationCandidateState state = {0};
    SafetyConfigGenerationCandidateState state_before = {0};

    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_Init( SAFETY_CONFIG_GENERATION_CANDIDATE_FIRST_GENERATION, 4U, &state)));
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_IsValid(&state)));
    CaptureValue((uint64_t)(state.eligibility));
    CaptureValue((uint64_t)(state.safety_generation));
    CaptureValue((uint64_t)(state.first_safety_generation));
    CaptureValue((uint64_t)(state.state_crc32c));
    CaptureValue((uint64_t)(state.state_crc32c_inverse));

    completion.ordinary_generation = 4U;
    completion.persisted_crc32 = 0U;
    receipt.local_authority_receipt_tag = 0x11111111UL;
    receipt.commissioning_audit_receipt_tag = 0x22222222UL;
    receipt.coordinate_baseline_receipt_tag = 0x33333333UL;
    replacement_receipt.local_authority_receipt_tag = 0x44444444UL;
    replacement_receipt.commissioning_audit_receipt_tag = 0x55555555UL;
    replacement_receipt.coordinate_baseline_receipt_tag = 0x66666666UL;

    state_before = state;
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_ApplyCompletion( &state, completion, false)));
    CaptureValue((uint64_t)(memcmp(&state, &state_before, sizeof(state))));
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_ApplyCommissioning( &state, completion, receipt, true)));
    CaptureValue((uint64_t)(memcmp(&state, &state_before, sizeof(state))));
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_ApplyCommissioning( &state, completion, receipt, false)));
    CaptureValue((uint64_t)(state.eligibility));
    CaptureValue((uint64_t)(state.last_ordinary_generation));
    CaptureValue((uint64_t)(state.last_persisted_crc32));
    CaptureValue((uint64_t)(state.safety_generation));
    CaptureValue((uint64_t)(state.local_authority_receipt_tag));
    CaptureValue((uint64_t)(receipt.local_authority_receipt_tag));
    CaptureValue((uint64_t)(state.commissioning_audit_receipt_tag));
    CaptureValue((uint64_t)(receipt.commissioning_audit_receipt_tag));
    CaptureValue((uint64_t)(state.coordinate_baseline_receipt_tag));
    CaptureValue((uint64_t)(receipt.coordinate_baseline_receipt_tag));
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_IsValid(&state)));

    state_before = state;
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_ApplyCommissioning( &state, completion, receipt, false)));
    CaptureValue((uint64_t)(memcmp(&state, &state_before, sizeof(state))));
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_ApplyCompletion( &state, completion, true)));
    CaptureValue((uint64_t)(memcmp(&state, &state_before, sizeof(state))));
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_ApplyCompletion( &state, completion, false)));
    CaptureValue((uint64_t)(memcmp(&state, &state_before, sizeof(state))));

    completion.persisted_crc32 = 1U;
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_ApplyCompletion( &state, completion, false)));
    CaptureValue((uint64_t)(memcmp(&state, &state_before, sizeof(state))));

    completion.ordinary_generation = 3U;
    completion.persisted_crc32 = 0x11111111UL;
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_ApplyCompletion( &state, completion, false)));
    CaptureValue((uint64_t)(memcmp(&state, &state_before, sizeof(state))));

    completion.ordinary_generation = 100U;
    completion.persisted_crc32 = 0x22222222UL;
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_ApplyCompletion( &state, completion, false)));
    CaptureValue((uint64_t)(state.last_ordinary_generation));
    CaptureValue((uint64_t)(state.safety_generation));

    state_before = state;
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_RevokeForFactoryReset( &state, 0U, false)));
    CaptureValue((uint64_t)(memcmp(&state, &state_before, sizeof(state))));
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_RevokeForFactoryReset( &state, 0x77777777UL, true)));
    CaptureValue((uint64_t)(memcmp(&state, &state_before, sizeof(state))));
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_RevokeForFactoryReset( &state, 0x77777777UL, false)));
    CaptureValue((uint64_t)(state.eligibility));
    CaptureValue((uint64_t)(state.safety_generation));
    CaptureValue((uint64_t)(state.last_ordinary_generation));
    CaptureValue((uint64_t)(state.local_authority_receipt_tag));
    CaptureValue((uint64_t)(receipt.local_authority_receipt_tag));
    CaptureValue((uint64_t)(state.factory_reset_audit_receipt_tag));

    state_before = state;
    completion.ordinary_generation = 101U;
    completion.persisted_crc32 = 0x33333333UL;
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_ApplyCompletion( &state, completion, false)));
    CaptureValue((uint64_t)(memcmp(&state, &state_before, sizeof(state))));
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_RevokeForFactoryReset( &state, 0x77777777UL, false)));
    CaptureValue((uint64_t)(memcmp(&state, &state_before, sizeof(state))));
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_RevokeForFactoryReset( &state, 0x88888888UL, false)));
    CaptureValue((uint64_t)(memcmp(&state, &state_before, sizeof(state))));

    completion.ordinary_generation = 3U;
    completion.persisted_crc32 = 0x99999999UL;
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_ApplyCommissioning( &state, completion, replacement_receipt, true)));
    CaptureValue((uint64_t)(memcmp(&state, &state_before, sizeof(state))));
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_ApplyCommissioning( &state, completion, replacement_receipt, false)));
    CaptureValue((uint64_t)(state.eligibility));
    CaptureValue((uint64_t)(state.safety_generation));
    CaptureValue((uint64_t)(state.last_ordinary_generation));
    CaptureValue((uint64_t)(state.last_persisted_crc32));
    CaptureValue((uint64_t)(state.local_authority_receipt_tag));
    CaptureValue((uint64_t)(replacement_receipt.local_authority_receipt_tag));
    CaptureValue((uint64_t)(state.factory_reset_audit_receipt_tag));
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_IsValid(&state)));

    state_before = state;
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_RevokeForFactoryReset( &state, 0x77777777UL, false)));
    CaptureValue((uint64_t)(memcmp(&state, &state_before, sizeof(state))));

    completion.ordinary_generation = 4U;
    completion.persisted_crc32 = 0x44444444UL;
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_ApplyCompletion( &state, completion, false)));
    CaptureValue((uint64_t)(state.maintenance_locked));
    CaptureValue((uint64_t)(state.last_ordinary_generation));
    CaptureValue((uint64_t)(state.safety_generation));
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_IsValid(&state)));

    state_before = state;
    completion.ordinary_generation = 5U;
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_ApplyCompletion( &state, completion, false)));
    CaptureValue((uint64_t)(memcmp(&state, &state_before, sizeof(state))));
    return;
}
LegacyObservation VcastGeneration_IndependentGenerationMapping(void)
{
    (void)memset(&g_capture, 0, sizeof(g_capture));
    TestSafetyConfig_IndependentGenerationMapping();
    return g_capture;
}

static void TestSafetyConfig_GenerationFailureClosure(void)
{
    SafetyConfigGenerationCandidateCompletion completion = {0};
    SafetyConfigGenerationCandidateCommissioningReceipt receipt = {0};
    SafetyConfigGenerationCandidateState state = {0};
    SafetyConfigGenerationCandidateState state_before = {0};

    (void)memset(&state, 0xA5, sizeof(state));
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_Init(0U, 4U, &state)));
    CaptureValue((uint64_t)(memcmp( &state, &g_test_zero_generation_state, sizeof(state))));
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_Init(2U, 4U, &state)));
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_Init( SAFETY_CONFIG_GENERATION_CANDIDATE_FIRST_GENERATION, UINT32_MAX, &state)));
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_Init( SAFETY_CONFIG_GENERATION_CANDIDATE_FIRST_GENERATION, 4U, NULL)));

    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_Init( SAFETY_CONFIG_GENERATION_CANDIDATE_FIRST_GENERATION, 4U, &state)));
    state_before = state;
    completion.ordinary_generation = UINT32_MAX;
    completion.persisted_crc32 = 0x55555555UL;
    receipt.local_authority_receipt_tag = 0x11111111UL;
    receipt.commissioning_audit_receipt_tag = 0x22222222UL;
    receipt.coordinate_baseline_receipt_tag = 0x33333333UL;
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_ApplyCompletion( &state, completion, false)));
    CaptureValue((uint64_t)(memcmp(&state, &state_before, sizeof(state))));
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_ApplyCompletion( NULL, completion, false)));
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_ApplyCommissioning( NULL, completion, receipt, false)));
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_RevokeForFactoryReset( NULL, 1U, false)));

    completion.ordinary_generation = 1U;
    receipt.local_authority_receipt_tag = 0U;
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_ApplyCommissioning( &state, completion, receipt, false)));
    CaptureValue((uint64_t)(memcmp(&state, &state_before, sizeof(state))));
    receipt.local_authority_receipt_tag = 0x11111111UL;
    receipt.coordinate_baseline_receipt_tag = UINT32_MAX;
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_ApplyCommissioning( &state, completion, receipt, false)));
    CaptureValue((uint64_t)(memcmp(&state, &state_before, sizeof(state))));

    state.eligibility = 3U;
    state.state_crc32c =
        SafetyConfigGenerationCandidate_CalculateCrc(&state);
    state.state_crc32c_inverse = ~state.state_crc32c;
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_IsValid(&state)));
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_ApplyCompletion( &state, completion, false)));

    state = state_before;
    state.local_authority_receipt_tag = 1U;
    state.state_crc32c =
        SafetyConfigGenerationCandidate_CalculateCrc(&state);
    state.state_crc32c_inverse = ~state.state_crc32c;
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_IsValid(&state)));

    state = state_before;
    receipt.coordinate_baseline_receipt_tag = 0x33333333UL;
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_ApplyCommissioning( &state, completion, receipt, false)));
    state.local_authority_receipt_tag = 0U;
    state.state_crc32c =
        SafetyConfigGenerationCandidate_CalculateCrc(&state);
    state.state_crc32c_inverse = ~state.state_crc32c;
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_IsValid(&state)));

    state = state_before;
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_ApplyCommissioning( &state, completion, receipt, false)));
    state.eligibility =
        SAFETY_CONFIG_GENERATION_CANDIDATE_ELIGIBILITY_REVOKED;
    state.factory_reset_audit_receipt_tag = 0U;
    state.state_crc32c =
        SafetyConfigGenerationCandidate_CalculateCrc(&state);
    state.state_crc32c_inverse = ~state.state_crc32c;
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_IsValid(&state)));

    state = state_before;
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_ApplyCommissioning( &state, completion, receipt, false)));
    state.factory_reset_audit_receipt_tag = UINT32_MAX;
    state.state_crc32c =
        SafetyConfigGenerationCandidate_CalculateCrc(&state);
    state.state_crc32c_inverse = ~state.state_crc32c;
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_IsValid(&state)));

    state = state_before;
    state.state_crc32c ^= 1UL;
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_IsValid(&state)));
    state = state_before;
    state.state_crc32c_inverse ^= 1UL;
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_IsValid(&state)));
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_IsValid(NULL)));
    return;
}
LegacyObservation VcastGeneration_GenerationFailureClosure(void)
{
    (void)memset(&g_capture, 0, sizeof(g_capture));
    TestSafetyConfig_GenerationFailureClosure();
    return g_capture;
}

static void TestSafetyConfig_RecommissioningMaintenanceLock(void)
{
    SafetyConfigGenerationCandidateCompletion completion = {0};
    SafetyConfigGenerationCandidateCommissioningReceipt receipt = {0};
    SafetyConfigGenerationCandidateState state = {0};
    SafetyConfigGenerationCandidateState state_before = {0};

    completion.ordinary_generation = 1U;
    completion.persisted_crc32 = 0x01020304UL;
    receipt.local_authority_receipt_tag = 0x11111111UL;
    receipt.commissioning_audit_receipt_tag = 0x22222222UL;
    receipt.coordinate_baseline_receipt_tag = 0x33333333UL;
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_Init( SAFETY_CONFIG_GENERATION_CANDIDATE_FIRST_GENERATION, 3U, &state)));
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_ApplyCommissioning( &state, completion, receipt, false)));
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_RevokeForFactoryReset( &state, 0x44444444UL, false)));
    state_before = state;
    completion.ordinary_generation = 2U;
    completion.persisted_crc32 = 0x05060708UL;
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_ApplyCommissioning( &state, completion, receipt, false)));
    CaptureValue((uint64_t)(memcmp(&state, &state_before, sizeof(state))));
    receipt.commissioning_audit_receipt_tag = 0x66666666UL;
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_ApplyCommissioning( &state, completion, receipt, false)));
    CaptureValue((uint64_t)(state.safety_generation));
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_RevokeForFactoryReset( &state, 0x55555555UL, false)));
    completion.ordinary_generation = 0U;
    completion.persisted_crc32 = 0x090A0B0CUL;
    receipt.commissioning_audit_receipt_tag = 0x77777777UL;
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_ApplyCommissioning( &state, completion, receipt, false)));
    CaptureValue((uint64_t)(state.maintenance_locked));
    CaptureValue((uint64_t)(state.eligibility));
    CaptureValue((uint64_t)(state.safety_generation));
    CaptureValue((uint64_t)(state.last_ordinary_generation));
    CaptureValue((uint64_t)(SafetyConfigGenerationCandidate_IsValid(&state)));
    return;
}
LegacyObservation VcastGeneration_RecommissioningMaintenanceLock(void)
{
    (void)memset(&g_capture, 0, sizeof(g_capture));
    TestSafetyConfig_RecommissioningMaintenanceLock();
    return g_capture;
}
