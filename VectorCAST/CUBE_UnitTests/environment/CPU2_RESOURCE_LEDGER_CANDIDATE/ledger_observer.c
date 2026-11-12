#include "ledger_observer.h"
#include <string.h>
#include <stddef.h>
static LedgerObservation g_observation;
static void Capture(uint32_t site_id, uint32_t parent_id, uint64_t left, uint64_t right)
{
    uint32_t index = g_observation.count;
    if (index < LEDGER_EVENT_CAPACITY) {
        g_observation.events[index].site_id = site_id;
        g_observation.events[index].parent_id = parent_id;
        g_observation.events[index].left = left;
        g_observation.events[index].right = right;
    } else {
        g_observation.overflow = 1U;
    }
    g_observation.count++;
}
#define TEST_RESOURCE_LEDGER_OPERATION_GENERATION 17UL
#define TEST_RESOURCE_LEDGER_INITIAL_CRC32C 0xA6939BFBUL
static void TestSafetyResourceLedger_Reseal(
    SafetyResourceLedgerCandidateState *state)
{
    state->state_crc32c =
        SafetyResourceLedgerCandidate_CalculateCrc(state);
    state->state_crc32c_inverse = ~state->state_crc32c;
}
static SafetyResourceLedgerCandidateResult TestSafetyResourceLedger_Apply(
    SafetyResourceLedgerCandidateState *state,
    SafetyResourceLedgerCandidateResource resource,
    SafetyResourceLedgerCandidateFact fact)
{
    return SafetyResourceLedgerCandidate_ApplyFact(
        state,
        state->operation_generation,
        state->ledger_generation,
        resource,
        fact);
}
static void TestSafetyResourceLedger_CheckOnlyResource(
    const SafetyResourceLedgerCandidateState *state,
    SafetyResourceLedgerCandidateResource resource,
    SafetyResourceLedgerCandidatePhase expected_phase,
    bool expected_live,
    bool expected_obligation,
    uint32_t context_parent)
{
    uint32_t resource_index;
    const uint32_t selected_index = (uint32_t)resource;
    const uint32_t selected_bit = UINT32_C(1) << selected_index;
    const uint32_t expected_live_mask =
        expected_live ? selected_bit : UINT32_C(0);
    const uint32_t expected_obligation_mask =
        expected_obligation ? selected_bit : UINT32_C(0);

    Capture(
        1U,
        context_parent,
        (uint64_t)(state->live_acquired_resource_mask),
        (uint64_t)(expected_live_mask));
    Capture(
        2U,
        context_parent,
        (uint64_t)(state->cleanup_obligation_mask),
        (uint64_t)(expected_obligation_mask));
    for (resource_index = 0U;
         resource_index <
             (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COUNT;
         resource_index++) {
        uint32_t required_phase =
            (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_NOT_HELD;

        if (resource_index == selected_index) {
            required_phase = (uint32_t)expected_phase;
        }
        Capture(
        3U,
        context_parent,
        (uint64_t)(state->resource_phase[resource_index]),
        (uint64_t)(required_phase));
    }
    return;
}
static void TestSafetyResourceLedger_HoldUart6Role(
    SafetyResourceLedgerCandidateState *state,
    SafetyResourceLedgerCandidateResource resource,
    uint32_t context_parent)
{
    Capture(
        111U,
        context_parent,
        (uint64_t)(TestSafetyResourceLedger_Apply( state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    Capture(
        112U,
        context_parent,
        (uint64_t)(TestSafetyResourceLedger_Apply( state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_HELD)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    return;
}
static void TestSafetyResourceLedger_Init(void)
{
    SafetyResourceLedgerCandidateState state = {0};
    SafetyResourceLedgerCandidateState before = {0};
    uint32_t resource_index;
    uint32_t stale_ledger_generation;

    (void)memset(&state, 0xA5, sizeof(state));
    Capture(
        4U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_Init( TEST_RESOURCE_LEDGER_OPERATION_GENERATION, &state)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    Capture(
        5U,
        0U,
        (uint64_t)(sizeof(state)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_STRUCT_SIZE));
    Capture(
        6U,
        0U,
        (uint64_t)(state.schema_version),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_SCHEMA_VERSION));
    Capture(
        7U,
        0U,
        (uint64_t)(state.struct_size),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_STRUCT_SIZE));
    Capture(
        8U,
        0U,
        (uint64_t)(state.operation_generation),
        (uint64_t)(TEST_RESOURCE_LEDGER_OPERATION_GENERATION));
    Capture(
        9U,
        0U,
        (uint64_t)(state.ledger_generation),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_INITIAL_GENERATION));
    Capture(
        10U,
        0U,
        (uint64_t)(state.live_acquired_resource_mask),
        (uint64_t)(0U));
    Capture(
        11U,
        0U,
        (uint64_t)(state.cleanup_obligation_mask),
        (uint64_t)(0U));
    Capture(
        12U,
        0U,
        (uint64_t)(state.state_crc32c),
        (uint64_t)(TEST_RESOURCE_LEDGER_INITIAL_CRC32C));
    Capture(
        13U,
        0U,
        (uint64_t)(state.state_crc32c_inverse),
        (uint64_t)((~state.state_crc32c)));
    Capture(
        14U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_IsValid(&state)),
        (uint64_t)(1));
    for (resource_index = 0U;
         resource_index <
             (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COUNT;
         resource_index++) {
        Capture(
        15U,
        0U,
        (uint64_t)(state.resource_phase[resource_index]),
        (uint64_t)((uint32_t) SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_NOT_HELD));
        Capture(
        16U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_NeedsContainment( &state, state.operation_generation, state.ledger_generation, (SafetyResourceLedgerCandidateResource)resource_index)),
        (uint64_t)(0));
    }
    before = state;
    Capture(
        17U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_NeedsContainment( &state, state.operation_generation - 1U, state.ledger_generation, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE)),
        (uint64_t)(1));
    Capture(
        18U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_NeedsContainment( &state, state.operation_generation + 1U, state.ledger_generation, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE)),
        (uint64_t)(1));
    Capture(
        19U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_NeedsContainment( &state, 0U, state.ledger_generation, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE)),
        (uint64_t)(1));
    Capture(
        20U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_NeedsContainment( &state, state.operation_generation, state.ledger_generation - 1U, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE)),
        (uint64_t)(1));
    Capture(
        21U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_NeedsContainment( &state, state.operation_generation, state.ledger_generation + 1U, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE)),
        (uint64_t)(1));
    Capture(
        22U,
        0U,
        (uint64_t)(memcmp(&state, &before, sizeof(state))),
        (uint64_t)(0));

    stale_ledger_generation = state.ledger_generation;
    Capture(
        23U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &state, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_MOTION_LEASE, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    before = state;
    Capture(
        24U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_NeedsContainment( &state, state.operation_generation, stale_ledger_generation, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE)),
        (uint64_t)(1));
    Capture(
        25U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_NeedsContainment( &state, state.operation_generation, state.ledger_generation, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE)),
        (uint64_t)(0));
    Capture(
        26U,
        0U,
        (uint64_t)(memcmp(&state, &before, sizeof(state))),
        (uint64_t)(0));

    Capture(
        27U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_Init(UINT32_MAX, &state)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    before = state;
    Capture(
        28U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_NeedsContainment( &state, UINT32_MAX, state.ledger_generation, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE)),
        (uint64_t)(0));
    Capture(
        29U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_NeedsContainment( &state, UINT32_MAX - 1U, state.ledger_generation, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE)),
        (uint64_t)(1));
    Capture(
        30U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_NeedsContainment( &state, UINT32_MAX, state.ledger_generation - 1U, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE)),
        (uint64_t)(1));
    Capture(
        31U,
        0U,
        (uint64_t)(memcmp(&state, &before, sizeof(state))),
        (uint64_t)(0));

    (void)memset(&state, 0xA5, sizeof(state));
    Capture(
        32U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_Init(0U, &state)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT));
    for (resource_index = 0U;
         resource_index < (uint32_t)(sizeof(state));
         resource_index++) {
        const unsigned char *bytes = (const unsigned char *)&state;

        Capture(
        33U,
        0U,
        (uint64_t)(bytes[resource_index]),
        (uint64_t)(0U));
    }
    Capture(
        34U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_Init( TEST_RESOURCE_LEDGER_OPERATION_GENERATION, NULL)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT));
    return;
}
LedgerObservation VcastLedger_Init(void)
{
    (void)memset(&g_observation,0,sizeof(g_observation));
    TestSafetyResourceLedger_Init();
    return g_observation;
}

static void TestSafetyResourceLedger_AllResourceLifecycles(void)
{
    uint32_t resource_index;

    for (resource_index = 0U;
         resource_index <
             (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COUNT;
         resource_index++) {
        SafetyResourceLedgerCandidateState state = {0};
        SafetyResourceLedgerCandidateResource resource =
            (SafetyResourceLedgerCandidateResource)resource_index;

        Capture(
        35U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_Init( TEST_RESOURCE_LEDGER_OPERATION_GENERATION + resource_index, &state)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
        Capture(
        36U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
        Capture(
        37U,
        0U,
        (uint64_t)(state.resource_phase[resource_index]),
        (uint64_t)((uint32_t) SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_ACQUIRING));
        TestSafetyResourceLedger_CheckOnlyResource( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_ACQUIRING, false, true, 38U);
        Capture(
        39U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_NeedsContainment( &state, state.operation_generation, state.ledger_generation, resource)),
        (uint64_t)(1));

        Capture(
        40U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_HELD)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
        Capture(
        41U,
        0U,
        (uint64_t)(state.resource_phase[resource_index]),
        (uint64_t)((uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD));
        TestSafetyResourceLedger_CheckOnlyResource( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD, true, true, 42U);

        Capture(
        43U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_RELEASE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
        Capture(
        44U,
        0U,
        (uint64_t)(state.resource_phase[resource_index]),
        (uint64_t)((uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_RELEASING));
        TestSafetyResourceLedger_CheckOnlyResource( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_RELEASING, true, true, 45U);

        Capture(
        46U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_NEUTRAL)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
        Capture(
        47U,
        0U,
        (uint64_t)(state.resource_phase[resource_index]),
        (uint64_t)((uint32_t) SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_NOT_HELD));
        TestSafetyResourceLedger_CheckOnlyResource( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_NOT_HELD, false, false, 48U);
        Capture(
        49U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_NeedsContainment( &state, state.operation_generation, state.ledger_generation, resource)),
        (uint64_t)(0));
        Capture(
        50U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_IsValid(&state)),
        (uint64_t)(1));
        Capture(
        51U,
        0U,
        (uint64_t)(state.ledger_generation),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_INITIAL_GENERATION + 4U));
    }

    return;
}
LedgerObservation VcastLedger_AllResourceLifecycles(void)
{
    (void)memset(&g_observation,0,sizeof(g_observation));
    TestSafetyResourceLedger_AllResourceLifecycles();
    return g_observation;
}

static void TestSafetyResourceLedger_UnknownCleanup(void)
{
    SafetyResourceLedgerCandidateState state = {0};
    const SafetyResourceLedgerCandidateResource resource =
        SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_MOTION_LEASE;

    Capture(
        52U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_Init( TEST_RESOURCE_LEDGER_OPERATION_GENERATION, &state)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    Capture(
        53U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    Capture(
        54U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_MARK_UNKNOWN)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    Capture(
        55U,
        0U,
        (uint64_t)(state.resource_phase[(uint32_t)resource]),
        (uint64_t)((uint32_t) SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_UNKNOWN_CLEANUP_REQUIRED));
    TestSafetyResourceLedger_CheckOnlyResource( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_UNKNOWN_CLEANUP_REQUIRED, false, true, 56U);
    Capture(
        57U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_NEUTRAL)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));

    Capture(
        58U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    Capture(
        59U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_HELD)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    Capture(
        60U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_RELEASE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    Capture(
        61U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_MARK_UNKNOWN)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    TestSafetyResourceLedger_CheckOnlyResource( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_UNKNOWN_CLEANUP_REQUIRED, true, true, 62U);
    Capture(
        63U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_RELEASE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_TRANSITION_INVALID));
    Capture(
        64U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_NEUTRAL)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    Capture(
        65U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_NeedsContainment( &state, state.operation_generation, state.ledger_generation, resource)),
        (uint64_t)(0));
    return;
}
LedgerObservation VcastLedger_UnknownCleanup(void)
{
    (void)memset(&g_observation,0,sizeof(g_observation));
    TestSafetyResourceLedger_UnknownCleanup();
    return g_observation;
}

static void TestSafetyResourceLedger_Idempotence(void)
{
    SafetyResourceLedgerCandidateState state = {0};
    SafetyResourceLedgerCandidateState before = {0};
    const SafetyResourceLedgerCandidateResource resource =
        SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_SENSOR_SAFE_SESSION;

    Capture(
        66U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_Init( TEST_RESOURCE_LEDGER_OPERATION_GENERATION, &state)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    Capture(
        67U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    before = state;
    Capture(
        68U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_NO_CHANGE));
    Capture(
        69U,
        0U,
        (uint64_t)(memcmp(&state, &before, sizeof(state))),
        (uint64_t)(0));

    Capture(
        70U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_HELD)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    before = state;
    Capture(
        71U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_HELD)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_NO_CHANGE));
    Capture(
        72U,
        0U,
        (uint64_t)(memcmp(&state, &before, sizeof(state))),
        (uint64_t)(0));

    Capture(
        73U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_RELEASE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    before = state;
    Capture(
        74U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_RELEASE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_NO_CHANGE));
    Capture(
        75U,
        0U,
        (uint64_t)(memcmp(&state, &before, sizeof(state))),
        (uint64_t)(0));

    Capture(
        76U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_MARK_UNKNOWN)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    before = state;
    Capture(
        77U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_MARK_UNKNOWN)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_NO_CHANGE));
    Capture(
        78U,
        0U,
        (uint64_t)(memcmp(&state, &before, sizeof(state))),
        (uint64_t)(0));

    Capture(
        79U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_NEUTRAL)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    before = state;
    Capture(
        80U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_NEUTRAL)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_NO_CHANGE));
    Capture(
        81U,
        0U,
        (uint64_t)(memcmp(&state, &before, sizeof(state))),
        (uint64_t)(0));
    return;
}
LedgerObservation VcastLedger_Idempotence(void)
{
    (void)memset(&g_observation,0,sizeof(g_observation));
    TestSafetyResourceLedger_Idempotence();
    return g_observation;
}

static void TestSafetyResourceLedger_RejectionPreservesState(void)
{
    SafetyResourceLedgerCandidateState state = {0};
    SafetyResourceLedgerCandidateState replay_state = {0};
    SafetyResourceLedgerCandidateState before = {0};
    const SafetyResourceLedgerCandidateResource resource =
        SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE;

    Capture(
        89U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_Init( TEST_RESOURCE_LEDGER_OPERATION_GENERATION, &state)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));

    replay_state = state;
    Capture(
        90U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &replay_state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    before = replay_state;
    Capture(
        91U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_ApplyFact( &replay_state, replay_state.operation_generation, SAFETY_RESOURCE_LEDGER_CANDIDATE_INITIAL_GENERATION, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_HELD)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_STALE_GENERATION));
    Capture(
        92U,
        0U,
        (uint64_t)(memcmp(&replay_state, &before, sizeof(replay_state))),
        (uint64_t)(0));

    before = state;
    Capture(
        93U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_ApplyFact( &state, state.operation_generation + 1U, state.ledger_generation, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_STALE_GENERATION));
    Capture(
        94U,
        0U,
        (uint64_t)(memcmp(&state, &before, sizeof(state))),
        (uint64_t)(0));
    Capture(
        95U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_ApplyFact( &state, state.operation_generation, state.ledger_generation + 1U, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_STALE_GENERATION));
    Capture(
        96U,
        0U,
        (uint64_t)(memcmp(&state, &before, sizeof(state))),
        (uint64_t)(0));
    Capture(
        97U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_HELD)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_TRANSITION_INVALID));
    Capture(
        98U,
        0U,
        (uint64_t)(memcmp(&state, &before, sizeof(state))),
        (uint64_t)(0));
    Capture(
        99U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_ApplyFact( &state, state.operation_generation, state.ledger_generation, (SafetyResourceLedgerCandidateResource) SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COUNT, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT));
    Capture(
        100U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_ApplyFact( &state, state.operation_generation, state.ledger_generation, (SafetyResourceLedgerCandidateResource)(-1), SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT));
    Capture(
        101U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_ApplyFact( &state, state.operation_generation, state.ledger_generation, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_UNSPECIFIED)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT));
    Capture(
        102U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_ApplyFact( &state, state.operation_generation, state.ledger_generation, resource, (SafetyResourceLedgerCandidateFact)(-1))),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT));
    Capture(
        103U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_ApplyFact( &state, state.operation_generation, state.ledger_generation, resource, (SafetyResourceLedgerCandidateFact)6)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT));
    Capture(
        104U,
        0U,
        (uint64_t)(memcmp(&state, &before, sizeof(state))),
        (uint64_t)(0));

    state.ledger_generation = UINT32_MAX;
    TestSafetyResourceLedger_Reseal(&state);
    Capture(
        105U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_IsValid(&state)),
        (uint64_t)(1));
    before = state;
    Capture(
        106U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_GENERATION_EXHAUSTED));
    Capture(
        107U,
        0U,
        (uint64_t)(memcmp(&state, &before, sizeof(state))),
        (uint64_t)(0));

    state.state_crc32c ^= 1U;
    before = state;
    Capture(
        108U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &state, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_STATE_INVALID));
    Capture(
        109U,
        0U,
        (uint64_t)(memcmp(&state, &before, sizeof(state))),
        (uint64_t)(0));
    Capture(
        110U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_ApplyFact( NULL, TEST_RESOURCE_LEDGER_OPERATION_GENERATION, 1U, resource, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT));
    return;
}
LedgerObservation VcastLedger_RejectionPreservesState(void)
{
    (void)memset(&g_observation,0,sizeof(g_observation));
    TestSafetyResourceLedger_RejectionPreservesState();
    return g_observation;
}

static void TestSafetyResourceLedger_Uart6Roles(void)
{
    SafetyResourceLedgerCandidateState state = {0};
    SafetyResourceLedgerCandidateState conflict_state = {0};
    SafetyResourceLedgerCandidateState before = {0};


    Capture(
        113U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_Init( TEST_RESOURCE_LEDGER_OPERATION_GENERATION, &state)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    TestSafetyResourceLedger_HoldUart6Role(
        &state,
        SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_HANDOFF_NEUTRAL, 114U);
    (void)0;
    before = state;
    Capture(
        115U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &state, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_SAFE_OWNER, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_UART6_ROLE_CONFLICT));
    Capture(
        116U,
        0U,
        (uint64_t)(memcmp(&state, &before, sizeof(state))),
        (uint64_t)(0));

    Capture(
        117U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_Init( TEST_RESOURCE_LEDGER_OPERATION_GENERATION + 1U, &conflict_state)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    Capture(
        118U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &conflict_state, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_HANDOFF_NEUTRAL, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    before = conflict_state;
    Capture(
        119U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &conflict_state, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_SAFE_OWNER, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_UART6_ROLE_CONFLICT));
    Capture(
        120U,
        0U,
        (uint64_t)(memcmp(&conflict_state, &before, sizeof(conflict_state))),
        (uint64_t)(0));
    Capture(
        121U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &conflict_state, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_HANDOFF_NEUTRAL, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_MARK_UNKNOWN)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    before = conflict_state;
    Capture(
        122U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &conflict_state, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_SAFE_OWNER, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_UART6_ROLE_CONFLICT));
    Capture(
        123U,
        0U,
        (uint64_t)(memcmp(&conflict_state, &before, sizeof(conflict_state))),
        (uint64_t)(0));

    Capture(
        124U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_Init( TEST_RESOURCE_LEDGER_OPERATION_GENERATION + 2U, &conflict_state)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    TestSafetyResourceLedger_HoldUart6Role(
        &conflict_state,
        SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_HANDOFF_NEUTRAL, 125U);
    (void)0;
    Capture(
        126U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &conflict_state, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_HANDOFF_NEUTRAL, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_RELEASE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    before = conflict_state;
    Capture(
        127U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &conflict_state, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_SAFE_OWNER, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_UART6_ROLE_CONFLICT));
    Capture(
        128U,
        0U,
        (uint64_t)(memcmp(&conflict_state, &before, sizeof(conflict_state))),
        (uint64_t)(0));
    Capture(
        129U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &conflict_state, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_HANDOFF_NEUTRAL, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_MARK_UNKNOWN)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    before = conflict_state;
    Capture(
        130U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &conflict_state, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_SAFE_OWNER, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_UART6_ROLE_CONFLICT));
    Capture(
        131U,
        0U,
        (uint64_t)(memcmp(&conflict_state, &before, sizeof(conflict_state))),
        (uint64_t)(0));

    before = state;

    Capture(
        132U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_ConvertUart6Role( &state, state.operation_generation + 1U, state.ledger_generation, SAFETY_RESOURCE_LEDGER_CANDIDATE_UART_CONVERSION_NEUTRAL_TO_SAFE_OWNER)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_STALE_GENERATION));
    Capture(
        133U,
        0U,
        (uint64_t)(memcmp(&state, &before, sizeof(state))),
        (uint64_t)(0));
    Capture(
        134U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_ConvertUart6Role( &state, state.operation_generation, state.ledger_generation + 1U, SAFETY_RESOURCE_LEDGER_CANDIDATE_UART_CONVERSION_NEUTRAL_TO_SAFE_OWNER)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_STALE_GENERATION));
    Capture(
        135U,
        0U,
        (uint64_t)(memcmp(&state, &before, sizeof(state))),
        (uint64_t)(0));

    Capture(
        136U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_ConvertUart6Role( &state, state.operation_generation, state.ledger_generation, SAFETY_RESOURCE_LEDGER_CANDIDATE_UART_CONVERSION_NEUTRAL_TO_SAFE_OWNER)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    Capture(
        137U,
        0U,
        (uint64_t)(state.resource_phase[ (uint32_t) SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_HANDOFF_NEUTRAL]),
        (uint64_t)((uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_NOT_HELD));
    Capture(
        138U,
        0U,
        (uint64_t)(state.resource_phase[ (uint32_t) SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_SAFE_OWNER]),
        (uint64_t)((uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD));
    TestSafetyResourceLedger_CheckOnlyResource( &state, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_SAFE_OWNER, SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD, true, true, 139U);

    Capture(
        140U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_ConvertUart6Role( &state, state.operation_generation, state.ledger_generation, SAFETY_RESOURCE_LEDGER_CANDIDATE_UART_CONVERSION_SAFE_OWNER_TO_RESTORE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    Capture(
        141U,
        0U,
        (uint64_t)(state.resource_phase[ (uint32_t) SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_RESTORE_CAPABILITY]),
        (uint64_t)((uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD));
    TestSafetyResourceLedger_CheckOnlyResource( &state, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_RESTORE_CAPABILITY, SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD, true, true, 142U);
    Capture(
        143U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_ConvertUart6Role( &state, state.operation_generation, state.ledger_generation, SAFETY_RESOURCE_LEDGER_CANDIDATE_UART_CONVERSION_RESTORE_TO_SAFE_OWNER)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    Capture(
        144U,
        0U,
        (uint64_t)(state.resource_phase[ (uint32_t) SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_SAFE_OWNER]),
        (uint64_t)((uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD));
    TestSafetyResourceLedger_CheckOnlyResource( &state, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_SAFE_OWNER, SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD, true, true, 145U);
    Capture(
        146U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_IsValid(&state)),
        (uint64_t)(1));

    before = state;
    Capture(
        147U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_ConvertUart6Role( &state, state.operation_generation, state.ledger_generation, SAFETY_RESOURCE_LEDGER_CANDIDATE_UART_CONVERSION_UNSPECIFIED)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT));
    Capture(
        148U,
        0U,
        (uint64_t)(memcmp(&state, &before, sizeof(state))),
        (uint64_t)(0));
    Capture(
        149U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_ConvertUart6Role( &state, state.operation_generation, state.ledger_generation, (SafetyResourceLedgerCandidateUartConversion)(-1))),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT));
    Capture(
        150U,
        0U,
        (uint64_t)(memcmp(&state, &before, sizeof(state))),
        (uint64_t)(0));
    Capture(
        151U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_ConvertUart6Role( &state, state.operation_generation, state.ledger_generation, (SafetyResourceLedgerCandidateUartConversion)4)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT));
    Capture(
        152U,
        0U,
        (uint64_t)(memcmp(&state, &before, sizeof(state))),
        (uint64_t)(0));
    Capture(
        153U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_ConvertUart6Role( &state, state.operation_generation, state.ledger_generation, SAFETY_RESOURCE_LEDGER_CANDIDATE_UART_CONVERSION_NEUTRAL_TO_SAFE_OWNER)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_TRANSITION_INVALID));
    Capture(
        154U,
        0U,
        (uint64_t)(memcmp(&state, &before, sizeof(state))),
        (uint64_t)(0));

    state.ledger_generation = UINT32_MAX;
    TestSafetyResourceLedger_Reseal(&state);
    Capture(
        155U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_IsValid(&state)),
        (uint64_t)(1));
    before = state;
    Capture(
        156U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_NeedsContainment( &state, state.operation_generation, UINT32_MAX, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE)),
        (uint64_t)(0));
    Capture(
        157U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_NeedsContainment( &state, state.operation_generation, UINT32_MAX - 1U, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE)),
        (uint64_t)(1));
    Capture(
        158U,
        0U,
        (uint64_t)(memcmp(&state, &before, sizeof(state))),
        (uint64_t)(0));
    Capture(
        159U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_ConvertUart6Role( &state, state.operation_generation, state.ledger_generation, SAFETY_RESOURCE_LEDGER_CANDIDATE_UART_CONVERSION_SAFE_OWNER_TO_RESTORE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_GENERATION_EXHAUSTED));
    Capture(
        160U,
        0U,
        (uint64_t)(memcmp(&state, &before, sizeof(state))),
        (uint64_t)(0));
    Capture(
        161U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_ConvertUart6Role( NULL, TEST_RESOURCE_LEDGER_OPERATION_GENERATION, 1U, SAFETY_RESOURCE_LEDGER_CANDIDATE_UART_CONVERSION_NEUTRAL_TO_SAFE_OWNER)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT));
    return;
}
LedgerObservation VcastLedger_Uart6Roles(void)
{
    (void)memset(&g_observation,0,sizeof(g_observation));
    TestSafetyResourceLedger_Uart6Roles();
    return g_observation;
}

static void TestSafetyResourceLedger_Integrity(void)
{
    SafetyResourceLedgerCandidateState baseline = {0};
    SafetyResourceLedgerCandidateState damaged = {0};
    SafetyResourceLedgerCandidateState semantic_state = {0};
    const uint32_t neutral_index =
        (uint32_t)
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_HANDOFF_NEUTRAL;
    const uint32_t safe_index =
        (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_SAFE_OWNER;
    const uint32_t neutral_bit = UINT32_C(1) << neutral_index;
    const uint32_t safe_bit = UINT32_C(1) << safe_index;

    Capture(
        162U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_Init( TEST_RESOURCE_LEDGER_OPERATION_GENERATION, &baseline)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));

    damaged = baseline;
    damaged.state_crc32c ^= 1U;
    Capture(
        163U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_IsValid(&damaged)),
        (uint64_t)(0));
    damaged = baseline;
    damaged.state_crc32c_inverse ^= 1U;
    Capture(
        164U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_IsValid(&damaged)),
        (uint64_t)(0));
    damaged = baseline;
    damaged.schema_version++;
    TestSafetyResourceLedger_Reseal(&damaged);
    Capture(
        165U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_IsValid(&damaged)),
        (uint64_t)(0));
    damaged = baseline;
    damaged.struct_size++;
    TestSafetyResourceLedger_Reseal(&damaged);
    Capture(
        166U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_IsValid(&damaged)),
        (uint64_t)(0));
    damaged = baseline;
    damaged.operation_generation = 0U;
    TestSafetyResourceLedger_Reseal(&damaged);
    Capture(
        167U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_IsValid(&damaged)),
        (uint64_t)(0));
    damaged = baseline;
    damaged.ledger_generation = 0U;
    TestSafetyResourceLedger_Reseal(&damaged);
    Capture(
        168U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_IsValid(&damaged)),
        (uint64_t)(0));
    damaged = baseline;
    damaged.operation_generation++;
    Capture(
        169U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_IsValid(&damaged)),
        (uint64_t)(0));
    damaged = baseline;
    damaged.ledger_generation++;
    Capture(
        170U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_IsValid(&damaged)),
        (uint64_t)(0));

    semantic_state = baseline;
    Capture(
        171U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &semantic_state, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_MOTION_LEASE, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    Capture(
        172U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &semantic_state, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_MOTION_LEASE, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_HELD)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    damaged = semantic_state;
    damaged.resource_phase[(uint32_t)
        SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_MOTION_LEASE] =
        (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_RELEASING;
    Capture(
        173U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_IsValid(&damaged)),
        (uint64_t)(0));

    semantic_state = baseline;
    Capture(
        174U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &semantic_state, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_MOTION_LEASE, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    Capture(
        175U,
        0U,
        (uint64_t)(TestSafetyResourceLedger_Apply( &semantic_state, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_MOTION_LEASE, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_MARK_UNKNOWN)),
        (uint64_t)(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK));
    damaged = semantic_state;
    damaged.live_acquired_resource_mask |=
        UINT32_C(1) <<
        (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_MOTION_LEASE;
    Capture(
        176U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_IsValid(&damaged)),
        (uint64_t)(0));

    damaged = baseline;
    damaged.live_acquired_resource_mask = UINT32_C(1) <<
        (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COUNT;
    TestSafetyResourceLedger_Reseal(&damaged);
    Capture(
        177U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_IsValid(&damaged)),
        (uint64_t)(0));
    damaged = baseline;
    damaged.cleanup_obligation_mask = UINT32_C(1) <<
        (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COUNT;
    TestSafetyResourceLedger_Reseal(&damaged);
    Capture(
        178U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_IsValid(&damaged)),
        (uint64_t)(0));
    damaged = baseline;
    damaged.live_acquired_resource_mask = 1U;
    TestSafetyResourceLedger_Reseal(&damaged);
    Capture(
        179U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_IsValid(&damaged)),
        (uint64_t)(0));
    damaged = baseline;
    damaged.resource_phase[0] =
        (uint32_t)
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_UNKNOWN_CLEANUP_REQUIRED +
        1U;
    TestSafetyResourceLedger_Reseal(&damaged);
    Capture(
        180U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_IsValid(&damaged)),
        (uint64_t)(0));
    damaged = baseline;
    damaged.resource_phase[0] =
        (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_ACQUIRING;
    damaged.live_acquired_resource_mask = 1U;
    damaged.cleanup_obligation_mask = 1U;
    TestSafetyResourceLedger_Reseal(&damaged);
    Capture(
        181U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_IsValid(&damaged)),
        (uint64_t)(0));
    damaged = baseline;
    damaged.cleanup_obligation_mask = 1U;
    TestSafetyResourceLedger_Reseal(&damaged);
    Capture(
        182U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_IsValid(&damaged)),
        (uint64_t)(0));
    damaged = baseline;
    damaged.live_acquired_resource_mask = 1U;
    damaged.cleanup_obligation_mask = 1U;
    TestSafetyResourceLedger_Reseal(&damaged);
    Capture(
        183U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_IsValid(&damaged)),
        (uint64_t)(0));
    damaged = baseline;
    damaged.resource_phase[0] =
        (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_ACQUIRING;
    TestSafetyResourceLedger_Reseal(&damaged);
    Capture(
        184U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_IsValid(&damaged)),
        (uint64_t)(0));
    damaged = baseline;
    damaged.resource_phase[0] =
        (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD;
    damaged.cleanup_obligation_mask = 1U;
    TestSafetyResourceLedger_Reseal(&damaged);
    Capture(
        185U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_IsValid(&damaged)),
        (uint64_t)(0));
    damaged = baseline;
    damaged.resource_phase[0] =
        (uint32_t)
            SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_UNKNOWN_CLEANUP_REQUIRED;
    TestSafetyResourceLedger_Reseal(&damaged);
    Capture(
        186U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_IsValid(&damaged)),
        (uint64_t)(0));
    damaged = baseline;
    damaged.resource_phase[0] =
        (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_RELEASING;
    damaged.live_acquired_resource_mask = 1U;
    TestSafetyResourceLedger_Reseal(&damaged);
    Capture(
        187U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_IsValid(&damaged)),
        (uint64_t)(0));
    damaged = baseline;
    damaged.resource_phase[neutral_index] =
        (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD;
    damaged.resource_phase[safe_index] =
        (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD;
    damaged.live_acquired_resource_mask = neutral_bit | safe_bit;
    damaged.cleanup_obligation_mask = neutral_bit | safe_bit;
    TestSafetyResourceLedger_Reseal(&damaged);
    Capture(
        188U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_IsValid(&damaged)),
        (uint64_t)(0));

    Capture(
        189U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_IsValid(NULL)),
        (uint64_t)(0));
    Capture(
        190U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_NeedsContainment( NULL, TEST_RESOURCE_LEDGER_OPERATION_GENERATION, SAFETY_RESOURCE_LEDGER_CANDIDATE_INITIAL_GENERATION, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE)),
        (uint64_t)(1));
    Capture(
        191U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_NeedsContainment( &baseline, baseline.operation_generation, baseline.ledger_generation, (SafetyResourceLedgerCandidateResource) SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COUNT)),
        (uint64_t)(1));
    Capture(
        192U,
        0U,
        (uint64_t)(SafetyResourceLedgerCandidate_NeedsContainment( &damaged, damaged.operation_generation, damaged.ledger_generation, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_SAFE_OWNER)),
        (uint64_t)(1));
    return;
}
LedgerObservation VcastLedger_Integrity(void)
{
    (void)memset(&g_observation,0,sizeof(g_observation));
    TestSafetyResourceLedger_Integrity();
    return g_observation;
}

LedgerMatrixObservation VcastLedger_PhaseFact(uint32_t phase, uint32_t fact)
{
    LedgerMatrixObservation observation = {0};
    SafetyResourceLedgerCandidateState state = {0};
    observation.init_result = (uint32_t)SafetyResourceLedgerCandidate_Init(18U + (phase * 5U) + (fact - 1U), &state);
    state.resource_phase[2] = phase;
    if (phase != 0U) {
        state.cleanup_obligation_mask = 4U;
    }
    if ((phase == 2U) || (phase == 3U) || (phase == 4U)) {
        state.live_acquired_resource_mask = 4U;
    }
    TestSafetyResourceLedger_Reseal(&state);
    observation.valid_before = (uint32_t)SafetyResourceLedgerCandidate_IsValid(&state);
    observation.before = state;
    observation.result = (uint32_t)TestSafetyResourceLedger_Apply(&state, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_MOTION_LEASE, (SafetyResourceLedgerCandidateFact)fact);
    observation.after = state;
    observation.raw_memcmp = memcmp(&state, &observation.before, sizeof(state));
    observation.valid_after = (uint32_t)SafetyResourceLedgerCandidate_IsValid(&state);
    return observation;
}
LedgerTerminalObservation VcastLedger_TerminalAdvance(void)
{
    LedgerTerminalObservation observation = {0};
    SafetyResourceLedgerCandidateState state = {0};
    observation.init_result = (uint32_t)SafetyResourceLedgerCandidate_Init(17U, &state);
    state.ledger_generation = UINT32_MAX - 1U;
    TestSafetyResourceLedger_Reseal(&state);
    observation.before = state;
    observation.valid_before = (uint32_t)SafetyResourceLedgerCandidate_IsValid(&state);
    observation.first_result = (uint32_t)TestSafetyResourceLedger_Apply(&state, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_MOTION_LEASE, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE);
    observation.first = state;
    observation.second_result = (uint32_t)TestSafetyResourceLedger_Apply(&state, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_MOTION_LEASE, SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_HELD);
    observation.after = state;
    observation.unchanged = memcmp(&observation.first, &state, sizeof(state));
    observation.valid_after = (uint32_t)SafetyResourceLedgerCandidate_IsValid(&state);
    observation.containment = (uint32_t)SafetyResourceLedgerCandidate_NeedsContainment(&state, state.operation_generation, state.ledger_generation, SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_MOTION_LEASE);
    return observation;
}
