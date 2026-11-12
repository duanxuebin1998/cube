#include "cpu2_result_gate_fault_close_observer.h"
#include <stddef.h>
#include <string.h>
static Cpu2ReleaseObservation observed;
static uint64_t Cpu2Release_CaptureU64(uint32_t source, uint64_t left, uint64_t right)
{
    (void)source;
    if (observed.value_count < 1474U) {
        observed.left[observed.value_count] = left;
        observed.right[observed.value_count] = right;
        observed.value_count++;
    } else { observed.overflow = 1U; }
    return left;
}
static int32_t Cpu2Release_CaptureI32(uint32_t source, int32_t left, int32_t right)
{
    (void)source;
    if (observed.compare_count < 228U) {
        observed.comparison[observed.compare_count] = left;
        observed.comparison_right[observed.compare_count] = right;
        observed.compare_count++;
    } else { observed.overflow = 1U; }
    return left;
}
static void Cpu2Release_CaptureBytes(uint32_t source, const void *object, size_t size)
{
    const unsigned char *bytes = (const unsigned char *)object;
    size_t index;
    (void)source;
    for (index = 0U; index < size; index++) {
        if (observed.byte_count < 768U) {
            observed.bytes[observed.byte_count] = bytes[index];
            observed.byte_count++;
        } else { observed.overflow = 1U; }
    }
}
#define TEST_GATE_NOW_MS UINT64_C(1110)
#define TEST_GATE_READ_DEADLINE_MS UINT64_C(1180)
#define TEST_GATE_STABLE_DEADLINE_MS UINT64_C(1200)
#define TEST_GATE_POST_STOP_DEADLINE_MS UINT64_C(1150)
#define TEST_GATE_MAX_COUNTER_DELTA 4UL
#define TEST_GATE_INITIAL_CLOSED_EPOCH 1UL
#define TEST_GATE_FIRST_SEQUENCE 2UL
#define TEST_GATE_SECOND_SEQUENCE 4UL
#define TEST_GATE_STATE_CRC_BYTE_COUNT 124UL
/* 一组通过现有候选接口生成的合法配置、稳定状态和结果内容。 */
typedef struct {
    SafetyConfigSnapshot config;
    SafetyInputAssembly assembly;
    SafetyFixedFrequencyConfig algorithm_config;
    SafetyFixedFrequencyState owner_state;
    SafetyStableResultCandidateState stable;
    SafetyResultContent content;
    SafetyResultGateCandidateContext context;
} TestSafetyResultGateFixture;

typedef struct {
    uint64_t prefix;
    SafetyResultGateCandidateState value;
} TestSafetyFaultResultCloseShiftedGate;

typedef struct {
    uint64_t prefix;
    SafetyRuntimeFaultResultCloseCandidateAdvance value;
} TestSafetyFaultResultCloseShiftedAdvance;

typedef struct {
    SafetyResultGateCandidateState gate;
    SafetyRuntimeFaultResultCloseCandidateAdvance advance;
} TestSafetyFaultResultCloseAdjacentArena;

typedef struct {
    SafetyRuntimeFaultResultCloseCandidateAdvance advance;
    SafetyResultGateCandidateState gate;
} TestSafetyFaultResultCloseReverseAdjacentArena;

/* host-only 重叠布局使用 union，形成 MISRA C:2012 Rule 19.2 偏离候选。 */
typedef union {
    SafetyResultGateCandidateState gate;
    SafetyRuntimeFaultResultCloseCandidateAdvance advance;
    TestSafetyFaultResultCloseShiftedGate shifted_gate;
    TestSafetyFaultResultCloseShiftedAdvance shifted_advance;
} TestSafetyFaultResultCloseOverlapArena;

/* 三种提交对象共用同一地址，用于验证任意输入输出别名均被拒绝。 */
typedef union {
    SafetyResultGateCandidateState gate;
    SafetyRuntimeFaultResultCloseCandidateAdvance advance;
    SafetyRuntimeFaultResultCloseCandidateCommit commit;
} TestSafetyFaultResultCloseCommitOverlapArena;

_Static_assert(
    offsetof(TestSafetyFaultResultCloseShiftedGate, value) == 8UL,
    "fault result close shifted gate offset changed");
_Static_assert(
    offsetof(TestSafetyFaultResultCloseShiftedAdvance, value) == 8UL,
    "fault result close shifted advance offset changed");
_Static_assert(
    offsetof(TestSafetyFaultResultCloseShiftedGate, value) <
        sizeof(SafetyRuntimeFaultResultCloseCandidateAdvance),
    "shifted gate must partially overlap fault result close output");
_Static_assert(
    offsetof(TestSafetyFaultResultCloseShiftedAdvance, value) <
        sizeof(SafetyResultGateCandidateState),
    "shifted output must partially overlap result gate");
_Static_assert(
    offsetof(TestSafetyFaultResultCloseAdjacentArena, advance) ==
        sizeof(SafetyResultGateCandidateState),
    "fault result close objects must be adjacent");
_Static_assert(
    offsetof(TestSafetyFaultResultCloseReverseAdjacentArena, gate) ==
        sizeof(SafetyRuntimeFaultResultCloseCandidateAdvance),
    "fault result close reverse objects must be adjacent");

static const SafetyRuntimeFaultResultCloseCandidateAdvance
    g_test_fault_result_close_zero_advance = {0};
static const SafetyRuntimeFaultResultCloseCandidateCommit
    g_test_fault_result_close_zero_commit = {0};


static SafetyResultGateCandidateContext TestSafetyResultGate_MakeContext(
    const SafetyConfigSnapshot *config,
    const SafetyInputAssembly *assembly);
static SafetyFixedFrequencyInputProjectionContext TestSafetyResultGate_MakeStableContext(
    const SafetyConfigSnapshot *config,
    const SafetyInputAssembly *assembly);
static SafetyInputSnapshotResult TestSafetyResultGate_BuildInput(
    SafetyInputAssembly *assembly,
    const SafetyConfigSnapshot *config,
    SafetyInputSnapshot *out_input);
static SafetyStableResultCandidateResult TestSafetyResultGate_ConsumeStableInput(
    TestSafetyResultGateFixture *fixture,
    const SafetyInputSnapshot *input,
    uint64_t now_ms);
static SafetyResultGateCandidateInputIdentity TestSafetyResultGate_MakeInputIdentity(
    const SafetyResultGateCandidateContext *context,
    const SafetyResultContent *content);
static void TestSafetyResultGate_AppendU32Le(
    uint8_t *bytes,
    size_t *offset,
    uint32_t value);
static void TestSafetyResultGate_AppendU64Le(
    uint8_t *bytes,
    size_t *offset,
    uint64_t value);
static void TestSafetyResultGate_ResealState(
    SafetyResultGateCandidateState *state);
static void TestSafetyResultGate_VisibilityIsZero(
    const SafetyResultGateCandidateState *state);
static void TestSafetyResultGate_IsTripTransitionFrom(
    const SafetyResultGateCandidateState *current,
    const SafetyResultGateCandidateState *next);
static void TestSafetyResultGate_IsTerminalClosed(
    const SafetyResultGateCandidateState *state);
static void TestSafetyResultGate_IsContextCloseTransitionFrom(
    const SafetyResultGateCandidateState *current_state,
    const SafetyResultGateCandidateState *next_state);
static void TestSafetyResultGate_CheckAbsorbingState(
    const SafetyResultGateCandidateState *state,
    SafetyResultGateCandidateResult expected_result,
    const TestSafetyResultGateFixture *fixture,
    const SafetyResultGateCandidateInputIdentity *identity);
static void TestSafetyResultGate_PrepareFixture(
    TestSafetyResultGateFixture *fixture);
static void TestSafetyResultGate_RebindStableContentToEpoch(
    TestSafetyResultGateFixture *fixture,
    uint32_t closed_gate_epoch);
static void TestSafetyResultGate_CheckRetiredPendingSource(
    bool close_from_updating);
static void TestSafetyResultGate_PrepareZeroTimeFixture(
    TestSafetyResultGateFixture *fixture);
static void TestSafetyResultGate_PreparePostStopFixture(
    TestSafetyResultGateFixture *fixture);
static void TestSafetyResultGate_AdvanceFixtureAtTime(
    TestSafetyResultGateFixture *fixture,
    uint64_t step_now_ms);
static void TestSafetyResultGate_AdvanceFixture(
    TestSafetyResultGateFixture *fixture);
static void TestSafetyResultGate_MakeClosed(
    const SafetyResultGateCandidateContext *context,
    SafetyResultGateCandidateState *state);
static void TestSafetyResultGate_MakeOpen(
    const TestSafetyResultGateFixture *fixture,
    SafetyResultGateCandidateState *state);
static void TestSafetyResultGate_InitialState(void);
static void TestSafetyResultGate_ContextClose(void);
static void TestSafetyResultGate_CompareAndOpen(void);
static void TestSafetyResultGate_ClosedEpochReplay(void);
static void TestSafetyResultGate_PendingUpdate(void);
static void TestSafetyResultGate_FullInputPendingBinding(void);
static void TestSafetyResultGate_ReaderDoubleObservation(void);
static void TestSafetyResultGate_StateCorruption(void);
static void TestSafetyResultGate_InPlaceTransitions(void);
static void TestSafetyResultGate_InvalidArgumentsAndOutput(void);
static void TestSafetyResultGate_TripAndTerminal(void);
static void TestSafetyResultGate_OpenRejections(void);
static void TestSafetyResultGate_SequenceAndDeadline(void);
static void TestSafetyResultGate_PendingRejections(void);
static void TestSafetyFaultResultClose_DecisionsMatch(
    SafetyRuntimeFaultHandoffCandidateDecision first,
    SafetyRuntimeFaultHandoffCandidateDecision second);
static void TestSafetyFaultResultClose_ApplyAndCheck(
    SafetyRuntimeFaultHandoffCandidateDecision decision,
    const SafetyResultGateCandidateState *current_gate,
    SafetyRuntimeFaultResultCloseCandidateDecisionValidation
        expected_decision_validation,
    SafetyRuntimeFaultResultCloseCandidateResult expected_apply_result,
    SafetyResultGateCandidateResult expected_close_result,
    SafetyRuntimeFaultResultCloseCandidateAdvance *advance);
static void TestSafetyFaultResultClose_RejectAndCheck(
    SafetyRuntimeFaultHandoffCandidateDecision decision,
    const SafetyResultGateCandidateState *current_gate,
    SafetyRuntimeFaultResultCloseCandidateResult expected_result);
static void TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
    SafetyRuntimeFaultHandoffCandidateDecision decision,
    const SafetyResultGateCandidateState *current_gate);
static void TestSafetyFaultResultClose_CanonicalHandoffs(void);
static void TestSafetyFaultResultClose_DecisionRejections(void);
static void TestSafetyFaultResultClose_GateOutcomes(void);
static void TestSafetyFaultResultClose_CommitBinding(void);
static void TestSafetyFaultResultClose_ArgumentsAndOverlap(void);
static void TestSafetyResultGate_IsZero(const void *object, size_t object_size);
static void TestSafetyFaultResultClose_ObserveDecisionsNotAllEqual(
    SafetyRuntimeFaultHandoffCandidateDecision first,
    SafetyRuntimeFaultHandoffCandidateDecision second);
static void TestSafetyResultGate_IndependentGolden(void);
static SafetyResultGateCandidateContext TestSafetyResultGate_MakeContext(
    const SafetyConfigSnapshot *config,
    const SafetyInputAssembly *assembly)
{
    SafetyResultGateCandidateContext context = {0};

    context.boot_incarnation_id = assembly->context.boot_incarnation_id;
    context.safety_session_epoch_id =
        assembly->context.safety_session_epoch_id;
    context.time_domain_id = assembly->context.time_domain_id;
    context.config_generation = config->source_param_generation;
    context.config_crc32c = config->config_crc32c;
    return context;
}
static SafetyFixedFrequencyInputProjectionContext TestSafetyResultGate_MakeStableContext(
    const SafetyConfigSnapshot *config,
    const SafetyInputAssembly *assembly)
{
    SafetyFixedFrequencyInputProjectionContext context = {0};

    context.boot_incarnation_id = assembly->context.boot_incarnation_id;
    context.safety_session_epoch_id =
        assembly->context.safety_session_epoch_id;
    context.time_domain_id = assembly->context.time_domain_id;
    context.config_generation = config->source_param_generation;
    context.config_crc32c = config->config_crc32c;
    context.consume_deadline_ms = TEST_GATE_STABLE_DEADLINE_MS;
    return context;
}
static SafetyInputSnapshotResult TestSafetyResultGate_BuildInput(
    SafetyInputAssembly *assembly,
    const SafetyConfigSnapshot *config,
    SafetyInputSnapshot *out_input)
{
    assembly->context.config_generation = config->source_param_generation;
    assembly->context.config_crc32c = config->config_crc32c;
    return SafetyInputSnapshot_Build(assembly, out_input);
}
static SafetyStableResultCandidateResult TestSafetyResultGate_ConsumeStableInput(
    TestSafetyResultGateFixture *fixture,
    const SafetyInputSnapshot *input,
    uint64_t now_ms)
{
    SafetyFixedFrequencyInputProjectionContext input_context = {0};
    SafetyFixedFrequencyInput projected_input = {0};
    SafetyStableResultCandidateObservedTransition observed_transition = {0};
    SafetyStableResultCandidateConsumption consumption = {0};
    SafetyStableResultCandidateResult result = {0};

    if ((fixture == NULL) || (input == NULL)) {
        return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    input_context.boot_incarnation_id =
        fixture->stable.boot_incarnation_id;
    input_context.safety_session_epoch_id =
        fixture->stable.safety_session_epoch_id;
    input_context.time_domain_id = fixture->stable.time_domain_id;
    input_context.config_generation = fixture->stable.config_generation;
    input_context.config_crc32c = fixture->stable.config_crc32c;
    input_context.consume_deadline_ms = fixture->stable.consume_deadline_ms;
    if (SafetyFixedFrequencyInputProjection_BuildForContext(
            input,
            &input_context,
            now_ms,
            &projected_input) !=
        SAFETY_FIXED_FREQUENCY_INPUT_PROJECTION_RESULT_OK) {
        return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INPUT_REJECTED;
    }
    if (SafetyFixedFrequency_Step(
            &fixture->algorithm_config,
            &projected_input,
            &fixture->owner_state,
            &observed_transition.transition) !=
        SAFETY_FIXED_FREQUENCY_RESULT_OK) {
        return SAFETY_STABLE_RESULT_CANDIDATE_RESULT_TRANSITION_INVALID;
    }
    observed_transition.source_input_content_crc32c = input->content_crc32c;
    observed_transition.source_input_content_crc32c_inverse =
        input->content_crc32c_inverse;

    result = SafetyStableResultCandidate_ConsumeTransition(
        &fixture->config,
        input,
        now_ms,
        &fixture->stable,
        &observed_transition,
        &consumption);
    if ((result == SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT) ||
        (result == SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONTENT_READY)) {
        fixture->owner_state = observed_transition.transition.next_state;
        fixture->stable = consumption.next_binding;
        fixture->content = consumption.content;
    }
    return result;
}
static SafetyResultGateCandidateInputIdentity TestSafetyResultGate_MakeInputIdentity(
    const SafetyResultGateCandidateContext *context,
    const SafetyResultContent *content)
{
    SafetyResultGateCandidateInputIdentity identity = {0};

    identity.context = *context;
    identity.source_input_content_crc32c =
        content->source_input.content_crc32c;
    identity.source_input_content_crc32c_inverse =
        content->source_input.content_crc32c_inverse;
    identity.sensor_sample_counter =
        content->source_input.sensor_sample_counter;
    return identity;
}
static void TestSafetyResultGate_AppendU32Le(
    uint8_t *bytes,
    size_t *offset,
    uint32_t value)
{
    bytes[*offset] = (uint8_t)(value & 0xFFUL);
    bytes[*offset + 1U] = (uint8_t)((value >> 8U) & 0xFFUL);
    bytes[*offset + 2U] = (uint8_t)((value >> 16U) & 0xFFUL);
    bytes[*offset + 3U] = (uint8_t)((value >> 24U) & 0xFFUL);
    *offset += 4U;
}
static void TestSafetyResultGate_AppendU64Le(
    uint8_t *bytes,
    size_t *offset,
    uint64_t value)
{
    TestSafetyResultGate_AppendU32Le(
        bytes,
        offset,
        (uint32_t)(value & UINT64_C(0xFFFFFFFF)));
    TestSafetyResultGate_AppendU32Le(
        bytes,
        offset,
        (uint32_t)(value >> 32U));
}
static void TestSafetyResultGate_ResealState(
    SafetyResultGateCandidateState *state)
{
    uint8_t bytes[TEST_GATE_STATE_CRC_BYTE_COUNT] = {0};
    size_t offset = 0U;

    bytes[offset] = (uint8_t)'S';
    offset++;
    bytes[offset] = (uint8_t)'R';
    offset++;
    bytes[offset] = (uint8_t)'G';
    offset++;
    bytes[offset] = (uint8_t)'C';
    offset++;
    TestSafetyResultGate_AppendU32Le(bytes, &offset, state->schema_version);
    TestSafetyResultGate_AppendU32Le(bytes, &offset, state->struct_size);
    TestSafetyResultGate_AppendU32Le(bytes, &offset, state->gate_state);
    TestSafetyResultGate_AppendU32Le(bytes, &offset, state->gate_epoch);
    TestSafetyResultGate_AppendU64Le(
        bytes, &offset, state->boot_incarnation_id);
    TestSafetyResultGate_AppendU64Le(
        bytes, &offset, state->safety_session_epoch_id);
    TestSafetyResultGate_AppendU32Le(bytes, &offset, state->time_domain_id);
    TestSafetyResultGate_AppendU32Le(
        bytes, &offset, state->config_generation);
    TestSafetyResultGate_AppendU32Le(bytes, &offset, state->config_crc32c);
    TestSafetyResultGate_AppendU32Le(
        bytes, &offset, state->last_sample_counter);
    TestSafetyResultGate_AppendU32Le(
        bytes, &offset, state->last_payload_even_sequence);
    TestSafetyResultGate_AppendU32Le(
        bytes, &offset, state->active_content_crc32c);
    TestSafetyResultGate_AppendU32Le(
        bytes, &offset, state->active_content_crc32c_inverse);
    TestSafetyResultGate_AppendU32Le(bytes, &offset, state->reserved_zero);
    TestSafetyResultGate_AppendU64Le(
        bytes, &offset, state->active_read_deadline_ms);
    TestSafetyResultGate_AppendU64Le(
        bytes, &offset, state->active_committed_at_ms);
    TestSafetyResultGate_AppendU32Le(
        bytes, &offset, state->pending_source_input_content_crc32c);
    TestSafetyResultGate_AppendU32Le(
        bytes,
        &offset,
        state->pending_source_input_content_crc32c_inverse);
    TestSafetyResultGate_AppendU32Le(
        bytes, &offset, state->pending_sensor_sample_counter);
    TestSafetyResultGate_AppendU32Le(
        bytes, &offset, state->prepared_content_crc32c);
    TestSafetyResultGate_AppendU32Le(
        bytes, &offset, state->prepared_content_crc32c_inverse);
    TestSafetyResultGate_AppendU32Le(
        bytes, &offset, state->prepared_sensor_sample_counter);
    TestSafetyResultGate_AppendU64Le(
        bytes, &offset, state->prepared_read_deadline_ms);
    TestSafetyResultGate_AppendU64Le(
        bytes, &offset, state->prepared_at_ms);
    state->state_crc32c = SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
    state->state_crc32c_inverse = ~state->state_crc32c;
}
static void TestSafetyResultGate_VisibilityIsZero(
    const SafetyResultGateCandidateState *state)
{
(void)Cpu2Release_CaptureU64(1U, (uint64_t)(state->active_content_crc32c), (uint64_t)(0U));
(void)Cpu2Release_CaptureU64(2U, (uint64_t)(state->active_content_crc32c_inverse), (uint64_t)(0U));
(void)Cpu2Release_CaptureU64(3U, (uint64_t)(state->active_read_deadline_ms), (uint64_t)(UINT64_C(0)));
(void)Cpu2Release_CaptureU64(4U, (uint64_t)(state->active_committed_at_ms), (uint64_t)(UINT64_C(0)));
(void)Cpu2Release_CaptureU64(5U, (uint64_t)(state->pending_source_input_content_crc32c), (uint64_t)(0U));
(void)Cpu2Release_CaptureU64(6U, (uint64_t)(state->pending_source_input_content_crc32c_inverse), (uint64_t)(0U));
(void)Cpu2Release_CaptureU64(7U, (uint64_t)(state->pending_sensor_sample_counter), (uint64_t)(0U));
(void)Cpu2Release_CaptureU64(8U, (uint64_t)(state->prepared_content_crc32c), (uint64_t)(0U));
(void)Cpu2Release_CaptureU64(9U, (uint64_t)(state->prepared_content_crc32c_inverse), (uint64_t)(0U));
(void)Cpu2Release_CaptureU64(10U, (uint64_t)(state->prepared_sensor_sample_counter), (uint64_t)(0U));
(void)Cpu2Release_CaptureU64(11U, (uint64_t)(state->prepared_read_deadline_ms), (uint64_t)(UINT64_C(0)));
(void)Cpu2Release_CaptureU64(12U, (uint64_t)(state->prepared_at_ms), (uint64_t)(UINT64_C(0)));
}
static void TestSafetyResultGate_IsTripTransitionFrom(
    const SafetyResultGateCandidateState *current,
    const SafetyResultGateCandidateState *next)
{
(void)Cpu2Release_CaptureU64(13U, (uint64_t)(SafetyResultGateCandidate_IsValid(current)), (uint64_t)(0U));
(void)Cpu2Release_CaptureU64(14U, (uint64_t)(SafetyResultGateCandidate_IsValid(next)), (uint64_t)(0U));
(void)Cpu2Release_CaptureU64(15U, (uint64_t)(next->gate_state), (uint64_t)((uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TRIP_CLOSED));
(void)Cpu2Release_CaptureU64(16U, (uint64_t)(next->gate_epoch), (uint64_t)((current->gate_epoch + 1U)));
(void)Cpu2Release_CaptureU64(17U, (uint64_t)(next->boot_incarnation_id), (uint64_t)(current->boot_incarnation_id));
(void)Cpu2Release_CaptureU64(18U, (uint64_t)(next->safety_session_epoch_id), (uint64_t)(current->safety_session_epoch_id));
(void)Cpu2Release_CaptureU64(19U, (uint64_t)(next->time_domain_id), (uint64_t)(current->time_domain_id));
(void)Cpu2Release_CaptureU64(20U, (uint64_t)(next->config_generation), (uint64_t)(current->config_generation));
(void)Cpu2Release_CaptureU64(21U, (uint64_t)(next->config_crc32c), (uint64_t)(current->config_crc32c));
(void)Cpu2Release_CaptureU64(22U, (uint64_t)(next->last_sample_counter), (uint64_t)(current->last_sample_counter));
(void)Cpu2Release_CaptureU64(23U, (uint64_t)(next->last_payload_even_sequence), (uint64_t)(current->last_payload_even_sequence));
TestSafetyResultGate_VisibilityIsZero(next);
}
static void TestSafetyResultGate_IsTerminalClosed(
    const SafetyResultGateCandidateState *state)
{
(void)Cpu2Release_CaptureU64(24U, (uint64_t)(SafetyResultGateCandidate_IsValid(state)), (uint64_t)(0U));
(void)Cpu2Release_CaptureU64(25U, (uint64_t)(state->gate_state), (uint64_t)((uint32_t)
                SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TERMINAL_CLOSED));
(void)Cpu2Release_CaptureU64(26U, (uint64_t)(state->gate_epoch), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_TERMINAL));
(void)Cpu2Release_CaptureU64(27U, (uint64_t)(state->boot_incarnation_id), (uint64_t)(UINT64_C(0)));
(void)Cpu2Release_CaptureU64(28U, (uint64_t)(state->safety_session_epoch_id), (uint64_t)(UINT64_C(0)));
(void)Cpu2Release_CaptureU64(29U, (uint64_t)(state->time_domain_id), (uint64_t)(0U));
(void)Cpu2Release_CaptureU64(30U, (uint64_t)(state->config_generation), (uint64_t)(0U));
(void)Cpu2Release_CaptureU64(31U, (uint64_t)(state->config_crc32c), (uint64_t)(0U));
(void)Cpu2Release_CaptureU64(32U, (uint64_t)(state->last_sample_counter), (uint64_t)(0U));
(void)Cpu2Release_CaptureU64(33U, (uint64_t)(state->last_payload_even_sequence), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_TERMINAL_EVEN));
TestSafetyResultGate_VisibilityIsZero(state);
}
static void TestSafetyResultGate_IsContextCloseTransitionFrom(
    const SafetyResultGateCandidateState *current_state,
    const SafetyResultGateCandidateState *next_state)
{
(void)Cpu2Release_CaptureU64(34U, (uint64_t)(SafetyResultGateCandidate_IsValid(current_state)), (uint64_t)(0U));
(void)Cpu2Release_CaptureU64(35U, (uint64_t)(SafetyResultGateCandidate_IsValid(next_state)), (uint64_t)(0U));
(void)Cpu2Release_CaptureU64(36U, (uint64_t)(next_state->gate_state), (uint64_t)((uint32_t)
                SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_CONTEXT_CLOSED));
(void)Cpu2Release_CaptureU64(37U, (uint64_t)(next_state->gate_epoch), (uint64_t)((current_state->gate_epoch + 1U)));
(void)Cpu2Release_CaptureU64(38U, (uint64_t)(next_state->boot_incarnation_id), (uint64_t)(current_state->boot_incarnation_id));
(void)Cpu2Release_CaptureU64(39U, (uint64_t)(next_state->safety_session_epoch_id), (uint64_t)(current_state->safety_session_epoch_id));
(void)Cpu2Release_CaptureU64(40U, (uint64_t)(next_state->time_domain_id), (uint64_t)(current_state->time_domain_id));
(void)Cpu2Release_CaptureU64(41U, (uint64_t)(next_state->config_generation), (uint64_t)(current_state->config_generation));
(void)Cpu2Release_CaptureU64(42U, (uint64_t)(next_state->config_crc32c), (uint64_t)(current_state->config_crc32c));
(void)Cpu2Release_CaptureU64(43U, (uint64_t)(next_state->last_sample_counter), (uint64_t)(current_state->last_sample_counter));
(void)Cpu2Release_CaptureU64(44U, (uint64_t)(current_state->pending_sensor_sample_counter), (uint64_t)(current_state->prepared_sensor_sample_counter));
(void)Cpu2Release_CaptureU64(45U, (uint64_t)(next_state->last_payload_even_sequence), (uint64_t)(current_state->last_payload_even_sequence));
TestSafetyResultGate_VisibilityIsZero(next_state);
}
static void TestSafetyResultGate_CheckAbsorbingState(
    const SafetyResultGateCandidateState *state,
    SafetyResultGateCandidateResult expected_result,
    const TestSafetyResultGateFixture *fixture,
    const SafetyResultGateCandidateInputIdentity *identity)
{
    SafetyResultGateCandidateState output = {0};

    (void)Cpu2Release_CaptureU64(56U, (uint64_t)(SafetyResultGateCandidate_CloseForContext(
                   state,
                   &fixture->context,
                   &output)), (uint64_t)(expected_result));
    (void)Cpu2Release_CaptureI32(57U, (int32_t)(memcmp(state, &output, sizeof(output))), (int32_t)(0));
    (void)Cpu2Release_CaptureU64(58U, (uint64_t)(SafetyResultGateCandidate_CloseFromTrip(state, &output)), (uint64_t)(expected_result));
    (void)Cpu2Release_CaptureI32(59U, (int32_t)(memcmp(state, &output, sizeof(output))), (int32_t)(0));
    (void)Cpu2Release_CaptureU64(60U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   state,
                   &fixture->context,
                   state->gate_epoch,
                   &fixture->config,
                   &fixture->stable,
                   &fixture->content,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(expected_result));
    (void)Cpu2Release_CaptureI32(61U, (int32_t)(memcmp(state, &output, sizeof(output))), (int32_t)(0));
    (void)Cpu2Release_CaptureU64(62U, (uint64_t)(SafetyResultGateCandidate_AnnounceInputPending(
                   state,
                   identity,
                   &output)), (uint64_t)(expected_result));
    (void)Cpu2Release_CaptureI32(63U, (int32_t)(memcmp(state, &output, sizeof(output))), (int32_t)(0));
    (void)Cpu2Release_CaptureU64(64U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   state,
                   &fixture->config,
                   &fixture->stable,
                   &fixture->content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(expected_result));
    (void)Cpu2Release_CaptureI32(65U, (int32_t)(memcmp(state, &output, sizeof(output))), (int32_t)(0));
    (void)Cpu2Release_CaptureU64(66U, (uint64_t)(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   state,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   &output)), (uint64_t)(expected_result));
    (void)Cpu2Release_CaptureI32(67U, (int32_t)(memcmp(state, &output, sizeof(output))), (int32_t)(0));
    return;
}
static void TestSafetyResultGate_PrepareFixture(
    TestSafetyResultGateFixture *fixture)
{
    SafetyConfigSourceSnapshot source =
        SafetyTest_MakeConfigSource();
    SafetyFixedFrequencyInputProjectionContext stable_context = {0};
    SafetyInputSnapshot input = {0};
    SafetyStableResultCandidateResult stable_result =
        SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    uint32_t index;

    (void)memset(fixture, 0, sizeof(*fixture));
    (void)Cpu2Release_CaptureU64(68U, (uint64_t)(SafetyConfigSnapshot_Build(&source, &fixture->config)), (uint64_t)(SAFETY_CONFIG_SNAPSHOT_RESULT_OK));
    (void)Cpu2Release_CaptureU64(69U, (uint64_t)(SafetyFixedFrequencyConfigProjection_Build(
            &fixture->config, &fixture->algorithm_config)), (uint64_t)(SAFETY_FIXED_FREQUENCY_CONFIG_PROJECTION_RESULT_OK));
    fixture->assembly = SafetyTest_MakeInputAssembly();
    fixture->context = TestSafetyResultGate_MakeContext(
        &fixture->config,
        &fixture->assembly);
    stable_context = TestSafetyResultGate_MakeStableContext(
        &fixture->config,
        &fixture->assembly);
    (void)Cpu2Release_CaptureU64(70U, (uint64_t)(SafetyStableResultCandidate_Init(
            &fixture->config,
            &stable_context,
            TEST_GATE_INITIAL_CLOSED_EPOCH,
            TEST_GATE_MAX_COUNTER_DELTA,
            &fixture->owner_state,
            &fixture->stable)), (uint64_t)(SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT));

    for (index = 0U; index < fixture->config.stable_sample_count; index++) {
        fixture->assembly.sensor.sample_counter = 41U + index;
        (void)Cpu2Release_CaptureU64(71U, (uint64_t)(TestSafetyResultGate_BuildInput(
                &fixture->assembly,
                &fixture->config,
                &input)), (uint64_t)(SAFETY_INPUT_SNAPSHOT_RESULT_OK));
        stable_result = TestSafetyResultGate_ConsumeStableInput(
            fixture,
            &input,
            TEST_GATE_NOW_MS);
    }
    (void)Cpu2Release_CaptureU64(72U, (uint64_t)(stable_result), (uint64_t)(SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONTENT_READY));
    (void)Cpu2Release_CaptureU64(73U, (uint64_t)(SafetyStableResultCandidate_ContentMatchesState(
            &fixture->config,
            &fixture->stable,
            &fixture->content)), (uint64_t)(0U));
    return;
}
static void TestSafetyResultGate_RebindStableContentToEpoch(
    TestSafetyResultGateFixture *fixture,
    uint32_t closed_gate_epoch)
{
    SafetyFixedFrequencyInputProjectionContext stable_context = {0};
    SafetyInputSnapshot input = {0};
    SafetyStableResultCandidateResult stable_result =
        SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    uint32_t index;

    (void)Cpu2Release_CaptureU64(74U, (uint64_t)(closed_gate_epoch), (uint64_t)(0U));
(void)Cpu2Release_CaptureU64(75U, (uint64_t)(closed_gate_epoch), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_MAX_NORMAL));
(void)Cpu2Release_CaptureU64(76U, (uint64_t)(fixture->assembly.sensor.sample_counter), (uint64_t)((UINT32_MAX - fixture->config.stable_sample_count)));

    stable_context = TestSafetyResultGate_MakeStableContext(
        &fixture->config,
        &fixture->assembly);
    (void)memset(&fixture->owner_state, 0, sizeof(fixture->owner_state));
    (void)memset(&fixture->stable, 0, sizeof(fixture->stable));
    (void)memset(&fixture->content, 0, sizeof(fixture->content));
    (void)Cpu2Release_CaptureU64(77U, (uint64_t)(SafetyStableResultCandidate_Init(
            &fixture->config,
            &stable_context,
            closed_gate_epoch,
            TEST_GATE_MAX_COUNTER_DELTA,
            &fixture->owner_state,
            &fixture->stable)), (uint64_t)(SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT));

    for (index = 0U; index < fixture->config.stable_sample_count; index++) {
        fixture->assembly.sensor.sample_counter++;
        (void)Cpu2Release_CaptureU64(78U, (uint64_t)(TestSafetyResultGate_BuildInput(
                &fixture->assembly,
                &fixture->config,
                &input)), (uint64_t)(SAFETY_INPUT_SNAPSHOT_RESULT_OK));
        stable_result = TestSafetyResultGate_ConsumeStableInput(
            fixture,
            &input,
            TEST_GATE_NOW_MS);
    }
    (void)Cpu2Release_CaptureU64(79U, (uint64_t)(stable_result), (uint64_t)(SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONTENT_READY));
(void)Cpu2Release_CaptureU64(80U, (uint64_t)(fixture->stable.closed_gate_epoch), (uint64_t)(closed_gate_epoch));
(void)Cpu2Release_CaptureU64(81U, (uint64_t)(fixture->content.closed_gate_epoch), (uint64_t)(closed_gate_epoch));
(void)Cpu2Release_CaptureU64(82U, (uint64_t)(SafetyStableResultCandidate_ContentMatchesState(
            &fixture->config,
            &fixture->stable,
            &fixture->content)), (uint64_t)(0U));
    return;
}
static void TestSafetyResultGate_CheckRetiredPendingSource(
    bool close_from_updating)
{
    TestSafetyResultGateFixture fixture = {0};
    SafetyResultGateCandidateInputIdentity identity = {0};
    SafetyResultGateCandidateState opened = {0};
    SafetyResultGateCandidateState pending = {0};
    SafetyResultGateCandidateState updating = {0};
    SafetyResultGateCandidateState close_source = {0};
    SafetyResultGateCandidateState closed = {0};
    SafetyResultGateCandidateState changed_context = {0};
    SafetyResultGateCandidateState in_place = {0};
    SafetyResultGateCandidateState output = {0};
    SafetyResultGateCandidateContext next_context = {0};
    uint32_t retired_sample_counter;
    TestSafetyResultGate_PrepareFixture(&fixture);

    ;
    TestSafetyResultGate_MakeOpen(&fixture, &opened);
    TestSafetyResultGate_AdvanceFixture(&fixture);
    identity = TestSafetyResultGate_MakeInputIdentity(
        &fixture.context,
        &fixture.content);
    (void)Cpu2Release_CaptureU64(83U, (uint64_t)(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &identity,
                   &pending)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));

    if (close_from_updating) {
        (void)Cpu2Release_CaptureU64(84U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                       &pending,
                       &fixture.config,
                       &fixture.stable,
                       &fixture.content,
                       TEST_GATE_NOW_MS,
                       TEST_GATE_READ_DEADLINE_MS,
                       &updating)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
        close_source = updating;
    } else {
        close_source = pending;
    }

    (void)Cpu2Release_CaptureU64(85U, (uint64_t)(SafetyResultGateCandidate_CloseForContext(
                   &close_source,
                   &fixture.context,
                   &closed)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    TestSafetyResultGate_IsContextCloseTransitionFrom(
        &close_source,
        &closed);

    next_context = fixture.context;
    next_context.safety_session_epoch_id++;
    (void)Cpu2Release_CaptureU64(86U, (uint64_t)(SafetyResultGateCandidate_CloseForContext(
                   &close_source,
                   &next_context,
                   &changed_context)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(87U, (uint64_t)(SafetyResultGateCandidate_IsValid(&changed_context)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(88U, (uint64_t)(changed_context.gate_state), (uint64_t)((uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_CONTEXT_CLOSED));
    (void)Cpu2Release_CaptureU64(89U, (uint64_t)(changed_context.gate_epoch), (uint64_t)((close_source.gate_epoch + 1U)));
    (void)Cpu2Release_CaptureU64(90U, (uint64_t)(changed_context.boot_incarnation_id), (uint64_t)(next_context.boot_incarnation_id));
    (void)Cpu2Release_CaptureU64(91U, (uint64_t)(changed_context.safety_session_epoch_id), (uint64_t)(next_context.safety_session_epoch_id));
    (void)Cpu2Release_CaptureU64(92U, (uint64_t)(changed_context.time_domain_id), (uint64_t)(next_context.time_domain_id));
    (void)Cpu2Release_CaptureU64(93U, (uint64_t)(changed_context.config_generation), (uint64_t)(next_context.config_generation));
    (void)Cpu2Release_CaptureU64(94U, (uint64_t)(changed_context.config_crc32c), (uint64_t)(next_context.config_crc32c));
    (void)Cpu2Release_CaptureU64(95U, (uint64_t)(changed_context.last_sample_counter), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(96U, (uint64_t)(changed_context.last_payload_even_sequence), (uint64_t)(close_source.last_payload_even_sequence));
    TestSafetyResultGate_VisibilityIsZero(&changed_context);

    in_place = close_source;
    (void)Cpu2Release_CaptureU64(97U, (uint64_t)(SafetyResultGateCandidate_CloseForContext(
                   &in_place,
                   &fixture.context,
                   &in_place)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    TestSafetyResultGate_IsContextCloseTransitionFrom(
        &close_source,
        &in_place);
    (void)Cpu2Release_CaptureI32(98U, (int32_t)(memcmp(&in_place, &closed, sizeof(closed))), (int32_t)(0));

    retired_sample_counter = identity.sensor_sample_counter;
    (void)Cpu2Release_CaptureU64(99U, (uint64_t)(retired_sample_counter), (uint64_t)(fixture.config.stable_sample_count));
    (void)Cpu2Release_CaptureU64(100U, (uint64_t)(retired_sample_counter), (uint64_t)(UINT32_MAX));
    (void)Cpu2Release_CaptureU64(101U, (uint64_t)(closed.last_sample_counter), (uint64_t)(retired_sample_counter));
    fixture.assembly.sensor.sample_counter =
        retired_sample_counter - fixture.config.stable_sample_count;
    TestSafetyResultGate_RebindStableContentToEpoch(
                   &fixture,
                   closed.gate_epoch);
    (void)Cpu2Release_CaptureU64(102U, (uint64_t)(fixture.content.source_input.sensor_sample_counter), (uint64_t)(retired_sample_counter));
    (void)Cpu2Release_CaptureU64(103U, (uint64_t)(fixture.content.source_input.content_crc32c), (uint64_t)(identity.source_input_content_crc32c));
    (void)Cpu2Release_CaptureU64(104U, (uint64_t)(fixture.content.source_input.content_crc32c_inverse), (uint64_t)(identity.source_input_content_crc32c_inverse));
    (void)Cpu2Release_CaptureU64(105U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_INPUT_IDENTITY_MISMATCH));
    TestSafetyResultGate_IsTripTransitionFrom(&closed, &output);

    TestSafetyResultGate_AdvanceFixture(&fixture);
    (void)Cpu2Release_CaptureU64(106U, (uint64_t)(fixture.content.source_input.sensor_sample_counter), (uint64_t)((retired_sample_counter + 1U)));
    (void)Cpu2Release_CaptureU64(107U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(108U, (uint64_t)(output.last_sample_counter), (uint64_t)((retired_sample_counter + 1U)));
    (void)Cpu2Release_CaptureU64(109U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &output,
        TEST_GATE_SECOND_SEQUENCE,
        &fixture.content,
        TEST_GATE_SECOND_SEQUENCE,
        &output,
        &fixture.context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));
    return;
}
static void TestSafetyResultGate_PrepareZeroTimeFixture(
    TestSafetyResultGateFixture *fixture)
{
    SafetyFixedFrequencyInputProjectionContext stable_context = {0};
    SafetyInputSnapshot input = {0};
    SafetyStableResultCandidateResult stable_result =
        SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    uint32_t index;
    TestSafetyResultGate_PrepareFixture(fixture);

    ;
    fixture->assembly.context.assembled_at_ms = UINT64_C(0);
    fixture->assembly.sensor.data_age_ms = 0U;
    fixture->assembly.sensor.rx_sof_time_ms = UINT64_C(0);
    fixture->assembly.sensor.rx_complete_time_ms = UINT64_C(0);
    fixture->assembly.position.capture_time_ms = UINT64_C(0);
    fixture->assembly.motion.capture_time_ms = UINT64_C(0);
    fixture->context = TestSafetyResultGate_MakeContext(
        &fixture->config,
        &fixture->assembly);
    stable_context = TestSafetyResultGate_MakeStableContext(
        &fixture->config,
        &fixture->assembly);
    (void)memset(&fixture->owner_state, 0, sizeof(fixture->owner_state));
    (void)Cpu2Release_CaptureU64(110U, (uint64_t)(SafetyStableResultCandidate_Init(
            &fixture->config,
            &stable_context,
            TEST_GATE_INITIAL_CLOSED_EPOCH,
            TEST_GATE_MAX_COUNTER_DELTA,
            &fixture->owner_state,
            &fixture->stable)), (uint64_t)(SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT));

    for (index = 0U; index < fixture->config.stable_sample_count; index++) {
        fixture->assembly.sensor.sample_counter = 41U + index;
        (void)Cpu2Release_CaptureU64(111U, (uint64_t)(TestSafetyResultGate_BuildInput(
                &fixture->assembly,
                &fixture->config,
                &input)), (uint64_t)(SAFETY_INPUT_SNAPSHOT_RESULT_OK));
        stable_result = TestSafetyResultGate_ConsumeStableInput(
            fixture,
            &input,
            UINT64_C(0));
    }
    (void)Cpu2Release_CaptureU64(112U, (uint64_t)(stable_result), (uint64_t)(SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONTENT_READY));
(void)Cpu2Release_CaptureU64(113U, (uint64_t)(SafetyStableResultCandidate_ContentMatchesState(
            &fixture->config,
            &fixture->stable,
            &fixture->content)), (uint64_t)(0U));
    return;
}
static void TestSafetyResultGate_PreparePostStopFixture(
    TestSafetyResultGateFixture *fixture)
{
    SafetyFixedFrequencyInputProjectionContext stable_context = {0};
    SafetyInputSnapshot input = {0};
    SafetyStableResultCandidateResult stable_result =
        SAFETY_STABLE_RESULT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    uint32_t index;
    TestSafetyResultGate_PrepareFixture(fixture);

    ;
    fixture->assembly.context.post_stop.required = 1U;
    fixture->assembly.context.post_stop.counter_present = 1U;
    fixture->assembly.context.post_stop.barrier_sample_counter = 40U;
    fixture->assembly.context.post_stop.stop_receipt_tag = 201U;
    fixture->assembly.context.post_stop.stop_confirmed_at_ms = UINT64_C(990);
    fixture->assembly.context.post_stop.input_deadline_ms =
        TEST_GATE_POST_STOP_DEADLINE_MS;
    fixture->assembly.sensor.rx_sof_time_ms = UINT64_C(1010);
    fixture->assembly.sensor.rx_complete_time_ms = UINT64_C(1015);
    fixture->assembly.position.capture_time_ms = UINT64_C(1001);
    fixture->assembly.motion.capture_time_ms = UINT64_C(1002);
    fixture->context = TestSafetyResultGate_MakeContext(
        &fixture->config,
        &fixture->assembly);
    stable_context = TestSafetyResultGate_MakeStableContext(
        &fixture->config,
        &fixture->assembly);
    (void)memset(&fixture->owner_state, 0, sizeof(fixture->owner_state));
    (void)Cpu2Release_CaptureU64(114U, (uint64_t)(SafetyStableResultCandidate_Init(
            &fixture->config,
            &stable_context,
            TEST_GATE_INITIAL_CLOSED_EPOCH,
            TEST_GATE_MAX_COUNTER_DELTA,
            &fixture->owner_state,
            &fixture->stable)), (uint64_t)(SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT));

    for (index = 0U; index < fixture->config.stable_sample_count; index++) {
        fixture->assembly.sensor.sample_counter = 41U + index;
        (void)Cpu2Release_CaptureU64(115U, (uint64_t)(TestSafetyResultGate_BuildInput(
                &fixture->assembly,
                &fixture->config,
                &input)), (uint64_t)(SAFETY_INPUT_SNAPSHOT_RESULT_OK));
        stable_result = TestSafetyResultGate_ConsumeStableInput(
            fixture,
            &input,
            TEST_GATE_NOW_MS);
    }
    (void)Cpu2Release_CaptureU64(116U, (uint64_t)(stable_result), (uint64_t)(SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONTENT_READY));
(void)Cpu2Release_CaptureU64(117U, (uint64_t)(SafetyStableResultCandidate_ContentMatchesState(
            &fixture->config,
            &fixture->stable,
            &fixture->content)), (uint64_t)(0U));
    return;
}
static void TestSafetyResultGate_AdvanceFixtureAtTime(
    TestSafetyResultGateFixture *fixture,
    uint64_t step_now_ms)
{
    SafetyInputSnapshot input = {0};

    fixture->assembly.sensor.generation_before++;
    fixture->assembly.sensor.generation_after++;
    fixture->assembly.sensor.value_receipt_tag++;
    fixture->assembly.sensor.sample_counter++;
    (void)Cpu2Release_CaptureU64(118U, (uint64_t)(TestSafetyResultGate_BuildInput(
            &fixture->assembly,
            &fixture->config,
            &input)), (uint64_t)(SAFETY_INPUT_SNAPSHOT_RESULT_OK));
    (void)Cpu2Release_CaptureU64(119U, (uint64_t)(TestSafetyResultGate_ConsumeStableInput(
            fixture,
            &input,
            step_now_ms)), (uint64_t)(SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONTENT_READY));
    (void)Cpu2Release_CaptureU64(120U, (uint64_t)(SafetyStableResultCandidate_ContentMatchesState(
            &fixture->config,
            &fixture->stable,
            &fixture->content)), (uint64_t)(0U));
    return;
}
static void TestSafetyResultGate_AdvanceFixture(
    TestSafetyResultGateFixture *fixture)
{
    TestSafetyResultGate_AdvanceFixtureAtTime(
        fixture,
        TEST_GATE_NOW_MS);
    return;
}
static void TestSafetyResultGate_MakeClosed(
    const SafetyResultGateCandidateContext *context,
    SafetyResultGateCandidateState *state)
{
    (void)Cpu2Release_CaptureU64(121U, (uint64_t)(SafetyResultGateCandidate_Init(state)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(122U, (uint64_t)(SafetyResultGateCandidate_CloseForContext(
            state,
            context,
            state)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    return;
}
static void TestSafetyResultGate_MakeOpen(
    const TestSafetyResultGateFixture *fixture,
    SafetyResultGateCandidateState *state)
{
    TestSafetyResultGate_MakeClosed(&fixture->context, state);

    ;
    (void)Cpu2Release_CaptureU64(123U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
            state,
            &fixture->context,
            state->gate_epoch,
            &fixture->config,
            &fixture->stable,
            &fixture->content,
            TEST_GATE_FIRST_SEQUENCE,
            TEST_GATE_NOW_MS,
            TEST_GATE_READ_DEADLINE_MS,
            state)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    return;
}
static void TestSafetyResultGate_InitialState(void)
{
    SafetyResultGateCandidateState state = {0};

    (void)Cpu2Release_CaptureU64(124U, (uint64_t)(sizeof(state)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_STATE_SIZE));
    (void)memset(&state, 0xA5, sizeof(state));
    (void)Cpu2Release_CaptureU64(125U, (uint64_t)(SafetyResultGateCandidate_Init(&state)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    TestSafetyResultGate_IsZero(&state, sizeof(state));
    (void)Cpu2Release_CaptureU64(126U, (uint64_t)(SafetyResultGateCandidate_IsValid(&state)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(127U, (uint64_t)(state.gate_state), (uint64_t)((uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_ZERO_CLOSED));
    (void)Cpu2Release_CaptureU64(128U, (uint64_t)(state.gate_epoch), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(129U, (uint64_t)(SafetyResultGateCandidate_Init(NULL)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Release_CaptureU64(130U, (uint64_t)(SafetyResultGateCandidate_IsValid(NULL)), (uint64_t)(0U));
    return;
}
static void TestSafetyResultGate_ContextClose(void)
{
    TestSafetyResultGateFixture fixture = {0};
    SafetyResultGateCandidateContext next_context = {0};
    SafetyResultGateCandidateState initial = {0};
    SafetyResultGateCandidateState closed = {0};
    SafetyResultGateCandidateState opened = {0};
    SafetyResultGateCandidateState repeated = {0};
    SafetyResultGateCandidateState changed = {0};
    TestSafetyResultGate_PrepareFixture(&fixture);

    ;
    (void)Cpu2Release_CaptureU64(131U, (uint64_t)(SafetyResultGateCandidate_Init(&initial)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(132U, (uint64_t)(SafetyResultGateCandidate_CloseForContext(
                   &initial,
                   &fixture.context,
                   &closed)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(133U, (uint64_t)(SafetyResultGateCandidate_IsValid(&closed)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(134U, (uint64_t)(closed.schema_version), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_SCHEMA_VERSION));
    (void)Cpu2Release_CaptureU64(135U, (uint64_t)(closed.struct_size), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_STATE_SIZE));
    (void)Cpu2Release_CaptureU64(136U, (uint64_t)(closed.gate_state), (uint64_t)((uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_CONTEXT_CLOSED));
    (void)Cpu2Release_CaptureU64(137U, (uint64_t)(closed.gate_epoch), (uint64_t)(1U));
    (void)Cpu2Release_CaptureU64(138U, (uint64_t)(closed.boot_incarnation_id), (uint64_t)(fixture.context.boot_incarnation_id));
    (void)Cpu2Release_CaptureU64(139U, (uint64_t)(closed.safety_session_epoch_id), (uint64_t)(fixture.context.safety_session_epoch_id));
    (void)Cpu2Release_CaptureU64(140U, (uint64_t)(closed.time_domain_id), (uint64_t)(fixture.context.time_domain_id));
    (void)Cpu2Release_CaptureU64(141U, (uint64_t)(closed.config_generation), (uint64_t)(fixture.context.config_generation));
    (void)Cpu2Release_CaptureU64(142U, (uint64_t)(closed.config_crc32c), (uint64_t)(fixture.context.config_crc32c));
    (void)Cpu2Release_CaptureU64(143U, (uint64_t)(closed.last_sample_counter), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(144U, (uint64_t)(closed.last_payload_even_sequence), (uint64_t)(0U));

    (void)Cpu2Release_CaptureU64(145U, (uint64_t)(SafetyResultGateCandidate_CloseForContext(
                   &closed,
                   &fixture.context,
                   &repeated)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureI32(146U, (int32_t)(memcmp(&closed, &repeated, sizeof(closed))), (int32_t)(0));

    (void)Cpu2Release_CaptureU64(147U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &opened)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));

    next_context = fixture.context;
    next_context.safety_session_epoch_id++;
    (void)Cpu2Release_CaptureU64(148U, (uint64_t)(SafetyResultGateCandidate_CloseForContext(
                   &opened,
                   &next_context,
                   &changed)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(149U, (uint64_t)(SafetyResultGateCandidate_IsValid(&changed)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(150U, (uint64_t)(changed.gate_epoch), (uint64_t)((opened.gate_epoch + 1U)));
    (void)Cpu2Release_CaptureU64(151U, (uint64_t)(changed.safety_session_epoch_id), (uint64_t)(next_context.safety_session_epoch_id));
    (void)Cpu2Release_CaptureU64(152U, (uint64_t)(changed.last_sample_counter), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(153U, (uint64_t)(changed.last_payload_even_sequence), (uint64_t)(opened.last_payload_even_sequence));
    (void)Cpu2Release_CaptureU64(154U, (uint64_t)(changed.last_payload_even_sequence), (uint64_t)(0U));
    return;
}
static void TestSafetyResultGate_CompareAndOpen(void)
{
    TestSafetyResultGateFixture fixture = {0};
    SafetyResultGateCandidateState closed = {0};
    SafetyResultGateCandidateState opened = {0};
    SafetyResultGateCandidateState reclosed = {0};
    TestSafetyResultGate_PrepareFixture(&fixture);

    ;
    TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed);
    (void)Cpu2Release_CaptureU64(155U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &opened)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(156U, (uint64_t)(SafetyResultGateCandidate_IsValid(&opened)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(157U, (uint64_t)(opened.gate_state), (uint64_t)((uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN));
    (void)Cpu2Release_CaptureU64(158U, (uint64_t)(opened.gate_epoch), (uint64_t)(closed.gate_epoch));
    (void)Cpu2Release_CaptureU64(159U, (uint64_t)(opened.last_sample_counter), (uint64_t)(fixture.content.source_input.sensor_sample_counter));
    (void)Cpu2Release_CaptureU64(160U, (uint64_t)(opened.last_payload_even_sequence), (uint64_t)(TEST_GATE_FIRST_SEQUENCE));
    (void)Cpu2Release_CaptureU64(161U, (uint64_t)(opened.active_content_crc32c), (uint64_t)(fixture.content.content_crc32c));
    (void)Cpu2Release_CaptureU64(162U, (uint64_t)(opened.active_content_crc32c_inverse), (uint64_t)(fixture.content.content_crc32c_inverse));
    (void)Cpu2Release_CaptureU64(163U, (uint64_t)(opened.active_read_deadline_ms), (uint64_t)(TEST_GATE_READ_DEADLINE_MS));
    (void)Cpu2Release_CaptureU64(164U, (uint64_t)(opened.active_committed_at_ms), (uint64_t)(TEST_GATE_NOW_MS));
    (void)Cpu2Release_CaptureU64(165U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        &fixture.context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));

    (void)Cpu2Release_CaptureU64(166U, (uint64_t)(SafetyResultGateCandidate_CloseForContext(
                   &opened,
                   &fixture.context,
                   &reclosed)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(167U, (uint64_t)(SafetyResultGateCandidate_IsValid(&reclosed)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(168U, (uint64_t)(reclosed.gate_state), (uint64_t)((uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_CONTEXT_CLOSED));
    (void)Cpu2Release_CaptureU64(169U, (uint64_t)(reclosed.gate_epoch), (uint64_t)((opened.gate_epoch + 1U)));
    (void)Cpu2Release_CaptureU64(170U, (uint64_t)(reclosed.last_sample_counter), (uint64_t)(opened.last_sample_counter));
    (void)Cpu2Release_CaptureU64(171U, (uint64_t)(reclosed.last_payload_even_sequence), (uint64_t)(opened.last_payload_even_sequence));
    (void)Cpu2Release_CaptureU64(172U, (uint64_t)(reclosed.active_content_crc32c), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(173U, (uint64_t)(reclosed.active_read_deadline_ms), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(174U, (uint64_t)(reclosed.active_committed_at_ms), (uint64_t)(0U));
    return;
}
static void TestSafetyResultGate_ClosedEpochReplay(void)
{
    TestSafetyResultGateFixture fixture = {0};
    SafetyStableResultCandidateState old_stable = {0};
    SafetyResultContent old_content = {0};
    SafetyResultGateCandidateInputIdentity identity = {0};
    SafetyResultGateCandidateState opened = {0};
    SafetyResultGateCandidateState reclosed = {0};
    SafetyResultGateCandidateState pending = {0};
    SafetyResultGateCandidateState updating = {0};
    SafetyResultGateCandidateState output = {0};
    SafetyResultGateCandidateState epoch_only_gate = {0};
    SafetyResultContent epoch_only_content = {0};
    TestSafetyResultGate_PrepareFixture(&fixture);

    ;
    old_stable = fixture.stable;
    old_content = fixture.content;
    TestSafetyResultGate_MakeOpen(&fixture, &opened);
    (void)Cpu2Release_CaptureU64(175U, (uint64_t)(SafetyResultGateCandidate_CloseForContext(
                   &opened,
                   &fixture.context,
                   &reclosed)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(176U, (uint64_t)(reclosed.gate_epoch), (uint64_t)((opened.gate_epoch + 1U)));

    (void)Cpu2Release_CaptureU64(177U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &reclosed,
                   &fixture.context,
                   reclosed.gate_epoch,
                   &fixture.config,
                   &old_stable,
                   &old_content,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_EPOCH_MISMATCH));
    TestSafetyResultGate_IsTripTransitionFrom(
        &reclosed,
        &output);

    TestSafetyResultGate_RebindStableContentToEpoch(
                   &fixture,
                   reclosed.gate_epoch);
    (void)Cpu2Release_CaptureU64(178U, (uint64_t)(fixture.content.content_crc32c), (uint64_t)(old_content.content_crc32c));
    (void)Cpu2Release_CaptureU64(179U, (uint64_t)(SafetyStableResultCandidate_ContentMatchesState(
        &fixture.config,
        &fixture.stable,
        &old_content)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(180U, (uint64_t)(SafetyStableResultCandidate_ContentMatchesState(
        &fixture.config,
        &old_stable,
        &fixture.content)), (uint64_t)(0U));

    (void)Cpu2Release_CaptureU64(181U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &reclosed,
                   &fixture.context,
                   reclosed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &old_content,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_STABLE_CONTENT_MISMATCH));
    TestSafetyResultGate_IsTripTransitionFrom(
        &reclosed,
        &output);

    (void)Cpu2Release_CaptureU64(182U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &reclosed,
                   &fixture.context,
                   reclosed.gate_epoch,
                   &fixture.config,
                   &old_stable,
                   &fixture.content,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_STABLE_CONTENT_MISMATCH));
    TestSafetyResultGate_IsTripTransitionFrom(
        &reclosed,
        &output);

    (void)Cpu2Release_CaptureU64(183U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &reclosed,
                   &fixture.context,
                   reclosed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(184U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &output,
        TEST_GATE_SECOND_SEQUENCE,
        &fixture.content,
        TEST_GATE_SECOND_SEQUENCE,
        &output,
        &fixture.context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));

    /* 只保留内容关闭门代次错配，独立锁定 reader 的 epoch 检查。 */
    (void)Cpu2Release_CaptureU64(185U, (uint64_t)(SafetyResultContent_Build(
                   &fixture.content.source_input,
                   opened.gate_epoch,
                   &epoch_only_content)), (uint64_t)(SAFETY_RESULT_CONTENT_RESULT_OK));
    epoch_only_gate = output;
    epoch_only_gate.active_content_crc32c =
        epoch_only_content.content_crc32c;
    epoch_only_gate.active_content_crc32c_inverse =
        epoch_only_content.content_crc32c_inverse;
    TestSafetyResultGate_ResealState(&epoch_only_gate);
    (void)Cpu2Release_CaptureU64(186U, (uint64_t)(SafetyResultGateCandidate_IsValid(&epoch_only_gate)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(187U, (uint64_t)(epoch_only_content.source_input.sensor_sample_counter), (uint64_t)(epoch_only_gate.last_sample_counter));
    (void)Cpu2Release_CaptureU64(188U, (uint64_t)(epoch_only_content.closed_gate_epoch), (uint64_t)(epoch_only_gate.gate_epoch));
    (void)Cpu2Release_CaptureU64(189U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &epoch_only_gate,
        TEST_GATE_SECOND_SEQUENCE,
        &epoch_only_content,
        TEST_GATE_SECOND_SEQUENCE,
        &epoch_only_gate,
        &fixture.context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(190U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &output,
        TEST_GATE_SECOND_SEQUENCE,
        &old_content,
        TEST_GATE_SECOND_SEQUENCE,
        &output,
        &fixture.context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));

    TestSafetyResultGate_AdvanceFixture(&fixture);
    identity = TestSafetyResultGate_MakeInputIdentity(
        &fixture.context,
        &fixture.content);
    (void)Cpu2Release_CaptureU64(191U, (uint64_t)(SafetyResultGateCandidate_AnnounceInputPending(
                   &output,
                   &identity,
                   &pending)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(192U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &old_stable,
                   &old_content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &updating)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_EPOCH_MISMATCH));
    TestSafetyResultGate_IsTripTransitionFrom(
        &pending,
        &updating);
    (void)Cpu2Release_CaptureU64(193U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &updating)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    TestSafetyResultGate_CheckRetiredPendingSource(false);
    TestSafetyResultGate_CheckRetiredPendingSource(true);
    return;
}
static void TestSafetyResultGate_PendingUpdate(void)
{
    TestSafetyResultGateFixture fixture = {0};
    SafetyResultContent previous_content = {0};
    SafetyResultGateCandidateInputIdentity identity = {0};
    SafetyResultGateCandidateState opened = {0};
    SafetyResultGateCandidateState pending = {0};
    SafetyResultGateCandidateState updating = {0};
    SafetyResultGateCandidateState updated = {0};
    TestSafetyResultGate_PrepareFixture(&fixture);

    ;
    TestSafetyResultGate_MakeOpen(&fixture, &opened);
    previous_content = fixture.content;
    TestSafetyResultGate_AdvanceFixture(&fixture);
    identity = TestSafetyResultGate_MakeInputIdentity(
        &fixture.context,
        &fixture.content);

    (void)Cpu2Release_CaptureU64(194U, (uint64_t)(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &identity,
                   &pending)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(195U, (uint64_t)(SafetyResultGateCandidate_IsValid(&pending)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(196U, (uint64_t)(pending.gate_state), (uint64_t)((uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_INPUT_PENDING));
    (void)Cpu2Release_CaptureU64(197U, (uint64_t)(pending.gate_epoch), (uint64_t)(opened.gate_epoch));
    (void)Cpu2Release_CaptureU64(198U, (uint64_t)(pending.pending_source_input_content_crc32c), (uint64_t)(identity.source_input_content_crc32c));
    (void)Cpu2Release_CaptureU64(199U, (uint64_t)(pending.pending_source_input_content_crc32c_inverse), (uint64_t)(identity.source_input_content_crc32c_inverse));
    (void)Cpu2Release_CaptureU64(200U, (uint64_t)(pending.pending_sensor_sample_counter), (uint64_t)(identity.sensor_sample_counter));
    (void)Cpu2Release_CaptureU64(201U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &pending,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &pending,
        &fixture.context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));

    (void)Cpu2Release_CaptureU64(202U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &updating)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(203U, (uint64_t)(SafetyResultGateCandidate_IsValid(&updating)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(204U, (uint64_t)(updating.gate_state), (uint64_t)((uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_UPDATING));
    (void)Cpu2Release_CaptureU64(205U, (uint64_t)(updating.gate_epoch), (uint64_t)(pending.gate_epoch));
    (void)Cpu2Release_CaptureU64(206U, (uint64_t)(updating.prepared_content_crc32c), (uint64_t)(fixture.content.content_crc32c));
    (void)Cpu2Release_CaptureU64(207U, (uint64_t)(updating.prepared_content_crc32c_inverse), (uint64_t)(fixture.content.content_crc32c_inverse));
    (void)Cpu2Release_CaptureU64(208U, (uint64_t)(updating.prepared_sensor_sample_counter), (uint64_t)(identity.sensor_sample_counter));
    (void)Cpu2Release_CaptureU64(209U, (uint64_t)(updating.prepared_read_deadline_ms), (uint64_t)(TEST_GATE_READ_DEADLINE_MS));
    (void)Cpu2Release_CaptureU64(210U, (uint64_t)(updating.prepared_at_ms), (uint64_t)(TEST_GATE_NOW_MS));
    (void)Cpu2Release_CaptureU64(211U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &updating,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &updating,
        &fixture.context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));

    (void)Cpu2Release_CaptureU64(212U, (uint64_t)(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &updating,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   &updated)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(213U, (uint64_t)(SafetyResultGateCandidate_IsValid(&updated)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(214U, (uint64_t)(updated.gate_state), (uint64_t)((uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN));
    (void)Cpu2Release_CaptureU64(215U, (uint64_t)(updated.gate_epoch), (uint64_t)(opened.gate_epoch));
    (void)Cpu2Release_CaptureU64(216U, (uint64_t)(updated.last_payload_even_sequence), (uint64_t)(TEST_GATE_SECOND_SEQUENCE));
    (void)Cpu2Release_CaptureU64(217U, (uint64_t)(updated.last_sample_counter), (uint64_t)(identity.sensor_sample_counter));
    (void)Cpu2Release_CaptureU64(218U, (uint64_t)(updated.active_content_crc32c), (uint64_t)(fixture.content.content_crc32c));
    (void)Cpu2Release_CaptureU64(219U, (uint64_t)(updated.active_content_crc32c_inverse), (uint64_t)(fixture.content.content_crc32c_inverse));
    (void)Cpu2Release_CaptureU64(220U, (uint64_t)(updated.active_read_deadline_ms), (uint64_t)(TEST_GATE_READ_DEADLINE_MS));
    (void)Cpu2Release_CaptureU64(221U, (uint64_t)(updated.active_committed_at_ms), (uint64_t)(TEST_GATE_NOW_MS));
    (void)Cpu2Release_CaptureU64(222U, (uint64_t)(updated.pending_source_input_content_crc32c), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(223U, (uint64_t)(updated.prepared_content_crc32c), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(224U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &updated,
        TEST_GATE_SECOND_SEQUENCE,
        &fixture.content,
        TEST_GATE_SECOND_SEQUENCE,
        &updated,
        &fixture.context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(225U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &updated,
        TEST_GATE_SECOND_SEQUENCE,
        &previous_content,
        TEST_GATE_SECOND_SEQUENCE,
        &updated,
        &fixture.context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));
    return;
}
static void TestSafetyResultGate_FullInputPendingBinding(void)
{
    TestSafetyResultGateFixture fixture = {0};
    TestSafetyResultGateFixture branches[4] = {0};
    SafetyResultGateCandidateInputIdentity identities[4] = {0};
    SafetyResultGateCandidateState opened = {0};
    SafetyResultGateCandidateState pending = {0};
    SafetyResultGateCandidateState output = {0};
    uint32_t index;
    uint32_t other;

    TestSafetyResultGate_PrepareFixture(&fixture);
    TestSafetyResultGate_MakeOpen(&fixture, &opened);
    for (index = 0U; index < 4U; index++) {
        branches[index] = fixture;
    }
    branches[1].assembly.position.position_raw_count++;
    branches[2].assembly.position.value_receipt_tag++;
    branches[2].assembly.position.capture_time_ms--;
    branches[3].assembly.motion.fact_receipt_tag++;
    branches[3].assembly.motion.accepted_action_receipt_tag++;
    branches[3].assembly.motion.applied_action_receipt_tag++;

    for (index = 0U; index < 4U; index++) {
        TestSafetyResultGate_AdvanceFixture(&branches[index]);
        identities[index] = TestSafetyResultGate_MakeInputIdentity(
            &branches[index].context,
            &branches[index].content);
        (void)Cpu2Release_CaptureU64(226U, (uint64_t)(SafetyResultGateCandidate_AnnounceInputPending(
                       &opened,
                       &identities[index],
                       &pending)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
        for (other = 0U; other < 4U; other++) {
            (void)Cpu2Release_CaptureU64(227U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                           &pending,
                           &branches[other].config,
                           &branches[other].stable,
                           &branches[other].content,
                           TEST_GATE_NOW_MS,
                           TEST_GATE_READ_DEADLINE_MS,
                           &output)), (uint64_t)(((index == other) ?
                            SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK :
                            SAFETY_RESULT_GATE_CANDIDATE_RESULT_INPUT_IDENTITY_MISMATCH)));
            if (index == other) {
                (void)Cpu2Release_CaptureU64(228U, (uint64_t)(output.gate_state), (uint64_t)((uint32_t)
                               SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_UPDATING));
            } else {
                TestSafetyResultGate_IsTripTransitionFrom(
                    &pending,
                    &output);
            }
        }
    }

    (void)Cpu2Release_CaptureU64(229U, (uint64_t)(branches[0].content.source_input.sensor_generation), (uint64_t)(branches[3].content.source_input.sensor_generation));
    (void)Cpu2Release_CaptureU64(230U, (uint64_t)(branches[0].content.source_input.sensor_value_receipt_tag), (uint64_t)(branches[2].content.source_input.sensor_value_receipt_tag));
    (void)Cpu2Release_CaptureU64(231U, (uint64_t)(branches[0].content.source_input.sensor_sample_counter), (uint64_t)(branches[1].content.source_input.sensor_sample_counter));
    (void)Cpu2Release_CaptureU64(232U, (uint64_t)(branches[0].content.source_input.content_crc32c), (uint64_t)(branches[1].content.source_input.content_crc32c));
    (void)Cpu2Release_CaptureU64(233U, (uint64_t)(branches[0].content.source_input.content_crc32c), (uint64_t)(branches[2].content.source_input.content_crc32c));
    (void)Cpu2Release_CaptureU64(234U, (uint64_t)(branches[0].content.source_input.content_crc32c), (uint64_t)(branches[3].content.source_input.content_crc32c));
    return;
}
static void TestSafetyResultGate_ReaderDoubleObservation(void)
{
    TestSafetyResultGateFixture fixture = {0};
    TestSafetyResultGateFixture zero_time_fixture = {0};
    SafetyInputAssembly changed_assembly = {0};
    SafetyInputSnapshot changed_input = {0};
    SafetyResultGateCandidateContext changed_context = {0};
    SafetyResultGateCandidateInputIdentity zero_identity = {0};
    SafetyResultGateCandidateState opened = {0};
    SafetyResultGateCandidateState changed_gate = {0};
    SafetyResultGateCandidateState zero_closed = {0};
    SafetyResultGateCandidateState zero_opened = {0};
    SafetyResultGateCandidateState zero_pending = {0};
    SafetyResultGateCandidateState zero_updating = {0};
    SafetyResultGateCandidateState zero_updated = {0};
    SafetyResultContent changed_content = {0};
    TestSafetyResultGate_PrepareFixture(&fixture);

    ;
    TestSafetyResultGate_MakeOpen(&fixture, &opened);
    (void)Cpu2Release_CaptureU64(235U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        &fixture.context,
        TEST_GATE_READ_DEADLINE_MS - UINT64_C(1))), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(236U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        &fixture.context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));
    changed_gate = opened;
    changed_gate.active_committed_at_ms = UINT64_C(0);
    TestSafetyResultGate_ResealState(&changed_gate);
    (void)Cpu2Release_CaptureU64(237U, (uint64_t)(SafetyResultGateCandidate_IsValid(&changed_gate)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(238U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &changed_gate,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &changed_gate,
        &fixture.context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));

    TestSafetyResultGate_PrepareZeroTimeFixture(
                   &zero_time_fixture);
    TestSafetyResultGate_MakeClosed(
                   &zero_time_fixture.context,
                   &zero_closed);
    (void)Cpu2Release_CaptureU64(239U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &zero_closed,
                   &zero_time_fixture.context,
                   zero_closed.gate_epoch,
                   &zero_time_fixture.config,
                   &zero_time_fixture.stable,
                   &zero_time_fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   UINT64_C(0),
                   UINT64_C(1),
                   &zero_opened)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(240U, (uint64_t)(zero_opened.active_committed_at_ms), (uint64_t)(UINT64_C(0)));
    (void)Cpu2Release_CaptureU64(241U, (uint64_t)(SafetyResultGateCandidate_IsValid(&zero_opened)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(242U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &zero_opened,
        TEST_GATE_FIRST_SEQUENCE,
        &zero_time_fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &zero_opened,
        &zero_time_fixture.context,
        UINT64_C(0))), (uint64_t)(0U));
    TestSafetyResultGate_AdvanceFixtureAtTime(
                   &zero_time_fixture,
                   UINT64_C(0));
    zero_identity = TestSafetyResultGate_MakeInputIdentity(
        &zero_time_fixture.context,
        &zero_time_fixture.content);
    (void)Cpu2Release_CaptureU64(243U, (uint64_t)(SafetyResultGateCandidate_AnnounceInputPending(
                   &zero_opened,
                   &zero_identity,
                   &zero_pending)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(244U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &zero_pending,
                   &zero_time_fixture.config,
                   &zero_time_fixture.stable,
                   &zero_time_fixture.content,
                   UINT64_C(0),
                   UINT64_C(1),
                   &zero_updating)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(245U, (uint64_t)(zero_updating.prepared_at_ms), (uint64_t)(UINT64_C(0)));
    (void)Cpu2Release_CaptureU64(246U, (uint64_t)(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &zero_updating,
                   TEST_GATE_SECOND_SEQUENCE,
                   UINT64_C(0),
                   &zero_updated)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(247U, (uint64_t)(zero_updated.active_committed_at_ms), (uint64_t)(UINT64_C(0)));
    (void)Cpu2Release_CaptureU64(248U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &zero_updated,
        TEST_GATE_SECOND_SEQUENCE,
        &zero_time_fixture.content,
        TEST_GATE_SECOND_SEQUENCE,
        &zero_updated,
        &zero_time_fixture.context,
        UINT64_C(0))), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(249U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        &fixture.context,
        TEST_GATE_NOW_MS - UINT64_C(1))), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(250U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        &fixture.context,
        fixture.content.source_input.assembled_at_ms - UINT64_C(1))), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(251U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        &fixture.context,
        TEST_GATE_READ_DEADLINE_MS)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(252U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE + 1U,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE + 1U,
        &opened,
        &fixture.context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(253U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &opened,
        0U,
        &fixture.content,
        0U,
        &opened,
        &fixture.context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(254U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &opened,
        SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_TERMINAL_EVEN,
        &fixture.content,
        SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_TERMINAL_EVEN,
        &opened,
        &fixture.context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(255U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_SECOND_SEQUENCE,
        &fixture.content,
        TEST_GATE_SECOND_SEQUENCE,
        &opened,
        &fixture.context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(256U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_SECOND_SEQUENCE,
        &opened,
        &fixture.context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));

    changed_context = fixture.context;
    changed_context.boot_incarnation_id++;
    (void)Cpu2Release_CaptureU64(257U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        &changed_context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));
    changed_context = fixture.context;
    changed_context.time_domain_id = 0U;
    (void)Cpu2Release_CaptureU64(258U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        &changed_context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));

    changed_content = fixture.content;
    changed_content.content_crc32c ^= 1UL;
    (void)Cpu2Release_CaptureU64(259U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &changed_content,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        &fixture.context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));

    changed_gate = opened;
    changed_gate.last_sample_counter++;
    TestSafetyResultGate_ResealState(&changed_gate);
    (void)Cpu2Release_CaptureU64(260U, (uint64_t)(SafetyResultGateCandidate_IsValid(&changed_gate)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(261U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &changed_gate,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &changed_gate,
        &fixture.context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));

    changed_assembly = fixture.assembly;
    changed_assembly.context.safety_session_epoch_id++;
    changed_assembly.sensor.capture_epoch_id =
        changed_assembly.context.safety_session_epoch_id;
    changed_assembly.position.capture_epoch_id =
        changed_assembly.context.safety_session_epoch_id;
    changed_assembly.motion.capture_epoch_id =
        changed_assembly.context.safety_session_epoch_id;
    (void)Cpu2Release_CaptureU64(262U, (uint64_t)(TestSafetyResultGate_BuildInput(
                   &changed_assembly,
                   &fixture.config,
                   &changed_input)), (uint64_t)(SAFETY_INPUT_SNAPSHOT_RESULT_OK));
    (void)Cpu2Release_CaptureU64(263U, (uint64_t)(SafetyResultContent_Build(
                   &changed_input,
                   opened.gate_epoch,
                   &changed_content)), (uint64_t)(SAFETY_RESULT_CONTENT_RESULT_OK));
    changed_gate = opened;
    changed_gate.active_content_crc32c = changed_content.content_crc32c;
    changed_gate.active_content_crc32c_inverse =
        changed_content.content_crc32c_inverse;
    TestSafetyResultGate_ResealState(&changed_gate);
    (void)Cpu2Release_CaptureU64(264U, (uint64_t)(SafetyResultGateCandidate_IsValid(&changed_gate)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(265U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &changed_gate,
        TEST_GATE_FIRST_SEQUENCE,
        &changed_content,
        TEST_GATE_FIRST_SEQUENCE,
        &changed_gate,
        &fixture.context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));

    changed_gate = opened;
    changed_gate.state_crc32c ^= 1UL;
    (void)Cpu2Release_CaptureU64(266U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &changed_gate,
        &fixture.context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(267U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &changed_gate,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        &fixture.context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));

    (void)Cpu2Release_CaptureU64(268U, (uint64_t)(SafetyResultGateCandidate_CloseForContext(
                   &opened,
                   &fixture.context,
                   &changed_gate)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(269U, (uint64_t)(SafetyResultGateCandidate_IsValid(&changed_gate)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(270U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &changed_gate,
        &fixture.context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));

    (void)Cpu2Release_CaptureU64(271U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        NULL,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        &fixture.context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(272U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        NULL,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        &fixture.context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(273U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        NULL,
        &fixture.context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(274U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        NULL,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));
    return;
}
static void TestSafetyResultGate_StateCorruption(void)
{
    TestSafetyResultGateFixture fixture = {0};
    SafetyResultGateCandidateInputIdentity identity = {0};
    SafetyResultGateCandidateState initial = {0};
    SafetyResultGateCandidateState opened = {0};
    SafetyResultGateCandidateState pending = {0};
    SafetyResultGateCandidateState updating = {0};
    SafetyResultGateCandidateState tampered = {0};
    TestSafetyResultGate_PrepareFixture(&fixture);

    ;
    (void)Cpu2Release_CaptureU64(275U, (uint64_t)(SafetyResultGateCandidate_Init(&initial)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    tampered = initial;
    tampered.gate_epoch = 1U;
    (void)Cpu2Release_CaptureU64(276U, (uint64_t)(SafetyResultGateCandidate_IsValid(&tampered)), (uint64_t)(0U));

    TestSafetyResultGate_MakeOpen(&fixture, &opened);
    tampered = opened;
    tampered.schema_version++;
    (void)Cpu2Release_CaptureU64(277U, (uint64_t)(SafetyResultGateCandidate_IsValid(&tampered)), (uint64_t)(0U));
    tampered = opened;
    tampered.struct_size--;
    (void)Cpu2Release_CaptureU64(278U, (uint64_t)(SafetyResultGateCandidate_IsValid(&tampered)), (uint64_t)(0U));
    tampered = opened;
    tampered.state_crc32c_inverse ^= 1UL;
    (void)Cpu2Release_CaptureU64(279U, (uint64_t)(SafetyResultGateCandidate_IsValid(&tampered)), (uint64_t)(0U));
    tampered = opened;
    tampered.gate_state = UINT32_MAX;
    (void)Cpu2Release_CaptureU64(280U, (uint64_t)(SafetyResultGateCandidate_IsValid(&tampered)), (uint64_t)(0U));
    tampered = opened;
    tampered.gate_epoch = 0U;
    (void)Cpu2Release_CaptureU64(281U, (uint64_t)(SafetyResultGateCandidate_IsValid(&tampered)), (uint64_t)(0U));
    tampered = opened;
    tampered.boot_incarnation_id++;
    (void)Cpu2Release_CaptureU64(282U, (uint64_t)(SafetyResultGateCandidate_IsValid(&tampered)), (uint64_t)(0U));
    tampered = opened;
    tampered.last_payload_even_sequence++;
    (void)Cpu2Release_CaptureU64(283U, (uint64_t)(SafetyResultGateCandidate_IsValid(&tampered)), (uint64_t)(0U));
    tampered = opened;
    tampered.active_content_crc32c ^= 1UL;
    (void)Cpu2Release_CaptureU64(284U, (uint64_t)(SafetyResultGateCandidate_IsValid(&tampered)), (uint64_t)(0U));
    tampered = opened;
    tampered.active_read_deadline_ms++;
    (void)Cpu2Release_CaptureU64(285U, (uint64_t)(SafetyResultGateCandidate_IsValid(&tampered)), (uint64_t)(0U));
    tampered = opened;
    tampered.active_read_deadline_ms = UINT64_MAX;
    TestSafetyResultGate_ResealState(&tampered);
    (void)Cpu2Release_CaptureU64(286U, (uint64_t)(SafetyResultGateCandidate_IsValid(&tampered)), (uint64_t)(0U));
    tampered = opened;
    tampered.active_committed_at_ms++;
    (void)Cpu2Release_CaptureU64(287U, (uint64_t)(SafetyResultGateCandidate_IsValid(&tampered)), (uint64_t)(0U));
    tampered = opened;
    tampered.reserved_zero = 1U;
    (void)Cpu2Release_CaptureU64(288U, (uint64_t)(SafetyResultGateCandidate_IsValid(&tampered)), (uint64_t)(0U));

    TestSafetyResultGate_AdvanceFixture(&fixture);
    identity = TestSafetyResultGate_MakeInputIdentity(
        &fixture.context,
        &fixture.content);
    (void)Cpu2Release_CaptureU64(289U, (uint64_t)(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &identity,
                   &pending)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    tampered = pending;
    tampered.pending_source_input_content_crc32c++;
    (void)Cpu2Release_CaptureU64(290U, (uint64_t)(SafetyResultGateCandidate_IsValid(&tampered)), (uint64_t)(0U));

    (void)Cpu2Release_CaptureU64(291U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &updating)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    tampered = updating;
    tampered.prepared_content_crc32c ^= 1UL;
    (void)Cpu2Release_CaptureU64(292U, (uint64_t)(SafetyResultGateCandidate_IsValid(&tampered)), (uint64_t)(0U));
    tampered = updating;
    tampered.prepared_read_deadline_ms++;
    (void)Cpu2Release_CaptureU64(293U, (uint64_t)(SafetyResultGateCandidate_IsValid(&tampered)), (uint64_t)(0U));
    tampered = updating;
    tampered.prepared_read_deadline_ms = UINT64_MAX;
    TestSafetyResultGate_ResealState(&tampered);
    (void)Cpu2Release_CaptureU64(294U, (uint64_t)(SafetyResultGateCandidate_IsValid(&tampered)), (uint64_t)(0U));
    tampered = updating;
    tampered.prepared_at_ms++;
    (void)Cpu2Release_CaptureU64(295U, (uint64_t)(SafetyResultGateCandidate_IsValid(&tampered)), (uint64_t)(0U));
    tampered = updating;
    tampered.prepared_at_ms =
        tampered.active_committed_at_ms - UINT64_C(1);
    TestSafetyResultGate_ResealState(&tampered);
    (void)Cpu2Release_CaptureU64(296U, (uint64_t)(SafetyResultGateCandidate_IsValid(&tampered)), (uint64_t)(0U));
    return;
}
static void TestSafetyResultGate_InPlaceTransitions(void)
{
    TestSafetyResultGateFixture fixture = {0};
    SafetyResultGateCandidateInputIdentity identity = {0};
    SafetyResultGateCandidateState state = {0};
    SafetyResultGateCandidateState before_trip = {0};
    TestSafetyResultGate_PrepareFixture(&fixture);

    ;
    (void)Cpu2Release_CaptureU64(297U, (uint64_t)(SafetyResultGateCandidate_Init(&state)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(298U, (uint64_t)(SafetyResultGateCandidate_CloseForContext(
                   &state,
                   &fixture.context,
                   &state)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(299U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &state,
                   &fixture.context,
                   state.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &state)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(300U, (uint64_t)(state.gate_state), (uint64_t)((uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN));

    TestSafetyResultGate_AdvanceFixture(&fixture);
    identity = TestSafetyResultGate_MakeInputIdentity(
        &fixture.context,
        &fixture.content);
    (void)Cpu2Release_CaptureU64(301U, (uint64_t)(SafetyResultGateCandidate_AnnounceInputPending(
                   &state,
                   &identity,
                   &state)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(302U, (uint64_t)(state.gate_state), (uint64_t)((uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_INPUT_PENDING));
    (void)Cpu2Release_CaptureU64(303U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &state,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &state)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(304U, (uint64_t)(state.gate_state), (uint64_t)((uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_UPDATING));
    (void)Cpu2Release_CaptureU64(305U, (uint64_t)(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &state,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   &state)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(306U, (uint64_t)(state.gate_state), (uint64_t)((uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN));
    (void)Cpu2Release_CaptureU64(307U, (uint64_t)(SafetyResultGateCandidate_IsValid(&state)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(308U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &state,
        TEST_GATE_SECOND_SEQUENCE,
        &fixture.content,
        TEST_GATE_SECOND_SEQUENCE,
        &state,
        &fixture.context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));
    before_trip = state;
    (void)Cpu2Release_CaptureU64(309U, (uint64_t)(SafetyResultGateCandidate_CloseFromTrip(&state, &state)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED));
    TestSafetyResultGate_IsTripTransitionFrom(
        &before_trip,
        &state);
    return;
}
static void TestSafetyResultGate_InvalidArgumentsAndOutput(void)
{
    TestSafetyResultGateFixture fixture = {0};
    SafetyResultGateCandidateInputIdentity identity = {0};
    SafetyResultGateCandidateState initial = {0};
    SafetyResultGateCandidateState closed = {0};
    SafetyResultGateCandidateState opened = {0};
    SafetyResultGateCandidateState pending = {0};
    SafetyResultGateCandidateState output = {0};
    SafetyResultGateCandidateState damaged = {0};
    TestSafetyResultGate_PrepareFixture(&fixture);

    ;
    (void)Cpu2Release_CaptureU64(310U, (uint64_t)(SafetyResultGateCandidate_Init(&initial)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed);
    TestSafetyResultGate_MakeOpen(&fixture, &opened);
    identity = TestSafetyResultGate_MakeInputIdentity(
        &fixture.context,
        &fixture.content);

    (void)memset(&output, 0xA5, sizeof(output));
    (void)Cpu2Release_CaptureU64(311U, (uint64_t)(SafetyResultGateCandidate_CloseForContext(
                   NULL,
                   &fixture.context,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    TestSafetyResultGate_IsZero(&output, sizeof(output));
    (void)Cpu2Release_CaptureU64(312U, (uint64_t)(SafetyResultGateCandidate_CloseForContext(
                   &initial,
                   &fixture.context,
                   NULL)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Release_CaptureU64(313U, (uint64_t)(SafetyResultGateCandidate_CloseForContext(
                   &initial,
                   NULL,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    TestSafetyResultGate_IsTripTransitionFrom(&initial, &output);

    (void)memset(&output, 0xA5, sizeof(output));
    (void)Cpu2Release_CaptureU64(314U, (uint64_t)(SafetyResultGateCandidate_CloseFromTrip(NULL, &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    TestSafetyResultGate_IsZero(&output, sizeof(output));
    (void)Cpu2Release_CaptureU64(315U, (uint64_t)(SafetyResultGateCandidate_CloseFromTrip(&opened, NULL)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT));

    (void)memset(&output, 0xA5, sizeof(output));
    (void)Cpu2Release_CaptureU64(316U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   NULL,
                   &fixture.context,
                   1U,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    TestSafetyResultGate_IsZero(&output, sizeof(output));
    (void)Cpu2Release_CaptureU64(317U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &initial,
                   &fixture.context,
                   0U,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   NULL)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT));

    (void)Cpu2Release_CaptureU64(318U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   NULL,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    TestSafetyResultGate_IsTripTransitionFrom(&closed, &output);
    (void)Cpu2Release_CaptureU64(319U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   NULL,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    TestSafetyResultGate_IsTripTransitionFrom(&closed, &output);
    (void)Cpu2Release_CaptureU64(320U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   NULL,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    TestSafetyResultGate_IsTripTransitionFrom(&closed, &output);

    (void)memset(&output, 0xA5, sizeof(output));
    (void)Cpu2Release_CaptureU64(321U, (uint64_t)(SafetyResultGateCandidate_AnnounceInputPending(
                   NULL,
                   &identity,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    TestSafetyResultGate_IsZero(&output, sizeof(output));
    (void)Cpu2Release_CaptureU64(322U, (uint64_t)(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &identity,
                   NULL)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Release_CaptureU64(323U, (uint64_t)(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   NULL,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    TestSafetyResultGate_IsTripTransitionFrom(&opened, &output);

    TestSafetyResultGate_AdvanceFixture(&fixture);
    identity = TestSafetyResultGate_MakeInputIdentity(
        &fixture.context,
        &fixture.content);
    (void)Cpu2Release_CaptureU64(324U, (uint64_t)(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &identity,
                   &pending)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));

    (void)memset(&output, 0xA5, sizeof(output));
    (void)Cpu2Release_CaptureU64(325U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   NULL,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    TestSafetyResultGate_IsZero(&output, sizeof(output));
    (void)Cpu2Release_CaptureU64(326U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &opened,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   NULL)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Release_CaptureU64(327U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   NULL,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    TestSafetyResultGate_IsTripTransitionFrom(&pending, &output);
    (void)Cpu2Release_CaptureU64(328U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   NULL,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    TestSafetyResultGate_IsTripTransitionFrom(&pending, &output);
    (void)Cpu2Release_CaptureU64(329U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &fixture.stable,
                   NULL,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    TestSafetyResultGate_IsTripTransitionFrom(&pending, &output);

    (void)memset(&output, 0xA5, sizeof(output));
    (void)Cpu2Release_CaptureU64(330U, (uint64_t)(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   NULL,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    TestSafetyResultGate_IsZero(&output, sizeof(output));
    (void)Cpu2Release_CaptureU64(331U, (uint64_t)(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &opened,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   NULL)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT));

    damaged = opened;
    damaged.state_crc32c ^= 1UL;
    (void)memset(&output, 0xA5, sizeof(output));
    (void)Cpu2Release_CaptureU64(332U, (uint64_t)(SafetyResultGateCandidate_AnnounceInputPending(
                   &damaged,
                   &identity,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_STATE_INVALID));
    TestSafetyResultGate_IsTerminalClosed(&output);
    (void)Cpu2Release_CaptureU64(333U, (uint64_t)(output.gate_state), (uint64_t)((uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TERMINAL_CLOSED));
    (void)Cpu2Release_CaptureU64(334U, (uint64_t)(SafetyResultGateCandidate_CloseForContext(
                   &damaged,
                   &fixture.context,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_STATE_INVALID));
    TestSafetyResultGate_IsTerminalClosed(&output);
    (void)Cpu2Release_CaptureU64(335U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &damaged,
                   &fixture.context,
                   damaged.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_STATE_INVALID));
    TestSafetyResultGate_IsTerminalClosed(&output);
    (void)Cpu2Release_CaptureU64(336U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &damaged,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_STATE_INVALID));
    TestSafetyResultGate_IsTerminalClosed(&output);
    (void)Cpu2Release_CaptureU64(337U, (uint64_t)(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &damaged,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_STATE_INVALID));
    TestSafetyResultGate_IsTerminalClosed(&output);
    return;
}
static void TestSafetyResultGate_TripAndTerminal(void)
{
    TestSafetyResultGateFixture fixture = {0};
    SafetyResultGateCandidateInputIdentity identity = {0};
    SafetyResultGateCandidateState initial = {0};
    SafetyResultGateCandidateState opened = {0};
    SafetyResultGateCandidateState pending = {0};
    SafetyResultGateCandidateState updating = {0};
    SafetyResultGateCandidateState trip = {0};
    SafetyResultGateCandidateState repeated = {0};
    SafetyResultGateCandidateState damaged = {0};
    SafetyResultGateCandidateState terminal = {0};
    SafetyResultGateCandidateState exhausted = {0};
    TestSafetyResultGate_PrepareFixture(&fixture);

    ;
    TestSafetyResultGate_MakeOpen(&fixture, &opened);
    (void)Cpu2Release_CaptureU64(338U, (uint64_t)(SafetyResultGateCandidate_CloseFromTrip(&opened, &trip)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED));
    TestSafetyResultGate_IsTripTransitionFrom(&opened, &trip);
    (void)Cpu2Release_CaptureU64(339U, (uint64_t)(trip.gate_state), (uint64_t)((uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TRIP_CLOSED));
    (void)Cpu2Release_CaptureU64(340U, (uint64_t)(trip.gate_epoch), (uint64_t)((opened.gate_epoch + 1U)));
    (void)Cpu2Release_CaptureU64(341U, (uint64_t)(trip.last_payload_even_sequence), (uint64_t)(opened.last_payload_even_sequence));
    (void)Cpu2Release_CaptureU64(342U, (uint64_t)(trip.last_sample_counter), (uint64_t)(opened.last_sample_counter));

    (void)Cpu2Release_CaptureU64(343U, (uint64_t)(SafetyResultGateCandidate_Init(&initial)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(344U, (uint64_t)(SafetyResultGateCandidate_CloseFromTrip(&initial, &repeated)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED));
    TestSafetyResultGate_IsTripTransitionFrom(
        &initial,
        &repeated);
    (void)Cpu2Release_CaptureU64(345U, (uint64_t)(repeated.gate_epoch), (uint64_t)(1U));
    (void)Cpu2Release_CaptureU64(346U, (uint64_t)(repeated.boot_incarnation_id), (uint64_t)(UINT64_C(0)));

    TestSafetyResultGate_AdvanceFixture(&fixture);
    identity = TestSafetyResultGate_MakeInputIdentity(
        &fixture.context,
        &fixture.content);
    (void)Cpu2Release_CaptureU64(347U, (uint64_t)(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &identity,
                   &pending)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(348U, (uint64_t)(SafetyResultGateCandidate_CloseForContext(
                   &pending,
                   &fixture.context,
                   &repeated)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    TestSafetyResultGate_IsContextCloseTransitionFrom(
        &pending,
        &repeated);
    (void)Cpu2Release_CaptureU64(349U, (uint64_t)(SafetyResultGateCandidate_CloseFromTrip(
                   &pending,
                   &repeated)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED));
    TestSafetyResultGate_IsTripTransitionFrom(
        &pending,
        &repeated);
    (void)Cpu2Release_CaptureU64(350U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &updating)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(351U, (uint64_t)(SafetyResultGateCandidate_CloseForContext(
                   &updating,
                   &fixture.context,
                   &repeated)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    TestSafetyResultGate_IsContextCloseTransitionFrom(
        &updating,
        &repeated);
    (void)Cpu2Release_CaptureU64(352U, (uint64_t)(SafetyResultGateCandidate_CloseFromTrip(
                   &updating,
                   &repeated)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED));
    TestSafetyResultGate_IsTripTransitionFrom(
        &updating,
        &repeated);

    TestSafetyResultGate_CheckAbsorbingState(
                   &trip,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &fixture,
                   &identity);

    exhausted = opened;
    exhausted.gate_epoch =
        SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_MAX_NORMAL - 1U;
    TestSafetyResultGate_ResealState(&exhausted);
    (void)Cpu2Release_CaptureU64(353U, (uint64_t)(SafetyResultGateCandidate_IsValid(&exhausted)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(354U, (uint64_t)(SafetyResultGateCandidate_CloseFromTrip(
                   &exhausted,
                   &repeated)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED));
    TestSafetyResultGate_IsTripTransitionFrom(
        &exhausted,
        &repeated);
    (void)Cpu2Release_CaptureU64(355U, (uint64_t)(repeated.gate_epoch), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_MAX_NORMAL));
    (void)Cpu2Release_CaptureU64(356U, (uint64_t)(SafetyResultGateCandidate_CloseForContext(
                   &exhausted,
                   &fixture.context,
                   &terminal)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    TestSafetyResultGate_IsContextCloseTransitionFrom(
        &exhausted,
        &terminal);
    (void)Cpu2Release_CaptureU64(357U, (uint64_t)(terminal.gate_epoch), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_MAX_NORMAL));

    (void)Cpu2Release_CaptureU64(358U, (uint64_t)(SafetyResultGateCandidate_CloseFromTrip(&trip, &repeated)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED));
    (void)Cpu2Release_CaptureI32(359U, (int32_t)(memcmp(&trip, &repeated, sizeof(trip))), (int32_t)(0));
    (void)Cpu2Release_CaptureU64(360U, (uint64_t)(SafetyResultGateCandidate_CloseForContext(
                   &trip,
                   &fixture.context,
                   &repeated)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED));
    (void)Cpu2Release_CaptureI32(361U, (int32_t)(memcmp(&trip, &repeated, sizeof(trip))), (int32_t)(0));

    damaged = opened;
    damaged.state_crc32c_inverse ^= 1UL;
    (void)Cpu2Release_CaptureU64(362U, (uint64_t)(SafetyResultGateCandidate_CloseFromTrip(
                   &damaged,
                   &terminal)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_STATE_INVALID));
    TestSafetyResultGate_IsTerminalClosed(&terminal);
    (void)Cpu2Release_CaptureU64(363U, (uint64_t)(terminal.gate_state), (uint64_t)((uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TERMINAL_CLOSED));
    (void)Cpu2Release_CaptureU64(364U, (uint64_t)(terminal.gate_epoch), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_TERMINAL));

    exhausted = opened;
    exhausted.gate_epoch =
        SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_MAX_NORMAL;
    TestSafetyResultGate_ResealState(&exhausted);
    (void)Cpu2Release_CaptureU64(365U, (uint64_t)(SafetyResultGateCandidate_IsValid(&exhausted)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(366U, (uint64_t)(SafetyResultGateCandidate_CloseFromTrip(
                   &exhausted,
                   &terminal)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED));
    (void)Cpu2Release_CaptureU64(367U, (uint64_t)(terminal.gate_state), (uint64_t)((uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TERMINAL_CLOSED));
    (void)Cpu2Release_CaptureU64(368U, (uint64_t)(terminal.gate_epoch), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_TERMINAL));
    TestSafetyResultGate_IsTerminalClosed(&terminal);

    (void)Cpu2Release_CaptureU64(369U, (uint64_t)(SafetyResultGateCandidate_CloseForContext(
                   &exhausted,
                   &fixture.context,
                   &repeated)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED));
    TestSafetyResultGate_IsTerminalClosed(&repeated);
    (void)Cpu2Release_CaptureU64(370U, (uint64_t)(repeated.gate_epoch), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_TERMINAL));

    (void)Cpu2Release_CaptureU64(371U, (uint64_t)(SafetyResultGateCandidate_CloseFromTrip(
                   &terminal,
                   &repeated)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED));
    (void)Cpu2Release_CaptureI32(372U, (int32_t)(memcmp(&terminal, &repeated, sizeof(terminal))), (int32_t)(0));
    (void)Cpu2Release_CaptureU64(373U, (uint64_t)(SafetyResultGateCandidate_CloseForContext(
                   &terminal,
                   &fixture.context,
                   &repeated)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED));
    (void)Cpu2Release_CaptureI32(374U, (int32_t)(memcmp(&terminal, &repeated, sizeof(terminal))), (int32_t)(0));
    TestSafetyResultGate_CheckAbsorbingState(
                   &terminal,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED,
                   &fixture,
                   &identity);
    return;
}
static void TestSafetyResultGate_OpenRejections(void)
{
    TestSafetyResultGateFixture fixture = {0};
    SafetyResultGateCandidateContext changed_context = {0};
    SafetyResultGateCandidateState initial = {0};
    SafetyResultGateCandidateState closed = {0};
    SafetyResultGateCandidateState output = {0};
    SafetyConfigSourceSnapshot changed_source = {0};
    SafetyConfigSnapshot changed_config = {0};
    SafetyStableResultCandidateState changed_stable = {0};
    TestSafetyResultGate_PrepareFixture(&fixture);

    ;
    (void)Cpu2Release_CaptureU64(375U, (uint64_t)(SafetyResultGateCandidate_Init(&initial)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(376U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &initial,
                   &fixture.context,
                   0U,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRANSITION_INVALID));
    TestSafetyResultGate_IsTripTransitionFrom(&initial, &output);

    TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed);
    (void)Cpu2Release_CaptureU64(377U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch + 1U,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_EPOCH_MISMATCH));
    TestSafetyResultGate_IsTripTransitionFrom(&closed, &output);

    changed_context = fixture.context;
    changed_context.safety_session_epoch_id++;
    TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed);
    (void)Cpu2Release_CaptureU64(378U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &changed_context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_CONTEXT_MISMATCH));
    TestSafetyResultGate_IsTripTransitionFrom(&closed, &output);

    changed_context = fixture.context;
    changed_context.time_domain_id = 0U;
    TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed);
    (void)Cpu2Release_CaptureU64(379U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &changed_context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_CONTEXT_INVALID));
    TestSafetyResultGate_IsTripTransitionFrom(&closed, &output);

    changed_config = fixture.config;
    changed_config.config_crc32c ^= 1UL;
    TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed);
    (void)Cpu2Release_CaptureU64(380U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &changed_config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_CONFIG_INVALID));
    TestSafetyResultGate_IsTripTransitionFrom(&closed, &output);

    changed_source = SafetyTest_MakeConfigSource();
    changed_source.oil_level_frequency_hz++;
    SafetyTest_SealConfigSource(&changed_source);
    (void)Cpu2Release_CaptureU64(381U, (uint64_t)(SafetyConfigSnapshot_Build(
                   &changed_source,
                   &changed_config)), (uint64_t)(SAFETY_CONFIG_SNAPSHOT_RESULT_OK));
    (void)Cpu2Release_CaptureU64(382U, (uint64_t)(SafetyConfigSnapshot_IsValid(&changed_config)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(383U, (uint64_t)(changed_config.source_param_generation), (uint64_t)(fixture.context.config_generation));
    (void)Cpu2Release_CaptureU64(384U, (uint64_t)(changed_config.config_crc32c), (uint64_t)(fixture.context.config_crc32c));
    TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed);
    (void)Cpu2Release_CaptureU64(385U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &changed_config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_CONFIG_INVALID));
    TestSafetyResultGate_IsTripTransitionFrom(&closed, &output);

    changed_stable = fixture.stable;
    changed_stable.selected_result_content_crc32c ^= 1UL;
    TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed);
    (void)Cpu2Release_CaptureU64(386U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &changed_stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_STABLE_CONTENT_MISMATCH));
    TestSafetyResultGate_IsTripTransitionFrom(&closed, &output);

    TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed);
    (void)Cpu2Release_CaptureU64(387U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   NULL,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    TestSafetyResultGate_IsTripTransitionFrom(&closed, &output);

    TestSafetyResultGate_MakeOpen(&fixture, &output);
    (void)Cpu2Release_CaptureU64(388U, (uint64_t)(SafetyResultGateCandidate_CloseForContext(
                   &output,
                   &fixture.context,
                   &closed)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(389U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_EPOCH_MISMATCH));
    TestSafetyResultGate_IsTripTransitionFrom(&closed, &output);
    TestSafetyResultGate_AdvanceFixture(&fixture);
    (void)Cpu2Release_CaptureU64(390U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_EPOCH_MISMATCH));
    TestSafetyResultGate_IsTripTransitionFrom(&closed, &output);
    return;
}
static void TestSafetyResultGate_SequenceAndDeadline(void)
{
    TestSafetyResultGateFixture fixture = {0};
    TestSafetyResultGateFixture post_stop_fixture = {0};
    SafetyResultGateCandidateInputIdentity identity = {0};
    SafetyResultGateCandidateState closed = {0};
    SafetyResultGateCandidateState opened = {0};
    SafetyResultGateCandidateState pending = {0};
    SafetyResultGateCandidateState post_stop_closed = {0};
    SafetyResultGateCandidateState updating = {0};
    SafetyResultGateCandidateState output = {0};
    TestSafetyResultGate_PrepareFixture(&fixture);

    ;
    TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed);
    (void)Cpu2Release_CaptureU64(391U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   0U,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_SEQUENCE_INVALID));
    TestSafetyResultGate_IsTripTransitionFrom(&closed, &output);

    TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed);
    (void)Cpu2Release_CaptureU64(392U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   3U,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_SEQUENCE_INVALID));
    TestSafetyResultGate_IsTripTransitionFrom(&closed, &output);

    TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed);
    (void)Cpu2Release_CaptureU64(393U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_TERMINAL_EVEN,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_SEQUENCE_INVALID));
    TestSafetyResultGate_IsTripTransitionFrom(&closed, &output);

    TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed);
    (void)Cpu2Release_CaptureU64(394U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   fixture.content.source_input.assembled_at_ms - UINT64_C(1),
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_DEADLINE_INVALID));
    TestSafetyResultGate_IsTripTransitionFrom(&closed, &output);

    TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed);
    (void)Cpu2Release_CaptureU64(395U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_READ_DEADLINE_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_DEADLINE_INVALID));
    TestSafetyResultGate_IsTripTransitionFrom(&closed, &output);

    TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed);
    (void)Cpu2Release_CaptureU64(396U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_STABLE_DEADLINE_MS + UINT64_C(1),
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_DEADLINE_INVALID));
    TestSafetyResultGate_IsTripTransitionFrom(&closed, &output);

    TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed);
    (void)Cpu2Release_CaptureU64(397U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_STABLE_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(398U, (uint64_t)(output.active_read_deadline_ms), (uint64_t)(TEST_GATE_STABLE_DEADLINE_MS));

    TestSafetyResultGate_MakeClosed(
                   &fixture.context,
                   &closed);
    (void)Cpu2Release_CaptureU64(399U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_MAX_NORMAL,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &opened)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(400U, (uint64_t)(opened.last_payload_even_sequence), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_MAX_NORMAL));
    (void)Cpu2Release_CaptureU64(401U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &opened,
        SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_MAX_NORMAL,
        &fixture.content,
        SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_MAX_NORMAL,
        &opened,
        &fixture.context,
        TEST_GATE_NOW_MS)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(402U, (uint64_t)(SafetyResultGateCandidate_CloseForContext(
                   &opened,
                   &fixture.context,
                   &closed)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));

    TestSafetyResultGate_AdvanceFixture(&fixture);
    identity = TestSafetyResultGate_MakeInputIdentity(
        &fixture.context,
        &fixture.content);
    (void)Cpu2Release_CaptureU64(403U, (uint64_t)(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &identity,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED));
    TestSafetyResultGate_IsTerminalClosed(&output);
    TestSafetyResultGate_RebindStableContentToEpoch(
                   &fixture,
                   closed.gate_epoch);
    (void)Cpu2Release_CaptureU64(404U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &closed,
                   &fixture.context,
                   closed.gate_epoch,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &pending)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED));
    TestSafetyResultGate_IsTerminalClosed(&pending);
    (void)Cpu2Release_CaptureU64(405U, (uint64_t)(SafetyResultGateCandidate_CloseFromTrip(&output, &updating)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED));
    (void)Cpu2Release_CaptureI32(406U, (int32_t)(memcmp(&output, &updating, sizeof(output))), (int32_t)(0));

    TestSafetyResultGate_PrepareFixture(&fixture);
    TestSafetyResultGate_MakeOpen(&fixture, &opened);
    TestSafetyResultGate_AdvanceFixture(&fixture);
    identity = TestSafetyResultGate_MakeInputIdentity(
        &fixture.context,
        &fixture.content);
    (void)Cpu2Release_CaptureU64(407U, (uint64_t)(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &identity,
                   &pending)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(408U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &updating)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(409U, (uint64_t)(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &updating,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS - UINT64_C(1),
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_DEADLINE_INVALID));
    TestSafetyResultGate_IsTripTransitionFrom(
        &updating,
        &output);
    (void)Cpu2Release_CaptureU64(410U, (uint64_t)(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &updating,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   &opened)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(411U, (uint64_t)(opened.active_committed_at_ms), (uint64_t)(TEST_GATE_NOW_MS));
    (void)Cpu2Release_CaptureU64(412U, (uint64_t)(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &updating,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_READ_DEADLINE_MS - UINT64_C(1),
                   &opened)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(413U, (uint64_t)(opened.active_committed_at_ms), (uint64_t)((TEST_GATE_READ_DEADLINE_MS - UINT64_C(1))));
    (void)Cpu2Release_CaptureU64(414U, (uint64_t)(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &updating,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_DEADLINE_INVALID));
    TestSafetyResultGate_IsTripTransitionFrom(
        &updating,
        &output);

    TestSafetyResultGate_PrepareFixture(&fixture);
    TestSafetyResultGate_MakeOpen(&fixture, &opened);
    TestSafetyResultGate_AdvanceFixture(&fixture);
    identity = TestSafetyResultGate_MakeInputIdentity(
        &fixture.context,
        &fixture.content);
    (void)Cpu2Release_CaptureU64(415U, (uint64_t)(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &identity,
                   &pending)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(416U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &updating)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(417U, (uint64_t)(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &updating,
                   SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_MAX_NORMAL,
                   TEST_GATE_NOW_MS,
                   &opened)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(418U, (uint64_t)(opened.last_payload_even_sequence), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_MAX_NORMAL));
    TestSafetyResultGate_AdvanceFixture(&fixture);
    identity = TestSafetyResultGate_MakeInputIdentity(
        &fixture.context,
        &fixture.content);
    (void)Cpu2Release_CaptureU64(419U, (uint64_t)(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &identity,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED));
    TestSafetyResultGate_IsTerminalClosed(&output);

    pending.last_payload_even_sequence =
        SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_MAX_NORMAL;
    TestSafetyResultGate_ResealState(&pending);
    (void)Cpu2Release_CaptureU64(420U, (uint64_t)(SafetyResultGateCandidate_IsValid(&pending)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(421U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED));
    TestSafetyResultGate_IsTerminalClosed(&output);

    updating.last_payload_even_sequence =
        SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_MAX_NORMAL;
    TestSafetyResultGate_ResealState(&updating);
    (void)Cpu2Release_CaptureU64(422U, (uint64_t)(SafetyResultGateCandidate_IsValid(&updating)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(423U, (uint64_t)(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &updating,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED));
    TestSafetyResultGate_IsTerminalClosed(&output);

    TestSafetyResultGate_PreparePostStopFixture(
                   &post_stop_fixture);
    TestSafetyResultGate_MakeClosed(
                   &post_stop_fixture.context,
                   &post_stop_closed);
    (void)Cpu2Release_CaptureU64(424U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &post_stop_closed,
                   &post_stop_fixture.context,
                   post_stop_closed.gate_epoch,
                   &post_stop_fixture.config,
                   &post_stop_fixture.stable,
                   &post_stop_fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_POST_STOP_DEADLINE_MS + UINT64_C(1),
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_DEADLINE_INVALID));
    TestSafetyResultGate_IsTripTransitionFrom(
        &post_stop_closed,
        &output);
    (void)Cpu2Release_CaptureU64(425U, (uint64_t)(SafetyResultGateCandidate_CompareAndOpen(
                   &post_stop_closed,
                   &post_stop_fixture.context,
                   post_stop_closed.gate_epoch,
                   &post_stop_fixture.config,
                   &post_stop_fixture.stable,
                   &post_stop_fixture.content,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_POST_STOP_DEADLINE_MS,
                   &opened)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(426U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &post_stop_fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        &post_stop_fixture.context,
        TEST_GATE_POST_STOP_DEADLINE_MS - UINT64_C(1))), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(427U, (uint64_t)(SafetyResultGateCandidate_IsReadable(
        &opened,
        TEST_GATE_FIRST_SEQUENCE,
        &post_stop_fixture.content,
        TEST_GATE_FIRST_SEQUENCE,
        &opened,
        &post_stop_fixture.context,
        TEST_GATE_POST_STOP_DEADLINE_MS)), (uint64_t)(0U));
    TestSafetyResultGate_AdvanceFixture(
                   &post_stop_fixture);
    identity = TestSafetyResultGate_MakeInputIdentity(
        &post_stop_fixture.context,
        &post_stop_fixture.content);
    (void)Cpu2Release_CaptureU64(428U, (uint64_t)(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &identity,
                   &pending)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(429U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &post_stop_fixture.config,
                   &post_stop_fixture.stable,
                   &post_stop_fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_POST_STOP_DEADLINE_MS + UINT64_C(1),
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_DEADLINE_INVALID));
    TestSafetyResultGate_IsTripTransitionFrom(&pending, &output);
    (void)Cpu2Release_CaptureU64(430U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &post_stop_fixture.config,
                   &post_stop_fixture.stable,
                   &post_stop_fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_POST_STOP_DEADLINE_MS,
                   &updating)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(431U, (uint64_t)(updating.prepared_read_deadline_ms), (uint64_t)(TEST_GATE_POST_STOP_DEADLINE_MS));
    return;
}
static void TestSafetyResultGate_PendingRejections(void)
{
    TestSafetyResultGateFixture fixture = {0};
    SafetyStableResultCandidateState previous_stable = {0};
    SafetyResultContent previous_content = {0};
    SafetyResultGateCandidateContext invalid_context = {0};
    SafetyResultGateCandidateInputIdentity identity = {0};
    SafetyResultGateCandidateInputIdentity changed_identity = {0};
    SafetyResultGateCandidateState initial = {0};
    SafetyResultGateCandidateState opened = {0};
    SafetyResultGateCandidateState pending = {0};
    SafetyResultGateCandidateState updating = {0};
    SafetyResultGateCandidateState output = {0};
    SafetyConfigSourceSnapshot changed_source = {0};
    SafetyConfigSnapshot changed_config = {0};
    SafetyStableResultCandidateState changed_stable = {0};
    TestSafetyResultGate_PrepareFixture(&fixture);

    ;
    TestSafetyResultGate_MakeOpen(&fixture, &opened);
    previous_stable = fixture.stable;
    previous_content = fixture.content;
    TestSafetyResultGate_AdvanceFixture(&fixture);
    identity = TestSafetyResultGate_MakeInputIdentity(
        &fixture.context,
        &fixture.content);

    changed_identity = identity;
    changed_identity.source_input_content_crc32c = 0U;
    (void)Cpu2Release_CaptureU64(432U, (uint64_t)(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &changed_identity,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_INPUT_IDENTITY_INVALID));
    TestSafetyResultGate_IsTripTransitionFrom(&opened, &output);

    changed_identity = identity;
    changed_identity.context.safety_session_epoch_id++;
    (void)Cpu2Release_CaptureU64(433U, (uint64_t)(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &changed_identity,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_CONTEXT_MISMATCH));
    TestSafetyResultGate_IsTripTransitionFrom(&opened, &output);

    changed_identity = TestSafetyResultGate_MakeInputIdentity(
        &fixture.context,
        &previous_content);
    (void)Cpu2Release_CaptureU64(434U, (uint64_t)(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &changed_identity,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_INPUT_IDENTITY_MISMATCH));
    TestSafetyResultGate_IsTripTransitionFrom(&opened, &output);

    (void)Cpu2Release_CaptureU64(435U, (uint64_t)(SafetyResultGateCandidate_AnnounceInputPending(
                   &opened,
                   &identity,
                   &pending)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(436U, (uint64_t)(SafetyResultGateCandidate_AnnounceInputPending(
                   &pending,
                   &identity,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRANSITION_INVALID));
    TestSafetyResultGate_IsTripTransitionFrom(&pending, &output);

    (void)Cpu2Release_CaptureU64(437U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS - UINT64_C(1),
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_DEADLINE_INVALID));
    TestSafetyResultGate_IsTripTransitionFrom(&pending, &output);

    (void)Cpu2Release_CaptureU64(438U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &previous_stable,
                   &previous_content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_INPUT_IDENTITY_MISMATCH));
    TestSafetyResultGate_IsTripTransitionFrom(&pending, &output);

    changed_config = fixture.config;
    changed_config.config_crc32c ^= 1UL;
    (void)Cpu2Release_CaptureU64(439U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &changed_config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_CONFIG_INVALID));
    TestSafetyResultGate_IsTripTransitionFrom(&pending, &output);

    changed_source = SafetyTest_MakeConfigSource();
    changed_source.commit.requested_generation++;
    changed_source.commit.completed_generation++;
    SafetyTest_SealConfigSource(&changed_source);
    (void)Cpu2Release_CaptureU64(440U, (uint64_t)(SafetyConfigSnapshot_Build(
                   &changed_source,
                   &changed_config)), (uint64_t)(SAFETY_CONFIG_SNAPSHOT_RESULT_OK));
    (void)Cpu2Release_CaptureU64(441U, (uint64_t)(SafetyConfigSnapshot_IsValid(&changed_config)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(442U, (uint64_t)(changed_config.source_param_generation), (uint64_t)(fixture.context.config_generation));
    (void)Cpu2Release_CaptureU64(443U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &changed_config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_CONFIG_INVALID));
    TestSafetyResultGate_IsTripTransitionFrom(&pending, &output);

    changed_stable = fixture.stable;
    changed_stable.state_crc32c ^= 1UL;
    (void)Cpu2Release_CaptureU64(444U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &changed_stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_STABLE_CONTENT_MISMATCH));
    TestSafetyResultGate_IsTripTransitionFrom(&pending, &output);

    (void)Cpu2Release_CaptureU64(445U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_READ_DEADLINE_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_DEADLINE_INVALID));
    TestSafetyResultGate_IsTripTransitionFrom(&pending, &output);

    (void)Cpu2Release_CaptureU64(446U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &fixture.stable,
                   NULL,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    TestSafetyResultGate_IsTripTransitionFrom(&pending, &output);

    (void)Cpu2Release_CaptureU64(447U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &opened,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRANSITION_INVALID));
    TestSafetyResultGate_IsTripTransitionFrom(&opened, &output);

    (void)Cpu2Release_CaptureU64(448U, (uint64_t)(SafetyResultGateCandidate_BeginPendingPayloadUpdate(
                   &pending,
                   &fixture.config,
                   &fixture.stable,
                   &fixture.content,
                   TEST_GATE_NOW_MS,
                   TEST_GATE_READ_DEADLINE_MS,
                   &updating)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(449U, (uint64_t)(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &updating,
                   TEST_GATE_FIRST_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_SEQUENCE_INVALID));
    TestSafetyResultGate_IsTripTransitionFrom(
        &updating,
        &output);

    (void)Cpu2Release_CaptureU64(450U, (uint64_t)(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &updating,
                   0U,
                   TEST_GATE_NOW_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_SEQUENCE_INVALID));
    TestSafetyResultGate_IsTripTransitionFrom(
        &updating,
        &output);

    (void)Cpu2Release_CaptureU64(451U, (uint64_t)(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &updating,
                   SAFETY_RESULT_GATE_CANDIDATE_PAYLOAD_SEQUENCE_TERMINAL_EVEN,
                   TEST_GATE_NOW_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_SEQUENCE_INVALID));
    TestSafetyResultGate_IsTripTransitionFrom(
        &updating,
        &output);

    (void)Cpu2Release_CaptureU64(452U, (uint64_t)(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &updating,
                   TEST_GATE_SECOND_SEQUENCE + 1U,
                   TEST_GATE_NOW_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_SEQUENCE_INVALID));
    TestSafetyResultGate_IsTripTransitionFrom(
        &updating,
        &output);

    (void)Cpu2Release_CaptureU64(453U, (uint64_t)(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &updating,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_READ_DEADLINE_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_DEADLINE_INVALID));
    TestSafetyResultGate_IsTripTransitionFrom(
        &updating,
        &output);

    (void)Cpu2Release_CaptureU64(454U, (uint64_t)(SafetyResultGateCandidate_CommitOpenPayloadUpdate(
                   &opened,
                   TEST_GATE_SECOND_SEQUENCE,
                   TEST_GATE_NOW_MS,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRANSITION_INVALID));
    TestSafetyResultGate_IsTripTransitionFrom(&opened, &output);

    invalid_context = fixture.context;
    invalid_context.time_domain_id = 0U;
    (void)Cpu2Release_CaptureU64(455U, (uint64_t)(SafetyResultGateCandidate_Init(&initial)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
    (void)Cpu2Release_CaptureU64(456U, (uint64_t)(SafetyResultGateCandidate_CloseForContext(
                   &initial,
                   &invalid_context,
                   &output)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_CONTEXT_INVALID));
    TestSafetyResultGate_IsTripTransitionFrom(&initial, &output);
    return;
}
static void TestSafetyFaultResultClose_DecisionsMatch(
    SafetyRuntimeFaultHandoffCandidateDecision first,
    SafetyRuntimeFaultHandoffCandidateDecision second)
{
(void)Cpu2Release_CaptureU64(46U, (uint64_t)(first.route), (uint64_t)(second.route));
(void)Cpu2Release_CaptureU64(47U, (uint64_t)(first.domain), (uint64_t)(second.domain));
(void)Cpu2Release_CaptureU64(48U, (uint64_t)(first.raw_result), (uint64_t)(second.raw_result));
(void)Cpu2Release_CaptureU64(49U, (uint64_t)(first.failure_class), (uint64_t)(second.failure_class));
(void)Cpu2Release_CaptureU64(50U, (uint64_t)(first.required_obligations), (uint64_t)(second.required_obligations));
}
static void TestSafetyFaultResultClose_ApplyAndCheck(
    SafetyRuntimeFaultHandoffCandidateDecision decision,
    const SafetyResultGateCandidateState *current_gate,
    SafetyRuntimeFaultResultCloseCandidateDecisionValidation
        expected_decision_validation,
    SafetyRuntimeFaultResultCloseCandidateResult expected_apply_result,
    SafetyResultGateCandidateResult expected_close_result,
    SafetyRuntimeFaultResultCloseCandidateAdvance *advance)
{
    SafetyResultGateCandidateState current_before = {0};
    SafetyRuntimeFaultResultCloseCandidateAdvance expected_advance = {0};
    SafetyResultGateCandidateResult close_result = {0};

    (void)memcpy(&current_before, current_gate, sizeof(current_before));
    close_result = SafetyResultGateCandidate_CloseFromTrip(
        current_gate,
        &expected_advance.next_gate);
    (void)Cpu2Release_CaptureU64(457U, (uint64_t)(close_result), (uint64_t)(expected_close_result));
    expected_advance.source_decision = decision;
    expected_advance.decision_validation =
        (uint32_t)expected_decision_validation;
    expected_advance.gate_close_result = (uint32_t)close_result;
    expected_advance.modeled_prepared_obligations =
        SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_MODELED_PREPARED_OBLIGATIONS;
    expected_advance.pending_obligations =
        SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_PENDING_OBLIGATIONS;
    expected_advance.reserved_zero = 0U;
    expected_advance.source_gate = *current_gate;

    (void)memset(advance, 0xA5, sizeof(*advance));
    (void)Cpu2Release_CaptureU64(458U, (uint64_t)(SafetyRuntimeFaultResultCloseCandidate_Apply(
                   decision,
                   current_gate,
                   advance)), (uint64_t)(expected_apply_result));
    (void)Cpu2Release_CaptureI32(459U, (int32_t)(memcmp(
                   current_gate,
                   &current_before,
                   sizeof(current_before))), (int32_t)(0));
    (void)Cpu2Release_CaptureI32(460U, (int32_t)(memcmp(
                   advance,
                   &expected_advance,
                   sizeof(expected_advance))), (int32_t)(0));
    TestSafetyFaultResultClose_DecisionsMatch(
        advance->source_decision,
        decision);
    (void)Cpu2Release_CaptureU64(461U, (uint64_t)(advance->decision_validation), (uint64_t)((uint32_t)expected_decision_validation));
    (void)Cpu2Release_CaptureU64(462U, (uint64_t)(SafetyResultGateCandidate_IsValid(&advance->next_gate)), (uint64_t)(0U));
    (void)Cpu2Release_CaptureU64(463U, (uint64_t)(advance->modeled_prepared_obligations), (uint64_t)(UINT32_C(0x02)));
    (void)Cpu2Release_CaptureU64(464U, (uint64_t)(advance->pending_obligations), (uint64_t)(UINT32_C(0x0F)));
    (void)Cpu2Release_CaptureU64(465U, (uint64_t)(advance->reserved_zero), (uint64_t)(0U));
    return;
}
static void TestSafetyFaultResultClose_RejectAndCheck(
    SafetyRuntimeFaultHandoffCandidateDecision decision,
    const SafetyResultGateCandidateState *current_gate,
    SafetyRuntimeFaultResultCloseCandidateResult expected_result)
{
    SafetyResultGateCandidateState current_before = {0};
    SafetyRuntimeFaultResultCloseCandidateAdvance advance = {0};

    (void)memcpy(&current_before, current_gate, sizeof(current_before));
    (void)memset(&advance, 0xA5, sizeof(advance));
    (void)Cpu2Release_CaptureU64(466U, (uint64_t)(SafetyRuntimeFaultResultCloseCandidate_Apply(
                   decision,
                   current_gate,
                   &advance)), (uint64_t)(expected_result));
    (void)Cpu2Release_CaptureI32(467U, (int32_t)(memcmp(
                   current_gate,
                   &current_before,
                   sizeof(current_before))), (int32_t)(0));
    (void)Cpu2Release_CaptureI32(468U, (int32_t)(memcmp(
                   &advance,
                   &g_test_fault_result_close_zero_advance,
                   sizeof(advance))), (int32_t)(0));
    return;
}
static void TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
    SafetyRuntimeFaultHandoffCandidateDecision decision,
    const SafetyResultGateCandidateState *current_gate)
{
    SafetyRuntimeFaultResultCloseCandidateAdvance advance = {0};

    TestSafetyFaultResultClose_ApplyAndCheck(
        decision,
        current_gate,
        SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_INVALID_FAIL_CLOSED,
        SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
        SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
        &advance);
    return;
}
static void TestSafetyFaultResultClose_CanonicalHandoffs(void)
{
    TestSafetyResultGateFixture fixture = {0};
    SafetyResultGateCandidateState opened = {0};
    SafetyRuntimeFaultHandoffCandidateDecision decision = {0};
    SafetyRuntimeFaultResultCloseCandidateAdvance advance = {0};
    uint32_t raw_result;
    uint32_t prepared_count = 0U;
    TestSafetyResultGate_PrepareFixture(&fixture);

    ;
    TestSafetyResultGate_MakeOpen(&fixture, &opened);

    for (raw_result =
             (uint32_t)
                 SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_INVALID_ARGUMENT;
         raw_result <=
         (uint32_t)
             SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR;
         raw_result++) {
        decision = SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(
            raw_result);
        TestSafetyFaultResultClose_ApplyAndCheck(
                       decision,
                       &opened,
                       SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                       SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                       SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                       &advance);
        prepared_count++;
    }
    decision = SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(
        (uint32_t)
            SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR +
        1U);
    TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &opened,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance);
    prepared_count++;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(
        UINT32_MAX);
    TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &opened,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance);
    prepared_count++;

    for (raw_result =
             (uint32_t)
                 SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_INVALID_ARGUMENT;
         raw_result <=
         (uint32_t)SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_RUNTIME_ERROR;
         raw_result++) {
        decision = SafetyRuntimeFaultHandoffCandidate_RouteOwnerResult(
            raw_result);
        TestSafetyFaultResultClose_ApplyAndCheck(
                       decision,
                       &opened,
                       SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                       SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                       SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                       &advance);
        prepared_count++;
    }
    decision = SafetyRuntimeFaultHandoffCandidate_RouteOwnerResult(
        (uint32_t)SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_RUNTIME_ERROR + 1U);
    TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &opened,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance);
    prepared_count++;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteOwnerResult(UINT32_MAX);
    TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &opened,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance);
    prepared_count++;

    for (raw_result =
             (uint32_t)
                 SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_INVALID_ARGUMENT;
         raw_result <=
         (uint32_t)
             SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_FACT_INVALID;
         raw_result++) {
        decision = SafetyRuntimeFaultHandoffCandidate_RouteCompletionResult(
            raw_result);
        TestSafetyFaultResultClose_ApplyAndCheck(
                       decision,
                       &opened,
                       SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                       SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                       SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                       &advance);
        prepared_count++;
    }
    decision = SafetyRuntimeFaultHandoffCandidate_RouteCompletionResult(
        (uint32_t)
            SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_FACT_INVALID +
        1U);
    TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &opened,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance);
    prepared_count++;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteCompletionResult(
        UINT32_MAX);
    TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &opened,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance);
    prepared_count++;

    for (raw_result =
             (uint32_t)
                 SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_INVALID_ARGUMENT;
         raw_result <=
         (uint32_t)
             SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_BINDING_INVALID;
         raw_result++) {
        decision =
            SafetyRuntimeFaultHandoffCandidate_RouteResultBindingResult(
                raw_result);
        TestSafetyFaultResultClose_ApplyAndCheck(
                       decision,
                       &opened,
                       SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                       SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                       SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                       &advance);
        prepared_count++;
    }
    decision = SafetyRuntimeFaultHandoffCandidate_RouteResultBindingResult(
        (uint32_t)
            SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_BINDING_INVALID +
        1U);
    TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &opened,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance);
    prepared_count++;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteResultBindingResult(
        UINT32_MAX);
    TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &opened,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance);
    prepared_count++;

    for (raw_result =
             (uint32_t)
                 SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_INVALID_ARGUMENT;
         raw_result <=
         (uint32_t)
             SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR;
         raw_result++) {
        decision = SafetyRuntimeFaultHandoffCandidate_RouteResultPortResult(
            raw_result);
        TestSafetyFaultResultClose_ApplyAndCheck(
                       decision,
                       &opened,
                       SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                       SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                       SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                       &advance);
        prepared_count++;
    }
    decision = SafetyRuntimeFaultHandoffCandidate_RouteResultPortResult(
        (uint32_t)
            SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR +
        1U);
    TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &opened,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance);
    prepared_count++;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteResultPortResult(
        UINT32_MAX);
    TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &opened,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance);
    prepared_count++;

    for (raw_result =
             (uint32_t)
                 SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_INVALID_ARGUMENT;
         raw_result <=
         (uint32_t)
             SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_PORT_COMMIT_REJECTED;
         raw_result++) {
        decision =
            SafetyRuntimeFaultHandoffCandidate_RouteResultUpdatePublishResult(
                raw_result);
        TestSafetyFaultResultClose_ApplyAndCheck(
                       decision,
                       &opened,
                       SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                       SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                       SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                       &advance);
        prepared_count++;
    }
    decision =
        SafetyRuntimeFaultHandoffCandidate_RouteResultUpdatePublishResult(
            (uint32_t)
                SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_PORT_COMMIT_REJECTED +
            1U);
    TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &opened,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance);
    prepared_count++;
    decision =
        SafetyRuntimeFaultHandoffCandidate_RouteResultUpdatePublishResult(
            UINT32_MAX);
    TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &opened,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance);
    prepared_count++;

    for (raw_result =
             (uint32_t)
                 SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
         raw_result <=
         (uint32_t)
             SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR;
         raw_result++) {
        decision =
            SafetyRuntimeFaultHandoffCandidate_RouteResultInvalidateResult(
                raw_result);
        (void)Cpu2Release_CaptureU64(469U, (uint64_t)(decision.route), (uint64_t)((uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED));
        (void)Cpu2Release_CaptureU64(470U, (uint64_t)(decision.domain), (uint64_t)((uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_INVALIDATE));
        (void)Cpu2Release_CaptureU64(471U, (uint64_t)(decision.raw_result), (uint64_t)(raw_result));
        (void)Cpu2Release_CaptureU64(472U, (uint64_t)(decision.failure_class), (uint64_t)((uint32_t)
                SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_DEFINED_NONCOMMITTED));
        (void)Cpu2Release_CaptureU64(473U, (uint64_t)(decision.required_obligations), (uint64_t)(SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL));
        TestSafetyFaultResultClose_ApplyAndCheck(
                       decision,
                       &opened,
                       SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                       SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                       SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                       &advance);
        prepared_count++;
    }
    decision =
        SafetyRuntimeFaultHandoffCandidate_RouteResultInvalidateResult(
            (uint32_t)
                SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR +
            1U);
    (void)Cpu2Release_CaptureU64(474U, (uint64_t)(decision.domain), (uint64_t)((uint32_t)
            SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_INVALIDATE));
    (void)Cpu2Release_CaptureU64(475U, (uint64_t)(decision.failure_class), (uint64_t)((uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_UNKNOWN));
    TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &opened,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance);
    prepared_count++;
    decision =
        SafetyRuntimeFaultHandoffCandidate_RouteResultInvalidateResult(
            UINT32_MAX);
    (void)Cpu2Release_CaptureU64(476U, (uint64_t)(decision.domain), (uint64_t)((uint32_t)
            SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_INVALIDATE));
    (void)Cpu2Release_CaptureU64(477U, (uint64_t)(decision.failure_class), (uint64_t)((uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_UNKNOWN));
    TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &opened,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance);
    prepared_count++;

    (void)Cpu2Release_CaptureU64(478U, (uint64_t)(prepared_count), (uint64_t)((((uint32_t)
              SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR -
          (uint32_t)
              SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_INVALID_ARGUMENT +
          3U) +
         ((uint32_t)SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_RUNTIME_ERROR -
          (uint32_t)SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_INVALID_ARGUMENT +
          3U) +
         ((uint32_t)
              SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_FACT_INVALID -
          (uint32_t)
              SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_INVALID_ARGUMENT +
          3U) +
         ((uint32_t)
              SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_BINDING_INVALID -
          (uint32_t)
              SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_INVALID_ARGUMENT +
          3U) +
         ((uint32_t)
              SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR -
          (uint32_t)
              SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_INVALID_ARGUMENT +
          3U) +
         ((uint32_t)
              SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_PORT_COMMIT_REJECTED -
          (uint32_t)
              SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_INVALID_ARGUMENT +
          3U) +
         ((uint32_t)
              SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR -
          (uint32_t)
              SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_INVALID_ARGUMENT +
          3U))));
    return;
}
static void TestSafetyFaultResultClose_DecisionRejections(void)
{
    TestSafetyResultGateFixture fixture = {0};
    SafetyResultGateCandidateState opened = {0};
    SafetyResultGateCandidateState damaged = {0};
    SafetyRuntimeFaultHandoffCandidateDecision decision = {0};
    SafetyRuntimeFaultHandoffCandidateDecision forged = {0};
    SafetyRuntimeFaultHandoffCandidateDecision canonical_normal = {0};
    SafetyRuntimeFaultHandoffCandidateDecision canonical_fault_locked = {0};
    uint32_t committed_count = 0U;
    uint32_t forged_count = 0U;
    TestSafetyResultGate_PrepareFixture(&fixture);

    ;
    TestSafetyResultGate_MakeOpen(&fixture, &opened);
    damaged = opened;
    damaged.state_crc32c_inverse ^= 1UL;
    (void)Cpu2Release_CaptureU64(479U, (uint64_t)(SafetyResultGateCandidate_IsValid(&damaged)), (uint64_t)(0U));

    decision = SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(
        (uint32_t)SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_OK);
    canonical_normal = decision;
    TestSafetyFaultResultClose_RejectAndCheck(
                   decision,
                   &damaged,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_DECISION_NOT_HANDOFF);
    committed_count++;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(
        (uint32_t)
            SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED);
    canonical_fault_locked = decision;
    TestSafetyFaultResultClose_ObserveDecisionsNotAllEqual(
        canonical_normal,
        canonical_fault_locked);
    TestSafetyFaultResultClose_RejectAndCheck(
                   decision,
                   &damaged,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_DECISION_NOT_HANDOFF);
    committed_count++;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteOwnerResult(
        (uint32_t)SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    TestSafetyFaultResultClose_DecisionsMatch(
        decision,
        canonical_normal);
    TestSafetyFaultResultClose_RejectAndCheck(
                   decision,
                   &damaged,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_DECISION_NOT_HANDOFF);
    committed_count++;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteOwnerResult(
        (uint32_t)
            SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED);
    TestSafetyFaultResultClose_DecisionsMatch(
        decision,
        canonical_fault_locked);
    TestSafetyFaultResultClose_RejectAndCheck(
                   decision,
                   &damaged,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_DECISION_NOT_HANDOFF);
    committed_count++;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteCompletionResult(
        (uint32_t)
            SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK);
    TestSafetyFaultResultClose_DecisionsMatch(
        decision,
        canonical_normal);
    TestSafetyFaultResultClose_RejectAndCheck(
                   decision,
                   &damaged,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_DECISION_NOT_HANDOFF);
    committed_count++;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteResultBindingResult(
        (uint32_t)
            SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PREPARED_OK);
    TestSafetyFaultResultClose_DecisionsMatch(
        decision,
        canonical_normal);
    TestSafetyFaultResultClose_RejectAndCheck(
                   decision,
                   &damaged,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_DECISION_NOT_HANDOFF);
    committed_count++;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteResultPortResult(
        (uint32_t)SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TestSafetyFaultResultClose_DecisionsMatch(
        decision,
        canonical_normal);
    TestSafetyFaultResultClose_RejectAndCheck(
                   decision,
                   &damaged,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_DECISION_NOT_HANDOFF);
    committed_count++;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteResultPortResult(
        (uint32_t)
            SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED);
    TestSafetyFaultResultClose_DecisionsMatch(
        decision,
        canonical_fault_locked);
    TestSafetyFaultResultClose_RejectAndCheck(
                   decision,
                   &damaged,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_DECISION_NOT_HANDOFF);
    committed_count++;
    decision =
        SafetyRuntimeFaultHandoffCandidate_RouteResultUpdatePublishResult(
            (uint32_t)SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_OK);
    TestSafetyFaultResultClose_DecisionsMatch(
        decision,
        canonical_normal);
    TestSafetyFaultResultClose_RejectAndCheck(
                   decision,
                   &damaged,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_DECISION_NOT_HANDOFF);
    committed_count++;
    decision =
        SafetyRuntimeFaultHandoffCandidate_RouteResultUpdatePublishResult(
            (uint32_t)
                SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED);
    TestSafetyFaultResultClose_DecisionsMatch(
        decision,
        canonical_fault_locked);
    TestSafetyFaultResultClose_RejectAndCheck(
                   decision,
                   &damaged,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_DECISION_NOT_HANDOFF);
    committed_count++;
    decision =
        SafetyRuntimeFaultHandoffCandidate_RouteResultInvalidateResult(
            (uint32_t)SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OK);
    TestSafetyFaultResultClose_DecisionsMatch(
        decision,
        canonical_normal);
    TestSafetyFaultResultClose_RejectAndCheck(
                   decision,
                   &damaged,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_DECISION_NOT_HANDOFF);
    committed_count++;
    decision =
        SafetyRuntimeFaultHandoffCandidate_RouteResultInvalidateResult(
            (uint32_t)
                SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED);
    TestSafetyFaultResultClose_DecisionsMatch(
        decision,
        canonical_fault_locked);
    TestSafetyFaultResultClose_RejectAndCheck(
                   decision,
                   &damaged,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_DECISION_NOT_HANDOFF);
    committed_count++;
    (void)Cpu2Release_CaptureU64(480U, (uint64_t)(committed_count), (uint64_t)(12U));

    forged = (SafetyRuntimeFaultHandoffCandidateDecision){0};
    TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened);
    forged_count++;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(
        (uint32_t)SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_INVALID_ARGUMENT);
    forged = decision;
    forged.domain =
        (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_NONE;
    TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened);
    forged_count++;
    forged = decision;
    forged.route = UINT32_MAX;
    TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened);
    forged_count++;
    forged = decision;
    forged.route =
        (uint32_t)
            SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_NORMAL;
    TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened);
    forged_count++;
    forged = decision;
    forged.raw_result =
        (uint32_t)SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_OK;
    TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened);
    forged_count++;
    forged = decision;
    forged.failure_class =
        (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_UNKNOWN;
    TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened);
    forged_count++;
    forged = decision;
    forged.required_obligations &=
        ~SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_OBLIGATION_RESULT_VISIBILITY_CLOSE;
    TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened);
    forged_count++;
    forged = decision;
    forged.required_obligations |= UINT32_C(0x00000010);
    TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened);
    forged_count++;

    forged = SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(
        (uint32_t)SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_OK);
    forged.domain =
        (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_INGRESS;
    TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened);
    forged_count++;
    forged = SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(
        (uint32_t)SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_OK);
    forged.raw_result = 1U;
    TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened);
    forged_count++;
    forged = SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(
        (uint32_t)SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_OK);
    forged.failure_class =
        (uint32_t)
            SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_DEFINED_NONCOMMITTED;
    TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened);
    forged_count++;
    forged = SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(
        (uint32_t)SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_OK);
    forged.required_obligations =
        SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL;
    TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened);
    forged_count++;
    forged = SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(
        (uint32_t)
            SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED);
    forged.raw_result = 0U;
    TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened);
    forged_count++;

    forged = canonical_fault_locked;
    forged.domain =
        (uint32_t)SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_INGRESS;
    TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened);
    forged_count++;
    forged = canonical_fault_locked;
    forged.failure_class =
        (uint32_t)
            SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_DEFINED_NONCOMMITTED;
    TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened);
    forged_count++;
    forged = canonical_fault_locked;
    forged.required_obligations =
        SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL;
    TestSafetyFaultResultClose_InvalidFailClosedAndCheck(
                   forged,
                   &opened);
    forged_count++;
    (void)Cpu2Release_CaptureU64(481U, (uint64_t)(forged_count), (uint64_t)(16U));
    return;
}
static void TestSafetyFaultResultClose_GateOutcomes(void)
{
    TestSafetyResultGateFixture fixture = {0};
    SafetyResultGateCandidateState opened = {0};
    SafetyResultGateCandidateState trip = {0};
    SafetyResultGateCandidateState exhausted = {0};
    SafetyResultGateCandidateState terminal = {0};
    SafetyResultGateCandidateState damaged = {0};
    SafetyRuntimeFaultHandoffCandidateDecision decision = {0};
    SafetyRuntimeFaultResultCloseCandidateAdvance advance = {0};
    TestSafetyResultGate_PrepareFixture(&fixture);

    ;
    TestSafetyResultGate_MakeOpen(&fixture, &opened);
    decision = SafetyRuntimeFaultHandoffCandidate_RouteOwnerResult(
        (uint32_t)SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_RUNTIME_ERROR);

    (void)Cpu2Release_CaptureU64(482U, (uint64_t)(SafetyResultGateCandidate_CloseFromTrip(&opened, &trip)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED));
    TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &trip,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &advance);
    (void)Cpu2Release_CaptureI32(483U, (int32_t)(memcmp(&advance.next_gate, &trip, sizeof(trip))), (int32_t)(0));

    exhausted = opened;
    exhausted.gate_epoch =
        SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_MAX_NORMAL;
    TestSafetyResultGate_ResealState(&exhausted);
    (void)Cpu2Release_CaptureU64(484U, (uint64_t)(SafetyResultGateCandidate_IsValid(&exhausted)), (uint64_t)(0U));
    TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &exhausted,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TERMINAL_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED,
                   &advance);
    TestSafetyResultGate_IsTerminalClosed(&advance.next_gate);
    terminal = advance.next_gate;

    TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &terminal,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TERMINAL_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TERMINAL_CLOSED,
                   &advance);
    (void)Cpu2Release_CaptureI32(485U, (int32_t)(memcmp(&advance.next_gate, &terminal, sizeof(terminal))), (int32_t)(0));

    damaged = opened;
    damaged.state_crc32c_inverse ^= 1UL;
    TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &damaged,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_STATE_INVALID_TERMINAL_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_STATE_INVALID,
                   &advance);
    TestSafetyResultGate_IsTerminalClosed(&advance.next_gate);
    return;
}
static void TestSafetyFaultResultClose_CommitBinding(void)
{
    TestSafetyResultGateFixture fixture = {0};
    SafetyResultGateCandidateState opened = {0};
    SafetyResultGateCandidateState exhausted = {0};
    SafetyResultGateCandidateState current_before = {0};
    SafetyRuntimeFaultHandoffCandidateDecision decision = {0};
    SafetyRuntimeFaultResultCloseCandidateAdvance advance = {0};
    SafetyRuntimeFaultResultCloseCandidateAdvance advance_before = {0};
    SafetyRuntimeFaultResultCloseCandidateAdvance tampered = {0};
    SafetyRuntimeFaultResultCloseCandidateCommit commit = {0};
    SafetyRuntimeFaultResultCloseCandidateCommit rejected_commit = {0};
    TestSafetyFaultResultCloseCommitOverlapArena overlap = {0};
    TestSafetyFaultResultCloseCommitOverlapArena overlap_before = {0};
    TestSafetyResultGate_PrepareFixture(&fixture);

    ;
    TestSafetyResultGate_MakeOpen(&fixture, &opened);
    decision = SafetyRuntimeFaultHandoffCandidate_RouteOwnerResult(
        (uint32_t)SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_RUNTIME_ERROR);
    (void)Cpu2Release_CaptureU64(486U, (uint64_t)(SafetyRuntimeFaultResultCloseCandidate_Apply(
                   decision,
                   &opened,
                   &advance)), (uint64_t)(SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED));
    current_before = opened;
    advance_before = advance;
    (void)memset(&commit, 0xA5, sizeof(commit));
    (void)Cpu2Release_CaptureU64(487U, (uint64_t)(SafetyRuntimeFaultResultCloseCandidate_Commit(
                   &opened,
                   &advance,
                   &commit)), (uint64_t)(SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_COMMITTED_TRIP_CLOSED));
    (void)Cpu2Release_CaptureI32(488U, (int32_t)(memcmp(&opened, &current_before, sizeof(opened))), (int32_t)(0));
    (void)Cpu2Release_CaptureI32(489U, (int32_t)(memcmp(&advance, &advance_before, sizeof(advance))), (int32_t)(0));
    (void)Cpu2Release_CaptureI32(490U, (int32_t)(memcmp(
                   &commit.next_gate,
                   &advance.next_gate,
                   sizeof(commit.next_gate))), (int32_t)(0));
    TestSafetyFaultResultClose_DecisionsMatch(
        commit.source_decision,
        decision);
    (void)Cpu2Release_CaptureU64(491U, (uint64_t)(commit.committed_obligations), (uint64_t)(UINT32_C(0x02)));
    (void)Cpu2Release_CaptureU64(492U, (uint64_t)(commit.pending_obligations), (uint64_t)(UINT32_C(0x0D)));
    (void)Cpu2Release_CaptureU64(493U, (uint64_t)(commit.reserved_zero), (uint64_t)(0U));

    (void)memset(&rejected_commit, 0xA5, sizeof(rejected_commit));
    (void)Cpu2Release_CaptureU64(494U, (uint64_t)(SafetyRuntimeFaultResultCloseCandidate_Commit(
                   &commit.next_gate,
                   &advance,
                   &rejected_commit)), (uint64_t)(SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_MISMATCH));
    (void)Cpu2Release_CaptureI32(495U, (int32_t)(memcmp(
                   &rejected_commit,
                   &g_test_fault_result_close_zero_commit,
                   sizeof(rejected_commit))), (int32_t)(0));

    tampered = advance;
    tampered.pending_obligations ^= UINT32_C(0x01);
    (void)memset(&rejected_commit, 0xA5, sizeof(rejected_commit));
    (void)Cpu2Release_CaptureU64(496U, (uint64_t)(SafetyRuntimeFaultResultCloseCandidate_Commit(
                   &opened,
                   &tampered,
                   &rejected_commit)), (uint64_t)(SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_MISMATCH));
    (void)Cpu2Release_CaptureI32(497U, (int32_t)(memcmp(
                   &rejected_commit,
                   &g_test_fault_result_close_zero_commit,
                   sizeof(rejected_commit))), (int32_t)(0));
    tampered = advance;
    tampered.source_gate.state_crc32c_inverse ^= UINT32_C(0x01);
    (void)memset(&rejected_commit, 0xA5, sizeof(rejected_commit));
    (void)Cpu2Release_CaptureU64(498U, (uint64_t)(SafetyRuntimeFaultResultCloseCandidate_Commit(
                   &opened,
                   &tampered,
                   &rejected_commit)), (uint64_t)(SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_MISMATCH));
    (void)Cpu2Release_CaptureI32(499U, (int32_t)(memcmp(
                   &rejected_commit,
                   &g_test_fault_result_close_zero_commit,
                   sizeof(rejected_commit))), (int32_t)(0));

    exhausted = opened;
    exhausted.gate_epoch = SAFETY_RESULT_GATE_CANDIDATE_GATE_EPOCH_MAX_NORMAL;
    TestSafetyResultGate_ResealState(&exhausted);
    (void)Cpu2Release_CaptureU64(500U, (uint64_t)(SafetyRuntimeFaultResultCloseCandidate_Apply(
                   decision,
                   &exhausted,
                   &advance)), (uint64_t)(SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TERMINAL_CLOSED));
    (void)Cpu2Release_CaptureU64(501U, (uint64_t)(SafetyRuntimeFaultResultCloseCandidate_Commit(
                   &exhausted,
                   &advance,
                   &commit)), (uint64_t)(SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_COMMITTED_TERMINAL_CLOSED));
    TestSafetyResultGate_IsTerminalClosed(&commit.next_gate);

    (void)memset(&rejected_commit, 0xA5, sizeof(rejected_commit));
    (void)Cpu2Release_CaptureU64(502U, (uint64_t)(SafetyRuntimeFaultResultCloseCandidate_Commit(
                   NULL,
                   &advance,
                   &rejected_commit)), (uint64_t)(SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Release_CaptureI32(503U, (int32_t)(memcmp(
                   &rejected_commit,
                   &g_test_fault_result_close_zero_commit,
                   sizeof(rejected_commit))), (int32_t)(0));
    (void)memset(&rejected_commit, 0xA5, sizeof(rejected_commit));
    (void)Cpu2Release_CaptureU64(504U, (uint64_t)(SafetyRuntimeFaultResultCloseCandidate_Commit(
                   &exhausted,
                   NULL,
                   &rejected_commit)), (uint64_t)(SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Release_CaptureI32(505U, (int32_t)(memcmp(
                   &rejected_commit,
                   &g_test_fault_result_close_zero_commit,
                   sizeof(rejected_commit))), (int32_t)(0));
    (void)Cpu2Release_CaptureU64(506U, (uint64_t)(SafetyRuntimeFaultResultCloseCandidate_Commit(
                   &exhausted,
                   &advance,
                   NULL)), (uint64_t)(SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT));

    overlap.advance = advance;
    overlap_before = overlap;
    (void)Cpu2Release_CaptureU64(507U, (uint64_t)(SafetyRuntimeFaultResultCloseCandidate_Commit(
                   &overlap.gate,
                   &overlap.advance,
                   &rejected_commit)), (uint64_t)(SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Release_CaptureI32(508U, (int32_t)(memcmp(&overlap, &overlap_before, sizeof(overlap))), (int32_t)(0));
    overlap.gate = exhausted;
    overlap_before = overlap;
    (void)Cpu2Release_CaptureU64(509U, (uint64_t)(SafetyRuntimeFaultResultCloseCandidate_Commit(
                   &overlap.gate,
                   &advance,
                   &overlap.commit)), (uint64_t)(SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Release_CaptureI32(510U, (int32_t)(memcmp(&overlap, &overlap_before, sizeof(overlap))), (int32_t)(0));
    overlap.advance = advance;
    overlap_before = overlap;
    (void)Cpu2Release_CaptureU64(511U, (uint64_t)(SafetyRuntimeFaultResultCloseCandidate_Commit(
                   &exhausted,
                   &overlap.advance,
                   &overlap.commit)), (uint64_t)(SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Release_CaptureI32(512U, (int32_t)(memcmp(&overlap, &overlap_before, sizeof(overlap))), (int32_t)(0));
    return;
}
static void TestSafetyFaultResultClose_ArgumentsAndOverlap(void)
{
    TestSafetyResultGateFixture fixture = {0};
    SafetyResultGateCandidateState opened = {0};
    SafetyResultGateCandidateState opened_before = {0};
    SafetyRuntimeFaultHandoffCandidateDecision decision = {0};
    SafetyRuntimeFaultResultCloseCandidateAdvance advance = {0};
    TestSafetyFaultResultCloseOverlapArena arena = {0};
    TestSafetyFaultResultCloseOverlapArena arena_before = {0};
    TestSafetyFaultResultCloseAdjacentArena adjacent = {0};
    TestSafetyFaultResultCloseReverseAdjacentArena reverse_adjacent = {0};
    TestSafetyResultGate_PrepareFixture(&fixture);

    ;
    TestSafetyResultGate_MakeOpen(&fixture, &opened);
    decision = SafetyRuntimeFaultHandoffCandidate_RouteCompletionResult(
        (uint32_t)
            SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_STATE_INVALID);

    (void)memset(&advance, 0xA5, sizeof(advance));
    (void)Cpu2Release_CaptureU64(513U, (uint64_t)(SafetyRuntimeFaultResultCloseCandidate_Apply(
                   decision,
                   NULL,
                   &advance)), (uint64_t)(SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Release_CaptureI32(514U, (int32_t)(memcmp(
                   &advance,
                   &g_test_fault_result_close_zero_advance,
                   sizeof(advance))), (int32_t)(0));
    opened_before = opened;
    (void)Cpu2Release_CaptureU64(515U, (uint64_t)(SafetyRuntimeFaultResultCloseCandidate_Apply(
                   decision,
                   &opened,
                   NULL)), (uint64_t)(SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Release_CaptureI32(516U, (int32_t)(memcmp(&opened, &opened_before, sizeof(opened))), (int32_t)(0));
    (void)Cpu2Release_CaptureU64(517U, (uint64_t)(SafetyRuntimeFaultResultCloseCandidate_Apply(
                   decision,
                   NULL,
                   NULL)), (uint64_t)(SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT));

    (void)memset(&arena, 0xA5, sizeof(arena));
    (void)memcpy(&arena.gate, &opened, sizeof(opened));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    (void)Cpu2Release_CaptureU64(518U, (uint64_t)(SafetyRuntimeFaultResultCloseCandidate_Apply(
                   decision,
                   &arena.gate,
                   &arena.advance)), (uint64_t)(SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Release_CaptureI32(519U, (int32_t)(memcmp(&arena, &arena_before, sizeof(arena))), (int32_t)(0));

    (void)memset(&arena, 0x5A, sizeof(arena));
    (void)memcpy(&arena.gate, &opened, sizeof(opened));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    (void)Cpu2Release_CaptureU64(520U, (uint64_t)(SafetyRuntimeFaultResultCloseCandidate_Apply(
                   decision,
                   &arena.gate,
                   &arena.shifted_advance.value)), (uint64_t)(SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Release_CaptureI32(521U, (int32_t)(memcmp(&arena, &arena_before, sizeof(arena))), (int32_t)(0));

    (void)memset(&arena, 0x3C, sizeof(arena));
    (void)memcpy(&arena.shifted_gate.value, &opened, sizeof(opened));
    (void)memcpy(&arena_before, &arena, sizeof(arena));
    (void)Cpu2Release_CaptureU64(522U, (uint64_t)(SafetyRuntimeFaultResultCloseCandidate_Apply(
                   decision,
                   &arena.shifted_gate.value,
                   &arena.advance)), (uint64_t)(SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_INVALID_ARGUMENT));
    (void)Cpu2Release_CaptureI32(523U, (int32_t)(memcmp(&arena, &arena_before, sizeof(arena))), (int32_t)(0));

    adjacent.gate = opened;
    TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &adjacent.gate,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &adjacent.advance);
    reverse_adjacent.gate = opened;
    TestSafetyFaultResultClose_ApplyAndCheck(
                   decision,
                   &reverse_adjacent.gate,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF,
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED,
                   SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED,
                   &reverse_adjacent.advance);
    return;
}
static void TestSafetyResultGate_IsZero(const void *object, size_t object_size)
{
    Cpu2Release_CaptureBytes(0U, object, object_size);
}
static void TestSafetyFaultResultClose_ObserveDecisionsNotAllEqual(
    SafetyRuntimeFaultHandoffCandidateDecision first,
    SafetyRuntimeFaultHandoffCandidateDecision second)
{
(void)Cpu2Release_CaptureU64(51U, (uint64_t)(first.route), (uint64_t)(second.route));
(void)Cpu2Release_CaptureU64(52U, (uint64_t)(first.domain), (uint64_t)(second.domain));
(void)Cpu2Release_CaptureU64(53U, (uint64_t)(first.raw_result), (uint64_t)(second.raw_result));
(void)Cpu2Release_CaptureU64(54U, (uint64_t)(first.failure_class), (uint64_t)(second.failure_class));
(void)Cpu2Release_CaptureU64(55U, (uint64_t)(first.required_obligations), (uint64_t)(second.required_obligations));
}
static void TestSafetyResultGate_IndependentGolden(void)
{
    SafetyResultGateCandidateContext context = {UINT64_C(0x1122334455667788), UINT64_C(8), 3U, 7U, 0x89ABCDEFUL};
    SafetyResultGateCandidateState state = {0};
(void)Cpu2Release_CaptureU64(524U, (uint64_t)(SafetyResultGateCandidate_Init(&state)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
(void)Cpu2Release_CaptureU64(525U, (uint64_t)(SafetyResultGateCandidate_CloseForContext(&state, &context, &state)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK));
(void)Cpu2Release_CaptureU64(526U, (uint64_t)(state.state_crc32c), (uint64_t)(0U));
(void)Cpu2Release_CaptureU64(527U, (uint64_t)(state.state_crc32c_inverse), (uint64_t)(0U));
(void)Cpu2Release_CaptureU64(528U, (uint64_t)(SafetyResultGateCandidate_CloseFromTrip(&state, &state)), (uint64_t)(SAFETY_RESULT_GATE_CANDIDATE_RESULT_TRIP_CLOSED));
(void)Cpu2Release_CaptureU64(529U, (uint64_t)(state.state_crc32c), (uint64_t)(0U));
(void)Cpu2Release_CaptureU64(530U, (uint64_t)(state.state_crc32c_inverse), (uint64_t)(0U));
    return;
}
Cpu2ReleaseObservation Cpu2Release_Case_001(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyResultGate_InitialState();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_002(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyResultGate_ContextClose();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_003(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyResultGate_CompareAndOpen();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_004(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyResultGate_ClosedEpochReplay();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_005(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyResultGate_PendingUpdate();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_006(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyResultGate_FullInputPendingBinding();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_007(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyResultGate_ReaderDoubleObservation();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_008(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyResultGate_StateCorruption();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_009(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyResultGate_InPlaceTransitions();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_010(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyResultGate_InvalidArgumentsAndOutput();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_011(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyResultGate_TripAndTerminal();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_012(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyResultGate_OpenRejections();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_013(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyResultGate_SequenceAndDeadline();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_014(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyResultGate_PendingRejections();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_015(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFaultResultClose_CanonicalHandoffs();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_016(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFaultResultClose_DecisionRejections();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_017(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFaultResultClose_GateOutcomes();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_018(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFaultResultClose_CommitBinding();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_019(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyFaultResultClose_ArgumentsAndOverlap();
    return observed;
}
Cpu2ReleaseObservation Cpu2Release_Case_020(void)
{
    (void)memset(&observed, 0, sizeof(observed));
    TestSafetyResultGate_IndependentGolden();
    return observed;
}
