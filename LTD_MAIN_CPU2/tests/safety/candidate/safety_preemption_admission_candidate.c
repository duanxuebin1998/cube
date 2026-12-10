/*
 * 模块职责：实现普通运行态切入安全测量前的受控抢占准入纯值候选。
 * 数据边界：只推进固定宽度状态与回执，不执行普通停止、持久化、UART 或运动副作用。
 * 权限边界：全部回执均为 host-only 值模型，不是产品 authority、permit 或物理证据。
 */
#include "safety_preemption_admission_candidate.h"
#include "../../../Services/Safety/Internal/Core/safety_value_helpers_internal.h"

#include "Core/sensor_safe_crc32c.h"

#include <stddef.h>
#include <string.h>

#define SAFETY_PREEMPTION_ADMISSION_CANDIDATE_STATE_CRC_BYTE_COUNT 60UL
#define SAFETY_PREEMPTION_ADMISSION_CANDIDATE_CONTEXT_CRC_BYTE_COUNT 36UL
#define SAFETY_PREEMPTION_ADMISSION_CANDIDATE_CLAIM_CRC_BYTE_COUNT 24UL
#define SAFETY_PREEMPTION_ADMISSION_CANDIDATE_INTENT_CRC_BYTE_COUNT 28UL
#define SAFETY_PREEMPTION_ADMISSION_CANDIDATE_HANDOFF_CRC_BYTE_COUNT 52UL

_Static_assert(sizeof(SafetyPreemptionAdmissionCandidateState) ==
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_STATE_SIZE,
               "preemption admission state layout changed");
_Static_assert(sizeof(SafetyPreemptionAdmissionCandidateContextReceipt) ==
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_CONTEXT_RECEIPT_SIZE,
               "preemption context receipt layout changed");
_Static_assert(sizeof(SafetyPreemptionAdmissionCandidateClaimReceipt) ==
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_CLAIM_RECEIPT_SIZE,
               "preemption claim receipt layout changed");
_Static_assert(sizeof(SafetyPreemptionAdmissionCandidateIntentReceipt) ==
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_INTENT_RECEIPT_SIZE,
               "preemption intent receipt layout changed");
_Static_assert(sizeof(SafetyPreemptionAdmissionCandidateHandoffReceipt) ==
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_HANDOFF_RECEIPT_SIZE,
               "preemption handoff receipt layout changed");
_Static_assert(offsetof(SafetyPreemptionAdmissionCandidateState,
                        context_generation) == 16UL,
               "preemption state payload offset changed");
_Static_assert(offsetof(SafetyPreemptionAdmissionCandidateState,
                        old_measurement_resume_allowed) == 60UL,
               "preemption state tail offset changed");
_Static_assert(SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_FAULT_LOCKED == 4,
               "preemption phase encoding changed");
_Static_assert(SAFETY_PREEMPTION_ADMISSION_CANDIDATE_INTENT_UNKNOWN == 2,
               "preemption intent encoding changed");
_Static_assert(SAFETY_PREEMPTION_ADMISSION_CANDIDATE_HANDOFF_UNCERTAIN == 4,
               "preemption handoff encoding changed");

/* 判断固定宽度逻辑字段是否为规范布尔值。 */
static bool SafetyPreemptionAdmissionCandidate_IsBoolean(uint32_t value)
{
    return value <= 1U;
}

/* 用固定上界地址枚举判断两个非空对象是否重叠，不读取对象内容。 */
static bool SafetyPreemptionAdmissionCandidate_ObjectsOverlap(
    const unsigned char *left_bytes,
    size_t left_size,
    const unsigned char *right_bytes,
    size_t right_size)
{
    size_t left_index;
    size_t right_index;

    if ((left_bytes == NULL) || (right_bytes == NULL)) {
        return false;
    }
    for (left_index = 0U; left_index < left_size; left_index++) {
        for (right_index = 0U; right_index < right_size; right_index++) {
            if (&left_bytes[left_index] == &right_bytes[right_index]) {
                return true;
            }
        }
    }
    return false;
}

/* 按 SPA1 域和逻辑字段顺序计算状态 CRC32C。 */
static uint32_t SafetyPreemptionAdmissionCandidate_CalculateStateCrcValue(
    const SafetyPreemptionAdmissionCandidateState *state)
{
    uint8_t bytes[SAFETY_PREEMPTION_ADMISSION_CANDIDATE_STATE_CRC_BYTE_COUNT];
    size_t offset = 0U;

    bytes[offset++] = (uint8_t)'S';
    bytes[offset++] = (uint8_t)'P';
    bytes[offset++] = (uint8_t)'A';
    bytes[offset++] = (uint8_t)'1';
    SafetyValue_AppendU32Le(
        bytes, &offset, state->schema_version);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->struct_size);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->context_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->operation_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->ordinary_owner_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->last_finalized_write_sequence);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->request_digest);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->phase);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->ordinary_admission_open);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->ordinary_active);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->ordinary_pending);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->preempt_intent_committed);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->externally_accepted);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->old_measurement_resume_allowed);

    return SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
}

/* 按 SPC1 域计算普通上下文回执 CRC32C。 */
static uint32_t SafetyPreemptionAdmissionCandidate_CalculateContextCrcValue(
    const SafetyPreemptionAdmissionCandidateContextReceipt *receipt)
{
    uint8_t bytes[SAFETY_PREEMPTION_ADMISSION_CANDIDATE_CONTEXT_CRC_BYTE_COUNT];
    size_t offset = 0U;

    bytes[offset++] = (uint8_t)'S';
    bytes[offset++] = (uint8_t)'P';
    bytes[offset++] = (uint8_t)'C';
    bytes[offset++] = (uint8_t)'1';
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->schema_version);
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->struct_size);
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->context_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->ordinary_owner_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->last_finalized_write_sequence);
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->ordinary_active);
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->ordinary_pending);
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->ordinary_admission_open);

    return SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
}

/* 按 SPL1 域计算 claim 回执 CRC32C。 */
static uint32_t SafetyPreemptionAdmissionCandidate_CalculateClaimCrcValue(
    const SafetyPreemptionAdmissionCandidateClaimReceipt *receipt)
{
    uint8_t bytes[SAFETY_PREEMPTION_ADMISSION_CANDIDATE_CLAIM_CRC_BYTE_COUNT];
    size_t offset = 0U;

    bytes[offset++] = (uint8_t)'S';
    bytes[offset++] = (uint8_t)'P';
    bytes[offset++] = (uint8_t)'L';
    bytes[offset++] = (uint8_t)'1';
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->schema_version);
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->struct_size);
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->context_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->operation_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->request_digest);

    return SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
}

/* 按 SPI1 域计算持久意图回执 CRC32C。 */
static uint32_t SafetyPreemptionAdmissionCandidate_CalculateIntentCrcValue(
    const SafetyPreemptionAdmissionCandidateIntentReceipt *receipt)
{
    uint8_t bytes[SAFETY_PREEMPTION_ADMISSION_CANDIDATE_INTENT_CRC_BYTE_COUNT];
    size_t offset = 0U;

    bytes[offset++] = (uint8_t)'S';
    bytes[offset++] = (uint8_t)'P';
    bytes[offset++] = (uint8_t)'I';
    bytes[offset++] = (uint8_t)'1';
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->schema_version);
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->struct_size);
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->context_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->operation_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->request_digest);
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->outcome);

    return SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
}

/* 按 SPH1 域计算停止交接回执 CRC32C。 */
static uint32_t SafetyPreemptionAdmissionCandidate_CalculateHandoffCrcValue(
    const SafetyPreemptionAdmissionCandidateHandoffReceipt *receipt)
{
    uint8_t bytes[SAFETY_PREEMPTION_ADMISSION_CANDIDATE_HANDOFF_CRC_BYTE_COUNT];
    size_t offset = 0U;

    bytes[offset++] = (uint8_t)'S';
    bytes[offset++] = (uint8_t)'P';
    bytes[offset++] = (uint8_t)'H';
    bytes[offset++] = (uint8_t)'1';
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->schema_version);
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->struct_size);
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->context_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->operation_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->request_digest);
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->outcome);
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->tagged_terminal);
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->physically_stopped);
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->no_pending_command);
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->no_deferred_command);
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->no_open_write_permit);
    SafetyValue_AppendU32Le(
        bytes, &offset, receipt->resources_transferable);

    return SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
}

/* 更新状态对象的完整性字段。 */
static void SafetyPreemptionAdmissionCandidate_SealState(
    SafetyPreemptionAdmissionCandidateState *state)
{
    state->state_crc32c =
        SafetyPreemptionAdmissionCandidate_CalculateStateCrcValue(state);
    state->state_crc32c_inverse = ~state->state_crc32c;
}

/* 更新普通上下文回执的完整性字段。 */
static void SafetyPreemptionAdmissionCandidate_SealContextReceipt(
    SafetyPreemptionAdmissionCandidateContextReceipt *receipt)
{
    receipt->receipt_crc32c =
        SafetyPreemptionAdmissionCandidate_CalculateContextCrcValue(receipt);
    receipt->receipt_crc32c_inverse = ~receipt->receipt_crc32c;
}

/* 更新 claim 回执的完整性字段。 */
static void SafetyPreemptionAdmissionCandidate_SealClaimReceipt(
    SafetyPreemptionAdmissionCandidateClaimReceipt *receipt)
{
    receipt->receipt_crc32c =
        SafetyPreemptionAdmissionCandidate_CalculateClaimCrcValue(receipt);
    receipt->receipt_crc32c_inverse = ~receipt->receipt_crc32c;
}

/* 更新持久意图回执的完整性字段。 */
static void SafetyPreemptionAdmissionCandidate_SealIntentReceipt(
    SafetyPreemptionAdmissionCandidateIntentReceipt *receipt)
{
    receipt->receipt_crc32c =
        SafetyPreemptionAdmissionCandidate_CalculateIntentCrcValue(receipt);
    receipt->receipt_crc32c_inverse = ~receipt->receipt_crc32c;
}

/* 更新停止交接回执的完整性字段。 */
static void SafetyPreemptionAdmissionCandidate_SealHandoffReceipt(
    SafetyPreemptionAdmissionCandidateHandoffReceipt *receipt)
{
    receipt->receipt_crc32c =
        SafetyPreemptionAdmissionCandidate_CalculateHandoffCrcValue(receipt);
    receipt->receipt_crc32c_inverse = ~receipt->receipt_crc32c;
}

/* 复核 ordinary-owned 上下文回执的布局、布尔值和 CRC。 */
static bool SafetyPreemptionAdmissionCandidate_ContextReceiptIsValid(
    const SafetyPreemptionAdmissionCandidateContextReceipt *receipt)
{
    uint32_t calculated_crc;

    if ((receipt == NULL) ||
        (receipt->schema_version !=
         SAFETY_PREEMPTION_ADMISSION_CANDIDATE_SCHEMA_VERSION) ||
        (receipt->struct_size !=
         SAFETY_PREEMPTION_ADMISSION_CANDIDATE_CONTEXT_RECEIPT_SIZE) ||
        (receipt->context_generation == 0U) ||
        (receipt->ordinary_owner_generation == 0U) ||
        (receipt->last_finalized_write_sequence == 0U) ||
        (!SafetyPreemptionAdmissionCandidate_IsBoolean(
            receipt->ordinary_active)) ||
        (!SafetyPreemptionAdmissionCandidate_IsBoolean(
            receipt->ordinary_pending)) ||
        (!SafetyPreemptionAdmissionCandidate_IsBoolean(
            receipt->ordinary_admission_open)) ||
        ((receipt->ordinary_active == 0U) &&
         (receipt->ordinary_pending == 0U)) ||
        (receipt->ordinary_admission_open == 0U) ||
        ((receipt->receipt_crc32c ^ receipt->receipt_crc32c_inverse) !=
         UINT32_MAX)) {
        return false;
    }

    calculated_crc =
        SafetyPreemptionAdmissionCandidate_CalculateContextCrcValue(receipt);
    return calculated_crc == receipt->receipt_crc32c;
}

/* 复核 claim 回执的布局、绑定字段和 CRC。 */
static bool SafetyPreemptionAdmissionCandidate_ClaimReceiptIsValid(
    const SafetyPreemptionAdmissionCandidateClaimReceipt *receipt)
{
    uint32_t calculated_crc;

    if ((receipt == NULL) ||
        (receipt->schema_version !=
         SAFETY_PREEMPTION_ADMISSION_CANDIDATE_SCHEMA_VERSION) ||
        (receipt->struct_size !=
         SAFETY_PREEMPTION_ADMISSION_CANDIDATE_CLAIM_RECEIPT_SIZE) ||
        (receipt->context_generation == 0U) ||
        (receipt->operation_generation == 0U) ||
        (receipt->request_digest == 0U) ||
        ((receipt->receipt_crc32c ^ receipt->receipt_crc32c_inverse) !=
         UINT32_MAX)) {
        return false;
    }

    calculated_crc =
        SafetyPreemptionAdmissionCandidate_CalculateClaimCrcValue(receipt);
    return calculated_crc == receipt->receipt_crc32c;
}

/* 复核持久意图回执的布局和 CRC，枚举在消费时按失败关闭处理。 */
static bool SafetyPreemptionAdmissionCandidate_IntentReceiptIsValid(
    const SafetyPreemptionAdmissionCandidateIntentReceipt *receipt)
{
    uint32_t calculated_crc;

    if ((receipt == NULL) ||
        (receipt->schema_version !=
         SAFETY_PREEMPTION_ADMISSION_CANDIDATE_SCHEMA_VERSION) ||
        (receipt->struct_size !=
         SAFETY_PREEMPTION_ADMISSION_CANDIDATE_INTENT_RECEIPT_SIZE) ||
        (receipt->context_generation == 0U) ||
        (receipt->operation_generation == 0U) ||
        (receipt->request_digest == 0U) ||
        ((receipt->receipt_crc32c ^ receipt->receipt_crc32c_inverse) !=
         UINT32_MAX)) {
        return false;
    }

    calculated_crc =
        SafetyPreemptionAdmissionCandidate_CalculateIntentCrcValue(receipt);
    return calculated_crc == receipt->receipt_crc32c;
}

/* 复核停止交接回执的布局、布尔值和 CRC，枚举在消费时处理。 */
static bool SafetyPreemptionAdmissionCandidate_HandoffReceiptIsValid(
    const SafetyPreemptionAdmissionCandidateHandoffReceipt *receipt)
{
    uint32_t calculated_crc;

    if ((receipt == NULL) ||
        (receipt->schema_version !=
         SAFETY_PREEMPTION_ADMISSION_CANDIDATE_SCHEMA_VERSION) ||
        (receipt->struct_size !=
         SAFETY_PREEMPTION_ADMISSION_CANDIDATE_HANDOFF_RECEIPT_SIZE) ||
        (receipt->context_generation == 0U) ||
        (receipt->operation_generation == 0U) ||
        (receipt->request_digest == 0U) ||
        (!SafetyPreemptionAdmissionCandidate_IsBoolean(
            receipt->tagged_terminal)) ||
        (!SafetyPreemptionAdmissionCandidate_IsBoolean(
            receipt->physically_stopped)) ||
        (!SafetyPreemptionAdmissionCandidate_IsBoolean(
            receipt->no_pending_command)) ||
        (!SafetyPreemptionAdmissionCandidate_IsBoolean(
            receipt->no_deferred_command)) ||
        (!SafetyPreemptionAdmissionCandidate_IsBoolean(
            receipt->no_open_write_permit)) ||
        (!SafetyPreemptionAdmissionCandidate_IsBoolean(
            receipt->resources_transferable)) ||
        ((receipt->receipt_crc32c ^ receipt->receipt_crc32c_inverse) !=
         UINT32_MAX)) {
        return false;
    }

    calculated_crc =
        SafetyPreemptionAdmissionCandidate_CalculateHandoffCrcValue(receipt);
    return calculated_crc == receipt->receipt_crc32c;
}

/* 判断 claim 是否精确绑定当前候选操作。 */
static bool SafetyPreemptionAdmissionCandidate_ClaimMatchesState(
    const SafetyPreemptionAdmissionCandidateState *state,
    const SafetyPreemptionAdmissionCandidateClaimReceipt *receipt)
{
    return (receipt->context_generation == state->context_generation) &&
           (receipt->operation_generation == state->operation_generation) &&
           (receipt->request_digest == state->request_digest);
}

/* 判断后续回执是否精确绑定同一 claim。 */
static bool SafetyPreemptionAdmissionCandidate_ReceiptMatchesClaim(
    uint32_t context_generation,
    uint32_t operation_generation,
    uint32_t request_digest,
    const SafetyPreemptionAdmissionCandidateClaimReceipt *claim_receipt)
{
    return (context_generation == claim_receipt->context_generation) &&
           (operation_generation == claim_receipt->operation_generation) &&
           (request_digest == claim_receipt->request_digest);
}

/* 把当前操作单调收容到故障锁定态。 */
static void SafetyPreemptionAdmissionCandidate_LockFault(
    SafetyPreemptionAdmissionCandidateState *state)
{
    state->phase =
        (uint32_t)SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_FAULT_LOCKED;
    state->ordinary_admission_open = 0U;
    state->old_measurement_resume_allowed = 0U;
    SafetyPreemptionAdmissionCandidate_SealState(state);
}

bool SafetyPreemptionAdmissionCandidate_IsValid(
    const SafetyPreemptionAdmissionCandidateState *state)
{
    uint32_t calculated_crc;

    if ((state == NULL) ||
        (state->schema_version !=
         SAFETY_PREEMPTION_ADMISSION_CANDIDATE_SCHEMA_VERSION) ||
        (state->struct_size !=
         SAFETY_PREEMPTION_ADMISSION_CANDIDATE_STATE_SIZE) ||
        (state->context_generation == 0U) ||
        (state->ordinary_owner_generation == 0U) ||
        (state->last_finalized_write_sequence == 0U) ||
        (state->phase >
         (uint32_t)
             SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_FAULT_LOCKED) ||
        (!SafetyPreemptionAdmissionCandidate_IsBoolean(
            state->ordinary_admission_open)) ||
        (!SafetyPreemptionAdmissionCandidate_IsBoolean(
            state->ordinary_active)) ||
        (!SafetyPreemptionAdmissionCandidate_IsBoolean(
            state->ordinary_pending)) ||
        (!SafetyPreemptionAdmissionCandidate_IsBoolean(
            state->preempt_intent_committed)) ||
        (!SafetyPreemptionAdmissionCandidate_IsBoolean(
            state->externally_accepted)) ||
        (!SafetyPreemptionAdmissionCandidate_IsBoolean(
            state->old_measurement_resume_allowed)) ||
        ((state->state_crc32c ^ state->state_crc32c_inverse) != UINT32_MAX)) {
        return false;
    }

    if (state->phase ==
        (uint32_t)
            SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_ORDINARY_OWNED) {
        if ((state->operation_generation != 0U) ||
            (state->request_digest != 0U) ||
            (state->ordinary_admission_open != 1U) ||
            ((state->ordinary_active == 0U) &&
             (state->ordinary_pending == 0U)) ||
            (state->preempt_intent_committed != 0U) ||
            (state->externally_accepted != 0U) ||
            (state->old_measurement_resume_allowed != 1U)) {
            return false;
        }
    } else if (state->phase ==
               (uint32_t)
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_CLAIMED) {
        if ((state->operation_generation == 0U) ||
            (state->request_digest == 0U) ||
            (state->ordinary_admission_open != 0U) ||
            ((state->ordinary_active == 0U) &&
             (state->ordinary_pending == 0U)) ||
            (state->preempt_intent_committed != 0U) ||
            (state->externally_accepted != 0U) ||
            (state->old_measurement_resume_allowed != 1U)) {
            return false;
        }
    } else if (state->phase ==
               (uint32_t)
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_PREEMPTING) {
        if ((state->operation_generation == 0U) ||
            (state->request_digest == 0U) ||
            (state->ordinary_admission_open != 0U) ||
            ((state->ordinary_active == 0U) &&
             (state->ordinary_pending == 0U)) ||
            (state->preempt_intent_committed != 1U) ||
            (state->externally_accepted != 1U) ||
            (state->old_measurement_resume_allowed != 0U)) {
            return false;
        }
    } else if (state->phase ==
               (uint32_t)
                   SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_ENTRY_READY) {
        if ((state->operation_generation == 0U) ||
            (state->request_digest == 0U) ||
            (state->ordinary_admission_open != 0U) ||
            (state->ordinary_active != 0U) ||
            (state->ordinary_pending != 0U) ||
            (state->preempt_intent_committed != 1U) ||
            (state->externally_accepted != 1U) ||
            (state->old_measurement_resume_allowed != 0U)) {
            return false;
        }
    } else {
        if ((state->operation_generation == 0U) ||
            (state->request_digest == 0U) ||
            (state->ordinary_admission_open != 0U) ||
            (state->old_measurement_resume_allowed != 0U) ||
            (state->preempt_intent_committed != state->externally_accepted)) {
            return false;
        }
    }

    calculated_crc =
        SafetyPreemptionAdmissionCandidate_CalculateStateCrcValue(state);
    return calculated_crc == state->state_crc32c;
}

SafetyPreemptionAdmissionCandidateResult SafetyPreemptionAdmissionCandidate_Init(
    uint32_t context_generation,
    uint32_t ordinary_owner_generation,
    uint32_t last_finalized_write_sequence,
    bool ordinary_active,
    bool ordinary_pending,
    SafetyPreemptionAdmissionCandidateState *state)
{
    if (state == NULL) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memset(state, 0, sizeof(*state));
    if ((context_generation == 0U) ||
        (ordinary_owner_generation == 0U) ||
        (last_finalized_write_sequence == 0U) ||
        ((!ordinary_active) && (!ordinary_pending))) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    state->schema_version =
        SAFETY_PREEMPTION_ADMISSION_CANDIDATE_SCHEMA_VERSION;
    state->struct_size = SAFETY_PREEMPTION_ADMISSION_CANDIDATE_STATE_SIZE;
    state->context_generation = context_generation;
    state->ordinary_owner_generation = ordinary_owner_generation;
    state->last_finalized_write_sequence = last_finalized_write_sequence;
    state->phase =
        (uint32_t)
            SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_ORDINARY_OWNED;
    state->ordinary_admission_open = 1U;
    state->ordinary_active = ordinary_active ? 1U : 0U;
    state->ordinary_pending = ordinary_pending ? 1U : 0U;
    state->old_measurement_resume_allowed = 1U;
    SafetyPreemptionAdmissionCandidate_SealState(state);
    return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK;
}

SafetyPreemptionAdmissionCandidateResult
SafetyPreemptionAdmissionCandidate_CaptureContext(
    const SafetyPreemptionAdmissionCandidateState *state,
    SafetyPreemptionAdmissionCandidateContextReceipt *receipt)
{
    if (receipt == NULL) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (SafetyPreemptionAdmissionCandidate_ObjectsOverlap(
            (const unsigned char *)state,
            sizeof(*state),
            (const unsigned char *)receipt,
            sizeof(*receipt))) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memset(receipt, 0, sizeof(*receipt));
    if (!SafetyPreemptionAdmissionCandidate_IsValid(state)) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_STATE_INVALID;
    }
    if (state->phase !=
        (uint32_t)
            SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_ORDINARY_OWNED) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_BUSY;
    }

    receipt->schema_version =
        SAFETY_PREEMPTION_ADMISSION_CANDIDATE_SCHEMA_VERSION;
    receipt->struct_size =
        SAFETY_PREEMPTION_ADMISSION_CANDIDATE_CONTEXT_RECEIPT_SIZE;
    receipt->context_generation = state->context_generation;
    receipt->ordinary_owner_generation = state->ordinary_owner_generation;
    receipt->last_finalized_write_sequence =
        state->last_finalized_write_sequence;
    receipt->ordinary_active = state->ordinary_active;
    receipt->ordinary_pending = state->ordinary_pending;
    receipt->ordinary_admission_open = state->ordinary_admission_open;
    SafetyPreemptionAdmissionCandidate_SealContextReceipt(receipt);
    return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK;
}

SafetyPreemptionAdmissionCandidateResult SafetyPreemptionAdmissionCandidate_Claim(
    SafetyPreemptionAdmissionCandidateState *state,
    const SafetyPreemptionAdmissionCandidateContextReceipt *context_receipt,
    uint32_t operation_generation,
    uint32_t request_digest,
    SafetyPreemptionAdmissionCandidateClaimReceipt *claim_receipt)
{
    SafetyPreemptionAdmissionCandidateState candidate;

    if (claim_receipt == NULL) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (SafetyPreemptionAdmissionCandidate_ObjectsOverlap(
            (const unsigned char *)state,
            sizeof(*state),
            (const unsigned char *)context_receipt,
            sizeof(*context_receipt)) ||
        SafetyPreemptionAdmissionCandidate_ObjectsOverlap(
            (const unsigned char *)state,
            sizeof(*state),
            (const unsigned char *)claim_receipt,
            sizeof(*claim_receipt)) ||
        SafetyPreemptionAdmissionCandidate_ObjectsOverlap(
            (const unsigned char *)context_receipt,
            sizeof(*context_receipt),
            (const unsigned char *)claim_receipt,
            sizeof(*claim_receipt))) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    (void)memset(claim_receipt, 0, sizeof(*claim_receipt));
    if (!SafetyPreemptionAdmissionCandidate_IsValid(state)) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_STATE_INVALID;
    }
    if (!SafetyPreemptionAdmissionCandidate_ContextReceiptIsValid(
            context_receipt)) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_RECEIPT_INVALID;
    }
    if (state->phase !=
        (uint32_t)
            SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_ORDINARY_OWNED) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_BUSY;
    }
    if ((state->context_generation != context_receipt->context_generation) ||
        (state->ordinary_owner_generation !=
         context_receipt->ordinary_owner_generation) ||
        (state->last_finalized_write_sequence !=
         context_receipt->last_finalized_write_sequence) ||
        (state->ordinary_active != context_receipt->ordinary_active) ||
        (state->ordinary_pending != context_receipt->ordinary_pending) ||
        (state->ordinary_admission_open !=
         context_receipt->ordinary_admission_open)) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_STALE_CONTEXT;
    }
    if ((operation_generation == 0U) || (request_digest == 0U)) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    candidate = *state;
    candidate.operation_generation = operation_generation;
    candidate.request_digest = request_digest;
    candidate.phase =
        (uint32_t)SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_CLAIMED;
    candidate.ordinary_admission_open = 0U;
    SafetyPreemptionAdmissionCandidate_SealState(&candidate);

    claim_receipt->schema_version =
        SAFETY_PREEMPTION_ADMISSION_CANDIDATE_SCHEMA_VERSION;
    claim_receipt->struct_size =
        SAFETY_PREEMPTION_ADMISSION_CANDIDATE_CLAIM_RECEIPT_SIZE;
    claim_receipt->context_generation = candidate.context_generation;
    claim_receipt->operation_generation = candidate.operation_generation;
    claim_receipt->request_digest = candidate.request_digest;
    SafetyPreemptionAdmissionCandidate_SealClaimReceipt(claim_receipt);
    *state = candidate;
    return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK;
}

SafetyPreemptionAdmissionCandidateResult
SafetyPreemptionAdmissionCandidate_BuildIntentReceipt(
    const SafetyPreemptionAdmissionCandidateClaimReceipt *claim_receipt,
    SafetyPreemptionAdmissionCandidateIntentOutcome outcome,
    SafetyPreemptionAdmissionCandidateIntentReceipt *intent_receipt)
{
    if (intent_receipt == NULL) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (SafetyPreemptionAdmissionCandidate_ObjectsOverlap(
            (const unsigned char *)claim_receipt,
            sizeof(*claim_receipt),
            (const unsigned char *)intent_receipt,
            sizeof(*intent_receipt))) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    (void)memset(intent_receipt, 0, sizeof(*intent_receipt));
    if (!SafetyPreemptionAdmissionCandidate_ClaimReceiptIsValid(
            claim_receipt)) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_RECEIPT_INVALID;
    }
    if ((outcome !=
         SAFETY_PREEMPTION_ADMISSION_CANDIDATE_INTENT_COMMITTED) &&
        (outcome !=
         SAFETY_PREEMPTION_ADMISSION_CANDIDATE_INTENT_DEFINITELY_NOT_COMMITTED) &&
        (outcome != SAFETY_PREEMPTION_ADMISSION_CANDIDATE_INTENT_UNKNOWN)) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    intent_receipt->schema_version =
        SAFETY_PREEMPTION_ADMISSION_CANDIDATE_SCHEMA_VERSION;
    intent_receipt->struct_size =
        SAFETY_PREEMPTION_ADMISSION_CANDIDATE_INTENT_RECEIPT_SIZE;
    intent_receipt->context_generation = claim_receipt->context_generation;
    intent_receipt->operation_generation = claim_receipt->operation_generation;
    intent_receipt->request_digest = claim_receipt->request_digest;
    intent_receipt->outcome = (uint32_t)outcome;
    SafetyPreemptionAdmissionCandidate_SealIntentReceipt(intent_receipt);
    return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK;
}

SafetyPreemptionAdmissionCandidateResult
SafetyPreemptionAdmissionCandidate_ResolveIntent(
    SafetyPreemptionAdmissionCandidateState *state,
    const SafetyPreemptionAdmissionCandidateClaimReceipt *claim_receipt,
    const SafetyPreemptionAdmissionCandidateIntentReceipt *intent_receipt)
{
    SafetyPreemptionAdmissionCandidateState candidate;

    if ((state == NULL) || (claim_receipt == NULL) ||
        (intent_receipt == NULL)) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (SafetyPreemptionAdmissionCandidate_ObjectsOverlap(
            (const unsigned char *)state,
            sizeof(*state),
            (const unsigned char *)claim_receipt,
            sizeof(*claim_receipt)) ||
        SafetyPreemptionAdmissionCandidate_ObjectsOverlap(
            (const unsigned char *)state,
            sizeof(*state),
            (const unsigned char *)intent_receipt,
            sizeof(*intent_receipt)) ||
        SafetyPreemptionAdmissionCandidate_ObjectsOverlap(
            (const unsigned char *)claim_receipt,
            sizeof(*claim_receipt),
            (const unsigned char *)intent_receipt,
            sizeof(*intent_receipt))) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (!SafetyPreemptionAdmissionCandidate_IsValid(state)) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_STATE_INVALID;
    }
    if (state->phase !=
        (uint32_t)SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_CLAIMED) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_BUSY;
    }
    if ((!SafetyPreemptionAdmissionCandidate_ClaimReceiptIsValid(
             claim_receipt)) ||
        (!SafetyPreemptionAdmissionCandidate_ClaimMatchesState(
            state, claim_receipt))) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_STALE_CONTEXT;
    }

    candidate = *state;
    if ((!SafetyPreemptionAdmissionCandidate_IntentReceiptIsValid(
             intent_receipt)) ||
        (!SafetyPreemptionAdmissionCandidate_ReceiptMatchesClaim(
            intent_receipt->context_generation,
            intent_receipt->operation_generation,
            intent_receipt->request_digest,
            claim_receipt))) {
        SafetyPreemptionAdmissionCandidate_LockFault(&candidate);
        *state = candidate;
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_FAULT_LOCKED;
    }

    if (intent_receipt->outcome ==
        (uint32_t)SAFETY_PREEMPTION_ADMISSION_CANDIDATE_INTENT_COMMITTED) {
        candidate.phase =
            (uint32_t)
                SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_PREEMPTING;
        candidate.preempt_intent_committed = 1U;
        candidate.externally_accepted = 1U;
        candidate.old_measurement_resume_allowed = 0U;
        SafetyPreemptionAdmissionCandidate_SealState(&candidate);
        *state = candidate;
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK;
    }

    if (intent_receipt->outcome ==
        (uint32_t)
            SAFETY_PREEMPTION_ADMISSION_CANDIDATE_INTENT_DEFINITELY_NOT_COMMITTED) {
        if (candidate.context_generation == UINT32_MAX) {
            SafetyPreemptionAdmissionCandidate_LockFault(&candidate);
            *state = candidate;
            return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_GENERATION_EXHAUSTED;
        }
        candidate.context_generation++;
        candidate.operation_generation = 0U;
        candidate.request_digest = 0U;
        candidate.phase =
            (uint32_t)
                SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_ORDINARY_OWNED;
        candidate.ordinary_admission_open = 1U;
        candidate.preempt_intent_committed = 0U;
        candidate.externally_accepted = 0U;
        candidate.old_measurement_resume_allowed = 1U;
        SafetyPreemptionAdmissionCandidate_SealState(&candidate);
        *state = candidate;
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK;
    }

    SafetyPreemptionAdmissionCandidate_LockFault(&candidate);
    *state = candidate;
    return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_FAULT_LOCKED;
}

SafetyPreemptionAdmissionCandidateResult
SafetyPreemptionAdmissionCandidate_BuildHandoffReceipt(
    const SafetyPreemptionAdmissionCandidateClaimReceipt *claim_receipt,
    SafetyPreemptionAdmissionCandidateHandoffOutcome outcome,
    bool tagged_terminal,
    bool physically_stopped,
    bool no_pending_command,
    bool no_deferred_command,
    bool no_open_write_permit,
    bool resources_transferable,
    SafetyPreemptionAdmissionCandidateHandoffReceipt *handoff_receipt)
{
    if (handoff_receipt == NULL) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (SafetyPreemptionAdmissionCandidate_ObjectsOverlap(
            (const unsigned char *)claim_receipt,
            sizeof(*claim_receipt),
            (const unsigned char *)handoff_receipt,
            sizeof(*handoff_receipt))) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    (void)memset(handoff_receipt, 0, sizeof(*handoff_receipt));
    if (!SafetyPreemptionAdmissionCandidate_ClaimReceiptIsValid(
            claim_receipt)) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_RECEIPT_INVALID;
    }
    if (outcome >
        SAFETY_PREEMPTION_ADMISSION_CANDIDATE_HANDOFF_UNCERTAIN) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    handoff_receipt->schema_version =
        SAFETY_PREEMPTION_ADMISSION_CANDIDATE_SCHEMA_VERSION;
    handoff_receipt->struct_size =
        SAFETY_PREEMPTION_ADMISSION_CANDIDATE_HANDOFF_RECEIPT_SIZE;
    handoff_receipt->context_generation = claim_receipt->context_generation;
    handoff_receipt->operation_generation = claim_receipt->operation_generation;
    handoff_receipt->request_digest = claim_receipt->request_digest;
    handoff_receipt->outcome = (uint32_t)outcome;
    handoff_receipt->tagged_terminal = tagged_terminal ? 1U : 0U;
    handoff_receipt->physically_stopped = physically_stopped ? 1U : 0U;
    handoff_receipt->no_pending_command = no_pending_command ? 1U : 0U;
    handoff_receipt->no_deferred_command = no_deferred_command ? 1U : 0U;
    handoff_receipt->no_open_write_permit = no_open_write_permit ? 1U : 0U;
    handoff_receipt->resources_transferable =
        resources_transferable ? 1U : 0U;
    SafetyPreemptionAdmissionCandidate_SealHandoffReceipt(handoff_receipt);
    return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK;
}

SafetyPreemptionAdmissionCandidateResult
SafetyPreemptionAdmissionCandidate_SubmitHandoff(
    SafetyPreemptionAdmissionCandidateState *state,
    const SafetyPreemptionAdmissionCandidateClaimReceipt *claim_receipt,
    const SafetyPreemptionAdmissionCandidateHandoffReceipt *handoff_receipt)
{
    SafetyPreemptionAdmissionCandidateState candidate;

    if ((state == NULL) || (claim_receipt == NULL) ||
        (handoff_receipt == NULL)) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (SafetyPreemptionAdmissionCandidate_ObjectsOverlap(
            (const unsigned char *)state,
            sizeof(*state),
            (const unsigned char *)claim_receipt,
            sizeof(*claim_receipt)) ||
        SafetyPreemptionAdmissionCandidate_ObjectsOverlap(
            (const unsigned char *)state,
            sizeof(*state),
            (const unsigned char *)handoff_receipt,
            sizeof(*handoff_receipt)) ||
        SafetyPreemptionAdmissionCandidate_ObjectsOverlap(
            (const unsigned char *)claim_receipt,
            sizeof(*claim_receipt),
            (const unsigned char *)handoff_receipt,
            sizeof(*handoff_receipt))) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (!SafetyPreemptionAdmissionCandidate_IsValid(state)) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_STATE_INVALID;
    }
    if (state->phase !=
        (uint32_t)SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_PREEMPTING) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_BUSY;
    }
    if ((!SafetyPreemptionAdmissionCandidate_ClaimReceiptIsValid(
             claim_receipt)) ||
        (!SafetyPreemptionAdmissionCandidate_ClaimMatchesState(
            state, claim_receipt))) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_STALE_CONTEXT;
    }

    candidate = *state;
    if ((!SafetyPreemptionAdmissionCandidate_HandoffReceiptIsValid(
             handoff_receipt)) ||
        (!SafetyPreemptionAdmissionCandidate_ReceiptMatchesClaim(
            handoff_receipt->context_generation,
            handoff_receipt->operation_generation,
            handoff_receipt->request_digest,
            claim_receipt))) {
        SafetyPreemptionAdmissionCandidate_LockFault(&candidate);
        *state = candidate;
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_FAULT_LOCKED;
    }

    if (handoff_receipt->outcome ==
        (uint32_t)SAFETY_PREEMPTION_ADMISSION_CANDIDATE_HANDOFF_WAITING) {
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_WAITING;
    }

    if ((handoff_receipt->outcome ==
         (uint32_t)SAFETY_PREEMPTION_ADMISSION_CANDIDATE_HANDOFF_READY) &&
        (handoff_receipt->tagged_terminal == 1U) &&
        (handoff_receipt->physically_stopped == 1U) &&
        (handoff_receipt->no_pending_command == 1U) &&
        (handoff_receipt->no_deferred_command == 1U) &&
        (handoff_receipt->no_open_write_permit == 1U) &&
        (handoff_receipt->resources_transferable == 1U)) {
        candidate.phase =
            (uint32_t)
                SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_ENTRY_READY;
        candidate.ordinary_active = 0U;
        candidate.ordinary_pending = 0U;
        SafetyPreemptionAdmissionCandidate_SealState(&candidate);
        *state = candidate;
        return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK;
    }

    SafetyPreemptionAdmissionCandidate_LockFault(&candidate);
    *state = candidate;
    return SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_FAULT_LOCKED;
}

#if defined(SAFETY_RUNTIME_VALIDATION_HOOKS)
uint32_t SafetyPreemptionAdmissionCandidate_CalculateStateCrc(
    const SafetyPreemptionAdmissionCandidateState *state)
{
    return SafetyPreemptionAdmissionCandidate_CalculateStateCrcValue(state);
}

uint32_t SafetyPreemptionAdmissionCandidate_CalculateContextReceiptCrc(
    const SafetyPreemptionAdmissionCandidateContextReceipt *receipt)
{
    return SafetyPreemptionAdmissionCandidate_CalculateContextCrcValue(receipt);
}

uint32_t SafetyPreemptionAdmissionCandidate_CalculateClaimReceiptCrc(
    const SafetyPreemptionAdmissionCandidateClaimReceipt *receipt)
{
    return SafetyPreemptionAdmissionCandidate_CalculateClaimCrcValue(receipt);
}

uint32_t SafetyPreemptionAdmissionCandidate_CalculateIntentReceiptCrc(
    const SafetyPreemptionAdmissionCandidateIntentReceipt *receipt)
{
    return SafetyPreemptionAdmissionCandidate_CalculateIntentCrcValue(receipt);
}

uint32_t SafetyPreemptionAdmissionCandidate_CalculateHandoffReceiptCrc(
    const SafetyPreemptionAdmissionCandidateHandoffReceipt *receipt)
{
    return SafetyPreemptionAdmissionCandidate_CalculateHandoffCrcValue(receipt);
}
#endif
