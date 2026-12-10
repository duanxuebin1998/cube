/*
 * 模块职责：实现独立安全配置代次的串行纯值候选。
 * 失败策略：回退、同代不同内容、损坏或锁定后的新事件都不修改原状态。
 */
#include "safety_config_generation_candidate.h"
#include "../../../Services/Safety/Internal/Core/safety_value_helpers_internal.h"

#include <stddef.h>
#include <string.h>

#include "Core/sensor_safe_crc32c.h"

#define SAFETY_CONFIG_GENERATION_CANDIDATE_CRC_BYTE_COUNT 56UL

_Static_assert(SAFETY_CONFIG_GENERATION_CANDIDATE_FIRST_GENERATION == 1UL,
               "config generation first value changed");
_Static_assert(sizeof(SafetyConfigGenerationCandidateCompletion) == 8UL,
               "config generation completion size changed");
_Static_assert(sizeof(SafetyConfigGenerationCandidateCommissioningReceipt) ==
                   12UL,
               "config generation commissioning receipt size changed");
_Static_assert(sizeof(SafetyConfigGenerationCandidateState) ==
                   SAFETY_CONFIG_GENERATION_CANDIDATE_STATE_SIZE,
               "config generation state size changed");
_Static_assert(offsetof(SafetyConfigGenerationCandidateState,
                        first_safety_generation) == 16UL,
               "config generation policy offset changed");
_Static_assert(offsetof(SafetyConfigGenerationCandidateState,
                        maintenance_locked) == 40UL,
               "config generation maintenance lock offset changed");
_Static_assert(offsetof(SafetyConfigGenerationCandidateState,
                        local_authority_receipt_tag) == 44UL,
               "config generation authority receipt offset changed");
_Static_assert(offsetof(SafetyConfigGenerationCandidateState,
                        factory_reset_audit_receipt_tag) == 56UL,
               "config generation factory reset receipt offset changed");

/* 计算排除 raw padding 和 CRC 字段自身的 SCGN 逻辑封印。 */
static uint32_t SafetyConfigGenerationCandidate_CalculateStateCrcValue(
    const SafetyConfigGenerationCandidateState *state)
{
    uint8_t bytes[SAFETY_CONFIG_GENERATION_CANDIDATE_CRC_BYTE_COUNT];
    size_t offset = 0U;

    bytes[offset] = (uint8_t)'S';
    offset++;
    bytes[offset] = (uint8_t)'C';
    offset++;
    bytes[offset] = (uint8_t)'G';
    offset++;
    bytes[offset] = (uint8_t)'N';
    offset++;
    SafetyValue_AppendU32Le(
        bytes, &offset, state->schema_version);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->struct_size);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->first_safety_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->maintenance_lock_threshold);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->last_ordinary_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->last_persisted_crc32);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->safety_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->eligibility);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->maintenance_locked);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->local_authority_receipt_tag);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->commissioning_audit_receipt_tag);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->coordinate_baseline_receipt_tag);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->factory_reset_audit_receipt_tag);

    if (offset != SAFETY_CONFIG_GENERATION_CANDIDATE_CRC_BYTE_COUNT) {
        return 0U;
    }
    return SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
}

/* 复核固定首值和调用方寿命预算给出的维护阈值关系。 */
static bool SafetyConfigGenerationCandidate_PolicyIsValid(
    uint32_t first_safety_generation,
    uint32_t maintenance_lock_threshold)
{
    return (first_safety_generation ==
            SAFETY_CONFIG_GENERATION_CANDIDATE_FIRST_GENERATION) &&
           (maintenance_lock_threshold > first_safety_generation) &&
           (maintenance_lock_threshold < UINT32_MAX);
}

/* 投运收据标签必须避开无身份值和全一保留值。 */
static bool SafetyConfigGenerationCandidate_ReceiptTagIsValid(uint32_t value)
{
    return (value != 0U) && (value != UINT32_MAX);
}

/* 投运收据三个身份必须各自可用；具体认证和审计格式由候选外 authority 负责。 */
static bool SafetyConfigGenerationCandidate_CommissioningReceiptIsValid(
    SafetyConfigGenerationCandidateCommissioningReceipt receipt)
{
    return SafetyConfigGenerationCandidate_ReceiptTagIsValid(
               receipt.local_authority_receipt_tag) &&
           SafetyConfigGenerationCandidate_ReceiptTagIsValid(
               receipt.commissioning_audit_receipt_tag) &&
           SafetyConfigGenerationCandidate_ReceiptTagIsValid(
               receipt.coordinate_baseline_receipt_tag);
}

/* ordinary 完成事实只保留 UINT32_MAX 作为耗尽或无效身份。 */
static bool SafetyConfigGenerationCandidate_CompletionIsValid(
    SafetyConfigGenerationCandidateCompletion completion)
{
    return completion.ordinary_generation != UINT32_MAX;
}

/* 更新候选状态封印。 */
static void SafetyConfigGenerationCandidate_SealState(
    SafetyConfigGenerationCandidateState *state)
{
    state->state_crc32c =
        SafetyConfigGenerationCandidate_CalculateStateCrcValue(state);
    state->state_crc32c_inverse = ~state->state_crc32c;
}

SafetyConfigGenerationCandidateResult SafetyConfigGenerationCandidate_Init(
    uint32_t first_safety_generation,
    uint32_t maintenance_lock_threshold,
    SafetyConfigGenerationCandidateState *state)
{
    if (state == NULL) {
        return SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memset(state, 0, sizeof(*state));
    if (!SafetyConfigGenerationCandidate_PolicyIsValid(
            first_safety_generation,
            maintenance_lock_threshold)) {
        return SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_POLICY_INVALID;
    }

    state->schema_version =
        SAFETY_CONFIG_GENERATION_CANDIDATE_SCHEMA_VERSION;
    state->struct_size = SAFETY_CONFIG_GENERATION_CANDIDATE_STATE_SIZE;
    state->first_safety_generation = first_safety_generation;
    state->maintenance_lock_threshold = maintenance_lock_threshold;
    SafetyConfigGenerationCandidate_SealState(state);
    return SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_OK;
}

bool SafetyConfigGenerationCandidate_IsValid(
    const SafetyConfigGenerationCandidateState *state)
{
    uint32_t expected_crc;

    if (state == NULL) {
        return false;
    }
    if ((state->schema_version !=
         SAFETY_CONFIG_GENERATION_CANDIDATE_SCHEMA_VERSION) ||
        (state->struct_size !=
         SAFETY_CONFIG_GENERATION_CANDIDATE_STATE_SIZE) ||
        (!SafetyConfigGenerationCandidate_PolicyIsValid(
            state->first_safety_generation,
            state->maintenance_lock_threshold)) ||
        (state->eligibility >
         SAFETY_CONFIG_GENERATION_CANDIDATE_ELIGIBILITY_REVOKED) ||
        (state->maintenance_locked > 1U)) {
        return false;
    }
    if (state->eligibility ==
        SAFETY_CONFIG_GENERATION_CANDIDATE_ELIGIBILITY_UNCOMMISSIONED) {
        if ((state->last_ordinary_generation != 0U) ||
            (state->last_persisted_crc32 != 0U) ||
            (state->safety_generation != 0U) ||
            (state->maintenance_locked != 0U) ||
            (state->local_authority_receipt_tag != 0U) ||
            (state->commissioning_audit_receipt_tag != 0U) ||
            (state->coordinate_baseline_receipt_tag != 0U) ||
            (state->factory_reset_audit_receipt_tag != 0U)) {
            return false;
        }
    } else {
        if ((state->last_ordinary_generation == UINT32_MAX) ||
            (state->safety_generation < state->first_safety_generation) ||
            (state->safety_generation >=
             state->maintenance_lock_threshold)) {
            return false;
        }
        if ((!SafetyConfigGenerationCandidate_ReceiptTagIsValid(
                 state->local_authority_receipt_tag)) ||
            (!SafetyConfigGenerationCandidate_ReceiptTagIsValid(
                 state->commissioning_audit_receipt_tag)) ||
            (!SafetyConfigGenerationCandidate_ReceiptTagIsValid(
                 state->coordinate_baseline_receipt_tag))) {
            return false;
        }
        if (state->eligibility ==
            SAFETY_CONFIG_GENERATION_CANDIDATE_ELIGIBILITY_REVOKED) {
            if (!SafetyConfigGenerationCandidate_ReceiptTagIsValid(
                    state->factory_reset_audit_receipt_tag)) {
                return false;
            }
        } else if ((state->factory_reset_audit_receipt_tag != 0U) &&
                   (!SafetyConfigGenerationCandidate_ReceiptTagIsValid(
                       state->factory_reset_audit_receipt_tag))) {
            return false;
        }
        if ((state->maintenance_locked != 0U) &&
            (state->safety_generation !=
             (state->maintenance_lock_threshold - 1U))) {
            return false;
        }
    }

    expected_crc =
        SafetyConfigGenerationCandidate_CalculateStateCrcValue(state);
    return (state->state_crc32c == expected_crc) &&
           (state->state_crc32c_inverse == (~expected_crc));
}

SafetyConfigGenerationCandidateResult SafetyConfigGenerationCandidate_ApplyCompletion(
    SafetyConfigGenerationCandidateState *state,
    SafetyConfigGenerationCandidateCompletion completion,
    bool safety_session_active)
{
    SafetyConfigGenerationCandidateState candidate;

    if (state == NULL) {
        return SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (!SafetyConfigGenerationCandidate_IsValid(state)) {
        return SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_STATE_INVALID;
    }
    if (!SafetyConfigGenerationCandidate_CompletionIsValid(completion)) {
        return SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_COMPLETION_INVALID;
    }
    if (safety_session_active) {
        return SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_ACTIVE_SESSION;
    }
    if (state->maintenance_locked != 0U) {
        return SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_ALREADY_LOCKED;
    }
    if (state->eligibility ==
        SAFETY_CONFIG_GENERATION_CANDIDATE_ELIGIBILITY_UNCOMMISSIONED) {
        return SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_COMMISSIONING_REQUIRED;
    }
    if (state->eligibility ==
        SAFETY_CONFIG_GENERATION_CANDIDATE_ELIGIBILITY_REVOKED) {
        return SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_ELIGIBILITY_REVOKED;
    }

    candidate = *state;
    if (completion.ordinary_generation < candidate.last_ordinary_generation) {
        return SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_ORDINARY_ROLLBACK;
    }
    if (completion.ordinary_generation == candidate.last_ordinary_generation) {
        if (completion.persisted_crc32 == candidate.last_persisted_crc32) {
            return SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_NO_CHANGE;
        }
        return SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_ORDINARY_CONFLICT;
    }

    if (candidate.safety_generation >=
        (candidate.maintenance_lock_threshold - 1U)) {
        candidate.maintenance_locked = 1U;
        SafetyConfigGenerationCandidate_SealState(&candidate);
        *state = candidate;
        return SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_MAINTENANCE_LOCK_APPLIED;
    }

    candidate.last_ordinary_generation = completion.ordinary_generation;
    candidate.last_persisted_crc32 = completion.persisted_crc32;
    candidate.safety_generation++;
    SafetyConfigGenerationCandidate_SealState(&candidate);
    *state = candidate;
    return SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_OK;
}

SafetyConfigGenerationCandidateResult SafetyConfigGenerationCandidate_ApplyCommissioning(
    SafetyConfigGenerationCandidateState *state,
    SafetyConfigGenerationCandidateCompletion completion,
    SafetyConfigGenerationCandidateCommissioningReceipt receipt,
    bool safety_session_active)
{
    SafetyConfigGenerationCandidateState candidate;

    if (state == NULL) {
        return SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (!SafetyConfigGenerationCandidate_IsValid(state)) {
        return SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_STATE_INVALID;
    }
    if (!SafetyConfigGenerationCandidate_CompletionIsValid(completion)) {
        return SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_COMPLETION_INVALID;
    }
    if (!SafetyConfigGenerationCandidate_CommissioningReceiptIsValid(receipt)) {
        return
            SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_COMMISSIONING_RECEIPT_INVALID;
    }
    if (safety_session_active) {
        return SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_ACTIVE_SESSION;
    }
    if (state->maintenance_locked != 0U) {
        return SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_ALREADY_LOCKED;
    }
    if (state->eligibility ==
        SAFETY_CONFIG_GENERATION_CANDIDATE_ELIGIBILITY_ELIGIBLE) {
        return SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_ALREADY_ELIGIBLE;
    }
    if ((state->eligibility ==
         SAFETY_CONFIG_GENERATION_CANDIDATE_ELIGIBILITY_REVOKED) &&
        (receipt.commissioning_audit_receipt_tag ==
         state->commissioning_audit_receipt_tag)) {
        return
            SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_COMMISSIONING_RECEIPT_INVALID;
    }

    candidate = *state;
    if (candidate.eligibility ==
        SAFETY_CONFIG_GENERATION_CANDIDATE_ELIGIBILITY_UNCOMMISSIONED) {
        candidate.safety_generation = candidate.first_safety_generation;
    } else {
        if (candidate.safety_generation >=
            (candidate.maintenance_lock_threshold - 1U)) {
            candidate.maintenance_locked = 1U;
            SafetyConfigGenerationCandidate_SealState(&candidate);
            *state = candidate;
            return
                SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_MAINTENANCE_LOCK_APPLIED;
        }
        candidate.safety_generation++;
    }

    candidate.last_ordinary_generation = completion.ordinary_generation;
    candidate.last_persisted_crc32 = completion.persisted_crc32;
    candidate.eligibility =
        SAFETY_CONFIG_GENERATION_CANDIDATE_ELIGIBILITY_ELIGIBLE;
    candidate.local_authority_receipt_tag =
        receipt.local_authority_receipt_tag;
    candidate.commissioning_audit_receipt_tag =
        receipt.commissioning_audit_receipt_tag;
    candidate.coordinate_baseline_receipt_tag =
        receipt.coordinate_baseline_receipt_tag;
    SafetyConfigGenerationCandidate_SealState(&candidate);
    *state = candidate;
    return SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_OK;
}

SafetyConfigGenerationCandidateResult SafetyConfigGenerationCandidate_RevokeForFactoryReset(
    SafetyConfigGenerationCandidateState *state,
    uint32_t factory_reset_audit_receipt_tag,
    bool safety_session_active)
{
    SafetyConfigGenerationCandidateState candidate;

    if (state == NULL) {
        return SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (!SafetyConfigGenerationCandidate_IsValid(state)) {
        return SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_STATE_INVALID;
    }
    if (!SafetyConfigGenerationCandidate_ReceiptTagIsValid(
            factory_reset_audit_receipt_tag)) {
        return
            SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_FACTORY_RESET_AUDIT_INVALID;
    }
    if (safety_session_active) {
        return SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_ACTIVE_SESSION;
    }
    if (state->eligibility ==
        SAFETY_CONFIG_GENERATION_CANDIDATE_ELIGIBILITY_UNCOMMISSIONED) {
        return SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_NO_CHANGE;
    }
    if (state->eligibility ==
        SAFETY_CONFIG_GENERATION_CANDIDATE_ELIGIBILITY_REVOKED) {
        if (state->factory_reset_audit_receipt_tag ==
            factory_reset_audit_receipt_tag) {
            return SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_NO_CHANGE;
        }
        return
            SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_FACTORY_RESET_AUDIT_CONFLICT;
    }
    if ((state->factory_reset_audit_receipt_tag != 0U) &&
        (state->factory_reset_audit_receipt_tag ==
         factory_reset_audit_receipt_tag)) {
        return
            SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_FACTORY_RESET_AUDIT_CONFLICT;
    }

    candidate = *state;
    candidate.eligibility =
        SAFETY_CONFIG_GENERATION_CANDIDATE_ELIGIBILITY_REVOKED;
    candidate.factory_reset_audit_receipt_tag =
        factory_reset_audit_receipt_tag;
    SafetyConfigGenerationCandidate_SealState(&candidate);
    *state = candidate;
    return SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_OK;
}

#if defined(SAFETY_RUNTIME_VALIDATION_HOOKS)
uint32_t SafetyConfigGenerationCandidate_CalculateCrc(
    const SafetyConfigGenerationCandidateState *state)
{
    if (state == NULL) {
        return 0U;
    }
    return SafetyConfigGenerationCandidate_CalculateStateCrcValue(state);
}
#endif
