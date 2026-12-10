/*
 * 模块职责：实现安全资源台账的 host-only 纯值状态和完整性候选。
 * 数据边界：只处理固定对象、十一项资源 phase、两个 mask 和两个 generation。
 * 权限边界：本模块不访问外设、全局资源、正式 authority、receipt 或产品入口。
 */
#include "safety_resource_ledger_candidate.h"
#include "../../../Services/Safety/Internal/Core/safety_value_helpers_internal.h"

#include "Core/sensor_safe_crc32c.h"

#include <stddef.h>
#include <string.h>

/* SRL1 域、六个非 CRC 头字段和十一项 phase 组成固定 72 字节 CRC 输入。 */
#define SAFETY_RESOURCE_LEDGER_CANDIDATE_CRC_BYTE_COUNT 72UL

_Static_assert(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE ==
                   0,
               "resource ledger command gate ordinal changed");
_Static_assert(
    SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_HANDOFF_BARRIER == 1,
    "resource ledger UART6 barrier ordinal changed");
_Static_assert(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_MOTION_LEASE == 2,
               "resource ledger motion lease ordinal changed");
_Static_assert(
    SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_R65_SNAPSHOT_FREEZE == 3,
    "resource ledger R65 freeze ordinal changed");
_Static_assert(
    SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_HANDOFF_NEUTRAL == 4,
    "resource ledger UART6 neutral ordinal changed");
_Static_assert(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_SAFE_OWNER ==
                   5,
               "resource ledger UART6 safe owner ordinal changed");
_Static_assert(
    SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_RESTORE_CAPABILITY == 6,
    "resource ledger UART6 restore ordinal changed");
_Static_assert(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_RX_DMA == 7,
               "resource ledger UART6 DMA ordinal changed");
_Static_assert(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_INFLIGHT == 8,
               "resource ledger UART6 inflight ordinal changed");
_Static_assert(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_SENSOR_SAFE_SESSION ==
                   9,
               "resource ledger SensorSafe session ordinal changed");
_Static_assert(
    SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_ORDINARY_RESTORE_JOURNAL == 10,
    "resource ledger restore journal ordinal changed");
_Static_assert(SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COUNT == 11,
               "resource ledger resource count changed");
_Static_assert(
    SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_UNKNOWN_CLEANUP_REQUIRED == 4,
    "resource ledger phase encoding changed");
_Static_assert(SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_NEUTRAL == 5,
               "resource ledger fact encoding changed");
_Static_assert(
    SAFETY_RESOURCE_LEDGER_CANDIDATE_UART_CONVERSION_RESTORE_TO_SAFE_OWNER ==
        3,
    "resource ledger UART6 conversion encoding changed");
_Static_assert(
    SAFETY_RESOURCE_LEDGER_CANDIDATE_ALL_RESOURCE_MASK ==
        ((UINT32_C(1) <<
          (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COUNT) -
         UINT32_C(1)),
    "resource ledger mask changed");
_Static_assert(
    SAFETY_RESOURCE_LEDGER_CANDIDATE_CRC_BYTE_COUNT ==
        (4UL +
         ((6UL +
           (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COUNT) *
          4UL)),
    "resource ledger CRC byte count changed");
_Static_assert(sizeof(SafetyResourceLedgerCandidateState) ==
                   SAFETY_RESOURCE_LEDGER_CANDIDATE_STRUCT_SIZE,
               "resource ledger candidate schema layout changed");
_Static_assert(offsetof(SafetyResourceLedgerCandidateState, schema_version) ==
                   0UL,
               "resource ledger schema offset changed");
_Static_assert(offsetof(SafetyResourceLedgerCandidateState, struct_size) == 4UL,
               "resource ledger size offset changed");
_Static_assert(offsetof(SafetyResourceLedgerCandidateState, state_crc32c) == 8UL,
               "resource ledger CRC offset changed");
_Static_assert(offsetof(SafetyResourceLedgerCandidateState,
                        state_crc32c_inverse) == 12UL,
               "resource ledger inverse offset changed");
_Static_assert(offsetof(SafetyResourceLedgerCandidateState,
                        operation_generation) == 16UL,
               "resource ledger operation generation offset changed");
_Static_assert(offsetof(SafetyResourceLedgerCandidateState,
                        ledger_generation) == 20UL,
               "resource ledger generation offset changed");
_Static_assert(offsetof(SafetyResourceLedgerCandidateState,
                        live_acquired_resource_mask) == 24UL,
               "resource ledger live mask offset changed");
_Static_assert(offsetof(SafetyResourceLedgerCandidateState,
                        cleanup_obligation_mask) == 28UL,
               "resource ledger obligation mask offset changed");
_Static_assert(offsetof(SafetyResourceLedgerCandidateState, resource_phase) ==
                   32UL,
               "resource ledger phase offset changed");

/* 按固定 SRL1 域和逻辑字段顺序计算候选状态 CRC32C。 */
static uint32_t SafetyResourceLedgerCandidate_CalculateCrcValue(
    const SafetyResourceLedgerCandidateState *state)
{
    uint8_t bytes[SAFETY_RESOURCE_LEDGER_CANDIDATE_CRC_BYTE_COUNT];
    size_t offset = 0U;
    uint32_t resource_index;

    bytes[offset] = (uint8_t)'S';
    offset++;
    bytes[offset] = (uint8_t)'R';
    offset++;
    bytes[offset] = (uint8_t)'L';
    offset++;
    bytes[offset] = (uint8_t)'1';
    offset++;
    SafetyValue_AppendU32Le(
        bytes, &offset, state->schema_version);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->struct_size);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->operation_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->ledger_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->live_acquired_resource_mask);
    SafetyValue_AppendU32Le(
        bytes, &offset, state->cleanup_obligation_mask);
    for (resource_index = 0U;
         resource_index <
             (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COUNT;
         resource_index++) {
        SafetyValue_AppendU32Le(
            bytes, &offset, state->resource_phase[resource_index]);
    }

    return SensorSafeCrc32c_Calculate(bytes, sizeof(bytes));
}

/* 把候选对象的完整性字段更新为当前逻辑内容。 */
static void SafetyResourceLedgerCandidate_Seal(
    SafetyResourceLedgerCandidateState *state)
{
    state->state_crc32c =
        SafetyResourceLedgerCandidate_CalculateCrcValue(state);
    state->state_crc32c_inverse = ~state->state_crc32c;
}

/* 判断资源编号是否处于十一项固定清单内。 */
static bool SafetyResourceLedgerCandidate_ResourceIsValid(
    SafetyResourceLedgerCandidateResource resource)
{
    return (uint32_t)resource <
           (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COUNT;
}

/* 判断事实枚举是否属于可提交集合。 */
static bool SafetyResourceLedgerCandidate_FactIsValid(
    SafetyResourceLedgerCandidateFact fact)
{
    return (fact == SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE) ||
           (fact == SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_HELD) ||
           (fact == SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_RELEASE) ||
           (fact == SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_MARK_UNKNOWN) ||
           (fact == SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_NEUTRAL);
}

/* 返回给定资源对应的固定 mask 位。 */
static uint32_t SafetyResourceLedgerCandidate_ResourceBit(
    SafetyResourceLedgerCandidateResource resource)
{
    return UINT32_C(1) << (uint32_t)resource;
}

/* 判断资源是否属于 UART6 三个互斥角色。 */
static bool SafetyResourceLedgerCandidate_IsUart6Role(
    SafetyResourceLedgerCandidateResource resource)
{
    return (resource ==
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_HANDOFF_NEUTRAL) ||
           (resource ==
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_SAFE_OWNER) ||
           (resource ==
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_RESTORE_CAPABILITY);
}

/* 检查固定字段、mask、phase 和 UART6 三角色互斥关系。 */
static bool SafetyResourceLedgerCandidate_SemanticsAreValid(
    const SafetyResourceLedgerCandidateState *state)
{
    uint32_t resource_index;
    uint32_t uart6_active_role_count = 0U;

    if ((state->schema_version !=
         SAFETY_RESOURCE_LEDGER_CANDIDATE_SCHEMA_VERSION) ||
        (state->struct_size !=
         SAFETY_RESOURCE_LEDGER_CANDIDATE_STRUCT_SIZE) ||
        (state->operation_generation == 0U) ||
        (state->ledger_generation == 0U) ||
        ((state->live_acquired_resource_mask &
          (~SAFETY_RESOURCE_LEDGER_CANDIDATE_ALL_RESOURCE_MASK)) != 0U) ||
        ((state->cleanup_obligation_mask &
          (~SAFETY_RESOURCE_LEDGER_CANDIDATE_ALL_RESOURCE_MASK)) != 0U) ||
        ((state->live_acquired_resource_mask &
          (~state->cleanup_obligation_mask)) != 0U)) {
        return false;
    }

    for (resource_index = 0U;
         resource_index <
             (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COUNT;
         resource_index++) {
        uint32_t resource_bit = UINT32_C(1) << resource_index;
        uint32_t phase = state->resource_phase[resource_index];
        bool live =
            (state->live_acquired_resource_mask & resource_bit) != 0U;
        bool obligation =
            (state->cleanup_obligation_mask & resource_bit) != 0U;

        if (phase >
            (uint32_t)
                SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_UNKNOWN_CLEANUP_REQUIRED) {
            return false;
        }
        if (phase ==
            (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_NOT_HELD) {
            if (live || obligation) {
                return false;
            }
        } else if (phase ==
                   (uint32_t)
                       SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_ACQUIRING) {
            if (live || (!obligation)) {
                return false;
            }
        } else if ((phase ==
                    (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD) ||
                   (phase ==
                    (uint32_t)
                        SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_RELEASING)) {
            if ((!live) || (!obligation)) {
                return false;
            }
        } else if (
            phase ==
            (uint32_t)
                SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_UNKNOWN_CLEANUP_REQUIRED) {
            /* UNKNOWN 保留进入该状态前的 live 事实。 */
            if (!obligation) {
                return false;
            }
        } else {
            return false;
        }

        if ((resource_index >=
             (uint32_t)
                 SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_HANDOFF_NEUTRAL) &&
            (resource_index <=
             (uint32_t)
                 SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_RESTORE_CAPABILITY) &&
            (phase !=
             (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_NOT_HELD)) {
            uart6_active_role_count++;
        }
    }

    return uart6_active_role_count <= 1U;
}

/* 校验调用方携带的两个纯值 generation 是否仍匹配当前台账。 */
static bool SafetyResourceLedgerCandidate_GenerationsMatch(
    const SafetyResourceLedgerCandidateState *state,
    uint32_t operation_generation,
    uint32_t expected_ledger_generation)
{
    return (state->operation_generation == operation_generation) &&
           (state->ledger_generation == expected_ledger_generation);
}

/* 在台账代次未耗尽时封印并一次提交完整候选对象。 */
static SafetyResourceLedgerCandidateResult
SafetyResourceLedgerCandidate_AdvanceAndCommit(
    SafetyResourceLedgerCandidateState *state,
    SafetyResourceLedgerCandidateState *candidate)
{
    if (candidate->ledger_generation == UINT32_MAX) {
        return SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_GENERATION_EXHAUSTED;
    }

    candidate->ledger_generation++;
    SafetyResourceLedgerCandidate_Seal(candidate);
    if (!SafetyResourceLedgerCandidate_IsValid(candidate)) {
        return SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_STATE_INVALID;
    }

    (void)memcpy(state, candidate, sizeof(*state));
    return SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK;
}

/* 建立给定操作代次下的规范空台账。 */
SafetyResourceLedgerCandidateResult SafetyResourceLedgerCandidate_Init(
    uint32_t operation_generation,
    SafetyResourceLedgerCandidateState *state)
{
    SafetyResourceLedgerCandidateState candidate;

    if (state == NULL) {
        return SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memset(&candidate, 0, sizeof(candidate));
    if (operation_generation == 0U) {
        (void)memset(state, 0, sizeof(*state));
        return SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    candidate.schema_version =
        SAFETY_RESOURCE_LEDGER_CANDIDATE_SCHEMA_VERSION;
    candidate.struct_size = SAFETY_RESOURCE_LEDGER_CANDIDATE_STRUCT_SIZE;
    candidate.operation_generation = operation_generation;
    candidate.ledger_generation =
        SAFETY_RESOURCE_LEDGER_CANDIDATE_INITIAL_GENERATION;
    SafetyResourceLedgerCandidate_Seal(&candidate);
    (void)memcpy(state, &candidate, sizeof(*state));
    return SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK;
}

/* 复核候选对象的逻辑不变量和固定序列完整性。 */
bool SafetyResourceLedgerCandidate_IsValid(
    const SafetyResourceLedgerCandidateState *state)
{
    SafetyResourceLedgerCandidateState state_copy;

    if (state == NULL) {
        return false;
    }

    (void)memcpy(&state_copy, state, sizeof(state_copy));
    if ((!SafetyResourceLedgerCandidate_SemanticsAreValid(&state_copy)) ||
        (state_copy.state_crc32c_inverse !=
         (~state_copy.state_crc32c))) {
        return false;
    }

    return state_copy.state_crc32c ==
           SafetyResourceLedgerCandidate_CalculateCrcValue(&state_copy);
}

/* 按一项事实推进单个资源；所有失败路径保持原对象不变。 */
SafetyResourceLedgerCandidateResult SafetyResourceLedgerCandidate_ApplyFact(
    SafetyResourceLedgerCandidateState *state,
    uint32_t operation_generation,
    uint32_t expected_ledger_generation,
    SafetyResourceLedgerCandidateResource resource,
    SafetyResourceLedgerCandidateFact fact)
{
    SafetyResourceLedgerCandidateState candidate;
    uint32_t resource_index;
    uint32_t resource_bit;
    uint32_t current_phase;

    if ((state == NULL) ||
        (!SafetyResourceLedgerCandidate_ResourceIsValid(resource)) ||
        (!SafetyResourceLedgerCandidate_FactIsValid(fact))) {
        return SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memcpy(&candidate, state, sizeof(candidate));
    if (!SafetyResourceLedgerCandidate_IsValid(&candidate)) {
        return SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_STATE_INVALID;
    }
    if (!SafetyResourceLedgerCandidate_GenerationsMatch(
            &candidate,
            operation_generation,
            expected_ledger_generation)) {
        return SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_STALE_GENERATION;
    }

    resource_index = (uint32_t)resource;
    resource_bit = SafetyResourceLedgerCandidate_ResourceBit(resource);
    current_phase = candidate.resource_phase[resource_index];

    if (fact == SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE) {
        uint32_t uart6_role_index;

        if (current_phase ==
            (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_ACQUIRING) {
            return SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_NO_CHANGE;
        }
        if (current_phase !=
            (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_NOT_HELD) {
            return SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_TRANSITION_INVALID;
        }
        if (SafetyResourceLedgerCandidate_IsUart6Role(resource)) {
            for (uart6_role_index =
                     (uint32_t)
                         SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_HANDOFF_NEUTRAL;
                 uart6_role_index <=
                     (uint32_t)
                         SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_RESTORE_CAPABILITY;
                 uart6_role_index++) {
                if ((uart6_role_index != resource_index) &&
                    (candidate.resource_phase[uart6_role_index] !=
                     (uint32_t)
                         SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_NOT_HELD)) {
                    return SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_UART6_ROLE_CONFLICT;
                }
            }
        }
        candidate.resource_phase[resource_index] =
            (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_ACQUIRING;
        candidate.cleanup_obligation_mask |= resource_bit;
    } else if (fact ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_HELD) {
        if (current_phase ==
            (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD) {
            return SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_NO_CHANGE;
        }
        if (current_phase !=
            (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_ACQUIRING) {
            return SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_TRANSITION_INVALID;
        }
        candidate.resource_phase[resource_index] =
            (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD;
        candidate.live_acquired_resource_mask |= resource_bit;
    } else if (fact ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_RELEASE) {
        if (current_phase ==
            (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_RELEASING) {
            return SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_NO_CHANGE;
        }
        if (current_phase !=
            (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD) {
            return SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_TRANSITION_INVALID;
        }
        candidate.resource_phase[resource_index] =
            (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_RELEASING;
    } else if (fact ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_MARK_UNKNOWN) {
        if (current_phase ==
            (uint32_t)
                SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_UNKNOWN_CLEANUP_REQUIRED) {
            return SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_NO_CHANGE;
        }
        if ((current_phase !=
             (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_ACQUIRING) &&
            (current_phase !=
             (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_RELEASING)) {
            return SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_TRANSITION_INVALID;
        }
        candidate.resource_phase[resource_index] =
            (uint32_t)
                SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_UNKNOWN_CLEANUP_REQUIRED;
    } else if (fact ==
               SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_NEUTRAL) {
        if (current_phase ==
            (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_NOT_HELD) {
            return SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_NO_CHANGE;
        }
        if ((current_phase !=
             (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_RELEASING) &&
            (current_phase !=
             (uint32_t)
                 SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_UNKNOWN_CLEANUP_REQUIRED)) {
            return SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_TRANSITION_INVALID;
        }
        candidate.resource_phase[resource_index] =
            (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_NOT_HELD;
        candidate.live_acquired_resource_mask &= ~resource_bit;
        candidate.cleanup_obligation_mask &= ~resource_bit;
    } else {
        return SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    return SafetyResourceLedgerCandidate_AdvanceAndCommit(state, &candidate);
}

/* 把三种允许的 UART6 角色转换映射为明确的源和目标资源。 */
static bool SafetyResourceLedgerCandidate_MapUart6Conversion(
    SafetyResourceLedgerCandidateUartConversion conversion,
    SafetyResourceLedgerCandidateResource *source,
    SafetyResourceLedgerCandidateResource *target)
{
    bool mapped = true;

    if (conversion ==
        SAFETY_RESOURCE_LEDGER_CANDIDATE_UART_CONVERSION_NEUTRAL_TO_SAFE_OWNER) {
        *source =
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_HANDOFF_NEUTRAL;
        *target = SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_SAFE_OWNER;
    } else if (
        conversion ==
        SAFETY_RESOURCE_LEDGER_CANDIDATE_UART_CONVERSION_SAFE_OWNER_TO_RESTORE) {
        *source = SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_SAFE_OWNER;
        *target =
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_RESTORE_CAPABILITY;
    } else if (
        conversion ==
        SAFETY_RESOURCE_LEDGER_CANDIDATE_UART_CONVERSION_RESTORE_TO_SAFE_OWNER) {
        *source =
            SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_RESTORE_CAPABILITY;
        *target = SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_SAFE_OWNER;
    } else {
        mapped = false;
    }

    return mapped;
}

/* 一次提交允许的 UART6 互斥角色转换。 */
SafetyResourceLedgerCandidateResult
SafetyResourceLedgerCandidate_ConvertUart6Role(
    SafetyResourceLedgerCandidateState *state,
    uint32_t operation_generation,
    uint32_t expected_ledger_generation,
    SafetyResourceLedgerCandidateUartConversion conversion)
{
    SafetyResourceLedgerCandidateState candidate;
    SafetyResourceLedgerCandidateResource source;
    SafetyResourceLedgerCandidateResource target;
    uint32_t source_index;
    uint32_t target_index;
    uint32_t source_bit;
    uint32_t target_bit;

    if ((state == NULL) ||
        (!SafetyResourceLedgerCandidate_MapUart6Conversion(
            conversion, &source, &target))) {
        return SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memcpy(&candidate, state, sizeof(candidate));
    if (!SafetyResourceLedgerCandidate_IsValid(&candidate)) {
        return SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_STATE_INVALID;
    }
    if (!SafetyResourceLedgerCandidate_GenerationsMatch(
            &candidate,
            operation_generation,
            expected_ledger_generation)) {
        return SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_STALE_GENERATION;
    }

    source_index = (uint32_t)source;
    target_index = (uint32_t)target;
    if ((candidate.resource_phase[source_index] !=
         (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD) ||
        (candidate.resource_phase[target_index] !=
         (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_NOT_HELD)) {
        return SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_TRANSITION_INVALID;
    }

    source_bit = SafetyResourceLedgerCandidate_ResourceBit(source);
    target_bit = SafetyResourceLedgerCandidate_ResourceBit(target);
    candidate.resource_phase[source_index] =
        (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_NOT_HELD;
    candidate.live_acquired_resource_mask &= ~source_bit;
    candidate.cleanup_obligation_mask &= ~source_bit;
    candidate.resource_phase[target_index] =
        (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD;
    candidate.live_acquired_resource_mask |= target_bit;
    candidate.cleanup_obligation_mask |= target_bit;

    return SafetyResourceLedgerCandidate_AdvanceAndCommit(state, &candidate);
}

/* 无效状态、陈旧操作/台账代次或非规范资源按仍需收容处理。 */
bool SafetyResourceLedgerCandidate_NeedsContainment(
    const SafetyResourceLedgerCandidateState *state,
    uint32_t expected_operation_generation,
    uint32_t expected_ledger_generation,
    SafetyResourceLedgerCandidateResource resource)
{
    SafetyResourceLedgerCandidateState state_copy;
    uint32_t resource_index;
    uint32_t resource_bit;

    if ((state == NULL) ||
        (!SafetyResourceLedgerCandidate_ResourceIsValid(resource))) {
        return true;
    }

    (void)memcpy(&state_copy, state, sizeof(state_copy));
    if (!SafetyResourceLedgerCandidate_IsValid(&state_copy)) {
        return true;
    }
    if (!SafetyResourceLedgerCandidate_GenerationsMatch(
            &state_copy,
            expected_operation_generation,
            expected_ledger_generation)) {
        return true;
    }

    resource_index = (uint32_t)resource;
    resource_bit = SafetyResourceLedgerCandidate_ResourceBit(resource);
    return (state_copy.resource_phase[resource_index] !=
            (uint32_t)SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_NOT_HELD) ||
           ((state_copy.live_acquired_resource_mask & resource_bit) != 0U) ||
           ((state_copy.cleanup_obligation_mask & resource_bit) != 0U);
}

#if defined(SAFETY_RUNTIME_VALIDATION_HOOKS)
/* 暴露规范 CRC 仅用于主机故障注入后的重封测试。 */
uint32_t SafetyResourceLedgerCandidate_CalculateCrc(
    const SafetyResourceLedgerCandidateState *state)
{
    if (state == NULL) {
        return 0U;
    }

    return SafetyResourceLedgerCandidate_CalculateCrcValue(state);
}
#endif
