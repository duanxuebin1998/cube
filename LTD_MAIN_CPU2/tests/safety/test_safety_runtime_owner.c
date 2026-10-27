/*
 * 测试职责：验证安全运行态单一 owner 候选的身份绑定、代际提交和重放拒绝。
 * 执行边界：本文件仅使用纯内存对象，不访问产品入口、硬件、协议或普通测量。
 */
#include "safety_test_runtime_fixture.h"
#include "safety_test_value_helpers.h"
#include "safety_runtime_owner_candidate.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>
#include <string.h>

/* 返回失败源码行，便于无测试框架环境定位。 */
#define TEST_CHECK(condition_)             \
    do {                                   \
        if (!(condition_)) {               \
            return (uint32_t)__LINE__;     \
        }                                  \
    } while (false)

#define TEST_OWNER_BOOT_ID UINT64_C(0x1020304050607080)
#define TEST_OWNER_SESSION_ID UINT64_C(0x1122334455667788)
#define TEST_OWNER_TIME_DOMAIN UINT32_C(3)
#define TEST_OWNER_CONFIG_GENERATION UINT32_C(7)
#define TEST_OWNER_CONFIG_CRC UINT32_C(0xA1B2C3D4)
#define TEST_OWNER_INITIAL_GENERATION \
    SAFETY_RUNTIME_OWNER_CANDIDATE_INITIAL_GENERATION
#define TEST_OWNER_INITIAL_BINDING_CRC32C UINT32_C(0x4C0694B2)
#define TEST_OWNER_INITIAL_RUNTIME_LOGICAL_CRC32C UINT32_C(0x3F0C13B5)
#define TEST_OWNER_INITIAL_ACTION_TICKET_CRC32C UINT32_C(0x1F47459B)
#define TEST_OWNER_BINDING_CRC_BYTE_COUNT 60UL
#define TEST_OWNER_ACTION_TICKET_CRC_BYTE_COUNT 104UL
#define TEST_OWNER_RUNTIME_CRC_BYTE_COUNT 240UL
#define TEST_OWNER_RUNTIME_PADDING_BYTE_OFFSET                       \
    (offsetof(SafetyRuntime, fixed_frequency_state) +                \
     offsetof(SafetyFixedFrequencyState, result_valid) +             \
     sizeof(uint8_t))

_Static_assert(
    TEST_OWNER_RUNTIME_CRC_BYTE_COUNT ==
        (4UL + ((13UL + 4UL + 6UL + 10UL + 8UL) * 4UL) +
         (9UL * 8UL)),
    "runtime logical CRC oracle sequence size changed");
_Static_assert(
    TEST_OWNER_RUNTIME_PADDING_BYTE_OFFSET < offsetof(SafetyRuntime, state),
    "runtime padding test byte is no longer padding");

/* 构造一组有效且稳定的 owner 身份。 */
static SafetyRuntimeOwnerCandidateContext TestSafetyRuntimeOwner_MakeContext(
    void)
{
    SafetyRuntimeOwnerCandidateContext context = {0};

    context.boot_incarnation_id = TEST_OWNER_BOOT_ID;
    context.safety_session_epoch_id = TEST_OWNER_SESSION_ID;
    context.time_domain_id = TEST_OWNER_TIME_DOMAIN;
    context.config_generation = TEST_OWNER_CONFIG_GENERATION;
    context.config_crc32c = TEST_OWNER_CONFIG_CRC;
    return context;
}

/* 构造字段归零且带类型和时刻的规范事件。 */
static SafetyRuntimeEvent TestSafetyRuntimeOwner_MakeEvent(
    SafetyRuntimeEventType type,
    uint64_t now_ms)
{
    SafetyRuntimeEvent event = {0};

    event.type = type;
    event.now_ms = now_ms;
    return event;
}

/* 构造无运动载荷的成功端口事实。 */
static SafetyRuntimeOwnerCandidateCompletionFact
TestSafetyRuntimeOwner_MakeCompletionFact(
    const SafetyRuntimeOwnerCandidateActionTicket *ticket,
    uint64_t completed_at_ms)
{
    SafetyRuntimeOwnerCandidateCompletionFact fact = {0};

    fact.retry_generation = ticket->retry_generation;
    fact.completed_at_ms = completed_at_ms;
    fact.port_status =
        (uint32_t)SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    return fact;
}

/* 按动作票据构造先应用、后采集、再完成的运动端口事实。 */
static SafetyRuntimeOwnerCandidateCompletionFact
TestSafetyRuntimeOwner_MakeMotionCompletionFact(
    const SafetyRuntimeOwnerCandidateActionTicket *ticket,
    uint64_t completed_at_ms)
{
    SafetyRuntimeOwnerCandidateCompletionFact fact = {0};

    fact.retry_generation = ticket->retry_generation;
    fact.completed_at_ms = completed_at_ms;
    fact.motion_action_applied_at_ms = completed_at_ms - UINT64_C(1);
    fact.motion_fact_captured_at_ms = completed_at_ms;
    fact.port_status =
        (uint32_t)SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    fact.motion_action_applied_valid = 1U;
    fact.motion_fact_valid = 1U;
    if (ticket->action_type ==
        (uint32_t)SAFETY_RUNTIME_ACTION_MOTION_MOVE) {
        fact.confirmed_motion_direction = ticket->direction;
        fact.confirmed_motion_speed_x100 = ticket->speed_x100;
    }
    return fact;
}

/* 对象表示只通过字符类型读取，符合字符指针例外。 */
#define TestSafetyRuntimeOwner_IsZero(object_, object_size_) \
    SafetyTest_AreBytesZero(                     \
        (const unsigned char *)(object_), (object_size_))

/* 把一个三十二位测试字段按规范小端顺序追加到独立 oracle。 */
static void TestSafetyRuntimeOwner_AppendU32Le(
    uint8_t *destination,
    size_t *offset,
    uint32_t value)
{
    destination[*offset] = (uint8_t)(value & UINT32_C(0xFF));
    *offset += 1U;
    destination[*offset] =
        (uint8_t)((value >> 8U) & UINT32_C(0xFF));
    *offset += 1U;
    destination[*offset] =
        (uint8_t)((value >> 16U) & UINT32_C(0xFF));
    *offset += 1U;
    destination[*offset] =
        (uint8_t)((value >> 24U) & UINT32_C(0xFF));
    *offset += 1U;
}

/* 把一个六十四位测试字段按规范小端顺序追加到独立 oracle。 */
static void TestSafetyRuntimeOwner_AppendU64Le(
    uint8_t *destination,
    size_t *offset,
    uint64_t value)
{
    TestSafetyRuntimeOwner_AppendU32Le(
        destination,
        offset,
        (uint32_t)(value & UINT64_C(0xFFFFFFFF)));
    TestSafetyRuntimeOwner_AppendU32Le(
        destination,
        offset,
        (uint32_t)(value >> 32U));
}

/* 独立实现 Castagnoli 反射算法，不调用候选的封印函数。 */
static uint32_t TestSafetyRuntimeOwner_CalculateCrc32c(
    const uint8_t *data,
    size_t length)
{
    uint32_t crc = UINT32_MAX;
    size_t index;

    for (index = 0U; index < length; index++) {
        uint8_t bit;

        crc ^= (uint32_t)data[index];
        for (bit = 0U; bit < UINT8_C(8); bit++) {
            const uint32_t mask = 0U - (crc & UINT32_C(1));

            crc = (crc >> 1U) ^
                  (UINT32_C(0x82F63B78) & mask);
        }
    }
    return crc ^ UINT32_MAX;
}

/* 按冻结的 SRI1 逻辑字段顺序构造二百四十字节并计算独立 CRC。 */
static uint32_t TestSafetyRuntimeOwner_CalculateRuntimeLogicalCrcOracle(
    const SafetyRuntime *runtime)
{
    uint8_t bytes[TEST_OWNER_RUNTIME_CRC_BYTE_COUNT] = {0};
    size_t offset = 0U;

    bytes[offset] = (uint8_t)'S';
    offset++;
    bytes[offset] = (uint8_t)'R';
    offset++;
    bytes[offset] = (uint8_t)'I';
    offset++;
    bytes[offset] = (uint8_t)'1';
    offset++;

    TestSafetyRuntimeOwner_AppendU32Le(
        bytes,
        &offset,
        runtime->config.fixed_frequency.target_frequency_hz_x1000);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, runtime->config.fixed_frequency.deadband_hz_x1000);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, runtime->config.fixed_frequency.min_speed_x100);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, runtime->config.fixed_frequency.max_speed_x100);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes,
        &offset,
        runtime->config.fixed_frequency.error_full_scale_hz_x1000);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, runtime->config.fixed_frequency.stable_sample_count);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, runtime->config.action_timeout_ms);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, runtime->config.sample_timeout_ms);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, runtime->config.result_timeout_ms);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, runtime->config.maximum_sample_age_ms);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, runtime->config.maximum_sample_counter_delta);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->config.minimum_position_01mm);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->config.maximum_position_01mm);

    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, runtime->fixed_frequency_state.last_sample_counter);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, runtime->fixed_frequency_state.stable_sample_count);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->fixed_frequency_state.sample_seen);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->fixed_frequency_state.result_valid);

    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->state);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->fault_reason);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->pending_action);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->motion_direction);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->pending_direction);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->stop_purpose);

    TestSafetyRuntimeOwner_AppendU64Le(
        bytes, &offset, runtime->last_now_ms);
    TestSafetyRuntimeOwner_AppendU64Le(
        bytes, &offset, runtime->pending_started_ms);
    TestSafetyRuntimeOwner_AppendU64Le(
        bytes, &offset, runtime->pending_deadline_ms);
    TestSafetyRuntimeOwner_AppendU64Le(
        bytes, &offset, runtime->sample_wait_started_ms);
    TestSafetyRuntimeOwner_AppendU64Le(
        bytes, &offset, runtime->last_sample_origin_ms);
    TestSafetyRuntimeOwner_AppendU64Le(
        bytes, &offset, runtime->sample_deadline_ms);
    TestSafetyRuntimeOwner_AppendU64Le(
        bytes, &offset, runtime->result_search_started_ms);
    TestSafetyRuntimeOwner_AppendU64Le(
        bytes, &offset, runtime->result_deadline_ms);
    TestSafetyRuntimeOwner_AppendU64Le(
        bytes, &offset, runtime->sample_barrier_time_ms);

    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, runtime->last_action_id);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, runtime->pending_action_id);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, runtime->pending_timeout_ms);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, runtime->pending_speed_x100);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, runtime->last_observed_sample_counter);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, runtime->sample_barrier_counter);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, runtime->external_fault_code);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, runtime->frozen_config_crc32c);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, runtime->last_action_id_inverse);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, runtime->runtime_state_crc32c);

    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->time_initialized);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->config_valid);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->sensor_active);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->result_published);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes,
        &offset,
        (uint32_t)runtime->result_invalidation_required);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->cancel_requested);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->sample_observed);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, (uint32_t)runtime->sample_barrier_valid);

    if (offset != sizeof(bytes)) {
        return 0U;
    }

    return TestSafetyRuntimeOwner_CalculateCrc32c(bytes, sizeof(bytes));
}

/* 按冻结的 SRO1 字段顺序构造六十字节并计算独立外层 CRC。 */
static uint32_t TestSafetyRuntimeOwner_CalculateBindingCrcOracle(
    const SafetyRuntimeOwnerCandidateBinding *binding)
{
    uint8_t bytes[TEST_OWNER_BINDING_CRC_BYTE_COUNT] = {0};
    size_t offset = 0U;

    bytes[offset] = (uint8_t)'S';
    offset++;
    bytes[offset] = (uint8_t)'R';
    offset++;
    bytes[offset] = (uint8_t)'O';
    offset++;
    bytes[offset] = (uint8_t)'1';
    offset++;
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, binding->schema_version);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, binding->struct_size);
    TestSafetyRuntimeOwner_AppendU64Le(
        bytes, &offset, binding->boot_incarnation_id);
    TestSafetyRuntimeOwner_AppendU64Le(
        bytes, &offset, binding->safety_session_epoch_id);
    TestSafetyRuntimeOwner_AppendU64Le(
        bytes, &offset, binding->runtime_generation);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, binding->time_domain_id);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, binding->config_generation);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, binding->config_crc32c);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, binding->captured_runtime_state_crc32c);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, binding->captured_frozen_config_crc32c);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, binding->captured_runtime_logical_crc32c);

    if (offset != sizeof(bytes)) {
        return 0U;
    }
    return TestSafetyRuntimeOwner_CalculateCrc32c(bytes, sizeof(bytes));
}

/* 按冻结的 SRA2 字段顺序构造一百零四字节并计算独立票据 CRC。 */
static uint32_t TestSafetyRuntimeOwner_CalculateActionTicketCrcOracle(
    const SafetyRuntimeOwnerCandidateActionTicket *ticket)
{
    uint8_t bytes[TEST_OWNER_ACTION_TICKET_CRC_BYTE_COUNT] = {0};
    size_t offset = 0U;

    bytes[offset] = (uint8_t)'S';
    offset++;
    bytes[offset] = (uint8_t)'R';
    offset++;
    bytes[offset] = (uint8_t)'A';
    offset++;
    bytes[offset] = (uint8_t)'2';
    offset++;
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, ticket->schema_version);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, ticket->struct_size);
    TestSafetyRuntimeOwner_AppendU64Le(
        bytes, &offset, ticket->boot_incarnation_id);
    TestSafetyRuntimeOwner_AppendU64Le(
        bytes, &offset, ticket->safety_session_epoch_id);
    TestSafetyRuntimeOwner_AppendU64Le(
        bytes, &offset, ticket->runtime_generation);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, ticket->time_domain_id);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, ticket->config_generation);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, ticket->config_crc32c);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, ticket->action_type);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, ticket->action_id);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, ticket->direction);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, ticket->speed_x100);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, ticket->frequency_hz_x1000);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, ticket->sample_counter);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, (uint32_t)ticket->position_01mm);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, ticket->fault_reason);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, ticket->external_fault_code);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, ticket->source_input_crc32c);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, ticket->position_value_crc32c);
    TestSafetyRuntimeOwner_AppendU32Le(
        bytes, &offset, ticket->retry_generation);
    TestSafetyRuntimeOwner_AppendU64Le(
        bytes, &offset, ticket->input_consume_deadline_ms);

    if (offset != sizeof(bytes)) {
        return 0U;
    }
    return TestSafetyRuntimeOwner_CalculateCrc32c(bytes, sizeof(bytes));
}

/* 用独立 oracle 重封主机故障注入票据。 */
static void TestSafetyRuntimeOwner_SealActionTicketOracle(
    SafetyRuntimeOwnerCandidateActionTicket *ticket)
{
    ticket->ticket_crc32c =
        TestSafetyRuntimeOwner_CalculateActionTicketCrcOracle(ticket);
    ticket->ticket_crc32c_inverse = ~ticket->ticket_crc32c;
}

/* 逐字节比较同一对象调用前后的表示，包含其填充区域。 */
static bool TestSafetyRuntimeOwner_BytesEqual(
    const unsigned char *first,
    const unsigned char *second,
    size_t object_size)
{
    size_t index;

    for (index = 0U; index < object_size; index++) {
        if (first[index] != second[index]) {
            return false;
        }
    }
    return true;
}

/* 两个对象表示都只通过字符类型读取。 */
#define TestSafetyRuntimeOwner_ObjectRepresentationsEqual(              \
    first_object_, second_object_, object_size_)                         \
    TestSafetyRuntimeOwner_BytesEqual(                                   \
        (const unsigned char *)(first_object_),                          \
        (const unsigned char *)(second_object_),                         \
        (object_size_))

/* 按逻辑字段比较两份定频配置，避免依赖对象填充表示。 */
static bool TestSafetyRuntimeOwner_FixedConfigsEqual(
    const SafetyFixedFrequencyConfig *first,
    const SafetyFixedFrequencyConfig *second)
{
    return
        (first->target_frequency_hz_x1000 ==
         second->target_frequency_hz_x1000) &&
        (first->deadband_hz_x1000 == second->deadband_hz_x1000) &&
        (first->min_speed_x100 == second->min_speed_x100) &&
        (first->max_speed_x100 == second->max_speed_x100) &&
        (first->error_full_scale_hz_x1000 ==
         second->error_full_scale_hz_x1000) &&
        (first->stable_sample_count == second->stable_sample_count);
}

/* 按逻辑字段比较两份运行配置。 */
static bool TestSafetyRuntimeOwner_RuntimeConfigsEqual(
    const SafetyRuntimeConfig *first,
    const SafetyRuntimeConfig *second)
{
    return TestSafetyRuntimeOwner_FixedConfigsEqual(
               &first->fixed_frequency,
               &second->fixed_frequency) &&
           (first->action_timeout_ms == second->action_timeout_ms) &&
           (first->sample_timeout_ms == second->sample_timeout_ms) &&
           (first->result_timeout_ms == second->result_timeout_ms) &&
           (first->maximum_sample_age_ms == second->maximum_sample_age_ms) &&
           (first->maximum_sample_counter_delta ==
            second->maximum_sample_counter_delta) &&
           (first->minimum_position_01mm == second->minimum_position_01mm) &&
           (first->maximum_position_01mm == second->maximum_position_01mm);
}

/* 按逻辑字段比较两份定频算法状态。 */
static bool TestSafetyRuntimeOwner_FixedStatesEqual(
    const SafetyFixedFrequencyState *first,
    const SafetyFixedFrequencyState *second)
{
    return (first->last_sample_counter == second->last_sample_counter) &&
           (first->stable_sample_count == second->stable_sample_count) &&
           (first->sample_seen == second->sample_seen) &&
           (first->result_valid == second->result_valid);
}

/* 按全部公开逻辑字段比较两份运行核状态。 */
static bool TestSafetyRuntimeOwner_RuntimesEqual(
    const SafetyRuntime *first,
    const SafetyRuntime *second)
{
    return TestSafetyRuntimeOwner_RuntimeConfigsEqual(
               &first->config,
               &second->config) &&
           TestSafetyRuntimeOwner_FixedStatesEqual(
               &first->fixed_frequency_state,
               &second->fixed_frequency_state) &&
           (first->state == second->state) &&
           (first->fault_reason == second->fault_reason) &&
           (first->pending_action == second->pending_action) &&
           (first->motion_direction == second->motion_direction) &&
           (first->pending_direction == second->pending_direction) &&
           (first->stop_purpose == second->stop_purpose) &&
           (first->last_now_ms == second->last_now_ms) &&
           (first->pending_started_ms == second->pending_started_ms) &&
           (first->pending_deadline_ms == second->pending_deadline_ms) &&
           (first->sample_wait_started_ms == second->sample_wait_started_ms) &&
           (first->last_sample_origin_ms == second->last_sample_origin_ms) &&
           (first->sample_deadline_ms == second->sample_deadline_ms) &&
           (first->result_search_started_ms ==
            second->result_search_started_ms) &&
           (first->result_deadline_ms == second->result_deadline_ms) &&
           (first->sample_barrier_time_ms ==
            second->sample_barrier_time_ms) &&
           (first->last_action_id == second->last_action_id) &&
           (first->pending_action_id == second->pending_action_id) &&
           (first->pending_timeout_ms == second->pending_timeout_ms) &&
           (first->pending_speed_x100 == second->pending_speed_x100) &&
           (first->last_observed_sample_counter ==
            second->last_observed_sample_counter) &&
           (first->sample_barrier_counter == second->sample_barrier_counter) &&
           (first->external_fault_code == second->external_fault_code) &&
           (first->frozen_config_crc32c == second->frozen_config_crc32c) &&
           (first->last_action_id_inverse ==
            second->last_action_id_inverse) &&
           (first->runtime_state_crc32c == second->runtime_state_crc32c) &&
           (first->time_initialized == second->time_initialized) &&
           (first->config_valid == second->config_valid) &&
           (first->sensor_active == second->sensor_active) &&
           (first->result_published == second->result_published) &&
           (first->result_invalidation_required ==
            second->result_invalidation_required) &&
           (first->cancel_requested == second->cancel_requested) &&
           (first->sample_observed == second->sample_observed) &&
           (first->sample_barrier_valid == second->sample_barrier_valid);
}

/* 按全部逻辑字段比较两份运行核动作。 */
static bool TestSafetyRuntimeOwner_ActionsEqual(
    const SafetyRuntimeAction *first,
    const SafetyRuntimeAction *second)
{
    return (first->type == second->type) &&
           (first->action_id == second->action_id) &&
           (first->direction == second->direction) &&
           (first->speed_x100 == second->speed_x100) &&
           (first->frequency_hz_x1000 == second->frequency_hz_x1000) &&
           (first->sample_counter == second->sample_counter) &&
           (first->position_01mm == second->position_01mm) &&
           (first->fault_reason == second->fault_reason) &&
           (first->external_fault_code == second->external_fault_code);
}

/* 按全部逻辑字段比较两份方式 5 转换。 */
static bool TestSafetyRuntimeOwner_TransitionsEqual(
    const SafetyFixedFrequencyTransition *first,
    const SafetyFixedFrequencyTransition *second)
{
    return (first->current_state.last_sample_counter ==
            second->current_state.last_sample_counter) &&
           (first->current_state.stable_sample_count ==
            second->current_state.stable_sample_count) &&
           (first->current_state.sample_seen ==
            second->current_state.sample_seen) &&
           (first->current_state.result_valid ==
            second->current_state.result_valid) &&
           (first->input.current_frequency_hz_x1000 ==
            second->input.current_frequency_hz_x1000) &&
           (first->input.sample_counter == second->input.sample_counter) &&
           (first->input.active_direction ==
            second->input.active_direction) &&
           (first->next_state.last_sample_counter ==
            second->next_state.last_sample_counter) &&
           (first->next_state.stable_sample_count ==
            second->next_state.stable_sample_count) &&
           (first->next_state.sample_seen ==
            second->next_state.sample_seen) &&
           (first->next_state.result_valid ==
            second->next_state.result_valid) &&
           (first->control.action == second->control.action) &&
           (first->control.desired_direction ==
            second->control.desired_direction) &&
           (first->control.requested_speed_x100 ==
            second->control.requested_speed_x100) &&
           (first->control.frequency_error_hz_x1000 ==
            second->control.frequency_error_hz_x1000) &&
           (first->control.stable_sample_count ==
            second->control.stable_sample_count) &&
           (first->control.inside_deadband ==
            second->control.inside_deadband) &&
           (first->control.result_valid == second->control.result_valid);
}

/* 比较 Tick 原始观测；无 Step 时两个对象必须同时保持规范零值。 */
static bool TestSafetyRuntimeOwner_ObservationsEqual(
    const SafetyRuntimeTickObservation *first,
    const SafetyRuntimeTickObservation *second)
{
    bool equal = (first->transition_valid == second->transition_valid) &&
                 (first->reserved_zero == second->reserved_zero);

    if (equal && (first->transition_valid != 0U)) {
        equal = TestSafetyRuntimeOwner_TransitionsEqual(
            &first->transition, &second->transition);
    } else if (equal) {
        equal = TestSafetyRuntimeOwner_IsZero(
                    &first->transition, sizeof(first->transition)) &&
                TestSafetyRuntimeOwner_IsZero(
                    &second->transition, sizeof(second->transition));
    } else {
        /* 标志不一致时保持失败。 */
    }

    return equal;
}

/* 按全部固定字段比较两份动作票据。 */
static bool TestSafetyRuntimeOwner_ActionTicketsEqual(
    const SafetyRuntimeOwnerCandidateActionTicket *first,
    const SafetyRuntimeOwnerCandidateActionTicket *second)
{
    return (first->schema_version == second->schema_version) &&
           (first->struct_size == second->struct_size) &&
           (first->ticket_crc32c == second->ticket_crc32c) &&
           (first->ticket_crc32c_inverse ==
            second->ticket_crc32c_inverse) &&
           (first->boot_incarnation_id == second->boot_incarnation_id) &&
           (first->safety_session_epoch_id ==
            second->safety_session_epoch_id) &&
           (first->runtime_generation == second->runtime_generation) &&
           (first->retry_generation == second->retry_generation) &&
           (first->time_domain_id == second->time_domain_id) &&
           (first->config_generation == second->config_generation) &&
           (first->config_crc32c == second->config_crc32c) &&
           (first->action_type == second->action_type) &&
           (first->action_id == second->action_id) &&
           (first->direction == second->direction) &&
           (first->speed_x100 == second->speed_x100) &&
           (first->frequency_hz_x1000 == second->frequency_hz_x1000) &&
           (first->sample_counter == second->sample_counter) &&
           (first->position_01mm == second->position_01mm) &&
           (first->fault_reason == second->fault_reason) &&
           (first->external_fault_code == second->external_fault_code) &&
           (first->source_input_crc32c == second->source_input_crc32c) &&
           (first->position_value_crc32c ==
            second->position_value_crc32c) &&
           (first->input_consume_deadline_ms ==
            second->input_consume_deadline_ms);
}

/* 按全部逻辑字段比较两份 owner 绑定。 */
static bool TestSafetyRuntimeOwner_BindingsEqual(
    const SafetyRuntimeOwnerCandidateBinding *first,
    const SafetyRuntimeOwnerCandidateBinding *second)
{
    return (first->schema_version == second->schema_version) &&
           (first->struct_size == second->struct_size) &&
           (first->state_crc32c == second->state_crc32c) &&
           (first->state_crc32c_inverse == second->state_crc32c_inverse) &&
           (first->boot_incarnation_id == second->boot_incarnation_id) &&
           (first->safety_session_epoch_id ==
            second->safety_session_epoch_id) &&
           (first->time_domain_id == second->time_domain_id) &&
           (first->config_generation == second->config_generation) &&
           (first->config_crc32c == second->config_crc32c) &&
           (first->runtime_generation == second->runtime_generation) &&
           (first->captured_runtime_state_crc32c ==
            second->captured_runtime_state_crc32c) &&
           (first->captured_frozen_config_crc32c ==
            second->captured_frozen_config_crc32c) &&
           (first->captured_runtime_logical_crc32c ==
            second->captured_runtime_logical_crc32c);
}

/* 按逻辑字段比较两份完整 owner 状态。 */
static bool TestSafetyRuntimeOwner_StatesEqual(
    const SafetyRuntimeOwnerCandidateState *first,
    const SafetyRuntimeOwnerCandidateState *second)
{
    return TestSafetyRuntimeOwner_RuntimesEqual(
               &first->runtime,
               &second->runtime) &&
           TestSafetyRuntimeOwner_BindingsEqual(
               &first->binding,
               &second->binding);
}

/* 按逻辑字段比较两份原子提交输出。 */
static bool TestSafetyRuntimeOwner_AdvancesEqual(
    const SafetyRuntimeOwnerCandidateAdvance *first,
    const SafetyRuntimeOwnerCandidateAdvance *second)
{
    return TestSafetyRuntimeOwner_StatesEqual(
               &first->next_state,
               &second->next_state) &&
           TestSafetyRuntimeOwner_ActionsEqual(
               &first->action,
               &second->action) &&
           TestSafetyRuntimeOwner_ObservationsEqual(
               &first->observation,
               &second->observation) &&
           TestSafetyRuntimeOwner_ActionTicketsEqual(
               &first->action_ticket,
               &second->action_ticket);
}

/* 验证成功状态携带指定身份、代际及运行核完整性摘要。 */
static bool TestSafetyRuntimeOwner_BindingMatches(
    const SafetyRuntimeOwnerCandidateState *state,
    const SafetyRuntimeOwnerCandidateContext *context,
    uint64_t generation)
{
    const SafetyRuntimeOwnerCandidateBinding *binding = &state->binding;

    return
        (binding->schema_version ==
         SAFETY_RUNTIME_OWNER_CANDIDATE_SCHEMA_VERSION) &&
        (binding->struct_size ==
         SAFETY_RUNTIME_OWNER_CANDIDATE_BINDING_SIZE) &&
        (binding->state_crc32c_inverse == ~binding->state_crc32c) &&
        (binding->boot_incarnation_id == context->boot_incarnation_id) &&
        (binding->safety_session_epoch_id ==
         context->safety_session_epoch_id) &&
        (binding->time_domain_id == context->time_domain_id) &&
        (binding->config_generation == context->config_generation) &&
        (binding->config_crc32c == context->config_crc32c) &&
        (binding->runtime_generation == generation) &&
        (binding->captured_runtime_state_crc32c ==
         state->runtime.runtime_state_crc32c) &&
        (binding->captured_frozen_config_crc32c ==
         state->runtime.frozen_config_crc32c) &&
        (binding->captured_runtime_logical_crc32c ==
         TestSafetyRuntimeOwner_CalculateRuntimeLogicalCrcOracle(
             &state->runtime));
}

/*
 * 执行一次应提交 Tick，并与直接调用 SafetyRuntime_Tick 的独立 oracle 比较。
 * 调用成功后返回完整 next state 和动作，供调用者继续同一代际链。
 */
static uint32_t TestSafetyRuntimeOwner_ExpectCommitted(
    const SafetyRuntimeOwnerCandidateContext *context,
    uint64_t expected_generation,
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetyRuntimeEvent *event,
    SafetyRuntimeOwnerCandidateResult expected_owner_result,
    SafetyRuntimeResult expected_runtime_result,
    SafetyRuntimeOwnerCandidateAdvance *out_advance)
{
    SafetyRuntimeOwnerCandidateContext context_before;
    SafetyRuntimeOwnerCandidateState state_before;
    SafetyRuntimeEvent event_before;
    SafetyRuntime oracle_runtime;
    SafetyRuntimeAction oracle_action;
    SafetyRuntimeTickObservation oracle_observation;
    SafetyRuntimeOwnerCandidateAdvance advance;
    SafetyRuntimeResult runtime_result;
    SafetyRuntimeOwnerCandidateResult owner_result;

    (void)memcpy(&context_before, context, sizeof(context_before));
    (void)memcpy(&state_before, current_state, sizeof(state_before));
    (void)memcpy(&event_before, event, sizeof(event_before));
    (void)memset(&oracle_runtime, 0xA5, sizeof(oracle_runtime));
    (void)memset(&oracle_action, 0xA5, sizeof(oracle_action));
    (void)memset(&oracle_observation, 0xA5, sizeof(oracle_observation));
    runtime_result = SafetyRuntime_TickObserved(
        &current_state->runtime,
        event,
        &oracle_runtime,
        &oracle_action,
        &oracle_observation);
    TEST_CHECK(runtime_result == expected_runtime_result);

    (void)memset(&advance, 0xA5, sizeof(advance));
    owner_result = SafetyRuntimeOwnerCandidate_Tick(
        context,
        expected_generation,
        current_state,
        event,
        &advance);
    TEST_CHECK(owner_result == expected_owner_result);
    TEST_CHECK(TestSafetyRuntimeOwner_RuntimesEqual(
        &advance.next_state.runtime,
        &oracle_runtime));
    TEST_CHECK(TestSafetyRuntimeOwner_ActionsEqual(
        &advance.action,
        &oracle_action));
    TEST_CHECK(TestSafetyRuntimeOwner_ObservationsEqual(
        &advance.observation,
        &oracle_observation));
    if (advance.action.type == SAFETY_RUNTIME_ACTION_NONE) {
        TEST_CHECK(TestSafetyRuntimeOwner_IsZero(
            &advance.action_ticket,
            sizeof(advance.action_ticket)));
    } else {
        TEST_CHECK(advance.action_ticket.schema_version ==
                   SAFETY_RUNTIME_OWNER_CANDIDATE_ACTION_TICKET_SCHEMA_VERSION);
        TEST_CHECK(advance.action_ticket.struct_size ==
                   SAFETY_RUNTIME_OWNER_CANDIDATE_ACTION_TICKET_SIZE);
        TEST_CHECK(advance.action_ticket.boot_incarnation_id ==
                   context->boot_incarnation_id);
        TEST_CHECK(advance.action_ticket.safety_session_epoch_id ==
                   context->safety_session_epoch_id);
        TEST_CHECK(advance.action_ticket.runtime_generation ==
                   expected_generation + UINT64_C(1));
        TEST_CHECK(advance.action_ticket.retry_generation ==
                   SAFETY_RUNTIME_OWNER_CANDIDATE_INITIAL_RETRY_GENERATION);
        TEST_CHECK(advance.action_ticket.time_domain_id ==
                   context->time_domain_id);
        TEST_CHECK(advance.action_ticket.config_generation ==
                   context->config_generation);
        TEST_CHECK(advance.action_ticket.config_crc32c ==
                   context->config_crc32c);
        TEST_CHECK(advance.action_ticket.action_type ==
                   (uint32_t)advance.action.type);
        TEST_CHECK(advance.action_ticket.action_id ==
                   advance.action.action_id);
        TEST_CHECK(advance.action_ticket.direction ==
                   (uint32_t)advance.action.direction);
        TEST_CHECK(advance.action_ticket.speed_x100 ==
                   advance.action.speed_x100);
        TEST_CHECK(advance.action_ticket.frequency_hz_x1000 ==
                   advance.action.frequency_hz_x1000);
        TEST_CHECK(advance.action_ticket.sample_counter ==
                   advance.action.sample_counter);
        TEST_CHECK(advance.action_ticket.position_01mm ==
                   advance.action.position_01mm);
        TEST_CHECK(advance.action_ticket.fault_reason ==
                   (uint32_t)advance.action.fault_reason);
        TEST_CHECK(advance.action_ticket.external_fault_code ==
                   advance.action.external_fault_code);
        TEST_CHECK(advance.action_ticket.source_input_crc32c == 0U);
        TEST_CHECK(advance.action_ticket.position_value_crc32c == 0U);
        TEST_CHECK(advance.action_ticket.input_consume_deadline_ms ==
                   UINT64_C(0));
        TEST_CHECK(advance.action_ticket.ticket_crc32c_inverse ==
                   ~advance.action_ticket.ticket_crc32c);
        TEST_CHECK(TestSafetyRuntimeOwner_CalculateActionTicketCrcOracle(
                       &advance.action_ticket) ==
                   advance.action_ticket.ticket_crc32c);
    }
    TEST_CHECK(TestSafetyRuntimeOwner_BindingMatches(
        &advance.next_state,
        context,
        expected_generation + UINT64_C(1)));
    TEST_CHECK(TestSafetyRuntimeOwner_ObjectRepresentationsEqual(
        context,
        &context_before,
        sizeof(context_before)));
    TEST_CHECK(TestSafetyRuntimeOwner_ObjectRepresentationsEqual(
        current_state,
        &state_before,
        sizeof(state_before)));
    TEST_CHECK(TestSafetyRuntimeOwner_ObjectRepresentationsEqual(
        event,
        &event_before,
        sizeof(event_before)));
    *out_advance = advance;
    return 0U;
}

/* 执行一次前置拒绝 Tick，验证输出清零且三个输入逐字节保持。 */
static uint32_t TestSafetyRuntimeOwner_ExpectRejected(
    const SafetyRuntimeOwnerCandidateContext *context,
    uint64_t expected_generation,
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetyRuntimeEvent *event,
    SafetyRuntimeOwnerCandidateResult expected_result)
{
    SafetyRuntimeOwnerCandidateContext context_before;
    SafetyRuntimeOwnerCandidateState state_before;
    SafetyRuntimeEvent event_before;
    SafetyRuntimeOwnerCandidateAdvance advance;

    (void)memcpy(&context_before, context, sizeof(context_before));
    (void)memcpy(&state_before, current_state, sizeof(state_before));
    (void)memcpy(&event_before, event, sizeof(event_before));
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_Tick(
                   context,
                   expected_generation,
                   current_state,
                   event,
                   &advance) == expected_result);
    TEST_CHECK(TestSafetyRuntimeOwner_IsZero(&advance, sizeof(advance)));
    TEST_CHECK(TestSafetyRuntimeOwner_ObjectRepresentationsEqual(
        context,
        &context_before,
        sizeof(context_before)));
    TEST_CHECK(TestSafetyRuntimeOwner_ObjectRepresentationsEqual(
        current_state,
        &state_before,
        sizeof(state_before)));
    TEST_CHECK(TestSafetyRuntimeOwner_ObjectRepresentationsEqual(
        event,
        &event_before,
        sizeof(event_before)));
    return 0U;
}

/* 验证 Init 与核心初始化 oracle、固定起点、身份有效域和零输出合同。 */
static uint32_t TestSafetyRuntimeOwner_InitAndContextValidation(void)
{
    SafetyRuntimeOwnerCandidateContext context =
        TestSafetyRuntimeOwner_MakeContext();
    SafetyRuntimeOwnerCandidateContext invalid_contexts[9];
    SafetyRuntimeOwnerCandidateContext context_before;
    SafetyRuntimeOwnerCandidateState state;
    SafetyRuntime direct_runtime;
    size_t index;

    for (index = 0U;
         index < (sizeof(invalid_contexts) / sizeof(invalid_contexts[0]));
         index++) {
        invalid_contexts[index] = context;
    }
    invalid_contexts[0].boot_incarnation_id = UINT64_C(0);
    invalid_contexts[1].boot_incarnation_id = UINT64_MAX;
    invalid_contexts[2].safety_session_epoch_id = UINT64_C(0);
    invalid_contexts[3].safety_session_epoch_id = UINT64_MAX;
    invalid_contexts[4].time_domain_id = UINT32_C(0);
    invalid_contexts[5].time_domain_id = UINT32_MAX;
    invalid_contexts[6].config_generation = UINT32_C(0);
    invalid_contexts[7].config_generation = UINT32_MAX;
    invalid_contexts[8].reserved_zero = UINT32_C(1);

    (void)memcpy(&context_before, &context, sizeof(context_before));
    (void)memset(&state, 0xA5, sizeof(state));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(
                   &context,
                   &state) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    TEST_CHECK(SafetyRuntime_Init(&direct_runtime) == SAFETY_RUNTIME_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeOwner_RuntimesEqual(
        &state.runtime,
        &direct_runtime));
    TEST_CHECK(TestSafetyRuntimeOwner_BindingMatches(
        &state,
        &context,
        TEST_OWNER_INITIAL_GENERATION));
    TEST_CHECK(state.binding.state_crc32c ==
               TEST_OWNER_INITIAL_BINDING_CRC32C);
    TEST_CHECK(state.binding.captured_runtime_logical_crc32c ==
               TEST_OWNER_INITIAL_RUNTIME_LOGICAL_CRC32C);
    TEST_CHECK(TestSafetyRuntimeOwner_CalculateBindingCrcOracle(
                   &state.binding) == TEST_OWNER_INITIAL_BINDING_CRC32C);
    TEST_CHECK(TestSafetyRuntimeOwner_ObjectRepresentationsEqual(
        &context,
        &context_before,
        sizeof(context)));

    for (index = 0U;
         index < (sizeof(invalid_contexts) / sizeof(invalid_contexts[0]));
         index++) {
        (void)memset(&state, 0xA5, sizeof(state));
        TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(
                       &invalid_contexts[index],
                       &state) ==
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_CONTEXT_INVALID);
        TEST_CHECK(TestSafetyRuntimeOwner_IsZero(&state, sizeof(state)));
    }
    return 0U;
}

/* 验证启动和动作回执均只提交一次代际，并与运行核 oracle 一致。 */
static uint32_t TestSafetyRuntimeOwner_NormalCommitChain(void)
{
    SafetyRuntimeOwnerCandidateContext context =
        TestSafetyRuntimeOwner_MakeContext();
    SafetyRuntimeOwnerCandidateState state;
    SafetyRuntimeOwnerCandidateAdvance advance;
    SafetyRuntimeOwnerCandidateActionTicket action_ticket;
    SafetyRuntimeOwnerCandidateCompletionFact completion_fact;
    SafetyRuntimeEvent event;
    uint64_t generation = TEST_OWNER_INITIAL_GENERATION;

    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(
                   &context,
                   &state) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    event = TestSafetyRuntimeOwner_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED,
        UINT64_C(100));
    event.start_config = SafetyTest_MakeRuntimeConfig();
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectCommitted(
                   &context,
                   generation,
                   &state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK,
                   SAFETY_RUNTIME_RESULT_OK,
                   &advance) == 0U);
    TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_SENSOR_START);
    TEST_CHECK(advance.action.action_id != 0U);
    TEST_CHECK(advance.action_ticket.ticket_crc32c ==
               TEST_OWNER_INITIAL_ACTION_TICKET_CRC32C);
    TEST_CHECK(advance.next_state.runtime.state ==
               SAFETY_RUNTIME_STATE_ENTERING);
    action_ticket = advance.action_ticket;
    state = advance.next_state;
    generation += UINT64_C(1);

    completion_fact =
        TestSafetyRuntimeOwner_MakeCompletionFact(
            &action_ticket, UINT64_C(101));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
                   &state,
                   &action_ticket,
                   &completion_fact,
                   &event) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectCommitted(
                   &context,
                   generation,
                   &state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK,
                   SAFETY_RUNTIME_RESULT_OK,
                   &advance) == 0U);
    TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_NONE);
    TEST_CHECK(advance.next_state.runtime.state ==
               SAFETY_RUNTIME_STATE_SEARCHING);
    TEST_CHECK(advance.next_state.binding.runtime_generation ==
               generation + UINT64_C(1));
    return 0U;
}

/* 建立一份正在等待 SENSOR_START 回执的 owner 状态和同轮票据。 */
static uint32_t TestSafetyRuntimeOwner_MakePendingStart(
    const SafetyRuntimeOwnerCandidateContext *context,
    uint32_t idle_tick_count,
    SafetyRuntimeOwnerCandidateState *out_state,
    SafetyRuntimeOwnerCandidateActionTicket *out_ticket)
{
    SafetyRuntimeOwnerCandidateState state;
    SafetyRuntimeOwnerCandidateAdvance advance;
    SafetyRuntimeEvent event;
    uint64_t generation = TEST_OWNER_INITIAL_GENERATION;
    uint32_t tick_index;

    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(context, &state) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    for (tick_index = 0U; tick_index < idle_tick_count; tick_index++) {
        event = TestSafetyRuntimeOwner_MakeEvent(
            SAFETY_RUNTIME_EVENT_NONE,
            (uint64_t)tick_index);
        TEST_CHECK(TestSafetyRuntimeOwner_ExpectCommitted(
                       context,
                       generation,
                       &state,
                       &event,
                       SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK,
                       SAFETY_RUNTIME_RESULT_OK,
                       &advance) == 0U);
        TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_NONE);
        state = advance.next_state;
        generation++;
    }

    event = TestSafetyRuntimeOwner_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED,
        UINT64_C(100));
    event.start_config = SafetyTest_MakeRuntimeConfig();
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectCommitted(
                   context,
                   generation,
                   &state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK,
                   SAFETY_RUNTIME_RESULT_OK,
                   &advance) == 0U);
    TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_SENSOR_START);
    *out_state = advance.next_state;
    *out_ticket = advance.action_ticket;
    return 0U;
}

/* 沿真实方式 5 顺序推进到未绑定输入证据的 RESULT_PUBLISH 待决点。 */
static uint32_t TestSafetyRuntimeOwner_MakePendingResult(
    const SafetyRuntimeOwnerCandidateContext *context,
    SafetyRuntimeOwnerCandidateState *out_state,
    SafetyRuntimeOwnerCandidateActionTicket *out_ticket)
{
    SafetyRuntimeOwnerCandidateState state;
    SafetyRuntimeOwnerCandidateAdvance advance;
    SafetyRuntimeOwnerCandidateActionTicket ticket;
    SafetyRuntimeOwnerCandidateCompletionFact fact;
    SafetyRuntimeEvent event;
    uint64_t generation = TEST_OWNER_INITIAL_GENERATION;
    uint32_t sample_counter;

    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(context, &state) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    event = TestSafetyRuntimeOwner_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED,
        UINT64_C(1000));
    event.start_config = SafetyTest_MakeRuntimeConfig();
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectCommitted(
                   context,
                   generation,
                   &state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK,
                   SAFETY_RUNTIME_RESULT_OK,
                   &advance) == 0U);
    TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_SENSOR_START);
    state = advance.next_state;
    ticket = advance.action_ticket;
    generation++;

    fact = TestSafetyRuntimeOwner_MakeCompletionFact(
        &ticket, UINT64_C(1001));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
                   &state, &ticket, &fact, &event) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectCommitted(
                   context,
                   generation,
                   &state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK,
                   SAFETY_RUNTIME_RESULT_OK,
                   &advance) == 0U);
    state = advance.next_state;
    generation++;

    event = TestSafetyRuntimeOwner_MakeEvent(
        SAFETY_RUNTIME_EVENT_SAMPLE_READY,
        UINT64_C(1002));
    event.sample.frequency_hz_x1000 =
        UINT32_C(5200000) + UINT32_C(15000) + UINT32_C(1);
    event.sample.sample_counter = UINT32_C(41);
    event.sample.position_01mm = 50000;
    event.sample.quality_ok = 1U;
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectCommitted(
                   context,
                   generation,
                   &state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK,
                   SAFETY_RUNTIME_RESULT_OK,
                   &advance) == 0U);
    TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_MOTION_MOVE);
    state = advance.next_state;
    ticket = advance.action_ticket;
    generation++;

    fact = TestSafetyRuntimeOwner_MakeMotionCompletionFact(
        &ticket, UINT64_C(1004));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
                   &state, &ticket, &fact, &event) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectCommitted(
                   context,
                   generation,
                   &state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK,
                   SAFETY_RUNTIME_RESULT_OK,
                   &advance) == 0U);
    state = advance.next_state;
    generation++;

    event = TestSafetyRuntimeOwner_MakeEvent(
        SAFETY_RUNTIME_EVENT_SAMPLE_READY,
        UINT64_C(1005));
    event.sample.frequency_hz_x1000 = UINT32_C(5200000);
    event.sample.sample_counter = UINT32_C(42);
    event.sample.position_01mm = 50000;
    event.sample.quality_ok = 1U;
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectCommitted(
                   context,
                   generation,
                   &state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK,
                   SAFETY_RUNTIME_RESULT_OK,
                   &advance) == 0U);
    TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_MOTION_STOP);
    state = advance.next_state;
    ticket = advance.action_ticket;
    generation++;

    fact = TestSafetyRuntimeOwner_MakeMotionCompletionFact(
        &ticket, UINT64_C(1007));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
                   &state, &ticket, &fact, &event) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectCommitted(
                   context,
                   generation,
                   &state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK,
                   SAFETY_RUNTIME_RESULT_OK,
                   &advance) == 0U);
    state = advance.next_state;
    generation++;

    for (sample_counter = UINT32_C(43);
         sample_counter <= UINT32_C(45);
         sample_counter++) {
        event = TestSafetyRuntimeOwner_MakeEvent(
            SAFETY_RUNTIME_EVENT_SAMPLE_READY,
            UINT64_C(965) + (uint64_t)sample_counter);
        event.sample.frequency_hz_x1000 = UINT32_C(5200000);
        event.sample.sample_counter = sample_counter;
        event.sample.position_01mm = 50000;
        event.sample.quality_ok = 1U;
        TEST_CHECK(TestSafetyRuntimeOwner_ExpectCommitted(
                       context,
                       generation,
                       &state,
                       &event,
                       SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK,
                       SAFETY_RUNTIME_RESULT_OK,
                       &advance) == 0U);
        state = advance.next_state;
        generation++;
        if (sample_counter < UINT32_C(45)) {
            TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_NONE);
        }
    }

    TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_RESULT_PUBLISH);
    TEST_CHECK(advance.action_ticket.source_input_crc32c == 0U);
    TEST_CHECK(advance.action_ticket.position_value_crc32c == 0U);
    TEST_CHECK(advance.action_ticket.input_consume_deadline_ms == UINT64_C(0));
    *out_state = state;
    *out_ticket = advance.action_ticket;
    return 0U;
}

/*
 * 验证票据绑定全部 owner 身份、签发代际和 pending action；监督空转不使
 * 仍待完成的票据失效，完成提交后同一票据不可重放。
 */
static uint32_t TestSafetyRuntimeOwner_ActionTicketCompletion(void)
{
    SafetyRuntimeOwnerCandidateContext context =
        TestSafetyRuntimeOwner_MakeContext();
    SafetyRuntimeOwnerCandidateContext changed_context;
    SafetyRuntimeOwnerCandidateState state;
    SafetyRuntimeOwnerCandidateState other_state;
    SafetyRuntimeOwnerCandidateAdvance advance;
    SafetyRuntimeOwnerCandidateActionTicket ticket;
    SafetyRuntimeOwnerCandidateActionTicket other_ticket;
    SafetyRuntimeOwnerCandidateActionTicket damaged_ticket;
    SafetyRuntimeOwnerCandidateCompletionFact fact;
    SafetyRuntimeEvent event;
    SafetyRuntimeEvent output;
    uint32_t field_index;

    TEST_CHECK(TestSafetyRuntimeOwner_MakePendingStart(
                   &context, 0U, &state, &ticket) == 0U);
    TEST_CHECK(ticket.ticket_crc32c ==
               TestSafetyRuntimeOwner_CalculateActionTicketCrcOracle(
                   &ticket));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_AdvanceActionTicketRetryGeneration(
                   &state,
                   &ticket,
                   &other_ticket) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK);
    TEST_CHECK(other_ticket.retry_generation ==
               ticket.retry_generation + UINT32_C(1));
    TEST_CHECK(other_ticket.ticket_crc32c ==
               TestSafetyRuntimeOwner_CalculateActionTicketCrcOracle(
                   &other_ticket));
    fact = TestSafetyRuntimeOwner_MakeCompletionFact(
        &other_ticket, UINT64_C(101));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
                   &state,
                   &ticket,
                   &fact,
                   &output) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_FACT_INVALID);
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
                   &state,
                   &other_ticket,
                   &fact,
                   &output) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK);

    damaged_ticket = ticket;
    damaged_ticket.retry_generation =
        SAFETY_RUNTIME_OWNER_CANDIDATE_MAX_NORMAL_RETRY_GENERATION;
    TestSafetyRuntimeOwner_SealActionTicketOracle(&damaged_ticket);
    (void)memset(&other_ticket, 0xA5, sizeof(other_ticket));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_AdvanceActionTicketRetryGeneration(
                   &state,
                   &damaged_ticket,
                   &other_ticket) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_RETRY_GENERATION_EXHAUSTED);
    TEST_CHECK(TestSafetyRuntimeOwner_IsZero(
        &other_ticket, sizeof(other_ticket)));

    for (field_index = 0U; field_index < 5U; field_index++) {
        changed_context = context;
        switch (field_index) {
            case 0U:
                changed_context.boot_incarnation_id++;
                break;
            case 1U:
                changed_context.safety_session_epoch_id++;
                break;
            case 2U:
                changed_context.time_domain_id++;
                break;
            case 3U:
                changed_context.config_generation++;
                break;
            case 4U:
                changed_context.config_crc32c++;
                break;
            default:
                return (uint32_t)__LINE__;
        }
        TEST_CHECK(TestSafetyRuntimeOwner_MakePendingStart(
                       &changed_context,
                       0U,
                       &other_state,
                       &other_ticket) == 0U);
        fact = TestSafetyRuntimeOwner_MakeCompletionFact(
            &ticket, UINT64_C(101));
        (void)memset(&output, 0xA5, sizeof(output));
        TEST_CHECK(SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
                       &state,
                       &other_ticket,
                       &fact,
                       &output) ==
                   SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_TICKET_MISMATCH);
        TEST_CHECK(TestSafetyRuntimeOwner_IsZero(&output, sizeof(output)));
    }

    TEST_CHECK(TestSafetyRuntimeOwner_MakePendingStart(
                   &context, 0U, &other_state, &other_ticket) == 0U);
    fact = TestSafetyRuntimeOwner_MakeCompletionFact(
        &ticket, UINT64_C(101));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
                   &other_state,
                   &other_ticket,
                   &fact,
                   &event) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectCommitted(
                   &context,
                   other_state.binding.runtime_generation,
                   &other_state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK,
                   SAFETY_RUNTIME_RESULT_OK,
                   &advance) == 0U);
    other_state = advance.next_state;
    event = TestSafetyRuntimeOwner_MakeEvent(
        SAFETY_RUNTIME_EVENT_SAMPLE_READY,
        UINT64_C(102));
    event.sample.frequency_hz_x1000 =
        UINT32_C(5200000) + UINT32_C(15000) + UINT32_C(1);
    event.sample.sample_counter = 1U;
    event.sample.position_01mm = 50000;
    event.sample.quality_ok = 1U;
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectCommitted(
                   &context,
                   other_state.binding.runtime_generation,
                   &other_state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK,
                   SAFETY_RUNTIME_RESULT_OK,
                   &advance) == 0U);
    TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_MOTION_MOVE);
    TEST_CHECK(advance.action.action_id == 2U);
    other_ticket = advance.action_ticket;
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
                   &state,
                   &other_ticket,
                   &fact,
                   &output) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_TICKET_MISMATCH);
    TEST_CHECK(TestSafetyRuntimeOwner_IsZero(&output, sizeof(output)));

    TEST_CHECK(TestSafetyRuntimeOwner_MakePendingStart(
                   &context, 1U, &other_state, &other_ticket) == 0U);
    TEST_CHECK(other_ticket.runtime_generation >
               state.binding.runtime_generation);
    fact = TestSafetyRuntimeOwner_MakeCompletionFact(
        &ticket, UINT64_C(101));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
                   &state,
                   &other_ticket,
                   &fact,
                   &output) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_TICKET_MISMATCH);
    TEST_CHECK(TestSafetyRuntimeOwner_IsZero(&output, sizeof(output)));

    damaged_ticket = ticket;
    damaged_ticket.action_id++;
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
                   &state,
                   &damaged_ticket,
                   &fact,
                   &output) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_TICKET_INVALID);
    TEST_CHECK(TestSafetyRuntimeOwner_IsZero(&output, sizeof(output)));

    fact.port_status =
        (uint32_t)SAFETY_RUNTIME_PORT_STATUS_UNSPECIFIED;
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
                   &state,
                   &ticket,
                   &fact,
                   &output) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_FACT_INVALID);
    TEST_CHECK(TestSafetyRuntimeOwner_IsZero(&output, sizeof(output)));

    fact = TestSafetyRuntimeOwner_MakeCompletionFact(
        &ticket, UINT64_C(101));
    fact.retry_generation++;
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
                   &state,
                   &ticket,
                   &fact,
                   &output) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_FACT_INVALID);
    TEST_CHECK(TestSafetyRuntimeOwner_IsZero(&output, sizeof(output)));

    event = TestSafetyRuntimeOwner_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        UINT64_C(100));
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectCommitted(
                   &context,
                   state.binding.runtime_generation,
                   &state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK,
                   SAFETY_RUNTIME_RESULT_OK,
                   &advance) == 0U);
    TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_NONE);
    state = advance.next_state;
    TEST_CHECK(ticket.runtime_generation < state.binding.runtime_generation);

    fact = TestSafetyRuntimeOwner_MakeCompletionFact(
        &ticket, UINT64_C(101));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
                   &state,
                   &ticket,
                   &fact,
                   &event) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK);
    TEST_CHECK(event.type == SAFETY_RUNTIME_EVENT_ACTION_COMPLETED);
    TEST_CHECK(event.action_id == ticket.action_id);
    TEST_CHECK(event.action_type ==
               (SafetyRuntimeActionType)ticket.action_type);
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectCommitted(
                   &context,
                   state.binding.runtime_generation,
                   &state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK,
                   SAFETY_RUNTIME_RESULT_OK,
                   &advance) == 0U);
    state = advance.next_state;

    TEST_CHECK(SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
                   &state,
                   &ticket,
                   &fact,
                   &output) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_TICKET_MISMATCH);
    TEST_CHECK(TestSafetyRuntimeOwner_IsZero(&output, sizeof(output)));
    return 0U;
}

/*
 * 验证结果票据只能由专用输入证据绑定，且不能绕过结果绑定层直接完成。
 * 失败的独立输出必须清零，与输入重叠时必须保持原票据。
 */
static uint32_t TestSafetyRuntimeOwner_ResultInputEvidenceBinding(void)
{
    SafetyRuntimeOwnerCandidateContext context =
        TestSafetyRuntimeOwner_MakeContext();
    SafetyRuntimeOwnerCandidateState result_state;
    SafetyRuntimeOwnerCandidateState start_state;
    SafetyRuntimeOwnerCandidateState damaged_state;
    SafetyRuntimeOwnerCandidateActionTicket unbound_ticket;
    SafetyRuntimeOwnerCandidateActionTicket bound_ticket;
    SafetyRuntimeOwnerCandidateActionTicket start_ticket;
    SafetyRuntimeOwnerCandidateActionTicket damaged_ticket;
    SafetyRuntimeOwnerCandidateActionTicket output;
    SafetyRuntimeOwnerCandidateActionTicket ticket_before;
    SafetyRuntimeOwnerCandidateCompletionFact fact;
    SafetyRuntimeEvent event;
    const uint32_t source_crc = UINT32_C(0x10293847);
    const uint32_t position_crc = UINT32_C(0xA1B2C3D4);
    const uint64_t consume_deadline_ms = UINT64_C(1020);

    TEST_CHECK(TestSafetyRuntimeOwner_MakePendingResult(
                   &context, &result_state, &unbound_ticket) == 0U);
    TEST_CHECK(SafetyRuntimeOwnerCandidate_ValidatePendingActionTicket(
                   &result_state, &unbound_ticket) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK);

    fact = TestSafetyRuntimeOwner_MakeCompletionFact(
        &unbound_ticket, UINT64_C(1011));
    (void)memset(&event, 0xA5, sizeof(event));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
                   &result_state,
                   &unbound_ticket,
                   &fact,
                   &event) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_FACT_INVALID);
    TEST_CHECK(TestSafetyRuntimeOwner_IsZero(&event, sizeof(event)));

    TEST_CHECK(SafetyRuntimeOwnerCandidate_BindResultInputEvidence(
                   &result_state,
                   &unbound_ticket,
                   source_crc,
                   position_crc,
                   consume_deadline_ms,
                   &bound_ticket) == 1U);
    TEST_CHECK(bound_ticket.source_input_crc32c == source_crc);
    TEST_CHECK(bound_ticket.position_value_crc32c == position_crc);
    TEST_CHECK(bound_ticket.input_consume_deadline_ms ==
               consume_deadline_ms);
    TEST_CHECK(bound_ticket.ticket_crc32c ==
               TestSafetyRuntimeOwner_CalculateActionTicketCrcOracle(
                   &bound_ticket));
    TEST_CHECK(bound_ticket.ticket_crc32c_inverse ==
               ~bound_ticket.ticket_crc32c);
    TEST_CHECK(SafetyRuntimeOwnerCandidate_ValidatePendingActionTicket(
                   &result_state, &bound_ticket) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK);

    fact = TestSafetyRuntimeOwner_MakeCompletionFact(
        &bound_ticket, UINT64_C(1011));
    (void)memset(&event, 0xA5, sizeof(event));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
                   &result_state,
                   &bound_ticket,
                   &fact,
                   &event) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_FACT_INVALID);
    TEST_CHECK(TestSafetyRuntimeOwner_IsZero(&event, sizeof(event)));

    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BindResultInputEvidence(
                   &result_state,
                   &bound_ticket,
                   source_crc,
                   position_crc,
                   consume_deadline_ms,
                   &output) == 0U);
    TEST_CHECK(TestSafetyRuntimeOwner_IsZero(&output, sizeof(output)));

    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BindResultInputEvidence(
                   &result_state,
                   &unbound_ticket,
                   source_crc,
                   position_crc,
                   UINT64_C(0),
                   &output) == 0U);
    TEST_CHECK(TestSafetyRuntimeOwner_IsZero(&output, sizeof(output)));

    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BindResultInputEvidence(
                   &result_state,
                   &unbound_ticket,
                   source_crc,
                   position_crc,
                   UINT64_MAX,
                   &output) == 0U);
    TEST_CHECK(TestSafetyRuntimeOwner_IsZero(&output, sizeof(output)));

    damaged_ticket = unbound_ticket;
    damaged_ticket.source_input_crc32c = source_crc;
    TestSafetyRuntimeOwner_SealActionTicketOracle(&damaged_ticket);
    TEST_CHECK(SafetyRuntimeOwnerCandidate_ValidatePendingActionTicket(
                   &result_state, &damaged_ticket) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_TICKET_INVALID);

    damaged_ticket = bound_ticket;
    damaged_ticket.position_value_crc32c ^= UINT32_C(1);
    TEST_CHECK(SafetyRuntimeOwnerCandidate_ValidatePendingActionTicket(
                   &result_state, &damaged_ticket) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_TICKET_INVALID);

    TEST_CHECK(TestSafetyRuntimeOwner_MakePendingStart(
                   &context, 0U, &start_state, &start_ticket) == 0U);
    fact = TestSafetyRuntimeOwner_MakeCompletionFact(
        &start_ticket, UINT64_MAX);
    (void)memset(&event, 0xA5, sizeof(event));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
                   &start_state,
                   &start_ticket,
                   &fact,
                   &event) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_FACT_INVALID);
    TEST_CHECK(TestSafetyRuntimeOwner_IsZero(&event, sizeof(event)));

    damaged_ticket = start_ticket;
    damaged_ticket.input_consume_deadline_ms = consume_deadline_ms;
    TestSafetyRuntimeOwner_SealActionTicketOracle(&damaged_ticket);
    TEST_CHECK(SafetyRuntimeOwnerCandidate_ValidatePendingActionTicket(
                   &start_state, &damaged_ticket) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_TICKET_INVALID);
    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BindResultInputEvidence(
                   &start_state,
                   &start_ticket,
                   source_crc,
                   position_crc,
                   consume_deadline_ms,
                   &output) == 0U);
    TEST_CHECK(TestSafetyRuntimeOwner_IsZero(&output, sizeof(output)));

    ticket_before = unbound_ticket;
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BindResultInputEvidence(
                   &result_state,
                   &unbound_ticket,
                   source_crc,
                   position_crc,
                   consume_deadline_ms,
                   &unbound_ticket) == 0U);
    TEST_CHECK(TestSafetyRuntimeOwner_ActionTicketsEqual(
        &unbound_ticket, &ticket_before));

    damaged_state = result_state;
    damaged_state.runtime.last_now_ms ^= UINT64_C(1);
    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BindResultInputEvidence(
                   &damaged_state,
                   &unbound_ticket,
                   source_crc,
                   position_crc,
                   consume_deadline_ms,
                   &output) == 0U);
    TEST_CHECK(TestSafetyRuntimeOwner_IsZero(&output, sizeof(output)));

    damaged_state = result_state;
    damaged_state.runtime.last_observed_sample_counter ^= UINT32_C(1);
    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BindResultInputEvidence(
                   &damaged_state,
                   &unbound_ticket,
                   source_crc,
                   position_crc,
                   consume_deadline_ms,
                   &output) == 0U);
    TEST_CHECK(TestSafetyRuntimeOwner_IsZero(&output, sizeof(output)));

    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BindResultInputEvidence(
                   NULL,
                   &unbound_ticket,
                   source_crc,
                   position_crc,
                   consume_deadline_ms,
                   &output) == 0U);
    TEST_CHECK(TestSafetyRuntimeOwner_IsZero(&output, sizeof(output)));
    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BindResultInputEvidence(
                   &result_state,
                   NULL,
                   source_crc,
                   position_crc,
                   consume_deadline_ms,
                   &output) == 0U);
    TEST_CHECK(TestSafetyRuntimeOwner_IsZero(&output, sizeof(output)));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BindResultInputEvidence(
                   &result_state,
                   &unbound_ticket,
                   source_crc,
                   position_crc,
                   consume_deadline_ms,
                   NULL) == 0U);
    return 0U;
}

/* 验证完整合法旧快照及未来代际均被外部 expected generation 拒绝。 */
static uint32_t TestSafetyRuntimeOwner_ReplayAndGenerationMismatch(void)
{
    SafetyRuntimeOwnerCandidateContext context =
        TestSafetyRuntimeOwner_MakeContext();
    SafetyRuntimeOwnerCandidateState old_state;
    SafetyRuntimeOwnerCandidateState current_state;
    SafetyRuntimeOwnerCandidateState damaged_state;
    SafetyRuntimeOwnerCandidateAdvance advance;
    SafetyRuntimeEvent event = TestSafetyRuntimeOwner_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        UINT64_C(1));
    uint64_t generation = TEST_OWNER_INITIAL_GENERATION;

    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(
                   &context,
                   &old_state) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectCommitted(
                   &context,
                   generation,
                   &old_state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK,
                   SAFETY_RUNTIME_RESULT_OK,
                   &advance) == 0U);
    current_state = advance.next_state;
    generation += UINT64_C(1);

    TEST_CHECK(TestSafetyRuntimeOwner_ExpectRejected(
                   &context,
                   generation,
                   &old_state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_GENERATION_MISMATCH) ==
               0U);
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectRejected(
                   &context,
                   generation + UINT64_C(1),
                   &current_state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_GENERATION_MISMATCH) ==
               0U);

    damaged_state = current_state;
    damaged_state.binding.runtime_generation += UINT64_C(1);
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectRejected(
                   &context,
                   generation,
                   &damaged_state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_STATE_INVALID) == 0U);
    return 0U;
}

/* 验证每个身份字段均参与匹配，保留字段非零则身份本身无效。 */
static uint32_t TestSafetyRuntimeOwner_ContextBinding(void)
{
    SafetyRuntimeOwnerCandidateContext context =
        TestSafetyRuntimeOwner_MakeContext();
    SafetyRuntimeOwnerCandidateContext changed;
    SafetyRuntimeOwnerCandidateState state;
    SafetyRuntimeEvent event = TestSafetyRuntimeOwner_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        UINT64_C(1));
    uint32_t field_index;

    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(
                   &context,
                   &state) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    for (field_index = 0U; field_index < UINT32_C(5); field_index++) {
        changed = context;
        switch (field_index) {
            case 0U:
                changed.boot_incarnation_id++;
                break;
            case 1U:
                changed.safety_session_epoch_id++;
                break;
            case 2U:
                changed.time_domain_id++;
                break;
            case 3U:
                changed.config_generation++;
                break;
            case 4U:
                changed.config_crc32c++;
                break;
            default:
                return (uint32_t)__LINE__;
        }
        TEST_CHECK(TestSafetyRuntimeOwner_ExpectRejected(
                       &changed,
                       TEST_OWNER_INITIAL_GENERATION,
                       &state,
                       &event,
                       SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_CONTEXT_MISMATCH) ==
                   0U);
    }

    changed = context;
    changed.reserved_zero = UINT32_C(1);
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectRejected(
                   &changed,
                   TEST_OWNER_INITIAL_GENERATION,
                   &state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_CONTEXT_INVALID) ==
               0U);
    return 0U;
}

/* 验证防御性终点禁止回绕；产品准入必须证明正常会话不可到达该值。 */
static uint32_t TestSafetyRuntimeOwner_GenerationExhaustion(void)
{
    SafetyRuntimeOwnerCandidateContext context =
        TestSafetyRuntimeOwner_MakeContext();
    SafetyRuntimeOwnerCandidateState state;
    SafetyRuntimeOwnerCandidateAdvance advance;
    SafetyRuntimeEvent event = TestSafetyRuntimeOwner_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        UINT64_C(1));
    const uint64_t penultimate_generation =
        SAFETY_RUNTIME_OWNER_CANDIDATE_MAX_NORMAL_GENERATION - UINT64_C(1);

    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(
                   &context,
                   &state) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    state.binding.runtime_generation = penultimate_generation;
    SafetyRuntimeOwnerCandidate_ValidationSeal(&state);
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectCommitted(
                   &context,
                   penultimate_generation,
                   &state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK,
                   SAFETY_RUNTIME_RESULT_OK,
                   &advance) == 0U);
    TEST_CHECK(advance.next_state.binding.runtime_generation ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_MAX_NORMAL_GENERATION);
    state = advance.next_state;
    event.now_ms++;
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectRejected(
                   &context,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_MAX_NORMAL_GENERATION,
                   &state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_GENERATION_EXHAUSTED) ==
               0U);

    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(
                   &context,
                   &state) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    state.binding.runtime_generation =
        SAFETY_RUNTIME_OWNER_CANDIDATE_MAX_NORMAL_GENERATION;
    SafetyRuntimeOwnerCandidate_ValidationSeal(&state);
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectRejected(
                   &context,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_MAX_NORMAL_GENERATION,
                   &state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_GENERATION_EXHAUSTED) ==
               0U);
    return 0U;
}

/*
 * 证明终点可留下待回执动作，故 EXHAUSTED 必须交给产品顶层硬故障处理。
 * 本用例只记录防御性交接边界，不宣称 owner 能在终点自行闭环。
 */
static uint32_t TestSafetyRuntimeOwner_NearTerminalHandoffBoundary(void)
{
    SafetyRuntimeOwnerCandidateContext context =
        TestSafetyRuntimeOwner_MakeContext();
    SafetyRuntimeOwnerCandidateState state;
    SafetyRuntimeOwnerCandidateAdvance advance;
    SafetyRuntimeEvent event;
    const uint64_t penultimate_generation =
        SAFETY_RUNTIME_OWNER_CANDIDATE_MAX_NORMAL_GENERATION - UINT64_C(1);

    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(
                   &context,
                   &state) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    state.binding.runtime_generation = penultimate_generation;
    SafetyRuntimeOwnerCandidate_ValidationSeal(&state);
    event = TestSafetyRuntimeOwner_MakeEvent(
        SAFETY_RUNTIME_EVENT_START_ACCEPTED,
        UINT64_C(100));
    event.start_config = SafetyTest_MakeRuntimeConfig();
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectCommitted(
                   &context,
                   penultimate_generation,
                   &state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK,
                   SAFETY_RUNTIME_RESULT_OK,
                   &advance) == 0U);
    TEST_CHECK(advance.next_state.binding.runtime_generation ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_MAX_NORMAL_GENERATION);
    TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_SENSOR_START);
    TEST_CHECK(advance.next_state.runtime.pending_action ==
               SAFETY_RUNTIME_ACTION_SENSOR_START);
    state = advance.next_state;
    event = TestSafetyRuntimeOwner_MakeEvent(
        SAFETY_RUNTIME_EVENT_ACTION_COMPLETED,
        UINT64_C(101));
    event.action_id = state.runtime.pending_action_id;
    event.action_type = state.runtime.pending_action;
    event.port_status = SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectRejected(
                   &context,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_MAX_NORMAL_GENERATION,
                   &state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_GENERATION_EXHAUSTED) ==
               0U);

    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(
                   &context,
                   &state) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    state.binding.runtime_generation = penultimate_generation;
    SafetyRuntimeOwnerCandidate_ValidationSeal(&state);
    event = TestSafetyRuntimeOwner_MakeEvent(
        SAFETY_RUNTIME_EVENT_EXTERNAL_FAULT,
        UINT64_C(200));
    event.external_fault_code = UINT32_C(0x12345678);
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectCommitted(
                   &context,
                   penultimate_generation,
                   &state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED,
                   SAFETY_RUNTIME_RESULT_FAULT_LOCKED,
                   &advance) == 0U);
    TEST_CHECK(advance.next_state.binding.runtime_generation ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_MAX_NORMAL_GENERATION);
    TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_TRIP);
    TEST_CHECK(advance.next_state.runtime.pending_action ==
               SAFETY_RUNTIME_ACTION_TRIP);
    state = advance.next_state;
    event = TestSafetyRuntimeOwner_MakeEvent(
        SAFETY_RUNTIME_EVENT_ACTION_COMPLETED,
        UINT64_C(201));
    event.action_id = state.runtime.pending_action_id;
    event.action_type = state.runtime.pending_action;
    event.port_status = SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectRejected(
                   &context,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_MAX_NORMAL_GENERATION,
                   &state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_GENERATION_EXHAUSTED) ==
               0U);
    return 0U;
}

/* 验证故障锁定仍是完整提交结果，TRIP 回执不能解除锁定。 */
static uint32_t TestSafetyRuntimeOwner_FaultCommitChain(void)
{
    SafetyRuntimeOwnerCandidateContext context =
        TestSafetyRuntimeOwner_MakeContext();
    SafetyRuntimeOwnerCandidateState state;
    SafetyRuntimeOwnerCandidateAdvance advance;
    SafetyRuntimeOwnerCandidateActionTicket trip_ticket;
    SafetyRuntimeOwnerCandidateActionTicket retry_ticket;
    SafetyRuntimeOwnerCandidateCompletionFact completion_fact;
    SafetyRuntimeEvent event;
    uint64_t generation = TEST_OWNER_INITIAL_GENERATION;

    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(
                   &context,
                   &state) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    event = TestSafetyRuntimeOwner_MakeEvent(
        SAFETY_RUNTIME_EVENT_EXTERNAL_FAULT,
        UINT64_C(10));
    event.external_fault_code = UINT32_C(0x12345678);
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectCommitted(
                   &context,
                   generation,
                   &state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED,
                   SAFETY_RUNTIME_RESULT_FAULT_LOCKED,
                   &advance) == 0U);
    TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_TRIP);
    TEST_CHECK(advance.next_state.runtime.state ==
               SAFETY_RUNTIME_STATE_FAULT_LOCKED);
    trip_ticket = advance.action_ticket;
    state = advance.next_state;
    generation += UINT64_C(1);

    event = TestSafetyRuntimeOwner_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        UINT64_C(1010));
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectCommitted(
                   &context,
                   generation,
                   &state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED,
                   SAFETY_RUNTIME_RESULT_FAULT_LOCKED,
                   &advance) == 0U);
    TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_TRIP);
    retry_ticket = advance.action_ticket;
    TEST_CHECK(retry_ticket.action_id == trip_ticket.action_id);
    TEST_CHECK(retry_ticket.action_type == trip_ticket.action_type);
    TEST_CHECK(retry_ticket.runtime_generation >
               trip_ticket.runtime_generation);
    state = advance.next_state;
    generation += UINT64_C(1);

    completion_fact =
        TestSafetyRuntimeOwner_MakeCompletionFact(
            &retry_ticket, UINT64_C(1011));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
                   &state,
                   &trip_ticket,
                   &completion_fact,
                   &event) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK);
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectCommitted(
                   &context,
                   generation,
                   &state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED,
                   SAFETY_RUNTIME_RESULT_FAULT_LOCKED,
                   &advance) == 0U);
    TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_NONE);
    TEST_CHECK(advance.next_state.runtime.state ==
               SAFETY_RUNTIME_STATE_FAULT_LOCKED);
    state = advance.next_state;
    generation += UINT64_C(1);

    event = TestSafetyRuntimeOwner_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        UINT64_C(1012));
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectCommitted(
                   &context,
                   generation,
                   &state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED,
                   SAFETY_RUNTIME_RESULT_FAULT_LOCKED,
                   &advance) == 0U);
    TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_NONE);
    TEST_CHECK(advance.next_state.binding.runtime_generation ==
               generation + UINT64_C(1));
    return 0U;
}

/* 验证外层封印和完整运行态对象损坏被 owner 拒绝。 */
static uint32_t TestSafetyRuntimeOwner_IntegrityLayering(void)
{
    SafetyRuntimeOwnerCandidateContext context =
        TestSafetyRuntimeOwner_MakeContext();
    SafetyRuntimeOwnerCandidateState state;
    SafetyRuntimeOwnerCandidateState damaged;
    SafetyRuntimeOwnerCandidateAdvance advance;
    SafetyRuntimeEvent event = TestSafetyRuntimeOwner_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        UINT64_C(1));

    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(
                   &context,
                   &state) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    damaged = state;
    damaged.binding.state_crc32c ^= UINT32_C(1);
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectRejected(
                   &context,
                   TEST_OWNER_INITIAL_GENERATION,
                   &damaged,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_STATE_INVALID) == 0U);

    damaged = state;
    damaged.binding.state_crc32c_inverse ^= UINT32_C(1);
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectRejected(
                   &context,
                   TEST_OWNER_INITIAL_GENERATION,
                   &damaged,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_STATE_INVALID) == 0U);

    damaged = state;
    damaged.runtime.last_now_ms ^= UINT64_C(1);
    SafetyRuntimeOwnerCandidate_ValidationSeal(&damaged);
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectRejected(
                   &context,
                   TEST_OWNER_INITIAL_GENERATION,
                   &damaged,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_STATE_INVALID) == 0U);

    damaged = state;
    damaged.runtime.fixed_frequency_state.result_valid = UINT8_C(1);
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectRejected(
                   &context,
                   TEST_OWNER_INITIAL_GENERATION,
                   &damaged,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_STATE_INVALID) == 0U);

    damaged = state;
    damaged.runtime.result_published = UINT8_C(1);
    SafetyRuntime_ValidationSeal(&damaged.runtime);
    SafetyRuntimeOwnerCandidate_ValidationRebindRuntime(&damaged);
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectCommitted(
                   &context,
                   TEST_OWNER_INITIAL_GENERATION,
                   &damaged,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED,
                   SAFETY_RUNTIME_RESULT_FAULT_LOCKED,
                   &advance) == 0U);
    TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_TRIP);
    TEST_CHECK(advance.action.fault_reason ==
               SAFETY_RUNTIME_FAULT_INVALID_STATE);
    TEST_CHECK(advance.next_state.runtime.fault_reason ==
               SAFETY_RUNTIME_FAULT_INVALID_STATE);
    SafetyRuntimeOwnerCandidate_ValidationRebindRuntime(NULL);
    return 0U;
}

/* 验证运行态逻辑封印忽略对象填充字节且仍允许正常推进。 */
static uint32_t TestSafetyRuntimeOwner_RuntimePaddingIsNotSemantic(void)
{
    SafetyRuntimeOwnerCandidateContext context =
        TestSafetyRuntimeOwner_MakeContext();
    SafetyRuntimeOwnerCandidateState state;
    SafetyRuntimeOwnerCandidateState padded_state;
    SafetyRuntimeOwnerCandidateAdvance advance;
    SafetyRuntimeEvent event = TestSafetyRuntimeOwner_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        UINT64_C(1));
    unsigned char *padded_runtime_bytes;
    const unsigned char *runtime_bytes;

    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(
                   &context,
                   &state) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    (void)memcpy(&padded_state, &state, sizeof(padded_state));
    padded_runtime_bytes = (unsigned char *)&padded_state.runtime;
    runtime_bytes = (const unsigned char *)&state.runtime;
    padded_runtime_bytes[TEST_OWNER_RUNTIME_PADDING_BYTE_OFFSET] =
        (unsigned char)(
            runtime_bytes[TEST_OWNER_RUNTIME_PADDING_BYTE_OFFSET] ^
            UINT8_C(0xFF));

    TEST_CHECK(TestSafetyRuntimeOwner_RuntimesEqual(
        &state.runtime,
        &padded_state.runtime));
    TEST_CHECK(!TestSafetyRuntimeOwner_ObjectRepresentationsEqual(
        &state.runtime,
        &padded_state.runtime,
        sizeof(state.runtime)));
    TEST_CHECK(
        padded_state.binding.captured_runtime_logical_crc32c ==
        TestSafetyRuntimeOwner_CalculateRuntimeLogicalCrcOracle(
            &padded_state.runtime));
    TEST_CHECK(TestSafetyRuntimeOwner_ExpectCommitted(
                   &context,
                   TEST_OWNER_INITIAL_GENERATION,
                   &padded_state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK,
                   SAFETY_RUNTIME_RESULT_OK,
                   &advance) == 0U);
    return 0U;
}

/* 为部分重叠测试提供保持每种目标类型自然对齐的正偏移对象。 */
#define TEST_OWNER_DEFINE_SHIFTED_TYPE(name_, type_) \
    typedef struct {                                  \
        uint64_t prefix;                              \
        type_ value;                                  \
    } name_

TEST_OWNER_DEFINE_SHIFTED_TYPE(
    TestOwnerShiftedContext,
    SafetyRuntimeOwnerCandidateContext);
TEST_OWNER_DEFINE_SHIFTED_TYPE(
    TestOwnerShiftedState,
    SafetyRuntimeOwnerCandidateState);
TEST_OWNER_DEFINE_SHIFTED_TYPE(
    TestOwnerShiftedEvent,
    SafetyRuntimeEvent);
TEST_OWNER_DEFINE_SHIFTED_TYPE(
    TestOwnerShiftedAdvance,
    SafetyRuntimeOwnerCandidateAdvance);

#undef TEST_OWNER_DEFINE_SHIFTED_TYPE

/* 偏移八字节必须仍落在四种对象中最小的 context 内。 */
_Static_assert(
    (offsetof(TestOwnerShiftedContext, value) > 0U) &&
        (offsetof(TestOwnerShiftedContext, value) <
         sizeof(SafetyRuntimeOwnerCandidateContext)),
    "shifted context must start inside every owner object");
_Static_assert(
    (offsetof(TestOwnerShiftedState, value) > 0U) &&
        (offsetof(TestOwnerShiftedState, value) <
         sizeof(SafetyRuntimeOwnerCandidateContext)),
    "shifted state must start inside every owner object");
_Static_assert(
    (offsetof(TestOwnerShiftedEvent, value) > 0U) &&
        (offsetof(TestOwnerShiftedEvent, value) <
         sizeof(SafetyRuntimeOwnerCandidateContext)),
    "shifted event must start inside every owner object");
_Static_assert(
    (offsetof(TestOwnerShiftedAdvance, value) > 0U) &&
        (offsetof(TestOwnerShiftedAdvance, value) <
         sizeof(SafetyRuntimeOwnerCandidateContext)),
    "shifted advance must start inside every owner object");
_Static_assert(
    sizeof(SafetyRuntimeOwnerCandidateContext) ==
        SAFETY_RUNTIME_OWNER_CANDIDATE_CONTEXT_SIZE,
    "owner context size changed");
_Static_assert(
    sizeof(SafetyRuntimeOwnerCandidateBinding) ==
        SAFETY_RUNTIME_OWNER_CANDIDATE_BINDING_SIZE,
    "owner binding size changed");
_Static_assert(
    sizeof(SafetyRuntimeOwnerCandidateActionTicket) ==
        SAFETY_RUNTIME_OWNER_CANDIDATE_ACTION_TICKET_SIZE,
    "owner action ticket size changed");

/*
 * union 仅为主机测试构造单一非空 pair 的重叠布局。
 * MISRA C:2012 Rule 19.2 偏离候选须在正式合规声明前单独审批。
 */
typedef union {
    SafetyRuntimeOwnerCandidateContext context;
    SafetyRuntimeOwnerCandidateState state;
    TestOwnerShiftedContext shifted_context;
    TestOwnerShiftedState shifted_state;
    uint64_t alignment;
} TestOwnerInitAliasArena;

typedef union {
    SafetyRuntimeOwnerCandidateContext context;
    SafetyRuntimeOwnerCandidateState state;
    SafetyRuntimeEvent event;
    SafetyRuntimeOwnerCandidateAdvance advance;
    TestOwnerShiftedContext shifted_context;
    TestOwnerShiftedState shifted_state;
    TestOwnerShiftedEvent shifted_event;
    TestOwnerShiftedAdvance shifted_advance;
    uint64_t alignment;
} TestOwnerTickAliasArena;

/* 保存全部参数及唯一重叠 pair，便于验证拒绝前后整个容器不变。 */
typedef struct {
    SafetyRuntimeOwnerCandidateContext context;
    SafetyRuntimeOwnerCandidateState state;
    TestOwnerInitAliasArena alias_arena;
} TestOwnerInitAliasContext;

typedef struct {
    SafetyRuntimeOwnerCandidateContext context;
    SafetyRuntimeOwnerCandidateState state;
    SafetyRuntimeEvent event;
    SafetyRuntimeOwnerCandidateAdvance advance;
    TestOwnerTickAliasArena alias_arena;
} TestOwnerTickAliasContext;

/* Init 两个对象唯一形成 context-state pair。 */
typedef enum {
    TEST_OWNER_INIT_ALIAS_CONTEXT_STATE = 0
} TestOwnerInitAliasPair;

/* Tick 四个对象形成的六个无序 pair。 */
typedef enum {
    TEST_OWNER_TICK_ALIAS_CONTEXT_STATE = 0,
    TEST_OWNER_TICK_ALIAS_CONTEXT_EVENT,
    TEST_OWNER_TICK_ALIAS_CONTEXT_ADVANCE,
    TEST_OWNER_TICK_ALIAS_STATE_EVENT,
    TEST_OWNER_TICK_ALIAS_STATE_ADVANCE,
    TEST_OWNER_TICK_ALIAS_EVENT_ADVANCE
} TestOwnerTickAliasPair;

/* 每个无序 pair 覆盖精确重叠及两个有向部分重叠。 */
typedef enum {
    TEST_OWNER_ALIAS_EXACT = 0,
    TEST_OWNER_ALIAS_SECOND_STARTS_INSIDE_FIRST,
    TEST_OWNER_ALIAS_FIRST_STARTS_INSIDE_SECOND
} TestOwnerAliasLayout;

/* 每个无序 pair 覆盖两个有向零间隙紧邻布局。 */
typedef enum {
    TEST_OWNER_ADJACENT_FIRST_THEN_SECOND = 0,
    TEST_OWNER_ADJACENT_SECOND_THEN_FIRST
} TestOwnerAdjacentDirection;

typedef struct {
    TestOwnerInitAliasPair pair;
    TestOwnerAliasLayout layout;
} TestOwnerInitAliasCase;

typedef struct {
    TestOwnerInitAliasPair pair;
    TestOwnerAdjacentDirection direction;
} TestOwnerInitAdjacentCase;

typedef struct {
    TestOwnerTickAliasPair pair;
    TestOwnerAliasLayout layout;
} TestOwnerTickAliasCase;

typedef struct {
    TestOwnerTickAliasPair pair;
    TestOwnerAdjacentDirection direction;
} TestOwnerTickAdjacentCase;

#define TEST_OWNER_INIT_ALIAS_PAIR_COUNT UINT32_C(1)
#define TEST_OWNER_TICK_ALIAS_PAIR_COUNT UINT32_C(6)
#define TEST_OWNER_ALIAS_LAYOUT_COUNT UINT32_C(3)
#define TEST_OWNER_ADJACENT_DIRECTION_COUNT UINT32_C(2)
#define TEST_OWNER_INIT_REJECTED_CASE_COUNT 3UL
#define TEST_OWNER_INIT_ADJACENT_CASE_COUNT 2UL
#define TEST_OWNER_TICK_REJECTED_CASE_COUNT 18UL
#define TEST_OWNER_TICK_ADJACENT_CASE_COUNT 12UL
#define TEST_OWNER_INIT_REJECTED_LAYOUT_MASK UINT32_C(0x00000007)
#define TEST_OWNER_INIT_ADJACENT_LAYOUT_MASK UINT32_C(0x00000003)
#define TEST_OWNER_TICK_REJECTED_LAYOUT_MASK UINT32_C(0x0003FFFF)
#define TEST_OWNER_TICK_ADJACENT_LAYOUT_MASK UINT32_C(0x00000FFF)

/* 定义一个无显式间隙的有向紧邻 pair。 */
#define TEST_OWNER_DEFINE_TIGHT_TYPE(name_, first_type_, second_type_) \
    typedef struct {                                                    \
        first_type_ first;                                             \
        second_type_ second;                                           \
    } name_

TEST_OWNER_DEFINE_TIGHT_TYPE(
    TestOwnerTightContextState,
    SafetyRuntimeOwnerCandidateContext,
    SafetyRuntimeOwnerCandidateState);
TEST_OWNER_DEFINE_TIGHT_TYPE(
    TestOwnerTightStateContext,
    SafetyRuntimeOwnerCandidateState,
    SafetyRuntimeOwnerCandidateContext);
TEST_OWNER_DEFINE_TIGHT_TYPE(
    TestOwnerTightContextEvent,
    SafetyRuntimeOwnerCandidateContext,
    SafetyRuntimeEvent);
TEST_OWNER_DEFINE_TIGHT_TYPE(
    TestOwnerTightEventContext,
    SafetyRuntimeEvent,
    SafetyRuntimeOwnerCandidateContext);
TEST_OWNER_DEFINE_TIGHT_TYPE(
    TestOwnerTightContextAdvance,
    SafetyRuntimeOwnerCandidateContext,
    SafetyRuntimeOwnerCandidateAdvance);
TEST_OWNER_DEFINE_TIGHT_TYPE(
    TestOwnerTightAdvanceContext,
    SafetyRuntimeOwnerCandidateAdvance,
    SafetyRuntimeOwnerCandidateContext);
TEST_OWNER_DEFINE_TIGHT_TYPE(
    TestOwnerTightStateEvent,
    SafetyRuntimeOwnerCandidateState,
    SafetyRuntimeEvent);
TEST_OWNER_DEFINE_TIGHT_TYPE(
    TestOwnerTightEventState,
    SafetyRuntimeEvent,
    SafetyRuntimeOwnerCandidateState);
TEST_OWNER_DEFINE_TIGHT_TYPE(
    TestOwnerTightStateAdvance,
    SafetyRuntimeOwnerCandidateState,
    SafetyRuntimeOwnerCandidateAdvance);
TEST_OWNER_DEFINE_TIGHT_TYPE(
    TestOwnerTightAdvanceState,
    SafetyRuntimeOwnerCandidateAdvance,
    SafetyRuntimeOwnerCandidateState);
TEST_OWNER_DEFINE_TIGHT_TYPE(
    TestOwnerTightEventAdvance,
    SafetyRuntimeEvent,
    SafetyRuntimeOwnerCandidateAdvance);
TEST_OWNER_DEFINE_TIGHT_TYPE(
    TestOwnerTightAdvanceEvent,
    SafetyRuntimeOwnerCandidateAdvance,
    SafetyRuntimeEvent);

#undef TEST_OWNER_DEFINE_TIGHT_TYPE

/* 编译期证明 second 紧随 first，成功边界没有隐式填充间隙。 */
#define TEST_OWNER_ASSERT_TIGHT_TYPE(name_)                              \
    _Static_assert(                                                     \
        offsetof(name_, second) == sizeof(((name_ *)0)->first),         \
        #name_ " must keep both owner objects tightly adjacent")

TEST_OWNER_ASSERT_TIGHT_TYPE(TestOwnerTightContextState);
TEST_OWNER_ASSERT_TIGHT_TYPE(TestOwnerTightStateContext);
TEST_OWNER_ASSERT_TIGHT_TYPE(TestOwnerTightContextEvent);
TEST_OWNER_ASSERT_TIGHT_TYPE(TestOwnerTightEventContext);
TEST_OWNER_ASSERT_TIGHT_TYPE(TestOwnerTightContextAdvance);
TEST_OWNER_ASSERT_TIGHT_TYPE(TestOwnerTightAdvanceContext);
TEST_OWNER_ASSERT_TIGHT_TYPE(TestOwnerTightStateEvent);
TEST_OWNER_ASSERT_TIGHT_TYPE(TestOwnerTightEventState);
TEST_OWNER_ASSERT_TIGHT_TYPE(TestOwnerTightStateAdvance);
TEST_OWNER_ASSERT_TIGHT_TYPE(TestOwnerTightAdvanceState);
TEST_OWNER_ASSERT_TIGHT_TYPE(TestOwnerTightEventAdvance);
TEST_OWNER_ASSERT_TIGHT_TYPE(TestOwnerTightAdvanceEvent);

#undef TEST_OWNER_ASSERT_TIGHT_TYPE

typedef union {
    TestOwnerTightContextState context_state;
    TestOwnerTightStateContext state_context;
    uint64_t alignment;
} TestOwnerInitTightArena;

typedef union {
    TestOwnerTightContextState context_state;
    TestOwnerTightStateContext state_context;
    TestOwnerTightContextEvent context_event;
    TestOwnerTightEventContext event_context;
    TestOwnerTightContextAdvance context_advance;
    TestOwnerTightAdvanceContext advance_context;
    TestOwnerTightStateEvent state_event;
    TestOwnerTightEventState event_state;
    TestOwnerTightStateAdvance state_advance;
    TestOwnerTightAdvanceState advance_state;
    TestOwnerTightEventAdvance event_advance;
    TestOwnerTightAdvanceEvent advance_event;
    uint64_t alignment;
} TestOwnerTickTightArena;

typedef struct {
    SafetyRuntimeOwnerCandidateContext context;
    SafetyRuntimeOwnerCandidateState state;
    TestOwnerInitTightArena tight_arena;
} TestOwnerInitTightContext;

typedef struct {
    SafetyRuntimeOwnerCandidateContext context;
    SafetyRuntimeOwnerCandidateState state;
    SafetyRuntimeEvent event;
    SafetyRuntimeOwnerCandidateAdvance advance;
    TestOwnerTickTightArena tight_arena;
} TestOwnerTickTightContext;

#define TEST_OWNER_REJECTED_CASES(pair_)                \
    {pair_, TEST_OWNER_ALIAS_EXACT},                    \
    {pair_, TEST_OWNER_ALIAS_SECOND_STARTS_INSIDE_FIRST}, \
    {pair_, TEST_OWNER_ALIAS_FIRST_STARTS_INSIDE_SECOND}

#define TEST_OWNER_ADJACENT_CASES(pair_)                     \
    {pair_, TEST_OWNER_ADJACENT_FIRST_THEN_SECOND},          \
    {pair_, TEST_OWNER_ADJACENT_SECOND_THEN_FIRST}

static const TestOwnerInitAliasCase TestSafetyRuntimeOwner_InitRejectedCases[] = {
    TEST_OWNER_REJECTED_CASES(TEST_OWNER_INIT_ALIAS_CONTEXT_STATE)};

static const TestOwnerInitAdjacentCase
    TestSafetyRuntimeOwner_InitAdjacentCases[] = {
        TEST_OWNER_ADJACENT_CASES(TEST_OWNER_INIT_ALIAS_CONTEXT_STATE)};

static const TestOwnerTickAliasCase TestSafetyRuntimeOwner_TickRejectedCases[] = {
    TEST_OWNER_REJECTED_CASES(TEST_OWNER_TICK_ALIAS_CONTEXT_STATE),
    TEST_OWNER_REJECTED_CASES(TEST_OWNER_TICK_ALIAS_CONTEXT_EVENT),
    TEST_OWNER_REJECTED_CASES(TEST_OWNER_TICK_ALIAS_CONTEXT_ADVANCE),
    TEST_OWNER_REJECTED_CASES(TEST_OWNER_TICK_ALIAS_STATE_EVENT),
    TEST_OWNER_REJECTED_CASES(TEST_OWNER_TICK_ALIAS_STATE_ADVANCE),
    TEST_OWNER_REJECTED_CASES(TEST_OWNER_TICK_ALIAS_EVENT_ADVANCE)};

static const TestOwnerTickAdjacentCase
    TestSafetyRuntimeOwner_TickAdjacentCases[] = {
        TEST_OWNER_ADJACENT_CASES(TEST_OWNER_TICK_ALIAS_CONTEXT_STATE),
        TEST_OWNER_ADJACENT_CASES(TEST_OWNER_TICK_ALIAS_CONTEXT_EVENT),
        TEST_OWNER_ADJACENT_CASES(TEST_OWNER_TICK_ALIAS_CONTEXT_ADVANCE),
        TEST_OWNER_ADJACENT_CASES(TEST_OWNER_TICK_ALIAS_STATE_EVENT),
        TEST_OWNER_ADJACENT_CASES(TEST_OWNER_TICK_ALIAS_STATE_ADVANCE),
        TEST_OWNER_ADJACENT_CASES(TEST_OWNER_TICK_ALIAS_EVENT_ADVANCE)};

#undef TEST_OWNER_REJECTED_CASES
#undef TEST_OWNER_ADJACENT_CASES

_Static_assert(
    (sizeof(TestSafetyRuntimeOwner_InitRejectedCases) /
     sizeof(TestSafetyRuntimeOwner_InitRejectedCases[0])) ==
        TEST_OWNER_INIT_REJECTED_CASE_COUNT,
    "owner Init rejected-case count must remain three");
_Static_assert(
    (sizeof(TestSafetyRuntimeOwner_InitAdjacentCases) /
     sizeof(TestSafetyRuntimeOwner_InitAdjacentCases[0])) ==
        TEST_OWNER_INIT_ADJACENT_CASE_COUNT,
    "owner Init adjacent-case count must remain two");
_Static_assert(
    (sizeof(TestSafetyRuntimeOwner_TickRejectedCases) /
     sizeof(TestSafetyRuntimeOwner_TickRejectedCases[0])) ==
        TEST_OWNER_TICK_REJECTED_CASE_COUNT,
    "owner Tick rejected-case count must remain eighteen");
_Static_assert(
    (sizeof(TestSafetyRuntimeOwner_TickAdjacentCases) /
     sizeof(TestSafetyRuntimeOwner_TickAdjacentCases[0])) ==
        TEST_OWNER_TICK_ADJACENT_CASE_COUNT,
    "owner Tick adjacent-case count must remain twelve");

/* 执行 Init 的一个单 pair 禁止布局并验证完整测试容器保持不变。 */
static uint32_t TestSafetyRuntimeOwner_RunRejectedInitAliasCase(
    TestOwnerInitAliasPair pair,
    TestOwnerAliasLayout layout)
{
    TestOwnerInitAliasContext storage;
    TestOwnerInitAliasContext before;
    SafetyRuntimeOwnerCandidateContext source_context =
        TestSafetyRuntimeOwner_MakeContext();
    SafetyRuntimeOwnerCandidateState source_state;
    const SafetyRuntimeOwnerCandidateContext *context;
    SafetyRuntimeOwnerCandidateState *out_state;

    TEST_CHECK(pair == TEST_OWNER_INIT_ALIAS_CONTEXT_STATE);
    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(
                   &source_context,
                   &source_state) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    (void)memset(&storage, 0xA5, sizeof(storage));
    storage.context = source_context;
    storage.state = source_state;
    context = &storage.context;
    out_state = &storage.state;

    switch (layout) {
        case TEST_OWNER_ALIAS_EXACT:
            context = &storage.alias_arena.context;
            out_state = &storage.alias_arena.state;
            break;
        case TEST_OWNER_ALIAS_SECOND_STARTS_INSIDE_FIRST:
            context = &storage.alias_arena.context;
            out_state = &storage.alias_arena.shifted_state.value;
            break;
        case TEST_OWNER_ALIAS_FIRST_STARTS_INSIDE_SECOND:
            context = &storage.alias_arena.shifted_context.value;
            out_state = &storage.alias_arena.state;
            break;
        default:
            return (uint32_t)__LINE__;
    }

    (void)memcpy(&before, &storage, sizeof(before));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(
                   context,
                   out_state) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyRuntimeOwner_ObjectRepresentationsEqual(
        &storage,
        &before,
        sizeof(storage)));
    return 0U;
}

/* 执行 Tick 的一个单 pair 禁止布局并验证完整测试容器保持不变。 */
static uint32_t TestSafetyRuntimeOwner_RunRejectedTickAliasCase(
    TestOwnerTickAliasPair pair,
    TestOwnerAliasLayout layout)
{
    TestOwnerTickAliasContext storage;
    TestOwnerTickAliasContext before;
    SafetyRuntimeOwnerCandidateContext source_context =
        TestSafetyRuntimeOwner_MakeContext();
    SafetyRuntimeOwnerCandidateState source_state;
    SafetyRuntimeEvent source_event = TestSafetyRuntimeOwner_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        UINT64_C(1));
    const SafetyRuntimeOwnerCandidateContext *context;
    const SafetyRuntimeOwnerCandidateState *state;
    const SafetyRuntimeEvent *event;
    SafetyRuntimeOwnerCandidateAdvance *advance;

    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(
                   &source_context,
                   &source_state) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    (void)memset(&storage, 0xA5, sizeof(storage));
    storage.context = source_context;
    storage.state = source_state;
    storage.event = source_event;
    context = &storage.context;
    state = &storage.state;
    event = &storage.event;
    advance = &storage.advance;

    switch (pair) {
        case TEST_OWNER_TICK_ALIAS_CONTEXT_STATE:
            context =
                (layout == TEST_OWNER_ALIAS_FIRST_STARTS_INSIDE_SECOND) ?
                    &storage.alias_arena.shifted_context.value :
                    &storage.alias_arena.context;
            state =
                (layout == TEST_OWNER_ALIAS_SECOND_STARTS_INSIDE_FIRST) ?
                    &storage.alias_arena.shifted_state.value :
                    &storage.alias_arena.state;
            break;
        case TEST_OWNER_TICK_ALIAS_CONTEXT_EVENT:
            context =
                (layout == TEST_OWNER_ALIAS_FIRST_STARTS_INSIDE_SECOND) ?
                    &storage.alias_arena.shifted_context.value :
                    &storage.alias_arena.context;
            event =
                (layout == TEST_OWNER_ALIAS_SECOND_STARTS_INSIDE_FIRST) ?
                    &storage.alias_arena.shifted_event.value :
                    &storage.alias_arena.event;
            break;
        case TEST_OWNER_TICK_ALIAS_CONTEXT_ADVANCE:
            context =
                (layout == TEST_OWNER_ALIAS_FIRST_STARTS_INSIDE_SECOND) ?
                    &storage.alias_arena.shifted_context.value :
                    &storage.alias_arena.context;
            advance =
                (layout == TEST_OWNER_ALIAS_SECOND_STARTS_INSIDE_FIRST) ?
                    &storage.alias_arena.shifted_advance.value :
                    &storage.alias_arena.advance;
            break;
        case TEST_OWNER_TICK_ALIAS_STATE_EVENT:
            state =
                (layout == TEST_OWNER_ALIAS_FIRST_STARTS_INSIDE_SECOND) ?
                    &storage.alias_arena.shifted_state.value :
                    &storage.alias_arena.state;
            event =
                (layout == TEST_OWNER_ALIAS_SECOND_STARTS_INSIDE_FIRST) ?
                    &storage.alias_arena.shifted_event.value :
                    &storage.alias_arena.event;
            break;
        case TEST_OWNER_TICK_ALIAS_STATE_ADVANCE:
            state =
                (layout == TEST_OWNER_ALIAS_FIRST_STARTS_INSIDE_SECOND) ?
                    &storage.alias_arena.shifted_state.value :
                    &storage.alias_arena.state;
            advance =
                (layout == TEST_OWNER_ALIAS_SECOND_STARTS_INSIDE_FIRST) ?
                    &storage.alias_arena.shifted_advance.value :
                    &storage.alias_arena.advance;
            break;
        case TEST_OWNER_TICK_ALIAS_EVENT_ADVANCE:
            event =
                (layout == TEST_OWNER_ALIAS_FIRST_STARTS_INSIDE_SECOND) ?
                    &storage.alias_arena.shifted_event.value :
                    &storage.alias_arena.event;
            advance =
                (layout == TEST_OWNER_ALIAS_SECOND_STARTS_INSIDE_FIRST) ?
                    &storage.alias_arena.shifted_advance.value :
                    &storage.alias_arena.advance;
            break;
        default:
            return (uint32_t)__LINE__;
    }

    (void)memcpy(&before, &storage, sizeof(before));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_Tick(
                   context,
                   TEST_OWNER_INITIAL_GENERATION,
                   state,
                   event,
                   advance) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyRuntimeOwner_ObjectRepresentationsEqual(
        &storage,
        &before,
        sizeof(storage)));
    return 0U;
}

/* 执行 Init 的一个有向零间隙紧邻布局并验证正常初始化。 */
static uint32_t TestSafetyRuntimeOwner_RunAdjacentInitCase(
    TestOwnerInitAliasPair pair,
    TestOwnerAdjacentDirection direction)
{
    TestOwnerInitTightContext storage;
    SafetyRuntimeOwnerCandidateContext source_context =
        TestSafetyRuntimeOwner_MakeContext();
    SafetyRuntimeOwnerCandidateContext context_before;
    SafetyRuntimeOwnerCandidateState expected_state;
    SafetyRuntimeOwnerCandidateContext *context;
    SafetyRuntimeOwnerCandidateState *out_state;

    TEST_CHECK(pair == TEST_OWNER_INIT_ALIAS_CONTEXT_STATE);
    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(
                   &source_context,
                   &expected_state) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    (void)memset(&storage, 0xA5, sizeof(storage));
    context = &storage.context;
    out_state = &storage.state;
    if (direction == TEST_OWNER_ADJACENT_FIRST_THEN_SECOND) {
        context = &storage.tight_arena.context_state.first;
        out_state = &storage.tight_arena.context_state.second;
    } else if (direction == TEST_OWNER_ADJACENT_SECOND_THEN_FIRST) {
        out_state = &storage.tight_arena.state_context.first;
        context = &storage.tight_arena.state_context.second;
    } else {
        return (uint32_t)__LINE__;
    }

    *context = source_context;
    (void)memcpy(&context_before, context, sizeof(context_before));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(
                   context,
                   out_state) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    TEST_CHECK(TestSafetyRuntimeOwner_ObjectRepresentationsEqual(
        context,
        &context_before,
        sizeof(context_before)));
    TEST_CHECK(TestSafetyRuntimeOwner_StatesEqual(
        out_state,
        &expected_state));
    return 0U;
}

/* 执行 Tick 的一个有向零间隙紧邻布局并验证完整输入和输出。 */
static uint32_t TestSafetyRuntimeOwner_RunAdjacentTickCase(
    TestOwnerTickAliasPair pair,
    TestOwnerAdjacentDirection direction)
{
    TestOwnerTickTightContext storage;
    SafetyRuntimeOwnerCandidateContext source_context =
        TestSafetyRuntimeOwner_MakeContext();
    SafetyRuntimeOwnerCandidateState source_state;
    SafetyRuntimeEvent source_event = TestSafetyRuntimeOwner_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        UINT64_C(1));
    SafetyRuntimeOwnerCandidateAdvance expected_advance;
    SafetyRuntimeOwnerCandidateContext context_before;
    SafetyRuntimeOwnerCandidateState state_before;
    SafetyRuntimeEvent event_before;
    SafetyRuntimeOwnerCandidateContext *context;
    SafetyRuntimeOwnerCandidateState *state;
    SafetyRuntimeEvent *event;
    SafetyRuntimeOwnerCandidateAdvance *advance;
    SafetyRuntimeOwnerCandidateResult expected_result;
    SafetyRuntimeOwnerCandidateResult actual_result;

    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(
                   &source_context,
                   &source_state) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    expected_result = SafetyRuntimeOwnerCandidate_Tick(
        &source_context,
        TEST_OWNER_INITIAL_GENERATION,
        &source_state,
        &source_event,
        &expected_advance);
    TEST_CHECK(expected_result ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);

    (void)memset(&storage, 0xA5, sizeof(storage));
    context = &storage.context;
    state = &storage.state;
    event = &storage.event;
    advance = &storage.advance;
    switch (pair) {
        case TEST_OWNER_TICK_ALIAS_CONTEXT_STATE:
            if (direction == TEST_OWNER_ADJACENT_FIRST_THEN_SECOND) {
                context = &storage.tight_arena.context_state.first;
                state = &storage.tight_arena.context_state.second;
            } else {
                state = &storage.tight_arena.state_context.first;
                context = &storage.tight_arena.state_context.second;
            }
            break;
        case TEST_OWNER_TICK_ALIAS_CONTEXT_EVENT:
            if (direction == TEST_OWNER_ADJACENT_FIRST_THEN_SECOND) {
                context = &storage.tight_arena.context_event.first;
                event = &storage.tight_arena.context_event.second;
            } else {
                event = &storage.tight_arena.event_context.first;
                context = &storage.tight_arena.event_context.second;
            }
            break;
        case TEST_OWNER_TICK_ALIAS_CONTEXT_ADVANCE:
            if (direction == TEST_OWNER_ADJACENT_FIRST_THEN_SECOND) {
                context = &storage.tight_arena.context_advance.first;
                advance = &storage.tight_arena.context_advance.second;
            } else {
                advance = &storage.tight_arena.advance_context.first;
                context = &storage.tight_arena.advance_context.second;
            }
            break;
        case TEST_OWNER_TICK_ALIAS_STATE_EVENT:
            if (direction == TEST_OWNER_ADJACENT_FIRST_THEN_SECOND) {
                state = &storage.tight_arena.state_event.first;
                event = &storage.tight_arena.state_event.second;
            } else {
                event = &storage.tight_arena.event_state.first;
                state = &storage.tight_arena.event_state.second;
            }
            break;
        case TEST_OWNER_TICK_ALIAS_STATE_ADVANCE:
            if (direction == TEST_OWNER_ADJACENT_FIRST_THEN_SECOND) {
                state = &storage.tight_arena.state_advance.first;
                advance = &storage.tight_arena.state_advance.second;
            } else {
                advance = &storage.tight_arena.advance_state.first;
                state = &storage.tight_arena.advance_state.second;
            }
            break;
        case TEST_OWNER_TICK_ALIAS_EVENT_ADVANCE:
            if (direction == TEST_OWNER_ADJACENT_FIRST_THEN_SECOND) {
                event = &storage.tight_arena.event_advance.first;
                advance = &storage.tight_arena.event_advance.second;
            } else {
                advance = &storage.tight_arena.advance_event.first;
                event = &storage.tight_arena.advance_event.second;
            }
            break;
        default:
            return (uint32_t)__LINE__;
    }

    *context = source_context;
    *state = source_state;
    *event = source_event;
    (void)memcpy(&context_before, context, sizeof(context_before));
    (void)memcpy(&state_before, state, sizeof(state_before));
    (void)memcpy(&event_before, event, sizeof(event_before));
    actual_result = SafetyRuntimeOwnerCandidate_Tick(
        context,
        TEST_OWNER_INITIAL_GENERATION,
        state,
        event,
        advance);
    TEST_CHECK(actual_result == expected_result);
    TEST_CHECK(TestSafetyRuntimeOwner_ObjectRepresentationsEqual(
        context,
        &context_before,
        sizeof(context_before)));
    TEST_CHECK(TestSafetyRuntimeOwner_ObjectRepresentationsEqual(
        state,
        &state_before,
        sizeof(state_before)));
    TEST_CHECK(TestSafetyRuntimeOwner_ObjectRepresentationsEqual(
        event,
        &event_before,
        sizeof(event_before)));
    TEST_CHECK(TestSafetyRuntimeOwner_AdvancesEqual(
        advance,
        &expected_advance));
    return 0U;
}

/* 遍历 Init 的三个禁止布局和两个双向紧邻成功边界。 */
static uint32_t TestSafetyRuntimeOwner_InitAliasCoverage(void)
{
    size_t case_index;
    uint32_t rejected_layout_mask = 0U;
    uint32_t adjacent_layout_mask = 0U;
    uint32_t case_bit;

    for (case_index = 0U;
         case_index <
         (sizeof(TestSafetyRuntimeOwner_InitRejectedCases) /
          sizeof(TestSafetyRuntimeOwner_InitRejectedCases[0]));
         case_index++) {
        const TestOwnerInitAliasCase *test_case =
            &TestSafetyRuntimeOwner_InitRejectedCases[case_index];

        TEST_CHECK((uint32_t)test_case->pair <
                   TEST_OWNER_INIT_ALIAS_PAIR_COUNT);
        TEST_CHECK((uint32_t)test_case->layout <
                   TEST_OWNER_ALIAS_LAYOUT_COUNT);
        case_bit = UINT32_C(1) <<
            (((uint32_t)test_case->pair * TEST_OWNER_ALIAS_LAYOUT_COUNT) +
             (uint32_t)test_case->layout);
        TEST_CHECK((rejected_layout_mask & case_bit) == 0U);
        rejected_layout_mask |= case_bit;
        TEST_CHECK(TestSafetyRuntimeOwner_RunRejectedInitAliasCase(
                       test_case->pair,
                       test_case->layout) == 0U);
    }
    TEST_CHECK(rejected_layout_mask ==
               TEST_OWNER_INIT_REJECTED_LAYOUT_MASK);

    for (case_index = 0U;
         case_index <
         (sizeof(TestSafetyRuntimeOwner_InitAdjacentCases) /
          sizeof(TestSafetyRuntimeOwner_InitAdjacentCases[0]));
         case_index++) {
        const TestOwnerInitAdjacentCase *test_case =
            &TestSafetyRuntimeOwner_InitAdjacentCases[case_index];

        TEST_CHECK((uint32_t)test_case->pair <
                   TEST_OWNER_INIT_ALIAS_PAIR_COUNT);
        TEST_CHECK((uint32_t)test_case->direction <
                   TEST_OWNER_ADJACENT_DIRECTION_COUNT);
        case_bit = UINT32_C(1) <<
            (((uint32_t)test_case->pair *
              TEST_OWNER_ADJACENT_DIRECTION_COUNT) +
             (uint32_t)test_case->direction);
        TEST_CHECK((adjacent_layout_mask & case_bit) == 0U);
        adjacent_layout_mask |= case_bit;
        TEST_CHECK(TestSafetyRuntimeOwner_RunAdjacentInitCase(
                       test_case->pair,
                       test_case->direction) == 0U);
    }
    TEST_CHECK(adjacent_layout_mask ==
               TEST_OWNER_INIT_ADJACENT_LAYOUT_MASK);
    return 0U;
}

/* 遍历 Tick 六个 pair 的十八个禁止布局和十二个紧邻成功边界。 */
static uint32_t TestSafetyRuntimeOwner_TickAliasCoverage(void)
{
    size_t case_index;
    uint32_t rejected_layout_mask = 0U;
    uint32_t adjacent_layout_mask = 0U;
    uint32_t case_bit;

    for (case_index = 0U;
         case_index <
         (sizeof(TestSafetyRuntimeOwner_TickRejectedCases) /
          sizeof(TestSafetyRuntimeOwner_TickRejectedCases[0]));
         case_index++) {
        const TestOwnerTickAliasCase *test_case =
            &TestSafetyRuntimeOwner_TickRejectedCases[case_index];

        TEST_CHECK((uint32_t)test_case->pair <
                   TEST_OWNER_TICK_ALIAS_PAIR_COUNT);
        TEST_CHECK((uint32_t)test_case->layout <
                   TEST_OWNER_ALIAS_LAYOUT_COUNT);
        case_bit = UINT32_C(1) <<
            (((uint32_t)test_case->pair * TEST_OWNER_ALIAS_LAYOUT_COUNT) +
             (uint32_t)test_case->layout);
        TEST_CHECK((rejected_layout_mask & case_bit) == 0U);
        rejected_layout_mask |= case_bit;
        TEST_CHECK(TestSafetyRuntimeOwner_RunRejectedTickAliasCase(
                       test_case->pair,
                       test_case->layout) == 0U);
    }
    TEST_CHECK(rejected_layout_mask ==
               TEST_OWNER_TICK_REJECTED_LAYOUT_MASK);

    for (case_index = 0U;
         case_index <
         (sizeof(TestSafetyRuntimeOwner_TickAdjacentCases) /
          sizeof(TestSafetyRuntimeOwner_TickAdjacentCases[0]));
         case_index++) {
        const TestOwnerTickAdjacentCase *test_case =
            &TestSafetyRuntimeOwner_TickAdjacentCases[case_index];

        TEST_CHECK((uint32_t)test_case->pair <
                   TEST_OWNER_TICK_ALIAS_PAIR_COUNT);
        TEST_CHECK((uint32_t)test_case->direction <
                   TEST_OWNER_ADJACENT_DIRECTION_COUNT);
        case_bit = UINT32_C(1) <<
            (((uint32_t)test_case->pair *
              TEST_OWNER_ADJACENT_DIRECTION_COUNT) +
             (uint32_t)test_case->direction);
        TEST_CHECK((adjacent_layout_mask & case_bit) == 0U);
        adjacent_layout_mask |= case_bit;
        TEST_CHECK(TestSafetyRuntimeOwner_RunAdjacentTickCase(
                       test_case->pair,
                       test_case->direction) == 0U);
    }
    TEST_CHECK(adjacent_layout_mask ==
               TEST_OWNER_TICK_ADJACENT_LAYOUT_MASK);
    return 0U;
}

/* 完成事件入口四对象的六个无序精确重叠 pair。 */
typedef enum {
    TEST_OWNER_COMPLETION_ALIAS_STATE_TICKET = 0,
    TEST_OWNER_COMPLETION_ALIAS_STATE_FACT,
    TEST_OWNER_COMPLETION_ALIAS_STATE_EVENT,
    TEST_OWNER_COMPLETION_ALIAS_TICKET_FACT,
    TEST_OWNER_COMPLETION_ALIAS_TICKET_EVENT,
    TEST_OWNER_COMPLETION_ALIAS_FACT_EVENT
} TestOwnerCompletionAliasPair;

typedef union {
    SafetyRuntimeOwnerCandidateState state;
    SafetyRuntimeOwnerCandidateActionTicket ticket;
    SafetyRuntimeOwnerCandidateCompletionFact fact;
    SafetyRuntimeEvent event;
    uint64_t alignment;
} TestOwnerCompletionAliasArena;

/* 验证每个完成对象 pair 精确重叠时在首次内容访问前拒绝且对象保持。 */
static uint32_t TestSafetyRuntimeOwner_CompletionAliasCoverage(void)
{
    SafetyRuntimeOwnerCandidateContext context =
        TestSafetyRuntimeOwner_MakeContext();
    SafetyRuntimeOwnerCandidateState source_state;
    SafetyRuntimeOwnerCandidateActionTicket source_ticket;
    SafetyRuntimeOwnerCandidateCompletionFact source_fact;
    SafetyRuntimeEvent source_event;
    TestOwnerCompletionAliasArena arena;
    TestOwnerCompletionAliasArena arena_before;
    SafetyRuntimeOwnerCandidateState state_storage;
    SafetyRuntimeOwnerCandidateActionTicket ticket_storage;
    SafetyRuntimeOwnerCandidateCompletionFact fact_storage;
    SafetyRuntimeEvent event_storage;
    SafetyRuntimeOwnerCandidateState *state;
    SafetyRuntimeOwnerCandidateActionTicket *ticket;
    SafetyRuntimeOwnerCandidateCompletionFact *fact;
    SafetyRuntimeEvent *event;
    uint32_t pair_index;
    uint32_t covered_mask = 0U;

    TEST_CHECK(TestSafetyRuntimeOwner_MakePendingStart(
                   &context, 0U, &source_state, &source_ticket) == 0U);
    source_fact = TestSafetyRuntimeOwner_MakeCompletionFact(
        &source_ticket, UINT64_C(101));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
                   &source_state,
                   &source_ticket,
                   &source_fact,
                   &source_event) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK);

    for (pair_index = 0U; pair_index < 6U; pair_index++) {
        state_storage = source_state;
        ticket_storage = source_ticket;
        fact_storage = source_fact;
        event_storage = source_event;
        (void)memset(&arena, 0xA5, sizeof(arena));
        state = &state_storage;
        ticket = &ticket_storage;
        fact = &fact_storage;
        event = &event_storage;

        switch ((TestOwnerCompletionAliasPair)pair_index) {
            case TEST_OWNER_COMPLETION_ALIAS_STATE_TICKET:
                state = &arena.state;
                ticket = &arena.ticket;
                break;
            case TEST_OWNER_COMPLETION_ALIAS_STATE_FACT:
                state = &arena.state;
                fact = &arena.fact;
                break;
            case TEST_OWNER_COMPLETION_ALIAS_STATE_EVENT:
                state = &arena.state;
                event = &arena.event;
                break;
            case TEST_OWNER_COMPLETION_ALIAS_TICKET_FACT:
                ticket = &arena.ticket;
                fact = &arena.fact;
                break;
            case TEST_OWNER_COMPLETION_ALIAS_TICKET_EVENT:
                ticket = &arena.ticket;
                event = &arena.event;
                break;
            case TEST_OWNER_COMPLETION_ALIAS_FACT_EVENT:
                fact = &arena.fact;
                event = &arena.event;
                break;
            default:
                return (uint32_t)__LINE__;
        }

        (void)memcpy(&arena_before, &arena, sizeof(arena_before));
        TEST_CHECK(SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
                       state,
                       ticket,
                       fact,
                       event) ==
                   SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_INVALID_ARGUMENT);
        TEST_CHECK(TestSafetyRuntimeOwner_ObjectRepresentationsEqual(
            &arena, &arena_before, sizeof(arena)));
        covered_mask |= UINT32_C(1) << pair_index;
    }
    TEST_CHECK(covered_mask == UINT32_C(0x3F));
    return 0U;
}

/*
 * 验证三个公开入口的逐项 NULL 合同。
 * 本用例不声称覆盖 NULL 与其余对象重叠或多个 pair 同时重叠的组合空间。
 */
static uint32_t TestSafetyRuntimeOwner_NullArguments(void)
{
    SafetyRuntimeOwnerCandidateContext context =
        TestSafetyRuntimeOwner_MakeContext();
    SafetyRuntimeOwnerCandidateContext context_before;
    SafetyRuntimeOwnerCandidateState state;
    SafetyRuntimeOwnerCandidateState state_before;
    SafetyRuntimeEvent event = TestSafetyRuntimeOwner_MakeEvent(
        SAFETY_RUNTIME_EVENT_NONE,
        UINT64_C(1));
    SafetyRuntimeEvent event_before;
    SafetyRuntimeOwnerCandidateAdvance advance;
    SafetyRuntimeOwnerCandidateActionTicket action_ticket;
    SafetyRuntimeOwnerCandidateActionTicket ticket_before;
    SafetyRuntimeOwnerCandidateCompletionFact completion_fact;
    SafetyRuntimeOwnerCandidateCompletionFact fact_before;

    (void)memset(&state, 0xA5, sizeof(state));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(
                   NULL,
                   &state) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyRuntimeOwner_IsZero(&state, sizeof(state)));

    (void)memcpy(&context_before, &context, sizeof(context_before));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(
                   &context,
                   NULL) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyRuntimeOwner_ObjectRepresentationsEqual(
        &context,
        &context_before,
        sizeof(context)));

    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(
                   &context,
                   &state) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    (void)memcpy(&state_before, &state, sizeof(state_before));
    (void)memcpy(&event_before, &event, sizeof(event_before));

    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_Tick(
                   NULL,
                   TEST_OWNER_INITIAL_GENERATION,
                   &state,
                   &event,
                   &advance) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyRuntimeOwner_IsZero(&advance, sizeof(advance)));

    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_Tick(
                   &context,
                   TEST_OWNER_INITIAL_GENERATION,
                   NULL,
                   &event,
                   &advance) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyRuntimeOwner_IsZero(&advance, sizeof(advance)));

    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_Tick(
                   &context,
                   TEST_OWNER_INITIAL_GENERATION,
                   &state,
                   NULL,
                   &advance) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyRuntimeOwner_IsZero(&advance, sizeof(advance)));

    TEST_CHECK(SafetyRuntimeOwnerCandidate_Tick(
                   &context,
                   TEST_OWNER_INITIAL_GENERATION,
                   &state,
                   &event,
                   NULL) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyRuntimeOwner_ObjectRepresentationsEqual(
        &context,
        &context_before,
        sizeof(context)));
    TEST_CHECK(TestSafetyRuntimeOwner_ObjectRepresentationsEqual(
        &state,
        &state_before,
        sizeof(state)));
    TEST_CHECK(TestSafetyRuntimeOwner_ObjectRepresentationsEqual(
        &event,
        &event_before,
        sizeof(event)));

    TEST_CHECK(TestSafetyRuntimeOwner_MakePendingStart(
                   &context, 0U, &state, &action_ticket) == 0U);
    completion_fact =
        TestSafetyRuntimeOwner_MakeCompletionFact(
            &action_ticket, UINT64_C(101));
    (void)memcpy(&state_before, &state, sizeof(state_before));
    (void)memcpy(&ticket_before, &action_ticket, sizeof(ticket_before));
    (void)memcpy(&fact_before, &completion_fact, sizeof(fact_before));

    (void)memset(&event, 0xA5, sizeof(event));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
                   NULL,
                   &action_ticket,
                   &completion_fact,
                   &event) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyRuntimeOwner_IsZero(&event, sizeof(event)));

    (void)memset(&event, 0xA5, sizeof(event));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
                   &state,
                   NULL,
                   &completion_fact,
                   &event) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyRuntimeOwner_IsZero(&event, sizeof(event)));

    (void)memset(&event, 0xA5, sizeof(event));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
                   &state,
                   &action_ticket,
                   NULL,
                   &event) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyRuntimeOwner_IsZero(&event, sizeof(event)));

    TEST_CHECK(SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
                   &state,
                   &action_ticket,
                   &completion_fact,
                   NULL) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyRuntimeOwner_ObjectRepresentationsEqual(
        &state, &state_before, sizeof(state)));
    TEST_CHECK(TestSafetyRuntimeOwner_ObjectRepresentationsEqual(
        &action_ticket, &ticket_before, sizeof(action_ticket)));
    TEST_CHECK(TestSafetyRuntimeOwner_ObjectRepresentationsEqual(
        &completion_fact, &fact_before, sizeof(completion_fact)));
    SafetyRuntimeOwnerCandidate_ValidationSeal(NULL);
    return 0U;
}

/* 顺序执行 owner 候选全部独立主机用例并返回首个失败序号。 */
int main(void)
{
    static uint32_t (*const tests[])(void) = {
        TestSafetyRuntimeOwner_InitAndContextValidation,
        TestSafetyRuntimeOwner_NormalCommitChain,
        TestSafetyRuntimeOwner_ActionTicketCompletion,
        TestSafetyRuntimeOwner_ResultInputEvidenceBinding,
        TestSafetyRuntimeOwner_ReplayAndGenerationMismatch,
        TestSafetyRuntimeOwner_ContextBinding,
        TestSafetyRuntimeOwner_GenerationExhaustion,
        TestSafetyRuntimeOwner_NearTerminalHandoffBoundary,
        TestSafetyRuntimeOwner_FaultCommitChain,
        TestSafetyRuntimeOwner_IntegrityLayering,
        TestSafetyRuntimeOwner_RuntimePaddingIsNotSemantic,
        TestSafetyRuntimeOwner_NullArguments,
        TestSafetyRuntimeOwner_InitAliasCoverage,
        TestSafetyRuntimeOwner_TickAliasCoverage,
        TestSafetyRuntimeOwner_CompletionAliasCoverage};
    size_t test_index;

    for (test_index = 0U;
         test_index < (sizeof(tests) / sizeof(tests[0]));
         test_index++) {
        if (tests[test_index]() != 0U) {
            return (int)(test_index + 1U);
        }
    }
    return 0;
}
