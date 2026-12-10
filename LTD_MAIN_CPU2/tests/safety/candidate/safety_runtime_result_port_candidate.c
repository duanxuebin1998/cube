/*
 * 模块职责：实现 host-only RESULT_PUBLISH fake port 的私有单槽和一次性能力生命周期。
 * 数据边界：静态槽保存完整 binding 值副本，不保存任何调用方指针或产品端口状态。
 * 权限边界：CRC32C 只检测随机损坏；本单线程模型不证明密码学来源或产品原子性。
 */
#include "safety_runtime_result_port_candidate.h"
#include "../../../Services/Safety/Internal/Core/safety_value_helpers_internal.h"

#include "Core/sensor_safe_crc32c.h"

#include <stdbool.h>
#include <stddef.h>
#include <string.h>

#define SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_ISSUE_OBJECT_COUNT 5UL
#define SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_PREPARE_OBJECT_COUNT 7UL
#define SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_COMMIT_OBJECT_COUNT 8UL
#define SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_CONSUME_OBJECT_COUNT 7UL
#define SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_TAG_BYTE_COUNT 36UL
#define SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_PREPARED_TAG_BYTE_COUNT 92UL

/* 单槽 canonical record 只在本翻译单元可见。 */
typedef struct {
    uint64_t port_incarnation_id;
    uint64_t next_authority_generation;
    uint32_t next_retry_generation;
    uint32_t initialized;
    uint32_t occupied;
    uint32_t consumed;
    SafetyRuntimeResultPortCandidateCapability capability;
    SafetyRuntimeResultBindingCandidate binding;
} SafetyRuntimeResultPortCandidateCanonicalRecord;

static SafetyRuntimeResultPortCandidateCanonicalRecord
    SafetyRuntimeResultPortCandidate_CanonicalRecord;

_Static_assert(sizeof(SafetyRuntimeResultPortCandidateCapability) ==
                   SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_CAPABILITY_SIZE,
               "runtime result port capability layout changed");
_Static_assert(offsetof(SafetyRuntimeResultPortCandidateCapability, type) ==
                   0UL,
               "runtime result port capability type offset changed");
_Static_assert(offsetof(SafetyRuntimeResultPortCandidateCapability, slot) ==
                   4UL,
               "runtime result port capability slot offset changed");
_Static_assert(offsetof(SafetyRuntimeResultPortCandidateCapability,
                        authority_generation) == 8UL,
               "runtime result port capability authority offset changed");
_Static_assert(offsetof(SafetyRuntimeResultPortCandidateCapability,
                        retry_generation) == 16UL,
               "runtime result port capability retry offset changed");
_Static_assert(offsetof(SafetyRuntimeResultPortCandidateCapability,
                        reserved_zero) == 20UL,
               "runtime result port capability reserved offset changed");
_Static_assert(offsetof(SafetyRuntimeResultPortCandidateCapability,
                        integrity_tag) == 24UL,
               "runtime result port capability tag offset changed");
_Static_assert(offsetof(SafetyRuntimeResultPortCandidateCapability,
                        integrity_tag_inverse) == 28UL,
               "runtime result port capability inverse offset changed");
_Static_assert(sizeof(SafetyRuntimeResultPortCandidatePreparedPublish) ==
                   SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_PREPARED_PUBLISH_SIZE,
               "runtime result port prepared publish layout changed");
_Static_assert(offsetof(SafetyRuntimeResultPortCandidatePreparedPublish,
                        schema_version) == 0UL,
               "runtime result port prepared schema offset changed");
_Static_assert(offsetof(SafetyRuntimeResultPortCandidatePreparedPublish,
                        struct_size) == 4UL,
               "runtime result port prepared size offset changed");
_Static_assert(offsetof(SafetyRuntimeResultPortCandidatePreparedPublish,
                        prepared_crc32c) == 8UL,
               "runtime result port prepared crc offset changed");
_Static_assert(offsetof(SafetyRuntimeResultPortCandidatePreparedPublish,
                        prepared_crc32c_inverse) == 12UL,
               "runtime result port prepared inverse offset changed");
_Static_assert(offsetof(SafetyRuntimeResultPortCandidatePreparedPublish,
                        expected_runtime_generation) == 16UL,
               "runtime result port prepared generation offset changed");
_Static_assert(offsetof(SafetyRuntimeResultPortCandidatePreparedPublish,
                        completed_at_ms) == 24UL,
               "runtime result port prepared time offset changed");
_Static_assert(offsetof(SafetyRuntimeResultPortCandidatePreparedPublish,
                        retry_generation) == 32UL,
               "runtime result port prepared retry offset changed");
_Static_assert(offsetof(SafetyRuntimeResultPortCandidatePreparedPublish,
                        reserved_zero) == 36UL,
               "runtime result port prepared reserved offset changed");
_Static_assert(offsetof(SafetyRuntimeResultPortCandidatePreparedPublish,
                        owner_state_crc32c) == 40UL,
               "runtime result port prepared owner crc offset changed");
_Static_assert(offsetof(SafetyRuntimeResultPortCandidatePreparedPublish,
                        owner_state_crc32c_inverse) == 44UL,
               "runtime result port prepared owner inverse offset changed");
_Static_assert(offsetof(SafetyRuntimeResultPortCandidatePreparedPublish,
                        binding_crc32c) == 48UL,
               "runtime result port prepared binding crc offset changed");
_Static_assert(offsetof(SafetyRuntimeResultPortCandidatePreparedPublish,
                        binding_crc32c_inverse) == 52UL,
               "runtime result port prepared binding inverse offset changed");
_Static_assert(offsetof(SafetyRuntimeResultPortCandidatePreparedPublish,
                        capability) == 56UL,
               "runtime result port prepared capability offset changed");

/* 命中重叠后仍扫描其余对象对，保留结果端口的完整预检。 */
static bool SafetyRuntimeResultPortCandidate_ObjectSetOverlaps(
    const SafetyValueObjectDescriptor *objects, size_t object_count)
{
    size_t left_index;
    size_t right_index;
    bool overlaps = false;

    for (left_index = 0U; left_index < object_count; left_index++) {
        for (right_index = left_index + 1U; right_index < object_count;
             right_index++) {
            if (SafetyValue_NonNullObjectsOverlap(
                    objects[left_index].bytes, objects[left_index].size,
                    objects[right_index].bytes, objects[right_index].size)) {
                overlaps = true;
            }
        }
    }
    return overlaps;
}

/* 在首次内容或私有槽访问前检查 Issue 的五个对象和十个无序对。 */
static bool SafetyRuntimeResultPortCandidate_IssueObjectsOverlap(
    const SafetyRuntimeOwnerCandidateState *current_owner,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    const SafetyRuntimeResultBindingCandidate *binding,
    const SafetyRuntimeResultPortCandidateCapability *out_capability)
{
    const SafetyValueObjectDescriptor objects
        [SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_ISSUE_OBJECT_COUNT] = {
            {(const unsigned char *)current_owner,
             sizeof(*current_owner)},
            {(const unsigned char *)input_context,
             sizeof(*input_context)},
            {(const unsigned char *)position_contract,
             sizeof(*position_contract)},
            {(const unsigned char *)binding, sizeof(*binding)},
            {(const unsigned char *)out_capability,
             sizeof(*out_capability)}};

    return SafetyRuntimeResultPortCandidate_ObjectSetOverlaps(
        objects,
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_ISSUE_OBJECT_COUNT);
}

/* 在首次内容或私有槽访问前检查 Prepare 的七个对象。 */
static bool SafetyRuntimeResultPortCandidate_PrepareObjectsOverlap(
    const SafetyRuntimeOwnerCandidateContext *expected_owner_context,
    const SafetyRuntimeOwnerCandidateState *current_owner,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    const SafetyRuntimeResultBindingCandidate *binding,
    const SafetyRuntimeResultPortCandidateCapability *capability,
    const SafetyRuntimeResultPortCandidatePreparedPublish *out_prepared_publish)
{
    const SafetyValueObjectDescriptor objects
        [SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_PREPARE_OBJECT_COUNT] = {
            {(const unsigned char *)expected_owner_context,
             sizeof(*expected_owner_context)},
            {(const unsigned char *)current_owner,
             sizeof(*current_owner)},
            {(const unsigned char *)input_context,
             sizeof(*input_context)},
            {(const unsigned char *)position_contract,
             sizeof(*position_contract)},
            {(const unsigned char *)binding, sizeof(*binding)},
            {(const unsigned char *)capability, sizeof(*capability)},
            {(const unsigned char *)out_prepared_publish,
             sizeof(*out_prepared_publish)}};

    return SafetyRuntimeResultPortCandidate_ObjectSetOverlaps(
        objects,
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_PREPARE_OBJECT_COUNT);
}

/* 在首次内容或私有槽访问前检查 Commit 的八个对象。 */
static bool SafetyRuntimeResultPortCandidate_CommitObjectsOverlap(
    const SafetyRuntimeOwnerCandidateContext *expected_owner_context,
    const SafetyRuntimeOwnerCandidateState *current_owner,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    const SafetyRuntimeResultBindingCandidate *binding,
    const SafetyRuntimeResultPortCandidateCapability *capability,
    const SafetyRuntimeResultPortCandidatePreparedPublish *prepared_publish,
    const SafetyRuntimeResultPortCandidateAdvance *out_advance)
{
    const SafetyValueObjectDescriptor objects
        [SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_COMMIT_OBJECT_COUNT] = {
            {(const unsigned char *)expected_owner_context,
             sizeof(*expected_owner_context)},
            {(const unsigned char *)current_owner,
             sizeof(*current_owner)},
            {(const unsigned char *)input_context,
             sizeof(*input_context)},
            {(const unsigned char *)position_contract,
             sizeof(*position_contract)},
            {(const unsigned char *)binding, sizeof(*binding)},
            {(const unsigned char *)capability, sizeof(*capability)},
            {(const unsigned char *)prepared_publish,
             sizeof(*prepared_publish)},
            {(const unsigned char *)out_advance,
             sizeof(*out_advance)}};

    return SafetyRuntimeResultPortCandidate_ObjectSetOverlaps(
        objects,
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_COMMIT_OBJECT_COUNT);
}

/* 在首次内容或私有槽访问前检查 Consume 的七个对象和二十一个无序对。 */
static bool SafetyRuntimeResultPortCandidate_ConsumeObjectsOverlap(
    const SafetyRuntimeOwnerCandidateContext *expected_owner_context,
    const SafetyRuntimeOwnerCandidateState *current_owner,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    const SafetyRuntimeResultBindingCandidate *binding,
    const SafetyRuntimeResultPortCandidateCapability *capability,
    const SafetyRuntimeResultPortCandidateAdvance *out_advance)
{
    const SafetyValueObjectDescriptor objects
        [SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_CONSUME_OBJECT_COUNT] = {
            {(const unsigned char *)expected_owner_context,
             sizeof(*expected_owner_context)},
            {(const unsigned char *)current_owner,
             sizeof(*current_owner)},
            {(const unsigned char *)input_context,
             sizeof(*input_context)},
            {(const unsigned char *)position_contract,
             sizeof(*position_contract)},
            {(const unsigned char *)binding, sizeof(*binding)},
            {(const unsigned char *)capability,
             sizeof(*capability)},
            {(const unsigned char *)out_advance,
             sizeof(*out_advance)}};

    return SafetyRuntimeResultPortCandidate_ObjectSetOverlaps(
        objects,
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_CONSUME_OBJECT_COUNT);
}

/* SRP1 域、端口 incarnation 和四个能力身份字段形成规范标签序列。 */
static uint32_t SafetyRuntimeResultPortCandidate_CalculateCapabilityTag(
    uint64_t port_incarnation_id,
    const SafetyRuntimeResultPortCandidateCapability *capability)
{
    uint8_t bytes[SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_TAG_BYTE_COUNT] = {0};
    size_t offset = 0U;

    bytes[offset] = (uint8_t)'S';
    offset++;
    bytes[offset] = (uint8_t)'R';
    offset++;
    bytes[offset] = (uint8_t)'P';
    offset++;
    bytes[offset] = (uint8_t)'1';
    offset++;
    SafetyValue_AppendU64Le(
        bytes, &offset, port_incarnation_id);
    SafetyValue_AppendU32Le(
        bytes, &offset, capability->type);
    SafetyValue_AppendU32Le(
        bytes, &offset, capability->slot);
    SafetyValue_AppendU64Le(
        bytes, &offset, capability->authority_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, capability->retry_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, capability->reserved_zero);

    return SensorSafeCrc32c_Calculate(bytes, offset);
}

/* 复核公开能力布局、保留终点、标签反码和规范 CRC32C。 */
static bool SafetyRuntimeResultPortCandidate_CapabilityIsValid(
    uint64_t port_incarnation_id,
    const SafetyRuntimeResultPortCandidateCapability *capability)
{
    if ((capability->type !=
         SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_CAPABILITY_TYPE_RESULT_PUBLISH) ||
        (capability->slot !=
         SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_SINGLE_SLOT) ||
        (capability->authority_generation <
         SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_INITIAL_COUNTER) ||
        (capability->authority_generation >
         SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_MAX_NORMAL_COUNTER) ||
        (capability->retry_generation <
         SAFETY_RUNTIME_OWNER_CANDIDATE_INITIAL_RETRY_GENERATION) ||
        (capability->retry_generation >
         SAFETY_RUNTIME_OWNER_CANDIDATE_MAX_NORMAL_RETRY_GENERATION) ||
        (capability->reserved_zero != 0U) ||
        (capability->integrity_tag_inverse !=
         (~capability->integrity_tag))) {
        return false;
    }

    return capability->integrity_tag ==
           SafetyRuntimeResultPortCandidate_CalculateCapabilityTag(
               port_incarnation_id, capability);
}

/* SRP2 域按逻辑字段封印准备值；不让结构体填充参与规范 CRC。 */
static uint32_t SafetyRuntimeResultPortCandidate_CalculatePreparedPublishCrc(
    uint64_t port_incarnation_id,
    const SafetyRuntimeResultPortCandidatePreparedPublish *prepared_publish)
{
    uint8_t bytes
        [SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_PREPARED_TAG_BYTE_COUNT] = {0};
    size_t offset = 0U;

    bytes[offset] = (uint8_t)'S';
    offset++;
    bytes[offset] = (uint8_t)'R';
    offset++;
    bytes[offset] = (uint8_t)'P';
    offset++;
    bytes[offset] = (uint8_t)'2';
    offset++;
    SafetyValue_AppendU64Le(
        bytes, &offset, port_incarnation_id);
    SafetyValue_AppendU32Le(
        bytes, &offset, prepared_publish->schema_version);
    SafetyValue_AppendU32Le(
        bytes, &offset, prepared_publish->struct_size);
    SafetyValue_AppendU64Le(
        bytes, &offset, prepared_publish->expected_runtime_generation);
    SafetyValue_AppendU64Le(
        bytes, &offset, prepared_publish->completed_at_ms);
    SafetyValue_AppendU32Le(
        bytes, &offset, prepared_publish->retry_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, prepared_publish->reserved_zero);
    SafetyValue_AppendU32Le(
        bytes, &offset, prepared_publish->owner_state_crc32c);
    SafetyValue_AppendU32Le(
        bytes, &offset, prepared_publish->owner_state_crc32c_inverse);
    SafetyValue_AppendU32Le(
        bytes, &offset, prepared_publish->binding_crc32c);
    SafetyValue_AppendU32Le(
        bytes, &offset, prepared_publish->binding_crc32c_inverse);
    SafetyValue_AppendU32Le(
        bytes, &offset, prepared_publish->capability.type);
    SafetyValue_AppendU32Le(
        bytes, &offset, prepared_publish->capability.slot);
    SafetyValue_AppendU64Le(
        bytes, &offset,
        prepared_publish->capability.authority_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, prepared_publish->capability.retry_generation);
    SafetyValue_AppendU32Le(
        bytes, &offset, prepared_publish->capability.reserved_zero);
    SafetyValue_AppendU32Le(
        bytes, &offset, prepared_publish->capability.integrity_tag);
    SafetyValue_AppendU32Le(
        bytes, &offset,
        prepared_publish->capability.integrity_tag_inverse);

    return SensorSafeCrc32c_Calculate(bytes, offset);
}

/* 复核准备值布局、三组反码、嵌套能力和 SRP2 规范 CRC。 */
static bool SafetyRuntimeResultPortCandidate_PreparedPublishIsValid(
    uint64_t port_incarnation_id,
    const SafetyRuntimeResultPortCandidatePreparedPublish *prepared_publish)
{
    if ((prepared_publish->schema_version !=
         SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_PREPARED_PUBLISH_SCHEMA_VERSION) ||
        (prepared_publish->struct_size !=
         SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_PREPARED_PUBLISH_SIZE) ||
        (prepared_publish->prepared_crc32c_inverse !=
         (~prepared_publish->prepared_crc32c)) ||
        (prepared_publish->retry_generation <
         SAFETY_RUNTIME_OWNER_CANDIDATE_INITIAL_RETRY_GENERATION) ||
        (prepared_publish->retry_generation >
         SAFETY_RUNTIME_OWNER_CANDIDATE_MAX_NORMAL_RETRY_GENERATION) ||
        (prepared_publish->reserved_zero != 0U) ||
        (prepared_publish->retry_generation !=
         prepared_publish->capability.retry_generation) ||
        (prepared_publish->owner_state_crc32c_inverse !=
         (~prepared_publish->owner_state_crc32c)) ||
        (prepared_publish->binding_crc32c_inverse !=
         (~prepared_publish->binding_crc32c)) ||
        (!SafetyRuntimeResultPortCandidate_CapabilityIsValid(
            port_incarnation_id, &prepared_publish->capability))) {
        return false;
    }

    return prepared_publish->prepared_crc32c ==
           SafetyRuntimeResultPortCandidate_CalculatePreparedPublishCrc(
               port_incarnation_id, prepared_publish);
}

/* owner 上下文按逻辑字段比较，不依赖结构体填充字节。 */
static bool SafetyRuntimeResultPortCandidate_ContextMatchesOwner(
    const SafetyRuntimeOwnerCandidateContext *context,
    const SafetyRuntimeOwnerCandidateState *owner)
{
    return (context->reserved_zero == 0U) &&
           (context->boot_incarnation_id ==
            owner->binding.boot_incarnation_id) &&
           (context->safety_session_epoch_id ==
            owner->binding.safety_session_epoch_id) &&
           (context->time_domain_id == owner->binding.time_domain_id) &&
           (context->config_generation ==
            owner->binding.config_generation) &&
           (context->config_crc32c == owner->binding.config_crc32c);
}

/* owner 上下文还必须与绑定内完整输入的身份字段一致。 */
static bool SafetyRuntimeResultPortCandidate_ContextMatchesBinding(
    const SafetyRuntimeOwnerCandidateContext *context,
    const SafetyRuntimeResultBindingCandidate *binding)
{
    return (context->boot_incarnation_id ==
            binding->input_context.boot_incarnation_id) &&
           (context->safety_session_epoch_id ==
            binding->input_context.safety_session_epoch_id) &&
           (context->time_domain_id ==
            binding->input_context.time_domain_id) &&
           (context->config_generation ==
            binding->input_context.config_generation) &&
           (context->config_crc32c ==
            binding->input_context.config_crc32c);
}

/* 动作票据按全部逻辑字段比较，不让编译器填充字节参与授权判断。 */
static bool SafetyRuntimeResultPortCandidate_ActionTicketsEqual(
    const SafetyRuntimeOwnerCandidateActionTicket *left,
    const SafetyRuntimeOwnerCandidateActionTicket *right)
{
    return (left->schema_version == right->schema_version) &&
           (left->struct_size == right->struct_size) &&
           (left->ticket_crc32c == right->ticket_crc32c) &&
           (left->ticket_crc32c_inverse == right->ticket_crc32c_inverse) &&
           (left->boot_incarnation_id == right->boot_incarnation_id) &&
           (left->safety_session_epoch_id ==
            right->safety_session_epoch_id) &&
           (left->runtime_generation == right->runtime_generation) &&
           (left->retry_generation == right->retry_generation) &&
           (left->time_domain_id == right->time_domain_id) &&
           (left->config_generation == right->config_generation) &&
           (left->config_crc32c == right->config_crc32c) &&
           (left->action_type == right->action_type) &&
           (left->action_id == right->action_id) &&
           (left->direction == right->direction) &&
           (left->speed_x100 == right->speed_x100) &&
           (left->frequency_hz_x1000 == right->frequency_hz_x1000) &&
           (left->sample_counter == right->sample_counter) &&
           (left->position_01mm == right->position_01mm) &&
           (left->fault_reason == right->fault_reason) &&
           (left->external_fault_code == right->external_fault_code) &&
           (left->source_input_crc32c == right->source_input_crc32c) &&
           (left->position_value_crc32c ==
            right->position_value_crc32c) &&
           (left->input_consume_deadline_ms ==
            right->input_consume_deadline_ms);
}

/* 复合输入按 schema 1 的全部逻辑字段比较，显式忽略四处对齐填充。 */
static bool SafetyRuntimeResultPortCandidate_InputSnapshotsEqual(
    const SafetyInputSnapshot *left,
    const SafetyInputSnapshot *right)
{
    return (left->schema_version == right->schema_version) &&
           (left->struct_size == right->struct_size) &&
           (left->content_crc32c == right->content_crc32c) &&
           (left->content_crc32c_inverse ==
            right->content_crc32c_inverse) &&
           (left->config_generation == right->config_generation) &&
           (left->config_crc32c == right->config_crc32c) &&
           (left->boot_incarnation_id == right->boot_incarnation_id) &&
           (left->safety_session_epoch_id ==
            right->safety_session_epoch_id) &&
           (left->time_domain_id == right->time_domain_id) &&
           (left->sensor_generation == right->sensor_generation) &&
           (left->sensor_value_receipt_tag ==
            right->sensor_value_receipt_tag) &&
           (left->sensor_sample_counter ==
            right->sensor_sample_counter) &&
           (left->frequency_hz_x1000 == right->frequency_hz_x1000) &&
           (left->frequency_unit_contract_id ==
            right->frequency_unit_contract_id) &&
           (left->sensor_data_age_ms == right->sensor_data_age_ms) &&
           (left->sensor_rx_sof_time_ms == right->sensor_rx_sof_time_ms) &&
           (left->sensor_rx_complete_time_ms ==
            right->sensor_rx_complete_time_ms) &&
           (left->sensor_sample_time_ms == right->sensor_sample_time_ms) &&
           (left->sensor_effective_age_ms ==
            right->sensor_effective_age_ms) &&
           (left->position_raw_count == right->position_raw_count) &&
           (left->position_generation == right->position_generation) &&
           (left->position_value_receipt_tag ==
            right->position_value_receipt_tag) &&
           (left->position_capture_time_ms ==
            right->position_capture_time_ms) &&
           (left->position_age_ms == right->position_age_ms) &&
           (left->motion_generation == right->motion_generation) &&
           (left->motion_fact_receipt_tag ==
            right->motion_fact_receipt_tag) &&
           (left->motion_accepted_action_receipt_tag ==
            right->motion_accepted_action_receipt_tag) &&
           (left->motion_applied_action_receipt_tag ==
            right->motion_applied_action_receipt_tag) &&
           (left->motion_direction == right->motion_direction) &&
           (left->motion_speed_x100 == right->motion_speed_x100) &&
           (left->motion_capture_time_ms ==
            right->motion_capture_time_ms) &&
           (left->motion_age_ms == right->motion_age_ms) &&
           (left->assembled_at_ms == right->assembled_at_ms) &&
           (left->sensor_input_max_age_ms ==
            right->sensor_input_max_age_ms) &&
           (left->position_max_age_ms == right->position_max_age_ms) &&
           (left->motion_max_age_ms == right->motion_max_age_ms) &&
           (left->max_input_skew_ms == right->max_input_skew_ms) &&
           (left->position_min_raw_count ==
            right->position_min_raw_count) &&
           (left->position_max_raw_count ==
            right->position_max_raw_count) &&
           (left->maximum_motion_speed_x100 ==
            right->maximum_motion_speed_x100) &&
           (left->post_stop_required == right->post_stop_required) &&
           (left->post_stop_counter_present ==
            right->post_stop_counter_present) &&
           (left->post_stop_barrier_sample_counter ==
            right->post_stop_barrier_sample_counter) &&
           (left->stop_receipt_tag == right->stop_receipt_tag) &&
           (left->stop_confirmed_at_ms == right->stop_confirmed_at_ms) &&
           (left->post_stop_input_deadline_ms ==
            right->post_stop_input_deadline_ms);
}

/* 结果内容按外层字段和完整来源快照比较，不比较对象表示。 */
static bool SafetyRuntimeResultPortCandidate_ResultContentsEqual(
    const SafetyResultContent *left,
    const SafetyResultContent *right)
{
    return (left->schema_version == right->schema_version) &&
           (left->struct_size == right->struct_size) &&
           (left->content_crc32c == right->content_crc32c) &&
           (left->content_crc32c_inverse ==
            right->content_crc32c_inverse) &&
           (left->closed_gate_epoch == right->closed_gate_epoch) &&
           (left->reserved_zero == right->reserved_zero) &&
           SafetyRuntimeResultPortCandidate_InputSnapshotsEqual(
               &left->source_input, &right->source_input);
}

/* 位置值按全部逻辑字段比较，不依赖结构体对齐或尾部填充。 */
static bool SafetyRuntimeResultPortCandidate_PositionValuesEqual(
    const SafetyPositionCoordinateCandidateValue *left,
    const SafetyPositionCoordinateCandidateValue *right)
{
    return (left->schema_version == right->schema_version) &&
           (left->struct_size == right->struct_size) &&
           (left->value_crc32c == right->value_crc32c) &&
           (left->value_crc32c_inverse == right->value_crc32c_inverse) &&
           (left->position_source_identity ==
            right->position_source_identity) &&
           (left->engineering_value == right->engineering_value) &&
           (left->coordinate_contract_id ==
            right->coordinate_contract_id) &&
           (left->coordinate_contract_generation ==
            right->coordinate_contract_generation) &&
           (left->coordinate_contract_crc32c ==
            right->coordinate_contract_crc32c) &&
           (left->engineering_unit_contract_id ==
            right->engineering_unit_contract_id) &&
           (left->position_count_mode == right->position_count_mode) &&
           (left->position_generation == right->position_generation) &&
           (left->position_value_receipt_tag ==
            right->position_value_receipt_tag) &&
           (left->raw_baseline_receipt_tag ==
            right->raw_baseline_receipt_tag) &&
           (left->position_raw_count == right->position_raw_count) &&
           (left->rounding_rule == right->rounding_rule) &&
           (left->reserved_zero_a == right->reserved_zero_a) &&
           (left->reserved_zero_b == right->reserved_zero_b);
}

/* 消费上下文按全部六个逻辑字段比较。 */
static bool SafetyRuntimeResultPortCandidate_InputContextsEqual(
    const SafetyFixedFrequencyInputProjectionContext *left,
    const SafetyFixedFrequencyInputProjectionContext *right)
{
    return (left->boot_incarnation_id == right->boot_incarnation_id) &&
           (left->safety_session_epoch_id ==
            right->safety_session_epoch_id) &&
           (left->time_domain_id == right->time_domain_id) &&
           (left->config_generation == right->config_generation) &&
           (left->config_crc32c == right->config_crc32c) &&
           (left->consume_deadline_ms == right->consume_deadline_ms);
}

/* 完整 binding 的 canonical 等值只由显式逻辑字段组成。 */
static bool SafetyRuntimeResultPortCandidate_BindingsEqual(
    const SafetyRuntimeResultBindingCandidate *left,
    const SafetyRuntimeResultBindingCandidate *right)
{
    return (left->schema_version == right->schema_version) &&
           (left->struct_size == right->struct_size) &&
           (left->binding_crc32c == right->binding_crc32c) &&
           (left->binding_crc32c_inverse ==
            right->binding_crc32c_inverse) &&
           (left->prepared_owner_state_crc32c ==
            right->prepared_owner_state_crc32c) &&
           (left->prepared_owner_state_crc32c_inverse ==
            right->prepared_owner_state_crc32c_inverse) &&
           SafetyRuntimeResultPortCandidate_ActionTicketsEqual(
               &left->action_ticket, &right->action_ticket) &&
           SafetyRuntimeResultPortCandidate_ResultContentsEqual(
               &left->result_content, &right->result_content) &&
           SafetyRuntimeResultPortCandidate_PositionValuesEqual(
               &left->position_value, &right->position_value) &&
           SafetyRuntimeResultPortCandidate_InputContextsEqual(
               &left->input_context, &right->input_context);
}

/* 三十二字节能力虽无填充，也按六个字段显式比较以固定审查口径。 */
static bool SafetyRuntimeResultPortCandidate_CapabilitiesEqual(
    const SafetyRuntimeResultPortCandidateCapability *left,
    const SafetyRuntimeResultPortCandidateCapability *right)
{
    return (left->type == right->type) &&
           (left->slot == right->slot) &&
           (left->authority_generation == right->authority_generation) &&
           (left->retry_generation == right->retry_generation) &&
           (left->reserved_zero == right->reserved_zero) &&
           (left->integrity_tag == right->integrity_tag) &&
           (left->integrity_tag_inverse == right->integrity_tag_inverse);
}

/* 准备值必须与 Commit 当前显式参数和两份外层封印逐字段相同。 */
static bool SafetyRuntimeResultPortCandidate_PreparedPublishMatchesInputs(
    const SafetyRuntimeResultPortCandidatePreparedPublish *prepared_publish,
    uint64_t expected_runtime_generation,
    uint64_t completed_at_ms,
    const SafetyRuntimeOwnerCandidateState *owner,
    const SafetyRuntimeResultBindingCandidate *binding,
    const SafetyRuntimeResultPortCandidateCapability *capability)
{
    return (prepared_publish->expected_runtime_generation ==
            expected_runtime_generation) &&
           (prepared_publish->completed_at_ms == completed_at_ms) &&
           (prepared_publish->retry_generation ==
            binding->action_ticket.retry_generation) &&
           (prepared_publish->retry_generation ==
            capability->retry_generation) &&
           (prepared_publish->owner_state_crc32c ==
            owner->binding.state_crc32c) &&
           (prepared_publish->owner_state_crc32c_inverse ==
            owner->binding.state_crc32c_inverse) &&
           (prepared_publish->binding_crc32c == binding->binding_crc32c) &&
           (prepared_publish->binding_crc32c_inverse ==
            binding->binding_crc32c_inverse) &&
           SafetyRuntimeResultPortCandidate_CapabilitiesEqual(
               &prepared_publish->capability, capability);
}

/* 两张票据除封印和重试代次外必须完全相同，且后一代严格加一。 */
static bool SafetyRuntimeResultPortCandidate_ActionTicketsAreRetrySuccessors(
    const SafetyRuntimeOwnerCandidateActionTicket *previous,
    const SafetyRuntimeOwnerCandidateActionTicket *next)
{
    return (previous->retry_generation <
            SAFETY_RUNTIME_OWNER_CANDIDATE_MAX_NORMAL_RETRY_GENERATION) &&
           (next->retry_generation == previous->retry_generation + 1U) &&
           (previous->schema_version == next->schema_version) &&
           (previous->struct_size == next->struct_size) &&
           (previous->boot_incarnation_id == next->boot_incarnation_id) &&
           (previous->safety_session_epoch_id ==
            next->safety_session_epoch_id) &&
           (previous->runtime_generation == next->runtime_generation) &&
           (previous->time_domain_id == next->time_domain_id) &&
           (previous->config_generation == next->config_generation) &&
           (previous->config_crc32c == next->config_crc32c) &&
           (previous->action_type == next->action_type) &&
           (previous->action_id == next->action_id) &&
           (previous->direction == next->direction) &&
           (previous->speed_x100 == next->speed_x100) &&
           (previous->frequency_hz_x1000 == next->frequency_hz_x1000) &&
           (previous->sample_counter == next->sample_counter) &&
           (previous->position_01mm == next->position_01mm) &&
           (previous->fault_reason == next->fault_reason) &&
           (previous->external_fault_code == next->external_fault_code) &&
           (previous->source_input_crc32c == next->source_input_crc32c) &&
           (previous->position_value_crc32c ==
            next->position_value_crc32c) &&
           (previous->input_consume_deadline_ms ==
            next->input_consume_deadline_ms);
}

/* 重试绑定只允许动作票据推进一代，其余完整发布输入保持不变。 */
static bool SafetyRuntimeResultPortCandidate_BindingsAreRetrySuccessors(
    const SafetyRuntimeResultBindingCandidate *previous,
    const SafetyRuntimeResultBindingCandidate *next)
{
    return (previous->schema_version == next->schema_version) &&
           (previous->struct_size == next->struct_size) &&
           (previous->prepared_owner_state_crc32c ==
            next->prepared_owner_state_crc32c) &&
           (previous->prepared_owner_state_crc32c_inverse ==
            next->prepared_owner_state_crc32c_inverse) &&
           SafetyRuntimeResultPortCandidate_ActionTicketsAreRetrySuccessors(
               &previous->action_ticket, &next->action_ticket) &&
           SafetyRuntimeResultPortCandidate_ResultContentsEqual(
               &previous->result_content, &next->result_content) &&
           SafetyRuntimeResultPortCandidate_PositionValuesEqual(
               &previous->position_value, &next->position_value) &&
           SafetyRuntimeResultPortCandidate_InputContextsEqual(
               &previous->input_context, &next->input_context);
}

/* 把 owner 结果映射到保持 raw 0/1 语义的统一候选结果域。 */
static SafetyRuntimeResultPortCandidateResult
SafetyRuntimeResultPortCandidate_MapOwnerResult(
    SafetyRuntimeOwnerCandidateResult owner_result)
{
    SafetyRuntimeResultPortCandidateResult result;

    switch (owner_result) {
        case SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK:
            result = SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK;
            break;
        case SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED:
            result = SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED;
            break;
        case SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_INVALID_ARGUMENT:
            result = SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OWNER_INVALID_ARGUMENT;
            break;
        case SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_CONTEXT_INVALID:
            result = SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OWNER_CONTEXT_INVALID;
            break;
        case SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_STATE_INVALID:
            result = SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OWNER_STATE_INVALID;
            break;
        case SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_CONTEXT_MISMATCH:
            result = SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OWNER_CONTEXT_MISMATCH;
            break;
        case SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_GENERATION_MISMATCH:
            result = SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OWNER_GENERATION_MISMATCH;
            break;
        case SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_GENERATION_EXHAUSTED:
            result = SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OWNER_GENERATION_EXHAUSTED;
            break;
        case SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_RUNTIME_ERROR:
        default:
            result = SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR;
            break;
    }

    return result;
}

/*
 * Prepare 和 Commit 共用同一只读复核顺序；该顺序保持旧组合入口的结果分类。
 * 成功只表示输入可交给最终 Tick，不修改私有槽或任何调用方对象。
 */
static SafetyRuntimeResultPortCandidateResult
SafetyRuntimeResultPortCandidate_ValidatePublishCopies(
    const SafetyRuntimeOwnerCandidateContext *expected_owner_context,
    uint64_t expected_runtime_generation,
    const SafetyRuntimeOwnerCandidateState *current_owner,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    uint32_t expected_position_unit_contract_id,
    const SafetyRuntimeResultBindingCandidate *binding,
    const SafetyRuntimeResultPortCandidateCapability *capability,
    uint64_t completed_at_ms)
{
    if (SafetyRuntimeResultPortCandidate_CanonicalRecord.initialized == 0U) {
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_NOT_INITIALIZED;
    }
    if (SafetyRuntimeResultPortCandidate_CanonicalRecord.occupied == 0U) {
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_SLOT_EMPTY;
    }
    if (!SafetyRuntimeResultPortCandidate_CapabilityIsValid(
            SafetyRuntimeResultPortCandidate_CanonicalRecord
                .port_incarnation_id,
            capability)) {
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_CAPABILITY_INVALID;
    }
    if (!SafetyRuntimeResultPortCandidate_CapabilitiesEqual(
            capability,
            &SafetyRuntimeResultPortCandidate_CanonicalRecord.capability)) {
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_CAPABILITY_MISMATCH;
    }
    if (SafetyRuntimeResultPortCandidate_CanonicalRecord.consumed != 0U) {
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_CAPABILITY_REPLAYED;
    }
    if ((!SafetyRuntimeResultPortCandidate_ContextMatchesOwner(
             expected_owner_context, current_owner)) ||
        (!SafetyRuntimeResultPortCandidate_ContextMatchesBinding(
             expected_owner_context, binding))) {
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_CONTEXT_MISMATCH;
    }
    if (!SafetyRuntimeResultBindingCandidate_IsValidForOwner(
            current_owner,
            input_context,
            position_contract,
            expected_position_unit_contract_id,
            binding)) {
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_BINDING_INVALID;
    }
    if (!SafetyRuntimeResultPortCandidate_BindingsEqual(
            binding,
            &SafetyRuntimeResultPortCandidate_CanonicalRecord.binding)) {
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_BINDING_MISMATCH;
    }
    if (binding->action_ticket.retry_generation !=
        capability->retry_generation) {
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_BINDING_MISMATCH;
    }
    if (completed_at_ms >=
        binding->action_ticket.input_consume_deadline_ms) {
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_DEADLINE_EXPIRED;
    }
    if (completed_at_ms < current_owner->runtime.last_now_ms) {
        return
            SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_COMPLETION_TIME_INVALID;
    }
    if (expected_runtime_generation !=
        current_owner->binding.runtime_generation) {
        return
            SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OWNER_GENERATION_MISMATCH;
    }
    if (current_owner->binding.runtime_generation ==
        SAFETY_RUNTIME_OWNER_CANDIDATE_MAX_NORMAL_GENERATION) {
        return
            SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OWNER_GENERATION_EXHAUSTED;
    }

    return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK;
}

/* 只允许 BSS 初态建立一次非零 host incarnation。 */
SafetyRuntimeResultPortCandidateResult
SafetyRuntimeResultPortCandidate_Init(uint64_t port_incarnation_id)
{
    SafetyRuntimeResultPortCandidateCanonicalRecord candidate;

    if (port_incarnation_id == UINT64_C(0)) {
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (SafetyRuntimeResultPortCandidate_CanonicalRecord.initialized != 0U) {
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_ALREADY_INITIALIZED;
    }

    (void)memset(&candidate, 0, sizeof(candidate));
    candidate.port_incarnation_id = port_incarnation_id;
    candidate.next_authority_generation =
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_INITIAL_COUNTER;
    candidate.next_retry_generation =
        SAFETY_RUNTIME_OWNER_CANDIDATE_INITIAL_RETRY_GENERATION;
    candidate.initialized = 1U;
    (void)memcpy(
        &SafetyRuntimeResultPortCandidate_CanonicalRecord,
        &candidate,
        sizeof(candidate));
    return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK;
}

/* 复核完整绑定后，在私有单槽中签发一个不可覆盖的 host-only 能力。 */
SafetyRuntimeResultPortCandidateResult
SafetyRuntimeResultPortCandidate_IssueCapability(
    const SafetyRuntimeOwnerCandidateState *current_owner,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    uint32_t expected_position_unit_contract_id,
    const SafetyRuntimeResultBindingCandidate *binding,
    SafetyRuntimeResultPortCandidateCapability *out_capability)
{
    SafetyRuntimeOwnerCandidateState owner_copy;
    SafetyFixedFrequencyInputProjectionContext context_copy;
    SafetyPositionCoordinateCandidate contract_copy;
    SafetyRuntimeResultBindingCandidate binding_copy;
    SafetyRuntimeResultPortCandidateCapability capability_candidate;
    uint64_t authority_generation;
    uint32_t retry_generation;

    if (SafetyRuntimeResultPortCandidate_IssueObjectsOverlap(
            current_owner,
            input_context,
            position_contract,
            binding,
            out_capability)) {
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (out_capability == NULL) {
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if ((current_owner == NULL) || (input_context == NULL) ||
        (position_contract == NULL) || (binding == NULL)) {
        (void)memset(out_capability, 0, sizeof(*out_capability));
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memcpy(&owner_copy, current_owner, sizeof(owner_copy));
    (void)memcpy(&context_copy, input_context, sizeof(context_copy));
    (void)memcpy(&contract_copy, position_contract, sizeof(contract_copy));
    (void)memcpy(&binding_copy, binding, sizeof(binding_copy));
    (void)memset(out_capability, 0, sizeof(*out_capability));

    if (SafetyRuntimeResultPortCandidate_CanonicalRecord.initialized == 0U) {
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_NOT_INITIALIZED;
    }
    if (!SafetyRuntimeResultBindingCandidate_IsValidForOwner(
            &owner_copy,
            &context_copy,
            &contract_copy,
            expected_position_unit_contract_id,
            &binding_copy)) {
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_BINDING_INVALID;
    }

    authority_generation =
        SafetyRuntimeResultPortCandidate_CanonicalRecord
            .next_authority_generation;
    if ((SafetyRuntimeResultPortCandidate_CanonicalRecord.occupied != 0U) &&
        (SafetyRuntimeResultPortCandidate_CanonicalRecord.consumed != 0U)) {
        SafetyRuntimeResultPortCandidate_CanonicalRecord
            .next_retry_generation =
            SAFETY_RUNTIME_OWNER_CANDIDATE_INITIAL_RETRY_GENERATION;
    }
    retry_generation =
        SafetyRuntimeResultPortCandidate_CanonicalRecord
            .next_retry_generation;
    if ((authority_generation <
         SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_INITIAL_COUNTER) ||
        (authority_generation >
         SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_MAX_NORMAL_COUNTER) ||
        (retry_generation <
         SAFETY_RUNTIME_OWNER_CANDIDATE_INITIAL_RETRY_GENERATION) ||
        (retry_generation >
         SAFETY_RUNTIME_OWNER_CANDIDATE_MAX_NORMAL_RETRY_GENERATION)) {
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_COUNTER_EXHAUSTED;
    }
    if ((SafetyRuntimeResultPortCandidate_CanonicalRecord.occupied != 0U) &&
        (SafetyRuntimeResultPortCandidate_CanonicalRecord.consumed == 0U) &&
        (!SafetyRuntimeResultPortCandidate_BindingsAreRetrySuccessors(
            &SafetyRuntimeResultPortCandidate_CanonicalRecord.binding,
            &binding_copy))) {
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_SLOT_BUSY;
    }
    if (binding_copy.action_ticket.retry_generation != retry_generation) {
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_BINDING_MISMATCH;
    }

    (void)memset(&capability_candidate, 0, sizeof(capability_candidate));
    capability_candidate.type =
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_CAPABILITY_TYPE_RESULT_PUBLISH;
    capability_candidate.slot =
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_SINGLE_SLOT;
    capability_candidate.authority_generation = authority_generation;
    capability_candidate.retry_generation = retry_generation;
    capability_candidate.integrity_tag =
        SafetyRuntimeResultPortCandidate_CalculateCapabilityTag(
            SafetyRuntimeResultPortCandidate_CanonicalRecord
                .port_incarnation_id,
            &capability_candidate);
    capability_candidate.integrity_tag_inverse =
        ~capability_candidate.integrity_tag;

    (void)memcpy(
        &SafetyRuntimeResultPortCandidate_CanonicalRecord.binding,
        &binding_copy,
        sizeof(binding_copy));
    (void)memcpy(
        &SafetyRuntimeResultPortCandidate_CanonicalRecord.capability,
        &capability_candidate,
        sizeof(capability_candidate));
    SafetyRuntimeResultPortCandidate_CanonicalRecord.occupied = 1U;
    SafetyRuntimeResultPortCandidate_CanonicalRecord.consumed = 0U;
    SafetyRuntimeResultPortCandidate_CanonicalRecord
        .next_authority_generation = authority_generation + UINT64_C(1);
    SafetyRuntimeResultPortCandidate_CanonicalRecord.next_retry_generation =
        retry_generation + UINT32_C(1);
    (void)memcpy(
        out_capability,
        &capability_candidate,
        sizeof(*out_capability));
    return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK;
}

/* 直接构造 RESULT_PUBLISH 规范完成事件，避免通用 completion builder 旁路。 */
static SafetyRuntimeEvent
SafetyRuntimeResultPortCandidate_MakePublishCompletedEvent(
    const SafetyRuntimeResultBindingCandidate *binding,
    uint64_t completed_at_ms)
{
    SafetyRuntimeEvent event;

    (void)memset(&event, 0, sizeof(event));
    event.type = SAFETY_RUNTIME_EVENT_ACTION_COMPLETED;
    event.now_ms = completed_at_ms;
    event.action_id = binding->action_ticket.action_id;
    event.action_type = SAFETY_RUNTIME_ACTION_RESULT_PUBLISH;
    event.port_status = SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    return event;
}

/* 只读复核全部发布输入并形成可重复的八十八字节准备值。 */
SafetyRuntimeResultPortCandidateResult
SafetyRuntimeResultPortCandidate_PreparePublish(
    const SafetyRuntimeOwnerCandidateContext *expected_owner_context,
    uint64_t expected_runtime_generation,
    const SafetyRuntimeOwnerCandidateState *current_owner,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    uint32_t expected_position_unit_contract_id,
    const SafetyRuntimeResultBindingCandidate *binding,
    const SafetyRuntimeResultPortCandidateCapability *capability,
    uint64_t completed_at_ms,
    SafetyRuntimeResultPortCandidatePreparedPublish *out_prepared_publish)
{
    SafetyRuntimeOwnerCandidateContext owner_context_copy;
    SafetyRuntimeOwnerCandidateState owner_copy;
    SafetyFixedFrequencyInputProjectionContext input_context_copy;
    SafetyPositionCoordinateCandidate position_contract_copy;
    SafetyRuntimeResultBindingCandidate binding_copy;
    SafetyRuntimeResultPortCandidateCapability capability_copy;
    SafetyRuntimeResultPortCandidatePreparedPublish candidate;
    SafetyRuntimeResultPortCandidateResult result;

    if (SafetyRuntimeResultPortCandidate_PrepareObjectsOverlap(
            expected_owner_context,
            current_owner,
            input_context,
            position_contract,
            binding,
            capability,
            out_prepared_publish)) {
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (out_prepared_publish == NULL) {
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if ((expected_owner_context == NULL) || (current_owner == NULL) ||
        (input_context == NULL) || (position_contract == NULL) ||
        (binding == NULL) || (capability == NULL)) {
        (void)memset(
            out_prepared_publish, 0, sizeof(*out_prepared_publish));
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memcpy(
        &owner_context_copy,
        expected_owner_context,
        sizeof(owner_context_copy));
    (void)memcpy(&owner_copy, current_owner, sizeof(owner_copy));
    (void)memcpy(
        &input_context_copy, input_context, sizeof(input_context_copy));
    (void)memcpy(
        &position_contract_copy,
        position_contract,
        sizeof(position_contract_copy));
    (void)memcpy(&binding_copy, binding, sizeof(binding_copy));
    (void)memcpy(&capability_copy, capability, sizeof(capability_copy));
    (void)memset(
        out_prepared_publish, 0, sizeof(*out_prepared_publish));
    (void)memset(&candidate, 0, sizeof(candidate));

    result = SafetyRuntimeResultPortCandidate_ValidatePublishCopies(
        &owner_context_copy,
        expected_runtime_generation,
        &owner_copy,
        &input_context_copy,
        &position_contract_copy,
        expected_position_unit_contract_id,
        &binding_copy,
        &capability_copy,
        completed_at_ms);
    if (result != SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK) {
        return result;
    }

    candidate.schema_version =
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_PREPARED_PUBLISH_SCHEMA_VERSION;
    candidate.struct_size =
        SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_PREPARED_PUBLISH_SIZE;
    candidate.expected_runtime_generation = expected_runtime_generation;
    candidate.completed_at_ms = completed_at_ms;
    candidate.retry_generation = binding_copy.action_ticket.retry_generation;
    candidate.owner_state_crc32c = owner_copy.binding.state_crc32c;
    candidate.owner_state_crc32c_inverse =
        owner_copy.binding.state_crc32c_inverse;
    candidate.binding_crc32c = binding_copy.binding_crc32c;
    candidate.binding_crc32c_inverse = binding_copy.binding_crc32c_inverse;
    (void)memcpy(
        &candidate.capability,
        &capability_copy,
        sizeof(candidate.capability));
    candidate.prepared_crc32c =
        SafetyRuntimeResultPortCandidate_CalculatePreparedPublishCrc(
            SafetyRuntimeResultPortCandidate_CanonicalRecord
                .port_incarnation_id,
            &candidate);
    candidate.prepared_crc32c_inverse = ~candidate.prepared_crc32c;
    (void)memcpy(
        out_prepared_publish, &candidate, sizeof(*out_prepared_publish));
    return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK;
}

/* 完整重验准备值和当前纯值后，恰好推进一次 owner 并退休能力。 */
SafetyRuntimeResultPortCandidateResult
SafetyRuntimeResultPortCandidate_CommitPreparedPublish(
    const SafetyRuntimeOwnerCandidateContext *expected_owner_context,
    uint64_t expected_runtime_generation,
    const SafetyRuntimeOwnerCandidateState *current_owner,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    uint32_t expected_position_unit_contract_id,
    const SafetyRuntimeResultBindingCandidate *binding,
    const SafetyRuntimeResultPortCandidateCapability *capability,
    uint64_t completed_at_ms,
    const SafetyRuntimeResultPortCandidatePreparedPublish *prepared_publish,
    SafetyRuntimeResultPortCandidateAdvance *out_advance)
{
    SafetyRuntimeOwnerCandidateContext owner_context_copy;
    SafetyRuntimeOwnerCandidateState owner_copy;
    SafetyFixedFrequencyInputProjectionContext input_context_copy;
    SafetyPositionCoordinateCandidate position_contract_copy;
    SafetyRuntimeResultBindingCandidate binding_copy;
    SafetyRuntimeResultPortCandidateCapability capability_copy;
    SafetyRuntimeResultPortCandidatePreparedPublish prepared_copy;
    SafetyRuntimeResultPortCandidateAdvance candidate;
    SafetyRuntimeEvent event;
    SafetyRuntimeOwnerCandidateResult owner_result;
    SafetyRuntimeResultPortCandidateResult result;

    if (SafetyRuntimeResultPortCandidate_CommitObjectsOverlap(
            expected_owner_context,
            current_owner,
            input_context,
            position_contract,
            binding,
            capability,
            prepared_publish,
            out_advance)) {
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (out_advance == NULL) {
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if ((expected_owner_context == NULL) || (current_owner == NULL) ||
        (input_context == NULL) || (position_contract == NULL) ||
        (binding == NULL) || (capability == NULL) ||
        (prepared_publish == NULL)) {
        (void)memset(out_advance, 0, sizeof(*out_advance));
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memcpy(
        &owner_context_copy,
        expected_owner_context,
        sizeof(owner_context_copy));
    (void)memcpy(&owner_copy, current_owner, sizeof(owner_copy));
    (void)memcpy(
        &input_context_copy, input_context, sizeof(input_context_copy));
    (void)memcpy(
        &position_contract_copy,
        position_contract,
        sizeof(position_contract_copy));
    (void)memcpy(&binding_copy, binding, sizeof(binding_copy));
    (void)memcpy(&capability_copy, capability, sizeof(capability_copy));
    (void)memcpy(
        &prepared_copy, prepared_publish, sizeof(prepared_copy));
    (void)memset(out_advance, 0, sizeof(*out_advance));
    (void)memset(&candidate, 0, sizeof(candidate));

    if (!SafetyRuntimeResultPortCandidate_PreparedPublishIsValid(
            SafetyRuntimeResultPortCandidate_CanonicalRecord
                .port_incarnation_id,
            &prepared_copy)) {
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_PREPARED_INVALID;
    }
    result = SafetyRuntimeResultPortCandidate_ValidatePublishCopies(
        &owner_context_copy,
        expected_runtime_generation,
        &owner_copy,
        &input_context_copy,
        &position_contract_copy,
        expected_position_unit_contract_id,
        &binding_copy,
        &capability_copy,
        completed_at_ms);
    if (result != SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK) {
        return result;
    }
    if (!SafetyRuntimeResultPortCandidate_PreparedPublishMatchesInputs(
            &prepared_copy,
            expected_runtime_generation,
            completed_at_ms,
            &owner_copy,
            &binding_copy,
            &capability_copy)) {
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_PREPARED_MISMATCH;
    }

    event = SafetyRuntimeResultPortCandidate_MakePublishCompletedEvent(
        &binding_copy, completed_at_ms);
    owner_result = SafetyRuntimeOwnerCandidate_Tick(
        &owner_context_copy,
        expected_runtime_generation,
        &owner_copy,
        &event,
        &candidate.owner_advance);
    result = SafetyRuntimeResultPortCandidate_MapOwnerResult(owner_result);
    if ((result != SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK) &&
        (result !=
         SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED)) {
        return result;
    }

    (void)memcpy(
        &candidate.consumed_capability,
        &capability_copy,
        sizeof(candidate.consumed_capability));
    if (result == SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK) {
        (void)memcpy(
            &candidate.published_content,
            &binding_copy.result_content,
            sizeof(candidate.published_content));
    }
    SafetyRuntimeResultPortCandidate_CanonicalRecord.consumed = 1U;
    (void)memcpy(out_advance, &candidate, sizeof(*out_advance));
    return result;
}

/* 旧单调用 ABI 只组合两阶段；即时准备值不改变原有结果分类。 */
SafetyRuntimeResultPortCandidateResult
SafetyRuntimeResultPortCandidate_PublishConsumeAndAdvanceOwner(
    const SafetyRuntimeOwnerCandidateContext *expected_owner_context,
    uint64_t expected_runtime_generation,
    const SafetyRuntimeOwnerCandidateState *current_owner,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    uint32_t expected_position_unit_contract_id,
    const SafetyRuntimeResultBindingCandidate *binding,
    const SafetyRuntimeResultPortCandidateCapability *capability,
    uint64_t completed_at_ms,
    SafetyRuntimeResultPortCandidateAdvance *out_advance)
{
    SafetyRuntimeResultPortCandidatePreparedPublish prepared_publish;
    SafetyRuntimeResultPortCandidateResult result;

    if (SafetyRuntimeResultPortCandidate_ConsumeObjectsOverlap(
            expected_owner_context,
            current_owner,
            input_context,
            position_contract,
            binding,
            capability,
            out_advance)) {
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (out_advance == NULL) {
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if ((expected_owner_context == NULL) || (current_owner == NULL) ||
        (input_context == NULL) || (position_contract == NULL) ||
        (binding == NULL) || (capability == NULL)) {
        (void)memset(out_advance, 0, sizeof(*out_advance));
        return SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memset(out_advance, 0, sizeof(*out_advance));
    result = SafetyRuntimeResultPortCandidate_PreparePublish(
        expected_owner_context,
        expected_runtime_generation,
        current_owner,
        input_context,
        position_contract,
        expected_position_unit_contract_id,
        binding,
        capability,
        completed_at_ms,
        &prepared_publish);
    if (result != SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK) {
        return result;
    }

    return SafetyRuntimeResultPortCandidate_CommitPreparedPublish(
        expected_owner_context,
        expected_runtime_generation,
        current_owner,
        input_context,
        position_contract,
        expected_position_unit_contract_id,
        binding,
        capability,
        completed_at_ms,
        &prepared_publish,
        out_advance);
}

#if defined(SAFETY_RUNTIME_VALIDATION_HOOKS)
/* 恢复私有槽的全零 BSS 形态，供每个独立主机用例重新建立 incarnation。 */
void SafetyRuntimeResultPortCandidate_ValidationReset(void)
{
    (void)memset(
        &SafetyRuntimeResultPortCandidate_CanonicalRecord,
        0,
        sizeof(SafetyRuntimeResultPortCandidate_CanonicalRecord));
}

/* 注入下一次签发计数；公开签发入口仍负责拒绝保留值和回绕。 */
void SafetyRuntimeResultPortCandidate_ValidationSetNextCounters(
    uint64_t next_authority_generation,
    uint32_t next_retry_generation)
{
    SafetyRuntimeResultPortCandidate_CanonicalRecord
        .next_authority_generation = next_authority_generation;
    SafetyRuntimeResultPortCandidate_CanonicalRecord.next_retry_generation =
        next_retry_generation;
}
#endif
