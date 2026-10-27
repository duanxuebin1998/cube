/*
 * 模块职责：定义 host-only RESULT_PUBLISH fake port 的一次性能力和组合推进接口。
 * 数据边界：能力只引用本模块私有单槽中的完整绑定副本，不保存调用方指针。
 * 集成边界：本候选不属于产品 ABI，不提供真实端口、密码学认证、临界区或结果门许可。
 */
#ifndef SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_H_
#define SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_H_

#include <stdint.h>

#include "safety_runtime_result_binding_candidate.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 能力固定布局和单槽常量只服务同一构建内的 host-only 验证。 */
#define SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_CAPABILITY_SIZE 32UL
#define SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_CAPABILITY_TYPE_RESULT_PUBLISH 1UL
#define SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_SINGLE_SLOT 1UL
#define SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_PREPARED_PUBLISH_SCHEMA_VERSION \
    2UL
#define SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_PREPARED_PUBLISH_SIZE 88UL

/* 终点规则与 owner 代际一致；三个保留值均不得用于新能力。 */
#define SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_INITIAL_COUNTER UINT64_C(1)
#define SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESERVED_COUNTER \
    (UINT64_MAX - UINT64_C(1))
#define SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_MAX_NORMAL_COUNTER \
    (SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESERVED_COUNTER - UINT64_C(1))

/*
 * 固定三十二字节能力只携带类型、槽、两个单调计数和随机损坏检测标签。
 * 标签不是 MAC；持有或改写本值本身不构成产品权限。
 */
typedef struct {
    uint32_t type;
    uint32_t slot;
    uint64_t authority_generation;
    uint32_t retry_generation;
    uint32_t reserved_zero;
    uint32_t integrity_tag;
    uint32_t integrity_tag_inverse;
} SafetyRuntimeResultPortCandidateCapability;

/*
 * 八十八字节准备值封印预期 owner 代际、重试代次、完成时刻和两份输入摘要。
 * 本值不是发布回执；只有完整重验后的 Commit 才能推进 owner 和退休能力。
 */
typedef struct {
    uint32_t schema_version;
    uint32_t struct_size;
    uint32_t prepared_crc32c;
    uint32_t prepared_crc32c_inverse;
    uint64_t expected_runtime_generation;
    uint64_t completed_at_ms;
    uint32_t retry_generation;
    uint32_t reserved_zero;
    uint32_t owner_state_crc32c;
    uint32_t owner_state_crc32c_inverse;
    uint32_t binding_crc32c;
    uint32_t binding_crc32c_inverse;
    SafetyRuntimeResultPortCandidateCapability capability;
} SafetyRuntimeResultPortCandidatePreparedPublish;

/*
 * 组合调用的完整输出；只有 RESULT_OK 才包含 published_content。
 * COMMITTED_FAULT_LOCKED 只包含已提交 owner advance 和 consumed_capability。
 */
typedef struct {
    SafetyRuntimeOwnerCandidateAdvance owner_advance;
    SafetyResultContent published_content;
    SafetyRuntimeResultPortCandidateCapability consumed_capability;
} SafetyRuntimeResultPortCandidateAdvance;

/* raw 0/1 与 fault handoff 的继续路由保持兼容，其余失败值从 2 开始。 */
typedef enum {
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK = 0,
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED = 1,
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_INVALID_ARGUMENT = 2,
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_NOT_INITIALIZED = 3,
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_ALREADY_INITIALIZED = 4,
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_SLOT_EMPTY = 5,
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_SLOT_BUSY = 6,
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_COUNTER_EXHAUSTED = 7,
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_CAPABILITY_INVALID = 8,
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_CAPABILITY_MISMATCH = 9,
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_CAPABILITY_REPLAYED = 10,
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_CONTEXT_MISMATCH = 11,
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_BINDING_INVALID = 12,
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_BINDING_MISMATCH = 13,
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_DEADLINE_EXPIRED = 14,
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_COMPLETION_TIME_INVALID = 15,
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OWNER_INVALID_ARGUMENT = 16,
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OWNER_CONTEXT_INVALID = 17,
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OWNER_STATE_INVALID = 18,
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OWNER_CONTEXT_MISMATCH = 19,
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OWNER_GENERATION_MISMATCH = 20,
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OWNER_GENERATION_EXHAUSTED = 21,
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR = 22,
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_PREPARED_INVALID = 23,
    SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_PREPARED_MISMATCH = 24
} SafetyRuntimeResultPortCandidateResult;

/*
 * 函数用途：以非零端口 incarnation 建立本进程唯一的 host-only 私有单槽。
 * 调用场景：独立主机测试在首次签发前调用一次。
 * 关键约束：重复初始化被拒绝；测试重置只在 VALIDATION_HOOKS 下可用。
 */
SafetyRuntimeResultPortCandidateResult
SafetyRuntimeResultPortCandidate_Init(uint64_t port_incarnation_id);

/*
 * 函数用途：从仍属于当前 owner 的完整结果绑定签发本次端口尝试的一次性能力。
 * 调用场景：首次尝试使用 owner 票据；重试先严格推进 binding 的 retry_generation 再调用。
 * 关键约束：五个对象全部两两独立；重叠先拒绝并保持对象和私有槽，
 *           其它失败清零独立输出；只允许同一逻辑绑定的相邻代次替换活跃能力。
 */
SafetyRuntimeResultPortCandidateResult
SafetyRuntimeResultPortCandidate_IssueCapability(
    const SafetyRuntimeOwnerCandidateState *current_owner,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    uint32_t expected_position_unit_contract_id,
    const SafetyRuntimeResultBindingCandidate *binding,
    SafetyRuntimeResultPortCandidateCapability *out_capability);

/*
 * 函数用途：只读重验发布输入并形成可重复、规范封印的准备值。
 * 调用场景：publication coordinator 在任何可失败的后续发布步骤前冻结提交输入。
 * 关键约束：七个外部对象全部两两独立；重叠先拒绝并保持对象，
 *           其它失败清零独立输出；不调用 Tick，不写私有槽且不消费能力。
 */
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
    SafetyRuntimeResultPortCandidatePreparedPublish *out_prepared_publish);

/*
 * 函数用途：完整重验准备值和当前发布输入后，唯一一次推进 owner。
 * 调用场景：publication coordinator 的最终提交点。
 * 关键约束：八个外部对象全部两两独立；重叠先拒绝并保持对象，
 *           其它失败清零独立输出；只有 OK 或 COMMITTED_FAULT_LOCKED
 *           才退休能力，且两种提交结果都只调用一次 OwnerCandidate_Tick。
 */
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
    SafetyRuntimeResultPortCandidateAdvance *out_advance);

/*
 * 函数用途：兼容旧接口，在同一 host 调用内依次准备并提交一次性能力。
 * 调用场景：fake result port 已取得完成时刻后执行 RESULT_PUBLISH 组合步骤。
 * 关键约束：七个对象全部两两独立；重叠先拒绝并保持对象和私有槽，
 *           其它失败清零独立输出；时窗为 last_now_ms <= completed_at_ms < deadline；
 *           成功路径只调用一次 OwnerCandidate_Tick，且不经过通用 completion builder。
 */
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
    SafetyRuntimeResultPortCandidateAdvance *out_advance);

#if defined(SAFETY_RUNTIME_VALIDATION_HOOKS)
/* 仅供独立主机测试恢复 BSS 初态；产品构建不得定义该宏。 */
void SafetyRuntimeResultPortCandidate_ValidationReset(void);

/* 仅供主机测试注入下一次签发计数，包括保留终点值。 */
void SafetyRuntimeResultPortCandidate_ValidationSetNextCounters(
    uint64_t next_authority_generation,
    uint32_t next_retry_generation);
#endif

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_H_ */
