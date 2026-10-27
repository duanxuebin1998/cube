/*
 * 模块职责：定义普通持久化完成事件到独立安全配置代次的纯值映射候选。
 * 数据边界：只保存调用方提供的 ordinary 完成身份、投运收据标签和独立递增的 safety generation。
 * 集成边界：本接口不属于产品 Public ABI，不访问 ParamStorage、FRAM、命令入口或安全测量入口。
 * 权限边界：Init 只建立测试对象，不代表 recommission authority，也不得用于重置已发布产品状态。
 * 代次边界：首个有效 safety generation 固定为 1；0 只表示未投运。
 */
#ifndef SAFETY_CONFIG_GENERATION_CANDIDATE_H_
#define SAFETY_CONFIG_GENERATION_CANDIDATE_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SAFETY_CONFIG_GENERATION_CANDIDATE_SCHEMA_VERSION 2UL
#define SAFETY_CONFIG_GENERATION_CANDIDATE_STATE_SIZE 60UL
#define SAFETY_CONFIG_GENERATION_CANDIDATE_FIRST_GENERATION 1UL

/* 候选调用结果；维护锁应用成功后不再接受新的完成事件。 */
typedef enum {
    SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_OK = 0,
    SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_NO_CHANGE = 1,
    SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_MAINTENANCE_LOCK_APPLIED = 2,
    SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_INVALID_ARGUMENT = 3,
    SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_POLICY_INVALID = 4,
    SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_STATE_INVALID = 5,
    SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_COMPLETION_INVALID = 6,
    SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_ORDINARY_ROLLBACK = 7,
    SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_ORDINARY_CONFLICT = 8,
    SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_ALREADY_LOCKED = 9,
    SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_COMMISSIONING_REQUIRED = 10,
    SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_COMMISSIONING_RECEIPT_INVALID = 11,
    SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_ACTIVE_SESSION = 12,
    SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_ELIGIBILITY_REVOKED = 13,
    SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_ALREADY_ELIGIBLE = 14,
    SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_FACTORY_RESET_AUDIT_INVALID = 15,
    SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_FACTORY_RESET_AUDIT_CONFLICT = 16
} SafetyConfigGenerationCandidateResult;

/* 投运资格状态；固定宽度状态结构中以 uint32_t 保存该枚举值。 */
typedef enum {
    SAFETY_CONFIG_GENERATION_CANDIDATE_ELIGIBILITY_UNCOMMISSIONED = 0,
    SAFETY_CONFIG_GENERATION_CANDIDATE_ELIGIBILITY_ELIGIBLE = 1,
    SAFETY_CONFIG_GENERATION_CANDIDATE_ELIGIBILITY_REVOKED = 2
} SafetyConfigGenerationCandidateEligibility;

/*
 * ordinary 完成事实只提供排序身份和持久化内容身份。
 * ordinary_generation 可以从零开始，但 UINT32_MAX 保留给 ordinary 侧耗尽状态。
 */
typedef struct {
    uint32_t ordinary_generation;
    uint32_t persisted_crc32;
} SafetyConfigGenerationCandidateCompletion;

/*
 * 三个标签只绑定上层已经验证的本机投运事实，不是认证凭据或完整审计记录。
 * 0 和 UINT32_MAX 保留为无效值；候选不生成、不验证也不持久化这些标签。
 */
typedef struct {
    uint32_t local_authority_receipt_tag;
    uint32_t commissioning_audit_receipt_tag;
    uint32_t coordinate_baseline_receipt_tag;
} SafetyConfigGenerationCandidateCommissioningReceipt;

/*
 * 固定宽度候选状态；不声明为持久化布局或正式 authority。
 * first_safety_generation 必须等于固定值 1，并作为封印字段检测错误迁移记录。
 * maintenance_lock_threshold 是第一个禁止签发的 safety generation。
 * factory_reset_audit_receipt_tag 在重新投运后仍保留最近一次资格撤销身份。
 */
typedef struct {
    uint32_t schema_version;
    uint32_t struct_size;
    uint32_t state_crc32c;
    uint32_t state_crc32c_inverse;
    uint32_t first_safety_generation;
    uint32_t maintenance_lock_threshold;
    uint32_t last_ordinary_generation;
    uint32_t last_persisted_crc32;
    uint32_t safety_generation;
    uint32_t eligibility;
    uint32_t maintenance_locked;
    uint32_t local_authority_receipt_tag;
    uint32_t commissioning_audit_receipt_tag;
    uint32_t coordinate_baseline_receipt_tag;
    uint32_t factory_reset_audit_receipt_tag;
} SafetyConfigGenerationCandidateState;

/*
 * 函数用途：建立尚未消费 ordinary 完成事件的纯值候选状态。
 * 调用场景：主机测试冻结代次映射行为。
 * 关键约束：初值必须等于 1 且严格小于阈值，阈值不能为 UINT32_MAX；无效输入清零非空输出。
 */
SafetyConfigGenerationCandidateResult SafetyConfigGenerationCandidate_Init(
    uint32_t first_safety_generation,
    uint32_t maintenance_lock_threshold,
    SafetyConfigGenerationCandidateState *state);

/*
 * 函数用途：在已投运且无活动安全会话时把 ordinary 完成事实映射为下一 safety generation。
 * 调用场景：主机测试验证幂等重放、顺序推进、回退、活动会话拒绝和耗尽前维护锁。
 * 关键约束：本接口不能建立或恢复投运资格；失败和 NO_CHANGE 保持状态逐字节不变。
 */
SafetyConfigGenerationCandidateResult SafetyConfigGenerationCandidate_ApplyCompletion(
    SafetyConfigGenerationCandidateState *state,
    SafetyConfigGenerationCandidateCompletion completion,
    bool safety_session_active);

/*
 * 函数用途：以调用方已验证的本机投运收据建立或恢复安全资格并绑定 ordinary 配置身份。
 * 调用场景：主机测试验证首次投运、恢复出厂后的重新投运和代次耗尽前维护锁。
 * 关键约束：只有 UNCOMMISSIONED 或 REVOKED 可进入；撤销后不得复用当前投运审计标签，活动会话期间保持不变。
 */
SafetyConfigGenerationCandidateResult SafetyConfigGenerationCandidate_ApplyCommissioning(
    SafetyConfigGenerationCandidateState *state,
    SafetyConfigGenerationCandidateCompletion completion,
    SafetyConfigGenerationCandidateCommissioningReceipt receipt,
    bool safety_session_active);

/*
 * 函数用途：在恢复出厂事实到达时保留安全代次和既有投运审计，同时撤销安全资格。
 * 调用场景：主机测试验证资格撤销、幂等重放、审计冲突和活动会话拒绝。
 * 关键约束：不清零代次或投运收据；撤销态冲突或重新投运后最近标签重放不得覆盖审计。
 */
SafetyConfigGenerationCandidateResult SafetyConfigGenerationCandidate_RevokeForFactoryReset(
    SafetyConfigGenerationCandidateState *state,
    uint32_t factory_reset_audit_receipt_tag,
    bool safety_session_active);

/*
 * 函数用途：校验候选状态的策略、边界、维护锁语义和 CRC32C。
 * 调用场景：每次映射前及主机损坏注入后。
 * 关键约束：CRC32C 只检测随机损坏，不构成持久化、来源或 recommission 权威。
 */
bool SafetyConfigGenerationCandidate_IsValid(
    const SafetyConfigGenerationCandidateState *state);

#if defined(SAFETY_RUNTIME_VALIDATION_HOOKS)
/* 仅供候选主机测试重封人工损坏对象；产品构建不得定义该宏。 */
uint32_t SafetyConfigGenerationCandidate_CalculateCrc(
    const SafetyConfigGenerationCandidateState *state);
#endif

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_CONFIG_GENERATION_CANDIDATE_H_ */
