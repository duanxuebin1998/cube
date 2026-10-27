/*
 * 模块职责：定义主机候选验证使用的安全测量会话不可变配置值对象。
 * 数据边界：组合独立安全代次、测量与输出快照、解析后时序及方式 5 配置。
 * 集成边界：本接口不属于产品 Public ABI，不捕获参数、不查询注册表，也不签发准入或运行许可。
 */
#ifndef SAFETY_SESSION_CONFIG_CANDIDATE_H_
#define SAFETY_SESSION_CONFIG_CANDIDATE_H_

#include <stdbool.h>
#include <stdint.h>

#include "safety_config_generation_candidate.h"
#include "safety_config_snapshot.h"
#include "safety_fixed_frequency.h"
#include "safety_output_config_candidate.h"
#include "safety_resolved_timing_constraints_candidate.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 主机候选会话配置结构版本。 */
#define SAFETY_SESSION_CONFIG_CANDIDATE_SCHEMA_VERSION 6UL
/* Schema 6 冻结 AO 全部原值、参与状态及四路同代输出配置，不增加持久参数仓。 */
#define SAFETY_SESSION_CONFIG_CANDIDATE_STRUCT_SIZE 384UL

/* 候选组合结果；成功只表示输入值自洽，不表示获得产品运行权限。 */
typedef enum {
    SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_OK = 0,
    SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_INVALID_ARGUMENT,
    SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_CONFIG_INVALID,
    SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_GENERATION_INVALID,
    SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_GENERATION_SOURCE_MISMATCH,
    SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_TIMING_OR_IDENTITY_INVALID,
    SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_CONFIG_IDENTITY_MISMATCH,
    SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_PROJECTION_INVALID,
    SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_OUTPUT_CONFIG_INVALID
} SafetySessionConfigCandidateResult;

/*
 * 候选对象保留独立安全代次和四份已校验值；外层封印按固定小端逻辑字段序列计算。
 * 对象不保存来源指针，不包含会话身份、位置换算、端口句柄或运行状态。
 */
typedef struct {
    uint32_t schema_version;
    uint32_t struct_size;
    uint32_t session_config_crc32c;
    uint32_t session_config_crc32c_inverse;
    uint32_t safety_config_generation;
    SafetyConfigSnapshot config_snapshot;
    SafetyResolvedTimingConstraintsCandidate resolved_timing_constraints;
    SafetyFixedFrequencyConfig fixed_frequency;
    SafetyOutputConfigCandidate output_config;
} SafetySessionConfigCandidate;

/*
 * 函数用途：把安全代次及同一提交身份下的测量、时序和输出值组合为会话配置。
 * 调用场景：主机候选验证，以及未来正式准入所有者完成来源验证后的值准备研究。
 * 关键约束：先局部复制全部输入再清空输出，允许任一输入与输出存储重叠；失败不发布部分对象。
 */
SafetySessionConfigCandidateResult SafetySessionConfigCandidate_Compose(
    const SafetyConfigSnapshot *config_snapshot,
    const SafetyConfigGenerationCandidateState *generation_state,
    const SafetyResolvedTimingConstraintsCandidate *timing_constraints,
    const SafetyResolvedTimingIdentityCandidate *expected_timing_identity,
    const SafetyOutputConfigCandidate *output_config,
    SafetySessionConfigCandidate *out_candidate);

/*
 * 函数用途：复核会话配置候选的嵌套封印、配置身份、方式 5 投影和外层封印。
 * 调用场景：主机复制、重放和逐字段损坏验证。
 * 关键约束：true 只表示纯值自洽，不证明身份来源、时序 authority、准入或运行许可有效。
 */
bool SafetySessionConfigCandidate_IsValidForIdentity(
    const SafetySessionConfigCandidate *candidate,
    const SafetyResolvedTimingIdentityCandidate *expected_timing_identity);

#if defined(SAFETY_RUNTIME_VALIDATION_HOOKS)
/* 仅供候选主机测试核对人工重封对象；产品构建不得定义该宏。 */
uint32_t SafetySessionConfigCandidate_CalculateCrc(
    const SafetySessionConfigCandidate *candidate);
#endif

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_SESSION_CONFIG_CANDIDATE_H_ */
