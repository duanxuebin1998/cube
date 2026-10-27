/*
 * 模块职责：定义主机候选验证使用的安全位置坐标不可变纯值合同。
 * 数据边界：合同冻结位置源、raw 基线、带符号原点、极性、有理数换算和闭区间边界。
 * 集成边界：本接口不属于产品 Public ABI，不读取参数或硬件，不切换位置源，也不签发 authority 或 receipt。
 */
#ifndef SAFETY_POSITION_COORDINATE_CANDIDATE_H_
#define SAFETY_POSITION_COORDINATE_CANDIDATE_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 候选对象版本和固定结构长度。 */
#define SAFETY_POSITION_COORDINATE_CANDIDATE_SCHEMA_VERSION 1UL
#define SAFETY_POSITION_COORDINATE_CANDIDATE_DEFINITION_SIZE 88UL
#define SAFETY_POSITION_COORDINATE_CANDIDATE_CONTRACT_SIZE 104UL
#define SAFETY_POSITION_COORDINATE_CANDIDATE_RAW_SAMPLE_SIZE 40UL
#define SAFETY_POSITION_COORDINATE_CANDIDATE_VALUE_SIZE 80UL
#define SAFETY_POSITION_COORDINATE_CANDIDATE_AUTO_SWITCH_DISABLED 0UL
#define SAFETY_POSITION_COORDINATE_CANDIDATE_GENERATION_TERMINAL \
    (UINT32_MAX - 1UL)

/* 普通参数中两种已定义的计数模式；合同不替调用方选择实际模式。 */
typedef enum {
    SAFETY_POSITION_COORDINATE_CANDIDATE_COUNT_MODE_ENCODER = 0,
    SAFETY_POSITION_COORDINATE_CANDIDATE_COUNT_MODE_MOTOR = 1
} SafetyPositionCoordinateCandidateCountMode;

/* 极性只决定 raw 增量与工程坐标增量的方向关系。 */
typedef enum {
    SAFETY_POSITION_COORDINATE_CANDIDATE_POLARITY_OPPOSITE = -1,
    SAFETY_POSITION_COORDINATE_CANDIDATE_POLARITY_SAME = 1
} SafetyPositionCoordinateCandidatePolarity;

/* Schema 1 只允许最近值舍入，精确半值远离零。 */
typedef enum {
    SAFETY_POSITION_COORDINATE_CANDIDATE_ROUND_NEAREST_TIES_AWAY = 0
} SafetyPositionCoordinateCandidateRounding;

/* 候选结果只描述纯值校验或换算结果，不表示产品准入。 */
typedef enum {
    SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK = 0,
    SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT = 1,
    SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_SOURCE_POLICY_INVALID = 2,
    SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_IDENTITY_INVALID = 3,
    SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_BASELINE_INVALID = 4,
    SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_CONVERSION_INVALID = 5,
    SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_BOUNDS_INVALID = 6,
    SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_CONTRACT_INVALID = 7,
    SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_CONTRACT_IDENTITY_MISMATCH = 8,
    SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_SOURCE_IDENTITY_MISMATCH = 9,
    SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_BASELINE_RECEIPT_MISMATCH = 10,
    SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_SAMPLE_IDENTITY_INVALID = 11,
    SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_RAW_OUT_OF_RANGE = 12,
    SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_ARITHMETIC_OVERFLOW = 13,
    SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_ENGINEERING_OUT_OF_RANGE = 14,
    SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_VALUE_INVALID = 15,
    SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_UNIT_CONTRACT_MISMATCH = 16,
    SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INT32_OUT_OF_RANGE = 17,
    SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INPUT_SNAPSHOT_INVALID = 18,
    SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INPUT_POSITION_MISMATCH = 19
} SafetyPositionCoordinateCandidateResult;

/*
 * 调用方提供的合同定义；数值来源和批准状态均由本候选之外的 authority 负责。
 * 有效定义固定禁止安全会话内自动切换位置源。
 */
typedef struct {
    uint64_t position_source_identity;
    int64_t engineering_origin;
    int64_t engineering_min;
    int64_t engineering_max;
    uint32_t coordinate_contract_id;
    uint32_t coordinate_contract_generation;
    uint32_t engineering_unit_contract_id;
    uint32_t position_count_mode;
    uint32_t position_source_auto_switch;
    uint32_t raw_baseline_receipt_tag;
    int32_t raw_baseline_count;
    int32_t polarity;
    uint32_t scale_numerator;
    uint32_t scale_denominator;
    int32_t raw_min_count;
    int32_t raw_max_count;
    uint32_t rounding_rule;
    uint32_t reserved_zero;
} SafetyPositionCoordinateCandidateDefinition;

/* 合同封印定义的全部逻辑字段；CRC32C 不构成来源认证或 authority。 */
typedef struct {
    uint32_t schema_version;
    uint32_t struct_size;
    uint32_t contract_crc32c;
    uint32_t contract_crc32c_inverse;
    SafetyPositionCoordinateCandidateDefinition definition;
} SafetyPositionCoordinateCandidate;

/*
 * 单个 raw 样本携带合同、位置源和基线身份。
 * position generation 和 value receipt 是逐样本 live 值，不冻结为合同常量。
 */
typedef struct {
    uint64_t position_source_identity;
    uint32_t coordinate_contract_id;
    uint32_t coordinate_contract_generation;
    uint32_t position_count_mode;
    uint32_t position_generation;
    uint32_t position_value_receipt_tag;
    uint32_t raw_baseline_receipt_tag;
    int32_t position_raw_count;
    uint32_t reserved_zero;
} SafetyPositionCoordinateCandidateRawSample;

/* 换算结果保留全部必要身份和 raw 值，避免调用方重新拼接来源。 */
typedef struct {
    uint32_t schema_version;
    uint32_t struct_size;
    uint32_t value_crc32c;
    uint32_t value_crc32c_inverse;
    uint64_t position_source_identity;
    int64_t engineering_value;
    uint32_t coordinate_contract_id;
    uint32_t coordinate_contract_generation;
    uint32_t coordinate_contract_crc32c;
    uint32_t engineering_unit_contract_id;
    uint32_t position_count_mode;
    uint32_t position_generation;
    uint32_t position_value_receipt_tag;
    uint32_t raw_baseline_receipt_tag;
    int32_t position_raw_count;
    uint32_t rounding_rule;
    uint32_t reserved_zero_a;
    uint32_t reserved_zero_b;
} SafetyPositionCoordinateCandidateValue;

/*
 * 函数用途：校验一份调用方定义并构造带固定 CRC32C 的不可变合同。
 * 调用场景：主机候选验证，以及未来正式 authority 已批准数值后的值准备研究。
 * 关键约束：定义和输出对象任意字节重叠时在首次内容读写前拒绝且对象不变；其它失败清零独立输出。
 */
SafetyPositionCoordinateCandidateResult
SafetyPositionCoordinateCandidate_Build(
    const SafetyPositionCoordinateCandidateDefinition *definition,
    SafetyPositionCoordinateCandidate *out_contract);

/*
 * 函数用途：复核合同布局、语义、端点换算和规范化内容封印。
 * 调用场景：候选合同复制、故障注入或换算前调用。
 * 关键约束：true 只表示纯值自洽，不证明 ID、generation、source 或 baseline receipt 的正式来源。
 */
bool SafetyPositionCoordinateCandidate_IsValid(
    const SafetyPositionCoordinateCandidate *contract);

/*
 * 函数用途：按不可变合同把一份已绑定来源的 raw 样本换算为工程值。
 * 调用场景：主机验证固定源、固定基线和全整数有理数换算。
 * 关键约束：三个对象任意两者重叠时在首次内容读写前拒绝且对象不变；其它失败清零独立输出。
 */
SafetyPositionCoordinateCandidateResult
SafetyPositionCoordinateCandidate_Convert(
    const SafetyPositionCoordinateCandidate *contract,
    const SafetyPositionCoordinateCandidateRawSample *sample,
    SafetyPositionCoordinateCandidateValue *out_value);

/*
 * 函数用途：复核一个候选工程值是否完整绑定指定合同且可由其 raw 值唯一重算。
 * 调用场景：主机复制、交叉混配和逐字段损坏验证。
 * 关键约束：两个输入对象任意字节重叠时直接拒绝；本函数不判断结果当前是否仍获准发布。
 */
bool SafetyPositionCoordinateCandidate_ValueMatches(
    const SafetyPositionCoordinateCandidate *contract,
    const SafetyPositionCoordinateCandidateValue *value);

/*
 * 函数用途：把已绑定合同的工程值按调用方批准的单位合同受检窄化为 int32_t。
 * 调用场景：主机验证现有运行核位置表示的可表示性边界。
 * 关键约束：调用方必须提供非保留的批准单位 ID；成功不证明该 ID 表示产品 0.1 mm。
 *           三个对象任意重叠时在首次内容读写前拒绝且对象不变；其它失败清零独立输出。
 */
SafetyPositionCoordinateCandidateResult
SafetyPositionCoordinateCandidate_NarrowEngineeringValueToInt32(
    const SafetyPositionCoordinateCandidate *contract,
    const SafetyPositionCoordinateCandidateValue *value,
    uint32_t expected_engineering_unit_contract_id,
    int32_t *out_engineering_value);

#if defined(SAFETY_RUNTIME_VALIDATION_HOOKS)
/* 仅供候选主机测试重封人工损坏对象；产品构建不得定义该宏。 */
uint32_t SafetyPositionCoordinateCandidate_CalculateContractCrc(
    const SafetyPositionCoordinateCandidate *contract);
uint32_t SafetyPositionCoordinateCandidate_CalculateValueCrc(
    const SafetyPositionCoordinateCandidateValue *value);
#endif

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_POSITION_COORDINATE_CANDIDATE_H_ */
