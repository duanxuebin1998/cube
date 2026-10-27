/*
 * 测试职责：验证候选配置、复合输入、位置换算、真实转换观测和稳定结果之间的纯内存安全测量流水线。
 * 执行边界：只使用合成值与 host-only 私有结果端口能力，不访问 HAL、真实端口、普通测量或产品发布门。
 */
#include "safety_test_value_helpers.h"
#include "safety_config_source_integrity.h"
#include "safety_test_config_fixture.h"
#include "safety_motion_input_source_candidate.h"
#include "safety_output_binding_candidate.h"
#include "safety_position_input_binding_candidate.h"
#include "safety_position_input_source_candidate.h"
#include "safety_result_invalidate_candidate.h"
#include "safety_result_publish_candidate.h"
#include "safety_result_snapshot_candidate.h"
#include "safety_result_update_publish_candidate.h"
#include "safety_runtime_fault_handoff_candidate.h"
#include "safety_runtime_fault_result_close_candidate.h"
#include "safety_runtime_ingress_candidate.h"
#include "safety_runtime_owner_candidate.h"
#include "safety_runtime_projection_candidate.h"
#include "safety_runtime_result_binding_candidate.h"
#include "safety_runtime_result_port_candidate.h"
#include "safety_sensor_input_source_candidate.h"
#include "safety_stable_result_candidate.h"

#include "Profiles/sensor_safe_profile.h"
#include "Profiles/sensor_safe_profile_dm4.h"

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

#define TEST_PIPELINE_BOOT_ID UINT64_C(0x1020304050607080)
#define TEST_PIPELINE_SESSION_ID UINT64_C(0x1122334455667788)
#define TEST_PIPELINE_TIME_DOMAIN 3UL
#define TEST_PIPELINE_SENSOR_ADDRESS 0x10U
#define TEST_PIPELINE_POSITION_UNIT 11UL
#define TEST_PIPELINE_POSITION_RAW 5000
#define TEST_PIPELINE_SOURCE_MAX_AGE_MS 100UL
#define TEST_PIPELINE_POSITION_SOURCE_ID UINT64_C(0x8877665544332211)
#define TEST_PIPELINE_MOTION_SOURCE_ID UINT64_C(0x9988776655443322)
#define TEST_PIPELINE_POSITION_01MM 50000
#define TEST_PIPELINE_POST_STOP_COUNTER 42UL
#define TEST_PIPELINE_STOP_TIME_MS UINT64_C(1007)
#define TEST_PIPELINE_POST_STOP_DEADLINE_MS UINT64_C(1050)
#define TEST_PIPELINE_DISTINCT_SAFETY_GENERATION \
    SAFETY_CONFIG_GENERATION_CANDIDATE_FIRST_GENERATION
#define TEST_PIPELINE_RESULT_PORT_INCARNATION \
    UINT64_C(0x6A5B4C3D2E1F1021)
#define TEST_PIPELINE_SYNTHETIC_EXTERNAL_FAULT_CODE UINT32_C(1)
#define TEST_PIPELINE_SECOND_SYNTHETIC_EXTERNAL_FAULT_CODE UINT32_C(2)

/* 一条流水线固定使用的会话、运行配置、位置合同和消费上下文。 */
typedef struct {
    SafetySessionConfigCandidate session;
    SafetyResolvedTimingIdentityCandidate timing_identity;
    SafetyRuntimeProjectionLimitsCandidate projection_limits;
    SafetyRuntimeConfig runtime_config;
    SafetyPositionCoordinateCandidate position_contract;
    SafetyFixedFrequencyInputProjectionContext input_context;
    SafetyRuntimeOwnerCandidateContext owner_context;
} TestSafetyInterfacePipelineFixture;

/* fake sink 只记录交接请求，不宣称四项产品义务已经执行。 */
typedef struct {
    uint32_t call_count;
    SafetyRuntimeFaultHandoffCandidateDecision last_decision;
} TestSafetyInterfacePipelineFaultHandoffSink;

/* 保存到 RESULT_PUBLISH 待决点的全部独立输入和一个非发布票据对照。 */
typedef struct {
    TestSafetyInterfacePipelineFixture fixture;
    TestSafetyInterfacePipelineFaultHandoffSink fault_handoff_sink;
    SafetyRuntimeOwnerCandidateState owner_state;
    SafetyRuntimeOwnerCandidateState start_owner_state;
    SafetyRuntimeOwnerCandidateActionTicket start_ticket;
    SafetyRuntimeAction publish_action;
    SafetyRuntimeOwnerCandidateActionTicket publish_ticket;
    SafetyInputSnapshot source_input;
    SafetyPositionCoordinateCandidateValue position_value;
    SafetyStableResultCandidateState stable_state;
    SafetyResultContent stable_content;
} TestSafetyInterfacePipelinePendingResult;

_Static_assert(
    SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR == 17,
    "interface pipeline ingress result count mismatch");
_Static_assert(
    SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_RUNTIME_ERROR == 8,
    "interface pipeline owner result count mismatch");
_Static_assert(
    SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_FACT_INVALID == 6,
    "interface pipeline completion result count mismatch");
_Static_assert(
    SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_BINDING_INVALID == 10,
    "interface pipeline result binding count mismatch");

/* 为部分重叠测试提供保持各目标类型自然对齐的正偏移对象。 */
#define TEST_PIPELINE_DEFINE_SHIFTED_TYPE(name_, type_) \
    typedef struct {                                      \
        uint32_t prefix;                                  \
        type_ value;                                      \
    } name_

TEST_PIPELINE_DEFINE_SHIFTED_TYPE(
    TestPipelineShiftedSession,
    SafetySessionConfigCandidate);
TEST_PIPELINE_DEFINE_SHIFTED_TYPE(
    TestPipelineShiftedTimingIdentity,
    SafetyResolvedTimingIdentityCandidate);
TEST_PIPELINE_DEFINE_SHIFTED_TYPE(
    TestPipelineShiftedProjectionLimits,
    SafetyRuntimeProjectionLimitsCandidate);
TEST_PIPELINE_DEFINE_SHIFTED_TYPE(
    TestPipelineShiftedRuntimeConfig,
    SafetyRuntimeConfig);
TEST_PIPELINE_DEFINE_SHIFTED_TYPE(
    TestPipelineShiftedInputSnapshot,
    SafetyInputSnapshot);
TEST_PIPELINE_DEFINE_SHIFTED_TYPE(
    TestPipelineShiftedInputContext,
    SafetyFixedFrequencyInputProjectionContext);
TEST_PIPELINE_DEFINE_SHIFTED_TYPE(
    TestPipelineShiftedPositionContract,
    SafetyPositionCoordinateCandidate);
TEST_PIPELINE_DEFINE_SHIFTED_TYPE(
    TestPipelineShiftedPositionValue,
    SafetyPositionCoordinateCandidateValue);
TEST_PIPELINE_DEFINE_SHIFTED_TYPE(
    TestPipelineShiftedRuntimeSample,
    SafetyRuntimeSample);

#undef TEST_PIPELINE_DEFINE_SHIFTED_TYPE

/* 每个正偏移必须落在其余最小对象内部，且不能破坏目标类型自然对齐。 */
_Static_assert(
    (offsetof(TestPipelineShiftedSession, value) > 0U) &&
        (offsetof(TestPipelineShiftedSession, value) <
         sizeof(SafetyRuntimeProjectionLimitsCandidate)),
    "shifted session must start inside every config object");
_Static_assert(
    (offsetof(TestPipelineShiftedTimingIdentity, value) > 0U) &&
        (offsetof(TestPipelineShiftedTimingIdentity, value) <
         sizeof(SafetyRuntimeProjectionLimitsCandidate)),
    "shifted timing identity must start inside every config object");
_Static_assert(
    (offsetof(TestPipelineShiftedProjectionLimits, value) > 0U) &&
        (offsetof(TestPipelineShiftedProjectionLimits, value) <
         sizeof(SafetyRuntimeProjectionLimitsCandidate)),
    "shifted limits must start inside every config object");
_Static_assert(
    (offsetof(TestPipelineShiftedRuntimeConfig, value) > 0U) &&
        (offsetof(TestPipelineShiftedRuntimeConfig, value) <
         sizeof(SafetyRuntimeProjectionLimitsCandidate)),
    "shifted runtime config must start inside every config object");
_Static_assert(
    (offsetof(TestPipelineShiftedInputSnapshot, value) > 0U) &&
        (offsetof(TestPipelineShiftedInputSnapshot, value) <
         sizeof(SafetyRuntimeSample)),
    "shifted input snapshot must start inside every sample object");
_Static_assert(
    (offsetof(TestPipelineShiftedInputContext, value) > 0U) &&
        (offsetof(TestPipelineShiftedInputContext, value) <
         sizeof(SafetyRuntimeSample)),
    "shifted input context must start inside every sample object");
_Static_assert(
    (offsetof(TestPipelineShiftedPositionContract, value) > 0U) &&
        (offsetof(TestPipelineShiftedPositionContract, value) <
         sizeof(SafetyRuntimeSample)),
    "shifted position contract must start inside every sample object");
_Static_assert(
    (offsetof(TestPipelineShiftedPositionValue, value) > 0U) &&
        (offsetof(TestPipelineShiftedPositionValue, value) <
         sizeof(SafetyRuntimeSample)),
    "shifted position value must start inside every sample object");
_Static_assert(
    (offsetof(TestPipelineShiftedRuntimeSample, value) > 0U) &&
        (offsetof(TestPipelineShiftedRuntimeSample, value) <
         sizeof(SafetyFixedFrequencyInputProjectionContext)),
    "shifted runtime sample must start inside every sample input object");

/*
 * 投影别名测试共用带类型存储；被拒绝入口不得读取重叠成员值。
 * MISRA C:2012 Rule 19.2 偏离候选：union 只在主机测试中构造对象布局，
 * 不进入产品编译；正式合规声明前仍须纳入项目偏离审批。
 */
typedef union {
    SafetySessionConfigCandidate session;
    SafetyResolvedTimingIdentityCandidate timing_identity;
    SafetyRuntimeProjectionLimitsCandidate projection_limits;
    SafetyRuntimeConfig runtime_config;
    TestPipelineShiftedSession shifted_session;
    TestPipelineShiftedTimingIdentity shifted_timing_identity;
    TestPipelineShiftedProjectionLimits shifted_projection_limits;
    TestPipelineShiftedRuntimeConfig shifted_runtime_config;
    uint64_t alignment;
} TestPipelineConfigAliasArena;

typedef union {
    SafetyInputSnapshot input_snapshot;
    SafetyFixedFrequencyInputProjectionContext input_context;
    SafetyPositionCoordinateCandidate position_contract;
    SafetyPositionCoordinateCandidateValue position_value;
    SafetyRuntimeSample runtime_sample;
    TestPipelineShiftedInputSnapshot shifted_input_snapshot;
    TestPipelineShiftedInputContext shifted_input_context;
    TestPipelineShiftedPositionContract shifted_position_contract;
    TestPipelineShiftedPositionValue shifted_position_value;
    TestPipelineShiftedRuntimeSample shifted_runtime_sample;
    uint64_t alignment;
} TestPipelineSampleAliasArena;

/* ingress 别名负向用例只在主机侧构造 owner 状态和聚合输出的同址布局。 */
typedef union {
    SafetyRuntimeOwnerCandidateState state;
    SafetyRuntimeOwnerCandidateAdvance start_advance;
    SafetyRuntimeIngressCandidateSampleAdvance sample_advance;
    uint64_t alignment;
} TestPipelineIngressAliasArena;

/* 保存全部参数及唯一重叠 pair，便于逐字节验证事务前置拒绝。 */
typedef struct {
    SafetySessionConfigCandidate session;
    SafetyResolvedTimingIdentityCandidate timing_identity;
    SafetyRuntimeProjectionLimitsCandidate projection_limits;
    SafetyRuntimeConfig runtime_config;
    TestPipelineConfigAliasArena alias_arena;
} TestPipelineConfigAliasContext;

typedef struct {
    SafetyInputSnapshot input_snapshot;
    SafetyFixedFrequencyInputProjectionContext input_context;
    SafetyPositionCoordinateCandidate position_contract;
    SafetyPositionCoordinateCandidateValue position_value;
    SafetyRuntimeSample runtime_sample;
    TestPipelineSampleAliasArena alias_arena;
} TestPipelineSampleAliasContext;

/* BuildConfig 四个对象形成的六个无序对象对。 */
typedef enum {
    TEST_PIPELINE_CONFIG_ALIAS_SESSION_TIMING = 0,
    TEST_PIPELINE_CONFIG_ALIAS_SESSION_LIMITS,
    TEST_PIPELINE_CONFIG_ALIAS_SESSION_OUTPUT,
    TEST_PIPELINE_CONFIG_ALIAS_TIMING_LIMITS,
    TEST_PIPELINE_CONFIG_ALIAS_TIMING_OUTPUT,
    TEST_PIPELINE_CONFIG_ALIAS_LIMITS_OUTPUT
} TestPipelineConfigAliasPair;

/* BuildSampleForContext 五个对象形成的十个无序对象对。 */
typedef enum {
    TEST_PIPELINE_SAMPLE_ALIAS_INPUT_CONTEXT = 0,
    TEST_PIPELINE_SAMPLE_ALIAS_INPUT_CONTRACT,
    TEST_PIPELINE_SAMPLE_ALIAS_INPUT_VALUE,
    TEST_PIPELINE_SAMPLE_ALIAS_INPUT_OUTPUT,
    TEST_PIPELINE_SAMPLE_ALIAS_CONTEXT_CONTRACT,
    TEST_PIPELINE_SAMPLE_ALIAS_CONTEXT_VALUE,
    TEST_PIPELINE_SAMPLE_ALIAS_CONTEXT_OUTPUT,
    TEST_PIPELINE_SAMPLE_ALIAS_CONTRACT_VALUE,
    TEST_PIPELINE_SAMPLE_ALIAS_CONTRACT_OUTPUT,
    TEST_PIPELINE_SAMPLE_ALIAS_VALUE_OUTPUT
} TestPipelineSampleAliasPair;

/* 每个无序 pair 分别覆盖精确重叠和两个有向部分重叠。 */
typedef enum {
    TEST_PIPELINE_ALIAS_EXACT = 0,
    TEST_PIPELINE_ALIAS_SECOND_STARTS_INSIDE_FIRST,
    TEST_PIPELINE_ALIAS_FIRST_STARTS_INSIDE_SECOND
} TestPipelineAliasLayout;

/* 每个无序 pair 分别覆盖两个有向零间隙紧邻布局。 */
typedef enum {
    TEST_PIPELINE_ADJACENT_FIRST_THEN_SECOND = 0,
    TEST_PIPELINE_ADJACENT_SECOND_THEN_FIRST
} TestPipelineAdjacentDirection;

typedef struct {
    TestPipelineConfigAliasPair pair;
    TestPipelineAliasLayout layout;
} TestPipelineConfigAliasCase;

typedef struct {
    TestPipelineConfigAliasPair pair;
    TestPipelineAdjacentDirection direction;
} TestPipelineConfigAdjacentCase;

typedef struct {
    TestPipelineSampleAliasPair pair;
    TestPipelineAliasLayout layout;
} TestPipelineSampleAliasCase;

typedef struct {
    TestPipelineSampleAliasPair pair;
    TestPipelineAdjacentDirection direction;
} TestPipelineSampleAdjacentCase;

#define TEST_PIPELINE_CONFIG_ALIAS_PAIR_COUNT (6U)
#define TEST_PIPELINE_SAMPLE_ALIAS_PAIR_COUNT (10U)
#define TEST_PIPELINE_ALIAS_LAYOUT_COUNT (3U)
#define TEST_PIPELINE_ADJACENT_DIRECTION_COUNT (2U)
#define TEST_PIPELINE_CONFIG_REJECTED_CASE_COUNT (18U)
#define TEST_PIPELINE_CONFIG_REJECTED_LAYOUT_MASK (0x0003FFFFUL)
#define TEST_PIPELINE_CONFIG_ADJACENT_CASE_COUNT (12U)
#define TEST_PIPELINE_CONFIG_ADJACENT_LAYOUT_MASK (0x00000FFFUL)
#define TEST_PIPELINE_SAMPLE_REJECTED_CASE_COUNT (30U)
#define TEST_PIPELINE_SAMPLE_REJECTED_LAYOUT_MASK (0x3FFFFFFFUL)
#define TEST_PIPELINE_SAMPLE_ADJACENT_CASE_COUNT (20U)
#define TEST_PIPELINE_SAMPLE_ADJACENT_LAYOUT_MASK (0x000FFFFFUL)

/* 生成自然布局的有类型紧邻对象，并强制两个成员之间没有填充。 */
#define TEST_PIPELINE_DEFINE_TIGHT_PAIR(name_, first_type_, second_type_) \
    typedef struct {                                                     \
        first_type_ first;                                               \
        second_type_ second;                                             \
    } name_;                                                             \
    _Static_assert(                                                      \
        offsetof(name_, second) == sizeof(first_type_),                  \
        #name_ " must not contain inter-object padding")

TEST_PIPELINE_DEFINE_TIGHT_PAIR(
    TestPipelineTightSessionTiming,
    SafetySessionConfigCandidate,
    SafetyResolvedTimingIdentityCandidate);
TEST_PIPELINE_DEFINE_TIGHT_PAIR(
    TestPipelineTightTimingSession,
    SafetyResolvedTimingIdentityCandidate,
    SafetySessionConfigCandidate);
TEST_PIPELINE_DEFINE_TIGHT_PAIR(
    TestPipelineTightSessionLimits,
    SafetySessionConfigCandidate,
    SafetyRuntimeProjectionLimitsCandidate);
TEST_PIPELINE_DEFINE_TIGHT_PAIR(
    TestPipelineTightLimitsSession,
    SafetyRuntimeProjectionLimitsCandidate,
    SafetySessionConfigCandidate);
TEST_PIPELINE_DEFINE_TIGHT_PAIR(
    TestPipelineTightSessionConfig,
    SafetySessionConfigCandidate,
    SafetyRuntimeConfig);
TEST_PIPELINE_DEFINE_TIGHT_PAIR(
    TestPipelineTightConfigSession,
    SafetyRuntimeConfig,
    SafetySessionConfigCandidate);
TEST_PIPELINE_DEFINE_TIGHT_PAIR(
    TestPipelineTightTimingLimits,
    SafetyResolvedTimingIdentityCandidate,
    SafetyRuntimeProjectionLimitsCandidate);
TEST_PIPELINE_DEFINE_TIGHT_PAIR(
    TestPipelineTightLimitsTiming,
    SafetyRuntimeProjectionLimitsCandidate,
    SafetyResolvedTimingIdentityCandidate);
TEST_PIPELINE_DEFINE_TIGHT_PAIR(
    TestPipelineTightTimingConfig,
    SafetyResolvedTimingIdentityCandidate,
    SafetyRuntimeConfig);
TEST_PIPELINE_DEFINE_TIGHT_PAIR(
    TestPipelineTightConfigTiming,
    SafetyRuntimeConfig,
    SafetyResolvedTimingIdentityCandidate);
TEST_PIPELINE_DEFINE_TIGHT_PAIR(
    TestPipelineTightLimitsConfig,
    SafetyRuntimeProjectionLimitsCandidate,
    SafetyRuntimeConfig);
TEST_PIPELINE_DEFINE_TIGHT_PAIR(
    TestPipelineTightConfigLimits,
    SafetyRuntimeConfig,
    SafetyRuntimeProjectionLimitsCandidate);

TEST_PIPELINE_DEFINE_TIGHT_PAIR(
    TestPipelineTightInputContext,
    SafetyInputSnapshot,
    SafetyFixedFrequencyInputProjectionContext);
TEST_PIPELINE_DEFINE_TIGHT_PAIR(
    TestPipelineTightContextInput,
    SafetyFixedFrequencyInputProjectionContext,
    SafetyInputSnapshot);
TEST_PIPELINE_DEFINE_TIGHT_PAIR(
    TestPipelineTightInputContract,
    SafetyInputSnapshot,
    SafetyPositionCoordinateCandidate);
TEST_PIPELINE_DEFINE_TIGHT_PAIR(
    TestPipelineTightContractInput,
    SafetyPositionCoordinateCandidate,
    SafetyInputSnapshot);
TEST_PIPELINE_DEFINE_TIGHT_PAIR(
    TestPipelineTightInputValue,
    SafetyInputSnapshot,
    SafetyPositionCoordinateCandidateValue);
TEST_PIPELINE_DEFINE_TIGHT_PAIR(
    TestPipelineTightValueInput,
    SafetyPositionCoordinateCandidateValue,
    SafetyInputSnapshot);
TEST_PIPELINE_DEFINE_TIGHT_PAIR(
    TestPipelineTightInputSample,
    SafetyInputSnapshot,
    SafetyRuntimeSample);
TEST_PIPELINE_DEFINE_TIGHT_PAIR(
    TestPipelineTightContextContract,
    SafetyFixedFrequencyInputProjectionContext,
    SafetyPositionCoordinateCandidate);
TEST_PIPELINE_DEFINE_TIGHT_PAIR(
    TestPipelineTightContractContext,
    SafetyPositionCoordinateCandidate,
    SafetyFixedFrequencyInputProjectionContext);
TEST_PIPELINE_DEFINE_TIGHT_PAIR(
    TestPipelineTightContextValue,
    SafetyFixedFrequencyInputProjectionContext,
    SafetyPositionCoordinateCandidateValue);
TEST_PIPELINE_DEFINE_TIGHT_PAIR(
    TestPipelineTightValueContext,
    SafetyPositionCoordinateCandidateValue,
    SafetyFixedFrequencyInputProjectionContext);
TEST_PIPELINE_DEFINE_TIGHT_PAIR(
    TestPipelineTightContextSample,
    SafetyFixedFrequencyInputProjectionContext,
    SafetyRuntimeSample);
TEST_PIPELINE_DEFINE_TIGHT_PAIR(
    TestPipelineTightContractValue,
    SafetyPositionCoordinateCandidate,
    SafetyPositionCoordinateCandidateValue);
TEST_PIPELINE_DEFINE_TIGHT_PAIR(
    TestPipelineTightValueContract,
    SafetyPositionCoordinateCandidateValue,
    SafetyPositionCoordinateCandidate);
TEST_PIPELINE_DEFINE_TIGHT_PAIR(
    TestPipelineTightContractSample,
    SafetyPositionCoordinateCandidate,
    SafetyRuntimeSample);
TEST_PIPELINE_DEFINE_TIGHT_PAIR(
    TestPipelineTightValueSample,
    SafetyPositionCoordinateCandidateValue,
    SafetyRuntimeSample);

#undef TEST_PIPELINE_DEFINE_TIGHT_PAIR

/*
 * 20 字节运行样本置前时先偏移 4 字节，使后续 8 字节对齐输入恰好
 * 从偏移 24 开始；offsetof 断言同时禁止两个对象之间出现填充。
 */
#define TEST_PIPELINE_DEFINE_PREFIXED_SAMPLE_PAIR(name_, second_type_) \
    typedef struct {                                                     \
        uint32_t alignment_prefix;                                      \
        SafetyRuntimeSample first;                                      \
        second_type_ second;                                            \
    } name_;                                                             \
    _Static_assert(                                                      \
        offsetof(name_, first) == sizeof(uint32_t),                      \
        #name_ " sample alignment prefix changed");                     \
    _Static_assert(                                                      \
        offsetof(name_, second) ==                                      \
            (offsetof(name_, first) + sizeof(SafetyRuntimeSample)),      \
        #name_ " must not contain inter-object padding")

TEST_PIPELINE_DEFINE_PREFIXED_SAMPLE_PAIR(
    TestPipelineTightSampleInput,
    SafetyInputSnapshot);
TEST_PIPELINE_DEFINE_PREFIXED_SAMPLE_PAIR(
    TestPipelineTightSampleContext,
    SafetyFixedFrequencyInputProjectionContext);
TEST_PIPELINE_DEFINE_PREFIXED_SAMPLE_PAIR(
    TestPipelineTightSampleContract,
    SafetyPositionCoordinateCandidate);
TEST_PIPELINE_DEFINE_PREFIXED_SAMPLE_PAIR(
    TestPipelineTightSampleValue,
    SafetyPositionCoordinateCandidateValue);

#undef TEST_PIPELINE_DEFINE_PREFIXED_SAMPLE_PAIR

/* 每个紧邻 case 只激活 union 中一个有类型布局。 */
typedef union {
    TestPipelineTightSessionTiming session_timing;
    TestPipelineTightTimingSession timing_session;
    TestPipelineTightSessionLimits session_limits;
    TestPipelineTightLimitsSession limits_session;
    TestPipelineTightSessionConfig session_config;
    TestPipelineTightConfigSession config_session;
    TestPipelineTightTimingLimits timing_limits;
    TestPipelineTightLimitsTiming limits_timing;
    TestPipelineTightTimingConfig timing_config;
    TestPipelineTightConfigTiming config_timing;
    TestPipelineTightLimitsConfig limits_config;
    TestPipelineTightConfigLimits config_limits;
    uint64_t alignment;
} TestPipelineConfigTightArena;

typedef union {
    TestPipelineTightInputContext input_context;
    TestPipelineTightContextInput context_input;
    TestPipelineTightInputContract input_contract;
    TestPipelineTightContractInput contract_input;
    TestPipelineTightInputValue input_value;
    TestPipelineTightValueInput value_input;
    TestPipelineTightInputSample input_sample;
    TestPipelineTightSampleInput sample_input;
    TestPipelineTightContextContract context_contract;
    TestPipelineTightContractContext contract_context;
    TestPipelineTightContextValue context_value;
    TestPipelineTightValueContext value_context;
    TestPipelineTightContextSample context_sample;
    TestPipelineTightSampleContext sample_context;
    TestPipelineTightContractValue contract_value;
    TestPipelineTightValueContract value_contract;
    TestPipelineTightContractSample contract_sample;
    TestPipelineTightSampleContract sample_contract;
    TestPipelineTightValueSample value_sample;
    TestPipelineTightSampleValue sample_value;
    uint64_t alignment;
} TestPipelineSampleTightArena;

typedef struct {
    SafetySessionConfigCandidate session;
    SafetyResolvedTimingIdentityCandidate timing_identity;
    SafetyRuntimeProjectionLimitsCandidate projection_limits;
    SafetyRuntimeConfig runtime_config;
    TestPipelineConfigTightArena tight_arena;
} TestPipelineConfigTightContext;

typedef struct {
    SafetyInputSnapshot input_snapshot;
    SafetyFixedFrequencyInputProjectionContext input_context;
    SafetyPositionCoordinateCandidate position_contract;
    SafetyPositionCoordinateCandidateValue position_value;
    SafetyRuntimeSample runtime_sample;
    TestPipelineSampleTightArena tight_arena;
} TestPipelineSampleTightContext;

/* 结果绑定七对象别名矩阵使用统一的八字节正偏移有类型成员。 */
#define TEST_PIPELINE_DEFINE_RESULT_SHIFTED(name_, type_) \
    typedef struct {                                        \
        uint64_t prefix;                                    \
        type_ value;                                        \
    } name_

TEST_PIPELINE_DEFINE_RESULT_SHIFTED(
    TestPipelineResultShiftedState,
    SafetyRuntimeOwnerCandidateState);
TEST_PIPELINE_DEFINE_RESULT_SHIFTED(
    TestPipelineResultShiftedTicket,
    SafetyRuntimeOwnerCandidateActionTicket);
TEST_PIPELINE_DEFINE_RESULT_SHIFTED(
    TestPipelineResultShiftedInput,
    SafetyInputSnapshot);
TEST_PIPELINE_DEFINE_RESULT_SHIFTED(
    TestPipelineResultShiftedContext,
    SafetyFixedFrequencyInputProjectionContext);
TEST_PIPELINE_DEFINE_RESULT_SHIFTED(
    TestPipelineResultShiftedContract,
    SafetyPositionCoordinateCandidate);
TEST_PIPELINE_DEFINE_RESULT_SHIFTED(
    TestPipelineResultShiftedPosition,
    SafetyPositionCoordinateCandidateValue);
TEST_PIPELINE_DEFINE_RESULT_SHIFTED(
    TestPipelineResultShiftedBinding,
    SafetyRuntimeResultBindingCandidate);

#undef TEST_PIPELINE_DEFINE_RESULT_SHIFTED

_Static_assert(
    offsetof(TestPipelineResultShiftedBinding, value) <
        sizeof(SafetyFixedFrequencyInputProjectionContext),
    "result binding alias offset must fit every object");

typedef enum {
    TEST_PIPELINE_RESULT_OBJECT_STATE = 0,
    TEST_PIPELINE_RESULT_OBJECT_TICKET,
    TEST_PIPELINE_RESULT_OBJECT_INPUT,
    TEST_PIPELINE_RESULT_OBJECT_CONTEXT,
    TEST_PIPELINE_RESULT_OBJECT_CONTRACT,
    TEST_PIPELINE_RESULT_OBJECT_POSITION,
    TEST_PIPELINE_RESULT_OBJECT_BINDING
} TestPipelineResultObject;

/* 单一列表定义 Prepare 的二十一个无序对象对及其有类型紧邻布局。 */
#define TEST_PIPELINE_RESULT_PAIR_LIST(X_)                                      \
    X_(TEST_PIPELINE_RESULT_PAIR_STATE_TICKET, state_ticket,                   \
       TEST_PIPELINE_RESULT_OBJECT_STATE, state, SafetyRuntimeOwnerCandidateState, \
       TEST_PIPELINE_RESULT_OBJECT_TICKET, ticket, SafetyRuntimeOwnerCandidateActionTicket) \
    X_(TEST_PIPELINE_RESULT_PAIR_STATE_INPUT, state_input,                     \
       TEST_PIPELINE_RESULT_OBJECT_STATE, state, SafetyRuntimeOwnerCandidateState, \
       TEST_PIPELINE_RESULT_OBJECT_INPUT, input, SafetyInputSnapshot)          \
    X_(TEST_PIPELINE_RESULT_PAIR_STATE_CONTEXT, state_context,                 \
       TEST_PIPELINE_RESULT_OBJECT_STATE, state, SafetyRuntimeOwnerCandidateState, \
       TEST_PIPELINE_RESULT_OBJECT_CONTEXT, context, SafetyFixedFrequencyInputProjectionContext) \
    X_(TEST_PIPELINE_RESULT_PAIR_STATE_CONTRACT, state_contract,               \
       TEST_PIPELINE_RESULT_OBJECT_STATE, state, SafetyRuntimeOwnerCandidateState, \
       TEST_PIPELINE_RESULT_OBJECT_CONTRACT, contract, SafetyPositionCoordinateCandidate) \
    X_(TEST_PIPELINE_RESULT_PAIR_STATE_POSITION, state_position,               \
       TEST_PIPELINE_RESULT_OBJECT_STATE, state, SafetyRuntimeOwnerCandidateState, \
       TEST_PIPELINE_RESULT_OBJECT_POSITION, position, SafetyPositionCoordinateCandidateValue) \
    X_(TEST_PIPELINE_RESULT_PAIR_STATE_BINDING, state_binding,                 \
       TEST_PIPELINE_RESULT_OBJECT_STATE, state, SafetyRuntimeOwnerCandidateState, \
       TEST_PIPELINE_RESULT_OBJECT_BINDING, binding, SafetyRuntimeResultBindingCandidate) \
    X_(TEST_PIPELINE_RESULT_PAIR_TICKET_INPUT, ticket_input,                   \
       TEST_PIPELINE_RESULT_OBJECT_TICKET, ticket, SafetyRuntimeOwnerCandidateActionTicket, \
       TEST_PIPELINE_RESULT_OBJECT_INPUT, input, SafetyInputSnapshot)          \
    X_(TEST_PIPELINE_RESULT_PAIR_TICKET_CONTEXT, ticket_context,               \
       TEST_PIPELINE_RESULT_OBJECT_TICKET, ticket, SafetyRuntimeOwnerCandidateActionTicket, \
       TEST_PIPELINE_RESULT_OBJECT_CONTEXT, context, SafetyFixedFrequencyInputProjectionContext) \
    X_(TEST_PIPELINE_RESULT_PAIR_TICKET_CONTRACT, ticket_contract,             \
       TEST_PIPELINE_RESULT_OBJECT_TICKET, ticket, SafetyRuntimeOwnerCandidateActionTicket, \
       TEST_PIPELINE_RESULT_OBJECT_CONTRACT, contract, SafetyPositionCoordinateCandidate) \
    X_(TEST_PIPELINE_RESULT_PAIR_TICKET_POSITION, ticket_position,             \
       TEST_PIPELINE_RESULT_OBJECT_TICKET, ticket, SafetyRuntimeOwnerCandidateActionTicket, \
       TEST_PIPELINE_RESULT_OBJECT_POSITION, position, SafetyPositionCoordinateCandidateValue) \
    X_(TEST_PIPELINE_RESULT_PAIR_TICKET_BINDING, ticket_binding,               \
       TEST_PIPELINE_RESULT_OBJECT_TICKET, ticket, SafetyRuntimeOwnerCandidateActionTicket, \
       TEST_PIPELINE_RESULT_OBJECT_BINDING, binding, SafetyRuntimeResultBindingCandidate) \
    X_(TEST_PIPELINE_RESULT_PAIR_INPUT_CONTEXT, input_context,                 \
       TEST_PIPELINE_RESULT_OBJECT_INPUT, input, SafetyInputSnapshot,          \
       TEST_PIPELINE_RESULT_OBJECT_CONTEXT, context, SafetyFixedFrequencyInputProjectionContext) \
    X_(TEST_PIPELINE_RESULT_PAIR_INPUT_CONTRACT, input_contract,               \
       TEST_PIPELINE_RESULT_OBJECT_INPUT, input, SafetyInputSnapshot,          \
       TEST_PIPELINE_RESULT_OBJECT_CONTRACT, contract, SafetyPositionCoordinateCandidate) \
    X_(TEST_PIPELINE_RESULT_PAIR_INPUT_POSITION, input_position,               \
       TEST_PIPELINE_RESULT_OBJECT_INPUT, input, SafetyInputSnapshot,          \
       TEST_PIPELINE_RESULT_OBJECT_POSITION, position, SafetyPositionCoordinateCandidateValue) \
    X_(TEST_PIPELINE_RESULT_PAIR_INPUT_BINDING, input_binding,                 \
       TEST_PIPELINE_RESULT_OBJECT_INPUT, input, SafetyInputSnapshot,          \
       TEST_PIPELINE_RESULT_OBJECT_BINDING, binding, SafetyRuntimeResultBindingCandidate) \
    X_(TEST_PIPELINE_RESULT_PAIR_CONTEXT_CONTRACT, context_contract,           \
       TEST_PIPELINE_RESULT_OBJECT_CONTEXT, context, SafetyFixedFrequencyInputProjectionContext, \
       TEST_PIPELINE_RESULT_OBJECT_CONTRACT, contract, SafetyPositionCoordinateCandidate) \
    X_(TEST_PIPELINE_RESULT_PAIR_CONTEXT_POSITION, context_position,           \
       TEST_PIPELINE_RESULT_OBJECT_CONTEXT, context, SafetyFixedFrequencyInputProjectionContext, \
       TEST_PIPELINE_RESULT_OBJECT_POSITION, position, SafetyPositionCoordinateCandidateValue) \
    X_(TEST_PIPELINE_RESULT_PAIR_CONTEXT_BINDING, context_binding,             \
       TEST_PIPELINE_RESULT_OBJECT_CONTEXT, context, SafetyFixedFrequencyInputProjectionContext, \
       TEST_PIPELINE_RESULT_OBJECT_BINDING, binding, SafetyRuntimeResultBindingCandidate) \
    X_(TEST_PIPELINE_RESULT_PAIR_CONTRACT_POSITION, contract_position,         \
       TEST_PIPELINE_RESULT_OBJECT_CONTRACT, contract, SafetyPositionCoordinateCandidate, \
       TEST_PIPELINE_RESULT_OBJECT_POSITION, position, SafetyPositionCoordinateCandidateValue) \
    X_(TEST_PIPELINE_RESULT_PAIR_CONTRACT_BINDING, contract_binding,           \
       TEST_PIPELINE_RESULT_OBJECT_CONTRACT, contract, SafetyPositionCoordinateCandidate, \
       TEST_PIPELINE_RESULT_OBJECT_BINDING, binding, SafetyRuntimeResultBindingCandidate) \
    X_(TEST_PIPELINE_RESULT_PAIR_POSITION_BINDING, position_binding,           \
       TEST_PIPELINE_RESULT_OBJECT_POSITION, position, SafetyPositionCoordinateCandidateValue, \
       TEST_PIPELINE_RESULT_OBJECT_BINDING, binding, SafetyRuntimeResultBindingCandidate)

#define TEST_PIPELINE_RESULT_PAIR_ENUM(                                      \
    enum_, tag_, first_id_, first_member_, first_type_,                     \
    second_id_, second_member_, second_type_) enum_,
typedef enum {
    TEST_PIPELINE_RESULT_PAIR_LIST(TEST_PIPELINE_RESULT_PAIR_ENUM)
    TEST_PIPELINE_RESULT_PAIR_COUNT
} TestPipelineResultPair;
#undef TEST_PIPELINE_RESULT_PAIR_ENUM

#define TEST_PIPELINE_DEFINE_RESULT_TIGHT(                                  \
    enum_, tag_, first_id_, first_member_, first_type_,                     \
    second_id_, second_member_, second_type_)                               \
    typedef struct {                                                        \
        first_type_ first;                                                  \
        second_type_ second;                                                \
    } TestPipelineResultTight_##tag_;                                       \
    typedef struct {                                                        \
        second_type_ first;                                                 \
        first_type_ second;                                                 \
    } TestPipelineResultTightReverse_##tag_;                                \
    _Static_assert(                                                        \
        offsetof(TestPipelineResultTight_##tag_, second) ==                \
            sizeof(first_type_),                                           \
        #tag_ " forward result objects must be adjacent");                 \
    _Static_assert(                                                        \
        offsetof(TestPipelineResultTightReverse_##tag_, second) ==         \
            sizeof(second_type_),                                          \
        #tag_ " reverse result objects must be adjacent");

TEST_PIPELINE_RESULT_PAIR_LIST(TEST_PIPELINE_DEFINE_RESULT_TIGHT)
#undef TEST_PIPELINE_DEFINE_RESULT_TIGHT

#define TEST_PIPELINE_RESULT_TIGHT_FIELD(                                   \
    enum_, tag_, first_id_, first_member_, first_type_,                     \
    second_id_, second_member_, second_type_)                               \
    TestPipelineResultTight_##tag_ tag_;                                    \
    TestPipelineResultTightReverse_##tag_ reverse_##tag_;
typedef union {
    TEST_PIPELINE_RESULT_PAIR_LIST(TEST_PIPELINE_RESULT_TIGHT_FIELD)
    uint64_t alignment;
} TestPipelineResultTightArena;
#undef TEST_PIPELINE_RESULT_TIGHT_FIELD

typedef union {
    SafetyRuntimeOwnerCandidateState state;
    SafetyRuntimeOwnerCandidateActionTicket ticket;
    SafetyInputSnapshot input;
    SafetyFixedFrequencyInputProjectionContext context;
    SafetyPositionCoordinateCandidate contract;
    SafetyPositionCoordinateCandidateValue position;
    SafetyRuntimeResultBindingCandidate binding;
    TestPipelineResultShiftedState shifted_state;
    TestPipelineResultShiftedTicket shifted_ticket;
    TestPipelineResultShiftedInput shifted_input;
    TestPipelineResultShiftedContext shifted_context;
    TestPipelineResultShiftedContract shifted_contract;
    TestPipelineResultShiftedPosition shifted_position;
    TestPipelineResultShiftedBinding shifted_binding;
    uint64_t alignment;
} TestPipelineResultAliasArena;

typedef struct {
    SafetyRuntimeOwnerCandidateState state;
    SafetyRuntimeOwnerCandidateActionTicket ticket;
    SafetyInputSnapshot input;
    SafetyFixedFrequencyInputProjectionContext context;
    SafetyPositionCoordinateCandidate contract;
    SafetyPositionCoordinateCandidateValue position;
    SafetyRuntimeResultBindingCandidate binding;
    TestPipelineResultAliasArena alias_arena;
} TestPipelineResultAliasStorage;

typedef struct {
    const SafetyRuntimeOwnerCandidateState *state;
    const SafetyRuntimeOwnerCandidateActionTicket *ticket;
    const SafetyInputSnapshot *input;
    const SafetyFixedFrequencyInputProjectionContext *context;
    const SafetyPositionCoordinateCandidate *contract;
    const SafetyPositionCoordinateCandidateValue *position;
    SafetyRuntimeResultBindingCandidate *binding;
} TestPipelineResultArguments;

typedef enum {
    TEST_PIPELINE_RESULT_ALIAS_EXACT = 0,
    TEST_PIPELINE_RESULT_ALIAS_SECOND_INSIDE_FIRST,
    TEST_PIPELINE_RESULT_ALIAS_FIRST_INSIDE_SECOND
} TestPipelineResultAliasLayout;

typedef enum {
    TEST_PIPELINE_RESULT_ADJACENT_FORWARD = 0,
    TEST_PIPELINE_RESULT_ADJACENT_REVERSE
} TestPipelineResultAdjacentDirection;

typedef struct {
    TestPipelineResultObject first;
    TestPipelineResultObject second;
    TestPipelineResultAliasLayout layout;
} TestPipelineResultAliasCase;

typedef struct {
    TestPipelineResultPair pair;
    TestPipelineResultAdjacentDirection direction;
} TestPipelineResultAdjacentCase;

#define TEST_PIPELINE_RESULT_REJECT_CASES(                                  \
    enum_, tag_, first_id_, first_member_, first_type_,                     \
    second_id_, second_member_, second_type_)                               \
    {first_id_, second_id_, TEST_PIPELINE_RESULT_ALIAS_EXACT},              \
    {first_id_, second_id_, TEST_PIPELINE_RESULT_ALIAS_SECOND_INSIDE_FIRST}, \
    {first_id_, second_id_, TEST_PIPELINE_RESULT_ALIAS_FIRST_INSIDE_SECOND},
static const TestPipelineResultAliasCase
    TestSafetyInterfacePipeline_ResultPrepareRejectedCases[] = {
        TEST_PIPELINE_RESULT_PAIR_LIST(TEST_PIPELINE_RESULT_REJECT_CASES)};
#undef TEST_PIPELINE_RESULT_REJECT_CASES

#define TEST_PIPELINE_RESULT_ADJACENT_CASES(                                \
    enum_, tag_, first_id_, first_member_, first_type_,                     \
    second_id_, second_member_, second_type_)                               \
    {enum_, TEST_PIPELINE_RESULT_ADJACENT_FORWARD},                         \
    {enum_, TEST_PIPELINE_RESULT_ADJACENT_REVERSE},
static const TestPipelineResultAdjacentCase
    TestSafetyInterfacePipeline_ResultPrepareAdjacentCases[] = {
        TEST_PIPELINE_RESULT_PAIR_LIST(TEST_PIPELINE_RESULT_ADJACENT_CASES)};
#undef TEST_PIPELINE_RESULT_ADJACENT_CASES

static const TestPipelineResultAliasCase
    TestSafetyInterfacePipeline_ResultValidateRejectedCases[] = {
        {TEST_PIPELINE_RESULT_OBJECT_STATE,
         TEST_PIPELINE_RESULT_OBJECT_CONTEXT,
         TEST_PIPELINE_RESULT_ALIAS_EXACT},
        {TEST_PIPELINE_RESULT_OBJECT_STATE,
         TEST_PIPELINE_RESULT_OBJECT_CONTEXT,
         TEST_PIPELINE_RESULT_ALIAS_SECOND_INSIDE_FIRST},
        {TEST_PIPELINE_RESULT_OBJECT_STATE,
         TEST_PIPELINE_RESULT_OBJECT_CONTEXT,
         TEST_PIPELINE_RESULT_ALIAS_FIRST_INSIDE_SECOND},
        {TEST_PIPELINE_RESULT_OBJECT_STATE,
         TEST_PIPELINE_RESULT_OBJECT_CONTRACT,
         TEST_PIPELINE_RESULT_ALIAS_EXACT},
        {TEST_PIPELINE_RESULT_OBJECT_STATE,
         TEST_PIPELINE_RESULT_OBJECT_CONTRACT,
         TEST_PIPELINE_RESULT_ALIAS_SECOND_INSIDE_FIRST},
        {TEST_PIPELINE_RESULT_OBJECT_STATE,
         TEST_PIPELINE_RESULT_OBJECT_CONTRACT,
         TEST_PIPELINE_RESULT_ALIAS_FIRST_INSIDE_SECOND},
        {TEST_PIPELINE_RESULT_OBJECT_STATE,
         TEST_PIPELINE_RESULT_OBJECT_BINDING,
         TEST_PIPELINE_RESULT_ALIAS_EXACT},
        {TEST_PIPELINE_RESULT_OBJECT_STATE,
         TEST_PIPELINE_RESULT_OBJECT_BINDING,
         TEST_PIPELINE_RESULT_ALIAS_SECOND_INSIDE_FIRST},
        {TEST_PIPELINE_RESULT_OBJECT_STATE,
         TEST_PIPELINE_RESULT_OBJECT_BINDING,
         TEST_PIPELINE_RESULT_ALIAS_FIRST_INSIDE_SECOND},
        {TEST_PIPELINE_RESULT_OBJECT_CONTEXT,
         TEST_PIPELINE_RESULT_OBJECT_CONTRACT,
         TEST_PIPELINE_RESULT_ALIAS_EXACT},
        {TEST_PIPELINE_RESULT_OBJECT_CONTEXT,
         TEST_PIPELINE_RESULT_OBJECT_CONTRACT,
         TEST_PIPELINE_RESULT_ALIAS_SECOND_INSIDE_FIRST},
        {TEST_PIPELINE_RESULT_OBJECT_CONTEXT,
         TEST_PIPELINE_RESULT_OBJECT_CONTRACT,
         TEST_PIPELINE_RESULT_ALIAS_FIRST_INSIDE_SECOND},
        {TEST_PIPELINE_RESULT_OBJECT_CONTEXT,
         TEST_PIPELINE_RESULT_OBJECT_BINDING,
         TEST_PIPELINE_RESULT_ALIAS_EXACT},
        {TEST_PIPELINE_RESULT_OBJECT_CONTEXT,
         TEST_PIPELINE_RESULT_OBJECT_BINDING,
         TEST_PIPELINE_RESULT_ALIAS_SECOND_INSIDE_FIRST},
        {TEST_PIPELINE_RESULT_OBJECT_CONTEXT,
         TEST_PIPELINE_RESULT_OBJECT_BINDING,
         TEST_PIPELINE_RESULT_ALIAS_FIRST_INSIDE_SECOND},
        {TEST_PIPELINE_RESULT_OBJECT_CONTRACT,
         TEST_PIPELINE_RESULT_OBJECT_BINDING,
         TEST_PIPELINE_RESULT_ALIAS_EXACT},
        {TEST_PIPELINE_RESULT_OBJECT_CONTRACT,
         TEST_PIPELINE_RESULT_OBJECT_BINDING,
         TEST_PIPELINE_RESULT_ALIAS_SECOND_INSIDE_FIRST},
        {TEST_PIPELINE_RESULT_OBJECT_CONTRACT,
         TEST_PIPELINE_RESULT_OBJECT_BINDING,
         TEST_PIPELINE_RESULT_ALIAS_FIRST_INSIDE_SECOND}};

static const TestPipelineResultAdjacentCase
    TestSafetyInterfacePipeline_ResultValidateAdjacentCases[] = {
        {TEST_PIPELINE_RESULT_PAIR_STATE_CONTEXT,
         TEST_PIPELINE_RESULT_ADJACENT_FORWARD},
        {TEST_PIPELINE_RESULT_PAIR_STATE_CONTEXT,
         TEST_PIPELINE_RESULT_ADJACENT_REVERSE},
        {TEST_PIPELINE_RESULT_PAIR_STATE_CONTRACT,
         TEST_PIPELINE_RESULT_ADJACENT_FORWARD},
        {TEST_PIPELINE_RESULT_PAIR_STATE_CONTRACT,
         TEST_PIPELINE_RESULT_ADJACENT_REVERSE},
        {TEST_PIPELINE_RESULT_PAIR_STATE_BINDING,
         TEST_PIPELINE_RESULT_ADJACENT_FORWARD},
        {TEST_PIPELINE_RESULT_PAIR_STATE_BINDING,
         TEST_PIPELINE_RESULT_ADJACENT_REVERSE},
        {TEST_PIPELINE_RESULT_PAIR_CONTEXT_CONTRACT,
         TEST_PIPELINE_RESULT_ADJACENT_FORWARD},
        {TEST_PIPELINE_RESULT_PAIR_CONTEXT_CONTRACT,
         TEST_PIPELINE_RESULT_ADJACENT_REVERSE},
        {TEST_PIPELINE_RESULT_PAIR_CONTEXT_BINDING,
         TEST_PIPELINE_RESULT_ADJACENT_FORWARD},
        {TEST_PIPELINE_RESULT_PAIR_CONTEXT_BINDING,
         TEST_PIPELINE_RESULT_ADJACENT_REVERSE},
        {TEST_PIPELINE_RESULT_PAIR_CONTRACT_BINDING,
         TEST_PIPELINE_RESULT_ADJACENT_FORWARD},
        {TEST_PIPELINE_RESULT_PAIR_CONTRACT_BINDING,
         TEST_PIPELINE_RESULT_ADJACENT_REVERSE}};

_Static_assert(
    TEST_PIPELINE_RESULT_PAIR_COUNT == 21,
    "result Prepare pair count must remain twenty-one");
_Static_assert(
    (sizeof(TestSafetyInterfacePipeline_ResultPrepareRejectedCases) /
     sizeof(TestSafetyInterfacePipeline_ResultPrepareRejectedCases[0])) ==
        63U,
    "result Prepare rejected layout count must remain sixty-three");
_Static_assert(
    (sizeof(TestSafetyInterfacePipeline_ResultPrepareAdjacentCases) /
     sizeof(TestSafetyInterfacePipeline_ResultPrepareAdjacentCases[0])) ==
        42U,
    "result Prepare adjacent layout count must remain forty-two");
_Static_assert(
    (sizeof(TestSafetyInterfacePipeline_ResultValidateRejectedCases) /
     sizeof(TestSafetyInterfacePipeline_ResultValidateRejectedCases[0])) ==
        18U,
    "result IsValid rejected layout count must remain eighteen");
_Static_assert(
    (sizeof(TestSafetyInterfacePipeline_ResultValidateAdjacentCases) /
     sizeof(TestSafetyInterfacePipeline_ResultValidateAdjacentCases[0])) ==
        12U,
    "result IsValid adjacent layout count must remain twelve");

/* 构造两种完整同代参数源；测量和 AO/四路 DO 先填齐再统一 SCFG 封印。 */
static bool TestSafetyInterfacePipeline_MakeSource(
    bool alternate_config,
    SafetyAoParticipation ao_participation,
    int32_t current_correction_mA_x1000,
    uint32_t damping_x10_s,
    SafetyConfigSourceSnapshot *out_source)
{
    SafetyConfigSourceSnapshot source = {0};
    size_t channel;

    if ((ao_participation != SAFETY_AO_PARTICIPATION_ENABLED) &&
        (ao_participation != SAFETY_AO_PARTICIPATION_DISABLED)) {
        return false;
    }

    source.oil_level_frequency_hz = 5200U;
    source.oil_level_hysteresis_threshold_hz_x10 = 151U;
    source.max_motor_speed_m_min_x100 = 200U;
    source.tank_height_01mm = alternate_config ? 200001U : 200000U;
    source.blind_zone_01mm = 3000U;
    source.commit.requested_generation = alternate_config ? 12U : 11U;
    source.commit.completed_generation = source.commit.requested_generation;
    source.commit.persisted_crc = alternate_config ? 0x32547699UL : 0x32547698UL;
    source.commit.save_pending = 0U;
    source.commit.last_save_ok = 1U;
    source.commit.redundancy_ok = 1U;
    source.commit.generation_exhausted = 0U;
    source.output.ao.work_mode =
        (ao_participation == SAFETY_AO_PARTICIPATION_ENABLED) ? 1U : 0U;
    source.output.ao.current_mode = 2U;
    source.output.ao.output_source = 3U;
    source.output.ao.current_correction_mA_x1000 = current_correction_mA_x1000;
    source.output.ao.range_0_01mm = 0;
    /* 关闭用例故意使用零跨度，证明完整流水线不消费未参与的 AO 量程。 */
    source.output.ao.range_100_01mm =
        (ao_participation == SAFETY_AO_PARTICIPATION_ENABLED) ? 200000 : 0;
    source.output.ao.damping_x10_s = damping_x10_s;
    source.output.ao.fault_mode = 0U;
    source.output.ao.fault_current_mA_x100 = 2200U;
    source.output.ao.power_on_current_mA_x100 = 2200U;
    for (channel = 0U; channel < SAFETY_CONFIG_OUTPUT_RELAY_COUNT; ++channel) {
        SafetyRelayConfigSourceValues *relay = &source.output.relay[channel];

        relay->operating_mode = 1U;
        relay->digital_source = 7U;
        relay->contact_type = 1U;
        relay->alarm_mode = 1U;
        relay->error_value = 5U;
        relay->alarm_source = SAFETY_OUTPUT_CONFIG_CANDIDATE_RELAY_SOURCE_INTERFACE;
        relay->HH_alarm_value = 0x43FA0000UL; /* 500 mm */
        relay->H_alarm_value = 0x43C80000UL; /* 400 mm */
        relay->L_alarm_value = 0x43480000UL; /* 200 mm */
        relay->LL_alarm_value = 0x42C80000UL; /* 100 mm */
        relay->alarm_hysteresis = 0x41200000UL; /* 10 mm */
    }
    SafetyTest_SealConfigSource(&source);
    *out_source = source;
    return true;
}

/* 构造通过现有解析时序校验的本地合成 Profile。 */
static bool TestSafetyInterfacePipeline_MakeTiming(
    const SafetyConfigSnapshot *config,
    SafetyResolvedTimingSnapshot *out_timing)
{
    SensorSafeProfileContract contract;
    uint32_t profile_config_crc32 = 0U;

    (void)memset(&contract, 0, sizeof(contract));
    contract.key.sensor_type = SENSOR_SAFE_DM4_SENSOR_TYPE;
    contract.key.profile_id = SENSOR_SAFE_DM4_PROFILE_ID;
    contract.key.profile_version = SENSOR_SAFE_DM4_PROFILE_VERSION;
    contract.key.safety_function_id =
        SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER;
    contract.payload_len = SENSOR_SAFE_DM4_PAYLOAD_LEN;
    contract.required_field_mask = SENSOR_SAFE_DM4_LEVEL_REQUIRED_MASK;
    contract.timing.report_period_ms = 500U;
    contract.timing.min_inter_report_ms = 451U;
    contract.timing.max_inter_report_ms = 557U;
    contract.timing.first_report_timeout_ms = 163U;
    contract.timing.stop_window_ms = 173U;
    contract.timing.bus_idle_guard_ms = 7U;
    contract.timing.silence_confirm_ms = 709U;
    contract.timing.max_data_age_ms = 761U;
    contract.max_sample_counter_delta = 3U;
    contract.profile_contract_crc32 = 0x6B4192D5UL;
    contract.safety_param_manifest_version = 1U;
    contract.admission_evidence = SENSOR_SAFE_ADMISSION_REQUIRED_MASK;
    contract.production_admitted = 1U;
    contract.name = "HOST_SYNTHETIC_INTERFACE_PIPELINE";
    if (SensorSafeProfile_CalculateConfigCrc(
            &contract,
            &profile_config_crc32) != SENSOR_SAFE_OK) {
        return false;
    }
    contract.profile_config_crc32 = profile_config_crc32;
    if (SensorSafeProfile_ValidateContract(&contract, 1U) !=
        SENSOR_SAFE_OK) {
        return false;
    }

    return SafetyResolvedTimingSnapshot_Build(
               &contract,
               config,
               out_timing) ==
           SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_OK;
}

/* 构造完整源会话候选；AO 修正和阻尼只冻结原值，PROCESS 策略另行验收。 */
static bool TestSafetyInterfacePipeline_MakeSessionWithAoPolicy(
    bool alternate_config,
    uint32_t sensor_input_max_age_ms,
    uint32_t max_report_or_detection_ms,
    SafetyAoParticipation ao_participation,
    int32_t current_correction_mA_x1000,
    uint32_t damping_x10_s,
    SafetySessionConfigCandidate *out_session,
    SafetyResolvedTimingIdentityCandidate *out_identity)
{
    SafetyConfigSnapshot config;
    SafetyConfigGenerationCandidateState generation;
    SafetyConfigGenerationCandidateCompletion completion;
    SafetyConfigGenerationCandidateCommissioningReceipt receipt;
    SafetyResolvedTimingSnapshot timing;
    SafetyResolvedTimingEnvelopeCandidate envelope;
    SafetyResolvedTimingConstraintsCandidate constraints;
    SafetyConfigSourceSnapshot source;
    SafetyOutputConfigCandidate output_config;

    if ((!TestSafetyInterfacePipeline_MakeSource(alternate_config, ao_participation,
            current_correction_mA_x1000, damping_x10_s, &source)) ||
        (SafetyConfigSnapshot_Build(&source, &config) != SAFETY_CONFIG_SNAPSHOT_RESULT_OK) ||
        (!TestSafetyInterfacePipeline_MakeTiming(&config, &timing))) {
        return false;
    }
    completion.ordinary_generation = config.source_param_generation;
    completion.persisted_crc32 = config.source_param_crc;
    receipt.local_authority_receipt_tag = 0x11111111UL;
    receipt.commissioning_audit_receipt_tag = 0x22222222UL;
    receipt.coordinate_baseline_receipt_tag = 0x33333333UL;
    if ((SafetyConfigGenerationCandidate_Init(
             SAFETY_CONFIG_GENERATION_CANDIDATE_FIRST_GENERATION,
             1000U,
             &generation) !=
         SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_OK) ||
        (SafetyConfigGenerationCandidate_ApplyCommissioning(
             &generation,
             completion,
             receipt,
             false) !=
         SAFETY_CONFIG_GENERATION_CANDIDATE_RESULT_OK)) {
        return false;
    }

    (void)memset(out_identity, 0, sizeof(*out_identity));
    out_identity->profile_key = timing.profile_key;
    out_identity->profile_contract_crc32 = timing.profile_contract_crc32;
    out_identity->profile_config_crc32 = timing.profile_config_crc32;
    out_identity->profile_catalog_crc32 = 0xA1B2C3D4UL;
    out_identity->safety_param_crc32 = 0x13579BDFUL;
    out_identity->config_crc32c = timing.config_crc32c;
    out_identity->config_epoch = 17U;
    if (SafetyResolvedTimingEnvelopeCandidate_Build(
            &timing,
            out_identity,
            &envelope) !=
        SAFETY_RESOLVED_TIMING_ENVELOPE_CANDIDATE_RESULT_OK) {
        return false;
    }
    if (SafetyResolvedTimingConstraintsCandidate_Build(
            &envelope,
            out_identity,
            sensor_input_max_age_ms,
            max_report_or_detection_ms,
            &constraints) !=
        SAFETY_RESOLVED_TIMING_CONSTRAINTS_CANDIDATE_RESULT_OK) {
        return false;
    }

    /* 只有同一 SCFG 完整源经过原参数检查形成的输出值，才允许组成后续可启动会话。 */
    if (SafetyOutputConfigCandidate_Build(&source, &config, &output_config).code !=
        SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK) {
        return false;
    }
    if ((sizeof(output_config.ao) != 52U) ||
        (memcmp(&output_config.ao, &source.output.ao, sizeof(source.output.ao)) != 0)) {
        return false;
    }
    if (SafetySessionConfigCandidate_Compose(
            &config,
            &generation,
            &constraints,
            out_identity,
            &output_config,
            out_session) != SAFETY_SESSION_CONFIG_CANDIDATE_RESULT_OK) {
        return false;
    }

    return memcmp(&out_session->output_config.ao, &source.output.ao,
                  sizeof(source.output.ao)) == 0;
}

/* 默认会话夹具使用零修正和零阻尼，保留既有成功流水线的确定 PROCESS 向量。 */
static bool TestSafetyInterfacePipeline_MakeSession(
    bool alternate_config,
    uint32_t sensor_input_max_age_ms,
    uint32_t max_report_or_detection_ms,
    SafetyAoParticipation ao_participation,
    SafetySessionConfigCandidate *out_session,
    SafetyResolvedTimingIdentityCandidate *out_identity)
{
    return TestSafetyInterfacePipeline_MakeSessionWithAoPolicy(
        alternate_config,
        sensor_input_max_age_ms,
        max_report_or_detection_ms,
        ao_participation,
        0,
        0U,
        out_session,
        out_identity);
}

/* 构造固定源、固定基线和固定 0.1 mm 候选单位的纯位置合同。 */
static bool TestSafetyInterfacePipeline_MakePositionContract(
    SafetyPositionCoordinateCandidate *out_contract)
{
    SafetyPositionCoordinateCandidateDefinition definition;

    (void)memset(&definition, 0, sizeof(definition));
    definition.position_source_identity = TEST_PIPELINE_POSITION_SOURCE_ID;
    definition.engineering_origin = INT64_C(50000);
    definition.engineering_min = INT64_C(0);
    definition.engineering_max = INT64_C(200000);
    definition.coordinate_contract_id = 7U;
    definition.coordinate_contract_generation = 9U;
    definition.engineering_unit_contract_id =
        TEST_PIPELINE_POSITION_UNIT;
    definition.position_count_mode =
        (uint32_t)
            SAFETY_POSITION_COORDINATE_CANDIDATE_COUNT_MODE_ENCODER;
    definition.position_source_auto_switch =
        SAFETY_POSITION_COORDINATE_CANDIDATE_AUTO_SWITCH_DISABLED;
    definition.raw_baseline_receipt_tag = 13U;
    definition.raw_baseline_count = TEST_PIPELINE_POSITION_RAW;
    definition.polarity =
        (int32_t)SAFETY_POSITION_COORDINATE_CANDIDATE_POLARITY_SAME;
    definition.scale_numerator = 1U;
    definition.scale_denominator = 1U;
    definition.raw_min_count = 0;
    definition.raw_max_count = 10000;
    definition.rounding_rule =
        (uint32_t)
            SAFETY_POSITION_COORDINATE_CANDIDATE_ROUND_NEAREST_TIES_AWAY;

    return SafetyPositionCoordinateCandidate_Build(
               &definition,
               out_contract) ==
           SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK;
}

/* 建立运行配置、位置合同和后续输入使用的同一消费上下文。 */
static bool TestSafetyInterfacePipeline_MakeFixture(
    TestSafetyInterfacePipelineFixture *fixture,
    SafetyAoParticipation ao_participation)
{
    (void)memset(fixture, 0, sizeof(*fixture));
    if (!TestSafetyInterfacePipeline_MakeSession(
            false,
            100U,
            600U,
            ao_participation,
            &fixture->session,
            &fixture->timing_identity)) {
        return false;
    }
    fixture->projection_limits.action_timeout_ms = 100U;
    fixture->projection_limits.maximum_sample_counter_delta = 10U;
    if (SafetyRuntimeProjectionCandidate_BuildConfig(
            &fixture->session,
            &fixture->timing_identity,
            &fixture->projection_limits,
            &fixture->runtime_config) !=
        SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_OK) {
        return false;
    }
    if (!TestSafetyInterfacePipeline_MakePositionContract(
            &fixture->position_contract)) {
        return false;
    }

    fixture->input_context.boot_incarnation_id = TEST_PIPELINE_BOOT_ID;
    fixture->input_context.safety_session_epoch_id =
        TEST_PIPELINE_SESSION_ID;
    fixture->input_context.time_domain_id = TEST_PIPELINE_TIME_DOMAIN;
    fixture->input_context.config_generation =
        fixture->session.safety_config_generation;
    fixture->input_context.config_crc32c =
        fixture->session.config_snapshot.config_crc32c;
    fixture->input_context.consume_deadline_ms = UINT64_C(2000);
    fixture->owner_context.boot_incarnation_id = TEST_PIPELINE_BOOT_ID;
    fixture->owner_context.safety_session_epoch_id =
        TEST_PIPELINE_SESSION_ID;
    fixture->owner_context.time_domain_id = TEST_PIPELINE_TIME_DOMAIN;
    fixture->owner_context.config_generation =
        fixture->input_context.config_generation;
    fixture->owner_context.config_crc32c =
        fixture->input_context.config_crc32c;
    return true;
}

/*
 * 函数用途：构造一帧传感器、位置和运动三路同刻候选输入。
 * 调用场景：端到端方式 5 流水线准备各阶段样本时调用。
 * 关键约束：三路值必须经各自冻结观察投影生成，post-stop 仅在停机确认后启用。
 */
static SafetyInputAssembly TestSafetyInterfacePipeline_MakeAssembly(
    const TestSafetyInterfacePipelineFixture *fixture,
    uint32_t sample_counter,
    uint32_t frequency_hz_x1000,
    SafetyFixedFrequencyDirection direction,
    uint32_t speed_x100,
    uint64_t now_ms,
    bool post_stop_required)
{
    SafetyInputAssembly assembly;
    SafetyMotionInputSourceCandidateObservation motion_observation;
    SafetyPositionInputSourceCandidateObservation position_observation;
    SafetySensorInputSourceCandidateObservation sensor_observation;
    SensorSafeDm4Payload dm4_payload;

    (void)memset(&assembly, 0, sizeof(assembly));
    (void)memset(&motion_observation, 0, sizeof(motion_observation));
    (void)memset(&position_observation, 0, sizeof(position_observation));
    (void)memset(&sensor_observation, 0, sizeof(sensor_observation));
    (void)memset(&dm4_payload, 0, sizeof(dm4_payload));
    dm4_payload.field_valid_mask = SENSOR_SAFE_DM4_LEVEL_REQUIRED_MASK;
    dm4_payload.signal_quality = 100U;
    /* 新版液位正常状态：自激、测水和磁零点开启；不以零状态冒充有效液位。 */
    dm4_payload.dm4_status_raw = UINT32_C(0x00000099);
    dm4_payload.level_frequency_hz_x1000 = frequency_hz_x1000;
    if (SensorSafeProfileDm4_EncodePayload(
            &dm4_payload,
            sensor_observation.snapshot.profile_payload) !=
        SENSOR_SAFE_OK) {
        return assembly;
    }
    sensor_observation.snapshot.profile_key =
        fixture->timing_identity.profile_key;
    sensor_observation.snapshot.session_id = TEST_PIPELINE_SESSION_ID;
    sensor_observation.snapshot.rx_sof_time_ms = now_ms;
    sensor_observation.snapshot.rx_complete_time_ms = now_ms;
    sensor_observation.snapshot.expire_time_ms =
        now_ms + fixture->runtime_config.maximum_sample_age_ms + 1U;
    sensor_observation.snapshot.stream_seq = sample_counter;
    sensor_observation.snapshot.sample_counter = sample_counter;
    sensor_observation.snapshot.profile_config_crc32 =
        fixture->timing_identity.profile_config_crc32;
    sensor_observation.snapshot.safety_param_crc32 =
        fixture->timing_identity.safety_param_crc32;
    sensor_observation.snapshot.effective_age_ms = 0U;
    sensor_observation.snapshot.data_age_ms = 0U;
    sensor_observation.snapshot.safety_status =
        SENSOR_SAFE_STATUS_ALLOWED_MASK;
    sensor_observation.snapshot.safety_diag = 0U;
    sensor_observation.snapshot.source_address =
        TEST_PIPELINE_SENSOR_ADDRESS;
    sensor_observation.snapshot.profile_payload_len =
        SENSOR_SAFE_DM4_PAYLOAD_LEN;
    sensor_observation.snapshot.generation = 1000U + sample_counter;
    sensor_observation.receipt.monitor_result = SENSOR_SAFE_OK;
    sensor_observation.receipt.quality_verdict =
        SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_QUALITY_ACCEPTED;
    sensor_observation.receipt.boot_incarnation_id = TEST_PIPELINE_BOOT_ID;
    sensor_observation.receipt.safety_session_epoch_id =
        TEST_PIPELINE_SESSION_ID;
    sensor_observation.receipt.expected_session_id =
        TEST_PIPELINE_SESSION_ID;
    sensor_observation.receipt.observed_at_ms = now_ms;
    sensor_observation.receipt.time_domain_id = TEST_PIPELINE_TIME_DOMAIN;
    sensor_observation.receipt.generation_before = 1000U + sample_counter;
    sensor_observation.receipt.generation_after = 1000U + sample_counter;
    sensor_observation.receipt.value_receipt_tag = 2000U + sample_counter;
    sensor_observation.receipt.expected_profile_config_crc32 =
        fixture->timing_identity.profile_config_crc32;
    sensor_observation.receipt.expected_safety_param_crc32 =
        fixture->timing_identity.safety_param_crc32;
    sensor_observation.receipt.expected_profile_key =
        fixture->timing_identity.profile_key;
    sensor_observation.receipt.expected_source_address =
        TEST_PIPELINE_SENSOR_ADDRESS;
    if (SafetySensorInputSourceCandidate_Project(
            &sensor_observation,
            &assembly.sensor) !=
        SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_OK) {
        (void)memset(&assembly, 0, sizeof(assembly));
        return assembly;
    }

    position_observation.boot_incarnation_id = TEST_PIPELINE_BOOT_ID;
    position_observation.safety_session_epoch_id = TEST_PIPELINE_SESSION_ID;
    position_observation.actual_position_source_identity =
        fixture->position_contract.definition.position_source_identity;
    position_observation.expected_position_source_identity =
        fixture->position_contract.definition.position_source_identity;
    position_observation.capture_time_ms = now_ms;
    position_observation.observed_at_ms = now_ms;
    position_observation.expire_time_ms =
        now_ms + TEST_PIPELINE_SOURCE_MAX_AGE_MS + 1U;
    position_observation.validity =
        SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_VALIDITY_ACCEPTED;
    position_observation.time_domain_id = TEST_PIPELINE_TIME_DOMAIN;
    position_observation.generation_before = 3000U + sample_counter;
    position_observation.generation_after = 3000U + sample_counter;
    position_observation.value_receipt_tag = 4000U + sample_counter;
    position_observation.position_raw_count = TEST_PIPELINE_POSITION_RAW;
    if (SafetyPositionInputSourceCandidate_Project(
            &position_observation,
            &assembly.position) !=
        SAFETY_POSITION_INPUT_SOURCE_CANDIDATE_RESULT_OK) {
        (void)memset(&assembly, 0, sizeof(assembly));
        return assembly;
    }

    motion_observation.boot_incarnation_id = TEST_PIPELINE_BOOT_ID;
    motion_observation.safety_session_epoch_id = TEST_PIPELINE_SESSION_ID;
    motion_observation.actual_motion_source_identity =
        TEST_PIPELINE_MOTION_SOURCE_ID;
    motion_observation.expected_motion_source_identity =
        TEST_PIPELINE_MOTION_SOURCE_ID;
    motion_observation.capture_time_ms = now_ms;
    motion_observation.observed_at_ms = now_ms;
    motion_observation.expire_time_ms =
        now_ms + TEST_PIPELINE_SOURCE_MAX_AGE_MS + 1U;
    motion_observation.time_domain_id = TEST_PIPELINE_TIME_DOMAIN;
    motion_observation.generation_before = 5000U + sample_counter;
    motion_observation.generation_after = 5000U + sample_counter;
    motion_observation.fact_receipt_tag = 6000U + sample_counter;
    motion_observation.accepted_action_receipt_tag =
        7000U + sample_counter;
    motion_observation.applied_action_receipt_tag = 8000U + sample_counter;
    motion_observation.expected_accepted_action_receipt_tag =
        motion_observation.accepted_action_receipt_tag;
    motion_observation.expected_applied_action_receipt_tag =
        motion_observation.applied_action_receipt_tag;
    motion_observation.validity =
        SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_VALIDITY_ACCEPTED;
    motion_observation.actual_direction = direction;
    motion_observation.actual_speed_x100 = speed_x100;
    if (SafetyMotionInputSourceCandidate_Project(
            &motion_observation,
            &assembly.motion) !=
        SAFETY_MOTION_INPUT_SOURCE_CANDIDATE_RESULT_OK) {
        (void)memset(&assembly, 0, sizeof(assembly));
        return assembly;
    }

    assembly.context.boot_incarnation_id = TEST_PIPELINE_BOOT_ID;
    assembly.context.safety_session_epoch_id = TEST_PIPELINE_SESSION_ID;
    assembly.context.time_domain_id = TEST_PIPELINE_TIME_DOMAIN;
    assembly.context.config_generation =
        fixture->input_context.config_generation;
    assembly.context.config_crc32c = fixture->input_context.config_crc32c;
    assembly.context.assembled_at_ms = now_ms;
    assembly.context.sensor_input_max_age_ms =
        fixture->runtime_config.maximum_sample_age_ms;
    assembly.context.position_max_age_ms = TEST_PIPELINE_SOURCE_MAX_AGE_MS;
    assembly.context.motion_max_age_ms = TEST_PIPELINE_SOURCE_MAX_AGE_MS;
    assembly.context.max_input_skew_ms = 0U;
    assembly.context.position_min_raw_count = 0;
    assembly.context.position_max_raw_count = 10000;
    assembly.context.maximum_motion_speed_x100 =
        fixture->runtime_config.fixed_frequency.max_speed_x100;
    if (post_stop_required) {
        assembly.context.post_stop.required = 1U;
        assembly.context.post_stop.counter_present = 1U;
        assembly.context.post_stop.barrier_sample_counter =
            TEST_PIPELINE_POST_STOP_COUNTER;
        assembly.context.post_stop.stop_receipt_tag = 9003U;
        assembly.context.post_stop.stop_confirmed_at_ms =
            TEST_PIPELINE_STOP_TIME_MS;
        assembly.context.post_stop.input_deadline_ms =
            TEST_PIPELINE_POST_STOP_DEADLINE_MS;
    }

    return assembly;
}

/* 用最近一次停机完成事实替换后续稳定输入使用的 post-stop 屏障。 */
static void TestSafetyInterfacePipeline_SetPostStopBarrier(
    SafetyInputAssembly *assembly,
    uint32_t barrier_sample_counter,
    uint32_t stop_receipt_tag,
    uint64_t stop_confirmed_at_ms,
    uint64_t input_deadline_ms)
{
    assembly->context.post_stop.required = 1U;
    assembly->context.post_stop.counter_present = 1U;
    assembly->context.post_stop.barrier_sample_counter =
        barrier_sample_counter;
    assembly->context.post_stop.stop_receipt_tag = stop_receipt_tag;
    assembly->context.post_stop.stop_confirmed_at_ms =
        stop_confirmed_at_ms;
    assembly->context.post_stop.input_deadline_ms = input_deadline_ms;
}

/* 把一帧 assembly 构造成快照，并用同一位置三元组生成工程值。 */
static uint32_t TestSafetyInterfacePipeline_BuildBoundInput(
    const TestSafetyInterfacePipelineFixture *fixture,
    const SafetyInputAssembly *assembly,
    SafetyInputSnapshot *out_snapshot,
    SafetyPositionCoordinateCandidateValue *out_position)
{
    SafetyPositionCoordinateCandidateRawSample raw_sample;

    TEST_CHECK(SafetyInputSnapshot_Build(assembly, out_snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_OK);
    (void)memset(&raw_sample, 0, sizeof(raw_sample));
    raw_sample.position_source_identity =
        fixture->position_contract.definition.position_source_identity;
    raw_sample.coordinate_contract_id =
        fixture->position_contract.definition.coordinate_contract_id;
    raw_sample.coordinate_contract_generation =
        fixture->position_contract.definition.coordinate_contract_generation;
    raw_sample.position_count_mode =
        fixture->position_contract.definition.position_count_mode;
    raw_sample.position_generation = out_snapshot->position_generation;
    raw_sample.position_value_receipt_tag =
        out_snapshot->position_value_receipt_tag;
    raw_sample.raw_baseline_receipt_tag =
        fixture->position_contract.definition.raw_baseline_receipt_tag;
    raw_sample.position_raw_count = out_snapshot->position_raw_count;
    TEST_CHECK(SafetyPositionInputBindingCandidate_BindAndConvert(
                   out_snapshot,
                   &fixture->position_contract,
                   &raw_sample,
                   out_position) ==
               SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK);
    return 0U;
}

/* fake sink 对每个交接决策只消费一次，不执行真实安全动作。 */
static void TestSafetyInterfacePipeline_ConsumeFaultHandoff(
    SafetyRuntimeFaultHandoffCandidateDecision decision,
    TestSafetyInterfacePipelineFaultHandoffSink *sink)
{
    if (decision.route ==
        (uint32_t)
            SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED) {
        sink->call_count++;
        sink->last_decision = decision;
    }
}

/* 校验分类纯值，并证明非提交结果恰好进入 fake sink 一次。 */
static uint32_t TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
    SafetyRuntimeFaultHandoffCandidateDecision decision,
    uint32_t expected_route,
    uint32_t expected_domain,
    uint32_t expected_raw_result,
    uint32_t expected_failure_class,
    uint32_t expected_obligations,
    TestSafetyInterfacePipelineFaultHandoffSink *sink)
{
    uint32_t call_count_before;
    uint32_t expected_call_count;

    call_count_before = sink->call_count;
    TestSafetyInterfacePipeline_ConsumeFaultHandoff(decision, sink);
    expected_call_count = call_count_before;
    if (expected_route ==
        (uint32_t)
            SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED) {
        expected_call_count++;
    }

    TEST_CHECK(decision.route == expected_route);
    TEST_CHECK(decision.domain == expected_domain);
    TEST_CHECK(decision.raw_result == expected_raw_result);
    TEST_CHECK(decision.failure_class == expected_failure_class);
    TEST_CHECK(decision.required_obligations == expected_obligations);
    TEST_CHECK(sink->call_count == expected_call_count);
    if (expected_route ==
        (uint32_t)
            SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED) {
        TEST_CHECK(sink->last_decision.route == decision.route);
        TEST_CHECK(sink->last_decision.domain == decision.domain);
        TEST_CHECK(sink->last_decision.raw_result == decision.raw_result);
        TEST_CHECK(sink->last_decision.failure_class == decision.failure_class);
        TEST_CHECK(sink->last_decision.required_obligations ==
                   decision.required_obligations);
    }
    return 0U;
}

/* 由唯一 owner 提交一次事件，并原子替换完整状态、动作和票据。 */
static uint32_t TestSafetyInterfacePipeline_TickOwner(
    const SafetyRuntimeOwnerCandidateContext *context,
    SafetyRuntimeOwnerCandidateState *state,
    const SafetyRuntimeEvent *event,
    SafetyRuntimeOwnerCandidateResult expected_result,
    TestSafetyInterfacePipelineFaultHandoffSink *fault_handoff_sink,
    SafetyRuntimeAction *out_action,
    SafetyRuntimeOwnerCandidateActionTicket *out_ticket)
{
    SafetyRuntimeOwnerCandidateAdvance advance;
    SafetyRuntimeFaultHandoffCandidateDecision handoff_decision;
    SafetyRuntimeOwnerCandidateResult owner_result;

    TEST_CHECK((expected_result ==
                SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK) ||
               (expected_result ==
                SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED));
    owner_result = SafetyRuntimeOwnerCandidate_Tick(
        context,
        state->binding.runtime_generation,
        state,
        event,
        &advance);
    handoff_decision = SafetyRuntimeFaultHandoffCandidate_RouteOwnerResult(
        (uint32_t)owner_result);
    TestSafetyInterfacePipeline_ConsumeFaultHandoff(
        handoff_decision,
        fault_handoff_sink);
    TEST_CHECK(owner_result == expected_result);
    if (expected_result ==
        SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK) {
        TEST_CHECK(handoff_decision.route ==
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_NORMAL);
    } else {
        TEST_CHECK(handoff_decision.route ==
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_COMMITTED_FAULT_LOCKED);
    }
    *state = advance.next_state;
    *out_action = advance.action;
    *out_ticket = advance.action_ticket;
    return 0U;
}

/* 推进一份已绑定输入；唯一入口保证每帧最多调用一次 owner。 */
static uint32_t TestSafetyInterfacePipeline_AdvanceBoundInput(
    const TestSafetyInterfacePipelineFixture *fixture,
    const SafetyInputAssembly *assembly,
    const SafetyRuntimeOwnerCandidateState *state,
    TestSafetyInterfacePipelineFaultHandoffSink *fault_handoff_sink,
    SafetyRuntimeAction *out_action,
    SafetyRuntimeOwnerCandidateActionTicket *out_ticket,
    const SafetyInputSnapshot *snapshot,
    const SafetyPositionCoordinateCandidateValue *position,
    SafetyRuntimeIngressCandidateSampleAdvance *out_sample_advance)
{
    SafetyRuntimeIngressCandidateSampleAdvance advance;
    SafetyRuntimeFaultHandoffCandidateDecision handoff_decision;
    SafetyRuntimeIngressCandidateResult ingress_result;

    ingress_result = SafetyRuntimeIngressCandidate_AdvanceSample(
        &fixture->owner_context,
        state->binding.runtime_generation,
        state,
        snapshot,
        &fixture->input_context,
        &fixture->position_contract,
        position,
        TEST_PIPELINE_POSITION_UNIT,
        assembly->context.assembled_at_ms,
        &advance);
    handoff_decision = SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(
        (uint32_t)ingress_result);
    TestSafetyInterfacePipeline_ConsumeFaultHandoff(
        handoff_decision,
        fault_handoff_sink);
    TEST_CHECK(ingress_result ==
               SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_OK);
    TEST_CHECK(handoff_decision.route ==
               (uint32_t)
                   SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_NORMAL);
    *out_action = advance.owner_advance.action;
    *out_ticket = advance.owner_advance.action_ticket;
    *out_sample_advance = advance;
    return 0U;
}

/* 投影一帧完整输入并返回唯一 owner 的纯值推进，由调用方决定成对提交时点。 */
static uint32_t TestSafetyInterfacePipeline_ProjectAndTick(
    const TestSafetyInterfacePipelineFixture *fixture,
    const SafetyInputAssembly *assembly,
    const SafetyRuntimeOwnerCandidateState *state,
    TestSafetyInterfacePipelineFaultHandoffSink *fault_handoff_sink,
    SafetyRuntimeAction *out_action,
    SafetyRuntimeOwnerCandidateActionTicket *out_ticket,
    SafetyInputSnapshot *out_snapshot,
    SafetyPositionCoordinateCandidateValue *out_position,
    SafetyRuntimeIngressCandidateSampleAdvance *out_sample_advance)
{
    uint32_t build_result;

    build_result = TestSafetyInterfacePipeline_BuildBoundInput(
        fixture,
        assembly,
        out_snapshot,
        out_position);
    TEST_CHECK(build_result == 0U);
    TEST_CHECK(TestSafetyInterfacePipeline_AdvanceBoundInput(
                   fixture,
                   assembly,
                   state,
                   fault_handoff_sink,
                   out_action,
                   out_ticket,
                   out_snapshot,
                   out_position,
                   out_sample_advance) == 0U);
    return 0U;
}

/* fake executor 只返回端口事实，动作身份由 owner 同轮票据提供。 */
static uint32_t TestSafetyInterfacePipeline_CompleteAction(
    const SafetyRuntimeOwnerCandidateContext *context,
    SafetyRuntimeOwnerCandidateState *state,
    const SafetyRuntimeOwnerCandidateActionTicket *issued_ticket,
    uint64_t now_ms,
    TestSafetyInterfacePipelineFaultHandoffSink *fault_handoff_sink,
    SafetyRuntimeAction *out_action,
    SafetyRuntimeOwnerCandidateActionTicket *out_ticket)
{
    SafetyRuntimeOwnerCandidateCompletionFact fact = {0};
    SafetyRuntimeFaultHandoffCandidateDecision handoff_decision;
    SafetyRuntimeOwnerCandidateCompletionResult completion_result;
    SafetyRuntimeEvent event;
    uint32_t tick_result;

    fact.completed_at_ms = now_ms;
    fact.port_status = (uint32_t)SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    fact.retry_generation = issued_ticket->retry_generation;
    if ((issued_ticket->action_type ==
         (uint32_t)SAFETY_RUNTIME_ACTION_MOTION_MOVE) ||
        (issued_ticket->action_type ==
         (uint32_t)SAFETY_RUNTIME_ACTION_MOTION_STOP)) {
        fact.motion_action_applied_valid = 1U;
        fact.motion_fact_valid = 1U;
        fact.motion_action_applied_at_ms = now_ms - UINT64_C(1);
        fact.motion_fact_captured_at_ms = now_ms;
        if (issued_ticket->action_type ==
            (uint32_t)SAFETY_RUNTIME_ACTION_MOTION_MOVE) {
            fact.confirmed_motion_direction = issued_ticket->direction;
            fact.confirmed_motion_speed_x100 = issued_ticket->speed_x100;
        } else {
            fact.confirmed_motion_direction =
                (uint32_t)SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
            fact.confirmed_motion_speed_x100 = 0U;
        }
    }

    completion_result = SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
        state,
        issued_ticket,
        &fact,
        &event);
    handoff_decision =
        SafetyRuntimeFaultHandoffCandidate_RouteCompletionResult(
            (uint32_t)completion_result);
    TestSafetyInterfacePipeline_ConsumeFaultHandoff(
        handoff_decision,
        fault_handoff_sink);
    TEST_CHECK(completion_result ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK);
    TEST_CHECK(handoff_decision.route ==
               (uint32_t)
                   SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_NORMAL);
    tick_result = TestSafetyInterfacePipeline_TickOwner(
        context,
        state,
        &event,
        SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK,
        fault_handoff_sink,
        out_action,
        out_ticket);
    if (tick_result != 0U) {
        return tick_result;
    }
    return 0U;
}

/* 对象表示只通过字符类型读取，符合字符指针例外。 */
#define TestSafetyInterfacePipeline_IsZero(object_, object_size_) \
    SafetyTest_AreBytesZero(                     \
        (const unsigned char *)(object_), (object_size_))

/* 验证配置字段唯一映射及跨合同不变量在投影边界失败关闭。 */
static uint32_t TestSafetyInterfacePipeline_ConfigProjection(void)
{
    TestSafetyInterfacePipelineFixture fixture;
    SafetySessionConfigCandidate incompatible_session;
    SafetyResolvedTimingIdentityCandidate incompatible_identity;
    SafetyRuntimeConfig output;

    TEST_CHECK(TestSafetyInterfacePipeline_MakeFixture(&fixture, SAFETY_AO_PARTICIPATION_ENABLED));
    TEST_CHECK(fixture.runtime_config.fixed_frequency.target_frequency_hz_x1000 ==
               fixture.session.fixed_frequency.target_frequency_hz_x1000);
    TEST_CHECK(fixture.runtime_config.action_timeout_ms == 100U);
    TEST_CHECK(fixture.runtime_config.sample_timeout_ms == 600U);
    TEST_CHECK(fixture.runtime_config.result_timeout_ms ==
               fixture.session.config_snapshot.search_timeout_ms);
    TEST_CHECK(fixture.runtime_config.maximum_sample_age_ms == 100U);
    TEST_CHECK(fixture.runtime_config.maximum_sample_counter_delta == 10U);

    /* 即使只破坏输出配置，运行配置准入也必须关闭，不能绕过会话检查启动。 */
    incompatible_session = fixture.session;
    incompatible_session.output_config.content_crc32c ^= 1UL;
    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyRuntimeProjectionCandidate_BuildConfig(
        &incompatible_session, &fixture.timing_identity, &fixture.projection_limits, &output) ==
        SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_SESSION_CONFIG_INVALID);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(&output, sizeof(output)));
    incompatible_session.session_config_crc32c =
        SafetySessionConfigCandidate_CalculateCrc(&incompatible_session);
    incompatible_session.session_config_crc32c_inverse =
        ~incompatible_session.session_config_crc32c;
    TEST_CHECK(SafetyRuntimeProjectionCandidate_BuildConfig(
        &incompatible_session, &fixture.timing_identity, &fixture.projection_limits, &output) ==
        SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_SESSION_CONFIG_INVALID);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(&output, sizeof(output)));

    TEST_CHECK(TestSafetyInterfacePipeline_MakeSession(
                   false,
        761U,
        557U,
        SAFETY_AO_PARTICIPATION_ENABLED,
        &incompatible_session,
        &incompatible_identity));
    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyRuntimeProjectionCandidate_BuildConfig(
                   &incompatible_session,
                   &incompatible_identity,
                   &fixture.projection_limits,
                   &output) ==
               SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_RUNTIME_CONFIG_INVALID);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(&output, sizeof(output)));
    return 0U;
}

/*
 * 函数用途：验证启动入口使用独立安全代次，而不是普通参数持久化代次。
 * 调用场景：安全代次与普通代次故意不相等的候选启动链。
 * 关键约束：本用例验证启动边界；完整端到端用例继续验证稳定结果和发布链。
 */
static uint32_t TestSafetyInterfacePipeline_IndependentGenerationStart(void)
{
    SafetySessionConfigCandidate session;
    SafetyResolvedTimingIdentityCandidate timing_identity;
    SafetyRuntimeProjectionLimitsCandidate limits;
    SafetyRuntimeOwnerCandidateContext owner_context;
    SafetyRuntimeOwnerCandidateContext ordinary_context;
    SafetyRuntimeOwnerCandidateState owner_state;
    SafetyRuntimeOwnerCandidateAdvance advance;

    TEST_CHECK(TestSafetyInterfacePipeline_MakeSession(
                   false,
        100U,
        600U,
        SAFETY_AO_PARTICIPATION_ENABLED,
        &session,
        &timing_identity));
    TEST_CHECK(session.safety_config_generation ==
               TEST_PIPELINE_DISTINCT_SAFETY_GENERATION);
    TEST_CHECK(session.safety_config_generation !=
               session.config_snapshot.source_param_generation);

    limits.action_timeout_ms = 100U;
    limits.maximum_sample_counter_delta = 10U;
    (void)memset(&owner_context, 0, sizeof(owner_context));
    owner_context.boot_incarnation_id = TEST_PIPELINE_BOOT_ID;
    owner_context.safety_session_epoch_id = TEST_PIPELINE_SESSION_ID;
    owner_context.time_domain_id = TEST_PIPELINE_TIME_DOMAIN;
    owner_context.config_generation = session.safety_config_generation;
    owner_context.config_crc32c = session.config_snapshot.config_crc32c;
    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(
                   &owner_context,
                   &owner_state) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    TEST_CHECK(SafetyRuntimeIngressCandidate_AdvanceStart(
                   &owner_context,
                   owner_state.binding.runtime_generation,
                   &owner_state,
                   &session,
                   &timing_identity,
                   &limits,
                   UINT64_C(1000),
                   &advance) ==
               SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_OK);
    TEST_CHECK(advance.action.type == SAFETY_RUNTIME_ACTION_SENSOR_START);

    ordinary_context = owner_context;
    ordinary_context.config_generation =
        session.config_snapshot.source_param_generation;
    (void)memset(&advance, 0xA5, sizeof(advance));
    TEST_CHECK(SafetyRuntimeIngressCandidate_AdvanceStart(
                   &ordinary_context,
                   owner_state.binding.runtime_generation,
                   &owner_state,
                   &session,
                   &timing_identity,
                   &limits,
                   UINT64_C(1000),
                   &advance) ==
               SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_CONTEXT_MISMATCH);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(
        &advance,
        sizeof(advance)));
    return 0U;
}

/* 逐字节比较两个完整对象表示，不解释结构体成员或填充字节。 */
static bool TestSafetyInterfacePipeline_ObjectRepresentationsEqual(
    const unsigned char *first_object,
    const unsigned char *second_object,
    size_t object_size)
{
    size_t index;
    bool equal = true;

    for (index = 0U; index < object_size; index++) {
        if (first_object[index] != second_object[index]) {
            equal = false;
        }
    }
    return equal;
}

/* 成功输出按有效字段比较，避免把结构体尾部填充字节当成语义。 */
static bool TestSafetyInterfacePipeline_RuntimeSamplesEqual(
    const SafetyRuntimeSample *first_sample,
    const SafetyRuntimeSample *second_sample)
{
    return (first_sample->frequency_hz_x1000 ==
            second_sample->frequency_hz_x1000) &&
           (first_sample->sample_counter == second_sample->sample_counter) &&
           (first_sample->data_age_ms == second_sample->data_age_ms) &&
           (first_sample->position_01mm == second_sample->position_01mm) &&
           (first_sample->quality_ok == second_sample->quality_ok);
}

/* 执行 BuildConfig 的一个单 pair 禁止布局并验证整个上下文保持。 */
static uint32_t TestSafetyInterfacePipeline_RunRejectedConfigAliasCase(
    TestPipelineConfigAliasPair pair,
    TestPipelineAliasLayout layout)
{
    TestSafetyInterfacePipelineFixture fixture;
    TestPipelineConfigAliasContext context;
    TestPipelineConfigAliasContext before;
    const SafetySessionConfigCandidate *session;
    const SafetyResolvedTimingIdentityCandidate *timing_identity;
    const SafetyRuntimeProjectionLimitsCandidate *projection_limits;
    SafetyRuntimeConfig *runtime_config;

    if (!TestSafetyInterfacePipeline_MakeFixture(&fixture, SAFETY_AO_PARTICIPATION_ENABLED)) {
        return 1U;
    }
    (void)memset(&context, 0xA5, sizeof(context));
    (void)memcpy(&context.session, &fixture.session, sizeof(context.session));
    (void)memcpy(
        &context.timing_identity,
        &fixture.timing_identity,
        sizeof(context.timing_identity));
    (void)memcpy(
        &context.projection_limits,
        &fixture.projection_limits,
        sizeof(context.projection_limits));
    session = &context.session;
    timing_identity = &context.timing_identity;
    projection_limits = &context.projection_limits;
    runtime_config = &context.runtime_config;

    switch (pair) {
        case TEST_PIPELINE_CONFIG_ALIAS_SESSION_TIMING:
            session =
                (layout == TEST_PIPELINE_ALIAS_FIRST_STARTS_INSIDE_SECOND) ?
                    &context.alias_arena.shifted_session.value :
                    &context.alias_arena.session;
            timing_identity =
                (layout == TEST_PIPELINE_ALIAS_SECOND_STARTS_INSIDE_FIRST) ?
                    &context.alias_arena.shifted_timing_identity.value :
                    &context.alias_arena.timing_identity;
            break;

        case TEST_PIPELINE_CONFIG_ALIAS_SESSION_LIMITS:
            session =
                (layout == TEST_PIPELINE_ALIAS_FIRST_STARTS_INSIDE_SECOND) ?
                    &context.alias_arena.shifted_session.value :
                    &context.alias_arena.session;
            projection_limits =
                (layout == TEST_PIPELINE_ALIAS_SECOND_STARTS_INSIDE_FIRST) ?
                    &context.alias_arena.shifted_projection_limits.value :
                    &context.alias_arena.projection_limits;
            break;

        case TEST_PIPELINE_CONFIG_ALIAS_SESSION_OUTPUT:
            session =
                (layout == TEST_PIPELINE_ALIAS_FIRST_STARTS_INSIDE_SECOND) ?
                    &context.alias_arena.shifted_session.value :
                    &context.alias_arena.session;
            runtime_config =
                (layout == TEST_PIPELINE_ALIAS_SECOND_STARTS_INSIDE_FIRST) ?
                    &context.alias_arena.shifted_runtime_config.value :
                    &context.alias_arena.runtime_config;
            break;

        case TEST_PIPELINE_CONFIG_ALIAS_TIMING_LIMITS:
            timing_identity =
                (layout == TEST_PIPELINE_ALIAS_FIRST_STARTS_INSIDE_SECOND) ?
                    &context.alias_arena.shifted_timing_identity.value :
                    &context.alias_arena.timing_identity;
            projection_limits =
                (layout == TEST_PIPELINE_ALIAS_SECOND_STARTS_INSIDE_FIRST) ?
                    &context.alias_arena.shifted_projection_limits.value :
                    &context.alias_arena.projection_limits;
            break;

        case TEST_PIPELINE_CONFIG_ALIAS_TIMING_OUTPUT:
            timing_identity =
                (layout == TEST_PIPELINE_ALIAS_FIRST_STARTS_INSIDE_SECOND) ?
                    &context.alias_arena.shifted_timing_identity.value :
                    &context.alias_arena.timing_identity;
            runtime_config =
                (layout == TEST_PIPELINE_ALIAS_SECOND_STARTS_INSIDE_FIRST) ?
                    &context.alias_arena.shifted_runtime_config.value :
                    &context.alias_arena.runtime_config;
            break;

        case TEST_PIPELINE_CONFIG_ALIAS_LIMITS_OUTPUT:
            projection_limits =
                (layout == TEST_PIPELINE_ALIAS_FIRST_STARTS_INSIDE_SECOND) ?
                    &context.alias_arena.shifted_projection_limits.value :
                    &context.alias_arena.projection_limits;
            runtime_config =
                (layout == TEST_PIPELINE_ALIAS_SECOND_STARTS_INSIDE_FIRST) ?
                    &context.alias_arena.shifted_runtime_config.value :
                    &context.alias_arena.runtime_config;
            break;

        default:
            return 1U;
    }

    (void)memcpy(&before, &context, sizeof(before));
    if (SafetyRuntimeProjectionCandidate_BuildConfig(
            session,
            timing_identity,
            projection_limits,
            runtime_config) !=
        SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_INVALID_ARGUMENT) {
        return 1U;
    }
    if (!TestSafetyInterfacePipeline_ObjectRepresentationsEqual(
            (const unsigned char *)&context,
            (const unsigned char *)&before,
            sizeof(context))) {
        return 1U;
    }
    return 0U;
}

/* 执行 BuildSampleForContext 的一个单 pair 禁止布局并验证整个上下文保持。 */
static uint32_t TestSafetyInterfacePipeline_RunRejectedSampleAliasCase(
    TestPipelineSampleAliasPair pair,
    TestPipelineAliasLayout layout)
{
    TestSafetyInterfacePipelineFixture fixture;
    TestPipelineSampleAliasContext context;
    TestPipelineSampleAliasContext before;
    SafetyInputAssembly assembly;
    SafetyInputSnapshot input_snapshot;
    SafetyPositionCoordinateCandidateValue position_value;
    const SafetyInputSnapshot *source_input;
    const SafetyFixedFrequencyInputProjectionContext *expected_context;
    const SafetyPositionCoordinateCandidate *position_contract;
    const SafetyPositionCoordinateCandidateValue *position;
    SafetyRuntimeSample *runtime_sample;

    if (!TestSafetyInterfacePipeline_MakeFixture(&fixture, SAFETY_AO_PARTICIPATION_ENABLED)) {
        return 1U;
    }
    assembly = TestSafetyInterfacePipeline_MakeAssembly(
        &fixture,
        41U,
        fixture.runtime_config.fixed_frequency.target_frequency_hz_x1000,
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED,
        0U,
        UINT64_C(1002),
        false);
    if (TestSafetyInterfacePipeline_BuildBoundInput(
            &fixture,
            &assembly,
            &input_snapshot,
            &position_value) != 0U) {
        return 1U;
    }

    (void)memset(&context, 0xA5, sizeof(context));
    (void)memcpy(
        &context.input_snapshot,
        &input_snapshot,
        sizeof(context.input_snapshot));
    (void)memcpy(
        &context.input_context,
        &fixture.input_context,
        sizeof(context.input_context));
    (void)memcpy(
        &context.position_contract,
        &fixture.position_contract,
        sizeof(context.position_contract));
    (void)memcpy(
        &context.position_value,
        &position_value,
        sizeof(context.position_value));
    source_input = &context.input_snapshot;
    expected_context = &context.input_context;
    position_contract = &context.position_contract;
    position = &context.position_value;
    runtime_sample = &context.runtime_sample;

    switch (pair) {
        case TEST_PIPELINE_SAMPLE_ALIAS_INPUT_CONTEXT:
            source_input =
                (layout == TEST_PIPELINE_ALIAS_FIRST_STARTS_INSIDE_SECOND) ?
                    &context.alias_arena.shifted_input_snapshot.value :
                    &context.alias_arena.input_snapshot;
            expected_context =
                (layout == TEST_PIPELINE_ALIAS_SECOND_STARTS_INSIDE_FIRST) ?
                    &context.alias_arena.shifted_input_context.value :
                    &context.alias_arena.input_context;
            break;

        case TEST_PIPELINE_SAMPLE_ALIAS_INPUT_CONTRACT:
            source_input =
                (layout == TEST_PIPELINE_ALIAS_FIRST_STARTS_INSIDE_SECOND) ?
                    &context.alias_arena.shifted_input_snapshot.value :
                    &context.alias_arena.input_snapshot;
            position_contract =
                (layout == TEST_PIPELINE_ALIAS_SECOND_STARTS_INSIDE_FIRST) ?
                    &context.alias_arena.shifted_position_contract.value :
                    &context.alias_arena.position_contract;
            break;

        case TEST_PIPELINE_SAMPLE_ALIAS_INPUT_VALUE:
            source_input =
                (layout == TEST_PIPELINE_ALIAS_FIRST_STARTS_INSIDE_SECOND) ?
                    &context.alias_arena.shifted_input_snapshot.value :
                    &context.alias_arena.input_snapshot;
            position =
                (layout == TEST_PIPELINE_ALIAS_SECOND_STARTS_INSIDE_FIRST) ?
                    &context.alias_arena.shifted_position_value.value :
                    &context.alias_arena.position_value;
            break;

        case TEST_PIPELINE_SAMPLE_ALIAS_INPUT_OUTPUT:
            source_input =
                (layout == TEST_PIPELINE_ALIAS_FIRST_STARTS_INSIDE_SECOND) ?
                    &context.alias_arena.shifted_input_snapshot.value :
                    &context.alias_arena.input_snapshot;
            runtime_sample =
                (layout == TEST_PIPELINE_ALIAS_SECOND_STARTS_INSIDE_FIRST) ?
                    &context.alias_arena.shifted_runtime_sample.value :
                    &context.alias_arena.runtime_sample;
            break;

        case TEST_PIPELINE_SAMPLE_ALIAS_CONTEXT_CONTRACT:
            expected_context =
                (layout == TEST_PIPELINE_ALIAS_FIRST_STARTS_INSIDE_SECOND) ?
                    &context.alias_arena.shifted_input_context.value :
                    &context.alias_arena.input_context;
            position_contract =
                (layout == TEST_PIPELINE_ALIAS_SECOND_STARTS_INSIDE_FIRST) ?
                    &context.alias_arena.shifted_position_contract.value :
                    &context.alias_arena.position_contract;
            break;

        case TEST_PIPELINE_SAMPLE_ALIAS_CONTEXT_VALUE:
            expected_context =
                (layout == TEST_PIPELINE_ALIAS_FIRST_STARTS_INSIDE_SECOND) ?
                    &context.alias_arena.shifted_input_context.value :
                    &context.alias_arena.input_context;
            position =
                (layout == TEST_PIPELINE_ALIAS_SECOND_STARTS_INSIDE_FIRST) ?
                    &context.alias_arena.shifted_position_value.value :
                    &context.alias_arena.position_value;
            break;

        case TEST_PIPELINE_SAMPLE_ALIAS_CONTEXT_OUTPUT:
            expected_context =
                (layout == TEST_PIPELINE_ALIAS_FIRST_STARTS_INSIDE_SECOND) ?
                    &context.alias_arena.shifted_input_context.value :
                    &context.alias_arena.input_context;
            runtime_sample =
                (layout == TEST_PIPELINE_ALIAS_SECOND_STARTS_INSIDE_FIRST) ?
                    &context.alias_arena.shifted_runtime_sample.value :
                    &context.alias_arena.runtime_sample;
            break;

        case TEST_PIPELINE_SAMPLE_ALIAS_CONTRACT_VALUE:
            position_contract =
                (layout == TEST_PIPELINE_ALIAS_FIRST_STARTS_INSIDE_SECOND) ?
                    &context.alias_arena.shifted_position_contract.value :
                    &context.alias_arena.position_contract;
            position =
                (layout == TEST_PIPELINE_ALIAS_SECOND_STARTS_INSIDE_FIRST) ?
                    &context.alias_arena.shifted_position_value.value :
                    &context.alias_arena.position_value;
            break;

        case TEST_PIPELINE_SAMPLE_ALIAS_CONTRACT_OUTPUT:
            position_contract =
                (layout == TEST_PIPELINE_ALIAS_FIRST_STARTS_INSIDE_SECOND) ?
                    &context.alias_arena.shifted_position_contract.value :
                    &context.alias_arena.position_contract;
            runtime_sample =
                (layout == TEST_PIPELINE_ALIAS_SECOND_STARTS_INSIDE_FIRST) ?
                    &context.alias_arena.shifted_runtime_sample.value :
                    &context.alias_arena.runtime_sample;
            break;

        case TEST_PIPELINE_SAMPLE_ALIAS_VALUE_OUTPUT:
            position =
                (layout == TEST_PIPELINE_ALIAS_FIRST_STARTS_INSIDE_SECOND) ?
                    &context.alias_arena.shifted_position_value.value :
                    &context.alias_arena.position_value;
            runtime_sample =
                (layout == TEST_PIPELINE_ALIAS_SECOND_STARTS_INSIDE_FIRST) ?
                    &context.alias_arena.shifted_runtime_sample.value :
                    &context.alias_arena.runtime_sample;
            break;

        default:
            return 1U;
    }

    (void)memcpy(&before, &context, sizeof(before));
    if (SafetyRuntimeProjectionCandidate_BuildSampleForContext(
            source_input,
            expected_context,
            position_contract,
            position,
            TEST_PIPELINE_POSITION_UNIT,
            UINT64_C(1002),
            runtime_sample) !=
        SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_INVALID_ARGUMENT) {
        return 1U;
    }
    if (!TestSafetyInterfacePipeline_ObjectRepresentationsEqual(
            (const unsigned char *)&context,
            (const unsigned char *)&before,
            sizeof(context))) {
        return 1U;
    }
    return 0U;
}

/* 执行 BuildConfig 的一个有向零间隙紧邻布局并验证正常投影。 */
static uint32_t TestSafetyInterfacePipeline_RunAdjacentConfigCase(
    TestPipelineConfigAliasPair pair,
    TestPipelineAdjacentDirection direction)
{
    TestSafetyInterfacePipelineFixture fixture;
    TestPipelineConfigTightContext context;
    SafetySessionConfigCandidate *session;
    SafetyResolvedTimingIdentityCandidate *timing_identity;
    SafetyRuntimeProjectionLimitsCandidate *projection_limits;
    SafetyRuntimeConfig *runtime_config;

    if (!TestSafetyInterfacePipeline_MakeFixture(&fixture, SAFETY_AO_PARTICIPATION_ENABLED)) {
        return 1U;
    }
    (void)memset(&context, 0xA5, sizeof(context));
    session = &context.session;
    timing_identity = &context.timing_identity;
    projection_limits = &context.projection_limits;
    runtime_config = &context.runtime_config;

    switch (pair) {
        case TEST_PIPELINE_CONFIG_ALIAS_SESSION_TIMING:
            if (direction == TEST_PIPELINE_ADJACENT_FIRST_THEN_SECOND) {
                session = &context.tight_arena.session_timing.first;
                timing_identity = &context.tight_arena.session_timing.second;
            } else {
                timing_identity = &context.tight_arena.timing_session.first;
                session = &context.tight_arena.timing_session.second;
            }
            break;

        case TEST_PIPELINE_CONFIG_ALIAS_SESSION_LIMITS:
            if (direction == TEST_PIPELINE_ADJACENT_FIRST_THEN_SECOND) {
                session = &context.tight_arena.session_limits.first;
                projection_limits = &context.tight_arena.session_limits.second;
            } else {
                projection_limits = &context.tight_arena.limits_session.first;
                session = &context.tight_arena.limits_session.second;
            }
            break;

        case TEST_PIPELINE_CONFIG_ALIAS_SESSION_OUTPUT:
            if (direction == TEST_PIPELINE_ADJACENT_FIRST_THEN_SECOND) {
                session = &context.tight_arena.session_config.first;
                runtime_config = &context.tight_arena.session_config.second;
            } else {
                runtime_config = &context.tight_arena.config_session.first;
                session = &context.tight_arena.config_session.second;
            }
            break;

        case TEST_PIPELINE_CONFIG_ALIAS_TIMING_LIMITS:
            if (direction == TEST_PIPELINE_ADJACENT_FIRST_THEN_SECOND) {
                timing_identity = &context.tight_arena.timing_limits.first;
                projection_limits = &context.tight_arena.timing_limits.second;
            } else {
                projection_limits = &context.tight_arena.limits_timing.first;
                timing_identity = &context.tight_arena.limits_timing.second;
            }
            break;

        case TEST_PIPELINE_CONFIG_ALIAS_TIMING_OUTPUT:
            if (direction == TEST_PIPELINE_ADJACENT_FIRST_THEN_SECOND) {
                timing_identity = &context.tight_arena.timing_config.first;
                runtime_config = &context.tight_arena.timing_config.second;
            } else {
                runtime_config = &context.tight_arena.config_timing.first;
                timing_identity = &context.tight_arena.config_timing.second;
            }
            break;

        case TEST_PIPELINE_CONFIG_ALIAS_LIMITS_OUTPUT:
            if (direction == TEST_PIPELINE_ADJACENT_FIRST_THEN_SECOND) {
                projection_limits = &context.tight_arena.limits_config.first;
                runtime_config = &context.tight_arena.limits_config.second;
            } else {
                runtime_config = &context.tight_arena.config_limits.first;
                projection_limits = &context.tight_arena.config_limits.second;
            }
            break;

        default:
            return 1U;
    }

    (void)memcpy(session, &fixture.session, sizeof(*session));
    (void)memcpy(
        timing_identity,
        &fixture.timing_identity,
        sizeof(*timing_identity));
    (void)memcpy(
        projection_limits,
        &fixture.projection_limits,
        sizeof(*projection_limits));
    (void)memset(runtime_config, 0xA5, sizeof(*runtime_config));
    if (SafetyRuntimeProjectionCandidate_BuildConfig(
            session,
            timing_identity,
            projection_limits,
            runtime_config) !=
        SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_OK) {
        return 1U;
    }
    if ((memcmp(session, &fixture.session, sizeof(*session)) != 0) ||
        (memcmp(
             timing_identity,
             &fixture.timing_identity,
             sizeof(*timing_identity)) != 0) ||
        (memcmp(
             projection_limits,
             &fixture.projection_limits,
             sizeof(*projection_limits)) != 0) ||
        (memcmp(
             runtime_config,
             &fixture.runtime_config,
             sizeof(*runtime_config)) != 0)) {
        return 1U;
    }
    return 0U;
}

/* 执行 BuildSampleForContext 的一个有向零间隙紧邻布局并验证正常投影。 */
static uint32_t TestSafetyInterfacePipeline_RunAdjacentSampleCase(
    TestPipelineSampleAliasPair pair,
    TestPipelineAdjacentDirection direction)
{
    TestSafetyInterfacePipelineFixture fixture;
    TestPipelineSampleTightContext context;
    SafetyInputAssembly assembly;
    SafetyInputSnapshot input_snapshot;
    SafetyPositionCoordinateCandidateValue position_value;
    SafetyRuntimeSample expected_sample;
    SafetyInputSnapshot *source_input;
    SafetyFixedFrequencyInputProjectionContext *expected_context;
    SafetyPositionCoordinateCandidate *position_contract;
    SafetyPositionCoordinateCandidateValue *position;
    SafetyRuntimeSample *runtime_sample;

    if (!TestSafetyInterfacePipeline_MakeFixture(&fixture, SAFETY_AO_PARTICIPATION_ENABLED)) {
        return 1U;
    }
    assembly = TestSafetyInterfacePipeline_MakeAssembly(
        &fixture,
        41U,
        fixture.runtime_config.fixed_frequency.target_frequency_hz_x1000,
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED,
        0U,
        UINT64_C(1002),
        false);
    if (TestSafetyInterfacePipeline_BuildBoundInput(
            &fixture,
            &assembly,
            &input_snapshot,
            &position_value) != 0U) {
        return 1U;
    }
    if (SafetyRuntimeProjectionCandidate_BuildSampleForContext(
            &input_snapshot,
            &fixture.input_context,
            &fixture.position_contract,
            &position_value,
            TEST_PIPELINE_POSITION_UNIT,
            UINT64_C(1002),
            &expected_sample) !=
        SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_OK) {
        return 1U;
    }

    (void)memset(&context, 0xA5, sizeof(context));
    source_input = &context.input_snapshot;
    expected_context = &context.input_context;
    position_contract = &context.position_contract;
    position = &context.position_value;
    runtime_sample = &context.runtime_sample;

    switch (pair) {
        case TEST_PIPELINE_SAMPLE_ALIAS_INPUT_CONTEXT:
            if (direction == TEST_PIPELINE_ADJACENT_FIRST_THEN_SECOND) {
                source_input = &context.tight_arena.input_context.first;
                expected_context = &context.tight_arena.input_context.second;
            } else {
                expected_context = &context.tight_arena.context_input.first;
                source_input = &context.tight_arena.context_input.second;
            }
            break;

        case TEST_PIPELINE_SAMPLE_ALIAS_INPUT_CONTRACT:
            if (direction == TEST_PIPELINE_ADJACENT_FIRST_THEN_SECOND) {
                source_input = &context.tight_arena.input_contract.first;
                position_contract = &context.tight_arena.input_contract.second;
            } else {
                position_contract = &context.tight_arena.contract_input.first;
                source_input = &context.tight_arena.contract_input.second;
            }
            break;

        case TEST_PIPELINE_SAMPLE_ALIAS_INPUT_VALUE:
            if (direction == TEST_PIPELINE_ADJACENT_FIRST_THEN_SECOND) {
                source_input = &context.tight_arena.input_value.first;
                position = &context.tight_arena.input_value.second;
            } else {
                position = &context.tight_arena.value_input.first;
                source_input = &context.tight_arena.value_input.second;
            }
            break;

        case TEST_PIPELINE_SAMPLE_ALIAS_INPUT_OUTPUT:
            if (direction == TEST_PIPELINE_ADJACENT_FIRST_THEN_SECOND) {
                source_input = &context.tight_arena.input_sample.first;
                runtime_sample = &context.tight_arena.input_sample.second;
            } else {
                runtime_sample = &context.tight_arena.sample_input.first;
                source_input = &context.tight_arena.sample_input.second;
            }
            break;

        case TEST_PIPELINE_SAMPLE_ALIAS_CONTEXT_CONTRACT:
            if (direction == TEST_PIPELINE_ADJACENT_FIRST_THEN_SECOND) {
                expected_context = &context.tight_arena.context_contract.first;
                position_contract = &context.tight_arena.context_contract.second;
            } else {
                position_contract = &context.tight_arena.contract_context.first;
                expected_context = &context.tight_arena.contract_context.second;
            }
            break;

        case TEST_PIPELINE_SAMPLE_ALIAS_CONTEXT_VALUE:
            if (direction == TEST_PIPELINE_ADJACENT_FIRST_THEN_SECOND) {
                expected_context = &context.tight_arena.context_value.first;
                position = &context.tight_arena.context_value.second;
            } else {
                position = &context.tight_arena.value_context.first;
                expected_context = &context.tight_arena.value_context.second;
            }
            break;

        case TEST_PIPELINE_SAMPLE_ALIAS_CONTEXT_OUTPUT:
            if (direction == TEST_PIPELINE_ADJACENT_FIRST_THEN_SECOND) {
                expected_context = &context.tight_arena.context_sample.first;
                runtime_sample = &context.tight_arena.context_sample.second;
            } else {
                runtime_sample = &context.tight_arena.sample_context.first;
                expected_context = &context.tight_arena.sample_context.second;
            }
            break;

        case TEST_PIPELINE_SAMPLE_ALIAS_CONTRACT_VALUE:
            if (direction == TEST_PIPELINE_ADJACENT_FIRST_THEN_SECOND) {
                position_contract = &context.tight_arena.contract_value.first;
                position = &context.tight_arena.contract_value.second;
            } else {
                position = &context.tight_arena.value_contract.first;
                position_contract = &context.tight_arena.value_contract.second;
            }
            break;

        case TEST_PIPELINE_SAMPLE_ALIAS_CONTRACT_OUTPUT:
            if (direction == TEST_PIPELINE_ADJACENT_FIRST_THEN_SECOND) {
                position_contract = &context.tight_arena.contract_sample.first;
                runtime_sample = &context.tight_arena.contract_sample.second;
            } else {
                runtime_sample = &context.tight_arena.sample_contract.first;
                position_contract = &context.tight_arena.sample_contract.second;
            }
            break;

        case TEST_PIPELINE_SAMPLE_ALIAS_VALUE_OUTPUT:
            if (direction == TEST_PIPELINE_ADJACENT_FIRST_THEN_SECOND) {
                position = &context.tight_arena.value_sample.first;
                runtime_sample = &context.tight_arena.value_sample.second;
            } else {
                runtime_sample = &context.tight_arena.sample_value.first;
                position = &context.tight_arena.sample_value.second;
            }
            break;

        default:
            return 1U;
    }

    (void)memcpy(source_input, &input_snapshot, sizeof(*source_input));
    (void)memcpy(
        expected_context,
        &fixture.input_context,
        sizeof(*expected_context));
    (void)memcpy(
        position_contract,
        &fixture.position_contract,
        sizeof(*position_contract));
    (void)memcpy(position, &position_value, sizeof(*position));
    (void)memset(runtime_sample, 0xA5, sizeof(*runtime_sample));
    if (SafetyRuntimeProjectionCandidate_BuildSampleForContext(
            source_input,
            expected_context,
            position_contract,
            position,
            TEST_PIPELINE_POSITION_UNIT,
            UINT64_C(1002),
            runtime_sample) !=
        SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_OK) {
        return 1U;
    }
    if ((memcmp(source_input, &input_snapshot, sizeof(*source_input)) != 0) ||
        (memcmp(
             expected_context,
             &fixture.input_context,
             sizeof(*expected_context)) != 0) ||
        (memcmp(
             position_contract,
             &fixture.position_contract,
             sizeof(*position_contract)) != 0) ||
        (memcmp(position, &position_value, sizeof(*position)) != 0) ||
        (!TestSafetyInterfacePipeline_RuntimeSamplesEqual(
            runtime_sample,
            &expected_sample))) {
        return 1U;
    }
    return 0U;
}

#define TEST_PIPELINE_REJECTED_CASES(pair_)                              \
    {pair_, TEST_PIPELINE_ALIAS_EXACT},                                  \
        {pair_, TEST_PIPELINE_ALIAS_SECOND_STARTS_INSIDE_FIRST},         \
        {pair_, TEST_PIPELINE_ALIAS_FIRST_STARTS_INSIDE_SECOND}

#define TEST_PIPELINE_ADJACENT_CASES(pair_)                              \
    {pair_, TEST_PIPELINE_ADJACENT_FIRST_THEN_SECOND},                   \
        {pair_, TEST_PIPELINE_ADJACENT_SECOND_THEN_FIRST}

/* 六个无序对象对各覆盖三种禁止布局和两种允许紧邻布局。 */
static const TestPipelineConfigAliasCase
    TestSafetyInterfacePipeline_ConfigRejectedCases[] = {
        TEST_PIPELINE_REJECTED_CASES(
            TEST_PIPELINE_CONFIG_ALIAS_SESSION_TIMING),
        TEST_PIPELINE_REJECTED_CASES(
            TEST_PIPELINE_CONFIG_ALIAS_SESSION_LIMITS),
        TEST_PIPELINE_REJECTED_CASES(
            TEST_PIPELINE_CONFIG_ALIAS_SESSION_OUTPUT),
        TEST_PIPELINE_REJECTED_CASES(
            TEST_PIPELINE_CONFIG_ALIAS_TIMING_LIMITS),
        TEST_PIPELINE_REJECTED_CASES(
            TEST_PIPELINE_CONFIG_ALIAS_TIMING_OUTPUT),
        TEST_PIPELINE_REJECTED_CASES(
            TEST_PIPELINE_CONFIG_ALIAS_LIMITS_OUTPUT)};

static const TestPipelineConfigAdjacentCase
    TestSafetyInterfacePipeline_ConfigAdjacentCases[] = {
        TEST_PIPELINE_ADJACENT_CASES(
            TEST_PIPELINE_CONFIG_ALIAS_SESSION_TIMING),
        TEST_PIPELINE_ADJACENT_CASES(
            TEST_PIPELINE_CONFIG_ALIAS_SESSION_LIMITS),
        TEST_PIPELINE_ADJACENT_CASES(
            TEST_PIPELINE_CONFIG_ALIAS_SESSION_OUTPUT),
        TEST_PIPELINE_ADJACENT_CASES(
            TEST_PIPELINE_CONFIG_ALIAS_TIMING_LIMITS),
        TEST_PIPELINE_ADJACENT_CASES(
            TEST_PIPELINE_CONFIG_ALIAS_TIMING_OUTPUT),
        TEST_PIPELINE_ADJACENT_CASES(
            TEST_PIPELINE_CONFIG_ALIAS_LIMITS_OUTPUT)};

/* 十个无序对象对各覆盖三种禁止布局和两种允许紧邻布局。 */
static const TestPipelineSampleAliasCase
    TestSafetyInterfacePipeline_SampleRejectedCases[] = {
        TEST_PIPELINE_REJECTED_CASES(
            TEST_PIPELINE_SAMPLE_ALIAS_INPUT_CONTEXT),
        TEST_PIPELINE_REJECTED_CASES(
            TEST_PIPELINE_SAMPLE_ALIAS_INPUT_CONTRACT),
        TEST_PIPELINE_REJECTED_CASES(
            TEST_PIPELINE_SAMPLE_ALIAS_INPUT_VALUE),
        TEST_PIPELINE_REJECTED_CASES(
            TEST_PIPELINE_SAMPLE_ALIAS_INPUT_OUTPUT),
        TEST_PIPELINE_REJECTED_CASES(
            TEST_PIPELINE_SAMPLE_ALIAS_CONTEXT_CONTRACT),
        TEST_PIPELINE_REJECTED_CASES(
            TEST_PIPELINE_SAMPLE_ALIAS_CONTEXT_VALUE),
        TEST_PIPELINE_REJECTED_CASES(
            TEST_PIPELINE_SAMPLE_ALIAS_CONTEXT_OUTPUT),
        TEST_PIPELINE_REJECTED_CASES(
            TEST_PIPELINE_SAMPLE_ALIAS_CONTRACT_VALUE),
        TEST_PIPELINE_REJECTED_CASES(
            TEST_PIPELINE_SAMPLE_ALIAS_CONTRACT_OUTPUT),
        TEST_PIPELINE_REJECTED_CASES(
            TEST_PIPELINE_SAMPLE_ALIAS_VALUE_OUTPUT)};

static const TestPipelineSampleAdjacentCase
    TestSafetyInterfacePipeline_SampleAdjacentCases[] = {
        TEST_PIPELINE_ADJACENT_CASES(
            TEST_PIPELINE_SAMPLE_ALIAS_INPUT_CONTEXT),
        TEST_PIPELINE_ADJACENT_CASES(
            TEST_PIPELINE_SAMPLE_ALIAS_INPUT_CONTRACT),
        TEST_PIPELINE_ADJACENT_CASES(
            TEST_PIPELINE_SAMPLE_ALIAS_INPUT_VALUE),
        TEST_PIPELINE_ADJACENT_CASES(
            TEST_PIPELINE_SAMPLE_ALIAS_INPUT_OUTPUT),
        TEST_PIPELINE_ADJACENT_CASES(
            TEST_PIPELINE_SAMPLE_ALIAS_CONTEXT_CONTRACT),
        TEST_PIPELINE_ADJACENT_CASES(
            TEST_PIPELINE_SAMPLE_ALIAS_CONTEXT_VALUE),
        TEST_PIPELINE_ADJACENT_CASES(
            TEST_PIPELINE_SAMPLE_ALIAS_CONTEXT_OUTPUT),
        TEST_PIPELINE_ADJACENT_CASES(
            TEST_PIPELINE_SAMPLE_ALIAS_CONTRACT_VALUE),
        TEST_PIPELINE_ADJACENT_CASES(
            TEST_PIPELINE_SAMPLE_ALIAS_CONTRACT_OUTPUT),
        TEST_PIPELINE_ADJACENT_CASES(
            TEST_PIPELINE_SAMPLE_ALIAS_VALUE_OUTPUT)};

#undef TEST_PIPELINE_REJECTED_CASES
#undef TEST_PIPELINE_ADJACENT_CASES

_Static_assert(
    (sizeof(TestSafetyInterfacePipeline_ConfigRejectedCases) /
     sizeof(TestSafetyInterfacePipeline_ConfigRejectedCases[0])) ==
        TEST_PIPELINE_CONFIG_REJECTED_CASE_COUNT,
    "config rejected-case count must remain eighteen");
_Static_assert(
    (sizeof(TestSafetyInterfacePipeline_ConfigAdjacentCases) /
     sizeof(TestSafetyInterfacePipeline_ConfigAdjacentCases[0])) ==
        TEST_PIPELINE_CONFIG_ADJACENT_CASE_COUNT,
    "config adjacent-case count must remain twelve");
_Static_assert(
    (sizeof(TestSafetyInterfacePipeline_SampleRejectedCases) /
     sizeof(TestSafetyInterfacePipeline_SampleRejectedCases[0])) ==
        TEST_PIPELINE_SAMPLE_REJECTED_CASE_COUNT,
    "sample rejected-case count must remain thirty");
_Static_assert(
    (sizeof(TestSafetyInterfacePipeline_SampleAdjacentCases) /
     sizeof(TestSafetyInterfacePipeline_SampleAdjacentCases[0])) ==
        TEST_PIPELINE_SAMPLE_ADJACENT_CASE_COUNT,
    "sample adjacent-case count must remain twenty");

/* 验证 BuildConfig 全部单 pair 禁止布局及其两侧紧邻边界。 */
static uint32_t TestSafetyInterfacePipeline_ConfigAliasCoverage(void)
{
    size_t case_index;
    uint32_t rejected_layout_mask = 0U;
    uint32_t adjacent_layout_mask = 0U;
    uint32_t case_bit;

    for (case_index = 0U;
         case_index <
         (sizeof(TestSafetyInterfacePipeline_ConfigRejectedCases) /
          sizeof(TestSafetyInterfacePipeline_ConfigRejectedCases[0]));
         case_index++) {
        const TestPipelineConfigAliasCase *test_case =
            &TestSafetyInterfacePipeline_ConfigRejectedCases[case_index];

        TEST_CHECK((uint32_t)test_case->pair <
                   TEST_PIPELINE_CONFIG_ALIAS_PAIR_COUNT);
        TEST_CHECK((uint32_t)test_case->layout <
                   TEST_PIPELINE_ALIAS_LAYOUT_COUNT);
        case_bit = UINT32_C(1) <<
            (((uint32_t)test_case->pair *
              TEST_PIPELINE_ALIAS_LAYOUT_COUNT) +
             (uint32_t)test_case->layout);
        TEST_CHECK((rejected_layout_mask & case_bit) == 0U);
        rejected_layout_mask |= case_bit;
        TEST_CHECK(TestSafetyInterfacePipeline_RunRejectedConfigAliasCase(
                       test_case->pair,
                       test_case->layout) == 0U);
    }
    TEST_CHECK(rejected_layout_mask ==
               TEST_PIPELINE_CONFIG_REJECTED_LAYOUT_MASK);

    for (case_index = 0U;
         case_index <
         (sizeof(TestSafetyInterfacePipeline_ConfigAdjacentCases) /
          sizeof(TestSafetyInterfacePipeline_ConfigAdjacentCases[0]));
         case_index++) {
        const TestPipelineConfigAdjacentCase *test_case =
            &TestSafetyInterfacePipeline_ConfigAdjacentCases[case_index];

        TEST_CHECK((uint32_t)test_case->pair <
                   TEST_PIPELINE_CONFIG_ALIAS_PAIR_COUNT);
        TEST_CHECK((uint32_t)test_case->direction <
                   TEST_PIPELINE_ADJACENT_DIRECTION_COUNT);
        case_bit = UINT32_C(1) <<
            (((uint32_t)test_case->pair *
              TEST_PIPELINE_ADJACENT_DIRECTION_COUNT) +
             (uint32_t)test_case->direction);
        TEST_CHECK((adjacent_layout_mask & case_bit) == 0U);
        adjacent_layout_mask |= case_bit;
        TEST_CHECK(TestSafetyInterfacePipeline_RunAdjacentConfigCase(
                       test_case->pair,
                       test_case->direction) == 0U);
    }
    TEST_CHECK(adjacent_layout_mask ==
               TEST_PIPELINE_CONFIG_ADJACENT_LAYOUT_MASK);
    return 0U;
}

/* 验证 BuildSampleForContext 全部单 pair 禁止布局及两侧紧邻边界。 */
static uint32_t TestSafetyInterfacePipeline_SampleAliasCoverage(void)
{
    size_t case_index;
    uint32_t rejected_layout_mask = 0U;
    uint32_t adjacent_layout_mask = 0U;
    uint32_t case_bit;

    for (case_index = 0U;
         case_index <
         (sizeof(TestSafetyInterfacePipeline_SampleRejectedCases) /
          sizeof(TestSafetyInterfacePipeline_SampleRejectedCases[0]));
         case_index++) {
        const TestPipelineSampleAliasCase *test_case =
            &TestSafetyInterfacePipeline_SampleRejectedCases[case_index];

        TEST_CHECK((uint32_t)test_case->pair <
                   TEST_PIPELINE_SAMPLE_ALIAS_PAIR_COUNT);
        TEST_CHECK((uint32_t)test_case->layout <
                   TEST_PIPELINE_ALIAS_LAYOUT_COUNT);
        case_bit = UINT32_C(1) <<
            (((uint32_t)test_case->pair *
              TEST_PIPELINE_ALIAS_LAYOUT_COUNT) +
             (uint32_t)test_case->layout);
        TEST_CHECK((rejected_layout_mask & case_bit) == 0U);
        rejected_layout_mask |= case_bit;
        TEST_CHECK(TestSafetyInterfacePipeline_RunRejectedSampleAliasCase(
                       test_case->pair,
                       test_case->layout) == 0U);
    }
    TEST_CHECK(rejected_layout_mask ==
               TEST_PIPELINE_SAMPLE_REJECTED_LAYOUT_MASK);

    for (case_index = 0U;
         case_index <
         (sizeof(TestSafetyInterfacePipeline_SampleAdjacentCases) /
          sizeof(TestSafetyInterfacePipeline_SampleAdjacentCases[0]));
         case_index++) {
        const TestPipelineSampleAdjacentCase *test_case =
            &TestSafetyInterfacePipeline_SampleAdjacentCases[case_index];

        TEST_CHECK((uint32_t)test_case->pair <
                   TEST_PIPELINE_SAMPLE_ALIAS_PAIR_COUNT);
        TEST_CHECK((uint32_t)test_case->direction <
                   TEST_PIPELINE_ADJACENT_DIRECTION_COUNT);
        case_bit = UINT32_C(1) <<
            (((uint32_t)test_case->pair *
              TEST_PIPELINE_ADJACENT_DIRECTION_COUNT) +
             (uint32_t)test_case->direction);
        TEST_CHECK((adjacent_layout_mask & case_bit) == 0U);
        adjacent_layout_mask |= case_bit;
        TEST_CHECK(TestSafetyInterfacePipeline_RunAdjacentSampleCase(
                       test_case->pair,
                       test_case->direction) == 0U);
    }
    TEST_CHECK(adjacent_layout_mask ==
               TEST_PIPELINE_SAMPLE_ADJACENT_LAYOUT_MASK);
    return 0U;
}

/* 聚合两个公开投影入口的动态别名与紧邻边界覆盖。 */
static uint32_t TestSafetyInterfacePipeline_OverlapGate(void)
{
    TEST_CHECK(TestSafetyInterfacePipeline_ConfigAliasCoverage() == 0U);
    TEST_CHECK(TestSafetyInterfacePipeline_SampleAliasCoverage() == 0U);
    return 0U;
}

/* 验证投影使用消费时刻重算年龄，而不是沿用组装时冻结的零年龄。 */
static uint32_t TestSafetyInterfacePipeline_ProjectionAgeRecalculation(void)
{
    TestSafetyInterfacePipelineFixture fixture;
    SafetyInputAssembly assembly;
    SafetyInputSnapshot snapshot;
    SafetyPositionCoordinateCandidateValue position;
    SafetyRuntimeSample output;

    TEST_CHECK(TestSafetyInterfacePipeline_MakeFixture(&fixture, SAFETY_AO_PARTICIPATION_ENABLED));
    assembly = TestSafetyInterfacePipeline_MakeAssembly(
        &fixture,
        46U,
        fixture.runtime_config.fixed_frequency.target_frequency_hz_x1000,
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED,
        0U,
        UINT64_C(1200),
        false);
    TEST_CHECK(TestSafetyInterfacePipeline_BuildBoundInput(
                   &fixture,
                   &assembly,
                   &snapshot,
                   &position) == 0U);
    TEST_CHECK(snapshot.sensor_data_age_ms == 0U);
    TEST_CHECK(SafetyRuntimeProjectionCandidate_BuildSampleForContext(
                   &snapshot,
                   &fixture.input_context,
                   &fixture.position_contract,
                   &position,
                   TEST_PIPELINE_POSITION_UNIT,
                   UINT64_C(1250),
                   &output) ==
               SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_OK);
    TEST_CHECK(output.data_age_ms == 50U);
    TEST_CHECK(output.quality_ok == 1U);
    return 0U;
}

/* 验证错误上下文、位置交叉配对、排队过期和 post-stop 截止点均失败清零。 */
static uint32_t TestSafetyInterfacePipeline_ProjectionFailures(void)
{
    TestSafetyInterfacePipelineFixture fixture;
    SafetyInputAssembly assembly_44;
    SafetyInputAssembly assembly_45;
    SafetyInputSnapshot snapshot_44;
    SafetyInputSnapshot snapshot_45;
    SafetyPositionCoordinateCandidateValue position_44;
    SafetyPositionCoordinateCandidateValue position_45;
    SafetyFixedFrequencyInputProjectionContext wrong_context;
    SafetyRuntimeSample output;

    TEST_CHECK(TestSafetyInterfacePipeline_MakeFixture(&fixture, SAFETY_AO_PARTICIPATION_ENABLED));
    assembly_44 = TestSafetyInterfacePipeline_MakeAssembly(
        &fixture,
        44U,
        fixture.runtime_config.fixed_frequency.target_frequency_hz_x1000,
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED,
        0U,
        UINT64_C(1009),
        true);
    assembly_45 = TestSafetyInterfacePipeline_MakeAssembly(
        &fixture,
        45U,
        fixture.runtime_config.fixed_frequency.target_frequency_hz_x1000,
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED,
        0U,
        UINT64_C(1010),
        true);
    TEST_CHECK(TestSafetyInterfacePipeline_BuildBoundInput(
                   &fixture,
                   &assembly_44,
                   &snapshot_44,
                   &position_44) == 0U);
    TEST_CHECK(TestSafetyInterfacePipeline_BuildBoundInput(
                   &fixture,
                   &assembly_45,
                   &snapshot_45,
                   &position_45) == 0U);

    wrong_context = fixture.input_context;
    wrong_context.config_crc32c ^= 1U;
    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyRuntimeProjectionCandidate_BuildSampleForContext(
                   &snapshot_45,
                   &wrong_context,
                   &fixture.position_contract,
                   &position_45,
                   TEST_PIPELINE_POSITION_UNIT,
                   UINT64_C(1010),
                   &output) ==
               SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_CONTEXT_MISMATCH);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(&output, sizeof(output)));

    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyRuntimeProjectionCandidate_BuildSampleForContext(
                   &snapshot_45,
                   &fixture.input_context,
                   &fixture.position_contract,
                   &position_44,
                   TEST_PIPELINE_POSITION_UNIT,
                   UINT64_C(1010),
                   &output) ==
               SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_POSITION_INVALID);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(&output, sizeof(output)));

    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyRuntimeProjectionCandidate_BuildSampleForContext(
                   &snapshot_45,
                   &fixture.input_context,
                   &fixture.position_contract,
                   &position_45,
                   TEST_PIPELINE_POSITION_UNIT,
                   TEST_PIPELINE_POST_STOP_DEADLINE_MS,
                   &output) ==
               SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_TIME_INVALID);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(&output, sizeof(output)));

    assembly_44 = TestSafetyInterfacePipeline_MakeAssembly(
        &fixture,
        41U,
        fixture.runtime_config.fixed_frequency.target_frequency_hz_x1000,
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED,
        0U,
        UINT64_C(1002),
        false);
    TEST_CHECK(TestSafetyInterfacePipeline_BuildBoundInput(
                   &fixture,
                   &assembly_44,
                   &snapshot_44,
                   &position_44) == 0U);
    (void)memset(&output, 0xA5, sizeof(output));
    TEST_CHECK(SafetyRuntimeProjectionCandidate_BuildSampleForContext(
                   &snapshot_44,
                   &fixture.input_context,
                   &fixture.position_contract,
                   &position_44,
                   TEST_PIPELINE_POSITION_UNIT,
                   UINT64_C(1103),
                   &output) ==
               SAFETY_RUNTIME_PROJECTION_CANDIDATE_RESULT_TIME_INVALID);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(&output, sizeof(output)));
    return 0U;
}

/* 验证 post-stop 等号边界在复合输入形成前即被拒绝。 */
static uint32_t TestSafetyInterfacePipeline_PostStopBoundary(void)
{
    TestSafetyInterfacePipelineFixture fixture;
    SafetyInputAssembly assembly;
    SafetyInputSnapshot snapshot;

    TEST_CHECK(TestSafetyInterfacePipeline_MakeFixture(&fixture, SAFETY_AO_PARTICIPATION_ENABLED));
    assembly = TestSafetyInterfacePipeline_MakeAssembly(
        &fixture,
        TEST_PIPELINE_POST_STOP_COUNTER,
        fixture.runtime_config.fixed_frequency.target_frequency_hz_x1000,
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED,
        0U,
        TEST_PIPELINE_STOP_TIME_MS,
        true);
    TEST_CHECK(SafetyInputSnapshot_Build(&assembly, &snapshot) ==
               SAFETY_INPUT_SNAPSHOT_RESULT_POST_STOP_REJECTED);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(
        &snapshot,
        sizeof(snapshot)));
    return 0U;
}

/* 验证 ingress 保留失败域、清零独立输出并在别名拒绝时保持对象。 */
static uint32_t TestSafetyInterfacePipeline_IngressFailures(void)
{
    TestSafetyInterfacePipelineFixture fixture;
    TestSafetyInterfacePipelineFaultHandoffSink fault_handoff_sink = {0};
    SafetyRuntimeOwnerCandidateState owner_state;
    SafetyRuntimeOwnerCandidateAdvance start_advance;
    SafetyRuntimeIngressCandidateSampleAdvance sample_advance;
    SafetyRuntimeFaultHandoffCandidateDecision handoff_decision;
    SafetyRuntimeIngressCandidateResult ingress_result;
    SafetyResolvedTimingIdentityCandidate wrong_identity;
    SafetyRuntimeOwnerCandidateContext wrong_owner_context;
    SafetyInputAssembly assembly;
    SafetyInputSnapshot snapshot;
    SafetyPositionCoordinateCandidateValue position;
    TestPipelineIngressAliasArena start_alias;
    TestPipelineIngressAliasArena start_alias_before;
    TestPipelineIngressAliasArena sample_alias;
    TestPipelineIngressAliasArena sample_alias_before;

    TEST_CHECK(TestSafetyInterfacePipeline_MakeFixture(&fixture, SAFETY_AO_PARTICIPATION_ENABLED));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(
                   &fixture.owner_context,
                   &owner_state) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);

    wrong_identity = fixture.timing_identity;
    wrong_identity.config_crc32c ^= 1U;
    (void)memset(&start_advance, 0xA5, sizeof(start_advance));
    TEST_CHECK(SafetyRuntimeIngressCandidate_AdvanceStart(
                   &fixture.owner_context,
                   owner_state.binding.runtime_generation,
                   &owner_state,
                   &fixture.session,
                   &wrong_identity,
                   &fixture.projection_limits,
                   UINT64_C(1000),
                   &start_advance) ==
               SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_PROJECTION_SESSION_CONFIG_INVALID);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(
        &start_advance,
        sizeof(start_advance)));

    (void)memset(&start_advance, 0xA5, sizeof(start_advance));
    TEST_CHECK(SafetyRuntimeIngressCandidate_AdvanceStart(
                   &fixture.owner_context,
                   owner_state.binding.runtime_generation + UINT64_C(1),
                   &owner_state,
                   &fixture.session,
                   &fixture.timing_identity,
                   &fixture.projection_limits,
                   UINT64_C(1000),
                   &start_advance) ==
               SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_OWNER_GENERATION_MISMATCH);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(
        &start_advance,
        sizeof(start_advance)));

    (void)memset(&start_advance, 0xA5, sizeof(start_advance));
    TEST_CHECK(SafetyRuntimeIngressCandidate_AdvanceStart(
                   &fixture.owner_context,
                   owner_state.binding.runtime_generation,
                   &owner_state,
                   &fixture.session,
                   &fixture.timing_identity,
                   NULL,
                   UINT64_C(1000),
                   &start_advance) ==
               SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(
        &start_advance,
        sizeof(start_advance)));

    (void)memset(&start_alias, 0x5A, sizeof(start_alias));
    start_alias.state = owner_state;
    start_alias_before = start_alias;
    TEST_CHECK(SafetyRuntimeIngressCandidate_AdvanceStart(
                   &fixture.owner_context,
                   owner_state.binding.runtime_generation,
                   &start_alias.state,
                   &fixture.session,
                   &fixture.timing_identity,
                   &fixture.projection_limits,
                   UINT64_C(1000),
                   &start_alias.start_advance) ==
               SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(
                   &start_alias,
                   &start_alias_before,
                   sizeof(start_alias)) == 0);

    assembly = TestSafetyInterfacePipeline_MakeAssembly(
        &fixture,
        41U,
        fixture.runtime_config.fixed_frequency.target_frequency_hz_x1000,
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED,
        0U,
        UINT64_C(1000),
        false);
    TEST_CHECK(TestSafetyInterfacePipeline_BuildBoundInput(
                   &fixture,
                   &assembly,
                   &snapshot,
                   &position) == 0U);

    (void)memset(&sample_advance, 0xA5, sizeof(sample_advance));
    TEST_CHECK(SafetyRuntimeIngressCandidate_AdvanceSample(
                   &fixture.owner_context,
                   owner_state.binding.runtime_generation,
                   &owner_state,
                   &snapshot,
                   &fixture.input_context,
                   &fixture.position_contract,
                   &position,
                   TEST_PIPELINE_POSITION_UNIT + 1U,
                   UINT64_C(1000),
                   &sample_advance) ==
               SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_PROJECTION_POSITION_INVALID);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(
        &sample_advance,
        sizeof(sample_advance)));

    wrong_owner_context = fixture.owner_context;
    wrong_owner_context.boot_incarnation_id += UINT64_C(1);
    (void)memset(&sample_advance, 0xA5, sizeof(sample_advance));
    TEST_CHECK(SafetyRuntimeIngressCandidate_AdvanceSample(
                   &wrong_owner_context,
                   owner_state.binding.runtime_generation,
                   &owner_state,
                   &snapshot,
                   &fixture.input_context,
                   &fixture.position_contract,
                   &position,
                   TEST_PIPELINE_POSITION_UNIT,
                   UINT64_C(1000),
                   &sample_advance) ==
               SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_CONTEXT_MISMATCH);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(
        &sample_advance,
        sizeof(sample_advance)));

    (void)memset(&sample_alias, 0x5A, sizeof(sample_alias));
    sample_alias.state = owner_state;
    sample_alias_before = sample_alias;
    TEST_CHECK(SafetyRuntimeIngressCandidate_AdvanceSample(
                   &fixture.owner_context,
                   owner_state.binding.runtime_generation,
                   &sample_alias.state,
                   &snapshot,
                   &fixture.input_context,
                   &fixture.position_contract,
                   &position,
                   TEST_PIPELINE_POSITION_UNIT,
                   UINT64_C(1000),
                   &sample_alias.sample_advance) ==
               SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(memcmp(
                   &sample_alias,
                   &sample_alias_before,
                   sizeof(sample_alias)) == 0);

    (void)memset(&sample_advance, 0xA5, sizeof(sample_advance));
    ingress_result = SafetyRuntimeIngressCandidate_AdvanceSample(
        &fixture.owner_context,
        owner_state.binding.runtime_generation,
        &owner_state,
        &snapshot,
        &fixture.input_context,
        &fixture.position_contract,
        &position,
        TEST_PIPELINE_POSITION_UNIT,
        UINT64_C(1000),
        &sample_advance);
    handoff_decision = SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(
        (uint32_t)ingress_result);
    TestSafetyInterfacePipeline_ConsumeFaultHandoff(
        handoff_decision,
        &fault_handoff_sink);
    TEST_CHECK(ingress_result ==
               SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED);
    TEST_CHECK(handoff_decision.route ==
               (uint32_t)
                   SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_COMMITTED_FAULT_LOCKED);
    TEST_CHECK(fault_handoff_sink.call_count == 0U);
    TEST_CHECK(sample_advance.owner_advance.next_state.runtime.state ==
               SAFETY_RUNTIME_STATE_FAULT_LOCKED);
    TEST_CHECK(sample_advance.owner_advance.action.type ==
               SAFETY_RUNTIME_ACTION_TRIP);
    return 0U;
}

/* 沿真实方式 5 时序推进到 RESULT_PUBLISH 待决点，不消费发布票据。 */
static uint32_t TestSafetyInterfacePipeline_DriveToPendingResult(
    TestSafetyInterfacePipelinePendingResult *pending,
    SafetyAoParticipation ao_participation)
{
    SafetyRuntimeOwnerCandidateAdvance ingress_advance;
    SafetyRuntimeIngressCandidateSampleAdvance sample_advance;
    SafetyRuntimeFaultHandoffCandidateDecision handoff_decision;
    SafetyRuntimeIngressCandidateResult ingress_result;
    SafetyStableResultCandidateConsumption stable_consumption;
    SafetyStableResultCandidateResult stable_result;
    SafetyRuntimeAction action;
    SafetyRuntimeOwnerCandidateActionTicket ticket;
    SafetyRuntimeOwnerCandidateActionTicket issued_ticket;
    SafetyInputAssembly assembly;

    (void)memset(pending, 0, sizeof(*pending));
    TEST_CHECK(TestSafetyInterfacePipeline_MakeFixture(&pending->fixture, ao_participation));
    pending->fixture.input_context.consume_deadline_ms =
        TEST_PIPELINE_POST_STOP_DEADLINE_MS;
    TEST_CHECK(SafetyRuntimeOwnerCandidate_Init(
                   &pending->fixture.owner_context,
                   &pending->owner_state) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);

    ingress_result = SafetyRuntimeIngressCandidate_AdvanceStart(
        &pending->fixture.owner_context,
        pending->owner_state.binding.runtime_generation,
        &pending->owner_state,
        &pending->fixture.session,
        &pending->fixture.timing_identity,
        &pending->fixture.projection_limits,
        UINT64_C(1000),
        &ingress_advance);
    handoff_decision = SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(
        (uint32_t)ingress_result);
    TestSafetyInterfacePipeline_ConsumeFaultHandoff(
        handoff_decision,
        &pending->fault_handoff_sink);
    TEST_CHECK(ingress_result ==
               SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_OK);
    TEST_CHECK(handoff_decision.route ==
               (uint32_t)
                   SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_NORMAL);
    pending->owner_state = ingress_advance.next_state;
    action = ingress_advance.action;
    ticket = ingress_advance.action_ticket;
    TEST_CHECK(action.type == SAFETY_RUNTIME_ACTION_SENSOR_START);
    TEST_CHECK(action.action_id == 1U);
    pending->start_owner_state = pending->owner_state;
    pending->start_ticket = ticket;
    issued_ticket = ticket;
    TEST_CHECK(TestSafetyInterfacePipeline_CompleteAction(
                   &pending->fixture.owner_context,
                   &pending->owner_state,
                   &issued_ticket,
                   UINT64_C(1001),
                   &pending->fault_handoff_sink,
                   &action,
                   &ticket) == 0U);

    assembly = TestSafetyInterfacePipeline_MakeAssembly(
        &pending->fixture,
        41U,
        pending->fixture.runtime_config.fixed_frequency
                .target_frequency_hz_x1000 +
            pending->fixture.runtime_config.fixed_frequency
                .deadband_hz_x1000 +
            1U,
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED,
        0U,
        UINT64_C(1002),
        false);
    TEST_CHECK(TestSafetyInterfacePipeline_ProjectAndTick(
                   &pending->fixture,
                   &assembly,
                   &pending->owner_state,
                   &pending->fault_handoff_sink,
                   &action,
                   &ticket,
                   &pending->source_input,
                   &pending->position_value,
                   &sample_advance) == 0U);
    TEST_CHECK(sample_advance.observed_transition_valid == 1U);
    TEST_CHECK(action.type == SAFETY_RUNTIME_ACTION_MOTION_MOVE);
    pending->owner_state = sample_advance.owner_advance.next_state;
    issued_ticket = ticket;
    TEST_CHECK(TestSafetyInterfacePipeline_CompleteAction(
                   &pending->fixture.owner_context,
                   &pending->owner_state,
                   &issued_ticket,
                   UINT64_C(1004),
                   &pending->fault_handoff_sink,
                   &action,
                   &ticket) == 0U);

    assembly = TestSafetyInterfacePipeline_MakeAssembly(
        &pending->fixture,
        TEST_PIPELINE_POST_STOP_COUNTER,
        pending->fixture.runtime_config.fixed_frequency
            .target_frequency_hz_x1000,
        SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN,
        issued_ticket.speed_x100,
        UINT64_C(1005),
        false);
    TEST_CHECK(TestSafetyInterfacePipeline_ProjectAndTick(
                   &pending->fixture,
                   &assembly,
                   &pending->owner_state,
                   &pending->fault_handoff_sink,
                   &action,
                   &ticket,
                   &pending->source_input,
                   &pending->position_value,
                   &sample_advance) == 0U);
    TEST_CHECK(sample_advance.observed_transition_valid == 1U);
    TEST_CHECK(action.type == SAFETY_RUNTIME_ACTION_MOTION_STOP);
    pending->owner_state = sample_advance.owner_advance.next_state;
    issued_ticket = ticket;
    TEST_CHECK(TestSafetyInterfacePipeline_CompleteAction(
                   &pending->fixture.owner_context,
                   &pending->owner_state,
                   &issued_ticket,
                   TEST_PIPELINE_STOP_TIME_MS,
                   &pending->fault_handoff_sink,
                   &action,
                   &ticket) == 0U);

    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &pending->fixture.session.config_snapshot,
                   &pending->fixture.input_context,
                   1U,
                   pending->fixture.runtime_config
                       .maximum_sample_counter_delta,
                   &pending->owner_state.runtime.fixed_frequency_state,
                   &pending->stable_state) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);

    assembly = TestSafetyInterfacePipeline_MakeAssembly(
        &pending->fixture,
        43U,
        pending->fixture.runtime_config.fixed_frequency
            .target_frequency_hz_x1000,
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED,
        0U,
        UINT64_C(1008),
        true);
    TEST_CHECK(TestSafetyInterfacePipeline_ProjectAndTick(
                   &pending->fixture,
                   &assembly,
                   &pending->owner_state,
                   &pending->fault_handoff_sink,
                   &action,
                   &ticket,
                   &pending->source_input,
                   &pending->position_value,
                   &sample_advance) == 0U);
    TEST_CHECK(action.type == SAFETY_RUNTIME_ACTION_NONE);
    TEST_CHECK(sample_advance.observed_transition_valid == 1U);
    TEST_CHECK(sample_advance.observed_transition
                   .source_input_content_crc32c ==
               pending->source_input.content_crc32c);
    TEST_CHECK(sample_advance.observed_transition
                   .source_input_content_crc32c_inverse ==
               pending->source_input.content_crc32c_inverse);
    stable_result = SafetyStableResultCandidate_ConsumeTransition(
        &pending->fixture.session.config_snapshot,
        &pending->source_input,
        assembly.context.assembled_at_ms,
        &pending->stable_state,
        &sample_advance.observed_transition,
        &stable_consumption);
    TEST_CHECK(stable_result ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);
    pending->owner_state = sample_advance.owner_advance.next_state;
    pending->stable_state = stable_consumption.next_binding;

    assembly = TestSafetyInterfacePipeline_MakeAssembly(
        &pending->fixture,
        44U,
        pending->fixture.runtime_config.fixed_frequency
            .target_frequency_hz_x1000,
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED,
        0U,
        UINT64_C(1009),
        true);
    TEST_CHECK(TestSafetyInterfacePipeline_ProjectAndTick(
                   &pending->fixture,
                   &assembly,
                   &pending->owner_state,
                   &pending->fault_handoff_sink,
                   &action,
                   &ticket,
                   &pending->source_input,
                   &pending->position_value,
                   &sample_advance) == 0U);
    TEST_CHECK(action.type == SAFETY_RUNTIME_ACTION_NONE);
    TEST_CHECK(sample_advance.observed_transition_valid == 1U);
    TEST_CHECK(sample_advance.observed_transition
                   .source_input_content_crc32c ==
               pending->source_input.content_crc32c);
    TEST_CHECK(sample_advance.observed_transition
                   .source_input_content_crc32c_inverse ==
               pending->source_input.content_crc32c_inverse);
    stable_result = SafetyStableResultCandidate_ConsumeTransition(
        &pending->fixture.session.config_snapshot,
        &pending->source_input,
        assembly.context.assembled_at_ms,
        &pending->stable_state,
        &sample_advance.observed_transition,
        &stable_consumption);
    TEST_CHECK(stable_result ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);
    pending->owner_state = sample_advance.owner_advance.next_state;
    pending->stable_state = stable_consumption.next_binding;

    assembly = TestSafetyInterfacePipeline_MakeAssembly(
        &pending->fixture,
        45U,
        pending->fixture.runtime_config.fixed_frequency
            .target_frequency_hz_x1000,
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED,
        0U,
        UINT64_C(1010),
        true);
    TEST_CHECK(TestSafetyInterfacePipeline_ProjectAndTick(
                   &pending->fixture,
                   &assembly,
                   &pending->owner_state,
                   &pending->fault_handoff_sink,
                   &action,
                   &ticket,
                   &pending->source_input,
                   &pending->position_value,
                   &sample_advance) == 0U);
    TEST_CHECK(action.type == SAFETY_RUNTIME_ACTION_RESULT_PUBLISH);
    TEST_CHECK(sample_advance.observed_transition_valid == 1U);
    TEST_CHECK(sample_advance.observed_transition
                   .source_input_content_crc32c ==
               pending->source_input.content_crc32c);
    TEST_CHECK(sample_advance.observed_transition
                   .source_input_content_crc32c_inverse ==
               pending->source_input.content_crc32c_inverse);
    stable_result = SafetyStableResultCandidate_ConsumeTransition(
        &pending->fixture.session.config_snapshot,
        &pending->source_input,
        assembly.context.assembled_at_ms,
        &pending->stable_state,
        &sample_advance.observed_transition,
        &stable_consumption);
    TEST_CHECK(stable_result ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONTENT_READY);
    pending->owner_state = sample_advance.owner_advance.next_state;
    pending->stable_state = stable_consumption.next_binding;
    pending->stable_content = stable_consumption.content;
    TEST_CHECK(SafetyStableResultCandidate_ContentMatchesState(
        &pending->fixture.session.config_snapshot,
        &pending->stable_state,
        &pending->stable_content));
    TEST_CHECK(action.action_id == 4U);
    TEST_CHECK(action.frequency_hz_x1000 ==
               pending->fixture.runtime_config.fixed_frequency
                   .target_frequency_hz_x1000);
    TEST_CHECK(action.sample_counter == 45U);
    TEST_CHECK(action.position_01mm == TEST_PIPELINE_POSITION_01MM);
    TEST_CHECK(ticket.source_input_crc32c ==
               pending->source_input.content_crc32c);
    TEST_CHECK(ticket.position_value_crc32c ==
               pending->position_value.value_crc32c);
    TEST_CHECK(ticket.input_consume_deadline_ms ==
               pending->fixture.input_context.consume_deadline_ms);
    TEST_CHECK(pending->owner_state.runtime.state ==
               SAFETY_RUNTIME_STATE_SEARCHING);
    TEST_CHECK(pending->owner_state.runtime.result_published == 0U);
    TEST_CHECK(pending->fault_handoff_sink.call_count == 0U);
    pending->publish_action = action;
    pending->publish_ticket = ticket;
    return 0U;
}

/* 穷举六个候选结果域，并把每个非提交值恰好交给 fake sink 一次。 */
static uint32_t TestSafetyInterfacePipeline_FaultHandoffRouting(void)
{
    TestSafetyInterfacePipelineFaultHandoffSink sink = {0};
    SafetyRuntimeFaultHandoffCandidateDecision decision;
    uint32_t raw_result;

    for (raw_result = 0U;
         raw_result <=
         (uint32_t)
             SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR;
         raw_result++) {
        decision = SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(
            raw_result);
        if (raw_result ==
            (uint32_t)SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_OK) {
            TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                           decision,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_NORMAL,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_NONE,
                           raw_result,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_NONE,
                           0U,
                           &sink) == 0U);
        } else if (
            raw_result ==
            (uint32_t)
                SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED) {
            TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                           decision,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_COMMITTED_FAULT_LOCKED,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_NONE,
                           raw_result,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_NONE,
                           0U,
                           &sink) == 0U);
        } else {
            TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                           decision,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_INGRESS,
                           raw_result,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_DEFINED_NONCOMMITTED,
                           SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL,
                           &sink) == 0U);
        }
    }
    raw_result =
        (uint32_t)SAFETY_RUNTIME_INGRESS_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR +
        1U;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(raw_result);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                   decision,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_INGRESS,
                   raw_result,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_UNKNOWN,
                   SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL,
                   &sink) == 0U);
    decision = SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(UINT32_MAX);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                   decision,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_INGRESS,
                   UINT32_MAX,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_UNKNOWN,
                   SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL,
                   &sink) == 0U);
    TEST_CHECK(sink.call_count == 18U);

    for (raw_result = 0U;
         raw_result <=
         (uint32_t)SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_RUNTIME_ERROR;
         raw_result++) {
        decision = SafetyRuntimeFaultHandoffCandidate_RouteOwnerResult(raw_result);
        if (raw_result ==
            (uint32_t)SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK) {
            TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                           decision,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_NORMAL,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_NONE,
                           raw_result,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_NONE,
                           0U,
                           &sink) == 0U);
        } else if (
            raw_result ==
            (uint32_t)
                SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED) {
            TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                           decision,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_COMMITTED_FAULT_LOCKED,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_NONE,
                           raw_result,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_NONE,
                           0U,
                           &sink) == 0U);
        } else {
            TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                           decision,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_OWNER,
                           raw_result,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_DEFINED_NONCOMMITTED,
                           SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL,
                           &sink) == 0U);
        }
    }
    raw_result =
        (uint32_t)SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_RUNTIME_ERROR + 1U;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteOwnerResult(raw_result);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                   decision,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_OWNER,
                   raw_result,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_UNKNOWN,
                   SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL,
                   &sink) == 0U);
    decision = SafetyRuntimeFaultHandoffCandidate_RouteOwnerResult(UINT32_MAX);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                   decision,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_OWNER,
                   UINT32_MAX,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_UNKNOWN,
                   SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL,
                   &sink) == 0U);
    TEST_CHECK(sink.call_count == 27U);

    for (raw_result = 0U;
         raw_result <=
         (uint32_t)
             SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_FACT_INVALID;
         raw_result++) {
        decision =
            SafetyRuntimeFaultHandoffCandidate_RouteCompletionResult(raw_result);
        if (raw_result ==
            (uint32_t)
                SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK) {
            TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                           decision,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_NORMAL,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_NONE,
                           raw_result,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_NONE,
                           0U,
                           &sink) == 0U);
        } else {
            TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                           decision,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_COMPLETION,
                           raw_result,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_DEFINED_NONCOMMITTED,
                           SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL,
                           &sink) == 0U);
        }
    }
    raw_result =
        (uint32_t)
            SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_FACT_INVALID +
        1U;
    decision =
        SafetyRuntimeFaultHandoffCandidate_RouteCompletionResult(raw_result);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                   decision,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_COMPLETION,
                   raw_result,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_UNKNOWN,
                   SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL,
                   &sink) == 0U);
    decision = SafetyRuntimeFaultHandoffCandidate_RouteCompletionResult(
        UINT32_MAX);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                   decision,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_COMPLETION,
                   UINT32_MAX,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_UNKNOWN,
                   SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL,
                   &sink) == 0U);
    TEST_CHECK(sink.call_count == 35U);

    for (raw_result = 0U;
         raw_result <=
         (uint32_t)
             SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_BINDING_INVALID;
         raw_result++) {
        decision =
            SafetyRuntimeFaultHandoffCandidate_RouteResultBindingResult(
                raw_result);
        if (raw_result ==
            (uint32_t)
                SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PREPARED_OK) {
            TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                           decision,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_NORMAL,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_NONE,
                           raw_result,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_NONE,
                           0U,
                           &sink) == 0U);
        } else {
            TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                           decision,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_BINDING,
                           raw_result,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_DEFINED_NONCOMMITTED,
                           SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL,
                           &sink) == 0U);
        }
    }
    raw_result =
        (uint32_t)
            SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_BINDING_INVALID +
        1U;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteResultBindingResult(
        raw_result);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                   decision,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_BINDING,
                   raw_result,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_UNKNOWN,
                   SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL,
                   &sink) == 0U);
    decision = SafetyRuntimeFaultHandoffCandidate_RouteResultBindingResult(
        UINT32_MAX);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                   decision,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_BINDING,
                   UINT32_MAX,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_UNKNOWN,
                   SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL,
                   &sink) == 0U);
    TEST_CHECK(sink.call_count == 47U);

    for (raw_result = 0U;
         raw_result <=
         (uint32_t)
             SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR;
         raw_result++) {
        decision = SafetyRuntimeFaultHandoffCandidate_RouteResultPortResult(
            raw_result);
        if (raw_result ==
            (uint32_t)SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK) {
            TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                           decision,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_NORMAL,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_NONE,
                           raw_result,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_NONE,
                           0U,
                           &sink) == 0U);
        } else if (
            raw_result ==
            (uint32_t)
                SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED) {
            TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                           decision,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_COMMITTED_FAULT_LOCKED,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_NONE,
                           raw_result,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_NONE,
                           0U,
                           &sink) == 0U);
        } else {
            TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                           decision,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_PORT,
                           raw_result,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_DEFINED_NONCOMMITTED,
                           SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL,
                           &sink) == 0U);
        }
    }
    raw_result =
        (uint32_t)
            SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR +
        1U;
    decision = SafetyRuntimeFaultHandoffCandidate_RouteResultPortResult(
        raw_result);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                   decision,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_PORT,
                   raw_result,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_UNKNOWN,
                   SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL,
                   &sink) == 0U);
    decision = SafetyRuntimeFaultHandoffCandidate_RouteResultPortResult(
        UINT32_MAX);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                   decision,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_PORT,
                   UINT32_MAX,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_UNKNOWN,
                   SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL,
                   &sink) == 0U);

    for (raw_result = 0U;
         raw_result <=
         (uint32_t)
             SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_PORT_COMMIT_REJECTED;
         raw_result++) {
        decision =
            SafetyRuntimeFaultHandoffCandidate_RouteResultUpdatePublishResult(
                raw_result);
        if (raw_result ==
            (uint32_t)SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_OK) {
            TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                           decision,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_NORMAL,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_NONE,
                           raw_result,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_NONE,
                           0U,
                           &sink) == 0U);
        } else if (
            raw_result ==
            (uint32_t)
                SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED) {
            TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                           decision,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_COMMITTED_FAULT_LOCKED,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_NONE,
                           raw_result,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_NONE,
                           0U,
                           &sink) == 0U);
        } else {
            TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                           decision,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_UPDATE_PUBLISH,
                           raw_result,
                           (uint32_t)
                               SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_DEFINED_NONCOMMITTED,
                           SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL,
                           &sink) == 0U);
        }
    }
    raw_result =
        (uint32_t)
            SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_PORT_COMMIT_REJECTED +
        1U;
    decision =
        SafetyRuntimeFaultHandoffCandidate_RouteResultUpdatePublishResult(
            raw_result);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                   decision,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_UPDATE_PUBLISH,
                   raw_result,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_UNKNOWN,
                   SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL,
                   &sink) == 0U);
    decision =
        SafetyRuntimeFaultHandoffCandidate_RouteResultUpdatePublishResult(
            UINT32_MAX);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                   decision,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_UPDATE_PUBLISH,
                   UINT32_MAX,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_UNKNOWN,
                   SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL,
                   &sink) == 0U);
    TEST_CHECK(
        sink.call_count ==
        (47U +
         (uint32_t)
             SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR +
         (uint32_t)
             SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_PORT_COMMIT_REJECTED +
         2U));
    return 0U;
}

/* 每个准备失败必须清零独立输出，并恰好触发一次完整义务交接。 */
static uint32_t TestSafetyInterfacePipeline_CheckBindingFailure(
    const SafetyRuntimeOwnerCandidateState *owner_state,
    const SafetyRuntimeOwnerCandidateActionTicket *ticket,
    const SafetyInputSnapshot *source_input,
    const SafetyFixedFrequencyInputProjectionContext *input_context,
    const SafetyPositionCoordinateCandidate *position_contract,
    const SafetyPositionCoordinateCandidateValue *position_value,
    uint32_t expected_position_unit_contract_id,
    uint32_t closed_gate_epoch,
    SafetyRuntimeResultBindingCandidateResult expected_result)
{
    TestSafetyInterfacePipelineFaultHandoffSink fault_sink = {0};
    SafetyRuntimeResultBindingCandidate binding;
    SafetyRuntimeFaultHandoffCandidateDecision decision;
    SafetyRuntimeResultBindingCandidateResult result;

    (void)memset(&binding, 0xA5, sizeof(binding));
    result = SafetyRuntimeResultBindingCandidate_Prepare(
        owner_state,
        ticket,
        source_input,
        input_context,
        position_contract,
        position_value,
        expected_position_unit_contract_id,
        closed_gate_epoch,
        &binding);
    decision = SafetyRuntimeFaultHandoffCandidate_RouteResultBindingResult(
        (uint32_t)result);
    TEST_CHECK(result == expected_result);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(
        &binding, sizeof(binding)));
    TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                   decision,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_BINDING,
                   (uint32_t)expected_result,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_DEFINED_NONCOMMITTED,
                   SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL,
                   &fault_sink) == 0U);
    TEST_CHECK(fault_sink.call_count == 1U);
    return 0U;
}

/* 构造一种仍自洽的跨身份输入与消费上下文，验证 owner 绑定不能被绕过。 */
static uint32_t TestSafetyInterfacePipeline_MakeCrossContextInput(
    const TestSafetyInterfacePipelinePendingResult *pending,
    uint32_t field_index,
    SafetyInputSnapshot *out_input,
    SafetyFixedFrequencyInputProjectionContext *out_context,
    SafetyPositionCoordinateCandidateValue *out_position)
{
    SafetyInputAssembly assembly = TestSafetyInterfacePipeline_MakeAssembly(
        &pending->fixture,
        45U,
        pending->fixture.runtime_config.fixed_frequency
            .target_frequency_hz_x1000,
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED,
        0U,
        UINT64_C(1010),
        true);

    *out_context = pending->fixture.input_context;
    switch (field_index) {
        case 0U:
            assembly.context.boot_incarnation_id += UINT64_C(1);
            assembly.sensor.boot_incarnation_id += UINT64_C(1);
            assembly.position.boot_incarnation_id += UINT64_C(1);
            assembly.motion.boot_incarnation_id += UINT64_C(1);
            out_context->boot_incarnation_id += UINT64_C(1);
            break;

        case 1U:
            assembly.context.safety_session_epoch_id += UINT64_C(1);
            assembly.sensor.capture_epoch_id += UINT64_C(1);
            assembly.position.capture_epoch_id += UINT64_C(1);
            assembly.motion.capture_epoch_id += UINT64_C(1);
            out_context->safety_session_epoch_id += UINT64_C(1);
            break;

        case 2U:
            assembly.context.time_domain_id += 1U;
            assembly.sensor.time_domain_id += 1U;
            assembly.position.time_domain_id += 1U;
            assembly.motion.time_domain_id += 1U;
            out_context->time_domain_id += 1U;
            break;

        case 3U:
            assembly.context.config_generation += 1U;
            out_context->config_generation += 1U;
            break;

        case 4U:
            assembly.context.config_crc32c ^= UINT32_C(0x00000001);
            out_context->config_crc32c ^= UINT32_C(0x00000001);
            break;

        default:
            return (uint32_t)__LINE__;
    }

    return TestSafetyInterfacePipeline_BuildBoundInput(
        &pending->fixture,
        &assembly,
        out_input,
        out_position);
}

/* 覆盖 owner 验票、字段交叉拼接、投影载荷和内容代次的失败分类。 */
static uint32_t TestSafetyInterfacePipeline_ResultBindingFailures(void)
{
    TestSafetyInterfacePipelinePendingResult pending;
    SafetyRuntimeOwnerCandidateState damaged_state;
    SafetyRuntimeOwnerCandidateState mismatched_state;
    SafetyRuntimeOwnerCandidateActionTicket damaged_ticket;
    SafetyInputSnapshot damaged_input;
    SafetyInputSnapshot alternate_input;
    SafetyFixedFrequencyInputProjectionContext altered_context;
    SafetyPositionCoordinateCandidateValue alternate_position;
    SafetyInputAssembly assembly;
    uint32_t field_index;

    TEST_CHECK(TestSafetyInterfacePipeline_DriveToPendingResult(&pending, SAFETY_AO_PARTICIPATION_ENABLED) ==
               0U);
    TEST_CHECK(SafetyRuntimeOwnerCandidate_ValidatePendingActionTicket(
                   &pending.owner_state,
                   &pending.publish_ticket) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK);
    TEST_CHECK(SafetyRuntimeOwnerCandidate_ValidatePendingActionTicket(
                   NULL,
                   &pending.publish_ticket) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(SafetyRuntimeOwnerCandidate_ValidatePendingActionTicket(
                   &pending.owner_state,
                   NULL) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_INVALID_ARGUMENT);

    damaged_state = pending.owner_state;
    damaged_state.binding.state_crc32c_inverse ^= 1U;
    TEST_CHECK(SafetyRuntimeOwnerCandidate_ValidatePendingActionTicket(
                   &damaged_state,
                   &pending.publish_ticket) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_STATE_INVALID);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckBindingFailure(
                   &damaged_state,
                   &pending.publish_ticket,
                   &pending.source_input,
                   &pending.fixture.input_context,
                   &pending.fixture.position_contract,
                   &pending.position_value,
                   TEST_PIPELINE_POSITION_UNIT,
                   1U,
                   SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_OWNER_STATE_INVALID) ==
               0U);

    damaged_ticket = pending.publish_ticket;
    damaged_ticket.ticket_crc32c_inverse ^= 1U;
    TEST_CHECK(SafetyRuntimeOwnerCandidate_ValidatePendingActionTicket(
                   &pending.owner_state,
                   &damaged_ticket) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_TICKET_INVALID);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckBindingFailure(
                   &pending.owner_state,
                   &damaged_ticket,
                   &pending.source_input,
                   &pending.fixture.input_context,
                   &pending.fixture.position_contract,
                   &pending.position_value,
                   TEST_PIPELINE_POSITION_UNIT,
                   1U,
                   SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_ACTION_TICKET_INVALID) ==
               0U);

    mismatched_state = pending.owner_state;
    mismatched_state.runtime.pending_action_id += 1U;
    SafetyRuntime_ValidationSeal(&mismatched_state.runtime);
    SafetyRuntimeOwnerCandidate_ValidationRebindRuntime(&mismatched_state);
    TEST_CHECK(SafetyRuntimeOwnerCandidate_ValidatePendingActionTicket(
                   &mismatched_state,
                   &pending.publish_ticket) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_TICKET_MISMATCH);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckBindingFailure(
                   &mismatched_state,
                   &pending.publish_ticket,
                   &pending.source_input,
                   &pending.fixture.input_context,
                   &pending.fixture.position_contract,
                   &pending.position_value,
                   TEST_PIPELINE_POSITION_UNIT,
                   1U,
                   SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_ACTION_TICKET_MISMATCH) ==
               0U);

    TEST_CHECK(TestSafetyInterfacePipeline_CheckBindingFailure(
                   &pending.start_owner_state,
                   &pending.start_ticket,
                   &pending.source_input,
                   &pending.fixture.input_context,
                   &pending.fixture.position_contract,
                   &pending.position_value,
                   TEST_PIPELINE_POSITION_UNIT,
                   1U,
                   SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_ACTION_TYPE_INVALID) ==
               0U);

    damaged_input = pending.source_input;
    damaged_input.content_crc32c_inverse ^= 1U;
    TEST_CHECK(TestSafetyInterfacePipeline_CheckBindingFailure(
                   &pending.owner_state,
                   &pending.publish_ticket,
                   &damaged_input,
                   &pending.fixture.input_context,
                   &pending.fixture.position_contract,
                   &pending.position_value,
                   TEST_PIPELINE_POSITION_UNIT,
                   1U,
                   SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_INPUT_INVALID) ==
               0U);
    damaged_input = pending.source_input;
    damaged_input.content_crc32c ^= 1U;
    damaged_input.content_crc32c_inverse = ~damaged_input.content_crc32c;
    TEST_CHECK(TestSafetyInterfacePipeline_CheckBindingFailure(
                   &pending.owner_state,
                   &pending.publish_ticket,
                   &damaged_input,
                   &pending.fixture.input_context,
                   &pending.fixture.position_contract,
                   &pending.position_value,
                   TEST_PIPELINE_POSITION_UNIT,
                   1U,
                   SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PAYLOAD_MISMATCH) ==
               0U);

    alternate_position = pending.position_value;
    alternate_position.value_crc32c ^= 1U;
    alternate_position.value_crc32c_inverse =
        ~alternate_position.value_crc32c;
    TEST_CHECK(TestSafetyInterfacePipeline_CheckBindingFailure(
                   &pending.owner_state,
                   &pending.publish_ticket,
                   &pending.source_input,
                   &pending.fixture.input_context,
                   &pending.fixture.position_contract,
                   &alternate_position,
                   TEST_PIPELINE_POSITION_UNIT,
                   1U,
                   SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PAYLOAD_MISMATCH) ==
               0U);

    altered_context = pending.fixture.input_context;
    altered_context.consume_deadline_ms = UINT64_C(1009);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckBindingFailure(
                   &pending.owner_state,
                   &pending.publish_ticket,
                   &pending.source_input,
                   &altered_context,
                   &pending.fixture.position_contract,
                   &pending.position_value,
                   TEST_PIPELINE_POSITION_UNIT,
                   1U,
                   SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PAYLOAD_MISMATCH) ==
               0U);
    altered_context = pending.fixture.input_context;
    altered_context.consume_deadline_ms += UINT64_C(1);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckBindingFailure(
                   &pending.owner_state,
                   &pending.publish_ticket,
                   &pending.source_input,
                   &altered_context,
                   &pending.fixture.position_contract,
                   &pending.position_value,
                   TEST_PIPELINE_POSITION_UNIT,
                   1U,
                   SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PAYLOAD_MISMATCH) ==
               0U);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckBindingFailure(
                   &pending.owner_state,
                   &pending.publish_ticket,
                   &pending.source_input,
                   &pending.fixture.input_context,
                   &pending.fixture.position_contract,
                   &pending.position_value,
                   TEST_PIPELINE_POSITION_UNIT + 1U,
                   1U,
                   SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_INPUT_INVALID) ==
               0U);

    assembly = TestSafetyInterfacePipeline_MakeAssembly(
        &pending.fixture,
        45U,
        pending.fixture.runtime_config.fixed_frequency
            .target_frequency_hz_x1000,
        SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN,
        1U,
        UINT64_C(1010),
        true);
    TEST_CHECK(TestSafetyInterfacePipeline_BuildBoundInput(
                   &pending.fixture,
                   &assembly,
                   &alternate_input,
                   &alternate_position) == 0U);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckBindingFailure(
                   &pending.owner_state,
                   &pending.publish_ticket,
                   &alternate_input,
                   &pending.fixture.input_context,
                   &pending.fixture.position_contract,
                   &alternate_position,
                   TEST_PIPELINE_POSITION_UNIT,
                   1U,
                   SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PAYLOAD_MISMATCH) ==
               0U);

    assembly = TestSafetyInterfacePipeline_MakeAssembly(
        &pending.fixture,
        46U,
        pending.fixture.runtime_config.fixed_frequency
            .target_frequency_hz_x1000,
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED,
        0U,
        UINT64_C(1010),
        true);
    TEST_CHECK(TestSafetyInterfacePipeline_BuildBoundInput(
                   &pending.fixture,
                   &assembly,
                   &alternate_input,
                   &alternate_position) == 0U);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckBindingFailure(
                   &pending.owner_state,
                   &pending.publish_ticket,
                   &pending.source_input,
                   &pending.fixture.input_context,
                   &pending.fixture.position_contract,
                   &alternate_position,
                   TEST_PIPELINE_POSITION_UNIT,
                   1U,
                   SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PAYLOAD_MISMATCH) ==
               0U);

    for (field_index = 0U; field_index < 5U; field_index++) {
        TEST_CHECK(TestSafetyInterfacePipeline_MakeCrossContextInput(
                       &pending,
                       field_index,
                       &alternate_input,
                       &altered_context,
                       &alternate_position) == 0U);
        TEST_CHECK(TestSafetyInterfacePipeline_CheckBindingFailure(
                       &pending.owner_state,
                       &pending.publish_ticket,
                       &alternate_input,
                       &altered_context,
                       &pending.fixture.position_contract,
                       &alternate_position,
                       TEST_PIPELINE_POSITION_UNIT,
                       1U,
                       SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PAYLOAD_MISMATCH) ==
                   0U);
    }

    assembly = TestSafetyInterfacePipeline_MakeAssembly(
        &pending.fixture,
        45U,
        pending.publish_ticket.frequency_hz_x1000,
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED,
        0U,
        UINT64_C(1010),
        true);
    assembly.sensor.generation_before += 1U;
    assembly.sensor.generation_after += 1U;
    assembly.sensor.value_receipt_tag += 1U;
    TEST_CHECK(TestSafetyInterfacePipeline_BuildBoundInput(
                   &pending.fixture,
                   &assembly,
                   &alternate_input,
                   &alternate_position) == 0U);
    TEST_CHECK(alternate_input.frequency_hz_x1000 ==
               pending.source_input.frequency_hz_x1000);
    TEST_CHECK(alternate_input.sensor_sample_counter ==
               pending.source_input.sensor_sample_counter);
    TEST_CHECK(alternate_position.engineering_value ==
               pending.position_value.engineering_value);
    TEST_CHECK(alternate_input.content_crc32c !=
               pending.source_input.content_crc32c);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckBindingFailure(
                   &pending.owner_state,
                   &pending.publish_ticket,
                   &alternate_input,
                   &pending.fixture.input_context,
                   &pending.fixture.position_contract,
                   &alternate_position,
                   TEST_PIPELINE_POSITION_UNIT,
                   1U,
                   SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PAYLOAD_MISMATCH) ==
               0U);

    assembly = TestSafetyInterfacePipeline_MakeAssembly(
        &pending.fixture,
        45U,
        pending.publish_ticket.frequency_hz_x1000 + 1U,
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED,
        0U,
        UINT64_C(1010),
        true);
    TEST_CHECK(TestSafetyInterfacePipeline_BuildBoundInput(
                   &pending.fixture,
                   &assembly,
                   &alternate_input,
                   &alternate_position) == 0U);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckBindingFailure(
                   &pending.owner_state,
                   &pending.publish_ticket,
                   &alternate_input,
                   &pending.fixture.input_context,
                   &pending.fixture.position_contract,
                   &alternate_position,
                   TEST_PIPELINE_POSITION_UNIT,
                   1U,
                   SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PAYLOAD_MISMATCH) ==
               0U);

    assembly.sensor.sample_counter = 46U;
    assembly.sensor.generation_before += 1U;
    assembly.sensor.generation_after += 1U;
    assembly.sensor.value_receipt_tag += 1U;
    TEST_CHECK(TestSafetyInterfacePipeline_BuildBoundInput(
                   &pending.fixture,
                   &assembly,
                   &alternate_input,
                   &alternate_position) == 0U);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckBindingFailure(
                   &pending.owner_state,
                   &pending.publish_ticket,
                   &alternate_input,
                   &pending.fixture.input_context,
                   &pending.fixture.position_contract,
                   &alternate_position,
                   TEST_PIPELINE_POSITION_UNIT,
                   1U,
                   SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PAYLOAD_MISMATCH) ==
               0U);

    assembly = TestSafetyInterfacePipeline_MakeAssembly(
        &pending.fixture,
        45U,
        pending.publish_ticket.frequency_hz_x1000,
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED,
        0U,
        UINT64_C(1010),
        true);
    assembly.position.position_raw_count = TEST_PIPELINE_POSITION_RAW + 1;
    TEST_CHECK(TestSafetyInterfacePipeline_BuildBoundInput(
                   &pending.fixture,
                   &assembly,
                   &alternate_input,
                   &alternate_position) == 0U);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckBindingFailure(
                   &pending.owner_state,
                   &pending.publish_ticket,
                   &alternate_input,
                   &pending.fixture.input_context,
                   &pending.fixture.position_contract,
                   &alternate_position,
                   TEST_PIPELINE_POSITION_UNIT,
                   1U,
                   SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PAYLOAD_MISMATCH) ==
               0U);

    TEST_CHECK(TestSafetyInterfacePipeline_CheckBindingFailure(
                   &pending.owner_state,
                   &pending.publish_ticket,
                   &pending.source_input,
                   &pending.fixture.input_context,
                   &pending.fixture.position_contract,
                   &pending.position_value,
                   TEST_PIPELINE_POSITION_UNIT,
                   0U,
                   SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_CONTENT_INVALID) ==
               0U);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckBindingFailure(
                   &pending.owner_state,
                   &pending.publish_ticket,
                   &pending.source_input,
                   &pending.fixture.input_context,
                   &pending.fixture.position_contract,
                   &pending.position_value,
                   TEST_PIPELINE_POSITION_UNIT,
                   SAFETY_RESULT_CLOSED_GATE_EPOCH_MAX_NORMAL + 1U,
                   SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_CONTENT_INVALID) ==
               0U);
    return 0U;
}

/* 逐个破坏或交叉拼接外层和三个嵌套值，owner 复核必须全部拒绝。 */
static uint32_t TestSafetyInterfacePipeline_ResultBindingValidation(void)
{
    TestSafetyInterfacePipelinePendingResult pending;
    SafetyRuntimeResultBindingCandidate binding;
    SafetyRuntimeResultBindingCandidate alternate;
    SafetyRuntimeResultBindingCandidate damaged;
    SafetyRuntimeOwnerCandidateState damaged_owner;
    SafetyRuntimeOwnerCandidateState advanced_state;
    SafetyRuntimeAction action;
    SafetyRuntimeOwnerCandidateActionTicket action_ticket;
    SafetyFixedFrequencyInputProjectionContext altered_context;
    SafetyRuntimeEvent event = {0};

    TEST_CHECK(TestSafetyInterfacePipeline_DriveToPendingResult(&pending, SAFETY_AO_PARTICIPATION_ENABLED) ==
               0U);
    TEST_CHECK(SafetyRuntimeResultBindingCandidate_Prepare(
                   &pending.owner_state,
                   &pending.publish_ticket,
                   &pending.source_input,
                   &pending.fixture.input_context,
                   &pending.fixture.position_contract,
                   &pending.position_value,
                   TEST_PIPELINE_POSITION_UNIT,
                   1U,
                   &binding) ==
               SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PREPARED_OK);
    TEST_CHECK(SafetyRuntimeResultBindingCandidate_Prepare(
                   &pending.owner_state,
                   &pending.publish_ticket,
                   &pending.source_input,
                   &pending.fixture.input_context,
                   &pending.fixture.position_contract,
                   &pending.position_value,
                   TEST_PIPELINE_POSITION_UNIT,
                   2U,
                   &alternate) ==
               SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PREPARED_OK);
    TEST_CHECK(SafetyRuntimeResultBindingCandidate_IsValidForOwner(
        &pending.owner_state,
        &pending.fixture.input_context,
        &pending.fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        &binding));
    TEST_CHECK(memcmp(
                   &binding.input_context,
                   &pending.fixture.input_context,
                   sizeof(binding.input_context)) == 0);

    altered_context = pending.fixture.input_context;
    altered_context.consume_deadline_ms += UINT64_C(1);
    TEST_CHECK(!SafetyRuntimeResultBindingCandidate_IsValidForOwner(
        &pending.owner_state,
        &altered_context,
        &pending.fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        &binding));

    damaged = binding;
    damaged.schema_version += 1U;
    TEST_CHECK(!SafetyRuntimeResultBindingCandidate_IsValidForOwner(
        &pending.owner_state,
        &pending.fixture.input_context,
        &pending.fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        &damaged));
    damaged = binding;
    damaged.struct_size += 1U;
    TEST_CHECK(!SafetyRuntimeResultBindingCandidate_IsValidForOwner(
        &pending.owner_state,
        &pending.fixture.input_context,
        &pending.fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        &damaged));
    damaged = binding;
    damaged.binding_crc32c_inverse ^= 1U;
    TEST_CHECK(!SafetyRuntimeResultBindingCandidate_IsValidForOwner(
        &pending.owner_state,
        &pending.fixture.input_context,
        &pending.fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        &damaged));
    damaged = binding;
    damaged.prepared_owner_state_crc32c ^= 1U;
    damaged.prepared_owner_state_crc32c_inverse =
        ~damaged.prepared_owner_state_crc32c;
    TEST_CHECK(!SafetyRuntimeResultBindingCandidate_IsValidForOwner(
        &pending.owner_state,
        &pending.fixture.input_context,
        &pending.fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        &damaged));
    damaged = binding;
    damaged.action_ticket = pending.start_ticket;
    TEST_CHECK(!SafetyRuntimeResultBindingCandidate_IsValidForOwner(
        &pending.owner_state,
        &pending.fixture.input_context,
        &pending.fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        &damaged));
    damaged = binding;
    damaged.result_content = alternate.result_content;
    TEST_CHECK(!SafetyRuntimeResultBindingCandidate_IsValidForOwner(
        &pending.owner_state,
        &pending.fixture.input_context,
        &pending.fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        &damaged));
    damaged = binding;
    damaged.position_value.value_crc32c_inverse ^= 1U;
    TEST_CHECK(!SafetyRuntimeResultBindingCandidate_IsValidForOwner(
        &pending.owner_state,
        &pending.fixture.input_context,
        &pending.fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        &damaged));
    damaged = binding;
    damaged.input_context.consume_deadline_ms += UINT64_C(1);
    TEST_CHECK(!SafetyRuntimeResultBindingCandidate_IsValidForOwner(
        &pending.owner_state,
        &pending.fixture.input_context,
        &pending.fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        &damaged));
    damaged_owner = pending.owner_state;
    damaged_owner.runtime.last_now_ms += UINT64_C(1);
    TEST_CHECK(!SafetyRuntimeResultBindingCandidate_IsValidForOwner(
        &damaged_owner,
        &pending.fixture.input_context,
        &pending.fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        &binding));
    TEST_CHECK(!SafetyRuntimeResultBindingCandidate_IsValidForOwner(
        &pending.owner_state,
        &pending.fixture.input_context,
        &pending.fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT + 1U,
        &binding));

    event.type = SAFETY_RUNTIME_EVENT_NONE;
    event.now_ms = UINT64_C(1011);
    advanced_state = pending.owner_state;
    TEST_CHECK(TestSafetyInterfacePipeline_TickOwner(
                   &pending.fixture.owner_context,
                   &advanced_state,
                   &event,
                   SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK,
                   &pending.fault_handoff_sink,
                   &action,
                   &action_ticket) == 0U);
    TEST_CHECK(SafetyRuntimeOwnerCandidate_ValidatePendingActionTicket(
                   &advanced_state,
                   &pending.publish_ticket) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK);
    TEST_CHECK(!SafetyRuntimeResultBindingCandidate_IsValidForOwner(
        &advanced_state,
        &pending.fixture.input_context,
        &pending.fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        &binding));
    TEST_CHECK(SafetyRuntimeResultBindingCandidate_Prepare(
                   &advanced_state,
                   &pending.publish_ticket,
                   &pending.source_input,
                   &pending.fixture.input_context,
                   &pending.fixture.position_contract,
                   &pending.position_value,
                   TEST_PIPELINE_POSITION_UNIT,
                   1U,
                   &alternate) ==
               SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PREPARED_OK);
    TEST_CHECK(SafetyRuntimeResultBindingCandidate_IsValidForOwner(
        &advanced_state,
        &pending.fixture.input_context,
        &pending.fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        &alternate));
    return 0U;
}

/* 从待发布夹具建立七个互相独立的规范对象和默认参数指针。 */
static void TestSafetyInterfacePipeline_InitResultArguments(
    const TestSafetyInterfacePipelinePendingResult *pending,
    const SafetyRuntimeResultBindingCandidate *binding,
    TestPipelineResultAliasStorage *storage,
    TestPipelineResultArguments *arguments)
{
    (void)memset(storage, 0xA5, sizeof(*storage));
    storage->state = pending->owner_state;
    storage->ticket = pending->publish_ticket;
    storage->input = pending->source_input;
    storage->context = pending->fixture.input_context;
    storage->contract = pending->fixture.position_contract;
    storage->position = pending->position_value;
    storage->binding = *binding;
    arguments->state = &storage->state;
    arguments->ticket = &storage->ticket;
    arguments->input = &storage->input;
    arguments->context = &storage->context;
    arguments->contract = &storage->contract;
    arguments->position = &storage->position;
    arguments->binding = &storage->binding;
}

/* 把一个参数指向 union 起点或其八字节正偏移有类型成员。 */
static bool TestSafetyInterfacePipeline_SetResultAliasArgument(
    TestPipelineResultArguments *arguments,
    TestPipelineResultAliasArena *arena,
    TestPipelineResultObject object,
    bool shifted)
{
    bool configured = true;

    switch (object) {
        case TEST_PIPELINE_RESULT_OBJECT_STATE:
            arguments->state = shifted ?
                &arena->shifted_state.value : &arena->state;
            break;

        case TEST_PIPELINE_RESULT_OBJECT_TICKET:
            arguments->ticket = shifted ?
                &arena->shifted_ticket.value : &arena->ticket;
            break;

        case TEST_PIPELINE_RESULT_OBJECT_INPUT:
            arguments->input = shifted ?
                &arena->shifted_input.value : &arena->input;
            break;

        case TEST_PIPELINE_RESULT_OBJECT_CONTEXT:
            arguments->context = shifted ?
                &arena->shifted_context.value : &arena->context;
            break;

        case TEST_PIPELINE_RESULT_OBJECT_CONTRACT:
            arguments->contract = shifted ?
                &arena->shifted_contract.value : &arena->contract;
            break;

        case TEST_PIPELINE_RESULT_OBJECT_POSITION:
            arguments->position = shifted ?
                &arena->shifted_position.value : &arena->position;
            break;

        case TEST_PIPELINE_RESULT_OBJECT_BINDING:
            arguments->binding = shifted ?
                &arena->shifted_binding.value : &arena->binding;
            break;

        default:
            configured = false;
            break;
    }
    return configured;
}

/* 为一个无序 pair 配置精确或双向部分重叠指针。 */
static bool TestSafetyInterfacePipeline_SetResultAliasPair(
    TestPipelineResultArguments *arguments,
    TestPipelineResultAliasArena *arena,
    const TestPipelineResultAliasCase *test_case)
{
    bool first_shifted = false;
    bool second_shifted = false;

    if (test_case->layout ==
        TEST_PIPELINE_RESULT_ALIAS_SECOND_INSIDE_FIRST) {
        second_shifted = true;
    } else if (test_case->layout ==
               TEST_PIPELINE_RESULT_ALIAS_FIRST_INSIDE_SECOND) {
        first_shifted = true;
    } else if (test_case->layout != TEST_PIPELINE_RESULT_ALIAS_EXACT) {
        return false;
    }

    return TestSafetyInterfacePipeline_SetResultAliasArgument(
               arguments,
               arena,
               test_case->first,
               first_shifted) &&
           TestSafetyInterfacePipeline_SetResultAliasArgument(
               arguments,
               arena,
               test_case->second,
               second_shifted);
}

/* 激活一个有类型紧邻 pair，并把对应两个参数改指向该布局。 */
static bool TestSafetyInterfacePipeline_SetResultAdjacentPair(
    TestPipelineResultArguments *arguments,
    TestPipelineResultTightArena *arena,
    TestPipelineResultPair pair,
    TestPipelineResultAdjacentDirection direction,
    const TestPipelineResultAliasStorage *source)
{
    bool configured = true;

    (void)memset(arena, 0xA5, sizeof(*arena));
#define TEST_PIPELINE_SET_RESULT_ADJACENT(                                  \
    enum_, tag_, first_id_, first_member_, first_type_,                     \
    second_id_, second_member_, second_type_)                               \
        case enum_:                                                        \
            if (direction == TEST_PIPELINE_RESULT_ADJACENT_FORWARD) {      \
                arena->tag_.first = source->first_member_;                  \
                arena->tag_.second = source->second_member_;                \
                arguments->first_member_ = &arena->tag_.first;              \
                arguments->second_member_ = &arena->tag_.second;            \
            } else {                                                        \
                arena->reverse_##tag_.first = source->second_member_;        \
                arena->reverse_##tag_.second = source->first_member_;        \
                arguments->second_member_ =                                \
                    &arena->reverse_##tag_.first;                           \
                arguments->first_member_ =                                 \
                    &arena->reverse_##tag_.second;                          \
            }                                                               \
            break;

    switch (pair) {
        TEST_PIPELINE_RESULT_PAIR_LIST(TEST_PIPELINE_SET_RESULT_ADJACENT)
        default:
            configured = false;
            break;
    }
#undef TEST_PIPELINE_SET_RESULT_ADJACENT
    return configured;
}

/* 证明 Prepare 的二十一个 pair 均拒绝三种重叠并接受双向紧邻。 */
static uint32_t TestSafetyInterfacePipeline_ResultPrepareAliases(void)
{
    TestSafetyInterfacePipelinePendingResult pending;
    TestPipelineResultAliasStorage storage;
    TestPipelineResultAliasStorage before;
    TestPipelineResultArguments arguments;
    TestPipelineResultTightArena tight_arena;
    SafetyRuntimeResultBindingCandidate canonical_binding;
    SafetyRuntimeResultBindingCandidate null_output;
    uint64_t rejected_mask = UINT64_C(0);
    uint64_t adjacent_mask = UINT64_C(0);
    size_t index;

    TEST_CHECK(TestSafetyInterfacePipeline_DriveToPendingResult(&pending, SAFETY_AO_PARTICIPATION_ENABLED) ==
               0U);
    TEST_CHECK(SafetyRuntimeResultBindingCandidate_Prepare(
                   &pending.owner_state,
                   &pending.publish_ticket,
                   &pending.source_input,
                   &pending.fixture.input_context,
                   &pending.fixture.position_contract,
                   &pending.position_value,
                   TEST_PIPELINE_POSITION_UNIT,
                   1U,
                   &canonical_binding) ==
               SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PREPARED_OK);

    for (index = 0U;
         index < (sizeof(TestSafetyInterfacePipeline_ResultPrepareRejectedCases) /
                  sizeof(TestSafetyInterfacePipeline_ResultPrepareRejectedCases[0]));
         index++) {
        TestSafetyInterfacePipeline_InitResultArguments(
            &pending, &canonical_binding, &storage, &arguments);
        TEST_CHECK(TestSafetyInterfacePipeline_SetResultAliasPair(
            &arguments,
            &storage.alias_arena,
            &TestSafetyInterfacePipeline_ResultPrepareRejectedCases[index]));
        before = storage;
        TEST_CHECK(SafetyRuntimeResultBindingCandidate_Prepare(
                       arguments.state,
                       arguments.ticket,
                       arguments.input,
                       arguments.context,
                       arguments.contract,
                       arguments.position,
                       TEST_PIPELINE_POSITION_UNIT,
                       1U,
                       arguments.binding) ==
                   SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_INVALID_ARGUMENT);
        TEST_CHECK(memcmp(&storage, &before, sizeof(storage)) == 0);
        rejected_mask |= UINT64_C(1) << index;
    }
    TEST_CHECK(rejected_mask == (UINT64_MAX >> 1U));

    for (index = 0U;
         index < (sizeof(TestSafetyInterfacePipeline_ResultPrepareAdjacentCases) /
                  sizeof(TestSafetyInterfacePipeline_ResultPrepareAdjacentCases[0]));
         index++) {
        TestSafetyInterfacePipeline_InitResultArguments(
            &pending, &canonical_binding, &storage, &arguments);
        TEST_CHECK(TestSafetyInterfacePipeline_SetResultAdjacentPair(
            &arguments,
            &tight_arena,
            TestSafetyInterfacePipeline_ResultPrepareAdjacentCases[index].pair,
            TestSafetyInterfacePipeline_ResultPrepareAdjacentCases[index]
                .direction,
            &storage));
        TEST_CHECK(SafetyRuntimeResultBindingCandidate_Prepare(
                       arguments.state,
                       arguments.ticket,
                       arguments.input,
                       arguments.context,
                       arguments.contract,
                       arguments.position,
                       TEST_PIPELINE_POSITION_UNIT,
                       1U,
                       arguments.binding) ==
                   SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PREPARED_OK);
        TEST_CHECK(memcmp(
                       arguments.state,
                       &pending.owner_state,
                       sizeof(pending.owner_state)) == 0);
        TEST_CHECK(memcmp(
                       arguments.ticket,
                       &pending.publish_ticket,
                       sizeof(pending.publish_ticket)) == 0);
        TEST_CHECK(memcmp(
                       arguments.input,
                       &pending.source_input,
                       sizeof(pending.source_input)) == 0);
        TEST_CHECK(memcmp(
                       arguments.context,
                       &pending.fixture.input_context,
                       sizeof(pending.fixture.input_context)) == 0);
        TEST_CHECK(memcmp(
                       arguments.contract,
                       &pending.fixture.position_contract,
                       sizeof(pending.fixture.position_contract)) == 0);
        TEST_CHECK(memcmp(
                       arguments.position,
                       &pending.position_value,
                       sizeof(pending.position_value)) == 0);
        TEST_CHECK(memcmp(
                       arguments.binding,
                       &canonical_binding,
                       sizeof(canonical_binding)) == 0);
        adjacent_mask |= UINT64_C(1) << index;
    }
    TEST_CHECK(adjacent_mask == ((UINT64_C(1) << 42U) - UINT64_C(1)));

    (void)memset(&null_output, 0xA5, sizeof(null_output));
    TEST_CHECK(SafetyRuntimeResultBindingCandidate_Prepare(
                   NULL,
                   &pending.publish_ticket,
                   &pending.source_input,
                   &pending.fixture.input_context,
                   &pending.fixture.position_contract,
                   &pending.position_value,
                   TEST_PIPELINE_POSITION_UNIT,
                   1U,
                   &null_output) ==
               SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(
        &null_output, sizeof(null_output)));
    TEST_CHECK(SafetyRuntimeResultBindingCandidate_Prepare(
                   &pending.owner_state,
                   &pending.publish_ticket,
                   &pending.source_input,
                   &pending.fixture.input_context,
                   &pending.fixture.position_contract,
                   &pending.position_value,
                   TEST_PIPELINE_POSITION_UNIT,
                   1U,
                   NULL) ==
               SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_INVALID_ARGUMENT);
    return 0U;
}

/* 证明 IsValidForOwner 的六个 pair 均拒绝三种重叠并接受双向紧邻。 */
static uint32_t TestSafetyInterfacePipeline_ResultValidateAliases(void)
{
    TestSafetyInterfacePipelinePendingResult pending;
    TestPipelineResultAliasStorage storage;
    TestPipelineResultAliasStorage before;
    TestPipelineResultArguments arguments;
    TestPipelineResultTightArena tight_arena;
    SafetyRuntimeResultBindingCandidate canonical_binding;
    uint32_t rejected_mask = 0U;
    uint32_t adjacent_mask = 0U;
    size_t index;

    TEST_CHECK(TestSafetyInterfacePipeline_DriveToPendingResult(&pending, SAFETY_AO_PARTICIPATION_ENABLED) ==
               0U);
    TEST_CHECK(SafetyRuntimeResultBindingCandidate_Prepare(
                   &pending.owner_state,
                   &pending.publish_ticket,
                   &pending.source_input,
                   &pending.fixture.input_context,
                   &pending.fixture.position_contract,
                   &pending.position_value,
                   TEST_PIPELINE_POSITION_UNIT,
                   1U,
                   &canonical_binding) ==
               SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PREPARED_OK);

    for (index = 0U;
         index < (sizeof(TestSafetyInterfacePipeline_ResultValidateRejectedCases) /
                  sizeof(TestSafetyInterfacePipeline_ResultValidateRejectedCases[0]));
         index++) {
        TestSafetyInterfacePipeline_InitResultArguments(
            &pending, &canonical_binding, &storage, &arguments);
        TEST_CHECK(TestSafetyInterfacePipeline_SetResultAliasPair(
            &arguments,
            &storage.alias_arena,
            &TestSafetyInterfacePipeline_ResultValidateRejectedCases[index]));
        before = storage;
        TEST_CHECK(!SafetyRuntimeResultBindingCandidate_IsValidForOwner(
            arguments.state,
            arguments.context,
            arguments.contract,
            TEST_PIPELINE_POSITION_UNIT,
            arguments.binding));
        TEST_CHECK(memcmp(&storage, &before, sizeof(storage)) == 0);
        rejected_mask |= UINT32_C(1) << index;
    }
    TEST_CHECK(rejected_mask == UINT32_C(0x0003FFFF));

    for (index = 0U;
         index < (sizeof(TestSafetyInterfacePipeline_ResultValidateAdjacentCases) /
                  sizeof(TestSafetyInterfacePipeline_ResultValidateAdjacentCases[0]));
         index++) {
        TestSafetyInterfacePipeline_InitResultArguments(
            &pending, &canonical_binding, &storage, &arguments);
        TEST_CHECK(TestSafetyInterfacePipeline_SetResultAdjacentPair(
            &arguments,
            &tight_arena,
            TestSafetyInterfacePipeline_ResultValidateAdjacentCases[index].pair,
            TestSafetyInterfacePipeline_ResultValidateAdjacentCases[index]
                .direction,
            &storage));
        TEST_CHECK(SafetyRuntimeResultBindingCandidate_IsValidForOwner(
            arguments.state,
            arguments.context,
            arguments.contract,
            TEST_PIPELINE_POSITION_UNIT,
            arguments.binding));
        TEST_CHECK(memcmp(
                       arguments.state,
                       &pending.owner_state,
                       sizeof(pending.owner_state)) == 0);
        TEST_CHECK(memcmp(
                       arguments.context,
                       &pending.fixture.input_context,
                       sizeof(pending.fixture.input_context)) == 0);
        TEST_CHECK(memcmp(
                       arguments.contract,
                       &pending.fixture.position_contract,
                       sizeof(pending.fixture.position_contract)) == 0);
        TEST_CHECK(memcmp(
                       arguments.binding,
                       &canonical_binding,
                       sizeof(canonical_binding)) == 0);
        adjacent_mask |= UINT32_C(1) << index;
    }
    TEST_CHECK(adjacent_mask == UINT32_C(0x00000FFF));
    TEST_CHECK(!SafetyRuntimeResultBindingCandidate_IsValidForOwner(
        NULL,
        &pending.fixture.input_context,
        &pending.fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        &canonical_binding));
    TEST_CHECK(!SafetyRuntimeResultBindingCandidate_IsValidForOwner(
        &pending.owner_state,
        NULL,
        &pending.fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        &canonical_binding));
    TEST_CHECK(!SafetyRuntimeResultBindingCandidate_IsValidForOwner(
        &pending.owner_state,
        &pending.fixture.input_context,
        NULL,
        TEST_PIPELINE_POSITION_UNIT,
        &canonical_binding));
    TEST_CHECK(!SafetyRuntimeResultBindingCandidate_IsValidForOwner(
        &pending.owner_state,
        &pending.fixture.input_context,
        &pending.fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        NULL));
    return 0U;
}

/* 验证 TRACK 中新输入先关闭旧可见性，再由唯一协调器提交 N+1 结果。 */
static uint32_t TestSafetyInterfacePipeline_TrackUpdate(
    TestSafetyInterfacePipelinePendingResult *pending,
    const SafetyResultGateCandidateContext *gate_context,
    SafetyResultGateCandidateState *gate,
    SafetyResultPayloadSeqlockCandidateSlot *payload_slot,
    const SafetyRuntimeResultPortCandidateCapability *first_capability,
    const SafetyResultSnapshotCandidatePayload *first_snapshot)
{
    TestSafetyInterfacePipelineFaultHandoffSink replay_sink = {0};
    SafetyInputAssembly assembly;
    SafetyRuntimeIngressCandidateSampleAdvance sample_advance;
    SafetyStableResultCandidateConsumption stable_consumption;
    SafetyRuntimeAction track_action;
    SafetyRuntimeOwnerCandidateActionTicket track_ticket;
    SafetyRuntimeResultBindingCandidate track_binding;
    SafetyRuntimeResultPortCandidateCapability track_capability;
    SafetyResultGateCandidateInputIdentity input_identity = {0};
    SafetyResultGateCandidateState announced_gate;
    SafetyResultUpdatePublishCandidatePrepared prepared_update;
    SafetyResultUpdatePublishCandidateAdvance update_advance;
    SafetyResultUpdatePublishCandidateAdvance replay_advance;
    SafetyResultSnapshotCandidateReadObservation observation;
    SafetyResultSnapshotCandidatePayload readback;
    SafetyStableResultCandidateResult stable_result;
    SafetyRuntimeResultBindingCandidateResult binding_result;
    SafetyRuntimeResultPortCandidateResult port_result;
    SafetyResultGateCandidateResult gate_result;
    SafetyResultUpdatePublishCandidateResult update_result;
    SafetyRuntimeFaultHandoffCandidateDecision handoff_decision;
    uint64_t generation_before;

    TEST_CHECK(pending->owner_state.runtime.state ==
               SAFETY_RUNTIME_STATE_TRACKING);
    TEST_CHECK(pending->owner_state.runtime.result_published == 1U);
    TEST_CHECK(pending->owner_state.runtime.pending_action ==
               SAFETY_RUNTIME_ACTION_NONE);
    TEST_CHECK(gate->gate_state ==
               (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN);
    TEST_CHECK(gate->gate_epoch == 1U);
    TEST_CHECK(gate->last_sample_counter == 45U);
    TEST_CHECK(gate->last_payload_even_sequence == 2U);
    TEST_CHECK(payload_slot->state ==
               (uint32_t)
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_COMMITTED);
    TEST_CHECK(payload_slot->sequence == 2U);
    TEST_CHECK(first_snapshot->metadata.sensor_sample_counter == 45U);

    generation_before =
        pending->owner_state.binding.runtime_generation;
    assembly = TestSafetyInterfacePipeline_MakeAssembly(
        &pending->fixture,
        46U,
        pending->fixture.runtime_config.fixed_frequency
            .target_frequency_hz_x1000,
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED,
        0U,
        UINT64_C(1012),
        true);
    TEST_CHECK(TestSafetyInterfacePipeline_BuildBoundInput(
                   &pending->fixture,
                   &assembly,
                   &pending->source_input,
                   &pending->position_value) == 0U);
    input_identity.context = *gate_context;
    input_identity.source_input_content_crc32c =
        pending->source_input.content_crc32c;
    input_identity.source_input_content_crc32c_inverse =
        pending->source_input.content_crc32c_inverse;
    input_identity.sensor_sample_counter =
        pending->source_input.sensor_sample_counter;
    gate_result = SafetyResultGateCandidate_AnnounceInputPending(
        gate, &input_identity, &announced_gate);
    TEST_CHECK(gate_result == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    *gate = announced_gate;
    TEST_CHECK(pending->owner_state.runtime.fixed_frequency_state
                   .last_sample_counter == 45U);
    TEST_CHECK(gate->gate_state ==
               (uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_INPUT_PENDING);
    TEST_CHECK(gate->gate_epoch == 1U);
    TEST_CHECK(gate->last_sample_counter == 45U);
    TEST_CHECK(gate->last_payload_even_sequence == 2U);
    TEST_CHECK(gate->pending_sensor_sample_counter == 46U);
    TEST_CHECK(gate->pending_source_input_content_crc32c ==
               pending->source_input.content_crc32c);
    TEST_CHECK(gate->active_content_crc32c ==
               first_snapshot->content.content_crc32c);

    (void)memset(&observation, 0, sizeof(observation));
    observation.gate_before = *gate;
    observation.sequence_before = payload_slot->sequence;
    observation.payload_snapshot = payload_slot->payload;
    observation.current_context = *gate_context;
    observation.now_ms = UINT64_C(1012);
    observation.sequence_after = payload_slot->sequence;
    observation.gate_after = *gate;
    (void)memset(&readback, 0xA5, sizeof(readback));
    TEST_CHECK(SafetyResultSnapshotCandidate_Read(
                   &observation,
                   &readback) ==
               SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_SEQLOCK_REJECTED);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(
        &readback, sizeof(readback)));

    TEST_CHECK(TestSafetyInterfacePipeline_AdvanceBoundInput(
                   &pending->fixture,
                   &assembly,
                   &pending->owner_state,
                   &pending->fault_handoff_sink,
                   &track_action,
                   &track_ticket,
                   &pending->source_input,
                   &pending->position_value,
                   &sample_advance) == 0U);
    TEST_CHECK(sample_advance.observed_transition_valid == 1U);
    TEST_CHECK(sample_advance.observed_transition.transition
                   .current_state.last_sample_counter == 45U);
    TEST_CHECK(sample_advance.observed_transition.transition
                   .next_state.last_sample_counter == 46U);
    TEST_CHECK(sample_advance.observed_transition.transition
                   .next_state.stable_sample_count ==
               pending->fixture.runtime_config.fixed_frequency
                   .stable_sample_count);
    TEST_CHECK(sample_advance.observed_transition.transition
                   .next_state.result_valid == 1U);
    TEST_CHECK(sample_advance.observed_transition
                   .source_input_content_crc32c ==
               pending->source_input.content_crc32c);
    TEST_CHECK(sample_advance.observed_transition
                   .source_input_content_crc32c_inverse ==
               pending->source_input.content_crc32c_inverse);
    TEST_CHECK(track_action.type == SAFETY_RUNTIME_ACTION_RESULT_PUBLISH);
    TEST_CHECK(track_action.action_id ==
               (pending->publish_action.action_id + 1U));
    TEST_CHECK(track_action.sample_counter == 46U);
    TEST_CHECK(track_ticket.source_input_crc32c ==
               pending->source_input.content_crc32c);
    TEST_CHECK(sample_advance.owner_advance.next_state.binding
                   .runtime_generation == (generation_before + UINT64_C(1)));
    TEST_CHECK(sample_advance.owner_advance.next_state.runtime.state ==
               SAFETY_RUNTIME_STATE_TRACKING);
    TEST_CHECK(sample_advance.owner_advance.next_state.runtime
                   .result_published == 1U);
    TEST_CHECK(sample_advance.owner_advance.next_state.runtime
                   .pending_action == SAFETY_RUNTIME_ACTION_RESULT_PUBLISH);

    pending->owner_state = sample_advance.owner_advance.next_state;

    (void)memset(&stable_consumption, 0xA5, sizeof(stable_consumption));
    stable_result = SafetyStableResultCandidate_ConsumeTransition(
        &pending->fixture.session.config_snapshot,
        &pending->source_input,
        assembly.context.assembled_at_ms,
        &pending->stable_state,
        &sample_advance.observed_transition,
        &stable_consumption);
    TEST_CHECK(stable_result ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONTENT_READY);
    pending->stable_state = stable_consumption.next_binding;
    pending->stable_content = stable_consumption.content;
    TEST_CHECK(pending->stable_state.last_consumed_sample_counter == 46U);
    TEST_CHECK(SafetyStableResultCandidate_OwnerStateMatches(
        &pending->fixture.session.config_snapshot,
        &pending->stable_state,
        &pending->owner_state.runtime.fixed_frequency_state));
    TEST_CHECK(SafetyStableResultCandidate_ContentMatchesState(
        &pending->fixture.session.config_snapshot,
        &pending->stable_state,
        &pending->stable_content));
    TEST_CHECK(pending->stable_content.source_input.sensor_sample_counter ==
               46U);
    TEST_CHECK(pending->stable_content.content_crc32c !=
               first_snapshot->content.content_crc32c);

    (void)memset(&track_binding, 0xA5, sizeof(track_binding));
    binding_result = SafetyRuntimeResultBindingCandidate_Prepare(
        &pending->owner_state,
        &track_ticket,
        &pending->source_input,
        &pending->fixture.input_context,
        &pending->fixture.position_contract,
        &pending->position_value,
        TEST_PIPELINE_POSITION_UNIT,
        gate->gate_epoch,
        &track_binding);
    TEST_CHECK(binding_result ==
               SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PREPARED_OK);
    TEST_CHECK(memcmp(
                   &track_binding.result_content,
                   &pending->stable_content,
                   sizeof(track_binding.result_content)) == 0);

    (void)memset(&track_capability, 0xA5, sizeof(track_capability));
    port_result = SafetyRuntimeResultPortCandidate_IssueCapability(
        &pending->owner_state,
        &pending->fixture.input_context,
        &pending->fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        &track_binding,
        &track_capability);
    TEST_CHECK(port_result ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(track_capability.authority_generation ==
               (first_capability->authority_generation + UINT64_C(1)));
    TEST_CHECK(track_capability.retry_generation ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_INITIAL_RETRY_GENERATION);
    TEST_CHECK(track_capability.slot ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_SINGLE_SLOT);

    (void)memset(&prepared_update, 0xA5, sizeof(prepared_update));
    update_result = SafetyResultUpdatePublishCandidate_Prepare(
        &pending->fixture.owner_context,
        pending->owner_state.binding.runtime_generation,
        &pending->owner_state,
        &pending->fixture.input_context,
        &pending->fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        &pending->fixture.session.config_snapshot,
        &pending->stable_state,
        &track_binding,
        &track_capability,
        gate,
        payload_slot,
        UINT64_C(1013),
        &prepared_update);
    TEST_CHECK(update_result ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_OK);
    TEST_CHECK(gate->gate_state ==
               (uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_INPUT_PENDING);
    TEST_CHECK(payload_slot->sequence == 2U);
    TEST_CHECK(prepared_update.updating_gate.gate_state ==
               (uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_UPDATING);
    TEST_CHECK(prepared_update.updating_gate.prepared_sensor_sample_counter ==
               46U);
    TEST_CHECK(prepared_update.open_gate.gate_state ==
               (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN);
    TEST_CHECK(prepared_update.open_gate.gate_epoch == gate->gate_epoch);
    TEST_CHECK(prepared_update.open_gate.last_sample_counter == 46U);
    TEST_CHECK(prepared_update.open_gate.last_payload_even_sequence == 4U);
    TEST_CHECK(prepared_update.committed_payload_slot.state ==
               (uint32_t)
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_COMMITTED);
    TEST_CHECK(prepared_update.committed_payload_slot.sequence == 4U);
    TEST_CHECK(prepared_update.committed_payload_slot.payload.metadata
                   .sensor_sample_counter == 46U);
    TEST_CHECK(prepared_update.committed_payload_slot.payload.metadata
                   .committed_at_ms == UINT64_C(1013));
    TEST_CHECK(prepared_update.committed_payload_slot.payload.metadata
                   .valid_until_ms == TEST_PIPELINE_POST_STOP_DEADLINE_MS);

    (void)memset(&update_advance, 0xA5, sizeof(update_advance));
    update_result = SafetyResultUpdatePublishCandidate_Commit(
        &pending->fixture.owner_context,
        pending->owner_state.binding.runtime_generation,
        &pending->owner_state,
        &pending->fixture.input_context,
        &pending->fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        &pending->fixture.session.config_snapshot,
        &pending->stable_state,
        &track_binding,
        &track_capability,
        gate,
        payload_slot,
        UINT64_C(1013),
        &prepared_update,
        &update_advance);
    TEST_CHECK(update_result ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_OK);
    TEST_CHECK(memcmp(
                   &update_advance.port_advance.published_content,
                   &track_binding.result_content,
                   sizeof(track_binding.result_content)) == 0);
    TEST_CHECK(memcmp(
                   &update_advance.port_advance.consumed_capability,
                   &track_capability,
                   sizeof(track_capability)) == 0);
    TEST_CHECK(update_advance.port_advance.owner_advance.next_state.binding
                   .runtime_generation ==
               (pending->owner_state.binding.runtime_generation +
                UINT64_C(1)));
    TEST_CHECK(update_advance.port_advance.owner_advance.next_state.runtime
                   .state == SAFETY_RUNTIME_STATE_TRACKING);
    TEST_CHECK(update_advance.port_advance.owner_advance.next_state.runtime
                   .result_published == 1U);
    TEST_CHECK(update_advance.port_advance.owner_advance.action.type ==
               SAFETY_RUNTIME_ACTION_NONE);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(
        &update_advance.port_advance.owner_advance.action_ticket,
        sizeof(update_advance.port_advance.owner_advance.action_ticket)));
    TEST_CHECK(update_advance.next_gate.gate_state ==
               (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN);
    TEST_CHECK(update_advance.next_gate.gate_epoch == gate->gate_epoch);
    TEST_CHECK(update_advance.next_gate.last_sample_counter == 46U);
    TEST_CHECK(update_advance.next_gate.last_payload_even_sequence == 4U);
    TEST_CHECK(update_advance.next_payload_slot.sequence == 4U);

    (void)memset(&replay_advance, 0xA5, sizeof(replay_advance));
    update_result = SafetyResultUpdatePublishCandidate_Commit(
        &pending->fixture.owner_context,
        pending->owner_state.binding.runtime_generation,
        &pending->owner_state,
        &pending->fixture.input_context,
        &pending->fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        &pending->fixture.session.config_snapshot,
        &pending->stable_state,
        &track_binding,
        &track_capability,
        gate,
        payload_slot,
        UINT64_C(1013),
        &prepared_update,
        &replay_advance);
    TEST_CHECK(update_result ==
               SAFETY_RESULT_UPDATE_PUBLISH_CANDIDATE_RESULT_CAPABILITY_REPLAYED);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(
        &replay_advance, sizeof(replay_advance)));
    handoff_decision =
        SafetyRuntimeFaultHandoffCandidate_RouteResultUpdatePublishResult(
            (uint32_t)update_result);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                   handoff_decision,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_UPDATE_PUBLISH,
                   (uint32_t)update_result,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_DEFINED_NONCOMMITTED,
                   SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL,
                   &replay_sink) == 0U);
    TEST_CHECK(replay_sink.call_count == 1U);

    pending->owner_state =
        update_advance.port_advance.owner_advance.next_state;
    *payload_slot = update_advance.next_payload_slot;
    *gate = update_advance.next_gate;
    (void)memset(&observation, 0, sizeof(observation));
    observation.gate_before = *gate;
    observation.sequence_before = payload_slot->sequence;
    observation.payload_snapshot = payload_slot->payload;
    observation.current_context = *gate_context;
    observation.now_ms = UINT64_C(1013);
    observation.sequence_after = payload_slot->sequence;
    observation.gate_after = *gate;
    (void)memset(&readback, 0xA5, sizeof(readback));
    TEST_CHECK(SafetyResultSnapshotCandidate_Read(
                   &observation,
                   &readback) ==
               SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_OK);
    TEST_CHECK(memcmp(
                   &readback,
                   &payload_slot->payload,
                   sizeof(readback)) == 0);
    TEST_CHECK(readback.metadata.sensor_sample_counter == 46U);
    TEST_CHECK(readback.metadata.committed_at_ms == UINT64_C(1013));
    TEST_CHECK(readback.metadata.valid_until_ms ==
               TEST_PIPELINE_POST_STOP_DEADLINE_MS);
    TEST_CHECK(memcmp(
                   &readback.content,
                   &pending->stable_content,
                   sizeof(readback.content)) == 0);
    TEST_CHECK(memcmp(
                   &readback,
                   first_snapshot,
                   sizeof(readback)) != 0);
    TEST_CHECK(!SafetyRuntimeResultBindingCandidate_IsValidForOwner(
        &pending->owner_state,
        &pending->fixture.input_context,
        &pending->fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        &track_binding));
    TEST_CHECK(pending->fault_handoff_sink.call_count == 0U);
    return 0U;
}

/* 验证 TRACK 离带先失效，关闭期间旧 payload 不可见，并可在新 epoch 再次发布。 */
static uint32_t TestSafetyInterfacePipeline_TrackInvalidateAndRepublish(
    TestSafetyInterfacePipelinePendingResult *pending,
    const SafetyResultGateCandidateContext *gate_context,
    SafetyResultGateCandidateState *gate,
    SafetyResultPayloadSeqlockCandidateSlot *payload_slot)
{
    TestSafetyInterfacePipelineFaultHandoffSink replay_sink = {0};
    SafetyInputAssembly assembly;
    SafetyRuntimeIngressCandidateSampleAdvance sample_advance;
    SafetyStableResultCandidateConsumption stable_consumption;
    SafetyResultPayloadSeqlockCandidateSlot payload_before_invalidate;
    SafetyRuntimeAction action;
    SafetyRuntimeOwnerCandidateActionTicket ticket;
    SafetyRuntimeOwnerCandidateActionTicket issued_ticket;
    SafetyRuntimeOwnerCandidateCompletionFact completion_fact = {0};
    SafetyRuntimeOwnerCandidateState cancel_owner;
    SafetyRuntimeOwnerCandidateAdvance cancel_advance;
    SafetyRuntimeEvent cancel_event = {0};
    SafetyResultGateCandidateInputIdentity input_identity = {0};
    SafetyResultGateCandidateState announced_gate;
    SafetyResultGateCandidateState cancel_gate;
    SafetyResultInvalidateCandidateAdvance invalidate_advance;
    SafetyResultInvalidateCandidateAdvance cancel_invalidate_advance;
    SafetyResultInvalidateCandidateAdvance retry_advance;
    SafetyResultInvalidateCandidateAdvance replay_advance;
    SafetyResultPayloadSeqlockCandidateSlot cancel_payload;
    SafetyStableResultCandidateState cancel_stable_state;
    SafetyRuntimeResultBindingCandidate binding;
    SafetyRuntimeResultPortCandidateCapability capability;
    SafetyResultPublishCandidatePrepared prepared_publish;
    SafetyResultPublishCandidateAdvance publish_advance;
    SafetyResultSnapshotCandidateReadObservation observation;
    SafetyResultSnapshotCandidateReadObservation cancel_observation;
    SafetyResultSnapshotCandidatePayload readback;
    SafetyResultSnapshotCandidatePayload cancel_readback;
    SafetyRuntimeFaultHandoffCandidateDecision handoff_decision;
    SafetyStableResultCandidateResult stable_result;
    SafetyResultGateCandidateResult gate_result;
    SafetyResultInvalidateCandidateResult invalidate_result;
    SafetyRuntimeOwnerCandidateResult cancel_owner_result;
    SafetyRuntimeResultBindingCandidateResult binding_result;
    SafetyRuntimeResultPortCandidateResult port_result;
    SafetyResultPublishCandidateResult publish_result;
    uint32_t gate_epoch_before;
    uint32_t helper_result;
    uint32_t sample_counter;

    TEST_CHECK(pending->owner_state.runtime.state ==
               SAFETY_RUNTIME_STATE_TRACKING);
    TEST_CHECK(pending->owner_state.runtime.result_published == 1U);
    TEST_CHECK(gate->gate_state ==
               (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN);
    TEST_CHECK(gate->last_sample_counter == 46U);
    TEST_CHECK(gate->last_payload_even_sequence == 4U);
    TEST_CHECK(payload_slot->sequence == 4U);
    gate_epoch_before = gate->gate_epoch;
    payload_before_invalidate = *payload_slot;

    assembly = TestSafetyInterfacePipeline_MakeAssembly(
        &pending->fixture,
        47U,
        pending->fixture.runtime_config.fixed_frequency
                .target_frequency_hz_x1000 +
            pending->fixture.runtime_config.fixed_frequency
                .deadband_hz_x1000 +
            1U,
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED,
        0U,
        UINT64_C(1014),
        true);
    TEST_CHECK(TestSafetyInterfacePipeline_BuildBoundInput(
                   &pending->fixture,
                   &assembly,
                   &pending->source_input,
                   &pending->position_value) == 0U);
    input_identity.context = *gate_context;
    input_identity.source_input_content_crc32c =
        pending->source_input.content_crc32c;
    input_identity.source_input_content_crc32c_inverse =
        pending->source_input.content_crc32c_inverse;
    input_identity.sensor_sample_counter =
        pending->source_input.sensor_sample_counter;
    gate_result = SafetyResultGateCandidate_AnnounceInputPending(
        gate,
        &input_identity,
        &announced_gate);
    TEST_CHECK(gate_result == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    *gate = announced_gate;
    TEST_CHECK(gate->gate_state ==
               (uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_INPUT_PENDING);
    TEST_CHECK(gate->pending_sensor_sample_counter == 47U);

    TEST_CHECK(TestSafetyInterfacePipeline_AdvanceBoundInput(
                   &pending->fixture,
                   &assembly,
                   &pending->owner_state,
                   &pending->fault_handoff_sink,
                   &action,
                   &ticket,
                   &pending->source_input,
                   &pending->position_value,
                   &sample_advance) == 0U);
    TEST_CHECK(sample_advance.observed_transition_valid == 1U);
    TEST_CHECK(sample_advance.observed_transition.transition.next_state
                   .last_sample_counter == 47U);
    TEST_CHECK(sample_advance.observed_transition.transition.next_state
                   .stable_sample_count == 0U);
    TEST_CHECK(sample_advance.observed_transition.transition.next_state
                   .result_valid == 0U);
    TEST_CHECK(action.type == SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE);
    TEST_CHECK(sample_advance.owner_advance.next_state.runtime.state ==
               SAFETY_RUNTIME_STATE_TRACKING);
    TEST_CHECK(sample_advance.owner_advance.next_state.runtime
                   .result_published == 0U);
    TEST_CHECK(sample_advance.owner_advance.next_state.runtime
                   .result_invalidation_required == 1U);

    (void)memset(&stable_consumption, 0xA5, sizeof(stable_consumption));
    stable_result = SafetyStableResultCandidate_ConsumeTransition(
        &pending->fixture.session.config_snapshot,
        &pending->source_input,
        assembly.context.assembled_at_ms,
        &pending->stable_state,
        &sample_advance.observed_transition,
        &stable_consumption);
    TEST_CHECK(stable_result ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);
    TEST_CHECK(stable_consumption.next_binding.last_consumed_sample_counter ==
               47U);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(
        &stable_consumption.content,
        sizeof(stable_consumption.content)));
    pending->stable_state = stable_consumption.next_binding;
    pending->owner_state = sample_advance.owner_advance.next_state;

    /*
     * 复制取消交叠分支：待决失效先完成 gate 关闭，再推进 EXITING owner。
     * 该分支不得改写主线，也不得重建 stable chain 或发布结果。
     */
    cancel_owner = pending->owner_state;
    cancel_gate = *gate;
    cancel_payload = *payload_slot;
    cancel_stable_state = pending->stable_state;
    cancel_event.type = SAFETY_RUNTIME_EVENT_CANCEL;
    cancel_event.now_ms = UINT64_C(1015);
    cancel_owner_result = SafetyRuntimeOwnerCandidate_Tick(
        &pending->fixture.owner_context,
        cancel_owner.binding.runtime_generation,
        &cancel_owner,
        &cancel_event,
        &cancel_advance);
    TEST_CHECK(cancel_owner_result ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK);
    TEST_CHECK(cancel_advance.action.type == SAFETY_RUNTIME_ACTION_NONE);
    TEST_CHECK(cancel_advance.next_state.runtime.state ==
               SAFETY_RUNTIME_STATE_EXITING);
    TEST_CHECK(cancel_advance.next_state.runtime.cancel_requested == 1U);
    TEST_CHECK(cancel_advance.next_state.runtime.pending_action ==
               SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE);
    TEST_CHECK(cancel_advance.next_state.runtime.result_invalidation_required ==
               1U);
    cancel_owner = cancel_advance.next_state;

    completion_fact.completed_at_ms = UINT64_C(1016);
    completion_fact.port_status =
        (uint32_t)SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    completion_fact.retry_generation = ticket.retry_generation;
    (void)memset(
        &cancel_invalidate_advance,
        0xA5,
        sizeof(cancel_invalidate_advance));
    invalidate_result = SafetyResultInvalidateCandidate_Apply(
        &pending->fixture.owner_context,
        cancel_owner.binding.runtime_generation,
        &cancel_owner,
        &ticket,
        &completion_fact,
        &cancel_gate,
        &cancel_invalidate_advance);
    TEST_CHECK(invalidate_result ==
               SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(cancel_invalidate_advance.next_gate.gate_state ==
               (uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_CONTEXT_CLOSED);
    TEST_CHECK(cancel_invalidate_advance.next_gate.gate_epoch ==
               (gate_epoch_before + 1U));

    cancel_gate = cancel_invalidate_advance.next_gate;
    TEST_CHECK(cancel_stable_state.closed_gate_epoch == gate_epoch_before);
    TEST_CHECK(cancel_stable_state.closed_gate_epoch != cancel_gate.gate_epoch);
    TEST_CHECK(memcmp(
                   &cancel_payload,
                   &payload_before_invalidate,
                   sizeof(cancel_payload)) == 0);
    (void)memset(&cancel_observation, 0, sizeof(cancel_observation));
    cancel_observation.gate_before = cancel_gate;
    cancel_observation.sequence_before = cancel_payload.sequence;
    cancel_observation.payload_snapshot = cancel_payload.payload;
    cancel_observation.current_context = *gate_context;
    cancel_observation.now_ms = UINT64_C(1016);
    cancel_observation.sequence_after = cancel_payload.sequence;
    cancel_observation.gate_after = cancel_gate;
    (void)memset(&cancel_readback, 0xA5, sizeof(cancel_readback));
    TEST_CHECK(SafetyResultSnapshotCandidate_Read(
                   &cancel_observation,
                   &cancel_readback) ==
               SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_SEQLOCK_REJECTED);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(
        &cancel_readback,
        sizeof(cancel_readback)));

    cancel_owner = cancel_invalidate_advance.owner_advance.next_state;
    TEST_CHECK(cancel_owner.runtime.state == SAFETY_RUNTIME_STATE_EXITING);
    TEST_CHECK(cancel_owner.runtime.cancel_requested == 1U);
    TEST_CHECK(cancel_owner.runtime.result_invalidation_required == 0U);
    TEST_CHECK(cancel_owner.runtime.pending_action ==
               SAFETY_RUNTIME_ACTION_SENSOR_STOP);
    TEST_CHECK(cancel_invalidate_advance.owner_advance.action.type ==
               SAFETY_RUNTIME_ACTION_SENSOR_STOP);
    TEST_CHECK(cancel_invalidate_advance.owner_advance.action_ticket.action_type ==
               (uint32_t)SAFETY_RUNTIME_ACTION_SENSOR_STOP);

    completion_fact.completed_at_ms = UINT64_C(1015);
    completion_fact.port_status =
        (uint32_t)SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    (void)memset(&invalidate_advance, 0xA5, sizeof(invalidate_advance));
    invalidate_result = SafetyResultInvalidateCandidate_Apply(
        &pending->fixture.owner_context,
        pending->owner_state.binding.runtime_generation,
        &pending->owner_state,
        &ticket,
        &completion_fact,
        gate,
        &invalidate_advance);
    TEST_CHECK(invalidate_result ==
               SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OK);
    handoff_decision =
        SafetyRuntimeFaultHandoffCandidate_RouteResultInvalidateResult(
            (uint32_t)invalidate_result);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                   handoff_decision,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_NORMAL,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_NONE,
                   (uint32_t)invalidate_result,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_NONE,
                   0U,
                   &pending->fault_handoff_sink) == 0U);
    TEST_CHECK(invalidate_advance.next_gate.gate_state ==
               (uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_CONTEXT_CLOSED);
    TEST_CHECK(invalidate_advance.next_gate.gate_epoch ==
               (gate_epoch_before + 1U));
    TEST_CHECK(invalidate_advance.next_gate.last_sample_counter == 47U);
    TEST_CHECK(invalidate_advance.next_gate.last_payload_even_sequence == 4U);
    TEST_CHECK(invalidate_advance.owner_advance.next_state.runtime.state ==
               SAFETY_RUNTIME_STATE_SEARCHING);
    TEST_CHECK(invalidate_advance.owner_advance.next_state.runtime
                   .result_invalidation_required == 0U);
    TEST_CHECK(invalidate_advance.owner_advance.action.type ==
               SAFETY_RUNTIME_ACTION_NONE);
    TEST_CHECK(memcmp(
                   payload_slot,
                   &payload_before_invalidate,
                   sizeof(*payload_slot)) == 0);

    /* 先采用 gate；同票据重试必须幂等，不能把 epoch 再推进一次。 */
    *gate = invalidate_advance.next_gate;
    (void)memset(&retry_advance, 0xA5, sizeof(retry_advance));
    invalidate_result = SafetyResultInvalidateCandidate_Apply(
        &pending->fixture.owner_context,
        pending->owner_state.binding.runtime_generation,
        &pending->owner_state,
        &ticket,
        &completion_fact,
        gate,
        &retry_advance);
    TEST_CHECK(invalidate_result ==
               SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(memcmp(
                   &retry_advance,
                   &invalidate_advance,
                   sizeof(retry_advance)) == 0);
    TEST_CHECK(retry_advance.next_gate.gate_epoch ==
               (gate_epoch_before + 1U));
    pending->owner_state = retry_advance.owner_advance.next_state;

    (void)memset(&observation, 0, sizeof(observation));
    observation.gate_before = *gate;
    observation.sequence_before = payload_slot->sequence;
    observation.payload_snapshot = payload_slot->payload;
    observation.current_context = *gate_context;
    observation.now_ms = UINT64_C(1015);
    observation.sequence_after = payload_slot->sequence;
    observation.gate_after = *gate;
    (void)memset(&readback, 0xA5, sizeof(readback));
    TEST_CHECK(SafetyResultSnapshotCandidate_Read(
                   &observation,
                   &readback) ==
               SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_SEQLOCK_REJECTED);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(
        &readback,
        sizeof(readback)));
    TEST_CHECK(pending->stable_state.closed_gate_epoch == gate_epoch_before);
    TEST_CHECK(pending->stable_state.closed_gate_epoch != gate->gate_epoch);

    /* owner 已采用后重放旧票据，实际失败码必须进入失效域交接。 */
    (void)memset(&replay_advance, 0xA5, sizeof(replay_advance));
    invalidate_result = SafetyResultInvalidateCandidate_Apply(
        &pending->fixture.owner_context,
        pending->owner_state.binding.runtime_generation,
        &pending->owner_state,
        &ticket,
        &completion_fact,
        gate,
        &replay_advance);
    TEST_CHECK(invalidate_result ==
               SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_COMPLETION_TICKET_MISMATCH);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(
        &replay_advance,
        sizeof(replay_advance)));
    handoff_decision =
        SafetyRuntimeFaultHandoffCandidate_RouteResultInvalidateResult(
            (uint32_t)invalidate_result);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                   handoff_decision,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_INVALIDATE,
                   (uint32_t)invalidate_result,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_DEFINED_NONCOMMITTED,
                   SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL,
                   &replay_sink) == 0U);

    /* 离带失效后重新运动、停稳，再以新 gate epoch 建立稳定链。 */
    assembly = TestSafetyInterfacePipeline_MakeAssembly(
        &pending->fixture,
        48U,
        pending->fixture.runtime_config.fixed_frequency
                .target_frequency_hz_x1000 +
            pending->fixture.runtime_config.fixed_frequency
                .deadband_hz_x1000 +
            1U,
        SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED,
        0U,
        UINT64_C(1016),
        false);
    TEST_CHECK(TestSafetyInterfacePipeline_ProjectAndTick(
                   &pending->fixture,
                   &assembly,
                   &pending->owner_state,
                   &pending->fault_handoff_sink,
                   &action,
                   &ticket,
                   &pending->source_input,
                   &pending->position_value,
                   &sample_advance) == 0U);
    TEST_CHECK(action.type == SAFETY_RUNTIME_ACTION_MOTION_MOVE);
    pending->owner_state = sample_advance.owner_advance.next_state;
    issued_ticket = ticket;
    helper_result = TestSafetyInterfacePipeline_CompleteAction(
        &pending->fixture.owner_context,
        &pending->owner_state,
        &issued_ticket,
        UINT64_C(1018),
        &pending->fault_handoff_sink,
        &action,
        &ticket);
    if (helper_result != 0U) {
        return helper_result;
    }

    assembly = TestSafetyInterfacePipeline_MakeAssembly(
        &pending->fixture,
        49U,
        pending->fixture.runtime_config.fixed_frequency
            .target_frequency_hz_x1000,
        (SafetyFixedFrequencyDirection)issued_ticket.direction,
        issued_ticket.speed_x100,
        UINT64_C(1019),
        false);
    TEST_CHECK(TestSafetyInterfacePipeline_ProjectAndTick(
                   &pending->fixture,
                   &assembly,
                   &pending->owner_state,
                   &pending->fault_handoff_sink,
                   &action,
                   &ticket,
                   &pending->source_input,
                   &pending->position_value,
                   &sample_advance) == 0U);
    TEST_CHECK(action.type == SAFETY_RUNTIME_ACTION_MOTION_STOP);
    pending->owner_state = sample_advance.owner_advance.next_state;
    issued_ticket = ticket;
    helper_result = TestSafetyInterfacePipeline_CompleteAction(
        &pending->fixture.owner_context,
        &pending->owner_state,
        &issued_ticket,
        UINT64_C(1021),
        &pending->fault_handoff_sink,
        &action,
        &ticket);
    if (helper_result != 0U) {
        return helper_result;
    }
    TEST_CHECK(pending->owner_state.runtime.state ==
               SAFETY_RUNTIME_STATE_SEARCHING);
    TEST_CHECK(SafetyStableResultCandidate_Init(
                   &pending->fixture.session.config_snapshot,
                   &pending->fixture.input_context,
                   gate->gate_epoch,
                   pending->fixture.runtime_config
                       .maximum_sample_counter_delta,
                   &pending->owner_state.runtime.fixed_frequency_state,
                   &pending->stable_state) ==
               SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);
    TEST_CHECK(pending->stable_state.closed_gate_epoch == gate->gate_epoch);
    TEST_CHECK(pending->stable_state.last_consumed_sample_counter == 49U);

    for (sample_counter = 50U; sample_counter <= 52U; sample_counter++) {
        assembly = TestSafetyInterfacePipeline_MakeAssembly(
            &pending->fixture,
            sample_counter,
            pending->fixture.runtime_config.fixed_frequency
                .target_frequency_hz_x1000,
            SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED,
            0U,
            UINT64_C(972) + (uint64_t)sample_counter,
            true);
        TestSafetyInterfacePipeline_SetPostStopBarrier(
            &assembly,
            49U,
            9004U,
            UINT64_C(1021),
            TEST_PIPELINE_POST_STOP_DEADLINE_MS);
        TEST_CHECK(TestSafetyInterfacePipeline_ProjectAndTick(
                       &pending->fixture,
                       &assembly,
                       &pending->owner_state,
                       &pending->fault_handoff_sink,
                       &action,
                       &ticket,
                       &pending->source_input,
                       &pending->position_value,
                       &sample_advance) == 0U);
        stable_result = SafetyStableResultCandidate_ConsumeTransition(
            &pending->fixture.session.config_snapshot,
            &pending->source_input,
            assembly.context.assembled_at_ms,
            &pending->stable_state,
            &sample_advance.observed_transition,
            &stable_consumption);
        if (sample_counter < 52U) {
            TEST_CHECK(action.type == SAFETY_RUNTIME_ACTION_NONE);
            TEST_CHECK(stable_result ==
                       SAFETY_STABLE_RESULT_CANDIDATE_RESULT_NO_CONTENT);
        } else {
            TEST_CHECK(action.type == SAFETY_RUNTIME_ACTION_RESULT_PUBLISH);
            TEST_CHECK(stable_result ==
                       SAFETY_STABLE_RESULT_CANDIDATE_RESULT_CONTENT_READY);
            pending->stable_content = stable_consumption.content;
        }
        pending->owner_state = sample_advance.owner_advance.next_state;
        pending->stable_state = stable_consumption.next_binding;
    }

    (void)memset(&binding, 0xA5, sizeof(binding));
    binding_result = SafetyRuntimeResultBindingCandidate_Prepare(
        &pending->owner_state,
        &ticket,
        &pending->source_input,
        &pending->fixture.input_context,
        &pending->fixture.position_contract,
        &pending->position_value,
        TEST_PIPELINE_POSITION_UNIT,
        gate->gate_epoch,
        &binding);
    TEST_CHECK(binding_result ==
               SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PREPARED_OK);
    (void)memset(&capability, 0xA5, sizeof(capability));
    port_result = SafetyRuntimeResultPortCandidate_IssueCapability(
        &pending->owner_state,
        &pending->fixture.input_context,
        &pending->fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        &binding,
        &capability);
    TEST_CHECK(port_result ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    publish_result = SafetyResultPublishCandidate_Prepare(
        &pending->fixture.owner_context,
        pending->owner_state.binding.runtime_generation,
        &pending->owner_state,
        &pending->fixture.input_context,
        &pending->fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        &pending->fixture.session.config_snapshot,
        &pending->stable_state,
        &binding,
        &capability,
        gate,
        payload_slot,
        UINT64_C(1025),
        &prepared_publish);
    TEST_CHECK(publish_result ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_OK);
    publish_result = SafetyResultPublishCandidate_Commit(
        &pending->fixture.owner_context,
        pending->owner_state.binding.runtime_generation,
        &pending->owner_state,
        &pending->fixture.input_context,
        &pending->fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        &pending->fixture.session.config_snapshot,
        &pending->stable_state,
        &binding,
        &capability,
        gate,
        payload_slot,
        UINT64_C(1025),
        &prepared_publish,
        &publish_advance);
    TEST_CHECK(publish_result ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_OK);
    TEST_CHECK(publish_advance.next_gate.gate_epoch == gate->gate_epoch);
    TEST_CHECK(publish_advance.next_gate.gate_state ==
               (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN);
    TEST_CHECK(publish_advance.next_gate.last_sample_counter == 52U);
    TEST_CHECK(publish_advance.next_payload_slot.sequence == 6U);
    TEST_CHECK(memcmp(
                   &publish_advance.next_payload_slot,
                   &payload_before_invalidate,
                   sizeof(publish_advance.next_payload_slot)) != 0);

    *payload_slot = publish_advance.next_payload_slot;
    *gate = publish_advance.next_gate;
    pending->owner_state =
        publish_advance.port_advance.owner_advance.next_state;
    TEST_CHECK(pending->owner_state.runtime.state ==
               SAFETY_RUNTIME_STATE_TRACKING);
    TEST_CHECK(pending->owner_state.runtime.result_published == 1U);
    (void)memset(&observation, 0, sizeof(observation));
    observation.gate_before = *gate;
    observation.sequence_before = payload_slot->sequence;
    observation.payload_snapshot = payload_slot->payload;
    observation.current_context = *gate_context;
    observation.now_ms = UINT64_C(1025);
    observation.sequence_after = payload_slot->sequence;
    observation.gate_after = *gate;
    (void)memset(&readback, 0xA5, sizeof(readback));
    TEST_CHECK(SafetyResultSnapshotCandidate_Read(
                   &observation,
                   &readback) ==
               SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_OK);
    TEST_CHECK(readback.metadata.sensor_sample_counter == 52U);
    TEST_CHECK(readback.metadata.gate_epoch == gate->gate_epoch);
    TEST_CHECK(memcmp(
                   &readback.content,
                   &pending->stable_content,
                   sizeof(readback.content)) == 0);
    TEST_CHECK(pending->fault_handoff_sink.call_count == 0U);
    TEST_CHECK(replay_sink.call_count == 1U);
    return 0U;
}

/*
 * 函数用途：把真实候选发布链得到的结果接入四路输出，并逐层破坏身份和有效性。
 * 调用场景：端到端用例取得发布与故障关闭观测后；不绕过既有协调器操纵结果门。
 * 关键约束：恶意重叠只验证拒绝，成功相邻使用真实结构成员；不触碰产品端口。
 */
static uint32_t TestSafetyInterfacePipeline_OutputBinding(
    const TestSafetyInterfacePipelinePendingResult *pending,
    const SafetyResultSnapshotCandidateReadObservation *observation,
    const SafetyResultSnapshotCandidateReadObservation *closed_observation)
{
    SafetyOutputBindingCandidateInput input = {0};
    SafetyOutputBindingCandidateInput changed;
    SafetyOutputBindingCandidateStatus status;
    SafetyOutputTargets targets;
    SafetyOutputRelayFeedback feedback;
    size_t index;
    uint32_t variant;
    union {
        SafetyOutputBindingCandidateInput input;
        SafetyOutputTargets output;
        uint32_t words[(sizeof(SafetyOutputBindingCandidateInput) +
                        sizeof(SafetyOutputTargets) + 8U) / sizeof(uint32_t)];
    } arena;
    unsigned char before[sizeof(arena)];
    struct {
        SafetyOutputBindingCandidateInput input;
        SafetyOutputTargets output;
    } adjacent;

    input.session = pending->fixture.session;
    input.timing_identity = pending->fixture.timing_identity;
    input.expected_position_unit_contract_id = TEST_PIPELINE_POSITION_UNIT;
    input.position_contract = pending->fixture.position_contract;
    input.position_value = pending->position_value;
    input.observation = *observation;
    input.history_context = observation->current_context;
    status = SafetyOutputBindingCandidate_BuildProcess(&input, &targets);
    TEST_CHECK(status.code == SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_OK);
    TEST_CHECK(status.source_detail == 0U);
    TEST_CHECK(status.target_status.code == SAFETY_OUTPUT_TARGETS_RESULT_OK);
    TEST_CHECK(targets.ao_participation == input.session.output_config.ao_participation);
    TEST_CHECK(targets.current_mA_x1000 ==
        ((targets.ao_participation == SAFETY_AO_PARTICIPATION_ENABLED) ? 8000U : 0U));
    /* 使用本次真实候选链生成的目标；这里的反馈是合成值，不是目标板回执。 */
    feedback = SafetyOutputTargets_CheckRelayFeedback(&targets, 15U, 0U, 15U);
    TEST_CHECK(feedback.code == SAFETY_OUTPUT_RELAY_FEEDBACK_MATCH);
    TEST_CHECK(feedback.expected_coil_high_mask == 0U);
    feedback = SafetyOutputTargets_CheckRelayFeedback(&targets, 7U, 8U, 15U);
    TEST_CHECK(feedback.code == SAFETY_OUTPUT_RELAY_FEEDBACK_MISMATCH);
    TEST_CHECK(feedback.mismatch_mask == 8U);
    for (index = 0U; index < SAFETY_OUTPUT_TARGETS_RELAY_COUNT; ++index) {
        TEST_CHECK(targets.relay[index].target == SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM);
        TEST_CHECK(targets.relay[index].active_mask ==
                   (SAFETY_RELAY_OUTPUT_HH_MASK | SAFETY_RELAY_OUTPUT_H_MASK));
    }

    /* AO 非零修正/阻尼原值可冻结；启用时未决 PROCESS 策略保持独立目标全零。 */
    for (variant = 0U; variant < 3U; ++variant) {
        const int32_t correction = (variant == 1U) ? 0 : -137;
        const uint32_t damping = (variant == 0U) ? 0U : 23U;

        changed = input;
        TEST_CHECK(TestSafetyInterfacePipeline_MakeSessionWithAoPolicy(
            false, 100U, 600U, input.session.output_config.ao_participation,
            correction, damping, &changed.session, &changed.timing_identity));
        TEST_CHECK(SafetySessionConfigCandidate_IsValidForIdentity(
            &changed.session, &changed.timing_identity));
        TEST_CHECK(changed.session.output_config.ao.current_correction_mA_x1000 == correction);
        TEST_CHECK(changed.session.output_config.ao.damping_x10_s == damping);
        (void)memset(&targets, 0xA5, sizeof(targets));
        status = SafetyOutputBindingCandidate_BuildProcess(&changed, &targets);
        if (input.session.output_config.ao_participation == SAFETY_AO_PARTICIPATION_ENABLED) {
            TEST_CHECK(status.code == SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_AO_POLICY_PENDING);
            TEST_CHECK(TestSafetyInterfacePipeline_IsZero(&targets, sizeof(targets)));
        } else {
            TEST_CHECK(status.code == SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_OK);
            TEST_CHECK(targets.ao_participation == SAFETY_AO_PARTICIPATION_DISABLED);
            TEST_CHECK(targets.current_mA_x1000 == 0U);
            for (index = 0U; index < SAFETY_OUTPUT_TARGETS_RELAY_COUNT; ++index) {
                TEST_CHECK(targets.relay[index].target == SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM);
            }
        }

        /* 策略未决不能掩盖四路 DO 必检输入；保留原 TARGETS_REJECTED 和准确通道。 */
        for (index = 0U; index < SAFETY_OUTPUT_TARGETS_RELAY_COUNT; ++index) {
            changed.previous_active_mask[index] = 16U;
            (void)memset(&targets, 0xA5, sizeof(targets));
            status = SafetyOutputBindingCandidate_BuildProcess(&changed, &targets);
            TEST_CHECK(status.code == SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_TARGETS_REJECTED);
            TEST_CHECK(status.target_status.code == SAFETY_OUTPUT_TARGETS_RESULT_RELAY_INVALID);
            TEST_CHECK(status.target_status.relay_channel == (uint32_t)index + 1U);
            TEST_CHECK(status.target_status.detail == (uint32_t)SAFETY_RELAY_OUTPUT_RESULT_STATE_INVALID);
            TEST_CHECK(TestSafetyInterfacePipeline_IsZero(&targets, sizeof(targets)));
            changed.previous_active_mask[index] = input.previous_active_mask[index];
        }
        changed.history_context.config_crc32c ^= 1U;
        (void)memset(&targets, 0xA5, sizeof(targets));
        status = SafetyOutputBindingCandidate_BuildProcess(&changed, &targets);
        TEST_CHECK(status.code == SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_CONTEXT_MISMATCH);
        TEST_CHECK(TestSafetyInterfacePipeline_IsZero(&targets, sizeof(targets)));
    }

    for (variant = 0U; variant < 17U; ++variant) {
        SafetyOutputBindingCandidateCode expected;

        changed = input;
        expected = SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_CONTEXT_MISMATCH;
        switch (variant) {
        case 0U:
            changed.session.output_config.ao.range_100_01mm += 1;
            expected = SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_SESSION_INVALID;
            break;
        case 1U:
            changed.timing_identity.profile_catalog_crc32 ^= 1U;
            expected = SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_SESSION_INVALID;
            break;
        case 2U:
            changed.observation.now_ms = changed.observation.payload_snapshot.metadata.valid_until_ms;
            expected = SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_RESULT_UNREADABLE;
            break;
        case 3U:
            changed.observation.sequence_after += 2U;
            expected = SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_RESULT_UNREADABLE;
            break;
        case 4U:
            changed.observation.gate_after.state_crc32c ^= 1U;
            expected = SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_RESULT_UNREADABLE;
            break;
        case 5U:
            changed.observation.payload_snapshot.content.content_crc32c ^= 1U;
            expected = SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_RESULT_UNREADABLE;
            break;
        case 6U:
            changed.history_context.boot_incarnation_id ^= UINT64_C(1);
            break;
        case 7U:
            changed.history_context.safety_session_epoch_id ^= UINT64_C(1);
            break;
        case 8U:
            changed.history_context.time_domain_id += 1U;
            break;
        case 9U:
            changed.history_context.config_generation += 1U;
            break;
        case 10U:
            changed.history_context.config_crc32c ^= 1U;
            break;
        case 11U:
            /* 重封一个仍自洽的新安全代次，不能把它与旧已发布结果组合。 */
            changed.session.safety_config_generation += 1U;
            changed.session.session_config_crc32c =
                SafetySessionConfigCandidate_CalculateCrc(&changed.session);
            changed.session.session_config_crc32c_inverse = ~changed.session.session_config_crc32c;
            TEST_CHECK(SafetySessionConfigCandidate_IsValidForIdentity(
                &changed.session, &changed.timing_identity));
            break;
        case 12U:
            changed.position_value.position_generation += 2U;
            changed.position_value.value_crc32c =
                SafetyPositionCoordinateCandidate_CalculateValueCrc(&changed.position_value);
            changed.position_value.value_crc32c_inverse = ~changed.position_value.value_crc32c;
            TEST_CHECK(SafetyPositionCoordinateCandidate_ValueMatches(
                &changed.position_contract, &changed.position_value));
            expected = SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_POSITION_MISMATCH;
            break;
        case 13U:
            changed.expected_position_unit_contract_id += 1U;
            expected = SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_POSITION_NOT_REPRESENTABLE;
            break;
        case 14U:
            changed.position_value.engineering_value += INT64_C(1);
            changed.position_value.value_crc32c =
                SafetyPositionCoordinateCandidate_CalculateValueCrc(&changed.position_value);
            changed.position_value.value_crc32c_inverse = ~changed.position_value.value_crc32c;
            expected = SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_POSITION_MISMATCH;
            break;
        case 15U:
            changed.position_contract.schema_version += 1U;
            expected = SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_POSITION_MISMATCH;
            break;
        default:
            TEST_CHECK(TestSafetyInterfacePipeline_MakeSession(
                true, 100U, 600U, input.session.output_config.ao_participation,
                &changed.session, &changed.timing_identity));
            TEST_CHECK(changed.session.safety_config_generation == input.session.safety_config_generation);
            TEST_CHECK(changed.session.config_snapshot.config_crc32c != input.session.config_snapshot.config_crc32c);
            break;
        }
        (void)memset(&targets, 0xA5, sizeof(targets));
        status = SafetyOutputBindingCandidate_BuildProcess(&changed, &targets);
        TEST_CHECK(status.code == expected);
        TEST_CHECK(TestSafetyInterfacePipeline_IsZero(&targets, sizeof(targets)));
        if (variant == 13U) {
            TEST_CHECK(status.source_detail ==
                       (uint32_t)SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_UNIT_CONTRACT_MISMATCH);
        }
    }
    changed = input;
    changed.observation.gate_after = closed_observation->gate_after;
    status = SafetyOutputBindingCandidate_BuildProcess(&changed, &targets);
    TEST_CHECK(status.code == SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_RESULT_UNREADABLE);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(&targets, sizeof(targets)));
    changed.observation = *closed_observation;
    status = SafetyOutputBindingCandidate_BuildProcess(&changed, &targets);
    TEST_CHECK(status.code == SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_RESULT_UNREADABLE);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(&targets, sizeof(targets)));
    changed = input;
    changed.observation.now_ms = changed.observation.payload_snapshot.metadata.valid_until_ms - UINT64_C(1);
    status = SafetyOutputBindingCandidate_BuildProcess(&changed, &targets);
    TEST_CHECK(status.code == SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_OK);
    for (index = 0U; index < SAFETY_OUTPUT_TARGETS_RELAY_COUNT; ++index) {
        changed = input;
        changed.previous_active_mask[index] = 16U;
        status = SafetyOutputBindingCandidate_BuildProcess(&changed, &targets);
        TEST_CHECK(status.code == SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_TARGETS_REJECTED);
        TEST_CHECK(status.target_status.code == SAFETY_OUTPUT_TARGETS_RESULT_RELAY_INVALID);
        TEST_CHECK(status.target_status.relay_channel == (uint32_t)index + 1U);
        TEST_CHECK(status.target_status.detail == (uint32_t)SAFETY_RELAY_OUTPUT_RESULT_STATE_INVALID);
        TEST_CHECK(TestSafetyInterfacePipeline_IsZero(&targets, sizeof(targets)));
    }

    for (index = 0U; index < sizeof(input) / sizeof(uint32_t); ++index) {
        (void)memset(&arena, 0x5A, sizeof(arena));
        (void)memcpy(before, &arena, sizeof(before));
        status = SafetyOutputBindingCandidate_BuildProcess(
            &arena.input, (SafetyOutputTargets *)&arena.words[index]);
        TEST_CHECK(status.code == SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_INVALID_ARGUMENT);
        TEST_CHECK(memcmp(before, &arena, sizeof(before)) == 0);
    }
    for (index = 2U; index < sizeof(targets) / sizeof(uint32_t); index += 2U) {
        (void)memset(&arena, 0x5A, sizeof(arena));
        (void)memcpy(before, &arena, sizeof(before));
        status = SafetyOutputBindingCandidate_BuildProcess(
            (const SafetyOutputBindingCandidateInput *)&arena.words[index], &arena.output);
        TEST_CHECK(status.code == SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_INVALID_ARGUMENT);
        TEST_CHECK(memcmp(before, &arena, sizeof(before)) == 0);
    }
    adjacent.input = input;
    status = SafetyOutputBindingCandidate_BuildProcess(&adjacent.input, &adjacent.output);
    TEST_CHECK(status.code == SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_OK);
    TEST_CHECK(adjacent.output.ao_participation == input.session.output_config.ao_participation);
    TEST_CHECK(adjacent.output.current_mA_x1000 ==
        ((input.session.output_config.ao_participation == SAFETY_AO_PARTICIPATION_ENABLED) ? 8000U : 0U));
    status = SafetyOutputBindingCandidate_BuildProcess(NULL, &targets);
    TEST_CHECK(status.code == SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_INVALID_ARGUMENT);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(&targets, sizeof(targets)));
    status = SafetyOutputBindingCandidate_BuildProcess(&input, NULL);
    TEST_CHECK(status.code == SAFETY_OUTPUT_BINDING_CANDIDATE_RESULT_INVALID_ARGUMENT);
    return 0U;
}

/* 验证从启动到首轮发布、TRACK 更新、失效及重发的完整方式 5 候选时序。 */
static uint32_t TestSafetyInterfacePipeline_EndToEnd(SafetyAoParticipation ao_participation)
{
    TestSafetyInterfacePipelinePendingResult pending;
    TestSafetyInterfacePipelineFaultHandoffSink replay_fault_sink = {0};
    SafetyRuntimeOwnerCandidateState fault_branch;
    SafetyRuntimeOwnerCandidateAdvance fault_advance;
    SafetyRuntimeEvent event = {0};
    SafetyRuntimeAction action;
    SafetyRuntimeOwnerCandidateActionTicket action_ticket;
    SafetyRuntimeResultBindingCandidate binding;
    SafetyRuntimeResultPortCandidateCapability capability;
    SafetyResultGateCandidateContext gate_context = {0};
    SafetyResultGateCandidateState gate;
    SafetyResultPayloadSeqlockCandidateSlot payload_slot;
    SafetyResultPublishCandidatePrepared prepared_publish;
    SafetyResultPublishCandidateAdvance publish_advance;
    SafetyResultPublishCandidateAdvance replay_advance;
    SafetyResultSnapshotCandidateReadObservation snapshot_observation;
    SafetyResultSnapshotCandidateReadObservation closed_snapshot_observation;
    SafetyResultSnapshotCandidatePayload snapshot;
    SafetyResultSnapshotCandidatePayload closed_snapshot;
    SafetyRuntimeFaultHandoffCandidateDecision handoff_decision;
    SafetyRuntimeFaultHandoffCandidateDecision committed_fault_decision;
    SafetyRuntimeFaultResultCloseCandidateAdvance fault_close_advance;
    SafetyRuntimeFaultResultCloseCandidateAdvance
        fault_close_advance_before_commit;
    SafetyRuntimeFaultResultCloseCandidateCommit fault_close_commit;
    SafetyRuntimeFaultResultCloseCandidateCommit fault_close_replay_commit;
    SafetyResultGateCandidateState open_gate_before_close;
    SafetyResultGateCandidateState committed_fault_gate;
    SafetyRuntimeOwnerCandidateState handoff_owner_state;
    SafetyRuntimeOwnerCandidateState handoff_owner_before;
    SafetyRuntimeOwnerCandidateAdvance handoff_owner_advance;
    SafetyRuntimeOwnerCandidateActionTicket handoff_trip_ticket;
    SafetyRuntimeOwnerCandidateCompletionFact handoff_completion_fact = {0};
    SafetyRuntimeResultBindingCandidateResult binding_result;
    SafetyRuntimeResultPortCandidateResult port_result;
    SafetyResultPublishCandidateResult publish_result;
    SafetyRuntimeOwnerCandidateResult owner_result;
    SafetyRuntimeOwnerCandidateResult handoff_owner_result;
    SafetyRuntimeOwnerCandidateCompletionResult handoff_completion_result;
    uint32_t pipeline_result;

    TEST_CHECK(TestSafetyInterfacePipeline_DriveToPendingResult(&pending, ao_participation) == 0U);
    fault_branch = pending.owner_state;
    (void)memset(&event, 0, sizeof(event));
    event.type = SAFETY_RUNTIME_EVENT_ACTION_COMPLETED;
    event.now_ms = UINT64_C(1011);
    event.action_id = pending.publish_action.action_id + 1U;
    event.action_type = pending.publish_action.type;
    event.port_status = SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    owner_result = SafetyRuntimeOwnerCandidate_Tick(
        &pending.fixture.owner_context,
        fault_branch.binding.runtime_generation,
        &fault_branch,
        &event,
        &fault_advance);
    handoff_decision = SafetyRuntimeFaultHandoffCandidate_RouteOwnerResult(
        (uint32_t)owner_result);
    TestSafetyInterfacePipeline_ConsumeFaultHandoff(
        handoff_decision,
        &pending.fault_handoff_sink);
    TEST_CHECK(owner_result ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED);
    TEST_CHECK(handoff_decision.route ==
               (uint32_t)
                   SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_COMMITTED_FAULT_LOCKED);
    fault_branch = fault_advance.next_state;
    TEST_CHECK(fault_branch.runtime.state ==
               SAFETY_RUNTIME_STATE_FAULT_LOCKED);
    TEST_CHECK(fault_advance.action.type == SAFETY_RUNTIME_ACTION_TRIP);

    (void)memset(&binding, 0xA5, sizeof(binding));
    binding_result = SafetyRuntimeResultBindingCandidate_Prepare(
        &pending.owner_state,
        &pending.publish_ticket,
        &pending.source_input,
        &pending.fixture.input_context,
        &pending.fixture.position_contract,
        &pending.position_value,
        TEST_PIPELINE_POSITION_UNIT,
        1U,
        &binding);
    handoff_decision =
        SafetyRuntimeFaultHandoffCandidate_RouteResultBindingResult(
            (uint32_t)binding_result);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                   handoff_decision,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_NORMAL,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_NONE,
                   (uint32_t)
                       SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_RESULT_PREPARED_OK,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_NONE,
                   0U,
                   &pending.fault_handoff_sink) == 0U);
    TEST_CHECK(binding.schema_version ==
               SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_SCHEMA_VERSION);
    TEST_CHECK(binding.struct_size ==
               SAFETY_RUNTIME_RESULT_BINDING_CANDIDATE_STRUCT_SIZE);
    TEST_CHECK(binding.prepared_owner_state_crc32c ==
               pending.owner_state.binding.state_crc32c);
    TEST_CHECK(binding.prepared_owner_state_crc32c_inverse ==
               pending.owner_state.binding.state_crc32c_inverse);
    TEST_CHECK(memcmp(
                   &binding.action_ticket,
                   &pending.publish_ticket,
                   sizeof(binding.action_ticket)) == 0);
    TEST_CHECK(SafetyResultContent_IsValid(
        &binding.result_content));
    TEST_CHECK(memcmp(
                   &binding.result_content,
                   &pending.stable_content,
                   sizeof(binding.result_content)) == 0);
    TEST_CHECK(binding.result_content.closed_gate_epoch == 1U);
    TEST_CHECK(pending.stable_state.closed_gate_epoch ==
               binding.result_content.closed_gate_epoch);
    TEST_CHECK(pending.stable_state.consume_deadline_ms ==
               binding.input_context.consume_deadline_ms);
    TEST_CHECK(memcmp(
                   &binding.result_content.source_input,
                   &pending.source_input,
                   sizeof(pending.source_input)) == 0);
    TEST_CHECK(memcmp(
                   &binding.position_value,
                   &pending.position_value,
                   sizeof(pending.position_value)) == 0);
    TEST_CHECK(memcmp(
                   &binding.input_context,
                   &pending.fixture.input_context,
                   sizeof(pending.fixture.input_context)) == 0);
    TEST_CHECK(pending.owner_state.runtime.result_published == 0U);

    TEST_CHECK(SafetyResultGateCandidate_Init(&gate) ==
               SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    gate_context.boot_incarnation_id =
        pending.fixture.owner_context.boot_incarnation_id;
    gate_context.safety_session_epoch_id =
        pending.fixture.owner_context.safety_session_epoch_id;
    gate_context.time_domain_id =
        pending.fixture.owner_context.time_domain_id;
    gate_context.config_generation =
        pending.fixture.owner_context.config_generation;
    gate_context.config_crc32c =
        pending.fixture.owner_context.config_crc32c;
    TEST_CHECK(SafetyResultGateCandidate_CloseForContext(
                   &gate,
                   &gate_context,
                   &gate) == SAFETY_RESULT_GATE_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&gate));
    TEST_CHECK(gate.gate_state ==
               (uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_CONTEXT_CLOSED);
    TEST_CHECK(gate.gate_epoch == pending.stable_state.closed_gate_epoch);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_Init(&payload_slot) ==
               SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_RESULT_OK);
    TEST_CHECK(SafetyResultPayloadSeqlockCandidate_IsValid(&payload_slot));
    TEST_CHECK(payload_slot.state ==
               (uint32_t)
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_EMPTY);
    TEST_CHECK(payload_slot.sequence == 0U);

    SafetyRuntimeResultPortCandidate_ValidationReset();
    port_result = SafetyRuntimeResultPortCandidate_Init(
        TEST_PIPELINE_RESULT_PORT_INCARNATION);
    handoff_decision =
        SafetyRuntimeFaultHandoffCandidate_RouteResultPortResult(
            (uint32_t)port_result);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                   handoff_decision,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_NORMAL,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_NONE,
                   (uint32_t)port_result,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_NONE,
                   0U,
                   &pending.fault_handoff_sink) == 0U);
    (void)memset(&capability, 0xA5, sizeof(capability));
    port_result = SafetyRuntimeResultPortCandidate_IssueCapability(
        &pending.owner_state,
        &pending.fixture.input_context,
        &pending.fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        &binding,
        &capability);
    handoff_decision =
        SafetyRuntimeFaultHandoffCandidate_RouteResultPortResult(
            (uint32_t)port_result);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                   handoff_decision,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_NORMAL,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_NONE,
                   (uint32_t)port_result,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_NONE,
                   0U,
                   &pending.fault_handoff_sink) == 0U);
    TEST_CHECK(capability.type ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_CAPABILITY_TYPE_RESULT_PUBLISH);
    TEST_CHECK(capability.slot ==
               SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_SINGLE_SLOT);

    (void)memset(&prepared_publish, 0xA5, sizeof(prepared_publish));
    publish_result = SafetyResultPublishCandidate_Prepare(
        &pending.fixture.owner_context,
        pending.owner_state.binding.runtime_generation,
        &pending.owner_state,
        &pending.fixture.input_context,
        &pending.fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        &pending.fixture.session.config_snapshot,
        &pending.stable_state,
        &binding,
        &capability,
        &gate,
        &payload_slot,
        UINT64_C(1011),
        &prepared_publish);
    TEST_CHECK(publish_result ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_OK);
    TEST_CHECK(pending.owner_state.runtime.result_published == 0U);
    TEST_CHECK(gate.gate_state ==
               (uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_CONTEXT_CLOSED);
    TEST_CHECK(payload_slot.state ==
               (uint32_t)
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_EMPTY);

    (void)memset(&publish_advance, 0xA5, sizeof(publish_advance));
    publish_result = SafetyResultPublishCandidate_Commit(
        &pending.fixture.owner_context,
        pending.owner_state.binding.runtime_generation,
        &pending.owner_state,
        &pending.fixture.input_context,
        &pending.fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        &pending.fixture.session.config_snapshot,
        &pending.stable_state,
        &binding,
        &capability,
        &gate,
        &payload_slot,
        UINT64_C(1011),
        &prepared_publish,
        &publish_advance);
    TEST_CHECK(publish_result ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_OK);
    handoff_decision =
        SafetyRuntimeFaultHandoffCandidate_RouteResultPortResult(
            (uint32_t)SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                   handoff_decision,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_NORMAL,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_NONE,
                   (uint32_t)
                       SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_OK,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_NONE,
                   0U,
                   &pending.fault_handoff_sink) == 0U);
    TEST_CHECK(memcmp(
                   &publish_advance.port_advance.published_content,
                   &binding.result_content,
                   sizeof(binding.result_content)) == 0);
    TEST_CHECK(memcmp(
                   &publish_advance.port_advance.consumed_capability,
                   &capability,
                   sizeof(capability)) == 0);
    TEST_CHECK(publish_advance.next_gate.gate_state ==
               (uint32_t)SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_OPEN);
    TEST_CHECK(publish_advance.next_payload_slot.state ==
               (uint32_t)
                   SAFETY_RESULT_PAYLOAD_SEQLOCK_CANDIDATE_STATE_COMMITTED);
    TEST_CHECK(publish_advance.next_gate.last_payload_even_sequence ==
               publish_advance.next_payload_slot.sequence);
    TEST_CHECK(publish_advance.next_payload_slot.payload.metadata.gate_epoch ==
               publish_advance.next_gate.gate_epoch);

    (void)memset(&snapshot_observation, 0, sizeof(snapshot_observation));
    snapshot_observation.gate_before = publish_advance.next_gate;
    snapshot_observation.sequence_before =
        publish_advance.next_payload_slot.sequence;
    snapshot_observation.payload_snapshot =
        publish_advance.next_payload_slot.payload;
    snapshot_observation.current_context = gate_context;
    snapshot_observation.now_ms = UINT64_C(1011);
    snapshot_observation.sequence_after =
        publish_advance.next_payload_slot.sequence;
    snapshot_observation.gate_after = publish_advance.next_gate;
    (void)memset(&snapshot, 0, sizeof(snapshot));
    TEST_CHECK(SafetyResultSnapshotCandidate_Read(
                   &snapshot_observation,
                   &snapshot) == SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_OK);
    TEST_CHECK(memcmp(
                   &snapshot,
                   &publish_advance.next_payload_slot.payload,
                   sizeof(snapshot)) == 0);
    TEST_CHECK(memcmp(
                   &snapshot.content,
                   &binding.result_content,
                   sizeof(snapshot.content)) == 0);

    (void)memset(&replay_advance, 0xA5, sizeof(replay_advance));
    publish_result = SafetyResultPublishCandidate_Commit(
        &pending.fixture.owner_context,
        pending.owner_state.binding.runtime_generation,
        &pending.owner_state,
        &pending.fixture.input_context,
        &pending.fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        &pending.fixture.session.config_snapshot,
        &pending.stable_state,
        &binding,
        &capability,
        &gate,
        &payload_slot,
        UINT64_C(1011),
        &prepared_publish,
        &replay_advance);
    TEST_CHECK(publish_result ==
               SAFETY_RESULT_PUBLISH_CANDIDATE_RESULT_PREPARED_MISMATCH);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(
        &replay_advance, sizeof(replay_advance)));
    /* 协调器先拒绝重放；底层 replay 码的故障交接策略保持独立验证。 */
    handoff_decision =
        SafetyRuntimeFaultHandoffCandidate_RouteResultPortResult(
            (uint32_t)
                SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_CAPABILITY_REPLAYED);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                   handoff_decision,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_PORT,
                   (uint32_t)
                       SAFETY_RUNTIME_RESULT_PORT_CANDIDATE_RESULT_CAPABILITY_REPLAYED,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_DEFINED_NONCOMMITTED,
                   SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL,
                   &replay_fault_sink) == 0U);
    TEST_CHECK(replay_fault_sink.call_count == 1U);

    /* 故障交接先准备关闭值，再由调用方显式采用 host-only 提交输出。 */
    open_gate_before_close = publish_advance.next_gate;
    (void)memset(&fault_close_advance, 0xA5, sizeof(fault_close_advance));
    TEST_CHECK(SafetyRuntimeFaultResultCloseCandidate_Apply(
                   handoff_decision,
                   &publish_advance.next_gate,
                   &fault_close_advance) ==
               SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_TRIP_CLOSED);
    TEST_CHECK(memcmp(
                   &publish_advance.next_gate,
                   &open_gate_before_close,
                   sizeof(open_gate_before_close)) == 0);
    TEST_CHECK(memcmp(
                   &fault_close_advance.source_decision,
                   &handoff_decision,
                   sizeof(handoff_decision)) == 0);
    TEST_CHECK(fault_close_advance.decision_validation ==
               (uint32_t)
                   SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_DECISION_VALIDATION_CANONICAL_HANDOFF);
    TEST_CHECK(fault_close_advance.modeled_prepared_obligations ==
               SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_MODELED_PREPARED_OBLIGATIONS);
    TEST_CHECK(fault_close_advance.pending_obligations ==
               SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_PENDING_OBLIGATIONS);
    TEST_CHECK(memcmp(
                   &fault_close_advance.source_gate,
                   &open_gate_before_close,
                   sizeof(open_gate_before_close)) == 0);
    TEST_CHECK(fault_close_advance.next_gate.gate_state ==
               (uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TRIP_CLOSED);
    TEST_CHECK(SafetyResultGateCandidate_IsValid(
        &fault_close_advance.next_gate));

    fault_close_advance_before_commit = fault_close_advance;
    (void)memset(&fault_close_commit, 0xA5, sizeof(fault_close_commit));
    TEST_CHECK(SafetyRuntimeFaultResultCloseCandidate_Commit(
                   &publish_advance.next_gate,
                   &fault_close_advance,
                   &fault_close_commit) ==
               SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_COMMITTED_TRIP_CLOSED);
    TEST_CHECK(memcmp(
                   &publish_advance.next_gate,
                   &open_gate_before_close,
                   sizeof(open_gate_before_close)) == 0);
    TEST_CHECK(memcmp(
                   &fault_close_advance,
                   &fault_close_advance_before_commit,
                   sizeof(fault_close_advance)) == 0);
    TEST_CHECK(fault_close_commit.committed_obligations ==
               SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_COMMITTED_OBLIGATIONS);
    TEST_CHECK(fault_close_commit.pending_obligations ==
               SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_COMMITTED_PENDING_OBLIGATIONS);
    TEST_CHECK(fault_close_commit.reserved_zero == 0U);
    committed_fault_gate = fault_close_commit.next_gate;
    TEST_CHECK(SafetyResultGateCandidate_IsValid(&committed_fault_gate));
    TEST_CHECK(committed_fault_gate.gate_state ==
               (uint32_t)
                   SAFETY_RESULT_GATE_CANDIDATE_GATE_STATE_TRIP_CLOSED);

    (void)memset(
        &fault_close_replay_commit,
        0xA5,
        sizeof(fault_close_replay_commit));
    TEST_CHECK(SafetyRuntimeFaultResultCloseCandidate_Commit(
                   &committed_fault_gate,
                   &fault_close_advance,
                   &fault_close_replay_commit) ==
               SAFETY_RUNTIME_FAULT_RESULT_CLOSE_CANDIDATE_RESULT_PREPARED_MISMATCH);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(
        &fault_close_replay_commit,
        sizeof(fault_close_replay_commit)));

    (void)memset(
        &closed_snapshot_observation,
        0,
        sizeof(closed_snapshot_observation));
    closed_snapshot_observation.gate_before = committed_fault_gate;
    closed_snapshot_observation.sequence_before =
        publish_advance.next_payload_slot.sequence;
    closed_snapshot_observation.payload_snapshot =
        publish_advance.next_payload_slot.payload;
    closed_snapshot_observation.current_context = gate_context;
    closed_snapshot_observation.now_ms = UINT64_C(1011);
    closed_snapshot_observation.sequence_after =
        publish_advance.next_payload_slot.sequence;
    closed_snapshot_observation.gate_after = committed_fault_gate;
    (void)memset(&closed_snapshot, 0xA5, sizeof(closed_snapshot));
    TEST_CHECK(SafetyResultSnapshotCandidate_Read(
                   &closed_snapshot_observation,
                   &closed_snapshot) ==
               SAFETY_RESULT_SNAPSHOT_CANDIDATE_RESULT_SEQLOCK_REJECTED);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(
        &closed_snapshot, sizeof(closed_snapshot)));

    pipeline_result = TestSafetyInterfacePipeline_OutputBinding(
        &pending, &snapshot_observation, &closed_snapshot_observation);
    if (pipeline_result != 0U) {
        return pipeline_result;
    }

    /*
     * 复用现有 owner 外部故障入口，只在独立分支形成 FAULT_LOCKED/TRIP。
     * 合成故障码不定义产品映射；完整来源仍由 handoff decision 保留。
     */
    handoff_owner_state =
        publish_advance.port_advance.owner_advance.next_state;
    handoff_owner_before = handoff_owner_state;
    (void)memset(&event, 0, sizeof(event));
    event.type = SAFETY_RUNTIME_EVENT_EXTERNAL_FAULT;
    event.now_ms = UINT64_C(1012);
    event.external_fault_code = TEST_PIPELINE_SYNTHETIC_EXTERNAL_FAULT_CODE;
    (void)memset(
        &handoff_owner_advance, 0xA5, sizeof(handoff_owner_advance));
    handoff_owner_result = SafetyRuntimeOwnerCandidate_Tick(
        &pending.fixture.owner_context,
        handoff_owner_state.binding.runtime_generation,
        &handoff_owner_state,
        &event,
        &handoff_owner_advance);
    TEST_CHECK(handoff_owner_result ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED);
    TEST_CHECK(memcmp(
                   &handoff_owner_state,
                   &handoff_owner_before,
                   sizeof(handoff_owner_before)) == 0);
    TEST_CHECK(handoff_owner_advance.next_state.runtime.state ==
               SAFETY_RUNTIME_STATE_FAULT_LOCKED);
    TEST_CHECK(handoff_owner_advance.next_state.runtime.fault_reason ==
               SAFETY_RUNTIME_FAULT_EXTERNAL);
    TEST_CHECK(handoff_owner_advance.next_state.runtime.result_published == 0U);
    TEST_CHECK(handoff_owner_advance.next_state.runtime.external_fault_code ==
               TEST_PIPELINE_SYNTHETIC_EXTERNAL_FAULT_CODE);
    TEST_CHECK(handoff_owner_advance.action.type ==
               SAFETY_RUNTIME_ACTION_TRIP);
    TEST_CHECK(handoff_owner_advance.action.fault_reason ==
               SAFETY_RUNTIME_FAULT_EXTERNAL);
    TEST_CHECK(handoff_owner_advance.action.external_fault_code ==
               TEST_PIPELINE_SYNTHETIC_EXTERNAL_FAULT_CODE);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(
        &handoff_owner_advance.observation,
        sizeof(handoff_owner_advance.observation)));
    committed_fault_decision =
        SafetyRuntimeFaultHandoffCandidate_RouteOwnerResult(
            (uint32_t)handoff_owner_result);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                   committed_fault_decision,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_COMMITTED_FAULT_LOCKED,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_NONE,
                   (uint32_t)
                       SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_NONE,
                   0U,
                   &replay_fault_sink) == 0U);
    TEST_CHECK(replay_fault_sink.call_count == 1U);

    /*
     * 故障锁定只保留首个根因；后续故障和恢复事件都不得解除锁存。
     * 两个事件继续作用于独立 owner 分支，不改变主成功链。
     */
    handoff_owner_state = handoff_owner_advance.next_state;
    handoff_owner_before = handoff_owner_state;
    (void)memset(&event, 0, sizeof(event));
    event.type = SAFETY_RUNTIME_EVENT_EXTERNAL_FAULT;
    event.now_ms = UINT64_C(1013);
    event.external_fault_code =
        TEST_PIPELINE_SECOND_SYNTHETIC_EXTERNAL_FAULT_CODE;
    (void)memset(
        &handoff_owner_advance, 0xA5, sizeof(handoff_owner_advance));
    handoff_owner_result = SafetyRuntimeOwnerCandidate_Tick(
        &pending.fixture.owner_context,
        handoff_owner_state.binding.runtime_generation,
        &handoff_owner_state,
        &event,
        &handoff_owner_advance);
    TEST_CHECK(handoff_owner_result ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED);
    TEST_CHECK(memcmp(
                   &handoff_owner_state,
                   &handoff_owner_before,
                   sizeof(handoff_owner_before)) == 0);
    TEST_CHECK(handoff_owner_advance.next_state.runtime.state ==
               SAFETY_RUNTIME_STATE_FAULT_LOCKED);
    TEST_CHECK(handoff_owner_advance.next_state.runtime.fault_reason ==
               SAFETY_RUNTIME_FAULT_EXTERNAL);
    TEST_CHECK(handoff_owner_advance.next_state.runtime.external_fault_code ==
               TEST_PIPELINE_SYNTHETIC_EXTERNAL_FAULT_CODE);
    TEST_CHECK(handoff_owner_advance.next_state.runtime.pending_action ==
               SAFETY_RUNTIME_ACTION_TRIP);
    TEST_CHECK(handoff_owner_advance.action.type ==
               SAFETY_RUNTIME_ACTION_TRIP);
    TEST_CHECK(handoff_owner_advance.action.action_id == UINT32_MAX);
    TEST_CHECK(handoff_owner_advance.action.fault_reason ==
               SAFETY_RUNTIME_FAULT_EXTERNAL);
    TEST_CHECK(handoff_owner_advance.action.external_fault_code ==
               TEST_PIPELINE_SYNTHETIC_EXTERNAL_FAULT_CODE);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(
        &handoff_owner_advance.observation,
        sizeof(handoff_owner_advance.observation)));
    TEST_CHECK(SafetyRuntimeOwnerCandidate_ValidatePendingActionTicket(
                   &handoff_owner_advance.next_state,
                   &handoff_owner_advance.action_ticket) ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK);

    /*
     * 成功 TRIP 回执只清除待决动作，不能解除故障锁存或改写首故障。
     * completion 仍经既有分类边界处理，且不触发新的故障交接。
     */
    handoff_trip_ticket = handoff_owner_advance.action_ticket;
    handoff_owner_state = handoff_owner_advance.next_state;
    handoff_owner_before = handoff_owner_state;
    (void)memset(
        &handoff_completion_fact, 0, sizeof(handoff_completion_fact));
    handoff_completion_fact.completed_at_ms = UINT64_C(1014);
    handoff_completion_fact.port_status =
        (uint32_t)SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    handoff_completion_fact.retry_generation =
        handoff_trip_ticket.retry_generation;
    (void)memset(&event, 0xA5, sizeof(event));
    handoff_completion_result =
        SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
            &handoff_owner_state,
            &handoff_trip_ticket,
            &handoff_completion_fact,
            &event);
    handoff_decision =
        SafetyRuntimeFaultHandoffCandidate_RouteCompletionResult(
            (uint32_t)handoff_completion_result);
    TEST_CHECK(TestSafetyInterfacePipeline_CheckFaultHandoffDecision(
                   handoff_decision,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_NORMAL,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_NONE,
                   (uint32_t)
                       SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK,
                   (uint32_t)
                       SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_NONE,
                   0U,
                   &replay_fault_sink) == 0U);
    TEST_CHECK(replay_fault_sink.call_count == 1U);
    (void)memset(
        &handoff_owner_advance, 0xA5, sizeof(handoff_owner_advance));
    handoff_owner_result = SafetyRuntimeOwnerCandidate_Tick(
        &pending.fixture.owner_context,
        handoff_owner_state.binding.runtime_generation,
        &handoff_owner_state,
        &event,
        &handoff_owner_advance);
    TEST_CHECK(handoff_owner_result ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED);
    TEST_CHECK(memcmp(
                   &handoff_owner_state,
                   &handoff_owner_before,
                   sizeof(handoff_owner_before)) == 0);
    TEST_CHECK(handoff_owner_advance.next_state.runtime.state ==
               SAFETY_RUNTIME_STATE_FAULT_LOCKED);
    TEST_CHECK(handoff_owner_advance.next_state.runtime.fault_reason ==
               SAFETY_RUNTIME_FAULT_EXTERNAL);
    TEST_CHECK(handoff_owner_advance.next_state.runtime.external_fault_code ==
               TEST_PIPELINE_SYNTHETIC_EXTERNAL_FAULT_CODE);
    TEST_CHECK(handoff_owner_advance.next_state.runtime.pending_action ==
               SAFETY_RUNTIME_ACTION_NONE);
    TEST_CHECK(handoff_owner_advance.action.type ==
               SAFETY_RUNTIME_ACTION_NONE);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(
        &handoff_owner_advance.observation,
        sizeof(handoff_owner_advance.observation)));
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(
        &handoff_owner_advance.action_ticket,
        sizeof(handoff_owner_advance.action_ticket)));

    /* TRIP 已完成后，伪造或陈旧恢复事件仍不得回到普通态。 */
    handoff_owner_state = handoff_owner_advance.next_state;
    handoff_owner_before = handoff_owner_state;
    (void)memset(&event, 0, sizeof(event));
    event.type = SAFETY_RUNTIME_EVENT_RESTORE_COMMITTED;
    event.now_ms = UINT64_C(1015);
    event.action_id = UINT32_C(1);
    (void)memset(
        &handoff_owner_advance, 0xA5, sizeof(handoff_owner_advance));
    handoff_owner_result = SafetyRuntimeOwnerCandidate_Tick(
        &pending.fixture.owner_context,
        handoff_owner_state.binding.runtime_generation,
        &handoff_owner_state,
        &event,
        &handoff_owner_advance);
    TEST_CHECK(handoff_owner_result ==
               SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED);
    TEST_CHECK(memcmp(
                   &handoff_owner_state,
                   &handoff_owner_before,
                   sizeof(handoff_owner_before)) == 0);
    TEST_CHECK(handoff_owner_advance.next_state.runtime.state ==
               SAFETY_RUNTIME_STATE_FAULT_LOCKED);
    TEST_CHECK(handoff_owner_advance.next_state.runtime.fault_reason ==
               SAFETY_RUNTIME_FAULT_EXTERNAL);
    TEST_CHECK(handoff_owner_advance.next_state.runtime.external_fault_code ==
               TEST_PIPELINE_SYNTHETIC_EXTERNAL_FAULT_CODE);
    TEST_CHECK(handoff_owner_advance.next_state.runtime.pending_action ==
               SAFETY_RUNTIME_ACTION_NONE);
    TEST_CHECK(handoff_owner_advance.action.type ==
               SAFETY_RUNTIME_ACTION_NONE);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(
        &handoff_owner_advance.observation,
        sizeof(handoff_owner_advance.observation)));
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(
        &handoff_owner_advance.action_ticket,
        sizeof(handoff_owner_advance.action_ticket)));

    pending.owner_state = publish_advance.port_advance.owner_advance.next_state;
    action = publish_advance.port_advance.owner_advance.action;
    action_ticket = publish_advance.port_advance.owner_advance.action_ticket;
    TEST_CHECK(action.type == SAFETY_RUNTIME_ACTION_NONE);
    TEST_CHECK(TestSafetyInterfacePipeline_IsZero(
        &action_ticket, sizeof(action_ticket)));
    TEST_CHECK(pending.owner_state.runtime.state ==
               SAFETY_RUNTIME_STATE_TRACKING);
    TEST_CHECK(pending.owner_state.runtime.result_published == 1U);
    TEST_CHECK(!SafetyRuntimeResultBindingCandidate_IsValidForOwner(
        &pending.owner_state,
        &pending.fixture.input_context,
        &pending.fixture.position_contract,
        TEST_PIPELINE_POSITION_UNIT,
        &binding));
    gate = publish_advance.next_gate;
    payload_slot = publish_advance.next_payload_slot;
    TEST_CHECK(TestSafetyInterfacePipeline_TrackUpdate(
                   &pending,
                   &gate_context,
                   &gate,
                   &payload_slot,
                   &capability,
                   &snapshot) == 0U);
    pipeline_result = TestSafetyInterfacePipeline_TrackInvalidateAndRepublish(
        &pending,
        &gate_context,
        &gate,
        &payload_slot);
    if (pipeline_result != 0U) {
        return pipeline_result;
    }
    TEST_CHECK(pending.fault_handoff_sink.call_count == 0U);
    return 0U;
}

/* 依次执行投影合同、负向边界、故障交接分类和完整候选流水线。 */
int main(void)
{
    uint32_t result;

    result = TestSafetyInterfacePipeline_ConfigProjection();
    if (result == 0U) {
        result = TestSafetyInterfacePipeline_IndependentGenerationStart();
    }
    if (result == 0U) {
        result = TestSafetyInterfacePipeline_OverlapGate();
    }
    if (result == 0U) {
        result = TestSafetyInterfacePipeline_ProjectionAgeRecalculation();
    }
    if (result == 0U) {
        result = TestSafetyInterfacePipeline_ProjectionFailures();
    }
    if (result == 0U) {
        result = TestSafetyInterfacePipeline_PostStopBoundary();
    }
    if (result == 0U) {
        result = TestSafetyInterfacePipeline_IngressFailures();
    }
    if (result == 0U) {
        result = TestSafetyInterfacePipeline_FaultHandoffRouting();
    }
    if (result == 0U) {
        result = TestSafetyInterfacePipeline_ResultBindingFailures();
    }
    if (result == 0U) {
        result = TestSafetyInterfacePipeline_ResultBindingValidation();
    }
    if (result == 0U) {
        result = TestSafetyInterfacePipeline_ResultPrepareAliases();
    }
    if (result == 0U) {
        result = TestSafetyInterfacePipeline_ResultValidateAliases();
    }
    if (result == 0U) {
        result = TestSafetyInterfacePipeline_EndToEnd(SAFETY_AO_PARTICIPATION_ENABLED);
    }
    if (result == 0U) {
        result = TestSafetyInterfacePipeline_EndToEnd(SAFETY_AO_PARTICIPATION_DISABLED);
    }

    return (result == 0U) ? 0 : (int)result;
}
