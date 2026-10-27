/*
 * 模块职责：定义主机候选验证使用的运行核单一所有者和代际绑定接口。
 * 数据边界：把一份 SafetyRuntime 与调用方提供的会话身份绑定为完整值对象。
 * 集成边界：本接口不属于产品 Public ABI，不提供不可回滚身份来源或产品运行许可。
 */
#ifndef SAFETY_RUNTIME_OWNER_CANDIDATE_H_
#define SAFETY_RUNTIME_OWNER_CANDIDATE_H_

#include <stdint.h>

#include "safety_runtime_internal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 主机候选运行态所有者结构版本和固定布局。 */
#define SAFETY_RUNTIME_OWNER_CANDIDATE_SCHEMA_VERSION 1UL
#define SAFETY_RUNTIME_OWNER_CANDIDATE_CONTEXT_SIZE 32UL
#define SAFETY_RUNTIME_OWNER_CANDIDATE_BINDING_SIZE 64UL
#define SAFETY_RUNTIME_OWNER_CANDIDATE_ACTION_TICKET_SCHEMA_VERSION 2UL
#define SAFETY_RUNTIME_OWNER_CANDIDATE_ACTION_TICKET_SIZE 112UL
#define SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_FACT_SIZE 48UL

/* 防御性终点在产品可达域外；正式准入必须证明单会话 Tick 上界。 */
#define SAFETY_RUNTIME_OWNER_CANDIDATE_INITIAL_GENERATION UINT64_C(1)
#define SAFETY_RUNTIME_OWNER_CANDIDATE_RESERVED_GENERATION \
    (UINT64_MAX - UINT64_C(1))
#define SAFETY_RUNTIME_OWNER_CANDIDATE_MAX_NORMAL_GENERATION \
    (SAFETY_RUNTIME_OWNER_CANDIDATE_RESERVED_GENERATION - UINT64_C(1))

/* 每个逻辑动作的真实端口尝试从 1 开始，两个高端值均保留。 */
#define SAFETY_RUNTIME_OWNER_CANDIDATE_INITIAL_RETRY_GENERATION UINT32_C(1)
#define SAFETY_RUNTIME_OWNER_CANDIDATE_RESERVED_RETRY_GENERATION \
    (UINT32_MAX - UINT32_C(1))
#define SAFETY_RUNTIME_OWNER_CANDIDATE_MAX_NORMAL_RETRY_GENERATION \
    (SAFETY_RUNTIME_OWNER_CANDIDATE_RESERVED_RETRY_GENERATION - UINT32_C(1))

/* 调用方提供的当前启动、会话、时域和配置身份纯值。 */
typedef struct {
    uint64_t boot_incarnation_id;
    uint64_t safety_session_epoch_id;
    uint32_t time_domain_id;
    uint32_t config_generation;
    uint32_t config_crc32c;
    uint32_t reserved_zero;
} SafetyRuntimeOwnerCandidateContext;

/* 封印身份、代际、内部封印值及固定 SRI1 运行态逻辑字段摘要。 */
typedef struct {
    uint32_t schema_version;
    uint32_t struct_size;
    uint32_t state_crc32c;
    uint32_t state_crc32c_inverse;
    uint64_t boot_incarnation_id;
    uint64_t safety_session_epoch_id;
    uint64_t runtime_generation;
    uint32_t time_domain_id;
    uint32_t config_generation;
    uint32_t config_crc32c;
    uint32_t captured_runtime_state_crc32c;
    uint32_t captured_frozen_config_crc32c;
    uint32_t captured_runtime_logical_crc32c;
} SafetyRuntimeOwnerCandidateBinding;

/* 同一构建内的 RAM 值对象；不得按原始内存持久化或跨 CPU 传输。 */
typedef struct {
    SafetyRuntime runtime;
    SafetyRuntimeOwnerCandidateBinding binding;
} SafetyRuntimeOwnerCandidateState;

/* owner 同轮签发的动作票据；固定布局只用于候选 RAM 值和规范 CRC。 */
typedef struct {
    uint32_t schema_version;
    uint32_t struct_size;
    uint32_t ticket_crc32c;
    uint32_t ticket_crc32c_inverse;
    uint64_t boot_incarnation_id;
    uint64_t safety_session_epoch_id;
    uint64_t runtime_generation;
    uint32_t time_domain_id;
    uint32_t config_generation;
    uint32_t config_crc32c;
    uint32_t action_type;
    uint32_t action_id;
    uint32_t direction;
    uint32_t speed_x100;
    uint32_t frequency_hz_x1000;
    uint32_t sample_counter;
    int32_t position_01mm;
    uint32_t fault_reason;
    uint32_t external_fault_code;
    uint32_t source_input_crc32c;
    uint32_t position_value_crc32c;
    uint32_t retry_generation;
    uint64_t input_consume_deadline_ms;
} SafetyRuntimeOwnerCandidateActionTicket;

/* 同一构建内整体提交的 RAM 值对象，不定义跨 ABI 原始布局。 */
typedef struct {
    SafetyRuntimeOwnerCandidateState next_state;
    SafetyRuntimeAction action;
    SafetyRuntimeTickObservation observation;
    SafetyRuntimeOwnerCandidateActionTicket action_ticket;
} SafetyRuntimeOwnerCandidateAdvance;

/* fake port 返回的最小事实；动作身份只允许来自 owner 签发票据。 */
typedef struct {
    uint64_t completed_at_ms;
    uint64_t motion_action_applied_at_ms;
    uint64_t motion_fact_captured_at_ms;
    uint32_t port_status;
    uint32_t confirmed_motion_direction;
    uint32_t confirmed_motion_speed_x100;
    uint32_t motion_action_applied_valid;
    uint32_t motion_fact_valid;
    uint32_t retry_generation;
} SafetyRuntimeOwnerCandidateCompletionFact;

/* 故障锁定也是已提交运行结果；其余结果均不发布部分推进。 */
typedef enum {
    SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_OK = 0,
    SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED,
    SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_INVALID_ARGUMENT,
    SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_CONTEXT_INVALID,
    SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_STATE_INVALID,
    SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_CONTEXT_MISMATCH,
    SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_GENERATION_MISMATCH,
    SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_GENERATION_EXHAUSTED,
    SAFETY_RUNTIME_OWNER_CANDIDATE_RESULT_RUNTIME_ERROR
} SafetyRuntimeOwnerCandidateResult;

/* 完成事实只生成事件，不推进 owner；失败不得产生可消费的部分事件。 */
typedef enum {
    SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_OK = 0,
    SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_INVALID_ARGUMENT,
    SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_STATE_INVALID,
    SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_TICKET_INVALID,
    SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_TICKET_MISMATCH,
    SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_RETRY_GENERATION_EXHAUSTED,
    SAFETY_RUNTIME_OWNER_CANDIDATE_COMPLETION_RESULT_FACT_INVALID
} SafetyRuntimeOwnerCandidateCompletionResult;

/*
 * 函数用途：创建一份绑定到给定调用方上下文和普通代际的运行核初态。
 * 调用场景：主机候选验证；正式所有者只能在新 authority 建立时调用一次，代际固定从 1 开始。
 * 关键约束：不得用于解除故障锁定；两个对象不得包含共同字节；失败清零独立输出，不保留任何输入指针。
 */
SafetyRuntimeOwnerCandidateResult SafetyRuntimeOwnerCandidate_Init(
    const SafetyRuntimeOwnerCandidateContext *context,
    SafetyRuntimeOwnerCandidateState *out_state);

/*
 * 函数用途：校验完整旧状态和期望身份后，聚合计算下一状态及至多一个动作。
 * 调用场景：主机候选调度器每轮以当前唯一代际调用，并先提交 next_state 再执行 action。
 * 关键约束：四个对象必须两两独立；运行核返回故障锁定时仍提交完整下一代状态、动作和空观测；
 *           其它结果不发布动作；只有同轮真实执行方式 5 Step 时 observation 才有效，正式顶层必须独立失败关闭。
 */
SafetyRuntimeOwnerCandidateResult SafetyRuntimeOwnerCandidate_Tick(
    const SafetyRuntimeOwnerCandidateContext *expected_context,
    uint64_t expected_runtime_generation,
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetyRuntimeEvent *event,
    SafetyRuntimeOwnerCandidateAdvance *out_advance);

/*
 * 函数用途：只读复核动作票据是否仍与当前 owner 的待决动作匹配。
 * 调用场景：端口执行或结果内容绑定前，独立复用完成事件的 owner 验票规则。
 * 关键约束：两个对象任意字节重叠时在首次内容访问前拒绝且保持输入；
 *           票据签发代际可早于当前监督代际，但不得晚于当前代际。
 */
SafetyRuntimeOwnerCandidateCompletionResult
SafetyRuntimeOwnerCandidate_ValidatePendingActionTicket(
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetyRuntimeOwnerCandidateActionTicket *action_ticket);

/*
 * 函数用途：为同一待决动作的下一次真实端口尝试严格推进一次重试代次并重封票据。
 * 调用场景：端口已明确放弃前一尝试且准备发起下一次物理尝试时调用。
 * 关键约束：三个对象必须两两独立；只允许当前普通代次加一，终点失败关闭且独立输出清零。
 */
SafetyRuntimeOwnerCandidateCompletionResult
SafetyRuntimeOwnerCandidate_AdvanceActionTicketRetryGeneration(
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetyRuntimeOwnerCandidateActionTicket *action_ticket,
    SafetyRuntimeOwnerCandidateActionTicket *out_action_ticket);

/*
 * 函数用途：为当前待决 RESULT_PUBLISH 票据绑定本次精确输入证据并重新封签。
 * 调用场景：样本 ingress 完成 owner 推进后、向结果绑定层公开票据前调用。
 * 关键约束：只接受三项证据全零的待决结果票据；独立输出失败清零，任意字节重叠先拒绝且保持对象。
 */
uint8_t SafetyRuntimeOwnerCandidate_BindResultInputEvidence(
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetyRuntimeOwnerCandidateActionTicket *action_ticket,
    uint32_t source_input_crc32c,
    uint32_t position_value_crc32c,
    uint64_t input_consume_deadline_ms,
    SafetyRuntimeOwnerCandidateActionTicket *out_action_ticket);

/*
 * 函数用途：把当前 owner 的未完成动作票据和端口事实转换为规范完成事件。
 * 调用场景：host-only fake port 返回后，由同一串行 owner 在下一次 Tick 前调用。
 * 关键约束：四个对象必须两两独立；票据必须匹配当前 boot/session/time/config/generation
 *           和 pending action；本入口固定拒绝 RESULT_PUBLISH，结果发布必须使用专用绑定入口；
 *           成功后仍须以同一当前状态立即调用 owner Tick。
 */
SafetyRuntimeOwnerCandidateCompletionResult
SafetyRuntimeOwnerCandidate_BuildActionCompletedEvent(
    const SafetyRuntimeOwnerCandidateState *current_state,
    const SafetyRuntimeOwnerCandidateActionTicket *action_ticket,
    const SafetyRuntimeOwnerCandidateCompletionFact *completion_fact,
    SafetyRuntimeEvent *out_event);

#if defined(SAFETY_RUNTIME_VALIDATION_HOOKS)
/* 仅供主机故障注入重封外层绑定；不改写嵌套运行态或其捕获字段。 */
void SafetyRuntimeOwnerCandidate_ValidationSeal(
    SafetyRuntimeOwnerCandidateState *state);

/* 仅供主机构造内层已重封状态；重捕获三项运行态摘要后封印外层。 */
void SafetyRuntimeOwnerCandidate_ValidationRebindRuntime(
    SafetyRuntimeOwnerCandidateState *state);
#endif

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_RUNTIME_OWNER_CANDIDATE_H_ */
