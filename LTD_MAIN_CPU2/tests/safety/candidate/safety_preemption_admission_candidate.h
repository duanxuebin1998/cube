/*
 * 模块职责：定义普通测量运行中切入安全测量前的受控抢占准入纯值候选。
 * 数据边界：只保存普通上下文、抢占意图、对外接受点和停止交接事实的值级状态。
 * 集成边界：本接口不属于产品 Public ABI，不访问普通测量、外设、FRAM 或产品命令入口。
 * 并发边界：调用方必须串行调用；本候选不证明 Cortex-M 原子性、持久化权威或跨中断内存序。
 */
#ifndef SAFETY_PREEMPTION_ADMISSION_CANDIDATE_H_
#define SAFETY_PREEMPTION_ADMISSION_CANDIDATE_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SAFETY_PREEMPTION_ADMISSION_CANDIDATE_SCHEMA_VERSION 1UL
#define SAFETY_PREEMPTION_ADMISSION_CANDIDATE_STATE_SIZE 64UL
#define SAFETY_PREEMPTION_ADMISSION_CANDIDATE_CONTEXT_RECEIPT_SIZE 40UL
#define SAFETY_PREEMPTION_ADMISSION_CANDIDATE_CLAIM_RECEIPT_SIZE 28UL
#define SAFETY_PREEMPTION_ADMISSION_CANDIDATE_INTENT_RECEIPT_SIZE 32UL
#define SAFETY_PREEMPTION_ADMISSION_CANDIDATE_HANDOFF_RECEIPT_SIZE 56UL

/* 受控抢占从普通持有到安全入口就绪的值级阶段。 */
typedef enum {
    SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_ORDINARY_OWNED = 0,
    SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_CLAIMED = 1,
    SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_PREEMPTING = 2,
    SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_ENTRY_READY = 3,
    SAFETY_PREEMPTION_ADMISSION_CANDIDATE_PHASE_FAULT_LOCKED = 4
} SafetyPreemptionAdmissionCandidatePhase;

/* 持久抢占意图端口返回的三态事实。 */
typedef enum {
    SAFETY_PREEMPTION_ADMISSION_CANDIDATE_INTENT_COMMITTED = 0,
    SAFETY_PREEMPTION_ADMISSION_CANDIDATE_INTENT_DEFINITELY_NOT_COMMITTED = 1,
    SAFETY_PREEMPTION_ADMISSION_CANDIDATE_INTENT_UNKNOWN = 2
} SafetyPreemptionAdmissionCandidateIntentOutcome;

/* 普通停止及资源交接端口返回的有界结果。 */
typedef enum {
    SAFETY_PREEMPTION_ADMISSION_CANDIDATE_HANDOFF_WAITING = 0,
    SAFETY_PREEMPTION_ADMISSION_CANDIDATE_HANDOFF_READY = 1,
    SAFETY_PREEMPTION_ADMISSION_CANDIDATE_HANDOFF_FAILED = 2,
    SAFETY_PREEMPTION_ADMISSION_CANDIDATE_HANDOFF_TIMED_OUT = 3,
    SAFETY_PREEMPTION_ADMISSION_CANDIDATE_HANDOFF_UNCERTAIN = 4
} SafetyPreemptionAdmissionCandidateHandoffOutcome;

/* 候选调用结果；成功只表示纯值合同已满足。 */
typedef enum {
    SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_OK = 0,
    SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_WAITING = 1,
    SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_NO_CHANGE = 2,
    SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_INVALID_ARGUMENT = 3,
    SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_STATE_INVALID = 4,
    SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_RECEIPT_INVALID = 5,
    SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_STALE_CONTEXT = 6,
    SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_BUSY = 7,
    SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_GENERATION_EXHAUSTED = 8,
    SAFETY_PREEMPTION_ADMISSION_CANDIDATE_RESULT_FAULT_LOCKED = 9
} SafetyPreemptionAdmissionCandidateResult;

/* 固定宽度状态；CRC32C 只检测随机损坏，不构成权威或持久提交证明。 */
typedef struct {
    uint32_t schema_version;
    uint32_t struct_size;
    uint32_t state_crc32c;
    uint32_t state_crc32c_inverse;
    uint32_t context_generation;
    uint32_t operation_generation;
    uint32_t ordinary_owner_generation;
    uint32_t last_finalized_write_sequence;
    uint32_t request_digest;
    uint32_t phase;
    uint32_t ordinary_admission_open;
    uint32_t ordinary_active;
    uint32_t ordinary_pending;
    uint32_t preempt_intent_committed;
    uint32_t externally_accepted;
    uint32_t old_measurement_resume_allowed;
} SafetyPreemptionAdmissionCandidateState;

/* 捕获 ordinary-owned 上下文；消费时必须与当前状态逐值匹配。 */
typedef struct {
    uint32_t schema_version;
    uint32_t struct_size;
    uint32_t receipt_crc32c;
    uint32_t receipt_crc32c_inverse;
    uint32_t context_generation;
    uint32_t ordinary_owner_generation;
    uint32_t last_finalized_write_sequence;
    uint32_t ordinary_active;
    uint32_t ordinary_pending;
    uint32_t ordinary_admission_open;
} SafetyPreemptionAdmissionCandidateContextReceipt;

/* 单赢家 claim 回执绑定上下文、操作代次和请求摘要。 */
typedef struct {
    uint32_t schema_version;
    uint32_t struct_size;
    uint32_t receipt_crc32c;
    uint32_t receipt_crc32c_inverse;
    uint32_t context_generation;
    uint32_t operation_generation;
    uint32_t request_digest;
} SafetyPreemptionAdmissionCandidateClaimReceipt;

/* 持久意图回执只包装调用方端口事实，不自行执行持久化。 */
typedef struct {
    uint32_t schema_version;
    uint32_t struct_size;
    uint32_t receipt_crc32c;
    uint32_t receipt_crc32c_inverse;
    uint32_t context_generation;
    uint32_t operation_generation;
    uint32_t request_digest;
    uint32_t outcome;
} SafetyPreemptionAdmissionCandidateIntentReceipt;

/* 停止交接回执要求六项事实同时成立才允许进入安全入口。 */
typedef struct {
    uint32_t schema_version;
    uint32_t struct_size;
    uint32_t receipt_crc32c;
    uint32_t receipt_crc32c_inverse;
    uint32_t context_generation;
    uint32_t operation_generation;
    uint32_t request_digest;
    uint32_t outcome;
    uint32_t tagged_terminal;
    uint32_t physically_stopped;
    uint32_t no_pending_command;
    uint32_t no_deferred_command;
    uint32_t no_open_write_permit;
    uint32_t resources_transferable;
} SafetyPreemptionAdmissionCandidateHandoffReceipt;

/*
 * 函数用途：建立普通 active/pending 已持有时的规范候选状态。
 * 调用场景：主机候选验证创建一个尚未发起抢占的普通上下文。
 * 关键约束：三个代次/序号必须非零，active 与 pending 至少一项为真；无效输入时清零非空输出。
 */
SafetyPreemptionAdmissionCandidateResult SafetyPreemptionAdmissionCandidate_Init(
    uint32_t context_generation,
    uint32_t ordinary_owner_generation,
    uint32_t last_finalized_write_sequence,
    bool ordinary_active,
    bool ordinary_pending,
    SafetyPreemptionAdmissionCandidateState *state);

/*
 * 函数用途：捕获当前 ordinary-owned 上下文回执。
 * 调用场景：安全开始选择器在 claim 前保存待复核的普通上下文。
 * 关键约束：只允许准入开放的 ordinary-owned 状态；输出不是产品 authority。
 */
SafetyPreemptionAdmissionCandidateResult
SafetyPreemptionAdmissionCandidate_CaptureContext(
    const SafetyPreemptionAdmissionCandidateState *state,
    SafetyPreemptionAdmissionCandidateContextReceipt *receipt);

/*
 * 函数用途：以单赢家方式 claim 当前上下文并同步关闭新的普通开始准入。
 * 调用场景：受控抢占开始持久化意图之前。
 * 关键约束：上下文回执必须仍与当前状态完全匹配；本边沿尚未对外接受，也不发布 PREEMPTING。
 */
SafetyPreemptionAdmissionCandidateResult SafetyPreemptionAdmissionCandidate_Claim(
    SafetyPreemptionAdmissionCandidateState *state,
    const SafetyPreemptionAdmissionCandidateContextReceipt *context_receipt,
    uint32_t operation_generation,
    uint32_t request_digest,
    SafetyPreemptionAdmissionCandidateClaimReceipt *claim_receipt);

/*
 * 函数用途：把持久意图端口结果包装为绑定 claim 的候选回执。
 * 调用场景：fake persistence 端口完成后向纯值状态机提交事实。
 * 关键约束：只封装调用方声明，不执行写入、读回或验证真实持久化来源。
 */
SafetyPreemptionAdmissionCandidateResult
SafetyPreemptionAdmissionCandidate_BuildIntentReceipt(
    const SafetyPreemptionAdmissionCandidateClaimReceipt *claim_receipt,
    SafetyPreemptionAdmissionCandidateIntentOutcome outcome,
    SafetyPreemptionAdmissionCandidateIntentReceipt *intent_receipt);

/*
 * 函数用途：解析持久意图结果并建立对外接受点或失败关闭。
 * 调用场景：claim 后、普通取消/停止前。
 * 关键约束：COMMITTED 才原子发布 PREEMPTING；确定未提交可换代回退，未知或损坏事实进入 FAULT_LOCKED。
 */
SafetyPreemptionAdmissionCandidateResult
SafetyPreemptionAdmissionCandidate_ResolveIntent(
    SafetyPreemptionAdmissionCandidateState *state,
    const SafetyPreemptionAdmissionCandidateClaimReceipt *claim_receipt,
    const SafetyPreemptionAdmissionCandidateIntentReceipt *intent_receipt);

/*
 * 函数用途：把普通停止与资源交接事实包装为绑定 claim 的候选回执。
 * 调用场景：PREEMPTING 期间 fake ordinary adapter 每轮提交有界结果。
 * 关键约束：READY 仍须六项事实全真；本函数不证明停止、停稳或资源所有权的物理来源。
 */
SafetyPreemptionAdmissionCandidateResult
SafetyPreemptionAdmissionCandidate_BuildHandoffReceipt(
    const SafetyPreemptionAdmissionCandidateClaimReceipt *claim_receipt,
    SafetyPreemptionAdmissionCandidateHandoffOutcome outcome,
    bool tagged_terminal,
    bool physically_stopped,
    bool no_pending_command,
    bool no_deferred_command,
    bool no_open_write_permit,
    bool resources_transferable,
    SafetyPreemptionAdmissionCandidateHandoffReceipt *handoff_receipt);

/*
 * 函数用途：消费普通停止与资源交接回执，决定等待、入口就绪或故障锁定。
 * 调用场景：对外已接受并处于 PREEMPTING 后的协作式推进。
 * 关键约束：READY 缺少任一事实、失败、超时、不确定或损坏事实均失败关闭且不得恢复旧测量。
 */
SafetyPreemptionAdmissionCandidateResult
SafetyPreemptionAdmissionCandidate_SubmitHandoff(
    SafetyPreemptionAdmissionCandidateState *state,
    const SafetyPreemptionAdmissionCandidateClaimReceipt *claim_receipt,
    const SafetyPreemptionAdmissionCandidateHandoffReceipt *handoff_receipt);

/*
 * 函数用途：复核候选状态的固定布局、语义和 CRC32C。
 * 调用场景：每次状态迁移前及主机损坏注入后。
 * 关键约束：只证明对象内部自洽，不证明普通测量或安全测量的产品事实。
 */
bool SafetyPreemptionAdmissionCandidate_IsValid(
    const SafetyPreemptionAdmissionCandidateState *state);

#if defined(SAFETY_RUNTIME_VALIDATION_HOOKS)
/* 仅供主机损坏注入重封候选对象；产品构建不得定义该宏。 */
uint32_t SafetyPreemptionAdmissionCandidate_CalculateStateCrc(
    const SafetyPreemptionAdmissionCandidateState *state);
uint32_t SafetyPreemptionAdmissionCandidate_CalculateContextReceiptCrc(
    const SafetyPreemptionAdmissionCandidateContextReceipt *receipt);
uint32_t SafetyPreemptionAdmissionCandidate_CalculateClaimReceiptCrc(
    const SafetyPreemptionAdmissionCandidateClaimReceipt *receipt);
uint32_t SafetyPreemptionAdmissionCandidate_CalculateIntentReceiptCrc(
    const SafetyPreemptionAdmissionCandidateIntentReceipt *receipt);
uint32_t SafetyPreemptionAdmissionCandidate_CalculateHandoffReceiptCrc(
    const SafetyPreemptionAdmissionCandidateHandoffReceipt *receipt);
#endif

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_PREEMPTION_ADMISSION_CANDIDATE_H_ */
