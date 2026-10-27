/*
 * 模块职责：定义主机候选验证使用的安全资源台账纯值状态模型。
 * 数据边界：对象只保存本次操作代次、台账代次、十一项资源 phase、live mask 和 cleanup obligation。
 * 集成边界：本接口不属于产品 Public ABI，不校验正式 authority、物理证据，也不操作真实资源。
 * 并发边界：调用方必须串行调用全部接口；本候选不提供多写者线性化或原子快照。
 */
#ifndef SAFETY_RESOURCE_LEDGER_CANDIDATE_H_
#define SAFETY_RESOURCE_LEDGER_CANDIDATE_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 资源台账候选结构版本和固定对象长度。 */
#define SAFETY_RESOURCE_LEDGER_CANDIDATE_SCHEMA_VERSION 1UL
#define SAFETY_RESOURCE_LEDGER_CANDIDATE_STRUCT_SIZE 76UL
#define SAFETY_RESOURCE_LEDGER_CANDIDATE_INITIAL_GENERATION 1UL
#define SAFETY_RESOURCE_LEDGER_CANDIDATE_ALL_RESOURCE_MASK 0x000007FFUL

/* 本次上电需要逐项追踪的十一项资源。 */
typedef enum {
    SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COMMAND_DOMAIN_GATE = 0,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_HANDOFF_BARRIER = 1,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_MOTION_LEASE = 2,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_R65_SNAPSHOT_FREEZE = 3,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_HANDOFF_NEUTRAL = 4,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_SAFE_OWNER = 5,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_RESTORE_CAPABILITY = 6,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_RX_DMA = 7,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_UART6_INFLIGHT = 8,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_SENSOR_SAFE_SESSION = 9,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_ORDINARY_RESTORE_JOURNAL = 10,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COUNT = 11
} SafetyResourceLedgerCandidateResource;

/* 资源从副作用前置登记到中性事实确认的完整生命周期。 */
typedef enum {
    SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_NOT_HELD = 0,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_ACQUIRING = 1,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_HELD = 2,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_RELEASING = 3,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_UNKNOWN_CLEANUP_REQUIRED = 4
} SafetyResourceLedgerCandidatePhase;

/* 调用方提交的纯值事实；候选模型不验证事实的物理来源。 */
typedef enum {
    SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_UNSPECIFIED = 0,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_ACQUIRE = 1,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_HELD = 2,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_BEGIN_RELEASE = 3,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_MARK_UNKNOWN = 4,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_FACT_CONFIRM_NEUTRAL = 5
} SafetyResourceLedgerCandidateFact;

/* UART6 三个互斥角色只允许按已冻结的三条值级边沿转换。 */
typedef enum {
    SAFETY_RESOURCE_LEDGER_CANDIDATE_UART_CONVERSION_UNSPECIFIED = 0,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_UART_CONVERSION_NEUTRAL_TO_SAFE_OWNER = 1,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_UART_CONVERSION_SAFE_OWNER_TO_RESTORE = 2,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_UART_CONVERSION_RESTORE_TO_SAFE_OWNER = 3
} SafetyResourceLedgerCandidateUartConversion;

/* 候选操作结果；成功只表示纯值状态迁移自洽。 */
typedef enum {
    SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_OK = 0,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_NO_CHANGE = 1,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_INVALID_ARGUMENT = 2,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_STATE_INVALID = 3,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_STALE_GENERATION = 4,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_GENERATION_EXHAUSTED = 5,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_TRANSITION_INVALID = 6,
    SAFETY_RESOURCE_LEDGER_CANDIDATE_RESULT_UART6_ROLE_CONFLICT = 7
} SafetyResourceLedgerCandidateResult;

/*
 * 候选对象使用固定宽度字段和逻辑字段序列封印，不依赖结构填充字节。
 * CRC32C 只检测随机损坏，不构成 authority、receipt 或来源认证。
 */
typedef struct {
    uint32_t schema_version;
    uint32_t struct_size;
    uint32_t state_crc32c;
    uint32_t state_crc32c_inverse;
    uint32_t operation_generation;
    uint32_t ledger_generation;
    uint32_t live_acquired_resource_mask;
    uint32_t cleanup_obligation_mask;
    uint32_t resource_phase[SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_COUNT];
} SafetyResourceLedgerCandidateState;

/*
 * 函数用途：建立给定非零操作代次下的规范空台账。
 * 调用场景：主机候选验证开始时一次性建立纯值对象。
 * 关键约束：台账代次从 1 开始；无效操作代次时清零非空输出。
 *           调用方负责保证操作代次新鲜且只初始化未发布对象；本函数不能阻止重置或代次复用。
 */
SafetyResourceLedgerCandidateResult SafetyResourceLedgerCandidate_Init(
    uint32_t operation_generation,
    SafetyResourceLedgerCandidateState *state);

/*
 * 函数用途：复核结构、代次、mask、phase、UART6 互斥关系和 CRC32C。
 * 调用场景：每次纯值事实迁移前，以及主机损坏注入后。
 * 关键约束：只证明对象内部自洽，不证明资源或外设当前事实。
 */
bool SafetyResourceLedgerCandidate_IsValid(
    const SafetyResourceLedgerCandidateState *state);

/*
 * 函数用途：按一项调用方事实推进一个资源的纯值 phase。
 * 调用场景：主机验证获取、释放、未知结果和中性确认的状态合同。
 * 关键约束：两个 generation 必须与当前对象精确相等；成功变更时 ledger generation 严格加一。
 *           所有校验在局部副本完成，失败和 NO_CHANGE 都保持原对象逐字节不变；调用方必须保证单写者串行调用。
 */
SafetyResourceLedgerCandidateResult SafetyResourceLedgerCandidate_ApplyFact(
    SafetyResourceLedgerCandidateState *state,
    uint32_t operation_generation,
    uint32_t expected_ledger_generation,
    SafetyResourceLedgerCandidateResource resource,
    SafetyResourceLedgerCandidateFact fact);

/*
 * 函数用途：一次完成 UART6 中性角色、安全 owner 和恢复 capability 的允许转换。
 * 调用场景：主机验证互斥角色切换时不存在可观察的双角色候选状态。
 * 关键约束：只允许 NEUTRAL->SAFE、SAFE->RESTORE 和 RESTORE->SAFE；不提供任意 from/to 接口。
 *           本函数不提供真实并发原子性、正式 receipt 或 UART6 硬件所有权，也不表达物理交接失败后的双侧收容义务。
 */
SafetyResourceLedgerCandidateResult
SafetyResourceLedgerCandidate_ConvertUart6Role(
    SafetyResourceLedgerCandidateState *state,
    uint32_t operation_generation,
    uint32_t expected_ledger_generation,
    SafetyResourceLedgerCandidateUartConversion conversion);

/*
 * 函数用途：保守判断指定资源是否仍需收容或事实确认。
 * 调用场景：主机验证只有 NOT_HELD 且无 live/obligation 的资源才可跳过。
 * 关键约束：状态损坏、空指针、资源编号非法、操作代次或台账代次不匹配时返回 true，不能被解释为已清理。
 *           两个预期代次只绑定本次纯值查询，不建立 authority；调用期间对象不得并发修改。
 */
bool SafetyResourceLedgerCandidate_NeedsContainment(
    const SafetyResourceLedgerCandidateState *state,
    uint32_t expected_operation_generation,
    uint32_t expected_ledger_generation,
    SafetyResourceLedgerCandidateResource resource);

#if defined(SAFETY_RUNTIME_VALIDATION_HOOKS)
/* 仅供候选主机测试重封人工损坏对象；产品构建不得定义该宏。 */
uint32_t SafetyResourceLedgerCandidate_CalculateCrc(
    const SafetyResourceLedgerCandidateState *state);
#endif

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_RESOURCE_LEDGER_CANDIDATE_H_ */
