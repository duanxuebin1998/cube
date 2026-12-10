/* 工程事务owner；RAM provider不能签发板级权限。 */
#ifndef APP_INTERFACE_OWNER_H_
#define APP_INTERFACE_OWNER_H_

#include <stdint.h>

#if (((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))) || \
    (defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1))

typedef enum {
    APP_INTERFACE_OWNER_OK = 0,
    APP_INTERFACE_OWNER_PENDING,
    APP_INTERFACE_OWNER_NOT_READY,
    APP_INTERFACE_OWNER_FAILED
} AppInterfaceOwnerResult;

typedef enum {
    APP_INTERFACE_OWNER_BOARD = 1,
    APP_INTERFACE_OWNER_RAM_SIMULATION = 2
} AppInterfaceOwnerDomain;

typedef enum {
    APP_INTERFACE_OWNER_IDLE = 0,
    APP_INTERFACE_OWNER_ACTIVE,
    APP_INTERFACE_OWNER_RESTORING,
    APP_INTERFACE_OWNER_ORDINARY_READY,
    APP_INTERFACE_OWNER_COMMITTING,
    APP_INTERFACE_OWNER_RESTORED,
    APP_INTERFACE_OWNER_FAULT_LOCKED
} AppInterfaceOwnerPhase;

enum {
    APP_INTERFACE_OWNER_COMMAND_CLOSED = 1U << 0,
    APP_INTERFACE_OWNER_ORDINARY_DRAINED = 1U << 1,
    APP_INTERFACE_OWNER_UART_HELD = 1U << 2,
    APP_INTERFACE_OWNER_MOTION_HELD = 1U << 3,
    APP_INTERFACE_OWNER_OUTPUT_HELD = 1U << 4,
    APP_INTERFACE_OWNER_PERSISTENCE_READY = 1U << 5,
    APP_INTERFACE_OWNER_CONFIG_MATCH = 1U << 6,
    APP_INTERFACE_OWNER_MODE_ORDINARY = 1U << 7,
    APP_INTERFACE_OWNER_RESOURCES_ORDINARY = 1U << 8,
    APP_INTERFACE_OWNER_OUTPUTS_ORDINARY = 1U << 9,
    APP_INTERFACE_OWNER_MOTION_STOPPED = 1U << 10,
    APP_INTERFACE_OWNER_SENSOR_STOPPED = 1U << 11,
    APP_INTERFACE_OWNER_UART_ORDINARY = 1U << 12
};

#define APP_INTERFACE_OWNER_ACQUIRE_FACTS \
    (APP_INTERFACE_OWNER_COMMAND_CLOSED | APP_INTERFACE_OWNER_ORDINARY_DRAINED | \
     APP_INTERFACE_OWNER_UART_HELD | APP_INTERFACE_OWNER_MOTION_HELD | \
     APP_INTERFACE_OWNER_OUTPUT_HELD | APP_INTERFACE_OWNER_PERSISTENCE_READY | \
     APP_INTERFACE_OWNER_CONFIG_MATCH)
#define APP_INTERFACE_OWNER_RESTORE_FACTS \
    (APP_INTERFACE_OWNER_COMMAND_CLOSED | APP_INTERFACE_OWNER_ORDINARY_DRAINED | \
     APP_INTERFACE_OWNER_CONFIG_MATCH | APP_INTERFACE_OWNER_MODE_ORDINARY | \
     APP_INTERFACE_OWNER_RESOURCES_ORDINARY | APP_INTERFACE_OWNER_OUTPUTS_ORDINARY | \
     APP_INTERFACE_OWNER_MOTION_STOPPED | APP_INTERFACE_OWNER_SENSOR_STOPPED | \
     APP_INTERFACE_OWNER_UART_ORDINARY)

typedef struct {
    const void *owner;
    uint64_t ticket;
    uint32_t generation;
    AppInterfaceOwnerDomain domain;
} AppInterfaceOwnerTicket;

/* owner、协调器及资源门共用带来源域的同票比较；只读字段，不认可RAM票为板端资格。 */
static inline uint8_t AppInterfaceOwner_SameTicket(
    const AppInterfaceOwnerTicket *left, const AppInterfaceOwnerTicket *right)
{
    return (uint8_t)((left->owner == right->owner) && (left->ticket == right->ticket) &&
        (left->generation == right->generation) && (left->domain == right->domain));
}

/* 交接预约仅标识意图，不是活动票，不能启动SensorSafe、运动或发布结果。 */
typedef struct {
    const void *owner;
    uint64_t reservation_id;
    uint32_t generation;
    AppInterfaceOwnerDomain domain;
    uint32_t config_generation;
    uint64_t reserved_at_ms;
    uint64_t deadline_ms;
} AppInterfaceOwnerHandoverIdentity;

typedef enum {
    APP_INTERFACE_OWNER_HANDOVER_NONE = 0,
    APP_INTERFACE_OWNER_HANDOVER_RESERVED,
    APP_INTERFACE_OWNER_HANDOVER_INTENT_COMMITTED,
    APP_INTERFACE_OWNER_HANDOVER_GATES_CLOSED,
    APP_INTERFACE_OWNER_HANDOVER_GRANTED,
    APP_INTERFACE_OWNER_HANDOVER_RETIRED,
    APP_INTERFACE_OWNER_HANDOVER_FAULT
} AppInterfaceOwnerHandoverPhase;

typedef struct {
    const void *authority_owner;
    AppInterfaceOwnerHandoverIdentity identity;
    uint64_t boot_incarnation_id;
    uint64_t durable_intent_id;
    uint64_t captured_at_ms;
} AppInterfaceOwnerHandoverIntentReceipt;

typedef struct {
    const void *authority_owner;
    AppInterfaceOwnerHandoverIdentity identity;
    uint64_t output_gate_ticket;
    uint32_t output_gate_generation;
    uint64_t fram_gate_ticket;
    uint32_t fram_gate_generation;
    uint64_t captured_at_ms;
} AppInterfaceOwnerHandoverGateReceipt;

/* ReadFacts当场读取资源owner；请求输出或调用者布尔值不是事实，BOARD须由已资格化实际owner提供。 */
typedef struct {
    uint64_t captured_at_ms;
    uint64_t observation_sequence;
    uint32_t provider_generation;
    uint32_t config_generation;
    uint32_t resource_generation;
    uint32_t output_generation;
    uint32_t flags;
    uint32_t fault_code;
    /* BOARD事实来自当前真实owner；预约绑定不等于运行授票，提升还须明确运行票身份。 */
    uint64_t handover_reservation_id;
    uint32_t handover_generation;
    uint64_t run_ticket;
    uint32_t run_generation;
} AppInterfaceOwnerFacts;

typedef enum {
    APP_INTERFACE_OWNER_JOURNAL_ACTIVE = 1,
    APP_INTERFACE_OWNER_JOURNAL_CLOSED = 2
} AppInterfaceOwnerJournalStage;

/* 传给既有日志provider的纯事务值，不定义或修改板级FRAM格式；写/读须独立I/O。 */
typedef struct {
    AppInterfaceOwnerDomain domain;
    AppInterfaceOwnerJournalStage stage;
    uint64_t sequence;
    uint64_t ticket;
    uint32_t generation;
    uint32_t action_id;
    uint32_t config_generation;
    uint32_t resource_generation;
    uint32_t output_generation;
    uint64_t issued_at_ms;
    uint64_t deadline_ms;
} AppInterfaceOwnerJournal;

typedef struct AppInterfaceOwner AppInterfaceOwner;
typedef struct AppInterfaceOwnerReceipt AppInterfaceOwnerReceipt;

typedef struct {
    AppInterfaceOwnerResult (*ReadFacts)(void *context,
        AppInterfaceOwnerFacts *out_facts);
    AppInterfaceOwnerResult (*BeginOrdinaryRestore)(void *context,
        const AppInterfaceOwnerTicket *ticket, uint32_t action_id,
        uint64_t issued_at_ms, uint64_t deadline_ms);
    AppInterfaceOwnerResult (*WriteJournal)(void *context,
        const AppInterfaceOwnerJournal *record);
    AppInterfaceOwnerResult (*ReadJournal)(void *context,
        AppInterfaceOwnerJournal *out_record);
    /* 只有恢复提交后才撤销同一实际资源持有权；该入口本身不重开普通命令门。 */
    AppInterfaceOwnerResult (*ReleaseResources)(void *context,
        const AppInterfaceOwnerTicket *ticket);
    /* 仅BOARD：同一最终栅栏完成持久CLOSED与不可变RAM发布，必须走真实FinalizeClosed，分离WriteJournal/ReadJournal不是后备；PublishBoardCommit在provider无失败RAM发布内调用。 */
    AppInterfaceOwnerResult (*FinalizeBoardRestore)(void *context,
        AppInterfaceOwner *owner, const AppInterfaceOwnerJournal *closed_record,
        const AppInterfaceOwnerReceipt *ordinary_receipt, uint64_t publication_id);
    /* 仅BOARD：将实际资源从预接受身份原子移交候选运行身份，OK须可由资源事实独立读取；缺失/部分/未知移交均不授动作。 */
    AppInterfaceOwnerResult (*PromoteHandoverResources)(void *context,
        const AppInterfaceOwnerHandoverIdentity *handover,
        const AppInterfaceOwnerTicket *candidate);
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
    /* 仅BOARD可选：按本次所需事实读取；权限检查不轮询恢复反馈，恢复完成和提交仍读取完整事实。 */
    AppInterfaceOwnerResult (*ReadRequiredFacts)(void *context, uint32_t required,
        AppInterfaceOwnerFacts *out_facts);
    /* 仅BOARD收容：核当前持有权，不作恢复I/O或配置读取；UART_HELD仅代表实际UART owner，缺失不撤销仍持有电机/输出的收容权，不授测量或重开。 */
    AppInterfaceOwnerResult (*ReadContainmentFacts)(void *context,
        AppInterfaceOwnerFacts *out_facts);
    /* 实际协调器同一人工意图的诊断证明，不授测量。 */
    uint8_t (*CheckRecoveryRestore)(void *, const AppInterfaceOwnerTicket *,
        uint64_t nonce, uint32_t action_id, uint64_t issued, uint64_t deadline);
#endif
} AppInterfaceOwnerOps;

typedef struct {
    AppInterfaceOwnerDomain domain;
    AppInterfaceOwnerOps ops;
    void *provider_context;
    /* BOARD必须有真实单调时钟；RAM可用显式调用时间。 */
    uint8_t (*Clock)(void *context, uint64_t *now_ms);
    void *clock_context;
    uint32_t maximum_fact_age_ms;
} AppInterfaceOwnerConfig;

struct AppInterfaceOwnerReceipt {
    AppInterfaceOwnerTicket activity;
    AppInterfaceOwnerDomain domain;
    uint32_t action_id;
    uint64_t operation_id;
    uint64_t issued_at_ms;
    uint64_t deadline_ms;
    uint64_t captured_at_ms;
    uint64_t durable_closed_id;
    uint64_t ram_publication_id;
    uint32_t config_generation;
    uint32_t resource_generation;
    uint32_t output_generation;
    uint8_t committed;
};

struct AppInterfaceOwner {
    AppInterfaceOwnerConfig config;
    AppInterfaceOwnerTicket activity;
    AppInterfaceOwnerFacts acquired;
    AppInterfaceOwnerFacts restored;
    AppInterfaceOwnerJournal journal;
    AppInterfaceOwnerReceipt receipt;
    uint64_t next_ticket;
    uint64_t next_operation;
    uint64_t publication_generation;
    uint64_t last_now_ms;
    uint64_t last_observation_sequence;
    uint32_t next_generation;
    uint32_t first_fault_code;
    AppInterfaceOwnerPhase phase;
    uint8_t initialized;
    uint8_t cleanup_required;
    uint8_t restore_submitted;
    uint8_t commit_submitted;
    uint8_t release_submitted;
    const void *handover_authority;
    AppInterfaceOwnerHandoverIdentity handover;
    AppInterfaceOwnerHandoverIntentReceipt handover_intent;
    AppInterfaceOwnerHandoverGateReceipt handover_gates;
    AppInterfaceOwnerHandoverPhase handover_phase;
    uint64_t next_handover_reservation;
    uint32_t next_handover_generation;
    uint8_t grant_in_progress;
    uint8_t board_restore_prepared;
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
    uint64_t recovery_nonce;
    uint32_t recovery_fault_code;
    uint8_t recovery_restore_authorized;
#endif
};

AppInterfaceOwnerResult AppInterfaceOwner_Init(AppInterfaceOwner *owner,
    const AppInterfaceOwnerConfig *config);
/* 失败时非空输出表示未解决日志义务，须留作收容；只有OK授执行权。 */
AppInterfaceOwnerResult AppInterfaceOwner_Acquire(AppInterfaceOwner *owner,
    uint64_t now_ms, AppInterfaceOwnerTicket *out_ticket);
AppInterfaceOwnerResult AppInterfaceOwner_Check(AppInterfaceOwner *owner,
    const AppInterfaceOwnerTicket *ticket, uint64_t now_ms);
/* 保留持有权只允许STOP/TRIP/INVALIDATE，不授新测量、MOVE、PUBLISH、恢复提交或普通重开。 */
AppInterfaceOwnerResult AppInterfaceOwner_CheckContainment(AppInterfaceOwner *owner,
    const AppInterfaceOwnerTicket *ticket, uint64_t now_ms);
AppInterfaceOwnerResult AppInterfaceOwner_BeginRestore(AppInterfaceOwner *owner,
    const AppInterfaceOwnerTicket *ticket, uint32_t action_id,
    uint64_t issued_at_ms, uint64_t deadline_ms, uint64_t now_ms);
AppInterfaceOwnerResult AppInterfaceOwner_PollRestore(AppInterfaceOwner *owner,
    const AppInterfaceOwnerTicket *ticket, uint64_t now_ms,
    AppInterfaceOwnerReceipt *out_receipt);
AppInterfaceOwnerResult AppInterfaceOwner_BeginCommit(AppInterfaceOwner *owner,
    const AppInterfaceOwnerTicket *ticket,
    const AppInterfaceOwnerReceipt *ordinary_receipt, uint64_t now_ms);
AppInterfaceOwnerResult AppInterfaceOwner_PollCommit(AppInterfaceOwner *owner,
    const AppInterfaceOwnerTicket *ticket, uint64_t now_ms,
    AppInterfaceOwnerReceipt *out_receipt);
AppInterfaceOwnerResult AppInterfaceOwner_ReadReceipt(AppInterfaceOwner *owner,
    const AppInterfaceOwnerTicket *ticket, uint64_t now_ms,
    AppInterfaceOwnerReceipt *out_receipt);
AppInterfaceOwnerResult AppInterfaceOwner_Release(AppInterfaceOwner *owner,
    const AppInterfaceOwnerTicket *ticket, uint64_t now_ms);
void AppInterfaceOwner_LatchFault(AppInterfaceOwner *owner, uint32_t fault_code);
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
/* 固定板级门登记唯一权威；登记本身不授权限。 */
AppInterfaceOwnerResult AppInterfaceOwner_BindHandoverAuthority(
    AppInterfaceOwner *owner, const void *authority_owner);
AppInterfaceOwnerResult AppInterfaceOwner_ReserveHandover(AppInterfaceOwner *owner,
    uint32_t committed_config_generation, uint64_t now_ms, uint64_t deadline_ms,
    AppInterfaceOwnerHandoverIdentity *out_identity);
/* 仅供资源owner核身份/持有权；调用者仍须证明自身实际所有权，不授测量或输出使用权。 */
AppInterfaceOwnerResult AppInterfaceOwner_CheckHandoverIdentity(AppInterfaceOwner *owner,
    const AppInterfaceOwnerHandoverIdentity *identity, uint64_t now_ms);
AppInterfaceOwnerResult AppInterfaceOwner_RecordHandoverIntent(AppInterfaceOwner *owner,
    const AppInterfaceOwnerHandoverIntentReceipt *receipt, uint64_t now_ms);
AppInterfaceOwnerResult AppInterfaceOwner_RecordHandoverGates(AppInterfaceOwner *owner,
    const AppInterfaceOwnerHandoverGateReceipt *receipt, uint64_t now_ms);
/* 只有纯RAM预约可无恢复退出；已提交意图或门/资源副作用仍是锁存清理义务。 */
AppInterfaceOwnerResult AppInterfaceOwner_CancelHandover(AppInterfaceOwner *owner,
    const AppInterfaceOwnerHandoverIdentity *identity, uint64_t now_ms);
/* 真实日志已准备无失败RAM映像的固定回调；持久CLOSED前由栅栏预检，不清独立禁止、不重建回执、不调分离路径。 */
void AppInterfaceOwner_PublishBoardCommit(AppInterfaceOwner *owner,
    const AppInterfaceOwnerReceipt *publication);
AppInterfaceOwnerResult AppInterfaceOwner_PrepareBoardRestore(AppInterfaceOwner *owner,
    const AppInterfaceOwnerTicket *ticket, uint32_t action_id,
    uint64_t issued_at_ms, uint64_t deadline_ms, uint64_t now_ms);
/* 只有具体最终栅栏能撤销已恢复BOARD owner；持久CLOSED后不再核provider/时钟/I/O或新票。 */
void AppInterfaceOwner_RetireBoardCommit(AppInterfaceOwner *owner);
AppInterfaceOwnerResult AppInterfaceOwner_PrepareRecoveryRestore(AppInterfaceOwner *,
    const AppInterfaceOwnerTicket *, uint64_t nonce, uint32_t action_id,
    uint64_t issued, uint64_t deadline, uint64_t now);
uint8_t AppInterfaceOwner_RecoveryRestoreAuthorized(const AppInterfaceOwner *);
void AppInterfaceOwner_PublishRecoveryCommit(AppInterfaceOwner *, const AppInterfaceOwnerReceipt *);
#endif

#endif
#endif
