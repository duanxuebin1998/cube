/* 仅已批准工程V1，不授产品准入、不隐式投运。 */
#ifndef APP_INTERFACE_BOARD_PERSISTENCE_H_
#define APP_INTERFACE_BOARD_PERSISTENCE_H_

#include "app_interface_board_journal.h"

#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))

#define APP_INTERFACE_BOARD_CONFIG_MAX 2048U
#define APP_INTERFACE_BOARD_RECEIPT_MAX 128U
#define APP_INTERFACE_BOARD_RESOURCE_COUNT 11U
#define APP_INTERFACE_BOARD_BOOT_RESERVATION UINT64_C(256)

typedef enum {
    APP_INTERFACE_BOARD_ORIGIN_RUNTIME_ACCEPTED = 1,
    APP_INTERFACE_BOARD_ORIGIN_PREACCEPT,
    APP_INTERFACE_BOARD_ORIGIN_BOOT_INIT,
    APP_INTERFACE_BOARD_ORIGIN_BOOT_RECOVERY
} AppInterfaceBoardOrigin;

enum {
    APP_INTERFACE_BOARD_SNAPSHOT_COMPLETE = 1U << 0,
    APP_INTERFACE_BOARD_SAFETY_ID_PRESENT = 1U << 1,
    APP_INTERFACE_BOARD_PREACCEPT_PRESENT = 1U << 2,
    APP_INTERFACE_BOARD_RESTORE_AUTH_PRESENT = 1U << 3
};

/* 回执须已规范编码，不能直接转储结构体或指针；持久事实不是重建的权限。 */
typedef struct {
    uint32_t schema;
    uint32_t length;
    uint8_t bytes[APP_INTERFACE_BOARD_RECEIPT_MAX];
} AppInterfaceBoardPersistedReceipt;

typedef struct {
    AppInterfaceBoardOrigin origin;
    uint32_t presence;
    uint32_t ordinary_owner;
    uint32_t ordinary_protocol;
    uint32_t remote_mode;
    uint32_t original_r65;
    uint32_t expected_original_mode;
    uint32_t endpoint_address;
    uint64_t device_id;
    uint64_t device_identity_evidence;
    uint32_t ordinary_active_receive;
    uint32_t remote_mode_changed;
    uint32_t transition_generation;
    uint32_t session_generation;
    uint32_t config_generation;
    uint32_t resource_generation;
    uint32_t output_generation;
    uint32_t live_acquired_mask;
    uint32_t persisted_obligations;
    uint32_t cleanup_mask;
    uint32_t resource_phase[APP_INTERFACE_BOARD_RESOURCE_COUNT];
    uint32_t first_fault;
    uint32_t fault_latched;
    uint32_t reset_required;
    uint32_t reset_authorized;
    uint32_t exit_reason;
    uint64_t handover_reservation_id;
    uint32_t handover_generation;
    uint64_t entry_intent_id;
    uint64_t complete_snapshot_id;
    AppInterfaceBoardPersistedReceipt safety_start_identity;
    AppInterfaceBoardPersistedReceipt preaccept_receipt;
    AppInterfaceBoardPersistedReceipt restore_authority;
    /* 完整规范普通值包含原全部输出设置；COMPLETE须有schema/长度，不能只留CRC占位。 */
    uint32_t ordinary_config_schema;
    uint32_t ordinary_config_length;
    uint8_t ordinary_config[APP_INTERFACE_BOARD_CONFIG_MAX];
} AppInterfaceBoardOrdinarySnapshot;

typedef struct {
    uint64_t generation;
    uint64_t boot_incarnation_id;
    uint64_t previous_journal_sequence;
    uint32_t previous_journal_crc32c;
    uint32_t open;
} AppInterfaceBoardBootMarker;

typedef struct {
    AppInterfaceOwner *owner;
    uint8_t (*Clock)(void *, uint64_t *);
    void *clock_context;
    /* 空白介质也必须有真实本地维护权限。 */
    AppInterfaceOwnerResult (*CheckLocalMaintenance)(void *, const void *);
    void *maintenance_context;
    AppInterfaceOwnerResult (*EnterFinalFence)(void *, const AppInterfaceOwnerReceipt *);
    void (*PublishOrdinary)(void *, const AppInterfaceOwnerReceipt *);
    void (*LeaveFinalFence)(void *);
    AppInterfaceOwnerResult (*CheckBootFinalizeFence)(void *);
    AppInterfaceOwnerResult (*ServiceBeforeChunk)(void *);
    uint32_t final_seal_budget_ms;
    void *fence_context;
} AppInterfaceBoardPersistenceConfig;

typedef struct {
    AppInterfaceBoardPersistenceConfig config;
    AppInterfaceBoardOrdinarySnapshot snapshot;
    AppInterfaceBoardOrdinarySnapshot scratch_snapshot;
    AppInterfaceOwnerHandoverIdentity handover;
    AppInterfaceBoardJournalPhase pending_phase;
    uint64_t boot_incarnation_id;
    uint64_t boot_generation;
    uint64_t boot_high_water;
    uint64_t last_journal_sequence;
    AppInterfaceBoardBootMarker previous_marker;
    AppInterfaceBoardBootMarker current_marker;
    uint8_t initialized;
    uint8_t boot_initialized;
    uint8_t marker_previous_read;
    uint8_t snapshot_bound;
    uint8_t local_initialization_authorized;
    uint8_t write_uncertain;
    uint8_t previous_journal_read;
    uint8_t previous_journal_valid;
    uint8_t recovery_required;
    uint64_t previous_journal_sequence;
    uint32_t previous_journal_crc32c;
    uint8_t image[APP_INTERFACE_BOARD_JOURNAL_MAX_BYTES];
    uint8_t frozen_previous_journal[APP_INTERFACE_BOARD_JOURNAL_MAX_BYTES];
} AppInterfaceBoardPersistence;

AppInterfaceOwnerResult AppInterfaceBoardPersistence_Prepare(
    AppInterfaceBoardPersistence *, const AppInterfaceBoardPersistenceConfig *);
/* 双份启动标记与恢复日志已经确认全空后，仅普通启动可只读识别老审计 B。 */
AppInterfaceOwnerResult AppInterfaceBoardPersistence_CheckOrdinaryCounter(uint8_t *legacy_present);
/* 启动拒绝后最多六次只读槽诊断，日志不含原始现场参数。 */
void AppInterfaceBoardPersistence_ReportBootSlots(AppInterfaceBoardPersistence *);
/* 分配前先读旧标记/日志；空白返回NOT_READY，不视为CLOSED。 */
AppInterfaceOwnerResult AppInterfaceBoardPersistence_ReadPreviousMarker(
    AppInterfaceBoardPersistence *, AppInterfaceBoardBootMarker *);
AppInterfaceOwnerResult AppInterfaceBoardPersistence_ReadPreviousJournal(
    AppInterfaceBoardPersistence *, uint8_t *, size_t, size_t *,
    AppInterfaceBoardJournalView *, AppInterfaceBoardOrdinarySnapshot *);
AppInterfaceOwnerResult AppInterfaceBoardPersistence_StartBoot(
    AppInterfaceBoardPersistence *);
AppInterfaceOwnerResult AppInterfaceBoardPersistence_InitializeBlankFromLocalMaintenance(
    AppInterfaceBoardPersistence *, const void *maintenance_receipt);
AppInterfaceOwnerResult AppInterfaceBoardPersistence_ReadBoot(void *, uint64_t *);
AppInterfaceOwnerResult AppInterfaceBoardPersistence_MakeJournalContract(
    AppInterfaceBoardPersistence *, AppInterfaceBoardJournalContract *);
AppInterfaceOwnerResult AppInterfaceBoardPersistence_BindSnapshot(
    AppInterfaceBoardPersistence *, AppInterfaceBoardJournalPhase,
    const AppInterfaceBoardOrdinarySnapshot *);
AppInterfaceOwnerResult AppInterfaceBoardPersistence_WriteEntryIntent(
    AppInterfaceBoardPersistence *, AppInterfaceBoardJournal *,
    const AppInterfaceOwnerHandoverIdentity *, const AppInterfaceBoardOrdinarySnapshot *,
    AppInterfaceOwnerHandoverIntentReceipt *);
AppInterfaceOwnerResult AppInterfaceBoardPersistence_CommitPhase(
    AppInterfaceBoardPersistence *, AppInterfaceBoardJournal *,
    AppInterfaceBoardJournalPhase, const AppInterfaceBoardOrdinarySnapshot *,
    const AppInterfaceOwnerJournal *);
AppInterfaceOwnerResult AppInterfaceBoardPersistence_DecodeSnapshot(
    AppInterfaceBoardPersistence *, const uint8_t *, size_t,
    AppInterfaceBoardJournalView *, AppInterfaceBoardOrdinarySnapshot *);
AppInterfaceOwnerResult AppInterfaceBoardPersistence_OpenBootMarker(
    AppInterfaceBoardPersistence *, uint64_t previous_journal_sequence,
    uint32_t previous_journal_crc32c);
/* 仅启动协调器已预检的最终栅栏可调用CloseBootMarker；成功后须立即发布不可变启动RAM，不能让出调度。 */
AppInterfaceOwnerResult AppInterfaceBoardPersistence_CloseBootMarker(
    AppInterfaceBoardPersistence *);

#endif
#endif
