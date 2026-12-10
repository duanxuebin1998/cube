/* 仅板级日志I/O，不默认线格式或启动身份。 */
#ifndef APP_INTERFACE_BOARD_JOURNAL_H_
#define APP_INTERFACE_BOARD_JOURNAL_H_

#include "app_interface_owner.h"

#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))

#include <stddef.h>

#define APP_INTERFACE_BOARD_JOURNAL_MAX_BYTES 4096U
#define APP_INTERFACE_BOARD_JOURNAL_MAX_COMMIT_BYTES 16U

/* 这里只定义语义值；持久数字编码由另行批准的编解码器决定。 */
typedef enum {
    APP_INTERFACE_BOARD_JOURNAL_ENTRY_INTENT_GATED = 1,
    APP_INTERFACE_BOARD_JOURNAL_ENTRY_RECOVERABLE,
    APP_INTERFACE_BOARD_JOURNAL_SAFETY_ACTIVE,
    APP_INTERFACE_BOARD_JOURNAL_FAULT_LATCHED_RESET_REQUIRED,
    APP_INTERFACE_BOARD_JOURNAL_RESET_AUTHORIZED_RESTORE_PENDING,
    APP_INTERFACE_BOARD_JOURNAL_OLD_MODE_RESTORED,
    APP_INTERFACE_BOARD_JOURNAL_LATE_INIT_PENDING,
    APP_INTERFACE_BOARD_JOURNAL_ORDINARY_PROVEN,
    APP_INTERFACE_BOARD_JOURNAL_ORDINARY_PROVEN_AUTHORIZED,
    APP_INTERFACE_BOARD_JOURNAL_CLOSED
} AppInterfaceBoardJournalPhase;

typedef enum {
    APP_INTERFACE_BOARD_JOURNAL_SLOT_EMPTY = 0,
    APP_INTERFACE_BOARD_JOURNAL_SLOT_VALID,
    APP_INTERFACE_BOARD_JOURNAL_SLOT_INCOMPLETE,
    APP_INTERFACE_BOARD_JOURNAL_SLOT_INVALID
} AppInterfaceBoardJournalSlotState;

typedef struct {
    uint32_t format_version;
    AppInterfaceBoardJournalPhase phase;
    uint64_t boot_incarnation_id;
    uint64_t durable_sequence;
    AppInterfaceOwnerJournal owner;
    /* Debug V1种类：1已接受运行、2预接受、3 BOOT_INIT、4 BOOT_RECOVERY；BOOT不携带运行身份。 */
    uint32_t origin;
    uint32_t snapshot_presence;
    uint64_t handover_reservation_id;
    uint32_t handover_generation;
} AppInterfaceBoardJournalView;

/* Encode/Decode须实现已批准的完整普通模式/端点/意图快照、版本与CRC；Decode核提交标记和全部必需字段，不能只核CRC。启动恢复从ReadPrevious取得原始选中映像；本传输层无后备格式，单独绑定的board_persistence只实现Debug V1，不定义生产格式或授予准入。 */
typedef struct {
    uint32_t format_version;
    uint32_t record_bytes;
    uint32_t commit_offset;
    uint32_t commit_bytes;
    uint8_t uncommitted_marker[APP_INTERFACE_BOARD_JOURNAL_MAX_COMMIT_BYTES];
    AppInterfaceOwnerResult (*ReadBootIncarnation)(void *, uint64_t *);
    AppInterfaceOwnerResult (*Clock)(void *, uint64_t *);
    AppInterfaceOwnerResult (*ProjectOwnerWrite)(void *,
        const AppInterfaceOwnerJournal *, uint64_t,
        AppInterfaceBoardJournalView *);
    AppInterfaceOwnerResult (*CheckBinding)(void *,
        const AppInterfaceBoardJournalView *);
    AppInterfaceOwnerResult (*Encode)(void *,
        const AppInterfaceBoardJournalView *, uint8_t *, size_t);
    AppInterfaceOwnerResult (*Decode)(void *, const uint8_t *, size_t,
        AppInterfaceBoardJournalSlotState *, AppInterfaceBoardJournalView *);
    AppInterfaceOwnerResult (*CheckHandover)(void *,
        const AppInterfaceOwnerHandoverIdentity *);
    /* 在暂存及标记后独立完整回读的整帧间调用；只维护既有AO owner，不延期、不让出调度、不重入日志、不嵌套FRAM事务。 */
    AppInterfaceOwnerResult (*ServiceBeforeChunk)(void *);
    /* 安装须给出有依据的墙钟预算：标记写20ms加独立读15ms已需35ms以上；EnterFinalFence还须容纳末读块、两槽完整CRC及RAM发布，且不超过原AO/动作截止。 */
    uint32_t final_seal_budget_ms;
    /* Enter先验并冻结普通RAM映像，阻止TRIP/门/消费者/域回调且保留独立禁止；不能屏蔽HAL时间中断。末个标记后读块前无FRAM票地重入，刷新维护和映像凭据，不延期或换票；持久CLOSED后Publish/Leave无失败或超时返回。 */
    AppInterfaceOwnerResult (*EnterFinalFence)(void *,
        const AppInterfaceOwnerReceipt *);
    void (*PublishOrdinary)(void *, const AppInterfaceOwnerReceipt *);
    void (*LeaveFinalFence)(void *);
    void *context;
} AppInterfaceBoardJournalContract;

typedef struct {
    AppInterfaceBoardJournalContract contract;
    AppInterfaceBoardJournalView selected;
    AppInterfaceOwnerReceipt publication;
    uint8_t images[2][APP_INTERFACE_BOARD_JOURNAL_MAX_BYTES];
    uint8_t write_image[APP_INTERFACE_BOARD_JOURNAL_MAX_BYTES];
    uint8_t staged_image[APP_INTERFACE_BOARD_JOURNAL_MAX_BYTES];
    uint8_t selected_slot;
    uint8_t initialized;
    uint8_t selected_valid;
    uint8_t incomplete_present;
    uint8_t write_outcome_unknown;
    uint8_t publication_valid;
} AppInterfaceBoardJournal;

/* Prepare只调用一次，要求全零且长期有效的上下文；缺格式/启动/绑定返回NOT_READY且无I/O，不初始化擦除介质或分配启动编号。 */
AppInterfaceOwnerResult AppInterfaceBoardJournal_Prepare(
    AppInterfaceBoardJournal *, const AppInterfaceBoardJournalContract *);

/* 独立类型FRAM事务读取两保留槽；空白/无效不能成为CLOSED，旧启动有效日志只用于NO_CANDIDATE恢复，不是当前运行票。 */
AppInterfaceOwnerResult AppInterfaceBoardJournal_ReadPrevious(
    AppInterfaceBoardJournal *, uint8_t *, size_t, size_t *,
    AppInterfaceBoardJournalView *);

/* 可移植owner适配；ACTIVE须协调器明确投影阶段，CLOSED必须走FinalizeClosed，不用分离写/读替代。 */
AppInterfaceOwnerResult AppInterfaceBoardJournal_WriteJournal(
    void *, const AppInterfaceOwnerJournal *);
AppInterfaceOwnerResult AppInterfaceBoardJournal_ReadJournal(
    void *, AppInterfaceOwnerJournal *);

AppInterfaceOwnerResult AppInterfaceBoardJournal_ReadEntryIntent(
    void *, const AppInterfaceOwnerTicket *, AppInterfaceBoardJournalView *);
/* 预接受身份与运行票严格分离。 */
AppInterfaceOwnerResult AppInterfaceBoardJournal_CommitView(
    AppInterfaceBoardJournal *, const AppInterfaceBoardJournalView *);
AppInterfaceOwnerResult AppInterfaceBoardJournal_ReadHandoverIntent(
    void *, const AppInterfaceOwnerHandoverIdentity *,
    AppInterfaceOwnerHandoverIntentReceipt *);

/* 单次调用进入栅栏、写非活动槽、独立回读持久CLOSED、立即发布预检RAM并退出；不替代生产协调器或授予准入。 */
AppInterfaceOwnerResult AppInterfaceBoardJournal_FinalizeClosed(
    AppInterfaceBoardJournal *, const AppInterfaceOwnerJournal *,
    const AppInterfaceOwnerReceipt *, uint64_t ram_publication_id);
AppInterfaceOwnerResult AppInterfaceBoardJournal_ReadClosedPublication(
    void *, const AppInterfaceOwnerTicket *, AppInterfaceOwnerReceipt *);

#endif
#endif
