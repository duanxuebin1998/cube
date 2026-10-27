/* 独立Debug真实FRAM传输；格式和启动政策须显式提供。 */
#include "app_interface_board_journal.h"

#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)

#include "Safety/Internal/Arbiter/safety_fram_internal.h"

#include <string.h>

_Static_assert(APP_INTERFACE_BOARD_JOURNAL_MAX_BYTES ==
    SAFETY_FRAM_RESTORE_JOURNAL_SLOT_SIZE, "Journal reserved slot size");
_Static_assert(SAFETY_FRAM_RESTORE_JOURNAL_A +
    SAFETY_FRAM_RESTORE_JOURNAL_SLOT_SIZE <= SAFETY_FRAM_RESTORE_JOURNAL_B,
    "Journal slots overlap");

/* 核日志已装配状态，缺绑定不访问FRAM。 */
static uint8_t Journal_Ready(const AppInterfaceBoardJournal *journal)
{
    return (uint8_t)((journal != NULL) && (journal->initialized != 0U));
}

/* 映射FRAM返回值并保留失败语义，不改为成功。 */
static AppInterfaceOwnerResult Journal_Map(SafetyFramStatus result)
{
    if (result == SAFETY_FRAM_OK) { return APP_INTERFACE_OWNER_OK; }
    if (result == SAFETY_FRAM_BUSY) { return APP_INTERFACE_OWNER_PENDING; }
    return APP_INTERFACE_OWNER_FAILED;
}

/* 计算已批准槽内地址，不引入新存储区域。 */
static uint32_t Journal_Address(uint8_t slot)
{
    return (slot == 0U) ? SAFETY_FRAM_RESTORE_JOURNAL_A :
        SAFETY_FRAM_RESTORE_JOURNAL_B;
}

/* 每次实际事务有界；分块沿用原类型票，任何调度边界前归还。 */
static SafetyFramStatus Journal_ServiceChunk(AppInterfaceBoardJournal *journal)
{
    if ((journal->contract.ServiceBeforeChunk != NULL) &&
        (journal->contract.ServiceBeforeChunk(journal->contract.context) != APP_INTERFACE_OWNER_OK)) {
        return SAFETY_FRAM_STATE_ERROR;
    }
    return SAFETY_FRAM_OK;
}

/* 在原票窗口内分块写入，不跨调度边界保留票。 */
static SafetyFramStatus Journal_WriteChunks(AppInterfaceBoardJournal *journal,
    SafetyFramTransaction transaction,
    const uint8_t *bytes, uint32_t length)
{
    uint32_t offset;
    SafetyFramStatus status = SAFETY_FRAM_OK;
    for (offset = 0U; (offset < length) && (status == SAFETY_FRAM_OK); offset += 64U) {
        const uint32_t chunk = ((length - offset) < 64U) ? length - offset : 64U;
        status = Journal_ServiceChunk(journal);
        if (status == SAFETY_FRAM_OK) {
            status = SafetyFram_WriteChunk(transaction, offset, bytes + offset, chunk);
        }
    }
    return status;
}

/* 用独立读事务取完整分块，不用写缓存充当回读。 */
static SafetyFramStatus Journal_ReadChunks(AppInterfaceBoardJournal *journal,
    SafetyFramTransaction transaction,
    uint8_t *bytes, uint32_t length)
{
    uint32_t offset;
    SafetyFramStatus status = SAFETY_FRAM_OK;
    for (offset = 0U; (offset < length) && (status == SAFETY_FRAM_OK); offset += 64U) {
        const uint32_t chunk = ((length - offset) < 64U) ? length - offset : 64U;
        status = Journal_ServiceChunk(journal);
        if (status == SAFETY_FRAM_OK) {
            status = SafetyFram_Read(transaction, offset, bytes + offset, chunk);
        }
    }
    return status;
}

/* 比较日志owner身份，不因序号相同忽略票来源。 */
static uint8_t Journal_OwnerEqual(const AppInterfaceOwnerJournal *a,
    const AppInterfaceOwnerJournal *b)
{
    return (uint8_t)((a->domain == b->domain) && (a->stage == b->stage) &&
        (a->sequence == b->sequence) && (a->ticket == b->ticket) &&
        (a->generation == b->generation) && (a->action_id == b->action_id) &&
        (a->config_generation == b->config_generation) &&
        (a->resource_generation == b->resource_generation) &&
        (a->output_generation == b->output_generation) &&
        (a->issued_at_ms == b->issued_at_ms) && (a->deadline_ms == b->deadline_ms));
}

/* 核日志语义字段，CRC通过也不能省略阶段检查。 */
static uint8_t Journal_ViewValid(const AppInterfaceBoardJournal *journal,
    const AppInterfaceBoardJournalView *view)
{
    const AppInterfaceOwnerJournal absent = {0};
    if (!((view->format_version == journal->contract.format_version) &&
        (view->phase >= APP_INTERFACE_BOARD_JOURNAL_ENTRY_INTENT_GATED) &&
        (view->phase <= APP_INTERFACE_BOARD_JOURNAL_CLOSED) &&
        (view->boot_incarnation_id != 0U) && (view->boot_incarnation_id != UINT64_MAX) &&
        (view->durable_sequence != 0U) && (view->durable_sequence != UINT64_MAX))) {
        return 0U;
    }
    if ((view->origin == 3U) || (view->origin == 4U)) {
        return (uint8_t)((Journal_OwnerEqual(&view->owner, &absent) != 0U) &&
            (view->handover_reservation_id == 0U) && (view->handover_generation == 0U));
    }
    if (view->origin == 2U) {
        return (uint8_t)((view->phase == APP_INTERFACE_BOARD_JOURNAL_ENTRY_INTENT_GATED) &&
            (view->handover_reservation_id != 0U) && (view->handover_generation != 0U) &&
            (view->handover_reservation_id != UINT64_MAX) && (view->handover_generation != UINT32_MAX) &&
            (Journal_OwnerEqual(&view->owner, &absent) != 0U));
    }
    return (uint8_t)((view->origin == 1U) &&
        (view->owner.domain == APP_INTERFACE_OWNER_BOARD) &&
        (view->owner.sequence != 0U) && (view->owner.sequence != UINT64_MAX) &&
        (view->owner.ticket != 0U) && (view->owner.ticket != UINT64_MAX) &&
        (view->owner.generation != 0U) && (view->owner.generation != UINT32_MAX) &&
        ((view->phase == APP_INTERFACE_BOARD_JOURNAL_CLOSED) ?
         (view->owner.stage == APP_INTERFACE_OWNER_JOURNAL_CLOSED) :
         (view->owner.stage == APP_INTERFACE_OWNER_JOURNAL_ACTIVE)));
}

/* 读取真实启动provider，不以旧日志授当前运行权。 */
static AppInterfaceOwnerResult Journal_Boot(AppInterfaceBoardJournal *journal,
    uint64_t *boot)
{
    AppInterfaceOwnerResult result;
    if (Journal_Ready(journal) == 0U) { return APP_INTERFACE_OWNER_NOT_READY; }
    *boot = 0U;
    result = journal->contract.ReadBootIncarnation(journal->contract.context, boot);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    return ((*boot != 0U) && (*boot != UINT64_MAX)) ? APP_INTERFACE_OWNER_OK :
        APP_INTERFACE_OWNER_NOT_READY;
}

/* 独立读一个实际槽并解码，不接受未提交正文。 */
static AppInterfaceOwnerResult Journal_ReadSlot(AppInterfaceBoardJournal *journal,
    uint8_t slot)
{
    const SafetyFramTransaction transaction = SafetyFram_Begin(
        SAFETY_FRAM_OWNER_RESTORE_JOURNAL, Journal_Address(slot),
        journal->contract.record_bytes, SAFETY_FRAM_READ);
    SafetyFramStatus status;
    SafetyFramStatus ended;
    if (transaction.status != SAFETY_FRAM_OK) { return Journal_Map(transaction.status); }
    status = Journal_ReadChunks(journal, transaction, journal->images[slot],
        journal->contract.record_bytes);
    ended = SafetyFram_End(transaction);
    return Journal_Map((ended == SAFETY_FRAM_OK) ? status : ended);
}

/* 一次性绑定实际日志合同，缺项无I/O返回。 */
AppInterfaceOwnerResult AppInterfaceBoardJournal_Prepare(
    AppInterfaceBoardJournal *journal, const AppInterfaceBoardJournalContract *contract)
{
    AppInterfaceBoardJournalContract frozen;
    if ((journal == NULL) || (contract == NULL)) { return APP_INTERFACE_OWNER_NOT_READY; }
    if (journal->initialized != 0U) { return APP_INTERFACE_OWNER_FAILED; }
    if ((contract->format_version == 0U) || (contract->record_bytes == 0U) ||
        (contract->record_bytes > APP_INTERFACE_BOARD_JOURNAL_MAX_BYTES) ||
        (contract->commit_bytes == 0U) ||
        (contract->commit_bytes > APP_INTERFACE_BOARD_JOURNAL_MAX_COMMIT_BYTES) ||
        (contract->commit_offset >= contract->record_bytes) ||
        (contract->commit_bytes > contract->record_bytes - contract->commit_offset) ||
        (contract->ReadBootIncarnation == NULL) || (contract->Clock == NULL) ||
        (contract->ProjectOwnerWrite == NULL) || (contract->CheckBinding == NULL) ||
        (contract->Encode == NULL) || (contract->Decode == NULL)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    frozen = *contract;
    (void)memset(journal, 0, sizeof(*journal));
    journal->contract = frozen;
    journal->initialized = 1U;
    return APP_INTERFACE_OWNER_OK;
}

/* 应用线程读取两槽选中旧日志，空白不视为完成。 */
AppInterfaceOwnerResult AppInterfaceBoardJournal_ReadPrevious(
    AppInterfaceBoardJournal *journal, uint8_t *raw_image, size_t capacity,
    size_t *out_length, AppInterfaceBoardJournalView *out_view)
{
    AppInterfaceBoardJournalView views[2];
    AppInterfaceBoardJournalSlotState states[2];
    AppInterfaceOwnerResult result;
    uint64_t boot;
    uint8_t slot;
    uint8_t selected;
    if (out_length != NULL) { *out_length = 0U; }
    if (out_view != NULL) { (void)memset(out_view, 0, sizeof(*out_view)); }
    if ((out_length == NULL) || (out_view == NULL) ||
        ((raw_image == NULL) && (capacity != 0U))) { return APP_INTERFACE_OWNER_FAILED; }
    if (Journal_Ready(journal) == 0U) { return APP_INTERFACE_OWNER_NOT_READY; }
    if ((raw_image != NULL) && (capacity < journal->contract.record_bytes)) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    /* 恢复读取也须真实初始化的启动provider；可返回上一启动的映像，不可据此签发当前执行权。 */
    result = Journal_Boot(journal, &boot);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    journal->selected_valid = 0U;
    journal->incomplete_present = 0U;
    for (slot = 0U; slot < 2U; slot++) {
        result = Journal_ReadSlot(journal, slot);
        if (result != APP_INTERFACE_OWNER_OK) { return result; }
        (void)memset(&views[slot], 0, sizeof(views[slot]));
        states[slot] = APP_INTERFACE_BOARD_JOURNAL_SLOT_INVALID;
        result = journal->contract.Decode(journal->contract.context,
            journal->images[slot], journal->contract.record_bytes,
            &states[slot], &views[slot]);
        if (result != APP_INTERFACE_OWNER_OK) { return result; }
        if (((uint32_t)states[slot] >= (uint32_t)APP_INTERFACE_BOARD_JOURNAL_SLOT_INVALID) ||
            ((states[slot] == APP_INTERFACE_BOARD_JOURNAL_SLOT_VALID) &&
             (Journal_ViewValid(journal, &views[slot]) == 0U))) {
            return APP_INTERFACE_OWNER_FAILED;
        }
        if (states[slot] == APP_INTERFACE_BOARD_JOURNAL_SLOT_INCOMPLETE) {
            journal->incomplete_present = 1U;
        }
    }
    if ((states[0] != APP_INTERFACE_BOARD_JOURNAL_SLOT_VALID) &&
        (states[1] != APP_INTERFACE_BOARD_JOURNAL_SLOT_VALID)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    selected = (states[0] == APP_INTERFACE_BOARD_JOURNAL_SLOT_VALID) ? 0U : 1U;
    if ((states[0] == APP_INTERFACE_BOARD_JOURNAL_SLOT_VALID) &&
        (states[1] == APP_INTERFACE_BOARD_JOURNAL_SLOT_VALID)) {
        if (views[0].durable_sequence == views[1].durable_sequence) {
            if (memcmp(journal->images[0], journal->images[1],
                       journal->contract.record_bytes) != 0) {
                return APP_INTERFACE_OWNER_FAILED;
            }
        } else if (views[1].durable_sequence > views[0].durable_sequence) {
            selected = 1U;
        }
    }
    journal->selected = views[selected];
    journal->selected_slot = selected;
    journal->selected_valid = 1U;
    *out_view = journal->selected;
    *out_length = journal->contract.record_bytes;
    if (raw_image != NULL) {
        (void)memcpy(raw_image, journal->images[selected], journal->contract.record_bytes);
    }
    return APP_INTERFACE_OWNER_OK;
}

/* 核当前日志绑定和启动身份，不给历史票续期。 */
static AppInterfaceOwnerResult Journal_Current(AppInterfaceBoardJournal *journal,
    AppInterfaceBoardJournalView *view)
{
    uint64_t boot;
    size_t length;
    AppInterfaceOwnerResult result = AppInterfaceBoardJournal_ReadPrevious(
        journal, NULL, 0U, &length, view);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    result = Journal_Boot(journal, &boot);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    if ((view->boot_incarnation_id != boot) || (journal->incomplete_present != 0U)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    return journal->contract.CheckBinding(journal->contract.context, view);
}

/* 正文已在无效标记下独立回读；新写票只能改16字节标记，再由独立读票确认；该短读只是预检，持久发布仍须两槽完整映像。 */
static AppInterfaceOwnerResult Journal_SealMarker(AppInterfaceBoardJournal *journal,
    uint8_t target)
{
    uint8_t verify[APP_INTERFACE_BOARD_JOURNAL_MAX_COMMIT_BYTES];
    const uint32_t length = journal->contract.commit_bytes;
    const uint32_t address = Journal_Address(target) + journal->contract.commit_offset;
    const uint8_t *expected = journal->write_image + journal->contract.commit_offset;
    SafetyFramTransaction transaction = SafetyFram_Begin(
        SAFETY_FRAM_OWNER_RESTORE_JOURNAL, address, length, SAFETY_FRAM_WRITE);
    SafetyFramStatus status;
    SafetyFramStatus ended;
    if (transaction.status != SAFETY_FRAM_OK) { return Journal_Map(transaction.status); }
    status = SafetyFram_WriteChunk(transaction, 0U, expected, length);
    ended = SafetyFram_End(transaction);
    if (ended != SAFETY_FRAM_OK) { return Journal_Map(ended); }
    if (status != SAFETY_FRAM_OK) { return Journal_Map(status); }
    transaction = SafetyFram_Begin(SAFETY_FRAM_OWNER_RESTORE_JOURNAL,
        address, length, SAFETY_FRAM_READ);
    if (transaction.status != SAFETY_FRAM_OK) { return Journal_Map(transaction.status); }
    status = SafetyFram_Read(transaction, 0U, verify, length);
    ended = SafetyFram_End(transaction);
    if (ended != SAFETY_FRAM_OK) { return Journal_Map(ended); }
    if (status != SAFETY_FRAM_OK) { return Journal_Map(status); }
    return (memcmp(verify, expected, length) == 0) ? APP_INTERFACE_OWNER_OK : APP_INTERFACE_OWNER_FAILED;
}

/* 保留已批准的标记后复核：两槽各独立读满4096字节，解码版本/CRC/全字段、比较新映像并选序号；末块前维护AO，最终验收后只发布RAM。 */
static AppInterfaceOwnerResult Journal_ReadFinalPair(AppInterfaceBoardJournal *journal,
    uint8_t target, const AppInterfaceBoardJournalView *written,
    const AppInterfaceOwnerReceipt *publication)
{
    AppInterfaceBoardJournalView views[2];
    AppInterfaceBoardJournalSlotState states[2];
    AppInterfaceOwnerResult result;
    SafetyFramTransaction transaction;
    SafetyFramStatus status;
    SafetyFramStatus ended;
    AppInterfaceOwnerReceipt bound = *publication;
    const uint32_t length = journal->contract.record_bytes;
    const uint32_t prefix = length - 64U;
    uint8_t slot;

    result = Journal_ReadSlot(journal, 0U);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    transaction = SafetyFram_Begin(SAFETY_FRAM_OWNER_RESTORE_JOURNAL,
        Journal_Address(1U), prefix, SAFETY_FRAM_READ);
    if (transaction.status != SAFETY_FRAM_OK) { return Journal_Map(transaction.status); }
    status = Journal_ReadChunks(journal, transaction, journal->images[1], prefix);
    ended = SafetyFram_End(transaction);
    result = Journal_Map((ended == SAFETY_FRAM_OK) ? status : ended);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }

    /* 实际owner复核门/时钟、维护同一AO并重建不可变发布映像时，不持FRAM票。 */
    if (Journal_ServiceChunk(journal) != SAFETY_FRAM_OK) { return APP_INTERFACE_OWNER_NOT_READY; }
    bound.durable_closed_id = written->durable_sequence;
    result = journal->contract.EnterFinalFence(journal->contract.context, &bound);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    transaction = SafetyFram_Begin(SAFETY_FRAM_OWNER_RESTORE_JOURNAL,
        Journal_Address(1U) + prefix, 64U, SAFETY_FRAM_READ);
    if (transaction.status != SAFETY_FRAM_OK) { return Journal_Map(transaction.status); }
    status = SafetyFram_Read(transaction, 0U, journal->images[1] + prefix, 64U);
    ended = SafetyFram_End(transaction);
    result = Journal_Map((ended == SAFETY_FRAM_OK) ? status : ended);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }

    for (slot = 0U; slot < 2U; slot++) {
        (void)memset(&views[slot], 0, sizeof(views[slot]));
        states[slot] = APP_INTERFACE_BOARD_JOURNAL_SLOT_INVALID;
        result = journal->contract.Decode(journal->contract.context,
            journal->images[slot], length, &states[slot], &views[slot]);
        if (result != APP_INTERFACE_OWNER_OK) { return result; }
        if ((states[slot] != APP_INTERFACE_BOARD_JOURNAL_SLOT_VALID) &&
            (states[slot] != APP_INTERFACE_BOARD_JOURNAL_SLOT_EMPTY)) {
            return APP_INTERFACE_OWNER_FAILED;
        }
        if ((states[slot] == APP_INTERFACE_BOARD_JOURNAL_SLOT_VALID) &&
            (Journal_ViewValid(journal, &views[slot]) == 0U)) {
            return APP_INTERFACE_OWNER_FAILED;
        }
    }
    if ((states[target] != APP_INTERFACE_BOARD_JOURNAL_SLOT_VALID) ||
        (memcmp(journal->images[target], journal->write_image, length) != 0) ||
        (views[target].format_version != written->format_version) ||
        (views[target].phase != written->phase) ||
        (views[target].boot_incarnation_id != written->boot_incarnation_id) ||
        (views[target].durable_sequence != written->durable_sequence) ||
        (views[target].origin != written->origin) ||
        (views[target].snapshot_presence != written->snapshot_presence) ||
        (views[target].handover_reservation_id != written->handover_reservation_id) ||
        (views[target].handover_generation != written->handover_generation) ||
        (Journal_OwnerEqual(&views[target].owner, &written->owner) == 0U) ||
        ((states[target ^ 1U] == APP_INTERFACE_BOARD_JOURNAL_SLOT_VALID) &&
         (views[target ^ 1U].durable_sequence >= written->durable_sequence))) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    return APP_INTERFACE_OWNER_OK;
}

/* 最终栅栏前暂存；标记后仍须独立回读两完整槽，最后读块前维护AO。 */
static AppInterfaceOwnerResult Journal_WritePrepared(AppInterfaceBoardJournal *journal,
    const AppInterfaceOwnerJournal *record, AppInterfaceBoardJournalView *written,
    const AppInterfaceBoardJournalView *prepared, const AppInterfaceOwnerReceipt *publication)
{
    AppInterfaceBoardJournalView previous;
    AppInterfaceBoardJournalView checked;
    AppInterfaceBoardJournalSlotState state = APP_INTERFACE_BOARD_JOURNAL_SLOT_INVALID;
    SafetyFramTransaction transaction;
    SafetyFramStatus status;
    SafetyFramStatus ended;
    AppInterfaceOwnerResult result;
    uint64_t boot;
    size_t length;
    uint8_t target;
    uint8_t fence_entered = 0U;
    result = Journal_Boot(journal, &boot);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    result = AppInterfaceBoardJournal_ReadPrevious(journal, NULL, 0U, &length, &previous);
    if ((result == APP_INTERFACE_OWNER_NOT_READY) && (prepared != NULL) &&
        (prepared->origin == 3U) &&
        (prepared->phase == APP_INTERFACE_BOARD_JOURNAL_CLOSED)) {
        uint8_t index;
        for (index = 0U; index < 2U; index++) {
            state = APP_INTERFACE_BOARD_JOURNAL_SLOT_INVALID;
            result = journal->contract.Decode(journal->contract.context,
                journal->images[index], journal->contract.record_bytes, &state, &checked);
            if ((result != APP_INTERFACE_OWNER_OK) ||
                (state != APP_INTERFACE_BOARD_JOURNAL_SLOT_EMPTY)) {
                return APP_INTERFACE_OWNER_NOT_READY;
            }
        }
        (void)memset(&previous, 0, sizeof(previous));
        journal->selected_slot = 1U;
        result = APP_INTERFACE_OWNER_OK;
    }
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    if (journal->incomplete_present != 0U) { return APP_INTERFACE_OWNER_NOT_READY; }
    (void)memset(written, 0, sizeof(*written));
    if (prepared != NULL) {
        *written = *prepared;
    } else {
        result = journal->contract.ProjectOwnerWrite(journal->contract.context,
            record, boot, written);
    }
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    if ((Journal_ViewValid(journal, written) == 0U) ||
        (written->boot_incarnation_id != boot) ||
        (written->durable_sequence <= previous.durable_sequence) ||
        ((record != NULL) && (Journal_OwnerEqual(&written->owner, record) == 0U))) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    result = journal->contract.CheckBinding(journal->contract.context, written);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    result = journal->contract.Encode(journal->contract.context, written,
        journal->write_image, journal->contract.record_bytes);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    result = journal->contract.Decode(journal->contract.context, journal->write_image,
        journal->contract.record_bytes, &state, &checked);
    if ((result != APP_INTERFACE_OWNER_OK) ||
        (state != APP_INTERFACE_BOARD_JOURNAL_SLOT_VALID) ||
        (checked.phase != written->phase) ||
        (checked.boot_incarnation_id != written->boot_incarnation_id) ||
        (checked.durable_sequence != written->durable_sequence) ||
        (Journal_ViewValid(journal, &checked) == 0U) ||
        (Journal_OwnerEqual(&checked.owner, &written->owner) == 0U) ||
        (checked.origin != written->origin) ||
        (checked.handover_reservation_id != written->handover_reservation_id) ||
        (checked.handover_generation != written->handover_generation)) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    if (memcmp(journal->write_image + journal->contract.commit_offset,
               journal->contract.uncommitted_marker, journal->contract.commit_bytes) == 0) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    (void)memcpy(journal->staged_image, journal->write_image, journal->contract.record_bytes);
    (void)memcpy(journal->staged_image + journal->contract.commit_offset,
        journal->contract.uncommitted_marker, journal->contract.commit_bytes);
    target = (uint8_t)(journal->selected_slot ^ 1U);
    transaction = SafetyFram_Begin(SAFETY_FRAM_OWNER_RESTORE_JOURNAL,
        Journal_Address(target), journal->contract.record_bytes, SAFETY_FRAM_WRITE);
    if (transaction.status != SAFETY_FRAM_OK) { return Journal_Map(transaction.status); }
    journal->write_outcome_unknown = 1U;
    journal->publication_valid = 0U;
    status = Journal_ServiceChunk(journal);
    if (status == SAFETY_FRAM_OK) {
        status = SafetyFram_WriteChunk(transaction, journal->contract.commit_offset,
            journal->contract.uncommitted_marker, journal->contract.commit_bytes);
    }
    if (status == SAFETY_FRAM_OK) {
        status = Journal_WriteChunks(journal, transaction, journal->staged_image,
            journal->contract.record_bytes);
    }
    ended = SafetyFram_End(transaction);
    result = Journal_Map((ended == SAFETY_FRAM_OK) ? status : ended);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    /* 独立READ事务，不把写票回显当读证据；单写者在封存前保持已验正文不变。 */
    result = Journal_ReadSlot(journal, target);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    if (memcmp(journal->images[target], journal->staged_image,
               journal->contract.record_bytes) != 0) { return APP_INTERFACE_OWNER_FAILED; }
    result = journal->contract.CheckBinding(journal->contract.context, written);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    if (Journal_ServiceChunk(journal) != SAFETY_FRAM_OK) { return APP_INTERFACE_OWNER_NOT_READY; }
    if (publication != NULL) {
        AppInterfaceOwnerReceipt bound = *publication;
        bound.durable_closed_id = written->durable_sequence;
        result = journal->contract.EnterFinalFence(journal->contract.context, &bound);
        if (result != APP_INTERFACE_OWNER_OK) { return result; }
        fence_entered = 1U;
    }
    result = Journal_SealMarker(journal, target);
    if (result != APP_INTERFACE_OWNER_OK) {
        if (fence_entered != 0U) { journal->contract.LeaveFinalFence(journal->contract.context); }
        return result;
    }
    if (publication != NULL) {
        result = Journal_ReadFinalPair(journal, target, written, publication);
        if (result != APP_INTERFACE_OWNER_OK) {
            journal->contract.LeaveFinalFence(journal->contract.context);
            return result;
        }
    } else {
        (void)memcpy(journal->images[target] + journal->contract.commit_offset,
            journal->write_image + journal->contract.commit_offset, journal->contract.commit_bytes);
    }
    /* 标记后完整验收已通过；之后只有RAM赋值和不可变发布，不读时钟、不核provider、不作I/O。 */
    journal->selected = *written;
    journal->selected_slot = target;
    journal->selected_valid = 1U;
    journal->incomplete_present = 0U;
    journal->write_outcome_unknown = 0U;
    if (publication != NULL) { return APP_INTERFACE_OWNER_OK; }
    result = AppInterfaceBoardJournal_ReadPrevious(journal, NULL, 0U, &length, &checked);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    if ((journal->selected_slot != target) ||
        (memcmp(journal->images[target], journal->write_image,
                journal->contract.record_bytes) != 0) ||
        (checked.durable_sequence != written->durable_sequence) ||
        (checked.phase != written->phase) ||
        (checked.boot_incarnation_id != written->boot_incarnation_id) ||
        (Journal_OwnerEqual(&checked.owner, &written->owner) == 0U) ||
        (checked.origin != written->origin) ||
        (checked.handover_reservation_id != written->handover_reservation_id) ||
        (checked.handover_generation != written->handover_generation)) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    journal->write_outcome_unknown = 0U;
    return APP_INTERFACE_OWNER_OK;
}

/* 转接原事务日志写入；板级CLOSED仍须同栅栏入口。 */
AppInterfaceOwnerResult AppInterfaceBoardJournal_WriteJournal(
    void *context, const AppInterfaceOwnerJournal *record)
{
    AppInterfaceBoardJournal *journal = context;
    AppInterfaceBoardJournalView written;
    if (Journal_Ready(journal) == 0U) { return APP_INTERFACE_OWNER_NOT_READY; }
    if ((record == NULL) || (record->domain != APP_INTERFACE_OWNER_BOARD)) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    /* 分离的可移植写/读不能承担板级CLOSED与RAM发布的同一栅栏。 */
    if (record->stage == APP_INTERFACE_OWNER_JOURNAL_CLOSED) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    return Journal_WritePrepared(journal, record, &written, NULL, NULL);
}

/* 以明确视图提交阶段，不凭请求目标填资源事实。 */
AppInterfaceOwnerResult AppInterfaceBoardJournal_CommitView(
    AppInterfaceBoardJournal *journal, const AppInterfaceBoardJournalView *view)
{
    AppInterfaceBoardJournalView written;
    if (Journal_Ready(journal) == 0U) { return APP_INTERFACE_OWNER_NOT_READY; }
    if (view == NULL) { return APP_INTERFACE_OWNER_FAILED; }
    if ((view->phase == APP_INTERFACE_BOARD_JOURNAL_CLOSED) && (view->origin != 3U)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    return Journal_WritePrepared(journal, NULL, &written, view, NULL);
}

/* 独立读持久交接意图，不能由预约RAM反推成功。 */
AppInterfaceOwnerResult AppInterfaceBoardJournal_ReadHandoverIntent(void *context,
    const AppInterfaceOwnerHandoverIdentity *identity,
    AppInterfaceOwnerHandoverIntentReceipt *out_receipt)
{
    AppInterfaceBoardJournal *journal = context;
    AppInterfaceBoardJournalView view;
    AppInterfaceOwnerResult result;
    uint64_t now;
    if (out_receipt == NULL) { return APP_INTERFACE_OWNER_FAILED; }
    (void)memset(out_receipt, 0, sizeof(*out_receipt));
    if ((Journal_Ready(journal) == 0U) || (identity == NULL) ||
        (journal->contract.CheckHandover == NULL)) { return APP_INTERFACE_OWNER_NOT_READY; }
    result = journal->contract.CheckHandover(journal->contract.context, identity);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    result = Journal_Current(journal, &view);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    if ((view.origin != 2U) ||
        (view.phase != APP_INTERFACE_BOARD_JOURNAL_ENTRY_INTENT_GATED) ||
        (view.handover_reservation_id != identity->reservation_id) ||
        (view.handover_generation != identity->generation)) { return APP_INTERFACE_OWNER_NOT_READY; }
    result = journal->contract.Clock(journal->contract.context, &now);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    out_receipt->authority_owner = journal;
    out_receipt->identity = *identity;
    out_receipt->boot_incarnation_id = view.boot_incarnation_id;
    out_receipt->durable_intent_id = view.durable_sequence;
    out_receipt->captured_at_ms = now;
    return APP_INTERFACE_OWNER_OK;
}

/* 将实际日志读取结果投影给owner，不重签票。 */
AppInterfaceOwnerResult AppInterfaceBoardJournal_ReadJournal(
    void *context, AppInterfaceOwnerJournal *out_record)
{
    AppInterfaceBoardJournal *journal = context;
    AppInterfaceBoardJournalView view;
    AppInterfaceOwnerResult result;
    if (out_record == NULL) { return APP_INTERFACE_OWNER_FAILED; }
    (void)memset(out_record, 0, sizeof(*out_record));
    result = Journal_Current(journal, &view);
    if (result == APP_INTERFACE_OWNER_OK) { *out_record = view.owner; }
    return result;
}

/* 读取实际入口意图，阶段与身份须同时匹配。 */
AppInterfaceOwnerResult AppInterfaceBoardJournal_ReadEntryIntent(void *context,
    const AppInterfaceOwnerTicket *ticket, AppInterfaceBoardJournalView *out_view)
{
    AppInterfaceBoardJournalView view;
    AppInterfaceOwnerResult result;
    if (out_view == NULL) { return APP_INTERFACE_OWNER_FAILED; }
    (void)memset(out_view, 0, sizeof(*out_view));
    if ((ticket == NULL) || (ticket->domain != APP_INTERFACE_OWNER_BOARD) ||
        (ticket->owner == NULL)) { return APP_INTERFACE_OWNER_NOT_READY; }
    result = Journal_Current(context, &view);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    if ((view.phase != APP_INTERFACE_BOARD_JOURNAL_ENTRY_INTENT_GATED) ||
        (view.owner.ticket != ticket->ticket) ||
        (view.owner.generation != ticket->generation)) { return APP_INTERFACE_OWNER_NOT_READY; }
    *out_view = view;
    return APP_INTERFACE_OWNER_OK;
}

/* 应用线程同次封存CLOSED并发布预检RAM，中途失败保债。 */
AppInterfaceOwnerResult AppInterfaceBoardJournal_FinalizeClosed(
    AppInterfaceBoardJournal *journal, const AppInterfaceOwnerJournal *record,
    const AppInterfaceOwnerReceipt *ordinary, uint64_t publication_id)
{
    AppInterfaceBoardJournalView written;
    AppInterfaceOwnerReceipt publication;
    AppInterfaceOwnerResult result;
    uint64_t now = 0U;
    if (Journal_Ready(journal) == 0U) { return APP_INTERFACE_OWNER_NOT_READY; }
    if ((journal->contract.EnterFinalFence == NULL) ||
        (journal->contract.PublishOrdinary == NULL) ||
        (journal->contract.LeaveFinalFence == NULL) ||
        (journal->contract.ServiceBeforeChunk == NULL) ||
        (journal->contract.record_bytes != 4096U) ||
        (journal->contract.commit_bytes != 16U) ||
        (journal->contract.final_seal_budget_ms <= 35U)) { return APP_INTERFACE_OWNER_NOT_READY; }
    if ((record == NULL) || (ordinary == NULL) ||
        (record->stage != APP_INTERFACE_OWNER_JOURNAL_CLOSED) ||
        (record->domain != APP_INTERFACE_OWNER_BOARD) ||
        (ordinary->activity.domain != APP_INTERFACE_OWNER_BOARD) ||
        (ordinary->activity.owner == NULL) || (ordinary->domain != APP_INTERFACE_OWNER_BOARD) ||
        (record->ticket != ordinary->activity.ticket) ||
        (record->generation != ordinary->activity.generation) ||
        (record->action_id != ordinary->action_id) ||
        (record->config_generation != ordinary->config_generation) ||
        (record->resource_generation != ordinary->resource_generation) ||
        (record->output_generation != ordinary->output_generation) ||
        (record->issued_at_ms != ordinary->issued_at_ms) ||
        (record->deadline_ms != ordinary->deadline_ms) ||
        (publication_id == 0U) || (publication_id == UINT64_MAX)) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    result = journal->contract.Clock(journal->contract.context, &now);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    if ((now < ordinary->issued_at_ms) || (now >= ordinary->deadline_ms)) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    publication = *ordinary;
    publication.ram_publication_id = publication_id;
    publication.captured_at_ms = now;
    publication.committed = 1U;
    result = Journal_WritePrepared(journal, record, &written, NULL, &publication);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    /* 已核对的持久CLOSED至不可变RAM发布间，不调用可失败回调、不读时钟、不复查截止、不让出调度。 */
    publication.durable_closed_id = written.durable_sequence;
    journal->publication = publication;
    journal->publication_valid = 1U;
    journal->contract.PublishOrdinary(journal->contract.context, &publication);
    journal->contract.LeaveFinalFence(journal->contract.context);
    return APP_INTERFACE_OWNER_OK;
}

/* 读取已完成同栅栏发布的见证，不重做硬件检查。 */
AppInterfaceOwnerResult AppInterfaceBoardJournal_ReadClosedPublication(void *context,
    const AppInterfaceOwnerTicket *ticket, AppInterfaceOwnerReceipt *out_receipt)
{
    AppInterfaceBoardJournal *journal = context;
    AppInterfaceBoardJournalView view;
    AppInterfaceOwnerResult result;
    uint64_t now;
    if (out_receipt == NULL) { return APP_INTERFACE_OWNER_FAILED; }
    (void)memset(out_receipt, 0, sizeof(*out_receipt));
    if ((Journal_Ready(journal) == 0U) || (journal->publication_valid == 0U) ||
        (ticket == NULL) || (ticket->domain != APP_INTERFACE_OWNER_BOARD) ||
        (ticket->owner != journal->publication.activity.owner) ||
        (ticket->ticket != journal->publication.activity.ticket) ||
        (ticket->generation != journal->publication.activity.generation)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    result = Journal_Current(journal, &view);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    if ((view.phase != APP_INTERFACE_BOARD_JOURNAL_CLOSED) ||
        (view.durable_sequence != journal->publication.durable_closed_id) ||
        (view.owner.ticket != ticket->ticket) || (view.owner.generation != ticket->generation) ||
        (view.owner.action_id != journal->publication.action_id) ||
        (view.owner.issued_at_ms != journal->publication.issued_at_ms) ||
        (view.owner.deadline_ms != journal->publication.deadline_ms) ||
        (view.owner.config_generation != journal->publication.config_generation) ||
        (view.owner.resource_generation != journal->publication.resource_generation) ||
        (view.owner.output_generation != journal->publication.output_generation)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    result = journal->contract.Clock(journal->contract.context, &now);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    if (now < journal->publication.captured_at_ms) { return APP_INTERFACE_OWNER_FAILED; }
    *out_receipt = journal->publication;
    out_receipt->captured_at_ms = now;
    return APP_INTERFACE_OWNER_OK;
}

#endif
