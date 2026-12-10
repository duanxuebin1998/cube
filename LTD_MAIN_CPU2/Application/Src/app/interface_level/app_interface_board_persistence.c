/* 已批准的独立Debug V1持久实现；实际I/O均经类型化FRAM。 */
#include "app_interface_board_persistence.h"


#include "Safety/Internal/Arbiter/safety_fram_internal.h"
#include "sensor_uart6_owner.h"
#include "my_crc.h"
#include "Core/sensor_safe_crc32c.h"
#include "Safety/Internal/Core/safety_value_helpers_internal.h"
#include <string.h>
#include <stdio.h>
#include "app_interface_thread_context.h"

#define PERSIST_VERSION 1U
#define JOURNAL_MAGIC UINT32_C(0x314A4C49)
#define BOOT_MAGIC UINT32_C(0x31424C49)
#define MARKER_MAGIC UINT32_C(0x314D4C49)
#define COMMIT_MAGIC UINT32_C(0x31544D43)
#define JOURNAL_HEADER 96U
#define JOURNAL_COMMIT 4080U
#define PERSIST_CHUNK 64U
#define SNAPSHOT_FLAGS UINT32_C(15)

typedef struct { uint8_t *write; const uint8_t *read; size_t at, end; uint8_t valid; } PersistCursor;

/* 按小端读取规范32位字段，不依赖内存对齐。 */
static uint32_t Persist_U32(const uint8_t *p)
{ return (uint32_t)p[0] | ((uint32_t)p[1] << 8U) | ((uint32_t)p[2] << 16U) | ((uint32_t)p[3] << 24U); }
/* 按小端读取规范64位字段，不转储结构体。 */
static uint64_t Persist_U64(const uint8_t *p)
{ return (uint64_t)Persist_U32(p) | ((uint64_t)Persist_U32(p + 4U) << 32U); }
/* 筛除无效或耗尽的64位身份，不自动回绕。 */
static uint8_t Persist_Live64(uint64_t value)
{ return (uint8_t)((value != 0U) && (value != UINT64_MAX)); }
/* 检查介质字节是否同值，不能据此宣称提交完成。 */
static uint8_t Persist_Uniform(const uint8_t *p, size_t n, uint8_t byte)
{ size_t i; for (i = 0U; i < n; i++) { if (p[i] != byte) { return 0U; } } return 1U; }
/* 识别空白介质，初始化仍须本地维护授权。 */
static uint8_t Persist_Blank(const uint8_t *p, size_t n)
{ return (uint8_t)((Persist_Uniform(p, n, 0U) != 0U) || (Persist_Uniform(p, n, 0xFFU) != 0U)); }

/* CRC32C Castagnoli反射算法，初值/末异或全1；仅跳过CRC/反码字段和最终提交标记，不计算C结构体填充。 */
static uint32_t Persist_Crc(const uint8_t *p, size_t crc_offset, size_t end)
{
    uint32_t crc = UINT32_MAX;
    size_t i;
    for (i = 0U; i < end; i++) {
        if ((i >= crc_offset) && (i < crc_offset + 8U)) { continue; }
        crc = SensorSafeCrc32c_UpdateByte(crc, p[i]);
    }
    return crc ^ UINT32_MAX;
}

/* 生成既有提交标记及反码，正文独立校验。 */
static void Persist_Seal(uint8_t *p, size_t crc_offset, size_t commit, uint64_t sequence)
{
    const uint32_t crc = Persist_Crc(p, crc_offset, commit);
    SafetyValue_WriteU32Le(p + crc_offset, crc);
    SafetyValue_WriteU32Le(p + crc_offset + 4U, ~crc);
    SafetyValue_WriteU32Le(p + commit, COMMIT_MAGIC);
    SafetyValue_WriteU32Le(p + commit + 4U, ~COMMIT_MAGIC);
    SafetyValue_WriteU64Le(p + commit + 8U, sequence);
}

/* 核既有提交标记/反码，不只检查CRC。 */
static uint8_t Persist_Sealed(const uint8_t *p, size_t crc_offset, size_t commit, uint64_t sequence)
{
    const uint32_t crc = Persist_Crc(p, crc_offset, commit);
    return (uint8_t)((Persist_U32(p + crc_offset) == crc) &&
        (Persist_U32(p + crc_offset + 4U) == ~crc) &&
        (Persist_U32(p + commit) == COMMIT_MAGIC) &&
        (Persist_U32(p + commit + 4U) == ~COMMIT_MAGIC) &&
        (Persist_U64(p + commit + 8U) == sequence));
}

/* 映射实际FRAM结果，保留未就绪和失败区别。 */
static AppInterfaceOwnerResult Persist_Map(SafetyFramStatus result)
{
    if (result == SAFETY_FRAM_OK) { return APP_INTERFACE_OWNER_OK; }
    if (result == SAFETY_FRAM_BUSY) { return APP_INTERFACE_OWNER_PENDING; }
    return APP_INTERFACE_OWNER_FAILED;
}

/* 类型化事务读取实际介质，不借缓存回显。 */
static AppInterfaceOwnerResult Persist_ReadObserved(SafetyFramOwner owner,
    uint32_t address, uint8_t *raw, uint32_t length, SafetyFramStatus *observed)
{
    const SafetyFramTransaction transaction = SafetyFram_Begin(owner, address, length, SAFETY_FRAM_READ);
    SafetyFramStatus status = transaction.status;
    SafetyFramStatus ended;
    uint32_t offset;
    if (observed != NULL) { *observed = status; }
    if (status != SAFETY_FRAM_OK) {
        if (observed == NULL && status != SAFETY_FRAM_BUSY && AppInterfaceContext_IsThread() == 1U) {
            printf("界位持久化拒绝	阶段：取得FRAM事务	地址：0x%08lX	长度：%lu	原返回：%u\r\n",
                (unsigned long)address, (unsigned long)length, (unsigned int)status);
        }
        return Persist_Map(status);
    }
    for (offset = 0U; (offset < length) && (status == SAFETY_FRAM_OK); offset += PERSIST_CHUNK) {
        const uint32_t chunk = ((length - offset) < PERSIST_CHUNK) ? length - offset : PERSIST_CHUNK;
        status = SafetyFram_Read(transaction, offset, raw + offset, chunk);
    }
    ended = SafetyFram_End(transaction);
    if (observed != NULL) { *observed = status != SAFETY_FRAM_OK ? status : ended; }
    if (observed == NULL && (status != SAFETY_FRAM_OK || ended != SAFETY_FRAM_OK) &&
        AppInterfaceContext_IsThread() == 1U) {
        printf("界位持久化读取失败	地址：0x%08lX	长度：%lu	读取/归还返回：%u/%u\r\n",
            (unsigned long)address, (unsigned long)length, (unsigned int)status, (unsigned int)ended);
    }
    return Persist_Map((ended == SAFETY_FRAM_OK) ? status : ended);
}

/* 常规路径保留原底层错误报告。 */
static AppInterfaceOwnerResult Persist_Read(SafetyFramOwner owner,
    uint32_t address, uint8_t *raw, uint32_t length)
{
    return Persist_ReadObserved(owner, address, raw, length, NULL);
}

/* 有界写入小字段，仍受原票与截止约束。 */
static AppInterfaceOwnerResult Persist_WriteSmall(SafetyFramOwner owner,
    uint32_t address, const uint8_t *raw, uint32_t length)
{
    const uint8_t invalid[16] = {0};
    uint8_t verify[128];
    const uint32_t commit = length - 16U;
    const SafetyFramTransaction transaction = SafetyFram_Begin(owner, address, length, SAFETY_FRAM_WRITE);
    SafetyFramStatus status = transaction.status;
    SafetyFramStatus ended;
    uint32_t offset;
    AppInterfaceOwnerResult result;
    const char *failure_stage = "写入或事务归还";
    if (status != SAFETY_FRAM_OK) {
        if (status != SAFETY_FRAM_BUSY && AppInterfaceContext_IsThread() == 1U) {
            printf("界位持久化拒绝	阶段：取得FRAM事务	地址：0x%08lX	长度：%lu	原返回：%u\r\n",
                (unsigned long)address, (unsigned long)length, (unsigned int)status);
        }
        return Persist_Map(status);
    }
    status = SafetyFram_WriteChunk(transaction, commit, invalid, 16U);
    for (offset = 0U; (offset < commit) && (status == SAFETY_FRAM_OK); offset += PERSIST_CHUNK) {
        const uint32_t chunk = ((commit - offset) < PERSIST_CHUNK) ? commit - offset : PERSIST_CHUNK;
        status = SafetyFram_WriteChunk(transaction, offset, raw + offset, chunk);
    }
    if (status == SAFETY_FRAM_OK) { status = SafetyFram_Read(transaction, 0U, verify, length); }
    if ((status == SAFETY_FRAM_OK) &&
        ((memcmp(verify, raw, commit) != 0) || (memcmp(verify + commit, invalid, 16U) != 0))) {
        status = SAFETY_FRAM_IO_ERROR;
        /* 只在栈上保留本次校验失败阶段；先归还原FRAM事务，再合并输出。 */
        failure_stage = "正文及无效提交标记回读不一致";
    }
    if (status == SAFETY_FRAM_OK) { status = SafetyFram_WriteChunk(transaction, commit, raw + commit, 16U); }
    ended = SafetyFram_End(transaction);
    result = Persist_Map((ended == SAFETY_FRAM_OK) ? status : ended);
    if (result != APP_INTERFACE_OWNER_OK) {
        if (AppInterfaceContext_IsThread() == 1U) {
            printf("界位持久化写入失败	阶段：%s	地址：0x%08lX	长度：%lu	写入/归还返回：%u/%u\r\n",
                failure_stage, (unsigned long)address, (unsigned long)length,
                (unsigned int)status, (unsigned int)ended);
        }
        return result;
    }
    result = Persist_Read(owner, address, verify, length);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    return (memcmp(verify, raw, length) == 0) ? APP_INTERFACE_OWNER_OK : APP_INTERFACE_OWNER_FAILED;
}

/* 写规范32位快照值并推进显式偏移。 */
static void Persist_Value32(PersistCursor *cursor, uint32_t *value)
{
    if ((cursor->valid == 0U) || (cursor->at > cursor->end) || ((cursor->end - cursor->at) < 4U)) {
        cursor->valid = 0U; return;
    }
    if (cursor->write != NULL) { SafetyValue_WriteU32Le(cursor->write + cursor->at, *value); }
    else { *value = Persist_U32(cursor->read + cursor->at); }
    cursor->at += 4U;
}

/* 写规范64位快照值，不序列化本机指针。 */
static void Persist_Value64(PersistCursor *cursor, uint64_t *value)
{
    uint32_t low = (uint32_t)*value, high = (uint32_t)(*value >> 32U);
    Persist_Value32(cursor, &low); Persist_Value32(cursor, &high);
    if (cursor->write == NULL) { *value = (uint64_t)low | ((uint64_t)high << 32U); }
}

/* 按显式长度复制规范字节，防止越界拼接。 */
static void Persist_Bytes(PersistCursor *cursor, uint8_t *bytes, uint32_t length, size_t maximum)
{
    if ((cursor->valid == 0U) || ((size_t)length > maximum) ||
        (cursor->at > cursor->end) || ((size_t)length > cursor->end - cursor->at)) {
        cursor->valid = 0U; return;
    }
    if (cursor->write != NULL) { (void)memcpy(cursor->write + cursor->at, bytes, length); }
    else { (void)memcpy(bytes, cursor->read + cursor->at, length); }
    cursor->at += length;
}

/* 编码有schema/长度的完整回执，不能只存摘要。 */
static void Persist_Receipt(PersistCursor *cursor, AppInterfaceBoardPersistedReceipt *receipt)
{
    Persist_Value32(cursor, &receipt->schema); Persist_Value32(cursor, &receipt->length);
    Persist_Bytes(cursor, receipt->bytes, receipt->length, APP_INTERFACE_BOARD_RECEIPT_MAX);
}

/* 规范编码owner身份，不持久化运行时地址。 */
static void Persist_Owner(PersistCursor *cursor, AppInterfaceOwnerJournal *owner)
{
    uint32_t domain = (uint32_t)owner->domain, stage = (uint32_t)owner->stage;
    Persist_Value32(cursor, &domain); Persist_Value32(cursor, &stage);
    if (cursor->write == NULL) { owner->domain = (AppInterfaceOwnerDomain)domain; owner->stage = (AppInterfaceOwnerJournalStage)stage; }
    Persist_Value64(cursor, &owner->sequence); Persist_Value64(cursor, &owner->ticket);
    Persist_Value32(cursor, &owner->generation); Persist_Value32(cursor, &owner->action_id);
    Persist_Value32(cursor, &owner->config_generation); Persist_Value32(cursor, &owner->resource_generation);
    Persist_Value32(cursor, &owner->output_generation);
    Persist_Value64(cursor, &owner->issued_at_ms); Persist_Value64(cursor, &owner->deadline_ms);
}

/* 编码完整恢复快照，保持既有Debug V1布局。 */
static void Persist_Snapshot(PersistCursor *c, AppInterfaceBoardOrdinarySnapshot *s)
{
    uint32_t origin = (uint32_t)s->origin;
    size_t i;
    Persist_Value32(c, &origin); if (c->write == NULL) { s->origin = (AppInterfaceBoardOrigin)origin; }
    Persist_Value32(c, &s->presence); Persist_Value32(c, &s->ordinary_owner);
    Persist_Value32(c, &s->ordinary_protocol); Persist_Value32(c, &s->remote_mode);
    Persist_Value32(c, &s->original_r65); Persist_Value32(c, &s->expected_original_mode);
    Persist_Value32(c, &s->endpoint_address); Persist_Value64(c, &s->device_id);
    Persist_Value64(c, &s->device_identity_evidence); Persist_Value32(c, &s->ordinary_active_receive);
    Persist_Value32(c, &s->remote_mode_changed); Persist_Value32(c, &s->transition_generation);
    Persist_Value32(c, &s->session_generation); Persist_Value32(c, &s->config_generation);
    Persist_Value32(c, &s->resource_generation); Persist_Value32(c, &s->output_generation);
    Persist_Value32(c, &s->live_acquired_mask); Persist_Value32(c, &s->persisted_obligations);
    Persist_Value32(c, &s->cleanup_mask);
    for (i = 0U; i < APP_INTERFACE_BOARD_RESOURCE_COUNT; i++) { Persist_Value32(c, &s->resource_phase[i]); }
    Persist_Value32(c, &s->first_fault); Persist_Value32(c, &s->fault_latched);
    Persist_Value32(c, &s->reset_required); Persist_Value32(c, &s->reset_authorized);
    Persist_Value32(c, &s->exit_reason); Persist_Value64(c, &s->handover_reservation_id);
    Persist_Value32(c, &s->handover_generation); Persist_Value64(c, &s->entry_intent_id);
    Persist_Value64(c, &s->complete_snapshot_id);
    Persist_Receipt(c, &s->safety_start_identity); Persist_Receipt(c, &s->preaccept_receipt);
    Persist_Receipt(c, &s->restore_authority);
    Persist_Value32(c, &s->ordinary_config_schema); Persist_Value32(c, &s->ordinary_config_length);
    Persist_Bytes(c, s->ordinary_config, s->ordinary_config_length, APP_INTERFACE_BOARD_CONFIG_MAX);
}

/* 核回执schema/长度及存在性，不补造缺失字段。 */
static uint8_t Persist_ReceiptValid(const AppInterfaceBoardPersistedReceipt *r, uint8_t present)
{
    if (present == 0U) { return (uint8_t)((r->schema == 0U) && (r->length == 0U)); }
    return (uint8_t)((r->schema != 0U) && (r->length != 0U) && (r->length <= APP_INTERFACE_BOARD_RECEIPT_MAX));
}

/* 核视图种类和绑定身份，BOOT不能携带运行票。 */
static uint8_t Persist_ViewIdentityValid(const AppInterfaceBoardJournalView *v)
{
    const AppInterfaceOwnerJournal *o = &v->owner;
    if (v->origin == APP_INTERFACE_BOARD_ORIGIN_RUNTIME_ACCEPTED) {
        return (uint8_t)((o->domain == APP_INTERFACE_OWNER_BOARD) &&
            (Persist_Live64(o->sequence) != 0U) && (Persist_Live64(o->ticket) != 0U) &&
            (o->generation != 0U) && (o->generation != UINT32_MAX) &&
            ((v->phase == APP_INTERFACE_BOARD_JOURNAL_CLOSED) ?
             (o->stage == APP_INTERFACE_OWNER_JOURNAL_CLOSED) : (o->stage == APP_INTERFACE_OWNER_JOURNAL_ACTIVE)));
    }
    return (uint8_t)(((uint32_t)o->domain == 0U) && ((uint32_t)o->stage == 0U) &&
        (o->sequence == 0U) && (o->ticket == 0U) && (o->generation == 0U) &&
        (o->action_id == 0U) && (o->config_generation == 0U) &&
        (o->resource_generation == 0U) && (o->output_generation == 0U) &&
        (o->issued_at_ms == 0U) && (o->deadline_ms == 0U));
}

/* 核完整快照与债务语义，CRC通过不等于可执行。 */
static uint8_t Persist_SnapshotValid(const AppInterfaceBoardOrdinarySnapshot *s,
    AppInterfaceBoardJournalPhase phase)
{
    size_t i;
    const uint8_t complete = (uint8_t)((s->presence & APP_INTERFACE_BOARD_SNAPSHOT_COMPLETE) != 0U);
    if ((s->origin < APP_INTERFACE_BOARD_ORIGIN_RUNTIME_ACCEPTED) ||
        (s->origin > APP_INTERFACE_BOARD_ORIGIN_BOOT_RECOVERY) ||
        ((s->presence & ~SNAPSHOT_FLAGS) != 0U) || (s->ordinary_active_receive > 1U) ||
        (s->remote_mode_changed > 1U) || (s->fault_latched > 1U) ||
        (s->reset_required > 1U) || (s->reset_authorized > 1U) ||
        ((s->live_acquired_mask | s->cleanup_mask | s->persisted_obligations) > UINT32_C(0x7FF)) ||
        (Persist_ReceiptValid(&s->safety_start_identity,
          (uint8_t)((s->presence & APP_INTERFACE_BOARD_SAFETY_ID_PRESENT) != 0U)) == 0U) ||
        (Persist_ReceiptValid(&s->preaccept_receipt,
          (uint8_t)((s->presence & APP_INTERFACE_BOARD_PREACCEPT_PRESENT) != 0U)) == 0U) ||
        (Persist_ReceiptValid(&s->restore_authority,
          (uint8_t)((s->presence & APP_INTERFACE_BOARD_RESTORE_AUTH_PRESENT) != 0U)) == 0U)) { return 0U; }
    for (i = 0U; i < APP_INTERFACE_BOARD_RESOURCE_COUNT; i++) { if (s->resource_phase[i] > 4U) { return 0U; } }
    if ((s->origin == APP_INTERFACE_BOARD_ORIGIN_BOOT_INIT) || (s->origin == APP_INTERFACE_BOARD_ORIGIN_BOOT_RECOVERY)) {
        if (((s->presence & (APP_INTERFACE_BOARD_SAFETY_ID_PRESENT | APP_INTERFACE_BOARD_PREACCEPT_PRESENT)) != 0U) ||
            (s->handover_reservation_id != 0U) || (s->handover_generation != 0U)) { return 0U; }
    } else if (s->origin == APP_INTERFACE_BOARD_ORIGIN_PREACCEPT) {
        if ((phase != APP_INTERFACE_BOARD_JOURNAL_ENTRY_INTENT_GATED) ||
            ((s->presence & APP_INTERFACE_BOARD_SAFETY_ID_PRESENT) != 0U) ||
            ((s->presence & APP_INTERFACE_BOARD_PREACCEPT_PRESENT) == 0U) ||
            (Persist_Live64(s->handover_reservation_id) == 0U) ||
            (s->handover_generation == 0U) || (s->handover_generation == UINT32_MAX)) { return 0U; }
    } else if (((s->presence & APP_INTERFACE_BOARD_SAFETY_ID_PRESENT) == 0U) ||
        ((s->presence & APP_INTERFACE_BOARD_PREACCEPT_PRESENT) != 0U)) { return 0U; }
    if ((phase != APP_INTERFACE_BOARD_JOURNAL_ENTRY_INTENT_GATED) && (complete == 0U)) { return 0U; }
    if (complete != 0U) {
        if ((s->ordinary_owner > (uint32_t)SENSOR_UART6_OWNER_DM4_V4_INTERACTIVE) ||
            (s->ordinary_protocol == 0U) ||
            (s->endpoint_address == 0U) || (s->endpoint_address > 254U) ||
            (Persist_Live64(s->device_id) == 0U) || (Persist_Live64(s->device_identity_evidence) == 0U) ||
            (s->ordinary_config_schema == 0U) || (s->ordinary_config_length == 0U) ||
            (s->ordinary_config_length > APP_INTERFACE_BOARD_CONFIG_MAX) || (s->config_generation == 0U)) { return 0U; }
    } else if ((s->ordinary_config_length != 0U) || (s->ordinary_config_schema != 0U)) { return 0U; }
    return 1U;
}

/* 读原板级单调时钟，不生成替代时间。 */
static AppInterfaceOwnerResult Persist_Clock(void *context, uint64_t *now)
{
    AppInterfaceBoardPersistence *p = context;
    if ((p == NULL) || (p->initialized == 0U) || (now == NULL) ||
        (p->config.Clock(p->config.clock_context, now) != 1U) || (*now == UINT64_MAX)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    return APP_INTERFACE_OWNER_OK;
}

/* 一次性绑定已批准Debug V1合同，不进行隐式投运。 */
AppInterfaceOwnerResult AppInterfaceBoardPersistence_Prepare(AppInterfaceBoardPersistence *p,
    const AppInterfaceBoardPersistenceConfig *config)
{
    AppInterfaceBoardPersistenceConfig frozen;
    if ((p == NULL) || (config == NULL) || (config->owner == NULL) || (config->Clock == NULL)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    if (p->initialized != 0U) { return APP_INTERFACE_OWNER_FAILED; }
    frozen = *config;
    (void)memset(p, 0, sizeof(*p)); p->config = frozen; p->initialized = 1U;
    return APP_INTERFACE_OWNER_OK;
}

/* 读取已分配的真实启动身份，不授运行资格。 */
AppInterfaceOwnerResult AppInterfaceBoardPersistence_ReadBoot(void *context, uint64_t *out)
{
    AppInterfaceBoardPersistence *p = context;
    if (out == NULL) { return APP_INTERFACE_OWNER_FAILED; }
    *out = 0U;
    if ((p == NULL) || (p->initialized == 0U) || (p->boot_initialized == 0U) ||
        (p->write_uncertain != 0U) || (Persist_Live64(p->boot_incarnation_id) == 0U)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    *out = p->boot_incarnation_id; return APP_INTERFACE_OWNER_OK;
}

/* 标记和日志均全空时，区分新板和旧版 SPFT V2 审计 B。仅用于普通启动。 */
AppInterfaceOwnerResult AppInterfaceBoardPersistence_CheckOrdinaryCounter(uint8_t *legacy_present)
{
    enum { LEGACY_RECORD_BYTES = 248U, LEGACY_CRC_OFFSET = 244U, LEGACY_SLOT_BYTES = 256U };
    uint8_t counter[2][SAFETY_FRAM_BOOT_INCARNATION_SLOT_SIZE];
    uint8_t legacy[LEGACY_SLOT_BYTES];
    uint32_t expected_crc, calculated_crc;
    AppInterfaceOwnerResult result;
    size_t slot;
    if (legacy_present == NULL) { return APP_INTERFACE_OWNER_NOT_READY; }
    *legacy_present = 0U;
    for (slot = 0U; slot < 2U; ++slot) {
        result = Persist_Read(SAFETY_FRAM_OWNER_BOOT_INCARNATION,
            slot == 0U ? SAFETY_FRAM_BOOT_INCARNATION_A : SAFETY_FRAM_BOOT_INCARNATION_B,
            counter[slot], sizeof(counter[slot]));
        if (result != APP_INTERFACE_OWNER_OK) { return result; }
    }
    if (Persist_Blank(counter[0], sizeof(counter[0])) && Persist_Blank(counter[1], sizeof(counter[1]))) {
        return APP_INTERFACE_OWNER_OK;
    }
    /* 仅识别保留的 V2 旧布局：A 开始为旧头，B 必须保持空白，不接受混合的新代次。 */
    if (Persist_U32(counter[0]) != UINT32_C(0x53504654) || Persist_U32(counter[0] + 4U) != 2U ||
        Persist_U32(counter[0] + 8U) != LEGACY_RECORD_BYTES || !Persist_Blank(counter[1], sizeof(counter[1])) ||
        Persist_U32(counter[0] + 48U) == COMMIT_MAGIC) { return APP_INTERFACE_OWNER_NOT_READY; }
    result = Persist_Read(SAFETY_FRAM_OWNER_ENGINEERING_LEGACY_READ, SAFETY_FRAM_BOOT_INCARNATION_A,
        legacy, sizeof(legacy));
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    if (memcmp(legacy, counter, sizeof(counter)) != 0 ||
        !Persist_Blank(legacy + LEGACY_RECORD_BYTES, LEGACY_SLOT_BYTES - LEGACY_RECORD_BYTES)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    /* 原 SafetyParamAuditRecord 末字段位于244；按旧算法逐STM32小端整字计算 CRC。 */
    expected_crc = Persist_U32(legacy + LEGACY_CRC_OFFSET);
    calculated_crc = CRC32_HAL(legacy, LEGACY_CRC_OFFSET);
    if (calculated_crc != expected_crc) { return APP_INTERFACE_OWNER_NOT_READY; }
    *legacy_present = 1U;
    printf("ILBOOT LEGACY_SPFT_V2 stored=%08lX calculated=%08lX slot_crc32c=%08lX ordinary-only\r\n",
        (unsigned long)expected_crc, (unsigned long)calculated_crc,
        (unsigned long)SensorSafeCrc32c_Calculate(legacy, sizeof(legacy)));
    return APP_INTERFACE_OWNER_OK;
}

/* 解码独立启动记录，核版本和提交完整性。 */
static uint8_t Persist_DecodeBoot(const uint8_t *raw, uint64_t *generation, uint64_t *high)
{
    *generation = Persist_U64(raw + 8U); *high = Persist_U64(raw + 16U);
    return (uint8_t)((Persist_U32(raw) == BOOT_MAGIC) && (raw[4] == PERSIST_VERSION) &&
        (raw[5] == 0U) && (raw[6] == 64U) && (raw[7] == 0U) &&
        (Persist_Live64(*generation) != 0U) && (Persist_Live64(*high) != 0U) &&
        ((*high % APP_INTERFACE_BOARD_BOOT_RESERVATION) == 0U) &&
        (Persist_U32(raw + 24U) == 256U) && (Persist_U32(raw + 28U) == 0U) &&
        (Persist_Uniform(raw + 40U, 8U, 0xFFU) != 0U) &&
        (Persist_Sealed(raw, 32U, 48U, *generation) != 0U));
}

/* 按已批准分段策略分配启动编号，耗尽或坏介质拒绝。 */
static AppInterfaceOwnerResult Persist_Allocate(AppInterfaceBoardPersistence *p, uint8_t local)
{
    uint8_t raw[2][64], encoded[64];
    uint64_t generation[2], high[2], base = 0U, next_generation = 1U;
    uint8_t valid[2], first;
    AppInterfaceOwnerResult result;
    size_t i;
    if ((p->boot_initialized != 0U) || (p->write_uncertain != 0U)) { return APP_INTERFACE_OWNER_NOT_READY; }
    for (i = 0U; i < 2U; i++) {
        result = Persist_Read(SAFETY_FRAM_OWNER_BOOT_INCARNATION,
            (i == 0U) ? SAFETY_FRAM_BOOT_INCARNATION_A : SAFETY_FRAM_BOOT_INCARNATION_B, raw[i], 64U);
        if (result != APP_INTERFACE_OWNER_OK) { return result; }
        valid[i] = Persist_DecodeBoot(raw[i], &generation[i], &high[i]);
    }
    if ((valid[0] == 0U) || (valid[1] == 0U)) {
        if ((local == 0U) || (Persist_Blank(raw[0], 64U) == 0U) || (Persist_Blank(raw[1], 64U) == 0U)) {
            return APP_INTERFACE_OWNER_NOT_READY;
        }
    } else {
        uint8_t newest = (generation[1] > generation[0]) ? 1U : 0U;
        const uint8_t old = (uint8_t)(newest ^ 1U);
        if ((generation[0] == generation[1]) ? (memcmp(raw[0], raw[1], 64U) != 0) :
            ((generation[newest] - generation[old] != 1U) ||
             (high[newest] <= high[old]) || (high[newest] - high[old] != APP_INTERFACE_BOARD_BOOT_RESERVATION))) {
            return APP_INTERFACE_OWNER_FAILED;
        }
        if ((generation[newest] >= UINT64_MAX - 1U) ||
            (high[newest] >= UINT64_MAX - APP_INTERFACE_BOARD_BOOT_RESERVATION)) { return APP_INTERFACE_OWNER_FAILED; }
        base = high[newest]; next_generation = generation[newest] + 1U;
    }
    (void)memset(encoded, 0xFF, sizeof(encoded)); SafetyValue_WriteU32Le(encoded, BOOT_MAGIC);
    encoded[4] = PERSIST_VERSION; encoded[5] = 0U; encoded[6] = 64U; encoded[7] = 0U;
    SafetyValue_WriteU64Le(encoded + 8U, next_generation);
    SafetyValue_WriteU64Le(encoded + 16U, base + APP_INTERFACE_BOARD_BOOT_RESERVATION);
    SafetyValue_WriteU32Le(encoded + 24U, 256U); SafetyValue_WriteU32Le(encoded + 28U, 0U);
    Persist_Seal(encoded, 32U, 48U, next_generation);
    first = (uint8_t)(next_generation & 1U);
    p->write_uncertain = 1U;
    for (i = 0U; i < 2U; i++) {
        const uint8_t slot = (uint8_t)(first ^ (uint8_t)i);
        result = Persist_WriteSmall(SAFETY_FRAM_OWNER_BOOT_INCARNATION,
            (slot == 0U) ? SAFETY_FRAM_BOOT_INCARNATION_A : SAFETY_FRAM_BOOT_INCARNATION_B, encoded, 64U);
        if (result != APP_INTERFACE_OWNER_OK) { return result; }
    }
    /* 发布前对两副本再作独立完整读取。 */
    for (i = 0U; i < 2U; i++) {
        result = Persist_Read(SAFETY_FRAM_OWNER_BOOT_INCARNATION,
            (i == 0U) ? SAFETY_FRAM_BOOT_INCARNATION_A : SAFETY_FRAM_BOOT_INCARNATION_B, raw[i], 64U);
        if (result != APP_INTERFACE_OWNER_OK) { return result; }
        if (memcmp(raw[i], encoded, 64U) != 0) { return APP_INTERFACE_OWNER_FAILED; }
    }
    p->boot_generation = next_generation; p->boot_high_water = base + APP_INTERFACE_BOARD_BOOT_RESERVATION;
    p->boot_incarnation_id = base + 1U; p->boot_initialized = 1U; p->write_uncertain = 0U;
    return APP_INTERFACE_OWNER_OK;
}

/* 显式启动分配流程，空白介质不能自动清空。 */
AppInterfaceOwnerResult AppInterfaceBoardPersistence_StartBoot(AppInterfaceBoardPersistence *p)
{
    if ((p == NULL) || (p->initialized == 0U) || (p->marker_previous_read == 0U) ||
        (p->previous_journal_read == 0U) || (p->previous_journal_valid == 0U)) { return APP_INTERFACE_OWNER_NOT_READY; }
    return Persist_Allocate(p, 0U);
}

/* 仅真实本地维护授权可初始化空白记录。 */
AppInterfaceOwnerResult AppInterfaceBoardPersistence_InitializeBlankFromLocalMaintenance(
    AppInterfaceBoardPersistence *p, const void *receipt)
{
    AppInterfaceOwnerResult result;
    const uint32_t addresses[4] = {SAFETY_FRAM_BOOT_MARKER_A, SAFETY_FRAM_BOOT_MARKER_B,
        SAFETY_FRAM_RESTORE_JOURNAL_A, SAFETY_FRAM_RESTORE_JOURNAL_B};
    size_t i;
    if ((p == NULL) || (p->initialized == 0U) || (p->config.CheckLocalMaintenance == NULL) ||
        (receipt == NULL)) { return APP_INTERFACE_OWNER_NOT_READY; }
    result = p->config.CheckLocalMaintenance(p->config.maintenance_context, receipt);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    for (i = 0U; i < 4U; i++) {
        const uint32_t length = (i < 2U) ? 128U : 4096U;
        result = Persist_Read((i < 2U) ? SAFETY_FRAM_OWNER_BOOT_MARKER : SAFETY_FRAM_OWNER_RESTORE_JOURNAL,
            addresses[i], p->image, length);
        if (result != APP_INTERFACE_OWNER_OK) { return result; }
        if (Persist_Blank(p->image, length) == 0U) { return APP_INTERFACE_OWNER_NOT_READY; }
    }
    result = Persist_Allocate(p, 1U);
    if (result == APP_INTERFACE_OWNER_OK) {
        p->local_initialization_authorized = 1U; p->marker_previous_read = 1U;
        p->previous_journal_read = 1U; p->previous_journal_valid = 0U;
    }
    return result;
}

/* 将完整持久快照投影为日志视图，不重建执行权。 */
static AppInterfaceOwnerResult Persist_Project(void *context, const AppInterfaceOwnerJournal *owner,
    uint64_t boot, AppInterfaceBoardJournalView *view)
{
    AppInterfaceBoardPersistence *p = context;
    if ((p == NULL) || (view == NULL) || (owner == NULL) || (p->snapshot_bound == 0U) ||
        (p->snapshot.origin != APP_INTERFACE_BOARD_ORIGIN_RUNTIME_ACCEPTED) ||
        (p->last_journal_sequence >= UINT64_MAX - 1U)) { return APP_INTERFACE_OWNER_NOT_READY; }
    (void)memset(view, 0, sizeof(*view)); view->format_version = PERSIST_VERSION;
    view->phase = (owner->stage == APP_INTERFACE_OWNER_JOURNAL_CLOSED) ?
        APP_INTERFACE_BOARD_JOURNAL_CLOSED : p->pending_phase;
    view->boot_incarnation_id = boot; view->durable_sequence = p->last_journal_sequence + 1U;
    view->owner = *owner; view->origin = (uint32_t)p->snapshot.origin;
    view->snapshot_presence = p->snapshot.presence;
    view->handover_reservation_id = p->snapshot.handover_reservation_id;
    view->handover_generation = p->snapshot.handover_generation;
    return APP_INTERFACE_OWNER_OK;
}

/* 核原交接身份及完整字段，预约不能冒充授票。 */
static AppInterfaceOwnerResult Persist_CheckHandover(void *context, const AppInterfaceOwnerHandoverIdentity *identity)
{
    AppInterfaceBoardPersistence *p = context;
    uint64_t now;
    AppInterfaceOwnerResult result = Persist_Clock(p, &now);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    return AppInterfaceOwner_CheckHandoverIdentity(p->config.owner, identity, now);
}

/* 核快照与当前合同绑定，跨启动资料不能直接运行。 */
static AppInterfaceOwnerResult Persist_CheckBinding(void *context, const AppInterfaceBoardJournalView *view)
{
    AppInterfaceBoardPersistence *p = context;
    const AppInterfaceOwnerTicket *activity;
    if ((p == NULL) || (view == NULL) || (p->boot_initialized == 0U) ||
        (view->boot_incarnation_id != p->boot_incarnation_id)) { return APP_INTERFACE_OWNER_NOT_READY; }
    if (view->origin == APP_INTERFACE_BOARD_ORIGIN_PREACCEPT) {
        if ((view->handover_reservation_id != p->handover.reservation_id) ||
            (view->handover_generation != p->handover.generation)) { return APP_INTERFACE_OWNER_NOT_READY; }
        return Persist_CheckHandover(p, &p->handover);
    }
    if ((view->origin == APP_INTERFACE_BOARD_ORIGIN_BOOT_INIT) ||
        (view->origin == APP_INTERFACE_BOARD_ORIGIN_BOOT_RECOVERY)) {
        if ((p->current_marker.open != 1U) || (p->current_marker.boot_incarnation_id != p->boot_incarnation_id)) {
            return APP_INTERFACE_OWNER_NOT_READY;
        }
        if ((view->phase == APP_INTERFACE_BOARD_JOURNAL_CLOSED) &&
            ((p->local_initialization_authorized == 0U) ||
             (p->config.CheckBootFinalizeFence == NULL))) { return APP_INTERFACE_OWNER_NOT_READY; }
        return (view->phase == APP_INTERFACE_BOARD_JOURNAL_CLOSED) ?
            p->config.CheckBootFinalizeFence(p->config.fence_context) : APP_INTERFACE_OWNER_OK;
    }
    /* 这里只查询身份；动作准入仍归实际owner/ReadFacts，读日志不能授资源权。 */
    activity = &p->config.owner->activity;
    return ((p->config.owner->initialized == 1U) && (activity->owner == p->config.owner) &&
        (activity->domain == APP_INTERFACE_OWNER_BOARD) && (activity->ticket == view->owner.ticket) &&
        (activity->generation == view->owner.generation)) ? APP_INTERFACE_OWNER_OK : APP_INTERFACE_OWNER_NOT_READY;
}

/* 按既有V1规范编码完整槽，不改变持久布局。 */
static AppInterfaceOwnerResult Persist_Encode(void *context, const AppInterfaceBoardJournalView *view,
    uint8_t *raw, size_t size)
{
    AppInterfaceBoardPersistence *p = context;
    AppInterfaceOwnerJournal owner;
    PersistCursor cursor;
    uint32_t flags;
    if ((p == NULL) || (view == NULL) || (raw == NULL) || (size != 4096U) ||
        (p->snapshot_bound == 0U) || (Persist_SnapshotValid(&p->snapshot, view->phase) == 0U) ||
        (view->origin != (uint32_t)p->snapshot.origin) || (view->snapshot_presence != p->snapshot.presence) ||
        (view->handover_reservation_id != p->snapshot.handover_reservation_id) ||
        (view->handover_generation != p->snapshot.handover_generation)) { return APP_INTERFACE_OWNER_NOT_READY; }
    (void)memset(raw, 0xFF, size); SafetyValue_WriteU32Le(raw, JOURNAL_MAGIC);
    raw[4] = PERSIST_VERSION; raw[5] = 0U; raw[6] = JOURNAL_HEADER; raw[7] = 0U;
    SafetyValue_WriteU32Le(raw + 8U, 4096U); SafetyValue_WriteU64Le(raw + 16U, view->boot_incarnation_id);
    SafetyValue_WriteU64Le(raw + 24U, view->durable_sequence); SafetyValue_WriteU32Le(raw + 32U, (uint32_t)view->phase);
    SafetyValue_WriteU32Le(raw + 36U, view->origin); SafetyValue_WriteU32Le(raw + 40U, view->snapshot_presence);
    flags = p->snapshot.fault_latched | (p->snapshot.reset_required << 1U) | (p->snapshot.reset_authorized << 2U);
    SafetyValue_WriteU32Le(raw + 44U, flags); SafetyValue_WriteU64Le(raw + 48U, view->handover_reservation_id);
    SafetyValue_WriteU32Le(raw + 56U, view->handover_generation); SafetyValue_WriteU32Le(raw + 60U, p->snapshot.first_fault);
    SafetyValue_WriteU32Le(raw + 64U, PERSIST_VERSION); SafetyValue_WriteU64Le(raw + 72U, view->owner.ticket);
    SafetyValue_WriteU32Le(raw + 80U, view->owner.generation); SafetyValue_WriteU32Le(raw + 84U, 0U);
    cursor.write = raw; cursor.read = NULL; cursor.at = JOURNAL_HEADER; cursor.end = JOURNAL_COMMIT; cursor.valid = 1U;
    owner = view->owner; Persist_Owner(&cursor, &owner); Persist_Snapshot(&cursor, &p->snapshot);
    if (cursor.valid == 0U) { return APP_INTERFACE_OWNER_FAILED; }
    SafetyValue_WriteU32Le(raw + 12U, (uint32_t)(cursor.at - JOURNAL_HEADER));
    SafetyValue_WriteU32Le(raw + 68U, (uint32_t)(cursor.at - JOURNAL_HEADER));
    Persist_Seal(raw, 88U, JOURNAL_COMMIT, view->durable_sequence);
    return APP_INTERFACE_OWNER_OK;
}

/* 解码完整快照并核必需字段，不只返回CRC结果。 */
AppInterfaceOwnerResult AppInterfaceBoardPersistence_DecodeSnapshot(AppInterfaceBoardPersistence *p,
    const uint8_t *raw, size_t size, AppInterfaceBoardJournalView *view, AppInterfaceBoardOrdinarySnapshot *snapshot)
{
    PersistCursor cursor;
    uint32_t length;
    if ((p == NULL) || (raw == NULL) || (view == NULL) || (snapshot == NULL) || (size != 4096U)) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    (void)memset(view, 0, sizeof(*view)); (void)memset(snapshot, 0, sizeof(*snapshot));
    if ((Persist_U32(raw) != JOURNAL_MAGIC) || (raw[4] != PERSIST_VERSION) || (raw[5] != 0U) ||
        (raw[6] != JOURNAL_HEADER) || (raw[7] != 0U) || (Persist_U32(raw + 8U) != 4096U) ||
        (Persist_U32(raw + 64U) != PERSIST_VERSION) || (Persist_U32(raw + 84U) != 0U)) { return APP_INTERFACE_OWNER_FAILED; }
    length = Persist_U32(raw + 12U);
    if ((length > JOURNAL_COMMIT - JOURNAL_HEADER) || (length != Persist_U32(raw + 68U)) ||
        (Persist_Sealed(raw, 88U, JOURNAL_COMMIT, Persist_U64(raw + 24U)) == 0U)) { return APP_INTERFACE_OWNER_FAILED; }
    cursor.write = NULL; cursor.read = raw; cursor.at = JOURNAL_HEADER;
    cursor.end = JOURNAL_HEADER + length; cursor.valid = 1U;
    Persist_Owner(&cursor, &view->owner); Persist_Snapshot(&cursor, snapshot);
    view->format_version = PERSIST_VERSION; view->phase = (AppInterfaceBoardJournalPhase)Persist_U32(raw + 32U);
    view->boot_incarnation_id = Persist_U64(raw + 16U); view->durable_sequence = Persist_U64(raw + 24U);
    view->origin = Persist_U32(raw + 36U); view->snapshot_presence = Persist_U32(raw + 40U);
    view->handover_reservation_id = Persist_U64(raw + 48U); view->handover_generation = Persist_U32(raw + 56U);
    if ((cursor.valid == 0U) || (cursor.at != cursor.end) ||
        (Persist_Uniform(raw + cursor.end, JOURNAL_COMMIT - cursor.end, 0xFFU) == 0U) ||
        (view->phase < APP_INTERFACE_BOARD_JOURNAL_ENTRY_INTENT_GATED) || (view->phase > APP_INTERFACE_BOARD_JOURNAL_CLOSED) ||
        (Persist_Live64(view->boot_incarnation_id) == 0U) || (Persist_Live64(view->durable_sequence) == 0U) ||
        (Persist_ViewIdentityValid(view) == 0U) ||
        (Persist_SnapshotValid(snapshot, view->phase) == 0U) ||
        (view->origin != (uint32_t)snapshot->origin) || (view->snapshot_presence != snapshot->presence) ||
        (view->handover_reservation_id != snapshot->handover_reservation_id) ||
        (view->handover_generation != snapshot->handover_generation) ||
        (Persist_U64(raw + 72U) != view->owner.ticket) || (Persist_U32(raw + 80U) != view->owner.generation) ||
        (Persist_U32(raw + 60U) != snapshot->first_fault) ||
        (Persist_U32(raw + 44U) != (snapshot->fault_latched | (snapshot->reset_required << 1U) | (snapshot->reset_authorized << 2U)))) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    return APP_INTERFACE_OWNER_OK;
}

/* 把实际槽解码为语义视图，旧记录只用于恢复。 */
static AppInterfaceOwnerResult Persist_Decode(void *context, const uint8_t *raw, size_t size,
    AppInterfaceBoardJournalSlotState *state, AppInterfaceBoardJournalView *view)
{
    AppInterfaceBoardPersistence *p = context;
    AppInterfaceOwnerResult result;
    if ((p == NULL) || (raw == NULL) || (size != 4096U) || (state == NULL) || (view == NULL)) { return APP_INTERFACE_OWNER_FAILED; }
    *state = APP_INTERFACE_BOARD_JOURNAL_SLOT_INVALID; (void)memset(view, 0, sizeof(*view));
    if (Persist_Blank(raw, size) != 0U) { *state = APP_INTERFACE_BOARD_JOURNAL_SLOT_EMPTY; return APP_INTERFACE_OWNER_OK; }
    if (Persist_Uniform(raw + JOURNAL_COMMIT, 16U, 0U) != 0U) {
        *state = APP_INTERFACE_BOARD_JOURNAL_SLOT_INCOMPLETE; return APP_INTERFACE_OWNER_OK;
    }
    result = AppInterfaceBoardPersistence_DecodeSnapshot(p, raw, size, view, &p->scratch_snapshot);
    if (result == APP_INTERFACE_OWNER_OK) {
        *state = APP_INTERFACE_BOARD_JOURNAL_SLOT_VALID;
        if (view->durable_sequence > p->last_journal_sequence) { p->last_journal_sequence = view->durable_sequence; }
    }
    return APP_INTERFACE_OWNER_OK;
}

/* 独立读取旧日志及绑定，不从RAM重造历史。 */
AppInterfaceOwnerResult AppInterfaceBoardPersistence_ReadPreviousJournal(AppInterfaceBoardPersistence *p,
    uint8_t *raw, size_t capacity, size_t *out_length, AppInterfaceBoardJournalView *out_view,
    AppInterfaceBoardOrdinarySnapshot *out_snapshot)
{
    AppInterfaceBoardJournalView view;
    AppInterfaceBoardJournalSlotState state;
    AppInterfaceOwnerResult result;
    size_t slot;
    uint8_t found = 0U;
    uint64_t selected_sequence = 0U;
    if (out_length != NULL) { *out_length = 0U; }
    if ((p == NULL) || (p->initialized == 0U) || (p->boot_initialized != 0U) ||
        (out_length == NULL) || (out_view == NULL) || (out_snapshot == NULL) ||
        ((raw != NULL) && (capacity < 4096U))) { return APP_INTERFACE_OWNER_NOT_READY; }
    (void)memset(out_view, 0, sizeof(*out_view));
    (void)memset(out_snapshot, 0, sizeof(*out_snapshot));
    p->recovery_required = 0U;
    for (slot = 0U; slot < 2U; slot++) {
        result = Persist_Read(SAFETY_FRAM_OWNER_RESTORE_JOURNAL,
            (slot == 0U) ? SAFETY_FRAM_RESTORE_JOURNAL_A : SAFETY_FRAM_RESTORE_JOURNAL_B, p->image, 4096U);
        if (result != APP_INTERFACE_OWNER_OK) { return result; }
        result = Persist_Decode(p, p->image, 4096U, &state, &view);
        if (result != APP_INTERFACE_OWNER_OK) { return result; }
        if (state == APP_INTERFACE_BOARD_JOURNAL_SLOT_INVALID) { return APP_INTERFACE_OWNER_FAILED; }
        if (state == APP_INTERFACE_BOARD_JOURNAL_SLOT_INCOMPLETE) { p->recovery_required = 1U; }
        if (state != APP_INTERFACE_BOARD_JOURNAL_SLOT_VALID) { continue; }
        if ((found != 0U) && (view.durable_sequence == selected_sequence)) {
            if (memcmp(p->image, p->frozen_previous_journal, 4096U) != 0) {
                return APP_INTERFACE_OWNER_FAILED;
            }
        }
        if ((found == 0U) || (view.durable_sequence > selected_sequence)) {
            result = AppInterfaceBoardPersistence_DecodeSnapshot(p, p->image, 4096U, out_view, out_snapshot);
            if (result != APP_INTERFACE_OWNER_OK) { return result; }
            if (raw != NULL) { (void)memcpy(raw, p->image, 4096U); }
            (void)memcpy(p->frozen_previous_journal, p->image, 4096U);
            selected_sequence = view.durable_sequence; found = 1U;
            p->previous_journal_crc32c = Persist_U32(p->image + 88U);
        }
    }
    p->previous_journal_read = 1U; p->previous_journal_valid = found;
    p->previous_journal_sequence = selected_sequence;
    if (found == 0U) { return APP_INTERFACE_OWNER_NOT_READY; }
    if (out_view->phase != APP_INTERFACE_BOARD_JOURNAL_CLOSED) { p->recovery_required = 1U; }
    *out_length = 4096U;
    return APP_INTERFACE_OWNER_OK;
}

/* 转接协调器最终栅栏进入，实际核验在CLOSED前完成。 */
static AppInterfaceOwnerResult Persist_Enter(void *context, const AppInterfaceOwnerReceipt *receipt)
{
    AppInterfaceBoardPersistence *p = context;
    /* 日志在标记后最后读块前再次调用同一实际协调器，新准备不能用缓存成功替代。 */
    return (p->config.EnterFinalFence != NULL) ? p->config.EnterFinalFence(p->config.fence_context, receipt) : APP_INTERFACE_OWNER_NOT_READY;
}
/* 转接已准备RAM发布，持久CLOSED后无外部失败路径。 */
static void Persist_Publish(void *context, const AppInterfaceOwnerReceipt *receipt)
{ AppInterfaceBoardPersistence *p = context; p->config.PublishOrdinary(p->config.fence_context, receipt); }
/* 退出原最终栅栏，不添加CLOSED后核验。 */
static void Persist_Leave(void *context)
{ AppInterfaceBoardPersistence *p = context; p->config.LeaveFinalFence(p->config.fence_context); }
/* 日志块间转接原维护，不延期原动作。 */
static AppInterfaceOwnerResult Persist_Service(void *context)
{
    AppInterfaceBoardPersistence *p = context;
    return (p->config.ServiceBeforeChunk != NULL) ?
        p->config.ServiceBeforeChunk(p->config.fence_context) : APP_INTERFACE_OWNER_NOT_READY;
}

/* 绑定既有编解码/启动/最终栅栏回调，不授准入。 */
AppInterfaceOwnerResult AppInterfaceBoardPersistence_MakeJournalContract(
    AppInterfaceBoardPersistence *p, AppInterfaceBoardJournalContract *out)
{
    if ((p == NULL) || (p->initialized == 0U) || (out == NULL)) { return APP_INTERFACE_OWNER_NOT_READY; }
    (void)memset(out, 0, sizeof(*out)); out->format_version = PERSIST_VERSION; out->record_bytes = 4096U;
    out->commit_offset = JOURNAL_COMMIT; out->commit_bytes = 16U;
    out->ReadBootIncarnation = AppInterfaceBoardPersistence_ReadBoot; out->Clock = Persist_Clock;
    out->ProjectOwnerWrite = Persist_Project; out->CheckBinding = Persist_CheckBinding;
    out->Encode = Persist_Encode; out->Decode = Persist_Decode; out->CheckHandover = Persist_CheckHandover;
    if (p->config.ServiceBeforeChunk != NULL) { out->ServiceBeforeChunk = Persist_Service; }
    out->final_seal_budget_ms = p->config.final_seal_budget_ms;
    if ((p->config.EnterFinalFence != NULL) && (p->config.PublishOrdinary != NULL) && (p->config.LeaveFinalFence != NULL)) {
        out->EnterFinalFence = Persist_Enter; out->PublishOrdinary = Persist_Publish; out->LeaveFinalFence = Persist_Leave;
    }
    out->context = p; return APP_INTERFACE_OWNER_OK;
}

/* 绑定同一完整快照，缺字段不能以默认值补齐。 */
AppInterfaceOwnerResult AppInterfaceBoardPersistence_BindSnapshot(AppInterfaceBoardPersistence *p,
    AppInterfaceBoardJournalPhase phase, const AppInterfaceBoardOrdinarySnapshot *snapshot)
{
    if ((p == NULL) || (p->initialized == 0U) || (snapshot == NULL) ||
        (phase < APP_INTERFACE_BOARD_JOURNAL_ENTRY_INTENT_GATED) || (phase > APP_INTERFACE_BOARD_JOURNAL_CLOSED) ||
        (Persist_SnapshotValid(snapshot, phase) == 0U)) { return APP_INTERFACE_OWNER_NOT_READY; }
    p->snapshot = *snapshot; p->pending_phase = phase; p->snapshot_bound = 1U;
    return APP_INTERFACE_OWNER_OK;
}

/* 按当前真实阶段提交检查点，保持原活动身份。 */
AppInterfaceOwnerResult AppInterfaceBoardPersistence_CommitPhase(AppInterfaceBoardPersistence *p,
    AppInterfaceBoardJournal *journal, AppInterfaceBoardJournalPhase phase,
    const AppInterfaceBoardOrdinarySnapshot *snapshot, const AppInterfaceOwnerJournal *owner)
{
    AppInterfaceBoardJournalView previous, view;
    AppInterfaceOwnerResult result;
    size_t length;
    result = AppInterfaceBoardPersistence_BindSnapshot(p, phase, snapshot);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    if ((journal == NULL) || (journal->initialized == 0U)) { return APP_INTERFACE_OWNER_NOT_READY; }
    result = AppInterfaceBoardJournal_ReadPrevious(journal, NULL, 0U, &length, &previous);
    if ((result != APP_INTERFACE_OWNER_OK) &&
        !((result == APP_INTERFACE_OWNER_NOT_READY) && (snapshot->origin == APP_INTERFACE_BOARD_ORIGIN_BOOT_INIT) &&
          (phase == APP_INTERFACE_BOARD_JOURNAL_CLOSED) && (p->local_initialization_authorized != 0U))) { return result; }
    if (p->last_journal_sequence >= UINT64_MAX - 1U) { return APP_INTERFACE_OWNER_FAILED; }
    (void)memset(&view, 0, sizeof(view)); view.format_version = PERSIST_VERSION; view.phase = phase;
    view.boot_incarnation_id = p->boot_incarnation_id; view.durable_sequence = p->last_journal_sequence + 1U;
    view.origin = (uint32_t)snapshot->origin; view.snapshot_presence = snapshot->presence;
    view.handover_reservation_id = snapshot->handover_reservation_id; view.handover_generation = snapshot->handover_generation;
    if (owner != NULL) { view.owner = *owner; }
    result = AppInterfaceBoardJournal_CommitView(journal, &view);
    if (result == APP_INTERFACE_OWNER_OK) { p->last_journal_sequence = view.durable_sequence; }
    return result;
}

/* 显式写入入口意图，实际副作用前先登记债务。 */
AppInterfaceOwnerResult AppInterfaceBoardPersistence_WriteEntryIntent(AppInterfaceBoardPersistence *p,
    AppInterfaceBoardJournal *journal, const AppInterfaceOwnerHandoverIdentity *identity,
    const AppInterfaceBoardOrdinarySnapshot *snapshot, AppInterfaceOwnerHandoverIntentReceipt *out)
{
    AppInterfaceOwnerResult result;
    if (out == NULL) { return APP_INTERFACE_OWNER_FAILED; }
    (void)memset(out, 0, sizeof(*out));
    if ((p == NULL) || (identity == NULL) || (snapshot == NULL) ||
        (snapshot->origin != APP_INTERFACE_BOARD_ORIGIN_PREACCEPT) ||
        (snapshot->handover_reservation_id != identity->reservation_id) ||
        (snapshot->handover_generation != identity->generation)) { return APP_INTERFACE_OWNER_NOT_READY; }
    result = Persist_CheckHandover(p, identity); if (result != APP_INTERFACE_OWNER_OK) { return result; }
    p->handover = *identity;
    result = AppInterfaceBoardPersistence_CommitPhase(p, journal, APP_INTERFACE_BOARD_JOURNAL_ENTRY_INTENT_GATED,
        snapshot, NULL);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    return AppInterfaceBoardJournal_ReadHandoverIntent(journal, identity, out);
}

/* 解码原启动标记，校验版本/CRC/提交位。 */
static uint8_t Persist_DecodeMarker(const uint8_t *raw, AppInterfaceBoardBootMarker *marker)
{
    (void)memset(marker, 0, sizeof(*marker)); marker->generation = Persist_U64(raw + 8U);
    marker->boot_incarnation_id = Persist_U64(raw + 16U); marker->previous_journal_sequence = Persist_U64(raw + 24U);
    marker->previous_journal_crc32c = Persist_U32(raw + 32U);
    if ((Persist_U32(raw) != MARKER_MAGIC) || (raw[4] != PERSIST_VERSION) || (raw[5] != 0U) ||
        (raw[6] != 128U) || (raw[7] != 0U) || (Persist_Live64(marker->generation) == 0U) ||
        (Persist_Live64(marker->boot_incarnation_id) == 0U) ||
        ((Persist_U32(raw + 36U) != 1U) && (Persist_U32(raw + 36U) != 2U)) ||
        (Persist_Uniform(raw + 40U, 64U, 0xFFU) == 0U) ||
        (Persist_Sealed(raw, 104U, 112U, marker->generation) == 0U)) { return 0U; }
    marker->open = (Persist_U32(raw + 36U) == 1U) ? 1U : 0U; return 1U;
}

/* 读取旧标记判断未结清义务，不自动恢复普通域。 */
AppInterfaceOwnerResult AppInterfaceBoardPersistence_ReadPreviousMarker(AppInterfaceBoardPersistence *p,
    AppInterfaceBoardBootMarker *out)
{
    uint8_t raw[2][128], valid[2]; AppInterfaceBoardBootMarker markers[2];
    AppInterfaceOwnerResult result; size_t i; uint8_t selected;
    if ((p == NULL) || (p->initialized == 0U) || (out == NULL) || (p->boot_initialized != 0U)) { return APP_INTERFACE_OWNER_NOT_READY; }
    (void)memset(out, 0, sizeof(*out));
    for (i = 0U; i < 2U; i++) {
        result = Persist_Read(SAFETY_FRAM_OWNER_BOOT_MARKER,
            (i == 0U) ? SAFETY_FRAM_BOOT_MARKER_A : SAFETY_FRAM_BOOT_MARKER_B, raw[i], 128U);
        if (result != APP_INTERFACE_OWNER_OK) { return result; }
        valid[i] = Persist_DecodeMarker(raw[i], &markers[i]);
    }
    if ((valid[0] == 0U) || (valid[1] == 0U)) {
        if ((Persist_Blank(raw[0], 128U) != 0U) && (Persist_Blank(raw[1], 128U) != 0U)) {
            p->marker_previous_read = 1U; return APP_INTERFACE_OWNER_NOT_READY;
        }
        return APP_INTERFACE_OWNER_FAILED;
    }
    selected = (markers[1].generation > markers[0].generation) ? 1U : 0U;
    if ((markers[0].generation == markers[1].generation) && (memcmp(raw[0], raw[1], 128U) != 0)) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    if (markers[0].generation != markers[1].generation) {
        const uint8_t old = (uint8_t)(selected ^ 1U);
        if ((markers[selected].generation - markers[old].generation != 1U) ||
            ((markers[selected].open != 0U) ?
             (markers[selected].boot_incarnation_id <= markers[old].boot_incarnation_id) :
             ((markers[old].open == 0U) ||
              (markers[selected].boot_incarnation_id != markers[old].boot_incarnation_id)))) {
            return APP_INTERFACE_OWNER_FAILED;
        }
    }
    p->previous_marker = markers[selected]; p->marker_previous_read = 1U; *out = p->previous_marker;
    return APP_INTERFACE_OWNER_OK;
}

/* 独立诊断只读物理槽，复用原格式校验，不以本次复读改变最初的拒绝。 */
void AppInterfaceBoardPersistence_ReportBootSlots(AppInterfaceBoardPersistence *p)
{
    static const struct {
        const char *name;
        SafetyFramOwner owner;
        uint32_t address[2];
        uint32_t length;
    } records[] = {
        {"marker", SAFETY_FRAM_OWNER_BOOT_MARKER,
            {SAFETY_FRAM_BOOT_MARKER_A, SAFETY_FRAM_BOOT_MARKER_B}, 128U},
        {"journal", SAFETY_FRAM_OWNER_RESTORE_JOURNAL,
            {SAFETY_FRAM_RESTORE_JOURNAL_A, SAFETY_FRAM_RESTORE_JOURNAL_B}, 4096U},
        {"counter", SAFETY_FRAM_OWNER_BOOT_INCARNATION,
            {SAFETY_FRAM_BOOT_INCARNATION_A, SAFETY_FRAM_BOOT_INCARNATION_B}, 64U}
    };
    size_t i, slot;
    if (p == NULL || p->initialized != 1U || AppInterfaceContext_IsThread() != 1U) { return; }
    for (i = 0U; i < sizeof(records) / sizeof(records[0]); ++i) {
        for (slot = 0U; slot < 2U; ++slot) {
            const char *state = "invalid";
            SafetyFramStatus io = SAFETY_FRAM_OK;
            const uint32_t length = records[i].length;
            if (Persist_ReadObserved(records[i].owner, records[i].address[slot],
                    p->image, length, &io) != APP_INTERFACE_OWNER_OK) {
                state = io == SAFETY_FRAM_TIMEOUT ? "timeout" :
                    (io == SAFETY_FRAM_BUSY ? "busy" : "read-error");
            } else if (Persist_Blank(p->image, length)) {
                state = "blank";
            } else if (records[i].owner == SAFETY_FRAM_OWNER_BOOT_MARKER) {
                AppInterfaceBoardBootMarker marker;
                if (Persist_DecodeMarker(p->image, &marker)) { state = marker.open ? "open" : "closed"; }
                else if (Persist_U32(p->image) != MARKER_MAGIC) { state = "unknown-format"; }
            } else if (records[i].owner == SAFETY_FRAM_OWNER_RESTORE_JOURNAL) {
                AppInterfaceBoardJournalView view;
                if (Persist_Uniform(p->image + JOURNAL_COMMIT, 16U, 0U)) { state = "incomplete"; }
                else if (Persist_U32(p->image) != JOURNAL_MAGIC) { state = "unknown-format"; }
                else if (AppInterfaceBoardPersistence_DecodeSnapshot(p, p->image, length,
                        &view, &p->scratch_snapshot) == APP_INTERFACE_OWNER_OK) {
                    state = view.phase == APP_INTERFACE_BOARD_JOURNAL_CLOSED ? "closed" : "not-closed";
                }
            } else {
                uint64_t generation, high;
                if (Persist_DecodeBoot(p->image, &generation, &high)) { state = "initialized"; }
                else if (Persist_U32(p->image) != BOOT_MAGIC) { state = "unknown-format"; }
            }
            printf("ILBOOT reread %s[%c]=%s io=%u\r\n", records[i].name,
                slot == 0U ? 'A' : 'B', state, (unsigned int)io);
        }
    }
}

/* 用独立实际事务写原标记，失败保留未知债务。 */
static AppInterfaceOwnerResult Persist_WriteMarker(AppInterfaceBoardPersistence *p,
    const AppInterfaceBoardBootMarker *marker)
{
    uint8_t raw[128], verify[128]; AppInterfaceOwnerResult result; size_t i;
    (void)memset(raw, 0xFF, sizeof(raw)); SafetyValue_WriteU32Le(raw, MARKER_MAGIC);
    raw[4] = PERSIST_VERSION; raw[5] = 0U; raw[6] = 128U; raw[7] = 0U;
    SafetyValue_WriteU64Le(raw + 8U, marker->generation); SafetyValue_WriteU64Le(raw + 16U, marker->boot_incarnation_id);
    SafetyValue_WriteU64Le(raw + 24U, marker->previous_journal_sequence); SafetyValue_WriteU32Le(raw + 32U, marker->previous_journal_crc32c);
    SafetyValue_WriteU32Le(raw + 36U, (marker->open != 0U) ? 1U : 2U); Persist_Seal(raw, 104U, 112U, marker->generation);
    p->write_uncertain = 1U;
    for (i = 0U; i < 2U; i++) {
        const uint8_t slot = (uint8_t)((marker->generation & 1U) ^ (uint64_t)i);
        result = Persist_WriteSmall(SAFETY_FRAM_OWNER_BOOT_MARKER,
            (slot == 0U) ? SAFETY_FRAM_BOOT_MARKER_A : SAFETY_FRAM_BOOT_MARKER_B, raw, 128U);
        if (result != APP_INTERFACE_OWNER_OK) { return result; }
    }
    for (i = 0U; i < 2U; i++) {
        result = Persist_Read(SAFETY_FRAM_OWNER_BOOT_MARKER,
            (i == 0U) ? SAFETY_FRAM_BOOT_MARKER_A : SAFETY_FRAM_BOOT_MARKER_B, verify, 128U);
        if (result != APP_INTERFACE_OWNER_OK) { return result; }
        if (memcmp(raw, verify, 128U) != 0) { return APP_INTERFACE_OWNER_FAILED; }
    }
    p->current_marker = *marker; p->write_uncertain = 0U; return APP_INTERFACE_OWNER_OK;
}

/* 显式登记当前启动尝试，不能把未结束视为成功。 */
AppInterfaceOwnerResult AppInterfaceBoardPersistence_OpenBootMarker(AppInterfaceBoardPersistence *p,
    uint64_t previous_sequence, uint32_t previous_crc)
{
    AppInterfaceBoardBootMarker marker;
    if ((p == NULL) || (p->boot_initialized == 0U) || (p->marker_previous_read == 0U) ||
        (p->previous_journal_read == 0U) ||
        (previous_sequence != p->previous_journal_sequence) ||
        (previous_crc != p->previous_journal_crc32c) ||
        (p->write_uncertain != 0U) || (p->current_marker.generation != 0U) ||
        (p->previous_marker.generation >= UINT64_MAX - 1U)) { return APP_INTERFACE_OWNER_NOT_READY; }
    marker.generation = p->previous_marker.generation + 1U; marker.boot_incarnation_id = p->boot_incarnation_id;
    marker.previous_journal_sequence = previous_sequence; marker.previous_journal_crc32c = previous_crc; marker.open = 1U;
    return Persist_WriteMarker(p, &marker);
}

/* 仅最终栅栏关闭当前启动标记，成功后立即发布RAM。 */
AppInterfaceOwnerResult AppInterfaceBoardPersistence_CloseBootMarker(AppInterfaceBoardPersistence *p)
{
    AppInterfaceBoardBootMarker marker;
    AppInterfaceOwnerResult result;
    if ((p == NULL) || (p->boot_initialized == 0U) || (p->write_uncertain != 0U) ||
        (p->current_marker.open != 1U) || (p->current_marker.generation >= UINT64_MAX - 1U) ||
        (p->config.CheckBootFinalizeFence == NULL)) { return APP_INTERFACE_OWNER_NOT_READY; }
    result = p->config.CheckBootFinalizeFence(p->config.fence_context);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    marker = p->current_marker; marker.generation++; marker.open = 0U;
    return Persist_WriteMarker(p, &marker);
}
