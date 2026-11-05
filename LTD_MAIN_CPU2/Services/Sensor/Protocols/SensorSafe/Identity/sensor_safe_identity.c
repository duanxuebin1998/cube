/*
 * 模块职责：实现 SensorSafe CPU2 会话序号的双副本恢复和区间预留。
 * 数据边界：持久化记录逐字段编码，不依赖编译器结构体布局。
 * 掉电边界：高水位写后回读通过前，不发布对应区间中的任何序号。
 */
#include "Identity/sensor_safe_identity.h"

#include <limits.h>
#include <string.h>

#include "Core/sensor_safe_crc32c.h"
#include "conditional_logic.h"

#define SENSOR_SAFE_IDENTITY_MAGIC       0x49325653UL
#define SENSOR_SAFE_IDENTITY_VERSION     2U
#define SENSOR_SAFE_IDENTITY_CRC_OFFSET  20U

_Static_assert(SENSOR_SAFE_IDENTITY_RECORD_SIZE <= SENSOR_SAFE_IDENTITY_SLOT_SIZE,
               "SensorSafe identity record exceeds FRAM slot");
_Static_assert((SENSOR_SAFE_IDENTITY_SLOT_A_ADDRESS +
                SENSOR_SAFE_IDENTITY_SLOT_SIZE) <=
                   SENSOR_SAFE_IDENTITY_SLOT_B_ADDRESS,
               "SensorSafe identity FRAM slots overlap");

typedef struct {
    uint32_t generation;
    uint32_t high_water;
    uint8_t valid;
} SensorSafeIdentityRecord;

/*
 * 函数用途：从持久化镜像读取一个小端 16 位字段。
 * 调用场景：SensorSafe 记录解码。
 * 关键约束：调用方保证输入至少包含两个字节。
 */
static uint16_t SensorSafeIdentity_ReadU16(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8U));
}

/*
 * 函数用途：从持久化镜像读取一个小端 32 位字段。
 * 调用场景：SensorSafe 记录解码。
 * 关键约束：调用方保证输入至少包含四个字节。
 */
static uint32_t SensorSafeIdentity_ReadU32(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8U) |
           ((uint32_t)data[2] << 16U) |
           ((uint32_t)data[3] << 24U);
}

/*
 * 函数用途：向持久化镜像写入一个小端 16 位字段。
 * 调用场景：构造 SensorSafe 会话序号记录。
 * 关键约束：禁止通过结构体强制转换写入线格式。
 */
static void SensorSafeIdentity_WriteU16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)(value & 0xFFU);
    data[1] = (uint8_t)(value >> 8U);
}

/*
 * 函数用途：向持久化镜像写入一个小端 32 位字段。
 * 调用场景：构造 SensorSafe 会话序号记录。
 * 关键约束：禁止通过结构体强制转换写入线格式。
 */
static void SensorSafeIdentity_WriteU32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)(value & 0xFFU);
    data[1] = (uint8_t)((value >> 8U) & 0xFFU);
    data[2] = (uint8_t)((value >> 16U) & 0xFFU);
    data[3] = (uint8_t)(value >> 24U);
}

/*
 * 函数用途：判断 FRAM 槽是否从未初始化。
 * 调用场景：双槽都没有有效 SensorSafe 记录时区分空白与损坏。
 * 关键约束：只接受全 0 或全 0xFF，混合内容按损坏处理。
 */
static uint8_t SensorSafeIdentity_IsBlank(const uint8_t *raw)
{
    size_t local_index;
    uint8_t all_zero = 1U;
    uint8_t all_erased = 1U;

    for (local_index = 0U; local_index < (size_t)SENSOR_SAFE_IDENTITY_SLOT_SIZE; local_index++) {
        if (raw[local_index] != 0U) {
            all_zero = 0U;
        }
        if (raw[local_index] != 0xFFU) {
            all_erased = 0U;
        }
    }
    return (uint8_t)(((all_zero != 0U) || (all_erased != 0U)) ? 1U : 0U);
}

/*
 * 函数用途：检查记录之后的槽保留区是否保持擦除值。
 * 调用场景：SensorSafe 记录完整性校验。
 * 关键约束：保留区出现任意非 0xFF 字节时拒绝该副本。
 */
static uint8_t SensorSafeIdentity_PaddingValid(const uint8_t *raw,
                                                 size_t record_size)
{
    size_t local_index;

    for (local_index = record_size;
         local_index < (size_t)SENSOR_SAFE_IDENTITY_SLOT_SIZE;
         local_index++) {
        if (raw[local_index] != 0xFFU) {
            return 0U;
        }
    }
    return 1U;
}

/*
 * 函数用途：解码并校验一个 SensorSafe 会话序号副本。
 * 调用场景：初始化恢复和写后回读校验。
 * 关键约束：魔数、版本、长度、保留字段、CRC 和填充必须全部通过。
 */
static SensorSafeIdentityRecord SensorSafeIdentity_DecodeRecord(
    const uint8_t *raw)
{
    SensorSafeIdentityRecord record;
    uint32_t expected_crc;

    (void)memset(&record, 0, sizeof(record));
    /* 记录头或保留字段异常时整副本无效，不能尝试使用残留高水位。 */
    if ((SensorSafeIdentity_ReadU32(&raw[0]) != SENSOR_SAFE_IDENTITY_MAGIC) ||
        (SensorSafeIdentity_ReadU16(&raw[4]) != SENSOR_SAFE_IDENTITY_VERSION) ||
        (SensorSafeIdentity_ReadU16(&raw[6]) != SENSOR_SAFE_IDENTITY_RECORD_SIZE) ||
        (SensorSafeIdentity_ReadU32(&raw[16]) != 0U)) {
        return record;
    }
    expected_crc = SensorSafeCrc32c_Calculate(raw,
                                               SENSOR_SAFE_IDENTITY_CRC_OFFSET);
    /* CRC 或填充异常说明副本可能被撕写，必须保持无效状态。 */
    if ((SensorSafeIdentity_ReadU32(&raw[SENSOR_SAFE_IDENTITY_CRC_OFFSET]) !=
         expected_crc) ||
        (SensorSafeIdentity_PaddingValid(raw,
                                           SENSOR_SAFE_IDENTITY_RECORD_SIZE) == 0U)) {
        return record;
    }
    record.generation = SensorSafeIdentity_ReadU32(&raw[8]);
    record.high_water = SensorSafeIdentity_ReadU32(&raw[12]);
    if ((record.generation == 0U) || (record.high_water == 0U)) {
        (void)memset(&record, 0, sizeof(record));
        return record;
    }
    record.valid = 1U;
    return record;
}

/*
 * 函数用途：构造一个固定布局的 SensorSafe 会话序号记录。
 * 调用场景：预留新区间并写入 FRAM 双副本之前。
 * 关键约束：未使用字节保持 0xFF，保留字段固定为零。
 */
static void SensorSafeIdentity_Encode(uint32_t generation,
                                        uint32_t high_water,
                                        uint8_t *raw)
{
    (void)memset(raw, 0xFF, (size_t)SENSOR_SAFE_IDENTITY_SLOT_SIZE);
    SensorSafeIdentity_WriteU32(&raw[0], SENSOR_SAFE_IDENTITY_MAGIC);
    SensorSafeIdentity_WriteU16(&raw[4], SENSOR_SAFE_IDENTITY_VERSION);
    SensorSafeIdentity_WriteU16(&raw[6], SENSOR_SAFE_IDENTITY_RECORD_SIZE);
    SensorSafeIdentity_WriteU32(&raw[8], generation);
    SensorSafeIdentity_WriteU32(&raw[12], high_water);
    SensorSafeIdentity_WriteU32(&raw[16], 0U);
    SensorSafeIdentity_WriteU32(
        &raw[SENSOR_SAFE_IDENTITY_CRC_OFFSET],
        SensorSafeCrc32c_Calculate(raw, SENSOR_SAFE_IDENTITY_CRC_OFFSET));
}

/*
 * 函数用途：写入一个 FRAM 副本并立即完整回读校验。
 * 调用场景：每次推进 SensorSafe 会话序号高水位。
 * 关键约束：底层返回成功但内容不一致时仍必须失败关闭。
 */
static uint8_t SensorSafeIdentity_WriteAndVerify(
    const SensorSafeIdentityOps *ops,
    uint32_t address,
    const uint8_t *raw)
{
    uint8_t verify[SENSOR_SAFE_IDENTITY_SLOT_SIZE];
    SensorSafeIdentityRecord record;

    /* 写入、完整回读和逐字节比较缺一不可，不能只信任底层成功返回值。 */
    if (ops->write(address, raw, (size_t)SENSOR_SAFE_IDENTITY_SLOT_SIZE) == 0U) {
        return 0U;
    }
    (void)memset(verify, 0, sizeof(verify));
    if (ops->read(address, verify, sizeof(verify)) == 0U) {
        return 0U;
    }
    record = SensorSafeIdentity_DecodeRecord(verify);
    if ((((record.valid == 0U)) ? 1 : (((memcmp(raw, verify, sizeof(verify)) != 0)) ? 1 : 0))) {
        return 0U;
    }
    return 1U;
}

/*
 * 函数用途：可靠提交新的序号高水位并发布内存区间。
 * 调用场景：初始化或当前预留区间耗尽时。
 * 关键约束：两个副本均写后回读通过才允许使用新区间。
 */
static SensorSafeIdentityResult SensorSafeIdentity_Reserve(
    SensorSafeIdentityContext *context,
    uint32_t base)
{
    uint8_t raw[SENSOR_SAFE_IDENTITY_SLOT_SIZE];
    uint32_t primary_address;
    uint32_t secondary_address;
    uint32_t next_generation;
    uint32_t next_high_water;

    /* 代际或高水位无法继续单调增长时，禁止回绕复用历史 nonce。 */
    if ((context->generation == UINT32_MAX) ||
        (base > (UINT32_MAX - SENSOR_SAFE_IDENTITY_RESERVATION))) {
        return SENSOR_SAFE_IDENTITY_COUNTER_EXHAUSTED;
    }
    next_generation = context->generation + 1U;
    next_high_water = base + SENSOR_SAFE_IDENTITY_RESERVATION;
    SensorSafeIdentity_Encode(next_generation, next_high_water, raw);
    if ((next_generation & 1U) != 0U) {
        primary_address = SENSOR_SAFE_IDENTITY_SLOT_A_ADDRESS;
        secondary_address = SENSOR_SAFE_IDENTITY_SLOT_B_ADDRESS;
    } else {
        primary_address = SENSOR_SAFE_IDENTITY_SLOT_B_ADDRESS;
        secondary_address = SENSOR_SAFE_IDENTITY_SLOT_A_ADDRESS;
    }
    /* 双副本任一写后校验失败都不发布内存新区间。 */
    if (SensorSafeIdentity_WriteAndVerify(&context->ops,
                                            primary_address,
                                            raw) == 0U) {
        return SENSOR_SAFE_IDENTITY_STORAGE_ERROR;
    }
    if (SensorSafeIdentity_WriteAndVerify(&context->ops,
                                            secondary_address,
                                            raw) == 0U) {
        return SENSOR_SAFE_IDENTITY_STORAGE_ERROR;
    }
    context->generation = next_generation;
    context->next_nonce = base + 1U;
    context->reserved_high_water = next_high_water;
    return SENSOR_SAFE_IDENTITY_OK;
}

/*
 * 函数用途：从两个有效 SensorSafe 副本中选择可信的最新高水位。
 * 调用场景：初始化恢复。
 * 关键约束：同代不同值或较新代高水位不增长均判为冲突。
 */
static SensorSafeIdentityResult SensorSafeIdentity_SelectNewest(
    SensorSafeIdentityRecord record_a,
    SensorSafeIdentityRecord record_b,
    SensorSafeIdentityRecord *selected)
{
    if ((record_a.valid == 0U) && (record_b.valid == 0U)) {
        (void)memset(selected, 0, sizeof(*selected));
        return SENSOR_SAFE_IDENTITY_OK;
    }
    if ((record_a.valid != 0U) && (record_b.valid != 0U)) {
        /* 同代必须有相同高水位，跨代则高水位必须随代际严格增长。 */
        if (record_a.generation == record_b.generation) {
            if (record_a.high_water != record_b.high_water) {
                return SENSOR_SAFE_IDENTITY_RECORD_CONFLICT;
            }
            *selected = record_a;
            return SENSOR_SAFE_IDENTITY_OK;
        }
        if (record_a.generation > record_b.generation) {
            if (record_a.high_water <= record_b.high_water) {
                return SENSOR_SAFE_IDENTITY_RECORD_CONFLICT;
            }
            *selected = record_a;
        } else {
            if (record_b.high_water <= record_a.high_water) {
                return SENSOR_SAFE_IDENTITY_RECORD_CONFLICT;
            }
            *selected = record_b;
        }
        return SENSOR_SAFE_IDENTITY_OK;
    }
    /* SensorSafe 的双副本提交缺一不可；单个有效槽可能是掉电留下的未完成代次。 */
    return SENSOR_SAFE_IDENTITY_RECORD_CONFLICT;
}

/*
 * 函数用途：恢复双副本并预留一个新的 SensorSafe 会话序号区间。
 * 调用场景：FRAM 初始化完成后、首次发送 SensorSafe HELLO 之前。
 * 关键约束：双槽读取、记录一致性或新区间提交任一失败都禁止发布可用序号。
 */
SensorSafeIdentityResult SensorSafeIdentity_Initialize(
    SensorSafeIdentityContext *context,
    const SensorSafeIdentityOps *ops)
{
    uint8_t raw_a[SENSOR_SAFE_IDENTITY_SLOT_SIZE];
    uint8_t raw_b[SENSOR_SAFE_IDENTITY_SLOT_SIZE];
    SensorSafeIdentityRecord record_a;
    SensorSafeIdentityRecord record_b;
    SensorSafeIdentityRecord selected;
    SensorSafeIdentityResult result;
    uint32_t base = 0U;

    if ((context == NULL) || (ops == NULL) ||
        (ops->read == NULL) || (ops->write == NULL)) {
        return SENSOR_SAFE_IDENTITY_INVALID_ARGUMENT;
    }
    (void)memset(context, 0, sizeof(*context));
    context->ops = *ops;
    /* 两个固定槽必须都可完整读取，单槽读失败不能降级启动安全会话。 */
    if (((
            (ops->read(SENSOR_SAFE_IDENTITY_SLOT_A_ADDRESS,
                               raw_a,
                               sizeof(raw_a)) == 0U)) ? 1 : ((
            (ops->read(SENSOR_SAFE_IDENTITY_SLOT_B_ADDRESS,
                       raw_b,
                       sizeof(raw_b)) == 0U)) ? 1 : 0))) {
        return SENSOR_SAFE_IDENTITY_STORAGE_ERROR;
    }
    record_a = SensorSafeIdentity_DecodeRecord(raw_a);
    record_b = SensorSafeIdentity_DecodeRecord(raw_b);
    result = SensorSafeIdentity_SelectNewest(record_a, record_b, &selected);
    if (result != SENSOR_SAFE_IDENTITY_OK) {
        return result;
    }
    if (selected.valid != 0U) {
        context->generation = selected.generation;
        base = selected.high_water;
    } else {
        /* 双槽都无有效记录时只接受真正空白介质，损坏内容必须人工处置。 */
        if ((SensorSafeIdentity_IsBlank(raw_a) == 0U) ||
            (SensorSafeIdentity_IsBlank(raw_b) == 0U)) {
            return SENSOR_SAFE_IDENTITY_RECORD_CONFLICT;
        }
    }
    result = SensorSafeIdentity_Reserve(context, base);
    if (result != SENSOR_SAFE_IDENTITY_OK) {
        return result;
    }
    context->initialized = 1U;
    return SENSOR_SAFE_IDENTITY_OK;
}

/*
 * 函数用途：取得一个已经由 FRAM 高水位覆盖的非零 host_nonce。
 * 调用场景：每次实际发送新的 SensorSafe HELLO 请求之前。
 * 关键约束：当前区间耗尽时必须先可靠续订；失败时不得写出候选序号。
 */
SensorSafeIdentityResult SensorSafeIdentity_NextHostNonce(
    SensorSafeIdentityContext *context,
    uint32_t *host_nonce)
{
    SensorSafeIdentityResult result;

    if ((context == NULL) || (host_nonce == NULL)) {
        return SENSOR_SAFE_IDENTITY_INVALID_ARGUMENT;
    }
    if (context->initialized == 0U) {
        return SENSOR_SAFE_IDENTITY_NOT_INITIALIZED;
    }
    /* 区间耗尽时先可靠续订；续订失败不得写出可能复用的 nonce。 */
    if ((context->next_nonce == 0U) ||
        (context->next_nonce > context->reserved_high_water)) {
        result = SensorSafeIdentity_Reserve(context,
                                              context->reserved_high_water);
        if (result != SENSOR_SAFE_IDENTITY_OK) {
            return result;
        }
    }
    *host_nonce = context->next_nonce;
    context->next_nonce++;
    return SENSOR_SAFE_IDENTITY_OK;
}
