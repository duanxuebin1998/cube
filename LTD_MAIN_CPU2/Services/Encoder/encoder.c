/*
 * encoder.c
 *
 *  Created on: Mar 21, 2025
 *      Author: Duan Xuebin
 */
#include "../Utilities/cube_register_access.h"

#include <math.h>
#include "AS5145.h"
#include "encoder.h"
#include "mb85rs2m.h"
#include "my_crc.h"
#include "motor_ctrl.h"
#include "system_parameter.h"
#include <limits.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include "conditional_logic.h"

/* 当前累计计数与最近成功持久化计数，单位均为AS5145的1/4096圈。 */
volatile int32_t g_encoder_count = 0;
static volatile int32_t g_encoder_saved = 0;

/* s_encoder_previous_angle用于跨零点展开单圈角；MAX_ANGLE是AS5145每圈离散计数。 */
static uint16_t s_encoder_previous_angle = 0U;
static const uint16_t MAX_ANGLE = 4096U;

/*
 * V1旧格式：单槽记录，没有结构长度、代次和提交标记。
 * 仅用于上电兼容迁移；读取成功后立即转换为V2，后续不再写V1。
 */
typedef struct {
    uint32_t magic;          /* 固定魔术字，排除未初始化区域。 */
    uint32_t version;        /* 固定为ENCODER_STORE_VERSION_V1。 */
    int32_t encoder_count;   /* 掉电前累计计数。 */
    uint32_t prev_angle;     /* 掉电前单圈角，必须小于4096。 */
    uint32_t crc;            /* 从version到prev_angle的硬件CRC32。 */
} EncoderPersistRecordV1;

/*
 * V2当前格式：A/B原子提交记录中包含保存原因。
 * 写入顺序为未提交主体、完整读回、最后提交标记、再次完整校验。
 */
typedef struct {
    uint32_t magic;          /* 编码器记录魔术字。 */
    uint32_t version;        /* 固定为V2。 */
    uint32_t struct_size;    /* 当前结构实际字节数。 */
    uint32_t generation;     /* 每次成功提交递增，用于A/B选新。 */
    uint32_t persist_reason; /* 普通阈值保存或紧急掉电保存。 */
    int32_t encoder_count;   /* 本次快照累计计数。 */
    uint32_t prev_angle;     /* 本次快照单圈角。 */
    uint32_t sample_sequence;/* 本次快照对应的采样序号。 */
    uint32_t crc;            /* 从version到sample_sequence的CRC32。 */
    uint32_t commit_marker;  /* 最后提交标记，防止接受半写记录。 */
} EncoderPersistRecordV2;

/*
 * 独立掉电回执：只有V2 A/B记录成功后才提交。
 * 下次启动必须同时满足BOR/POR、ADC来源、CRC/标记有效及代次/计数一致，才确认成功。
 */
typedef struct {
    uint32_t magic;              /* 掉电回执魔术字。 */
    uint32_t source;             /* ADC真实低压或PWRTEST软件测试。 */
    uint32_t encoder_generation; /* 与已提交V2记录绑定的代次。 */
    int32_t encoder_count;       /* 与已提交V2记录绑定的累计计数。 */
    uint32_t crc;                /* 从source到encoder_count的CRC32。 */
    uint32_t commit_marker;      /* 最后提交标记。 */
} EncoderPowerSaveReceipt;

/* “ENCD”，用于识别编码器持久化记录。 */
#define ENCODER_STORE_MAGIC                0x454E4344u
/* 支持读取的历史格式版本号；当前只写V2。 */
#define ENCODER_STORE_VERSION_V1           1U
/* 编码器 A/B 持久化记录格式版本 2；加载时只有版本、长度、原因和 CRC 均通过才接受该记录。 */
#define ENCODER_STORE_VERSION_V2           2U
/* “COMT”，记录主体读回成功后最后单独写入。 */
#define ENCODER_STORE_COMMIT_MARKER        0x434F4D54u
/* “NORM”和“EMER”，区分普通保存与紧急保存证据。 */
#define ENCODER_PERSIST_REASON_NORMAL       0x4E4F524Du
/* 编码器紧急掉电保存原因标记 0x454D4552（ASCII 'EMER'）；用于区分正常保存和低压紧急快照。 */
#define ENCODER_PERSIST_REASON_EMERGENCY    0x454D4552u
/* 编码器A槽沿用历史FRAM角度地址，避免破坏现场数据布局。 */
#define FRAM_ENCODER_A_ADDRESS             FRAM_ANGLE_ADDRESS
/* 每槽预留64字节；V2实际结构必须由编译期断言确认可容纳。 */
#define FRAM_ENCODER_SLOT_SIZE             0x40U
/* 编码器持久化 B 槽起始地址；由 A 槽地址加单槽大小计算，保证两个槽连续且不重叠。 */
#define FRAM_ENCODER_B_ADDRESS             (FRAM_ENCODER_A_ADDRESS + FRAM_ENCODER_SLOT_SIZE)
/* 独立掉电回执地址，不与A/B记录共享提交标记。 */
#define FRAM_POWER_SAVE_RECEIPT_ADDRESS    0x1180U
/* “PWRS”和“COMT”，分别标识回执类型及完整提交。 */
#define POWER_SAVE_RECEIPT_MAGIC           0x50575253U
/* 掉电保存回执提交标记 0x434F4D54（ASCII 'COMT'）；最后写入，用于判断回执是否完成原子提交。 */
#define POWER_SAVE_RECEIPT_COMMIT_MARKER   0x434F4D54U
/* 上电等待AS5145首个有效帧的最大时间，单位ms。 */
#define ENCODER_BOOT_READY_TIMEOUT_MS      1500U
/* 编译期容量检查表达式，防止结构扩展越过A/B槽边界。 */
#define ENCODER_RECORD_V2_FITS_SLOT        (sizeof(EncoderPersistRecordV2) <= FRAM_ENCODER_SLOT_SIZE)
/* 普通运行每累计变化256计数请求保存，约为1/16圈。 */
#define ENCODER_PERSIST_THRESHOLD_COUNTS   256
#define ENCODER_BOOT_STABLE_FRAMES          3U
#define ENCODER_BOOT_STABLE_DELTA_COUNTS    16
#define ENCODER_POWERON_CHANGE_LIMIT_COUNTS 320
#define ENCODER_RUNTIME_GAP_MAX_MS          50U
#define ENCODER_PHYSICAL_MAX_SPEED_MM_MIN   20000UL
#define ENCODER_DYNAMIC_MARGIN_PERCENT      125UL
#define ENCODER_DYNAMIC_EXTRA_COUNTS        8UL
/* 线程态同步保存单次调用的最大快照提交次数。 */
#define ENCODER_PERSIST_RETRY_LIMIT        3U
/* 紧急PendSV跨多次调度累计允许的总尝试次数。 */
#define ENCODER_EMERGENCY_TOTAL_ATTEMPTS   3U
/* 普通保存持续失败时退避，避免每个10ms采样周期都占用PendSV；紧急保存不受限制。 */
#define ENCODER_NORMAL_PERSIST_RETRY_MS     200U

/* 保留原两个布局谓词，以C11编译期断言拒绝槽位超限或回执尺寸改变。 */
_Static_assert(ENCODER_RECORD_V2_FITS_SLOT, "EncoderPersistRecordV2 exceeds FRAM slot");
_Static_assert(sizeof(EncoderPowerSaveReceipt) == 24U, "EncoderPowerSaveReceipt layout changed");

/*
 * 下列状态横跨PendSV、SysTick和主循环。volatile字段用于可见性；快照、请求完成和
 * 报告发布等多字段一致性由短临界区及请求序号共同保证。
 */
static volatile uint8_t s_encoder_persist_pending = 0U; /* 普通或紧急快照待提交。 */
static volatile uint32_t s_encoder_normal_persist_retry_tick = 0U;
static volatile uint8_t s_encoder_emergency_persist_pending = 0U; /* 紧急A/B与回执流程未结束。 */
static volatile uint32_t s_encoder_emergency_request_sequence = 0U; /* 区分保存期间到达的新请求。 */
static volatile uint8_t s_encoder_emergency_attempt_count = 0U; /* 当前紧急请求累计失败次数。 */
static volatile EncoderEmergencyPersistSource s_encoder_emergency_source =
    ENCODER_EMERGENCY_SOURCE_NONE; /* 当前紧急请求来源，ADC优先于测试。 */
static volatile uint8_t s_encoder_position_valid = 0U; /* 累计位置是否可被保存和用于运动。 */
static volatile uint32_t s_encoder_sample_sequence = 0U; /* 每个已处理有效帧递增一次。 */
static volatile uint8_t s_encoder_angle_synchronized = 0U;
static volatile uint8_t s_encoder_boot_stable_count = 0U;
static volatile uint8_t s_encoder_boot_change_latched = 0U;
static volatile uint8_t s_encoder_runtime_resynchronizing = 0U;
static volatile uint8_t s_encoder_cold_sync_completed = 0U;
static uint16_t s_encoder_boot_candidate_angle = 0U;
static uint32_t s_encoder_last_accepted_tick = 0U;

/* 只服务安全快照的附加来源；失败不改变普通计数、故障或持久化流程。 */
static EncoderSampleClockFn s_encoder_sample_clock = NULL;
static void *s_encoder_sample_clock_context = NULL;
static volatile uint8_t s_encoder_sample_source_started = 0U;
static volatile uint8_t s_encoder_position_sample_valid = 0U;
static EncoderPositionSample s_encoder_position_sample;
static volatile int16_t s_encoder_last_candidate_delta = 0;
static volatile uint16_t s_encoder_last_candidate_limit = 0U;
static volatile uint32_t s_encoder_last_candidate_dt_ms = 0U;
static volatile uint32_t s_encoder_rejected_sample_count = 0U;
static volatile uint32_t s_encoder_direction_mismatch_count = 0U;
static volatile uint8_t s_encoder_last_reject_reason = (uint8_t)ENCODER_REJECT_NONE;
static volatile EncoderPersistResult s_encoder_last_commit_result = ENCODER_PERSIST_RESULT_NONE; /* 最近提交结果。 */
static volatile EncoderPowerLossPersistResult s_encoder_boot_power_loss_result =
    ENCODER_POWER_LOSS_RESULT_NO_RECORD; /* 本次启动对上次掉电的判定。 */
static volatile uint8_t s_encoder_boot_power_loss_save_failed = 0U; /* 是否需升级为23-6故障。 */
static volatile uint8_t s_encoder_emergency_report_ready = 0U; /* 一次性结果快照可供主循环消费。 */
static EncoderEmergencyPersistenceReport s_encoder_emergency_report; /* PendSV到主循环的固定结果邮箱。 */
static uint16_t s_encoder_saved_angle = 0U; /* 最近成功提交时的单圈角。 */
static uint32_t s_encoder_active_slot = FRAM_ENCODER_A_ADDRESS; /* 当前有效A/B槽地址。 */
static uint32_t s_encoder_generation = 0U; /* 当前活动记录代次。 */

static void update_sensor_height_from_encoder_impl(bool force_position_update);
static int16_t EncoderWrapDelta(uint16_t current_angle, uint16_t reference_angle);
static uint16_t EncoderRuntimeDeltaLimit(uint32_t dt_ms);
static void EncoderRecordRejectedSample(int16_t delta,
                                        uint16_t limit,
                                        uint32_t dt_ms,
                                        EncoderRejectReason reason);
static uint32_t EncoderSynchronizeAngleSample(uint16_t current_angle,
                                              uint32_t sample_tick,
                                              bool *sample_accepted);
static uint32_t EncoderProcessRuntimeSample(uint16_t current_angle,
                                            uint32_t sample_tick,
                                            bool *sample_accepted);

/**
 * @brief 计算V1记录受保护字段CRC；magic用于快速识别，不纳入历史CRC兼容范围。
 *
 * @param record 待校验的 V1 编码器持久化记录；CRC 范围从 version 起至 crc 字段之前。
 * @return 返回 V1 记录从 version 到 prev_angle 连续字段的硬件 CRC32；magic 和 crc 字段本身不参与计算。
 */
static uint32_t EncoderRecordV1CRC(const EncoderPersistRecordV1 *record)
{
    const uint8_t *base = (const uint8_t *)&record->version;
    const uint32_t length =
        (uint32_t)(offsetof(EncoderPersistRecordV1, crc) - offsetof(EncoderPersistRecordV1, version));
    return CRC32_HAL(base, length);
}

/**
 * @brief 计算V2记录CRC，覆盖保存原因、累计位置、单圈角和样本序号。
 *
 * @param record 待校验的 V2 编码器持久化记录；CRC 范围从 version 起至 crc 字段之前。
 * @return 返回 V2 记录从 version 到 sample_sequence 连续字段的硬件 CRC32；magic、crc 和最后提交标记不参与计算。
 */
static uint32_t EncoderRecordV2CRC(const EncoderPersistRecordV2 *record)
{
    const uint8_t *base = (const uint8_t *)&record->version;
    const uint32_t length =
        (uint32_t)(offsetof(EncoderPersistRecordV2, crc) - offsetof(EncoderPersistRecordV2, version));
    return CRC32_HAL(base, length);
}

/**
 * @brief 计算掉电回执CRC；魔术字和最后提交标记不进入CRC范围。
 *
 * @param receipt 待计算 CRC 的掉电保存回执；校验范围不包含回执自身的 crc 字段。
 * @return 返回掉电回执从 source 到 encoder_count 连续字段的硬件 CRC32；magic、crc 和 commit_marker 不参与计算。
 */
static uint32_t EncoderPowerSaveReceiptCRC(const EncoderPowerSaveReceipt *receipt)
{
    const uint8_t *base = (const uint8_t *)&receipt->source;
    const uint32_t length =
        (uint32_t)(offsetof(EncoderPowerSaveReceipt, crc) -
                   offsetof(EncoderPowerSaveReceipt, source));
    return CRC32_HAL(base, length);
}

/**
 * @brief 完整验证当前V2记录，拒绝未知保存原因和未最终提交的半写记录。
 *
 * @param record 待完整校验的只读 V2 编码器持久化记录，包含结构、代次、保存原因、CRC 和提交标记。
 * @return true 表示魔术字、V2 版本、结构长度、保存原因、角度范围、提交标记和 CRC 全部有效；false 表示任一字段不符，记录不得用于恢复。
 */
static bool EncoderRecordV2IsValid(const EncoderPersistRecordV2 *record)
{
    if (record->magic != ENCODER_STORE_MAGIC) {
        return false;
    }
    if ((record->version != ENCODER_STORE_VERSION_V2) ||
        (record->struct_size != sizeof(EncoderPersistRecordV2))) {
        return false;
    }
    if ((record->persist_reason != ENCODER_PERSIST_REASON_NORMAL) &&
        (record->persist_reason != ENCODER_PERSIST_REASON_EMERGENCY)) {
        return false;
    }
    if (record->prev_angle >= MAX_ANGLE) {
        return false;
    }
    if (record->commit_marker != ENCODER_STORE_COMMIT_MARKER) {
        return false;
    }
    return EncoderRecordV2CRC(record) == record->crc;
}

/**
 * @brief 从指定 FRAM 槽位读取一份 V2 编码器持久化记录。
 *
 * @param address 编码器持久化记录所在的 FRAM 槽绝对字节地址；函数从该槽读取固定版本结构并继续校验。
 * @param record V2 编码器持久化记录输出对象；FRAM 读取成功时写入原始槽内容，尚未执行有效性判断。
 * @return true 表示指定 FRAM 地址的完整 V2 原始记录已读入 record；false 表示 FRAM_Read 未返回 FRAM_STATUS_OK。
 */
static bool EncoderReadV2Raw(uint32_t address, EncoderPersistRecordV2 *record)
{
    return FRAM_Read((uint8_t *)record, address, sizeof(*record)) == FRAM_STATUS_OK;
}

/**
 * @brief 读取并校验旧版 V1 编码器持久化记录。
 *
 * @param address 编码器持久化记录所在的 FRAM 槽绝对字节地址；函数从该槽读取固定版本结构并继续校验。
 * @param record 旧版 V1 编码器记录输出对象；仅在 FRAM 读取且魔术字、版本、角度和 CRC 均有效时可用。
 * @return true 表示旧版记录已读出，且魔术字、V1 版本、角度范围和 CRC 全部有效；false 表示 FRAM 读取失败或任一完整性检查不通过。
 */
static bool EncoderReadV1(uint32_t address, EncoderPersistRecordV1 *record)
{
    if (FRAM_Read((uint8_t *)record, address, sizeof(*record)) != FRAM_STATUS_OK) {
        return false;
    }
    if ((record->magic != ENCODER_STORE_MAGIC) ||
        (record->version != ENCODER_STORE_VERSION_V1) ||
        (record->prev_angle >= MAX_ANGLE)) {
        return false;
    }
    return EncoderRecordV1CRC(record) == record->crc;
}

/*
 * 函数用途：按32位回绕差判断持久化重试节拍是否尚未到期。
 * 调用场景：原短路条件走到重试判断时调用，保持易变节拍的读取位置。
 * 关键约束：以无符号差的最高位判断尚未到期，保持半周期边界；不打印、不阻塞、不修改状态，可在中断中调用。
 */
static inline bool EncoderTickIsBefore(uint32_t now, uint32_t deadline)
{
    const uint32_t elapsed = now - deadline;
    return elapsed >= 0x80000000UL;
}

/**
 * @brief 以有符号差比较32bit代次，使正常回绕后仍能在半个计数空间内判断新旧。
 *
 * @param candidate 待校验或比较的候选值。该值是新读取的 32 位编码器持久化代次，使用有符号差比较以兼容正常回绕。
 * @param reference 用于比较新旧关系的编码器代次基准值。
 * @return true 表示 candidate 在 32 位代次的半计数空间内晚于 reference；false 表示两者相等，或 candidate 按回绕规则不比 reference 新。
 */
static bool EncoderGenerationIsNewer(uint32_t candidate, uint32_t reference)
{
    const uint32_t generation_delta = candidate - reference;
    return ((int32_t)generation_delta) > 0;
}

/**
 * @brief 校验掉电保存回执的魔术字、提交标记和 CRC。
 *
 * @param receipt 待核对魔数、版本、编码器计数和 CRC 的掉电保存回执。
 * @return true 表示上述校验全部通过；false 表示至少一项校验未通过。
 */
static bool EncoderPowerSaveReceiptIsValid(const EncoderPowerSaveReceipt *receipt)
{
    if ((receipt->magic != POWER_SAVE_RECEIPT_MAGIC) ||
        (receipt->commit_marker != POWER_SAVE_RECEIPT_COMMIT_MARKER)) {
        return false;
    }
    if ((receipt->source != (uint32_t)ENCODER_EMERGENCY_SOURCE_ADC) &&
        (receipt->source != (uint32_t)ENCODER_EMERGENCY_SOURCE_TEST)) {
        return false;
    }
    return EncoderPowerSaveReceiptCRC(receipt) == receipt->crc;
}

/**
 * @brief 紧急保存开始前先清旧回执提交标记。
 *
 * 若后续掉电中断，新启动只能看到不完整回执，不能误用上一次成功证据。
 *
 * @return true 表示掉电回执提交标记已清零写入 FRAM；false 表示该标记写入失败，旧回执不能被视为已安全失效。
 */
static bool EncoderInvalidatePowerSaveReceipt(void)
{
    uint32_t cleared_marker = 0U;
    const uint32_t marker_address =
        FRAM_POWER_SAVE_RECEIPT_ADDRESS +
        (uint32_t)offsetof(EncoderPowerSaveReceipt, commit_marker);

    return FRAM_Write((const uint8_t *)&cleared_marker,
                      marker_address,
                      sizeof(cleared_marker)) == FRAM_STATUS_OK;
}

/**
 * @brief 在编码器A/B提交完成后写入独立掉电回执。
 *
 * @details 调用场景：真实低压和PWRTEST紧急保存。
 * @note 关键约束：先清提交标记，主体写后读回，最后提交并再次校验。
 *
 * @param source 编码器紧急持久化请求来源；用于区分掉电监测、中断请求和其它触发路径，并写入保存回执与诊断快照。
 * @param generation 代际。
 * @param encoder_count 准备写入掉电回执的编码器累计计数。
 * @return true 表示回执主体写入、主体读回一致、提交标记后写及标记读回均成功；false 表示任一 FRAM 读写失败、主体不一致，或提交标记未正确落盘。
 */
static bool EncoderWritePowerSaveReceipt(EncoderEmergencyPersistSource source,
                                         uint32_t generation,
                                         int32_t encoder_count)
{
    EncoderPowerSaveReceipt receipt;
    EncoderPowerSaveReceipt verify;
    uint32_t marker = POWER_SAVE_RECEIPT_COMMIT_MARKER;
    uint32_t marker_verify = 0U;
    const uint32_t marker_address =
        FRAM_POWER_SAVE_RECEIPT_ADDRESS +
        (uint32_t)offsetof(EncoderPowerSaveReceipt, commit_marker);

    (void)memset(&receipt, 0, sizeof(receipt));
    receipt.magic = POWER_SAVE_RECEIPT_MAGIC;
    receipt.source = (uint32_t)source;
    receipt.encoder_generation = generation;
    receipt.encoder_count = encoder_count;
    receipt.crc = EncoderPowerSaveReceiptCRC(&receipt);

    if (FRAM_Write((const uint8_t *)&receipt,
                   FRAM_POWER_SAVE_RECEIPT_ADDRESS,
                   (uint32_t)offsetof(EncoderPowerSaveReceipt, commit_marker)) !=
        FRAM_STATUS_OK) {
        return false;
    }
    if (FRAM_Read((uint8_t *)&verify,
                  FRAM_POWER_SAVE_RECEIPT_ADDRESS,
                  sizeof(verify)) != FRAM_STATUS_OK) {
        return false;
    }
    if ((memcmp((const uint8_t *)&receipt,
                (const uint8_t *)&verify,
                offsetof(EncoderPowerSaveReceipt, commit_marker)) != 0) ||
        (verify.commit_marker != 0U)) {
        return false;
    }
    if (FRAM_Write((const uint8_t *)&marker,
                   marker_address,
                   sizeof(marker)) != FRAM_STATUS_OK) {
        return false;
    }
    if ((FRAM_Read((uint8_t *)&marker_verify,
                   marker_address,
                   sizeof(marker_verify)) != FRAM_STATUS_OK) ||
        (marker_verify != marker)) {
        return false;
    }
    return true;
}

/**
 * @brief 向非活动槽提交一份带保存原因的编码器快照。
 *
 * @details 调用场景：运行期阈值保存、停稳强制保存、旧格式迁移和掉电紧急保存。
 * @note 关键约束：先写未提交记录，完整读回后最后写提交标记；旧活动槽不被本次覆盖。
 *
 * @param encoder_count 准备持久化的编码器累计计数。
 * @param angle 角度。
 * @param sample_sequence 序列。
 * @param persist_reason 编码器快照持久化原因，决定日志和恢复口径。
 * @return true 表示新记录已写入非活动槽、完整读回一致、提交标记已后写确认，且活动槽/代次/运行快照已原子切换；false 表示任一 FRAM 写读、内容核对或最终有效性检查失败。
 */
static bool EncoderPersistSnapshot(int32_t encoder_count,
                                   uint16_t angle,
                                   uint32_t sample_sequence,
                                   uint32_t persist_reason)
{
    EncoderPersistRecordV2 record;
    EncoderPersistRecordV2 verify;
    uint32_t target_slot;
    uint32_t marker = ENCODER_STORE_COMMIT_MARKER;
    uint32_t primask;

    target_slot = (s_encoder_active_slot == FRAM_ENCODER_A_ADDRESS) ?
                  FRAM_ENCODER_B_ADDRESS :
                  FRAM_ENCODER_A_ADDRESS;

    (void)memset(&record, 0, sizeof(record));
    record.magic = ENCODER_STORE_MAGIC;
    record.version = ENCODER_STORE_VERSION_V2;
    record.struct_size = sizeof(EncoderPersistRecordV2);
    record.generation = s_encoder_generation + 1U;
    record.persist_reason = persist_reason;
    record.encoder_count = encoder_count;
    record.prev_angle = angle;
    record.sample_sequence = sample_sequence;
    record.crc = EncoderRecordV2CRC(&record);
    record.commit_marker = 0U;

    if (FRAM_Write((const uint8_t *)&record, target_slot, sizeof(record)) != FRAM_STATUS_OK) {
        s_encoder_last_commit_result = ENCODER_PERSIST_RESULT_FAILED;
        /* 保存失败阶段为写入记录主体；此路径可能处于中断中，禁止直接打印。调试观察项为目标槽、候选计数、单圈角和候选序号。 */
        return false;
    }
    if (FRAM_Read((uint8_t *)&verify, target_slot, sizeof(verify)) != FRAM_STATUS_OK) {
        s_encoder_last_commit_result = ENCODER_PERSIST_RESULT_FAILED;
        /* 保存失败阶段为读回记录主体；此路径可能处于中断中，禁止直接打印。调试观察项为目标槽、候选计数、单圈角和候选序号。 */
        return false;
    }
    if (memcmp((const uint8_t *)&record, (const uint8_t *)&verify, sizeof(record)) != 0) {
        s_encoder_last_commit_result = ENCODER_PERSIST_RESULT_FAILED;
        /* 保存失败阶段为核对记录主体；此路径可能处于中断中，禁止直接打印。调试观察项为目标槽、候选计数、单圈角和候选序号。 */
        return false;
    }
    if (FRAM_Write((const uint8_t *)&marker,
                   target_slot + (uint32_t)offsetof(EncoderPersistRecordV2, commit_marker),
                   sizeof(marker)) != FRAM_STATUS_OK) {
        s_encoder_last_commit_result = ENCODER_PERSIST_RESULT_FAILED;
        /* 保存失败阶段为写入提交标记；此路径可能处于中断中，禁止直接打印。调试观察项为目标槽、候选计数、单圈角和候选序号。 */
        return false;
    }
    if (((!EncoderReadV2Raw(target_slot, &verify)) ? 1 : ((!EncoderRecordV2IsValid(&verify)) ? 1 : 0))) {
        s_encoder_last_commit_result = ENCODER_PERSIST_RESULT_FAILED;
        /* 保存失败阶段为校验提交后记录；此路径可能处于中断中，禁止直接打印。调试观察项为目标槽、候选计数、单圈角和候选序号。 */
        return false;
    }
    if ((verify.generation != record.generation) ||
        (verify.persist_reason != record.persist_reason) ||
        (verify.encoder_count != record.encoder_count) ||
        (verify.prev_angle != record.prev_angle) ||
        (verify.sample_sequence != record.sample_sequence)) {
        s_encoder_last_commit_result = ENCODER_PERSIST_RESULT_FAILED;
        /* 保存失败阶段为核对提交后身份；此路径可能处于中断中，禁止直接打印。调试观察项为目标槽、候选计数、单圈角和候选序号。 */
        return false;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    s_encoder_active_slot = target_slot;
    s_encoder_generation = record.generation;
    g_encoder_saved = encoder_count;
    s_encoder_saved_angle = angle;
    s_encoder_last_commit_result = ENCODER_PERSIST_RESULT_OK;
    if (primask == 0U) {
        __enable_irq();
    }
    return true;
}

/**
 * @brief 以64bit计算当前值与已保存值的绝对差，避免int32减法在边界溢出。
 *
 * @return 返回以64bit计算当前值与已保存值的绝对差，避免int32减法在边界溢出；有符号边界按函数内饱和规则处理。
 */
static int64_t EncoderUnsavedDistance(void)
{
    const int32_t current_count = g_encoder_count;
    const int32_t saved_count = g_encoder_saved;
    int64_t distance = (int64_t)current_count - (int64_t)saved_count;
    return (distance < 0) ? -distance : distance;
}

/**
 * @brief 在短临界区一次性捕获位置与紧急请求序号。
 *
 * 序号用于提交完成时确认本次快照没有误清保存期间新到达的请求。
 *
 * @param encoder_count 用于返回本次快照捕获的编码器累计计数。
 * @param angle 用于返回与编码器累计计数一致的单圈角度原始值。
 * @param sample_sequence 用于返回本次快照对应的编码器样本序号。
 * @param emergency_request_sequence 用于返回捕获时观察到的紧急持久化请求序号。
 * @param emergency_request_active 用于返回捕获时紧急持久化请求是否仍处于活动状态。
 * @param emergency_source 用于返回紧急持久化请求的触发来源。
 */
static void EncoderCaptureSnapshot(int32_t *encoder_count,
                                   uint16_t *angle,
                                   uint32_t *sample_sequence,
                                   uint32_t *emergency_request_sequence,
                                   uint8_t *emergency_request_active,
                                   EncoderEmergencyPersistSource *emergency_source)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    *encoder_count = g_encoder_count;
    *angle = s_encoder_previous_angle;
    *sample_sequence = s_encoder_sample_sequence;
    *emergency_request_sequence = s_encoder_emergency_request_sequence;
    *emergency_request_active = s_encoder_emergency_persist_pending;
    *emergency_source = s_encoder_emergency_source;
    if (primask == 0U) {
        __enable_irq();
    }
}

/**
 * @brief 成功提交后只清除序号仍匹配的紧急请求；随后依据新请求或256计数差重算普通脏标志。
 *
 * @param satisfied_emergency_sequence 紧急状态序列。
 */
static void EncoderRefreshPendingAfterCommit(uint32_t satisfied_emergency_sequence)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    if (((
            (s_encoder_emergency_persist_pending != 0U)) ? ((
            (s_encoder_emergency_request_sequence == satisfied_emergency_sequence)) ? 1 : 0) : 0)) {
        s_encoder_emergency_persist_pending = 0U;
        s_encoder_emergency_source = ENCODER_EMERGENCY_SOURCE_NONE;
    }
    /* 仍优先检查紧急持久化待办，必要时才计算未保存距离。 */
    s_encoder_persist_pending =(
        (((
             (s_encoder_emergency_persist_pending != 0U)) ? 1 : ((
             (EncoderUnsavedDistance() >= ENCODER_PERSIST_THRESHOLD_COUNTS)) ? 1 : 0))) != 0) ? 1U : 0U;
    if (primask == 0U) {
        __enable_irq();
    }
}

/**
 * @brief 记录一次紧急FRAM提交成功快照。
 *
 * @details 调用场景：PendSV完成紧急编码器持久化后。
 * @note 关键约束：只写固定RAM结构并置就绪标志，不打印、不阻塞。
 *
 * @param source 编码器紧急持久化请求来源；用于区分掉电监测、中断请求和其它触发路径，并写入保存回执与诊断快照。
 * @param receipt_committed true 表示紧急保存回执已经持久化，false 表示只完成或失败于数据提交阶段。
 */
static void Encoder_RecordEmergencyPersistenceResult(
    EncoderEmergencyPersistSource source,
    bool receipt_committed)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    s_encoder_emergency_report.encoder_count = g_encoder_saved;
    s_encoder_emergency_report.angle = s_encoder_saved_angle;
    s_encoder_emergency_report.generation = s_encoder_generation;
    s_encoder_emergency_report.active_slot =
        (s_encoder_active_slot == FRAM_ENCODER_A_ADDRESS) ? (uint8_t)'A' : (uint8_t)'B';
    s_encoder_emergency_report.source = source;
    s_encoder_emergency_report.receipt_committed = receipt_committed ? 1U : 0U;
    __DMB();
    s_encoder_emergency_report_ready = 1U;
    if (primask == 0U) {
        __enable_irq();
    }
}

/**
 * @brief 在紧急保存达到上限后结束请求并发布失败结果。
 *
 * @details 调用场景：PendSV 中 A/B 记录或掉电回执连续提交失败。
 * @note 关键约束：真实低压仍保持电机禁止；测试请求必须释放 FRAM 预约。
 *
 * @param satisfied_emergency_sequence 紧急状态序列。
 * @param emergency_source 紧急状态来源。
 */
static void EncoderFinishEmergencyFailure(
    uint32_t satisfied_emergency_sequence,
    EncoderEmergencyPersistSource emergency_source)
{
    uint32_t primask = __get_PRIMASK();
    bool finished = false;

    __disable_irq();
    if (((
            (s_encoder_emergency_persist_pending != 0U)) ? ((
            (s_encoder_emergency_request_sequence == satisfied_emergency_sequence)) ? 1 : 0) : 0)) {
        s_encoder_emergency_persist_pending = 0U;
        s_encoder_emergency_source = ENCODER_EMERGENCY_SOURCE_NONE;
        s_encoder_emergency_attempt_count = 0U;
        s_encoder_last_commit_result = ENCODER_PERSIST_RESULT_FAILED;
        s_encoder_persist_pending =
            (EncoderUnsavedDistance() >= ENCODER_PERSIST_THRESHOLD_COUNTS) ? 1U : 0U;
        finished = true;
    }
    if (primask == 0U) {
        __enable_irq();
    }

    if (finished) {
        Encoder_RecordEmergencyPersistenceResult(emergency_source, false);
        if (emergency_source == ENCODER_EMERGENCY_SOURCE_TEST) {
            FRAM_ReleaseEmergencyReservation();
        }
    }
}

/**
 * @brief 在PendSV中最多处理一份普通或紧急编码器快照。
 *
 * @details 调用场景：每次编码器延后事件处理之后。
 * @note 关键约束：紧急请求先取得FRAM紧急所有权；失败最多跨三次PendSV重试。
 */
void Encoder_ProcessDeferredPersistence(void)
{
    int32_t encoder_count;
    uint16_t angle;
    uint32_t sample_sequence;
    uint32_t emergency_request_sequence;
    uint8_t emergency_request_active;
    EncoderEmergencyPersistSource emergency_source;
    bool commit_success;
    bool receipt_committed = false;
    bool emergency_receipt_invalidated = true;
    uint32_t now_tick;

    if ((((s_encoder_persist_pending == 0U)) ? 1 : (((s_encoder_position_valid == 0U)) ? 1 : 0))) {
        return;
    }

    EncoderCaptureSnapshot(&encoder_count,
                           &angle,
                           &sample_sequence,
                           &emergency_request_sequence,
                           &emergency_request_active,
                           &emergency_source);
    now_tick = HAL_GetTick();
    if (((
            (emergency_request_active == 0U)) ? ((((
            (((
                 AS5145_HasDeferredWork()) ? 1 : ((((
                 (((
                      (s_encoder_normal_persist_retry_tick != 0U)) ? ((
                      (EncoderTickIsBefore(now_tick, s_encoder_normal_persist_retry_tick))) ? 1 : 0) : 0))) != 0)) ? 1 : 0)))) != 0)) ? 1 : 0) : 0)) {
        return;
    }
    if (emergency_request_active != 0U) {
        /*
         * 紧急所有者可以越过普通写禁止和预约门禁；先作废旧回执，再写本次V2快照。
         */
        FRAM_EnterEmergencyOwner();
        emergency_receipt_invalidated = EncoderInvalidatePowerSaveReceipt();
        if (!emergency_receipt_invalidated) {
            s_encoder_last_commit_result = ENCODER_PERSIST_RESULT_FAILED;
        }
    }
    commit_success = (
        ((
            emergency_receipt_invalidated) ? ((
            EncoderPersistSnapshot(
                encoder_count,
                angle,
                sample_sequence,
                (emergency_request_active != 0U) ?
                    ENCODER_PERSIST_REASON_EMERGENCY :
                    ENCODER_PERSIST_REASON_NORMAL)) ? 1 : 0) : 0)) != 0;
    if (commit_success && (emergency_request_active != 0U)) {
        receipt_committed =
            EncoderWritePowerSaveReceipt(emergency_source,
                                         s_encoder_generation,
                                         g_encoder_saved);
    }
    if (emergency_request_active != 0U) {
        FRAM_ExitEmergencyOwner();
    }

    /*
     * 普通保存只要求V2记录成功；紧急保存必须再有独立回执成功，才允许结束请求。
     */
    if (commit_success &&
        ((emergency_request_active == 0U) || receipt_committed)) {
        s_encoder_normal_persist_retry_tick = 0U;
        s_encoder_position_valid = 1U;
        EncoderRefreshPendingAfterCommit(emergency_request_sequence);
        if (emergency_request_active != 0U) {
            s_encoder_emergency_attempt_count = 0U;
            Encoder_RecordEmergencyPersistenceResult(emergency_source, true);
            if (((
                    (emergency_source == ENCODER_EMERGENCY_SOURCE_TEST)) ? ((
                    (!Encoder_HasEmergencyPersistencePending())) ? 1 : 0) : 0)) {
                FRAM_ReleaseEmergencyReservation();
            }
        }
    } else if (emergency_request_active != 0U) {
        if (s_encoder_emergency_attempt_count < (uint8_t)UINT8_MAX) {
            s_encoder_emergency_attempt_count += 1U;
        }
        s_encoder_last_commit_result = ENCODER_PERSIST_RESULT_FAILED;
        if (s_encoder_emergency_attempt_count >=
            ENCODER_EMERGENCY_TOTAL_ATTEMPTS) {
            EncoderFinishEmergencyFailure(emergency_request_sequence,
                                          emergency_source);
        }
    } else {
        /* 保留待保存标志，退避结束后由后续PendSV提交最新位置快照。 */
        s_encoder_normal_persist_retry_tick =
            now_tick + ENCODER_NORMAL_PERSIST_RETRY_MS;
    }
}

/**
 * @brief 锁存一次掉电紧急保存请求。
 *
 * @details 调用场景：24V模拟看门狗中断。
 * @note 关键约束：只置RAM标志，不访问FRAM、不打印、不阻塞。
 *
 * @param source 编码器紧急持久化请求来源；用于区分掉电监测、中断请求和其它触发路径，并写入保存回执与诊断快照。
 */
void Encoder_RequestEmergencyPersistenceFromISR(EncoderEmergencyPersistSource source)
{
    if ((source != ENCODER_EMERGENCY_SOURCE_ADC) &&
        (source != ENCODER_EMERGENCY_SOURCE_TEST)) {
        return;
    }
    s_encoder_emergency_request_sequence += 1U;
    if ((s_encoder_emergency_persist_pending == 0U) ||
        (source == ENCODER_EMERGENCY_SOURCE_ADC)) {
        s_encoder_emergency_attempt_count = 0U;
    }
    if ((s_encoder_emergency_source != ENCODER_EMERGENCY_SOURCE_ADC) ||
        (source == ENCODER_EMERGENCY_SOURCE_ADC)) {
        s_encoder_emergency_source = source;
    }
    s_encoder_emergency_persist_pending = 1U;
    s_encoder_persist_pending = 1U;
}

/**
 * @brief 判断是否仍有待处理的编码器紧急保存请求。
 *
 * @return true 表示仍有待处理的编码器紧急保存请求；false 表示已不再有待处理的编码器紧急保存请求。
 */
bool Encoder_HasEmergencyPersistencePending(void)
{
    return s_encoder_emergency_persist_pending != 0U;
}

/*
 * 函数用途：一次绑定真实采样时钟，禁止在采样或初始化后补造时间来源。
 * 调用场景：应用线程在Initialize_Encoder前调用。
 * 关键约束：只发布回调及context，不调用回调；未绑定时普通流程仍可运行。
 */
uint8_t Encoder_BindSampleClock(EncoderSampleClockFn clock_fn, void *context)
{
    uint32_t primask;
    uint8_t bound = 0U;

    if ((clock_fn == NULL) || (__get_IPSR() != 0U)) {
        return 0U;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    if ((((s_encoder_sample_clock == NULL)) ? (((s_encoder_sample_source_started == 0U)) ? 1 : 0) : 0)) {
        s_encoder_sample_clock_context = context;
        s_encoder_sample_clock = clock_fn;
        bound = 1U;
    }
    __set_PRIMASK(primask);
    return bound;
}

/*
 * 函数用途：在真实样本被接受的同一调用栈保存一次时钟和对应计数。
 * 调用场景：PendSV已提交原计数、真实序号及sample_tick后立即调用。
 * 关键约束：每个接受边沿最多调用一次时钟；失败只撤销附加安全快照，
 *           不修改普通样本结果；接受时刻不冒充AS5145原始采集tick。
 */
static void EncoderPublishPositionSample(void)
{
    static uint8_t s_encoder_sample_clock_seen = 0U;

    static uint64_t s_encoder_last_sample_clock_ms = 0U;

    const int32_t encoder_count = g_encoder_count;
    const uint32_t sequence = s_encoder_sample_sequence;
    const uint32_t accepted_tick = s_encoder_last_accepted_tick;
    uint64_t capture_at_ms = 0U;
    uint32_t primask;

    if (s_encoder_sample_clock == NULL) { return; }
    if (s_encoder_sample_clock(s_encoder_sample_clock_context, &capture_at_ms) != 1U) {
        return;
    }
    if ((s_encoder_sample_clock_seen != 0U) &&
        (capture_at_ms < s_encoder_last_sample_clock_ms)) {
        return;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    if (((
            (g_encoder_count == encoder_count)) ? ((((
            ((
                (s_encoder_sample_sequence == sequence)) ? ((
                (s_encoder_last_accepted_tick == accepted_tick)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) {
        s_encoder_position_sample.encoder_count = encoder_count;
        s_encoder_position_sample.sample_sequence = sequence;
        s_encoder_position_sample.capture_at_ms = capture_at_ms;
        s_encoder_position_sample.accepted_tick = accepted_tick;
        s_encoder_last_sample_clock_ms = capture_at_ms;
        s_encoder_sample_clock_seen = 1U;
        s_encoder_position_sample_valid = 1U;
    }
    __set_PRIMASK(primask);
}

/*
 * 函数用途：复制与当前计数和真实序号仍一致的已接受样本。
 * 调用场景：线程或中断中的短RAM读取，不调用时钟和外设。
 * 关键约束：调用者后续仍须核验年龄、坐标和会话；手工位置修正、
 *           拒收、失步同步或时钟失败后不沿用旧快照，失败输出清零。
 */
uint8_t Encoder_ReadPositionSample(EncoderPositionSample *out_sample)
{
    EncoderPositionSample sample = {0};
    uint32_t primask;
    uint8_t valid = 0U;

    if (out_sample == NULL) {
        return 0U;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    if (((((
            ((((
                (((s_encoder_position_sample_valid != 0U)) ? (((s_encoder_position_valid != 0U)) ? 1 : 0) : 0)) != 0)) ? ((((
                ((
                    (s_encoder_angle_synchronized != 0U)) ? ((
                    (s_encoder_runtime_resynchronizing == 0U)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? ((((
            ((((
                (((s_encoder_boot_change_latched == 0U)) ? (((!AS5145_IsFaultLatched())) ? 1 : 0) : 0)) != 0)) ? ((((
                ((
                    (s_encoder_position_sample.encoder_count == g_encoder_count)) ? ((((
                    ((
                        (s_encoder_position_sample.sample_sequence == s_encoder_sample_sequence)) ? ((
                        (s_encoder_position_sample.accepted_tick == s_encoder_last_accepted_tick)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) {
        sample = s_encoder_position_sample;
        valid = 1U;
    }
    __set_PRIMASK(primask);
    (void)memset(out_sample, 0, sizeof(*out_sample));
    if (valid != 0U) {
        *out_sample = sample;
    }
    return valid;
}

/**
 * @brief 取得编码器运行值、持久化值和活动槽的一致快照。
 *
 * @details 调用场景：线程态处理ENC?命令。
 * @note 关键约束：只短暂关中断复制RAM状态，不读取FRAM。
 *
 * @param snapshot 编码器调试快照输出对象；写入最近原始帧、解析结果、持久化请求与回执、掉电处理和错误统计等诊断字段。
 * @return true 表示输出指针有效，编码器运行值、持久化值和活动槽已在临界区内复制为一致快照；false 表示输出指针为空。
 */
bool Encoder_GetDebugSnapshot(EncoderDebugSnapshot *snapshot)
{
    int64_t unsaved;
    int32_t raw_delta;
    uint32_t primask;

    if (snapshot == NULL) {
        return false;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    snapshot->encoder_count = g_encoder_count;
    snapshot->saved_count = g_encoder_saved;
    snapshot->current_angle = s_encoder_previous_angle;
    snapshot->saved_angle = s_encoder_saved_angle;
    snapshot->generation = s_encoder_generation;
    snapshot->active_slot =
        (s_encoder_active_slot == FRAM_ENCODER_A_ADDRESS) ? (uint8_t)'A' : (uint8_t)'B';
    snapshot->position_valid = s_encoder_position_valid;
    snapshot->persistence_pending = s_encoder_persist_pending;
    snapshot->emergency_persistence_pending = s_encoder_emergency_persist_pending;
    snapshot->fault_latched = AS5145_IsFaultLatched() ? 1U : 0U;
    snapshot->last_commit_result = s_encoder_last_commit_result;
    snapshot->boot_power_loss_result = s_encoder_boot_power_loss_result;
    snapshot->last_candidate_delta = s_encoder_last_candidate_delta;
    snapshot->last_candidate_limit = s_encoder_last_candidate_limit;
    snapshot->last_candidate_dt_ms = s_encoder_last_candidate_dt_ms;
    snapshot->rejected_sample_count = s_encoder_rejected_sample_count;
    snapshot->direction_mismatch_count = s_encoder_direction_mismatch_count;
    snapshot->last_reject_reason = s_encoder_last_reject_reason;
    snapshot->boot_stable_count = s_encoder_boot_stable_count;
    snapshot->angle_synchronized = s_encoder_angle_synchronized;
    snapshot->runtime_resynchronizing = s_encoder_runtime_resynchronizing;
    if (primask == 0U) {
        __enable_irq();
    }

    unsaved = (int64_t)snapshot->encoder_count - (int64_t)snapshot->saved_count;
    if (unsaved > INT32_MAX) {
        snapshot->unsaved_count = INT32_MAX;
    } else if (unsaved < INT32_MIN) {
        snapshot->unsaved_count = INT32_MIN;
    } else {
        snapshot->unsaved_count = (int32_t)unsaved;
    }

    const uint16_t half_angle = MAX_ANGLE / 2U;
    raw_delta = (int32_t)snapshot->current_angle - (int32_t)snapshot->saved_angle;
    if (raw_delta > (int32_t)half_angle) {
        raw_delta -= (int32_t)MAX_ANGLE;
    } else if (raw_delta < -(int32_t)half_angle) {
        raw_delta += (int32_t)MAX_ANGLE;
    } else {
        /* 差值已在单圈最短路径范围内。 */
    }
    snapshot->raw_delta = raw_delta;
    return true;
}

/**
 * @brief 消费一份紧急持久化成功快照。
 *
 * @details 调用场景：主循环输出POWER_SAVE结果。
 * @note 关键约束：PendSV只发布固定快照，消费方清除一次性就绪标志。
 *
 * @param report 用于接收本次诊断或测量结果的报告对象。
 * @return true 表示存在一份尚未消费的紧急持久化成功报告，已复制给调用方并清除待报告标志；false 表示输出指针为空或当前没有待消费报告。
 */
bool Encoder_TakeEmergencyPersistenceReport(EncoderEmergencyPersistenceReport *report)
{
    uint32_t primask;

    if (report == NULL) {
        return false;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    if (s_encoder_emergency_report_ready == 0U) {
        if (primask == 0U) {
            __enable_irq();
        }
        return false;
    }
    *report = s_encoder_emergency_report;
    s_encoder_emergency_report_ready = 0U;
    if (primask == 0U) {
        __enable_irq();
    }
    return true;
}

/**
 * @brief 在线程态同步提交当前编码器快照，单次最多尝试三次。
 *
 * @details 调用场景：停稳、回零、人工修正及受控断电前。
 * @note 关键约束：紧急请求存在时必须同时提交独立回执；失败不推进已保存基线。
 *
 * @return NO_ERROR 表示在线程态三次尝试内取得可信编码器快照并完成持久化；编码器尚未就绪或全部尝试失败时返回 ENCODER_POWERON_FAIL。
 */
uint32_t Encoder_SaveCurrentPosition(void)
{
    int32_t encoder_count;
    uint16_t angle;
    uint32_t sample_sequence;
    uint32_t emergency_request_sequence;
    uint8_t emergency_request_active;
    EncoderEmergencyPersistSource emergency_source;
    uint32_t attempt;
    bool commit_success = false;
    bool receipt_committed = false;
    bool emergency_receipt_invalidated = true;

    if (s_encoder_position_valid == 0U) {
        /* 异常分析打印：原保护及收尾后只在线程输出，不改变原返回。 */
        const uint32_t context_ipsr = __get_IPSR();
        const uint32_t context_primask = __get_PRIMASK();
        const uint32_t context_basepri = __get_BASEPRI();
        const uint32_t context_faultmask = __get_FAULTMASK();
        if ((context_ipsr | context_primask | context_basepri | context_faultmask) == 0U) {
            const int32_t current_count = g_encoder_count;
            const int32_t saved_count = g_encoder_saved;
            /* 本文件提示输出仅供观察，不参与动作或故障判断。 */ (void)printf("编码器保存拒绝：阶段=位置可信性检查，返回=0x%08lX，当前计数=%ld，已保存计数=%ld\r\n",
                (uint32_t)ENCODER_POWERON_FAIL, current_count, saved_count);
        }
        /* 异常分析打印结束。 */
        return (uint32_t)ENCODER_POWERON_FAIL;
    }

    EncoderCaptureSnapshot(&encoder_count,
                           &angle,
                           &sample_sequence,
                           &emergency_request_sequence,
                           &emergency_request_active,
                           &emergency_source);
    if (emergency_request_active != 0U) {
        /*
         * 紧急所有者可以越过普通写禁止和预约门禁；先作废旧回执，再写本次V2快照。
         */
        FRAM_EnterEmergencyOwner();
        emergency_receipt_invalidated = EncoderInvalidatePowerSaveReceipt();
        if (!emergency_receipt_invalidated) {
            s_encoder_last_commit_result = ENCODER_PERSIST_RESULT_FAILED;
        }
    }
    for (attempt = 0U;
         emergency_receipt_invalidated &&
         (attempt < ENCODER_PERSIST_RETRY_LIMIT);
         attempt++) {
        if (EncoderPersistSnapshot(
                encoder_count,
                angle,
                sample_sequence,
                (emergency_request_active != 0U) ?
                    ENCODER_PERSIST_REASON_EMERGENCY :
                    ENCODER_PERSIST_REASON_NORMAL)) {
            commit_success = true;
            break;
        }
    }
    if (commit_success && (emergency_request_active != 0U)) {
        receipt_committed =
            EncoderWritePowerSaveReceipt(emergency_source,
                                         s_encoder_generation,
                                         g_encoder_saved);
    }
    if (emergency_request_active != 0U) {
        FRAM_ExitEmergencyOwner();
    }

    /*
     * 普通保存只要求V2记录成功；紧急保存必须再有独立回执成功，才允许结束请求。
     */
    if (commit_success &&
        ((emergency_request_active == 0U) || receipt_committed)) {
        s_encoder_position_valid = 1U;
        EncoderRefreshPendingAfterCommit(emergency_request_sequence);
        if (emergency_request_active != 0U) {
            s_encoder_emergency_attempt_count = 0U;
            Encoder_RecordEmergencyPersistenceResult(emergency_source, true);
            if (((
                    (emergency_source == ENCODER_EMERGENCY_SOURCE_TEST)) ? ((
                    (!Encoder_HasEmergencyPersistencePending())) ? 1 : 0) : 0)) {
                FRAM_ReleaseEmergencyReservation();
            }
        }
        return (uint32_t)NO_ERROR;
    }

    s_encoder_persist_pending = 1U;
    /* 异常分析打印：原保护及收尾后只在线程输出，不改变原返回。 */
    if ((__get_IPSR() | __get_PRIMASK() | __get_BASEPRI() | __get_FAULTMASK()) == 0U) {
        (void)printf("编码器保存退出分析：返回=0x%08lX，已执行尝试=%lu，记录验证=%u，紧急请求=%u，旧回执失效=%u，新回执验证=%u，候选计数=%ld，单圈角=%u，序号=%lu，仍待保存=%u\r\n",
            (uint32_t)ENCODER_POWERON_FAIL, (uint32_t)attempt, (commit_success ? 1U : 0U),
            (uint_fast32_t)emergency_request_active, (emergency_receipt_invalidated ? 1U : 0U),
            0U, (int32_t)encoder_count, (uint_fast32_t)angle,
            (uint32_t)sample_sequence, (uint_fast32_t)s_encoder_persist_pending);
    }
    /* 异常分析打印结束。 */
    return (uint32_t)ENCODER_POWERON_FAIL;
}

/**
 * @brief 仅在位置恢复有效且 AS5145 已取得有效样本时报告编码器就绪。
 *
 * @note 关键约束：在中断或回调上下文中只更新必要状态，避免阻塞和高耗时操作。
 *
 * @return true 表示编码器位置恢复有效且单圈角已完成连续稳定同步；false 表示持久位置尚未建立，或角度同步尚未完成。
 */
bool Encoder_IsReady(void)
{
    return  (((
               (s_encoder_position_valid != 0U)) ? ((((
               (((s_encoder_angle_synchronized != 0U)) ? (((!AS5145_IsFaultLatched())) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0;
}

/**
 * @brief 位置恢复有效时等待 AS5145 首个有效样本；位置无效立即返回 ENCODER_POWERON_FAIL。
 *
 * @param timeout_ms 允许等待的最长时间，单位 ms。
 * @return NO_ERROR 表示已取得首个有效 AS5145 样本；位置恢复无效返回 ENCODER_POWERON_FAIL，等待失败透传 AS5145 错误。
 */
static uint32_t Encoder_WaitReady(uint32_t timeout_ms)
{
    if (s_encoder_position_valid == 0U) {
        return (uint32_t)ENCODER_POWERON_FAIL;
    }
    return Encoder_WaitAngleSynchronized(timeout_ms);
}

/**
 * @brief 在线程态有限等待角度重新同步，等待期间的具体故障优先于通用首帧超时。
 */
uint32_t Encoder_WaitAngleSynchronized(uint32_t timeout_ms)
{
    uint32_t start_tick = HAL_GetTick();
    uint32_t error_code;

    while ((HAL_GetTick() - start_tick) < timeout_ms) {
        /* 同一时刻既有同步标志又有锁存故障时，必须优先保留具体故障码。 */
        if (AS5145_IsFaultLatched()) {
            error_code = AS5145_GetLatchedError();
            return (error_code != (uint32_t)NO_ERROR) ? error_code : (uint32_t)ENCODER_FIRST_SAMPLE_TIMEOUT;
        }
        if (s_encoder_angle_synchronized != 0U) {
            return (uint32_t)NO_ERROR;
        }
        HAL_Delay(5U);
    }
    if (AS5145_IsFaultLatched()) {
        error_code = AS5145_GetLatchedError();
        return (error_code != (uint32_t)NO_ERROR) ? error_code : (uint32_t)ENCODER_FIRST_SAMPLE_TIMEOUT;
    }
    if (s_encoder_angle_synchronized != 0U) {
        return (uint32_t)NO_ERROR;
    }
    error_code = AS5145_GetLatchedError();
    /* 异常分析打印：原保护及收尾后只在线程输出，不改变原返回。 */
    const uint32_t context_ipsr = __get_IPSR();
    const uint32_t context_primask = __get_PRIMASK();
    const uint32_t context_basepri = __get_BASEPRI();
    const uint32_t context_faultmask = __get_FAULTMASK();
    if ((context_ipsr | context_primask | context_basepri | context_faultmask) == 0U) {
        const uint8_t angle_synchronized = s_encoder_angle_synchronized;
        const uint8_t boot_stable_count = s_encoder_boot_stable_count;
        const uint8_t runtime_resynchronizing = s_encoder_runtime_resynchronizing;
        const int16_t last_candidate_delta = s_encoder_last_candidate_delta;
        const uint16_t last_candidate_limit = s_encoder_last_candidate_limit;
        const uint32_t last_candidate_dt_ms = s_encoder_last_candidate_dt_ms;
        (void)printf("编码器同步等待退出：阶段=等待窗口结束，返回=0x%08lX，预算=%lums，已同步=%u，启动稳定帧=%u，运行重同步=%u，最近候选增量=%d，允许增量=%u，采样间隔=%lums\r\n",
            (uint32_t)((error_code != (uint32_t)NO_ERROR) ? error_code : (uint32_t)ENCODER_FIRST_SAMPLE_TIMEOUT),
            (uint32_t)timeout_ms, (uint_fast32_t)angle_synchronized,
            (uint_fast32_t)boot_stable_count, (uint_fast32_t)runtime_resynchronizing,
            (int_fast32_t)last_candidate_delta, (uint_fast32_t)last_candidate_limit,
            last_candidate_dt_ms);
    }
    /* 异常分析打印结束。 */
    return (error_code != (uint32_t)NO_ERROR) ? error_code : (uint32_t)ENCODER_FIRST_SAMPLE_TIMEOUT;
}

/**
 * @brief 判断 AS5145 是否已完成可用于回零的单圈角同步。
 *
 * @return true 表示单圈角已稳定同步；false 表示稳定确认尚未完成。
 */
bool Encoder_CanStartHoming(void)
{
    return  ((((s_encoder_angle_synchronized != 0U)) ? (((!AS5145_IsFaultLatched())) ? 1 : 0) : 0)) != 0;
}

/**
 * @brief 判断当前累计位置是否来自有效的持久化恢复。
 *
 * @return true 表示编码器累计位置有效标志已置位，当前位置来自可信的持久化恢复；false 表示尚未恢复出可信累计位置，调用方不得把当前位置作为已建立基准。
 */
bool Encoder_HasTrustedPosition(void)
{
    return s_encoder_position_valid != 0U;
}

/**
 * @brief 判断本次启动是否检测到上次掉电保存失败。
 *
 * @return true 表示启动检查已置位掉电保存失败标志，上次紧急位置保存未成功；false 表示本次启动未检测到该失败标志。
 */
bool Encoder_DidBootDetectPowerLossSaveFailure(void)
{
    return s_encoder_boot_power_loss_save_failed != 0U;
}

/**
 * @brief 在同一临界区准备编码器重同步并清除 AS5145 的流程级锁存故障。
 */
void Encoder_BeginNewProcess(void)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    if (AS5145_IsFaultLatched()) {
        /* 冷启动尚未成功时仍执行上电位置核对；运行故障恢复只重建角度和时间基准。 */
        s_encoder_runtime_resynchronizing =
            (s_encoder_cold_sync_completed != 0U) ? 1U : 0U;
        s_encoder_angle_synchronized = 0U;
        s_encoder_boot_stable_count = 0U;
        s_encoder_boot_candidate_angle = 0U;
        s_encoder_last_accepted_tick = 0U;
    }
    if (((
            (g_measurement.device_status.current_command == CMD_BACK_ZERO)) ? 1 : ((
            (g_measurement.device_status.current_command == CMD_CALIBRATE_ZERO)) ? 1 : 0))) {
        /* 上电位置跳变后只允许正式回零流程解除累计位置禁用。 */
        s_encoder_boot_change_latched = 0U;
    }
    AS5145_ClearLatchedFaultForNewProcess();
    __set_PRIMASK(primask);
}

/**
 * @brief 显式识别编码器运行期故障，避免依赖不连续枚举值的数值范围。
 */
bool Encoder_IsRuntimeFaultCode(uint32_t error_code)
{
    bool qac_switch_result;

    switch (error_code) {
    /* 与无符号控制值保持原有数值匹配。 */ case (uint32_t)ENCODER_TIMEOUT:
    case (uint32_t)ENCODER_PARITY_ERROR:
    case (uint32_t)ENCODER_LOST_STEP:
    case (uint32_t)ENCODER_POWERON_FAIL:
    case (uint32_t)ENCODER_POWERON_CHANGE:
    case (uint32_t)ENCODER_CORDIC_OVERFLOW:
    case (uint32_t)ENCODER_LINEARITY_WARNING:
    case (uint32_t)ENCODER_OCF_INCOMPLETE:
    case (uint32_t)ENCODER_FIRST_SAMPLE_TIMEOUT:
    case (uint32_t)ENCODER_POSITION_JUMP:
        qac_switch_result = true;
        break;
    default:
        qac_switch_result = false;
        break;
    }
    return qac_switch_result;
}

/**
 * @brief 判断 AS5145 是否仍有锁存故障。
 *
 * @return true 表示 AS5145 仍有锁存故障；false 表示 AS5145 已不再有锁存故障。
 */
bool Encoder_HasLatchedFault(void)
{
    return AS5145_IsFaultLatched();
}

/**
 * @brief 上电时把独立回执、当前V2活动记录和MCU复位原因交叉校验。
 *
 * @details 调用场景：A/B位置恢复完成后、启动编码器定时采集之前。
 * @note 关键约束：只有BOR/POR下真实ADC回执异常才置23-6；软件测试或软件复位只记录诊断。
 */
static void EncoderConsumePowerSaveReceipt(void)
{
    EncoderPowerSaveReceipt receipt;
    uint32_t reset_flags = RCC->CSR;
    bool receipt_read;
    bool receipt_valid;
    bool position_matches;
    bool power_reset;
    bool adc_receipt;
    bool test_receipt;
    bool incomplete_receipt;
    const char active_slot =
        (s_encoder_active_slot == FRAM_ENCODER_A_ADDRESS) ? 'A' : 'B';

    receipt_read =
        FRAM_Read((uint8_t *)&receipt,
                  FRAM_POWER_SAVE_RECEIPT_ADDRESS,
                  sizeof(receipt)) == FRAM_STATUS_OK;
    if (receipt_read) {
        receipt_valid = EncoderPowerSaveReceiptIsValid(&receipt);
    } else {
        receipt_valid = false;
    }
    position_matches = (
        ((((
            ((receipt_valid) ? (((s_encoder_position_valid != 0U)) ? 1 : 0) : 0)) != 0)) ? ((((
            ((
                (receipt.encoder_generation == s_encoder_generation)) ? ((
                (receipt.encoder_count == g_encoder_saved)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0;
    power_reset =
        (reset_flags & (RCC_CSR_BORRSTF | RCC_CSR_PORRSTF)) != 0U;
    adc_receipt =
        receipt_valid &&
        (receipt.source == (uint32_t)ENCODER_EMERGENCY_SOURCE_ADC);
    test_receipt =
        receipt_valid &&
        (receipt.source == (uint32_t)ENCODER_EMERGENCY_SOURCE_TEST);
    incomplete_receipt =
        receipt_read &&
        (receipt.magic == POWER_SAVE_RECEIPT_MAGIC) &&
        (!receipt_valid);

    s_encoder_boot_power_loss_result = ENCODER_POWER_LOSS_RESULT_NO_RECORD;
    s_encoder_boot_power_loss_save_failed = 0U;
    /*
     * 真实低压成功必须同时具备四项证据：BOR/POR、ADC来源、有效提交回执、
     * 回执代次/计数与当前选中的A/B记录一致，缺一项都不能宣布成功。
     */
    if (power_reset && adc_receipt && position_matches) {
        s_encoder_boot_power_loss_result = ENCODER_POWER_LOSS_RESULT_SUCCESS;
        (void)printf("[编码器][上电][掉电存储] 结果=成功，依据=真实低压回执和掉电复位一致，累计编码=%ld，存储代次=%lu，活动槽=%c，复位标志=0x%08lX\r\n",
               (int32_t)g_encoder_saved,
               (uint32_t)s_encoder_generation,
               active_slot,
               (uint32_t)reset_flags);
    } else if (power_reset && adc_receipt) {
        s_encoder_boot_power_loss_result = ENCODER_POWER_LOSS_RESULT_INCOMPLETE;
        s_encoder_boot_power_loss_save_failed = 1U;
        (void)printf("[编码器][上电][掉电存储] 结果=失败，原因=真实低压回执与当前A/B记录不一致，回执代次=%lu，当前代次=%lu，复位标志=0x%08lX\r\n",
               (uint32_t)receipt.encoder_generation,
               (uint32_t)s_encoder_generation,
               (uint32_t)reset_flags);
    } else if (test_receipt) {
        /* PWRTEST只验证存储链，不能伪造成现场24V低压，也不能触发23-6。 */
        (void)printf("[编码器][上电][掉电存储] 结果=未确认，原因=检测到软件测试回执，不作为真实掉电结果，累计编码=%ld，存储代次=%lu，活动槽=%c\r\n",
               (int32_t)g_encoder_saved,
               (uint32_t)s_encoder_generation,
               active_slot);
    } else if (power_reset && incomplete_receipt) {
        s_encoder_boot_power_loss_result = ENCODER_POWER_LOSS_RESULT_INCOMPLETE;
        s_encoder_boot_power_loss_save_failed = 1U;
        (void)printf("[编码器][上电][掉电存储] 结果=失败，原因=掉电复位且回执未完整提交或校验失败，当前代次=%lu，复位标志=0x%08lX\r\n",
               (uint32_t)s_encoder_generation,
               (uint32_t)reset_flags);
    } else if (adc_receipt) { /* power_reset 与 adc_receipt 同时成立的情况已由前支处理。 */
        /*
         * 看门狗、软件或调试复位不证明供电曾中断；保留诊断但不报告掉电保存失败。
         */
        (void)printf("[编码器][上电][掉电存储] 结果=未确认，原因=真实低压回执存在但复位原因不是掉电或上电，存储代次=%lu，复位标志=0x%08lX\r\n",
               (uint32_t)s_encoder_generation,
               (uint32_t)reset_flags);
    } else if (receipt_read && (receipt.magic == POWER_SAVE_RECEIPT_MAGIC)) {
        (void)printf("[编码器][上电][掉电存储] 结果=未确认，原因=存在不完整回执但本次不是掉电复位，当前代次=%lu，复位标志=0x%08lX\r\n",
               (uint32_t)s_encoder_generation,
               (uint32_t)reset_flags);
    } else {
        (void)printf("[编码器][上电][掉电存储] 结果=无可判定回执，当前代次=%lu，复位标志=0x%08lX\r\n",
               (uint32_t)s_encoder_generation,
               (uint32_t)reset_flags);
    }

    if (receipt_read && (receipt.magic == POWER_SAVE_RECEIPT_MAGIC)) {
        if (!EncoderInvalidatePowerSaveReceipt()) {
            (void)printf("[编码器][上电][掉电存储] 回执消费标记清除失败，下次上电仍会重新校验\r\n");
        }
    }
    CubeRegister_SetBits32(&(RCC->CSR), RCC_CSR_RMVF);
}

/**
 * @brief 按V2、V1优先级恢复编码器位置并启动采集。
 *
 * @details 调用场景：CPU2业务初始化。
 * @note 关键约束：V2单槽有效允许降级运行并修复；所有格式都无效时禁止把零值当可信位置。
 *
 * @return 返回编码器初始化结果码；NO_ERROR 表示位置已从有效记录恢复并启动采集，其他值表示记录或硬件异常。
 */
uint32_t Initialize_Encoder(void)
{
    EncoderPersistRecordV2 record_a_v2;
    EncoderPersistRecordV2 record_b_v2;
    EncoderPersistRecordV1 record_a_v1;
    EncoderPersistRecordV1 record_b_v1;
    bool raw_a_v2;
    bool raw_b_v2;
    bool valid_a_v2;
    bool valid_b_v2;
    bool valid_a_v1;
    bool valid_b_v1;
    bool repair_required = false;
    bool migration_required = false;
    uint32_t init_error = (uint32_t)NO_ERROR;
    HAL_StatusTypeDef start_status;
    uint32_t ready_result;

    /* 初始化后不再绑定时钟，也不能继承初始化前的安全快照。 */
    s_encoder_sample_source_started = 1U;
    s_encoder_position_sample_valid = 0U;
    s_encoder_last_commit_result = ENCODER_PERSIST_RESULT_NONE;
    s_encoder_boot_power_loss_result = ENCODER_POWER_LOSS_RESULT_NO_RECORD;
    s_encoder_boot_power_loss_save_failed = 0U;
    s_encoder_emergency_report_ready = 0U;
    s_encoder_emergency_source = ENCODER_EMERGENCY_SOURCE_NONE;
    s_encoder_normal_persist_retry_tick = 0U;
    s_encoder_angle_synchronized = 0U;
    s_encoder_boot_stable_count = 0U;
    s_encoder_boot_change_latched = 0U;
    s_encoder_runtime_resynchronizing = 0U;
    s_encoder_cold_sync_completed = 0U;
    s_encoder_boot_candidate_angle = 0U;
    s_encoder_last_accepted_tick = 0U;
    s_encoder_last_candidate_delta = 0;
    s_encoder_last_candidate_limit = 0U;
    s_encoder_last_candidate_dt_ms = 0U;
    s_encoder_rejected_sample_count = 0U;
    s_encoder_direction_mismatch_count = 0U;
    s_encoder_last_reject_reason = (uint8_t)ENCODER_REJECT_NONE;

    raw_a_v2 = EncoderReadV2Raw(FRAM_ENCODER_A_ADDRESS, &record_a_v2);
    raw_b_v2 = EncoderReadV2Raw(FRAM_ENCODER_B_ADDRESS, &record_b_v2);
    if (raw_a_v2) {
        valid_a_v2 = EncoderRecordV2IsValid(&record_a_v2);
    } else {
        valid_a_v2 = false;
    }
    if (raw_b_v2) {
        valid_b_v2 = EncoderRecordV2IsValid(&record_b_v2);
    } else {
        valid_b_v2 = false;
    }

    if (valid_a_v2 || valid_b_v2) {
        /*
         * 当前格式优先：双槽有效选较新代次，单槽有效继续运行并安排冗余修复。
         */
        const EncoderPersistRecordV2 *selected;

        if (valid_a_v2 && valid_b_v2) {
            if (EncoderGenerationIsNewer(record_b_v2.generation, record_a_v2.generation)) {
                selected = &record_b_v2;
                s_encoder_active_slot = FRAM_ENCODER_B_ADDRESS;
            } else {
                selected = &record_a_v2;
                s_encoder_active_slot = FRAM_ENCODER_A_ADDRESS;
            }
        } else if (valid_a_v2) {
            selected = &record_a_v2;
            s_encoder_active_slot = FRAM_ENCODER_A_ADDRESS;
            repair_required = true;
        } else {
            selected = &record_b_v2;
            s_encoder_active_slot = FRAM_ENCODER_B_ADDRESS;
            repair_required = true;
        }

        g_encoder_count = selected->encoder_count;
        s_encoder_previous_angle = (uint16_t)selected->prev_angle;
        s_encoder_sample_sequence = selected->sample_sequence;
        s_encoder_generation = selected->generation;
        s_encoder_position_valid = 1U;
        g_encoder_saved = g_encoder_count;
        s_encoder_saved_angle = s_encoder_previous_angle;
    } else {
        valid_a_v1 = EncoderReadV1(FRAM_ENCODER_A_ADDRESS, &record_a_v1);
        valid_b_v1 = EncoderReadV1(FRAM_ENCODER_B_ADDRESS, &record_b_v1);

        if (valid_a_v1 || valid_b_v1) {
            /* V1没有代次，只作兼容来源；恢复后立即迁移到V2。 */
            const EncoderPersistRecordV1 *selected_v1;

            if (valid_a_v1) {
                selected_v1 = &record_a_v1;
                s_encoder_active_slot = FRAM_ENCODER_A_ADDRESS;
            } else {
                selected_v1 = &record_b_v1;
                s_encoder_active_slot = FRAM_ENCODER_B_ADDRESS;
            }

            g_encoder_count = selected_v1->encoder_count;
            s_encoder_previous_angle = (uint16_t)selected_v1->prev_angle;
            s_encoder_sample_sequence = 0U;
            s_encoder_generation = 0U;
            s_encoder_position_valid = 1U;
            g_encoder_saved = g_encoder_count;
            s_encoder_saved_angle = s_encoder_previous_angle;
            migration_required = true;
        } else {
            /*
             * 所有持久化格式都无效：RAM归零仅用于确定性初始化，position_valid保持0，
             * 只有明确回零或人工修正才能重新建立可信位置。
             */
            g_encoder_count = 0;
            g_encoder_saved = 0;
            s_encoder_previous_angle = 0U;
            s_encoder_saved_angle = 0U;
            s_encoder_sample_sequence = 0U;
            s_encoder_generation = 0U;
            s_encoder_active_slot = FRAM_ENCODER_A_ADDRESS;
            s_encoder_position_valid = 0U;
            s_encoder_persist_pending = 0U;
            init_error = (uint32_t)ENCODER_POWERON_FAIL;
            g_measurement.device_status.error_code = init_error;
            (void)printf("编码器持久化 A/B 分区均无有效记录，必须重新回零\r\n");
        }
    }

    const uint8_t startup_position_valid = s_encoder_position_valid;
    const uint32_t startup_active_slot = s_encoder_active_slot;
    const uint32_t startup_generation = s_encoder_generation;
    const int32_t startup_encoder_count = g_encoder_count;
    (void)printf("编码器启动记录：位置可信=%u，A/B活动槽=%c，代次=%lu，累计计数=%ld，旧格式迁移=%u，冗余待修复=%u\r\n",
        (uint_fast32_t)startup_position_valid,
        (startup_active_slot == FRAM_ENCODER_A_ADDRESS) ? 'A' : 'B',
        startup_generation, startup_encoder_count,
        (migration_required ? 1U : 0U), (repair_required ? 1U : 0U));
    if (s_encoder_position_valid != 0U) {
        update_sensor_height_from_encoder();
    }

    EncoderConsumePowerSaveReceipt();

    if (repair_required || migration_required) {
        if (Encoder_SaveCurrentPosition() != (uint32_t)NO_ERROR) {
            s_encoder_persist_pending = 1U;
            (void)printf("编码器持久化冗余修复暂未完成，将在后续采样继续尝试\r\n");
        }
    }

    start_status = Start_Encoder_Collection_TIM();
    if (start_status != HAL_OK) {
        (void)printf("编码器采集定时器启动失败：HAL返回=%lu，电机记步模式=%u，保留原定位来源与错误处置\r\n",
            (uint32_t)start_status, (MotorCtrl_IsPositionSourceMotor() ? 1U : 0U));
        if (!MotorCtrl_IsPositionSourceMotor()) {
            g_measurement.device_status.error_code = (uint32_t)ENCODER_TIMEOUT;
            init_error = (uint32_t)ENCODER_TIMEOUT;
        }
        return init_error;
    }

    ready_result = Encoder_WaitReady(ENCODER_BOOT_READY_TIMEOUT_MS);
    if (ready_result != (uint32_t)NO_ERROR) {
        if (!MotorCtrl_IsPositionSourceMotor()) {
            g_measurement.device_status.error_code = ready_result;
            if (init_error == (uint32_t)NO_ERROR) {
                init_error = ready_result;
            }
            (void)printf("编码器就绪等待失败：0x%08lX\r\n", (uint32_t)ready_result);
        }
    }

    if ((((s_encoder_boot_change_latched != 0U)) ? (((!MotorCtrl_IsPositionSourceMotor())) ? 1 : 0) : 0)) {
        g_measurement.device_status.error_code = (uint32_t)ENCODER_POWERON_CHANGE;
        init_error = (uint32_t)ENCODER_POWERON_CHANGE;
    }

    return init_error;
}
/**
 * @brief 计算两个单圈角度之间的最短有符号增量。
 */
static int16_t EncoderWrapDelta(uint16_t current_angle, uint16_t reference_angle)
{
    const uint16_t half_angle = MAX_ANGLE / 2U;
    int16_t delta = (int16_t)((int32_t)current_angle - (int32_t)reference_angle);

    if (delta > (int16_t)half_angle) {
        delta = (int16_t)(delta - (int16_t)MAX_ANGLE);
    } else if (delta < -(int16_t)half_angle) {
        delta = (int16_t)(delta + (int16_t)MAX_ANGLE);
    } else {
        /* 差值已经处于单圈最短路径范围。 */
    }
    return delta;
}

/**
 * @brief 按20m/min物理极限和实际采样间隔计算候选增量门限。
 *
 * @note 周长参数单位为0.001mm，与采样间隔的ms单位共同参与整数换算；门限包含25%余量和8计数抖动余量。
 */
static uint16_t EncoderRuntimeDeltaLimit(uint32_t dt_ms)
{
    uint64_t numerator;
    uint64_t denominator;
    uint64_t limit;

    if ((((dt_ms == 0U)) ? 1 : (((g_deviceParams.encoder_wheel_circumference_mm == 0U)) ? 1 : 0))) {
        return 0U;
    }

    numerator = (uint64_t)ENCODER_PHYSICAL_MAX_SPEED_MM_MIN *
                (uint64_t)MAX_ANGLE *
                (uint64_t)dt_ms *
                (uint64_t)ENCODER_DYNAMIC_MARGIN_PERCENT;
    denominator = 60ULL *
                  (uint64_t)g_deviceParams.encoder_wheel_circumference_mm *
                  100ULL;
    limit = (numerator + denominator - 1ULL) / denominator;
    limit += ENCODER_DYNAMIC_EXTRA_COUNTS;
    const uint16_t half_angle = MAX_ANGLE / 2U;
    if (limit > (uint64_t)half_angle) {
        limit = (uint64_t)half_angle;
    }
    return (uint16_t)limit;
}

/**
 * @brief 保存一次被拒绝的编码器候选证据，不改变累计位置和可信单圈角。
 */
static void EncoderRecordRejectedSample(int16_t delta,
                                        uint16_t limit,
                                        uint32_t dt_ms,
                                        EncoderRejectReason reason)
{
    s_encoder_last_candidate_delta = delta;
    s_encoder_last_candidate_limit = limit;
    s_encoder_last_candidate_dt_ms = dt_ms;
    s_encoder_last_reject_reason = (uint8_t)reason;
    if (s_encoder_rejected_sample_count < UINT32_MAX) {
        s_encoder_rejected_sample_count += 1U;
    }
}

/**
 * @brief 完成启动或运行故障后的三帧稳定同步，并在冷启动时核对持久化单圈角。
 *
 * @note 运行故障后的真实位移未知，只重建单圈角和时间基准；冷启动只使用一个上电跳变阈值。
 */
static uint32_t EncoderSynchronizeAngleSample(uint16_t current_angle,
                                              uint32_t sample_tick,
                                              bool *sample_accepted)
{
    int16_t delta;
    int32_t absolute_delta;

    if (s_encoder_boot_stable_count == 0U) {
        s_encoder_boot_candidate_angle = current_angle;
        s_encoder_boot_stable_count = 1U;
        return (uint32_t)NO_ERROR;
    }

    delta = EncoderWrapDelta(current_angle, s_encoder_boot_candidate_angle);
    absolute_delta = (delta < 0) ? -(int32_t)delta : (int32_t)delta;
    if (absolute_delta > ENCODER_BOOT_STABLE_DELTA_COUNTS) {
        s_encoder_boot_candidate_angle = current_angle;
        s_encoder_boot_stable_count = 1U;
        EncoderRecordRejectedSample(delta, ENCODER_BOOT_STABLE_DELTA_COUNTS,
                                    0U, ENCODER_REJECT_BOOT_UNSTABLE);
        return (uint32_t)NO_ERROR;
    }

    s_encoder_boot_candidate_angle = current_angle;
    if (s_encoder_boot_stable_count < (uint8_t)UINT8_MAX) {
        s_encoder_boot_stable_count += 1U;
    }
    if (s_encoder_boot_stable_count < ENCODER_BOOT_STABLE_FRAMES) {
        return (uint32_t)NO_ERROR;
    }

    if (s_encoder_runtime_resynchronizing != 0U) {
        s_encoder_previous_angle = current_angle;
        s_encoder_angle_synchronized = 1U;
        s_encoder_runtime_resynchronizing = 0U;
        s_encoder_last_accepted_tick = sample_tick;
        s_encoder_sample_sequence += 1U;
        EncoderPublishPositionSample();
        s_encoder_last_candidate_delta = 0;
        s_encoder_last_candidate_limit = 0U;
        s_encoder_last_candidate_dt_ms = 0U;
        s_encoder_last_reject_reason = (uint8_t)ENCODER_REJECT_NONE;
        if (sample_accepted != NULL) {
            *sample_accepted = true;
        }
        return (uint32_t)NO_ERROR;
    }

    if (s_encoder_position_valid != 0U) {
        delta = EncoderWrapDelta(current_angle, s_encoder_previous_angle);
        absolute_delta = (delta < 0) ? -(int32_t)delta : (int32_t)delta;
        if (absolute_delta > ENCODER_POWERON_CHANGE_LIMIT_COUNTS) {
            s_encoder_position_valid = 0U;
            s_encoder_boot_change_latched = 1U;
            s_encoder_angle_synchronized = 1U;
            s_encoder_cold_sync_completed = 1U;
            s_encoder_previous_angle = current_angle;
            s_encoder_last_accepted_tick = sample_tick;
            EncoderRecordRejectedSample(delta, ENCODER_POWERON_CHANGE_LIMIT_COUNTS,
                                        0U, ENCODER_REJECT_BOOT_CHANGE);
            return (uint32_t)ENCODER_POWERON_CHANGE;
        }
        g_encoder_count += delta;
    } else {
        delta = 0;
    }

    s_encoder_previous_angle = current_angle;
    s_encoder_angle_synchronized = 1U;
    s_encoder_cold_sync_completed = 1U;
    s_encoder_last_accepted_tick = sample_tick;
    s_encoder_sample_sequence += 1U;
    EncoderPublishPositionSample();
    s_encoder_last_candidate_delta = delta;
    s_encoder_last_candidate_limit = ENCODER_POWERON_CHANGE_LIMIT_COUNTS;
    s_encoder_last_candidate_dt_ms = 0U;
    s_encoder_last_reject_reason = (uint8_t)ENCODER_REJECT_NONE;
    update_sensor_height_from_encoder();
    if (((
            (s_encoder_position_valid != 0U)) ? ((
            (EncoderUnsavedDistance() >= ENCODER_PERSIST_THRESHOLD_COUNTS)) ? 1 : 0) : 0)) {
        s_encoder_persist_pending = 1U;
    }
    if (sample_accepted != NULL) {
        *sample_accepted = true;
    }
    return (uint32_t)NO_ERROR;
}

/**
 * @brief 按采样间隔和20m/min物理上限检查运行样本，并把方向不一致只记录为诊断。
 */
static uint32_t EncoderProcessRuntimeSample(uint16_t current_angle,
                                            uint32_t sample_tick,
                                            bool *sample_accepted)
{
    uint32_t dt_ms = sample_tick - s_encoder_last_accepted_tick;
    int16_t delta = EncoderWrapDelta(current_angle, s_encoder_previous_angle);
    int32_t absolute_delta = (delta < 0) ? -(int32_t)delta : (int32_t)delta;
    uint32_t motor_state = g_measurement.debug_data.motor_state;
    uint16_t limit = EncoderRuntimeDeltaLimit(dt_ms);

    if (dt_ms == 0U) {
        EncoderRecordRejectedSample(delta, limit, dt_ms,
                                    ENCODER_REJECT_SAMPLE_GAP);
        return (uint32_t)ENCODER_TIMEOUT;
    }
    if (dt_ms > ENCODER_RUNTIME_GAP_MAX_MS) {
        EncoderRecordRejectedSample(delta, limit, dt_ms,
                                    ENCODER_REJECT_SAMPLE_GAP);
        /* 断档期间位移未知且不补算；推进角度和时刻基准，避免同一次断档派生连续超时。 */
        s_encoder_previous_angle = current_angle;
        s_encoder_last_accepted_tick = sample_tick;
        /* 未知位移无法由后续单圈角补回，任何记步模式都必须撤销编码器累计位置可信性。 */
        s_encoder_position_valid = 0U;
        return (uint32_t)ENCODER_TIMEOUT;
    }
    if ((limit == 0U) || (absolute_delta > (int32_t)limit)) {
        EncoderRecordRejectedSample(delta, limit, dt_ms,
                                    ENCODER_REJECT_PHYSICAL_LIMIT);
        if (MotorCtrl_IsPositionSourceMotor()) {
            /* 物理不可能增量无法重建，只有正式回零或人工位置修正才能重新建立可信位置。 */
            s_encoder_position_valid = 0U;
        }
        return (uint32_t)ENCODER_POSITION_JUMP;
    }

    if (((motor_state == 1U) && (delta < -ENCODER_BOOT_STABLE_DELTA_COUNTS)) ||
        ((motor_state == 2U) && (delta > ENCODER_BOOT_STABLE_DELTA_COUNTS))) {
        if (s_encoder_direction_mismatch_count < UINT32_MAX) {
            s_encoder_direction_mismatch_count += 1U;
        }
    }

    g_encoder_count += delta;
    s_encoder_previous_angle = current_angle;
    s_encoder_last_accepted_tick = sample_tick;
    s_encoder_sample_sequence += 1U;
    EncoderPublishPositionSample();
    s_encoder_last_candidate_delta = delta;
    s_encoder_last_candidate_limit = limit;
    s_encoder_last_candidate_dt_ms = dt_ms;
    s_encoder_last_reject_reason = (uint8_t)ENCODER_REJECT_NONE;
    update_sensor_height_from_encoder();

    if (((
            (s_encoder_position_valid != 0U)) ? ((
            (EncoderUnsavedDistance() >= ENCODER_PERSIST_THRESHOLD_COUNTS)) ? 1 : 0) : 0)) {
        s_encoder_persist_pending = 1U;
    }
    if (sample_accepted != NULL) {
        *sample_accepted = true;
    }
    return (uint32_t)NO_ERROR;
}

/**
 * @brief 校验并提交一帧AS5145单圈角，阻止上电或运行毛刺污染累计位置。
 *
 * @note 函数由PendSV调用，只更新RAM状态，不打印、不访问FRAM。
 */
uint32_t Encoder_ProcessAngleSample(uint16_t current_angle,
                                    uint32_t sample_tick,
                                    bool *sample_accepted)
{
    /* 每个候选先撤销旧附加快照，只有同一接受边沿才能重新发布。 */
    s_encoder_sample_source_started = 1U;
    s_encoder_position_sample_valid = 0U;
    if (sample_accepted != NULL) {
        *sample_accepted = false;
    }

    if (s_encoder_boot_change_latched != 0U) {
        EncoderRecordRejectedSample(EncoderWrapDelta(current_angle, s_encoder_previous_angle),
                                    ENCODER_POWERON_CHANGE_LIMIT_COUNTS,
                                    0U, ENCODER_REJECT_BOOT_CHANGE);
        return (uint32_t)ENCODER_POWERON_CHANGE;
    }
    if (s_encoder_angle_synchronized == 0U) {
        return EncoderSynchronizeAngleSample(current_angle,
                                             sample_tick,
                                             sample_accepted);
    }
    return EncoderProcessRuntimeSample(current_angle,
                                       sample_tick,
                                       sample_accepted);
}

/**
 * @brief 根据编码器脉冲值更新传感器高度测量。
 *
 * @param force_position_update true 表示即使位置未变化也强制发布，false 表示允许跳过重复位置。
 */
static void update_sensor_height_from_encoder_impl(bool force_position_update)
{
    float_t revolutions;
    float_t cable_length;
    float_t current_height;

    g_measurement.debug_data.current_encoder_value = -g_encoder_count;
    if (!force_position_update) {
        if (MotorCtrl_IsPositionSourceMotor()) {
            return;
        }
    }

    revolutions = (float_t)g_measurement.debug_data.current_encoder_value / (float_t)MAX_ANGLE;
    cable_length = (float_t)g_deviceParams.encoder_wheel_circumference_mm * revolutions / 100.0f;
    current_height = (float_t)DeviceParams_GetCableCoordinateHeight01mm() - cable_length;
    g_measurement.debug_data.cable_length = (int_fast32_t)cable_length;
    g_measurement.debug_data.sensor_position = (int_fast32_t)current_height;
}

/**
 * @brief 位置源为编码器时，按累计计数刷新尺带长度和传感器高度。
 */
void update_sensor_height_from_encoder(void)
{
    update_sensor_height_from_encoder_impl(false);
}

/**
 * @brief 忽略当前位置源选择，强制按编码器累计计数刷新尺带长度和传感器高度。
 */
void Encoder_ForceSyncSensorHeight(void)
{
    update_sensor_height_from_encoder_impl(true);
}

/**
 * @brief 将编码器累计计数换算为尺带长度，单位 0.1 mm。
 *
 * @return 返回尺带长度，单位 0.1 mm的有效长度，单位字节；0 表示没有可供消费的数据。
 */
int32_t encoder_get_cable_length_01mm(void)
{
    const float_t encoder_value = (float_t)(-g_encoder_count);
    const float_t revolutions = encoder_value / (float_t)MAX_ANGLE;
    const float_t cable_length =
        (float_t)g_deviceParams.encoder_wheel_circumference_mm * revolutions / 100.0f;

    return (int32_t)cable_length;
}

/**
 * @brief 根据罐高和尺带长度计算传感器位置，单位 0.1 mm。
 *
 * @return 返回 tankHeight 减去当前尺带长度得到的有符号传感器位置，单位 0.1 mm；函数不对负值或罐高上限执行钳位。
 */
int32_t encoder_get_sensor_position_01mm(void)
{
    return DeviceParams_PositionFromCableLength01mm(encoder_get_cable_length_01mm());
}

/**
 * @brief 建立编码器零点并同步保存可信位置。
 *
 * @details 调用场景：回零、零点标定或人工调试完成后。
 * @note 关键约束：持久化失败必须把错误返回调用方，不能继续宣告标零成功。
 *
 * @return NO_ERROR 表示零点建立且可信位置已保存；保存步骤失败时返回 Encoder_SaveCurrentPosition 的具体结果。
 */
uint32_t set_encoder_zero(void)
{
    uint32_t save_result;

    (void)printf("设置编码器零点，置零前编码值 %ld\r\n", (int32_t)g_encoder_count);
    g_encoder_count = 0;
    s_encoder_sample_sequence += 1U;
    s_encoder_position_valid = 1U;
    s_encoder_persist_pending = 1U;
    update_sensor_height_from_encoder();

    save_result = Encoder_SaveCurrentPosition();
    if (save_result != (uint32_t)NO_ERROR) {
        g_measurement.device_status.error_code = save_result;
        (void)printf("编码器零点持久化失败：0x%08lX\r\n", (uint32_t)save_result);
        return save_result;
    }
    if (g_measurement.device_status.error_code == (uint32_t)ENCODER_POWERON_FAIL) {
        g_measurement.device_status.error_code = (uint32_t)NO_ERROR;
    }
    (void)printf("编码器零点设置为 %ld\r\n", (int32_t)g_encoder_count);
    return (uint32_t)NO_ERROR;
}

/**
 * @brief 根据目标尺带长度反算编码器计数并持久化，单位 0.1 mm。
 *
 * @param cable_length_01mm 待写入编码器位置模型的尺带长度，单位 0.1 mm。
 */
uint32_t encoder_set_cable_length_01mm(int32_t cable_length_01mm)
{
    int32_t new_count;
    uint32_t save_result;
    const uint32_t wheel_circumference = g_deviceParams.encoder_wheel_circumference_mm;
    int32_t effective_cable_length_01mm = cable_length_01mm;
    if (effective_cable_length_01mm < 0) {
        effective_cable_length_01mm = 0;
    }
    if (wheel_circumference == 0U) {
        (void)printf("编码器修正失败：编码轮周长为0\r\n");
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }

    const double_t encoder_value =
        ((double_t)effective_cable_length_01mm * 100.0 * (double_t)MAX_ANGLE) /
        (double_t)wheel_circumference;
    const double_t rounded_count = encoder_value + 0.5;
    const double_t signed_upper_bound = (double_t)INT32_MAX + 1.0;
    if (rounded_count >= signed_upper_bound) {
        (void)printf("编码器校正失败：目标计数超出范围\r\n");
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    const int32_t count_magnitude = (int32_t)rounded_count;
    new_count = -count_magnitude;

    /* 与位置刷新使用相同的浮点换算，检查浮点舍入后的有符号尺寸范围。 */
    const float_t revolutions = (float_t)count_magnitude / (float_t)MAX_ANGLE;
    const float_t projected_length = (float_t)wheel_circumference * revolutions / 100.0f;
    const int64_t cable_datum = DeviceParams_GetCableCoordinateHeight01mm();
    const float_t projected_height = (float_t)cable_datum - projected_length;
    if ((projected_length >= (float_t)signed_upper_bound) ||
        (cable_datum < 0) || (cable_datum > INT32_MAX) ||
        (projected_height >= (float_t)signed_upper_bound)) {
        (void)printf("编码器校正失败：目标位置超出范围\r\n");
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }

    (void)printf("编码器修正 | 目标尺带长度：%ld(0.1mm) | 原计数=%ld | 新计数=%ld\r\n",
           (int32_t)effective_cable_length_01mm,
           (int32_t)g_encoder_count,
           (int32_t)new_count);

    /* 阻止参数写入或编码器采样打断范围复核及位置发布。 */
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const uint32_t current_wheel_circumference = g_deviceParams.encoder_wheel_circumference_mm;
    if ((current_wheel_circumference != wheel_circumference) ||
        (DeviceParams_GetCableCoordinateHeight01mm() != cable_datum)) {
        __set_PRIMASK(primask);
        (void)printf("编码器修正失败：位置参数已变化\r\n");
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }

    g_encoder_count = new_count;
    s_encoder_sample_sequence += 1U;
    s_encoder_position_valid = 1U;
    s_encoder_persist_pending = 1U;
    update_sensor_height_from_encoder();
    __set_PRIMASK(primask);

    save_result = Encoder_SaveCurrentPosition();
    if (save_result != (uint32_t)NO_ERROR) {
        g_measurement.device_status.error_code = save_result;
        (void)printf("编码器修正持久化失败：0x%08lX\r\n", (uint32_t)save_result);
    }
    return save_result;
}
