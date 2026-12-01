#include "relay_alarm_config.h"
#include "stateformodbus.h"
#include "../Safety/Internal/safety_relay_config_values.h"

#include <math.h>
#include <string.h>

/* 继电器报警源的物理有效范围；配置校验使用上下界及是否有界标志拒绝无意义阈值。 */
typedef struct {
    /* 继电器报警源允许配置的最小值、最大值和是否有界。 */
    float_t minimum; /* 有界报警源允许配置的物理最小值。 */
    float_t maximum; /* 有界报警源允许配置的物理最大值。 */
    bool bounded; /* 该报警源是否存在有限物理边界；为假时不应用最小值和最大值限制。 */
} RelayAlarmPhysicalRange;

/**
 * @brief 把继电器配置中的 IEEE754 原始位还原为 Float32。
 *
 * @details 调用场景：阈值和滞回校验读取持久化配置时调用。
 * @note 关键约束：只按位复制，不改变共享协议和 FRAM 字段布局。
 *
 * @param raw 继电器配置字段保存的 IEEE 754 Float32 原始 32 位位模式。
 * @return 返回转换后的 IEEE 754 单精度位模式或浮点值；转换保持原始 32 位，不进行数值缩放。
 */
static float_t RelayAlarmConfig_RawToFloat(uint32_t raw)
{
    const uint32_t raw_bits = raw;
    float_t value;

    (void)memcpy((uint8_t *)&value, (const uint8_t *)&raw_bits, sizeof(value));
    return value;
}

/**
 * @brief 把归一化后的 Float32 按位保存为继电器配置原始值。
 *
 * @details 调用场景：旧 FRAM 非法字段恢复为 0 时调用。
 * @note 关键约束：只按位复制，不执行数值类型转换。
 *
 * @param value 本次报警门限判断使用的实时输入值。
 * @return 返回转换后的 IEEE 754 单精度位模式或浮点值；转换保持原始 32 位，不进行数值缩放。
 */
static uint32_t RelayAlarmConfig_FloatToRaw(float_t value)
{
    const float_t value_bits = value;
    uint32_t raw;

    (void)memcpy((uint8_t *)&raw, (const uint8_t *)&value_bits, sizeof(raw));
    return raw;
}

/**
 * @brief 取得报警源允许的物理范围。
 *
 * @details 调用场景：校验四级阈值和报警滞回前调用。
 * @note 关键约束：液位使用液位罐高，水位使用水位罐高；浮子位置暂不增加物理边界。
 *
 * @param params 完整设备参数只读快照；包含版本、结构长度、测量与协议配置、AO、继电器以及 CRC 等持久字段，函数不会修改该快照。
 * @param alarm_source 报警来源。
 * @return 返回报警源对应的物理最小值、最大值和有效标志；未知报警源返回 invalid 范围。
 */
static RelayAlarmPhysicalRange RelayAlarmConfig_GetPhysicalRange(
    const DeviceParameters *params,
    uint32_t alarm_source)
{
    RelayAlarmPhysicalRange range = {0.0f, 0.0f, false};

    if (params == NULL) {
        return range;
    }

    switch (alarm_source) {
    /* 与无符号控制值保持原有数值匹配。 */ case (uint32_t)RELAY_ALARM_SOURCE_TANK_LEVEL:
        range.maximum = ((float_t)params->tankHeight) / 10.0f;
        range.bounded = true;
        break;
    case (uint32_t)RELAY_ALARM_SOURCE_LIQUID_TEMP:
        range.minimum = -50.0f;
        range.maximum = 200.0f;
        range.bounded = true;
        break;
    case (uint32_t)RELAY_ALARM_SOURCE_WATER_LEVEL:
        /* 水位报警上限只取水位罐高，不借用液位罐高。 */
        range.maximum = ((float_t)params->water_tank_height) / 10.0f;
        range.bounded = true;
        break;
    case (uint32_t)RELAY_ALARM_SOURCE_DISPLACER_POS:
    case (uint32_t)RELAY_ALARM_SOURCE_SAFE_INTERFACE:
        /* 安全界位的坐标/阈值严格复核属于安全开始，不在普通写参时推定来源有效。 */
    case (uint32_t)RELAY_ALARM_SOURCE_NONE:
    default: /* No action. */
        break;
    }

    return range;
}

/**
 * @brief 校验单个报警阈值的有限性和当前报警源物理范围。
 *
 * @details 调用场景：禁用通道逐项配置、完整配置校验和旧 FRAM 逐字段归一化共用。
 * @note 关键约束：报警源枚举非法时不得把阈值按无界值放行。
 *
 * @param params 完整设备参数只读快照；包含版本、结构长度、测量与协议配置、AO、继电器以及 CRC 等持久字段，函数不会修改该快照。
 * @param config 只读单路继电器报警配置；包含工作模式、数字源、触点与报警模式、无效值策略、报警源、四级阈值、滞回、阻尼和清除锁存命令。
 * @param raw_value 原始数值。
 * @return true 表示上述校验全部通过；false 表示至少一项校验未通过。
 */
static bool RelayAlarmConfig_ThresholdValueIsValid(
    const DeviceParameters *params,
    const RelayAlarmConfig *config,
    uint32_t raw_value)
{
    RelayAlarmPhysicalRange range;
    float_t value;

    if ((params == NULL) || (config == NULL)) {
        return false;
    }
    if (config->alarm_source > (uint32_t)RELAY_ALARM_SOURCE_SAFE_INTERFACE) {
        return false;
    }

    value = RelayAlarmConfig_RawToFloat(raw_value);
    if ((isfinite(value) == 0)) {
        return false;
    }

    range = RelayAlarmConfig_GetPhysicalRange(params, config->alarm_source);
    if (range.bounded &&
        ((value < range.minimum) || (value > range.maximum))) {
        return false;
    }
    return true;
}

/**
 * @brief 只校验 HH、H、L、LL 四级阈值的相对顺序。
 *
 * @details 调用场景：完整配置启用校验和旧 FRAM 顺序冲突识别。
 * @note 关键约束：允许相邻阈值相等；顺序冲突时迁移流程保留原值并禁用通道。
 *
 * @param config 只读单路继电器报警配置；包含工作模式、数字源、触点与报警模式、无效值策略、报警源、四级阈值、滞回、阻尼和清除锁存命令。
 * @return true 表示四级阈值满足 HH≥H≥L≥LL；false 表示配置指针为空，或任一相邻等级次序颠倒。
 */
static bool RelayAlarmConfig_ThresholdOrderIsValid(
    const RelayAlarmConfig *config)
{
    float_t hh;
    float_t h;
    float_t l;
    float_t ll;

    if (config == NULL) {
        return false;
    }
    hh = RelayAlarmConfig_RawToFloat(config->HH_alarm_value);
    h = RelayAlarmConfig_RawToFloat(config->H_alarm_value);
    l = RelayAlarmConfig_RawToFloat(config->L_alarm_value);
    ll = RelayAlarmConfig_RawToFloat(config->LL_alarm_value);
    return (hh >= h) && (h >= l) && (l >= ll);
}

/**
 * @brief 校验 HH、H、L、LL 四级阈值的有限性、顺序和物理范围。
 *
 * @details 调用场景：启用通道的完整配置校验。
 * @note 关键约束：禁用通道逐项写入不调用本函数，启用前必须满足 HH >= H >= L >= LL。
 *
 * @param params 完整设备参数只读快照；包含版本、结构长度、测量与协议配置、AO、继电器以及 CRC 等持久字段，函数不会修改该快照。
 * @param config 只读单路继电器报警配置；包含工作模式、数字源、触点与报警模式、无效值策略、报警源、四级阈值、滞回、阻尼和清除锁存命令。
 * @return true 表示上述校验全部通过；false 表示至少一项校验未通过。
 */
static bool RelayAlarmConfig_ThresholdsAreValid(
    const DeviceParameters *params,
    const RelayAlarmConfig *config)
{
    bool valid;

    if ((params == NULL) || (config == NULL)) {
        return false;
    }
    valid = RelayAlarmConfig_ThresholdValueIsValid(
        params, config, config->HH_alarm_value);
    if (valid) {
        valid = RelayAlarmConfig_ThresholdValueIsValid(
            params, config, config->H_alarm_value);
    }
    if (valid) {
        valid = RelayAlarmConfig_ThresholdValueIsValid(
            params, config, config->L_alarm_value);
    }
    if (valid) {
        valid = RelayAlarmConfig_ThresholdValueIsValid(
            params, config, config->LL_alarm_value);
    }
    if (valid) {
        valid = RelayAlarmConfig_ThresholdOrderIsValid(config);
    }
    return valid;
}

/**
 * @brief 校验报警滞回为有限非负值，并限制在有界报警源的量程跨度内。
 *
 * @details 调用场景：FC10 候选提交和旧 FRAM 归一化共用。
 * @note 关键约束：浮子位置没有新增物理范围，但仍拒绝负数、NaN 和无穷值。
 *
 * @param params 完整设备参数只读快照；包含版本、结构长度、测量与协议配置、AO、继电器以及 CRC 等持久字段，函数不会修改该快照。
 * @param config 只读单路继电器报警配置；包含工作模式、数字源、触点与报警模式、无效值策略、报警源、四级阈值、滞回、阻尼和清除锁存命令。
 * @return true 表示上述校验全部通过；false 表示至少一项校验未通过。
 */
static bool RelayAlarmConfig_HysteresisIsValid(
    const DeviceParameters *params,
    const RelayAlarmConfig *config)
{
    RelayAlarmPhysicalRange range;
    float_t hysteresis;

    if ((params == NULL) || (config == NULL)) {
        return false;
    }
    if (config->alarm_source > (uint32_t)RELAY_ALARM_SOURCE_SAFE_INTERFACE) {
        return false;
    }

    hysteresis = RelayAlarmConfig_RawToFloat(config->alarm_hysteresis);
    if ((isfinite(hysteresis) == 0) || (hysteresis < 0.0f)) {
        return false;
    }

    range = RelayAlarmConfig_GetPhysicalRange(params, config->alarm_source);
    if (range.bounded && (hysteresis > (range.maximum - range.minimum))) {
        return false;
    }
    return true;
}

/**
 * @brief 校验一路继电器报警配置的枚举、阻尼、阈值和滞回。
 *
 * @details 调用场景：CPU2 权威写入校验和启动归一化调用。
 * @note 关键约束：当前阻尼字段为预留项，只接受 0。
 *
 * @param params 完整设备参数只读快照；包含版本、结构长度、测量与协议配置、AO、继电器以及 CRC 等持久字段，函数不会修改该快照。
 * @param config 只读单路继电器报警配置；包含工作模式、数字源、触点与报警模式、无效值策略、报警源、四级阈值、滞回、阻尼和清除锁存命令。
 * @return true 表示上述校验全部通过；false 表示至少一项校验未通过。
 */
bool RelayAlarmConfig_IsValid(const DeviceParameters *params,
                              const RelayAlarmConfig *config)
{
    bool valid;

    if ((params == NULL) || (config == NULL)) {
        return false;
    }

    if ((config->operating_mode > (uint32_t)RELAY_ALARM_OPERATING_OUTPUT_SIL) ||
        (config->digital_source > (uint32_t)RELAY_ALARM_DIGITAL_ANY) ||
        (config->contact_type > (uint32_t)RELAY_ALARM_CONTACT_NORMALLY_CLOSED) ||
        (config->alarm_mode > (uint32_t)RELAY_ALARM_MODE_LATCHING) ||
        (config->error_value > (uint32_t)RELAY_ALARM_ERROR_ALL_ALARMS) ||
        (config->alarm_source > (uint32_t)RELAY_ALARM_SOURCE_SAFE_INTERFACE) ||
        ((config->operating_mode == (uint32_t)RELAY_ALARM_OPERATING_OUTPUT_SIL) &&
         (config->alarm_source != (uint32_t)RELAY_ALARM_SOURCE_SAFE_INTERFACE)) ||
        (config->damping_factor != 0U) ||
        (config->clear_alarm > (uint32_t)RELAY_ALARM_CLEAR_YES)) {
        return false;
    }

    valid = RelayAlarmConfig_ThresholdsAreValid(params, config);
    if (valid) {
        valid = RelayAlarmConfig_HysteresisIsValid(params, config);
    }
    return valid;
}

/**
 * @brief 判断一段 FC10 写区间是否触及指定的完整 32 位字段。
 *
 * @details 调用场景：继电器候选写校验按字段判断本次实际修改范围。
 * @note 关键约束：共享写入只接受完整 32 位字段，不能把相邻未写字段纳入校验。
 *
 * @param start 本次连续处理范围的起始索引。该值是继电器配置候选写区间的起始字段或寄存器地址，用于判断受影响字段。
 * @param count 参与本次处理的数据项数量。
 * @param field_address 字段地址。
 * @return true 表示 FC10 写区间完整包含 field_address 起始的两个 16 位寄存器，即触及整个 32 位字段；false 表示该字段未被完整覆盖。
 */
static bool RelayAlarmConfig_FieldIsTouched(uint16_t start,
                                            uint16_t count,
                                            uint16_t field_address)
{
    return LtdModbus_RangeContains(start, count, field_address, REG_STRIDE);
}

/**
 * @brief 校验禁用通道本次实际触及的字段。
 *
 * @details 调用场景：先逐项配置阈值、报警源和其它字段，再单独启用通道。
 * @note 关键约束：阈值只校验本字段有限性和物理范围，不要求尚未配置完成的四级顺序。
 *
 * @param params 完整设备参数只读快照；包含版本、结构长度、测量与协议配置、AO、继电器以及 CRC 等持久字段，函数不会修改该快照。
 * @param config 只读单路继电器报警配置；包含工作模式、数字源、触点与报警模式、无效值策略、报警源、四级阈值、滞回、阻尼和清除锁存命令。
 * @param channel 零基通道号。合法范围为 0～3，用于在校验失败时准确标识对应继电器配置。
 * @param start 本次连续处理范围的起始索引。该值是继电器配置候选写区间的起始字段或寄存器地址，用于判断受影响字段。
 * @param count 参与本次处理的数据项数量。
 * @return true 表示上述校验全部通过；false 表示至少一项校验未通过。
 */
static bool RelayAlarmConfig_TouchedFieldsAreValid(
    const DeviceParameters *params,
    const RelayAlarmConfig *config,
    uint32_t channel,
    uint16_t start,
    uint16_t count)
{
    if ((params == NULL) || (config == NULL)) {
        return false;
    }
    if (RelayAlarmConfig_FieldIsTouched(
            start, count,
            (uint16_t)HOLDREGISTER_DEVICEPARAM_RELAY_OPERATING_MODE(channel)) &&
        (config->operating_mode > (uint32_t)RELAY_ALARM_OPERATING_OUTPUT_SIL)) {
        return false;
    }
    if (RelayAlarmConfig_FieldIsTouched(
            start, count,
            (uint16_t)HOLDREGISTER_DEVICEPARAM_RELAY_DIGITAL_SOURCE(channel)) &&
        (config->digital_source > (uint32_t)RELAY_ALARM_DIGITAL_ANY)) {
        return false;
    }
    if (RelayAlarmConfig_FieldIsTouched(
            start, count,
            (uint16_t)HOLDREGISTER_DEVICEPARAM_RELAY_CONTACT_TYPE(channel)) &&
        (config->contact_type > (uint32_t)RELAY_ALARM_CONTACT_NORMALLY_CLOSED)) {
        return false;
    }
    if (RelayAlarmConfig_FieldIsTouched(
            start, count,
            (uint16_t)HOLDREGISTER_DEVICEPARAM_RELAY_ALARM_MODE(channel)) &&
        (config->alarm_mode > (uint32_t)RELAY_ALARM_MODE_LATCHING)) {
        return false;
    }
    if (RelayAlarmConfig_FieldIsTouched(
            start, count,
            (uint16_t)HOLDREGISTER_DEVICEPARAM_RELAY_ERROR_VALUE(channel)) &&
        (config->error_value > (uint32_t)RELAY_ALARM_ERROR_ALL_ALARMS)) {
        return false;
    }
    if (RelayAlarmConfig_FieldIsTouched(
            start, count,
            (uint16_t)HOLDREGISTER_DEVICEPARAM_RELAY_ALARM_SOURCE(channel)) &&
        (config->alarm_source > (uint32_t)RELAY_ALARM_SOURCE_SAFE_INTERFACE)) {
        return false;
    }
    if (RelayAlarmConfig_FieldIsTouched(
            start, count,
            (uint16_t)HOLDREGISTER_DEVICEPARAM_RELAY_HH_ALARM_VALUE(channel))) {
        if (!RelayAlarmConfig_ThresholdValueIsValid(
                params, config, config->HH_alarm_value)) {
            return false;
        }
    }
    if (RelayAlarmConfig_FieldIsTouched(
            start, count,
            (uint16_t)HOLDREGISTER_DEVICEPARAM_RELAY_H_ALARM_VALUE(channel))) {
        if (!RelayAlarmConfig_ThresholdValueIsValid(
                params, config, config->H_alarm_value)) {
            return false;
        }
    }
    if (RelayAlarmConfig_FieldIsTouched(
            start, count,
            (uint16_t)HOLDREGISTER_DEVICEPARAM_RELAY_L_ALARM_VALUE(channel))) {
        if (!RelayAlarmConfig_ThresholdValueIsValid(
                params, config, config->L_alarm_value)) {
            return false;
        }
    }
    if (RelayAlarmConfig_FieldIsTouched(
            start, count,
            (uint16_t)HOLDREGISTER_DEVICEPARAM_RELAY_LL_ALARM_VALUE(channel))) {
        if (!RelayAlarmConfig_ThresholdValueIsValid(
                params, config, config->LL_alarm_value)) {
            return false;
        }
    }
    if (RelayAlarmConfig_FieldIsTouched(
            start, count,
            (uint16_t)HOLDREGISTER_DEVICEPARAM_RELAY_ALARM_HYSTERESIS(channel))) {
        if (!RelayAlarmConfig_HysteresisIsValid(params, config)) {
            return false;
        }
    }
    if (RelayAlarmConfig_FieldIsTouched(
            start, count,
            (uint16_t)HOLDREGISTER_DEVICEPARAM_RELAY_DAMPING_FACTOR(channel)) &&
        (config->damping_factor != 0U)) {
        return false;
    }
    if (RelayAlarmConfig_FieldIsTouched(
            start, count,
            (uint16_t)HOLDREGISTER_DEVICEPARAM_RELAY_CLEAR_ALARM(channel)) &&
        (config->clear_alarm > (uint32_t)RELAY_ALARM_CLEAR_YES)) {
        return false;
    }
    return true;
}

/**
 * @brief 按 FC10 实际写区间校验继电器候选参数。
 *
 * @details 调用场景：CPU2 权威写入口解析完整候选快照后、提交运行态和 FRAM 前调用。
 * @note 关键约束：禁用通道允许逐项形成暂时不完整组合；启用或已启用通道必须完整合法；
 *           罐高变化只复核启用且实际使用对应液位源的通道。
 *
 * @param params 完整设备参数只读快照；包含版本、结构长度、测量与协议配置、AO、继电器以及 CRC 等持久字段，函数不会修改该快照。
 * @param start 本次连续处理范围的起始索引。该值是继电器配置候选写区间的起始字段或寄存器地址，用于判断受影响字段。
 * @param count 参与本次处理的数据项数量。
 * @return true 表示所有被 FC10 区间触及的继电器字段、阈值交叉关系和相关罐高/AO 来源约束均有效；false 表示参数为空、区间为空，任一触及字段越界，或组合配置在本次候选中不成立。
 */
bool RelayAlarmConfig_WriteCandidateIsValid(const DeviceParameters *params,
                                            uint16_t start,
                                            uint16_t count)
{
    uint32_t channel;

    if ((params == NULL) || (count == 0U)) {
        return false;
    }
    for (channel = 0U; channel < RELAY_ALARM_CHANNEL_COUNT; channel++) {
        const RelayAlarmConfig *config = &params->relayAlarm[channel];
        uint32_t channel_start =
            HOLDREGISTER_DEVICEPARAM_RELAY_OPERATING_MODE(channel);
        uint32_t channel_end = channel_start +
            HOLDREGISTER_RELAY_ALARM_CHANNEL_REG_COUNT;
        uint32_t write_end = (uint32_t)start + (uint32_t)count;
        bool channel_touched =
            ((uint32_t)start < channel_end) && (write_end > channel_start);

        if (!channel_touched) {
            continue;
        }
        /* 旧普通输出配安全界位只供迁移，明确修改模式或来源时应选择匹配的配置。 */
        if ((config->operating_mode == (uint32_t)RELAY_ALARM_OPERATING_OUTPUT_PASSIVE) &&
            (config->alarm_source == (uint32_t)RELAY_ALARM_SOURCE_SAFE_INTERFACE) &&
            (RelayAlarmConfig_FieldIsTouched(start, count, (uint16_t)channel_start) ||
             RelayAlarmConfig_FieldIsTouched(start, count,
                 (uint16_t)HOLDREGISTER_DEVICEPARAM_RELAY_ALARM_SOURCE(channel)))) {
            return false;
        }
        /* 普通输出和安全输出均为启用状态，写入后整路配置须有效。 */
        if (config->operating_mode != (uint32_t)RELAY_ALARM_OPERATING_DISABLED) {
            if (!RelayAlarmConfig_IsValid(params, config)) {
                return false;
            }
        } else if (!RelayAlarmConfig_TouchedFieldsAreValid(
                       params, config, channel, start, count)) {
            return false;
        } else { /* No action. */ }
    }

    if (RelayAlarmConfig_FieldIsTouched(
            start, count, (uint16_t)HOLDREGISTER_DEVICEPARAM_TANKHEIGHT)) {
        for (channel = 0U; channel < RELAY_ALARM_CHANNEL_COUNT; channel++) {
            const RelayAlarmConfig *config = &params->relayAlarm[channel];

            if (config->operating_mode == (uint32_t)RELAY_ALARM_OPERATING_OUTPUT_PASSIVE) {
                if (config->alarm_source == (uint32_t)RELAY_ALARM_SOURCE_TANK_LEVEL) {
                    if (!RelayAlarmConfig_IsValid(params, config)) {
                        return false;
                    }
                }
            }
        }
    }
    if (RelayAlarmConfig_FieldIsTouched(
            start, count, (uint16_t)HOLDREGISTER_DEVICEPARAM_WATER_TANK_HEIGHT)) {
        for (channel = 0U; channel < RELAY_ALARM_CHANNEL_COUNT; channel++) {
            const RelayAlarmConfig *config = &params->relayAlarm[channel];

            if (config->operating_mode == (uint32_t)RELAY_ALARM_OPERATING_OUTPUT_PASSIVE) {
                if (config->alarm_source == (uint32_t)RELAY_ALARM_SOURCE_WATER_LEVEL) {
                    if (!RelayAlarmConfig_IsValid(params, config)) {
                        return false;
                    }
                }
            }
        }
    }
    return true;
}


/* 安全输出写入时校验固定动作、报警组合以及同一套安全位置上下界。 */
static bool RelayAlarmConfig_SafetyValuesAreValid(
    const DeviceParameters *params, const RelayAlarmConfig *config)
{
    SafetyRelayOutputConfig limits = {0};
    int32_t hysteresis = 0;
    uint32_t maximum;

    if ((config->alarm_source != RELAY_ALARM_SOURCE_SAFE_INTERFACE) ||
        (config->contact_type != RELAY_ALARM_CONTACT_NORMALLY_CLOSED) ||
        (config->alarm_mode != RELAY_ALARM_MODE_ON) ||
        (config->error_value != RELAY_ALARM_ERROR_ALL_ALARMS) ||
        (config->damping_factor != 0U) ||
        (config->clear_alarm != RELAY_ALARM_CLEAR_NO) ||
        (SafetyRelayConfigValues_SelectionMask(config->digital_source) == 0U) ||
        (params->tankHeight <= SAFETY_CONFIG_POSITION_TOP_GUARD_01MM)) {
        return false;
    }
    maximum = params->tankHeight - SAFETY_CONFIG_POSITION_TOP_GUARD_01MM;
    if ((maximum > (uint32_t)INT32_MAX) || (params->blindZone >= maximum) ||
        !SafetyRelayConfigValues_ToTenths(config->HH_alarm_value, &limits.hh_threshold_01mm) ||
        !SafetyRelayConfigValues_ToTenths(config->H_alarm_value, &limits.h_threshold_01mm) ||
        !SafetyRelayConfigValues_ToTenths(config->L_alarm_value, &limits.l_threshold_01mm) ||
        !SafetyRelayConfigValues_ToTenths(config->LL_alarm_value, &limits.ll_threshold_01mm) ||
        !SafetyRelayConfigValues_ToTenths(config->alarm_hysteresis, &hysteresis) ||
        (hysteresis < 0)) {
        return false;
    }
    limits.digital_source = config->digital_source;
    limits.hysteresis_01mm = (uint32_t)hysteresis;
    return SafetyRelayConfigValues_Unreachable(&limits, params->blindZone, maximum) == 0U;
}

bool RelayAlarmConfig_WriteTransitionIsValid(
    const DeviceParameters *current, const DeviceParameters *candidate,
    uint16_t start, uint16_t count, bool board_v2)
{
    if ((current == NULL) || (candidate == NULL)) {
        return false;
    }
    for (uint32_t channel = 0U; channel < RELAY_ALARM_CHANNEL_COUNT; ++channel) {
        const RelayAlarmConfig *previous = &current->relayAlarm[channel];
        const RelayAlarmConfig *next = &candidate->relayAlarm[channel];
        const uint16_t base = (uint16_t)HOLDREGISTER_DEVICEPARAM_RELAY_OPERATING_MODE(channel);
        const uint16_t size = HOLDREGISTER_RELAY_ALARM_CHANNEL_REG_COUNT;
        const bool complete = LtdModbus_RangeContains(start, count, base, size);

        if (((uint32_t)start >= (uint32_t)base + size) ||
            (((uint32_t)start + count) <= base)) {
            continue;
        }
        if (next->operating_mode == RELAY_ALARM_OPERATING_OUTPUT_SIL) {
            const bool entering = (previous->operating_mode != RELAY_ALARM_OPERATING_OUTPUT_SIL) ||
                (previous->alarm_source != RELAY_ALARM_SOURCE_SAFE_INTERFACE);
            if (!board_v2 || (entering && !complete) ||
                !RelayAlarmConfig_SafetyValuesAreValid(candidate, next)) {
                return false;
            }
        } else if ((next->operating_mode == RELAY_ALARM_OPERATING_OUTPUT_PASSIVE) &&
                   ((previous->operating_mode == RELAY_ALARM_OPERATING_OUTPUT_SIL) ||
                    (previous->alarm_source == RELAY_ALARM_SOURCE_SAFE_INTERFACE)) &&
                   (next->alarm_source != RELAY_ALARM_SOURCE_SAFE_INTERFACE) && !complete) {
            /* 从安全界位改回普通来源时，原定值不能直接换单位。 */
            return false;
        }
    }
    return true;
}

/**
 * @brief 按字段修复旧 FRAM 中的非法继电器配置并报告通道掩码。
 *
 * @details 调用场景：CPU2 上电加载 DeviceParameters 后调用。
 * @note 关键约束：非法通道必须禁用；合法的一次性清报警命令只清零，不计为非法通道。
 *
 * @param params 可写设备参数对象；函数按职责从寄存器或 FRAM 还原字段，并在完成后更新版本、结构长度或 CRC 等完整性信息。
 * @param invalid_channel_mask 用于返回配置非法的继电器通道位掩码，低 4 位对应通道 1 至 4。
 * @return 返回本轮被修正字段的位掩码；全部配置原本合法时返回 0。
 */
uint32_t RelayAlarmConfig_Normalize(DeviceParameters *params,
                                    uint32_t *invalid_channel_mask)
{
    const uint32_t zero_float_raw = RelayAlarmConfig_FloatToRaw(0.0f);
    uint32_t changed_mask = 0U;
    uint32_t invalid_mask = 0U;
    uint32_t channel;

    if (invalid_channel_mask != NULL) {
        *invalid_channel_mask = 0U;
    }
    if (params == NULL) {
        return 0U;
    }

    for (channel = 0U; channel < RELAY_ALARM_CHANNEL_COUNT; channel++) {
        RelayAlarmConfig *config = &params->relayAlarm[channel];
        const uint32_t channel_bit = 1UL << channel;
        bool changed = false;
        bool invalid = false;

        if ((config->operating_mode > (uint32_t)RELAY_ALARM_OPERATING_OUTPUT_SIL) ||
            ((config->operating_mode == (uint32_t)RELAY_ALARM_OPERATING_OUTPUT_SIL) &&
             (config->alarm_source != (uint32_t)RELAY_ALARM_SOURCE_SAFE_INTERFACE))) {
            invalid = true;
        }
        if (config->digital_source > (uint32_t)RELAY_ALARM_DIGITAL_ANY) {
            config->digital_source = (uint32_t)RELAY_ALARM_DIGITAL_NONE;
            changed = true;
            invalid = true;
        }
        if (config->contact_type > (uint32_t)RELAY_ALARM_CONTACT_NORMALLY_CLOSED) {
            config->contact_type = (uint32_t)RELAY_ALARM_CONTACT_NORMALLY_OPEN;
            changed = true;
            invalid = true;
        }
        if (config->alarm_mode > (uint32_t)RELAY_ALARM_MODE_LATCHING) {
            config->alarm_mode = (uint32_t)RELAY_ALARM_MODE_OFF;
            changed = true;
            invalid = true;
        }
        if (config->error_value > (uint32_t)RELAY_ALARM_ERROR_ALL_ALARMS) {
            config->error_value = (uint32_t)RELAY_ALARM_ERROR_NO_ALARM;
            changed = true;
            invalid = true;
        }
        if (config->alarm_source > (uint32_t)RELAY_ALARM_SOURCE_SAFE_INTERFACE) {
            config->alarm_source = (uint32_t)RELAY_ALARM_SOURCE_NONE;
            changed = true;
            invalid = true;
        }

        if (!RelayAlarmConfig_ThresholdValueIsValid(
                params, config, config->HH_alarm_value)) {
            config->HH_alarm_value = zero_float_raw;
            changed = true;
            invalid = true;
        }
        if (!RelayAlarmConfig_ThresholdValueIsValid(
                params, config, config->H_alarm_value)) {
            config->H_alarm_value = zero_float_raw;
            changed = true;
            invalid = true;
        }
        if (!RelayAlarmConfig_ThresholdValueIsValid(
                params, config, config->L_alarm_value)) {
            config->L_alarm_value = zero_float_raw;
            changed = true;
            invalid = true;
        }
        if (!RelayAlarmConfig_ThresholdValueIsValid(
                params, config, config->LL_alarm_value)) {
            config->LL_alarm_value = zero_float_raw;
            changed = true;
            invalid = true;
        }
        if (!RelayAlarmConfig_ThresholdOrderIsValid(config)) {
            /* 无法可靠判断哪一级阈值错误，保留四个值并禁用通道等待人工确认。 */
            invalid = true;
        }
        if (!RelayAlarmConfig_HysteresisIsValid(params, config)) {
            config->alarm_hysteresis = zero_float_raw;
            changed = true;
            invalid = true;
        }
        if (config->damping_factor != 0U) {
            config->damping_factor = 0U;
            changed = true;
            invalid = true;
        }
        if (config->clear_alarm > (uint32_t)RELAY_ALARM_CLEAR_YES) {
            config->clear_alarm = (uint32_t)RELAY_ALARM_CLEAR_NO;
            changed = true;
            invalid = true;
        } else if (config->clear_alarm == (uint32_t)RELAY_ALARM_CLEAR_YES) {
            /* 清报警是合法运行命令，但不能跨重启保留。 */
            config->clear_alarm = (uint32_t)RELAY_ALARM_CLEAR_NO;
            changed = true;
        } else { /* No action. */ }

        if (invalid) {
            /* 非法启用配置不能归一为可进入安全测量的显式禁用。 */
            if ((config->operating_mode != (uint32_t)RELAY_ALARM_OPERATING_DISABLED) &&
                (config->operating_mode != (uint32_t)RELAY_ALARM_OPERATING_INVALID)) {
                config->operating_mode = (uint32_t)RELAY_ALARM_OPERATING_INVALID;
                changed = true;
            }
            invalid_mask |= channel_bit;
        }
        if (changed) {
            changed_mask |= channel_bit;
        }
    }

    if (invalid_channel_mask != NULL) {
        *invalid_channel_mask = invalid_mask;
    }
    return changed_mask;
}
