/*
 * 模块职责：实现 SensorSafe 只读 Profile 注册表、规范化摘要计算和生产准入失败关闭。
 * 目录边界：目录摘要只包含指定 sensor_type 下完成生产准入的条目。
 * 安全边界：结构可解析不代表可生产使用，require_production_admission 必须由 START 路径置位。
 */
#include "Profiles/sensor_safe_profile.h"

#include <string.h>

#include "Core/sensor_safe_crc32c.h"
#include "Profiles/sensor_safe_profile_dm4.h"

#define SENSOR_SAFE_PROFILE_MAX_REGISTRY_ENTRIES 16U
#define SENSOR_SAFE_PROFILE_CATALOG_MAX_BYTES \
    (4U + (SENSOR_SAFE_PROFILE_MAX_REGISTRY_ENTRIES * \
           SENSOR_SAFE_PROFILE_CATALOG_ENTRY_LEN))

/*
 * 函数用途：按小端写入 16 位无符号整数。
 * 调用场景：构造 Profile 配置摘要和目录摘要的规范化字节序列。
 * 关键约束：调用方保证目标至少有两个字节，禁止对结构体内存直接求摘要。
 */
static void SensorSafeProfile_WriteU16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)(value & 0xFFU);
    data[1] = (uint8_t)((value >> 8U) & 0xFFU);
}

/*
 * 函数用途：按小端写入 32 位无符号整数。
 * 调用场景：构造 Profile 配置摘要和目录摘要的规范化字节序列。
 * 关键约束：调用方保证目标至少有四个字节，输出固定为协议小端序。
 */
static void SensorSafeProfile_WriteU32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)(value & 0xFFU);
    data[1] = (uint8_t)((value >> 8U) & 0xFFU);
    data[2] = (uint8_t)((value >> 16U) & 0xFFU);
    data[3] = (uint8_t)((value >> 24U) & 0xFFU);
}

/*
 * 函数用途：比较两个 Profile 四元组是否完全相同。
 * 调用场景：只读注册表精确查找和重复键检测。
 * 关键约束：四个字段必须全部相等，不能按帧长或部分标识归并。
 */
static uint8_t SensorSafeProfile_KeyEquals(const SensorSafeProfileKey *left,
                                             const SensorSafeProfileKey *right)
{
    return (uint8_t)((left->sensor_type == right->sensor_type) &&
                     (left->profile_id == right->profile_id) &&
                     (left->profile_version == right->profile_version) &&
                     (left->safety_function_id == right->safety_function_id));
}

/*
 * 函数用途：按协议定义的目录键顺序比较两个 Profile。
 * 调用场景：生成规范化目录摘要前验证注册表严格递增。
 * 关键约束：比较顺序固定为传感器类型、Profile、版本、安全功能，不得依赖地址顺序。
 */
static int SensorSafeProfile_CompareKey(const SensorSafeProfileKey *left,
                                          const SensorSafeProfileKey *right)
{
    if (left->sensor_type != right->sensor_type) {
        return (left->sensor_type < right->sensor_type) ? -1 : 1;
    }
    if (left->profile_id != right->profile_id) {
        return (left->profile_id < right->profile_id) ? -1 : 1;
    }
    if (left->profile_version != right->profile_version) {
        return (left->profile_version < right->profile_version) ? -1 : 1;
    }
    if (left->safety_function_id != right->safety_function_id) {
        return (left->safety_function_id < right->safety_function_id) ? -1 : 1;
    }
    return 0;
}

/*
 * 函数用途：校验 Profile 键、固定长度、回调和静态时序的内部一致性。
 * 调用场景：摘要计算、注册表查找和生产准入校验的公共前置步骤。
 * 关键约束：这里只验证结构完整性，不把候选结构提升为生产可用契约。
 */
static SensorSafeResult SensorSafeProfile_ValidateStructure(
    const SensorSafeProfileContract *contract)
{
    const SensorSafeProfileTiming *timing;

    if (contract == NULL) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    /* 结构不完整时无法确定解码、时序或准入语义，候选契约也必须先失败关闭。 */
    if ((contract->key.sensor_type == 0U) || (contract->key.sensor_type >= 0xF0U) ||
        (contract->key.profile_id == 0U) || (contract->key.profile_version == 0U) ||
        (contract->key.safety_function_id == 0U) || (contract->payload_len == 0U) ||
        (contract->payload_len > SENSOR_SAFE_MAX_PROFILE_PAYLOAD_LEN) ||
        (contract->required_field_mask == 0U) || (contract->name == NULL) ||
        (contract->decode_payload == NULL) || (contract->production_admitted > 1U) ||
        ((contract->whole_frame_reject_diag_mask &
          (uint16_t)(~SENSOR_SAFE_DIAG_ALLOWED_MASK)) != 0U) ||
        ((contract->admission_evidence &
          (uint32_t)(~SENSOR_SAFE_ADMISSION_REQUIRED_MASK)) != 0U)) {
        return SENSOR_SAFE_BAD_PROFILE;
    }
    timing = &contract->timing;
    if ((timing->report_period_ms == 0U) ||
        (timing->min_inter_report_ms == 0U) ||
        (timing->max_inter_report_ms == 0U) ||
        (timing->first_report_timeout_ms == 0U) ||
        (timing->stop_window_ms == 0U) ||
        (timing->bus_idle_guard_ms == 0U) ||
        (timing->silence_confirm_ms == 0U) ||
        (timing->max_data_age_ms == 0U) ||
        (timing->min_inter_report_ms > timing->report_period_ms) ||
        (timing->report_period_ms > timing->max_inter_report_ms)) {
        return SENSOR_SAFE_BAD_PROFILE;
    }
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：返回当前固件内置的全部候选和生产 Profile 契约。
 * 调用场景：精确查找、目录摘要和诊断枚举 Profile 时调用。
 * 关键约束：返回只读静态表；条目数量只通过输出参数提供，不授予生产使用权。
 */
const SensorSafeProfileContract *SensorSafeProfile_GetRegistry(size_t *entry_count)
{
    return SensorSafeProfileDm4_GetContracts(entry_count);
}

/*
 * 函数用途：按四元组精确查找 Profile，并按需执行生产准入门禁。
 * 调用场景：HELLO 目录核对、START 建流和运行帧解析前调用。
 * 关键约束：重复键、未知键或契约自检失败均不返回条目指针。
 */
SensorSafeResult SensorSafeProfile_Lookup(const SensorSafeProfileKey *key,
                                              uint8_t require_production_admission,
                                              const SensorSafeProfileContract **contract)
{
    const SensorSafeProfileContract *registry;
    const SensorSafeProfileContract *match = NULL;
    size_t count = 0U;
    size_t index;

    if ((key == NULL) || (contract == NULL) || (require_production_admission > 1U)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    *contract = NULL;
    registry = SensorSafeProfile_GetRegistry(&count);
    /* 重复键会让同一线标识映射到多个语义，必须按注册表错误处理。 */
    for (index = 0U; index < count; index++) {
        if (SensorSafeProfile_KeyEquals(key, &registry[index].key) != 0U) {
            if (match != NULL) {
                return SENSOR_SAFE_BAD_PROFILE;
            }
            match = &registry[index];
        }
    }
    if (match == NULL) {
        return SENSOR_SAFE_BAD_PROFILE;
    }
    /* 查到条目后仍需按调用场景重新校验，不能把注册表存在等同于可生产使用。 */
    {
        SensorSafeResult result = SensorSafeProfile_ValidateContract(
            match,
            require_production_admission);
        if (result != SENSOR_SAFE_OK) {
            return result;
        }
    }
    *contract = match;
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：校验 Profile 结构、摘要一致性和可选的生产准入条件。
 * 调用场景：查找、目录生成、START 和载荷解析前调用。
 * 关键约束：生产路径必须具备全部准入证据；结构可解析不能替代生产准入。
 */
SensorSafeResult SensorSafeProfile_ValidateContract(
    const SensorSafeProfileContract *contract,
    uint8_t require_production_admission)
{
    SensorSafeResult result;
    uint32_t calculated_crc = 0U;

    if (require_production_admission > 1U) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    result = SensorSafeProfile_ValidateStructure(contract);
    if (result != SENSOR_SAFE_OK) {
        return result;
    }
    /* 只要声明了摘要或生产准入，就必须重算并精确匹配冻结配置身份。 */
    if ((contract->profile_config_crc32 != 0U) ||
        (contract->production_admitted != 0U)) {
        result = SensorSafeProfile_CalculateConfigCrc(contract, &calculated_crc);
        if (result != SENSOR_SAFE_OK) {
            return result;
        }
        if (calculated_crc != contract->profile_config_crc32) {
            return SENSOR_SAFE_BAD_PROFILE_CONFIG;
        }
    }
    if (require_production_admission == 0U) {
        return SENSOR_SAFE_OK;
    }
    /* 生产路径要求全部证据齐备；候选条目即使可解析也不能放行。 */
    if ((contract->production_admitted == 0U) ||
        ((contract->admission_evidence & SENSOR_SAFE_ADMISSION_REQUIRED_MASK) !=
         SENSOR_SAFE_ADMISSION_REQUIRED_MASK) ||
        (contract->max_sample_counter_delta == 0U) ||
        (contract->safety_param_manifest_version == 0U)) {
        return SENSOR_SAFE_PROFILE_NOT_ADMITTED;
    }
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：按协议规定的 28 字节规范化序列计算 Profile 配置摘要。
 * 调用场景：验证冻结契约或生成 HELLO、START 使用的配置身份时。
 * 关键约束：逐字段编码后计算 CRC，禁止直接对含填充的结构体内存求值。
 */
SensorSafeResult SensorSafeProfile_CalculateConfigCrc(
    const SensorSafeProfileContract *contract,
    uint32_t *profile_config_crc32)
{
    uint8_t input[SENSOR_SAFE_PROFILE_CONFIG_INPUT_LEN];
    SensorSafeResult result;

    if ((contract == NULL) || (profile_config_crc32 == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    result = SensorSafeProfile_ValidateStructure(contract);
    if (result != SENSOR_SAFE_OK) {
        return result;
    }
    (void)memset(input, 0, sizeof(input));
    input[0] = SENSOR_SAFE_WIRE_FORMAT_VERSION;
    input[1] = contract->key.sensor_type;
    input[2] = contract->key.profile_id;
    input[3] = contract->key.profile_version;
    input[4] = contract->key.safety_function_id;
    input[5] = contract->payload_len;
    SensorSafeProfile_WriteU16(&input[6], contract->required_field_mask);
    SensorSafeProfile_WriteU16(&input[8], contract->timing.report_period_ms);
    SensorSafeProfile_WriteU16(&input[10], contract->timing.min_inter_report_ms);
    SensorSafeProfile_WriteU16(&input[12], contract->timing.max_inter_report_ms);
    SensorSafeProfile_WriteU16(&input[14], contract->timing.first_report_timeout_ms);
    SensorSafeProfile_WriteU16(&input[16], contract->timing.stop_window_ms);
    SensorSafeProfile_WriteU16(&input[18], contract->timing.bus_idle_guard_ms);
    SensorSafeProfile_WriteU16(&input[20], contract->timing.silence_confirm_ms);
    SensorSafeProfile_WriteU16(&input[22], contract->timing.max_data_age_ms);
    SensorSafeProfile_WriteU32(&input[24], contract->profile_contract_crc32);
    *profile_config_crc32 = SensorSafeCrc32c_Calculate(input, sizeof(input));
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：计算指定传感器类型已准入 Profile 的规范化目录摘要。
 * 调用场景：HELLO 目录身份生成和本地目录一致性检查时调用。
 * 关键约束：注册表必须严格有序；候选条目明确排除，生产条目须再次通过准入校验。
 */
SensorSafeResult SensorSafeProfile_CalculateCatalogCrc(uint8_t sensor_type,
                                                          uint32_t *profile_catalog_crc32,
                                                          uint16_t *entry_count)
{
    uint8_t input[SENSOR_SAFE_PROFILE_CATALOG_MAX_BYTES];
    const SensorSafeProfileContract *registry;
    const SensorSafeProfileContract *previous = NULL;
    size_t registry_count = 0U;
    size_t input_len = 4U;
    size_t index;
    uint16_t matched_count = 0U;

    if ((profile_catalog_crc32 == NULL) || (entry_count == NULL) ||
        (sensor_type == 0U) || (sensor_type >= 0xF0U)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    registry = SensorSafeProfile_GetRegistry(&registry_count);
    /* 固定缓冲区容量是目录上限，超出时不能截断条目后继续计算摘要。 */
    if (registry_count > SENSOR_SAFE_PROFILE_MAX_REGISTRY_ENTRIES) {
        return SENSOR_SAFE_BAD_PROFILE;
    }
    (void)memset(input, 0, sizeof(input));
    SensorSafeProfile_WriteU16(&input[0], SENSOR_SAFE_PROFILE_CATALOG_VERSION);
    for (index = 0U; index < registry_count; index++) {
        const SensorSafeProfileContract *current = &registry[index];
        uint8_t *entry;

        /* 严格递增同时排除重复键，确保双方规范化目录字节序列唯一。 */
        if ((previous != NULL) &&
            (SensorSafeProfile_CompareKey(&previous->key, &current->key) >= 0)) {
            return SENSOR_SAFE_BAD_PROFILE;
        }
        previous = current;
        /* 未准入候选条目不得进入 HELLO 使用的生产目录身份。 */
        if ((current->key.sensor_type != sensor_type) ||
            (current->production_admitted == 0U)) {
            continue;
        }
        if (SensorSafeProfile_ValidateContract(current, 1U) != SENSOR_SAFE_OK) {
            return SENSOR_SAFE_PROFILE_NOT_ADMITTED;
        }
        entry = &input[input_len];
        entry[0] = current->key.sensor_type;
        entry[1] = current->key.profile_id;
        entry[2] = current->key.profile_version;
        entry[3] = current->payload_len;
        entry[4] = current->key.safety_function_id;
        entry[5] = 0U;
        SensorSafeProfile_WriteU16(&entry[6], current->required_field_mask);
        SensorSafeProfile_WriteU32(&entry[8], current->profile_config_crc32);
        input_len += SENSOR_SAFE_PROFILE_CATALOG_ENTRY_LEN;
        matched_count++;
    }
    SensorSafeProfile_WriteU16(&input[2], matched_count);
    *profile_catalog_crc32 = SensorSafeCrc32c_Calculate(input, input_len);
    *entry_count = matched_count;
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：通过已查得的契约执行固定长度 Profile 负载解析。
 * 调用场景：运行帧公共层通过后，把原始负载交给具体 Profile 解码器时。
 * 关键约束：契约须先自检且长度精确匹配，失败时不得生成部分业务对象。
 */
SensorSafeResult SensorSafeProfile_DecodePayload(
    const SensorSafeProfileContract *contract,
    const uint8_t *payload,
    size_t payload_len,
    void *decoded_payload,
    size_t decoded_size)
{
    SensorSafeResult result;

    if ((contract == NULL) || (payload == NULL) || (decoded_payload == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    result = SensorSafeProfile_ValidateContract(contract, 0U);
    if (result != SENSOR_SAFE_OK) {
        return result;
    }
    if (payload_len != contract->payload_len) {
        return SENSOR_SAFE_BAD_LENGTH;
    }
    return contract->decode_payload(payload, payload_len, decoded_payload, decoded_size);
}
