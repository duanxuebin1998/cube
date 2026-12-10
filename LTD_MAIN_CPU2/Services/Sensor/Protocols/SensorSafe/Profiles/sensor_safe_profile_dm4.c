/*
 * 模块职责：实现 DM4_RUNTIME 候选 Profile 的固定负载编解码和必需字段门禁。
 * 候选边界：只实现协议已经定义的线布局，不为尚未冻结的范围、阈值和诊断矩阵填入生产值。
 * 准入约束：两个 DM4 契约的 production_admitted 固定为 0，生产 START 必须失败关闭。
 */
#include "Profiles/sensor_safe_profile_dm4.h"

#include <limits.h>
#include <string.h>

#include "Profiles/sensor_safe_profile.h"
#include "../../Dm4/dm4_status.h"

/*
 * 函数用途：按小端读取 DM4 负载中的 16 位无符号整数。
 * 调用场景：固定 44 字节 Profile 负载逐字段解码。
 * 关键约束：调用方保证至少有两个可读字节，禁止未对齐指针强制转换。
 */
static uint16_t SensorSafeProfileDm4_ReadU16(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8U));
}

/*
 * 函数用途：按小端读取 DM4 负载中的 32 位无符号整数。
 * 调用场景：固定 44 字节 Profile 负载逐字段解码。
 * 关键约束：调用方保证至少有四个可读字节，结果不执行业务范围判断。
 */
static uint32_t SensorSafeProfileDm4_ReadU32(const uint8_t *data)
{
    return (uint32_t)data[0] |
           ((uint32_t)data[1] << 8U) |
           ((uint32_t)data[2] << 16U) |
           ((uint32_t)data[3] << 24U);
}

/*
 * 函数用途：按二进制补码规则还原 16 位有符号线值。
 * 调用场景：解码温度和双轴角度等有符号 DM4 字段。
 * 关键约束：显式处理负数，避免依赖超范围无符号到有符号转换的实现行为。
 */
static int16_t SensorSafeProfileDm4_ReadI16(const uint8_t *data)
{
    uint16_t raw = SensorSafeProfileDm4_ReadU16(data);

    if (raw <= (uint16_t)INT16_MAX) {
        return (int16_t)raw;
    }
    return (int16_t)(-1 - ((int32_t)UINT16_MAX - (int32_t)raw));
}

/*
 * 函数用途：按二进制补码规则还原 32 位有符号线值。
 * 调用场景：解码零点、电密度和黏度等有符号 DM4 字段。
 * 关键约束：显式处理负数，避免依赖超范围无符号到有符号转换的实现行为。
 */
static int32_t SensorSafeProfileDm4_ReadI32(const uint8_t *data)
{
    uint32_t raw = SensorSafeProfileDm4_ReadU32(data);

    if (raw <= (uint32_t)INT32_MAX) {
        return (int32_t)raw;
    }
    const uint32_t negative_magnitude = UINT32_MAX - raw;
    return (int32_t)(-1LL - (int64_t)negative_magnitude);
}

/*
 * 函数用途：按小端写入 DM4 负载中的 16 位字段。
 * 调用场景：固定 44 字节 Profile 负载逐字段编码。
 * 关键约束：调用方保证至少有两个可写字节，符号字段由调用方显式转换线值。
 */
static void SensorSafeProfileDm4_WriteU16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)(value & 0xFFU);
    data[1] = (uint8_t)(value >> 8U);
}

/*
 * 函数用途：按小端写入 DM4 负载中的 32 位字段。
 * 调用场景：固定 44 字节 Profile 负载逐字段编码。
 * 关键约束：调用方保证至少有四个可写字节，输出固定为协议小端序。
 */
static void SensorSafeProfileDm4_WriteU32(uint8_t *data, uint32_t value)
{
    data[0] = (uint8_t)(value & 0xFFU);
    data[1] = (uint8_t)((value >> 8U) & 0xFFU);
    data[2] = (uint8_t)((value >> 16U) & 0xFFU);
    data[3] = (uint8_t)(value >> 24U);
}



/*
 * 函数用途：返回 DM4 的两个候选安全功能契约。
 * 调用场景：通用 Profile 注册表枚举 DM4 候选条目时调用。
 * 关键约束：返回只读静态表；当前 production_admitted 固定为零。
 */
const SensorSafeProfileContract *SensorSafeProfileDm4_GetContracts(size_t *entry_count)
{
    /* DM4 当前只保留候选结构，所有生产准入相关值显式保持未冻结状态。 */
    static const SensorSafeProfileContract g_sensor_safe_dm4_contracts[] = {
        {
            .key = {
                SENSOR_SAFE_DM4_SENSOR_TYPE,
                SENSOR_SAFE_DM4_PROFILE_ID,
                SENSOR_SAFE_DM4_PROFILE_VERSION,
                SENSOR_SAFE_DM4_FUNCTION_DENSITY_VISCOSITY
            },
            .payload_len = SENSOR_SAFE_DM4_PAYLOAD_LEN,
            .required_field_mask = SENSOR_SAFE_DM4_DENSITY_REQUIRED_MASK,
            .timing = {500U, 450U, 550U, 150U, 150U, 5U, 700U, 750U},
            .max_sample_counter_delta = 0U,
            .profile_contract_crc32 = 0U,
            .profile_config_crc32 = 0U,
            .whole_frame_reject_diag_mask = 0U,
            .safety_param_manifest_version = 0U,
            .admission_evidence = 0U,
            .production_admitted = 0U,
            .name = "DM4_RUNTIME_DENSITY_VISCOSITY_CANDIDATE"
        },
        {
            .key = {
                SENSOR_SAFE_DM4_SENSOR_TYPE,
                SENSOR_SAFE_DM4_PROFILE_ID,
                SENSOR_SAFE_DM4_PROFILE_VERSION,
                SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER
            },
            .payload_len = SENSOR_SAFE_DM4_PAYLOAD_LEN,
            .required_field_mask = SENSOR_SAFE_DM4_LEVEL_REQUIRED_MASK,
            .timing = {500U, 450U, 550U, 150U, 150U, 5U, 700U, 750U},
            .max_sample_counter_delta = 0U,
            .profile_contract_crc32 = 0U,
            .profile_config_crc32 = 0U,
            .whole_frame_reject_diag_mask = 0U,
            .safety_param_manifest_version = 0U,
            .admission_evidence = 0U,
            .production_admitted = 0U,
            .name = "DM4_RUNTIME_LEVEL_WATER_CANDIDATE"
        }
    };

    if (entry_count != NULL) {
        *entry_count = sizeof(g_sensor_safe_dm4_contracts) /
                       sizeof(g_sensor_safe_dm4_contracts[0]);
    }
    return g_sensor_safe_dm4_contracts;
}

/*
 * 函数用途：生成真实 V6.32 的 SSC1 规则集 2 契约。
 * 调用场景：端点配对前，为指定功能计算 28 字节配置摘要。
 * 关键约束：摘要对应该版供应商表，候选契约不取得生产资格。
 */
SensorSafeResult SensorSafeProfileDm4_BuildV632Contract(
    uint8_t function_id, SensorSafeProfileContract *out_contract)
{
    const SensorSafeProfileContract *profiles;
    size_t count = 0U;
    size_t index;

    if (out_contract == NULL) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    profiles = SensorSafeProfileDm4_GetContracts(&count);
    for (index = 0U; index < count; ++index) {
        if (profiles[index].key.safety_function_id == function_id) {
            SensorSafeProfileContract contract = profiles[index];
            SensorSafeResult result;
            contract.wire_format_version = SENSOR_SAFE_SSC1_WIRE_VERSION;
            contract.profile_contract_crc32 = SENSOR_SAFE_DM4_V632_CONTRACT_CRC32;
            contract.max_sample_counter_delta = 1U;
            contract.safety_param_manifest_version = 1U;
            contract.whole_frame_reject_diag_mask = SENSOR_SAFE_DIAG_ALLOWED_MASK;
            result = SensorSafeProfile_CalculateConfigCrc(&contract, &contract.profile_config_crc32);
            if (result == SENSOR_SAFE_OK) { *out_contract = contract; }
            return result;
        }
    }
    return SENSOR_SAFE_BAD_PROFILE;
}

#if defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)
/* 普通 Debug 的只测量联调只接受内置 V6.32 液位契约。配置摘要覆盖全部时限；
 * 其余运行门限及准入字段逐项核对，Release 直接拒绝候选通信。 */
SensorSafeResult SensorSafeProfileDm4_CheckMeasurementContract(const SensorSafeProfileContract *contract)
{
#if defined(DEBUG)
    SensorSafeProfileContract expected;
    SensorSafeResult result = SensorSafeProfile_ValidateContract(contract, 0U);
    if (result != SENSOR_SAFE_OK) { return result; }
    result = SensorSafeProfileDm4_BuildV632Contract(SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER, &expected);
    if (result != SENSOR_SAFE_OK) { return result; }
    if ((contract->wire_format_version != expected.wire_format_version) ||
        (contract->key.safety_function_id != expected.key.safety_function_id) ||
        (contract->profile_config_crc32 != expected.profile_config_crc32) ||
        (contract->max_sample_counter_delta != expected.max_sample_counter_delta) ||
        (contract->whole_frame_reject_diag_mask != expected.whole_frame_reject_diag_mask) ||
        (contract->safety_param_manifest_version != expected.safety_param_manifest_version) ||
        (contract->admission_evidence != expected.admission_evidence) ||
        (contract->production_admitted != 0U)) { return SENSOR_SAFE_BAD_PROFILE_CONFIG; }
    return SENSOR_SAFE_OK;
#else
    (void)contract;
    return SENSOR_SAFE_PROFILE_NOT_ADMITTED;
#endif
}
#endif

/*
 * 函数用途：编码 DM4 固定 44 字节 Profile 负载。
 * 调用场景：传感器端从同一采样快照生成候选运行快报时。
 * 关键约束：保留字节固定为零，有效位和质量编码非法时不得输出候选载荷。
 */
SensorSafeResult SensorSafeProfileDm4_EncodePayload(
    const SensorSafeDm4Payload *payload,
    uint8_t buffer[SENSOR_SAFE_DM4_PAYLOAD_LEN])
{
    if ((payload == NULL) || (buffer == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    /* 保留有效位或越界质量值没有冻结业务语义，编码端不得生成此类帧。 */
    if ((payload->field_valid_mask &
         (uint16_t)(~SENSOR_SAFE_DM4_FIELD_ALLOWED_MASK)) != 0U) {
        return SENSOR_SAFE_BAD_RESERVED;
    }
    if (payload->signal_quality > 100U) {
        return SENSOR_SAFE_DATA_INVALID;
    }

    (void)memset(buffer, 0, SENSOR_SAFE_DM4_PAYLOAD_LEN);
    SensorSafeProfileDm4_WriteU16(
        &buffer[SENSOR_SAFE_DM4_OFFSET_FIELD_VALID_MASK],
        payload->field_valid_mask);
    buffer[SENSOR_SAFE_DM4_OFFSET_SIGNAL_QUALITY] = payload->signal_quality;
    SensorSafeProfileDm4_WriteU16(
        &buffer[SENSOR_SAFE_DM4_OFFSET_SOFTWARE_VERSION],
        payload->software_version_x100);
    SensorSafeProfileDm4_WriteU16(
        &buffer[SENSOR_SAFE_DM4_OFFSET_STORAGE_VERSION],
        payload->storage_version_x100);
    SensorSafeProfileDm4_WriteU32(&buffer[SENSOR_SAFE_DM4_OFFSET_STATUS_RAW],
                                    payload->dm4_status_raw);
    SensorSafeProfileDm4_WriteU32(&buffer[SENSOR_SAFE_DM4_OFFSET_MAGNETIC_ZERO],
                                    (uint32_t)payload->magnetic_zero_mv);
    SensorSafeProfileDm4_WriteU32(&buffer[SENSOR_SAFE_DM4_OFFSET_LEVEL_FREQUENCY],
                                    payload->level_frequency_hz_x1000);
    SensorSafeProfileDm4_WriteU32(
        &buffer[SENSOR_SAFE_DM4_OFFSET_WATER_CAPACITANCE],
        (uint32_t)payload->water_capacitance_pf_x1000);
    SensorSafeProfileDm4_WriteU16(&buffer[SENSOR_SAFE_DM4_OFFSET_TEMPERATURE],
                                    (uint16_t)payload->temperature_c_x100);
    SensorSafeProfileDm4_WriteU32(&buffer[SENSOR_SAFE_DM4_OFFSET_DENSITY],
                                    (uint32_t)payload->density_kg_m3_x100);
    SensorSafeProfileDm4_WriteU32(
        &buffer[SENSOR_SAFE_DM4_OFFSET_DYNAMIC_VISCOSITY],
        (uint32_t)payload->dynamic_viscosity_cp_x100);
    SensorSafeProfileDm4_WriteU32(
        &buffer[SENSOR_SAFE_DM4_OFFSET_KINEMATIC_VISCOSITY],
        (uint32_t)payload->kinematic_viscosity_cst_x100);
    SensorSafeProfileDm4_WriteU16(&buffer[SENSOR_SAFE_DM4_OFFSET_SUPPLY_VOLTAGE],
                                    payload->supply_voltage_mv);
    SensorSafeProfileDm4_WriteU16(&buffer[SENSOR_SAFE_DM4_OFFSET_ANGLE_X],
                                    (uint16_t)payload->angle_x_deg_x100);
    SensorSafeProfileDm4_WriteU16(&buffer[SENSOR_SAFE_DM4_OFFSET_ANGLE_Y],
                                    (uint16_t)payload->angle_y_deg_x100);
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：解码 DM4 固定负载并检查线布局约束。
 * 调用场景：运行帧公共校验通过且契约键匹配 DM4 后调用。
 * 关键约束：长度、保留字节、有效位和质量编码任一非法都拒绝整项负载。
 */
SensorSafeResult SensorSafeProfileDm4_DecodePayload(const uint8_t *buffer,
                                                        size_t payload_len,
                                                        SensorSafeDm4Payload *payload)
{
    uint16_t field_valid_mask;

    if ((buffer == NULL) || (payload == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if (payload_len != SENSOR_SAFE_DM4_PAYLOAD_LEN) {
        return SENSOR_SAFE_BAD_LENGTH;
    }
    /* 保留字节、未知有效位和越界质量值任一出现都拒绝整项 DM4 负载。 */
    if (buffer[SENSOR_SAFE_DM4_OFFSET_RESERVED0] != 0U) {
        return SENSOR_SAFE_BAD_RESERVED;
    }
    field_valid_mask = SensorSafeProfileDm4_ReadU16(
        &buffer[SENSOR_SAFE_DM4_OFFSET_FIELD_VALID_MASK]);
    if ((field_valid_mask & (uint16_t)(~SENSOR_SAFE_DM4_FIELD_ALLOWED_MASK)) != 0U) {
        return SENSOR_SAFE_BAD_RESERVED;
    }
    if (buffer[SENSOR_SAFE_DM4_OFFSET_SIGNAL_QUALITY] > 100U) {
        return SENSOR_SAFE_DATA_INVALID;
    }

    payload->field_valid_mask = field_valid_mask;
    payload->signal_quality = buffer[SENSOR_SAFE_DM4_OFFSET_SIGNAL_QUALITY];
    payload->software_version_x100 = SensorSafeProfileDm4_ReadU16(
        &buffer[SENSOR_SAFE_DM4_OFFSET_SOFTWARE_VERSION]);
    payload->storage_version_x100 = SensorSafeProfileDm4_ReadU16(
        &buffer[SENSOR_SAFE_DM4_OFFSET_STORAGE_VERSION]);
    payload->dm4_status_raw = SensorSafeProfileDm4_ReadU32(
        &buffer[SENSOR_SAFE_DM4_OFFSET_STATUS_RAW]);
    payload->magnetic_zero_mv = SensorSafeProfileDm4_ReadI32(
        &buffer[SENSOR_SAFE_DM4_OFFSET_MAGNETIC_ZERO]);
    payload->level_frequency_hz_x1000 = SensorSafeProfileDm4_ReadU32(
        &buffer[SENSOR_SAFE_DM4_OFFSET_LEVEL_FREQUENCY]);
    payload->water_capacitance_pf_x1000 = SensorSafeProfileDm4_ReadI32(
        &buffer[SENSOR_SAFE_DM4_OFFSET_WATER_CAPACITANCE]);
    payload->temperature_c_x100 = SensorSafeProfileDm4_ReadI16(
        &buffer[SENSOR_SAFE_DM4_OFFSET_TEMPERATURE]);
    payload->density_kg_m3_x100 = SensorSafeProfileDm4_ReadI32(
        &buffer[SENSOR_SAFE_DM4_OFFSET_DENSITY]);
    payload->dynamic_viscosity_cp_x100 = SensorSafeProfileDm4_ReadI32(
        &buffer[SENSOR_SAFE_DM4_OFFSET_DYNAMIC_VISCOSITY]);
    payload->kinematic_viscosity_cst_x100 = SensorSafeProfileDm4_ReadI32(
        &buffer[SENSOR_SAFE_DM4_OFFSET_KINEMATIC_VISCOSITY]);
    payload->supply_voltage_mv = SensorSafeProfileDm4_ReadU16(
        &buffer[SENSOR_SAFE_DM4_OFFSET_SUPPLY_VOLTAGE]);
    payload->angle_x_deg_x100 = SensorSafeProfileDm4_ReadI16(
        &buffer[SENSOR_SAFE_DM4_OFFSET_ANGLE_X]);
    payload->angle_y_deg_x100 = SensorSafeProfileDm4_ReadI16(
        &buffer[SENSOR_SAFE_DM4_OFFSET_ANGLE_Y]);
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：按2026.10.24版R02统一撤销字段并生成公共诊断。
 * 调用场景：对端编码前使用，CPU2核对器也复用本计算。
 * 关键约束：不恢复被调用方清除的位；读后清零的新值提示不替代安全样本计数。
 */
SensorSafeResult SensorSafeProfileDm4_ApplyStatus(
    SensorSafeDm4Payload *payload, uint8_t safety_function_id,
    uint16_t *safety_status, uint16_t *safety_diag)
{
    static const uint16_t diagnostic_codes[4] = {
        0U, SENSOR_SAFE_DIAG_INTERNAL_COMM_ERROR,
        SENSOR_SAFE_DIAG_SAMPLE_STALE, SENSOR_SAFE_DIAG_ACQUISITION_CHAIN_ERROR
    };
    uint32_t raw;
    uint32_t expected_mode;
    uint16_t required_fields;
    uint16_t invalid_fields = 0U;
    uint8_t diagnostic;

    if ((payload == NULL) || (safety_status == NULL) || (safety_diag == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if (safety_function_id == SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER) {
        expected_mode = DM4_STATUS_MODE_LEVEL;
        required_fields = SENSOR_SAFE_DM4_LEVEL_REQUIRED_MASK;
    } else if (safety_function_id == SENSOR_SAFE_DM4_FUNCTION_DENSITY_VISCOSITY) {
        expected_mode = DM4_STATUS_MODE_DENSITY;
        required_fields = SENSOR_SAFE_DM4_DENSITY_REQUIRED_MASK;
    } else {
        return SENSOR_SAFE_BAD_PROFILE;
    }
    raw = payload->dm4_status_raw;
    if ((raw & DM4_STATUS_MODE_MASK) != expected_mode) {
        invalid_fields |= (uint16_t)(1U << 2U);
        *safety_status &= (uint16_t)(~SENSOR_SAFE_STATUS_MODE_MATCH);
        *safety_diag |= SENSOR_SAFE_DIAG_MODE_OR_STATE_INVALID;
    }
    if ((raw & DM4_STATUS_MAGNETIC_ZERO_ENABLED) == 0U) {
        invalid_fields |= (uint16_t)(1U << 3U);
    }
    /* 测水关闭时源表允许诊断01：只撤销水电容，不虚构通信故障。 */
    if ((raw & DM4_STATUS_WATER_ENABLED) == 0U) {
        invalid_fields |= (uint16_t)(1U << 5U);
    } else {
        diagnostic = (uint8_t)((raw & MULTIPARAM_V4_STATUS_WATER_ABNORMAL) >> 14U);
        if (diagnostic != 0U) {
            invalid_fields |= (uint16_t)(1U << 5U);
            *safety_diag |= diagnostic_codes[diagnostic];
        }
    }
    diagnostic = (uint8_t)((raw & MULTIPARAM_V4_STATUS_GYRO_ABNORMAL) >> 12U);
    if (diagnostic != 0U) {
        invalid_fields |= (uint16_t)0x1800U;
        *safety_diag |= diagnostic_codes[diagnostic];
    }
    /* 液位环路诊断不扩展为密度功能的新拒绝条件。 */
    if ((expected_mode == DM4_STATUS_MODE_LEVEL) &&
        ((raw & MULTIPARAM_V4_STATUS_LOOP_ABNORMAL) != 0U)) {
        invalid_fields |= (uint16_t)(1U << 4U);
        *safety_diag |= SENSOR_SAFE_DIAG_ACQUISITION_CHAIN_ERROR;
    }
    if ((raw & MULTIPARAM_V4_STATUS_VOLTAGE_ABNORMAL) != 0U) {
        invalid_fields |= (uint16_t)0x0400U;
        *safety_diag |= SENSOR_SAFE_DIAG_POWER_INVALID;
    }
    payload->field_valid_mask &= (uint16_t)(~invalid_fields);
    if ((payload->field_valid_mask & required_fields) != required_fields) {
        *safety_status &= (uint16_t)(~(SENSOR_SAFE_STATUS_DATA_VALID |
                                       SENSOR_SAFE_STATUS_MEASURE_STABLE));
    }
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：在副本上重用状态映射，拒绝模式错误和声称仍有效的故障字段。
 * 调用场景：服务验收和最终复合输入投影；不读取串口或改变收到的对象。
 * 关键约束：字段已正确撤销时仍由原必需字段规则决定能否用于该功能。
 */
SensorSafeResult SensorSafeProfileDm4_CheckStatus(
    const SensorSafeDm4Payload *payload, uint8_t safety_function_id)
{
    SensorSafeDm4Payload projected;
    uint16_t status = SENSOR_SAFE_STATUS_ALLOWED_MASK;
    uint16_t diagnostic = 0U;
    SensorSafeResult result;

    if (payload == NULL) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    projected = *payload;
    result = SensorSafeProfileDm4_ApplyStatus(&projected, safety_function_id,
                                             &status, &diagnostic);
    if (result != SENSOR_SAFE_OK) { return result; }
    if ((status & SENSOR_SAFE_STATUS_MODE_MATCH) == 0U) {
        return SENSOR_SAFE_BAD_STATUS;
    }
    return (projected.field_valid_mask == payload->field_valid_mask)
               ? SENSOR_SAFE_OK : SENSOR_SAFE_DATA_INVALID;
}

/*
 * 函数用途：按已选线格式核对 R02 的字段有效性。
 * 调用场景：SSC1 快报验收及后续业务投影。
 * 关键约束：SSC1 环路 01 保留第一路频率，仅调整验证副本。
 */
SensorSafeResult SensorSafeProfileDm4_CheckStatusForFormat(
    const SensorSafeDm4Payload *payload, uint8_t function_id, uint8_t wire_format_version)
{
    const uint32_t second_loop_high = UINT32_C(1) << 16U;
    if ((payload != NULL) && (wire_format_version == SENSOR_SAFE_SSC1_WIRE_VERSION) &&
        ((payload->dm4_status_raw & MULTIPARAM_V4_STATUS_LOOP_ABNORMAL) == second_loop_high)) {
        SensorSafeDm4Payload validation = *payload;
        validation.dm4_status_raw &= ~second_loop_high;
        return SensorSafeProfileDm4_CheckStatus(&validation, function_id);
    }
    return SensorSafeProfileDm4_CheckStatus(payload, function_id);
}

/*
 * 函数用途：检查当前 DM4 安全功能的必需字段和可选生产准入条件。
 * 调用场景：DM4 载荷解码后、向业务层发布测量快照之前调用。
 * 关键约束：契约键、生产准入和必需有效位必须同时满足，缺项时整帧失败关闭。
 */
SensorSafeResult SensorSafeProfileDm4_CheckRequiredFields(
    const SensorSafeProfileContract *contract,
    const SensorSafeDm4Payload *payload,
    uint8_t require_production_admission)
{
    SensorSafeResult result;

    if ((contract == NULL) || (payload == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    /* 必须先通过契约及可选生产准入，再采用其中的必需字段掩码。 */
    result = SensorSafeProfile_ValidateContract(contract,
                                                  require_production_admission);
    if (result != SENSOR_SAFE_OK) {
        return result;
    }
    if ((contract->key.sensor_type != SENSOR_SAFE_DM4_SENSOR_TYPE) ||
        (contract->key.profile_id != SENSOR_SAFE_DM4_PROFILE_ID) ||
        (contract->key.profile_version != SENSOR_SAFE_DM4_PROFILE_VERSION)) {
        return SENSOR_SAFE_BAD_PROFILE;
    }
    result = SensorSafeProfileDm4_CheckStatusForFormat(
        payload, contract->key.safety_function_id, contract->wire_format_version);
    if (result != SENSOR_SAFE_OK) { return result; }
    /* 规则集 2 的合格快报质量为 100；缺必需字段或质量不足均拒绝。 */
    if (((payload->field_valid_mask & contract->required_field_mask) !=
         contract->required_field_mask) ||
        ((contract->wire_format_version == SENSOR_SAFE_SSC1_WIRE_VERSION) &&
         (payload->signal_quality != 100U))) {
        return SENSOR_SAFE_DATA_INVALID;
    }
    return SENSOR_SAFE_OK;
}
