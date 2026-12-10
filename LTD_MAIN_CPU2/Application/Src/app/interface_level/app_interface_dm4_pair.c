/* DM4 V6.32 真实端点只读配对，结果由安全 HELLO 和 START 再次核验。 */
#include "app_interface_dm4_pair.h"
#include "Protocols/Dm4/V4/multiparam_v4_communication.h"
#include "Protocols/SensorSafe/Core/sensor_safe_crc32c.h"
#include "Protocols/SensorSafe/Profiles/sensor_safe_profile_dm4.h"
#include "system_parameter.h"
#include <stdio.h>

/* 小端写入SSP1参数位型与设备身份；目标宽度由对应固定字段给出。 */
static void Pair_WriteLe(uint8_t *bytes, size_t length, uint64_t value)
{
    size_t index;
    for (index = 0U; index < length; ++index) { bytes[index] = (uint8_t)(value >> (8U * index)); }
}

/* 借现有普通V4读回，不写参数；DM4稍后用自己的已提交快照独立比较。 */
SensorSafeResult AppInterfaceDm4Pair_ReadV632Endpoint(
    SensorSafeEndpointConfig *endpoint, SensorSafeProfileContract *out_profile)
{
    static const uint8_t parameters[] = {68U, 71U, 124U, 125U, 130U, 153U, 154U,
        155U, 156U, 157U, 158U, 159U, 160U};
    static const uint8_t parameter_types[] = {5U, 6U, 6U, 6U, 6U, 5U, 5U,
        6U, 6U, 6U, 6U, 6U, 6U};
    uint8_t ssp1[28U + 12U * sizeof(parameters)] = {
        'S', 'S', 'P', '1', 1U, SENSOR_SAFE_DM4_SENSOR_TYPE, SENSOR_SAFE_DM4_PROFILE_ID,
        SENSOR_SAFE_DM4_PROFILE_VERSION, SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER, 0U, 1U, 0U,
        sizeof(parameters)
    };
    SensorSafeProfileContract profile;
    uint32_t version = 0U, address = 0U, sensor_number = 0U, status = 0U, raw = 0U;
    uint32_t result;
    uint64_t device_id;
    size_t i;
    if (endpoint == NULL || out_profile == NULL) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    if (MULTIPARAM_V4_ReadParamRaw(0U, &version) != NO_ERROR ||
        MULTIPARAM_V4_ReadParamRaw(66U, &address) != NO_ERROR ||
        MULTIPARAM_V4_ReadParamRaw(67U, &sensor_number) != NO_ERROR ||
        MULTIPARAM_V4_ReadParamRaw(2U, &status) != NO_ERROR) {
        printf("SSB632 V4 版本/地址/编号/状态读取失败\r\n");
        return SENSOR_SAFE_STATE_ERROR;
    }
    if (version != UINT32_C(0x40CA3D71) || address <= SENSOR_SAFE_CPU2_ADDRESS ||
        address >= 0xFFU || sensor_number == 0U || sensor_number == UINT32_MAX) {
        printf("SSB632 V4版本=%08lX 地址=%lu 编号=%lu，绑定不匹配\r\n",
            (unsigned long)version, (unsigned long)address, (unsigned long)sensor_number);
        return SENSOR_SAFE_IDENTITY_CONFLICT;
    }
    device_id = UINT64_C(0x444D340100000000) | sensor_number;
    if (SensorSafeProfileDm4_BuildV632Contract(SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER, &profile) != SENSOR_SAFE_OK) {
        return SENSOR_SAFE_BAD_PROFILE_CONFIG;
    }
    Pair_WriteLe(&ssp1[16], 4U, profile.profile_contract_crc32);
    Pair_WriteLe(&ssp1[20], 8U, device_id);
    for (i = 0U; i < sizeof(parameters); ++i) {
        uint8_t *record = &ssp1[28U + 12U * i];
        if (HasEffectiveCommandSwitchRequest()) { return SENSOR_SAFE_BUSY; }
        result = MULTIPARAM_V4_ReadParamRaw(parameters[i], &raw);
        if (result != NO_ERROR) {
            printf("SSB632 R%u 读取失败=0x%08lX\r\n", (unsigned int)parameters[i], (unsigned long)result);
            return SENSOR_SAFE_BAD_SAFETY_PARAM;
        }
        if (parameter_types[i] == 6U) {
            if ((raw & UINT32_C(0x7F800000)) == UINT32_C(0x7F800000)) { return SENSOR_SAFE_BAD_SAFETY_PARAM; }
            if (raw == UINT32_C(0x80000000)) { raw = 0U; }
        } else if ((parameters[i] == 68U && (raw == 0U || raw > 60U)) ||
                   (parameters[i] == 153U && raw > 1U) || (parameters[i] == 154U && raw > 4095U)) {
            return SENSOR_SAFE_BAD_SAFETY_PARAM;
        }
        record[0] = parameters[i];
        record[4] = parameter_types[i];
        record[5] = 1U;
        Pair_WriteLe(&record[8], 4U, raw);
    }
    *endpoint = (SensorSafeEndpointConfig){
        .address = (uint8_t)address,
        .sensor_type = profile.key.sensor_type,
        .device_id = device_id,
        .profile_key = profile.key,
        .profile_config_crc32 = profile.profile_config_crc32,
        .safety_param_crc32 = SensorSafeCrc32c_Calculate(ssp1, sizeof(ssp1)),
        .wire_format_version = SENSOR_SAFE_SSC1_WIRE_VERSION
    };
    *out_profile = profile;
    printf("SSB632 绑定 地址=%u R02=0x%08lX 功能=2 参数=13 配置CRC=0x%08lX 参数CRC=0x%08lX\r\n",
        (unsigned int)endpoint->address, (unsigned long)status,
        (unsigned long)endpoint->profile_config_crc32, (unsigned long)endpoint->safety_param_crc32);
    return SENSOR_SAFE_OK;
}
