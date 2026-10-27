/* 测试职责：用真实Profile和帧实现验证新版DM4参考值及R02字段规则，不授予生产资格。 */
#include "Core/sensor_safe_frame.h"
#include "Profiles/sensor_safe_profile.h"
#include "Profiles/sensor_safe_profile_dm4.h"
#include "../../Services/Sensor/Protocols/Dm4/dm4_status.h"

#include <stdio.h>
#include <string.h>

static unsigned int checks;
#define CHECK(condition) do { ++checks; if (!(condition)) { \
    (void)fprintf(stderr, "FAIL line=%u condition=%s\n", (unsigned int)__LINE__, #condition); \
    return 1; } } while (0)

/* 构造明确的新协议健康样本；新数据提示不替代安全序号或年龄证据。 */
static void InitPayload(SensorSafeDm4Payload *payload, uint8_t function)
{
    (void)memset(payload, 0, sizeof(*payload));
    payload->field_valid_mask = 0x1FFFU;
    payload->signal_quality = 95U;
    payload->software_version_x100 = 420U;
    payload->storage_version_x100 = 400U;
    payload->dm4_status_raw = function == SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER ? 0x99U : 0x78U;
    payload->magnetic_zero_mv = 1250;
    payload->level_frequency_hz_x1000 = 5210000U;
    payload->water_capacitance_pf_x1000 = 35250U;
    payload->temperature_c_x100 = 2534;
    payload->density_kg_m3_x100 = 82560;
    payload->dynamic_viscosity_cp_x100 = 1234;
    payload->kinematic_viscosity_cst_x100 = 1495;
    payload->supply_voltage_mv = 24000U;
    payload->angle_x_deg_x100 = 125;
    payload->angle_y_deg_x100 = -75;
}

/* 仅查询真实候选注册表；失败保留空指针，不复制或改写生产注册项。 */
static const SensorSafeProfileContract *FindContract(uint8_t function)
{
    SensorSafeProfileKey key = {1U, 1U, 2U, function};
    const SensorSafeProfileContract *contract = NULL;
    if (SensorSafeProfile_Lookup(&key, 0U, &contract) != SENSOR_SAFE_OK) { return NULL; }
    return contract;
}

/* 固定获批参考值与真实C计算独立比对；旧Profile和生产请求仍须拒绝。 */
static int TestKeysAndDigests(void)
{
    const uint32_t expected_crc[2] = {0x9F53DE3DUL, 0x5C9C48CBUL};
    uint32_t crc = 0U;
    uint16_t count = 1U;
    uint8_t function;
    for (function = 1U; function <= 2U; ++function) {
        const SensorSafeProfileContract *contract = FindContract(function);
        const SensorSafeProfileContract *rejected = NULL;
        SensorSafeProfileKey key = {1U, 1U, 2U, function};
        SensorSafeDm4Payload payload;
        CHECK(contract != NULL);
        CHECK(contract->key.profile_version == 2U && contract->production_admitted == 0U);
        CHECK(contract->payload_len == 44U && SENSOR_SAFE_DM4_FRAME_LEN == 92U);
        CHECK(contract->required_field_mask == (function == 1U ? 0x1FC4U : 0x1C7CU));
        CHECK(SensorSafeProfile_CalculateConfigCrc(contract, &crc) == SENSOR_SAFE_OK);
        CHECK(crc == expected_crc[function - 1U]);
        InitPayload(&payload, function);
        CHECK(SensorSafeProfileDm4_CheckRequiredFields(contract, &payload, 0U) == SENSOR_SAFE_OK);
        CHECK(SensorSafeProfileDm4_CheckRequiredFields(contract, &payload, 1U) == SENSOR_SAFE_PROFILE_NOT_ADMITTED);
        CHECK(SensorSafeProfile_Lookup(&key, 1U, &rejected) == SENSOR_SAFE_PROFILE_NOT_ADMITTED);
        CHECK(rejected == NULL);
        key.profile_version = 1U;
        CHECK(SensorSafeProfile_Lookup(&key, 0U, &rejected) == SENSOR_SAFE_BAD_PROFILE);
    }
    CHECK(SensorSafeProfile_CalculateCatalogCrc(1U, &crc, &count) == SENSOR_SAFE_OK);
    CHECK(count == 0U && crc == 0x9522E17FUL);
    return 0;
}

/* 逐项证明错误模式会被拒绝，读取后清零的NEW位不改变安全字段资格。 */
static int TestModesAndNewFlags(void)
{
    uint8_t function;
    for (function = 1U; function <= 2U; ++function) {
        const SensorSafeProfileContract *contract = FindContract(function);
        SensorSafeDm4Payload payload;
        uint32_t mode;
        CHECK(contract != NULL);
        for (mode = 0U; mode < 8U; ++mode) {
            InitPayload(&payload, function);
            payload.dm4_status_raw = (payload.dm4_status_raw & ~DM4_STATUS_MODE_MASK) | mode;
            CHECK(SensorSafeProfileDm4_CheckRequiredFields(contract, &payload, 0U) ==
                  (mode == (uint32_t)(function - 1U) ? SENSOR_SAFE_OK : SENSOR_SAFE_BAD_STATUS));
        }
        for (mode = 0U; mode < 8U; ++mode) {
            InitPayload(&payload, function);
            payload.dm4_status_raw |= mode << 9U;
            CHECK(SensorSafeProfileDm4_CheckRequiredFields(contract, &payload, 0U) == SENSOR_SAFE_OK);
        }
    }
    return 0;
}

/* 电压位的新极性和液位环路诊断必须撤销对应字段，不能扩展成密度环路门禁。 */
static int TestVoltageAndLoop(void)
{
    uint8_t function;
    for (function = 1U; function <= 2U; ++function) {
        const SensorSafeProfileContract *contract = FindContract(function);
        SensorSafeDm4Payload payload;
        uint16_t status = SENSOR_SAFE_STATUS_ALLOWED_MASK;
        uint16_t diag = 0U;
        uint32_t loop;
        CHECK(contract != NULL);
        InitPayload(&payload, function);
        payload.dm4_status_raw |= 1UL << 18U;
        CHECK(SensorSafeProfileDm4_CheckRequiredFields(contract, &payload, 0U) == SENSOR_SAFE_DATA_INVALID);
        CHECK(SensorSafeProfileDm4_ApplyStatus(&payload, function, &status, &diag) == SENSOR_SAFE_OK);
        CHECK((payload.field_valid_mask & (1U << 10U)) == 0U && diag == SENSOR_SAFE_DIAG_POWER_INVALID);
        CHECK((status & (SENSOR_SAFE_STATUS_DATA_VALID | SENSOR_SAFE_STATUS_MEASURE_STABLE)) == 0U);
        for (loop = 1U; loop <= 3U; ++loop) {
            InitPayload(&payload, function);status = SENSOR_SAFE_STATUS_ALLOWED_MASK;diag = 0U;
            payload.dm4_status_raw |= loop << 16U;
            CHECK(SensorSafeProfileDm4_CheckRequiredFields(contract, &payload, 0U) ==
                  (function == 1U ? SENSOR_SAFE_OK : SENSOR_SAFE_DATA_INVALID));
            CHECK(SensorSafeProfileDm4_ApplyStatus(&payload, function, &status, &diag) == SENSOR_SAFE_OK);
            CHECK(diag == (function == 1U ? 0U : SENSOR_SAFE_DIAG_ACQUISITION_CHAIN_ERROR));
            CHECK(((payload.field_valid_mask >> 4U) & 1U) == (function == 1U ? 1U : 0U));
        }
    }
    return 0;
}

/* 对两种功能分别投影姿态/测水诊断，区分所需字段与可选字段。 */
static int TestDiagnosticsAndOptionalFields(void)
{
    const uint16_t expected_diag[3] = {SENSOR_SAFE_DIAG_INTERNAL_COMM_ERROR,
        SENSOR_SAFE_DIAG_SAMPLE_STALE, SENSOR_SAFE_DIAG_ACQUISITION_CHAIN_ERROR};
    uint8_t function;
    for (function = 1U; function <= 2U; ++function) {
        const SensorSafeProfileContract *contract = FindContract(function);
        uint32_t diagnostic;
        CHECK(contract != NULL);
        for (diagnostic = 1U; diagnostic <= 3U; ++diagnostic) {
            SensorSafeDm4Payload payload;
            uint16_t status = SENSOR_SAFE_STATUS_ALLOWED_MASK, diag = 0U;
            InitPayload(&payload, function);payload.dm4_status_raw |= diagnostic << 12U;
            CHECK(SensorSafeProfileDm4_CheckRequiredFields(contract, &payload, 0U) == SENSOR_SAFE_DATA_INVALID);
            CHECK(SensorSafeProfileDm4_ApplyStatus(&payload, function, &status, &diag) == SENSOR_SAFE_OK);
            CHECK((payload.field_valid_mask & 0x1800U) == 0U && diag == expected_diag[diagnostic - 1U]);
            CHECK(SensorSafeProfileDm4_CheckRequiredFields(contract, &payload, 0U) == SENSOR_SAFE_DATA_INVALID);
            InitPayload(&payload, function);status = SENSOR_SAFE_STATUS_ALLOWED_MASK;diag = 0U;
            payload.dm4_status_raw |= diagnostic << 14U;
            CHECK(SensorSafeProfileDm4_CheckRequiredFields(contract, &payload, 0U) == SENSOR_SAFE_DATA_INVALID);
            CHECK(SensorSafeProfileDm4_ApplyStatus(&payload, function, &status, &diag) == SENSOR_SAFE_OK);
            CHECK((payload.field_valid_mask & (1U << 5U)) == 0U && diag == expected_diag[diagnostic - 1U]);
            CHECK(SensorSafeProfileDm4_CheckRequiredFields(contract, &payload, 0U) ==
                  (function == 1U ? SENSOR_SAFE_OK : SENSOR_SAFE_DATA_INVALID));
        }
        for (diagnostic = 0U; diagnostic < 2U; ++diagnostic) {
            SensorSafeDm4Payload payload;
            const uint32_t switch_bit = diagnostic == 0U ? DM4_STATUS_WATER_ENABLED : DM4_STATUS_MAGNETIC_ZERO_ENABLED;
            const uint16_t field_bit = (uint16_t)(1U << (diagnostic == 0U ? 5U : 3U));
            uint16_t status = SENSOR_SAFE_STATUS_ALLOWED_MASK, diag = 0U;
            InitPayload(&payload, function);payload.dm4_status_raw &= ~switch_bit;
            if (diagnostic == 0U) { payload.dm4_status_raw |= 1UL << 14U; }
            CHECK(SensorSafeProfileDm4_ApplyStatus(&payload, function, &status, &diag) == SENSOR_SAFE_OK);
            CHECK((payload.field_valid_mask & field_bit) == 0U && diag == 0U);
            CHECK(SensorSafeProfileDm4_CheckRequiredFields(contract, &payload, 0U) ==
                  (function == 1U ? SENSOR_SAFE_OK : SENSOR_SAFE_DATA_INVALID));
        }
    }
    return 0;
}

/* 真实帧编解码只负责线格式；语义错误留给Profile层，坏CRC仍由帧层拒绝。 */
static int TestFrameBoundary(void)
{
    const SensorSafeProfileContract *contract = FindContract(1U);
    SensorSafeDm4Payload payload, decoded;
    SensorSafeRuntimeReportFields fields = {0};
    SensorSafeRuntimeReport report;
    uint8_t wire[92], payload_wire[44];
    size_t size = 0U;
    CHECK(contract != NULL);
    InitPayload(&payload, 1U);
    CHECK(SensorSafeProfileDm4_EncodePayload(&payload, payload_wire) == SENSOR_SAFE_OK);
    fields.src_id = 0x10U;fields.dst_id = 1U;fields.profile_key = contract->key;
    fields.session_id = 1U;fields.stream_seq = 1U;fields.sample_counter = 1U;
    fields.safety_status = SENSOR_SAFE_STATUS_ALLOWED_MASK;
    fields.profile_config_crc32 = 0x9F53DE3DUL;
    fields.safety_param_crc32 = 0x11223344UL;
    fields.profile_payload = payload_wire;fields.profile_payload_len = sizeof(payload_wire);
    CHECK(SensorSafeFrame_EncodeRuntimeReport(&fields, wire, sizeof(wire), &size) == SENSOR_SAFE_OK);
    CHECK(size == 92U && wire[6] == 2U && wire[9] == 2U);
    CHECK(SensorSafeFrame_DecodeRuntimeReport(wire, size, &report) == SENSOR_SAFE_OK);
    wire[50] ^= 1U;
    CHECK(SensorSafeFrame_DecodeRuntimeReport(wire, size, &report) == SENSOR_SAFE_BAD_CRC);
    payload.dm4_status_raw |= 1UL << 18U;
    CHECK(SensorSafeProfileDm4_EncodePayload(&payload, payload_wire) == SENSOR_SAFE_OK);
    CHECK(SensorSafeFrame_EncodeRuntimeReport(&fields, wire, sizeof(wire), &size) == SENSOR_SAFE_OK);
    CHECK(SensorSafeFrame_DecodeRuntimeReport(wire, size, &report) == SENSOR_SAFE_OK);
    CHECK(SensorSafeProfileDm4_DecodePayload(report.fields.profile_payload,
        report.fields.profile_payload_len, &decoded) == SENSOR_SAFE_OK);
    CHECK(SensorSafeProfileDm4_CheckRequiredFields(contract, &decoded, 0U) == SENSOR_SAFE_DATA_INVALID);
    return 0;
}

/* 主机测试入口只运行纯软件规则，不能据此宣称真实设备或生产准入已通过。 */
int main(void)
{
    if (TestKeysAndDigests() || TestModesAndNewFlags() || TestVoltageAndLoop() ||
        TestDiagnosticsAndOptionalFields() || TestFrameBoundary()) { return 1; }
    (void)printf("DM4_PROFILE2=PASS checks=%u; healthy/fault/optional fields and CRC covered; production closed\n", checks);
    return 0;
}
