/*
 * 模块职责：声明 DM4_RUNTIME 候选 Profile 的固定负载布局、解析结果和门禁接口。
 * 准入边界：当前阈值、范围、诊断矩阵和参数清单未冻结，生产准入必须保持关闭。
 */
#ifndef SENSOR_SAFE_PROFILE_DM4_H_
#define SENSOR_SAFE_PROFILE_DM4_H_

#include "Core/sensor_safe_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SENSOR_SAFE_DM4_SENSOR_TYPE                    0x01U
#define SENSOR_SAFE_DM4_PROFILE_ID                     0x01U
/* Profile 2 绑定 2026.10.24 版 R02，线格式由端点契约指定。 */
#define SENSOR_SAFE_DM4_PROFILE_VERSION                0x02U
#define SENSOR_SAFE_DM4_FUNCTION_DENSITY_VISCOSITY     0x01U
#define SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER           0x02U
#define SENSOR_SAFE_DM4_PAYLOAD_LEN                    44U
#define SENSOR_SAFE_DM4_FRAME_LEN                      92U
#define SENSOR_SAFE_DM4_V632_CONTRACT_CRC32            UINT32_C(0x5C58F2AD)
#define SENSOR_SAFE_DM4_FIELD_ALLOWED_MASK             0x1FFFU
#define SENSOR_SAFE_DM4_DENSITY_REQUIRED_MASK          0x1FC4U
#define SENSOR_SAFE_DM4_LEVEL_REQUIRED_MASK            0x1C7CU

#if (SENSOR_SAFE_DM4_FRAME_LEN != \
     (SENSOR_SAFE_RUNTIME_REPORT_HEADER_LEN + SENSOR_SAFE_DM4_PAYLOAD_LEN + \
      SENSOR_SAFE_CRC_LEN))
#error "sensor safe DM4 frame length is inconsistent"
#endif

/* DM4 Profile 负载字段偏移。 */
#define SENSOR_SAFE_DM4_OFFSET_FIELD_VALID_MASK          0U
#define SENSOR_SAFE_DM4_OFFSET_SIGNAL_QUALITY            2U
#define SENSOR_SAFE_DM4_OFFSET_RESERVED0                 3U
#define SENSOR_SAFE_DM4_OFFSET_SOFTWARE_VERSION          4U
#define SENSOR_SAFE_DM4_OFFSET_STORAGE_VERSION           6U
#define SENSOR_SAFE_DM4_OFFSET_STATUS_RAW                8U
#define SENSOR_SAFE_DM4_OFFSET_MAGNETIC_ZERO             12U
#define SENSOR_SAFE_DM4_OFFSET_LEVEL_FREQUENCY           16U
#define SENSOR_SAFE_DM4_OFFSET_WATER_CAPACITANCE         20U
#define SENSOR_SAFE_DM4_OFFSET_TEMPERATURE               24U
#define SENSOR_SAFE_DM4_OFFSET_DENSITY                   26U
#define SENSOR_SAFE_DM4_OFFSET_DYNAMIC_VISCOSITY         30U
#define SENSOR_SAFE_DM4_OFFSET_KINEMATIC_VISCOSITY       34U
#define SENSOR_SAFE_DM4_OFFSET_SUPPLY_VOLTAGE            38U
#define SENSOR_SAFE_DM4_OFFSET_ANGLE_X                   40U
#define SENSOR_SAFE_DM4_OFFSET_ANGLE_Y                   42U

/* 已通过固定布局和保留位检查的 DM4 候选 Profile 数据。 */
typedef struct {
    uint16_t field_valid_mask;
    uint8_t signal_quality;
    uint16_t software_version_x100;
    uint16_t storage_version_x100;
    uint32_t dm4_status_raw;
    int32_t magnetic_zero_mv;
    uint32_t level_frequency_hz_x1000;
    int32_t water_capacitance_pf_x1000;
    int16_t temperature_c_x100;
    int32_t density_kg_m3_x100;
    int32_t dynamic_viscosity_cp_x100;
    int32_t kinematic_viscosity_cst_x100;
    uint16_t supply_voltage_mv;
    int16_t angle_x_deg_x100;
    int16_t angle_y_deg_x100;
} SensorSafeDm4Payload;

/*
 * 函数用途：返回 DM4 的两个候选安全功能契约。
 * 调用场景：通用 Profile 注册表枚举 DM4 候选条目时调用。
 * 关键约束：返回只读静态表，当前条目均未完成生产准入。
 */
const SensorSafeProfileContract *SensorSafeProfileDm4_GetContracts(size_t *entry_count);

/* 由 V6.32 表生成候选契约，按照 0x03 与规则集 2 计算配置摘要。 */
SensorSafeResult SensorSafeProfileDm4_BuildV632Contract(
    uint8_t function_id, SensorSafeProfileContract *out_contract);

#if defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)
/* 限定普通 Debug 测量联调使用的 V6.32 传感器契约。 */
SensorSafeResult SensorSafeProfileDm4_CheckMeasurementContract(const SensorSafeProfileContract *contract);
#endif

/* 按选定线格式解释报文中的原始 R02，保留输入字节和诊断。 */
SensorSafeResult SensorSafeProfileDm4_CheckStatusForFormat(
    const SensorSafeDm4Payload *payload, uint8_t function_id, uint8_t wire_format_version);

/*
 * 函数用途：编码 DM4 固定 44 字节 Profile 负载。
 * 调用场景：传感器端从同一采样快照生成候选运行快报时。
 * 关键约束：有效位和质量编码须合法，保留字节始终写零且不执行生产范围判断。
 */
SensorSafeResult SensorSafeProfileDm4_EncodePayload(
    const SensorSafeDm4Payload *payload,
    uint8_t buffer[SENSOR_SAFE_DM4_PAYLOAD_LEN]);

/*
 * 函数用途：解码 DM4 固定负载并检查线布局约束。
 * 调用场景：运行帧公共校验通过且契约键匹配 DM4 后调用。
 * 关键约束：长度、保留字节、有效位和质量编码任一非法都拒绝整项负载。
 */
SensorSafeResult SensorSafeProfileDm4_DecodePayload(const uint8_t *buffer,
                                                        size_t payload_len,
                                                        SensorSafeDm4Payload *payload);

/*
 * 函数用途：由新版R02撤销无效字段，并合入公共状态与诊断。
 * 调用场景：传感器端或RAM对端在编码安全快报前处理同一采样对象。
 * 关键约束：只清有效位/状态位、只增加诊断；不生成新鲜度、阈值或生产资格。
 */
SensorSafeResult SensorSafeProfileDm4_ApplyStatus(
    SensorSafeDm4Payload *payload, uint8_t safety_function_id,
    uint16_t *safety_status, uint16_t *safety_diag);

/*
 * 函数用途：核对收到的有效位是否与新版R02及指定安全功能相容。
 * 调用场景：服务验收和最终输入投影共用，不改写收到的负载。
 * 关键约束：不代替必需字段、快照时间和生产准入检查。
 */
SensorSafeResult SensorSafeProfileDm4_CheckStatus(
    const SensorSafeDm4Payload *payload, uint8_t safety_function_id);

/*
 * 函数用途：检查当前 DM4 安全功能的必需字段和可选生产准入条件。
 * 调用场景：DM4 载荷解码后、向业务层发布测量快照之前调用。
 * 关键约束：契约键、生产准入和必需有效位必须同时满足，缺项时整帧失败关闭。
 */
SensorSafeResult SensorSafeProfileDm4_CheckRequiredFields(
    const SensorSafeProfileContract *contract,
    const SensorSafeDm4Payload *payload,
    uint8_t require_production_admission);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_SAFE_PROFILE_DM4_H_ */
