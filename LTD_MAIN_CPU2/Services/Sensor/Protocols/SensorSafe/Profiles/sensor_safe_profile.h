/*
 * 模块职责：声明 SensorSafe 只读 Profile 注册表、契约摘要和生产准入检查接口。
 * 失败关闭：候选条目可以被查找用于测试，但生产查找必须拒绝未完成准入的条目。
 */
#ifndef SENSOR_SAFE_PROFILE_H_
#define SENSOR_SAFE_PROFILE_H_

#include "Core/sensor_safe_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SENSOR_SAFE_PROFILE_CATALOG_VERSION 1U
#define SENSOR_SAFE_PROFILE_CONFIG_INPUT_LEN 28U
#define SENSOR_SAFE_PROFILE_CATALOG_ENTRY_LEN 12U

/*
 * 函数用途：返回当前固件内置的全部候选和生产 Profile 契约。
 * 调用场景：精确查找、目录摘要和诊断枚举 Profile 时调用。
 * 关键约束：返回只读静态表；候选条目可见不代表已经获得生产准入。
 */
const SensorSafeProfileContract *SensorSafeProfile_GetRegistry(size_t *entry_count);

/*
 * 函数用途：按四元组精确查找 Profile，并按需执行生产准入门禁。
 * 调用场景：HELLO 目录核对、START 建流和运行帧解析前调用。
 * 关键约束：重复键、未知键或准入证据不完整均失败关闭，不返回候选指针。
 */
SensorSafeResult SensorSafeProfile_Lookup(const SensorSafeProfileKey *key,
                                              uint8_t require_production_admission,
                                              const SensorSafeProfileContract **contract);

/*
 * 函数用途：校验 Profile 结构、摘要一致性和可选的生产准入条件。
 * 调用场景：注册表查找、目录生成和业务载荷解析前调用。
 * 关键约束：生产路径必须具备全部准入证据、非零计数增量和参数清单版本。
 */
SensorSafeResult SensorSafeProfile_ValidateContract(
    const SensorSafeProfileContract *contract,
    uint8_t require_production_admission);

/*
 * 函数用途：按协议规定的规范化序列计算 Profile 配置摘要。
 * 调用场景：验证冻结契约或生成 HELLO、START 使用的配置身份时。
 * 关键约束：逐字段小端编码固定为 28 字节，禁止直接对结构体内存计算 CRC。
 */
SensorSafeResult SensorSafeProfile_CalculateConfigCrc(
    const SensorSafeProfileContract *contract,
    uint32_t *profile_config_crc32);

/*
 * 函数用途：计算指定传感器类型已准入 Profile 的规范化目录摘要。
 * 调用场景：HELLO 目录身份生成和本地目录一致性检查时调用。
 * 关键约束：注册表必须严格有序且无重复；候选条目不得进入生产目录摘要。
 */
SensorSafeResult SensorSafeProfile_CalculateCatalogCrc(uint8_t sensor_type,
                                                          uint32_t *profile_catalog_crc32,
                                                          uint16_t *entry_count);

/*
 * 函数用途：通过已查得的契约执行固定长度 Profile 负载解析。
 * 调用场景：运行帧公共层通过后，把原始负载交给具体 Profile 解码器时。
 * 关键约束：契约须先自检且长度必须精确匹配，不允许截断、补齐或跨 Profile 猜测。
 */
SensorSafeResult SensorSafeProfile_DecodePayload(
    const SensorSafeProfileContract *contract,
    const uint8_t *payload,
    size_t payload_len,
    void *decoded_payload,
    size_t decoded_size);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_SAFE_PROFILE_H_ */
