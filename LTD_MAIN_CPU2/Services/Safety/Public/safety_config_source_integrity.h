/*
 * 模块职责：定义共享参数提交镜像的规范化完整性载荷。
 * 数据边界：覆盖五个测量参数、完整 AO/四路 DO 原值和同一次提交健康。
 * 依赖方向：普通参数模块可调用本 Public 纯函数；安全代码不得反向读取普通全局参数。
 */
#ifndef SAFETY_CONFIG_SOURCE_INTEGRITY_H_
#define SAFETY_CONFIG_SOURCE_INTEGRITY_H_

#include <stdbool.h>
#include <stdint.h>

#include "safety_config_snapshot.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 共享参数提交镜像的规范化完整性输入。 */
typedef struct {
    uint32_t oil_level_frequency_hz;
    /* 固定方式 5 的连续控制滞后死区，频率兼容线值单位为 0.1 Hz。 */
    uint32_t oil_level_hysteresis_threshold_hz_x10;
    uint32_t max_motor_speed_m_min_x100;
    uint32_t tank_height_01mm;
    uint32_t blind_zone_01mm;
    uint32_t requested_generation;
    uint32_t completed_generation;
    uint32_t persisted_crc;
    uint32_t redundancy_ok;
    uint32_t generation_exhausted;
    SafetyOutputSourceValues output;
} SafetyConfigSourceIntegrityPayload;

/*
 * 函数用途：按固定小端字段顺序计算共享参数提交镜像 CRC32C。
 * 调用场景：普通参数保存完成发布镜像，以及安全配置构造前复核镜像。
 * 关键约束：不得直接计算结构体内存，避免填充和主机字节序影响结果。
 */
uint32_t SafetyConfigSourceIntegrity_Calculate(
    const SafetyConfigSourceIntegrityPayload *payload);

/*
 * 函数用途：同时校验共享参数提交镜像 CRC32C 及其反码。
 * 调用场景：安全配置快照或完整源接受同代参数镜像之前。
 * 关键约束：载荷、CRC 或反码任一不一致都失败关闭。
 */
bool SafetyConfigSourceIntegrity_IsValid(
    const SafetyConfigSourceIntegrityPayload *payload,
    uint32_t integrity_crc32c,
    uint32_t integrity_crc32c_inverse);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_CONFIG_SOURCE_INTEGRITY_H_ */
