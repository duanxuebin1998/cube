/*
 * 模块职责：定义界位安全测量候选解析后时序内容快照和纯构造接口。
 * 分层边界：快照只按值保存已校验的配置身份、Profile 键和完整时序，不查询注册表或访问硬件。
 * 证据边界：内容 CRC 只检测随机损坏，不构成 production admission、arm、permit 或正式 receipt。
 */
#ifndef SAFETY_RESOLVED_TIMING_INTERNAL_H_
#define SAFETY_RESOLVED_TIMING_INTERNAL_H_

#include <stdbool.h>
#include <stdint.h>

#include "../../Public/safety_config_snapshot.h"
#include "../../../Sensor/Protocols/SensorSafe/Core/sensor_safe_types.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 候选解析后时序内容快照结构版本。 */
#define SAFETY_RESOLVED_TIMING_SNAPSHOT_SCHEMA_VERSION 1UL
/* Schema 1 的结构大小参与内容 CRC；布局变化必须升级 schema。 */
#define SAFETY_RESOLVED_TIMING_SNAPSHOT_STRUCT_SIZE 48UL

/* 内容快照构造结果；失败不发布部分对象。 */
typedef enum {
    SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_OK = 0,
    SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_INVALID_ARGUMENT,
    SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_CONFIG_INVALID,
    SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_PROFILE_KEY_MISMATCH,
    SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_PROFILE_INVALID,
    SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_PROFILE_NOT_ADMITTED,
    SAFETY_RESOLVED_TIMING_SNAPSHOT_RESULT_PROFILE_CONFIG_MISMATCH
} SafetyResolvedTimingSnapshotResult;

/*
 * 已通过配置、Profile 生产准入和配置摘要检查的候选时序内容。
 * content_crc32c 按固定小端字段序列计算，不对结构体填充字节计算。
 */
typedef struct {
    uint32_t schema_version;
    uint32_t struct_size;
    uint32_t content_crc32c;
    uint32_t content_crc32c_inverse;
    uint32_t config_crc32c;
    SensorSafeProfileKey profile_key;
    uint32_t profile_contract_crc32;
    uint32_t profile_config_crc32;
    SensorSafeProfileTiming timing;
} SafetyResolvedTimingSnapshot;

/*
 * 函数用途：从已取得的 Profile 合同和安全配置构造时序内容快照。
 * 调用场景：候选主机验证，以及未来唯一 S1 admission owner 的纯内容准备步骤。
 * 关键约束：三个对象必须两两不重叠；别名在任何内容访问或输出清零前失败，其它失败清空独立输出。
 * 安全边界：只接受已生产准入的 DM4 Level/Water 合同，不查询注册表或授予运行权限。
 */
SafetyResolvedTimingSnapshotResult SafetyResolvedTimingSnapshot_Build(
    const SensorSafeProfileContract *contract,
    const SafetyConfigSnapshot *config,
    SafetyResolvedTimingSnapshot *out_snapshot);

/*
 * 函数用途：复核冻结内容的固定键、完整时序关系、内容 CRC32C 和反码。
 * 调用场景：候选对象复制或故障注入后的纯内容检查。
 * 关键约束：不重新查询 Profile 注册表；返回 true 只表示内容自洽，不表示来源权威或准入 receipt 有效。
 */
bool SafetyResolvedTimingSnapshot_IsValid(
    const SafetyResolvedTimingSnapshot *snapshot);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_RESOLVED_TIMING_INTERNAL_H_ */
