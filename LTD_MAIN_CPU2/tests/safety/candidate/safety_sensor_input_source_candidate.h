/*
 * 模块职责：定义 host-only SensorSafe 冻结观察到安全传感器输入值的候选投影接口。
 * 数据边界：单一观察对象同时携带 Monitor 快照和 fake read receipt，不访问 Service、UART 或全局状态。
 * 质量边界：signal_quality 只按线格式机械解码，是否可接受仅由显式三态质量结论给出。
 * 集成边界：本接口仅用于候选主机验证，不属于产品 Public ABI，也不授予生产准入或运行权限。
 */
#ifndef SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_H_
#define SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_H_

#include <stdint.h>

#include "Profiles/sensor_safe_profile_dm4.h"
#include "Runtime/sensor_safe_monitor.h"
#include "safety_input_snapshot_internal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* fake read receipt 的显式质量结论；未知和拒绝都必须失败关闭。 */
typedef enum {
    SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_QUALITY_UNKNOWN = 0,
    SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_QUALITY_ACCEPTED,
    SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_QUALITY_REJECTED
} SafetySensorInputSourceCandidateQualityVerdict;

/* 候选投影结果；分类只用于主机取证，不替代产品故障码。 */
typedef enum {
    SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_OK = 0,
    SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_INVALID_ARGUMENT,
    SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_MONITOR_REJECTED,
    SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_IDENTITY_MISMATCH,
    SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_SNAPSHOT_INVALID,
    SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_PAYLOAD_INVALID,
    SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_QUALITY_REJECTED,
    SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_RESULT_TIME_INVALID
} SafetySensorInputSourceCandidateResult;

/*
 * host fake port 对一次 Monitor_Read 的冻结回执。
 * generation_before/after 包围本次读取；expected_* 绑定调用前冻结的会话身份。
 */
typedef struct {
    SensorSafeResult monitor_result;
    SafetySensorInputSourceCandidateQualityVerdict quality_verdict;
    uint64_t boot_incarnation_id;
    uint64_t safety_session_epoch_id;
    uint64_t expected_session_id;
    uint64_t observed_at_ms;
    uint32_t time_domain_id;
    uint32_t generation_before;
    uint32_t generation_after;
    uint32_t value_receipt_tag;
    uint32_t expected_profile_config_crc32;
    uint32_t expected_safety_param_crc32;
    SensorSafeProfileKey expected_profile_key;
    uint8_t expected_source_address;
    uint8_t reserved0[3];
} SafetySensorInputSourceCandidateReadReceipt;

/* 单一冻结输入，禁止在投影期间再次读取 Monitor 或其它可变来源。 */
typedef struct {
    SensorSafeSnapshot snapshot;
    SafetySensorInputSourceCandidateReadReceipt receipt;
} SafetySensorInputSourceCandidateObservation;

/*
 * 函数用途：把一次完整 SensorSafe 观察机械投影为复合输入构造所需的传感器值副本。
 * 调用场景：host-only fake port 和候选端到端流水线准备 SafetyInputAssembly 时。
 * 关键约束：观察与输出任意重叠时在首次内容访问或写入前拒绝并保持对象；其它失败清零独立输出。
 */
SafetySensorInputSourceCandidateResult
SafetySensorInputSourceCandidate_Project(
    const SafetySensorInputSourceCandidateObservation *observation,
    SafetyInputSensorSource *out_source);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_SENSOR_INPUT_SOURCE_CANDIDATE_H_ */
