/*
 * 模块职责：冻结安全 AO 和 DO1～DO4 共用业务参数的候选值副本。
 * 数据边界：只消费已封印参数副本，绑定测量配置的提交代次和持久内容摘要。
 * 权限边界：配置兼容不等于允许输出；真实输出资格仍由受控协调层裁决。
 */
#ifndef SAFETY_OUTPUT_CONFIG_CANDIDATE_H_
#define SAFETY_OUTPUT_CONFIG_CANDIDATE_H_

#include "safety_config_snapshot.h"
#include "safety_ao_output.h"
#include "safety_relay_output.h"

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SAFETY_OUTPUT_CONFIG_CANDIDATE_SCHEMA_VERSION 5UL
#define SAFETY_OUTPUT_CONFIG_CANDIDATE_STRUCT_SIZE 180UL
#define SAFETY_OUTPUT_CONFIG_CANDIDATE_RELAY_COUNT 4UL
#define SAFETY_OUTPUT_CONFIG_CANDIDATE_RELAY_SOURCE_INTERFACE 5UL

/* 正负阈值按最近 0.1 mm 量化，恰好半格时远离零；回差不得为负。 */
typedef SafetyRelayOutputConfig SafetyOutputRelayConfigCandidate;

/* 只读值对象；CRC 使用固定字段序列，不依赖本机字节序或结构体表示。 */
typedef struct {
    uint32_t schema_version;
    uint32_t struct_size;
    uint32_t source_param_generation;
    uint32_t source_param_crc;
    uint32_t measurement_config_crc32c;
    uint32_t content_crc32c;
    uint32_t content_crc32c_inverse;
    SafetyAoParticipation ao_participation;
    SafetyAoConfigSourceValues ao;
    SafetyOutputRelayConfigCandidate relay[SAFETY_OUTPUT_CONFIG_CANDIDATE_RELAY_COUNT];
} SafetyOutputConfigCandidate;

typedef enum {
    SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK = 0,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_INVALID_ARGUMENT,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_SOURCE_INTEGRITY,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_NOT_COMMITTED,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_CONFIG_MISMATCH,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_VALUE_INVALID,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_RELAY_INCOMPATIBLE,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_AO_INCOMPATIBLE
} SafetyOutputConfigCandidateCode;

/* 返回第一个不兼容字段；通道号为 1～4，AO、公共错误及成功时为 0。 */
typedef enum {
    SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_NONE = 0,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_RANGE,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_WORK_MODE,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_SOURCE,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_CONTACT,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_ALARM_MODE,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_DIGITAL,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_ERROR_VALUE,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_DAMPING,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_CLEAR,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_HH,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_H,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_L,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_LL,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_HYSTERESIS,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_THRESHOLD_ORDER,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_PARTICIPATION,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_WORK_MODE,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_CURRENT_MODE,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_SOURCE,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_FAULT_MODE,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_INITIAL_CURRENT,
    SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_FAULT_CURRENT
} SafetyOutputConfigCandidateField;

typedef struct {
    SafetyOutputConfigCandidateCode code;
    uint32_t relay_channel;
    SafetyOutputConfigCandidateField field;
} SafetyOutputConfigCandidateResult;

/*
 * 函数用途：把同代参数源转换成与测量配置绑定的只读输出配置。
 * 调用场景：未来安全进入前检查原参数；不兼容则拒绝，不代替用户改参数。
 * 关键约束：输入与输出任意重叠时不读写对象；其它失败清空独立输出。
 *           复核完整来源后重建并逐字节匹配测量配置；AO 十三原值全部保留。
 *           修正和阻尼只冻结，Q01 限值、实际状态及硬件资格仍未裁决。
 */
SafetyOutputConfigCandidateResult SafetyOutputConfigCandidate_Build(
    const SafetyConfigSourceSnapshot *source,
    const SafetyConfigSnapshot *measurement_config,
    SafetyOutputConfigCandidate *out_config);

/*
 * 函数用途：复核输出配置的封印、数值及其与当前测量配置的完整身份绑定。
 * 调用场景：使用冻结值前；不重新读取参数，不诊断硬件，也不授予输出许可。
 * 关键约束：CRC 只用于损坏检测；普通参数提交健康不等于设备已获得安全投运资格。
 */
bool SafetyOutputConfigCandidate_IsValidForMeasurement(
    const SafetyOutputConfigCandidate *config,
    const SafetyConfigSnapshot *measurement_config);

#ifdef __cplusplus
}
#endif

#endif
