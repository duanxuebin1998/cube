/*
 * 模块职责：定义界位安全测量候选复合输入的纯值对象和一致性构造接口。
 * 分层边界：本模块只组合已由端口读取的值副本，不访问硬件、全局状态或普通测量对象。
 * 证据边界：内容 CRC 只检测随机损坏，不授予跨域权限；正式 receipt 仍须由唯一 S1 端口签发和复核。
 */
#ifndef SAFETY_INPUT_SNAPSHOT_INTERNAL_H_
#define SAFETY_INPUT_SNAPSHOT_INTERNAL_H_

#include <stdbool.h>
#include <stdint.h>

#include "../../Public/safety_fixed_frequency.h"
#include "../../../Sensor/Protocols/SensorSafe/Runtime/sensor_safe_monitor.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 候选复合输入结构版本。 */
#define SAFETY_INPUT_SNAPSHOT_SCHEMA_VERSION 1UL
/* Schema 1 固定为 240 字节，结构布局变化必须同步升级 schema。 */
#define SAFETY_INPUT_SNAPSHOT_STRUCT_SIZE 240UL
/* 第一版频率单位固定为 0.001 Hz，不允许运行时选择或隐式换算。 */
#define SAFETY_INPUT_FREQUENCY_UNIT_HZ_X1000 1UL

/* 复合输入构造结果；任一来源不可信时整组输入失败关闭。 */
typedef enum {
    SAFETY_INPUT_SNAPSHOT_RESULT_OK = 0,
    SAFETY_INPUT_SNAPSHOT_RESULT_INVALID_ARGUMENT,
    SAFETY_INPUT_SNAPSHOT_RESULT_IDENTITY_ERROR,
    SAFETY_INPUT_SNAPSHOT_RESULT_SOURCE_TORN,
    SAFETY_INPUT_SNAPSHOT_RESULT_VALUE_ERROR,
    SAFETY_INPUT_SNAPSHOT_RESULT_TIME_ERROR,
    SAFETY_INPUT_SNAPSHOT_RESULT_STALE,
    SAFETY_INPUT_SNAPSHOT_RESULT_SKEW,
    SAFETY_INPUT_SNAPSHOT_RESULT_POST_STOP_REJECTED,
    SAFETY_INPUT_SNAPSHOT_RESULT_INTEGRITY_ERROR
} SafetyInputSnapshotResult;

/* 安全传感器端口的显式质量结论；未知和拒绝都必须失败关闭。 */
typedef enum {
    SAFETY_SENSOR_SOURCE_QUALITY_UNKNOWN = 0,
    SAFETY_SENSOR_SOURCE_QUALITY_ACCEPTED,
    SAFETY_SENSOR_SOURCE_QUALITY_REJECTED
} SafetySensorSourceQualityVerdict;

/* 安全传感器冻结观察投影结果；分类不替代产品故障码。 */
typedef enum {
    SAFETY_SENSOR_SOURCE_RESULT_OK = 0,
    SAFETY_SENSOR_SOURCE_RESULT_INVALID_ARGUMENT,
    SAFETY_SENSOR_SOURCE_RESULT_MONITOR_REJECTED,
    SAFETY_SENSOR_SOURCE_RESULT_IDENTITY_MISMATCH,
    SAFETY_SENSOR_SOURCE_RESULT_SNAPSHOT_INVALID,
    SAFETY_SENSOR_SOURCE_RESULT_PAYLOAD_INVALID,
    SAFETY_SENSOR_SOURCE_RESULT_QUALITY_REJECTED,
    SAFETY_SENSOR_SOURCE_RESULT_TIME_INVALID
} SafetySensorSourceResult;

/* 安全位置端口的显式有效性结论；未知和拒绝都必须失败关闭。 */
typedef enum {
    SAFETY_POSITION_SOURCE_VALIDITY_UNKNOWN = 0,
    SAFETY_POSITION_SOURCE_VALIDITY_ACCEPTED,
    SAFETY_POSITION_SOURCE_VALIDITY_REJECTED
} SafetyPositionSourceValidity;

/* 安全位置冻结观察投影结果；分类不替代产品故障码。 */
typedef enum {
    SAFETY_POSITION_SOURCE_RESULT_OK = 0,
    SAFETY_POSITION_SOURCE_RESULT_INVALID_ARGUMENT,
    SAFETY_POSITION_SOURCE_RESULT_IDENTITY_INVALID,
    SAFETY_POSITION_SOURCE_RESULT_SOURCE_MISMATCH,
    SAFETY_POSITION_SOURCE_RESULT_GENERATION_INVALID,
    SAFETY_POSITION_SOURCE_RESULT_RECEIPT_TAG_INVALID,
    SAFETY_POSITION_SOURCE_RESULT_VALIDITY_REJECTED,
    SAFETY_POSITION_SOURCE_RESULT_RESERVED_INVALID,
    SAFETY_POSITION_SOURCE_RESULT_TIME_INVALID
} SafetyPositionSourceResult;

/* 安全运动端口的显式有效性结论；未知和拒绝都必须失败关闭。 */
typedef enum {
    SAFETY_MOTION_SOURCE_VALIDITY_UNKNOWN = 0,
    SAFETY_MOTION_SOURCE_VALIDITY_ACCEPTED,
    SAFETY_MOTION_SOURCE_VALIDITY_REJECTED
} SafetyMotionSourceValidity;

/* 安全运动冻结观察投影结果；分类不替代产品故障码。 */
typedef enum {
    SAFETY_MOTION_SOURCE_RESULT_OK = 0,
    SAFETY_MOTION_SOURCE_RESULT_INVALID_ARGUMENT,
    SAFETY_MOTION_SOURCE_RESULT_OBSERVATION_INVALID,
    SAFETY_MOTION_SOURCE_RESULT_IDENTITY_MISMATCH,
    SAFETY_MOTION_SOURCE_RESULT_SOURCE_MISMATCH,
    SAFETY_MOTION_SOURCE_RESULT_GENERATION_INVALID,
    SAFETY_MOTION_SOURCE_RESULT_RECEIPT_INVALID,
    SAFETY_MOTION_SOURCE_RESULT_VALIDITY_REJECTED,
    SAFETY_MOTION_SOURCE_RESULT_TIME_INVALID,
    SAFETY_MOTION_SOURCE_RESULT_MOTION_INVALID
} SafetyMotionSourceResult;

/* SensorSafe 值副本；generation_before/after 是同一次双读的一致性证据。 */
typedef struct {
    uint64_t boot_incarnation_id;
    uint64_t capture_epoch_id;
    uint32_t time_domain_id;
    uint32_t generation_before;
    uint32_t generation_after;
    uint32_t value_receipt_tag;
    uint32_t sample_counter;
    uint32_t frequency_hz_x1000;
    uint32_t frequency_unit_contract_id;
    uint32_t data_age_ms;
    uint64_t rx_sof_time_ms;
    uint64_t rx_complete_time_ms;
    uint8_t quality_ok;
} SafetyInputSensorSource;

/*
 * 一次 SensorSafe Monitor 读取的冻结回执。
 * generation_before/after 包围读取，expected_* 绑定读取前冻结的会话身份。
 */
typedef struct {
    SensorSafeResult monitor_result;
    SafetySensorSourceQualityVerdict quality_verdict;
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
} SafetySensorSourceReadReceipt;

/* 单一冻结 SensorSafe 观察；投影期间不得重新读取 Monitor 或其它可变来源。 */
typedef struct {
    SensorSafeSnapshot snapshot;
    SafetySensorSourceReadReceipt receipt;
} SafetySensorSourceObservation;

/* 独立安全位置值副本；本候选层不读取普通编码器全局量。 */
typedef struct {
    uint64_t boot_incarnation_id;
    uint64_t capture_epoch_id;
    uint32_t time_domain_id;
    uint32_t generation_before;
    uint32_t generation_after;
    uint32_t value_receipt_tag;
    int32_t position_raw_count;
    uint64_t capture_time_ms;
} SafetyInputPositionSource;

/*
 * 一次安全位置读取的冻结观察；actual/expected source 必须精确绑定。
 * generation_before/after 包围读取，时间采用 capture <= observed < expire 合同。
 */
typedef struct {
    uint64_t boot_incarnation_id;
    uint64_t safety_session_epoch_id;
    uint64_t actual_position_source_identity;
    uint64_t expected_position_source_identity;
    uint64_t capture_time_ms;
    uint64_t observed_at_ms;
    uint64_t expire_time_ms;
    SafetyPositionSourceValidity validity;
    uint32_t time_domain_id;
    uint32_t generation_before;
    uint32_t generation_after;
    uint32_t value_receipt_tag;
    int32_t position_raw_count;
    uint32_t reserved_zero[2];
} SafetyPositionSourceObservation;

/* 独立安全运动事实副本；accepted/applied tag 只作为待绑定事实，不在本层授予权限。 */
typedef struct {
    uint64_t boot_incarnation_id;
    uint64_t capture_epoch_id;
    uint32_t time_domain_id;
    uint32_t generation_before;
    uint32_t generation_after;
    uint32_t fact_receipt_tag;
    uint32_t accepted_action_receipt_tag;
    uint32_t applied_action_receipt_tag;
    SafetyFixedFrequencyDirection actual_direction;
    uint32_t actual_speed_x100;
    uint64_t capture_time_ms;
} SafetyInputMotionSource;

/*
 * 一次安全运动事实读取的冻结观察；actual/expected source 必须精确绑定。
 * accepted/applied action 标签分别与预期值绑定，时间采用半开区间合同。
 */
typedef struct {
    uint64_t boot_incarnation_id;
    uint64_t safety_session_epoch_id;
    uint64_t actual_motion_source_identity;
    uint64_t expected_motion_source_identity;
    uint64_t capture_time_ms;
    uint64_t observed_at_ms;
    uint64_t expire_time_ms;
    uint32_t time_domain_id;
    uint32_t generation_before;
    uint32_t generation_after;
    uint32_t fact_receipt_tag;
    uint32_t accepted_action_receipt_tag;
    uint32_t applied_action_receipt_tag;
    uint32_t expected_accepted_action_receipt_tag;
    uint32_t expected_applied_action_receipt_tag;
    SafetyMotionSourceValidity validity;
    SafetyFixedFrequencyDirection actual_direction;
    uint32_t actual_speed_x100;
    uint32_t reserved0;
} SafetyMotionSourceObservation;

/* 可选停稳后屏障；未启用时其余字段必须规范化为零。 */
typedef struct {
    uint8_t required;
    uint8_t counter_present;
    uint32_t barrier_sample_counter;
    uint32_t stop_receipt_tag;
    uint64_t stop_confirmed_at_ms;
    uint64_t input_deadline_ms;
} SafetyInputPostStopBarrier;

/* 一次纯组合所需的冻结身份、时间和边界。 */
typedef struct {
    uint64_t boot_incarnation_id;
    uint64_t safety_session_epoch_id;
    uint32_t time_domain_id;
    uint32_t config_generation;
    uint32_t config_crc32c;
    uint64_t assembled_at_ms;
    uint32_t sensor_input_max_age_ms;
    uint32_t position_max_age_ms;
    uint32_t motion_max_age_ms;
    uint32_t max_input_skew_ms;
    int32_t position_min_raw_count;
    int32_t position_max_raw_count;
    uint32_t maximum_motion_speed_x100;
    SafetyInputPostStopBarrier post_stop;
} SafetyInputAssemblyContext;

/* 构造入口使用的三路不可变值副本。 */
typedef struct {
    SafetyInputAssemblyContext context;
    SafetyInputSensorSource sensor;
    SafetyInputPositionSource position;
    SafetyInputMotionSource motion;
} SafetyInputAssembly;

/*
 * 函数用途：把冻结 SensorSafe 观察投影为复合输入构造所需的传感器值副本。
 * 调用场景：未来唯一 SafetyInputPort 完成 Monitor 双读后调用；host 候选复用同一纯值核心。
 * 关键约束：观察与输出任意重叠时先于内容读写拒绝并保持对象；其它失败清零独立输出。
 */
SafetySensorSourceResult SafetySensorSource_Project(
    const SafetySensorSourceObservation *observation,
    SafetyInputSensorSource *out_source);

/*
 * 函数用途：把冻结安全位置观察投影为复合输入构造所需的独立位置值副本。
 * 调用场景：未来唯一 SafetyInputPort 完成双读和来源判定后调用；host 候选复用同一纯值核心。
 * 关键约束：观察与输出任意重叠时先于内容读写拒绝并保持对象；其它失败清零独立输出。
 */
SafetyPositionSourceResult SafetyPositionSource_Project(
    const SafetyPositionSourceObservation *observation,
    SafetyInputPositionSource *out_source);

/*
 * 函数用途：把冻结安全运动观察投影为复合输入构造所需的独立运动值副本。
 * 调用场景：未来唯一 SafetyInputPort 完成事实双读和来源判定后调用；host 候选复用同一纯值核心。
 * 关键约束：观察与输出任意重叠时先于内容读写拒绝并保持对象；其它失败清零独立输出。
 */
SafetyMotionSourceResult SafetyMotionSource_Project(
    const SafetyMotionSourceObservation *observation,
    SafetyInputMotionSource *out_source);

/*
 * 已完成身份、年龄、三组偏斜和停稳后屏障检查的候选复合输入。
 * 字段按值冻结；content_crc32c 按固定小端字段序列计算，不对结构体填充字节计算。
 */
typedef struct {
    uint32_t schema_version;
    uint32_t struct_size;
    uint32_t content_crc32c;
    uint32_t content_crc32c_inverse;
    uint32_t config_generation;
    uint32_t config_crc32c;
    uint64_t boot_incarnation_id;
    uint64_t safety_session_epoch_id;
    uint32_t time_domain_id;
    uint32_t sensor_generation;
    uint32_t sensor_value_receipt_tag;
    uint32_t sensor_sample_counter;
    uint32_t frequency_hz_x1000;
    uint32_t frequency_unit_contract_id;
    uint32_t sensor_data_age_ms;
    uint64_t sensor_rx_sof_time_ms;
    uint64_t sensor_rx_complete_time_ms;
    uint64_t sensor_sample_time_ms;
    uint32_t sensor_effective_age_ms;
    int32_t position_raw_count;
    uint32_t position_generation;
    uint32_t position_value_receipt_tag;
    uint64_t position_capture_time_ms;
    uint32_t position_age_ms;
    uint32_t motion_generation;
    uint32_t motion_fact_receipt_tag;
    uint32_t motion_accepted_action_receipt_tag;
    uint32_t motion_applied_action_receipt_tag;
    uint32_t motion_direction;
    uint32_t motion_speed_x100;
    uint64_t motion_capture_time_ms;
    uint32_t motion_age_ms;
    uint64_t assembled_at_ms;
    uint32_t sensor_input_max_age_ms;
    uint32_t position_max_age_ms;
    uint32_t motion_max_age_ms;
    uint32_t max_input_skew_ms;
    int32_t position_min_raw_count;
    int32_t position_max_raw_count;
    uint32_t maximum_motion_speed_x100;
    uint32_t post_stop_required;
    uint32_t post_stop_counter_present;
    uint32_t post_stop_barrier_sample_counter;
    uint32_t stop_receipt_tag;
    uint64_t stop_confirmed_at_ms;
    uint64_t post_stop_input_deadline_ms;
} SafetyInputSnapshot;

/*
 * 函数用途：把同一安全会话的传感器、位置和运动值副本构造成复合输入。
 * 调用场景：候选 fake-port 测试，以及未来唯一 SafetyInputPort 的纯校验核心。
 * 关键约束：源与输出任意重叠时在内容访问前拒绝并保持对象；其它失败清空独立输出。
 */
SafetyInputSnapshotResult SafetyInputSnapshot_Build(
    const SafetyInputAssembly *assembly,
    SafetyInputSnapshot *out_snapshot);

/*
 * 函数用途：重新校验冻结复合输入的全部字段关系、内容 CRC32C 和反码。
 * 调用场景：控制核消费前或候选故障注入后进行完整性复核。
 * 关键约束：只接受规范化快照；不重新读取任何来源，也不把内容封印解释为权限 receipt。
 */
bool SafetyInputSnapshot_IsValid(const SafetyInputSnapshot *snapshot);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_INPUT_SNAPSHOT_INTERNAL_H_ */
