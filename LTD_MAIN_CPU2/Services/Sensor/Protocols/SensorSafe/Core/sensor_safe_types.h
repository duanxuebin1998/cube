/*
 * 模块职责：集中定义传感器安全通信协议的线格式常量、结果码和公共数据结构。
 * 分层归属：Core，供帧、端点、Profile 和运行态模块共同依赖。
 * 编码边界：所有多字节字段均按小端逐字段编解码，禁止依赖 C 结构体布局或对齐。
 * 安全边界：候选 Profile 可以用于离线解析，但只有完成全部准入证据后才允许建立安全流。
 */
#ifndef SENSOR_SAFE_TYPES_H_
#define SENSOR_SAFE_TYPES_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* SensorSafe 公共同步、版本和帧类型常量。 */
#define SENSOR_SAFE_SOF0                         0xA5U
#define SENSOR_SAFE_SOF1                         0x5AU
#define SENSOR_SAFE_WIRE_FORMAT_VERSION             0x02U
#define SENSOR_SAFE_SSC1_WIRE_VERSION               0x03U

/* DM4 V6.32 规则集 2 的固定事务及快报检查值。 */
#define SENSOR_SAFE_SSC1_HELLO_TIMEOUT_MS            3000U
#define SENSOR_SAFE_SSC1_START_TIMEOUT_MS            700U
#define SENSOR_SAFE_SSC1_STOP_TIMEOUT_MS             150U
#define SENSOR_SAFE_SSC1_REPORT_RECEIVE_MS           110U
#define SENSOR_SAFE_SSC1_PUBLISH_MS                  10U
#define SENSOR_SAFE_SSC1_INTERBYTE_MS                5U
#define SENSOR_SAFE_SSC1_SOURCE_AGE_MS               50U
#define SENSOR_SAFE_PAYLOAD_VERSION              0x01U
#define SENSOR_SAFE_CPU2_ADDRESS                 0x01U
#define SENSOR_SAFE_CTRL_REQ_FRAME_TYPE          0xC1U
#define SENSOR_SAFE_CTRL_RSP_FRAME_TYPE          0xC2U
#define SENSOR_SAFE_RUNTIME_REPORT_FRAME_TYPE            0xA2U

/* 控制事务序号边界；全 1 值只表示终止，不得编码为有效事务。 */
#define SENSOR_SAFE_TRANSACTION_SEQ_INVALID      0x0000U
#define SENSOR_SAFE_TRANSACTION_SEQ_MAX_NORMAL   0xFFFEU
#define SENSOR_SAFE_TRANSACTION_SEQ_TERMINAL     0xFFFFU

/* 运行流序号和本地 Monitor 代次边界；保留值不得发布为正常快照。 */
#define SENSOR_SAFE_RUNTIME_SEQUENCE_INVALID         0x00000000UL
#define SENSOR_SAFE_RUNTIME_SEQUENCE_MAX_NORMAL      0xFFFFFFFEUL
#define SENSOR_SAFE_RUNTIME_SEQUENCE_TERMINAL        0xFFFFFFFFUL
#define SENSOR_SAFE_MONITOR_GENERATION_MAX_NORMAL    0xFFFFFFFDUL
#define SENSOR_SAFE_MONITOR_GENERATION_TERMINAL      0xFFFFFFFEUL
#define SENSOR_SAFE_MONITOR_GENERATION_INVALID       0xFFFFFFFFUL

/* SensorSafe 控制帧和运行帧长度边界。 */
#define SENSOR_SAFE_CRC_LEN                      4U
#define SENSOR_SAFE_CTRL_HEADER_LEN              20U
#define SENSOR_SAFE_CTRL_MIN_FRAME_LEN           24U
#define SENSOR_SAFE_CTRL_MAX_FRAME_LEN           64U
#define SENSOR_SAFE_CTRL_MAX_PAYLOAD_LEN         40U
#define SENSOR_SAFE_RUNTIME_REPORT_HEADER_LEN            44U
#define SENSOR_SAFE_RUNTIME_REPORT_MIN_FRAME_LEN         48U
#define SENSOR_SAFE_RUNTIME_REPORT_MAX_FRAME_LEN         120U
#define SENSOR_SAFE_MAX_PROFILE_PAYLOAD_LEN      72U
#define SENSOR_SAFE_MAX_FRAME_LEN                120U

/* 三条控制命令的固定负载和整帧长度。 */
#define SENSOR_SAFE_HELLO_REQ_PAYLOAD_LEN        8U
#define SENSOR_SAFE_HELLO_RSP_PAYLOAD_LEN        16U
#define SENSOR_SAFE_START_PAYLOAD_LEN            12U
#define SENSOR_SAFE_STOP_PAYLOAD_LEN             0U
#define SENSOR_SAFE_HELLO_REQ_FRAME_LEN          32U
#define SENSOR_SAFE_HELLO_RSP_FRAME_LEN          40U
#define SENSOR_SAFE_START_FRAME_LEN              36U
#define SENSOR_SAFE_STOP_FRAME_LEN               24U

#if (SENSOR_SAFE_CTRL_MIN_FRAME_LEN != \
     (SENSOR_SAFE_CTRL_HEADER_LEN + SENSOR_SAFE_CRC_LEN))
#error "sensor safe control minimum length is inconsistent"
#endif

#if (SENSOR_SAFE_CTRL_MAX_FRAME_LEN != \
     (SENSOR_SAFE_CTRL_HEADER_LEN + SENSOR_SAFE_CTRL_MAX_PAYLOAD_LEN + \
      SENSOR_SAFE_CRC_LEN))
#error "sensor safe control maximum length is inconsistent"
#endif

#if (SENSOR_SAFE_RUNTIME_REPORT_MAX_FRAME_LEN != \
     (SENSOR_SAFE_RUNTIME_REPORT_HEADER_LEN + SENSOR_SAFE_MAX_PROFILE_PAYLOAD_LEN + \
      SENSOR_SAFE_CRC_LEN))
#error "sensor safe active maximum length is inconsistent"
#endif

#if ((SENSOR_SAFE_HELLO_REQ_FRAME_LEN != \
      (SENSOR_SAFE_CTRL_HEADER_LEN + SENSOR_SAFE_HELLO_REQ_PAYLOAD_LEN + \
       SENSOR_SAFE_CRC_LEN)) || \
     (SENSOR_SAFE_HELLO_RSP_FRAME_LEN != \
      (SENSOR_SAFE_CTRL_HEADER_LEN + SENSOR_SAFE_HELLO_RSP_PAYLOAD_LEN + \
       SENSOR_SAFE_CRC_LEN)) || \
     (SENSOR_SAFE_START_FRAME_LEN != \
      (SENSOR_SAFE_CTRL_HEADER_LEN + SENSOR_SAFE_START_PAYLOAD_LEN + \
       SENSOR_SAFE_CRC_LEN)) || \
     (SENSOR_SAFE_STOP_FRAME_LEN != SENSOR_SAFE_CTRL_MIN_FRAME_LEN))
#error "sensor safe fixed control command length is inconsistent"
#endif

/* 控制帧字段偏移，均从 SOF0 首字节起算。 */
#define SENSOR_SAFE_CTRL_OFFSET_FRAME_TYPE       2U
#define SENSOR_SAFE_CTRL_OFFSET_FRAME_LEN        3U
#define SENSOR_SAFE_CTRL_OFFSET_SRC_ID           4U
#define SENSOR_SAFE_CTRL_OFFSET_DST_ID           5U
#define SENSOR_SAFE_CTRL_OFFSET_WIRE_FORMAT_VERSION 6U
#define SENSOR_SAFE_CTRL_OFFSET_COMMAND          7U
#define SENSOR_SAFE_CTRL_OFFSET_TRANSACTION_SEQ  8U
#define SENSOR_SAFE_CTRL_OFFSET_RESULT_CODE      10U
#define SENSOR_SAFE_CTRL_OFFSET_RESERVED0        11U
#define SENSOR_SAFE_CTRL_OFFSET_SESSION_ID       12U
#define SENSOR_SAFE_CTRL_OFFSET_PAYLOAD          20U

/* 运行帧公共头字段偏移，Profile 负载从偏移 44 开始。 */
#define SENSOR_SAFE_RUNTIME_REPORT_OFFSET_FRAME_TYPE        2U
#define SENSOR_SAFE_RUNTIME_REPORT_OFFSET_FRAME_LEN         3U
#define SENSOR_SAFE_RUNTIME_REPORT_OFFSET_SRC_ID            4U
#define SENSOR_SAFE_RUNTIME_REPORT_OFFSET_DST_ID            5U
#define SENSOR_SAFE_RUNTIME_REPORT_OFFSET_WIRE_FORMAT_VERSION  6U
#define SENSOR_SAFE_RUNTIME_REPORT_OFFSET_SENSOR_TYPE       7U
#define SENSOR_SAFE_RUNTIME_REPORT_OFFSET_PROFILE_ID        8U
#define SENSOR_SAFE_RUNTIME_REPORT_OFFSET_PROFILE_VERSION   9U
#define SENSOR_SAFE_RUNTIME_REPORT_OFFSET_SAFETY_FUNCTION   10U
#define SENSOR_SAFE_RUNTIME_REPORT_OFFSET_HEADER_FLAGS      11U
#define SENSOR_SAFE_RUNTIME_REPORT_OFFSET_SESSION_ID        12U
#define SENSOR_SAFE_RUNTIME_REPORT_OFFSET_STREAM_SEQ        20U
#define SENSOR_SAFE_RUNTIME_REPORT_OFFSET_SAMPLE_COUNTER    24U
#define SENSOR_SAFE_RUNTIME_REPORT_OFFSET_DATA_AGE_MS       28U
#define SENSOR_SAFE_RUNTIME_REPORT_OFFSET_RESERVED0         30U
#define SENSOR_SAFE_RUNTIME_REPORT_OFFSET_PROFILE_CONFIG    32U
#define SENSOR_SAFE_RUNTIME_REPORT_OFFSET_SAFETY_PARAM      36U
#define SENSOR_SAFE_RUNTIME_REPORT_OFFSET_SAFETY_STATUS     40U
#define SENSOR_SAFE_RUNTIME_REPORT_OFFSET_SAFETY_DIAG       42U
#define SENSOR_SAFE_RUNTIME_REPORT_OFFSET_PROFILE_PAYLOAD   44U

/* 公共安全状态位和允许掩码。 */
#define SENSOR_SAFE_STATUS_SNAPSHOT_COHERENT     (1U << 0U)
#define SENSOR_SAFE_STATUS_DATA_VALID            (1U << 1U)
#define SENSOR_SAFE_STATUS_MODE_MATCH            (1U << 2U)
#define SENSOR_SAFE_STATUS_STREAM_ACTIVE         (1U << 3U)
#define SENSOR_SAFE_STATUS_CONFIG_MATCH          (1U << 4U)
#define SENSOR_SAFE_STATUS_SELF_TEST_OK          (1U << 5U)
#define SENSOR_SAFE_STATUS_MEASURE_STABLE        (1U << 6U)
#define SENSOR_SAFE_STATUS_ALLOWED_MASK          0x007FU

/* 公共安全诊断位和允许掩码。 */
#define SENSOR_SAFE_DIAG_SAMPLE_STALE                    (1U << 0U)
#define SENSOR_SAFE_DIAG_SAMPLE_FROZEN                   (1U << 1U)
#define SENSOR_SAFE_DIAG_LOCAL_TIMING_ERROR              (1U << 2U)
#define SENSOR_SAFE_DIAG_UNAUTHORIZED_TX_ERROR           (1U << 3U)
#define SENSOR_SAFE_DIAG_LOW_SIGNAL_QUALITY              (1U << 4U)
#define SENSOR_SAFE_DIAG_CONFIG_OR_CALIBRATION_INVALID   (1U << 5U)
#define SENSOR_SAFE_DIAG_SELF_TEST_ERROR                 (1U << 6U)
#define SENSOR_SAFE_DIAG_ACQUISITION_CHAIN_ERROR         (1U << 7U)
#define SENSOR_SAFE_DIAG_POWER_INVALID                   0x0100U
#define SENSOR_SAFE_DIAG_INTERNAL_COMM_ERROR             0x0200U
#define SENSOR_SAFE_DIAG_VALUE_OR_RATE_ERROR             0x0400U
#define SENSOR_SAFE_DIAG_STREAM_BUFFER_ERROR             0x0800U
#define SENSOR_SAFE_DIAG_PROFILE_DATA_INVALID            0x1000U
#define SENSOR_SAFE_DIAG_MODE_OR_STATE_INVALID           0x2000U
#define SENSOR_SAFE_DIAG_ALLOWED_MASK \
    (SENSOR_SAFE_DIAG_SAMPLE_STALE | \
     SENSOR_SAFE_DIAG_SAMPLE_FROZEN | \
     SENSOR_SAFE_DIAG_LOCAL_TIMING_ERROR | \
     SENSOR_SAFE_DIAG_UNAUTHORIZED_TX_ERROR | \
     SENSOR_SAFE_DIAG_LOW_SIGNAL_QUALITY | \
     SENSOR_SAFE_DIAG_CONFIG_OR_CALIBRATION_INVALID | \
     SENSOR_SAFE_DIAG_SELF_TEST_ERROR | \
     SENSOR_SAFE_DIAG_ACQUISITION_CHAIN_ERROR | \
     SENSOR_SAFE_DIAG_POWER_INVALID | \
     SENSOR_SAFE_DIAG_INTERNAL_COMM_ERROR | \
     SENSOR_SAFE_DIAG_VALUE_OR_RATE_ERROR | \
     SENSOR_SAFE_DIAG_STREAM_BUFFER_ERROR | \
     SENSOR_SAFE_DIAG_PROFILE_DATA_INVALID | \
     SENSOR_SAFE_DIAG_MODE_OR_STATE_INVALID)
/* Profile 生产准入证据位，缺少任一位均不得建立安全流。 */
#define SENSOR_SAFE_ADMISSION_THRESHOLDS_FROZEN      (1UL << 0U)
#define SENSOR_SAFE_ADMISSION_RANGES_FROZEN          (1UL << 1U)
#define SENSOR_SAFE_ADMISSION_DIAG_MATRIX_FROZEN     (1UL << 2U)
#define SENSOR_SAFE_ADMISSION_PARAM_MANIFEST_FROZEN  (1UL << 3U)
#define SENSOR_SAFE_ADMISSION_CONTRACT_CRC_FROZEN    (1UL << 4U)
#define SENSOR_SAFE_ADMISSION_TEST_VECTORS_FROZEN    (1UL << 5U)
#define SENSOR_SAFE_ADMISSION_CRC_BUDGET_APPROVED    (1UL << 6U)
#define SENSOR_SAFE_ADMISSION_FTTI_APPROVED          (1UL << 7U)
#define SENSOR_SAFE_ADMISSION_REQUIRED_MASK \
    (SENSOR_SAFE_ADMISSION_THRESHOLDS_FROZEN | \
     SENSOR_SAFE_ADMISSION_RANGES_FROZEN | \
     SENSOR_SAFE_ADMISSION_DIAG_MATRIX_FROZEN | \
     SENSOR_SAFE_ADMISSION_PARAM_MANIFEST_FROZEN | \
     SENSOR_SAFE_ADMISSION_CONTRACT_CRC_FROZEN | \
     SENSOR_SAFE_ADMISSION_TEST_VECTORS_FROZEN | \
     SENSOR_SAFE_ADMISSION_CRC_BUDGET_APPROVED | \
     SENSOR_SAFE_ADMISSION_FTTI_APPROVED)
/* SensorSafe 控制命令空间。 */
typedef enum {
    SENSOR_SAFE_CMD_HELLO = 0x01,
    SENSOR_SAFE_CMD_START_STREAM = 0x20,
    SENSOR_SAFE_CMD_STOP_STREAM = 0x21
} SensorSafeCommand;

/* SensorSafe 控制响应结果码。 */
typedef enum {
    SENSOR_SAFE_WIRE_OK = 0x00,
    SENSOR_SAFE_WIRE_UNSUPPORTED_FORMAT_VERSION = 0x01,
    SENSOR_SAFE_WIRE_UNKNOWN_COMMAND = 0x02,
    SENSOR_SAFE_WIRE_INVALID_LENGTH = 0x03,
    SENSOR_SAFE_WIRE_INVALID_STATE = 0x04,
    SENSOR_SAFE_WIRE_SESSION_MISMATCH = 0x05,
    SENSOR_SAFE_WIRE_PROFILE_MISMATCH = 0x06,
    SENSOR_SAFE_WIRE_CONFIG_MISMATCH = 0x07,
    SENSOR_SAFE_WIRE_IDENTITY_MISMATCH = 0x08,
    SENSOR_SAFE_WIRE_BUSY = 0x09,
    SENSOR_SAFE_WIRE_INTERNAL_FAULT = 0x0A,
    SENSOR_SAFE_WIRE_RESERVED_NONZERO = 0x0B
} SensorSafeWireResult;

/* SensorSafe 本地编解码、Profile 和状态机共用的失败原因。 */
typedef enum {
    SENSOR_SAFE_OK = 0,
    SENSOR_SAFE_INVALID_ARGUMENT,
    SENSOR_SAFE_BUFFER_TOO_SMALL,
    SENSOR_SAFE_BAD_SOF,
    SENSOR_SAFE_BAD_LENGTH,
    SENSOR_SAFE_BAD_FRAME_TYPE,
    SENSOR_SAFE_BAD_WIRE_FORMAT_VERSION,
    SENSOR_SAFE_BAD_COMMAND,
    SENSOR_SAFE_BAD_TRANSACTION_SEQ,
    SENSOR_SAFE_BAD_RESULT_CODE,
    SENSOR_SAFE_BAD_RESERVED,
    SENSOR_SAFE_BAD_SESSION,
    SENSOR_SAFE_BAD_CRC,
    SENSOR_SAFE_BAD_PROFILE,
    SENSOR_SAFE_PROFILE_NOT_ADMITTED,
    SENSOR_SAFE_BAD_PROFILE_CONFIG,
    SENSOR_SAFE_BAD_SAFETY_PARAM,
    SENSOR_SAFE_BAD_STATUS,
    SENSOR_SAFE_BAD_DIAGNOSTIC,
    SENSOR_SAFE_DATA_INVALID,
    SENSOR_SAFE_DATA_STALE,
    SENSOR_SAFE_BUSY,
    SENSOR_SAFE_TX_BLOCKED,
    SENSOR_SAFE_TIMEOUT,
    SENSOR_SAFE_WRONG_SOURCE,
    SENSOR_SAFE_BAD_SEQUENCE,
    SENSOR_SAFE_DEADLINE_EXPIRED,
    SENSOR_SAFE_STATE_ERROR,
    SENSOR_SAFE_SNAPSHOT_INVALID,
    SENSOR_SAFE_IDENTITY_CONFLICT,
    SENSOR_SAFE_SEQUENCE_EXHAUSTED,
    SENSOR_SAFE_MONITOR_GENERATION_EXHAUSTED
} SensorSafeResult;

/* Profile 的唯一选择键。 */
typedef struct {
    uint8_t sensor_type;
    uint8_t profile_id;
    uint8_t profile_version;
    uint8_t safety_function_id;
} SensorSafeProfileKey;

/* 控制帧编码输入或解码后的零拷贝字段视图。 */
typedef struct {
    uint8_t frame_type;
    uint8_t src_id;
    uint8_t dst_id;
    uint8_t command;
    uint16_t transaction_seq;
    uint8_t result_code;
    uint64_t session_id;
    const uint8_t *payload;
    uint8_t payload_len;
} SensorSafeControlFields;

/* 完整控制帧解码结果，payload 指向调用方原始接收缓冲区。 */
typedef struct {
    SensorSafeControlFields fields;
    uint8_t frame_len;
    uint32_t received_crc32c;
} SensorSafeControlFrame;

/* HELLO 请求的 8 字节负载。 */
typedef struct {
    uint8_t payload_version;
    uint8_t expected_sensor_type;
    uint32_t host_nonce;
} SensorSafeHelloRequest;

/* HELLO 成功响应的 16 字节负载。 */
typedef struct {
    uint8_t payload_version;
    uint8_t sensor_type;
    uint8_t sensor_state;
    uint64_t device_id;
    uint32_t profile_catalog_crc32;
} SensorSafeHelloResponse;

/* START_STREAM 请求与成功响应共用的 12 字节负载。 */
typedef struct {
    uint8_t payload_version;
    uint8_t profile_id;
    uint8_t profile_version;
    uint8_t safety_function_id;
    uint32_t profile_config_crc32;
    uint32_t safety_param_crc32;
} SensorSafeStartPayload;

/* 运行帧编码输入或解码后的零拷贝字段视图。 */
typedef struct {
    uint8_t src_id;
    uint8_t dst_id;
    SensorSafeProfileKey profile_key;
    uint64_t session_id;
    uint32_t stream_seq;
    uint32_t sample_counter;
    uint16_t data_age_ms;
    uint32_t profile_config_crc32;
    uint32_t safety_param_crc32;
    uint16_t safety_status;
    uint16_t safety_diag;
    const uint8_t *profile_payload;
    uint8_t profile_payload_len;
} SensorSafeRuntimeReportFields;

/* 完整运行帧解码结果，Profile 负载指向调用方原始接收缓冲区。 */
typedef struct {
    SensorSafeRuntimeReportFields fields;
    uint8_t frame_len;
    uint32_t received_crc32c;
} SensorSafeRuntimeReport;

/* Profile 固定时序，全部值都参与 profile_config_crc32。 */
typedef struct {
    uint16_t report_period_ms;
    uint16_t min_inter_report_ms;
    uint16_t max_inter_report_ms;
    uint16_t first_report_timeout_ms;
    uint16_t stop_window_ms;
    uint16_t bus_idle_guard_ms;
    uint16_t silence_confirm_ms;
    uint16_t max_data_age_ms;
} SensorSafeProfileTiming;

/* 只读编译期 Profile 契约。 */
typedef struct {
    SensorSafeProfileKey key;
    uint8_t payload_len;
    uint16_t required_field_mask;
    SensorSafeProfileTiming timing;
    /* 候选阶段的运行时准入门禁，不改变协议已经定义的 28 字节配置摘要输入。 */
    uint32_t max_sample_counter_delta;
    uint32_t profile_contract_crc32;
    uint32_t profile_config_crc32;
    uint16_t whole_frame_reject_diag_mask;
    uint16_t safety_param_manifest_version;
    uint32_t admission_evidence;
    uint8_t production_admitted;
    uint8_t wire_format_version; /* 零采用原 0x02 基线，0x03 须明确绑定。 */
    const char *name;
} SensorSafeProfileContract;

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_SAFE_TYPES_H_ */
