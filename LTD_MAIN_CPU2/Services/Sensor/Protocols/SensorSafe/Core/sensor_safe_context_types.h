/*
 * 模块职责：集中定义 Bus、Monitor 的共享内存布局和回调类型。
 * 类型边界：先完成结构定义再建立别名，所有接口头均先获得完整上下文类型。
 * 布局边界：仅移动既有定义，不改变成员、顺序、宽度和协议编解码规则。
 */
#ifndef SENSOR_SAFE_CONTEXT_TYPES_H_
#define SENSOR_SAFE_CONTEXT_TYPES_H_

#include "Core/sensor_safe_endpoint.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    SensorSafeProfileKey profile_key;
    uint64_t session_id;
    uint64_t rx_sof_time_ms;
    uint64_t rx_complete_time_ms;
    uint64_t expire_time_ms;
    uint32_t stream_seq;
    uint32_t sample_counter;
    uint32_t profile_config_crc32;
    uint32_t safety_param_crc32;
    uint32_t effective_age_ms;
    uint16_t data_age_ms;
    uint16_t safety_status;
    uint16_t safety_diag;
    uint8_t source_address;
    uint8_t profile_payload_len;
    uint8_t wire_format_version; /* 保留发布该快报时已绑定的解释规则。 */
    uint8_t profile_payload[SENSOR_SAFE_MAX_PROFILE_PAYLOAD_LEN];
    uint32_t generation;
} SensorSafeSnapshot;

struct SensorSafeMonitorContext {
    SensorSafeSnapshot slots[2];
    const SensorSafeProfileContract *contract;
    uint64_t expected_session_id;
    uint64_t start_response_complete_ms;
    uint64_t first_frame_deadline_ms;
    uint64_t snapshot_expire_time_ms;
    uint64_t last_sof_time_ms;
    uint32_t expected_profile_config_crc32;
    uint32_t expected_safety_param_crc32;
    uint32_t last_stream_seq;
    uint32_t last_sample_counter;
    uint32_t generation;
    uint32_t publish_count;
    uint32_t invalidate_count;
    SensorSafeResult invalid_reason;
    uint8_t expected_source_address;
    uint8_t active_slot;
    uint8_t armed;
    uint8_t valid;
    uint8_t received_first_frame;
    uint8_t sequence_exhaustion_pending;
};

typedef struct SensorSafeMonitorContext SensorSafeMonitorContext;

typedef enum {
    SENSOR_SAFE_BUS_OFFLINE = 0,
    SENSOR_SAFE_BUS_CONTROL_READY,
    SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY,
    SENSOR_SAFE_BUS_EXITING_RX_ONLY,
    SENSOR_SAFE_BUS_ENDPOINT_RECOVERING,
    SENSOR_SAFE_BUS_RECOVERING,
    SENSOR_SAFE_BUS_SAFE_LOCKED
} SensorSafeBusState;

typedef struct {
    uint64_t session_id;
    uint64_t request_start_ms;
    uint64_t deadline_ms;
    uint32_t host_nonce;
    uint16_t transaction_seq;
    uint8_t endpoint_index;
    uint8_t command;
    uint8_t active;
} SensorSafePendingTransaction;

/* Monitor 已完整定义，Bus 回调只引用同一公共上下文类型。 */

typedef SensorSafeResult (*SensorSafeBusInvalidateFn)(
    SensorSafeMonitorContext *monitor_context,
    SensorSafeResult reason);

struct SensorSafeBusContext {
    SensorSafeEndpointContext endpoints[SENSOR_SAFE_ENDPOINT_COUNT];
    SensorSafePendingTransaction pending;
    SensorSafeBusInvalidateFn invalidate_snapshot;
    SensorSafeMonitorContext *invalidate_monitor_context;
    uint64_t silence_deadline_ms;
    uint16_t last_transaction_seq;
    uint32_t transition_count;
    uint32_t pending_reject_count;
    uint32_t wrong_source_count;
    uint32_t timeout_count;
    SensorSafeResult last_failure;
    SensorSafeBusState state;
    uint8_t active_endpoint_index;
    uint8_t silence_pending;
};

typedef struct SensorSafeBusContext SensorSafeBusContext;

/* 上下文相关回调统一声明，使各编译单元按同一顺序获得类型。 */
typedef SensorSafeResult (*SensorSafeTransportViolationFn)(
    SensorSafeBusContext *bus_context,
    SensorSafeResult reason);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_SAFE_CONTEXT_TYPES_H_ */
