/* 纯RAM SensorSafe对端，不持HAL、Service、Monitor或生产准入。 */
#ifndef APP_INTERFACE_SIMULATION_PEER_H_
#define APP_INTERFACE_SIMULATION_PEER_H_

#if (defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))

#include "Protocols/SensorSafe/Core/sensor_safe_frame.h"
#include "Protocols/SensorSafe/Runtime/sensor_safe_transport.h"
#include "Protocols/SensorSafe/Profiles/sensor_safe_profile_dm4.h"

#define APP_INTERFACE_SIMULATION_BAUDRATE 9600U
#define APP_INTERFACE_SIMULATION_FIRST_BYTE_MS \
    ((10U * 1000U + APP_INTERFACE_SIMULATION_BAUDRATE - 1U) / \
     APP_INTERFACE_SIMULATION_BAUDRATE)
#define APP_INTERFACE_SIMULATION_RUNTIME_WIRE_MS \
    ((SENSOR_SAFE_DM4_FRAME_LEN * 10U * 1000U + \
      APP_INTERFACE_SIMULATION_BAUDRATE - 1U) / APP_INTERFACE_SIMULATION_BAUDRATE)

typedef enum {
    APP_INTERFACE_SIMULATION_PEER_UNIDENTIFIED = 0,
    APP_INTERFACE_SIMULATION_PEER_READY,
    APP_INTERFACE_SIMULATION_PEER_STREAMING,
    APP_INTERFACE_SIMULATION_PEER_STOPPED,
    APP_INTERFACE_SIMULATION_PEER_FAILED
} AppInterfaceSimulationPeerState;

typedef struct {
    uint8_t sensor_address;
    uint64_t device_id;
    uint32_t catalog_crc32;
    uint32_t sensor_nonce;
    uint32_t report_period_ms;
    SensorSafeProfileKey key;
    uint32_t profile_config_crc32;
    uint32_t safety_param_crc32;
} AppInterfaceSimulationPeerConfig;

typedef struct {
    uint8_t bytes[SENSOR_SAFE_MAX_FRAME_LEN];
    size_t length;
    uint64_t sof_ms;
    uint64_t complete_ms;
} AppInterfaceSimulationFrame;

typedef struct {
    AppInterfaceSimulationPeerConfig config;
    SensorSafeDm4Payload sample;
    AppInterfaceSimulationPeerState state;
    uint64_t session_id;
    SensorSafeResult last_result;
    uint64_t next_sof_ms;
    uint64_t last_now_ms;
    uint32_t next_sensor_nonce;
    uint32_t last_host_nonce;
    uint32_t stream_seq;
    uint32_t sample_counter;
    uint16_t last_transaction_seq;
    AppInterfaceSimulationFrame pending_runtime;
    uint8_t initialized;
    uint8_t clock_seen;
    uint8_t start_used;
    uint8_t sensor_nonce_exhausted;
    uint8_t sequence_exhausted;
    uint8_t runtime_pending;
    /* 通用传输适配仅保存RAM线数据；时钟与接收时间仍由同一调用域显式提供。 */
    uint8_t (*transport_clock)(void *, uint64_t *);
    void *transport_clock_context;
    uint8_t transport_request[SENSOR_SAFE_CTRL_MAX_FRAME_LEN];
    size_t transport_request_len;
    uint64_t transport_request_complete_ms;
    uint64_t transport_now_ms;
    AppInterfaceSimulationFrame transport_response;
    AppInterfaceSimulationFrame transport_received;
    uint8_t transport_request_pending;
    uint8_t transport_response_pending;
    uint8_t transport_bound;
    uint8_t transport_clock_seen;
} AppInterfaceSimulationPeer;

/* 只绑定RAM传输回调，不能装作UART资格；对象和时钟上下文须持续有效，不得重复绑定清历史。 */
SensorSafeResult AppInterfaceSimulationPeer_BindTransport(AppInterfaceSimulationPeer *,
    uint8_t (*clock)(void *, uint64_t *), void *clock_context, SensorSafeTransportOps *);
/* 返回完整控制响应及其原始线时，不生成提前完成或业务样本。 */
SensorSafeResult AppInterfaceSimulationPeer_TakeControl(AppInterfaceSimulationPeer *,
    uint64_t now_ms, AppInterfaceSimulationFrame *);
/* 数据源共用入口：先处理控制线数据，再交付已冻结运行帧；没有完整帧返回TIMEOUT。 */
SensorSafeResult AppInterfaceSimulationPeer_TakeFrame(AppInterfaceSimulationPeer *,
    uint64_t now_ms, AppInterfaceSimulationFrame *);

/* Init建立一次独立运行，身份与摘要均须显式给出。 */
SensorSafeResult AppInterfaceSimulationPeer_Init(
    AppInterfaceSimulationPeer *context,
    const AppInterfaceSimulationPeerConfig *config,
    const SensorSafeDm4Payload *sample);

/* 请求接收完成时调用，响应时间按9600/8N1建模。 */
SensorSafeResult AppInterfaceSimulationPeer_HandleControl(
    AppInterfaceSimulationPeer *context,
    const uint8_t *request, size_t request_len,
    uint64_t request_complete_ms,
    AppInterfaceSimulationFrame *response);

SensorSafeResult AppInterfaceSimulationPeer_SetSample(
    AppInterfaceSimulationPeer *context, const SensorSafeDm4Payload *sample);

/* 在计划SOF冻结当前样本，完成时不重新采样。 */
SensorSafeResult AppInterfaceSimulationPeer_FreezeRuntimeAtSof(
    AppInterfaceSimulationPeer *context, uint64_t sof_ms);

/* 最多取一帧到期数据；TIMEOUT表示无帧且不改状态。 */
SensorSafeResult AppInterfaceSimulationPeer_TakeRuntime(
    AppInterfaceSimulationPeer *context, uint64_t now_ms,
    AppInterfaceSimulationFrame *frame);

/* 只停止本RAM源，不是实际STOP或释放回执。 */
SensorSafeResult AppInterfaceSimulationPeer_Stop(AppInterfaceSimulationPeer *context);

#endif
#endif
