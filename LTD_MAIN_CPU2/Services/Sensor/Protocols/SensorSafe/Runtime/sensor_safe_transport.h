/*
 * 模块职责：提供与 UART6 无关的 SensorSafe 收发回调抽象和 RX-only 发送硬门禁。
 * 平台边界：本模块不访问 HAL、DMA 或系统时钟，SOF 和 complete 时间由 service 调用方显式提供。
 * 执行边界：公开接口及 send/receive 回调只能由 SensorSafe 串行任务域调用，不得在 ISR/DMA 回调中直接调用。
 */
#ifndef SENSOR_SAFE_TRANSPORT_H_
#define SENSOR_SAFE_TRANSPORT_H_

#include "Core/sensor_safe_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    SENSOR_SAFE_TRANSPORT_CONTROL_TXRX = 0,
    SENSOR_SAFE_TRANSPORT_RUNTIME_REPORT_RX_ONLY,
    SENSOR_SAFE_TRANSPORT_RECOVERY_CONTROL,
    SENSOR_SAFE_TRANSPORT_DISABLED
} SensorSafeTransportMode;

/* 平台适配层定义该不透明对象的实际内容，协议层只保存并原样回传其地址。 */
typedef struct SensorSafeTransportPlatformContext
    SensorSafeTransportPlatformContext;

/* Transport 只持有不完整类型指针；Bus 的完整布局仍由 Core 头文件拥有。 */
typedef struct SensorSafeBusContext SensorSafeBusContext;

typedef SensorSafeResult (*SensorSafeTransportSendFn)(
    SensorSafeTransportPlatformContext *platform_context,
    const uint8_t *frame,
    size_t frame_len);

typedef SensorSafeResult (*SensorSafeTransportReceiveFn)(
    SensorSafeTransportPlatformContext *platform_context,
    uint8_t *frame,
    size_t frame_capacity,
    size_t *frame_len,
    uint32_t timeout_ms);

typedef SensorSafeResult (*SensorSafeTransportViolationFn)(
    SensorSafeBusContext *bus_context,
    SensorSafeResult reason);

typedef struct {
    SensorSafeTransportSendFn send;
    SensorSafeTransportReceiveFn receive;
    SensorSafeTransportPlatformContext *platform_context;
} SensorSafeTransportOps;

typedef struct {
    SensorSafeTransportOps ops;
    SensorSafeTransportViolationFn violation_callback;
    SensorSafeBusContext *violation_bus_context;
    uint32_t tx_count;
    uint32_t rx_count;
    uint32_t tx_blocked_count;
    uint32_t platform_error_count;
    SensorSafeResult last_result;
    SensorSafeTransportMode mode;
} SensorSafeTransportContext;

/*
 * 函数用途：初始化平台无关回调和默认 CONTROL_TXRX 模式。
 * 调用场景：SensorSafe service 初始化时调用，不直接初始化或修改 UART6。
 * 关键约束：send 和 receive 必须由平台层提供；只允许在 service 所属串行任务域执行，不得由 ISR/DMA 直接调用或绕过本模块发送安全帧。
 */
SensorSafeResult SensorSafeTransport_Init(
    SensorSafeTransportContext *context,
    const SensorSafeTransportOps *ops);

/*
 * 函数用途：绑定本地发送门禁违规时需要锁存的唯一 SensorSafe 总线。
 * 调用场景：service 完成 bus 和 transport 初始化后调用一次。
 * 关键约束：回调不得重入 Send；违规时 transport 会先禁用自身，再同步通知 bus。
 */
void SensorSafeTransport_BindViolationCallback(
    SensorSafeTransportContext *context,
    SensorSafeTransportViolationFn callback,
    SensorSafeBusContext *bus_context);

/*
 * 函数用途：由总线管理器切换控制、RX-only、恢复或禁用模式。
 * 调用场景：状态转换完成后由 client/service 同步传输权限。
 * 关键约束：普通业务层不得直接借此绕过 RX-only 门禁。
 */
SensorSafeResult SensorSafeTransport_SetMode(
    SensorSafeTransportContext *context,
    SensorSafeTransportMode mode);

/*
 * 函数用途：在模式门禁通过后调用平台回调实际发送一个完整控制帧。
 * 调用场景：client 已分配新事务号并完成逐字段编码后调用。
 * 关键约束：仅串行任务上下文可调用，不得从 ISR/DMA 直接进入；RX-only 和 disabled 硬拒绝，恢复模式只允许 HELLO 或 STOP。
 */
SensorSafeResult SensorSafeTransport_Send(
    SensorSafeTransportContext *context,
    const uint8_t *frame,
    size_t frame_len);

/*
 * 函数用途：通过平台回调读取一个完整候选帧，不解释或生成时间戳。
 * 调用场景：控制响应轮询或平台接收适配器使用。
 * 关键约束：仅串行任务上下文可调用，平台回调可在 timeout_ms 内等待，不得从 ISR/DMA 直接进入；调用方必须另外提供同帧 SOF 和 complete 时间。
 */
SensorSafeResult SensorSafeTransport_Receive(
    SensorSafeTransportContext *context,
    uint8_t *frame,
    size_t frame_capacity,
    size_t *frame_len,
    uint32_t timeout_ms);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_SAFE_TRANSPORT_H_ */
