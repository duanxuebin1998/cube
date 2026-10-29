/*
 * 模块职责：把应用唯一 SensorSafe 服务接入主循环和线程态接收分发。
 * 集成边界：配置只绑定真实端口和端点，不授予 UART 接管、HELLO 或 START 权限。
 * 调用约束：所有入口属于应用串行线程域，禁止 ISR、屏蔽中断或并发调用。
 */
#ifndef APP_INTERFACE_SENSOR_H_
#define APP_INTERFACE_SENSOR_H_

#include "Protocols/SensorSafe/Runtime/sensor_safe_service.h"
#include "Protocols/SensorSafe/Platform/sensor_safe_uart6.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 统一的 ISR-safe 上电单调毫秒回调；仅取时，不授予活动或硬件权限。 */
uint8_t App_CaptureInterfaceMonotonicClock(void *context, uint64_t *out_now_ms);

/*
 * 函数用途：一次性绑定真实平台回调和已提交的端点身份、Profile 及参数摘要。
 * 调用场景：App_Init 完成后、界位运行核仍为 IDLE 且尚未开始安全通信时。
 * 关键约束：回调及 context 必须持续有效；不提供默认身份或假回调；进入 Init 后
 *           无论成功失败均不能重配以清除事务历史。成功仅表示内存配置完成。
 */
SensorSafeResult App_ConfigureInterfaceSensor(
    const SensorSafeTransportOps *transport_ops,
    const SensorSafeEndpointConfig *endpoint_configs,
    size_t endpoint_count);

/*
 * 函数用途：为真实 UART6 平台绑定统一时钟、交接权威及已提交端点配置。
 * 调用场景：专用工程提供实际资源资格和有限发送预算之后、通信开始之前。
 * 关键约束：配置只写 RAM；空权威、无预算或未知身份不得用默认值补齐。
 */
SensorSafeResult App_ConfigureInterfaceUart6(
    SensorSafeUart6AuthorityFn authority,
    void *authority_context,
    uint32_t tx_budget_ms,
    const SensorSafeEndpointConfig *endpoint_configs,
    size_t endpoint_count);

/*
 * 函数用途：把一帧完整候选数据分发给现有控制响应或运行快报验收入口。
 * 调用场景：平台将 ISR/DMA 记录的字节和同帧时间戳转交应用线程后。
 * 关键约束：时间使用与应用一致的上电单调毫秒域；缺少 SOF 时必须报接收错误，
 *           禁止用 IDLE 回调时间代替 SOF；本入口不生成会话或发送控制帧。
 */
SensorSafeResult App_HandleInterfaceSensorFrame(
    const uint8_t *frame,
    size_t frame_len,
    uint64_t rx_sof_time_ms,
    uint64_t rx_complete_time_ms);

/*
 * 函数用途：转交 UART、DMA、溢出、覆盖和时间戳丢失等真实接收失败。
 * 调用场景：接收线程消费平台错误记录时，reason 必须为具体的非 OK 原因。
 * 关键约束：错误完成时间不得晚于应用当前时间；未知或非法时间锁存服务。
 */
SensorSafeResult App_ReportInterfaceSensorReceiveError(
    SensorSafeResult reason,
    uint64_t frame_attempt_complete_ms);

/*
 * 函数用途：读取经过原有生产 Profile、会话、年龄和 DM4 字段校验的传感器快照。
 * 调用场景：界位输入适配器需要真实固定点频率和完整身份元数据时。
 * 关键约束：失败清零输出；该快照尚未包含合格位置，不能单独生成 SAMPLE_READY。
 */
SensorSafeResult App_ReadInterfaceSensor(
    SensorSafeDm4Payload *payload,
    SensorSafeSnapshot *metadata);

#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
#include "app_interface_sensor_port.h"
#include "app_interface_simulation_peer.h"
/* 只在独立Debug显式接入候选；原UART绑定及正常/Release服务选择保持不变。 */
SensorSafeResult App_ConfigureInterfaceCandidateUart6(
    SensorSafeUart6AuthorityFn authority, void *authority_context, uint32_t tx_budget_ms,
    const SensorSafeEndpointConfig *endpoint, const SensorSafeProfileContract *candidate);
/* 一次性将完整RAM对端绑定到应用原服务；仅数据源，不取得板端活动、UART或输出资格。 */
SensorSafeResult App_ConfigureInterfaceSimulatedSensor(
    const AppInterfaceSimulationPeerConfig *config, const SensorSafeDm4Payload *sample);
/* 仅Debug原始DM4流，显式提供身份/数据，复用原线编码和解析。 */
SensorSafeResult App_ConfigureInterfaceDm4Simulator(
    const SensorSafeRuntimeReportFields *identity,
    const SensorSafeDm4Payload *sample,
    uint64_t first_sof_ms,
    uint32_t period_ms);
SensorSafeResult App_UpdateInterfaceDm4Simulator(const SensorSafeDm4Payload *sample);
void App_StopInterfaceDm4Simulator(void);

/* 借用应用唯一服务，不向外提供可任意替换的服务对象或普通访问票。 */
AppInterfaceEngineeringPortResult App_PrepareInterfaceSensorPort(
    AppInterfaceSensorPortContext *port,
    SensorSafeIdentityContext *identity,
    uint8_t endpoint_index,
    AppInterfaceEngineeringPortResult (*check_activity)(
        void *, const AppInterfaceEngineeringActivity *),
    void *activity_context,
    const AppInterfaceSensorContract *contract);

/* 只完成已验收远端静默后的本地释放；普通模式和最终恢复仍须另行完成。 */
SensorSafeResult App_ReleaseInterfaceUart6ForRestore(
    const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *restore_action);
#endif

#ifdef __cplusplus
}
#endif

#endif /* APP_INTERFACE_SENSOR_H_头文件保护结束。 */
