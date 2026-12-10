/*
 * 模块职责：编排 SensorSafe HELLO、START、STOP 控制事务和响应验收。
 * 重发边界：每次实际发送都由 bus 分配新的非零序号，本模块不保存可原字节重发的请求帧。
 */
#ifndef SENSOR_SAFE_CLIENT_H_
#define SENSOR_SAFE_CLIENT_H_

#include "Core/sensor_safe_bus.h"
#include "Runtime/sensor_safe_monitor.h"
#include "Runtime/sensor_safe_transport.h"

#if defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1)
#if defined(__arm__) || defined(__thumb__) || defined(__ARM_ARCH) || \
    defined(__ARMCC_VERSION) || defined(CPU2_INTERFACE_LEVEL_ENGINEERING) || defined(CPU2_INTERFACE_LEVEL_HOST)
#error "SensorSafe RAM simulation entry points are host-only"
#endif
#endif

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    uint8_t reserved;
} SensorSafeClientClockContext;

typedef uint8_t (*SensorSafeClientClockFn)(
    SensorSafeClientClockContext *context, uint64_t *now_ms);

typedef struct {
    SensorSafeBusContext *bus;
    SensorSafeMonitorContext *monitor;
    SensorSafeTransportContext *transport;
    const SensorSafeProfileContract *pending_start_contract;
    SensorSafeStartPayload pending_start_payload;
    uint32_t send_count;
    uint32_t response_count;
    uint32_t ambiguous_count;
    SensorSafeResult last_result;
    uint8_t initialized;
    SensorSafeClientClockFn read_clock;
    SensorSafeClientClockContext *clock_context;
#if (defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
    const SensorSafeProfileContract *candidate_contract;
#endif
} SensorSafeClientContext;

/*
 * 函数用途：绑定 client 使用的唯一 bus、monitor 和 transport 上下文。
 * 调用场景：service 初始化全部底层对象后调用一次。
 * 关键约束：三个上下文在 client 生命周期内必须保持有效且不能被其它 client 共享写入。
 */
SensorSafeResult SensorSafeClient_Init(
    SensorSafeClientContext *context,
    SensorSafeBusContext *bus,
    SensorSafeMonitorContext *monitor,
    SensorSafeTransportContext *transport);

/*
 * 函数用途：使用调用方已可靠持久化的 host_nonce 发送一次新 HELLO。
 * 调用场景：初始清场、会话恢复或 START/STOP 结果不确定后调用。
 * 关键约束：host_nonce 必须显式传入且非零，本模块不生成随机数或持久化序号。
 */
SensorSafeResult SensorSafeClient_SendHello(
    SensorSafeClientContext *context,
    uint8_t endpoint_index,
    uint32_t committed_host_nonce,
    uint64_t now_ms,
    uint32_t timeout_ms);

/*
 * 函数用途：从生产 Profile 注册表取得契约并发送一次 START_STREAM。
 * 调用场景：HELLO 已建立会话且全部其它端点确认静默后调用。
 * 关键约束：未完成生产准入的候选 Profile 必须返回 PROFILE_NOT_ADMITTED 且不发送。
 */
SensorSafeResult SensorSafeClient_SendStart(
    SensorSafeClientContext *context,
    uint8_t endpoint_index,
    const SensorSafeProfileKey *profile_key,
    uint32_t safety_param_crc32,
    uint64_t now_ms,
    uint32_t timeout_ms);

#if (defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
/* 服务绑定的候选契约共用发送逻辑；仅供显式测量联调或模拟通信调用。 */
SensorSafeResult SensorSafeClient_SendCandidateStart(
    SensorSafeClientContext *context,
    uint8_t endpoint_index,
    uint32_t safety_param_crc32,
    uint64_t now_ms,
    uint32_t timeout_ms);
#endif

/*
 * 函数用途：在受控停止窗口内撤销快照并发送一次 STOP_STREAM。
 * 调用场景：退出或切换唯一活动端点时调用。
 * 关键约束：必须先满足总线空闲保护且未超过停止窗口，失败不得启动其它端点。
 */
SensorSafeResult SensorSafeClient_SendStop(
    SensorSafeClientContext *context,
    uint64_t now_ms,
    uint64_t last_frame_attempt_complete_ms,
    uint32_t timeout_ms);

/*
 * 函数用途：完整解码并匹配当前唯一 pending 控制响应。
 * 调用场景：平台接收器取得完整响应并锁存 complete 时间后调用。
 * 关键约束：异常响应不得作为事务结果推进状态；静默确认期的任何完整候选必须撤销静默证据并进入总线恢复。
 */
SensorSafeResult SensorSafeClient_HandleResponse(
    SensorSafeClientContext *context,
    const uint8_t *frame,
    size_t frame_len,
    uint64_t response_complete_ms);

/*
 * 函数用途：驱动控制事务超时和 transport 模式与 bus 状态保持一致。
 * 调用场景：service 的独立安全定时任务周期调用。
 * 关键约束：超时结束当前事务但不重发旧请求；后续恢复必须使用新 HELLO。
 */
SensorSafeResult SensorSafeClient_Tick(
    SensorSafeClientContext *context,
    uint64_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_SAFE_CLIENT_H_ */
