/*
 * 模块职责：集中维护 SensorSafe 总线状态、唯一活动端点和唯一控制事务。
 * 安全边界：只有本模块可以改变 active_endpoint_index；其它层通过事件接口请求状态转换。
 */
#ifndef SENSOR_SAFE_BUS_H_
#define SENSOR_SAFE_BUS_H_

#include "Core/sensor_safe_endpoint.h"

#ifdef __cplusplus
extern "C" {
#endif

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

/* Bus 只持有不完整类型指针；Monitor 的完整布局仍由 Runtime 头文件拥有。 */
typedef struct SensorSafeMonitorContext SensorSafeMonitorContext;

typedef SensorSafeResult (*SensorSafeBusInvalidateFn)(
    SensorSafeMonitorContext *monitor_context,
    SensorSafeResult reason);

typedef struct SensorSafeBusContext {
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
} SensorSafeBusContext;

/*
 * 函数用途：初始化固定两个端点槽、事务门禁和总线安全初态。
 * 调用场景：SensorSafe 服务启动且尚未执行任何通信时调用。
 * 关键约束：初态为 OFFLINE 且没有活动端点或待完成事务；单次服务生命周期只调用一次，
 *           不得用重新初始化恢复事务序号耗尽锁存。
 */
void SensorSafeBus_Init(SensorSafeBusContext *context);

/*
 * 函数用途：绑定总线故障时立即撤销业务快照的回调。
 * 调用场景：service 完成 bus 和 monitor 初始化后调用一次。
 * 关键约束：回调不得阻塞或反向发起控制事务；返回值用于同步传播不可恢复的失效原因。
 */
void SensorSafeBus_BindInvalidator(SensorSafeBusContext *context,
                                    SensorSafeBusInvalidateFn callback,
                                    SensorSafeMonitorContext *monitor_context);

/*
 * 函数用途：配置指定固定槽并检查跨槽地址和设备身份唯一性。
 * 调用场景：通信开始前由 service 配置最多两个端点。
 * 关键约束：运行态和存在 pending 时禁止重配，重复地址或身份失败关闭。
 */
SensorSafeResult SensorSafeBus_ConfigureEndpoint(
    SensorSafeBusContext *context,
    uint8_t endpoint_index,
    const SensorSafeEndpointConfig *config);

/*
 * 函数用途：为一次即将实际发送的控制请求分配新的全局非零序号。
 * 调用场景：client 已完成参数检查并准备调用 transport 发送时调用。
 * 关键约束：全总线只能有一个 pending；每次调用都消耗新序号，失败后不得原字节重发；
 *           65534 是最后正常值，下一次分配在发送前进入 SAFE_LOCKED。
 */
SensorSafeResult SensorSafeBus_BeginTransaction(
    SensorSafeBusContext *context,
    uint8_t endpoint_index,
    SensorSafeCommand command,
    uint64_t session_id,
    uint32_t host_nonce,
    uint64_t now_ms,
    uint32_t timeout_ms,
    uint16_t *transaction_seq);

/*
 * 函数用途：核对控制响应是否精确匹配当前唯一 pending 事务。
 * 调用场景：client 完成控制帧线格式和 CRC 解码后调用。
 * 关键约束：HELLO 会话核对高 32 位 host_nonce，其它命令核对完整 64 位会话。
 */
SensorSafeResult SensorSafeBus_ValidateResponse(
    SensorSafeBusContext *context,
    uint8_t endpoint_index,
    const SensorSafeControlFrame *response);

/*
 * 函数用途：结束已经完整验收或明确错误响应的控制事务。
 * 调用场景：client 处理完响应载荷且状态结果明确时调用。
 * 关键约束：只清除 pending，不自行激活端点或恢复快照。
 */
void SensorSafeBus_EndTransaction(SensorSafeBusContext *context);

/*
 * 函数用途：结束结果不确定的控制事务并进入命令对应的恢复态。
 * 调用场景：发送错误、超时、截断、坏 CRC 或模糊响应时调用。
 * 关键约束：START 模糊进入端点恢复，STOP 模糊进入总线恢复，快照先于状态转换撤销。
 */
SensorSafeResult SensorSafeBus_AbortTransaction(
    SensorSafeBusContext *context,
    SensorSafeResult reason);

/*
 * 函数用途：在 HELLO 身份和会话验收后进入可控事务状态。
 * 调用场景：初始清场或恢复清场已取得所需静默证据后调用。
 * 关键约束：不得在有活动端点、pending 或 SAFE_LOCKED 时转换。
 */
SensorSafeResult SensorSafeBus_SetControlReady(
    SensorSafeBusContext *context);

/*
 * 函数用途：集中提交一次 HELLO 安全停止结果并按恢复证据决定是否进入 CONTROL_READY。
 * 调用场景：端点 HELLO 身份、目录和新会话全部验收且 pending 已结束后调用。
 * 关键约束：只有 bus 修改活动索引；BUS_RECOVERING 必须重新确认所有已配置端点静默。
 */
SensorSafeResult SensorSafeBus_CompleteHello(
    SensorSafeBusContext *context,
    uint8_t endpoint_index);

/*
 * 函数用途：把唯一端点设为活动并切换到 RX-only 状态。
 * 调用场景：START 成功响应、Profile 和摘要全部验收后调用。
 * 关键约束：只允许从 CONTROL_READY 转换且其它端点已确认静默。
 */
SensorSafeResult SensorSafeBus_ActivateEndpoint(
    SensorSafeBusContext *context,
    uint8_t endpoint_index);

/*
 * 函数用途：正常请求退出 RX-only，并在转换前撤销快照。
 * 调用场景：切换端点或业务停止当前安全流时调用。
 * 关键约束：只允许当前活动态进入 EXITING，活动索引保留到静默确认完成。
 */
SensorSafeResult SensorSafeBus_RequestExit(SensorSafeBusContext *context);

/*
 * 函数用途：在 STOP 成功响应后启动连续静默确认截止时间。
 * 调用场景：client 完整验收 STOP 响应后调用。
 * 关键约束：静默期间任何活动源帧都会转入总线恢复，不能提前启动其它端点。
 */
SensorSafeResult SensorSafeBus_BeginSilenceConfirmation(
    SensorSafeBusContext *context,
    uint64_t now_ms,
    uint32_t silence_confirm_ms);

/*
 * 函数用途：记录接收活动并检测静默确认或非活动端点发送违规。
 * 调用场景：接收器识别到一个有来源地址的 SensorSafe 候选帧时调用。
 * 关键约束：非活动端点在 RX-only 发送属于总线级故障并立即撤销快照。
 */
SensorSafeResult SensorSafeBus_NoteSourceActivity(
    SensorSafeBusContext *context,
    uint8_t source_address);

/*
 * 函数用途：使当前活动流失败并进入端点恢复。
 * 调用场景：序号、会话、摘要、时序、年龄或端点数据门禁失败时调用。
 * 关键约束：总是先撤销快照，故障前缓存不得继续读取。
 */
SensorSafeResult SensorSafeBus_InvalidateStream(
    SensorSafeBusContext *context,
    SensorSafeResult reason);

/*
 * 函数用途：使整条总线失败并禁止启动任何端点。
 * 调用场景：错源、碰撞、占线、静默失败或互斥不变量破坏时调用。
 * 关键约束：总是先撤销快照并清除 pending，不能降级为单端点继续运行。
 */
SensorSafeResult SensorSafeBus_InvalidateBus(
    SensorSafeBusContext *context,
    SensorSafeResult reason);

/*
 * 函数用途：进入需要上层明确批准才能退出的安全锁存态。
 * 调用场景：无法隔离发送、实现错误或整机 SRS 指定锁存条件时调用。
 * 关键约束：锁存会撤销快照和 pending，后续 Tick 不自动恢复。
 */
SensorSafeResult SensorSafeBus_Lock(SensorSafeBusContext *context,
                                      SensorSafeResult reason);

/*
 * 函数用途：执行独立于收帧事件的事务和静默截止时间检查。
 * 调用场景：主循环或安全定时任务以本地单调 64 位毫秒时钟周期调用。
 * 关键约束：到期即失败关闭，不等待下一帧触发。
 */
SensorSafeResult SensorSafeBus_Tick(SensorSafeBusContext *context,
                                        uint64_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_SAFE_BUS_H_ */
