/*
 * 模块职责：组合 SensorSafe 端点、总线、client、transport、Profile 和快照监控并提供稳定服务入口。
 * 安全边界：业务层只读取已发布快照，不直接操作活动端点索引或切换传输模式。
 * 并发模型：所有公开入口必须由同一串行调度域调用；ISR/DMA 只采集字节、错误和时间戳，跨上下文接入必须由平台保护整个服务上下文。
 */
#ifndef SENSOR_SAFE_SERVICE_H_
#define SENSOR_SAFE_SERVICE_H_

#include "Profiles/sensor_safe_profile_dm4.h"
#include "Runtime/sensor_safe_client.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    SensorSafeBusContext bus;
    SensorSafeMonitorContext monitor;
    SensorSafeTransportContext transport;
    SensorSafeClientContext client;
    SensorSafeDm4Payload decode_scratch;
    uint64_t last_frame_attempt_complete_ms;
    uint32_t accepted_frame_count;
    uint32_t rejected_frame_count;
    SensorSafeResult last_result;
    uint8_t initialized;
#if (defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
    SensorSafeProfileContract candidate_contract;
#endif
} SensorSafeServiceContext;

/*
 * 函数用途：初始化完整 SensorSafe 服务并配置最多两个固定端点。
 * 调用场景：平台已经准备好收发回调、但尚未发送任何安全协议帧时调用。
 * 关键约束：不修改现有 UART6，全程固定内存且任一配置冲突都使初始化失败。
 */
SensorSafeResult SensorSafeService_Init(
    SensorSafeServiceContext *context,
    const SensorSafeTransportOps *transport_ops,
    const SensorSafeEndpointConfig *endpoint_configs,
    size_t endpoint_count);

#if (defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
/* 复制非生产候选契约并绑定原服务；不改变生产注册表或原Start接口。 */
SensorSafeResult SensorSafeService_InitCandidate(
    SensorSafeServiceContext *context,
    const SensorSafeTransportOps *transport_ops,
    const SensorSafeEndpointConfig *endpoint_config,
    const SensorSafeProfileContract *candidate_contract);
SensorSafeResult SensorSafeService_StartCandidate(
    SensorSafeServiceContext *context,
    uint32_t safety_param_crc32,
    uint64_t now_ms,
    uint32_t timeout_ms);
#endif

/*
 * 函数用途：使用已持久化提交的非零 host_nonce 对指定端点执行 HELLO。
 * 调用场景：上电清场、恢复或切换端点前由业务编排层调用。
 * 关键约束：本服务不生成 host_nonce，持久化失败时调用方不得调用本入口。
 */
SensorSafeResult SensorSafeService_Hello(
    SensorSafeServiceContext *context,
    uint8_t endpoint_index,
    uint32_t committed_host_nonce,
    uint64_t now_ms,
    uint32_t timeout_ms);

/*
 * 函数用途：对指定端点和生产 Profile 发起唯一 START_STREAM。
 * 调用场景：HELLO 响应完成且其它端点静默证据齐全后调用。
 * 关键约束：当前候选 DM4 未生产准入时返回 PROFILE_NOT_ADMITTED 且不发送。
 */
SensorSafeResult SensorSafeService_Start(
    SensorSafeServiceContext *context,
    uint8_t endpoint_index,
    const SensorSafeProfileKey *profile_key,
    uint32_t safety_param_crc32,
    uint64_t now_ms,
    uint32_t timeout_ms);

/*
 * 函数用途：在当前帧尝试结束后的受控窗口请求停止唯一活动端点。
 * 调用场景：退出安全测量或切换端点时调用。
 * 关键约束：先撤销快照，STOP 成功后仍需等待连续静默确认。
 */
SensorSafeResult SensorSafeService_Stop(
    SensorSafeServiceContext *context,
    uint64_t now_ms,
    uint32_t timeout_ms);

/*
 * 函数用途：把完整控制响应交给当前唯一 pending 事务验收。
 * 调用场景：平台接收层取得一帧控制响应及其 complete 时间后调用。
 * 关键约束：响应时间由上层显式提供；重复或迟到响应不得作为当前事务结果推进，静默期收到候选帧必须撤销静默并进入总线恢复。
 */
SensorSafeResult SensorSafeService_HandleControlResponse(
    SensorSafeServiceContext *context,
    const uint8_t *frame,
    size_t frame_len,
    uint64_t response_complete_ms);

/*
 * 函数用途：验收一帧 SensorSafe 主动上报并在全部公共与 Profile 门禁通过后发布。
 * 调用场景：平台接收层把同一候选帧的字节、SOF、complete 和当前时间一起提交。
 * 关键约束：退役线格式 0x01/帧类型 0xA1、错源、坏序号、年龄或摘要错误均立即撤销快照并进入恢复。
 */
SensorSafeResult SensorSafeService_HandleRuntimeReport(
    SensorSafeServiceContext *context,
    const uint8_t *frame,
    size_t frame_len,
    uint64_t rx_sof_time_ms,
    uint64_t rx_complete_time_ms,
    uint64_t now_ms);

/*
 * 函数用途：报告与当前候选帧绑定的 UART、DMA 或时间戳接收错误。
 * 调用场景：平台层检测 framing、noise、overrun、溢出、覆盖或 SOF 时间丢失时调用。
 * 关键约束：仅记录本次尝试完成时间供后续控制窗口/空闲保护使用，不刷新 monitor 数据有效期或静默确认截止时间；活动流立即撤销并恢复。
 */
void SensorSafeService_ReportReceiveError(
    SensorSafeServiceContext *context,
    SensorSafeResult reason,
    uint64_t frame_attempt_complete_ms);

/*
 * 函数用途：驱动首帧、帧间隔、年龄、控制事务和静默确认独立截止时间。
 * 调用场景：安全定时任务以本地单调 64 位毫秒时钟周期调用。
 * 关键约束：不依赖新字节到达，任何到期都立即撤销快照并更新恢复状态。
 */
SensorSafeResult SensorSafeService_Tick(
    SensorSafeServiceContext *context,
    uint64_t now_ms);

/*
 * 函数用途：读取当前唯一活动流仍然新鲜的一致快照。
 * 调用场景：业务测量路径消费安全数据时调用。
 * 关键约束：只有 RUNTIME_REPORT_RX_ONLY 可读，失败时输出清零且不能沿用故障前缓存。
 */
SensorSafeResult SensorSafeService_ReadSnapshot(
    SensorSafeServiceContext *context,
    uint64_t now_ms,
    SensorSafeSnapshot *snapshot);

/*
 * 函数用途：查询服务是否处于唯一端点 RX-only 活动态。
 * 调用场景：sensor runtime 或协议 registry 判断 SensorSafe 是否拥有当前测量输入时调用。
 * 关键约束：只有状态和活动索引同时有效才返回 1，不以缓存或会话存在代替活动态。
 */
uint8_t SensorSafeService_IsActive(
    const SensorSafeServiceContext *context);

/*
 * 函数用途：读取当前活动端点索引、静态身份和 Profile 四元组。
 * 调用场景：业务适配器选择解析和诊断展示路径时调用。
 * 关键约束：非 RX-only 活动态不写任何输出并返回 STATE_ERROR。
 */
SensorSafeResult SensorSafeService_GetActiveIdentity(
    const SensorSafeServiceContext *context,
    uint8_t *endpoint_index,
    SensorSafeEndpointConfig *endpoint_config);

/*
 * 函数用途：读取并解码当前已发布的 DM4 安全快照。
 * 调用场景：DM4 业务适配器需要固定点测量值及可选公共元数据时调用。
 * 关键约束：失败时清零非空输出；非 DM4 只拒绝，DM4 契约、负载或必需字段失败撤流。
 */
SensorSafeResult SensorSafeService_ReadDm4Snapshot(
    SensorSafeServiceContext *context,
    uint64_t now_ms,
    SensorSafeDm4Payload *payload,
    SensorSafeSnapshot *metadata);

/*
 * 函数用途：由上层明确触发不可自动恢复的安全锁存。
 * 调用场景：整机 SRS 条件、无法隔离发送或实现完整性故障时调用。
 * 关键约束：立即撤销快照、禁用 transport 并等待外部恢复批准。
 */
void SensorSafeService_Lock(SensorSafeServiceContext *context,
                              SensorSafeResult reason);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_SAFE_SERVICE_H_ */
