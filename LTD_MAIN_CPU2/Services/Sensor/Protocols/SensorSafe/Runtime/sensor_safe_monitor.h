/*
 * 模块职责：对 SensorSafe 运行帧执行会话、序号、时序、年龄和摘要门禁，并通过双缓冲完整发布快照。
 * 时间边界：SOF 时间和完整接收时间由上层分别传入，所有截止时间使用 64 位单调毫秒计数。
 * 并发模型：当前实现仅支持同一串行调度域；双缓冲和代际复核不替代跨 ISR/任务临界区。
 */
#ifndef SENSOR_SAFE_MONITOR_H_
#define SENSOR_SAFE_MONITOR_H_

#include "Core/sensor_safe_endpoint.h"
#include "Profiles/sensor_safe_profile.h"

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
    uint8_t profile_payload[SENSOR_SAFE_MAX_PROFILE_PAYLOAD_LEN];
    uint32_t generation;
} SensorSafeSnapshot;

typedef struct SensorSafeMonitorContext {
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
} SensorSafeMonitorContext;

/*
 * 函数用途：初始化双缓冲、截止时间和失效代际。
 * 调用场景：SensorSafe 服务启动以及服务整体重置时调用。
 * 关键约束：初始化后没有可读快照；单次服务生命周期只调用一次，不得用于恢复代次耗尽。
 */
void SensorSafeMonitor_Init(SensorSafeMonitorContext *context);

/*
 * 函数用途：按 START 成功响应完成时间武装首帧截止时间和期望摘要。
 * 调用场景：client 完整验收 START 响应且切入 RX-only 前调用。
 * 关键约束：每次武装都撤销旧快照；Profile 必须完成生产准入；终止代次不可重开。
 */
SensorSafeResult SensorSafeMonitor_Arm(
    SensorSafeMonitorContext *context,
    uint8_t source_address,
    uint64_t session_id,
    const SensorSafeProfileContract *contract,
    uint32_t safety_param_crc32,
    uint64_t start_response_complete_ms);

#if defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1))
/* 仅电脑模拟或独立Debug候选入口可调用，原生产入口的拒绝条件保持不变。 */
SensorSafeResult SensorSafeMonitor_ArmCandidate(
    SensorSafeMonitorContext *context,
    uint8_t source_address,
    uint64_t session_id,
    const SensorSafeProfileContract *contract,
    uint32_t safety_param_crc32,
    uint64_t start_response_complete_ms);
#endif

/*
 * 函数用途：执行公共运行帧全部门禁并通过双缓冲发布完整原始 Profile 载荷。
 * 调用场景：帧层和具体 Profile 解析均成功后由 service 调用。
 * 关键约束：SOF 与 complete 时间必须来自同一候选帧；任一失败立即撤销旧快照，调用方负责读写并发保护。
 */
SensorSafeResult SensorSafeMonitor_Publish(
    SensorSafeMonitorContext *context,
    const SensorSafeRuntimeReport *frame,
    SensorSafeResult profile_result,
    uint64_t rx_sof_time_ms,
    uint64_t rx_complete_time_ms,
    uint64_t now_ms);

/*
 * 函数用途：读取仍在独立截止时间内的一致快照。
 * 调用场景：业务层消费当前安全测量值时调用。
 * 关键约束：读取侧重新核对代际和本地年龄，失败时清零输出且不返回旧数据；调用方负责读写并发保护。
 */
SensorSafeResult SensorSafeMonitor_Read(
    SensorSafeMonitorContext *context,
    uint64_t now_ms,
    SensorSafeSnapshot *snapshot);

/*
 * 函数用途：立即撤销已发布快照并保存首个具体失效原因。
 * 调用场景：任何帧、流、总线、退出或发送门禁错误时调用。
 * 关键约束：推进代际后再清 valid；线端或本地序列耗尽都进入吸收态并保留首个耗尽原因，
 *           达到终止代次后保持饱和且不得回绕或重开；
 *           调用方负责读写并发保护。
 */
SensorSafeResult SensorSafeMonitor_Invalidate(
    SensorSafeMonitorContext *context,
    SensorSafeResult reason);

/*
 * 函数用途：执行独立于 UART 收帧事件的首帧和快照截止时间检查。
 * 调用场景：主循环或安全定时任务周期调用。
 * 关键约束：普通到期返回 DEADLINE_EXPIRED；线序列已达最后正常值时升级为
 *           SEQUENCE_EXHAUSTED，坏帧不能刷新截止时间；调用方负责读写并发保护。
 */
SensorSafeResult SensorSafeMonitor_Tick(
    SensorSafeMonitorContext *context,
    uint64_t now_ms);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_SAFE_MONITOR_H_ */
