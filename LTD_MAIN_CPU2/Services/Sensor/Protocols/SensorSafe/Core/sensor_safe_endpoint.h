/*
 * 模块职责：维护单个 SensorSafe 端点的静态身份、会话、Profile 摘要和静默证据。
 * 安全边界：端点槽只表示配置和识别结果，不授予发送权；活动端点由总线状态机唯一决定。
 */
#ifndef SENSOR_SAFE_ENDPOINT_H_
#define SENSOR_SAFE_ENDPOINT_H_

#include "Core/sensor_safe_types.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SENSOR_SAFE_ENDPOINT_COUNT              2U
#define SENSOR_SAFE_ENDPOINT_NONE               0xFFU
#define SENSOR_SAFE_INVALID_SESSION_HISTORY     2U
typedef struct {
    uint8_t address;
    uint8_t sensor_type;
    uint64_t device_id;
    SensorSafeProfileKey profile_key;
    uint32_t profile_catalog_crc32;
    uint32_t profile_config_crc32;
    uint32_t safety_param_crc32;
    uint8_t wire_format_version; /* 由主机配置选择，禁止用应答协商或降级。 */
} SensorSafeEndpointConfig;

typedef struct {
    SensorSafeEndpointConfig config;
    uint64_t session_id;
    uint64_t invalid_sessions[SENSOR_SAFE_INVALID_SESSION_HISTORY];
    uint32_t host_nonce;
    SensorSafeResult last_failure;
    uint32_t hello_count;
    uint32_t session_invalidate_count;
    uint8_t invalid_session_head;
    uint8_t configured;
    uint8_t identified;
    uint8_t silent_confirmed;
    uint8_t start_used;
} SensorSafeEndpointContext;

/*
 * 函数用途：把端点上下文恢复为未配置且无会话的安全初态。
 * 调用场景：总线上下文初始化时对两个固定槽逐一调用。
 * 关键约束：本函数只清理内存，不授予端点发送权，也不执行通信。
 */
void SensorSafeEndpoint_Init(SensorSafeEndpointContext *context);

/*
 * 函数用途：写入一个端点的受控静态身份和摘要配置。
 * 调用场景：系统启动后、任何 HELLO 或 START 之前调用。
 * 关键约束：地址、类型、设备身份和 Profile 键必须明确，禁止广播和通配配置。
 */
SensorSafeResult SensorSafeEndpoint_Configure(
    SensorSafeEndpointContext *context,
    const SensorSafeEndpointConfig *config);

/*
 * 函数用途：验收 HELLO 响应并原子建立端点的新 64 位会话。
 * 调用场景：控制帧、事务号、地址和 CRC 均由 client 验证通过后调用。
 * 关键约束：host_nonce 必须由调用方先可靠持久化；会话高 32 位必须回显该值且不能复用近期失效会话。
 */
SensorSafeResult SensorSafeEndpoint_AcceptHello(
    SensorSafeEndpointContext *context,
    uint32_t committed_host_nonce,
    uint64_t session_id,
    const SensorSafeHelloResponse *response);

/*
 * 函数用途：判断当前端点是否具备一次 START 的完整前置条件。
 * 调用场景：总线管理器准备建立唯一活动流时调用。
 * 关键约束：只读检查身份、会话、静默证据和摘要，不改变端点或总线状态。
 */
SensorSafeResult SensorSafeEndpoint_CheckStartReady(
    const SensorSafeEndpointContext *context,
    const SensorSafeProfileContract *contract,
    uint32_t safety_param_crc32);

#if (defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
/* 仅显式候选入口可调用，原生产入口的拒绝条件保持不变。 */
SensorSafeResult SensorSafeEndpoint_CheckStartReadyCandidate(
    const SensorSafeEndpointContext *context,
    const SensorSafeProfileContract *contract,
    uint32_t safety_param_crc32);
#endif

/*
 * 函数用途：记录当前 HELLO 会话已经成功执行 START。
 * 调用场景：START 成功响应完整验收后由 client 调用。
 * 关键约束：每个 HELLO 会话只允许成功 START 一次。
 */
SensorSafeResult SensorSafeEndpoint_MarkStarted(
    SensorSafeEndpointContext *context);

/*
 * 函数用途：撤销当前会话并把它加入近期失效会话窗口。
 * 调用场景：STOP、恢复、配置变化或任何会话级失败时调用。
 * 关键约束：撤销后必须重新 HELLO，旧会话不得恢复使用。
 */
void SensorSafeEndpoint_InvalidateSession(
    SensorSafeEndpointContext *context,
    SensorSafeResult reason);

/*
 * 函数用途：更新端点是否已取得连续静默证据。
 * 调用场景：启动监听、STOP 后静默确认和恢复清场流程调用。
 * 关键约束：静默标志不等同于活动授权，START 仍需通过总线全部门禁。
 */
void SensorSafeEndpoint_SetSilentConfirmed(
    SensorSafeEndpointContext *context,
    uint8_t confirmed);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_SAFE_ENDPOINT_H_ */
