/*
 * 模块职责：以原服务实际事务和静默状态驱动传感器动作，不手改总线状态。
 * 失败边界：同一端点的HELLO不自动重发；失败保留身份及接管义务。
 */
#include "app_interface_sensor_port.h"

#include <string.h>
#include "app_interface_board_coordinator.h"
#include "Protocols/SensorSafe/Platform/sensor_safe_uart6.h"
#include "Protocols/SensorSafe/Profiles/sensor_safe_profile.h"
#include "Protocols/SensorSafe/Profiles/sensor_safe_profile_dm4.h"

/* 比较端点原身份/摘要，不能用地址相同替代。 */
static uint8_t SensorPort_SameEndpoint(
    const SensorSafeEndpointConfig *left, const SensorSafeEndpointConfig *right)
{
    return ((left->address == right->address) &&
        (left->wire_format_version == right->wire_format_version) &&
        (left->sensor_type == right->sensor_type) && (left->device_id == right->device_id) &&
        (left->profile_key.sensor_type == right->profile_key.sensor_type) &&
        (left->profile_key.profile_id == right->profile_key.profile_id) &&
        (left->profile_key.profile_version == right->profile_key.profile_version) &&
        (left->profile_key.safety_function_id == right->profile_key.safety_function_id) &&
        (left->profile_catalog_crc32 == right->profile_catalog_crc32) &&
        (left->profile_config_crc32 == right->profile_config_crc32) &&
        (left->safety_param_crc32 == right->safety_param_crc32)) ? 1U : 0U;
}
/* 候选与生产共用原服务，START始终选择初始化时确定的合同。 */
static SensorSafeResult SensorPort_Start(AppInterfaceSensorPortContext *context,
    uint64_t now_ms, uint32_t timeout_ms)
{
    if (context->service->client.candidate_contract != NULL) {
        return SensorSafeService_StartCandidate(context->service,
            context->frozen_endpoint.safety_param_crc32, now_ms, timeout_ms);
    }
    return SensorSafeService_Start(context->service, context->endpoint_index,
        &context->frozen_endpoint.profile_key, context->frozen_endpoint.safety_param_crc32, now_ms, timeout_ms);
}

/* 初次接收前复用通信联调的旧状态清理；预算受原动作截止约束，不续期。 */
SensorSafeResult AppInterfaceSensorPort_Activate(AppInterfaceSensorPortContext *context)
{
    const SensorSafeProfileContract *profile = NULL;
    uint64_t now_ms = 0U, remaining;
    uint32_t budget_ms;
    SensorSafeResult result;
    if (context == NULL || context->initialized != 1U || context->action_present != 1U ||
        context->clock_fn(context->clock_context, &now_ms) != 1U || now_ms >= context->deadline_ms) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    result = AppInterfaceBoardCoordinator_LookupProfile(&context->frozen_endpoint.profile_key, &profile);
    if (result != SENSOR_SAFE_OK) { return result; }
    remaining = context->deadline_ms - now_ms;
    budget_ms = remaining < context->contract.maximum_tx_budget_ms ?
        (uint32_t)remaining : context->contract.maximum_tx_budget_ms;
    result = SensorSafeUart6_PrepareHandover(profile->timing.bus_idle_guard_ms, budget_ms, &now_ms, NULL);
    if (result != SENSOR_SAFE_OK) { return result; }
    return context->service->client.candidate_contract != NULL ?
        SensorSafeUart6_ActivateCandidateContract(context->service->client.candidate_contract) :
        SensorSafeUart6_Activate(&context->frozen_endpoint.profile_key);
}

/* 保留传感器原错误和待清事务，不强行复位服务。 */
static AppInterfaceEngineeringPortResult SensorPort_Fail(
    AppInterfaceSensorPortContext *context, SensorSafeResult reason)
{
    context->last_result = reason;
    context->phase = APP_INTERFACE_SENSOR_PHASE_FAILED;
    return APP_INTERFACE_ENGINEERING_PORT_FAILED;
}

/* 读取原核窗口，不能在HELLO、等待静默或下一次轮询时重起动作期限。 */
static AppInterfaceEngineeringPortResult SensorPort_Enter(
    AppInterfaceSensorPortContext *context,
    const AppInterfaceEngineeringActivity *activity, uint64_t *now_ms)
{
    uint64_t issued = 0U;
    uint64_t deadline = 0U;
    if ((context == NULL) || (activity == NULL) || (context->initialized == 0U) ||
        (context->action_present == 0U) ||
        (AppInterfaceEngineering_SameActivity(&context->activity, activity) == 0U) ||
        (context->CheckActivity(context->activity_context, activity) !=
         APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (AppInterfaceEngineering_ReadActionWindow(activity, &context->action,
            &issued, &deadline) != APP_INTERFACE_ENGINEERING_PORT_OK)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if ((issued != context->issued_at_ms) || (deadline != context->deadline_ms) ||
        (context->clock_fn(context->clock_context, now_ms) != 1U) ||
        (*now_ms < context->last_now_ms) || (*now_ms < issued) || (*now_ms >= deadline)) {
        return SensorPort_Fail(context, SENSOR_SAFE_DEADLINE_EXPIRED);
    }
    context->last_now_ms = *now_ms;
    if ((context->service->initialized == 0U) ||
        (SensorPort_SameEndpoint(&context->frozen_endpoint,
            &context->service->bus.endpoints[context->endpoint_index].config) == 0U)) {
        return SensorPort_Fail(context, SENSOR_SAFE_IDENTITY_CONFLICT);
    }
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 用协议owner实际事实核远端停止，不借本地缓存。 */
static uint8_t SensorPort_RemoteStopped(const AppInterfaceSensorPortContext *context)
{
    size_t index;
    /* 原Bus在STOP静默到期后进入OFFLINE；枚举值本身不证明静默，仍须核全部原事实。 */
    if ((context->service->initialized != 1U) ||
        (context->endpoint_index >= SENSOR_SAFE_ENDPOINT_COUNT) ||
        (context->service->bus.endpoints[context->endpoint_index].configured != 1U) ||
        ((context->service->bus.state != SENSOR_SAFE_BUS_CONTROL_READY) &&
         (context->service->bus.state != SENSOR_SAFE_BUS_OFFLINE)) ||
        (context->service->bus.active_endpoint_index != SENSOR_SAFE_ENDPOINT_NONE) ||
        (context->service->bus.pending.active != 0U) ||
        (context->service->bus.silence_pending != 0U) ||
        (context->service->monitor.valid != 0U) || (context->service->monitor.armed != 0U)) {
        return 0U;
    }
    for (index = 0U; index < SENSOR_SAFE_ENDPOINT_COUNT; index++) {
        if ((context->service->bus.endpoints[index].configured != 0U) &&
            (context->service->bus.endpoints[index].silent_confirmed == 0U)) {
            return 0U;
        }
    }
    return 1U;
}

/* 按原控制事务预算限制操作，不刷新活动截止。 */
static uint32_t SensorPort_ControlBudget(
    const AppInterfaceSensorPortContext *context, uint64_t now_ms)
{
    uint64_t remaining;
    if (now_ms >= context->deadline_ms) { return 0U; }
    remaining = context->deadline_ms - now_ms;
    if (remaining <= context->contract.maximum_tx_budget_ms) { return 0U; }
    return (remaining < context->contract.control_timeout_ms) ?
        (uint32_t)remaining : context->contract.control_timeout_ms;
}

/* 只等待原线路的在途帧；不清半帧、不续动作期限，端口错误仍向上返回。 */
static AppInterfaceEngineeringPortResult SensorPort_ControlIdle(
    AppInterfaceSensorPortContext *context, uint64_t now_ms)
{
    context->last_result = SensorSafeUart6_CheckControlIdle(
        context->service->last_frame_attempt_complete_ms, now_ms);
    if (context->last_result == SENSOR_SAFE_OK) { return APP_INTERFACE_ENGINEERING_PORT_OK; }
    return context->last_result == SENSOR_SAFE_BUSY ?
        APP_INTERFACE_ENGINEERING_PORT_PENDING : APP_INTERFACE_ENGINEERING_PORT_FAILED;
}

/* 每次HELLO消费一个真实持久nonce；错误后不重发同端点或旧字节。 */
static AppInterfaceEngineeringPortResult SensorPort_SendHello(
    AppInterfaceSensorPortContext *context,
    const AppInterfaceEngineeringActivity *activity, uint8_t index)
{
    uint64_t now_ms = 0U;
    uint32_t nonce = 0U;
    uint32_t budget;
    AppInterfaceEngineeringPortResult entered = SensorPort_Enter(context, activity, &now_ms);
    if (entered != APP_INTERFACE_ENGINEERING_PORT_OK) { return entered; }
    if ((index >= SENSOR_SAFE_ENDPOINT_COUNT) ||
        ((context->hello_sent_mask & (uint8_t)(1U << index)) != 0U) ||
        (context->identity->initialized == 0U)) {
        return SensorPort_Fail(context, SENSOR_SAFE_STATE_ERROR);
    }
    context->identity_result = SensorSafeIdentity_NextHostNonce(context->identity, &nonce);
    if ((context->identity_result != SENSOR_SAFE_IDENTITY_OK) || (nonce == 0U)) {
        /* 持久身份错误属于完整性边界，保留原Identity结果并撤销旧传感器故障的恢复资格。 */
        AppInterfaceEngineering_ReportSensorFault(SENSOR_SAFE_STATE_ERROR, 0U);
        return SensorPort_Fail(context, SENSOR_SAFE_STATE_ERROR);
    }
    entered = SensorPort_Enter(context, activity, &now_ms);
    if (entered != APP_INTERFACE_ENGINEERING_PORT_OK) { return entered; }
    budget = SensorPort_ControlBudget(context, now_ms);
    if (budget == 0U) { return SensorPort_Fail(context, SENSOR_SAFE_DEADLINE_EXPIRED); }
    context->hello_nonce[index] = nonce;
    context->hello_sent_mask |= (uint8_t)(1U << index);
    context->hello_inflight_index = index;
    context->last_result = SensorSafeService_Hello(context->service, index, nonce, now_ms, budget);
    if (context->last_result != SENSOR_SAFE_OK) {
        return SensorPort_Fail(context, context->last_result);
    }
    return APP_INTERFACE_ENGINEERING_PORT_PENDING;
}

/* 只消费完整服务已验收的HELLO，不以本地发送成功建立会话。 */
static AppInterfaceEngineeringPortResult SensorPort_ProgressHello(
    AppInterfaceSensorPortContext *context, const AppInterfaceEngineeringActivity *activity)
{
    uint8_t index;
    const SensorSafeEndpointContext *endpoint;
    if (context->service->bus.pending.active != 0U) {
        return APP_INTERFACE_ENGINEERING_PORT_PENDING;
    }
    if (context->hello_inflight_index < SENSOR_SAFE_ENDPOINT_COUNT) {
        index = context->hello_inflight_index;
        endpoint = &context->service->bus.endpoints[index];
        if ((endpoint->identified == 0U) || (endpoint->silent_confirmed == 0U) ||
            (endpoint->session_id == 0U) ||
            ((uint32_t)(endpoint->session_id >> 32U) != context->hello_nonce[index]) ||
            (endpoint->host_nonce != context->hello_nonce[index])) {
            return SensorPort_Fail(context, SENSOR_SAFE_BAD_SESSION);
        }
        context->hello_confirmed_mask |= (uint8_t)(1U << index);
        context->hello_inflight_index = SENSOR_SAFE_ENDPOINT_NONE;
    }
    for (index = 0U; index < SENSOR_SAFE_ENDPOINT_COUNT; index++) {
        if ((context->service->bus.endpoints[index].configured != 0U) &&
            ((context->hello_confirmed_mask & (uint8_t)(1U << index)) == 0U)) {
            return SensorPort_SendHello(context, activity, index);
        }
    }
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 恢复权与运行动作分开；持久化和每次传输后重查原固定窗口，不延长TRIP截止。 */
static uint8_t SensorPort_RecoveryEnter(AppInterfaceSensorPortContext *context,
    const AppInterfaceEngineeringActivity *activity,
    AppInterfaceRecoveryCleanupWindow *window, uint64_t *now_ms)
{
    return (uint8_t)((context != NULL) && (context->initialized == 1U) &&
        (activity != NULL) && (context->service->initialized == 1U) &&
        (context->identity->initialized == 1U) &&
        SensorPort_SameEndpoint(&context->frozen_endpoint,
            &context->service->bus.endpoints[context->endpoint_index].config) &&
        /* 三种窗口均只授HELLO/STOP；收容及交接取消不冒充人工复位或诊断资格。 */
        ((AppInterfaceBoardCoordinator_ReadRecoveryCleanupWindow(activity, window) == APP_INTERFACE_OWNER_OK) ||
         (AppInterfaceBoardCoordinator_ReadHandoverCancelWindow(activity, window) == APP_INTERFACE_OWNER_OK) ||
         (AppInterfaceBoardCoordinator_ReadTripCleanupWindow(activity, window) == APP_INTERFACE_OWNER_OK)) &&
        (context->CheckActivity(context->activity_context, activity) == APP_INTERFACE_ENGINEERING_PORT_OK) &&
        (context->clock_fn(context->clock_context, now_ms) == 1U) &&
        (*now_ms >= window->issued_at_ms) && (*now_ms < window->deadline_ms) &&
        (SensorSafeUart6_IsActive() == 1U));
}

/* 原清理owner在其固定窗口清理旧会话，HELLO不授业务测量。 */
AppInterfaceEngineeringPortResult AppInterfaceSensorPort_PollRecoverySilence(
    AppInterfaceSensorPortContext *context, const AppInterfaceEngineeringActivity *activity)
{
    AppInterfaceRecoveryCleanupWindow window = {0};
    AppInterfaceSensorRecovery *recovery;
    SensorSafeServiceContext *service;
    SensorSafeTransportOps ops = {0};
    uint64_t now_ms = 0U, remaining;
    uint32_t tx_budget = 0U, nonce = 0U, timeout;
    uint8_t index, bit;
    AppInterfaceEngineeringPortResult idle;
    if (!SensorPort_RecoveryEnter(context, activity, &window, &now_ms)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    recovery = &context->recovery; service = context->service;
    if ((SensorSafeUart6_GetOps(&ops) != SENSOR_SAFE_OK) ||
        (SensorSafeUart6_GetTxBudget(&tx_budget) != SENSOR_SAFE_OK) ||
        (tx_budget != context->contract.maximum_tx_budget_ms) ||
        (ops.send != service->transport.ops.send) || (ops.receive != service->transport.ops.receive) ||
        (ops.platform_context != service->transport.ops.platform_context) ||
        (service->bus.state == SENSOR_SAFE_BUS_SAFE_LOCKED)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if ((recovery->initialized != 1U) || (recovery->boot_incarnation_id != window.boot_incarnation_id) ||
        /* 不同活动可能有相同数值的局部请求号；只有原事务清空后才换完整身份。 */
        !AppInterfaceEngineering_SameActivity(activity, &recovery->activity) ||
        (recovery->request_nonce != window.request_nonce)) {
        /* 旧实际事务须在原服务完成/到期，不能清空pending状态来接受下一人工请求。 */
        if (service->bus.pending.active != 0U || service->bus.silence_pending != 0U) {
            return APP_INTERFACE_ENGINEERING_PORT_PENDING;
        }
        (void)memset(recovery, 0, sizeof(*recovery));
        recovery->activity = *activity; recovery->boot_incarnation_id = window.boot_incarnation_id;
        recovery->request_nonce = window.request_nonce; recovery->inflight_index = SENSOR_SAFE_ENDPOINT_NONE;
        recovery->initialized = 1U;
    }
    if (!AppInterfaceEngineering_SameActivity(activity, &recovery->activity) || recovery->failed != 0U) {
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    if ((service->bus.pending.active != 0U) || (service->bus.silence_pending != 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_PENDING;
    }
    /* 已取消/过期的诊断流仍可能欠真实STOP；新人工请求用自身持久HELLO/STOP权限清理，不重放旧START或清待决服务。 */
    if (service->bus.state == SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY) {
        if ((service->monitor.contract == NULL) || (now_ms < service->last_frame_attempt_complete_ms)) {
            return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
        }
        idle = SensorPort_ControlIdle(context, now_ms);
        if (idle != APP_INTERFACE_ENGINEERING_PORT_OK) {
            recovery->last_result = context->last_result;
            return idle;
        }
        if (recovery->cleanup_stop_attempted != 0U) { return APP_INTERFACE_ENGINEERING_PORT_FAILED; }
        remaining = window.deadline_ms - now_ms;
        if (remaining <= context->contract.maximum_tx_budget_ms) { return APP_INTERFACE_ENGINEERING_PORT_NOT_READY; }
        timeout = remaining < context->contract.control_timeout_ms ? (uint32_t)remaining : context->contract.control_timeout_ms;
        recovery->cleanup_stop_attempted = 1U;
        recovery->last_result = SensorSafeService_Stop(service, now_ms, timeout);
        if (recovery->last_result != SENSOR_SAFE_OK) { recovery->failed = 1U; return APP_INTERFACE_ENGINEERING_PORT_FAILED; }
        return APP_INTERFACE_ENGINEERING_PORT_PENDING;
    }
    if (recovery->inflight_index < SENSOR_SAFE_ENDPOINT_COUNT) {
        const SensorSafeEndpointContext *endpoint = &service->bus.endpoints[recovery->inflight_index];
        nonce = recovery->host_nonce[recovery->inflight_index];
        if ((endpoint->identified != 1U) || (endpoint->silent_confirmed != 1U) ||
            (endpoint->session_id == 0U) || (endpoint->host_nonce != nonce) ||
            ((uint32_t)(endpoint->session_id >> 32U) != nonce)) {
            recovery->failed = 1U; recovery->last_result = SENSOR_SAFE_BAD_SESSION;
            return APP_INTERFACE_ENGINEERING_PORT_FAILED;
        }
        recovery->confirmed_mask |= (uint8_t)(1U << recovery->inflight_index);
        recovery->inflight_index = SENSOR_SAFE_ENDPOINT_NONE;
    }
    for (index = 0U; index < SENSOR_SAFE_ENDPOINT_COUNT; ++index) {
        if (service->bus.endpoints[index].configured == 0U) { continue; }
        bit = (uint8_t)(1U << index);
        if ((recovery->confirmed_mask & bit) != 0U) { continue; }
        if ((recovery->sent_mask & bit) != 0U) { return APP_INTERFACE_ENGINEERING_PORT_FAILED; }
        idle = SensorPort_ControlIdle(context, now_ms);
        if (idle != APP_INTERFACE_ENGINEERING_PORT_OK) {
            recovery->last_result = context->last_result;
            return idle;
        }
        /* 每端点/请求只预留一次；FRAM返回时若新帧已到，保存尚未发送的nonce等待原窗口。 */
        nonce = recovery->host_nonce[index];
        if (nonce == 0U) {
            context->identity_result = SensorSafeIdentity_NextHostNonce(context->identity, &nonce);
            if (context->identity_result != SENSOR_SAFE_IDENTITY_OK || nonce == 0U) {
                /* 恢复探测也保留实际存储/冲突/耗尽原因；新人工开始不能把身份失信当作普通通信恢复。 */
                AppInterfaceEngineering_ReportSensorFault(SENSOR_SAFE_STATE_ERROR, 0U);
                recovery->failed = 1U; recovery->last_result = SENSOR_SAFE_STATE_ERROR;
                return APP_INTERFACE_ENGINEERING_PORT_FAILED;
            }
            recovery->host_nonce[index] = nonce;
        }
        if (!SensorPort_RecoveryEnter(context, activity, &window, &now_ms)) {
            recovery->failed = 1U; return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
        }
        idle = SensorPort_ControlIdle(context, now_ms);
        if (idle != APP_INTERFACE_ENGINEERING_PORT_OK) {
            recovery->last_result = context->last_result;
            return idle;
        }
        remaining = window.deadline_ms - now_ms;
        if (remaining <= context->contract.maximum_tx_budget_ms) {
            recovery->failed = 1U; recovery->last_result = SENSOR_SAFE_DEADLINE_EXPIRED;
            return APP_INTERFACE_ENGINEERING_PORT_FAILED;
        }
        timeout = remaining < context->contract.control_timeout_ms ?
            (uint32_t)remaining : context->contract.control_timeout_ms;
        recovery->sent_mask |= bit;
        recovery->inflight_index = index;
        recovery->last_result = SensorSafeService_Hello(service, index, nonce, now_ms, timeout);
        if (recovery->last_result != SENSOR_SAFE_OK) {
            recovery->failed = 1U; return APP_INTERFACE_ENGINEERING_PORT_FAILED;
        }
        if (!SensorPort_RecoveryEnter(context, activity, &window, &now_ms)) {
            recovery->failed = 1U; return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
        }
        return APP_INTERFACE_ENGINEERING_PORT_PENDING;
    }
    return SensorPort_RemoteStopped(context) ? APP_INTERFACE_ENGINEERING_PORT_OK :
        APP_INTERFACE_ENGINEERING_PORT_PENDING;
}

/* 诊断流不是业务测量流；仅私有owner读快照，业务输入/结果发布和运动保持关闭。 */
uint8_t AppInterfaceSensorPort_IsRecoveryProbeActive(const AppInterfaceSensorPortContext *context)
{
    const AppInterfaceSensorRecovery *r;
    if (context == NULL || context->initialized != 1U) { return 0U; }
    r = &context->recovery;
    return (uint8_t)((r->initialized == 1U) &&
        ((r->probe_phase == APP_INTERFACE_PROBE_START) || (r->probe_phase == APP_INTERFACE_PROBE_STREAM) ||
         (r->probe_phase == APP_INTERFACE_PROBE_STOP)) &&
        AppInterfaceBoardCoordinator_CheckRecoveryRead(&r->activity, r->request_nonce,
            r->probe_issued_ms, r->probe_deadline_ms));
}

/* 诊断结束后推进实际STOP，超时保留清理义务。 */
static AppInterfaceEngineeringPortResult SensorPort_ProbeStop(
    AppInterfaceSensorPortContext *context, const AppInterfaceRecoveryCleanupWindow *window, uint64_t now_ms)
{
    SensorSafeServiceContext *service = context->service;
    AppInterfaceSensorRecovery *r = &context->recovery;
    uint64_t remaining;
    uint32_t timeout;
    AppInterfaceEngineeringPortResult idle;
    if (SensorPort_RemoteStopped(context)) { return APP_INTERFACE_ENGINEERING_PORT_OK; }
    if (service->bus.pending.active != 0U || service->bus.silence_pending != 0U) {
        return APP_INTERFACE_ENGINEERING_PORT_PENDING;
    }
    if (service->bus.state != SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY || service->monitor.contract == NULL ||
        now_ms < service->last_frame_attempt_complete_ms || now_ms >= window->deadline_ms) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    idle = SensorPort_ControlIdle(context, now_ms);
    if (idle != APP_INTERFACE_ENGINEERING_PORT_OK) {
        r->last_result = context->last_result;
        return idle;
    }
    if (r->probe_stop_attempted != 0U) { return APP_INTERFACE_ENGINEERING_PORT_FAILED; }
    remaining = window->deadline_ms - now_ms;
    if (remaining <= context->contract.maximum_tx_budget_ms) { return APP_INTERFACE_ENGINEERING_PORT_NOT_READY; }
    timeout = remaining < context->contract.control_timeout_ms ? (uint32_t)remaining : context->contract.control_timeout_ms;
    r->probe_stop_attempted = 1U;
    r->last_result = SensorSafeService_Stop(service, now_ms, timeout);
    return r->last_result == SENSOR_SAFE_OK ? APP_INTERFACE_ENGINEERING_PORT_PENDING : APP_INTERFACE_ENGINEERING_PORT_FAILED;
}

/* 取消私有探测仍须处理原待决事务，不清服务结构。 */
AppInterfaceEngineeringPortResult AppInterfaceSensorPort_AbortRecoveryProbe(
    AppInterfaceSensorPortContext *context, const AppInterfaceEngineeringActivity *activity)
{
    AppInterfaceRecoveryCleanupWindow window = {0};
    uint64_t now_ms = 0U;
    if (context == NULL || context->initialized != 1U) { return APP_INTERFACE_ENGINEERING_PORT_NOT_READY; }
    if (context->recovery.probe_phase == APP_INTERFACE_PROBE_NONE || SensorPort_RemoteStopped(context)) {
        return APP_INTERFACE_ENGINEERING_PORT_OK;
    }
    if ((AppInterfaceBoardCoordinator_ReadRecoveryAbortWindow(activity, &window) != APP_INTERFACE_OWNER_OK) ||
        !AppInterfaceEngineering_SameActivity(activity, &context->recovery.activity) ||
        (context->recovery.request_nonce != window.request_nonce) ||
        (context->CheckActivity(context->activity_context, activity) != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (context->clock_fn(context->clock_context, &now_ms) != 1U) || now_ms >= window.deadline_ms) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    return SensorPort_ProbeStop(context, &window, now_ms);
}

/* 私有owner验收真实诊断快照及质量，数据不进入业务结果。 */
AppInterfaceEngineeringPortResult AppInterfaceSensorPort_PollRecoveryProbe(
    AppInterfaceSensorPortContext *context, const AppInterfaceEngineeringActivity *activity,
    AppInterfaceEngineeringPortResult (*check_quality)(void *, const SensorSafeDm4Payload *, const SensorSafeSnapshot *),
    void *quality_context, SensorSafeSnapshot *out)
{
    AppInterfaceRecoveryCleanupWindow window = {0};
    SensorSafeDm4Payload payload = {0};
    SensorSafeSnapshot metadata = {0};
    SensorSafeServiceContext *service;
    AppInterfaceSensorRecovery *r;
    const SensorSafeProfileContract *profile = NULL;
    const uint16_t required = SENSOR_SAFE_STATUS_SNAPSHOT_COHERENT | SENSOR_SAFE_STATUS_DATA_VALID |
        SENSOR_SAFE_STATUS_MODE_MATCH | SENSOR_SAFE_STATUS_STREAM_ACTIVE |
        SENSOR_SAFE_STATUS_CONFIG_MATCH | SENSOR_SAFE_STATUS_SELF_TEST_OK;
    uint64_t now_ms = 0U, remaining;
    uint32_t timeout;
    AppInterfaceEngineeringPortResult stopped;
    if (out != NULL) { (void)memset(out, 0, sizeof(*out)); }
    if (context == NULL || out == NULL || check_quality == NULL || context->initialized != 1U ||
        (AppInterfaceBoardCoordinator_ReadRecoveryDiagnosticWindow(activity, &window) != APP_INTERFACE_OWNER_OK) ||
        (context->CheckActivity(context->activity_context, activity) != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (context->clock_fn(context->clock_context, &now_ms) != 1U) || (now_ms >= window.deadline_ms) ||
        (SensorSafeUart6_IsActive() != 1U)) { return APP_INTERFACE_ENGINEERING_PORT_NOT_READY; }
    service = context->service; r = &context->recovery;
    if (!AppInterfaceEngineering_SameActivity(activity, &r->activity) || r->request_nonce != window.request_nonce ||
        r->boot_incarnation_id != window.boot_incarnation_id || r->failed != 0U ||
        (AppInterfaceBoardCoordinator_LookupProfile(&context->frozen_endpoint.profile_key, &profile) != SENSOR_SAFE_OK) ||
        !SensorPort_SameEndpoint(&context->frozen_endpoint, &service->bus.endpoints[context->endpoint_index].config)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if (r->probe_phase == APP_INTERFACE_PROBE_NONE) {
        if (!SensorPort_RemoteStopped(context) || service->bus.endpoints[context->endpoint_index].start_used != 0U) {
            return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
        }
        remaining = window.deadline_ms - now_ms;
        if (remaining <= context->contract.maximum_tx_budget_ms) { return APP_INTERFACE_ENGINEERING_PORT_NOT_READY; }
        timeout = remaining < context->contract.control_timeout_ms ? (uint32_t)remaining : context->contract.control_timeout_ms;
        r->probe_session = service->bus.endpoints[context->endpoint_index].session_id;
        r->probe_issued_ms = window.issued_at_ms; r->probe_deadline_ms = window.deadline_ms;
        r->probe_phase = APP_INTERFACE_PROBE_START;
        r->last_result = SensorPort_Start(context, now_ms, timeout);
        if (r->last_result != SENSOR_SAFE_OK) { r->probe_phase = APP_INTERFACE_PROBE_FAILED; return APP_INTERFACE_ENGINEERING_PORT_FAILED; }
        return APP_INTERFACE_ENGINEERING_PORT_PENDING;
    }
    if (r->probe_phase == APP_INTERFACE_PROBE_FAILED) { return APP_INTERFACE_ENGINEERING_PORT_FAILED; }
    if (r->probe_phase == APP_INTERFACE_PROBE_START) {
        if (service->bus.pending.active != 0U) { return APP_INTERFACE_ENGINEERING_PORT_PENDING; }
        if (service->bus.state != SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY ||
            service->bus.active_endpoint_index != context->endpoint_index ||
            service->monitor.expected_session_id != r->probe_session) {
            r->probe_phase = APP_INTERFACE_PROBE_FAILED; return APP_INTERFACE_ENGINEERING_PORT_FAILED;
        }
        r->probe_phase = APP_INTERFACE_PROBE_STREAM;
    }
    if (r->probe_phase == APP_INTERFACE_PROBE_STREAM) {
        if (service->bus.state != SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY || service->monitor.armed != 1U) {
            r->probe_phase = APP_INTERFACE_PROBE_FAILED; return APP_INTERFACE_ENGINEERING_PORT_FAILED;
        }
        if (service->monitor.valid != 1U) { return APP_INTERFACE_ENGINEERING_PORT_PENDING; }
        r->last_result = SensorSafeService_ReadDm4Snapshot(service, now_ms, &payload, &metadata);
        if (r->last_result != SENSOR_SAFE_OK || metadata.session_id != r->probe_session ||
            metadata.source_address != context->frozen_endpoint.address ||
            metadata.safety_param_crc32 != context->frozen_endpoint.safety_param_crc32 ||
            metadata.rx_sof_time_ms <= service->monitor.start_response_complete_ms ||
            metadata.rx_complete_time_ms > now_ms || metadata.expire_time_ms <= now_ms ||
            (metadata.safety_status & required) != required ||
            (metadata.safety_diag & (profile->whole_frame_reject_diag_mask | SENSOR_SAFE_DIAG_LOW_SIGNAL_QUALITY)) != 0U ||
            payload.signal_quality > 100U) {
            r->probe_phase = APP_INTERFACE_PROBE_FAILED; return APP_INTERFACE_ENGINEERING_PORT_FAILED;
        }
        /* 质量策略与测量共用；未合格时不保存健康事实，也不发布业务结果。 */
        const uint64_t quality_started_ms = now_ms;
        const AppInterfaceEngineeringPortResult quality_result = check_quality(quality_context, &payload, &metadata);
        if (quality_result != APP_INTERFACE_ENGINEERING_PORT_OK && quality_result != APP_INTERFACE_ENGINEERING_PORT_PENDING) {
            r->probe_phase = APP_INTERFACE_PROBE_FAILED;
            return quality_result;
        }
        /* 回调可能耗时或收到取消；实际STOP继续使用原窗口和调用后的真实时间。 */
        if (!AppInterfaceBoardCoordinator_CheckRecoveryRead(activity, r->request_nonce,
                r->probe_issued_ms, r->probe_deadline_ms) ||
            context->clock_fn(context->clock_context, &now_ms) != 1U || now_ms < quality_started_ms ||
            now_ms >= window.deadline_ms || now_ms >= metadata.expire_time_ms) {
            r->probe_phase = APP_INTERFACE_PROBE_FAILED;
            return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
        }
        if (quality_result == APP_INTERFACE_ENGINEERING_PORT_PENDING) { return quality_result; }
        r->health = metadata; r->probe_phase = APP_INTERFACE_PROBE_STOP;
    }
    if (r->probe_phase == APP_INTERFACE_PROBE_STOP) {
        stopped = SensorPort_ProbeStop(context, &window, now_ms);
        if (stopped != APP_INTERFACE_ENGINEERING_PORT_OK) { return stopped; }
        r->probe_phase = APP_INTERFACE_PROBE_COMPLETE;
    }
    if (r->probe_phase == APP_INTERFACE_PROBE_COMPLETE && SensorPort_RemoteStopped(context)) {
        *out = r->health; return APP_INTERFACE_ENGINEERING_PORT_OK;
    }
    return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
}

/* 一次性准备真实SensorSafe绑定，不默认准入或时间。 */
AppInterfaceEngineeringPortResult AppInterfaceSensorPort_Prepare(
    AppInterfaceSensorPortContext *context, SensorSafeServiceContext *service,
    SensorSafeIdentityContext *identity, uint8_t endpoint_index,
    AppInterfaceEngineeringPortResult (*check_activity)(
        void *, const AppInterfaceEngineeringActivity *),
    void *activity_context, AppInterfaceEngineeringClockFn clock_fn,
    void *clock_context, const AppInterfaceSensorContract *contract)
{
    if ((context == NULL) || (service == NULL) || (identity == NULL) ||
        (check_activity == NULL) || (clock_fn == NULL) || (contract == NULL) ||
        (context->initialized != 0U) || (service->initialized == 0U) ||
        (identity->initialized == 0U) || (endpoint_index >= SENSOR_SAFE_ENDPOINT_COUNT) ||
        (service->bus.endpoints[endpoint_index].configured == 0U) ||
        (contract->maximum_tx_budget_ms == 0U) ||
        (contract->control_timeout_ms <= contract->maximum_tx_budget_ms) ||
        (contract->control_timeout_ms == UINT32_MAX)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    (void)memset(context, 0, sizeof(*context));
    context->service = service;
    context->identity = identity;
    context->endpoint_index = endpoint_index;
    context->frozen_endpoint = service->bus.endpoints[endpoint_index].config;
    context->contract = *contract;
    context->CheckActivity = check_activity;
    context->activity_context = activity_context;
    context->clock_fn = clock_fn;
    context->clock_context = clock_context;
    context->hello_inflight_index = SENSOR_SAFE_ENDPOINT_NONE;
    context->initialized = 1U;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 在原动作/资格下提交START或STOP，不能借普通协议。 */
AppInterfaceEngineeringPortResult AppInterfaceSensorPort_Begin(
    void *port_context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, const SafetyRuntimeTickObservation *observation)
{
    AppInterfaceSensorPortContext *context = port_context;
    const SensorSafeProfileContract *profile = NULL;
    SensorSafeTransportOps ops;
    AppInterfaceEngineeringPortResult result;
    uint64_t now_ms = 0U;
    uint32_t tx_budget_ms = 0U;
    (void)observation;
    if ((context == NULL) || (context->initialized == 0U) || (activity == NULL) ||
        (action == NULL) || (action->action_id == 0U) ||
        ((action->type != SAFETY_RUNTIME_ACTION_SENSOR_START) &&
         (action->type != SAFETY_RUNTIME_ACTION_SENSOR_STOP))) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if ((context->action_present != 0U) &&
        ((action->action_id <= context->action.action_id) ||
         (AppInterfaceEngineering_SameActivity(activity, &context->activity) == 0U))) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    /* 同一已安装Profile不替代活动票；候选解码本身仍不授线路访问。 */
    context->last_result = AppInterfaceBoardCoordinator_LookupProfile(
        &context->frozen_endpoint.profile_key, &profile);
    if (context->last_result != SENSOR_SAFE_OK) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if ((context->frozen_endpoint.profile_key.sensor_type != SENSOR_SAFE_DM4_SENSOR_TYPE) ||
        (context->frozen_endpoint.profile_key.safety_function_id != SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER) ||
        (context->CheckActivity(context->activity_context, activity) != APP_INTERFACE_ENGINEERING_PORT_OK)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    context->activity = *activity;
    context->action = *action;
    context->action_present = 1U;
    if (AppInterfaceEngineering_ReadActionWindow(activity, action,
        &context->issued_at_ms, &context->deadline_ms) != APP_INTERFACE_ENGINEERING_PORT_OK) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    context->last_now_ms = context->issued_at_ms;
    result = SensorPort_Enter(context, activity, &now_ms);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    if ((SensorSafeUart6_GetOps(&ops) != SENSOR_SAFE_OK) ||
        (SensorSafeUart6_GetTxBudget(&tx_budget_ms) != SENSOR_SAFE_OK) ||
        (tx_budget_ms != context->contract.maximum_tx_budget_ms) ||
        (ops.send != context->service->transport.ops.send) ||
        (ops.receive != context->service->transport.ops.receive) ||
        (ops.platform_context != context->service->transport.ops.platform_context)) {
        return SensorPort_Fail(context, SENSOR_SAFE_STATE_ERROR);
    }
    if (SensorSafeUart6_IsActive() == 0U) {
        context->last_result = AppInterfaceSensorPort_Activate(context);
        if (context->last_result != SENSOR_SAFE_OK) {
            return SensorPort_Fail(context, context->last_result);
        }
    }
    if (action->type == SAFETY_RUNTIME_ACTION_SENSOR_STOP) {
        /* START尚未提交的取消也须接收真实HELLO/静默；沿原Activate核权，不将未启动当作已停流。 */
        context->phase = APP_INTERFACE_SENSOR_PHASE_STOP_WINDOW;
        return APP_INTERFACE_ENGINEERING_PORT_OK;
    }
    context->hello_sent_mask = 0U;
    context->hello_confirmed_mask = 0U;
    context->hello_inflight_index = SENSOR_SAFE_ENDPOINT_NONE;
    context->phase = APP_INTERFACE_SENSOR_PHASE_HELLO;
    result = SensorPort_ProgressHello(context, activity);
    return ((result == APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (result == APP_INTERFACE_ENGINEERING_PORT_PENDING)) ?
        APP_INTERFACE_ENGINEERING_PORT_OK : result;
}

/* 按原事务身份轮询实际确认，不造传感器完成。 */
AppInterfaceEngineeringPortResult AppInterfaceSensorPort_PollAction(
    void *port_context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, uint64_t call_now_ms,
    SafetyRuntimeEvent *out_event)
{
    AppInterfaceSensorPortContext *context = port_context;
    AppInterfaceEngineeringPortResult result;
    uint64_t now_ms = 0U;
    uint32_t budget;
    (void)call_now_ms;
    if (out_event != NULL) { (void)memset(out_event, 0, sizeof(*out_event)); }
    if ((context == NULL) || (out_event == NULL) || (action == NULL) ||
        (context->action_present == 0U) ||
        (action->action_id != context->action.action_id) || (action->type != context->action.type)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    result = SensorPort_Enter(context, activity, &now_ms);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    if (context->phase == APP_INTERFACE_SENSOR_PHASE_FAILED) {
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    context->last_result = SensorSafeService_Tick(context->service, now_ms);
    if (context->last_result != SENSOR_SAFE_OK) {
        return SensorPort_Fail(context, context->last_result);
    }
    if (action->type == SAFETY_RUNTIME_ACTION_SENSOR_START) {
        if (context->phase == APP_INTERFACE_SENSOR_PHASE_HELLO) {
            result = SensorPort_ProgressHello(context, activity);
            if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
            result = SensorPort_Enter(context, activity, &now_ms);
            if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
            budget = SensorPort_ControlBudget(context, now_ms);
            if (budget == 0U) { return SensorPort_Fail(context, SENSOR_SAFE_DEADLINE_EXPIRED); }
            /* HELLO/核权实际I/O之后再次观察STOP，未尝试START时保留HELLO阶段供可信取消证明。 */
            if (AppInterfaceEngineering_CanSubmitMeasurementAction(activity, &context->action) != 1U) {
                return APP_INTERFACE_ENGINEERING_PORT_PENDING;
            }
            context->last_result = SensorPort_Start(context, now_ms, budget);
            if (context->last_result != SENSOR_SAFE_OK) {
                return SensorPort_Fail(context, context->last_result);
            }
            context->phase = APP_INTERFACE_SENSOR_PHASE_START;
            return APP_INTERFACE_ENGINEERING_PORT_PENDING;
        }
        if ((SensorSafeService_IsActive(context->service) == 0U) ||
            (context->service->bus.pending.active != 0U)) {
            return APP_INTERFACE_ENGINEERING_PORT_PENDING;
        }
        if ((context->service->bus.active_endpoint_index != context->endpoint_index) ||
            (context->service->bus.endpoints[context->endpoint_index].session_id == 0U) ||
            ((uint32_t)(context->service->bus.endpoints[context->endpoint_index].session_id >> 32U) !=
             context->hello_nonce[context->endpoint_index])) {
            return SensorPort_Fail(context, SENSOR_SAFE_BAD_SESSION);
        }
        context->active_session_id = context->service->bus.endpoints[context->endpoint_index].session_id;
        context->phase = APP_INTERFACE_SENSOR_PHASE_STREAMING;
    } else {
        if (SensorPort_RemoteStopped(context) == 0U) {
            if (context->service->bus.pending.active != 0U) {
                return APP_INTERFACE_ENGINEERING_PORT_PENDING;
            }
            if ((context->phase == APP_INTERFACE_SENSOR_PHASE_STOP_WINDOW) &&
                (SensorSafeService_IsActive(context->service) != 0U)) {
                result = SensorPort_ControlIdle(context, now_ms);
                if (result == APP_INTERFACE_ENGINEERING_PORT_PENDING) { return result; }
                if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
                    return SensorPort_Fail(context, context->last_result);
                }
                budget = SensorPort_ControlBudget(context, now_ms);
                if (budget == 0U) { return SensorPort_Fail(context, SENSOR_SAFE_DEADLINE_EXPIRED); }
                context->last_result = SensorSafeService_Stop(context->service, now_ms, budget);
                if (context->last_result == SENSOR_SAFE_BUSY) {
                    return APP_INTERFACE_ENGINEERING_PORT_PENDING;
                }
                if (context->last_result != SENSOR_SAFE_OK) {
                    return SensorPort_Fail(context, context->last_result);
                }
                context->phase = APP_INTERFACE_SENSOR_PHASE_STOP;
            } else if ((context->service->bus.silence_pending == 0U) &&
                       (context->service->bus.active_endpoint_index == SENSOR_SAFE_ENDPOINT_NONE)) {
                result = SensorPort_ProgressHello(context, activity);
                if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
            }
            return APP_INTERFACE_ENGINEERING_PORT_PENDING;
        }
        context->active_session_id = 0U;
        context->phase = APP_INTERFACE_SENSOR_PHASE_STOPPED;
    }
    result = SensorPort_Enter(context, activity, &now_ms);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    out_event->type = SAFETY_RUNTIME_EVENT_ACTION_COMPLETED;
    out_event->now_ms = now_ms;
    out_event->action_id = context->action.action_id;
    out_event->action_type = context->action.type;
    out_event->port_status = SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 读取远端停止和本地静默实际事实，缺一拒绝。 */
AppInterfaceEngineeringPortResult AppInterfaceSensorPort_ReadStopped(
    AppInterfaceSensorPortContext *context, const AppInterfaceEngineeringActivity *activity)
{
    if ((context == NULL) || (context->initialized == 0U) || (activity == NULL) ||
        (AppInterfaceEngineering_SameActivity(activity, &context->activity) == 0U) ||
        (context->CheckActivity(context->activity_context, activity) != APP_INTERFACE_ENGINEERING_PORT_OK)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    return (SensorPort_RemoteStopped(context) != 0U) ?
        APP_INTERFACE_ENGINEERING_PORT_OK : APP_INTERFACE_ENGINEERING_PORT_PENDING;
}

/* 失败锁住本数据源；不把上次帧或上次采样当作本次成功结果。 */
static SensorSafeResult AppInterfaceDm4Simulator_Fail(
    AppInterfaceDm4Simulator *context, SensorSafeResult reason)
{
    context->enabled = 0U;
    context->last_result = reason;
    return reason;
}

/* 初始化只核对原44字节布局和必需输入；诊断在发帧时映射，不提前吞掉故障样本。 */
static SensorSafeResult AppInterfaceDm4Simulator_EncodeSample(
    const SensorSafeDm4Payload *sample,
    uint8_t payload[SENSOR_SAFE_DM4_PAYLOAD_LEN])
{
    SensorSafeResult result = SensorSafeProfileDm4_EncodePayload(sample, payload);
    if (result != SENSOR_SAFE_OK) { return result; }
    if ((sample->field_valid_mask & SENSOR_SAFE_DM4_LEVEL_REQUIRED_MASK) !=
        SENSOR_SAFE_DM4_LEVEL_REQUIRED_MASK) {
        return SENSOR_SAFE_DATA_INVALID;
    }
    return SENSOR_SAFE_OK;
}

/* 显式身份按真实整帧编码器校验；编码只用于构造数据，不武装Monitor。 */
SensorSafeResult AppInterfaceDm4Simulator_Init(
    AppInterfaceDm4Simulator *context,
    const SensorSafeRuntimeReportFields *identity,
    const SensorSafeDm4Payload *sample,
    uint64_t first_sof_ms, uint32_t period_ms)
{
    SensorSafeRuntimeReportFields fields;
    SensorSafeResult result;
    uint8_t payload[SENSOR_SAFE_DM4_PAYLOAD_LEN];
    uint8_t frame[SENSOR_SAFE_DM4_FRAME_LEN];
    size_t frame_len = 0U;
    if (context == NULL) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    if ((context->initialized == 1U) && (context->enabled == 1U)) {
        return SENSOR_SAFE_BUSY;
    }
    (void)memset(context, 0, sizeof(*context));
    if ((identity == NULL) || (sample == NULL)) {
        return AppInterfaceDm4Simulator_Fail(context, SENSOR_SAFE_INVALID_ARGUMENT);
    }
    if ((period_ms < APP_INTERFACE_DM4_SIMULATOR_WIRE_TIME_MS) ||
        (period_ms == UINT32_MAX) ||
        (first_sof_ms >= (UINT64_MAX - APP_INTERFACE_DM4_SIMULATOR_WIRE_TIME_MS))) {
        return AppInterfaceDm4Simulator_Fail(context, SENSOR_SAFE_INVALID_ARGUMENT);
    }
    if ((identity->profile_key.sensor_type != SENSOR_SAFE_DM4_SENSOR_TYPE) ||
        (identity->profile_key.profile_id != SENSOR_SAFE_DM4_PROFILE_ID) ||
        (identity->profile_key.profile_version != SENSOR_SAFE_DM4_PROFILE_VERSION) ||
        (identity->profile_key.safety_function_id != SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER)) {
        return AppInterfaceDm4Simulator_Fail(context, SENSOR_SAFE_BAD_PROFILE);
    }
    if (identity->dst_id != SENSOR_SAFE_CPU2_ADDRESS) {
        return AppInterfaceDm4Simulator_Fail(context, SENSOR_SAFE_IDENTITY_CONFLICT);
    }
    result = AppInterfaceDm4Simulator_EncodeSample(sample, payload);
    if (result != SENSOR_SAFE_OK) { return AppInterfaceDm4Simulator_Fail(context, result); }
    fields = *identity;
    fields.profile_payload = payload;
    fields.profile_payload_len = SENSOR_SAFE_DM4_PAYLOAD_LEN;
    result = SensorSafeFrame_EncodeRuntimeReport(&fields, frame, sizeof(frame), &frame_len);
    if (result != SENSOR_SAFE_OK) { return AppInterfaceDm4Simulator_Fail(context, result); }
    if (frame_len != SENSOR_SAFE_DM4_FRAME_LEN) {
        return AppInterfaceDm4Simulator_Fail(context, SENSOR_SAFE_BAD_LENGTH);
    }
    context->identity = fields;
    /* 不存调用方或栈上payload地址，TakeEvent只在原编码器调用期间绑定局部数组。 */
    context->identity.profile_payload = NULL;
    context->sample = *sample;
    context->next_sof_ms = first_sof_ms;
    context->period_ms = period_ms;
    context->initialized = 1U;
    context->enabled = 1U;
    context->last_result = SENSOR_SAFE_OK;
    return SENSOR_SAFE_OK;
}

/* 非法新采样使源失败关闭，不能静默继续重复旧采样。 */
SensorSafeResult AppInterfaceDm4Simulator_SetSample(
    AppInterfaceDm4Simulator *context, const SensorSafeDm4Payload *sample)
{
    uint8_t payload[SENSOR_SAFE_DM4_PAYLOAD_LEN];
    SensorSafeResult result;
    if (context == NULL) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    if ((context->initialized != 1U) || (context->enabled != 1U)) {
        return (context->last_result != SENSOR_SAFE_OK) ?
            context->last_result : SENSOR_SAFE_STATE_ERROR;
    }
    result = AppInterfaceDm4Simulator_EncodeSample(sample, payload);
    if (result != SENSOR_SAFE_OK) { return AppInterfaceDm4Simulator_Fail(context, result); }
    context->sample = *sample;
    return SENSOR_SAFE_OK;
}

/* SOF沿固定period网格前进；积压用一次除法跳过，不循环追赶旧帧。 */
SensorSafeResult AppInterfaceDm4Simulator_TakeEvent(
    AppInterfaceDm4Simulator *context, uint64_t now_ms,
    SensorSafeUart6Event *out_event)
{
    SensorSafeRuntimeReportFields fields;
    SensorSafeDm4Payload prepared_sample;
    SensorSafeResult result;
    uint8_t payload[SENSOR_SAFE_DM4_PAYLOAD_LEN];
    uint64_t complete_ms;
    uint64_t next_sof_ms = 0U;
    uint64_t skipped;
    uint8_t sequence_exhausted;
    size_t frame_len = 0U;
    if (out_event != NULL) { (void)memset(out_event, 0, sizeof(*out_event)); }
    if ((context == NULL) || (out_event == NULL)) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    if (context->initialized != 1U) { return SENSOR_SAFE_STATE_ERROR; }
    if (context->enabled != 1U) {
        return (context->last_result != SENSOR_SAFE_OK) ?
            context->last_result : SENSOR_SAFE_STATE_ERROR;
    }
    if (context->sequence_exhausted != 0U) {
        return AppInterfaceDm4Simulator_Fail(context, SENSOR_SAFE_SEQUENCE_EXHAUSTED);
    }
    if ((now_ms == UINT64_MAX) ||
        ((context->clock_seen != 0U) && (now_ms < context->last_now_ms))) {
        return AppInterfaceDm4Simulator_Fail(context, SENSOR_SAFE_STATE_ERROR);
    }
    context->last_now_ms = now_ms;
    context->clock_seen = 1U;
    if ((context->period_ms < APP_INTERFACE_DM4_SIMULATOR_WIRE_TIME_MS) ||
        (context->period_ms == UINT32_MAX) ||
        (context->next_sof_ms >=
            (UINT64_MAX - APP_INTERFACE_DM4_SIMULATOR_WIRE_TIME_MS))) {
        return AppInterfaceDm4Simulator_Fail(context, SENSOR_SAFE_DEADLINE_EXPIRED);
    }
    complete_ms = context->next_sof_ms + APP_INTERFACE_DM4_SIMULATOR_WIRE_TIME_MS;
    if (now_ms < complete_ms) { return SENSOR_SAFE_TIMEOUT; }
    sequence_exhausted = (uint8_t)(
        (context->identity.stream_seq == SENSOR_SAFE_RUNTIME_SEQUENCE_MAX_NORMAL) ||
        (context->identity.sample_counter == SENSOR_SAFE_RUNTIME_SEQUENCE_MAX_NORMAL));
    if (sequence_exhausted == 0U) {
        if (context->next_sof_ms >= (UINT64_MAX - context->period_ms)) {
            return AppInterfaceDm4Simulator_Fail(context, SENSOR_SAFE_DEADLINE_EXPIRED);
        }
        next_sof_ms = context->next_sof_ms + context->period_ms;
        if (next_sof_ms <= now_ms) {
            skipped = (now_ms - next_sof_ms) / context->period_ms + 1U;
            if (skipped > ((UINT64_MAX - 1U - next_sof_ms) / context->period_ms)) {
                return AppInterfaceDm4Simulator_Fail(context, SENSOR_SAFE_DEADLINE_EXPIRED);
            }
            next_sof_ms += skipped * context->period_ms;
        }
        if (next_sof_ms >= (UINT64_MAX - APP_INTERFACE_DM4_SIMULATOR_WIRE_TIME_MS)) {
            return AppInterfaceDm4Simulator_Fail(context, SENSOR_SAFE_DEADLINE_EXPIRED);
        }
    }
    fields = context->identity;
    /* 只改当前帧副本；恢复后的新样本不继承上帧清除的状态。 */
    prepared_sample = context->sample;
    result = SensorSafeProfileDm4_ApplyStatus(&prepared_sample,
        fields.profile_key.safety_function_id, &fields.safety_status, &fields.safety_diag);
    if (result == SENSOR_SAFE_OK) {
        result = SensorSafeProfileDm4_EncodePayload(&prepared_sample, payload);
    }
    if (result != SENSOR_SAFE_OK) { return AppInterfaceDm4Simulator_Fail(context, result); }
    fields.profile_payload = payload;
    fields.profile_payload_len = SENSOR_SAFE_DM4_PAYLOAD_LEN;
    result = SensorSafeFrame_EncodeRuntimeReport(&fields, out_event->frame,
        sizeof(out_event->frame), &frame_len);
    if ((result != SENSOR_SAFE_OK) || (frame_len != SENSOR_SAFE_DM4_FRAME_LEN)) {
        (void)memset(out_event, 0, sizeof(*out_event));
        return AppInterfaceDm4Simulator_Fail(context,
            (result != SENSOR_SAFE_OK) ? result : SENSOR_SAFE_BAD_LENGTH);
    }
    out_event->kind = SENSOR_SAFE_UART6_EVENT_FRAME;
    out_event->result = SENSOR_SAFE_OK;
    /* generation保留0：原始模拟帧本身不签发真实UART接管资格。 */
    out_event->frame_len = frame_len;
    out_event->rx_sof_time_ms = context->next_sof_ms;
    out_event->rx_complete_time_ms = complete_ms;
    out_event->timestamp_valid = 1U;
    context->sequence_exhausted = sequence_exhausted;
    if (sequence_exhausted == 0U) {
        context->identity.stream_seq++;
        context->identity.sample_counter++;
        context->next_sof_ms = next_sof_ms;
    }
    context->last_result = SENSOR_SAFE_OK;
    return SENSOR_SAFE_OK;
}

/* 只关闭源，不改外部状态机、Monitor、UART和物理输出。 */
SensorSafeResult AppInterfaceDm4Simulator_Stop(AppInterfaceDm4Simulator *context)
{
    if (context == NULL) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    if (context->initialized != 1U) { return SENSOR_SAFE_STATE_ERROR; }
    context->enabled = 0U;
    return SENSOR_SAFE_OK;
}
