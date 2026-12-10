/*
 * 模块职责：实现 SensorSafe 单端点配置、HELLO 会话验收和失效会话封锁。
 * 故障约束：任何身份、目录或会话新鲜度不一致都保持端点未识别并失败关闭。
 */
#include "Core/sensor_safe_endpoint.h"

#include <string.h>

/*
 * 函数用途：饱和增加端点诊断计数，避免长期运行后计数回绕。
 * 调用场景：HELLO 成功和会话撤销路径内部调用。
 * 关键约束：空指针不操作，达到 UINT32_MAX 后保持饱和。
 */
static void SensorSafeEndpoint_Increment(uint32_t *counter)
{
    if ((counter != NULL) && (*counter != UINT32_MAX)) {
        (*counter)++;
    }
}

/*
 * 函数用途：比较两个 Profile 键是否逐字段完全一致。
 * 调用场景：START 前核对端点静态配置与只读 Profile 契约。
 * 关键约束：不允许用帧长或部分字段替代四元组精确匹配。
 */
static uint8_t SensorSafeEndpoint_ProfileKeyEqual(
    const SensorSafeProfileKey *left,
    const SensorSafeProfileKey *right)
{
    if ((left == NULL) || (right == NULL)) {
        return 0U;
    }
    return (((left->sensor_type == right->sensor_type) &&
                     (left->profile_id == right->profile_id) &&
                     (left->profile_version == right->profile_version) &&
                     (left->safety_function_id == right->safety_function_id)) ? 1U : 0U);
}

/*
 * 函数用途：检查新会话是否与本槽当前或近期失效会话重复。
 * 调用场景：HELLO 响应通过基础帧校验后、写入端点上下文前调用。
 * 关键约束：历史窗口是附加诊断，不能替代双方持久化单调会话序号。
 */
static uint8_t SensorSafeEndpoint_IsSessionRepeated(
    const SensorSafeEndpointContext *context,
    uint64_t session_id)
{
    uint8_t local_index;

    if ((context == NULL) || (session_id == 0U)) {
        return 1U;
    }
    if (context->session_id == session_id) {
        return 1U;
    }
    for (local_index = 0U; local_index < SENSOR_SAFE_INVALID_SESSION_HISTORY; local_index++) {
        if (context->invalid_sessions[local_index] == session_id) {
            return 1U;
        }
    }
    return 0U;
}

/*
 * 函数用途：把端点上下文恢复为未配置且无会话的安全初态。
 * 调用场景：总线上下文初始化时对两个固定槽逐一调用。
 * 关键约束：本函数只清理内存，不授予端点发送权，也不执行通信。
 */
void SensorSafeEndpoint_Init(SensorSafeEndpointContext *context)
{
    if (context == NULL) {
        return;
    }
    (void)memset(context, 0, sizeof(*context));
    context->last_failure = SENSOR_SAFE_STATE_ERROR;
}

/*
 * 函数用途：写入一个端点的受控静态身份和摘要配置。
 * 调用场景：系统启动后、任何 HELLO 或 START 之前调用。
 * 关键约束：地址、类型、设备身份和 Profile 键必须明确，禁止广播和通配配置。
 */
SensorSafeResult SensorSafeEndpoint_Configure(
    SensorSafeEndpointContext *context,
    const SensorSafeEndpointConfig *config)
{
    if ((context == NULL) || (config == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if ((config->address == 0U) ||
        (config->address == SENSOR_SAFE_CPU2_ADDRESS) ||
        (config->address == 0xFFU) ||
        (config->sensor_type == 0U) ||
        (config->sensor_type >= 0xF0U) ||
        (config->device_id == 0U) ||
        (config->profile_key.sensor_type != config->sensor_type) ||
        (config->profile_key.profile_id == 0U) ||
        (config->profile_key.safety_function_id == 0U) ||
        ((config->wire_format_version != 0U) &&
         (config->wire_format_version != SENSOR_SAFE_WIRE_FORMAT_VERSION) &&
         (config->wire_format_version != SENSOR_SAFE_SSC1_WIRE_VERSION)) ||
        ((config->wire_format_version == SENSOR_SAFE_SSC1_WIRE_VERSION) &&
         ((config->profile_catalog_crc32 != 0U) || (config->profile_config_crc32 == 0U)))) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }

    SensorSafeEndpoint_Init(context);
    context->config = *config;
    context->configured = 1U;
    context->last_failure = SENSOR_SAFE_OK;
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：验收 HELLO 响应并原子建立端点的新 64 位会话。
 * 调用场景：控制帧、事务号、地址和 CRC 均由 client 验证通过后调用。
 * 关键约束：host_nonce 必须由调用方先可靠持久化；会话高 32 位必须回显该值且不能复用近期失效会话。
 */
SensorSafeResult SensorSafeEndpoint_AcceptHello(
    SensorSafeEndpointContext *context,
    uint32_t committed_host_nonce,
    uint64_t session_id,
    const SensorSafeHelloResponse *response)
{
    if ((context == NULL) || (response == NULL) ||
        (context->configured == 0U) || (committed_host_nonce == 0U)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    /* HELLO 的状态、静态身份、目录摘要和新会话必须全部一致，禁止部分建会话。 */
    if ((response->payload_version != SENSOR_SAFE_PAYLOAD_VERSION) ||
        (response->sensor_state != 0x01U)) {
        context->last_failure = SENSOR_SAFE_STATE_ERROR;
        return SENSOR_SAFE_STATE_ERROR;
    }
    if ((response->sensor_type != context->config.sensor_type) ||
        (response->device_id != context->config.device_id)) {
        context->last_failure = SENSOR_SAFE_IDENTITY_CONFLICT;
        return SENSOR_SAFE_IDENTITY_CONFLICT;
    }
    /* SSC1 应答没有目录摘要，配置与参数通过 START 单独比对。 */
    if ((context->config.wire_format_version != SENSOR_SAFE_SSC1_WIRE_VERSION) &&
        (response->profile_catalog_crc32 != context->config.profile_catalog_crc32)) {
        context->last_failure = SENSOR_SAFE_BAD_PROFILE_CONFIG;
        return SENSOR_SAFE_BAD_PROFILE_CONFIG;
    }
    if (((uint32_t)(session_id >> 32U) != committed_host_nonce) ||
        ((uint32_t)session_id == 0U) ||
        (SensorSafeEndpoint_IsSessionRepeated(context, session_id) != 0U)) {
        context->last_failure = SENSOR_SAFE_BAD_SESSION;
        return SENSOR_SAFE_BAD_SESSION;
    }

    /* HELLO 会使旧会话永久失效，先纳入近期窗口再提交新会话。 */
    if (context->session_id != 0U) {
        context->invalid_sessions[context->invalid_session_head] = context->session_id;
        context->invalid_session_head = (uint8_t)(
            (context->invalid_session_head + 1U) % SENSOR_SAFE_INVALID_SESSION_HISTORY);
    }
    context->session_id = session_id;
    context->host_nonce = committed_host_nonce;
    context->identified = 1U;
    context->silent_confirmed = 1U;
    context->start_used = 0U;
    context->last_failure = SENSOR_SAFE_OK;
    SensorSafeEndpoint_Increment(&context->hello_count);
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：判断当前端点是否具备一次 START 的完整前置条件。
 * 调用场景：总线管理器准备建立唯一活动流时调用。
 * 关键约束：只读检查身份、会话、静默证据和摘要，不改变端点或总线状态。
 */
static SensorSafeResult SensorSafeEndpoint_CheckStartReadyMode(
    const SensorSafeEndpointContext *context,
    const SensorSafeProfileContract *contract,
    uint32_t safety_param_crc32,
    uint8_t require_production_admission)
{
    if ((context == NULL) || (contract == NULL)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    /* START 前必须已有身份、会话、静默证据且当前会话尚未使用过 START。 */
    if ((context->configured == 0U) || (context->identified == 0U) ||
        (context->silent_confirmed == 0U) || (context->session_id == 0U) ||
        (context->start_used != 0U)) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    /* 结构可解析不等于可生产运行，准入标志和全部证据缺一不可。 */
    if ((require_production_admission != 0U) &&
        ((contract->production_admitted == 0U) ||
         ((contract->admission_evidence & SENSOR_SAFE_ADMISSION_REQUIRED_MASK) !=
          SENSOR_SAFE_ADMISSION_REQUIRED_MASK))) {
        return SENSOR_SAFE_PROFILE_NOT_ADMITTED;
    }
    if (SensorSafeEndpoint_ProfileKeyEqual(&context->config.profile_key,
                                             &contract->key) == 0U) {
        return SENSOR_SAFE_BAD_PROFILE;
    }
    if (((contract->wire_format_version == SENSOR_SAFE_SSC1_WIRE_VERSION) !=
         (context->config.wire_format_version == SENSOR_SAFE_SSC1_WIRE_VERSION)) ||
        (contract->profile_config_crc32 != context->config.profile_config_crc32)) {
        return SENSOR_SAFE_BAD_PROFILE_CONFIG;
    }
    if (safety_param_crc32 != context->config.safety_param_crc32) {
        return SENSOR_SAFE_BAD_SAFETY_PARAM;
    }
    return SENSOR_SAFE_OK;
}

/* 原生产入口始终要求生产准入；候选入口仅供显式联调调用。 */
SensorSafeResult SensorSafeEndpoint_CheckStartReady(
    const SensorSafeEndpointContext *context,
    const SensorSafeProfileContract *contract,
    uint32_t safety_param_crc32)
{
    return SensorSafeEndpoint_CheckStartReadyMode(context, contract, safety_param_crc32, 1U);
}

#if (defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
/* 非生产候选复用同一身份、时序和状态处理，不授运动或输出资格。 */
SensorSafeResult SensorSafeEndpoint_CheckStartReadyCandidate(
    const SensorSafeEndpointContext *context,
    const SensorSafeProfileContract *contract,
    uint32_t safety_param_crc32)
{
    return SensorSafeEndpoint_CheckStartReadyMode(context, contract, safety_param_crc32, 0U);
}
#endif

/*
 * 函数用途：记录当前 HELLO 会话已经成功执行 START。
 * 调用场景：START 成功响应完整验收后由 client 调用。
 * 关键约束：每个 HELLO 会话只允许成功 START 一次。
 */
SensorSafeResult SensorSafeEndpoint_MarkStarted(
    SensorSafeEndpointContext *context)
{
    if (context == NULL) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if ((context->identified == 0U) || (context->session_id == 0U) ||
        (context->start_used != 0U)) {
        context->last_failure = SENSOR_SAFE_STATE_ERROR;
        return SENSOR_SAFE_STATE_ERROR;
    }
    context->start_used = 1U;
    context->silent_confirmed = 0U;
    context->last_failure = SENSOR_SAFE_OK;
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：撤销当前会话并把它加入近期失效会话窗口。
 * 调用场景：STOP、恢复、配置变化或任何会话级失败时调用。
 * 关键约束：撤销后必须重新 HELLO，旧会话不得恢复使用。
 */
void SensorSafeEndpoint_InvalidateSession(
    SensorSafeEndpointContext *context,
    SensorSafeResult reason)
{
    if (context == NULL) {
        return;
    }
    if (context->session_id != 0U) {
        context->invalid_sessions[context->invalid_session_head] = context->session_id;
        context->invalid_session_head = (uint8_t)(
            (context->invalid_session_head + 1U) % SENSOR_SAFE_INVALID_SESSION_HISTORY);
    }
    context->session_id = 0U;
    context->host_nonce = 0U;
    context->identified = 0U;
    context->start_used = 0U;
    context->silent_confirmed = 0U;
    context->last_failure = (reason == SENSOR_SAFE_OK) ?
                            SENSOR_SAFE_SNAPSHOT_INVALID : reason;
    SensorSafeEndpoint_Increment(&context->session_invalidate_count);
}

/*
 * 函数用途：更新端点是否已取得连续静默证据。
 * 调用场景：启动监听、STOP 后静默确认和恢复清场流程调用。
 * 关键约束：静默标志不等同于活动授权，START 仍需通过总线全部门禁。
 */
void SensorSafeEndpoint_SetSilentConfirmed(
    SensorSafeEndpointContext *context,
    uint8_t confirmed)
{
    if (context == NULL) {
        return;
    }
    context->silent_confirmed = (confirmed != 0U) ? 1U : 0U;
}
