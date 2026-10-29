/*
 * 模块职责：实现 SensorSafe 单活动端点、全总线单事务和恢复状态转换。
 * 故障约束：状态转换集中处理，所有流级或总线级失败在转换前撤销快照。
 */
#include "Core/sensor_safe_bus.h"

#include <string.h>

/*
 * 函数用途：饱和增加总线诊断计数，避免长稳运行后回绕。
 * 调用场景：状态转换、pending 拒绝、错源和超时路径内部调用。
 * 关键约束：空指针不操作，达到 UINT32_MAX 后保持饱和。
 */
static void SensorSafeBus_Increment(uint32_t *counter)
{
    if ((counter != NULL) && (*counter != UINT32_MAX)) {
        (*counter)++;
    }
}

/*
 * 函数用途：在状态失效前通知 monitor 撤销业务快照。
 * 调用场景：退出、恢复、总线故障和安全锁存路径内部调用。
 * 关键约束：回调只用于内存失效，不允许阻塞或发起新的控制事务。
 */
static SensorSafeResult SensorSafeBus_InvalidateSnapshot(
    SensorSafeBusContext *context,
    SensorSafeResult reason)
{
    if (context == NULL) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if (context->invalidate_snapshot == NULL) {
        return SENSOR_SAFE_OK;
    }
    return context->invalidate_snapshot(context->invalidate_monitor_context,
                                        reason);
}

/*
 * 函数用途：记录一次集中状态转换并保存具体失败原因。
 * 调用场景：总线状态机内部所有转换路径调用。
 * 关键约束：active_endpoint_index 只能由本文件中的状态转换代码修改。
 */
static void SensorSafeBus_SetState(SensorSafeBusContext *context,
                                     SensorSafeBusState state,
                                     SensorSafeResult reason)
{
    context->state = state;
    context->last_failure = reason;
    SensorSafeBus_Increment(&context->transition_count);
}

/*
 * 函数用途：不再触发快照回调，直接提交不可恢复的总线锁存态。
 * 调用场景：快照回调已报告本地代次耗尽，或公开锁存入口已完成快照失效后调用。
 * 关键约束：必须清除 pending、静默确认和活动端点，防止外层状态转换覆盖锁存结果。
 */
static void SensorSafeBus_EnterLockedState(
    SensorSafeBusContext *context,
    SensorSafeResult reason)
{
    (void)memset(&context->pending, 0, sizeof(context->pending));
    context->silence_pending = 0U;
    context->active_endpoint_index = SENSOR_SAFE_ENDPOINT_NONE;
    SensorSafeBus_SetState(context, SENSOR_SAFE_BUS_SAFE_LOCKED, reason);
}

/*
 * 函数用途：判断除目标外的所有已配置端点是否已有静默证据。
 * 调用场景：START 成功后提交活动端点前调用。
 * 关键约束：任何未确认静默的已配置端点都会阻止激活。
 */
static uint8_t SensorSafeBus_OtherEndpointsSilent(
    const SensorSafeBusContext *context,
    uint8_t target_index)
{
    uint8_t local_index;

    for (local_index = 0U; local_index < SENSOR_SAFE_ENDPOINT_COUNT; local_index++) {
        if ((local_index != target_index) &&
            (context->endpoints[local_index].configured != 0U) &&
            (context->endpoints[local_index].silent_confirmed == 0U)) {
            return 0U;
        }
    }
    return 1U;
}

/*
 * 函数用途：判断全部已配置端点是否都有当前恢复周期内的静默证据。
 * 调用场景：BUS_RECOVERING 完成逐端点 HELLO 清场后调用。
 * 关键约束：任何未确认槽都阻止离开总线恢复，禁止沿用故障前静默标志。
 */
static uint8_t SensorSafeBus_AllEndpointsSilent(
    const SensorSafeBusContext *context)
{
    uint8_t local_index;

    for (local_index = 0U; local_index < SENSOR_SAFE_ENDPOINT_COUNT; local_index++) {
        if ((context->endpoints[local_index].configured != 0U) &&
            (context->endpoints[local_index].silent_confirmed == 0U)) {
            return 0U;
        }
    }
    return 1U;
}

/*
 * 函数用途：检查当前状态是否允许给定控制命令实际发送。
 * 调用场景：分配全局事务序号之前调用。
 * 关键约束：RX-only 和 SAFE_LOCKED 均拒绝所有发送，START 只能来自 CONTROL_READY。
 */
static uint8_t SensorSafeBus_CommandAllowed(const SensorSafeBusContext *context,
                                              SensorSafeCommand command)
{
    if ((context->state == SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY) ||
        (context->state == SENSOR_SAFE_BUS_SAFE_LOCKED)) {
        return 0U;
    }
    if (command == SENSOR_SAFE_CMD_START_STREAM) {
        return ((context->state == SENSOR_SAFE_BUS_CONTROL_READY) ? 1U : 0U);
    }
    if (command == SENSOR_SAFE_CMD_STOP_STREAM) {
        return (((context->state == SENSOR_SAFE_BUS_EXITING_RX_ONLY) ||
                         (context->state == SENSOR_SAFE_BUS_ENDPOINT_RECOVERING) ||
                         (context->state == SENSOR_SAFE_BUS_RECOVERING)) ? 1U : 0U);
    }
    if (command == SENSOR_SAFE_CMD_HELLO) {
        return (uint8_t)(context->state != SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY);
    }
    return 0U;
}

/*
 * 函数用途：初始化固定两个端点槽、事务门禁和总线安全初态。
 * 调用场景：SensorSafe 服务启动且尚未执行任何通信时调用。
 * 关键约束：初态为 OFFLINE 且没有活动端点或待完成事务；单次服务生命周期只调用一次，
 *           不得用重新初始化恢复事务序号耗尽锁存。
 */
void SensorSafeBus_Init(SensorSafeBusContext *context)
{
    uint8_t local_index;

    if (context == NULL) {
        return;
    }
    (void)memset(context, 0, sizeof(*context));
    for (local_index = 0U; local_index < SENSOR_SAFE_ENDPOINT_COUNT; local_index++) {
        SensorSafeEndpoint_Init(&context->endpoints[local_index]);
    }
    context->state = SENSOR_SAFE_BUS_OFFLINE;
    context->active_endpoint_index = SENSOR_SAFE_ENDPOINT_NONE;
    context->last_failure = SENSOR_SAFE_SNAPSHOT_INVALID;
}

/*
 * 函数用途：绑定总线故障时立即撤销业务快照的回调。
 * 调用场景：service 完成 bus 和 monitor 初始化后调用一次。
 * 关键约束：回调不得阻塞或反向发起控制事务。
 */
void SensorSafeBus_BindInvalidator(SensorSafeBusContext *context,
                                    SensorSafeBusInvalidateFn callback,
                                    SensorSafeMonitorContext *monitor_context)
{
    if (context == NULL) {
        return;
    }
    context->invalidate_snapshot = callback;
    context->invalidate_monitor_context = monitor_context;
}

/*
 * 函数用途：配置指定固定槽并检查跨槽地址和设备身份唯一性。
 * 调用场景：通信开始前由 service 配置最多两个端点。
 * 关键约束：运行态和存在 pending 时禁止重配，重复地址或身份失败关闭。
 */
SensorSafeResult SensorSafeBus_ConfigureEndpoint(
    SensorSafeBusContext *context,
    uint8_t endpoint_index,
    const SensorSafeEndpointConfig *config)
{
    uint8_t local_index;

    if ((context == NULL) || (config == NULL) ||
        (endpoint_index >= SENSOR_SAFE_ENDPOINT_COUNT)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    /* 运行中重配会让已验收会话失去身份依据，因此只允许离线且无事务时修改。 */
    if ((context->state != SENSOR_SAFE_BUS_OFFLINE) ||
        (context->pending.active != 0U)) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    /* 地址或设备身份跨槽重复会破坏唯一来源判定，必须整体拒绝配置。 */
    for (local_index = 0U; local_index < SENSOR_SAFE_ENDPOINT_COUNT; local_index++) {
        if ((local_index != endpoint_index) &&
            (context->endpoints[local_index].configured != 0U) &&
            ((context->endpoints[local_index].config.address == config->address) ||
             (context->endpoints[local_index].config.device_id == config->device_id))) {
            return SENSOR_SAFE_IDENTITY_CONFLICT;
        }
    }
    return SensorSafeEndpoint_Configure(&context->endpoints[endpoint_index], config);
}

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
    uint16_t *transaction_seq)
{
    uint16_t next_sequence;

    if ((context == NULL) || (transaction_seq == NULL) ||
        (endpoint_index >= SENSOR_SAFE_ENDPOINT_COUNT) ||
        (context->endpoints[endpoint_index].configured == 0U) ||
        (timeout_ms == 0U) ||
        (now_ms > (UINT64_MAX - (uint64_t)timeout_ms))) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    /* 全总线只允许一个未完成控制事务，防止响应绑定出现歧义。 */
    if (context->pending.active != 0U) {
        SensorSafeBus_Increment(&context->pending_reject_count);
        return SENSOR_SAFE_BUSY;
    }
    if (SensorSafeBus_CommandAllowed(context, command) == 0U) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    /* HELLO 使用待提交 nonce，后续命令使用完整会话，两种身份形态不可混用。 */
    if (((command == SENSOR_SAFE_CMD_HELLO) &&
         ((session_id != 0U) || (host_nonce == 0U))) ||
        ((command != SENSOR_SAFE_CMD_HELLO) &&
         ((session_id == 0U) || (host_nonce != 0U)))) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }

    /* 全 1 序号是终止保留值；耗尽时先锁存并撤销快照，绝不回绕或建立 pending。 */
    if (context->last_transaction_seq >=
        SENSOR_SAFE_TRANSACTION_SEQ_MAX_NORMAL) {
        return SensorSafeBus_Lock(context,
                                  SENSOR_SAFE_BAD_TRANSACTION_SEQ);
    }
    next_sequence = (uint16_t)(context->last_transaction_seq + 1U);
    context->last_transaction_seq = next_sequence;
    context->pending.session_id = session_id;
    context->pending.request_start_ms = now_ms;
    context->pending.deadline_ms = now_ms + (uint64_t)timeout_ms;
    context->pending.host_nonce = host_nonce;
    context->pending.transaction_seq = next_sequence;
    context->pending.endpoint_index = endpoint_index;
    context->pending.command = (uint8_t)command;
    context->pending.active = 1U;
    *transaction_seq = next_sequence;
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：核对控制响应是否精确匹配当前唯一 pending 事务。
 * 调用场景：client 完成控制帧线格式和 CRC 解码后调用。
 * 关键约束：HELLO 会话核对高 32 位 host_nonce，其它命令核对完整 64 位会话。
 */
SensorSafeResult SensorSafeBus_ValidateResponse(
    SensorSafeBusContext *context,
    uint8_t endpoint_index,
    const SensorSafeControlFrame *response)
{
    const SensorSafeEndpointContext *endpoint;

    if ((context == NULL) || (response == NULL) ||
        (endpoint_index >= SENSOR_SAFE_ENDPOINT_COUNT)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    /* 没有唯一 pending 时任何响应都无法证明归属，禁止作为迟到成功采用。 */
    if (context->pending.active == 0U) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    endpoint = &context->endpoints[endpoint_index];
    /* 响应必须同时匹配端点、方向、地址、命令和事务号，避免错源或重放更新状态。 */
    if ((context->pending.endpoint_index != endpoint_index) ||
        (response->fields.frame_type != SENSOR_SAFE_CTRL_RSP_FRAME_TYPE) ||
        (response->fields.src_id != endpoint->config.address) ||
        (response->fields.dst_id != SENSOR_SAFE_CPU2_ADDRESS)) {
        return SENSOR_SAFE_WRONG_SOURCE;
    }
    if ((response->fields.command != context->pending.command) ||
        (response->fields.transaction_seq != context->pending.transaction_seq)) {
        return SENSOR_SAFE_BAD_TRANSACTION_SEQ;
    }
    /* 错误响应不会授权流，但仍须按命令阶段精确绑定当前会话。 */
    if (response->fields.result_code != (uint8_t)SENSOR_SAFE_WIRE_OK) {
        if (context->pending.command == (uint8_t)SENSOR_SAFE_CMD_HELLO) {
            return (response->fields.session_id == 0U) ?
                   SENSOR_SAFE_OK : SENSOR_SAFE_BAD_SESSION;
        }
        return (response->fields.session_id == context->pending.session_id) ?
               SENSOR_SAFE_OK : SENSOR_SAFE_BAD_SESSION;
    }
    if (context->pending.command == (uint8_t)SENSOR_SAFE_CMD_HELLO) {
        if (((uint32_t)(response->fields.session_id >> 32U) !=
             context->pending.host_nonce) ||
            ((uint32_t)response->fields.session_id == 0U)) {
            return SENSOR_SAFE_BAD_SESSION;
        }
    } else if (response->fields.session_id != context->pending.session_id) {
        return SENSOR_SAFE_BAD_SESSION;
    } else { /* No action. */ }
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：结束已经完整验收或明确错误响应的控制事务。
 * 调用场景：client 处理完响应载荷且状态结果明确时调用。
 * 关键约束：只清除 pending，不自行激活端点或恢复快照。
 */
void SensorSafeBus_EndTransaction(SensorSafeBusContext *context)
{
    if (context == NULL) {
        return;
    }
    (void)memset(&context->pending, 0, sizeof(context->pending));
}

/*
 * 函数用途：结束结果不确定的控制事务并进入命令对应的恢复态。
 * 调用场景：发送错误、超时、截断、坏 CRC 或模糊响应时调用。
 * 关键约束：START 模糊进入端点恢复，STOP 模糊进入总线恢复，快照先于状态转换撤销。
 */
SensorSafeResult SensorSafeBus_AbortTransaction(
    SensorSafeBusContext *context,
    SensorSafeResult reason)
{
    uint8_t command;
    SensorSafeResult invalidation_result;

    if (context == NULL) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if (context->state == SENSOR_SAFE_BUS_SAFE_LOCKED) {
        return (context->last_failure == SENSOR_SAFE_OK) ?
               SENSOR_SAFE_STATE_ERROR : context->last_failure;
    }
    /* 即使 pending 已丢失也先撤销快照，防止不确定结果沿用旧数据。 */
    invalidation_result = SensorSafeBus_InvalidateSnapshot(context, reason);
    if (invalidation_result != SENSOR_SAFE_OK) {
        SensorSafeBus_EnterLockedState(context, invalidation_result);
        return invalidation_result;
    }
    if (context->pending.active == 0U) {
        context->last_failure = reason;
        return reason;
    }
    command = context->pending.command;
    (void)memset(&context->pending, 0, sizeof(context->pending));
    context->silence_pending = 0U;
    /* STOP 结果不确定会影响整条总线静默，其他命令只恢复目标端点。 */
    if (command == (uint8_t)SENSOR_SAFE_CMD_STOP_STREAM) {
        SensorSafeBus_SetState(context, SENSOR_SAFE_BUS_RECOVERING, reason);
    } else {
        SensorSafeBus_SetState(context, SENSOR_SAFE_BUS_ENDPOINT_RECOVERING, reason);
    }
    return reason;
}

/*
 * 函数用途：在 HELLO 身份和会话验收后进入可控事务状态。
 * 调用场景：初始清场或恢复清场已取得所需静默证据后调用。
 * 关键约束：不得在有活动端点、pending 或 SAFE_LOCKED 时转换。
 */
SensorSafeResult SensorSafeBus_SetControlReady(
    SensorSafeBusContext *context)
{
    if (context == NULL) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if ((context->state != SENSOR_SAFE_BUS_OFFLINE) ||
        (context->pending.active != 0U) ||
        (context->active_endpoint_index != SENSOR_SAFE_ENDPOINT_NONE) ||
        (SensorSafeBus_AllEndpointsSilent(context) == 0U)) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    SensorSafeBus_SetState(context, SENSOR_SAFE_BUS_CONTROL_READY,
                             SENSOR_SAFE_OK);
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：集中提交一次 HELLO 安全停止结果并按恢复证据决定是否进入 CONTROL_READY。
 * 调用场景：端点 HELLO 身份、目录和新会话全部验收且 pending 已结束后调用。
 * 关键约束：只有 bus 修改活动索引；BUS_RECOVERING 必须重新确认所有已配置端点静默。
 */
SensorSafeResult SensorSafeBus_CompleteHello(
    SensorSafeBusContext *context,
    uint8_t endpoint_index)
{
    SensorSafeBusState previous_state;

    if ((context == NULL) || (endpoint_index >= SENSOR_SAFE_ENDPOINT_COUNT)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if ((context->pending.active != 0U) ||
        (context->endpoints[endpoint_index].identified == 0U) ||
        (context->endpoints[endpoint_index].silent_confirmed == 0U) ||
        (context->state == SENSOR_SAFE_BUS_SAFE_LOCKED) ||
        (context->state == SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY)) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    previous_state = context->state;
    if (context->active_endpoint_index == endpoint_index) {
        context->active_endpoint_index = SENSOR_SAFE_ENDPOINT_NONE;
    }
    /* 总线恢复只有在无活动端点且所有已配置端点静默后才可重新开放控制。 */
    if (previous_state == SENSOR_SAFE_BUS_RECOVERING) {
        if ((context->active_endpoint_index == SENSOR_SAFE_ENDPOINT_NONE) &&
            (SensorSafeBus_AllEndpointsSilent(context) != 0U)) {
            SensorSafeBus_SetState(context, SENSOR_SAFE_BUS_CONTROL_READY,
                                     SENSOR_SAFE_OK);
        }
        return SENSOR_SAFE_OK;
    }
    if ((previous_state == SENSOR_SAFE_BUS_ENDPOINT_RECOVERING) ||
        (previous_state == SENSOR_SAFE_BUS_EXITING_RX_ONLY)) {
        if ((context->active_endpoint_index != SENSOR_SAFE_ENDPOINT_NONE) ||
            (SensorSafeBus_AllEndpointsSilent(context) == 0U)) {
            return SENSOR_SAFE_OK;
        }
    }
    SensorSafeBus_SetState(context, SENSOR_SAFE_BUS_CONTROL_READY,
                             SENSOR_SAFE_OK);
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：把唯一端点设为活动并切换到 RX-only 状态。
 * 调用场景：START 成功响应、Profile 和摘要全部验收后调用。
 * 关键约束：只允许从 CONTROL_READY 转换且其它端点已确认静默。
 */
SensorSafeResult SensorSafeBus_ActivateEndpoint(
    SensorSafeBusContext *context,
    uint8_t endpoint_index)
{
    SensorSafeResult result;

    if ((context == NULL) || (endpoint_index >= SENSOR_SAFE_ENDPOINT_COUNT)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if ((context->state != SENSOR_SAFE_BUS_CONTROL_READY) ||
        (context->pending.active != 0U) ||
        (context->active_endpoint_index != SENSOR_SAFE_ENDPOINT_NONE) ||
        (SensorSafeBus_OtherEndpointsSilent(context, endpoint_index) == 0U)) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    result = SensorSafeEndpoint_MarkStarted(&context->endpoints[endpoint_index]);
    if (result != SENSOR_SAFE_OK) {
        return result;
    }
    context->active_endpoint_index = endpoint_index;
    SensorSafeBus_SetState(context, SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY,
                             SENSOR_SAFE_OK);
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：正常请求退出 RX-only，并在转换前撤销快照。
 * 调用场景：切换端点或业务停止当前安全流时调用。
 * 关键约束：只允许当前活动态进入 EXITING，活动索引保留到静默确认完成。
 */
SensorSafeResult SensorSafeBus_RequestExit(SensorSafeBusContext *context)
{
    SensorSafeResult invalidation_result;

    if (context == NULL) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if ((context->state != SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY) ||
        (context->active_endpoint_index >= SENSOR_SAFE_ENDPOINT_COUNT)) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    invalidation_result = SensorSafeBus_InvalidateSnapshot(
        context, SENSOR_SAFE_SNAPSHOT_INVALID);
    if (invalidation_result != SENSOR_SAFE_OK) {
        SensorSafeBus_EnterLockedState(context, invalidation_result);
        return invalidation_result;
    }
    SensorSafeBus_SetState(context, SENSOR_SAFE_BUS_EXITING_RX_ONLY,
                             SENSOR_SAFE_OK);
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：在 STOP 成功响应后启动连续静默确认截止时间。
 * 调用场景：client 完整验收 STOP 响应后调用。
 * 关键约束：静默期间任何活动源帧都会转入总线恢复，不能提前启动其它端点。
 */
SensorSafeResult SensorSafeBus_BeginSilenceConfirmation(
    SensorSafeBusContext *context,
    uint64_t now_ms,
    uint32_t silence_confirm_ms)
{
    if ((context == NULL) || (silence_confirm_ms == 0U) ||
        (now_ms > (UINT64_MAX - (uint64_t)silence_confirm_ms))) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if ((context->state != SENSOR_SAFE_BUS_EXITING_RX_ONLY) ||
        (context->active_endpoint_index >= SENSOR_SAFE_ENDPOINT_COUNT) ||
        (context->pending.active != 0U)) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    SensorSafeEndpoint_InvalidateSession(
        &context->endpoints[context->active_endpoint_index],
        SENSOR_SAFE_SNAPSHOT_INVALID);
    context->silence_deadline_ms = now_ms + (uint64_t)silence_confirm_ms;
    context->silence_pending = 1U;
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：记录接收活动并检测静默确认或非活动端点发送违规。
 * 调用场景：接收器识别到一个有来源地址的 SensorSafe 候选帧时调用。
 * 关键约束：非活动端点在 RX-only 发送属于总线级故障并立即撤销快照。
 */
SensorSafeResult SensorSafeBus_NoteSourceActivity(
    SensorSafeBusContext *context,
    uint8_t source_address)
{
    uint8_t active_address;

    if (context == NULL) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if (context->active_endpoint_index >= SENSOR_SAFE_ENDPOINT_COUNT) {
        return SENSOR_SAFE_OK;
    }
    active_address = context->endpoints[context->active_endpoint_index].config.address;
    /* 静默确认期的任何活动或 RX-only 下的错源发送都破坏总线互斥假设。 */
    if ((context->silence_pending != 0U) ||
        ((context->state == SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY) &&
         (source_address != active_address))) {
        SensorSafeBus_Increment(&context->wrong_source_count);
        return SensorSafeBus_InvalidateBus(context,
                                           SENSOR_SAFE_WRONG_SOURCE);
    }
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：使当前活动流失败并进入端点恢复。
 * 调用场景：序号、会话、摘要、时序、年龄或端点数据门禁失败时调用。
 * 关键约束：总是先撤销快照，故障前缓存不得继续读取。
 */
SensorSafeResult SensorSafeBus_InvalidateStream(
    SensorSafeBusContext *context,
    SensorSafeResult reason)
{
    SensorSafeResult invalidation_result;

    if (context == NULL) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if (context->state == SENSOR_SAFE_BUS_SAFE_LOCKED) {
        return (context->last_failure == SENSOR_SAFE_OK) ?
               SENSOR_SAFE_STATE_ERROR : context->last_failure;
    }
    invalidation_result = SensorSafeBus_InvalidateSnapshot(context, reason);
    if (invalidation_result != SENSOR_SAFE_OK) {
        SensorSafeBus_EnterLockedState(context, invalidation_result);
        return invalidation_result;
    }
    (void)memset(&context->pending, 0, sizeof(context->pending));
    context->silence_pending = 0U;
    SensorSafeBus_SetState(context, SENSOR_SAFE_BUS_ENDPOINT_RECOVERING,
                             reason);
    return reason;
}

/*
 * 函数用途：使整条总线失败并禁止启动任何端点。
 * 调用场景：错源、碰撞、占线、静默失败或互斥不变量破坏时调用。
 * 关键约束：总是先撤销快照并清除 pending，不能降级为单端点继续运行。
 */
SensorSafeResult SensorSafeBus_InvalidateBus(
    SensorSafeBusContext *context,
    SensorSafeResult reason)
{
    uint8_t local_index;
    SensorSafeResult invalidation_result;

    if (context == NULL) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if (context->state == SENSOR_SAFE_BUS_SAFE_LOCKED) {
        return (context->last_failure == SENSOR_SAFE_OK) ?
               SENSOR_SAFE_STATE_ERROR : context->last_failure;
    }
    invalidation_result = SensorSafeBus_InvalidateSnapshot(context, reason);
    if (invalidation_result != SENSOR_SAFE_OK) {
        SensorSafeBus_EnterLockedState(context, invalidation_result);
        return invalidation_result;
    }
    (void)memset(&context->pending, 0, sizeof(context->pending));
    context->silence_pending = 0U;
    /* 总线级故障使全部旧静默证据失去可信度，恢复前必须逐端点重新确认。 */
    for (local_index = 0U; local_index < SENSOR_SAFE_ENDPOINT_COUNT; local_index++) {
        if (context->endpoints[local_index].configured != 0U) {
            SensorSafeEndpoint_SetSilentConfirmed(&context->endpoints[local_index], 0U);
        }
    }
    SensorSafeBus_SetState(context, SENSOR_SAFE_BUS_RECOVERING, reason);
    return reason;
}

/*
 * 函数用途：进入需要上层明确批准才能退出的安全锁存态。
 * 调用场景：无法隔离发送、实现错误或整机 SRS 指定锁存条件时调用。
 * 关键约束：锁存会撤销快照和 pending，后续 Tick 不自动恢复。
 */
SensorSafeResult SensorSafeBus_Lock(SensorSafeBusContext *context,
                                      SensorSafeResult reason)
{
    SensorSafeResult invalidation_result;
    SensorSafeResult effective_reason;

    if (context == NULL) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if (context->state == SENSOR_SAFE_BUS_SAFE_LOCKED) {
        return (context->last_failure == SENSOR_SAFE_OK) ?
               SENSOR_SAFE_STATE_ERROR : context->last_failure;
    }
    invalidation_result = SensorSafeBus_InvalidateSnapshot(context, reason);
    effective_reason = (invalidation_result == SENSOR_SAFE_OK) ?
                       reason : invalidation_result;
    SensorSafeBus_EnterLockedState(context, effective_reason);
    return effective_reason;
}

/*
 * 函数用途：执行独立于收帧事件的事务和静默截止时间检查。
 * 调用场景：主循环或安全定时任务以本地单调 64 位毫秒时钟周期调用。
 * 关键约束：到期即失败关闭，不等待下一帧触发。
 */
SensorSafeResult SensorSafeBus_Tick(SensorSafeBusContext *context,
                                        uint64_t now_ms)
{
    if (context == NULL) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    /* 控制事务到期即转恢复，不等待迟到响应触发状态变化。 */
    if ((context->pending.active != 0U) &&
        (now_ms >= context->pending.deadline_ms)) {
        SensorSafeBus_Increment(&context->timeout_count);
        return SensorSafeBus_AbortTransaction(context,
                                              SENSOR_SAFE_TIMEOUT);
    }
    /* 静默截止后才确认退出；活动索引异常说明内部不变量破坏，必须锁存。 */
    if ((context->silence_pending != 0U) &&
        (now_ms >= context->silence_deadline_ms)) {
        if (context->active_endpoint_index >= SENSOR_SAFE_ENDPOINT_COUNT) {
            return SensorSafeBus_Lock(context,
                                      SENSOR_SAFE_STATE_ERROR);
        }
        context->silence_pending = 0U;
        SensorSafeEndpoint_SetSilentConfirmed(
            &context->endpoints[context->active_endpoint_index], 1U);
        context->active_endpoint_index = SENSOR_SAFE_ENDPOINT_NONE;
        SensorSafeBus_SetState(context, SENSOR_SAFE_BUS_OFFLINE,
                                 SENSOR_SAFE_OK);
    }
    return SENSOR_SAFE_OK;
}
