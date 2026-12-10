/* 故障聚合保留全部未结义务；不释放活动、不恢复普通模式、不重起期限。 */
#include "app_interface_trip_port.h"
#include "app_interface_thread_context.h"
#include <string.h>
#include <stdio.h>
#include "main.h"
#include "Protocols/SensorSafe/Platform/sensor_safe_uart6.h"



/* 只记录各子动作真实结果，失败不冒充总完成。 */
static void TripPort_Record(AppInterfaceTripPortContext *context,
    AppInterfaceTripStage stage, AppInterfaceEngineeringPortResult result)
{
    if ((result != APP_INTERFACE_ENGINEERING_PORT_OK) &&
        (result != APP_INTERFACE_ENGINEERING_PORT_PENDING) &&
        (context->first_error_stage == APP_INTERFACE_TRIP_STAGE_NONE)) {
        context->first_error_stage = stage;
        context->first_error = result;
        /* printf("界位故障收容子阶段失败：后续停流/输出保护尚需推进，此处不打印；原first_error等字段保留供终态或查询\r\n"); */
    }
}

/* 每个硬件调用前后均重新读取真实资格、同票原窗口和同一单调时钟。 */
static AppInterfaceEngineeringPortResult TripPort_Enter(
    AppInterfaceTripPortContext *context, const AppInterfaceEngineeringActivity *activity,
    uint64_t *now_ms)
{
    uint64_t issued = 0U;
    uint64_t deadline = 0U;
    AppInterfaceEngineeringPortResult result;
    if ((context == NULL) || (context->initialized != 1U) ||
        (context->action_present != 1U) || (activity == NULL) ||
        (now_ms == NULL) || (AppInterfaceContext_IsThread() == 0U) ||
        !AppInterfaceEngineering_SameActivity(activity, &context->activity)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    result = context->config.CheckActivity(context->config.activity_context, activity);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
        TripPort_Record(context, APP_INTERFACE_TRIP_STAGE_ACTIVITY, result);
        return result;
    }
    if ((AppInterfaceEngineering_ReadActionWindow(activity, &context->action,
            &issued, &deadline) != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (issued != context->issued_at_ms) || (deadline != context->deadline_ms) ||
        (context->config.clock_fn(context->config.clock_context, now_ms) != 1U) ||
        (*now_ms == UINT64_MAX) || (*now_ms < context->last_now_ms) ||
        (*now_ms < issued) || (*now_ms >= deadline)) {
        TripPort_Record(context, APP_INTERFACE_TRIP_STAGE_WINDOW,
            APP_INTERFACE_ENGINEERING_PORT_FAILED);
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    context->last_now_ms = *now_ms;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 只失效快照，保留contract/session和真实STOP所需transport；绝不Service_Lock。 */
static uint8_t TripPort_InvalidateMonitor(AppInterfaceTripPortContext *context)
{
    SensorSafeServiceContext *service = context->config.sensor_port->service;
    if ((service == NULL) || (service->initialized != 1U)) { return 0U; }
    if ((service->monitor.valid != 0U) || (service->monitor.armed != 0U)) {
        (void)SensorSafeMonitor_Invalidate(&service->monitor, SENSOR_SAFE_SNAPSHOT_INVALID);
    }
    return (uint8_t)((service->monitor.valid == 0U) && (service->monitor.armed == 0U));
}

/* 读取总线owner的当前静默事实；本地关RX、空索引或旧STOP返回值均不充分。 */
static uint8_t TripPort_SensorQuiet(const SensorSafeServiceContext *service)
{
    size_t index;
    uint8_t configured = 0U;
    /* 复用原STOP结束态；OFFLINE只在有配置且全部端点实际静默时才算清理完成。 */
    if ((service->initialized != 1U) ||
        ((service->bus.state != SENSOR_SAFE_BUS_CONTROL_READY) && (service->bus.state != SENSOR_SAFE_BUS_OFFLINE)) ||
        (service->bus.active_endpoint_index != SENSOR_SAFE_ENDPOINT_NONE) ||
        (service->bus.pending.active != 0U) || (service->bus.silence_pending != 0U) ||
        (service->monitor.valid != 0U) || (service->monitor.armed != 0U)) { return 0U; }
    for (index = 0U; index < SENSOR_SAFE_ENDPOINT_COUNT; ++index) {
        if (service->bus.endpoints[index].configured != 0U) {
            configured = 1U;
            if (service->bus.endpoints[index].silent_confirmed != 1U) { return 0U; }
        }
    }
    return configured;
}

/* BUSY保护期只等待；实际STOP一旦尝试，无论成败本窗口都不再次发送。 */
static AppInterfaceEngineeringPortResult TripPort_ProgressSensor(
    AppInterfaceTripPortContext *context, const AppInterfaceEngineeringActivity *activity)
{
    AppInterfaceSensorPortContext *sensor = context->config.sensor_port;
    SensorSafeServiceContext *service = sensor->service;
    SensorSafeTransportOps ops = {0};
    uint64_t now_ms = 0U;
    uint64_t remaining;
    uint32_t tx_budget = 0U;
    uint32_t timeout;
    AppInterfaceEngineeringPortResult result = TripPort_Enter(context, activity, &now_ms);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    if (TripPort_SensorQuiet(service) != 0U) { return APP_INTERFACE_ENGINEERING_PORT_OK; }
    if (context->sensor_failed != 0U) { return APP_INTERFACE_ENGINEERING_PORT_FAILED; }
    if ((service->bus.pending.active != 0U) || (service->bus.silence_pending != 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_PENDING;
    }
    if (context->sensor_attempted != 0U) {
        /* STOP受理不等于停流成功；事务/静默已结束却未静默时，保留总线的CRC、超时等真实异步原因。 */
        context->last_sensor_result = service->bus.last_failure;
        if (context->last_sensor_result == SENSOR_SAFE_OK) {
            context->last_sensor_result = SENSOR_SAFE_STATE_ERROR;
        }
        context->sensor_failed = 1U;
        if (context->first_sensor_error == SENSOR_SAFE_OK) {
            context->first_sensor_error = context->last_sensor_result;
        }
        /* 本窗口仍不重发STOP、不清待决事务，也不借失败自动开始另一轮会话。 */
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    if ((service->bus.state == SENSOR_SAFE_BUS_ENDPOINT_RECOVERING) ||
        (service->bus.state == SENSOR_SAFE_BUS_RECOVERING) ||
        (service->bus.state == SENSOR_SAFE_BUS_CONTROL_READY) ||
        (service->bus.state == SENSOR_SAFE_BUS_OFFLINE)) {
        /* 协议故障已撤运行态，STOP不能用于该状态；沿原owner的HELLO静默清理，不伪造总线状态。 */
        result = AppInterfaceSensorPort_PollRecoverySilence(sensor, activity);
        context->last_sensor_result = sensor->recovery.last_result;
        if (result == APP_INTERFACE_ENGINEERING_PORT_FAILED) {
            context->sensor_failed = 1U;
            if (context->first_sensor_error == SENSOR_SAFE_OK) {
                context->first_sensor_error = context->last_sensor_result;
            }
        }
        if (TripPort_Enter(context, activity, &now_ms) != APP_INTERFACE_ENGINEERING_PORT_OK) {
            return APP_INTERFACE_ENGINEERING_PORT_FAILED;
        }
        return result;
    }
    if ((service->bus.state != SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY) ||
        (service->monitor.contract == NULL) ||
        (service->bus.active_endpoint_index >= SENSOR_SAFE_ENDPOINT_COUNT)) {
        /* HELLO/START不确定或已锁总线，必须由原恢复owner提供事实，不能伪造STOP。 */
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if (now_ms < service->last_frame_attempt_complete_ms) {
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    remaining = context->deadline_ms - now_ms;
    if ((remaining <= sensor->contract.maximum_tx_budget_ms) ||
        (SensorSafeUart6_IsActive() != 1U) ||
        (SensorSafeUart6_GetTxBudget(&tx_budget) != SENSOR_SAFE_OK) ||
        (tx_budget != sensor->contract.maximum_tx_budget_ms) ||
        (SensorSafeUart6_GetOps(&ops) != SENSOR_SAFE_OK) ||
        (ops.send != service->transport.ops.send) ||
        (ops.receive != service->transport.ops.receive) ||
        (ops.platform_context != service->transport.ops.platform_context)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    timeout = (remaining < sensor->contract.control_timeout_ms) ?
        (uint32_t)remaining : sensor->contract.control_timeout_ms;
    result = TripPort_Enter(context, activity, &now_ms);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    /* 在最终复核的真实时间重新截短，不沿用前一次读时的剩余预算。 */
    remaining = context->deadline_ms - now_ms;
    if (remaining <= sensor->contract.maximum_tx_budget_ms) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if (remaining < timeout) { timeout = (uint32_t)remaining; }
    context->last_sensor_result = SensorSafeUart6_CheckControlIdle(
        service->last_frame_attempt_complete_ms, now_ms);
    if (context->last_sensor_result == SENSOR_SAFE_BUSY) { return APP_INTERFACE_ENGINEERING_PORT_PENDING; }
    if (context->last_sensor_result != SENSOR_SAFE_OK) {
        context->sensor_failed = 1U;
        if (context->first_sensor_error == SENSOR_SAFE_OK) {
            context->first_sensor_error = context->last_sensor_result;
        }
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    context->sensor_attempted = 1U;
    context->last_sensor_result = SensorSafeService_Stop(service, now_ms, timeout);
    if (context->last_sensor_result != SENSOR_SAFE_OK) {
        context->sensor_failed = 1U;
        if (context->first_sensor_error == SENSOR_SAFE_OK) {
            context->first_sensor_error = context->last_sensor_result;
        }
    }
    result = TripPort_Enter(context, activity, &now_ms);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    return (context->sensor_failed != 0U) ? APP_INTERFACE_ENGINEERING_PORT_FAILED :
        APP_INTERFACE_ENGINEERING_PORT_PENDING;
}

/* 两轮真实零速观察必须均晚于本次提交，间隔来自已绑定机械合同。 */
static AppInterfaceEngineeringPortResult TripPort_ObserveMotor(
    AppInterfaceTripPortContext *context, const AppInterfaceEngineeringActivity *activity)
{
    MotorCtrlMotionObservation observed = {0};
    const AppInterfaceMotionContract *contract = &context->config.motion_port->contract;
    uint64_t before_ms = 0U;
    uint64_t now_ms = 0U;
    AppInterfaceEngineeringPortResult result = TripPort_Enter(context, activity, &before_ms);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    if (context->motor_submitted != 1U) { return APP_INTERFACE_ENGINEERING_PORT_NOT_READY; }
    context->last_motor_error = MotorCtrl_ReadMotionObservation(
        context->config.clock_fn, context->config.clock_context, &observed);
    result = TripPort_Enter(context, activity, &now_ms);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    if (context->last_motor_error != 0U) {
        if (context->first_motor_error == 0U) { context->first_motor_error = context->last_motor_error; }
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    if ((observed.read_started_at_ms < before_ms) ||
        (observed.read_completed_at_ms < observed.read_started_at_ms) ||
        (observed.read_completed_at_ms > now_ms) ||
        ((observed.read_completed_at_ms - observed.read_started_at_ms) >
            contract->max_observation_span_ms) ||
        (observed.rampstat_raw == UINT32_MAX) || (observed.gstat_raw == UINT32_MAX) ||
        (observed.drv_status_raw == UINT32_MAX) ||
        ((observed.gstat_raw & contract->gstat_reject_mask) != 0U) ||
        ((observed.drv_status_raw & contract->drv_status_reject_mask) != 0U)) {
        context->first_stop_observed = 0U;
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    context->last_motion = observed;
    if ((observed.vactual_raw != 0U) || (observed.raw_velocity != 0) ||
        (observed.vzero != 1U)) {
        context->first_stop_observed = 0U;
        return APP_INTERFACE_ENGINEERING_PORT_PENDING;
    }
    if ((observed.read_started_at_ms <= context->stop_applied_at_ms) ||
        (observed.read_completed_at_ms <= context->previous_observation_completed_at_ms)) {
        return APP_INTERFACE_ENGINEERING_PORT_PENDING;
    }
    context->previous_observation_completed_at_ms = observed.read_completed_at_ms;
    if (context->first_stop_observed == 0U) {
        context->first_stop_observed = 1U;
        context->first_stop_observed_at_ms = observed.read_completed_at_ms;
        return APP_INTERFACE_ENGINEERING_PORT_PENDING;
    }
    return ((observed.read_started_at_ms > context->first_stop_observed_at_ms) &&
        ((observed.read_started_at_ms - context->first_stop_observed_at_ms) >=
            contract->stop_confirm_interval_ms)) ? APP_INTERFACE_ENGINEERING_PORT_OK :
        APP_INTERFACE_ENGINEERING_PORT_PENDING;
}

/* 一次性绑定真实停机/停流/输出端口，不执行动作。 */
AppInterfaceEngineeringPortResult AppInterfaceTripPort_Prepare(
    AppInterfaceTripPortContext *context, const AppInterfaceTripPortConfig *config)
{
    if ((context == NULL) || (config == NULL) || (context->initialized != 0U) ||
        (config->motion_port == NULL) || (config->motion_port->initialized != 1U) ||
        (config->sensor_port == NULL) || (config->sensor_port->initialized != 1U) ||
        (config->sensor_port->service == NULL) || (config->input_port == NULL) ||
        (config->CheckActivity == NULL) || (config->clock_fn == NULL) ||
        (config->motion_port->check_activity != config->CheckActivity) ||
        (config->motion_port->activity_context != config->activity_context) ||
        (config->sensor_port->CheckActivity != config->CheckActivity) ||
        (config->sensor_port->activity_context != config->activity_context) ||
        (config->clock_fn != config->motion_port->clock) ||
        (config->clock_context != config->motion_port->clock_context) ||
        (config->clock_fn != config->sensor_port->clock_fn) ||
        (config->clock_context != config->sensor_port->clock_context) ||
        (config->motion_port->contract.stop_confirm_interval_ms == 0U) ||
        (config->motion_port->contract.max_observation_span_ms == 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    (void)memset(context, 0, sizeof(*context));
    context->config = *config;
    context->initialized = 1U;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 原TRIP窗口下提交各收容动作，不能重新授测量。 */
AppInterfaceEngineeringPortResult AppInterfaceTripPort_Begin(
    void *port_context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, const SafetyRuntimeTickObservation *observation)
{
    AppInterfaceTripPortContext *context = port_context;
    AppInterfaceTripPortConfig config;
    AppInterfaceEngineeringPortResult result;
    uint64_t issued = 0U;
    uint64_t deadline = 0U;
    uint64_t now_ms = 0U;
    uint32_t saved_motor_error;
    SensorSafeResult saved_sensor_error;
    AppInterfaceEngineeringPortResult saved_error;
    AppInterfaceTripStage saved_stage;
    if ((context == NULL) || (context->initialized != 1U) ||
        (activity == NULL) || (activity->owner == NULL) || (activity->ticket == 0U) ||
        (activity->generation == 0U) || (action == NULL) || (observation == NULL) ||
        (action->type != SAFETY_RUNTIME_ACTION_TRIP) || (action->action_id != UINT32_MAX) ||
        (AppInterfaceContext_IsThread() == 0U)) { return APP_INTERFACE_ENGINEERING_PORT_NOT_READY; }
    if ((context->config.CheckActivity(context->config.activity_context, activity) !=
            APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (AppInterfaceEngineering_ReadActionWindow(activity, action, &issued, &deadline) !=
            APP_INTERFACE_ENGINEERING_PORT_OK) || (deadline <= issued)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if (context->action_present != 0U) {
        if (!AppInterfaceEngineering_SameActivity(activity, &context->activity) ||
            !AppInterfaceEngineering_SameAction(action, &context->action)) {
            return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
        }
        if ((issued == context->issued_at_ms) && (deadline == context->deadline_ms)) {
            return TripPort_Enter(context, activity, &now_ms);
        }
        if ((issued <= context->issued_at_ms) || (deadline <= context->deadline_ms)) {
            return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
        }
    }
    config = context->config;
    saved_motor_error = context->first_motor_error;
    saved_sensor_error = context->first_sensor_error;
    saved_error = context->first_error;
    saved_stage = context->first_error_stage;
    (void)memset(context, 0, sizeof(*context));
    context->config = config;
    context->first_motor_error = saved_motor_error;
    context->first_sensor_error = saved_sensor_error;
    context->first_error = saved_error;
    context->first_error_stage = saved_stage;
    context->initialized = 1U;
    context->activity = *activity;
    context->action = *action;
    context->issued_at_ms = issued;
    context->deadline_ms = deadline;
    context->last_now_ms = issued;
    context->action_present = 1U;
    /* RAM失效不依赖硬件资格，失败也继续其它已具备资格的安全义务。 */
    context->config.input_port->invalidated = 1U;
    context->invalidate_input_result = AppInterfaceInputPort_Invalidate(
        context->config.input_port, activity);
    context->invalidate_output_io = AppInterfaceOutputPort_InvalidateResult(
        context->config.output_context, activity);
    (void)TripPort_InvalidateMonitor(context);
    TripPort_Record(context, APP_INTERFACE_TRIP_STAGE_INVALIDATE,
        context->invalidate_input_result);
    result = TripPort_Enter(context, activity, &now_ms);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    context->motor_attempted = 1U;
    context->last_motor_error = MotorCtrl_RequestStopNoWait();
    if (context->last_motor_error == 0U) { context->motor_submitted = 1U; }
    else {
        if (context->first_motor_error == 0U) { context->first_motor_error = context->last_motor_error; }
        TripPort_Record(context, APP_INTERFACE_TRIP_STAGE_MOTOR_SUBMIT,
            APP_INTERFACE_ENGINEERING_PORT_FAILED);
    }
    result = TripPort_Enter(context, activity, &now_ms);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    if (context->motor_submitted != 0U) { context->stop_applied_at_ms = now_ms; }
    result = TripPort_ProgressSensor(context, activity);
    TripPort_Record(context, APP_INTERFACE_TRIP_STAGE_SENSOR_STOP, result);
    result = TripPort_Enter(context, activity, &now_ms);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    context->output_attempted = 1U;
    context->output_begin_result = AppInterfaceOutputPort_TripBeginWithWindow(
        context->config.output_context, activity, action, observation, issued, deadline);
    TripPort_Record(context, APP_INTERFACE_TRIP_STAGE_OUTPUT, context->output_begin_result);
    if (context->output_begin_result == APP_INTERFACE_ENGINEERING_PORT_OK) {
        /* 输出Begin的真实RevokeResult成功是该入口接受的前置条件。 */
        context->invalidate_output_io.result = APP_INTERFACE_ENGINEERING_PORT_OK;
        context->invalidate_output_io.raw_error = 0U;
    }
    return TripPort_Enter(context, activity, &now_ms);
}

/* 应用线程汇合各实际确认，未知或失败继续锁存。 */
AppInterfaceEngineeringPortResult AppInterfaceTripPort_PollAction(
    void *port_context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, uint64_t poll_now_ms, SafetyRuntimeEvent *out_event)
{
    AppInterfaceTripPortContext *context = port_context;
    AppInterfaceEngineeringPortResult motor_result;
    AppInterfaceEngineeringPortResult sensor_result;
    AppInterfaceEngineeringPortResult output_result = APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    AppInterfaceEngineeringPortResult result;
    uint64_t now_ms = 0U;
    if (out_event != NULL) { (void)memset(out_event, 0, sizeof(*out_event)); }
    if ((context == NULL) || (context->initialized != 1U) || (action == NULL) ||
        (out_event == NULL) || !AppInterfaceEngineering_SameAction(action, &context->action)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    result = TripPort_Enter(context, activity, &now_ms);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    if (now_ms < poll_now_ms) { return APP_INTERFACE_ENGINEERING_PORT_FAILED; }
    if (context->completed != 0U) { return APP_INTERFACE_ENGINEERING_PORT_PENDING; }
    sensor_result = TripPort_ProgressSensor(context, activity);
    TripPort_Record(context, APP_INTERFACE_TRIP_STAGE_SENSOR_STOP, sensor_result);
    motor_result = TripPort_ObserveMotor(context, activity);
    TripPort_Record(context, APP_INTERFACE_TRIP_STAGE_MOTOR_OBSERVE, motor_result);
    result = TripPort_Enter(context, activity, &now_ms);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    (void)memset(&context->outputs, 0, sizeof(context->outputs));
    if (context->output_begin_result == APP_INTERFACE_ENGINEERING_PORT_OK) {
        output_result = AppInterfaceOutputPort_PollOutputs(context->config.output_context,
            activity, action, now_ms, &context->outputs);
        TripPort_Record(context, APP_INTERFACE_TRIP_STAGE_OUTPUT, output_result);
    }
    result = TripPort_Enter(context, activity, &now_ms);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    if ((context->invalidate_input_result != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (context->invalidate_output_io.result != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (context->invalidate_output_io.raw_error != 0U) ||
        (context->config.input_port->invalidated != 1U) ||
        (TripPort_InvalidateMonitor(context) == 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if ((motor_result != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (sensor_result != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (output_result != APP_INTERFACE_ENGINEERING_PORT_OK)) {
        return APP_INTERFACE_ENGINEERING_PORT_PENDING;
    }
    if ((TripPort_SensorQuiet(context->config.sensor_port->service) == 0U) ||
        (context->outputs.complete != 1U) ||
        (context->outputs.action_id != action->action_id) ||
        (context->outputs.activity_generation != activity->generation) ||
        (context->outputs.authority_generation == 0U) ||
        (context->outputs.outputs_confirmed_at_ms <= context->issued_at_ms) ||
        (context->outputs.outputs_confirmed_at_ms > now_ms) ||
        (context->last_motion.read_completed_at_ms > now_ms)) {
        return APP_INTERFACE_ENGINEERING_PORT_PENDING;
    }
    context->completed = 1U;
    out_event->type = SAFETY_RUNTIME_EVENT_ACTION_COMPLETED;
    out_event->now_ms = now_ms;
    out_event->action_id = action->action_id;
    out_event->action_type = action->type;
    out_event->port_status = SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    /* 原停机、停流及安全输出均实际确认后才打印，不延迟仍待推进的保护子动作。 */
    printf("界位故障收容完成\t说明：原故障继续锁定\t已记录首失败阶段：%u\t端口首返回：%u\t电机首码：0x%08lX\t传感器首码：%u\r\n",
        (unsigned int)context->first_error_stage, (unsigned int)context->first_error,
        (unsigned long)context->first_motor_error, (unsigned int)context->first_sensor_error);
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}
