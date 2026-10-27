/* 保留原动作绝对窗口及所有未结清义务；不借UART释放重开普通调度。 */
#include "app_interface_restore_port.h"

#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)

#include <string.h>
#include "app_interface_sensor.h"
#include "app_interface_board_coordinator.h"

#define APP_INTERFACE_RESTORE_ORDINARY_FACTS \
    (APP_INTERFACE_RESTORE_FACT_ORDINARY_MODE | APP_INTERFACE_RESTORE_FACT_RESOURCES | \
     APP_INTERFACE_RESTORE_FACT_OUTPUTS)
#define APP_INTERFACE_RESTORE_COMMITTED_FACTS \
    (APP_INTERFACE_RESTORE_ORDINARY_FACTS | APP_INTERFACE_RESTORE_FACT_DURABLE_CLOSED | \
     APP_INTERFACE_RESTORE_FACT_RAM_PUBLISHED)

/* 保留首恢复错误，不擦实际清理债务。 */
static AppInterfaceEngineeringPortResult RestorePort_Fail(
    AppInterfaceRestorePortContext *context, AppInterfaceEngineeringPortResult result)
{
    if (context->phase != APP_INTERFACE_RESTORE_PHASE_FAILED) {
        context->first_error = result;
    }
    context->phase = APP_INTERFACE_RESTORE_PHASE_FAILED;
    return result;
    /* printf("异常过程仅保留原首因与查询字段：后续物理保护尚待推进，此处禁止同步输出\r\n"); */
}

/* 在每次真实调用前后重读同票及原始窗口，不签发或续期权限。 */
static AppInterfaceEngineeringPortResult RestorePort_Enter(
    AppInterfaceRestorePortContext *context,
    const AppInterfaceEngineeringActivity *activity, uint64_t *now_ms)
{
    uint64_t issued = 0U;
    uint64_t deadline = 0U;
    AppInterfaceEngineeringPortResult result;

    if ((context == NULL) || (context->initialized != 1U) ||
        (context->action_present != 1U) || (activity == NULL) || (now_ms == NULL)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if (context->phase == APP_INTERFACE_RESTORE_PHASE_FAILED) {
        return context->first_error;
    }
    if (!AppInterfaceEngineering_SameActivity(activity, &context->activity)) {
        return RestorePort_Fail(context, APP_INTERFACE_ENGINEERING_PORT_FAILED);
    }
    result = context->config.CheckActivity(context->config.activity_context, activity);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
        /* 保留UNKNOWN等实际核权失败类型，不能统一降成普通失败。 */
        return RestorePort_Fail(context, result);
    }
    result = AppInterfaceEngineering_ReadActionWindow(activity, &context->action,
        &issued, &deadline);
    if ((result != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (issued != context->issued_at_ms) || (deadline != context->deadline_ms) ||
        (context->config.clock_fn(context->config.clock_context, now_ms) != 1U) ||
        (*now_ms == UINT64_MAX) || (*now_ms < context->last_now_ms) ||
        (*now_ms < issued) || (*now_ms >= deadline)) {
        return RestorePort_Fail(context, APP_INTERFACE_ENGINEERING_PORT_FAILED);
    }
    context->last_now_ms = *now_ms;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 核回执活动/动作/窗口和代次，不借旧完成。 */
static uint8_t RestorePort_ReceiptMatches(const AppInterfaceRestoreReceipt *left,
    const AppInterfaceRestoreReceipt *right)
{
    return (uint8_t)((left->authority_owner == right->authority_owner) &&
        AppInterfaceEngineering_SameActivity(&left->activity, &right->activity) &&
        (left->stage == right->stage) && (left->action_id == right->action_id) &&
        (left->issued_at_ms == right->issued_at_ms) &&
        (left->deadline_ms == right->deadline_ms) &&
        (left->operation_id == right->operation_id) &&
        (left->durable_closed_id == right->durable_closed_id) &&
        (left->ram_publication_id == right->ram_publication_id) &&
        (left->ordinary_mode_generation == right->ordinary_mode_generation) &&
        (left->resource_generation == right->resource_generation) &&
        (left->output_generation == right->output_generation) &&
        (left->facts == right->facts));
}

/* 核完整恢复回执及标志，缺项不宣称普通就绪。 */
static uint8_t RestorePort_ReceiptValid(const AppInterfaceRestorePortContext *context,
    const AppInterfaceRestoreReceipt *receipt, AppInterfaceRestoreReceiptStage stage,
    uint64_t now_ms)
{
    const uint32_t required = (stage == APP_INTERFACE_RESTORE_RECEIPT_COMMITTED) ?
        APP_INTERFACE_RESTORE_COMMITTED_FACTS : APP_INTERFACE_RESTORE_ORDINARY_FACTS;
    const uint64_t started = (stage == APP_INTERFACE_RESTORE_RECEIPT_COMMITTED) ?
        context->commit_started_at_ms : context->ordinary_started_at_ms;

    if ((receipt->authority_owner != context->config.restore_authority_owner) ||
        !AppInterfaceEngineering_SameActivity(&receipt->activity, &context->activity) ||
        (receipt->stage != stage) || (receipt->action_id != context->action.action_id) ||
        (receipt->issued_at_ms != context->issued_at_ms) ||
        (receipt->deadline_ms != context->deadline_ms) || (receipt->operation_id == 0U) ||
        (receipt->captured_at_ms < started) || (receipt->captured_at_ms > now_ms) ||
        ((now_ms - receipt->captured_at_ms) >= context->config.contract.maximum_receipt_age_ms) ||
        (receipt->ordinary_mode_generation == 0U) || (receipt->resource_generation == 0U) ||
        (receipt->output_generation == 0U) || (receipt->facts != required)) {
        return 0U;
    }
    if (stage == APP_INTERFACE_RESTORE_RECEIPT_COMMITTED) {
        return (uint8_t)((receipt->durable_closed_id != 0U) &&
            (receipt->ram_publication_id != 0U) &&
            (receipt->operation_id == context->ordinary_receipt.operation_id) &&
            (receipt->ordinary_mode_generation == context->ordinary_receipt.ordinary_mode_generation) &&
            (receipt->resource_generation == context->ordinary_receipt.resource_generation) &&
            (receipt->output_generation == context->ordinary_receipt.output_generation));
    }
    return (uint8_t)((receipt->durable_closed_id == 0U) && (receipt->ram_publication_id == 0U));
}

/* receipt由真实owner即时重读，既有对象只用于核对身份和提交编号。 */
static AppInterfaceEngineeringPortResult RestorePort_RefreshReceipt(
    AppInterfaceRestorePortContext *context, const AppInterfaceEngineeringActivity *activity,
    const AppInterfaceRestoreReceipt *receipt, AppInterfaceRestoreReceiptStage stage,
    AppInterfaceRestoreReceipt *out_current)
{
    uint64_t now_ms = 0U;
    AppInterfaceEngineeringPortResult result = RestorePort_Enter(context, activity, &now_ms);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    (void)memset(out_current, 0, sizeof(*out_current));
    result = context->config.ops.ReadReceipt(context->config.provider_context,
        activity, &context->action, stage, out_current);
    if (RestorePort_Enter(context, activity, &now_ms) != APP_INTERFACE_ENGINEERING_PORT_OK) {
        return context->first_error;
    }
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
        /* 读取失败与读到不合法回执分开，原provider结果仍向上传递。 */
        return RestorePort_Fail(context, result);
    }
    if (!RestorePort_ReceiptValid(context, receipt, stage, now_ms) ||
        !RestorePort_ReceiptValid(context, out_current, stage, now_ms) ||
        (out_current->captured_at_ms < receipt->captured_at_ms) ||
        !RestorePort_ReceiptMatches(receipt, out_current)) {
        return RestorePort_Fail(context, APP_INTERFACE_ENGINEERING_PORT_FAILED);
    }
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 调用者已在同一轮核权；复用该时刻，真实读取后重新核权，不把命令零速当停稳。 */
static AppInterfaceEngineeringPortResult RestorePort_ObserveStopped(
    AppInterfaceRestorePortContext *context, const AppInterfaceEngineeringActivity *activity,
    uint64_t *now_ms)
{
    MotorCtrlMotionObservation motion = {0};
    const uint64_t before_ms = *now_ms;
    uint32_t read_result;
    AppInterfaceEngineeringPortResult result;
    read_result = MotorCtrl_ReadMotionObservation(context->config.clock_fn,
        context->config.clock_context, &motion);
    /* 真实电机读取错误属于运动/诊断故障，保留原码，不冒充可恢复传感器故障。 */
    context->last_motor_error = read_result;
    if (read_result != 0U) { AppInterfaceEngineering_ReportFault(read_result); }
    result = RestorePort_Enter(context, activity, now_ms);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    if ((read_result != 0U) || (motion.read_started_at_ms < before_ms) ||
        (motion.read_completed_at_ms < motion.read_started_at_ms) ||
        (motion.read_completed_at_ms > *now_ms) ||
        ((motion.read_completed_at_ms - motion.read_started_at_ms) >
            context->config.contract.maximum_motion_span_ms) ||
        ((*now_ms - motion.read_started_at_ms) >= context->config.contract.maximum_motion_age_ms) ||
        (motion.vactual_raw != 0U) || (motion.raw_velocity != 0) || (motion.vzero != 1U) ||
        (motion.rampstat_raw == UINT32_MAX) || (motion.gstat_raw == UINT32_MAX) ||
        (motion.drv_status_raw == UINT32_MAX) ||
        ((motion.gstat_raw & context->config.contract.gstat_reject_mask) != 0U) ||
        ((motion.drv_status_raw & context->config.contract.drv_status_reject_mask) != 0U) ||
        ((motion.rampstat_raw & context->config.contract.rampstat_reject_mask) != 0U)) {
        return RestorePort_Fail(context, APP_INTERFACE_ENGINEERING_PORT_FAILED);
    }
    context->last_motion = motion;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 一次性绑定真实恢复端口，不触发运动/输出。 */
AppInterfaceEngineeringPortResult AppInterfaceRestorePort_Prepare(
    AppInterfaceRestorePortContext *context,
    const AppInterfaceRestorePortConfig *config)
{
    if ((context == NULL) || (config == NULL) || (context->initialized != 0U) ||
        (config->sensor_port == NULL) || (config->sensor_port->initialized != 1U) ||
        (config->CheckActivity == NULL) || (config->clock_fn == NULL) ||
        (config->restore_authority_owner == NULL) ||
        (config->contract.maximum_motion_age_ms == 0U) ||
        (config->contract.maximum_motion_span_ms == 0U) ||
        (config->contract.maximum_receipt_age_ms == 0U) ||
        (config->contract.diagnostic_masks_approved != 1U) ||
        (config->ops.BeginOrdinaryRestore == NULL) ||
        (config->ops.PollOrdinaryRestore == NULL) ||
        (config->ops.BeginCommitRestore == NULL) ||
        (config->ops.PollCommitRestore == NULL) || (config->ops.ReadReceipt == NULL)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    (void)memset(context, 0, sizeof(*context));
    context->config = *config;
    context->initialized = 1U;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 只启动同一原恢复动作，不新建测量活动。 */
AppInterfaceEngineeringPortResult AppInterfaceRestorePort_Begin(
    void *port_context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, const SafetyRuntimeTickObservation *observation)
{
    AppInterfaceRestorePortContext *context = port_context;
    uint64_t issued = 0U;
    uint64_t deadline = 0U;
    uint64_t now_ms = 0U;
    AppInterfaceRestorePortConfig config;
    (void)observation;

    if ((context == NULL) || (context->initialized != 1U) || (activity == NULL) ||
        (activity->owner == NULL) || (activity->ticket == 0U) || (activity->generation == 0U) ||
        (action == NULL) || (action->type != SAFETY_RUNTIME_ACTION_RESTORE_READY) ||
        (action->action_id == 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if (context->phase == APP_INTERFACE_RESTORE_PHASE_FAILED) { return context->first_error; }
    if ((context->action_present != 0U) &&
        ((context->phase != APP_INTERFACE_RESTORE_PHASE_COMPLETED) ||
         (action->action_id <= context->action.action_id))) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if ((context->config.CheckActivity(context->config.activity_context, activity) !=
            APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (AppInterfaceEngineering_ReadActionWindow(activity, action, &issued, &deadline) !=
            APP_INTERFACE_ENGINEERING_PORT_OK) || (deadline <= issued)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    config = context->config;
    (void)memset(context, 0, sizeof(*context));
    context->config = config;
    context->initialized = 1U;
    context->activity = *activity;
    context->action = *action;
    context->issued_at_ms = issued;
    context->deadline_ms = deadline;
    context->last_now_ms = issued;
    context->action_present = 1U;
    context->phase = APP_INTERFACE_RESTORE_PHASE_STOP_AND_RELEASE;
    return RestorePort_Enter(context, activity, &now_ms);
}

/* 应用线程轮询停机、恢复和提交，实际证据齐备才完成。 */
AppInterfaceEngineeringPortResult AppInterfaceRestorePort_PollAction(
    void *port_context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, uint64_t poll_now_ms,
    SafetyRuntimeEvent *out_event)
{
    AppInterfaceRestorePortContext *context = port_context;
    AppInterfaceRestoreReceipt receipt = {0};
    AppInterfaceRestoreReceipt current = {0};
    AppInterfaceEngineeringPortResult result;
    SensorSafeResult uart_result;
    uint64_t now_ms = 0U;

    if (out_event != NULL) { (void)memset(out_event, 0, sizeof(*out_event)); }
    if ((context == NULL) || (activity == NULL) || (action == NULL) ||
        (out_event == NULL) || (context->initialized != 1U) ||
        (action->type != SAFETY_RUNTIME_ACTION_RESTORE_READY) ||
        (action->action_id != context->action.action_id)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    result = RestorePort_Enter(context, activity, &now_ms);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    if (now_ms < poll_now_ms) { return RestorePort_Fail(context, APP_INTERFACE_ENGINEERING_PORT_FAILED); }
    if (context->phase == APP_INTERFACE_RESTORE_PHASE_COMPLETED) {
        return APP_INTERFACE_ENGINEERING_PORT_PENDING;
    }
    result = RestorePort_ObserveStopped(context, activity, &now_ms);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    result = AppInterfaceSensorPort_ReadStopped(context->config.sensor_port, activity);
    if (RestorePort_Enter(context, activity, &now_ms) != APP_INTERFACE_ENGINEERING_PORT_OK) {
        return context->first_error;
    }
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
        if ((result == APP_INTERFACE_ENGINEERING_PORT_FAILED) ||
            (result == APP_INTERFACE_ENGINEERING_PORT_UNKNOWN)) {
            return RestorePort_Fail(context, result);
        }
        return result;
    }
    if (context->phase == APP_INTERFACE_RESTORE_PHASE_STOP_AND_RELEASE) {
        if (context->uart_release_attempted != 0U) {
            return RestorePort_Fail(context, APP_INTERFACE_ENGINEERING_PORT_UNKNOWN);
        }
        result = AppInterfaceBoardCoordinator_PrepareRestoreCustody(activity,
            &context->action, context->issued_at_ms, context->deadline_ms);
        if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
            return RestorePort_Fail(context, result);
        }
        context->uart_release_attempted = 1U;
        uart_result = App_ReleaseInterfaceUart6ForRestore(activity, &context->action);
        /* 在后续时钟/核权复查前保留实际交回结果，失败不被通用POLL码遮蔽。 */
        context->last_sensor_error = uart_result;
        if (uart_result != SENSOR_SAFE_OK) {
            AppInterfaceEngineering_ReportSensorFault(uart_result, 0U);
        }
        if (uart_result == SENSOR_SAFE_OK) { context->uart_released = 1U; }
        result = RestorePort_Enter(context, activity, &now_ms);
        if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
        if (uart_result != SENSOR_SAFE_OK) {
            return RestorePort_Fail(context, APP_INTERFACE_ENGINEERING_PORT_FAILED);
        }
        context->phase = APP_INTERFACE_RESTORE_PHASE_BEGIN_ORDINARY;
        return APP_INTERFACE_ENGINEERING_PORT_PENDING;
    }
    if (context->phase == APP_INTERFACE_RESTORE_PHASE_BEGIN_ORDINARY) {
        context->ordinary_attempted = 1U;
        context->ordinary_started_at_ms = now_ms;
        result = context->config.ops.BeginOrdinaryRestore(context->config.provider_context,
            activity, &context->action, context->issued_at_ms, context->deadline_ms);
        if (RestorePort_Enter(context, activity, &now_ms) != APP_INTERFACE_ENGINEERING_PORT_OK) {
            return context->first_error;
        }
        if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
            /* Begin不自动重试；保留provider的真实失败类型。 */
            return RestorePort_Fail(context, result);
        }
        context->phase = APP_INTERFACE_RESTORE_PHASE_ORDINARY;
        return APP_INTERFACE_ENGINEERING_PORT_PENDING;
    }
    if (context->phase == APP_INTERFACE_RESTORE_PHASE_ORDINARY) {
        const uint64_t read_started_ms = now_ms;
        result = context->config.ops.PollOrdinaryRestore(context->config.provider_context,
            activity, &context->action, now_ms, &receipt);
        if (RestorePort_Enter(context, activity, &now_ms) != APP_INTERFACE_ENGINEERING_PORT_OK) {
            return context->first_error;
        }
        if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
            if ((result == APP_INTERFACE_ENGINEERING_PORT_PENDING) ||
                (result == APP_INTERFACE_ENGINEERING_PORT_NOT_READY)) { return result; }
            return RestorePort_Fail(context, result);
        }
        /* Poll已返回真实owner的本轮回执；直接核身份和时效，提交前另行重读。 */
        if (!RestorePort_ReceiptValid(context, &receipt, APP_INTERFACE_RESTORE_RECEIPT_ORDINARY, now_ms) ||
            (receipt.captured_at_ms < read_started_ms)) {
            return RestorePort_Fail(context, APP_INTERFACE_ENGINEERING_PORT_FAILED);
        }
        context->ordinary_receipt = receipt;
        context->phase = APP_INTERFACE_RESTORE_PHASE_BEGIN_COMMIT;
        return APP_INTERFACE_ENGINEERING_PORT_PENDING;
    }
    if (context->phase == APP_INTERFACE_RESTORE_PHASE_BEGIN_COMMIT) {
        result = RestorePort_RefreshReceipt(context, activity, &context->ordinary_receipt,
            APP_INTERFACE_RESTORE_RECEIPT_ORDINARY, &current);
        if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
        context->ordinary_receipt = current;
        context->commit_attempted = 1U;
        context->commit_started_at_ms = context->last_now_ms;
        result = context->config.ops.BeginCommitRestore(context->config.provider_context,
            activity, &context->action, &context->ordinary_receipt);
        /* 板级栅栏已发布不可变IDLE映像，原栈动作ID保持稳定；之后不能执行可失败操作。 */
        if (AppInterfaceEngineering_HasPublishedOrdinaryImage(activity, action->action_id) == 1U) {
            context->phase = APP_INTERFACE_RESTORE_PHASE_COMPLETED;
            out_event->type = SAFETY_RUNTIME_EVENT_RESTORE_COMMITTED;
            out_event->now_ms = context->last_now_ms;
            out_event->action_id = action->action_id;
            return APP_INTERFACE_ENGINEERING_PORT_OK;
        }
        if (RestorePort_Enter(context, activity, &now_ms) != APP_INTERFACE_ENGINEERING_PORT_OK) {
            return context->first_error;
        }
        if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
            /* 提交未成功就保留原类型及义务，不把UNKNOWN弱化。 */
            return RestorePort_Fail(context, result);
        }
        context->phase = APP_INTERFACE_RESTORE_PHASE_COMMIT;
        return APP_INTERFACE_ENGINEERING_PORT_PENDING;
    }
    if (context->phase == APP_INTERFACE_RESTORE_PHASE_COMMIT) {
        const uint64_t read_started_ms = now_ms;
        result = context->config.ops.PollCommitRestore(context->config.provider_context,
            activity, &context->action, now_ms, &receipt);
        if (RestorePort_Enter(context, activity, &now_ms) != APP_INTERFACE_ENGINEERING_PORT_OK) {
            return context->first_error;
        }
        if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
            if ((result == APP_INTERFACE_ENGINEERING_PORT_PENDING) ||
                (result == APP_INTERFACE_ENGINEERING_PORT_NOT_READY)) { return result; }
            return RestorePort_Fail(context, result);
        }
        /* 提交Poll同样必须给本轮真实回执；后续停机/静默观察后仍独立重读。 */
        if (!RestorePort_ReceiptValid(context, &receipt, APP_INTERFACE_RESTORE_RECEIPT_COMMITTED, now_ms) ||
            (receipt.captured_at_ms < read_started_ms)) {
            return RestorePort_Fail(context, APP_INTERFACE_ENGINEERING_PORT_FAILED);
        }
        context->committed_receipt = receipt;
        /* 提交可能等待；生成事件前重新采集停机事实并重读远端静默。 */
        result = RestorePort_ObserveStopped(context, activity, &now_ms);
        if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
        result = AppInterfaceSensorPort_ReadStopped(context->config.sensor_port, activity);
        if (RestorePort_Enter(context, activity, &now_ms) != APP_INTERFACE_ENGINEERING_PORT_OK) {
            return context->first_error;
        }
        if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
            return RestorePort_Fail(context, APP_INTERFACE_ENGINEERING_PORT_FAILED);
        }
        result = RestorePort_RefreshReceipt(context, activity, &context->committed_receipt,
            APP_INTERFACE_RESTORE_RECEIPT_COMMITTED, &current);
        if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
        context->committed_receipt = current;
        now_ms = context->last_now_ms;
        context->phase = APP_INTERFACE_RESTORE_PHASE_COMPLETED;
        out_event->type = SAFETY_RUNTIME_EVENT_RESTORE_COMMITTED;
        out_event->now_ms = now_ms;
        out_event->action_id = context->action.action_id;
        return APP_INTERFACE_ENGINEERING_PORT_OK;
    }
    return RestorePort_Fail(context, APP_INTERFACE_ENGINEERING_PORT_FAILED);
}

#endif
