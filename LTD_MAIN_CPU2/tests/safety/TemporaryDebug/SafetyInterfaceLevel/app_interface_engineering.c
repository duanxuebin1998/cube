/*
 * 模块职责：把真实provider和命令事件接到原SafetyRuntime单事件调度核。
 * 失败边界：失权或时钟异常保留TRIP/清理义务，不再调用硬件provider。
 * 调用约束：只由应用串行线程调用，不在ISR、屏蔽中断或provider回调内重入。
 */
#include "app_interface_engineering.h"
#include "app_interface_thread_context.h"


#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include "main.h"
#include "cpu2_board.h"
#include "app_interface_board_coordinator.h"
#include "Protocols/SensorSafe/Profiles/sensor_safe_profile.h"
#include "Protocols/SensorSafe/Profiles/sensor_safe_profile_dm4.h"

typedef struct {
    SafetyRuntime *runtime;
    AppInterfaceEngineeringClockFn clock_fn;
    void *clock_context;
    AppInterfaceEngineeringPorts ports;
    void *port_context;
    AppInterfaceEngineeringActivity activity;
    SafetyRuntimeAction pending_action;
    SafetyRuntimeTickObservation pending_observation;
    SafetyRuntimeResult runtime_result;
    AppInterfaceEngineeringPortResult last_port_result;
    AppInterfaceEngineeringError last_error;
    uint64_t last_now_ms;
    uint32_t pending_fault_code;
    uint32_t first_fault_code;
    AppInterfaceEngineeringFaultClass first_fault_class;
    AppInterfaceEngineeringFaultClass output_wait_class;
    uint8_t initialized;
    uint8_t ports_bound;
    uint8_t clock_seen;
    uint8_t busy;
    uint8_t starting;
    uint8_t ticket_valid;
    uint8_t authority_lost;
    uint8_t config_invalid;
    uint8_t cleanup_required;
    uint8_t cancel_pending;
    uint8_t begin_attempted;
    uint8_t begin_submitted;
    uint8_t invalidation_requested;
    uint8_t maintenance_failed;
    uint8_t maintenance_call_active;
    uint8_t maintenance_diagnosed;
    uint8_t maintenance_recoverable;
    uint8_t recovery_revoked;
} AppInterfaceEngineeringContext;

static AppInterfaceEngineeringContext s_engineering;
enum { RECOVERY_EXEC_NONE, RECOVERY_EXEC_RESTORE, RECOVERY_EXEC_TRIP_SETUP,
    RECOVERY_EXEC_TRIP, RECOVERY_EXEC_CONTAINED, RECOVERY_EXEC_COMMITTED };
static struct {
    SafetyRuntime containment;
    uint64_t nonce;
    uint64_t issued_ms;
    uint64_t deadline_ms;
    uint32_t action_id;
    uint32_t first_fault;
    uint32_t recovered_fault;
    uint8_t phase;
    uint8_t abort_requested;
    uint8_t handover_cancel;
    uint8_t silence_confirmed;
} s_recovery;

typedef struct {
    SafetyRuntime runtime;
    AppInterfaceEngineeringActivity activity;
    uint64_t generation;
    uint64_t issued_at_ms;
    uint64_t deadline_ms;
    uint32_t action_id;
    uint8_t prepared;
    uint8_t published;
    uint8_t recovery;
    uint8_t handover_cancel;
} AppInterfaceEngineeringPreparedImage;

static AppInterfaceEngineeringPreparedImage s_ordinary_image;


/* 只读取消观察独立保存，不改变既有公开端口表或运行状态对象布局。 */
static uint8_t (*s_pending_stop)(void *context);
static uint8_t (*s_unsubmitted_action)(void *context,
    const AppInterfaceEngineeringActivity *, const SafetyRuntimeAction *);
static uint8_t (*s_submitted_motion)(void *context,
    const AppInterfaceEngineeringActivity *, const SafetyRuntimeAction *);

/* 本活动内合并原核及恢复动作已用编号；恢复中止也不退回编号，避免旧回执重放。 */
static uint32_t AppInterfaceEngineering_LastAssignedActionId(void)
{
    return (s_recovery.action_id > s_engineering.runtime->last_action_id) ?
        s_recovery.action_id : s_engineering.runtime->last_action_id;
}


/* 内部诊断码只进入本工程运行核，不改正式故障码、协议或门禁。 */
static uint32_t AppInterfaceEngineering_ErrorCode(AppInterfaceEngineeringError error)
{
    return UINT32_C(0xC0170000) | (uint32_t)error;
}

/* 保留首故障和未结清清理；排队的是故障事件，不是完成回执。 */
static void AppInterfaceEngineering_QueueFault(
    AppInterfaceEngineeringError error, uint32_t code)
{
    s_engineering.last_error = error;
    if ((error == APP_INTERFACE_ENGINEERING_ERROR_CLOCK) ||
        (error == APP_INTERFACE_ENGINEERING_ERROR_CONFIG) ||
        (error == APP_INTERFACE_ENGINEERING_ERROR_AUTHORITY) ||
        (error == APP_INTERFACE_ENGINEERING_ERROR_RUNTIME) ||
        (error == APP_INTERFACE_ENGINEERING_ERROR_COMPLETION) ||
        (error == APP_INTERFACE_ENGINEERING_ERROR_RELEASE) ||
        (error == APP_INTERFACE_ENGINEERING_ERROR_MAINTENANCE)) {
        s_engineering.recovery_revoked = 1U;
    }
    if (code == 0U) {
        code = AppInterfaceEngineering_ErrorCode(error);
    }
    if (s_engineering.first_fault_code == 0U) {
        s_engineering.first_fault_code = code;
    }
    if (s_engineering.pending_fault_code == 0U) {
        s_engineering.pending_fault_code = s_engineering.first_fault_code;
    }
    s_engineering.cleanup_required = 1U;
    s_engineering.invalidation_requested = 1U;
    /* printf("异常过程仅保留原首因与查询字段：后续物理保护尚待推进，此处禁止同步输出\r\n"); */
}

/* 只验独立票据的可表示性，真正owner资格仍由真实Check入口核验。 */
static uint8_t AppInterfaceEngineering_IsTicket(
    const AppInterfaceEngineeringActivity *activity)
{
    return ((activity->owner != NULL) &&
            (activity->ticket != UINT64_C(0)) &&
            (activity->ticket != UINT64_MAX) &&
            (activity->generation != 0U) &&
            (activity->generation != UINT32_MAX)) ? 1U : 0U;
}

/* 取得同一单调时域；失败时不创造时间、不重初始化运行核。 */
static uint8_t AppInterfaceEngineering_ReadTime(uint64_t *now_ms)
{
    uint64_t now = 0U;
    if ((s_engineering.clock_fn == NULL) ||
        (s_engineering.clock_fn(s_engineering.clock_context, &now) != 1U) ||
        ((s_engineering.clock_seen != 0U) && (now < s_engineering.last_now_ms)) ||
        ((s_engineering.runtime->time_initialized != 0U) &&
         (now < s_engineering.runtime->last_now_ms))) {
        s_engineering.last_error = APP_INTERFACE_ENGINEERING_ERROR_CLOCK;
        return 0U;
    }
    s_engineering.last_now_ms = now;
    s_engineering.clock_seen = 1U;
    *now_ms = now;
    return 1U;
}

/* 失权为锁存条件；之后连Poll/ReadSample也不借失效票再次访问硬件。 */
static uint8_t AppInterfaceEngineering_CheckAuthority(void)
{
    if ((s_engineering.ticket_valid == 0U) ||
        (s_engineering.authority_lost != 0U) ||
        (s_engineering.ports_bound == 0U)) {
        return 0U;
    }
    s_engineering.last_port_result = s_engineering.ports.CheckSafetyActivity(
        s_engineering.port_context, &s_engineering.activity);
    if (s_engineering.last_port_result != APP_INTERFACE_ENGINEERING_PORT_OK) {
        s_engineering.authority_lost = 1U;
        AppInterfaceEngineering_QueueFault(APP_INTERFACE_ENGINEERING_ERROR_AUTHORITY, 0U);
        return 0U;
    }
    return 1U;
}

/* 配置失效只撤测量许可，不撤真实资源票，原会话仍须完成收容。 */
static uint8_t AppInterfaceEngineering_CheckConfig(void)
{
    AppInterfaceEngineeringPortResult result;
    if ((s_engineering.config_invalid != 0U) || (s_engineering.ticket_valid == 0U) ||
        (s_engineering.authority_lost != 0U) || (s_engineering.ports_bound == 0U)) {
        return 0U;
    }
    result = s_engineering.ports.CheckConfig(s_engineering.port_context, &s_engineering.activity);
    s_engineering.last_port_result = result;
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
        /* 正常只核一次；失败时补分辨失权，保留原AUTHORITY/CONFIG故障归属。 */
        if (AppInterfaceEngineering_CheckAuthority() == 0U) { return 0U; }
        s_engineering.last_port_result = result;
        s_engineering.config_invalid = 1U;
        AppInterfaceEngineering_QueueFault(APP_INTERFACE_ENGINEERING_ERROR_CONFIG, 0U);
        return 0U;
    }
    return 1U;
}

/* 收容动作沿冻结会话收尾；新测量动作必须仍有同一已提交配置。 */
static uint8_t AppInterfaceEngineering_ActionNeedsConfig(SafetyRuntimeActionType type)
{
    return (uint8_t)((type == SAFETY_RUNTIME_ACTION_SENSOR_START) ||
        (type == SAFETY_RUNTIME_ACTION_MOTION_MOVE) ||
        (type == SAFETY_RUNTIME_ACTION_RESULT_PUBLISH));
}

/* 同次动作入口选择一种完整核权；真实I/O之后仍由下一边界重新核验。 */
static uint8_t AppInterfaceEngineering_CheckActionAuthority(SafetyRuntimeActionType type)
{
    return AppInterfaceEngineering_ActionNeedsConfig(type) ?
        AppInterfaceEngineering_CheckConfig() : AppInterfaceEngineering_CheckAuthority();
}

/* 只按原运行核状态判断测量期，不把普通活动票当资格。 */
static uint8_t AppInterfaceEngineering_IsMeasuring(void)
{
    const SafetyRuntimeState state = s_engineering.runtime->state;
    return (uint8_t)((state == SAFETY_RUNTIME_STATE_ENTERING) ||
        (state == SAFETY_RUNTIME_STATE_SEARCHING) ||
        (state == SAFETY_RUNTIME_STATE_TRACKING) ||
        (state == SAFETY_RUNTIME_STATE_STOPPING_FOR_REVERSAL) ||
        (state == SAFETY_RUNTIME_STATE_STOPPING_FOR_STABILITY));
}

/*
 * 函数用途：在测量线程安全边界将完整STOP登记为原取消意图。
 * 调用场景：每次有界I/O后及下一START/MOVE提交前；不进入命令分发、不回复或执行动作。
 * 关键约束：故障优先，退出/故障不重复排CANCEL；同一次Tick只消费一个事件。
 */
static void AppInterfaceEngineering_ObserveStop(void)
{
    if (s_pending_stop != NULL && s_engineering.ticket_valid == 1U &&
        s_engineering.cancel_pending == 0U && s_engineering.pending_fault_code == 0U &&
        AppInterfaceEngineering_IsMeasuring() == 1U && s_pending_stop(s_engineering.port_context) == 1U) {
        s_engineering.cancel_pending = 1U;
        s_engineering.invalidation_requested = 1U;
    }
}

/*
 * 函数用途：在真实START/MOVE写入前拦住已经观察到的取消。
 * 调用场景：端口已核资格和原窗口、尚未记录提交尝试时；这里只作同票RAM核验和只读STOP观察。
 * 关键约束：不是授权或完成回执；保留未知/已尝试动作，STOP/收容动作不调用本接口。
 */
uint8_t AppInterfaceEngineering_CanSubmitMeasurementAction(
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action)
{
    if (AppInterfaceContext_IsThread() != 1U || s_engineering.initialized != 1U ||
        s_engineering.busy != 1U || s_engineering.ticket_valid != 1U || activity == NULL || action == NULL ||
        activity->owner != s_engineering.activity.owner || activity->ticket != s_engineering.activity.ticket ||
        activity->generation != s_engineering.activity.generation ||
        action->action_id != s_engineering.pending_action.action_id ||
        action->type != s_engineering.pending_action.type ||
        (action->type != SAFETY_RUNTIME_ACTION_SENSOR_START && action->type != SAFETY_RUNTIME_ACTION_MOTION_MOVE)) {
        return 0U;
    }
    AppInterfaceEngineering_ObserveStop();
    return (uint8_t)(AppInterfaceEngineering_IsMeasuring() == 1U &&
        AppInterfaceEngineering_ShouldInvalidateSamples() == 0U);
}

/* 将原核发出的同轮动作保存；NONE绝不擦掉尚未完成的动作。 */
static uint8_t AppInterfaceEngineering_Commit(
    const SafetyRuntimeEvent *event, SafetyRuntimeAction *out_action)
{
    SafetyRuntime next_runtime = {0};
    SafetyRuntimeAction action = {0};
    SafetyRuntimeTickObservation observation = {0};

    if (event->type == SAFETY_RUNTIME_EVENT_CANCEL &&
        (s_engineering.pending_action.type == SAFETY_RUNTIME_ACTION_SENSOR_START ||
         s_engineering.pending_action.type == SAFETY_RUNTIME_ACTION_MOTION_MOVE) &&
        (s_engineering.begin_attempted == 0U ||
         (s_unsubmitted_action != NULL && s_unsubmitted_action(s_engineering.port_context,
             &s_engineering.activity, &s_engineering.pending_action) == 1U))) {
        /* 编号来自原待决动作，证明来自实际提交记录；不从命令参数或NO_ERROR推定未提交。 */
        s_engineering.runtime_result = SafetyRuntime_TickCancelUnsubmittedObserved(
            s_engineering.runtime, event, &next_runtime, &action, &observation,
            s_engineering.pending_action.action_id);
    } else if (event->type == SAFETY_RUNTIME_EVENT_CANCEL &&
        s_engineering.pending_action.type == SAFETY_RUNTIME_ACTION_MOTION_MOVE &&
        s_engineering.begin_submitted == 1U && s_submitted_motion != NULL &&
        s_submitted_motion(s_engineering.port_context, &s_engineering.activity,
            &s_engineering.pending_action) == 1U) {
        /* 明确提交成功只授真实停止，不是MOVE完成；同一次Tick承担原窗口内的停止义务。 */
        s_engineering.runtime_result = SafetyRuntime_TickCancelSubmittedMotionObserved(
            s_engineering.runtime, event, &next_runtime, &action, &observation,
            s_engineering.pending_action.action_id);
    } else {
        s_engineering.runtime_result = SafetyRuntime_TickObserved(
            s_engineering.runtime, event, &next_runtime, &action, &observation);
    }
    if ((s_engineering.runtime_result != SAFETY_RUNTIME_RESULT_OK) &&
        (s_engineering.runtime_result != SAFETY_RUNTIME_RESULT_FAULT_LOCKED)) {
        s_engineering.authority_lost = 1U;
        AppInterfaceEngineering_QueueFault(APP_INTERFACE_ENGINEERING_ERROR_RUNTIME, 0U);
        return 0U;
    }
    if ((s_engineering.runtime->state != SAFETY_RUNTIME_STATE_FAULT_LOCKED) &&
        (next_runtime.state == SAFETY_RUNTIME_STATE_FAULT_LOCKED) &&
        (next_runtime.fault_reason == SAFETY_RUNTIME_FAULT_ACTION_TIMEOUT) &&
        (s_engineering.first_fault_class == APP_INTERFACE_FAULT_UNKNOWN)) {
        s_engineering.first_fault_class = s_engineering.output_wait_class;
    }
    *s_engineering.runtime = next_runtime;
    if (action.type != SAFETY_RUNTIME_ACTION_NONE) {
        s_engineering.pending_action = action;
        s_engineering.pending_observation = observation;
        s_engineering.begin_attempted = 0U;
        s_engineering.begin_submitted = 0U;
    } else if (next_runtime.pending_action == SAFETY_RUNTIME_ACTION_NONE) {
        (void)memset(&s_engineering.pending_action, 0, sizeof(s_engineering.pending_action));
        (void)memset(&s_engineering.pending_observation, 0, sizeof(s_engineering.pending_observation));
        s_engineering.begin_attempted = 0U;
        s_engineering.begin_submitted = 0U;
    } else if ((next_runtime.pending_action != s_engineering.pending_action.type) ||
               (next_runtime.pending_action_id != s_engineering.pending_action.action_id)) {
        s_engineering.authority_lost = 1U;
        AppInterfaceEngineering_QueueFault(APP_INTERFACE_ENGINEERING_ERROR_RUNTIME, 0U);
        return 0U;
    }
    *out_action = action;
    return 1U;
    /* printf("异常过程仅保留原首因与查询字段：后续物理保护尚待推进，此处禁止同步输出\r\n"); */
}

/* 只提交一次动作，必须由之后Poll提供真实完成事件。 */
static void AppInterfaceEngineering_BeginPending(void)
{
    AppInterfaceEngineeringBeginFn begin = NULL;
    /* 有界I/O后刚观察到取消时，先由下一轮执行原RAM失效，再切换复用的输出动作；不挡住MOTION_STOP/TRIP。 */
    if (s_engineering.invalidation_requested != 0U &&
        s_engineering.runtime->state == SAFETY_RUNTIME_STATE_EXITING &&
        (s_engineering.pending_action.type == SAFETY_RUNTIME_ACTION_SENSOR_STOP ||
         s_engineering.pending_action.type == SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE)) { return; }
    AppInterfaceEngineering_ObserveStop();
    if ((s_engineering.cancel_pending != 0U) &&
        ((s_engineering.pending_action.type == SAFETY_RUNTIME_ACTION_SENSOR_START) ||
         (s_engineering.pending_action.type == SAFETY_RUNTIME_ACTION_MOTION_MOVE) ||
         (s_engineering.pending_action.type == SAFETY_RUNTIME_ACTION_RESULT_PUBLISH))) { return; }
    if ((s_engineering.pending_action.type == SAFETY_RUNTIME_ACTION_NONE) ||
        (s_engineering.begin_attempted != 0U) ||
        (s_engineering.pending_fault_code != 0U) ||
        (AppInterfaceEngineering_CheckActionAuthority(s_engineering.pending_action.type) == 0U)) {
        return;
    }
    /* 上方核权可能实际I/O；再观察一次，尚未调用Begin时仍有明确未提交事实。 */
    AppInterfaceEngineering_ObserveStop();
    if (s_engineering.cancel_pending != 0U &&
        (s_engineering.pending_action.type == SAFETY_RUNTIME_ACTION_SENSOR_START ||
         s_engineering.pending_action.type == SAFETY_RUNTIME_ACTION_MOTION_MOVE ||
         s_engineering.pending_action.type == SAFETY_RUNTIME_ACTION_RESULT_PUBLISH)) { return; }
    switch (s_engineering.pending_action.type) {
        case SAFETY_RUNTIME_ACTION_SENSOR_START:
        case SAFETY_RUNTIME_ACTION_SENSOR_STOP:
            begin = s_engineering.ports.SensorBegin;
            break;
        case SAFETY_RUNTIME_ACTION_MOTION_MOVE:
        case SAFETY_RUNTIME_ACTION_MOTION_STOP:
            begin = s_engineering.ports.MotionBegin;
            break;
        case SAFETY_RUNTIME_ACTION_RESULT_PUBLISH:
        case SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE:
            begin = s_engineering.ports.OutputBegin;
            break;
        case SAFETY_RUNTIME_ACTION_RESTORE_READY:
            begin = s_engineering.ports.RestoreBegin;
            break;
        case SAFETY_RUNTIME_ACTION_TRIP:
            begin = s_engineering.ports.TripBegin;
            break;
        case SAFETY_RUNTIME_ACTION_NONE:
        default:
            AppInterfaceEngineering_QueueFault(APP_INTERFACE_ENGINEERING_ERROR_BEGIN, 0U);
            return;
    }
    s_engineering.output_wait_class = APP_INTERFACE_FAULT_UNKNOWN;
    s_engineering.begin_attempted = 1U;
    s_engineering.last_port_result = begin(
        s_engineering.port_context, &s_engineering.activity,
        &s_engineering.pending_action, &s_engineering.pending_observation);
    if ((s_engineering.config_invalid != 0U) &&
        (AppInterfaceEngineering_ActionNeedsConfig(s_engineering.pending_action.type) != 0U)) {
        return;
    }
    if (s_engineering.last_port_result == APP_INTERFACE_ENGINEERING_PORT_OK) {
        s_engineering.begin_submitted = 1U;
    } else if ((s_engineering.pending_action.type == SAFETY_RUNTIME_ACTION_TRIP) &&
               (s_engineering.runtime->state == SAFETY_RUNTIME_STATE_FAULT_LOCKED)) {
        /* TRIP失败保留原故障和义务；只由原核到期重发，不能每轮重起窗口。 */
        s_engineering.last_error = APP_INTERFACE_ENGINEERING_ERROR_BEGIN;
        s_engineering.cleanup_required = 1U;
    } else {
        AppInterfaceEngineering_QueueFault(APP_INTERFACE_ENGINEERING_ERROR_BEGIN, 0U);
    }
}

/* 完成事实不改写编号、类型、速度或采集时间；规范载荷由原核继续复核。 */
static uint8_t AppInterfaceEngineering_IsCompletion(
    const SafetyRuntimeEvent *event, uint64_t now_ms)
{
    if ((event->action_id != s_engineering.pending_action.action_id) ||
        (event->now_ms < s_engineering.runtime->last_now_ms) ||
        (event->now_ms > now_ms)) {
        return 0U;
    }
    if (s_engineering.pending_action.type == SAFETY_RUNTIME_ACTION_RESTORE_READY) {
        return ((event->type == SAFETY_RUNTIME_EVENT_RESTORE_COMMITTED) &&
                (event->action_type == SAFETY_RUNTIME_ACTION_NONE) &&
                (event->port_status == SAFETY_RUNTIME_PORT_STATUS_UNSPECIFIED)) ? 1U : 0U;
    }
    return ((event->type == SAFETY_RUNTIME_EVENT_ACTION_COMPLETED) &&
            (event->action_type == s_engineering.pending_action.type)) ? 1U : 0U;
}

/* 每个外部操作后仍使用真实时钟；时间失效后只推进纯值TRIP收容。 */
static uint8_t AppInterfaceEngineering_RefreshActiveTime(uint64_t *now_ms)
{
    if (AppInterfaceEngineering_ReadTime(now_ms) != 0U) {
        return 1U;
    }
    s_engineering.authority_lost = 1U;
    AppInterfaceEngineering_QueueFault(APP_INTERFACE_ENGINEERING_ERROR_CLOCK, 0U);
    *now_ms = s_engineering.last_now_ms;
    if (*now_ms < s_engineering.runtime->last_now_ms) {
        *now_ms = s_engineering.runtime->last_now_ms;
    }
    return 0U;
}

/* 只在原核已经验收RESTORE_COMMITTED后归还完全相同的活动票。 */
static void AppInterfaceEngineering_ReleaseRestored(void)
{
    if (AppInterfaceEngineering_CheckAuthority() == 0U) {
        return;
    }
    s_engineering.last_port_result = s_engineering.ports.ReleaseSafetyActivity(
        s_engineering.port_context, &s_engineering.activity);
    if (s_engineering.last_port_result != APP_INTERFACE_ENGINEERING_PORT_OK) {
        s_engineering.authority_lost = 1U;
        AppInterfaceEngineering_QueueFault(APP_INTERFACE_ENGINEERING_ERROR_RELEASE, 0U);
        return;
    }
    (void)memset(&s_engineering.activity, 0, sizeof(s_engineering.activity));
    s_engineering.ticket_valid = 0U;
    s_engineering.cleanup_required = 0U;
}

/* 借用唯一运行对象；重复初始化失败，不重置任何旧状态或身份。 */
uint8_t AppInterfaceEngineering_Init(
    SafetyRuntime *runtime, AppInterfaceEngineeringClockFn clock_fn,
    void *clock_context)
{
    if ((AppInterfaceContext_IsThread() == 0U) ||
        (s_engineering.initialized != 0U) || (runtime == NULL) ||
        (clock_fn == NULL) || (runtime->state != SAFETY_RUNTIME_STATE_IDLE)) {
        return 0U;
    }
    s_engineering.runtime = runtime;
    s_engineering.clock_fn = clock_fn;
    s_engineering.clock_context = clock_context;
    s_engineering.runtime_result = SAFETY_RUNTIME_RESULT_OK;
    s_engineering.last_port_result = APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    s_engineering.initialized = 1U;
    return 1U;
}

/* 只接完整真实provider，不通过缺省成功或普通端口补齐缺项。 */
uint8_t AppInterfaceEngineering_BindPorts(
    const AppInterfaceEngineeringPorts *ports, void *port_context)
{
    if ((AppInterfaceContext_IsThread() == 0U) ||
        (s_engineering.initialized == 0U) || (s_engineering.busy != 0U) ||
        (s_engineering.ports_bound != 0U) ||
        (AppInterfaceEngineering_IsActive() != 0U) || (ports == NULL)) {
        return 0U;
    }
    if ((ports->CaptureConfig == NULL) || (ports->CheckConfig == NULL) ||
        (ports->AcquireSafetyActivity == NULL) ||
        (ports->CheckSafetyActivity == NULL) || (ports->ReleaseSafetyActivity == NULL) ||
        (ports->SensorBegin == NULL) || (ports->MotionBegin == NULL) ||
        (ports->OutputBegin == NULL) || (ports->RestoreBegin == NULL) ||
        (ports->TripBegin == NULL) || (ports->PollAction == NULL) ||
        (ports->ReadSampleObserved == NULL) ||
        (ports->InvalidateInputs == NULL) || (ports->MaintainOutputs == NULL) ||
        (ports->PrepareOrdinaryRam == NULL) || (ports->PublishOrdinaryRam == NULL)) {
        s_engineering.last_error = APP_INTERFACE_ENGINEERING_ERROR_PORTS;
        return 0U;
    }
    s_engineering.ports = *ports;
    s_engineering.port_context = port_context;
    s_engineering.ports_bound = 1U;
    return 1U;
}

/*
 * 函数用途：将原命令邮箱观察和真实端口未提交事实绑定到同一调度实例。
 * 调用场景：独立Debug平台完成既有端口表绑定后，仅启动线程调用一次。
 * 关键约束：上下文必须就是原端口上下文；运行中不可更换，不提供默认成功回调。
 */
uint8_t AppInterfaceEngineering_BindCancellation(
    uint8_t (*HasPendingStop)(void *context),
    uint8_t (*IsUnsubmitted)(void *context, const AppInterfaceEngineeringActivity *, const SafetyRuntimeAction *),
    uint8_t (*IsSubmittedMotion)(void *context, const AppInterfaceEngineeringActivity *, const SafetyRuntimeAction *),
    void *context)
{
    if (AppInterfaceContext_IsThread() != 1U || s_engineering.initialized != 1U ||
        s_engineering.busy != 0U || s_engineering.ports_bound != 1U || AppInterfaceEngineering_IsActive() != 0U ||
        HasPendingStop == NULL || IsUnsubmitted == NULL || IsSubmittedMotion == NULL ||
        context != s_engineering.port_context || s_pending_stop != NULL ||
        s_unsubmitted_action != NULL || s_submitted_motion != NULL) { return 0U; }
    s_pending_stop = HasPendingStop;
    s_unsubmitted_action = IsUnsubmitted;
    s_submitted_motion = IsSubmittedMotion;
    return 1U;
}

/* 按本次显式Profile配置和真实独立接管资格提交START；候选只存在于本Debug目标。 */
AppInterfaceEngineeringStartResult AppInterfaceEngineering_RequestStart(void)
{
    const SensorSafeProfileKey profile_key = {
        SENSOR_SAFE_DM4_SENSOR_TYPE, SENSOR_SAFE_DM4_PROFILE_ID,
        SENSOR_SAFE_DM4_PROFILE_VERSION, SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER
    };
    const SensorSafeProfileContract *contract = NULL;
    SafetyRuntimeEvent event = {0};
    SafetyRuntime next_runtime = {0};
    SafetyRuntimeAction action = {0};
    SafetyRuntimeTickObservation observation = {0};
    AppInterfaceEngineeringActivity activity = {0};
    uint64_t now_ms = 0U;

    if ((AppInterfaceContext_IsThread() == 0U) ||
        (s_engineering.initialized == 0U)) {
        if (AppInterfaceContext_IsThread() == 1U) {
            printf("界位启动拒绝	原因：工程运行核尚未初始化\r\n");
        } else {
            /* printf("界位启动拒绝：中断或屏蔽态不允许启动\r\n"); */
        }
        return APP_INTERFACE_ENGINEERING_START_NOT_READY;
    }
    if ((s_engineering.busy != 0U) || (AppInterfaceEngineering_IsActive() != 0U)) {
        printf("界位启动拒绝\t原因：已有安全活动或正在处理上一请求\r\n");
        return APP_INTERFACE_ENGINEERING_START_BUSY;
    }
    if (Cpu2Board_GetRevision() != CPU2_BOARD_RELAY_EXPANSION) {
        s_engineering.last_error = APP_INTERFACE_ENGINEERING_ERROR_CONFIG;
        printf("界位安全启动拒绝\t仅新版主板支持该入口\r\n");
        return APP_INTERFACE_ENGINEERING_START_NOT_ADMITTED;
    }
    if (AppInterfaceBoardCoordinator_LookupProfile(&profile_key, &contract) != SENSOR_SAFE_OK) {
        s_engineering.last_error = APP_INTERFACE_ENGINEERING_ERROR_PROFILE;
        printf("界位启动拒绝\t原因：传感器安全档案尚未准入\r\n");
        return APP_INTERFACE_ENGINEERING_START_NOT_ADMITTED;
    }
    if ((s_engineering.ports_bound == 0U) ||
        (AppInterfaceEngineering_ReadTime(&now_ms) == 0U)) {
        if (s_engineering.ports_bound == 0U) {
            s_engineering.last_error = APP_INTERFACE_ENGINEERING_ERROR_PORTS;
        }
        printf("界位启动拒绝	原因：%s	适配码：%u\r\n",
            s_engineering.ports_bound == 0U ? "端口未完整装配" : "单调时钟不可用",
            (unsigned int)s_engineering.last_error);
        return APP_INTERFACE_ENGINEERING_START_NOT_READY;
    }
    s_engineering.busy = 1U;
    s_engineering.starting = 1U;
    s_engineering.last_port_result = s_engineering.ports.CaptureConfig(
        s_engineering.port_context, &event.start_config);
    if (s_engineering.last_port_result != APP_INTERFACE_ENGINEERING_PORT_OK) {
        s_engineering.last_error = APP_INTERFACE_ENGINEERING_ERROR_CONFIG;
        goto rejected;
    }
    s_engineering.config_invalid = 0U;
    if (AppInterfaceEngineering_ReadTime(&now_ms) == 0U) {
        goto rejected;
    }
    event.type = SAFETY_RUNTIME_EVENT_START_ACCEPTED;
    event.now_ms = now_ms;
    /* 原核先计算独立下一态；非法配置不先夺普通资源，不提交预演故障态。 */
    s_engineering.runtime_result = SafetyRuntime_TickObserved(
        s_engineering.runtime, &event, &next_runtime, &action, &observation);
    if ((s_engineering.runtime_result != SAFETY_RUNTIME_RESULT_OK) ||
        (next_runtime.state != SAFETY_RUNTIME_STATE_ENTERING) ||
        (action.type != SAFETY_RUNTIME_ACTION_SENSOR_START)) {
        s_engineering.last_error = APP_INTERFACE_ENGINEERING_ERROR_CONFIG;
        goto rejected;
    }
    s_engineering.last_port_result = s_engineering.ports.AcquireSafetyActivity(
        s_engineering.port_context, &event.start_config, &activity);
    if ((s_engineering.last_port_result != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (AppInterfaceEngineering_IsTicket(&activity) == 0U)) {
        s_engineering.last_error = APP_INTERFACE_ENGINEERING_ERROR_ACQUIRE;
        /* 非空结果可能有未结清授票，不能丢弃后再放普通域运行。 */
        if ((activity.owner != NULL) || (activity.ticket != 0U) ||
            (activity.generation != 0U) ||
            (s_engineering.last_port_result == APP_INTERFACE_ENGINEERING_PORT_OK) ||
            (s_engineering.last_port_result == APP_INTERFACE_ENGINEERING_PORT_PENDING) ||
            (s_engineering.last_port_result == APP_INTERFACE_ENGINEERING_PORT_UNKNOWN)) {
            s_engineering.activity = activity;
            s_engineering.ticket_valid = AppInterfaceEngineering_IsTicket(&activity);
            s_engineering.authority_lost = 1U;
            AppInterfaceEngineering_QueueFault(APP_INTERFACE_ENGINEERING_ERROR_ACQUIRE, 0U);
        }
        goto rejected;
    }
    s_ordinary_image.prepared = 0U;
    s_ordinary_image.published = 0U;
    s_engineering.activity = activity;
    /* 只有真正取得新活动票才结束上一票的恢复编号域，不在故障/取消/重试时清零。 */
    s_recovery.action_id = 0U; s_recovery.handover_cancel = 0U;
    s_engineering.ticket_valid = 1U;
    s_engineering.maintenance_failed = 0U;
    s_engineering.maintenance_recoverable = 0U;
    s_engineering.cleanup_required = 1U;
    /* 接管后先保留冻结会话；任何复核失败都不能丢弃真实票或收容动作。 */
    *s_engineering.runtime = next_runtime;
    s_engineering.pending_action = action;
    s_engineering.pending_observation = observation;
    s_engineering.begin_attempted = 0U;
    s_engineering.begin_submitted = 0U;
    s_engineering.last_error = APP_INTERFACE_ENGINEERING_ERROR_NONE;
    if ((AppInterfaceEngineering_RefreshActiveTime(&now_ms) == 0U) ||
        (AppInterfaceEngineering_CheckConfig() == 0U)) {
        goto rejected;
    }
    s_engineering.starting = 0U;
    /* 接管耗时计入原动作预算，不能在复核后重起期限。 */
    if (now_ms >= next_runtime.pending_deadline_ms) {
        AppInterfaceEngineering_QueueFault(APP_INTERFACE_ENGINEERING_ERROR_BEGIN, 0U);
    }
    AppInterfaceEngineering_BeginPending();
    if (s_engineering.config_invalid != 0U) {
        goto rejected;
    }
    s_engineering.busy = 0U;
    /* 仅已真实提交且未转故障/取消的请求打印受理；其余先推进原保护，不改变START返回语义。 */
    if ((s_engineering.pending_fault_code == 0U) &&
        (s_engineering.last_error == APP_INTERFACE_ENGINEERING_ERROR_NONE) &&
        (s_engineering.begin_submitted == 1U) && (s_engineering.cancel_pending == 0U)) {
        printf("界位启动受理	活动：%llu/%lu	动作：%u/%lu	说明：仍须等待实际传感器和动作回执\r\n",
            (unsigned long long)s_engineering.activity.ticket, (unsigned long)s_engineering.activity.generation,
            (unsigned int)s_engineering.pending_action.type, (unsigned long)s_engineering.pending_action.action_id);
    } else {
        /* printf("界位启动尚有故障、取消或未提交动作：先推进原TRIP/清理，不在此打印等待回执\r\n"); */
    }
    return APP_INTERFACE_ENGINEERING_START_ACCEPTED;

rejected:
    s_engineering.starting = 0U;
    s_engineering.busy = 0U;
    if (s_engineering.cleanup_required == 0U) {
    printf("界位启动失败	原因：%s	适配码：%u	端口返回：%u	运行核返回：%u	清理未结：%u\r\n",
        s_engineering.last_error == APP_INTERFACE_ENGINEERING_ERROR_CLOCK ? "时钟读取或时序复核失败" :
        (s_engineering.last_error == APP_INTERFACE_ENGINEERING_ERROR_ACQUIRE ? "实际活动票据未可靠取得" :
         (s_engineering.last_error == APP_INTERFACE_ENGINEERING_ERROR_CONFIG ? "配置捕获或复核失败" : "动作启动条件失效")),
        (unsigned int)s_engineering.last_error, (unsigned int)s_engineering.last_port_result,
        (unsigned int)s_engineering.runtime_result, (unsigned int)s_engineering.cleanup_required);
    } else {
        /* printf("界位启动失败并保留清理义务：先推进原TRIP，不在此延迟实际保护\r\n"); */
    }
    return APP_INTERFACE_ENGINEERING_START_NOT_READY;
}

/* 已接受但尚未进入测量的取消借用真实已交接资源；只绑定原恢复动作窗口，运行核仍为IDLE。 */
AppInterfaceEngineeringPortResult AppInterfaceEngineering_BeginHandoverCancel(uint64_t issued, uint64_t deadline)
{
    AppInterfaceEngineeringActivity activity = {0};
    AppInterfaceEngineeringPortResult result;
    uint64_t now = 0U;
    if (AppInterfaceContext_IsThread() != 1U || s_engineering.initialized != 1U ||
        s_engineering.ports_bound != 1U || s_engineering.busy != 0U || AppInterfaceEngineering_IsActive() != 0U ||
        s_engineering.runtime->state != SAFETY_RUNTIME_STATE_IDLE ||
        s_engineering.runtime->pending_action != SAFETY_RUNTIME_ACTION_NONE ||
        deadline <= issued) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    s_engineering.busy = 1U; s_engineering.starting = 1U;
    result = AppInterfaceBinding_AcquireHandoverCancel(&activity);
    if (!AppInterfaceEngineering_IsTicket(&activity)) {
        /* 部分授票不能遗失；沿原故障队列保留实际活动及清理义务。 */
        if (activity.owner != NULL || activity.ticket != 0U || activity.generation != 0U) {
            s_engineering.activity = activity; s_engineering.ticket_valid = AppInterfaceEngineering_IsTicket(&activity);
            AppInterfaceEngineering_QueueFault(APP_INTERFACE_ENGINEERING_ERROR_ACQUIRE, 0U);
        }
        s_engineering.starting = 0U; s_engineering.busy = 0U;
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    s_engineering.activity = activity; s_engineering.ticket_valid = 1U; s_engineering.cleanup_required = 1U;
    s_engineering.config_invalid = 0U; s_engineering.maintenance_failed = 0U;
    s_engineering.maintenance_recoverable = 0U; s_engineering.invalidation_requested = 1U;
    s_ordinary_image.prepared = 0U; s_ordinary_image.published = 0U;
    s_recovery.handover_cancel = 1U; s_recovery.silence_confirmed = 0U;
    s_recovery.issued_ms = issued; s_recovery.deadline_ms = deadline;
    s_recovery.action_id = (s_engineering.runtime->last_action_id < UINT32_MAX - 1U) ?
        s_engineering.runtime->last_action_id + 1U : 0U;
    s_recovery.abort_requested = 0U; s_recovery.first_fault = 0U; s_recovery.phase = RECOVERY_EXEC_RESTORE;
    /* 接票后再判断可恢复条件：失败保留真实票，转原TRIP，不能丢弃后回普通空闲。 */
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK || s_recovery.action_id == 0U ||
        AppInterfaceEngineering_ReadTime(&now) != 1U || now < issued || now >= deadline ||
        AppInterfaceEngineering_CheckAuthority() != 1U) {
        AppInterfaceEngineering_QueueFault(APP_INTERFACE_ENGINEERING_ERROR_ACQUIRE, 0U);
        s_recovery.phase = RECOVERY_EXEC_TRIP_SETUP;
        AppInterfaceBoardCoordinator_AbortRecoveryRestore(s_engineering.pending_fault_code);
    }
    (void)memset(&s_engineering.pending_action, 0, sizeof(s_engineering.pending_action));
    (void)memset(&s_engineering.pending_observation, 0, sizeof(s_engineering.pending_observation));
    s_engineering.pending_action.type = SAFETY_RUNTIME_ACTION_RESTORE_READY;
    s_engineering.pending_action.action_id = s_recovery.action_id;
    s_engineering.begin_attempted = 0U; s_engineering.begin_submitted = 0U;
    s_engineering.starting = 0U; s_engineering.busy = 0U;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 正常交接取消只开放清理，不把该布尔值当作测量或端口写许可。 */
uint8_t AppInterfaceEngineering_IsHandoverCancel(void)
{ return (uint8_t)(s_engineering.initialized == 1U && s_engineering.ticket_valid == 1U && s_recovery.handover_cancel == 1U); }

/* 同一原票、独立清理动作与固定窗口共同成立才可投影；不访问硬件或延长截止。 */
uint8_t AppInterfaceEngineering_ReadHandoverCancelWindow(const AppInterfaceEngineeringActivity *activity,
    uint64_t *issued, uint64_t *deadline)
{
    if (issued == NULL || deadline == NULL) { return 0U; }
    *issued = 0U; *deadline = 0U;
    if (activity == NULL || !AppInterfaceEngineering_IsHandoverCancel() || s_recovery.phase != RECOVERY_EXEC_RESTORE ||
        s_recovery.abort_requested != 0U || s_engineering.pending_fault_code != 0U ||
        s_engineering.authority_lost != 0U || s_engineering.recovery_revoked != 0U ||
        activity->owner != s_engineering.activity.owner || activity->ticket != s_engineering.activity.ticket ||
        activity->generation != s_engineering.activity.generation ||
        s_engineering.pending_action.type != SAFETY_RUNTIME_ACTION_RESTORE_READY ||
        s_engineering.pending_action.action_id != s_recovery.action_id) { return 0U; }
    *issued = s_recovery.issued_ms; *deadline = s_recovery.deadline_ms; return 1U;
}

/* 取消只是排队，由下一次原Tick安排失效、停机、停流和恢复。 */
uint8_t AppInterfaceEngineering_RequestCancel(void)
{
    if ((AppInterfaceContext_IsThread() == 0U) ||
        (s_engineering.initialized == 0U) || (s_engineering.busy != 0U) ||
        (AppInterfaceEngineering_IsActive() == 0U)) {
        return 0U;
    }
    /* 已在执行交接取消时STOP幂等，不再排会阻塞最终发布的第二个CANCEL。 */
    if (AppInterfaceEngineering_IsHandoverCancel() == 1U) { return 1U; }
    /* 有界I/O边界已登记的同一STOP仍由分发器唯一回复，不再向已退出状态重复排取消。 */
    if (s_engineering.runtime->state == SAFETY_RUNTIME_STATE_EXITING &&
        s_engineering.runtime->cancel_requested == 1U) { return 1U; }
    s_engineering.cancel_pending = 1U;
    s_engineering.invalidation_requested = 1U;
    return 1U;
}

/* 保留真实外部原因，下一轮优先处理，不伪造TRIP完成或自动解锁。 */
void AppInterfaceEngineering_ReportFault(uint32_t fault_code)
{
    if ((AppInterfaceContext_IsThread() == 0U) ||
        (s_engineering.initialized == 0U) || (fault_code == 0U)) {
        return;
    }
    /* 该入口缺诊断来源，跨域相同错误码也不能证明同故障；保留运行核原超时原因，但后到未知故障不能继承恢复资格，明确来源走类型化入口。 */
    s_engineering.recovery_revoked = 1U;
    AppInterfaceEngineering_QueueFault(APP_INTERFACE_ENGINEERING_ERROR_EXTERNAL_FAULT, fault_code);
}

/* 只锁存实际首故障来源；后到错误不能把未知/完整性故障改标为可恢复。 */
static void AppInterfaceEngineering_ReportClassified(
    AppInterfaceEngineeringFaultClass kind, uint32_t code)
{
    uint8_t first;
    if ((AppInterfaceContext_IsThread() != 1U) || (s_engineering.initialized != 1U)) { return; }
    first = (uint8_t)((s_engineering.first_fault_code == 0U) &&
        (s_engineering.runtime->state != SAFETY_RUNTIME_STATE_FAULT_LOCKED));
    AppInterfaceEngineering_QueueFault(APP_INTERFACE_ENGINEERING_ERROR_EXTERNAL_FAULT, code);
    if (first == 1U) { s_engineering.first_fault_class = kind; }
    if (kind == APP_INTERFACE_FAULT_UNKNOWN || kind == APP_INTERFACE_FAULT_MAINTENANCE) {
        s_engineering.recovery_revoked = 1U;
    }
}

/* 由实际传感器失败确定类别，未知诊断不猜成质量故障。 */
void AppInterfaceEngineering_ReportSensorFault(SensorSafeResult reason, uint16_t checked_diag)
{
    AppInterfaceEngineeringFaultClass kind = APP_INTERFACE_FAULT_UNKNOWN;
    if (reason == SENSOR_SAFE_OK) { return; }
    if (reason == SENSOR_SAFE_BAD_CRC) { kind = APP_INTERFACE_FAULT_SENSOR_CRC; }
    else if ((reason == SENSOR_SAFE_TIMEOUT) || (reason == SENSOR_SAFE_DATA_STALE)) {
        kind = APP_INTERFACE_FAULT_SENSOR_TIMEOUT;
    } else if ((reason == SENSOR_SAFE_BAD_DIAGNOSTIC) &&
               (checked_diag == SENSOR_SAFE_DIAG_LOW_SIGNAL_QUALITY)) {
        kind = APP_INTERFACE_FAULT_SENSOR_QUALITY;
    }
    AppInterfaceEngineering_ReportClassified(kind, (uint32_t)reason);
}

/* 只在真实Service Tick同次观察到已启用首帧/快照截止并返回DEADLINE_EXPIRED时调用；保留原原因，不将其他截止失败混入。 */
void AppInterfaceEngineering_ReportSensorWatchdogTimeout(void)
{
    AppInterfaceEngineering_ReportClassified(APP_INTERFACE_FAULT_SENSOR_TIMEOUT,
        (uint32_t)SENSOR_SAFE_DEADLINE_EXPIRED);
}

/*
 * 函数用途：将当前组合输入结果的真实到期按用户决定登记为可恢复超时。
 * 调用场景：组合输入读取或输出动作/维护在线程内观察到同票输入、结果引用已经到期。
 * 关键约束：必须是当前真实活动和测量状态；只排原故障，不假称传感器通信看门狗已到期，不授复位。
 */
uint8_t AppInterfaceEngineering_ReportInputSnapshotTimeout(
    const AppInterfaceEngineeringActivity *activity)
{
    if (AppInterfaceContext_IsThread() == 0U || s_engineering.initialized != 1U ||
        s_engineering.busy != 1U || s_engineering.ticket_valid != 1U || activity == NULL ||
        activity->owner != s_engineering.activity.owner || activity->ticket != s_engineering.activity.ticket ||
        activity->generation != s_engineering.activity.generation ||
        AppInterfaceEngineering_IsMeasuring() == 0U || AppInterfaceEngineering_ShouldInvalidateSamples() != 0U) {
        return 0U;
    }
    /* 复用已批准的可恢复输入超时分类；DATA_STALE保留过期事实，不伪造通信截止或掉线。 */
    AppInterfaceEngineering_ReportClassified(APP_INTERFACE_FAULT_SENSOR_TIMEOUT, (uint32_t)SENSOR_SAFE_DATA_STALE);
    return 1U;
}

/* 仅接受明确AO/继电器来源，原始错误随首故障保留。 */
void AppInterfaceEngineering_ReportOutputFault(AppInterfaceEngineeringFaultClass kind, uint32_t raw_code)
{
    if ((kind != APP_INTERFACE_FAULT_AO_FEEDBACK) && (kind != APP_INTERFACE_FAULT_RELAY_FEEDBACK)) { return; }
    AppInterfaceEngineering_ReportClassified(kind, raw_code);
}

/* 仅实际维护回调调用期间确认来源；原首故障继续锁存，此处不授恢复权限。 */
void AppInterfaceEngineering_ReportAoMaintenanceFault(
    const AppInterfaceEngineeringActivity *activity, uint32_t raw_code)
{
    if (activity == NULL || raw_code == 0U || s_engineering.maintenance_call_active != 1U ||
        activity->owner != s_engineering.activity.owner ||
        activity->ticket != s_engineering.activity.ticket ||
        activity->generation != s_engineering.activity.generation) { return; }
    AppInterfaceEngineering_ReportClassified(APP_INTERFACE_FAULT_AO_FEEDBACK, raw_code);
    s_engineering.maintenance_diagnosed = 1U;
}

/* 线程内维护后重读真实时间；明确来源可申请恢复，未知/时限/失权仍硬锁存。 */
static AppInterfaceEngineeringPortResult AppInterfaceEngineering_MaintainOutputs(uint64_t *now_ms)
{
    AppInterfaceEngineeringPortResult result;
    uint8_t time_valid;
    s_engineering.maintenance_diagnosed = 0U;
    s_engineering.maintenance_call_active = 1U;
    result = s_engineering.ports.MaintainOutputs(
        s_engineering.port_context, &s_engineering.activity, *now_ms);
    s_engineering.maintenance_call_active = 0U;
    time_valid = AppInterfaceEngineering_RefreshActiveTime(now_ms);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
        s_engineering.maintenance_failed = 1U;
        s_engineering.maintenance_recoverable = (uint8_t)(time_valid == 1U &&
            s_engineering.maintenance_diagnosed == 1U && s_engineering.recovery_revoked == 0U);
        if (s_engineering.maintenance_recoverable != 1U) {
            AppInterfaceEngineering_QueueFault(APP_INTERFACE_ENGINEERING_ERROR_MAINTENANCE, 0U);
        }
    }
    /* SPI成功不能覆盖随后时钟失效；调用者须当轮回退，不能再轮询恢复输出。 */
    return (time_valid == 1U) ? result : APP_INTERFACE_ENGINEERING_PORT_FAILED;
}

/* 记录当前动作等待的真实输出类别，不延长其截止。 */
void AppInterfaceEngineering_NoteOutputWait(const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, uint8_t ao_wait, uint8_t relay_wait)
{
    if ((AppInterfaceContext_IsThread() != 1U) || (s_engineering.busy != 1U) ||
        (activity == NULL) || (action == NULL) ||
        (activity->owner != s_engineering.activity.owner) ||
        (activity->ticket != s_engineering.activity.ticket) ||
        (activity->generation != s_engineering.activity.generation) ||
        (action->action_id != s_engineering.pending_action.action_id) ||
        (action->type != s_engineering.pending_action.type)) { return; }
    s_engineering.output_wait_class = ((ao_wait != 0U) && (relay_wait != 0U)) ?
        APP_INTERFACE_FAULT_OUTPUT_FEEDBACK : ((ao_wait != 0U) ? APP_INTERFACE_FAULT_AO_FEEDBACK :
        ((relay_wait != 0U) ? APP_INTERFACE_FAULT_RELAY_FEEDBACK : APP_INTERFACE_FAULT_UNKNOWN));
}

/* 按原核原因及首来源分类，不让后到错误改写首故障。 */
AppInterfaceEngineeringFaultClass AppInterfaceEngineering_ClassifyFault(void)
{
    if ((s_engineering.initialized != 1U) ||
        (s_engineering.runtime->state != SAFETY_RUNTIME_STATE_FAULT_LOCKED)) { return APP_INTERFACE_FAULT_UNKNOWN; }
    switch (s_engineering.runtime->fault_reason) {
    case SAFETY_RUNTIME_FAULT_INVALID_STATE:
    case SAFETY_RUNTIME_FAULT_INVALID_EVENT:
    case SAFETY_RUNTIME_FAULT_INVALID_CONFIG:
    case SAFETY_RUNTIME_FAULT_CONTROL_FAILURE:
    case SAFETY_RUNTIME_FAULT_TIME_ROLLBACK:
    case SAFETY_RUNTIME_FAULT_ACTION_MISMATCH:
    case SAFETY_RUNTIME_FAULT_ACTION_ID_EXHAUSTED:
    case SAFETY_RUNTIME_FAULT_MOTION_FACT_INVALID:
    case SAFETY_RUNTIME_FAULT_POSITION_LIMIT:
    case SAFETY_RUNTIME_FAULT_PORT_UNKNOWN:
    case SAFETY_RUNTIME_FAULT_DEADLINE_OVERFLOW:
        return APP_INTERFACE_FAULT_MAINTENANCE;
    default: break;
    }
    if (s_engineering.first_fault_class != APP_INTERFACE_FAULT_UNKNOWN) {
        return s_engineering.first_fault_class;
    }
    if (s_engineering.runtime->fault_reason == SAFETY_RUNTIME_FAULT_SAMPLE_TIMEOUT) {
        return APP_INTERFACE_FAULT_SENSOR_TIMEOUT;
    }
    return APP_INTERFACE_FAULT_UNKNOWN;
}

/* 只查询保留故障的恢复资格；不解锁、不授测量/运动/输出权，清理仍有独立有界owner。 */
uint8_t AppInterfaceEngineering_CanCheckFaultRecovery(
    const AppInterfaceEngineeringActivity *activity)
{
    AppInterfaceEngineeringFaultClass kind;
    if ((activity == NULL) || (AppInterfaceContext_IsThread() != 1U) ||
        (s_engineering.initialized != 1U) || (s_engineering.ticket_valid != 1U) ||
        (s_engineering.authority_lost != 0U) || (s_engineering.config_invalid != 0U) ||
        ((s_engineering.maintenance_failed != 0U) && (s_engineering.maintenance_recoverable != 1U)) ||
        (s_engineering.recovery_revoked != 0U) ||
        (activity->owner != s_engineering.activity.owner) ||
        (activity->ticket != s_engineering.activity.ticket) ||
        (activity->generation != s_engineering.activity.generation) ||
        (s_engineering.runtime->state != SAFETY_RUNTIME_STATE_FAULT_LOCKED)) { return 0U; }
    kind = AppInterfaceEngineering_ClassifyFault();
    return (uint8_t)((kind == APP_INTERFACE_FAULT_SENSOR_TIMEOUT) ||
        (kind == APP_INTERFACE_FAULT_SENSOR_CRC) || (kind == APP_INTERFACE_FAULT_SENSOR_QUALITY) ||
        (kind == APP_INTERFACE_FAULT_AO_FEEDBACK) || (kind == APP_INTERFACE_FAULT_RELAY_FEEDBACK) ||
        (kind == APP_INTERFACE_FAULT_OUTPUT_FEEDBACK));
}

/* 活动域、正在接受请求和未结清故障都阻止普通主循环穿透。 */
uint8_t AppInterfaceEngineering_IsActive(void)
{
    if (s_engineering.initialized == 0U) {
        return 0U;
    }
    return ((s_engineering.starting != 0U) ||
            (s_engineering.ticket_valid != 0U) ||
            (s_engineering.cleanup_required != 0U) ||
            (s_engineering.pending_fault_code != 0U) ||
            (s_engineering.runtime->state != SAFETY_RUNTIME_STATE_IDLE)) ? 1U : 0U;
}

/* 消费业务样本前核活动/配置，取消或故障拒绝旧输入。 */
uint8_t AppInterfaceEngineering_CanConsumeSamples(void)
{
    SafetyRuntimeState state;
    if ((AppInterfaceContext_IsThread() == 0U) ||
        (s_engineering.initialized == 0U) || (s_engineering.ticket_valid == 0U) ||
        (s_engineering.authority_lost != 0U) || (s_engineering.cancel_pending != 0U) ||
        (s_engineering.pending_fault_code != 0U) ||
        (s_engineering.invalidation_requested != 0U)) { return 0U; }
    state = s_engineering.runtime->state;
    if ((state != SAFETY_RUNTIME_STATE_SEARCHING) &&
        (state != SAFETY_RUNTIME_STATE_TRACKING) &&
        (state != SAFETY_RUNTIME_STATE_STOPPING_FOR_REVERSAL) &&
        (state != SAFETY_RUNTIME_STATE_STOPPING_FOR_STABILITY)) { return 0U; }
    return AppInterfaceEngineering_CheckConfig();
}

/* 纯RAM判断何时撤销样本，不清实际STOP债务。 */
uint8_t AppInterfaceEngineering_ShouldInvalidateSamples(void)
{
    if (s_engineering.initialized == 0U) { return 0U; }
    return (uint8_t)((AppInterfaceEngineering_IsHandoverCancel() != 0U) ||
        (s_engineering.cancel_pending != 0U) ||
        (s_engineering.pending_fault_code != 0U) ||
        (s_engineering.invalidation_requested != 0U) ||
        (s_engineering.authority_lost != 0U) ||
        (s_engineering.runtime->state == SAFETY_RUNTIME_STATE_EXITING) ||
        (s_engineering.runtime->state == SAFETY_RUNTIME_STATE_FAULT_LOCKED));
}

/*
 * 函数用途：正常取消时保留协议监控，用于验收已发START及STOP前仍可能到达的真实帧。
 * 调用场景：线程撤业务输入或处理运行帧后，只决定是否提前使协议monitor失效，不访问硬件。
 * 关键约束：业务样本/结果仍禁止消费；不重臂、不发START/MOVE，故障/失权仍沿原失效路径。
 */
uint8_t AppInterfaceEngineering_PreserveProtocolMonitorForCancel(void)
{
    if (AppInterfaceContext_IsThread() != 1U || s_engineering.initialized != 1U ||
        s_engineering.ticket_valid != 1U || s_engineering.authority_lost != 0U ||
        s_engineering.first_fault_code != 0U || s_engineering.pending_fault_code != 0U ||
        s_engineering.config_invalid != 0U || s_engineering.maintenance_failed != 0U ||
        AppInterfaceEngineering_IsHandoverCancel() != 0U) { return 0U; }
    return (uint8_t)((s_engineering.cancel_pending == 1U &&
            AppInterfaceEngineering_IsMeasuring() == 1U) ||
        (s_engineering.runtime->state == SAFETY_RUNTIME_STATE_EXITING &&
            s_engineering.runtime->cancel_requested == 1U));
}

/* 同一人工请求和原owner证明后接恢复动作，原系统锁存不清。 */
AppInterfaceEngineeringPortResult AppInterfaceEngineering_BeginRecoveryRestore(
    const AppInterfaceEngineeringActivity *activity, uint64_t nonce, uint32_t action_id,
    uint64_t issued, uint64_t deadline)
{
    AppInterfaceOwnerTicket ticket;
    uint64_t now = 0U;
    uint32_t previous_action_id;
    if (s_engineering.initialized != 1U) { return APP_INTERFACE_ENGINEERING_PORT_NOT_READY; }
    previous_action_id = AppInterfaceEngineering_LastAssignedActionId();
    if (!AppInterfaceEngineering_CanCheckFaultRecovery(activity) || s_engineering.busy != 0U ||
        s_engineering.pending_fault_code != 0U || s_engineering.invalidation_requested != 0U ||
        s_engineering.runtime->pending_action != SAFETY_RUNTIME_ACTION_NONE ||
        previous_action_id >= UINT32_MAX - 1U ||
        action_id != previous_action_id + 1U ||
        AppInterfaceEngineering_ReadTime(&now) != 1U || now < issued || now >= deadline) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    ticket.owner = activity->owner; ticket.ticket = activity->ticket;
    ticket.generation = activity->generation; ticket.domain = APP_INTERFACE_OWNER_BOARD;
    if (!AppInterfaceBoardCoordinator_CheckRecoveryRestore(NULL, &ticket, nonce, action_id, issued, deadline)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    /* 协调器已完成实际诊断并恢复同一维护服务；这里只清运行阻塞，原系统故障仍保留。 */
    s_engineering.maintenance_failed = 0U;
    s_engineering.maintenance_recoverable = 0U;
    s_recovery.handover_cancel = 0U;
    s_recovery.nonce = nonce; s_recovery.issued_ms = issued; s_recovery.deadline_ms = deadline;
    s_recovery.action_id = action_id; s_recovery.first_fault = s_engineering.first_fault_code ?
        s_engineering.first_fault_code : ((const AppInterfaceOwner *)activity->owner)->first_fault_code;
    s_recovery.abort_requested = 0U; s_recovery.phase = RECOVERY_EXEC_RESTORE;
    (void)memset(&s_engineering.pending_action, 0, sizeof(s_engineering.pending_action));
    (void)memset(&s_engineering.pending_observation, 0, sizeof(s_engineering.pending_observation));
    s_engineering.pending_action.type = SAFETY_RUNTIME_ACTION_RESTORE_READY;
    s_engineering.pending_action.action_id = action_id;
    s_engineering.begin_attempted = 0U; s_engineering.begin_submitted = 0U;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 只排恢复中止请求，真实TRIP由后续线程推进。 */
void AppInterfaceEngineering_RequestRecoveryAbort(void)
{ if (s_recovery.phase == RECOVERY_EXEC_RESTORE) { s_recovery.abort_requested = 1U; } }

/* 查询恢复回退是否已真实收容，不合成完成事件。 */
uint8_t AppInterfaceEngineering_IsRecoveryContained(void)
{ return (uint8_t)(s_recovery.phase == RECOVERY_EXEC_CONTAINED); }

/* 原运行核保持FAULT_LOCKED；独立纯值核只推导恢复中止后的TRIP/重试窗口，不合成完成或授测量，实际持有权仍由原生owner证明。 */
static AppInterfaceEngineeringStepResult AppInterfaceEngineering_StepRecovery(void)
{
    SafetyRuntimeEvent event = {0}; SafetyRuntimeAction action = {0};
    SafetyRuntime next = {0}; SafetyRuntimeTickObservation observation = {0};
    AppInterfaceEngineeringPortResult result;
    uint64_t now = 0U;
    s_engineering.busy = 1U;
    if (AppInterfaceEngineering_ReadTime(&now) != 1U) {
        AppInterfaceEngineering_QueueFault(APP_INTERFACE_ENGINEERING_ERROR_CLOCK, 0U);
        AppInterfaceBoardCoordinator_AbortRecoveryRestore(AppInterfaceEngineering_ErrorCode(APP_INTERFACE_ENGINEERING_ERROR_CLOCK));
        s_engineering.busy = 0U; return APP_INTERFACE_ENGINEERING_STEP_FAULT_LOCKED;
    }
    if (s_recovery.phase == RECOVERY_EXEC_RESTORE &&
        (s_recovery.abort_requested != 0U || now >= s_recovery.deadline_ms ||
         s_engineering.pending_fault_code != 0U || s_engineering.recovery_revoked != 0U ||
         AppInterfaceEngineering_CheckAuthority() != 1U)) {
        s_recovery.phase = RECOVERY_EXEC_TRIP_SETUP;
        AppInterfaceBoardCoordinator_AbortRecoveryRestore(s_engineering.pending_fault_code);
    }
    if (s_recovery.phase == RECOVERY_EXEC_TRIP_SETUP) {
        (void)SafetyRuntime_Init(&s_recovery.containment);
        event.type = SAFETY_RUNTIME_EVENT_EXTERNAL_FAULT; event.now_ms = now;
        event.external_fault_code = s_engineering.pending_fault_code ?
            s_engineering.pending_fault_code : s_recovery.first_fault;
        if (event.external_fault_code == 0U) { event.external_fault_code = UINT32_C(0xC017200B); }
        if (SafetyRuntime_TickObserved(&s_recovery.containment, &event, &next, &action, &observation) !=
            SAFETY_RUNTIME_RESULT_FAULT_LOCKED || action.type != SAFETY_RUNTIME_ACTION_TRIP) {
            s_engineering.busy = 0U; return APP_INTERFACE_ENGINEERING_STEP_FAULT_LOCKED;
        }
        s_recovery.containment = next; s_recovery.phase = RECOVERY_EXEC_TRIP;
        if (s_recovery.handover_cancel == 1U) {
            /* 清理发生真实故障才向原核提交EXTERNAL_FAULT；正常取消从未伪造START完成或测量态。 */
            *s_engineering.runtime = next; s_engineering.runtime_result = SAFETY_RUNTIME_RESULT_FAULT_LOCKED;
            if (s_engineering.first_fault_code == 0U) { s_engineering.first_fault_code = event.external_fault_code; }
            s_engineering.recovery_revoked = 1U;
        }
        s_engineering.pending_action = action; s_engineering.pending_observation = observation;
        s_engineering.begin_attempted = 0U; s_engineering.begin_submitted = 0U;
    }
    if (AppInterfaceEngineering_CheckAuthority() != 1U) {
        s_engineering.busy = 0U; return APP_INTERFACE_ENGINEERING_STEP_FAULT_LOCKED;
    }
    if (s_engineering.invalidation_requested != 0U) {
        s_engineering.last_port_result = s_engineering.ports.InvalidateInputs(
            s_engineering.port_context, &s_engineering.activity);
        s_engineering.invalidation_requested = 0U;
        if (s_engineering.last_port_result != APP_INTERFACE_ENGINEERING_PORT_OK) {
            /* 失效失败不能继续恢复提交；保留真实端口结果，沿原故障入口撤结果并转同票收容。 */
            AppInterfaceEngineering_QueueFault(APP_INTERFACE_ENGINEERING_ERROR_SAMPLE, 0U);
            /* 本次已实际请求撤销，后续由TRIP聚合完成，不能每轮重发而饿死停止和静默。 */
            s_engineering.invalidation_requested = 0U;
            if (s_recovery.phase == RECOVERY_EXEC_RESTORE) {
                s_recovery.phase = RECOVERY_EXEC_TRIP_SETUP;
                AppInterfaceBoardCoordinator_AbortRecoveryRestore(s_engineering.pending_fault_code);
                s_engineering.busy = 0U;
                return APP_INTERFACE_ENGINEERING_STEP_FAULT_LOCKED;
            }
        }
    }
    if (s_recovery.handover_cancel == 1U && s_recovery.phase == RECOVERY_EXEC_RESTORE && s_recovery.silence_confirmed == 0U) {
        /* 等待远端静默期间仍维护原AO义务，所有耗时计入同一交接截止。 */
        if (AppInterfaceEngineering_MaintainOutputs(&now) != APP_INTERFACE_ENGINEERING_PORT_OK ||
            now >= s_recovery.deadline_ms || s_engineering.pending_fault_code != 0U) {
            s_recovery.phase = RECOVERY_EXEC_TRIP_SETUP;
            AppInterfaceBoardCoordinator_AbortRecoveryRestore(AppInterfaceEngineering_ErrorCode(APP_INTERFACE_ENGINEERING_ERROR_MAINTENANCE));
            s_engineering.busy = 0U; return APP_INTERFACE_ENGINEERING_STEP_FAULT_LOCKED;
        }
        result = AppInterfaceBinding_PollHandoverCancelSilence(&s_engineering.activity, &s_engineering.pending_action);
        if (AppInterfaceEngineering_RefreshActiveTime(&now) != 1U || now >= s_recovery.deadline_ms ||
            s_engineering.pending_fault_code != 0U) { result = APP_INTERFACE_ENGINEERING_PORT_FAILED; }
        if (result == APP_INTERFACE_ENGINEERING_PORT_OK) { s_recovery.silence_confirmed = 1U; }
        else if (result != APP_INTERFACE_ENGINEERING_PORT_PENDING) {
            s_recovery.phase = RECOVERY_EXEC_TRIP_SETUP;
            AppInterfaceBoardCoordinator_AbortRecoveryRestore(AppInterfaceEngineering_ErrorCode(APP_INTERFACE_ENGINEERING_ERROR_POLL));
        }
        s_engineering.busy = 0U;
        return s_recovery.phase == RECOVERY_EXEC_RESTORE ? APP_INTERFACE_ENGINEERING_STEP_ACTIVE : APP_INTERFACE_ENGINEERING_STEP_FAULT_LOCKED;
    }
    if (s_engineering.begin_attempted == 0U) {
        s_engineering.begin_attempted = 1U;
        result = (s_recovery.phase == RECOVERY_EXEC_RESTORE ? s_engineering.ports.RestoreBegin : s_engineering.ports.TripBegin)(
            s_engineering.port_context, &s_engineering.activity, &s_engineering.pending_action, &s_engineering.pending_observation);
        s_engineering.begin_submitted = (uint8_t)(result == APP_INTERFACE_ENGINEERING_PORT_OK);
        if (result != APP_INTERFACE_ENGINEERING_PORT_OK && s_recovery.phase == RECOVERY_EXEC_RESTORE) {
            s_recovery.phase = RECOVERY_EXEC_TRIP_SETUP;
            AppInterfaceBoardCoordinator_AbortRecoveryRestore(UINT32_C(0xC017200C));
        }
        s_engineering.busy = 0U;
        return (s_recovery.handover_cancel == 1U && s_recovery.phase == RECOVERY_EXEC_RESTORE) ?
            APP_INTERFACE_ENGINEERING_STEP_ACTIVE : APP_INTERFACE_ENGINEERING_STEP_FAULT_LOCKED;
    }
    /* 维护占用的真实时间计入原恢复窗口，到期后不再调用恢复动作provider。 */
    if ((AppInterfaceEngineering_MaintainOutputs(&now) != APP_INTERFACE_ENGINEERING_PORT_OK ||
         now >= s_recovery.deadline_ms) && s_recovery.phase == RECOVERY_EXEC_RESTORE) {
        s_recovery.phase = RECOVERY_EXEC_TRIP_SETUP;
        AppInterfaceBoardCoordinator_AbortRecoveryRestore(UINT32_C(0xC017200D));
        s_engineering.busy = 0U; return APP_INTERFACE_ENGINEERING_STEP_FAULT_LOCKED;
    }
    if (s_recovery.phase == RECOVERY_EXEC_TRIP_SETUP) {
        s_engineering.busy = 0U; return APP_INTERFACE_ENGINEERING_STEP_FAULT_LOCKED;
    }
    event.type = SAFETY_RUNTIME_EVENT_NONE; event.now_ms = now;
    if (s_engineering.begin_submitted != 0U) {
        const SafetyRuntimeAction polled = s_engineering.pending_action;
        result = s_engineering.ports.PollAction(s_engineering.port_context, &s_engineering.activity, &polled, now, &event);
        /* 最终栅栏已发布预建RAM映像；其后不再读时钟、核provider或调用运行核。 */
        if (AppInterfaceEngineering_HasPublishedOrdinaryImage(&s_engineering.activity, polled.action_id)) {
            const uint8_t committed = (uint8_t)(s_recovery.phase == RECOVERY_EXEC_COMMITTED);
            if (!committed) { s_recovery.phase = RECOVERY_EXEC_TRIP_SETUP; }
            s_engineering.busy = 0U;
            return committed ? APP_INTERFACE_ENGINEERING_STEP_IDLE : APP_INTERFACE_ENGINEERING_STEP_FAULT_LOCKED;
        }
        if (result != APP_INTERFACE_ENGINEERING_PORT_OK && result != APP_INTERFACE_ENGINEERING_PORT_PENDING &&
            s_recovery.phase == RECOVERY_EXEC_RESTORE) {
            s_recovery.phase = RECOVERY_EXEC_TRIP_SETUP;
            AppInterfaceBoardCoordinator_AbortRecoveryRestore(UINT32_C(0xC017200E));
        }
    }
    if (s_recovery.phase == RECOVERY_EXEC_TRIP) {
        if (AppInterfaceEngineering_ReadTime(&now) != 1U) { s_engineering.busy = 0U; return APP_INTERFACE_ENGINEERING_STEP_FAULT_LOCKED; }
        if (event.type == SAFETY_RUNTIME_EVENT_NONE) { event.now_ms = now; }
        if (SafetyRuntime_TickObserved(&s_recovery.containment, &event, &next, &action, &observation) == SAFETY_RUNTIME_RESULT_FAULT_LOCKED) {
            s_recovery.containment = next;
            if (s_recovery.handover_cancel == 1U) { *s_engineering.runtime = next; }
            if (next.pending_action == SAFETY_RUNTIME_ACTION_NONE) {
                s_recovery.phase = RECOVERY_EXEC_CONTAINED;
                (void)memset(&s_engineering.pending_action, 0, sizeof(s_engineering.pending_action));
                s_engineering.begin_attempted = 0U; s_engineering.begin_submitted = 0U;
            } else if (action.type == SAFETY_RUNTIME_ACTION_TRIP) {
                s_engineering.pending_action = action; s_engineering.pending_observation = observation;
                s_engineering.begin_attempted = 0U; s_engineering.begin_submitted = 0U;
            }
        }
    }
    s_engineering.busy = 0U;
    return (s_recovery.handover_cancel == 1U && s_recovery.phase == RECOVERY_EXEC_RESTORE) ?
        APP_INTERFACE_ENGINEERING_STEP_ACTIVE : APP_INTERFACE_ENGINEERING_STEP_FAULT_LOCKED;
}

/*
 * 每轮至多消费一个原核事件。无完成事实时使用NONE继续deadline；
 * 取消/故障先于Poll和样本，所有真实端口调用前重验同一独立活动票。
 */
AppInterfaceEngineeringStepResult AppInterfaceEngineering_Step(void)
{
    SafetyRuntimeEvent event = {0};
    SafetyRuntimeAction action = {0};
    uint64_t now_ms = 0U;
    uint64_t sample_requested_at = 0U;
    uint64_t adjusted_age = 0U;
    uint8_t restore_completion = 0U;

    if ((AppInterfaceContext_IsThread() == 0U) ||
        (s_engineering.initialized == 0U) || (s_engineering.busy != 0U)) {
        return APP_INTERFACE_ENGINEERING_STEP_NOT_READY;
    }
    if (s_recovery.phase == RECOVERY_EXEC_RESTORE || s_recovery.phase == RECOVERY_EXEC_TRIP_SETUP ||
        s_recovery.phase == RECOVERY_EXEC_TRIP) { return AppInterfaceEngineering_StepRecovery(); }
    if (AppInterfaceEngineering_IsActive() == 0U) {
        return APP_INTERFACE_ENGINEERING_STEP_IDLE;
    }
    s_engineering.busy = 1U;
    AppInterfaceEngineering_ObserveStop();
    if ((s_engineering.invalidation_requested != 0U) &&
        (s_engineering.ports_bound != 0U)) {
        s_engineering.last_port_result = s_engineering.ports.InvalidateInputs(
            s_engineering.port_context, &s_engineering.activity);
        s_engineering.invalidation_requested = 0U;
        if (s_engineering.last_port_result != APP_INTERFACE_ENGINEERING_PORT_OK) {
            AppInterfaceEngineering_QueueFault(APP_INTERFACE_ENGINEERING_ERROR_SAMPLE, 0U);
            /* 本次已经执行过撤销；不因缺回执每轮再推同一owner。 */
            s_engineering.invalidation_requested = 0U;
        }
    }
    (void)AppInterfaceEngineering_RefreshActiveTime(&now_ms);
    if ((s_engineering.ticket_valid != 0U) && (s_engineering.authority_lost == 0U)) {
        if ((s_engineering.cancel_pending == 0U) && (s_engineering.pending_fault_code == 0U) &&
            (AppInterfaceEngineering_IsMeasuring() != 0U)) {
            (void)AppInterfaceEngineering_CheckConfig();
        } else {
            (void)AppInterfaceEngineering_CheckAuthority();
        }
    }
    /* 本轮故障/取消优先；后续EXITING/FAULT持有期继续维护直到实际交回/关闭。维护失败只锁一次，避免饿死已确认收容。 */
    if ((s_engineering.ticket_valid != 0U) &&
        (s_engineering.authority_lost == 0U) &&
        (s_engineering.maintenance_failed == 0U) &&
        (s_engineering.cancel_pending == 0U) &&
        (s_engineering.pending_fault_code == 0U)) {
        s_engineering.last_port_result = AppInterfaceEngineering_MaintainOutputs(&now_ms);
    }
    AppInterfaceEngineering_ObserveStop();
    event.type = SAFETY_RUNTIME_EVENT_NONE;
    event.now_ms = now_ms;

    if (s_engineering.pending_fault_code != 0U) {
        event.type = SAFETY_RUNTIME_EVENT_EXTERNAL_FAULT;
        event.external_fault_code = s_engineering.pending_fault_code;
        s_engineering.pending_fault_code = 0U;
    } else if (s_engineering.cancel_pending != 0U) {
        event.type = SAFETY_RUNTIME_EVENT_CANCEL;
        s_engineering.cancel_pending = 0U;
    } else if ((s_engineering.runtime->pending_action != SAFETY_RUNTIME_ACTION_NONE) &&
               (now_ms >= s_engineering.runtime->pending_deadline_ms)) {
        /* 已过真实deadline，不先采用晚交付回执再发下一个硬件动作。 */
    } else if ((s_engineering.pending_action.type != SAFETY_RUNTIME_ACTION_NONE) &&
               (s_engineering.begin_submitted != 0U) &&
               (AppInterfaceEngineering_CheckActionAuthority(s_engineering.pending_action.type) != 0U)) {
        const SafetyRuntimeAction polled_action = s_engineering.pending_action;
        const uint8_t final_was_published = s_ordinary_image.published;
        s_engineering.last_port_result = s_engineering.ports.PollAction(
            s_engineering.port_context, &s_engineering.activity,
            &polled_action, now_ms, &event);
        /* 实际协调器已在同一栅栏提交CLOSED和该RAM映像；此不可逆边界后不再Tick、读时钟、核provider或再次释放。 */
        if ((final_was_published == 0U) && (s_ordinary_image.published != 0U)) {
            s_engineering.busy = 0U;
            return (AppInterfaceEngineering_IsActive() != 0U) ?
                APP_INTERFACE_ENGINEERING_STEP_ACTIVE : APP_INTERFACE_ENGINEERING_STEP_IDLE;
        }
        (void)AppInterfaceEngineering_RefreshActiveTime(&now_ms);
        AppInterfaceEngineering_ObserveStop();
        if (s_engineering.pending_fault_code != 0U) {
            (void)memset(&event, 0, sizeof(event));
        } else if (now_ms >= s_engineering.runtime->pending_deadline_ms) {
            (void)memset(&event, 0, sizeof(event));
        } else if (s_engineering.last_port_result == APP_INTERFACE_ENGINEERING_PORT_OK) {
            if (AppInterfaceEngineering_IsCompletion(&event, now_ms) == 0U) {
                AppInterfaceEngineering_QueueFault(APP_INTERFACE_ENGINEERING_ERROR_COMPLETION, 0U);
            } else if (event.type == SAFETY_RUNTIME_EVENT_RESTORE_COMMITTED) {
                restore_completion = 1U;
            }
        } else {
            (void)memset(&event, 0, sizeof(event));
            if ((s_engineering.last_port_result != APP_INTERFACE_ENGINEERING_PORT_PENDING) &&
                (s_engineering.last_port_result != APP_INTERFACE_ENGINEERING_PORT_NOT_READY)) {
                if ((s_engineering.pending_action.type == SAFETY_RUNTIME_ACTION_TRIP) &&
                    (s_engineering.runtime->state == SAFETY_RUNTIME_STATE_FAULT_LOCKED)) {
                    s_engineering.last_error = APP_INTERFACE_ENGINEERING_ERROR_POLL;
                    s_engineering.cleanup_required = 1U;
                } else {
                    AppInterfaceEngineering_QueueFault(APP_INTERFACE_ENGINEERING_ERROR_POLL, 0U);
                }
            }
        }
    }
    /* RESULT_PUBLISH待反馈时原核拒绝新样本；保留同一准备来源，NONE仍推进原截止，独立接收/故障/取消仍处理。 */
    if ((event.type == SAFETY_RUNTIME_EVENT_NONE) &&
        (s_engineering.pending_fault_code == 0U) && (s_engineering.cancel_pending == 0U) &&
        (s_engineering.runtime->pending_action != SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) &&
        (s_engineering.runtime->sensor_active != 0U) &&
        (now_ms < s_engineering.runtime->sample_deadline_ms) &&
        ((s_engineering.runtime->pending_action == SAFETY_RUNTIME_ACTION_NONE) ||
         (now_ms < s_engineering.runtime->pending_deadline_ms)) &&
        ((s_engineering.runtime->state == SAFETY_RUNTIME_STATE_SEARCHING) ||
         (s_engineering.runtime->state == SAFETY_RUNTIME_STATE_TRACKING) ||
         (s_engineering.runtime->state == SAFETY_RUNTIME_STATE_STOPPING_FOR_REVERSAL) ||
         (s_engineering.runtime->state == SAFETY_RUNTIME_STATE_STOPPING_FOR_STABILITY)) &&
         (AppInterfaceEngineering_CheckConfig() != 0U)) {
        sample_requested_at = now_ms;
        uint64_t observed_at_ms = UINT64_MAX;
        s_engineering.last_port_result = s_engineering.ports.ReadSampleObserved(
            s_engineering.port_context, &s_engineering.activity, now_ms,
            &event.sample, &observed_at_ms);
        (void)AppInterfaceEngineering_RefreshActiveTime(&now_ms);
        if ((s_engineering.last_port_result == APP_INTERFACE_ENGINEERING_PORT_OK) &&
            ((observed_at_ms < sample_requested_at) || (observed_at_ms > now_ms))) {
            s_engineering.last_port_result = APP_INTERFACE_ENGINEERING_PORT_FAILED;
        }
        sample_requested_at = observed_at_ms;
        if (s_engineering.last_port_result == APP_INTERFACE_ENGINEERING_PORT_OK) {
            adjusted_age = (uint64_t)event.sample.data_age_ms + (now_ms - sample_requested_at);
            if (adjusted_age > UINT32_MAX) {
                AppInterfaceEngineering_QueueFault(APP_INTERFACE_ENGINEERING_ERROR_SAMPLE, 0U);
            } else {
                event.sample.data_age_ms = (uint32_t)adjusted_age;
                event.type = SAFETY_RUNTIME_EVENT_SAMPLE_READY;
            }
        } else {
            (void)memset(&event, 0, sizeof(event));
            if ((s_engineering.last_port_result != APP_INTERFACE_ENGINEERING_PORT_PENDING) &&
                (s_engineering.last_port_result != APP_INTERFACE_ENGINEERING_PORT_NOT_READY)) {
                AppInterfaceEngineering_QueueFault(APP_INTERFACE_ENGINEERING_ERROR_SAMPLE, 0U);
            }
        }
    }
    /* 样本读取也可能实际I/O；取消覆盖新样本，但不丢端口已经形成的真实完成回执。 */
    AppInterfaceEngineering_ObserveStop();
    if (s_engineering.pending_fault_code != 0U) {
        (void)memset(&event, 0, sizeof(event));
        event.type = SAFETY_RUNTIME_EVENT_EXTERNAL_FAULT;
        event.external_fault_code = s_engineering.pending_fault_code;
        s_engineering.pending_fault_code = 0U;
        restore_completion = 0U;
    } else if (s_engineering.cancel_pending != 0U && event.type != SAFETY_RUNTIME_EVENT_EXTERNAL_FAULT &&
        event.type != SAFETY_RUNTIME_EVENT_ACTION_COMPLETED && event.type != SAFETY_RUNTIME_EVENT_RESTORE_COMMITTED) {
        (void)memset(&event, 0, sizeof(event));
        event.type = SAFETY_RUNTIME_EVENT_CANCEL;
        s_engineering.cancel_pending = 0U;
    }
    if ((event.type != SAFETY_RUNTIME_EVENT_ACTION_COMPLETED) &&
        (event.type != SAFETY_RUNTIME_EVENT_RESTORE_COMMITTED)) {
        event.now_ms = now_ms;
    }
    if (AppInterfaceEngineering_Commit(&event, &action) != 0U) {
        if ((restore_completion != 0U) &&
            (s_engineering.runtime_result == SAFETY_RUNTIME_RESULT_OK) &&
            (s_engineering.runtime->state == SAFETY_RUNTIME_STATE_IDLE)) {
            AppInterfaceEngineering_ReleaseRestored();
        } else {
            AppInterfaceEngineering_BeginPending();
        }
    }
    s_engineering.busy = 0U;
    if (s_engineering.runtime->state == SAFETY_RUNTIME_STATE_FAULT_LOCKED) {
        return APP_INTERFACE_ENGINEERING_STEP_FAULT_LOCKED;
    }
    return (AppInterfaceEngineering_IsActive() != 0U) ?
           APP_INTERFACE_ENGINEERING_STEP_ACTIVE : APP_INTERFACE_ENGINEERING_STEP_IDLE;
}

/* 供真实端口在首次寄存器/线路访问前绑定当前活动，而不是信任占用标志。 */
AppInterfaceEngineeringPortResult AppInterfaceEngineering_CheckPortActivity(
    const AppInterfaceEngineeringActivity *activity)
{
    if ((AppInterfaceContext_IsThread() == 0U) ||
        (s_engineering.initialized == 0U) || (activity == NULL) ||
        (activity->owner != s_engineering.activity.owner) ||
        (activity->ticket != s_engineering.activity.ticket) ||
        (activity->generation != s_engineering.activity.generation) ||
        (AppInterfaceEngineering_IsTicket(activity) == 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    const uint8_t needs_config = (uint8_t)(
        (AppInterfaceEngineering_ActionNeedsConfig(s_engineering.pending_action.type) != 0U) ||
        ((s_engineering.pending_action.type == SAFETY_RUNTIME_ACTION_NONE) &&
         (AppInterfaceEngineering_IsMeasuring() != 0U)));
    if ((needs_config ? AppInterfaceEngineering_CheckConfig() :
         AppInterfaceEngineering_CheckAuthority()) == 0U) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 返回原核同一动作绝对窗口，不因轮询重新计时。 */
AppInterfaceEngineeringPortResult AppInterfaceEngineering_ReadActionWindow(
    const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action,
    uint64_t *out_issued_at_ms,
    uint64_t *out_deadline_ms)
{
    if (out_issued_at_ms != NULL) { *out_issued_at_ms = 0U; }
    if (out_deadline_ms != NULL) { *out_deadline_ms = 0U; }
    if ((out_issued_at_ms == NULL) || (out_deadline_ms == NULL) ||
        (action == NULL) ||
        (AppInterfaceEngineering_CheckPortActivity(activity) != APP_INTERFACE_ENGINEERING_PORT_OK)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if ((s_recovery.phase == RECOVERY_EXEC_RESTORE || s_recovery.phase == RECOVERY_EXEC_TRIP) &&
        action->action_id == s_engineering.pending_action.action_id && action->type == s_engineering.pending_action.type) {
        *out_issued_at_ms = s_recovery.phase == RECOVERY_EXEC_RESTORE ? s_recovery.issued_ms : s_recovery.containment.pending_started_ms;
        *out_deadline_ms = s_recovery.phase == RECOVERY_EXEC_RESTORE ? s_recovery.deadline_ms : s_recovery.containment.pending_deadline_ms;
        return *out_deadline_ms > *out_issued_at_ms ? APP_INTERFACE_ENGINEERING_PORT_OK : APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if ((action->action_id == 0U) ||
        (action->action_id != s_engineering.pending_action.action_id) ||
        (action->type != s_engineering.pending_action.type) ||
        (action->action_id != s_engineering.runtime->pending_action_id) ||
        (action->type != s_engineering.runtime->pending_action) ||
        (s_engineering.runtime->pending_deadline_ms <= s_engineering.runtime->pending_started_ms)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    *out_issued_at_ms = s_engineering.runtime->pending_started_ms;
    *out_deadline_ms = s_engineering.runtime->pending_deadline_ms;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 最终RAM发布禁止外部调用或失败路径；私有映像在持久提交前已预检，独立故障队列和禁止不被普通映像擦除。 */
static void AppInterfaceEngineering_PublishOrdinaryImage(void *context)
{
    AppInterfaceEngineeringPreparedImage *image = context;
    /* 新独立禁止到达时保留清理映像；普通发布成功也不能擦故障或实际票。 */
    if ((s_engineering.pending_fault_code != 0U) ||
        (s_engineering.authority_lost != 0U) ||
        (s_engineering.maintenance_failed != 0U) ||
        (image->recovery != 0U && (s_recovery.abort_requested != 0U || s_engineering.recovery_revoked != 0U))) {
        s_engineering.cleanup_required = 1U;
        image->prepared = 0U;
        image->published = 1U;
        return;
    }
    s_engineering.ports.PublishOrdinaryRam(s_engineering.port_context, &image->activity);
    *s_engineering.runtime = image->runtime;
    if (image->handover_cancel == 1U) { s_recovery.phase = RECOVERY_EXEC_COMMITTED; }
    if (image->recovery != 0U) {
        s_recovery.recovered_fault = s_recovery.first_fault;
        s_engineering.first_fault_code = 0U; s_engineering.first_fault_class = APP_INTERFACE_FAULT_UNKNOWN;
        s_recovery.phase = RECOVERY_EXEC_COMMITTED;
    }
    s_engineering.runtime_result = SAFETY_RUNTIME_RESULT_OK;
    s_engineering.last_now_ms = image->runtime.last_now_ms;
    (void)memset(&s_engineering.pending_action, 0, sizeof(s_engineering.pending_action));
    (void)memset(&s_engineering.pending_observation, 0, sizeof(s_engineering.pending_observation));
    s_engineering.begin_attempted = 0U;
    s_engineering.begin_submitted = 0U;
    s_engineering.ticket_valid = 0U;
    s_engineering.cleanup_required = (uint8_t)((s_engineering.pending_fault_code != 0U) ||
        (s_engineering.authority_lost != 0U) || (s_engineering.invalidation_requested != 0U));
    image->prepared = 0U;
    image->published = 1U;
}

/* CLOSED前准备不可变普通RAM映像，缺真实证明拒绝。 */
AppInterfaceEngineeringPortResult AppInterfaceEngineering_PrepareOrdinaryImage(
    const AppInterfaceEngineeringActivity *activity,
    uint64_t issued_at_ms, uint64_t deadline_ms,
    AppInterfaceEngineeringOrdinaryImage *out_image)
{
    SafetyRuntimeEvent event = {0};
    SafetyRuntimeAction action = {0};
    SafetyRuntimeTickObservation observation = {0};
    SafetyRuntime next = {0};
    uint64_t now_ms = 0U;
    const uint8_t restore_scope = (uint8_t)(s_recovery.phase == RECOVERY_EXEC_RESTORE);
    const uint8_t handover_cancel = (uint8_t)(restore_scope && s_recovery.handover_cancel == 1U);
    const uint8_t recovery = (uint8_t)(restore_scope && !handover_cancel);
    if (out_image != NULL) { (void)memset(out_image, 0, sizeof(*out_image)); }
    if ((out_image == NULL) || (s_engineering.busy == 0U) ||
        (s_engineering.pending_fault_code != 0U) ||
        (s_engineering.cancel_pending != 0U) ||
        (s_engineering.authority_lost != 0U) ||
        (s_engineering.invalidation_requested != 0U) ||
        (s_engineering.maintenance_failed != 0U) ||
        (AppInterfaceEngineering_CheckPortActivity(activity) != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        ((!restore_scope && s_engineering.runtime->state != SAFETY_RUNTIME_STATE_EXITING) ||
         (handover_cancel && (s_engineering.runtime->state != SAFETY_RUNTIME_STATE_IDLE ||
          s_engineering.runtime->pending_action != SAFETY_RUNTIME_ACTION_NONE || s_recovery.silence_confirmed != 1U ||
          s_recovery.abort_requested != 0U || s_engineering.recovery_revoked != 0U)) ||
         (recovery && (s_engineering.runtime->state != SAFETY_RUNTIME_STATE_FAULT_LOCKED ||
          s_engineering.runtime->pending_action != SAFETY_RUNTIME_ACTION_NONE || s_recovery.abort_requested != 0U ||
          s_engineering.recovery_revoked != 0U))) ||
        (s_engineering.pending_action.type != SAFETY_RUNTIME_ACTION_RESTORE_READY) ||
        (s_engineering.pending_action.action_id == 0U) ||
        ((!restore_scope && ((s_engineering.pending_action.action_id != s_engineering.runtime->pending_action_id) ||
          (issued_at_ms != s_engineering.runtime->pending_started_ms) ||
          (deadline_ms != s_engineering.runtime->pending_deadline_ms))) ||
         (restore_scope && ((s_engineering.pending_action.action_id != s_recovery.action_id) ||
          (issued_at_ms != s_recovery.issued_ms) || (deadline_ms != s_recovery.deadline_ms)))) ||
        (s_ordinary_image.generation == UINT64_MAX) ||
        (AppInterfaceEngineering_ReadTime(&now_ms) == 0U) ||
        (now_ms < issued_at_ms) || (now_ms >= deadline_ms)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if (s_engineering.ports.PrepareOrdinaryRam(s_engineering.port_context, activity) !=
        APP_INTERFACE_ENGINEERING_PORT_OK) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if (restore_scope) {
        SafetyRuntime idle = {0};
        (void)SafetyRuntime_Init(&idle);
        event.type = SAFETY_RUNTIME_EVENT_NONE; event.now_ms = now_ms;
        if (SafetyRuntime_TickObserved(&idle, &event, &next, &action, &observation) != SAFETY_RUNTIME_RESULT_OK) {
            return APP_INTERFACE_ENGINEERING_PORT_FAILED;
        }
    } else {
    event.type = SAFETY_RUNTIME_EVENT_RESTORE_COMMITTED;
    event.action_id = s_engineering.pending_action.action_id;
    event.now_ms = now_ms;
    if ((SafetyRuntime_TickObserved(s_engineering.runtime, &event, &next,
                                   &action, &observation) != SAFETY_RUNTIME_RESULT_OK) ||
        (next.state != SAFETY_RUNTIME_STATE_IDLE) ||
        (next.pending_action != SAFETY_RUNTIME_ACTION_NONE) ||
        (action.type != SAFETY_RUNTIME_ACTION_NONE)) {
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    }
    s_ordinary_image.recovery = recovery;
    s_ordinary_image.handover_cancel = handover_cancel;
    s_ordinary_image.runtime = next;
    s_ordinary_image.activity = *activity;
    s_ordinary_image.issued_at_ms = issued_at_ms;
    s_ordinary_image.deadline_ms = deadline_ms;
    s_ordinary_image.action_id = s_engineering.pending_action.action_id;
    s_ordinary_image.generation++;
    s_ordinary_image.published = 0U;
    s_ordinary_image.prepared = 1U;
    out_image->Publish = AppInterfaceEngineering_PublishOrdinaryImage;
    out_image->context = &s_ordinary_image;
    out_image->generation = s_ordinary_image.generation;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 最终栅栏只作纯RAM核验；真实时钟截止、硬件禁止和不可变持有权另由协调器负责。 */
uint8_t AppInterfaceEngineering_CheckOrdinaryImage(
    const AppInterfaceEngineeringOrdinaryImage *image,
    const AppInterfaceEngineeringActivity *activity, uint32_t action_id)
{
    return (uint8_t)((image != NULL) && (activity != NULL) &&
        (image->Publish == AppInterfaceEngineering_PublishOrdinaryImage) &&
        (image->context == &s_ordinary_image) &&
        (image->generation == s_ordinary_image.generation) &&
        (s_ordinary_image.prepared == 1U) && (s_ordinary_image.published == 0U) &&
        (s_engineering.busy == 1U) && (s_engineering.ticket_valid == 1U) &&
        (s_engineering.pending_fault_code == 0U) && (s_engineering.cancel_pending == 0U) &&
        (s_engineering.authority_lost == 0U) && (s_engineering.invalidation_requested == 0U) &&
        (s_engineering.maintenance_failed == 0U) &&
        (activity->owner == s_ordinary_image.activity.owner) &&
        (activity->ticket == s_ordinary_image.activity.ticket) &&
        (activity->generation == s_ordinary_image.activity.generation) &&
        (activity->owner == s_engineering.activity.owner) &&
        (activity->ticket == s_engineering.activity.ticket) &&
        (activity->generation == s_engineering.activity.generation) &&
        (action_id == s_ordinary_image.action_id) &&
        (s_engineering.pending_action.action_id == action_id) &&
        (s_engineering.pending_action.type == SAFETY_RUNTIME_ACTION_RESTORE_READY) &&
        (((s_ordinary_image.recovery == 0U) && (s_ordinary_image.handover_cancel == 0U) &&
          (s_engineering.runtime->state == SAFETY_RUNTIME_STATE_EXITING) &&
          (s_engineering.runtime->pending_action == SAFETY_RUNTIME_ACTION_RESTORE_READY) &&
          (s_engineering.runtime->pending_action_id == action_id) &&
          (s_engineering.runtime->pending_started_ms == s_ordinary_image.issued_at_ms) &&
          (s_engineering.runtime->pending_deadline_ms == s_ordinary_image.deadline_ms)) ||
         ((s_ordinary_image.handover_cancel == 1U) && (s_recovery.handover_cancel == 1U) &&
          (s_recovery.phase == RECOVERY_EXEC_RESTORE) && (s_recovery.silence_confirmed == 1U) &&
          (s_engineering.runtime->state == SAFETY_RUNTIME_STATE_IDLE) &&
          (s_engineering.runtime->pending_action == SAFETY_RUNTIME_ACTION_NONE) &&
          (s_recovery.abort_requested == 0U) && (s_engineering.recovery_revoked == 0U) &&
          (s_recovery.action_id == action_id) && (s_recovery.issued_ms == s_ordinary_image.issued_at_ms) &&
          (s_recovery.deadline_ms == s_ordinary_image.deadline_ms)) ||
         ((s_ordinary_image.recovery == 1U) && (s_recovery.phase == RECOVERY_EXEC_RESTORE) &&
          (s_engineering.runtime->state == SAFETY_RUNTIME_STATE_FAULT_LOCKED) &&
          (s_engineering.runtime->pending_action == SAFETY_RUNTIME_ACTION_NONE) &&
          (s_recovery.abort_requested == 0U) && (s_engineering.recovery_revoked == 0U) &&
          (s_recovery.action_id == action_id) && (s_recovery.issued_ms == s_ordinary_image.issued_at_ms) &&
          (s_recovery.deadline_ms == s_ordinary_image.deadline_ms))));
}

/* 最终临界区记录新独立故障，不执行I/O或清旧债务。 */
void AppInterfaceEngineering_NoteFinalCleanupFault(uint32_t fault_code)
{
    AppInterfaceEngineering_QueueFault(APP_INTERFACE_ENGINEERING_ERROR_EXTERNAL_FAULT, fault_code);
}

/* 此见证只表示到达唯一最终RAM发布点；独立禁止胜出时也可见保留清理映像，不等于普通恢复成功。 */
uint8_t AppInterfaceEngineering_HasPublishedOrdinaryImage(
    const AppInterfaceEngineeringActivity *activity, uint32_t action_id)
{
    return (uint8_t)((activity != NULL) && (s_ordinary_image.published == 1U) &&
        (action_id == s_ordinary_image.action_id) &&
        (activity->owner == s_ordinary_image.activity.owner) &&
        (activity->ticket == s_ordinary_image.activity.ticket) &&
        (activity->generation == s_ordinary_image.activity.generation));
}

/* 只读值快照；不把占用普通分流的逻辑状态伪装成有效硬件票。 */
uint8_t AppInterfaceEngineering_Readback(AppInterfaceEngineeringReadback *out_readback)
{
    if (out_readback == NULL) {
        return 0U;
    }
    (void)memset(out_readback, 0, sizeof(*out_readback));
    if ((AppInterfaceContext_IsThread() == 0U) ||
        (s_engineering.initialized == 0U) || (s_engineering.busy != 0U)) {
        return 0U;
    }
    out_readback->state = s_engineering.runtime->state;
    out_readback->fault_reason = s_engineering.runtime->fault_reason;
    out_readback->runtime_result = s_engineering.runtime_result;
    out_readback->last_error = s_engineering.last_error;
    out_readback->last_port_result = s_engineering.last_port_result;
    out_readback->pending_action = s_engineering.pending_action;
    out_readback->activity = s_engineering.activity;
    out_readback->last_now_ms = s_engineering.last_now_ms;
    out_readback->first_fault_code = s_engineering.first_fault_code;
    out_readback->last_action_id = AppInterfaceEngineering_LastAssignedActionId();
    out_readback->recovered_fault_code = s_recovery.recovered_fault;
    out_readback->fault_class = AppInterfaceEngineering_ClassifyFault();
    out_readback->active = AppInterfaceEngineering_IsActive();
    out_readback->activity_held = out_readback->active;
    out_readback->ticket_valid = s_engineering.ticket_valid;
    out_readback->authority_lost = s_engineering.authority_lost;
    out_readback->cleanup_required = s_engineering.cleanup_required;
    out_readback->begin_attempted = s_engineering.begin_attempted;
    out_readback->begin_submitted = s_engineering.begin_submitted;
    out_readback->maintenance_failed = s_engineering.maintenance_failed;
    return 1U;
}
