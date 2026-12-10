/* 独立Debug实际输出后端；准备不操作SPI/GPIO。 */
#include "app_interface_board_output.h"
#include "../../../../Services/Safety/Internal/Port/safety_board_output_driver_internal.h"

#include "ad5421.h"
#include "app_interface_board_coordinator.h"
#include "Relay/relay_output.h"
#include "Safety/Internal/Port/safety_output_access_internal.h"
#include "Protocols/SensorSafe/Profiles/sensor_safe_profile_dm4.h"
#include "Protocols/SensorSafe/Profiles/sensor_safe_profile.h"
#include <string.h>

#define BOARD_OUTPUT_ERROR_STATE UINT32_C(0x424F0001)
#define BOARD_OUTPUT_ERROR_PATH UINT32_C(0x424F0002)
#define BOARD_OUTPUT_ERROR_MAINTENANCE_TIME UINT32_C(0x424F0003)
#define BOARD_OUTPUT_ERROR_MAINTENANCE_AUTHORITY UINT32_C(0x424F0004)
#define BOARD_OUTPUT_ERROR_MAINTENANCE_DIAGNOSTIC UINT32_C(0x424F0005)

static uint8_t BoardOutput_SameHandover(const AppInterfaceOwnerHandoverIdentity *left,
    const AppInterfaceOwnerHandoverIdentity *right);

/* 只核当前关门预约RAM身份，不借测量权限。 */
static uint8_t BoardOutput_CheckHandoverRam(const AppInterfaceBoardOutput *context)
{
    const AppInterfaceOwner *owner = context->resource_owner;
    return (uint8_t)((owner != NULL) && (owner->initialized == 1U) &&
        (context->handover_held == 1U) && (owner->config.domain == APP_INTERFACE_OWNER_BOARD) &&
        (owner->first_fault_code == 0U) && (owner->phase != APP_INTERFACE_OWNER_FAULT_LOCKED) &&
        (owner->handover_phase == APP_INTERFACE_OWNER_HANDOVER_GATES_CLOSED) &&
        BoardOutput_SameHandover(&context->resource_handover, &owner->handover) &&
        (context->last_now_ms >= context->resource_handover.reserved_at_ms) &&
        (context->last_now_ms < context->resource_handover.deadline_ms));
}

/* 保留当前首维护错误并锁存，失败不能静默丢失。 */
static AppInterfaceEngineeringPortResult BoardOutput_MaintenanceFail(
    AppInterfaceBoardOutput *context, uint32_t error)
{
    if (context->maintenance.fault_latched == 0U) { context->maintenance.latched_error = error; }
    if (context->maintenance.first_error == 0U) {
        context->maintenance.first_error = error;
    }
    if (context->last_raw_error == 0U) { context->last_raw_error = error; }
    context->maintenance.fault_latched = 1U;
    context->maintenance.recovery_eligible = 0U;
    context->maintenance.in_flight = 0U;
    return APP_INTERFACE_ENGINEERING_PORT_FAILED;
}

/* 按实际保护起点启用既有通信周期，不续旧窗口。 */
static uint8_t BoardOutput_ArmMaintenance(AppInterfaceBoardOutput *context,
    uint64_t protection_epoch_ms)
{
    uint64_t due;
    if (context->maintenance.armed != 0U) { return 1U; }
    if ((context->maintenance.fault_latched != 0U) ||
        (protection_epoch_ms > UINT64_MAX - context->config.ao_maintenance_period_ms)) {
        (void)BoardOutput_MaintenanceFail(context, BOARD_OUTPUT_ERROR_MAINTENANCE_TIME);
        return 0U;
    }
    due = protection_epoch_ms + context->config.ao_maintenance_period_ms;
    if (due > UINT64_MAX - context->config.io_budget_ms) {
        (void)BoardOutput_MaintenanceFail(context, BOARD_OUTPUT_ERROR_MAINTENANCE_TIME);
        return 0U;
    }
    context->maintenance.protection_epoch_ms = protection_epoch_ms;
    context->maintenance.due_at_ms = due;
    context->maintenance.deadline_ms = due + context->config.io_budget_ms;
    context->maintenance.armed = 1U;
    context->maintenance.handed_off = 0U;
    return 1U;
}

/* 返回实际I/O结果及原始错误，不吞底层原因。 */
static AppInterfaceOutputIoResult BoardOutput_Io(AppInterfaceBoardOutput *context,
    AppInterfaceEngineeringPortResult result, uint32_t error)
{
    AppInterfaceOutputIoResult value;
    value.result = result;
    value.raw_error = error;
    if ((context != NULL) && (error != 0U) && (context->last_raw_error == 0U)) {
        context->last_raw_error = error;
    }
    return value;
}

/* 比较完整活动身份，拒绝跨票输出事实。 */
static uint8_t BoardOutput_SameActivity(const AppInterfaceEngineeringActivity *left,
    const AppInterfaceEngineeringActivity *right)
{
    return (uint8_t)((left != NULL) && (right != NULL) &&
        AppInterfaceEngineering_SameActivity(left, right) && (left->owner != NULL) &&
        (left->ticket != 0U) && (left->generation != 0U));
}

/* 区分TRIP等收容动作，不能扩大为测量权限。 */
static uint8_t BoardOutput_Containment(SafetyRuntimeActionType type)
{
    return (uint8_t)((type == SAFETY_RUNTIME_ACTION_TRIP) ||
        (type == SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE) ||
        (type == SAFETY_RUNTIME_ACTION_MOTION_STOP) ||
        (type == SAFETY_RUNTIME_ACTION_SENSOR_STOP));
}

/* 复核本次明确配置的Profile；活动、输出路径和反馈核验仍由原owner执行。 */
static uint8_t BoardOutput_Admitted(void)
{
    const SensorSafeProfileKey key = {SENSOR_SAFE_DM4_SENSOR_TYPE,
        SENSOR_SAFE_DM4_PROFILE_ID, SENSOR_SAFE_DM4_PROFILE_VERSION,
        SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER};
    const SensorSafeProfileContract *contract = NULL;
    return (uint8_t)(AppInterfaceBoardCoordinator_LookupProfile(&key, &contract) == SENSOR_SAFE_OK);
}

/* 读原单调时钟，失败或回退不创造有效采集时刻。 */
static uint8_t BoardOutput_Clock(void *provider, uint64_t *now_ms)
{
    AppInterfaceBoardOutput *context = (AppInterfaceBoardOutput *)provider;
    if ((context == NULL) || (now_ms == NULL) || (context->initialized != 1U) ||
        (context->config.Clock(context->config.clock_context, now_ms) != 1U) ||
        (*now_ms == UINT64_MAX) || (*now_ms < context->last_now_ms)) { return 0U; }
    context->last_now_ms = *now_ms;
    return 1U;
}

/*
 * 函数用途：确认板级输出的时钟包装器仍使用装配要求的同一单调时钟。
 * 调用场景：工程端口装配前核对，不读时钟、不访问硬件、不授票。
 * 关键约束：只识别本模块的包装器及已初始化的输出上下文。
 */
uint8_t AppInterfaceBoardOutput_UsesClock(const AppInterfaceOutputPortOps *ops,
    const void *provider, AppInterfaceEngineeringClockFn clock)
{
    const AppInterfaceBoardOutput *context = (const AppInterfaceBoardOutput *)provider;

    return (uint8_t)((ops != NULL) && (ops->Clock == BoardOutput_Clock) &&
        (context != NULL) && (context->initialized == 1U) && (clock != NULL) &&
        (context->config.Clock == clock));
}

/* BSP I/O与恢复事实共用纯RAM核权；不经Owner_Check/ReadFacts递归回自身。 */
static uint8_t BoardOutput_CheckRam(void *provider,
    const SafetyBoardOutputIoRequest *request)
{
    AppInterfaceBoardOutput *context = (AppInterfaceBoardOutput *)provider;
    AppInterfaceEngineeringPortResult result;
    uint8_t containment;
    if ((context == NULL) || (request == NULL) || (context->held != 1U) ||
        (request->owner != context) ||
        (request->ticket != context->authority.ticket) ||
        (request->generation != context->generation)) { return 0U; }
    if (request->scope == SAFETY_BOARD_OUTPUT_IO_RECOVERY_READ) {
        return (uint8_t)((context->recovery_read_active == 1U) && (request->containment == 1U) &&
            (request->action_id == UINT32_MAX) && (request->maintenance_sequence == context->recovery_nonce) &&
            (request->issued_at_ms == context->recovery_issued_ms) &&
            (request->deadline_ms <= context->recovery_deadline_ms) &&
            AppInterfaceBoardCoordinator_CheckRecoveryRead(&context->activity, context->recovery_nonce,
                context->recovery_issued_ms, context->recovery_deadline_ms));
    }
    if (request->scope == SAFETY_BOARD_OUTPUT_IO_AO_MAINTENANCE) {
        if ((context->maintenance.armed != 1U) ||
            (context->maintenance.in_flight != 1U) ||
            (context->maintenance.fault_latched != 0U) ||
            (request->action_id != 0U) || (request->maintenance_sequence == 0U) ||
            (request->maintenance_sequence != context->maintenance.sequence) ||
            (request->issued_at_ms != context->maintenance.due_at_ms) ||
            (request->deadline_ms != context->maintenance.deadline_ms) ||
            (request->containment != context->maintenance_containment)) { return 0U; }
        if (context->maintenance_handover != 0U) {
            return (uint8_t)((request->containment == 1U) && BoardOutput_CheckHandoverRam(context));
        }
        result = (request->containment != 0U) ?
            context->config.CheckContainment(context->config.activity_context, &context->activity) :
            context->config.CheckActivity(context->config.activity_context, &context->activity);
        return (uint8_t)(result == APP_INTERFACE_ENGINEERING_PORT_OK);
    }
    if ((request->scope != SAFETY_BOARD_OUTPUT_IO_ACTION) ||
        ((context->resource_owner != NULL) && (context->resource_owner->grant_in_progress != 0U)) ||
        (context->action_present != 1U) ||
        (request->action_id != context->action.action_id) ||
        (request->issued_at_ms != context->issued_at_ms) ||
        (request->deadline_ms > context->deadline_ms)) { return 0U; }
    containment = BoardOutput_Containment(context->action.type);
    if (request->containment != containment) { return 0U; }
    result = (containment != 0U) ?
        context->config.CheckContainment(context->config.activity_context, &context->activity) :
        context->config.CheckActivity(context->config.activity_context, &context->activity);
    return (uint8_t)(result == APP_INTERFACE_ENGINEERING_PORT_OK);
}

/* 只在原持有权和I/O窗口仍可信时保留已诊断外设故障来源；时钟、所有权或未知故障继续锁存。 */
static AppInterfaceEngineeringPortResult BoardOutput_DiagnosedAoFailure(
    AppInterfaceBoardOutput *context, const SafetyBoardOutputIoRequest *request, uint32_t error)
{
    uint64_t now_ms = 0U;
    const uint8_t eligible = (uint8_t)(context->maintenance_handover == 0U &&
        (context->maintenance.fault_latched == 0U || context->maintenance.recovery_eligible == 1U) &&
        (error == AD5421_SPI_TRANSFER_ERROR || error == AD5421_READBACK_ERROR ||
         error == BOARD_OUTPUT_ERROR_MAINTENANCE_DIAGNOSTIC) &&
        BoardOutput_Clock(context, &now_ms) == 1U && now_ms >= request->issued_at_ms &&
        now_ms < request->deadline_ms && BoardOutput_CheckRam(context, request) == 1U);
    (void)BoardOutput_MaintenanceFail(context, error);
    if (eligible == 1U) {
        context->maintenance.recovery_eligible = 1U;
        AppInterfaceEngineering_ReportOutputFault(APP_INTERFACE_FAULT_AO_FEEDBACK, error);
        AppInterfaceEngineering_ReportAoMaintenanceFault(&context->activity, error);
    }
    return APP_INTERFACE_ENGINEERING_PORT_FAILED;
}

/* 实际I/O前绑定原动作/权限和绝对窗口。 */
static uint8_t BoardOutput_Request(AppInterfaceBoardOutput *context,
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action,
    const AppInterfaceOutputAuthority *authority, SafetyBoardOutputIoRequest *request)
{
    uint64_t now_ms = 0U;
    if ((context == NULL) || (request == NULL) || (action == NULL) ||
        (authority == NULL) || (BoardOutput_Admitted() == 0U) ||
        !BoardOutput_SameActivity(activity, &context->activity) ||
        (context->held != 1U) || (context->action_present != 1U) ||
        (action->type != context->action.type) ||
        (action->action_id != context->action.action_id) ||
        (authority->owner != context) || (authority->ticket != context->authority.ticket) ||
        (authority->generation != context->generation) ||
        (authority->resource_mask != context->authority.resource_mask) ||
        (BoardOutput_Clock(context, &now_ms) != 1U) ||
        (now_ms < context->issued_at_ms) || (now_ms >= context->deadline_ms)) { return 0U; }
    (void)memset(request, 0, sizeof(*request));
    request->owner = context;
    request->ticket = authority->ticket;
    request->generation = authority->generation;
    request->action_id = action->action_id;
    request->scope = SAFETY_BOARD_OUTPUT_IO_ACTION;
    request->issued_at_ms = context->issued_at_ms;
    request->containment = BoardOutput_Containment(action->type);
    request->deadline_ms = context->deadline_ms;
    if ((context->deadline_ms - now_ms) > context->config.io_budget_ms) {
        request->deadline_ms = now_ms + context->config.io_budget_ms;
    }
    return BoardOutput_CheckRam(context, request);
}

/* 记录实际完成时间与递增序号，不把请求当完成。 */
static uint8_t BoardOutput_Fact(AppInterfaceBoardOutput *context,
    uint64_t captured_at_ms, AppInterfaceOutputFact *fact)
{
    if (context->fact_sequence == UINT64_MAX) { return 0U; }
    (void)memset(fact, 0, sizeof(*fact));
    fact->activity_generation = context->activity.generation;
    fact->authority_generation = context->generation;
    fact->action_id = context->action.action_id;
    fact->captured_at_ms = captured_at_ms;
    fact->sample_sequence = ++context->fact_sequence;
    return 1U;
}

/* SPI成功不代表安装资格；原生路线须显式投运owner/代次，缺资格保持禁用。 */
static uint8_t BoardOutput_AoPathQualified(const AppInterfaceBoardOutput *context)
{
    return (uint8_t)(context != NULL && context->config.qualification_owner != NULL &&
        context->config.qualification_generation != 0U &&
        context->config.qualification_generation != UINT32_MAX &&
        (context->config.ReadAoPath != NULL || context->config.ad5421_diagnostic_path_qualified == 1U));
}

/* 读取新诊断和已提供路径资格，端子实测单独标识。 */
static AppInterfaceEngineeringPortResult BoardOutput_ReadPathFact(AppInterfaceBoardOutput *context,
    const AppInterfaceEngineeringActivity *activity, uint32_t action_id,
    const SafetyBoardAoDiagnostic *diagnostic, AppInterfaceBoardAoPathFact *path)
{
    AppInterfaceOutputFact fact = {0};
    (void)memset(path, 0, sizeof(*path));
    if (!BoardOutput_AoPathQualified(context)) { return APP_INTERFACE_ENGINEERING_PORT_NOT_READY; }
    if (context->config.ReadAoPath != NULL) {
        return context->config.ReadAoPath(context->config.qualification_context, activity, action_id, path);
    }
    /* 这里只证明实际诊断采集和提供的安装身份，不是ADC样本或端子电流实测证明。 */
    if (!BoardOutput_Fact(context, diagnostic->captured_at_ms, &fact)) {
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    path->owner = context->config.qualification_owner;
    path->qualification_generation = context->config.qualification_generation;
    path->activity_generation = activity->generation; path->action_id = action_id;
    path->captured_at_ms = diagnostic->captured_at_ms; path->sample_sequence = fact.sample_sequence;
    path->output_path_confirmed = 1U;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 核同一活动/动作的真实成功AO写入，不认目标缓存。 */
static uint8_t BoardOutput_SameAoWrite(const AppInterfaceBoardOutput *context,
    const AppInterfaceEngineeringActivity *activity, uint32_t action_id)
{
    return (uint8_t)(context->ao_write_confirmed == 1U &&
        BoardOutput_SameActivity(activity, &context->activity) &&
        context->ao_applied.activity_generation == activity->generation &&
        context->ao_applied.authority_generation == context->generation &&
        context->ao_applied.action_id == action_id);
}

/* 板级资格只绑定本次参与输出，未知 AO 状态仍拒绝。 */
uint8_t AppInterfaceBoardOutput_ParticipationQualified(const AppInterfaceBoardOutput *context,
    uint32_t relay_mask, SafetyAoParticipation ao)
{
    return (uint8_t)((context != NULL) &&
        ((relay_mask == 0U) || (context->config.four_relay_feedbacks_qualified == 1U)) &&
        ((ao == SAFETY_AO_PARTICIPATION_DISABLED) ||
         ((ao == SAFETY_AO_PARTICIPATION_ENABLED) && BoardOutput_AoPathQualified(context))));
}

/* 签当前动作的有限输出权；全关闭时只签同票同窗的结果流程。 */
static AppInterfaceOutputIoResult BoardOutput_CaptureAuthority(void *provider,
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action,
    uint32_t required, AppInterfaceOutputAuthority *authority)
{
    AppInterfaceBoardOutput *context = (AppInterfaceBoardOutput *)provider;
    uint64_t issued = 0U, deadline = 0U;
    if (authority != NULL) { (void)memset(authority, 0, sizeof(*authority)); }
    if ((context == NULL) || (authority == NULL) || (action == NULL) ||
        ((required & ~(APP_INTERFACE_OUTPUT_RIGHT_AO | APP_INTERFACE_OUTPUT_RIGHT_RELAYS)) != 0U) ||
        (context->held != 1U) || (BoardOutput_Admitted() == 0U) ||
        !BoardOutput_SameActivity(activity, &context->activity) ||
        !AppInterfaceBoardOutput_ParticipationQualified(context,
            required & APP_INTERFACE_OUTPUT_RIGHT_RELAYS,
            ((required & APP_INTERFACE_OUTPUT_RIGHT_AO) != 0U) ?
            SAFETY_AO_PARTICIPATION_ENABLED : SAFETY_AO_PARTICIPATION_DISABLED) ||
        (AppInterfaceEngineering_ReadActionWindow(activity, action, &issued, &deadline) !=
            APP_INTERFACE_ENGINEERING_PORT_OK)) {
        return BoardOutput_Io(context, APP_INTERFACE_ENGINEERING_PORT_NOT_READY, 0U);
    }
    context->action = *action;
    context->action_present = 1U;
    context->issued_at_ms = issued;
    context->deadline_ms = deadline;
    context->authority.resource_mask = required |
        ((context->maintenance.armed != 0U) ? APP_INTERFACE_OUTPUT_RIGHT_AO : 0U);
    *authority = context->authority;
    return BoardOutput_Io(context, APP_INTERFACE_ENGINEERING_PORT_OK, 0U);
}

/* 每次I/O重核输出票与动作，不复用已撤销授权。 */
static AppInterfaceOutputIoResult BoardOutput_CheckAuthority(void *provider,
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action,
    const AppInterfaceOutputAuthority *authority)
{
    AppInterfaceBoardOutput *context = (AppInterfaceBoardOutput *)provider;
    SafetyBoardOutputIoRequest request;
    return BoardOutput_Io(context, BoardOutput_Request(context, activity, action,
        authority, &request) ? APP_INTERFACE_ENGINEERING_PORT_OK :
        APP_INTERFACE_ENGINEERING_PORT_NOT_READY, 0U);
}

/* 线程内按原AD5421接口写电流，成功才形成写入事实。 */
static AppInterfaceOutputIoResult BoardOutput_WriteAo(void *provider,
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action,
    const AppInterfaceOutputAuthority *authority, uint32_t current,
    AppInterfaceOutputFact *applied)
{
    AppInterfaceBoardOutput *context = (AppInterfaceBoardOutput *)provider;
    SafetyBoardOutputIoRequest request;
    uint64_t captured = 0U;
    uint64_t write_started_at_ms;
    uint32_t error;
    if (applied != NULL) { (void)memset(applied, 0, sizeof(*applied)); }
    if ((applied == NULL) || !BoardOutput_Request(context, activity, action, authority, &request) ||
        ((authority->resource_mask & APP_INTERFACE_OUTPUT_RIGHT_AO) == 0U)) {
        return BoardOutput_Io(context, APP_INTERFACE_ENGINEERING_PORT_NOT_READY, 0U);
    }
    context->ao_write_confirmed = 0U;
    write_started_at_ms = context->last_now_ms;
    if ((context->maintenance.fault_latched == 0U) && (context->maintenance.armed != 0U) &&
        (write_started_at_ms >= context->maintenance.deadline_ms)) {
        (void)BoardOutput_MaintenanceFail(context, BOARD_OUTPUT_ERROR_MAINTENANCE_TIME);
    }
    if ((context->maintenance.fault_latched != 0U) &&
        ((action->type != SAFETY_RUNTIME_ACTION_TRIP) ||
         (current != SAFETY_AO_OUTPUT_FAULT_CURRENT_MA_X1000))) {
        return BoardOutput_Io(context, APP_INTERFACE_ENGINEERING_PORT_FAILED,
            context->maintenance.first_error);
    }
    /* CONTROL可能开始操作就保留保护义务；后续SPI失败也不撤销，后续写入不重置保护起点。 */
    if ((context->maintenance.fault_latched == 0U) &&
        !BoardOutput_ArmMaintenance(context, write_started_at_ms)) {
        return BoardOutput_Io(context, APP_INTERFACE_ENGINEERING_PORT_FAILED,
            context->maintenance.first_error);
    }
    context->ao_was_enabled = 1U;
    error = AD5421_SafetyWriteCurrent(&request, current, &captured);
    if (error != 0U) {
        (void)BoardOutput_DiagnosedAoFailure(context, &request, error);
        return BoardOutput_Io(context, APP_INTERFACE_ENGINEERING_PORT_FAILED, error);
    }
    if (!BoardOutput_Fact(context, captured, applied)) {
        return BoardOutput_Io(context, APP_INTERFACE_ENGINEERING_PORT_FAILED, BOARD_OUTPUT_ERROR_STATE);
    }
    context->ao_applied = *applied;
    context->ao_written_current_mA_x1000 = current;
    context->ao_write_confirmed = 1U;
    context->ao_was_enabled = 1U;
    context->protection_disabled = 0U;
    return BoardOutput_Io(context, APP_INTERFACE_ENGINEERING_PORT_OK, 0U);
}

/* 线程内按原继电器接口执行目标，失败保留真实原因。 */
static AppInterfaceOutputIoResult BoardOutput_WriteRelays(void *provider,
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action,
    const AppInterfaceOutputAuthority *authority, const SafetyOutputTargets *targets,
    AppInterfaceOutputFact *applied)
{
    AppInterfaceBoardOutput *context = (AppInterfaceBoardOutput *)provider;
    SafetyBoardOutputIoRequest request;
    uint64_t captured = 0U;
    uint32_t mask = 0U, channel, error, participating;
    if (applied != NULL) { (void)memset(applied, 0, sizeof(*applied)); }
    if ((targets == NULL) || (applied == NULL) ||
        !BoardOutput_Request(context, activity, action, authority, &request)) {
        return BoardOutput_Io(context, APP_INTERFACE_ENGINEERING_PORT_NOT_READY, 0U);
    }
    participating = SafetyOutputTargets_RelayMask(targets);
    context->relay_participating_mask = 0U;
    if ((participating != 0U) &&
        (((authority->resource_mask & APP_INTERFACE_OUTPUT_RIGHT_RELAYS) == 0U) ||
         (context->config.four_relay_feedbacks_qualified != 1U))) {
        return BoardOutput_Io(context, APP_INTERFACE_ENGINEERING_PORT_NOT_READY, 0U);
    }
    for (channel = 0U; channel < SAFETY_OUTPUT_TARGETS_RELAY_COUNT; channel++) {
        if ((participating & (1UL << channel)) == 0U) { continue; }
        if (targets->relay[channel].target == SAFETY_RELAY_OUTPUT_TARGET_CLOSED_NO_ALARM) {
            mask |= 1UL << channel;
        } else if (targets->relay[channel].target != SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM) {
            return BoardOutput_Io(context, APP_INTERFACE_ENGINEERING_PORT_FAILED, BOARD_OUTPUT_ERROR_STATE);
        }
    }
    if (participating != 0U) {
        error = RelayOutput_SafetyWriteMask(&request, participating, mask, &captured);
        if (error != 0U) { return BoardOutput_Io(context, APP_INTERFACE_ENGINEERING_PORT_FAILED, error); }
    }
    /* 即使继电器全关，也要结清实际继承的 AO 保护。 */
    if ((targets->ao_participation == SAFETY_AO_PARTICIPATION_DISABLED) &&
        (context->ao_was_enabled != 0U) && (context->protection_disabled == 0U)) {
        if ((authority->resource_mask & APP_INTERFACE_OUTPUT_RIGHT_AO) == 0U) {
            (void)BoardOutput_MaintenanceFail(context, BOARD_OUTPUT_ERROR_MAINTENANCE_AUTHORITY);
            return BoardOutput_Io(context, APP_INTERFACE_ENGINEERING_PORT_FAILED, BOARD_OUTPUT_ERROR_STATE);
        }
        if (!BoardOutput_Request(context, activity, action, authority, &request)) {
            (void)BoardOutput_MaintenanceFail(context, BOARD_OUTPUT_ERROR_MAINTENANCE_AUTHORITY);
            return BoardOutput_Io(context, APP_INTERFACE_ENGINEERING_PORT_NOT_READY, 0U);
        }
        error = AD5421_SafetyDisableProtection(&request);
        if (error != 0U) {
            (void)BoardOutput_MaintenanceFail(context, error);
            return BoardOutput_Io(context, APP_INTERFACE_ENGINEERING_PORT_FAILED, error);
        }
        context->protection_disabled = 1U;
        context->maintenance.armed = 0U;
    }
    if ((participating != 0U) && !BoardOutput_Fact(context, captured, applied)) {
        return BoardOutput_Io(context, APP_INTERFACE_ENGINEERING_PORT_FAILED, BOARD_OUTPUT_ERROR_STATE);
    }
    context->relay_applied = *applied;
    context->relay_participating_mask = participating;
    return BoardOutput_Io(context, APP_INTERFACE_ENGINEERING_PORT_OK, 0U);
}

/* 读取新CONTROL/FAULT及路径事实，不把已写值当实测。 */
static AppInterfaceOutputIoResult BoardOutput_ReadAo(void *provider,
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action,
    const AppInterfaceOutputAuthority *authority, AppInterfaceOutputAoFeedback *feedback)
{
    AppInterfaceBoardOutput *context = (AppInterfaceBoardOutput *)provider;
    SafetyBoardOutputIoRequest request;
    SafetyBoardAoDiagnostic diagnostic = {0};
    AppInterfaceBoardAoPathFact path = {0};
    uint64_t now_ms = 0U;
    uint32_t error;
    AppInterfaceEngineeringPortResult result;
    if (feedback != NULL) { (void)memset(feedback, 0, sizeof(*feedback)); }
    if ((feedback == NULL) || !BoardOutput_Request(context, activity, action, authority, &request) ||
        !BoardOutput_AoPathQualified(context) ||
        !BoardOutput_SameAoWrite(context, activity, action->action_id)) {
        return BoardOutput_Io(context, APP_INTERFACE_ENGINEERING_PORT_NOT_READY, 0U);
    }
    error = AD5421_SafetyReadDiagnostic(&request, &diagnostic);
    if (error != 0U) { return BoardOutput_Io(context, APP_INTERFACE_ENGINEERING_PORT_FAILED, error); }
    result = BoardOutput_ReadPathFact(context, activity, action->action_id, &diagnostic, &path);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return BoardOutput_Io(context, result, 0U); }
    if (!BoardOutput_Request(context, activity, action, authority, &request) ||
        (BoardOutput_Clock(context, &now_ms) != 1U) ||
        (path.owner != context->config.qualification_owner) ||
        (path.qualification_generation != context->config.qualification_generation) ||
        (path.activity_generation != activity->generation) || (path.action_id != action->action_id) ||
        (path.output_path_confirmed != 1U) || (path.terminal_measurement_valid > 1U) ||
        (path.captured_at_ms > now_ms) || (diagnostic.captured_at_ms > now_ms) ||
        ((now_ms - path.captured_at_ms) > context->config.maximum_feedback_age_ms) ||
        ((now_ms - diagnostic.captured_at_ms) > context->config.maximum_feedback_age_ms)) {
        return BoardOutput_Io(context, APP_INTERFACE_ENGINEERING_PORT_FAILED, BOARD_OUTPUT_ERROR_PATH);
    }
    if ((path.sample_sequence <= context->last_path_sequence) ||
        (path.captured_at_ms <= context->ao_applied.captured_at_ms) ||
        (diagnostic.captured_at_ms <= context->ao_applied.captured_at_ms)) {
        return BoardOutput_Io(context, APP_INTERFACE_ENGINEERING_PORT_PENDING, 0U);
    }
    if (!BoardOutput_Fact(context, diagnostic.captured_at_ms, &feedback->fact)) {
        return BoardOutput_Io(context, APP_INTERFACE_ENGINEERING_PORT_FAILED, BOARD_OUTPUT_ERROR_STATE);
    }
    feedback->fault_register = diagnostic.fault_register;
    feedback->fault_flags = diagnostic.fault_flags;
    feedback->control_readback = diagnostic.control_register;
    feedback->control_verified = (uint8_t)(diagnostic.control_register == CUR_SPION_1S_READBACK_COMMAND);
    feedback->protection_1s_verified = feedback->control_verified;
    feedback->diagnostics_complete = 1U;
    feedback->output_path_confirmed = path.output_path_confirmed;
    feedback->current_write_confirmed = 1U;
    feedback->written_current_mA_x1000 = context->ao_written_current_mA_x1000;
    feedback->terminal_measurement_valid = path.terminal_measurement_valid;
    feedback->confirmed_current_mA_x1000 = (path.terminal_measurement_valid == 1U) ?
        path.confirmed_current_mA_x1000 : 0U;
    context->last_path_sequence = path.sample_sequence;
    return BoardOutput_Io(context, APP_INTERFACE_ENGINEERING_PORT_OK, 0U);
}

/* 读取实际四路反馈，稳定确认不能用命令触点替代。 */
static AppInterfaceOutputIoResult BoardOutput_ReadRelays(void *provider,
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action,
    const AppInterfaceOutputAuthority *authority, AppInterfaceOutputRelayFeedback *feedback)
{
    AppInterfaceBoardOutput *context = (AppInterfaceBoardOutput *)provider;
    SafetyBoardOutputIoRequest request;
    SafetyBoardRelayObservation observation = {0};
    uint32_t error;
    if (feedback != NULL) { (void)memset(feedback, 0, sizeof(*feedback)); }
    if ((feedback == NULL) || !BoardOutput_Request(context, activity, action, authority, &request) ||
        (context->config.four_relay_feedbacks_qualified != 1U) ||
        (context->relay_participating_mask == 0U) ||
        (context->relay_applied.action_id != action->action_id)) {
        return BoardOutput_Io(context, APP_INTERFACE_ENGINEERING_PORT_NOT_READY, 0U);
    }
    error = RelayOutput_SafetyReadFeedback(&request, context->relay_participating_mask, &observation);
    if (error != 0U) { return BoardOutput_Io(context, APP_INTERFACE_ENGINEERING_PORT_FAILED, error); }
    if (observation.captured_at_ms <= context->relay_applied.captured_at_ms) {
        return BoardOutput_Io(context, APP_INTERFACE_ENGINEERING_PORT_PENDING, 0U);
    }
    if (!BoardOutput_Fact(context, observation.captured_at_ms, &feedback->fact)) {
        return BoardOutput_Io(context, APP_INTERFACE_ENGINEERING_PORT_FAILED, BOARD_OUTPUT_ERROR_STATE);
    }
    feedback->nc_high_mask = observation.nc_high_mask;
    feedback->no_high_mask = observation.no_high_mask;
    feedback->available_mask = context->relay_participating_mask;
    return BoardOutput_Io(context, APP_INTERFACE_ENGINEERING_PORT_OK, 0U);
}

/* 一次性准备输出后端，只绑定配置不操作SPI/GPIO。 */
AppInterfaceEngineeringPortResult AppInterfaceBoardOutput_Prepare(
    AppInterfaceBoardOutput *context, const AppInterfaceBoardOutputConfig *config)
{
    SafetyBoardOutputIoOps io = {0};
    if ((context == NULL) || (config == NULL) || (context->initialized != 0U) ||
        (config->Clock == NULL) || (config->CheckActivity == NULL) ||
        (config->CheckContainment == NULL) || (config->maximum_feedback_age_ms == 0U) ||
        (config->relay_stable_ms == 0U) || (config->io_budget_ms < 40U) ||
        (config->io_budget_ms > 1000U)) { return APP_INTERFACE_ENGINEERING_PORT_NOT_READY; }
    context->config = *config;
    if (context->config.ao_maintenance_period_ms == 0U) {
        context->config.ao_maintenance_period_ms = APP_INTERFACE_BOARD_AO_COMMUNICATION_PERIOD_MS;
    }
    if ((context->config.io_budget_ms < AD5421_SafetyDiagnosticMinimumBudgetMs()) ||
        (context->config.ao_maintenance_period_ms >= APP_INTERFACE_BOARD_AO_PROTECTION_TIMEOUT_MS) ||
        (context->config.io_budget_ms >= (APP_INTERFACE_BOARD_AO_PROTECTION_TIMEOUT_MS -
            context->config.ao_maintenance_period_ms))) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    context->next_authority_ticket = 1U;
    context->next_maintenance_sequence = 1U;
    context->initialized = 1U;
    io.Check = BoardOutput_CheckRam;
    io.Clock = BoardOutput_Clock;
    io.context = context;
    if ((AD5421_SafetyPrepare(&io) != 0U) || (RelayOutput_SafetyPrepare(&io) != 0U)) {
        context->initialized = 0U;
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 取得当前真实活动的输出持有权，缺资格不发I/O。 */
AppInterfaceEngineeringPortResult AppInterfaceBoardOutput_Claim(
    AppInterfaceBoardOutput *context, const AppInterfaceEngineeringActivity *activity)
{
    uint32_t primask;
    if ((context == NULL) || (context->initialized != 1U) || (context->held != 0U) ||
        (activity == NULL) || (activity->owner == NULL) || (activity->ticket == 0U) ||
        (activity->generation == 0U) || (context->generation == UINT32_MAX) ||
        (context->next_authority_ticket == UINT64_MAX) || (BoardOutput_Admitted() == 0U) ||
        (context->config.CheckActivity(context->config.activity_context, activity) !=
            APP_INTERFACE_ENGINEERING_PORT_OK)) { return APP_INTERFACE_ENGINEERING_PORT_NOT_READY; }
    primask = __get_PRIMASK();
    if ((__get_IPSR() != 0U) || (primask != 0U)) { return APP_INTERFACE_ENGINEERING_PORT_NOT_READY; }
    __disable_irq();
    if ((SafetyOutputAccess_GetCloseStatus() != SAFETY_OUTPUT_CLOSE_QUIESCENT) ||
        (SafetyOutputAccess_GetOrdinaryActivityCloseStatus() != SAFETY_OUTPUT_CLOSE_QUIESCENT)) {
        __set_PRIMASK(primask);
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    context->activity = *activity;
    context->authority.owner = context;
    context->authority.ticket = context->next_authority_ticket++;
    context->authority.generation = ++context->generation;
    context->authority.resource_mask = APP_INTERFACE_OUTPUT_RIGHT_AO | APP_INTERFACE_OUTPUT_RIGHT_RELAYS;
    context->held = 1U;
    context->restore_started = 0U;
    context->restore_complete = 0U;
    context->restore_failed = 0U;
    context->ao_was_enabled = 0U;
    context->ao_write_confirmed = 0U;
    context->protection_disabled = 0U;
    (void)memset(&context->maintenance, 0, sizeof(context->maintenance));
    context->action_present = 0U;
    __set_PRIMASK(primask);
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 比较同一交接预约，不把预约当运行票。 */
static uint8_t BoardOutput_SameHandover(const AppInterfaceOwnerHandoverIdentity *left,
    const AppInterfaceOwnerHandoverIdentity *right)
{
    return (uint8_t)((left->owner == right->owner) &&
        (left->reservation_id == right->reservation_id) &&
        (left->generation == right->generation) && (left->domain == right->domain) &&
        (left->config_generation == right->config_generation) &&
        (left->reserved_at_ms == right->reserved_at_ms) && (left->deadline_ms == right->deadline_ms));
}

/* 交接期绑定真实输出owner，不提前授业务动作。 */
AppInterfaceEngineeringPortResult AppInterfaceBoardOutput_ClaimHandover(
    AppInterfaceBoardOutput *context, AppInterfaceOwner *owner,
    const AppInterfaceOwnerHandoverIdentity *handover)
{
    AoOutputEngineeringMaintenanceReceipt inherited = {0};
    uint64_t now_ms = 0U;
    uint32_t primask;
    if ((context == NULL) || (context->initialized != 1U) || (owner == NULL) ||
        (handover == NULL) || (context->held != 0U) || (context->generation == UINT32_MAX) ||
        (context->next_authority_ticket == UINT64_MAX) || (BoardOutput_Admitted() == 0U) ||
        (BoardOutput_Clock(context, &now_ms) != 1U) ||
        (AppInterfaceOwner_CheckHandoverIdentity(owner, handover, now_ms) != APP_INTERFACE_OWNER_OK) ||
        (owner->handover_phase != APP_INTERFACE_OWNER_HANDOVER_GATES_CLOSED)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    primask = __get_PRIMASK();
    if ((__get_IPSR() != 0U) || (primask != 0U)) { return APP_INTERFACE_ENGINEERING_PORT_NOT_READY; }
    __disable_irq();
    if ((SafetyOutputAccess_GetCloseStatus() != SAFETY_OUTPUT_CLOSE_QUIESCENT) ||
        (SafetyOutputAccess_GetOrdinaryActivityCloseStatus() != SAFETY_OUTPUT_CLOSE_QUIESCENT) ||
        (AoOutput_EngineeringReclaimMaintenance(context, &inherited) != 0U)) {
        __set_PRIMASK(primask);
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    context->resource_handover = *handover;
    context->resource_owner = owner;
    context->handover_held = 1U;
    (void)memset(&context->activity, 0, sizeof(context->activity));
    context->authority.owner = context;
    context->authority.ticket = context->next_authority_ticket++;
    context->authority.generation = ++context->generation;
    context->authority.resource_mask = APP_INTERFACE_OUTPUT_RIGHT_AO | APP_INTERFACE_OUTPUT_RIGHT_RELAYS;
    context->held = 1U;
    context->action_present = 0U;
    context->restore_started = 0U;
    context->restore_complete = 0U;
    context->restore_failed = 0U;
    context->ordinary_handoff_prepared = 0U;
    context->ao_was_enabled = inherited.active;
    context->ao_write_confirmed = 0U;
    context->protection_disabled = 0U;
    (void)memset(&context->maintenance, 0, sizeof(context->maintenance));
    if (inherited.active != 0U) {
        /* 原普通owner已在同一PRIMASK临界区交出该调度，不新造保护起点。 */
        context->maintenance.protection_epoch_ms = inherited.transfer.protection_epoch_ms;
        context->maintenance.sequence = inherited.transfer.maintenance_sequence;
        context->maintenance.due_at_ms = inherited.transfer.due_at_ms;
        context->maintenance.deadline_ms = inherited.transfer.deadline_ms;
        context->maintenance.last_completed_at_ms = inherited.last_completed_at_ms;
        context->maintenance.armed = 1U;
        if (context->next_maintenance_sequence <= inherited.transfer.maintenance_sequence) {
            context->next_maintenance_sequence = inherited.transfer.maintenance_sequence + 1U;
        }
    }
    __set_PRIMASK(primask);
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 仅原授票流程将同一资源提升给候选活动。 */
AppInterfaceEngineeringPortResult AppInterfaceBoardOutput_PromoteHandover(
    AppInterfaceBoardOutput *context, AppInterfaceOwner *owner,
    const AppInterfaceOwnerHandoverIdentity *handover,
    const AppInterfaceOwnerTicket *candidate)
{
    uint32_t primask;
    if ((context == NULL) || (owner == NULL) || (handover == NULL) || (candidate == NULL) ||
        (context->resource_owner != owner) || (context->handover_held != 1U) ||
        (context->held != 1U) || (context->action_present != 0U) ||
        !BoardOutput_SameHandover(handover, &context->resource_handover) ||
        !BoardOutput_SameHandover(handover, &owner->handover) ||
        (owner->initialized != 1U) || (owner->config.domain != APP_INTERFACE_OWNER_BOARD) ||
        (owner->grant_in_progress != 1U) || (owner->cleanup_required != 1U) ||
        (owner->first_fault_code != 0U) || (owner->phase != APP_INTERFACE_OWNER_ACTIVE) ||
        (owner->handover_phase != APP_INTERFACE_OWNER_HANDOVER_GATES_CLOSED) ||
        (candidate->domain != APP_INTERFACE_OWNER_BOARD) || (candidate->owner != owner) ||
        (candidate->ticket == 0U) || (candidate->generation == 0U) ||
        (candidate->owner != owner->activity.owner) || (candidate->ticket != owner->activity.ticket) ||
        (candidate->generation != owner->activity.generation)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    context->activity.owner = candidate->owner;
    context->activity.ticket = candidate->ticket;
    context->activity.generation = candidate->generation;
    __set_PRIMASK(primask);
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 仅转发原结果owner；不能从动作请求位置推断或发布结果。 */
static AppInterfaceOutputIoResult BoardOutput_CapturePlan(void *provider,
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action,
    AppInterfaceOutputPlan *plan)
{
    AppInterfaceBoardOutput *context = provider;
    return context->original_ops.CapturePlan(context->original_context, activity, action, plan);
}
/* 转发原结果撤销，不能借输出目标重建结果。 */
static AppInterfaceOutputIoResult BoardOutput_Revoke(void *provider,
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action)
{
    AppInterfaceBoardOutput *context = provider;
    return context->original_ops.RevokeResult(context->original_context, activity, action);
}
/* 向原结果owner准备来源，不另存业务快照。 */
static AppInterfaceOutputIoResult BoardOutput_PrepareResult(void *provider,
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action,
    const SafetyRuntimeTickObservation *observation, AppInterfaceOutputResultReference *reference)
{
    AppInterfaceBoardOutput *context = provider;
    return context->original_ops.PrepareResult(context->original_context, activity, action, observation, reference);
}
/* 向原结果owner提交已反馈的同一来源，不重采样。 */
static AppInterfaceOutputIoResult BoardOutput_CommitResult(void *provider,
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action,
    const AppInterfaceOutputResultReference *reference, uint64_t confirmed_at_ms)
{
    AppInterfaceBoardOutput *context = provider;
    return context->original_ops.CommitResult(context->original_context, activity, action, reference, confirmed_at_ms);
}
/* 只转发原结果读取，不从动作位置推断返回值。 */
static AppInterfaceOutputIoResult BoardOutput_ReadResult(void *provider,
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action,
    const AppInterfaceOutputAuthority *authority, const AppInterfaceOutputResultReference *reference,
    uint64_t now_ms, AppInterfaceOutputCommittedResult *result)
{
    AppInterfaceBoardOutput *context = provider;
    return context->original_ops.ReadCommittedResult(context->original_context, activity,
        action, authority, reference, now_ms, result);
}

/* 转接独立维护I/O结果，不借已完成动作续期。 */
static AppInterfaceOutputIoResult BoardOutput_MaintainIo(void *provider,
    const AppInterfaceEngineeringActivity *activity, uint64_t now_ms)
{
    AppInterfaceBoardOutput *context = (AppInterfaceBoardOutput *)provider;
    AppInterfaceEngineeringPortResult result = AppInterfaceBoardOutput_MaintainAo(
        context, activity, now_ms);
    uint32_t error = 0U;
    if ((result != APP_INTERFACE_ENGINEERING_PORT_OK) && (context != NULL)) {
        error = (context->maintenance.first_error != 0U) ?
            context->maintenance.first_error : context->last_raw_error;
    }
    return BoardOutput_Io(context, result, error);
}

/* 覆盖实际I/O回调并保留原计划/结果owner。 */
AppInterfaceEngineeringPortResult AppInterfaceBoardOutput_OverlayIo(
    AppInterfaceBoardOutput *context, const AppInterfaceOutputPortOps *original,
    void *original_context, AppInterfaceOutputPortOps *out_ops)
{
    if ((context == NULL) || (context->initialized != 1U) || (original == NULL) ||
        (out_ops == NULL) || (original->CapturePlan == NULL) || (original->RevokeResult == NULL) ||
        (original->PrepareResult == NULL) || (original->CommitResult == NULL)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    context->original_ops = *original;
    context->original_context = original_context;
    (void)memset(out_ops, 0, sizeof(*out_ops));
    out_ops->Clock = BoardOutput_Clock;
    out_ops->CapturePlan = BoardOutput_CapturePlan;
    out_ops->RevokeResult = BoardOutput_Revoke;
    out_ops->PrepareResult = BoardOutput_PrepareResult;
    out_ops->CommitResult = BoardOutput_CommitResult;
    if (original->ReadCommittedResult != NULL) { out_ops->ReadCommittedResult = BoardOutput_ReadResult; }
    out_ops->CaptureAuthority = BoardOutput_CaptureAuthority;
    out_ops->CheckAuthority = BoardOutput_CheckAuthority;
    out_ops->WriteAo = BoardOutput_WriteAo;
    out_ops->WriteRelays = BoardOutput_WriteRelays;
    out_ops->ReadAoFeedback = BoardOutput_ReadAo;
    out_ops->ReadRelayFeedback = BoardOutput_ReadRelays;
    out_ops->MaintainAo = BoardOutput_MaintainIo;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 以新实际反馈核恢复目标，不用恢复请求充当完成。 */
static AppInterfaceEngineeringPortResult BoardOutput_CheckRestore(
    AppInterfaceBoardOutput *context, const AppInterfaceEngineeringActivity *activity)
{
    AppInterfaceOutputRelayFeedback relays = {0};
    AppInterfaceOutputAoFeedback ao = {0};
    AppInterfaceOutputIoResult io;
    SafetyOutputRelayFeedback match;
    uint64_t now_ms = 0U;
    /* 本轮重读未确认前撤旧完成位，后续暂缺或失败不能继续宣称恢复完成。 */
    context->restore_complete = 0U;
    if (context->restore_targets.ao_participation == SAFETY_AO_PARTICIPATION_ENABLED) {
        io = BoardOutput_ReadAo(context, activity, &context->action, &context->authority, &ao);
        if (io.result != APP_INTERFACE_ENGINEERING_PORT_OK) {
            /* 诊断暂缺也中断本轮完整反馈证据，不能保留旧继电器稳定计时。 */
            context->relay_matching = 0U;
            return io.result;
        }
        if ((ao.fault_flags != 0U) || (ao.fault_register != 0U) ||
            (ao.diagnostics_complete != 1U) || (ao.control_verified != 1U) ||
            (ao.protection_1s_verified != 1U) || (ao.output_path_confirmed != 1U) ||
            (ao.current_write_confirmed != 1U) ||
            (ao.written_current_mA_x1000 != context->restore_targets.current_mA_x1000) ||
            (ao.terminal_measurement_valid > 1U) ||
            ((ao.terminal_measurement_valid == 1U) &&
             (ao.confirmed_current_mA_x1000 != context->restore_targets.current_mA_x1000))) {
            return APP_INTERFACE_ENGINEERING_PORT_FAILED;
        }
    } else if (context->ao_was_enabled != 0U) {
        SafetyBoardOutputIoRequest request;
        SafetyBoardAoDiagnostic diagnostic = {0};
        uint32_t error;
        if ((context->protection_disabled != 1U) ||
            !BoardOutput_Request(context, activity, &context->action, &context->authority, &request)) {
            /* 保护回读尚无资格时，恢复反馈不连续；下次重新建立稳定起点。 */
            context->relay_matching = 0U;
            return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
        }
        error = AD5421_SafetyReadDiagnostic(&request, &diagnostic);
        if (error != 0U) {
            context->last_raw_error = error;
            return APP_INTERFACE_ENGINEERING_PORT_FAILED;
        }
        if (diagnostic.control_register != CUR_SPIOFF_READBACK_COMMAND) {
            return APP_INTERFACE_ENGINEERING_PORT_FAILED;
        }
    }
    if (SafetyOutputTargets_RelayMask(&context->restore_targets) != 0U) {
        io = BoardOutput_ReadRelays(context, activity, &context->action, &context->authority, &relays);
        if (io.result != APP_INTERFACE_ENGINEERING_PORT_OK) {
            /* 丢失/未就绪的实际触点反馈不能充作连续匹配时间，保持原结果向上传递。 */
            context->relay_matching = 0U;
            return io.result;
        }
        match = SafetyOutputTargets_CheckRelayFeedback(&context->restore_targets,
            relays.nc_high_mask, relays.no_high_mask, relays.available_mask);
        if (match.code != SAFETY_OUTPUT_RELAY_FEEDBACK_MATCH) {
            context->relay_matching = 0U;
            return APP_INTERFACE_ENGINEERING_PORT_PENDING;
        }
        if (context->relay_matching == 0U) {
            context->relay_matching = 1U;
            context->relay_matching_since_ms = relays.fact.captured_at_ms;
        }
        /* 先拒绝反馈时间倒退，避免无符号相减把旧观察误算成足够长的稳定时间。 */
        if (relays.fact.captured_at_ms < context->relay_matching_since_ms) {
            context->relay_matching = 0U;
            return APP_INTERFACE_ENGINEERING_PORT_FAILED;
        }
        if ((relays.fact.captured_at_ms - context->relay_matching_since_ms) < context->config.relay_stable_ms) {
            return APP_INTERFACE_ENGINEERING_PORT_PENDING;
        }
    }
    if (BoardOutput_Clock(context, &now_ms) != 1U) { return APP_INTERFACE_ENGINEERING_PORT_FAILED; }
    context->restored_at_ms = now_ms;
    context->restore_complete = 1U;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 逐字段比较冻结恢复目标，避免结构体填充差异。 */
static uint8_t BoardOutput_SameTargets(const SafetyOutputTargets *left,
    const SafetyOutputTargets *right)
{
    uint32_t channel;
    if ((left->ao_participation != right->ao_participation) ||
        (left->current_mA_x1000 != right->current_mA_x1000)) { return 0U; }
    for (channel = 0U; channel < 4U; channel++) {
        if ((left->relay[channel].target != right->relay[channel].target) ||
            (left->relay[channel].active_mask != right->relay[channel].active_mask)) { return 0U; }
    }
    return 1U;
}

/* 应用线程复用原输出驱动恢复原值，原窗口不延期。 */
AppInterfaceEngineeringPortResult AppInterfaceBoardOutput_RestoreOutputs(
    AppInterfaceBoardOutput *context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, const SafetyOutputTargets *targets,
    uint64_t issued_at_ms, uint64_t deadline_ms)
{
    AppInterfaceOutputIoResult io;
    if ((context == NULL) || (action == NULL) || (targets == NULL) ||
        (action->type != SAFETY_RUNTIME_ACTION_RESTORE_READY) ||
        ((targets->ao_participation != SAFETY_AO_PARTICIPATION_ENABLED) &&
         (targets->ao_participation != SAFETY_AO_PARTICIPATION_DISABLED)) ||
        ((targets->ao_participation == SAFETY_AO_PARTICIPATION_DISABLED) &&
         (targets->current_mA_x1000 != 0U)) ||
        ((targets->ao_participation == SAFETY_AO_PARTICIPATION_ENABLED) &&
         !BoardOutput_AoPathQualified(context)) ||
        (context->held != 1U) || !BoardOutput_SameActivity(activity, &context->activity) ||
        (BoardOutput_Admitted() == 0U)) { return APP_INTERFACE_ENGINEERING_PORT_NOT_READY; }
    if (context->restore_failed != 0U) { return APP_INTERFACE_ENGINEERING_PORT_FAILED; }
    if (context->restore_started == 0U) {
        context->action = *action;
        context->action_present = 1U;
        context->issued_at_ms = issued_at_ms;
        context->deadline_ms = deadline_ms;
        context->restore_action_id = action->action_id;
        context->restore_targets = *targets;
        context->restore_started = 1U;
        context->relay_matching = 0U;
        context->authority.resource_mask =
            ((SafetyOutputTargets_RelayMask(targets) != 0U) ? APP_INTERFACE_OUTPUT_RIGHT_RELAYS : 0U) |
            (((targets->ao_participation == SAFETY_AO_PARTICIPATION_ENABLED) ||
              (context->ao_was_enabled != 0U)) ? APP_INTERFACE_OUTPUT_RIGHT_AO : 0U);
        io = BoardOutput_WriteRelays(context, activity, action, &context->authority,
            targets, &context->relay_applied);
        if (io.result != APP_INTERFACE_ENGINEERING_PORT_OK) {
            context->restore_failed = 1U;
            return io.result;
        }
        if (targets->ao_participation == SAFETY_AO_PARTICIPATION_ENABLED) {
            io = BoardOutput_WriteAo(context, activity, action, &context->authority,
                targets->current_mA_x1000, &context->ao_applied);
            if (io.result != APP_INTERFACE_ENGINEERING_PORT_OK) {
                context->restore_failed = 1U;
                return io.result;
            }
        } else if ((context->ao_was_enabled != 0U) && (context->protection_disabled == 0U)) {
            SafetyBoardOutputIoRequest request;
            uint32_t error;
            if (!BoardOutput_Request(context, activity, action, &context->authority, &request)) {
                (void)BoardOutput_MaintenanceFail(context, BOARD_OUTPUT_ERROR_MAINTENANCE_AUTHORITY);
                context->restore_failed = 1U;
                return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
            }
            error = AD5421_SafetyDisableProtection(&request);
            if (error != 0U) {
                context->last_raw_error = error;
                (void)BoardOutput_MaintenanceFail(context, error);
                context->restore_failed = 1U;
                return APP_INTERFACE_ENGINEERING_PORT_FAILED;
            }
            context->protection_disabled = 1U;
            context->maintenance.armed = 0U;
        }
    } else if ((action->action_id != context->restore_action_id) ||
        (issued_at_ms != context->issued_at_ms) || (deadline_ms != context->deadline_ms) ||
        !BoardOutput_SameTargets(targets, &context->restore_targets)) {
        context->restore_failed = 1U;
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    {
        AppInterfaceEngineeringPortResult result = BoardOutput_CheckRestore(context, activity);
        if ((result != APP_INTERFACE_ENGINEERING_PORT_OK) &&
            (result != APP_INTERFACE_ENGINEERING_PORT_PENDING) &&
            (result != APP_INTERFACE_ENGINEERING_PORT_NOT_READY)) {
            context->restore_failed = 1U;
        }
        return result;
    }
}

/* 只采集同一已提交恢复的实际反馈，不重发输出；未稳定时下轮继续，提交前仍重新采集。 */
AppInterfaceEngineeringPortResult AppInterfaceBoardOutput_ReadRestoreFact(
    AppInterfaceBoardOutput *context, const AppInterfaceEngineeringActivity *activity,
    uint32_t action_id, uint64_t now_ms, uint32_t *out_generation)
{
    AppInterfaceEngineeringPortResult result;
    if (out_generation != NULL) { *out_generation = 0U; }
    if ((context == NULL) || (out_generation == NULL) || (context->restore_started != 1U) ||
        (context->restore_failed != 0U) || (action_id != context->restore_action_id) ||
        ((context->restore_complete == 1U) && (now_ms < context->restored_at_ms)) ||
        !BoardOutput_SameActivity(activity, &context->activity)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    result = BoardOutput_CheckRestore(context, activity);
    if (result == APP_INTERFACE_ENGINEERING_PORT_OK) { *out_generation = context->generation; }
    else if ((result != APP_INTERFACE_ENGINEERING_PORT_PENDING) &&
             (result != APP_INTERFACE_ENGINEERING_PORT_NOT_READY)) {
        context->restore_failed = 1U;
    }
    return result;
}

/* 人工恢复窗口内只读诊断和反馈，不写过程输出。 */
AppInterfaceEngineeringPortResult AppInterfaceBoardOutput_ReadRecoveryDiagnostics(
    AppInterfaceBoardOutput *context, const AppInterfaceEngineeringActivity *activity,
    const SafetyOutputTargets *targets, AppInterfaceBoardRecoveryOutputFact *out)
{
    AppInterfaceRecoveryCleanupWindow window = {0};
    SafetyBoardOutputIoRequest request = {0};
    SafetyBoardAoDiagnostic diagnostic = {0};
    SafetyBoardRelayObservation relays = {0};
    AppInterfaceBoardAoPathFact path = {0};
    AppInterfaceEngineeringPortResult path_result;
    SafetyOutputRelayFeedback match;
    uint64_t now_ms = 0U;
    uint32_t error = 0U;
    uint32_t participating;
    if (out != NULL) { (void)memset(out, 0, sizeof(*out)); }
    if ((context == NULL) || (out == NULL) || (targets == NULL) ||
        (context->held != 1U) || !BoardOutput_SameActivity(activity, &context->activity) ||
        (context->action.type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (context->action.action_id != UINT32_MAX) || (BoardOutput_Admitted() != 1U) ||
        !AppInterfaceBoardOutput_ParticipationQualified(context,
            SafetyOutputTargets_RelayMask(targets), targets->ao_participation) ||
        (AppInterfaceBoardCoordinator_ReadRecoveryDiagnosticWindow(activity, &window) != APP_INTERFACE_OWNER_OK) ||
        (BoardOutput_Clock(context, &now_ms) != 1U) || (now_ms >= window.deadline_ms)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    context->recovery_ao_diagnostic_ms = 0U;
    if (context->recovery_nonce != window.request_nonce) {
        context->recovery_nonce = window.request_nonce;
        context->recovery_relay_since_ms = 0U; context->recovery_relay_last_ms = 0U;
    }
    request.owner = context; request.ticket = context->authority.ticket;
    request.generation = context->generation; request.action_id = UINT32_MAX;
    request.scope = SAFETY_BOARD_OUTPUT_IO_RECOVERY_READ; request.containment = 1U;
    request.maintenance_sequence = window.request_nonce; request.issued_at_ms = window.issued_at_ms;
    request.deadline_ms = window.deadline_ms;
    if (request.deadline_ms - now_ms > context->config.io_budget_ms) {
        request.deadline_ms = now_ms + context->config.io_budget_ms;
    }
    context->recovery_issued_ms = window.issued_at_ms;
    context->recovery_deadline_ms = window.deadline_ms;
    context->recovery_read_active = 1U;
    if (targets->ao_participation == SAFETY_AO_PARTICIPATION_ENABLED) {
        if (!BoardOutput_AoPathQualified(context) ||
            !BoardOutput_SameAoWrite(context, activity, UINT32_MAX) ||
            context->ao_written_current_mA_x1000 != targets->current_mA_x1000) {
            context->recovery_read_active = 0U; return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
        }
        error = AD5421_SafetyReadDiagnostic(&request, &diagnostic);
        context->recovery_read_active = 0U;
        if (error != 0U) { context->last_raw_error = error; return APP_INTERFACE_ENGINEERING_PORT_FAILED; }
        path_result = BoardOutput_ReadPathFact(context, activity, UINT32_MAX, &diagnostic, &path);
        if (path_result != APP_INTERFACE_ENGINEERING_PORT_OK) { return path_result; }
        if ((BoardOutput_Clock(context, &now_ms) != 1U) ||
            !AppInterfaceBoardCoordinator_CheckRecoveryRead(activity, window.request_nonce, window.issued_at_ms, window.deadline_ms) ||
            (now_ms >= window.deadline_ms) || (diagnostic.captured_at_ms <= window.issued_at_ms) ||
            (diagnostic.captured_at_ms > now_ms) ||
            (diagnostic.fault_flags != 0U) || (diagnostic.fault_register != 0U) ||
            (diagnostic.control_register != CUR_SPION_1S_READBACK_COMMAND) ||
            (path.owner != context->config.qualification_owner) ||
            (path.qualification_generation != context->config.qualification_generation) ||
            (path.activity_generation != activity->generation) || (path.action_id != UINT32_MAX) ||
            (path.output_path_confirmed != 1U) || (path.captured_at_ms <= window.issued_at_ms) ||
            (path.captured_at_ms > now_ms) || (path.terminal_measurement_valid > 1U) ||
            ((path.terminal_measurement_valid == 1U) &&
             (path.confirmed_current_mA_x1000 != targets->current_mA_x1000)) ||
            (now_ms - path.captured_at_ms > context->config.maximum_feedback_age_ms) ||
            (now_ms - diagnostic.captured_at_ms > context->config.maximum_feedback_age_ms)) {
            return APP_INTERFACE_ENGINEERING_PORT_FAILED;
        }
        if (path.sample_sequence <= context->last_path_sequence) { return APP_INTERFACE_ENGINEERING_PORT_PENDING; }
        context->last_path_sequence = path.sample_sequence;
        context->recovery_ao_diagnostic_ms = diagnostic.captured_at_ms;
        context->recovery_control_register = diagnostic.control_register;
        context->recovery_fault_register = diagnostic.fault_register;
        context->recovery_fault_flags = diagnostic.fault_flags;
    } else {
        context->recovery_read_active = 0U;
        if ((targets->ao_participation != SAFETY_AO_PARTICIPATION_DISABLED) ||
            ((context->ao_was_enabled != 0U) && (context->protection_disabled != 1U))) {
            return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
        }
    }
    if ((BoardOutput_Clock(context, &now_ms) != 1U) || (now_ms >= window.deadline_ms)) {
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    participating = SafetyOutputTargets_RelayMask(targets);
    if (participating != 0U) {
        request.deadline_ms = window.deadline_ms;
        if (request.deadline_ms - now_ms > context->config.io_budget_ms) { request.deadline_ms = now_ms + context->config.io_budget_ms; }
        context->recovery_read_active = 1U;
        error = RelayOutput_SafetyReadFeedback(&request, participating, &relays);
        context->recovery_read_active = 0U;
        if (error != 0U) { context->last_raw_error = error; return APP_INTERFACE_ENGINEERING_PORT_FAILED; }
        if ((BoardOutput_Clock(context, &now_ms) != 1U) || (now_ms >= window.deadline_ms) ||
            !AppInterfaceBoardCoordinator_CheckRecoveryRead(activity, window.request_nonce, window.issued_at_ms, window.deadline_ms) ||
            (relays.captured_at_ms <= window.issued_at_ms) || (relays.captured_at_ms > now_ms) ||
            (now_ms - relays.captured_at_ms > context->config.maximum_feedback_age_ms)) { return APP_INTERFACE_ENGINEERING_PORT_FAILED; }
        match = SafetyOutputTargets_CheckRelayFeedback(targets, relays.nc_high_mask, relays.no_high_mask, participating);
        if (match.code != SAFETY_OUTPUT_RELAY_FEEDBACK_MATCH) {
            context->recovery_relay_since_ms = 0U; return APP_INTERFACE_ENGINEERING_PORT_PENDING;
        }
        if (relays.captured_at_ms <= context->recovery_relay_last_ms) { return APP_INTERFACE_ENGINEERING_PORT_PENDING; }
        context->recovery_relay_last_ms = relays.captured_at_ms;
        if (context->recovery_relay_since_ms == 0U) { context->recovery_relay_since_ms = relays.captured_at_ms; }
        if (relays.captured_at_ms - context->recovery_relay_since_ms < context->config.relay_stable_ms) {
            return APP_INTERFACE_ENGINEERING_PORT_PENDING;
        }
    }
    out->activity = *activity; out->request_nonce = window.request_nonce; out->observed_at_ms = now_ms;
    out->relay_matching_since_ms = (participating != 0U) ? context->recovery_relay_since_ms : 0U;
    out->output_generation = context->generation; out->confirmed = 1U;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 只有原生恢复owner在新人工请求及新完整诊断后可恢复维护；不写输出值，系统故障和普通命令禁止保留至最终提交。 */
AppInterfaceEngineeringPortResult AppInterfaceBoardOutput_ResumeRecoveredMaintenance(
    AppInterfaceBoardOutput *context, const AppInterfaceEngineeringActivity *activity,
    uint64_t nonce, uint32_t action_id, uint64_t issued, uint64_t deadline)
{
    AppInterfaceOwnerTicket ticket = {0};
    uint64_t now_ms = 0U;
    uint64_t due;
    if (context == NULL || activity == NULL || context->held != 1U ||
        !BoardOutput_SameActivity(activity, &context->activity)) { return APP_INTERFACE_ENGINEERING_PORT_NOT_READY; }
    ticket.owner = activity->owner; ticket.ticket = activity->ticket;
    ticket.generation = activity->generation; ticket.domain = APP_INTERFACE_OWNER_BOARD;
    if (!AppInterfaceBoardCoordinator_CheckRecoveryRestore(NULL, &ticket, nonce, action_id, issued, deadline) ||
        BoardOutput_Clock(context, &now_ms) != 1U || now_ms < issued || now_ms >= deadline) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if (context->maintenance.fault_latched == 0U) { return APP_INTERFACE_ENGINEERING_PORT_OK; }
    if (context->maintenance.recovery_eligible != 1U || context->recovery_nonce != nonce ||
        context->recovery_control_register != CUR_SPION_1S_READBACK_COMMAND ||
        context->recovery_fault_register != 0U || context->recovery_fault_flags != 0U ||
        context->recovery_ao_diagnostic_ms <= issued || context->recovery_ao_diagnostic_ms > now_ms ||
        now_ms - context->recovery_ao_diagnostic_ms > context->config.maximum_feedback_age_ms ||
        context->next_maintenance_sequence == UINT64_MAX ||
        context->recovery_ao_diagnostic_ms > UINT64_MAX - context->config.ao_maintenance_period_ms) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    due = context->recovery_ao_diagnostic_ms + context->config.ao_maintenance_period_ms;
    if (due > UINT64_MAX - context->config.io_budget_ms || now_ms >= due + context->config.io_budget_ms) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    /* 以实际诊断通信时刻作为新维护起点，不用当前时间续期、不造完成证明、不授新测量权。 */
    context->maintenance.protection_epoch_ms = context->recovery_ao_diagnostic_ms;
    context->maintenance.last_completed_at_ms = context->recovery_ao_diagnostic_ms;
    context->maintenance.control_register = context->recovery_control_register;
    context->maintenance.fault_register = context->recovery_fault_register;
    context->maintenance.fault_flags = context->recovery_fault_flags;
    context->maintenance.due_at_ms = due;
    context->maintenance.deadline_ms = due + context->config.io_budget_ms;
    context->maintenance.armed = 1U; context->maintenance.in_flight = 0U;
    context->maintenance.fault_latched = 0U; context->maintenance.recovery_eligible = 0U;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 按同持有权固定周期只读AO诊断，失败锁存。 */
static AppInterfaceEngineeringPortResult BoardOutput_MaintainAo(void *provider,
    const AppInterfaceEngineeringActivity *activity, uint64_t now_ms)
{
    AppInterfaceBoardOutput *context = (AppInterfaceBoardOutput *)provider;
    SafetyBoardOutputIoRequest request = {0};
    SafetyBoardAoDiagnostic diagnostic = {0};
    AppInterfaceEngineeringPortResult custody;
    uint64_t actual_now_ms = 0U;
    uint64_t next_due_ms;
    uint32_t error;
    if ((context == NULL) || (context->initialized != 1U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if (context->maintenance.fault_latched != 0U) {
        if (context->maintenance.recovery_eligible == 1U && context->maintenance_handover == 0U &&
            BoardOutput_SameActivity(activity, &context->activity)) {
            AppInterfaceEngineering_ReportAoMaintenanceFault(activity, context->maintenance.latched_error);
        }
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    if (context->maintenance.armed == 0U) { return APP_INTERFACE_ENGINEERING_PORT_OK; }
    if ((BoardOutput_Clock(context, &actual_now_ms) != 1U) || (now_ms > actual_now_ms) ||
        (actual_now_ms >= context->maintenance.deadline_ms)) {
        return BoardOutput_MaintenanceFail(context, BOARD_OUTPUT_ERROR_MAINTENANCE_TIME);
    }
    if (actual_now_ms < context->maintenance.due_at_ms) { return APP_INTERFACE_ENGINEERING_PORT_OK; }
    if ((context->held != 1U) ||
        ((context->maintenance_handover == 0U) && !BoardOutput_SameActivity(activity, &context->activity)) ||
        (BoardOutput_Admitted() == 0U) || (context->maintenance.in_flight != 0U) ||
        (context->next_maintenance_sequence == UINT64_MAX)) {
        return BoardOutput_MaintenanceFail(context, BOARD_OUTPUT_ERROR_MAINTENANCE_AUTHORITY);
    }
    if (context->maintenance_handover != 0U) {
        custody = BoardOutput_CheckHandoverRam(context) ?
            APP_INTERFACE_ENGINEERING_PORT_OK : APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
        context->maintenance_containment = 1U;
    } else {
        custody = context->config.CheckActivity(context->config.activity_context, activity);
        context->maintenance_containment = 0U;
        if (custody != APP_INTERFACE_ENGINEERING_PORT_OK) {
            custody = context->config.CheckContainment(context->config.activity_context, activity);
            context->maintenance_containment = 1U;
        }
    }
    if (custody != APP_INTERFACE_ENGINEERING_PORT_OK) {
        return BoardOutput_MaintenanceFail(context, BOARD_OUTPUT_ERROR_MAINTENANCE_AUTHORITY);
    }
    context->maintenance.sequence = context->next_maintenance_sequence++;
    context->maintenance.in_flight = 1U;
    request.owner = context;
    request.ticket = context->authority.ticket;
    request.generation = context->generation;
    request.scope = SAFETY_BOARD_OUTPUT_IO_AO_MAINTENANCE;
    request.maintenance_sequence = context->maintenance.sequence;
    request.issued_at_ms = context->maintenance.due_at_ms;
    request.deadline_ms = context->maintenance.deadline_ms;
    request.containment = context->maintenance_containment;
    /* 只读CONTROL和FAULT，不借动作或DAC载荷。 */
    error = AD5421_SafetyReadDiagnostic(&request, &diagnostic);
    if (error != 0U) { return BoardOutput_DiagnosedAoFailure(context, &request, error); }
    if ((BoardOutput_Clock(context, &actual_now_ms) != 1U) ||
        (actual_now_ms >= request.deadline_ms) ||
        (diagnostic.captured_at_ms < request.issued_at_ms) ||
        (diagnostic.captured_at_ms > actual_now_ms)) {
        return BoardOutput_MaintenanceFail(context, BOARD_OUTPUT_ERROR_MAINTENANCE_TIME);
    }
    context->maintenance.control_register = diagnostic.control_register;
    context->maintenance.fault_register = diagnostic.fault_register;
    context->maintenance.fault_flags = diagnostic.fault_flags;
    context->maintenance.last_completed_at_ms = diagnostic.captured_at_ms;
    if ((diagnostic.control_register != CUR_SPION_1S_READBACK_COMMAND) ||
        (diagnostic.fault_flags != 0U) || (diagnostic.fault_register != 0U)) {
        return BoardOutput_DiagnosedAoFailure(context, &request, BOARD_OUTPUT_ERROR_MAINTENANCE_DIAGNOSTIC);
    }
    if (!BoardOutput_CheckRam(context, &request)) {
        return BoardOutput_MaintenanceFail(context, BOARD_OUTPUT_ERROR_MAINTENANCE_AUTHORITY);
    }
    context->maintenance.in_flight = 0U;
    if (context->maintenance.due_at_ms > UINT64_MAX - context->config.ao_maintenance_period_ms) {
        return BoardOutput_MaintenanceFail(context, BOARD_OUTPUT_ERROR_MAINTENANCE_TIME);
    }
    next_due_ms = context->maintenance.due_at_ms + context->config.ao_maintenance_period_ms;
    if (next_due_ms > UINT64_MAX - context->config.io_budget_ms) {
        return BoardOutput_MaintenanceFail(context, BOARD_OUTPUT_ERROR_MAINTENANCE_TIME);
    }
    /* 沿原调度推进，不改为当前时间加周期，不延期动作；错过下一窗口须在再次SPI前锁存。 */
    context->maintenance.due_at_ms = next_due_ms;
    context->maintenance.deadline_ms = next_due_ms + context->config.io_budget_ms;
    if (actual_now_ms >= context->maintenance.deadline_ms) {
        return BoardOutput_MaintenanceFail(context, BOARD_OUTPUT_ERROR_MAINTENANCE_TIME);
    }
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 活动期转接既有维护，不创建新动作权限。 */
AppInterfaceEngineeringPortResult AppInterfaceBoardOutput_MaintainAo(void *provider,
    const AppInterfaceEngineeringActivity *activity, uint64_t now_ms)
{
    AppInterfaceBoardOutput *context = provider;
    if (context != NULL) { context->maintenance_handover = 0U; }
    return BoardOutput_MaintainAo(provider, activity, now_ms);
}

/* 交接期维护沿用原关门身份，不制造运行票。 */
AppInterfaceEngineeringPortResult AppInterfaceBoardOutput_MaintainHandoverAo(
    AppInterfaceBoardOutput *context, AppInterfaceOwner *owner,
    const AppInterfaceOwnerHandoverIdentity *handover, uint64_t now_ms)
{
    AppInterfaceEngineeringPortResult result;
    if ((context == NULL) || (owner == NULL) || (handover == NULL) ||
        (context->resource_owner != owner) ||
        !BoardOutput_SameHandover(handover, &context->resource_handover)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    context->maintenance_handover = 1U;
    result = BoardOutput_MaintainAo(context, NULL, now_ms);
    context->maintenance_handover = 0U;
    return result;
}

/* 只读维护RAM记录，不触发额外SPI。 */
uint8_t AppInterfaceBoardOutput_ReadMaintenance(const AppInterfaceBoardOutput *context,
    AppInterfaceBoardAoMaintenanceReadback *out_readback)
{
    if ((context == NULL) || (out_readback == NULL) || (context->initialized != 1U)) {
        return 0U;
    }
    *out_readback = context->maintenance;
    return 1U;
}

/* CLOSED前准备普通AO交回凭据，实际恢复须已确认。 */
AppInterfaceEngineeringPortResult AppInterfaceBoardOutput_PrepareOrdinaryHandoff(
    AppInterfaceBoardOutput *context, const AppInterfaceEngineeringActivity *activity,
    uint64_t issued_at_ms, uint64_t deadline_ms,
    AppInterfaceBoardOrdinaryHandoffToken *out_token)
{
    AppInterfaceBoardOrdinaryHandoffToken token = {0};
    uint64_t now_ms = 0U;
    uint32_t output_generation = 0U;
    uint32_t error;
    if ((context == NULL) || (out_token == NULL) || (context->held != 1U) ||
        !BoardOutput_SameActivity(activity, &context->activity) ||
        (context->maintenance.fault_latched != 0U) ||
        (BoardOutput_Clock(context, &now_ms) != 1U) || (now_ms < issued_at_ms) ||
        (now_ms >= deadline_ms) || (context->restore_failed != 0U) ||
        (AppInterfaceBoardOutput_ReadRestoreFact(context, activity,
            context->restore_action_id, now_ms, &output_generation) != APP_INTERFACE_ENGINEERING_PORT_OK)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    token.activity = *activity;
    token.issued_at_ms = issued_at_ms;
    token.deadline_ms = deadline_ms;
    token.output_generation = output_generation;
    token.requires_maintenance = context->maintenance.armed;
    if (token.requires_maintenance != 0U) {
        AoOutputEngineeringMaintenanceTransfer transfer = {0};
        transfer.safety_owner = context;
        transfer.safety_ticket = context->authority.ticket;
        transfer.safety_generation = context->generation;
        transfer.protection_epoch_ms = context->maintenance.protection_epoch_ms;
        transfer.maintenance_sequence = context->maintenance.sequence;
        transfer.due_at_ms = context->maintenance.due_at_ms;
        transfer.deadline_ms = context->maintenance.deadline_ms;
        transfer.period_ms = context->config.ao_maintenance_period_ms;
        transfer.budget_ms = context->config.io_budget_ms;
        transfer.final_issued_at_ms = issued_at_ms;
        transfer.final_deadline_ms = deadline_ms;
        transfer.Clock = context->config.Clock;
        transfer.clock_context = context->config.clock_context;
        error = AoOutput_EngineeringPrepareMaintenance(&transfer, &token.ordinary);
        if (error != 0U) { return APP_INTERFACE_ENGINEERING_PORT_NOT_READY; }
    } else if ((context->ao_was_enabled != 0U) && (context->protection_disabled != 1U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    context->ordinary_handoff = token;
    context->ordinary_handoff_prepared = 1U;
    *out_token = token;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 读取同一预检交回事实，不能在CLOSED后补查设备。 */
AppInterfaceEngineeringPortResult AppInterfaceBoardOutput_ReadPreparedOrdinaryHandoff(
    AppInterfaceBoardOutput *context, const AppInterfaceEngineeringActivity *activity,
    const AppInterfaceBoardOrdinaryHandoffToken *token)
{
    uint64_t now_ms = 0U;
    uint32_t generation = 0U;
    if ((context == NULL) || (token == NULL) || (context->held != 1U) ||
        (context->ordinary_handoff_prepared != 1U) ||
        !BoardOutput_SameActivity(activity, &context->activity) ||
        !BoardOutput_SameActivity(activity, &token->activity) ||
        (token->output_generation != context->generation) ||
        (token->issued_at_ms != context->ordinary_handoff.issued_at_ms) ||
        (token->deadline_ms != context->ordinary_handoff.deadline_ms) ||
        (token->requires_maintenance != context->maintenance.armed) ||
        (token->requires_maintenance != context->ordinary_handoff.requires_maintenance) ||
        (context->maintenance.fault_latched != 0U) ||
        (BoardOutput_Clock(context, &now_ms) != 1U) ||
        (now_ms < token->issued_at_ms) || (now_ms >= token->deadline_ms) ||
        (AppInterfaceBoardOutput_ReadRestoreFact(context, activity,
            context->restore_action_id, now_ms, &generation) != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (generation != token->output_generation)) { return APP_INTERFACE_ENGINEERING_PORT_NOT_READY; }
    if (token->requires_maintenance != 0U) {
        const AoOutputEngineeringMaintenanceTransfer *transfer = &token->ordinary.transfer;
        if ((token->ordinary.handoff_id != context->ordinary_handoff.ordinary.handoff_id) ||
            (token->ordinary.generation != context->ordinary_handoff.ordinary.generation) ||
            (transfer->safety_owner != context) ||
            (transfer->safety_ticket != context->authority.ticket) ||
            (transfer->safety_generation != context->generation) ||
            (transfer->protection_epoch_ms != context->maintenance.protection_epoch_ms) ||
            (transfer->maintenance_sequence != context->maintenance.sequence) ||
            (transfer->due_at_ms != context->maintenance.due_at_ms) ||
            (transfer->deadline_ms != context->maintenance.deadline_ms) ||
            (AoOutput_EngineeringReadPreparedMaintenance(&token->ordinary) != 0U)) {
            return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
        }
    }
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 最终临界区原子交回已准备维护，不引入失败路径。 */
void AppInterfaceBoardOutput_CommitPreparedOrdinaryHandoff(
    AppInterfaceBoardOutput *context, const AppInterfaceEngineeringActivity *activity,
    const AppInterfaceBoardOrdinaryHandoffToken *token)
{
    /* 固定协调器已读该准备映像并持有PRIMASK；CLOSED后不再引入I/O或可失败检查。 */
    (void)activity;
    (void)token;
    if (context->ordinary_handoff.requires_maintenance != 0U) {
        AoOutput_EngineeringCommitPreparedMaintenance(&context->ordinary_handoff.ordinary);
    }
    context->maintenance.armed = 0U;
    context->maintenance.handed_off = 1U;
    context->maintenance.in_flight = 0U;
    context->ordinary_handoff_prepared = 0U;
    context->held = 0U;
    context->ao_write_confirmed = 0U;
    context->action_present = 0U;
    context->handover_held = 0U;
}

/* 只释放同一实际输出持有权，未恢复义务不能擦除。 */
AppInterfaceEngineeringPortResult AppInterfaceBoardOutput_Release(
    AppInterfaceBoardOutput *context, const AppInterfaceEngineeringActivity *activity)
{
    uint64_t now_ms = 0U;
    uint32_t generation = 0U;
    if ((context != NULL) && (context->maintenance.handed_off == 1U) &&
        (context->held == 0U) && BoardOutput_SameActivity(activity, &context->activity)) {
        /* 栅栏已原子撤销该硬件权限；新普通故障由自身禁止处理，不能复活旧安全票或作CLOSED后硬件复查。 */
        if (context->ordinary_handoff.requires_maintenance != 0U) {
            AoOutputEngineeringMaintenanceReceipt receipt = {0};
            if (AoOutput_EngineeringReadMaintenance(&context->ordinary_handoff.ordinary,
                    &receipt) != 0U) { return APP_INTERFACE_ENGINEERING_PORT_NOT_READY; }
        }
        (void)memset(&context->activity, 0, sizeof(context->activity));
        (void)memset(&context->authority, 0, sizeof(context->authority));
        return APP_INTERFACE_ENGINEERING_PORT_OK;
    }
    if ((context == NULL) || (BoardOutput_Clock(context, &now_ms) != 1U) ||
        (AppInterfaceBoardOutput_ReadRestoreFact(context, activity,
            context->restore_action_id, now_ms, &generation) != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (generation != context->generation) ||
        (context->maintenance.armed != 0U) || (context->maintenance.fault_latched != 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    context->held = 0U;
    context->action_present = 0U;
    (void)memset(&context->activity, 0, sizeof(context->activity));
    (void)memset(&context->authority, 0, sizeof(context->authority));
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}
