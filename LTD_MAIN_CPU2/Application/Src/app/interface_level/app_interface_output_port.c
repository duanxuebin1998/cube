/*
 * 模块职责：在显式硬件资格下执行完整输出，并以动作后新反馈提交原结果。
 * 未接硬件provider时保持NOT_READY；不直接调用普通AO/Relay或BSP接口。
 */
#include "app_interface_output_port.h"


#include <stddef.h>
#include <string.h>
#include "main.h"

/* 更细电流精度的阻尼历史归同一输出owner和活动；失败写入、失效或报警不能成为递推前值。 */
typedef struct {
    int64_t current_x1000;
    uint64_t calculated_at_ms;
    int32_t correction_mA_x1000;
    uint32_t damping_ms;
    AppInterfaceAoProcessLimits limits;
    uint8_t valid;
} AppInterfaceAoProcessHistory;

typedef struct {
    AppInterfaceOutputPortOps ops;
    void *context;
    AppInterfaceEngineeringActivity activity;
    SafetyRuntimeAction action;
    AppInterfaceOutputPlan plan;
    SafetyOutputTargets targets;
    AppInterfaceOutputAuthority authority;
    AppInterfaceOutputResultReference result_reference;
    AppInterfaceOutputFact ao_applied;
    AppInterfaceOutputFact relay_applied;
    AppInterfaceOutputReadback status;
    uint64_t last_now_ms;
    uint64_t last_ao_sequence;
    uint64_t last_relay_sequence;
    uint64_t last_ao_capture_ms;
    uint64_t last_relay_capture_ms;
    uint64_t relay_stable_since_ms;
    uint64_t confirmed_at_ms;
    uint64_t action_issued_at_ms;
    uint64_t action_deadline_ms;
    AppInterfaceAoProcessHistory process_history;
    AppInterfaceAoProcessHistory proposed_process;
    uint8_t bound;
    uint8_t clock_seen;
    uint8_t ao_sequence_seen;
    uint8_t relay_sequence_seen;
    uint8_t relay_stable;
    uint8_t complete;
    uint8_t result_prepared;
    uint8_t hardware_inhibited;
    uint8_t result_invalidated;
} AppInterfaceOutputContext;

static AppInterfaceOutputContext s_output;

/* 纯值预检非零AO修正/阻尼限值，缺明确合同不能默认为零。 */
uint8_t AppInterfaceOutputPort_AoProcessConfigValid(
    const AppInterfaceAoProcessLimits *limits, int32_t correction, uint32_t damping_ms)
{
    if (limits == NULL) { return 0U; }
    if (correction == 0 && damping_ms == 0U) { return 1U; }
    return (uint8_t)(limits->contract_generation != 0U &&
        limits->contract_generation != UINT32_MAX &&
        limits->minimum_correction_mA_x1000 <= 0 &&
        limits->maximum_correction_mA_x1000 >= 0 &&
        limits->minimum_correction_mA_x1000 <= limits->maximum_correction_mA_x1000 &&
        correction >= limits->minimum_correction_mA_x1000 &&
        correction <= limits->maximum_correction_mA_x1000 &&
        damping_ms != UINT32_MAX && limits->maximum_damping_ms != UINT32_MAX &&
        damping_ms <= limits->maximum_damping_ms);
}

/* 沿用普通AO一阶递推y+=(x-y)*dt/(tau+dt)；内部保留更细微安精度，DAC前只舍入一次至0.001mA。仅过程值进入，报警旁路修正和阻尼。 */
static uint8_t AppInterfaceOutput_PrepareAoProcess(uint64_t now_ms)
{
    const AppInterfaceAoProcessHistory *old = &s_output.process_history;
    const AppInterfaceAoProcessLimits *limits = &s_output.plan.ao_process_limits;
    AppInterfaceAoProcessHistory next = {0};
    int64_t corrected, target, delta;
    uint64_t elapsed;
    if (!AppInterfaceOutputPort_AoProcessConfigValid(limits,
            s_output.plan.ao_correction_mA_x1000, s_output.plan.ao_damping_ms)) { return 0U; }
    s_output.status.process_current_before_correction_mA_x1000 = s_output.targets.current_mA_x1000;
    corrected = (int64_t)s_output.targets.current_mA_x1000 + s_output.plan.ao_correction_mA_x1000;
    /* 过程电流维持既有4至20mA范围，包含端点。 */
    if (corrected < SAFETY_AO_OUTPUT_CURRENT_MIN_MA_X1000) { corrected = SAFETY_AO_OUTPUT_CURRENT_MIN_MA_X1000; }
    if (corrected > SAFETY_AO_OUTPUT_CURRENT_MAX_MA_X1000) { corrected = SAFETY_AO_OUTPUT_CURRENT_MAX_MA_X1000; }
    target = corrected * INT64_C(1000);
    if (old->valid != 0U) {
        if (now_ms < old->calculated_at_ms ||
            old->correction_mA_x1000 != s_output.plan.ao_correction_mA_x1000 ||
            old->damping_ms != s_output.plan.ao_damping_ms ||
            old->limits.contract_generation != limits->contract_generation ||
            old->limits.minimum_correction_mA_x1000 != limits->minimum_correction_mA_x1000 ||
            old->limits.maximum_correction_mA_x1000 != limits->maximum_correction_mA_x1000 ||
            old->limits.maximum_damping_ms != limits->maximum_damping_ms ||
            old->current_x1000 < (int64_t)SAFETY_AO_OUTPUT_CURRENT_MIN_MA_X1000 * 1000 ||
            old->current_x1000 > (int64_t)SAFETY_AO_OUTPUT_CURRENT_MAX_MA_X1000 * 1000) { return 0U; }
        elapsed = now_ms - old->calculated_at_ms;
        if (elapsed > UINT32_MAX) { return 0U; }
        if (s_output.plan.ao_damping_ms != 0U) {
            delta = target - old->current_x1000;
            /* 差值绝对值不超过16000000且dt不超过UINT32_MAX，乘积可由有符号64位容纳。 */
            target = old->current_x1000 + (delta * (int64_t)elapsed) /
                (int64_t)((uint64_t)s_output.plan.ao_damping_ms + elapsed);
            s_output.status.process_damping_applied = 1U;
        }
    }
    next.current_x1000 = target; next.calculated_at_ms = now_ms;
    next.correction_mA_x1000 = s_output.plan.ao_correction_mA_x1000;
    next.damping_ms = s_output.plan.ao_damping_ms; next.limits = *limits; next.valid = 1U;
    s_output.proposed_process = next;
    s_output.targets.current_mA_x1000 = (uint32_t)((target + 500) / 1000);
    s_output.status.process_current_target_mA_x1000 = s_output.targets.current_mA_x1000;
    s_output.status.ao_process_contract_generation = limits->contract_generation;
    return 1U;
}

/* 不从ISR或屏蔽中断的调用域执行真实硬件操作。 */
static uint8_t AppInterfaceOutput_IsThread(void)
{
    return ((__get_IPSR() == 0U) && (__get_PRIMASK() == 0U)) ? 1U : 0U;
}

/* 身份匹配覆盖同一活动原票及动作，不借用仅同值的普通票据。 */
static uint8_t AppInterfaceOutput_Matches(
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action)
{
    return ((activity != NULL) && (action != NULL) &&
            (activity->owner == s_output.activity.owner) &&
            (activity->ticket == s_output.activity.ticket) &&
            (activity->generation == s_output.activity.generation) &&
            (action->type == s_output.action.type) &&
            (action->action_id == s_output.action.action_id) &&
            (action->direction == s_output.action.direction) &&
            (action->speed_x100 == s_output.action.speed_x100) &&
            (action->frequency_hz_x1000 == s_output.action.frequency_hz_x1000) &&
            (action->sample_counter == s_output.action.sample_counter) &&
            (action->position_01mm == s_output.action.position_01mm)) ? 1U : 0U;
}

/* 失败清理只调用原结果owner的RAM撤销，不使用失效资格再次触碰硬件。 */
static AppInterfaceEngineeringPortResult AppInterfaceOutput_Fail(
    AppInterfaceOutputStage stage, AppInterfaceOutputIoResult io)
{
    AppInterfaceOutputIoResult revoke;
    if (s_output.status.failed != 0U) {
        return (s_output.status.io.result == APP_INTERFACE_ENGINEERING_PORT_OK) ?
               APP_INTERFACE_ENGINEERING_PORT_FAILED : s_output.status.io.result;
    }
    if (io.raw_error != 0U) {
        io.result = APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    s_output.process_history.valid = 0U; s_output.proposed_process.valid = 0U;
    s_output.status.stage = stage;
    s_output.status.io = io;
    if (s_output.status.first_failure_stage == APP_INTERFACE_OUTPUT_STAGE_NONE) {
        s_output.status.first_failure_stage = stage;
        s_output.status.first_failure_io = io;
    }
    s_output.status.failed = 1U;
    if (stage == APP_INTERFACE_OUTPUT_STAGE_AO_FEEDBACK) {
        AppInterfaceEngineering_ReportOutputFault(APP_INTERFACE_FAULT_AO_FEEDBACK, io.raw_error);
    } else if (stage == APP_INTERFACE_OUTPUT_STAGE_RELAY_FEEDBACK) {
        AppInterfaceEngineering_ReportOutputFault(APP_INTERFACE_FAULT_RELAY_FEEDBACK, io.raw_error);
    }
    s_output.complete = 0U;
    if ((s_output.bound != 0U) && (s_output.status.active != 0U)) {
        revoke = s_output.ops.RevokeResult(s_output.context, &s_output.activity, &s_output.action);
        s_output.status.revoke_raw_error = revoke.raw_error;
        s_output.status.result_revoked =
            ((revoke.result == APP_INTERFACE_ENGINEERING_PORT_OK) &&
             (revoke.raw_error == 0U)) ? 1U : 0U;
    }
    return (io.result == APP_INTERFACE_ENGINEERING_PORT_OK) ?
           APP_INTERFACE_ENGINEERING_PORT_FAILED : io.result;
    /* printf("异常过程仅保留原首因与查询字段：后续物理保护尚待推进，此处禁止同步输出\r\n"); */
}

/* 本地拒绝与底层原始错误分开，绝不创造NO_ERROR回执。 */
static AppInterfaceEngineeringPortResult AppInterfaceOutput_Reject(AppInterfaceOutputStage stage)
{
    const AppInterfaceOutputIoResult io = {APP_INTERFACE_ENGINEERING_PORT_FAILED, 0U};
    return AppInterfaceOutput_Fail(stage, io);
}

/*
 * 函数用途：同票组合结果到期时立即撤销发布并排原超时收容，不继续保持过程输出。
 * 调用场景：真实时钟采集之后、输出有界操作及周期维护之前。
 * 关键约束：只使用原结果引用截止，不改阈值；取消/既有故障不重新分类，物理报警和停机仍由原TRIP聚合。
 */
static uint8_t AppInterfaceOutput_ExpireResult(uint64_t now_ms)
{
    if (s_output.status.active != 1U || s_output.status.failed != 0U ||
        s_output.plan.targets.mode != SAFETY_OUTPUT_TARGETS_MODE_PROCESS ||
        s_output.action.type != SAFETY_RUNTIME_ACTION_RESULT_PUBLISH ||
        s_output.result_reference.owner == NULL || s_output.result_reference.ticket == 0U ||
        s_output.result_reference.valid_until_ms == 0U ||
        now_ms < s_output.result_reference.valid_until_ms ||
        AppInterfaceEngineering_ShouldInvalidateSamples() != 0U) { return 0U; }
    /* 若调用域失去可信身份仍失败关闭，不把未接收的超时报告解释成成功。 */
    const uint8_t reported = AppInterfaceEngineering_ReportInputSnapshotTimeout(&s_output.activity);
    (void)AppInterfaceOutput_Reject(APP_INTERFACE_OUTPUT_STAGE_RESULT);
    return reported != 0U ? 1U : 2U;
}

/* 全部时间来自绑定真实时钟，过去或未来的反馈不能自行挪到当前时刻。 */
static uint8_t AppInterfaceOutput_Now(uint64_t *now_ms)
{
    uint64_t now = 0U;
    if ((s_output.ops.Clock(s_output.context, &now) != 1U) ||
        ((s_output.clock_seen != 0U) && (now < s_output.last_now_ms))) {
        s_output.status.authority_lost = 1U;
        s_output.hardware_inhibited = 1U;
        (void)AppInterfaceOutput_Reject(APP_INTERFACE_OUTPUT_STAGE_CLOCK);
        return 0U;
    }
    s_output.last_now_ms = now;
    s_output.clock_seen = 1U;
    *now_ms = now;
    if (AppInterfaceOutput_ExpireResult(now) != 0U) { return 0U; }
    return 1U;
}

/* 权限一旦丢失就不再向本动作硬件provider发新请求。 */
static uint8_t AppInterfaceOutput_CheckAuthority(void)
{
    AppInterfaceOutputIoResult io;
    if (s_output.status.authority_lost != 0U) {
        return 0U;
    }
    io = s_output.ops.CheckAuthority(s_output.context, &s_output.activity,
                                     &s_output.action, &s_output.authority);
    if ((io.result != APP_INTERFACE_ENGINEERING_PORT_OK) || (io.raw_error != 0U)) {
        s_output.status.authority_lost = 1U;
        s_output.hardware_inhibited = 1U;
        (void)AppInterfaceOutput_Fail(APP_INTERFACE_OUTPUT_STAGE_AUTHORITY, io);
        return 0U;
    }
    return 1U;
}

/* 每个有界操作之前重验绝对期限和实际权限，不在重试时延长期限。 */
static uint8_t AppInterfaceOutput_CanOperate(uint64_t *now_ms)
{
    if (AppInterfaceOutput_Now(now_ms) == 0U) {
        return 0U;
    }
    if (*now_ms >= s_output.status.deadline_ms) {
        (void)AppInterfaceOutput_Reject(APP_INTERFACE_OUTPUT_STAGE_DEADLINE);
        return 0U;
    }
    return AppInterfaceOutput_CheckAuthority();
}

/* 校验真实事实绑定及时间；序列和是否新鲜在消费反馈时继续核验。 */
static uint8_t AppInterfaceOutput_IsFact(const AppInterfaceOutputFact *fact, uint64_t now_ms)
{
    return ((fact->activity_generation == s_output.activity.generation) &&
            (fact->authority_generation == s_output.authority.generation) &&
            (fact->action_id == s_output.action.action_id) &&
            (fact->captured_at_ms >= s_output.plan.action_started_ms) &&
            (fact->captured_at_ms <= now_ms) &&
            (fact->captured_at_ms < s_output.status.deadline_ms)) ? 1U : 0U;
}

/* 完整真实依赖只绑定一次；关闭AO时其专属回调可缺省但不能被调用。 */
uint8_t AppInterfaceOutputPort_Bind(const AppInterfaceOutputPortOps *ops, void *context)
{
    if ((AppInterfaceOutput_IsThread() == 0U) || (s_output.bound != 0U) ||
        (ops == NULL) || (ops->Clock == NULL) || (ops->CapturePlan == NULL) ||
        (ops->CaptureAuthority == NULL) || (ops->CheckAuthority == NULL) ||
        (ops->RevokeResult == NULL) || (ops->PrepareResult == NULL) ||
        (ops->CommitResult == NULL) || (ops->WriteRelays == NULL) ||
        (ops->ReadRelayFeedback == NULL) || (ops->MaintainAo == NULL)) {
        return 0U;
    }
    s_output.ops = *ops;
    s_output.context = context;
    s_output.bound = 1U;
    return 1U;
}

/* 不借已完成输出动作的权限/截止；维护后端独立核同一持有权窗口。 */
AppInterfaceOutputIoResult AppInterfaceOutputPort_MaintainAo(
    void *context, const AppInterfaceEngineeringActivity *activity, uint64_t now_ms)
{
    AppInterfaceOutputIoResult io = {APP_INTERFACE_ENGINEERING_PORT_NOT_READY, 0U};
    if ((AppInterfaceOutput_IsThread() == 0U) || (s_output.bound != 1U) ||
        (context != s_output.context) || (activity == NULL) ||
        (activity->owner == NULL) || (activity->ticket == 0U) ||
        (activity->generation == 0U)) { return io; }
    if (s_output.status.active == 1U && s_output.status.failed == 0U &&
        activity->owner == s_output.activity.owner && activity->ticket == s_output.activity.ticket &&
        activity->generation == s_output.activity.generation) {
        uint64_t observed_ms = 0U;
        /* 已完成输出动作也要在线程维护时观察原结果截止，不能等下次查询或通信超时才撤旧值。 */
        if (s_output.ops.Clock(context, &observed_ms) != 1U || observed_ms < now_ms ||
            (s_output.clock_seen != 0U && observed_ms < s_output.last_now_ms)) {
            io.result = APP_INTERFACE_ENGINEERING_PORT_FAILED;
            s_output.status.maintenance_io = io;
            return io;
        }
        if (AppInterfaceOutput_ExpireResult(observed_ms) == 2U) {
            /* 过期事实存在但无法绑定当前运行活动时，返回真实域失败，不能靠维护成功覆盖。 */
            io.result = APP_INTERFACE_ENGINEERING_PORT_FAILED;
            s_output.status.maintenance_io = io;
            return io;
        }
    }
    /* 到期只排故障；原AO维护仍返回真实调用结果，不伪造维护成功。原Engine当轮消费待处理故障并发TRIP。 */
    io = s_output.ops.MaintainAo(context, activity, now_ms);
    s_output.status.maintenance_io = io;
    return io;
}

/* 不要求仍持有效硬件资格，确保失权也能请求原owner作RAM清理。 */
AppInterfaceOutputIoResult AppInterfaceOutputPort_InvalidateResult(
    void *context, const AppInterfaceEngineeringActivity *activity)
{
    AppInterfaceOutputIoResult io = {APP_INTERFACE_ENGINEERING_PORT_NOT_READY, 0U};
    SafetyRuntimeAction revoke_action = {0};
    uint8_t same_activity;

    if ((AppInterfaceOutput_IsThread() == 0U) || (s_output.bound == 0U) ||
        (context != s_output.context) || (activity == NULL) ||
        (activity->owner == NULL) || (activity->ticket == 0U) || (activity->generation == 0U)) {
        return io;
    }
    same_activity = (uint8_t)((s_output.status.active == 1U) &&
        (activity->owner == s_output.activity.owner) &&
        (activity->ticket == s_output.activity.ticket) &&
        (activity->generation == s_output.activity.generation));
    if ((s_output.status.active == 1U) && (same_activity == 0U) &&
        (s_output.result_invalidated != 1U)) { return io; }
    /* 首次输出前或上一活动失效后，须取原owner真实RAM撤销回执；空动作不是输出权限或硬件完成。 */
    if (same_activity != 0U) { revoke_action = s_output.action; }
    else { revoke_action.type = SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE; }
    s_output.result_invalidated = 1U;
    s_output.process_history.valid = 0U; s_output.proposed_process.valid = 0U;
    s_output.complete = 0U;
    s_output.result_prepared = 0U;
    io = s_output.ops.RevokeResult(context, activity, &revoke_action);
    s_output.status.revoke_raw_error = io.raw_error;
    s_output.status.result_revoked =
        ((io.result == APP_INTERFACE_ENGINEERING_PORT_OK) && (io.raw_error == 0U)) ? 1U : 0U;
    if (io.raw_error != 0U) {
        io.result = APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    if ((io.result != APP_INTERFACE_ENGINEERING_PORT_OK) &&
        (s_output.status.first_failure_stage == APP_INTERFACE_OUTPUT_STAGE_NONE)) {
        s_output.status.first_failure_stage = APP_INTERFACE_OUTPUT_STAGE_REVOKE;
        s_output.status.first_failure_io = io;
    }
    return io;
}

/* 按原目标计算完整一组输出；只有物理反馈闭合后才允许结果提交。 */
static AppInterfaceEngineeringPortResult AppInterfaceOutput_BeginMode(
    void *context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, const SafetyRuntimeTickObservation *observation,
    SafetyOutputTargetsMode mode, uint64_t independent_issued_at_ms,
    uint64_t independent_deadline_ms)
{
    AppInterfaceOutputIoResult io;
    AppInterfaceOutputIoResult revoke;
    AppInterfaceOutputIoResult first_write_error = {APP_INTERFACE_ENGINEERING_PORT_OK, 0U};
    AppInterfaceOutputStage first_write_stage = APP_INTERFACE_OUTPUT_STAGE_NONE;
    AppInterfaceOutputIoResult saved_first_failure = {APP_INTERFACE_ENGINEERING_PORT_OK, 0U};
    AppInterfaceOutputStage saved_first_failure_stage = APP_INTERFACE_OUTPUT_STAGE_NONE;
    uint64_t now_ms = 0U;
    uint64_t action_started_ms = 0U;
    uint64_t action_deadline_ms = 0U;
    uint32_t resources = 0U;
    uint32_t relay_mask;
    uint8_t same_activity;
    uint8_t trip_retry;

    if ((AppInterfaceOutput_IsThread() == 0U) || (s_output.bound == 0U) ||
        (context != s_output.context) || (activity == NULL) || (action == NULL) ||
        (activity->owner == NULL) || (activity->ticket == 0U) ||
        (activity->ticket == UINT64_MAX) || (activity->generation == 0U) ||
        (activity->generation == UINT32_MAX) || (action->action_id == 0U) ||
        (s_output.hardware_inhibited != 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    /* 包括TRIP在内都从原核取窗；外层参数只能确认该窗口，不能另外签期限。 */
    if (AppInterfaceEngineering_ReadActionWindow(activity, action,
            &action_started_ms, &action_deadline_ms) != APP_INTERFACE_ENGINEERING_PORT_OK) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if ((action_deadline_ms <= action_started_ms) || (action_deadline_ms == UINT64_MAX) ||
        ((action->type == SAFETY_RUNTIME_ACTION_TRIP) &&
         ((independent_issued_at_ms != action_started_ms) ||
          (independent_deadline_ms != action_deadline_ms)))) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    same_activity = ((s_output.status.active != 0U) &&
        (activity->owner == s_output.activity.owner) &&
        (activity->ticket == s_output.activity.ticket) &&
        (activity->generation == s_output.activity.generation)) ? 1U : 0U;
    trip_retry = ((same_activity != 0U) &&
        (action->type == SAFETY_RUNTIME_ACTION_TRIP) &&
        (s_output.action.type == SAFETY_RUNTIME_ACTION_TRIP) &&
        (action->action_id == s_output.action.action_id) &&
        (action_started_ms > s_output.action_issued_at_ms) &&
        (action_deadline_ms > s_output.action_deadline_ms)) ? 1U : 0U;
    if ((s_output.status.active != 0U) &&
        (AppInterfaceOutput_Matches(activity, action) != 0U) && (trip_retry == 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if ((same_activity != 0U) && (action->action_id <= s_output.action.action_id) &&
        (trip_retry == 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if ((s_output.status.active != 0U) && (s_output.complete == 0U) &&
        (s_output.result_invalidated == 0U) &&
        (action->type != SAFETY_RUNTIME_ACTION_TRIP)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if ((same_activity != 0U) && (action->type == SAFETY_RUNTIME_ACTION_TRIP)) {
        saved_first_failure_stage = s_output.status.first_failure_stage;
        saved_first_failure = s_output.status.first_failure_io;
    }
    /* 阻尼历史不跨活动，也不跨未就绪/故障边界。 */
    if (same_activity == 0U || mode != SAFETY_OUTPUT_TARGETS_MODE_PROCESS) {
        s_output.process_history.valid = 0U;
    }
    s_output.proposed_process.valid = 0U;
    /* TRIP可以抢占旧待提交输出，但仍先由原结果owner作RAM撤销。 */
    s_output.activity = *activity;
    s_output.action = *action;
    s_output.action_issued_at_ms = action_started_ms;
    s_output.action_deadline_ms = action_deadline_ms;
    (void)memset(&s_output.status, 0, sizeof(s_output.status));
    s_output.status.first_failure_stage = saved_first_failure_stage;
    s_output.status.first_failure_io = saved_first_failure;
    (void)memset(&s_output.plan, 0, sizeof(s_output.plan));
    (void)memset(&s_output.targets, 0, sizeof(s_output.targets));
    (void)memset(&s_output.authority, 0, sizeof(s_output.authority));
    (void)memset(&s_output.result_reference, 0, sizeof(s_output.result_reference));
    (void)memset(&s_output.ao_applied, 0, sizeof(s_output.ao_applied));
    (void)memset(&s_output.relay_applied, 0, sizeof(s_output.relay_applied));
    s_output.complete = 0U;
    s_output.result_prepared = 0U;
    s_output.result_invalidated = 0U;
    s_output.ao_sequence_seen = 0U;
    s_output.relay_sequence_seen = 0U;
    s_output.relay_stable = 0U;
    s_output.status.active = 1U;
    revoke = s_output.ops.RevokeResult(context, activity, action);
    s_output.status.revoke_raw_error = revoke.raw_error;
    if ((revoke.result != APP_INTERFACE_ENGINEERING_PORT_OK) || (revoke.raw_error != 0U)) {
        return AppInterfaceOutput_Fail(APP_INTERFACE_OUTPUT_STAGE_REVOKE, revoke);
    }
    s_output.status.result_revoked = 1U;
    io = s_output.ops.CapturePlan(context, activity, action, &s_output.plan);
    if ((io.result != APP_INTERFACE_ENGINEERING_PORT_OK) || (io.raw_error != 0U)) {
        return AppInterfaceOutput_Fail(APP_INTERFACE_OUTPUT_STAGE_PLAN, io);
    }
    if ((s_output.plan.action_started_ms != action_started_ms) ||
        (s_output.plan.action_deadline_ms != action_deadline_ms)) {
        return AppInterfaceOutput_Reject(APP_INTERFACE_OUTPUT_STAGE_PLAN);
    }
    /* 普通动作与TRIP分别使用已取得的真实窗口，后续Poll只消费该固定期限。 */
    if (AppInterfaceOutput_Now(&now_ms) == 0U) {
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    if ((s_output.plan.action_started_ms > now_ms) ||
        (s_output.plan.action_deadline_ms <= now_ms) ||
        (s_output.plan.action_deadline_ms <= s_output.plan.action_started_ms) ||
        (s_output.plan.maximum_feedback_age_ms == 0U)) {
        return AppInterfaceOutput_Reject(APP_INTERFACE_OUTPUT_STAGE_PLAN);
    }
    s_output.status.deadline_ms = s_output.plan.action_deadline_ms;
    s_output.plan.targets.mode = mode;
    if (mode == SAFETY_OUTPUT_TARGETS_MODE_PROCESS) {
        if ((observation == NULL) || (observation->transition_valid != 1U) ||
            (observation->reserved_zero != 0U) ||
            (SafetyFixedFrequency_TransitionIsCanonical(&s_output.plan.fixed_frequency,
                &observation->transition) != 1U) ||
            (observation->transition.next_state.result_valid != 1U) ||
            (observation->transition.input.sample_counter != action->sample_counter) ||
            (observation->transition.input.current_frequency_hz_x1000 != action->frequency_hz_x1000) ||
            (s_output.plan.targets.value_01mm != action->position_01mm)) {
            return AppInterfaceOutput_Reject(APP_INTERFACE_OUTPUT_STAGE_RESULT);
        }
        if ((s_output.plan.targets.ao_participation == SAFETY_AO_PARTICIPATION_ENABLED) &&
            !AppInterfaceOutputPort_AoProcessConfigValid(&s_output.plan.ao_process_limits,
                s_output.plan.ao_correction_mA_x1000, s_output.plan.ao_damping_ms)) {
            return AppInterfaceOutput_Reject(APP_INTERFACE_OUTPUT_STAGE_AO_CONTRACT);
        }
    }
    s_output.status.target_status = SafetyOutputTargets_Build(&s_output.plan.targets, &s_output.targets);
    if (s_output.status.target_status.code != SAFETY_OUTPUT_TARGETS_RESULT_OK) {
        return AppInterfaceOutput_Reject(APP_INTERFACE_OUTPUT_STAGE_TARGETS);
    }
    relay_mask = SafetyOutputTargets_RelayMask(&s_output.targets);
    if (relay_mask != 0U) { resources |= APP_INTERFACE_OUTPUT_RIGHT_RELAYS; }
    if (s_output.targets.ao_participation == SAFETY_AO_PARTICIPATION_ENABLED) {
        if (mode == SAFETY_OUTPUT_TARGETS_MODE_PROCESS && !AppInterfaceOutput_PrepareAoProcess(now_ms)) {
            return AppInterfaceOutput_Reject(APP_INTERFACE_OUTPUT_STAGE_AO_CONTRACT);
        }
        if ((s_output.ops.WriteAo == NULL) || (s_output.ops.ReadAoFeedback == NULL)) {
            const AppInterfaceOutputIoResult missing = {APP_INTERFACE_ENGINEERING_PORT_NOT_READY, 0U};
            return AppInterfaceOutput_Fail(APP_INTERFACE_OUTPUT_STAGE_AUTHORITY, missing);
        }
        resources |= APP_INTERFACE_OUTPUT_RIGHT_AO;
    }
    if (mode == SAFETY_OUTPUT_TARGETS_MODE_PROCESS) {
        io = s_output.ops.PrepareResult(context, activity, action, observation, &s_output.result_reference);
        if ((io.result != APP_INTERFACE_ENGINEERING_PORT_OK) || (io.raw_error != 0U)) {
            return AppInterfaceOutput_Fail(APP_INTERFACE_OUTPUT_STAGE_RESULT, io);
        }
        if ((s_output.result_reference.owner == NULL) || (s_output.result_reference.ticket == 0U) ||
            (s_output.result_reference.ticket == UINT64_MAX) ||
            (s_output.result_reference.generation == 0U) ||
            (s_output.result_reference.generation == UINT32_MAX) ||
            (s_output.result_reference.valid_until_ms <= now_ms)) {
            return AppInterfaceOutput_Reject(APP_INTERFACE_OUTPUT_STAGE_RESULT);
        }
        s_output.result_prepared = 1U;
        if (s_output.result_reference.valid_until_ms < s_output.status.deadline_ms) {
            s_output.status.deadline_ms = s_output.result_reference.valid_until_ms;
        }
    }
    io = s_output.ops.CaptureAuthority(context, activity, action, resources, &s_output.authority);
    if ((io.result != APP_INTERFACE_ENGINEERING_PORT_OK) || (io.raw_error != 0U)) {
        return AppInterfaceOutput_Fail(APP_INTERFACE_OUTPUT_STAGE_AUTHORITY, io);
    }
    if ((s_output.authority.owner == NULL) || (s_output.authority.ticket == 0U) ||
        (s_output.authority.ticket == UINT64_MAX) || (s_output.authority.generation == 0U) ||
        (s_output.authority.generation == UINT32_MAX) ||
        ((s_output.authority.resource_mask & resources) != resources)) {
        return AppInterfaceOutput_Reject(APP_INTERFACE_OUTPUT_STAGE_AUTHORITY);
    }
    /* 先提交参与的继电器，板级端口同时处理已继承的 AO 关闭义务。 */
    if (AppInterfaceOutput_CanOperate(&now_ms) == 0U) {
        return s_output.status.io.result;
    }
    io = s_output.ops.WriteRelays(context, activity, action, &s_output.authority,
                                  &s_output.targets, &s_output.relay_applied);
    s_output.status.relay_write_io = io;
    if ((io.result != APP_INTERFACE_ENGINEERING_PORT_OK) || (io.raw_error != 0U)) {
        first_write_error = io;
        first_write_stage = APP_INTERFACE_OUTPUT_STAGE_RELAY_WRITE;
    } else if (relay_mask != 0U) {
        if (AppInterfaceOutput_Now(&now_ms) == 0U) {
            return s_output.status.io.result;
        }
        if (AppInterfaceOutput_IsFact(&s_output.relay_applied, now_ms) == 0U) {
            first_write_error.result = APP_INTERFACE_ENGINEERING_PORT_FAILED;
            first_write_stage = APP_INTERFACE_OUTPUT_STAGE_RELAY_WRITE;
        }
    }
    /* 关闭AO完全跳过AO回调和SPI；其它写入失败也不虚构成功。 */
    if (s_output.targets.ao_participation == SAFETY_AO_PARTICIPATION_ENABLED) {
        if (AppInterfaceOutput_CanOperate(&now_ms) == 0U) {
            return s_output.status.io.result;
        }
        io = s_output.ops.WriteAo(context, activity, action, &s_output.authority,
                                  s_output.targets.current_mA_x1000, &s_output.ao_applied);
        s_output.status.ao_write_io = io;
        if ((io.result != APP_INTERFACE_ENGINEERING_PORT_OK) || (io.raw_error != 0U)) {
            if (first_write_stage == APP_INTERFACE_OUTPUT_STAGE_NONE) {
                first_write_error = io;
                first_write_stage = APP_INTERFACE_OUTPUT_STAGE_AO_WRITE;
            }
        } else {
            if (AppInterfaceOutput_Now(&now_ms) == 0U) {
                return s_output.status.io.result;
            }
            if ((AppInterfaceOutput_IsFact(&s_output.ao_applied, now_ms) == 0U) &&
                (first_write_stage == APP_INTERFACE_OUTPUT_STAGE_NONE)) {
                first_write_error.result = APP_INTERFACE_ENGINEERING_PORT_FAILED;
                first_write_stage = APP_INTERFACE_OUTPUT_STAGE_AO_WRITE;
            }
        }
    }
    if (first_write_stage != APP_INTERFACE_OUTPUT_STAGE_NONE) {
        return AppInterfaceOutput_Fail(first_write_stage, first_write_error);
    }
    s_output.status.stage = APP_INTERFACE_OUTPUT_STAGE_RELAY_WRITE;
    s_output.status.io.result = APP_INTERFACE_ENGINEERING_PORT_OK;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 原输出动作仅映射模式，不把计算出的目标作为硬件完成。 */
AppInterfaceEngineeringPortResult AppInterfaceOutputPort_Begin(
    void *context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, const SafetyRuntimeTickObservation *observation)
{
    if ((action == NULL) || ((action->type != SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) &&
        (action->type != SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE))) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    return AppInterfaceOutput_BeginMode(context, activity, action, observation,
        (action->type == SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) ?
        SAFETY_OUTPUT_TARGETS_MODE_PROCESS : SAFETY_OUTPUT_TARGETS_MODE_UNREADY, 0U, 0U);
}

/* TRIP 采用原 FAULT 目标，已启用的输出仍须等到新反馈。 */
AppInterfaceEngineeringPortResult AppInterfaceOutputPort_TripBegin(
    void *context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, const SafetyRuntimeTickObservation *observation)
{
    uint64_t issued_at_ms = 0U;
    uint64_t deadline_ms = 0U;
    if ((action == NULL) || (action->type != SAFETY_RUNTIME_ACTION_TRIP) ||
        (AppInterfaceEngineering_ReadActionWindow(activity, action, &issued_at_ms,
            &deadline_ms) != APP_INTERFACE_ENGINEERING_PORT_OK)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    return AppInterfaceOutputPort_TripBeginWithWindow(context, activity, action,
        observation, issued_at_ms, deadline_ms);
}

/* 只在原TRIP绝对窗口内提交收容，不能按调用时刻续期。 */
AppInterfaceEngineeringPortResult AppInterfaceOutputPort_TripBeginWithWindow(
    void *context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, const SafetyRuntimeTickObservation *observation,
    uint64_t issued_at_ms, uint64_t deadline_ms)
{
    if ((action == NULL) || (action->type != SAFETY_RUNTIME_ACTION_TRIP)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    return AppInterfaceOutput_BeginMode(context, activity, action, observation,
        SAFETY_OUTPUT_TARGETS_MODE_FAULT, issued_at_ms, deadline_ms);
}

/* 启动传感器前，UNREADY 先确认本次参与的输出。 */
AppInterfaceEngineeringPortResult AppInterfaceOutputPort_BeginUnready(
    void *context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, const SafetyRuntimeTickObservation *observation)
{
    if ((action == NULL) || ((action->type != SAFETY_RUNTIME_ACTION_SENSOR_START) &&
        (action->type != SAFETY_RUNTIME_ACTION_SENSOR_STOP))) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    /* 未提交START后的STOP同样只请求未就绪报警，仍核原活动/窗口/实物资格，不授过程值。 */
    return AppInterfaceOutput_BeginMode(context, activity, action, observation,
        SAFETY_OUTPUT_TARGETS_MODE_UNREADY, 0U, 0U);
}

/* 同一绝对期限内只消费动作后新诊断和四路反馈，不延长去抖等待。 */
AppInterfaceEngineeringPortResult AppInterfaceOutputPort_PollOutputs(
    void *context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, uint64_t now_ms,
    AppInterfaceOutputCompletion *out_completion)
{
    AppInterfaceOutputAoFeedback ao = {0};
    AppInterfaceOutputRelayFeedback relay = {0};
    AppInterfaceOutputIoResult io;
    uint64_t actual_now_ms = 0U;
    uint64_t action_issued_at_ms = 0U;
    uint64_t action_deadline_ms = 0U;
    uint8_t ao_ready = 1U;
    const uint32_t relay_mask = SafetyOutputTargets_RelayMask(&s_output.targets);
    uint8_t relay_ready = (relay_mask == 0U) ? 1U : 0U;

    if (out_completion == NULL) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    (void)memset(out_completion, 0, sizeof(*out_completion));
    if ((AppInterfaceOutput_IsThread() == 0U) || (s_output.bound == 0U) ||
        (context != s_output.context) || (s_output.status.active == 0U) ||
        ((s_output.result_invalidated != 0U) &&
         (s_output.plan.targets.mode == SAFETY_OUTPUT_TARGETS_MODE_PROCESS)) ||
        (AppInterfaceOutput_Matches(activity, action) == 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    /* 同ID的原核TRIP重试也必须按窗口区分，不能把旧反馈借给新窗口。 */
    if ((AppInterfaceEngineering_ReadActionWindow(activity, action, &action_issued_at_ms,
            &action_deadline_ms) != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (action_issued_at_ms != s_output.action_issued_at_ms) ||
        (action_deadline_ms != s_output.action_deadline_ms)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if (s_output.status.failed != 0U) {
        return (s_output.status.io.result == APP_INTERFACE_ENGINEERING_PORT_OK) ?
            APP_INTERFACE_ENGINEERING_PORT_FAILED : s_output.status.io.result;
    }
    if (AppInterfaceOutput_CanOperate(&actual_now_ms) == 0U) {
        return s_output.status.io.result;
    }
    if (now_ms > actual_now_ms) {
        return AppInterfaceOutput_Reject(APP_INTERFACE_OUTPUT_STAGE_CLOCK);
    }
    if (s_output.complete != 0U) {
        if ((action->type == SAFETY_RUNTIME_ACTION_TRIP) ||
            (action->type == SAFETY_RUNTIME_ACTION_SENSOR_START) ||
            (action->type == SAFETY_RUNTIME_ACTION_SENSOR_STOP)) {
            /* 聚合等待其它子事实期间继续读新反馈，不重写输出或重起期限。 */
            s_output.complete = 0U;
        } else {
            if ((actual_now_ms - s_output.confirmed_at_ms) > s_output.plan.maximum_feedback_age_ms) {
                return AppInterfaceOutput_Reject(APP_INTERFACE_OUTPUT_STAGE_DEADLINE);
            }
            goto completed;
        }
    }
    if (s_output.targets.ao_participation == SAFETY_AO_PARTICIPATION_ENABLED) {
        io = s_output.ops.ReadAoFeedback(context, activity, action, &s_output.authority, &ao);
        s_output.status.ao_feedback = ao;
        if ((io.raw_error != 0U) || ((io.result != APP_INTERFACE_ENGINEERING_PORT_OK) &&
            (io.result != APP_INTERFACE_ENGINEERING_PORT_PENDING) &&
            (io.result != APP_INTERFACE_ENGINEERING_PORT_NOT_READY))) {
            return AppInterfaceOutput_Fail(APP_INTERFACE_OUTPUT_STAGE_AO_FEEDBACK, io);
        }
        ao_ready = 0U;
        if (io.result == APP_INTERFACE_ENGINEERING_PORT_OK) {
            if ((AppInterfaceOutput_Now(&actual_now_ms) == 0U) ||
                (AppInterfaceOutput_IsFact(&ao.fact, actual_now_ms) == 0U) ||
                (ao.fact.captured_at_ms <= s_output.ao_applied.captured_at_ms) ||
                ((actual_now_ms - ao.fact.captured_at_ms) > s_output.plan.maximum_feedback_age_ms) ||
                (ao.diagnostics_complete != 1U) || (ao.control_verified != 1U) ||
                (ao.protection_1s_verified != 1U) || (ao.output_path_confirmed != 1U) ||
                (ao.fault_flags != 0U) || (ao.fault_register != 0U) ||
                (ao.current_write_confirmed != 1U) ||
                (ao.written_current_mA_x1000 != s_output.targets.current_mA_x1000) ||
                (ao.terminal_measurement_valid > 1U) ||
                ((ao.terminal_measurement_valid == 1U) &&
                 (ao.confirmed_current_mA_x1000 != s_output.targets.current_mA_x1000))) {
                return AppInterfaceOutput_Reject(APP_INTERFACE_OUTPUT_STAGE_AO_FEEDBACK);
            }
            if ((s_output.ao_sequence_seen == 0U) ||
                ((ao.fact.sample_sequence > s_output.last_ao_sequence) &&
                 (ao.fact.captured_at_ms >= s_output.last_ao_capture_ms))) {
                s_output.last_ao_sequence = ao.fact.sample_sequence;
                s_output.last_ao_capture_ms = ao.fact.captured_at_ms;
                s_output.ao_sequence_seen = 1U;
                ao_ready = 1U;
            }
        }
    }
    if (relay_mask != 0U) {
        if (AppInterfaceOutput_CanOperate(&actual_now_ms) == 0U) {
            return s_output.status.io.result;
        }
        io = s_output.ops.ReadRelayFeedback(context, activity, action, &s_output.authority, &relay);
        if (io.raw_error != 0U) {
            return AppInterfaceOutput_Fail(APP_INTERFACE_OUTPUT_STAGE_RELAY_FEEDBACK, io);
        }
        if ((io.result == APP_INTERFACE_ENGINEERING_PORT_PENDING) ||
            (io.result == APP_INTERFACE_ENGINEERING_PORT_NOT_READY)) {
            return APP_INTERFACE_ENGINEERING_PORT_PENDING;
        }
        if (io.result != APP_INTERFACE_ENGINEERING_PORT_OK) {
            return AppInterfaceOutput_Fail(APP_INTERFACE_OUTPUT_STAGE_RELAY_FEEDBACK, io);
        }
        if ((AppInterfaceOutput_Now(&actual_now_ms) == 0U) ||
            (AppInterfaceOutput_IsFact(&relay.fact, actual_now_ms) == 0U) ||
            (relay.fact.captured_at_ms <= s_output.relay_applied.captured_at_ms) ||
            ((actual_now_ms - relay.fact.captured_at_ms) > s_output.plan.maximum_feedback_age_ms)) {
            return AppInterfaceOutput_Reject(APP_INTERFACE_OUTPUT_STAGE_RELAY_FEEDBACK);
        }
        if ((s_output.relay_sequence_seen != 0U) &&
            ((relay.fact.sample_sequence <= s_output.last_relay_sequence) ||
             (relay.fact.captured_at_ms < s_output.last_relay_capture_ms))) {
            return APP_INTERFACE_ENGINEERING_PORT_PENDING;
        }
        if ((s_output.relay_sequence_seen != 0U) &&
            ((relay.fact.captured_at_ms - s_output.last_relay_capture_ms) >
             s_output.plan.maximum_feedback_age_ms)) {
            s_output.relay_stable = 0U;
        }
        s_output.last_relay_sequence = relay.fact.sample_sequence;
        s_output.last_relay_capture_ms = relay.fact.captured_at_ms;
        s_output.relay_sequence_seen = 1U;
        s_output.status.relay_feedback = SafetyOutputTargets_CheckRelayFeedback(
            &s_output.targets, relay.nc_high_mask, relay.no_high_mask, relay.available_mask);
        if (s_output.status.relay_feedback.code == SAFETY_OUTPUT_RELAY_FEEDBACK_MATCH) {
            if (s_output.relay_stable == 0U) {
                s_output.relay_stable = 1U;
                s_output.relay_stable_since_ms = relay.fact.captured_at_ms;
            }
            relay_ready = ((relay.fact.captured_at_ms - s_output.relay_stable_since_ms) >=
                           s_output.plan.relay_stable_ms) ? 1U : 0U;
        } else {
            s_output.relay_stable = 0U;
            if ((s_output.status.relay_feedback.code != SAFETY_OUTPUT_RELAY_FEEDBACK_MISMATCH) &&
                (s_output.status.relay_feedback.code != SAFETY_OUTPUT_RELAY_FEEDBACK_UNAVAILABLE)) {
                return AppInterfaceOutput_Reject(APP_INTERFACE_OUTPUT_STAGE_RELAY_FEEDBACK);
            }
        }
    }
    AppInterfaceEngineering_NoteOutputWait(activity, action,
        (uint8_t)(ao_ready == 0U), (uint8_t)(relay_ready == 0U));
    if ((ao_ready == 0U) || (relay_ready == 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_PENDING;
    }
    if (AppInterfaceOutput_CanOperate(&actual_now_ms) == 0U) {
        return s_output.status.io.result;
    }
    if (((s_output.targets.ao_participation == SAFETY_AO_PARTICIPATION_ENABLED) &&
         ((actual_now_ms - s_output.last_ao_capture_ms) > s_output.plan.maximum_feedback_age_ms)) ||
        ((relay_mask != 0U) &&
         ((actual_now_ms - s_output.last_relay_capture_ms) > s_output.plan.maximum_feedback_age_ms))) {
        return APP_INTERFACE_ENGINEERING_PORT_PENDING;
    }
    if (s_output.plan.targets.mode == SAFETY_OUTPUT_TARGETS_MODE_PROCESS) {
        if ((s_output.result_prepared == 0U) ||
            (actual_now_ms >= s_output.result_reference.valid_until_ms)) {
            return AppInterfaceOutput_Reject(APP_INTERFACE_OUTPUT_STAGE_COMMIT);
        }
        io = s_output.ops.CommitResult(context, activity, action,
                                       &s_output.result_reference, actual_now_ms);
        if ((io.result != APP_INTERFACE_ENGINEERING_PORT_OK) || (io.raw_error != 0U)) {
            return AppInterfaceOutput_Fail(APP_INTERFACE_OUTPUT_STAGE_COMMIT, io);
        }
        s_output.result_prepared = 0U;
        s_output.status.result_revoked = 0U;
        if ((AppInterfaceOutput_Now(&actual_now_ms) == 0U) ||
            (actual_now_ms >= s_output.status.deadline_ms) ||
            (AppInterfaceOutput_CheckAuthority() == 0U)) {
            return AppInterfaceOutput_Reject(APP_INTERFACE_OUTPUT_STAGE_COMMIT);
        }
    }
    if (s_output.plan.targets.mode == SAFETY_OUTPUT_TARGETS_MODE_PROCESS &&
        s_output.targets.ao_participation == SAFETY_AO_PARTICIPATION_ENABLED) {
        /* 仅同一动作输出反馈及结果提交成功后推进阻尼历史。 */
        s_output.process_history = s_output.proposed_process;
    }
    s_output.confirmed_at_ms = actual_now_ms;
    s_output.complete = 1U;
    s_output.status.stage = APP_INTERFACE_OUTPUT_STAGE_COMMIT;
    s_output.status.io.result = APP_INTERFACE_ENGINEERING_PORT_OK;

completed:
    out_completion->action_id = s_output.action.action_id;
    out_completion->activity_generation = s_output.activity.generation;
    out_completion->authority_generation = s_output.authority.generation;
    out_completion->outputs_confirmed_at_ms = s_output.confirmed_at_ms;
    out_completion->complete = 1U;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 只有普通输出动作可以直接形成完成事件；TRIP必须由上层聚合全部子动作。 */
AppInterfaceEngineeringPortResult AppInterfaceOutputPort_PollAction(
    void *context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, uint64_t now_ms, SafetyRuntimeEvent *out_event)
{
    AppInterfaceOutputCompletion completion = {0};
    AppInterfaceEngineeringPortResult result;
    if (out_event == NULL) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    (void)memset(out_event, 0, sizeof(*out_event));
    if ((action == NULL) || ((action->type != SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) &&
        (action->type != SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE))) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    result = AppInterfaceOutputPort_PollOutputs(context, activity, action, now_ms, &completion);
    if ((result == APP_INTERFACE_ENGINEERING_PORT_OK) && (completion.complete == 1U)) {
        out_event->type = SAFETY_RUNTIME_EVENT_ACTION_COMPLETED;
        out_event->now_ms = s_output.last_now_ms;
        out_event->action_id = completion.action_id;
        out_event->action_type = action->type;
        out_event->port_status = SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    }
    return result;
}

/* 查询只读原owner和RAM时钟，不能走会撤销发布的操作/权限失败路径。 */
AppInterfaceEngineeringPortResult AppInterfaceOutputPort_ReadCommittedResult(
    AppInterfaceOutputCommittedResult *out_result)
{
    AppInterfaceOutputCommittedResult candidate = {0};
    AppInterfaceOutputIoResult io;
    uint64_t now_ms = 0U;
    uint64_t completed_now_ms = 0U;

    if (out_result == NULL) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    (void)memset(out_result, 0, sizeof(*out_result));
    /* 取消/故障一经排队立即失效公共结果，不等运行核换态或输入owner执行撤销。 */
    if ((AppInterfaceOutput_IsThread() == 0U) || (s_output.bound == 0U) ||
        (AppInterfaceEngineering_ShouldInvalidateSamples() != 0U) ||
        (s_output.ops.ReadCommittedResult == NULL) ||
        (s_output.status.active == 0U) || (s_output.complete != 1U) ||
        (s_output.status.failed != 0U) || (s_output.status.authority_lost != 0U) ||
        (s_output.hardware_inhibited != 0U) || (s_output.status.result_revoked != 0U) ||
        (s_output.result_invalidated != 0U) ||
        (s_output.plan.targets.mode != SAFETY_OUTPUT_TARGETS_MODE_PROCESS) ||
        (s_output.action.type != SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) ||
        (s_output.result_reference.owner == NULL) ||
        (s_output.result_reference.ticket == 0U) ||
        (s_output.result_reference.ticket == UINT64_MAX) ||
        (s_output.result_reference.generation == 0U) ||
        (s_output.result_reference.generation == UINT32_MAX)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    /* 这里故意不调用Now/CheckAuthority/Fail：STAT?不能触发清理或硬件访问。 */
    if ((s_output.ops.Clock(s_output.context, &now_ms) != 1U) ||
        ((s_output.clock_seen != 0U) && (now_ms < s_output.last_now_ms)) ||
        (now_ms < s_output.confirmed_at_ms) ||
        (now_ms >= s_output.result_reference.valid_until_ms)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    io = s_output.ops.ReadCommittedResult(s_output.context, &s_output.activity,
        &s_output.action, &s_output.authority, &s_output.result_reference, now_ms, &candidate);
    if ((io.result != APP_INTERFACE_ENGINEERING_PORT_OK) || (io.raw_error != 0U) ||
        (candidate.valid != 1U) ||
        (candidate.generation != s_output.result_reference.generation) ||
        (candidate.action_id != s_output.action.action_id) ||
        (candidate.activity_generation != s_output.activity.generation) ||
        (candidate.reference.owner != s_output.result_reference.owner) ||
        (candidate.reference.ticket != s_output.result_reference.ticket) ||
        (candidate.reference.generation != s_output.result_reference.generation) ||
        (candidate.reference.valid_until_ms != s_output.result_reference.valid_until_ms) ||
        (candidate.position_01mm != s_output.action.position_01mm) ||
        (candidate.frequency_hz_x1000 != s_output.action.frequency_hz_x1000) ||
        (candidate.sample_counter != s_output.action.sample_counter)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if ((s_output.ops.Clock(s_output.context, &completed_now_ms) != 1U) ||
        (completed_now_ms < now_ms) ||
        (completed_now_ms >= candidate.reference.valid_until_ms)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    *out_result = candidate;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 只读保留原始底层错误和阶段，不把目标或缓存声明为物理输出证明。 */
uint8_t AppInterfaceOutputPort_Readback(AppInterfaceOutputReadback *out_readback)
{
    if (out_readback == NULL) {
        return 0U;
    }
    (void)memset(out_readback, 0, sizeof(*out_readback));
    if ((AppInterfaceOutput_IsThread() == 0U) || (s_output.bound == 0U)) {
        return 0U;
    }
    *out_readback = s_output.status;
    return 1U;
}
