/*
 * 模块职责：把工程运动动作绑定到一次实际命令提交和后续真实运动观察。
 * 资格边界：本端口不获取、不转换、不续期票据；原普通运动流程保持不变。
 */
#include "app_interface_motion_port.h"

#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)

#include "app_interface_thread_context.h"

#include <stddef.h>
#include <string.h>
#include "main.h"
#include "system_parameter.h"

/* 合同字段只有显式值才可用；此结构检查不代表合同已经获得批准。 */
static uint8_t AppInterfaceMotionPort_HasContract(const AppInterfaceMotionContract *contract)
{
    return (uint8_t)((contract != NULL) &&
        (((contract->velocity_model == APP_INTERFACE_MOTION_MODEL_FIXED_RATIO) &&
          (contract->raw_per_speed_num != 0U) && (contract->raw_per_speed_den != 0U)) ||
         ((contract->velocity_model == APP_INTERFACE_MOTION_MODEL_NATIVE_TAPE) &&
          (contract->raw_per_speed_num == 0U) && (contract->raw_per_speed_den == 0U) &&
          (contract->rounding == APP_INTERFACE_MOTION_ROUNDING_NEAREST))) &&
        ((contract->raw_positive_direction == SAFETY_FIXED_FREQUENCY_DIRECTION_UP) ||
         (contract->raw_positive_direction == SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN)) &&
        (contract->rounding >= APP_INTERFACE_MOTION_ROUNDING_EXACT) &&
        (contract->rounding <= APP_INTERFACE_MOTION_ROUNDING_NEAREST) &&
        (contract->min_speed_x100 != 0U) &&
        (contract->max_speed_x100 >= contract->min_speed_x100) &&
        (contract->stop_confirm_interval_ms != 0U) &&
        (contract->max_observation_span_ms != 0U) &&
        (contract->gstat_reject_mask != 0U) && (contract->drv_status_reject_mask != 0U));
}

/* 首错保留；失败记录不被新动作或后续成功观察擦除。 */
static AppInterfaceEngineeringPortResult AppInterfaceMotionPort_Fail(
    AppInterfaceMotionPortContext *context, uint32_t error)
{
    context->last_error = error;
    if (context->first_error == NO_ERROR) {
        context->first_error = error;
    }
    context->failed = 1U;
    return APP_INTERFACE_ENGINEERING_PORT_FAILED;
}

/* 不签发权限，不把普通票或看似非零的票当作已获得硬件资格。 */
static AppInterfaceEngineeringPortResult AppInterfaceMotionPort_CheckActivity(
    AppInterfaceMotionPortContext *context,
    const AppInterfaceEngineeringActivity *activity)
{
    AppInterfaceEngineeringPortResult result;

    if ((context == NULL) || (context->initialized == 0U) ||
        (context->check_activity == NULL) || (context->clock == NULL) ||
        (AppInterfaceMotionPort_HasContract(&context->contract) == 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if ((activity == NULL) || (activity->owner == NULL) ||
        (activity->ticket == UINT64_C(0)) || (activity->ticket == UINT64_MAX) ||
        (activity->generation == 0U) || (activity->generation == UINT32_MAX) ||
        (AppInterfaceContext_IsThread() == 0U)) {
        return AppInterfaceMotionPort_Fail(context, SYSTEM_CALL_CONDITION_ERROR);
    }
    result = context->check_activity(context->activity_context, activity);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
        return AppInterfaceMotionPort_Fail(context, SYSTEM_CALL_CONDITION_ERROR);
    }
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 同一批准时钟的真实值；不能为满足原核的严格时间关系人为加一。 */
static uint8_t AppInterfaceMotionPort_ReadTime(
    AppInterfaceMotionPortContext *context, uint64_t *now_ms)
{
    uint64_t captured = 0U;
    if ((context->clock(context->clock_context, &captured) != 1U) ||
        (captured < context->last_clock_ms)) {
        return 0U;
    }
    context->last_clock_ms = captured;
    *now_ms = captured;
    return 1U;
}

/* 所有除法及舍入均由显式机械合同决定，不从请求值构造反馈。 */
static uint8_t AppInterfaceMotionPort_ConvertRatio(
    uint64_t numerator, uint32_t denominator, AppInterfaceMotionRounding rounding,
    uint32_t *out_value)
{
    uint64_t quotient;
    uint64_t remainder;

    if (denominator == 0U) {
        return 0U;
    }
    quotient = numerator / denominator;
    remainder = numerator % denominator;
    if (rounding == APP_INTERFACE_MOTION_ROUNDING_EXACT) {
        if (remainder != 0U) {
            return 0U;
        }
    } else if (rounding == APP_INTERFACE_MOTION_ROUNDING_NEAREST) {
        if (remainder >= (((uint64_t)denominator + UINT64_C(1)) / UINT64_C(2))) {
            quotient++;
        }
    } else if (rounding != APP_INTERFACE_MOTION_ROUNDING_FLOOR) {
        return 0U;
    }
    if (quotient > UINT32_MAX) {
        return 0U;
    }
    *out_value = (uint32_t)quotient;
    return 1U;
}

/*
 * 函数用途：检查输入运动策略与同一机械合同的单位、极性及诊断边界。
 * 调用场景：绑定输入实现及每次转换真实反馈之前。
 * 关键约束：不补批准标志或默认值；速度范围两端必须按批准舍入政策可表示。
 */
static uint8_t AppInterfaceMotionPort_HasInputPolicy(
    const AppInterfaceMotionContract *contract,
    const AppInterfaceInputMotionPolicy *policy)
{
    uint32_t minimum_speed = 0U;
    uint32_t maximum_speed = 0U;
    int32_t up_sign;

    if ((AppInterfaceMotionPort_HasContract(contract) == 0U) || (policy == NULL)) {
        return 0U;
    }
    up_sign = (contract->raw_positive_direction == SAFETY_FIXED_FREQUENCY_DIRECTION_UP) ? 1 : -1;
    if ((policy->diagnostic_masks_approved != 1U) ||
        (policy->direction_and_speed_approved != 1U) ||
        (policy->up_raw_velocity_sign != up_sign) ||
        (policy->gstat_reject_mask != contract->gstat_reject_mask) ||
        (policy->drv_status_reject_mask != contract->drv_status_reject_mask) ||
        (policy->maximum_speed_x100 < contract->min_speed_x100) ||
        (policy->maximum_speed_x100 > contract->max_speed_x100) ||
        (policy->minimum_moving_raw_velocity == 0U) ||
        (policy->maximum_raw_velocity < policy->minimum_moving_raw_velocity) ||
        (policy->maximum_raw_velocity > UINT32_C(0x007FFFFF))) {
        return 0U;
    }
    /* 原生工程速度按实际卷筒位置换算。 */
    if (contract->velocity_model == APP_INTERFACE_MOTION_MODEL_NATIVE_TAPE) { return 1U; }
    if ((AppInterfaceMotionPort_ConvertRatio(
            (uint64_t)policy->minimum_moving_raw_velocity * contract->raw_per_speed_den,
            contract->raw_per_speed_num, contract->rounding, &minimum_speed) == 0U) ||
        (AppInterfaceMotionPort_ConvertRatio(
            (uint64_t)policy->maximum_raw_velocity * contract->raw_per_speed_den,
            contract->raw_per_speed_num, contract->rounding, &maximum_speed) == 0U) ||
        (minimum_speed == 0U) || (minimum_speed > maximum_speed) ||
        (maximum_speed < contract->min_speed_x100) ||
        (maximum_speed > policy->maximum_speed_x100)) {
        return 0U;
    }
    return 1U;
}

/*
 * 函数用途：逐字段比较已绑定的输入运动策略，防止运行中更换批准边界。
 * 调用场景：原输入端口提交实际驱动观测时。
 * 关键约束：不比较填充字节，不把结构完整性解释为硬件资格。
 */
static uint8_t AppInterfaceMotionPort_SameInputPolicy(
    const AppInterfaceInputMotionPolicy *left,
    const AppInterfaceInputMotionPolicy *right)
{
    return (uint8_t)((left->gstat_reject_mask == right->gstat_reject_mask) &&
        (left->drv_status_reject_mask == right->drv_status_reject_mask) &&
        (left->rampstat_reject_mask == right->rampstat_reject_mask) &&
        (left->up_raw_velocity_sign == right->up_raw_velocity_sign) &&
        (left->minimum_moving_raw_velocity == right->minimum_moving_raw_velocity) &&
        (left->maximum_raw_velocity == right->maximum_raw_velocity) &&
        (left->maximum_speed_x100 == right->maximum_speed_x100) &&
        (left->diagnostic_masks_approved == right->diagnostic_masks_approved) &&
        (left->direction_and_speed_approved == right->direction_and_speed_approved));
}

/*
 * 函数用途：将本次真实寄存器观测转换为输入端口的方向和物理速度。
 * 调用场景：同一安全活动的组合输入读取，不发出任何运动命令。
 * 关键约束：先后复核真实资格，只消费观测和批准合同；失败输出清零，不借用目标或缓存。
 */
static uint32_t MotionPort_LengthAtPosition(AppInterfaceMotionPortContext *context,
    const EncoderPositionSample *position, int32_t *length_01mm)
{
    int64_t coordinate = 0, length;
    if (position == NULL || length_01mm == NULL || position->sample_sequence == 0U ||
        context->position_conversion.raw_baseline_count != 0 ||
        context->position_conversion.polarity != SAFETY_POSITION_COORDINATE_POLARITY_SAME ||
        SafetyPositionCoordinate_Convert(&context->position_conversion,
            position->encoder_count, &coordinate) != SAFETY_POSITION_COORDINATE_RESULT_OK) {
        return PARAM_CONFIG_MISSING;
    }
    length = context->position_conversion.engineering_origin - coordinate;
    if (length < 0 || length > INT32_MAX) { return PARAM_RANGE_ERROR; }
    *length_01mm = (int32_t)length; return NO_ERROR;
}

/* 线程内读取新编码器并换算当前缆长，超龄保留错误。 */
static uint32_t MotionPort_ReadLength(AppInterfaceMotionPortContext *context,
    EncoderPositionSample *position, int32_t *length_01mm)
{
    uint64_t now_ms = 0U;
    if (Encoder_ReadPositionSample(position) != 1U ||
        AppInterfaceMotionPort_ReadTime(context, &now_ms) != 1U ||
        position->capture_at_ms > now_ms ||
        now_ms - position->capture_at_ms > context->contract.max_observation_span_ms) {
        return SYSTEM_CALL_CONDITION_ERROR;
    }
    return MotionPort_LengthAtPosition(context, position, length_01mm);
}

/* 同一实际运动端口采集反馈，原生换算绑定采集位置。 */
uint32_t AppInterfaceMotionPort_ReadObservation(AppInterfaceMotionPortContext *context,
    const AppInterfaceEngineeringActivity *activity, AppInterfaceEngineeringClockFn clock_fn,
    void *clock_context, MotorCtrlMotionObservation *observation)
{
    EncoderPositionSample position = {0};
    int32_t length = 0;
    uint32_t error;
    uint8_t needs_model;
    if (observation != NULL) { (void)memset(observation, 0, sizeof(*observation)); }
    if (AppInterfaceMotionPort_CheckActivity(context, activity) != APP_INTERFACE_ENGINEERING_PORT_OK ||
        observation == NULL || clock_fn != context->clock || clock_context != context->clock_context) {
        return SYSTEM_CALL_CONDITION_ERROR;
    }
    context->model_position_valid = 0U;
    /* 停机确认只用实际零速度；坐标或卷筒换算不可用也不能阻碍真实停止确认。 */
    needs_model = (uint8_t)(context->contract.velocity_model == APP_INTERFACE_MOTION_MODEL_NATIVE_TAPE &&
        !(context->attempted == 1U && context->action.type == SAFETY_RUNTIME_ACTION_MOTION_STOP &&
          AppInterfaceEngineering_SameActivity(activity, &context->activity)));
    if (needs_model != 0U) {
        error = MotionPort_ReadLength(context, &position, &length);
        if (error != NO_ERROR) { return error; }
    }
    error = MotorCtrl_ReadMotionObservation(clock_fn, clock_context, observation);
    if (error != NO_ERROR) { return error; }
    if (needs_model != 0U) {
        if (position.capture_at_ms > observation->read_started_at_ms ||
            observation->read_completed_at_ms < observation->read_started_at_ms ||
            observation->read_completed_at_ms - position.capture_at_ms > context->contract.max_observation_span_ms) {
            (void)memset(observation, 0, sizeof(*observation)); return SYSTEM_CALL_CONDITION_ERROR;
        }
        context->model_position = position;
        context->model_motion_started_ms = observation->read_started_at_ms;
        context->model_motion_completed_ms = observation->read_completed_at_ms;
        context->model_position_valid = 1U;
    }
    return NO_ERROR;
}

/* 按反馈同窗位置反算原工程速度，不复用命令值。 */
static uint8_t MotionPort_ObservedSpeed(AppInterfaceMotionPortContext *context,
    const MotorCtrlMotionObservation *observation, uint32_t magnitude, uint32_t *speed_x100)
{
    uint32_t ignored = 0U;
    int32_t length = 0;
    if (context->contract.velocity_model == APP_INTERFACE_MOTION_MODEL_FIXED_RATIO) {
        return AppInterfaceMotionPort_ConvertRatio((uint64_t)magnitude * context->contract.raw_per_speed_den,
            context->contract.raw_per_speed_num, context->contract.rounding, speed_x100);
    }
    if (context->model_position_valid != 1U ||
        context->model_motion_started_ms != observation->read_started_at_ms ||
        context->model_motion_completed_ms != observation->read_completed_at_ms ||
        MotionPort_LengthAtPosition(context, &context->model_position, &length) != NO_ERROR) { return 0U; }
    return (uint8_t)(MotorCtrl_ProjectInterfaceVelocity(0U, magnitude, length,
        &ignored, speed_x100) == NO_ERROR);
}

/* 这里只检查可表达性，不是实测或完成回执；保留原换算/来源错误，在安全写入前拒绝普通限幅后备值。 */
static uint32_t MotionPort_RequestedRaw(AppInterfaceMotionPortContext *context,
    uint32_t speed_x100, uint32_t *raw_magnitude)
{
    EncoderPositionSample position = {0};
    int32_t length = 0;
    uint32_t ignored = 0U, projected_back = 0U, error;
    context->requested_position_sequence = 0U;
    if (context->contract.velocity_model == APP_INTERFACE_MOTION_MODEL_FIXED_RATIO) {
        return AppInterfaceMotionPort_ConvertRatio((uint64_t)speed_x100 * context->contract.raw_per_speed_num,
            context->contract.raw_per_speed_den, context->contract.rounding, raw_magnitude) ?
            NO_ERROR : SYSTEM_CALCULATION_ERROR;
    }
    if (context->input_bound != 1U) { return PARAM_CONFIG_MISSING; }
    error = MotionPort_ReadLength(context, &position, &length);
    if (error != NO_ERROR) { return error; }
    error = MotorCtrl_ProjectInterfaceVelocity(speed_x100, 0U, length, raw_magnitude, &ignored);
    if (error != NO_ERROR) { return error; }
    if (*raw_magnitude < context->input_policy.minimum_moving_raw_velocity ||
        *raw_magnitude > context->input_policy.maximum_raw_velocity) { return PARAM_RANGE_ERROR; }
    error = MotorCtrl_ProjectInterfaceVelocity(0U, *raw_magnitude, length, &ignored, &projected_back);
    if (error != NO_ERROR) { return error; }
    if (projected_back != speed_x100) { return PARAM_RANGE_ERROR; }
    context->requested_position_at_ms = position.capture_at_ms;
    context->requested_position_sequence = position.sample_sequence;
    return NO_ERROR;
}

/* 核真实方向/原始限值/诊断状态，固定比例与原生模型共用拒绝边界。 */
static AppInterfaceEngineeringPortResult AppInterfaceMotionPort_CheckInputMotion(
    void *opaque_context, const AppInterfaceEngineeringActivity *activity,
    const MotorCtrlMotionObservation *observation,
    const AppInterfaceInputMotionPolicy *policy,
    SafetyFixedFrequencyDirection *out_direction, uint32_t *out_speed_x100)
{
    AppInterfaceMotionPortContext *context = opaque_context;
    AppInterfaceEngineeringPortResult result;
    MotorCtrlMotionObservation measured;
    SafetyFixedFrequencyDirection direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    uint32_t speed_x100 = 0U;
    uint32_t velocity24;
    uint32_t magnitude;
    int32_t decoded_velocity;

    if (out_direction != NULL) { *out_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED; }
    if (out_speed_x100 != NULL) { *out_speed_x100 = 0U; }
    result = AppInterfaceMotionPort_CheckActivity(context, activity);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    if ((observation == NULL) || (policy == NULL) || (out_direction == NULL) ||
        (out_speed_x100 == NULL) || (context->input_bound != 1U) ||
        (AppInterfaceMotionPort_HasInputPolicy(&context->contract, policy) == 0U) ||
        (AppInterfaceMotionPort_SameInputPolicy(&context->input_policy, policy) == 0U)) {
        return AppInterfaceMotionPort_Fail(context, SYSTEM_CALL_CONDITION_ERROR);
    }
    measured = *observation;
    velocity24 = measured.vactual_raw & UINT32_C(0x00FFFFFF);
    decoded_velocity = ((velocity24 & UINT32_C(0x00800000)) != 0U) ?
        ((int32_t)velocity24 - INT32_C(16777216)) : (int32_t)velocity24;
    magnitude = (measured.raw_velocity < 0) ?
        (uint32_t)(-(int64_t)measured.raw_velocity) : (uint32_t)measured.raw_velocity;
    if ((measured.vactual_raw == UINT32_MAX) || (measured.rampstat_raw == UINT32_MAX) ||
        (measured.gstat_raw == UINT32_MAX) || (measured.drv_status_raw == UINT32_MAX) ||
        (measured.raw_velocity != decoded_velocity) || (measured.vzero > 1U) ||
        ((measured.vzero != 0U) != (magnitude == 0U)) ||
        ((measured.vzero != 0U) != ((measured.rampstat_raw & TMC5130_RS_VZERO) != 0U)) ||
        ((measured.gstat_raw & policy->gstat_reject_mask) != 0U) ||
        ((measured.drv_status_raw & policy->drv_status_reject_mask) != 0U) ||
        ((measured.rampstat_raw & policy->rampstat_reject_mask) != 0U)) {
        return AppInterfaceMotionPort_Fail(context, MOTOR_UNKNOWN_FEEDBACK);
    }
    if ((measured.read_started_at_ms == UINT64_MAX) ||
        (measured.read_completed_at_ms == UINT64_MAX) ||
        (measured.read_completed_at_ms < measured.read_started_at_ms) ||
        ((measured.read_completed_at_ms - measured.read_started_at_ms) >
            context->contract.max_observation_span_ms)) {
        return AppInterfaceMotionPort_Fail(context, SYSTEM_CALL_CONDITION_ERROR);
    }
    if ((magnitude > policy->maximum_raw_velocity) ||
        ((magnitude != 0U) && (magnitude < policy->minimum_moving_raw_velocity))) {
        return AppInterfaceMotionPort_Fail(context, PARAM_RANGE_ERROR);
    }
    if (magnitude != 0U) {
        direction = (measured.raw_velocity > 0) ? context->contract.raw_positive_direction :
            ((context->contract.raw_positive_direction == SAFETY_FIXED_FREQUENCY_DIRECTION_UP) ?
                SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN : SAFETY_FIXED_FREQUENCY_DIRECTION_UP);
        if (MotionPort_ObservedSpeed(context, &measured, magnitude, &speed_x100) == 0U) {
            return AppInterfaceMotionPort_Fail(context, SYSTEM_CALCULATION_ERROR);
        }
        if ((speed_x100 == 0U) || (speed_x100 > policy->maximum_speed_x100)) {
            return AppInterfaceMotionPort_Fail(context, PARAM_RANGE_ERROR);
        }
    }
    result = AppInterfaceMotionPort_CheckActivity(context, activity);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    *out_direction = direction;
    *out_speed_x100 = speed_x100;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 一次性准备原电机适配合同，不驱动运动或补资格。 */
AppInterfaceEngineeringPortResult AppInterfaceMotionPort_Prepare(
    AppInterfaceMotionPortContext *context,
    AppInterfaceMotionActivityCheckFn check_activity, void *activity_context,
    AppInterfaceEngineeringClockFn clock, void *clock_context,
    const AppInterfaceMotionContract *contract)
{
    if ((context == NULL) || (check_activity == NULL) || (clock == NULL) ||
        (AppInterfaceMotionPort_HasContract(contract) == 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if ((context->initialized != 0U) || (AppInterfaceContext_IsThread() == 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    (void)memset(context, 0, sizeof(*context));
    context->check_activity = check_activity;
    context->activity_context = activity_context;
    context->clock = clock;
    context->clock_context = clock_context;
    context->contract = *contract;
    context->initialized = 1U;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/*
 * 函数用途：给原运动端口绑定同一输入机械合同，空回调才接默认反馈转换。
 * 调用场景：平台装配阶段；无论是否提供板级反馈回调，都须绑定下发所需的同一合同。
 * 关键约束：保留已有回调及其上下文；策略原样封存，缺批准或失配即拒绝，不接触硬件。
 */
AppInterfaceEngineeringPortResult AppInterfaceMotionPort_BindInput(
    AppInterfaceMotionPortContext *context, AppInterfaceInputPortConfig *input)
{
    if ((context == NULL) || (input == NULL) || (context->initialized != 1U) ||
        (context->input_bound != 0U) ||
        (AppInterfaceContext_IsThread() == 0U) ||
        (AppInterfaceMotionPort_HasInputPolicy(&context->contract, &input->motion_policy) == 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    context->input_policy = input->motion_policy;
    context->position_conversion = input->position_conversion;
    context->input_bound = 1U;
    /* 已有板级反馈实现继续使用；原生运动下发仍须持有上方封存的同一策略和坐标。 */
    if (input->CheckMotion == NULL) {
        input->CheckMotion = AppInterfaceMotionPort_CheckInputMotion;
        input->motion_context = context;
    }
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/*
 * 函数用途：在真实时钟严格晚于动作签发后提交一次已接受的运动命令。
 * 调用场景：Begin或后续Poll；同毫秒只返回待处理，由下一调度轮推进。
 * 关键约束：不延时、不伪造时间；真实I/O尝试前记账，失败不重发且不重起期限。
 */
static AppInterfaceEngineeringPortResult AppInterfaceMotionPort_SubmitPending(
    AppInterfaceMotionPortContext *context, const AppInterfaceEngineeringActivity *activity)
{
    AppInterfaceEngineeringPortResult result;
    uint64_t issued_at_ms = 0U;
    uint64_t deadline_ms = 0U;
    uint64_t before_ms = 0U;
    uint64_t after_ms = 0U;
    uint32_t error;

    result = AppInterfaceMotionPort_CheckActivity(context, activity);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    if ((context->attempted != 1U) || (context->failed != 0U) ||
        (context->completed != 0U) ||
        (AppInterfaceEngineering_SameActivity(activity, &context->activity) == 0U)) {
        return AppInterfaceMotionPort_Fail(context, SYSTEM_CALL_CONDITION_ERROR);
    }
    if (context->submission_attempted != 0U) {
        return (context->submitted == 1U) ? APP_INTERFACE_ENGINEERING_PORT_OK :
            AppInterfaceMotionPort_Fail(context, SYSTEM_CALL_CONDITION_ERROR);
    }
    result = AppInterfaceEngineering_ReadActionWindow(
        activity, &context->action, &issued_at_ms, &deadline_ms);
    if ((result != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (issued_at_ms != context->issued_at_ms) || (deadline_ms != context->deadline_ms) ||
        (AppInterfaceMotionPort_ReadTime(context, &before_ms) == 0U) ||
        (before_ms < issued_at_ms)) {
        return AppInterfaceMotionPort_Fail(context, SYSTEM_CALL_CONDITION_ERROR);
    }
    if (before_ms >= deadline_ms) {
        return AppInterfaceMotionPort_Fail(context,
            (context->action.type == SAFETY_RUNTIME_ACTION_MOTION_STOP) ?
                MOTOR_STOP_WAIT_TIMEOUT : MOTOR_RUN_TIMEOUT);
    }
    if (before_ms == issued_at_ms) {
        return APP_INTERFACE_ENGINEERING_PORT_PENDING;
    }
    /* 真正提交时按当前编码器重算，不沿用Begin位置；动作、权限和绝对窗口保持不变。 */
    if (context->action.type == SAFETY_RUNTIME_ACTION_MOTION_MOVE &&
        context->contract.velocity_model == APP_INTERFACE_MOTION_MODEL_NATIVE_TAPE) {
        uint32_t magnitude = 0U;
        error = MotionPort_RequestedRaw(context, context->action.speed_x100, &magnitude);
        if (error != NO_ERROR) { return AppInterfaceMotionPort_Fail(context, error); }
        if (magnitude == 0U || magnitude > UINT32_C(0x007FFFFF)) {
            return AppInterfaceMotionPort_Fail(context, PARAM_RANGE_ERROR);
        }
        context->requested_raw_velocity = (context->action.direction == context->contract.raw_positive_direction) ?
            (int32_t)magnitude : -(int32_t)magnitude;
        if (AppInterfaceMotionPort_CheckActivity(context, activity) != APP_INTERFACE_ENGINEERING_PORT_OK ||
            !AppInterfaceMotionPort_ReadTime(context, &before_ms) || before_ms >= deadline_ms ||
            context->requested_position_sequence == 0U || context->requested_position_at_ms > before_ms ||
            before_ms - context->requested_position_at_ms > context->contract.max_observation_span_ms) {
            return AppInterfaceMotionPort_Fail(context, SYSTEM_CALL_CONDITION_ERROR);
        }
    }
    /* 核权/位置换算可能耗时；最终写入前观察STOP，尚未尝试时只挂起，交原取消链撤销。 */
    if (context->action.type == SAFETY_RUNTIME_ACTION_MOTION_MOVE &&
        AppInterfaceEngineering_CanSubmitMeasurementAction(activity, &context->action) != 1U) {
        return APP_INTERFACE_ENGINEERING_PORT_PENDING;
    }
    /* 先记录真实尝试，再触碰驱动；失败也不会在下一轮重发。 */
    context->submission_started_at_ms = before_ms;
    context->submission_attempted = 1U;
    error = (context->action.type == SAFETY_RUNTIME_ACTION_MOTION_MOVE) ?
        MotorCtrl_SubmitRawVelocity(context->requested_raw_velocity) : MotorCtrl_RequestStopNoWait();
    if (error != NO_ERROR) {
        return AppInterfaceMotionPort_Fail(context, error);
    }
    if (AppInterfaceMotionPort_ReadTime(context, &after_ms) == 0U) {
        return AppInterfaceMotionPort_Fail(context, SYSTEM_CALL_CONDITION_ERROR);
    }
    context->applied_at_ms = after_ms;
    if (after_ms >= deadline_ms) {
        return AppInterfaceMotionPort_Fail(context,
            (context->action.type == SAFETY_RUNTIME_ACTION_MOTION_STOP) ?
                MOTOR_STOP_WAIT_TIMEOUT : MOTOR_RUN_TIMEOUT);
    }
    result = AppInterfaceMotionPort_CheckActivity(context, activity);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    context->submitted = 1U;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 仅原动作和授票有效时准备命令，真正提交前仍重核。 */
AppInterfaceEngineeringPortResult AppInterfaceMotionPort_Begin(
    void *opaque_context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action,
    const SafetyRuntimeTickObservation *observation)
{
    AppInterfaceMotionPortContext *context = opaque_context;
    AppInterfaceEngineeringPortResult result;
    uint32_t raw_magnitude = 0U, conversion_error;
    int32_t signed_velocity = 0;
    uint64_t before_ms = 0U;
    uint64_t issued_at_ms = 0U;
    uint64_t deadline_ms = 0U;

    result = AppInterfaceMotionPort_CheckActivity(context, activity);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
        return result;
    }
    if ((action == NULL) || (observation == NULL) || (action->action_id == 0U) ||
        (action->action_id == UINT32_MAX) ||
        ((action->type != SAFETY_RUNTIME_ACTION_MOTION_MOVE) &&
         (action->type != SAFETY_RUNTIME_ACTION_MOTION_STOP))) {
        return AppInterfaceMotionPort_Fail(context, SYSTEM_CALL_CONDITION_ERROR);
    }
    if (context->attempted != 0U) {
        if (AppInterfaceEngineering_SameActivity(activity, &context->activity) == 0U) {
            if ((context->completed == 0U) || (context->failed != 0U)) {
                return AppInterfaceMotionPort_Fail(context, SYSTEM_CALL_CONDITION_ERROR);
            }
        } else if (action->action_id <= context->action.action_id) {
            return AppInterfaceMotionPort_Fail(context, SYSTEM_CALL_CONDITION_ERROR);
        } else if ((action->type != SAFETY_RUNTIME_ACTION_MOTION_STOP) &&
                   ((context->completed == 0U) || (context->failed != 0U))) {
            return AppInterfaceMotionPort_Fail(context, SYSTEM_CALL_CONDITION_ERROR);
        }
    }
    if (action->type == SAFETY_RUNTIME_ACTION_MOTION_MOVE) {
        if (((action->direction != SAFETY_FIXED_FREQUENCY_DIRECTION_UP) &&
             (action->direction != SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN)) ||
            (action->speed_x100 < context->contract.min_speed_x100) ||
            (action->speed_x100 > context->contract.max_speed_x100)) {
            return AppInterfaceMotionPort_Fail(context, PARAM_RANGE_ERROR);
        }
        conversion_error = MotionPort_RequestedRaw(context, action->speed_x100, &raw_magnitude);
        if (conversion_error != NO_ERROR) { return AppInterfaceMotionPort_Fail(context, conversion_error); }
        if (raw_magnitude == 0U || raw_magnitude > UINT32_C(0x007FFFFF)) {
            return AppInterfaceMotionPort_Fail(context, PARAM_RANGE_ERROR);
        }
        signed_velocity = (int32_t)raw_magnitude;
        if (action->direction != context->contract.raw_positive_direction) {
            signed_velocity = -signed_velocity;
        }
    } else if ((action->direction != SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) ||
               (action->speed_x100 != 0U)) {
        return AppInterfaceMotionPort_Fail(context, SYSTEM_CALL_CONDITION_ERROR);
    }
    result = AppInterfaceEngineering_ReadActionWindow(
        activity, action, &issued_at_ms, &deadline_ms);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
        return AppInterfaceMotionPort_Fail(context, SYSTEM_CALL_CONDITION_ERROR);
    }
    if (AppInterfaceMotionPort_ReadTime(context, &before_ms) == 0U) {
        return AppInterfaceMotionPort_Fail(context, SYSTEM_CALL_CONDITION_ERROR);
    }
    if ((before_ms < issued_at_ms) || (before_ms >= deadline_ms)) {
        return AppInterfaceMotionPort_Fail(context,
            (before_ms < issued_at_ms) ? SYSTEM_CALL_CONDITION_ERROR :
            ((action->type == SAFETY_RUNTIME_ACTION_MOTION_STOP) ?
              MOTOR_STOP_WAIT_TIMEOUT : MOTOR_RUN_TIMEOUT));
    }
    /* 标记尝试在实际副作用前完成；相同动作即使返回失败也不会再次下发。 */
    context->activity = *activity;
    context->action = *action;
    context->attempted = 1U;
    context->submission_attempted = 0U;
    context->submitted = 0U;
    context->completed = 0U;
    context->failed = 0U;
    context->first_stop_observed = 0U;
    context->first_stop_observed_at_ms = 0U;
    context->previous_observation_completed_at_ms = 0U;
    context->submission_started_at_ms = 0U;
    context->requested_raw_velocity = signed_velocity;
    context->issued_at_ms = issued_at_ms;
    context->deadline_ms = deadline_ms;
    context->applied_at_ms = 0U;
    result = AppInterfaceMotionPort_SubmitPending(context, activity);
    /* 已接受调度不等于物理完成；同毫秒留到Poll再下发。 */
    return (result == APP_INTERFACE_ENGINEERING_PORT_PENDING) ?
        APP_INTERFACE_ENGINEERING_PORT_OK : result;
}

/* 按真实运动观察形成同编号完成事实，不以提交成功代替。 */
AppInterfaceEngineeringPortResult AppInterfaceMotionPort_PollAction(
    void *opaque_context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, uint64_t now_ms,
    SafetyRuntimeEvent *out_event)
{
    AppInterfaceMotionPortContext *context = opaque_context;
    MotorCtrlMotionObservation measured = {0};
    SafetyFixedFrequencyDirection direction;
    AppInterfaceEngineeringPortResult result;
    uint32_t error;
    uint32_t speed_x100 = 0U;
    uint32_t raw_magnitude;
    uint64_t issued_at_ms = 0U;
    uint64_t deadline_ms = 0U;
    uint64_t before_ms = 0U;
    uint64_t after_ms = 0U;

    if (out_event == NULL) {
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    (void)memset(out_event, 0, sizeof(*out_event));
    result = AppInterfaceMotionPort_CheckActivity(context, activity);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
        return result;
    }
    if ((action == NULL) || (context->attempted == 0U) ||
        (context->completed != 0U) ||
        (context->failed != 0U) ||
        (AppInterfaceEngineering_SameActivity(activity, &context->activity) == 0U) ||
        (AppInterfaceEngineering_SameAction(action, &context->action) == 0U) ||
        (now_ms < context->last_clock_ms)) {
        return AppInterfaceMotionPort_Fail(context, SYSTEM_CALL_CONDITION_ERROR);
    }
    if (context->submitted == 0U) {
        /* 延后提交前先核对本轮真实时刻，时钟回退不能在硬件写入后才发现。 */
        if ((AppInterfaceMotionPort_ReadTime(context, &before_ms) == 0U) ||
            (before_ms < now_ms)) {
            return AppInterfaceMotionPort_Fail(context, SYSTEM_CALL_CONDITION_ERROR);
        }
        result = AppInterfaceMotionPort_SubmitPending(context, activity);
        if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    }
    /* 紧邻真实 SPI 读取再次复核，不能只相信 Begin 时取得的旧资格。 */
    result = AppInterfaceMotionPort_CheckActivity(context, activity);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
        return result;
    }
    result = AppInterfaceEngineering_ReadActionWindow(
        activity, action, &issued_at_ms, &deadline_ms);
    if ((result != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (issued_at_ms != context->issued_at_ms) ||
        (deadline_ms != context->deadline_ms) ||
        (AppInterfaceMotionPort_ReadTime(context, &before_ms) == 0U) ||
        (before_ms < now_ms)) {
        return AppInterfaceMotionPort_Fail(context, SYSTEM_CALL_CONDITION_ERROR);
    }
    if (before_ms >= deadline_ms) {
        return AppInterfaceMotionPort_Fail(context,
            (action->type == SAFETY_RUNTIME_ACTION_MOTION_STOP) ?
             MOTOR_STOP_WAIT_TIMEOUT : MOTOR_RUN_TIMEOUT);
    }
    error = AppInterfaceMotionPort_ReadObservation(context, activity,
        context->clock, context->clock_context, &measured);
    context->last_observation = measured;
    {
        const uint8_t after_time_valid = AppInterfaceMotionPort_ReadTime(context, &after_ms);

        /* 失败读取也采真实结束时间；仍优先保留实际驱动错误。 */
        if (error != NO_ERROR) {
            return AppInterfaceMotionPort_Fail(context, error);
        }
        if (after_time_valid == 0U) {
            return AppInterfaceMotionPort_Fail(context, SYSTEM_CALL_CONDITION_ERROR);
        }
    }
    if (after_ms >= deadline_ms) {
        return AppInterfaceMotionPort_Fail(context,
            (action->type == SAFETY_RUNTIME_ACTION_MOTION_STOP) ?
             MOTOR_STOP_WAIT_TIMEOUT : MOTOR_RUN_TIMEOUT);
    }
    if ((measured.read_started_at_ms < now_ms) ||
        (measured.read_started_at_ms < before_ms) ||
        (measured.read_completed_at_ms < measured.read_started_at_ms) ||
        (measured.read_completed_at_ms > after_ms) ||
        ((measured.read_completed_at_ms - measured.read_started_at_ms) >
         context->contract.max_observation_span_ms)) {
        return AppInterfaceMotionPort_Fail(context, SYSTEM_CALL_CONDITION_ERROR);
    }
    result = AppInterfaceMotionPort_CheckActivity(context, activity);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
        return result;
    }
    result = AppInterfaceEngineering_ReadActionWindow(
        activity, action, &issued_at_ms, &deadline_ms);
    if ((result != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (issued_at_ms != context->issued_at_ms) ||
        (deadline_ms != context->deadline_ms)) {
        return AppInterfaceMotionPort_Fail(context, SYSTEM_CALL_CONDITION_ERROR);
    }
    if (((measured.gstat_raw & context->contract.gstat_reject_mask) != 0U) ||
        ((measured.drv_status_raw & context->contract.drv_status_reject_mask) != 0U)) {
        return AppInterfaceMotionPort_Fail(context, MOTOR_UNKNOWN_FEEDBACK);
    }
    if ((measured.read_started_at_ms <= context->applied_at_ms) ||
        ((context->previous_observation_completed_at_ms != 0U) &&
         (measured.read_started_at_ms <= context->previous_observation_completed_at_ms))) {
        return APP_INTERFACE_ENGINEERING_PORT_PENDING;
    }
    context->previous_observation_completed_at_ms = measured.read_completed_at_ms;
    if (action->type == SAFETY_RUNTIME_ACTION_MOTION_STOP) {
        if ((measured.vzero != 1U) || (measured.raw_velocity != 0)) {
            context->first_stop_observed = 0U;
            context->first_stop_observed_at_ms = 0U;
            return APP_INTERFACE_ENGINEERING_PORT_PENDING;
        }
        if (context->first_stop_observed == 0U) {
            context->first_stop_observed = 1U;
            context->first_stop_observed_at_ms = measured.read_completed_at_ms;
            return APP_INTERFACE_ENGINEERING_PORT_PENDING;
        }
        /* 只能用两次读取之间确定存在的间隔确认稳定，第二次SPI读取耗时不能充作停稳时间。 */
        if ((measured.read_started_at_ms <= context->first_stop_observed_at_ms) ||
            ((measured.read_started_at_ms - context->first_stop_observed_at_ms) <
                context->contract.stop_confirm_interval_ms)) {
            return APP_INTERFACE_ENGINEERING_PORT_PENDING;
        }
        direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    } else {
        if (measured.raw_velocity == 0) {
            return APP_INTERFACE_ENGINEERING_PORT_PENDING;
        }
        direction = (measured.raw_velocity > 0) ? context->contract.raw_positive_direction :
            ((context->contract.raw_positive_direction == SAFETY_FIXED_FREQUENCY_DIRECTION_UP) ?
              SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN : SAFETY_FIXED_FREQUENCY_DIRECTION_UP);
        if (direction != action->direction) {
            return AppInterfaceMotionPort_Fail(context, MOTOR_UNKNOWN_FEEDBACK);
        }
        raw_magnitude = (measured.raw_velocity < 0) ?
                        (uint32_t)(-(int64_t)measured.raw_velocity) :
                        (uint32_t)measured.raw_velocity;
        if (MotionPort_ObservedSpeed(context, &measured, raw_magnitude, &speed_x100) == 0U) {
            return AppInterfaceMotionPort_Fail(context, SYSTEM_CALCULATION_ERROR);
        }
        if (speed_x100 > context->contract.max_speed_x100) {
            return AppInterfaceMotionPort_Fail(context, PARAM_RANGE_ERROR);
        }
        if ((measured.vzero != 0U) || (speed_x100 == 0U) ||
            (speed_x100 != action->speed_x100)) {
            return APP_INTERFACE_ENGINEERING_PORT_PENDING;
        }
    }
    out_event->type = SAFETY_RUNTIME_EVENT_ACTION_COMPLETED;
    out_event->now_ms = after_ms;
    out_event->action_id = context->action.action_id;
    out_event->action_type = context->action.type;
    out_event->port_status = SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    out_event->confirmed_motion_direction = direction;
    out_event->confirmed_motion_speed_x100 = speed_x100;
    out_event->motion_action_applied_at_ms = context->applied_at_ms;
    out_event->motion_fact_captured_at_ms = measured.read_completed_at_ms;
    out_event->motion_action_applied_valid = 1U;
    out_event->motion_fact_valid = 1U;
    context->completed = 1U;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

#endif
