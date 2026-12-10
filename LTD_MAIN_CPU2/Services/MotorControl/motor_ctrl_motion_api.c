#include <stdint.h>
#include <math.h>
#include "motor_ctrl_internal.h"
#include "error_log.h"
#include "conditional_logic.h"

/**
 * @file motor_ctrl_motion_api.c
 * @brief 电机运动接口、等待保护、停止接口和调试运动。
 *
 * 本文件负责把业务层的距离、目标位置或 ticks 指令下发到 TMC5130，并在阻塞等待
 * 过程中处理命令切换、撞底、驱动异常、丢步检测和运行期位置刷新。
 */


#ifndef MOTOR_JOG_SLOWDOWN_DISTANCE_MM
#define MOTOR_JOG_SLOWDOWN_DISTANCE_MM     2.0f /* 电机点动控制参数：减速 距离 MM。 */
#endif
#ifndef MOTOR_JOG_CREEP_SPEED_X100
#define MOTOR_JOG_CREEP_SPEED_X100         10U /* 电机点动控制参数：低速爬行 SPEED 放大 100 倍。 */
#endif
#ifndef MOTOR_JOG_POSITION_EPS_MM
#define MOTOR_JOG_POSITION_EPS_MM          0.1f /* 电机点动控制参数：位置 允许误差 MM。 */
#endif
#ifndef MOTOR_JOG_FINAL_ERROR_LIMIT_MM
#define MOTOR_JOG_FINAL_ERROR_LIMIT_MM     10.0f /* 电机点动控制参数：最终 错误 限值 MM。 */
#endif
#ifndef MOTOR_JOG_STOP_TRIGGER_MM
#define MOTOR_JOG_STOP_TRIGGER_MM          0.45f /* 电机点动控制参数：停止 触发 MM。 */
#endif
#ifndef MOTOR_JOG_OVERSHOOT_LIMIT_MM
#define MOTOR_JOG_OVERSHOOT_LIMIT_MM       1.0f /* 电机点动控制参数：越界 限值 MM。 */
#endif
#ifndef MOTOR_JOG_POLL_MS
#define MOTOR_JOG_POLL_MS                  20U /* 电机点动控制参数：轮询 毫秒。 */
#endif
#ifndef MOTOR_JOG_MAX_RUN_MS
#define MOTOR_JOG_MAX_RUN_MS               3600000U /* 电机点动控制参数：最大值 运行 毫秒。 */
#endif
#ifndef MOTOR_JOG_START_GRACE_MS
#define MOTOR_JOG_START_GRACE_MS           500U /* 电机点动控制参数：启动 宽限 毫秒。 */
#endif
#ifndef MOTOR_JOG_BRAKE_MARGIN_X100
#define MOTOR_JOG_BRAKE_MARGIN_X100       130U /* 电机点动控制参数：制动 余量 放大 100 倍。 */
#endif
#ifndef MOTOR_JOG_BRAKE_MAX_DISTANCE_MM
#define MOTOR_JOG_BRAKE_MAX_DISTANCE_MM   1000.0f /* 电机点动控制参数：制动 最大值 距离 MM。 */
#endif
#ifndef MOTOR_JOG_DECEL_DEFAULT_REG
#define MOTOR_JOG_DECEL_DEFAULT_REG       (20U * 32U) /* 电机点动默认减速度寄存器值。 */
#endif
/* ===================== 私有函数声明 ===================== */

typedef struct
{
    /* 单次运动临时限速及退出时需要恢复的原速度。 */
    bool restore_needed; /* 本次运动是否临时改写过速度，退出作用域时据此决定是否恢复。 */
    uint32_t restore_speed_x100; /* 进入临时限速前的速度，单位为 0.01 m/min。 */
} MotorMotionSpeedScope;

typedef struct
{
    /* 绝对目标运动的起点、终点、距离、方向和已到位判定。 */
    float_t start_mm; /* 运动规划起始位置，单位为 mm；该字段直接保存浮点物理值，不使用 0.1 mm 整数缩放。 */
    float_t target_mm; /* 运动规划目标位置，单位为 mm；该字段直接保存浮点物理值，不使用 0.1 mm 整数缩放。 */
    float_t distance_mm; /* 从规划起点到目标的绝对运动距离，单位为 mm。 */
    int_fast32_t dir; /* 由起点和目标计算出的电机方向。 */
    bool already_reached; /* 规划时起点已处于目标容差内的标志；为真时无需启动电机。 */
} MotorMotionTargetPlan;

/**
 * @brief 开始单次运动临时速度作用域并记录恢复信息。
 */
static uint32_t MotorMotion_BeginSpeedScope(MotorMotionSpeedScope *scope,
                                            uint32_t speed_x100);
static uint32_t MotorMotion_EndSpeedScope(const MotorMotionSpeedScope *scope);
/**
 * @brief 按原始错误优先级恢复临时速度后返回。
 */
static uint32_t MotorMotion_ReturnWithSpeedScope(uint32_t ret,
                                                 const MotorMotionSpeedScope *scope);
/**
 * @brief 在临时速度作用域内执行 CHECK_ERROR 等价检查。
 */
static uint32_t MotorMotion_CheckErrorWithSpeedScope(uint32_t ret,
                                                     const MotorMotionSpeedScope *scope,
                                                     const char *file,
                                                     uint32_t line,
                                                     const char *func);
static uint32_t MotorMotion_CheckCommandAbortWithSpeedScope(const MotorMotionSpeedScope *scope);
static uint32_t MotorMotion_CheckReadyForProtectedMotion(bool ignore_encoder_ready,
                                                        bool check_health);
static uint32_t MotorMotion_WaitMoveStartObservation(uint32_t command_display_state,
                                                     const MotorMotionSpeedScope *speed_scope,
                                                     const char *file,
                                                     uint32_t line,
                                                     const char *func,
                                                     const MotorMoveDeadline *deadline);
static uint32_t MotorMotion_CheckAbortRefreshAndHealth(const TMC5130TypeDef *tmc5130,
                                                       uint32_t *last_vel_refresh_tick);
static uint32_t MotorMotion_CheckStoppedAndRefresh(const TMC5130TypeDef *tmc5130);
static uint32_t MotorMotion_WaitStopAbortable(uint32_t poll_ms);
static uint32_t MotorMotion_WaitUntilStopWithTarget(const TMC5130TypeDef *tmc5130,
                                                float_t target_mm,
                                                float_t eps_mm,
                                                int_fast32_t dir,
                                                uint32_t max_wait_ms,
                                                const MotorMoveDeadline *deadline);
static uint32_t MotorMotion_WaitStoppedAfterStopCommand(uint32_t timeout_ms);
static uint32_t MotorMotion_MoveBlockingNoDetectInternal(float_t mm,
                                                         int_fast32_t dir,
                                                         uint32_t speed_x100,
                                                         bool ignore_encoder_ready,
                                                         bool verbose);
/**
 * @brief 等待 ticks 运动启动窗口内 XACTUAL 发生变化。
 */
static uint32_t MotorMotion_WaitTicksStartChanged(int32_t requested_ticks,
                                                  int32_t xactual_before,
                                                  const MotorMotionSpeedScope *speed_scope);
/**
 * @brief 等待 ticks 运动停稳后确认 XACTUAL 接近目标位置。
 */
static uint32_t MotorMotion_WaitTicksReachTarget(int32_t target_ticks,
                                                 char *detail,
                                                 size_t detail_size);
static uint32_t MotorMotion_DistanceToTicks(float_t move_mm,
                                            int_fast32_t dir,
                                            double_t current_length_mm,
                                            int32_t *ticks);
static uint32_t MotorMotion_DisplayStateFromDirection(int_fast32_t dir);
static uint32_t MotorMotion_DisplayStateFromTicks(int32_t ticks);
static bool MotorMotion_IsDisplayStateActive(uint32_t display_state);



static bool MotorMotion_ShouldStopAtTarget(float_t current_mm,
                                           float_t target_mm,
                                           float_t eps_mm,
                                           int_fast32_t dir);
static uint32_t MotorMotion_StopAtTargetAndWait(const TMC5130TypeDef *tmc5130);
static uint32_t MotorMotion_JogMoveToTargetInternal(float_t target_mm,
                                                    int_fast32_t dir,
                                                    uint32_t speed_x100);
static uint32_t MotorMotion_RefreshActivePositionMm(float_t *pos_mm);
static bool MotorMotion_IsPositionSnapshotValid(float_t pos_mm);
static uint32_t MotorMotion_BuildRelativeTargetPlan(float_t start_mm,
                                                    float_t move_mm,
                                                    int_fast32_t dir,
                                                    MotorMotionTargetPlan *plan);
static uint32_t MotorMotion_BuildAbsoluteTargetPlan(float_t current_mm,
                                                    float_t target_mm,
                                                    float_t eps_mm,
                                                    MotorMotionTargetPlan *plan);
static uint32_t MotorMotion_CheckAbsoluteTargetRange(float_t target_mm);
static float_t MotorMotion_RemainingDistanceToTarget(float_t current_mm,
                                                   float_t target_mm,
                                                   int_fast32_t dir);
static bool MotorMotion_IsOvershotPastTarget(float_t current_mm,
                                             float_t target_mm,
                                             int_fast32_t dir,
                                             float_t limit_mm);
static uint32_t MotorMotion_RefreshJogPositionChecked(float_t *cur_mm,
                                                      float_t target_mm,
                                                      int_fast32_t dir);
static uint32_t MotorMotion_CheckJogRuntimeGuards(uint32_t start_tick,
                                                  bool *is_moving,
                                                  WeightCollisionSnapshot *collision_snapshot);
static uint32_t MotorMotion_StartJogVelocity(int_fast32_t dir);
static uint32_t MotorMotion_StopJogAndRestore(uint32_t ret,
                                              const MotorMotionSpeedScope *speed_scope,
                                              float_t target_mm,
                                              int_fast32_t dir,
                                              uint32_t sequence_before_check);
static uint32_t MotorMotion_CalcJogSlowdownDistanceMm(float_t current_mm,
                                                       uint32_t fast_velocity,
                                                       float_t *slowdown_mm);
static double_t MotorMotion_TmcVelocityToUstepsPerSec(uint32_t vmax);
static double_t MotorMotion_TmcAccelerationToUstepsPerSec2(uint32_t accel);
static uint32_t MotorMotion_CalcVelocityFromSpeedX100(uint32_t speed_x100,
                                                       float_t current_mm);
static uint32_t MotorMotion_CalcVelocityFromSpeedMMin(float_t speed_m_min,
                                                       float_t current_mm);
static uint32_t MotorMotion_ClampVelocityDouble(double_t vmax);

/**
 * @brief 返回电机运动方向对应的现场日志文字。
 *
 * @param dir 运动方向。必须使用 MOTOR_DIRECTION_UP 或 MOTOR_DIRECTION_DOWN；函数据此换算符号、目标位置、速度模式或到位条件。
 * @return 返回电机运动方向对应的现场日志文字对应的只读文本首地址；内容由当前输入或语言配置选择，调用方不得修改或释放。
 */

const char *MotorCtrl_DirectionText(int_fast32_t dir)
{
    if (dir == MOTOR_DIRECTION_UP) {
        return "上行";
    }
    if (dir == MOTOR_DIRECTION_DOWN) {
        return "下行";
    }
    return "未知";
}
/**
 * @brief 把电机控制状态转换为现场可读文字。
 *
 * @param display_state 待转换为文字或运动方向的上层电机显示状态。
 * @return 返回现场可读文字对应的只读文本首地址；内容由当前输入或语言配置选择，调用方不得修改或释放。
 */
const char *MotorCtrl_DisplayStateText(uint32_t display_state)
{
    if (display_state == 1U) {
        return "上行";
    }
    if (display_state == 2U) {
        return "下行";
    }
    return "静止";
}

/**
 * @brief 按相对 ticks 移动并等待停止。
 *
 * 主要用于标定、位置源切换和内部精确步数控制。
 * @param ticks 相对移动步数，正负号表示方向。
 * @param speed_x100 本次运动速度，0 表示使用默认速度。
 * @return 成功返回 NO_ERROR，否则返回运动、通信或打断错误码。
 */
uint32_t MotorCtrl_MoveByTicksAndWait(int32_t ticks, uint32_t speed_x100)
{
    /* 驱动可回写目标步数，局部量继续承接回写，原请求快照和到位校验次序不变。 */
    int32_t active_ticks = ticks;
    uint32_t ret = (uint32_t)NO_ERROR;
    uint32_t restore_ret = (uint32_t)NO_ERROR;
    MotorMotionSpeedScope speed_scope = { false, 0U };
    int32_t xactual_before = 0;
    const int32_t requested_ticks = active_ticks;
    const uint32_t requested_display_state = MotorMotion_DisplayStateFromTicks(requested_ticks);
    char detail[128];

    if (requested_ticks == 0) {
        return (uint32_t)NO_ERROR;
    }

    /* 写 VMAX/XTARGET 前先确认驱动和位置源就绪，避免重启盲区继续运动。 */
    ret = MotorDriver_CheckMotionReady();
    CHECK_ERROR(ret);

    ret = MotorMotion_BeginSpeedScope(&speed_scope, speed_x100);
    CHECK_ERROR(ret);

    /* ticks 运动虽然不走“长度->圈数->ticks”的路径，
     * 但仍然要基于当前卷径刷新 VMAX，保证速度口径一致。 */
    MotorDriver_UpdateVelocityFromParams();

    ret = MotorDriver_StopIfCommandSwitchRequested();
    if (ret != (uint32_t)NO_ERROR) {
        /* 提前退出前先恢复临时速度，避免下一条命令沿用本次速度。 */
        return MotorMotion_ReturnWithSpeedScope(ret, &speed_scope);
    }

    /* 运动增量的正负沿用调用方约定，此处不翻转方向。 */

    if (!stpr_tryReadInt(&stepper, TMC5130_XACTUAL, &xactual_before)) {
        restore_ret = MotorMotion_EndSpeedScope(&speed_scope);
        (void)restore_ret;
        (void)snprintf(detail, sizeof(detail), "增量：%ld", (int32_t)active_ticks);
        ErrorLog_WarnDetail(ERROR_LOG_MODULE_MOTOR,
                            ERROR_LOG_OP_STEP_MOTION,
                            ERROR_LOG_REASON_COMM_FAIL,
                            ERROR_LOG_ACTION_STOP_MOTOR,
                            detail);
        /* 本文件提示输出仅供观察，不参与动作或故障判断。 */ (void)printf("步进运动失败 | 下发前XACTUAL读取失败 | 增量：%ld\r\n", (int32_t)active_ticks);
        return (uint32_t)MOTOR_TMC_COMM_ERROR;
    }
    s_motor_driver.applied_velocity = velocity;
    ret = stpr_moveBy(&stepper, &active_ticks, velocity);
    if (ret != (uint32_t)NO_ERROR) {
        /* 提前退出前先恢复临时速度，避免下一条命令沿用本次速度。 */
        return MotorMotion_ReturnWithSpeedScope(ret, &speed_scope);
    }
    MotorMotion_SetActiveState(requested_display_state, true);

    ret = MotorMotion_WaitTicksStartChanged(requested_ticks, xactual_before, &speed_scope);
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }

    ret = MotorMotion_WaitStopAbortable(10);
    if (ret == (uint32_t)NO_ERROR) {
        ret = MotorMotion_WaitTicksReachTarget(active_ticks, detail, sizeof(detail));
    }

    restore_ret = MotorMotion_EndSpeedScope(&speed_scope);
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }
    CHECK_ERROR(restore_ret);
    return restore_ret;
}
/**
 * @brief 按距离下发非阻塞运动命令。
 *
 * 函数只负责换算目标并下发，不等待电机到位。
 * @param move_mm 移动距离，单位 mm。
 * @param dir 运动方向。必须使用 MOTOR_DIRECTION_UP 或 MOTOR_DIRECTION_DOWN；函数据此换算符号、目标位置、速度模式或到位条件。
 * @param speed_x100 本次运动速度，0 表示使用默认速度。
 * @return 成功返回 NO_ERROR，否则返回参数或通信错误码。
 */
uint32_t MotorCtrl_MoveNoWait(float_t move_mm, int_fast32_t dir, uint32_t speed_x100)
{
    if (move_mm < 0.0f) { return (uint32_t)PARAM_RANGE_ERROR; }
    if (move_mm == 0.0f) { return (uint32_t)NO_ERROR; }
    if ((MotorDriver_IsDirValid(dir) == 0)) { return (uint32_t)PARAM_RANGE_ERROR; }

    /* 非阻塞入口返回后电机会继续跑，因此必须在下发目标前完成就绪门控。 */
    uint32_t ret = MotorDriver_CheckMotionReady();
    CHECK_ERROR(ret);

    /* 下发运动前先确认 TMC5130 配置和 24V 功率级，避免未上电仍开始规划运动。 */
    ret = MotorDriver_CheckHealth(MOTOR_DRIVER_HEALTH_BEFORE_MOTION);
    CHECK_ERROR(ret);

    ret = MotorDriver_ApplyOptionalSpeed(speed_x100);
    CHECK_ERROR(ret);

    ret = MotorDriver_SyncPositionOrCheckHealth(&stepper);
    CHECK_ERROR(ret);

    const double_t Lcur_mm = (double_t)g_measurement.debug_data.cable_length * 0.1;
    int32_t ticks = 0;

    velocity = MotorDriver_ComputeUniformVelocityFromLength(Lcur_mm);
    s_motor_driver.applied_velocity = velocity;

    ret = MotorMotion_DistanceToTicks(move_mm, dir, Lcur_mm, &ticks);
    CHECK_ERROR(ret);

    /* 6) 下发运动 */
    ret = stpr_moveBy(&stepper, &ticks, velocity);
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }
    MotorMotion_SetActiveState(MotorMotion_DisplayStateFromDirection(dir), false);
    ret = MotorDriver_SyncPositionOrCheckHealth(&stepper);
    CHECK_ERROR(ret);

    return (uint32_t)NO_ERROR;
}

/**
 * @brief 在零点处通过一圈运动标定第一圈周长。
 *
 * 电机下行一圈读取编码轮长度差，再结合尺带厚度反算首圈周长 C0。
 * @return 成功返回 NO_ERROR，否则返回运动、参数或测量错误码。
 */
static uint32_t MotorMotion_CalibrateFirstLoopInOperation(SafetyOutputAccessLease operation)
{
    const double_t t = MotorPosition_TapeThicknessMm();
    if (t <= 0.0) {
        (void)printf("首圈周长标定失败 | 尺带厚度非法 尺带厚度=%.4fmm\r\n", t);
        return (uint32_t)ENCODER_CIRCUMFERENCE_CALIBRATION_ERROR;
    }

    const int32_t one_rev_ticks = MotorPosition_TapeTicksPerRev();
    if (one_rev_ticks <= 0) {
        (void)printf("首圈周长标定失败 | 每圈步数非法 步数=%ld\r\n", (int32_t)one_rev_ticks);
        return (uint32_t)ENCODER_CIRCUMFERENCE_CALIBRATION_ERROR;
    }

    CHECK_COMMAND_SWITCH_AND_STOP(COMMAND_SWITCH_ABORT);

    /* 1) 记录零点长度 */
    const double_t L0 = MotorPosition_GetCurrentTapeLengthMm();

    /* 2) 下行一圈并等待停止（可打断） */
    uint32_t ret = MotorCtrl_MoveByTicksAndWait(one_rev_ticks, MotorCtrl_GetDefaultSpeedX100());
    if (ret != (uint32_t)NO_ERROR) {
        (void)printf("首圈周长标定失败 | 下行一圈失败 错误码：0x%08lX\r\n", (uint32_t)ret);
        return ret;
    }

    HAL_Delay(200);

    CHECK_COMMAND_SWITCH_AND_STOP(COMMAND_SWITCH_ABORT);

    /* 3) 读取一圈后的长度 */
    const double_t L1 = MotorPosition_GetCurrentTapeLengthMm();
    const double_t dL = L1 - L0;
    (void)printf("首圈周长标定采样 | 起点长度：%.1fmm | 终点长度：%.1fmm | 长度差=%.1fmm | 步数=%ld\r\n",
           L0, L1, dL, (int32_t)one_rev_ticks);
    if (dL <= 0.0) {
        (void)printf("首圈周长标定失败 | 一圈后尺带长度未增加 长度差=%.1fmm\r\n", dL);
        return (uint32_t)ENCODER_CIRCUMFERENCE_CALIBRATION_ERROR;
    }

    /* 新模型：第一圈放出长度：dL = C0 - pi*t => C0 = dL + pi*t */
    const double_t C0 = dL + (1.0 * M_PI * t);

    if (!((C0 > C0_MIN_MM) && (C0 < C0_MAX_MM))) {
        (void)printf("首圈周长标定失败 | C0越界 C0=%.3fmm | 范围=(%.1f, %.1f)\r\n",
               C0, C0_MIN_MM, C0_MAX_MM);
        return (uint32_t)ENCODER_CIRCUMFERENCE_CALIBRATION_ERROR;
    }

    (void)printf("首圈周长标定计算 | 长度差=%.1fmm | 尺带厚度=%.4fmm | C0=%.3fmm | 旧值=%lu(0.1mm) | 新值=%ld(0.1mm)\r\n",
           dL,
           t,
           C0,
           (uint32_t)g_deviceParams.first_loop_circumference_mm,
           (int32_t)llround(C0 * 10.0));
    SafetyOutputAccessLease mutation = DeviceParams_BeginMutationInOperation(operation);
    if (mutation.result != SAFETY_OUTPUT_ACCESS_GRANTED) {
        /* 参数事务拒绝的具体阶段只在线程打印；原错误返回不变。 */
        if ((__get_IPSR() == 0U) && (__get_PRIMASK() == 0U)) {
            (void)printf("电机参数操作失败\t原因：未取得参数操作许可\t函数：%s\t行：%u\r\n", __func__, (uint_fast32_t)__LINE__);
        }
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    g_deviceParams.first_loop_circumference_mm = (uint32_t)llround(C0 * 10.0);
    /* 标定零点流程会切回编码轮记步，此处同步清掉旧的电机局部周长，
     * 让后续再切回电机记步时从新的零点首圈周长开始。 */
    (void)MotorPosition_SetCircumWithLease(C0, mutation);
    if (DeviceParams_EndMutation(mutation) != SAFETY_OUTPUT_ACCESS_RELEASED) {
        /* 参数事务拒绝的具体阶段只在线程打印；原错误返回不变。 */
        if ((__get_IPSR() == 0U) && (__get_PRIMASK() == 0U)) {
            (void)printf("电机参数操作失败\t原因：参数事务归还失败\t函数：%s\t行：%u\r\n", __func__, (uint_fast32_t)__LINE__);
        }
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    ret = MotorCtrl_MoveAndWait((float_t)dL, MOTOR_DIRECTION_UP, MotorCtrl_GetDefaultSpeedX100()); /* 回到起点 */
    if (ret != (uint32_t)NO_ERROR) {
        (void)printf("首圈周长标定失败 | 回到起点失败 错误码：0x%08lX\r\n", (uint32_t)ret);
        return ret;
    }
    /* 首圈周长标定直接修改了系统参数 first_loop_circumference_mm。
     * 这个值会影响后续的尺带长度换算，所以标定成功后必须立即保存，
     * 同时通过 parameter_update_flag 通知 CPU3 刷新参数缓存。 */
    mutation = DeviceParams_BeginMutationInOperation(operation);
    if (mutation.result != SAFETY_OUTPUT_ACCESS_GRANTED) {
        /* 参数事务拒绝的具体阶段只在线程打印；原错误返回不变。 */
        if ((__get_IPSR() == 0U) && (__get_PRIMASK() == 0U)) {
            (void)printf("电机参数操作失败\t原因：未取得参数操作许可\t函数：%s\t行：%u\r\n", __func__, (uint_fast32_t)__LINE__);
        }
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    ret = DeviceParams_SaveInMutation(mutation);
    if (DeviceParams_EndMutation(mutation) != SAFETY_OUTPUT_ACCESS_RELEASED) {
        /* 参数事务拒绝的具体阶段只在线程打印；原错误返回不变。 */
        if ((__get_IPSR() == 0U) && (__get_PRIMASK() == 0U)) {
            (void)printf("电机参数操作失败\t原因：参数事务归还失败\t函数：%s\t行：%u\r\n", __func__, (uint_fast32_t)__LINE__);
        }
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }
    MotorMotion_ClearActiveState();
    return (uint32_t)NO_ERROR;
}

/*
 * 函数用途：用独立根票覆盖标定全程，使关闭排空不能漏掉运动中的参数收尾。
 * 调用场景：原首圈周长标定入口，不长期占用FC10短写入资源。
 * 关键约束：所有内核出口均归还根票；归还故障不能伪称成功或正常取消，不保证物理动作已完成。
 */
uint32_t MotorCtrl_CalibrateFirstLoopCircumferenceAtZero(void)
{
    SafetyOutputAccessLease operation = DeviceParams_BeginOperation();
    uint32_t ret;

    if (operation.result != SAFETY_OUTPUT_ACCESS_GRANTED) {
        /* 参数事务拒绝的具体阶段只在线程打印；原错误返回不变。 */
        if ((__get_IPSR() == 0U) && (__get_PRIMASK() == 0U)) {
            (void)printf("电机参数操作失败\t原因：未取得参数操作许可\t函数：%s\t行：%u\r\n", __func__, (uint_fast32_t)__LINE__);
        }
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    ret = MotorMotion_CalibrateFirstLoopInOperation(operation);
    if (DeviceParams_EndOperation(operation) != SAFETY_OUTPUT_ACCESS_RELEASED) {
        return ((ret != (uint32_t)NO_ERROR) && (ret != (uint32_t)STATE_SWITCH)) ? ret : (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }
    (void)printf("首圈周长标定成功 | 首圈周长=%lu(0.1mm)\r\n",
           (uint32_t)g_deviceParams.first_loop_circumference_mm);
    return (uint32_t)NO_ERROR;
}

/**
 * @brief 按距离运动并阻塞等待停止。
 *
 * 该接口是业务流程推荐的距离运动入口，内部包含目标规划、到位等待和保护检测。
 * @param mm 移动距离，单位 mm。
 * @param dir 运动方向。必须使用 MOTOR_DIRECTION_UP 或 MOTOR_DIRECTION_DOWN；函数据此换算符号、目标位置、速度模式或到位条件。
 * @param speed_x100 本次运动速度，0 表示使用默认速度。
 * @return 成功返回 NO_ERROR，否则返回运动、保护或打断错误码。
 */
uint32_t MotorCtrl_MoveAndWait(float_t mm, int_fast32_t dir, uint32_t speed_x100)
{
    return MotorCtrl_MoveAndWaitUntil(mm, dir, speed_x100, NULL);
}

/* 业务截止仅限本次调用，不修改默认运动超时；检查前保留命令切换及真实故障优先级。 */
static uint32_t MotorMotion_CheckDeadline(const MotorMoveDeadline *deadline)
{
    uint32_t ret;
    if (((
            (deadline == NULL)) ? 1 : ((
            ((HAL_GetTick() - deadline->start_tick) < deadline->timeout_ms)) ? 1 : 0))) {
        return (uint32_t)NO_ERROR;
    }
    ret = MotorCtrl_SlowStop();
    if (ret != (uint32_t)NO_ERROR) {
        /* 异常分析打印：原保护及收尾后只在线程输出，不改变原返回。 */
        if ((__get_IPSR() | __get_PRIMASK() | __get_BASEPRI() | __get_FAULTMASK()) == 0U) {
            (void)printf("电机预算截止退出：阶段=原慢停失败，返回=0x%08lX，预算=%lums，经过=%lums\r\n",
                (uint32_t)ret, (uint32_t)deadline->timeout_ms,
                (uint32_t)(HAL_GetTick() - deadline->start_tick));
        }
        /* 异常分析打印结束。 */
        return ret;
    }
    if (HasEffectiveCommandSwitchRequest()) {
        return (uint32_t)STATE_SWITCH;
    }
    if (g_measurement.device_status.error_code != (uint32_t)NO_ERROR) {
        return g_measurement.device_status.error_code;
    }
    /* 异常分析打印：原保护及收尾后只在线程输出，不改变原返回。 */
    if ((__get_IPSR() | __get_PRIMASK() | __get_BASEPRI() | __get_FAULTMASK()) == 0U) {
        (void)printf("电机预算截止退出：阶段=原慢停已返回成功，返回=0x%08lX，预算=%lums，经过=%lums，当前缓存位置=%ld(0.1mm)\r\n",
            (uint32_t)MOTOR_MOVE_DEADLINE_REACHED, (uint32_t)deadline->timeout_ms,
            (uint32_t)(HAL_GetTick() - deadline->start_tick), (int32_t)g_measurement.debug_data.sensor_position);
    }
    /* 异常分析打印结束。 */
    return MOTOR_MOVE_DEADLINE_REACHED;
}

/* 带业务截止的距离运动入口，沿用原目标规划、到位、碰撞和驱动保护，只增加提前停机边界。 */
uint32_t MotorCtrl_MoveAndWaitUntil(float_t mm, int_fast32_t dir, uint32_t speed_x100,
                                  const MotorMoveDeadline *deadline)
{
    uint32_t ret = (uint32_t)NO_ERROR;
    uint32_t restore_ret = (uint32_t)NO_ERROR;
    uint32_t sync_ret;
    MotorMotionSpeedScope speed_scope = { false, 0U };
    MotorMotionTargetPlan target_plan;
    float_t startPos_mm;
    float_t currentPos_mm;
    float_t targetPos_mm;
    float_t total_cmd_mm;
    float_t moved_mm;
    float_t diff_pct;
    float_t effective_speed_m_min;
    double_t estimated_wait_ms;
    uint32_t max_wait_ms;
    MotorDrumState drum;

    ret = MotorMotion_CheckDeadline(deadline);
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }
    if (mm <= 0.0f) {
        return (uint32_t)NO_ERROR;
    }
    if ((MotorDriver_IsDirValid(dir) == 0)) {
        return (uint32_t)PARAM_RANGE_ERROR;
    }

    /* 阻塞运动虽然后续会轮询保护，但首帧位置不可用时不能先下发运动。 */
    ret = MotorMotion_CheckReadyForProtectedMotion(false, false);
    CHECK_ERROR(ret);

    const uint32_t command_display_state = MotorMotion_DisplayStateFromDirection(dir);

    /* 阻塞型接口支持“本次命令临时速度”：
     * 开始前切到 speed_x100，结束后恢复到默认最大速度。 */
    ret = MotorMotion_BeginSpeedScope(&speed_scope, speed_x100);
    CHECK_ERROR(ret);

    ret = MotorMotion_CheckCommandAbortWithSpeedScope(&speed_scope);
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }

    ret = MotorMotion_RefreshActivePositionMm(&startPos_mm);
    if (ret != (uint32_t)NO_ERROR) {
        return MotorMotion_ReturnWithSpeedScope(ret, &speed_scope);
    }

    ret = MotorMotion_BuildRelativeTargetPlan(startPos_mm, mm, dir, &target_plan);
    if (ret != (uint32_t)NO_ERROR) {
        return MotorMotion_ReturnWithSpeedScope(ret, &speed_scope);
    }
    startPos_mm = target_plan.start_mm;
    targetPos_mm = target_plan.target_mm;
    total_cmd_mm = target_plan.distance_mm;

    /* 动态等待时限按本次计划距离和已生效线速度一次性计算。
     * 保留 1 小时下限，长距离按理论时间 2 倍并增加 1 分钟启停余量。 */
    effective_speed_m_min = MotorDriver_GetSpeedSetpointMMin();
    estimated_wait_ms = ((double_t)total_cmd_mm * 60.0) / (double_t)effective_speed_m_min;
    estimated_wait_ms = (estimated_wait_ms * 2.0) + 60000.0;
    if (estimated_wait_ms < 3600000.0) {
        estimated_wait_ms = 3600000.0;
    }
    if (estimated_wait_ms > (double_t)(UINT32_MAX - 1U)) {
        estimated_wait_ms = (double_t)(UINT32_MAX - 1U);
    }
    max_wait_ms = (uint32_t)ceil(estimated_wait_ms);

    ret = MotorMotion_CheckCommandAbortWithSpeedScope(&speed_scope);
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }

    /* 启动前准备也消耗刷新预算，禁止截止后再下发新的运动。 */
    ret = MotorMotion_CheckDeadline(deadline);
    if (ret != (uint32_t)NO_ERROR) {
        return MotorMotion_ReturnWithSpeedScope(ret, &speed_scope);
    }
    ret = MotorCtrl_MoveNoWait(total_cmd_mm, dir, 0U);
    ret = MotorMotion_CheckErrorWithSpeedScope(ret,
                                             &speed_scope,
                                             GetShortFilename(__FILE__),
                                             __LINE__,
                                             __func__);
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }
    MotorMotion_SetActiveState(command_display_state, true);

    ret = MotorMotion_WaitMoveStartObservation(command_display_state,
                                               &speed_scope,
                                               GetShortFilename(__FILE__),
                                               __LINE__,
                                               __func__, deadline);
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }

    ret = MotorMotion_WaitUntilStopWithTarget(&stepper,
                                              targetPos_mm,
                                              EPS_MM,
                                              dir,
                                              max_wait_ms, deadline);
    if (ret != (uint32_t)NO_ERROR) {
        /* 提前退出前先恢复临时速度，避免下一条命令沿用本次速度。 */
        return MotorMotion_ReturnWithSpeedScope(ret, &speed_scope);
    }

    ret = MotorMotion_CheckCommandAbortWithSpeedScope(&speed_scope);
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }

    ret = MotorMotion_RefreshActivePositionMm(&currentPos_mm);
    if (ret != (uint32_t)NO_ERROR) {
        return MotorMotion_ReturnWithSpeedScope(ret, &speed_scope);
    }

    moved_mm = fabsf(currentPos_mm - startPos_mm);
    MotorCtrl_UpdateDrumStateFromXActual(&stepper, &drum);

    /* 用 abs 计算误差百分比，避免方向口径导致的负值 */
    diff_pct = 100.0f * fabsf(moved_mm - total_cmd_mm) / total_cmd_mm;

    if ((diff_pct > 70.0f) && (total_cmd_mm > 5.0f)) {
        (void)printf("警告：检测到电机可能丢步！\r\n");
        (void)printf("目标：%.2f mm, 实际=%.2f mm, 误差=%.2f %%\r\n",
               total_cmd_mm, moved_mm, diff_pct);
        if (MotorCtrl_IsPositionSourceMotor()) {
            (void)printf("当前为电机步进位置源，忽略编码器丢步异常\r\n");
        } else {
            ret = (uint32_t)ENCODER_LOST_STEP;
        }
    } else {
        (void)printf("电机移动完成。\t");
        (void)printf("起点=%.2f mm, 目标：%.2f mm, 最终=%.2f mm\t",
               startPos_mm, targetPos_mm, currentPos_mm);
        (void)printf("期望：%.2f mm, 实际=%.2f mm, 偏差=%.2f %%\r\n",
               total_cmd_mm, moved_mm, diff_pct);
    }

    sync_ret = MotorDriver_SyncPositionOrCheckHealth(&stepper);
    if (sync_ret == (uint32_t)NO_ERROR) {
        MotorMotion_ClearActiveState();
    }

    /* 只有主命令整体结束后，才恢复默认速度。 */
    restore_ret = MotorMotion_EndSpeedScope(&speed_scope);
    /* 驱动同步错误优先；同步成功后仍需保留前面的编码器丢步结果。 */
    if (sync_ret != (uint32_t)NO_ERROR) {
        return sync_ret;
    }
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }
    CHECK_ERROR(restore_ret);
    return restore_ret;
}
/**
 * @brief 以指定速度连续上行收带。
 *
 * @param speed_x100 运动速度，0 表示使用默认速度。
 * @return 成功返回 NO_ERROR，否则返回参数或通信错误码。
 */
uint32_t MotorCtrl_MoveUp(uint32_t speed_x100)
{
    CHECK_COMMAND_SWITCH_AND_STOP(COMMAND_SWITCH_ABORT);

    uint32_t ret = MotorCtrl_MoveNoWait(2000.0f, MOTOR_DIRECTION_UP, speed_x100);
    CHECK_ERROR(ret);
    return (uint32_t)NO_ERROR;
}

/**
 * @brief 以指定速度连续下行放带。
 *
 * @param speed_x100 运动速度，0 表示使用默认速度。
 * @return 成功返回 NO_ERROR，否则返回参数或通信错误码。
 */
uint32_t MotorCtrl_MoveDown(uint32_t speed_x100)
{
    CHECK_COMMAND_SWITCH_AND_STOP(COMMAND_SWITCH_ABORT);

    uint32_t ret = MotorCtrl_MoveNoWait(200.0f, MOTOR_DIRECTION_DOWN, speed_x100);
    CHECK_ERROR(ret);
    return (uint32_t)NO_ERROR;
}

/**
 * @brief 检查命令切换、方向、运动门禁和驱动健康后启动连续速度模式。
 *
 * @param dir 运动方向。必须使用 MOTOR_DIRECTION_UP 或 MOTOR_DIRECTION_DOWN；函数据此换算符号、目标位置、速度模式或到位条件。
 * @param speed_x100 本次调试运动速度，单位 0.01 m/min；0 表示使用当前默认速度。
 * @return PARAM_RANGE_ERROR 表示参数超出允许范围；NO_ERROR 表示操作成功。
 */
uint32_t MotorCtrl_StartVelocity(int_fast32_t dir, uint32_t speed_x100)
{
    uint32_t ret;

    CHECK_COMMAND_SWITCH_AND_STOP(COMMAND_SWITCH_ABORT);

    if ((MotorDriver_IsDirValid(dir) == 0)) {
        return (uint32_t)PARAM_RANGE_ERROR;
    }

    ret = MotorDriver_CheckMotionReady();
    CHECK_ERROR(ret);

    ret = MotorDriver_CheckHealth(MOTOR_DRIVER_HEALTH_BEFORE_MOTION);
    CHECK_ERROR(ret);

    ret = MotorDriver_ApplyOptionalSpeed(speed_x100);
    CHECK_ERROR(ret);

    ret = MotorDriver_SyncPositionOrCheckHealth(&stepper);
    CHECK_ERROR(ret);

    ret = MotorMotion_StartJogVelocity(dir);
    CHECK_ERROR(ret);

    MotorMotion_SetVelocityActiveState(MotorMotion_DisplayStateFromDirection(dir));
    return (uint32_t)NO_ERROR;
}

/**
 * @brief 以低于常规速度参数分辨率的线速度启动液位近界面连续运动。
 *
 * @param dir 运动方向，必须为 MOTOR_DIRECTION_UP 或 MOTOR_DIRECTION_DOWN。
 * @param speed_m_min 精细线速度，单位 m/min，必须大于0且不超过设备最大线速度。
 * @return NO_ERROR表示启动成功，其他值为参数、驱动就绪、健康或通信错误。
 */
uint32_t MotorCtrl_StartFineVelocity(int_fast32_t dir, float_t speed_m_min)
{
    uint32_t ret;
    float_t current_mm;

    CHECK_COMMAND_SWITCH_AND_STOP(COMMAND_SWITCH_ABORT);

    if (((MotorDriver_IsDirValid(dir) == 0)) ||
        (!(speed_m_min > 0.0f)) ||
        (speed_m_min > ((float_t)MOTOR_LINEAR_SPEED_MAX_X100 / 100.0f))) {
        return (uint32_t)PARAM_RANGE_ERROR;
    }

    ret = MotorDriver_CheckMotionReady();
    CHECK_ERROR(ret);

    ret = MotorDriver_CheckHealth(MOTOR_DRIVER_HEALTH_BEFORE_MOTION);
    CHECK_ERROR(ret);

    ret = MotorDriver_SyncPositionOrCheckHealth(&stepper);
    CHECK_ERROR(ret);

    current_mm = (float_t)g_measurement.debug_data.cable_length * 0.1f;
    velocity = MotorMotion_CalcVelocityFromSpeedMMin(speed_m_min, current_mm);
    if (velocity == 0U) {
        return (uint32_t)PARAM_CONFIG_MISSING;
    }

    ret = MotorMotion_StartJogVelocity(dir);
    CHECK_ERROR(ret);

    MotorMotion_SetVelocityActiveState(MotorMotion_DisplayStateFromDirection(dir));
    return (uint32_t)NO_ERROR;
}

/**
 * @brief 获取当前传感器位置快照。
 *
 * @param pos_mm 输出当前位置，单位 mm；传入 NULL 时不执行操作。
 */
void MotorCtrl_SnapshotSensorPositionMm(float_t *pos_mm)
{
    if (pos_mm == NULL) {
        return;
    }

    int32_t pos_01mm = g_measurement.debug_data.sensor_position;
    *pos_mm = (float_t)pos_01mm / 10.0f;
}

/**
 * @brief 移动到指定绝对位置并等待停止。
 *
 * 函数根据当前位置与目标位置自动判断方向和距离。
 * @param target_mm 目标绝对位置，单位 mm。
 * @param speed_x100 本次运动速度，0 表示使用默认速度。
 * @return 成功返回 NO_ERROR，否则返回运动、打断或到位错误码。
 */
uint32_t MotorCtrl_MoveToPosition(float_t target_mm, uint32_t speed_x100)
{
    uint32_t ret = (uint32_t)NO_ERROR;
    MotorMotionSpeedScope speed_scope = { false, 0U };
    MotorMotionTargetPlan target_plan;
    float_t cur_mm;

    ret = MotorMotion_CheckAbsoluteTargetRange(target_mm);
    CHECK_ERROR(ret);

    /* 绝对位置运动依赖当前位置快照，位置源未就绪时直接拦截。 */
    ret = MotorDriver_CheckMotionReady();
    CHECK_ERROR(ret);

    ret = MotorMotion_BeginSpeedScope(&speed_scope, speed_x100);
    CHECK_ERROR(ret);

    /* 绝对位置运动用“小步逼近”的方式做，
     * 每一轮都重新读取当前位置，降低位置更新滞后带来的影响。 */
    for (int_fast32_t i = 0; i < 10; i++) {

        ret = MotorDriver_StopIfCommandSwitchRequested();
        if (ret != (uint32_t)NO_ERROR) {
            /* 提前退出前先恢复临时速度，避免下一条命令沿用本次速度。 */
            return MotorMotion_ReturnWithSpeedScope(ret, &speed_scope);
        }

        ret = MotorMotion_RefreshActivePositionMm(&cur_mm);
        if (ret != (uint32_t)NO_ERROR) {
            return MotorMotion_ReturnWithSpeedScope(ret, &speed_scope);
        }
        (void)printf("运动到位置 | 当前：%.3fmm | 目标：%.3fmm\r\n", cur_mm, target_mm);

        ret = MotorMotion_BuildAbsoluteTargetPlan(cur_mm, target_mm, EPS_MM, &target_plan);
        if (ret == (uint32_t)POSITION_DATA_INVALID) {
            (void)printf("运动到位置 | 当前快照异常：%.3fmm，取消移动\r\n", cur_mm);
        }
        if (ret != (uint32_t)NO_ERROR) {
            return MotorMotion_ReturnWithSpeedScope(ret, &speed_scope);
        }

        if (target_plan.already_reached) {
            (void)printf("到位 | 当前：%.3fmm ≈ 目标：%.3fmm (±%.2fmm)\r\n",
                   cur_mm, target_mm, EPS_MM);
            return MotorMotion_ReturnWithSpeedScope((uint32_t)NO_ERROR, &speed_scope);
        }

        (void)printf("运动到位置 | 方向：%s | 剩余距离：%.3fmm\r\n",
               MotorCtrl_DirectionText(target_plan.dir), target_plan.distance_mm);

        float_t plan_mm = target_plan.distance_mm;
        if (plan_mm < (EPS_MM * 2.0f)) {
            plan_mm = (EPS_MM * 2.0f);
        }
        ret = MotorCtrl_MoveAndWait(plan_mm, target_plan.dir, 0U);
        if (ret != (uint32_t)NO_ERROR) {
            /* 提前退出前先恢复临时速度，避免下一条命令沿用本次速度。 */
            return MotorMotion_ReturnWithSpeedScope(ret, &speed_scope); /* 含 COMMAND_SWITCH_ABORT */
        }
    }

    return MotorMotion_ReturnWithSpeedScope((uint32_t)NO_ERROR, &speed_scope);
}
/**
 * @brief 使用速度点动模式按相对距离运动并等待到位。
 *
 * 该接口不把目标距离一次性换算成 XTARGET，而是先下发方向和速度，运行中持续读取
 * 当前有效位置源；接近目标时切换到低速，达到或越过保护边界立即慢停。
 * @param mm 移动距离，单位 mm。
 * @param dir 运动方向。必须使用 MOTOR_DIRECTION_UP 或 MOTOR_DIRECTION_DOWN；函数据此换算符号、目标位置、速度模式或到位条件。
 * @param speed_x100 本次运动速度，0 表示使用当前默认速度。
 * @return 成功返回 NO_ERROR，否则返回运动、保护或打断错误码。
 */
uint32_t MotorCtrl_JogMoveAndWait(float_t mm, int_fast32_t dir, uint32_t speed_x100)
{
    float_t start_mm;
    MotorMotionTargetPlan target_plan;
    uint32_t ret;

    if (mm <= 0.0f) {
        return (uint32_t)NO_ERROR;
    }
    if ((MotorDriver_IsDirValid(dir) == 0)) {
        return (uint32_t)PARAM_RANGE_ERROR;
    }

    ret = MotorMotion_CheckReadyForProtectedMotion(false, true);
    CHECK_ERROR(ret);

    ret = MotorMotion_RefreshActivePositionMm(&start_mm);
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }

    ret = MotorMotion_BuildRelativeTargetPlan(start_mm, mm, dir, &target_plan);
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }
    return MotorMotion_JogMoveToTargetInternal(target_plan.target_mm, target_plan.dir, speed_x100);
}

/**
 * @brief 使用速度点动模式运动到绝对位置并等待到位。
 *
 * 该接口用于长距离运动的提前减速场景：启动前只计算目标方向，运行中按有效位置源
 * 判断剩余距离、减速距离、越界和异常停止，不依赖拟合距离一次性生成 XTARGET。
 * @param target_mm 目标位置，单位 mm。
 * @param speed_x100 本次运动速度，0 表示使用当前默认速度。
 * @return 成功返回 NO_ERROR，否则返回运动、保护或打断错误码。
 */
uint32_t MotorCtrl_JogMoveToPosition(float_t target_mm, uint32_t speed_x100)
{
    MotorMotionTargetPlan target_plan;
    float_t cur_mm;
    uint32_t ret;

    ret = MotorMotion_CheckAbsoluteTargetRange(target_mm);
    CHECK_ERROR(ret);

    ret = MotorMotion_CheckReadyForProtectedMotion(false, true);
    CHECK_ERROR(ret);

    ret = MotorMotion_RefreshActivePositionMm(&cur_mm);
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }

    ret = MotorMotion_BuildAbsoluteTargetPlan(cur_mm,
                                              target_mm,
                                              MOTOR_JOG_POSITION_EPS_MM,
                                              &target_plan);
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }
    if (target_plan.already_reached) {
        return (uint32_t)NO_ERROR;
    }

    return MotorMotion_JogMoveToTargetInternal(target_plan.target_mm, target_plan.dir, speed_x100);
}
/**
 * @brief 急停电机并刷新状态。
 *
 * 急停会立即下发停止，并短暂关闭再重新使能驱动。
 * @return 成功返回 NO_ERROR，否则返回停止或等待错误码。
 */
uint32_t MotorCtrl_QuickStop(void)
{
    uint32_t ret;

    /* 急停必须主动尝试下发停止命令，避免驱动状态读取失败时跳过停机。 */
    ret = MotorDriver_StopAndMarkStopped();
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }

    stpr_disableDriver(&stepper);
    HAL_Delay(4000);
    stpr_enableDriver(&stepper);

    (void)MotorPosition_SyncDebugDrumState(&stepper);
    MotorMotion_ClearActiveState();
    /*
     * 快停确认停稳后也强制保存编码器基线；只在编码器作为位置源且位置/首帧均可信时执行。
     */
    if ((((!MotorCtrl_IsPositionSourceMotor())) ? ((Encoder_IsReady()) ? 1 : 0) : 0)) {
        ret = Encoder_SaveCurrentPosition();
        if (ret != (uint32_t)NO_ERROR) {
            return ret;
        }
    }
    return MotorDriver_SetSpeedQuiet(g_deviceParams.max_motor_speed);
}
/**
 * @brief 慢停电机并等待斜坡减速结束。
 *
 * 只下发停止命令，保留驱动斜坡减速行为。
 * @return 成功返回 NO_ERROR，否则返回停止或等待错误码。
 */
uint32_t MotorCtrl_SlowStop(void)
{
    uint32_t ret;

    ret = MotorDriver_StopAndMarkStopped();
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }

    /* 慢停后必须等 RAMPSTAT.vzero 确认停稳，再恢复软件速度设定。
     * 否则 TMC5130 仍处于速度模式时写回 VMAX，可能导致电机继续运行。 */
    ret = MotorMotion_WaitStoppedAfterStopCommand(MOTOR_STOP_WAIT_TIMEOUT_MS);
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }

    /*
     * 电机确认停稳后强制提交当前编码器快照。
     * 受控断电流程必须在该接口成功返回后才允许切断电源。
     */
    if ((((!MotorCtrl_IsPositionSourceMotor())) ? ((Encoder_IsReady()) ? 1 : 0) : 0)) {
        ret = Encoder_SaveCurrentPosition();
        if (ret != (uint32_t)NO_ERROR) {
            return ret;
        }
    }
    return MotorDriver_SetSpeedQuiet(g_deviceParams.max_motor_speed);
}

/**
 * @brief 获取上层显示用电机运动状态。
 *
 * @return 0 表示停止，1 表示上行，2 表示下行。
 */
uint32_t MotorCtrl_GetDisplayState(void)
{
    uint32_t motor_state = g_measurement.debug_data.motor_state;
    bool is_moving = false;
    uint32_t ret;

    if (!s_motor_driver.initialized) {
        return MotorMotion_IsDisplayStateActive(motor_state) ? motor_state : 0U;
    }

    if (!s_motor_driver.motion_command_active) {
        s_motor_driver.motion_wait_active = false;
        s_motor_driver.continuous_velocity_active = false;
        s_motor_driver.continuous_velocity_start_tick = 0U;
        g_measurement.debug_data.motor_state = 0U;
        return 0U;
    }

    /* 连续速度的停止有效性由50ms后台轮询统一验证，读取显示状态不能抢先清除命令方向。 */
    if (s_motor_driver.continuous_velocity_active &&
        MotorMotion_IsDisplayStateActive(motor_state)) {
        return motor_state;
    }

    ret = MotorDriver_ReadMovingState(&stepper, &is_moving);
    if (ret != (uint32_t)NO_ERROR) {
        return MotorMotion_IsDisplayStateActive(motor_state) ? motor_state : 0U;
    }

    if (!is_moving) {
        if (s_motor_driver.motion_wait_active) {
            return MotorMotion_IsDisplayStateActive(motor_state) ? motor_state : 0U;
        }
        if (MotorMotion_IsDisplayStateActive(motor_state)) {
            MotorMotion_ClearActiveState();
        }
        return 0U;
    }

    if (MotorMotion_IsDisplayStateActive(motor_state)) {
        return motor_state;
    }

    motor_state = MotorDriver_InferDisplayStateFromDriver(&stepper);
    if (MotorMotion_IsDisplayStateActive(motor_state)) {
        g_measurement.debug_data.motor_state = motor_state;
        return motor_state;
    }
    return 0U;
}

/**
 * @brief 调试/维护用无检测阻塞运动。
 *
 * 该接口不做撞底和丢步保护，只用于现场调试或受控维护流程。
 * @param mm 移动距离，单位 mm。
 * @param dir 运动方向。必须使用 MOTOR_DIRECTION_UP 或 MOTOR_DIRECTION_DOWN；函数据此换算符号、目标位置、速度模式或到位条件。
 * @param speed_x100 本次运动速度，0 表示使用默认速度。
 *
 * @return 返回无撞底和丢步检测阻塞运动结果；NO_ERROR 表示到位，其他值保留命令切换、驱动或超时错误。
 */
uint32_t MotorCtrl_MoveBlockingNoDetect(float_t mm, int_fast32_t dir, uint32_t speed_x100)
{
    return MotorMotion_MoveBlockingNoDetectInternal(mm, dir, speed_x100, false, false);
}

/**
 * @brief 兼容入口：执行不带撞底和丢步检测、且不打印过程日志的阻塞运动。
 *
 * @param mm 本次电机运动的距离，单位 mm。
 * @param dir 运动方向。必须使用 MOTOR_DIRECTION_UP 或 MOTOR_DIRECTION_DOWN；函数据此换算符号、目标位置、速度模式或到位条件。
 * @param speed_x100 本次调试运动速度，单位 0.01 m/min；0 表示使用当前默认速度。
 * @return 返回静默无检测阻塞运动结果；NO_ERROR 表示到位，其他值保留命令切换、驱动或超时错误。
 */
uint32_t MotorCtrl_MoveBlockingNoDetectQuiet(float_t mm, int_fast32_t dir, uint32_t speed_x100)
{
    return MotorMotion_MoveBlockingNoDetectInternal(mm, dir, speed_x100, false, false);
}

/**
 * @brief 强制调试无检测阻塞运动。
 *
 * 只绕过编码器首帧门控，仍保留上电安全停机、驱动初始化和 TMC 健康检查。
 * 仅供人工强制上/下行等调试命令使用，正常测量流程不能调用。
 *
 * @param mm 本次电机运动的距离，单位 mm。
 * @param dir 运动方向。必须使用 MOTOR_DIRECTION_UP 或 MOTOR_DIRECTION_DOWN；函数据此换算符号、目标位置、速度模式或到位条件。
 * @param speed_x100 本次调试运动速度，单位 0.01 m/min；0 表示使用当前默认速度。
 * @return 返回强制调试无检测阻塞运动结果；NO_ERROR 表示到位，不可绕过的驱动或超时错误原样返回。
 */
uint32_t MotorCtrl_MoveBlockingNoDetectForceDebug(float_t mm, int_fast32_t dir, uint32_t speed_x100)
{
    return MotorMotion_MoveBlockingNoDetectInternal(mm, dir, speed_x100, true, true);
}

/**
 * @brief 执行不带碰撞和丢步检测的阻塞运动，同时维护临时速度作用域和基本驱动错误。
 *
 * @param mm 本次电机运动的距离，单位 mm。
 * @param dir 运动方向。必须使用 MOTOR_DIRECTION_UP 或 MOTOR_DIRECTION_DOWN；函数据此换算符号、目标位置、速度模式或到位条件。
 * @param speed_x100 本次调试运动速度，单位 0.01 m/min；0 表示使用当前默认速度。
 * @param ignore_encoder_ready true 表示本次受控调试动作允许跳过编码器就绪门禁，false 表示执行完整门禁。
 * @param verbose true 表示输出调试过程日志，false 表示静默执行。
 * @return PARAM_RANGE_ERROR 表示参数超出允许范围；NO_ERROR 表示操作成功。
 */
static uint32_t MotorMotion_MoveBlockingNoDetectInternal(float_t mm,
                                                         int_fast32_t dir,
                                                         uint32_t speed_x100,
                                                         bool ignore_encoder_ready,
                                                         bool verbose)
{
    MotorMotionSpeedScope speed_scope = { false, 0U };
    uint32_t ret;

    if (mm <= 0.0f) { return (uint32_t)PARAM_RANGE_ERROR; }
    if ((MotorDriver_IsDirValid(dir) == 0)) { return (uint32_t)PARAM_RANGE_ERROR; }

    /* 无检测只跳过撞底/丢步检测；强制调试入口才允许额外绕过编码器首帧。 */
    ret = MotorMotion_CheckReadyForProtectedMotion(ignore_encoder_ready, true);
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }

    /* 该接口是“无检测”版本，只保留基础运动和日志。
     * 但为了让语义一致，临时速度恢复策略仍然与其他阻塞接口保持一致。 */
    ret = MotorMotion_BeginSpeedScope(&speed_scope, speed_x100);
    if (ret != (uint32_t)NO_ERROR) {
        (void)printf("无检测阻塞运动：速度设置失败 错误码：0x%08lX\r\n", (uint32_t)ret);
        return ret;
    }

    if (verbose) {
        (void)printf("无检测阻塞运动：距离=%.2f, 方向：%s\r\n", mm, MotorCtrl_DirectionText(dir));
    }

    ret = MotorDriver_SyncPositionOrCheckHealth(&stepper);
    if (ret != (uint32_t)NO_ERROR) {
        /* 提前退出前先恢复临时速度，避免下一条命令沿用本次速度。 */
        return MotorMotion_ReturnWithSpeedScope(ret, &speed_scope);
    }

    const double_t Lcur_mm = (double_t)g_measurement.debug_data.cable_length * 0.1;
    int32_t ticks = 0;

    ret = MotorMotion_DistanceToTicks(mm, dir, Lcur_mm, &ticks);
    if (ret != (uint32_t)NO_ERROR) {
        return MotorMotion_ReturnWithSpeedScope(ret, &speed_scope);
    }

    velocity = MotorDriver_ComputeUniformVelocityFromLength(Lcur_mm);
    s_motor_driver.applied_velocity = velocity;

    ret = MotorDriver_StopIfCommandSwitchRequested();
    if (ret != (uint32_t)NO_ERROR) {
        /* 提前退出前先恢复临时速度，避免下一条命令沿用本次速度。 */
        return MotorMotion_ReturnWithSpeedScope(ret, &speed_scope);
    }
    ret = stpr_moveBy(&stepper, &ticks, velocity);
    if (ret != (uint32_t)NO_ERROR) {
        (void)printf("无检测阻塞运动：目标位置越界 错误码：0x%08lX\r\n", (uint32_t)ret);
        return MotorMotion_ReturnWithSpeedScope(ret, &speed_scope);
    }
    MotorMotion_SetActiveState(MotorMotion_DisplayStateFromDirection(dir), true);
    ret = MotorDriver_SyncPositionOrCheckHealth(&stepper);
    if (ret != (uint32_t)NO_ERROR) {
        /* 提前退出前先恢复临时速度，避免下一条命令沿用本次速度。 */
        return MotorMotion_ReturnWithSpeedScope(ret, &speed_scope);
    }
    HAL_Delay(100);

    uint32_t last_vel_refresh_tick = HAL_GetTick();
    bool is_moving = true;
    while (1) {
        ret = MotorCtrl_IsDriverMoving(&stepper, &is_moving);
        if (ret != (uint32_t)NO_ERROR) {
            return MotorMotion_ReturnWithSpeedScope(ret, &speed_scope);
        }
        if (!is_moving) {
            break;
        }
        ret = MotorMotion_CheckAbortRefreshAndHealth(&stepper, &last_vel_refresh_tick);
        if (ret != (uint32_t)NO_ERROR) {
            /* 提前退出前先恢复临时速度，避免下一条命令沿用本次速度。 */
            return MotorMotion_ReturnWithSpeedScope(ret, &speed_scope);
        }
        if (verbose) {
            MotorLostStep_NoDetectRuntimeLogUpdate();
        }
    }

    MotorMotion_ClearActiveState();
    ret = MotorDriver_SyncPositionOrCheckHealth(&stepper);
    if (ret != (uint32_t)NO_ERROR) {
        /* 提前退出前先恢复临时速度，避免下一条命令沿用本次速度。 */
        return MotorMotion_ReturnWithSpeedScope(ret, &speed_scope);
    }

    ret = MotorMotion_EndSpeedScope(&speed_scope);
    if (ret != (uint32_t)NO_ERROR) {
        (void)printf("无检测阻塞运动：恢复默认速度失败 错误码：0x%08lX\r\n", (uint32_t)ret);
        return ret;
    }

    return (uint32_t)NO_ERROR;
}

/**
 * @brief 等待 XACTUAL 离开启动位置，期间响应命令切换并检查驱动健康。
 *
 * @param requested_ticks 节拍数。
 * @param xactual_before 等待启动前读取的 TMC5130 XACTUAL 位置值。
 * @param speed_scope 本次运动临时速度作用域，记录进入前速度及是否需要在退出路径恢复。
 * @return NO_ERROR 表示 XACTUAL 已离开启动位置；STATE_SWITCH 和驱动错误在恢复临时速度后返回，观察窗口内始终无位移返回 MOTOR_STEP_ERROR。
 */
static uint32_t MotorMotion_WaitTicksStartChanged(int32_t requested_ticks,
                                                  int32_t xactual_before,
                                                  const MotorMotionSpeedScope *speed_scope)
{
    uint32_t ret;
    uint32_t start_wait_tick = HAL_GetTick();
    uint32_t last_vel_refresh_tick = start_wait_tick;
    int32_t xactual_after = xactual_before;
    int32_t xtarget_after = 0;
    int32_t rampstat_after = 0;
    int32_t gstat_after = 0;
    char detail[128];

    do {
        ret = MotorMotion_CheckAbortRefreshAndHealth(&stepper, &last_vel_refresh_tick);
        if (ret != (uint32_t)NO_ERROR) {
            /* 提前退出前先恢复临时速度，避免下一条命令沿用本次速度。 */
            return MotorMotion_ReturnWithSpeedScope(ret, speed_scope);
        }
        if (stpr_tryReadInt(&stepper, TMC5130_XACTUAL, &xactual_after) &&
            (xactual_after != xactual_before)) {
            return (uint32_t)NO_ERROR;
        }
        HAL_Delay(10);
    } while ((HAL_GetTick() - start_wait_tick) < 500U);

    (void)stpr_tryReadInt(&stepper, TMC5130_XTARGET, &xtarget_after);
    (void)stpr_tryReadInt(&stepper, TMC5130_RAMPSTAT, &rampstat_after);
    (void)stpr_tryReadInt(&stepper, TMC5130_GSTAT, &gstat_after);
    (void)MotorMotion_EndSpeedScope(speed_scope);
    (void)snprintf(detail, sizeof(detail),
             "变化前：%ld,变化后：%ld,目标：%ld,目标寄存器：%ld,斜坡状态：0x%08lX,全局状态：0x%08lX",
             (int32_t)xactual_before,
             (int32_t)xactual_after,
             (int32_t)requested_ticks,
             (int32_t)xtarget_after,
             (uint32_t)rampstat_after,
             (uint32_t)gstat_after);
    ErrorLog_WarnDetail(ERROR_LOG_MODULE_MOTOR,
                        ERROR_LOG_OP_STEP_MOTION,
                        ErrorLog_GetReasonByCode((uint32_t)MOTOR_STEP_ERROR),
                        ERROR_LOG_ACTION_STOP_MOTOR,
                        detail);
    (void)printf("步进运动失败 | 500ms内XACTUAL未变化 | 变化前：%ld | 变化后：%ld | 目标：%ld | XTARGET=%ld | RAMPSTAT=0x%08lX | GSTAT=0x%08lX\r\n",
           (int32_t)xactual_before,
           (int32_t)xactual_after,
           (int32_t)requested_ticks,
           (int32_t)xtarget_after,
           (uint32_t)rampstat_after,
           (uint32_t)gstat_after);
    MotorMotion_ClearActiveState();
    return (uint32_t)MOTOR_STEP_ERROR;
}

/**
 * @brief 等待累计 tick 到达目标，持续检查命令切换、超时和驱动健康。
 *
 * @param target_ticks 目标节拍数。
 * @param detail 错误或诊断记录使用的详细信息。
 * @param detail_size detail 输出缓冲区总容量，单位字节；格式化诊断时始终为末尾 NUL 保留空间。
 * @return NO_ERROR 表示实际位置进入目标容差；命令切换或驱动检查失败返回原错误，XACTUAL 读取失败返回 MOTOR_TMC_COMM_ERROR，长期未到位返回 MOTOR_ARRIVAL_WAIT_TIMEOUT。
 */
static uint32_t MotorMotion_WaitTicksReachTarget(int32_t target_ticks,
                                                 char *detail,
                                                 size_t detail_size)
{
    uint32_t ret;
    uint32_t settle_start_tick = HAL_GetTick();
    uint32_t last_vel_refresh_tick = settle_start_tick;
    const int32_t target_tolerance_ticks = 1024;

    /* YM 局部周长标定依赖下行一圈后的编码轮长度。
     * 仅看 RAMPSTAT.vzero 可能过早返回，这里再确认 XACTUAL 已到 XTARGET 附近。 */
    while (1) {
        int32_t xactual_now = 0;
        int32_t diff_ticks;

        ret = MotorDriver_StopIfCommandSwitchRequested();
        if (ret != (uint32_t)NO_ERROR) {
            return ret;
        }
        if (!stpr_tryReadInt(&stepper, TMC5130_XACTUAL, &xactual_now)) {
            (void)snprintf(detail, detail_size,
                     "寄存器：XACTUAL,目标位置：%ld",
                     (int32_t)target_ticks);
            ErrorLog_WarnDetail(ERROR_LOG_MODULE_MOTOR,
                                ERROR_LOG_OP_WAIT_STOP,
                                ERROR_LOG_REASON_COMM_FAIL,
                                ERROR_LOG_ACTION_STOP_MOTOR,
                                detail);
            return (uint32_t)MOTOR_TMC_COMM_ERROR;
        }

        diff_ticks = xactual_now - target_ticks;
        if (diff_ticks < 0) {
            diff_ticks = -diff_ticks;
        }
        if (diff_ticks <= target_tolerance_ticks) {
            return (uint32_t)NO_ERROR;
        }
        /* 电机已停但实际位置长期未进入目标容差时按到位等待超时处理，并保留目标、实测和差值现场。 */
        if ((HAL_GetTick() - settle_start_tick) > MOTOR_STOP_WAIT_TIMEOUT_MS) {
            (void)snprintf(detail, detail_size,
                     "实际位置：%ld,目标位置：%ld,差值：%ld,超时：%lums",
                     (int32_t)xactual_now,
                     (int32_t)target_ticks,
                     (int32_t)diff_ticks,
                     (uint32_t)MOTOR_STOP_WAIT_TIMEOUT_MS);
            ErrorLog_WarnDetail(ERROR_LOG_MODULE_MOTOR,
                                ERROR_LOG_OP_WAIT_STOP,
                                ErrorLog_GetReasonByCode((uint32_t)MOTOR_ARRIVAL_WAIT_TIMEOUT),
                                ERROR_LOG_ACTION_STOP_MOTOR,
                                detail);
            (void)printf("ticks运动等待到位超时 | 实际位置：%ld | 目标位置：%ld | 差值：%ld\r\n",
                   (int32_t)xactual_now,
                   (int32_t)target_ticks,
                   (int32_t)diff_ticks);
            return (uint32_t)MOTOR_ARRIVAL_WAIT_TIMEOUT;
        }
        MotorDriver_RefreshVelocityDuringRun(&stepper, &last_vel_refresh_tick);
        ret = MotorDriver_SyncPositionOrCheckHealth(&stepper);
        if (ret != (uint32_t)NO_ERROR) {
            return ret;
        }
        HAL_Delay(10U);
    }
}
/**
 * @brief 将业务距离换算为 TMC5130 相对 ticks。
 *
 * 上层方向只负责表达收带/放带；本函数统一处理有符号尺带长度、局部周长优先级、
 * 卷筒模型和 int32 目标范围钳位，避免多个运动入口各自维护一份换算逻辑。
 *
 * @param move_mm 本次相对运动距离，单位 mm。
 * @param dir 运动方向。必须使用 MOTOR_DIRECTION_UP 或 MOTOR_DIRECTION_DOWN；函数据此换算符号、目标位置、速度模式或到位条件。
 * @param current_length_mm 当前值。该值是当前尺带长度，单位 mm；卷筒半径随该长度变化，函数据此把移动距离换算为微步数。
 * @param ticks 用于返回按当前位置卷筒周长换算的目标微步数。
 * @return SYSTEM_CALL_CONDITION_ERROR 表示当前系统状态不允许执行；PARAM_RANGE_ERROR 表示参数超出允许范围；NO_ERROR 表示操作成功。
 */
static uint32_t MotorMotion_DistanceToTicks(float_t move_mm,
                                            int_fast32_t dir,
                                            double_t current_length_mm,
                                            int32_t *ticks)
{
    double_t delta_length_mm;
    double_t target_length_mm;
    double_t local_circumference_mm;
    int64_t ticks64;

    if (ticks == NULL) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    *ticks = 0;

    if (move_mm < 0.0f) {
        return (uint32_t)PARAM_RANGE_ERROR;
    }
    if (move_mm == 0.0f) {
        return (uint32_t)NO_ERROR;
    }
    if ((MotorDriver_IsDirValid(dir) == 0)) {
        return (uint32_t)PARAM_RANGE_ERROR;
    }

    delta_length_mm = (double_t)move_mm;
    if (dir == MOTOR_DIRECTION_UP) {
        delta_length_mm = -delta_length_mm;
    }
    target_length_mm = current_length_mm + delta_length_mm;

    local_circumference_mm = MotorPosition_GetLocalCircumferenceFromParams();
    if ((g_deviceParams.position_count_mode == POSITION_COUNT_MODE_MOTOR) &&
        (local_circumference_mm > 1e-6)) {
        ticks64 = MotorPosition_RoundToInt64((delta_length_mm / local_circumference_mm) *
                                            (double_t)MotorPosition_TapeTicksPerRev());
    } else {
        const double_t C0 = MotorPosition_TapeC0Mm();
        const double_t t  = MotorPosition_TapeThicknessMm();
        double_t ncur;
        double_t ntar;
        double_t dn;

        if (C0 <= 0.0) {
            return (uint32_t)PARAM_CONFIG_MISSING;
        }
        ncur = MotorPosition_TapeTurnsFromSignedLength(current_length_mm, C0, t);
        ntar = MotorPosition_TapeTurnsFromSignedLength(target_length_mm, C0, t);
        dn = ntar - ncur;
        ticks64 = MotorPosition_RoundToInt64(dn * (double_t)MotorPosition_TapeTicksPerRev());
    }

    if (ticks64 > (int64_t)INT32_MAX) {
        ticks64 = (int64_t)INT32_MAX;
    }
    if (ticks64 < (int64_t)INT32_MIN) {
        ticks64 = (int64_t)INT32_MIN;
    }
    *ticks = (int32_t)ticks64;
    return (uint32_t)NO_ERROR;
}

/**
 * @brief 临时切换运动速度并保存退出时需要恢复的原速度。
 *
 * @param scope 保存临时速度覆盖及恢复状态的作用域对象。
 * @param speed_x100 本次调试运动速度，单位 0.01 m/min；0 表示使用当前默认速度。
 * @return NO_ERROR 表示作用域对象已保存原速度并按需应用临时速度；scope 为空返回 SYSTEM_CALL_CONDITION_ERROR，其他值为速度范围、驱动状态或寄存器写入错误。
 */
static uint32_t MotorMotion_BeginSpeedScope(MotorMotionSpeedScope *scope,
                                            uint32_t speed_x100)
{
    if (scope == NULL) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }

    return MotorDriver_BeginTemporarySpeed(speed_x100,
                                           &scope->restore_needed,
                                           &scope->restore_speed_x100);
}

/**
 * @brief 结束临时速度作用域，恢复进入运动前的速度。
 *
 * @param scope 保存临时速度覆盖及恢复状态的作用域对象。
 * @return NO_ERROR 表示无需恢复或原速度已恢复；scope 为空返回 SYSTEM_CALL_CONDITION_ERROR，其他值为恢复速度时的驱动错误。
 */
static uint32_t MotorMotion_EndSpeedScope(const MotorMotionSpeedScope *scope)
{
    if (scope == NULL) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }

    return MotorDriver_EndTemporarySpeed(scope->restore_needed,
                                         scope->restore_speed_x100);
}

/**
 * @brief 恢复临时速度后返回当前运动结果。
 *
 * @param ret 上一层调用返回的结果码。函数在恢复临时速度、停止点动或保存故障定位后原样传播该运动结果。
 * @param scope 保存临时速度覆盖及恢复状态的作用域对象。
 * @return scope 为空时保留原错误，原结果正常则返回 SYSTEM_CALL_CONDITION_ERROR；scope 有效时按原运动错误优先、速度恢复错误次之的顺序返回。
 */
static uint32_t MotorMotion_ReturnWithSpeedScope(uint32_t ret,
                                                 const MotorMotionSpeedScope *scope)
{
    if (scope == NULL) {
        return (ret != (uint32_t)NO_ERROR) ? ret : (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }

    /* 预算截止不是原始硬件错误，速度恢复失败不能被它覆盖。 */
    if (ret == MOTOR_MOVE_DEADLINE_REACHED) {
        uint32_t restore_ret = MotorMotion_EndSpeedScope(scope);
        return (restore_ret == (uint32_t)NO_ERROR) ? ret : restore_ret;
    }
    return MotorDriver_ReturnAfterTemporarySpeed(ret,
                                                 scope->restore_needed,
                                                 scope->restore_speed_x100);
}

/**
 * @brief 发生运动错误时先恢复临时速度，再进入统一错误处理。
 *
 * @param ret 上一层调用返回的结果码。函数在恢复临时速度、停止点动或保存故障定位后原样传播该运动结果。
 * @param scope 保存临时速度覆盖及恢复状态的作用域对象。
 * @param file 诊断输出关联的源文件名称。
 * @param line 触发当前错误出口或运动保护检查的源代码行号；与 file 和 func 一起保存，用于最终故障日志定位。
 * @param func 发起当前运动 API 的源函数名字符串；恢复临时速度后交给统一错误处理保存。
 * @return 无局部或全局故障时返回 NO_ERROR；存在故障时先恢复临时速度，再返回统一错误处理结果或锁存的真实错误码。
 */
static uint32_t MotorMotion_CheckErrorWithSpeedScope(uint32_t ret,
                                                     const MotorMotionSpeedScope *scope,
                                                     const char *file,
                                                     uint32_t line,
                                                     const char *func)
{
    if (ret != (uint32_t)NO_ERROR) {
        const uint32_t handled_ret = FaultManager_HandleCheckError(ret, file, line, func);
        (void)MotorMotion_EndSpeedScope(scope);
        return handled_ret;
    }

    /* 局部检测未返回错误但全局故障已被异步锁存时，仍需走统一故障出口并结束临时速度范围。 */
    if (g_measurement.device_status.error_code != (uint32_t)NO_ERROR) {
        const uint32_t handled_ret =
            FaultManager_HandleGlobalError(g_measurement.device_status.error_code,
                                          file,
                                          line,
                                          func);
        (void)MotorMotion_EndSpeedScope(scope);
        return handled_ret;
    }

    if (HasEffectiveCommandSwitchRequest()) {
        const uint32_t switch_ret = FaultManager_HandleCommandSwitch();
        (void)MotorMotion_EndSpeedScope(scope);
        /* 异常分析打印：原保护及收尾后只在线程输出，不改变原返回。 */
        const uint32_t context_ipsr = __get_IPSR();
        const uint32_t context_primask = __get_PRIMASK();
        const uint32_t context_basepri = __get_BASEPRI();
        const uint32_t context_faultmask = __get_FAULTMASK();
        if ((context_ipsr | context_primask | context_basepri | context_faultmask) == 0U) {
            const uint32_t current_command =
                (uint32_t)g_measurement.device_status.current_command;
            const uint32_t pending_command = (uint32_t)g_deviceParams.command;
            (void)printf("电机命令切换退出：位置=%s:%lu，函数=%s，当前命令=%lu，参数待执行命令=%lu，流程返回=0x%08lX\r\n",
                file, (uint32_t)line, func, current_command,
                pending_command, (uint32_t)switch_ret);
        }
        /* 异常分析打印结束。 */
        return switch_ret;
    }

    return (uint32_t)NO_ERROR;
}

/**
 * @brief 检查命令切换打断，并在打断时恢复本次临时速度。
 *
 * @details 调用场景：阻塞运动入口已经进入 MotorMotionSpeedScope 后使用。
 * @note 关键约束：返回非 NO_ERROR 时已经完成速度恢复，调用方直接返回该错误码。
 *
 * @param scope 保存临时速度覆盖及恢复状态的作用域对象。
 * @return 没有命令切换时返回 NO_ERROR；检测到切换时先恢复临时速度，再返回 STATE_SWITCH 或速度恢复失败码。
 */
static uint32_t MotorMotion_CheckCommandAbortWithSpeedScope(const MotorMotionSpeedScope *scope)
{
    uint32_t ret;

    ret = MotorDriver_StopIfCommandSwitchRequested();
    if (ret != (uint32_t)NO_ERROR) {
        return MotorMotion_ReturnWithSpeedScope(ret, scope);
    }

    return (uint32_t)NO_ERROR;
}

/**
 * @brief 统一执行受保护运动的运行前门控。
 *
 * @details 调用场景：正式运动、Jog 运动和无检测运动下发前。
 * @note 关键约束：只封装既有就绪/健康检查；是否绕过编码器首帧和是否检查健康由调用方显式选择。
 *
 * @param ignore_encoder_ready true 表示本次受控调试动作允许跳过编码器就绪门禁，false 表示执行完整门禁。
 * @param check_health true 表示启动运动前同时检查驱动器健康状态，false 表示只检查基础门禁。
 * @return NO_ERROR 表示驱动、24V、位置源、编码器首帧和运动前健康检查均通过；其他值为对应门禁的参数、驱动、编码器、电源或位置错误。
 */
static uint32_t MotorMotion_CheckReadyForProtectedMotion(bool ignore_encoder_ready,
                                                        bool check_health)
{
    uint32_t ret;

    ret = ignore_encoder_ready ? MotorDriver_CheckMotionReadyForceDebug()
                               : MotorDriver_CheckMotionReady();
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }

    if (check_health) {
        ret = MotorDriver_CheckHealth(MOTOR_DRIVER_HEALTH_BEFORE_MOTION);
        if (ret != (uint32_t)NO_ERROR) {
            return ret;
        }
    }

    return (uint32_t)NO_ERROR;
}

/**
 * @brief 等待正式位置运动下发后的启动观察窗口。
 *
 * @details 调用场景：MotorCtrl_MoveAndWait() 下发 MoveNoWait 后，到位等待前。
 * @note 关键约束：只抽取原有 100 次、10ms 观察流程，不改变启动节奏和保护顺序。
 *
 * @param command_display_state 命令显示状态。
 * @param speed_scope 本次运动临时速度作用域；启动观察失败时用于恢复进入前速度。
 * @param file 诊断输出关联的源文件名称。
 * @param line 触发当前错误出口或运动保护检查的源代码行号；与 file 和 func 一起保存，用于最终故障日志定位。
 * @param func 发起本次位置运动的源函数名字符串；启动观察失败时写入统一故障上下文。
 * @return NO_ERROR 表示启动观察窗口内已确认位置变化或驱动正常启动；其他值为命令切换、位置读取、驱动健康或启动观察失败码。
 */
static uint32_t MotorMotion_WaitMoveStartObservation(uint32_t command_display_state,
                                                     const MotorMotionSpeedScope *speed_scope,
                                                     const char *file,
                                                     uint32_t line,
                                                     const char *func,
                                                     const MotorMoveDeadline *deadline)
{
    uint32_t ret;
    uint32_t prewait_vel_refresh_tick;

    prewait_vel_refresh_tick = HAL_GetTick();
    for (int_fast32_t i = 0; i < 100; i++) {
        ret = MotorMotion_CheckCommandAbortWithSpeedScope(speed_scope);
        if (ret != (uint32_t)NO_ERROR) {
            return ret;
        }

        ret = MotorMotion_CheckDeadline(deadline);
        if (ret != (uint32_t)NO_ERROR) {
            return MotorMotion_ReturnWithSpeedScope(ret, speed_scope);
        }

        MotorDriver_RefreshVelocityDuringRun(&stepper, &prewait_vel_refresh_tick);
        ret = MotorCtrl_PollRuntimePosition();
        ret = MotorMotion_CheckErrorWithSpeedScope(ret,
                                                  speed_scope,
                                                  file,
                                                  line,
                                                  func);
        if (ret != (uint32_t)NO_ERROR) {
            return ret;
        }

        MotorMotion_SetActiveState(command_display_state, true);
        HAL_Delay(10);
    }

    return (uint32_t)NO_ERROR;
}

/**
 * @brief 集中执行等待循环内的命令切换、速度刷新和 TMC 同步/健康检查。
 *
 * @details 调用场景：阻塞等待循环已确认电机仍在运动后，每轮进入路径专属检查前。
 * @note 关键约束：不处理路径专属的速度恢复、撞底、丢步、目标判断或停机收尾。
 *
 * @param tmc5130 目标 TMC5130 驱动实例。对象保存 SPI 句柄、片选 GPIO 和使能 GPIO，底层寄存器访问与驱动使能操作均通过该实例定位硬件。
 * @param last_vel_refresh_tick 用于读取并更新上一次动态速度刷新时刻的 HAL 毫秒节拍。
 * @return SYSTEM_CALL_CONDITION_ERROR 表示当前系统状态不允许执行；NO_ERROR 表示操作成功。
 */
static uint32_t MotorMotion_CheckAbortRefreshAndHealth(const TMC5130TypeDef *tmc5130,
                                                       uint32_t *last_vel_refresh_tick)
{
    uint32_t ret;

    if ((tmc5130 == NULL) || (last_vel_refresh_tick == NULL)) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }

    ret = MotorDriver_StopIfCommandSwitchRequested();
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }

    MotorDriver_RefreshVelocityDuringRun(tmc5130, last_vel_refresh_tick);
    ret = MotorDriver_SyncPositionOrCheckHealth(tmc5130);
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }

    return (uint32_t)NO_ERROR;
}

/**
 * @brief 电机确认停稳后同步最终位置并清理活动状态。
 *
 * @details 调用场景：等待循环发现驱动不再运动后，返回 NO_ERROR 前使用。
 * @note 关键约束：只做最终同步和状态清理；同步失败时保留原始错误码且不清活动状态。
 *
 * @param tmc5130 目标 TMC5130 驱动实例。对象保存 SPI 句柄、片选 GPIO 和使能 GPIO，底层寄存器访问与驱动使能操作均通过该实例定位硬件。
 * @return SYSTEM_CALL_CONDITION_ERROR 表示当前系统状态不允许执行；NO_ERROR 表示操作成功。
 */
static uint32_t MotorMotion_CheckStoppedAndRefresh(const TMC5130TypeDef *tmc5130)
{
    uint32_t ret;

    if (tmc5130 == NULL) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }

    ret = MotorDriver_SyncPositionOrCheckHealth(tmc5130);
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }

    MotorMotion_ClearActiveState();
    return (uint32_t)NO_ERROR;
}
/**
 * @brief 将业务方向转换为上层显示状态。
 *
 * @param dir 运动方向。必须使用 MOTOR_DIRECTION_UP 或 MOTOR_DIRECTION_DOWN；函数据此换算符号、目标位置、速度模式或到位条件。
 * @return 返回运动方向对应的上行或下行显示状态；方向非法时返回函数定义的安全默认状态。
 */
static uint32_t MotorMotion_DisplayStateFromDirection(int_fast32_t dir)
{
    if (dir == MOTOR_DIRECTION_UP) {
        return 1U;
    }
    if (dir == MOTOR_DIRECTION_DOWN) {
        return 2U;
    }
    return 0U;
}

/**
 * @brief 将相对 ticks 方向转换为上层显示状态。
 *
 * @param ticks 节拍数。
 * @return 根据目标微步数正负返回上行、下行或停止显示状态。
 */
static uint32_t MotorMotion_DisplayStateFromTicks(int32_t ticks)
{
    if (ticks > 0) {
        return 2U;
    }
    if (ticks < 0) {
        return 1U;
    }
    return 0U;
}

/**
 * @brief 判断显示状态是否代表有效运动方向。
 *
 * @param display_state 待转换为文字或运动方向的上层电机显示状态。
 * @return true 表示 display_state 为 1 或 2，分别代表有效的上行或下行显示状态；false 表示其它值，不代表活动运动方向。
 */
static bool MotorMotion_IsDisplayStateActive(uint32_t display_state)
{
    return (display_state == 1U) || (display_state == 2U);
}

/**
 * @brief 统一置位当前运动状态。
 *
 * @param display_state 待转换为文字或运动方向的上层电机显示状态。
 * @param wait_active true 表示进入需要等待完成的运动状态，false 表示只发布瞬时运动状态。
 */
void MotorMotion_SetActiveState(uint32_t display_state, bool wait_active)
{
    if (!MotorMotion_IsDisplayStateActive(display_state)) {
        MotorMotion_ClearActiveState();
        return;
    }

    s_motor_driver.motion_command_active = true;
    s_motor_driver.motion_wait_active = wait_active;
    s_motor_driver.continuous_velocity_active = false;
    s_motor_driver.continuous_velocity_start_tick = 0U;
    g_measurement.debug_data.motor_state = display_state;
}

/**
 * @brief 发布连续速度命令的方向和首次启动时间。
 *
 * 同方向调速沿用原启动时间，避免频率闭环反复改速时无限延长启动观察窗口。
 * @param display_state 本次连续速度命令对应的上行或下行显示状态。
 */
void MotorMotion_SetVelocityActiveState(uint32_t display_state)
{
    const bool keep_start_tick = (
            ((
                s_motor_driver.motion_command_active) ? ((((
                ((
                    s_motor_driver.continuous_velocity_active) ? ((
                    (g_measurement.debug_data.motor_state == display_state)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) != 0;
    const uint32_t start_tick = s_motor_driver.continuous_velocity_start_tick;

    MotorMotion_SetActiveState(display_state, false);
    if (MotorMotion_IsDisplayStateActive(display_state)) {
        s_motor_driver.continuous_velocity_active = true;
        s_motor_driver.continuous_velocity_start_tick =
                keep_start_tick ? start_tick : HAL_GetTick();
    }
}

/**
 * @brief 统一清除当前运动状态。
 */
void MotorMotion_ClearActiveState(void)
{
    s_motor_driver.motion_command_active = false;
    s_motor_driver.motion_wait_active = false;
    s_motor_driver.continuous_velocity_active = false;
    s_motor_driver.continuous_velocity_start_tick = 0U;
    g_measurement.debug_data.motor_state = 0U;
}

/**
 * @brief 判断当前位置是否已经到达或越过目标。
 *
 * @param current_mm 当前位置，单位 mm。
 * @param target_mm 目标位置，单位 mm。
 * @param eps_mm 判断目标到位或越界使用的位置容差，单位 mm。
 * @param dir 运动方向。必须使用 MOTOR_DIRECTION_UP 或 MOTOR_DIRECTION_DOWN；函数据此换算符号、目标位置、速度模式或到位条件。
 * @return true 表示当前位置已经到达或越过目标；false 表示当前位置尚未到达或越过目标。
 */
static bool MotorMotion_ShouldStopAtTarget(float_t current_mm,
                                           float_t target_mm,
                                           float_t eps_mm,
                                           int_fast32_t dir)
{
    if (fabsf(current_mm - target_mm) <= eps_mm) {
        return true;
    }
    if (dir == MOTOR_DIRECTION_DOWN) {
        return current_mm <= target_mm;
    }
    if (dir == MOTOR_DIRECTION_UP) {
        return current_mm >= target_mm;
    }
    return false;
}

/**
 * @brief 到位后下发停止并等待驱动确认停稳。
 *
 * @param tmc5130 目标 TMC5130 驱动实例。对象保存 SPI 句柄、片选 GPIO 和使能 GPIO，底层寄存器访问与驱动使能操作均通过该实例定位硬件。
 * @return NO_ERROR 表示已下发停止并确认驱动停稳；其他值为慢停、停稳状态读取、驱动通信或停止超时错误。
 */
static uint32_t MotorMotion_StopAtTargetAndWait(const TMC5130TypeDef *tmc5130)
{
    uint32_t ret;
    bool is_moving = true;

    ret = MotorDriver_StopAndMarkStopped();
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }

    while (1) {
        ret = MotorCtrl_IsDriverMoving(tmc5130, &is_moving);
        if (ret != (uint32_t)NO_ERROR) {
            return ret;
        }
        if (!is_moving) {
            break;
        }
        CHECK_COMMAND_SWITCH_AND_STOP(COMMAND_SWITCH_ABORT);
        ret = MotorDriver_SyncPositionOrCheckHealth(tmc5130);
        CHECK_ERROR(ret);
        HAL_Delay(5U);
    }

    MotorMotion_ClearActiveState();
    return (uint32_t)NO_ERROR;
}
/* ===================== 私有函数实现 ===================== */

/**
 * @brief 点动模式运动到目标位置的内部实现。
 *
 * 进入前已经明确目标和方向；本函数负责临时速度、运行中保护、提前降速、慢停和速度恢复。
 *
 * @param target_mm 目标位置，单位 mm。
 * @param dir 运动方向。必须使用 MOTOR_DIRECTION_UP 或 MOTOR_DIRECTION_DOWN；函数据此换算符号、目标位置、速度模式或到位条件。
 * @param speed_x100 本次调试运动速度，单位 0.01 m/min；0 表示使用当前默认速度。
 * @return PARAM_RANGE_ERROR 表示参数超出允许范围。
 */
static uint32_t MotorMotion_JogMoveToTargetInternal(float_t target_mm,
                                                    int_fast32_t dir,
                                                    uint32_t speed_x100)
{
    uint32_t ret;
    MotorMotionSpeedScope speed_scope = { false, 0U };
    bool slow_mode = false;
    uint32_t start_tick;
    uint32_t last_vel_refresh_tick;
    uint32_t fast_velocity;
    float_t cur_mm = 0.0f;
    float_t remaining_mm;
    float_t slowdown_distance_mm = MOTOR_JOG_SLOWDOWN_DISTANCE_MM;
    uint32_t display_state;
    TMC5130DiagnosticSnapshot before_check = {0};

    if ((MotorDriver_IsDirValid(dir) == 0)) {
        return (uint32_t)PARAM_RANGE_ERROR;
    }

    ret = MotorMotion_CheckReadyForProtectedMotion(false, true);
    CHECK_ERROR(ret);

    ret = MotorMotion_BeginSpeedScope(&speed_scope, speed_x100);
    CHECK_ERROR(ret);

    MotorDriver_UpdateVelocityFromParams();
    fast_velocity = velocity;

    ret = MotorDriver_StopIfCommandSwitchRequested();
    if (ret != (uint32_t)NO_ERROR) {
        return MotorMotion_ReturnWithSpeedScope(ret, &speed_scope);
    }

    ret = MotorDriver_SyncPositionOrCheckHealth(&stepper);
    if (ret != (uint32_t)NO_ERROR) {
        return MotorMotion_ReturnWithSpeedScope(ret, &speed_scope);
    }

    ret = MotorMotion_RefreshJogPositionChecked(&cur_mm, target_mm, dir);
    if (ret != (uint32_t)NO_ERROR) {
        return MotorMotion_ReturnWithSpeedScope(ret, &speed_scope);
    }

    ret = MotorMotion_CalcJogSlowdownDistanceMm(cur_mm, fast_velocity, &slowdown_distance_mm);
    if (ret != (uint32_t)NO_ERROR) {
        return MotorMotion_ReturnWithSpeedScope(ret, &speed_scope);
    }

    remaining_mm = MotorMotion_RemainingDistanceToTarget(cur_mm, target_mm, dir);
    if (remaining_mm <= MOTOR_JOG_POSITION_EPS_MM) {
        return MotorMotion_ReturnWithSpeedScope((uint32_t)NO_ERROR, &speed_scope);
    }

    if (remaining_mm <= slowdown_distance_mm) {
        ret = MotorDriver_SetSpeedQuiet(MOTOR_JOG_CREEP_SPEED_X100);
        if (ret != (uint32_t)NO_ERROR) {
            return MotorMotion_ReturnWithSpeedScope(ret, &speed_scope);
        }
        MotorDriver_UpdateVelocityFromParams();
        (void)printf("Jog start creep | target=%.3fmm | current=%.3fmm | remaining=%.3fmm | slowdown=%.3fmm | VMAX=%lu\r\n",
               target_mm,
               cur_mm,
               remaining_mm,
               slowdown_distance_mm,
               (uint32_t)velocity);
        slow_mode = true;
    }

    if (!slow_mode) {
        velocity = fast_velocity;
    }
    ret = MotorMotion_StartJogVelocity(dir);
    if (ret != (uint32_t)NO_ERROR) {
        return MotorMotion_ReturnWithSpeedScope(ret, &speed_scope);
    }

    display_state = MotorMotion_DisplayStateFromDirection(dir);
    MotorMotion_SetActiveState(display_state, true);
    MotorCtrl_LostStepInit();
    start_tick = HAL_GetTick();
    last_vel_refresh_tick = start_tick;

    while (1) {
        bool is_moving = true;

        ret = MotorDriver_StopIfCommandSwitchRequested();
        if (ret != (uint32_t)NO_ERROR) {
            return MotorMotion_ReturnWithSpeedScope(ret, &speed_scope);
        }

        TMC5130_GetDiagnosticSnapshot(&before_check);

        ret = MotorDriver_SyncPositionOrCheckHealth(&stepper);
        if (ret != (uint32_t)NO_ERROR) {
            return MotorMotion_StopJogAndRestore(ret, &speed_scope, target_mm, dir, before_check.sequence);
        }

        TMC5130_GetDiagnosticSnapshot(&before_check);

        ret = MotorMotion_RefreshJogPositionChecked(&cur_mm, target_mm, dir);
        if (ret != (uint32_t)NO_ERROR) {
            return MotorMotion_StopJogAndRestore(ret, &speed_scope, target_mm, dir, before_check.sequence);
        }

        remaining_mm = MotorMotion_RemainingDistanceToTarget(cur_mm, target_mm, dir);
        if (remaining_mm <= MOTOR_JOG_STOP_TRIGGER_MM) {
            /* 先保存原打印所用的触发值，再执行原收尾；不让串口输出推迟停止。 */
            const uint32_t trigger_velocity = (s_motor_driver.applied_velocity != 0U) ? s_motor_driver.applied_velocity : velocity;
            const uint32_t exit_ret = MotorMotion_StopJogAndRestore((uint32_t)NO_ERROR, &speed_scope, target_mm, dir, 0U);
            (void)printf("电机点动停止触发：目标=%.3fmm，检测时位置=%.3fmm，检测时剩余=%.3fmm，触发阈值=%.3fmm，触发时VMAX=%lu，原收尾返回=0x%08lX\r\n",
                   target_mm, cur_mm, remaining_mm, MOTOR_JOG_STOP_TRIGGER_MM,
                   (uint32_t)trigger_velocity, (uint32_t)exit_ret);
            return exit_ret;
        }


        if ((!slow_mode) && (remaining_mm <= slowdown_distance_mm)) {
            /* 接近目标后改用低速 VMAX 继续速度模式，减少停止惯性造成的过冲。 */
            TMC5130_GetDiagnosticSnapshot(&before_check);
            ret = MotorDriver_SetSpeedQuiet(MOTOR_JOG_CREEP_SPEED_X100);
            if (ret != (uint32_t)NO_ERROR) {
                return MotorMotion_StopJogAndRestore(ret, &speed_scope, target_mm, dir, before_check.sequence);
            }
            MotorDriver_UpdateVelocityFromParams();
            (void)printf("Jog switch creep | target=%.3fmm | current=%.3fmm | remaining=%.3fmm | slowdown=%.3fmm | VMAX=%lu\r\n",
                   target_mm,
                   cur_mm,
                   remaining_mm,
                   slowdown_distance_mm,
                   (uint32_t)velocity);
            TMC5130_GetDiagnosticSnapshot(&before_check);
            ret = MotorMotion_StartJogVelocity(dir);
            if (ret != (uint32_t)NO_ERROR) {
                return MotorMotion_StopJogAndRestore(ret, &speed_scope, target_mm, dir, before_check.sequence);
            }
            slow_mode = true;
            MotorMotion_SetActiveState(display_state, true);
        } else {
            MotorDriver_RefreshVelocityDuringRun(&stepper, &last_vel_refresh_tick);
        }

        WeightCollisionSnapshot collision_snapshot = { 0 };
        TMC5130_GetDiagnosticSnapshot(&before_check);
        ret = MotorMotion_CheckJogRuntimeGuards(start_tick, &is_moving, &collision_snapshot);
        if (ret != (uint32_t)NO_ERROR) {
            const uint32_t exit_ret = MotorMotion_StopJogAndRestore(ret, &speed_scope, target_mm, dir, before_check.sequence);
            if (ret == (uint32_t)WEIGHT_COLLISION_DETECTED) {
                Weight_PrintCollisionSnapshot(&collision_snapshot);
            }
            return exit_ret;
        }

        HAL_Delay(MOTOR_JOG_POLL_MS);
    }
}

/**
 * @brief 按当前有效位置源刷新并获取当前位置快照。
 *
 * @param pos_mm 位置值，单位 mm。
 * @return SYSTEM_CALL_CONDITION_ERROR 表示当前系统状态不允许执行；NO_ERROR 表示操作成功。
 */
static uint32_t MotorMotion_RefreshActivePositionMm(float_t *pos_mm)
{
    if (pos_mm == NULL) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }

    MotorCtrl_RefreshPositionFromActiveSource();
    MotorCtrl_SnapshotSensorPositionMm(pos_mm);
    return (uint32_t)NO_ERROR;
}

/**
 * @brief 判断位置快照是否在罐高兜底范围内。
 *
 * @param pos_mm 位置值，单位 mm。
 * @return true 表示位置快照位于 -罐高-1000 mm 至 罐高+1000 mm 的兜底区间内；当罐高无效时按 500000 mm 计算边界；false 表示位置超出该保护范围。
 */
static bool MotorMotion_IsPositionSnapshotValid(float_t pos_mm)
{
    float_t guard_tank_height_mm = (float_t)g_deviceParams.tankHeight / 10.0f;
    float_t min_valid_mm;
    float_t max_valid_mm;

    if ((guard_tank_height_mm <= 0.0f) || (guard_tank_height_mm > 500000.0f)) {
        guard_tank_height_mm = 500000.0f;
    }

    min_valid_mm = -guard_tank_height_mm - 1000.0f;
    max_valid_mm = guard_tank_height_mm + 1000.0f;
    return (pos_mm >= min_valid_mm) && (pos_mm <= max_valid_mm);
}

/**
 * @brief 按当前位置、相对距离和方向生成统一目标规划。
 *
 * @details 调用场景：正式相对运动和 Jog 相对点动入口共用。
 * @note 关键约束：只做目标计算和边界检查，不决定后续使用位置目标模式还是速度点动模式。
 *
 * @param start_mm 起始位置。
 * @param move_mm 本次相对运动距离，单位 mm。
 * @param dir 运动方向。必须使用 MOTOR_DIRECTION_UP 或 MOTOR_DIRECTION_DOWN；函数据此换算符号、目标位置、速度模式或到位条件。
 * @param plan 用于返回已经完成边界校验的电机运动计划。
 * @return SYSTEM_CALL_CONDITION_ERROR 表示当前系统状态不允许执行；NO_ERROR 表示操作成功；PARAM_RANGE_ERROR 表示参数超出允许范围。
 */
static uint32_t MotorMotion_BuildRelativeTargetPlan(float_t start_mm,
                                                    float_t move_mm,
                                                    int_fast32_t dir,
                                                    MotorMotionTargetPlan *plan)
{
    uint32_t ret;

    if (plan == NULL) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }

    plan->start_mm = start_mm;
    plan->target_mm = start_mm;
    plan->distance_mm = 0.0f;
    plan->dir = dir;
    plan->already_reached = false;

    if (move_mm <= 0.0f) {
        plan->already_reached = true;
        return (uint32_t)NO_ERROR;
    }
    if ((MotorDriver_IsDirValid(dir) == 0)) {
        return (uint32_t)PARAM_RANGE_ERROR;
    }
    if (!MotorMotion_IsPositionSnapshotValid(start_mm)) {
        return (uint32_t)POSITION_DATA_INVALID;
    }

    plan->distance_mm = move_mm;
    plan->target_mm = start_mm + ((dir == MOTOR_DIRECTION_UP) ? move_mm : -move_mm);

    ret = MotorMotion_CheckAbsoluteTargetRange(plan->target_mm);
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }

    return (uint32_t)NO_ERROR;
}

/**
 * @brief 按当前位置和绝对目标生成统一目标规划。
 *
 * @details 调用场景：正式到绝对位置和 Jog 到绝对位置入口共用。
 * @note 关键约束：只输出方向、剩余距离和是否已经到位，调用方继续选择执行策略。
 *
 * @param current_mm 当前位置，单位 mm。
 * @param target_mm 目标位置，单位 mm。
 * @param eps_mm 判断目标到位或越界使用的位置容差，单位 mm。
 * @param plan 用于返回已经完成边界校验的电机运动计划。
 * @return 返回按当前位置和绝对目标生成统一目标规划；有符号边界按函数内饱和规则处理。
 */
static uint32_t MotorMotion_BuildAbsoluteTargetPlan(float_t current_mm,
                                                    float_t target_mm,
                                                    float_t eps_mm,
                                                    MotorMotionTargetPlan *plan)
{
    float_t effective_eps_mm = eps_mm;
    float_t delta_mm;
    uint32_t ret;

    if (plan == NULL) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }

    plan->start_mm = current_mm;
    plan->target_mm = target_mm;
    plan->distance_mm = 0.0f;
    plan->dir = MOTOR_DIRECTION_UP;
    plan->already_reached = false;

    ret = MotorMotion_CheckAbsoluteTargetRange(target_mm);
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }
    if (!MotorMotion_IsPositionSnapshotValid(current_mm)) {
        return (uint32_t)POSITION_DATA_INVALID;
    }

    if (effective_eps_mm < 0.0f) {
        effective_eps_mm = 0.0f;
    }
    delta_mm = target_mm - current_mm;
    if (fabsf(delta_mm) <= effective_eps_mm) {
        plan->already_reached = true;
        return (uint32_t)NO_ERROR;
    }

    plan->dir = (delta_mm > 0.0f) ? MOTOR_DIRECTION_UP : MOTOR_DIRECTION_DOWN;
    plan->distance_mm = fabsf(delta_mm);
    return (uint32_t)NO_ERROR;
}

/**
 * @brief 校验绝对目标位置是否落在允许的机械行程内。
 *
 * @param target_mm 目标位置，单位 mm。
 * @return 目标和罐高均为有限有效值且 target_mm 位于 0 至 tankHeight 范围内时返回 NO_ERROR；其他情况返回 PARAM_RANGE_ERROR。
 */
static uint32_t MotorMotion_CheckAbsoluteTargetRange(float_t target_mm)
{
    float_t tank_height_mm = (float_t)g_deviceParams.tankHeight / 10.0f;

    if ((isfinite(target_mm) == 0)) {
        (void)printf("电机目标拒绝：阶段=目标非有限值，目标=%.3fmm\r\n", target_mm);
        return (uint32_t)PARAM_RANGE_ERROR;
    }
    if ((tank_height_mm <= 0.0f) || (tank_height_mm > 500000.0f)) {
        (void)printf("电机目标拒绝：阶段=罐高参数非法，目标=%.3fmm，罐高=%.3fmm\r\n",
               target_mm,
               tank_height_mm);
        return (uint32_t)PARAM_RANGE_ERROR;
    }
    if ((target_mm < 0.0f) || (target_mm > tank_height_mm)) {
        (void)printf("电机目标拒绝：阶段=机械行程限制，目标=%.3fmm，允许=0.000~%.3fmm\r\n",
               target_mm,
               tank_height_mm);
        return (uint32_t)PARAM_RANGE_ERROR;
    }

    return (uint32_t)NO_ERROR;
}

/**
 * @brief 按方向计算当前位置到目标的剩余距离。
 *
 * @param current_mm 当前位置，单位 mm。
 * @param target_mm 目标位置，单位 mm。
 * @param dir 运动方向。必须使用 MOTOR_DIRECTION_UP 或 MOTOR_DIRECTION_DOWN；函数据此换算符号、目标位置、速度模式或到位条件。
 * @return 返回沿当前运动方向到目标位置的剩余距离，单位 mm；已经越过目标时返回 0。
 */
static float_t MotorMotion_RemainingDistanceToTarget(float_t current_mm,
                                                   float_t target_mm,
                                                   int_fast32_t dir)
{
    float_t remaining_mm;

    if (dir == MOTOR_DIRECTION_UP) {
        remaining_mm = target_mm - current_mm;
    } else if (dir == MOTOR_DIRECTION_DOWN) {
        remaining_mm = current_mm - target_mm;
    } else {
        return 0.0f;
    }

    return (remaining_mm > 0.0f) ? remaining_mm : 0.0f;
}

/**
 * @brief 判断当前位置是否已经越过目标超过允许保护量。
 *
 * @param current_mm 当前位置，单位 mm。
 * @param target_mm 目标位置，单位 mm。
 * @param dir 运动方向。必须使用 MOTOR_DIRECTION_UP 或 MOTOR_DIRECTION_DOWN；函数据此换算符号、目标位置、速度模式或到位条件。
 * @param limit_mm 上限。
 * @return true 表示当前位置已经越过目标超过允许保护量；false 表示当前位置尚未越过目标超过允许保护量。
 */
static bool MotorMotion_IsOvershotPastTarget(float_t current_mm,
                                             float_t target_mm,
                                             int_fast32_t dir,
                                             float_t limit_mm)
{
    float_t effective_limit_mm = limit_mm;
    if (effective_limit_mm < 0.0f) {
        effective_limit_mm = 0.0f;
    }

    if (dir == MOTOR_DIRECTION_UP) {
        return current_mm > (target_mm + effective_limit_mm);
    }
    if (dir == MOTOR_DIRECTION_DOWN) {
        return current_mm < (target_mm - effective_limit_mm);
    }
    return false;
}

/**
 * @brief 刷新 Jog 当前位置，并统一检查快照范围和越界保护。
 *
 * @param cur_mm 用于返回当前有效位置的输出参数，单位 mm。
 * @param target_mm 目标位置，单位 mm。
 * @param dir 运动方向。必须使用 MOTOR_DIRECTION_UP 或 MOTOR_DIRECTION_DOWN；函数据此换算符号、目标位置、速度模式或到位条件。
 * @return NO_ERROR 表示当前位置快照有效且未越过目标保护；读取失败返回原错误，非法快照返回 POSITION_DATA_INVALID，越过目标返回 POSITION_TARGET_OVERRUN。
 */
static uint32_t MotorMotion_RefreshJogPositionChecked(float_t *cur_mm,
                                                      float_t target_mm,
                                                      int_fast32_t dir)
{
    uint32_t ret;

    ret = MotorMotion_RefreshActivePositionMm(cur_mm);
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }
    if (!MotorMotion_IsPositionSnapshotValid(*cur_mm)) {
        return (uint32_t)POSITION_DATA_INVALID;
    }
    if (MotorMotion_IsOvershotPastTarget(*cur_mm,
                                         target_mm,
                                         dir,
                                         MOTOR_JOG_OVERSHOOT_LIMIT_MM)) {
        return (uint32_t)POSITION_TARGET_OVERRUN;
    }

    return (uint32_t)NO_ERROR;
}

/**
 * @brief 集中执行 Jog 循环每轮末尾的运行保护检查。
 *
 * @details 调用场景：速度点动模式已经启动后，每轮位置、减速和停机判断完成之后。
 * @note 关键约束：不计算剩余距离、不切换速度、不下发停机；只返回应由上层慢停收尾的错误码。
 *
 * @param start_tick 起始位置节拍。
 * @param is_moving 用于返回 TMC5130 当前是否仍在运动。
 * @return SYSTEM_CALL_CONDITION_ERROR 表示当前系统状态不允许执行；NO_ERROR 表示操作成功。
 */
static uint32_t MotorMotion_CheckJogRuntimeGuards(uint32_t start_tick,
                                                  bool *is_moving,
                                                  WeightCollisionSnapshot *collision_snapshot)
{
    uint32_t ret;

    if (is_moving == NULL) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }

    ret = MotorDriver_CheckHealth(MOTOR_DRIVER_HEALTH_RUNNING);
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }

    ret = Weight_CheckCollisionWithSnapshot(collision_snapshot);
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }

    ret = MotorCtrl_CheckLostStepAutoTiming(g_measurement.debug_data.sensor_position);
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }

    ret = MotorCtrl_IsDriverMoving(&stepper, is_moving);
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }
    if ((((!(*is_moving))) ? ((((HAL_GetTick() - start_tick) > MOTOR_JOG_START_GRACE_MS)) ? 1 : 0) : 0)) {
        return (uint32_t)MOTOR_STEP_ERROR;
    }

    if ((HAL_GetTick() - start_tick) > MOTOR_JOG_MAX_RUN_MS) {
        return (uint32_t)MOTOR_RUN_TIMEOUT;
    }

    return (uint32_t)NO_ERROR;
}
/**
 * @brief 根据 TMC5130 当前斜坡参数估算点动模式提前减速距离。
 *
 * @param current_mm 当前位置，单位 mm。
 * @param fast_velocity TMC5130 快速段速度寄存器值。
 * @param slowdown_mm 用于返回按当前斜坡参数估算的提前减速距离，单位 mm。
 * @return SYSTEM_CALL_CONDITION_ERROR 表示当前系统状态不允许执行；NO_ERROR 表示操作成功。
 */
static uint32_t MotorMotion_CalcJogSlowdownDistanceMm(float_t current_mm,
                                                      uint32_t fast_velocity,
                                                      float_t *slowdown_mm)
{
    int32_t dmax_reg = 0;
    int32_t d1_reg = 0;
    int32_t amax_reg = 0;
    bool dmax_valid = false;
    bool d1_valid = false;
    bool amax_valid = false;
    uint32_t decel_reg = MOTOR_JOG_DECEL_DEFAULT_REG;
    uint32_t creep_velocity;
    double_t fast_usteps_s;
    double_t creep_usteps_s;
    double_t accel_usteps_s2;
    double_t ticks_per_rev;
    double_t circumference_mm;
    double_t brake_usteps;
    double_t brake_mm;
    double_t tape_length_mm;

    if (slowdown_mm == NULL) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }

    *slowdown_mm = MOTOR_JOG_SLOWDOWN_DISTANCE_MM;
    if (fast_velocity == 0U) {
        return (uint32_t)NO_ERROR;
    }

    /* current_mm 是传感器位置，卷筒速度换算必须使用当前尺带长度。 */
    tape_length_mm = ((double_t)DeviceParams_GetCableCoordinateHeight01mm() * 0.1) - (double_t)current_mm;
    if (((isfinite(tape_length_mm) == 0)) || (tape_length_mm < 0.0)) {
        tape_length_mm = (double_t)g_measurement.debug_data.cable_length * 0.1;
    }
    if (tape_length_mm < 0.0) {
        tape_length_mm = 0.0;
    }

    creep_velocity = MotorMotion_CalcVelocityFromSpeedX100(MOTOR_JOG_CREEP_SPEED_X100,
                                                           (float_t)tape_length_mm);
    if (creep_velocity == 0U) {
        return (uint32_t)NO_ERROR;
    }

    dmax_valid = stpr_tryReadInt(&stepper, TMC5130_DMAX, &dmax_reg) &&
                 (dmax_reg > 0) &&
                 ((uint32_t)dmax_reg <= (uint32_t)TMC5130_MAX_ACCELERATION);
    d1_valid = stpr_tryReadInt(&stepper, TMC5130_D1, &d1_reg) &&
               (d1_reg > 0) &&
               ((uint32_t)d1_reg <= (uint32_t)TMC5130_MAX_ACCELERATION);
    amax_valid = stpr_tryReadInt(&stepper, TMC5130_AMAX, &amax_reg) &&
                 (amax_reg > 0) &&
                 ((uint32_t)amax_reg <= (uint32_t)TMC5130_MAX_ACCELERATION);

    if (dmax_valid) {
        decel_reg = (uint32_t)dmax_reg;
    } else if (d1_valid) {
        decel_reg = (uint32_t)d1_reg;
    } else if (amax_valid) {
        decel_reg = (uint32_t)amax_reg;
    } else { /* No action. */ }

    fast_usteps_s = MotorMotion_TmcVelocityToUstepsPerSec(fast_velocity);
    creep_usteps_s = MotorMotion_TmcVelocityToUstepsPerSec(creep_velocity);
    if (fast_usteps_s <= creep_usteps_s) {
        return (uint32_t)NO_ERROR;
    }

    accel_usteps_s2 = MotorMotion_TmcAccelerationToUstepsPerSec2(decel_reg);
    ticks_per_rev = (double_t)MotorPosition_TapeTicksPerRev();
    circumference_mm = MotorPosition_TapeInstantCircumferenceFromLength(tape_length_mm);
    if ((accel_usteps_s2 <= 1e-6) || (ticks_per_rev <= 1e-6) || (circumference_mm <= 1e-6)) {
        return (uint32_t)NO_ERROR;
    }

    brake_usteps = ((fast_usteps_s * fast_usteps_s) -
                    (creep_usteps_s * creep_usteps_s)) / (2.0 * accel_usteps_s2);
    brake_mm = (brake_usteps / ticks_per_rev) * circumference_mm;
    brake_mm = (brake_mm * (double_t)MOTOR_JOG_BRAKE_MARGIN_X100) / 100.0;

    if (brake_mm > (double_t)MOTOR_JOG_BRAKE_MAX_DISTANCE_MM) {
        brake_mm = (double_t)MOTOR_JOG_BRAKE_MAX_DISTANCE_MM;
    }
    if (brake_mm > (double_t)(*slowdown_mm)) {
        *slowdown_mm = (float_t)brake_mm;
    }

    (void)printf("Jog slowdown calc | current=%.3fmm | tape=%.3fmm | fastVMAX=%lu | creepVMAX=%lu | decel=%lu | DMAX=%ld | D1=%ld | AMAX=%ld | slowdown=%.3fmm\r\n",
           current_mm,
           tape_length_mm,
           (uint32_t)fast_velocity,
           (uint32_t)creep_velocity,
           (uint32_t)decel_reg,
           (int32_t)dmax_reg,
           (int32_t)d1_reg,
           (int32_t)amax_reg,
           *slowdown_mm);

    return (uint32_t)NO_ERROR;
}
/**
 * @brief 将 TMC5130 VMAX 寄存器值换算为微步每秒。
 *
 * @param vmax TMC5130 VMAX 寄存器无符号值，按 fCLK/2^24 的速度比例换算。
 * @return 返回 vmax × TMC5130_FCLK_HZ / 2^24 得到的微步速度，单位 微步/s。
 */
static double_t MotorMotion_TmcVelocityToUstepsPerSec(uint32_t vmax)
{
    return ((double_t)vmax * TMC5130_FCLK_HZ) / 16777216.0;
}

/**
 * @brief 将 TMC5130 加速度寄存器值换算为微步每秒平方。
 *
 * @param accel TMC5130 AMAX 或 DMAX 同量纲寄存器值，按 fCLK^2/2^41 的加速度比例换算。
 * @return 返回 accel × TMC5130_FCLK_HZ^2 / 2^41 得到的微步加速度，单位 微步/s2。
 */
static double_t MotorMotion_TmcAccelerationToUstepsPerSec2(uint32_t accel)
{
    return ((double_t)accel * TMC5130_FCLK_HZ * TMC5130_FCLK_HZ) / 2199023255552.0;
}
/**
 * @brief 按给定线速度和当前位置直接计算 TMC5130 VMAX。
 *
 * @param speed_x100 本次调试运动速度，单位 0.01 m/min；0 表示使用当前默认速度。
 * @param current_mm 当前位置，单位 mm。
 * @return 返回按线速度和当前位置卷筒周长换算并钳位后的 TMC5130 VMAX 寄存器值；速度为 0 时返回 0。
 */
static uint32_t MotorMotion_CalcVelocityFromSpeedX100(uint32_t speed_x100,
                                                      float_t current_mm)
{
    const double_t circumference_mm = MotorPosition_TapeInstantCircumferenceFromLength((double_t)current_mm);
    const double_t ticks_per_rev = (double_t)MotorPosition_TapeTicksPerRev();
    double_t usteps_per_s;
    double_t vmax;

    if ((circumference_mm <= 1e-6) || (ticks_per_rev <= 1e-6)) {
        return 0U;
    }

    usteps_per_s = ((double_t)speed_x100 * ticks_per_rev) / (6.0 * circumference_mm);
    vmax = usteps_per_s * 16777216.0 / TMC5130_FCLK_HZ;
    return MotorMotion_ClampVelocityDouble(vmax);
}

/**
 * @brief 按浮点线速度和当前位置计算TMC5130 VMAX。
 *
 * @param speed_m_min 精细线速度，单位 m/min。
 * @param current_mm 当前尺带长度，单位 mm。
 * @return 返回按当前卷筒周长换算并限制后的VMAX；参数无效时返回0。
 */
static uint32_t MotorMotion_CalcVelocityFromSpeedMMin(float_t speed_m_min,
                                                      float_t current_mm)
{
    const double_t circumference_mm = MotorPosition_TapeInstantCircumferenceFromLength((double_t)current_mm);
    const double_t ticks_per_rev = (double_t)MotorPosition_TapeTicksPerRev();
    double_t usteps_per_s;
    double_t vmax;

    if ((speed_m_min <= 0.0f) ||
        (circumference_mm <= 1e-6) ||
        (ticks_per_rev <= 1e-6)) {
        return 0U;
    }

    usteps_per_s = ((double_t)speed_m_min * 1000.0 / 60.0) *
                   ticks_per_rev / circumference_mm;
    vmax = usteps_per_s * 16777216.0 / TMC5130_FCLK_HZ;
    return MotorMotion_ClampVelocityDouble(vmax);
}

/**
 * @brief 将浮点 VMAX 限制到 TMC5130 速度寄存器范围。
 *
 * @param vmax TMC5130 VMAX 寄存器值或待限制的速度原始值。
 * @return 返回完成边界钳位后的数值；输入低于下限时返回下限，高于上限时返回上限，区间内保持原值。
 */
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
/* Debug纯值复用原卷筒和时钟换算，请求零只反算反馈；无I/O、不授运动权。 */
uint32_t MotorCtrl_ProjectInterfaceVelocity(uint32_t requested_speed_x100,
    uint32_t observed_raw_velocity, int32_t cable_length_01mm,
    uint32_t *out_requested_raw, uint32_t *out_observed_speed_x100)
{
    float_t length_mm;
    double_t circumference, ticks, actual_speed;
    uint32_t requested_raw = 0U;
    if (out_requested_raw != NULL) { *out_requested_raw = 0U; }
    if (out_observed_speed_x100 != NULL) { *out_observed_speed_x100 = 0U; }
    if (out_requested_raw == NULL || out_observed_speed_x100 == NULL ||
        cable_length_01mm < 0 || observed_raw_velocity > UINT32_C(0x007FFFFF)) {
        return PARAM_RANGE_ERROR;
    }
    length_mm = (float_t)cable_length_01mm / 10.0f;
    circumference = MotorPosition_TapeInstantCircumferenceFromLength((double_t)length_mm);
    ticks = (double_t)MotorPosition_TapeTicksPerRev();
    if ((isfinite(circumference) == 0) || circumference <= 1e-6 || (isfinite(ticks) == 0) || ticks <= 0.0) {
        return PARAM_CONFIG_MISSING;
    }
    if (requested_speed_x100 != 0U) {
        /* 调用普通路径已有换算和卷筒模型，不复制第二套算法。 */
        requested_raw = MotorMotion_CalcVelocityFromSpeedX100(requested_speed_x100, length_mm);
        if (requested_raw == 0U || requested_raw > UINT32_C(0x007FFFFF)) { return PARAM_RANGE_ERROR; }
    }
    /* 使用同一原始时钟与卷筒模型反算工程速度。 */
    actual_speed = MotorMotion_TmcVelocityToUstepsPerSec(observed_raw_velocity) *
        6.0 * circumference / ticks;
    if ((isfinite(actual_speed) == 0) || actual_speed < 0.0 || actual_speed > (double_t)UINT32_MAX - 0.5) {
        return SYSTEM_CALCULATION_ERROR;
    }
    *out_requested_raw = requested_raw;
    *out_observed_speed_x100 = (uint32_t)llround(actual_speed);
    return NO_ERROR;
}
#endif

static uint32_t MotorMotion_ClampVelocityDouble(double_t vmax)
{
    if (vmax < 1.0) {
        return 1U;
    }
    if (vmax > (double_t)TMC5130_MAX_VELOCITY) {
        return (uint32_t)TMC5130_MAX_VELOCITY;
    }
    return (uint32_t)llround(vmax);
}
/**
 * @brief 按业务方向下发 TMC5130 速度模式点动命令。
 *
 * @param dir 运动方向。必须使用 MOTOR_DIRECTION_UP 或 MOTOR_DIRECTION_DOWN；函数据此换算符号、目标位置、速度模式或到位条件。
 * @return PARAM_RANGE_ERROR 表示参数超出允许范围。
 */
static uint32_t MotorMotion_StartJogVelocity(int_fast32_t dir)
{
    int32_t signed_velocity;

    if ((MotorDriver_IsDirValid(dir) == 0)) {
        return (uint32_t)PARAM_RANGE_ERROR;
    }
    if (velocity == 0U) {
        MotorDriver_UpdateVelocityFromParams();
    }
    if ((velocity == 0U) || (velocity > (uint32_t)INT32_MAX)) {
        return (uint32_t)PARAM_CONFIG_MISSING;
    }

    signed_velocity = (int32_t)velocity;
    if (dir == MOTOR_DIRECTION_UP) {
        signed_velocity = -signed_velocity;
    }

    s_motor_driver.applied_velocity = velocity;
    return stpr_rotate(&stepper, signed_velocity);
}

/**
 * @brief 点动模式异常或到位退出时慢停并恢复进入前速度。
 *
 * @param ret 上一层调用返回的结果码。函数在恢复临时速度、停止点动或保存故障定位后原样传播该运动结果。
 * @param speed_scope 点动进入前保存的速度作用域，用于慢停完成后恢复原速度设置。
 * @param target_mm 目标位置，单位 mm。
 * @param dir 运动方向。必须使用 MOTOR_DIRECTION_UP 或 MOTOR_DIRECTION_DOWN；函数据此换算符号、目标位置、速度模式或到位条件。
 * @return 按“原运动错误、慢停错误、最终位置复核错误、速度恢复错误”的优先级返回首个失败；全部成功时返回 NO_ERROR。
 */
static uint32_t MotorMotion_StopJogAndRestore(uint32_t ret,
                                              const MotorMotionSpeedScope *speed_scope,
                                              float_t target_mm,
                                              int_fast32_t dir,
                                              uint32_t sequence_before_check)
{
    uint32_t stop_ret;
    uint32_t restore_ret;
    uint32_t verify_ret = (uint32_t)NO_ERROR;
    float_t final_mm = 0.0f;
    TMC5130DiagnosticSnapshot original_snapshot = {0};
    TMC5130DiagnosticSnapshot before_cleanup = {0};

    /* 只有上方已核实的真实检查点传入前序号；未命中时不把最近同码事件冒充首因。 */
    if (ret != (uint32_t)NO_ERROR) {
        (void)TMC5130_GetNewDiagnosticSnapshot(ret, sequence_before_check, &original_snapshot);
    }
    TMC5130_GetDiagnosticSnapshot(&before_cleanup);

    stop_ret = MotorCtrl_SlowStop();
    /* 运动成功而原慢停首次失败时，先保留该返回对应事件，再执行速度恢复。 */
    if ((ret == (uint32_t)NO_ERROR) && (stop_ret != (uint32_t)NO_ERROR)) {
        (void)TMC5130_GetNewDiagnosticSnapshot(stop_ret, before_cleanup.sequence, &original_snapshot);
    }
    /* 只有运动过程和慢停都成功，才读取最终位置进行到位复核；已有错误时不得用后续读位置结果覆盖根因。 */
    if ((ret == (uint32_t)NO_ERROR) && (stop_ret == (uint32_t)NO_ERROR)) {
        TMC5130_GetDiagnosticSnapshot(&before_cleanup);
        verify_ret = MotorMotion_RefreshActivePositionMm(&final_mm);
        if (verify_ret != (uint32_t)NO_ERROR) {
            (void)TMC5130_GetNewDiagnosticSnapshot(verify_ret, before_cleanup.sequence, &original_snapshot);
        }
        /* 最终位置快照无效或与目标偏差超过容差时，把本次 Jog 判为到位偏差而不是成功。 */
        if (((
                (verify_ret == (uint32_t)NO_ERROR)) ? ((((
                (((
                     (!MotorMotion_IsPositionSnapshotValid(final_mm))) ? 1 : ((
                     (fabsf(final_mm - target_mm) > MOTOR_JOG_FINAL_ERROR_LIMIT_MM)) ? 1 : 0)))) != 0)) ? 1 : 0) : 0)) {
            (void)printf("电机到位复核异常：原因=%s，目标=%.3fmm，最终读回值=%.3fmm，绝对偏差=%.3fmm，允许偏差=%.3fmm\r\n",
                   MotorMotion_IsPositionSnapshotValid(final_mm) ? "最终位置偏差超限" : "最终读回值无效",
                   target_mm,
                   final_mm,
                   fabsf(final_mm - target_mm),
                   MOTOR_JOG_FINAL_ERROR_LIMIT_MM);
            verify_ret = (uint32_t)POSITION_ARRIVAL_DEVIATION;
        }
    }

    TMC5130_GetDiagnosticSnapshot(&before_cleanup);
    restore_ret = MotorMotion_EndSpeedScope(speed_scope);
    if ((ret == (uint32_t)NO_ERROR) && (stop_ret == (uint32_t)NO_ERROR) && (verify_ret == (uint32_t)NO_ERROR) && (restore_ret != (uint32_t)NO_ERROR)) {
        (void)TMC5130_GetNewDiagnosticSnapshot(restore_ret, before_cleanup.sequence, &original_snapshot);
    }
    /* 原停止和速度恢复均完成后，最终字段使用已保存首故障；不追加停机。 */
    if (original_snapshot.sequence != 0U) {
        const uint32_t original_ret = (ret != (uint32_t)NO_ERROR) ? ret :
            ((stop_ret != (uint32_t)NO_ERROR) ? stop_ret : ((verify_ret != (uint32_t)NO_ERROR) ? verify_ret : restore_ret));
        FaultManager_ReportErrorExitWithTmcSnapshot(original_ret,
            GetShortFilename(__FILE__), __LINE__, __func__, &original_snapshot);
    }
    /* 异常分析打印：原慢停、复核及速度恢复之后；不更改首个返回优先级。 */
    if ((ret != (uint32_t)NO_ERROR) || (stop_ret != (uint32_t)NO_ERROR) || (verify_ret != (uint32_t)NO_ERROR) || (restore_ret != (uint32_t)NO_ERROR)) {
        /* 异常分析打印：原保护及收尾后只在线程输出，不改变原返回。 */
        const uint32_t context_ipsr = __get_IPSR();
        const uint32_t context_primask = __get_PRIMASK();
        const uint32_t context_basepri = __get_BASEPRI();
        const uint32_t context_faultmask = __get_FAULTMASK();
        if ((context_ipsr | context_primask | context_basepri | context_faultmask) == 0U) {
            const int32_t cached_sensor_position =
                g_measurement.debug_data.sensor_position;
            const uint32_t cached_error_code =
                (uint32_t)g_measurement.device_status.error_code;
            (void)printf("电机点动退出分析：运动返回=0x%08lX，慢停返回=0x%08lX，到位复核=%s，复核返回(仅已执行有效)=0x%08lX，速度恢复返回=0x%08lX，当前缓存位置=%.3fmm，目标=%.3fmm，方向=%d，越界容许=%.3fmm，故障码=0x%08lX\r\n",
                (uint32_t)ret, (uint32_t)stop_ret,
                ((ret == (uint32_t)NO_ERROR) && (stop_ret == (uint32_t)NO_ERROR)) ? "已执行" : "未执行复核",
                (uint32_t)verify_ret, (uint32_t)restore_ret,
                (double_t)cached_sensor_position / 10.0, (double_t)target_mm, dir,
                (double_t)MOTOR_JOG_OVERSHOOT_LIMIT_MM, cached_error_code);
        }
        /* 异常分析打印结束。 */
    }
    /* 异常分析打印结束。 */

    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }
    if (stop_ret != (uint32_t)NO_ERROR) {
        return stop_ret;
    }
    if (verify_ret != (uint32_t)NO_ERROR) {
        return verify_ret;
    }
    return restore_ret;
}
/**
 * @brief 等待电机停止，并允许命令切换打断。
 *
 * 等待过程中会轮询运动状态、刷新位置和检查命令切换。
 * @param poll_ms 轮询周期，单位 ms。
 * @return NO_ERROR、COMMAND_SWITCH_ABORT 或驱动错误码。
 */
static uint32_t MotorMotion_WaitStopAbortable(uint32_t poll_ms)
{
    uint32_t ret;
    uint32_t last_vel_refresh_tick = HAL_GetTick();
    bool is_moving = true;

    while (1) {
        ret = MotorCtrl_IsDriverMoving(&stepper, &is_moving);
        if (ret != (uint32_t)NO_ERROR) {
            return ret;
        }
        if (!is_moving) {
            break;
        }
        ret = MotorMotion_CheckAbortRefreshAndHealth(&stepper, &last_vel_refresh_tick);
        if (ret != (uint32_t)NO_ERROR) {
            return ret;
        }
        HAL_Delay(poll_ms);
    }
    return MotorMotion_CheckStoppedAndRefresh(&stepper);
}

/**
 * @brief 等待电机停止并校验目标位置。
 *
 * 等待过程中持续检查到位、命令切换、驱动异常和位置刷新。
 * @param tmc5130 TMC5130 设备对象。该实例用于轮询实际速度、位置和斜坡状态，直至停止、到位、超时或出现驱动错误。
 * @param target_mm 目标位置，单位 mm。
 * @param eps_mm 到位公差，单位 mm。
 * @param dir 运动方向。必须使用 MOTOR_DIRECTION_UP 或 MOTOR_DIRECTION_DOWN；函数据此换算符号、目标位置、速度模式或到位条件。
 * @param max_wait_ms 本次目标运动的最大等待时间，单位 ms；由计划距离和生效线速度在启动前计算。
 * @return 成功返回 NO_ERROR，否则返回超时、打断或驱动错误码。
 */
static uint32_t MotorMotion_WaitUntilStopWithTarget(const TMC5130TypeDef *tmc5130,
                                                float_t target_mm,
                                                float_t eps_mm,
                                                int_fast32_t dir,
                                                uint32_t max_wait_ms,
                                                const MotorMoveDeadline *deadline)
{
    uint32_t ret = (uint32_t)NO_ERROR;
    uint32_t startTick = HAL_GetTick();
    uint32_t last_vel_refresh_tick = startTick;
    uint32_t elapsed_ms;
    char detail[128];
    const uint32_t command_display_state = MotorMotion_DisplayStateFromDirection(dir);
    bool is_moving = true;
    TMC5130DiagnosticSnapshot before_check = {0};

    while (1) {
        ret = MotorCtrl_IsDriverMoving(tmc5130, &is_moving);
        if (ret != (uint32_t)NO_ERROR) {
            return ret;
        }
        if (!is_moving) {
            break;
        }

        MotorMotion_SetActiveState(command_display_state, true);
        CHECK_COMMAND_SWITCH_AND_STOP(COMMAND_SWITCH_ABORT);
        ret = MotorMotion_CheckDeadline(deadline);
        if (ret != (uint32_t)NO_ERROR) {
            return ret;
        }
        MotorDriver_RefreshVelocityDuringRun(tmc5130, &last_vel_refresh_tick);
        /* 每轮等待都刷新位置并检查驱动健康，覆盖运行中 24V 断电。 */
        TMC5130_GetDiagnosticSnapshot(&before_check);
        ret = MotorDriver_SyncPositionOrCheckHealth(tmc5130);
        if (ret != (uint32_t)NO_ERROR) {
            TMC5130DiagnosticSnapshot original_snapshot = {0};
            (void)TMC5130_GetNewDiagnosticSnapshot(ret, before_check.sequence, &original_snapshot);
            return FaultManager_HandleCheckErrorWithTmcSnapshot(ret,
                GetShortFilename(__FILE__), __LINE__, __func__,
                (original_snapshot.sequence != 0U) ? &original_snapshot : NULL);
        }
        CHECK_RUNTIME_STATE();

        /* 1) 当前位置（mm） */
        float_t cur_mm = (float_t)g_measurement.debug_data.sensor_position / 10.0f;

        /* 到位或越过目标都立即停机，停止收尾统一放在 helper 内。 */
        if (MotorMotion_ShouldStopAtTarget(cur_mm, target_mm, eps_mm, dir)) {
            return MotorMotion_StopAtTargetAndWait(tmc5130);
        }

        /* 4) 碰撞/极限检测 */
        WeightCollisionSnapshot collision_snapshot = { 0 };
        ret = Weight_CheckCollisionWithSnapshot(&collision_snapshot);
        if (ret != (uint32_t)NO_ERROR) {
            /* 与原CHECK_ERROR失败分支同一处理入口；先原停机，再输出检测时现场。 */
            const uint32_t exit_ret = FaultManager_HandleCheckError(ret, GetShortFilename(__FILE__), __LINE__, __func__);
            if (ret == (uint32_t)WEIGHT_COLLISION_DETECTED) {
                Weight_PrintCollisionSnapshot(&collision_snapshot);
            }
            return exit_ret;
        }
        CHECK_RUNTIME_STATE();

        /* 5) 驱动健康检测：统一检查 GSTAT/DRV_STATUS、配置和功率级状态。 */
        TMC5130_GetDiagnosticSnapshot(&before_check);
        ret = MotorDriver_CheckHealth(MOTOR_DRIVER_HEALTH_RUNNING);
        if (ret != (uint32_t)NO_ERROR) {
            TMC5130DiagnosticSnapshot original_snapshot = {0};
            (void)TMC5130_GetNewDiagnosticSnapshot(ret, before_check.sequence, &original_snapshot);
            return FaultManager_HandleCheckErrorWithTmcSnapshot(ret,
                GetShortFilename(__FILE__), __LINE__, __func__,
                (original_snapshot.sequence != 0U) ? &original_snapshot : NULL);
        }
        CHECK_RUNTIME_STATE();

        /* 6) 超时保护 */
        elapsed_ms = HAL_GetTick() - startTick;
        if (elapsed_ms > max_wait_ms) {
            (void)snprintf(detail, sizeof(detail),
                     "当前位置=%.2f,目标位置：%.2f,已运行：%lums,允许：%lums",
                     (double_t)cur_mm,
                     (double_t)target_mm,
                     (uint32_t)elapsed_ms,
                     (uint32_t)max_wait_ms);
            ErrorLog_WarnDetail(ERROR_LOG_MODULE_MOTOR,
                                ERROR_LOG_OP_WAIT_STOP,
                                ErrorLog_GetReasonByCode((uint32_t)MOTOR_RUN_TIMEOUT),
                                ERROR_LOG_ACTION_STOP_MOTOR,
                                detail);
            (void)printf("TMC5130等待停止超时 | 当前位置=%.2fmm | 目标位置：%.2fmm | 已运行：%lums | 允许：%lums\r\n",
                   (double_t)cur_mm,
                   (double_t)target_mm,
                   (uint32_t)elapsed_ms,
                   (uint32_t)max_wait_ms);
            /* 固定故障码非零，直接执行原返回出口。 */ return (uint32_t)FaultManager_HandleReturnError((uint32_t)MOTOR_RUN_TIMEOUT, GetShortFilename(__FILE__), (uint32_t)__LINE__, __func__);
        }

        HAL_Delay(50);
    }

    ret = MotorMotion_CheckStoppedAndRefresh(tmc5130);
    CHECK_ERROR(ret);
    return (uint32_t)NO_ERROR;
}

/**
 * @brief 停止命令下发后等待驱动真正进入停止状态。
 *
 * 用于急停和慢停后的状态收尾，避免刚下发停止就显示静止。
 * @param timeout_ms 最大等待时间，单位 ms。
 * @return 成功返回 NO_ERROR，否则返回超时或通信错误码。
 */
static uint32_t MotorMotion_WaitStoppedAfterStopCommand(uint32_t timeout_ms)
{
    uint32_t ret;
    uint32_t start_tick = HAL_GetTick();
    bool is_moving = true;
    char detail[80];
    uint32_t effective_timeout_ms = timeout_ms;
    /* 调用方传入 0 表示使用统一停止等待门限，避免 0 ms 被误解释为立即超时。 */
    if (effective_timeout_ms == 0U) {
        effective_timeout_ms = MOTOR_STOP_WAIT_TIMEOUT_MS;
    }

    while (1) {
        ret = MotorDriver_ReadStoppingState(&stepper, &is_moving);
        if (ret != (uint32_t)NO_ERROR) {
            (void)snprintf(detail, sizeof(detail), "moving state error=0x%08lX", (uint32_t)ret);
            ErrorLog_WarnDetail(ERROR_LOG_MODULE_MOTOR,
                                ERROR_LOG_OP_WAIT_STOP,
                                ERROR_LOG_REASON_COMM_FAIL,
                                ERROR_LOG_ACTION_STOP_MOTOR,
                                detail);
            return ret;
        }

        if (!is_moving) {
            return MotorMotion_CheckStoppedAndRefresh(&stepper);
        }

        /* 停止状态轮询超过调用方门限时记录超时详情并返回，不能把尚在运动的电机标记为停稳。 */
        if ((HAL_GetTick() - start_tick) > effective_timeout_ms) {
            (void)snprintf(detail, sizeof(detail),
                     "timeout=%lums",
                     (uint32_t)effective_timeout_ms);
            ErrorLog_WarnDetail(ERROR_LOG_MODULE_MOTOR,
                                ERROR_LOG_OP_WAIT_STOP,
                                ErrorLog_GetReasonByCode((uint32_t)MOTOR_STOP_WAIT_TIMEOUT),
                                ERROR_LOG_ACTION_STOP_MOTOR,
                                detail);
            (void)printf("motor stop wait timeout | timeout=%lums\r\n", (uint32_t)effective_timeout_ms);
            return (uint32_t)MOTOR_STOP_WAIT_TIMEOUT;
        }

        HAL_Delay(10U);
    }
}

/*
 * 函数用途：仅复用底层停止原语提交一次停止，不执行普通停稳/保存收尾。
 * 调用场景：已持有实际活动和硬件资格的线程端口；独立Debug的已接受交接故障可仅补发停止，不授运动资格。
 * 关键约束：原 SPI 有限访问仍在原语内部，不切换ENN、不等待或自动重试，返回成功不代表物理速度已为零。
 */
uint32_t MotorCtrl_RequestStopNoWait(void)
{
    if ((__get_IPSR() != 0U) || (__get_PRIMASK() != 0U) ||
        (__get_BASEPRI() != 0U) || (__get_FAULTMASK() != 0U)) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    if ((!MotorCtrl_IsDriverInitValid()) || (stepper.spi == NULL) ||
        (stepper.cs_port == NULL)) {
        return (uint32_t)MOTOR_DRIVER_NOT_INITIALIZED;
    }
    return stpr_stop(&stepper);
}

/*
 * 函数用途：用一轮实际寄存器读取形成带真实读前/读后时间的原始运动观察。
 * 调用场景：同一受控线程与动作端口；不调用普通 5ms 确认或 15s 等待函数。
 * 关键约束：四个寄存器是顺序观察，不宣称同一硬件瞬间或已完成停止。
 */
uint32_t MotorCtrl_ReadMotionObservation(
    MotorCtrlObservationClockFn read_observation_clock, void *clock_context,
    MotorCtrlMotionObservation *observation)
{
    MotorCtrlMotionObservation value = {0};
    int32_t rampstat = 0;
    int32_t vactual = 0;
    int32_t gstat = 0;
    int32_t drv_status = 0;
    uint32_t velocity24;

    if (observation == NULL) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    *observation = value;
    if ((read_observation_clock == NULL) || (__get_IPSR() != 0U) || (__get_PRIMASK() != 0U) ||
        (__get_BASEPRI() != 0U) || (__get_FAULTMASK() != 0U)) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    if ((!MotorCtrl_IsDriverInitValid()) || (stepper.spi == NULL) ||
        (stepper.cs_port == NULL)) {
        return (uint32_t)MOTOR_DRIVER_NOT_INITIALIZED;
    }
    if (read_observation_clock(clock_context, &value.read_started_at_ms) == 0U) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    /*
     * 原始读取每项只调用一次已有两帧流水线读，不改驱动诊断和访问错误。
     * tryRead 的失败合同为通信失败；不把部分读数发布成有效观察。
     */
    if (((((
            ((
                (!stpr_tryReadInt(&stepper, TMC5130_RAMPSTAT, &rampstat))) ? 1 : ((
                (!stpr_tryReadInt(&stepper, TMC5130_VACTUAL, &vactual))) ? 1 : 0))) != 0)) ? 1 : ((((
            ((
                (!stpr_tryReadInt(&stepper, TMC5130_GSTAT, &gstat))) ? 1 : ((
                (!stpr_tryReadInt(&stepper, TMC5130_DRVSTATUS, &drv_status))) ? 1 : 0))) != 0)) ? 1 : 0))) {
        return (uint32_t)MOTOR_TMC_COMM_ERROR;
    }
    if ((read_observation_clock(clock_context, &value.read_completed_at_ms) == 0U) ||
        (value.read_completed_at_ms < value.read_started_at_ms)) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    if (!MotorCtrl_IsDriverInitValid()) {
        return (uint32_t)MOTOR_DRIVER_NOT_INITIALIZED;
    }
    value.vactual_raw = (uint32_t)vactual;
    velocity24 = value.vactual_raw & 0x00FFFFFFUL;
    value.raw_velocity = ((velocity24 & 0x00800000UL) != 0U) ?
                         ((int32_t)velocity24 - 16777216) : (int32_t)velocity24;
    value.rampstat_raw = (uint32_t)rampstat;
    value.gstat_raw = (uint32_t)gstat;
    value.drv_status_raw = (uint32_t)drv_status;
    value.vzero = (((value.rampstat_raw & TMC5130_RS_VZERO) != 0U) ? 1U : 0U);
    *observation = value;
    return (uint32_t)NO_ERROR;
}

/*
 * 函数用途：为受控端口提交一次显式原始速度，复用已有有限 SPI 写原语。
 * 调用场景：工程应用已经复核真实活动、机械合同及硬件资格后。
 * 关键约束：不走普通命令切换/自动初始化，不持久化或改写请求速度缓存。
 */
uint32_t MotorCtrl_SubmitRawVelocity(int32_t signed_raw_velocity)
{
    if ((__get_IPSR() != 0U) || (__get_PRIMASK() != 0U) ||
        (__get_BASEPRI() != 0U) || (__get_FAULTMASK() != 0U)) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    if ((!MotorCtrl_IsDriverInitValid()) || (stepper.spi == NULL) ||
        (stepper.cs_port == NULL)) {
        return (uint32_t)MOTOR_DRIVER_NOT_INITIALIZED;
    }
    /* 非零有符号 24 位速度；停止必须使用独立原停止命令。 */
    if ((signed_raw_velocity == 0) || (signed_raw_velocity < -8388607) ||
        (signed_raw_velocity > 8388607)) {
        return (uint32_t)PARAM_RANGE_ERROR;
    }
    return stpr_rotate(&stepper, signed_raw_velocity);
}
