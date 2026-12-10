/* 工程运动端口：只消费真实活动资格和显式机械合同，不签发任何安全权限。 */
#ifndef APP_INTERFACE_MOTION_PORT_H_
#define APP_INTERFACE_MOTION_PORT_H_

#include "app_interface_engineering.h"

#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))

#include "motor_ctrl.h"
#include "app_interface_input_port.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef AppInterfaceEngineeringPortResult (*AppInterfaceMotionActivityCheckFn)(
    void *context, const AppInterfaceEngineeringActivity *activity);

typedef enum {
    APP_INTERFACE_MOTION_ROUNDING_UNSPECIFIED = 0,
    APP_INTERFACE_MOTION_ROUNDING_EXACT,
    APP_INTERFACE_MOTION_ROUNDING_FLOOR,
    APP_INTERFACE_MOTION_ROUNDING_NEAREST
} AppInterfaceMotionRounding;

typedef enum {
    APP_INTERFACE_MOTION_MODEL_FIXED_RATIO = 0,
    APP_INTERFACE_MOTION_MODEL_NATIVE_TAPE = 1
} AppInterfaceMotionModel;

/*
 * 极性、限值、诊断和时限仍须显式合同，不从业务参数推定批准。
 * FIXED_RATIO保留显式比例；NATIVE_TAPE直接复用原卷筒模型和速度换算，
 * 随真实编码器位置计算，raw_per_speed_num/den均为0；使用原最近值舍入。
 */
typedef struct {
    AppInterfaceMotionModel velocity_model;
    uint32_t raw_per_speed_num;
    uint32_t raw_per_speed_den;
    SafetyFixedFrequencyDirection raw_positive_direction;
    AppInterfaceMotionRounding rounding;
    uint32_t min_speed_x100;
    uint32_t max_speed_x100;
    uint32_t stop_confirm_interval_ms;
    uint32_t max_observation_span_ms;
    uint32_t gstat_reject_mask;
    uint32_t drv_status_reject_mask;
} AppInterfaceMotionContract;

/* 由应用组合 provider 保存；这些记录不构成活动资格或完成权限。 */
typedef struct {
    AppInterfaceMotionActivityCheckFn check_activity;
    void *activity_context;
    AppInterfaceEngineeringClockFn clock;
    void *clock_context;
    AppInterfaceMotionContract contract;
    AppInterfaceInputMotionPolicy input_policy;
    SafetyPositionCoordinateConversion position_conversion;
    EncoderPositionSample model_position;
    uint64_t requested_position_at_ms;
    uint32_t requested_position_sequence;
    uint64_t model_motion_started_ms;
    uint64_t model_motion_completed_ms;
    uint8_t model_position_valid;
    AppInterfaceEngineeringActivity activity;
    SafetyRuntimeAction action;
    MotorCtrlMotionObservation last_observation;
    uint64_t issued_at_ms;
    uint64_t deadline_ms;
    uint64_t submission_started_at_ms;
    uint64_t applied_at_ms;
    uint64_t last_clock_ms;
    uint64_t first_stop_observed_at_ms;
    uint64_t previous_observation_completed_at_ms;
    int32_t requested_raw_velocity;
    uint32_t first_error;
    uint32_t last_error;
    uint8_t initialized;
    uint8_t input_bound;
    uint8_t attempted;
    uint8_t submission_attempted;
    uint8_t submitted;
    uint8_t completed;
    uint8_t failed;
    uint8_t first_stop_observed;
} AppInterfaceMotionPortContext;

/* 只绑定显式合同和真实权威入口；缺少任一依赖即 NOT_READY，零硬件副作用。 */
AppInterfaceEngineeringPortResult AppInterfaceMotionPort_Prepare(
    AppInterfaceMotionPortContext *context,
    AppInterfaceMotionActivityCheckFn check_activity, void *activity_context,
    AppInterfaceEngineeringClockFn clock, void *clock_context,
    const AppInterfaceMotionContract *contract);

/*
 * 函数用途：将原运动端口绑定到同一输入机械合同，空回调才使用默认真实换算。
 * 调用场景：平台组合初始化；已有板级反馈回调也须绑定下发所需策略和坐标。
 * 关键约束：保留已有回调/上下文，不批准策略、不生成票据、不读写硬件；合同须完整匹配。
 */
AppInterfaceEngineeringPortResult AppInterfaceMotionPort_BindInput(
    AppInterfaceMotionPortContext *context, AppInterfaceInputPortConfig *input);

/* 同一端口采集真实观察；原生模式SPI前取得编码器基准，并保留匹配时间戳供反算。 */
uint32_t AppInterfaceMotionPort_ReadObservation(AppInterfaceMotionPortContext *context,
    const AppInterfaceEngineeringActivity *activity, AppInterfaceEngineeringClockFn clock_fn,
    void *clock_context, MotorCtrlMotionObservation *observation);

/* Begin 只提交一次；相同票据/编号重入不重发，不把返回 OK 当作物理完成。 */
AppInterfaceEngineeringPortResult AppInterfaceMotionPort_Begin(
    void *context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action,
    const SafetyRuntimeTickObservation *observation);

/* Poll 只用当前动作之后的实际寄存器事实形成原核完成事件。 */
AppInterfaceEngineeringPortResult AppInterfaceMotionPort_PollAction(
    void *context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, uint64_t now_ms,
    SafetyRuntimeEvent *out_event);

#ifdef __cplusplus
}
#endif

#endif
#endif /* APP_INTERFACE_MOTION_PORT_H_头文件保护结束。 */
