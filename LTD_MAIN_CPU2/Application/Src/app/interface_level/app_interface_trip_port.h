/* 命令17故障动作聚合；完成仅来自真实停机、停流和输出反馈。 */
#ifndef APP_INTERFACE_TRIP_PORT_H_
#define APP_INTERFACE_TRIP_PORT_H_
#include "app_interface_engineering.h"
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
#include "app_interface_motion_port.h"
#include "app_interface_sensor_port.h"
#include "app_interface_input_port.h"
#include "app_interface_output_port.h"
#ifdef __cplusplus
extern "C" {
#endif

typedef struct {
    AppInterfaceMotionPortContext *motion_port;
    AppInterfaceSensorPortContext *sensor_port;
    AppInterfaceInputPort *input_port;
    void *output_context;
    AppInterfaceEngineeringPortResult (*CheckActivity)(
        void *, const AppInterfaceEngineeringActivity *);
    void *activity_context;
    AppInterfaceEngineeringClockFn clock_fn;
    void *clock_context;
} AppInterfaceTripPortConfig;

typedef enum {
    APP_INTERFACE_TRIP_STAGE_NONE = 0,
    APP_INTERFACE_TRIP_STAGE_ACTIVITY,
    APP_INTERFACE_TRIP_STAGE_WINDOW,
    APP_INTERFACE_TRIP_STAGE_INVALIDATE,
    APP_INTERFACE_TRIP_STAGE_MOTOR_SUBMIT,
    APP_INTERFACE_TRIP_STAGE_MOTOR_OBSERVE,
    APP_INTERFACE_TRIP_STAGE_SENSOR_STOP,
    APP_INTERFACE_TRIP_STAGE_OUTPUT
} AppInterfaceTripStage;

typedef struct {
    AppInterfaceTripPortConfig config;
    AppInterfaceEngineeringActivity activity;
    SafetyRuntimeAction action;
    MotorCtrlMotionObservation last_motion;
    AppInterfaceOutputCompletion outputs;
    AppInterfaceOutputIoResult invalidate_output_io;
    AppInterfaceEngineeringPortResult invalidate_input_result;
    AppInterfaceEngineeringPortResult output_begin_result;
    AppInterfaceEngineeringPortResult first_error;
    AppInterfaceTripStage first_error_stage;
    uint32_t first_motor_error;
    uint32_t last_motor_error;
    SensorSafeResult first_sensor_error;
    SensorSafeResult last_sensor_result;
    uint64_t issued_at_ms;
    uint64_t deadline_ms;
    uint64_t last_now_ms;
    uint64_t stop_applied_at_ms;
    uint64_t first_stop_observed_at_ms;
    uint64_t previous_observation_completed_at_ms;
    uint8_t initialized;
    uint8_t action_present;
    uint8_t motor_attempted;
    uint8_t motor_submitted;
    uint8_t first_stop_observed;
    uint8_t sensor_attempted;
    uint8_t sensor_failed;
    uint8_t output_attempted;
    uint8_t completed;
} AppInterfaceTripPortContext;

/* 只绑定RAM；input允许尚未建立首个会话，未接owner义务不算成功。 */
AppInterfaceEngineeringPortResult AppInterfaceTripPort_Prepare(
    AppInterfaceTripPortContext *, const AppInterfaceTripPortConfig *);
/* OK表示聚合动作已登记；不表示任一物理动作完成。每个原核窗口最多提交一次。 */
AppInterfaceEngineeringPortResult AppInterfaceTripPort_Begin(
    void *, const AppInterfaceEngineeringActivity *, const SafetyRuntimeAction *,
    const SafetyRuntimeTickObservation *);
AppInterfaceEngineeringPortResult AppInterfaceTripPort_PollAction(
    void *, const AppInterfaceEngineeringActivity *, const SafetyRuntimeAction *,
    uint64_t, SafetyRuntimeEvent *);
#ifdef __cplusplus
}
#endif
#endif
#endif
