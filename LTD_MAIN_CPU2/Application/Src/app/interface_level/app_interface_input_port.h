/* 命令17独立工程的真实组合输入；不授票，不放开SensorSafe生产准入。 */
#ifndef APP_INTERFACE_INPUT_PORT_H_
#define APP_INTERFACE_INPUT_PORT_H_

#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))

#include "app_interface_engineering.h"
#include "app_interface_sensor.h"
#include "Encoder/encoder.h"
#include "MotorControl/motor_ctrl.h"
#include "Safety/Public/safety_position_coordinate.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 来自当前已建立会话的身份，不得由普通DM4数据或命令参数代填。 */
typedef struct {
    uint64_t device_id;
    uint64_t session_id;
    SensorSafeProfileKey profile_key;
    uint32_t profile_config_crc32;
    uint32_t safety_param_crc32;
    uint8_t source_address;
} AppInterfaceInputIdentity;

/* 每一项须来自已批准的实际驱动/机械合同；零掩码也须明确批准。 */
typedef struct {
    uint32_t gstat_reject_mask;
    uint32_t drv_status_reject_mask;
    uint32_t rampstat_reject_mask;
    int32_t up_raw_velocity_sign;
    uint32_t minimum_moving_raw_velocity;
    uint32_t maximum_raw_velocity;
    uint32_t maximum_speed_x100;
    uint8_t diagnostic_masks_approved;
    uint8_t direction_and_speed_approved;
} AppInterfaceInputMotionPolicy;

/* Level/Water质量值来自显式投运配置；代次仅绑定数值，不授Profile准入或权威。零代次/零阈值表示缺项，不能当默认可接受零。 */
typedef struct {
    uint32_t contract_generation;
    uint16_t reject_diag_mask;
    uint8_t minimum_signal_quality;
} AppInterfaceInputQualityContract;

typedef struct {
    AppInterfaceEngineeringClockFn clock_fn;
    void *clock_context;
    /* 一次核当前测量资格并读取同活动身份；失权不允许只返回缓存身份。 */
    AppInterfaceEngineeringPortResult (*ReadIdentity)(
        void *context, const AppInterfaceEngineeringActivity *activity,
        AppInterfaceInputIdentity *out_identity);
    void *identity_context;
    AppInterfaceEngineeringActivity activity;
    AppInterfaceInputIdentity identity;
    SafetyPositionCoordinateConversion position_conversion;
    uint32_t maximum_frequency_age_ms;
    uint32_t maximum_position_age_ms;
    uint32_t maximum_motion_age_ms;
    uint32_t maximum_capture_skew_ms;
    AppInterfaceInputMotionPolicy motion_policy;
    AppInterfaceEngineeringPortResult (*CheckSignalQuality)(
        void *context, const SensorSafeDm4Payload *payload,
        const SensorSafeSnapshot *metadata);
    void *quality_context;
    AppInterfaceInputQualityContract quality_contract;
    /* 运动端口统一核24位速度、VZERO、诊断掩码、限值和方向换算，不能用目标冒充实际。 */
    AppInterfaceEngineeringPortResult (*CheckMotion)(
        void *context, const AppInterfaceEngineeringActivity *activity,
        const MotorCtrlMotionObservation *observation,
        const AppInterfaceInputMotionPolicy *policy,
        SafetyFixedFrequencyDirection *out_direction,
        uint32_t *out_speed_x100);
    void *motion_context;
    /* 仅撤销同一会话原owner的RAM样本发布；失权后也不得借此访问硬件。 */
    AppInterfaceEngineeringPortResult (*InvalidateSample)(
        void *context, const AppInterfaceEngineeringActivity *activity,
        const AppInterfaceInputIdentity *identity);
    void *invalidation_context;
} AppInterfaceInputPortConfig;

/* 平台显式绑定同一Service及真实位置/运动；首读已通过DM4字段校验，末读只观察发布快照。 */
typedef struct {
    SensorSafeResult (*ReadSensor)(void *context,
        SensorSafeDm4Payload *payload, SensorSafeSnapshot *metadata);
    SensorSafeResult (*ObserveSensor)(void *context, SensorSafeSnapshot *metadata);
    uint8_t (*ReadPosition)(void *context, EncoderPositionSample *sample);
    uint32_t (*ReadMotion)(void *context, AppInterfaceEngineeringClockFn clock_fn,
        void *clock_context, MotorCtrlMotionObservation *observation);
    void *context;
} AppInterfaceInputReaders;

/* 原输入owner保存的最近验收组合输入；只作来源证据，不代表结果有效、硬件许可或新样本。 */
typedef struct {
    SafetyRuntimeSample sample;
    AppInterfaceInputIdentity identity;
    SensorSafeSnapshot sensor;
    EncoderPositionSample position;
    MotorCtrlMotionObservation motion;
    uint64_t observed_at_ms;
    uint64_t valid_until_ms;
    uint8_t valid;
} AppInterfaceInputAcceptedSource;

typedef struct {
    AppInterfaceInputPortConfig config;
    AppInterfaceInputReaders readers;
    AppInterfaceInputAcceptedSource accepted;
    uint8_t initialized;
    uint8_t activity_bound;
    uint8_t invalidated;
} AppInterfaceInputPort;

/* START前绑定已授活动；进入阶段可在尚无传感器会话时撤销空RAM发布。 */
AppInterfaceEngineeringPortResult AppInterfaceInputPort_BindActivity(
    AppInterfaceInputPort *context, const AppInterfaceEngineeringActivity *activity);

/* 仅绑定真实合同及回调，不读取硬件，不补默认身份、机械值或信号质量。 */
uint8_t AppInterfaceInputPort_Init(AppInterfaceInputPort *context,
    const AppInterfaceInputPortConfig *config,
    const AppInterfaceInputReaders *readers);

/*
 * 与Read同线程串行调用；立即禁止本口再发布样本，再请求真实owner撤销。
 * 缺owner返回NOT_READY；本口锁止仍生效，只有新会话Init才能重新读取。
 * 已按值交给调度器的样本须由调用方同步清空，不能把局部锁止当成owner成功。
 */
AppInterfaceEngineeringPortResult AppInterfaceInputPort_Invalidate(
    void *context, const AppInterfaceEngineeringActivity *activity);

/* 成功年龄以out_observed_at_ms的真实完成时钟为锚；失败全部输出清零。 */
AppInterfaceEngineeringPortResult AppInterfaceInputPort_ReadObserved(
    void *context, const AppInterfaceEngineeringActivity *activity,
    uint64_t call_now_ms, SafetyRuntimeSample *out_sample,
    uint64_t *out_observed_at_ms);

#ifdef __cplusplus
}
#endif

#endif
#endif
