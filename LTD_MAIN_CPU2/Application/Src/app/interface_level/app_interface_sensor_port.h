/*
 * 模块职责：将真实 SensorSafe HELLO、START、STOP 和静默事实接到工程动作。
 * 身份边界：只消费既有持久身份模块的 nonce，不生成默认端点或会话。
 */
#ifndef APP_INTERFACE_SENSOR_PORT_H_
#define APP_INTERFACE_SENSOR_PORT_H_

#include "app_interface_engineering.h"

#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
#include "Protocols/SensorSafe/Runtime/sensor_safe_service.h"
#include "Protocols/SensorSafe/Identity/sensor_safe_identity.h"
#include "Protocols/SensorSafe/Core/sensor_safe_frame.h"
#include "Protocols/SensorSafe/Profiles/sensor_safe_profile_dm4.h"
#include "Protocols/SensorSafe/Platform/sensor_safe_uart6.h"

typedef struct {
    uint32_t control_timeout_ms;
    uint32_t maximum_tx_budget_ms;
    /* 仅独立Debug显式配置候选；零值仍要求生产准入，副本不改注册表。 */
    uint8_t use_candidate_profile;
    SensorSafeProfileContract candidate_profile;
} AppInterfaceSensorContract;

typedef enum {
    APP_INTERFACE_SENSOR_PHASE_NONE = 0,
    APP_INTERFACE_SENSOR_PHASE_HELLO,
    APP_INTERFACE_SENSOR_PHASE_START,
    APP_INTERFACE_SENSOR_PHASE_STREAMING,
    APP_INTERFACE_SENSOR_PHASE_STOP_WINDOW,
    APP_INTERFACE_SENSOR_PHASE_STOP,
    APP_INTERFACE_SENSOR_PHASE_STOPPED,
    APP_INTERFACE_SENSOR_PHASE_FAILED
} AppInterfaceSensorPhase;

typedef enum {
    APP_INTERFACE_PROBE_NONE = 0,
    APP_INTERFACE_PROBE_START,
    APP_INTERFACE_PROBE_STREAM,
    APP_INTERFACE_PROBE_STOP,
    APP_INTERFACE_PROBE_COMPLETE,
    APP_INTERFACE_PROBE_FAILED
} AppInterfaceSensorProbePhase;

typedef struct {
    AppInterfaceEngineeringActivity activity;
    uint64_t boot_incarnation_id;
    uint64_t request_nonce;
    uint32_t host_nonce[SENSOR_SAFE_ENDPOINT_COUNT];
    uint8_t sent_mask;
    uint8_t confirmed_mask;
    uint8_t inflight_index;
    uint8_t initialized;
    uint8_t failed;
    SensorSafeResult last_result;
    uint8_t cleanup_stop_attempted;
    uint8_t probe_stop_attempted;
    AppInterfaceSensorProbePhase probe_phase;
    uint64_t probe_session;
    uint64_t probe_issued_ms;
    uint64_t probe_deadline_ms;
    SensorSafeSnapshot health;
} AppInterfaceSensorRecovery;

typedef struct {
    SensorSafeServiceContext *service;
    SensorSafeIdentityContext *identity;
    AppInterfaceEngineeringPortResult (*CheckActivity)(
        void *, const AppInterfaceEngineeringActivity *);
    void *activity_context;
    AppInterfaceEngineeringClockFn clock_fn;
    void *clock_context;
    AppInterfaceSensorContract contract;
    SensorSafeEndpointConfig frozen_endpoint;
    AppInterfaceEngineeringActivity activity;
    SafetyRuntimeAction action;
    uint64_t issued_at_ms;
    uint64_t deadline_ms;
    uint64_t last_now_ms;
    uint64_t active_session_id;
    uint32_t hello_nonce[SENSOR_SAFE_ENDPOINT_COUNT];
    SensorSafeResult last_result;
    SensorSafeIdentityResult identity_result;
    AppInterfaceSensorPhase phase;
    uint8_t endpoint_index;
    uint8_t hello_inflight_index;
    uint8_t hello_sent_mask;
    uint8_t hello_confirmed_mask;
    uint8_t initialized;
    uint8_t action_present;
    AppInterfaceSensorRecovery recovery;
} AppInterfaceSensorPortContext;

/* 只绑定真实对象；identity必须先完成可靠恢复，函数本身不访问FRAM/UART。 */
AppInterfaceEngineeringPortResult AppInterfaceSensorPort_Prepare(
    AppInterfaceSensorPortContext *context,
    SensorSafeServiceContext *service,
    SensorSafeIdentityContext *identity,
    uint8_t endpoint_index,
    AppInterfaceEngineeringPortResult (*check_activity)(
        void *, const AppInterfaceEngineeringActivity *),
    void *activity_context,
    AppInterfaceEngineeringClockFn clock_fn,
    void *clock_context,
    const AppInterfaceSensorContract *contract);

/* 已登记动作窗口内接管UART；候选与生产服务分别使用原显式入口。 */
SensorSafeResult AppInterfaceSensorPort_Activate(AppInterfaceSensorPortContext *context);

AppInterfaceEngineeringPortResult AppInterfaceSensorPort_Begin(
    void *context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action,
    const SafetyRuntimeTickObservation *observation);

AppInterfaceEngineeringPortResult AppInterfaceSensorPort_PollAction(
    void *context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, uint64_t now_ms,
    SafetyRuntimeEvent *out_event);

/* 返回远端停流事实；不等于本地UART已释放或普通模式已经恢复。 */
AppInterfaceEngineeringPortResult AppInterfaceSensorPort_ReadStopped(
    AppInterfaceSensorPortContext *context,
    const AppInterfaceEngineeringActivity *activity);

/* 原owner授权的固定清理窗口可用；新HELLO撤旧会话并确认静默，不授复位、启动流或业务发布。 */
AppInterfaceEngineeringPortResult AppInterfaceSensorPort_PollRecoverySilence(
    AppInterfaceSensorPortContext *, const AppInterfaceEngineeringActivity *);

/* 私有探测复用测量质量回调；回调不发布样本或驱动动作，合格后仍须确认实际停流。 */
AppInterfaceEngineeringPortResult AppInterfaceSensorPort_PollRecoveryProbe(
    AppInterfaceSensorPortContext *, const AppInterfaceEngineeringActivity *,
    AppInterfaceEngineeringPortResult (*check_quality)(void *, const SensorSafeDm4Payload *, const SensorSafeSnapshot *),
    void *quality_context, SensorSafeSnapshot *);
AppInterfaceEngineeringPortResult AppInterfaceSensorPort_AbortRecoveryProbe(
    AppInterfaceSensorPortContext *, const AppInterfaceEngineeringActivity *);
uint8_t AppInterfaceSensorPort_IsRecoveryProbeActive(const AppInterfaceSensorPortContext *);

/* 固定9600/8N1线速；模拟帧仍由真实DM4和SensorSafe编码器生成。 */
#define APP_INTERFACE_DM4_SIMULATOR_BAUDRATE       9600U
#define APP_INTERFACE_DM4_SIMULATOR_WIRE_TIME_MS \
    ((SENSOR_SAFE_DM4_FRAME_LEN * 10U * 1000U + \
      APP_INTERFACE_DM4_SIMULATOR_BAUDRATE - 1U) / \
     APP_INTERFACE_DM4_SIMULATOR_BAUDRATE)

/* 纯RAM数据源，不持有UART、运动、输出或生产Profile资格。 */
typedef struct {
    SensorSafeRuntimeReportFields identity;
    SensorSafeDm4Payload sample;
    uint64_t next_sof_ms;
    uint64_t last_now_ms;
    uint32_t period_ms;
    SensorSafeResult last_result;
    uint8_t initialized;
    uint8_t enabled;
    uint8_t clock_seen;
    uint8_t sequence_exhausted;
} AppInterfaceDm4Simulator;

/* 调用方先清零context；身份和初始序号显式传入，payload指针不保留。 */
SensorSafeResult AppInterfaceDm4Simulator_Init(
    AppInterfaceDm4Simulator *context,
    const SensorSafeRuntimeReportFields *identity,
    const SensorSafeDm4Payload *sample,
    uint64_t first_sof_ms, uint32_t period_ms);

/* 同线程更新下一次编码的采样值，不改会话、序号或硬件权限。 */
SensorSafeResult AppInterfaceDm4Simulator_SetSample(
    AppInterfaceDm4Simulator *context, const SensorSafeDm4Payload *sample);

/* 每次最多交付一帧；未到96ms整帧完成时间返回TIMEOUT并清空输出。 */
SensorSafeResult AppInterfaceDm4Simulator_TakeEvent(
    AppInterfaceDm4Simulator *context, uint64_t now_ms,
    SensorSafeUart6Event *out_event);

/* 停止纯RAM帧源，不伪造远端STOP、静默或硬件释放回执。 */
SensorSafeResult AppInterfaceDm4Simulator_Stop(AppInterfaceDm4Simulator *context);

#endif
#endif
