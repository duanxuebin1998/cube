/* 命令17真实组合provider；不创建资源资格、会话或后备硬件实现。 */
#ifndef APP_INTERFACE_PLATFORM_H_
#define APP_INTERFACE_PLATFORM_H_

#include "app_interface_engineering.h"

#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))

#include "Safety/Public/safety_config_snapshot.h"
#include "app_interface_motion_port.h"
#include "app_interface_input_port.h"
#include "app_interface_sensor_port.h"
#include "app_interface_output_port.h"
#include "app_interface_restore_port.h"
#include "app_interface_trip_port.h"
#include "app_interface_owner.h"
#include "Protocols/SensorSafe/Platform/sensor_safe_uart6.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef AppInterfaceEngineeringPortResult (*AppInterfacePlatformPollFn)(
    void *context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, uint64_t now_ms,
    SafetyRuntimeEvent *out_event);

/*
 * 全部入口必须来自真实基础设施，不得指向Engine Check的递归转发或单一子动作。
 * TRIP与Restore均由独立组合端口聚合，基础设施仅提供其真实资源权威。
 */
typedef struct {
    AppInterfaceEngineeringPortResult (*AcquireSafetyActivity)(
        void *context, const SafetyRuntimeConfig *config,
        AppInterfaceEngineeringActivity *out_activity);
    AppInterfaceEngineeringPortResult (*CheckSafetyActivity)(
        void *context, const AppInterfaceEngineeringActivity *activity);
    AppInterfaceEngineeringPortResult (*ReleaseSafetyActivity)(
        void *context, const AppInterfaceEngineeringActivity *activity);
    /* 必须完整核同一票、测量许可和冻结配置；不能退回普通持有权。 */
    AppInterfaceEngineeringPortResult (*CheckSafetyMeasurement)(
        void *context, const AppInterfaceEngineeringActivity *activity,
        const SafetyConfigSnapshot *expected_config);
    /* 必须完整核同一窗口的恢复许可；资源交回期间不重新开放测量。 */
    AppInterfaceEngineeringPortResult (*CheckSafetyRestore)(
        void *context, const AppInterfaceEngineeringActivity *activity);
} AppInterfacePlatformInfrastructureOps;

/* 显式板级时限；零值不能选用主机测试默认值。 */
typedef struct {
    uint32_t action_timeout_ms;
    uint32_t sample_timeout_ms;
    uint32_t result_timeout_ms;
    uint32_t maximum_sample_age_ms;
    uint32_t maximum_sample_counter_delta;
} AppInterfaceRuntimeLimits;

typedef struct {
    AppInterfaceMotionPortContext *motion;
    AppInterfaceSensorPortContext *sensor;
    AppInterfaceInputPort *input;
    AppInterfaceRestorePortContext *restore;
    AppInterfaceTripPortContext *trip;
    AppInterfaceInputPortConfig input_template;
    const AppInterfaceOutputPortOps *output_ops;
    void *output_context;
    AppInterfaceRuntimeLimits runtime_limits;
    AppInterfacePlatformInfrastructureOps infrastructure;
    void *infrastructure_context;
} AppInterfacePlatformConfig;

typedef struct {
    AppInterfacePlatformConfig config;
    SafetyConfigSnapshot config_snapshot;
    SafetyRuntimeConfig captured_config;
    SafetyConfigSnapshotResult config_result;
    uint8_t config_captured;
    AppInterfaceEngineeringActivity activity;
    /* 原start_*存储复用于未提交START后的同号STOP/未就绪聚合，字段和布局不变。 */
    AppInterfaceEngineeringActivity start_activity;
    SafetyRuntimeAction start_action;
    SafetyRuntimeEvent sensor_start_event;
    AppInterfaceOutputCompletion unready_completion;
    AppInterfaceEngineeringPortResult last_result;
    uint8_t initialized;
    uint8_t bound;
    uint8_t activity_held;
    uint8_t input_ready;
    uint8_t start_active;
    uint8_t sensor_start_complete;
    uint8_t unready_complete;
    uint8_t resource_fault_reported;
} AppInterfacePlatformContext;

/* 立即屏蔽本口并撤销真实RAM发布；不Lock服务，不阻断后续受控STOP。 */
AppInterfaceEngineeringPortResult AppInterfacePlatform_InvalidateInputs(
    void *context, const AppInterfaceEngineeringActivity *activity);

/* 只绑定RAM和完整真实provider；缺少资源/恢复/TRIP实现时不绑定到Engine。 */
uint8_t AppInterfacePlatform_Bind(
    AppInterfacePlatformContext *context, const AppInterfacePlatformConfig *config);

#ifdef __cplusplus
}
#endif

/* 唯一绑定的实际服务与UART接收观察值；有效只表示读一致，不代表准入或清理完成。 */
typedef struct {
    SensorSafeUart6EngineeringResourceSnapshot uart6;
    uint64_t session_id[SENSOR_SAFE_ENDPOINT_COUNT];
    uint32_t bus_state;
    uint32_t active_endpoint_index;
    uint32_t configured_mask;
    uint32_t identified_mask;
    uint32_t started_mask;
    uint32_t silent_mask;
    uint8_t service_initialized;
    uint8_t pending_active;
    uint8_t silence_pending;
    uint8_t monitor_armed;
    uint8_t monitor_valid;
    uint8_t observation_valid;
} AppInterfaceSensorResourceFacts;

AppInterfaceEngineeringPortResult AppInterfaceBinding_ReadSensorResourceFacts(
    AppInterfaceSensorResourceFacts *out_facts);
AppInterfaceEngineeringPortResult AppInterfaceBinding_ObserveSensorResources(void);
/* 仅接回协调器原已授票资源；不经过新测量配置采集，不授测量或重发Acquire。 */
AppInterfaceEngineeringPortResult AppInterfaceBinding_AcquireHandoverCancel(AppInterfaceEngineeringActivity *);
/* 仅已取消交接的真实票可激活清理接收并HELLO/STOP，不发START或接受业务样本。 */
AppInterfaceEngineeringPortResult AppInterfaceBinding_PollHandoverCancelSilence(
    const AppInterfaceEngineeringActivity *, const SafetyRuntimeAction *);
AppInterfaceEngineeringPortResult AppInterfaceBinding_PollRecoverySilence(
    const AppInterfaceEngineeringActivity *);
AppInterfaceEngineeringPortResult AppInterfaceBinding_PollRecoveryProbe(
    const AppInterfaceEngineeringActivity *, SensorSafeSnapshot *);
AppInterfaceEngineeringPortResult AppInterfaceBinding_AbortRecoveryProbe(
    const AppInterfaceEngineeringActivity *);
uint8_t AppInterfaceBinding_IsRecoveryProbeActive(void);
/* 仅交接前绑定纯值；不生成活动、验收输入或硬件资格，旧会话活动/未清理时拒绝。 */
AppInterfaceEngineeringPortResult AppInterfaceBinding_SetPositionConversion(
    const SafetyPositionCoordinateConversion *conversion);
/* 复制原输入owner已验收来源，不新采样；动作传latch_expiry=1只登记真实过期，查询传0保持只读。 */
AppInterfaceEngineeringPortResult AppInterfaceBinding_ReadResultSource(
    const AppInterfaceEngineeringActivity *, uint64_t now_ms, uint8_t latch_expiry,
    AppInterfaceInputAcceptedSource *);

/* 组合初始化入口原样保留；缺少板级真实配置时维持显式UNWIRED。 */
typedef struct {
    SensorSafeUart6AuthorityFn uart_authority;
    SensorSafeUart6AuthorityContext *uart_authority_context;
    uint32_t uart_tx_budget_ms;
    const SensorSafeEndpointConfig *endpoints;
    size_t endpoint_count;
    uint8_t endpoint_index;
    SensorSafeIdentityContext *identity;
    AppInterfaceSensorContract sensor;
    AppInterfaceMotionContract motion;
    AppInterfaceInputPortConfig input;
    const AppInterfaceOutputPortOps *output_ops;
    void *output_context;
    AppInterfaceRuntimeLimits runtime_limits;
    AppInterfacePlatformInfrastructureOps infrastructure;
    void *infrastructure_context;
    AppInterfaceRestorePortConfig restore;
} AppInterfaceBindingConfig;

/* 真实事务owner接入取得/恢复；板级先提供真实资源/日志，绑定本身无I/O、不造后备RAM板级票。 */
AppInterfaceEngineeringPortResult AppInterfaceBinding_AttachOwner(
    AppInterfaceBindingConfig *config, AppInterfaceOwner *owner);

typedef enum {
    APP_INTERFACE_BINDING_UNWIRED = 0,
    APP_INTERFACE_BINDING_UART,
    APP_INTERFACE_BINDING_SENSOR,
    APP_INTERFACE_BINDING_MOTION,
    APP_INTERFACE_BINDING_RESTORE,
    APP_INTERFACE_BINDING_TRIP,
    APP_INTERFACE_BINDING_PLATFORM,
    APP_INTERFACE_BINDING_READY
} AppInterfaceBindingStage;

/* 默认返回NULL；工程板级实现可提供已提交真实配置，不能返回合成资格。 */
const AppInterfaceBindingConfig *AppInterfaceBinding_GetBootConfig(void);
void AppInterfaceBinding_Init(void);
AppInterfaceEngineeringPortResult AppInterfaceBinding_Configure(
    const AppInterfaceBindingConfig *config);
AppInterfaceBindingStage AppInterfaceBinding_GetStage(void);

#endif
#endif /* APP_INTERFACE_PLATFORM_H_头文件保护结束。 */
