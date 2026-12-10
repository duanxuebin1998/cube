/* 仅独立Debug目标使用的板级实际交接入口。 */
#ifndef APP_INTERFACE_BOARD_COORDINATOR_H_
#define APP_INTERFACE_BOARD_COORDINATOR_H_

#include "app_interface_platform.h"

#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
#include "app_interface_board_owner_gate.h"
#include "app_interface_board_persistence.h"

typedef struct {
    /* identity为NULL选择现有FRAM身份适配；非NULL保持外部已初始化身份的合同。 */
    AppInterfaceBindingConfig binding;
    AppInterfaceBoardOutputConfig output;
    AppInterfaceOwnerResult (*CheckLocalMaintenance)(void *, const void *);
    void *maintenance_context;
    /* 安装配置须给出标记写入/回读的实际墙钟预算，含HAL时基量化与中断裕量，必须大于35ms。 */
    uint32_t final_seal_budget_ms;
    /* 投运身份须显式提供，不能从运行票推导。 */
    uint32_t safety_config_generation;
    uint32_t coordinate_generation;
    /* 独立请求新鲜度；零值禁用恢复入口。 */
    uint32_t manual_intent_lifetime_ms;
    AppInterfaceAoProcessLimits ao_process_limits;
} AppInterfaceBoardCoordinatorConfig;

typedef enum {
    APP_INTERFACE_BOARD_COORDINATOR_UNINSTALLED = 0,
    APP_INTERFACE_BOARD_COORDINATOR_INSTALLED,
    APP_INTERFACE_BOARD_COORDINATOR_BOOT,
    APP_INTERFACE_BOARD_COORDINATOR_INTENT,
    APP_INTERFACE_BOARD_COORDINATOR_DRAINING,
    APP_INTERFACE_BOARD_COORDINATOR_STOPPING,
    APP_INTERFACE_BOARD_COORDINATOR_RESOURCES,
    APP_INTERFACE_BOARD_COORDINATOR_GRANT_READY,
    APP_INTERFACE_BOARD_COORDINATOR_RUNNING,
    APP_INTERFACE_BOARD_COORDINATOR_RESTORING,
    APP_INTERFACE_BOARD_COORDINATOR_FENCED,
    APP_INTERFACE_BOARD_COORDINATOR_FAULT
} AppInterfaceBoardCoordinatorPhase;

/* Q05请求绑定当前持久启动身份与首故障；屏幕/上位机仅在新的人工操作边沿调用，普通队列、自动重试和轮询不能提交。 */
typedef enum {
    APP_INTERFACE_MANUAL_SCREEN = 1,
    APP_INTERFACE_MANUAL_HOST = 2
} AppInterfaceManualSource;

typedef struct {
    AppInterfaceManualSource source;
    uint64_t boot_incarnation_id;
    uint64_t nonce;
    uint64_t expires_at_ms;
    uint64_t fault_ticket;
    uint32_t fault_generation;
    uint32_t fault_code;
    SafetyRuntimeFaultReason fault_reason;
    AppInterfaceEngineeringFaultClass fault_class;
} AppInterfaceRecoveryChallenge;

typedef struct {
    AppInterfaceManualSource source;
    uint64_t boot_incarnation_id;
    uint64_t nonce;
} AppInterfaceRecoveryIntent;

AppInterfaceOwnerResult AppInterfaceBoardCoordinator_ReadRecoveryChallenge(
    AppInterfaceManualSource, AppInterfaceRecoveryChallenge *);
/* PENDING只接受一项恢复请求，不代表复位或测量成功；完整恢复事务提交前保持锁存。 */
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_RequestRecoveryIntent(
    const AppInterfaceRecoveryIntent *);
typedef enum {
    APP_INTERFACE_RECOVERY_NONE = 0,
    APP_INTERFACE_RECOVERY_QUEUED,
    APP_INTERFACE_RECOVERY_FAULT_RECORDED,
    APP_INTERFACE_RECOVERY_CONTAINING,
    APP_INTERFACE_RECOVERY_DIAGNOSTICS,
    APP_INTERFACE_RECOVERY_REJECT_RECORD,
    APP_INTERFACE_RECOVERY_REJECTED,
    APP_INTERFACE_RECOVERY_CANCELLED,
    APP_INTERFACE_RECOVERY_QUALIFIED,
    APP_INTERFACE_RECOVERY_RESTORING,
    APP_INTERFACE_RECOVERY_ROLLBACK,
    APP_INTERFACE_RECOVERY_RESTART_PENDING,
    APP_INTERFACE_RECOVERY_RESTART_HANDOVER,
    APP_INTERFACE_RECOVERY_RESTARTED
} AppInterfaceRecoveryPhase;

typedef struct {
    AppInterfaceEngineeringActivity activity;
    uint64_t boot_incarnation_id;
    uint64_t request_nonce;
    uint64_t issued_at_ms;
    uint64_t deadline_ms;
} AppInterfaceRecoveryCleanupWindow;

uint8_t AppInterfaceBoardCoordinator_CancelRecoveryIntent(void);
/* 应用线程串行推进；清理期间保留故障/输出/命令锁存，DIAGNOSTICS也不代表复位或测量准入。 */
/* 纯RAM判断恢复重开入口，本轮可能执行RequestStart时主循环不再另调Engine Step。 */
uint8_t AppInterfaceBoardCoordinator_IsRecoveryRestartHandover(void);
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_PollRecovery(void);
/* 仅HELLO/STOP清理，不允许START、MOVE、输出写入或重开普通域。 */
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_ReadRecoveryCleanupWindow(
    const AppInterfaceEngineeringActivity *, AppInterfaceRecoveryCleanupWindow *);
/* 当前TRIP只借原清理窗口确认静默，不构成人工复位或诊断授权。 */
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_ReadTripCleanupWindow(
    const AppInterfaceEngineeringActivity *, AppInterfaceRecoveryCleanupWindow *);
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_ReadRecoveryDiagnosticWindow(
    const AppInterfaceEngineeringActivity *, AppInterfaceRecoveryCleanupWindow *);
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_ReadRecoveryAbortWindow(
    const AppInterfaceEngineeringActivity *, AppInterfaceRecoveryCleanupWindow *);
/* BSP只读请求的纯RAM守卫，不执行I/O。 */
uint8_t AppInterfaceBoardCoordinator_CheckRecoveryRead(
    const AppInterfaceEngineeringActivity *, uint64_t nonce, uint64_t issued, uint64_t deadline);
uint8_t AppInterfaceBoardCoordinator_CheckRecoveryRestore(void *, const AppInterfaceOwnerTicket *,
    uint64_t nonce, uint32_t action_id, uint64_t issued, uint64_t deadline);
void AppInterfaceBoardCoordinator_AbortRecoveryRestore(uint32_t reason);


typedef struct {
    AppInterfaceBoardCoordinatorPhase phase;
    AppInterfaceOwnerHandoverIdentity handover;
    AppInterfaceOwnerTicket activity;
    uint32_t first_error;
    uint32_t resource_generation;
    uint32_t output_generation;
    uint8_t uart_held;
    uint8_t motion_held;
    uint8_t output_held;
    uint8_t cleanup_required;
    uint32_t missing_mask;
    uint8_t handover_cancel_requested;
    /* 停止请求的实际调用结果，不能当作停稳确认。 */
    uint8_t fault_stop_attempted;
    uint32_t fault_stop_result;
    /* 最近一次交接停止请求或运动反馈读取的原码；NO_ERROR不表示物理停稳。 */
    uint32_t last_motion_error;
    /* 原身份算法及FRAM错误分开保留；空白待维护不等于介质故障或准入。 */
    SensorSafeIdentityResult identity_result;
    uint32_t identity_storage_status;
    uint8_t identity_ready;
    uint8_t identity_requires_local_initialization;
    uint32_t live_acquired_mask;
    uint32_t cleanup_mask;
    uint32_t persisted_obligations;
    uint32_t resource_phase[APP_INTERFACE_BOARD_RESOURCE_COUNT];
    AppInterfaceSensorResourceFacts sensor_facts;
    uint8_t sensor_neutral_confirmed;
    uint8_t recovery_pending;
    AppInterfaceRecoveryPhase recovery_phase;
    uint32_t recovery_error;
    uint64_t recovery_started_at_ms;
    uint64_t recovery_deadline_ms;
    uint64_t recovery_motor_observed_at_ms;
    uint64_t recovery_sensor_session;
    uint64_t recovery_sensor_frame_ms;
    uint64_t recovery_output_observed_ms;
    AppInterfaceEngineeringFaultClass recovery_fault_class;
} AppInterfaceBoardCoordinatorReadback;

enum {
    APP_INTERFACE_BOARD_MISSING_ENDPOINT = 1U << 0,
    APP_INTERFACE_BOARD_MISSING_IDENTITY = 1U << 1,
    APP_INTERFACE_BOARD_MISSING_OUTPUT_QUALIFICATION = 1U << 2,
    APP_INTERFACE_BOARD_MISSING_ACTUATOR_CONTRACT = 1U << 3,
    APP_INTERFACE_BOARD_MISSING_LOCAL_MAINTENANCE = 1U << 4,
    APP_INTERFACE_BOARD_MISSING_RESULT_OWNER = 1U << 5,
    APP_INTERFACE_BOARD_PROFILE_NOT_ADMITTED = 1U << 6,
    APP_INTERFACE_BOARD_SENSOR_NOT_IDENTIFIED = 1U << 7,
    /* 仅Debug入口诊断位；不改变Profile、信任根或范围矩阵门禁。 */
    APP_INTERFACE_BOARD_BINDING_NOT_READY = 1U << 8,
    APP_INTERFACE_BOARD_MISSING_CONFIGURATION = 1U << 9,
    /* 独立Debug配置缺项；不改变Profile/信任根或任何产品门禁位。 */
    APP_INTERFACE_BOARD_MISSING_QUALITY_CONTRACT = 1U << 10
};

/* 唯一实例装入实际GetBootConfig入口；安装只绑定RAM，真实DM4和资格合同必须完整。 */
/* 唯一软件装配入口复制配置/端点值；身份与回调上下文须全寿命有效，output_ops为NULL时选用本协调器原生结果owner。
 * 原生尺带模型的零速度边界从原健康参数快照派生，显式非零边界保留；不填诊断批准标志或硬件资格。
 * 原生输入缺省原始速度范围复用已有驱动的非零量和寄存器上限；继电器零稳定时间复用原服务工程值。
 */
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_Configure(
    const AppInterfaceBoardCoordinatorConfig *config);
/* 实际App_Init调用的配置源；默认复用健康参数装配已知部分，缺少真实资格仍拒绝，板级可覆盖完整来源。 */
const AppInterfaceBoardCoordinatorConfig *AppInterfaceBoardCoordinator_GetConfiguration(void);
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_Install(
    const AppInterfaceBoardCoordinatorConfig *config);
/* 实际App_Init报告具体缺项；不伪造设备ID、端点摘要、输出资格或机械换算。 */
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_Bootstrap(void);
#if defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1) && \
    (!defined(CPU2_INTERFACE_LEVEL_ENGINEERING) || (CPU2_INTERFACE_LEVEL_ENGINEERING != 1))
/* 普通上电只读检查介质全空或上次已结清，再允许普通业务。 */
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_CheckOrdinaryBoot(void);
#endif
/* 只读已装入的唯一Profile选择；Debug候选不等于生产或资源资格。 */
SensorSafeResult AppInterfaceBoardCoordinator_LookupProfile(
    const SensorSafeProfileKey *key, const SensorSafeProfileContract **profile);
/* 仅线程读取当前已提交RAM参数作拒绝预检，无持久化/硬件操作，也不授交接或运行资格。 */
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_CheckMeasurementParameters(void);
/* 核平台冻结快照与同一owner的已冻结身份，不再读取或构造当前参数。 */
uint8_t AppInterfaceBoardCoordinator_MatchesMeasurementConfig(
    const AppInterfaceOwner *owner, const SafetyConfigSnapshot *expected);
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_BeginHandover(
    uint64_t absolute_deadline_ms);
/* 只读同次意图和关门事实，已接受不等于授票、停止完成或测量准入。 */
uint8_t AppInterfaceBoardCoordinator_HasAcceptedHandover(void);
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_PollHandover(void);
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_CancelHandover(void);
/* 仅应用线程执行已接受交接故障的一次有界停止；无ENN禁止、初始化、等待或自动重试。 */
void AppInterfaceBoardCoordinator_ServiceFaultStop(void);
/* 接收原已授票的取消资源；失败也保留可识别的原票供收容，不能作为测量准入。 */
AppInterfaceEngineeringPortResult AppInterfaceBoardCoordinator_TakeCancelledGrant(AppInterfaceEngineeringActivity *);
/* 交接取消只授HELLO/STOP清理窗口；真实动作票仍由原owner逐次核验。 */
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_ReadHandoverCancelWindow(
    const AppInterfaceEngineeringActivity *, AppInterfaceRecoveryCleanupWindow *);
AppInterfaceEngineeringPortResult AppInterfaceBoardCoordinator_RegisterCancelSensor(
    const AppInterfaceEngineeringActivity *, const SafetyRuntimeAction *);
uint8_t AppInterfaceBoardCoordinator_IsActive(void);
AppInterfaceBoardCoordinatorPhase AppInterfaceBoardCoordinator_GetPhase(void);
/* 只读已登记的安全AO接管状态和故障，调用方持有短临界区。 */
uint32_t AppInterfaceBoardCoordinator_ReadAoApplyState(uint32_t *error);
/* Engine只消费一次已证明授票，不重复签发。 */
AppInterfaceEngineeringPortResult AppInterfaceBoardCoordinator_TakeReadyGrant(
    const SafetyRuntimeConfig *config, AppInterfaceEngineeringActivity *out_activity);
AppInterfaceEngineeringPortResult AppInterfaceBoardCoordinator_PrepareRestoreCustody(
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action,
    uint64_t issued_at_ms, uint64_t deadline_ms);
/* 缺真实本地维护凭据拒绝；仅身份空白区可初始化，不重置损坏介质或其它日志。 */
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_InitializeIdentityFromLocalMaintenance(
    const void *maintenance_receipt);
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_InitializeBlankFromLocalMaintenance(
    const void *maintenance_receipt);
/* 保持同一真实动作及窗口，副作用前记持久债务；检查点失败仍保留STOP/TRIP收容权。 */
AppInterfaceEngineeringPortResult AppInterfaceBoardCoordinator_BeforeSensorAction(
    const AppInterfaceEngineeringActivity *, const SafetyRuntimeAction *);
/* 只读当前绑定的实际服务/端口；普通观察更新RAM，PENDING保留债务，CLOSED后禁止调用。 */
AppInterfaceEngineeringPortResult AppInterfaceBoardCoordinator_ObserveSensorResources(void);
uint8_t AppInterfaceBoardCoordinator_Readback(AppInterfaceBoardCoordinatorReadback *out);

#endif
#endif
