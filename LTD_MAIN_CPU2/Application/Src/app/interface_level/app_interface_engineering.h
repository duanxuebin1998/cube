/*
 * 模块职责：为命令17独立工程提供单实例运行调度和真实端口连接点。
 * 构建边界：实板程序与独立工程共享调度，生产配置单独核验。
 */
#ifndef APP_INTERFACE_ENGINEERING_H_
#define APP_INTERFACE_ENGINEERING_H_

#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))

#include <stdint.h>
#include "Safety/Public/safety_runtime.h"
#include "Protocols/SensorSafe/Core/sensor_safe_types.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef uint8_t (*AppInterfaceEngineeringClockFn)(void *context, uint64_t *now_ms);

/* 只能来自独立安全owner；不得转换普通活动票，也不得自行填写票号。 */
typedef struct {
    const void *owner;
    uint64_t ticket;
    uint32_t generation;
} AppInterfaceEngineeringActivity;

/* 各端口共用同类身份的字段相等判断；调用方先核非空及票据有效性，不授予资格。 */
static inline uint8_t AppInterfaceEngineering_SameActivity(
    const AppInterfaceEngineeringActivity *left, const AppInterfaceEngineeringActivity *right)
{
    return (uint8_t)((left->owner == right->owner) && (left->ticket == right->ticket) &&
        (left->generation == right->generation));
}

/* 动作端口共用完整载荷匹配；不以编号相同替代方向、目标和故障字段一致。 */
static inline uint8_t AppInterfaceEngineering_SameAction(
    const SafetyRuntimeAction *left, const SafetyRuntimeAction *right)
{
    return (uint8_t)((left->type == right->type) && (left->action_id == right->action_id) &&
        (left->direction == right->direction) && (left->speed_x100 == right->speed_x100) &&
        (left->frequency_hz_x1000 == right->frequency_hz_x1000) &&
        (left->sample_counter == right->sample_counter) && (left->position_01mm == right->position_01mm) &&
        (left->fault_reason == right->fault_reason) &&
        (left->external_fault_code == right->external_fault_code));
}

typedef enum {
    APP_INTERFACE_ENGINEERING_PORT_OK = 0,
    APP_INTERFACE_ENGINEERING_PORT_PENDING,
    APP_INTERFACE_ENGINEERING_PORT_NOT_READY,
    APP_INTERFACE_ENGINEERING_PORT_FAILED,
    APP_INTERFACE_ENGINEERING_PORT_UNKNOWN
} AppInterfaceEngineeringPortResult;

typedef enum {
    APP_INTERFACE_ENGINEERING_START_ACCEPTED = 0,
    APP_INTERFACE_ENGINEERING_START_NOT_READY,
    APP_INTERFACE_ENGINEERING_START_BUSY,
    APP_INTERFACE_ENGINEERING_START_NOT_ADMITTED
} AppInterfaceEngineeringStartResult;

typedef enum {
    APP_INTERFACE_ENGINEERING_STEP_IDLE = 0,
    APP_INTERFACE_ENGINEERING_STEP_ACTIVE,
    APP_INTERFACE_ENGINEERING_STEP_FAULT_LOCKED,
    APP_INTERFACE_ENGINEERING_STEP_NOT_READY
} AppInterfaceEngineeringStepResult;

/* 恢复按实际首故障来源分类，不凭通用端口失败猜传感器/输出来源；未知继续锁存。 */
typedef enum {
    APP_INTERFACE_FAULT_UNKNOWN = 0,
    APP_INTERFACE_FAULT_SENSOR_TIMEOUT,
    APP_INTERFACE_FAULT_SENSOR_CRC,
    APP_INTERFACE_FAULT_SENSOR_QUALITY,
    APP_INTERFACE_FAULT_AO_FEEDBACK,
    APP_INTERFACE_FAULT_RELAY_FEEDBACK,
    APP_INTERFACE_FAULT_OUTPUT_FEEDBACK,
    APP_INTERFACE_FAULT_MAINTENANCE
} AppInterfaceEngineeringFaultClass;

typedef enum {
    APP_INTERFACE_ENGINEERING_ERROR_NONE = 0,
    APP_INTERFACE_ENGINEERING_ERROR_CONTEXT,
    APP_INTERFACE_ENGINEERING_ERROR_CLOCK,
    APP_INTERFACE_ENGINEERING_ERROR_PORTS,
    APP_INTERFACE_ENGINEERING_ERROR_PROFILE,
    APP_INTERFACE_ENGINEERING_ERROR_CONFIG,
    APP_INTERFACE_ENGINEERING_ERROR_ACQUIRE,
    APP_INTERFACE_ENGINEERING_ERROR_AUTHORITY,
    APP_INTERFACE_ENGINEERING_ERROR_RUNTIME,
    APP_INTERFACE_ENGINEERING_ERROR_BEGIN,
    APP_INTERFACE_ENGINEERING_ERROR_POLL,
    APP_INTERFACE_ENGINEERING_ERROR_COMPLETION,
    APP_INTERFACE_ENGINEERING_ERROR_SAMPLE,
    APP_INTERFACE_ENGINEERING_ERROR_RELEASE,
    APP_INTERFACE_ENGINEERING_ERROR_EXTERNAL_FAULT,
    APP_INTERFACE_ENGINEERING_ERROR_MAINTENANCE
} AppInterfaceEngineeringError;

typedef AppInterfaceEngineeringPortResult (*AppInterfaceEngineeringBeginFn)(
    void *context,
    const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action,
    const SafetyRuntimeTickObservation *observation);

/*
 * 全部provider由同一线程串行调用且不得重入调度器；指针不得被异步保留。
 * CaptureConfig必须返回真正已提交配置；Acquire须核对同一配置并在完整接管
 * 资格成立后一次授票，非OK不得留下未报告的交接或硬件副作用。
 * Check只读核对同一owner/ticket/generation，不能续期、重签或隐式恢复。
 * Begin的OK仅证明提交；非OK不自动重试相同动作。PollAction的OK才提供完整
 * 真实事件，PENDING只表示尚无完成事实。不得从请求值伪造方向、速度或回执。
 * ReadSampleObserved必须绑定同一会话、参数、传感器、位置及运动事实，并返回真实观察时刻。
 */
typedef struct {
    AppInterfaceEngineeringPortResult (*CaptureConfig)(
        void *context, SafetyRuntimeConfig *out_config);
    /* 一次核同一活动票、测量资格和冻结配置；失败保留原票供收容。 */
    AppInterfaceEngineeringPortResult (*CheckConfig)(
        void *context, const AppInterfaceEngineeringActivity *activity);
    AppInterfaceEngineeringPortResult (*AcquireSafetyActivity)(
        void *context, const SafetyRuntimeConfig *config,
        AppInterfaceEngineeringActivity *out_activity);
    AppInterfaceEngineeringPortResult (*CheckSafetyActivity)(
        void *context, const AppInterfaceEngineeringActivity *activity);
    AppInterfaceEngineeringPortResult (*ReleaseSafetyActivity)(
        void *context, const AppInterfaceEngineeringActivity *activity);
    AppInterfaceEngineeringBeginFn SensorBegin;
    AppInterfaceEngineeringBeginFn MotionBegin;
    AppInterfaceEngineeringBeginFn OutputBegin;
    AppInterfaceEngineeringBeginFn RestoreBegin;
    AppInterfaceEngineeringBeginFn TripBegin;
    AppInterfaceEngineeringPortResult (*PollAction)(
        void *context, const AppInterfaceEngineeringActivity *activity,
        const SafetyRuntimeAction *action, uint64_t now_ms,
        SafetyRuntimeEvent *out_event);
    /* 年龄以同次真实读取完成时刻为锚，调度器只补其后的等待年龄。 */
    AppInterfaceEngineeringPortResult (*ReadSampleObserved)(
        void *context, const AppInterfaceEngineeringActivity *activity,
        uint64_t call_now_ms, SafetyRuntimeSample *out_sample,
        uint64_t *out_observed_at_ms);
    /* 只撤销当前输入/结果RAM发布；取消或失权后仍可收容，禁止硬件副作用。 */
    AppInterfaceEngineeringPortResult (*InvalidateInputs)(
        void *context, const AppInterfaceEngineeringActivity *activity);
    /* 同持有权的独立周期诊断窗口，不延期动作、不改输出请求；OK也可能表示尚未到期。 */
    AppInterfaceEngineeringPortResult (*MaintainOutputs)(
        void *context, const AppInterfaceEngineeringActivity *activity,
        uint64_t now_ms);
    /* CLOSED前准备允许失败；Publish只撤销预检RAM借用，不读时钟、不核权、不作I/O或返回失败。 */
    AppInterfaceEngineeringPortResult (*PrepareOrdinaryRam)(
        void *context, const AppInterfaceEngineeringActivity *activity);
    void (*PublishOrdinaryRam)(
        void *context, const AppInterfaceEngineeringActivity *activity);
} AppInterfaceEngineeringPorts;

/* 持久CLOSED栅栏前准备的私有不可变恢复映像；Publish无I/O，协调器仅在同步最终栅栏内持有。 */
typedef struct {
    void (*Publish)(void *context);
    void *context;
    uint64_t generation;
} AppInterfaceEngineeringOrdinaryImage;

typedef struct {
    SafetyRuntimeState state;
    SafetyRuntimeFaultReason fault_reason;
    SafetyRuntimeResult runtime_result;
    AppInterfaceEngineeringError last_error;
    AppInterfaceEngineeringPortResult last_port_result;
    SafetyRuntimeAction pending_action;
    AppInterfaceEngineeringActivity activity;
    uint64_t last_now_ms;
    uint32_t first_fault_code;
    /* 当前活动已用动作号，包含中止的人工恢复；新请求不能复用旧编号。 */
    uint32_t last_action_id;
    uint32_t recovered_fault_code;
    AppInterfaceEngineeringFaultClass fault_class;
    uint8_t active;
    /* 应用分流占用：包含未结清故障；不表示无票时凭空取得了硬件权限。 */
    uint8_t activity_held;
    uint8_t ticket_valid;
    uint8_t authority_lost;
    uint8_t cleanup_required;
    uint8_t begin_attempted;
    uint8_t begin_submitted;
    uint8_t maintenance_failed;
} AppInterfaceEngineeringReadback;

/* 只借用应用已经初始化的唯一runtime，绝不调用Init清除运行或故障历史。 */
uint8_t AppInterfaceEngineering_Init(
    SafetyRuntime *runtime, AppInterfaceEngineeringClockFn clock_fn,
    void *clock_context);

/* 完整真实provider表只绑定一次；不提供默认、fake或后备普通业务端口。 */
uint8_t AppInterfaceEngineering_BindPorts(
    const AppInterfaceEngineeringPorts *ports, void *port_context);

/* 独立绑定只读取消观察，不改既有端口表布局；回调不能I/O、打印、消费命令或重新调度。 */
uint8_t AppInterfaceEngineering_BindCancellation(
    uint8_t (*HasPendingStop)(void *context),
    uint8_t (*IsUnsubmitted)(void *context, const AppInterfaceEngineeringActivity *, const SafetyRuntimeAction *),
    uint8_t (*IsSubmittedMotion)(void *context, const AppInterfaceEngineeringActivity *, const SafetyRuntimeAction *),
    void *context);
/* 仅检查同票START/MOVE的取消边界，不授硬件资格；实际提交前调用，0时不得尝试提交。 */
uint8_t AppInterfaceEngineering_CanSubmitMeasurementAction(
    const AppInterfaceEngineeringActivity *, const SafetyRuntimeAction *);

/* ACCEPTED是持票后提交原START转换，不表示样本、运动或测量已经完成。 */
AppInterfaceEngineeringStartResult AppInterfaceEngineering_RequestStart(void);
/* 已取消的真实交接只借原票执行静默和恢复，保持原核IDLE，不排START或制造动作完成。 */
AppInterfaceEngineeringPortResult AppInterfaceEngineering_BeginHandoverCancel(uint64_t issued, uint64_t deadline);
uint8_t AppInterfaceEngineering_IsHandoverCancel(void);
/* 纯RAM身份/窗口投影；不签发权限，不执行I/O。 */
uint8_t AppInterfaceEngineering_ReadHandoverCancelWindow(const AppInterfaceEngineeringActivity *, uint64_t *, uint64_t *);
uint8_t AppInterfaceEngineering_RequestCancel(void);
void AppInterfaceEngineering_ReportFault(uint32_t fault_code);
void AppInterfaceEngineering_ReportSensorFault(SensorSafeResult reason, uint16_t checked_diag);
/* 真实SensorSafe监控截止来源，不是通用动作超时。 */
void AppInterfaceEngineering_ReportSensorWatchdogTimeout(void);
/* 当前实际动作/维护范围的组合快照到期，按可恢复超时排原故障；不是传感器通信到期证明。 */
uint8_t AppInterfaceEngineering_ReportInputSnapshotTimeout(const AppInterfaceEngineeringActivity *activity);
void AppInterfaceEngineering_ReportOutputFault(AppInterfaceEngineeringFaultClass kind, uint32_t raw_code);
/* 仅当前真实维护调用范围内使用，不是通用复位入口。 */
void AppInterfaceEngineering_ReportAoMaintenanceFault(const AppInterfaceEngineeringActivity *, uint32_t raw_code);
void AppInterfaceEngineering_NoteOutputWait(const AppInterfaceEngineeringActivity *,
    const SafetyRuntimeAction *, uint8_t ao_wait, uint8_t relay_wait);
AppInterfaceEngineeringFaultClass AppInterfaceEngineering_ClassifyFault(void);
uint8_t AppInterfaceEngineering_CanCheckFaultRecovery(const AppInterfaceEngineeringActivity *);
AppInterfaceEngineeringPortResult AppInterfaceEngineering_BeginRecoveryRestore(
    const AppInterfaceEngineeringActivity *, uint64_t nonce, uint32_t action_id,
    uint64_t issued, uint64_t deadline);
void AppInterfaceEngineering_RequestRecoveryAbort(void);
uint8_t AppInterfaceEngineering_IsRecoveryContained(void);


/* 每轮最多一次原TickObserved；无回执也推进NONE，故障和取消先于样本。 */
AppInterfaceEngineeringStepResult AppInterfaceEngineering_Step(void);
uint8_t AppInterfaceEngineering_IsActive(void);
/* 在线程消费前复核配置；配置变化排故障，退出、取消或故障禁止旧流消费。 */
uint8_t AppInterfaceEngineering_CanConsumeSamples(void);
uint8_t AppInterfaceEngineering_ShouldInvalidateSamples(void);
/* 正常取消仅保留原协议监控以清理在途流；不是业务读取或新动作权限，线程纯RAM查询。 */
uint8_t AppInterfaceEngineering_PreserveProtocolMonitorForCancel(void);
uint8_t AppInterfaceEngineering_Readback(AppInterfaceEngineeringReadback *out_readback);

/* 端口首个副作前复核当前同票；此接口不签发、续期或转换任何权限。 */
AppInterfaceEngineeringPortResult AppInterfaceEngineering_CheckPortActivity(
    const AppInterfaceEngineeringActivity *activity);

AppInterfaceEngineeringPortResult AppInterfaceEngineering_PrepareOrdinaryImage(
    const AppInterfaceEngineeringActivity *activity,
    uint64_t issued_at_ms, uint64_t deadline_ms,
    AppInterfaceEngineeringOrdinaryImage *out_image);
uint8_t AppInterfaceEngineering_CheckOrdinaryImage(
    const AppInterfaceEngineeringOrdinaryImage *image,
    const AppInterfaceEngineeringActivity *activity, uint32_t action_id);
/* 仅最终栅栏可加入实际独立故障，不调用时钟/provider或I/O。 */
void AppInterfaceEngineering_NoteFinalCleanupFault(uint32_t fault_code);
uint8_t AppInterfaceEngineering_HasPublishedOrdinaryImage(
    const AppInterfaceEngineeringActivity *activity, uint32_t action_id);

/* 读取原核当前动作的原始绝对窗口，端口不能按开始轮询时刻重起期限。 */
AppInterfaceEngineeringPortResult AppInterfaceEngineering_ReadActionWindow(
    const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action,
    uint64_t *out_issued_at_ms,
    uint64_t *out_deadline_ms);

#ifdef __cplusplus
}
#endif

#endif
#endif
