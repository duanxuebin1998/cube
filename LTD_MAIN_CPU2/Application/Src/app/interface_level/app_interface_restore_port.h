/* 命令17恢复端口：停机、远端静默和本地释放均不是完整恢复提交。 */
#ifndef APP_INTERFACE_RESTORE_PORT_H_
#define APP_INTERFACE_RESTORE_PORT_H_

#include "app_interface_engineering.h"

#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))

#include "app_interface_sensor_port.h"
#include "motor_ctrl.h"

#ifdef __cplusplus
extern "C" {
#endif

typedef enum {
    APP_INTERFACE_RESTORE_RECEIPT_ORDINARY = 1,
    APP_INTERFACE_RESTORE_RECEIPT_COMMITTED
} AppInterfaceRestoreReceiptStage;

/* 这些位必须由真实owner的当前状态和提交结果生成，调用方不得直接声明成功。 */
enum {
    APP_INTERFACE_RESTORE_FACT_ORDINARY_MODE = 1U << 0,
    APP_INTERFACE_RESTORE_FACT_RESOURCES = 1U << 1,
    APP_INTERFACE_RESTORE_FACT_OUTPUTS = 1U << 2,
    APP_INTERFACE_RESTORE_FACT_DURABLE_CLOSED = 1U << 3,
    APP_INTERFACE_RESTORE_FACT_RAM_PUBLISHED = 1U << 4
};

typedef struct {
    const void *authority_owner;
    AppInterfaceEngineeringActivity activity;
    AppInterfaceRestoreReceiptStage stage;
    uint32_t action_id;
    uint64_t issued_at_ms;
    uint64_t deadline_ms;
    uint64_t operation_id;
    uint64_t captured_at_ms;
    uint64_t durable_closed_id;
    uint64_t ram_publication_id;
    uint32_t ordinary_mode_generation;
    uint32_t resource_generation;
    uint32_t output_generation;
    uint32_t facts;
} AppInterfaceRestoreReceipt;

/*
 * Begin只允许提交一次，OK只表示已提交；其余结果均不自动重试。
 * Poll返回OK时必须附当前同票同动作的真实receipt。ReadReceipt必须由该真实
 * owner即时重读事实和提交记录，不能原样回放传入对象、旧缓存或调用方bool。
 * 普通资源/输出恢复仍保持调度门关闭；只有原核运行到IDLE后外层才释放同票。
 */
typedef struct {
    AppInterfaceEngineeringPortResult (*BeginOrdinaryRestore)(
        void *context, const AppInterfaceEngineeringActivity *activity,
        const SafetyRuntimeAction *action, uint64_t issued_at_ms,
        uint64_t deadline_ms);
    AppInterfaceEngineeringPortResult (*PollOrdinaryRestore)(
        void *context, const AppInterfaceEngineeringActivity *activity,
        const SafetyRuntimeAction *action, uint64_t now_ms,
        AppInterfaceRestoreReceipt *out_receipt);
    AppInterfaceEngineeringPortResult (*BeginCommitRestore)(
        void *context, const AppInterfaceEngineeringActivity *activity,
        const SafetyRuntimeAction *action,
        const AppInterfaceRestoreReceipt *ordinary_receipt);
    AppInterfaceEngineeringPortResult (*PollCommitRestore)(
        void *context, const AppInterfaceEngineeringActivity *activity,
        const SafetyRuntimeAction *action, uint64_t now_ms,
        AppInterfaceRestoreReceipt *out_receipt);
    AppInterfaceEngineeringPortResult (*ReadReceipt)(
        void *context, const AppInterfaceEngineeringActivity *activity,
        const SafetyRuntimeAction *action, AppInterfaceRestoreReceiptStage stage,
        AppInterfaceRestoreReceipt *out_receipt);
} AppInterfaceRestoreOps;

typedef struct {
    uint32_t maximum_motion_age_ms;
    uint32_t maximum_motion_span_ms;
    uint32_t maximum_receipt_age_ms;
    uint32_t gstat_reject_mask;
    uint32_t drv_status_reject_mask;
    uint32_t rampstat_reject_mask;
    uint8_t diagnostic_masks_approved;
} AppInterfaceRestoreContract;

typedef struct {
    AppInterfaceSensorPortContext *sensor_port;
    AppInterfaceEngineeringPortResult (*CheckActivity)(
        void *context, const AppInterfaceEngineeringActivity *activity);
    void *activity_context;
    AppInterfaceEngineeringClockFn clock_fn;
    void *clock_context;
    AppInterfaceRestoreContract contract;
    const void *restore_authority_owner;
    AppInterfaceRestoreOps ops;
    void *provider_context;
} AppInterfaceRestorePortConfig;

typedef enum {
    APP_INTERFACE_RESTORE_PHASE_NONE = 0,
    APP_INTERFACE_RESTORE_PHASE_STOP_AND_RELEASE,
    APP_INTERFACE_RESTORE_PHASE_BEGIN_ORDINARY,
    APP_INTERFACE_RESTORE_PHASE_ORDINARY,
    APP_INTERFACE_RESTORE_PHASE_BEGIN_COMMIT,
    APP_INTERFACE_RESTORE_PHASE_COMMIT,
    APP_INTERFACE_RESTORE_PHASE_COMPLETED,
    APP_INTERFACE_RESTORE_PHASE_FAILED
} AppInterfaceRestorePhase;

typedef struct {
    AppInterfaceRestorePortConfig config;
    AppInterfaceEngineeringActivity activity;
    SafetyRuntimeAction action;
    AppInterfaceRestoreReceipt ordinary_receipt;
    AppInterfaceRestoreReceipt committed_receipt;
    MotorCtrlMotionObservation last_motion;
    uint64_t issued_at_ms;
    uint64_t deadline_ms;
    uint64_t last_now_ms;
    uint64_t ordinary_started_at_ms;
    uint64_t commit_started_at_ms;
    AppInterfaceEngineeringPortResult first_error;
    /* 实际停机观察/串口交回的底层返回值，保留具体原因供故障归因。 */
    uint32_t last_motor_error;
    SensorSafeResult last_sensor_error;
    AppInterfaceRestorePhase phase;
    uint8_t initialized;
    uint8_t action_present;
    uint8_t uart_release_attempted;
    uint8_t uart_released;
    uint8_t ordinary_attempted;
    uint8_t commit_attempted;
} AppInterfaceRestorePortContext;

/* 缺少真实恢复owner/provider时返回NOT_READY；配置本身没有硬件副作用。 */
AppInterfaceEngineeringPortResult AppInterfaceRestorePort_Prepare(
    AppInterfaceRestorePortContext *context,
    const AppInterfaceRestorePortConfig *config);

AppInterfaceEngineeringPortResult AppInterfaceRestorePort_Begin(
    void *context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action,
    const SafetyRuntimeTickObservation *observation);

AppInterfaceEngineeringPortResult AppInterfaceRestorePort_PollAction(
    void *context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, uint64_t now_ms,
    SafetyRuntimeEvent *out_event);

#ifdef __cplusplus
}
#endif

#endif
#endif
