/*
 * 模块职责：连接工程输出动作、原安全目标计算、真实硬件反馈和原结果owner。
 * 权限边界：只调用显式安全硬件provider，不借普通票、不直接访问BSP。
 */
#ifndef APP_INTERFACE_OUTPUT_PORT_H_
#define APP_INTERFACE_OUTPUT_PORT_H_

#include "app_interface_engineering.h"

#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))

#include "Safety/Public/safety_output_targets.h"

#ifdef __cplusplus
extern "C" {
#endif

#define APP_INTERFACE_OUTPUT_RIGHT_AO UINT32_C(1)
#define APP_INTERFACE_OUTPUT_RIGHT_RELAYS UINT32_C(2)

/* 由真实驱动owner签发并复核，不能拿普通票或目标缓存填充。 */
typedef struct {
    const void *owner;
    uint64_t ticket;
    uint32_t generation;
    uint32_t resource_mask;
} AppInterfaceOutputAuthority;

/* 原结果值链的待提交引用，不复制Safety私有内容或另建结果仓。 */
typedef struct {
    const void *owner;
    uint64_t ticket;
    uint32_t generation;
    uint64_t valid_until_ms;
} AppInterfaceOutputResultReference;

/* Debug投运限值独立于原业务参数；零代次表示尚无非零修正/阻尼合同，不从普通参数范围推断安全限值。 */
typedef struct {
    uint32_t contract_generation;
    int32_t minimum_correction_mA_x1000;
    int32_t maximum_correction_mA_x1000;
    uint32_t maximum_damping_ms;
} AppInterfaceAoProcessLimits;

/* 同代会话的只读投影；绝对期限必须来自原待决动作，不能在Poll时重置。 */
typedef struct {
    SafetyOutputTargetsInput targets;
    SafetyFixedFrequencyConfig fixed_frequency;
    int32_t ao_correction_mA_x1000;
    uint32_t ao_damping_ms;
    AppInterfaceAoProcessLimits ao_process_limits;
    uint32_t relay_stable_ms;
    uint32_t maximum_feedback_age_ms;
    uint64_t action_started_ms;
    uint64_t action_deadline_ms;
} AppInterfaceOutputPlan;

/* 端口结果与原始底层错误分开保留，不能把驱动错误重写成成功。 */
typedef struct {
    AppInterfaceEngineeringPortResult result;
    uint32_t raw_error;
} AppInterfaceOutputIoResult;

/* 写入或采集必须绑定当前活动、动作和真实硬件授权代次。 */
typedef struct {
    uint32_t activity_generation;
    uint32_t authority_generation;
    uint32_t action_id;
    uint64_t captured_at_ms;
    uint64_t sample_sequence;
} AppInterfaceOutputFact;

/*
 * 本动作成功写入、动作后新AD5421完整诊断及已资格化输出路径分别记录。
 * written_current仅表示实际成功提交给DAC的请求值，不表示端子实测。
 * confirmed_current只有terminal_measurement_valid=1时才可解释为实测；
 * 内置诊断路线不要求新增ADC，也不从目标/READFAULT单个位伪造电流测量。
 */
typedef struct {
    AppInterfaceOutputFact fact;
    uint32_t fault_register;
    uint32_t fault_flags;
    uint32_t control_readback;
    uint32_t confirmed_current_mA_x1000;
    uint32_t written_current_mA_x1000;
    uint8_t current_write_confirmed;
    uint8_t terminal_measurement_valid;
    uint8_t diagnostics_complete;
    uint8_t control_verified;
    uint8_t protection_1s_verified;
    uint8_t output_path_confirmed;
} AppInterfaceOutputAoFeedback;

/* 来自四路NC/NO实物输入；不允许用线圈命令或普通已关闭服务缓存代替。 */
typedef struct {
    AppInterfaceOutputFact fact;
    uint32_t nc_high_mask;
    uint32_t no_high_mask;
    uint32_t available_mask;
} AppInterfaceOutputRelayFeedback;

/* 只能由原结果owner读回当前RAM发布；generation是该owner的真实当前代次。 */
typedef struct {
    uint8_t valid;
    int32_t position_01mm;
    uint32_t frequency_hz_x1000;
    uint32_t sample_counter;
    uint32_t generation;
    uint32_t action_id;
    uint32_t activity_generation;
    AppInterfaceOutputResultReference reference;
    /* 原生结果来源身份，独立于结果owner自身代次。 */
    uint64_t session_id;
    uint64_t captured_at_ms;
    uint64_t valid_until_ms;
    uint32_t source_param_generation;
    uint32_t safety_config_generation;
    uint32_t coordinate_generation;
} AppInterfaceOutputCommittedResult;

/*
 * 所有入口属于同一应用线程，不得重入；每个指针只在调用期间有效。
 * RevokeResult/PrepareResult/CommitResult必须复用原结果owner及值链：
 * 前者只撤销RAM发布与预备引用，不得暗中访问硬件；Prepare不得发布有效结果；
 * Commit必须重新核验同一引用、活动和有效期，不能从action位置自行造结果。
 * CaptureAuthority/CheckAuthority必须验证真实安全硬件owner已持有AO/四路DO，
 * 不能调用普通访问登记，也不能把工程活动票直接当成硬件授权。
 * Write/Read只执行有界单次操作；返回OK仍须提供匹配且真实的新事实。
 */
typedef struct {
    AppInterfaceEngineeringClockFn Clock;
    AppInterfaceOutputIoResult (*CapturePlan)(
        void *context, const AppInterfaceEngineeringActivity *activity,
        const SafetyRuntimeAction *action, AppInterfaceOutputPlan *out_plan);
    AppInterfaceOutputIoResult (*CaptureAuthority)(
        void *context, const AppInterfaceEngineeringActivity *activity,
        const SafetyRuntimeAction *action, uint32_t required_resources,
        AppInterfaceOutputAuthority *out_authority);
    AppInterfaceOutputIoResult (*CheckAuthority)(
        void *context, const AppInterfaceEngineeringActivity *activity,
        const SafetyRuntimeAction *action, const AppInterfaceOutputAuthority *authority);
    AppInterfaceOutputIoResult (*RevokeResult)(
        void *context, const AppInterfaceEngineeringActivity *activity,
        const SafetyRuntimeAction *action);
    AppInterfaceOutputIoResult (*PrepareResult)(
        void *context, const AppInterfaceEngineeringActivity *activity,
        const SafetyRuntimeAction *action, const SafetyRuntimeTickObservation *observation,
        AppInterfaceOutputResultReference *out_reference);
    AppInterfaceOutputIoResult (*CommitResult)(
        void *context, const AppInterfaceEngineeringActivity *activity,
        const SafetyRuntimeAction *action, const AppInterfaceOutputResultReference *reference,
        uint64_t confirmed_at_ms);
    AppInterfaceOutputIoResult (*WriteAo)(
        void *context, const AppInterfaceEngineeringActivity *activity,
        const SafetyRuntimeAction *action, const AppInterfaceOutputAuthority *authority,
        uint32_t current_mA_x1000, AppInterfaceOutputFact *out_applied);
    AppInterfaceOutputIoResult (*WriteRelays)(
        void *context, const AppInterfaceEngineeringActivity *activity,
        const SafetyRuntimeAction *action, const AppInterfaceOutputAuthority *authority,
        const SafetyOutputTargets *targets, AppInterfaceOutputFact *out_applied);
    AppInterfaceOutputIoResult (*ReadAoFeedback)(
        void *context, const AppInterfaceEngineeringActivity *activity,
        const SafetyRuntimeAction *action, const AppInterfaceOutputAuthority *authority,
        AppInterfaceOutputAoFeedback *out_feedback);
    AppInterfaceOutputIoResult (*ReadRelayFeedback)(
        void *context, const AppInterfaceEngineeringActivity *activity,
        const SafetyRuntimeAction *action, const AppInterfaceOutputAuthority *authority,
        AppInterfaceOutputRelayFeedback *out_feedback);
    /*
     * 可选的纯RAM查询：原owner必须核验当前发布、原提交引用、活动及输出资格，
     * 并拒绝失效、故障或owner换代；generation须等于reference.generation。
     * 不得从action造结果，不访问硬件、不修改发布或恢复；Clock同样只读RAM。
     * 原预备票已被Commit消费时，按原已提交事务读回，不能重新消费预备票。
     */
    AppInterfaceOutputIoResult (*ReadCommittedResult)(
        void *context, const AppInterfaceEngineeringActivity *activity,
        const SafetyRuntimeAction *action, const AppInterfaceOutputAuthority *authority,
        const AppInterfaceOutputResultReference *reference, uint64_t now_ms,
        AppInterfaceOutputCommittedResult *out_result);
    /* 同一资源owner，维护使用独立范围和截止。 */
    AppInterfaceOutputIoResult (*MaintainAo)(
        void *context, const AppInterfaceEngineeringActivity *activity,
        uint64_t now_ms);
} AppInterfaceOutputPortOps;

typedef enum {
    APP_INTERFACE_OUTPUT_STAGE_NONE = 0,
    APP_INTERFACE_OUTPUT_STAGE_CONTEXT,
    APP_INTERFACE_OUTPUT_STAGE_CLOCK,
    APP_INTERFACE_OUTPUT_STAGE_REVOKE,
    APP_INTERFACE_OUTPUT_STAGE_PLAN,
    APP_INTERFACE_OUTPUT_STAGE_AO_CONTRACT,
    APP_INTERFACE_OUTPUT_STAGE_TARGETS,
    APP_INTERFACE_OUTPUT_STAGE_RESULT,
    APP_INTERFACE_OUTPUT_STAGE_AUTHORITY,
    APP_INTERFACE_OUTPUT_STAGE_AO_WRITE,
    APP_INTERFACE_OUTPUT_STAGE_RELAY_WRITE,
    APP_INTERFACE_OUTPUT_STAGE_AO_FEEDBACK,
    APP_INTERFACE_OUTPUT_STAGE_RELAY_FEEDBACK,
    APP_INTERFACE_OUTPUT_STAGE_DEADLINE,
    APP_INTERFACE_OUTPUT_STAGE_COMMIT
} AppInterfaceOutputStage;

typedef struct {
    uint32_t action_id;
    uint32_t activity_generation;
    uint32_t authority_generation;
    uint64_t outputs_confirmed_at_ms;
    uint8_t complete;
} AppInterfaceOutputCompletion;

typedef struct {
    AppInterfaceOutputStage stage;
    AppInterfaceOutputIoResult io;
    AppInterfaceOutputStage first_failure_stage;
    AppInterfaceOutputIoResult first_failure_io;
    AppInterfaceOutputIoResult ao_write_io;
    AppInterfaceOutputIoResult relay_write_io;
    SafetyOutputTargetsStatus target_status;
    AppInterfaceOutputAoFeedback ao_feedback;
    SafetyOutputRelayFeedback relay_feedback;
    uint32_t revoke_raw_error;
    uint32_t process_current_before_correction_mA_x1000;
    uint32_t process_current_target_mA_x1000;
    uint32_t ao_process_contract_generation;
    uint8_t process_damping_applied;
    uint64_t deadline_ms;
    uint8_t active;
    uint8_t failed;
    uint8_t authority_lost;
    uint8_t result_revoked;
    AppInterfaceOutputIoResult maintenance_io;
} AppInterfaceOutputReadback;

/* 交接与输出动作共用的纯预检，不授硬件权。 */
uint8_t AppInterfaceOutputPort_AoProcessConfigValid(
    const AppInterfaceAoProcessLimits *limits, int32_t correction_mA_x1000, uint32_t damping_ms);

uint8_t AppInterfaceOutputPort_Bind(const AppInterfaceOutputPortOps *ops, void *context);

AppInterfaceOutputIoResult AppInterfaceOutputPort_MaintainAo(
    void *context, const AppInterfaceEngineeringActivity *activity, uint64_t now_ms);

/* 立即屏蔽旧发布/提交，随后只调用原owner的RAM撤销；失败保留真实raw_error。 */
AppInterfaceOutputIoResult AppInterfaceOutputPort_InvalidateResult(
    void *context, const AppInterfaceEngineeringActivity *activity);

/* 兼容工程OutputBegin；只接RESULT_PUBLISH/RESULT_INVALIDATE。 */
AppInterfaceEngineeringPortResult AppInterfaceOutputPort_Begin(
    void *context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, const SafetyRuntimeTickObservation *observation);

/* 只取原核真实TRIP窗口后转WithWindow；无可表示窗口时返回NOT_READY。 */
AppInterfaceEngineeringPortResult AppInterfaceOutputPort_TripBegin(
    void *context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, const SafetyRuntimeTickObservation *observation);

/* 原核TRIP绝对窗口；与当前原核窗口及CapturePlan完全匹配，仅提交输出子动作。 */
AppInterfaceEngineeringPortResult AppInterfaceOutputPort_TripBeginWithWindow(
    void *context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, const SafetyRuntimeTickObservation *observation,
    uint64_t issued_at_ms, uint64_t deadline_ms);

/* SENSOR_START及未提交START后的SENSOR_STOP复用UNREADY输出，再聚合同号传感器事实；不代表协议完成。 */
AppInterfaceEngineeringPortResult AppInterfaceOutputPort_BeginUnready(
    void *context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, const SafetyRuntimeTickObservation *observation);

/* 只返回输出子事实；绝不能单独变成TRIP/SENSOR_START总成功回执。 */
AppInterfaceEngineeringPortResult AppInterfaceOutputPort_PollOutputs(
    void *context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, uint64_t now_ms,
    AppInterfaceOutputCompletion *out_completion);

AppInterfaceEngineeringPortResult AppInterfaceOutputPort_PollAction(
    void *context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, uint64_t now_ms, SafetyRuntimeEvent *out_event);

uint8_t AppInterfaceOutputPort_Readback(AppInterfaceOutputReadback *out_readback);

/* 只查询原owner当前发布；缺真实只读依赖或资格时返回NOT_READY且清零。 */
AppInterfaceEngineeringPortResult AppInterfaceOutputPort_ReadCommittedResult(
    AppInterfaceOutputCommittedResult *out_result);

#ifdef __cplusplus
}
#endif

#endif
#endif
