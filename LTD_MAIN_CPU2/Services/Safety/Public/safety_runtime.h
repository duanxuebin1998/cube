/*
 * 模块职责：定义界位安全测量运行核的状态、事件和有界动作值对象。
 * 分层边界：公开调用方值对象及纯值运行接口，不授予调度、硬件或产品准入权限。
 * 调度约束：每次调用只消费一个事件并最多产生一个需要回执的动作。
 */
#ifndef SAFETY_RUNTIME_H_
#define SAFETY_RUNTIME_H_

#include <stdint.h>

#include "safety_fixed_frequency.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 运行核调用结果；故障锁定不是接口调用失败。 */
typedef enum {
    SAFETY_RUNTIME_RESULT_OK = 0,
    SAFETY_RUNTIME_RESULT_FAULT_LOCKED,
    SAFETY_RUNTIME_RESULT_INVALID_ARGUMENT
} SafetyRuntimeResult;

/* 界位安全测量对外可观察的生命周期状态。 */
typedef enum {
    SAFETY_RUNTIME_STATE_IDLE = 0,
    SAFETY_RUNTIME_STATE_ENTERING,
    SAFETY_RUNTIME_STATE_SEARCHING,
    SAFETY_RUNTIME_STATE_TRACKING,
    SAFETY_RUNTIME_STATE_EXITING,
    SAFETY_RUNTIME_STATE_FAULT_LOCKED,
    SAFETY_RUNTIME_STATE_STOPPING_FOR_REVERSAL,
    SAFETY_RUNTIME_STATE_STOPPING_FOR_STABILITY
} SafetyRuntimeState;

/* 调用方每次 Tick 最多提交一种已经归一化的运行事件。 */
typedef enum {
    SAFETY_RUNTIME_EVENT_NONE = 0,
    SAFETY_RUNTIME_EVENT_START_ACCEPTED,
    SAFETY_RUNTIME_EVENT_SAMPLE_READY,
    SAFETY_RUNTIME_EVENT_ACTION_COMPLETED,
    SAFETY_RUNTIME_EVENT_CANCEL,
    SAFETY_RUNTIME_EVENT_RESTORE_COMMITTED,
    SAFETY_RUNTIME_EVENT_EXTERNAL_FAULT
} SafetyRuntimeEventType;

/* 端口动作回执状态；零值表示调用方尚未填写，不能被解释为成功。 */
typedef enum {
    SAFETY_RUNTIME_PORT_STATUS_UNSPECIFIED = 0,
    SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED,
    SAFETY_RUNTIME_PORT_STATUS_FAILED,
    SAFETY_RUNTIME_PORT_STATUS_UNKNOWN
} SafetyRuntimePortStatus;

/* 运行核输出给受控端口的动作类型。 */
typedef enum {
    SAFETY_RUNTIME_ACTION_NONE = 0,
    SAFETY_RUNTIME_ACTION_SENSOR_START,
    SAFETY_RUNTIME_ACTION_MOTION_MOVE,
    SAFETY_RUNTIME_ACTION_MOTION_STOP,
    SAFETY_RUNTIME_ACTION_RESULT_PUBLISH,
    SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE,
    SAFETY_RUNTIME_ACTION_SENSOR_STOP,
    SAFETY_RUNTIME_ACTION_RESTORE_READY,
    SAFETY_RUNTIME_ACTION_TRIP
} SafetyRuntimeActionType;

/* 首个故障原因在故障锁定期间保持，便于外层形成可追溯诊断。 */
typedef enum {
    SAFETY_RUNTIME_FAULT_NONE = 0,
    SAFETY_RUNTIME_FAULT_INVALID_STATE,
    SAFETY_RUNTIME_FAULT_INVALID_EVENT,
    SAFETY_RUNTIME_FAULT_INVALID_CONFIG,
    SAFETY_RUNTIME_FAULT_INVALID_SAMPLE,
    SAFETY_RUNTIME_FAULT_CONTROL_FAILURE,
    SAFETY_RUNTIME_FAULT_ACTION_TIMEOUT,
    SAFETY_RUNTIME_FAULT_SAMPLE_TIMEOUT,
    SAFETY_RUNTIME_FAULT_RESULT_TIMEOUT,
    SAFETY_RUNTIME_FAULT_TIME_ROLLBACK,
    SAFETY_RUNTIME_FAULT_ACTION_MISMATCH,
    SAFETY_RUNTIME_FAULT_ACTION_ID_EXHAUSTED,
    SAFETY_RUNTIME_FAULT_MOTION_FACT_INVALID,
    SAFETY_RUNTIME_FAULT_POSITION_LIMIT,
    SAFETY_RUNTIME_FAULT_PORT_FAILED,
    SAFETY_RUNTIME_FAULT_PORT_UNKNOWN,
    SAFETY_RUNTIME_FAULT_EXTERNAL,
    SAFETY_RUNTIME_FAULT_DEADLINE_OVERFLOW
} SafetyRuntimeFaultReason;

/* 停机动作的内部目的，用于区分两类控制屏障和正常取消。 */
typedef enum {
    SAFETY_RUNTIME_STOP_PURPOSE_NONE = 0,
    SAFETY_RUNTIME_STOP_PURPOSE_CONTROL_REVERSAL,
    SAFETY_RUNTIME_STOP_PURPOSE_CANCEL,
    SAFETY_RUNTIME_STOP_PURPOSE_CONTROL_STABILITY
} SafetyRuntimeStopPurpose;

/* 启动时由已提交参数生成并冻结到会话内的运行配置。 */
typedef struct {
    SafetyFixedFrequencyConfig fixed_frequency;
    uint32_t action_timeout_ms;
    uint32_t sample_timeout_ms;
    uint32_t result_timeout_ms;
    uint32_t maximum_sample_age_ms;
    /* 相邻新样本允许的最大计数增量；重复计数由运行核忽略。 */
    uint32_t maximum_sample_counter_delta;
    int32_t minimum_position_01mm;
    int32_t maximum_position_01mm;
} SafetyRuntimeConfig;

/* 已由安全通信和位置端口完成一致性检查的组合样本。 */
typedef struct {
    uint32_t frequency_hz_x1000;
    uint32_t sample_counter;
    uint32_t data_age_ms;
    int32_t position_01mm;
    uint8_t quality_ok;
} SafetyRuntimeSample;

/* 单次 Tick 输入；未被事件类型使用的字段必须由调用方置零。 */
typedef struct {
    SafetyRuntimeEventType type;
    uint64_t now_ms;
    SafetyRuntimeConfig start_config;
    SafetyRuntimeSample sample;
    uint32_t action_id;
    SafetyRuntimeActionType action_type;
    SafetyRuntimePortStatus port_status;
    uint32_t external_fault_code;
    /* MOVE/STOP 成功回执必须携带本次动作应用证据和随后采集的实际状态。 */
    SafetyFixedFrequencyDirection confirmed_motion_direction;
    uint32_t confirmed_motion_speed_x100;
    uint64_t motion_action_applied_at_ms;
    uint64_t motion_fact_captured_at_ms;
    uint8_t motion_action_applied_valid;
    uint8_t motion_fact_valid;
} SafetyRuntimeEvent;

/* 单次 Tick 输出；type 为 NONE 时其余载荷不得解释为新命令。 */
typedef struct {
    SafetyRuntimeActionType type;
    uint32_t action_id;
    SafetyFixedFrequencyDirection direction;
    uint32_t speed_x100;
    uint32_t frequency_hz_x1000;
    uint32_t sample_counter;
    int32_t position_01mm;
    SafetyRuntimeFaultReason fault_reason;
    uint32_t external_fault_code;
} SafetyRuntimeAction;

/*
 * 单次运行核调用的真实定频转换观测；零值表示本轮未执行并提交算法转换。
 * 该对象只传递值级证据，不授予结果发布、门控或产品准入权限。
 */
typedef struct {
    SafetyFixedFrequencyTransition transition;
    uint32_t transition_valid;
    uint32_t reserved_zero;
} SafetyRuntimeTickObservation;

/* 调用方按安全测量会话独立保存的完整 POD 运行状态。 */
typedef struct {
    SafetyRuntimeConfig config;
    SafetyFixedFrequencyState fixed_frequency_state;
    SafetyRuntimeState state;
    SafetyRuntimeFaultReason fault_reason;
    SafetyRuntimeActionType pending_action;
    SafetyFixedFrequencyDirection motion_direction;
    SafetyFixedFrequencyDirection pending_direction;
    SafetyRuntimeStopPurpose stop_purpose;
    uint64_t last_now_ms;
    uint64_t pending_started_ms;
    uint64_t pending_deadline_ms;
    uint64_t sample_wait_started_ms;
    uint64_t last_sample_origin_ms;
    uint64_t sample_deadline_ms;
    uint64_t result_search_started_ms;
    uint64_t result_deadline_ms;
    uint64_t sample_barrier_time_ms;
    uint32_t last_action_id;
    uint32_t pending_action_id;
    uint32_t pending_timeout_ms;
    uint32_t pending_speed_x100;
    uint32_t last_observed_sample_counter;
    uint32_t sample_barrier_counter;
    uint32_t external_fault_code;
    uint32_t frozen_config_crc32c;
    /* 普通动作编号采用反码冗余；运行元数据另用规范化 CRC32C 封印。 */
    uint32_t last_action_id_inverse;
    uint32_t runtime_state_crc32c;
    uint8_t time_initialized;
    uint8_t config_valid;
    uint8_t sensor_active;
    uint8_t result_published;
    /* 发布动作发出后保持，直到失效回执或复合 TRIP 动作清除。 */
    uint8_t result_invalidation_required;
    uint8_t cancel_requested;
    uint8_t sample_observed;
    uint8_t sample_barrier_valid;
} SafetyRuntime;

/*
 * 函数用途：把调用方提供的运行状态初始化为空闲且无历史动作的安全初态。
 * 调用场景：系统启动或完成受控复位后，在首次 Tick 前调用。
 * 关键约束：只写调用方对象，不访问全局状态，不执行任何外部动作。
 */
SafetyRuntimeResult SafetyRuntime_Init(SafetyRuntime *runtime);

/*
 * 函数用途：消费一个归一化事件并计算下一运行状态和至多一个端口动作。
 * 调用场景：安全测量调度器每轮以单调毫秒时基调用，并执行返回的编号动作。
 * 关键约束：只有 current_runtime 与 next_runtime 可精确同址；二者部分重叠或其余任意对象重叠时，在首次内容读写前返回 INVALID_ARGUMENT 且不修改任何对象。函数不保留任何传入指针。
 */
SafetyRuntimeResult SafetyRuntime_Tick(
    const SafetyRuntime *current_runtime,
    const SafetyRuntimeEvent *event,
    SafetyRuntime *next_runtime,
    SafetyRuntimeAction *action);

/*
 * 函数用途：执行一次运行核 Tick，并返回同一调用栈内实际提交的定频转换观测。
 * 调用场景：唯一运行状态 owner 需要把真实算法转换绑定到后续稳定结果链时调用。
 * 关键约束：out_observation 必须非空并与其余四个对象完全独立；仅 current_runtime 与 next_runtime 可精确同址。
 *           前置拒绝保持全部对象；通过前置检查后，无算法提交、重复样本或运行失败返回全零观测。
 */
SafetyRuntimeResult SafetyRuntime_TickObserved(
    const SafetyRuntime *current_runtime,
    const SafetyRuntimeEvent *event,
    SafetyRuntime *next_runtime,
    SafetyRuntimeAction *action,
    SafetyRuntimeTickObservation *out_observation);

#if (((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))) || \
    (defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1))
/*
 * 函数用途：在可信端口证明当前START/MOVE尚未尝试提交时，消费一次取消并撤销该待决动作。
 * 调用场景：独立Debug调度器持有原活动，传入同一待决编号和规范CANCEL事件。
 * 关键约束：不是完成回执；旧编号不复用。START撤销后仍请求真实停流/静默，不伪造sensor_active，
 *           MOVE撤销后沿原取消链停止旧运动。明确提交成功的MOVE可用下方专用停止入口；不确定动作仍用原TickObserved保留义务。
 */
SafetyRuntimeResult SafetyRuntime_TickCancelUnsubmittedObserved(
    const SafetyRuntime *current_runtime,
    const SafetyRuntimeEvent *event,
    SafetyRuntime *next_runtime,
    SafetyRuntimeAction *action,
    SafetyRuntimeTickObservation *out_observation,
    uint32_t unsubmitted_action_id);
/*
 * 函数用途：凭同票同号MOVE提交成功记录，取消时直接请求真实STOP，不等待目标速度确认。
 * 调用场景：独立Debug调度器消费规范CANCEL；仅原真实端口可以提供该提交事实。
 * 关键约束：新STOP沿用原MOVE预算起点和截止；不造MOVE完成、不改已确认方向、旧编号不复用。
 *           只有真实STOP回执才能结清运动义务；提交不确定不能调用此入口。
 */
SafetyRuntimeResult SafetyRuntime_TickCancelSubmittedMotionObserved(
    const SafetyRuntime *current_runtime,
    const SafetyRuntimeEvent *event,
    SafetyRuntime *next_runtime,
    SafetyRuntimeAction *action,
    SafetyRuntimeTickObservation *out_observation,
    uint32_t submitted_motion_action_id);
#endif

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_RUNTIME_H_ */
