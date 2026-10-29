/*
 * 模块职责：定义界位安全测量与普通测量可共同复用的定频控制纯算法接口。
 * 分层边界：本模块只处理值计算和稳定状态，不访问全局变量、HAL、日志或硬件。
 * 单位约束：频率统一使用 0.001 Hz，速度统一使用 0.01 m/min。
 */
#ifndef SAFETY_FIXED_FREQUENCY_H_
#define SAFETY_FIXED_FREQUENCY_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 纯算法调用结果。 */
typedef enum {
    SAFETY_FIXED_FREQUENCY_RESULT_OK = 0,
    SAFETY_FIXED_FREQUENCY_RESULT_INVALID_ARGUMENT,
    SAFETY_FIXED_FREQUENCY_RESULT_INVALID_CONFIG,
    SAFETY_FIXED_FREQUENCY_RESULT_INVALID_STATE,
    SAFETY_FIXED_FREQUENCY_RESULT_DUPLICATE_SAMPLE
} SafetyFixedFrequencyResult;

/* 运动方向；停止值同时作为当前无运动和本轮无目标方向。 */
typedef enum {
    SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED = 0,
    SAFETY_FIXED_FREQUENCY_DIRECTION_UP,
    SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN
} SafetyFixedFrequencyDirection;

/* 运行核及定频入口共用方向定义域；只比较值，非法方向不降级为停止。 */
static inline uint8_t SafetyFixedFrequency_IsDirectionValid(
    SafetyFixedFrequencyDirection direction)
{
    return (((direction == SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) ||
        (direction == SAFETY_FIXED_FREQUENCY_DIRECTION_UP) ||
        (direction == SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN)) ? 1U : 0U);
}

/* 本轮需要调用方执行的有界动作。 */
typedef enum {
    SAFETY_FIXED_FREQUENCY_ACTION_NONE = 0,
    SAFETY_FIXED_FREQUENCY_ACTION_STOP,
    SAFETY_FIXED_FREQUENCY_ACTION_MOVE
} SafetyFixedFrequencyAction;

/* 启动时校验并冻结的定频控制参数。 */
typedef struct {
    uint32_t target_frequency_hz_x1000;
    uint32_t deadband_hz_x1000;
    uint32_t min_speed_x100;
    uint32_t max_speed_x100;
    uint32_t error_full_scale_hz_x1000;
    uint32_t stable_sample_count;
} SafetyFixedFrequencyConfig;

/* 每个新鲜组合快照提供的一次算法输入。 */
typedef struct {
    uint32_t current_frequency_hz_x1000;
    uint32_t sample_counter;
    /* 必须填写调用时已经确认的实际运动方向，不得填写尚未执行的目标方向。 */
    SafetyFixedFrequencyDirection active_direction;
} SafetyFixedFrequencyInput;

/* 由调用方按安全测量会话独立保存的算法状态。 */
typedef struct {
    uint32_t last_sample_counter;
    uint32_t stable_sample_count;
    uint8_t sample_seen;
    uint8_t result_valid;
} SafetyFixedFrequencyState;

/* 单步计算结果；ACTION_NONE 时不得解释 requested_speed_x100 为新指令。 */
typedef struct {
    SafetyFixedFrequencyAction action;
    SafetyFixedFrequencyDirection desired_direction;
    uint32_t requested_speed_x100;
    int64_t frequency_error_hz_x1000;
    uint32_t stable_sample_count;
    uint8_t inside_deadband;
    uint8_t result_valid;
} SafetyFixedFrequencyOutput;

/* 单次算法调用的完整输入、前后状态和控制结果绑定。 */
typedef struct {
    SafetyFixedFrequencyState current_state;
    SafetyFixedFrequencyInput input;
    SafetyFixedFrequencyState next_state;
    SafetyFixedFrequencyOutput control;
} SafetyFixedFrequencyTransition;

/*
 * 函数用途：校验定频目标、死区、速度比例和稳定样本参数是否自洽。
 * 调用场景：安全参数快照建立后、启动任何界位运动之前调用。
 * 关键约束：只校验纯算法约束；传感器量程和电机硬件上限仍由上层快照校验。
 */
SafetyFixedFrequencyResult SafetyFixedFrequency_ValidateConfig(
    const SafetyFixedFrequencyConfig *config);

/*
 * 函数用途：把一个会话的稳定计数和样本去重状态恢复到安全初态。
 * 调用场景：首次启动、正常退出或故障清场完成后调用。
 * 关键约束：只写调用方提供的状态对象，不访问全局状态，也不执行停机动作。
 */
SafetyFixedFrequencyResult SafetyFixedFrequency_InitState(
    SafetyFixedFrequencyState *state);

/*
 * 函数用途：复核一份已观测转换是否等于方式 5 规范算法对其前态和输入的唯一结果。
 * 调用场景：唯一状态 owner 生成转换后，纯消费者在绑定结果或解释动作前调用。
 * 关键约束：复用 Step 的同一内部计算实现但不提交状态；返回 1 只证明值级规范一致，
 *           不证明转换来源、调用时序、一次性消费或产品 authority。
 */
uint8_t SafetyFixedFrequency_TransitionIsCanonical(
    const SafetyFixedFrequencyConfig *config,
    const SafetyFixedFrequencyTransition *transition);

/*
 * 函数用途：消费一个新鲜频率样本并原子给出完整状态转换和单步动作。
 * 调用场景：安全或普通定频流程在完成快照一致性、时序和运动保护检查后调用。
 * 关键约束：transition 与任一非空输入重叠时，在首次内容访问和输出写入前
 *           返回并保持全部对象；对象独立后的失败清零非空输出，
 *           仅成功时发布完整转换。
 */
SafetyFixedFrequencyResult SafetyFixedFrequency_Step(
    const SafetyFixedFrequencyConfig *config,
    const SafetyFixedFrequencyInput *input,
    const SafetyFixedFrequencyState *current_state,
    SafetyFixedFrequencyTransition *transition);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_FIXED_FREQUENCY_H_ */
