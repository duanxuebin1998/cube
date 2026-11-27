/*
 * 模块职责：对冻结界位和阈值执行四级报警、回差及逻辑触点目标选择。
 * 分层边界：只做整数运算；不读取普通测量、参数仓、GPIO 或锁存清除命令。
 * 权限边界：目标指 COM-NO 正常闭合、报警断开的逻辑要求，不证明线圈或触点已到位。
 */
#ifndef SAFETY_RELAY_OUTPUT_H_
#define SAFETY_RELAY_OUTPUT_H_

#include <stdbool.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif


/*
 * 单路只读计算值，工程单位为 0.1 mm；不是持久化结构，也不是运行授权。
 * 调用方冻结同代参数并完成兼容检查，保留现有 1～7 报警组合。
 */
typedef struct {
    uint32_t digital_source;
    int32_t hh_threshold_01mm;
    int32_t h_threshold_01mm;
    int32_t l_threshold_01mm;
    int32_t ll_threshold_01mm;
    uint32_t hysteresis_01mm;
} SafetyRelayOutputConfig;

/* 仅由已提交的关闭配置映射，普通报警组合仍为 1～7。 */
#define SAFETY_RELAY_OUTPUT_SOURCE_DISABLED UINT32_MAX

/* 内部规范位图：HH/H/L/LL 分别使用位 0/1/2/3，1 表示该级报警成立。 */
#define SAFETY_RELAY_OUTPUT_HH_MASK 1UL
#define SAFETY_RELAY_OUTPUT_H_MASK 2UL
#define SAFETY_RELAY_OUTPUT_L_MASK 4UL
#define SAFETY_RELAY_OUTPUT_LL_MASK 8UL

typedef enum {
    SAFETY_RELAY_OUTPUT_TARGET_INVALID = 0,
    SAFETY_RELAY_OUTPUT_TARGET_CLOSED_NO_ALARM,
    SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM,
    SAFETY_RELAY_OUTPUT_TARGET_DISABLED
} SafetyRelayOutputTarget;

typedef enum {
    SAFETY_RELAY_OUTPUT_MODE_UNKNOWN = 0,
    SAFETY_RELAY_OUTPUT_MODE_UNREADY,
    SAFETY_RELAY_OUTPUT_MODE_PROCESS,
    SAFETY_RELAY_OUTPUT_MODE_FAULT,
    /* 仅用于配置为安全界位的通道；普通域没有可授权的安全界位结果。 */
    SAFETY_RELAY_OUTPUT_MODE_ORDINARY
} SafetyRelayOutputMode;

typedef enum {
    SAFETY_RELAY_OUTPUT_RESULT_OK = 0,
    SAFETY_RELAY_OUTPUT_RESULT_INVALID_ARGUMENT,
    SAFETY_RELAY_OUTPUT_RESULT_CONFIG_INVALID,
    SAFETY_RELAY_OUTPUT_RESULT_STATE_INVALID,
    SAFETY_RELAY_OUTPUT_RESULT_MODE_INVALID
} SafetyRelayOutputResult;

typedef struct {
    uint32_t active_mask;
    SafetyRelayOutputTarget target;
} SafetyRelayOutputValue;

/*
 * 函数用途：用本轮有效界位和上轮四级报警位图计算下一轮正常报警。
 * 调用场景：上层已验证结果稳定/新鲜/同身份，以及输出配置的封印之后。
 * 关键约束：上层独占并保护历史位图；新会话或重新就绪时显式从 0 初始化。
 * 失败约束：先拒绝配置/输出别名且不写入；其他失败清空独立输出为 INVALID。
 */
SafetyRelayOutputResult SafetyRelayOutput_Evaluate(
    const SafetyRelayOutputConfig *config,
    int32_t value_01mm,
    uint32_t previous_active_mask,
    SafetyRelayOutputValue *out_value);

/*
 * 函数用途：选择安全界位来源的逻辑触点，普通域、未就绪和故障均强制常开报警。
 * 调用场景：上层先按首故障优先、结果许可次之完成状态裁决，再选择输出。
 * 关键约束：强制报警不依赖正常结果；未就绪不锁存故障，本函数没有内部状态。
 * 普通边界：不恢复旧来源、不改参数、不接收普通测量值；其他普通来源不调用本函数。
 */
SafetyRelayOutputResult SafetyRelayOutput_SelectTarget(
    SafetyRelayOutputMode mode,
    SafetyRelayOutputTarget process_target,
    SafetyRelayOutputTarget *out_target);

#ifdef __cplusplus
}
#endif

#endif
