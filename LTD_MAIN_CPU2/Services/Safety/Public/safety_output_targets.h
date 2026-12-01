/*
 * 模块职责：把同一已验收界位转换成一组安全 AO 和四路继电器逻辑目标。
 * 依赖边界：仅复用安全纯算法，不读普通参数、结果门或硬件。
 * 权限边界：值对象不是输出许可；不证明四路物理动作同时完成或反馈到位。
 */
#ifndef SAFETY_OUTPUT_TARGETS_H_
#define SAFETY_OUTPUT_TARGETS_H_

#include "safety_ao_output.h"
#include "safety_relay_output.h"

#ifdef __cplusplus
extern "C" {
#endif

#define SAFETY_OUTPUT_TARGETS_RELAY_COUNT 4UL
#define SAFETY_OUTPUT_TARGETS_RELAY_MASK 15UL

typedef enum {
    SAFETY_OUTPUT_TARGETS_MODE_UNKNOWN = 0,
    SAFETY_OUTPUT_TARGETS_MODE_UNREADY,
    SAFETY_OUTPUT_TARGETS_MODE_PROCESS,
    SAFETY_OUTPUT_TARGETS_MODE_FAULT
} SafetyOutputTargetsMode;

/*
 * 只读计算输入，不是第二套业务存储或新会话 ABI。
 * PROCESS 输入须由上层取得同代配置、有效稳定结果和同会话历史位。
 * 所有状态均须明确同会话的 ao_participation；UNREADY/FAULT 不要求可用过程结果。
 */
typedef struct {
    SafetyOutputTargetsMode mode;
    SafetyAoParticipation ao_participation;
    int32_t value_01mm;
    SafetyAoOutputConfig ao;
    SafetyRelayOutputConfig relay[SAFETY_OUTPUT_TARGETS_RELAY_COUNT];
    uint32_t previous_active_mask[SAFETY_OUTPUT_TARGETS_RELAY_COUNT];
} SafetyOutputTargetsInput;

/*
 * 仅成功时按参与状态解释；DISABLED 的电流值为零哨兵，禁止下发电流命令。
 * 四个通道各自携带已禁用或参与目标；全零对象表示失败，不可解释为物理动作。
 */
typedef struct {
    SafetyAoParticipation ao_participation;
    uint32_t current_mA_x1000;
    SafetyRelayOutputValue relay[SAFETY_OUTPUT_TARGETS_RELAY_COUNT];
} SafetyOutputTargets;

typedef enum {
    SAFETY_OUTPUT_TARGETS_RESULT_OK = 0,
    SAFETY_OUTPUT_TARGETS_RESULT_INVALID_ARGUMENT,
    SAFETY_OUTPUT_TARGETS_RESULT_MODE_INVALID,
    SAFETY_OUTPUT_TARGETS_RESULT_AO_INVALID,
    SAFETY_OUTPUT_TARGETS_RESULT_RELAY_INVALID,
    SAFETY_OUTPUT_TARGETS_RESULT_AO_PARTICIPATION_INVALID
} SafetyOutputTargetsCode;

/* relay_channel 为 1～4 或无通道 0；detail 保留对应 AO/继电器的原始结果码。 */
typedef struct {
    SafetyOutputTargetsCode code;
    uint32_t relay_channel;
    uint32_t detail;
} SafetyOutputTargetsStatus;

/* 单次值比较的结论；MATCH 不是动作完成、去抖通过或输出授权。 */
typedef enum {
    SAFETY_OUTPUT_RELAY_FEEDBACK_UNKNOWN = 0,
    SAFETY_OUTPUT_RELAY_FEEDBACK_MATCH,
    SAFETY_OUTPUT_RELAY_FEEDBACK_MISMATCH,
    SAFETY_OUTPUT_RELAY_FEEDBACK_UNAVAILABLE,
    SAFETY_OUTPUT_RELAY_FEEDBACK_INVALID_ARGUMENT,
    SAFETY_OUTPUT_RELAY_FEEDBACK_TARGET_INVALID,
    SAFETY_OUTPUT_RELAY_FEEDBACK_BITS_INVALID
} SafetyOutputRelayFeedbackCode;

/*
 * 低四位按 DO1～DO4 排列；期望电平仅用于核对，不是可直接下发的命令。
 * unavailable_mask 保留缺失通道；mismatch_mask 只比较已取得两路反馈的通道。
 * 输入错误时仅 code 和首个错误通道有意义，全部位图归零，禁止解释为线圈失电命令。
 */
typedef struct {
    SafetyOutputRelayFeedbackCode code;
    uint32_t invalid_target_channel;
    uint32_t expected_coil_high_mask;
    uint32_t expected_nc_high_mask;
    uint32_t expected_no_high_mask;
    uint32_t unavailable_mask;
    uint32_t mismatch_mask;
} SafetyOutputRelayFeedback;

/*
 * 函数用途：计算一组同轮输出目标，不允许只交付前几路成功的结果。
 * 调用场景：输出 owner 已裁决状态、配置及结果许可后；当前只作离线验证。
 * 关键约束：输入/输出由调用方独占，任意重叠在读写内容前拒绝且不改写；
 * 其它失败清空独立输出。成功的结构体复制也不是跨中断原子发布。
 * 状态约束：未就绪和故障时，参与的继电器 COM-NO 断开，参与的 AO 输出 22.0 mA。
 * 关闭边界：已冻结为关闭的输出不计算目标值；不隐式锁存或复位。
 * 普通边界：普通运行不可调用本接口接管 AO；安全来源的普通域兜底仍由原服务负责。
 */
SafetyOutputTargetsStatus SafetyOutputTargets_Build(
    const SafetyOutputTargetsInput *input,
    SafetyOutputTargets *out_targets);

/* 取得参与输出的低四位，未知目标仍保留在掩码内以便后续拒绝。 */
uint32_t SafetyOutputTargets_RelayMask(const SafetyOutputTargets *targets);

/*
 * 函数用途：按 HSI 真值表同时核对参与通道的逻辑目标与 NC/NO 电平，保留缺失及不符通道。
 * 调用场景：离线测试，以及未来安全采集端口取得同轮反馈后的值检查；不读取 GPIO。
 * 关键约束：available_mask 的一位为 1 才表示该通道 NC/NO 都可用；三个输入位图只允许低四位。
 *           COM-NO 断开期望线圈低、NC/NO=(1,0)，闭合期望线圈高、NC/NO=(0,1)。
 * 时间边界：不验证来源、会话、动作身份、采样时刻、去抖或期限；MATCH 不能作为完成回执。
 * 隔离边界：只读目标中的四个 target，不检查 AO 或改变参数/历史；调用方独占输入。
 */
SafetyOutputRelayFeedback SafetyOutputTargets_CheckRelayFeedback(
    const SafetyOutputTargets *targets,
    uint32_t nc_high_mask,
    uint32_t no_high_mask,
    uint32_t available_mask);

#ifdef __cplusplus
}
#endif

#endif
