/*
 * 模块职责：定义安全界位电流换算和目标选择的纯值接口。
 * 数据边界：只消费调用方冻结的整数值，不读取参数仓、结果端口或硬件。
 * 权限边界：计算成功不授予正常输出许可，不证明实际电流或生产准入。
 */
#ifndef SAFETY_AO_OUTPUT_H_
#define SAFETY_AO_OUTPUT_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 安全电流使用 0.001 mA，避免普通 0.01 mA 截断耗尽整机精度预算。 */
#define SAFETY_AO_OUTPUT_CURRENT_MIN_MA_X1000 4000UL
#define SAFETY_AO_OUTPUT_CURRENT_MAX_MA_X1000 20000UL
#define SAFETY_AO_OUTPUT_FAULT_CURRENT_MA_X1000 22000UL

/*
 * 会话内的电流参与状态，不是持久参数或协议枚举；来源适配器须显式映射原开关。
 * 零值表示尚未确认，不能因对象未初始化就默认为关闭并绕过电流检查。
 * 固定三十二位，避免主机与目标编译器的短枚举选项改变冻结对象布局。
 */
typedef uint32_t SafetyAoParticipation;
#define SAFETY_AO_PARTICIPATION_UNKNOWN UINT32_C(0)
#define SAFETY_AO_PARTICIPATION_DISABLED UINT32_C(1)
#define SAFETY_AO_PARTICIPATION_ENABLED UINT32_C(2)

/* 正常输出固定 4～20 mA，只从同代参数快照取得两个量程端点。 */
typedef struct {
    int32_t range_0_01mm;
    int32_t range_100_01mm;
} SafetyAoOutputConfig;

/* UNKNOWN 不能形成目标；上层须依据受控结果和首故障选择有效状态。 */
typedef enum {
    SAFETY_AO_OUTPUT_MODE_UNKNOWN = 0,
    SAFETY_AO_OUTPUT_MODE_UNREADY,
    SAFETY_AO_OUTPUT_MODE_PROCESS,
    SAFETY_AO_OUTPUT_MODE_FAULT
} SafetyAoOutputMode;

/* 失败输出清零只是无效哨兵，调用方不得把它当成硬件输出命令。 */
typedef enum {
    SAFETY_AO_OUTPUT_RESULT_OK = 0,
    SAFETY_AO_OUTPUT_RESULT_INVALID_ARGUMENT,
    SAFETY_AO_OUTPUT_RESULT_CONFIG_INVALID,
    SAFETY_AO_OUTPUT_RESULT_MODE_INVALID,
    SAFETY_AO_OUTPUT_RESULT_CURRENT_INVALID
} SafetyAoOutputResult;

/*
 * 函数用途：按冻结的 0%/100% 量程换算过程电流，位置单位为 0.1 mm。
 * 调用场景：输出协调层已确认安全结果有效、稳定且身份一致之后。
 * 关键约束：一次线性换算并四舍五入到 0.001 mA；反向量程允许，零跨度拒绝。
 * 精度边界：输入量化以外的算法舍入误差不超过 0.5 微安，不证明整机精度。
 * 别名约束：配置与输出重叠时不读写内容；其它失败清零独立输出。
 */
SafetyAoOutputResult SafetyAoOutput_MapProcess(
    const SafetyAoOutputConfig *config,
    int32_t value_01mm,
    uint32_t *out_current_mA_x1000);

/*
 * 函数用途：从未就绪、正常过程或故障状态选择一个整数电流目标。
 * 调用场景：输出协调层已完成状态优先级和结果许可检查之后。
 * 关键约束：UNREADY 和 FAULT 均固定选 22.0 mA，不接收普通初始电流。
 * 状态边界：输出相同不表示状态相同；本函数不锁存故障或改写运行状态。
 * 实现边界：不实现保持、仿真、修正、阻尼或硬件写入；未知状态失败关闭。
 */
SafetyAoOutputResult SafetyAoOutput_SelectTarget(
    SafetyAoOutputMode mode,
    uint32_t process_current_mA_x1000,
    uint32_t *out_current_mA_x1000);

#ifdef __cplusplus
}
#endif

#endif
