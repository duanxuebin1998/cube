#ifndef RELAY_OUTPUT_H_
/* RELAY_OUTPUT_H_ 是本头文件的包含保护标记；首次展开后置位，防止重复包含造成类型或接口重复定义。 */
#define RELAY_OUTPUT_H_

#include <stdint.h>
#include "system_parameter.h"

/* 普通反馈与独立Debug复用同一250ms工程稳定阈值；Q02仍待实测，本值不授予触点实物资格。 */
#define RELAY_OUTPUT_FEEDBACK_STABLE_MS (250U)

/* 继电器物理输出通道索引；零基序号同时用于 GPIO 映射表和四路运行态数组。 */
typedef enum {
    /* 继电器物理输出通道的零基索引。 */
    RELAY_OUTPUT_1 = 0U, /* 第 1 路继电器输出。 */
    RELAY_OUTPUT_2, /* 第 2 路继电器输出。 */
    RELAY_OUTPUT_3, /* 第 3 路继电器输出。 */
    RELAY_OUTPUT_4, /* 第 4 路继电器输出。 */
    RELAY_OUTPUT_COUNT = RELAY_ALARM_CHANNEL_COUNT /* 继电器输出通道总数，必须等于报警通道总数。 */
} RelayOutputChannel;

/**
 * @brief 初始化普通继电器运行态并释放四路输出；服务登记被拒绝时不修改状态或 GPIO。
 */
void RelayOutput_Init(void);

/* 触点监督只发布实际采样与确认状态，不把线圈命令当作物理反馈。 */
typedef struct {
    uint32_t sample_tick;
    uint8_t monitored_mask;
    uint8_t confirmed_mask;
    uint8_t fault_mask;
    /* 对应 V2 的 KI 释放指示和 ZT 吸合指示。 */
    uint8_t nc_high_mask;
    uint8_t no_high_mask;
    uint8_t command_mask;
} RelayOutputFeedbackSnapshot;

/* 新测量/运动前只读检查；STATE_SWITCH表示暂未就绪、本次不启动，真实锁存返回触点故障码。 */
uint32_t RelayOutput_CheckMeasurementStart(void);

/* 普通测量线程保留当前命令等待反馈；有界且可被新命令/交接打断，不执行硬件动作。 */
uint32_t RelayOutput_WaitMeasurementStart(void);

/* TIM4 每 250 ms 调用。仅 V2 采样 KI 与 ZT、有界过滤和故障锁存，不等待、不打印。 */
void RelayOutput_PollFeedbackFromTim4Isr(void);


/* 复制诊断快照；只说明最近GPIO观察，不能作为安全会话或物理接管凭证。 */
void RelayOutput_GetFeedbackSnapshot(RelayOutputFeedbackSnapshot *snapshot);

/* 当前输出命令和触点观察的只读投影，不授予运行或动作权限。 */
typedef struct {
    uint8_t available;
    uint8_t safety_owner;
    uint8_t enabled_mask;
    uint8_t command_known_mask;
    uint8_t command_mask;
    uint8_t monitored_mask;
    uint8_t confirmed_mask;
    uint8_t fault_mask;
    uint8_t alarm_mask;
    uint8_t alarm_inhibited;
    uint8_t invalid_mask;
} RelayOutputPresentation;

void RelayOutput_ReadPresentation(RelayOutputPresentation *snapshot);



/**
 * @brief 请求清除四路继电器锁存报警。
 * @note 请求由普通继电器更新周期消费，不写入参数存储；普通输出关闭后拒绝新请求。
 */
void RelayOutput_RequestClearAllLatchedAlarms(void);

/**
 * @brief 根据最新测量值、故障和报警配置刷新四路继电器输出。
 *
 * 完整计算继电器输出状态；当前由 TIM4 中断直接调用。
 * 整次计算、状态发布及四路写入持有服务登记；关闭后拒绝新处理，旧处理归还前不算排空。
 */
void RelayOutput_Update(void);

/**
 * @brief 直接设置指定继电器输出通道的物理输出状态。
 * @note 同样受普通服务登记约束，不能绕过关闭或在途互斥；不授予安全输出权限。
 * @param channel 继电器通道。
 * @param active 非 0 表示吸合，0 表示释放。
 */
void RelayOutput_SetChannel(RelayOutputChannel channel, uint8_t active);

/**
 * @brief 获取四路继电器当前输出状态位图。
 * @return bit0~bit3 分别表示 1~4 路继电器吸合状态。
 */
uint8_t RelayOutput_GetStateMask(void);

/**
 * @brief 复制指定通道的继电器报警运行态快照。
 *
 * @param channel 零基通道号。合法范围为 0～3，用于选择四路继电器配置、运行态、锁存命令和物理输出。
 * @return 成功时返回指向复制指定通道的继电器报警运行态快照的指针；输入非法或未找到匹配项时返回 NULL。
 */
const volatile RelayAlarmRuntimeState *RelayOutput_GetRuntimeState(uint32_t channel);


#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
#include "../Safety/Internal/Port/safety_board_output_io.h"
uint32_t RelayOutput_SafetyPrepare(const SafetyBoardOutputIoOps *ops);
uint32_t RelayOutput_SafetyWriteMask(const SafetyBoardOutputIoRequest *request,
    uint32_t participating_mask, uint32_t coil_high_mask, uint64_t *out_applied_at_ms);
uint32_t RelayOutput_SafetyReadFeedback(const SafetyBoardOutputIoRequest *request,
    uint32_t participating_mask, SafetyBoardRelayObservation *out_feedback);
#endif

#endif /* RELAY_OUTPUT_H_头文件保护结束。 */
