/*
 * weight.h
 *
 *  Created on: Jan 18, 2025
 *      Author: Duan Xuebin
 */

#ifndef INC_WEIGHT_H_
/* INC_WEIGHT_H_ 是本头文件的包含保护标记；首次展开后置位，防止重复包含造成类型或接口重复定义。 */
#define INC_WEIGHT_H_

#include "AS5145.h"
#include "system_parameter.h"
/* #include "motor_ctrl.h" */

#define IMPACT_WEIGHT_THRESHOLD 4000.0 /* 扭力处理参数：冲击 扭力 阈值。 */
#define WEIGHT_ABSOLUTE_MIN 500 /* 固定绝对重量下限，通用下行保护与探底入口/释放校验共用；非配置参数。 */
typedef enum {
	/* 称重采样经过阈值和状态机判定后的业务状态。 */
	NORMAL, /* 称重处于正常稳定范围。 */ IMPACT, /* 检测到碰撞或瞬时冲击。 */ ZERO, /* 称重结果处于零点判定范围。 */ BOTTOM /* 称重变化满足探底判定条件。 */
} Weight_StateTypeDef;

typedef struct {
	int stable_weight; /* 稳态基准扭力（单位：0.1克） */
	int current_weight; /* 实时采样扭力（不带滤波处理） */
	int empty_weight; /* 空载扭力 */
	int full_weight; /* 满载扭力 */
} Weight_ParamentTypeDef;

extern Weight_ParamentTypeDef weight_parament;

/**
 * @brief 从设备参数加载空载和满载扭力，并初始化扭力通信有效性状态。
 *
 * @return 固定返回 NO_ERROR；当前初始化过程只复制参数并复位运行态，不包含可失败的硬件访问。
 */
uint32_t weight_init(void);
/**
 * @brief 获取空载扭力
 *        延时5秒后，将当前扭力值记录为空载扭力
 *        并通过串口打印空载扭力
 *
 * uint32_t get_stable_weight(void);
 *
 * @return NO_ERROR 表示获取空载扭力已完成；其他值为调用链原样传播的参数、状态、通信、传感器或电机错误码。
 */
uint32_t get_empty_weight(void);
/**
 * @brief 获取满载扭力
 *        延时5秒后，计算当前扭力与空载扭力的差值，作为满载扭力
 *        并通过串口打印满载扭力
 *
 * @return NO_ERROR 表示获取满载扭力已完成；其他值为调用链原样传播的参数、状态、通信、传感器或电机错误码。
 */
uint32_t get_full_weight(void);
/**
 * @brief 零点状态检测（基于扭力）
 *
 * Weight_StateTypeDef determine_weight_status(void);
 *
 * @return ZERO（到达零点）或 NORMAL（未到零点）
 */
Weight_StateTypeDef check_zero_point_status(void);
/**
 * @brief 罐底状态检测（不锁存）。
 * @param status 输出检测状态，检测成功时写入 NORMAL 或 BOTTOM。
 * @return NO_ERROR 表示本次检测有效；其他错误码表示检测链路异常，需要上层停止探底并进入最终报错。
 *
 * 判定方式：
 *  - g_deviceParams.bottom_detect_mode == 0 : 扭力阈值
 *  - g_deviceParams.bottom_detect_mode != 0 : 陀螺仪角度阈值
 *
 * 阈值来源：
 *  - 扭力阈值：g_deviceParams.bottom_weight_threshold
 *  - 角度阈值：g_deviceParams.bottom_angle_threshold
 */
/**
 * @brief 扭力统一碰撞/极限检测
 *        上行: 先判零点阈值，再判变重阈值
 *        下行: 当前重量小于等于固定500，或相对变轻超限，均返回碰撞错误
 *
 * 规则：
 *  1) 碰撞阈值（相对变化）：
 *     - 上行变重阈值 = full_weight * g_deviceParams.weight_upper_limit_ratio / 100
 *     - 下行变轻阈值 = full_weight * g_deviceParams.weight_lower_limit_ratio / 100
 *
 *  2) 零点阈值：g_deviceParams.zero_weight_threshold_ratio（百分比，加在 full_weight 上）
 *
 *  3) 探底扭力阈值是专用流程的减重量，不参与本函数；专用探底须先判候选，再调用通用保护。
 *
 *  4) 尺带长度 < weight_ignore_zone 或非上下行时跳过重量判定；入口仍检查通信。
 *
 * @return WEIGHT_COLLISION_DETECTED 表示检测到碰撞/到达极限；NO_ERROR 表示正常
 */
uint32_t CheckWeightCollision(void);

/* 碰撞原因是本次判据的纯值，不作为跨上下文诊断状态。 */
typedef enum {
    WEIGHT_COLLISION_NONE = 0,
    WEIGHT_COLLISION_ZERO_LIMIT,
    WEIGHT_COLLISION_UPPER_CHANGE,
    WEIGHT_COLLISION_ABSOLUTE_MIN,
    WEIGHT_COLLISION_LOWER_CHANGE
} WeightCollisionReason;

/* 仅由调用者保存在栈上；reason非NONE才表示本次新判据现场。 */
typedef struct {
    WeightCollisionReason reason;
    int32_t current_weight;
    int32_t stable_weight;
    int32_t difference;
    int32_t threshold;
    uint32_t direction;
} WeightCollisionSnapshot;

/*
 * 函数用途：执行原碰撞判据，在碰撞返回时向调用者保存当时现场。
 * 调用场景：已有停机消费者的线程运动检查点。
 * 关键约束：不打印、不停机、不改变返回；预有故障或正常返回时reason为NONE。
 */
uint32_t Weight_CheckCollisionWithSnapshot(WeightCollisionSnapshot *snapshot);

/*
 * 函数用途：直接打印一条碰撞原因与判据现场。
 * 调用场景：调用者完成原停机处理之后，且本次返回确为碰撞错误。
 * 关键约束：只在线程且未屏蔽中断时输出；只读栈上现场，不读取新采样替代原现场。
 */
void Weight_PrintCollisionSnapshot(const WeightCollisionSnapshot *snapshot);
/**
 * @brief 更新扭力模块当前扭力并维护稳定/空载/满载状态。
 * @param currWeight 当前扭力采样值。
 */
void Weight_Update(int32_t currWeight);
/**
 * @brief 回零退让成功后，把当前扭力设为新的稳定基线。
 */
void Weight_RebaseStableWeight(void);
/**
 * @brief 接收扭力数据中的 Weight_MarkFrameReceived 逻辑。
 */
void Weight_MarkFrameReceived(void);

/* 读取有效帧序号；仅比较是否变化，不把序号当作时间或重量。 */
uint32_t Weight_GetFrameSequence(void);
/**
 * @brief 检查共享扭力通信是否超过允许静默时间。
 * @return 返回共享扭力通信超时检查结果；NO_ERROR 表示链路未超时，其他值为对应通信故障码。
 */
uint32_t Weight_CheckCommunicationTimeout(void);
/**
 * @brief 检查本机扭力通信链路是否超过允许静默时间。
 * @return 返回本机扭力通信链路超时检查结果；NO_ERROR 表示链路未超时，其他值为对应通信故障码。
 */
uint32_t Weight_CheckOwnCommunicationTimeout(void);
#endif /* INC_WEIGHT_H_ */
