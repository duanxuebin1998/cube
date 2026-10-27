#ifndef SAFETY_OUTPUT_ACCESS_H_
#define SAFETY_OUTPUT_ACCESS_H_

#include <stdint.h>

/* 普通共享访问类别；原输出资源编号保留，主机参数事务与普通关闭一并排空。 */
typedef enum {
    SAFETY_OUTPUT_ACCESS_AO_FRAME = 0,
    SAFETY_OUTPUT_ACCESS_AO_SEQUENCE,
    SAFETY_OUTPUT_ACCESS_RELAY, /* 覆盖整次继电器计算、状态发布、四路写入或清锁存请求。 */
    SAFETY_OUTPUT_ACCESS_AO_SERVICE,
    SAFETY_OUTPUT_ACCESS_PARAM_WRITE, /* 整次普通参数修改事务，含主机、加载、默认值和身份更新。 */
    SAFETY_OUTPUT_ACCESS_PARAM_SAVE, /* 独立持久化轮次；允许原普通主机请求在保存期间登记新代次。 */
    SAFETY_OUTPUT_ACCESS_PARAM_OPERATION /* 跨运动的普通参数操作；不占用主机短写入资源。 */
} SafetyOutputAccessResource;

/* CLOSED 仅表示受控关闭；损坏或已锁定故障返回 STATE_ERROR，首次票号耗尽返回 EXHAUSTED。 */
typedef enum {
    SAFETY_OUTPUT_ACCESS_INVALID = 0,
    SAFETY_OUTPUT_ACCESS_GRANTED,
    SAFETY_OUTPUT_ACCESS_BUSY,
    SAFETY_OUTPUT_ACCESS_CLOSED,
    SAFETY_OUTPUT_ACCESS_STATE_ERROR,
    SAFETY_OUTPUT_ACCESS_EXHAUSTED,
    SAFETY_OUTPUT_ACCESS_RELEASED
} SafetyOutputAccessResult;

/* 只归还同一笔普通访问；不是安全写权限、运行会话或物理到位回执。 */
typedef struct {
    SafetyOutputAccessResult result;
    uint32_t resource;
    uint64_t ticket;
} SafetyOutputAccessLease;

/*
 * 函数用途：登记一笔普通输出访问，关闭门后不再发放新登记。
 * 调用场景：AD5421 帧/初始化序列、整次继电器处理和整次 AO 服务更新前。
 * 关键约束：调用者必须保存并屏蔽 PRIMASK 后调用，返回后恢复；不阻塞、不打印、不访问硬件。
 */
SafetyOutputAccessLease SafetyOutputAccess_TryBeginOrdinary(
    SafetyOutputAccessResource resource);

/*
 * 函数用途：仅凭仍在途的参数操作原票，登记一个短参数写入子操作。
 * 调用场景：普通操作跨越运动/等待，关闭后仍需完成原操作的有限提交或恢复。
 * 关键约束：调用者持有PRIMASK短临界区；只接受PARAM_OPERATION并只发PARAM_WRITE；不开放新根操作。
 */
SafetyOutputAccessLease SafetyOutputAccess_TryBeginParameterSuboperation(
    SafetyOutputAccessLease operation);

/*
 * 函数用途：按资源与唯一票号归还已登记访问，拒绝旧票或重复归还。
 * 调用场景：包括成功及失败在内的所有访问出口；关闭门后旧访问仍必须归还。
 * 关键约束：调用者必须持有同一短临界区；失败不清除其他访问，不重开普通输出。
 * 返回约束：故障锁闭时有效旧票可归还，但仍返回 STATE_ERROR，调用者不得将本轮解释为成功。
 */
SafetyOutputAccessResult SafetyOutputAccess_EndOrdinary(SafetyOutputAccessLease lease);

/*
 * 函数用途：核验尚在途的同一普通票据，不结束访问也不签发新票。
 * 调用场景：同一参数事务内把保存子操作显式交给被调函数，避免隐式嵌套登记。
 * 关键约束：调用者持有PRIMASK短临界区；主动关闭后旧票仍可用，故障关闭、旧票和伪造票失败。
 */
SafetyOutputAccessResult SafetyOutputAccess_CheckOrdinary(SafetyOutputAccessLease lease);

/*
 * 函数用途：在命令邮箱发布或消费前核验普通准入，关闭后拒绝新的分发。
 * 调用场景：调用者持有 PRIMASK 短临界区，并在同一临界区内完成邮箱修改。
 * 关键约束：不占资源、不签发执行或硬件权限；不能替代取消、停止及完整运行域排空。
 */
SafetyOutputAccessResult SafetyOutputAccess_CheckOrdinaryAdmission(void);

/* 活动票只证明同一轮普通代码仍在途；不代表电机停止或任何安全资源所有权。 */
typedef struct {
    SafetyOutputAccessResult result;
    uint32_t reserved;
    uint64_t ticket;
} SafetyOutputActivityLease;

/*
 * 函数用途：登记一轮普通主循环；后台、原始调试和命令执行共享该显式活动票。
 * 调用场景：首个普通后台动作前，调用者在PRIMASK短临界区内登记。
 * 关键约束：拒绝重入、关闭和故障；票据不能当作输出访问票或隐式参数子事务。
 */
SafetyOutputActivityLease SafetyOutputAccess_TryBeginOrdinaryActivity(void);

/*
 * 函数用途：核验原活动仍在途，关闭后允许其受控返回，但不批准开始新的工作。
 * 调用场景：调用者在同一短临界区同时检查本票与普通准入后才开始下一步骤。
 * 关键约束：必须检查原票、reserved和完整状态；本接口本身不签发新许可。
 */
SafetyOutputAccessResult SafetyOutputAccess_CheckOrdinaryActivity(SafetyOutputActivityLease activity);

/*
 * 函数用途：只归还同一活动票，确认该轮代码已返回；故障状态不得宣称成功。
 * 调用场景：普通主循环的全部已登记出口，调用者持有PRIMASK短临界区。
 * 关键约束：不清理命令邮箱、不证明物理停止，不重开普通域或结束其它资源票。
 * 归还票无效时锁闭账本并保留未知活动，不能借失败返回重新开放普通工作。
 */
SafetyOutputAccessResult SafetyOutputAccess_EndOrdinaryActivity(SafetyOutputActivityLease activity);

/*
 * 函数用途：普通活动已关闭且旧参数写者结束后，为最终持久化保留专用SAVE票。
 * 调用场景：后续特权协调器在关闭输出登记之前，持有短临界区调用。
 * 关键约束：不保存、不关闭输出、不授予安全权限；调用方须保留原票至排空调用及冻结结束。
 */
SafetyOutputAccessLease SafetyOutputAccess_TryBeginFinalPersistence(void);

/*
 * 函数用途：核验同一SAVE票，且活动和输出均已关闭、除本票外所有访问已归还。
 * 调用场景：最终保存开始及完成确认处；调用者持有短临界区。
 * 关键约束：BUSY只表示尚在排空；无效原票或相位拒绝，不把空账本变成安全接管资格。
 */
SafetyOutputAccessResult SafetyOutputAccess_CheckFinalPersistence(SafetyOutputAccessLease persistence);

/*
 * 函数用途：合并投递一次普通 AO 定时刷新，返回 1 表示请求已等待处理。
 * 调用场景：TIM4 在未暂停普通自动刷新时投递；已关闭或损坏返回 0。
 * 关键约束：调用者持有 PRIMASK 短临界区；不挂中断、不写硬件，不开放输出门。
 */
uint32_t SafetyOutputAccess_RequestOrdinaryAoRefresh(void);

/*
 * 函数用途：查询是否有等待执行的普通 AO 刷新，关闭后固定返回 0。
 * 调用场景：恢复定时刷新或 PendSV 尝试消费前；损坏时锁定关闭。
 * 关键约束：调用者持有 PRIMASK 短临界区；非零仅表示有请求，不代表更新许可。
 */
uint32_t SafetyOutputAccess_HasPendingOrdinaryAoRefresh(void);

/*
 * 函数用途：取得整次 AO 更新登记后，才消费一份合并的普通刷新请求。
 * 调用场景：PendSV 已检查普通暂停和驱动忙状态，在同一短临界区内调用。
 * 关键约束：忙时保留请求；无请求返回 INVALID；关闭撤销未执行请求，不撤销在途更新。
 */
SafetyOutputAccessLease SafetyOutputAccess_TakeOrdinaryAoRefresh(void);

#endif
