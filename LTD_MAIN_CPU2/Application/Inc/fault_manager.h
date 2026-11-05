/**
 * @file fault_manager.h
 * @brief 同步错误出口、异步故障锁存、命令切换和安全停机的统一接口。
 *
 * 错误现场结构及其可写实例由 fault_manager.c 私有保存。调用方只能通过本头文件的
 * 处理函数和检查宏提交错误，避免跨模块直接修改文件名、行号、函数名或错误码。
 */

#ifndef INC_FAULT_MANAGER_H_
/* INC_FAULT_MANAGER_H_ 是本头文件的包含保护标记；首次展开后置位，防止重复包含造成类型或接口重复定义。 */
#define INC_FAULT_MANAGER_H_

#include <stdint.h>   /* 处理 uint8_t, uint32_t 等类型 */
#include <string.h>   /* 兼容仍依赖本头传递 memcpy 声明的既有服务文件。 */
#include "error_log.h"

/* 使用具名快照声明，避免公共错误头反向依赖外设硬件头。 */
struct TMC5130DiagnosticSnapshot;

/*
 * 函数用途：打印调用者在真实检查点返回错误后、后续停机或恢复之前保存的TMC原故障快照。
 * 调用场景：调用者已经完成原停机处理，但原入口不再承担第二次停机。
 * 关键约束：不改变故障上下文或执行停机；NULL只表示出口最近事件，不能宣称首因。
 */
void FaultManager_ReportErrorExitWithTmcSnapshot(uint32_t error_code,
                                                const char *file, uint32_t line, const char *func,
                                                const struct TMC5130DiagnosticSnapshot *snapshot);

/*
 * 函数用途：沿原CHECK_ERROR停机/返回链使用检测点栈上的原故障快照。
 * 调用场景：真实I/O检查失败，且调用者尚未执行停止或速度恢复。
 * 关键约束：原停机次数和返回优先级不变；不能把同码的旧RAM事件伪称原故障。
 */
uint32_t FaultManager_HandleCheckErrorWithTmcSnapshot(uint32_t error_code,
                                                     const char *file, uint32_t line, const char *func,
                                                     const struct TMC5130DiagnosticSnapshot *snapshot);

/*
 * 函数用途：沿原RETURN_ERROR链使用调用者已经保存的原故障快照。
 * 调用场景：底层等待先执行自己的原慢停，再交给原统一错误入口。
 * 关键约束：只执行该统一入口原有停机，不新增停止；旧无快照API继续兼容。
 */
uint32_t FaultManager_HandleReturnErrorWithTmcSnapshot(uint32_t error_code,
                                                      const char *file, uint32_t line, const char *func,
                                                      const struct TMC5130DiagnosticSnapshot *snapshot);


/*
 * 异步故障来源。
 * 枚举值只作为独立槽位下标，不代表发布优先级；实际优先级固定为
 * POWER > ENCODER > STARTUP > V4_QUALITY > AO_OUTPUT，原来源顺序不变。
 */
typedef enum {
    FAULT_ASYNC_SOURCE_STARTUP = 0, /* 上电初始化阶段汇总的硬件故障。 */
    FAULT_ASYNC_SOURCE_POWER,       /* 电源监控及掉电位置保存故障。 */
    FAULT_ASYNC_SOURCE_ENCODER,     /* 编码器连续异常或位置可信度故障。 */
    FAULT_ASYNC_SOURCE_V4_QUALITY,  /* V4 主动帧连续异常或超时故障。 */
    FAULT_ASYNC_SOURCE_AO_OUTPUT,   /* 普通自动电流运行故障；仅由 AO 健康确认解除。 */
    FAULT_ASYNC_SOURCE_RELAY_OUTPUT, /* 继电器实际触点故障，反馈受检恢复后解除 */
    FAULT_ASYNC_SOURCE_COUNT        /* 异步槽位数量，不是有效来源。 */
} FaultAsyncSource;

/**
  * @brief 记录故障现场并进入统一错误退出路径。
 *
 * @param error_code 故障或错误码。
 */
void FaultManager_ReportErrorExit(uint32_t error_code);
/**
 * @brief CHECK_ERROR 宏的统一处理入口。
 * @note 保存原文件、行号和TMC现场，先执行既有停机，再输出最终报错。
 *
 * @param error_code CHECK_ERROR 捕获的原始整机错误码；函数原样记录、上报并返回。
 * @param file 触发 CHECK_ERROR 的源文件名字符串，保存到全局故障上下文供诊断输出使用。
 * @param line 触发 CHECK_ERROR 的源代码行号。
 * @param func 触发 CHECK_ERROR 的函数名字符串，保存到全局故障上下文供诊断输出使用。
 * @return 返回传入并已写入全局故障上下文的原始 error_code；函数不改写错误码，但会先完成最终上报和停机处理。
 */
uint32_t FaultManager_HandleCheckError(uint32_t error_code,
                                       const char *file,
                                       uint32_t line,
                                       const char *func);
/**
 * @brief 处理 CHECK_ERROR 宏捕获到的全局错误状态。
 *
 * @param error_code 全局设备错误码。
 * @param file 捕获全局错误的检查点文件名。
 * @param line 捕获全局错误的检查点行号。
 * @param func 捕获全局错误的检查点函数名。
 * @return 原全局错误码。
 */
uint32_t FaultManager_HandleGlobalError(uint32_t error_code,
                                        const char *file,
                                        uint32_t line,
                                        const char *func);

/**
 * @brief RETURN_ERROR 宏的统一处理入口。
 * @param error_code 需要返回的原始错误码。
 * @param file 触发错误出口的短文件名。
 * @param line 触发错误出口的源码行号。
 * @param func 触发错误出口的函数名。
 * @return 完成停机和可读日志输出后的原始错误码。
 */
uint32_t FaultManager_HandleReturnError(uint32_t error_code,
                                        const char *file,
                                        uint32_t line,
                                        const char *func);

/**
 * @brief 记录命令切换结果并执行原有错误停机动作。
 * @return 固定返回 STATE_SWITCH。
 */
uint32_t FaultManager_HandleCommandSwitch(void);
/**
 * @brief SET_ERROR 宏的统一处理入口。
 * @note 按原规则发布错误态和回零标记，先执行既有停机，再输出最终报错。
 *
 * @param error_code 待记录、转换或判断的错误码。该值使用整机分模块错误码编码，并由故障出口发布、锁存或附加 TMC5130 现场。
 * @param file 诊断输出关联的源文件名称。
 * @param line 触发当前错误出口或运动保护检查的源代码行号；与 file 和 func 一起保存，用于最终故障日志定位。
 * @param func 触发 SET_ERROR 的源函数名字符串，保存到全局故障上下文并用于日志定位。
 */
void FaultManager_SetErrorState(uint32_t error_code,
                                const char *file,
                                uint32_t line,
                                const char *func);
/**
 * @brief 处理空闲兜底捕获到的全局错误状态。
 *
 * @param error_code 全局设备错误码。
 * @param file 捕获全局错误的检查点文件名。
 * @param line 捕获全局错误的检查点行号。
 * @param func 捕获全局错误的检查点函数名。
 */
void FaultManager_SetGlobalErrorState(uint32_t error_code,
                                      const char *file,
                                      uint32_t line,
                                      const char *func);

/**
 * @brief 首次锁存指定来源的异步故障并发布最高优先级故障快照。
 *
 * @details 调用场景：启动、电源、编码器或 V4 质量链路确认一个新的异步故障。
 * @note 关键约束：同一来源活动期间保留首次错误；可从中断上下文调用；不打印、不调用 ErrorLog、不执行阻塞慢停；发布快照后立即硬禁止驱动。
 * @param source 异步故障来源；必须小于 FAULT_ASYNC_SOURCE_COUNT。
 * @param error_code 待锁存的真实错误码；NO_ERROR 和 STATE_SWITCH 会被忽略。
 */
void FaultManager_LatchAsyncError(FaultAsyncSource source, uint32_t error_code);

/**
 * @brief 更新已由来源模块完成内部优先级仲裁的异步故障码。
 *
 * @details 当前由电源监控使用，使位置保存失败或恢复失败可以升级已发布的普通欠压故障，同时继续由 PowerMonitor 保存首次原因。
 * @note 关键约束：调用方必须先完成本来源内部优先级判断；本接口会替换同一来源槽位，但不会改动其他来源；可从中断上下文调用且不打印、不阻塞。
 * @param source 已完成内部仲裁的异步故障来源。
 * @param error_code 该来源当前应公开的有效错误码；NO_ERROR 和 STATE_SWITCH 会被忽略。
 */
void FaultManager_UpdateAsyncError(FaultAsyncSource source, uint32_t error_code);

/**
 * @brief 清除指定来源的异步故障锁存。
 * @note 只能由对应来源确认恢复后调用；可从中断上下文调用；若仍有其他来源则重新发布最高优先级故障，无来源时也不越权清除本流程已经公开的全局错误码。
 * @param source 已确认恢复、需要清除独立槽位的异步故障来源。
 */
void FaultManager_ClearAsyncError(FaultAsyncSource source);

/**
 * @brief 返回当前最高优先级的异步故障锁存。
 * @note 线程和中断上下文均可调用；函数只在短临界区读取，不清除任何来源槽位。
 * @return 有活动异步故障时返回对应错误码，否则返回 NO_ERROR。
 */
uint32_t FaultManager_GetLatchedAsyncError(void);

/* 只查询指定来源，不修改锁存；用于最终使能门禁，非法来源保守返回有故障。 */
uint8_t FaultManager_HasAsyncError(FaultAsyncSource source);

/**
 * @brief 判断当前执行上下文是否允许输出线程日志。
 * @note 逐个快照异常屏蔽寄存器，避免在一个表达式内多次读取 volatile 寄存器；本函数不打印、不阻塞。
 * @return 在线程上下文且所有异常屏蔽均关闭时返回 1，否则返回 0。
 */
uint8_t FaultManager_CanPrintFromCurrentContext(void);

/**
 * @brief 记录命令切换已经完成及其返回值。
 * @note 在短临界区内取得命令及准入快照，恢复中断后打印；中断上下文不输出。
 */
void FaultManager_LogHandledCommandSwitch(uint32_t switch_result,
                                          const char *file,
                                          uint32_t line,
                                          const char *func);

/**
 * @brief 记录命令或安全准入变化触发的流程退出。
 * @note 在短临界区内取得日志快照，恢复中断后打印；中断上下文不输出。
 */
void FaultManager_LogCommandSwitchDetected(const char *file,
                                           uint32_t line,
                                           const char *func);

/**
 * @brief 记录子流程返回 STATE_SWITCH 触发的流程退出。
 * @note 在短临界区内取得日志快照，恢复中断后打印；中断上下文不输出。
 */
void FaultManager_LogStateSwitchReturn(const char *file,
                                       uint32_t line,
                                       const char *func);

/* 统一错误检查宏，发现错误后进入故障处理出口。 */
#define CHECK_ERROR(errorcode) CHECK_ERROR_TYPED(errorcode, uint32_t)
#define CHECK_ERROR_SIGNED(errorcode) CHECK_ERROR_TYPED(errorcode, int32_t)
/* 局部结果已确认正常时，仍按原顺序检查全局故障和新命令；命中后退出调用函数。 */
#define CHECK_RUNTIME_STATE() CHECK_RUNTIME_STATE_TYPED(uint32_t)
#define CHECK_RUNTIME_STATE_SIGNED() CHECK_RUNTIME_STATE_TYPED(int32_t)
#define CHECK_RUNTIME_STATE_TYPED(return_type) \
    do { \
        const uint32_t check_global_error_code =                                        \
            (uint32_t)g_measurement.device_status.error_code;                           \
        if (check_global_error_code != (uint32_t)NO_ERROR) {                            \
            return (return_type)FaultManager_HandleGlobalError(                         \
                check_global_error_code,                                                \
                GetShortFilename(__FILE__),                                             \
                __LINE__,                                                               \
                __func__);                                                              \
        }                                                                               \
        if (HasEffectiveCommandSwitchRequest()) {                                       \
            const uint32_t switch_result = FaultManager_HandleCommandSwitch();          \
            FaultManager_LogHandledCommandSwitch(switch_result,                         \
                                                   GetShortFilename(__FILE__),           \
                                                   (uint32_t)__LINE__,                   \
                                                   __func__);                            \
            return (return_type)switch_result;                                          \
        }                                                                               \
    } while (0)

#define CHECK_ERROR_TYPED(errorcode, return_type)                                      \
    do {                                                                                \
        uint32_t check_error_code = (uint32_t)(errorcode);                              \
        if (check_error_code != (uint32_t)NO_ERROR) {                                   \
            return (return_type)FaultManager_HandleCheckError(check_error_code,         \
                                                               GetShortFilename(__FILE__), \
                                                               __LINE__,                \
                                                               __func__);               \
        }                                                                               \
        CHECK_RUNTIME_STATE_TYPED(return_type); \
    } while (0)




/* 统一置故障状态宏，记录错误码并触发错误状态。 */
#define SET_ERROR(errorcode)                                                            \
    do {                                                                                \
        uint32_t set_error_code = (uint32_t)(errorcode);                                \
        if ((set_error_code != (uint32_t)STATE_SWITCH) &&                               \
            (set_error_code != (uint32_t)NO_ERROR)) {                                   \
            FaultManager_SetErrorState(set_error_code,                                  \
                                       GetShortFilename(__FILE__),                      \
                                       __LINE__,                                        \
                                       __func__);                                       \
            return;                                                                     \
        }                                                                               \
    } while (0)


/* 检查命令切换请求，命中时按指定返回值退出当前流程。 */
/* 子流程切换结果已处理后，仍检查此刻新到达的命令；保留原停止和日志。 */
#define CHECK_COMMAND_REQUEST() CHECK_COMMAND_REQUEST_TYPED(uint32_t)
#define CHECK_COMMAND_REQUEST_TYPED(return_type) \
    do { \
        if (HasEffectiveCommandSwitchRequest()) {                                       \
            HandleError();                                                              \
            FaultManager_LogCommandSwitchDetected(GetShortFilename(__FILE__),           \
                                                    (uint32_t)__LINE__,                  \
                                                    __func__);                           \
            return (return_type)STATE_SWITCH;                                           \
        }                                                                               \
    } while (0)

#define CHECK_COMMAND_SWITCH_TYPED(ret, return_type)                                    \
    do {                                                                                \
        CHECK_COMMAND_REQUEST_TYPED(return_type); \
        if ((uint32_t)(ret) == (uint32_t)STATE_SWITCH) {                                \
            HandleError();                                                              \
            FaultManager_LogStateSwitchReturn(GetShortFilename(__FILE__),               \
                                                (uint32_t)__LINE__,                      \
                                                __func__);                               \
            return (return_type)STATE_SWITCH;                                           \
        }                                                                               \
    } while (0)
#define CHECK_COMMAND_SWITCH(ret) CHECK_COMMAND_SWITCH_TYPED((ret), uint32_t)
#define CHECK_COMMAND_SWITCH_SIGNED(ret) CHECK_COMMAND_SWITCH_TYPED((ret), int32_t)


/**
 * @brief 在测量或内部子流程初始化时停止电机并尝试清除同步错误状态。
 * @note 任一异步来源槽位仍活动时不得清除公开错误，也不得在本函数中越权清除来源槽位。
 */
uint32_t fault_info_init(void);
/**
 * @brief 处理故障处理中的 HandleError 逻辑。
 */
void HandleError(void);

/**
 * @brief 提取短文件名 (从路径中提取)
 * @param fullpath 完整路径
 * @return 指向短文件名的指针
 */
const char* GetShortFilename(const char *fullpath);
#endif /* INC_FAULT_MANAGER_H_ */
