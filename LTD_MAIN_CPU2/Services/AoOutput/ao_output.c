#include <math.h>
#include "ao_output.h"
#include "../Safety/Internal/Port/safety_board_output_driver_internal.h"
#include "ad5421.h"
#include "encoder.h"
#include "error_log.h"
#include "main.h"
#include "motor_ctrl.h"
#include "fault_manager.h"
#include "../Safety/Public/safety_output_access.h"
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include "conditional_logic.h"

/* AD5421 硬件输出保护下限 3.20 mA，线值单位为 0.001 mA；所有业务目标在下发前都必须钳位到硬件范围。 */
#define AO_OUTPUT_HARDWARE_MIN_MA_X1000 3200U
/* AD5421 硬件输出保护上限 24.00 mA，线值单位为 0.001 mA。 */
#define AO_OUTPUT_HARDWARE_MAX_MA_X1000 24000U
/* AO 目标值周期刷新间隔 1000 ms。 */
#define AO_OUTPUT_REFRESH_INTERVAL_MS  1000U
/* AD5421 状态与回读诊断的周期 1000 ms；诊断失败由独立恢复节拍处理，不在主循环内忙等。 */
#define AO_OUTPUT_DIAG_INTERVAL_MS     1000U
#define AO_OUTPUT_RECOVERY_VERIFY_DELAY_MS AO_OUTPUT_DIAG_INTERVAL_MS
/* AO 驱动故障后的最小恢复尝试间隔 1000 ms。 */
#define AO_OUTPUT_RECOVER_INTERVAL_MS  1000U
/* 普通样本槽只容纳原三种来源，禁止通过普通发布接口注入安全界位结果。 */
#define AO_PROCESS_SOURCE_COUNT        3U

/* 不同 AO 电流制式的过程输出和故障输出边界，所有值均以 0.01 mA 定点数保存。 */
typedef struct {
    /* AO 电流制式对应的过程输出及故障输出上下限，单位均为 0.01 mA。 */
    uint32_t process_min_mA_x100; /* 过程输出下限，单位为 0.01 mA；该字段保存已经缩放的整数定点值，换算物理量时只能应用一次缩放。 */
    uint32_t process_max_mA_x100; /* 过程输出上限，单位为 0.01 mA；该字段保存已经缩放的整数定点值，换算物理量时只能应用一次缩放。 */
    uint32_t fault_min_mA_x100; /* 故障输出下限，单位为 0.01 mA；该字段保存已经缩放的整数定点值，换算物理量时只能应用一次缩放。 */
    uint32_t fault_max_mA_x100; /* 故障输出上限，单位为 0.01 mA；该字段保存已经缩放的整数定点值，换算物理量时只能应用一次缩放。 */
} AoCurrentModeLimits;

typedef struct {
    uint32_t previous_source;
    uint32_t source;
    int32_t process_value_01mm;
    int32_t percent_x100;
    uint32_t fault_mode;
    uint32_t fault_current_mA_x100;
    uint32_t base_target_mA_x100;
    int32_t correction_mA_x1000;
    uint32_t target_mA_x1000;
    uint32_t last_sent_mA_x1000;
    uint32_t fault_register;
} AoOutputSourceTransition;

/* AO 当前运行态快照，由更新流程统一刷新并供协议与诊断读取。 */
static AoOutputRuntime ao_output_runtime = {
    .target_mA_x1000 = 4000U, .source = (uint32_t)AO_OUTPUT_SOURCE_INITIAL
};
/* 只在本次上电有效；新配置发布时旧下发确认失效。 */
static uint32_t ao_output_config_generation = 1U;
static uint32_t ao_output_last_write_attempt_generation;
/* 各 AO 过程量来源的最近有效样本和更新代际。 */
static AoProcessSample ao_process_samples[AO_PROCESS_SOURCE_COUNT] = {0};
/* AO 服务已经完成首次配置和驱动初始化的标志。 */
static uint8_t ao_output_initialized = 0U;
/* AO 更新流程正在执行的互斥标志，防止定时器与前台重入。 */
static volatile uint8_t ao_output_update_busy = 0U;
/* 直接电流测试占有既有整次服务登记，不能与前台或 PendSV 更新并行。 */
static uint8_t ao_output_direct_test_active = 0U;
/* 测试改变芯片后必须成功重写业务目标，旧实发历史不能证明当前芯片仍保持该值。 */
static uint8_t ao_output_direct_test_rewrite_pending = 0U;
/* 整次 AO 初始化或刷新使用同一登记，帧间计算和运行态提交也属于在途访问。 */
static SafetyOutputAccessLease ao_output_update_lease;
/* AO 定时刷新被临界流程暂停的嵌套计数。 */
static volatile uint32_t ao_output_timer_suspend_count = 0U;
/* AO 仿真输出当前是否生效的运行态开关。 */
static volatile uint32_t ao_simulation_enabled = 0U;
/* AD5421 驱动已经初始化并可接受输出请求的标志。 */
static uint8_t ao_output_driver_ready = 0U;
/* 保护可能已经写入时即登记；只有关闭写入与回读均成功才能结清。 */
static volatile uint8_t ao_output_protection_pending = 0U;
/* 一旦已有普通输出健康会话或活动命令，运行故障必须停测，不能靠初始化清除。 */
static uint8_t ao_output_runtime_monitor_armed = 0U;
/* 独立保存本来源首故障；关闭参数或清普通日志不能替代开启后的健康复验。 */
static volatile uint32_t ao_output_runtime_fault_code = (uint32_t)NO_ERROR;
/* 健康与目标已提交后，仍须等整次普通服务登记可靠归还才能解除锁存。 */
static uint8_t ao_output_recovery_release_pending = 0U;
/* 通信维护、定时业务刷新及配置变更使用同一AO登记。 */
static volatile uint8_t ao_output_business_refresh_pending = 0U;
/* 驱动重试节拍基线已经建立的标志。 */
static uint8_t ao_output_driver_retry_valid = 0U;
/* 最近一次 AD5421 诊断结果可用的标志。 */
static uint8_t ao_output_diag_valid = 0U;
/* 最近一次电流写入尝试记录有效的标志。 */
static uint8_t ao_output_write_attempt_valid = 0U;
/* 最近一次 AD5421 初始化重试的 HAL 毫秒节拍。 */
static uint32_t ao_output_last_driver_retry_tick = 0U;
/* 最近一次读取 AD5421 诊断寄存器的 HAL 毫秒节拍。 */
static uint32_t ao_output_last_diag_tick = 0U;
/* 最近一次 AD5421 诊断返回的统一故障码。 */
static uint32_t ao_output_last_diag_error = (uint32_t)NO_ERROR;
/* AO 驱动恢复节拍基线已经建立的标志。 */
static uint8_t ao_output_recover_valid = 0U;
/* 最近一次执行 AO 驱动恢复的 HAL 毫秒节拍。 */
static uint32_t ao_output_last_recover_tick = 0U;
/* 最近一次尝试写入 AO 电流的 HAL 毫秒节拍。 */
static uint32_t ao_output_last_write_attempt_tick = 0U;
/* 最近一次尝试写入的 AO 电流，单位为 0.001 mA。 */
static uint32_t ao_output_last_write_attempt_mA_x1000 = 0U;
/* 最近一次驱动恢复后重写的目标电流，单位为 0.001 mA。 */
static uint32_t ao_output_last_recover_target_mA_x1000 = 0U;
static uint8_t ao_output_recovery_verify_pending = 0U;
static uint32_t ao_output_recovery_verify_tick = 0U;
static uint32_t ao_output_recovery_verify_error_code = (uint32_t)NO_ERROR;
/* 最近一次过程量到电流换算结果有效的标志。 */
static uint8_t ao_last_process_valid = 0U;
/* 最近一次阻尼前的过程量基准电流，单位为 0.01 mA。 */
static uint32_t ao_last_process_base_current_mA_x100 = 0U;
/* 最近一次参与 AO 换算的过程量，单位为 0.1 mm。 */
static int32_t ao_last_process_value_01mm = 0;
/* 最近一次过程量占量程百分比的百倍定点值。 */
static int32_t ao_last_process_percent_x100 = 0;
/* AO 配置变化检测基线已经建立的标志。 */
static uint8_t ao_config_snapshot_valid = 0U;
/* 最近一次已经应用的 AO 配置快照，用于识别运行时参数变化。 */
static AoOutputConfig ao_last_config_snapshot = {0};
/* AO 阻尼滤波器已经用首个有效输入初始化的标志。 */
static uint8_t ao_filter_initialized = 0U;
/* AO 阻尼滤波器最近更新时间的 HAL 毫秒节拍。 */
static uint32_t ao_filter_tick = 0U;
/* AD5421 新故障快照等待前台上报的标志。 */
static volatile uint8_t ao_output_diag_error_pending = 0U;
/* AD5421 故障恢复快照等待前台清除故障的标志。 */
static volatile uint8_t ao_output_diag_recover_pending = 0U;
/* AD5421 诊断故障当前处于活动状态的标志。 */
static volatile uint8_t ao_output_diag_fault_active = 0U;
/* 当前活动的 AD5421 统一故障码。 */
static uint32_t ao_output_diag_active_error_code = (uint32_t)NO_ERROR;
/* 等待前台上报的 AD5421 故障码。 */
static uint32_t ao_output_diag_pending_error_code = (uint32_t)NO_ERROR;
/* 保存该次故障记录时是否已触发运行来源锁存，避免延后打印把停机描述为继续测量。 */
static uint8_t ao_output_diag_pending_error_runtime_latched = 0U;
/* 等待前台恢复处理的 AD5421 故障码。 */
static uint32_t ao_output_diag_pending_recover_code = (uint32_t)NO_ERROR;
/* 当前活动 AD5421 故障对应的驱动诊断快照。 */
static AD5421DiagnosticSnapshot ao_output_diag_active_snapshot = {0U};
/* 等待前台上报的 AD5421 故障诊断快照。 */
static AD5421DiagnosticSnapshot ao_output_diag_pending_error_snapshot = {0U};
/* 等待前台恢复处理的 AD5421 诊断快照。 */
static AD5421DiagnosticSnapshot ao_output_diag_pending_recover_snapshot = {0U};
/* AO 输出来源变化等待主循环任务态打印的标志和现场快照。 */
static volatile uint8_t ao_output_source_transition_pending = 0U;
static AoOutputSourceTransition ao_output_source_transition_snapshot = {0};

/**
 * @brief 执行AO固定优先级状态机并刷新AD5421。
 *
 * 函数在 AO 子系统尚未初始化时无操作返回；初始化后先取得一致的配置快照并处理配置切换。上电禁用态不访问 AD5421；若此前可能已开启保护，先有界关闭并回读，再发布禁用状态。
 * 启用态按固定或上电初始来源计算经电流修正后的 AD5421 初始化目标；驱动未就绪时根据 allow_driver_init 决定是否执行初始化，随后限频读取诊断。非过温故障可按恢复间隔对最近成功目标执行一次 AD5421
 * 恢复，过温告警或关断只等待温度恢复，不周期复位器件。
 * 本轮基础目标严格按禁用、整机故障、仿真、固定电流、有效过程量的优先级选择；过程样本无效时优先保持最近一次已经成功写入的过程目标，没有历史值才回退到上电电流。
 * 目标选择阶段只产生未经修正的基础电流，随后统一执行一次零点或增益修正并钳位到硬件范围；只有变化量或刷新周期要求写入时才访问 AD5421。
 * 过程目标必须在 AD5421 写入成功后才进入保持缓存；写入或诊断失败仍发布本轮输入、比例、故障寄存器和最近成功电流到运行快照，但不会把失败目标伪装成已下发值。
 *
 * @param allow_driver_init 非 0 允许在 AD5421 尚未就绪时执行初始化并下发初始电流；0 禁止初始化，驱动未就绪时返回 AD5421_INIT_ERROR。
 * @return NO_ERROR 表示本轮无需动作或目标已保持或成功刷新；其他值为 AD5421 初始化、诊断恢复、目标选择或电流写入错误，并已同步记录到 AO 运行快照。
 * @note 本函数不自行获取 AO 重入锁；普通任务经 AoOutput_TryEnterUpdate，PendSV 经合并请求消费入口，
 *       两者都先在短临界区取得整次更新登记并设置 ao_output_update_busy，最后提交运行态后才归还。
 */
static uint32_t AoOutput_UpdateInternal(uint8_t allow_driver_init);
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
static uint32_t AoOutput_EngineeringPollInherited(uint8_t *handled);
#endif

/**
 * @brief 判断两次 AD5421 故障是否属于同一故障现场。
 *
 * @details 调用场景：AO 诊断日志入队前抑制持续故障的重复打印。
 * @note 关键约束：忽略快照序号，只比较实际定位信息。
 *
 * @param left 区间左端值或左侧比较对象。
 * @param right 区间右端值或右侧比较对象。
 * @param left_error 故障。
 * @param right_error 故障。
 * @return 1 表示两次 AD5421 故障属于同一故障现场；0 表示两次 AD5421 故障不属于同一故障现场。
 */
static uint8_t AoOutput_IsSameDiagnostic(const AD5421DiagnosticSnapshot *left,
                                         const AD5421DiagnosticSnapshot *right,
                                         uint32_t left_error,
                                         uint32_t right_error)
{
    if ((left == NULL) || (right == NULL) || (left_error != right_error)) {
        return 0U;
    }

    if ((left->root_error_code == right->root_error_code) &&
        (left->fault_flags == right->fault_flags) &&
        (left->fault_register == right->fault_register) &&
        (left->hal_status == right->hal_status) &&
        (left->expected_value == right->expected_value) &&
        (left->actual_value == right->actual_value) &&
        (left->stage == right->stage) &&
        (left->direction == right->direction) &&
        (left->reg == right->reg)) {
        return 1U;
    }

    return 0U;
}

/**
 * @brief 把 AD5421 故障快照放入主循环延后日志槽。
 *
 * @details 调用场景：AO 初始化、诊断、恢复或写电流失败后调用。
 * @note 关键约束：日志只复制数值；运行来源锁存后仅 GPIO 硬禁止，不打印、不慢停。
 *
 * @param error_code 待记录、转换或判断的错误码。该值是 AD5421 驱动或 AO 运行错误，函数按错误类别决定入队、恢复或诊断升级。
 */
static void AoOutput_QueueDriverError(uint32_t error_code)
{
    AD5421DiagnosticSnapshot snapshot;
    uint32_t primask;
    uint8_t same_fault;
    uint8_t latch_runtime = 0U;

    AD5421_GetDiagnosticSnapshot(&snapshot);
    if (snapshot.sequence == 0U) {
        snapshot.error_code = error_code;
        snapshot.root_error_code = error_code;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    same_fault = 0U;
    if (ao_output_diag_fault_active != 0U) {
        same_fault = AoOutput_IsSameDiagnostic(&snapshot,
                                               &ao_output_diag_active_snapshot,
                                               error_code,
                                               ao_output_diag_active_error_code);
    }
    if (same_fault == 0U) {
        if (ao_output_diag_fault_active == 0U) {
            ao_output_diag_recover_pending = 0U;
        }
        ao_output_diag_active_snapshot = snapshot;
        ao_output_diag_active_error_code = error_code;
        ao_output_diag_pending_error_snapshot = snapshot;
        ao_output_diag_pending_error_code = error_code;
        ao_output_diag_pending_error_runtime_latched = 0U;
        ao_output_diag_error_pending = 1U;
        ao_output_diag_fault_active = 1U;
    }
    if (((
            (ao_output_runtime_monitor_armed != 0U)) ? 1 : ((
            (g_measurement.device_status.current_command != CMD_NONE)) ? 1 : 0))) {
        /* 只首次保存来源故障；每次真实失败均重启健康复验等待，不提前释放门禁。 */
        if (ao_output_runtime_fault_code == (uint32_t)NO_ERROR) {
            ao_output_runtime_fault_code = error_code;
        }
        ao_output_runtime_monitor_armed = 1U;
        ao_output_recovery_verify_pending = 1U;
        ao_output_recovery_verify_tick = HAL_GetTick();
        ao_output_recovery_verify_error_code = ao_output_runtime_fault_code;
        latch_runtime = 1U;
        if (ao_output_diag_error_pending != 0U) {
            ao_output_diag_pending_error_runtime_latched = 1U;
        }
    }
    __set_PRIMASK(primask);
    if (latch_runtime != 0U) {
        /* 统一来源槽先发布错误态，再立即拉高 ENN；本路径无日志和慢停。 */
        FaultManager_LatchAsyncError(FAULT_ASYNC_SOURCE_AO_OUTPUT, error_code);
    }
}

/**
 * @brief 记录 AD5421 故障已恢复，交由主循环统一打印。
 *
 * @details 调用场景：延后健康诊断、当前目标真实写入和运行态提交均成功后调用。
 * @note 关键约束：只有之前记录过有效故障时才生成恢复日志。
 */
static void AoOutput_QueueDriverRecovery(void)
{
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();
    if (ao_output_diag_fault_active != 0U) {
        ao_output_diag_pending_recover_snapshot = ao_output_diag_active_snapshot;
        ao_output_diag_pending_recover_code = ao_output_diag_active_error_code;
        ao_output_diag_recover_pending = 1U;
        ao_output_diag_fault_active = 0U;
        ao_output_diag_active_error_code = (uint32_t)NO_ERROR;
    }
    if (ao_output_runtime_fault_code != (uint32_t)NO_ERROR) {
        /* 调用方已提交健康诊断及真实业务目标写入；不重启电机，不清其它来源。 */
        ao_output_runtime_fault_code = (uint32_t)NO_ERROR;
        FaultManager_ClearAsyncError(FAULT_ASYNC_SOURCE_AO_OUTPUT);
    }
    __set_PRIMASK(primask);
}
/**
 * @brief 挂起最低优先级 AO 延后刷新。
 *
 * @details 调用场景：TIM4 请求 AO 刷新或测试流程恢复自动刷新时调用。
 * @note 关键约束：只设置 PendSV 挂起位，不访问 SPI、不打印、不阻塞。
 */
static void AoOutput_PendDeferredRefresh(void)
{
    SCB->ICSR = SCB_ICSR_PENDSVSET_Msk;
    __DSB();
    __ISB();
}

/**
 * @brief 尝试占用 AO 更新窗口。
 *
 * @details 调用场景：前台刷新和 PendSV 延后刷新进入 AO 服务前调用。
 * @note 关键约束：只用短临界区保护标志位，不在临界区内访问 SPI。
 *
 * @return GRANTED 表示取得窗口；BUSY 保留旧重入行为，CLOSED 表示受控取消，其他结果表示登记失败。
 */
static SafetyOutputAccessResult AoOutput_TryEnterUpdate(void)
{
    uint32_t primask;
    SafetyOutputAccessResult result = SAFETY_OUTPUT_ACCESS_BUSY;

    primask = __get_PRIMASK();
    __disable_irq();
    if (ao_output_update_busy == 0U) {
        const SafetyOutputAccessLease lease =
            SafetyOutputAccess_TryBeginOrdinary(SAFETY_OUTPUT_ACCESS_AO_SERVICE);

        /* 关闭后不进入普通更新；实际访问从进入到最后运行态提交始终保持登记。 */
        result = lease.result;
        if (lease.result == SAFETY_OUTPUT_ACCESS_GRANTED) {
            ao_output_update_lease = lease;
            ao_output_update_busy = 1U;
        }
    }
    __set_PRIMASK(primask);

    return result;
}

/**
 * @brief 释放 AO 更新窗口。
 *
 * @details 调用场景：前台刷新和 PendSV 延后刷新退出 AO 服务时调用。
 * @note 关键约束：正常归还才清保护标志；失败只标记软件错误，不改实发电流或芯片诊断，不打印。
 * @param result 本轮更新结果，归还正常时原样返回。
 * @return 归还失败返回 SYSTEM_CALL_CONDITION_ERROR，并保留忙状态。
 */
static uint32_t AoOutput_LeaveUpdate(uint32_t result)
{
    uint32_t local_result = result;
    uint32_t primask;
    primask = __get_PRIMASK();
    __disable_irq();
    /* 归还失败保留忙状态，避免把尚未可靠结束的整次更新当作已经排空。 */
    if (SafetyOutputAccess_EndOrdinary(ao_output_update_lease) ==
        SAFETY_OUTPUT_ACCESS_RELEASED) {
        ao_output_update_busy = 0U;
        if ((local_result == (uint32_t)NO_ERROR) && (ao_output_recovery_release_pending != 0U)) {
            /* 只有目标、运行快照和服务归还全成功才对外发布恢复。 */
            ao_output_recovery_verify_pending = 0U;
            ao_output_recovery_verify_error_code = (uint32_t)NO_ERROR;
            AoOutput_QueueDriverRecovery();
        }
    } else {
        /* 整次服务的归还异常优先于成功或取消；已有芯片故障现场不受影响。 */
        local_result = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    ao_output_recovery_release_pending = 0U;
    if (local_result == (uint32_t)SYSTEM_CALL_CONDITION_ERROR) {
        /* 软件条件异常不是可延后恢复的辅助硬件故障；启动期也不能静默忽略。 */
        ao_output_runtime.last_error_code = local_result;
        ao_output_runtime.update_counter++;
        if (g_measurement.device_status.error_code == (uint32_t)NO_ERROR) {
            g_measurement.device_status.error_code = local_result;
        }
    }
    __set_PRIMASK(primask);
    return local_result;
}
/**
 * @brief 原子发布AO运行态，避免Modbus与HART读到跨轮次字段。
 *
 * @param runtime 已经完成边界计算和驱动写入的 AO 运行态候选快照，提交后对外可见。
 */
static void AoOutput_CommitRuntime(const AoOutputRuntime *runtime)
{
    uint32_t primask;

    if (runtime == NULL) {
        return;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    ao_output_runtime = *runtime;
    __set_PRIMASK(primask);
}

/*
 * 将 AO 来源变化及其计算现场复制到短临界区快照，随后由主循环打印。
 * 本函数可从 PendSV 更新路径调用，不得直接执行 printf。
 */
static void AoOutput_QueueSourceTransition(uint32_t previous_source,
                                           const AoOutputRuntime *runtime,
                                           const AoOutputConfig *config,
                                           uint32_t base_target_mA_x100)
{
    AoOutputSourceTransition snapshot;
    uint32_t primask;

    if ((runtime == NULL) || (config == NULL) ||
        (previous_source == runtime->source)) {
        return;
    }
    snapshot.previous_source = previous_source;
    snapshot.source = runtime->source;
    snapshot.process_value_01mm = runtime->process_value_01mm;
    snapshot.percent_x100 = runtime->percent_x100;
    snapshot.fault_mode = config->fault_mode;
    snapshot.fault_current_mA_x100 = config->fault_current_mA_x100;
    snapshot.base_target_mA_x100 = base_target_mA_x100;
    snapshot.correction_mA_x1000 = config->current_correction_mA_x1000;
    snapshot.target_mA_x1000 = runtime->target_mA_x1000;
    snapshot.last_sent_mA_x1000 = runtime->last_sent_mA_x1000;
    snapshot.fault_register = runtime->driver_fault_register;

    primask = __get_PRIMASK();
    __disable_irq();
    ao_output_source_transition_snapshot = snapshot;
    ao_output_source_transition_pending = 1U;
    __set_PRIMASK(primask);
}

/**
 * @brief 复制一致的AO运行态快照。
 *
 * @param runtime 用于接收当前模拟输出目标、实际值、诊断和状态标志的一致快照。
 */
void AoOutput_GetRuntimeSnapshot(AoOutputRuntime *runtime)
{
    uint32_t primask;

    if (runtime == NULL) {
        return;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    *runtime = ao_output_runtime;
    runtime->requested_generation = ao_output_config_generation;
    if (runtime->last_error_code == (uint32_t)NO_ERROR) {
        runtime->last_error_code = ao_output_runtime_fault_code;
    }
    __set_PRIMASK(primask);

    /* 先判驱动故障，再判配置代次；请求代次与实发代次需成对使用。 */
    runtime->current_valid = 0U;
    if (runtime->last_error_code != (uint32_t)NO_ERROR ||
        runtime->source == (uint32_t)AO_OUTPUT_SOURCE_DRIVER_ERROR) {
        runtime->apply_state = AO_APPLY_FAULT;
    } else if (runtime->requested_generation != runtime->applied_generation) {
        runtime->apply_state = AO_APPLY_PENDING;
    } else if (runtime->source == (uint32_t)AO_OUTPUT_SOURCE_DISABLED) {
        runtime->apply_state = AO_APPLY_DISABLED;
    } else if (runtime->source == (uint32_t)AO_OUTPUT_SOURCE_CONFIG_INVALID) {
        runtime->apply_state = AO_APPLY_CONFIG_INVALID;
        runtime->current_valid = runtime->dac_readback_valid;
    } else if (runtime->source == (uint32_t)AO_OUTPUT_SOURCE_SAFETY_STANDBY) {
        runtime->apply_state = (runtime->dac_readback_valid != 0U) ? AO_APPLY_STANDBY : AO_APPLY_PENDING;
        runtime->current_valid = runtime->dac_readback_valid;
    } else {
        runtime->apply_state = AO_APPLY_ORDINARY;
        runtime->current_valid = (runtime->last_sent_mA_x1000 != 0U) ? 1U : 0U;
    }
}

/**
 * @brief 在短临界区内更新过程量样本。
 *
 * @param source AO 过程量来源枚举；区分储罐液位、传感器位置和水位，用于选择并更新各自独立的过程样本槽。
 * @param value_01mm 位置或距离值，单位 0.1 mm。
 * @param valid 有效。
 * @param now 本次判断使用的当前系统节拍，单位 ms；调用方在同一轮处理内复用该快照，避免多次取时造成边界漂移。
 */
static void AoOutput_WriteProcessSample(AoProcessSource source,
                                        int32_t value_01mm,
                                        uint8_t valid,
                                        uint32_t now)
{
    AoProcessSample *sample;

    if ((uint32_t)source >= AO_PROCESS_SOURCE_COUNT) {
        return;
    }
    sample = &ao_process_samples[(uint32_t)source];
    sample->value_01mm = value_01mm;
    sample->valid = (valid == 0U) ? 0U : 1U;
    sample->update_tick = now;
    sample->update_counter++;
}

/**
 * @brief 发布液位或水位过程量；传感器位置由AO读取权威运行值。
 *
 * @param source AO 过程量来源枚举；区分储罐液位、传感器位置和水位，用于选择并更新各自独立的过程样本槽。
 * @param value_01mm 位置或距离值，单位 0.1 mm。
 * @param valid 有效。
 */
void AoOutput_PublishProcessSample(AoProcessSource source, int32_t value_01mm, uint8_t valid)
{
    uint32_t primask;
    uint32_t now = HAL_GetTick();

    primask = __get_PRIMASK();
    __disable_irq();
    AoOutput_WriteProcessSample(source, value_01mm, valid, now);
    __set_PRIMASK(primask);
}

/**
 * @brief 显式失效一个过程量样本。
 *
 * @param source AO 过程量来源枚举；区分储罐液位、传感器位置和水位，用于选择并更新各自独立的过程样本槽。
 */
void AoOutput_InvalidateProcessSample(AoProcessSource source)
{
    AoOutput_PublishProcessSample(source, 0, 0U);
}

/**
 * @brief 复制指定过程量快照，传感器位置直接读取当前权威位置。
 *
 * @details 调用场景：AO目标选择和运行态查询。
 * @note 关键约束：位置0.0mm允许有效；有效性由当前记步源是否就绪判定。安全界位来源只返回零化无效样本。
 *
 * @param source AO 过程量来源枚举；区分储罐液位、传感器位置和水位，用于选择并更新各自独立的过程样本槽。
 * @param sample 待处理的单次测量样本。
 * @return SYSTEM_CALL_CONDITION_ERROR 表示当前系统状态不允许执行；NO_ERROR 表示操作成功。
 */
uint32_t AoOutput_ReadProcessSample(AoProcessSource source, AoProcessSample *sample)
{
    uint32_t position_count_mode;
    uint32_t primask;
    uint8_t position_ready;

    if (sample == NULL) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    if (source == AO_PROCESS_SOURCE_SAFE_INTERFACE) {
        /* 普通服务没有有效安全结果；查询成功不代表过程值有效。 */
        (void)memset(sample, 0, sizeof(*sample));
        return (uint32_t)NO_ERROR;
    }
    if ((uint32_t)source >= AO_PROCESS_SOURCE_COUNT) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }

    if (source == AO_PROCESS_SOURCE_SENSOR_POSITION) {
        primask = __get_PRIMASK();
        __disable_irq();
        position_count_mode = g_deviceParams.position_count_mode;
        position_ready = (position_count_mode == POSITION_COUNT_MODE_MOTOR) ?
                         (MotorCtrl_IsDriverInitValid() ? 1U : 0U) :
                         (Encoder_IsReady() ? 1U : 0U);
        sample->value_01mm = g_measurement.debug_data.sensor_position;
        sample->update_counter = ao_process_samples[(uint32_t)source].update_counter + 1U;
        sample->update_tick = HAL_GetTick();
        sample->valid = (position_ready == 0U) ? 0U : 1U;
        ao_process_samples[(uint32_t)source] = *sample;
        __set_PRIMASK(primask);
        return (uint32_t)NO_ERROR;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    *sample = ao_process_samples[(uint32_t)source];
    __set_PRIMASK(primask);
    return (uint32_t)NO_ERROR;
}

/**
 * @brief 在短临界区复制完整AO配置，避免FC10中断替换参数时单轮混用。
 *
 * @param config 可写 AO 输出配置对象；函数按职责填充默认值或当前快照，字段覆盖模式、来源、量程、电流修正、阻尼、故障动作、上电电流和仿真电流。
 */
static void AoOutput_GetConfigSnapshot(AoOutputConfig *config, uint32_t *generation)
{
    uint32_t primask;

    if (config == NULL) {
        return;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    *config = g_deviceParams.ao_output;
    if (generation != NULL) {
        *generation = ao_output_config_generation;
    }
    __set_PRIMASK(primask);
}

/*
 * 函数用途：读取一致的开关和驱动状态，阻止电流开启但尚未就绪时开始业务测量。
 * 调用场景：普通命令线程入口；复用 AO 已有状态，不新建初始化状态机。
 * 关键约束：只在短临界区读标量，不访问芯片、不触发恢复、不清故障或打印。
 * 证据边界：检查已记录状态，不代替安全启动所需的新鲜诊断和完整参数准入。
 */
uint32_t AoOutput_CheckMeasurementStart(void)
{
    uint32_t result = (uint32_t)NO_ERROR;
    uint32_t work_mode;
    const uint32_t primask = __get_PRIMASK();

    __disable_irq();
    work_mode = g_deviceParams.ao_output.work_mode;
    if (work_mode > (uint32_t)AO_WORK_MODE_SAFETY_OUTPUT ||
        ((work_mode != (uint32_t)AO_WORK_MODE_DISABLED) &&
         (work_mode != (uint32_t)AO_WORK_MODE_SAFETY_OUTPUT) &&
         (g_deviceParams.ao_output.output_source == (uint32_t)AO_PROCESS_SOURCE_SAFE_INTERFACE))) {
        /* 未知配置不能当作关闭，从而绕过已启用输出的启动条件。 */
        result = (uint32_t)PARAM_RANGE_ERROR;
    } else if (ao_output_runtime_fault_code != (uint32_t)NO_ERROR) {
        /* 运行故障锁存不能靠关开关、重新初始化或清普通故障绕过。 */
        result = ao_output_runtime_fault_code;
    } else if (work_mode != (uint32_t)AO_WORK_MODE_DISABLED) {
        if (ao_output_update_busy != 0U) {
            /* 更新尚未完整提交时不能读取半更新状态或沿用上轮成功。 */
            result = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
        } else if (ao_output_runtime.last_error_code != (uint32_t)NO_ERROR) {
            result = ao_output_runtime.last_error_code;
        } else if (ao_output_diag_fault_active != 0U) {
            result = (ao_output_diag_active_error_code != (uint32_t)NO_ERROR) ?
                ao_output_diag_active_error_code : (uint32_t)AD5421_INIT_ERROR;
        } else if (ao_output_recovery_verify_pending != 0U) {
            /* 初始化或复位返回成功还不等于延后诊断已经确认恢复。 */
            result = (ao_output_recovery_verify_error_code != (uint32_t)NO_ERROR) ?
                ao_output_recovery_verify_error_code : (uint32_t)AD5421_INIT_ERROR;
        } else if (ao_output_direct_test_rewrite_pending != 0U) {
            /* 测试后尚未成功重写业务目标，初始化成功不能单独证明输出已经恢复。 */
            result = (uint32_t)AD5421_INIT_ERROR;
        } else if ((ao_output_initialized != 1U) ||
                   (ao_output_driver_ready != 1U) ||
                   (ao_config_snapshot_valid != 1U) ||
                   (ao_last_config_snapshot.work_mode != work_mode) ||
                   (ao_output_runtime.source == (uint32_t)AO_OUTPUT_SOURCE_DISABLED)) {
            /* 包括刚从关闭改为开启、服务尚未应用新工作模式的情况。 */
            result = (uint32_t)AD5421_INIT_ERROR;
        } else {
            /* 只允许沿用已完整提交且无待决恢复的就绪状态。 */
        }
    } else if (ao_output_protection_pending != 0U) {
        /* 参数关闭不等于芯片已经关闭保护，交接失败或待处理时不能宣称就绪。 */
        result = (ao_output_runtime.last_error_code != (uint32_t)NO_ERROR) ?
            ao_output_runtime.last_error_code : (uint32_t)AD5421_INIT_ERROR;
    } else {
        /* 没有运行锁存时，关闭态不因未初始化或普通历史故障阻止其它测量条件检查。 */
    }
    __set_PRIMASK(primask);
    return result;
}

/**
 * @brief 复制当前配置选中的过程量快照。
 *
 * @param sample 待处理的单次测量样本。
 * @return NO_ERROR只表示查询完成，过程有效性必须另检查sample->valid；安全界位在普通服务中始终无效。
 */
uint32_t AoOutput_GetSelectedProcessSample(AoProcessSample *sample)
{
    AoOutputConfig config;
    uint32_t result;

    AoOutput_GetConfigSnapshot(&config, NULL);
    switch (config.output_source) {
    case (uint32_t)AO_PROCESS_SOURCE_TANK_LEVEL:
        result = AoOutput_ReadProcessSample(AO_PROCESS_SOURCE_TANK_LEVEL, sample);
        break;
    case (uint32_t)AO_PROCESS_SOURCE_SENSOR_POSITION:
        result = AoOutput_ReadProcessSample(AO_PROCESS_SOURCE_SENSOR_POSITION, sample);
        break;
    case (uint32_t)AO_PROCESS_SOURCE_WATER_LEVEL:
        result = AoOutput_ReadProcessSample(AO_PROCESS_SOURCE_WATER_LEVEL, sample);
        break;
    case (uint32_t)AO_PROCESS_SOURCE_SAFE_INTERFACE:
        result = AoOutput_ReadProcessSample(AO_PROCESS_SOURCE_SAFE_INTERFACE, sample);
        break;
    default:
        result = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
        break;
    }
    return result;
}

/**
 * @brief 设置仿真运行态；上电初始化会强制清零。
 *
 * @param enabled 目标使能状态，非零表示启用，零表示禁用。
 */
void AoOutput_SetSimulationEnabled(uint32_t enabled)
{
    uint32_t primask = __get_PRIMASK();

    __disable_irq();
    ao_simulation_enabled = (enabled == 0U) ? 0U : 1U;
    ao_output_runtime.simulation_enabled = ao_simulation_enabled;
    ao_filter_initialized = 0U;
    __set_PRIMASK(primask);
}

/**
 * @brief 返回仿真运行态开关。
 *
 * @return 返回 AO 仿真运行态开关；1 表示使用仿真输入，0 表示使用真实过程量。
 */
uint32_t AoOutput_IsSimulationEnabled(void)
{
    return ao_simulation_enabled;
}

/* 普通AO持有驱动时，安全配置或旧的混合配置只能请求报警电流。 */
static bool AoOutput_RequiresSafetyAlarm(const AoOutputConfig *config)
{
    return (config->work_mode == (uint32_t)AO_WORK_MODE_SAFETY_OUTPUT) ||
           ((config->work_mode != (uint32_t)AO_WORK_MODE_DISABLED) &&
            (config->output_source == (uint32_t)AO_PROCESS_SOURCE_SAFE_INTERFACE));
}

/* 安全待机和旧配置隔离分别发布状态，便于上位机判断能否检查门禁。 */
static AoOutputSource AoOutput_SafetyAlarmSource(const AoOutputConfig *config)
{
    return AoOutputConfig_SafetySettingsValid(config) ?
        AO_OUTPUT_SOURCE_SAFETY_STANDBY : AO_OUTPUT_SOURCE_CONFIG_INVALID;
}

/**
 * @brief 将电流限制在AD5421物理允许范围内。
 *
 * @param current_mA_x1000 本次设置、限制或测试使用的模拟输出电流，单位 0.001 mA。
 * @return 返回完成边界钳位后的数值；输入低于下限时返回下限，高于上限时返回上限，区间内保持原值。
 */
static uint32_t AoOutput_ClampHardwareCurrent(uint32_t current_mA_x1000)
{
    if (current_mA_x1000 < AO_OUTPUT_HARDWARE_MIN_MA_X1000) {
        return AO_OUTPUT_HARDWARE_MIN_MA_X1000;
    }
    if (current_mA_x1000 > AO_OUTPUT_HARDWARE_MAX_MA_X1000) {
        return AO_OUTPUT_HARDWARE_MAX_MA_X1000;
    }
    return current_mA_x1000;
}

/**
 * @brief AO启用时在基础目标上统一叠加一次修正；禁用态3.40mA保持原值。
 *
 * @param config 只读 AO 输出配置；包含工作与电流模式、过程量来源、量程、修正、阻尼、故障动作、上电电流、定点输出和仿真电流等持久参数。
 * @param source 已经解析的 AO 输出来源枚举；区分过程量、固定电流、仿真、故障电流和保持上次有效值等目标来源。
 * @param base_target_mA_x100 尚未叠加电流修正量的模拟输出目标，单位 0.01 mA。
 * @return 返回叠加一次 AO 电流修正并钳位后的目标，单位 0.001 mA；禁用态 3.400 mA 不参与修正。
 */
static uint32_t AoOutput_ApplyCurrentCorrection(const AoOutputConfig *config,
                                                AoOutputSource source,
                                                uint32_t base_target_mA_x100)
{
    int64_t corrected_target;

    if ((config == NULL) || (source == AO_OUTPUT_SOURCE_DISABLED) ||
        AoOutput_RequiresSafetyAlarm(config)) {
        return base_target_mA_x100 * 10U;
    }

    corrected_target = ((int64_t)base_target_mA_x100 * 10) +
                       (int64_t)config->current_correction_mA_x1000;
    if (corrected_target < (int64_t)AO_OUTPUT_HARDWARE_MIN_MA_X1000) {
        return AO_OUTPUT_HARDWARE_MIN_MA_X1000;
    }
    if (corrected_target > (int64_t)AO_OUTPUT_HARDWARE_MAX_MA_X1000) {
        return AO_OUTPUT_HARDWARE_MAX_MA_X1000;
    }
    return (uint32_t)corrected_target;
}

/**
 * @brief 返回NMS81普通、NE、US及固定模式的过程与故障边界。
 *
 * @param current_mode 当前 AO 电流模式枚举，用于选择过程量程和故障电流的最小、最大边界。
 * @return 返回当前电流模式的过程最小值、过程最大值、故障最小值和故障最大值边界结构。
 */
static AoCurrentModeLimits AoOutput_GetModeLimits(uint32_t current_mode)
{
    AoCurrentModeLimits limits;

    limits.process_min_mA_x100 = 380U;
    limits.process_max_mA_x100 = 2050U;
    limits.fault_min_mA_x100 = 350U;
    limits.fault_max_mA_x100 = 2260U;
    if (current_mode == (uint32_t)AO_CURRENT_MODE_FIXED) {
        limits.process_min_mA_x100 = 400U;
        limits.process_max_mA_x100 = 2250U;
        limits.fault_min_mA_x100 = 400U;
        limits.fault_max_mA_x100 = 2250U;
    } else if (current_mode == (uint32_t)AO_CURRENT_MODE_US) {
        limits.process_min_mA_x100 = 390U;
        limits.process_max_mA_x100 = 2080U;
        limits.fault_max_mA_x100 = 2200U;
    } else if (current_mode == (uint32_t)AO_CURRENT_MODE_NORMAL) {
        limits.process_min_mA_x100 = 400U;
        limits.process_max_mA_x100 = 2050U;
    } else { /* No action. */ }
    return limits;
}

/**
 * @brief 由过程值计算有符号百分比和模式限幅后的电流。
 *
 * @param config 只读 AO 输出配置；包含工作与电流模式、过程量来源、量程、修正、阻尼、故障动作、上电电流、定点输出和仿真电流等持久参数。
 * @param value_01mm 位置或距离值，单位 0.1 mm。
 * @param percent_x100 百分比定点值，单位 0.01%。
 * @return 返回过程量按量程、输出模式和百分比限制换算后的目标电流，单位 0.001 mA。
 */
static uint32_t AoOutput_MapProcessToCurrent(const AoOutputConfig *config,
                                             int32_t value_01mm,
                                             int32_t *percent_x100)
{
    int64_t range_0 = (int64_t)config->range_0_01mm;
    int64_t range_100 = (int64_t)config->range_100_01mm;
    int64_t range_span = range_100 - range_0;
    int64_t percent;
    int64_t current;
    AoCurrentModeLimits limits = AoOutput_GetModeLimits(config->current_mode);

    if (range_span == 0) {
        percent = 0;
    } else {
        percent = (((int64_t)value_01mm - range_0) * 10000LL) / range_span;
    }
    if (percent > 0x7FFFFFFFLL) {
        percent = 0x7FFFFFFFLL;
    } else if (percent < -2147483648LL) {
        percent = -2147483648LL;
    } else { /* No action. */ }
    if (percent_x100 != NULL) {
        *percent_x100 = (int32_t)percent;
    }

    current = 400LL + ((percent * 1600LL) / 10000LL);
    if (current < (int64_t)limits.process_min_mA_x100) {
        current = (int64_t)limits.process_min_mA_x100;
    } else if (current > (int64_t)limits.process_max_mA_x100) {
        current = (int64_t)limits.process_max_mA_x100;
    } else { /* No action. */ }
    return (uint32_t)current;
}

/**
 * @brief 对正常过程输入应用一阶阻尼，特殊输出状态不调用本函数。
 *
 * @param config 只读 AO 输出配置；包含工作与电流模式、过程量来源、量程、修正、阻尼、故障动作、上电电流、定点输出和仿真电流等持久参数。
 * @param raw_01mm 模拟输出换算前的原始过程量，单位 0.1 mm。
 * @param now 本次判断使用的当前系统节拍，单位 ms；调用方在同一轮处理内复用该快照，避免多次取时造成边界漂移。
 * @return 返回一阶阻尼后的过程量，单位 0.1 mm；滤波尚未建立时直接返回当前原始值。
 */
static int32_t AoOutput_FilterProcess(const AoOutputConfig *config,
                                      int32_t raw_01mm,
                                      uint32_t now)
{
    /* 当前阻尼滤波状态对应的 AO 过程量来源。 */
    static uint32_t ao_filter_source = (uint32_t)AO_PROCESS_SOURCE_TANK_LEVEL;

    /* AO 阻尼滤波内部电流状态的千倍定点值，用于降低整数截断误差。 */
    static int64_t ao_filter_value_x1000 = 0;

    uint32_t damping_x10_s = config->damping_x10_s;
    uint32_t source = config->output_source;
    uint32_t dt_ms;
    uint64_t tau_ms;
    int64_t delta;

    if ((damping_x10_s == 0U) ||
        (ao_filter_initialized == 0U) ||
        (ao_filter_source != source)) {
        ao_filter_initialized = 1U;
        ao_filter_source = source;
        ao_filter_tick = now;
        ao_filter_value_x1000 = (int64_t)raw_01mm * 1000LL;
        return raw_01mm;
    }

    dt_ms = now - ao_filter_tick;
    if (dt_ms == 0U) {
        return (int32_t)(ao_filter_value_x1000 / 1000LL);
    }
    tau_ms = (uint64_t)damping_x10_s * 100ULL;
    delta = ((int64_t)raw_01mm * 1000LL) - ao_filter_value_x1000;
    const uint64_t filter_period_ms = tau_ms + dt_ms;
    ao_filter_value_x1000 += (delta * (int64_t)dt_ms) / (int64_t)filter_period_ms;
    ao_filter_tick = now;
    if (ao_filter_value_x1000 >= 0) {
        return (int32_t)((ao_filter_value_x1000 + 500LL) / 1000LL);
    }
    return (int32_t)((ao_filter_value_x1000 - 500LL) / 1000LL);
}

/**
 * @brief 判断液位源是否处于允许AO跟随的命令。
 *
 * @param command 当前 CommandType 命令；找油、油位跟随及其兼容测量流程用于判定液位 AO 是否跟随。
 * @return 1 表示 command 为 CMD_FIND_OIL、CMD_CALIBRATE_OIL 或 CMD_CORRECT_OIL，液位源允许进入 AO 连续跟随；0 表示其它命令，不允许按液位跟随。
 */
static uint8_t AoOutput_IsLiquidFollowCommand(CommandType command)
{
    return ((command == CMD_FIND_OIL) ||
            (command == CMD_CALIBRATE_OIL) ||
            (command == CMD_CORRECT_OIL)) ? 1U : 0U;
}

/**
 * @brief 判断水位源是否处于允许AO跟随的命令。
 *
 * @param command 当前 CommandType 命令；找水、水位跟随及其兼容测量流程用于判定水位 AO 是否跟随。
 * @return 1 表示 command 为 CMD_FOLLOW_WATER 或 CMD_CALIBRATE_WATER，水位源允许进入 AO 连续跟随；0 表示其它命令，不允许按水位跟随。
 */
static uint8_t AoOutput_IsWaterFollowCommand(CommandType command)
{
    return ((command == CMD_FOLLOW_WATER) ||
            (command == CMD_CALIBRATE_WATER)) ? 1U : 0U;
}

/**
 * @brief 判断所选过程源是否正处于与其匹配的连续跟随状态。
 *
 * @details 调用场景：AO每轮选择目标电流前只读整机状态、当前命令和待切换命令。
 * @note 关键约束：液位和水位存在待处理命令时退出跟随；传感器位置不受命令门禁限制。
 *
 * @param config 只读 AO 输出配置；包含工作与电流模式、过程量来源、量程、修正、阻尼、故障动作、上电电流、定点输出和仿真电流等持久参数。
 * @return 1 表示输出源为传感器位置，或在没有 pending 命令时，罐液位或水位源分别处于匹配的跟随状态和命令；0 表示配置为空、存在待执行命令、输出源不支持连续跟随，或当前状态和命令与所选过程源不匹配。
 */
static uint8_t AoOutput_IsSelectedProcessFollowing(const AoOutputConfig *config)
{
    DeviceState state;
    CommandType current_command;
    CommandType pending_command;
    uint32_t primask;

    if (config == NULL) {
        return 0U;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    state = g_measurement.device_status.device_state;
    current_command = g_measurement.device_status.current_command;
    pending_command = g_deviceParams.command;
    __set_PRIMASK(primask);

    if (config->output_source == (uint32_t)AO_PROCESS_SOURCE_SENSOR_POSITION) {
        return 1U;
    }
    if (pending_command != CMD_NONE) {
        return 0U;
    }
    if (config->output_source == (uint32_t)AO_PROCESS_SOURCE_TANK_LEVEL) {
        return ((state == STATE_FLOWOIL) &&
                (AoOutput_IsLiquidFollowCommand(current_command) != 0U)) ? 1U : 0U;
    }
    if (config->output_source == (uint32_t)AO_PROCESS_SOURCE_WATER_LEVEL) {
        return ((state == STATE_FOLLOW_WATERING) &&
                (AoOutput_IsWaterFollowCommand(current_command) != 0U)) ? 1U : 0U;
    }
    return 0U;
}

/**
 * @brief 处理会改变过程电流解释的AO配置切换。
 *
 * @details 调用场景：AO初始化及每轮取得一致配置快照后调用。
 * @note 关键约束：禁用、输出源、电流模式或量程变化会清除上次有效过程电流；阻尼变化只重置滤波。
 *       安全界位来源先原子撤销公开过程有效性，驱动失败或恢复等待不得沿用旧值；保留实发电流证据。
 *
 * @param config 只读 AO 输出配置；包含工作与电流模式、过程量来源、量程、修正、阻尼、故障动作、上电电流、定点输出和仿真电流等持久参数。
 */
static void AoOutput_HandleConfigTransition(const AoOutputConfig *config)
{
    /* 位置源换算最近使用的罐高，单位为 0.1 mm。 */
    static uint32_t ao_last_position_tank_height_01mm = 0U;

    /* 位置源换算最近使用的编码器/电机记步模式。 */
    static uint32_t ao_last_position_count_mode = POSITION_COUNT_MODE_ENCODER;

    uint32_t position_count_mode;
    uint32_t position_tank_height_01mm;
    uint32_t primask;
    uint8_t clear_last_valid = 0U;
    uint8_t reset_filter = 0U;

    if (config == NULL) {
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    position_tank_height_01mm = g_deviceParams.tankHeight;
    position_count_mode = g_deviceParams.position_count_mode;
    if (config->output_source == (uint32_t)AO_PROCESS_SOURCE_SAFE_INTERFACE) {
        /* 先撤销旧过程结果，避免后续驱动失败、取消或复验等待提前返回时仍对外有效。 */
        ao_output_runtime.process_valid = 0U;
        ao_output_runtime.process_value_01mm = 0;
        ao_output_runtime.percent_x100 = 0;
    }
    __set_PRIMASK(primask);

    if (ao_config_snapshot_valid != 0U) {
        if ((config->output_source != ao_last_config_snapshot.output_source) ||
            (config->current_mode != ao_last_config_snapshot.current_mode) ||
            (config->range_0_01mm != ao_last_config_snapshot.range_0_01mm) ||
            (config->range_100_01mm != ao_last_config_snapshot.range_100_01mm)) {
            clear_last_valid = 1U;
            reset_filter = 1U;
        } else if (config->damping_x10_s != ao_last_config_snapshot.damping_x10_s) {
            reset_filter = 1U;
        } else { /* No action. */ }
        if ((config->output_source == (uint32_t)AO_PROCESS_SOURCE_SENSOR_POSITION) &&
            ((position_tank_height_01mm != ao_last_position_tank_height_01mm) ||
             (position_count_mode != ao_last_position_count_mode))) {
            clear_last_valid = 1U;
            reset_filter = 1U;
        }
    }
    if ((config->work_mode == (uint32_t)AO_WORK_MODE_DISABLED) ||
        AoOutput_RequiresSafetyAlarm(config)) {
        /* 安全来源在普通服务中不保留过程历史，退出安全测量后也不得沿用旧结果。 */
        clear_last_valid = 1U;
        reset_filter = 1U;
    }

    if (clear_last_valid != 0U) {
        ao_last_process_valid = 0U;
        ao_last_process_base_current_mA_x100 = 0U;
        ao_last_process_value_01mm = 0;
        ao_last_process_percent_x100 = 0;
    }
    if (reset_filter != 0U) {
        ao_filter_initialized = 0U;
    }
    ao_last_config_snapshot = *config;
    ao_last_position_tank_height_01mm = position_tank_height_01mm;
    ao_last_position_count_mode = position_count_mode;
    ao_config_snapshot_valid = 1U;
}

/**
 * @brief 仅非维护状态下整机明确进入错误态且带真实错误码时执行AO故障电流。
 *
 * @return 1 表示非维护状态下整机处于真实错误态，应切换故障电流；其他状态返回 0。
 */
static uint8_t AoOutput_ShouldUseFaultCurrent(void)
{
    DeviceState state;
    uint32_t error_code;
    uint32_t maintenance_mode_active;
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();
    state = g_measurement.device_status.device_state;
    error_code = g_measurement.device_status.error_code;
    maintenance_mode_active = g_measurement.device_status.maintenance_mode_active;
    __set_PRIMASK(primask);

    /* 维护模式只旁路设备故障电流，后续固定、仿真和过程输出选择保持不变。 */
    return ((maintenance_mode_active == 0U) &&
            (state == STATE_ERROR) &&
            (error_code != (uint32_t)NO_ERROR) &&
            (error_code != (uint32_t)STATE_SWITCH)) ? 1U : 0U;
}

/**
 * @brief 把上次成功过程目标对应的输入和值域比例写入本轮运行态。
 *
 * @param process_value_01mm 模拟输出使用的有效过程量，单位 0.1 mm。
 * @param percent_x100 百分比定点值，单位 0.01%。
 * @param process_valid 用于返回当前过程值是否可用于 AO 正常输出。
 */
static void AoOutput_UseLastProcess(int32_t *process_value_01mm,
                                    int32_t *percent_x100,
                                    uint32_t *process_valid)
{
    *process_value_01mm = ao_last_process_value_01mm;
    *percent_x100 = ao_last_process_percent_x100;
    *process_valid = 1U;
}

/**
 * @brief 保持状态冻结阻尼时间，不让旁路持续时间形成恢复瞬间的大步进。
 *
 * @param now 本次判断使用的当前系统节拍，单位 ms；调用方在同一轮处理内复用该快照，避免多次取时造成边界漂移。
 */
static void AoOutput_FreezeFilter(uint32_t now)
{
    if (ao_filter_initialized != 0U) {
        ao_filter_tick = now;
    }
}

/**
 * @brief 按故障动作选择旁路阻尼的电流；保持动作无历史时回退初始电流。
 *
 * @param config 只读 AO 输出配置；包含工作与电流模式、过程量来源、量程、修正、阻尼、故障动作、上电电流、定点输出和仿真电流等持久参数。
 * @param process_value_01mm 模拟输出使用的有效过程量，单位 0.1 mm。
 * @param percent_x100 百分比定点值，单位 0.01%。
 * @param process_valid 用于返回当前过程值是否可用于 AO 正常输出。
 * @return 返回故障动作选择的目标电流，单位 0.01 mA；保持动作且无历史值时回退到初始基础电流。
 */
static uint32_t AoOutput_SelectFaultCurrent(const AoOutputConfig *config,
                                            int32_t *process_value_01mm,
                                            int32_t *percent_x100,
                                            uint32_t *process_valid)
{
    if ((config->fault_mode == (uint32_t)AO_FAULT_ACTION_HOLD_LAST_VALID) &&
        (ao_last_process_valid != 0U)) {
        AoOutput_UseLastProcess(process_value_01mm, percent_x100, process_valid);
        return ao_last_process_base_current_mA_x100;
    }
    if (config->fault_mode == (uint32_t)AO_FAULT_ACTION_HOLD_LAST_VALID) {
        return config->power_on_current_mA_x100;
    }
    return config->fault_current_mA_x100;
}

/**
 * @brief 按禁用、设备故障、仿真、固定和过程输出的固定优先级选择本轮目标。
 *
 * @param config 只读 AO 输出配置；包含工作与电流模式、过程量来源、量程、修正、阻尼、故障动作、上电电流、定点输出和仿真电流等持久参数。
 * @param now 本次判断使用的当前系统节拍，单位 ms；调用方在同一轮处理内复用该快照，避免多次取时造成边界漂移。
 * @param source AO 输出来源枚举输出指针；目标选择成功后写入本轮实际采用的过程量、固定、仿真、故障或保持来源。
 * @param base_target_mA_x100 尚未叠加电流修正量的模拟输出目标，单位 0.01 mA。
 * @param process_value_01mm 模拟输出使用的有效过程量，单位 0.1 mm。
 * @param percent_x100 百分比定点值，单位 0.01%。
 * @param process_valid 用于返回当前过程值是否可用于 AO 正常输出。
 * @return SYSTEM_CALL_CONDITION_ERROR 表示当前系统状态不允许执行；NO_ERROR 表示操作成功。
 */
static uint32_t AoOutput_SelectTarget(const AoOutputConfig *config,
                                      uint32_t now,
                                      AoOutputSource *source,
                                      uint32_t *base_target_mA_x100,
                                      int32_t *process_value_01mm,
                                      int32_t *percent_x100,
                                      uint32_t *process_valid)
{
    AoProcessSample sample = {0};
    int32_t filtered_01mm;

    if ((config == NULL) || (source == NULL) || (base_target_mA_x100 == NULL) ||
        (process_value_01mm == NULL) || (percent_x100 == NULL) ||
        (process_valid == NULL)) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }

    *process_value_01mm = 0;
    *process_valid = 0U;
    *percent_x100 = 0;

    if (config->work_mode == (uint32_t)AO_WORK_MODE_DISABLED) {
        ao_filter_initialized = 0U;
        *source = AO_OUTPUT_SOURCE_DISABLED;
        *base_target_mA_x100 = AO_DISABLED_CURRENT_MA_X100;
        return (uint32_t)NO_ERROR;
    }
    if (AoOutput_RequiresSafetyAlarm(config)) {
        /* 待机及隔离均先于故障保持、仿真、固定和普通过程路径。 */
        ao_filter_initialized = 0U;
        *source = AoOutput_SafetyAlarmSource(config);
        *base_target_mA_x100 = AO_SAFETY_ALARM_CURRENT_MA_X100;
        return (uint32_t)NO_ERROR;
    }
    if (AoOutput_ShouldUseFaultCurrent() != 0U) {
        *source = AO_OUTPUT_SOURCE_FAULT;
        *base_target_mA_x100 = AoOutput_SelectFaultCurrent(config,
                                                       process_value_01mm,
                                                       percent_x100,
                                                       process_valid);
        if (*process_valid != 0U) {
            AoOutput_FreezeFilter(now);
        } else {
            ao_filter_initialized = 0U;
        }
        return (uint32_t)NO_ERROR;
    }
    if (ao_simulation_enabled != 0U) {
        ao_filter_initialized = 0U;
        *source = AO_OUTPUT_SOURCE_SIMULATION;
        *base_target_mA_x100 = config->simulation_current_mA_x100;
        return (uint32_t)NO_ERROR;
    }
    if (config->current_mode == (uint32_t)AO_CURRENT_MODE_FIXED) {
        ao_filter_initialized = 0U;
        *source = AO_OUTPUT_SOURCE_FIXED;
        *base_target_mA_x100 = config->fixed_current_mA_x100;
        return (uint32_t)NO_ERROR;
    }

    switch (config->output_source) {
    case (uint32_t)AO_PROCESS_SOURCE_TANK_LEVEL:
        (void)AoOutput_ReadProcessSample(AO_PROCESS_SOURCE_TANK_LEVEL, &sample);
        break;
    case (uint32_t)AO_PROCESS_SOURCE_SENSOR_POSITION:
        (void)AoOutput_ReadProcessSample(AO_PROCESS_SOURCE_SENSOR_POSITION, &sample);
        break;
    case (uint32_t)AO_PROCESS_SOURCE_WATER_LEVEL:
        (void)AoOutput_ReadProcessSample(AO_PROCESS_SOURCE_WATER_LEVEL, &sample);
        break;
    default:
        /* 未知配置保留无效采样，继续原保持或初始电流处理。 */
        break;
    }
    if ((AoOutput_IsSelectedProcessFollowing(config) == 0U) ||
        (sample.valid == 0U)) {
        if (ao_last_process_valid != 0U) {
            AoOutput_FreezeFilter(now);
            AoOutput_UseLastProcess(process_value_01mm, percent_x100, process_valid);
            *source = AO_OUTPUT_SOURCE_HOLD_LAST;
            *base_target_mA_x100 = ao_last_process_base_current_mA_x100;
        } else {
            ao_filter_initialized = 0U;
            *source = AO_OUTPUT_SOURCE_INITIAL;
            *base_target_mA_x100 = config->power_on_current_mA_x100;
        }
        return (uint32_t)NO_ERROR;
    }

    filtered_01mm = AoOutput_FilterProcess(config, sample.value_01mm, now);
    /* 运行态输入值与换算比例必须使用同一阻尼后过程量。 */
    *process_value_01mm = filtered_01mm;
    *process_valid = 1U;
    *source = AO_OUTPUT_SOURCE_PROCESS;
    *base_target_mA_x100 = AoOutput_MapProcessToCurrent(config, filtered_01mm, percent_x100);
    return (uint32_t)NO_ERROR;
}

/**
 * @brief 清除AD5421诊断恢复节流状态。
 */
static void AoOutput_ResetRecoverState(void)
{
    ao_output_recover_valid = 0U;
    ao_output_last_recover_tick = 0U;
    ao_output_last_recover_target_mA_x1000 = 0U;
    ao_output_recovery_verify_pending = 0U;
    ao_output_recovery_verify_tick = 0U;
    ao_output_recovery_verify_error_code = (uint32_t)NO_ERROR;
}

/**
 * @brief 进入AO禁用态并停止所有AD5421后台访问。
 *
 * @details 调用场景：上电配置为禁用，或运行中从输出模式切换为禁用。
 * @note 关键约束：只清理AO软件状态并发布禁用运行态，不初始化、诊断或写入AD5421。
 *
 * @param now 本次禁用状态发布使用的系统节拍，单位ms。
 * @param target_mA_x1000 禁用运行态保留的名义目标电流，单位0.001mA；该值不代表已写入芯片。
 */
static void AoOutput_EnterDisabledState(uint32_t now, uint32_t target_mA_x1000,
                                        uint32_t config_generation)
{
    AoOutputRuntime next;
    uint32_t primask;

    ao_output_driver_ready = 0U;
    ao_output_driver_retry_valid = 0U;
    ao_output_last_driver_retry_tick = 0U;
    ao_output_diag_valid = 0U;
    ao_output_last_diag_tick = 0U;
    ao_output_last_diag_error = (uint32_t)NO_ERROR;
    ao_output_write_attempt_valid = 0U;
    ao_output_last_write_attempt_tick = 0U;
    ao_output_last_write_attempt_mA_x1000 = 0U;
    ao_simulation_enabled = 0U;
    AoOutput_ResetRecoverState();

    primask = __get_PRIMASK();
    __disable_irq();
    ao_output_diag_error_pending = 0U;
    ao_output_diag_recover_pending = 0U;
    ao_output_diag_fault_active = 0U;
    ao_output_diag_active_error_code = (uint32_t)NO_ERROR;
    ao_output_diag_pending_error_code = (uint32_t)NO_ERROR;
    ao_output_diag_pending_error_runtime_latched = 0U;
    ao_output_diag_pending_recover_code = (uint32_t)NO_ERROR;
    __set_PRIMASK(primask);

    AoOutput_GetRuntimeSnapshot(&next);
    next.target_mA_x1000 = target_mA_x1000;
    next.last_sent_mA_x1000 = 0U;
    next.source = (uint32_t)AO_OUTPUT_SOURCE_DISABLED;
    next.driver_fault_flags = 0U;
    next.driver_fault_register = 0U;
    next.last_error_code = (uint32_t)NO_ERROR;
    next.last_update_tick = now;
    next.last_sent_tick = 0U;
    next.process_value_01mm = 0;
    next.percent_x100 = 0;
    next.process_valid = 0U;
    next.simulation_enabled = 0U;
    next.dac_readback_mA_x100 = 0U;
    next.dac_readback_valid = 0U;
    next.applied_generation = config_generation;
    next.update_counter++;
    AoOutput_CommitRuntime(&next);
}

/**
 * @brief 判断当前是否允许执行一次AD5421恢复序列。
 *
 * @param now 本次判断使用的当前系统节拍，单位 ms；调用方在同一轮处理内复用该快照，避免多次取时造成边界漂移。
 * @return 1 表示当前允许执行一次AD5421恢复序列；0 表示当前不允许执行一次AD5421恢复序列。
 */
static uint8_t AoOutput_ShouldRecover(uint32_t now)
{
    if (ao_output_recover_valid == 0U) {
        return 1U;
    }
    return ((now - ao_output_last_recover_tick) >= AO_OUTPUT_RECOVER_INTERVAL_MS) ? 1U : 0U;
}

/**
 * @brief 判断诊断错误是否属于需要原地等待清除的过温状态。
 *
 * @param error_code 待记录、转换或判断的错误码。该值是 AD5421 驱动或 AO 运行错误，函数按错误类别决定入队、恢复或诊断升级。
 * @return 1 表示诊断错误属于需要原地等待清除的过温状态；0 表示诊断错误不属于需要原地等待清除的过温状态。
 */
static uint8_t AoOutput_IsOvertemperatureError(uint32_t error_code)
{
    return ((error_code == (uint32_t)AD5421_OVERTEMP_SHUTDOWN) ||
            (error_code == (uint32_t)AD5421_OVERTEMP_WARNING)) ? 1U : 0U;
}

/**
 * @brief 过温故障必须等待降温，不通过周期复位强行恢复。
 *
 * @param error_code 待记录、转换或判断的错误码。该值是 AD5421 驱动或 AO 运行错误，函数按错误类别决定入队、恢复或诊断升级。
 * @return 1 表示当前诊断错误允许周期复位恢复；过温错误必须等待降温并返回 0。
 */
static uint8_t AoOutput_IsDiagnosticRecoveryAllowed(uint32_t error_code)
{
    return (AoOutput_IsOvertemperatureError(error_code) != 0U) ? 0U : 1U;
}

/**
 * @brief 判断错误是否属于AO运行期驱动故障。
 *
 * @param error_code 待记录、转换或判断的错误码。该值是 AD5421 驱动或 AO 运行错误，函数按错误类别决定入队、恢复或诊断升级。
 * @return 1 表示错误属于AO运行期驱动故障；0 表示错误不属于AO运行期驱动故障。
 */
static uint8_t AoOutput_IsRuntimeDriverError(uint32_t error_code)
{
    if ((error_code == (uint32_t)AD5421_INIT_ERROR) ||
        (error_code == (uint32_t)AD5421_READBACK_ERROR) ||
        (error_code == (uint32_t)AD5421_INTERNAL_COMM_ERROR) ||
        (error_code == (uint32_t)AD5421_LOOP_CURRENT_HIGH) ||
        (error_code == (uint32_t)AD5421_LOOP_CURRENT_LOW) ||
        (error_code == (uint32_t)AD5421_LOOP_VOLTAGE_LOW) ||
        (error_code == (uint32_t)AD5421_SPI_TRANSFER_ERROR) ||
        (error_code == (uint32_t)AD5421_ACCESS_BUSY) ||
        (error_code == (uint32_t)AD5421_OVERTEMP_SHUTDOWN) ||
        (error_code == (uint32_t)AD5421_OVERTEMP_WARNING)) {
        return 1U;
    }
    return 0U;
}

/**
 * @brief 记录AO驱动故障；运行期由来源锁存立即禁止运动，保留后台恢复流程。
 *
 * @details 调用场景：初始化或诊断失败传NULL；写电流失败传本轮待发布快照。
 * @note 关键约束：保留最近成功下发电流，写失败时仍发布本轮过程输入和比例。
 *
 * @param config 只读 AO 输出配置；包含工作与电流模式、过程量来源、量程、修正、阻尼、故障动作、上电电流、定点输出和仿真电流等持久参数。
 * @param runtime_base 驱动访问失败前的 AO 运行态基线，用于保留目标值并叠加故障状态。
 * @param now 本次判断使用的当前系统节拍，单位 ms；调用方在同一轮处理内复用该快照，避免多次取时造成边界漂移。
 * @param error_code 待记录、转换或判断的错误码。该值是 AD5421 驱动或 AO 运行错误，函数按错误类别决定入队、恢复或诊断升级。
 * @param preserve_driver_ready true 表示记录错误后保留 AO 驱动就绪状态，false 表示同时将驱动标记为不可用。
 * @return 可延后恢复的硬件故障记录后返回 NO_ERROR；STATE_SWITCH 和调用条件错误原样传播，不误记为硬件故障。
 */
static uint32_t AoOutput_RecordRuntimeDriverError(const AoOutputConfig *config,
                                                   const AoOutputRuntime *runtime_base,
                                                   uint32_t now,
                                                   uint32_t error_code,
                                                   uint8_t preserve_driver_ready)
{
    AoOutputRuntime next;
    AoCurrentModeLimits limits = AoOutput_GetModeLimits(config->current_mode);

    if ((error_code == (uint32_t)STATE_SWITCH) || (error_code == (uint32_t)SYSTEM_CALL_CONDITION_ERROR)) {
        /* 取消不发布失败目标；登记损坏也不能被后台硬件恢复策略吞掉。 */
        return error_code;
    }
    if (runtime_base != NULL) {
        next = *runtime_base;
    } else {
        AoOutput_GetRuntimeSnapshot(&next);
    }
    if (preserve_driver_ready == 0U) {
        ao_output_driver_ready = 0U;
    }
    next.target_mA_x1000 = AoOutput_RequiresSafetyAlarm(config) ?
        (AO_SAFETY_ALARM_CURRENT_MA_X100 * 10U) : (limits.fault_max_mA_x100 * 10U);
    if (AoOutput_RequiresSafetyAlarm(config)) {
        next.process_valid = 0U;
        next.process_value_01mm = 0;
        next.percent_x100 = 0;
        if (next.last_sent_mA_x1000 != (AO_SAFETY_ALARM_CURRENT_MA_X100 * 10U)) {
            next.last_sent_mA_x1000 = 0U;
            next.last_sent_tick = 0U;
        }
    }
    next.source = (uint32_t)AO_OUTPUT_SOURCE_DRIVER_ERROR;
    next.driver_fault_flags = AD5421_GetFaultFlags();
    next.driver_fault_register = AD5421_GetFaultRegister();
    next.last_update_tick = now;
    next.last_error_code = error_code;
    next.simulation_enabled = ao_simulation_enabled;
    next.dac_readback_mA_x100 = 0U;
    next.dac_readback_valid = 0U;
    next.applied_generation = 0U;
    next.update_counter++;
    AoOutput_CommitRuntime(&next);
    AoOutput_QueueDriverError(error_code);
    /* 详细现场继续由既有诊断出口打印，重试节流返回不再被重复描述为实际驱动访问。 */
    return (uint32_t)NO_ERROR;
}

/**
 * @brief 按当前工作模式选择芯片初始化时应保持的禁用、固定或初始基础电流。
 *
 * @param config 只读 AO 输出配置；包含工作与电流模式、过程量来源、量程、修正、阻尼、故障动作、上电电流、定点输出和仿真电流等持久参数。
 * @return 返回 AD5421 初始化阶段使用的基础电流，单位 0.01 mA。
 */
static uint32_t AoOutput_GetInitialBaseCurrent(const AoOutputConfig *config)
{
    if (config->work_mode == (uint32_t)AO_WORK_MODE_DISABLED) {
        return AO_DISABLED_CURRENT_MA_X100;
    }
    if (AoOutput_RequiresSafetyAlarm(config)) {
        return AO_SAFETY_ALARM_CURRENT_MA_X100;
    }
    if (config->current_mode == (uint32_t)AO_CURRENT_MODE_FIXED) {
        return config->fixed_current_mA_x100;
    }
    return config->power_on_current_mA_x100;
}

/* 与初始基础电流共用同一配置快照，安全待机不标成普通固定或初始。 */
static AoOutputSource AoOutput_GetInitialSource(const AoOutputConfig *config)
{
    if (config->work_mode == (uint32_t)AO_WORK_MODE_DISABLED) {
        return AO_OUTPUT_SOURCE_DISABLED;
    }
    if (AoOutput_RequiresSafetyAlarm(config)) {
        return AoOutput_SafetyAlarmSource(config);
    }
    return (config->current_mode == (uint32_t)AO_CURRENT_MODE_FIXED) ?
        AO_OUTPUT_SOURCE_FIXED : AO_OUTPUT_SOURCE_INITIAL;
}

/**
 * @brief 按需初始化AD5421并缓存驱动可用状态。
 *
 * @param now 本次判断使用的当前系统节拍，单位 ms；调用方在同一轮处理内复用该快照，避免多次取时造成边界漂移。
 * @param allow_init 允许初始化。
 * @param initial_mA_x1000 AD5421 初始化完成后准备输出的起始电流，单位 0.001 mA。
 * @return NO_ERROR 表示 AD5421 已处于可写状态；初始化被禁用或无法完成时返回 AD5421_INIT_ERROR，其他值为复位、SPI、回读或器件诊断错误。
 */
static uint32_t AoOutput_EnsureDriverReady(uint32_t now,
                                           uint8_t allow_init,
                                           uint32_t initial_mA_x1000)
{
    uint32_t ret;

    if (ao_output_driver_ready != 0U) {
        return (uint32_t)NO_ERROR;
    }
    if (allow_init == 0U) {
        return (uint32_t)AD5421_INIT_ERROR;
    }
    if ((ao_output_driver_retry_valid != 0U) &&
        ((now - ao_output_last_driver_retry_tick) < AO_OUTPUT_DIAG_INTERVAL_MS)) {
        return (uint32_t)AD5421_INIT_ERROR;
    }

    /* 初始化失败也可能已开启保护，保守保留后续关闭义务。 */
    ao_output_protection_pending = 1U;
    ret = AD5421_InitProtectedCurrentX1000(AoOutput_ClampHardwareCurrent(initial_mA_x1000));
    if ((ret == (uint32_t)STATE_SWITCH) || (ret == (uint32_t)SYSTEM_CALL_CONDITION_ERROR)) {
        /* 没有完成初始化，不能更新重试节拍或宣告先前故障恢复。 */
        return ret;
    }
    ao_output_driver_retry_valid = 1U;
    ao_output_last_driver_retry_tick = now;
    if (ret == (uint32_t)NO_ERROR) {
        ao_output_driver_ready = 1U;
        ao_output_runtime_monitor_armed = 1U;
        ao_output_driver_retry_valid = 0U;
        ao_output_diag_valid = 0U;
        ao_output_last_diag_tick = 0U;
        ao_output_last_diag_error = (uint32_t)NO_ERROR;
        AoOutput_ResetRecoverState();
        ao_output_last_recover_target_mA_x1000 = initial_mA_x1000;
        if (((
                (ao_output_diag_fault_active != 0U)) ? 1 : ((
                (ao_output_runtime_fault_code != (uint32_t)NO_ERROR)) ? 1 : 0))) {
            ao_output_recovery_verify_pending = 1U;
            ao_output_recovery_verify_tick = now;
            ao_output_recovery_verify_error_code =
                (ao_output_runtime_fault_code != (uint32_t)NO_ERROR) ?
                ao_output_runtime_fault_code : ao_output_diag_active_error_code;
        }
    } else if (AoOutput_IsOvertemperatureError(ret) != 0U) {
        ao_output_driver_ready = 1U;
        ao_output_driver_retry_valid = 0U;
    } else { /* No action. */ }
    return ret;
}

/**
 * @brief 按节流周期轮询AD5421诊断。
 *
 * @param now 本次判断使用的当前系统节拍，单位 ms；调用方在同一轮处理内复用该快照，避免多次取时造成边界漂移。
 * @return 返回最近一次 AD5421 诊断对应的整机错误码；未到轮询周期时沿用上次结果。
 */
static uint32_t AoOutput_PollDiagnosticsThrottled(uint32_t now)
{
    uint32_t ret;

    if ((ao_output_diag_valid != 0U) &&
        ((now - ao_output_last_diag_tick) < AO_OUTPUT_DIAG_INTERVAL_MS)) {
        return ao_output_last_diag_error;
    }
    ret = AD5421_PollDiagnostics();
    if ((ret == (uint32_t)STATE_SWITCH) || (ret == (uint32_t)SYSTEM_CALL_CONDITION_ERROR)) {
        /* 未取得故障寄存器结果，保留最近一次实际诊断而不是缓存取消。 */
        return ret;
    }
    ao_output_diag_valid = 1U;
    ao_output_last_diag_tick = now;
    ao_output_last_diag_error = ret;
    return ao_output_last_diag_error;
}

/**
 * @brief 目标变化立即写，目标不变每秒刷新，失败目标按周期重试。
 *
 * @param now 本次判断使用的当前系统节拍，单位 ms；调用方在同一轮处理内复用该快照，避免多次取时造成边界漂移。
 * @param target_mA_x1000 目标电流定点值，单位 0.001 mA。
 * @return 1 表示目标变化、刷新周期到期或失败目标需要重试；本周期无需写入时返回 0。
 */
static uint8_t AoOutput_ShouldWriteCurrent(uint32_t now, uint32_t target_mA_x1000)
{
    if (ao_output_direct_test_rewrite_pending != 0U) {
        /* 即使等于最近实发历史，也要重新写出，不能沿用测试前的保持判断。 */
        return 1U;
    }
    if (target_mA_x1000 != ao_output_runtime.last_sent_mA_x1000) {
        if ((ao_output_write_attempt_valid == 0U) ||
            (target_mA_x1000 != ao_output_last_write_attempt_mA_x1000)) {
            return 1U;
        }
        return ((now - ao_output_last_write_attempt_tick) >= AO_OUTPUT_REFRESH_INTERVAL_MS) ? 1U : 0U;
    }
    return ((now - ao_output_runtime.last_sent_tick) >= AO_OUTPUT_REFRESH_INTERVAL_MS) ? 1U : 0U;
}

/**
 * @brief 初始化AO；上电禁用不访问芯片，开启转关闭先确认保护关闭，启用态写入初始目标。
 *
 * @return NO_ERROR 表示禁用态已发布或启用态AO已完成初始化；配置校验失败返回缓存的参数错误，AD5421启动、写电流或诊断失败返回对应驱动错误。
 */
/*
 * 函数用途：在发布关闭态或允许关闭态直接测试前结清芯片保护关闭义务。
 * 调用场景：持有整次普通 AO 登记；每次调用最多尝试一次控制写及回读。
 * 关键约束：上电即关闭时零 SPI；失败不清待决标志、不伪报关闭成功。
 */
static uint32_t AoOutput_StopCommunicationProtection(const AoOutputConfig *config, uint32_t now)
{
    uint32_t ret;

    if (ao_output_protection_pending == 0U) {
        return (uint32_t)NO_ERROR;
    }
    ret = AD5421_DisableCommunicationProtection();
    if (ret == (uint32_t)NO_ERROR) {
        ao_output_protection_pending = 0U;
        ao_output_driver_ready = 0U;
    } else if ((ret != (uint32_t)STATE_SWITCH) && (ret != (uint32_t)SYSTEM_CALL_CONDITION_ERROR)) {
        /* 软件仍持有待关闭义务；器件故障需保留在原运行态与延后日志中。 */
        (void)AoOutput_RecordRuntimeDriverError(config, NULL, now, ret, 0U);
    } else {
        /* 所有权关闭/登记故障不提升为器件故障，仍保留义务以便收容。 */
    }
    return ret;
}

uint32_t AoOutput_Init(void)
{
    AoOutputConfig config;
    uint32_t config_generation;
    AoOutputRuntime next = {0};
    uint32_t now;
    uint32_t initial_base_mA_x100;
    uint32_t initial_target_mA_x1000;
    uint32_t ret;
    AoOutputSource initial_source;
    const SafetyOutputAccessResult access_result = AoOutput_TryEnterUpdate();

    if (access_result != SAFETY_OUTPUT_ACCESS_GRANTED) {
        if (access_result == SAFETY_OUTPUT_ACCESS_BUSY) {
            return ao_output_runtime.last_error_code;
        }
        /* 只把主动关闭识别为取消；无效或故障登记必须向调用者报告失败。 */
        return (uint32_t)((access_result == SAFETY_OUTPUT_ACCESS_CLOSED) ? STATE_SWITCH : SYSTEM_CALL_CONDITION_ERROR);
    }
    now = HAL_GetTick();
    ao_output_initialized = 1U;
    ao_output_driver_ready = 0U;
    ao_output_driver_retry_valid = 0U;
    ao_output_diag_valid = 0U;
    ao_output_write_attempt_valid = 0U;
    ao_last_process_valid = 0U;
    ao_last_process_base_current_mA_x100 = 0U;
    ao_last_process_value_01mm = 0;
    ao_last_process_percent_x100 = 0;
    ao_config_snapshot_valid = 0U;
    ao_filter_initialized = 0U;
    (void)memset(ao_process_samples, 0, sizeof(ao_process_samples));
    ao_simulation_enabled = 0U;

    AoOutput_GetConfigSnapshot(&config, &config_generation);
    AoOutput_HandleConfigTransition(&config);
    initial_base_mA_x100 = AoOutput_GetInitialBaseCurrent(&config);
    initial_source = AoOutput_GetInitialSource(&config);
    initial_target_mA_x1000 = AoOutput_ApplyCurrentCorrection(&config,
                                                             initial_source,
                                                             initial_base_mA_x100);
    if (config.work_mode == (uint32_t)AO_WORK_MODE_DISABLED) {
        /* 电流环可能开路且AD5421无有效应答，禁用态不得触发任何芯片访问。 */
        ret = AoOutput_StopCommunicationProtection(&config, now);
        if (ret != (uint32_t)NO_ERROR) {
            return AoOutput_LeaveUpdate(ret);
        }
        AoOutput_EnterDisabledState(now, initial_target_mA_x1000, config_generation);
        return AoOutput_LeaveUpdate((uint32_t)NO_ERROR);
    }
    next.target_mA_x1000 = initial_target_mA_x1000;
    next.last_sent_mA_x1000 = 0U;
    next.source = (uint32_t)initial_source;
    next.last_update_tick = now;
    next.simulation_enabled = 0U;
    next.dac_readback_valid = 0U;

    ret = AoOutput_EnsureDriverReady(now, 1U, initial_target_mA_x1000);
    if ((ret == (uint32_t)NO_ERROR) && AoOutput_RequiresSafetyAlarm(&config)) {
        ret = AD5421_VerifyDacCurrentX1000(initial_target_mA_x1000);
        if (ret == (uint32_t)NO_ERROR) {
            next.dac_readback_mA_x100 = initial_target_mA_x1000 / 10U;
            next.dac_readback_valid = 1U;
        }
    }
    if ((ret == (uint32_t)STATE_SWITCH) || (ret == (uint32_t)SYSTEM_CALL_CONDITION_ERROR)) {
        /* 本轮没有可发布的初始化结果，保留原运行快照并统一归还登记。 */
        return AoOutput_LeaveUpdate(ret);
    }
    next.driver_fault_flags = AD5421_GetFaultFlags();
    next.driver_fault_register = AD5421_GetFaultRegister();
    next.last_error_code = ret;
    if (ret == (uint32_t)NO_ERROR) {
        next.last_sent_mA_x1000 = initial_target_mA_x1000;
        next.last_sent_tick = now;
        next.applied_generation = config_generation;
        ao_output_last_write_attempt_generation = config_generation;
        next.update_counter = 1U;
        AoOutput_CommitRuntime(&next);
        return AoOutput_LeaveUpdate((uint32_t)NO_ERROR);
    }

    next.source = (uint32_t)AO_OUTPUT_SOURCE_DRIVER_ERROR;
    next.update_counter = 1U;
    AoOutput_CommitRuntime(&next);
    AoOutput_QueueDriverError(ret);
    return AoOutput_LeaveUpdate(ret);
}

/**
 * @brief 执行AO固定优先级状态机并刷新AD5421。
 *
 * 函数在 AO 子系统尚未初始化时无操作返回；初始化后先取得一致的配置快照并处理配置切换。上电禁用态不访问 AD5421；若此前可能已开启保护，先有界关闭并回读，再发布禁用状态。
 * 启用态按固定或上电初始来源计算经电流修正后的 AD5421 初始化目标；驱动未就绪时根据 allow_driver_init 决定是否执行初始化，随后限频读取诊断。非过温故障可按恢复间隔对最近成功目标执行一次 AD5421
 * 恢复，过温告警或关断只等待温度恢复，不周期复位器件。
 * 本轮基础目标严格按禁用、整机故障、仿真、固定电流、有效过程量的优先级选择；过程样本无效时优先保持最近一次已经成功写入的过程目标，没有历史值才回退到上电电流。
 * 目标选择阶段只产生未经修正的基础电流，随后统一执行一次零点或增益修正并钳位到硬件范围；只有变化量或刷新周期要求写入时才访问 AD5421。
 * 过程目标必须在 AD5421 写入成功后才进入保持缓存；写入或诊断失败仍发布本轮输入、比例、故障寄存器和最近成功电流到运行快照，但不会把失败目标伪装成已下发值。
 *
 * @param allow_driver_init 非 0 允许在 AD5421 尚未就绪时执行初始化并下发初始电流；0 禁止初始化，驱动未就绪时返回 AD5421_INIT_ERROR。
 * @return NO_ERROR 表示本轮无需动作或目标已保持或成功刷新；其他值为 AD5421 初始化、诊断恢复、目标选择或电流写入错误，并已同步记录到 AO 运行快照。
 * @note 本函数不自行获取 AO 重入锁；普通任务经 AoOutput_TryEnterUpdate，PendSV 经合并请求消费入口，
 *       两者都先在短临界区取得整次更新登记并设置 ao_output_update_busy，最后提交运行态后才归还。
 */
static uint32_t AoOutput_UpdateInternal(uint8_t allow_driver_init)
{
    AoOutputConfig config;
    uint32_t config_generation;
    AoOutputRuntime next;
    AoOutputSource source = AO_OUTPUT_SOURCE_INITIAL;
    uint32_t now;
    uint32_t initial_base_mA_x100;
    uint32_t initial_target_mA_x1000;
    uint32_t base_target_mA_x100 = 400U;
    uint32_t target_mA_x1000 = 4000U;
    uint32_t process_valid = 0U;
    uint32_t ret;
    uint32_t diag_ret;
    int32_t process_value_01mm = 0;
    int32_t percent_x100 = 0;
    uint8_t should_send;
    uint8_t process_write_succeeded = 0U;
    uint8_t recovery_verified = 0U;
    uint32_t previous_source;

    ao_output_recovery_release_pending = 0U;
    if (ao_output_initialized == 0U) {
        return (uint32_t)NO_ERROR;
    }
    AoOutput_GetConfigSnapshot(&config, &config_generation);
    AoOutput_HandleConfigTransition(&config);
    now = HAL_GetTick();
    initial_base_mA_x100 = AoOutput_GetInitialBaseCurrent(&config);
    initial_target_mA_x1000 = AoOutput_ApplyCurrentCorrection(
            &config,
            AoOutput_GetInitialSource(&config),
            initial_base_mA_x100);
    if (config.work_mode == (uint32_t)AO_WORK_MODE_DISABLED) {
        /* 禁用态只发布软件运行状态，不初始化、诊断或写入AD5421。 */
        ret = AoOutput_StopCommunicationProtection(&config, now);
        if (ret != (uint32_t)NO_ERROR) {
            return ret;
        }
        AoOutput_EnterDisabledState(now, initial_target_mA_x1000, config_generation);
        return (uint32_t)NO_ERROR;
    }
    ret = AoOutput_EnsureDriverReady(now, allow_driver_init, initial_target_mA_x1000);
    if (ret != (uint32_t)NO_ERROR) {
        return AoOutput_RecordRuntimeDriverError(&config,
                                                  NULL,
                                                  now,
                                                  ret,
                                                  AoOutput_IsOvertemperatureError(ret));
    }

    if (ao_output_recovery_verify_pending != 0U) {
        if ((uint32_t)(now - ao_output_recovery_verify_tick) <
            AO_OUTPUT_RECOVERY_VERIFY_DELAY_MS) {
            return (uint32_t)NO_ERROR;
        }
        diag_ret = AD5421_PollDiagnostics();
        if ((diag_ret == (uint32_t)STATE_SWITCH) || (diag_ret == (uint32_t)SYSTEM_CALL_CONDITION_ERROR)) {
            /* 恢复验证尚未完成，不能清掉待验证状态或发出恢复通知。 */
            return diag_ret;
        }
        ao_output_diag_valid = 1U;
        ao_output_last_diag_tick = now;
        ao_output_last_diag_error = diag_ret;
        if (diag_ret == (uint32_t)NO_ERROR) {
            /* 健康读回只完成第一步；必须再真实写入当前目标后才能解除运行锁存。 */
            recovery_verified = 1U;
        } else {
            ao_output_recovery_verify_error_code = (uint32_t)NO_ERROR;
            return AoOutput_RecordRuntimeDriverError(
                    &config,
                    NULL,
                    now,
                    diag_ret,
                    AoOutput_IsOvertemperatureError(diag_ret));
        }
    }

    diag_ret = AoOutput_PollDiagnosticsThrottled(now);
    if ((diag_ret == (uint32_t)STATE_SWITCH) || (diag_ret == (uint32_t)SYSTEM_CALL_CONDITION_ERROR)) {
        /* 关闭后的诊断取消不进入芯片复位恢复链。 */
        return diag_ret;
    }
    if (diag_ret != (uint32_t)NO_ERROR) {
        /* 安全待机恢复不能回写切换前的普通电流。 */
        uint32_t recover_target_mA_x1000 = AoOutput_RequiresSafetyAlarm(&config) ?
            initial_target_mA_x1000 : ao_output_runtime.last_sent_mA_x1000;
        uint32_t recover_ret = diag_ret;

        /* 先保存真实诊断并锁存运行故障；立即重初始化成功仍须完成后续健康复验。 */
        (void)AoOutput_RecordRuntimeDriverError(&config, NULL, now, diag_ret,
                                                AoOutput_IsOvertemperatureError(diag_ret));
        if (recover_target_mA_x1000 == 0U) {
            recover_target_mA_x1000 = initial_target_mA_x1000;
        }
        if ((AoOutput_IsDiagnosticRecoveryAllowed(diag_ret) != 0U) &&
            (AoOutput_ShouldRecover(now) != 0U)) {
            recover_ret = AD5421_InitProtectedCurrentX1000(recover_target_mA_x1000);
            if ((recover_ret == (uint32_t)STATE_SWITCH) || (recover_ret == (uint32_t)SYSTEM_CALL_CONDITION_ERROR)) {
                /* 取消只传播控制结果，刚记录的真实故障继续锁存。 */
                return recover_ret;
            }
            ao_output_recover_valid = 1U;
            ao_output_last_recover_tick = now;
            if (recover_ret == (uint32_t)NO_ERROR) {
                ao_output_driver_ready = 1U;
                ao_output_diag_valid = 1U;
                ao_output_last_diag_tick = now;
                ao_output_last_diag_error = diag_ret;
                ao_output_write_attempt_valid = 0U;
                ao_output_last_recover_target_mA_x1000 = recover_target_mA_x1000;
                ao_output_recovery_verify_pending = 1U;
                ao_output_recovery_verify_tick = now;
                ao_output_recovery_verify_error_code = diag_ret;
                return (uint32_t)NO_ERROR;
            }
        }
        if (recover_ret != diag_ret) {
            return AoOutput_RecordRuntimeDriverError(&config,
                                                      NULL,
                                                      now,
                                                      recover_ret,
                                                      AoOutput_IsOvertemperatureError(diag_ret));
        }
        return (uint32_t)NO_ERROR;
    }

    ret = AoOutput_SelectTarget(&config,
                                now,
                                &source,
                                &base_target_mA_x100,
                                &process_value_01mm,
                                &percent_x100,
                                &process_valid);
    if (ret != (uint32_t)NO_ERROR) {
        return ret;
    }
    /* 选择阶段只产生基础目标；修正阶段统一执行一次，保持缓存也只保存基础值。 */
    target_mA_x1000 = AoOutput_ApplyCurrentCorrection(&config,
                                                      source,
                                                      base_target_mA_x100);
    target_mA_x1000 = AoOutput_ClampHardwareCurrent(target_mA_x1000);
    /* 每笔新配置至少下发一次；同一笔失败仍遵循原有重试节拍。 */
    should_send = ((recovery_verified != 0U) ||
                   (ao_output_last_write_attempt_generation != config_generation)) ? 1U :
        AoOutput_ShouldWriteCurrent(now, target_mA_x1000);
    if (AoOutput_RequiresSafetyAlarm(&config) &&
        (ao_output_runtime.source != (uint32_t)source) &&
        (ao_output_runtime.source != (uint32_t)AO_OUTPUT_SOURCE_DRIVER_ERROR)) {
        /* 接受安全待机前必须写入本模式的报警目标，即使原电流恰好相同。 */
        should_send = 1U;
    }
    if ((source == AO_OUTPUT_SOURCE_PROCESS) &&
        (ao_last_process_valid == 0U)) {
        /* 首个有效过程目标即使等于初始电流，也要明确写入成功后才能建立保持缓存。 */
        should_send = 1U;
    }

    if ((should_send == 0U) && (ao_output_runtime.applied_generation != config_generation)) {
        /* 重试节流期间保留故障与未确认状态，直到本代下发真正成功。 */
        return (uint32_t)NO_ERROR;
    }
    AoOutput_GetRuntimeSnapshot(&next);
    previous_source = next.source;
    next.target_mA_x1000 = target_mA_x1000;
    next.source = (uint32_t)source;
    next.driver_fault_flags = AD5421_GetFaultFlags();
    next.driver_fault_register = AD5421_GetFaultRegister();
    next.last_error_code = (uint32_t)NO_ERROR;
    next.last_update_tick = now;
    next.process_value_01mm = process_value_01mm;
    next.percent_x100 = percent_x100;
    next.process_valid = process_valid;
    next.simulation_enabled = ao_simulation_enabled;

    if (should_send != 0U) {
        const bool verify_dac = AoOutput_RequiresSafetyAlarm(&config);
        next.dac_readback_mA_x100 = 0U;
        next.dac_readback_valid = 0U;
        ret = AD5421_SetCurrentX1000(target_mA_x1000);
        if ((ret == (uint32_t)NO_ERROR) && verify_dac) {
            ret = AD5421_VerifyDacCurrentX1000(target_mA_x1000);
            if (ret == (uint32_t)NO_ERROR) {
                next.dac_readback_mA_x100 = target_mA_x1000 / 10U;
                next.dac_readback_valid = 1U;
            }
        }
        if ((ret == (uint32_t)STATE_SWITCH) || (ret == (uint32_t)SYSTEM_CALL_CONDITION_ERROR)) {
            /* 未下发的本轮目标不能进入运行快照、保持缓存或写入重试记录。 */
            return ret;
        }
        ao_output_write_attempt_valid = 1U;
        ao_output_last_write_attempt_generation = config_generation;
        ao_output_last_write_attempt_tick = now;
        ao_output_last_write_attempt_mA_x1000 = target_mA_x1000;
        next.driver_fault_flags = AD5421_GetFaultFlags();
        next.driver_fault_register = AD5421_GetFaultRegister();
        if (ret == (uint32_t)NO_ERROR) {
            next.last_sent_mA_x1000 = target_mA_x1000;
            next.last_sent_tick = now;
            next.applied_generation = config_generation;
            /* 仅本次业务目标实际写入成功，才结清直接测试改变芯片后的重写义务。 */
            ao_output_direct_test_rewrite_pending = 0U;
            if (source == AO_OUTPUT_SOURCE_PROCESS) {
                process_write_succeeded = 1U;
            }
            ao_output_last_recover_target_mA_x1000 = target_mA_x1000;
        } else {
            return AoOutput_RecordRuntimeDriverError(&config,
                                                      &next,
                                                      now,
                                                      ret,
                                                      AoOutput_IsOvertemperatureError(ret));
        }
    }

    if (process_write_succeeded != 0U) {
        /* 只缓存AD5421已确认成功接受的过程目标及其同轮输入快照。 */
        ao_last_process_base_current_mA_x100 = base_target_mA_x100;
        ao_last_process_value_01mm = process_value_01mm;
        ao_last_process_percent_x100 = percent_x100;
        ao_last_process_valid = 1U;
    }
    next.update_counter++;
    AoOutput_QueueSourceTransition(previous_source,
                                   &next,
                                   &config,
                                   base_target_mA_x100);
    AoOutput_CommitRuntime(&next);
    if (recovery_verified != 0U) {
        /* 完成诊断、当前配置计算和实际写入后才发布恢复，不放行失败或取消的目标。 */
        ao_output_recovery_release_pending = 1U;
    }
    return (uint32_t)NO_ERROR;
}

/**
 * @brief 带重入保护地执行一次任务态AO刷新。
 *
 * @return 返回 AO 刷新结果码；可延后恢复的运行期驱动错误被记录后返回 NO_ERROR，其他失败原样传播。
 */
uint32_t AoOutput_Update(void)
{
    uint32_t ret;
    const SafetyOutputAccessResult access_result = AoOutput_TryEnterUpdate();

    if (access_result != SAFETY_OUTPUT_ACCESS_GRANTED) {
        if (access_result == SAFETY_OUTPUT_ACCESS_BUSY) {
            ret = ao_output_runtime.last_error_code;
            return (AoOutput_IsRuntimeDriverError(ret) != 0U) ? (uint32_t)NO_ERROR : ret;
        }
        /* 取消不是硬件故障；登记异常不能沿用旧 NO_ERROR 隐藏失败。 */
        return (uint32_t)((access_result == SAFETY_OUTPUT_ACCESS_CLOSED) ? STATE_SWITCH : SYSTEM_CALL_CONDITION_ERROR);
    }
    ret = AoOutput_UpdateInternal(1U);
    return AoOutput_LeaveUpdate(ret);
}

/*
 * 函数用途：在自动输出关闭时占有整次服务登记，允许线程态直接电流测试。
 * 调用场景：串口测试暂停定时刷新后、首次访问 AD5421 前调用。
 * 关键约束：不访问芯片；不清样本、阻尼、仿真和故障历史；成功后必须配对 End。
 */
uint32_t AoOutput_BeginDirectTest(void)
{
    AoOutputConfig config;
    uint32_t ret;
    uint32_t primask;
    SafetyOutputAccessResult access_result;

    if (__get_IPSR() != 0U) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    access_result = AoOutput_TryEnterUpdate();
    if (access_result != SAFETY_OUTPUT_ACCESS_GRANTED) {
        /* 忙或登记异常不能沿用上轮成功，关闭仍是非故障取消。 */
        return (uint32_t)((access_result == SAFETY_OUTPUT_ACCESS_CLOSED) ?
            STATE_SWITCH : SYSTEM_CALL_CONDITION_ERROR);
    }
    AoOutput_GetConfigSnapshot(&config, NULL);
    if (config.work_mode != (uint32_t)AO_WORK_MODE_DISABLED) {
        if ((__get_IPSR() == 0U) && ((__get_PRIMASK() | __get_BASEPRI() | __get_FAULTMASK()) == 0U)) {
            /* 本文件提示输出仅供观察，不参与动作或故障判断。 */ (void)printf("模拟量直接测试拒绝	原因：自动输出尚未关闭或模式无效	工作模式：%lu\r\n", (uint32_t)config.work_mode);
        }
        ret = (uint32_t)((config.work_mode <= (uint32_t)AO_WORK_MODE_SAFETY_OUTPUT) ?
            STATE_SWITCH : PARAM_RANGE_ERROR);
        return AoOutput_LeaveUpdate(ret);
    }

    ret = AoOutput_StopCommunicationProtection(&config, HAL_GetTick());
    if (ret != (uint32_t)NO_ERROR) {
        return AoOutput_LeaveUpdate(ret);
    }
    ao_output_driver_ready = 0U;
    ao_output_driver_retry_valid = 0U;
    ao_output_diag_valid = 0U;
    ao_output_write_attempt_valid = 0U;
    AoOutput_ResetRecoverState();
    ao_output_direct_test_rewrite_pending = 1U;
    primask = __get_PRIMASK();
    __disable_irq();
    ao_output_runtime.dac_readback_valid = 0U;
    __set_PRIMASK(primask);
    ao_output_direct_test_active = 1U;
    return (uint32_t)NO_ERROR;
}

/*
 * 函数用途：结束已占有的直接测试，并按当前开启配置恢复普通业务电流。
 * 调用场景：测试的统一退出处，恢复定时请求之前调用；可能执行原驱动初始化和诊断。
 * 关键约束：关闭时仅归还登记、无 SPI；不全量初始化服务；待重写或复验不返回恢复成功。
 */
uint32_t AoOutput_EndDirectTest(void)
{
    AoOutputConfig config;
    uint32_t ret = (uint32_t)NO_ERROR;

    if (((
            (__get_IPSR() != 0U)) ? 1 : ((((
            (((ao_output_direct_test_active == 0U)) ? 1 : (((ao_output_update_busy == 0U)) ? 1 : 0))) != 0)) ? 1 : 0))) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    AoOutput_GetConfigSnapshot(&config, NULL);
    if (config.work_mode > (uint32_t)AO_WORK_MODE_SAFETY_OUTPUT) {
        ret = (uint32_t)PARAM_RANGE_ERROR;
    } else if (config.work_mode != (uint32_t)AO_WORK_MODE_DISABLED) {
        if (ao_output_initialized == 0U) {
            /* 保留关闭态旧独立测试，不把服务尚未初始化伪装为自动输出已经恢复。 */
            ret = (uint32_t)AD5421_INIT_ERROR;
        } else {
            ret = AoOutput_UpdateInternal(1U);
        }
    } else {
        /* 关闭态不运行清业务状态的分支；未来开启仍须结清重写义务。 */
    }
    ao_output_direct_test_active = 0U;
    ret = AoOutput_LeaveUpdate(ret);
    if (ret == (uint32_t)NO_ERROR) {
        /* 既有内部更新允许记录硬件故障后延后恢复，此处必须报告当前实际就绪状态。 */
        ret = AoOutput_CheckMeasurementStart();
    }
    if ((ret != (uint32_t)NO_ERROR) && (__get_IPSR() == 0U) &&
        ((__get_PRIMASK() | __get_BASEPRI() | __get_FAULTMASK()) == 0U)) {
        (void)printf("模拟量直接测试退出未就绪	返回：0x%08lX	工作模式：%lu	说明：未确认自动输出恢复\r\n",
            (uint32_t)ret, (uint32_t)config.work_mode);
    }
    return ret;
}

/**
 * @brief 暂停定时触发的 AO 自动刷新。
 *
 * @details 调用场景：串口 AO 正式测试直接访问 AD5421 前调用。
 * @note 关键约束：只影响 TIM4 请求和 PendSV 延后刷新，不影响继电器和前台 AO 调用。
 */
void AoOutput_SuspendTimerRefresh(void)
{
    uint32_t primask;

    primask = __get_PRIMASK();
    __disable_irq();
    ao_output_timer_suspend_count += 1U;
    __set_PRIMASK(primask);
}

/**
 * @brief 恢复定时触发的 AO 自动刷新。
 *
 * @details 调用场景：串口 AO 正式测试退出前调用。
 * @note 关键约束：按计数恢复；如果暂停期间已有请求，则重新挂起 PendSV。
 */
void AoOutput_ResumeTimerRefresh(void)
{
    uint32_t primask;
    uint8_t should_pend = 0U;

    primask = __get_PRIMASK();
    __disable_irq();
    if (ao_output_timer_suspend_count > 0U) {
        ao_output_timer_suspend_count -= 1U;
    }
    if (((
            (ao_output_timer_suspend_count == 0U)) ? ((
            (SafetyOutputAccess_HasPendingOrdinaryAoRefresh() != 0U)) ? 1 : 0) : 0)) {
        should_pend = 1U;
    }
    __set_PRIMASK(primask);

    if (should_pend != 0U) {
        AoOutput_PendDeferredRefresh();
    }
}

/**
 * @brief 由 TIM4 中断请求一次 AO 延后刷新。
 *
 * @details 调用场景：TIM4_IRQHandler 在继电器刷新后调用。
 * @note 关键约束：只置位请求并挂起 PendSV，不访问 AD5421、不打印、不阻塞。
 */
/*
 * 函数用途：250 ms 请求只维护通信和诊断，不重新计算过程目标或推进阻尼。
 * 调用场景：PendSV 已持有普通 AO 服务登记，驱动打印已被抑制。
 * 关键约束：故障寄存器读的第二帧为 NOP；超时后显式回读，不以 NOP 假称恢复。
 */
static uint32_t AoOutput_ProcessCommunicationInternal(void)
{
    AoOutputConfig config;
    uint32_t ret;
    uint32_t now;

    if (ao_output_initialized == 0U) {
        return (uint32_t)NO_ERROR;
    }
    AoOutput_GetConfigSnapshot(&config, NULL);
    now = HAL_GetTick();
    if (config.work_mode == (uint32_t)AO_WORK_MODE_DISABLED) {
        if (ao_output_protection_pending == 0U) {
            return (uint32_t)NO_ERROR;
        }
        /* 只做已批准的开启转关闭交接，不运行过程计算。 */
        return AoOutput_StopCommunicationProtection(&config, now);
    }
    if (config.work_mode > (uint32_t)AO_WORK_MODE_SAFETY_OUTPUT) {
        return (uint32_t)PARAM_RANGE_ERROR;
    }
    if ((((ao_output_driver_ready == 0U)) ? 1 : (((ao_output_protection_pending == 0U)) ? 1 : 0))) {
        /* 初始化/恢复仍由原业务节拍负责，不能由后台通信冒充就绪。 */
        return (uint32_t)NO_ERROR;
    }
    ret = AD5421_PollDiagnostics();
    if ((ret == (uint32_t)STATE_SWITCH) || (ret == (uint32_t)SYSTEM_CALL_CONDITION_ERROR)) {
        return ret;
    }
    if (ret != (uint32_t)NO_ERROR) {
        (void)AoOutput_RecordRuntimeDriverError(&config, NULL, now, ret,
                                                AoOutput_IsOvertemperatureError(ret));
    }
    /* 正常通信不修改业务缓存或恢复待验状态，原业务诊断继续负责确认恢复。 */
    return ret;
}

/*
 * 函数用途：在既有 250 ms TIM4 节拍投递通信维护，与业务请求共用原登记。
 * 调用场景：TIM4 USER CODE；只操作 RAM 和 PendSV，不打印、不访问 SPI。
 * 关键约束：暂停或所有权关闭时不投递，不能绕开直接测试和关闭门禁。
 */
void AoOutput_RequestCommunicationFromTim4Isr(void)
{
    uint32_t primask;
    uint32_t requested;

    if (ao_output_timer_suspend_count != 0U) {
        return;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    requested = SafetyOutputAccess_RequestOrdinaryAoRefresh();
    if ((requested != 0U) &&
        (g_deviceParams.ao_output.work_mode == (uint32_t)AO_WORK_MODE_SAFETY_OUTPUT) &&
        (ao_output_runtime.applied_generation != ao_output_config_generation)) {
        /* 安全待机尚无确认时继续投递业务请求，由驱动原节流约束重试。 */
        ao_output_business_refresh_pending = 1U;
    }
    __set_PRIMASK(primask);
    if (requested != 0U) {
        AoOutput_PendDeferredRefresh();
    }
}

void AoOutput_RequestTimerRefreshFromTim4Isr(void)
{
    uint32_t primask;
    uint32_t requested;

    if (ao_output_timer_suspend_count != 0U) {
        return;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    requested = SafetyOutputAccess_RequestOrdinaryAoRefresh();
    if (requested != 0U) {
        ao_output_business_refresh_pending = 1U;
    }
    __set_PRIMASK(primask);
    if (requested != 0U) {
        /* 只挂起已登记的合并请求；关闭后的 TIM4 不再重新投递普通输出工作。 */
        AoOutput_PendDeferredRefresh();
    }
}

/*
 * 函数用途：投递已发布参数的AO应用请求并废弃前一代确认。
 * 调用场景：板间FC10完成AO参数事务后。
 * 关键约束：只修改RAM和挂起PendSV，无SPI、打印或等待。
 */
void AoOutput_RequestConfigApply(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    ao_output_config_generation++;
    if (ao_output_config_generation == 0U) {
        ao_output_config_generation = 1U;
    }
    ao_output_runtime.applied_generation = 0U;
    ao_output_runtime.dac_readback_valid = 0U;
    ao_output_last_write_attempt_generation = 0U;
    ao_output_business_refresh_pending = 1U;
    __set_PRIMASK(primask);
    AoOutput_RequestTimerRefreshFromTim4Isr();
}

/*
 * 函数用途：读取普通AO更新的在途标志。
 * 调用场景：参数事务发布AO变更前。
 * 关键约束：PendSV写入方不会与另一个前台调用并行；只读RAM。
 */
bool AoOutput_IsConfigApplyBusy(void)
{
    return ao_output_update_busy != 0U;
}


/**
 * @brief 处理 TIM4 请求的 AO 延后刷新。
 *
 * @details 调用场景：PendSV_Handler 最低优先级消费合并请求；250 ms只维护通信，原业务请求才计算并刷新目标。
 * @note 关键约束：会访问 AD5421 SPI；驱动内部打印被抑制，错误只记录到 AO 运行态和全局错误码。
 *
 * @return 返回本次延后刷新结果码；无待处理请求时返回上次运行态错误码，执行刷新时返回实际写入结果。
 */
uint32_t AoOutput_ProcessPendingTimerRefresh(void)
{
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
    uint8_t inherited_handled = 0U;
    const uint32_t inherited_result = AoOutput_EngineeringPollInherited(&inherited_handled);
    if (inherited_handled != 0U) { return inherited_result; }
#endif
    uint32_t primask;
    uint32_t ret;
    uint8_t trace_suppressed;
    uint8_t refresh_business;
    SafetyOutputAccessLease lease;

    if (ao_output_timer_suspend_count != 0U) {
        return ao_output_runtime.last_error_code;
    }

    primask = __get_PRIMASK();
    __disable_irq();
    if (SafetyOutputAccess_HasPendingOrdinaryAoRefresh() == 0U) {
        __set_PRIMASK(primask);
        return ao_output_runtime.last_error_code;
    }
    if ((((ao_output_update_busy != 0U)) ? 1 : (((AD5421_IsAccessBusy() != 0U)) ? 1 : 0))) {
        __set_PRIMASK(primask);
        return ao_output_runtime.last_error_code;
    }
    lease = SafetyOutputAccess_TakeOrdinaryAoRefresh();
    if (lease.result != SAFETY_OUTPUT_ACCESS_GRANTED) {
        /* 未取得登记不访问 SPI；正常关闭不报故障，耗尽或损坏必须传播失败。 */
        __set_PRIMASK(primask);
        if (lease.result == SAFETY_OUTPUT_ACCESS_CLOSED) {
            return (uint32_t)STATE_SWITCH;
        }
        if ((lease.result == SAFETY_OUTPUT_ACCESS_BUSY) ||
            (lease.result == SAFETY_OUTPUT_ACCESS_INVALID)) {
            return ao_output_runtime.last_error_code;
        }
        if (g_measurement.device_status.error_code == (uint32_t)NO_ERROR) {
            g_measurement.device_status.error_code = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
        }
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    ao_output_update_lease = lease;
    ao_output_update_busy = 1U;
    refresh_business = ao_output_business_refresh_pending;
    ao_output_business_refresh_pending = 0U;
    __set_PRIMASK(primask);

    trace_suppressed = AD5421_SetTraceSuppressed(1U);
    ret = (refresh_business != 0U) ? AoOutput_UpdateInternal(1U) :
        AoOutput_ProcessCommunicationInternal();
    (void)AD5421_SetTraceSuppressed(trace_suppressed);
    ret = AoOutput_LeaveUpdate(ret);

    if (((
            (ret != (uint32_t)NO_ERROR)) ? ((((
            ((
                (ret != (uint32_t)STATE_SWITCH)) ? ((
                (g_measurement.device_status.error_code == (uint32_t)NO_ERROR)) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) {
        g_measurement.device_status.error_code = ret;
    }

    return ret;
}

/**
 * @brief 返回 AD5421 故障快照中的阶段中文名称。
 *
 * @param stage 外设故障现场的诊断阶段编号；用于区分参数检查、总线访问、寄存器读写、回读核对和设备状态检查等失败位置。
 * @return 返回 AD5421 故障快照中的阶段中文名称对应的只读文本首地址；内容由当前输入或语言配置选择，调用方不得修改或释放。
 */
static const char *AoOutput_GetDiagnosticStageText(uint8_t stage)
{
    const char *qac_switch_result;

    switch (stage) {
    case AD5421_DIAG_STAGE_ACCESS_BUSY:
        qac_switch_result = "访问冲突";
        break;
    case AD5421_DIAG_STAGE_SPI_WRITE:
        qac_switch_result = "SPI写入";
        break;
    case AD5421_DIAG_STAGE_SPI_READ_COMMAND:
        qac_switch_result = "SPI读命令";
        break;
    case AD5421_DIAG_STAGE_SPI_READ_DATA:
        qac_switch_result = "SPI读数据";
        break;
    case AD5421_DIAG_STAGE_CONTROL_READBACK:
        qac_switch_result = "控制寄存器核对";
        break;
    case AD5421_DIAG_STAGE_FAULT_STATUS:
        qac_switch_result = "芯片故障状态";
        break;
    case AD5421_DIAG_STAGE_DAC_READBACK:
        qac_switch_result = "DAC码回读核对";
        break;
    default:
        qac_switch_result = "未记录";
        break;
    }
    return qac_switch_result;
}

/**
 * @brief 返回 AD5421 故障快照中的访问方向中文名称。
 *
 * @param direction 外设故障现场中的访问方向枚举；写方向、读方向和未指定方向分别使用对应模块的诊断常量编码。
 * @return 返回 AD5421 故障快照中的访问方向中文名称对应的只读文本首地址；内容由当前输入或语言配置选择，调用方不得修改或释放。
 */
static const char *AoOutput_GetDiagnosticDirectionText(uint8_t direction)
{
    if (direction == AD5421_DIAG_DIRECTION_WRITE) {
        return "写";
    }
    if (direction == AD5421_DIAG_DIRECTION_READ) {
        return "读";
    }
    return "无";
}

/**
 * @brief 返回 HAL 外设访问状态的中文名称。
 *
 * @param hal_status 状态。
 * @return 返回 HAL 外设访问状态的中文名称对应的只读文本首地址；内容由当前输入或语言配置选择，调用方不得修改或释放。
 */
static const char *AoOutput_GetHalStatusText(uint32_t hal_status)
{
    const char *qac_switch_result;

    switch (hal_status) {
    case (uint32_t)HAL_OK:
        qac_switch_result = "正常";
        break;
    case (uint32_t)HAL_ERROR:
        qac_switch_result = "访问错误";
        break;
    case (uint32_t)HAL_BUSY:
        qac_switch_result = "总线忙";
        break;
    case (uint32_t)HAL_TIMEOUT:
        qac_switch_result = "访问超时";
        break;
    default:
        qac_switch_result = "未知状态";
        break;
    }
    return qac_switch_result;
}

/* 返回 AO 运行态来源的可读名称。 */
static const char *AoOutput_GetSourceText(uint32_t source)
{
    const char *qac_switch_result;

    /* 保留现有目标枚举宽度的低位投影及日志兜底。 */
    const uintmax_t source_code = source;
    AoOutputSource selected_source;
    (void)memcpy((uint8_t *)&selected_source, (const uint8_t *)&source_code, sizeof(selected_source));
    switch (selected_source) {
    case AO_OUTPUT_SOURCE_INITIAL: qac_switch_result = "上电初始";
        break;
    case AO_OUTPUT_SOURCE_PROCESS: qac_switch_result = "过程量";
        break;
    case AO_OUTPUT_SOURCE_FAULT: qac_switch_result = "故障策略";
        break;
    case AO_OUTPUT_SOURCE_SIMULATION: qac_switch_result = "仿真";
        break;
    case AO_OUTPUT_SOURCE_FIXED: qac_switch_result = "固定电流";
        break;
    case AO_OUTPUT_SOURCE_DISABLED: qac_switch_result = "禁用";
        break;
    case AO_OUTPUT_SOURCE_DRIVER_ERROR: qac_switch_result = "驱动故障";
        break;
    case AO_OUTPUT_SOURCE_HOLD_LAST: qac_switch_result = "保持上次有效值";
        break;
    default: qac_switch_result = "未知来源";
        break;
    }
    return qac_switch_result;
}

/**
 * @brief 在主循环任务态统一输出 AD5421 故障、恢复和 AO 来源切换日志。
 *
 * @details 调用场景：App_MainLoop 每轮后台轻量检查阶段调用。
 * @note 关键约束：不得在 ISR 或 PendSV 中调用；持续相同故障不会重复刷屏。
 */
void AoOutput_ProcessDeferredDiagnostics(void)
{
    AD5421DiagnosticSnapshot error_snapshot = {0U};
    AD5421DiagnosticSnapshot recover_snapshot = {0U};
    AoOutputSourceTransition source_snapshot = {0};
    uint32_t error_code = (uint32_t)NO_ERROR;
    uint32_t recover_code = (uint32_t)NO_ERROR;
    uint32_t primask;
    uint8_t error_pending;
    uint8_t recover_pending;
    uint8_t source_pending;
    uint8_t error_runtime_latched = 0U;
    char detail[256];

    primask = __get_PRIMASK();
    __disable_irq();
    error_pending = (uint8_t)ao_output_diag_error_pending;
    recover_pending = (uint8_t)ao_output_diag_recover_pending;
    source_pending = (uint8_t)ao_output_source_transition_pending;
    if (error_pending != 0U) {
        error_snapshot = ao_output_diag_pending_error_snapshot;
        error_code = ao_output_diag_pending_error_code;
        error_runtime_latched = ao_output_diag_pending_error_runtime_latched;
        ao_output_diag_error_pending = 0U;
    }
    if (recover_pending != 0U) {
        recover_snapshot = ao_output_diag_pending_recover_snapshot;
        recover_code = ao_output_diag_pending_recover_code;
        ao_output_diag_recover_pending = 0U;
    }
    if (source_pending != 0U) {
        source_snapshot = ao_output_source_transition_snapshot;
        ao_output_source_transition_pending = 0U;
    }
    __set_PRIMASK(primask);

    if (source_pending != 0U) {
        (void)printf("模拟量输出\t来源切换\t%s(%lu)->%s(%lu)\t过程值=%ld(0.1mm)\t比例=%ld(0.01%%)\t故障策略=%lu\t故障电流=%lu(0.01mA)\t基础目标=%lu(0.01mA)\t修正=%ld(0.001mA)\t最终目标=%lu(0.001mA)\t实发=%lu(0.001mA)\t故障寄存器=0x%04lX\r\n",
               AoOutput_GetSourceText(source_snapshot.previous_source),
               (uint32_t)source_snapshot.previous_source,
               AoOutput_GetSourceText(source_snapshot.source),
               (uint32_t)source_snapshot.source,
               (int32_t)source_snapshot.process_value_01mm,
               (int32_t)source_snapshot.percent_x100,
               (uint32_t)source_snapshot.fault_mode,
               (uint32_t)source_snapshot.fault_current_mA_x100,
               (uint32_t)source_snapshot.base_target_mA_x100,
               (int32_t)source_snapshot.correction_mA_x1000,
               (uint32_t)source_snapshot.target_mA_x1000,
               (uint32_t)source_snapshot.last_sent_mA_x1000,
               (uint32_t)source_snapshot.fault_register);
    }

    if (error_pending != 0U) {
        (void)snprintf(detail,
                       sizeof(detail),
                       "阶段=%s，方向=%s，寄存器=0x%02X，底层状态=%s(%lu)，根因码=%lu，故障寄存器=0x%04lX，故障标志=0x%08lX，期望值=0x%04lX，实际值=0x%04lX",
                       AoOutput_GetDiagnosticStageText(error_snapshot.stage),
                       AoOutput_GetDiagnosticDirectionText(error_snapshot.direction),
                       (uint_fast32_t)error_snapshot.reg,
                       AoOutput_GetHalStatusText(error_snapshot.hal_status),
                       (uint32_t)error_snapshot.hal_status,
                       (uint32_t)error_snapshot.root_error_code,
                       (uint32_t)error_snapshot.fault_register,
                       (uint32_t)error_snapshot.fault_flags,
                       (uint32_t)error_snapshot.expected_value,
                       (uint32_t)error_snapshot.actual_value);
        /* 错误报警：AD5421故障定位；运行来源已锁存时明确已禁止电机，否则说明后台复验及启用电流时的启动复核。 */
        (void)printf("错误\t阶段：错误报警\t模块：%s\t操作：%s\t原因：%s\t处理：%s\t详情：%s\r\n",
            "模拟量输出",
            "AD5421故障定位",
            ErrorLog_GetReasonByCode(error_code),
            (error_runtime_latched != 0U) ?
                                "已锁存输出故障并禁止电机，后台复验输出" :
                                "后台复验输出，启用电流时测量入口复核",
            detail);
    }

    if (recover_pending != 0U) {
        (void)snprintf(detail,
                       sizeof(detail),
                       "原故障=%s，原阶段=%s，寄存器=0x%02X，故障寄存器=0x%04lX",
                       ErrorLog_GetCodeName(recover_code),
                       AoOutput_GetDiagnosticStageText(recover_snapshot.stage),
                       (uint_fast32_t)recover_snapshot.reg,
                       (uint32_t)recover_snapshot.fault_register);
        /* 重试成功：AD5421通信及芯片诊断恢复；仅确认输出恢复，不表示电机或测量自动重启。 */
        (void)printf("错误\t阶段：重试成功\t模块：%s\t操作：%s\t原因：%s\t尝试：%lu/%lu\t详情：%s\r\n",
            "模拟量输出",
            "AD5421自动恢复",
            "通信及芯片诊断恢复，不自动重启电机或测量",
            (uint32_t)(1U),
            (uint32_t)(1U),
            detail);
    }
}
/**
 * @brief 返回兼容旧调用点的只读运行态指针。
 *
 * @return 返回 ao_output_runtime 只读运行态地址；对象由模块静态持有，调用方不得修改或释放。
 */
const AoOutputRuntime *AoOutput_GetRuntime(void)
{
    return &ao_output_runtime;
}

/**
 * @brief HART读取最后一次成功下发的电流，而不是尚未写入的目标值。
 *
 * @return 返回运行快照中最后一次成功下发电流 last_sent_mA_x1000 除以 1000 后的值，单位 mA；未确认的目标电流不参与返回。
 */
float_t AoOutput_GetCurrent_mA(void)
{
    AoOutputRuntime snapshot;

    AoOutput_GetRuntimeSnapshot(&snapshot);
    return ((float_t)snapshot.last_sent_mA_x1000) / 1000.0f;
}

/**
 * @brief 返回真实百分数，例如50.00表示50%，不再返回0.5。
 *
 * @return 返回运行快照中 percent_x100 除以 100 后的真实百分数，例如内部 5000 返回 50.00%。
 */
float_t AoOutput_GetPercentOfRange(void)
{
    AoOutputRuntime snapshot;

    AoOutput_GetRuntimeSnapshot(&snapshot);
    return ((float_t)snapshot.percent_x100) / 100.0f;
}

#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
#include "../Safety/Internal/Port/safety_output_access_internal.h"

#define AO_ENGINEERING_MAINTENANCE_STATE_ERROR UINT32_C(0x414F0101)
#define AO_ENGINEERING_MAINTENANCE_DEADLINE_ERROR UINT32_C(0x414F0102)

typedef struct {
    AoOutputEngineeringMaintenanceReceipt receipt;
    uint64_t next_handoff_id;
    uint64_t last_now_ms;
    uint32_t next_generation;
    uint8_t prepared;
    uint8_t active;
    uint32_t first_error;
} AoOutputEngineeringMaintenanceState;

static AoOutputEngineeringMaintenanceState ao_engineering_maintenance = {
    .next_handoff_id = UINT64_C(1), .next_generation = 1U
};
static volatile uint64_t ao_engineering_scheduler_tick_sequence;

/* 比较同一普通维护交回身份，不能跨票继承调度。 */
static uint8_t AoOutput_EngineeringSameTransfer(
    const AoOutputEngineeringMaintenanceTransfer *left,
    const AoOutputEngineeringMaintenanceTransfer *right)
{
    return (uint8_t)((left->safety_owner == right->safety_owner) &&
        (left->safety_ticket == right->safety_ticket) &&
        (left->safety_generation == right->safety_generation) &&
        (left->protection_epoch_ms == right->protection_epoch_ms) &&
        (left->maintenance_sequence == right->maintenance_sequence) &&
        (left->due_at_ms == right->due_at_ms) && (left->deadline_ms == right->deadline_ms) &&
        (left->period_ms == right->period_ms) && (left->budget_ms == right->budget_ms) &&
        (left->final_issued_at_ms == right->final_issued_at_ms) &&
        (left->final_deadline_ms == right->final_deadline_ms) &&
        (left->Clock == right->Clock) && (left->clock_context == right->clock_context));
}

/* 读取实际普通维护状态与调度观察；调用者ready值不能初始化或清这些owner。 */
static uint8_t AoOutput_EngineeringBaseReadyRam(void)
{
    return (uint8_t)((ao_output_initialized == 1U) && (ao_output_driver_ready == 1U) &&
        (ao_output_protection_pending == 1U) && (ao_output_timer_suspend_count == 0U) &&
        (ao_output_update_busy == 0U) && (ao_output_direct_test_active == 0U) &&
        (ao_output_direct_test_rewrite_pending == 0U) &&
        (ao_output_runtime_fault_code == NO_ERROR) &&
        (ao_output_runtime.last_error_code == NO_ERROR) &&
        (ao_output_diag_fault_active == 0U) && (ao_output_recovery_verify_pending == 0U) &&
        (ao_output_recovery_release_pending == 0U) &&
        (ao_engineering_scheduler_tick_sequence != UINT64_C(0)) &&
        (AD5421_IsAccessBusy() == 0U));
}

/* 只查普通维护真实就绪RAM，不让调用者ready清故障。 */
static uint8_t AoOutput_EngineeringReadyRam(void)
{
    const uint32_t mode = g_deviceParams.ao_output.work_mode;
    return (uint8_t)(AoOutput_EngineeringBaseReadyRam() &&
        (mode >= AO_WORK_MODE_CURRENT_OUTPUT) && (mode <= AO_WORK_MODE_SAFETY_OUTPUT));
}

/* 读原普通维护单调时间，回退或缺失直接拒绝。 */
static uint32_t AoOutput_EngineeringTime(
    const AoOutputEngineeringMaintenanceTransfer *transfer, uint64_t *now_ms,
    uint8_t final_window)
{
    if ((transfer->Clock == NULL) || (transfer->Clock(transfer->clock_context, now_ms) != 1U) ||
        (*now_ms == UINT64_MAX) || (*now_ms < ao_engineering_maintenance.last_now_ms) ||
        (*now_ms < transfer->protection_epoch_ms) || (*now_ms >= transfer->deadline_ms) ||
        ((final_window != 0U) && ((*now_ms < transfer->final_issued_at_ms) ||
         (*now_ms >= transfer->final_deadline_ms)))) { return SYSTEM_CALL_CONDITION_ERROR; }
    ao_engineering_maintenance.last_now_ms = *now_ms;
    return NO_ERROR;
}

/* 关门期间预检继承调度，不重置原保护起点。 */
uint32_t AoOutput_EngineeringPrepareMaintenance(
    const AoOutputEngineeringMaintenanceTransfer *transfer,
    AoOutputEngineeringMaintenanceReceipt *out_receipt)
{
    uint64_t now_ms = 0U;
    uint32_t primask;
    if ((transfer == NULL) || (out_receipt == NULL) || (__get_IPSR() != 0U) ||
        (transfer->safety_owner == NULL) || (transfer->safety_ticket == 0U) ||
        (transfer->safety_generation == 0U) || (transfer->period_ms == 0U) ||
        (transfer->budget_ms < AD5421_SafetyDiagnosticMinimumBudgetMs()) ||
        (transfer->due_at_ms > UINT64_MAX - transfer->budget_ms) ||
        (transfer->deadline_ms != transfer->due_at_ms + transfer->budget_ms) ||
        (transfer->period_ms >= 1000U) || (transfer->budget_ms >= (1000U - transfer->period_ms)) ||
        (transfer->final_deadline_ms <= transfer->final_issued_at_ms) ||
        (ao_engineering_maintenance.active != 0U) ||
        (ao_engineering_maintenance.first_error != NO_ERROR) ||
        (ao_engineering_maintenance.next_handoff_id == UINT64_MAX) ||
        (ao_engineering_maintenance.next_generation == UINT32_MAX) ||
        (AoOutput_EngineeringTime(transfer, &now_ms, 1U) != NO_ERROR)) {
        return SYSTEM_CALL_CONDITION_ERROR;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    if (!AoOutput_EngineeringReadyRam() ||
        (SafetyOutputAccess_GetCloseStatus() != SAFETY_OUTPUT_CLOSE_QUIESCENT) ||
        (SafetyOutputAccess_GetOrdinaryActivityCloseStatus() != SAFETY_OUTPUT_CLOSE_QUIESCENT)) {
        __set_PRIMASK(primask);
        return SYSTEM_CALL_CONDITION_ERROR;
    }
    (void)memset(&ao_engineering_maintenance.receipt, 0, sizeof(ao_engineering_maintenance.receipt));
    ao_engineering_maintenance.receipt.ordinary_owner = &ao_engineering_maintenance;
    ao_engineering_maintenance.receipt.handoff_id = ao_engineering_maintenance.next_handoff_id++;
    ao_engineering_maintenance.receipt.generation = ao_engineering_maintenance.next_generation++;
    ao_engineering_maintenance.receipt.transfer = *transfer;
    ao_engineering_maintenance.receipt.captured_at_ms = now_ms;
    ao_engineering_maintenance.receipt.scheduler_tick_sequence = ao_engineering_scheduler_tick_sequence;
    ao_engineering_maintenance.receipt.initialized = ao_output_initialized;
    ao_engineering_maintenance.receipt.driver_ready = ao_output_driver_ready;
    ao_engineering_maintenance.receipt.protection_pending = ao_output_protection_pending;
    ao_engineering_maintenance.receipt.scheduler_registered = 1U;
    ao_engineering_maintenance.prepared = 1U;
    *out_receipt = ao_engineering_maintenance.receipt;
    __set_PRIMASK(primask);
    return NO_ERROR;
}

/* 读取同一准备交回凭据，不执行芯片I/O。 */
uint32_t AoOutput_EngineeringReadPreparedMaintenance(
    const AoOutputEngineeringMaintenanceReceipt *receipt)
{
    uint64_t now_ms = 0U;
    uint32_t primask;
    if ((receipt == NULL) || (ao_engineering_maintenance.prepared != 1U) ||
        (ao_engineering_maintenance.active != 0U) ||
        (receipt->ordinary_owner != &ao_engineering_maintenance) ||
        (receipt->handoff_id != ao_engineering_maintenance.receipt.handoff_id) ||
        (receipt->generation != ao_engineering_maintenance.receipt.generation) ||
        !AoOutput_EngineeringSameTransfer(&receipt->transfer, &ao_engineering_maintenance.receipt.transfer) ||
        (AoOutput_EngineeringTime(&receipt->transfer, &now_ms, 1U) != NO_ERROR)) {
        return SYSTEM_CALL_CONDITION_ERROR;
    }
    primask = __get_PRIMASK();
    __disable_irq();
    if (!AoOutput_EngineeringReadyRam() ||
        (ao_engineering_maintenance.first_error != NO_ERROR) ||
        (SafetyOutputAccess_GetCloseStatus() != SAFETY_OUTPUT_CLOSE_QUIESCENT) ||
        (SafetyOutputAccess_GetOrdinaryActivityCloseStatus() != SAFETY_OUTPUT_CLOSE_QUIESCENT)) {
        __set_PRIMASK(primask);
        return SYSTEM_CALL_CONDITION_ERROR;
    }
    __set_PRIMASK(primask);
    return NO_ERROR;
}

/* 共同最终临界区仅发布已预检普通维护RAM，不清独立锁存。 */
void AoOutput_EngineeringCommitPreparedMaintenance(
    const AoOutputEngineeringMaintenanceReceipt *receipt)
{
    /* 共同最终栅栏已核私有准备身份和双门；原到期/截止保持不变，不清故障。 */
    (void)receipt;
    ao_engineering_maintenance.active = 1U;
    ao_engineering_maintenance.prepared = 0U;
    ao_engineering_maintenance.receipt.active = 1U;
    AoOutput_PendDeferredRefresh();
}

/* 只复制实际普通维护状态，不触发诊断或重试。 */
uint32_t AoOutput_EngineeringReadMaintenance(
    const AoOutputEngineeringMaintenanceReceipt *identity,
    AoOutputEngineeringMaintenanceReceipt *out_receipt)
{
    uint32_t primask;
    if ((identity == NULL) || (out_receipt == NULL)) { return SYSTEM_CALL_CONDITION_ERROR; }
    primask = __get_PRIMASK();
    __disable_irq();
    if ((identity->ordinary_owner != &ao_engineering_maintenance) ||
        (identity->handoff_id != ao_engineering_maintenance.receipt.handoff_id) ||
        (identity->generation != ao_engineering_maintenance.receipt.generation) ||
        (identity->transfer.safety_owner != ao_engineering_maintenance.receipt.transfer.safety_owner) ||
        (identity->transfer.safety_ticket != ao_engineering_maintenance.receipt.transfer.safety_ticket) ||
        (identity->transfer.safety_generation != ao_engineering_maintenance.receipt.transfer.safety_generation) ||
        (identity->transfer.protection_epoch_ms != ao_engineering_maintenance.receipt.transfer.protection_epoch_ms)) {
        __set_PRIMASK(primask);
        return SYSTEM_CALL_CONDITION_ERROR;
    }
    *out_receipt = ao_engineering_maintenance.receipt;
    out_receipt->initialized = ao_output_initialized;
    out_receipt->driver_ready = ao_output_driver_ready;
    out_receipt->protection_pending = ao_output_protection_pending;
    out_receipt->scheduler_registered = (uint8_t)(ao_engineering_scheduler_tick_sequence != UINT64_C(0));
    out_receipt->scheduler_tick_sequence = ao_engineering_scheduler_tick_sequence;
    out_receipt->active = ao_engineering_maintenance.active;
    out_receipt->fault_code = (ao_engineering_maintenance.first_error != NO_ERROR) ?
        ao_engineering_maintenance.first_error : ao_output_runtime_fault_code;
    __set_PRIMASK(primask);
    return NO_ERROR;
}

/* SysTick只记真实tick并触发既有PendSV；不等待、不打印、不发SPI。 */
void AoOutput_EngineeringMaintenanceTickFromSysTickIsr(void)
{
    if (ao_engineering_scheduler_tick_sequence != UINT64_MAX) {
        ao_engineering_scheduler_tick_sequence++;
    }
    if (ao_engineering_maintenance.active != 0U) { AoOutput_PendDeferredRefresh(); }
}

/* 锁存普通AO维护真实错误，禁止用交回成功清除。 */
static uint32_t AoOutput_EngineeringMaintenanceFault(uint32_t error)
{
    AoOutputConfig config;
    if (ao_engineering_maintenance.first_error == NO_ERROR) {
        ao_engineering_maintenance.first_error = error;
    }
    /* 保留独立普通运行故障锁存；交回不能用新发布成功或定时器ready覆盖。 */
    if (ao_output_runtime_fault_code == NO_ERROR) { ao_output_runtime_fault_code = error; }
    AoOutput_GetConfigSnapshot(&config, NULL);
    (void)AoOutput_RecordRuntimeDriverError(&config, NULL, HAL_GetTick(), error, 0U);
    return error;
}

/* 在线程内按继承原周期维护AO，迟到或诊断失败锁存停测。 */
static uint32_t AoOutput_EngineeringPollInherited(uint8_t *handled)
{
    AoOutputEngineeringMaintenanceTransfer *transfer = &ao_engineering_maintenance.receipt.transfer;
    SafetyBoardAoDiagnostic diagnostic = {0};
    SafetyOutputAccessLease lease;
    uint64_t now_ms = 0U;
    uint64_t next_due;
    uint32_t primask;
    uint32_t result;
    uint8_t disabling;
    *handled = 0U;
    if (ao_engineering_maintenance.active == 0U) { return NO_ERROR; }
    if (ao_engineering_maintenance.first_error != NO_ERROR) {
        *handled = 1U;
        return ao_engineering_maintenance.first_error;
    }
    if (AoOutput_EngineeringTime(transfer, &now_ms, 0U) != NO_ERROR) {
        *handled = 1U;
        return AoOutput_EngineeringMaintenanceFault(AO_ENGINEERING_MAINTENANCE_DEADLINE_ERROR);
    }
    disabling = (uint8_t)(g_deviceParams.ao_output.work_mode == AO_WORK_MODE_DISABLED);
    if ((disabling == 0U) && (now_ms < transfer->due_at_ms)) { return NO_ERROR; }
    *handled = 1U;
    primask = __get_PRIMASK();
    __disable_irq();
    if ((ao_output_update_busy != 0U) || (AD5421_IsAccessBusy() != 0U)) {
        __set_PRIMASK(primask);
        return NO_ERROR;
    }
    if ((disabling != 0U) ? !AoOutput_EngineeringBaseReadyRam() : !AoOutput_EngineeringReadyRam()) {
        __set_PRIMASK(primask);
        return AoOutput_EngineeringMaintenanceFault(AO_ENGINEERING_MAINTENANCE_STATE_ERROR);
    }
    lease = SafetyOutputAccess_TryBeginOrdinary(SAFETY_OUTPUT_ACCESS_AO_SERVICE);
    if (lease.result != SAFETY_OUTPUT_ACCESS_GRANTED) {
        __set_PRIMASK(primask);
        return AoOutput_EngineeringMaintenanceFault(SYSTEM_CALL_CONDITION_ERROR);
    }
    ao_output_update_lease = lease;
    ao_output_update_busy = 1U;
    __set_PRIMASK(primask);
    if (disabling != 0U) {
        uint64_t closed_at_ms = 0U;
        result = AD5421_OrdinaryDisableProtectionBefore(transfer->deadline_ms,
            transfer->Clock, transfer->clock_context, &closed_at_ms);
        result = AoOutput_LeaveUpdate(result);
        if (result != NO_ERROR) { return AoOutput_EngineeringMaintenanceFault(result); }
        /* 真实CONTROL回读完成后才停止通信维护责任。 */
        ao_output_protection_pending = 0U;
        ao_output_driver_ready = 0U;
        ao_engineering_maintenance.active = 0U;
        ao_engineering_maintenance.receipt.active = 0U;
        ao_engineering_maintenance.receipt.protection_pending = 0U;
        ao_engineering_maintenance.receipt.last_completed_at_ms = closed_at_ms;
        return NO_ERROR;
    }
    result = AD5421_OrdinaryReadDiagnosticBefore(transfer->deadline_ms,
        transfer->Clock, transfer->clock_context, &diagnostic);
    ao_engineering_maintenance.receipt.control_register = diagnostic.control_register;
    ao_engineering_maintenance.receipt.fault_register = diagnostic.fault_register;
    ao_engineering_maintenance.receipt.fault_flags = diagnostic.fault_flags;
    ao_engineering_maintenance.receipt.last_completed_at_ms = diagnostic.captured_at_ms;
    result = AoOutput_LeaveUpdate(result);
    if (result != NO_ERROR) { return AoOutput_EngineeringMaintenanceFault(result); }
    if ((AoOutput_EngineeringTime(transfer, &now_ms, 0U) != NO_ERROR) ||
        (diagnostic.captured_at_ms < transfer->due_at_ms) ||
        (diagnostic.captured_at_ms > now_ms)) {
        return AoOutput_EngineeringMaintenanceFault(AO_ENGINEERING_MAINTENANCE_DEADLINE_ERROR);
    }
    if ((diagnostic.control_register != CUR_SPION_1S_READBACK_COMMAND) ||
        (diagnostic.fault_flags != 0U)) {
        return AoOutput_EngineeringMaintenanceFault(AO_ENGINEERING_MAINTENANCE_STATE_ERROR);
    }
    if ((transfer->maintenance_sequence == UINT64_MAX) ||
        (transfer->due_at_ms > UINT64_MAX - transfer->period_ms)) {
        return AoOutput_EngineeringMaintenanceFault(AO_ENGINEERING_MAINTENANCE_STATE_ERROR);
    }
    next_due = transfer->due_at_ms + transfer->period_ms;
    if (next_due > UINT64_MAX - transfer->budget_ms) {
        return AoOutput_EngineeringMaintenanceFault(AO_ENGINEERING_MAINTENANCE_STATE_ERROR);
    }
    transfer->maintenance_sequence++;
    transfer->due_at_ms = next_due;
    transfer->deadline_ms = next_due + transfer->budget_ms;
    if (now_ms >= transfer->deadline_ms) {
        return AoOutput_EngineeringMaintenanceFault(AO_ENGINEERING_MAINTENANCE_DEADLINE_ERROR);
    }
    return NO_ERROR;
}

/* 下次安全交接短临界区接回同一维护责任，不另造起点。 */
uint32_t AoOutput_EngineeringReclaimMaintenance(const void *safety_owner,
    AoOutputEngineeringMaintenanceReceipt *out_receipt)
{
    if ((safety_owner == NULL) || (out_receipt == NULL) || (__get_PRIMASK() == 0U)) {
        return SYSTEM_CALL_CONDITION_ERROR;
    }
    (void)memset(out_receipt, 0, sizeof(*out_receipt));
    if ((SafetyOutputAccess_GetCloseStatus() != SAFETY_OUTPUT_CLOSE_QUIESCENT) ||
        (SafetyOutputAccess_GetOrdinaryActivityCloseStatus() != SAFETY_OUTPUT_CLOSE_QUIESCENT) ||
        (ao_output_update_busy != 0U) || (AD5421_IsAccessBusy() != 0U)) {
        return SYSTEM_CALL_CONDITION_ERROR;
    }
    if (ao_engineering_maintenance.active == 0U) { return NO_ERROR; }
    if ((ao_engineering_maintenance.receipt.transfer.safety_owner != safety_owner) ||
        (ao_engineering_maintenance.first_error != NO_ERROR) ||
        (ao_engineering_maintenance.receipt.transfer.maintenance_sequence == UINT64_MAX) ||
        !AoOutput_EngineeringReadyRam()) {
        return SYSTEM_CALL_CONDITION_ERROR;
    }
    *out_receipt = ao_engineering_maintenance.receipt;
    ao_engineering_maintenance.active = 0U;
    ao_engineering_maintenance.receipt.active = 0U;
    return NO_ERROR;
}
#endif

#if !defined(__BYTE_ORDER__) || !defined(__ORDER_LITTLE_ENDIAN__) || \
    (__BYTE_ORDER__ != __ORDER_LITTLE_ENDIAN__)
#error "Enum byte projection requires a little-endian target"
#endif
