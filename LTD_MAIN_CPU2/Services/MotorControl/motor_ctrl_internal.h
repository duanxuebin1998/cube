/**
 * @file motor_ctrl_internal.h
 * @brief MotorControl 模块内部共享声明。
 *
 * 该头文件只允许同目录 motor_ctrl_*.c 使用，用于集中保存内部常量、共享类型、
 * 跨文件状态和跨文件函数声明。公共业务接口必须放在 motor_ctrl.h，避免内部实现
 * 细节泄漏到其它模块。
 */

#ifndef MOTOR_CTRL_INTERNAL_H_
/* MOTOR_CTRL_INTERNAL_H_ 是本头文件的包含保护标记；首次展开后置位，防止重复包含造成类型或接口重复定义。 */
#define MOTOR_CTRL_INTERNAL_H_

#include "motor_ctrl.h"
#include "system_parameter.h"
#include "fault_manager.h"
#include "spi.h"
#include "sensor_service.h"
#include "encoder.h"
#include "mb85rs2m.h"
#include "my_crc.h"

#include <stdbool.h>
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <stdlib.h>
#include <math.h>
#include <inttypes.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ===================== 内部常量/配置 ===================== */

#ifndef M_PI
#define M_PI 3.14159265358979323846 /* 圆周率常量，供不提供 M_PI 的编译环境使用。 */
#endif

#define EPS_MM                   0.20f    /* 到位公差(±mm) */

#define LOST_STEP_WINDOW                 6       /* 6个采样点 -> 覆盖最近5秒 */
#define LOST_STEP_INTERVAL_MS            1000    /* 每1秒采样一次 */
#define LOST_STEP_SUPPRESS_MS            1000    /* 报警抑制1秒 */
#define LOST_STEP_SPEED_RATIO_PERCENT    20U     /* 平均速度低于设定速度20%判定疑似丢步 */
#define LOST_STEP_MIN_AVG_SPEED_MM_S     0.5f    /* 低速档丢步判定绝对下限 */

#ifndef C0_MIN_MM
#define C0_MIN_MM (50.0) /* 卷筒初始周长允许最小值，单位 mm。 */
#endif
#ifndef C0_MAX_MM
#define C0_MAX_MM (5000.0) /* 卷筒初始周长允许最大值，单位 mm。 */
#endif

#define MOTOR_VELOCITY_BASE     (10000UL) /* 电机速度换算基准值。 */

#ifndef MOTOR_LINEAR_SPEED_MIN_X100
#define MOTOR_LINEAR_SPEED_MIN_X100   10U /* 电机线速度最小值，单位 0.01m/min。 */
#endif
#ifndef MOTOR_LINEAR_SPEED_MAX_X100
#define MOTOR_LINEAR_SPEED_MAX_X100   600U /* 电机线速度最大值，单位 0.01m/min。 */
#endif

#ifndef TMC5130_FCLK_HZ
#define TMC5130_FCLK_HZ               (12000000.0) /* TMC5130 参考时钟频率，单位 Hz。 */
#endif

#ifndef MOTOR_LINEAR_SPEED_COMP_ENABLE
#define MOTOR_LINEAR_SPEED_COMP_ENABLE       1 /* 电机线速度补偿开关。 */
#endif
#ifndef MOTOR_LINEAR_COMP_UPDATE_MS
#define MOTOR_LINEAR_COMP_UPDATE_MS          200U /* 电机线速度补偿更新周期，单位 ms。 */
#endif
#ifndef MOTOR_LINEAR_COMP_APPLY_DELTA_X100
#define MOTOR_LINEAR_COMP_APPLY_DELTA_X100   3U /* 电机线速度补偿最小应用变化量，单位 0.01m/min。 */
#endif

#ifndef TAPE_MIN_RADIUS_MM
#define TAPE_MIN_RADIUS_MM   (40.0) /* 尺带卷绕半径最小保护值，单位 mm。 */
#endif

#define MOTOR_MOVE_RETRY_MAX 3 /* 电机运动失败最大重试次数。 */

#ifndef MOTOR_STOP_WAIT_TIMEOUT_MS
#define MOTOR_STOP_WAIT_TIMEOUT_MS          15000U /* 等待电机停止超时时间，单位 ms。 */
#endif

#ifndef COMMAND_SWITCH_ABORT
#define COMMAND_SWITCH_ABORT   STATE_SWITCH /* 命令切换时使用的流程中止返回码。 */
#endif

#define MOTOR_STORE_MAGIC            (0x4D4F544Fu) /* 'MOTO' */
#define MOTOR_STORE_VERSION          (1u) /* 电机位置模型 FRAM 存储结构版本。 */
#define FRAM_MOTOR_A_ADDRESS         (FRAM_ANGLE_ADDRESS + 0x80u) /* 电机参数 A 分区 FRAM 起始地址。 */
#define FRAM_MOTOR_SLOT_SIZE         (0x40u) /* 电机参数单分区大小。 */
#define FRAM_MOTOR_B_ADDRESS         (FRAM_MOTOR_A_ADDRESS + FRAM_MOTOR_SLOT_SIZE) /* 电机参数 B 分区 FRAM 起始地址。 */
#define MOTOR_PERSIST_DELTA_MM       (1.0) /* 电机位置持久化最小变化量，单位 mm。 */

#define MOTOR_TAPE_FIT_MAX_SAMPLES          (256) /* 尺带拟合最多采样点数。 */
#define MOTOR_TAPE_FIT_AUTO_DELTA_TICKS     (1536000 / 4) /* 尺带拟合自动采样间隔，单位 tick。 */

/* 非 void 函数：检测命令切换 -> 停止电机；停止失败返回实际错误码，停止成功返回 retcode。 */
/* 检查命令切换请求，命中时先停电机再返回。 */
#define CHECK_COMMAND_SWITCH_AND_STOP(retcode)                                    \
    do {                                                                          \
        if (HasEffectiveCommandSwitchRequest()) {                                 \
            uint32_t stop_ret;                                                    \
            /* 提示输出失败不改变错误处理。 */ (void)printf("检测到命令切换请求，停止当前操作\r\n");                       \
            stop_ret = MotorDriver_StopAndMarkStopped();                          \
            if (stop_ret != (uint32_t)NO_ERROR) {                                           \
                return stop_ret;                                                  \
            }                                                                     \
            return (uint32_t)(retcode);                                                     \
        }                                                                         \
    } while (0)

/* void 函数：检测命令切换 -> 停止电机 -> return。 */
/* 检查命令切换请求，命中时先停电机再退出 void 流程。 */
#define CHECK_COMMAND_SWITCH_AND_STOP_NO_RETURN()                                 \
    do {                                                                          \
        if (HasEffectiveCommandSwitchRequest()) {                                 \
            (void)printf("检测到命令切换请求，停止当前操作\r\n");                       \
            (void)MotorDriver_StopAndMarkStopped();                               \
            return;                                                               \
        }                                                                         \
    } while (0)

/* 电机位置持久化记录。 */
typedef struct {
    /* 电机位置掉电记录；以魔术字、版本和 CRC 保护位置及尺带基准。 */
    uint32_t magic; /* 持久化记录魔术字；装载时首先用于排除空白或错误类型的数据。 */
    uint32_t version; /* 持久化结构版本；决定后续负载按哪一版固定布局解释。 */
    int32_t xactual; /* 掉电时保存的 TMC5130 XACTUAL 电机位置计数。 */
    int32_t base_length_01mm; /* 基准长度 0.1 mm 定点值，单位为 0.1 mm；该字段保存已经缩放的整数定点值，换算物理量时只能应用一次缩放。 */
    int32_t base_step; /* 尺带位置模型基准点对应的电机步数。 */
    uint32_t crc; /* 覆盖记录约定范围的 CRC 校验值；装载失败时不得使用对应负载。 */
} MotorPersistRecord;

/* TFIT 采样点。 */
typedef struct {
    /* 尺带模型拟合使用的电机步数与编码器长度配对样本。 */
    int32_t motor_step; /* 拟合样本记录的电机累计步数。 */
    int32_t encoder_length_01mm; /* 编码器长度 0.1 mm 定点值，单位为 0.1 mm；该字段保存已经缩放的整数定点值，换算物理量时只能应用一次缩放。 */
} MotorTapeFitSample;

/* TFIT 拟合结果。 */
typedef struct {
    /* 尺带模型拟合结果及误差指标；valid 为真后其余几何参数才可使用。 */
    bool valid; /* 拟合样本数量和误差均满足接受条件的标志；为假时不得应用几何参数。 */
    double offset_mm; /* 拟合得到的尺带长度零点偏移，单位为 mm；该字段直接保存浮点物理值，不使用 0.1 mm 整数缩放。 */
    double first_loop_circ_mm; /* 拟合得到的卷筒首圈有效周长，单位为 mm。 */
    double tape_thickness_mm; /* 拟合得到的尺带等效厚度，单位为 mm。 */
    double rmse_mm; /* 拟合残差均方根，单位为 mm，用于判断整体拟合质量。 */
    double max_abs_err_mm; /* 拟合样本最大绝对残差，单位为 mm，用于拒绝局部异常拟合。 */
} MotorTapeFitResult;

/* ===================== 内部共享状态 ===================== */

/* 驱动运行态：只保存跨文件需要共享的驱动侧状态。 */
#define MOTOR_CONTINUOUS_VELOCITY_START_GRACE_MS 500U /* 连续速度命令启动观察窗口，窗口内不得因瞬时零速清除方向。 */

typedef struct {
    uint32_t applied_velocity;  /* 最近一次写入/准备写入 TMC5130 的 VMAX。 */
    bool initialized;           /* TMC5130 驱动是否已经完成初始化。 */
    bool motion_command_active; /* 已下发且尚未收尾的运动命令，决定 motor_state 能否保持上/下行。 */
    bool motion_wait_active;    /* 阻塞运动等待收尾时，后台轮询不得提前把 motor_state 清零。 */
    bool continuous_velocity_active; /* 连续速度命令仍由业务保持有效，不能使用位置目标差判停。 */
    uint32_t continuous_velocity_start_tick; /* 本次连续速度运动首次启动时间，同方向调速不得重置。 */
    bool boot_safe_stop_done; /* 上电安全停机或完整初始化已清除 TMC 旧运动状态。 */
} MotorDriverRuntime;

/* 位置运行态：保存电机记步模式的切换基准。 */
typedef struct {
    int32_t count_base_step;        /* 切换到电机记步时的 XACTUAL。 */
    int32_t count_base_length_01mm; /* 切换瞬间采用的尺带长度，单位 0.1mm。 */
    double count_base_turns;        /* 基准长度对应的模型圈数。 */
} MotorPositionRuntime;

extern MotorDriverRuntime s_motor_driver;
extern MotorPositionRuntime s_motor_position;

typedef enum {
    MOTOR_DRIVER_HEALTH_INIT_CHECK = 0, /* 初始化期检查：允许处理纯 reset 残留，但欠压/配置丢失仍报错。 */
    MOTOR_DRIVER_HEALTH_BEFORE_MOTION,  /* 运动前检查：驱动必须已初始化、配置存在、功率级已建立。 */
    MOTOR_DRIVER_HEALTH_RUNNING         /* 运行期检查：复位、欠压、配置丢失都按故障停机。 */
} MotorDriverHealthMode;
/* ===================== 内部跨文件函数 ===================== */

/**
 * @brief 读取当前线速度设定并转换为 m/min。
 *
 * @return 当前线速度，单位 m/min。
 */
float MotorDriver_GetSpeedSetpointMMin(void);

/**
 * @brief 根据当前速度参数刷新全局 VMAX 缓存。
 *
 * 该函数只更新软件侧 velocity 和已应用速度缓存，不主动判断运动状态。
 * 调用方如果需要立即生效，应继续写入 TMC5130 VMAX。
 */
void MotorDriver_UpdateVelocityFromParams(void);

/**
 * @brief 统一检查 TMC5130 通信、配置、故障标志和功率级状态。
 *
 * 返回错误时会清除驱动初始化标记，调用方应停止当前运动流程。
 */
uint32_t MotorDriver_CheckHealth(MotorDriverHealthMode mode);

/**
 * @brief 写运动寄存器前检查电机和位置源是否允许运动。
 *
 * 所有上层运动入口在写 VMAX/XTARGET/RAMPMODE 前调用这里。
 * 编码轮记步模式必须等编码器首帧有效；电机记步模式允许编码器后台异常，
 * 避免因为编码器悬空阻断电机记步模式下的受控运动。
 *
 * 写运动寄存器前统一检查驱动初始化状态和位置源首帧就绪状态。
 *
 * @return NO_ERROR 表示驱动和当前位置源均允许普通运动；其他值定位驱动未就绪、位置无效或读取失败。
 */
uint32_t MotorDriver_CheckMotionReady(void);

/**
 * @brief 强制调试运动专用就绪检查。
 *
 * 只绕过编码器首帧就绪，仍要求上电安全停机和 TMC5130 完整初始化成功。
 * 该入口只给人工强制运动使用，正常测量和普通运动不能调用。
 *
 * 强制调试运动专用：只绕过编码器首帧门控，不绕过驱动初始化和上电安全停机。
 *
 * @return NO_ERROR 表示已满足强制调试运动的放宽就绪条件；其他值仍表示不可绕过的驱动或位置源故障。
 */
uint32_t MotorDriver_CheckMotionReadyForceDebug(void);

/**
 * @brief 判断业务方向参数是否合法。
 *
 * @param dir 业务方向，必须是 MOTOR_DIRECTION_UP 或 MOTOR_DIRECTION_DOWN。
 * @return 方向合法返回 1，否则返回 0。
 */
int MotorDriver_IsDirValid(int dir);

/**
 * @brief 下发停止命令并刷新显示状态。
 *
 * 该函数用于命令切换、异常保护和主动停止场景。停止命令只表示开始减速，
 * 最终显示状态仍会结合驱动 vzero / rampstat 判断。
 * @return 停止命令和等待停稳成功返回 NO_ERROR，否则返回实际错误码。
 */
uint32_t MotorDriver_StopAndMarkStopped(void);

void MotorMotion_SetActiveState(uint32_t display_state, bool wait_active);
void MotorMotion_SetVelocityActiveState(uint32_t display_state);
void MotorMotion_ClearActiveState(void);

/**
 * @brief 检查是否有有效命令切换请求，并在需要时停止电机。
 *
 * @return 无命令切换返回 NO_ERROR；命令切换且停止成功返回 STATE_SWITCH；停止失败返回实际错误码。
 */
uint32_t MotorDriver_StopIfCommandSwitchRequested(void);

/**
 * @brief Read current TMC5130 moving state.
 *
 * @param tmc5130 TMC5130 device object.
 * @param is_moving Output moving state when return is NO_ERROR.
 * @return NO_ERROR, SYSTEM_CALL_CONDITION_ERROR or MOTOR_TMC_COMM_ERROR.
 */
uint32_t MotorDriver_ReadMovingState(TMC5130TypeDef *tmc5130, bool *is_moving);

/**
 * @brief 连续读取两次 VZERO 和 VACTUAL，判断驱动器是否仍处于减速停止过程。
 *
 * @param tmc5130 目标 TMC5130 驱动实例。对象保存 SPI 句柄、片选 GPIO 和使能 GPIO，底层寄存器访问与驱动使能操作均通过该实例定位硬件。
 * @param is_moving 用于返回 TMC5130 当前是否仍在运动。
 * @return SYSTEM_CALL_CONDITION_ERROR 表示当前系统状态不允许执行；NO_ERROR 表示操作成功。
 */
uint32_t MotorDriver_ReadStoppingState(TMC5130TypeDef *tmc5130, bool *is_moving);

/**
 * @brief 根据驱动状态推断上层显示用运动状态。
 *
 * 显示状态只区分停止、上行、下行，读取失败时会尽量使用最近缓存状态兜底。
 * @param tmc5130 TMC5130 设备对象。
 * @return 0 表示停止，1 表示上行，2 表示下行。
 */
uint32_t MotorDriver_InferDisplayStateFromDriver(TMC5130TypeDef *tmc5130);

/**
 * @brief 按指定尺带长度计算恒线速度对应的 VMAX。
 *
 * 用于运行中速度补偿和下发运动前的速度计算。
 * @param L_mm 当前或目标参考尺带长度，单位 mm。
 * @return 对应 TMC5130 VMAX。
 */
uint32_t MotorDriver_ComputeUniformVelocityFromLength(double L_mm);

/**
 * @brief 运动过程中按卷径变化刷新 TMC5130 VMAX。
 *
 * 函数内部带刷新周期和变化阈值，避免高频重复写寄存器。
 * @param tmc5130 TMC5130 设备对象。
 * @param last_refresh_tick 上次刷新 tick，函数会在成功检查后更新。
 */
void MotorDriver_RefreshVelocityDuringRun(TMC5130TypeDef *tmc5130,
                                                  uint32_t *last_refresh_tick);

/**
 * @brief 处理运动接口传入的可选速度参数。
 *
 * speed_x100 为 0 时使用默认速度；非 0 时先限幅再用于本次运动。
 * @param speed_x100 请求速度，单位 0.01m/min。
 * @return 本次运动应使用的速度设定。
 */
uint32_t MotorDriver_ApplyOptionalSpeed(uint32_t speed_x100);

/**
 * @brief 静默设置速度参数。
 *
 * 用于停机恢复和内部临时速度路径，不打印用户操作日志。
 * @param speed_x100 请求速度，单位 0.01m/min。
 * @return 成功返回 NO_ERROR，否则返回参数或通信错误码。
 */
uint32_t MotorDriver_SetSpeedQuiet(uint32_t speed_x100);

/**
 * @brief 为单次运动临时切换速度设定。
 *
 * 如果请求速度与当前速度不同，函数会保存原速度并写入临时速度。
 * @param speed_x100 请求速度，单位 0.01m/min。
 * @param restore_needed 输出是否需要结束时恢复速度。
 * @param restore_speed_x100 输出原速度。
 * @return 成功返回 NO_ERROR，否则返回参数或通信错误码。
 */
uint32_t MotorDriver_BeginTemporarySpeed(uint32_t speed_x100,
                                                 bool *restore_needed,
                                                 uint32_t *restore_speed_x100);

/**
 * @brief 单次运动结束后恢复临时速度。
 *
 * @param restore_needed 是否需要恢复。
 * @param restore_speed_x100 需要恢复的速度，单位 0.01m/min。
 * @return 成功返回 NO_ERROR，否则返回通信错误码。
 */
uint32_t MotorDriver_EndTemporarySpeed(bool restore_needed,
                                               uint32_t restore_speed_x100);

/**
 * @brief 恢复临时速度后按统一优先级返回运动结果。
 *
 * 结束运动流程时统一调用：先恢复临时速度，若原运动已经失败或被 STATE_SWITCH 打断，
 * 返回原始结果；只有原运动成功时，才把恢复速度失败作为最终错误返回。
 */
uint32_t MotorDriver_ReturnAfterTemporarySpeed(uint32_t ret,
                                                       bool restore_needed,
                                                       uint32_t restore_speed_x100);

/**
 * @brief 同步调试位置，失败时转入统一 TMC 健康检查。
 *
 * 用于运行期轮询和停机收尾；同步失败但健康检查未发现故障时仍返回 NO_ERROR，
 * 保持原有流程语义。该函数会访问 TMC5130，不允许在中断上下文调用。
 */
uint32_t MotorDriver_SyncPositionOrCheckHealth(TMC5130TypeDef *tmc5130);

/**
 * @brief 无检测运动过程中的周期性调试日志。
 *
 * 用于维护模式下观察位置、陀螺仪和密度数据，不参与安全停机判断。
 */
void MotorLostStep_NoDetectRuntimeLogUpdate(void);

/**
 * @brief 获取当前电机记步局部周长参数。
 *
 * @return 合法局部周长，单位 mm；未配置时返回 0。
 */
double MotorPosition_GetLocalCircumferenceFromParams(void);

/**
 * @brief 将局部周长写回设备参数结构。
 *
 * 只更新 RAM 中的参数结构，是否保存由调用方决定。
 * @param circumference_mm 局部周长，单位 mm。
 * @return 写入成功返回 true，参数非法返回 false。
 */
bool MotorPosition_SetLocalCircumferenceToParams(double circumference_mm);
/*
 * 函数用途：在调用者的有效参数票内写入局部周长，不隐式重取资源。
 * 调用场景：跨运动参数操作中的有限写入阶段。
 * 关键约束：原编码范围和单位不变，拒绝或非法值返回false，不归还外层票。
 */
bool MotorPosition_SetLocalCircumferenceInMutation(double circumference_mm,
                                                  SafetyOutputAccessLease mutation);

/**
 * @brief 获取卷筒输出轴每圈对应的电机 ticks。
 *
 * @return 每圈 ticks，异常配置时返回兜底值。
 */
int32_t MotorPosition_TapeTicksPerRev(void);

/**
 * @brief 获取尺带模型首圈周长 C0。
 *
 * @return 首圈周长，单位 mm。
 */
double MotorPosition_TapeC0Mm(void);

/**
 * @brief 获取尺带厚度参数。
 *
 * @return 尺带厚度，单位 mm。
 */
double MotorPosition_TapeThicknessMm(void);

/**
 * @brief 根据带符号尺带长度反算卷筒圈数。
 *
 * @param L_mm 尺带长度，单位 mm。
 * @param C0_mm 首圈周长，单位 mm。
 * @param t_mm 尺带厚度，单位 mm。
 * @return 反算得到的卷筒圈数。
 */
double MotorPosition_TapeTurnsFromSignedLength(double L_mm,
                                                   double C0_mm,
                                                   double t_mm);

/**
 * @brief 根据当前位置长度估算当前卷层瞬时周长。
 *
 * @param L_mm 当前尺带长度，单位 mm。
 * @return 当前卷层周长，单位 mm。
 */
double MotorPosition_TapeInstantCircumferenceFromLength(double L_mm);

/**
 * @brief 安全地将 double 四舍五入为 int64。
 *
 * 避免部分嵌入式库环境下直接依赖 llround 的兼容问题。
 * @param x 输入浮点数。
 * @return 四舍五入后的整数。
 */
int64_t MotorPosition_RoundToInt64(double x);

/**
 * @brief 获取当前尺带长度用于卷筒模型换算。
 *
 * 位置源为电机记步时优先使用电机推算长度，否则使用编码轮长度。
 * @return 当前尺带长度，单位 mm。
 */
double MotorPosition_GetCurrentTapeLengthMm(void);

/**
 * @brief 读取用于标定/拟合的编码轮长度。
 *
 * @return 编码轮长度，单位 0.1mm；读取失败时返回当前测量缓存。
 */
int32_t MotorPosition_ReadEncoderLengthForFit(void);

/**
 * @brief 上电初始化时从 FRAM 恢复电机位置寄存器。
 *
 * 恢复 XACTUAL/XTARGET，并缓存电机记步基准供位置源恢复使用。
 * @param tmc5130 TMC5130 设备对象。
 */
uint32_t MotorPosition_RestorePersistedRegisters(TMC5130TypeDef *tmc5130);

/**
 * @brief 同步调试区中的卷筒步数和模型长度。
 *
 * @param tmc5130 TMC5130 设备对象。
 */
bool MotorPosition_SyncDebugDrumState(TMC5130TypeDef *tmc5130);

/**
 * @brief 在电机记步模式下用电机模型刷新业务位置。
 *
 * @param drum 当前卷筒状态快照。
 */
void MotorPosition_UpdatePositionFromMotorSource(const MotorDrumState *drum);

/**
 * @brief 根据设备参数和 FRAM 记录恢复位置源运行态。
 *
 * 电机记步模式下优先恢复持久化基准；编码轮模式下保留基准用于诊断。
 */
uint32_t MotorPosition_RestorePositionSourceInOperation(SafetyOutputAccessLease operation);

/**
 * @brief 运动过程中按电机步数间隔自动采样 TFIT。
 *
 * 只有 TFIT 采样使能时才会记录，采样间隔约为 1/4 卷筒圈。
 */
void MotorTapeFit_AutoSample(void);

#ifdef __cplusplus
}
#endif

#endif /* MOTOR_CTRL_INTERNAL_H_ */
