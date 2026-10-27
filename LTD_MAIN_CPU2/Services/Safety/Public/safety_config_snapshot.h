/*
 * 模块职责：定义安全界位测量启动时使用的不可变配置快照。
 * 数据边界：Safety 自有已完成双槽持久化的参数值镜像，不持有全局参数指针。
 * 集成边界：本模块不启动测量、不访问硬件；候选超时常量在生产准入接入前仍需冻结确认。
 */
#ifndef SAFETY_CONFIG_SNAPSHOT_H_
#define SAFETY_CONFIG_SNAPSHOT_H_

#include <stdbool.h>
#include <stdint.h>

#include "safety_fixed_frequency.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 安全配置快照结构版本。 */
#define SAFETY_CONFIG_SNAPSHOT_SCHEMA_VERSION 1UL
/* Schema 1 固定为十五个 32 位字段，结构布局变化必须同步升级 schema。 */
#define SAFETY_CONFIG_SNAPSHOT_STRUCT_SIZE 60UL
/* 安全界位测量固定使用方式 5，不从普通参数读取测量方式。 */
#define SAFETY_CONFIG_MEASUREMENT_METHOD_FIXED_FREQUENCY 5UL
/* 完整参数源始终保留 DO1～DO4，不受 AO 参与状态影响。 */
#define SAFETY_CONFIG_OUTPUT_RELAY_COUNT 4UL

/* 安全配置快照构造和验收结果。 */
typedef enum {
    SAFETY_CONFIG_SNAPSHOT_RESULT_OK = 0,
    SAFETY_CONFIG_SNAPSHOT_RESULT_INVALID_ARGUMENT,
    SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_NOT_COMMITTED,
    SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_REDUNDANCY_DEGRADED,
    SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_RANGE_ERROR,
    SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_CHANGED,
    SAFETY_CONFIG_SNAPSHOT_RESULT_INTEGRITY_ERROR,
    SAFETY_CONFIG_SNAPSHOT_RESULT_SOURCE_STATE_ERROR
} SafetyConfigSnapshotResult;

/* 参数提交健康副本；由普通参数 finalizer 通过 Safety Public 单向发布。 */
typedef struct {
    uint32_t requested_generation;
    uint32_t completed_generation;
    uint32_t persisted_crc;
    uint8_t save_pending;
    uint8_t last_save_ok;
    uint8_t redundancy_ok;
    uint8_t generation_exhausted;
} SafetyConfigCommitHealth;

/*
 * AO 原十三字段的同代值副本；字段类型和单位保持原业务参数约定。
 * 修正、阻尼及仿真目标只冻结原值，不据此授予安全输出资格。
 */
typedef struct {
    uint32_t work_mode;
    uint32_t current_mode;
    uint32_t output_source;
    int32_t current_correction_mA_x1000;
    uint32_t fixed_current_mA_x100;
    int32_t range_0_01mm;
    int32_t range_100_01mm;
    uint32_t damping_x10_s;
    uint32_t fault_mode;
    uint32_t fault_current_mA_x100;
    uint32_t error_level;
    uint32_t power_on_current_mA_x100;
    uint32_t simulation_current_mA_x100;
} SafetyAoConfigSourceValues;

/* 继电器原十三字段；阈值及回差保留 binary32 原始位，不归一化或纠错。 */
typedef struct {
    uint32_t operating_mode;
    uint32_t digital_source;
    uint32_t contact_type;
    uint32_t alarm_mode;
    uint32_t error_value;
    uint32_t alarm_source;
    uint32_t HH_alarm_value;
    uint32_t H_alarm_value;
    uint32_t L_alarm_value;
    uint32_t LL_alarm_value;
    uint32_t alarm_hysteresis;
    uint32_t damping_factor;
    uint32_t clear_alarm;
} SafetyRelayConfigSourceValues;

/* 同一次参数提交中的完整 AO 和四路 DO 原值，不另建持久业务参数仓。 */
typedef struct {
    SafetyAoConfigSourceValues ao;
    SafetyRelayConfigSourceValues relay[SAFETY_CONFIG_OUTPUT_RELAY_COUNT];
} SafetyOutputSourceValues;

/* 同一次参数提交的完整值副本，测量与输出共用一份健康及完整性封印。 */
typedef struct {
    uint32_t oil_level_frequency_hz;
    /* 固定方式 5 的连续控制滞后死区，频率兼容线值单位为 0.1 Hz。 */
    uint32_t oil_level_hysteresis_threshold_hz_x10;
    uint32_t max_motor_speed_m_min_x100;
    uint32_t tank_height_01mm;
    uint32_t blind_zone_01mm;
    uint32_t source_integrity_crc32c;
    uint32_t source_integrity_crc32c_inverse;
    SafetyConfigCommitHealth commit;
    SafetyOutputSourceValues output;
} SafetyConfigSourceSnapshot;

/*
 * 一次安全测量会话的冻结配置。
 * 所有数值均使用明确的整数线值；config_crc32c 按字段规范化为小端字节流计算。
 */
typedef struct {
    uint32_t schema_version;
    uint32_t struct_size;
    uint32_t config_crc32c;
    uint32_t source_param_generation;
    uint32_t source_param_crc;
    uint32_t measurement_method;
    uint32_t target_frequency_hz_x1000;
    uint32_t deadband_hz_x1000;
    uint32_t error_full_scale_hz_x1000;
    uint32_t stable_sample_count;
    uint32_t motion_command_min_raw;
    uint32_t motion_command_max_raw;
    uint32_t search_timeout_ms;
    uint32_t position_min_01mm;
    uint32_t position_max_01mm;
} SafetyConfigSnapshot;

/*
 * 函数用途：从一份原子参数源副本构造并校验安全配置快照。
 * 调用场景：主机测试、启动适配层和故障诊断复用。
 * 关键约束：重叠时返回 INVALID_ARGUMENT 且保持完整对象表示；其它失败清空独立输出。
 */
SafetyConfigSnapshotResult SafetyConfigSnapshot_Build(
    const SafetyConfigSourceSnapshot *source,
    SafetyConfigSnapshot *out_snapshot);

/*
 * 函数用途：撤销当前参数镜像的安全测量准入资格。
 * 调用场景：普通参数模块登记新保存请求或开始受控重载时。
 * 关键约束：产品调用必须已屏蔽所有可调用本组写接口的中断；本函数不访问参数模块或 FRAM。
 */
void SafetyConfigSource_Invalidate(void);

/*
 * 函数用途：把一份已完成写后验证的参数 POD 暂存到 Safety 自有镜像。
 * 调用场景：普通参数 finalizer 确认当前代次双槽健康后。
 * 关键约束：产品调用必须持有同一 IRQ 写侧临界区；只传值副本，不传全局指针。
 */
bool SafetyConfigSource_Stage(const SafetyConfigSourceSnapshot *source);

/*
 * 函数用途：在代次一致时激活已暂存的 Safety 参数镜像。
 * 调用场景：普通保存 finalizer 收尾，或受控重载释放门禁之后。
 * 关键约束：产品调用必须持有同一 IRQ 写侧临界区；期望代次必须与 requested/completed generation 同时一致。
 */
bool SafetyConfigSource_Activate(uint32_t expected_generation);

/*
 * 函数用途：取得同代测量、AO 和四路 DO 参数的完整受检值副本。
 * 调用场景：安全进入前冻结原参数，随后执行输出兼容和硬件准入检查。
 * 关键约束：同一次捕获复核提交健康、完整 CRC、既有测量范围及发布修订；
 *           失败清空输出，成功也不授予 AO/DO 资格或证明实际仿真状态。
 */
SafetyConfigSnapshotResult SafetyConfigSource_Capture(
    SafetyConfigSourceSnapshot *out_source);

/* 同次捕获源及测量快照供预检复用；输出须独立，仍完整核对源、范围和发布修订。 */
SafetyConfigSnapshotResult SafetyConfigSource_CaptureWithMeasurement(
    SafetyConfigSourceSnapshot *out_source, SafetyConfigSnapshot *out_snapshot);

/*
 * 函数用途：从 Safety 自有镜像取得原子源副本，构造快照后再次校验发布代次。
 * 调用场景：安全界位测量启动预检阶段。
 * 关键约束：构造期间镜像被失效或替换时返回 PARAM_CHANGED，调用方不得启动运动。
 */
SafetyConfigSnapshotResult SafetyConfigSnapshot_Capture(
    SafetyConfigSnapshot *out_snapshot);

/*
 * 函数用途：校验已有快照的固定字段、范围关系和 CRC32C。
 * 调用场景：安全会话开始和会话内关键阶段切换前。
 * 关键约束：只校验不可变快照自身，不重新读取可变全局参数。
 */
bool SafetyConfigSnapshot_IsValid(const SafetyConfigSnapshot *snapshot);

/*
 * 函数用途：把已校验快照投影为定频算法配置，复用唯一产品实现。
 * 安全边界：只投影值，不授予运行、资源或生产准入资格。
 * 关键约束：输入输出重叠时拒绝并保持对象，其它失败清空独立输出。
 */
bool SafetyConfigSnapshot_ProjectFixedFrequency(
    const SafetyConfigSnapshot *source_snapshot,
    SafetyFixedFrequencyConfig *out_config);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_CONFIG_SNAPSHOT_H_ */
