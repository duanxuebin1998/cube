/*
 * 模块职责：集中定义2026.10.24版DM4原始R02，供普通V4和安全Profile解释。
 * 边界：仅含固定状态字段，无HAL、串口、缓存或准入逻辑。
 */
#ifndef DM4_STATUS_H_
#define DM4_STATUS_H_

#define DM4_STATUS_MODE_MASK                        0x07UL
#define DM4_STATUS_MODE_DENSITY                     0UL
#define DM4_STATUS_MODE_LEVEL                       1UL
#define DM4_STATUS_WATER_ENABLED                    (1UL << 3U)
#define DM4_STATUS_MAGNETIC_ZERO_ENABLED            (1UL << 4U)
#define DM4_STATUS_DENSITY_STAGE_SHIFT              5U
#define DM4_STATUS_LEVEL_STAGE_SHIFT                7U
#define MULTIPARAM_V4_STATUS_TEMPERATURE_NEW         (1UL << 9U)
#define MULTIPARAM_V4_STATUS_DENSITY_NEW             (1UL << 10U)
#define MULTIPARAM_V4_STATUS_VISCOSITY_NEW           (1UL << 11U)
#define MULTIPARAM_V4_STATUS_GYRO_ABNORMAL           (3UL << 12U)
#define MULTIPARAM_V4_STATUS_WATER_ABNORMAL          (3UL << 14U)
#define MULTIPARAM_V4_STATUS_LOOP_ABNORMAL           (3UL << 16U)
#define MULTIPARAM_V4_STATUS_VOLTAGE_ABNORMAL        (1UL << 18U)

#endif /* DM4_STATUS_H_ */
