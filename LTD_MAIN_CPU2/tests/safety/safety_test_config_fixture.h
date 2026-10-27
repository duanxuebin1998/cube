/* 共用相同的测试输入构造；负向变异、断言和独立期望仍留在各测试。 */
#ifndef SAFETY_TEST_CONFIG_FIXTURE_H_
#define SAFETY_TEST_CONFIG_FIXTURE_H_

#include "../../Services/Safety/Public/safety_config_snapshot.h"
#include "../../Services/Safety/Public/safety_config_source_integrity.h"
#include <string.h>

static inline void SafetyTest_SealConfigSource(
    SafetyConfigSourceSnapshot *source)
{
    SafetyConfigSourceIntegrityPayload payload;

    payload.oil_level_frequency_hz = source->oil_level_frequency_hz;
    payload.oil_level_hysteresis_threshold_hz_x10 =
        source->oil_level_hysteresis_threshold_hz_x10;
    payload.max_motor_speed_m_min_x100 =
        source->max_motor_speed_m_min_x100;
    payload.tank_height_01mm = source->tank_height_01mm;
    payload.blind_zone_01mm = source->blind_zone_01mm;
    payload.output = source->output;
    payload.requested_generation = source->commit.requested_generation;
    payload.completed_generation = source->commit.completed_generation;
    payload.persisted_crc = source->commit.persisted_crc;
    payload.redundancy_ok = (uint32_t)source->commit.redundancy_ok;
    payload.generation_exhausted =
        (uint32_t)source->commit.generation_exhausted;
    source->source_integrity_crc32c =
        SafetyConfigSourceIntegrity_Calculate(&payload);
    source->source_integrity_crc32c_inverse =
        ~source->source_integrity_crc32c;
}

/* 构造三组测试原先完全相同的已提交源，数值和封印方式保持原样。 */
static inline SafetyConfigSourceSnapshot SafetyTest_MakeConfigSource(void)
{
    SafetyConfigSourceSnapshot source;

    (void)memset(&source, 0, sizeof(source));
    source.oil_level_frequency_hz = 5200U;
    source.oil_level_hysteresis_threshold_hz_x10 = 151U;
    source.max_motor_speed_m_min_x100 = 200U;
    source.tank_height_01mm = 200000U;
    source.blind_zone_01mm = 3000U;
    source.commit.requested_generation = 7U;
    source.commit.completed_generation = 7U;
    source.commit.persisted_crc = 0x12345678UL;
    source.commit.last_save_ok = 1U;
    source.commit.redundancy_ok = 1U;
    SafetyTest_SealConfigSource(&source);
    return source;
}

/* 发布测试原有的短罐配置，与其它源向量分开命名以免混用。 */
static inline bool SafetyTest_MakePublicationConfig(
    SafetyConfigSnapshot *out_config)
{
    SafetyConfigSourceSnapshot source;

    (void)memset(&source, 0, sizeof(source));
    source.oil_level_frequency_hz = 5200U;
    source.oil_level_hysteresis_threshold_hz_x10 = 150U;
    source.max_motor_speed_m_min_x100 = 200U;
    source.tank_height_01mm = 10000U;
    source.blind_zone_01mm = 100U;
    source.commit.requested_generation = 7U;
    source.commit.completed_generation = 7U;
    source.commit.persisted_crc = UINT32_C(0x12345678);
    source.commit.last_save_ok = 1U;
    source.commit.redundancy_ok = 1U;
    SafetyTest_SealConfigSource(&source);
    return SafetyConfigSnapshot_Build(&source, out_config) ==
           SAFETY_CONFIG_SNAPSHOT_RESULT_OK;
}

#endif /* SAFETY_TEST_CONFIG_FIXTURE_H_ */
