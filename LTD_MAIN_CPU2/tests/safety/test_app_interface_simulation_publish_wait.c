/* RAM动作链回归：结果发布等待不得把正常新样本误报成非法事件。 */
#include "app_interface_simulation.h"
#include "Protocols/Dm4/dm4_status.h"

#include <inttypes.h>
#include <stdio.h>

#define REQUIRE(condition) do { if (!(condition)) { \
    (void)fprintf(stderr, "FAIL line=%u condition=%s\n", (unsigned int)__LINE__, #condition); \
    return 1; } } while (0)

typedef enum {
    PUBLISH_WAIT_NORMAL,
    PUBLISH_WAIT_CANCEL,
    PUBLISH_WAIT_CRC
} PublishWaitScenario;

/*
 * 函数用途：给真实RAM动作链提供明确合法、会跨过下一帧的输出确认时延。
 * 调用场景：本回归程序初始化每个相互独立的模拟上下文。
 * 关键约束：只用RAM Profile；保留真实CRC、接收时刻、运行核及截止处理。
 */
static AppInterfaceSimulationConfig PublishWait_Config(void)
{
    AppInterfaceSimulationConfig config = {0};
    config.runtime.fixed_frequency.target_frequency_hz_x1000 = 5200000U;
    config.runtime.fixed_frequency.deadband_hz_x1000 = 10000U;
    config.runtime.fixed_frequency.min_speed_x100 = 10U;
    config.runtime.fixed_frequency.max_speed_x100 = 100U;
    config.runtime.fixed_frequency.error_full_scale_hz_x1000 = 100000U;
    config.runtime.fixed_frequency.stable_sample_count = 3U;
    config.runtime.action_timeout_ms = 3000U;
    config.runtime.sample_timeout_ms = 1500U;
    config.runtime.result_timeout_ms = 60000U;
    config.runtime.maximum_sample_age_ms = 1000U;
    config.runtime.maximum_sample_counter_delta = 100U;
    config.runtime.minimum_position_01mm = 0;
    config.runtime.maximum_position_01mm = 20000;
    config.peer.sensor_address = 2U;
    config.peer.device_id = UINT64_C(0x53494D444D340001);
    config.peer.sensor_nonce = 1U;
    config.peer.report_period_ms = 500U;
    config.peer.key.sensor_type = SENSOR_SAFE_DM4_SENSOR_TYPE;
    config.peer.key.profile_id = SENSOR_SAFE_DM4_PROFILE_ID;
    config.peer.key.profile_version = SENSOR_SAFE_DM4_PROFILE_VERSION;
    config.peer.key.safety_function_id = SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER;
    config.peer.safety_param_crc32 = 1U;
    config.initial_sample.field_valid_mask = SENSOR_SAFE_DM4_LEVEL_REQUIRED_MASK;
    config.initial_sample.dm4_status_raw = DM4_STATUS_MODE_LEVEL |
        DM4_STATUS_WATER_ENABLED | DM4_STATUS_MAGNETIC_ZERO_ENABLED |
        (1UL << DM4_STATUS_LEVEL_STAGE_SHIFT);
    config.initial_sample.signal_quality = 100U;
    config.initial_sample.software_version_x100 = 100U;
    config.initial_sample.storage_version_x100 = 100U;
    config.initial_sample.level_frequency_hz_x1000 = 5200000U;
    config.initial_sample.water_capacitance_pf_x1000 = 50000U;
    config.initial_sample.supply_voltage_mv = 24000U;
    config.initial_position_01mm = 10000;
    config.interface_position_01mm = 10000;
    config.frequency_gain_hz_x1000_per_01mm = 100U;
    config.action_apply_delay_ms = 20U;
    config.motion_confirm_delay_ms = 600U;
    config.stop_silence_ms = 150U;
    return config;
}

/*
 * 函数用途：经过命令17、真实协议收帧、发布等待及退出或故障收容。
 * 调用场景：三个独立场景分别检验正常到帧、取消和CRC故障。
 * 关键约束：不改运行核状态或伪造回执；只通过现有模拟端口注入操作。
 */
static int PublishWait_Run(PublishWaitScenario scenario)
{
    AppInterfaceSimulation context = {0};
    AppInterfaceSimulationConfig config = PublishWait_Config();
    AppInterfaceSimulationResult returned = {0};
    uint64_t now_ms;
    uint64_t publish_at = 0U;
    uint64_t publish_deadline = 0U;
    uint32_t publish_action_id = 0U;
    uint32_t frames_at_publish = 0U;
    uint8_t frame_during_wait = 0U;
    uint8_t operation_sent = 0U;
    uint8_t result_taken = 0U;
    uint8_t ended = 0U;
    uint8_t fault_seen = 0U;

    REQUIRE(AppInterfaceSimulation_Init(&context, &config) == SENSOR_SAFE_OK);
    REQUIRE(AppInterfaceSimulation_Command(&context, (const uint8_t *)"17", 0U) == SENSOR_SAFE_OK);
    for (now_ms = 1U; now_ms <= 20000U; ++now_ms) {
        REQUIRE(AppInterfaceSimulation_Step(&context, now_ms) == SENSOR_SAFE_OK);
        if ((publish_at == 0U) &&
            (context.runtime.pending_action == SAFETY_RUNTIME_ACTION_RESULT_PUBLISH)) {
            publish_at = now_ms;
            publish_action_id = context.runtime.pending_action_id;
            publish_deadline = context.runtime.pending_deadline_ms;
            frames_at_publish = context.frame_count;
            (void)printf("publish_wait scenario=%u at_ms=%" PRIu64 " id=%" PRIu32
                " deadline_ms=%" PRIu64 " frames=%" PRIu32 "\n",
                (unsigned int)scenario, now_ms, publish_action_id, publish_deadline, frames_at_publish);
        }
        if ((publish_at != 0U) &&
            (context.runtime.pending_action == SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) &&
            (context.runtime.pending_action_id == publish_action_id)) {
            REQUIRE(context.runtime.pending_deadline_ms == publish_deadline);
            if (context.frame_count > frames_at_publish) { frame_during_wait = 1U; }
            if ((scenario != PUBLISH_WAIT_NORMAL) && (operation_sent == 0U)) {
                if (scenario == PUBLISH_WAIT_CANCEL) {
                    REQUIRE(AppInterfaceSimulation_RequestCancel(&context) == SENSOR_SAFE_OK);
                } else {
                    REQUIRE(AppInterfaceSimulation_InjectSensorFault(&context,
                        APP_INTERFACE_SIMULATION_SENSOR_CRC) == SENSOR_SAFE_OK);
                }
                operation_sent = 1U;
            }
        }
        if (context.runtime.state == SAFETY_RUNTIME_STATE_FAULT_LOCKED) {
            if (fault_seen == 0U) {
                (void)printf("fault scenario=%u at_ms=%" PRIu64 " reason=%u protocol=%u frames=%" PRIu32 "\n",
                    (unsigned int)scenario, now_ms, (unsigned int)context.runtime.fault_reason,
                    (unsigned int)context.protocol_result, context.frame_count);
                fault_seen = 1U;
            }
            REQUIRE(scenario == PUBLISH_WAIT_CRC);
            REQUIRE(context.protocol_result == SENSOR_SAFE_BAD_CRC);
            if ((context.outputs_safe != 0U) && (context.result_valid == 0U) &&
                (context.runtime.pending_action == SAFETY_RUNTIME_ACTION_NONE)) { ended = 1U; break; }
        }
        if ((scenario == PUBLISH_WAIT_NORMAL) && (result_taken == 0U) &&
            (AppInterfaceSimulation_TakeResult(&context, &returned) == SENSOR_SAFE_OK)) {
            REQUIRE(returned.valid != 0U);
            REQUIRE(frame_during_wait != 0U);
            REQUIRE(now_ms >= publish_at + config.action_apply_delay_ms + config.motion_confirm_delay_ms);
            (void)printf("result at_ms=%" PRIu64 " position_01mm=%" PRId32
                " frames=%" PRIu32 " frame_during_wait=%u\n", now_ms,
                returned.position_01mm, context.frame_count, (unsigned int)frame_during_wait);
            result_taken = 1U;
            REQUIRE(AppInterfaceSimulation_RequestExit(&context) == SENSOR_SAFE_OK);
        }
        if ((publish_at != 0U) && (context.runtime.state == SAFETY_RUNTIME_STATE_IDLE) &&
            (context.active == 0U) && (context.restored != 0U)) { ended = 1U; break; }
    }
    REQUIRE(publish_at != 0U);
    REQUIRE(ended != 0U);
    if (scenario == PUBLISH_WAIT_NORMAL) { REQUIRE(result_taken != 0U); }
    if (scenario == PUBLISH_WAIT_CANCEL) { REQUIRE(result_taken == 0U); }
    (void)printf("PASS scenario=%u ended_at_ms=%" PRIu64 " state=%u safe=%u restored=%u\n",
        (unsigned int)scenario, now_ms, (unsigned int)context.runtime.state,
        (unsigned int)context.outputs_safe, (unsigned int)context.restored);
    return 0;
}

/*
 * 函数用途：顺序执行本回归的三个独立RAM场景并返回实际结果。
 * 调用场景：电脑上的针对性回归入口，不加入产品固件。
 * 关键约束：不访问外设、持久介质或正式证据工具；首个失败立即返回非零。
 */
int main(void)
{
    if (PublishWait_Run(PUBLISH_WAIT_NORMAL) != 0) { return 1; }
    if (PublishWait_Run(PUBLISH_WAIT_CANCEL) != 0) { return 1; }
    return PublishWait_Run(PUBLISH_WAIT_CRC);
}
