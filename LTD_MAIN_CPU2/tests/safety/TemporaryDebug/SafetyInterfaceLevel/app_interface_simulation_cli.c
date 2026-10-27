/* 纯RAM操作入口：虚拟时钟、原始DM4帧和真实值API；不打开串口、板级准入或实际输出。 */
#include "app_interface_simulation.h"
#include "Protocols/SensorSafe/Profiles/sensor_safe_profile.h"
#include "Protocols/Dm4/dm4_status.h"
#include <inttypes.h>
#include <stdio.h>
#include <string.h>

typedef enum {
    SCENARIO_NORMAL = 0, SCENARIO_CANCEL, SCENARIO_EXIT, SCENARIO_TIMEOUT,
    SCENARIO_CRC, SCENARIO_QUALITY, SCENARIO_OFFLINE, SCENARIO_OWNER_DENIED,
    SCENARIO_EXTERNAL
} SimulationScenario;
typedef struct {
    uint64_t steps;
    uint64_t step_ms;
    uint64_t inject_at_ms;
    SimulationScenario scenario;
} SimulationCliOptions;

/* 仅解析十进制，拒绝符号、空白、后缀及溢出。 */
static uint8_t SimulationCli_ParseUnsigned(
    const char *text, uint64_t *out_value)
{
    uint64_t value = UINT64_C(0);
    size_t index;

    if ((text == NULL) || (out_value == NULL) || (text[0] == '\0')) {
        return 0U;
    }
    for (index = 0U; text[index] != '\0'; index++) {
        uint64_t digit;
        if ((text[index] < '0') || (text[index] > '9')) {
            return 0U;
        }
        digit = (uint64_t)(text[index] - '0');
        if (value > ((UINT64_MAX - digit) / UINT64_C(10))) {
            return 0U;
        }
        value = value * UINT64_C(10) + digit;
    }
    *out_value = value;
    return 1U;
}

static const char *SimulationCli_ScenarioName(SimulationScenario scenario)
{
    static const char *names[] = {"normal", "cancel", "exit", "timeout", "crc",
        "quality", "offline", "owner-denied", "external"};
    return names[(unsigned int)scenario];
}

/* 输出RAM运行器参数说明，不打开设备。 */
static void SimulationCli_PrintHelp(const char *program)
{
    (void)printf("Usage: %s [--scenario normal|cancel|exit|timeout|crc|quality|offline|owner-denied] "
        "[--steps N] [--step-ms N] [--at-ms N]\n"
        "Defaults: normal, 3500 steps, 20 virtual ms/step, injection at 4000ms.\n"
        "Normal: parse 17, qualify RAM owner, collect result, acknowledged exit.\n"
        "Exit: collect result then STOP after 1000ms tracking; cancel: STOP in search.\n"
        "Offline: observe local safe outputs with unacknowledged TRIP still held.\n"
        "Legacy --cancel-at STEP and --fault-at STEP remain available.\n"
        "Exit 0 means the named RAM operation was observed; no board/A0 admission.\n", program);
}

/* 解析明确模型参数，缺项/溢出拒绝而不填投运值。 */
static uint8_t SimulationCli_ParseOptions(int argc, char **argv,
    SimulationCliOptions *options)
{
    int index;
    uint8_t legacy_at = 0U;
    uint64_t legacy_step = 0U;
    options->steps = 3500U;
    options->step_ms = 20U;
    options->inject_at_ms = 4000U;
    for (index = 1; index < argc; index += 2) {
        uint64_t value;
        if (index + 1 >= argc) { return 0U; }
        if (strcmp(argv[index], "--scenario") == 0) {
            unsigned int scenario;
            for (scenario = 0U; scenario <= (unsigned int)SCENARIO_EXTERNAL; scenario++) {
                if (strcmp(argv[index + 1], SimulationCli_ScenarioName((SimulationScenario)scenario)) == 0) {
                    break;
                }
            }
            if (scenario > (unsigned int)SCENARIO_EXTERNAL) { return 0U; }
            options->scenario = (SimulationScenario)scenario;
            continue;
        }
        if (SimulationCli_ParseUnsigned(argv[index + 1], &value) == 0U) { return 0U; }
        if (strcmp(argv[index], "--steps") == 0) { options->steps = value; }
        else if (strcmp(argv[index], "--step-ms") == 0) { options->step_ms = value; }
        else if (strcmp(argv[index], "--at-ms") == 0) { options->inject_at_ms = value; }
        else if (strcmp(argv[index], "--cancel-at") == 0) {
            legacy_at = 1U; legacy_step = value; options->scenario = SCENARIO_CANCEL;
        } else if (strcmp(argv[index], "--fault-at") == 0) {
            legacy_at = 1U; legacy_step = value; options->scenario = SCENARIO_EXTERNAL;
        } else { return 0U; }
    }
    if ((options->steps == 0U) || (options->steps > 1000000U) ||
        (options->step_ms == 0U) || (options->step_ms > 1000U) ||
        (legacy_step > UINT64_MAX / options->step_ms)) { return 0U; }
    if (legacy_at != 0U) { options->inject_at_ms = legacy_step * options->step_ms; }
    return 1U;
}

/* 这些明确参数只属于本命令行RAM模型。 */
static AppInterfaceSimulationConfig SimulationCli_MakeConfig(void)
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
    config.runtime.maximum_sample_age_ms = 250U;
    config.runtime.maximum_sample_counter_delta = 100U;
    config.runtime.minimum_position_01mm = 0;
    config.runtime.maximum_position_01mm = 20000;
    config.peer.sensor_address = 2U;
    config.peer.device_id = UINT64_C(0x53494D444D340001);
    config.peer.catalog_crc32 = 0U;
    config.peer.sensor_nonce = 1U;
    config.peer.report_period_ms = 500U;
    config.peer.key.sensor_type = SENSOR_SAFE_DM4_SENSOR_TYPE;
    config.peer.key.profile_id = SENSOR_SAFE_DM4_PROFILE_ID;
    config.peer.key.profile_version = SENSOR_SAFE_DM4_PROFILE_VERSION;
    config.peer.key.safety_function_id = SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER;
    config.peer.profile_config_crc32 = 0U; /* RAM配置在Init中生成真实协议摘要。 */
    config.peer.safety_param_crc32 = 1U;
    config.initial_sample.field_valid_mask = SENSOR_SAFE_DM4_LEVEL_REQUIRED_MASK;
    /* 新R02：液位、自激阶段、测水和磁零点开启；不从全零推定健康。 */
    config.initial_sample.dm4_status_raw = DM4_STATUS_MODE_LEVEL |
        DM4_STATUS_WATER_ENABLED | DM4_STATUS_MAGNETIC_ZERO_ENABLED |
        (1UL << DM4_STATUS_LEVEL_STAGE_SHIFT);
    config.initial_sample.signal_quality = 100U;
    config.initial_sample.software_version_x100 = 100U;
    config.initial_sample.storage_version_x100 = 100U;
    config.initial_sample.level_frequency_hz_x1000 = 5300000U;
    config.initial_sample.water_capacitance_pf_x1000 = 50000U;
    config.initial_sample.supply_voltage_mv = 24000U;
    config.initial_position_01mm = 11000;
    config.interface_position_01mm = 10000;
    config.frequency_gain_hz_x1000_per_01mm = 100U;
    config.action_apply_delay_ms = 20U;
    config.motion_confirm_delay_ms = 20U;
    config.stop_silence_ms = 150U;
    return config;
}

static const char *SimulationCli_StateName(SafetyRuntimeState state)
{
    switch (state) {
    case SAFETY_RUNTIME_STATE_IDLE: return "IDLE";
    case SAFETY_RUNTIME_STATE_ENTERING: return "ENTERING";
    case SAFETY_RUNTIME_STATE_SEARCHING: return "SEARCHING";
    case SAFETY_RUNTIME_STATE_TRACKING: return "TRACKING";
    case SAFETY_RUNTIME_STATE_EXITING: return "EXITING";
    case SAFETY_RUNTIME_STATE_FAULT_LOCKED: return "FAULT_LOCKED";
    case SAFETY_RUNTIME_STATE_STOPPING_FOR_REVERSAL: return "STOPPING_FOR_REVERSAL";
    case SAFETY_RUNTIME_STATE_STOPPING_FOR_STABILITY: return "STOPPING_FOR_STABILITY";
    default: return "UNKNOWN";
    }
}

static const char *SimulationCli_ActionName(SafetyRuntimeActionType action)
{
    switch (action) {
    case SAFETY_RUNTIME_ACTION_NONE: return "NONE";
    case SAFETY_RUNTIME_ACTION_SENSOR_START: return "SENSOR_START";
    case SAFETY_RUNTIME_ACTION_MOTION_MOVE: return "MOTION_MOVE";
    case SAFETY_RUNTIME_ACTION_MOTION_STOP: return "MOTION_STOP";
    case SAFETY_RUNTIME_ACTION_RESULT_PUBLISH: return "RESULT_PUBLISH";
    case SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE: return "RESULT_INVALIDATE";
    case SAFETY_RUNTIME_ACTION_SENSOR_STOP: return "SENSOR_STOP";
    case SAFETY_RUNTIME_ACTION_RESTORE_READY: return "RESTORE_READY";
    case SAFETY_RUNTIME_ACTION_TRIP: return "TRIP";
    default: return "UNKNOWN";
    }
}

static const char *SimulationCli_FaultName(SafetyRuntimeFaultReason reason)
{
    if (reason == SAFETY_RUNTIME_FAULT_NONE) { return "NONE"; }
    if (reason == SAFETY_RUNTIME_FAULT_SAMPLE_TIMEOUT) { return "SAMPLE_TIMEOUT"; }
    if (reason == SAFETY_RUNTIME_FAULT_EXTERNAL) { return "EXTERNAL"; }
    if (reason == SAFETY_RUNTIME_FAULT_ACTION_TIMEOUT) { return "ACTION_TIMEOUT"; }
    return "OTHER";
}

static const char *SimulationCli_ProtocolName(SensorSafeResult result)
{
    if (result == SENSOR_SAFE_OK) { return "OK"; }
    if (result == SENSOR_SAFE_BAD_CRC) { return "BAD_CRC"; }
    if (result == SENSOR_SAFE_BAD_DIAGNOSTIC) { return "BAD_DIAGNOSTIC"; }
    return "OTHER";
}

/* 输出本模型观察记录，不能描述为板级结果。 */
static void SimulationCli_PrintReadback(const char *label, uint64_t step,
    const AppInterfaceSimulationReadback *value)
{
    (void)printf("%s step=%" PRIu64 " time_ms=%" PRIu64 " state=%s action=%s"
        " action_id=%" PRIu32 " position_01mm=%" PRId32
        " frequency_hz_x1000=%" PRIu32 " frames=%" PRIu32
        " result_valid=%u outputs_safe=%u streaming=%u restored=%u"
        " active=%u qualified=%u cleanup_pending=%u fault=%s protocol=%s\n",
        label, step, value->now_ms, SimulationCli_StateName(value->state),
        SimulationCli_ActionName(value->action), value->action_id,
        value->position_01mm, value->frequency_hz_x1000, value->frame_count,
        value->result_valid, value->outputs_safe, value->streaming, value->restored,
        value->active, value->qualification_granted, value->restore_pending,
        SimulationCli_FaultName(value->fault_reason), SimulationCli_ProtocolName(value->protocol_result));
}

/* 比较需输出的模型状态，避免重复打印无变化记录。 */
static uint8_t SimulationCli_Changed(const AppInterfaceSimulationReadback *left,
    const AppInterfaceSimulationReadback *right)
{
    return (uint8_t)((left->state != right->state) || (left->action != right->action) ||
        (left->action_id != right->action_id) || (left->result_valid != right->result_valid) ||
        (left->restored != right->restored) || (left->outputs_safe != right->outputs_safe));
}

/* 主机RAM演练入口，不调用板级准入或实际输出。 */
int main(int argc, char **argv)
{
    SimulationCliOptions options = {0};
    AppInterfaceSimulationConfig config;
    AppInterfaceSimulation context = {0};
    AppInterfaceSimulationReadback value = {0}, previous = {0};
    AppInterfaceSimulationResult returned = {0};
    const SensorSafeProfileContract *contract = NULL;
    SensorSafeResult result;
    uint64_t step, now_ms = 0U, tracking_at = 0U, fault_at = 0U;
    uint64_t state_started = 0U, action_started = 0U;
    uint8_t injected = 0U, exit_sent = 0U, failed = 0U, ended = 0U;
    uint8_t states_seen[8] = {0};

    if ((argc == 2) && (strcmp(argv[1], "--help") == 0)) {
        SimulationCli_PrintHelp(argv[0]); return 0;
    }
    if (SimulationCli_ParseOptions(argc, argv, &options) == 0U) {
        (void)fprintf(stderr, "Invalid arguments. Use --help.\n"); return 2;
    }
    config = SimulationCli_MakeConfig();
    config.deny_model_output_resource = (uint8_t)(options.scenario == SCENARIO_OWNER_DENIED);
    result = SensorSafeProfile_Lookup(&config.peer.key, 1U, &contract);
    (void)printf("boundary scenario=%s domain=RAM_SIMULATION board_profile_lookup=%u "
        "production_admitted=0 board_command17_not_started=1\n",
        SimulationCli_ScenarioName(options.scenario), (unsigned int)result);
    if (result == SENSOR_SAFE_OK) {
        (void)fprintf(stderr, "Production refusal unexpectedly absent.\n"); return 3;
    }
    result = AppInterfaceSimulation_Init(&context, &config);
    if (result == SENSOR_SAFE_OK) {
        result = AppInterfaceSimulation_Command(&context, (const uint8_t *)"17", now_ms);
    }
    (void)printf("command text=17 domain=RAM_SIMULATION start_result=%u ticket=%" PRIu64
        " owner_phase=%u qualified=%u\n", (unsigned int)result,
        context.owner_ticket.ticket, (unsigned int)context.owner.phase, context.qualification_granted);
    if (options.scenario == SCENARIO_OWNER_DENIED) {
        (void)printf("qualification_denied state=%s qualified=%u frames=%" PRIu32 " actions=%" PRIu32 "\n",
            SimulationCli_StateName(context.runtime.state), context.qualification_granted,
            context.frame_count, context.runtime.last_action_id);
        return ((result != SENSOR_SAFE_OK) && (context.qualification_granted == 0U) &&
            (context.runtime.state == SAFETY_RUNTIME_STATE_IDLE) && (context.runtime.last_action_id == 0U)) ? 0 : 3;
    }
    if (result != SENSOR_SAFE_OK) {
        (void)fprintf(stderr, "Simulation start failed: %u\n", (unsigned int)result); return 3;
    }
    states_seen[SAFETY_RUNTIME_STATE_IDLE] = 1U;
    (void)AppInterfaceSimulation_Readback(&context, &previous);
    SimulationCli_PrintReadback("transition", 0U, &previous);
    states_seen[previous.state] = 1U;
    for (step = 0U; step < options.steps; step++) {
        now_ms += options.step_ms;
        if ((injected == 0U) && (now_ms >= options.inject_at_ms) &&
            (options.scenario != SCENARIO_NORMAL) && (options.scenario != SCENARIO_EXIT)) {
            if (options.scenario == SCENARIO_CANCEL) {
                result = AppInterfaceSimulation_Command(&context, (const uint8_t *)"STOP", context.now_ms);
                exit_sent = 1U;
            } else if (options.scenario == SCENARIO_EXTERNAL) {
                result = AppInterfaceSimulation_ReportFault(&context, UINT32_C(0x53494D01));
            } else {
                AppInterfaceSimulationSensorFault fault = APP_INTERFACE_SIMULATION_SENSOR_TIMEOUT;
                if (options.scenario == SCENARIO_CRC) { fault = APP_INTERFACE_SIMULATION_SENSOR_CRC; }
                if (options.scenario == SCENARIO_QUALITY) { fault = APP_INTERFACE_SIMULATION_SENSOR_QUALITY; }
                if (options.scenario == SCENARIO_OFFLINE) { fault = APP_INTERFACE_SIMULATION_SENSOR_OFFLINE; }
                result = AppInterfaceSimulation_InjectSensorFault(&context, fault);
            }
            (void)printf("injection time_ms=%" PRIu64 " kind=%s result=%u\n", now_ms,
                SimulationCli_ScenarioName(options.scenario), (unsigned int)result);
            injected = 1U;
            if (result != SENSOR_SAFE_OK) { failed = 1U; }
        }
        result = AppInterfaceSimulation_Step(&context, now_ms);
        if ((result != SENSOR_SAFE_OK) && (result != SENSOR_SAFE_TIMEOUT)) { failed = 1U; }
        if (AppInterfaceSimulation_Readback(&context, &value) != SENSOR_SAFE_OK) { return 3; }
        if (value.state < 8U) { states_seen[value.state] = 1U; }
        if (SimulationCli_Changed(&previous, &value) != 0U) {
            SimulationCli_PrintReadback("transition", step, &value);
        }
        if (value.state != previous.state) {
            (void)printf("state_duration state=%s duration_ms=%" PRIu64 " next=%s\n",
                SimulationCli_StateName(previous.state), now_ms - state_started,
                SimulationCli_StateName(value.state));
            state_started = now_ms;
        }
        if (value.action_id != previous.action_id) {
            if (previous.action_id != 0U) {
                (void)printf("action_duration action=%s id=%" PRIu32 " duration_ms=%" PRIu64 "\n",
                    SimulationCli_ActionName(previous.action), previous.action_id, now_ms - action_started);
            }
            action_started = now_ms;
        }
        if (value.rx_complete_ms != previous.rx_complete_ms) {
            (void)printf("uart6 frame=%" PRIu32 " baud=9600 frame_len=92 payload_len=44 function=0x02"
                " rx_sof_ms=%" PRIu64 " rx_complete_ms=%" PRIu64 " rx_span_ms=%" PRIu64
                " remote_age_ms=%u effective_age_ms=%" PRIu32 " age_valid=%u consumed_at_ms=%" PRIu64 "\n",
                value.frame_count, value.rx_sof_ms, value.rx_complete_ms,
                value.rx_complete_ms - value.rx_sof_ms,
                APP_INTERFACE_SIMULATION_FIRST_BYTE_MS, value.effective_age_ms,
                (unsigned int)(value.protocol_result == SENSOR_SAFE_OK), now_ms);
        }
        if ((returned.valid == 0U) && (value.state == SAFETY_RUNTIME_STATE_TRACKING) &&
            (AppInterfaceSimulation_TakeResult(&context, &returned) == SENSOR_SAFE_OK)) {
            tracking_at = now_ms;
            (void)printf("return_value time_ms=%" PRIu64 " captured_at_ms=%" PRIu64
                " position_01mm=%" PRId32 " frequency_hz_x1000=%" PRIu32 " sample_counter=%" PRIu32 "\n",
                now_ms, returned.captured_at_ms, returned.position_01mm,
                returned.frequency_hz_x1000, returned.sample_counter);
        }
        if ((exit_sent == 0U) && (returned.valid != 0U) &&
            ((options.scenario == SCENARIO_NORMAL) ||
             ((options.scenario == SCENARIO_EXIT) && (now_ms - tracking_at >= 1000U)))) {
            if (options.scenario == SCENARIO_EXIT) {
                result = AppInterfaceSimulation_Command(&context, (const uint8_t *)"STOP", now_ms);
            } else { result = AppInterfaceSimulation_RequestExit(&context); }
            (void)printf("exit_request time_ms=%" PRIu64 " reason=%s result=%u\n", now_ms,
                (options.scenario == SCENARIO_NORMAL) ? "result_collected" : "user_STOP_after_tracking",
                (unsigned int)result);
            exit_sent = 1U;
            if (result != SENSOR_SAFE_OK) { failed = 1U; }
        }
        if ((value.state == SAFETY_RUNTIME_STATE_FAULT_LOCKED) && (fault_at == 0U)) { fault_at = now_ms; }
        if ((value.state == SAFETY_RUNTIME_STATE_IDLE) && (value.restored != 0U) &&
            (value.active == 0U) && (value.qualification_granted == 0U)) { ended = 1U; break; }
        if ((value.state == SAFETY_RUNTIME_STATE_FAULT_LOCKED) && (value.outputs_safe != 0U) &&
            (value.result_valid == 0U)) {
            if (options.scenario == SCENARIO_OFFLINE) {
                if (now_ms - fault_at >= 500U) { ended = 1U; break; }
            } else if (value.action == SAFETY_RUNTIME_ACTION_NONE) { ended = 1U; break; }
        }
        previous = value;
    }
    SimulationCli_PrintReadback("summary", step, &value);
    (void)printf("owner phase=%u ticket=%" PRIu64 " cleanup_required=%u journal_stage=%u"
        " durable_closed_id=%" PRIu64 " ram_publication_id=%" PRIu64 " domain=RAM_SIMULATION\n",
        (unsigned int)context.owner.phase, context.owner_ticket.ticket, context.owner.cleanup_required,
        (unsigned int)context.stored_journal.stage, context.restore_receipt.durable_closed_id,
        context.restore_receipt.ram_publication_id);
    if ((ended == 0U) || (failed != 0U)) { return 3; }
    if ((options.scenario == SCENARIO_NORMAL) || (options.scenario == SCENARIO_EXIT)) {
        if ((returned.valid == 0U) || (value.state != SAFETY_RUNTIME_STATE_IDLE) ||
            (states_seen[SAFETY_RUNTIME_STATE_ENTERING] == 0U) ||
            (states_seen[SAFETY_RUNTIME_STATE_SEARCHING] == 0U) ||
            (states_seen[SAFETY_RUNTIME_STATE_TRACKING] == 0U) ||
            (states_seen[SAFETY_RUNTIME_STATE_EXITING] == 0U)) { return 3; }
    } else if (options.scenario == SCENARIO_CANCEL) {
        if ((returned.valid != 0U) || (value.state != SAFETY_RUNTIME_STATE_IDLE) ||
            (value.result_valid != 0U) || (value.outputs_safe == 0U)) { return 3; }
    } else {
        if ((value.state != SAFETY_RUNTIME_STATE_FAULT_LOCKED) || (value.restored != 0U) ||
            (value.qualification_granted == 0U)) { return 3; }
        if ((options.scenario == SCENARIO_TIMEOUT || options.scenario == SCENARIO_OFFLINE) &&
            (value.fault_reason != SAFETY_RUNTIME_FAULT_SAMPLE_TIMEOUT)) { return 3; }
        if ((options.scenario == SCENARIO_CRC) && (value.protocol_result != SENSOR_SAFE_BAD_CRC)) { return 3; }
        if ((options.scenario == SCENARIO_QUALITY) && (value.protocol_result != SENSOR_SAFE_BAD_DIAGNOSTIC)) { return 3; }
        if (options.scenario == SCENARIO_OFFLINE) {
            (void)printf("containment_complete=0 STOP_ACK=absent cleanup_obligation=held recovery=forbidden\n");
            if ((value.action != SAFETY_RUNTIME_ACTION_TRIP) || (value.streaming == 0U)) { return 3; }
        }
    }
    (void)printf("operation_observed=1 scenario=%s board_admitted=0 formal_A0_pass=0\n",
        SimulationCli_ScenarioName(options.scenario));
    return 0;
}
