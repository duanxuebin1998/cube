/*
 * 模块职责：独立Debug的SSB传感器通信与ILFLOW真实测量流程试跑。
 * 复用边界：协议、运行核、坐标和电机均使用原实现；ILFLOW不执行AO/DO，不创建正式恢复记录。
 */
#include "app_sensor_safe_bench.h"
#include "app_sensor_safe_hello_probe.h"

#include "app_interface_board_coordinator.h"
#include "app_interface_sensor.h"
#include "app_main.h"
#include "sensor_uart6_owner.h"
#include "system_parameter.h"
#include "Protocols/Dm4/dm4_status.h"
#include "Protocols/Dm4/V4/multiparam_v4_communication.h"
#include "Protocols/SensorSafe/Identity/sensor_safe_identity.h"
#include "Protocols/SensorSafe/Platform/sensor_safe_uart6.h"
#include "Protocols/SensorSafe/Core/sensor_safe_frame.h"
#include "Protocols/SensorSafe/Core/sensor_safe_crc32c.h"
#include "Protocols/SensorSafe/Profiles/sensor_safe_profile_dm4.h"
#include "Safety/Internal/Arbiter/safety_fram_internal.h"
#include "usart.h"
#include "motor_ctrl.h"
#include "encoder.h"
#include "power_monitor.h"
#include "fault_manager.h"
#include "AoOutput/ao_output.h"
#include "Safety/Public/safety_runtime.h"
#include "Safety/Public/safety_position_coordinate.h"
#include <limits.h>

#include <stdio.h>
#include <string.h>

/* 只读RAM标志供TIM4观察；暂停保持到ILFLOWOFF或复位，不写芯片、不伪造反馈。 */
static volatile uint8_t s_flow_outputs_suspended;

uint8_t AppSensorSafeBench_OutputsSuspended(void)
{
    return s_flow_outputs_suspended;
}

static struct {
    SensorSafeServiceContext service;
    SensorSafeIdentityContext identity;
    SafetyOutputActivityLease activity;
    SafetyFramStatus storage_result;
    uint32_t generation;
    uint8_t uart_prepared;
    uint8_t uart_reserved;
    uint8_t identity_writes_allowed;
} s_bench;

/* 只核原维护活动和真实串口预留；不是安全测量票，也不允许访问运动或输出。 */
static SensorSafeResult Bench_Authority(void *context, uint32_t expected, uint32_t *actual)
{
    if (context != &s_bench || actual == NULL || s_bench.uart_reserved != 1U ||
        s_bench.generation == 0U || (expected != 0U && expected != s_bench.generation) ||
        SafetyOutputAccess_CheckOrdinaryActivity(s_bench.activity) != SAFETY_OUTPUT_ACCESS_GRANTED ||
        (SensorUart6Owner_Is(SENSOR_UART6_OWNER_ENGINEERING_HANDOVER) == 0U &&
         SensorUart6Owner_Is(SENSOR_UART6_OWNER_SENSOR_SAFE) == 0U)) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    *actual = s_bench.generation;
    return SENSOR_SAFE_OK;
}

/* 固定身份槽通过现有FRAM仲裁完整读，结束原票后再报告结果。 */
static uint8_t Bench_ReadIdentity(uint32_t address, uint8_t *data, size_t length)
{
    SafetyFramTransaction transaction;
    SafetyFramStatus ended;
    if (length != SENSOR_SAFE_IDENTITY_SLOT_SIZE || data == NULL ||
        SafetyOutputAccess_CheckOrdinaryActivity(s_bench.activity) != SAFETY_OUTPUT_ACCESS_GRANTED) {
        s_bench.storage_result = SAFETY_FRAM_INVALID_ARGUMENT;
        return 0U;
    }
    transaction = SafetyFram_Begin(SAFETY_FRAM_OWNER_SENSOR_IDENTITY, address,
        (uint32_t)length, SAFETY_FRAM_READ);
    s_bench.storage_result = transaction.status;
    if (transaction.status != SAFETY_FRAM_OK) { return 0U; }
    s_bench.storage_result = SafetyFram_Read(transaction, 0U, data, (uint32_t)length);
    ended = SafetyFram_End(transaction);
    if (ended != SAFETY_FRAM_OK) { s_bench.storage_result = ended; }
    return (uint8_t)(s_bench.storage_result == SAFETY_FRAM_OK);
}

/* 仅有效旧记录允许原身份算法预留；不增加空白初始化或远程维护入口。 */
static uint8_t Bench_WriteIdentity(uint32_t address, const uint8_t *data, size_t length)
{
    SafetyFramTransaction transaction;
    SafetyFramStatus ended;
    if (s_bench.identity_writes_allowed != 1U || length != SENSOR_SAFE_IDENTITY_SLOT_SIZE ||
        data == NULL || SafetyOutputAccess_CheckOrdinaryActivity(s_bench.activity) != SAFETY_OUTPUT_ACCESS_GRANTED) {
        s_bench.storage_result = SAFETY_FRAM_STATE_ERROR;
        return 0U;
    }
    transaction = SafetyFram_Begin(SAFETY_FRAM_OWNER_SENSOR_IDENTITY, address,
        (uint32_t)length, SAFETY_FRAM_WRITE);
    s_bench.storage_result = transaction.status;
    if (transaction.status != SAFETY_FRAM_OK) { return 0U; }
    s_bench.storage_result = SafetyFram_WriteChunk(transaction, 0U, data, (uint32_t)length);
    ended = SafetyFram_End(transaction);
    if (ended != SAFETY_FRAM_OK) { s_bench.storage_result = ended; }
    return (uint8_t)(s_bench.storage_result == SAFETY_FRAM_OK);
}

/* 空白检测只为拒绝自动初始化；损坏/冲突仍交原双槽算法判定，不另写CRC规则。 */
static SensorSafeIdentityResult Bench_PrepareIdentity(void)
{
    const SensorSafeIdentityOps ops = {Bench_ReadIdentity, Bench_WriteIdentity};
    const uint32_t addresses[2] = {SENSOR_SAFE_IDENTITY_SLOT_A_ADDRESS, SENSOR_SAFE_IDENTITY_SLOT_B_ADDRESS};
    uint8_t raw[SENSOR_SAFE_IDENTITY_SLOT_SIZE];
    uint8_t blank_mask = 0U;
    size_t slot, byte;
    s_bench.identity_writes_allowed = 0U;
    for (slot = 0U; slot < 2U; ++slot) {
        uint8_t zero = 1U, erased = 1U;
        if (Bench_ReadIdentity(addresses[slot], raw, sizeof(raw)) == 0U) {
            return SENSOR_SAFE_IDENTITY_STORAGE_ERROR;
        }
        for (byte = 0U; byte < sizeof(raw); ++byte) {
            if (raw[byte] != 0U) { zero = 0U; }
            if (raw[byte] != 0xFFU) { erased = 0U; }
        }
        if (zero != 0U || erased != 0U) { blank_mask |= (uint8_t)(1U << slot); }
    }
    printf("SSB 身份槽 空白掩码=0x%02X FRAM=%u\r\n", (unsigned int)blank_mask,
        (unsigned int)s_bench.storage_result);
    if (blank_mask == 3U) {
        printf("SSB 拒绝：身份双槽空白，须由原本地维护流程初始化；本命令不写空白介质\r\n");
        return SENSOR_SAFE_IDENTITY_NOT_INITIALIZED;
    }
    s_bench.identity_writes_allowed = 1U;
    return SensorSafeIdentity_Initialize(&s_bench.identity, &ops);
}

/*
 * 本地维护边界：2026-10-27，任务01a1393a，用户批准先备份旧审计再初始化会话两槽。
 * 请求只由已连接的调试器写入RAM；没有串口配置入口，复位后请求和备份资格都清零。
 * 电脑保存512字节备份后才写request=2；固件还会逐字核对原内容未变。
 */
static struct {
    volatile uint32_t request;
    uint32_t completed_request, success, capture_ready, identity_result;
    uint8_t original[512];
    uint8_t current[512];
} s_bench_maintenance;

/* 整个旧审计区只给读票，分64字节沿原BSP超时预算读取并归还同一票。 */
static uint8_t Bench_ReadLegacyAudit(uint8_t *data)
{
    SafetyFramTransaction transaction;
    SafetyFramStatus ended;
    uint32_t offset;
    transaction = SafetyFram_Begin(SAFETY_FRAM_OWNER_ENGINEERING_LEGACY_READ,
        0x1100U, sizeof(s_bench_maintenance.original), SAFETY_FRAM_READ);
    s_bench.storage_result = transaction.status;
    if (transaction.status != SAFETY_FRAM_OK) { return 0U; }
    for (offset = 0U; offset < sizeof(s_bench_maintenance.original); offset += 64U) {
        s_bench.storage_result = SafetyFram_Read(transaction, offset, data + offset, 64U);
        if (s_bench.storage_result != SAFETY_FRAM_OK) { break; }
    }
    ended = SafetyFram_End(transaction);
    if (ended != SAFETY_FRAM_OK) { s_bench.storage_result = ended; }
    return (uint8_t)(s_bench.storage_result == SAFETY_FRAM_OK);
}

/*
 * 本地一次性维护：先保留旧镜像；用户批准的退役操作只覆盖0x1100..0x117F。
 * 旧审计头不匹配、内容变化或写回失败都直接返回，不猜测未知会话的历史高水位。
 */
static void Bench_LocalMaintenance(void)
{
    const uint8_t legacy_header[12] = {0x54U, 0x46U, 0x50U, 0x53U, 2U, 0U, 0U, 0U, 248U, 0U, 0U, 0U};
    const SensorSafeIdentityOps ops = {Bench_ReadIdentity, Bench_WriteIdentity};
    uint8_t blank[SENSOR_SAFE_IDENTITY_SLOT_SIZE];
    const uint32_t request = s_bench_maintenance.request;
    s_bench_maintenance.request = 0U;
    s_bench_maintenance.completed_request = request;
    s_bench_maintenance.success = 0U;
    s_bench_maintenance.identity_result = UINT32_MAX;
    s_bench.identity_writes_allowed = 0U;
    if ((CoreDebug->DHCSR & CoreDebug_DHCSR_C_DEBUGEN_Msk) == 0U ||
        (request != 1U && request != 2U)) {
        printf("SSB 本地维护拒绝：须有真实调试器及单次明确请求\r\n"); return;
    }
    if (Bench_ReadLegacyAudit(s_bench_maintenance.current) == 0U) { return; }
    if (request == 1U) {
        (void)memcpy(s_bench_maintenance.original, s_bench_maintenance.current,
            sizeof(s_bench_maintenance.original));
        s_bench_maintenance.capture_ready = 1U;
        s_bench_maintenance.success = 1U;
        return;
    }
    if (s_bench_maintenance.capture_ready != 1U ||
        memcmp(s_bench_maintenance.original, s_bench_maintenance.current,
            sizeof(s_bench_maintenance.original)) != 0 ||
        memcmp(s_bench_maintenance.original, legacy_header, sizeof(legacy_header)) != 0) {
        s_bench_maintenance.capture_ready = 0U;
        printf("SSB 本地维护拒绝：未备份、内容变化或不是已批准的旧审计格式\r\n"); return;
    }
    s_bench_maintenance.capture_ready = 0U;
    s_bench.identity_writes_allowed = 1U;
    (void)memset(blank, 0xFF, sizeof(blank));
    if (Bench_WriteIdentity(SENSOR_SAFE_IDENTITY_SLOT_A_ADDRESS, blank, sizeof(blank)) != 0U &&
        Bench_WriteIdentity(SENSOR_SAFE_IDENTITY_SLOT_B_ADDRESS, blank, sizeof(blank)) != 0U) {
        s_bench_maintenance.identity_result = SensorSafeIdentity_Initialize(&s_bench.identity, &ops);
    }
    s_bench.identity_writes_allowed = 0U;
    if (s_bench_maintenance.identity_result == SENSOR_SAFE_IDENTITY_OK &&
        Bench_ReadLegacyAudit(s_bench_maintenance.current) != 0U &&
        memcmp(s_bench_maintenance.original + 128U, s_bench_maintenance.current + 128U,
            sizeof(s_bench_maintenance.original) - 128U) == 0) {
        s_bench_maintenance.success = 1U;
    }
}

/* 消费真实ISR时间戳，复用原服务验收；不把循环时间冒充接收时间。 */
static SensorSafeResult Bench_Pump(uint64_t *now_ms)
{
    SensorSafeUart6Event event;
    SensorSafeResult result = SensorSafeUart6_TakeEvent(&event);
    if (App_CaptureInterfaceMonotonicClock(NULL, now_ms) != 1U) { return SENSOR_SAFE_STATE_ERROR; }
    if (result != SENSOR_SAFE_OK && result != SENSOR_SAFE_TIMEOUT) { return result; }
    if (event.kind == SENSOR_SAFE_UART6_EVENT_ERROR) {
        if (event.timestamp_valid == 1U) {
            SensorSafeService_ReportReceiveError(&s_bench.service, event.result, event.rx_complete_time_ms);
        }
        return event.result;
    }
    if (event.kind == SENSOR_SAFE_UART6_EVENT_FRAME) {
        if (event.frame[SENSOR_SAFE_CTRL_OFFSET_FRAME_TYPE] == SENSOR_SAFE_CTRL_RSP_FRAME_TYPE) {
            result = SensorSafeService_HandleControlResponse(&s_bench.service, event.frame,
                event.frame_len, event.rx_complete_time_ms);
            printf("SSB 控制应答 长度=%u SOF=%llu 完成=%llu 返回=%u\r\n",
                (unsigned int)event.frame_len, (unsigned long long)event.rx_sof_time_ms,
                (unsigned long long)event.rx_complete_time_ms, (unsigned int)result);
        } else {
            result = SensorSafeService_HandleRuntimeReport(&s_bench.service, event.frame,
                event.frame_len, event.rx_sof_time_ms, event.rx_complete_time_ms, *now_ms);
            if (result == SENSOR_SAFE_OK) {
                SensorSafeDm4Payload payload;
                SensorSafeSnapshot snapshot;
                result = SensorSafeService_ReadDm4Snapshot(&s_bench.service, *now_ms, &payload, &snapshot);
                if (result == SENSOR_SAFE_OK) {
                    printf("SSB 数据 帧=%lu 长度=%u SOF=%llu 完成=%llu 序号=%lu 样本=%lu 频率mHz=%lu 质量=%u\r\n",
                        (unsigned long)s_bench.service.accepted_frame_count, (unsigned int)event.frame_len,
                        (unsigned long long)snapshot.rx_sof_time_ms, (unsigned long long)snapshot.rx_complete_time_ms,
                        (unsigned long)snapshot.stream_seq, (unsigned long)snapshot.sample_counter,
                        (unsigned long)payload.level_frequency_hz_x1000, (unsigned int)payload.signal_quality);
                }
            }
        }
        if (result != SENSOR_SAFE_OK) { return result; }
    }
    return SensorSafeService_Tick(&s_bench.service, *now_ms);
}

/* 等待原事务及静默确认，时间到即返回原错误；取消只在可受控停止的阶段处理。 */
static SensorSafeResult Bench_WaitReady(uint64_t deadline_ms, uint64_t *now_ms)
{
    SensorSafeResult result;
    do {
        result = Bench_Pump(now_ms);
        if (result != SENSOR_SAFE_OK) { return result; }
        if (s_bench.service.bus.pending.active == 0U && s_bench.service.bus.silence_pending == 0U &&
            (s_bench.service.bus.state == SENSOR_SAFE_BUS_CONTROL_READY ||
             s_bench.service.bus.state == SENSOR_SAFE_BUS_OFFLINE)) { return SENSOR_SAFE_OK; }
        HAL_Delay(1U);
    } while (*now_ms < deadline_ms);
    return SENSOR_SAFE_TIMEOUT;
}

/* 每次HELLO都消费原身份算法刚确认的新nonce，持久化失败不发送。 */
static SensorSafeResult Bench_Hello(uint32_t timeout_ms, uint64_t now_ms)
{
    uint32_t nonce = 0U;
    SensorSafeIdentityResult identity = SensorSafeIdentity_NextHostNonce(&s_bench.identity, &nonce);
    if (identity != SENSOR_SAFE_IDENTITY_OK) {
        printf("SSB 身份预留失败 identity=%u FRAM=%u\r\n", (unsigned int)identity,
            (unsigned int)s_bench.storage_result);
        return SENSOR_SAFE_STATE_ERROR;
    }
    printf("SSB HELLO nonce=%lu\r\n", (unsigned long)nonce);
    return SensorSafeService_Hello(&s_bench.service, 0U, nonce, now_ms, timeout_ms);
}

/* 故障后仅排完旧接收尝试并等待真实帧间空闲；不重新发布数据或清除UART故障。 */
static SensorSafeResult Bench_WaitControlIdle(uint64_t deadline_ms, uint64_t *now_ms)
{
    uint64_t last_frame_complete_ms = *now_ms;
    while (*now_ms < deadline_ms) {
        SensorSafeUart6Event event;
        SensorSafeResult result = SensorSafeUart6_TakeEvent(&event);
        if (App_CaptureInterfaceMonotonicClock(NULL, now_ms) != 1U) { return SENSOR_SAFE_STATE_ERROR; }
        if (result != SENSOR_SAFE_OK && result != SENSOR_SAFE_TIMEOUT) { return result; }
        if (event.kind == SENSOR_SAFE_UART6_EVENT_ERROR) { return event.result; }
        if (event.kind == SENSOR_SAFE_UART6_EVENT_FRAME) {
            last_frame_complete_ms = event.rx_complete_time_ms;
        }
        result = SensorSafeUart6_CheckControlIdle(last_frame_complete_ms, *now_ms);
        if (result != SENSOR_SAFE_BUSY) { return result; }
        HAL_Delay(1U);
    }
    return SENSOR_SAFE_TIMEOUT;
}

/* 收到十帧或STOP后走原STOP/静默路径；协议故障只在旧帧结束后尝试一次HELLO清场。 */
static SensorSafeResult Bench_Stop(const SensorSafeProfileContract *profile, uint32_t timeout_ms,
    uint64_t *now_ms, uint8_t recover)
{
    SensorSafeResult result = SENSOR_SAFE_BUSY;
    const uint64_t deadline = *now_ms + timeout_ms + profile->timing.silence_confirm_ms + 100U;
    if (recover == 0U && s_bench.service.bus.state == SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY) {
        while (result == SENSOR_SAFE_BUSY && *now_ms < deadline) {
            result = SensorSafeUart6_CheckControlIdle(s_bench.service.last_frame_attempt_complete_ms, *now_ms);
            if (result == SENSOR_SAFE_OK) { result = SensorSafeService_Stop(&s_bench.service, *now_ms, timeout_ms); }
            if (result == SENSOR_SAFE_BUSY) {
                result = Bench_Pump(now_ms);
                if (result != SENSOR_SAFE_OK) { break; }
                result = SENSOR_SAFE_BUSY;
                HAL_Delay(1U);
            }
        }
    } else if (recover != 0U) {
        result = Bench_WaitControlIdle(deadline, now_ms);
        printf("SSB 故障清场 帧间空闲返回=%u\r\n", (unsigned int)result);
        if (result == SENSOR_SAFE_OK) { result = Bench_Hello(timeout_ms, *now_ms); }
    } else {
        result = SENSOR_SAFE_OK;
    }
    if (result == SENSOR_SAFE_OK) { result = Bench_WaitReady(deadline, now_ms); }
    if (result == SENSOR_SAFE_OK) { result = SensorSafeUart6_DeactivateForService(&s_bench.service, deadline); }
    if (result == SENSOR_SAFE_OK) { s_bench.uart_reserved = 0U; }
    printf("SSB STOP/静默/归还 返回=%u UART占用=%u\r\n", (unsigned int)result,
        (unsigned int)SensorSafeUart6_IsActive());
    return result;
}

/* 500ms仅用于当前台架的CPU2 STOP应答等待。 */
enum {
    BENCH_STOP_TIMEOUT_MS = 500U,
    BENCH_V632_START_TIMEOUT_MS = 700U,
    BENCH_V632_FIRST_SOF_MS = 150U,
    BENCH_V632_FIRST_COMPLETE_MS = 270U,
    BENCH_V632_PAD_OBSERVE_MS = 1500U,
    BENCH_V632_PAD_FRAME_MS = 200U,
    BENCH_V632_PAD_MAX_SEQ = 3U,
    BENCH_V632_PAD_WIRE_LEN = SENSOR_SAFE_DM4_FRAME_LEN + SENSOR_SAFE_PROBE_PADDING_SIZE
};

typedef struct {
    SensorSafeStartPayload start;
    uint64_t device_id;
    uint8_t address;
} BenchV632Binding;

typedef struct {
    uint8_t wire[BENCH_V632_PAD_WIRE_LEN];
    size_t used;
    uint64_t sof_ms;
} BenchV632Receiver;

typedef struct {
    BenchV632Binding binding;
    BenchV632Receiver receiver;
    SensorSafeMonitorContext monitor;
    SensorSafeProfileContract profile;
    uint64_t session;
} BenchV632Flow;

static SensorSafeResult Bench_StartV632Flow(BenchV632Flow *flow, uint64_t deadline, uint64_t *now_ms);
static SensorSafeResult Bench_PollV632Flow(BenchV632Flow *flow, uint64_t *now_ms);
static SensorSafeResult Bench_StopV632(const SensorSafeProfileContract *profile,
    uint8_t address, uint64_t session, uint64_t *now_ms);

/* 一次试跑只保存RAM状态和观察结果，不装入板端输出/恢复owner。 */
/* 换向诊断只留最后一笔STOP的现场数据，确认停稳且归还UART后统一打印。 */
typedef struct {
    MotorCtrlMotionObservation last_motion;
    uint64_t deadline_ms;
    uint64_t applied_ms;
    uint64_t first_zero_ms;
    uint64_t confirmed_ms;
    uint64_t delivered_ms;
    uint64_t cleanup_settled_ms;
    uint32_t id;
    uint32_t submit_result;
    uint32_t zero_lost_count;
    int32_t initial_velocity;
} BenchStopTrace;

static struct {
    SafetyRuntime runtime;
    SafetyRuntimeAction pending;
    SafetyRuntimeAction observed_result;
    SafetyConfigSnapshot parameters;
    SafetyPositionCoordinateConversion coordinate;
    uint64_t started_ms;
    uint64_t applied_ms;
    uint64_t zero_since_ms;
    uint64_t last_observation_ms;
    uint64_t last_sensor_origin_ms;
    uint32_t error;
    int32_t initial_position_01mm;
    int32_t command_length_01mm;
    uint8_t applied;
    uint8_t zero_seen;
    uint8_t start_submitted;
    uint8_t cancel_requested;
    uint8_t result_valid;
    uint8_t result_observed;
    uint8_t cleanup_failed;
    uint8_t enabled_for_test;
    BenchStopTrace stop_trace;
} s_flow;

/* 状态名只用于试跑日志，沿用原运行核枚举，不另建一套状态机。 */
static const char *Bench_FlowStateName(SafetyRuntimeState state)
{
    static const char *const names[] = {"IDLE", "ENTERING", "SEARCHING", "TRACKING", "EXITING",
        "FAULT_LOCKED", "STOPPING_FOR_REVERSAL", "STOPPING_FOR_STABILITY"};
    return (unsigned int)state < sizeof(names) / sizeof(names[0]) ? names[state] : "INVALID";
}

/* 复用原编码器坐标及钢带模型；试跑额外限制离起点100mm即请求停止，不改产品参数。 */
static uint32_t Bench_FlowObserve(const AppInterfaceBoardCoordinatorConfig *config,
    uint64_t *now_ms, MotorCtrlMotionObservation *motion, int32_t *position_01mm,
    uint8_t enforce_travel)
{
    EncoderPositionSample position = {0};
    int64_t converted = 0, travel;
    uint32_t error;
    if (SafetyOutputAccess_CheckOrdinaryActivity(s_bench.activity) != SAFETY_OUTPUT_ACCESS_GRANTED ||
        PowerMonitor_IsMotorInhibited() || Encoder_HasLatchedFault() ||
        Encoder_ReadPositionSample(&position) != 1U ||
        App_CaptureInterfaceMonotonicClock(NULL, now_ms) != 1U ||
        *now_ms < position.capture_at_ms ||
        *now_ms - position.capture_at_ms > config->binding.input.maximum_position_age_ms ||
        SafetyPositionCoordinate_Convert(&s_flow.coordinate, position.encoder_count, &converted) !=
            SAFETY_POSITION_COORDINATE_RESULT_OK || converted < INT32_MIN || converted > INT32_MAX) {
        return SYSTEM_CALL_CONDITION_ERROR;
    }
    *position_01mm = (int32_t)converted;
    if (enforce_travel != 0U) {
        travel = converted - (int64_t)s_flow.initial_position_01mm;
        if (travel <= -1000 || travel >= 1000 || converted < s_flow.runtime.config.minimum_position_01mm ||
            converted > s_flow.runtime.config.maximum_position_01mm) { return PARAM_RANGE_ERROR; }
    }
    error = MotorCtrl_ReadMotionObservation(App_CaptureInterfaceMonotonicClock, NULL, motion);
    if (error != NO_ERROR) { return error; }
    *now_ms = motion->read_completed_at_ms;
    if (motion->read_completed_at_ms - motion->read_started_at_ms > config->binding.motion.max_observation_span_ms ||
        (motion->gstat_raw & config->binding.motion.gstat_reject_mask) != 0U ||
        (motion->drv_status_raw & config->binding.motion.drv_status_reject_mask) != 0U ||
        (motion->rampstat_raw & config->binding.input.motion_policy.rampstat_reject_mask) != 0U) {
        return MOTOR_UNKNOWN_FEEDBACK;
    }
    if (motion->raw_velocity != 0 && HAL_GPIO_ReadPin(DRV_ENN_GPIO_Port, DRV_ENN_Pin) != GPIO_PIN_RESET) {
        return MOTOR_UNKNOWN_FEEDBACK;
    }
    return NO_ERROR;
}

/* 原HELLO/静默/START流程使用本动作绝对截止；收到取消后不再提交新START。 */
static SensorSafeResult Bench_FlowStartSensor(const AppInterfaceBoardCoordinatorConfig *config,
    uint64_t *now_ms)
{
    SensorSafeResult result;
    const uint64_t deadline = s_flow.runtime.pending_deadline_ms;
    result = Bench_Hello(config->binding.sensor.control_timeout_ms, *now_ms);
    if (result == SENSOR_SAFE_OK) { result = Bench_WaitReady(deadline, now_ms); }
    if (result != SENSOR_SAFE_OK) { return result; }
    if (HasEffectiveCommandSwitchRequest()) { return SENSOR_SAFE_BUSY; }
    if (*now_ms >= deadline || deadline - *now_ms <= config->binding.uart_tx_budget_ms) {
        return SENSOR_SAFE_DEADLINE_EXPIRED;
    }
    s_flow.start_submitted = 1U;
    const uint32_t timeout = deadline - *now_ms < config->binding.sensor.control_timeout_ms ?
        (uint32_t)(deadline - *now_ms) : config->binding.sensor.control_timeout_ms;
    result = SensorSafeService_StartCandidate(&s_bench.service,
        config->binding.endpoints[0].safety_param_crc32, *now_ms, timeout);
    while (result == SENSOR_SAFE_OK && s_bench.service.bus.pending.active != 0U && *now_ms < deadline) {
        result = Bench_Pump(now_ms);
        if (result == SENSOR_SAFE_OK) { HAL_Delay(1U); }
    }
    if (result != SENSOR_SAFE_OK) { return result; }
    return *now_ms < deadline && SensorSafeService_IsActive(&s_bench.service) != 0U ?
        SENSOR_SAFE_OK : SENSOR_SAFE_DEADLINE_EXPIRED;
}

/* 每次只调用原核一次；已提交MOVE取消复用原停止入口，不等达速、不伪造MOVE完成。 */
static SafetyRuntimeResult Bench_FlowTick(SafetyRuntimeEvent *event, uint64_t *now_ms)
{
    SafetyRuntimeAction action = {0};
    SafetyRuntimeTickObservation observation = {0};
    const SafetyRuntimeState before = s_flow.runtime.state;
    SafetyRuntimeResult result;
    if (event->type == SAFETY_RUNTIME_EVENT_CANCEL && s_flow.pending.type == SAFETY_RUNTIME_ACTION_MOTION_MOVE &&
        s_flow.applied == 1U) {
        result = SafetyRuntime_TickCancelSubmittedMotionObserved(&s_flow.runtime, event, &s_flow.runtime,
            &action, &observation, s_flow.pending.action_id);
    } else if (event->type == SAFETY_RUNTIME_EVENT_CANCEL && s_flow.applied == 0U &&
        (s_flow.pending.type == SAFETY_RUNTIME_ACTION_MOTION_MOVE ||
         (s_flow.pending.type == SAFETY_RUNTIME_ACTION_SENSOR_START && s_flow.start_submitted == 0U))) {
        result = SafetyRuntime_TickCancelUnsubmittedObserved(&s_flow.runtime, event, &s_flow.runtime,
            &action, &observation, s_flow.pending.action_id);
    } else {
        result = SafetyRuntime_TickObserved(&s_flow.runtime, event, &s_flow.runtime, &action, &observation);
    }
    if (event->type == SAFETY_RUNTIME_EVENT_ACTION_COMPLETED || event->type == SAFETY_RUNTIME_EVENT_RESTORE_COMMITTED) {
        if (event->action_type == SAFETY_RUNTIME_ACTION_MOTION_STOP && result == SAFETY_RUNTIME_RESULT_OK) {
            s_flow.stop_trace.delivered_ms = event->now_ms;
        }
        (void)memset(&s_flow.pending, 0, sizeof(s_flow.pending));
    }
    if (action.type != SAFETY_RUNTIME_ACTION_NONE) {
        s_flow.pending = action; s_flow.applied = 0U; s_flow.zero_seen = 0U;
        printf("ILFLOW 动作=%u 编号=%lu 方向=%u 速度0.01m/min=%lu t=%llu ms\r\n",
            (unsigned int)action.type, (unsigned long)action.action_id, (unsigned int)action.direction,
            (unsigned long)action.speed_x100, (unsigned long long)(event->now_ms - s_flow.started_ms));
    }
    if (before != s_flow.runtime.state) {
        printf("ILFLOW 状态 %s -> %s t=%llu ms\r\n", Bench_FlowStateName(before),
            Bench_FlowStateName(s_flow.runtime.state), (unsigned long long)(event->now_ms - s_flow.started_ms));
    }
    if (s_flow.runtime.state == SAFETY_RUNTIME_STATE_EXITING || s_flow.runtime.state == SAFETY_RUNTIME_STATE_FAULT_LOCKED) {
        s_flow.result_valid = 0U;
    }
    *now_ms = event->now_ms;
    return result;
}

/* 物理动作只复用原驱动；结果动作只提交试跑RAM，不构造AO/DO资格或反馈。 */
static SensorSafeResult Bench_FlowAction(const AppInterfaceBoardCoordinatorConfig *config,
    const SensorSafeProfileContract *profile, BenchV632Flow *v632, uint64_t *now_ms,
    const MotorCtrlMotionObservation *motion, int32_t position_01mm, SafetyRuntimeEvent *event)
{
    const SafetyRuntimeAction *action = &s_flow.pending;
    SensorSafeResult result = SENSOR_SAFE_OK;
    uint32_t magnitude, ignored, speed = 0U, error = NO_ERROR;
    if (*now_ms >= s_flow.runtime.pending_deadline_ms) { return SENSOR_SAFE_DEADLINE_EXPIRED; }
    if (s_flow.applied == 0U) {
        if (action->type == SAFETY_RUNTIME_ACTION_SENSOR_START) {
            result = v632 == NULL ? Bench_FlowStartSensor(config, now_ms) :
                Bench_StartV632Flow(v632, s_flow.runtime.pending_deadline_ms, now_ms);
            if (result == SENSOR_SAFE_BUSY && s_flow.start_submitted == 0U) { return SENSOR_SAFE_BUSY; }
        } else if (action->type == SAFETY_RUNTIME_ACTION_MOTION_MOVE) {
            if (HasEffectiveCommandSwitchRequest()) { return SENSOR_SAFE_BUSY; }
            const int64_t length = s_flow.coordinate.engineering_origin - position_01mm;
            if (length < 0 || length > INT32_MAX) { return SENSOR_SAFE_DATA_INVALID; }
            s_flow.command_length_01mm = (int32_t)length;
            error = MotorCtrl_ProjectInterfaceVelocity(action->speed_x100, 0U, (int32_t)length, &magnitude, &ignored);
            if (error == NO_ERROR && (magnitude == 0U || magnitude > TMC5130_MAX_VELOCITY ||
                (action->direction != SAFETY_FIXED_FREQUENCY_DIRECTION_UP &&
                 action->direction != SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN))) { error = PARAM_RANGE_ERROR; }
            if (HasEffectiveCommandSwitchRequest()) { return SENSOR_SAFE_BUSY; }
            if (error == NO_ERROR) {
                /* 本次明确停用输出，已有AO/继电器告警不参与试跑使能；电源和编码器禁止仍最终生效。
                 * 不清全局故障。只在首次实际MOVE需要时使能，停稳后恢复原先禁用的ENN电平。 */
                const uint32_t primask = __get_PRIMASK(); __disable_irq();
                if (PowerMonitor_IsMotorInhibited() || Encoder_HasLatchedFault() ||
                    SafetyOutputAccess_CheckOrdinaryActivity(s_bench.activity) != SAFETY_OUTPUT_ACCESS_GRANTED) {
                    error = SYSTEM_CALL_CONDITION_ERROR;
                } else if (HAL_GPIO_ReadPin(DRV_ENN_GPIO_Port, DRV_ENN_Pin) == GPIO_PIN_SET) {
                    s_flow.enabled_for_test = 1U;
                    HAL_GPIO_WritePin(DRV_ENN_GPIO_Port, DRV_ENN_Pin, GPIO_PIN_RESET);
                }
                __set_PRIMASK(primask);
            }
            if (HasEffectiveCommandSwitchRequest()) { return SENSOR_SAFE_BUSY; }
            if (error == NO_ERROR) { error = MotorCtrl_SubmitRawVelocity(
                action->direction == config->binding.motion.raw_positive_direction ? (int32_t)magnitude : -(int32_t)magnitude); }
        } else if (action->type == SAFETY_RUNTIME_ACTION_MOTION_STOP) {
            s_flow.stop_trace = (BenchStopTrace){.id = action->action_id,
                .deadline_ms = s_flow.runtime.pending_deadline_ms, .initial_velocity = motion->raw_velocity};
            error = MotorCtrl_RequestStopNoWait();
            s_flow.stop_trace.submit_result = error;
        } else if (action->type == SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) {
            if (s_flow.cancel_requested == 0U) {
                s_flow.observed_result = *action; s_flow.result_valid = 1U; s_flow.result_observed = 1U;
                printf("ILFLOW 观察结果 位置0.1mm=%ld 频率mHz=%lu 样本=%lu AO/DO=OMITTED\r\n",
                    (long)action->position_01mm, (unsigned long)action->frequency_hz_x1000,
                    (unsigned long)action->sample_counter);
            }
        } else if (action->type == SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE) {
            s_flow.result_valid = 0U;
        } else if (action->type == SAFETY_RUNTIME_ACTION_SENSOR_STOP) {
            result = v632 == NULL ? Bench_Stop(profile, config->binding.sensor.control_timeout_ms, now_ms, 0U) :
                Bench_StopV632(profile, v632->binding.address, v632->session, now_ms);
            if (v632 != NULL && result == SENSOR_SAFE_OK) {
                (void)SensorSafeMonitor_Invalidate(&v632->monitor, SENSOR_SAFE_SNAPSHOT_INVALID);
            }
        } else if (action->type == SAFETY_RUNTIME_ACTION_RESTORE_READY) {
            if (s_bench.uart_reserved != 0U || SensorSafeUart6_IsActive() != 0U || s_flow.result_valid != 0U ||
                motion->raw_velocity != 0 || motion->vzero != 1U) { return SENSOR_SAFE_STATE_ERROR; }
        } else { return SENSOR_SAFE_STATE_ERROR; }
        if (error != NO_ERROR) { s_flow.error = error; return SENSOR_SAFE_STATE_ERROR; }
        if (result != SENSOR_SAFE_OK) { return result; }
        if (App_CaptureInterfaceMonotonicClock(NULL, now_ms) != 1U) { return SENSOR_SAFE_STATE_ERROR; }
        s_flow.applied_ms = *now_ms; s_flow.applied = 1U;
        if (action->type == SAFETY_RUNTIME_ACTION_MOTION_STOP) { s_flow.stop_trace.applied_ms = s_flow.applied_ms; }
        return SENSOR_SAFE_BUSY;
    }
    if (action->type == SAFETY_RUNTIME_ACTION_MOTION_MOVE || action->type == SAFETY_RUNTIME_ACTION_MOTION_STOP) {
        if (motion->read_started_at_ms <= s_flow.applied_ms) { return SENSOR_SAFE_BUSY; }
        if (action->type == SAFETY_RUNTIME_ACTION_MOTION_STOP) {
            s_flow.stop_trace.last_motion = *motion;
            if (motion->raw_velocity != 0 || motion->vzero != 1U) {
                if (s_flow.zero_seen != 0U) { ++s_flow.stop_trace.zero_lost_count; }
                s_flow.zero_seen = 0U; return SENSOR_SAFE_BUSY;
            }
            if (s_flow.zero_seen == 0U) {
                if (s_flow.stop_trace.first_zero_ms == 0U) { s_flow.stop_trace.first_zero_ms = motion->read_completed_at_ms; }
                s_flow.zero_seen = 1U; s_flow.zero_since_ms = motion->read_completed_at_ms; return SENSOR_SAFE_BUSY;
            }
            if (motion->read_completed_at_ms - s_flow.zero_since_ms < config->binding.motion.stop_confirm_interval_ms) {
                return SENSOR_SAFE_BUSY;
            }
            if (s_flow.stop_trace.confirmed_ms == 0U) { s_flow.stop_trace.confirmed_ms = motion->read_completed_at_ms; }
        } else {
            if (motion->raw_velocity == 0 || motion->vzero != 0U ||
                ((motion->raw_velocity > 0) != (action->direction == config->binding.motion.raw_positive_direction))) {
                return SENSOR_SAFE_BUSY;
            }
            magnitude = motion->raw_velocity > 0 ? (uint32_t)motion->raw_velocity : (uint32_t)(-(int64_t)motion->raw_velocity);
            error = MotorCtrl_ProjectInterfaceVelocity(0U, magnitude, s_flow.command_length_01mm, &ignored, &speed);
            if (error != NO_ERROR) { s_flow.error = error; return SENSOR_SAFE_STATE_ERROR; }
            if (speed != action->speed_x100) { return SENSOR_SAFE_BUSY; }
        }
        event->confirmed_motion_direction = action->type == SAFETY_RUNTIME_ACTION_MOTION_STOP ?
            SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED : action->direction;
        event->confirmed_motion_speed_x100 = speed;
        event->motion_action_applied_at_ms = s_flow.applied_ms;
        event->motion_fact_captured_at_ms = motion->read_completed_at_ms;
        event->motion_action_applied_valid = 1U; event->motion_fact_valid = 1U;
    }
    event->type = action->type == SAFETY_RUNTIME_ACTION_RESTORE_READY ?
        SAFETY_RUNTIME_EVENT_RESTORE_COMMITTED : SAFETY_RUNTIME_EVENT_ACTION_COMPLETED;
    event->action_id = action->action_id; event->action_type = action->type;
    event->port_status = SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
    return SENSOR_SAFE_OK;
}

/* 保留首次连续有效的运动确认时刻；在途旧样本仍在动作待决时按序观察。 */
static bool Bench_FlowOrderMotionCompletion(SafetyRuntimeEvent *event,
    uint64_t sample_origin_ms, uint64_t *motion_confirmed_at_ms)
{
    if (*motion_confirmed_at_ms == 0U) {
        *motion_confirmed_at_ms = event->motion_fact_captured_at_ms;
    }
    if (sample_origin_ms <= *motion_confirmed_at_ms) {
        *event = (SafetyRuntimeEvent){0};
        return false;
    }
    event->motion_fact_captured_at_ms = *motion_confirmed_at_ms;
    *motion_confirmed_at_ms = 0U;
    return true;
}

/* 异常退出先提交真实停止，再以两次实际零速核停稳；失败保留试跑清理阻塞，不发布IDLE。 */
static uint32_t Bench_FlowStopMotor(const AppInterfaceBoardCoordinatorConfig *config, uint64_t *now_ms,
    bool real_dm4)
{
    MotorCtrlMotionObservation motion;
    uint64_t zero_since = 0U;
    uint8_t zero_seen = 0U;
    uint32_t error = MotorCtrl_RequestStopNoWait();
    if (error != NO_ERROR) { return error; }
    if (App_CaptureInterfaceMonotonicClock(NULL, now_ms) != 1U) { return SYSTEM_CALL_CONDITION_ERROR; }
    const uint64_t deadline = *now_ms + config->binding.runtime_limits.action_timeout_ms;
    do {
        error = MotorCtrl_ReadMotionObservation(App_CaptureInterfaceMonotonicClock, NULL, &motion);
        if (error != NO_ERROR) { return error; }
        *now_ms = motion.read_completed_at_ms;
        if (motion.raw_velocity == 0 && motion.vzero == 1U) {
            if (zero_seen != 0U && *now_ms - zero_since >= config->binding.motion.stop_confirm_interval_ms) { return NO_ERROR; }
            if (zero_seen == 0U) { zero_since = *now_ms; zero_seen = 1U; }
        } else { zero_seen = 0U; }
        /* 停稳期间只排空真实DM4的原始字节，避免故障快报触发旧组帧器并阻塞STOP。 */
        if (SensorSafeUart6_IsActive() != 0U) {
            if (real_dm4) {
                uint8_t byte;
                uint64_t captured_at_ms;
                for (size_t count = 0U; count < BENCH_V632_PAD_WIRE_LEN; ++count) {
                    if (SensorSafeUart6_TakeHelloProbeByte(&byte, &captured_at_ms) != SENSOR_SAFE_OK) { break; }
                }
            } else {
                (void)Bench_Pump(now_ms);
            }
        }
        HAL_Delay(1U);
    } while (*now_ms < deadline);
    return MOTOR_STOP_WAIT_TIMEOUT;
}

/* 真串口、编码器和电机只接原运行核；一次取得结果后按原取消链退出，STOP也可提前取消。 */
static SensorSafeResult Bench_RunFlow(const AppInterfaceBoardCoordinatorConfig *config,
    const SensorSafeProfileContract *profile, BenchV632Flow *v632, uint64_t *now_ms)
{
    SafetyRuntimeEvent event = {0};
    MotorCtrlMotionObservation motion = {0};
    SensorSafeDm4Payload payload;
    SensorSafeSnapshot metadata;
    SafetyConfigSnapshot current;
    SensorSafeResult result = SENSOR_SAFE_OK;
    SafetyRuntimeResult runtime_result;
    int32_t position = 0;
    uint32_t primask;
    uint64_t motion_confirmed_at_ms = 0U;
    SensorSafeMonitorContext *monitor = v632 == NULL ? &s_bench.service.monitor : &v632->monitor;
    if (s_flow.cleanup_failed != 0U) { return SENSOR_SAFE_STATE_ERROR; }
    (void)memset(&s_flow, 0, sizeof(s_flow));
    if (SafetyConfigSnapshot_Capture(&s_flow.parameters) != SAFETY_CONFIG_SNAPSHOT_RESULT_OK ||
        s_flow.parameters.position_max_01mm > INT32_MAX || SafetyRuntime_Init(&s_flow.runtime) != SAFETY_RUNTIME_RESULT_OK ||
        !SafetyConfigSnapshot_ProjectFixedFrequency(&s_flow.parameters, &event.start_config.fixed_frequency)) {
        return SENSOR_SAFE_DATA_INVALID;
    }
    primask = __get_PRIMASK(); __disable_irq();
    s_flow.coordinate.engineering_origin = DeviceParams_GetCableCoordinateHeight01mm();
    s_flow.coordinate.scale_numerator = g_deviceParams.encoder_wheel_circumference_mm;
    __set_PRIMASK(primask);
    s_flow.coordinate.scale_denominator = UINT32_C(4096) * UINT32_C(100);
    s_flow.coordinate.polarity = SAFETY_POSITION_COORDINATE_POLARITY_SAME;
    s_flow.coordinate.rounding_rule = SAFETY_POSITION_COORDINATE_ROUND_NEAREST_TIES_AWAY;
    event.start_config.action_timeout_ms = config->binding.runtime_limits.action_timeout_ms;
    event.start_config.sample_timeout_ms = config->binding.runtime_limits.sample_timeout_ms;
    event.start_config.result_timeout_ms = config->binding.runtime_limits.result_timeout_ms;
    event.start_config.maximum_sample_age_ms = config->binding.runtime_limits.maximum_sample_age_ms;
    event.start_config.maximum_sample_counter_delta = config->binding.runtime_limits.maximum_sample_counter_delta;
    event.start_config.minimum_position_01mm = (int32_t)s_flow.parameters.position_min_01mm;
    event.start_config.maximum_position_01mm = (int32_t)s_flow.parameters.position_max_01mm;
    s_flow.error = Bench_FlowObserve(config, now_ms, &motion, &position, 0U);
    if (s_flow.error != NO_ERROR || motion.raw_velocity != 0 || motion.vzero != 1U) { return SENSOR_SAFE_STATE_ERROR; }
    if (position < event.start_config.minimum_position_01mm || position > event.start_config.maximum_position_01mm) {
        printf("ILFLOW 拒绝：起点0.1mm=%ld 超出测量范围=%ld..%ld\r\n", (long)position,
            (long)event.start_config.minimum_position_01mm, (long)event.start_config.maximum_position_01mm);
        return SENSOR_SAFE_STATE_ERROR;
    }
    s_flow.initial_position_01mm = position; s_flow.started_ms = *now_ms;
    printf("ILFLOW 流程试跑 起点0.1mm=%ld 目标mHz=%lu 行程停止阈值=100mm 真实UART6/编码器/电机 AO/DO=OMITTED 恢复记录=RAM\r\n",
        (long)position, (unsigned long)s_flow.parameters.target_frequency_hz_x1000);
    event.type = SAFETY_RUNTIME_EVENT_START_ACCEPTED; event.now_ms = *now_ms;
    runtime_result = Bench_FlowTick(&event, now_ms);
    while (runtime_result == SAFETY_RUNTIME_RESULT_OK && s_flow.runtime.state != SAFETY_RUNTIME_STATE_IDLE) {
        bool sample_ready = false;
        (void)memset(&event, 0, sizeof(event));
        if (App_CaptureInterfaceMonotonicClock(NULL, now_ms) != 1U) { result = SENSOR_SAFE_STATE_ERROR; break; }
        if (SensorSafeUart6_IsActive() != 0U &&
            (v632 == NULL || !HasEffectiveCommandSwitchRequest())) {
            result = v632 == NULL ? Bench_Pump(now_ms) : Bench_PollV632Flow(v632, now_ms);
        }
        if (result != SENSOR_SAFE_OK) { break; }
        if (*now_ms - s_flow.last_observation_ms >= config->binding.motion.stop_confirm_interval_ms) {
            s_flow.error = Bench_FlowObserve(config, now_ms, &motion, &position, 1U);
            if (s_flow.error != NO_ERROR) { result = SENSOR_SAFE_STATE_ERROR; break; }
            s_flow.last_observation_ms = *now_ms;
        }
        if (HasEffectiveCommandSwitchRequest() || s_flow.runtime.state == SAFETY_RUNTIME_STATE_TRACKING) {
            if (s_flow.cancel_requested == 0U) {
                s_flow.cancel_requested = 1U; s_flow.result_valid = 0U; event.type = SAFETY_RUNTIME_EVENT_CANCEL;
            }
        }
        if (event.type == SAFETY_RUNTIME_EVENT_NONE && s_flow.pending.type != SAFETY_RUNTIME_ACTION_NONE) {
            result = Bench_FlowAction(config, profile, v632, now_ms, &motion, position, &event);
            if (result != SENSOR_SAFE_OK && result != SENSOR_SAFE_BUSY) { break; }
            result = SENSOR_SAFE_OK;
        }
        /* 只协调回到搜索控制的运动，取消及退出的停稳回执照常处理。 */
        const bool wait_for_sample = event.type == SAFETY_RUNTIME_EVENT_ACTION_COMPLETED &&
            s_flow.cancel_requested == 0U &&
            (event.action_type == SAFETY_RUNTIME_ACTION_MOTION_MOVE ||
             (event.action_type == SAFETY_RUNTIME_ACTION_MOTION_STOP &&
              (s_flow.runtime.stop_purpose == SAFETY_RUNTIME_STOP_PURPOSE_CONTROL_REVERSAL ||
               s_flow.runtime.stop_purpose == SAFETY_RUNTIME_STOP_PURPOSE_CONTROL_STABILITY)));
        /* 原核在MOVE/STOP待决时也观察新样本，保留逐帧计数和截止。 */
        if ((event.type == SAFETY_RUNTIME_EVENT_NONE || wait_for_sample) && monitor->valid == 1U &&
            (s_flow.pending.type == SAFETY_RUNTIME_ACTION_NONE || s_flow.pending.type == SAFETY_RUNTIME_ACTION_MOTION_MOVE ||
             s_flow.pending.type == SAFETY_RUNTIME_ACTION_MOTION_STOP) &&
            s_flow.runtime.state != SAFETY_RUNTIME_STATE_EXITING) {
            if (v632 == NULL) {
                result = SensorSafeService_ReadDm4Snapshot(&s_bench.service, *now_ms, &payload, &metadata);
            } else {
                result = SensorSafeMonitor_Read(monitor, *now_ms, &metadata);
                if (result == SENSOR_SAFE_OK) {
                    result = SensorSafeProfileDm4_DecodePayload(metadata.profile_payload,
                        metadata.profile_payload_len, &payload);
                }
            }
            if (result != SENSOR_SAFE_OK) { break; }
            if (payload.signal_quality < config->binding.input.quality_contract.minimum_signal_quality ||
                SafetyConfigSnapshot_Capture(&current) != SAFETY_CONFIG_SNAPSHOT_RESULT_OK ||
                current.config_crc32c != s_flow.parameters.config_crc32c ||
                current.source_param_generation != s_flow.parameters.source_param_generation) {
                result = SENSOR_SAFE_DATA_INVALID; break;
            }
            sample_ready = (metadata.rx_sof_time_ms != s_flow.last_sensor_origin_ms);
        }
        if (wait_for_sample) {
            const uint64_t origin_ms = sample_ready && *now_ms >= metadata.effective_age_ms ?
                *now_ms - metadata.effective_age_ms : 0U;
            if (Bench_FlowOrderMotionCompletion(&event, origin_ms, &motion_confirmed_at_ms)) {
                /* 在同一轮先交真实运动回执，再交已读的新样本，避免被下一帧覆盖。 */
                event.now_ms = *now_ms;
                runtime_result = Bench_FlowTick(&event, now_ms);
                if (runtime_result != SAFETY_RUNTIME_RESULT_OK) { break; }
                if (HasEffectiveCommandSwitchRequest()) { continue; }
                (void)memset(&event, 0, sizeof(event));
            }
        } else {
            motion_confirmed_at_ms = 0U;
        }
        if (sample_ready && event.type == SAFETY_RUNTIME_EVENT_NONE) {
            s_flow.last_sensor_origin_ms = metadata.rx_sof_time_ms;
            event.type = SAFETY_RUNTIME_EVENT_SAMPLE_READY;
            event.sample.frequency_hz_x1000 = payload.level_frequency_hz_x1000;
            event.sample.sample_counter = metadata.sample_counter;
            event.sample.data_age_ms = metadata.effective_age_ms;
            event.sample.position_01mm = position; event.sample.quality_ok = 1U;
        }
        event.now_ms = *now_ms;
        runtime_result = Bench_FlowTick(&event, now_ms);
        if (runtime_result == SAFETY_RUNTIME_RESULT_INVALID_ARGUMENT) { result = SENSOR_SAFE_STATE_ERROR; break; }
        HAL_Delay(1U);
    }
    if (result != SENSOR_SAFE_OK || runtime_result != SAFETY_RUNTIME_RESULT_OK) {
        if (v632 != NULL) {
            (void)SensorSafeMonitor_Invalidate(monitor, result);
        }
        if (s_flow.runtime.state != SAFETY_RUNTIME_STATE_FAULT_LOCKED) {
            (void)memset(&event, 0, sizeof(event)); event.type = SAFETY_RUNTIME_EVENT_EXTERNAL_FAULT;
            event.now_ms = *now_ms; event.external_fault_code = s_flow.error != NO_ERROR ? s_flow.error : (uint32_t)result;
            (void)Bench_FlowTick(&event, now_ms);
        }
        s_flow.result_valid = 0U;
        const uint32_t stop_error = Bench_FlowStopMotor(config, now_ms, v632 != NULL);
        if (stop_error == NO_ERROR) { s_flow.stop_trace.cleanup_settled_ms = *now_ms; }
        if (stop_error != NO_ERROR) { s_flow.cleanup_failed = 1U; FaultManager_SetErrorState(stop_error, GetShortFilename(__FILE__), __LINE__, __func__); }
        printf("ILFLOW 故障 reason=%u 协议=%u 电机=0x%08lX 真实停机=0x%08lX\r\n",
            (unsigned int)s_flow.runtime.fault_reason, (unsigned int)result, (unsigned long)s_flow.error, (unsigned long)stop_error);
        return result != SENSOR_SAFE_OK ? result : SENSOR_SAFE_STATE_ERROR;
    }
    printf("ILFLOW 正常退出 当前结果有效=0 曾取得结果=%u 历史位置0.1mm=%ld 总耗时=%llu ms 输出仍暂停\r\n",
        (unsigned int)s_flow.result_observed, (long)s_flow.observed_result.position_01mm,
        (unsigned long long)(*now_ms - s_flow.started_ms));
    return SENSOR_SAFE_OK;
}

/* 探测值只供调试记录，不安装端点、不发布测量结果或生产资格。 */
static uint64_t Bench_ProbeReadLe(const uint8_t *bytes, size_t length)
{
    uint64_t value = 0U;
    size_t index;
    for (index = 0U; index < length; ++index) { value |= (uint64_t)bytes[index] << (8U * index); }
    return value;
}

/* 原样打印请求及候选应答，CRC/身份失败仍保留真实字节，ISR不打印。 */
static void Bench_ProbePrint(const char *direction, const uint8_t *frame, size_t length)
{
    size_t index;
    printf("SSBHELLO %s 长度=%u HEX=", direction, (unsigned int)length);
    for (index = 0U; index < length; ++index) { printf("%02X%s", (unsigned int)frame[index], index + 1U == length ? "" : " "); }
    printf("\r\n");
}

typedef enum {
    BENCH_COMMUNICATION = 0,
    BENCH_MOTION_FLOW,
    BENCH_HELLO_ONLY,
    BENCH_V632_COMMUNICATION,
    BENCH_V632_PADDED_COMMUNICATION,
    BENCH_V632_MOTION_FLOW
} BenchMode;

/* 小端写入SSP1参数位型与设备身份；目标宽度由对应固定字段给出。 */
static void Bench_ProbeWriteLe(uint8_t *bytes, size_t length, uint64_t value)
{
    size_t index;
    for (index = 0U; index < length; ++index) { bytes[index] = (uint8_t)(value >> (8U * index)); }
}

/* 借现有普通V4读回，不写参数；DM4稍后用自己的已提交快照独立比较。 */
static SensorSafeResult Bench_ReadV632Binding(BenchV632Binding *binding)
{
    static const uint8_t parameters[] = {68U, 71U, 124U, 125U, 130U, 153U, 154U,
        155U, 156U, 157U, 158U, 159U, 160U};
    static const uint8_t parameter_types[] = {5U, 6U, 6U, 6U, 6U, 5U, 5U,
        6U, 6U, 6U, 6U, 6U, 6U};
    uint8_t ssp1[28U + 12U * sizeof(parameters)] = {
        'S', 'S', 'P', '1', 1U, SENSOR_SAFE_DM4_SENSOR_TYPE, SENSOR_SAFE_DM4_PROFILE_ID,
        SENSOR_SAFE_DM4_PROFILE_VERSION, SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER, 0U, 1U, 0U,
        sizeof(parameters)
    };
    SensorSafeProfileContract profile;
    uint32_t version = 0U, address = 0U, sensor_number = 0U, status = 0U, raw = 0U;
    uint32_t result;
    size_t i;
    if (MULTIPARAM_V4_ReadParamRaw(0U, &version) != NO_ERROR ||
        MULTIPARAM_V4_ReadParamRaw(66U, &address) != NO_ERROR ||
        MULTIPARAM_V4_ReadParamRaw(67U, &sensor_number) != NO_ERROR ||
        MULTIPARAM_V4_ReadParamRaw(2U, &status) != NO_ERROR) {
        printf("SSB632 V4 版本/地址/编号/状态读取失败\r\n");
        return SENSOR_SAFE_STATE_ERROR;
    }
    if (version != UINT32_C(0x40CA3D71) || address <= SENSOR_SAFE_CPU2_ADDRESS ||
        address >= 0xFFU || sensor_number == 0U || sensor_number == UINT32_MAX) {
        printf("SSB632 V4版本=%08lX 地址=%lu 编号=%lu，绑定不匹配\r\n",
            (unsigned long)version, (unsigned long)address, (unsigned long)sensor_number);
        return SENSOR_SAFE_IDENTITY_CONFLICT;
    }
    binding->address = (uint8_t)address;
    binding->device_id = UINT64_C(0x444D340100000000) | sensor_number;
    /* V6.32原SSC1规则集2契约，配置CRC为功能2的28字节输入实算值。 */
    binding->start.payload_version = SENSOR_SAFE_PAYLOAD_VERSION;
    binding->start.profile_id = SENSOR_SAFE_DM4_PROFILE_ID;
    binding->start.profile_version = SENSOR_SAFE_DM4_PROFILE_VERSION;
    binding->start.safety_function_id = SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER;
    if (SensorSafeProfileDm4_BuildV632Contract(SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER, &profile) != SENSOR_SAFE_OK) {
        return SENSOR_SAFE_BAD_PROFILE_CONFIG;
    }
    binding->start.profile_config_crc32 = profile.profile_config_crc32;
    Bench_ProbeWriteLe(&ssp1[16], 4U, profile.profile_contract_crc32);
    Bench_ProbeWriteLe(&ssp1[20], 8U, binding->device_id);
    for (i = 0U; i < sizeof(parameters); ++i) {
        uint8_t *record = &ssp1[28U + 12U * i];
        if (HasEffectiveCommandSwitchRequest()) { return SENSOR_SAFE_BUSY; }
        result = MULTIPARAM_V4_ReadParamRaw(parameters[i], &raw);
        if (result != NO_ERROR) {
            printf("SSB632 R%u 读取失败=0x%08lX\r\n", (unsigned int)parameters[i], (unsigned long)result);
            return SENSOR_SAFE_BAD_SAFETY_PARAM;
        }
        if (parameter_types[i] == 6U) {
            if ((raw & UINT32_C(0x7F800000)) == UINT32_C(0x7F800000)) { return SENSOR_SAFE_BAD_SAFETY_PARAM; }
            if (raw == UINT32_C(0x80000000)) { raw = 0U; }
        } else if ((parameters[i] == 68U && (raw == 0U || raw > 60U)) ||
                   (parameters[i] == 153U && raw > 1U) || (parameters[i] == 154U && raw > 4095U)) {
            return SENSOR_SAFE_BAD_SAFETY_PARAM;
        }
        record[0] = parameters[i];
        record[4] = parameter_types[i];
        record[5] = 1U;
        Bench_ProbeWriteLe(&record[8], 4U, raw);
    }
    binding->start.safety_param_crc32 = SensorSafeCrc32c_Calculate(ssp1, sizeof(ssp1));
    printf("SSB632 绑定 地址=%u R02=0x%08lX 功能=2 参数=13 配置CRC=0x%08lX 参数CRC=0x%08lX\r\n",
        (unsigned int)binding->address, (unsigned long)status,
        (unsigned long)binding->start.profile_config_crc32, (unsigned long)binding->start.safety_param_crc32);
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：复用台架已有的 V6.32 只读配对准备。
 * 调用场景：独立 Debug 板级装配尚未接管 UART6 时。
 * 关键约束：普通读回只生成候选配置，安全应答和真实活动票仍由原协调流程核验。
 */
SensorSafeResult AppSensorSafeBench_ReadV632Endpoint(
    SensorSafeEndpointConfig *endpoint, SensorSafeProfileContract *profile)
{
    BenchV632Binding binding = {0};
    SensorSafeResult result;

    if ((endpoint == NULL) || (profile == NULL)) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    result = Bench_ReadV632Binding(&binding);
    if (result != SENSOR_SAFE_OK) { return result; }
    result = SensorSafeProfileDm4_BuildV632Contract(SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER, profile);
    if (result != SENSOR_SAFE_OK) { return result; }
    *endpoint = (SensorSafeEndpointConfig){
        .address = binding.address,
        .sensor_type = profile->key.sensor_type,
        .device_id = binding.device_id,
        .profile_key = profile->key,
        .profile_config_crc32 = binding.start.profile_config_crc32,
        .safety_param_crc32 = binding.start.safety_param_crc32,
        .wire_format_version = SENSOR_SAFE_SSC1_WIRE_VERSION
    };
    return SENSOR_SAFE_OK;
}

/* 独立Debug的0x03控制诊断沿用原请求编码、CRC与真实UART。 */
static SensorSafeResult Bench_ProbeControl(uint8_t address, SensorSafeCommand command,
    uint64_t session, uint32_t nonce, uint32_t budget_ms, uint64_t *now_ms,
    SensorSafeUart6Event *response, const SensorSafeStartPayload *start)
{
    static uint16_t next_transaction;
    SensorSafeControlFields fields = {0};
    SensorSafeHelloRequest hello = {SENSOR_SAFE_PAYLOAD_VERSION, SENSOR_SAFE_DM4_SENSOR_TYPE, nonce};
    uint8_t payload[SENSOR_SAFE_START_PAYLOAD_LEN];
    uint8_t frame[SENSOR_SAFE_CTRL_MAX_FRAME_LEN];
    size_t length = 0U;
    uint64_t started_ms, deadline;
    SensorSafeResult result;
    if (next_transaction >= UINT16_MAX - 1U ||
        (command == SENSOR_SAFE_CMD_START_STREAM && next_transaction >= UINT16_MAX - 2U)) {
        return SENSOR_SAFE_SEQUENCE_EXHAUSTED;
    }
    if (App_CaptureInterfaceMonotonicClock(NULL, now_ms) != 1U) { return SENSOR_SAFE_STATE_ERROR; }
    if (*now_ms >= UINT64_MAX - budget_ms) { return SENSOR_SAFE_DEADLINE_EXPIRED; }
    started_ms = *now_ms;
    deadline = started_ms + budget_ms;
    fields.frame_type = SENSOR_SAFE_CTRL_REQ_FRAME_TYPE;
    fields.src_id = SENSOR_SAFE_CPU2_ADDRESS;
    fields.dst_id = address;
    fields.command = (uint8_t)command;
    fields.transaction_seq = ++next_transaction;
    fields.session_id = session;
    if (command == SENSOR_SAFE_CMD_HELLO) {
        result = SensorSafeFrame_EncodeHelloRequestPayload(&hello, payload);
        if (result != SENSOR_SAFE_OK) { return result; }
        fields.payload = payload;
        fields.payload_len = SENSOR_SAFE_HELLO_REQ_PAYLOAD_LEN;
    } else if (command == SENSOR_SAFE_CMD_START_STREAM) {
        result = SensorSafeFrame_EncodeStartPayload(start, payload);
        if (result != SENSOR_SAFE_OK) { return result; }
        fields.payload = payload;
        fields.payload_len = SENSOR_SAFE_START_PAYLOAD_LEN;
    }
    result = SensorSafeFrame_EncodeSsc1Control(&fields, frame, sizeof(frame), &length);
    if (result != SENSOR_SAFE_OK) { return result; }
    Bench_ProbePrint("TX", frame, length);
    result = SensorSafeUart6_SendHelloProbeControl(frame, length);
    if (result != SENSOR_SAFE_OK) { return result; }
    while (App_CaptureInterfaceMonotonicClock(NULL, now_ms) == 1U && *now_ms < deadline) {
        result = SensorSafeUart6_TakeEvent(response);
        if (result != SENSOR_SAFE_OK && result != SENSOR_SAFE_TIMEOUT) { return result; }
        if (response->kind == SENSOR_SAFE_UART6_EVENT_ERROR) { return response->result; }
        if (response->kind == SENSOR_SAFE_UART6_EVENT_FRAME) {
            const uint8_t *received = response->frame;
            const size_t count = response->frame_len;
            SensorSafeControlFrame decoded;
            /* STOP在途时允许丢弃同会话的完整快报，截止仍从本次STOP登记算起。 */
            if (command == SENSOR_SAFE_CMD_STOP_STREAM && received[2] == SENSOR_SAFE_RUNTIME_REPORT_FRAME_TYPE) {
                SensorSafeRuntimeReport report;
                result = SensorSafeFrame_DecodeSsc1Runtime(received, count, &report);
                if (result != SENSOR_SAFE_OK) { return result; }
                if (report.fields.src_id != address || report.fields.dst_id != SENSOR_SAFE_CPU2_ADDRESS ||
                    report.fields.session_id != session) { return SENSOR_SAFE_WRONG_SOURCE; }
                continue;
            }
            Bench_ProbePrint("RX", received, count);
            result = SensorSafeFrame_DecodeSsc1Control(received, count, &decoded);
            if (result != SENSOR_SAFE_OK) { return result; }
            if (decoded.fields.frame_type != SENSOR_SAFE_CTRL_RSP_FRAME_TYPE ||
                decoded.fields.src_id != address || decoded.fields.dst_id != SENSOR_SAFE_CPU2_ADDRESS) {
                return SENSOR_SAFE_WRONG_SOURCE;
            }
            if (decoded.fields.command != (uint8_t)command ||
                decoded.fields.transaction_seq != fields.transaction_seq) { return SENSOR_SAFE_BAD_TRANSACTION_SEQ; }
            if (decoded.fields.result_code != 0U) {
                printf("SSBHELLO 远端结果=%u 命令=%u\r\n",
                    (unsigned int)decoded.fields.result_code, (unsigned int)command);
                return SENSOR_SAFE_BAD_RESULT_CODE;
            }
            if (command == SENSOR_SAFE_CMD_HELLO) {
                const uint64_t actual_session = decoded.fields.session_id;
                if (decoded.fields.payload[1] != SENSOR_SAFE_DM4_SENSOR_TYPE) { return SENSOR_SAFE_BAD_PROFILE; }
                if ((uint32_t)(actual_session >> 32U) != nonce || (uint32_t)actual_session == 0U) {
                    return SENSOR_SAFE_BAD_SESSION;
                }
            } else {
                if (decoded.fields.session_id != session) { return SENSOR_SAFE_BAD_SESSION; }
                if (command == SENSOR_SAFE_CMD_START_STREAM &&
                    memcmp(decoded.fields.payload, payload, sizeof(payload)) != 0) {
                    return SENSOR_SAFE_BAD_PROFILE_CONFIG;
                }
            }
            if (App_CaptureInterfaceMonotonicClock(NULL, now_ms) != 1U) { return SENSOR_SAFE_STATE_ERROR; }
            if (*now_ms >= deadline) { break; }
            if (command == SENSOR_SAFE_CMD_STOP_STREAM) {
                if (response->rx_sof_time_ms < started_ms) { return SENSOR_SAFE_BAD_TRANSACTION_SEQ; }
                printf("SSBHELLO STOP应答校验通过 期限=%lu ms 收齐=%llu ms 校验完毕=%llu ms\r\n",
                    (unsigned long)budget_ms,
                    (unsigned long long)(response->rx_complete_time_ms - started_ms),
                    (unsigned long long)(*now_ms - started_ms));
            }
            printf("SSBHELLO 应答校验通过 地址=%u 命令=%u SOF=%llu 完成=%llu\r\n",
                (unsigned int)address, (unsigned int)command,
                (unsigned long long)response->rx_sof_time_ms,
                (unsigned long long)response->rx_complete_time_ms);
            return SENSOR_SAFE_OK;
        }
        if (command == SENSOR_SAFE_CMD_HELLO && HasEffectiveCommandSwitchRequest()) { return SENSOR_SAFE_BUSY; }
        HAL_Delay(1U);
    }
    if (command == SENSOR_SAFE_CMD_STOP_STREAM) {
        printf("SSBHELLO STOP超时 期限=%lu ms\r\n", (unsigned long)budget_ms);
    }
    return SENSOR_SAFE_TIMEOUT;
}

/* STOP并确认真实静默后才归还UART，快报再次出现必须保留清理义务。 */
static SensorSafeResult Bench_ProbeSilence(const SensorSafeProfileContract *profile, uint64_t *now_ms)
{
    const uint64_t deadline = *now_ms + profile->timing.silence_confirm_ms + 200U;
    while (App_CaptureInterfaceMonotonicClock(NULL, now_ms) == 1U && *now_ms < deadline) {
        SensorSafeUart6Event response;
        SensorSafeResult result = SensorSafeUart6_TakeEvent(&response);
        if (result != SENSOR_SAFE_OK && result != SENSOR_SAFE_TIMEOUT) { return result; }
        if (response.kind == SENSOR_SAFE_UART6_EVENT_ERROR) { return response.result; }
        if (response.kind == SENSOR_SAFE_UART6_EVENT_FRAME) {
            Bench_ProbePrint("RX", response.frame, response.frame_len);
            return SENSOR_SAFE_STATE_ERROR;
        }
        result = SensorSafeUart6_DeactivateHelloProbe(deadline);
        if (result != SENSOR_SAFE_BUSY) { return result; }
        HAL_Delay(1U);
    }
    return SENSOR_SAFE_TIMEOUT;
}

/* 仅检查已有台架地址2及协议示例地址16；每次HELLO均用原FRAM算法取得新会话序号。 */
static void Bench_RunHelloProbe(const SensorSafeProfileContract *profile, uint64_t *now_ms)
{
    const uint8_t addresses[2] = {2U, 16U};
    SensorSafeUart6Event response = {0};
    SensorSafeResult result = SENSOR_SAFE_TIMEOUT, cleanup = SENSOR_SAFE_OK;
    uint32_t nonce = 0U;
    size_t index;
    for (index = 0U; index < 2U; ++index) {
        if (SensorSafeIdentity_NextHostNonce(&s_bench.identity, &nonce) != SENSOR_SAFE_IDENTITY_OK) {
            result = SENSOR_SAFE_STATE_ERROR; break;
        }
        printf("SSBHELLO 探测 地址=%u 报文=3 nonce=%lu 只握手、不发START\r\n",
            (unsigned int)addresses[index], (unsigned long)nonce);
        result = Bench_ProbeControl(addresses[index], SENSOR_SAFE_CMD_HELLO, 0U, nonce, 3000U, now_ms, &response, NULL);
        if (result == SENSOR_SAFE_OK) {
            const uint64_t session = Bench_ProbeReadLe(response.frame + 12U, 8U);
            const uint64_t device_id = Bench_ProbeReadLe(response.frame + 24U, 8U);
            printf("SSBHELLO 观察身份 地址=%u 类型=%u device_id=%016llX session=%016llX 未安装为信任配置\r\n",
                (unsigned int)addresses[index], (unsigned int)response.frame[21],
                (unsigned long long)device_id, (unsigned long long)session);
            cleanup = Bench_WaitControlIdle(*now_ms + 100U, now_ms);
            if (cleanup == SENSOR_SAFE_OK) {
                cleanup = Bench_ProbeControl(addresses[index], SENSOR_SAFE_CMD_STOP_STREAM,
                    session, 0U, BENCH_STOP_TIMEOUT_MS, now_ms, &response, NULL);
            }
            break;
        }
        printf("SSBHELLO 探测返回=%u\r\n", (unsigned int)result);
        if (result != SENSOR_SAFE_TIMEOUT) { break; }
    }
    if (cleanup == SENSOR_SAFE_OK) { cleanup = Bench_ProbeSilence(profile, now_ms); }
    if (cleanup == SENSOR_SAFE_OK) { s_bench.uart_reserved = 0U; }
    s_bench.identity_writes_allowed = 0U;
    printf("SSBHELLO 结束 通信=%u 清理=%u UART占用=%u START/运动/输出=0\r\n",
        (unsigned int)result, (unsigned int)cleanup, (unsigned int)SensorSafeUart6_IsActive());
}


/* 复用线协议的CRC算法，组帧后仍走完整快报解码。 */
static bool Bench_V632CrcMatches(const uint8_t *frame)
{
    return SensorSafeCrc32c_Calculate(frame + 2U, SENSOR_SAFE_DM4_FRAME_LEN - 2U - SENSOR_SAFE_CRC_LEN) ==
        (uint32_t)Bench_ProbeReadLe(frame + SENSOR_SAFE_DM4_FRAME_LEN - SENSOR_SAFE_CRC_LEN, SENSOR_SAFE_CRC_LEN);
}

/* 每段连续零只尝试一次；同一零区挪动去除位置得到的字节完全相同。 */
static bool Bench_RestoreV632Padding(const uint8_t *wire, uint8_t *frame)
{
    uint8_t candidate[SENSOR_SAFE_DM4_FRAME_LEN];
    size_t index = 4U;
    bool matched = false;
    while (index < BENCH_V632_PAD_WIRE_LEN) {
        const size_t zero_start = index;
        while (index < BENCH_V632_PAD_WIRE_LEN && wire[index] == 0U) { ++index; }
        if (index - zero_start >= SENSOR_SAFE_PROBE_PADDING_SIZE) {
            (void)memcpy(candidate, wire, zero_start);
            (void)memcpy(candidate + zero_start, wire + zero_start + SENSOR_SAFE_PROBE_PADDING_SIZE,
                SENSOR_SAFE_DM4_FRAME_LEN - zero_start);
            if (Bench_V632CrcMatches(candidate)) {
                if (matched) { return false; }
                (void)memcpy(frame, candidate, sizeof(candidate));
                matched = true;
            }
        }
        ++index;
    }
    return matched;
}

/* 一次最多消费一帧的字节。原始SOF和完成时间来自同一份UART队列。 */
static SensorSafeResult Bench_PollV632Frame(BenchV632Receiver *rx, SensorSafeUart6Event *event,
    size_t *wire_len, uint64_t now_ms, bool diagnostic)
{
    static const uint8_t header[] = {SENSOR_SAFE_SOF0, SENSOR_SAFE_SOF1,
        SENSOR_SAFE_RUNTIME_REPORT_FRAME_TYPE, SENSOR_SAFE_DM4_FRAME_LEN};
    const uint64_t receive_ms = diagnostic ? BENCH_V632_PAD_FRAME_MS :
        (BENCH_V632_PAD_WIRE_LEN * 10000U + 9599U) / 9600U;
    for (size_t count = 0U; count < sizeof(rx->wire); ++count) {
        uint8_t byte;
        uint64_t captured_at_ms;
        SensorSafeResult result = SensorSafeUart6_TakeHelloProbeByte(&byte, &captured_at_ms);
        if (result == SENSOR_SAFE_TIMEOUT) { captured_at_ms = now_ms; }
        else if (result != SENSOR_SAFE_OK) { return result; }
        if (rx->used != 0U && captured_at_ms >= rx->sof_ms &&
            captured_at_ms - rx->sof_ms > receive_ms) {
            if (diagnostic) {
                printf("SSB632PAD 丢弃未收齐快报 线上长度=%u\r\n", (unsigned int)rx->used);
            }
            rx->used = 0U;
            if (result == SENSOR_SAFE_TIMEOUT || !diagnostic) {
                return SENSOR_SAFE_BAD_LENGTH;
            }
        }
        if (result == SENSOR_SAFE_TIMEOUT) { return result; }
        if (rx->used < sizeof(header) && byte != header[rx->used]) {
            rx->used = 0U;
            if (!diagnostic) { return SENSOR_SAFE_BAD_LENGTH; }
        }
        if (rx->used == 0U) {
            if (byte != header[0]) { continue; }
            rx->sof_ms = captured_at_ms;
        }
        rx->wire[rx->used++] = byte;
        if (rx->used == SENSOR_SAFE_DM4_FRAME_LEN && Bench_V632CrcMatches(rx->wire)) {
            (void)memcpy(event->frame, rx->wire, SENSOR_SAFE_DM4_FRAME_LEN);
        } else if (rx->used != sizeof(rx->wire)) {
            continue;
        } else if (!Bench_RestoreV632Padding(rx->wire, event->frame)) {
            if (diagnostic) {
                printf("SSB632PAD 丢弃补零候选 线上长度=%u CRC32C未通过或还原不唯一\r\n",
                    (unsigned int)rx->used);
            }
            rx->used = 0U;
            return SENSOR_SAFE_BAD_CRC;
        }
        event->frame_len = SENSOR_SAFE_DM4_FRAME_LEN;
        event->rx_sof_time_ms = rx->sof_ms;
        event->rx_complete_time_ms = captured_at_ms;
        *wire_len = rx->used;
        rx->used = 0U;
        return SENSOR_SAFE_OK;
    }
    return SENSOR_SAFE_TIMEOUT;
}

/* 通信诊断仍允许丢弃坏候选后观察下一帧。 */
static SensorSafeResult Bench_TakeV632DiagnosticFrame(SensorSafeUart6Event *event,
    size_t *wire_len, uint64_t deadline, uint64_t *now_ms)
{
    BenchV632Receiver rx = {0};
    SensorSafeResult last_error = SENSOR_SAFE_TIMEOUT;
    while (App_CaptureInterfaceMonotonicClock(NULL, now_ms) == 1U) {
        if (*now_ms >= deadline) { return rx.used == 0U ? last_error : SENSOR_SAFE_BAD_LENGTH; }
        if (HasEffectiveCommandSwitchRequest()) { return SENSOR_SAFE_BUSY; }
        const SensorSafeResult result = Bench_PollV632Frame(&rx, event, wire_len, *now_ms, true);
        if (result == SENSOR_SAFE_BAD_LENGTH || result == SENSOR_SAFE_BAD_CRC) {
            last_error = result;
        } else if (result != SENSOR_SAFE_TIMEOUT) { return result; }
        HAL_Delay(1U);
    }
    return SENSOR_SAFE_STATE_ERROR;
}

/* 共用地址、会话、Profile、字段和质量校验，台架观测可在首帧无效后查看后续快报。 */
static SensorSafeResult Bench_ProbeV632Report(const SensorSafeProfileContract *profile,
    const BenchV632Binding *binding, uint64_t session, uint64_t start_ack_ms, uint64_t *now_ms,
    bool allow_padding)
{
    const uint64_t deadline = start_ack_ms +
        (allow_padding ? BENCH_V632_PAD_OBSERVE_MS : BENCH_V632_FIRST_COMPLETE_MS);
    SensorSafeResult last_error = SENSOR_SAFE_TIMEOUT;
    while (App_CaptureInterfaceMonotonicClock(NULL, now_ms) == 1U && *now_ms < deadline) {
        SensorSafeUart6Event event;
        SensorSafeRuntimeReport report;
        SensorSafeDm4Payload payload;
        const SensorSafeRuntimeReportFields *fields = &report.fields;
        SensorSafeResult result;
        size_t wire_len = SENSOR_SAFE_DM4_FRAME_LEN;
        if (HasEffectiveCommandSwitchRequest()) { return SENSOR_SAFE_BUSY; }
        if (allow_padding) {
            result = Bench_TakeV632DiagnosticFrame(&event, &wire_len, deadline, now_ms);
            if (result == SENSOR_SAFE_TIMEOUT) { return last_error; }
            if (result != SENSOR_SAFE_OK) { return result; }
        } else {
            result = SensorSafeUart6_TakeEvent(&event);
            if (result != SENSOR_SAFE_OK && result != SENSOR_SAFE_TIMEOUT) { return result; }
            if (event.kind == SENSOR_SAFE_UART6_EVENT_ERROR) { return event.result; }
            if (event.kind != SENSOR_SAFE_UART6_EVENT_FRAME) { HAL_Delay(1U); continue; }
        }
        result = SensorSafeFrame_DecodeSsc1Runtime(event.frame, event.frame_len, &report);
        if (result != SENSOR_SAFE_OK) { return result; }
        if (event.frame_len != SENSOR_SAFE_DM4_FRAME_LEN) { return SENSOR_SAFE_BAD_LENGTH; }
        if (fields->src_id != binding->address || fields->dst_id != SENSOR_SAFE_CPU2_ADDRESS) {
            return SENSOR_SAFE_WRONG_SOURCE;
        }
        if (fields->session_id != session) { return SENSOR_SAFE_BAD_SESSION; }
        if (fields->profile_key.sensor_type != SENSOR_SAFE_DM4_SENSOR_TYPE ||
            fields->profile_key.profile_id != binding->start.profile_id ||
            fields->profile_key.profile_version != binding->start.profile_version ||
            fields->profile_key.safety_function_id != binding->start.safety_function_id) {
            return SENSOR_SAFE_BAD_PROFILE;
        }
        if (fields->profile_config_crc32 != binding->start.profile_config_crc32) { return SENSOR_SAFE_BAD_PROFILE_CONFIG; }
        if (fields->safety_param_crc32 != binding->start.safety_param_crc32) { return SENSOR_SAFE_BAD_SAFETY_PARAM; }
        if (fields->stream_seq == 0U ||
            fields->stream_seq > (allow_padding ? BENCH_V632_PAD_MAX_SEQ : 1U)) {
            return SENSOR_SAFE_BAD_SEQUENCE;
        }
        if (fields->safety_status != SENSOR_SAFE_STATUS_ALLOWED_MASK || fields->safety_diag != 0U) {
            printf("SSB632 快报状态=%04X 诊断=%04X\r\n",
                (unsigned int)fields->safety_status, (unsigned int)fields->safety_diag);
            return SENSOR_SAFE_BAD_STATUS;
        }
        if (fields->data_age_ms > 50U) { return SENSOR_SAFE_DATA_STALE; }
        result = SensorSafeProfileDm4_DecodePayload(fields->profile_payload, fields->profile_payload_len, &payload);
        if (result == SENSOR_SAFE_OK) { result = SensorSafeProfileDm4_CheckRequiredFields(profile, &payload, 0U); }
        if (result != SENSOR_SAFE_OK) { return result; }
        if (payload.signal_quality != 100U) { return SENSOR_SAFE_DATA_INVALID; }
        if (App_CaptureInterfaceMonotonicClock(NULL, now_ms) != 1U) { return SENSOR_SAFE_STATE_ERROR; }
        if (event.rx_sof_time_ms < start_ack_ms || *now_ms >= deadline ||
            *now_ms - event.rx_complete_time_ms >= 10U) { return SENSOR_SAFE_DEADLINE_EXPIRED; }
        if (fields->stream_seq == 1U &&
            (event.rx_sof_time_ms - start_ack_ms > BENCH_V632_FIRST_SOF_MS ||
             *now_ms - start_ack_ms >= BENCH_V632_FIRST_COMPLETE_MS +
                ((wire_len == BENCH_V632_PAD_WIRE_LEN) ? SENSOR_SAFE_PROBE_PADDING_WIRE_MS : 0U))) {
            printf("SSB632 首帧时序 应答=%llu SOF=%llu 末字节=%llu 校验=%llu\r\n",
                (unsigned long long)start_ack_ms, (unsigned long long)event.rx_sof_time_ms,
                (unsigned long long)event.rx_complete_time_ms, (unsigned long long)*now_ms);
            if (allow_padding) {
                last_error = SENSOR_SAFE_DEADLINE_EXPIRED;
                continue;
            }
            return SENSOR_SAFE_DEADLINE_EXPIRED;
        }
        printf(allow_padding ?
            "SSB632PAD 台架观测 线上长度=%u 序号=%lu 样本=%lu 界位频率mHz=%lu 距START应答=%llu ms\r\n" :
            "SSB632 快报通过 长度=%u 序号=%lu 样本=%lu 界位频率mHz=%lu 首帧SOF=%llu ms\r\n",
            (unsigned int)wire_len, (unsigned long)fields->stream_seq,
            (unsigned long)fields->sample_counter, (unsigned long)payload.level_frequency_hz_x1000,
            (unsigned long long)(event.rx_sof_time_ms - start_ack_ms));
        return SENSOR_SAFE_OK;
    }
    return last_error;
}

/* 新会话沿用持久序号，HELLO应答必须与本次绑定身份一致。 */
static SensorSafeResult Bench_OpenV632(const BenchV632Binding *binding, uint32_t timeout_ms,
    uint64_t *session, uint64_t *now_ms)
{
    SensorSafeUart6Event response = {0};
    uint32_t nonce = 0U;
    if (SensorSafeIdentity_NextHostNonce(&s_bench.identity, &nonce) != SENSOR_SAFE_IDENTITY_OK) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    SensorSafeResult result = Bench_ProbeControl(binding->address, SENSOR_SAFE_CMD_HELLO, 0U, nonce,
        timeout_ms, now_ms, &response, NULL);
    if (result == SENSOR_SAFE_OK && Bench_ProbeReadLe(&response.frame[24], 8U) != binding->device_id) {
        result = SENSOR_SAFE_IDENTITY_CONFLICT;
    }
    if (result == SENSOR_SAFE_OK) {
        *session = Bench_ProbeReadLe(&response.frame[12], 8U);
    }
    printf("SSB632 HELLO 返回=%u\r\n", (unsigned int)result);
    return result;
}

/* 已建立会话始终走真实STOP、应答、静默，再归还UART。 */
static SensorSafeResult Bench_StopV632(const SensorSafeProfileContract *profile,
    uint8_t address, uint64_t session, uint64_t *now_ms)
{
    SensorSafeUart6Event response = {0};
    SensorSafeResult cleanup = SENSOR_SAFE_OK;
    if (session != 0U) {
        cleanup = SensorSafeUart6_BeginHelloProbeStop();
        if (cleanup == SENSOR_SAFE_OK) {
            cleanup = Bench_WaitControlIdle(*now_ms + profile->timing.stop_window_ms, now_ms);
        }
        if (cleanup == SENSOR_SAFE_OK) {
            cleanup = Bench_ProbeControl(address, SENSOR_SAFE_CMD_STOP_STREAM, session, 0U,
                BENCH_STOP_TIMEOUT_MS, now_ms, &response, NULL);
        }
        if (cleanup == SENSOR_SAFE_OK) { cleanup = SensorSafeUart6_ObserveHelloProbeStopSilence(); }
        printf("SSB632 STOP 返回=%u\r\n", (unsigned int)cleanup);
    }
    if (cleanup == SENSOR_SAFE_OK) { cleanup = Bench_ProbeSilence(profile, now_ms); }
    if (cleanup == SENSOR_SAFE_OK) { s_bench.uart_reserved = 0U; }
    return cleanup;
}

/* 试跑从真实START应答武装原快照校验。在首帧验收前原运行核无样本可驱动。 */
static SensorSafeResult Bench_StartV632Flow(BenchV632Flow *flow, uint64_t deadline, uint64_t *now_ms)
{
    SensorSafeUart6Event response = {0};
    SensorSafeResult result = Bench_OpenV632(&flow->binding, 1000U, &flow->session, now_ms);
    if (result == SENSOR_SAFE_OK) { result = Bench_WaitControlIdle(*now_ms + 100U, now_ms); }
    if (result != SENSOR_SAFE_OK) { return result; }
    if (HasEffectiveCommandSwitchRequest()) { return SENSOR_SAFE_BUSY; }
    if (*now_ms >= deadline || deadline - *now_ms < BENCH_V632_START_TIMEOUT_MS) {
        return SENSOR_SAFE_DEADLINE_EXPIRED;
    }
    s_flow.start_submitted = 1U;
    result = Bench_ProbeControl(flow->binding.address, SENSOR_SAFE_CMD_START_STREAM, flow->session, 0U,
        BENCH_V632_START_TIMEOUT_MS, now_ms, &response, &flow->binding.start);
    printf("SSB632 START 返回=%u\r\n", (unsigned int)result);
    if (result != SENSOR_SAFE_OK) { return result; }
    SensorSafeMonitor_Init(&flow->monitor);
    return SensorSafeMonitor_ArmCandidate(&flow->monitor, flow->binding.address, flow->session,
        &flow->profile, flow->binding.start.safety_param_crc32, response.rx_complete_time_ms);
}

/* 一次最多处理一帧。试跑不跨过缺帧或坏帧，任何失效直接交现有故障停机链。 */
static SensorSafeResult Bench_PollV632Flow(BenchV632Flow *flow, uint64_t *now_ms)
{
    SensorSafeUart6Event event;
    SensorSafeRuntimeReport report;
    SensorSafeDm4Payload payload;
    size_t wire_len = 0U;
    if (flow->monitor.armed == 0U) { return SENSOR_SAFE_OK; }
    if (flow->monitor.received_first_frame == 0U) {
        const uint64_t first_complete_ms = flow->monitor.start_response_complete_ms +
            BENCH_V632_FIRST_COMPLETE_MS + SENSOR_SAFE_PROBE_PADDING_WIRE_MS;
        if (*now_ms >= first_complete_ms) { return SENSOR_SAFE_DEADLINE_EXPIRED; }
    } else {
        const SensorSafeResult deadline = SensorSafeMonitor_Tick(&flow->monitor, *now_ms);
        if (deadline != SENSOR_SAFE_OK) { return deadline; }
    }

    SensorSafeResult result = Bench_PollV632Frame(&flow->receiver, &event, &wire_len, *now_ms, false);
    if (result == SENSOR_SAFE_TIMEOUT) { return SENSOR_SAFE_OK; }
    if (result != SENSOR_SAFE_OK) { return result; }
    result = SensorSafeFrame_DecodeSsc1Runtime(event.frame, event.frame_len, &report);
    if (result == SENSOR_SAFE_OK) {
        result = SensorSafeProfileDm4_DecodePayload(report.fields.profile_payload,
            report.fields.profile_payload_len, &payload);
    }
    if (result == SENSOR_SAFE_OK) {
        result = SensorSafeProfileDm4_CheckRequiredFields(&flow->profile, &payload, 0U);
    }
    if (result != SENSOR_SAFE_OK) { return result; }
    if (payload.signal_quality != 100U || report.fields.data_age_ms > 50U) { return SENSOR_SAFE_DATA_INVALID; }
    if (App_CaptureInterfaceMonotonicClock(NULL, now_ms) != 1U) { return SENSOR_SAFE_STATE_ERROR; }
    if (flow->monitor.received_first_frame == 0U &&
        *now_ms - flow->monitor.start_response_complete_ms >= BENCH_V632_FIRST_COMPLETE_MS +
            (wire_len == BENCH_V632_PAD_WIRE_LEN ? SENSOR_SAFE_PROBE_PADDING_WIRE_MS : 0U)) {
        return SENSOR_SAFE_DEADLINE_EXPIRED;
    }
    if (flow->monitor.received_first_frame != 0U && *now_ms >= flow->monitor.snapshot_expire_time_ms) {
        return SENSOR_SAFE_DEADLINE_EXPIRED;
    }
    if ((*now_ms >= event.rx_complete_time_ms) &&
        (*now_ms - event.rx_complete_time_ms >= 10U)) {
        return SENSOR_SAFE_DEADLINE_EXPIRED;
    }
    return SensorSafeMonitor_PublishSsc1Bench(&flow->monitor, &report, event.rx_sof_time_ms,
        event.rx_complete_time_ms, *now_ms, wire_len);
}

/* 只验证0x03规则集2通信；观察一次快报后关闭真实会话。 */
static void Bench_RunV632(const SensorSafeProfileContract *profile, const BenchV632Binding *binding,
    uint64_t *now_ms, bool allow_padding)
{
    SensorSafeUart6Event response = {0};
    uint64_t session = 0U;
    SensorSafeResult result = Bench_OpenV632(binding, 3000U, &session, now_ms);
    if (result == SENSOR_SAFE_OK) { result = Bench_WaitControlIdle(*now_ms + 100U, now_ms); }
    if (result == SENSOR_SAFE_OK && HasEffectiveCommandSwitchRequest()) { result = SENSOR_SAFE_BUSY; }
    if (result == SENSOR_SAFE_OK) {
        result = Bench_ProbeControl(binding->address, SENSOR_SAFE_CMD_START_STREAM, session, 0U,
            BENCH_V632_START_TIMEOUT_MS, now_ms, &response, &binding->start);
        printf("SSB632 START 返回=%u\r\n", (unsigned int)result);
        if (result == SENSOR_SAFE_OK) {
            result = Bench_ProbeV632Report(profile, binding, session, response.rx_complete_time_ms, now_ms,
                allow_padding);
            printf("SSB632 快报返回=%u\r\n", (unsigned int)result);
        }
    }
    const SensorSafeResult cleanup = Bench_StopV632(profile, binding->address, session, now_ms);
    s_bench.identity_writes_allowed = 0U;
    printf("SSB632 结束 通信=%u 清理=%u UART占用=%u 电机/继电器/AO动作=0\r\n",
        (unsigned int)result, (unsigned int)cleanup, (unsigned int)SensorSafeUart6_IsActive());
}

/* SSB系列只通信，ILFLOW系列显式借原维护活动试跑；共用UART和身份准备。 */
static void Bench_Run(BenchMode flow_only)
{
    const AppInterfaceBoardCoordinatorConfig *config;
    const SensorSafeProfileContract *profile = NULL;
    SensorSafeTransportOps ops;
    const bool allow_padding = (flow_only == BENCH_V632_PADDED_COMMUNICATION);
    const bool probe_v632 = (flow_only == BENCH_V632_COMMUNICATION || allow_padding);
    const bool real_dm4 = (flow_only == BENCH_V632_MOTION_FLOW);
    const bool motion_flow = (flow_only == BENCH_MOTION_FLOW || real_dm4);
    const uint8_t probe = (uint8_t)(flow_only == BENCH_HELLO_ONLY || probe_v632 || real_dm4);
    BenchV632Flow v632 = {0};
    AppInterfaceBoardCoordinatorReadback board;
    SensorSafeIdentityResult identity;
    SensorSafeResult result, cleanup;
    uint64_t now_ms = 0U, deadline;
    uint32_t first_count, timeout_ms;
    if ((flow_only != BENCH_COMMUNICATION && s_flow.cleanup_failed != 0U) ||
        App_ReadCurrentOrdinaryActivity(&s_bench.activity) != 1U ||
        AppInterfaceBoardCoordinator_Readback(&board) != 1U || board.identity_ready != 0U ||
        board.cleanup_required != 0U || AppInterfaceEngineering_IsActive() != 0U ||
        s_bench.uart_reserved != 0U || SensorUart6Owner_Get() != SENSOR_UART6_OWNER_NONE ||
        MULTIPARAM_V4_IsActiveReceiverRunning() != 0U ||
        MULTIPARAM_V4_GetCommunicationMode() != MULTIPARAM_V4_COMMUNICATION_INTERACTIVE) {
        printf("SSB 拒绝：须为空闲V4交互态，且无测量身份持有者、旧清理义务或串口占用\r\n");
        return;
    }
    if (s_bench_maintenance.request != 0U) {
        Bench_LocalMaintenance();
        /* 调试器在本行读取结果与备份，恢复后沿原维护活动返回。 */
        printf("SSB 本地维护 请求=%lu 成功=%lu identity=%lu FRAM=%u\r\n",
            (unsigned long)s_bench_maintenance.completed_request,
            (unsigned long)s_bench_maintenance.success, (unsigned long)s_bench_maintenance.identity_result,
            (unsigned int)s_bench.storage_result);
        return;
    }
    config = AppInterfaceBoardCoordinator_GetConfiguration();
    if (config == NULL || config->binding.endpoint_count != 1U || config->binding.endpoints == NULL) {
        printf("SSB 拒绝：缺少台架端点配置\r\n"); return;
    }
    result = SensorSafeProfile_Lookup(&config->binding.endpoints[0].profile_key, 0U, &profile);
    if (result != SENSOR_SAFE_OK) { printf("SSB Profile返回=%u\r\n", (unsigned int)result); return; }
    if (probe_v632 || real_dm4) {
        result = Bench_ReadV632Binding(&v632.binding);
        if (result == SENSOR_SAFE_OK) {
            result = SensorSafeProfileDm4_BuildV632Contract(SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER, &v632.profile);
        }
        if (result != SENSOR_SAFE_OK) { printf("SSB632 绑定失败=%u\r\n", (unsigned int)result); return; }
        profile = &v632.profile;
    }
    identity = Bench_PrepareIdentity();
    if (identity != SENSOR_SAFE_IDENTITY_OK) {
        printf("SSB 身份返回=%u FRAM=%u，尚未接管UART或发HELLO\r\n", (unsigned int)identity,
            (unsigned int)s_bench.storage_result);
        return;
    }
    if (s_bench.uart_prepared == 0U) {
        result = SensorSafeUart6_Prepare(App_CaptureInterfaceMonotonicClock, NULL,
            Bench_Authority, &s_bench, config->binding.uart_tx_budget_ms);
        if (result != SENSOR_SAFE_OK) { printf("SSB UART准备=%u\r\n", (unsigned int)result); return; }
        s_bench.uart_prepared = 1U;
    }
    result = SensorSafeUart6_GetOps(&ops);
    if (result == SENSOR_SAFE_OK && probe == 0U && s_bench.service.initialized == 0U) {
        /* 与完整测量共用同一候选副本，通信入口不另配计数或诊断规则。 */
        result = config->binding.sensor.use_candidate_profile == 1U ?
            SensorSafeService_InitCandidate(&s_bench.service, &ops, &config->binding.endpoints[0],
                &config->binding.sensor.candidate_profile) : SENSOR_SAFE_PROFILE_NOT_ADMITTED;
    }
    if (result != SENSOR_SAFE_OK || s_bench.generation == UINT32_MAX ||
        App_CaptureInterfaceMonotonicClock(NULL, &now_ms) != 1U ||
        SensorUart6Owner_Acquire(SENSOR_UART6_OWNER_ENGINEERING_HANDOVER) != 1U) {
        printf("SSB 准备/串口预留失败 返回=%u\r\n", (unsigned int)result); return;
    }
    ++s_bench.generation;
    s_bench.uart_reserved = 1U;
    timeout_ms = config->binding.sensor.control_timeout_ms;
    result = HasEffectiveCommandSwitchRequest() ? SENSOR_SAFE_BUSY :
        SensorSafeUart6_PrepareHandover(profile->timing.bus_idle_guard_ms, timeout_ms, &now_ms,
            HasEffectiveCommandSwitchRequest);
    if (result == SENSOR_SAFE_OK && HasEffectiveCommandSwitchRequest()) { result = SENSOR_SAFE_BUSY; }
    if (result == SENSOR_SAFE_OK) {
        result = probe == 1U ?
            SensorSafeUart6_ActivateHelloProbe(&profile->key, (uint8_t)(probe_v632 || real_dm4)) :
            SensorSafeUart6_ActivateCandidate(&profile->key);
    }
    if (result != SENSOR_SAFE_OK) {
        if (SensorSafeUart6_IsActive() == 0U &&
            SensorUart6Owner_Release(SENSOR_UART6_OWNER_ENGINEERING_HANDOVER) == 1U) {
            s_bench.uart_reserved = 0U;
        }
        printf("SSB UART接管=%u，未发HELLO\r\n", (unsigned int)result); return;
    }
    if (flow_only == BENCH_HELLO_ONLY) { Bench_RunHelloProbe(profile, &now_ms); return; }
    if (probe_v632) { Bench_RunV632(profile, &v632.binding, &now_ms, allow_padding); return; }
    if (motion_flow) {
        if (s_flow_outputs_suspended == 0U) {
            /* AO沿用原暂停计数，继电器由TIM4读同一标志；前台试跑不调用输出接口。 */
            AoOutput_SuspendTimerRefresh();
            s_flow_outputs_suspended = 1U;
        }
        result = Bench_RunFlow(config, profile, real_dm4 ? &v632 : NULL, &now_ms);
        cleanup = SENSOR_SAFE_OK;
        if (SensorSafeUart6_IsActive() != 0U) {
            cleanup = real_dm4 ? Bench_StopV632(profile, v632.binding.address, v632.session, &now_ms) :
                Bench_Stop(profile, timeout_ms, &now_ms, (uint8_t)(result != SENSOR_SAFE_OK));
        }
        if (cleanup != SENSOR_SAFE_OK) { s_flow.cleanup_failed = 1U; FaultManager_SetErrorState(SYSTEM_CALL_CONDITION_ERROR, GetShortFilename(__FILE__), __LINE__, __func__); }
        if (s_flow.cleanup_failed == 0U && s_flow.runtime.state == SAFETY_RUNTIME_STATE_FAULT_LOCKED &&
            s_flow.runtime.pending_action == SAFETY_RUNTIME_ACTION_TRIP) {
            SafetyRuntimeEvent contained = {0};
            if (App_CaptureInterfaceMonotonicClock(NULL, &now_ms) == 1U) {
                /* 真实停稳及UART停流/归还完成后才结清TRIP，原故障态仍保留。 */
                contained.type = SAFETY_RUNTIME_EVENT_ACTION_COMPLETED; contained.now_ms = now_ms;
                contained.action_id = s_flow.runtime.pending_action_id; contained.action_type = SAFETY_RUNTIME_ACTION_TRIP;
                contained.port_status = SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED;
                (void)Bench_FlowTick(&contained, &now_ms);
            } else { s_flow.cleanup_failed = 1U; }
        }
        if (s_flow.cleanup_failed == 0U && s_flow.enabled_for_test != 0U) {
            HAL_GPIO_WritePin(DRV_ENN_GPIO_Port, DRV_ENN_Pin, GPIO_PIN_SET);
            s_flow.enabled_for_test = 0U;
        }
        s_bench.identity_writes_allowed = 0U;
        if (real_dm4 && s_flow.stop_trace.id != 0U) {
            const BenchStopTrace *stop = &s_flow.stop_trace;
            printf("ILFLOW STOPTRACE id=%lu start=%llu deadline=%llu applied=%llu rc=%08lX initial=%ld "
                "last=%llu v=%ld vzero=%u ramp=%08lX gstat=%08lX drv=%08lX\r\n",
                (unsigned long)stop->id, (unsigned long long)s_flow.started_ms,
                (unsigned long long)stop->deadline_ms, (unsigned long long)stop->applied_ms,
                (unsigned long)stop->submit_result, (long)stop->initial_velocity,
                (unsigned long long)stop->last_motion.read_completed_at_ms, (long)stop->last_motion.raw_velocity,
                (unsigned int)stop->last_motion.vzero, (unsigned long)stop->last_motion.rampstat_raw,
                (unsigned long)stop->last_motion.gstat_raw, (unsigned long)stop->last_motion.drv_status_raw);
            printf("ILFLOW STOPTRACE zero=%llu confirmed=%llu lost=%lu delivered=%llu cleanup_zero=%llu "
                "sample=%lu origin=%llu\r\n", (unsigned long long)stop->first_zero_ms,
                (unsigned long long)stop->confirmed_ms, (unsigned long)stop->zero_lost_count,
                (unsigned long long)stop->delivered_ms, (unsigned long long)stop->cleanup_settled_ms,
                (unsigned long)s_flow.runtime.last_observed_sample_counter,
                (unsigned long long)s_flow.runtime.last_sample_origin_ms);
        }
        printf("ILFLOW 结束 返回=%u 清场=%u 状态=%s UART占用=%u 输出暂停=%u 清理阻塞=%u\r\n",
            (unsigned int)result, (unsigned int)cleanup, Bench_FlowStateName(s_flow.runtime.state),
            (unsigned int)SensorSafeUart6_IsActive(), (unsigned int)s_flow_outputs_suspended,
            (unsigned int)s_flow.cleanup_failed);
        return;
    }
    deadline = now_ms + timeout_ms + profile->timing.silence_confirm_ms + 100U;
    result = Bench_Hello(timeout_ms, now_ms);
    if (result == SENSOR_SAFE_OK) { result = Bench_WaitReady(deadline, &now_ms); }
    if (result == SENSOR_SAFE_OK && !HasEffectiveCommandSwitchRequest()) {
        result = SensorSafeService_StartCandidate(&s_bench.service,
            config->binding.endpoints[0].safety_param_crc32, now_ms, timeout_ms);
        printf("SSB START 返回=%u，production_admitted仍为0，仅通信\r\n", (unsigned int)result);
        first_count = s_bench.service.accepted_frame_count;
        deadline = now_ms + timeout_ms + 12U * profile->timing.report_period_ms;
        while (result == SENSOR_SAFE_OK && s_bench.service.accepted_frame_count - first_count < 10U &&
               now_ms < deadline) {
            result = Bench_Pump(&now_ms);
            if (s_bench.service.bus.state == SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY &&
                HasEffectiveCommandSwitchRequest()) { break; }
            HAL_Delay(1U);
        }
        if (result == SENSOR_SAFE_OK && now_ms >= deadline) { result = SENSOR_SAFE_TIMEOUT; }
    }
    cleanup = Bench_Stop(profile, timeout_ms, &now_ms, (uint8_t)(result != SENSOR_SAFE_OK));
    s_bench.identity_writes_allowed = 0U;
    printf("SSB 结束 通信=%u 清理=%u 有效帧=%lu 拒绝帧=%lu 电机/继电器/AO动作=0\r\n",
        (unsigned int)result, (unsigned int)cleanup, (unsigned long)s_bench.service.accepted_frame_count,
        (unsigned long)s_bench.service.rejected_frame_count);
}

/* 只接受完整命令，正常固件和Release不链接本文件。 */
uint8_t AppSensorSafeBench_ProcessCommand(const uint8_t *command)
{
    if (strcmp((const char *)command, "SSBHELLO") == 0) { Bench_Run(BENCH_HELLO_ONLY); return 1U; }
    if (strcmp((const char *)command, "SSB632") == 0) { Bench_Run(BENCH_V632_COMMUNICATION); return 1U; }
    if (strcmp((const char *)command, "SSB632PAD") == 0) { Bench_Run(BENCH_V632_PADDED_COMMUNICATION); return 1U; }
    if (strcmp((const char *)command, "SSB?") == 0) {
        printf("SSBHELLO：0x03真实身份探测，沿用持久nonce；不发START，不安装信任配置，随后STOP并确认静默\r\n");
        printf("SSBHELLO STOP：台架事务与观察期限=%u ms\r\n", (unsigned int)BENCH_STOP_TIMEOUT_MS);
        printf("SSB632：真实V6.32规则集2，读回13项参数，HELLO/START/首帧/STOP，仅通信\r\n");
        printf("SSB632PAD：限时观察前三份快报，兼容移位补零；缺失字节不补造\r\n");
        printf("SSB：独立Debug传感器通信，复用UART6 9600/8N1；十帧后STOP，STOP可提前结束；不动电机/输出\r\n");
        printf("SSB：须有有效持久身份；空白只报缺项，不自动初始化；失败清理未完成时不宣称串口已归还\r\n");
        return 1U;
    }
    if (strcmp((const char *)command, "ILFLOW?") == 0) {
        SafetyConfigSnapshot parameters;
        const SafetyConfigSnapshotResult captured = SafetyConfigSnapshot_Capture(&parameters);
        printf("ILFLOW：真实UART6/编码器/电机；AO/DO不执行，记录仅RAM，首次界位结果后自动退出，STOP可取消；离起点100mm即请求停止\r\n");
        printf("ILFLOW632：真实V6.32，连续验收原CRC及状态；完整插零可还原，缺帧或低质量停机\r\n");
        printf("ILFLOW：目标mHz=%lu 配置返回=%u 状态=%s 当前结果有效=%u 历史位置0.1mm=%ld 输出暂停=%u 清理阻塞=%u\r\n",
            captured == SAFETY_CONFIG_SNAPSHOT_RESULT_OK ? (unsigned long)parameters.target_frequency_hz_x1000 : 0UL,
            (unsigned int)captured, Bench_FlowStateName(s_flow.runtime.state), (unsigned int)s_flow.result_valid,
            (long)s_flow.observed_result.position_01mm, (unsigned int)s_flow_outputs_suspended, (unsigned int)s_flow.cleanup_failed);
        printf("ILFLOWOFF：清场完成后恢复原后台输出；复位也撤销RAM暂停。暂停不是端子0mA或触点断开的证明\r\n");
        return 1U;
    }
    if (strcmp((const char *)command, "ILFLOWOFF") == 0) {
        if (s_flow.cleanup_failed != 0U || s_bench.uart_reserved != 0U) {
            printf("ILFLOWOFF 拒绝：试跑清理未完成\r\n");
        } else if (s_flow_outputs_suspended != 0U) {
            s_flow_outputs_suspended = 0U; AoOutput_ResumeTimerRefresh();
            printf("ILFLOWOFF：已恢复原后台输出刷新，不清原故障或修改参数\r\n");
        } else { printf("ILFLOWOFF：后台输出未暂停\r\n"); }
        return 1U;
    }
    if (strcmp((const char *)command, "ILFLOW") == 0) { Bench_Run(BENCH_MOTION_FLOW); return 1U; }
    if (strcmp((const char *)command, "ILFLOW632") == 0) { Bench_Run(BENCH_V632_MOTION_FLOW); return 1U; }
    if (strcmp((const char *)command, "SSB") != 0) { return 0U; }
    Bench_Run(BENCH_COMMUNICATION);
    return 1U;
}
