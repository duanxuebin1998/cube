/*
 * 模块职责：独立Debug的SSB传感器通信与ILFLOW真实测量流程试跑。
 * 复用边界：协议、运行核、坐标和电机均使用原实现；ILFLOW不执行AO/DO，不创建正式恢复记录。
 */
#include "app_sensor_safe_bench.h"

#include "app_interface_board_coordinator.h"
#include "app_interface_sensor.h"
#include "app_main.h"
#include "sensor_uart6_owner.h"
#include "system_parameter.h"
#include "Protocols/Dm4/V4/multiparam_v4_communication.h"
#include "Protocols/SensorSafe/Identity/sensor_safe_identity.h"
#include "Protocols/SensorSafe/Platform/sensor_safe_uart6.h"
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

/* 一次试跑只保存RAM状态和观察结果，不装入板端输出/恢复owner。 */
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
    const SensorSafeProfileContract *profile, uint64_t *now_ms, const MotorCtrlMotionObservation *motion,
    int32_t position_01mm, SafetyRuntimeEvent *event)
{
    const SafetyRuntimeAction *action = &s_flow.pending;
    SensorSafeResult result = SENSOR_SAFE_OK;
    uint32_t magnitude, ignored, speed = 0U, error = NO_ERROR;
    if (*now_ms >= s_flow.runtime.pending_deadline_ms) { return SENSOR_SAFE_DEADLINE_EXPIRED; }
    if (s_flow.applied == 0U) {
        if (action->type == SAFETY_RUNTIME_ACTION_SENSOR_START) {
            result = Bench_FlowStartSensor(config, now_ms);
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
            error = MotorCtrl_RequestStopNoWait();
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
            result = Bench_Stop(profile, config->binding.sensor.control_timeout_ms, now_ms, 0U);
        } else if (action->type == SAFETY_RUNTIME_ACTION_RESTORE_READY) {
            if (s_bench.uart_reserved != 0U || SensorSafeUart6_IsActive() != 0U || s_flow.result_valid != 0U ||
                motion->raw_velocity != 0 || motion->vzero != 1U) { return SENSOR_SAFE_STATE_ERROR; }
        } else { return SENSOR_SAFE_STATE_ERROR; }
        if (error != NO_ERROR) { s_flow.error = error; return SENSOR_SAFE_STATE_ERROR; }
        if (result != SENSOR_SAFE_OK) { return result; }
        if (App_CaptureInterfaceMonotonicClock(NULL, now_ms) != 1U) { return SENSOR_SAFE_STATE_ERROR; }
        s_flow.applied_ms = *now_ms; s_flow.applied = 1U;
        return SENSOR_SAFE_BUSY;
    }
    if (action->type == SAFETY_RUNTIME_ACTION_MOTION_MOVE || action->type == SAFETY_RUNTIME_ACTION_MOTION_STOP) {
        if (motion->read_started_at_ms <= s_flow.applied_ms) { return SENSOR_SAFE_BUSY; }
        if (action->type == SAFETY_RUNTIME_ACTION_MOTION_STOP) {
            if (motion->raw_velocity != 0 || motion->vzero != 1U) { s_flow.zero_seen = 0U; return SENSOR_SAFE_BUSY; }
            if (s_flow.zero_seen == 0U) {
                s_flow.zero_seen = 1U; s_flow.zero_since_ms = motion->read_completed_at_ms; return SENSOR_SAFE_BUSY;
            }
            if (motion->read_completed_at_ms - s_flow.zero_since_ms < config->binding.motion.stop_confirm_interval_ms) {
                return SENSOR_SAFE_BUSY;
            }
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

/* 异常退出先提交真实停止，再以两次实际零速核停稳；失败保留试跑清理阻塞，不发布IDLE。 */
static uint32_t Bench_FlowStopMotor(const AppInterfaceBoardCoordinatorConfig *config, uint64_t *now_ms)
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
        /* 等待停稳期间继续消费传感器字节；已有协议首错由主循环保留，不重新授数据有效。 */
        if (SensorSafeUart6_IsActive() != 0U) { (void)Bench_Pump(now_ms); }
        HAL_Delay(1U);
    } while (*now_ms < deadline);
    return MOTOR_STOP_WAIT_TIMEOUT;
}

/* 真串口、编码器和电机只接原运行核；一次取得结果后按原取消链退出，STOP也可提前取消。 */
static SensorSafeResult Bench_RunFlow(const AppInterfaceBoardCoordinatorConfig *config,
    const SensorSafeProfileContract *profile, uint64_t *now_ms)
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
    if (s_flow.cleanup_failed != 0U) { return SENSOR_SAFE_STATE_ERROR; }
    (void)memset(&s_flow, 0, sizeof(s_flow));
    if (SafetyConfigSnapshot_Capture(&s_flow.parameters) != SAFETY_CONFIG_SNAPSHOT_RESULT_OK ||
        s_flow.parameters.position_max_01mm > INT32_MAX || SafetyRuntime_Init(&s_flow.runtime) != SAFETY_RUNTIME_RESULT_OK ||
        !SafetyConfigSnapshot_ProjectFixedFrequency(&s_flow.parameters, &event.start_config.fixed_frequency)) {
        return SENSOR_SAFE_DATA_INVALID;
    }
    primask = __get_PRIMASK(); __disable_irq();
    s_flow.coordinate.engineering_origin = g_deviceParams.tankHeight;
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
    s_flow.initial_position_01mm = position; s_flow.started_ms = *now_ms;
    printf("ILFLOW 流程试跑 起点0.1mm=%ld 目标mHz=%lu 行程停止阈值=100mm 真实UART6/编码器/电机 AO/DO=OMITTED 恢复记录=RAM\r\n",
        (long)position, (unsigned long)s_flow.parameters.target_frequency_hz_x1000);
    event.type = SAFETY_RUNTIME_EVENT_START_ACCEPTED; event.now_ms = *now_ms;
    runtime_result = Bench_FlowTick(&event, now_ms);
    while (runtime_result == SAFETY_RUNTIME_RESULT_OK && s_flow.runtime.state != SAFETY_RUNTIME_STATE_IDLE) {
        (void)memset(&event, 0, sizeof(event));
        if (App_CaptureInterfaceMonotonicClock(NULL, now_ms) != 1U) { result = SENSOR_SAFE_STATE_ERROR; break; }
        result = SensorSafeUart6_IsActive() != 0U ? Bench_Pump(now_ms) : SENSOR_SAFE_OK;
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
            result = Bench_FlowAction(config, profile, now_ms, &motion, position, &event);
            if (result != SENSOR_SAFE_OK && result != SENSOR_SAFE_BUSY) { break; }
            result = SENSOR_SAFE_OK;
        }
        /* 原核在MOVE/STOP待决时也观察新样本，保留逐帧计数和截止；发布回执期间不穿插采样。 */
        if (event.type == SAFETY_RUNTIME_EVENT_NONE && s_bench.service.monitor.valid == 1U &&
            (s_flow.pending.type == SAFETY_RUNTIME_ACTION_NONE || s_flow.pending.type == SAFETY_RUNTIME_ACTION_MOTION_MOVE ||
             s_flow.pending.type == SAFETY_RUNTIME_ACTION_MOTION_STOP) &&
            s_flow.runtime.state != SAFETY_RUNTIME_STATE_EXITING) {
            result = SensorSafeService_ReadDm4Snapshot(&s_bench.service, *now_ms, &payload, &metadata);
            if (result != SENSOR_SAFE_OK) { break; }
            if (payload.signal_quality < config->binding.input.quality_contract.minimum_signal_quality ||
                SafetyConfigSnapshot_Capture(&current) != SAFETY_CONFIG_SNAPSHOT_RESULT_OK ||
                current.config_crc32c != s_flow.parameters.config_crc32c ||
                current.source_param_generation != s_flow.parameters.source_param_generation) {
                result = SENSOR_SAFE_DATA_INVALID; break;
            }
            if (metadata.rx_sof_time_ms != s_flow.last_sensor_origin_ms) {
                s_flow.last_sensor_origin_ms = metadata.rx_sof_time_ms;
                event.type = SAFETY_RUNTIME_EVENT_SAMPLE_READY;
                event.sample.frequency_hz_x1000 = payload.level_frequency_hz_x1000;
                event.sample.sample_counter = metadata.sample_counter;
                event.sample.data_age_ms = metadata.effective_age_ms;
                event.sample.position_01mm = position; event.sample.quality_ok = 1U;
            }
        }
        event.now_ms = *now_ms;
        runtime_result = Bench_FlowTick(&event, now_ms);
        if (runtime_result == SAFETY_RUNTIME_RESULT_INVALID_ARGUMENT) { result = SENSOR_SAFE_STATE_ERROR; break; }
        HAL_Delay(1U);
    }
    if (result != SENSOR_SAFE_OK || runtime_result != SAFETY_RUNTIME_RESULT_OK) {
        if (s_flow.runtime.state != SAFETY_RUNTIME_STATE_FAULT_LOCKED) {
            (void)memset(&event, 0, sizeof(event)); event.type = SAFETY_RUNTIME_EVENT_EXTERNAL_FAULT;
            event.now_ms = *now_ms; event.external_fault_code = s_flow.error != NO_ERROR ? s_flow.error : (uint32_t)result;
            (void)Bench_FlowTick(&event, now_ms);
        }
        s_flow.result_valid = 0U;
        const uint32_t stop_error = Bench_FlowStopMotor(config, now_ms);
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

/* SSB只通信，ILFLOW显式借原维护活动执行试跑；两者共用同一UART/身份准备与清场。 */
static void Bench_Run(uint8_t flow_only)
{
    const AppInterfaceBoardCoordinatorConfig *config;
    const SensorSafeProfileContract *profile = NULL;
    SensorSafeTransportOps ops;
    AppInterfaceBoardCoordinatorReadback board;
    SensorSafeIdentityResult identity;
    SensorSafeResult result, cleanup;
    uint64_t now_ms = 0U, deadline;
    uint32_t first_count, timeout_ms;
    if ((flow_only != 0U && s_flow.cleanup_failed != 0U) ||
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
    if (flow_only != 0U && s_flow_outputs_suspended == 0U) {
        /* AO沿用原暂停计数，继电器由TIM4只读同一标志；前台试跑不调用任何输出接口。 */
        AoOutput_SuspendTimerRefresh();
        s_flow_outputs_suspended = 1U;
    }
    config = AppInterfaceBoardCoordinator_GetConfiguration();
    if (config == NULL || config->binding.endpoint_count != 1U || config->binding.endpoints == NULL) {
        printf("SSB 拒绝：缺少台架端点配置\r\n"); return;
    }
    result = SensorSafeProfile_Lookup(&config->binding.endpoints[0].profile_key, 0U, &profile);
    if (result != SENSOR_SAFE_OK) { printf("SSB Profile返回=%u\r\n", (unsigned int)result); return; }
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
    if (result == SENSOR_SAFE_OK && s_bench.service.initialized == 0U) {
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
    if (result == SENSOR_SAFE_OK) { result = SensorSafeUart6_ActivateCandidate(&profile->key); }
    if (result != SENSOR_SAFE_OK) {
        if (SensorSafeUart6_IsActive() == 0U &&
            SensorUart6Owner_Release(SENSOR_UART6_OWNER_ENGINEERING_HANDOVER) == 1U) {
            s_bench.uart_reserved = 0U;
        }
        printf("SSB UART接管=%u，未发HELLO\r\n", (unsigned int)result); return;
    }
    if (flow_only != 0U) {
        result = Bench_RunFlow(config, profile, &now_ms);
        cleanup = SensorSafeUart6_IsActive() != 0U ?
            Bench_Stop(profile, timeout_ms, &now_ms, (uint8_t)(result != SENSOR_SAFE_OK)) : SENSOR_SAFE_OK;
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
    if (strcmp((const char *)command, "SSB?") == 0) {
        printf("SSB：独立Debug传感器通信，复用UART6 9600/8N1；十帧后STOP，STOP可提前结束；不动电机/输出\r\n");
        printf("SSB：须有有效持久身份；空白只报缺项，不自动初始化；失败清理未完成时不宣称串口已归还\r\n");
        return 1U;
    }
    if (strcmp((const char *)command, "ILFLOW?") == 0) {
        SafetyConfigSnapshot parameters;
        const SafetyConfigSnapshotResult captured = SafetyConfigSnapshot_Capture(&parameters);
        printf("ILFLOW：真实UART6/编码器/电机；AO/DO不执行，记录仅RAM，首次界位结果后自动退出，STOP可取消；离起点100mm即请求停止\r\n");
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
    if (strcmp((const char *)command, "ILFLOW") == 0) { Bench_Run(1U); return 1U; }
    if (strcmp((const char *)command, "SSB") != 0) { return 0U; }
    Bench_Run(0U);
    return 1U;
}
