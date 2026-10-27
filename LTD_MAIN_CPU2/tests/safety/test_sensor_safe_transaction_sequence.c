/*
 * 测试职责：验证 SensorSafe 控制事务序号的最后正常值和全 1 终止值。
 * 执行边界：只链接协议纯逻辑源码，不访问 MCU 外设、产品入口或普通测量状态。
 * 失败策略：任何回绕、全 1 帧接受或耗尽后未锁存均返回非零。
 */
#include "Core/sensor_safe_bus.h"
#include "Core/sensor_safe_crc32c.h"
#include "Core/sensor_safe_frame.h"
#include "Runtime/sensor_safe_client.h"
#include "Runtime/sensor_safe_service.h"

#include <stddef.h>
#include <stdint.h>
#include <string.h>

#define TEST_OUTPUT_SENTINEL 0x5A5AU
#define TEST_MONITOR_GUARD   0xC35A9E17UL

struct SensorSafeTransportPlatformContext {
    uint8_t last_frame[SENSOR_SAFE_CTRL_MAX_FRAME_LEN];
    size_t last_frame_len;
    uint32_t send_count;
    uint32_t receive_count;
};

typedef SensorSafeTransportPlatformContext TestTransport;

/* Monitor 前后保护字用于证明失败关闭路径没有越界写入。 */
typedef struct {
    uint32_t guard_before;
    SensorSafeMonitorContext monitor;
    uint32_t guard_after;
} TestGuardedMonitor;

/*
 * 函数用途：模拟 service 对 bus 失效通知的 Monitor 转发语义。
 * 调用场景：事务序号耗尽测试绑定到总线上下文。
 * 关键约束：普通失效成功返回 OK，只有 Monitor 代次耗尽向 bus 传播锁存原因。
 */
static SensorSafeResult Test_InvalidateMonitor(
    SensorSafeMonitorContext *monitor,
    SensorSafeResult reason)
{
    if (monitor == NULL) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    if ((monitor->valid != 0U) || (monitor->armed != 0U) ||
        (monitor->invalid_reason != reason)) {
        (void)SensorSafeMonitor_Invalidate(monitor, reason);
    }
    if (monitor->generation > SENSOR_SAFE_MONITOR_GENERATION_MAX_NORMAL) {
        return (monitor->invalid_reason == SENSOR_SAFE_SEQUENCE_EXHAUSTED) ?
               SENSOR_SAFE_SEQUENCE_EXHAUSTED :
               SENSOR_SAFE_MONITOR_GENERATION_EXHAUSTED;
    }
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：记录客户端实际请求的平台发送次数和最后一帧。
 * 调用场景：验证事务序号耗尽和本地发送门禁违规路径。
 * 关键约束：固定缓冲区不足时失败，不访问外设。
 */
static SensorSafeResult Test_Send(
    SensorSafeTransportPlatformContext *platform_context,
    const uint8_t *frame,
    size_t frame_len)
{
    TestTransport *transport = platform_context;

    if ((transport == NULL) || (frame == NULL) || (frame_len == 0U) ||
        (frame_len > sizeof(transport->last_frame))) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    (void)memcpy(transport->last_frame, frame, frame_len);
    transport->last_frame_len = frame_len;
    transport->send_count++;
    return SENSOR_SAFE_OK;
}

/*
 * 函数用途：提供不会返回候选帧的最小接收回调。
 * 调用场景：满足 transport 初始化合同，本测试不执行接收。
 * 关键约束：合法调用清零输出长度并返回超时。
 */
static SensorSafeResult Test_Receive(
    SensorSafeTransportPlatformContext *platform_context,
    uint8_t *frame,
    size_t frame_capacity,
    size_t *frame_len,
    uint32_t timeout_ms)
{
    TestTransport *transport = platform_context;

    if ((transport == NULL) || (frame == NULL) || (frame_len == NULL) ||
        (frame_capacity == 0U) || (timeout_ms == 0U)) {
        return SENSOR_SAFE_INVALID_ARGUMENT;
    }
    transport->receive_count++;
    *frame_len = 0U;
    return SENSOR_SAFE_TIMEOUT;
}

/*
 * 函数用途：构造满足端点静态配置门禁的最小测试值。
 * 调用场景：事务序号分配测试初始化总线固定槽。
 * 关键约束：该值只用于主机测试，不表示 Profile 生产准入。
 */
static SensorSafeEndpointConfig Test_MakeEndpointConfig(void)
{
    SensorSafeEndpointConfig config;

    (void)memset(&config, 0, sizeof(config));
    config.address = 0x10U;
    config.sensor_type = 0x04U;
    config.device_id = 1ULL;
    config.profile_key.sensor_type = config.sensor_type;
    config.profile_key.profile_id = 1U;
    config.profile_key.profile_version = 1U;
    config.profile_key.safety_function_id = 1U;
    config.profile_catalog_crc32 = 1UL;
    config.profile_config_crc32 = 2UL;
    config.safety_param_crc32 = 3UL;
    return config;
}

/*
 * 函数用途：构造已完成测试准入位的最小运行流契约。
 * 调用场景：Monitor 线序号和本地代次边界测试。
 * 关键约束：对象只存在于主机测试栈，不进入生产注册表。
 */
static SensorSafeProfileContract Test_MakeMonitorContract(void)
{
    SensorSafeProfileContract contract;

    (void)memset(&contract, 0, sizeof(contract));
    contract.key.sensor_type = 0x04U;
    contract.key.profile_id = 1U;
    contract.key.profile_version = 1U;
    contract.key.safety_function_id = 1U;
    contract.timing.min_inter_report_ms = 90U;
    contract.timing.max_inter_report_ms = 110U;
    contract.timing.first_report_timeout_ms = 50U;
    contract.timing.max_data_age_ms = 200U;
    contract.timing.bus_idle_guard_ms = 10U;
    contract.timing.stop_window_ms = 100U;
    contract.timing.silence_confirm_ms = 20U;
    contract.max_sample_counter_delta = 4UL;
    contract.profile_config_crc32 = 2UL;
    contract.admission_evidence = SENSOR_SAFE_ADMISSION_REQUIRED_MASK;
    contract.production_admitted = 1U;
    return contract;
}

/*
 * 函数用途：构造通过 Monitor 公共字段门禁的零负载运行帧。
 * 调用场景：测试线序号最后正常值、终止值和本地代次耗尽。
 * 关键约束：SOF、complete 和当前时间由各测试显式提供。
 */
static SensorSafeRuntimeReport Test_MakeRuntimeReport(uint32_t stream_seq,
                                                       uint32_t sample_counter)
{
    SensorSafeRuntimeReport report;

    (void)memset(&report, 0, sizeof(report));
    report.fields.src_id = 0x10U;
    report.fields.dst_id = SENSOR_SAFE_CPU2_ADDRESS;
    report.fields.profile_key.sensor_type = 0x04U;
    report.fields.profile_key.profile_id = 1U;
    report.fields.profile_key.profile_version = 1U;
    report.fields.profile_key.safety_function_id = 1U;
    report.fields.session_id = 1ULL;
    report.fields.stream_seq = stream_seq;
    report.fields.sample_counter = sample_counter;
    report.fields.data_age_ms = 1U;
    report.fields.profile_config_crc32 = 2UL;
    report.fields.safety_param_crc32 = 3UL;
    report.fields.safety_status = SENSOR_SAFE_STATUS_ALLOWED_MASK;
    report.frame_len = SENSOR_SAFE_RUNTIME_REPORT_MIN_FRAME_LEN;
    return report;
}

/*
 * 函数用途：按协议小端格式写入 32 位 CRC。
 * 调用场景：把已编码正常响应改造成 CRC 正确的全 1 序号陈旧响应。
 * 关键约束：调用方保证目标缓冲区至少有四个可写字节。
 */
static void Test_WriteU32Le(uint8_t *buffer, uint32_t value)
{
    buffer[0] = (uint8_t)(value & 0xFFU);
    buffer[1] = (uint8_t)((value >> 8U) & 0xFFU);
    buffer[2] = (uint8_t)((value >> 16U) & 0xFFU);
    buffer[3] = (uint8_t)((value >> 24U) & 0xFFU);
}

/*
 * 函数用途：发布 stream 或 sample 的最后正常值并留下可读的最后一份快照。
 * 调用场景：线序列自然耗尽的粘滞状态测试准备阶段。
 * 关键约束：调用方先初始化 Monitor；返回成功时 exhaustion pending 必须已经置位。
 */
static SensorSafeResult Test_PublishLastNormal(
    SensorSafeMonitorContext *monitor,
    const SensorSafeProfileContract *contract,
    uint8_t exhaust_stream)
{
    SensorSafeRuntimeReport report;
    SensorSafeResult result;

    result = SensorSafeMonitor_Arm(monitor, 0x10U, 1ULL, contract, 3UL,
                                   900ULL);
    if (result != SENSOR_SAFE_OK) {
        return result;
    }
    monitor->received_first_frame = 1U;
    monitor->last_sof_time_ms = 1000ULL;
    if (exhaust_stream != 0U) {
        monitor->last_stream_seq =
            SENSOR_SAFE_RUNTIME_SEQUENCE_MAX_NORMAL - 1UL;
        monitor->last_sample_counter = 1UL;
        report = Test_MakeRuntimeReport(
            SENSOR_SAFE_RUNTIME_SEQUENCE_MAX_NORMAL, 2UL);
    } else {
        monitor->last_stream_seq = 1UL;
        monitor->last_sample_counter =
            SENSOR_SAFE_RUNTIME_SEQUENCE_MAX_NORMAL - 1UL;
        report = Test_MakeRuntimeReport(
            2UL, SENSOR_SAFE_RUNTIME_SEQUENCE_MAX_NORMAL);
    }
    return SensorSafeMonitor_Publish(monitor, &report, SENSOR_SAFE_OK,
                                     1100ULL, 1105ULL, 1105ULL);
}

/*
 * 函数用途：验证最后正常线序列之后的回绕、到期和重武装均进入同一吸收态。
 * 调用场景：分别对 stream_seq 和 sample_counter 调用。
 * 关键约束：最后正常帧本身保持可发布，其后的任一状态推进都返回 SEQUENCE_EXHAUSTED。
 */
static int Test_LastNormalSequenceIsSticky(uint8_t exhaust_stream)
{
    SensorSafeMonitorContext base_monitor;
    SensorSafeMonitorContext wrap_monitor;
    SensorSafeMonitorContext tick_monitor;
    SensorSafeMonitorContext arm_monitor;
    SensorSafeProfileContract contract = Test_MakeMonitorContract();
    SensorSafeRuntimeReport report;

    SensorSafeMonitor_Init(&base_monitor);
    if ((Test_PublishLastNormal(&base_monitor, &contract, exhaust_stream) !=
         SENSOR_SAFE_OK) ||
        (base_monitor.sequence_exhaustion_pending == 0U) ||
        (base_monitor.valid == 0U)) {
        return 1;
    }
    wrap_monitor = base_monitor;
    tick_monitor = base_monitor;
    arm_monitor = base_monitor;

    report = (exhaust_stream != 0U) ?
             Test_MakeRuntimeReport(1UL, 3UL) :
             Test_MakeRuntimeReport(3UL, 1UL);
    if ((SensorSafeMonitor_Publish(&wrap_monitor, &report, SENSOR_SAFE_OK,
                                   1200ULL, 1205ULL, 1205ULL) !=
         SENSOR_SAFE_SEQUENCE_EXHAUSTED) ||
        (wrap_monitor.generation !=
         SENSOR_SAFE_MONITOR_GENERATION_TERMINAL) ||
        (wrap_monitor.invalid_reason != SENSOR_SAFE_SEQUENCE_EXHAUSTED) ||
        (wrap_monitor.valid != 0U)) {
        return 2;
    }
    if ((SensorSafeMonitor_Tick(&tick_monitor,
                                tick_monitor.snapshot_expire_time_ms) !=
         SENSOR_SAFE_SEQUENCE_EXHAUSTED) ||
        (tick_monitor.generation !=
         SENSOR_SAFE_MONITOR_GENERATION_TERMINAL) ||
        (tick_monitor.valid != 0U)) {
        return 3;
    }
    if ((SensorSafeMonitor_Invalidate(&arm_monitor,
                                      SENSOR_SAFE_SNAPSHOT_INVALID) !=
         SENSOR_SAFE_SEQUENCE_EXHAUSTED) ||
        (SensorSafeMonitor_Arm(&arm_monitor, 0x10U, 2ULL, &contract, 3UL,
                               1300ULL) != SENSOR_SAFE_SEQUENCE_EXHAUSTED) ||
        (arm_monitor.generation !=
         SENSOR_SAFE_MONITOR_GENERATION_TERMINAL) ||
        (arm_monitor.armed != 0U)) {
        return 4;
    }
    return 0;
}

/*
 * 函数用途：证明 65534 后的分配在发送前锁存且不发布输出或 pending。
 * 调用场景：主机测试入口第一阶段。
 * 关键约束：测试不通过重新初始化恢复已耗尽的上下文。
 */
static int Test_SequenceExhaustionLocksBus(void)
{
    SensorSafeBusContext bus;
    SensorSafeMonitorContext invalidation_monitor;
    SensorSafeEndpointConfig config = Test_MakeEndpointConfig();
    SensorSafeResult result;
    uint16_t transaction_seq = TEST_OUTPUT_SENTINEL;

    SensorSafeBus_Init(&bus);
    SensorSafeMonitor_Init(&invalidation_monitor);
    SensorSafeBus_BindInvalidator(&bus, Test_InvalidateMonitor,
                                  &invalidation_monitor);
    if (SensorSafeBus_ConfigureEndpoint(&bus, 0U, &config) !=
        SENSOR_SAFE_OK) {
        return 1;
    }

    bus.last_transaction_seq =
        (uint16_t)(SENSOR_SAFE_TRANSACTION_SEQ_MAX_NORMAL - 1U);
    result = SensorSafeBus_BeginTransaction(
        &bus, 0U, SENSOR_SAFE_CMD_HELLO, 0ULL, 1UL, 10ULL, 5UL,
        &transaction_seq);
    if ((result != SENSOR_SAFE_OK) ||
        (transaction_seq != SENSOR_SAFE_TRANSACTION_SEQ_MAX_NORMAL) ||
        (bus.last_transaction_seq !=
         SENSOR_SAFE_TRANSACTION_SEQ_MAX_NORMAL) ||
        (bus.pending.active == 0U)) {
        return 2;
    }
    SensorSafeBus_EndTransaction(&bus);

    transaction_seq = TEST_OUTPUT_SENTINEL;
    result = SensorSafeBus_BeginTransaction(
        &bus, 0U, SENSOR_SAFE_CMD_HELLO, 0ULL, 2UL, 20ULL, 5UL,
        &transaction_seq);
    if ((result != SENSOR_SAFE_BAD_TRANSACTION_SEQ) ||
        (transaction_seq != TEST_OUTPUT_SENTINEL) ||
        (bus.last_transaction_seq !=
         SENSOR_SAFE_TRANSACTION_SEQ_MAX_NORMAL) ||
        (bus.pending.active != 0U) ||
        (bus.state != SENSOR_SAFE_BUS_SAFE_LOCKED) ||
        (bus.last_failure != SENSOR_SAFE_BAD_TRANSACTION_SEQ) ||
        (invalidation_monitor.invalidate_count != 1UL) ||
        (invalidation_monitor.invalid_reason !=
         SENSOR_SAFE_BAD_TRANSACTION_SEQ)) {
        return 3;
    }

    result = SensorSafeBus_BeginTransaction(
        &bus, 0U, SENSOR_SAFE_CMD_HELLO, 0ULL, 3UL, 30ULL, 5UL,
        &transaction_seq);
    if ((result != SENSOR_SAFE_STATE_ERROR) ||
        (transaction_seq != TEST_OUTPUT_SENTINEL) ||
        (bus.pending.active != 0U) ||
        (bus.state != SENSOR_SAFE_BUS_SAFE_LOCKED) ||
        (invalidation_monitor.invalidate_count != 1UL)) {
        return 4;
    }
    return 0;
}

/*
 * 函数用途：证明客户端在事务序号耗尽时不会触发平台发送回调。
 * 调用场景：主机测试入口第二阶段。
 * 关键约束：锁存必须发生在编码和 transport 发送之前。
 */
static int Test_ClientDoesNotSendAfterExhaustion(void)
{
    SensorSafeBusContext bus;
    SensorSafeMonitorContext monitor;
    SensorSafeTransportContext transport;
    SensorSafeClientContext client;
    SensorSafeEndpointConfig config = Test_MakeEndpointConfig();
    SensorSafeTransportOps ops;
    TestTransport fake;

    (void)memset(&fake, 0, sizeof(fake));
    (void)memset(&ops, 0, sizeof(ops));
    ops.send = Test_Send;
    ops.receive = Test_Receive;
    ops.platform_context = &fake;

    SensorSafeBus_Init(&bus);
    SensorSafeMonitor_Init(&monitor);
    if ((SensorSafeBus_ConfigureEndpoint(&bus, 0U, &config) !=
         SENSOR_SAFE_OK) ||
        (SensorSafeTransport_Init(&transport, &ops) != SENSOR_SAFE_OK) ||
        (SensorSafeClient_Init(&client, &bus, &monitor, &transport) !=
         SENSOR_SAFE_OK)) {
        return 1;
    }
    bus.last_transaction_seq = SENSOR_SAFE_TRANSACTION_SEQ_MAX_NORMAL;
    if (SensorSafeClient_SendHello(&client, 0U, 1UL, 10ULL, 5UL) !=
        SENSOR_SAFE_BAD_TRANSACTION_SEQ) {
        return 2;
    }
    if ((fake.send_count != 0UL) || (transport.tx_count != 0UL) ||
        (client.send_count != 0UL) || (bus.pending.active != 0U) ||
        (bus.state != SENSOR_SAFE_BUS_SAFE_LOCKED) ||
        (transport.mode != SENSOR_SAFE_TRANSPORT_DISABLED)) {
        return 3;
    }
    return 0;
}

/*
 * 函数用途：验证 service 已绑定的 transport 发送门禁违规会立即锁存总线。
 * 调用场景：强类型 violation 回调回归测试。
 * 关键约束：违规帧不得二次到达平台，且必须禁用传输、清除 pending 并撤销快照。
 */
static int Test_ServiceTransportViolationLocksBus(void)
{
    SensorSafeServiceContext service;
    SensorSafeEndpointConfig config = Test_MakeEndpointConfig();
    SensorSafeTransportOps ops;
    TestTransport fake;
    SensorSafeResult result;

    (void)memset(&fake, 0, sizeof(fake));
    (void)memset(&ops, 0, sizeof(ops));
    ops.send = Test_Send;
    ops.receive = Test_Receive;
    ops.platform_context = &fake;
    if (SensorSafeService_Init(&service, &ops, &config, 1U) !=
        SENSOR_SAFE_OK) {
        return 1;
    }
    if ((SensorSafeService_Hello(&service, 0U, 1UL, 10ULL, 5UL) !=
         SENSOR_SAFE_OK) ||
        (fake.send_count != 1UL) ||
        (fake.last_frame_len == 0U) ||
        (service.bus.pending.active == 0U)) {
        return 2;
    }
    if (SensorSafeTransport_SetMode(
            &service.transport,
            SENSOR_SAFE_TRANSPORT_RUNTIME_REPORT_RX_ONLY) != SENSOR_SAFE_OK) {
        return 3;
    }
    result = SensorSafeTransport_Send(
        &service.transport, fake.last_frame, fake.last_frame_len);
    if ((result != SENSOR_SAFE_TX_BLOCKED) ||
        (fake.send_count != 1UL) ||
        (service.transport.mode != SENSOR_SAFE_TRANSPORT_DISABLED) ||
        (service.bus.state != SENSOR_SAFE_BUS_SAFE_LOCKED) ||
        (service.bus.last_failure != SENSOR_SAFE_TX_BLOCKED) ||
        (service.bus.pending.active != 0U) ||
        (service.monitor.invalid_reason != SENSOR_SAFE_TX_BLOCKED) ||
        (service.monitor.invalidate_count != 1UL)) {
        return 4;
    }
    result = SensorSafeService_Hello(&service, 0U, 2UL, 20ULL, 5UL);
    if ((result == SENSOR_SAFE_OK) || (fake.send_count != 1UL)) {
        return 5;
    }
    return 0;
}

/*
 * 函数用途：验证运行流全 1 序号拒绝和最后正常值可发布。
 * 调用场景：主机测试入口第三阶段。
 * 关键约束：同一流不得在最后正常值后回绕或接受全 1 值。
 */
static int Test_MonitorWireSequenceTerminal(void)
{
    SensorSafeMonitorContext stream_terminal_monitor;
    SensorSafeMonitorContext sample_terminal_monitor;
    SensorSafeProfileContract contract = Test_MakeMonitorContract();
    SensorSafeRuntimeReport report;
    int sticky_result;

    SensorSafeMonitor_Init(&stream_terminal_monitor);
    if (SensorSafeMonitor_Arm(&stream_terminal_monitor, 0x10U, 1ULL,
                              &contract, 3UL,
                              1000ULL) != SENSOR_SAFE_OK) {
        return 1;
    }
    report = Test_MakeRuntimeReport(SENSOR_SAFE_RUNTIME_SEQUENCE_TERMINAL,
                                    1UL);
    if ((SensorSafeMonitor_Publish(&stream_terminal_monitor, &report,
                                   SENSOR_SAFE_OK,
                                   1010ULL, 1015ULL, 1015ULL) !=
         SENSOR_SAFE_SEQUENCE_EXHAUSTED) ||
        (stream_terminal_monitor.generation !=
         SENSOR_SAFE_MONITOR_GENERATION_TERMINAL) ||
        (stream_terminal_monitor.invalid_reason !=
         SENSOR_SAFE_SEQUENCE_EXHAUSTED) ||
        (stream_terminal_monitor.valid != 0U) ||
        (SensorSafeMonitor_Arm(&stream_terminal_monitor, 0x10U, 2ULL,
                               &contract, 3UL, 1020ULL) !=
         SENSOR_SAFE_SEQUENCE_EXHAUSTED) ||
        (stream_terminal_monitor.armed != 0U)) {
        return 2;
    }

    SensorSafeMonitor_Init(&sample_terminal_monitor);
    if (SensorSafeMonitor_Arm(&sample_terminal_monitor, 0x10U, 1ULL,
                              &contract, 3UL,
                              1000ULL) != SENSOR_SAFE_OK) {
        return 3;
    }
    report = Test_MakeRuntimeReport(1UL,
                                    SENSOR_SAFE_RUNTIME_SEQUENCE_TERMINAL);
    if ((SensorSafeMonitor_Publish(&sample_terminal_monitor, &report,
                                   SENSOR_SAFE_OK,
                                   1010ULL, 1015ULL, 1015ULL) !=
         SENSOR_SAFE_SEQUENCE_EXHAUSTED) ||
        (sample_terminal_monitor.valid != 0U)) {
        return 4;
    }

    sticky_result = Test_LastNormalSequenceIsSticky(1U);
    if (sticky_result != 0) {
        return 5;
    }
    sticky_result = Test_LastNormalSequenceIsSticky(0U);
    if (sticky_result != 0) {
        return 6;
    }
    return 0;
}

/*
 * 函数用途：构造已经发布 stream 或 sample 最后正常值的活动 Service。
 * 调用场景：验证 STOP 与新 HELLO 不能清除线序列耗尽粘滞状态。
 * 关键约束：仅建立主机内存状态，不访问产品入口或 MCU 外设。
 */
static SensorSafeResult Test_InitLastNormalService(
    SensorSafeServiceContext *service,
    TestTransport *fake,
    const SensorSafeEndpointConfig *config,
    const SensorSafeProfileContract *contract,
    uint8_t exhaust_stream)
{
    SensorSafeTransportOps ops;
    SensorSafeResult result;

    (void)memset(&ops, 0, sizeof(ops));
    ops.send = Test_Send;
    ops.receive = Test_Receive;
    ops.platform_context = fake;
    result = SensorSafeService_Init(service, &ops, config, 1U);
    if (result != SENSOR_SAFE_OK) {
        return result;
    }
    result = Test_PublishLastNormal(
        &service->monitor, contract, exhaust_stream);
    if (result != SENSOR_SAFE_OK) {
        return result;
    }
    service->bus.state = SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY;
    service->bus.active_endpoint_index = 0U;
    service->bus.endpoints[0].session_id = 1ULL;
    service->last_frame_attempt_complete_ms = 1105ULL;
    return SensorSafeTransport_SetMode(
        &service->transport, SENSOR_SAFE_TRANSPORT_RUNTIME_REPORT_RX_ONLY);
}

/*
 * 函数用途：验证线端全 1 序列在 Service 层同步锁存且不能由新会话解除。
 * 调用场景：主机测试入口第八阶段。
 * 关键约束：同一次调用必须禁用传输；后续 HELLO 和直接 Arm 均不得发送或重开。
 */
static int Test_ServiceWireSequenceExhaustionContainment(void)
{
    SensorSafeServiceContext service;
    SensorSafeServiceContext boundary_service;
    SensorSafeServiceContext last_stream_service;
    SensorSafeServiceContext last_sample_service;
    SensorSafeEndpointConfig config = Test_MakeEndpointConfig();
    SensorSafeProfileContract contract = Test_MakeMonitorContract();
    SensorSafeTransportOps ops;
    SensorSafeRuntimeReportFields fields;
    TestTransport fake;
    uint8_t frame[SENSOR_SAFE_RUNTIME_REPORT_MAX_FRAME_LEN];
    size_t frame_len = 0U;
    uint32_t crc;
    SensorSafeResult result;

    (void)memset(&fake, 0, sizeof(fake));
    (void)memset(&ops, 0, sizeof(ops));
    ops.send = Test_Send;
    ops.receive = Test_Receive;
    ops.platform_context = &fake;
    if ((SensorSafeService_Init(&service, &ops, &config, 1U) !=
         SENSOR_SAFE_OK) ||
        (SensorSafeService_Init(&boundary_service, &ops, &config, 1U) !=
         SENSOR_SAFE_OK) ||
        (Test_InitLastNormalService(&last_stream_service, &fake, &config,
                                    &contract, 1U) != SENSOR_SAFE_OK) ||
        (Test_InitLastNormalService(&last_sample_service, &fake, &config,
                                    &contract, 0U) !=
         SENSOR_SAFE_OK)) {
        return 1;
    }

    service.bus.state = SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY;
    service.bus.active_endpoint_index = 0U;
    service.bus.endpoints[0].session_id = 1ULL;
    service.monitor.contract = &contract;
    service.monitor.expected_session_id = 1ULL;
    service.monitor.expected_source_address = config.address;
    service.monitor.armed = 1U;
    service.monitor.valid = 1U;
    service.monitor.invalid_reason = SENSOR_SAFE_OK;
    if (SensorSafeTransport_SetMode(
            &service.transport,
            SENSOR_SAFE_TRANSPORT_RUNTIME_REPORT_RX_ONLY) != SENSOR_SAFE_OK) {
        return 2;
    }

    (void)memset(&fields, 0, sizeof(fields));
    fields.src_id = config.address;
    fields.dst_id = SENSOR_SAFE_CPU2_ADDRESS;
    fields.profile_key = config.profile_key;
    fields.session_id = 1ULL;
    fields.stream_seq = 1UL;
    fields.sample_counter = 1UL;
    fields.data_age_ms = 1U;
    fields.profile_config_crc32 = config.profile_config_crc32;
    fields.safety_param_crc32 = config.safety_param_crc32;
    fields.safety_status = SENSOR_SAFE_STATUS_ALLOWED_MASK;
    if (SensorSafeFrame_EncodeRuntimeReport(
            &fields, frame, sizeof(frame), &frame_len) != SENSOR_SAFE_OK) {
        return 3;
    }
    Test_WriteU32Le(&frame[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_STREAM_SEQ],
                    SENSOR_SAFE_RUNTIME_SEQUENCE_TERMINAL);
    crc = SensorSafeCrc32c_Calculate(
        &frame[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_FRAME_TYPE],
        frame_len - 2U - SENSOR_SAFE_CRC_LEN);
    Test_WriteU32Le(&frame[frame_len - SENSOR_SAFE_CRC_LEN], crc);

    result = SensorSafeService_HandleRuntimeReport(
        &service, frame, frame_len, 1010ULL, 1015ULL, 1015ULL);
    if ((result != SENSOR_SAFE_SEQUENCE_EXHAUSTED) ||
        (service.bus.state != SENSOR_SAFE_BUS_SAFE_LOCKED) ||
        (service.bus.last_failure != SENSOR_SAFE_SEQUENCE_EXHAUSTED) ||
        (service.transport.mode != SENSOR_SAFE_TRANSPORT_DISABLED) ||
        (service.monitor.generation !=
         SENSOR_SAFE_MONITOR_GENERATION_TERMINAL) ||
        (service.monitor.invalid_reason != SENSOR_SAFE_SEQUENCE_EXHAUSTED) ||
        (service.monitor.armed != 0U) || (service.monitor.valid != 0U)) {
        return 4;
    }
    if ((SensorSafeService_Hello(&service, 0U, 2UL, 1020ULL, 10UL) !=
         SENSOR_SAFE_STATE_ERROR) ||
        (fake.send_count != 0UL) ||
        (service.bus.state != SENSOR_SAFE_BUS_SAFE_LOCKED) ||
        (service.transport.mode != SENSOR_SAFE_TRANSPORT_DISABLED)) {
        return 5;
    }
    if ((SensorSafeMonitor_Arm(&service.monitor, config.address, 2ULL,
                               &contract, config.safety_param_crc32,
                               1030ULL) != SENSOR_SAFE_SEQUENCE_EXHAUSTED) ||
        (service.monitor.generation !=
         SENSOR_SAFE_MONITOR_GENERATION_TERMINAL) ||
        (service.monitor.armed != 0U)) {
        return 6;
    }

    boundary_service.bus.state = SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY;
    boundary_service.bus.active_endpoint_index = 0U;
    boundary_service.bus.endpoints[0].session_id = 1ULL;
    boundary_service.monitor.contract = &contract;
    boundary_service.monitor.generation =
        SENSOR_SAFE_MONITOR_GENERATION_MAX_NORMAL;
    boundary_service.monitor.armed = 1U;
    boundary_service.monitor.valid = 1U;
    boundary_service.monitor.invalid_reason = SENSOR_SAFE_OK;
    (void)SensorSafeTransport_SetMode(
        &boundary_service.transport,
        SENSOR_SAFE_TRANSPORT_RUNTIME_REPORT_RX_ONLY);
    result = SensorSafeService_HandleRuntimeReport(
        &boundary_service, frame, frame_len, 1040ULL, 1045ULL, 1045ULL);
    if ((result != SENSOR_SAFE_MONITOR_GENERATION_EXHAUSTED) ||
        (boundary_service.bus.state != SENSOR_SAFE_BUS_SAFE_LOCKED) ||
        (boundary_service.bus.last_failure !=
         SENSOR_SAFE_MONITOR_GENERATION_EXHAUSTED) ||
        (boundary_service.transport.mode != SENSOR_SAFE_TRANSPORT_DISABLED) ||
        (boundary_service.monitor.generation !=
         SENSOR_SAFE_MONITOR_GENERATION_TERMINAL) ||
        (boundary_service.monitor.invalid_reason !=
         SENSOR_SAFE_MONITOR_GENERATION_EXHAUSTED)) {
        return 7;
    }

    result = SensorSafeService_Stop(&last_stream_service, 1120ULL, 10UL);
    if ((result != SENSOR_SAFE_SEQUENCE_EXHAUSTED) ||
        (last_stream_service.bus.state != SENSOR_SAFE_BUS_SAFE_LOCKED) ||
        (last_stream_service.transport.mode !=
         SENSOR_SAFE_TRANSPORT_DISABLED) ||
        (last_stream_service.client.send_count != 0UL) ||
        (SensorSafeService_Hello(&last_stream_service, 0U, 2UL,
                                 1130ULL, 10UL) != SENSOR_SAFE_STATE_ERROR) ||
        (SensorSafeMonitor_Arm(&last_stream_service.monitor, config.address,
                               2ULL, &contract, config.safety_param_crc32,
                               1140ULL) != SENSOR_SAFE_SEQUENCE_EXHAUSTED)) {
        return 8;
    }
    result = SensorSafeService_Stop(&last_sample_service, 1120ULL, 10UL);
    if ((result != SENSOR_SAFE_SEQUENCE_EXHAUSTED) ||
        (last_sample_service.bus.state != SENSOR_SAFE_BUS_SAFE_LOCKED) ||
        (last_sample_service.transport.mode !=
         SENSOR_SAFE_TRANSPORT_DISABLED) ||
        (last_sample_service.client.send_count != 0UL) ||
        (SensorSafeService_Hello(&last_sample_service, 0U, 2UL,
                                 1130ULL, 10UL) != SENSOR_SAFE_STATE_ERROR) ||
        (SensorSafeMonitor_Arm(&last_sample_service.monitor, config.address,
                               2ULL, &contract, config.safety_param_crc32,
                               1140ULL) != SENSOR_SAFE_SEQUENCE_EXHAUSTED) ||
        (fake.send_count != 0UL)) {
        return 9;
    }
    return 0;
}

/*
 * 函数用途：验证本地 Monitor 代次只从最后普通值进入终止失效值。
 * 调用场景：主机测试入口第四阶段。
 * 关键约束：终止代次不签正常快照，Invalidate 和 Arm 均不能使其回绕或重开。
 */
static int Test_MonitorGenerationTerminal(void)
{
    SensorSafeMonitorContext monitor;
    SensorSafeMonitorContext arm_boundary_monitor;
    SensorSafeMonitorContext slot_terminal_monitor;
    SensorSafeMonitorContext slot_invalid_monitor;
    SensorSafeProfileContract contract = Test_MakeMonitorContract();
    SensorSafeRuntimeReport report = Test_MakeRuntimeReport(1UL, 1UL);
    SensorSafeSnapshot snapshot;
    SensorSafeSnapshot zero_snapshot;

    SensorSafeMonitor_Init(&monitor);
    if (SensorSafeMonitor_Arm(&monitor, 0x10U, 1ULL, &contract, 3UL,
                              1000ULL) != SENSOR_SAFE_OK) {
        return 1;
    }
    monitor.generation = SENSOR_SAFE_MONITOR_GENERATION_MAX_NORMAL - 1UL;
    if ((SensorSafeMonitor_Publish(&monitor, &report, SENSOR_SAFE_OK,
                                   1010ULL, 1015ULL, 1015ULL) !=
         SENSOR_SAFE_OK) ||
        (monitor.generation != SENSOR_SAFE_MONITOR_GENERATION_MAX_NORMAL) ||
        (monitor.slots[monitor.active_slot].generation !=
         SENSOR_SAFE_MONITOR_GENERATION_MAX_NORMAL)) {
        return 2;
    }

    report = Test_MakeRuntimeReport(2UL, 2UL);
    if ((SensorSafeMonitor_Publish(&monitor, &report, SENSOR_SAFE_OK,
                                   1110ULL, 1115ULL, 1115ULL) !=
         SENSOR_SAFE_MONITOR_GENERATION_EXHAUSTED) ||
        (monitor.generation != SENSOR_SAFE_MONITOR_GENERATION_TERMINAL) ||
        (monitor.valid != 0U) || (monitor.armed != 0U) ||
        (monitor.invalid_reason !=
         SENSOR_SAFE_MONITOR_GENERATION_EXHAUSTED)) {
        return 3;
    }
    if ((SensorSafeMonitor_Publish(&monitor, &report, SENSOR_SAFE_OK,
                                   1210ULL, 1215ULL, 1215ULL) !=
         SENSOR_SAFE_MONITOR_GENERATION_EXHAUSTED) ||
        (monitor.generation != SENSOR_SAFE_MONITOR_GENERATION_TERMINAL) ||
        (monitor.valid != 0U) || (monitor.armed != 0U)) {
        return 4;
    }
    (void)SensorSafeMonitor_Invalidate(&monitor, SENSOR_SAFE_BAD_SEQUENCE);
    if ((monitor.generation != SENSOR_SAFE_MONITOR_GENERATION_TERMINAL) ||
        (monitor.invalid_reason !=
         SENSOR_SAFE_MONITOR_GENERATION_EXHAUSTED)) {
        return 5;
    }
    if ((SensorSafeMonitor_Arm(&monitor, 0x10U, 2ULL, &contract, 3UL,
                               2000ULL) !=
         SENSOR_SAFE_MONITOR_GENERATION_EXHAUSTED) ||
        (monitor.generation != SENSOR_SAFE_MONITOR_GENERATION_TERMINAL) ||
        (monitor.armed != 0U)) {
        return 6;
    }

    SensorSafeMonitor_Init(&arm_boundary_monitor);
    arm_boundary_monitor.generation =
        SENSOR_SAFE_MONITOR_GENERATION_MAX_NORMAL - 1UL;
    if ((SensorSafeMonitor_Arm(&arm_boundary_monitor, 0x10U, 3ULL,
                               &contract, 3UL, 3000ULL) !=
         SENSOR_SAFE_MONITOR_GENERATION_EXHAUSTED) ||
        (arm_boundary_monitor.generation !=
         SENSOR_SAFE_MONITOR_GENERATION_TERMINAL) ||
        (arm_boundary_monitor.invalid_reason !=
         SENSOR_SAFE_MONITOR_GENERATION_EXHAUSTED) ||
        (arm_boundary_monitor.armed != 0U)) {
        return 7;
    }

    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    (void)memset(&zero_snapshot, 0, sizeof(zero_snapshot));
    arm_boundary_monitor.invalid_reason = SENSOR_SAFE_BAD_SEQUENCE;
    if ((SensorSafeMonitor_Read(&arm_boundary_monitor, 3500ULL, &snapshot) !=
         SENSOR_SAFE_MONITOR_GENERATION_EXHAUSTED) ||
        (memcmp(&snapshot, &zero_snapshot, sizeof(snapshot)) != 0) ||
        (arm_boundary_monitor.generation !=
         SENSOR_SAFE_MONITOR_GENERATION_TERMINAL)) {
        return 8;
    }

    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    arm_boundary_monitor.valid = 1U;
    arm_boundary_monitor.armed = 1U;
    arm_boundary_monitor.invalid_reason = SENSOR_SAFE_OK;
    arm_boundary_monitor.snapshot_expire_time_ms = 4000ULL;
    arm_boundary_monitor.slots[0].generation =
        SENSOR_SAFE_MONITOR_GENERATION_TERMINAL;
    arm_boundary_monitor.active_slot = 0U;
    if ((SensorSafeMonitor_Read(&arm_boundary_monitor, 3500ULL, &snapshot) !=
         SENSOR_SAFE_MONITOR_GENERATION_EXHAUSTED) ||
        (memcmp(&snapshot, &zero_snapshot, sizeof(snapshot)) != 0) ||
        (arm_boundary_monitor.generation !=
         SENSOR_SAFE_MONITOR_GENERATION_TERMINAL) ||
        (arm_boundary_monitor.valid != 0U)) {
        return 9;
    }

    arm_boundary_monitor.generation = SENSOR_SAFE_MONITOR_GENERATION_INVALID;
    arm_boundary_monitor.valid = 1U;
    arm_boundary_monitor.armed = 1U;
    arm_boundary_monitor.invalid_reason = SENSOR_SAFE_OK;
    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    if ((SensorSafeMonitor_Read(&arm_boundary_monitor, 3500ULL, &snapshot) !=
         SENSOR_SAFE_MONITOR_GENERATION_EXHAUSTED) ||
        (memcmp(&snapshot, &zero_snapshot, sizeof(snapshot)) != 0) ||
        (arm_boundary_monitor.generation !=
         SENSOR_SAFE_MONITOR_GENERATION_TERMINAL) ||
        (arm_boundary_monitor.valid != 0U)) {
        return 10;
    }

    SensorSafeMonitor_Init(&slot_terminal_monitor);
    slot_terminal_monitor.contract = &contract;
    slot_terminal_monitor.generation = 1UL;
    slot_terminal_monitor.valid = 1U;
    slot_terminal_monitor.armed = 1U;
    slot_terminal_monitor.invalid_reason = SENSOR_SAFE_OK;
    slot_terminal_monitor.snapshot_expire_time_ms = 4000ULL;
    slot_terminal_monitor.slots[0].generation =
        SENSOR_SAFE_MONITOR_GENERATION_TERMINAL;
    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    if ((SensorSafeMonitor_Read(&slot_terminal_monitor, 3500ULL, &snapshot) !=
         SENSOR_SAFE_MONITOR_GENERATION_EXHAUSTED) ||
        (memcmp(&snapshot, &zero_snapshot, sizeof(snapshot)) != 0) ||
        (slot_terminal_monitor.generation !=
         SENSOR_SAFE_MONITOR_GENERATION_TERMINAL) ||
        (slot_terminal_monitor.valid != 0U)) {
        return 11;
    }
    if (SensorSafeMonitor_Arm(&slot_terminal_monitor, 0x10U, 4ULL,
                              &contract, 3UL, 4000ULL) !=
        SENSOR_SAFE_MONITOR_GENERATION_EXHAUSTED) {
        return 12;
    }

    SensorSafeMonitor_Init(&slot_invalid_monitor);
    slot_invalid_monitor.contract = &contract;
    slot_invalid_monitor.generation = 1UL;
    slot_invalid_monitor.valid = 1U;
    slot_invalid_monitor.armed = 1U;
    slot_invalid_monitor.invalid_reason = SENSOR_SAFE_OK;
    slot_invalid_monitor.snapshot_expire_time_ms = 4000ULL;
    slot_invalid_monitor.slots[0].generation =
        SENSOR_SAFE_MONITOR_GENERATION_INVALID;
    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    if ((SensorSafeMonitor_Read(&slot_invalid_monitor, 3500ULL, &snapshot) !=
         SENSOR_SAFE_MONITOR_GENERATION_EXHAUSTED) ||
        (memcmp(&snapshot, &zero_snapshot, sizeof(snapshot)) != 0) ||
        (slot_invalid_monitor.generation !=
         SENSOR_SAFE_MONITOR_GENERATION_TERMINAL) ||
        (slot_invalid_monitor.valid != 0U)) {
        return 13;
    }
    return 0;
}

/*
 * 函数用途：证明控制帧编码和解码均拒绝全 1 事务序号。
 * 调用场景：主机测试入口第五阶段。
 * 关键约束：解码向量保持 CRC 正确，拒绝原因只能来自序号语义。
 */
static int Test_TerminalSequenceFrameIsRejected(void)
{
    SensorSafeControlFields fields;
    SensorSafeControlFrame decoded;
    SensorSafeControlFrame untouched;
    SensorSafeRuntimeReport decoded_runtime;
    SensorSafeRuntimeReport untouched_runtime;
    SensorSafeRuntimeReportFields runtime_fields;
    uint8_t frame[SENSOR_SAFE_CTRL_MAX_FRAME_LEN];
    size_t frame_len = TEST_OUTPUT_SENTINEL;
    uint32_t crc;

    (void)memset(&fields, 0, sizeof(fields));
    fields.frame_type = SENSOR_SAFE_CTRL_RSP_FRAME_TYPE;
    fields.src_id = 0x10U;
    fields.dst_id = SENSOR_SAFE_CPU2_ADDRESS;
    fields.command = (uint8_t)SENSOR_SAFE_CMD_STOP_STREAM;
    fields.transaction_seq = SENSOR_SAFE_TRANSACTION_SEQ_MAX_NORMAL;
    fields.result_code = (uint8_t)SENSOR_SAFE_WIRE_OK;
    fields.session_id = 1ULL;
    if (SensorSafeFrame_EncodeControl(&fields, frame, sizeof(frame),
                                      &frame_len) != SENSOR_SAFE_OK) {
        return 1;
    }

    fields.transaction_seq = SENSOR_SAFE_TRANSACTION_SEQ_TERMINAL;
    frame_len = TEST_OUTPUT_SENTINEL;
    if ((SensorSafeFrame_EncodeControl(&fields, frame, sizeof(frame),
                                       &frame_len) !=
         SENSOR_SAFE_BAD_TRANSACTION_SEQ) ||
        (frame_len != TEST_OUTPUT_SENTINEL)) {
        return 2;
    }

    fields.transaction_seq = SENSOR_SAFE_TRANSACTION_SEQ_MAX_NORMAL;
    if (SensorSafeFrame_EncodeControl(&fields, frame, sizeof(frame),
                                      &frame_len) != SENSOR_SAFE_OK) {
        return 3;
    }
    frame[SENSOR_SAFE_CTRL_OFFSET_TRANSACTION_SEQ] = 0xFFU;
    frame[SENSOR_SAFE_CTRL_OFFSET_TRANSACTION_SEQ + 1U] = 0xFFU;
    crc = SensorSafeCrc32c_Calculate(
        &frame[SENSOR_SAFE_CTRL_OFFSET_FRAME_TYPE],
        frame_len - 2U - SENSOR_SAFE_CRC_LEN);
    Test_WriteU32Le(&frame[frame_len - SENSOR_SAFE_CRC_LEN], crc);

    (void)memset(&decoded, 0xA5, sizeof(decoded));
    untouched = decoded;
    if ((SensorSafeFrame_DecodeControl(frame, frame_len, &decoded) !=
         SENSOR_SAFE_BAD_TRANSACTION_SEQ) ||
        (memcmp(&decoded, &untouched, sizeof(decoded)) != 0)) {
        return 4;
    }

    (void)memset(&runtime_fields, 0, sizeof(runtime_fields));
    runtime_fields.src_id = 0x10U;
    runtime_fields.dst_id = SENSOR_SAFE_CPU2_ADDRESS;
    runtime_fields.profile_key.sensor_type = 0x04U;
    runtime_fields.profile_key.profile_id = 1U;
    runtime_fields.profile_key.profile_version = 1U;
    runtime_fields.profile_key.safety_function_id = 1U;
    runtime_fields.session_id = 1ULL;
    runtime_fields.data_age_ms = 1U;
    runtime_fields.profile_config_crc32 = 2UL;
    runtime_fields.safety_param_crc32 = 3UL;
    runtime_fields.safety_status = SENSOR_SAFE_STATUS_ALLOWED_MASK;
    runtime_fields.stream_seq = SENSOR_SAFE_RUNTIME_SEQUENCE_TERMINAL;
    runtime_fields.sample_counter = 1UL;
    if (SensorSafeFrame_EncodeRuntimeReport(&runtime_fields, frame,
                                            sizeof(frame), &frame_len) !=
        SENSOR_SAFE_SEQUENCE_EXHAUSTED) {
        return 5;
    }
    runtime_fields.stream_seq = 1UL;
    runtime_fields.sample_counter = SENSOR_SAFE_RUNTIME_SEQUENCE_TERMINAL;
    if (SensorSafeFrame_EncodeRuntimeReport(&runtime_fields, frame,
                                            sizeof(frame), &frame_len) !=
        SENSOR_SAFE_SEQUENCE_EXHAUSTED) {
        return 6;
    }

    runtime_fields.sample_counter = 1UL;
    if (SensorSafeFrame_EncodeRuntimeReport(&runtime_fields, frame,
                                            sizeof(frame), &frame_len) !=
        SENSOR_SAFE_OK) {
        return 7;
    }
    Test_WriteU32Le(&frame[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_STREAM_SEQ],
                    SENSOR_SAFE_RUNTIME_SEQUENCE_TERMINAL);
    crc = SensorSafeCrc32c_Calculate(
        &frame[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_FRAME_TYPE],
        frame_len - 2U - SENSOR_SAFE_CRC_LEN);
    Test_WriteU32Le(&frame[frame_len - SENSOR_SAFE_CRC_LEN], crc);
    (void)memset(&decoded_runtime, 0xA5, sizeof(decoded_runtime));
    untouched_runtime = decoded_runtime;
    if ((SensorSafeFrame_DecodeRuntimeReport(frame, frame_len,
                                             &decoded_runtime) !=
         SENSOR_SAFE_SEQUENCE_EXHAUSTED) ||
        (memcmp(&decoded_runtime, &untouched_runtime,
                sizeof(decoded_runtime)) != 0)) {
        return 8;
    }

    Test_WriteU32Le(&frame[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_STREAM_SEQ], 1UL);
    Test_WriteU32Le(&frame[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_SAMPLE_COUNTER],
                    SENSOR_SAFE_RUNTIME_SEQUENCE_TERMINAL);
    crc = SensorSafeCrc32c_Calculate(
        &frame[SENSOR_SAFE_RUNTIME_REPORT_OFFSET_FRAME_TYPE],
        frame_len - 2U - SENSOR_SAFE_CRC_LEN);
    Test_WriteU32Le(&frame[frame_len - SENSOR_SAFE_CRC_LEN], crc);
    if ((SensorSafeFrame_DecodeRuntimeReport(frame, frame_len,
                                             &decoded_runtime) !=
         SENSOR_SAFE_SEQUENCE_EXHAUSTED) ||
        (memcmp(&decoded_runtime, &untouched_runtime,
                sizeof(decoded_runtime)) != 0)) {
        return 9;
    }
    return 0;
}

/*
 * 函数用途：验证完整 Service 失败路径只推进一次代次并锁存本地耗尽。
 * 调用场景：主机测试入口第六阶段。
 * 关键约束：Monitor 已失效时 Bus 回调不得重复推进，同步耗尽必须禁用传输。
 */
static int Test_ServiceGenerationFailureContainment(void)
{
    SensorSafeServiceContext service;
    SensorSafeServiceContext exhausted_service;
    SensorSafeServiceContext tick_exhausted_service;
    SensorSafeServiceContext tick_wire_service;
    SensorSafeEndpointConfig config = Test_MakeEndpointConfig();
    SensorSafeProfileContract contract = Test_MakeMonitorContract();
    SensorSafeTransportOps ops;
    SensorSafeRuntimeReportFields fields;
    TestTransport fake;
    uint8_t frame[SENSOR_SAFE_RUNTIME_REPORT_MAX_FRAME_LEN];
    size_t frame_len = 0U;
    SensorSafeResult result;

    (void)memset(&fake, 0, sizeof(fake));
    (void)memset(&ops, 0, sizeof(ops));
    ops.send = Test_Send;
    ops.receive = Test_Receive;
    ops.platform_context = &fake;
    if ((SensorSafeService_Init(&service, &ops, &config, 1U) !=
         SENSOR_SAFE_OK) ||
        (SensorSafeService_Init(&exhausted_service, &ops, &config, 1U) !=
         SENSOR_SAFE_OK) ||
        (SensorSafeService_Init(&tick_exhausted_service, &ops, &config, 1U) !=
         SENSOR_SAFE_OK) ||
        (SensorSafeService_Init(&tick_wire_service, &ops, &config, 1U) !=
         SENSOR_SAFE_OK)) {
        return 1;
    }

    (void)memset(&fields, 0, sizeof(fields));
    fields.src_id = config.address;
    fields.dst_id = SENSOR_SAFE_CPU2_ADDRESS;
    fields.profile_key = config.profile_key;
    fields.session_id = 1ULL;
    fields.stream_seq = 1UL;
    fields.sample_counter = 1UL;
    fields.data_age_ms = 1U;
    fields.profile_config_crc32 = config.profile_config_crc32;
    fields.safety_param_crc32 = config.safety_param_crc32;
    fields.safety_status = SENSOR_SAFE_STATUS_ALLOWED_MASK;
    if (SensorSafeFrame_EncodeRuntimeReport(&fields, frame, sizeof(frame),
                                            &frame_len) != SENSOR_SAFE_OK) {
        return 2;
    }

    service.bus.state = SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY;
    service.bus.active_endpoint_index = 0U;
    service.monitor.contract = &contract;
    service.monitor.generation =
        SENSOR_SAFE_MONITOR_GENERATION_MAX_NORMAL - 2UL;
    service.monitor.armed = 1U;
    service.monitor.valid = 1U;
    service.monitor.invalid_reason = SENSOR_SAFE_OK;
    (void)SensorSafeTransport_SetMode(
        &service.transport, SENSOR_SAFE_TRANSPORT_RUNTIME_REPORT_RX_ONLY);
    result = SensorSafeService_HandleRuntimeReport(
        &service, frame, frame_len, 1010ULL, 1015ULL, 1015ULL);
    if ((result == SENSOR_SAFE_OK) ||
        (service.monitor.generation !=
         (SENSOR_SAFE_MONITOR_GENERATION_MAX_NORMAL - 1UL)) ||
        (service.monitor.invalidate_count != 1UL) ||
        (service.monitor.invalid_reason != result) ||
        (service.bus.state != SENSOR_SAFE_BUS_ENDPOINT_RECOVERING)) {
        return 3;
    }

    exhausted_service.bus.state = SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY;
    exhausted_service.bus.active_endpoint_index = 0U;
    exhausted_service.monitor.contract = &contract;
    exhausted_service.monitor.generation =
        SENSOR_SAFE_MONITOR_GENERATION_MAX_NORMAL;
    exhausted_service.monitor.armed = 1U;
    exhausted_service.monitor.valid = 1U;
    exhausted_service.monitor.invalid_reason = SENSOR_SAFE_OK;
    (void)SensorSafeTransport_SetMode(
        &exhausted_service.transport,
        SENSOR_SAFE_TRANSPORT_RUNTIME_REPORT_RX_ONLY);
    result = SensorSafeService_HandleRuntimeReport(
        &exhausted_service, frame, frame_len,
        1010ULL, 1015ULL, 1015ULL);
    if ((result != SENSOR_SAFE_MONITOR_GENERATION_EXHAUSTED) ||
        (exhausted_service.monitor.generation !=
         SENSOR_SAFE_MONITOR_GENERATION_TERMINAL) ||
        (exhausted_service.monitor.invalidate_count != 1UL) ||
        (exhausted_service.bus.state != SENSOR_SAFE_BUS_SAFE_LOCKED) ||
        (exhausted_service.transport.mode != SENSOR_SAFE_TRANSPORT_DISABLED)) {
        return 4;
    }

    tick_exhausted_service.monitor.generation =
        SENSOR_SAFE_MONITOR_GENERATION_TERMINAL;
    tick_exhausted_service.monitor.invalid_reason = SENSOR_SAFE_OK;
    result = SensorSafeService_Tick(&tick_exhausted_service, 1020ULL);
    if ((result != SENSOR_SAFE_MONITOR_GENERATION_EXHAUSTED) ||
        (tick_exhausted_service.bus.state !=
         SENSOR_SAFE_BUS_SAFE_LOCKED) ||
        (tick_exhausted_service.transport.mode !=
         SENSOR_SAFE_TRANSPORT_DISABLED)) {
        return 5;
    }

    tick_wire_service.monitor.generation =
        SENSOR_SAFE_MONITOR_GENERATION_TERMINAL;
    tick_wire_service.monitor.invalid_reason =
        SENSOR_SAFE_SEQUENCE_EXHAUSTED;
    result = SensorSafeService_Tick(&tick_wire_service, 1030ULL);
    if ((result != SENSOR_SAFE_SEQUENCE_EXHAUSTED) ||
        (tick_wire_service.bus.state != SENSOR_SAFE_BUS_SAFE_LOCKED) ||
        (tick_wire_service.bus.last_failure !=
         SENSOR_SAFE_SEQUENCE_EXHAUSTED) ||
        (tick_wire_service.transport.mode !=
         SENSOR_SAFE_TRANSPORT_DISABLED) ||
        (SensorSafeService_Hello(&tick_wire_service, 0U, 2UL,
                                 1040ULL, 10UL) != SENSOR_SAFE_STATE_ERROR) ||
        (fake.send_count != 0UL)) {
        return 6;
    }
    return 0;
}

/*
 * 函数用途：构造处于唯一活动流且本地代次位于最后正常值的服务上下文。
 * 调用场景：验证退出、坏帧和读取失效能够在同一次调用内升级为安全锁存。
 * 关键约束：仅设置主机测试所需内存状态，不调用产品入口或外设。
 */
static SensorSafeResult Test_InitActiveTerminalBoundaryService(
    SensorSafeServiceContext *service,
    TestTransport *fake,
    const SensorSafeEndpointConfig *config,
    const SensorSafeProfileContract *contract)
{
    SensorSafeTransportOps ops;
    SensorSafeResult result;

    (void)memset(&ops, 0, sizeof(ops));
    ops.send = Test_Send;
    ops.receive = Test_Receive;
    ops.platform_context = fake;
    result = SensorSafeService_Init(service, &ops, config, 1U);
    if (result != SENSOR_SAFE_OK) {
        return result;
    }
    service->bus.state = SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY;
    service->bus.active_endpoint_index = 0U;
    service->bus.endpoints[0].session_id = 1ULL;
    service->monitor.contract = contract;
    service->monitor.generation = SENSOR_SAFE_MONITOR_GENERATION_MAX_NORMAL;
    service->monitor.armed = 1U;
    service->monitor.valid = 1U;
    service->monitor.invalid_reason = SENSOR_SAFE_OK;
    service->last_frame_attempt_complete_ms = 1000ULL;
    return SensorSafeTransport_SetMode(
        &service->transport, SENSOR_SAFE_TRANSPORT_RUNTIME_REPORT_RX_ONLY);
}

/*
 * 函数用途：验证 Monitor 在 Bus、读取和 client Tick 内跨越终点时立即锁存并禁发。
 * 调用场景：主机测试入口第七阶段。
 * 关键约束：STOP 路径必须在建立 pending 和调用发送回调之前终止。
 */
static int Test_ImmediateGenerationExhaustionContainment(void)
{
    SensorSafeServiceContext stop_service;
    SensorSafeServiceContext decode_service;
    SensorSafeServiceContext read_service;
    SensorSafeServiceContext tick_service;
    SensorSafeEndpointConfig config = Test_MakeEndpointConfig();
    SensorSafeProfileContract contract = Test_MakeMonitorContract();
    SensorSafeSnapshot snapshot;
    SensorSafeSnapshot zero_snapshot;
    TestTransport fake;
    uint8_t invalid_frame[1] = {0U};
    SensorSafeResult result;

    (void)memset(&fake, 0, sizeof(fake));
    if (Test_InitActiveTerminalBoundaryService(
            &stop_service, &fake, &config, &contract) != SENSOR_SAFE_OK) {
        return 1;
    }
    result = SensorSafeService_Stop(&stop_service, 1020ULL, 20UL);
    if ((result != SENSOR_SAFE_MONITOR_GENERATION_EXHAUSTED) ||
        (fake.send_count != 0UL) ||
        (stop_service.client.send_count != 0UL) ||
        (stop_service.bus.pending.active != 0U) ||
        (stop_service.bus.state != SENSOR_SAFE_BUS_SAFE_LOCKED) ||
        (stop_service.bus.active_endpoint_index != SENSOR_SAFE_ENDPOINT_NONE) ||
        (stop_service.transport.mode != SENSOR_SAFE_TRANSPORT_DISABLED)) {
        return 2;
    }

    if (Test_InitActiveTerminalBoundaryService(
            &decode_service, &fake, &config, &contract) != SENSOR_SAFE_OK) {
        return 3;
    }
    result = SensorSafeService_HandleRuntimeReport(
        &decode_service, invalid_frame, sizeof(invalid_frame),
        1030ULL, 1031ULL, 1031ULL);
    if ((result != SENSOR_SAFE_MONITOR_GENERATION_EXHAUSTED) ||
        (decode_service.bus.state != SENSOR_SAFE_BUS_SAFE_LOCKED) ||
        (decode_service.transport.mode != SENSOR_SAFE_TRANSPORT_DISABLED)) {
        return 4;
    }

    if (Test_InitActiveTerminalBoundaryService(
            &read_service, &fake, &config, &contract) != SENSOR_SAFE_OK) {
        return 5;
    }
    read_service.monitor.snapshot_expire_time_ms = 1040ULL;
    (void)memset(&snapshot, 0xA5, sizeof(snapshot));
    (void)memset(&zero_snapshot, 0, sizeof(zero_snapshot));
    result = SensorSafeService_ReadSnapshot(
        &read_service, 1040ULL, &snapshot);
    if ((result != SENSOR_SAFE_MONITOR_GENERATION_EXHAUSTED) ||
        (memcmp(&snapshot, &zero_snapshot, sizeof(snapshot)) != 0) ||
        (read_service.bus.state != SENSOR_SAFE_BUS_SAFE_LOCKED) ||
        (read_service.transport.mode != SENSOR_SAFE_TRANSPORT_DISABLED)) {
        return 6;
    }

    if (Test_InitActiveTerminalBoundaryService(
            &tick_service, &fake, &config, &contract) != SENSOR_SAFE_OK) {
        return 7;
    }
    tick_service.bus.state = SENSOR_SAFE_BUS_ENDPOINT_RECOVERING;
    tick_service.bus.active_endpoint_index = SENSOR_SAFE_ENDPOINT_NONE;
    tick_service.bus.pending.active = 1U;
    tick_service.bus.pending.command = (uint8_t)SENSOR_SAFE_CMD_HELLO;
    tick_service.bus.pending.endpoint_index = 0U;
    tick_service.bus.pending.deadline_ms = 1050ULL;
    tick_service.monitor.armed = 0U;
    tick_service.monitor.valid = 0U;
    tick_service.monitor.invalid_reason = SENSOR_SAFE_SNAPSHOT_INVALID;
    (void)SensorSafeTransport_SetMode(
        &tick_service.transport, SENSOR_SAFE_TRANSPORT_RECOVERY_CONTROL);
    result = SensorSafeService_Tick(&tick_service, 1050ULL);
    if ((result != SENSOR_SAFE_MONITOR_GENERATION_EXHAUSTED) ||
        (tick_service.bus.pending.active != 0U) ||
        (tick_service.bus.state != SENSOR_SAFE_BUS_SAFE_LOCKED) ||
        (tick_service.transport.mode != SENSOR_SAFE_TRANSPORT_DISABLED)) {
        return 8;
    }
    return 0;
}

/*
 * 函数用途：验证畸形载荷长度和损坏槽索引在任何数组访问前失败关闭。
 * 调用场景：Monitor 事务终点测试完成后执行。
 * 关键约束：不得发布快照、不得越界改写保护字，读取失败必须清零输出。
 */
static int Test_MonitorBoundsFailClosed(void)
{
    static const uint8_t invalid_payload_lengths[2] = {208U, 255U};
    static const uint8_t wrapped_frame_lengths[2] = {0U, 47U};
    static const uint8_t invalid_slots[2] = {2U, 255U};
    TestGuardedMonitor guarded;
    SensorSafeProfileContract contract;
    SensorSafeRuntimeReport report;
    SensorSafeSnapshot snapshot;
    SensorSafeSnapshot zero_snapshot;
    SensorSafeResult result;
    uint8_t payload[UINT8_MAX];
    size_t index;

    (void)memset(payload, 0xA5, sizeof(payload));
    for (index = 0U;
         index < (sizeof(invalid_payload_lengths) /
                  sizeof(invalid_payload_lengths[0]));
         index++) {
        (void)memset(&guarded, 0, sizeof(guarded));
        guarded.guard_before = TEST_MONITOR_GUARD;
        guarded.guard_after = TEST_MONITOR_GUARD;
        contract = Test_MakeMonitorContract();
        contract.payload_len = invalid_payload_lengths[index];
        report = Test_MakeRuntimeReport(1UL, 1UL);
        report.fields.profile_payload = payload;
        report.fields.profile_payload_len = invalid_payload_lengths[index];
        report.frame_len = wrapped_frame_lengths[index];
        SensorSafeMonitor_Init(&guarded.monitor);
        if (SensorSafeMonitor_Arm(&guarded.monitor, 0x10U, 1ULL,
                                  &contract, 3UL, 900ULL) !=
            SENSOR_SAFE_OK) {
            return 1 + (int)index;
        }
        result = SensorSafeMonitor_Publish(
            &guarded.monitor, &report, SENSOR_SAFE_OK,
            910ULL, 915ULL, 915ULL);
        if ((result != SENSOR_SAFE_BAD_LENGTH) ||
            (guarded.monitor.publish_count != 0UL) ||
            (guarded.monitor.valid != 0U) ||
            (guarded.monitor.invalid_reason != SENSOR_SAFE_BAD_LENGTH) ||
            (guarded.guard_before != TEST_MONITOR_GUARD) ||
            (guarded.guard_after != TEST_MONITOR_GUARD)) {
            return 3 + (int)index;
        }
    }

    for (index = 0U;
         index < (sizeof(invalid_slots) / sizeof(invalid_slots[0]));
         index++) {
        (void)memset(&guarded, 0, sizeof(guarded));
        guarded.guard_before = TEST_MONITOR_GUARD;
        guarded.guard_after = TEST_MONITOR_GUARD;
        contract = Test_MakeMonitorContract();
        report = Test_MakeRuntimeReport(1UL, 1UL);
        SensorSafeMonitor_Init(&guarded.monitor);
        if (SensorSafeMonitor_Arm(&guarded.monitor, 0x10U, 1ULL,
                                  &contract, 3UL, 900ULL) !=
            SENSOR_SAFE_OK) {
            return 5 + (int)index;
        }
        guarded.monitor.active_slot = invalid_slots[index];
        result = SensorSafeMonitor_Publish(
            &guarded.monitor, &report, SENSOR_SAFE_OK,
            910ULL, 915ULL, 915ULL);
        if ((result != SENSOR_SAFE_SNAPSHOT_INVALID) ||
            (guarded.monitor.publish_count != 0UL) ||
            (guarded.monitor.valid != 0U) ||
            (guarded.guard_before != TEST_MONITOR_GUARD) ||
            (guarded.guard_after != TEST_MONITOR_GUARD)) {
            return 7 + (int)index;
        }

        (void)memset(&guarded, 0, sizeof(guarded));
        guarded.guard_before = TEST_MONITOR_GUARD;
        guarded.guard_after = TEST_MONITOR_GUARD;
        SensorSafeMonitor_Init(&guarded.monitor);
        if (SensorSafeMonitor_Arm(&guarded.monitor, 0x10U, 1ULL,
                                  &contract, 3UL, 900ULL) !=
            SENSOR_SAFE_OK) {
            return 9 + (int)index;
        }
        if (SensorSafeMonitor_Publish(
                &guarded.monitor, &report, SENSOR_SAFE_OK,
                910ULL, 915ULL, 915ULL) != SENSOR_SAFE_OK) {
            return 11 + (int)index;
        }
        guarded.monitor.active_slot = invalid_slots[index];
        (void)memset(&snapshot, 0xA5, sizeof(snapshot));
        (void)memset(&zero_snapshot, 0, sizeof(zero_snapshot));
        result = SensorSafeMonitor_Read(&guarded.monitor, 920ULL, &snapshot);
        if ((result != SENSOR_SAFE_SNAPSHOT_INVALID) ||
            (memcmp(&snapshot, &zero_snapshot, sizeof(snapshot)) != 0) ||
            (guarded.monitor.valid != 0U) ||
            (guarded.guard_before != TEST_MONITOR_GUARD) ||
            (guarded.guard_after != TEST_MONITOR_GUARD)) {
            return 13 + (int)index;
        }
    }
    return 0;
}

/*
 * 函数用途：验证线序号耗尽与本地代次终点相遇时保留先发生的线端原因。
 * 调用场景：Monitor 边界失败关闭测试之后执行。
 * 关键约束：最后正常线帧仍可发布，随后到期必须进入 SEQUENCE_EXHAUSTED 吸收态。
 */
static int Test_SequenceExhaustionPrecedesGenerationExhaustion(void)
{
    SensorSafeMonitorContext monitor;
    SensorSafeProfileContract contract = Test_MakeMonitorContract();
    SensorSafeRuntimeReport report;
    SensorSafeResult result;
    uint8_t exhaust_stream;

    for (exhaust_stream = 0U; exhaust_stream < 2U; exhaust_stream++) {
        SensorSafeMonitor_Init(&monitor);
        if (SensorSafeMonitor_Arm(&monitor, 0x10U, 1ULL, &contract,
                                  3UL, 900ULL) != SENSOR_SAFE_OK) {
            return 1 + (int)exhaust_stream;
        }
        monitor.generation = SENSOR_SAFE_MONITOR_GENERATION_MAX_NORMAL - 1UL;
        monitor.received_first_frame = 1U;
        monitor.last_sof_time_ms = 1000ULL;
        if (exhaust_stream != 0U) {
            monitor.last_stream_seq =
                SENSOR_SAFE_RUNTIME_SEQUENCE_MAX_NORMAL - 1UL;
            monitor.last_sample_counter = 1UL;
            report = Test_MakeRuntimeReport(
                SENSOR_SAFE_RUNTIME_SEQUENCE_MAX_NORMAL, 2UL);
        } else {
            monitor.last_stream_seq = 1UL;
            monitor.last_sample_counter =
                SENSOR_SAFE_RUNTIME_SEQUENCE_MAX_NORMAL - 1UL;
            report = Test_MakeRuntimeReport(
                2UL, SENSOR_SAFE_RUNTIME_SEQUENCE_MAX_NORMAL);
        }
        result = SensorSafeMonitor_Publish(
            &monitor, &report, SENSOR_SAFE_OK,
            1100ULL, 1105ULL, 1105ULL);
        if ((result != SENSOR_SAFE_OK) ||
            (monitor.generation !=
             SENSOR_SAFE_MONITOR_GENERATION_MAX_NORMAL) ||
            (monitor.sequence_exhaustion_pending == 0U) ||
            (monitor.valid == 0U)) {
            return 3 + (int)exhaust_stream;
        }
        result = SensorSafeMonitor_Tick(
            &monitor, monitor.snapshot_expire_time_ms);
        if ((result != SENSOR_SAFE_SEQUENCE_EXHAUSTED) ||
            (monitor.invalid_reason != SENSOR_SAFE_SEQUENCE_EXHAUSTED) ||
            (monitor.generation != SENSOR_SAFE_MONITOR_GENERATION_TERMINAL) ||
            (monitor.valid != 0U)) {
            return 5 + (int)exhaust_stream;
        }
    }
    return 0;
}

/*
 * 函数用途：验证服务读取早返时清零独立输出，同时保留原码和原流失效语义。
 * 调用场景：事务序号测试完成后执行读取合同回归。
 * 关键约束：输出不与服务上下文别名；只在主机栈使用测试契约，不开放 DM4 生产准入。
 */
static int Test_ServiceReadFailureClearsIndependentOutputs(void)
{
    static const SensorSafeBusState non_rx_states[] = {
        SENSOR_SAFE_BUS_OFFLINE, SENSOR_SAFE_BUS_CONTROL_READY,
        SENSOR_SAFE_BUS_EXITING_RX_ONLY, SENSOR_SAFE_BUS_ENDPOINT_RECOVERING,
        SENSOR_SAFE_BUS_RECOVERING, SENSOR_SAFE_BUS_SAFE_LOCKED
    };
    struct {
        uint32_t guard_before;
        SensorSafeSnapshot value;
        uint32_t guard_after;
    } guarded_snapshot;
    struct {
        uint32_t guard_before;
        SensorSafeDm4Payload value;
        uint32_t guard_after;
    } guarded_payload;
    SensorSafeServiceContext service;
    SensorSafeServiceContext before;
    SensorSafeServiceContext active;
    SensorSafeSnapshot zero_snapshot;
    SensorSafeSnapshot expected_snapshot;
    SensorSafeDm4Payload zero_payload;
    SensorSafeEndpointConfig config = Test_MakeEndpointConfig();
    SensorSafeProfileContract contract = Test_MakeMonitorContract();
    SensorSafeRuntimeReport report = Test_MakeRuntimeReport(1UL, 1UL);
    SensorSafeTransportOps ops;
    TestTransport fake;
    TestTransport fake_before;
    SensorSafeResult result;
    uint8_t dm4_bytes[SENSOR_SAFE_DM4_PAYLOAD_LEN];
    uint8_t context_case;
    uint8_t payload_present;
    uint8_t metadata_present;
    uint8_t read_kind;
    uint8_t failure_case;
    size_t state_index;
    uint64_t now_ms;
    SensorSafeResult expected_reason;

    (void)memset(&ops, 0, sizeof(ops));
    (void)memset(&fake, 0, sizeof(fake));
    (void)memset(&zero_snapshot, 0, sizeof(zero_snapshot));
    (void)memset(&zero_payload, 0, sizeof(zero_payload));
    ops.send = Test_Send;
    ops.receive = Test_Receive;
    ops.platform_context = &fake;
    if ((SensorSafeService_Init(&service, &ops, &config, 1U) !=
         SENSOR_SAFE_OK) ||
        (SensorSafeMonitor_Arm(&service.monitor, config.address, 1ULL,
                               &contract, 3UL, 900ULL) != SENSOR_SAFE_OK) ||
        (SensorSafeMonitor_Publish(&service.monitor, &report, SENSOR_SAFE_OK,
                                   910ULL, 915ULL, 915ULL) != SENSOR_SAFE_OK) ||
        (SensorSafeTransport_SetMode(
             &service.transport, SENSOR_SAFE_TRANSPORT_RUNTIME_REPORT_RX_ONLY) !=
         SENSOR_SAFE_OK)) {
        return 1;
    }
    service.bus.state = SENSOR_SAFE_BUS_RUNTIME_REPORT_RX_ONLY;
    service.bus.active_endpoint_index = 0U;
    service.bus.endpoints[0].session_id = 1ULL;
    service.accepted_frame_count = 17UL;
    service.rejected_frame_count = 19UL;
    service.last_frame_attempt_complete_ms = 915ULL;
    service.last_result = SENSOR_SAFE_BAD_CRC;
    (void)memcpy(&active, &service, sizeof(active));
    (void)memcpy(&fake_before, &fake, sizeof(fake));
    guarded_snapshot.guard_before = TEST_MONITOR_GUARD;
    guarded_snapshot.guard_after = TEST_MONITOR_GUARD;
    guarded_payload.guard_before = TEST_MONITOR_GUARD;
    guarded_payload.guard_after = TEST_MONITOR_GUARD;

    /* 先取得真实新鲜旧值，再验证 NULL context 不得把旧结果留给调用方。 */
    guarded_snapshot.value = service.monitor.slots[service.monitor.active_slot];
    expected_snapshot = guarded_snapshot.value;
    expected_snapshot.effective_age_ms = 11UL;
    (void)memcpy(&before, &service, sizeof(before));
    before.last_result = SENSOR_SAFE_OK;
    result = SensorSafeService_ReadSnapshot(&service, 920ULL,
                                            &guarded_snapshot.value);
    if ((result != SENSOR_SAFE_OK) ||
        (memcmp(&guarded_snapshot.value, &expected_snapshot,
                sizeof(expected_snapshot)) != 0) ||
        (memcmp(&service, &before, sizeof(service)) != 0)) {
        return 2;
    }
    (void)memcpy(&service, &active, sizeof(service));
    result = SensorSafeService_ReadSnapshot(NULL, 920ULL,
                                            &guarded_snapshot.value);
    if ((result != SENSOR_SAFE_INVALID_ARGUMENT) ||
        (memcmp(&guarded_snapshot.value, &zero_snapshot,
                sizeof(zero_snapshot)) != 0) ||
        (memcmp(&service, &active, sizeof(service)) != 0)) {
        return 3;
    }
    service.initialized = 0U;
    (void)memcpy(&before, &service, sizeof(before));
    (void)memset(&guarded_snapshot.value, 0xA5,
                 sizeof(guarded_snapshot.value));
    result = SensorSafeService_ReadSnapshot(&service, 920ULL,
                                            &guarded_snapshot.value);
    if ((result != SENSOR_SAFE_INVALID_ARGUMENT) ||
        (memcmp(&guarded_snapshot.value, &zero_snapshot,
                sizeof(zero_snapshot)) != 0) ||
        (memcmp(&service, &before, sizeof(service)) != 0)) {
        return 4;
    }
    for (context_case = 0U; context_case < 2U; context_case++) {
        service.initialized = context_case;
        (void)memcpy(&before, &service, sizeof(before));
        if ((SensorSafeService_ReadSnapshot(&service, 920ULL, NULL) !=
             SENSOR_SAFE_INVALID_ARGUMENT) ||
            (memcmp(&service, &before, sizeof(service)) != 0)) {
            return 5;
        }
    }
    if (SensorSafeService_ReadSnapshot(NULL, 920ULL, NULL) !=
        SENSOR_SAFE_INVALID_ARGUMENT) {
        return 6;
    }

    /* 必需输入无效时，可选 metadata 也要清零；整个服务和平台计数不能改变。 */
    for (context_case = 0U; context_case < 3U; context_case++) {
        for (payload_present = 0U; payload_present < 2U; payload_present++) {
            for (metadata_present = 0U; metadata_present < 2U; metadata_present++) {
                if ((context_case == 2U) && (payload_present != 0U)) {
                    continue;
                }
                (void)memcpy(&service, &active, sizeof(service));
                service.initialized = (uint8_t)((context_case == 1U) ? 0U : 1U);
                (void)memcpy(&before, &service, sizeof(before));
                (void)memset(&guarded_payload.value, 0xA5,
                             sizeof(guarded_payload.value));
                (void)memset(&guarded_snapshot.value, 0xA5,
                             sizeof(guarded_snapshot.value));
                result = SensorSafeService_ReadDm4Snapshot(
                    (context_case == 0U) ? NULL : &service, 920ULL,
                    (payload_present != 0U) ? &guarded_payload.value : NULL,
                    (metadata_present != 0U) ? &guarded_snapshot.value : NULL);
                if ((result != SENSOR_SAFE_INVALID_ARGUMENT) ||
                    ((payload_present != 0U) &&
                     (memcmp(&guarded_payload.value, &zero_payload,
                             sizeof(zero_payload)) != 0)) ||
                    ((metadata_present != 0U) &&
                     (memcmp(&guarded_snapshot.value, &zero_snapshot,
                             sizeof(zero_snapshot)) != 0)) ||
                    (memcmp(&service, &before, sizeof(service)) != 0) ||
                    (memcmp(&fake, &fake_before, sizeof(fake)) != 0)) {
                    return 7;
                }
            }
        }
    }

    /* 非 RX-only 的六个原状态只拒绝读取，不改服务最后原因或撤销已有流。 */
    for (state_index = 0U;
         state_index < (sizeof(non_rx_states) / sizeof(non_rx_states[0]));
         state_index++) {
        for (read_kind = 0U; read_kind < 3U; read_kind++) {
            (void)memcpy(&service, &active, sizeof(service));
            service.bus.state = non_rx_states[state_index];
            (void)memcpy(&before, &service, sizeof(before));
            (void)memset(&guarded_payload.value, 0xA5,
                         sizeof(guarded_payload.value));
            (void)memset(&guarded_snapshot.value, 0xA5,
                         sizeof(guarded_snapshot.value));
            result = (read_kind == 0U) ?
                SensorSafeService_ReadSnapshot(&service, 920ULL,
                                                &guarded_snapshot.value) :
                SensorSafeService_ReadDm4Snapshot(
                    &service, 920ULL, &guarded_payload.value,
                    (read_kind == 1U) ? &guarded_snapshot.value : NULL);
            if ((result != SENSOR_SAFE_STATE_ERROR) ||
                ((read_kind != 2U) &&
                 (memcmp(&guarded_snapshot.value, &zero_snapshot,
                         sizeof(zero_snapshot)) != 0)) ||
                ((read_kind != 0U) &&
                 (memcmp(&guarded_payload.value, &zero_payload,
                         sizeof(zero_payload)) != 0)) ||
                (memcmp(&service, &before, sizeof(service)) != 0)) {
                return 8;
            }
        }
    }

    /* 保留到期、数据陈旧及已有具体故障码；读取失败仍按原级别撤销流。 */
    for (failure_case = 0U; failure_case < 4U; failure_case++) {
        for (read_kind = 0U; read_kind < 3U; read_kind++) {
            (void)memcpy(&service, &active, sizeof(service));
            now_ms = 920ULL;
            expected_reason = SENSOR_SAFE_BAD_CRC;
            if (failure_case == 0U) {
                now_ms = service.monitor.snapshot_expire_time_ms;
                expected_reason = SENSOR_SAFE_DEADLINE_EXPIRED;
            } else if (failure_case == 1U) {
                service.monitor.snapshot_expire_time_ms = 1300ULL;
                now_ms = 1110ULL;
                expected_reason = SENSOR_SAFE_DATA_STALE;
            } else {
                expected_reason = (failure_case == 2U) ?
                    SENSOR_SAFE_BAD_CRC : SENSOR_SAFE_WRONG_SOURCE;
                if (SensorSafeMonitor_Invalidate(&service.monitor,
                                                 expected_reason) !=
                    expected_reason) {
                    return 9;
                }
            }
            (void)memset(&guarded_payload.value, 0xA5,
                         sizeof(guarded_payload.value));
            (void)memset(&guarded_snapshot.value, 0xA5,
                         sizeof(guarded_snapshot.value));
            result = (read_kind == 0U) ?
                SensorSafeService_ReadSnapshot(&service, now_ms,
                                                &guarded_snapshot.value) :
                SensorSafeService_ReadDm4Snapshot(
                    &service, now_ms, &guarded_payload.value,
                    (read_kind == 1U) ? &guarded_snapshot.value : NULL);
            if ((result != expected_reason) ||
                ((read_kind != 2U) &&
                 (memcmp(&guarded_snapshot.value, &zero_snapshot,
                         sizeof(zero_snapshot)) != 0)) ||
                ((read_kind != 0U) &&
                 (memcmp(&guarded_payload.value, &zero_payload,
                         sizeof(zero_payload)) != 0)) ||
                (service.last_result != expected_reason) ||
                (service.monitor.valid != 0U) || (service.monitor.armed != 0U) ||
                (service.monitor.invalid_reason != expected_reason) ||
                (service.bus.state != ((expected_reason == SENSOR_SAFE_WRONG_SOURCE) ?
                 SENSOR_SAFE_BUS_RECOVERING : SENSOR_SAFE_BUS_ENDPOINT_RECOVERING)) ||
                (service.transport.mode != active.transport.mode) ||
                (service.accepted_frame_count != active.accepted_frame_count) ||
                (service.rejected_frame_count != active.rejected_frame_count) ||
                (service.last_frame_attempt_complete_ms !=
                 active.last_frame_attempt_complete_ms)) {
                return 10;
            }
        }
    }

    /* 新鲜非 DM4 读取只返回 BAD_PROFILE，不撤流，不泄漏原始快照。 */
    for (metadata_present = 0U; metadata_present < 2U; metadata_present++) {
        (void)memcpy(&service, &active, sizeof(service));
        (void)memcpy(&before, &service, sizeof(before));
        before.last_result = SENSOR_SAFE_OK;
        (void)memset(&guarded_payload.value, 0xA5,
                     sizeof(guarded_payload.value));
        (void)memset(&guarded_snapshot.value, 0xA5,
                     sizeof(guarded_snapshot.value));
        result = SensorSafeService_ReadDm4Snapshot(
            &service, 920ULL, &guarded_payload.value,
            (metadata_present != 0U) ? &guarded_snapshot.value : NULL);
        if ((result != SENSOR_SAFE_BAD_PROFILE) ||
            (memcmp(&guarded_payload.value, &zero_payload,
                    sizeof(zero_payload)) != 0) ||
            ((metadata_present != 0U) &&
             (memcmp(&guarded_snapshot.value, &zero_snapshot,
                     sizeof(zero_snapshot)) != 0)) ||
            (memcmp(&service, &before, sizeof(service)) != 0)) {
            return 11;
        }
    }

    /* DM4 原始候选快照只用于命中真实注册表的未准入门禁，不声称成功解码。 */
    contract.key.sensor_type = SENSOR_SAFE_DM4_SENSOR_TYPE;
    contract.key.profile_id = SENSOR_SAFE_DM4_PROFILE_ID;
    contract.key.profile_version = SENSOR_SAFE_DM4_PROFILE_VERSION;
    contract.key.safety_function_id = SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER;
    contract.payload_len = SENSOR_SAFE_DM4_PAYLOAD_LEN;
    (void)memset(dm4_bytes, 0, sizeof(dm4_bytes));
    report.fields.profile_key = contract.key;
    report.fields.profile_payload = dm4_bytes;
    report.fields.profile_payload_len = SENSOR_SAFE_DM4_PAYLOAD_LEN;
    report.frame_len = SENSOR_SAFE_DM4_FRAME_LEN;
    for (metadata_present = 0U; metadata_present < 2U; metadata_present++) {
        (void)memcpy(&service, &active, sizeof(service));
        if ((SensorSafeMonitor_Arm(&service.monitor, config.address, 1ULL,
                                   &contract, 3UL, 900ULL) != SENSOR_SAFE_OK) ||
            (SensorSafeMonitor_Publish(&service.monitor, &report, SENSOR_SAFE_OK,
                                       910ULL, 915ULL, 915ULL) != SENSOR_SAFE_OK)) {
            return 12;
        }
        (void)memset(&guarded_payload.value, 0xA5,
                     sizeof(guarded_payload.value));
        (void)memset(&guarded_snapshot.value, 0xA5,
                     sizeof(guarded_snapshot.value));
        result = SensorSafeService_ReadDm4Snapshot(
            &service, 920ULL, &guarded_payload.value,
            (metadata_present != 0U) ? &guarded_snapshot.value : NULL);
        if ((result != SENSOR_SAFE_PROFILE_NOT_ADMITTED) ||
            (memcmp(&guarded_payload.value, &zero_payload,
                    sizeof(zero_payload)) != 0) ||
            ((metadata_present != 0U) &&
             (memcmp(&guarded_snapshot.value, &zero_snapshot,
                     sizeof(zero_snapshot)) != 0)) ||
            (service.monitor.valid != 0U) || (service.monitor.armed != 0U) ||
            (service.monitor.invalid_reason != SENSOR_SAFE_PROFILE_NOT_ADMITTED) ||
            (service.bus.state != SENSOR_SAFE_BUS_ENDPOINT_RECOVERING) ||
            (service.last_result != SENSOR_SAFE_PROFILE_NOT_ADMITTED) ||
            (service.transport.mode != active.transport.mode) ||
            (service.accepted_frame_count != active.accepted_frame_count) ||
            (service.rejected_frame_count != active.rejected_frame_count)) {
            return 13;
        }
    }
    if ((guarded_snapshot.guard_before != TEST_MONITOR_GUARD) ||
        (guarded_snapshot.guard_after != TEST_MONITOR_GUARD) ||
        (guarded_payload.guard_before != TEST_MONITOR_GUARD) ||
        (guarded_payload.guard_after != TEST_MONITOR_GUARD) ||
        (memcmp(&fake, &fake_before, sizeof(fake)) != 0)) {
        return 14;
    }
    return 0;
}

/*
 * 函数用途：执行事务序号终点的全部独立主机验证。
 * 调用场景：候选核心检查器编译并运行本文件。
 * 关键约束：保留各阶段退出码，便于定位首次失败合同。
 */
int main(void)
{
    int result;

    result = Test_SequenceExhaustionLocksBus();
    if (result != 0) {
        return result;
    }
    result = Test_ClientDoesNotSendAfterExhaustion();
    if (result != 0) {
        return result + 10;
    }
    result = Test_MonitorWireSequenceTerminal();
    if (result != 0) {
        return result + 20;
    }
    result = Test_MonitorGenerationTerminal();
    if (result != 0) {
        return result + 30;
    }
    result = Test_TerminalSequenceFrameIsRejected();
    if (result != 0) {
        return result + 40;
    }
    result = Test_ServiceGenerationFailureContainment();
    if (result != 0) {
        return result + 50;
    }
    result = Test_ImmediateGenerationExhaustionContainment();
    if (result != 0) {
        return result + 60;
    }
    result = Test_ServiceWireSequenceExhaustionContainment();
    if (result != 0) {
        return result + 70;
    }
    result = Test_MonitorBoundsFailClosed();
    if (result != 0) {
        return result + 80;
    }
    result = Test_SequenceExhaustionPrecedesGenerationExhaustion();
    if (result != 0) {
        return result + 100;
    }
    result = Test_ServiceTransportViolationLocksBus();
    if (result != 0) {
        return result + 110;
    }
    result = Test_ServiceReadFailureClearsIndependentOutputs();
    if (result != 0) {
        return result + 120;
    }
    return 0;
}
