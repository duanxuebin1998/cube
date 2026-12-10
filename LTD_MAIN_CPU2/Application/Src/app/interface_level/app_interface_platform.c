/*
 * 模块职责：在唯一Engine context下路由真实组件和基础设施，不重建业务服务。
 * 失败边界：身份、资格或子事实不完整时清空输出，不生成虚假总完成回执。
 */
#include "app_interface_platform.h"
#include "app_interface_board_coordinator.h"


#include "app_interface_thread_context.h"

#include <stddef.h>
#include <string.h>
#include "main.h"
#include "app_main.h"
#include "app_interface_sensor.h"
#include "serial_command.h"

/* 资源观察失败每活动只排一次；重复未知清理观察不能饿死已确认STOP/TRIP。 */
static AppInterfaceEngineeringPortResult AppInterfacePlatform_ObserveResources(
    AppInterfacePlatformContext *context)
{
    const AppInterfaceEngineeringPortResult result =
        AppInterfaceBoardCoordinator_ObserveSensorResources();
    if ((result != APP_INTERFACE_ENGINEERING_PORT_OK) &&
        (result != APP_INTERFACE_ENGINEERING_PORT_PENDING) &&
        (context->activity_held != 0U) && (context->resource_fault_reported == 0U)) {
        context->resource_fault_reported = 1U;
        AppInterfaceEngineering_ReportFault(UINT32_C(0xC0170020));
    }
    return result;
}

/* 按动作类型区分收容，不把普通持票等同测量权。 */
static uint8_t AppInterfacePlatform_IsContainmentAction(SafetyRuntimeActionType type)
{
    return (uint8_t)((type == SAFETY_RUNTIME_ACTION_SENSOR_STOP) ||
        (type == SAFETY_RUNTIME_ACTION_MOTION_STOP) ||
        (type == SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE) ||
        (type == SAFETY_RUNTIME_ACTION_TRIP));
}

/* 权限种类只用于选择已有完整检查，不新增活动状态。 */
typedef enum {
    APP_INTERFACE_PERMISSION_HOLD,
    APP_INTERFACE_PERMISSION_MEASURE,
    APP_INTERFACE_PERMISSION_RESTORE
} AppInterfacePlatformPermission;

/* 同次入口只调用一种完整权限检查，实际I/O边界仍另行复核。 */
static AppInterfaceEngineeringPortResult AppInterfacePlatform_CheckPermission(
    void *opaque_context, const AppInterfaceEngineeringActivity *activity, AppInterfacePlatformPermission permission)
{
    AppInterfacePlatformContext *context = opaque_context;
    AppInterfaceEngineeringPortResult result;

    if ((context == NULL) || (context->bound == 0U) ||
        (context->activity_held == 0U) || (activity == NULL) ||
        (AppInterfaceContext_IsThread() == 0U) ||
        (AppInterfaceEngineering_SameActivity(activity, &context->activity) == 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if (permission == APP_INTERFACE_PERMISSION_RESTORE) {
        result = context->config.infrastructure.CheckSafetyRestore(
            context->config.infrastructure_context, activity);
    } else if (permission == APP_INTERFACE_PERMISSION_MEASURE) {
        result = context->config.infrastructure.CheckSafetyMeasurement(
            context->config.infrastructure_context, activity, &context->config_snapshot);
    } else {
        result = context->config.infrastructure.CheckSafetyActivity(
            context->config.infrastructure_context, activity);
    }
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
        context->input_ready = 0U;
    }
    context->last_result = result;
    return result;
}

/* 持有权检查仍允许故障后的STOP/TRIP收容。 */
static AppInterfaceEngineeringPortResult AppInterfacePlatform_CheckActivity(
    void *opaque_context, const AppInterfaceEngineeringActivity *activity)
{
    return AppInterfacePlatform_CheckPermission(opaque_context, activity, APP_INTERFACE_PERMISSION_HOLD);
}

/* 保留故障持有权只够STOP/TRIP，不授测量。 */
static AppInterfaceEngineeringPortResult AppInterfacePlatform_CheckMeasurement(
    void *opaque_context, const AppInterfaceEngineeringActivity *activity)
{
    return AppInterfacePlatform_CheckPermission(opaque_context, activity, APP_INTERFACE_PERMISSION_MEASURE);
}

/* 恢复期间核独立恢复许可，不能因仍持资源就重新测量。 */
static AppInterfaceEngineeringPortResult AppInterfacePlatform_CheckRestore(
    void *opaque_context, const AppInterfaceEngineeringActivity *activity)
{
    return AppInterfacePlatform_CheckPermission(opaque_context, activity, APP_INTERFACE_PERMISSION_RESTORE);
}

/* 线程内转接同owner周期AO维护，不借动作截止续期。 */
static AppInterfaceEngineeringPortResult AppInterfacePlatform_MaintainOutputs(
    void *opaque_context, const AppInterfaceEngineeringActivity *activity,
    uint64_t now_ms)
{
    AppInterfacePlatformContext *context = opaque_context;
    AppInterfaceOutputIoResult io;
    AppInterfaceEngineeringPortResult result = AppInterfacePlatform_CheckActivity(
        opaque_context, activity);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    io = AppInterfaceOutputPort_MaintainAo(context->config.output_context, activity, now_ms);
    context->last_result = io.result;
    return io.result;
}

/* 失权后仍先撤销RAM可见性，不把Service_Lock禁用线路误当远端停流。 */
AppInterfaceEngineeringPortResult AppInterfacePlatform_InvalidateInputs(
    void *opaque_context, const AppInterfaceEngineeringActivity *activity)
{
    AppInterfacePlatformContext *context = opaque_context;
    AppInterfaceEngineeringPortResult input_result;
    AppInterfaceOutputIoResult output_io;
    SensorSafeServiceContext *service;
    if ((context == NULL) || (context->bound != 1U) || (activity == NULL) ||
        (context->activity_held != 1U) ||
        !AppInterfaceEngineering_SameActivity(activity, &context->activity) ||
        (AppInterfaceContext_IsThread() == 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    context->input_ready = 0U;
    /* 取消保留原已发START确认债务；立即撤样本但保留传感器/未就绪聚合，使其在原窗口完成后走真实STOP。 */
    if (context->start_active == 0U) {
        context->sensor_start_complete = 0U;
        context->unready_complete = 0U;
        (void)memset(&context->sensor_start_event, 0, sizeof(context->sensor_start_event));
        (void)memset(&context->unready_completion, 0, sizeof(context->unready_completion));
    }
    context->config.input->invalidated = 1U;
    input_result = AppInterfaceInputPort_Invalidate(context->config.input, activity);
    output_io = AppInterfaceOutputPort_InvalidateResult(context->config.output_context, activity);
    service = context->config.sensor->service;
    if ((service != NULL) && (service->initialized == 1U)) {
        /* 普通取消已经撤业务输入/结果；保留协议监控接收STOP前在途帧，由真实STOP撤监控。 */
        if (((service->monitor.valid != 0U) || (service->monitor.armed != 0U)) &&
            (AppInterfaceBinding_IsRecoveryProbeActive() != 1U) &&
            (AppInterfaceEngineering_PreserveProtocolMonitorForCancel() != 1U)) {
            (void)SensorSafeMonitor_Invalidate(&service->monitor, SENSOR_SAFE_SNAPSHOT_INVALID);
        }
    } else {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if ((output_io.raw_error != 0U) ||
        (input_result == APP_INTERFACE_ENGINEERING_PORT_FAILED) ||
        (output_io.result == APP_INTERFACE_ENGINEERING_PORT_FAILED)) {
        context->last_result = APP_INTERFACE_ENGINEERING_PORT_FAILED;
    } else if (input_result != APP_INTERFACE_ENGINEERING_PORT_OK) {
        context->last_result = input_result;
    } else {
        context->last_result = output_io.result;
    }
    return context->last_result;
}

/* 运行限值只来自显式板级合同。 */
static uint8_t AppInterfacePlatform_LimitsValid(const AppInterfaceRuntimeLimits *limits)
{
    return (uint8_t)((limits->action_timeout_ms != 0U) &&
        (limits->sample_timeout_ms != 0U) && (limits->result_timeout_ms != 0U) &&
        (limits->maximum_sample_age_ms != 0U) &&
        (limits->maximum_sample_counter_delta != 0U) &&
        (limits->maximum_sample_age_ms <= limits->sample_timeout_ms));
}

/* 逐逻辑字段比较，不依赖填充或调用者指针。 */
static uint8_t AppInterfacePlatform_SameConfig(
    const SafetyRuntimeConfig *left, const SafetyRuntimeConfig *right)
{
    return (uint8_t)(
        (left->fixed_frequency.target_frequency_hz_x1000 == right->fixed_frequency.target_frequency_hz_x1000) &&
        (left->fixed_frequency.deadband_hz_x1000 == right->fixed_frequency.deadband_hz_x1000) &&
        (left->fixed_frequency.min_speed_x100 == right->fixed_frequency.min_speed_x100) &&
        (left->fixed_frequency.max_speed_x100 == right->fixed_frequency.max_speed_x100) &&
        (left->fixed_frequency.error_full_scale_hz_x1000 == right->fixed_frequency.error_full_scale_hz_x1000) &&
        (left->fixed_frequency.stable_sample_count == right->fixed_frequency.stable_sample_count) &&
        (left->action_timeout_ms == right->action_timeout_ms) &&
        (left->sample_timeout_ms == right->sample_timeout_ms) &&
        (left->result_timeout_ms == right->result_timeout_ms) &&
        (left->maximum_sample_age_ms == right->maximum_sample_age_ms) &&
        (left->maximum_sample_counter_delta == right->maximum_sample_counter_delta) &&
        (left->minimum_position_01mm == right->minimum_position_01mm) &&
        (left->maximum_position_01mm == right->maximum_position_01mm));
}

/* 重核参数源不签发或撤销硬件所有权。 */
static AppInterfaceEngineeringPortResult AppInterfacePlatform_CheckConfig(
    void *opaque_context, const AppInterfaceEngineeringActivity *activity)
{
    AppInterfacePlatformContext *context = opaque_context;
    SafetyConfigSnapshot current = {0};
    if ((context == NULL) || (context->bound != 1U) ||
        (context->config_captured != 1U) || (AppInterfaceContext_IsThread() == 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if ((activity != NULL) || (context->activity_held != 0U)) {
        /* 原生owner的同次事实已核完整参数及冻结身份，不立即再构造一份。 */
        return AppInterfacePlatform_CheckMeasurement(context, activity);
    }
    context->config_result = SafetyConfigSnapshot_Capture(&current);
    if ((context->config_result != SAFETY_CONFIG_SNAPSHOT_RESULT_OK) ||
        !SafetyConfigSnapshot_IsValid(&context->config_snapshot) ||
        (current.source_param_generation != context->config_snapshot.source_param_generation) ||
        (current.source_param_crc != context->config_snapshot.source_param_crc) ||
        (current.config_crc32c != context->config_snapshot.config_crc32c)) {
        if (context->config_result == SAFETY_CONFIG_SNAPSHOT_RESULT_OK) {
            context->config_result = SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_CHANGED;
        }
        context->config_captured = 0U;
        context->input_ready = 0U;
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 采集已提交产品镜像，按既有算法投影。 */
static AppInterfaceEngineeringPortResult AppInterfacePlatform_CaptureConfig(
    void *opaque_context, SafetyRuntimeConfig *out_config)
{
    AppInterfacePlatformContext *context = opaque_context;
    SafetyConfigSnapshot snapshot = {0};
    SafetyRuntimeConfig runtime_config = {0};
    const AppInterfaceRuntimeLimits *limits;
    if (out_config == NULL) { return APP_INTERFACE_ENGINEERING_PORT_NOT_READY; }
    (void)memset(out_config, 0, sizeof(*out_config));
    if ((context == NULL) || (context->bound != 1U) ||
        (context->activity_held != 0U) || (AppInterfaceContext_IsThread() == 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    context->config_captured = 0U;
    limits = &context->config.runtime_limits;
    if (AppInterfacePlatform_LimitsValid(limits) == 0U) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    context->config_result = SafetyConfigSnapshot_Capture(&snapshot);
    if (context->config_result != SAFETY_CONFIG_SNAPSHOT_RESULT_OK) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if ((snapshot.position_max_01mm > INT32_MAX) ||
        (snapshot.position_min_01mm >= snapshot.position_max_01mm) ||
        !SafetyConfigSnapshot_ProjectFixedFrequency(&snapshot, &runtime_config.fixed_frequency)) {
        context->config_result = SAFETY_CONFIG_SNAPSHOT_RESULT_PARAM_RANGE_ERROR;
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    runtime_config.action_timeout_ms = limits->action_timeout_ms;
    runtime_config.sample_timeout_ms = limits->sample_timeout_ms;
    runtime_config.result_timeout_ms = limits->result_timeout_ms;
    runtime_config.maximum_sample_age_ms = limits->maximum_sample_age_ms;
    runtime_config.maximum_sample_counter_delta = limits->maximum_sample_counter_delta;
    runtime_config.minimum_position_01mm = (int32_t)snapshot.position_min_01mm;
    runtime_config.maximum_position_01mm = (int32_t)snapshot.position_max_01mm;
    context->config_snapshot = snapshot;
    context->captured_config = runtime_config;
    context->config_captured = 1U;
    /* 授票入口仍复核已提交配置；此处只构造，不立即重复捕获。 */
    *out_config = runtime_config;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 组合层不填写owner/ticket/generation，原样接收真实Acquire结果。 */
static AppInterfaceEngineeringPortResult AppInterfacePlatform_Acquire(
    void *opaque_context, const SafetyRuntimeConfig *config,
    AppInterfaceEngineeringActivity *out_activity)
{
    AppInterfacePlatformContext *context = opaque_context;
    AppInterfaceEngineeringPortResult result;
    if ((context == NULL) || (context->bound == 0U) || (config == NULL) ||
        (out_activity == NULL) || (AppInterfaceContext_IsThread() == 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if ((context->activity_held != 0U) ||
        (context->config_captured != 1U) ||
        (AppInterfacePlatform_SameConfig(config, &context->captured_config) == 0U) ||
        (AppInterfacePlatform_CheckConfig(context, NULL) != APP_INTERFACE_ENGINEERING_PORT_OK)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    result = context->config.infrastructure.AcquireSafetyActivity(
        context->config.infrastructure_context, config, out_activity);
    if ((result == APP_INTERFACE_ENGINEERING_PORT_OK) ||
        ((out_activity->owner != NULL) && (out_activity->ticket != 0U) &&
         (out_activity->generation != 0U))) {
        context->activity = *out_activity;
        context->activity_held = 1U;
        context->resource_fault_reported = 0U;
        context->input_ready = 0U;
        context->start_active = 0U;
        if ((AppInterfaceInputPort_BindActivity(context->config.input, out_activity) !=
                APP_INTERFACE_ENGINEERING_PORT_OK) && (result == APP_INTERFACE_ENGINEERING_PORT_OK)) {
            result = APP_INTERFACE_ENGINEERING_PORT_FAILED;
        }
    }
    context->last_result = result;
    return result;
}

/* 失败保留原票和义务；真正释放与恢复完成由真实基础设施确认。 */
static AppInterfaceEngineeringPortResult AppInterfacePlatform_Release(
    void *opaque_context, const AppInterfaceEngineeringActivity *activity)
{
    AppInterfacePlatformContext *context = opaque_context;
    AppInterfaceEngineeringPortResult result;
    if ((context == NULL) || (context->bound == 0U) || (activity == NULL) ||
        (context->activity_held == 0U) || (AppInterfaceContext_IsThread() == 0U) ||
        (AppInterfaceEngineering_SameActivity(activity, &context->activity) == 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    result = context->config.infrastructure.ReleaseSafetyActivity(
        context->config.infrastructure_context, activity);
    if (result == APP_INTERFACE_ENGINEERING_PORT_OK) {
        context->activity_held = 0U;
        context->input_ready = 0U;
        context->start_active = 0U;
        (void)memset(&context->activity, 0, sizeof(context->activity));
    }
    context->last_result = result;
    return result;
}

/* Engine最终普通RAM映像中只撤销同一预检借用，不改独立故障owner。 */
static AppInterfaceEngineeringPortResult AppInterfacePlatform_PrepareOrdinaryRam(
    void *opaque_context, const AppInterfaceEngineeringActivity *activity)
{
    AppInterfacePlatformContext *context = opaque_context;
    uint32_t index;
    uint8_t configured = 0U;
    const SensorSafeServiceContext *service;
    if ((context == NULL) || (context->bound != 1U) || (activity == NULL) ||
        (context->activity_held != 1U) || (context->input_ready != 0U) ||
        (context->start_active != 0U) || (context->config.input->invalidated != 1U) ||
        (context->config.input->accepted.valid != 0U) ||
        (AppInterfaceEngineering_SameActivity(activity, &context->activity) != 1U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    service = context->config.sensor->service;
    /* 原STOP静默完成态含OFFLINE；完整实际清理事实齐备后才撤借用，不能只凭空索引。 */
    if ((service == NULL) || (service->initialized != 1U) ||
        ((service->bus.state != SENSOR_SAFE_BUS_CONTROL_READY) && (service->bus.state != SENSOR_SAFE_BUS_OFFLINE)) ||
        (service->bus.active_endpoint_index != SENSOR_SAFE_ENDPOINT_NONE) ||
        (service->bus.pending.active != 0U) || (service->bus.silence_pending != 0U) ||
        (service->monitor.armed != 0U) || (service->monitor.valid != 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    for (index = 0U; index < SENSOR_SAFE_ENDPOINT_COUNT; ++index) {
        if (service->bus.endpoints[index].configured != 0U) {
            configured = 1U;
            if (service->bus.endpoints[index].silent_confirmed != 1U) {
                return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
            }
        }
    }
    return (configured == 1U) ? APP_INTERFACE_ENGINEERING_PORT_OK : APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
}

/* 最终栅栏只撤消费完的RAM借用，独立故障仍保留。 */
static void AppInterfacePlatform_PublishOrdinaryRam(
    void *opaque_context, const AppInterfaceEngineeringActivity *activity)
{
    AppInterfacePlatformContext *context = opaque_context;
    (void)activity;
    context->activity_held = 0U;
    context->input_ready = 0U;
    context->start_active = 0U;
    context->sensor_start_complete = 0U;
    context->unready_complete = 0U;
    context->config_captured = 0U;
    context->config.input->accepted.valid = 0U;
    context->config.input->invalidated = 1U;
    /* 最终栅栏预建RAM发布只撤销已消费动作绑定，供下次真正授票复用端口；不重置服务/身份/监控计数、故障历史、物理owner或恢复栈当前动作。同步返回见证仍需action_id，只撤action_present。 */
    context->config.sensor->action_present = 0U;
    context->config.sensor->active_session_id = 0U;
    context->config.sensor->phase = APP_INTERFACE_SENSOR_PHASE_NONE;
    context->config.restore->action_present = 0U;
    context->config.trip->action_present = 0U;
    context->config.motion->attempted = 0U;
    (void)memset(&context->activity, 0, sizeof(context->activity));
    (void)memset(&context->start_activity, 0, sizeof(context->start_activity));
    (void)memset(&context->start_action, 0, sizeof(context->start_action));
    (void)memset(&context->sensor_start_event, 0, sizeof(context->sensor_start_event));
    (void)memset(&context->unready_completion, 0, sizeof(context->unready_completion));
}

/* 每次先核完整测量资格，再读活跃RX-only服务身份；输入组合层不重复核权。 */
static AppInterfaceEngineeringPortResult AppInterfacePlatform_ReadIdentity(
    void *opaque_context, const AppInterfaceEngineeringActivity *activity,
    AppInterfaceInputIdentity *out_identity)
{
    AppInterfacePlatformContext *context = opaque_context;
    SensorSafeEndpointConfig endpoint_config = {0};
    const SensorSafeEndpointContext *endpoint;
    uint8_t endpoint_index = SENSOR_SAFE_ENDPOINT_NONE;
    AppInterfaceEngineeringPortResult result;

    if (out_identity == NULL) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    (void)memset(out_identity, 0, sizeof(*out_identity));
    result = AppInterfacePlatform_CheckMeasurement(context, activity);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
        return result;
    }
    if ((context->sensor_start_complete == 0U) ||
        (context->config.sensor->phase != APP_INTERFACE_SENSOR_PHASE_STREAMING) ||
        (SensorSafeService_GetActiveIdentity(context->config.sensor->service,
            &endpoint_index, &endpoint_config) != SENSOR_SAFE_OK) ||
        (endpoint_index != context->config.sensor->endpoint_index) ||
        (endpoint_index >= SENSOR_SAFE_ENDPOINT_COUNT)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    endpoint = &context->config.sensor->service->bus.endpoints[endpoint_index];
    if ((endpoint->configured != 1U) || (endpoint->identified != 1U) ||
        (endpoint->start_used != 1U) || (endpoint->session_id == UINT64_C(0)) ||
        (endpoint->host_nonce == 0U) ||
        ((uint32_t)(endpoint->session_id >> 32U) != endpoint->host_nonce) ||
        (endpoint_config.device_id == UINT64_C(0)) || (endpoint_config.address == 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    out_identity->device_id = endpoint_config.device_id;
    out_identity->session_id = endpoint->session_id;
    out_identity->profile_key = endpoint_config.profile_key;
    out_identity->profile_config_crc32 = endpoint_config.profile_config_crc32;
    out_identity->safety_param_crc32 = endpoint_config.safety_param_crc32;
    out_identity->source_address = endpoint_config.address;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 真实读取同一SensorContext的Service，不通过普通DM4缓存或另一个服务实例。 */
static SensorSafeResult AppInterfacePlatform_ReadSensorData(
    void *opaque_context, SensorSafeDm4Payload *payload, SensorSafeSnapshot *metadata)
{
    AppInterfacePlatformContext *context = opaque_context;
    uint64_t now_ms = 0U;
    if ((context == NULL) || (context->input_ready == 0U) ||
        (context->config.sensor->clock_fn(context->config.sensor->clock_context,
            &now_ms) != 1U)) {
        if (payload != NULL) { (void)memset(payload, 0, sizeof(*payload)); }
        if (metadata != NULL) { (void)memset(metadata, 0, sizeof(*metadata)); }
        return SENSOR_SAFE_STATE_ERROR;
    }
    if (payload == NULL) {
        return SensorSafeService_ReadSnapshot(context->config.sensor->service, now_ms, metadata);
    }
    return SensorSafeService_ReadDm4Snapshot(context->config.sensor->service,
        now_ms, payload, metadata);
}

/* 首次读取复用Service的完整DM4校验，不由组合层另建协议实现。 */
static SensorSafeResult AppInterfacePlatform_ReadSensor(void *context,
    SensorSafeDm4Payload *payload, SensorSafeSnapshot *metadata)
{
    return AppInterfacePlatform_ReadSensorData(context, payload, metadata);
}

/* 末次观察仍核服务状态、会话和新鲜度，只省掉相同载荷的重复解码。 */
static SensorSafeResult AppInterfacePlatform_ObserveSensor(void *context, SensorSafeSnapshot *metadata)
{
    return AppInterfacePlatform_ReadSensorData(context, NULL, metadata);
}

/* 编码器与驱动仍使用现有真实单轮读取，不提供模拟或成功后备实现。 */
static uint8_t AppInterfacePlatform_ReadPosition(void *context, EncoderPositionSample *sample)
{
    (void)context;
    return Encoder_ReadPositionSample(sample);
}

/* 复用真实运动端口观察，原生速度绑定同窗编码器。 */
static uint32_t AppInterfacePlatform_ReadMotion(
    void *context, AppInterfaceEngineeringClockFn clock_fn, void *clock_context,
    MotorCtrlMotionObservation *observation)
{
    AppInterfacePlatformContext *platform = context;
    uint32_t error;
    if (platform == NULL) { return SYSTEM_CALL_CONDITION_ERROR; }
    error = AppInterfaceMotionPort_ReadObservation(platform->config.motion,
        &platform->activity, clock_fn, clock_context, observation);
    /* 输入组合层仅返回端口状态；在此保留真实电机原码，不能沿旧传感器类别申请恢复。 */
    if (error != NO_ERROR) { AppInterfaceEngineering_ReportFault(error); }
    return error;
}

/* 双子动作完成后才绑定真实活动/身份；坐标、质量与运动合同只取显式模板。 */
static AppInterfaceEngineeringPortResult AppInterfacePlatform_InitializeInput(
    AppInterfacePlatformContext *context,
    const AppInterfaceEngineeringActivity *activity)
{
    AppInterfaceInputPortConfig config = context->config.input_template;
    AppInterfaceInputReaders readers = {0};
    AppInterfaceEngineeringPortResult result;

    config.activity = *activity;
    result = AppInterfacePlatform_ReadIdentity(context, activity, &config.identity);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
        return result;
    }
    config.ReadIdentity = AppInterfacePlatform_ReadIdentity;
    config.identity_context = context;
    config.clock_fn = context->config.sensor->clock_fn;
    config.clock_context = context->config.sensor->clock_context;
    readers.ReadSensor = AppInterfacePlatform_ReadSensor;
    readers.ObserveSensor = AppInterfacePlatform_ObserveSensor;
    readers.ReadPosition = AppInterfacePlatform_ReadPosition;
    readers.ReadMotion = AppInterfacePlatform_ReadMotion;
    readers.context = context;
    if (AppInterfaceInputPort_Init(context->config.input, &config, &readers) != 1U) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    context->input_ready = 1U;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 仅核显式质量配置是否齐备，不猜厂家阈值。 */
static uint8_t AppInterfacePlatform_QualityContractPresent(
    const AppInterfaceInputQualityContract *contract)
{
    return (uint8_t)((contract->contract_generation != 0U) &&
        (contract->contract_generation != UINT32_MAX) &&
        (contract->minimum_signal_quality != 0U) && (contract->minimum_signal_quality <= 100U) &&
        ((contract->reject_diag_mask & (uint16_t)~SENSOR_SAFE_DIAG_ALLOWED_MASK) == 0U));
}

/* 仅接Service已验收的DM4值；测量和恢复共用业务质量阈值，不重复Profile字段校验。 */
static AppInterfaceEngineeringPortResult AppInterfacePlatform_CheckSignalQuality(
    void *opaque_context, const SensorSafeDm4Payload *payload,
    const SensorSafeSnapshot *metadata)
{
    AppInterfacePlatformContext *context = opaque_context;
    const SensorSafeProfileContract *profile;
    const AppInterfaceInputQualityContract *quality;
    const uint16_t required_status = SENSOR_SAFE_STATUS_SNAPSHOT_COHERENT |
        SENSOR_SAFE_STATUS_DATA_VALID | SENSOR_SAFE_STATUS_MODE_MATCH |
        SENSOR_SAFE_STATUS_STREAM_ACTIVE | SENSOR_SAFE_STATUS_CONFIG_MATCH |
        SENSOR_SAFE_STATUS_SELF_TEST_OK;
    if ((context == NULL) || (payload == NULL) || (metadata == NULL) ||
        (context->config.sensor->service == NULL)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    quality = &context->config.input_template.quality_contract;
    profile = context->config.sensor->service->monitor.contract;
    if (!AppInterfacePlatform_QualityContractPresent(quality) || (profile == NULL)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if ((metadata->session_id != context->config.sensor->service->monitor.expected_session_id) ||
        (metadata->profile_config_crc32 != profile->profile_config_crc32) ||
        ((metadata->safety_status & required_status) != required_status) ||
        ((metadata->safety_diag & ((quality->reject_diag_mask |
          profile->whole_frame_reject_diag_mask) & (uint16_t)~SENSOR_SAFE_DIAG_LOW_SIGNAL_QUALITY)) != 0U) ||
        (payload->signal_quality > 100U)) {
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    if ((payload->signal_quality < quality->minimum_signal_quality) ||
        ((metadata->safety_diag & SENSOR_SAFE_DIAG_LOW_SIGNAL_QUALITY) != 0U)) {
        /* 私有诊断失败由恢复owner处理；业务采样仍按原规则锁存低质量故障。 */
        if (!AppInterfaceSensorPort_IsRecoveryProbeActive(context->config.sensor)) {
            AppInterfaceEngineering_ReportSensorFault(SENSOR_SAFE_BAD_DIAGNOSTIC,
                SENSOR_SAFE_DIAG_LOW_SIGNAL_QUALITY);
        }
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 验收来源归输入端口；撤销不停止传输、不销毁独立STOP仍需的会话/合同。 */
static AppInterfaceEngineeringPortResult AppInterfacePlatform_RevokeSample(
    void *opaque_context, const AppInterfaceEngineeringActivity *activity,
    const AppInterfaceInputIdentity *identity)
{
    AppInterfacePlatformContext *context = opaque_context;
    AppInterfaceInputPort *input;
    if ((context == NULL) || (activity == NULL) || (identity == NULL) ||
        (AppInterfaceContext_IsThread() != 1U) ||
        !AppInterfaceEngineering_SameActivity(activity, &context->activity)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    input = context->config.input;
    if ((input == NULL) || (input->activity_bound != 1U) ||
        !AppInterfaceEngineering_SameActivity(activity, &input->config.activity) ||
        (identity->session_id != input->config.identity.session_id) ||
        (identity->device_id != input->config.identity.device_id)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    input->accepted.valid = 0U;
    input->invalidated = 1U;
    context->input_ready = 0U;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* START先提交真实UNREADY输出；拒绝时不执行任何传感器操作。 */
static AppInterfaceEngineeringPortResult AppInterfacePlatform_SensorBegin(
    void *opaque_context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, const SafetyRuntimeTickObservation *observation)
{
    AppInterfacePlatformContext *context = opaque_context;
    AppInterfaceEngineeringPortResult unready_result = APP_INTERFACE_ENGINEERING_PORT_OK;
    AppInterfaceEngineeringPortResult result;
    if ((action == NULL) || (observation == NULL)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    result = action->type == SAFETY_RUNTIME_ACTION_SENSOR_START ?
        AppInterfacePlatform_CheckMeasurement(context, activity) :
        AppInterfacePlatform_CheckActivity(context, activity);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    context->input_ready = 0U;
    if (action->type == SAFETY_RUNTIME_ACTION_SENSOR_START) {
        if ((context->start_active != 0U) ||
            (context->config.sensor->phase == APP_INTERFACE_SENSOR_PHASE_STREAMING)) {
            return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
        }
        result = AppInterfaceBoardCoordinator_BeforeSensorAction(activity, action);
        if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
        context->start_active = 1U;
        context->sensor_start_complete = 0U;
        context->unready_complete = 0U;
        context->start_activity = *activity;
        context->start_action = *action;
        (void)memset(&context->sensor_start_event, 0, sizeof(context->sensor_start_event));
        (void)memset(&context->unready_completion, 0, sizeof(context->unready_completion));
        result = AppInterfaceOutputPort_BeginUnready(context->config.output_context,
            activity, action, observation);
        if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    } else if (action->type == SAFETY_RUNTIME_ACTION_SENSOR_STOP) {
        result = AppInterfaceBoardCoordinator_BeforeSensorAction(activity, action);
        if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
        context->start_active = 0U;
        context->sensor_start_complete = 0U;
        if (context->config.sensor->active_session_id == 0U &&
            (context->config.sensor->phase == APP_INTERFACE_SENSOR_PHASE_NONE ||
             context->config.sensor->phase == APP_INTERFACE_SENSOR_PHASE_HELLO)) {
            /* 未提交START可能尚未执行原未就绪输出；复用同号聚合，退出期间也须真实报警反馈。 */
            context->start_active = 1U;
            context->unready_complete = 0U;
            context->start_activity = *activity;
            context->start_action = *action;
            (void)memset(&context->sensor_start_event, 0, sizeof(context->sensor_start_event));
            (void)memset(&context->unready_completion, 0, sizeof(context->unready_completion));
            unready_result = AppInterfaceOutputPort_BeginUnready(context->config.output_context,
                activity, action, observation);
            /* 输出失败不能直接跳过下面实际STOP的登记，原错误随后交TRIP收容。 */
        }
    } else {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    result = AppInterfacePlatform_CheckActivity(context, activity);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    result = AppInterfaceSensorPort_Begin(context->config.sensor, activity, action, observation);
    {
        const AppInterfaceEngineeringPortResult observed = AppInterfacePlatform_ObserveResources(context);
        if ((action->type == SAFETY_RUNTIME_ACTION_SENSOR_START) &&
            ((result == APP_INTERFACE_ENGINEERING_PORT_OK) ||
             (result == APP_INTERFACE_ENGINEERING_PORT_PENDING)) &&
            (observed != APP_INTERFACE_ENGINEERING_PORT_OK) &&
            (observed != APP_INTERFACE_ENGINEERING_PORT_PENDING)) { return observed; }
    }
    if (result == APP_INTERFACE_ENGINEERING_PORT_OK &&
        unready_result != APP_INTERFACE_ENGINEERING_PORT_OK) { return unready_result; }
    return result;
}

/* 运动及正常结果输出只转发对应真实组件。 */
static AppInterfaceEngineeringPortResult AppInterfacePlatform_MotionBegin(
    void *opaque_context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, const SafetyRuntimeTickObservation *observation)
{
    AppInterfacePlatformContext *context = opaque_context;
    AppInterfaceEngineeringPortResult result;
    if ((action == NULL) ||
        ((action->type != SAFETY_RUNTIME_ACTION_MOTION_MOVE) &&
         (action->type != SAFETY_RUNTIME_ACTION_MOTION_STOP))) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    result = action->type == SAFETY_RUNTIME_ACTION_MOTION_MOVE ?
        AppInterfacePlatform_CheckMeasurement(context, activity) :
        AppInterfacePlatform_CheckActivity(context, activity);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    result = AppInterfaceMotionPort_Begin(context->config.motion, activity, action, observation);
    /* 实际运动失败是独立故障，原首故障仍保留，但后到错误必须撤销旧恢复资格。 */
    if (result == APP_INTERFACE_ENGINEERING_PORT_FAILED && context->config.motion->last_error != NO_ERROR) {
        AppInterfaceEngineering_ReportFault(context->config.motion->last_error);
    }
    return result;
}

/* 按原输出动作组合未就绪/结果发布，取消不新建样本。 */
static AppInterfaceEngineeringPortResult AppInterfacePlatform_OutputBegin(
    void *opaque_context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, const SafetyRuntimeTickObservation *observation)
{
    AppInterfacePlatformContext *context = opaque_context;
    AppInterfaceEngineeringPortResult result;
    if ((action == NULL) ||
        ((action->type != SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) &&
         (action->type != SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE))) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    result = action->type == SAFETY_RUNTIME_ACTION_RESULT_PUBLISH ?
        AppInterfacePlatform_CheckMeasurement(context, activity) :
        AppInterfacePlatform_CheckActivity(context, activity);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    return AppInterfaceOutputPort_Begin(context->config.output_context, activity, action, observation);
}

/* 恢复端口聚合真实停机、静默、释放和提交，不能用输出子回执替代。 */
static AppInterfaceEngineeringPortResult AppInterfacePlatform_RestoreBegin(
    void *opaque_context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, const SafetyRuntimeTickObservation *observation)
{
    AppInterfacePlatformContext *context = opaque_context;
    AppInterfaceEngineeringPortResult result = AppInterfacePlatform_CheckRestore(context, activity);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    result = AppInterfaceBoardCoordinator_BeforeSensorAction(activity, action);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    context->input_ready = 0U;
    context->sensor_start_complete = 0U;
    result = AppInterfaceRestorePort_Begin(context->config.restore, activity, action, observation);
    {
        const AppInterfaceEngineeringPortResult observed = AppInterfacePlatform_ObserveResources(context);
        if (((result == APP_INTERFACE_ENGINEERING_PORT_OK) ||
             (result == APP_INTERFACE_ENGINEERING_PORT_PENDING)) &&
            (observed != APP_INTERFACE_ENGINEERING_PORT_OK) &&
            (observed != APP_INTERFACE_ENGINEERING_PORT_PENDING)) { return observed; }
    }
    return result;
}

/* 复用原TRIP端口收容，实际完成仍由各端口提供。 */
static AppInterfaceEngineeringPortResult AppInterfacePlatform_TripBegin(
    void *opaque_context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, const SafetyRuntimeTickObservation *observation)
{
    AppInterfacePlatformContext *context = opaque_context;
    AppInterfaceEngineeringPortResult result = AppInterfacePlatform_CheckActivity(context, activity);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    result = AppInterfaceBoardCoordinator_BeforeSensorAction(activity, action);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    context->input_ready = 0U;
    context->sensor_start_complete = 0U;
    context->start_active = 0U;
    result = AppInterfaceTripPort_Begin(context->config.trip, activity, action, observation);
    (void)AppInterfacePlatform_ObserveResources(context);
    return result;
}

/* SENSOR_START及未提交START后的STOP均等待同号协议事实和未就绪输出反馈，不用旧时间冒充总完成。 */
static AppInterfaceEngineeringPortResult AppInterfacePlatform_PollSensorWithUnready(
    AppInterfacePlatformContext *context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, uint64_t now_ms, SafetyRuntimeEvent *out_event)
{
    AppInterfaceEngineeringPortResult result;
    uint64_t completed_at_ms = 0U;
    uint64_t issued_at_ms = 0U;
    uint64_t deadline_ms = 0U;
    uint64_t output_poll_at_ms = 0U;

    if ((context->start_active == 0U) ||
        (AppInterfaceEngineering_SameActivity(activity, &context->start_activity) == 0U) ||
        (AppInterfaceEngineering_SameAction(action, &context->start_action) == 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    if (context->sensor_start_complete == 0U) {
        result = AppInterfaceSensorPort_PollAction(context->config.sensor, activity, action,
            now_ms, &context->sensor_start_event);
        if (result == APP_INTERFACE_ENGINEERING_PORT_OK) {
            if ((context->sensor_start_event.type != SAFETY_RUNTIME_EVENT_ACTION_COMPLETED) ||
                (context->sensor_start_event.action_id != action->action_id) ||
                (context->sensor_start_event.action_type != action->type) ||
                (context->sensor_start_event.port_status != SAFETY_RUNTIME_PORT_STATUS_SUCCEEDED)) {
                return APP_INTERFACE_ENGINEERING_PORT_FAILED;
            }
            context->sensor_start_complete = 1U;
        } else if ((result != APP_INTERFACE_ENGINEERING_PORT_PENDING) &&
                   (result != APP_INTERFACE_ENGINEERING_PORT_NOT_READY)) {
            return result;
        }
    }
    result = AppInterfacePlatform_CheckActivity(context, activity);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    if ((context->config.sensor->clock_fn(context->config.sensor->clock_context,
            &output_poll_at_ms) != 1U) || (output_poll_at_ms < now_ms) ||
        (AppInterfaceEngineering_ReadActionWindow(activity, action,
            &issued_at_ms, &deadline_ms) != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (output_poll_at_ms < issued_at_ms) || (output_poll_at_ms >= deadline_ms)) {
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    context->unready_complete = 0U;
    {
        result = AppInterfaceOutputPort_PollOutputs(context->config.output_context,
            activity, action, output_poll_at_ms, &context->unready_completion);
        if (result == APP_INTERFACE_ENGINEERING_PORT_OK) {
            if ((context->unready_completion.complete != 1U) ||
                (context->unready_completion.action_id != action->action_id) ||
                (context->unready_completion.activity_generation != activity->generation) ||
                (context->unready_completion.authority_generation == 0U)) {
                return APP_INTERFACE_ENGINEERING_PORT_FAILED;
            }
            context->unready_complete = 1U;
        } else if ((result != APP_INTERFACE_ENGINEERING_PORT_PENDING) &&
                   (result != APP_INTERFACE_ENGINEERING_PORT_NOT_READY)) {
            return result;
        }
    }
    if ((context->sensor_start_complete == 0U) || (context->unready_complete == 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_PENDING;
    }
    if (action->type == SAFETY_RUNTIME_ACTION_SENSOR_STOP) {
        /* 输出等待期间静默可能失效；总完成前再读原停止事实，不能只沿用较早缓存。 */
        result = AppInterfaceSensorPort_ReadStopped(context->config.sensor, activity);
        if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    }
    if ((context->config.sensor->clock_fn(context->config.sensor->clock_context,
            &completed_at_ms) != 1U) || (completed_at_ms < now_ms) ||
        (completed_at_ms < context->sensor_start_event.now_ms) ||
        (completed_at_ms < context->unready_completion.outputs_confirmed_at_ms) ||
        (AppInterfaceEngineering_ReadActionWindow(activity, action,
            &issued_at_ms, &deadline_ms) != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (completed_at_ms < issued_at_ms) || (completed_at_ms >= deadline_ms)) {
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    {
        if (action->type != SAFETY_RUNTIME_ACTION_SENSOR_START ||
            AppInterfaceEngineering_ShouldInvalidateSamples() != 0U) {
            /* 退出/取消只消费真实协议和未就绪反馈，不新建输入发布或验收样本。 */
            context->input_ready = 0U;
        } else {
            result = AppInterfacePlatform_InitializeInput(context, activity);
            if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
        }
    }
    *out_event = context->sensor_start_event;
    out_event->now_ms = completed_at_ms;
    context->start_active = 0U;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 每种动作仅路由到相应provider；总TRIP/恢复不借单一路输出事件完成。 */
static AppInterfaceEngineeringPortResult AppInterfacePlatform_PollAction(
    void *opaque_context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, uint64_t now_ms, SafetyRuntimeEvent *out_event)
{
    AppInterfacePlatformContext *context = opaque_context;
    AppInterfaceEngineeringPortResult result;

    if (out_event == NULL) { return APP_INTERFACE_ENGINEERING_PORT_NOT_READY; }
    (void)memset(out_event, 0, sizeof(*out_event));
    if (action == NULL) { return APP_INTERFACE_ENGINEERING_PORT_NOT_READY; }
    if ((action->type == SAFETY_RUNTIME_ACTION_SENSOR_START) ||
        (action->type == SAFETY_RUNTIME_ACTION_MOTION_MOVE) ||
        (action->type == SAFETY_RUNTIME_ACTION_RESULT_PUBLISH)) {
        result = AppInterfacePlatform_CheckMeasurement(context, activity);
    } else if (action->type == SAFETY_RUNTIME_ACTION_RESTORE_READY) {
        result = AppInterfacePlatform_CheckRestore(context, activity);
    } else {
        result = AppInterfacePlatform_CheckActivity(context, activity);
    }
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    {
        const AppInterfaceEngineeringPortResult observed = AppInterfacePlatform_ObserveResources(context);
        if ((observed != APP_INTERFACE_ENGINEERING_PORT_OK) &&
            (observed != APP_INTERFACE_ENGINEERING_PORT_PENDING) &&
            (AppInterfacePlatform_IsContainmentAction(action->type) == 0U)) { return observed; }
    }
    switch (action->type) {
        case SAFETY_RUNTIME_ACTION_SENSOR_START:
            result = AppInterfacePlatform_PollSensorWithUnready(context, activity, action, now_ms, out_event);
            break;
        case SAFETY_RUNTIME_ACTION_SENSOR_STOP:
            context->input_ready = 0U;
            if (context->start_active == 1U && context->start_action.type == SAFETY_RUNTIME_ACTION_SENSOR_STOP) {
                result = AppInterfacePlatform_PollSensorWithUnready(context, activity, action, now_ms, out_event);
            } else {
                result = AppInterfaceSensorPort_PollAction(context->config.sensor,
                    activity, action, now_ms, out_event);
            }
            break;
        case SAFETY_RUNTIME_ACTION_MOTION_MOVE:
        case SAFETY_RUNTIME_ACTION_MOTION_STOP:
            result = AppInterfaceMotionPort_PollAction(context->config.motion,
                activity, action, now_ms, out_event);
            /* 不把SPI/运动诊断失败仅压成POLL；源端已保存的当前原码进入唯一故障队列。 */
            if (result == APP_INTERFACE_ENGINEERING_PORT_FAILED && context->config.motion->last_error != NO_ERROR) {
                AppInterfaceEngineering_ReportFault(context->config.motion->last_error);
            }
            break;
        case SAFETY_RUNTIME_ACTION_RESULT_PUBLISH:
        case SAFETY_RUNTIME_ACTION_RESULT_INVALIDATE:
            result = AppInterfaceOutputPort_PollAction(context->config.output_context,
                activity, action, now_ms, out_event);
            break;
        case SAFETY_RUNTIME_ACTION_RESTORE_READY:
            context->input_ready = 0U;
            result = AppInterfaceRestorePort_PollAction(context->config.restore,
                activity, action, now_ms, out_event);
            break;
        case SAFETY_RUNTIME_ACTION_TRIP:
            context->input_ready = 0U;
            result = AppInterfaceTripPort_PollAction(context->config.trip,
                activity, action, now_ms, out_event);
            break;
        default:
            result = APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
            break;
    }
    /* 持久最终收尾已包含不可变RAM发布；该见证之后禁止再观察或调用provider。 */
    if (AppInterfaceEngineering_HasPublishedOrdinaryImage(activity, action->action_id) == 1U) {
        context->last_result = result;
        return result;
    }
    {
        const AppInterfaceEngineeringPortResult observed = AppInterfacePlatform_ObserveResources(context);
        if ((observed != APP_INTERFACE_ENGINEERING_PORT_OK) &&
            (observed != APP_INTERFACE_ENGINEERING_PORT_PENDING) &&
            (AppInterfacePlatform_IsContainmentAction(action->type) == 0U) &&
            ((result == APP_INTERFACE_ENGINEERING_PORT_OK) ||
             (result == APP_INTERFACE_ENGINEERING_PORT_PENDING))) { result = observed; }
    }
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
        (void)memset(out_event, 0, sizeof(*out_event));
    }
    context->last_result = result;
    return result;
}

/* STOP/故障/退出后组合层拒绝新样本，不让旧Input配置继续消费旧会话。 */
static AppInterfaceEngineeringPortResult AppInterfacePlatform_ReadSampleObserved(
    void *opaque_context, const AppInterfaceEngineeringActivity *activity,
    uint64_t call_now_ms, SafetyRuntimeSample *out_sample, uint64_t *out_observed_at_ms)
{
    AppInterfacePlatformContext *context = opaque_context;
    if (out_sample != NULL) { (void)memset(out_sample, 0, sizeof(*out_sample)); }
    if (out_observed_at_ms != NULL) { *out_observed_at_ms = 0U; }
    /* InputPort首个ReadIdentity在实际读取前统一核测量资格。 */
    if ((context == NULL) || (context->bound != 1U) ||
        (out_sample == NULL) || (out_observed_at_ms == NULL) ||
        (context->input_ready == 0U) ||
        (context->config.sensor->phase != APP_INTERFACE_SENSOR_PHASE_STREAMING)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    return AppInterfaceInputPort_ReadObserved(context->config.input, activity,
        call_now_ms, out_sample, out_observed_at_ms);
}

/*
 * 函数用途：给唯一调度器提供已登记取消和完整串口STOP的只读观察。
 * 调用场景：动作边界；不消费、不打印、不重入原命令分发。
 * 关键约束：仅当前已绑定平台可调用，不生成取消成功或硬件完成回执。
 */
static uint8_t AppInterfacePlatform_HasPendingStop(void *opaque)
{
    const AppInterfacePlatformContext *context = opaque;
    return (uint8_t)(context != NULL && context->bound == 1U &&
        (App_HasPendingInterfaceLevelCancel() != 0U || SerialCommand_PeekInterfaceStop() == 1U));
}

/*
 * 函数用途：只凭同票同号端口记录证明START/MOVE尚未尝试实际提交。
 * 调用场景：调度器消费CANCEL之前；未调用Begin的情况由调度器自身证明。
 * 关键约束：失败/不确定不算未提交；HELLO可仍在途，撤销START后必须继续真实停流/静默。
 */
static uint8_t AppInterfacePlatform_IsUnsubmitted(void *opaque,
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action)
{
    const AppInterfacePlatformContext *context = opaque;
    if (context == NULL || context->bound != 1U || activity == NULL || action == NULL ||
        AppInterfaceContext_IsThread() != 1U || !AppInterfaceEngineering_SameActivity(activity, &context->activity)) {
        return 0U;
    }
    if (action->type == SAFETY_RUNTIME_ACTION_MOTION_MOVE) {
        const AppInterfaceMotionPortContext *motion = context->config.motion;
        return (uint8_t)(motion->initialized == 1U && motion->attempted == 1U && motion->failed == 0U &&
            motion->submission_attempted == 0U && motion->submitted == 0U &&
            AppInterfaceEngineering_SameActivity(activity, &motion->activity) &&
            AppInterfaceEngineering_SameAction(action, &motion->action));
    }
    if (action->type == SAFETY_RUNTIME_ACTION_SENSOR_START) {
        const AppInterfaceSensorPortContext *sensor = context->config.sensor;
        return (uint8_t)(sensor->initialized == 1U && sensor->action_present == 1U &&
            sensor->phase == APP_INTERFACE_SENSOR_PHASE_HELLO && sensor->last_result == SENSOR_SAFE_OK &&
            sensor->active_session_id == 0U && SensorSafeService_IsActive(sensor->service) == 0U &&
            AppInterfaceEngineering_SameActivity(activity, &sensor->activity) &&
            AppInterfaceEngineering_SameAction(action, &sensor->action));
    }
    return 0U;
}

/*
 * 函数用途：用原运动端口同票同号记录证明MOVE已提交成功但尚未确认完成。
 * 调用场景：唯一调度器处理取消前；线程纯RAM读取，不核权I/O、不发动作或制造回执。
 * 关键约束：完整动作/活动/窗口及实际提交时间必须一致，失败或不确定的尝试绝不转成提交成功。
 */
static uint8_t AppInterfacePlatform_IsSubmittedMotion(void *opaque,
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action)
{
    const AppInterfacePlatformContext *context = opaque;
    const AppInterfaceMotionPortContext *motion;
    if (context == NULL || context->bound != 1U || context->activity_held != 1U ||
        activity == NULL || action == NULL || action->type != SAFETY_RUNTIME_ACTION_MOTION_MOVE ||
        AppInterfaceContext_IsThread() != 1U || !AppInterfaceEngineering_SameActivity(activity, &context->activity)) {
        return 0U;
    }
    motion = context->config.motion;
    return (uint8_t)(motion != NULL && motion->initialized == 1U && motion->attempted == 1U &&
        motion->submission_attempted == 1U && motion->submitted == 1U &&
        motion->failed == 0U && motion->completed == 0U && motion->requested_raw_velocity != 0 &&
        motion->submission_started_at_ms > motion->issued_at_ms &&
        motion->applied_at_ms >= motion->submission_started_at_ms &&
        motion->applied_at_ms < motion->deadline_ms &&
        AppInterfaceEngineering_SameActivity(activity, &motion->activity) &&
        AppInterfaceEngineering_SameAction(action, &motion->action));
}

/* 一次性绑定真实端口表，不设置fake或普通后备。 */
uint8_t AppInterfacePlatform_Bind(
    AppInterfacePlatformContext *context, const AppInterfacePlatformConfig *config)
{
    AppInterfaceEngineeringPorts ports = {0};
    const AppInterfacePlatformInfrastructureOps *ops;

    if ((context == NULL) || (config == NULL) || (context->initialized != 0U) ||
        (AppInterfaceContext_IsThread() == 0U) ||
        (config->motion == NULL) || (config->sensor == NULL) || (config->input == NULL) ||
        (config->restore == NULL) || (config->restore->initialized != 1U) ||
        (config->trip == NULL) || (config->trip->initialized != 1U) ||
        (config->trip->config.motion_port != config->motion) ||
        (config->trip->config.sensor_port != config->sensor) ||
        (config->trip->config.input_port != config->input) ||
        (config->trip->config.output_context != config->output_context) ||
        (config->trip->config.clock_fn != config->sensor->clock_fn) ||
        (config->trip->config.clock_context != config->sensor->clock_context) ||
        (config->restore->config.sensor_port != config->sensor) ||
        (config->restore->config.clock_fn != config->sensor->clock_fn) ||
        (config->restore->config.clock_context != config->sensor->clock_context) ||
        (config->output_ops == NULL) || (config->motion->initialized != 1U) ||
        (config->sensor->initialized != 1U) || (config->sensor->service == NULL) ||
        (config->sensor->clock_fn == NULL) ||
        (config->motion->clock != config->sensor->clock_fn) ||
        (config->motion->clock_context != config->sensor->clock_context) ||
        (config->input_template.CheckSignalQuality == NULL) ||
        (config->input_template.CheckMotion == NULL)) {
        return 0U;
    }
    ops = &config->infrastructure;
    if ((AppInterfacePlatform_LimitsValid(&config->runtime_limits) == 0U) ||
        (ops->AcquireSafetyActivity == NULL) ||
        (ops->CheckSafetyActivity == NULL) || (ops->CheckSafetyMeasurement == NULL) ||
        (ops->CheckSafetyRestore == NULL) || (ops->ReleaseSafetyActivity == NULL) ||
        (ops->CheckSafetyActivity == AppInterfacePlatform_CheckActivity) ||
        (config->infrastructure_context == context) ||
        (config->motion->check_activity != ops->CheckSafetyActivity) ||
        (config->motion->activity_context != config->infrastructure_context) ||
        (config->sensor->CheckActivity != ops->CheckSafetyActivity) ||
        (config->sensor->activity_context != config->infrastructure_context) ||
        (config->restore->config.CheckActivity != ops->CheckSafetyActivity) ||
        (config->restore->config.activity_context != config->infrastructure_context) ||
        (config->trip->config.CheckActivity != ops->CheckSafetyActivity) ||
        (config->trip->config.activity_context != config->infrastructure_context)) {
        return 0U;
    }
    (void)memset(context, 0, sizeof(*context));
    context->config = *config;
    context->initialized = 1U;
    if (AppInterfaceOutputPort_Bind(config->output_ops, config->output_context) != 1U) {
        return 0U;
    }
    ports.CaptureConfig = AppInterfacePlatform_CaptureConfig;
    ports.CheckConfig = AppInterfacePlatform_CheckConfig;
    ports.AcquireSafetyActivity = AppInterfacePlatform_Acquire;
    ports.CheckSafetyActivity = AppInterfacePlatform_CheckActivity;
    ports.ReleaseSafetyActivity = AppInterfacePlatform_Release;
    ports.SensorBegin = AppInterfacePlatform_SensorBegin;
    ports.MotionBegin = AppInterfacePlatform_MotionBegin;
    ports.OutputBegin = AppInterfacePlatform_OutputBegin;
    ports.RestoreBegin = AppInterfacePlatform_RestoreBegin;
    ports.TripBegin = AppInterfacePlatform_TripBegin;
    ports.PollAction = AppInterfacePlatform_PollAction;
    ports.ReadSampleObserved = AppInterfacePlatform_ReadSampleObserved;
    ports.InvalidateInputs = AppInterfacePlatform_InvalidateInputs;
    ports.MaintainOutputs = AppInterfacePlatform_MaintainOutputs;
    ports.PrepareOrdinaryRam = AppInterfacePlatform_PrepareOrdinaryRam;
    ports.PublishOrdinaryRam = AppInterfacePlatform_PublishOrdinaryRam;
    context->bound = 1U;
    if (AppInterfaceEngineering_BindPorts(&ports, context) != 1U ||
        AppInterfaceEngineering_BindCancellation(AppInterfacePlatform_HasPendingStop,
            AppInterfacePlatform_IsUnsubmitted, AppInterfacePlatform_IsSubmittedMotion, context) != 1U) {
        context->bound = 0U;
        return 0U;
    }
    return 1U;
}


/* 按真实依赖顺序接线；配置不发送HELLO、不启动运动或输出。 */
static AppInterfaceSensorPortContext s_sensor;
static AppInterfaceMotionPortContext s_motion;
static AppInterfaceInputPort s_input;
static AppInterfaceRestorePortContext s_restore;
static AppInterfaceTripPortContext s_trip;
static AppInterfacePlatformContext s_platform;
static AppInterfaceBindingStage s_stage;
static uint8_t s_attempted;

/* 线程内以UART前后观察夹住服务状态复制，变化返回PENDING。 */
AppInterfaceEngineeringPortResult AppInterfaceBinding_ReadSensorResourceFacts(
    AppInterfaceSensorResourceFacts *out_facts)
{
    SensorSafeUart6EngineeringResourceSnapshot before = {0}, after = {0};
    const SensorSafeServiceContext *service;
    size_t index;
    uint32_t primask;
    _Static_assert(SENSOR_SAFE_ENDPOINT_COUNT <= 32U, "resource endpoint mask width");
    if (out_facts == NULL) { return APP_INTERFACE_ENGINEERING_PORT_NOT_READY; }
    (void)memset(out_facts, 0, sizeof(*out_facts));
    if ((AppInterfaceContext_IsThread() != 1U) ||
        (s_stage != APP_INTERFACE_BINDING_READY) || (s_sensor.initialized != 1U) ||
        (s_sensor.service == NULL) || (s_sensor.service->initialized != 1U) ||
        (SensorSafeUart6_ReadEngineeringResourceSnapshot(&before) != SENSOR_SAFE_OK) ||
        (before.observation_valid != 1U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    service = s_sensor.service;
    /* Service只有该线程写者；ISR仅改UART暂存。用前后UART观察夹住服务复制，接收变化返回PENDING，不造中立快照。 */
    primask = __get_PRIMASK();
    __disable_irq();
    out_facts->service_initialized = service->initialized;
    out_facts->bus_state = (uint32_t)service->bus.state;
    out_facts->active_endpoint_index = service->bus.active_endpoint_index;
    out_facts->pending_active = service->bus.pending.active;
    out_facts->silence_pending = service->bus.silence_pending;
    out_facts->monitor_armed = service->monitor.armed;
    out_facts->monitor_valid = service->monitor.valid;
    for (index = 0U; index < SENSOR_SAFE_ENDPOINT_COUNT; ++index) {
        const SensorSafeEndpointContext *endpoint = &service->bus.endpoints[index];
        const uint32_t bit = UINT32_C(1) << index;
        if (endpoint->configured != 0U) {
            out_facts->configured_mask |= bit;
            if (endpoint->identified != 0U) { out_facts->identified_mask |= bit; }
            if (endpoint->start_used != 0U) { out_facts->started_mask |= bit; }
            if (endpoint->silent_confirmed != 0U) { out_facts->silent_mask |= bit; }
            out_facts->session_id[index] = endpoint->session_id;
        }
    }
    __set_PRIMASK(primask);
    if ((SensorSafeUart6_ReadEngineeringResourceSnapshot(&after) != SENSOR_SAFE_OK) ||
        (after.observation_valid != 1U)) {
        (void)memset(out_facts, 0, sizeof(*out_facts));
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if (memcmp(&before, &after, sizeof(before)) != 0) {
        (void)memset(out_facts, 0, sizeof(*out_facts));
        return APP_INTERFACE_ENGINEERING_PORT_PENDING;
    }
    if (out_facts->configured_mask == 0U) {
        (void)memset(out_facts, 0, sizeof(*out_facts));
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    out_facts->uart6 = after;
    out_facts->observation_valid = 1U;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 将当前真实传感器资源观察交回唯一协调器。 */
AppInterfaceEngineeringPortResult AppInterfaceBinding_ObserveSensorResources(void)
{
    return AppInterfacePlatform_ObserveResources(&s_platform);
}

/* 取消清理沿既有组合端口保留原票；错误也保留部分结果，不从空值创造持有权。 */
AppInterfaceEngineeringPortResult AppInterfaceBinding_AcquireHandoverCancel(AppInterfaceEngineeringActivity *activity)
{
    AppInterfaceEngineeringPortResult result;
    if (activity == NULL) { return APP_INTERFACE_ENGINEERING_PORT_NOT_READY; }
    (void)memset(activity, 0, sizeof(*activity));
    if (AppInterfaceContext_IsThread() != 1U || s_stage != APP_INTERFACE_BINDING_READY ||
        s_platform.bound != 1U || s_platform.activity_held != 0U) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    result = AppInterfaceBoardCoordinator_TakeCancelledGrant(activity);
    if (activity->owner != NULL && activity->ticket != 0U && activity->generation != 0U) {
        s_platform.activity = *activity; s_platform.activity_held = 1U;
        s_platform.resource_fault_reported = 0U; s_platform.input_ready = 0U; s_platform.start_active = 0U;
        if (AppInterfaceInputPort_BindActivity(&s_input, activity) != APP_INTERFACE_ENGINEERING_PORT_OK &&
            result == APP_INTERFACE_ENGINEERING_PORT_OK) { result = APP_INTERFACE_ENGINEERING_PORT_FAILED; }
    }
    s_platform.last_result = result;
    return result;
}

/* 已取消交接只激活真实接收及HELLO/STOP清理，复用原静默流程和固定窗口。 */
AppInterfaceEngineeringPortResult AppInterfaceBinding_PollHandoverCancelSilence(
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action)
{
    AppInterfaceRecoveryCleanupWindow window = {0};
    AppInterfaceEngineeringPortResult result;
    if (AppInterfaceContext_IsThread() != 1U || s_stage != APP_INTERFACE_BINDING_READY ||
        s_input.invalidated != 1U || s_input.accepted.valid != 0U || action == NULL ||
        action->type != SAFETY_RUNTIME_ACTION_RESTORE_READY ||
        AppInterfaceBoardCoordinator_ReadHandoverCancelWindow(activity, &window) != APP_INTERFACE_OWNER_OK) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if (s_sensor.action_present == 0U) {
        result = AppInterfaceBoardCoordinator_RegisterCancelSensor(activity, action);
        if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
        s_sensor.activity = *activity; s_sensor.action = *action; s_sensor.action_present = 1U;
        s_sensor.issued_at_ms = window.issued_at_ms; s_sensor.deadline_ms = window.deadline_ms;
        s_sensor.last_now_ms = window.issued_at_ms; s_sensor.phase = APP_INTERFACE_SENSOR_PHASE_STOP_WINDOW;
        /* 原Activate复核Profile/owner/USART6，失败即交上层收容，不重试本次接收激活。 */
        s_sensor.last_result = AppInterfaceSensorPort_Activate(&s_sensor);
        if (s_sensor.last_result != SENSOR_SAFE_OK) { return APP_INTERFACE_ENGINEERING_PORT_FAILED; }
    } else if (!AppInterfaceEngineering_SameActivity(activity, &s_sensor.activity) ||
        s_sensor.action.action_id != action->action_id || SensorSafeUart6_IsActive() != 1U) {
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    return AppInterfaceSensorPort_PollRecoverySilence(&s_sensor, activity);
}

/* 人工恢复只推进HELLO/STOP静默，不授业务数据。 */
AppInterfaceEngineeringPortResult AppInterfaceBinding_PollRecoverySilence(
    const AppInterfaceEngineeringActivity *activity)
{
    if ((AppInterfaceContext_IsThread() != 1U) || (s_stage != APP_INTERFACE_BINDING_READY) ||
        (s_input.invalidated != 1U) || (s_input.accepted.valid != 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    return AppInterfaceSensorPort_PollRecoverySilence(&s_sensor, activity);
}

/* 查询私有诊断流状态，不改变服务或输入发布。 */
uint8_t AppInterfaceBinding_IsRecoveryProbeActive(void)
{
    return (uint8_t)((s_stage == APP_INTERFACE_BINDING_READY) && (s_input.invalidated == 1U) &&
        (s_input.accepted.valid == 0U) && AppInterfaceSensorPort_IsRecoveryProbeActive(&s_sensor));
}

/* 推进原私有诊断源并验收质量，不发布业务样本。 */
AppInterfaceEngineeringPortResult AppInterfaceBinding_PollRecoveryProbe(
    const AppInterfaceEngineeringActivity *activity, SensorSafeSnapshot *metadata)
{
    const AppInterfaceInputPortConfig *input = &s_platform.config.input_template;
    if ((AppInterfaceContext_IsThread() != 1U) || (s_stage != APP_INTERFACE_BINDING_READY) ||
        (s_input.invalidated != 1U) || (s_input.accepted.valid != 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    return AppInterfaceSensorPort_PollRecoveryProbe(&s_sensor, activity,
        input->CheckSignalQuality, input->quality_context, metadata);
}

/* 终止私有诊断流仍须实际STOP，不清待决事务。 */
AppInterfaceEngineeringPortResult AppInterfaceBinding_AbortRecoveryProbe(
    const AppInterfaceEngineeringActivity *activity)
{
    if ((AppInterfaceContext_IsThread() != 1U) || (s_stage != APP_INTERFACE_BINDING_READY)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    return AppInterfaceSensorPort_AbortRecoveryProbe(&s_sensor, activity);
}

/* 交接前绑定原参数坐标投影，活动/未清旧会话拒绝。 */
AppInterfaceEngineeringPortResult AppInterfaceBinding_SetPositionConversion(
    const SafetyPositionCoordinateConversion *conversion)
{
    int64_t origin = 0;
    if ((AppInterfaceContext_IsThread() != 1U) || (conversion == NULL) ||
        (s_stage != APP_INTERFACE_BINDING_READY) || (s_platform.initialized != 1U) ||
        (AppInterfaceEngineering_IsActive() != 0U) || (s_platform.input_ready != 0U) ||
        (s_input.accepted.valid != 0U) ||
        ((s_input.initialized == 1U) && (s_input.invalidated != 1U)) ||
        (SafetyPositionCoordinate_Convert(conversion, conversion->raw_baseline_count,
            &origin) != SAFETY_POSITION_COORDINATE_RESULT_OK) ||
        (origin != conversion->engineering_origin)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    s_platform.config.input_template.position_conversion = *conversion;
    s_motion.position_conversion = *conversion;
    s_motion.model_position_valid = 0U;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/*
 * 函数用途：读取原输入owner同票验收来源，动作路径可登记真实过期。
 * 调用场景：结果准备/提交传1；结果查询传0，不在查询中排故障或触发动作。
 * 关键约束：先核原会话和来源身份，不重采样；到期仍返回未就绪，锁存不代表结果可用。
 */
AppInterfaceEngineeringPortResult AppInterfaceBinding_ReadResultSource(
    const AppInterfaceEngineeringActivity *activity, uint64_t now_ms, uint8_t latch_expiry,
    AppInterfaceInputAcceptedSource *source)
{
    const SensorSafeServiceContext *service = s_sensor.service;
    if (source == NULL) { return APP_INTERFACE_ENGINEERING_PORT_NOT_READY; }
    (void)memset(source, 0, sizeof(*source));
    /* 排队意图立即撤销，不等下一Tick消费取消/故障；该纯守卫不调provider、不清STOP债务。 */
    if ((AppInterfaceContext_IsThread() != 1U) || (activity == NULL) || (latch_expiry > 1U) ||
        (AppInterfaceEngineering_ShouldInvalidateSamples() != 0U) ||
        (s_stage != APP_INTERFACE_BINDING_READY) || (s_input.initialized != 1U) ||
        (s_input.invalidated != 0U) || (s_input.accepted.valid != 1U) ||
        !AppInterfaceEngineering_SameActivity(activity, &s_input.config.activity) ||
        (now_ms < s_input.accepted.observed_at_ms) ||
        (s_input.accepted.valid_until_ms <= s_input.accepted.observed_at_ms) || (service == NULL) ||
        (service->monitor.armed != 1U) || (service->monitor.valid != 1U) ||
        (service->monitor.expected_session_id != s_input.accepted.identity.session_id) ||
        (service->bus.active_endpoint_index != s_sensor.endpoint_index) ||
        (s_sensor.endpoint_index >= SENSOR_SAFE_ENDPOINT_COUNT) ||
        (service->bus.endpoints[s_sensor.endpoint_index].session_id !=
            s_input.accepted.identity.session_id)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if (now_ms >= s_input.accepted.valid_until_ms) {
        /* 只在明确动作调用中登记；原核负责撤结果、报警和停机，不能用过期来源继续提交。 */
        if (latch_expiry == 1U) {
            (void)AppInterfaceEngineering_ReportInputSnapshotTimeout(activity);
        }
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    *source = s_input.accepted;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 保持原owner返回语义，失败不改为成功。 */
static AppInterfaceEngineeringPortResult BindingOwner_Map(AppInterfaceOwnerResult result)
{
    switch (result) {
        case APP_INTERFACE_OWNER_OK: return APP_INTERFACE_ENGINEERING_PORT_OK;
        case APP_INTERFACE_OWNER_PENDING: return APP_INTERFACE_ENGINEERING_PORT_PENDING;
        case APP_INTERFACE_OWNER_NOT_READY: return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
        default: return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
}

/* 使用应用原单调时钟，不创造后备时间。 */
static uint8_t BindingOwner_ReadTime(uint64_t *now_ms)
{
    return (uint8_t)((AppInterfaceContext_IsThread() == 1U) &&
        (App_CaptureInterfaceMonotonicClock(NULL, now_ms) == 1U));
}

/* 仅投影同一已授票，不能从普通活动重签安全票。 */
static AppInterfaceOwnerTicket BindingOwner_Ticket(
    const AppInterfaceEngineeringActivity *activity)
{
    AppInterfaceOwnerTicket ticket = {0};
    if (activity != NULL) {
        ticket.owner = activity->owner;
        ticket.ticket = activity->ticket;
        ticket.generation = activity->generation;
        ticket.domain = APP_INTERFACE_OWNER_BOARD;
    }
    return ticket;
}

/* 消费协调器已有真实授票，不再次Acquire资源。 */
static AppInterfaceEngineeringPortResult BindingOwner_Acquire(void *opaque,
    const SafetyRuntimeConfig *config, AppInterfaceEngineeringActivity *out_activity)
{
    AppInterfaceOwner *owner = opaque;
    SafetyConfigSnapshot snapshot = {0};
    AppInterfaceEngineeringPortResult result;
    if (out_activity != NULL) { (void)memset(out_activity, 0, sizeof(*out_activity)); }
    if ((owner == NULL) || (config == NULL) || (out_activity == NULL) ||
        (owner->config.domain != APP_INTERFACE_OWNER_BOARD) ||
        (SafetyConfigSnapshot_Capture(&snapshot) != SAFETY_CONFIG_SNAPSHOT_RESULT_OK)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    /* 实际协调器已持久意图、排空旧owner并提升真实资源；只消费一次授票，不再Acquire分配第二运行身份。 */
    result = AppInterfaceBoardCoordinator_TakeReadyGrant(config, out_activity);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    if ((out_activity->owner != owner) ||
        (owner->acquired.config_generation != snapshot.source_param_generation)) {
        AppInterfaceOwner_LatchFault(owner, UINT32_C(0x4F570006));
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 核实际owner持有权，不能单独授权测量。 */
static AppInterfaceEngineeringPortResult BindingOwner_Check(void *opaque,
    const AppInterfaceEngineeringActivity *activity)
{
    AppInterfaceOwnerTicket ticket = BindingOwner_Ticket(activity);
    uint64_t now_ms = 0U;
    if (BindingOwner_ReadTime(&now_ms) != 1U) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if ((opaque != NULL) &&
        (((AppInterfaceOwner *)opaque)->phase == APP_INTERFACE_OWNER_FAULT_LOCKED)) {
        return BindingOwner_Map(AppInterfaceOwner_CheckContainment(opaque, &ticket, now_ms));
    }
    return BindingOwner_Map(AppInterfaceOwner_Check(opaque, &ticket, now_ms));
}

/* 核独立测量权限，故障持有权不能穿透。 */
static AppInterfaceEngineeringPortResult BindingOwner_CheckMeasurement(void *opaque,
    const AppInterfaceEngineeringActivity *activity, const SafetyConfigSnapshot *expected_config)
{
    AppInterfaceOwnerTicket ticket = BindingOwner_Ticket(activity);
    uint64_t now_ms = 0U;
    if ((opaque == NULL) || (AppInterfaceEngineering_IsHandoverCancel() != 0U) ||
        (((AppInterfaceOwner *)opaque)->phase != APP_INTERFACE_OWNER_ACTIVE) ||
        !AppInterfaceBoardCoordinator_MatchesMeasurementConfig(opaque, expected_config) ||
        (BindingOwner_ReadTime(&now_ms) != 1U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    return BindingOwner_Map(AppInterfaceOwner_Check(opaque, &ticket, now_ms));
}

/* 核原恢复动作权限，不因恢复输出而开放测量。 */
static AppInterfaceEngineeringPortResult BindingOwner_CheckRestore(void *opaque,
    const AppInterfaceEngineeringActivity *activity)
{
    AppInterfaceOwner *owner = opaque;
    AppInterfaceOwnerTicket ticket = BindingOwner_Ticket(activity);
    uint64_t now_ms = 0U;
    if (owner != NULL && AppInterfaceOwner_RecoveryRestoreAuthorized(owner) && BindingOwner_ReadTime(&now_ms) == 1U) {
        return BindingOwner_Map(AppInterfaceOwner_Check(owner, &ticket, now_ms));
    }
    if ((owner == NULL) || (owner->first_fault_code != 0U) ||
        ((owner->phase != APP_INTERFACE_OWNER_ACTIVE) &&
         (owner->phase != APP_INTERFACE_OWNER_RESTORING)) ||
        (BindingOwner_ReadTime(&now_ms) != 1U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    return BindingOwner_Map(AppInterfaceOwner_Check(owner, &ticket, now_ms));
}

/* 仅原owner确认恢复后释放同一票，不重开旧命令。 */
static AppInterfaceEngineeringPortResult BindingOwner_Release(void *opaque,
    const AppInterfaceEngineeringActivity *activity)
{
    AppInterfaceOwnerTicket ticket = BindingOwner_Ticket(activity);
    uint64_t now_ms = 0U;
    if (BindingOwner_ReadTime(&now_ms) != 1U) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    return BindingOwner_Map(AppInterfaceOwner_Release(opaque, &ticket, now_ms));
}

/* 投影原完整恢复回执，不以布尔值拼成功证明。 */
static void BindingOwner_ProjectReceipt(const AppInterfaceOwnerReceipt *source,
    AppInterfaceRestoreReceipt *destination)
{
    (void)memset(destination, 0, sizeof(*destination));
    destination->authority_owner = source->activity.owner;
    destination->activity.owner = source->activity.owner;
    destination->activity.ticket = source->activity.ticket;
    destination->activity.generation = source->activity.generation;
    destination->stage = source->committed ? APP_INTERFACE_RESTORE_RECEIPT_COMMITTED :
        APP_INTERFACE_RESTORE_RECEIPT_ORDINARY;
    destination->action_id = source->action_id;
    destination->issued_at_ms = source->issued_at_ms;
    destination->deadline_ms = source->deadline_ms;
    destination->operation_id = source->operation_id;
    destination->captured_at_ms = source->captured_at_ms;
    destination->durable_closed_id = source->durable_closed_id;
    destination->ram_publication_id = source->ram_publication_id;
    destination->ordinary_mode_generation = source->config_generation;
    destination->resource_generation = source->resource_generation;
    destination->output_generation = source->output_generation;
    destination->facts = APP_INTERFACE_RESTORE_FACT_ORDINARY_MODE |
        APP_INTERFACE_RESTORE_FACT_RESOURCES | APP_INTERFACE_RESTORE_FACT_OUTPUTS;
    if (source->committed == 1U) {
        destination->facts |= APP_INTERFACE_RESTORE_FACT_DURABLE_CLOSED |
            APP_INTERFACE_RESTORE_FACT_RAM_PUBLISHED;
    }
}

/* 转接原owner开始受控恢复，保持原动作窗口。 */
static AppInterfaceEngineeringPortResult BindingOwner_BeginRestore(void *opaque,
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action,
    uint64_t issued_at_ms, uint64_t deadline_ms)
{
    AppInterfaceOwnerTicket ticket = BindingOwner_Ticket(activity);
    uint64_t now_ms = 0U;
    if ((action == NULL) || (BindingOwner_ReadTime(&now_ms) != 1U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    return BindingOwner_Map(AppInterfaceOwner_BeginRestore(opaque, &ticket,
        action->action_id, issued_at_ms, deadline_ms, now_ms));
}

/* 轮询同一恢复事务，不造电机/输出完成。 */
static AppInterfaceEngineeringPortResult BindingOwner_PollRestore(void *opaque,
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action,
    uint64_t now_ms, AppInterfaceRestoreReceipt *out_receipt)
{
    AppInterfaceOwnerTicket ticket = BindingOwner_Ticket(activity);
    AppInterfaceOwnerReceipt receipt = {0};
    AppInterfaceOwnerResult result;
    if (out_receipt != NULL) { (void)memset(out_receipt, 0, sizeof(*out_receipt)); }
    if ((action == NULL) || (out_receipt == NULL)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    result = AppInterfaceOwner_PollRestore(opaque, &ticket, now_ms, &receipt);
    if (result == APP_INTERFACE_OWNER_OK) {
        if (receipt.action_id != action->action_id) {
            return APP_INTERFACE_ENGINEERING_PORT_FAILED;
        }
        BindingOwner_ProjectReceipt(&receipt, out_receipt);
    }
    return BindingOwner_Map(result);
}

/* 由原恢复回执发起提交，不建立第二结果owner。 */
static AppInterfaceEngineeringPortResult BindingOwner_BeginCommit(void *opaque,
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action,
    const AppInterfaceRestoreReceipt *ordinary_receipt)
{
    AppInterfaceOwnerTicket ticket = BindingOwner_Ticket(activity);
    AppInterfaceOwnerReceipt receipt = {0};
    uint64_t now_ms = 0U;
    const uint32_t expected_facts = APP_INTERFACE_RESTORE_FACT_ORDINARY_MODE |
        APP_INTERFACE_RESTORE_FACT_RESOURCES | APP_INTERFACE_RESTORE_FACT_OUTPUTS;
    if ((action == NULL) || (ordinary_receipt == NULL) ||
        (ordinary_receipt->authority_owner != opaque) ||
        (ordinary_receipt->stage != APP_INTERFACE_RESTORE_RECEIPT_ORDINARY) ||
        (ordinary_receipt->action_id != action->action_id) ||
        (ordinary_receipt->facts != expected_facts) ||
        (BindingOwner_ReadTime(&now_ms) != 1U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    receipt.activity = BindingOwner_Ticket(&ordinary_receipt->activity);
    receipt.domain = APP_INTERFACE_OWNER_BOARD;
    receipt.action_id = ordinary_receipt->action_id;
    receipt.operation_id = ordinary_receipt->operation_id;
    receipt.issued_at_ms = ordinary_receipt->issued_at_ms;
    receipt.deadline_ms = ordinary_receipt->deadline_ms;
    receipt.captured_at_ms = ordinary_receipt->captured_at_ms;
    receipt.durable_closed_id = ordinary_receipt->durable_closed_id;
    receipt.ram_publication_id = ordinary_receipt->ram_publication_id;
    receipt.config_generation = ordinary_receipt->ordinary_mode_generation;
    receipt.resource_generation = ordinary_receipt->resource_generation;
    receipt.output_generation = ordinary_receipt->output_generation;
    return BindingOwner_Map(AppInterfaceOwner_BeginCommit(opaque, &ticket, &receipt, now_ms));
}

/* 轮询真实提交，最终发布见证后不追加I/O。 */
static AppInterfaceEngineeringPortResult BindingOwner_PollCommit(void *opaque,
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action,
    uint64_t now_ms, AppInterfaceRestoreReceipt *out_receipt)
{
    AppInterfaceOwnerTicket ticket = BindingOwner_Ticket(activity);
    AppInterfaceOwnerReceipt receipt = {0};
    AppInterfaceOwnerResult result;
    if (out_receipt != NULL) { (void)memset(out_receipt, 0, sizeof(*out_receipt)); }
    if ((action == NULL) || (out_receipt == NULL)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    result = AppInterfaceOwner_PollCommit(opaque, &ticket, now_ms, &receipt);
    if (result == APP_INTERFACE_OWNER_OK) {
        if (receipt.action_id != action->action_id) {
            return APP_INTERFACE_ENGINEERING_PORT_FAILED;
        }
        BindingOwner_ProjectReceipt(&receipt, out_receipt);
    }
    return BindingOwner_Map(result);
}

/* 只读原owner提交回执，不重构成功值。 */
static AppInterfaceEngineeringPortResult BindingOwner_ReadReceipt(void *opaque,
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action,
    AppInterfaceRestoreReceiptStage stage, AppInterfaceRestoreReceipt *out_receipt)
{
    AppInterfaceOwnerTicket ticket = BindingOwner_Ticket(activity);
    AppInterfaceOwnerReceipt receipt = {0};
    AppInterfaceOwnerResult result;
    uint64_t now_ms = 0U;
    if (out_receipt != NULL) { (void)memset(out_receipt, 0, sizeof(*out_receipt)); }
    if ((action == NULL) || (out_receipt == NULL) ||
        (BindingOwner_ReadTime(&now_ms) != 1U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    result = AppInterfaceOwner_ReadReceipt(opaque, &ticket, now_ms, &receipt);
    if (result == APP_INTERFACE_OWNER_OK) {
        const AppInterfaceRestoreReceiptStage actual_stage = receipt.committed ?
            APP_INTERFACE_RESTORE_RECEIPT_COMMITTED : APP_INTERFACE_RESTORE_RECEIPT_ORDINARY;
        if ((receipt.action_id != action->action_id) || (actual_stage != stage)) {
            return APP_INTERFACE_ENGINEERING_PORT_FAILED;
        }
        BindingOwner_ProjectReceipt(&receipt, out_receipt);
    }
    return BindingOwner_Map(result);
}

/* 绑定唯一owner到原基础设施，不替换为RAM板级provider。 */
AppInterfaceEngineeringPortResult AppInterfaceBinding_AttachOwner(
    AppInterfaceBindingConfig *config, AppInterfaceOwner *owner)
{
    if ((config == NULL) || (owner == NULL) || (owner->initialized != 1U) ||
        (owner->config.domain != APP_INTERFACE_OWNER_BOARD) ||
        (owner->config.Clock == NULL) ||
        (owner->phase != APP_INTERFACE_OWNER_IDLE) || (owner->cleanup_required != 0U) ||
        (AppInterfaceContext_IsThread() != 1U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    config->infrastructure.AcquireSafetyActivity = BindingOwner_Acquire;
    config->infrastructure.CheckSafetyActivity = BindingOwner_Check;
    config->infrastructure.CheckSafetyMeasurement = BindingOwner_CheckMeasurement;
    config->infrastructure.CheckSafetyRestore = BindingOwner_CheckRestore;
    config->infrastructure.ReleaseSafetyActivity = BindingOwner_Release;
    config->infrastructure_context = owner;
    config->restore.restore_authority_owner = owner;
    config->restore.ops.BeginOrdinaryRestore = BindingOwner_BeginRestore;
    config->restore.ops.PollOrdinaryRestore = BindingOwner_PollRestore;
    config->restore.ops.BeginCommitRestore = BindingOwner_BeginCommit;
    config->restore.ops.PollCommitRestore = BindingOwner_PollCommit;
    config->restore.ops.ReadReceipt = BindingOwner_ReadReceipt;
    config->restore.provider_context = owner;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

__attribute__((weak)) const AppInterfaceBindingConfig *AppInterfaceBinding_GetBootConfig(void)
{
    return NULL;
}

/* 读取装配阶段供诊断，不执行设备操作。 */
AppInterfaceBindingStage AppInterfaceBinding_GetStage(void)
{
    return s_stage;
}

/* 复制显式原生合同并准备端口，缺项继续拒绝。 */
AppInterfaceEngineeringPortResult AppInterfaceBinding_Configure(
    const AppInterfaceBindingConfig *config)
{
    AppInterfaceEngineeringPortResult result;
    SensorSafeResult sensor_result;
    AppInterfaceRestorePortConfig restore = {0};
    AppInterfaceTripPortConfig trip = {0};
    AppInterfacePlatformConfig platform = {0};
    AppInterfaceInputPortConfig input = {0};

    if ((AppInterfaceContext_IsThread() == 0U) ||
        (config == NULL) || (s_attempted != 0U) ||
        (AppInterfaceEngineering_IsActive() != 0U) ||
        (config->uart_authority == NULL) || (config->identity == NULL) ||
        /* 身份尚待本地初始化时不得消耗一次装配机会或进入UART配置。 */
        (config->identity->initialized != 1U) ||
        (config->endpoints == NULL) || (config->endpoint_count == 0U) ||
        (config->endpoint_count > SENSOR_SAFE_ENDPOINT_COUNT) ||
        (config->endpoint_index >= config->endpoint_count) ||
        (config->output_ops == NULL) ||
        ((config->output_ops->Clock != App_CaptureInterfaceMonotonicClock) &&
         !AppInterfaceBoardOutput_UsesClock(config->output_ops, config->output_context,
             App_CaptureInterfaceMonotonicClock)) ||
        ((config->input.CheckSignalQuality == NULL) &&
         !AppInterfacePlatform_QualityContractPresent(&config->input.quality_contract)) ||
        (config->infrastructure.CheckSafetyActivity == NULL)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    s_attempted = 1U;
    s_stage = APP_INTERFACE_BINDING_UART;
    if (config->sensor.use_candidate_profile == 1U) {
        sensor_result = App_ConfigureInterfaceCandidateUart6(config->uart_authority,
            config->uart_authority_context, config->uart_tx_budget_ms,
            config->endpoints, &config->sensor.candidate_profile);
    } else {
        sensor_result = App_ConfigureInterfaceUart6(config->uart_authority,
            config->uart_authority_context, config->uart_tx_budget_ms,
            config->endpoints, config->endpoint_count);
    }
    if (sensor_result != SENSOR_SAFE_OK) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    s_stage = APP_INTERFACE_BINDING_SENSOR;
    result = App_PrepareInterfaceSensorPort(&s_sensor, config->identity,
        config->endpoint_index, config->infrastructure.CheckSafetyActivity,
        config->infrastructure_context, &config->sensor);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    s_stage = APP_INTERFACE_BINDING_MOTION;
    result = AppInterfaceMotionPort_Prepare(&s_motion,
        config->infrastructure.CheckSafetyActivity, config->infrastructure_context,
        App_CaptureInterfaceMonotonicClock, NULL, &config->motion);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    input = config->input;
    if (input.CheckSignalQuality == NULL) {
        input.CheckSignalQuality = AppInterfacePlatform_CheckSignalQuality;
        input.quality_context = &s_platform;
    }
    if (input.InvalidateSample == NULL) {
        input.InvalidateSample = AppInterfacePlatform_RevokeSample;
        input.invalidation_context = &s_platform;
    }
    /* 原运动下发与自有反馈也必须共用机械合同；仅缺回调时才接原端口默认实现。 */
    result = AppInterfaceMotionPort_BindInput(&s_motion, &input);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    s_stage = APP_INTERFACE_BINDING_RESTORE;
    restore = config->restore;
    restore.sensor_port = &s_sensor;
    restore.CheckActivity = config->infrastructure.CheckSafetyActivity;
    restore.activity_context = config->infrastructure_context;
    restore.clock_fn = App_CaptureInterfaceMonotonicClock;
    restore.clock_context = NULL;
    result = AppInterfaceRestorePort_Prepare(&s_restore, &restore);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    s_stage = APP_INTERFACE_BINDING_TRIP;
    trip.motion_port = &s_motion;
    trip.sensor_port = &s_sensor;
    trip.input_port = &s_input;
    trip.output_context = config->output_context;
    trip.CheckActivity = config->infrastructure.CheckSafetyActivity;
    trip.activity_context = config->infrastructure_context;
    trip.clock_fn = App_CaptureInterfaceMonotonicClock;
    trip.clock_context = NULL;
    result = AppInterfaceTripPort_Prepare(&s_trip, &trip);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return result; }
    s_stage = APP_INTERFACE_BINDING_PLATFORM;
    platform.motion = &s_motion;
    platform.sensor = &s_sensor;
    platform.input = &s_input;
    platform.restore = &s_restore;
    platform.trip = &s_trip;
    platform.input_template = input;
    platform.output_ops = config->output_ops;
    platform.output_context = config->output_context;
    platform.runtime_limits = config->runtime_limits;
    platform.infrastructure = config->infrastructure;
    platform.infrastructure_context = config->infrastructure_context;
    if (AppInterfacePlatform_Bind(&s_platform, &platform) != 1U) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    s_stage = APP_INTERFACE_BINDING_READY;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 应用初始化只装配一次，缺真实配置不补假值。 */
void AppInterfaceBinding_Init(void)
{
    const AppInterfaceBindingConfig *config;
    if (s_attempted != 0U) { return; }
    config = AppInterfaceBinding_GetBootConfig();
    if (config != NULL) { (void)AppInterfaceBinding_Configure(config); }
}
