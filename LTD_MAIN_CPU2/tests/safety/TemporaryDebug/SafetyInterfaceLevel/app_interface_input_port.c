/* 只消费SensorSafe、编码器与驱动真实观测；任何缺项均不生成SAMPLE_READY。 */
#include "app_interface_input_port.h"

#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)

#include <limits.h>
#include <string.h>

/* 比较Profile身份和版本，不以设备类型相同替代。 */
static uint8_t AppInterfaceInputPort_SameProfile(const SensorSafeProfileKey *left,
    const SensorSafeProfileKey *right)
{
    return (uint8_t)((left->sensor_type == right->sensor_type) &&
        (left->profile_id == right->profile_id) &&
        (left->profile_version == right->profile_version) &&
        (left->safety_function_id == right->safety_function_id));
}

/* 比较同一会话/事务来源，旧帧不能当新输入。 */
static uint8_t AppInterfaceInputPort_SameIdentity(
    const AppInterfaceInputIdentity *left, const AppInterfaceInputIdentity *right)
{
    return (uint8_t)((left->device_id == right->device_id) &&
        (left->session_id == right->session_id) &&
        (left->source_address == right->source_address) &&
        (left->profile_config_crc32 == right->profile_config_crc32) &&
        (left->safety_param_crc32 == right->safety_param_crc32) &&
        AppInterfaceInputPort_SameProfile(&left->profile_key, &right->profile_key));
}

/* 采样前核原活动及Profile绑定，不签发硬件权限。 */
static AppInterfaceEngineeringPortResult AppInterfaceInputPort_CheckBinding(
    const AppInterfaceInputPortConfig *config,
    const AppInterfaceEngineeringActivity *activity)
{
    AppInterfaceInputIdentity identity = {0};
    AppInterfaceEngineeringPortResult result;

    if (!AppInterfaceEngineering_SameActivity(&config->activity, activity)) {
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    result = config->ReadIdentity(config->identity_context, activity, &identity);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
        return result;
    }
    return AppInterfaceInputPort_SameIdentity(&identity, &config->identity) ?
        APP_INTERFACE_ENGINEERING_PORT_OK : APP_INTERFACE_ENGINEERING_PORT_FAILED;
}

/* 核快照来源与当前身份一致，不混用历史帧。 */
static uint8_t AppInterfaceInputPort_MatchesSnapshot(
    const AppInterfaceInputIdentity *identity, const SensorSafeSnapshot *snapshot)
{
    return (uint8_t)((identity->session_id == snapshot->session_id) &&
        (identity->source_address == snapshot->source_address) &&
        (identity->profile_config_crc32 == snapshot->profile_config_crc32) &&
        (identity->safety_param_crc32 == snapshot->safety_param_crc32) &&
        AppInterfaceInputPort_SameProfile(&identity->profile_key, &snapshot->profile_key));
}

/* START前绑定已授活动，不建立虚假输入会话。 */
AppInterfaceEngineeringPortResult AppInterfaceInputPort_BindActivity(
    AppInterfaceInputPort *context, const AppInterfaceEngineeringActivity *activity)
{
    if ((context == NULL) || (activity == NULL) || (activity->owner == NULL) ||
        (activity->ticket == 0U) || (activity->ticket == UINT64_MAX) ||
        (activity->generation == 0U) || (activity->generation == UINT32_MAX)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if ((context->activity_bound == 1U) &&
        AppInterfaceEngineering_SameActivity(activity, &context->config.activity)) {
        return APP_INTERFACE_ENGINEERING_PORT_OK;
    }
    if ((context->initialized == 1U) && (context->invalidated != 1U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    (void)memset(context, 0, sizeof(*context));
    context->config.activity = *activity;
    context->activity_bound = 1U;
    context->invalidated = 1U;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 一次性准备输入组合合同，缺时间/质量/换算拒绝。 */
uint8_t AppInterfaceInputPort_Init(AppInterfaceInputPort *context,
    const AppInterfaceInputPortConfig *config,
    const AppInterfaceInputReaders *readers)
{
    const AppInterfaceInputMotionPolicy *policy;
    int64_t converted = 0;

    if (context == NULL) {
        return 0U;
    }
    (void)memset(context, 0, sizeof(*context));
    if ((config == NULL) || (config->clock_fn == NULL) || (config->ReadIdentity == NULL) ||
        (config->CheckSignalQuality == NULL) || (config->CheckMotion == NULL) ||
        (config->activity.owner == NULL) || (config->activity.ticket == 0U) ||
        (config->activity.generation == 0U) || (config->identity.device_id == 0U) ||
        (config->identity.session_id == 0U) || (config->identity.source_address == 0U) ||
        (config->maximum_frequency_age_ms == 0U) ||
        (config->maximum_position_age_ms == 0U) ||
        (config->maximum_motion_age_ms == 0U) ||
        (config->maximum_capture_skew_ms == 0U)) {
        return 0U;
    }
    if ((config->identity.profile_key.sensor_type != SENSOR_SAFE_DM4_SENSOR_TYPE) ||
        (config->identity.profile_key.profile_id != SENSOR_SAFE_DM4_PROFILE_ID) ||
        (config->identity.profile_key.profile_version != SENSOR_SAFE_DM4_PROFILE_VERSION) ||
        (config->identity.profile_key.safety_function_id != SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER)) {
        return 0U;
    }
    policy = &config->motion_policy;
    if ((policy->diagnostic_masks_approved != 1U) ||
        (policy->direction_and_speed_approved != 1U) ||
        ((policy->up_raw_velocity_sign != 1) && (policy->up_raw_velocity_sign != -1)) ||
        (policy->minimum_moving_raw_velocity == 0U) ||
        (policy->maximum_raw_velocity < policy->minimum_moving_raw_velocity) ||
        (policy->maximum_raw_velocity > 0x00800000UL) ||
        (policy->maximum_speed_x100 == 0U) ||
        (SafetyPositionCoordinate_Convert(&config->position_conversion,
            config->position_conversion.raw_baseline_count, &converted) !=
            SAFETY_POSITION_COORDINATE_RESULT_OK)) {
        return 0U;
    }
    if ((readers == NULL) || (readers->ReadSensor == NULL) ||
        (readers->ObserveSensor == NULL) || (readers->ReadPosition == NULL) ||
        (readers->ReadMotion == NULL)) {
        return 0U;
    }
    context->readers = *readers;
    context->config = *config;
    context->activity_bound = 1U;
    context->initialized = 1U;
    return 1U;
}

/* 撤销原输入RAM发布，不等于远端STOP成功。 */
AppInterfaceEngineeringPortResult AppInterfaceInputPort_Invalidate(
    void *port_context, const AppInterfaceEngineeringActivity *activity)
{
    AppInterfaceInputPort *context = port_context;

    if ((context == NULL) || (activity == NULL) || (context->activity_bound != 1U) ||
        !AppInterfaceEngineering_SameActivity(&context->config.activity, activity)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    /* 失权仍需RAM清理；不能先靠当前硬件资格拦掉撤销，也不重签任何票。 */
    context->invalidated = 1U;
    context->accepted.valid = 0U;
    /* 本活动尚未建立输入会话或样本；只证明RAM发布为空，STOP/静默仍需真实事实。 */
    if (context->initialized != 1U) { return APP_INTERFACE_ENGINEERING_PORT_OK; }
    if (context->config.InvalidateSample == NULL) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    return context->config.InvalidateSample(context->config.invalidation_context,
        activity, &context->config.identity);
}

/*
 * 函数用途：组合输入真实到期时转入同一可恢复超时收容。
 * 调用场景：测量线程读到传感器陈旧，或读完位置/运动后发现任一年龄已到限。
 * 关键约束：复用当前活动核验和原故障入口；未获接收则失败，不把到期当作继续等新样本。
 */
static AppInterfaceEngineeringPortResult AppInterfaceInputPort_ReportExpired(
    const AppInterfaceEngineeringActivity *activity)
{
    return (AppInterfaceEngineering_ReportInputSnapshotTimeout(activity) == 1U) ?
        APP_INTERFACE_ENGINEERING_PORT_PENDING : APP_INTERFACE_ENGINEERING_PORT_FAILED;
}

/* 按同一观察窗组合传感器/位置/运动，缺项即拒绝。 */
AppInterfaceEngineeringPortResult AppInterfaceInputPort_ReadObserved(
    void *port_context, const AppInterfaceEngineeringActivity *activity,
    uint64_t call_now_ms, SafetyRuntimeSample *out_sample,
    uint64_t *out_observed_at_ms)
{
    AppInterfaceInputPort *context = port_context;
    AppInterfaceEngineeringActivity captured_activity;
    SensorSafeDm4Payload payload = {0};
    SensorSafeSnapshot metadata = {0};
    SensorSafeSnapshot final_metadata = {0};
    SensorSafeResult sensor_result;
    EncoderPositionSample position = {0};
    MotorCtrlMotionObservation motion = {0};
    SafetyFixedFrequencyDirection direction = SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED;
    AppInterfaceEngineeringPortResult result;
    const AppInterfaceInputPortConfig *config;
    uint64_t observed_at_ms = 0U;
    uint64_t started_at_ms = 0U;
    uint64_t frequency_origin_ms;
    uint64_t earliest_ms;
    uint64_t latest_ms;
    uint64_t frequency_age;
    uint64_t position_age;
    uint64_t motion_age;
    uint64_t combined_age;
    int64_t position_01mm = 0;
    uint32_t speed_x100 = 0U;

    if (out_sample != NULL) {
        (void)memset(out_sample, 0, sizeof(*out_sample));
    }
    if (out_observed_at_ms != NULL) {
        *out_observed_at_ms = 0U;
    }
    if ((context == NULL) || (activity == NULL) || (out_sample == NULL) ||
        (out_observed_at_ms == NULL) || (context->initialized != 1U) ||
        (context->invalidated != 0U) ||
        (call_now_ms == UINT64_MAX)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    context->accepted.valid = 0U;
    captured_activity = *activity;
    config = &context->config;
    result = AppInterfaceInputPort_CheckBinding(config, &captured_activity);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
        return result;
    }
    if ((config->clock_fn(config->clock_context, &started_at_ms) == 0U) ||
        (started_at_ms < call_now_ms) || (started_at_ms == UINT64_MAX)) {
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    if (context->invalidated != 0U) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    sensor_result = context->readers.ReadSensor(context->readers.context, &payload, &metadata);
    if (sensor_result == SENSOR_SAFE_DATA_STALE) {
        return AppInterfaceInputPort_ReportExpired(&captured_activity);
    }
    if (sensor_result != SENSOR_SAFE_OK) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if (!AppInterfaceInputPort_MatchesSnapshot(&config->identity, &metadata) ||
        (metadata.generation == 0U) ||
        (metadata.generation > SENSOR_SAFE_MONITOR_GENERATION_MAX_NORMAL) ||
        (metadata.sample_counter == SENSOR_SAFE_RUNTIME_SEQUENCE_INVALID) ||
        (metadata.sample_counter == SENSOR_SAFE_RUNTIME_SEQUENCE_TERMINAL) ||
        (metadata.profile_payload_len != SENSOR_SAFE_DM4_PAYLOAD_LEN) ||
        (SensorSafeProfileDm4_CheckStatus(&payload,
            config->identity.profile_key.safety_function_id) != SENSOR_SAFE_OK) ||
        ((payload.field_valid_mask & SENSOR_SAFE_DM4_LEVEL_REQUIRED_MASK) !=
            SENSOR_SAFE_DM4_LEVEL_REQUIRED_MASK)) {
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    result = config->CheckSignalQuality(config->quality_context, &payload, &metadata);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
        return result;
    }
    result = AppInterfaceInputPort_CheckBinding(config, &captured_activity);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
        return result;
    }
    if ((context->invalidated != 0U) ||
        (context->readers.ReadPosition(context->readers.context, &position) == 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if ((position.sample_sequence == 0U) ||
        (SafetyPositionCoordinate_Convert(&config->position_conversion,
            position.encoder_count, &position_01mm) != SAFETY_POSITION_COORDINATE_RESULT_OK) ||
        (position_01mm < INT32_MIN) || (position_01mm > INT32_MAX)) {
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    result = AppInterfaceInputPort_CheckBinding(config, &captured_activity);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
        return result;
    }
    /* 原生函数的NO_ERROR为0；任一SPI/寄存器读取错误都不能消费部分观测。 */
    if ((context->invalidated != 0U) ||
        (context->readers.ReadMotion(context->readers.context, config->clock_fn,
            config->clock_context, &motion) != 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    /* MotionPort统一核原始速度、诊断及换算；组合层只负责同窗时效和身份。 */
    result = config->CheckMotion(config->motion_context, &captured_activity,
        &motion, &config->motion_policy, &direction, &speed_x100);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
        return result;
    }
    result = AppInterfaceInputPort_CheckBinding(config, &captured_activity);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
        return result;
    }
    if (context->invalidated != 0U) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    /* 保留末次新鲜观察；只核同一份不可变发布，不再次解码DM4。 */
    sensor_result = context->readers.ObserveSensor(context->readers.context, &final_metadata);
    if (sensor_result == SENSOR_SAFE_DATA_STALE) {
        return AppInterfaceInputPort_ReportExpired(&captured_activity);
    }
    if (sensor_result != SENSOR_SAFE_OK) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if (!AppInterfaceInputPort_MatchesSnapshot(&config->identity, &final_metadata) ||
        (final_metadata.generation != metadata.generation) ||
        (final_metadata.stream_seq != metadata.stream_seq) ||
        (final_metadata.sample_counter != metadata.sample_counter) ||
        (final_metadata.rx_sof_time_ms != metadata.rx_sof_time_ms) ||
        (final_metadata.rx_complete_time_ms != metadata.rx_complete_time_ms) ||
        (final_metadata.data_age_ms != metadata.data_age_ms) ||
        (final_metadata.profile_payload_len != metadata.profile_payload_len) ||
        (memcmp(final_metadata.profile_payload, metadata.profile_payload,
            SENSOR_SAFE_DM4_PAYLOAD_LEN) != 0)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    result = AppInterfaceInputPort_CheckBinding(config, &captured_activity);
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) {
        return result;
    }
    if ((context->invalidated != 0U) ||
        !AppInterfaceEngineering_SameActivity(activity, &captured_activity) ||
        (config->clock_fn(config->clock_context, &observed_at_ms) == 0U) ||
        (observed_at_ms < started_at_ms) || (observed_at_ms == UINT64_MAX) ||
        (metadata.rx_complete_time_ms < metadata.rx_sof_time_ms) ||
        (observed_at_ms < metadata.rx_complete_time_ms) ||
        (metadata.rx_sof_time_ms < metadata.data_age_ms) ||
        (observed_at_ms < position.capture_at_ms) ||
        (motion.read_started_at_ms < started_at_ms) ||
        (motion.read_completed_at_ms < motion.read_started_at_ms) ||
        (observed_at_ms < motion.read_completed_at_ms)) {
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    /* 重新从同帧SOF和传感器年龄计算，绝不复用读取前的effective_age_ms。 */
    frequency_origin_ms = metadata.rx_sof_time_ms - metadata.data_age_ms;
    frequency_age = observed_at_ms - frequency_origin_ms;
    position_age = observed_at_ms - position.capture_at_ms;
    motion_age = observed_at_ms - motion.read_started_at_ms;
    if ((observed_at_ms >= metadata.expire_time_ms) ||
        (frequency_age >= config->maximum_frequency_age_ms) ||
        (position_age >= config->maximum_position_age_ms) ||
        (motion_age >= config->maximum_motion_age_ms)) {
        return AppInterfaceInputPort_ReportExpired(&captured_activity);
    }
    earliest_ms = frequency_origin_ms;
    latest_ms = frequency_origin_ms;
    if (position.capture_at_ms < earliest_ms) { earliest_ms = position.capture_at_ms; }
    if (motion.read_started_at_ms < earliest_ms) { earliest_ms = motion.read_started_at_ms; }
    if (position.capture_at_ms > latest_ms) { latest_ms = position.capture_at_ms; }
    if (motion.read_completed_at_ms > latest_ms) { latest_ms = motion.read_completed_at_ms; }
    combined_age = observed_at_ms - earliest_ms;
    if (((latest_ms - earliest_ms) > config->maximum_capture_skew_ms) ||
        (combined_age > UINT32_MAX)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    out_sample->frequency_hz_x1000 = payload.level_frequency_hz_x1000;
    out_sample->sample_counter = metadata.sample_counter;
    out_sample->data_age_ms = (uint32_t)combined_age;
    out_sample->position_01mm = (int32_t)position_01mm;
    out_sample->quality_ok = 1U;
    /* 保留本次已核对的精确值；结果发布不能之后重读位置，也不能从请求动作重造样本。 */
    if ((frequency_origin_ms > UINT64_MAX - config->maximum_frequency_age_ms) ||
        (position.capture_at_ms > UINT64_MAX - config->maximum_position_age_ms) ||
        (motion.read_started_at_ms > UINT64_MAX - config->maximum_motion_age_ms)) {
        (void)memset(out_sample, 0, sizeof(*out_sample));
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    context->accepted.valid_until_ms = metadata.expire_time_ms;
#define INPUT_EXPIRY(value) do { if ((value) < context->accepted.valid_until_ms) { \
    context->accepted.valid_until_ms = (value); } } while (0)
    INPUT_EXPIRY(frequency_origin_ms + config->maximum_frequency_age_ms);
    INPUT_EXPIRY(position.capture_at_ms + config->maximum_position_age_ms);
    INPUT_EXPIRY(motion.read_started_at_ms + config->maximum_motion_age_ms);
#undef INPUT_EXPIRY
    context->accepted.sample = *out_sample;
    context->accepted.identity = config->identity;
    context->accepted.sensor = metadata;
    context->accepted.position = position;
    context->accepted.motion = motion;
    context->accepted.observed_at_ms = observed_at_ms;
    context->accepted.valid = 1U;
    *out_observed_at_ms = observed_at_ms;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

#endif
