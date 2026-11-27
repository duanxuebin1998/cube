#include "flow-trials.h"

static const uint8_t *flow_wire;
static size_t flow_size, flow_used;
static uint64_t flow_sof, flow_end, flow_now;
static uint32_t flow_used_before_stop, flow_samples, flow_faults, flow_stops, flow_motion_count, flow_starts;
static uint32_t flow_fault_code, flow_sample_counter, flow_sample_age, flow_sample_frequency;
static uint64_t Flow_Actual[20];

static uint8_t Flow_Clock(void *arg, uint64_t *now)
{
    if (arg != NULL || now == NULL) { return 0U; }
    *now = flow_now;
    return 1U;
}
static SensorSafeResult Flow_Byte(uint8_t *byte, uint64_t *captured)
{
    if (flow_used >= flow_size) { return SENSOR_SAFE_TIMEOUT; }
    *byte = flow_wire[flow_used];
    *captured = flow_sof + (flow_end - flow_sof) * flow_used / (flow_size - 1U);
    ++flow_used;
    return SENSOR_SAFE_OK;
}
static uint8_t Flow_Position(EncoderPositionSample *out)
{
    memset(out, 0, sizeof(*out)); out->capture_at_ms = flow_now; return 1U;
}
static uint32_t Flow_Motion(MotorCtrlMotionObservation *out)
{
    memset(out, 0, sizeof(*out)); out->vzero = 1U;
    if (flow_stops) { ++flow_now; }
    out->read_started_at_ms = flow_now; out->read_completed_at_ms = flow_now; ++flow_motion_count;
    return NO_ERROR;
}
static uint32_t Flow_Stop(void)
{
    ++flow_stops; flow_used_before_stop=(uint32_t)flow_used; return NO_ERROR;
}
static SafetyRuntimeResult Flow_Runtime(const SafetyRuntimeEvent *event, SafetyRuntime *next, SafetyRuntimeAction *action)
{
    memset(action,0,sizeof(*action));
    switch (event->type) {
    case SAFETY_RUNTIME_EVENT_START_ACCEPTED:
        ++flow_starts; next->state = SAFETY_RUNTIME_STATE_SEARCHING; break;
    case SAFETY_RUNTIME_EVENT_SAMPLE_READY:
        ++flow_samples; flow_sample_counter=event->sample.sample_counter;
        flow_sample_age=event->sample.data_age_ms; flow_sample_frequency=event->sample.frequency_hz_x1000;
        next->state=SAFETY_RUNTIME_STATE_IDLE; break;
    case SAFETY_RUNTIME_EVENT_EXTERNAL_FAULT:
        ++flow_faults; flow_fault_code=event->external_fault_code; next->state=SAFETY_RUNTIME_STATE_FAULT_LOCKED; break;
    default: return SAFETY_RUNTIME_RESULT_INVALID_ARGUMENT;
    }
    return SAFETY_RUNTIME_RESULT_OK;
}
static void Flow_Load(const uint8_t *bytes, size_t count, uint64_t sof, uint64_t end, uint64_t now)
{
    flow_wire=bytes; flow_size=count; flow_used=0U; flow_sof=sof; flow_end=end; flow_now=now;
}
static void Flow_Exercise(unsigned int index)
{
    BenchV632Flow flow={0};
    const SensorSafeProfileContract *profile=NULL;
    const SensorSafeProfileKey key={1U,1U,2U,2U};
    const FlowTrial *trial=&Flow_Trials[index];
    SensorSafeResult status, prior=SENSOR_SAFE_OK;
    uint64_t now;
    memset(Flow_Actual,0,sizeof(Flow_Actual));
    flow_used_before_stop=flow_samples=flow_faults=flow_stops=flow_starts=flow_motion_count=0U;
    flow_fault_code=flow_sample_counter=flow_sample_age=flow_sample_frequency=0U;
    status=SensorSafeProfile_Lookup(&key,0U,&profile);
    Flow_Actual[0]=status;
    if (status!=SENSOR_SAFE_OK) { return; }
    flow.profile=*profile;
    flow.profile.max_sample_counter_delta=1U;
    flow.profile.whole_frame_reject_diag_mask=SENSOR_SAFE_DIAG_ALLOWED_MASK;
    SensorSafeMonitor_Init(&flow.monitor);
    status=SensorSafeMonitor_ArmCandidate(&flow.monitor,16U,UINT64_C(0x01020304A1B2C3D4),
                                         &flow.profile,UINT32_C(0xAA17581B),1000U);
    Flow_Actual[1]=status;
    if (status!=SENSOR_SAFE_OK) { return; }
    flow.monitor.expected_profile_config_crc32=UINT32_C(0x90977ECB);
    if (trial->previous) {
        Flow_Load(Flow_Baseline,sizeof(Flow_Baseline),1100U,1196U,1196U);
        now=1196U; prior=Bench_PollV632Flow(&flow,&now);
    }
    Flow_Actual[2]=prior;
    Flow_Load(trial->bytes,trial->count,trial->sof,trial->end,trial->publish);
    now=trial->poll;
    if (trial->business) {
        AppInterfaceBoardCoordinatorConfig config={0};
        config.binding.motion.stop_confirm_interval_ms=1U;
        config.binding.runtime_limits.action_timeout_ms=100U;
        config.binding.input.quality_contract.minimum_signal_quality=100U;
        status=Bench_RunFlow(&config,&flow.profile,&flow,&now);
    } else {
        status=Bench_PollV632Flow(&flow,&now);
    }
    Flow_Actual[3]=status; Flow_Actual[4]=flow_used; Flow_Actual[5]=flow.monitor.publish_count;
    Flow_Actual[6]=flow.monitor.valid; Flow_Actual[7]=flow.monitor.last_stream_seq;
    Flow_Actual[8]=flow.monitor.snapshot_expire_time_ms; Flow_Actual[9]=flow_samples;
    Flow_Actual[10]=flow_faults; Flow_Actual[11]=flow_stops; Flow_Actual[12]=flow_fault_code;
    Flow_Actual[13]=flow_sample_counter; Flow_Actual[14]=flow_sample_age;
    Flow_Actual[15]=flow_sample_frequency; Flow_Actual[16]=flow_starts;
    Flow_Actual[17]=s_flow.result_valid; Flow_Actual[18]=s_flow.cleanup_failed;
    Flow_Actual[19]=flow_used_before_stop;
}
static void Flow_Check(const char *name, uint64_t actual, uint64_t expected)
{
    char msg[96];
    (void)sprintf(msg,"actual=%llu expected=%llu",(unsigned long long)actual,(unsigned long long)expected);
    vCAST_UC_WRITE_EXPECTED("",name,actual==expected,msg);
}
