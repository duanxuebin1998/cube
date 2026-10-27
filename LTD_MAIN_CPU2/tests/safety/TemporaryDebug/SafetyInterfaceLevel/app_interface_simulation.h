/* 独立RAM演练，复用真实运行核和SensorSafe线格式编解码。 */
#ifndef APP_INTERFACE_SIMULATION_H_
#define APP_INTERFACE_SIMULATION_H_

#if defined(CPU2_INTERFACE_LEVEL_SIMULATION) && (CPU2_INTERFACE_LEVEL_SIMULATION == 1)

#include "Safety/Public/safety_runtime.h"
#include "app_interface_simulation_peer.h"
#include "Protocols/SensorSafe/Runtime/sensor_safe_service.h"
#include "Protocols/SensorSafe/Platform/sensor_safe_uart6_rx.h"
#include "app_interface_owner.h"

typedef enum {
    APP_INTERFACE_SIMULATION_SENSOR_OK = 0,
    APP_INTERFACE_SIMULATION_SENSOR_TIMEOUT,
    APP_INTERFACE_SIMULATION_SENSOR_CRC,
    APP_INTERFACE_SIMULATION_SENSOR_QUALITY,
    APP_INTERFACE_SIMULATION_SENSOR_OFFLINE
} AppInterfaceSimulationSensorFault;

typedef struct {
    uint64_t captured_at_ms;
    int32_t position_01mm;
    uint32_t frequency_hz_x1000;
    uint32_t sample_counter;
    uint8_t valid;
} AppInterfaceSimulationResult;

typedef struct {
    SafetyRuntimeConfig runtime;
    AppInterfaceSimulationPeerConfig peer;
    SensorSafeDm4Payload initial_sample;
    int32_t initial_position_01mm;
    int32_t interface_position_01mm;
    uint32_t frequency_gain_hz_x1000_per_01mm;
    uint32_t action_apply_delay_ms;
    uint32_t motion_confirm_delay_ms;
    uint32_t stop_silence_ms;
    uint8_t deny_model_output_resource;
} AppInterfaceSimulationConfig;

typedef struct {
    SafetyRuntimeState state;
    SafetyRuntimeActionType action;
    SafetyRuntimeFaultReason fault_reason;
    SensorSafeResult protocol_result;
    SafetyRuntimeResult runtime_result;
    uint64_t now_ms;
    int32_t position_01mm;
    uint32_t frequency_hz_x1000;
    uint32_t action_id;
    uint32_t frame_count;
    uint64_t rx_sof_ms;
    uint64_t rx_complete_ms;
    uint32_t effective_age_ms;
    AppInterfaceSimulationResult returned_result;
    uint8_t qualification_granted;
    uint8_t restore_pending;
    uint8_t result_valid;
    uint8_t outputs_safe;
    uint8_t streaming;
    uint8_t restored;
    uint8_t initialized;
    uint8_t active;
} AppInterfaceSimulationReadback;

typedef struct {
    AppInterfaceSimulationConfig config;
    AppInterfaceSimulationPeer peer;
    SensorSafeServiceContext service;
    AppInterfaceOwner owner;
    AppInterfaceOwnerTicket owner_ticket;
    AppInterfaceOwnerReceipt restore_receipt;
    AppInterfaceOwnerJournal stored_journal;
    uint64_t fact_sequence;
    SafetyRuntime runtime;
    SafetyRuntimeAction pending;
    SafetyRuntimeTickObservation observation;
    SafetyRuntimeSample pending_sample;
    AppInterfaceSimulationFrame response;
    SensorSafeUart6RxAssembler receiver;
    AppInterfaceSimulationResult published_result;
    AppInterfaceSimulationResult returned_result;
    uint64_t now_ms;
    uint64_t model_time_ms;
    uint64_t action_started_ms;
    uint64_t action_apply_at_ms;
    uint64_t action_confirm_at_ms;
    uint64_t frame_sof_ms;
    uint64_t rx_sof_ms;
    uint64_t rx_complete_ms;
    uint32_t effective_age_ms;
    int64_t position_numerator;
    int32_t position_01mm;
    int32_t frame_position_01mm;
    uint32_t speed_x100;
    uint32_t frequency_hz_x1000;
    uint32_t frame_count;
    uint32_t host_nonce;
    uint32_t fault_code;
    SafetyFixedFrequencyDirection direction;
    SensorSafeResult protocol_result;
    SafetyRuntimeResult runtime_result;
    uint8_t initialized;
    uint8_t active;
    uint8_t clock_seen;
    uint8_t cancel_requested;
    uint8_t fault_requested;
    uint8_t result_valid;
    uint8_t outputs_safe;
    uint8_t restored;
    uint8_t action_applied;
    uint8_t sample_valid;
    uint8_t sensor_stopped;
    uint8_t frame_frozen;
    uint8_t qualification_granted;
    uint8_t sensor_fault_consumed;
    uint8_t model_resources_held;
    uint8_t model_ordinary_restored;
    uint8_t journal_present;
    uint8_t owner_restore_phase;
    AppInterfaceSimulationSensorFault sensor_fault;
} AppInterfaceSimulation;

/* 调用者提供全零未用上下文；Init不清既有故障。仅RAM模型允许peer.profile_config_crc32=0请求生成配置摘要。 */
SensorSafeResult AppInterfaceSimulation_Init(AppInterfaceSimulation *context,
    const AppInterfaceSimulationConfig *config);
SensorSafeResult AppInterfaceSimulation_Start(AppInterfaceSimulation *context,
    uint64_t now_ms);
/* 复用生产文本解析器，但仅授RAM模型权，不调用或覆盖板级命令原准入拒绝。 */
SensorSafeResult AppInterfaceSimulation_Command(AppInterfaceSimulation *context,
    const uint8_t *command, uint64_t now_ms);
SensorSafeResult AppInterfaceSimulation_TakeResult(AppInterfaceSimulation *context,
    AppInterfaceSimulationResult *result);
SensorSafeResult AppInterfaceSimulation_RequestExit(AppInterfaceSimulation *context);
SensorSafeResult AppInterfaceSimulation_InjectSensorFault(AppInterfaceSimulation *context,
    AppInterfaceSimulationSensorFault fault);
SensorSafeResult AppInterfaceSimulation_Step(AppInterfaceSimulation *context,
    uint64_t now_ms);
SensorSafeResult AppInterfaceSimulation_RequestCancel(AppInterfaceSimulation *context);
SensorSafeResult AppInterfaceSimulation_ReportFault(AppInterfaceSimulation *context,
    uint32_t fault_code);
SensorSafeResult AppInterfaceSimulation_Readback(const AppInterfaceSimulation *context,
    AppInterfaceSimulationReadback *readback);

#endif
#endif
