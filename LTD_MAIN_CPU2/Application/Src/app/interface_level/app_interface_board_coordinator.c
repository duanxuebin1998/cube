/* 独立Debug板级交接：资源状态只读真实owner；预约、请求目标和成功写入分别记录。 */
#include "app_interface_board_coordinator.h"
#include "app_interface_thread_context.h"
#include "app_interface_dm4_pair.h"
#include "../../../../Services/Safety/Internal/Port/safety_board_output_driver_internal.h"

#include <stddef.h>
#include <string.h>
#include <stdio.h>
#include "cpu2_board.h"
#include "main.h"
#include "usart.h"
#include "app_interface_sensor.h"
#include "app_main.h"
#include "serial_command.h"
#include "fault_manager.h"
#include "sensor_service.h"
#include "sensor_uart6_owner.h"
#include "Protocols/Dm4/V4/multiparam_v4_communication.h"
#include "AoOutput/ao_output.h"
#include "ad5421.h"
#include "Relay/relay_output.h"
#include "power_monitor.h"
#include "Safety/Internal/Arbiter/safety_fram_internal.h"
#include "app_interface_resource_ids.h"
#include "safety_output_config_candidate.h"

/* 普通主程序只装配实板；独立工程继续允许显式连接电脑模拟器。 */
#if defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1) && \
    (!defined(CPU2_INTERFACE_LEVEL_ENGINEERING) || (CPU2_INTERFACE_LEVEL_ENGINEERING != 1))
#define COORDINATOR_MAIN_BOARD 1
#else
#define COORDINATOR_MAIN_BOARD 0
#endif

#define COORDINATOR_FAULT UINT32_C(0x434F4F52)
#define COORD_RESOURCE(name) SAFETY_RESOURCE_LEDGER_CANDIDATE_RESOURCE_##name
#define COORD_PHASE(name) SAFETY_RESOURCE_LEDGER_CANDIDATE_PHASE_##name
#define COORD_BIT(name) (UINT32_C(1) << COORD_RESOURCE(name))
#define COORD_SENSOR_DEBTS (COORD_BIT(UART6_RX_DMA) | COORD_BIT(UART6_INFLIGHT) | \
    COORD_BIT(SENSOR_SAFE_SESSION))

typedef struct {
    SensorSafeUart6AuthorityContext uart_authority_context;
    AppInterfaceBoardCoordinatorConfig config;
    AppInterfaceBindingConfig binding;
    SensorSafeIdentityContext native_identity;
    SensorSafeIdentityResult identity_result;
    SafetyFramStatus identity_storage_status;
    const void *identity_maintenance_receipt;
    uint64_t identity_started_ms;
    uint64_t identity_deadline_ms;
    uint8_t native_identity_selected;
    uint8_t identity_initializing;
    uint8_t identity_blank_mask;
    uint8_t identity_failed;
    AppInterfaceOutputPortOps output_ops;
    AppInterfaceOutputPortOps native_output_ops;
    SensorSafeEndpointConfig endpoints[SENSOR_SAFE_ENDPOINT_COUNT];
    SafetyConfigSnapshot measurement_config;
    SafetyPositionCoordinateConversion parameter_coordinate;
    uint8_t derive_encoder_coordinate;
    uint8_t parameter_coordinate_bound;
    SafetyOutputConfigCandidate measurement_outputs;
    AppInterfaceInputAcceptedSource prepared_source;
    AppInterfaceOutputResultReference result_reference;
    AppInterfaceOutputCommittedResult committed_result;
    uint32_t previous_active_mask[SAFETY_OUTPUT_TARGETS_RELAY_COUNT];
    uint64_t next_result_ticket;
    uint32_t result_generation;
    uint32_t prepared_result_action_id;
    uint8_t result_prepared;
    AppInterfaceOwner owner;
    AppInterfaceBoardPersistence persistence;
    AppInterfaceBoardJournal journal;
    AppInterfaceBoardOutput output;
    AppInterfaceBoardOwnerGate gate;
    AppInterfaceBoardOrdinarySnapshot snapshot;
    AppInterfaceOwnerHandoverIdentity handover;
    AppInterfaceOwnerTicket ticket;
    AppInterfaceOwnerReceipt ordinary_receipt;
    AppInterfaceBoardOrdinaryHandoffToken ao_handoff;
    AppInterfaceEngineeringOrdinaryImage ordinary_image;
    DeviceParameters parameters;
    SafetyOutputTargets original_outputs;
    MotorCtrlMotionObservation motion;
    AppInterfaceBoardCoordinatorPhase phase;
    uint64_t deadline_ms;
    uint64_t now_ms;
    uint64_t fact_sequence;
    uint32_t resource_generation;
    uint32_t output_generation;
    uint32_t first_error;
    uint32_t missing_mask;
    uint8_t installed;
    uint8_t ordinary_boot_legacy_audit;
    uint8_t handover_cancel_requested;
    uint8_t fault_stop_pending;
    uint8_t fault_stop_attempted;
    uint32_t fault_stop_result;
    uint32_t last_motion_error;
    uint8_t boot_ready;
    uint8_t boot_open_confirmed;
    uint8_t uart_held;
    uint8_t motion_held;
    uint8_t output_held;
    uint32_t ao_standby_generation;
    uint8_t promoted;
    uint8_t stop_submitted;
    uint8_t restore_submitted;
    uint8_t ordinary_protocol_restored;
    uint8_t fence_active;
    uint8_t published;
    uint8_t boot_fence_prepared;
    /* 仅证明接收/会话债务已持久登记，不表示START已发送或传感器已活动。 */
    uint8_t sensor_resources_registered;
    uint8_t sensor_restore_registered;
    uint8_t sensor_neutral_confirmed;
    uint8_t resources_closed_prepared;
    uint32_t sensor_action_id;
    SafetyRuntimeActionType sensor_action_type;
    uint64_t sensor_action_issued_ms;
    uint64_t sensor_action_deadline_ms;
    uint32_t restore_action_id;
    uint64_t restore_issued_ms;
    uint64_t restore_deadline_ms;
    AppInterfaceSensorResourceFacts sensor_facts;
    AppInterfaceRecoveryChallenge manual_challenge[2];
    AppInterfaceRecoveryChallenge accepted_recovery;
    uint64_t next_manual_nonce;
    uint8_t recovery_pending;
    uint8_t recovery_cancelled;
    uint8_t recovery_motor_seen;
    AppInterfaceRecoveryPhase recovery_phase;
    uint32_t recovery_error;
    uint64_t recovery_started_at_ms;
    uint64_t recovery_deadline_ms;
    uint64_t recovery_motor_observed_at_ms;
    uint64_t recovery_motor_previous_ms;
    SensorSafeSnapshot recovery_sensor_metadata;
    AppInterfaceBoardRecoveryOutputFact recovery_output_fact;
    uint32_t recovery_action_id;
    uint8_t recovery_restart_deferred;
} BoardCoordinator;

_Static_assert(offsetof(BoardCoordinator, uart_authority_context) == 0U,
               "UART6 authority context must be the first coordinator member");

static BoardCoordinator s_coordinator;
#if COORDINATOR_MAIN_BOARD
/* 仅配对函数完整成功后才接受这份板级装配；其它装配不能注入端点、时钟或输出回调。 */
static const AppInterfaceBoardCoordinatorConfig *s_paired_board_config;
#endif



static uint8_t Coordinator_ClosedSensorFacts(BoardCoordinator *context);
static AppInterfaceOwnerResult Coordinator_ServiceChunk(void *opaque);
static void Coordinator_BuildRecoveryIntent(const BoardCoordinator *context,
    AppInterfaceBoardPersistedReceipt *receipt);

/* 只投影已持有票为活动值，不签发新权限。 */
static AppInterfaceEngineeringActivity Coordinator_Activity(const AppInterfaceOwnerTicket *ticket)
{
    AppInterfaceEngineeringActivity activity = {ticket->owner, ticket->ticket, ticket->generation};
    return activity;
}

/* 读取原单调时钟并拒绝回退，不能补造时间。 */
static AppInterfaceOwnerResult Coordinator_Time(BoardCoordinator *context, uint64_t *now_ms)
{
    if ((App_CaptureInterfaceMonotonicClock(NULL, now_ms) != 1U) ||
        (*now_ms == UINT64_MAX) || (*now_ms < context->now_ms)) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    context->now_ms = *now_ms;
    return APP_INTERFACE_OWNER_OK;
}

/* 锁存协调器首错误并保留交接债务，不放开普通域。 */
static AppInterfaceOwnerResult Coordinator_Fail(BoardCoordinator *context, uint32_t error)
{
    if (context->first_error == 0U) { context->first_error = error ? error : COORDINATOR_FAULT; }
    context->phase = APP_INTERFACE_BOARD_COORDINATOR_FAULT;
    context->committed_result.valid = 0U; context->result_prepared = 0U;
    AppInterfaceOwner_LatchFault(&context->owner, context->first_error);
    if (context->handover.reservation_id != 0U) {
        /* 意图写入失败也可能已经到达FRAM；尚未调用RecordHandoverIntent也必须保留不确定性。 */
        context->owner.cleanup_required = 1U;
        context->owner.handover_phase = APP_INTERFACE_OWNER_HANDOVER_FAULT;
        /* 用户决定只请求停止，不新增ENN禁止。尚未交给Engine收容时由应用线程补发一次有界停止。 */
        if (context->fault_stop_attempted == 0U && AppInterfaceEngineering_IsActive() == 0U) {
            context->fault_stop_pending = 1U;
        }
    }
    /* 故障保留实际owner和关门凭据，不恢复普通调度。 */
    return APP_INTERFACE_OWNER_FAILED;
    /* printf("异常过程仅保留原首因与查询字段：后续物理保护尚待推进，此处禁止同步输出\r\n"); */
}

/* 读取独立故障禁止，不因恢复请求而清除。 */
static uint8_t Coordinator_IndependentInhibit(void)
{
    return (uint8_t)(PowerMonitor_IsPowerFailActive() || PowerMonitor_IsMotorInhibited() ||
        PowerMonitor_HasLatchedFault());
}

/* 供下级硬件owner查询RAM身份；不调用Owner_Check/ReadFacts，避免递归采集自身。 */
static AppInterfaceEngineeringPortResult Coordinator_CheckCustody(void *opaque,
    const AppInterfaceEngineeringActivity *activity)
{
    BoardCoordinator *context = opaque;
    const AppInterfaceOwnerTicket *ticket;
    if ((context == NULL) || (activity == NULL) || (context->installed != 1U) ||
        (context->first_error != 0U) || (Coordinator_IndependentInhibit() != 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    ticket = &context->owner.activity;
    if ((activity->owner != &context->owner) || (activity->ticket != ticket->ticket) ||
        (activity->generation != ticket->generation) || (activity->ticket == 0U) ||
        (context->owner.phase == APP_INTERFACE_OWNER_FAULT_LOCKED)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 供收容端口核原票和未结清债务，不授测量。 */
static AppInterfaceEngineeringPortResult Coordinator_CheckContainment(void *opaque,
    const AppInterfaceEngineeringActivity *activity)
{
    BoardCoordinator *context = opaque;
    if ((context == NULL) || (activity == NULL) ||
        (activity->owner != &context->owner) || (activity->ticket == 0U) ||
        (activity->ticket != context->owner.activity.ticket) ||
        (activity->generation != context->owner.activity.generation) ||
        (context->owner.cleanup_required != 1U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 向UART端口核实际owner及代次，不借普通通信票。 */
static SensorSafeResult Coordinator_UartAuthority(SensorSafeUart6AuthorityContext *authority,
    uint32_t expected_generation, uint32_t *actual_generation)
{
    BoardCoordinator *context = (BoardCoordinator *)authority;
    SensorUart6Owner owner;
    if (actual_generation == NULL) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    *actual_generation = 0U;
    if ((context == NULL) || (context->uart_held != 1U) || (context->promoted != 1U) ||
        (context->owner.activity.ticket == 0U) || (context->owner.grant_in_progress != 0U) ||
        ((expected_generation != 0U) && (expected_generation != context->resource_generation))) {
        return SENSOR_SAFE_STATE_ERROR;
    }
    owner = SensorUart6Owner_Get();
    if ((owner != SENSOR_UART6_OWNER_ENGINEERING_HANDOVER) &&
        (owner != SENSOR_UART6_OWNER_SENSOR_SAFE)) { return SENSOR_SAFE_STATE_ERROR; }
    *actual_generation = context->resource_generation;
    return SENSOR_SAFE_OK;
}

/* 读取原关门凭据，不重复记录交接；故障只改变owner阶段，不改变已关闭门的身份。 */
static AppInterfaceOwnerResult Coordinator_ReadGateCustody(BoardCoordinator *context)
{
    SafetyOutputAccessResult output;
    SafetyFramStatus fram;
    uint32_t primask;
    const AppInterfaceOwnerHandoverGateReceipt *receipt = &context->owner.handover_gates;
    if ((context->gate.initialized != 1U) || (context->gate.owner != &context->owner) ||
        (context->gate.closed != 1U) || (context->gate.fault_locked != 0U) ||
        (context->gate.output_gate.owner != &context->gate) ||
        (context->gate.fram_gate.owner != &context->gate) ||
        (receipt->authority_owner != &context->gate) ||
        (receipt->identity.owner != context->handover.owner) ||
        (receipt->identity.reservation_id != context->handover.reservation_id) ||
        (receipt->identity.generation != context->handover.generation) ||
        (receipt->output_gate_ticket != context->gate.output_gate.ticket) ||
        (receipt->output_gate_generation != context->gate.output_gate.generation) ||
        (receipt->fram_gate_ticket != context->gate.fram_gate.ticket) ||
        (receipt->fram_gate_generation != context->gate.fram_gate.generation)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    primask = __get_PRIMASK(); __disable_irq();
    output = SafetyOutputAccess_EngineeringCheckGate(context->gate.output_gate);
    fram = SafetyFram_EngineeringCheckGate(context->gate.fram_gate);
    __set_PRIMASK(primask);
    if ((output == SAFETY_OUTPUT_ACCESS_GRANTED) && (fram == SAFETY_FRAM_OK)) {
        return APP_INTERFACE_OWNER_OK;
    }
    if (((output == SAFETY_OUTPUT_ACCESS_GRANTED) || (output == SAFETY_OUTPUT_ACCESS_BUSY)) &&
        ((fram == SAFETY_FRAM_OK) || (fram == SAFETY_FRAM_BUSY))) {
        return APP_INTERFACE_OWNER_PENDING;
    }
    return APP_INTERFACE_OWNER_NOT_READY;
}

/* 复用候选资源名称，不借其纯值权限；HELD必须由实际owner快照证明，未来债务独立保留，缺失或否定观察不能撤债。 */
static void Coordinator_ResourceAcquiring(BoardCoordinator *context,
    SafetyResourceLedgerCandidateResource resource)
{
    uint32_t bit = UINT32_C(1) << (uint32_t)resource;
    if (context->snapshot.resource_phase[resource] == COORD_PHASE(NOT_HELD)) {
        context->snapshot.resource_phase[resource] = COORD_PHASE(ACQUIRING);
    }
    context->snapshot.cleanup_mask |= bit;
    context->snapshot.persisted_obligations |= bit;
}

/* 记录实际资源持有事实，未来义务另行保留。 */
static uint8_t Coordinator_ResourceHeld(BoardCoordinator *context,
    SafetyResourceLedgerCandidateResource resource)
{
    uint32_t bit = UINT32_C(1) << (uint32_t)resource;
    if (context->snapshot.resource_phase[resource] == COORD_PHASE(UNKNOWN_CLEANUP_REQUIRED)) {
        return 0U;
    }
    context->snapshot.resource_phase[resource] = COORD_PHASE(HELD);
    context->snapshot.live_acquired_mask |= bit;
    context->snapshot.cleanup_mask |= bit;
    return 1U;
}

/* 登记实际中立资源观察，不代表恢复事务完成。 */
static void Coordinator_ResourceNeutral(BoardCoordinator *context,
    SafetyResourceLedgerCandidateResource resource)
{
    uint32_t bit = UINT32_C(1) << (uint32_t)resource;
    context->snapshot.resource_phase[resource] = COORD_PHASE(NOT_HELD);
    context->snapshot.live_acquired_mask &= ~bit;
    context->snapshot.cleanup_mask &= ~bit;
    /* RAM确认不清除上次持久恢复债务；只有后续核对过的检查点才能替代旧记录。 */
}

/* 资源事实不确定时保留债务，不能按未持有清零。 */
static void Coordinator_ResourcesUnknown(BoardCoordinator *context, uint32_t mask)
{
    uint32_t index;
    mask &= context->snapshot.cleanup_mask | context->snapshot.persisted_obligations |
        context->snapshot.live_acquired_mask;
    for (index = 0U; index < APP_INTERFACE_BOARD_RESOURCE_COUNT; ++index) {
        if ((mask & (UINT32_C(1) << index)) != 0U) {
            context->snapshot.resource_phase[index] = COORD_PHASE(UNKNOWN_CLEANUP_REQUIRED);
        }
    }
    context->snapshot.cleanup_mask |= mask;
    context->snapshot.persisted_obligations |= mask;
}

/* 按协议实际事实确认远端静默，不用停止请求代替。 */
static uint8_t Coordinator_RemoteQuiet(const AppInterfaceSensorResourceFacts *facts)
{
    /* STOP完成后原Bus使用OFFLINE；仍联合全部端点静默、无待决及监控撤销事实。 */
    return (uint8_t)((facts->service_initialized == 1U) &&
        ((facts->bus_state == SENSOR_SAFE_BUS_CONTROL_READY) || (facts->bus_state == SENSOR_SAFE_BUS_OFFLINE)) &&
        (facts->active_endpoint_index == SENSOR_SAFE_ENDPOINT_NONE) &&
        (facts->pending_active == 0U) && (facts->silence_pending == 0U) &&
        (facts->monitor_armed == 0U) && (facts->monitor_valid == 0U) &&
        (facts->configured_mask != 0U) &&
        ((facts->silent_mask & facts->configured_mask) == facts->configured_mask));
}

/* 检查本地安全接收释放事实，不推断远端停流。 */
static uint8_t Coordinator_LocalSafeReceiverReleased(
    const AppInterfaceSensorResourceFacts *facts)
{
    return (uint8_t)((facts->uart6.active == 0U) && (facts->uart6.rx_armed == 0U) &&
        (facts->uart6.byte_count == 0U) && (facts->uart6.event_ready == 0U) &&
        (facts->uart6.partial_length == 0U));
}

/* 联合本地owner和接收事实确认中立释放。 */
static uint8_t Coordinator_ObserveNeutralRelease(BoardCoordinator *context,
    const AppInterfaceSensorResourceFacts *facts)
{
    uint64_t now_ms = 0U;
    const uint32_t receive_interrupts = USART_CR1_RXNEIE | USART_CR1_PEIE | USART_CR1_IDLEIE;
    if ((context->sensor_restore_registered != 1U) ||
        (context->owner.board_restore_prepared != 1U) ||
        (context->owner.receipt.action_id != context->restore_action_id) ||
        (context->owner.receipt.issued_at_ms != context->restore_issued_ms) ||
        (context->owner.receipt.deadline_ms != context->restore_deadline_ms) ||
        (Coordinator_RemoteQuiet(facts) != 1U) ||
        (Coordinator_LocalSafeReceiverReleased(facts) != 1U) ||
        (Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK) ||
        (now_ms < context->restore_issued_ms) || (now_ms >= context->restore_deadline_ms)) {
        return 0U;
    }
    if ((facts->uart6.uart_owner == SENSOR_UART6_OWNER_NONE) &&
        (facts->uart6.hal_gstate == HAL_UART_STATE_READY) &&
        (facts->uart6.hal_rxstate == HAL_UART_STATE_READY) &&
        ((facts->uart6.usart_cr1 & receive_interrupts) == 0U) &&
        ((facts->uart6.usart_cr3 & (USART_CR3_DMAR | USART_CR3_DMAT | USART_CR3_EIE)) == 0U)) {
        context->sensor_neutral_confirmed = 1U;
    }
    /* 只有同窗证明SAFE转NONE后，才接受已恢复普通owner的正常接收。 */
    return (uint8_t)((context->sensor_neutral_confirmed == 1U) &&
        ((facts->uart6.uart_owner == SENSOR_UART6_OWNER_NONE) ||
         ((context->ordinary_protocol_restored == 1U) &&
          (facts->uart6.uart_owner == context->snapshot.ordinary_owner))));
}

/* 应用线程合并真实资源观察，不凭缓存生成交回成功。 */
static AppInterfaceEngineeringPortResult Coordinator_ObserveResources(BoardCoordinator *context)
{
    AppInterfaceSensorResourceFacts facts = {0};
    AppInterfaceEngineeringPortResult result;
    uint32_t index;
    uint8_t has_session = 0U;
    if ((context->promoted != 1U) || (context->published == 1U)) {
        return APP_INTERFACE_ENGINEERING_PORT_OK;
    }
    result = AppInterfaceBinding_ReadSensorResourceFacts(&facts);
    if (result == APP_INTERFACE_ENGINEERING_PORT_PENDING) { return result; }
    if ((result != APP_INTERFACE_ENGINEERING_PORT_OK) || (facts.observation_valid != 1U) ||
        (facts.uart6.observation_valid != 1U) || (facts.service_initialized != 1U) ||
        ((facts.configured_mask & (UINT32_C(1) << context->binding.endpoint_index)) == 0U)) {
        Coordinator_ResourcesUnknown(context, COORD_SENSOR_DEBTS | COORD_BIT(UART6_SAFE_OWNER) |
            COORD_BIT(UART6_HANDOFF_NEUTRAL) | COORD_BIT(UART6_RESTORE_CAPABILITY));
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    context->sensor_facts = facts;
    if ((facts.active_endpoint_index != SENSOR_SAFE_ENDPOINT_NONE) &&
        (facts.active_endpoint_index != context->binding.endpoint_index)) {
        Coordinator_ResourcesUnknown(context, COORD_SENSOR_DEBTS);
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    if ((Coordinator_ReadGateCustody(context) != APP_INTERFACE_OWNER_OK) ||
        (context->uart_held != 1U) || (context->motion_held != 1U) ||
        (context->snapshot.complete_snapshot_id == 0U) ||
        ((context->snapshot.presence & APP_INTERFACE_BOARD_SNAPSHOT_COMPLETE) == 0U) ||
        (context->journal.selected_valid != 1U) ||
        (context->journal.selected.boot_incarnation_id != context->persistence.boot_incarnation_id) ||
        (context->journal.selected.handover_reservation_id != context->handover.reservation_id) ||
        (context->journal.selected.handover_generation != context->handover.generation) ||
        (context->snapshot.complete_snapshot_id != context->handover.reservation_id) ||
        (context->snapshot.config_generation != context->handover.config_generation) ||
        (context->snapshot.original_r65 > 1U) ||
        (Coordinator_ResourceHeld(context, COORD_RESOURCE(COMMAND_DOMAIN_GATE)) != 1U) ||
        (Coordinator_ResourceHeld(context, COORD_RESOURCE(UART6_HANDOFF_BARRIER)) != 1U) ||
        (Coordinator_ResourceHeld(context, COORD_RESOURCE(MOTION_LEASE)) != 1U) ||
        (Coordinator_ResourceHeld(context, COORD_RESOURCE(R65_SNAPSHOT_FREEZE)) != 1U) ||
        (Coordinator_ResourceHeld(context, COORD_RESOURCE(ORDINARY_RESTORE_JOURNAL)) != 1U)) {
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    if (Coordinator_ObserveNeutralRelease(context, &facts) == 1U) {
        Coordinator_ResourceNeutral(context, COORD_RESOURCE(UART6_HANDOFF_NEUTRAL));
        Coordinator_ResourceNeutral(context, COORD_RESOURCE(UART6_SAFE_OWNER));
        Coordinator_ResourceNeutral(context, COORD_RESOURCE(UART6_RX_DMA));
        Coordinator_ResourceNeutral(context, COORD_RESOURCE(UART6_INFLIGHT));
        Coordinator_ResourceNeutral(context, COORD_RESOURCE(SENSOR_SAFE_SESSION));
        return (Coordinator_ResourceHeld(context, COORD_RESOURCE(UART6_RESTORE_CAPABILITY)) == 1U) ?
            APP_INTERFACE_ENGINEERING_PORT_OK : APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    if ((facts.uart6.uart_owner == SENSOR_UART6_OWNER_ENGINEERING_HANDOVER) &&
        (facts.uart6.active == 0U) && (context->sensor_neutral_confirmed == 0U)) {
        if ((context->snapshot.resource_phase[COORD_RESOURCE(UART6_SAFE_OWNER)] != COORD_PHASE(NOT_HELD)) ||
            (context->snapshot.resource_phase[COORD_RESOURCE(UART6_RESTORE_CAPABILITY)] != COORD_PHASE(NOT_HELD)) ||
            (Coordinator_ResourceHeld(context, COORD_RESOURCE(UART6_HANDOFF_NEUTRAL)) != 1U)) {
            return APP_INTERFACE_ENGINEERING_PORT_FAILED;
        }
    } else if ((facts.uart6.uart_owner == SENSOR_UART6_OWNER_SENSOR_SAFE) &&
        (facts.uart6.active == 1U) && (facts.uart6.generation == context->resource_generation) &&
        (context->sensor_resources_registered == 1U)) {
        /* 实际owner和同一接收代次共同证明中立转安全；转换失败不能伪造第二角色或成功回执。 */
        if (context->snapshot.resource_phase[COORD_RESOURCE(UART6_RESTORE_CAPABILITY)] != COORD_PHASE(NOT_HELD)) {
            return APP_INTERFACE_ENGINEERING_PORT_FAILED;
        }
        Coordinator_ResourceNeutral(context, COORD_RESOURCE(UART6_HANDOFF_NEUTRAL));
        if (Coordinator_ResourceHeld(context, COORD_RESOURCE(UART6_SAFE_OWNER)) != 1U) {
            return APP_INTERFACE_ENGINEERING_PORT_FAILED;
        }
        if ((facts.uart6.rx_armed != 0U) || (facts.uart6.byte_count != 0U) ||
            (facts.uart6.event_ready != 0U) || (facts.uart6.partial_length != 0U) ||
            ((facts.uart6.usart_cr1 & (USART_CR1_RXNEIE | USART_CR1_IDLEIE)) != 0U) ||
            ((facts.uart6.usart_cr3 & USART_CR3_DMAR) != 0U)) {
            if (Coordinator_ResourceHeld(context, COORD_RESOURCE(UART6_RX_DMA)) != 1U) {
                return APP_INTERFACE_ENGINEERING_PORT_FAILED;
            }
        }
        for (index = 0U; index < SENSOR_SAFE_ENDPOINT_COUNT; ++index) {
            if (((facts.identified_mask & (UINT32_C(1) << index)) != 0U) &&
                (facts.session_id[index] != 0U)) { has_session = 1U; }
        }
        if ((has_session != 0U) &&
            (Coordinator_ResourceHeld(context, COORD_RESOURCE(SENSOR_SAFE_SESSION)) != 1U)) {
            return APP_INTERFACE_ENGINEERING_PORT_FAILED;
        }
        if ((facts.pending_active != 0U) || (facts.silence_pending != 0U) ||
            (facts.active_endpoint_index != SENSOR_SAFE_ENDPOINT_NONE) ||
            (facts.uart6.hal_gstate != HAL_UART_STATE_READY) ||
            (facts.uart6.byte_count != 0U) || (facts.uart6.event_ready != 0U) ||
            (facts.uart6.partial_length != 0U)) {
            if (Coordinator_ResourceHeld(context, COORD_RESOURCE(UART6_INFLIGHT)) != 1U) {
                return APP_INTERFACE_ENGINEERING_PORT_FAILED;
            }
        }
        if (facts.uart6.faulted != 0U) {
            Coordinator_ResourcesUnknown(context, COORD_SENSOR_DEBTS);
            return APP_INTERFACE_ENGINEERING_PORT_FAILED;
        }
    } else {
        Coordinator_ResourcesUnknown(context, COORD_SENSOR_DEBTS | COORD_BIT(UART6_SAFE_OWNER) |
            COORD_BIT(UART6_HANDOFF_NEUTRAL) | COORD_BIT(UART6_RESTORE_CAPABILITY));
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 检查点保留原owner记录；持久序号由Persistence_CommitPhase推进，不重新授运行票。 */
static AppInterfaceEngineeringPortResult Coordinator_CommitResourceDebts(BoardCoordinator *context)
{
    const AppInterfaceOwnerJournal *record = &context->owner.journal;
    AppInterfaceBoardJournalPhase phase = APP_INTERFACE_BOARD_JOURNAL_SAFETY_ACTIVE;
    if (context->snapshot.fault_latched != 0U) {
        phase = context->snapshot.reset_authorized != 0U ?
            APP_INTERFACE_BOARD_JOURNAL_RESET_AUTHORIZED_RESTORE_PENDING :
            APP_INTERFACE_BOARD_JOURNAL_FAULT_LATCHED_RESET_REQUIRED;
    }
    if ((context->owner.grant_in_progress != 0U) ||
        (context->owner.phase == APP_INTERFACE_OWNER_COMMITTING) ||
        (context->fence_active != 0U) || (context->resources_closed_prepared != 0U) ||
        (record->stage != APP_INTERFACE_OWNER_JOURNAL_ACTIVE) ||
        (record->ticket != context->ticket.ticket) ||
        (record->generation != context->ticket.generation)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if (AppInterfaceBoardPersistence_CommitPhase(&context->persistence, &context->journal,
            phase, &context->snapshot, record) != APP_INTERFACE_OWNER_OK) {
        Coordinator_ResourcesUnknown(context, context->snapshot.cleanup_mask |
            context->snapshot.persisted_obligations);
        (void)Coordinator_Fail(context, COORDINATOR_FAULT);
        return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 用真实电机观察确认停机，不能用目标零速代替。 */
static AppInterfaceOwnerResult Coordinator_ReadStopped(BoardCoordinator *context)
{
    uint64_t now_ms = 0U;
    context->last_motion_error = MotorCtrl_ReadMotionObservation(
        App_CaptureInterfaceMonotonicClock, NULL, &context->motion);
    /* 原码保留供调用者和只读状态使用；失败的部分寄存器不能当作停稳观察。 */
    if (context->last_motion_error != NO_ERROR) { return APP_INTERFACE_OWNER_FAILED; }
    if (Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    if ((context->motion.read_completed_at_ms > now_ms) ||
        (context->motion.read_completed_at_ms < context->motion.read_started_at_ms) ||
        ((context->motion.read_completed_at_ms - context->motion.read_started_at_ms) >
         context->binding.motion.max_observation_span_ms) ||
        ((now_ms - context->motion.read_started_at_ms) >= context->binding.runtime_limits.maximum_sample_age_ms) ||
        ((context->motion.gstat_raw & context->binding.motion.gstat_reject_mask) != 0U) ||
        ((context->motion.drv_status_raw & context->binding.motion.drv_status_reject_mask) != 0U) ||
        (context->motion.gstat_raw == UINT32_MAX) ||
        (context->motion.drv_status_raw == UINT32_MAX)) { return APP_INTERFACE_OWNER_FAILED; }
    return ((context->motion.vactual_raw == 0U) && (context->motion.raw_velocity == 0) &&
        (context->motion.vzero == 1U)) ? APP_INTERFACE_OWNER_OK : APP_INTERFACE_OWNER_PENDING;
}

/* 按规范小端写32位快照字段，避免结构体填充。 */
static uint8_t Coordinator_Put32(AppInterfaceBoardOrdinarySnapshot *snapshot,
    uint32_t value)
{
    uint32_t offset = snapshot->ordinary_config_length;
    if (offset > APP_INTERFACE_BOARD_CONFIG_MAX - 4U) { return 0U; }
    snapshot->ordinary_config[offset] = (uint8_t)value;
    snapshot->ordinary_config[offset + 1U] = (uint8_t)(value >> 8U);
    snapshot->ordinary_config[offset + 2U] = (uint8_t)(value >> 16U);
    snapshot->ordinary_config[offset + 3U] = (uint8_t)(value >> 24U);
    snapshot->ordinary_config_length += 4U;
    return 1U;
}

/*
 * 函数用途：取得安全待机已确认的配置代次。
 * 调用场景：预约交接前和普通域排空后；本地空白FRAM初始化不要求此确认。
 * 关键约束：只读同一AO快照，旧代次、错误和缺DAC回读均不授予交接。
 */
static uint32_t Coordinator_AoStandbyGeneration(const AoOutputRuntime *ao)
{
    if ((ao->apply_state != AO_APPLY_STANDBY) || (ao->current_valid == 0U) ||
        (ao->requested_generation != ao->applied_generation) || (ao->dac_readback_valid == 0U) ||
        (ao->last_sent_mA_x1000 != SAFETY_AO_OUTPUT_FAULT_CURRENT_MA_X1000) ||
        (ao->dac_readback_mA_x100 != AO_SAFETY_ALARM_CURRENT_MA_X100)) {
        return 0U;
    }
    return ao->applied_generation;
}

/*
 * 函数用途：确认本应禁用的AO当前仍禁用且已结清驱动保护。
 * 调用场景：安全交接受理和普通域排空后。
 * 关键约束：沿用普通AO保护关闭确认，只读短临界区，不访问AD5421。
 */
static uint32_t Coordinator_CheckDisabledAo(void)
{
    const uint32_t primask = __get_PRIMASK();
    __disable_irq();
    const uint32_t result = (g_deviceParams.ao_output.work_mode == (uint32_t)AO_WORK_MODE_DISABLED) ?
        AoOutput_CheckMeasurementStart() : (uint32_t)STATE_SWITCH;
    __set_PRIMASK(primask);
    return result;
}

/* 采集原普通参数和输出设置，保留完整恢复来源。 */
static AppInterfaceOwnerResult Coordinator_CaptureOrdinaryValues(BoardCoordinator *context,
    const SafetyConfigSnapshot *measurement)
{
    SafetyConfigSnapshot before = {0}, after = {0};
    AoOutputRuntime ao = {0};
    RelayOutputFeedbackSnapshot relays = {0};
    multiparam_v4_snapshot_t stream = {0};
    multiparam_v4_operating_state_t operating = {0};
    uint32_t status = 0U, r65 = 0U, sensor_id = 0U, index, primask, relay_mask = 0U;
    DeviceParameters *p = &context->parameters;
    AppInterfaceBoardOrdinarySnapshot *snapshot = &context->snapshot;
    if ((SafetyConfigSnapshot_Capture(&before) != SAFETY_CONFIG_SNAPSHOT_RESULT_OK) ||
        ((measurement != NULL) &&
         ((before.source_param_generation != measurement->source_param_generation) ||
          (before.source_param_crc != measurement->source_param_crc)))) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    (void)memset(snapshot, 0, sizeof(*snapshot));
    primask = __get_PRIMASK(); __disable_irq();
    *p = g_deviceParams;
    __set_PRIMASK(primask);
    if ((p->sensorType != DM4_SENSOR) || (SensorService_IsDetectionValid() != 1U) ||
        (SensorService_GetDm4ProtocolMode() != SENSOR_DM4_PROTOCOL_V4)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    snapshot->ordinary_owner = (uint32_t)SensorUart6Owner_Get();
    snapshot->ordinary_protocol = (uint32_t)MULTIPARAM_V4_GetCommunicationMode();
    snapshot->ordinary_active_receive = MULTIPARAM_V4_IsActiveReceiverRunning();
    if (snapshot->ordinary_protocol == MULTIPARAM_V4_COMMUNICATION_ACTIVE) {
        if ((MULTIPARAM_V4_CopyLatestSnapshot(&stream) != NO_ERROR) || (stream.valid != 1U) ||
            (MULTIPARAM_V4_IsSnapshotFresh(context->binding.runtime_limits.maximum_sample_age_ms) != 1U)) {
            return APP_INTERFACE_OWNER_NOT_READY;
        }
        /* 活动R65取自协议owner当前验收帧，不能用模式缓存或请求值代替。 */
        r65 = 0U; status = stream.status_word;
        snapshot->device_identity_evidence = stream.generation;
    } else if (snapshot->ordinary_protocol == MULTIPARAM_V4_COMMUNICATION_INTERACTIVE) {
        if ((MULTIPARAM_V4_ReadParamRaw(0x41U, &r65) != NO_ERROR) ||
            (MULTIPARAM_V4_ReadOperatingState(&status, &operating) != NO_ERROR) ||
            (MULTIPARAM_V4_ReadSensorID(&sensor_id) != NO_ERROR) || (sensor_id != p->sensorID) ||
            (r65 != 1U)) {
            return APP_INTERFACE_OWNER_NOT_READY;
        }
        snapshot->device_identity_evidence = context->binding.identity->generation;
    } else { return APP_INTERFACE_OWNER_NOT_READY; }
    /* 恢复键保存模式与两个开关的含义，不能再截取新版R02最低三位。 */
    snapshot->expected_original_mode = MULTIPARAM_V4_GetRestoreMode(status);
    /* V6.32 的功能 2 要求液位模式、测水和磁零点都启用；只读预检，不代改设备状态。 */
    if ((measurement != NULL) &&
        (context->binding.endpoints[context->binding.endpoint_index].wire_format_version ==
            SENSOR_SAFE_SSC1_WIRE_VERSION) && (snapshot->expected_original_mode != 7U)) {
        printf("界位交接拒绝：DM4 须启用液位模式、测水和磁零点\r\n");
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    if (snapshot->expected_original_mode == UINT32_MAX) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    snapshot->origin = APP_INTERFACE_BOARD_ORIGIN_PREACCEPT;
    snapshot->presence = APP_INTERFACE_BOARD_SNAPSHOT_COMPLETE | APP_INTERFACE_BOARD_PREACCEPT_PRESENT;
    snapshot->remote_mode = status;
    snapshot->original_r65 = r65;
    snapshot->device_id = context->binding.endpoints[context->binding.endpoint_index].device_id;
    snapshot->endpoint_address = context->binding.endpoints[context->binding.endpoint_index].address;
    snapshot->config_generation = before.source_param_generation;
    snapshot->resource_generation = context->resource_generation;
    snapshot->output_generation = context->output.generation;
    snapshot->ordinary_config_schema = 1U;
#define COORD_PARAM(field) do { if (!Coordinator_Put32(snapshot, (uint32_t)p->field)) \
        { return APP_INTERFACE_OWNER_FAILED; } } while (0)
    COORD_PARAM(command); COORD_PARAM(sensorType); COORD_PARAM(sensorID);
    COORD_PARAM(sensorSoftwareVersion); COORD_PARAM(softwareVersion); COORD_PARAM(powerOnDefaultCommand);
    COORD_PARAM(error_auto_back_zero); COORD_PARAM(error_stop_measurement); COORD_PARAM(protocolVersion);
    COORD_PARAM(fault_auto_recovery_retry_limit); COORD_PARAM(water_level_hysteresis_time_s);
    COORD_PARAM(position_source_auto_switch); COORD_PARAM(motor_current);
    COORD_PARAM(encoder_wheel_circumference_mm); COORD_PARAM(max_motor_speed);
    COORD_PARAM(first_loop_circumference_mm); COORD_PARAM(tape_thickness_mm);
    COORD_PARAM(position_count_mode); COORD_PARAM(motor_count_first_loop_circumference_mm);
    COORD_PARAM(empty_weight); COORD_PARAM(empty_weight_upper_limit); COORD_PARAM(empty_weight_lower_limit);
    COORD_PARAM(full_weight); COORD_PARAM(full_weight_upper_limit); COORD_PARAM(full_weight_lower_limit);
    COORD_PARAM(weight_upper_limit_ratio); COORD_PARAM(weight_lower_limit_ratio);
    COORD_PARAM(reserved8); COORD_PARAM(reserved9); COORD_PARAM(zero_weight_threshold_ratio);
    COORD_PARAM(weight_ignore_zone); COORD_PARAM(max_zero_deviation_distance); COORD_PARAM(findZeroDownDistance);
    COORD_PARAM(liquidLevelReferenceRefreshEnable); COORD_PARAM(liquidLevelReferenceRefreshIntervalMin);
    COORD_PARAM(tankHeight); COORD_PARAM(liquid_sensor_distance_diff); COORD_PARAM(blindZone);
    COORD_PARAM(oilLevelThreshold); COORD_PARAM(oilLevelHysteresisThreshold);
    COORD_PARAM(liquidLevelMeasurementMethod); COORD_PARAM(oilLevelFrequency);
    COORD_PARAM(oilLevelDensity); COORD_PARAM(oilLevelHysteresisTime);
    COORD_PARAM(water_tank_height); COORD_PARAM(water_level_mode); COORD_PARAM(waterBlindZone);
    COORD_PARAM(water_cap_threshold); COORD_PARAM(water_find_cap_threshold); COORD_PARAM(maxDownDistance);
    COORD_PARAM(zero_cap); COORD_PARAM(water_stable_threshold); COORD_PARAM(waterLevelCorrection);
    COORD_PARAM(bottom_detect_mode); COORD_PARAM(bottom_angle_threshold); COORD_PARAM(bottom_weight_threshold);
    COORD_PARAM(refreshTankHeightFlag); COORD_PARAM(maxTankHeightDeviation); COORD_PARAM(initialTankHeight);
    COORD_PARAM(currentTankHeight); COORD_PARAM(bottom_encoder_correction_enable); COORD_PARAM(water_lag_cap_threshold);
    COORD_PARAM(densityCorrection); COORD_PARAM(temperatureCorrection); COORD_PARAM(reserved18); COORD_PARAM(reserved19);
    COORD_PARAM(requireBottomMeasurement); COORD_PARAM(requireWaterMeasurement); COORD_PARAM(requireSinglePointDensity);
    COORD_PARAM(spreadMeasurementOrder); COORD_PARAM(spreadMeasurementMode); COORD_PARAM(spreadMeasurementCount);
    COORD_PARAM(spreadMeasurementDistance); COORD_PARAM(spreadTopLimit); COORD_PARAM(spreadBottomLimit);
    COORD_PARAM(spreadPointHoverTime); COORD_PARAM(intervalMeasurementTopLimit); COORD_PARAM(intervalMeasurementBottomLimit);
    COORD_PARAM(reserved20); COORD_PARAM(reserved21); COORD_PARAM(wartsila_upper_density_limit);
    COORD_PARAM(wartsila_lower_density_limit); COORD_PARAM(wartsila_density_interval);
    COORD_PARAM(wartsila_max_height_above_surface); COORD_PARAM(wartsila_bottom_detect_interval);
    COORD_PARAM(bottom_encoder_correction_tank_height);
    COORD_PARAM(ao_output.work_mode); COORD_PARAM(ao_output.current_mode); COORD_PARAM(ao_output.output_source);
    COORD_PARAM(ao_output.current_correction_mA_x1000); COORD_PARAM(ao_output.fixed_current_mA_x100);
    COORD_PARAM(ao_output.range_0_01mm); COORD_PARAM(ao_output.range_100_01mm); COORD_PARAM(ao_output.damping_x10_s);
    COORD_PARAM(ao_output.fault_mode); COORD_PARAM(ao_output.fault_current_mA_x100);
    COORD_PARAM(ao_output.error_level); COORD_PARAM(ao_output.power_on_current_mA_x100);
    COORD_PARAM(ao_output.simulation_current_mA_x100);
    COORD_PARAM(calibrateOilLevel); COORD_PARAM(calibrateWaterLevel); COORD_PARAM(calibrateTankHeight);
    COORD_PARAM(singlePointMeasurementPosition); COORD_PARAM(singlePointMonitoringPosition);
    COORD_PARAM(densityDistributionOilLevel); COORD_PARAM(motorCommandDistance);
    COORD_PARAM(reserved28); COORD_PARAM(reserved29); COORD_PARAM(lastOilCorrectionLevel);
    COORD_PARAM(tankGasPhaseTemperature); COORD_PARAM(tapeExpansionCoefficient); COORD_PARAM(tapeCalibrationTemperature);
    COORD_PARAM(si_profile_first_point); COORD_PARAM(si_profile_increment); COORD_PARAM(si_profile_dwell_time);
    COORD_PARAM(si_profile_bottom_detect_interval);
    for (index = 0U; index < RELAY_ALARM_CHANNEL_COUNT; ++index) {
        COORD_PARAM(relayAlarm[index].operating_mode); COORD_PARAM(relayAlarm[index].digital_source);
        COORD_PARAM(relayAlarm[index].contact_type); COORD_PARAM(relayAlarm[index].alarm_mode);
        COORD_PARAM(relayAlarm[index].error_value); COORD_PARAM(relayAlarm[index].alarm_source);
        COORD_PARAM(relayAlarm[index].HH_alarm_value); COORD_PARAM(relayAlarm[index].H_alarm_value);
        COORD_PARAM(relayAlarm[index].L_alarm_value); COORD_PARAM(relayAlarm[index].LL_alarm_value);
        COORD_PARAM(relayAlarm[index].alarm_hysteresis); COORD_PARAM(relayAlarm[index].damping_factor);
        COORD_PARAM(relayAlarm[index].clear_alarm);
    }
    COORD_PARAM(param_version); COORD_PARAM(struct_size); COORD_PARAM(magic); COORD_PARAM(crc);
#undef COORD_PARAM
    context->original_outputs.ao_participation = (p->ao_output.work_mode == AO_WORK_MODE_DISABLED) ?
        SAFETY_AO_PARTICIPATION_DISABLED : SAFETY_AO_PARTICIPATION_ENABLED;
    context->original_outputs.current_mA_x1000 = 0U;
    context->ao_standby_generation = 0U;
    if (context->original_outputs.ao_participation == SAFETY_AO_PARTICIPATION_ENABLED) {
        AoOutput_GetRuntimeSnapshot(&ao);
        if (measurement != NULL) {
            /* 仅进入安全测量时冻结待机确认；本地维护保留实际普通下发值。 */
            context->ao_standby_generation = Coordinator_AoStandbyGeneration(&ao);
            if (context->ao_standby_generation == 0U) {
                printf("界位交接拒绝：AO安全待机未确认，状态=%lu，错误=0x%08lX\r\n",
                    (unsigned long)ao.apply_state, (unsigned long)ao.last_error_code);
                return APP_INTERFACE_OWNER_NOT_READY;
            }
        } else if (ao.last_error_code != (uint32_t)NO_ERROR) {
            return APP_INTERFACE_OWNER_NOT_READY;
        }
        context->original_outputs.current_mA_x1000 = ao.last_sent_mA_x1000;
    } else if (measurement != NULL) {
        const uint32_t error = Coordinator_CheckDisabledAo();
        if (error != (uint32_t)NO_ERROR) {
            printf("界位交接拒绝：AO禁用未确认，错误=0x%08lX\r\n", (unsigned long)error);
            return APP_INTERFACE_OWNER_NOT_READY;
        }
    }
    for (index = 0U; index < SAFETY_OUTPUT_TARGETS_RELAY_COUNT; ++index) {
        const uint32_t mode = p->relayAlarm[index].operating_mode;
        if ((mode == (uint32_t)RELAY_ALARM_OPERATING_OUTPUT_PASSIVE) ||
            (mode == (uint32_t)RELAY_ALARM_OPERATING_OUTPUT_SIL)) {
            relay_mask |= UINT32_C(1) << index;
        }
    }
    /* 只复制输出服务的 RAM 记录。关掉的线圈须已由普通服务下发释放，无须取触点反馈。 */
    RelayOutput_GetFeedbackSnapshot(&relays);
    if (((relays.command_mask & ~relay_mask) != 0U) || ((relays.fault_mask & relay_mask) != 0U)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    for (index = 0U; index < SAFETY_OUTPUT_TARGETS_RELAY_COUNT; ++index) {
        const uint32_t bit = UINT32_C(1) << index;
        context->original_outputs.relay[index].target = SAFETY_RELAY_OUTPUT_TARGET_DISABLED;
        if ((relay_mask & bit) != 0U) {
            const RelayAlarmConfig *config = &p->relayAlarm[index];
            /* 交回普通测量即失去安全结果许可，恢复目标固定为失电报警。 */
            const bool restore_energized =
                (config->operating_mode != (uint32_t)RELAY_ALARM_OPERATING_OUTPUT_SIL) &&
                (config->alarm_source != (uint32_t)RELAY_ALARM_SOURCE_SAFE_INTERFACE) &&
                ((relays.command_mask & bit) != 0U);
            context->original_outputs.relay[index].target = restore_energized ?
                SAFETY_RELAY_OUTPUT_TARGET_CLOSED_NO_ALARM : SAFETY_RELAY_OUTPUT_TARGET_OPEN_ALARM;
        }
        context->original_outputs.relay[index].active_mask = 0U;
        if (!Coordinator_Put32(snapshot, (uint32_t)context->original_outputs.relay[index].target)) {
            return APP_INTERFACE_OWNER_FAILED;
        }
    }
    if (!Coordinator_Put32(snapshot, context->original_outputs.current_mA_x1000) ||
        !Coordinator_Put32(snapshot, (uint32_t)context->original_outputs.ao_participation)) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    if ((SafetyConfigSnapshot_Capture(&after) != SAFETY_CONFIG_SNAPSHOT_RESULT_OK) ||
        (after.source_param_generation != before.source_param_generation) ||
        (after.source_param_crc != before.source_param_crc)) { return APP_INTERFACE_OWNER_NOT_READY; }
    return APP_INTERFACE_OWNER_OK;
}

/* 应用线程冻结普通运行事实，缺项时不启动交接。 */
static AppInterfaceOwnerResult Coordinator_CaptureOrdinary(BoardCoordinator *context,
    const SafetyConfigSnapshot *measurement)
{
    SafetyOutputActivityLease lease;
    SafetyOutputAccessResult ended;
    AppInterfaceOwnerResult result;
    uint32_t primask;
    const uint8_t borrowed = App_ReadCurrentOrdinaryActivity(&lease);
    /* 普通测量尚在栈上时只借读它的真实原票，禁止嵌套申请第二票或替应用提前归还。 */
    if (borrowed == 0U) {
        primask = __get_PRIMASK(); __disable_irq();
        lease = SafetyOutputAccess_TryBeginOrdinaryActivity(); __set_PRIMASK(primask);
    }
    if (lease.result != SAFETY_OUTPUT_ACCESS_GRANTED) { return APP_INTERFACE_OWNER_NOT_READY; }
    result = Coordinator_CaptureOrdinaryValues(context, measurement);
    primask = __get_PRIMASK(); __disable_irq();
    ended = borrowed != 0U ? SafetyOutputAccess_CheckOrdinaryActivity(lease) :
        SafetyOutputAccess_EndOrdinaryActivity(lease);
    __set_PRIMASK(primask);
    return (ended == (borrowed != 0U ? SAFETY_OUTPUT_ACCESS_GRANTED : SAFETY_OUTPUT_ACCESS_RELEASED)) ?
        result : APP_INTERFACE_OWNER_FAILED;
}

/* 故障收容不调用RestoreOutputs、不要求当前配置可读；原输出权限保留到实际交回。 */
static AppInterfaceOwnerResult Coordinator_ReadContainmentFacts(void *opaque,
    AppInterfaceOwnerFacts *facts)
{
    BoardCoordinator *context = opaque;
    SensorSafeUart6EngineeringResourceSnapshot uart = {0};
    const AppInterfaceOwnerTicket *ticket;
    uint64_t now_ms = 0U;
    if ((context == NULL) || (facts == NULL)) { return APP_INTERFACE_OWNER_NOT_READY; }
    (void)memset(facts, 0, sizeof(*facts));
    ticket = &context->owner.activity;
    if ((AppInterfaceContext_IsThread() != 1U) || (context->installed != 1U) ||
        (context->promoted != 1U) || (context->owner.grant_in_progress != 0U) ||
        (context->owner.cleanup_required != 1U) ||
        (ticket->owner != &context->owner) || (ticket->domain != APP_INTERFACE_OWNER_BOARD) ||
        (ticket->ticket == 0U) || (ticket->generation == 0U) ||
        !AppInterfaceOwner_SameTicket(ticket, &context->ticket) ||
        (context->motion_held != 1U) || (context->output_held != 1U) ||
        (context->resource_generation != context->owner.acquired.resource_generation) ||
        (context->output.initialized != 1U) || (context->output.held != 1U) ||
        (context->output.resource_owner != &context->owner) ||
        (context->output.activity.owner != ticket->owner) ||
        (context->output.activity.ticket != ticket->ticket) ||
        (context->output.activity.generation != ticket->generation) ||
        (context->output.authority.owner != &context->output) ||
        (context->output.authority.ticket == 0U) ||
        (context->output.authority.generation != context->output.generation) ||
        (context->output.generation != context->owner.acquired.output_generation) ||
        (context->output.maintenance.handed_off != 0U) ||
        (Coordinator_ReadGateCustody(context) != APP_INTERFACE_OWNER_OK) ||
        (context->fact_sequence == UINT64_MAX)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    facts->provider_generation = context->owner.acquired.provider_generation;
    /* 这里只核原票绑定，不代表当前测量资格；配置不可读或改变仍不能阻止原owner执行TRIP。 */
    facts->config_generation = context->owner.acquired.config_generation;
    facts->resource_generation = context->resource_generation;
    facts->output_generation = context->output.generation;
    facts->flags = APP_INTERFACE_OWNER_COMMAND_CLOSED | APP_INTERFACE_OWNER_ORDINARY_DRAINED |
        APP_INTERFACE_OWNER_MOTION_HELD | APP_INTERFACE_OWNER_OUTPUT_HELD;
    /* UART未知或已属普通域时不记HELD；传感器独立核串口owner，仍持有的电机/输出可继续收容。 */
    if ((context->uart_held == 1U) &&
        (SensorSafeUart6_ReadEngineeringResourceSnapshot(&uart) == SENSOR_SAFE_OK) &&
        (uart.observation_valid == 1U) &&
        (((uart.uart_owner == SENSOR_UART6_OWNER_ENGINEERING_HANDOVER) && (uart.active == 0U)) ||
         ((uart.uart_owner == SENSOR_UART6_OWNER_SENSOR_SAFE) && (uart.active == 1U) &&
          (uart.generation == context->resource_generation)))) {
        facts->flags |= APP_INTERFACE_OWNER_UART_HELD;
    }
    facts->handover_reservation_id = context->handover.reservation_id;
    facts->handover_generation = context->handover.generation;
    facts->run_ticket = ticket->ticket; facts->run_generation = ticket->generation;
    facts->fault_code = context->owner.first_fault_code;
    if (facts->fault_code == 0U) { facts->fault_code = context->first_error; }
    if ((facts->fault_code == 0U) && (Coordinator_IndependentInhibit() != 0U)) {
        facts->fault_code = COORDINATOR_FAULT;
    }
    if (Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    facts->captured_at_ms = now_ms;
    facts->observation_sequence = ++context->fact_sequence;
    return APP_INTERFACE_OWNER_OK;
}

/* 复用同一事实读取链；只在所需事实尚未齐备时轮询恢复反馈。 */
static AppInterfaceOwnerResult Coordinator_ReadRequiredFacts(void *opaque, uint32_t required,
    AppInterfaceOwnerFacts *facts)
{
    BoardCoordinator *context = opaque;
    SafetyConfigSnapshot current = {0};
    AppInterfaceEngineeringActivity activity;
    uint64_t now_ms = 0U;
    uint32_t output_generation = 0U;
    AppInterfaceEngineeringPortResult outputs;
    AppInterfaceOwnerResult stopped;
    multiparam_v4_snapshot_t stream = {0};
    if ((context == NULL) || (facts == NULL)) { return APP_INTERFACE_OWNER_FAILED; }
    (void)memset(facts, 0, sizeof(*facts));
    if ((AppInterfaceOwner_RecoveryRestoreAuthorized(&context->owner) ?
            Coordinator_ReadGateCustody(context) : AppInterfaceBoardOwnerGate_CheckClosed(&context->gate)) != APP_INTERFACE_OWNER_OK) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    if (SafetyConfigSnapshot_Capture(&current) != SAFETY_CONFIG_SNAPSHOT_RESULT_OK) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    if ((current.source_param_generation != context->handover.config_generation) ||
        ((context->owner.phase == APP_INTERFACE_OWNER_ACTIVE) &&
         ((current.source_param_crc != context->measurement_config.source_param_crc) ||
          (current.config_crc32c != context->measurement_config.config_crc32c)))) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    if (Coordinator_IndependentInhibit() != 0U) { facts->fault_code = COORDINATOR_FAULT; }
    if (context->fact_sequence == UINT64_MAX) { return APP_INTERFACE_OWNER_FAILED; }
    facts->provider_generation = 1U;
    facts->config_generation = current.source_param_generation;
    facts->resource_generation = context->resource_generation;
    facts->output_generation = context->output.generation;
    facts->flags = APP_INTERFACE_OWNER_COMMAND_CLOSED | APP_INTERFACE_OWNER_ORDINARY_DRAINED |
        APP_INTERFACE_OWNER_CONFIG_MATCH;
    facts->handover_reservation_id = context->handover.reservation_id;
    facts->handover_generation = context->handover.generation;
    if (context->promoted == 1U) {
        facts->run_ticket = context->owner.activity.ticket;
        facts->run_generation = context->owner.activity.generation;
    }
    if (context->restore_submitted == 0U) {
        if ((context->uart_held != 1U) || (context->motion_held != 1U) ||
            (context->output_held != 1U) || (context->output.held != 1U) ||
            ((SensorUart6Owner_Get() != SENSOR_UART6_OWNER_ENGINEERING_HANDOVER) &&
             (SensorUart6Owner_Get() != SENSOR_UART6_OWNER_SENSOR_SAFE) &&
             !((context->owner.phase == APP_INTERFACE_OWNER_RESTORING) &&
               (SensorUart6Owner_Get() == SENSOR_UART6_OWNER_NONE) &&
               (SensorSafeUart6_IsActive() == 0U)))) {
            return APP_INTERFACE_OWNER_NOT_READY;
        }
        facts->flags |= APP_INTERFACE_OWNER_MOTION_HELD | APP_INTERFACE_OWNER_OUTPUT_HELD |
            APP_INTERFACE_OWNER_PERSISTENCE_READY;
        if (SensorUart6Owner_Get() != SENSOR_UART6_OWNER_NONE) {
            facts->flags |= APP_INTERFACE_OWNER_UART_HELD;
        }
    } else {
        if (Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK) {
            return APP_INTERFACE_OWNER_FAILED;
        }
        /* 查询只回读原恢复事实，不发起或推进输出恢复动作。 */
        if ((context->output.restore_started != 1U) || (context->output.restore_failed != 0U) ||
            now_ms < context->owner.receipt.issued_at_ms || now_ms >= context->owner.receipt.deadline_ms) {
            return APP_INTERFACE_OWNER_FAILED;
        }
        /* 当前配置和关闭状态已足够回答权限检查；不能把这次读取当作恢复完成。 */
        if ((facts->flags & required) == required) { goto capture_partial; }
        stopped = Coordinator_ReadStopped(context);
        if (stopped == APP_INTERFACE_OWNER_FAILED) { return stopped; }
        if (stopped != APP_INTERFACE_OWNER_OK) { goto capture_partial; }
        activity = Coordinator_Activity(&context->owner.activity);
        if (Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK) {
            return APP_INTERFACE_OWNER_FAILED;
        }
        /* 需要恢复完成事实时才采集实际反馈；最终提交仍独立回读。 */
        outputs = AppInterfaceBoardOutput_ReadRestoreFact(&context->output, &activity,
            context->owner.receipt.action_id, now_ms, &output_generation);
        if ((outputs != APP_INTERFACE_ENGINEERING_PORT_OK) &&
            (outputs != APP_INTERFACE_ENGINEERING_PORT_PENDING) &&
            (outputs != APP_INTERFACE_ENGINEERING_PORT_NOT_READY)) {
            return Coordinator_Fail(context, COORDINATOR_FAULT);
        }
        if ((outputs != APP_INTERFACE_ENGINEERING_PORT_OK) || (context->ordinary_protocol_restored != 1U) ||
            (SensorSafeUart6_IsActive() != 0U) ||
            ((uint32_t)SensorUart6Owner_Get() != context->snapshot.ordinary_owner) ||
            (MULTIPARAM_V4_GetCommunicationMode() != context->snapshot.ordinary_protocol)) {
            goto capture_partial;
        }
        if (context->snapshot.ordinary_active_receive != 0U) {
            if ((MULTIPARAM_V4_IsSnapshotFresh(context->binding.runtime_limits.maximum_sample_age_ms) != 1U) ||
                (MULTIPARAM_V4_CopyLatestSnapshot(&stream) != NO_ERROR) || (stream.valid != 1U) ||
                (stream.address != context->snapshot.endpoint_address) ||
                (MULTIPARAM_V4_GetRestoreMode(stream.status_word) != context->snapshot.expected_original_mode)) {
                goto capture_partial;
            }
        }
        /* 恢复事实回读也含I/O；不能用末尾的新捕获时间掩盖此前停机观察已过期。 */
        if (Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK ||
            now_ms < context->owner.receipt.issued_at_ms || now_ms >= context->owner.receipt.deadline_ms ||
            now_ms < context->motion.read_completed_at_ms) { return APP_INTERFACE_OWNER_FAILED; }
        if (now_ms - context->motion.read_started_at_ms >=
            context->binding.runtime_limits.maximum_sample_age_ms) { goto capture_partial; }
        facts->output_generation = output_generation;
        facts->flags |= APP_INTERFACE_OWNER_MODE_ORDINARY | APP_INTERFACE_OWNER_RESOURCES_ORDINARY |
            APP_INTERFACE_OWNER_OUTPUTS_ORDINARY | APP_INTERFACE_OWNER_MOTION_STOPPED |
            APP_INTERFACE_OWNER_SENSOR_STOPPED | APP_INTERFACE_OWNER_UART_ORDINARY;
    }
capture_partial:
    if (Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK) { return APP_INTERFACE_OWNER_FAILED; }
    facts->captured_at_ms = now_ms;
    facts->observation_sequence = ++context->fact_sequence;
    return APP_INTERFACE_OWNER_OK;
}

/* 授票、恢复完成和最终栅栏的原入口始终要求完整事实，不复用权限读取结果。 */
static AppInterfaceOwnerResult Coordinator_ReadFacts(void *opaque, AppInterfaceOwnerFacts *facts)
{
    return Coordinator_ReadRequiredFacts(opaque, APP_INTERFACE_OWNER_RESTORE_FACTS, facts);
}

/* 把同一交接资源提升给候选票，部分失败不授动作。 */
static AppInterfaceOwnerResult Coordinator_Promote(void *opaque,
    const AppInterfaceOwnerHandoverIdentity *handover, const AppInterfaceOwnerTicket *candidate)
{
    BoardCoordinator *context = opaque;
    if ((context == NULL) || (handover == NULL) || (candidate == NULL) ||
        (context->uart_held != 1U) || (context->motion_held != 1U) ||
        (SensorUart6Owner_Get() != SENSOR_UART6_OWNER_ENGINEERING_HANDOVER) ||
        (context->resource_generation == UINT32_MAX)) { return APP_INTERFACE_OWNER_NOT_READY; }
    if (AppInterfaceBoardOutput_PromoteHandover(&context->output, &context->owner,
            handover, candidate) != APP_INTERFACE_ENGINEERING_PORT_OK) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    context->ticket = *candidate;
    context->promoted = 1U;
    context->resource_generation++;
    context->snapshot.resource_generation = context->resource_generation;
    context->snapshot.output_generation = context->output.generation;
    return APP_INTERFACE_OWNER_OK;
}

/* 按当前真实阶段写原日志，保留同一活动身份。 */
static AppInterfaceOwnerResult Coordinator_WriteJournal(void *opaque,
    const AppInterfaceOwnerJournal *record)
{
    BoardCoordinator *context = opaque;
    context->snapshot.origin = APP_INTERFACE_BOARD_ORIGIN_RUNTIME_ACCEPTED;
    context->snapshot.presence |= APP_INTERFACE_BOARD_SAFETY_ID_PRESENT;
    context->snapshot.presence &= ~APP_INTERFACE_BOARD_PREACCEPT_PRESENT;
    (void)memset(&context->snapshot.preaccept_receipt, 0, sizeof(context->snapshot.preaccept_receipt));
    /* 授票可能到达SENSOR_START前先持久记录接收、会话和事务副作用；ACQUIRING只表示债务，不证明HELD。 */
    Coordinator_ResourceAcquiring(context, COORD_RESOURCE(UART6_RX_DMA));
    Coordinator_ResourceAcquiring(context, COORD_RESOURCE(UART6_INFLIGHT));
    Coordinator_ResourceAcquiring(context, COORD_RESOURCE(SENSOR_SAFE_SESSION));
    if (Coordinator_ObserveResources(context) != APP_INTERFACE_ENGINEERING_PORT_OK) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    context->snapshot.persisted_obligations |= context->snapshot.cleanup_mask;
    context->snapshot.safety_start_identity.schema = 1U;
    context->snapshot.safety_start_identity.length = 16U;
    /* 显式编码规范身份，不持久化指针或直接转储结构体。 */
    {
        uint32_t index;
        for (index = 0U; index < 8U; ++index) {
            context->snapshot.safety_start_identity.bytes[index] = (uint8_t)(record->ticket >> (8U * index));
        }
        for (index = 0U; index < 4U; ++index) {
            context->snapshot.safety_start_identity.bytes[8U + index] = (uint8_t)(record->generation >> (8U * index));
            context->snapshot.safety_start_identity.bytes[12U + index] = (uint8_t)(record->config_generation >> (8U * index));
        }
    }
    return AppInterfaceBoardPersistence_CommitPhase(&context->persistence, &context->journal,
        APP_INTERFACE_BOARD_JOURNAL_SAFETY_ACTIVE, &context->snapshot, record);
}

/* 独立读取原owner日志，不把写回显当提交证明。 */
static AppInterfaceOwnerResult Coordinator_ReadJournal(void *opaque, AppInterfaceOwnerJournal *record)
{
    BoardCoordinator *context = opaque;
    return AppInterfaceBoardJournal_ReadJournal(&context->journal, record);
}

/*
 * 函数用途：纯持有权与原恢复回执核验，允许普通门关闭期间执行必要V4恢复。
 * 调用场景：实际静默后的模式/功能恢复及每笔串口有界等待。
 * 关键约束：不调用Owner_Check/ReadFacts递归采集，不重签票或续截止，不把恢复资格当测量资格。
 */
static uint32_t Coordinator_CheckV4Restore(void *opaque)
{
    BoardCoordinator *context = opaque;
    uint64_t now_ms = 0U;
    SensorUart6Owner uart_owner;
    AppInterfaceEngineeringActivity activity;
    if (context != &s_coordinator || AppInterfaceContext_IsThread() != 1U || context->installed != 1U ||
        context->phase != APP_INTERFACE_BOARD_COORDINATOR_RESTORING || context->restore_submitted != 1U ||
        context->output_held != 1U || context->promoted != 1U || context->fence_active != 0U ||
        context->owner.phase != APP_INTERFACE_OWNER_RESTORING || context->owner.restore_submitted != 1U ||
        !AppInterfaceOwner_SameTicket(&context->owner.receipt.activity, &context->ticket) ||
        context->owner.receipt.domain != APP_INTERFACE_OWNER_BOARD || context->owner.receipt.action_id == 0U ||
        context->owner.receipt.action_id == UINT32_MAX ||
        (context->owner.first_fault_code != 0U && !AppInterfaceOwner_RecoveryRestoreAuthorized(&context->owner)) ||
        SensorSafeUart6_IsActive() != 0U) { return SYSTEM_CALL_CONDITION_ERROR; }
    activity = Coordinator_Activity(&context->ticket);
    uart_owner = SensorUart6Owner_Get();
    if ((uart_owner != SENSOR_UART6_OWNER_NONE && uart_owner != SENSOR_UART6_OWNER_DM4_V4_ACTIVE &&
         uart_owner != SENSOR_UART6_OWNER_DM4_V4_INTERACTIVE) ||
        Coordinator_CheckCustody(context, &activity) != APP_INTERFACE_ENGINEERING_PORT_OK ||
        Coordinator_ReadGateCustody(context) != APP_INTERFACE_OWNER_OK ||
        Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK ||
        now_ms < context->owner.receipt.issued_at_ms || now_ms >= context->owner.receipt.deadline_ms ||
        Coordinator_ServiceChunk(context) != APP_INTERFACE_OWNER_OK) {
        return context->first_error != 0U ? context->first_error : SYSTEM_CALL_CONDITION_ERROR;
    }
    /* 维护有真实I/O耗时，返回后再核同一绝对截止，不能据维护前时间继续发包。 */
    if (Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK ||
        now_ms >= context->owner.receipt.deadline_ms) { return SYSTEM_CALL_CONDITION_ERROR; }
    return NO_ERROR;
}

/* 只向原普通owner提交已冻结恢复值，不重放旧命令。 */
static AppInterfaceOwnerResult Coordinator_BeginOrdinary(void *opaque,
    const AppInterfaceOwnerTicket *ticket, uint32_t action_id, uint64_t issued, uint64_t deadline)
{
    BoardCoordinator *context = opaque;
    SafetyRuntimeAction action = {0};
    AppInterfaceEngineeringActivity activity;
    AppInterfaceEngineeringPortResult outputs;
    uint32_t result;
    if ((context == NULL) || !AppInterfaceOwner_SameTicket(ticket, &context->ticket) ||
        (context->restore_submitted != 0U) || (SensorSafeUart6_IsActive() != 0U) ||
        (SensorUart6Owner_Get() != SENSOR_UART6_OWNER_NONE)) { return APP_INTERFACE_OWNER_NOT_READY; }
    context->restore_submitted = 1U;
    context->phase = APP_INTERFACE_BOARD_COORDINATOR_RESTORING;
    activity = Coordinator_Activity(ticket);
    action.type = SAFETY_RUNTIME_ACTION_RESTORE_READY; action.action_id = action_id;
    /* 原模式/功能、身份与R65仍逐项真实回读；专用窗口不把关闭普通域误判为业务切换。 */
    result = MULTIPARAM_V4_RestoreForEngineering(context->snapshot.expected_original_mode,
        context->parameters.sensorID, (multiparam_v4_communication_mode_t)context->snapshot.ordinary_protocol,
        Coordinator_CheckV4Restore, context);
    if (result != NO_ERROR) { return Coordinator_Fail(context, result); }
    context->ordinary_protocol_restored = 1U;
    outputs = AppInterfaceBoardOutput_RestoreOutputs(&context->output, &activity, &action,
        &context->original_outputs, issued, deadline);
    /* Begin已被拒绝、部分写入失败或结果不确定时不宣称接受；原输出错误仍保留在输出owner。 */
    if ((context->output.restore_started != 1U) || (context->output.restore_failed != 0U) ||
        ((outputs != APP_INTERFACE_ENGINEERING_PORT_OK) &&
         (outputs != APP_INTERFACE_ENGINEERING_PORT_PENDING) &&
         (outputs != APP_INTERFACE_ENGINEERING_PORT_NOT_READY))) {
        return Coordinator_Fail(context, COORDINATOR_FAULT);
    }
    return APP_INTERFACE_OWNER_OK;
}

static AppInterfaceOwnerResult Coordinator_EnterFence(void *opaque,
    const AppInterfaceOwnerReceipt *receipt);
static void Coordinator_Publish(void *opaque, const AppInterfaceOwnerReceipt *receipt);
static void Coordinator_LeaveFence(void *opaque);

/* FRAM块间维护原AO，不能延长原活动截止。 */
static AppInterfaceOwnerResult Coordinator_ServiceChunk(void *opaque)
{
    BoardCoordinator *context = opaque;
    AppInterfaceEngineeringPortResult result = APP_INTERFACE_ENGINEERING_PORT_OK;
    uint64_t now_ms = 0U;
    if ((context == NULL) ||
        (context->first_error != 0U) || (Coordinator_IndependentInhibit() != 0U) ||
        (Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK)) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    if ((context->owner.phase == APP_INTERFACE_OWNER_RESTORING) ||
        (context->owner.phase == APP_INTERFACE_OWNER_ORDINARY_READY) ||
        (context->owner.phase == APP_INTERFACE_OWNER_COMMITTING)) {
        if (now_ms >= context->owner.receipt.deadline_ms) { return APP_INTERFACE_OWNER_FAILED; }
    } else if ((context->handover.reservation_id != 0U) && (context->promoted == 0U) &&
               (now_ms >= context->handover.deadline_ms)) { return APP_INTERFACE_OWNER_FAILED; }
    if ((context->output_held == 1U) && (context->owner.grant_in_progress != 0U || context->promoted == 0U)) {
        result = AppInterfaceBoardOutput_MaintainHandoverAo(&context->output,
            &context->owner, &context->handover, now_ms);
    } else if (context->output_held == 1U) {
        AppInterfaceEngineeringActivity activity = Coordinator_Activity(&context->ticket);
        result = AppInterfaceBoardOutput_MaintainAo(&context->output, &activity, now_ms);
    }
    if (result != APP_INTERFACE_ENGINEERING_PORT_OK) { return APP_INTERFACE_OWNER_FAILED; }
    return Coordinator_Time(context, &now_ms);
}

/* 身份区I/O沿已有启动或HELLO窗口核权，不凭普通活动票或续订请求另开截止。 */
static uint8_t Coordinator_IdentityWindow(BoardCoordinator *context)
{
    uint64_t now_ms = 0U, issued = 0U, deadline = 0U;
    AppInterfaceEngineeringActivity activity = Coordinator_Activity(&context->ticket);
    AppInterfaceRecoveryCleanupWindow recovery = {0};
    SafetyRuntimeAction action = {0};
    if (AppInterfaceContext_IsThread() != 1U || context->installed != 1U ||
        context->native_identity_selected != 1U || context->identity_failed != 0U ||
        context->first_error != 0U || Coordinator_IndependentInhibit() != 0U ||
        context->fence_active != 0U || context->resources_closed_prepared != 0U ||
        Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK) { return 0U; }
    if (context->identity_initializing == 1U) {
        if (context->phase != APP_INTERFACE_BOARD_COORDINATOR_INSTALLED ||
            context->owner.cleanup_required != 0U || AppInterfaceEngineering_IsActive() != 0U ||
            now_ms < context->identity_started_ms || now_ms >= context->identity_deadline_ms) { return 0U; }
        /* 只在显式本地初始化调用的动态范围持有凭据，每笔事务前后重新核验。 */
        if (context->identity_maintenance_receipt != NULL &&
            (context->config.CheckLocalMaintenance == NULL ||
             context->config.CheckLocalMaintenance(context->config.maintenance_context,
                 context->identity_maintenance_receipt) != APP_INTERFACE_OWNER_OK)) { return 0U; }
        /* 外部鉴权也计入同一墙钟预算，不能用调用前的时间放行过期写入。 */
        return (uint8_t)(Coordinator_Time(context, &now_ms) == APP_INTERFACE_OWNER_OK &&
            now_ms >= context->identity_started_ms && now_ms < context->identity_deadline_ms);
    }
    if (context->promoted != 1U || context->published != 0U) { return 0U; }
    if (context->handover_cancel_requested == 1U) {
        if (AppInterfaceBoardCoordinator_ReadHandoverCancelWindow(&activity, &recovery) != APP_INTERFACE_OWNER_OK) { return 0U; }
        issued = recovery.issued_at_ms; deadline = recovery.deadline_ms;
    } else if (context->recovery_pending == 1U) {
        if (AppInterfaceBoardCoordinator_ReadRecoveryCleanupWindow(&activity, &recovery) !=
            APP_INTERFACE_OWNER_OK) { return 0U; }
        issued = recovery.issued_at_ms; deadline = recovery.deadline_ms;
    } else if (context->sensor_action_type == SAFETY_RUNTIME_ACTION_TRIP) {
        if (AppInterfaceBoardCoordinator_ReadTripCleanupWindow(&activity, &recovery) !=
            APP_INTERFACE_OWNER_OK) { return 0U; }
        issued = recovery.issued_at_ms; deadline = recovery.deadline_ms;
    } else {
        action.type = context->sensor_action_type; action.action_id = context->sensor_action_id;
        /* 同号待办STOP沿运行核退出链申请HELLO身份；不授新START，不改变原动作截止。 */
        if ((action.type != SAFETY_RUNTIME_ACTION_SENSOR_START &&
             action.type != SAFETY_RUNTIME_ACTION_SENSOR_STOP) ||
            context->sensor_resources_registered != 1U ||
            (action.type == SAFETY_RUNTIME_ACTION_SENSOR_START &&
             AppInterfaceEngineering_ShouldInvalidateSamples() != 0U) ||
            Coordinator_CheckCustody(context, &activity) != APP_INTERFACE_ENGINEERING_PORT_OK ||
            AppInterfaceEngineering_ReadActionWindow(&activity, &action, &issued, &deadline) !=
                APP_INTERFACE_ENGINEERING_PORT_OK) { return 0U; }
    }
    return (uint8_t)(Coordinator_Time(context, &now_ms) == APP_INTERFACE_OWNER_OK &&
        now_ms >= issued && now_ms < deadline);
}

/* 身份回调只能返回布尔值，具体FRAM错误保留在原协调器；在途续订失败撤销旧RAM区间并硬锁存。 */
static uint8_t Coordinator_IdentityFailure(BoardCoordinator *context, SafetyFramStatus status)
{
    context->identity_storage_status = status;
    context->identity_result = SENSOR_SAFE_IDENTITY_STORAGE_ERROR;
    context->identity_failed = 1U; context->native_identity.initialized = 0U;
    if (context->identity_initializing == 0U) {
        AppInterfaceEngineering_ReportFault(COORDINATOR_FAULT);
    }
    return 0U;
}

/* 每笔完整64字节读独立取还原身份票；票归还后才维护AO，不跨调度保留FRAM事务。 */
static uint8_t Coordinator_IdentityRead(uint32_t address, uint8_t *data, size_t length)
{
    BoardCoordinator *context = &s_coordinator;
    SafetyFramTransaction transaction;
    SafetyFramStatus status, ended;
    size_t i;
    uint8_t all_zero = 1U, all_erased = 1U;
    if (data == NULL || length != SENSOR_SAFE_IDENTITY_SLOT_SIZE ||
        (address != SENSOR_SAFE_IDENTITY_SLOT_A_ADDRESS && address != SENSOR_SAFE_IDENTITY_SLOT_B_ADDRESS)) {
        return Coordinator_IdentityFailure(context, SAFETY_FRAM_OUT_OF_RANGE);
    }
    if (!Coordinator_IdentityWindow(context) || Coordinator_ServiceChunk(context) != APP_INTERFACE_OWNER_OK ||
        !Coordinator_IdentityWindow(context)) { return Coordinator_IdentityFailure(context, SAFETY_FRAM_STATE_ERROR); }
    transaction = SafetyFram_Begin(SAFETY_FRAM_OWNER_SENSOR_IDENTITY, address, (uint32_t)length, SAFETY_FRAM_READ);
    if (transaction.status != SAFETY_FRAM_OK) { return Coordinator_IdentityFailure(context, transaction.status); }
    status = SafetyFram_Read(transaction, 0U, data, (uint32_t)length);
    ended = SafetyFram_End(transaction);
    if (ended != SAFETY_FRAM_OK) { status = ended; }
    if (status != SAFETY_FRAM_OK) { return Coordinator_IdentityFailure(context, status); }
    if (!Coordinator_IdentityWindow(context)) { return Coordinator_IdentityFailure(context, SAFETY_FRAM_STATE_ERROR); }
    if (context->identity_initializing == 1U) {
        for (i = 0U; i < length; ++i) {
            if (data[i] != 0U) { all_zero = 0U; }
            if (data[i] != 0xFFU) { all_erased = 0U; }
        }
        if (all_zero != 0U || all_erased != 0U) {
            context->identity_blank_mask |= (address == SENSOR_SAFE_IDENTITY_SLOT_A_ADDRESS) ? 1U : 2U;
        }
    }
    return 1U;
}

/* 只传输原Identity编码的整槽；双槽提交和独立回读继续由原实现负责，不复制算法。 */
static uint8_t Coordinator_IdentityWrite(uint32_t address, const uint8_t *data, size_t length)
{
    BoardCoordinator *context = &s_coordinator;
    SafetyFramTransaction transaction;
    SafetyFramStatus status, ended;
    /* 原Initialize允许双空白自动预留；适配层在任何写票前阻止未授权的首次初始化。 */
    if (context->identity_initializing == 1U && context->identity_blank_mask == 3U &&
        context->identity_maintenance_receipt == NULL) { return 0U; }
    if (data == NULL || length != SENSOR_SAFE_IDENTITY_SLOT_SIZE ||
        (address != SENSOR_SAFE_IDENTITY_SLOT_A_ADDRESS && address != SENSOR_SAFE_IDENTITY_SLOT_B_ADDRESS)) {
        return Coordinator_IdentityFailure(context, SAFETY_FRAM_OUT_OF_RANGE);
    }
    if (!Coordinator_IdentityWindow(context) || Coordinator_ServiceChunk(context) != APP_INTERFACE_OWNER_OK ||
        !Coordinator_IdentityWindow(context)) { return Coordinator_IdentityFailure(context, SAFETY_FRAM_STATE_ERROR); }
    transaction = SafetyFram_Begin(SAFETY_FRAM_OWNER_SENSOR_IDENTITY, address, (uint32_t)length, SAFETY_FRAM_WRITE);
    if (transaction.status != SAFETY_FRAM_OK) { return Coordinator_IdentityFailure(context, transaction.status); }
    status = SafetyFram_WriteChunk(transaction, 0U, data, (uint32_t)length);
    ended = SafetyFram_End(transaction);
    if (ended != SAFETY_FRAM_OK) { status = ended; }
    if (status != SAFETY_FRAM_OK) { return Coordinator_IdentityFailure(context, status); }
    if (!Coordinator_IdentityWindow(context)) { return Coordinator_IdentityFailure(context, SAFETY_FRAM_STATE_ERROR); }
    return 1U;
}

/* 启动仅恢复有效旧记录；本地凭据才允许双空白初始化，原核仍拒绝损坏、冲突和耗尽。 */
static AppInterfaceOwnerResult Coordinator_PrepareIdentity(BoardCoordinator *context, const void *receipt)
{
    const SensorSafeIdentityOps ops = {Coordinator_IdentityRead, Coordinator_IdentityWrite};
    uint64_t now_ms = 0U;
    if (context->native_identity_selected != 1U) {
        return (context->binding.identity != NULL && context->binding.identity->initialized == 1U) ?
            APP_INTERFACE_OWNER_OK : APP_INTERFACE_OWNER_NOT_READY;
    }
    if (context->native_identity.initialized == 1U && context->identity_failed == 0U) { return APP_INTERFACE_OWNER_OK; }
    if (context->installed != 1U || AppInterfaceContext_IsThread() != 1U || context->identity_initializing != 0U ||
        context->identity_failed != 0U || context->phase != APP_INTERFACE_BOARD_COORDINATOR_INSTALLED ||
        context->owner.cleanup_required != 0U || context->first_error != 0U ||
        AppInterfaceEngineering_IsActive() != 0U || context->binding.sensor.control_timeout_ms == 0U ||
        Coordinator_IndependentInhibit() != 0U ||
        Coordinator_ReadStopped(context) != APP_INTERFACE_OWNER_OK ||
        AoOutput_CheckMeasurementStart() != NO_ERROR || RelayOutput_CheckMeasurementStart() != NO_ERROR ||
        Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK ||
        now_ms > UINT64_MAX - context->binding.sensor.control_timeout_ms) { return APP_INTERFACE_OWNER_NOT_READY; }
    if (receipt != NULL && (context->config.CheckLocalMaintenance == NULL ||
        context->config.CheckLocalMaintenance(context->config.maintenance_context, receipt) != APP_INTERFACE_OWNER_OK)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    context->identity_started_ms = now_ms;
    context->identity_deadline_ms = now_ms + context->binding.sensor.control_timeout_ms;
    context->identity_maintenance_receipt = receipt;
    context->identity_initializing = 1U; context->identity_blank_mask = 0U;
    context->identity_storage_status = SAFETY_FRAM_OK;
    context->identity_result = SensorSafeIdentity_Initialize(&context->native_identity, &ops);
    if (context->identity_result == SENSOR_SAFE_IDENTITY_OK && !Coordinator_IdentityWindow(context)) {
        (void)Coordinator_IdentityFailure(context, SAFETY_FRAM_STATE_ERROR);
        context->identity_result = SENSOR_SAFE_IDENTITY_STORAGE_ERROR;
    }
    context->identity_initializing = 0U; context->identity_maintenance_receipt = NULL;
    if (context->identity_result == SENSOR_SAFE_IDENTITY_OK && context->identity_failed == 0U) {
        return APP_INTERFACE_OWNER_OK;
    }
    /* 只有确实双空白且未发写票可等待本地初始化；其它失败本启动不自动重置或重试。 */
    if (context->identity_blank_mask == 3U && receipt == NULL && context->identity_failed == 0U &&
        context->identity_storage_status == SAFETY_FRAM_OK &&
        context->identity_result == SENSOR_SAFE_IDENTITY_STORAGE_ERROR) { return APP_INTERFACE_OWNER_NOT_READY; }
    context->identity_failed = 1U; context->native_identity.initialized = 0U;
    return APP_INTERFACE_OWNER_FAILED;
}

/*
 * 函数用途：只为原普通流停流核验已接受并排空的真实交接，不把预约当作测量票。
 * 调用场景：原V4停流事务每次有界等待及首次线路操作之前。
 * 关键约束：仍核同次持久意图、实际双门凭据、原截止、输出维护和独立故障；取消不阻止必要停流清理。
 */
static uint32_t Coordinator_CheckV4HandoverStop(void *opaque)
{
    BoardCoordinator *context = opaque;
    uint32_t async_error;
    uint64_t now_ms = 0U;
    if (context != &s_coordinator || AppInterfaceContext_IsThread() != 1U || context->installed != 1U ||
        context->phase != APP_INTERFACE_BOARD_COORDINATOR_DRAINING || context->promoted != 0U ||
        context->output_held != 1U || AppInterfaceBoardCoordinator_HasAcceptedHandover() != 1U ||
        context->first_error != 0U || context->owner.first_fault_code != 0U) {
        return SYSTEM_CALL_CONDITION_ERROR;
    }
    async_error = FaultManager_GetLatchedAsyncError();
    if (async_error != NO_ERROR) { return async_error; }
    /* 外来协议owner不能借本次停流核验访问其DMA，实际V4事务仍须配对Acquire/Release。 */
    if (SensorUart6Owner_Get() != SENSOR_UART6_OWNER_NONE &&
        SensorUart6Owner_Get() != SENSOR_UART6_OWNER_DM4_V4_ACTIVE &&
        SensorUart6Owner_Get() != SENSOR_UART6_OWNER_DM4_V4_INTERACTIVE) {
        return SENSOR_MODE_NOT_READY;
    }
    if (AppInterfaceBoardOwnerGate_CheckClosed(&context->gate) != APP_INTERFACE_OWNER_OK ||
        Coordinator_ServiceChunk(context) != APP_INTERFACE_OWNER_OK) {
        return context->first_error != 0U ? context->first_error : SYSTEM_CALL_CONDITION_ERROR;
    }
    /* 同一进入交接截止也覆盖AO维护耗时，不允许维护后越窗继续停流事务。 */
    if (Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK ||
        now_ms >= context->handover.deadline_ms) { return SYSTEM_CALL_CONDITION_ERROR; }
    return NO_ERROR;
}

/* 普通V4等待间服务已取得的AO义务，不重入日志。 */
static uint32_t Coordinator_ServiceV4Wait(void *opaque)
{
    BoardCoordinator *context = opaque;
    if ((context == NULL) || (AppInterfaceContext_IsThread() != 1U)) { return SYSTEM_CALL_CONDITION_ERROR; }
    /* 意图提交前仍由普通V4维护；只有持久交接或恢复持有期才调用专用AO端口。 */
    if ((context->output_held == 0U) &&
        (context->phase < APP_INTERFACE_BOARD_COORDINATOR_INTENT)) { return NO_ERROR; }
    if (Coordinator_ServiceChunk(context) != APP_INTERFACE_OWNER_OK) {
        (void)Coordinator_Fail(context, COORDINATOR_FAULT);
        return SYSTEM_CALL_CONDITION_ERROR;
    }
    return NO_ERROR;
}

/* 启动最终提交前核实际时钟和债务，不重建资格。 */
static AppInterfaceOwnerResult Coordinator_BootFence(void *opaque)
{
    BoardCoordinator *context = opaque;
    if ((context == NULL) || (context->boot_fence_prepared != 1U) ||
        (context->first_error != 0U) || (Coordinator_IndependentInhibit() != 0U) ||
        (context->persistence.recovery_required != 0U)) { return APP_INTERFACE_OWNER_NOT_READY; }
    return APP_INTERFACE_OWNER_OK;
}

/* CLOSED前冻结实际资源与RAM映像，栅栏内不让出调度。 */
static AppInterfaceOwnerResult Coordinator_EnterFence(void *opaque,
    const AppInterfaceOwnerReceipt *receipt)
{
    BoardCoordinator *context = opaque;
    AppInterfaceEngineeringActivity activity;
    AppInterfaceBoardAoMaintenanceReadback maintenance = {0};
    AppInterfaceOwnerFacts facts = {0};
    uint64_t now_ms = 0U, required;
    if ((context == NULL) || (receipt == NULL) || (AppInterfaceContext_IsThread() != 1U) ||
        (context->owner.phase != APP_INTERFACE_OWNER_COMMITTING) ||
        (context->first_error != 0U) || !AppInterfaceOwner_SameTicket(&receipt->activity, &context->ticket) ||
        (context->resources_closed_prepared != 1U) ||
        (receipt->action_id != context->restore_action_id) ||
        (receipt->issued_at_ms != context->restore_issued_ms) ||
        (receipt->deadline_ms != context->restore_deadline_ms) ||
        (Coordinator_ClosedSensorFacts(context) != 1U) ||
        (receipt->action_id != context->ordinary_receipt.action_id) ||
        (Coordinator_ServiceChunk(context) != APP_INTERFACE_OWNER_OK) ||
        (Coordinator_ReadFacts(context, &facts) != APP_INTERFACE_OWNER_OK) ||
        ((facts.flags & APP_INTERFACE_OWNER_RESTORE_FACTS) != APP_INTERFACE_OWNER_RESTORE_FACTS)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    /* 新独立故障由原来源负责恢复，不能被准备中的普通映像清掉或视为已复位。 */
    {
        const uint32_t async_error = FaultManager_GetLatchedAsyncError();
        if (async_error != NO_ERROR) {
            if (context->first_error == 0U) { context->first_error = async_error; }
            return APP_INTERFACE_OWNER_NOT_READY;
        }
    }
    activity = Coordinator_Activity(&context->ticket);
    if ((AppInterfaceEngineering_PrepareOrdinaryImage(&activity, receipt->issued_at_ms,
            receipt->deadline_ms, &context->ordinary_image) != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (AppInterfaceBoardOutput_PrepareOrdinaryHandoff(&context->output, &activity,
            receipt->issued_at_ms, receipt->deadline_ms, &context->ao_handoff) != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (AppInterfaceBoardOutput_ReadPreparedOrdinaryHandoff(&context->output, &activity,
            &context->ao_handoff) != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (AppInterfaceBoardOwnerGate_PreparePublication(&context->gate, receipt) != APP_INTERFACE_OWNER_OK) ||
        (Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    required = context->journal.contract.final_seal_budget_ms;
    if ((required <= 35U) || (now_ms >= receipt->deadline_ms) ||
        (required >= receipt->deadline_ms - now_ms) ||
        (AppInterfaceBoardOutput_ReadMaintenance(&context->output, &maintenance) != 1U)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    if (maintenance.armed != 0U) {
        /* 为普通owner首次完整诊断和最终标记事务留足时限，不重置保护起点。 */
        required += context->output.config.io_budget_ms;
        if ((maintenance.fault_latched != 0U) || (now_ms >= maintenance.deadline_ms) ||
            (required >= maintenance.deadline_ms - now_ms)) { return APP_INTERFACE_OWNER_NOT_READY; }
    }
    if ((Coordinator_IndependentInhibit() != 0U) ||
        (AppInterfaceEngineering_CheckOrdinaryImage(&context->ordinary_image,
            &activity, receipt->action_id) != 1U)) { return APP_INTERFACE_OWNER_NOT_READY; }
    /* 准备期间含真实输出维护与回读，进入最终持久提交前再保留新到达的异步锁存。 */
    {
        const uint32_t async_error = FaultManager_GetLatchedAsyncError();
        if (async_error != NO_ERROR) {
            if (context->first_error == 0U) { context->first_error = async_error; }
            return APP_INTERFACE_OWNER_NOT_READY;
        }
    }
    context->fence_active = 1U;
    context->phase = APP_INTERFACE_BOARD_COORDINATOR_FENCED;
    return APP_INTERFACE_OWNER_OK;
}

/* 最终栅栏发布已准备RAM状态，保留独立故障禁止。 */
static void Coordinator_Publish(void *opaque, const AppInterfaceOwnerReceipt *receipt)
{
    BoardCoordinator *context = opaque;
    AppInterfaceEngineeringActivity activity = Coordinator_Activity(&context->ticket);
    uint32_t primask = __get_PRIMASK();
    uint8_t allow_ordinary;
    uint32_t async_error;
    __disable_irq();
    /* 原故障管理器只读RAM锁存；和同次发布处于一个短临界区，不清来源，不引入CLOSED后I/O。 */
    async_error = FaultManager_GetLatchedAsyncError();
    /* 这里只保留独立到达的故障/禁止事实；CLOSED前已准备好恢复，之后不再作可能失败的复查。 */
    allow_ordinary = (uint8_t)((context->first_error == 0U) && (async_error == NO_ERROR) &&
        ((context->owner.first_fault_code == 0U) || AppInterfaceOwner_RecoveryRestoreAuthorized(&context->owner)) &&
        (AppInterfaceEngineering_CheckOrdinaryImage(&context->ordinary_image, &activity, receipt->action_id) == 1U) &&
        (Coordinator_IndependentInhibit() == 0U) &&
        (SafetyOutputAccess_EngineeringFaultInhibited() == 0U) &&
        (SafetyFram_EngineeringFaultInhibited() == 0U));
    if (allow_ordinary == 0U) {
        if (context->first_error == 0U) {
            context->first_error = async_error != NO_ERROR ? async_error : COORDINATOR_FAULT;
        }
        AppInterfaceOwner_LatchFault(&context->owner, context->first_error);
        AppInterfaceEngineering_NoteFinalCleanupFault(context->first_error);
    }
    if (allow_ordinary == 1U && context->owner.recovery_restore_authorized == 1U) {
        AppInterfaceOwner_PublishRecoveryCommit(&context->owner, receipt);
        context->recovery_phase = APP_INTERFACE_RECOVERY_RESTART_PENDING;
        context->recovery_restart_deferred = 1U;
    } else { AppInterfaceOwner_PublishBoardCommit(&context->owner, receipt); }
    if (allow_ordinary == 1U) {
        AppInterfaceBoardOutput_CommitPreparedOrdinaryHandoff(&context->output, &activity,
            &context->ao_handoff);
    }
    AppInterfaceBoardOwnerGate_CommitPublication(&context->gate, allow_ordinary);
    AppInterfaceOwner_RetireBoardCommit(&context->owner);
    context->published = 1U;
    if (allow_ordinary == 1U) {
        context->uart_held = 0U; context->motion_held = 0U; context->output_held = 0U;
        context->phase = APP_INTERFACE_BOARD_COORDINATOR_INSTALLED;
        context->handover_cancel_requested = 0U;
    } else { context->phase = APP_INTERFACE_BOARD_COORDINATOR_FAULT; }
    context->ordinary_image.Publish(context->ordinary_image.context);
    __set_PRIMASK(primask);
}

/* 退出最终临界区，不在CLOSED后引入失败路径。 */
static void Coordinator_LeaveFence(void *opaque)
{
    BoardCoordinator *context = opaque;
    context->fence_active = 0U;
}

/* 原恢复动作持口期间必须已有SAFE转NONE证明；新读仅接受独立恢复的原普通owner和协议。 */
static uint8_t Coordinator_ClosedSensorFacts(BoardCoordinator *context)
{
    AppInterfaceSensorResourceFacts facts = {0};
    if ((context->sensor_restore_registered != 1U) || (context->sensor_neutral_confirmed != 1U) ||
        (context->ordinary_protocol_restored != 1U) ||
        (AppInterfaceBinding_ReadSensorResourceFacts(&facts) != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (facts.observation_valid != 1U) || (facts.uart6.observation_valid != 1U) ||
        (Coordinator_RemoteQuiet(&facts) != 1U) ||
        (Coordinator_LocalSafeReceiverReleased(&facts) != 1U) ||
        (facts.uart6.uart_owner != context->snapshot.ordinary_owner) ||
        (MULTIPARAM_V4_GetCommunicationMode() != context->snapshot.ordinary_protocol)) {
        return 0U;
    }
    return 1U;
}

/* CLOSED前共同核验已恢复资源，未知项保留债务。 */
static uint8_t Coordinator_PrevalidateClosedResources(BoardCoordinator *context,
    const AppInterfaceOwnerReceipt *ordinary)
{
    AppInterfaceEngineeringActivity activity = Coordinator_Activity(&context->ticket);
    AppInterfaceOwnerFacts facts = {0};
    SafetyRuntimeAction action = {0};
    uint64_t issued = 0U, deadline = 0U, now_ms = 0U;
    uint32_t index;
    for (index = 0U; index < APP_INTERFACE_BOARD_RESOURCE_COUNT; ++index) {
        if (context->snapshot.resource_phase[index] == COORD_PHASE(UNKNOWN_CLEANUP_REQUIRED)) {
            return 0U;
        }
    }
    if ((context->snapshot.resource_phase[COORD_RESOURCE(UART6_RESTORE_CAPABILITY)] != COORD_PHASE(HELD)) ||
        (ordinary == NULL) || (context->owner.phase != APP_INTERFACE_OWNER_COMMITTING) ||
        !AppInterfaceOwner_SameTicket(&ordinary->activity, &context->ticket) ||
        (ordinary->action_id != context->restore_action_id) ||
        (ordinary->issued_at_ms != context->restore_issued_ms) ||
        (ordinary->deadline_ms != context->restore_deadline_ms) ||
        (ordinary->config_generation != context->snapshot.config_generation) ||
        (Coordinator_ClosedSensorFacts(context) != 1U) ||
        (Coordinator_ReadFacts(context, &facts) != APP_INTERFACE_OWNER_OK) ||
        ((facts.flags & APP_INTERFACE_OWNER_RESTORE_FACTS) != APP_INTERFACE_OWNER_RESTORE_FACTS) ||
        (facts.fault_code != 0U) || (context->first_error != 0U) ||
        (Coordinator_IndependentInhibit() != 0U)) { return 0U; }
    action.type = SAFETY_RUNTIME_ACTION_RESTORE_READY; action.action_id = ordinary->action_id;
    if ((AppInterfaceEngineering_ReadActionWindow(&activity, &action, &issued, &deadline) !=
            APP_INTERFACE_ENGINEERING_PORT_OK) || (issued != ordinary->issued_at_ms) ||
        (deadline != ordinary->deadline_ms) || (Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK) ||
        (now_ms < issued) || (now_ms >= deadline)) { return 0U; }
    return 1U;
}

/* 应用线程完成同一持久CLOSED与RAM发布事务。 */
static AppInterfaceOwnerResult Coordinator_Finalize(void *opaque, AppInterfaceOwner *owner,
    const AppInterfaceOwnerJournal *record, const AppInterfaceOwnerReceipt *ordinary,
    uint64_t publication_id)
{
    BoardCoordinator *context = opaque;
    AppInterfaceOwnerResult result;
    uint32_t saved_phase[APP_INTERFACE_BOARD_RESOURCE_COUNT];
    uint32_t saved_live, saved_cleanup, saved_persisted, index;
    uint32_t saved_fault_latched, saved_reset_required, saved_first_fault;
    uint8_t qualified_recovery;
    if ((context == NULL) || (owner != &context->owner) ||
        (Coordinator_PrevalidateClosedResources(context, ordinary) != 1U)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    qualified_recovery = AppInterfaceOwner_RecoveryRestoreAuthorized(&context->owner);
    if (qualified_recovery != 0U) {
        AppInterfaceBoardPersistedReceipt expected = {0};
        const AppInterfaceBoardPersistedReceipt *retained = &context->snapshot.restore_authority;
        Coordinator_BuildRecoveryIntent(context, &expected);
        /* 保留已持久接受的人工请求及原故障历史；CLOSED只表示没有未解决故障。 */
        if (((context->snapshot.presence & APP_INTERFACE_BOARD_RESTORE_AUTH_PRESENT) == 0U) ||
            (context->snapshot.first_fault != context->accepted_recovery.fault_code) ||
            (context->snapshot.fault_latched != 1U) || (context->snapshot.reset_required != 1U) ||
            (context->snapshot.reset_authorized != 1U) ||
            (retained->schema != expected.schema) || (retained->length != expected.length) ||
            (memcmp(retained->bytes, expected.bytes, sizeof(expected.bytes)) != 0)) {
            return APP_INTERFACE_OWNER_NOT_READY;
        }
    } else {
        context->snapshot.presence |= APP_INTERFACE_BOARD_RESTORE_AUTH_PRESENT;
        context->snapshot.restore_authority.schema = 1U;
        context->snapshot.restore_authority.length = 16U;
        {
            uint32_t i;
            for (i = 0U; i < 8U; ++i) { context->snapshot.restore_authority.bytes[i] =
                (uint8_t)(ordinary->operation_id >> (8U * i)); }
            for (i = 0U; i < 4U; ++i) {
                context->snapshot.restore_authority.bytes[8U + i] = (uint8_t)(ordinary->action_id >> (8U * i));
                context->snapshot.restore_authority.bytes[12U + i] = (uint8_t)(ordinary->config_generation >> (8U * i));
            }
        }
    }
    context->ordinary_receipt = *ordinary;
    /* 同窗联合证明的普通RAM映像才能提出空债务；暂存/封存失败保留原债务，最终栅栏重新证明实际状态。 */
    saved_fault_latched = context->snapshot.fault_latched;
    saved_reset_required = context->snapshot.reset_required;
    saved_first_fault = context->snapshot.first_fault;
    if (qualified_recovery != 0U) {
        context->snapshot.first_fault = 0U;
        context->snapshot.fault_latched = 0U; context->snapshot.reset_required = 0U;
    }
    saved_live = context->snapshot.live_acquired_mask;
    saved_cleanup = context->snapshot.cleanup_mask;
    saved_persisted = context->snapshot.persisted_obligations;
    for (index = 0U; index < APP_INTERFACE_BOARD_RESOURCE_COUNT; ++index) {
        saved_phase[index] = context->snapshot.resource_phase[index];
        context->snapshot.resource_phase[index] = COORD_PHASE(NOT_HELD);
    }
    context->snapshot.live_acquired_mask = 0U; context->snapshot.cleanup_mask = 0U;
    context->snapshot.persisted_obligations = 0U;
    context->resources_closed_prepared = 1U;
    result = AppInterfaceBoardPersistence_BindSnapshot(&context->persistence,
        APP_INTERFACE_BOARD_JOURNAL_CLOSED, &context->snapshot);
    if (result == APP_INTERFACE_OWNER_OK) {
        result = AppInterfaceBoardJournal_FinalizeClosed(&context->journal, record, ordinary, publication_id);
    }
    if (result != APP_INTERFACE_OWNER_OK) {
        context->resources_closed_prepared = 0U;
        context->snapshot.first_fault = saved_first_fault;
        context->snapshot.fault_latched = saved_fault_latched;
        context->snapshot.reset_required = saved_reset_required;
        context->snapshot.live_acquired_mask = saved_live;
        context->snapshot.cleanup_mask = saved_cleanup;
        context->snapshot.persisted_obligations = saved_persisted;
        for (index = 0U; index < APP_INTERFACE_BOARD_RESOURCE_COUNT; ++index) {
            context->snapshot.resource_phase[index] = saved_phase[index];
        }
        Coordinator_ResourcesUnknown(context, saved_cleanup | saved_persisted);
    }
    return result;
}

/* 只撤已恢复的借用引用，不替代实际资源释放。 */
static AppInterfaceOwnerResult Coordinator_Release(void *opaque, const AppInterfaceOwnerTicket *ticket)
{
    BoardCoordinator *context = opaque;
    if ((context == NULL) || (context->published != 1U) ||
        !AppInterfaceOwner_SameTicket(ticket, &context->ticket)) { return APP_INTERFACE_OWNER_NOT_READY; }
    /* 只撤销借用引用；实际owner均已纳入同一最终栅栏。 */
    return APP_INTERFACE_OWNER_OK;
}


/* 唯一原生结果owner：准备来源与提交结果共用本协调器，实际输出反馈仍归OutputPort。 */
static AppInterfaceOutputIoResult Coordinator_ResultIo(AppInterfaceEngineeringPortResult result)
{
    AppInterfaceOutputIoResult io = {result, 0U};
    return io;
}

/* 核唯一结果owner活动身份，拒绝跨票结果访问。 */
static uint8_t Coordinator_ResultActivity(BoardCoordinator *context,
    const AppInterfaceEngineeringActivity *activity)
{
    return (uint8_t)((activity != NULL) && (context->promoted == 1U) &&
        (activity->owner == &context->owner) && (activity->ticket != 0U) &&
        (activity->ticket == context->ticket.ticket) &&
        (activity->generation == context->ticket.generation));
}

/* 核同一准备结果引用，不能借新请求改旧来源。 */
static uint8_t Coordinator_ResultReference(BoardCoordinator *context,
    const AppInterfaceOutputResultReference *reference)
{
    return (uint8_t)((reference != NULL) && (reference->owner == context) &&
        (reference->ticket == context->result_reference.ticket) &&
        (reference->generation == context->result_reference.generation) &&
        (reference->valid_until_ms == context->result_reference.valid_until_ms));
}

/* 复用encoder_get_sensor_position_01mm坐标语义：罐高加有符号AS5145计数乘原轮参数除4096*100；保留原单位，仅按安全整数规则舍入，不伪造标定。 */
static AppInterfaceOwnerResult Coordinator_BindParameterCoordinate(BoardCoordinator *context,
    const SafetyConfigSourceSnapshot *source)
{
    SafetyConfigSnapshot before = {0}, after = {0};
    SafetyPositionCoordinateConversion conversion = {0};
    uint32_t wheel, height, primask;
    int64_t cable_datum;
    if (context->derive_encoder_coordinate != 1U) { return APP_INTERFACE_OWNER_OK; }
    if ((SafetyConfigSnapshot_Capture(&before) != SAFETY_CONFIG_SNAPSHOT_RESULT_OK) ||
        before.source_param_generation != context->measurement_config.source_param_generation ||
        before.source_param_crc != context->measurement_config.source_param_crc ||
        before.config_crc32c != context->measurement_config.config_crc32c) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    primask = __get_PRIMASK(); __disable_irq();
    wheel = g_deviceParams.encoder_wheel_circumference_mm;
    height = g_deviceParams.tankHeight;
    /* 安全位置使用同一尺带基准，安装身份仍按既有比较规则复核。 */
    cable_datum = DeviceParams_GetCableCoordinateHeight01mm();
    __set_PRIMASK(primask);
    if ((SafetyConfigSnapshot_Capture(&after) != SAFETY_CONFIG_SNAPSHOT_RESULT_OK) ||
        before.source_param_generation != after.source_param_generation ||
        before.source_param_crc != after.source_param_crc || before.config_crc32c != after.config_crc32c ||
        wheel == 0U || height != source->tank_height_01mm || cable_datum <= 0 ||
        cable_datum > INT32_MAX || context->config.coordinate_generation == 0U ||
        context->config.coordinate_generation == UINT32_MAX) { return APP_INTERFACE_OWNER_NOT_READY; }
    conversion.engineering_origin = cable_datum; conversion.raw_baseline_count = 0;
    conversion.polarity = SAFETY_POSITION_COORDINATE_POLARITY_SAME;
    conversion.scale_numerator = wheel; conversion.scale_denominator = UINT32_C(4096) * UINT32_C(100);
    conversion.rounding_rule = SAFETY_POSITION_COORDINATE_ROUND_NEAREST_TIES_AWAY;
    /* 同一安装代次内的普通参数保存不能重新认可改变的坐标；重新投运须提供新身份。 */
    if (context->parameter_coordinate_bound == 1U &&
        (conversion.engineering_origin != context->parameter_coordinate.engineering_origin ||
         conversion.raw_baseline_count != context->parameter_coordinate.raw_baseline_count ||
         conversion.polarity != context->parameter_coordinate.polarity ||
         conversion.scale_numerator != context->parameter_coordinate.scale_numerator ||
         conversion.scale_denominator != context->parameter_coordinate.scale_denominator ||
         conversion.rounding_rule != context->parameter_coordinate.rounding_rule)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    if (AppInterfaceBinding_SetPositionConversion(&conversion) != APP_INTERFACE_ENGINEERING_PORT_OK) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    context->parameter_coordinate = conversion; context->parameter_coordinate_bound = 1U;
    context->binding.input.position_conversion = conversion;
    return APP_INTERFACE_OWNER_OK;
}

static const char *Coordinator_RelaySettingName(SafetyOutputConfigCandidateField field)
{
    switch (field) {
    case SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_SOURCE: return "报警来源";
    case SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_CONTACT: return "触点类型";
    case SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_ALARM_MODE: return "报警模式";
    case SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_DIGITAL: return "报警组合";
    case SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_ERROR_VALUE: return "故障动作";
    case SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_DAMPING: return "阻尼";
    case SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_CLEAR: return "清除报警";
    case SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_HH: return "HH 定值或解除点";
    case SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_H: return "H 定值或解除点";
    case SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_L: return "L 定值或解除点";
    case SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_LL: return "LL 定值或解除点";
    case SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_HYSTERESIS: return "回差";
    case SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_THRESHOLD_ORDER: return "HH/H/L/LL 顺序";
    default: return "配置";
    }
}

#if COORDINATOR_MAIN_BOARD && defined(DEBUG)
/* 调试主程序仅调试测量链，配置读取与最终冻结必须核对同一禁用规则。 */
static uint8_t Coordinator_MeasurementOnly(const SafetyOutputSourceValues *output)
{
    uint32_t channel;
    if (output->ao.work_mode != AO_WORK_MODE_DISABLED) { return 0U; }
    for (channel = 0U; channel < SAFETY_OUTPUT_TARGETS_RELAY_COUNT; ++channel) {
        if (output->relay[channel].operating_mode != RELAY_ALARM_OPERATING_DISABLED) { return 0U; }
    }
    return 1U;
}
#endif

/* 交接前冻结同代真实参数，缺安全限值仍拒绝。 */
static AppInterfaceOwnerResult Coordinator_ProjectMeasurement(BoardCoordinator *context,
    const SafetyConfigSourceSnapshot *source, const SafetyConfigSnapshot *measurement,
    SafetyOutputConfigCandidate *outputs)
{
    uint32_t relay_mask = 0U;
    uint32_t channel;
    const Cpu2BoardRevision board = Cpu2Board_GetRevision();

    /* 预检与冻结共用同一板型规则。V1 只能在全部继电器禁用时参加安全测量。 */
    if ((board != CPU2_BOARD_LEGACY) && (board != CPU2_BOARD_RELAY_EXPANSION)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
#if COORDINATOR_MAIN_BOARD && defined(DEBUG)
    if (Coordinator_MeasurementOnly(&source->output) == 0U) {
        printf("界位联调要求禁用AO及全部继电器\r\n");
        return APP_INTERFACE_OWNER_NOT_READY;
    }
#endif
    if (board == CPU2_BOARD_LEGACY) {
        for (channel = 0U; channel < SAFETY_OUTPUT_TARGETS_RELAY_COUNT; ++channel) {
            if (source->output.relay[channel].operating_mode != RELAY_ALARM_OPERATING_DISABLED) {
                printf("界位启动拒绝\tV1 DO%lu 工作模式应为禁用\r\n", (unsigned long)(channel + 1U));
                return APP_INTERFACE_OWNER_NOT_READY;
            }
        }
    }
    /* 直接复用同次捕获的测量值；输出API仍独立核对源与测量绑定。 */
    const SafetyOutputConfigCandidateResult config_result =
        SafetyOutputConfigCandidate_Build(source, measurement, outputs);
    if (config_result.code != SAFETY_OUTPUT_CONFIG_CANDIDATE_RESULT_OK) {
        if ((config_result.relay_channel != 0U) &&
            (config_result.field == SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_WORK_MODE)) {
            printf("界位启动拒绝\tDO%lu 工作模式应为禁用或安全输出\r\n",
                (unsigned long)config_result.relay_channel);
        } else if (config_result.relay_channel != 0U) {
            printf("界位启动拒绝\tDO%lu %s不合格\t范围=%lu..%lu (0.1 mm)\r\n",
                (unsigned long)config_result.relay_channel,
                Coordinator_RelaySettingName(config_result.field),
                (unsigned long)measurement->position_min_01mm,
                (unsigned long)measurement->position_max_01mm);
        } else if (config_result.field == SAFETY_OUTPUT_CONFIG_CANDIDATE_FIELD_AO_WORK_MODE) {
            printf("界位启动拒绝\tAO工作模式应为禁用或安全输出\r\n");
        } else {
            printf("界位启动拒绝\tAO配置或参数快照不合格\t字段=%lu\r\n",
                   (unsigned long)config_result.field);
        }
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    for (channel = 0U; channel < SAFETY_OUTPUT_TARGETS_RELAY_COUNT; ++channel) {
        if (outputs->relay[channel].digital_source != SAFETY_RELAY_OUTPUT_SOURCE_DISABLED) {
            relay_mask |= UINT32_C(1) << channel;
        }
    }
    if (!AppInterfaceBoardOutput_ParticipationQualified(&context->output, relay_mask, outputs->ao_participation)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    /* 受理前确认本次参数请求可由已装入运动合同执行，不把范围不匹配留到接管后再故障。 */
    if (measurement->motion_command_min_raw < context->binding.motion.min_speed_x100 ||
        measurement->motion_command_max_raw > context->binding.motion.max_speed_x100 ||
        measurement->motion_command_max_raw > context->binding.input.motion_policy.maximum_speed_x100) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    /* 预检与冻结共用已批准的配置规则，同时保留工程合同校验。 */
    if (outputs->ao_participation == SAFETY_AO_PARTICIPATION_ENABLED) {
        if (outputs->ao.current_correction_mA_x1000 != 0 || outputs->ao.damping_x10_s != 0U) {
            printf("界位启动拒绝：AO 0x0606修正=%ld，0x060E阻尼=%lu，安全输出要求两项为0\r\n",
                (long)outputs->ao.current_correction_mA_x1000, (unsigned long)outputs->ao.damping_x10_s);
            return APP_INTERFACE_OWNER_NOT_READY;
        }
        if (!AppInterfaceOutputPort_AoProcessConfigValid(&context->config.ao_process_limits,
                outputs->ao.current_correction_mA_x1000, outputs->ao.damping_x10_s * 100U)) {
            return APP_INTERFACE_OWNER_NOT_READY;
        }
    }
    return APP_INTERFACE_OWNER_OK;
}

/* 普通等待只预检同代RAM源和输出配置，使用局部副本；不绑定坐标、冻结会话、预留身份或访问硬件。 */
/* 比较两份既有冻结值；当前源仍由ReadRequiredFacts完整捕获并核CRC。 */
uint8_t AppInterfaceBoardCoordinator_MatchesMeasurementConfig(
    const AppInterfaceOwner *owner, const SafetyConfigSnapshot *expected)
{
    const BoardCoordinator *context = &s_coordinator;
    return (uint8_t)((owner == &context->owner) && (expected != NULL) &&
        SafetyConfigSnapshot_IsValid(expected) &&
        SafetyConfigSnapshot_IsValid(&context->measurement_config) &&
        (expected->source_param_generation == context->measurement_config.source_param_generation) &&
        (expected->source_param_crc == context->measurement_config.source_param_crc) &&
        (expected->config_crc32c == context->measurement_config.config_crc32c));
}

AppInterfaceOwnerResult AppInterfaceBoardCoordinator_CheckMeasurementParameters(void)
{
    BoardCoordinator *context = &s_coordinator;
    SafetyConfigSourceSnapshot source = {0};
    SafetyConfigSnapshot measurement = {0};
    SafetyOutputConfigCandidate outputs = {0};
    if (AppInterfaceContext_IsThread() != 1U ||
        context->installed != 1U ||
        context->phase != APP_INTERFACE_BOARD_COORDINATOR_INSTALLED || context->first_error != 0U ||
        SafetyConfigSource_CaptureWithMeasurement(&source, &measurement) != SAFETY_CONFIG_SNAPSHOT_RESULT_OK) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    return Coordinator_ProjectMeasurement(context, &source, &measurement, &outputs);
}

/* 接受前再次冻结同代参数；坐标仍由原线程绑定，预检不能代替该最终检查。 */
static AppInterfaceOwnerResult Coordinator_FreezeMeasurement(BoardCoordinator *context)
{
    SafetyConfigSourceSnapshot source = {0};
    if (SafetyConfigSource_CaptureWithMeasurement(&source, &context->measurement_config) !=
            SAFETY_CONFIG_SNAPSHOT_RESULT_OK ||
        Coordinator_ProjectMeasurement(context, &source, &context->measurement_config,
            &context->measurement_outputs) != APP_INTERFACE_OWNER_OK) { return APP_INTERFACE_OWNER_NOT_READY; }
    return Coordinator_BindParameterCoordinate(context, &source);
}

/* 从已冻结参数构建输出计划，不改原业务参数。 */
static AppInterfaceOutputIoResult Coordinator_CapturePlan(void *opaque,
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action,
    AppInterfaceOutputPlan *plan)
{
    BoardCoordinator *context = opaque;
    uint64_t issued = 0U, deadline = 0U;
    uint32_t i;
    if (plan == NULL) { return Coordinator_ResultIo(APP_INTERFACE_ENGINEERING_PORT_NOT_READY); }
    (void)memset(plan, 0, sizeof(*plan));
    if ((context != &s_coordinator) || !Coordinator_ResultActivity(context, activity) ||
        (action == NULL) ||
        !SafetyOutputConfigCandidate_IsValidForMeasurement(&context->measurement_outputs,
            &context->measurement_config) ||
        (context->measurement_config.source_param_generation != context->snapshot.config_generation) ||
        (AppInterfaceEngineering_ReadActionWindow(activity, action, &issued, &deadline) !=
            APP_INTERFACE_ENGINEERING_PORT_OK) ||
        !SafetyConfigSnapshot_ProjectFixedFrequency(&context->measurement_config, &plan->fixed_frequency)) {
        return Coordinator_ResultIo(APP_INTERFACE_ENGINEERING_PORT_NOT_READY);
    }
    plan->targets.mode = (action->type == SAFETY_RUNTIME_ACTION_TRIP) ?
        SAFETY_OUTPUT_TARGETS_MODE_FAULT : ((action->type == SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) ?
        SAFETY_OUTPUT_TARGETS_MODE_PROCESS : SAFETY_OUTPUT_TARGETS_MODE_UNREADY);
    plan->targets.ao_participation = context->measurement_outputs.ao_participation;
    plan->targets.value_01mm = action->position_01mm;
    plan->targets.ao.range_0_01mm = context->measurement_outputs.ao.range_0_01mm;
    plan->targets.ao.range_100_01mm = context->measurement_outputs.ao.range_100_01mm;
    for (i = 0U; i < SAFETY_OUTPUT_TARGETS_RELAY_COUNT; ++i) {
        plan->targets.relay[i] = context->measurement_outputs.relay[i];
        plan->targets.previous_active_mask[i] = context->previous_active_mask[i];
    }
    plan->ao_correction_mA_x1000 = context->measurement_outputs.ao.current_correction_mA_x1000;
    if (plan->targets.ao_participation == SAFETY_AO_PARTICIPATION_ENABLED) {
        if (context->measurement_outputs.ao.damping_x10_s > UINT32_MAX / 100U) {
            return Coordinator_ResultIo(APP_INTERFACE_ENGINEERING_PORT_NOT_READY);
        }
        plan->ao_damping_ms = context->measurement_outputs.ao.damping_x10_s * 100U;
    }
    plan->ao_process_limits = context->config.ao_process_limits;
    plan->relay_stable_ms = context->output.config.relay_stable_ms;
    plan->maximum_feedback_age_ms = context->output.config.maximum_feedback_age_ms;
    plan->action_started_ms = issued; plan->action_deadline_ms = deadline;
    return Coordinator_ResultIo(APP_INTERFACE_ENGINEERING_PORT_OK);
}

/* 撤销该活动的公开结果，实际停机另走原动作链。 */
static AppInterfaceOutputIoResult Coordinator_RevokeResult(void *opaque,
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action)
{
    BoardCoordinator *context = opaque;
    (void)action;
    if ((context != &s_coordinator) || !Coordinator_ResultActivity(context, activity)) {
        return Coordinator_ResultIo(APP_INTERFACE_ENGINEERING_PORT_NOT_READY);
    }
    context->committed_result.valid = 0U;
    context->result_prepared = 0U;
    return Coordinator_ResultIo(APP_INTERFACE_ENGINEERING_PORT_OK);
}

/* 绑定原输入owner已验收来源，禁止重新采样拼结果。 */
static AppInterfaceOutputIoResult Coordinator_PrepareResult(void *opaque,
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action,
    const SafetyRuntimeTickObservation *observation, AppInterfaceOutputResultReference *reference)
{
    BoardCoordinator *context = opaque;
    AppInterfaceOutputPlan plan = {0};
    AppInterfaceInputAcceptedSource source = {0};
    uint64_t now_ms = 0U, source_ms, expiry;
    if (reference == NULL) { return Coordinator_ResultIo(APP_INTERFACE_ENGINEERING_PORT_NOT_READY); }
    (void)memset(reference, 0, sizeof(*reference));
    if ((context != &s_coordinator) || (action == NULL) ||
        (action->type != SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) || (observation == NULL) ||
        (observation->transition_valid != 1U) || (observation->reserved_zero != 0U) ||
        (Coordinator_CapturePlan(context, activity, action, &plan).result != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (Coordinator_CheckCustody(context, activity) != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        !SafetyFixedFrequency_TransitionIsCanonical(&plan.fixed_frequency, &observation->transition) ||
        (observation->transition.next_state.result_valid != 1U) ||
        (observation->transition.input.sample_counter != action->sample_counter) ||
        (observation->transition.input.current_frequency_hz_x1000 != action->frequency_hz_x1000) ||
        (Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK) ||
        (now_ms < plan.action_started_ms) || (now_ms >= plan.action_deadline_ms) ||
        (AppInterfaceBinding_ReadResultSource(activity, now_ms, 1U, &source) != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (source.sample.position_01mm != action->position_01mm) ||
        (source.sample.sample_counter != action->sample_counter) ||
        (source.sample.frequency_hz_x1000 != action->frequency_hz_x1000) ||
        (source.sample.quality_ok != 1U) || (source.motion.vzero != 1U) ||
        (source.motion.raw_velocity != 0) ||
        (observation->transition.input.active_direction != SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED) ||
        (source.observed_at_ms < source.sample.data_age_ms) ||
        (source.identity.device_id != context->snapshot.device_id) ||
        (context->next_result_ticket == UINT64_MAX) || (context->result_generation >= UINT32_MAX - 1U)) {
        return Coordinator_ResultIo(APP_INTERFACE_ENGINEERING_PORT_NOT_READY);
    }
    source_ms = source.observed_at_ms - source.sample.data_age_ms;
    if (source_ms > UINT64_MAX - context->binding.runtime_limits.maximum_sample_age_ms) {
        return Coordinator_ResultIo(APP_INTERFACE_ENGINEERING_PORT_NOT_READY);
    }
    expiry = source_ms + context->binding.runtime_limits.maximum_sample_age_ms;
    if (source.valid_until_ms < expiry) { expiry = source.valid_until_ms; }
    if (now_ms >= expiry) {
        /* 原运行核样本年龄上限也参与组合截止，过期须保留可恢复超时分类。 */
        (void)AppInterfaceEngineering_ReportInputSnapshotTimeout(activity);
        return Coordinator_ResultIo(APP_INTERFACE_ENGINEERING_PORT_NOT_READY);
    }
    context->prepared_source = source;
    context->result_reference.owner = context;
    context->result_reference.ticket = context->next_result_ticket++;
    context->result_reference.generation = ++context->result_generation;
    context->result_reference.valid_until_ms = expiry;
    context->prepared_result_action_id = action->action_id;
    context->result_prepared = 1U;
    *reference = context->result_reference;
    return Coordinator_ResultIo(APP_INTERFACE_ENGINEERING_PORT_OK);
}

/* 实际输出确认后提交同一来源结果，不提前发布。 */
static AppInterfaceOutputIoResult Coordinator_CommitResult(void *opaque,
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action,
    const AppInterfaceOutputResultReference *reference, uint64_t confirmed_at_ms)
{
    BoardCoordinator *context = opaque;
    AppInterfaceInputAcceptedSource current = {0};
    AppInterfaceOutputPlan plan = {0};
    SafetyOutputTargets targets = {0};
    uint64_t now_ms = 0U;
    uint32_t i;
    if ((context != &s_coordinator) || (context->result_prepared != 1U) ||
        !Coordinator_ResultReference(context, reference) || (action == NULL) ||
        (action->type != SAFETY_RUNTIME_ACTION_RESULT_PUBLISH) ||
        (action->action_id != context->prepared_result_action_id) ||
        (Coordinator_CheckCustody(context, activity) != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (Coordinator_CapturePlan(context, activity, action, &plan).result != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK) ||
        (confirmed_at_ms < context->prepared_source.observed_at_ms) || (confirmed_at_ms > now_ms)) {
        return Coordinator_ResultIo(APP_INTERFACE_ENGINEERING_PORT_NOT_READY);
    }
    if (now_ms >= reference->valid_until_ms) {
        /* 反馈操作后的真实时间可能刚越过来源截止，不能降成普通提交失败或接受晚结果。 */
        (void)AppInterfaceEngineering_ReportInputSnapshotTimeout(activity);
        return Coordinator_ResultIo(APP_INTERFACE_ENGINEERING_PORT_NOT_READY);
    }
    if ((now_ms >= plan.action_deadline_ms) ||
        (AppInterfaceBinding_ReadResultSource(activity, now_ms, 1U, &current) != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (current.identity.session_id != context->prepared_source.identity.session_id) ||
        (current.identity.device_id != context->prepared_source.identity.device_id) ||
        (current.identity.source_address != context->prepared_source.identity.source_address) ||
        (current.identity.profile_config_crc32 != context->prepared_source.identity.profile_config_crc32) ||
        (current.identity.safety_param_crc32 != context->prepared_source.identity.safety_param_crc32) ||
        (current.sample.position_01mm != context->prepared_source.sample.position_01mm) ||
        (current.sample.frequency_hz_x1000 != context->prepared_source.sample.frequency_hz_x1000) ||
        (current.sample.position_01mm != action->position_01mm) ||
        (current.sample.frequency_hz_x1000 != action->frequency_hz_x1000) ||
        (current.sample.sample_counter != action->sample_counter) ||
        (current.sensor.generation != context->prepared_source.sensor.generation) ||
        (current.sample.sample_counter != context->prepared_source.sample.sample_counter) ||
        (current.observed_at_ms != context->prepared_source.observed_at_ms) ||
        (SafetyOutputTargets_Build(&plan.targets, &targets).code != SAFETY_OUTPUT_TARGETS_RESULT_OK)) {
        return Coordinator_ResultIo(APP_INTERFACE_ENGINEERING_PORT_NOT_READY);
    }
    (void)memset(&context->committed_result, 0, sizeof(context->committed_result));
    context->committed_result.position_01mm = context->prepared_source.sample.position_01mm;
    context->committed_result.frequency_hz_x1000 = context->prepared_source.sample.frequency_hz_x1000;
    context->committed_result.sample_counter = context->prepared_source.sample.sample_counter;
    context->committed_result.generation = reference->generation;
    context->committed_result.action_id = action->action_id;
    context->committed_result.activity_generation = activity->generation;
    context->committed_result.reference = *reference;
    context->committed_result.session_id = context->prepared_source.identity.session_id;
    context->committed_result.captured_at_ms = context->prepared_source.observed_at_ms;
    context->committed_result.valid_until_ms = reference->valid_until_ms;
    context->committed_result.source_param_generation = context->measurement_config.source_param_generation;
    context->committed_result.safety_config_generation = context->config.safety_config_generation;
    context->committed_result.coordinate_generation = context->config.coordinate_generation;
    for (i = 0U; i < SAFETY_OUTPUT_TARGETS_RELAY_COUNT; ++i) {
        context->previous_active_mask[i] = targets.relay[i].active_mask;
    }
    context->result_prepared = 0U;
    context->committed_result.valid = 1U;
    return Coordinator_ResultIo(APP_INTERFACE_ENGINEERING_PORT_OK);
}

/* 只读当前有效提交结果，故障或失效立即拒绝。 */
static AppInterfaceOutputIoResult Coordinator_ReadResult(void *opaque,
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action,
    const AppInterfaceOutputAuthority *authority, const AppInterfaceOutputResultReference *reference,
    uint64_t now_ms, AppInterfaceOutputCommittedResult *result)
{
    BoardCoordinator *context = opaque;
    AppInterfaceEngineeringReadback engine = {0};
    AppInterfaceInputAcceptedSource source = {0};
    if (result == NULL) { return Coordinator_ResultIo(APP_INTERFACE_ENGINEERING_PORT_NOT_READY); }
    (void)memset(result, 0, sizeof(*result));
    if ((context != &s_coordinator) || !Coordinator_ResultActivity(context, activity) ||
        !Coordinator_ResultReference(context, reference) || (context->committed_result.valid != 1U) ||
        (context->first_error != 0U) || (context->owner.first_fault_code != 0U) ||
        (Coordinator_IndependentInhibit() != 0U) || (context->owner.phase != APP_INTERFACE_OWNER_ACTIVE) ||
        (action == NULL) || (authority == NULL) || (context->output.held != 1U) ||
        (authority->owner != &context->output) ||
        (authority->ticket != context->output.authority.ticket) ||
        (authority->generation != context->output.authority.generation) ||
        (action->action_id != context->committed_result.action_id) ||
        (context->committed_result.source_param_generation != context->measurement_config.source_param_generation) ||
        (context->committed_result.safety_config_generation != context->config.safety_config_generation) ||
        (context->committed_result.coordinate_generation != context->config.coordinate_generation) ||
        (now_ms < context->committed_result.captured_at_ms) || (now_ms >= reference->valid_until_ms) ||
        (AppInterfaceEngineering_Readback(&engine) != 1U) ||
        (engine.state != SAFETY_RUNTIME_STATE_TRACKING) || (engine.first_fault_code != 0U) ||
        (engine.authority_lost != 0U) || (engine.maintenance_failed != 0U) ||
        (AppInterfaceBinding_ReadResultSource(activity, now_ms, 0U, &source) != APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (source.identity.session_id != context->committed_result.session_id)) {
        return Coordinator_ResultIo(APP_INTERFACE_ENGINEERING_PORT_NOT_READY);
    }
    *result = context->committed_result;
    return Coordinator_ResultIo(APP_INTERFACE_ENGINEERING_PORT_OK);
}

/* 将计划/结果回调接到本协调器，不另建结果缓存。 */
static void Coordinator_BindNativeResult(BoardCoordinator *context)
{
    (void)memset(&context->native_output_ops, 0, sizeof(context->native_output_ops));
    context->native_output_ops.Clock = App_CaptureInterfaceMonotonicClock;
    context->native_output_ops.CapturePlan = Coordinator_CapturePlan;
    context->native_output_ops.RevokeResult = Coordinator_RevokeResult;
    context->native_output_ops.PrepareResult = Coordinator_PrepareResult;
    context->native_output_ops.CommitResult = Coordinator_CommitResult;
    context->native_output_ops.ReadCommittedResult = Coordinator_ReadResult;
    context->binding.output_ops = &context->native_output_ops;
    context->binding.output_context = context;
}

/* 同一已配置Profile供启动、测量、恢复和输出核对；默认仍要求生产准入。 */
static SensorSafeResult Coordinator_LookupProfile(const AppInterfaceSensorContract *sensor,
    const SensorSafeProfileKey *key, const SensorSafeProfileContract **profile)
{
    if (key == NULL || profile == NULL) { return SENSOR_SAFE_INVALID_ARGUMENT; }
    *profile = NULL;
    if (sensor == NULL || sensor->use_candidate_profile == 0U) {
        return SensorSafeProfile_Lookup(key, 1U, profile);
    }
#if COORDINATOR_MAIN_BOARD && !defined(DEBUG)
    /* 正式主程序不接受任何调用者传入的候选合同。 */
    return SENSOR_SAFE_BAD_PROFILE;
#else
    const SensorSafeProfileContract *candidate;
    SensorSafeResult result;
    candidate = &sensor->candidate_profile;
    if (sensor->use_candidate_profile != 1U || candidate->production_admitted != 0U ||
        memcmp(&candidate->key, key, sizeof(*key)) != 0) { return SENSOR_SAFE_BAD_PROFILE; }
    result = SensorSafeProfile_ValidateContract(candidate, 0U);
    if (result == SENSOR_SAFE_OK) { *profile = candidate; }
    return result;
#endif
}

/* 预判与正式动作共用已安装配置；未安装时不能借默认候选取得资格。 */
SensorSafeResult AppInterfaceBoardCoordinator_LookupProfile(
    const SensorSafeProfileKey *key, const SensorSafeProfileContract **profile)
{
    return Coordinator_LookupProfile(s_coordinator.installed == 1U ?
        &s_coordinator.binding.sensor : NULL, key, profile);
}

/* 应用初始化装配真实配置及端口，只绑定RAM不操作硬件。 */
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_Install(const AppInterfaceBoardCoordinatorConfig *config)
{
    BoardCoordinator *context = &s_coordinator;
    AppInterfaceOwnerConfig owner = {0};
    AppInterfaceBoardPersistenceConfig persistence = {0};
    AppInterfaceBoardJournalContract journal = {0};
    AppInterfaceBoardOutputConfig output;
    AppInterfaceMotionContract motion;
    SafetyConfigSnapshot parameter_motion = {0};
    AppInterfaceInputMotionPolicy motion_policy;
    uint32_t uart_tx_budget_ms, sensor_tx_budget_ms;
    const SensorSafeProfileContract *profile = NULL;
#if COORDINATOR_MAIN_BOARD
    if (config == NULL || config != s_paired_board_config) { return APP_INTERFACE_OWNER_NOT_READY; }
#endif
    if ((config == NULL) || (context->installed != 0U) || (AppInterfaceContext_IsThread() != 1U) ||
        /* NULL显式选用本协调器适配；外部身份仍须已可靠初始化，不接管其存储。 */
        ((config->binding.identity != NULL) && (config->binding.identity->initialized != 1U)) ||
        /* 先限定端点数量和索引，避免错误配置在拒绝前越界读取。 */
        (config->binding.endpoints == NULL) || (config->binding.endpoint_count == 0U) ||
        (config->binding.endpoint_count > SENSOR_SAFE_ENDPOINT_COUNT) ||
        (config->binding.endpoint_index >= config->binding.endpoint_count) ||
        (config->binding.endpoints[config->binding.endpoint_index].device_id == 0U) ||
        ((config->binding.output_ops == NULL) && ((config->safety_config_generation == 0U) ||
         (config->safety_config_generation == UINT32_MAX) || (config->coordinate_generation == 0U) ||
         (config->coordinate_generation == UINT32_MAX))) ||
        (config->final_seal_budget_ms <= 35U)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    /* 原候选服务只支持一个端点；先验配置，避免装配后再发现选错端点。 */
    if (config->binding.sensor.use_candidate_profile != 0U &&
        (config->binding.endpoint_count != 1U || config->binding.endpoint_index != 0U ||
         Coordinator_LookupProfile(&config->binding.sensor,
            &config->binding.endpoints[0].profile_key, &profile) != SENSOR_SAFE_OK)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    /* UART适配和协议发送共用一个显式预算；只给一处时接到另一处，冲突或全缺在身份I/O前拒绝。 */
    uart_tx_budget_ms = config->binding.uart_tx_budget_ms;
    sensor_tx_budget_ms = config->binding.sensor.maximum_tx_budget_ms;
    if (uart_tx_budget_ms == 0U) { uart_tx_budget_ms = sensor_tx_budget_ms; }
    if (sensor_tx_budget_ms == 0U) { sensor_tx_budget_ms = uart_tx_budget_ms; }
    if (uart_tx_budget_ms == 0U || uart_tx_budget_ms == UINT32_MAX ||
        uart_tx_budget_ms != sensor_tx_budget_ms ||
        config->binding.sensor.control_timeout_ms <= uart_tx_budget_ms) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    motion = config->binding.motion;
    motion_policy = config->binding.input.motion_policy;
    /* 未提供板级固定比例时复用原位置相关卷筒模型，不推断极性、诊断或批准资格。 */
    if (motion.velocity_model == APP_INTERFACE_MOTION_MODEL_FIXED_RATIO &&
        motion.raw_per_speed_num == 0U && motion.raw_per_speed_den == 0U) {
        motion.velocity_model = APP_INTERFACE_MOTION_MODEL_NATIVE_TAPE;
        if (motion.rounding == APP_INTERFACE_MOTION_ROUNDING_UNSPECIFIED) {
            motion.rounding = APP_INTERFACE_MOTION_ROUNDING_NEAREST;
        }
    }
    if (motion.velocity_model == APP_INTERFACE_MOTION_MODEL_NATIVE_TAPE &&
        (motion.min_speed_x100 == 0U || motion.max_speed_x100 == 0U || motion_policy.maximum_speed_x100 == 0U)) {
        /* 复用已加载且提交健康的同代参数，不能拿出厂默认值或测试值补装配。失败不留下半装入实例。 */
        if (SafetyConfigSnapshot_Capture(&parameter_motion) != SAFETY_CONFIG_SNAPSHOT_RESULT_OK) {
            return APP_INTERFACE_OWNER_NOT_READY;
        }
        if (motion.min_speed_x100 == 0U) {
            motion.min_speed_x100 = parameter_motion.motion_command_min_raw;
        }
        if (motion.max_speed_x100 == 0U) {
            motion.max_speed_x100 = parameter_motion.motion_command_max_raw;
        }
        if (motion_policy.maximum_speed_x100 == 0U) {
            motion_policy.maximum_speed_x100 = parameter_motion.motion_command_max_raw;
            if (motion.max_speed_x100 < motion_policy.maximum_speed_x100) {
                motion_policy.maximum_speed_x100 = motion.max_speed_x100;
            }
        }
    }
    if (motion.velocity_model == APP_INTERFACE_MOTION_MODEL_NATIVE_TAPE) {
        /* 原始量范围复用原驱动：0专属停止，1为最小非零寄存器量；不能将24位编码上限当驱动允许上限。 */
        if (motion_policy.minimum_moving_raw_velocity == 0U) {
            motion_policy.minimum_moving_raw_velocity = 1U;
        }
        if (motion_policy.maximum_raw_velocity == 0U) {
            motion_policy.maximum_raw_velocity = (uint32_t)TMC5130_MAX_VELOCITY;
        }
        if (motion_policy.maximum_raw_velocity > (uint32_t)TMC5130_MAX_VELOCITY) {
            return APP_INTERFACE_OWNER_NOT_READY;
        }
    }
    context->config = *config; context->binding = config->binding;
    context->binding.uart_tx_budget_ms = uart_tx_budget_ms;
    context->binding.sensor.maximum_tx_budget_ms = sensor_tx_budget_ms;
    context->binding.motion = motion;
    context->binding.input.motion_policy = motion_policy;
    context->identity_result = SENSOR_SAFE_IDENTITY_NOT_INITIALIZED;
    /* 装配失败后可换配置重试，身份来源必须随本次配置重新选择。 */
    context->native_identity_selected = (uint8_t)(context->binding.identity == NULL);
    if (context->native_identity_selected != 0U) {
        context->binding.identity = &context->native_identity;
    }
    context->derive_encoder_coordinate = (uint8_t)(
        config->binding.input.position_conversion.engineering_origin == 0 &&
        config->binding.input.position_conversion.raw_baseline_count == 0 &&
        config->binding.input.position_conversion.polarity == 0 &&
        config->binding.input.position_conversion.scale_numerator == 0U &&
        config->binding.input.position_conversion.scale_denominator == 0U &&
        config->binding.input.position_conversion.rounding_rule == 0U);
    (void)memcpy(context->endpoints, config->binding.endpoints,
        config->binding.endpoint_count * sizeof(context->endpoints[0]));
    context->binding.endpoints = context->endpoints;
    if (context->binding.output_ops == NULL) { Coordinator_BindNativeResult(context); }
    context->next_result_ticket = 1U;
    context->next_manual_nonce = 1U;
    context->resource_generation = 1U;
    owner.domain = APP_INTERFACE_OWNER_BOARD;
    owner.Clock = App_CaptureInterfaceMonotonicClock;
    owner.maximum_fact_age_ms = config->binding.runtime_limits.maximum_sample_age_ms;
    owner.provider_context = context;
    owner.ops.ReadFacts = Coordinator_ReadFacts;
    owner.ops.ReadRequiredFacts = Coordinator_ReadRequiredFacts;
    owner.ops.ReadContainmentFacts = Coordinator_ReadContainmentFacts;
    owner.ops.BeginOrdinaryRestore = Coordinator_BeginOrdinary;
    owner.ops.WriteJournal = Coordinator_WriteJournal; owner.ops.ReadJournal = Coordinator_ReadJournal;
    owner.ops.ReleaseResources = Coordinator_Release;
    owner.ops.FinalizeBoardRestore = Coordinator_Finalize;
    owner.ops.PromoteHandoverResources = Coordinator_Promote;
    owner.ops.CheckRecoveryRestore = AppInterfaceBoardCoordinator_CheckRecoveryRestore;
    if (AppInterfaceOwner_Init(&context->owner, &owner) != APP_INTERFACE_OWNER_OK) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    output = config->output;
    /* 空稳定时间复用原继电器服务的工程值，不改变显式合同，也不填四路实装资格。 */
    if (output.relay_stable_ms == 0U) { output.relay_stable_ms = RELAY_OUTPUT_FEEDBACK_STABLE_MS; }
    output.Clock = App_CaptureInterfaceMonotonicClock; output.clock_context = NULL;
    output.CheckActivity = Coordinator_CheckCustody; output.CheckContainment = Coordinator_CheckContainment;
    output.activity_context = context;
    if (AppInterfaceBoardOutput_Prepare(&context->output, &output) != APP_INTERFACE_ENGINEERING_PORT_OK) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    persistence.owner = &context->owner; persistence.Clock = App_CaptureInterfaceMonotonicClock;
    persistence.CheckLocalMaintenance = config->CheckLocalMaintenance;
    persistence.maintenance_context = config->maintenance_context;
    persistence.EnterFinalFence = Coordinator_EnterFence;
    persistence.ServiceBeforeChunk = Coordinator_ServiceChunk;
    persistence.final_seal_budget_ms = config->final_seal_budget_ms;
    persistence.CheckBootFinalizeFence = Coordinator_BootFence;
    persistence.PublishOrdinary = Coordinator_Publish; persistence.LeaveFinalFence = Coordinator_LeaveFence;
    persistence.fence_context = context;
    if ((AppInterfaceBoardPersistence_Prepare(&context->persistence, &persistence) != APP_INTERFACE_OWNER_OK) ||
        (AppInterfaceBoardPersistence_MakeJournalContract(&context->persistence, &journal) != APP_INTERFACE_OWNER_OK) ||
        (AppInterfaceBoardJournal_Prepare(&context->journal, &journal) != APP_INTERFACE_OWNER_OK) ||
        (AppInterfaceBoardOwnerGate_Prepare(&context->gate, &context->owner,
            &context->journal, &context->output) != APP_INTERFACE_OWNER_OK)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    if (AppInterfaceBoardOutput_OverlayIo(&context->output, context->binding.output_ops,
            context->binding.output_context, &context->output_ops) != APP_INTERFACE_ENGINEERING_PORT_OK) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    context->binding.output_ops = &context->output_ops;
    context->binding.output_context = &context->output;
    context->binding.uart_authority = Coordinator_UartAuthority;
    context->binding.uart_authority_context = &context->uart_authority_context;
    if (AppInterfaceBinding_AttachOwner(&context->binding, &context->owner) !=
        APP_INTERFACE_ENGINEERING_PORT_OK) { return APP_INTERFACE_OWNER_NOT_READY; }
    if (MULTIPARAM_V4_SetEngineeringWaitService(Coordinator_ServiceV4Wait, context) != 1U) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    context->installed = 1U;
    context->phase = APP_INTERFACE_BOARD_COORDINATOR_INSTALLED;
    return APP_INTERFACE_OWNER_OK;
}

/* 启动装配共用测量和运动配置；普通主程序仅接受真实探头配对。 */
#if !COORDINATOR_MAIN_BOARD
__attribute__((weak))
#endif
const AppInterfaceBoardCoordinatorConfig *AppInterfaceBoardCoordinator_GetConfiguration(void)
{
    static AppInterfaceBoardCoordinatorConfig native_config;
    SafetyConfigSnapshot source = {0};
    const SensorSafeProfileContract *profile = NULL;
#if COORDINATOR_MAIN_BOARD
    static SensorSafeEndpointConfig endpoint;
    SensorSafeProfileContract paired;
    if (s_coordinator.installed != 0U) { return NULL; }
    s_paired_board_config = NULL;
#if defined(DEBUG)
    SafetyConfigSourceSnapshot parameters;
    const Cpu2BoardRevision revision = Cpu2Board_GetRevision();
    if (AppInterfaceContext_IsThread() != 1U ||
        (revision != CPU2_BOARD_LEGACY && revision != CPU2_BOARD_RELAY_EXPANSION) ||
        SafetyConfigSource_CaptureWithMeasurement(&parameters, &source) != SAFETY_CONFIG_SNAPSHOT_RESULT_OK ||
        Coordinator_MeasurementOnly(&parameters.output) != 1U) { return NULL; }
#else
    const SensorSafeProfileKey key = {SENSOR_SAFE_DM4_SENSOR_TYPE, SENSOR_SAFE_DM4_PROFILE_ID,
        SENSOR_SAFE_DM4_PROFILE_VERSION, SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER};
    if (AppInterfaceContext_IsThread() != 1U ||
        SensorSafeProfile_Lookup(&key, 1U, &profile) != SENSOR_SAFE_OK ||
        profile->wire_format_version != SENSOR_SAFE_SSC1_WIRE_VERSION ||
        SafetyConfigSnapshot_Capture(&source) != SAFETY_CONFIG_SNAPSHOT_RESULT_OK) { return NULL; }
#endif
    if (g_deviceParams.sensorType != DM4_SENSOR || SensorService_IsDetectionValid() != 1U ||
        SensorService_GetDm4ProtocolMode() != SENSOR_DM4_PROTOCOL_V4 ||
        MULTIPARAM_V4_GetCommunicationMode() != MULTIPARAM_V4_COMMUNICATION_INTERACTIVE ||
        AppInterfaceDm4Pair_ReadV632Endpoint(&endpoint, &paired) != SENSOR_SAFE_OK) { return NULL; }
#if defined(DEBUG)
    profile = &paired;
#else
    if (profile->profile_config_crc32 != endpoint.profile_config_crc32 ||
        profile->profile_contract_crc32 != paired.profile_contract_crc32) { return NULL; }
#endif
    (void)memset(&native_config, 0, sizeof(native_config));
    native_config.binding.endpoints = &endpoint;
#else
    /* 对齐电脑模拟器的SensorSafe默认配置；普通DM4地址1不是本安全端点地址。 */
    static const SensorSafeEndpointConfig pc_sensor_endpoint = {
        .address = 2U,
        .sensor_type = SENSOR_SAFE_DM4_SENSOR_TYPE,
        .device_id = UINT64_C(0x53494D444D340001),
        .profile_key = {SENSOR_SAFE_DM4_SENSOR_TYPE, SENSOR_SAFE_DM4_PROFILE_ID,
            SENSOR_SAFE_DM4_PROFILE_VERSION, SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER},
        /* 三个0沿用模拟器示例，不能视为已冻结摘要，也不代替原Profile准入检查。 */
        .profile_catalog_crc32 = 0U,
        .profile_config_crc32 = 0U,
        .safety_param_crc32 = 0U
    };
    if (AppInterfaceContext_IsThread() != 1U ||
        SafetyConfigSnapshot_Capture(&source) != SAFETY_CONFIG_SNAPSHOT_RESULT_OK ||
        SensorSafeProfile_Lookup(&pc_sensor_endpoint.profile_key, 0U, &profile) != SENSOR_SAFE_OK) {
        return NULL;
    }
    (void)memset(&native_config, 0, sizeof(native_config));
    native_config.binding.endpoints = &pc_sensor_endpoint;
#endif
    native_config.binding.endpoint_count = 1U;
    native_config.binding.endpoint_index = 0U;
    /* 9600/8N1最长64字节控制帧约67ms；台架发送预算100ms，控制事务限时1秒。 */
    native_config.binding.uart_tx_budget_ms = 100U;
    native_config.binding.sensor.maximum_tx_budget_ms = native_config.binding.uart_tx_budget_ms;
#if COORDINATOR_MAIN_BOARD
    native_config.binding.sensor.control_timeout_ms = SENSOR_SAFE_SSC1_HELLO_TIMEOUT_MS;
#else
    native_config.binding.sensor.control_timeout_ms = 1000U;
#endif
    native_config.binding.runtime_limits.action_timeout_ms = 3000U;
    native_config.binding.runtime_limits.sample_timeout_ms = 3U * profile->timing.report_period_ms;
    native_config.binding.runtime_limits.result_timeout_ms = source.search_timeout_ms;
    native_config.binding.runtime_limits.maximum_sample_age_ms = profile->timing.max_data_age_ms;
    native_config.binding.runtime_limits.maximum_sample_counter_delta = 1U;
#if !COORDINATOR_MAIN_BOARD || defined(DEBUG)
    native_config.binding.sensor.use_candidate_profile = 1U;
    native_config.binding.sensor.candidate_profile = *profile;
    native_config.binding.sensor.candidate_profile.max_sample_counter_delta =
        native_config.binding.runtime_limits.maximum_sample_counter_delta;
    native_config.binding.sensor.candidate_profile.whole_frame_reject_diag_mask = SENSOR_SAFE_DIAG_ALLOWED_MASK;
#endif

    /* 复用MotorMotion_StartJogVelocity的负速上行、正速下行及原卷筒换算，不另建比例。 */
    native_config.binding.motion.velocity_model = APP_INTERFACE_MOTION_MODEL_NATIVE_TAPE;
    native_config.binding.motion.raw_positive_direction = SAFETY_FIXED_FREQUENCY_DIRECTION_DOWN;
    native_config.binding.motion.rounding = APP_INTERFACE_MOTION_ROUNDING_NEAREST;
    native_config.binding.motion.min_speed_x100 = source.motion_command_min_raw;
    native_config.binding.motion.max_speed_x100 = source.motion_command_max_raw;
    native_config.binding.motion.stop_confirm_interval_ms = 20U;
    /* 四个双帧SPI读取各限5ms；100ms含HAL量化和线程调度余量，不是认证响应时间。 */
    native_config.binding.motion.max_observation_span_ms = 100U;
    /* GSTAT非零含复位/驱动/欠压或非法高位；DRV_STATUS沿原驱动拒绝bit24..30。 */
    native_config.binding.motion.gstat_reject_mask = UINT32_MAX;
    native_config.binding.motion.drv_status_reject_mask = UINT32_C(0x7F000000);
    native_config.binding.input.motion_policy.gstat_reject_mask = native_config.binding.motion.gstat_reject_mask;
    native_config.binding.input.motion_policy.drv_status_reject_mask = native_config.binding.motion.drv_status_reject_mask;
    native_config.binding.input.motion_policy.rampstat_reject_mask = TMC5130_RS_STOPL | TMC5130_RS_STOPR |
        TMC5130_RS_EV_STOPL | TMC5130_RS_EV_STOPR | TMC5130_RS_EV_STOP_SG;
    native_config.binding.input.motion_policy.up_raw_velocity_sign = -1;
    native_config.binding.input.motion_policy.maximum_speed_x100 = source.motion_command_max_raw;
    native_config.binding.input.motion_policy.minimum_moving_raw_velocity = 1U;
    native_config.binding.input.motion_policy.maximum_raw_velocity = (uint32_t)TMC5130_MAX_VELOCITY;
    /* 本次委托采用上述既有驱动规则；这两个策略标记不签发活动票或任何输出资格。 */
    native_config.binding.input.motion_policy.diagnostic_masks_approved = 1U;
    native_config.binding.input.motion_policy.direction_and_speed_approved = 1U;
    native_config.binding.input.maximum_frequency_age_ms = profile->timing.max_data_age_ms;
    native_config.binding.input.maximum_position_age_ms = 100U;
    native_config.binding.input.maximum_motion_age_ms = native_config.binding.motion.max_observation_span_ms;
    /* 周期样本可被重复观察，组合偏差不能短于500ms周期而提前拒绝上一帧。 */
    native_config.binding.input.maximum_capture_skew_ms = profile->timing.max_data_age_ms;
    native_config.binding.input.quality_contract.contract_generation = 1U;
    native_config.binding.input.quality_contract.reject_diag_mask = SENSOR_SAFE_DIAG_ALLOWED_MASK;
    /* 当前电脑模拟器正常分值100；台架只接受100，厂家实际阈值仍须另行确定。 */
    native_config.binding.input.quality_contract.minimum_signal_quality = 100U;

    native_config.binding.restore.contract.maximum_motion_age_ms = native_config.binding.input.maximum_motion_age_ms;
    native_config.binding.restore.contract.maximum_motion_span_ms = native_config.binding.motion.max_observation_span_ms;
    native_config.binding.restore.contract.maximum_receipt_age_ms = profile->timing.max_data_age_ms;
    native_config.binding.restore.contract.gstat_reject_mask = native_config.binding.motion.gstat_reject_mask;
    native_config.binding.restore.contract.drv_status_reject_mask = native_config.binding.motion.drv_status_reject_mask;
    native_config.binding.restore.contract.rampstat_reject_mask = native_config.binding.input.motion_policy.rampstat_reject_mask;
    native_config.binding.restore.contract.diagnostic_masks_approved = 1U;
    native_config.output.relay_stable_ms = RELAY_OUTPUT_FEEDBACK_STABLE_MS;
    native_config.output.ao_maintenance_period_ms = APP_INTERFACE_BOARD_AO_COMMUNICATION_PERIOD_MS;
    native_config.output.io_budget_ms = AD5421_SafetyDiagnosticMinimumBudgetMs() + 60U;
    native_config.output.maximum_feedback_age_ms = 2U * native_config.output.ao_maintenance_period_ms;
    /* 修订1只标识本次Debug配置；零修正/零阻尼是本台架的完整允许范围，不能推定其它限值。 */
    native_config.safety_config_generation = 1U;
    native_config.coordinate_generation = 1U;
    native_config.ao_process_limits.contract_generation = 1U;
    native_config.final_seal_budget_ms = 100U;
    native_config.manual_intent_lifetime_ms = 10000U;
    /* 四路反馈、AD5421路径和维护身份没有实测/本地凭据，保持原零值；不自动初始化FRAM。 */
    printf("界位台架配置\t目标mHz=%lu\t范围0.1mm=%lu..%lu\t速度0.01m/min=%lu..%lu\t质量下限=%u\r\n",
        (unsigned long)source.target_frequency_hz_x1000,
        (unsigned long)source.position_min_01mm, (unsigned long)source.position_max_01mm,
        (unsigned long)source.motion_command_min_raw, (unsigned long)source.motion_command_max_raw,
        (unsigned int)native_config.binding.input.quality_contract.minimum_signal_quality);
    printf("界位台架时限\t发送=%lu\t控制=%lu\t动作=%lu\t采样超时=%lu\t最大年龄=%lu\t输出IO=%lu\t收尾=%lu ms\r\n",
        (unsigned long)native_config.binding.uart_tx_budget_ms,
        (unsigned long)native_config.binding.sensor.control_timeout_ms,
        (unsigned long)native_config.binding.runtime_limits.action_timeout_ms,
        (unsigned long)native_config.binding.runtime_limits.sample_timeout_ms,
        (unsigned long)native_config.binding.runtime_limits.maximum_sample_age_ms,
        (unsigned long)native_config.output.io_budget_ms, (unsigned long)native_config.final_seal_budget_ms);
#if COORDINATOR_MAIN_BOARD
    s_paired_board_config = &native_config;
#endif
    return &native_config;
}

/* 在启动配置入口复制已认可值，不补造缺失资格。 */
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_Configure(
    const AppInterfaceBoardCoordinatorConfig *config)
{
    AppInterfaceOwnerResult result = AppInterfaceBoardCoordinator_Install(config);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    result = Coordinator_PrepareIdentity(&s_coordinator, NULL);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    AppInterfaceBinding_Init();
    return (AppInterfaceBinding_GetStage() == APP_INTERFACE_BINDING_READY) ?
        APP_INTERFACE_OWNER_OK : APP_INTERFACE_OWNER_NOT_READY;
}

/* 应用初始化只读取已安装的唯一原生合同，未安装时保持NULL且不补默认资格。 */
const AppInterfaceBindingConfig *AppInterfaceBinding_GetBootConfig(void)
{
    /* 双空白等待维护时不消耗Binding的一次装配机会；原生和外部身份同样必须已就绪。 */
    return (s_coordinator.installed == 1U && s_coordinator.binding.identity != NULL &&
        s_coordinator.binding.identity->initialized == 1U && s_coordinator.identity_failed == 0U) ?
        &s_coordinator.binding : NULL;
}

/* 应用初始化尝试原生接线，缺项按具体原因拒绝。 */
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_Bootstrap(void)
{
    BoardCoordinator *context = &s_coordinator;
    const SensorSafeProfileContract *profile = NULL;
    const SensorSafeProfileKey key = {SENSOR_SAFE_DM4_SENSOR_TYPE, SENSOR_SAFE_DM4_PROFILE_ID,
        SENSOR_SAFE_DM4_PROFILE_VERSION, SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER};
    uint32_t configuration_missing = APP_INTERFACE_BOARD_MISSING_CONFIGURATION;
    const AppInterfaceSensorContract *configured_sensor = context->installed == 1U ?
        &context->binding.sensor : NULL;
    context->missing_mask = 0U;
#if COORDINATOR_MAIN_BOARD
    if (context->ordinary_boot_legacy_audit != 0U) {
        printf("ILSTART refused LEGACY_SPFT_V2: local commissioning required; safety history unchanged\r\n");
        context->missing_mask = APP_INTERFACE_BOARD_MISSING_CONFIGURATION;
        return APP_INTERFACE_OWNER_NOT_READY;
    }
#endif
    if ((context->installed != 1U) && (AppInterfaceContext_IsThread() == 1U)) {
        const AppInterfaceBoardCoordinatorConfig *config = AppInterfaceBoardCoordinator_GetConfiguration();
        if (config != NULL) {
            configured_sensor = &config->binding.sensor;
            configuration_missing = 0U;
            /* 来源存在不代表合同齐全；先报明确缺项，不能为补装配而预留身份或访问芯片。 */
            if (config->binding.endpoints == NULL || config->binding.endpoint_count == 0U ||
                config->binding.endpoint_count > SENSOR_SAFE_ENDPOINT_COUNT ||
                config->binding.endpoint_index >= config->binding.endpoint_count ||
                config->binding.endpoints[config->binding.endpoint_index].device_id == 0U) {
                configuration_missing |= APP_INTERFACE_BOARD_MISSING_ENDPOINT;
            }
            if (config->binding.identity != NULL && config->binding.identity->initialized != 1U) {
                configuration_missing |= APP_INTERFACE_BOARD_MISSING_IDENTITY;
            }
            if (config->binding.motion.raw_positive_direction == SAFETY_FIXED_FREQUENCY_DIRECTION_STOPPED ||
                config->binding.input.motion_policy.diagnostic_masks_approved != 1U ||
                config->binding.input.motion_policy.direction_and_speed_approved != 1U) {
                configuration_missing |= APP_INTERFACE_BOARD_MISSING_ACTUATOR_CONTRACT;
            }
            if (config->binding.input.CheckSignalQuality == NULL &&
                (config->binding.input.quality_contract.contract_generation == 0U ||
                 config->binding.input.quality_contract.minimum_signal_quality == 0U)) {
                configuration_missing |= APP_INTERFACE_BOARD_MISSING_QUALITY_CONTRACT;
            }
            if ((config->binding.output_ops == NULL &&
                 (config->safety_config_generation == 0U || config->coordinate_generation == 0U)) ||
                config->final_seal_budget_ms <= 35U) {
                configuration_missing |= APP_INTERFACE_BOARD_MISSING_CONFIGURATION;
            }
            if (configuration_missing == 0U) {
#if COORDINATOR_MAIN_BOARD
                (void)AppInterfaceBoardCoordinator_Configure(config);
#else
                if ((config->binding.endpoints[config->binding.endpoint_index].device_id ==
                     UINT64_C(0x53494D444D340001)) &&
                    (g_deviceParams.sensorType == DM4_SENSOR) &&
                    (SensorService_IsDetectionValid() == 1U) &&
                    (SensorService_GetDm4ProtocolMode() == SENSOR_DM4_PROTOCOL_V4)) {
                    AppInterfaceBoardCoordinatorConfig board_config = *config;
                    SensorSafeEndpointConfig endpoint;
                    SensorSafeResult paired = SENSOR_SAFE_STATE_ERROR;

                    /* 真实板端只选择 V6.32 配对；失败时不借用电脑模拟端点。 */
                    if (MULTIPARAM_V4_GetCommunicationMode() == MULTIPARAM_V4_COMMUNICATION_INTERACTIVE) {
                        paired = AppInterfaceDm4Pair_ReadV632Endpoint(&endpoint,
                            &board_config.binding.sensor.candidate_profile);
                    }
                    if (paired == SENSOR_SAFE_OK) {
                        board_config.binding.endpoints = &endpoint;
                        board_config.binding.sensor.control_timeout_ms = SENSOR_SAFE_SSC1_HELLO_TIMEOUT_MS;
                        (void)AppInterfaceBoardCoordinator_Configure(&board_config);
                    } else {
                        configuration_missing |= APP_INTERFACE_BOARD_MISSING_ENDPOINT;
                        printf("界位台架 V6.32 配对未就绪 返回=%u\r\n", (unsigned int)paired);
                    }
                } else {
                    (void)AppInterfaceBoardCoordinator_Configure(config);
                }
#endif
            }
        }
    }
#if COORDINATOR_MAIN_BOARD
    else if (AppInterfaceContext_IsThread() == 1U && context->installed == 1U &&
             context->phase == APP_INTERFACE_BOARD_COORDINATOR_INSTALLED &&
             AppInterfaceBinding_GetStage() == APP_INTERFACE_BINDING_UNWIRED &&
             context->native_identity_selected == 1U && context->native_identity.initialized == 0U &&
             context->identity_result == SENSOR_SAFE_IDENTITY_NOT_INITIALIZED && context->identity_failed == 0U) {
        /* 先前只因停稳等条件未满足而尚未读身份，本次明确请求可再试一次。 */
        if (Coordinator_PrepareIdentity(context, NULL) == APP_INTERFACE_OWNER_OK) { AppInterfaceBinding_Init(); }
    }
#endif
    if (context->installed != 1U) {
        /* 外部完整合同仍须原Install/Binding成功；不将可选维护入口误报成必需，也不把参数来源当资格。 */
        context->missing_mask |= configuration_missing != 0U ?
            configuration_missing : APP_INTERFACE_BOARD_MISSING_CONFIGURATION;
    }
    if (AppInterfaceBinding_GetStage() != APP_INTERFACE_BINDING_READY) {
        /* 安装记录不等于端口已接齐；配置或端口准备失败时Bootstrap也必须返回未就绪。 */
        context->missing_mask |= APP_INTERFACE_BOARD_BINDING_NOT_READY;
    }
    if (context->installed == 1U && (context->binding.identity == NULL ||
        context->binding.identity->initialized != 1U || context->identity_failed != 0U)) {
        context->missing_mask |= APP_INTERFACE_BOARD_MISSING_IDENTITY;
    }
    if (SensorService_IsDetectionValid() != 1U) {
        context->missing_mask |= APP_INTERFACE_BOARD_SENSOR_NOT_IDENTIFIED;
    }
    if (Coordinator_LookupProfile(configured_sensor, &key, &profile) != SENSOR_SAFE_OK) {
        context->missing_mask |= APP_INTERFACE_BOARD_PROFILE_NOT_ADMITTED;
    }
    if (AppInterfaceContext_IsThread() == 1U) {
        printf("界位启动检查	缺项：0x%08lX	端口阶段：%u	身份/存储返回：%u/%u	说明：缺项含端点、身份、反馈资格、机械合同、质量合同、配置、档案准入及识别\r\n",
            (unsigned long)context->missing_mask, (unsigned int)AppInterfaceBinding_GetStage(),
            (unsigned int)context->identity_result, (unsigned int)context->identity_storage_status);
    }
    return context->missing_mask ? APP_INTERFACE_OWNER_NOT_READY : APP_INTERFACE_OWNER_OK;
}

/*
 * 函数用途：查询启动封记所需的普通输出与独立保护就绪状态。
 * 调用场景：分配启动身份前及同一次上电关闭已确认的OPEN标记前。
 * 关键约束：只读现有状态，暂未就绪时可重试，不启动任何输出。
 */
static uint8_t Coordinator_BootOutputsReady(void)
{
    return (uint8_t)((AoOutput_CheckMeasurementStart() == NO_ERROR) &&
        (RelayOutput_CheckMeasurementStart() == NO_ERROR) &&
        (Coordinator_IndependentInhibit() == 0U));
}

/* 核验两份标记、恢复日志的已选副本，以及尚未结清的实际资源与运动状态。 */
static uint8_t Coordinator_HasPreviousDebt(const BoardCoordinator *context,
    const AppInterfaceBoardBootMarker *marker, const AppInterfaceBoardJournalView *previous)
{
    return (uint8_t)((marker->open != 0U) || (previous->phase != APP_INTERFACE_BOARD_JOURNAL_CLOSED) ||
        (context->persistence.recovery_required != 0U) ||
        (context->snapshot.fault_latched != 0U) || (context->snapshot.first_fault != 0U) ||
        (context->snapshot.reset_required != 0U) || (context->snapshot.persisted_obligations != 0U) ||
        (context->snapshot.cleanup_mask != 0U) || (context->snapshot.live_acquired_mask != 0U) ||
        ((previous->boot_incarnation_id != marker->boot_incarnation_id) &&
         ((previous->durable_sequence != marker->previous_journal_sequence) ||
          (context->persistence.previous_journal_crc32c != marker->previous_journal_crc32c))));
}

#if COORDINATOR_MAIN_BOARD
/* 普通上电复用交接的原始双槽解码，仅在尚未装配时借用同一组RAM缓冲。 */
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_CheckOrdinaryBoot(void)
{
    BoardCoordinator *context = &s_coordinator;
    AppInterfaceBoardPersistence *p = &context->persistence;
    AppInterfaceBoardPersistenceConfig config = {0};
    AppInterfaceBoardBootMarker marker;
    AppInterfaceBoardJournalView journal;
    size_t length;
    AppInterfaceOwnerResult marker_result, journal_result, result;
    if (AppInterfaceContext_IsThread() != 1U || context->installed != 0U || p->initialized != 0U) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    config.owner = &context->owner;
    config.Clock = App_CaptureInterfaceMonotonicClock;
    result = AppInterfaceBoardPersistence_Prepare(p, &config);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    marker_result = AppInterfaceBoardPersistence_ReadPreviousMarker(p, &marker);
    journal_result = AppInterfaceBoardPersistence_ReadPreviousJournal(p, NULL, 0U, &length,
        &journal, &context->snapshot);
    if (marker_result == APP_INTERFACE_OWNER_NOT_READY && p->marker_previous_read == 1U &&
        journal_result == APP_INTERFACE_OWNER_NOT_READY && p->previous_journal_read == 1U &&
        p->previous_journal_valid == 0U && p->recovery_required == 0U) {
        /* 旧审计只放行普通业务，后续安全启动仍须完成本地投运。 */
        result = AppInterfaceBoardPersistence_CheckOrdinaryCounter(&context->ordinary_boot_legacy_audit);
    } else if (marker_result == APP_INTERFACE_OWNER_OK && journal_result == APP_INTERFACE_OWNER_OK &&
               Coordinator_HasPreviousDebt(context, &marker, &journal) == 0U) {
        result = APP_INTERFACE_OWNER_OK;
    } else {
        result = APP_INTERFACE_OWNER_NOT_READY;
    }
    if (result != APP_INTERFACE_OWNER_OK) {
        /* 保留启动判定原样，并区分槽内容、双份不一致及尚未结清的软硬件义务。 */
        printf("ILBOOT reject marker=%u journal=%u recovery=%u open=%u phase=%u debt=0x%lX fault=%u reset=%u\r\n",
            (unsigned int)marker_result, (unsigned int)journal_result, (unsigned int)p->recovery_required,
            (unsigned int)marker.open, (unsigned int)journal.phase,
            (unsigned long)(context->snapshot.persisted_obligations | context->snapshot.cleanup_mask |
                context->snapshot.live_acquired_mask),
            (unsigned int)(context->snapshot.fault_latched != 0U || context->snapshot.first_fault != 0U),
            (unsigned int)context->snapshot.reset_required);
        AppInterfaceBoardPersistence_ReportBootSlots(p);
    }
    (void)memset(p, 0, sizeof(*p));
    (void)memset(&context->snapshot, 0, sizeof(context->snapshot));
    return result;
}
#endif

/*
 * 函数用途：验证上一轮持久记录，核就绪后分配本次身份并写入OPEN。
 * 调用场景：应用线程首次准备安全交接，尚无本次已确认的OPEN标记。
 * 关键约束：保留旧OPEN及故障门禁，暂未就绪时不改持久记录。
 */
static AppInterfaceOwnerResult Coordinator_OpenBoot(BoardCoordinator *context)
{
    AppInterfaceBoardBootMarker marker = {0};
    AppInterfaceBoardJournalView previous = {0};
    size_t length = 0U;
    AppInterfaceOwnerResult result;
    result = AppInterfaceBoardPersistence_ReadPreviousMarker(&context->persistence, &marker);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    result = AppInterfaceBoardPersistence_ReadPreviousJournal(&context->persistence,
        context->gate.entry_image, sizeof(context->gate.entry_image), &length,
        &previous, &context->snapshot);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    if (Coordinator_HasPreviousDebt(context, &marker, &previous) != 0U ||
        (__HAL_RCC_GET_FLAG(RCC_FLAG_IWDGRST) != RESET) ||
        (__HAL_RCC_GET_FLAG(RCC_FLAG_WWDGRST) != RESET)) {
        context->owner.cleanup_required = 1U;
        return Coordinator_Fail(context, COORDINATOR_FAULT);
    }
    if (Coordinator_BootOutputsReady() == 0U) { return APP_INTERFACE_OWNER_NOT_READY; }
    result = AppInterfaceBoardPersistence_StartBoot(&context->persistence);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    return AppInterfaceBoardPersistence_OpenBootMarker(&context->persistence,
        context->persistence.previous_journal_sequence, context->persistence.previous_journal_crc32c);
}

/*
 * 函数用途：仅关闭本次上电已确认的启动标记，完成启动准备。
 * 调用场景：申请安全交接；输出短暂未就绪后的重试沿用本次已确认身份。
 * 关键约束：持久层仍核对实际标记和写入确定性，历史OPEN不能走本次续办。
 */
static AppInterfaceOwnerResult Coordinator_Boot(BoardCoordinator *context)
{
    AppInterfaceOwnerResult result;
    if (context->boot_ready == 1U) { return APP_INTERFACE_OWNER_OK; }
    if (context->boot_open_confirmed == 0U) {
        result = Coordinator_OpenBoot(context);
        if (result != APP_INTERFACE_OWNER_OK) { return result; }
        context->boot_open_confirmed = 1U;
    }
    /* OPEN写入期间状态可能已经变化，结清前重新核对。 */
    if (Coordinator_BootOutputsReady() == 0U) { return APP_INTERFACE_OWNER_NOT_READY; }
    context->boot_fence_prepared = 1U;
    result = AppInterfaceBoardPersistence_CloseBootMarker(&context->persistence);
    context->boot_fence_prepared = 0U;
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    /* 启动CLOSED之后只发布RAM，不再执行可能失败的操作或让出调度。 */
    context->boot_ready = 1U;
    context->boot_open_confirmed = 0U;
    return APP_INTERFACE_OWNER_OK;
}

/* 接受交接预约前核真实配置，普通拒绝不扰动现有任务。 */
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_BeginHandover(uint64_t deadline_ms)
{
    BoardCoordinator *context = &s_coordinator;
    AppInterfaceOwnerResult result;
    AppInterfaceOwnerHandoverIntentReceipt intent = {0};
    uint64_t now_ms = 0U;
    const SensorSafeProfileContract *profile = NULL;
    const SensorSafeProfileKey key = {SENSOR_SAFE_DM4_SENSOR_TYPE, SENSOR_SAFE_DM4_PROFILE_ID,
        SENSOR_SAFE_DM4_PROFILE_VERSION, SENSOR_SAFE_DM4_FUNCTION_LEVEL_WATER};
    if ((AppInterfaceContext_IsThread() != 1U) || (context->installed != 1U) ||
        (context->phase != APP_INTERFACE_BOARD_COORDINATOR_INSTALLED) ||
        /* 安装可等待空白身份维护，但交接仍必须等可靠身份和实际端口全部就绪。 */
        (context->binding.identity == NULL) || (context->binding.identity->initialized != 1U) ||
        (context->identity_failed != 0U) || (AppInterfaceBinding_GetStage() != APP_INTERFACE_BINDING_READY) ||
        (AppInterfaceBoardCoordinator_LookupProfile(&key, &profile) != SENSOR_SAFE_OK)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    /* 真实异步锁存仍有效时只拒绝，不先写交接意图或干扰普通活动；恢复由原故障来源负责。 */
    if (FaultManager_GetLatchedAsyncError() != NO_ERROR) {
        printf("界位交接拒绝	原因：异步故障仍锁存	错误码：0x%08lX\r\n",
            (unsigned long)FaultManager_GetLatchedAsyncError());
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    result = Coordinator_FreezeMeasurement(context);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    result = Coordinator_Boot(context);
    /* 启动准备尚忙时没有本次持久意图；PENDING只能用于已经接受后的交接，不能提前ACK。 */
    if (result != APP_INTERFACE_OWNER_OK) {
        return result == APP_INTERFACE_OWNER_PENDING ? APP_INTERFACE_OWNER_NOT_READY : result;
    }
    result = Coordinator_CaptureOrdinary(context, &context->measurement_config);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    /* 普通快照可能含有界I/O，期间新锁存故障不能越过本次受理边界。 */
    if (FaultManager_GetLatchedAsyncError() != NO_ERROR) { return APP_INTERFACE_OWNER_NOT_READY; }
    if (Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK) { return APP_INTERFACE_OWNER_FAILED; }
    result = AppInterfaceOwner_ReserveHandover(&context->owner, context->snapshot.config_generation,
        now_ms, deadline_ms, &context->handover);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    context->committed_result.valid = 0U; context->result_prepared = 0U;
    (void)memset(context->previous_active_mask, 0, sizeof(context->previous_active_mask));
    context->handover_cancel_requested = 0U;
    context->promoted = 0U; context->published = 0U; context->stop_submitted = 0U;
    context->restore_submitted = 0U; context->ordinary_protocol_restored = 0U;
    context->snapshot.handover_reservation_id = context->handover.reservation_id;
    context->snapshot.handover_generation = context->handover.generation;
    context->snapshot.complete_snapshot_id = context->handover.reservation_id;
    context->snapshot.preaccept_receipt.schema = 1U;
    context->snapshot.preaccept_receipt.length = 16U;
    {
        uint32_t i;
        for (i = 0U; i < 8U; ++i) { context->snapshot.preaccept_receipt.bytes[i] =
            (uint8_t)(context->handover.reservation_id >> (8U * i)); }
        for (i = 0U; i < 4U; ++i) {
            context->snapshot.preaccept_receipt.bytes[8U + i] = (uint8_t)(context->handover.generation >> (8U * i));
            context->snapshot.preaccept_receipt.bytes[12U + i] = (uint8_t)(context->handover.config_generation >> (8U * i));
        }
    }
    /* 关门、电机或UART交接前先记录每项持久债务；仅已采集R65快照算已持有，未来取得项不能提前记为实有。 */
    Coordinator_ResourceAcquiring(context, COORD_RESOURCE(COMMAND_DOMAIN_GATE));
    Coordinator_ResourceAcquiring(context, COORD_RESOURCE(UART6_HANDOFF_BARRIER));
    Coordinator_ResourceAcquiring(context, COORD_RESOURCE(MOTION_LEASE));
    Coordinator_ResourceAcquiring(context, COORD_RESOURCE(UART6_HANDOFF_NEUTRAL));
    Coordinator_ResourceAcquiring(context, COORD_RESOURCE(ORDINARY_RESTORE_JOURNAL));
    Coordinator_ResourceAcquiring(context, COORD_RESOURCE(R65_SNAPSHOT_FREEZE));
    (void)Coordinator_ResourceHeld(context, COORD_RESOURCE(R65_SNAPSHOT_FREEZE));
    context->sensor_resources_registered = 0U; context->sensor_restore_registered = 0U;
    context->sensor_neutral_confirmed = 0U; context->resources_closed_prepared = 0U;
    context->sensor_action_id = 0U; context->restore_action_id = 0U;
    context->deadline_ms = deadline_ms;
    result = AppInterfaceBoardPersistence_WriteEntryIntent(&context->persistence, &context->journal,
        &context->handover, &context->snapshot, &intent);
    if (result != APP_INTERFACE_OWNER_OK) { return Coordinator_Fail(context, COORDINATOR_FAULT); }
    context->phase = APP_INTERFACE_BOARD_COORDINATOR_INTENT;
    context->snapshot.entry_intent_id = intent.durable_intent_id;
    /* 同一受理调用内关闭新普通准入；已有活动只排空，绝不等待自身或提前取得安全动作票。 */
    result = AppInterfaceBoardOwnerGate_Close(&context->gate);
    if (result != APP_INTERFACE_OWNER_OK && result != APP_INTERFACE_OWNER_PENDING) {
        return Coordinator_Fail(context, COORDINATOR_FAULT);
    }
    if (context->gate.closed != 1U) { return Coordinator_Fail(context, COORDINATOR_FAULT); }
    context->phase = APP_INTERFACE_BOARD_COORDINATOR_DRAINING;
    return APP_INTERFACE_OWNER_PENDING;
}

/* 纯RAM核对同次持久意图与实际关门凭据；它只证明请求已接受，不能授予运行或硬件动作。 */
uint8_t AppInterfaceBoardCoordinator_HasAcceptedHandover(void)
{
    const BoardCoordinator *context = &s_coordinator;
    return (uint8_t)(context->installed == 1U && context->first_error == 0U &&
        context->phase >= APP_INTERFACE_BOARD_COORDINATOR_DRAINING &&
        context->phase <= APP_INTERFACE_BOARD_COORDINATOR_GRANT_READY &&
        context->handover.reservation_id != 0U && context->snapshot.entry_intent_id != 0U &&
        context->gate.closed == 1U && context->gate.fault_locked == 0U &&
        context->gate.handover.owner == context->handover.owner &&
        context->gate.handover.reservation_id == context->handover.reservation_id &&
        context->gate.handover.generation == context->handover.generation &&
        context->owner.handover_phase >= APP_INTERFACE_OWNER_HANDOVER_INTENT_COMMITTED &&
        context->owner.handover_phase <= APP_INTERFACE_OWNER_HANDOVER_GRANTED);
}

/* 串行推进关门、排空和实际交接，PENDING保留债务。 */
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_PollHandover(void)
{
    BoardCoordinator *context = &s_coordinator;
    AppInterfaceOwnerResult result;
    uint64_t now_ms = 0U;
    uint32_t async_error;
    if ((AppInterfaceContext_IsThread() != 1U) || (context->installed != 1U)) { return APP_INTERFACE_OWNER_NOT_READY; }
    if (context->phase == APP_INTERFACE_BOARD_COORDINATOR_FAULT) { return APP_INTERFACE_OWNER_FAILED; }
    async_error = FaultManager_GetLatchedAsyncError();
    /* 预约之后新发生的故障沿原同票收容和单次停止处理，不能仍把已准备授票当作可开始。 */
    if (async_error != NO_ERROR) { return Coordinator_Fail(context, async_error); }
    if (context->phase == APP_INTERFACE_BOARD_COORDINATOR_GRANT_READY &&
        context->handover_cancel_requested == 0U) { return APP_INTERFACE_OWNER_OK; }
    /* 已授票取消必须先交回真实持有身份；过期/维护失败不能在Engine接票前只锁状态而遗失收容调用。 */
    if (context->phase == APP_INTERFACE_BOARD_COORDINATOR_GRANT_READY && context->handover_cancel_requested == 1U) {
        return AppInterfaceEngineering_BeginHandoverCancel(context->handover.reserved_at_ms, context->handover.deadline_ms) ==
            APP_INTERFACE_ENGINEERING_PORT_OK ? APP_INTERFACE_OWNER_OK : Coordinator_Fail(context, COORDINATOR_FAULT);
    }
    if ((Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK) || (now_ms >= context->deadline_ms)) {
        return Coordinator_Fail(context, COORDINATOR_FAULT);
    }
    if ((context->output_held == 1U) &&
        (Coordinator_ServiceChunk(context) != APP_INTERFACE_OWNER_OK)) {
        return Coordinator_Fail(context, COORDINATOR_FAULT);
    }
    if (context->phase == APP_INTERFACE_BOARD_COORDINATOR_INTENT) {
        result = AppInterfaceBoardOwnerGate_Close(&context->gate);
        if ((result != APP_INTERFACE_OWNER_OK) && (result != APP_INTERFACE_OWNER_PENDING)) {
            return Coordinator_Fail(context, COORDINATOR_FAULT);
        }
        context->phase = APP_INTERFACE_BOARD_COORDINATOR_DRAINING;
        return APP_INTERFACE_OWNER_PENDING;
    }
    if (context->phase == APP_INTERFACE_BOARD_COORDINATOR_DRAINING) {
        result = AppInterfaceBoardOwnerGate_CheckClosed(&context->gate);
        if (result == APP_INTERFACE_OWNER_PENDING) { return result; }
        if (result != APP_INTERFACE_OWNER_OK) { return Coordinator_Fail(context, COORDINATOR_FAULT); }
        /* 普通写入者已全部退出；改变远端模式或取得运动权前，完整采集值必须仍一致。 */
        {
            /* 门已排空；保留volatile语义复制参数源后比较，不强制丢弃限定符。 */
            DeviceParameters current_parameters = g_deviceParams;
            /* command是非持久运行邮箱，已由同次关门作废；其它参数必须仍逐字节等于原冻结源。 */
            if (current_parameters.command != CMD_NONE) { return Coordinator_Fail(context, COORDINATOR_FAULT); }
            current_parameters.command = context->parameters.command;
            if (memcmp(&context->parameters, &current_parameters, sizeof(current_parameters)) != 0) {
                return Coordinator_Fail(context, COORDINATOR_FAULT);
            }
        }
        if (context->parameters.ao_output.work_mode == (uint32_t)AO_WORK_MODE_DISABLED) {
            /* 排空会撤销旧刷新请求，禁用分支也必须确认已无驱动保护待办。 */
            const uint32_t error = Coordinator_CheckDisabledAo();
            if (error != (uint32_t)NO_ERROR) { return Coordinator_Fail(context, error); }
        } else if (context->ao_standby_generation != 0U) {
            AoOutputRuntime ao;
            DeviceParameterSaveSnapshot saved;
            AoOutput_GetRuntimeSnapshot(&ao);
            DeviceParams_GetSaveSnapshot(&saved);
            /* 排空后再核物理下发记录和冻结配置，涵盖快速改回相同参数。 */
            if (Coordinator_AoStandbyGeneration(&ao) != context->ao_standby_generation ||
                !saved.verified || saved.pending ||
                saved.requested_generation != saved.completed_generation ||
                saved.completed_generation != context->measurement_config.source_param_generation) {
                return Coordinator_Fail(context, COORDINATOR_FAULT);
            }
        }
        if (context->output_held == 0U) {
            if (AppInterfaceBoardOutput_ClaimHandover(&context->output, &context->owner,
                    &context->handover) != APP_INTERFACE_ENGINEERING_PORT_OK) {
                return Coordinator_Fail(context, COORDINATOR_FAULT);
            }
            context->output_held = 1U;
        }
        if (Coordinator_ServiceChunk(context) != APP_INTERFACE_OWNER_OK) {
            return Coordinator_Fail(context, COORDINATOR_FAULT);
        }
        if (MULTIPARAM_V4_GetCommunicationMode() == MULTIPARAM_V4_COMMUNICATION_ACTIVE) {
            const uint32_t stopped = MULTIPARAM_V4_EnterInteractiveForHandover(
                Coordinator_CheckV4HandoverStop, context);
            /* 保留真实协议或交接核验原码；只停流，不借同一次关门触发STATE_SWITCH，也不授新业务。 */
            if (stopped != NO_ERROR) { return Coordinator_Fail(context, stopped); }
        }
        if ((MULTIPARAM_V4_IsActiveReceiverRunning() != 0U) ||
            (SensorUart6Owner_Get() != SENSOR_UART6_OWNER_NONE) ||
            (huart6.gState != HAL_UART_STATE_READY) || (huart6.RxState != HAL_UART_STATE_READY)) {
            return APP_INTERFACE_OWNER_PENDING;
        }
        if (SensorUart6Owner_Acquire(SENSOR_UART6_OWNER_ENGINEERING_HANDOVER) != 1U) {
            return Coordinator_Fail(context, COORDINATOR_FAULT);
        }
        context->uart_held = 1U;
        context->last_motion_error = MotorCtrl_RequestStopNoWait();
        /* 有界停止调用失败直接保留真实驱动错误，不用通用协调器码覆盖；提交成功仍不等于停稳。 */
        if (context->last_motion_error != NO_ERROR) { return Coordinator_Fail(context, context->last_motion_error); }
        context->stop_submitted = 1U;
        context->phase = APP_INTERFACE_BOARD_COORDINATOR_STOPPING;
        return APP_INTERFACE_OWNER_PENDING;
    }
    if (context->phase == APP_INTERFACE_BOARD_COORDINATOR_STOPPING) {
        result = Coordinator_ReadStopped(context);
        if (result == APP_INTERFACE_OWNER_PENDING) { return result; }
        if (result != APP_INTERFACE_OWNER_OK) {
            return Coordinator_Fail(context, context->last_motion_error != NO_ERROR ?
                context->last_motion_error : COORDINATOR_FAULT);
        }
        context->motion_held = 1U;
        if (Coordinator_ServiceChunk(context) != APP_INTERFACE_OWNER_OK) {
            return Coordinator_Fail(context, COORDINATOR_FAULT);
        }
        context->phase = APP_INTERFACE_BOARD_COORDINATOR_RESOURCES;
    }
    if (context->phase == APP_INTERFACE_BOARD_COORDINATOR_RESOURCES) {
        result = AppInterfaceOwner_Acquire(&context->owner, now_ms, &context->ticket);
        if (result != APP_INTERFACE_OWNER_OK) { return Coordinator_Fail(context, COORDINATOR_FAULT); }
        context->phase = APP_INTERFACE_BOARD_COORDINATOR_GRANT_READY;
        /* 取消在下一轮以同一已授票资源进入清理，不在这里提交任何START。 */
        return context->handover_cancel_requested == 1U ? APP_INTERFACE_OWNER_PENDING : APP_INTERFACE_OWNER_OK;
    }
    return APP_INTERFACE_OWNER_NOT_READY;
}

/* Engine一次性取已证明授票，不再次取得资源。 */
AppInterfaceEngineeringPortResult AppInterfaceBoardCoordinator_TakeReadyGrant(
    const SafetyRuntimeConfig *config, AppInterfaceEngineeringActivity *activity)
{
    BoardCoordinator *context = &s_coordinator;
    uint64_t now_ms = 0U;
    SafetyConfigSnapshot snapshot = {0};
    SafetyRuntimeConfig expected = {0};
    if (activity != NULL) { (void)memset(activity, 0, sizeof(*activity)); }
    if ((config == NULL) || (activity == NULL) ||
        (context->phase != APP_INTERFACE_BOARD_COORDINATOR_GRANT_READY) ||
        (SafetyConfigSnapshot_Capture(&snapshot) != SAFETY_CONFIG_SNAPSHOT_RESULT_OK) ||
        (snapshot.source_param_generation != context->handover.config_generation) ||
        (snapshot.position_max_01mm > INT32_MAX) ||
        !SafetyConfigSnapshot_ProjectFixedFrequency(&snapshot, &expected.fixed_frequency) ||
        (Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK) ||
        (now_ms >= context->deadline_ms) ||
        (AppInterfaceOwner_Check(&context->owner, &context->ticket, now_ms) != APP_INTERFACE_OWNER_OK)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    expected.action_timeout_ms = context->binding.runtime_limits.action_timeout_ms;
    expected.sample_timeout_ms = context->binding.runtime_limits.sample_timeout_ms;
    expected.result_timeout_ms = context->binding.runtime_limits.result_timeout_ms;
    expected.maximum_sample_age_ms = context->binding.runtime_limits.maximum_sample_age_ms;
    expected.maximum_sample_counter_delta = context->binding.runtime_limits.maximum_sample_counter_delta;
    expected.minimum_position_01mm = (int32_t)snapshot.position_min_01mm;
    expected.maximum_position_01mm = (int32_t)snapshot.position_max_01mm;
    if (memcmp(&expected, config, sizeof(expected)) != 0) { return APP_INTERFACE_ENGINEERING_PORT_NOT_READY; }
    *activity = Coordinator_Activity(&context->ticket);
    context->phase = APP_INTERFACE_BOARD_COORDINATOR_RUNNING;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 恢复前保留原资源持有权，不以当前测量准入代替。 */
AppInterfaceEngineeringPortResult AppInterfaceBoardCoordinator_PrepareRestoreCustody(
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action,
    uint64_t issued_at_ms, uint64_t deadline_ms)
{
    BoardCoordinator *context = &s_coordinator;
    uint64_t issued = 0U, deadline = 0U, now_ms = 0U;
    if (activity != NULL && action != NULL &&
        AppInterfaceOwner_RecoveryRestoreAuthorized(&context->owner) &&
        context->recovery_phase == APP_INTERFACE_RECOVERY_RESTORING &&
        action->type == SAFETY_RUNTIME_ACTION_RESTORE_READY && action->action_id == context->recovery_action_id &&
        AppInterfaceEngineering_ReadActionWindow(activity, action, &issued, &deadline) == APP_INTERFACE_ENGINEERING_PORT_OK &&
        issued == issued_at_ms && deadline == deadline_ms &&
        issued == context->owner.receipt.issued_at_ms && deadline == context->owner.receipt.deadline_ms) {
        return APP_INTERFACE_ENGINEERING_PORT_OK;
    }
    if ((activity == NULL) || (action == NULL) ||
        (action->type != SAFETY_RUNTIME_ACTION_RESTORE_READY) ||
        (activity->owner != &context->owner) || (activity->ticket != context->ticket.ticket) ||
        (activity->generation != context->ticket.generation) ||
        (context->phase != APP_INTERFACE_BOARD_COORDINATOR_RUNNING) ||
        (AppInterfaceEngineering_ReadActionWindow(activity, action, &issued, &deadline) !=
            APP_INTERFACE_ENGINEERING_PORT_OK) || (issued != issued_at_ms) ||
        (deadline != deadline_ms) || (Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    return (AppInterfaceOwner_PrepareBoardRestore(&context->owner, &context->ticket,
        action->action_id, issued, deadline, now_ms) == APP_INTERFACE_OWNER_OK) ?
        APP_INTERFACE_ENGINEERING_PORT_OK : APP_INTERFACE_ENGINEERING_PORT_FAILED;
}

/* 传感器副作用前登记真实债务，STOP/TRIP仍用保留权。 */
AppInterfaceEngineeringPortResult AppInterfaceBoardCoordinator_BeforeSensorAction(
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action)
{
    BoardCoordinator *context = &s_coordinator;
    AppInterfaceEngineeringPortResult observed, committed;
    uint64_t issued = 0U, deadline = 0U, now_ms = 0U;
    uint8_t containment, trip_retry, recovery_restore, new_cleanup_registration;
    uint32_t index;
    if ((AppInterfaceContext_IsThread() != 1U) || (context->installed != 1U) ||
        (activity == NULL) || (action == NULL) ||
        (activity->owner != &context->owner) || (activity->ticket != context->ticket.ticket) ||
        (activity->generation != context->ticket.generation) || (context->promoted != 1U) ||
        (context->published != 0U) ||
        ((action->type != SAFETY_RUNTIME_ACTION_SENSOR_START) &&
         (action->type != SAFETY_RUNTIME_ACTION_SENSOR_STOP) &&
         (action->type != SAFETY_RUNTIME_ACTION_TRIP) &&
         (action->type != SAFETY_RUNTIME_ACTION_RESTORE_READY)) ||
        (AppInterfaceEngineering_ReadActionWindow(activity, action, &issued, &deadline) !=
            APP_INTERFACE_ENGINEERING_PORT_OK) ||
        (Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK) ||
        (now_ms < issued) || (now_ms >= deadline)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    containment = (uint8_t)((action->type == SAFETY_RUNTIME_ACTION_SENSOR_STOP) ||
        (action->type == SAFETY_RUNTIME_ACTION_TRIP));
    new_cleanup_registration = (uint8_t)(action->type == SAFETY_RUNTIME_ACTION_SENSOR_STOP &&
        context->sensor_resources_registered != 1U);
    recovery_restore = (uint8_t)(action->type == SAFETY_RUNTIME_ACTION_RESTORE_READY &&
        AppInterfaceOwner_RecoveryRestoreAuthorized(&context->owner) && action->action_id == context->recovery_action_id);
    trip_retry = (uint8_t)(action->type == SAFETY_RUNTIME_ACTION_TRIP &&
        context->sensor_action_type == SAFETY_RUNTIME_ACTION_TRIP && context->sensor_action_id == UINT32_MAX &&
        issued > context->sensor_action_issued_ms && deadline > context->sensor_action_deadline_ms);
    if ((context->sensor_action_id == action->action_id) && !trip_retry &&
        ((context->sensor_action_type != action->type) ||
         (context->sensor_action_issued_ms != issued) ||
         (context->sensor_action_deadline_ms != deadline))) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    if (((context->sensor_action_id > action->action_id) && !recovery_restore) ||
        (context->fence_active != 0U) || (context->resources_closed_prepared != 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    observed = Coordinator_ObserveResources(context);
    if ((observed != APP_INTERFACE_ENGINEERING_PORT_OK) &&
        (containment == 0U || new_cleanup_registration != 0U)) {
        return observed;
    }
    if (context->sensor_action_id == action->action_id && !trip_retry) {
        /* 未登记成功的新清理接收器不能因重复Begin就获得激活权限。 */
        if (containment != 0U) {
            return new_cleanup_registration != 0U ? APP_INTERFACE_ENGINEERING_PORT_NOT_READY :
                APP_INTERFACE_ENGINEERING_PORT_OK;
        }
        if ((context->first_error != 0U) || (Coordinator_IndependentInhibit() != 0U) ||
            ((action->type == SAFETY_RUNTIME_ACTION_SENSOR_START) &&
             (context->sensor_resources_registered != 1U)) ||
            ((action->type == SAFETY_RUNTIME_ACTION_RESTORE_READY) &&
             (context->sensor_restore_registered != 1U))) {
            return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
        }
        return APP_INTERFACE_ENGINEERING_PORT_OK;
    }
    context->sensor_action_id = action->action_id; context->sensor_action_type = action->type;
    context->sensor_action_issued_ms = issued; context->sensor_action_deadline_ms = deadline;
    if (action->type == SAFETY_RUNTIME_ACTION_SENSOR_START || new_cleanup_registration != 0U) {
        if ((context->first_error != 0U) || (Coordinator_IndependentInhibit() != 0U)) {
            return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
        }
        Coordinator_ResourceAcquiring(context, COORD_RESOURCE(UART6_RX_DMA));
        Coordinator_ResourceAcquiring(context, COORD_RESOURCE(UART6_INFLIGHT));
        Coordinator_ResourceAcquiring(context, COORD_RESOURCE(SENSOR_SAFE_SESSION));
        /* 实际互斥的中立角色仍持有时，先为未来SAFE角色登记恢复债务再转换。 */
        context->snapshot.persisted_obligations |= COORD_BIT(UART6_SAFE_OWNER);
    } else {
        for (index = 0U; index < APP_INTERFACE_BOARD_RESOURCE_COUNT; ++index) {
            if (((COORD_SENSOR_DEBTS | COORD_BIT(UART6_SAFE_OWNER)) &
                (UINT32_C(1) << index)) != 0U &&
                context->snapshot.resource_phase[index] == COORD_PHASE(HELD)) {
                context->snapshot.resource_phase[index] = COORD_PHASE(RELEASING);
            }
        }
        if (action->type == SAFETY_RUNTIME_ACTION_RESTORE_READY) {
            /* 未来能力是持久债务，不是同时持有第二UART角色；实际本地释放后才能证明HELD。 */
            context->snapshot.persisted_obligations |= COORD_BIT(UART6_RESTORE_CAPABILITY);
            context->restore_action_id = action->action_id;
            context->restore_issued_ms = issued; context->restore_deadline_ms = deadline;
        }
    }
    committed = Coordinator_CommitResourceDebts(context);
    if ((committed == APP_INTERFACE_ENGINEERING_PORT_OK) &&
        ((Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK) ||
         (now_ms < issued) || (now_ms >= deadline))) {
        Coordinator_ResourcesUnknown(context, context->snapshot.cleanup_mask |
            context->snapshot.persisted_obligations);
        (void)Coordinator_Fail(context, COORDINATOR_FAULT);
        committed = APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    if (committed == APP_INTERFACE_ENGINEERING_PORT_OK) {
        if (action->type == SAFETY_RUNTIME_ACTION_SENSOR_START || new_cleanup_registration != 0U) {
            context->sensor_resources_registered = 1U;
        }
        if (action->type == SAFETY_RUNTIME_ACTION_RESTORE_READY) { context->sensor_restore_registered = 1U; }
    }
    /* 原登记债务允许继续收容；首次启用清理接收/会话须真实提交成功，不能借收容绕过登记。 */
    return (containment != 0U && new_cleanup_registration == 0U) ?
        APP_INTERFACE_ENGINEERING_PORT_OK : committed;
}

/* 应用线程观察传感器资源，只更新当前真实事实。 */
AppInterfaceEngineeringPortResult AppInterfaceBoardCoordinator_ObserveSensorResources(void)
{
    BoardCoordinator *context = &s_coordinator;
    if (AppInterfaceContext_IsThread() != 1U) { return APP_INTERFACE_ENGINEERING_PORT_NOT_READY; }
    if ((context->installed != 1U) || (context->promoted != 1U) || (context->published == 1U)) {
        return APP_INTERFACE_ENGINEERING_PORT_OK;
    }
    if ((context->fence_active != 0U) || (context->resources_closed_prepared != 0U)) {
        return APP_INTERFACE_ENGINEERING_PORT_PENDING;
    }
    /* 周期/帧观察只更新RAM；所需持久检查点归动作入口，不逐帧重写4096字节。 */
    return Coordinator_ObserveResources(context);
}

/* 取消交接但保留已产生债务，不直接重开普通域。 */
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_CancelHandover(void)
{
    BoardCoordinator *context = &s_coordinator;
    uint64_t now_ms = 0U;
    if (AppInterfaceContext_IsThread() != 1U || context->installed != 1U) { return APP_INTERFACE_OWNER_NOT_READY; }
    if (Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK) { return Coordinator_Fail(context, COORDINATOR_FAULT); }
    if ((context->phase == APP_INTERFACE_BOARD_COORDINATOR_INSTALLED) &&
        (context->owner.phase == APP_INTERFACE_OWNER_IDLE) && (context->owner.cleanup_required == 0U) &&
        (context->owner.handover_phase != APP_INTERFACE_OWNER_HANDOVER_RESERVED)) {
        return APP_INTERFACE_OWNER_OK;
    }
    if ((context->phase == APP_INTERFACE_BOARD_COORDINATOR_INSTALLED) &&
        (context->owner.handover_phase == APP_INTERFACE_OWNER_HANDOVER_RESERVED)) {
        return AppInterfaceOwner_CancelHandover(&context->owner, &context->handover, now_ms);
    }
    /* 正常取消只登记停止意图；原交接继续取得清理权，不能清债或把STOP变成新START。 */
    if (context->phase >= APP_INTERFACE_BOARD_COORDINATOR_INTENT &&
        context->phase <= APP_INTERFACE_BOARD_COORDINATOR_GRANT_READY &&
        context->first_error == 0U && context->owner.first_fault_code == 0U && now_ms < context->deadline_ms) {
        context->handover_cancel_requested = 1U;
        context->committed_result.valid = 0U; context->result_prepared = 0U;
        return APP_INTERFACE_OWNER_PENDING;
    }
    return Coordinator_Fail(context, COORDINATOR_FAULT);
}

/* 应用线程执行已失败交接的单次停止请求；不轮询、不等待停稳、不关ENN，也不清原错误或资源债务。 */
void AppInterfaceBoardCoordinator_ServiceFaultStop(void)
{
    BoardCoordinator *context = &s_coordinator;
    if (AppInterfaceContext_IsThread() != 1U || context->installed != 1U || context->fault_stop_pending != 1U ||
        context->fault_stop_attempted != 0U || context->phase != APP_INTERFACE_BOARD_COORDINATOR_FAULT ||
        context->first_error == 0U || context->handover.reservation_id == 0U) { return; }
    /* 先记尝试再访问SPI，错误后不在每轮重发；底层仍检查时基和驱动初始化，并保留真实返回码。 */
    context->fault_stop_pending = 0U; context->fault_stop_attempted = 1U;
    context->fault_stop_result = MotorCtrl_RequestStopNoWait();
    printf("界位故障停止请求	原首码：0x%08lX	停止返回：0x%08lX	持久义务：0x%08lX	说明：%s\r\n",
        (unsigned long)context->first_error, (unsigned long)context->fault_stop_result,
        (unsigned long)context->snapshot.persisted_obligations,
        context->fault_stop_result == NO_ERROR ? "仅确认请求下发，停稳仍待实际反馈" : "停止请求失败，原故障与清理债务保留");
}

/* 供现场只读状态判断当前输出由谁控制。 */
AppInterfaceBoardCoordinatorPhase AppInterfaceBoardCoordinator_GetPhase(void)
{
    return s_coordinator.phase;
}

/*
 * 函数用途：投影普通AO已关门期间的工程接管状态与首故障。
 * 调用场景：共享输入寄存器生成时，调用方持有短临界区。
 * 关键约束：只读RAM；普通域排空不构成接管完成。
 */
uint32_t AppInterfaceBoardCoordinator_ReadAoApplyState(uint32_t *error)
{
    const BoardCoordinator *context = &s_coordinator;
    if (context->output.maintenance.fault_latched != 0U ||
        context->phase == APP_INTERFACE_BOARD_COORDINATOR_FAULT ||
        context->phase == APP_INTERFACE_BOARD_COORDINATOR_FENCED ||
        context->owner.phase == APP_INTERFACE_OWNER_FAULT_LOCKED) {
        *error = context->output.maintenance.first_error;
        if (*error == (uint32_t)NO_ERROR) {
            *error = (context->first_error != 0U) ? context->first_error :
                context->owner.first_fault_code;
        }
        if (*error == (uint32_t)NO_ERROR) {
            *error = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
        }
        return AO_APPLY_FAULT;
    }
    if (context->phase == APP_INTERFACE_BOARD_COORDINATOR_RUNNING &&
        context->owner.phase == APP_INTERFACE_OWNER_ACTIVE &&
        context->promoted != 0U && context->output_held != 0U && context->output.held != 0U &&
        context->handover_cancel_requested == 0U) {
        return AO_APPLY_SAFETY_OWNED;
    }
    return AO_APPLY_HANDOVER;
}

/* 查询协调器未结束交接/恢复状态，不执行硬件操作。 */
uint8_t AppInterfaceBoardCoordinator_IsActive(void)
{
    return (uint8_t)((s_coordinator.phase >= APP_INTERFACE_BOARD_COORDINATOR_INTENT) ||
        (s_coordinator.owner.cleanup_required != 0U) || (s_coordinator.recovery_pending != 0U));
}

/* 取消只接回原已提升的资源票，不重新验证新测量配置；权限/时间失败仍保留原身份供TRIP核验。 */
AppInterfaceEngineeringPortResult AppInterfaceBoardCoordinator_TakeCancelledGrant(AppInterfaceEngineeringActivity *activity)
{
    BoardCoordinator *context = &s_coordinator;
    uint64_t now = 0U;
    if (activity == NULL) { return APP_INTERFACE_ENGINEERING_PORT_NOT_READY; }
    (void)memset(activity, 0, sizeof(*activity));
    if (AppInterfaceContext_IsThread() != 1U || context->installed != 1U ||
        context->phase != APP_INTERFACE_BOARD_COORDINATOR_GRANT_READY || context->handover_cancel_requested != 1U ||
        context->promoted != 1U || context->published != 0U || context->ticket.owner != &context->owner ||
        context->ticket.ticket == 0U || context->ticket.ticket == UINT64_MAX ||
        context->ticket.generation == 0U || context->ticket.generation == UINT32_MAX ||
        !AppInterfaceOwner_SameTicket(&context->ticket, &context->owner.activity)) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    /* 这只是原票身份投影；成功与否仍由下面真实核验决定，失败不能遗失已占资源。 */
    *activity = Coordinator_Activity(&context->ticket);
    if (context->first_error != 0U || Coordinator_IndependentInhibit() != 0U ||
        Coordinator_Time(context, &now) != APP_INTERFACE_OWNER_OK || now < context->handover.reserved_at_ms ||
        now >= context->handover.deadline_ms || Coordinator_ReadGateCustody(context) != APP_INTERFACE_OWNER_OK ||
        AppInterfaceOwner_Check(&context->owner, &context->ticket, now) != APP_INTERFACE_OWNER_OK) {
        (void)Coordinator_Fail(context, COORDINATOR_FAULT); return APP_INTERFACE_ENGINEERING_PORT_FAILED;
    }
    context->phase = APP_INTERFACE_BOARD_COORDINATOR_RUNNING;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 同一已取消交接的持有权与原截止共同约束清理，不能用该窗口启动测量或延期。 */
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_ReadHandoverCancelWindow(
    const AppInterfaceEngineeringActivity *activity, AppInterfaceRecoveryCleanupWindow *out)
{
    BoardCoordinator *context = &s_coordinator;
    uint64_t issued = 0U, deadline = 0U, now = 0U;
    if (out == NULL) { return APP_INTERFACE_OWNER_NOT_READY; }
    (void)memset(out, 0, sizeof(*out));
    if (AppInterfaceContext_IsThread() != 1U || activity == NULL || context->handover_cancel_requested != 1U ||
        context->promoted != 1U || context->published != 0U || context->first_error != 0U ||
        context->owner.phase != APP_INTERFACE_OWNER_ACTIVE || context->owner.first_fault_code != 0U ||
        Coordinator_IndependentInhibit() != 0U || Coordinator_CheckCustody(context, activity) != APP_INTERFACE_ENGINEERING_PORT_OK ||
        AppInterfaceEngineering_ReadHandoverCancelWindow(activity, &issued, &deadline) != 1U ||
        issued != context->handover.reserved_at_ms || deadline != context->handover.deadline_ms ||
        Coordinator_ReadGateCustody(context) != APP_INTERFACE_OWNER_OK ||
        Coordinator_Time(context, &now) != APP_INTERFACE_OWNER_OK || now < issued || now >= deadline) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    out->activity = *activity; out->boot_incarnation_id = context->persistence.boot_incarnation_id;
    out->request_nonce = context->handover.reservation_id;
    out->issued_at_ms = issued; out->deadline_ms = deadline;
    return APP_INTERFACE_OWNER_OK;
}

/* 启用清理接收器和HELLO前先记实际未来债务；与后续恢复动作登记分开，不伪称已持有资源。 */
AppInterfaceEngineeringPortResult AppInterfaceBoardCoordinator_RegisterCancelSensor(
    const AppInterfaceEngineeringActivity *activity, const SafetyRuntimeAction *action)
{
    BoardCoordinator *context = &s_coordinator;
    AppInterfaceRecoveryCleanupWindow window;
    AppInterfaceEngineeringPortResult committed;
    if (action == NULL || action->type != SAFETY_RUNTIME_ACTION_RESTORE_READY ||
        AppInterfaceBoardCoordinator_ReadHandoverCancelWindow(activity, &window) != APP_INTERFACE_OWNER_OK) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    Coordinator_ResourceAcquiring(context, COORD_RESOURCE(UART6_RX_DMA));
    Coordinator_ResourceAcquiring(context, COORD_RESOURCE(UART6_INFLIGHT));
    Coordinator_ResourceAcquiring(context, COORD_RESOURCE(SENSOR_SAFE_SESSION));
    context->snapshot.persisted_obligations |= COORD_BIT(UART6_SAFE_OWNER);
    committed = Coordinator_CommitResourceDebts(context);
    if (committed != APP_INTERFACE_ENGINEERING_PORT_OK) { return committed; }
    /* 持久写入耗时仍属于同一取消窗口；登记成功不能代替截止与真实持有权。 */
    if (AppInterfaceBoardCoordinator_ReadHandoverCancelWindow(activity, &window) != APP_INTERFACE_OWNER_OK) {
        return APP_INTERFACE_ENGINEERING_PORT_NOT_READY;
    }
    context->sensor_resources_registered = 1U;
    return APP_INTERFACE_ENGINEERING_PORT_OK;
}

/* 真实本地维护可单独初始化身份空白区；不擦旧记录、不初始化其它日志，也不授测量资格。 */
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_InitializeIdentityFromLocalMaintenance(const void *receipt)
{
    BoardCoordinator *context = &s_coordinator;
    AppInterfaceOwnerResult result;
    if (receipt == NULL || AppInterfaceContext_IsThread() != 1U || context->installed != 1U ||
        context->native_identity_selected != 1U || context->phase != APP_INTERFACE_BOARD_COORDINATOR_INSTALLED ||
        AppInterfaceEngineering_IsActive() != 0U || context->config.CheckLocalMaintenance == NULL ||
        context->config.CheckLocalMaintenance(context->config.maintenance_context, receipt) != APP_INTERFACE_OWNER_OK) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    result = Coordinator_PrepareIdentity(context, receipt);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    AppInterfaceBinding_Init();
    return AppInterfaceBinding_GetStage() == APP_INTERFACE_BINDING_READY ?
        APP_INTERFACE_OWNER_OK : APP_INTERFACE_OWNER_NOT_READY;
}

/* 仅显式本地维护可初始化空白介质，身份缺失立即拒绝。 */
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_InitializeBlankFromLocalMaintenance(const void *receipt)
{
    BoardCoordinator *context = &s_coordinator;
    AppInterfaceOwnerResult result;
    if ((context->installed != 1U) || (AppInterfaceContext_IsThread() != 1U) ||
        (context->phase != APP_INTERFACE_BOARD_COORDINATOR_INSTALLED) ||
        (context->owner.cleanup_required != 0U) || (context->first_error != 0U) ||
        (context->config.CheckLocalMaintenance == NULL) ||
        (receipt == NULL)) { return APP_INTERFACE_OWNER_NOT_READY; }
    /* 缺维护菜单只禁用显式初始化；不默认授权、不自动格式化、不接普通远程初始化。采集前核本地身份，持久owner分配/写空白介质前再次核验。 */
    result = context->config.CheckLocalMaintenance(context->config.maintenance_context, receipt);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    if (context->native_identity_selected == 1U && context->native_identity.initialized != 1U) {
        result = AppInterfaceBoardCoordinator_InitializeIdentityFromLocalMaintenance(receipt);
        if (result != APP_INTERFACE_OWNER_OK) { return result; }
    }
    result = Coordinator_CaptureOrdinary(context, NULL);
    if (result != APP_INTERFACE_OWNER_OK) { return result; }
    if ((Coordinator_ReadStopped(context) != APP_INTERFACE_OWNER_OK) ||
        (AoOutput_CheckMeasurementStart() != NO_ERROR) ||
        (RelayOutput_CheckMeasurementStart() != NO_ERROR) ||
        (Coordinator_IndependentInhibit() != 0U)) { return APP_INTERFACE_OWNER_NOT_READY; }
    context->snapshot.origin = APP_INTERFACE_BOARD_ORIGIN_BOOT_INIT;
    context->snapshot.presence = APP_INTERFACE_BOARD_SNAPSHOT_COMPLETE;
    (void)memset(&context->snapshot.preaccept_receipt, 0, sizeof(context->snapshot.preaccept_receipt));
    result = AppInterfaceBoardPersistence_InitializeBlankFromLocalMaintenance(&context->persistence, receipt);
    if (result != APP_INTERFACE_OWNER_OK) {
        if (context->persistence.write_uncertain != 0U) {
            context->owner.cleanup_required = 1U;
            return Coordinator_Fail(context, COORDINATOR_FAULT);
        }
        return result;
    }
    result = AppInterfaceBoardPersistence_OpenBootMarker(&context->persistence, 0U, 0U);
    if (result != APP_INTERFACE_OWNER_OK) { context->owner.cleanup_required = 1U;
        return Coordinator_Fail(context, COORDINATOR_FAULT); }
    context->boot_fence_prepared = 1U;
    result = AppInterfaceBoardPersistence_CommitPhase(&context->persistence, &context->journal,
        APP_INTERFACE_BOARD_JOURNAL_CLOSED, &context->snapshot, NULL);
    if (result != APP_INTERFACE_OWNER_OK) { context->owner.cleanup_required = 1U;
        return Coordinator_Fail(context, COORDINATOR_FAULT); }
    result = AppInterfaceBoardPersistence_CloseBootMarker(&context->persistence);
    if (result != APP_INTERFACE_OWNER_OK) { context->owner.cleanup_required = 1U;
        return Coordinator_Fail(context, COORDINATOR_FAULT); }
    /* 本地初始记录与BOOT_ATTEMPT分别独立回读；之后启动RAM发布不再调用provider、读时钟或返回失败。 */
    context->boot_ready = 1U; context->boot_fence_prepared = 0U;
    return APP_INTERFACE_OWNER_OK;
}

/* 按已确认故障类别筛恢复资格，未知不自动放行。 */
static uint8_t Coordinator_Recoverable(AppInterfaceEngineeringFaultClass kind)
{
    return (uint8_t)((kind == APP_INTERFACE_FAULT_SENSOR_TIMEOUT) ||
        (kind == APP_INTERFACE_FAULT_SENSOR_CRC) || (kind == APP_INTERFACE_FAULT_SENSOR_QUALITY) ||
        (kind == APP_INTERFACE_FAULT_AO_FEEDBACK) || (kind == APP_INTERFACE_FAULT_RELAY_FEEDBACK) ||
        (kind == APP_INTERFACE_FAULT_OUTPUT_FEEDBACK));
}

/* 读取当前锁存原故障，不以新请求覆盖。 */
static uint32_t Coordinator_RecoveryFaultCode(const AppInterfaceEngineeringReadback *engine)
{
    return engine->first_fault_code ? engine->first_fault_code :
        (UINT32_C(0xC0171000) | (uint32_t)engine->fault_reason);
}

/* 比较恢复挑战的启动/票/故障/请求身份，拒绝旧意图。 */
static uint8_t Coordinator_ChallengeMatches(BoardCoordinator *context,
    const AppInterfaceRecoveryChallenge *challenge, const AppInterfaceEngineeringReadback *engine)
{
    return (uint8_t)((challenge->nonce != 0U) &&
        (challenge->boot_incarnation_id == context->persistence.boot_incarnation_id) &&
        (challenge->fault_ticket == engine->activity.ticket) &&
        (challenge->fault_generation == engine->activity.generation) &&
        (challenge->fault_code == Coordinator_RecoveryFaultCode(engine)) &&
        (challenge->fault_reason == engine->fault_reason) && (challenge->fault_class == engine->fault_class));
}

/* 为新的人工开始读取当前挑战，仍经原真实准入。 */
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_ReadRecoveryChallenge(
    AppInterfaceManualSource source, AppInterfaceRecoveryChallenge *out)
{
    BoardCoordinator *context = &s_coordinator;
    AppInterfaceEngineeringReadback engine = {0};
    const SensorSafeProfileContract *profile = NULL;
    AppInterfaceRecoveryChallenge *challenge;
    uint64_t now_ms = 0U;
    if (out == NULL) { return APP_INTERFACE_OWNER_NOT_READY; }
    (void)memset(out, 0, sizeof(*out));
    if ((AppInterfaceContext_IsThread() != 1U) || (context->installed != 1U) ||
        ((source != APP_INTERFACE_MANUAL_SCREEN) && (source != APP_INTERFACE_MANUAL_HOST)) ||
        (context->recovery_pending != 0U) || (context->persistence.boot_initialized != 1U) ||
        (context->persistence.boot_incarnation_id == 0U) ||
        (context->config.manual_intent_lifetime_ms == 0U) ||
        (context->config.manual_intent_lifetime_ms == UINT32_MAX) ||
        (AppInterfaceEngineering_Readback(&engine) != 1U) ||
        (engine.state != SAFETY_RUNTIME_STATE_FAULT_LOCKED) ||
        (engine.activity.owner != &context->owner) || (engine.activity.ticket != context->ticket.ticket) ||
        (engine.activity.generation != context->ticket.generation) ||
        (Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK)) { return APP_INTERFACE_OWNER_NOT_READY; }
    if ((context->first_error != 0U) || !Coordinator_Recoverable(engine.fault_class) ||
        (AppInterfaceEngineering_CanCheckFaultRecovery(&engine.activity) != 1U)) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    /* 恢复复用本次已安装的同一Profile，不改用另一份候选或省略资源核验。 */
    if (AppInterfaceBoardCoordinator_LookupProfile(
            &context->endpoints[context->binding.endpoint_index].profile_key, &profile) != SENSOR_SAFE_OK) { return APP_INTERFACE_OWNER_NOT_READY; }
    challenge = &context->manual_challenge[(uint32_t)source - 1U];
    if (Coordinator_ChallengeMatches(context, challenge, &engine) && (now_ms < challenge->expires_at_ms)) {
        *out = *challenge; return APP_INTERFACE_OWNER_OK;
    }
    (void)memset(challenge, 0, sizeof(*challenge));
    if ((context->next_manual_nonce == 0U) || (context->next_manual_nonce == UINT64_MAX) ||
        (now_ms >= UINT64_MAX - context->config.manual_intent_lifetime_ms)) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    challenge->source = source;
    challenge->boot_incarnation_id = context->persistence.boot_incarnation_id;
    challenge->nonce = context->next_manual_nonce++;
    challenge->expires_at_ms = now_ms + context->config.manual_intent_lifetime_ms;
    challenge->fault_ticket = engine.activity.ticket;
    challenge->fault_generation = engine.activity.generation;
    challenge->fault_code = Coordinator_RecoveryFaultCode(&engine);
    challenge->fault_reason = engine.fault_reason;
    challenge->fault_class = engine.fault_class;
    *out = *challenge;
    return APP_INTERFACE_OWNER_OK;
}

/* 应用线程消费一次新人工意图，重复或过期请求拒绝。 */
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_RequestRecoveryIntent(
    const AppInterfaceRecoveryIntent *intent)
{
    BoardCoordinator *context = &s_coordinator;
    AppInterfaceEngineeringReadback engine = {0};
    const SensorSafeProfileContract *profile = NULL;
    AppInterfaceRecoveryChallenge *challenge;
    uint64_t now_ms = 0U;
    if ((AppInterfaceContext_IsThread() != 1U) || (intent == NULL) || (context->installed != 1U) ||
        (context->recovery_pending != 0U) ||
        ((intent->source != APP_INTERFACE_MANUAL_SCREEN) && (intent->source != APP_INTERFACE_MANUAL_HOST)) ||
        (AppInterfaceEngineering_Readback(&engine) != 1U) ||
        (engine.state != SAFETY_RUNTIME_STATE_FAULT_LOCKED) ||
        (engine.activity.owner != &context->owner) || (engine.activity.ticket != context->ticket.ticket) ||
        (engine.activity.generation != context->ticket.generation) ||
        (Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK)) { return APP_INTERFACE_OWNER_NOT_READY; }
    challenge = &context->manual_challenge[(uint32_t)intent->source - 1U];
    if ((intent->nonce == 0U) || (intent->nonce != challenge->nonce) ||
        (intent->boot_incarnation_id != challenge->boot_incarnation_id) ||
        !Coordinator_ChallengeMatches(context, challenge, &engine) ||
        (now_ms >= challenge->expires_at_ms) || (context->first_error != 0U) ||
        !Coordinator_Recoverable(engine.fault_class) ||
        (AppInterfaceEngineering_CanCheckFaultRecovery(&engine.activity) != 1U) ||
        (context->binding.runtime_limits.action_timeout_ms == 0U) ||
        (context->binding.runtime_limits.action_timeout_ms == UINT32_MAX) ||
        (now_ms >= UINT64_MAX - context->binding.runtime_limits.action_timeout_ms)) {
        return APP_INTERFACE_OWNER_FAILED;
    }
    if (AppInterfaceBoardCoordinator_LookupProfile(
            &context->endpoints[context->binding.endpoint_index].profile_key, &profile) != SENSOR_SAFE_OK) { return APP_INTERFACE_OWNER_NOT_READY; }
    /* 异步检查前消费人工请求；跨来源和重复请求不能替换已接受项，启动身份绑定拒绝复位前请求，不增加持久nonce格式。 */
    context->accepted_recovery = *challenge;
    (void)memset(context->manual_challenge, 0, sizeof(context->manual_challenge));
    context->recovery_pending = 1U; context->recovery_cancelled = 0U;
    context->recovery_motor_seen = 0U; context->recovery_error = 0U;
    context->recovery_phase = APP_INTERFACE_RECOVERY_QUEUED;
    printf("界位人工恢复	阶段：检查已受理	原故障：0x%08lX	说明：尚未解除故障或恢复测量\r\n",
        (unsigned long)context->accepted_recovery.fault_code);
    context->recovery_started_at_ms = now_ms;
    /* 请求新鲜度与执行预算分离：接受即消费nonce，执行预算只在此按既有明确值固定一次。 */
    context->recovery_deadline_ms = now_ms + context->binding.runtime_limits.action_timeout_ms;
    context->recovery_motor_observed_at_ms = 0U; context->recovery_motor_previous_ms = 0U;
    (void)memset(&context->recovery_sensor_metadata, 0, sizeof(context->recovery_sensor_metadata));
    (void)memset(&context->recovery_output_fact, 0, sizeof(context->recovery_output_fact));
    return APP_INTERFACE_OWNER_PENDING;
}

/* 只取消拟议恢复，实际清理债务和首故障仍保留。 */
uint8_t AppInterfaceBoardCoordinator_CancelRecoveryIntent(void)
{
    BoardCoordinator *context = &s_coordinator;
    if ((AppInterfaceContext_IsThread() != 1U) || (context->recovery_pending != 1U)) { return 0U; }
    context->recovery_cancelled = 1U;
    /* printf("用户取消人工恢复：先推进原有清理，此处不提前打印\r\n"); */
    if (context->recovery_phase == APP_INTERFACE_RECOVERY_RESTORING ||
        context->recovery_phase == APP_INTERFACE_RECOVERY_ROLLBACK) {
        AppInterfaceEngineering_RequestRecoveryAbort();
        AppInterfaceBoardCoordinator_AbortRecoveryRestore(UINT32_C(0xC017200F));
        return 1U;
    }
    if (context->recovery_phase == APP_INTERFACE_RECOVERY_RESTART_PENDING) {
        context->recovery_pending = 0U; context->recovery_phase = APP_INTERFACE_RECOVERY_CANCELLED;
        return 1U;
    }
    if (context->recovery_phase == APP_INTERFACE_RECOVERY_RESTART_HANDOVER) {
        AppInterfaceOwnerResult cancelled;
        /* Engine已接取消清理时重复STOP只结束重开意图，不能把同一正常取消升级成新的交接故障。 */
        if (AppInterfaceEngineering_IsHandoverCancel() != 0U) {
            context->recovery_pending = 0U; context->recovery_phase = APP_INTERFACE_RECOVERY_CANCELLED;
            return 1U;
        }
        cancelled = AppInterfaceBoardCoordinator_CancelHandover();
        /* 已产生新交接义务时继续原轮询取得同票清理权，STOP不能只清恢复pending而遗失资源。 */
        if (cancelled == APP_INTERFACE_OWNER_PENDING) { return 1U; }
        context->recovery_pending = 0U;
        context->recovery_phase = cancelled == APP_INTERFACE_OWNER_OK ?
            APP_INTERFACE_RECOVERY_CANCELLED : APP_INTERFACE_RECOVERY_REJECTED;
        if (cancelled != APP_INTERFACE_OWNER_OK && context->recovery_error == 0U) {
            context->recovery_error = context->first_error ? context->first_error : COORDINATOR_FAULT;
        }
        return 1U;
    }
    context->recovery_phase = APP_INTERFACE_RECOVERY_REJECT_RECORD;
    (void)memset(context->manual_challenge, 0, sizeof(context->manual_challenge));
    /* 只取消拟议的重新开始；保留原故障和全部旧债务。 */
    return 1U;
}

/* 在既有Debug V1字段内规范编码请求；申请复位不等于健康证明，fault_latched/reset_required保持1。 */
static void Coordinator_BuildRecoveryIntent(const BoardCoordinator *context,
    AppInterfaceBoardPersistedReceipt *r)
{
    const AppInterfaceRecoveryChallenge *c = &context->accepted_recovery;
    uint64_t values[] = { c->boot_incarnation_id, c->nonce, c->fault_ticket,
        c->fault_generation, c->fault_code, (uint64_t)c->fault_reason,
        (uint64_t)c->fault_class, (uint64_t)c->source,
        context->recovery_started_at_ms, context->recovery_deadline_ms };
    uint32_t i, b;
    (void)memset(r, 0, sizeof(*r)); r->schema = 2U; r->length = sizeof(values);
    for (i = 0U; i < sizeof(values) / sizeof(values[0]); ++i) {
        for (b = 0U; b < 8U; ++b) { r->bytes[i * 8U + b] = (uint8_t)(values[i] >> (8U * b)); }
    }
}

/* 规范编码既有恢复意图，不能序列化指针。 */
static void Coordinator_EncodeRecoveryIntent(BoardCoordinator *context)
{
    Coordinator_BuildRecoveryIntent(context, &context->snapshot.restore_authority);
    context->snapshot.presence |= APP_INTERFACE_BOARD_RESTORE_AUTH_PRESENT;
}

/* 按同一人工请求核固定清理窗口，不续期。 */
static AppInterfaceOwnerResult Coordinator_ReadRecoveryWindow(
    const AppInterfaceEngineeringActivity *activity, AppInterfaceRecoveryPhase phase,
    AppInterfaceRecoveryCleanupWindow *out)
{
    BoardCoordinator *context = &s_coordinator;
    const SensorSafeProfileContract *profile = NULL;
    uint64_t now_ms = 0U;
    if (out == NULL) { return APP_INTERFACE_OWNER_NOT_READY; }
    (void)memset(out, 0, sizeof(*out));
    if ((AppInterfaceContext_IsThread() != 1U) || (context->recovery_pending != 1U) ||
        ((context->recovery_cancelled != 0U) && (phase != APP_INTERFACE_RECOVERY_REJECT_RECORD)) ||
        (context->recovery_phase != phase) ||
        (context->snapshot.fault_latched != 1U) || (context->snapshot.reset_required != 1U) ||
        (context->snapshot.reset_authorized != 1U) || (context->first_error != 0U) ||
        (Coordinator_IndependentInhibit() != 0U) ||
        (AppInterfaceEngineering_CanCheckFaultRecovery(activity) != 1U) ||
        (activity->owner != &context->owner) ||
        (activity->ticket != context->accepted_recovery.fault_ticket) ||
        (activity->generation != context->accepted_recovery.fault_generation) ||
        (context->accepted_recovery.boot_incarnation_id != context->persistence.boot_incarnation_id) ||
        (context->owner.phase != APP_INTERFACE_OWNER_FAULT_LOCKED) ||
        (context->owner.first_fault_code != context->accepted_recovery.fault_code) ||
        (context->persistence.write_uncertain != 0U) || (context->journal.write_outcome_unknown != 0U) ||
        (AppInterfaceBoardCoordinator_LookupProfile(
            &context->endpoints[context->binding.endpoint_index].profile_key, &profile) != SENSOR_SAFE_OK) ||
        (Coordinator_ReadGateCustody(context) != APP_INTERFACE_OWNER_OK) ||
        (Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK) ||
        (now_ms < context->recovery_started_at_ms) || (now_ms >= context->recovery_deadline_ms)) {
        return APP_INTERFACE_OWNER_NOT_READY;
    }
    out->activity = *activity; out->boot_incarnation_id = context->accepted_recovery.boot_incarnation_id;
    out->request_nonce = context->accepted_recovery.nonce;
    out->issued_at_ms = context->recovery_started_at_ms; out->deadline_ms = context->recovery_deadline_ms;
    return APP_INTERFACE_OWNER_OK;
}

/* 只提供HELLO/STOP清理窗口，不授测量。 */
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_ReadRecoveryCleanupWindow(
    const AppInterfaceEngineeringActivity *activity, AppInterfaceRecoveryCleanupWindow *out)
{ return Coordinator_ReadRecoveryWindow(activity, APP_INTERFACE_RECOVERY_CONTAINING, out); }

/* 故障收容复用当前TRIP的原窗口和已登记会话债务，不借清理取得新测量资格。 */
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_ReadTripCleanupWindow(
    const AppInterfaceEngineeringActivity *activity, AppInterfaceRecoveryCleanupWindow *out)
{
    BoardCoordinator *context = &s_coordinator;
    SafetyRuntimeAction action = {0};
    uint64_t issued = 0U, deadline = 0U, now_ms = 0U;
    if (out == NULL) { return APP_INTERFACE_OWNER_NOT_READY; }
    (void)memset(out, 0, sizeof(*out));
    action.type = SAFETY_RUNTIME_ACTION_TRIP; action.action_id = UINT32_MAX;
    if (AppInterfaceContext_IsThread() != 1U || activity == NULL || context->installed != 1U ||
        context->promoted != 1U || context->published != 0U || context->first_error != 0U ||
        context->identity_failed != 0U || context->recovery_pending != 0U ||
        context->sensor_resources_registered != 1U ||
        context->sensor_action_type != action.type || context->sensor_action_id != action.action_id ||
        context->fence_active != 0U || context->resources_closed_prepared != 0U ||
        Coordinator_IndependentInhibit() != 0U ||
        Coordinator_CheckContainment(context, activity) != APP_INTERFACE_ENGINEERING_PORT_OK ||
        Coordinator_ReadGateCustody(context) != APP_INTERFACE_OWNER_OK ||
        AppInterfaceEngineering_ReadActionWindow(activity, &action, &issued, &deadline) !=
            APP_INTERFACE_ENGINEERING_PORT_OK ||
        issued != context->sensor_action_issued_ms || deadline != context->sensor_action_deadline_ms ||
        Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK ||
        now_ms < issued || now_ms >= deadline) { return APP_INTERFACE_OWNER_NOT_READY; }
    out->activity = *activity; out->boot_incarnation_id = context->persistence.boot_incarnation_id;
    /* 人工请求和交接号均排除MAX；此号只隔离本地清理状态，线上nonce仍由持久身份分配。 */
    out->request_nonce = UINT64_MAX;
    out->issued_at_ms = issued; out->deadline_ms = deadline;
    return APP_INTERFACE_OWNER_OK;
}

/* 只提供私有诊断窗口，不能用于业务发布或运动。 */
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_ReadRecoveryDiagnosticWindow(
    const AppInterfaceEngineeringActivity *activity, AppInterfaceRecoveryCleanupWindow *out)
{ return Coordinator_ReadRecoveryWindow(activity, APP_INTERFACE_RECOVERY_DIAGNOSTICS, out); }

/* 只提供恢复中止的原清理窗口，不撤旧债务。 */
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_ReadRecoveryAbortWindow(
    const AppInterfaceEngineeringActivity *activity, AppInterfaceRecoveryCleanupWindow *out)
{ return Coordinator_ReadRecoveryWindow(activity, APP_INTERFACE_RECOVERY_REJECT_RECORD, out); }

/* 供BSP只读核同一恢复身份，不执行外部调用。 */
uint8_t AppInterfaceBoardCoordinator_CheckRecoveryRead(
    const AppInterfaceEngineeringActivity *activity, uint64_t nonce, uint64_t issued, uint64_t deadline)
{
    BoardCoordinator *context = &s_coordinator;
    return (uint8_t)((context->recovery_pending == 1U) && (context->recovery_cancelled == 0U) &&
        (context->recovery_phase == APP_INTERFACE_RECOVERY_DIAGNOSTICS) &&
        (context->first_error == 0U) && (context->snapshot.reset_authorized == 1U) &&
        (context->snapshot.fault_latched == 1U) && (context->snapshot.reset_required == 1U) &&
        (context->owner.phase == APP_INTERFACE_OWNER_FAULT_LOCKED) &&
        (context->owner.first_fault_code == context->accepted_recovery.fault_code) &&
        (nonce != 0U) && (nonce == context->accepted_recovery.nonce) &&
        (issued == context->recovery_started_at_ms) && (deadline > issued) &&
        (deadline <= context->recovery_deadline_ms) &&
        (Coordinator_IndependentInhibit() == 0U) &&
        (AppInterfaceEngineering_CanCheckFaultRecovery(activity) == 1U) &&
        (Coordinator_CheckContainment(context, activity) == APP_INTERFACE_ENGINEERING_PORT_OK));
}

/* 仅供固定原生owner消费的纯诊断证明；恢复事务全程保留原首故障权威。 */
uint8_t AppInterfaceBoardCoordinator_CheckRecoveryRestore(void *opaque,
    const AppInterfaceOwnerTicket *ticket, uint64_t nonce, uint32_t action_id, uint64_t issued, uint64_t deadline)
{
    BoardCoordinator *context = &s_coordinator;
    AppInterfaceEngineeringActivity activity;
    if ((opaque != NULL && opaque != context) || ticket == NULL || !AppInterfaceOwner_SameTicket(ticket, &context->ticket)) { return 0U; }
    activity = Coordinator_Activity(ticket);
    return (uint8_t)(context->installed == 1U && context->recovery_pending == 1U &&
        context->recovery_phase == APP_INTERFACE_RECOVERY_RESTORING && context->recovery_cancelled == 0U &&
        context->first_error == 0U && context->owner.first_fault_code == context->accepted_recovery.fault_code &&
        context->accepted_recovery.boot_incarnation_id == context->persistence.boot_incarnation_id &&
        nonce == context->accepted_recovery.nonce && nonce != 0U && action_id == context->recovery_action_id &&
        issued == context->recovery_started_at_ms && deadline == context->recovery_deadline_ms &&
        context->recovery_output_fact.confirmed == 1U && context->recovery_output_fact.request_nonce == nonce &&
        context->recovery_output_fact.output_generation == context->owner.acquired.output_generation &&
        context->recovery_sensor_metadata.session_id != 0U &&
        context->recovery_sensor_metadata.rx_complete_time_ms > issued &&
        context->recovery_sensor_metadata.rx_complete_time_ms < deadline &&
        Coordinator_IndependentInhibit() == 0U && AppInterfaceEngineering_CanCheckFaultRecovery(&activity));
}

/* 恢复中止后撤结果并保留原故障，转入真实回退。 */
void AppInterfaceBoardCoordinator_AbortRecoveryRestore(uint32_t reason)
{
    BoardCoordinator *context = &s_coordinator;
    if (context->handover_cancel_requested == 1U && context->recovery_pending == 0U) {
        /* 只有真实取消清理失败才锁故障，保留原票和债务交既有TRIP，不恢复普通命令。 */
        (void)Coordinator_Fail(context, reason ? reason : COORDINATOR_FAULT); return;
    }
    if (context->recovery_pending != 1U) { return; }
    if (context->recovery_error == 0U) { context->recovery_error = reason ? reason : UINT32_C(0xC0172010); }
    context->committed_result.valid = 0U; context->result_prepared = 0U;
    context->snapshot.fault_latched = 1U; context->snapshot.reset_required = 1U;
    context->snapshot.reset_authorized = 0U;
    AppInterfaceOwner_LatchFault(&context->owner, context->accepted_recovery.fault_code);
    context->phase = APP_INTERFACE_BOARD_COORDINATOR_FAULT;
    context->recovery_phase = APP_INTERFACE_RECOVERY_ROLLBACK;
}

/* 拒绝恢复但保留已发事务，必要时继续收容。 */
static AppInterfaceOwnerResult Coordinator_RejectRecovery(BoardCoordinator *context, uint32_t error)
{
    if (context->recovery_phase == APP_INTERFACE_RECOVERY_RESTORING) {
        AppInterfaceEngineering_RequestRecoveryAbort();
        AppInterfaceBoardCoordinator_AbortRecoveryRestore(error); return APP_INTERFACE_OWNER_PENDING;
    }
    if (context->recovery_error == 0U) { context->recovery_error = error ? error : COORDINATOR_FAULT; }
    context->recovery_phase = APP_INTERFACE_RECOVERY_REJECT_RECORD;
    return APP_INTERFACE_OWNER_PENDING;
    /* printf("异常过程仅保留原首因与查询字段：后续物理保护尚待推进，此处禁止同步输出\r\n"); */
}

/*
 * 函数用途：只读本轮恢复重开是否可能调用正式RequestStart。
 * 调用场景：应用主循环在普通Engine Step之前选择唯一推进入口。
 * 关键约束：纯RAM状态分类，不表示交接完成或授予资格；实际受理与拒绝仍归原恢复owner。
 */
uint8_t AppInterfaceBoardCoordinator_IsRecoveryRestartHandover(void)
{
    return (uint8_t)(s_coordinator.installed == 1U && s_coordinator.recovery_pending == 1U &&
        s_coordinator.recovery_phase == APP_INTERFACE_RECOVERY_RESTART_HANDOVER);
}

/* 应用线程串行推进实际清理、诊断和受控输出恢复。 */
AppInterfaceOwnerResult AppInterfaceBoardCoordinator_PollRecovery(void)
{
    BoardCoordinator *context = &s_coordinator;
    AppInterfaceEngineeringReadback engine = {0};
    AppInterfaceEngineeringActivity activity = Coordinator_Activity(&context->ticket);
    AppInterfaceOwnerFacts custody = {0};
    AppInterfaceSensorResourceFacts sensor = {0};
    SafetyConfigSnapshot configuration = {0};
    AppInterfaceEngineeringPortResult quiet;
    AppInterfaceOwnerResult stopped;
    uint64_t now_ms = 0U;
    if ((AppInterfaceContext_IsThread() != 1U) || (context->installed != 1U)) { return APP_INTERFACE_OWNER_NOT_READY; }
    if (context->recovery_pending != 1U) { return APP_INTERFACE_OWNER_NOT_READY; }
    if (context->recovery_phase == APP_INTERFACE_RECOVERY_RESTART_PENDING) {
        AppInterfaceOwnerResult start;
        if (context->recovery_restart_deferred != 0U) { context->recovery_restart_deferred = 0U; return APP_INTERFACE_OWNER_PENDING; }
        if (Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK ||
            now_ms >= UINT64_MAX - context->binding.runtime_limits.action_timeout_ms) {
            context->recovery_pending = 0U; context->recovery_phase = APP_INTERFACE_RECOVERY_REJECTED;
            context->recovery_error = UINT32_C(0xC0172011); return APP_INTERFACE_OWNER_FAILED;
        }
        /* 这是新的独立交接；仍经原Profile、原生配置和所有权检查，人工意图只消费一次。 */
        start = AppInterfaceBoardCoordinator_BeginHandover(now_ms + context->binding.runtime_limits.action_timeout_ms);
        if (start == APP_INTERFACE_OWNER_OK || start == APP_INTERFACE_OWNER_PENDING) {
            context->recovery_phase = APP_INTERFACE_RECOVERY_RESTART_HANDOVER; return APP_INTERFACE_OWNER_PENDING;
        }
        context->recovery_pending = 0U; context->recovery_phase = APP_INTERFACE_RECOVERY_REJECTED;
        context->recovery_error = UINT32_C(0xC0172012); return start;
    }
    if (context->recovery_phase == APP_INTERFACE_RECOVERY_RESTART_HANDOVER) {
        AppInterfaceOwnerResult start = AppInterfaceBoardCoordinator_PollHandover();
        /* 有界交接期间新到的完整STOP仍由唯一串口入口处理，先于本次恢复后的START决定。 */
        if (SerialCommand_TryProcessInterfaceStop() != 0U) {
            return context->recovery_pending != 0U ? APP_INTERFACE_OWNER_PENDING :
                (context->recovery_phase == APP_INTERFACE_RECOVERY_CANCELLED ?
                 APP_INTERFACE_OWNER_OK : APP_INTERFACE_OWNER_FAILED);
        }
        if (start == APP_INTERFACE_OWNER_PENDING) { return start; }
        if (start == APP_INTERFACE_OWNER_OK &&
            (context->recovery_cancelled != 0U || context->handover_cancel_requested != 0U ||
             AppInterfaceEngineering_IsHandoverCancel() != 0U)) {
            /* 原Engine已接同一真实资源开始清理；这里只结束重开意图，不报告资源已恢复或再发START。 */
            context->recovery_pending = 0U;
            context->recovery_phase = context->recovery_cancelled != 0U ?
                APP_INTERFACE_RECOVERY_CANCELLED : APP_INTERFACE_RECOVERY_REJECTED;
            return APP_INTERFACE_OWNER_OK;
        }
        if (start == APP_INTERFACE_OWNER_OK && AppInterfaceEngineering_RequestStart() == APP_INTERFACE_ENGINEERING_START_ACCEPTED) {
            context->recovery_pending = 0U; context->recovery_phase = APP_INTERFACE_RECOVERY_RESTARTED;
            printf("界位人工恢复	阶段：恢复完成，新测量已受理	原故障：0x%08lX\r\n",
                (unsigned long)context->accepted_recovery.fault_code);
            return APP_INTERFACE_OWNER_OK;
        }
        if (context->recovery_error == 0U) { context->recovery_error = UINT32_C(0xC0172013); }
        if (AppInterfaceBoardCoordinator_CancelHandover() == APP_INTERFACE_OWNER_PENDING) {
            /* START拒绝也必须继续同票取消轮询，不能先标REJECTED后留下无人调度的已授资源。 */
            return APP_INTERFACE_OWNER_PENDING;
        }
        context->recovery_pending = 0U; context->recovery_phase = APP_INTERFACE_RECOVERY_REJECTED;
        return APP_INTERFACE_OWNER_FAILED;
    }
    if (context->recovery_phase == APP_INTERFACE_RECOVERY_ROLLBACK) {
        if (!AppInterfaceEngineering_IsRecoveryContained()) { return APP_INTERFACE_OWNER_PENDING; }
        context->recovery_phase = APP_INTERFACE_RECOVERY_REJECT_RECORD;
    }
    /* 取消/拒绝持久撤销待复位权限；不能撤回已发HELLO或清除原总线债务。 */
    if (context->recovery_phase == APP_INTERFACE_RECOVERY_REJECT_RECORD) {
        /* 仅在原固定窗口仍有效时尝试真实STOP；超时/未知保留清理债务，不宣称静默。 */
        quiet = AppInterfaceBinding_AbortRecoveryProbe(&activity);
        if (quiet == APP_INTERFACE_ENGINEERING_PORT_PENDING) { return APP_INTERFACE_OWNER_PENDING; }
        context->snapshot.fault_latched = 1U; context->snapshot.reset_required = 1U;
        context->snapshot.first_fault = context->accepted_recovery.fault_code;
        context->snapshot.reset_authorized = 0U;
        context->snapshot.presence &= ~APP_INTERFACE_BOARD_RESTORE_AUTH_PRESENT;
        (void)memset(&context->snapshot.restore_authority, 0, sizeof(context->snapshot.restore_authority));
        if (Coordinator_CommitResourceDebts(context) != APP_INTERFACE_ENGINEERING_PORT_OK) {
            context->recovery_error = context->first_error ? context->first_error : COORDINATOR_FAULT;
        }
        context->recovery_phase = context->recovery_cancelled ?
            APP_INTERFACE_RECOVERY_CANCELLED : APP_INTERFACE_RECOVERY_REJECTED;
        context->recovery_pending = 0U;
        return APP_INTERFACE_OWNER_FAILED;
    }
    if ((AppInterfaceEngineering_Readback(&engine) != 1U) ||
        !Coordinator_ChallengeMatches(context, &context->accepted_recovery, &engine) ||
        (AppInterfaceEngineering_CanCheckFaultRecovery(&activity) != 1U) ||
        (context->first_error != 0U) || (Coordinator_IndependentInhibit() != 0U) ||
        ((context->owner.first_fault_code != 0U) &&
         (context->owner.first_fault_code != context->accepted_recovery.fault_code)) ||
        (Coordinator_Time(context, &now_ms) != APP_INTERFACE_OWNER_OK) ||
        (now_ms < context->recovery_started_at_ms) || (now_ms >= context->recovery_deadline_ms)) {
        return Coordinator_RejectRecovery(context, UINT32_C(0xC0172001));
    }
    if ((Coordinator_ReadContainmentFacts(context, &custody) != APP_INTERFACE_OWNER_OK) ||
        (custody.resource_generation != context->owner.acquired.resource_generation) ||
        (custody.output_generation != context->owner.acquired.output_generation) ||
        (SafetyConfigSnapshot_Capture(&configuration) != SAFETY_CONFIG_SNAPSHOT_RESULT_OK) ||
        (configuration.source_param_generation != context->measurement_config.source_param_generation) ||
        (configuration.source_param_crc != context->measurement_config.source_param_crc)) {
        return Coordinator_RejectRecovery(context, UINT32_C(0xC0172002));
    }
    if (context->recovery_phase == APP_INTERFACE_RECOVERY_RESTORING) {
        return APP_INTERFACE_OWNER_PENDING;
    }
    if (context->recovery_phase == APP_INTERFACE_RECOVERY_QUALIFIED) {
        if (engine.last_action_id >= UINT32_MAX - 1U || engine.pending_action.type != SAFETY_RUNTIME_ACTION_NONE ||
            Coordinator_ReadStopped(context) != APP_INTERFACE_OWNER_OK || Coordinator_RemoteQuiet(&context->sensor_facts) != 1U) {
            return Coordinator_RejectRecovery(context, UINT32_C(0xC0172014));
        }
        context->recovery_action_id = engine.last_action_id + 1U;
        context->recovery_phase = APP_INTERFACE_RECOVERY_RESTORING;
        context->phase = APP_INTERFACE_BOARD_COORDINATOR_RESTORING;
        if (AppInterfaceOwner_PrepareRecoveryRestore(&context->owner, &context->ticket,
                context->accepted_recovery.nonce, context->recovery_action_id,
                context->recovery_started_at_ms, context->recovery_deadline_ms, now_ms) != APP_INTERFACE_OWNER_OK ||
            AppInterfaceBoardOutput_ResumeRecoveredMaintenance(&context->output, &activity,
                context->accepted_recovery.nonce, context->recovery_action_id,
                context->recovery_started_at_ms, context->recovery_deadline_ms) != APP_INTERFACE_ENGINEERING_PORT_OK ||
            AppInterfaceEngineering_BeginRecoveryRestore(&activity, context->accepted_recovery.nonce,
                context->recovery_action_id, context->recovery_started_at_ms, context->recovery_deadline_ms) != APP_INTERFACE_ENGINEERING_PORT_OK) {
            /* 尚未提交实际输出恢复，原owner继续锁存。 */
            AppInterfaceOwner_LatchFault(&context->owner, context->accepted_recovery.fault_code);
            return Coordinator_RejectRecovery(context, UINT32_C(0xC0172015));
        }
        return APP_INTERFACE_OWNER_PENDING;
    }
    if (context->recovery_phase == APP_INTERFACE_RECOVERY_QUEUED) {
        AppInterfaceOwner_LatchFault(&context->owner, context->accepted_recovery.fault_code);
        context->committed_result.valid = 0U; context->result_prepared = 0U;
        context->snapshot.first_fault = context->accepted_recovery.fault_code;
        context->snapshot.fault_latched = 1U; context->snapshot.reset_required = 1U;
        context->snapshot.reset_authorized = 0U;
        if (Coordinator_CommitResourceDebts(context) != APP_INTERFACE_ENGINEERING_PORT_OK) {
            return Coordinator_RejectRecovery(context, UINT32_C(0xC0172003));
        }
        context->recovery_phase = APP_INTERFACE_RECOVERY_FAULT_RECORDED;
        return APP_INTERFACE_OWNER_PENDING;
    }
    if (context->recovery_phase == APP_INTERFACE_RECOVERY_FAULT_RECORDED) {
        Coordinator_EncodeRecoveryIntent(context); context->snapshot.reset_authorized = 1U;
        if (Coordinator_CommitResourceDebts(context) != APP_INTERFACE_ENGINEERING_PORT_OK) {
            return Coordinator_RejectRecovery(context, UINT32_C(0xC0172004));
        }
        context->recovery_phase = APP_INTERFACE_RECOVERY_CONTAINING;
        return APP_INTERFACE_OWNER_PENDING;
    }
    if (context->recovery_phase == APP_INTERFACE_RECOVERY_CONTAINING) {
        stopped = Coordinator_ReadStopped(context);
        if (stopped == APP_INTERFACE_OWNER_FAILED) {
            return Coordinator_RejectRecovery(context, UINT32_C(0xC0172005));
        }
        if (stopped != APP_INTERFACE_OWNER_OK) { context->recovery_motor_seen = 0U; return APP_INTERFACE_OWNER_PENDING; }
        if ((context->motion.read_started_at_ms <= context->recovery_started_at_ms) ||
            (context->motion.read_completed_at_ms <= context->recovery_motor_previous_ms)) { return APP_INTERFACE_OWNER_PENDING; }
        context->recovery_motor_previous_ms = context->motion.read_completed_at_ms;
        if (context->recovery_motor_seen == 0U) {
            context->recovery_motor_seen = 1U;
            context->recovery_motor_observed_at_ms = context->motion.read_completed_at_ms;
            return APP_INTERFACE_OWNER_PENDING;
        }
        if ((context->motion.read_started_at_ms <= context->recovery_motor_observed_at_ms) ||
            ((context->motion.read_started_at_ms - context->recovery_motor_observed_at_ms) <
                context->binding.motion.stop_confirm_interval_ms)) { return APP_INTERFACE_OWNER_PENDING; }
        quiet = AppInterfaceBinding_PollRecoverySilence(&activity);
        if (quiet == APP_INTERFACE_ENGINEERING_PORT_PENDING) { return APP_INTERFACE_OWNER_PENDING; }
        if (quiet != APP_INTERFACE_ENGINEERING_PORT_OK) {
            return Coordinator_RejectRecovery(context, UINT32_C(0xC0172006));
        }
        if ((AppInterfaceBinding_ReadSensorResourceFacts(&sensor) != APP_INTERFACE_ENGINEERING_PORT_OK) ||
            (sensor.observation_valid != 1U) || (sensor.uart6.faulted != 0U) ||
            (Coordinator_RemoteQuiet(&sensor) != 1U) || (sensor.monitor_armed != 0U) ||
            (sensor.monitor_valid != 0U) ||
            (engine.pending_action.type != SAFETY_RUNTIME_ACTION_NONE)) { return APP_INTERFACE_OWNER_PENDING; }
        /* 所有真实TRIP子动作必须完成；不向原运行核合成事件，也不恢复旧会话。 */
        context->recovery_phase = APP_INTERFACE_RECOVERY_DIAGNOSTICS;
        return APP_INTERFACE_OWNER_PENDING;
    }
    if (context->recovery_phase == APP_INTERFACE_RECOVERY_DIAGNOSTICS) {
        SafetyOutputTargetsInput target_input = {0};
        SafetyOutputTargets targets = {0};
        uint32_t index;
        stopped = Coordinator_ReadStopped(context);
        if (stopped != APP_INTERFACE_OWNER_OK) {
            return Coordinator_RejectRecovery(context, UINT32_C(0xC0172007));
        }
        target_input.mode = SAFETY_OUTPUT_TARGETS_MODE_FAULT;
        target_input.ao_participation = context->measurement_outputs.ao_participation;
        target_input.ao.range_0_01mm = context->measurement_outputs.ao.range_0_01mm;
        target_input.ao.range_100_01mm = context->measurement_outputs.ao.range_100_01mm;
        for (index = 0U; index < SAFETY_OUTPUT_TARGETS_RELAY_COUNT; ++index) {
            target_input.relay[index] = context->measurement_outputs.relay[index];
        }
        if (SafetyOutputTargets_Build(&target_input, &targets).code != SAFETY_OUTPUT_TARGETS_RESULT_OK) {
            return Coordinator_RejectRecovery(context, UINT32_C(0xC0172008));
        }
        quiet = AppInterfaceBoardOutput_ReadRecoveryDiagnostics(&context->output, &activity,
            &targets, &context->recovery_output_fact);
        if (quiet == APP_INTERFACE_ENGINEERING_PORT_PENDING) { return APP_INTERFACE_OWNER_PENDING; }
        if (quiet != APP_INTERFACE_ENGINEERING_PORT_OK) {
            return Coordinator_RejectRecovery(context, UINT32_C(0xC0172009));
        }
        quiet = AppInterfaceBinding_PollRecoveryProbe(&activity, &context->recovery_sensor_metadata);
        if (quiet == APP_INTERFACE_ENGINEERING_PORT_PENDING) { return APP_INTERFACE_OWNER_PENDING; }
        if (quiet != APP_INTERFACE_ENGINEERING_PORT_OK) {
            return Coordinator_RejectRecovery(context, UINT32_C(0xC017200A));
        }
        /* 这里只具备恢复资格；不清故障、不发布业务样本、不重放旧普通命令。 */
        context->recovery_phase = APP_INTERFACE_RECOVERY_QUALIFIED;
    }
    return APP_INTERFACE_OWNER_PENDING;
}

/* 只复制协调器RAM进度，不额外访问设备。 */
uint8_t AppInterfaceBoardCoordinator_Readback(AppInterfaceBoardCoordinatorReadback *out)
{
    if (out == NULL) { return 0U; }
    (void)memset(out, 0, sizeof(*out));
    out->phase = s_coordinator.phase; out->handover = s_coordinator.handover;
    out->activity = s_coordinator.ticket; out->first_error = s_coordinator.first_error;
    out->resource_generation = s_coordinator.resource_generation;
    out->output_generation = s_coordinator.output.generation;
    out->uart_held = s_coordinator.uart_held; out->motion_held = s_coordinator.motion_held;
    out->output_held = s_coordinator.output_held;
    out->cleanup_required = s_coordinator.owner.cleanup_required;
    out->missing_mask = s_coordinator.missing_mask;
    out->handover_cancel_requested = s_coordinator.handover_cancel_requested;
    out->fault_stop_attempted = s_coordinator.fault_stop_attempted;
    out->fault_stop_result = s_coordinator.fault_stop_result;
    out->last_motion_error = s_coordinator.last_motion_error;
    out->identity_result = s_coordinator.identity_result;
    out->identity_storage_status = (uint32_t)s_coordinator.identity_storage_status;
    out->identity_ready = (uint8_t)(s_coordinator.binding.identity != NULL &&
        s_coordinator.binding.identity->initialized == 1U && s_coordinator.identity_failed == 0U);
    out->identity_requires_local_initialization = (uint8_t)(s_coordinator.native_identity_selected == 1U &&
        s_coordinator.identity_blank_mask == 3U && s_coordinator.identity_failed == 0U && out->identity_ready == 0U);
    out->live_acquired_mask = s_coordinator.snapshot.live_acquired_mask;
    out->cleanup_mask = s_coordinator.snapshot.cleanup_mask;
    out->persisted_obligations = s_coordinator.snapshot.persisted_obligations;
    (void)memcpy(out->resource_phase, s_coordinator.snapshot.resource_phase, sizeof(out->resource_phase));
    out->sensor_facts = s_coordinator.sensor_facts;
    out->sensor_neutral_confirmed = s_coordinator.sensor_neutral_confirmed;
    out->recovery_pending = s_coordinator.recovery_pending;
    out->recovery_phase = s_coordinator.recovery_phase;
    out->recovery_error = s_coordinator.recovery_error;
    out->recovery_started_at_ms = s_coordinator.recovery_started_at_ms;
    out->recovery_deadline_ms = s_coordinator.recovery_deadline_ms;
    out->recovery_motor_observed_at_ms = s_coordinator.recovery_motor_observed_at_ms;
    out->recovery_sensor_session = s_coordinator.recovery_sensor_metadata.session_id;
    out->recovery_sensor_frame_ms = s_coordinator.recovery_sensor_metadata.rx_complete_time_ms;
    out->recovery_output_observed_ms = s_coordinator.recovery_output_fact.observed_at_ms;
    out->recovery_fault_class = s_coordinator.accepted_recovery.fault_class;
    return 1U;
}
