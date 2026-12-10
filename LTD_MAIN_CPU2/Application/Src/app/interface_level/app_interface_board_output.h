/* 只供独立Debug目标使用的实际输出后端。 */
#ifndef APP_INTERFACE_BOARD_OUTPUT_H_
#define APP_INTERFACE_BOARD_OUTPUT_H_

#include "app_interface_output_port.h"

#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
#include "app_interface_owner.h"
#include "AoOutput/ao_output.h"

/* 沿用ao_output.c/TIM4的250ms通信周期和AD5421既有1秒硬件保护。 */
#define APP_INTERFACE_BOARD_AO_COMMUNICATION_PERIOD_MS UINT32_C(250)
#define APP_INTERFACE_BOARD_AO_PROTECTION_TIMEOUT_MS UINT32_C(1000)

typedef struct {
    uint64_t protection_epoch_ms;
    uint64_t sequence;
    uint64_t due_at_ms;
    uint64_t deadline_ms;
    uint64_t last_completed_at_ms;
    uint32_t first_error;
    uint32_t latched_error;
    uint16_t control_register;
    uint16_t fault_register;
    uint32_t fault_flags;
    uint8_t armed;
    uint8_t in_flight;
    uint8_t fault_latched;
    uint8_t recovery_eligible;
    uint8_t handed_off;
} AppInterfaceBoardAoMaintenanceReadback;

typedef struct {
    AppInterfaceEngineeringActivity activity;
    AoOutputEngineeringMaintenanceReceipt ordinary;
    uint64_t issued_at_ms;
    uint64_t deadline_ms;
    uint32_t output_generation;
    uint8_t requires_maintenance;
} AppInterfaceBoardOrdinaryHandoffToken;

/* 安装资格与端子实测分开；原生回执只将显式投运资格绑定到新完整AD5421诊断，不虚构实际电流。 */
typedef struct {
    const void *owner;
    uint32_t qualification_generation;
    uint32_t activity_generation;
    uint32_t action_id;
    uint64_t captured_at_ms;
    uint64_t sample_sequence;
    uint32_t confirmed_current_mA_x1000;
    uint8_t terminal_measurement_valid;
    uint8_t output_path_confirmed;
} AppInterfaceBoardAoPathFact;

typedef struct {
    AppInterfaceEngineeringClockFn Clock;
    void *clock_context;
    /* 纯RAM持有权查询，不递归调用完整Owner_Check/ReadFacts。 */
    AppInterfaceEngineeringPortResult (*CheckActivity)(void *context,
        const AppInterfaceEngineeringActivity *activity);
    AppInterfaceEngineeringPortResult (*CheckContainment)(void *context,
        const AppInterfaceEngineeringActivity *activity);
    void *activity_context;
    /* 外部路径/实测回调可选；仅显式批准原生AD5421诊断安装路线时允许NULL。 */
    AppInterfaceEngineeringPortResult (*ReadAoPath)(void *context,
        const AppInterfaceEngineeringActivity *activity, uint32_t action_id,
        AppInterfaceBoardAoPathFact *out_fact);
    void *qualification_context;
    const void *qualification_owner;
    uint32_t qualification_generation;
    /* 不默认批准；零值保持原生诊断路线不可用。 */
    uint8_t ad5421_diagnostic_path_qualified;
    uint32_t maximum_feedback_age_ms;
    /* 协调器装配时零值复用原Relay服务工程稳定阈值；显式值和四路反馈资格保持独立。 */
    uint32_t relay_stable_ms;
    uint32_t io_budget_ms;
    /* 零值选既有250ms周期；I/O预算仍用io_budget_ms，周期加预算必须小于1秒保护。 */
    uint32_t ao_maintenance_period_ms;
    uint8_t four_relay_feedbacks_qualified;
} AppInterfaceBoardOutputConfig;

typedef struct {
    AppInterfaceEngineeringActivity activity;
    uint64_t request_nonce;
    uint64_t observed_at_ms;
    uint64_t relay_matching_since_ms;
    uint32_t output_generation;
    uint8_t confirmed;
} AppInterfaceBoardRecoveryOutputFact;

typedef struct {
    AppInterfaceBoardOutputConfig config;
    AppInterfaceOutputPortOps original_ops;
    void *original_context;
    AppInterfaceEngineeringActivity activity;
    AppInterfaceOutputAuthority authority;
    SafetyRuntimeAction action;
    SafetyOutputTargets restore_targets;
    AppInterfaceOutputFact ao_applied;
    AppInterfaceOutputFact relay_applied;
    uint32_t relay_participating_mask;
    uint64_t last_now_ms;
    uint64_t fact_sequence;
    uint64_t next_authority_ticket;
    uint64_t last_path_sequence;
    uint64_t relay_matching_since_ms;
    uint64_t restored_at_ms;
    uint64_t issued_at_ms;
    uint64_t deadline_ms;
    uint32_t generation;
    uint32_t last_raw_error;
    uint32_t restore_action_id;
    uint32_t ao_written_current_mA_x1000;
    uint8_t ao_write_confirmed;
    AppInterfaceBoardAoMaintenanceReadback maintenance;
    uint64_t next_maintenance_sequence;
    uint8_t maintenance_containment;
    uint8_t maintenance_handover;
    uint8_t initialized;
    uint8_t held;
    uint8_t action_present;
    uint8_t relay_matching;
    uint8_t restore_started;
    uint8_t restore_complete;
    uint8_t restore_failed;
    uint8_t ao_was_enabled;
    uint8_t protection_disabled;
    AppInterfaceOwnerHandoverIdentity resource_handover;
    const AppInterfaceOwner *resource_owner;
    AppInterfaceBoardOrdinaryHandoffToken ordinary_handoff;
    uint8_t handover_held;
    uint8_t ordinary_handoff_prepared;
    uint8_t recovery_read_active;
    uint64_t recovery_nonce;
    uint64_t recovery_issued_ms;
    uint64_t recovery_deadline_ms;
    uint64_t recovery_relay_since_ms;
    uint64_t recovery_relay_last_ms;
    uint64_t recovery_ao_diagnostic_ms;
    uint16_t recovery_control_register;
    uint16_t recovery_fault_register;
    uint32_t recovery_fault_flags;
} AppInterfaceBoardOutput;

/* Prepare与Claim只绑定RAM，不发SPI/GPIO事务。 */
AppInterfaceEngineeringPortResult AppInterfaceBoardOutput_Prepare(
    AppInterfaceBoardOutput *context, const AppInterfaceBoardOutputConfig *config);
/* 只按本次已冻结的输出参与范围检查板级资格。 */
uint8_t AppInterfaceBoardOutput_ParticipationQualified(const AppInterfaceBoardOutput *context,
    uint32_t relay_mask, SafetyAoParticipation ao);

AppInterfaceEngineeringPortResult AppInterfaceBoardOutput_Claim(
    AppInterfaceBoardOutput *context, const AppInterfaceEngineeringActivity *activity);
/* 预接受持有权绑定持久意图/关门预约，不是测量活动；仅Owner_Acquire中允许提升。 */
AppInterfaceEngineeringPortResult AppInterfaceBoardOutput_ClaimHandover(
    AppInterfaceBoardOutput *context, AppInterfaceOwner *owner,
    const AppInterfaceOwnerHandoverIdentity *handover);
AppInterfaceEngineeringPortResult AppInterfaceBoardOutput_PromoteHandover(
    AppInterfaceBoardOutput *context, AppInterfaceOwner *owner,
    const AppInterfaceOwnerHandoverIdentity *handover,
    const AppInterfaceOwnerTicket *candidate);
AppInterfaceEngineeringPortResult AppInterfaceBoardOutput_Release(
    AppInterfaceBoardOutput *context, const AppInterfaceEngineeringActivity *activity);

/* 识别实际输出时钟包装器并核对其底层时钟，不执行回调。 */
uint8_t AppInterfaceBoardOutput_UsesClock(const AppInterfaceOutputPortOps *ops,
    const void *provider, AppInterfaceEngineeringClockFn clock);

/* 保留原计划/结果回调，只覆盖实际I/O和输出核权，不新建并行结果库。 */
AppInterfaceEngineeringPortResult AppInterfaceBoardOutput_OverlayIo(
    AppInterfaceBoardOutput *context, const AppInterfaceOutputPortOps *original,
    void *original_context, AppInterfaceOutputPortOps *out_ops);

AppInterfaceEngineeringPortResult AppInterfaceBoardOutput_RestoreOutputs(
    AppInterfaceBoardOutput *context, const AppInterfaceEngineeringActivity *activity,
    const SafetyRuntimeAction *action, const SafetyOutputTargets *targets,
    uint64_t issued_at_ms, uint64_t deadline_ms);
AppInterfaceEngineeringPortResult AppInterfaceBoardOutput_ReadRecoveryDiagnostics(
    AppInterfaceBoardOutput *, const AppInterfaceEngineeringActivity *,
    const SafetyOutputTargets *, AppInterfaceBoardRecoveryOutputFact *);

AppInterfaceEngineeringPortResult AppInterfaceBoardOutput_ResumeRecoveredMaintenance(
    AppInterfaceBoardOutput *, const AppInterfaceEngineeringActivity *, uint64_t nonce,
    uint32_t action_id, uint64_t issued, uint64_t deadline);

AppInterfaceEngineeringPortResult AppInterfaceBoardOutput_ReadRestoreFact(
    AppInterfaceBoardOutput *context, const AppInterfaceEngineeringActivity *activity,
    uint32_t action_id, uint64_t now_ms, uint32_t *out_generation);

/* 仅应用线程调用，每次最多一次有界诊断；未到期/禁用时无I/O返回OK。迟到和诊断失败锁存，不补发追赶、不写DAC。 */
AppInterfaceEngineeringPortResult AppInterfaceBoardOutput_MaintainAo(void *context,
    const AppInterfaceEngineeringActivity *activity, uint64_t now_ms);
AppInterfaceEngineeringPortResult AppInterfaceBoardOutput_MaintainHandoverAo(
    AppInterfaceBoardOutput *context, AppInterfaceOwner *owner,
    const AppInterfaceOwnerHandoverIdentity *handover, uint64_t now_ms);
uint8_t AppInterfaceBoardOutput_ReadMaintenance(const AppInterfaceBoardOutput *context,
    AppInterfaceBoardAoMaintenanceReadback *out_readback);

AppInterfaceEngineeringPortResult AppInterfaceBoardOutput_PrepareOrdinaryHandoff(
    AppInterfaceBoardOutput *context, const AppInterfaceEngineeringActivity *activity,
    uint64_t issued_at_ms, uint64_t deadline_ms,
    AppInterfaceBoardOrdinaryHandoffToken *out_token);
AppInterfaceEngineeringPortResult AppInterfaceBoardOutput_ReadPreparedOrdinaryHandoff(
    AppInterfaceBoardOutput *context, const AppInterfaceEngineeringActivity *activity,
    const AppInterfaceBoardOrdinaryHandoffToken *token);
/* 与普通映像和门共用最终栅栏内无失败RAM发布。 */
void AppInterfaceBoardOutput_CommitPreparedOrdinaryHandoff(
    AppInterfaceBoardOutput *context, const AppInterfaceEngineeringActivity *activity,
    const AppInterfaceBoardOrdinaryHandoffToken *token);

#endif
#endif
