/* 仅板级普通准入最终交回，不默认权威或编解码器。 */
#ifndef APP_INTERFACE_BOARD_OWNER_GATE_H_
#define APP_INTERFACE_BOARD_OWNER_GATE_H_

#include "app_interface_owner.h"

#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))

#include "app_interface_board_journal.h"
#include "app_interface_board_output.h"
#include "Safety/Internal/Port/safety_output_access_internal.h"
#include "Safety/Internal/Arbiter/safety_fram_internal.h"

typedef struct {
    AppInterfaceOwner *owner;
    AppInterfaceBoardJournal *journal;
    AppInterfaceBoardOutput *output;
    AppInterfaceOwnerHandoverIdentity handover;
    AppInterfaceOwnerTicket activity;
    AppInterfaceBoardJournalView entry_intent;
    uint8_t entry_image[APP_INTERFACE_BOARD_JOURNAL_MAX_BYTES];
    AppInterfaceOwnerReceipt prepared_receipt;
    SafetyEngineeringFinalizeReceipt prepared_proof;
    SafetyEngineeringGateLease output_gate;
    SafetyEngineeringGateLease fram_gate;
    uint64_t last_now_ms;
    uint8_t initialized;
    uint8_t closed;
    uint8_t prepared;
    uint8_t finalized;
    uint8_t fault_locked;
    uint8_t publishing;
} AppInterfaceBoardOwnerGate;

/* 绑定唯一板级门实例且无I/O；缺真实日志/输出拒绝，显式排除RAM模拟owner。 */
AppInterfaceOwnerResult AppInterfaceBoardOwnerGate_Prepare(
    AppInterfaceBoardOwnerGate *context, AppInterfaceOwner *owner,
    AppInterfaceBoardJournal *journal, AppInterfaceBoardOutput *output);

/* 先由Owner_ReserveHandover预约；格式须在ENTRY_INTENT_GATED保留该独立身份。Close核当前启动真实意图，不要求运行票；持久身份只代表交接义务。缺格式/启动/意图在改变两门前返回NOT_READY。 */
AppInterfaceOwnerResult AppInterfaceBoardOwnerGate_Close(
    AppInterfaceBoardOwnerGate *context);
AppInterfaceOwnerResult AppInterfaceBoardOwnerGate_CheckClosed(
    AppInterfaceBoardOwnerGate *context);

/* CLOSED标记前允许失败的准备阶段，实际资源/输出/不可变映像由固定协调器提供。 */
AppInterfaceOwnerResult AppInterfaceBoardOwnerGate_PreparePublication(
    AppInterfaceBoardOwnerGate *context, const AppInterfaceOwnerReceipt *publication);
/* 调用者与AO/owner/Engine的RAM发布共用PRIMASK临界区；allow_ordinary保留独立禁止决定，假值保持关门和债务，不制造恢复。 */
void AppInterfaceBoardOwnerGate_CommitPublication(AppInterfaceBoardOwnerGate *context,
    uint8_t allow_ordinary);
/* 历史单调用重开入口明确不可用。 */
AppInterfaceOwnerResult AppInterfaceBoardOwnerGate_Finalize(
    AppInterfaceBoardOwnerGate *context, const AppInterfaceOwnerTicket *ticket);

#endif
#endif
