/*
 * 模块职责：定义 host-only RESULT_INVALIDATE 完成、owner 推进和结果门关闭的纯值协调边界。
 * 数据边界：输入按值复制；聚合输出只包含 owner 完整后继值和结果门后继值。
 * 集成边界：本候选不属于产品 ABI，不访问 ResultPort、payload seqlock 或任何产品 authority。
 */
#ifndef SAFETY_RESULT_INVALIDATE_CANDIDATE_H_
#define SAFETY_RESULT_INVALIDATE_CANDIDATE_H_

#include <stdint.h>

#include "safety_result_gate_candidate.h"
#include "safety_runtime_owner_candidate.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 两个后继值只能由同一次成功协调成组采用，调用方必须先采用 next_gate，
 * 再采用 owner_advance；本 host-only 纯值接口不提供跨对象原子提交。产品接入前
 * 必须由单一 authority 固化该顺序，并补齐中断或掉电后的恢复策略。
 */
typedef struct {
    SafetyResultGateCandidateState next_gate;
    SafetyRuntimeOwnerCandidateAdvance owner_advance;
} SafetyResultInvalidateCandidateAdvance;

/* 只有前两个结果包含已提交的完整 Advance；其它结果的独立输出保持全零。 */
typedef enum {
    SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OK = 0,
    SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_COMMITTED_FAULT_LOCKED = 1,
    SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_INVALID_ARGUMENT = 2,
    SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_ACTION_INVALID = 3,
    SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_CONTEXT_MISMATCH = 4,
    SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_GATE_INVALID = 5,
    SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_GATE_STATE_INVALID = 6,
    SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_GATE_CLOSE_REJECTED = 7,
    SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_COMPLETION_INVALID_ARGUMENT = 8,
    SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_COMPLETION_STATE_INVALID = 9,
    SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_COMPLETION_TICKET_INVALID = 10,
    SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_COMPLETION_TICKET_MISMATCH = 11,
    SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_COMPLETION_FACT_INVALID = 12,
    SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OWNER_INVALID_ARGUMENT = 13,
    SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OWNER_CONTEXT_INVALID = 14,
    SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OWNER_STATE_INVALID = 15,
    SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OWNER_CONTEXT_MISMATCH = 16,
    SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OWNER_GENERATION_MISMATCH = 17,
    SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OWNER_GENERATION_EXHAUSTED = 18,
    SAFETY_RESULT_INVALIDATE_CANDIDATE_RESULT_OWNER_RUNTIME_ERROR = 19
} SafetyResultInvalidateCandidateResult;

/*
 * 函数用途：把一个规范 RESULT_INVALIDATE 完成事实协调为 owner 和结果门的成组后继值。
 * 调用场景：host-only 端口已取得失效动作成功事实后，由串行 owner 在下一轮动作前调用。
 * 关键约束：六个外部对象必须全部两两独立，重叠在首次内容访问前拒绝并保持对象；
 *           其它失败清零独立输出。票据必须为规范零载荷 RESULT_INVALIDATE；结果门只接受
 *           同上下文 OPEN、INPUT_PENDING、UPDATING 或 CONTEXT_CLOSED。普通 owner 提交采用
 *           CONTEXT_CLOSED，故障锁定提交采用 TRIP/TERMINAL；本函数不接触结果载荷存储。
 *           成功输出只能先采用 next_gate、后采用 owner_advance；产品不得直接接入，
 *           直至单一 authority、原子采用和异常恢复边界已经实现并取得验证证据。
 */
SafetyResultInvalidateCandidateResult SafetyResultInvalidateCandidate_Apply(
    const SafetyRuntimeOwnerCandidateContext *expected_owner_context,
    uint64_t expected_runtime_generation,
    const SafetyRuntimeOwnerCandidateState *current_owner,
    const SafetyRuntimeOwnerCandidateActionTicket *action_ticket,
    const SafetyRuntimeOwnerCandidateCompletionFact *completion_fact,
    const SafetyResultGateCandidateState *current_gate,
    SafetyResultInvalidateCandidateAdvance *out_advance);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_RESULT_INVALIDATE_CANDIDATE_H_ */
