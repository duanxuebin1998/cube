/*
 * 模块职责：把候选运行入口、owner、完成构造、结果绑定、结果端口、连续结果更新和结果失效分类为继续或独立硬故障交接。
 * 数据边界：输入、输出均为纯值，不接收运行状态、上下文、Advance 或结果门对象。
 * 集成边界：本接口只提供主机候选分类，不证明产品已经执行交接义务或安全动作。
 */
#ifndef SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_H_
#define SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_H_

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 固定布局只用于同一构建内的主机候选纯值。 */
#define SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DECISION_SIZE 20UL

/* 零值路线必须失败关闭；另外两条路线只允许消费已定义的提交结果。 */
typedef enum {
    SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_HANDOFF_REQUIRED = 0,
    SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_NORMAL,
    SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_ROUTE_CONTINUE_COMMITTED_FAULT_LOCKED
} SafetyRuntimeFaultHandoffCandidateRoute;

/* 成功没有失败域；交接决策保留产生非提交结果的边界。 */
typedef enum {
    SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_NONE = 0,
    SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_INGRESS,
    SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_OWNER,
    SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_COMPLETION,
    SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_BINDING,
    SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_PORT,
    SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_UPDATE_PUBLISH,
    SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_DOMAIN_RESULT_INVALIDATE
} SafetyRuntimeFaultHandoffCandidateDomain;

/* 已定义非提交值与超出当前枚举域的未知值必须保持可区分。 */
typedef enum {
    SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_NONE = 0,
    SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_DEFINED_NONCOMMITTED,
    SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_FAILURE_UNKNOWN
} SafetyRuntimeFaultHandoffCandidateFailureClass;

/* 独立交接必须同步承担的四项义务；该掩码不表示义务已经执行。 */
#define SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_OBLIGATION_RUNTIME_TRIP \
    UINT32_C(0x00000001)
#define SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_OBLIGATION_RESULT_VISIBILITY_CLOSE \
    UINT32_C(0x00000002)
#define SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_OBLIGATION_MOTION_HARD_INHIBIT \
    UINT32_C(0x00000004)
#define SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_OBLIGATION_WATCHDOG_FEED_BLOCK \
    UINT32_C(0x00000008)
#define SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_REQUIRED_OBLIGATIONS_ALL \
    (SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_OBLIGATION_RUNTIME_TRIP | \
     SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_OBLIGATION_RESULT_VISIBILITY_CLOSE | \
     SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_OBLIGATION_MOTION_HARD_INHIBIT | \
     SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_OBLIGATION_WATCHDOG_FEED_BLOCK)

/* 不包含指针或隐式状态；raw_result 始终原样保留。 */
typedef struct {
    uint32_t route;
    uint32_t domain;
    uint32_t raw_result;
    uint32_t failure_class;
    uint32_t required_obligations;
} SafetyRuntimeFaultHandoffCandidateDecision;

/* 把入口结果纯值分类；函数不执行任何交接义务。 */
SafetyRuntimeFaultHandoffCandidateDecision
SafetyRuntimeFaultHandoffCandidate_RouteIngressResult(uint32_t raw_result);

/* 把 owner 结果纯值分类；函数不读取或推进 owner。 */
SafetyRuntimeFaultHandoffCandidateDecision
SafetyRuntimeFaultHandoffCandidate_RouteOwnerResult(uint32_t raw_result);

/* 把完成构造结果纯值分类；只有 OK 可以继续消费完成事件。 */
SafetyRuntimeFaultHandoffCandidateDecision
SafetyRuntimeFaultHandoffCandidate_RouteCompletionResult(uint32_t raw_result);

/* 把结果绑定准备结果纯值分类；只有 PREPARED_OK 可以交给结果端口候选。 */
SafetyRuntimeFaultHandoffCandidateDecision
SafetyRuntimeFaultHandoffCandidate_RouteResultBindingResult(
    uint32_t raw_result);

/* 把结果端口组合结果分类；只有 OK 或已提交故障锁定可以继续消费聚合输出。 */
SafetyRuntimeFaultHandoffCandidateDecision
SafetyRuntimeFaultHandoffCandidate_RouteResultPortResult(uint32_t raw_result);

/* 把连续结果更新协调器结果分类；只有 OK 或已提交故障锁定可以继续采用聚合输出。 */
SafetyRuntimeFaultHandoffCandidateDecision
SafetyRuntimeFaultHandoffCandidate_RouteResultUpdatePublishResult(
    uint32_t raw_result);

/* 把结果失效协调器结果分类；只有 OK 或已提交故障锁定可以继续采用成组后继值。 */
SafetyRuntimeFaultHandoffCandidateDecision
SafetyRuntimeFaultHandoffCandidate_RouteResultInvalidateResult(
    uint32_t raw_result);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_RUNTIME_FAULT_HANDOFF_CANDIDATE_H_ */
