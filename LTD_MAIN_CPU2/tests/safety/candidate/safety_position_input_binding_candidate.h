/*
 * 模块职责：定义复合安全输入与位置坐标候选之间的纯值绑定接口。
 * 数据边界：只绑定同一快照中的 raw、generation 和 receipt，不选择位置源或解释工程单位。
 * 集成边界：本接口仅用于主机候选验证，不属于产品 Public ABI，不构造运行态输入或发布结果。
 */
#ifndef SAFETY_POSITION_INPUT_BINDING_CANDIDATE_H_
#define SAFETY_POSITION_INPUT_BINDING_CANDIDATE_H_

#include <stdbool.h>

#include "safety_input_snapshot_internal.h"
#include "safety_position_coordinate_candidate.h"

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 函数用途：把坐标 raw 样本与同一份已校验复合输入绑定后执行坐标换算。
 * 调用场景：主机验证输入采集值与固定坐标合同之间不存在交叉拼接。
 * 关键约束：raw、generation 和 receipt 必须逐值相等；四个对象任意重叠时在首次内容读写前拒绝且对象不变；其它失败清零独立输出。
 */
SafetyPositionCoordinateCandidateResult
SafetyPositionInputBindingCandidate_BindAndConvert(
    const SafetyInputSnapshot *snapshot,
    const SafetyPositionCoordinateCandidate *contract,
    const SafetyPositionCoordinateCandidateRawSample *raw_sample,
    SafetyPositionCoordinateCandidateValue *out_value);

/*
 * 函数用途：复核一个已换算工程值是否仍绑定指定快照中的位置三元组和坐标合同。
 * 调用场景：主机复制、交叉混配和故障注入验证。
 * 关键约束：三个输入对象任意重叠时直接拒绝；true 不证明位置源、工程单位或产品发布权限已经获批。
 */
bool SafetyPositionInputBindingCandidate_ValueMatchesSnapshot(
    const SafetyInputSnapshot *snapshot,
    const SafetyPositionCoordinateCandidate *contract,
    const SafetyPositionCoordinateCandidateValue *value);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_POSITION_INPUT_BINDING_CANDIDATE_H_ */
