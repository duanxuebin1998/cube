/*
 * 模块职责：实现复合安全输入与位置坐标候选的三字段逐值绑定。
 * 数据边界：只消费调用方提供的不可变值对象，不访问参数、位置端口、普通测量或硬件。
 * 权限边界：成功只证明值级绑定和坐标换算自洽，不授予运行、运动或结果发布权限。
 */
#include "safety_position_input_binding_candidate.h"

#include <stddef.h>
#include <string.h>

/*
 * 函数用途：判断两个固定大小对象表示是否存在任意字节重叠。
 * 调用场景：在读取输入或清零输出之前完成对象独立性预检。
 * 关键约束：调用方只传入非空对象；固定遍历对象表示且只比较有效字符地址。
 */
static bool SafetyPositionInputBindingCandidate_ObjectsOverlap(
    const unsigned char *left_object,
    size_t left_size,
    const unsigned char *right_object,
    size_t right_size)
{
    size_t left_index;
    size_t right_index;
    bool overlaps = false;

    for (left_index = 0U; left_index < left_size; left_index++) {
        for (right_index = 0U; right_index < right_size; right_index++) {
            if (&left_object[left_index] == &right_object[right_index]) {
                overlaps = true;
            }
        }
    }

    return overlaps;
}

/* 先于任何内容访问检查换算入口的六种对象对。 */
static bool SafetyPositionInputBindingCandidate_BindObjectsOverlap(
    const SafetyInputSnapshot *snapshot,
    const SafetyPositionCoordinateCandidate *contract,
    const SafetyPositionCoordinateCandidateRawSample *raw_sample,
    const SafetyPositionCoordinateCandidateValue *out_value)
{
    return ((snapshot != NULL) && (contract != NULL) &&
            SafetyPositionInputBindingCandidate_ObjectsOverlap(
                (const unsigned char *)snapshot,
                sizeof(*snapshot),
                (const unsigned char *)contract,
                sizeof(*contract))) ||
           ((snapshot != NULL) && (raw_sample != NULL) &&
            SafetyPositionInputBindingCandidate_ObjectsOverlap(
                (const unsigned char *)snapshot,
                sizeof(*snapshot),
                (const unsigned char *)raw_sample,
                sizeof(*raw_sample))) ||
           ((snapshot != NULL) &&
            SafetyPositionInputBindingCandidate_ObjectsOverlap(
                (const unsigned char *)snapshot,
                sizeof(*snapshot),
                (const unsigned char *)out_value,
                sizeof(*out_value))) ||
           ((contract != NULL) && (raw_sample != NULL) &&
            SafetyPositionInputBindingCandidate_ObjectsOverlap(
                (const unsigned char *)contract,
                sizeof(*contract),
                (const unsigned char *)raw_sample,
                sizeof(*raw_sample))) ||
           ((contract != NULL) &&
            SafetyPositionInputBindingCandidate_ObjectsOverlap(
                (const unsigned char *)contract,
                sizeof(*contract),
                (const unsigned char *)out_value,
                sizeof(*out_value))) ||
           ((raw_sample != NULL) &&
            SafetyPositionInputBindingCandidate_ObjectsOverlap(
                (const unsigned char *)raw_sample,
                sizeof(*raw_sample),
                (const unsigned char *)out_value,
                sizeof(*out_value)));
}

/* 先于任何内容访问检查复核入口的三种对象对。 */
static bool SafetyPositionInputBindingCandidate_MatchObjectsOverlap(
    const SafetyInputSnapshot *snapshot,
    const SafetyPositionCoordinateCandidate *contract,
    const SafetyPositionCoordinateCandidateValue *value)
{
    return SafetyPositionInputBindingCandidate_ObjectsOverlap(
               (const unsigned char *)snapshot,
               sizeof(*snapshot),
               (const unsigned char *)contract,
               sizeof(*contract)) ||
           SafetyPositionInputBindingCandidate_ObjectsOverlap(
               (const unsigned char *)snapshot,
               sizeof(*snapshot),
               (const unsigned char *)value,
               sizeof(*value)) ||
           SafetyPositionInputBindingCandidate_ObjectsOverlap(
               (const unsigned char *)contract,
               sizeof(*contract),
               (const unsigned char *)value,
               sizeof(*value));
}

/* 比较快照与 raw 样本中必须逐值相等的三个位置字段。 */
static bool SafetyPositionInputBindingCandidate_RawMatchesSnapshot(
    const SafetyInputSnapshot *snapshot,
    const SafetyPositionCoordinateCandidateRawSample *raw_sample)
{
    return (raw_sample->position_raw_count ==
            snapshot->position_raw_count) &&
           (raw_sample->position_generation ==
            snapshot->position_generation) &&
           (raw_sample->position_value_receipt_tag ==
            snapshot->position_value_receipt_tag);
}

/* 比较快照与已换算值中必须逐值相等的三个位置字段。 */
static bool SafetyPositionInputBindingCandidate_ValuePositionMatches(
    const SafetyInputSnapshot *snapshot,
    const SafetyPositionCoordinateCandidateValue *value)
{
    return (value->position_raw_count == snapshot->position_raw_count) &&
           (value->position_generation == snapshot->position_generation) &&
           (value->position_value_receipt_tag ==
            snapshot->position_value_receipt_tag);
}

/* 校验同一位置三元组后，复用坐标候选完成唯一一次换算。 */
SafetyPositionCoordinateCandidateResult
SafetyPositionInputBindingCandidate_BindAndConvert(
    const SafetyInputSnapshot *snapshot,
    const SafetyPositionCoordinateCandidate *contract,
    const SafetyPositionCoordinateCandidateRawSample *raw_sample,
    SafetyPositionCoordinateCandidateValue *out_value)
{
    SafetyInputSnapshot snapshot_copy;
    SafetyPositionCoordinateCandidate contract_copy;
    SafetyPositionCoordinateCandidateRawSample raw_sample_copy;
    SafetyPositionCoordinateCandidateValue candidate;
    SafetyPositionCoordinateCandidateResult result;

    if (out_value == NULL) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    if (SafetyPositionInputBindingCandidate_BindObjectsOverlap(
            snapshot, contract, raw_sample, out_value)) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }
    (void)memset(out_value, 0, sizeof(*out_value));
    if ((snapshot == NULL) || (contract == NULL) ||
        (raw_sample == NULL)) {
        return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INVALID_ARGUMENT;
    }

    (void)memcpy(&snapshot_copy, snapshot, sizeof(snapshot_copy));
    (void)memcpy(&contract_copy, contract, sizeof(contract_copy));
    (void)memcpy(&raw_sample_copy, raw_sample, sizeof(raw_sample_copy));
    if (!SafetyInputSnapshot_IsValid(&snapshot_copy)) {
        return
            SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INPUT_SNAPSHOT_INVALID;
    }
    if (!SafetyPositionInputBindingCandidate_RawMatchesSnapshot(
            &snapshot_copy, &raw_sample_copy)) {
        return
            SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_INPUT_POSITION_MISMATCH;
    }

    (void)memset(&candidate, 0, sizeof(candidate));
    result = SafetyPositionCoordinateCandidate_Convert(
        &contract_copy, &raw_sample_copy, &candidate);
    if (result != SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK) {
        return result;
    }

    (void)memcpy(out_value, &candidate, sizeof(*out_value));
    return SAFETY_POSITION_COORDINATE_CANDIDATE_RESULT_OK;
}

/* 完整复核快照和坐标值后，再比较三个位置字段。 */
bool SafetyPositionInputBindingCandidate_ValueMatchesSnapshot(
    const SafetyInputSnapshot *snapshot,
    const SafetyPositionCoordinateCandidate *contract,
    const SafetyPositionCoordinateCandidateValue *value)
{
    SafetyInputSnapshot snapshot_copy;
    SafetyPositionCoordinateCandidate contract_copy;
    SafetyPositionCoordinateCandidateValue value_copy;

    if ((snapshot == NULL) || (contract == NULL) || (value == NULL) ||
        SafetyPositionInputBindingCandidate_MatchObjectsOverlap(
            snapshot, contract, value)) {
        return false;
    }

    (void)memcpy(&snapshot_copy, snapshot, sizeof(snapshot_copy));
    (void)memcpy(&contract_copy, contract, sizeof(contract_copy));
    (void)memcpy(&value_copy, value, sizeof(value_copy));
    return SafetyInputSnapshot_IsValid(&snapshot_copy) &&
           SafetyPositionCoordinateCandidate_ValueMatches(
               &contract_copy, &value_copy) &&
           SafetyPositionInputBindingCandidate_ValuePositionMatches(
               &snapshot_copy, &value_copy);
}
