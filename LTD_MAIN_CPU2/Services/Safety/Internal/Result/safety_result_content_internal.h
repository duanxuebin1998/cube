/*
 * 模块职责：定义界位安全测量结果内容的产品私有纯值合同。
 * 数据边界：对象只冻结一份已校验的复合输入，不解释坐标、不建立稳定性或有效期。
 * 集成边界：本头文件不属于产品 Public ABI，不签发 receipt、permit，也不操作 seqlock 或 result gate。
 */
#ifndef SAFETY_RESULT_CONTENT_INTERNAL_H_
#define SAFETY_RESULT_CONTENT_INTERNAL_H_

#include <stdbool.h>
#include <stdint.h>

#include "../Input/safety_input_snapshot_internal.h"

#ifdef __cplusplus
extern "C" {
#endif

/* 结果内容结构版本。 */
#define SAFETY_RESULT_CONTENT_SCHEMA_VERSION 2UL
/* Schema 2 固定包含 24 字节外层头和 240 字节复合输入。 */
#define SAFETY_RESULT_CONTENT_STRUCT_SIZE 264UL
/* 普通关闭门代次的最后可用值；更大值保留给终止关闭或无效输入。 */
#define SAFETY_RESULT_CLOSED_GATE_EPOCH_MAX_NORMAL (UINT32_MAX - 2UL)

/* 构造结果；成功不表示结果稳定、有效或已获准发布。 */
typedef enum {
    SAFETY_RESULT_CONTENT_RESULT_OK = 0,
    SAFETY_RESULT_CONTENT_RESULT_INVALID_ARGUMENT,
    SAFETY_RESULT_CONTENT_RESULT_SOURCE_INVALID
} SafetyResultContentResult;

/*
 * 结果内容完整保留来源复合输入和生成时的关闭门代次，避免跨关闭边沿重放。
 * content_crc32c 只检测随机损坏，不构成权限、身份认证或发布授权。
 */
typedef struct {
    uint32_t schema_version;
    uint32_t struct_size;
    uint32_t content_crc32c;
    uint32_t content_crc32c_inverse;
    uint32_t closed_gate_epoch;
    uint32_t reserved_zero;
    SafetyInputSnapshot source_input;
} SafetyResultContent;

/*
 * 函数用途：把一份已校验复合输入和当前关闭门代次冻结为结果内容。
 * 调用场景：产品私有结果链和复用同一实现的主机候选验证。
 * 关键约束：非空输出在失败时清零；先复制并校验局部副本，再一次发布完整对象。
 *           关闭门代次必须是普通非零值；不判断稳定样本数、有效期、状态、故障或坐标合同。
 */
SafetyResultContentResult SafetyResultContent_Build(
    const SafetyInputSnapshot *source_input,
    uint32_t closed_gate_epoch,
    SafetyResultContent *out_content);

/*
 * 函数用途：复核结果内容外层封印和内嵌复合输入的完整性。
 * 调用场景：产品私有结果链消费前，以及主机故障注入或对象复制后的纯内容检查。
 * 关键约束：返回 true 只表示内容自洽，不能替代稳定链、gate、seqlock 或正式读取合同。
 */
bool SafetyResultContent_IsValid(const SafetyResultContent *content);

#ifdef __cplusplus
}
#endif

#endif /* SAFETY_RESULT_CONTENT_INTERNAL_H_ */
