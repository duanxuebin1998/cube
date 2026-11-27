/*
 * 模块职责：声明 SensorSafe 控制帧、运行帧和固定控制负载的逐字段编解码接口。
 * 生命周期：解码结果中的载荷指针只在调用方原始接收缓冲区保持有效期间使用。
 */
#ifndef SENSOR_SAFE_FRAME_H_
#define SENSOR_SAFE_FRAME_H_

#include "Core/sensor_safe_types.h"

#define SENSOR_SAFE_SSC1_HELLO_RSP_PAYLOAD_LEN 12U

/* 解码明确按 SSC1 配置的 HELLO 应答，公共身份字段与旧版共用。 */
SensorSafeResult SensorSafeFrame_DecodeSsc1HelloResponsePayload(
    const uint8_t *buffer, size_t payload_len, SensorSafeHelloResponse *payload);

#ifdef __cplusplus
extern "C" {
#endif

/*
 * 函数用途：从同步头后的长度字段读取候选整帧长度。
 * 调用场景：接收器积累到至少四字节后，用于决定还需等待多少字节。
 * 关键约束：这里只校验同步头、帧类型和长度范围；线格式版本由完整解码接口校验。
 */
SensorSafeResult SensorSafeFrame_PeekLength(const uint8_t *buffer,
                                                size_t available_len,
                                                uint8_t *frame_len);

/*
 * 函数用途：把已校验的控制字段编码为完整 SensorSafe 控制帧。
 * 调用场景：客户端发送 HELLO、START、STOP 请求或传感器端生成响应时。
 * 关键约束：命令负载长度必须精确匹配协议表，CRC 只覆盖 frame_type 至负载末字节。
 */
SensorSafeResult SensorSafeFrame_EncodeControl(const SensorSafeControlFields *fields,
                                                   uint8_t *buffer,
                                                   size_t buffer_size,
                                                   size_t *encoded_len);

/*
 * 函数用途：完整校验并解码一个 SensorSafe 控制帧。
 * 调用场景：控制请求或响应以完整候选帧交付协议层后调用。
 * 关键约束：长度、版本、保留位、CRC 和固定负载任一失败均不得发布解码结果。
 */
SensorSafeResult SensorSafeFrame_DecodeControl(const uint8_t *buffer,
                                                   size_t frame_len,
                                                   SensorSafeControlFrame *frame);

/* 已显式绑定的SSC1端点使用固定0x03格式，不从收到的帧推测协议版本。 */
SensorSafeResult SensorSafeFrame_EncodeSsc1Control(const SensorSafeControlFields *fields,
    uint8_t *buffer, size_t buffer_size, size_t *encoded_len);
SensorSafeResult SensorSafeFrame_DecodeSsc1Control(const uint8_t *buffer,
    size_t frame_len, SensorSafeControlFrame *frame);

/*
 * 函数用途：把公共运行字段和固定 Profile 载荷编码为完整运行帧。
 * 调用场景：传感器端完成同一采样快照后生成周期快报时。
 * 关键约束：调用方先完成 Profile 业务校验；本接口只接受合法公共字段和受限长度载荷。
 */
SensorSafeResult SensorSafeFrame_EncodeRuntimeReport(const SensorSafeRuntimeReportFields *fields,
                                                  uint8_t *buffer,
                                                  size_t buffer_size,
                                                  size_t *encoded_len);

/*
 * 函数用途：完整校验并解码 SensorSafe 运行帧的公共头与原始 Profile 载荷视图。
 * 调用场景：服务层收到完整周期快报后、查找 Profile 契约之前调用。
 * 关键约束：只通过公共线格式门禁；业务字段、必需位和生产准入仍由 Profile 层验证。
 */
SensorSafeResult SensorSafeFrame_DecodeRuntimeReport(const uint8_t *buffer,
                                                  size_t frame_len,
                                                  SensorSafeRuntimeReport *frame);

/* 校验SSC1完整快报的原始CRC和公共字段；业务字段和会话仍由上层核对。 */
SensorSafeResult SensorSafeFrame_DecodeSsc1Runtime(const uint8_t *buffer,
    size_t frame_len, SensorSafeRuntimeReport *frame);

/*
 * 函数用途：编码 HELLO 请求的固定负载。
 * 调用场景：客户端取得已持久化的非零 host_nonce 后构造新会话请求。
 * 关键约束：请求能力保留位必须为零，host_nonce 不得为零或在失败后复用。
 */
SensorSafeResult SensorSafeFrame_EncodeHelloRequestPayload(
    const SensorSafeHelloRequest *payload,
    uint8_t buffer[SENSOR_SAFE_HELLO_REQ_PAYLOAD_LEN]);

/*
 * 函数用途：解码并校验 HELLO 请求的固定负载。
 * 调用场景：传感器端完整验收控制帧后提取会话请求参数。
 * 关键约束：长度、负载版本、非零 host_nonce 和能力保留位必须全部通过。
 */
SensorSafeResult SensorSafeFrame_DecodeHelloRequestPayload(
    const uint8_t *buffer,
    size_t payload_len,
    SensorSafeHelloRequest *payload);

/*
 * 函数用途：编码 HELLO 成功响应的固定身份与会话负载。
 * 调用场景：传感器端完成身份、目录和会话建立后生成成功响应。
 * 关键约束：会话号与传感器身份必须非零，目录条目数必须与目录摘要对应。
 */
SensorSafeResult SensorSafeFrame_EncodeHelloResponsePayload(
    const SensorSafeHelloResponse *payload,
    uint8_t buffer[SENSOR_SAFE_HELLO_RSP_PAYLOAD_LEN]);

/*
 * 函数用途：解码并校验 HELLO 成功响应的固定负载。
 * 调用场景：客户端匹配 HELLO 控制响应后、建立端点会话之前调用。
 * 关键约束：长度、负载版本、会话、身份和目录信息任一非法都不得建立会话。
 */
SensorSafeResult SensorSafeFrame_DecodeHelloResponsePayload(
    const uint8_t *buffer,
    size_t payload_len,
    SensorSafeHelloResponse *payload);

/*
 * 函数用途：编码 START_STREAM 请求或成功响应的 Profile 契约负载。
 * 调用场景：客户端申请唯一活动流，或传感器端逐字段回显已接受契约时。
 * 关键约束：Profile 四元组和两个摘要必须由同一冻结契约产生，不允许隐式替换。
 */
SensorSafeResult SensorSafeFrame_EncodeStartPayload(
    const SensorSafeStartPayload *payload,
    uint8_t buffer[SENSOR_SAFE_START_PAYLOAD_LEN]);

/*
 * 函数用途：解码并校验 START_STREAM 固定 Profile 契约负载。
 * 调用场景：请求端或响应端完成控制帧校验后提取 START 语义。
 * 关键约束：负载版本和 Profile 标识必须非零；摘要一致性由调用方结合注册表继续核对。
 */
SensorSafeResult SensorSafeFrame_DecodeStartPayload(const uint8_t *buffer,
                                                        size_t payload_len,
                                                        SensorSafeStartPayload *payload);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_SAFE_FRAME_H_ */
