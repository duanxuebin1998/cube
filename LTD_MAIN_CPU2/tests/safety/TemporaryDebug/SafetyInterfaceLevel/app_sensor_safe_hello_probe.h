/*
 * @FilePath     : \CUBE\LTD_MAIN_CPU2\tests\safety\TemporaryDebug\SafetyInterfaceLevel\app_sensor_safe_hello_probe.h
 * @Description  :
 * @Description  :
 * @Description  :
 * @Author       : Aubon
 * @Date         : 2026-11-18 16:52:09
 * @LastEditors  : Duan Xuebin
 * @LastEditTime : 2026-11-26 14:07:39
 * Copyright 2026 Aubon, All Rights Reserved.
 * 2026-11-18 16:52:09
 */
/* 独立Debug握手探测的私有接口；不添加生产端口API，不授予测量或输出资格。 */
#ifndef APP_SENSOR_SAFE_HELLO_PROBE_H_
#define APP_SENSOR_SAFE_HELLO_PROBE_H_

#include "Protocols/SensorSafe/Platform/sensor_safe_uart6.h"
#include "Protocols/SensorSafe/Runtime/sensor_safe_monitor.h"
#include "Protocols/SensorSafe/Core/sensor_safe_frame.h"

#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
/* 显式接管后只允许定长控制诊断；只有V6.32通信探测允许功能2 START。 */
enum {
    SENSOR_SAFE_SSC1_PROBE_WIRE_VERSION = SENSOR_SAFE_SSC1_WIRE_VERSION,
    SENSOR_SAFE_PROBE_PADDING_SIZE = 50U,
    /* 仅台架捕获额外字节，按9600/8N1向上取整。 */
    SENSOR_SAFE_PROBE_PADDING_WIRE_MS = (SENSOR_SAFE_PROBE_PADDING_SIZE * 10000U + 9599U) / 9600U
};
SensorSafeResult SensorSafeUart6_ActivateHelloProbe(const SensorSafeProfileKey *profile_key, uint8_t allow_start);
/* 台架在START应答后消费原接收队列；不给字节赋予帧或采样资格。 */
SensorSafeResult SensorSafeUart6_TakeHelloProbeByte(uint8_t *byte, uint64_t *captured_at_ms);
/* 功能2探测结束后只接收STOP应答，应答校验通过后再观察静默。 */
SensorSafeResult SensorSafeUart6_BeginHelloProbeStop(void);
SensorSafeResult SensorSafeUart6_ObserveHelloProbeStopSilence(void);
SensorSafeResult SensorSafeUart6_SendHelloProbeControl(const uint8_t *frame, size_t frame_len);
SensorSafeResult SensorSafeUart6_DeactivateHelloProbe(uint64_t absolute_deadline_ms);

/* 以真实线上字节数发布已校验的候选快报，保留同一快照的原时间戳。 */
SensorSafeResult SensorSafeMonitor_PublishSsc1Bench(
    SensorSafeMonitorContext *context, const SensorSafeRuntimeReport *frame,
    uint64_t rx_sof_time_ms, uint64_t rx_complete_time_ms, uint64_t now_ms,
    size_t wire_bytes);
#endif

#endif /* APP_SENSOR_SAFE_HELLO_PROBE_H_ */
