/*
 * 模块职责：把 USART6 单字节接收中断和有界同步发送接入 SensorSafe。
 * 准入边界：Prepare/GetOps 只配置 RAM；实际接管另需生产合同和真实交接资格。
 */
#ifndef SENSOR_SAFE_UART6_H_
#define SENSOR_SAFE_UART6_H_

#include <stdbool.h>
#include "Runtime/sensor_safe_transport.h"
#include "Runtime/sensor_safe_service.h"

#ifdef __cplusplus
extern "C" {
#endif

/* Context anchors are private to the corresponding clock and authority owners. */
typedef struct {
    uint8_t reserved;
} SensorSafeUart6ClockContext;

typedef struct {
    uint8_t reserved;
} SensorSafeUart6AuthorityContext;

typedef uint8_t (*SensorSafeUart6ClockFn)(
    SensorSafeUart6ClockContext *context, uint64_t *now_ms);

/*
 * 资格提供者必须来自实际交接/资源权威，不能由调用方布尔值代替。
 * expected_generation=0 只用于线程态接管；其余调用只复核同一非零代次。
 * 回调须可在 ISR 使用，只核验 RAM，不做 CRC、HAL、阻塞或资格签发。
 */
typedef SensorSafeResult (*SensorSafeUart6AuthorityFn)(
    SensorSafeUart6AuthorityContext *context,
    uint32_t expected_generation, uint32_t *actual_generation);

typedef enum {
    SENSOR_SAFE_UART6_EVENT_NONE = 0,
    SENSOR_SAFE_UART6_EVENT_FRAME,
    SENSOR_SAFE_UART6_EVENT_ERROR
} SensorSafeUart6EventKind;

typedef struct {
    SensorSafeUart6EventKind kind;
    SensorSafeResult result;
    uint32_t generation;
    size_t frame_len;
    uint8_t frame[SENSOR_SAFE_MAX_FRAME_LEN];
    uint64_t rx_sof_time_ms;
    uint64_t rx_complete_time_ms;
    /* 只在同次真实取时成功时为1；失败不得把旧时间当作本次完成时刻。 */
    uint8_t timestamp_valid;
} SensorSafeUart6Event;

/* 一次性绑定同一 ISR-safe 时钟、真实资格提供者和有限 TX 预算，不访问硬件。 */
SensorSafeResult SensorSafeUart6_Prepare(
    SensorSafeUart6ClockFn read_clock, SensorSafeUart6ClockContext *clock_context,
    SensorSafeUart6AuthorityFn authority, SensorSafeUart6AuthorityContext *authority_context,
    uint32_t tx_budget_ms);

/* 返回现有 transport 回调表；不接管 UART6，不启动 RX/TX。 */
SensorSafeResult SensorSafeUart6_GetOps(SensorSafeTransportOps *ops);

/* 读取实际已绑定的同步发送预算，不取得线路权限、不访问外设。 */
SensorSafeResult SensorSafeUart6_GetTxBudget(uint32_t *out_budget_ms);

/* 先核验权威生产合同，再核验真实交接代次；未准入时零 HAL/owner 访问。 */
SensorSafeResult SensorSafeUart6_Activate(const SensorSafeProfileKey *profile_key);

/*
 * 仅在同一真实服务已验收停流、连续静默且本地无候选/错误时关闭自身IT接收并归还owner。
 * 不恢复普通协议；任一失败保留active/故障义务，不能用调用方布尔值代替静默事实。
 */
SensorSafeResult SensorSafeUart6_DeactivateForService(
    const SensorSafeServiceContext *service, uint64_t absolute_deadline_ms);

/* 只报告已接管义务；故障时仍为活动，不授予访问或交接权限。 */
uint8_t SensorSafeUart6_IsActive(void);

#if (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)) || \
    (defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1))
/* 仅在真实交接owner且接收停用时清旧标志并确认帧间空闲；不清活动会话故障。 */
SensorSafeResult SensorSafeUart6_PrepareHandover(
    uint32_t idle_guard_ms, uint32_t budget_ms, uint64_t *now_ms, bool (*cancelled)(void));

/* 线程只读当前接收状态及原帧间保护时间；BUSY留待下轮，不消费字节、不等待、不授发送权。 */
SensorSafeResult SensorSafeUart6_CheckControlIdle(
    uint64_t last_frame_complete_ms, uint64_t now_ms);

#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
/* 显式台架通信接管，复用原所有权和收尾；不改变生产入口或授予测量资格。 */
SensorSafeResult SensorSafeUart6_ActivateCandidate(const SensorSafeProfileKey *profile_key);
#endif

/* 由已装入的测量候选契约确定组帧时限。 */
SensorSafeResult SensorSafeUart6_ActivateCandidateContract(const SensorSafeProfileContract *contract);

/* 读取当前资源状态，不是释放回执，也不授取得/发送/恢复或清债权。 */
typedef struct {
    uint32_t generation;
    uint32_t uart_owner;
    uint32_t hal_gstate;
    uint32_t hal_rxstate;
    uint32_t usart_cr1;
    uint32_t usart_cr3;
    size_t partial_length;
    uint16_t byte_count;
    uint8_t prepared;
    uint8_t active;
    uint8_t rx_armed;
    uint8_t faulted;
    uint8_t event_ready;
    uint8_t observation_valid;
} SensorSafeUart6EngineeringResourceSnapshot;

/* 仅普通线程短临界区读取RAM及CR1/CR3；不消费SR/DR、不取时间、不调HAL、不授票。未准备/硬件失配返回STATE_ERROR且observation_valid为0，观察不可用不能视为资源中立。 */
SensorSafeResult SensorSafeUart6_ReadEngineeringResourceSnapshot(
    SensorSafeUart6EngineeringResourceSnapshot *out_snapshot);
#endif

/*
 * 线程消费ISR字节及原始时间戳，在线程组帧；SOF取首个SOF0字节的接收ISR时刻，
 * complete取同帧最后字节的接收ISR时刻，不用线程时间或反推线上的起始位时刻。
 * 半帧按真实串口线时限失败关闭；取时失效返回STATE_ERROR，供上层锁住服务，
 * 不给ReportReceiveError传入伪造的完成时间。取出错误后端口仍保持故障关闭。
 */
SensorSafeResult SensorSafeUart6_TakeEvent(SensorSafeUart6Event *event);

/* HAL USER CODE 回调仅转交事件；返回 1 表示本端口已消费该回调。 */
uint8_t SensorSafeUart6_OnRxCompleteFromIsr(void);
uint8_t SensorSafeUart6_OnErrorFromIsr(void);
uint8_t SensorSafeUart6_OnAbortCompleteFromIsr(void);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_SAFE_UART6_H_头文件保护结束。 */
