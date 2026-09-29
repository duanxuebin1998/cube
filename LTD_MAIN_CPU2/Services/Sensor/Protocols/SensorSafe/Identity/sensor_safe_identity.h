/*
 * 模块职责：管理 SensorSafe CPU2 会话序号的 FRAM 双副本和预留区间。
 * 分层归属：Identity，协议核心只消费本模块生成的持久化身份结果。
 * 持久化边界：序号必须先可靠提交高水位，再允许放入 HELLO 请求。
 * 失效策略：记录损坏、回退、回绕或写后校验失败时禁止建立安全会话。
 */
#ifndef SENSOR_SAFE_IDENTITY_H_
#define SENSOR_SAFE_IDENTITY_H_

#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

#define SENSOR_SAFE_IDENTITY_SLOT_A_ADDRESS  0x1100UL
#define SENSOR_SAFE_IDENTITY_SLOT_B_ADDRESS  0x1140UL
#define SENSOR_SAFE_IDENTITY_SLOT_SIZE       0x0040UL
#define SENSOR_SAFE_IDENTITY_RECORD_SIZE     24U
#define SENSOR_SAFE_IDENTITY_RESERVATION     256UL

typedef uint8_t (*SensorSafeIdentityReadFn)(uint32_t address,
                                              uint8_t *data,
                                              size_t length);
typedef uint8_t (*SensorSafeIdentityWriteFn)(uint32_t address,
                                               const uint8_t *data,
                                               size_t length);

typedef struct {
    SensorSafeIdentityReadFn read;
    SensorSafeIdentityWriteFn write;
} SensorSafeIdentityOps;

typedef enum {
    SENSOR_SAFE_IDENTITY_OK = 0,
    SENSOR_SAFE_IDENTITY_INVALID_ARGUMENT,
    SENSOR_SAFE_IDENTITY_STORAGE_ERROR,
    SENSOR_SAFE_IDENTITY_RECORD_CONFLICT,
    SENSOR_SAFE_IDENTITY_COUNTER_EXHAUSTED,
    SENSOR_SAFE_IDENTITY_NOT_INITIALIZED
} SensorSafeIdentityResult;

typedef struct {
    SensorSafeIdentityOps ops;
    uint32_t generation;
    uint32_t next_nonce;
    uint32_t reserved_high_water;
    uint8_t initialized;
} SensorSafeIdentityContext;

/*
 * 函数用途：恢复双副本并预留一个新的 SensorSafe 会话序号区间。
 * 调用场景：FRAM 初始化完成后、首次发送 SensorSafe HELLO 之前。
 * 关键约束：重启后跳过上次已预留但未使用的全部序号，禁止重复使用。
 */
SensorSafeIdentityResult SensorSafeIdentity_Initialize(
    SensorSafeIdentityContext *context,
    const SensorSafeIdentityOps *ops);

/*
 * 函数用途：取得一个已经由 FRAM 高水位覆盖的非零 host_nonce。
 * 调用场景：每次实际发送新的 HELLO 请求之前。
 * 关键约束：区间耗尽时先可靠预留下一区间；失败时不返回候选序号。
 */
SensorSafeIdentityResult SensorSafeIdentity_NextHostNonce(
    SensorSafeIdentityContext *context,
    uint32_t *host_nonce);

#ifdef __cplusplus
}
#endif

#endif /* SENSOR_SAFE_IDENTITY_H_ */
