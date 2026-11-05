/*
 * 模块职责：保存“本次上电是否识别成功”的运行态结果，并根据持久化身份解析当前驱动。
 * 数据边界：g_deviceParams保存跨重启身份；s_sensor_detection_result只描述本次上电探测结果。
 * DM4约束：SAFE_SENSOR和旧MULTIPARAM_V4_SENSOR都会迁移为DM4_SENSOR(14)，实际使用
 * 独立安全通信报文格式0x02（V2）由独立服务管理；普通驱动不再包含已退役0x01分支。
 */
#include "sensor_runtime.h"

#include "sensor_driver_registry.h"
#include "system_parameter.h"
#include "conditional_logic.h"

/* 本次上电探测的最终结果；与FRAM保存的历史sensorType相互独立。 */
static uint32_t s_sensor_detection_result = (uint32_t)SENSOR_DEVICE_COMM_TIMEOUT;

/*
 * 函数用途：开始新一轮传感器识别并撤销本次启动的测量授权。
 * 调用场景：上电自动识别或维护流程重新探测之前。
 * 关键约束：只重置运行态结果，不覆盖FRAM中上次持久化的类型和编号。
 */
void SensorRuntime_BeginDetection(void)
{
    /* 探测开始即撤销本次启动的通信授权，避免沿用FRAM中的旧身份直接测量。 */
    s_sensor_detection_result = (uint32_t)SENSOR_DEVICE_COMM_TIMEOUT;
}

/*
 * 函数用途：提交已验证的物理传感器类型和编号，并按需持久化。
 * 调用场景：V4、V3或DSM探测完整成功之后。
 * 关键约束：编号0合法；仅身份变化保存，沿用先发布识别再保存的普通策略；拒绝或归还失败返回错误。
 */
uint32_t SensorRuntime_CommitIdentity(uint32_t sensor_type, uint32_t sensor_id)
{
    SafetyOutputAccessLease mutation = DeviceParams_BeginMutation();
    uint8_t identity_changed;
    uint32_t save_result = (uint32_t)NO_ERROR;

    if (mutation.result != SAFETY_OUTPUT_ACCESS_GRANTED) {
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    /* 类型一致时才继续读ID，保留身份变化检测的短路顺序。 */
    identity_changed =(
        (((
             (g_deviceParams.sensorType != sensor_type)) ? 1 : ((
             (g_deviceParams.sensorID != sensor_id)) ? 1 : 0))) != 0) ? 1U : 0U;

    g_deviceParams.sensorType = sensor_type;
    g_deviceParams.sensorID = sensor_id;
    /* 先发布内存身份和识别成功状态，再按需持久化；编号0是合法的未初始化编号。 */
    s_sensor_detection_result = (uint32_t)NO_ERROR;
    if (identity_changed != 0U) {
        save_result = DeviceParams_SaveInMutation(mutation);
    }
    if (DeviceParams_EndMutation(mutation) != SAFETY_OUTPUT_ACCESS_RELEASED) {
        s_sensor_detection_result = (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
        return (uint32_t)SYSTEM_CALL_CONDITION_ERROR;
    }
    if (save_result != (uint32_t)NO_ERROR) {
        s_sensor_detection_result = save_result;
        return save_result;
    }
    return (uint32_t)NO_ERROR;
}

/*
 * 函数用途：记录本次识别未成功时的最终结果。
 * 调用场景：候选协议全部失败或收到命令切换时。
 * 关键约束：不改变持久化身份，错误码保持识别层原始语义。
 */
void SensorRuntime_SetDetectionResult(uint32_t result)
{
    s_sensor_detection_result = result;
}

/*
 * 函数用途：判断本次启动是否已有成功识别结果。
 * 调用场景：SensorService和测量入口执行快速门禁。
 * 关键约束：只读内存，不把历史FRAM身份视为本次识别成功。
 */
uint8_t SensorRuntime_IsDetectionValid(void)
{
    return (s_sensor_detection_result == (uint32_t)NO_ERROR) ? 1U : 0U;
}

/*
 * 函数用途：读取本次传感器识别结果码。
 * 调用场景：上层需要保留具体失败原因时。
 * 关键约束：只读内存，不清除也不转换错误码。
 */
uint32_t SensorRuntime_GetDetectionResult(void)
{
    return s_sensor_detection_result;
}

/*
 * 函数用途：按持久化物理身份解析普通业务驱动操作表。
 * 调用场景：所有SensorService业务操作分派之前。
 * 关键约束：DM4类型固定为14；独立报文格式0x02不改变持久化物理类型。
 */
const SensorDriverOps *SensorRuntime_GetDriver(void)
{
    /* DM4普通业务固定走V4；独立报文格式0x02由独立服务负责。 */
    return SensorDriverRegistry_Resolve(g_deviceParams.sensorType);
}


/*
 * 函数用途：把当前驱动类别转换为对外DM4协议模式。
 * 调用场景：串口调试和DM4普通协议状态查询。
 * 关键约束：DSM、V3和未识别驱动统一返回NOT_APPLICABLE。
 */
SensorDm4ProtocolMode SensorRuntime_GetDm4ProtocolMode(void)
{
    if (g_deviceParams.sensorType != (uint32_t)DM4_SENSOR) {
        return SENSOR_DM4_PROTOCOL_NOT_APPLICABLE;
    }

    return SENSOR_DM4_PROTOCOL_V4;
}
