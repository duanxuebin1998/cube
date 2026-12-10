#include <stdint.h>
#include "hostcommu_modbus.h"
#include "crc.h"
#include "usart.h"
#include "dataanalysis_modbus.h"
#include "stateformodbus.h"
#include "hostcommu.h"
#include <string.h>
#include <ctype.h>
#include "system_parameter.h"
#include "motor_ctrl.h"
#include "AoOutput/ao_output.h"
#include "Relay/relay_alarm_config.h"
#include "cpu2_board.h"
#include "fault_recovery.h"
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
#include "app_main.h"
#include "conditional_logic.h"
#endif

/* 从机地址 */
int_fast32_t SlaveAddress = 1; /* 主板通信地址配置，影响协议寻址或硬件访问。 */
/* 功能码 */
static const int_fast32_t readholdingregisterfuncode = 0x03; /* 读保持寄存器功能码 */
static const int_fast32_t presetmultipleregisterfuncode = 0x10; /* 写多个寄存器功能码 */
/* 异常码 */
/* static const int slavedevicefailure = 0x04; / /从设备故障 */
static const int_fast32_t slavedevicebusy = 0x06; /* 从设备忙 */
/* 现行Modbus地址直接作为数组索引，不再经过内部紧凑地址转换。 */
static uint16_t HoldingRegisterArray[HOLDREGISTER_AMOUNT] = { 0 };
static uint16_t InputRegisterArray[INPUTREGISTER_AMOUNT] = { 0 };
/* 发送区暂存数组 */
static int_fast32_t SlaveTempBuffer[HOSTCOMMU_SENDLENGTH];
/* 接收到的命令包数据暂存变量 */
static int_fast32_t RCV_functioncode = 0; /* 当前正在解析的 Modbus 功能码。 */
static int_fast32_t RCV_startaddress = 0; /* 主板通信地址配置，影响协议寻址或硬件访问。 */
static int_fast32_t RCV_registercnt = 0; /* 当前 Modbus 请求声明的寄存器数量。 */
/* 静态函数 */
static bool JudgeFunctioncode(void);
static bool JudgeStartAddress(void);
static void ReadRegister(bool registertype, int_fast32_t *registervalue); /* 读寄存器 */
static void PresetRegister(bool registertype, int_fast32_t const *registervalue); /* 写寄存器 */
static int_fast32_t Compose03Package(const uint8_t  *revframe, uint8_t  *sendframe);
static int_fast32_t Compose04Package(const uint8_t  *revframe, uint8_t  *sendframe);
static int_fast32_t Compose10Package(uint8_t  const *revframe, uint8_t  *sendframe);
static bool IsPersistentDeviceParamWrite(uint16_t startAddr, uint16_t regCount);
static bool PersistentParamWriteRuntimeAllowed(void);

/**
 * @brief 检查候选寄存器镜像中的编码轮周长是否可以进入CPU2运行态。
 *
 * @note 当前机械资料未定义可靠上下限，本轮只拒绝会破坏位置换算和动态门限的零值。
 */
static bool EncoderCircumferenceCandidateIsValid(const uint16_t *registers)
{
    uint32_t circumference;

    if (registers == NULL) {
        return false;
    }
    circumference =
        ((uint32_t)registers[HOLDREGISTER_DEVICEPARAM_ENCODER_WHEEL_CIRCUMFERENCE_MM] << 16) |
        (uint32_t)registers[(uint32_t)HOLDREGISTER_DEVICEPARAM_ENCODER_WHEEL_CIRCUMFERENCE_MM + 1U];
    return circumference != 0U;
}
/**
 * @brief 接收到的数据包进行地址检查。
 *
 * @param revframe CPU2 主机 Modbus RTU 请求帧只读缓冲区；函数按固定字段位置解析从站地址、功能码、寄存器地址和数据。
 * @param framelen 参与地址或 CRC 校验的完整帧长度，单位字节。
 * @return true 表示请求地址等于本机 SlaveAddress 或为广播地址 0；false 表示请求发往其他从站。
 */
bool SlaveCheckAddress(uint8_t  const *revframe, int_fast32_t framelen) { (void)framelen;
    if (((int32_t)revframe[0] != SlaveAddress) && (revframe[0] != 0U)) {
        return false;
    } else {
        return true;
    }
}

/**
 * @brief 设置 CPU2 主机 Modbus 接收地址匹配值。
 *
 * @param address 准备保存的 CPU2 Modbus 本机地址；后续地址校验同时接受广播地址 0。
 * @note 保存的从站地址用于后续请求帧地址一致性判断。
 */
void SetSlaveaddress(int_fast32_t address) {
	SlaveAddress = address;
#if DEBUG_HOSTCOMMU_MODBUS
    (void)printf("SlaveAddress = %d\n",SlaveAddress);
    #endif
}


/**
 * @brief 只有当前可写参数块触发FRAM保存；命令和AO仿真开关保持非持久化。
 *
 * @param startAddr 起始位置地址。
 * @param regCount 数量。
 * @return true 表示写区间命中至少一个需要保存到 FRAM 的 DeviceParameters 字段；false 表示区间无效，或仅覆盖命令、AO 仿真及清锁存瞬时写槽。
 */
static bool IsPersistentDeviceParamWrite(uint16_t startAddr, uint16_t regCount)
{
    return LtdModbus_HoldingWriteTouchesPersistent(startAddr, regCount);
}

/**
 * @brief 判断CPU2当前运行上下文是否允许写入持久参数。
 *
 * @details 调用场景：FC10地址和值解析完成前的最终权限门禁。
 * @note 关键约束：普通完成态必须无错误；错误态只在自动恢复和命令队列均空闲时放行。
 *
 * @return true 表示CPU2当前运行上下文允许写入持久参数；false 表示CPU2当前运行上下文不允许写入持久参数。
 */
static bool PersistentParamWriteRuntimeAllowed(void)
{
    const DeviceState device_state = g_measurement.device_status.device_state;
    const CommandType current_command = g_measurement.device_status.current_command;
    const CommandType pending_command = (CommandType)g_deviceParams.command;
    const uint32_t error_code = g_measurement.device_status.error_code;
    const bool fault_recovery_active = FaultRecovery_IsActive();

    return DeviceContext_AllowsPersistentParamWrite(
        device_state, current_command, pending_command, error_code,
        fault_recovery_active);
}

/**
 * @brief 判断功能码是否正确。
 *
 * @return true 表示收到的功能码为读保持寄存器、读输入寄存器或写多个保持寄存器，属于当前主机 Modbus 实现支持的集合；false 表示其它功能码。
 */
static bool JudgeFunctioncode(void) {
    static const int_fast32_t readinputregisterfuncode = 0x04; /* 读输入寄存器功能码 */
	if ((RCV_functioncode != readholdingregisterfuncode) && (RCV_functioncode != readinputregisterfuncode)
			&& (RCV_functioncode != presetmultipleregisterfuncode)) {
		return false;
	} else {
		return true;
	}
}
/**
 * @brief 按标准Modbus数量限制和当前直接地址数组边界验证请求。
 *
 * @return true 表示当前功能码的寄存器数量未超 Modbus 上限，且完整区间位于对应输入、保持或可写保持寄存器范围；false 表示功能码不匹配、数量非法、区间越界或 FC10 包含不可写地址。
 */
static bool JudgeStartAddress(void) {
    uint16_t start;
    uint16_t count;

    if ((RCV_startaddress < 0) || (RCV_registercnt <= 0)) {
        return false;
    }
    start = (uint16_t)RCV_startaddress;
    count = (uint16_t)RCV_registercnt;
    if (RCV_functioncode == (int32_t)FUNCTIONCODE_READ_INPUTREGISTER) {
        return (count <= LTD_MODBUS_MAX_READ_REGISTERS) &&
               LtdModbus_RangeWithin(start, count, INPUTREGISTER_AMOUNT);
    }
    if (RCV_functioncode == (int32_t)FUNCTIONCODE_READ_HOLDREGISTER) {
        return (count <= LTD_MODBUS_MAX_READ_REGISTERS) &&
               LtdModbus_RangeWithin(start, count, HOLDREGISTER_AMOUNT);
    }
    if (RCV_functioncode == (int32_t)FUNCTIONCODE_WRITE_MULREGISTER) {
        return (count <= LTD_MODBUS_MAX_WRITE_REGISTERS) &&
               LtdModbus_HoldingWriteRangeIsValid(start, count);
    }
    return false;
}
/**
 * @brief 按当前请求起始地址和数量，从输入或保持寄存器镜像复制连续值到输出数组。
 *
 * @param registertype 寄存器区选择标志；true 读取输入寄存器镜像，false 读取保持寄存器镜像。
 * @param registervalue 连续寄存器值输出数组，容量至少为 RCV_registercnt 个 int 元素。
 * @note registertype 为 true 时读取输入寄存器，为 false 时读取保持寄存器；调用前必须已经校验 RCV_startaddress、RCV_registercnt
 *       及输出数组容量。
 */
static void ReadRegister(bool registertype, int_fast32_t *registervalue) {
    const uint16_t *registers = registertype ? InputRegisterArray : HoldingRegisterArray;
    int_fast32_t local_index;

    for (local_index = 0; local_index < RCV_registercnt; local_index++) {
        registervalue[local_index] = (int_fast32_t)registers[RCV_startaddress + local_index];
    }
}

/**
 * @brief 检查功能码，若错误则组织违法功能码响应包。
 *
 * @param sendframe CPU2 主机 Modbus RTU 响应输出缓冲区；函数按请求功能码写入从站地址、功能码、数据或异常字段，CRC 由统一流程追加。
 * @param framelength 用于返回已构造 Modbus 响应帧的有效长度，单位字节。
 * @return true 表示功能码为当前支持的 FC03、FC04 或 FC10，可继续正常处理；false 表示功能码非法，函数已构造异常功能码响应头并写回 framelength=3。
 */
bool FunctionCheckIllPack(uint8_t  *sendframe, int_fast32_t *framelength) {
    static const int_fast32_t illegalfunction = 0x01; /* 非法功能 */
	if (JudgeFunctioncode() == false) {
		sendframe[0] = (uint8_t)SlaveAddress;
		sendframe[1] = (uint8_t)(0x80U + (uint32_t)RCV_functioncode);
		sendframe[2] = (uint8_t)illegalfunction;
		*framelength = 3;
		return false;
	} else {
		return true;
	}
}
/**
 * @brief 检查数据起始地址和寄存器数量,若错误则组织违法数据响应包。
 *
 * @param sendframe CPU2 主机 Modbus RTU 响应输出缓冲区；函数按请求功能码写入从站地址、功能码、数据或异常字段，CRC 由统一流程追加。
 * @param framelength 用于返回已构造 Modbus 响应帧的有效长度，单位字节。
 * @return true 表示起始地址和寄存器数量合法，可继续访问；false 表示请求区间非法，函数已构造非法数据地址异常响应头并写回 framelength=3。
 */
bool IllegalDataAddressPack(uint8_t  *sendframe, int_fast32_t *framelength) {
    static const int_fast32_t illegaldataaddress = 0x02; /* 非法数据地址 */
	if (JudgeStartAddress() == false) {
		sendframe[0] = (uint8_t)SlaveAddress;
		sendframe[1] = (uint8_t)(0x80U + (uint32_t)RCV_functioncode);
		sendframe[2] = (uint8_t)illegaldataaddress;
		*framelength = 3;
		return false;
	} else {
		return true;
	}
}

/**
 * @brief 更新功能码\起始地址\寄存器数量。
 *
 * @param funccode 本次 Modbus 请求的功能码。
 * @param startadd 本次 Modbus 访问的起始寄存器地址。
 * @param registercnt 本次连续访问的寄存器数量。
 */
void UpdateRcvPara(int_fast32_t funccode, int_fast32_t startadd, int_fast32_t registercnt) {
	RCV_functioncode = funccode;
	RCV_startaddress = startadd;
	RCV_registercnt = registercnt;
#if DEBUG_HOSTCOMMU
    (void)printf("功能码\t0x%02x\r\n",RCV_functioncode);
    (void)printf("起始地址\t0x%02x\r\n",RCV_startaddress);
    (void)printf("寄存器数量\t%d\r\n",RCV_registercnt);
    #endif
}

/**
 * @brief 处理03功能码命令包 并组织响应包。
 *
 * @param revframe CPU2 主机 Modbus RTU 请求帧只读缓冲区；函数按固定字段位置解析从站地址、功能码、寄存器地址和数据。
 * @param sendframe CPU2 主机 Modbus RTU 响应输出缓冲区；函数按请求功能码写入从站地址、功能码、数据或异常字段，CRC 由统一流程追加。
 * @return 返回 CPU2 FC03 响应帧总长度，单位字节；请求非法时返回已构造异常帧的长度。
 */
int_fast32_t Response03Process(const uint8_t  *revframe, uint8_t  *sendframe) {
	int_fast32_t length;
	if (DeviceParams_IsHostParameterAccessBlocked()) {
		sendframe[0] = (uint8_t)SlaveAddress;
		sendframe[1] = (uint8_t)((uint32_t)readholdingregisterfuncode | 0x80U);
		sendframe[2] = (uint8_t)slavedevicebusy;
		return 3;
	}
	/* 重置保持寄存器 */
	WriteDeviceParamsToHoldingRegisters(HoldingRegisterArray);
	/* 组包 */
	length = Compose03Package(revframe, sendframe);
	return length;
}

/**
 * @brief 在命令包格式正确的情况下,组织03响应包。
 *
 * @param revframe CPU2 主机 Modbus RTU 请求帧只读缓冲区；函数按固定字段位置解析从站地址、功能码、寄存器地址和数据。
 * @param sendframe CPU2 主机 Modbus RTU 响应输出缓冲区；函数按请求功能码写入从站地址、功能码、数据或异常字段，CRC 由统一流程追加。
 * @return 返回 FC03 响应 PDU 组包长度 3 + 2×寄存器数量，单位字节，尚不包含 CRC16。
 */
static int_fast32_t Compose03Package(const uint8_t  *revframe, uint8_t  *sendframe) {
    /* 统一命令接口保留请求帧参数；本命令使用已解析状态，不读取该指针。 */
    (void)revframe;

	int_fast32_t i;
	int_fast32_t j;
	int_fast32_t sendlength;
	sendframe[0] = (uint8_t)SlaveAddress;
	sendframe[1] = (uint8_t)RCV_functioncode;
	sendframe[2] = (uint8_t)((uint32_t)RCV_registercnt * 2U);
	/* 读保持寄存器 */
	ReadRegister(false, SlaveTempBuffer);
	j = 3;
	for (i = 0; i < RCV_registercnt; i += 1) {
		sendframe[j] = (uint8_t)(((uint32_t)SlaveTempBuffer[i] >> 8U) & 0xFFU);
		sendframe[j + 1] = (uint8_t)((uint32_t)SlaveTempBuffer[i] & 0xFFU);
		j = j + 2;
	}
	sendlength = 3 + (RCV_registercnt * 2);
	return sendlength;
}
/**
 * @brief 处理04功能码命令包 并组织响应包。
 *
 * @param revframe CPU2 主机 Modbus RTU 请求帧只读缓冲区；函数按固定字段位置解析从站地址、功能码、寄存器地址和数据。
 * @param sendframe CPU2 主机 Modbus RTU 响应输出缓冲区；函数按请求功能码写入从站地址、功能码、数据或异常字段，CRC 由统一流程追加。
 * @return 返回 CPU2 FC04 响应帧总长度，单位字节；请求非法时返回已构造异常帧的长度。
 */
int_fast32_t Response04Process(const uint8_t  *revframe, uint8_t  *sendframe) {
	int_fast32_t length;
	/* 重置输入寄存器 */
	write_measurement_result_to_InputRegisters(InputRegisterArray);
	/* 组包 */
	length = Compose04Package(revframe, sendframe);
	return length;
}
/**
 * @brief 在命令包格式正确的情况下,组织04响应包。
 *
 * @param revframe CPU2 主机 Modbus RTU 请求帧只读缓冲区；函数按固定字段位置解析从站地址、功能码、寄存器地址和数据。
 * @param sendframe CPU2 主机 Modbus RTU 响应输出缓冲区；函数按请求功能码写入从站地址、功能码、数据或异常字段，CRC 由统一流程追加。
 * @return 返回 FC04 响应 PDU 组包长度 3 + 2×寄存器数量，单位字节，尚不包含 CRC16。
 */
static int_fast32_t Compose04Package(const uint8_t  *revframe, uint8_t  *sendframe) {
    /* 统一命令接口保留请求帧参数；本命令使用已解析状态，不读取该指针。 */
    (void)revframe;

	int_fast32_t i;
	int_fast32_t j;
	int_fast32_t sendlength;
	sendframe[0] = (uint8_t)SlaveAddress;
	sendframe[1] = (uint8_t)RCV_functioncode;
	sendframe[2] = (uint8_t)((uint32_t)RCV_registercnt * 2U);
	/* 读输入寄存器 */
	ReadRegister(true, SlaveTempBuffer);
	j = 3;
	for (i = 0; i < RCV_registercnt; i += 1) {
		sendframe[j] = (uint8_t)(((uint32_t)SlaveTempBuffer[i] >> 8U) & 0xFFU);
		sendframe[j + 1] = (uint8_t)((uint32_t)SlaveTempBuffer[i] & 0xFFU);
		j = j + 2;
	}
	sendlength = 3 + (RCV_registercnt * 2);
	return sendlength;
}


/*
 * 函数用途：所有已登记FC10出口先确认归还，再返回原成功或异常响应。
 * 调用场景：参数/仿真/清锁存/命令写入以及各级校验拒绝的统一收尾。
 * 关键约束：关门不取消已登记事务；归还失败覆盖ACK为忙，不伪称事务成功，
 *           不声称已经回滚可能完成的CPU2写入；账本故障继续保持关闭。
 */
static int_fast32_t Response10FinishParameterWrite(SafetyOutputAccessLease lease,
                                          uint8_t *sendframe,
                                          int_fast32_t response_length)
{
    const SafetyOutputAccessResult released = DeviceParams_EndMutation(lease);
    if (released != SAFETY_OUTPUT_ACCESS_RELEASED) {
        sendframe[0] = (uint8_t)SlaveAddress;
        sendframe[1] = (uint8_t)((uint32_t)presetmultipleregisterfuncode | 0x80U);
        sendframe[2] = (uint8_t)slavedevicebusy;
        return 3;
    }
    return response_length;
}

/**
 * @brief 功能码 0x10：写多个保持寄存器处理。
 *
 * @param revframe CPU2 主机 Modbus RTU 请求帧只读缓冲区；函数按固定字段位置解析从站地址、功能码、寄存器地址和数据。
 * @param sendframe CPU2 主机 Modbus RTU 响应输出缓冲区；函数按请求功能码写入从站地址、功能码、数据或异常字段，CRC 由统一流程追加。
 * @return 返回待追加 CRC 的响应长度：合法 FC10 ACK 为 6 字节，标准异常响应为 3 字节。
 */
int_fast32_t Response10Process(uint8_t const *revframe, uint8_t *sendframe)
{
    static const int_fast32_t illegaldatavalue = 0x03; /* 非法数据值 */
    DeviceParameters previous_params;
    DeviceParameters candidate_params;
    int_fast32_t length;
    uint16_t startAddr;
    uint16_t regCount;
    uint32_t command_value = 0U;
    uint32_t previous_tank_height;
    uint32_t apply_result;
    uint32_t candidate_simulation_enabled;
    uint32_t candidate_simulation_raw;
    int_fast32_t need_save = 0;
    int_fast32_t persist_write = 0;
    int_fast32_t command_arguments_only = 0;
    CommandType current_command_snapshot;
    CommandType pending_command_snapshot;
    uint8_t repeated_non_interruptible = 0U;
    uint8_t factory_restore_busy = 0U;
    uint8_t candidate_rejection = 0U;
    SafetyOutputAccessLease param_write_lease;

    startAddr = ((uint16_t)revframe[2] << 8) | revframe[3];
    regCount  = ((uint16_t)revframe[4] << 8) | revframe[5];
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
    /* 精确命令16先登记当前安全活动的取消；ACK只表示登记，不表示停稳，也不写普通参数槽。 */
    if (startAddr == HOLDREGISTER_DEVICEPARAM_COMMAND && regCount == REG_STRIDE &&
        revframe[6] == 4U &&
        (((uint32_t)revframe[7] << 24) | ((uint32_t)revframe[8] << 16) |
         ((uint32_t)revframe[9] << 8) | (uint32_t)revframe[10]) == CMD_CANCEL_MEASUREMENT &&
        App_QueueInterfaceLevelCancel() != 0U) {
        sendframe[0] = (uint8_t)SlaveAddress;
        sendframe[1] = (uint8_t)presetmultipleregisterfuncode;
        (void)memcpy(&sendframe[2], &revframe[2], 4U);
        return 6;
    }
#endif
    /* 普通参数访问仍须已开放且不在整体重载中。 */
    if (DeviceParams_IsHostParameterAccessBlocked()) {
        sendframe[0] = (uint8_t)SlaveAddress;
        sendframe[1] = (uint8_t)((uint32_t)presetmultipleregisterfuncode | 0x80U);
        sendframe[2] = (uint8_t)slavedevicebusy;
        return 3;
    }
    /* 其余FC10仍走普通写入准入；命令17及普通参数不能借取消路径越过关门。 */
    param_write_lease = DeviceParams_BeginHostMutation();
    if (param_write_lease.result != SAFETY_OUTPUT_ACCESS_GRANTED) {
        sendframe[0] = (uint8_t)SlaveAddress;
        sendframe[1] = (uint8_t)((uint32_t)presetmultipleregisterfuncode | 0x80U);
        sendframe[2] = (uint8_t)slavedevicebusy;
        return 3;
    }
    if (LtdModbus_RangeContains(startAddr, regCount,
                                (uint16_t)HOLDREGISTER_DEVICEPARAM_COMMAND, REG_STRIDE)) {
        command_value = ((uint32_t)revframe[7] << 24) |
                        ((uint32_t)revframe[8] << 16) |
                        ((uint32_t)revframe[9] << 8) |
                        (uint32_t)revframe[10];
        if ((startAddr != (uint32_t)HOLDREGISTER_DEVICEPARAM_COMMAND) ||
            (regCount != REG_STRIDE) ||
            !LtdModbus_CommandIsImplemented(command_value)) {
            sendframe[0] = (uint8_t)SlaveAddress;
            sendframe[1] = (uint8_t)((uint32_t)presetmultipleregisterfuncode | 0x80U);
            sendframe[2] = (uint8_t)illegaldatavalue;
            return Response10FinishParameterWrite(param_write_lease, sendframe, 3);
        }
    }
    /* 重复不可自中断命令只返回ACK，不得覆盖此前已确认的其他待执行命令。 */
    if ((startAddr == (uint32_t)HOLDREGISTER_DEVICEPARAM_COMMAND) &&
        (regCount == REG_STRIDE)) {
        current_command_snapshot = g_measurement.device_status.current_command;
        if (current_command_snapshot != CMD_NONE) {
            if (command_value == (uint32_t)current_command_snapshot) {
                if (!IsSelfInterruptibleCommand(current_command_snapshot)) {
                    repeated_non_interruptible = 1U;
                }
            }
        }
    }
    if (repeated_non_interruptible != 0U) {
        sendframe[0] = (uint8_t)SlaveAddress;
        sendframe[1] = (uint8_t)presetmultipleregisterfuncode;
        sendframe[2] = revframe[2];
        sendframe[3] = revframe[3];
        sendframe[4] = revframe[4];
        sendframe[5] = revframe[5];
        return Response10FinishParameterWrite(param_write_lease, sendframe, 6);
    }
    persist_write = IsPersistentDeviceParamWrite(startAddr, regCount) ? 1 : 0;
    command_arguments_only =
        LtdModbus_HoldingWriteIsCommandArgumentOnly(startAddr, regCount) ? 1 : 0;
    /* 恢复出厂从命令ACK到整套默认值保存完成期间，七字段写入必须明确返回忙。 */
    if (command_arguments_only != 0) {
        pending_command_snapshot = (CommandType)g_deviceParams.command;
        if (pending_command_snapshot == CMD_RESTORE_FACTORY) {
            factory_restore_busy = 1U;
        } else {
            current_command_snapshot = g_measurement.device_status.current_command;
            if (current_command_snapshot == CMD_RESTORE_FACTORY) {
                factory_restore_busy = 1U;
            } else if (DeviceParams_IsFactoryRestoreInProgress()) {
                factory_restore_busy = 1U;
            } else { /* No action. */ }
        }
    }
    if (factory_restore_busy != 0U) {
        sendframe[0] = (uint8_t)SlaveAddress;
        sendframe[1] = (uint8_t)((uint32_t)presetmultipleregisterfuncode | 0x80U);
        sendframe[2] = (uint8_t)slavedevicebusy;
        return Response10FinishParameterWrite(param_write_lease, sendframe, 3);
    }
    if (((
            (persist_write != 0)) ? ((((
            (((command_arguments_only == 0)) ? ((!PersistentParamWriteRuntimeAllowed()) ? 1 : 0) : 0)) != 0)) ? 1 : 0) : 0)) {
        sendframe[0] = (uint8_t)SlaveAddress;
        sendframe[1] = (uint8_t)((uint32_t)presetmultipleregisterfuncode | 0x80U);
        sendframe[2] = (uint8_t)slavedevicebusy;
        return Response10FinishParameterWrite(param_write_lease, sendframe, 3);
    }
    previous_params = g_deviceParams;
    previous_tank_height = previous_params.tankHeight;

    /* 先发布当前镜像，再叠加主站本次写入。 */
    WriteDeviceParamsToHoldingRegisters(HoldingRegisterArray);
    length = Compose10Package(revframe, sendframe);
    /* 在解析全局镜像前校验新增持久参数；ISR仅比较数据，不打印或移动电机。 */
    {
        uint32_t refresh_enable = ((uint32_t)HoldingRegisterArray[HOLDREGISTER_DEVICEPARAM_LEVEL_REFERENCE_REFRESH_ENABLE] << 16) |
                HoldingRegisterArray[(uint32_t)HOLDREGISTER_DEVICEPARAM_LEVEL_REFERENCE_REFRESH_ENABLE + 1U];
        uint32_t refresh_interval = ((uint32_t)HoldingRegisterArray[HOLDREGISTER_DEVICEPARAM_LEVEL_REFERENCE_REFRESH_INTERVAL_MIN] << 16) |
                HoldingRegisterArray[(uint32_t)HOLDREGISTER_DEVICEPARAM_LEVEL_REFERENCE_REFRESH_INTERVAL_MIN + 1U];
        uint32_t bottom_drop = ((uint32_t)HoldingRegisterArray[HOLDREGISTER_DEVICEPARAM_BOTTOM_WEIGHT_THRESHOLD] << 16) |
                HoldingRegisterArray[(uint32_t)HOLDREGISTER_DEVICEPARAM_BOTTOM_WEIGHT_THRESHOLD + 1U];
        /* 0只表示未配置；拒绝有符号称重差无法表示的值，保留原参数镜像。 */
        if ((refresh_enable > 1U) || (refresh_interval < 60U) || (refresh_interval > 10080U) ||
            (bottom_drop > (uint32_t)INT32_MAX)) {
            candidate_rejection = (uint8_t)illegaldatavalue;
        } else if (!EncoderCircumferenceCandidateIsValid(HoldingRegisterArray)) {
            candidate_rejection = (uint8_t)illegaldatavalue;
        } else { /* No action. */ }
    }
    if (candidate_rejection == 0U) {
        candidate_simulation_raw =
                ((uint32_t)HoldingRegisterArray[HOLDREGISTER_AO_SIMULATION_ENABLE] << 16) |
                (uint32_t)HoldingRegisterArray[(uint32_t)HOLDREGISTER_AO_SIMULATION_ENABLE + 1U];
        if (candidate_simulation_raw > 1U) {
            /* 仿真开关仅接受0/1，解析运行态前拒绝非法值并恢复原寄存器镜像。 */
            candidate_rejection = (uint8_t)illegaldatavalue;
        } else {
            candidate_params = previous_params;
            apply_result = ReadDeviceParamsFromHoldingRegisters(HoldingRegisterArray, &candidate_params);
            if (apply_result != (uint32_t)NO_ERROR) {
                candidate_rejection = (uint8_t)slavedevicebusy;
            } else if ((candidate_params.cableCoordinateOffset01mm != previous_params.cableCoordinateOffset01mm) ||
                       (candidate_params.oilLevelCorrection01mm != previous_params.oilLevelCorrection01mm)) {
                /* 允许读取和原值回写，修正量的改变必须通过对应标定动作。 */
                candidate_rejection = (uint8_t)illegaldatavalue;
            } else {
                candidate_simulation_enabled = candidate_simulation_raw;
            }
        }
    }

    if (candidate_rejection == 0U) {
        /* AO配置必须严格校验；源切换或当前源上限变化时成对加载默认量程。 */
        if (prepare_ao_params_for_write(&previous_params, &candidate_params, startAddr, regCount) != 0) {
            candidate_rejection = (uint8_t)illegaldatavalue;
        } else if (!RelayAlarmConfig_WriteTransitionIsValid(
                       &previous_params, &candidate_params, startAddr, regCount,
                       Cpu2Board_GetRevision() == CPU2_BOARD_RELAY_EXPANSION)) {
            candidate_rejection = (uint8_t)illegaldatavalue;
        } else if (!RelayAlarmConfig_WriteCandidateIsValid(&candidate_params, startAddr, regCount)) {
            /* 继电器候选按实际写字段校验；禁用通道可逐项配置，启用后仍保持完整约束。 */
            candidate_rejection = (uint8_t)illegaldatavalue;
        } else if (((candidate_params.ao_output.work_mode == (uint32_t)AO_WORK_MODE_DISABLED) ||
                    (candidate_params.ao_output.work_mode == (uint32_t)AO_WORK_MODE_SAFETY_OUTPUT)) &&
                   (candidate_simulation_enabled != 0U)) {
            /* 禁用和安全输出拒绝显式开启仿真。切入时与参数写同事务撤销旧仿真。 */
            if (LtdModbus_RangeContains(startAddr, regCount,
                                        (uint16_t)HOLDREGISTER_AO_SIMULATION_ENABLE, REG_STRIDE)) {
                candidate_rejection = (uint8_t)illegaldatavalue;
            } else {
                candidate_simulation_enabled = 0U;
            }
        } else { /* No action. */ }
    }

    const bool ao_config_changed = candidate_rejection == 0U &&
        (memcmp(&previous_params.ao_output, &candidate_params.ao_output,
                sizeof(candidate_params.ao_output)) != 0);
    if (ao_config_changed && AoOutput_IsConfigApplyBusy()) {
        /* 前台已有AO动作时维持旧配置，避免旧动作在新配置受理后写DAC。 */
        candidate_rejection = (uint8_t)slavedevicebusy;
    }
    if (candidate_rejection == 0U) {
        /* 候选全部通过后才发布并应用；实际I/O仍核同一参数写票。 */
        if (!DeviceParams_IsMutationActive(param_write_lease)) {
            candidate_rejection = (uint8_t)slavedevicebusy;
        } else {
            g_deviceParams = candidate_params;
            apply_result = (candidate_params.motor_current != previous_params.motor_current) ?
                MotorCtrl_SetCurrentInMutation(candidate_params.motor_current, param_write_lease) : (uint32_t)NO_ERROR;
            if (apply_result == (uint32_t)NO_ERROR) {
                apply_result = MotorCtrl_ApplyPosSourceWithLease(param_write_lease);
            }
            if (apply_result != (uint32_t)NO_ERROR) {
                /* 仅恢复RAM；不把失败或不确定的硬件应用宣称为已回滚。 */
                g_deviceParams = previous_params;
                candidate_rejection = (uint8_t)slavedevicebusy;
            }
        }
    }

    if (candidate_rejection != 0U) {
        /* 拒绝候选时恢复寄存器镜像，再归还原写票。 */
        sendframe[2] = candidate_rejection;
        WriteDeviceParamsToHoldingRegisters(HoldingRegisterArray);
        sendframe[0] = (uint8_t)SlaveAddress;
        sendframe[1] = (uint8_t)((uint32_t)presetmultipleregisterfuncode | 0x80U);
        return Response10FinishParameterWrite(param_write_lease, sendframe, 3);
    }
    if (persist_write != 0) {
        DeviceParams_CaptureWriteSnapshot(&previous_params);
    }
    DeviceCommandArguments_RecordWrite(startAddr, regCount);
    if (LtdModbus_RangeContains(startAddr, regCount,
                                (uint16_t)HOLDREGISTER_DEVICEPARAM_COMMAND, REG_STRIDE)) {
        DeviceCommandArguments_CapturePending(g_deviceParams.command);
    }
    if (AoOutput_IsSimulationEnabled() != candidate_simulation_enabled) {
        AoOutput_SetSimulationEnabled(candidate_simulation_enabled);
    }
    WriteDeviceParamsToHoldingRegisters(HoldingRegisterArray);

    if (g_deviceParams.tankHeight != previous_tank_height) {
        /* 当前函数位于 UART5 中断，只重算缓存位置，不访问编码器或电机外设。 */
        g_measurement.debug_data.sensor_position =
            DeviceParams_PositionFromCableLength01mm(g_measurement.debug_data.cable_length);
    }

    if (persist_write != 0) {
        need_save = 1;
    }
    if (need_save != 0) {
        const uint32_t save_request_result = DeviceParams_RequestSaveInMutation(param_write_lease);
        if (save_request_result != (uint32_t)NO_ERROR) {
            sendframe[1] = (uint8_t)((uint32_t)presetmultipleregisterfuncode | 0x80U);
            sendframe[2] = (uint8_t)slavedevicebusy;
            length = 3;
        }
    }
    if (ao_config_changed) {
        /* 运行参数已经发布；下发确认和延迟保存分别报告，互不代替。 */
        AoOutput_RequestConfigApply();
    }
    return Response10FinishParameterWrite(param_write_lease, sendframe, length);
}

/**
 * @brief 更新保持寄存器,组织10响应包。
 *
 * @param revframe CPU2 主机 Modbus RTU 请求帧只读缓冲区；函数按固定字段位置解析从站地址、功能码、寄存器地址和数据。
 * @param sendframe CPU2 主机 Modbus RTU 响应输出缓冲区；函数按请求功能码写入从站地址、功能码、数据或异常字段，CRC 由统一流程追加。
 * @return 返回 FC10 正常回显响应的固定 PDU 长度 6 字节，尚不包含 CRC16。
 */
static int_fast32_t Compose10Package(uint8_t  const *revframe, uint8_t  *sendframe) {
	int_fast32_t i, j;
	int_fast32_t length;
	(void)memset(SlaveTempBuffer, 0, sizeof(SlaveTempBuffer));
	j = 0;
	for (i = 0; i < RCV_registercnt; i += 1) {
		SlaveTempBuffer[i] = ((int_fast32_t)revframe[j + 7] * 256) + (int_fast32_t)revframe[j + 8];
		j = j + 2;
	}
	/* 写保持寄存器 */
	PresetRegister(false, SlaveTempBuffer);
	sendframe[0] = (uint8_t)SlaveAddress;
	sendframe[1] = (uint8_t)RCV_functioncode;
	sendframe[2] = revframe[2];
	sendframe[3] = revframe[3];
	sendframe[4] = revframe[4];
	sendframe[5] = revframe[5];
	length = 6;
	return length;
}

/**
 * @brief 把当前主机写请求中的连续寄存器值写入 CPU2 保持寄存器镜像。
 *
 * registertype --> false - 保持寄存器。
 * > true - 输入寄存器。
 *
 * @param registertype > false - 保持寄存器。
 * @param registervalue 待写入 DSM 寄存器的 16 位值或连续寄存器数组。
 */
static void PresetRegister(bool registertype, int_fast32_t const *registervalue) {
    int_fast32_t local_index;

    if (registertype) {
        return;
    }
    for (local_index = 0; local_index < RCV_registercnt; local_index++) {
        HoldingRegisterArray[RCV_startaddress + local_index] = (uint16_t)registervalue[local_index];
    }
}
