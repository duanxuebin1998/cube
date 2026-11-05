
/*************************************************
Copyright(C),2025, Aubon
Filename: hart.c
Version:  V1.2
Date: 2022-03-22
Description: HERT部分
History: 2022-03-16(初版)
*************************************************/
#include <stdint.h>
#include <math.h>
#include <string.h>
#include "hart.h"
#include "ad5421.h"
#include "AoOutput/ao_output.h"
#include "system_parameter.h"

#include "usart.h"
#include "conditional_logic.h"

#define HART_SHORT_HEADER_BYTES 4U
#define HART_LONG_HEADER_BYTES  8U
#define HART_SHORT_COMMAND_OFFSET  (HART_SHORT_HEADER_BYTES - 2U)
#define HART_SHORT_COUNT_OFFSET    (HART_SHORT_HEADER_BYTES - 1U)
#define HART_LONG_COMMAND_OFFSET   (HART_LONG_HEADER_BYTES - 2U)
#define HART_LONG_COUNT_OFFSET     (HART_LONG_HEADER_BYTES - 1U)
#define HART_RESPONSE_DATA_OFFSET  (HART_LONG_HEADER_BYTES + 2U)

_Static_assert(sizeof(float_t) == sizeof(uint32_t), "HART wire values require Float32");


static HartParametersTPYE HartParameters; /* 全局变量：HART参数结构体 */

static void HartParameterInit(void);
static int_fast32_t AnalyseRcvPackage(const u8 *RcvBuff, u8 *HartCommand, u8 *pFlagofLongFrame);			/* hart接收解包、校验 */
static void InitializeSndPackage(u8 *sendframe,u8 HartCommand);							/* 设置长指令响应时发送数据包的定界符，地址，命令，通信状态，设备状态 */
static u8 CalculateBCC(u8 *sendframe,u8 datalen);											/* 计算发送包的BCC校验位 */
static void WriteFloatData(u8 *bytes, float_t value);														/* 把FLOAT变量小端存储转化成大端存储 */
static int_fast32_t ResponseCommand0(u8 *sendframe);							/* 响应指令0：读唯一标识 */
static int_fast32_t ResponseCommand1(u8 *sendframe);							/* 响应指令1：读主变量 */
static int_fast32_t ResponseCommand2(u8 *sendframe);							/* 响应指令2：读环路电流和量程百分比 */
static int_fast32_t ResponseCommand3(u8 *sendframe);							/* 响应指令3：读动态变量和环路电流 */
static int_fast32_t ResponseCommand6(u8 polling_address, u8 *sendframe);
/**
 * @brief 读取 AO 所选且有效的过程样本，并把 0.1 mm 值换算为 mm；无有效样本返回 0。
 *
 * @return AO 当前选择的过程样本有效时返回其 0.1 mm 定点值换算后的 mm 数值；样本获取失败或无效时返回 0.0。
 */
static float_t Hart_GetPrimaryVariable(void);
/**
 * @brief 按现有 HART 兼容口径读取实时温度次变量。
 *
 * 遇到实时温度或无线温度无效哨兵时返回 0.0；其他值直接将 g_measurement.debug_data.temperature 除以 100.0。
 *
 * @return 实时或无线温度为无效哨兵时返回 0.0；否则直接返回 g_measurement.debug_data.temperature / 100.0f，且不扣除原始编码的 200.00 ℃
 *         偏移。
 * @note 当前实现没有扣除 CPU2 温度原始编码中的 200.00 ℃ 偏移，本轮只据实说明既有行为，不改变 HART 数值口径。
 */
static float_t Hart_GetSecondaryVariable(void);
/**
 * @brief 把有效平均密度原始值换算为工程值；无效密度返回 0。
 *
 * @return 平均密度为 UNVALID_DENSITY 时返回 0.0；否则返回 RAW_TO_DENSITY 换算后的密度工程值，单位 kg/m3。
 */
static float_t Hart_GetTertiaryVariable(void);
/**
 * @brief 把长地址响应包转换成短地址响应包。
 *
 * @param sendframe 待填充或发送的 HART 响应帧对象。命令处理器在其中写入状态、响应数据和数据长度，最终 BCC 由统一封装流程追加。
 * @param datalen 协议数据区的有效长度，单位字节。
 * @return 返回短地址响应包的字节数，BCC 由调用方随后追加。
 */
static u8 ConvertToShortAddressResponsePacket(u8 *sendframe, u8 datalen);	/* 把长地址响应包转换成短地址响应包 */
/**
 * @brief 在发送包数据前添加先导符0XFF。
 *
 * @param sendframe 待填充或发送的 HART 响应帧对象。命令处理器在其中写入状态、响应数据和数据长度，最终 BCC 由统一封装流程追加。
 * @param datalen 协议数据区的有效长度，单位字节。
 * @param preamble_byte_count HART 响应前导字节 0xFF 的数量。
 * @return 返回添加指定数量 0xFF 前导字节后的 HART 发送包总长度，单位字节。
 */
static u8 AddPreamble(u8 *sendframe,u8 datalen,u8 preamble_byte_count);						/* 在发送包数据前添加先导符0XFF */

/**
 * @brief 将 HART 收发方向置为发送空闲态，并初始化 HART 过程变量。
 */
void HartInit(void)
{
	HAL_GPIO_WritePin(HART_RTS_GPIO_Port, HART_RTS_Pin, GPIO_PIN_SET);
/* Timer5Init(); / *Timer5初始化* / */
	HartParameterInit();				/* Hart参数初始化 */ /* TEXT */
}

/**
 * @brief 用当前 AO 电流及实时过程变量初始化 HART 参数缓存。
 */
static void HartParameterInit(void) /* TEXT */
{
	static float_t SetGlobalVariables = 1.0f; /* TEXT */
	HartParameters.Current = AoOutput_GetCurrent_mA();
	HartParameters.MaxPrimaryVariable =  SetGlobalVariables;
	HartParameters.MinPrimaryVariable = SetGlobalVariables;
	HartParameters.PrimaryVariable =  SetGlobalVariables;
	HartParameters.SecondaryVariable =  SetGlobalVariables;
	HartParameters.TertiaryVariable =  SetGlobalVariables;
}

/**
 * @brief 读取 AO 所选且有效的过程样本，并把 0.1 mm 值换算为 mm；无有效样本返回 0。
 *
 * @return AO 当前选择的过程样本有效时返回其 0.1 mm 定点值换算后的 mm 数值；样本获取失败或无效时返回 0.0。
 */
static float_t Hart_GetPrimaryVariable(void)
{
    AoProcessSample sample;

    if ((AoOutput_GetSelectedProcessSample(&sample) != (uint32_t)NO_ERROR) ||
        (sample.valid == 0U)) {
        return 0.0f;
    }
    return ((float_t)sample.value_01mm) / 10.0f;
}

/**
 * @brief 按现有 HART 兼容口径读取实时温度次变量。
 *
 * 遇到实时温度或无线温度无效哨兵时返回 0.0；其他值直接将 g_measurement.debug_data.temperature 除以 100.0。
 *
 * @return 实时或无线温度为无效哨兵时返回 0.0；否则直接返回 g_measurement.debug_data.temperature / 100.0f，且不扣除原始编码的 200.00 ℃
 *         偏移。
 * @note 当前实现没有扣除 CPU2 温度原始编码中的 200.00 ℃ 偏移，本轮只据实说明既有行为，不改变 HART 数值口径。
 */
static float_t Hart_GetSecondaryVariable(void)
{
    if (((
            (g_measurement.debug_data.temperature == (uint32_t)UNVALID_TEMPERATURE_REALTIME)) ? 1 : ((
            (g_measurement.debug_data.temperature == (uint32_t)UNVALID_TEMPERATURE_WIRELESS)) ? 1 : 0))) {
        return 0.0f;
    }

    return ((float_t)g_measurement.debug_data.temperature) / 100.0f;
}

/**
 * @brief 把有效平均密度原始值换算为工程值；无效密度返回 0。
 *
 * @return 平均密度为 UNVALID_DENSITY 时返回 0.0；否则返回 RAW_TO_DENSITY 换算后的密度工程值，单位 kg/m3。
 */
static float_t Hart_GetTertiaryVariable(void)
{
    if (g_measurement.density_distribution.average_density == (uint32_t)UNVALID_DENSITY) {
        return 0.0f;
    }

    return RAW_TO_DENSITY(g_measurement.density_distribution.average_density);
}
/**
 * @brief HART通信主机指令包处理函数,处理不同指令并发送响应包。
 *
 * @param RcvBuff 已经接收完成的 HART 请求帧缓冲区。
 * @param SendBuff 用于输出 HART 响应帧的缓冲区。
 * @param Sendlen 用于返回 HART 响应帧长度的输出参数，单位字节。
 * @return 返回 HART 请求解析或命令响应结果码；同时通过 SendBuff 和 Sendlen 输出响应帧。
 */
u8 HartCommunicationProcess(const u8* RcvBuff,u8* SendBuff,volatile u8* Sendlen)
{
	int_fast32_t ret;
	u8 HartCommand;						/* HART指令代码 */
	u8 response_length = 0U;
	u8 FlagofLongFrame;					/* 接收包长短帧标志位 1：长帧 0：短帧 */

	if (Sendlen == NULL) {
		return 1U;
	}
	*Sendlen = 0U;
	if ((RcvBuff == NULL) || (SendBuff == NULL)) {
		return 1U;
	}
	if (g_deviceParams.ao_output.work_mode != (uint32_t)AO_WORK_MODE_HART_SLAVE_OUTPUT) {
		return 0U;
	}
	ret = AnalyseRcvPackage(RcvBuff, &HartCommand, &FlagofLongFrame); /* hart接收解包、校验，读取指令代码 */
	if(ret!=0)
	{	
		/* 本文件提示输出仅供观察，不参与动作或故障判断。 */ (void)printf("接收包异常： %d\r\n",ret );	/* 打印接收包返回代码 */
		int_fast32_t i;
		(void)printf("Rcv %d:\t", USART2_RX_LEN);
		for (i = 0; i < (int32_t)USART2_RX_LEN; i++) {
			(void)printf("%02X ", USART2_RX_BUF[i]);
		}
		(void)printf("\n");
		return (u8)ret;
	}
	else
	{
		switch(HartCommand)	/* 根据收到的HRAT指令按长地址格式组包响应 */
		{
			case COMMAND0_READ_UNIQUE_IDENTIFIE:
			{
				(void)printf("收到指令0 \r\n" );
				response_length = (u8)ResponseCommand0(SendBuff);
				break;
			}
			case COMMAND1_READ_PRIMARY_VARIABLE:
			{
				(void)printf("收到指令1 \r\n" );
				response_length = (u8)ResponseCommand1(SendBuff);
				break;
			}
			case COMMAND2_READ_CURRENT:
			{
				(void)printf("收到指令2 \r\n" );
				response_length = (u8)ResponseCommand2(SendBuff);
				break;
			}
			case COMMAND3_READ_DYNAMIC_VARIABLES_AND_CURRENT:
			{
				(void)printf("收到指令3 \r\n" );
				response_length = (u8)ResponseCommand3(SendBuff);
				break;
			}
			case COMMAND6_WRITE_POLLING_ADDRESS:
			{
				const u8 payload_count = (FlagofLongFrame == 0U)
				                       ? RcvBuff[HART_SHORT_COUNT_OFFSET]
				                       : RcvBuff[HART_LONG_COUNT_OFFSET];
				const uint32_t payload_offset = (FlagofLongFrame == 0U)
				                              ? HART_SHORT_HEADER_BYTES
				                              : HART_LONG_HEADER_BYTES;

				if (payload_count != 0U) {
					(void)printf("收到指令6 \r\n" );
					response_length = (u8)ResponseCommand6(RcvBuff[payload_offset], SendBuff);
				}
				break;
			}
			default:
				(void)printf("不支持的指令： %d\r\n" ,HartCommand);
				break;				
		}
	}
	/* 请求被拒绝或响应无法容纳时，保持发送长度为零。 */
	if ((response_length < HART_LONG_HEADER_BYTES) ||
	    (response_length > (MAXREVEIVECNT - NUMBER_OF_PREAMBLES - 1U))) {
		return 1U;
	}
	if (FlagofLongFrame == 0U) {
		response_length = ConvertToShortAddressResponsePacket(SendBuff, response_length);
	}
	response_length = CalculateBCC(SendBuff, response_length);
	*Sendlen = AddPreamble(SendBuff, response_length, NUMBER_OF_PREAMBLES);
	return 0;	
}
/**
 * @brief hart接收解包、校验，读取指令代码。
 *
 * HartCommand - HART指令代码地址。
 * 1 - 定界符异常。
 * 2 - BCC校验错误。
 * 3 - 地址错误。
 *
 * @param RcvBuff 已通过实收长度检查的 HART 请求帧。
 * @param HartCommand 当前 HART 命令号。
 * @param pFlagofLongFrame 用于返回 HART 请求是否采用长帧地址格式。
 * @return 0 表示 HART 帧地址和 BCC 均有效；1 表示定界符异常，2 表示 BCC 错误，3 表示短地址或长地址不匹配。
 */
static int_fast32_t AnalyseRcvPackage(const u8 *RcvBuff, u8 *HartCommand, u8 *pFlagofLongFrame)
{
	int_fast32_t  i;						/* 循环计数 */
	int_fast32_t  datalen;				/* 从定界符到数据的字节数 */
	u8 chk;						/* 计算出的BCC校验值 */
	uint8_t chkdata;				/* 接收到的BCC校验数据 */
	const uint8_t frame_delimiter = RcvBuff[0];
	if (frame_delimiter == (uint8_t)IS_SHORT_FRAME) { /* 短帧 */
			*pFlagofLongFrame = 0X0;						/* 短帧标志位置0 */
			datalen = (int32_t)RcvBuff[HART_SHORT_COUNT_OFFSET] + (int32_t)HART_SHORT_HEADER_BYTES;	/* 定界符+地址+命令字节+数据总长度+数据 */
			chkdata = RcvBuff[datalen];			/* 把接收到的BCC校验值赋值给chkdata */
			*HartCommand = RcvBuff[HART_SHORT_COMMAND_OFFSET];		 		/* 读取命令码 */
			(void)printf("从机地址： %d\r\n" ,HartParameters.PollingAddress);
			if((RcvBuff[1]&0X3FU)!= HartParameters.PollingAddress) /* 如果短地址不为轮询地址 */
			{	
				return 3;
			}
	} else if (frame_delimiter == (uint8_t)IS_LONG_FRAME) { /* 长帧 */
			*pFlagofLongFrame = 0X1;						/* 长帧标志位置1 */
			datalen = (int32_t)RcvBuff[HART_LONG_COUNT_OFFSET] + (int32_t)HART_LONG_HEADER_BYTES;	/* 定界符+地址(5)+命令字节+数据总长度+数据 */
			chkdata = RcvBuff[datalen];			/* 把接收到的BCC校验值赋值给chkdata */
			*HartCommand = RcvBuff[HART_LONG_COMMAND_OFFSET];		    	/* 读取命令码 */
			/* 各地址字节仍全部求值；无符号异或差全部为零时才判定地址一致。 */
			if ((((RcvBuff[1] & 0X3FU) ^ (uint8_t)MANUFACTURER_ID)
			    | (RcvBuff[2] ^ (uint8_t)DEVICE_TYPE)
			    | (RcvBuff[3] ^ (uint8_t)DEVICE_ID_1)
			    | (RcvBuff[4] ^ (uint8_t)DEVICE_ID_2)
			    | (RcvBuff[5] ^ (uint8_t)DEVICE_ID_3)) != 0U)		/* 如果长地址错误 */
			{	
				return 3;
			}
	} else {
		return 1; /* 定界符异常 */
	}
	chk = RcvBuff[0];
	for(i=1;i<datalen;i++)			/* 开始计算BCC校验值 */
	{
		chk ^= RcvBuff[i];
	}
	if(chk == chkdata)				/* 校验值正常返回0 */
	{
		return 0;
	}
	else							/* 校验值异常返回2 */
	{
		return 2;
	}
}
/**
 * @brief 设置长指令响应时发送数据包的定界符，地址，命令，通信状态，设备状态。
 *
 * HartCommand - HART指令代码。
 *
 * @param sendframe 待填充或发送的 HART 响应帧对象。命令处理器在其中写入状态、响应数据和数据长度，最终 BCC 由统一封装流程追加。
 * @param HartCommand 当前 HART 命令号。
 */
static void InitializeSndPackage(u8 *sendframe,u8 HartCommand)
{
	sendframe[0U] = 0X86;				/* 长地址定界符 */
	sendframe[1U] = MANUFACTURER_ID;	/* 长地址 */
	sendframe[2U] = DEVICE_TYPE;
	sendframe[3U] = DEVICE_ID_1;
	sendframe[4U] = DEVICE_ID_2;
	sendframe[5U] = DEVICE_ID_3;
	sendframe[HART_LONG_COMMAND_OFFSET] = HartCommand;			/* 命令 */
	sendframe[HART_LONG_HEADER_BYTES] = HartParameters.CommunicationStatus;	/* 通信状态 */
	sendframe[HART_LONG_HEADER_BYTES + 1U] = HartParameters.hart_status_byte;					/* 设备状态 */
}
/**
 * @brief 计算发送包的BCC校验位。
 *
 * @param sendframe 待填充或发送的 HART 响应帧对象。命令处理器在其中写入状态、响应数据和数据长度，最终 BCC 由统一封装流程追加。
 * @param datalen 协议数据区的有效长度，单位字节。
 * @return 返回 datalen + 1，即在 sendframe[datalen] 写入异或 BCC 后的总数据长度；返回值不是 BCC 校验字节本身。
 */
static u8 CalculateBCC(u8 *sendframe,u8 datalen)
{
	int_fast32_t  i;
	u8 chk;							/* 计算出的BCC校验值 */
	chk = sendframe[0];
	for(i=1;i<(int32_t)datalen;i++)			/* 开始计算BCC校验值 */
	{
		chk ^= sendframe[i];
	}
	sendframe[datalen] = chk;	/* 赋值 */
	return (u8)(datalen+1U);				/* 返回数据长度 */
}
/* 将 Float32 的原始位按 HART 大端字节序写入响应。 */
static void WriteFloatData(u8 *bytes, float_t value)
{
    const float_t wire_value = value;
    uint32_t bits;

    (void)memcpy((uint8_t *)&bits, (const uint8_t *)&wire_value, sizeof(bits));
    bytes[0] = (u8)(bits >> 24U);
    bytes[1] = (u8)(bits >> 16U);
    bytes[2] = (u8)(bits >> 8U);
    bytes[3] = (u8)bits;
}
/**
 * @brief 响应指令0：读唯一标识。
 *
 * @param sendframe 待填充或发送的 HART 响应帧对象。命令处理器在其中写入状态、响应数据和数据长度，最终 BCC 由统一封装流程追加。
 * @return 返回 HART 命令 0 响应数据区的有效长度，单位字节。
 */
static int_fast32_t ResponseCommand0(u8 *sendframe)
{
    u8 *const payload = &sendframe[HART_RESPONSE_DATA_OFFSET];
	int_fast32_t datalen;
	
	InitializeSndPackage(sendframe,0);				/* 初始化定界符，地址，命令，通信状态，设备状态 */
    sendframe[HART_LONG_COUNT_OFFSET] = 21u;				/* 数据字节数 */
	payload[0U] = 254u;				/* 统一固定值 */
	payload[1U] = MANUFACTURER_ID;	/* 制造商ID，HCF登记 */
	payload[2U] = DEVICE_TYPE;		/* 制造商设备类型 */
	payload[3U] = 5;					/* 主设备到从设备的最少同步前导码数量 */
	payload[4U] = 0X07;				/* 通用命令版本号，版本7 */
	payload[5U] = 0x01;				/* 设备软件版本（254和255保留） */
	payload[6U] = 0x01;				/* 设备版本水平 */
	payload[7U] = 0x01;				/* 高5位表示硬件版本号（31保留）低3位表示物理信号为Bell202 电流信号 */
	payload[8U] = 0x08;				/* 保留 */
	payload[9U] = DEVICE_ID_1;		/* 设备ID ，同种类型设备的序列号，3个字节 */
	payload[10U] = DEVICE_ID_2;
	payload[11U] = DEVICE_ID_3;
	payload[12U] = 5u;				/* 从设备到主设备的最少同步前导码数量 */
	payload[13U] = 0x04;				/* 最大设备变量数，主设备希望能读取的设备变量的个数。 */
	payload[14U] = 0u;				/* 配置改变记数器，2个字节 */
	payload[15U] = 0u;
	payload[16U] = 0u;				/* 扩展设备状态：0 设备正常；0x01 设备没有故障但需要维护；0x02 设备变量报警状态 */
	payload[17U] = 0;					/* 制造商ID，由HCF分配，2个字节 */
	payload[18U] = 0;
	datalen = (int32_t)sendframe[HART_LONG_COUNT_OFFSET] + (int32_t)HART_LONG_HEADER_BYTES;		/* 定界符+地址+命令字节+数据总长度+数据 */
	return datalen;									/* 返回发送包长度 */
}
/**
 * @brief 响应指令1：读主变量。
 *
 * @param sendframe 待填充或发送的 HART 响应帧对象。命令处理器在其中写入状态、响应数据和数据长度，最终 BCC 由统一封装流程追加。
 * @return 返回 HART 命令 1 响应数据区的有效长度，单位字节。
 */
static int_fast32_t ResponseCommand1(u8 *sendframe)
{
    u8 *const payload = &sendframe[HART_RESPONSE_DATA_OFFSET];
	int_fast32_t datalen;
	HartParameters.PrimaryVariable = Hart_GetPrimaryVariable();
	
	InitializeSndPackage(sendframe,1);													/* 初始化定界符，地址，命令，通信状态，设备状态 */
	sendframe[HART_LONG_COUNT_OFFSET] = 7;													/* 数据字节数 */
	payload[0U] = MILLIMETERS;							/* 主变量单位：mm */
	WriteFloatData(&payload[1U], HartParameters.PrimaryVariable);
	datalen = (int32_t)sendframe[HART_LONG_COUNT_OFFSET] + (int32_t)HART_LONG_HEADER_BYTES;											/* 定界符+地址+命令字节+数据总长度+数据 */
	return datalen;	
}
/**
 * @brief 响应指令2：读环路电流和量程百分比。
 *
 * @param sendframe 待填充或发送的 HART 响应帧对象。命令处理器在其中写入状态、响应数据和数据长度，最终 BCC 由统一封装流程追加。
 * @return 返回 HART 命令 2 响应数据区的有效长度，单位字节。
 */
static int_fast32_t ResponseCommand2(u8 *sendframe)
{
    u8 *const payload = &sendframe[HART_RESPONSE_DATA_OFFSET];
	int_fast32_t datalen;
	HartParameters.Current = AoOutput_GetCurrent_mA();
	
	InitializeSndPackage(sendframe,2);									/* 初始化定界符，地址，命令，通信状态，设备状态 */
	sendframe[HART_LONG_COUNT_OFFSET] = 10;								/* 数据字节数 */
	WriteFloatData(&payload[0U], HartParameters.Current);
	WriteFloatData(&payload[4U], AoOutput_GetPercentOfRange());
	datalen = (int32_t)sendframe[HART_LONG_COUNT_OFFSET] + (int32_t)HART_LONG_HEADER_BYTES;
	return datalen;
}
/**
 * @brief 响应指令3：读动态变量和环路电流。
 *
 * @param sendframe 待填充或发送的 HART 响应帧对象。命令处理器在其中写入状态、响应数据和数据长度，最终 BCC 由统一封装流程追加。
 * @return 返回 HART 命令 3 响应数据区的有效长度，单位字节。
 */
static int_fast32_t ResponseCommand3(u8 *sendframe)
{
    u8 *const payload = &sendframe[HART_RESPONSE_DATA_OFFSET];
	int_fast32_t datalen;
	HartParameters.Current = AoOutput_GetCurrent_mA();
	HartParameters.PrimaryVariable = Hart_GetPrimaryVariable();
    HartParameters.SecondaryVariable = Hart_GetSecondaryVariable();
    HartParameters.TertiaryVariable = Hart_GetTertiaryVariable();
    HartParameters.FourthVariable = 0.0f;
	
	InitializeSndPackage(sendframe,3);														/* 初始化定界符，地址，命令，通信状态，设备状态 */
	sendframe[HART_LONG_COUNT_OFFSET] = 26;													/* 数据字节数 */
	WriteFloatData(&payload[0U], HartParameters.Current);						/* 当前电流值 */
	payload[4U] = MILLIMETERS;								/* 主变量单位：mm */
	WriteFloatData(&payload[5U], HartParameters.PrimaryVariable);		/* 主变量：液位 */
	payload[9U] = DEGREES_CELSIUS;						/* 第二变量单位：℃ */
	WriteFloatData(&payload[10U], HartParameters.SecondaryVariable);	/* 第二变量：温度 */
	payload[14U] = KG_CUM;									/* 第三变量单位：℃ */
	WriteFloatData(&payload[15U], HartParameters.TertiaryVariable);	/* 第三变量：密度 */
	payload[19U] = MEGAPASCALS;								/* 第四变量单位：MPa */
	WriteFloatData(&payload[20U], HartParameters.FourthVariable);		/* 第四变量：压力 */
	datalen = (int32_t)sendframe[HART_LONG_COUNT_OFFSET] + (int32_t)HART_LONG_HEADER_BYTES;												/* 定界符+地址(5)+命令字节+数据总长度+数据 */
	return datalen;
}
/**
 * @brief 响应指令6：设置轮询地址。
 *
 * @param polling_address 已校验请求数据中的轮询地址。
 * @param sendframe 待填充或发送的 HART 响应帧对象。命令处理器在其中写入状态、响应数据和数据长度，最终 BCC 由统一封装流程追加。
 * @return 返回 HART 命令 6 响应数据区的有效长度，单位字节。
 */
static int_fast32_t ResponseCommand6(u8 polling_address, u8 *sendframe)
{
    u8 *const payload = &sendframe[HART_RESPONSE_DATA_OFFSET];
	int_fast32_t datalen;
	HartParameters.PollingAddress = polling_address;
	
	InitializeSndPackage(sendframe,6);
	sendframe[HART_LONG_COUNT_OFFSET] = 4; /* 数据字节数 */
	payload[0U] = HartParameters.PollingAddress;
	payload[1U] = 3 ; /* 电流环使能设置 */
	datalen = (int32_t)sendframe[HART_LONG_COUNT_OFFSET] + (int32_t)HART_LONG_HEADER_BYTES;	/* 定界符+地址(5)+命令字节+数据总长度+数据 */
	return datalen;
}

/**
 * @brief 把长地址响应包转换成短地址响应包。
 *
 * @param sendframe 待填充或发送的 HART 响应帧对象。命令处理器在其中写入状态、响应数据和数据长度，最终 BCC 由统一封装流程追加。
 * @param datalen 协议数据区的有效长度，单位字节。
 * @return 返回短地址响应包的字节数，BCC 由调用方随后追加。
 */
static u8 ConvertToShortAddressResponsePacket(u8 *sendframe, u8 datalen)
{
	int_fast32_t i = (int_fast32_t)datalen;
	sendframe[0] = 0X06;			/* 短地址定界符 */
	sendframe[1] = HartParameters.PollingAddress; /* 短包时地址为轮询地址 */
	for(i=2;i<((int32_t)datalen-4);i++)
	{
		sendframe[i] = sendframe[i+4];
	}
	u8 response_length = (u8)(datalen - 4U);
	return response_length;
}

/**
 * @brief 在发送包数据前添加先导符0XFF。
 *
 * @param sendframe 待填充或发送的 HART 响应帧对象。命令处理器在其中写入状态、响应数据和数据长度，最终 BCC 由统一封装流程追加。
 * @param datalen 协议数据区的有效长度，单位字节。
 * @param preamble_byte_count HART 响应前导字节 0xFF 的数量。
 * @return 返回添加指定数量 0xFF 前导字节后的 HART 发送包总长度，单位字节。
 */
static u8 AddPreamble(u8 *sendframe,u8 datalen,u8 preamble_byte_count)
{
	int_fast32_t i = (int_fast32_t)datalen;
	for(i=(int_fast32_t)datalen-1;i>=0;i--)
	{
		sendframe[i+(int32_t)preamble_byte_count] = sendframe[i];
	}
	/* 前导数为零时仍从-1开始并跳过循环，不能改成无符号减法。 */
	for(i=(int32_t)preamble_byte_count-1;i>=0;i--)
	{
		sendframe[i] = 0XFF;
	}
	u8 response_length = (u8)(datalen + preamble_byte_count);
	return response_length;
}
