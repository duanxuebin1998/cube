#ifndef HART_H
/* HART_H 是本头文件的包含保护标记；首次展开后置位，防止重复包含造成类型或接口重复定义。 */
#define HART_H

#include <math.h>
#include "main.h"


#define MAXREVEIVECNT 128U /* HART 接收缓冲区最大字节数。 */

#define IS_SHORT_FRAME				0X02			/* 短帧定界符内容 */
#define IS_LONG_FRAME				0X82 			/* 长帧定界符内容 */
#define NUMBER_OF_PREAMBLES			0X06U			/* HART发送包前导符的数量 */
/* HART 指令代码 */
#define	COMMAND0_READ_UNIQUE_IDENTIFIE				0 /* 读唯一标识 */
#define	COMMAND1_READ_PRIMARY_VARIABLE				1 /* 读主变量 */
#define	COMMAND2_READ_CURRENT						2 /* 读环路电流和量程百分比 */
#define	COMMAND3_READ_DYNAMIC_VARIABLES_AND_CURRENT	3 /* 读动态变量和环路电流 */
#define	COMMAND6_WRITE_POLLING_ADDRESS				6 /* 设置轮询地址 */

/* HART 工程单位代码 */
#define MILLIMETERS		49		/* mm */
/* HART 工程单位代码 32：摄氏度；写入设备变量单位字段时使用，不是温度数值缩放系数。 */
#define DEGREES_CELSIUS 32		/* ℃ */
#define KG_CUM			92		/* KG/M3 */
#define MEGAPASCALS		237		/* Mpa */

/* HART 设备长地址 */
/* 目前是VEGA液位计地址，正常需要HCF认证 */
#define	MANUFACTURER_ID	0X05	/* 制造商ID号 */
#define	DEVICE_TYPE		0X55	/* 产品设备类型ID，由厂商定义，HCF 登记 */
#define	DEVICE_ID_1		0X55	/* 设备ID，同种类型设备的序列号,每个设备都不一样 */
#define	DEVICE_ID_2 	0X55 /* HART 设备 ID 第 2 字节。 */
#define	DEVICE_ID_3		0X55 /* HART 设备 ID 第 3 字节。 */


typedef struct 
{
	u8 CommunicationStatus;		/* 通信状态 */
	u8 hart_status_byte;			/* 设备状态 */
	u8 PollingAddress;			/* 轮询地址 */
	float_t Current;				/* 电流值 */
	float_t MaxPrimaryVariable;	/* 主变量值上限 */
	float_t MinPrimaryVariable;	/* 主变量值下限 */
	float_t PrimaryVariable;		/* 主变量：液位 */
	float_t SecondaryVariable;	/* 第二变量：温度 */
	float_t TertiaryVariable;		/* 第三变量：密度 */
	float_t FourthVariable;		/* 第四变量：压力 */
}HartParametersTPYE;			/* HART通信中的参数结构体类型 */


/**
 * @brief 将 HART 收发方向置为发送空闲态，并初始化 HART 过程变量。
 */
void HartInit(void);																			/* Hart初始化 */
/**
 * @brief 解析一帧 HART 主机请求，执行对应命令并生成响应帧。
 *
 * @param rcvbuff 已经接收完成的 HART 请求帧缓冲区。
 * @param SendBuff 用于输出 HART 响应帧的缓冲区。
 * @param Sendlen 用于返回 HART 响应帧有效长度的输出指针，单位字节。
 * @return 返回 HART 请求解析或命令响应结果码；响应内容和长度分别通过 SendBuff、Sendlen 输出。
 */
u8 HartCommunicationProcess(const u8* RcvBuff,u8* SendBuff,volatile u8* Sendlen);														/* HART通信上位机指令包处理函数,处理不同指令并发送响应包。 */

#endif

