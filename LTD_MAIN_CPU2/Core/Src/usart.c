/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    usart.c
 * @brief   This file provides code for the configuration
 *          of the USART instances.
 ******************************************************************************
 * @attention
 *
 * Copyright (c) 2025 STMicroelectronics.
 * All rights reserved.
 *
 * This software is licensed under terms that can be found in the LICENSE file
 * in the root directory of this software component.
 * If no LICENSE file comes with this software, it is provided AS-IS.
 *
 ******************************************************************************
 */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "usart.h"

/* USER CODE BEGIN 0 */
#include "stdio.h"
#include "error_log.h"
#include "hostcommu.h"
#include "serial_command.h"
#include "Protocols/Dm4/V4/multiparam_v4_communication.h"
#include "sensor_uart6_owner.h"
#include "Protocols/SensorSafe/Platform/sensor_safe_uart6.h"
/*
 * 函数用途：为printf整段发送提供有总超时的同步串口出口。
 * 调用场景：线程态标准库_write及单字符兼容入口；中断和屏蔽态沿原约定丢弃输出。
 * 关键约束：不递归打印错误、不重试、不创建队列；失败返回-1，避免剩余字符逐个超时。
 */
int CPU2_DebugUartWrite(const char *data, int length)
{
    uint32_t timeout_ms;

    if (length == 0) { return 0; }
    if ((data == NULL) || (length < 0) || (length > (int)UINT16_MAX)) { return -1; }
    if ((__get_IPSR() | __get_PRIMASK() | __get_BASEPRI() | __get_FAULTMASK()) != 0U) {
        return length;
    }
    if ((huart1.Instance != USART1) || (huart1.gState != HAL_UART_STATE_READY) ||
        (huart1.Init.BaudRate == 0U)) {
        return -1;
    }
    /* USART1采用8N1；正常发送预算为线速耗时加10ms，整段最多等待100ms。 */
    timeout_ms = ((((uint32_t)length * 10000U) + huart1.Init.BaudRate - 1U) / huart1.Init.BaudRate) + 10U;
    if (timeout_ms > 100U) { timeout_ms = 100U; }
    return (HAL_UART_Transmit(&huart1, (const uint8_t *)data, (uint16_t)length, timeout_ms) == HAL_OK) ? length : -1;
}

#ifdef __GNUC__
#define PUTCHAR_PROTOTYPE int __io_putchar(int ch)
PUTCHAR_PROTOTYPE {
    const char byte = (char)ch;
    return (CPU2_DebugUartWrite(&byte, 1) == 1) ? ch : EOF;
}
#endif

volatile uint16_t USART1_RX_LEN = 0;             /* 接收一帧数据的长度。 */
uint8_t USART1_RX_BUF[USART1_RX_BUF_SIZE] = { 0 };   // 接收数据缓冲区

volatile uint16_t USART2_RX_LEN = 0;             /* 接收一帧数据的长度。 */
volatile uint8_t USART2_TX_LEN = 0;              // 接收一帧数据的长度
uint8_t USART2_RX_BUF[USART2_RX_BUF_SIZE] = { 0 };   // 接收数据缓冲区
uint8_t USART2_TX_BUF[USART2_RX_BUF_SIZE] = { 0 };   // 发送数据缓冲区

volatile uint16_t USART4_RX_LEN = 0;             /* 接收一帧数据的长度。 */
uint8_t USART4_RX_BUF[USART4_RX_BUF_SIZE] = { 0 };   // 接收数据缓冲区

volatile uint16_t UART5_RX_LEN = 0;              // 接收一帧数据的长度
uint8_t UART5_RX_BUF[UART5_RX_BUF_SIZE] = { 0 };   // 接收数据缓冲区

#define CPU2_UART_RX_PORT_COUNT 4U
#define CPU2_UART_RX_RECOVERY_RETRY_MS 100U

static volatile uint8_t s_uart_rx_recovery_pending[CPU2_UART_RX_PORT_COUNT] = {0U};
static volatile uint32_t s_uart_rx_recovery_due_tick[CPU2_UART_RX_PORT_COUNT] = {0U};

/*
 * 函数用途：把受控UART句柄映射为恢复队列下标。
 * 调用场景：接收启动失败、DMA收满、硬件错误和TIM4健康检查。
 * 关键约束：只管理USART1、USART2、UART4和UART5，不接管其它业务串口。
 */
static int8_t CPU2_UartRecoveryIndex(UART_HandleTypeDef *huart)
{
	if (huart == NULL) {
		return -1;
	}
	if (huart->Instance == USART1) {
		return 0;
	}
	if (huart->Instance == USART2) {
		return 1;
	}
	if (huart->Instance == UART4) {
		return 2;
	}
	if (huart->Instance == UART5) {
		return 3;
	}
	return -1;
}

/* 返回恢复队列下标对应的UART句柄。 */
static UART_HandleTypeDef *CPU2_UartHandleFromRecoveryIndex(uint8_t index)
{
	switch (index) {
	case 0U:
		return &huart1;
	case 1U:
		return &huart2;
	case 2U:
		return &huart4;
	case 3U:
		return &huart5;
	default:
		return NULL;
	}
}

/* 锁存一次有退避的恢复请求；本函数不打印、不阻塞、不直接调用HAL重启。 */
static void CPU2_UartScheduleRxRecovery(UART_HandleTypeDef *huart, uint32_t delay_ms)
{
	int8_t index = CPU2_UartRecoveryIndex(huart);

	if (index < 0) {
		return;
	}
	s_uart_rx_recovery_due_tick[(uint8_t)index] = HAL_GetTick() + delay_ms;
	s_uart_rx_recovery_pending[(uint8_t)index] = 1U;
}

/*
 * 统一恢复普通DMA加IDLE接收。
 * DMA启动失败时保持IDLEIE关闭，避免形成无DMA接管的中断状态。
 */
bool CPU2_UartRestartRxDMA(UART_HandleTypeDef *huart)
{
	uint8_t *rx_buf;
	uint16_t rx_buf_size;
	int8_t recovery_index;
	HAL_StatusTypeDef rx_status;

	recovery_index = CPU2_UartRecoveryIndex(huart);
	if (recovery_index < 0) {
		return false;
	}
	if (huart->Instance == USART1) {
		rx_buf = USART1_RX_BUF;
		rx_buf_size = USART1_RX_BUF_SIZE;
	} else if (huart->Instance == USART2) {
		rx_buf = USART2_RX_BUF;
		rx_buf_size = USART2_RX_BUF_SIZE;
		HAL_GPIO_WritePin(HART_RTS_GPIO_Port, HART_RTS_Pin, GPIO_PIN_SET);
	} else if (huart->Instance == UART4) {
		rx_buf = USART4_RX_BUF;
		rx_buf_size = USART4_RX_BUF_SIZE;
	} else if (huart->Instance == UART5) {
		rx_buf = UART5_RX_BUF;
		rx_buf_size = UART5_RX_BUF_SIZE;
		RS485_SET_RECV_MODE();
	} else {
		return false;
	}

	__HAL_UART_DISABLE_IT(huart, UART_IT_IDLE);
	(void)HAL_UART_DMAStop(huart);
	__HAL_UART_CLEAR_IDLEFLAG(huart);
	rx_status = HAL_UART_Receive_DMA(huart, rx_buf, rx_buf_size);
	if (rx_status != HAL_OK) {
		/* 当前可能为ISR/PendSV，仅保留禁用打印；原退避恢复状态机不变。 */
        /*
        printf("串口接收DMA重启失败：端口=%ld，HAL返回=%u，硬件错误=0x%08lX，按原退避重试\r\n",
            (long)recovery_index, (unsigned)rx_status, (unsigned long)huart->ErrorCode);
        */
		CPU2_UartScheduleRxRecovery(huart, CPU2_UART_RX_RECOVERY_RETRY_MS);
		return false;
	}
	__HAL_UART_ENABLE_IT(huart, UART_IT_IDLE);
	s_uart_rx_recovery_pending[(uint8_t)recovery_index] = 0U;
	return true;
}

/*
 * 函数用途：由TIM4检查四路受控UART是否失去DMA接收，并在到期时触发PendSV。
 * 调用场景：CPU2主循环可能长期阻塞，因此恢复调度不能依赖主循环。
 * 关键约束：TIM4中只读状态、锁存事件和置PendSV，不执行HAL_UART_DMAStop。
 */
void CPU2_UartRecoveryPollFromTim4Isr(void)
{
	uint32_t now = HAL_GetTick();
	uint8_t index;
	uint8_t service_due = 0U;

	for (index = 0U; index < CPU2_UART_RX_PORT_COUNT; index++) {
		const UART_HandleTypeDef *huart = CPU2_UartHandleFromRecoveryIndex(index);

		if (huart == NULL) {
			continue;
		}
#if !CPU2_USART1_COMMAND_RX_ENABLED
		if (index == 0U) {
			continue;
		}
#endif

		/* 发送期间DMA接收按现有半双工流程暂停，不得被健康检查提前切回接收。 */
		if (huart->gState == HAL_UART_STATE_BUSY_TX) {
			continue;
		}

		if (((huart->Instance->CR3 & USART_CR3_DMAR) == 0U) ||
			(huart->RxState != HAL_UART_STATE_BUSY_RX)) {
			if (s_uart_rx_recovery_pending[index] == 0U) {
				/* 健康检查只登记DMA接收丢失，恢复和日志仍由各自原执行域负责。 */
				s_uart_rx_recovery_due_tick[index] = now;
				s_uart_rx_recovery_pending[index] = 1U;
			}
		}

		if ((s_uart_rx_recovery_pending[index] != 0U) &&
			((int32_t)(now - s_uart_rx_recovery_due_tick[index]) >= 0)) {
			service_due = 1U;
		}
	}

	if (service_due != 0U) {
		SCB->ICSR = SCB_ICSR_PENDSVSET_Msk;
	}

}

/*
 * 函数用途：在最低优先级PendSV中重试到期的UART接收恢复。
 * 调用场景：由TIM4或已有通信延后工作触发，不依赖CPU2阻塞式主循环。
 * 关键约束：发送中的半双工端口保持待恢复，避免改变现有收发方向时序。
 */
void CPU2_UartServicePendingRecovery(void)
{
	uint32_t now = HAL_GetTick();
	uint8_t index;

	for (index = 0U; index < CPU2_UART_RX_PORT_COUNT; index++) {
		UART_HandleTypeDef *huart;

		if ((s_uart_rx_recovery_pending[index] == 0U) ||
			((int32_t)(now - s_uart_rx_recovery_due_tick[index]) < 0)) {
			continue;
		}

		huart = CPU2_UartHandleFromRecoveryIndex(index);
		if ((huart == NULL) || (huart->gState == HAL_UART_STATE_BUSY_TX)) {
			continue;
		}

		/* 启动失败会由统一入口重新锁存下一次退避时间。 */
		(void)CPU2_UartRestartRxDMA(huart);
	}
}

/**
 * @brief UART发送完成回调函数
 *
 * 该函数在UART DMA发送完成后被HAL库调用，用于处理USART2和UART5的发送完成事件。
 * 主要功能包括等待传输完成标志、延时保证信号稳定、切换到接收模式并启动DMA接收。
 *
 * @param huart UART句柄指针，指向触发回调的UART外设
 *
 * @note USART2处理流程：
 *       - 等待传输完成标志（UART_FLAG_TC）
 *       - 延时约0.1ms（180000次空操作）确保电平恢复空闲状态
 *       - 通过HART_RTS引脚切换到接收模式（GPIO_PIN_SET）
 *       - 启动DMA接收数据到USART2_RX_BUF
 *
 * @note UART5处理流程：
 *       - 等待传输完成标志（UART_FLAG_TC）
 *       - 通过RS485_SET_RECV_MODE()切换到接收模式
 *       - 启动DMA接收数据到UART5_RX_BUF
 *
 * @warning 该函数使用忙等待循环（while和for循环），会阻塞CPU执行
 * @warning USART2的延时循环使用180000次空操作，实际延时时间取决于CPU时钟频率
 */
void HAL_UART_TxCpltCallback(UART_HandleTypeDef *huart) {
	if (huart->Instance == USART2) {
		//等待DMA完全发送完成
		while (!__HAL_UART_GET_FLAG(&huart2, UART_FLAG_TC)) {
			; }
		//继续延时0.1ms，保证发送数据电平完全恢复空闲
		for (volatile uint32_t i = 0; i < 180000; i++) {
			__NOP();
		}
		(void)CPU2_UartRestartRxDMA(&huart2);
	}
	if (huart->Instance == UART5) {
		//等待DMA完全发送完成
		while (!__HAL_UART_GET_FLAG(&huart5, UART_FLAG_TC)) {
			; }
//		//继续延时0.1ms，保证发送数据电平完全恢复空闲
//		for (volatile uint32_t i = 0; i < 180000; i++) {
//			__NOP();
//		}
		(void)CPU2_UartRestartRxDMA(&huart5);
	}
}

/* DMA收满的数据视为溢出垃圾，立即关闭悬空状态并重新开始接收。 */
void HAL_UART_RxCpltCallback(UART_HandleTypeDef *huart)
{
	/* 空句柄无法识别外设，中断回调直接退出。 */
	if (huart == NULL) {
		return;
	}
	if ((huart->Instance == USART6) &&
		(SensorSafeUart6_OnRxCompleteFromIsr() != 0U)) {
		return;
	}
	if ((huart->Instance == USART1) ||
		(huart->Instance == USART2) ||
		(huart->Instance == UART4) ||
		(huart->Instance == UART5)) {
		(void)CPU2_UartRestartRxDMA(huart);
	}
}

/*
 * 函数用途：把USART6主动接收事件交给多参数V4模块记录。
 * 调用场景：Receive-to-IDLE DMA收到空闲、半满或收满事件时由HAL调用。
 * 关键约束：中断中只复制字节和切换缓冲，不执行CRC、浮点解析或打印。
 */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t size)
{
	if ((huart != NULL) && (huart->Instance == USART6) &&
		(SensorUart6Owner_Is(SENSOR_UART6_OWNER_DM4_V4_ACTIVE) != 0U)) {
		MULTIPARAM_V4_OnUartRxEventISR(size);
	}
}

/* UART硬件错误执行一次有界恢复，失败时保持IDLEIE关闭。 */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
	/* 空句柄无法识别外设，中断回调直接退出。 */
	if (huart == NULL) {
		return;
	}
    /*
    printf("串口硬件异常：外设=%p，错误=0x%08lX，进入原接收恢复流程\r\n",
        huart != NULL ? (void *)huart->Instance : NULL,
        huart != NULL ? (unsigned long)huart->ErrorCode : 0UL);
    */
	if ((huart->Instance == USART6) &&
		(SensorSafeUart6_OnErrorFromIsr() != 0U)) {
		return;
	}
	if ((huart->Instance == USART1) ||
		(huart->Instance == USART2) ||
		(huart->Instance == UART4) ||
		(huart->Instance == UART5)) {
		(void)CPU2_UartRestartRxDMA(huart);
	}
	if ((huart->Instance == USART6) &&
		(SensorUart6Owner_Is(SENSOR_UART6_OWNER_DM4_V4_ACTIVE) != 0U)) {
		MULTIPARAM_V4_OnUartErrorISR(huart->ErrorCode);
	}
}

/* USART6异步终止完成后由协议层在PendSV中恢复，不依赖阻塞主循环。 */
void HAL_UART_AbortReceiveCpltCallback(UART_HandleTypeDef *huart)
{
	if ((huart != NULL) && (huart->Instance == USART6) &&
		(SensorSafeUart6_OnAbortCompleteFromIsr() != 0U)) {
		return;
	}
	if ((huart != NULL) && (huart->Instance == USART6) &&
		(SensorUart6Owner_Is(SENSOR_UART6_OWNER_DM4_V4_ACTIVE) != 0U)) {
		MULTIPARAM_V4_OnUartAbortReceiveCompleteISR();
	}
}

/* USER CODE END 0 */

UART_HandleTypeDef huart4;
UART_HandleTypeDef huart5;
UART_HandleTypeDef huart8;
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart2;
UART_HandleTypeDef huart3;
UART_HandleTypeDef huart6;
DMA_HandleTypeDef hdma_uart4_rx;
DMA_HandleTypeDef hdma_uart5_rx;
DMA_HandleTypeDef hdma_uart5_tx;
DMA_HandleTypeDef hdma_usart1_rx;
DMA_HandleTypeDef hdma_usart2_rx;
DMA_HandleTypeDef hdma_usart2_tx;
DMA_HandleTypeDef hdma_usart6_tx;
DMA_HandleTypeDef hdma_usart6_rx;

/* UART4 init function */
void MX_UART4_Init(void)
{

  /* USER CODE BEGIN UART4_Init 0 */

  /* USER CODE END UART4_Init 0 */

  /* USER CODE BEGIN UART4_Init 1 */

  /* USER CODE END UART4_Init 1 */
  huart4.Instance = UART4;
  huart4.Init.BaudRate = 19200;
  huart4.Init.WordLength = UART_WORDLENGTH_8B;
  huart4.Init.StopBits = UART_STOPBITS_1;
  huart4.Init.Parity = UART_PARITY_NONE;
  huart4.Init.Mode = UART_MODE_TX_RX;
  huart4.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart4.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart4) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART4_Init 2 */
	(void)CPU2_UartRestartRxDMA(&huart4);
  /* USER CODE END UART4_Init 2 */

}
/* UART5 init function */
void MX_UART5_Init(void)
{

  /* USER CODE BEGIN UART5_Init 0 */

  /* USER CODE END UART5_Init 0 */

  /* USER CODE BEGIN UART5_Init 1 */

  /* USER CODE END UART5_Init 1 */
  huart5.Instance = UART5;
  huart5.Init.BaudRate = 115200;
  huart5.Init.WordLength = UART_WORDLENGTH_8B;
  huart5.Init.StopBits = UART_STOPBITS_1;
  huart5.Init.Parity = UART_PARITY_NONE;
  huart5.Init.Mode = UART_MODE_TX_RX;
  huart5.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart5.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart5) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART5_Init 2 */
	(void)CPU2_UartRestartRxDMA(&huart5);
  /* USER CODE END UART5_Init 2 */

}
/* UART8 init function */
void MX_UART8_Init(void)
{

  /* USER CODE BEGIN UART8_Init 0 */

  /* USER CODE END UART8_Init 0 */

  /* USER CODE BEGIN UART8_Init 1 */

  /* USER CODE END UART8_Init 1 */
  huart8.Instance = UART8;
  huart8.Init.BaudRate = 115200;
  huart8.Init.WordLength = UART_WORDLENGTH_8B;
  huart8.Init.StopBits = UART_STOPBITS_1;
  huart8.Init.Parity = UART_PARITY_NONE;
  huart8.Init.Mode = UART_MODE_TX_RX;
  huart8.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart8.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart8) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN UART8_Init 2 */

  /* USER CODE END UART8_Init 2 */

}
/* USART1 init function */

void MX_USART1_UART_Init(void)
{

  /* USER CODE BEGIN USART1_Init 0 */

  /* USER CODE END USART1_Init 0 */

  /* USER CODE BEGIN USART1_Init 1 */

  /* USER CODE END USART1_Init 1 */
  huart1.Instance = USART1;
  huart1.Init.BaudRate = 115200;
  huart1.Init.WordLength = UART_WORDLENGTH_8B;
  huart1.Init.StopBits = UART_STOPBITS_1;
  huart1.Init.Parity = UART_PARITY_NONE;
  huart1.Init.Mode = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART1_Init 2 */
	#if CPU2_USART1_COMMAND_RX_ENABLED
	(void)CPU2_UartRestartRxDMA(&huart1);
	#else
	__HAL_UART_DISABLE_IT(&huart1, UART_IT_IDLE);
	(void)HAL_UART_DMAStop(&huart1);
	HAL_NVIC_DisableIRQ(USART1_IRQn);
	#endif
  /* USER CODE END USART1_Init 2 */

}
/* USART2 init function */

void MX_USART2_UART_Init(void)
{

  /* USER CODE BEGIN USART2_Init 0 */

  /* USER CODE END USART2_Init 0 */

  /* USER CODE BEGIN USART2_Init 1 */

  /* USER CODE END USART2_Init 1 */
  huart2.Instance = USART2;
  huart2.Init.BaudRate = 1200;
  huart2.Init.WordLength = UART_WORDLENGTH_9B;
  huart2.Init.StopBits = UART_STOPBITS_1;
  huart2.Init.Parity = UART_PARITY_NONE;
  huart2.Init.Mode = UART_MODE_TX_RX;
  huart2.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart2.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart2) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART2_Init 2 */
	(void)CPU2_UartRestartRxDMA(&huart2);
  /* USER CODE END USART2_Init 2 */

}
/* USART3 init function */

void MX_USART3_UART_Init(void)
{

  /* USER CODE BEGIN USART3_Init 0 */

  /* USER CODE END USART3_Init 0 */

  /* USER CODE BEGIN USART3_Init 1 */

  /* USER CODE END USART3_Init 1 */
  huart3.Instance = USART3;
  huart3.Init.BaudRate = 115200;
  huart3.Init.WordLength = UART_WORDLENGTH_8B;
  huart3.Init.StopBits = UART_STOPBITS_1;
  huart3.Init.Parity = UART_PARITY_NONE;
  huart3.Init.Mode = UART_MODE_TX_RX;
  huart3.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart3.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart3) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART3_Init 2 */

  /* USER CODE END USART3_Init 2 */

}
/* USART6 init function */

void MX_USART6_UART_Init(void)
{

  /* USER CODE BEGIN USART6_Init 0 */

  /* USER CODE END USART6_Init 0 */

  /* USER CODE BEGIN USART6_Init 1 */

  /* USER CODE END USART6_Init 1 */
  huart6.Instance = USART6;
  huart6.Init.BaudRate = 9600;
  huart6.Init.WordLength = UART_WORDLENGTH_8B;
  huart6.Init.StopBits = UART_STOPBITS_1;
  huart6.Init.Parity = UART_PARITY_NONE;
  huart6.Init.Mode = UART_MODE_TX_RX;
  huart6.Init.HwFlowCtl = UART_HWCONTROL_NONE;
  huart6.Init.OverSampling = UART_OVERSAMPLING_16;
  if (HAL_UART_Init(&huart6) != HAL_OK)
  {
    Error_Handler();
  }
  /* USER CODE BEGIN USART6_Init 2 */

  /* USER CODE END USART6_Init 2 */

}

void HAL_UART_MspInit(UART_HandleTypeDef* uartHandle)
{

  GPIO_InitTypeDef GPIO_InitStruct = {0};
  if(uartHandle->Instance==UART4)
  {
  /* USER CODE BEGIN UART4_MspInit 0 */

  /* USER CODE END UART4_MspInit 0 */
    /* UART4 clock enable */
    __HAL_RCC_UART4_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**UART4 GPIO Configuration
    PA0/WKUP     ------> UART4_TX
    PA1     ------> UART4_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF8_UART4;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* UART4 DMA Init */
    /* UART4_RX Init */
    hdma_uart4_rx.Instance = DMA1_Stream2;
    hdma_uart4_rx.Init.Channel = DMA_CHANNEL_4;
    hdma_uart4_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_uart4_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_uart4_rx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_uart4_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_uart4_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_uart4_rx.Init.Mode = DMA_NORMAL;
    hdma_uart4_rx.Init.Priority = DMA_PRIORITY_LOW;
    hdma_uart4_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_uart4_rx) != HAL_OK)
    {
      Error_Handler();
    }

    __HAL_LINKDMA(uartHandle,hdmarx,hdma_uart4_rx);

    /* UART4 interrupt Init */
    HAL_NVIC_SetPriority(UART4_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(UART4_IRQn);
  /* USER CODE BEGIN UART4_MspInit 1 */

  /* USER CODE END UART4_MspInit 1 */
  }
  else if(uartHandle->Instance==UART5)
  {
  /* USER CODE BEGIN UART5_MspInit 0 */

  /* USER CODE END UART5_MspInit 0 */
    /* UART5 clock enable */
    __HAL_RCC_UART5_CLK_ENABLE();

    __HAL_RCC_GPIOC_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();
    /**UART5 GPIO Configuration
    PC12     ------> UART5_TX
    PD2     ------> UART5_RX
    */
    GPIO_InitStruct.Pin = CPU2_485_TXD5_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF8_UART5;
    HAL_GPIO_Init(CPU2_485_TXD5_GPIO_Port, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = CPU2_485_RXD5_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF8_UART5;
    HAL_GPIO_Init(CPU2_485_RXD5_GPIO_Port, &GPIO_InitStruct);

    /* UART5 DMA Init */
    /* UART5_RX Init */
    hdma_uart5_rx.Instance = DMA1_Stream0;
    hdma_uart5_rx.Init.Channel = DMA_CHANNEL_4;
    hdma_uart5_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_uart5_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_uart5_rx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_uart5_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_uart5_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_uart5_rx.Init.Mode = DMA_NORMAL;
    hdma_uart5_rx.Init.Priority = DMA_PRIORITY_LOW;
    hdma_uart5_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_uart5_rx) != HAL_OK)
    {
      Error_Handler();
    }

    __HAL_LINKDMA(uartHandle,hdmarx,hdma_uart5_rx);

    /* UART5_TX Init */
    hdma_uart5_tx.Instance = DMA1_Stream7;
    hdma_uart5_tx.Init.Channel = DMA_CHANNEL_4;
    hdma_uart5_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_uart5_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_uart5_tx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_uart5_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_uart5_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_uart5_tx.Init.Mode = DMA_NORMAL;
    hdma_uart5_tx.Init.Priority = DMA_PRIORITY_LOW;
    hdma_uart5_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_uart5_tx) != HAL_OK)
    {
      Error_Handler();
    }

    __HAL_LINKDMA(uartHandle,hdmatx,hdma_uart5_tx);

    /* UART5 interrupt Init */
    HAL_NVIC_SetPriority(UART5_IRQn, 2, 0);
    HAL_NVIC_EnableIRQ(UART5_IRQn);
  /* USER CODE BEGIN UART5_MspInit 1 */

  /* USER CODE END UART5_MspInit 1 */
  }
  else if(uartHandle->Instance==UART8)
  {
  /* USER CODE BEGIN UART8_MspInit 0 */

  /* USER CODE END UART8_MspInit 0 */
    /* UART8 clock enable */
    __HAL_RCC_UART8_CLK_ENABLE();

    __HAL_RCC_GPIOE_CLK_ENABLE();
    /**UART8 GPIO Configuration
    PE0     ------> UART8_RX
    PE1     ------> UART8_TX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_0|GPIO_PIN_1;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF8_UART8;
    HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

  /* USER CODE BEGIN UART8_MspInit 1 */

  /* USER CODE END UART8_MspInit 1 */
  }
  else if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspInit 0 */

  /* USER CODE END USART1_MspInit 0 */
    /* USART1 clock enable */
    __HAL_RCC_USART1_CLK_ENABLE();

    __HAL_RCC_GPIOA_CLK_ENABLE();
    /**USART1 GPIO Configuration
    PA9     ------> USART1_TX
    PA10     ------> USART1_RX
    */
    GPIO_InitStruct.Pin = DEBUG_TXD1_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    GPIO_InitStruct.Pin = DEBUG_RXD1_Pin;
    GPIO_InitStruct.Pull = GPIO_PULLUP;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);

    /* USART1 DMA Init */
    /* USART1_RX Init */
    hdma_usart1_rx.Instance = DMA2_Stream2;
    hdma_usart1_rx.Init.Channel = DMA_CHANNEL_4;
    hdma_usart1_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_usart1_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart1_rx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart1_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart1_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart1_rx.Init.Mode = DMA_NORMAL;
    hdma_usart1_rx.Init.Priority = DMA_PRIORITY_LOW;
    hdma_usart1_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_usart1_rx) != HAL_OK)
    {
      Error_Handler();
    }

    __HAL_LINKDMA(uartHandle,hdmarx,hdma_usart1_rx);

    /* USART1 interrupt Init */
    HAL_NVIC_SetPriority(USART1_IRQn, 4, 0);
    HAL_NVIC_EnableIRQ(USART1_IRQn);
  /* USER CODE BEGIN USART1_MspInit 1 */

  /* USER CODE END USART1_MspInit 1 */
  }
  else if(uartHandle->Instance==USART2)
  {
  /* USER CODE BEGIN USART2_MspInit 0 */

  /* USER CODE END USART2_MspInit 0 */
    /* USART2 clock enable */
    __HAL_RCC_USART2_CLK_ENABLE();

    __HAL_RCC_GPIOD_CLK_ENABLE();
    /**USART2 GPIO Configuration
    PD5     ------> USART2_TX
    PD6     ------> USART2_RX
    */
    GPIO_InitStruct.Pin = HART_TXD2_Pin|HART_RXD2_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART2;
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

    /* USART2 DMA Init */
    /* USART2_RX Init */
    hdma_usart2_rx.Instance = DMA1_Stream5;
    hdma_usart2_rx.Init.Channel = DMA_CHANNEL_4;
    hdma_usart2_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_usart2_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart2_rx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart2_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart2_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart2_rx.Init.Mode = DMA_NORMAL;
    hdma_usart2_rx.Init.Priority = DMA_PRIORITY_LOW;
    hdma_usart2_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_usart2_rx) != HAL_OK)
    {
      Error_Handler();
    }

    __HAL_LINKDMA(uartHandle,hdmarx,hdma_usart2_rx);

    /* USART2_TX Init */
    hdma_usart2_tx.Instance = DMA1_Stream6;
    hdma_usart2_tx.Init.Channel = DMA_CHANNEL_4;
    hdma_usart2_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_usart2_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart2_tx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart2_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart2_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart2_tx.Init.Mode = DMA_NORMAL;
    hdma_usart2_tx.Init.Priority = DMA_PRIORITY_LOW;
    hdma_usart2_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_usart2_tx) != HAL_OK)
    {
      Error_Handler();
    }

    __HAL_LINKDMA(uartHandle,hdmatx,hdma_usart2_tx);

    /* USART2 interrupt Init */
    HAL_NVIC_SetPriority(USART2_IRQn, 4, 0);
    HAL_NVIC_EnableIRQ(USART2_IRQn);
  /* USER CODE BEGIN USART2_MspInit 1 */

  /* USER CODE END USART2_MspInit 1 */
  }
  else if(uartHandle->Instance==USART3)
  {
  /* USER CODE BEGIN USART3_MspInit 0 */

  /* USER CODE END USART3_MspInit 0 */
    /* USART3 clock enable */
    __HAL_RCC_USART3_CLK_ENABLE();

    __HAL_RCC_GPIOD_CLK_ENABLE();
    /**USART3 GPIO Configuration
    PD8     ------> USART3_TX
    PD9     ------> USART3_RX
    */
    GPIO_InitStruct.Pin = GPIO_PIN_8|GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART3;
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

  /* USER CODE BEGIN USART3_MspInit 1 */

  /* USER CODE END USART3_MspInit 1 */
  }
  else if(uartHandle->Instance==USART6)
  {
  /* USER CODE BEGIN USART6_MspInit 0 */

  /* USER CODE END USART6_MspInit 0 */
    /* USART6 clock enable */
    __HAL_RCC_USART6_CLK_ENABLE();

    __HAL_RCC_GPIOC_CLK_ENABLE();
    /**USART6 GPIO Configuration
    PC6     ------> USART6_TX
    PC7     ------> USART6_RX
    */
    GPIO_InitStruct.Pin = SENSOR_TXD6_Pin|SENSOR_RXD6_Pin;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF8_USART6;
    HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

    /* USART6 DMA Init */
    /* USART6_TX Init */
    hdma_usart6_tx.Instance = DMA2_Stream6;
    hdma_usart6_tx.Init.Channel = DMA_CHANNEL_5;
    hdma_usart6_tx.Init.Direction = DMA_MEMORY_TO_PERIPH;
    hdma_usart6_tx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart6_tx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart6_tx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart6_tx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart6_tx.Init.Mode = DMA_NORMAL;
    hdma_usart6_tx.Init.Priority = DMA_PRIORITY_LOW;
    hdma_usart6_tx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_usart6_tx) != HAL_OK)
    {
      Error_Handler();
    }

    __HAL_LINKDMA(uartHandle,hdmatx,hdma_usart6_tx);

    /* USART6_RX Init */
    hdma_usart6_rx.Instance = DMA2_Stream1;
    hdma_usart6_rx.Init.Channel = DMA_CHANNEL_5;
    hdma_usart6_rx.Init.Direction = DMA_PERIPH_TO_MEMORY;
    hdma_usart6_rx.Init.PeriphInc = DMA_PINC_DISABLE;
    hdma_usart6_rx.Init.MemInc = DMA_MINC_ENABLE;
    hdma_usart6_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_usart6_rx.Init.MemDataAlignment = DMA_MDATAALIGN_BYTE;
    hdma_usart6_rx.Init.Mode = DMA_NORMAL;
    hdma_usart6_rx.Init.Priority = DMA_PRIORITY_LOW;
    hdma_usart6_rx.Init.FIFOMode = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_usart6_rx) != HAL_OK)
    {
      Error_Handler();
    }

    __HAL_LINKDMA(uartHandle,hdmarx,hdma_usart6_rx);

    /* USART6 interrupt Init */
    HAL_NVIC_SetPriority(USART6_IRQn, 1, 0);
    HAL_NVIC_EnableIRQ(USART6_IRQn);
  /* USER CODE BEGIN USART6_MspInit 1 */

  /* USER CODE END USART6_MspInit 1 */
  }
}

void HAL_UART_MspDeInit(UART_HandleTypeDef* uartHandle)
{

  if(uartHandle->Instance==UART4)
  {
  /* USER CODE BEGIN UART4_MspDeInit 0 */

  /* USER CODE END UART4_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_UART4_CLK_DISABLE();

    /**UART4 GPIO Configuration
    PA0/WKUP     ------> UART4_TX
    PA1     ------> UART4_RX
    */
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_0|GPIO_PIN_1);

    /* UART4 DMA DeInit */
    HAL_DMA_DeInit(uartHandle->hdmarx);

    /* UART4 interrupt Deinit */
    HAL_NVIC_DisableIRQ(UART4_IRQn);
  /* USER CODE BEGIN UART4_MspDeInit 1 */

  /* USER CODE END UART4_MspDeInit 1 */
  }
  else if(uartHandle->Instance==UART5)
  {
  /* USER CODE BEGIN UART5_MspDeInit 0 */

  /* USER CODE END UART5_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_UART5_CLK_DISABLE();

    /**UART5 GPIO Configuration
    PC12     ------> UART5_TX
    PD2     ------> UART5_RX
    */
    HAL_GPIO_DeInit(CPU2_485_TXD5_GPIO_Port, CPU2_485_TXD5_Pin);

    HAL_GPIO_DeInit(CPU2_485_RXD5_GPIO_Port, CPU2_485_RXD5_Pin);

    /* UART5 DMA DeInit */
    HAL_DMA_DeInit(uartHandle->hdmarx);
    HAL_DMA_DeInit(uartHandle->hdmatx);

    /* UART5 interrupt Deinit */
    HAL_NVIC_DisableIRQ(UART5_IRQn);
  /* USER CODE BEGIN UART5_MspDeInit 1 */

  /* USER CODE END UART5_MspDeInit 1 */
  }
  else if(uartHandle->Instance==UART8)
  {
  /* USER CODE BEGIN UART8_MspDeInit 0 */

  /* USER CODE END UART8_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_UART8_CLK_DISABLE();

    /**UART8 GPIO Configuration
    PE0     ------> UART8_RX
    PE1     ------> UART8_TX
    */
    HAL_GPIO_DeInit(GPIOE, GPIO_PIN_0|GPIO_PIN_1);

  /* USER CODE BEGIN UART8_MspDeInit 1 */

  /* USER CODE END UART8_MspDeInit 1 */
  }
  else if(uartHandle->Instance==USART1)
  {
  /* USER CODE BEGIN USART1_MspDeInit 0 */

  /* USER CODE END USART1_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART1_CLK_DISABLE();

    /**USART1 GPIO Configuration
    PA9     ------> USART1_TX
    PA10     ------> USART1_RX
    */
    HAL_GPIO_DeInit(GPIOA, DEBUG_TXD1_Pin|DEBUG_RXD1_Pin);

    /* USART1 DMA DeInit */
    HAL_DMA_DeInit(uartHandle->hdmarx);

    /* USART1 interrupt Deinit */
    HAL_NVIC_DisableIRQ(USART1_IRQn);
  /* USER CODE BEGIN USART1_MspDeInit 1 */

  /* USER CODE END USART1_MspDeInit 1 */
  }
  else if(uartHandle->Instance==USART2)
  {
  /* USER CODE BEGIN USART2_MspDeInit 0 */

  /* USER CODE END USART2_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART2_CLK_DISABLE();

    /**USART2 GPIO Configuration
    PD5     ------> USART2_TX
    PD6     ------> USART2_RX
    */
    HAL_GPIO_DeInit(GPIOD, HART_TXD2_Pin|HART_RXD2_Pin);

    /* USART2 DMA DeInit */
    HAL_DMA_DeInit(uartHandle->hdmarx);
    HAL_DMA_DeInit(uartHandle->hdmatx);

    /* USART2 interrupt Deinit */
    HAL_NVIC_DisableIRQ(USART2_IRQn);
  /* USER CODE BEGIN USART2_MspDeInit 1 */

  /* USER CODE END USART2_MspDeInit 1 */
  }
  else if(uartHandle->Instance==USART3)
  {
  /* USER CODE BEGIN USART3_MspDeInit 0 */

  /* USER CODE END USART3_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART3_CLK_DISABLE();

    /**USART3 GPIO Configuration
    PD8     ------> USART3_TX
    PD9     ------> USART3_RX
    */
    HAL_GPIO_DeInit(GPIOD, GPIO_PIN_8|GPIO_PIN_9);

  /* USER CODE BEGIN USART3_MspDeInit 1 */

  /* USER CODE END USART3_MspDeInit 1 */
  }
  else if(uartHandle->Instance==USART6)
  {
  /* USER CODE BEGIN USART6_MspDeInit 0 */

  /* USER CODE END USART6_MspDeInit 0 */
    /* Peripheral clock disable */
    __HAL_RCC_USART6_CLK_DISABLE();

    /**USART6 GPIO Configuration
    PC6     ------> USART6_TX
    PC7     ------> USART6_RX
    */
    HAL_GPIO_DeInit(GPIOC, SENSOR_TXD6_Pin|SENSOR_RXD6_Pin);

    /* USART6 DMA DeInit */
    HAL_DMA_DeInit(uartHandle->hdmatx);
    HAL_DMA_DeInit(uartHandle->hdmarx);

    /* USART6 interrupt Deinit */
    HAL_NVIC_DisableIRQ(USART6_IRQn);
  /* USER CODE BEGIN USART6_MspDeInit 1 */

  /* USER CODE END USART6_MspDeInit 1 */
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
