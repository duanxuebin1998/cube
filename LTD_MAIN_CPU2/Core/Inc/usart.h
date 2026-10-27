/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.h
  * @brief   This file contains all the function prototypes for
  *          the usart.c file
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
/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __USART_H__
#define __USART_H__

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "main.h"

/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

extern UART_HandleTypeDef huart4;

extern UART_HandleTypeDef huart5;

extern UART_HandleTypeDef huart8;

extern UART_HandleTypeDef huart1;

extern UART_HandleTypeDef huart2;

extern UART_HandleTypeDef huart3;

extern UART_HandleTypeDef huart6;

/* USER CODE BEGIN Private defines */
#define USART1_RX_BUF_SIZE 512
extern volatile uint16_t USART1_RX_LEN;             /* 接收一帧数据的长度。 */
extern uint8_t USART1_RX_BUF[USART1_RX_BUF_SIZE];   // 接收数据缓冲区

#define USART2_RX_BUF_SIZE 512
extern volatile uint16_t USART2_RX_LEN;             /* 接收一帧数据的长度。 */
extern volatile uint8_t USART2_TX_LEN;              // 发送一帧数据的长度
extern uint8_t USART2_RX_BUF[USART2_RX_BUF_SIZE];   // 接收数据缓冲区
extern uint8_t USART2_TX_BUF[USART2_RX_BUF_SIZE];   // 发送数据缓冲区

#define USART4_RX_BUF_SIZE 512
extern volatile uint16_t USART4_RX_LEN;             /* 接收一帧数据的长度。 */
extern uint8_t USART4_RX_BUF[USART4_RX_BUF_SIZE];   // 接收数据缓冲区

#define UART5_RX_BUF_SIZE 512
extern volatile uint16_t UART5_RX_LEN;              // 接收一帧数据的长度
extern uint8_t UART5_RX_BUF[UART5_RX_BUF_SIZE];     // 接收数据缓冲区
/* USER CODE END Private defines */

void MX_UART4_Init(void);
void MX_UART5_Init(void);
void MX_UART8_Init(void);
void MX_USART1_UART_Init(void);
void MX_USART2_UART_Init(void);
void MX_USART3_UART_Init(void);
void MX_USART6_UART_Init(void);

/* USER CODE BEGIN Prototypes */
/* printf同步发送整段数据；ISR或屏蔽态丢弃，线程发送失败返回-1，不递归打印。 */
int CPU2_DebugUartWrite(const char *data, int length);

/* 统一按“DMA启动成功后再开启IDLEIE”的顺序恢复指定接收端口。 */
bool CPU2_UartRestartRxDMA(UART_HandleTypeDef *huart);

/* TIM4只检查恢复条件并触发PendSV，不在高优先级定时中断内调用HAL重启。 */
void CPU2_UartRecoveryPollFromTim4Isr(void);

/* PendSV在不依赖CPU2主循环的前提下执行到期的UART接收恢复。 */
void CPU2_UartServicePendingRecovery(void);


/* USER CODE END Prototypes */

#ifdef __cplusplus
}
#endif

#endif /* __USART_H__ */

