/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file    stm32f4xx_it.c
 * @brief   Interrupt Service Routines.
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
#include "main.h"
#include "stm32f4xx_it.h"
/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "weight.h"
#include "hart.h"
#include "hostcommu.h"
#include "stateformodbus.h"
#include "iwdg.h"
#include "serial_command.h"
#include "AS5145.h"
#include "encoder.h"
#include "adc.h"
#include "power_monitor.h"
#include "fault_manager.h"
#include "system_parameter.h"
#include "Protocols/Dm4/V4/multiparam_v4_communication.h"
#include "Protocols/Dm4/V4/multiparam_v4_measurement.h"
#include "../../Services/Relay/relay_output.h"
#include "../../Services/AoOutput/ao_output.h"
#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
#include "app_sensor_safe_bench.h"
#endif
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN TD */

/* USER CODE END TD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

#define UART4_WEIGHT_HIGH_IDX  19u
#define UART4_WEIGHT_LOW_IDX   20u
#define UART4_NEWHALL_FRAME_LEN 22u
#define UART4_NEWHALL_HEADER_0  0xCCu
#define UART4_NEWHALL_HEADER_1  0x03u
#define UART4_NEWHALL_HEADER_2  0x83u
#define UART4_TEMPERATURE_B3_IDX 15u
#define UART4_TEMPERATURE_B2_IDX 16u
#define UART4_TEMPERATURE_B1_IDX 17u
#define UART4_TEMPERATURE_B0_IDX 18u
#define UART4_BCC_IDX             21u
#define CPU2_TIM4_BUSINESS_DIVIDER  8U

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/
/* USER CODE BEGIN PV */

static volatile uint8_t s_hart_frame_pending = 0U;
static volatile uint8_t s_hostcommu_frame_pending = 0U;
static uint8_t s_tim4_business_tick_count = 0U;

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
/* USER CODE BEGIN PFP */

static void CPU2_ProcessDeferredUartFrames(void);

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/*
 * 函数用途：统一校验Newhall称重响应候选帧的固定长度、帧头和BCC。
 * 调用场景：UART4空闲中断取得DMA候选帧后、更新重量和通信存活状态前调用。
 * 关键约束：坏帧不得更新重量、温度、接收时间或清除通信超时。
 */
static bool UART4_NewhallFrameIsValid(uint16_t rx_len)
{
	uint8_t bcc = 0U;
	uint16_t index;

	if ((rx_len != UART4_NEWHALL_FRAME_LEN) ||
	    (USART4_RX_BUF[0] != UART4_NEWHALL_HEADER_0) ||
	    (USART4_RX_BUF[1] != UART4_NEWHALL_HEADER_1) ||
	    (USART4_RX_BUF[2] != UART4_NEWHALL_HEADER_2)) {
		return false;
	}

	for (index = 0U; index < UART4_BCC_IDX; index++) {
		bcc ^= USART4_RX_BUF[index];
	}

	return bcc == USART4_RX_BUF[UART4_BCC_IDX];
}

/*
 * 函数用途：从合法Newhall称重响应帧提取扭力模块温度原始位。
 * 调用场景：UART4候选帧通过统一长度、帧头和BCC校验后调用。
 * 关键约束：仅组合字节并写入32位快照，不在中断中执行浮点运算、打印或阻塞。
 */
static void UART4_UpdateTorqueTemperatureFromFrame(void)
{
	uint32_t temperature_bits;

	temperature_bits = ((uint32_t)USART4_RX_BUF[UART4_TEMPERATURE_B3_IDX] << 24) |
	                   ((uint32_t)USART4_RX_BUF[UART4_TEMPERATURE_B2_IDX] << 16) |
	                   ((uint32_t)USART4_RX_BUF[UART4_TEMPERATURE_B1_IDX] << 8) |
	                   (uint32_t)USART4_RX_BUF[UART4_TEMPERATURE_B0_IDX];
	if ((temperature_bits & 0x7F800000UL) == 0x7F800000UL) {
        /* 中断调试预留：扭力模块温度非有限值；默认禁用，启用条件及打印时序后续确认。
        printf("扭力模块温度拒收：非有限浮点数，原始位=0x%08lX\r\n",
               (unsigned long)temperature_bits);
        */
		return;
	}

	g_measurement.debug_data.torque_temperature_bits = temperature_bits;
}

static void UART4_UpdateWeightFromFrame(uint16_t rx_len)
{
	uint8_t high_byte;
	uint8_t low_byte;

	if (!UART4_NewhallFrameIsValid(rx_len)) {
        /* 中断调试预留：称重帧拒收；默认禁用，启用条件及打印时序后续确认。
        printf("扭力帧拒收：固定长度、帧头或BCC校验未通过，长度=%u，期望长度=22\r\n",
               (unsigned int)rx_len);
        */
		return;
	}

	high_byte = USART4_RX_BUF[UART4_WEIGHT_HIGH_IDX];
	low_byte = USART4_RX_BUF[UART4_WEIGHT_LOW_IDX];
	g_weight = (int16_t)((high_byte << 8) | low_byte);
	weight_parament.current_weight = weight_parament.empty_weight - g_weight;
	Weight_Update(weight_parament.current_weight);
	Weight_MarkFrameReceived();
	UART4_UpdateTorqueTemperatureFromFrame();
}

/*
 * 函数用途：严格校验CPU2板间Modbus请求帧的长度字段。
 * 调用场景：UART5 IDLE收帧后、进入业务解析前。
 * 关键约束：只拒绝畸形帧，不改变03、04、10功能码及合法帧业务语义。
 */
static bool CPU2_HostModbusFrameShapeIsValid(const uint8_t *frame, uint16_t length)
{
	uint16_t quantity;
	uint16_t expected_length;

	if ((frame == NULL) || (length < 2U)) {
		return false;
	}

	if ((frame[1] == FUNCTIONCODE_READ_HOLDREGISTER) ||
		(frame[1] == FUNCTIONCODE_READ_INPUTREGISTER)) {
		if (length != 8U) {
			return false;
		}
		quantity = ((uint16_t)frame[4] << 8) | (uint16_t)frame[5];
		return (quantity >= 1U) && (quantity <= 125U);
	}

	if (frame[1] == FUNCTIONCODE_WRITE_MULREGISTER) {
		uint8_t byte_count;

		if (length < 9U) {
			return false;
		}
		quantity = ((uint16_t)frame[4] << 8) | (uint16_t)frame[5];
		byte_count = frame[6];
		expected_length = (uint16_t)(9U + (uint16_t)byte_count);
		return (quantity >= 1U) &&
			(quantity <= 123U) &&
			((uint16_t)byte_count == (uint16_t)(quantity * 2U)) &&
			(length == expected_length);
	}

	/* 未支持功能码仍保留原异常应答流程，但必须具备固定请求头和CRC。 */
	return length == 8U;
}

/*
 * 函数用途：校验HART长短帧声明长度与DMA实际长度一致。
 * 调用场景：USART2 IDLE收帧后、进入既有HART解析器前。
 * 关键约束：不改变命令、地址或BCC判定，只阻止短帧读取DMA缓冲区旧数据。
 */
static bool CPU2_HartFrameShapeIsValid(const uint8_t *frame, uint16_t length)
{
	uint16_t expected_length;

	if ((frame == NULL) || (length == 0U) || (length > MAXREVEIVECNT)) {
		return false;
	}

	if (frame[0] == (uint8_t)IS_SHORT_FRAME) {
		if (length < 5U) {
			return false;
		}
		expected_length = (uint16_t)frame[3] + 5U;
		return length == expected_length;
	}

	if (frame[0] == (uint8_t)IS_LONG_FRAME) {
		if (length < 9U) {
			return false;
		}
		expected_length = (uint16_t)frame[7] + 9U;
		return length == expected_length;
	}

	return false;
}

/*
 * 函数用途：在最低优先级PendSV中执行HART和板间Modbus业务解析。
 * 调用场景：对应UART中断完成收帧并置位待处理标志后。
 * 关键约束：不依赖CPU2阻塞式主循环；UART中断只收帧和投递，业务应答顺序保持不变。
 */
static void CPU2_ProcessDeferredUartFrames(void)
{
	if (s_hostcommu_frame_pending != 0U) {
		s_hostcommu_frame_pending = 0U;
		if (CPU2_HostModbusFrameShapeIsValid(UART5_RX_BUF, UART5_RX_LEN)) {
			HostCommuProcess(UART5_RX_BUF, UART5_RX_LEN);
		} else {
            /* 中断调试预留：板间请求形状拒绝；默认禁用，启用条件及打印时序后续确认。
            printf("板间请求拒收：长度或数量不匹配，长度=%u\r\n",
                   (unsigned int)UART5_RX_LEN);
            */
			UART5_RX_LEN = 0U;
			(void)CPU2_UartRestartRxDMA(&huart5);
		}
	}

	if (s_hart_frame_pending != 0U) {
		s_hart_frame_pending = 0U;
		USART2_TX_LEN = 0U;
		if (CPU2_HartFrameShapeIsValid(USART2_RX_BUF, USART2_RX_LEN)) {
            const uint8_t result = HartCommunicationProcess(USART2_RX_BUF, USART2_TX_BUF, &USART2_TX_LEN);
            if (result != 0U) {
                /* 中断调试预留：HART解析拒绝；默认禁用，启用条件及打印时序后续确认。
                printf("HART解析拒绝：返回=%u，长度=%u\r\n",
                       (unsigned int)result, (unsigned int)USART2_RX_LEN);
                */
            }
		} else {
            /* 中断调试预留：HART帧形状拒绝；默认禁用，启用条件及打印时序后续确认。
            printf("HART帧拒收：声明长度与实际不符或定界符非法，长度=%u\r\n",
                   (unsigned int)USART2_RX_LEN);
            */
        }

		if (USART2_TX_LEN > 0U) {
			HAL_GPIO_WritePin(HART_RTS_GPIO_Port, HART_RTS_Pin, GPIO_PIN_RESET);
            const HAL_StatusTypeDef tx_result = HAL_UART_Transmit_DMA(&huart2, USART2_TX_BUF, USART2_TX_LEN);
            if (tx_result != HAL_OK) {
                /* 中断调试预留：HART响应DMA启动失败；默认禁用，启用条件及打印时序后续确认。
                printf("HART响应DMA启动失败：HAL=%lu，长度=%u，UART错误=0x%08lX\r\n",
                       (unsigned long)tx_result, (unsigned int)USART2_TX_LEN, (unsigned long)huart2.ErrorCode);
                */
				(void)CPU2_UartRestartRxDMA(&huart2);
			}
		} else {
			(void)CPU2_UartRestartRxDMA(&huart2);
		}
	}
}

/* USER CODE END 0 */

/* External variables --------------------------------------------------------*/
extern DMA_HandleTypeDef hdma_spi5_rx;
extern TIM_HandleTypeDef htim1;
extern TIM_HandleTypeDef htim4;
extern DMA_HandleTypeDef hdma_uart4_rx;
extern DMA_HandleTypeDef hdma_uart5_rx;
extern DMA_HandleTypeDef hdma_uart5_tx;
extern DMA_HandleTypeDef hdma_usart1_rx;
extern DMA_HandleTypeDef hdma_usart2_rx;
extern DMA_HandleTypeDef hdma_usart2_tx;
extern DMA_HandleTypeDef hdma_usart6_tx;
extern DMA_HandleTypeDef hdma_usart6_rx;
extern UART_HandleTypeDef huart4;
extern UART_HandleTypeDef huart5;
extern UART_HandleTypeDef huart1;
extern UART_HandleTypeDef huart2;
extern UART_HandleTypeDef huart6;
/* USER CODE BEGIN EV */

/* USER CODE END EV */

/******************************************************************************/
/*           Cortex-M4 Processor Interruption and Exception Handlers          */
/******************************************************************************/
/**
  * @brief This function handles Non maskable interrupt.
  */
void NMI_Handler(void)
{
  /* USER CODE BEGIN NonMaskableInt_IRQn 0 */
  /* 中断调试预留：NMI异常入口；默认禁用，启用条件及打印时序后续确认。
  printf("CPU异常：NMI，HFSR=0x%08lX，CFSR=0x%08lX，BFAR=0x%08lX，MMFAR=0x%08lX\r\n",
         (unsigned long)SCB->HFSR, (unsigned long)SCB->CFSR, (unsigned long)SCB->BFAR, (unsigned long)SCB->MMFAR);
  */

  /* USER CODE END NonMaskableInt_IRQn 0 */
  /* USER CODE BEGIN NonMaskableInt_IRQn 1 */
	while (1) {
	}
  /* USER CODE END NonMaskableInt_IRQn 1 */
}

/**
  * @brief This function handles Hard fault interrupt.
  */
void HardFault_Handler(void)
{
  /* USER CODE BEGIN HardFault_IRQn 0 */
  /* 中断调试预留：HardFault异常入口；默认禁用，启用条件及打印时序后续确认。
  printf("CPU异常：HardFault，HFSR=0x%08lX，CFSR=0x%08lX，BFAR=0x%08lX，MMFAR=0x%08lX\r\n",
         (unsigned long)SCB->HFSR, (unsigned long)SCB->CFSR, (unsigned long)SCB->BFAR, (unsigned long)SCB->MMFAR);
  */

  /* USER CODE END HardFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_HardFault_IRQn 0 */
    /* USER CODE END W1_HardFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Memory management fault.
  */
void MemManage_Handler(void)
{
  /* USER CODE BEGIN MemoryManagement_IRQn 0 */
  /* 中断调试预留：MemManage异常入口；默认禁用，启用条件及打印时序后续确认。
  printf("CPU异常：MemManage，HFSR=0x%08lX，CFSR=0x%08lX，BFAR=0x%08lX，MMFAR=0x%08lX\r\n",
         (unsigned long)SCB->HFSR, (unsigned long)SCB->CFSR, (unsigned long)SCB->BFAR, (unsigned long)SCB->MMFAR);
  */

  /* USER CODE END MemoryManagement_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_MemoryManagement_IRQn 0 */
    /* USER CODE END W1_MemoryManagement_IRQn 0 */
  }
}

/**
  * @brief This function handles Pre-fetch fault, memory access fault.
  */
void BusFault_Handler(void)
{
  /* USER CODE BEGIN BusFault_IRQn 0 */
  /* 中断调试预留：BusFault异常入口；默认禁用，启用条件及打印时序后续确认。
  printf("CPU异常：BusFault，HFSR=0x%08lX，CFSR=0x%08lX，BFAR=0x%08lX，MMFAR=0x%08lX\r\n",
         (unsigned long)SCB->HFSR, (unsigned long)SCB->CFSR, (unsigned long)SCB->BFAR, (unsigned long)SCB->MMFAR);
  */

  /* USER CODE END BusFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_BusFault_IRQn 0 */
    /* USER CODE END W1_BusFault_IRQn 0 */
  }
}

/**
  * @brief This function handles Undefined instruction or illegal state.
  */
void UsageFault_Handler(void)
{
  /* USER CODE BEGIN UsageFault_IRQn 0 */
  /* 中断调试预留：UsageFault异常入口；默认禁用，启用条件及打印时序后续确认。
  printf("CPU异常：UsageFault，HFSR=0x%08lX，CFSR=0x%08lX，BFAR=0x%08lX，MMFAR=0x%08lX\r\n",
         (unsigned long)SCB->HFSR, (unsigned long)SCB->CFSR, (unsigned long)SCB->BFAR, (unsigned long)SCB->MMFAR);
  */

  /* USER CODE END UsageFault_IRQn 0 */
  while (1)
  {
    /* USER CODE BEGIN W1_UsageFault_IRQn 0 */
    /* USER CODE END W1_UsageFault_IRQn 0 */
  }
}

/**
  * @brief This function handles System service call via SWI instruction.
  */
void SVC_Handler(void)
{
  /* USER CODE BEGIN SVCall_IRQn 0 */

  /* USER CODE END SVCall_IRQn 0 */
  /* USER CODE BEGIN SVCall_IRQn 1 */

  /* USER CODE END SVCall_IRQn 1 */
}

/**
  * @brief This function handles Debug monitor.
  */
void DebugMon_Handler(void)
{
  /* USER CODE BEGIN DebugMonitor_IRQn 0 */

  /* USER CODE END DebugMonitor_IRQn 0 */
  /* USER CODE BEGIN DebugMonitor_IRQn 1 */

  /* USER CODE END DebugMonitor_IRQn 1 */
}

/**
  * @brief This function handles Pendable request for system service.
  */
void PendSV_Handler(void)
{
  /* USER CODE BEGIN PendSV_IRQn 0 */

  uint32_t v4_quality_error;

  /* USER CODE END PendSV_IRQn 0 */
  /* USER CODE BEGIN PendSV_IRQn 1 */
  /*
   * 先消费SSI事件更新RAM累计位置，再提交对应编码器快照；
   * 多参数V4主动帧随后在有界PendSV中解包并直接发布运行数据；
   * AO和CPU2通信延后服务最后执行，所有处理都必须保持有界。
   */
  AS5145_ProcessDeferred();
  Encoder_ProcessDeferredPersistence();
  if (MULTIPARAM_V4_ProcessDeferredPendSV() != 0U) {
    (void)MULTIPARAM_V4_MeasurementProcessDeferred();
  }
  /*
   * Take 会原子消费一次待处理质量故障；非零结果必须无条件交给 FaultManager。
   * 当前公开错误可能属于同步业务或其它异步来源，来源优先级只能由故障管理器统一仲裁。
   */
  v4_quality_error = MULTIPARAM_V4_TakeQualityError();
  if (v4_quality_error != (uint32_t)NO_ERROR) {
    FaultManager_LatchAsyncError(FAULT_ASYNC_SOURCE_V4_QUALITY, v4_quality_error);
  }
  (void)AoOutput_ProcessPendingTimerRefresh();
  CPU2_ProcessDeferredUartFrames();
  CPU2_UartServicePendingRecovery();
  /* USER CODE END PendSV_IRQn 1 */
}

/**
  * @brief This function handles System tick timer.
  */
void SysTick_Handler(void)
{
  /* USER CODE BEGIN SysTick_IRQn 0 */

  /* USER CODE END SysTick_IRQn 0 */
  HAL_IncTick();
#if ((defined(CPU2_INTERFACE_LEVEL_HOST) && (CPU2_INTERFACE_LEVEL_HOST == 1)) || (defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)))
  /* RAM-only registration; deferred thread/PendSV service owns all SPI I/O. */
  AoOutput_EngineeringMaintenanceTickFromSysTickIsr();
#endif
  /* USER CODE BEGIN SysTick_IRQn 1 */
  /* 1ms周期只检查寄存器和RAM状态、执行硬门禁及挂起延后任务。 */
  PowerMonitor_TickFromISR();
  /* V4节拍只检查到期条件并挂起PendSV，不在SysTick中停止DMA、解包或打印。 */
  MULTIPARAM_V4_TickFromISR();
  /* USER CODE END SysTick_IRQn 1 */
}

/**
  * @brief This function handles ADC global interrupt.
  */
void ADC_IRQHandler(void)
{
  /* USER CODE BEGIN ADC_IRQn 0 */

  /* USER CODE END ADC_IRQn 0 */
  HAL_ADC_IRQHandler(&hadc1);
  /* USER CODE BEGIN ADC_IRQn 1 */

  /* USER CODE END ADC_IRQn 1 */
}

/******************************************************************************/
/* STM32F4xx Peripheral Interrupt Handlers                                    */
/* Add here the Interrupt Handlers for the used peripherals.                  */
/* For the available peripheral interrupt handler names,                      */
/* please refer to the startup file (startup_stm32f4xx.s).                    */
/******************************************************************************/

/**
  * @brief This function handles DMA1 stream0 global interrupt.
  */
void DMA1_Stream0_IRQHandler(void)
{
  /* USER CODE BEGIN DMA1_Stream0_IRQn 0 */

  /* USER CODE END DMA1_Stream0_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_uart5_rx);
  /* USER CODE BEGIN DMA1_Stream0_IRQn 1 */

  /* USER CODE END DMA1_Stream0_IRQn 1 */
}

/**
  * @brief This function handles DMA1 stream2 global interrupt.
  */
void DMA1_Stream2_IRQHandler(void)
{
  /* USER CODE BEGIN DMA1_Stream2_IRQn 0 */

  /* USER CODE END DMA1_Stream2_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_uart4_rx);
  /* USER CODE BEGIN DMA1_Stream2_IRQn 1 */

  /* USER CODE END DMA1_Stream2_IRQn 1 */
}

/**
  * @brief This function handles DMA1 stream5 global interrupt.
  */
void DMA1_Stream5_IRQHandler(void)
{
  /* USER CODE BEGIN DMA1_Stream5_IRQn 0 */

  /* USER CODE END DMA1_Stream5_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_usart2_rx);
  /* USER CODE BEGIN DMA1_Stream5_IRQn 1 */

  /* USER CODE END DMA1_Stream5_IRQn 1 */
}

/**
  * @brief This function handles DMA1 stream6 global interrupt.
  */
void DMA1_Stream6_IRQHandler(void)
{
  /* USER CODE BEGIN DMA1_Stream6_IRQn 0 */

  /* USER CODE END DMA1_Stream6_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_usart2_tx);
  /* USER CODE BEGIN DMA1_Stream6_IRQn 1 */

  /* USER CODE END DMA1_Stream6_IRQn 1 */
}

/**
  * @brief This function handles TIM1 update interrupt and TIM10 global interrupt.
  */
void TIM1_UP_TIM10_IRQHandler(void)
{
  /* USER CODE BEGIN TIM1_UP_TIM10_IRQn 0 */

  /* USER CODE END TIM1_UP_TIM10_IRQn 0 */
  HAL_TIM_IRQHandler(&htim1);
  /* USER CODE BEGIN TIM1_UP_TIM10_IRQn 1 */

  /* USER CODE END TIM1_UP_TIM10_IRQn 1 */
}

/**
  * @brief This function handles TIM4 global interrupt.
  */
void TIM4_IRQHandler(void)
{
  /* USER CODE BEGIN TIM4_IRQn 0 */

  /* USER CODE END TIM4_IRQn 0 */
  HAL_TIM_IRQHandler(&htim4);
  /* USER CODE BEGIN TIM4_IRQn 1 */
	/* 250 ms监督节拍只在没有被抢占ISR时喂狗，瞬时重叠可在下一节拍补喂。 */
	if ((SCB->ICSR & SCB_ICSR_RETTOBASE_Msk) != 0U) {
		HAL_IWDG_Refresh(&hiwdg);
	}

#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
	/* 用户显式流程试跑只暂停输出服务，喂狗、串口和编码器仍按原节拍运行。 */
	if (AppSensorSafeBench_OutputsSuspended() == 0U) {
#endif
	/* 通信维护只投递原普通域登记，不运行目标计算或阻尼。 */
	AoOutput_RequestCommunicationFromTim4Isr();
	/* 每250 ms读取实际触点并推进有界确认，不等待机械动作。 */
	RelayOutput_PollFeedbackFromTim4Isr();
#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
	}
#endif

	/* 原继电器、AO和UART恢复任务保持2 s周期，避免改变既有业务时序。 */
	s_tim4_business_tick_count++;
	if (s_tim4_business_tick_count >= CPU2_TIM4_BUSINESS_DIVIDER) {
		s_tim4_business_tick_count = 0U;
#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
		if (AppSensorSafeBench_OutputsSuspended() == 0U) {
#endif
		RelayOutput_Update();
		AoOutput_RequestTimerRefreshFromTim4Isr();
#if defined(CPU2_INTERFACE_LEVEL_ENGINEERING) && (CPU2_INTERFACE_LEVEL_ENGINEERING == 1)
		}
#endif
		CPU2_UartRecoveryPollFromTim4Isr();
	}
  /* USER CODE END TIM4_IRQn 1 */
}

/**
  * @brief This function handles USART1 global interrupt.
  */
void USART1_IRQHandler(void)
{
  /* USER CODE BEGIN USART1_IRQn 0 */
	uint32_t tmp_flag = 0;
	uint32_t temp;
	uint8_t received_data;
  /* USER CODE END USART1_IRQn 0 */
  HAL_UART_IRQHandler(&huart1);
  /* USER CODE BEGIN USART1_IRQn 1 */
	if (USART1 == huart1.Instance)  // 确保是USART1中断
			{
		tmp_flag = __HAL_UART_GET_FLAG(&huart1, UART_FLAG_IDLE) ? 1U : 0U;  // 获取IDLE标志位

		if (tmp_flag != 0U)  // 如果IDLE标志被置位
				{
			__HAL_UART_CLEAR_IDLEFLAG(&huart1);  // 清除IDLE标志
			__HAL_UART_DISABLE_IT(&huart1, UART_IT_IDLE);
			HAL_UART_DMAStop(&huart1);  // 停止DMA接收

			temp = __HAL_DMA_GET_COUNTER(&hdma_usart1_rx);  // 获取DMA中未传输的数据个数
			USART1_RX_LEN = (uint16_t)((uint32_t)USART1_RX_BUF_SIZE - temp);  // 计算已经接收到的数据个数

			/* 中断只转交字节；完整帧、超长丢弃和延后报错由串口命令模块统一处理。 */
			for (int i = 0; i < USART1_RX_LEN; i++) {
				received_data = USART1_RX_BUF[i];
				SerialCommand_RxByteFromIsr(received_data);
			}
			(void)CPU2_UartRestartRxDMA(&huart1);
		}
	}
  /* USER CODE END USART1_IRQn 1 */
}

/**
  * @brief This function handles USART2 global interrupt.
  */
void USART2_IRQHandler(void)
{
  /* USER CODE BEGIN USART2_IRQn 0 */
	uint32_t tmp_flag = 0;
	uint32_t temp;
  /* USER CODE END USART2_IRQn 0 */
  HAL_UART_IRQHandler(&huart2);
  /* USER CODE BEGIN USART2_IRQn 1 */
	if (USART2 == huart2.Instance)  // 确保是USART2中断
			{
		tmp_flag = __HAL_UART_GET_FLAG(&huart2, UART_FLAG_IDLE) ? 1U : 0U;  // 获取IDLE标志位

		if (tmp_flag != 0U) {  // 如果IDLE标志被置位
			__HAL_UART_CLEAR_IDLEFLAG(&huart2);  // 清除IDLE标志
			__HAL_UART_DISABLE_IT(&huart2, UART_IT_IDLE);
			HAL_UART_DMAStop(&huart2);  // 停止DMA接收
			temp = __HAL_DMA_GET_COUNTER(&hdma_usart2_rx);  // 获取DMA中未传输的数据个数
			USART2_RX_LEN = (uint16_t)((uint32_t)USART2_RX_BUF_SIZE - temp);  // 计算已经接收到的数据个数

			/* 中断只投递完整候选帧，HART解析和应答由最低优先级PendSV执行。 */
			s_hart_frame_pending = 1U;
			SCB->ICSR = SCB_ICSR_PENDSVSET_Msk;
		}
	}
  /* USER CODE END USART2_IRQn 1 */
}

/**
  * @brief This function handles DMA1 stream7 global interrupt.
  */
void DMA1_Stream7_IRQHandler(void)
{
  /* USER CODE BEGIN DMA1_Stream7_IRQn 0 */

  /* USER CODE END DMA1_Stream7_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_uart5_tx);
  /* USER CODE BEGIN DMA1_Stream7_IRQn 1 */

  /* USER CODE END DMA1_Stream7_IRQn 1 */
}

/**
  * @brief This function handles UART4 global interrupt.
  */
void UART4_IRQHandler(void)
{
  /* USER CODE BEGIN UART4_IRQn 0 */
	uint32_t tmp_flag = 0;
	uint32_t temp;
  /* USER CODE END UART4_IRQn 0 */
  HAL_UART_IRQHandler(&huart4);
  /* USER CODE BEGIN UART4_IRQn 1 */
	if (UART4 == huart4.Instance) {
		tmp_flag = __HAL_UART_GET_FLAG(&huart4, UART_FLAG_IDLE) ? 1U : 0U; //获取IDLE标志位

		if ((tmp_flag != 0U)) //idle标志被置位
		{
			__HAL_UART_CLEAR_IDLEFLAG(&huart4); //清除标志位
			__HAL_UART_DISABLE_IT(&huart4, UART_IT_IDLE);
			HAL_UART_DMAStop(&huart4);
			temp = __HAL_DMA_GET_COUNTER(&hdma_uart4_rx); // 获取DMA中未传输的数据个数
			USART4_RX_LEN = (uint16_t)((uint32_t)USART4_RX_BUF_SIZE - temp); //总计数减去未传输的数据个数，得到已经接收的数据个数
//  		printf("receive %x!\n",USART4_RX_BUF[0]);
			UART4_UpdateWeightFromFrame(USART4_RX_LEN);
			(void)CPU2_UartRestartRxDMA(&huart4);
		}
	}
  /* USER CODE END UART4_IRQn 1 */
}

/**
  * @brief This function handles UART5 global interrupt.
  */
void UART5_IRQHandler(void)
{
  /* USER CODE BEGIN UART5_IRQn 0 */
	uint32_t tmp_flag = 0;
	uint32_t temp;
  /* USER CODE END UART5_IRQn 0 */
  HAL_UART_IRQHandler(&huart5);
  /* USER CODE BEGIN UART5_IRQn 1 */
	if (UART5 == huart5.Instance) {
		tmp_flag = __HAL_UART_GET_FLAG(&huart5, UART_FLAG_IDLE) ? 1U : 0U;  // 获取IDLE标志位

		if (tmp_flag != 0U) {  // 如果IDLE标志被置位
			__HAL_UART_CLEAR_IDLEFLAG(&huart5);  // 清除IDLE标志
			__HAL_UART_DISABLE_IT(&huart5, UART_IT_IDLE);
			HAL_UART_DMAStop(&huart5);  // 停止DMA接收
			temp = __HAL_DMA_GET_COUNTER(&hdma_uart5_rx);  // 获取DMA中未传输的数据个数
			UART5_RX_LEN = (uint16_t)((uint32_t)UART5_RX_BUF_SIZE - temp);  // 计算已经接收到的数据个数
			/* 中断只投递完整候选帧，帧形校验、Modbus解析和应答由PendSV执行。 */
			s_hostcommu_frame_pending = 1U;
			SCB->ICSR = SCB_ICSR_PENDSVSET_Msk;
		}
	}
  /* USER CODE END UART5_IRQn 1 */
}

/**
  * @brief This function handles DMA2 stream1 global interrupt.
  */
void DMA2_Stream1_IRQHandler(void)
{
  /* USER CODE BEGIN DMA2_Stream1_IRQn 0 */

  /* USER CODE END DMA2_Stream1_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_usart6_rx);
  /* USER CODE BEGIN DMA2_Stream1_IRQn 1 */

  /* USER CODE END DMA2_Stream1_IRQn 1 */
}

/**
  * @brief This function handles DMA2 stream2 global interrupt.
  */
void DMA2_Stream2_IRQHandler(void)
{
  /* USER CODE BEGIN DMA2_Stream2_IRQn 0 */

  /* USER CODE END DMA2_Stream2_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_usart1_rx);
  /* USER CODE BEGIN DMA2_Stream2_IRQn 1 */

  /* USER CODE END DMA2_Stream2_IRQn 1 */
}

/**
  * @brief This function handles DMA2 stream3 global interrupt.
  */
void DMA2_Stream3_IRQHandler(void)
{
  /* USER CODE BEGIN DMA2_Stream3_IRQn 0 */

  /* USER CODE END DMA2_Stream3_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_spi5_rx);
  /* USER CODE BEGIN DMA2_Stream3_IRQn 1 */

  /* USER CODE END DMA2_Stream3_IRQn 1 */
}

/**
  * @brief This function handles DMA2 stream6 global interrupt.
  */
void DMA2_Stream6_IRQHandler(void)
{
  /* USER CODE BEGIN DMA2_Stream6_IRQn 0 */

  /* USER CODE END DMA2_Stream6_IRQn 0 */
  HAL_DMA_IRQHandler(&hdma_usart6_tx);
  /* USER CODE BEGIN DMA2_Stream6_IRQn 1 */

  /* USER CODE END DMA2_Stream6_IRQn 1 */
}

/**
  * @brief This function handles USART6 global interrupt.
  */
void USART6_IRQHandler(void)
{
  /* USER CODE BEGIN USART6_IRQn 0 */

  /* USER CODE END USART6_IRQn 0 */
  HAL_UART_IRQHandler(&huart6);
  /* USER CODE BEGIN USART6_IRQn 1 */

  /* USER CODE END USART6_IRQn 1 */
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
