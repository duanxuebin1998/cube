/* USER CODE BEGIN Header */
/**
 ******************************************************************************
 * @file           : main.c
 * @brief          : Main program body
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
#include "adc.h"
#include "crc.h"
#include "dac.h"
#include "dma.h"
#include "iwdg.h"
#include "spi.h"
#include "tim.h"
#include "usart.h"
#include "gpio.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */
#include "app_main.h"
#include "cpu2_board.h"
#include "motor_ctrl.h"
#include <stdio.h>
/* USER CODE END Includes */

/* Private typedef -----------------------------------------------------------*/
/* USER CODE BEGIN PTD */

/* USER CODE END PTD */

/* Private define ------------------------------------------------------------*/
/* USER CODE BEGIN PD */

/* USER CODE END PD */

/* Private macro -------------------------------------------------------------*/
/* USER CODE BEGIN PM */

/* USER CODE END PM */

/* Private variables ---------------------------------------------------------*/

/* USER CODE BEGIN PV */
/* 只说明致命入口前正在初始化哪个外设，不改变初始化顺序。 */
static const char *s_cpu2_init_stage = "复位与系统时钟";

/* USER CODE END PV */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);
/* USER CODE BEGIN PFP */

/* USER CODE END PFP */

/* Private user code ---------------------------------------------------------*/
/* USER CODE BEGIN 0 */

/* USER CODE END 0 */

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{

  /* USER CODE BEGIN 1 */

  /* USER CODE END 1 */

  /* MCU Configuration--------------------------------------------------------*/

  /* Reset of all peripherals, Initializes the Flash interface and the Systick. */
  HAL_Init();

  /* USER CODE BEGIN Init */
  Cpu2Board_ParkRelayPins();
  /* USER CODE END Init */

  /* Configure the system clock */
  SystemClock_Config();

  /* USER CODE BEGIN SysInit */

  /* USER CODE END SysInit */

  /* Initialize all configured peripherals */
  s_cpu2_init_stage = "MX_GPIO_Init";
  MX_GPIO_Init();
  s_cpu2_init_stage = "MX_DMA_Init";
  MX_DMA_Init();
  s_cpu2_init_stage = "MX_ADC1_Init";
  MX_ADC1_Init();
  s_cpu2_init_stage = "MX_DAC_Init";
  MX_DAC_Init();
  s_cpu2_init_stage = "MX_UART4_Init";
  MX_UART4_Init();
  s_cpu2_init_stage = "MX_UART5_Init";
  MX_UART5_Init();
  s_cpu2_init_stage = "MX_UART8_Init";
  MX_UART8_Init();
  s_cpu2_init_stage = "MX_USART1_UART_Init";
  MX_USART1_UART_Init();
  s_cpu2_init_stage = "MX_USART6_UART_Init";
  MX_USART6_UART_Init();
  s_cpu2_init_stage = "MX_SPI3_Init";
  MX_SPI3_Init();
  s_cpu2_init_stage = "MX_SPI2_Init";
  MX_SPI2_Init();
  s_cpu2_init_stage = "MX_SPI4_Init";
  MX_SPI4_Init();
  s_cpu2_init_stage = "MX_SPI5_Init";
  MX_SPI5_Init();
  s_cpu2_init_stage = "MX_USART2_UART_Init";
  MX_USART2_UART_Init();
  s_cpu2_init_stage = "MX_USART3_UART_Init";
  MX_USART3_UART_Init();
  s_cpu2_init_stage = "MX_TIM1_Init";
  MX_TIM1_Init();
  s_cpu2_init_stage = "MX_CRC_Init";
  MX_CRC_Init();
  s_cpu2_init_stage = "MX_IWDG_Init";
  MX_IWDG_Init();
  s_cpu2_init_stage = "MX_TIM4_Init";
  MX_TIM4_Init();
  /* USER CODE BEGIN 2 */
	/* 业务初始化前先清 TMC5130 残留运动状态，避免运动中复位后继续跑。 */
    {
        const uint32_t stop_result = MotorCtrl_BootSafeStop();
        /* 本文件提示输出仅供观察，不参与动作或故障判断。 */ (void)printf("启动电机残留状态清理\t返回：0x%08lX\t说明：保留原启动顺序，后续仍检查驱动初始化\r\n",
            (unsigned long)stop_result);
    }
    s_cpu2_init_stage = "应用初始化";
    (void)printf("外设初始化完成，进入应用初始化\r\n");
    {
        const Cpu2BoardRevision revision = Cpu2Board_Init();
        (void)printf("CPU2 board: %s\r\n",
            (revision == CPU2_BOARD_RELAY_EXPANSION) ? "V2 (继电器外置)" : "V1 (继电器板载)");
    }
	App_Init();
    s_cpu2_init_stage = "应用主循环";
  /* USER CODE END 2 */

  /* Infinite loop */
  /* USER CODE BEGIN WHILE */
	while (1) {
    /* USER CODE END WHILE */

    /* USER CODE BEGIN 3 */
		App_MainLoop();
	}
  /* USER CODE END 3 */
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Configure the main internal regulator output voltage
  */
  __HAL_RCC_PWR_CLK_ENABLE();
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE1);

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_LSI|RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.LSIState = RCC_LSI_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 16;
  RCC_OscInitStruct.PLL.PLLN = 192;
  RCC_OscInitStruct.PLL.PLLP = RCC_PLLP_DIV2;
  RCC_OscInitStruct.PLL.PLLQ = 4;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_HCLK_DIV4;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_HCLK_DIV4;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_4) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USER CODE BEGIN 4 */

/* USER CODE END 4 */

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  /* USER CODE BEGIN Error_Handler_Debug */
    /* 串口已建好且线程时基可推进时，停机前尽力输出；更早启动失败不能假定串口可用。 */
    if ((__get_IPSR() == 0U) && (__get_PRIMASK() == 0U) && (__get_BASEPRI() == 0U) &&
        (__get_FAULTMASK() == 0U) && (huart1.Instance == USART1) &&
        (huart1.gState != HAL_UART_STATE_RESET)) {
        (void)printf("致命错误\t阶段：%s\t返回地址：0x%08lX\t处理：进入原错误停机循环\r\n",
            s_cpu2_init_stage, (unsigned long)__builtin_return_address(0));
    }
	__disable_irq();
	while (1) {
	}
  /* USER CODE END Error_Handler_Debug */
}
#ifdef USE_FULL_ASSERT
/**
  * @brief  Reports the name of the source file and the source line number
  *         where the assert_param error has occurred.
  * @param  file: pointer to the source file name
  * @param  line: assert_param error line source number
  * @retval None
  */
void assert_failed(uint8_t *file, uint32_t line)
{
  /* USER CODE BEGIN 6 */
  /* User can add his own implementation to report the file name and line number,
     ex: printf("Wrong parameters value: file %s on line %d\r\n", file, line) */
  /* USER CODE END 6 */
}
#endif /* USE_FULL_ASSERT */
