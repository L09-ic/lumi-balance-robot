/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.c
  * @brief          : DM-MC02 CAN wiring test for the wheel-legged robot.
  *
  * Power-up behaviour:
  *   - configures CAN1 (right leg) and CAN2 (left leg) as classic CAN 1 Mbps
  *   - probes the CTRL_MODE register of all six motors
  *   - enables all six motors (DM "enable" frame only)
  *   - never sends a position, velocity or torque command
  *   - prints a wiring report on USART1 (PA9 TX, PA10 RX, 115200 8N1)
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "fdcan.h"
#include "gpio.h"
#include "usart.h"
#include "tim.h"
#include "dma.h"

/* USER CODE BEGIN Includes */
#include "bsp_fdcan.h"
#include "motor_test.h"
#include "ws2812.h"
#include "led_strip.h"
#include <stdio.h>
/* USER CODE END Includes */

/* Private function prototypes -----------------------------------------------*/
void SystemClock_Config(void);

/**
  * @brief  The application entry point.
  * @retval int
  */
int main(void)
{
  /* Enable the CPU I-Cache.
   * D-Cache is intentionally left disabled: the external WS2812 strip uses
   * TIM1 + DMA1 and its frame buffer lives in AXI SRAM.  Without cache
   * maintenance the DMA could read stale data, so keep D-Cache off like the
   * battery-ws2812-demo does. */
  SCB_EnableICache();

  HAL_Init();

  /* Configure the system clock */
  SystemClock_Config();

  /* Initialize all configured peripherals */
  MX_GPIO_Init();          /* also sets PC15 = 1 (external 5V) */
  MX_DMA_Init();
  MX_TIM1_Init();          /* PE09 = TIM1_CH1 for the external WS2812 strip */
  MX_FDCAN1_Init();
  MX_FDCAN2_Init();
  MX_USART1_UART_Init();
  ws2812_init();

  /* Wait for the external 5V rail to settle. */
  HAL_Delay(100U);
  LED_Strip_Init();

  /* USER CODE BEGIN 2 */
  /* Short colour sweep proves that this firmware is running. */
  ws2812_set(40U, 0U, 0U);
  LED_Strip_SetAll(40U, 0U, 0U);
  LED_Strip_Show();
  HAL_Delay(150U);
  ws2812_set(0U, 40U, 0U);
  LED_Strip_SetAll(0U, 40U, 0U);
  LED_Strip_Show();
  HAL_Delay(150U);
  ws2812_set(40U, 0U, 40U);   /* magenta = initialising CAN */
  LED_Strip_SetAll(40U, 0U, 40U);
  LED_Strip_Show();
  printf("\r\n");
  printf("==============================================================\r\n");
  printf(" DM-MC02 wheel-legged robot - CAN wiring test\r\n");
  printf(" Enable only. No motion command (pos/vel/torque) is sent.\r\n");
  printf(" CAN1 = right leg, CAN2 = left leg, 1 Mbps classic CAN\r\n");
  printf("==============================================================\r\n");

  bsp_can_init();
  ws2812_set(0U, 0U, 40U);    /* blue = CAN started, waiting for feedback */
  LED_Strip_SetAll(0U, 0U, 40U);
  LED_Strip_Show();

  /* Give the motor drivers time to finish their power-on self test. */
  printf("[TEST] Waiting 800 ms for motor power-on self test ...\r\n");
  HAL_Delay(800U);

  dm_test_init();
  /* USER CODE END 2 */

  /* Infinite loop */
  while (1)
  {
    /* USER CODE BEGIN WHILE */
    dm_test_task();
    HAL_Delay(1U);
    /* USER CODE END WHILE */
  }
}

/**
  * @brief System Clock Configuration
  * @retval None
  */
void SystemClock_Config(void)
{
  RCC_OscInitTypeDef RCC_OscInitStruct = {0};
  RCC_ClkInitTypeDef RCC_ClkInitStruct = {0};

  /** Supply configuration update enable
  */
  HAL_PWREx_ConfigSupply(PWR_LDO_SUPPLY);

  /** Configure the main internal regulator output voltage
  */
  __HAL_PWR_VOLTAGESCALING_CONFIG(PWR_REGULATOR_VOLTAGE_SCALE0);

  while(!__HAL_PWR_GET_FLAG(PWR_FLAG_VOSRDY)) {}

  /** Initializes the RCC Oscillators according to the specified parameters
  * in the RCC_OscInitTypeDef structure.
  */
  RCC_OscInitStruct.OscillatorType = RCC_OSCILLATORTYPE_HSE;
  RCC_OscInitStruct.HSEState = RCC_HSE_ON;
  RCC_OscInitStruct.PLL.PLLState = RCC_PLL_ON;
  RCC_OscInitStruct.PLL.PLLSource = RCC_PLLSOURCE_HSE;
  RCC_OscInitStruct.PLL.PLLM = 2;
  RCC_OscInitStruct.PLL.PLLN = 40;
  RCC_OscInitStruct.PLL.PLLP = 1;
  RCC_OscInitStruct.PLL.PLLQ = 6;      /* 80 MHz FDCAN kernel clock */
  RCC_OscInitStruct.PLL.PLLR = 2;
  RCC_OscInitStruct.PLL.PLLRGE = RCC_PLL1VCIRANGE_3;
  RCC_OscInitStruct.PLL.PLLVCOSEL = RCC_PLL1VCOWIDE;
  RCC_OscInitStruct.PLL.PLLFRACN = 0;
  if (HAL_RCC_OscConfig(&RCC_OscInitStruct) != HAL_OK)
  {
    Error_Handler();
  }

  /** Initializes the CPU, AHB and APB buses clocks
  */
  RCC_ClkInitStruct.ClockType = RCC_CLOCKTYPE_HCLK|RCC_CLOCKTYPE_SYSCLK
                              |RCC_CLOCKTYPE_PCLK1|RCC_CLOCKTYPE_PCLK2
                              |RCC_CLOCKTYPE_D3PCLK1|RCC_CLOCKTYPE_D1PCLK1;
  RCC_ClkInitStruct.SYSCLKSource = RCC_SYSCLKSOURCE_PLLCLK;
  RCC_ClkInitStruct.SYSCLKDivider = RCC_SYSCLK_DIV1;
  RCC_ClkInitStruct.AHBCLKDivider = RCC_HCLK_DIV2;
  RCC_ClkInitStruct.APB3CLKDivider = RCC_APB3_DIV2;
  RCC_ClkInitStruct.APB1CLKDivider = RCC_APB1_DIV2;
  RCC_ClkInitStruct.APB2CLKDivider = RCC_APB2_DIV2;
  RCC_ClkInitStruct.APB4CLKDivider = RCC_APB4_DIV2;

  if (HAL_RCC_ClockConfig(&RCC_ClkInitStruct, FLASH_LATENCY_3) != HAL_OK)
  {
    Error_Handler();
  }
}

/**
  * @brief  This function is executed in case of error occurrence.
  * @retval None
  */
void Error_Handler(void)
{
  __disable_irq();
  while (1)
  {
  }
}

#ifdef  USE_FULL_ASSERT
void assert_failed(uint8_t *file, uint32_t line)
{
  (void)file;
  (void)line;
}
#endif /* USE_FULL_ASSERT */
