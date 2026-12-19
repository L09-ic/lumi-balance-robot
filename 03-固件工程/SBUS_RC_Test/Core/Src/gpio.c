/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    gpio.c
  * @brief   板载电源控制脚初始化
  ******************************************************************************
  * DM-MC02 上有三根电源控制脚：
  *   PC15 = 对外 5V DCDC 使能（U10），高 = 打开
  *   PC13 = 24V 可控输出 OUT1，高 = 输出 24V
  *   PC14 = 24V 可控输出 OUT2，高 = 输出 24V
  *
  * 本程序（遥控器测试）：
  *   PC15 必须拉高 —— SBUS 口的 5V 就是这一路给的，接收机要靠它供电；
  *   PC13/PC14 故意保持低 —— 遥控器测试不需要电机，24V 不打开最安全。
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "gpio.h"
#include "sbus_config.h"

void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef gpio = {0};

  /* GPIO 端口时钟 */
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOB_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOD_CLK_ENABLE();
  __HAL_RCC_GPIOH_CLK_ENABLE();

  /* 先写电平再配置成输出，避免上电瞬间的毛刺把 24V 打开 */
#if (SBUS_ENABLE_BOARD_5V != 0)
  HAL_GPIO_WritePin(PWR_5V_EN_PORT, PWR_5V_EN_PIN, GPIO_PIN_SET);          /* 5V 开 */
#else
  HAL_GPIO_WritePin(PWR_5V_EN_PORT, PWR_5V_EN_PIN, GPIO_PIN_RESET);        /* 5V 关（外部供电） */
#endif
  HAL_GPIO_WritePin(GPIOC, PWR_OUT1_PIN | PWR_OUT2_PIN, GPIO_PIN_RESET);   /* 24V 关 */

  gpio.Pin   = PWR_5V_EN_PIN | PWR_OUT1_PIN | PWR_OUT2_PIN;
  gpio.Mode  = GPIO_MODE_OUTPUT_PP;
  gpio.Pull  = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &gpio);
}
