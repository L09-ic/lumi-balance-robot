/**
  ******************************************************************************
  * @file    gpio.c
  * @brief   GPIO 初始化：对外 5V 使能、24V 输出关闭、板载 2812 数据脚拉低
  ******************************************************************************
  * 注意：PC15 是"对外 5V"的使能脚，高电平打开。
  *   板上 U10 (DCDC) 的 EN 脚通过 10k 串阻接到 PC15，并有 100k 下拉，
  *   所以上电默认是关闭的，必须在软件里拉高才能给舵机排针/灯带供电。
  ******************************************************************************
  */
#include "gpio.h"
#include "demo_config.h"

void MX_GPIO_Init(void)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  /* GPIO 端口时钟 */
  __HAL_RCC_GPIOH_CLK_ENABLE();
  __HAL_RCC_GPIOA_CLK_ENABLE();
  __HAL_RCC_GPIOC_CLK_ENABLE();
  __HAL_RCC_GPIOE_CLK_ENABLE();

  /* 24V 可控输出默认关闭（避免电机意外上电） */
  HAL_GPIO_WritePin(GPIOC, POWER_24V1_EN_Pin | POWER_24V2_EN_Pin, GPIO_PIN_RESET);

  /* 使能对外 5V：PC15 = 1；板子 5V 损坏时可用 DEMO_ENABLE_EXTERNAL_5V=0 关掉 */
#if (DEMO_ENABLE_EXTERNAL_5V != 0)
  HAL_GPIO_WritePin(POWER_5V_EN_GPIO_Port, POWER_5V_EN_Pin, GPIO_PIN_SET);
#else
  HAL_GPIO_WritePin(POWER_5V_EN_GPIO_Port, POWER_5V_EN_Pin, GPIO_PIN_RESET);
#endif

  GPIO_InitStruct.Pin = POWER_5V_EN_Pin | POWER_24V1_EN_Pin | POWER_24V2_EN_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOC, &GPIO_InitStruct);

  /* 板载 WS2812 数据脚 PA07 拉低，防止上电随机亮 */
  HAL_GPIO_WritePin(ONBOARD_2812_GPIO_Port, ONBOARD_2812_Pin, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = ONBOARD_2812_Pin;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(ONBOARD_2812_GPIO_Port, &GPIO_InitStruct);

  /* 大功率 LED 模块 PWM 脚 PE13：上电立即拉低，避免初始化前误亮。
   * LEDDriver_Init() 会再次配置并启动 25 kHz 软件 PWM 时基。 */
  HAL_GPIO_WritePin(GPIOE, GPIO_PIN_13, GPIO_PIN_RESET);
  GPIO_InitStruct.Pin = GPIO_PIN_13;
  GPIO_InitStruct.Mode = GPIO_MODE_OUTPUT_PP;
  GPIO_InitStruct.Pull = GPIO_NOPULL;
  GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);
}
