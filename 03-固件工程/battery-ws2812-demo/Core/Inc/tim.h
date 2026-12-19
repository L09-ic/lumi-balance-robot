/**
  ******************************************************************************
  * @file    tim.h
  * @brief   TIM1/TIM2 三路 800kHz PWM + DMA（WS2812）；TIM6 25kHz 软件 PWM 时基
  ******************************************************************************
  * TIM1_CH1 -> PE09 : 电量指示灯带
  * TIM2_CH1 -> PA00 : 氛围灯带 1
  * TIM2_CH3 -> PA02 : 氛围灯带 2
  * TIM6            : 250Hz 软件 PWM（PE13，大功率 LED 驱动）
  * TIM12_CH2 -> PB15 : 板载无源蜂鸣器（启动音效）
  ******************************************************************************
  */
#ifndef __TIM_H__
#define __TIM_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern TIM_HandleTypeDef htim1;
extern DMA_HandleTypeDef hdma_tim1_ch1;

extern TIM_HandleTypeDef htim2;
extern DMA_HandleTypeDef hdma_tim2_ch1;
extern DMA_HandleTypeDef hdma_tim2_ch3;

/* TIM6：大功率 LED 驱动模块的软件 PWM 时基（25kHz tick） */
extern TIM_HandleTypeDef htim6;

/* TIM12_CH2 (PB15)：板载 MLT-5020 无源蜂鸣器 */
extern TIM_HandleTypeDef htim12;

void MX_TIM1_Init(void);
void MX_TIM2_Init(void);
void MX_TIM6_Init(void);
void MX_TIM12_Init(void);
void HAL_TIM_MspPostInit(TIM_HandleTypeDef *htim);

#ifdef __cplusplus
}
#endif

#endif /* __TIM_H__ */
