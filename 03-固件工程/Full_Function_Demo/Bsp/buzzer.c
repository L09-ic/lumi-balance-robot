/**
  ******************************************************************************
  * @file    buzzer.c
  * @brief   板载 MLT-5020 无源蜂鸣器：启动音效（PB15 / TIM12_CH2）
  ******************************************************************************
  * 音调 = TIM12_CH2 的 PWM 频率（PSC 固定为 240-1，计数时钟 1MHz）。
  * 占空比固定 50%，经 NPN Q2 驱动蜂鸣器。
  ******************************************************************************
  */
#include "buzzer.h"
#include "tim.h"

/* TIM12 计数时钟：240MHz / 240 = 1MHz */
#define BUZZER_TIM_CLK_HZ       1000000UL

typedef struct
{
  uint16_t freq_hz;   /* 0 = 休止符 */
  uint16_t on_ms;
  uint16_t off_ms;
} BuzzerNote_t;

/**
  * @brief 穿越机电调上电自检的"三声上行短哔"（三声音调不同）
  * @note  频率低 -> 中 -> 高（2000/3000/4000Hz），每声 120ms、间隔 80ms。
  *        4000Hz 接近 MLT-5020 的 4kHz 谐振点，最后一声最响。
  *        想换音效直接改这张表即可（freq_hz, on_ms, off_ms）。
  */
static const BuzzerNote_t s_startup[] =
{
  { 2000U, 120U,  80U },   /* 第 1 声：低 */
  { 3000U, 120U,  80U },   /* 第 2 声：中 */
  { 4000U, 120U, 150U }    /* 第 3 声：高 */
};

void Buzzer_Init(void)
{
  /* 先确保输出低（Q2 截止），再启动 PWM 通道 */
  Buzzer_Off();

  if (HAL_TIM_PWM_Start(&htim12, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }
}

void Buzzer_Off(void)
{
  __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, 0U);
}

void Buzzer_Tone(uint16_t freq_hz)
{
  uint32_t period;

  if (freq_hz == 0U)
  {
    Buzzer_Off();
    return;
  }

  /* period = 1MHz / freq；ARR = period - 1，CCR = period/2（50%） */
  period = BUZZER_TIM_CLK_HZ / freq_hz;
  if (period < 2U)
  {
    period = 2U;
  }
  if (period > 65536U)
  {
    period = 65536U;
  }

  __HAL_TIM_SET_AUTORELOAD(&htim12, period - 1U);
  __HAL_TIM_SET_COMPARE(&htim12, TIM_CHANNEL_2, period / 2U);
}

void Buzzer_PlayStartup(void)
{
  uint32_t i;

  for (i = 0U; i < (sizeof(s_startup) / sizeof(s_startup[0])); i++)
  {
    Buzzer_Tone(s_startup[i].freq_hz);
    HAL_Delay(s_startup[i].on_ms);
    Buzzer_Off();

    if (s_startup[i].off_ms != 0U)
    {
      HAL_Delay(s_startup[i].off_ms);
    }
  }

  Buzzer_Off();
}
