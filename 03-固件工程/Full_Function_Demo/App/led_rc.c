/**
  ******************************************************************************
  * @file    led_rc.c
  * @brief   SBUS VRA 通道控制大功率 LED 亮度（PE13，250Hz 软件 PWM）
  ******************************************************************************
  */
#include "led_rc.h"
#include "led_driver_test.h"
#include "sbus.h"
#include "demo_config.h"

static uint8_t  s_target = 0U;    /* 目标亮度 0~100 */
static uint8_t  s_duty = 0U;      /* 当前亮度 0~100 */
static uint16_t s_raw = 0U;       /* 最近控制通道原始值 */
static uint16_t s_ch[SBUS_CH_TOTAL]; /* 最近一帧全部通道，调试扫描用 */
static uint8_t  s_online = 0U;
static uint32_t s_last_update = 0U;

/**
  * @brief  11bit 原始值 -> 0~100 亮度
  * @note   端点附近用 SBUS_LED_DEADBAND 直接判 0/100，
  *         避免遥控器端点不到 172/1811 时无法完全熄灭/最亮。
  */
static uint8_t LEDRC_Map(uint16_t raw)
{
  uint32_t lo = (uint32_t)SBUS_LED_RAW_MIN + SBUS_LED_DEADBAND;
  uint32_t hi = (uint32_t)SBUS_LED_RAW_MAX - SBUS_LED_DEADBAND;
  uint32_t x;
  uint32_t span;

#if (SBUS_LED_REVERSE != 0)
  raw = (uint16_t)((uint32_t)SBUS_LED_RAW_MIN + (uint32_t)SBUS_LED_RAW_MAX - raw);
#endif

  if ((uint32_t)raw <= lo)
  {
    return 0U;
  }
  if ((uint32_t)raw >= hi)
  {
    return 100U;
  }

  x = (uint32_t)raw - lo;
  span = hi - lo;
  return (uint8_t)((x * 100U + (span / 2U)) / span);
}

void LEDRC_Init(void)
{
  /* 注意：LEDDriver_Init()（PE13 GPIO + TIM6）已在 main 里提前调用，
   * SBUS_Start() 也由 main/控制任务统一启动（控制任务 500Hz 调 SBUS_Poll()）。
   * 这里只把亮度置 0，避免和主控制任务重复启动/轮询 UART5 接收。 */
  s_target = 0U;
  s_duty = 0U;
  s_raw = 0U;
  s_online = 0U;
  for (uint8_t i = 0U; i < SBUS_CH_TOTAL; i++)
  {
    s_ch[i] = 0U;
  }
  LEDDriver_SetDuty(0U);

  s_last_update = HAL_GetTick();
}

void LEDRC_Update(void)
{
  sbus_frame_t frame;
  uint32_t now;
  uint8_t valid = 0U;
  uint8_t target = 0U;

  /* SBUS_Poll() 由 500Hz 控制任务负责，避免两个任务并发操作 UART5/DMA 接收状态。 */

  now = HAL_GetTick();
  if ((now - s_last_update) < SBUS_LED_UPDATE_MS)
  {
    return;
  }
  s_last_update = now;

  if ((SBUS_GetLatest(&frame) != 0U) &&
      ((frame.flags & 0x0CU) == 0U) &&
      (SBUS_MsSinceFrame() <= SBUS_LED_TIMEOUT_MS))
  {
    valid = 1U;
  }

  if (valid == 0U)
  {
    /* 没信号 / 失控保护 / 掉帧：立即熄灭，保证安全 */
    s_online = 0U;
    s_raw = 0U;
    s_target = 0U;
    s_duty = 0U;
    LEDDriver_SetDuty(0U);
    return;
  }

  s_online = 1U;
  for (uint8_t i = 0U; i < SBUS_CH_TOTAL; i++)
  {
    s_ch[i] = frame.ch[i];
  }
  s_raw = frame.ch[SBUS_LED_CHANNEL - 1U];

  target = LEDRC_Map(s_raw);
  /* 高功率 LED 的安全上限；LED_DRIVER_MAX_DUTY 默认 100 表示不限制 */
  s_target = (uint8_t)(((uint32_t)target * LED_DRIVER_MAX_DUTY) / 100U);

  /* 平滑过渡：每 10ms 最多变化 SBUS_LED_SLEW_STEP */
  if (s_duty < s_target)
  {
    uint8_t diff = (uint8_t)(s_target - s_duty);
    s_duty = (diff > SBUS_LED_SLEW_STEP) ? (uint8_t)(s_duty + SBUS_LED_SLEW_STEP) : s_target;
  }
  else if (s_duty > s_target)
  {
    uint8_t diff = (uint8_t)(s_duty - s_target);
    s_duty = (diff > SBUS_LED_SLEW_STEP) ? (uint8_t)(s_duty - SBUS_LED_SLEW_STEP) : s_target;
  }

  LEDDriver_SetDuty(s_duty);
}

uint16_t LEDRC_GetRaw(void)
{
  return s_raw;
}

uint16_t LEDRC_GetChannel(uint8_t channel)
{
  if ((channel < 1U) || (channel > SBUS_CH_TOTAL))
  {
    return 0U;
  }
  return s_ch[channel - 1U];
}

uint8_t LEDRC_GetDuty(void)
{
  return s_duty;
}

uint8_t LEDRC_IsOnline(void)
{
  return s_online;
}

uint32_t LEDRC_GetFrames(void)
{
  sbus_stats_t st;

  SBUS_GetStats(&st);
  return st.frames;
}
