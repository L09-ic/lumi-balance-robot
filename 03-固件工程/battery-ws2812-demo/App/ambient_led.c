/**
  ******************************************************************************
  * @file    ambient_led.c
  * @brief   两条氛围灯带（PA00 / TIM2_CH1，PA02 / TIM2_CH3）
  ******************************************************************************
  * 两条灯带默认常亮蓝色，亮度由 AMBIENT_LED_BRIGHTNESS 控制。
  * 内容是静态的，所以只在初始化/改颜色时连发 3 帧，之后不再周期刷新：
  *   - 减少发送次数，也就减少偶发误码的机会；
  *   - 万一某一帧被灯带读错，后两帧会在几毫秒内覆盖它，肉眼看不到闪。
  ******************************************************************************
  */
#include "ambient_led.h"
#include "ws2812_strips.h"
#include "demo_config.h"

void AmbientLED_Init(void)
{
  WS2812_SetAll(&g_strip_ambient1, AMBIENT_LED_R, AMBIENT_LED_G, AMBIENT_LED_B);
  WS2812_SetAll(&g_strip_ambient2, AMBIENT_LED_R, AMBIENT_LED_G, AMBIENT_LED_B);

  WS2812_ShowCopies(&g_strip_ambient1, LED_FRAME_COPIES);
  WS2812_ShowCopies(&g_strip_ambient2, LED_FRAME_COPIES);
}

void AmbientLED_Update(void)
{
  /* 静态蓝色常亮，无需周期刷新；改颜色请调用 AmbientLED_SetColor() */
}

void AmbientLED_SetColor(uint8_t r, uint8_t g, uint8_t b)
{
  WS2812_SetAll(&g_strip_ambient1, r, g, b);
  WS2812_SetAll(&g_strip_ambient2, r, g, b);

  WS2812_ShowCopies(&g_strip_ambient1, LED_FRAME_COPIES);
  WS2812_ShowCopies(&g_strip_ambient2, LED_FRAME_COPIES);
}
