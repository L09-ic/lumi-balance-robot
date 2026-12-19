/**
  ******************************************************************************
  * @file    ws2812_strips.c
  * @brief   本 Demo 的三条灯带实例与缓存
  ******************************************************************************
  */
#include "ws2812_strips.h"
#include "tim.h"
#include "demo_config.h"

/* ----------------------- 电量指示灯带：PE09 / TIM1_CH1 ----------------------- */
static uint8_t  s_battery_fb[WS2812_BATTERY_LED_NUM][3];
static uint32_t s_battery_dma[WS2812_DMA_WORDS(WS2812_BATTERY_LED_NUM)];

/* ----------------------- 氛围灯带 1：PA00 / TIM2_CH1 ------------------------ */
static uint8_t  s_ambient1_fb[WS2812_AMBIENT_LED_NUM][3];
static uint32_t s_ambient1_dma[WS2812_DMA_WORDS(WS2812_AMBIENT_LED_NUM)];

/* ----------------------- 氛围灯带 2：PA02 / TIM2_CH3 ------------------------ */
static uint8_t  s_ambient2_fb[WS2812_AMBIENT_LED_NUM][3];
static uint32_t s_ambient2_dma[WS2812_DMA_WORDS(WS2812_AMBIENT_LED_NUM)];

WS2812_Strip_t g_strip_battery;
WS2812_Strip_t g_strip_ambient1;
WS2812_Strip_t g_strip_ambient2;

void WS2812_StripsInit(void)
{
  WS2812_StripInit(&g_strip_battery,
                   &htim1, TIM_CHANNEL_1, &hdma_tim1_ch1,
                   WS2812_BATTERY_LED_NUM,
                   &s_battery_fb[0][0], s_battery_dma,
                   BATTERY_LED_BRIGHTNESS);

  WS2812_StripInit(&g_strip_ambient1,
                   &htim2, TIM_CHANNEL_1, &hdma_tim2_ch1,
                   WS2812_AMBIENT_LED_NUM,
                   &s_ambient1_fb[0][0], s_ambient1_dma,
                   AMBIENT_LED_BRIGHTNESS);

  WS2812_StripInit(&g_strip_ambient2,
                   &htim2, TIM_CHANNEL_3, &hdma_tim2_ch3,
                   WS2812_AMBIENT_LED_NUM,
                   &s_ambient2_fb[0][0], s_ambient2_dma,
                   AMBIENT_LED_BRIGHTNESS);
}
