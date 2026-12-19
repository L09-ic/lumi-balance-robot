/**
  ******************************************************************************
  * @file    ws2812_strips.h
  * @brief   本 Demo 的三条灯带实例（1 条电量灯 + 2 条氛围灯）
  ******************************************************************************
  * 灯带分配：
  *   g_strip_battery  : 33 颗，PE09 = TIM1_CH1，DMA1_Stream3
  *   g_strip_ambient1 : 30 颗，PA00 = TIM2_CH1，DMA1_Stream4
  *   g_strip_ambient2 : 30 颗，PA02 = TIM2_CH3，DMA1_Stream5
  ******************************************************************************
  */
#ifndef __WS2812_STRIPS_H__
#define __WS2812_STRIPS_H__

#include "ws2812.h"

extern WS2812_Strip_t g_strip_battery;
extern WS2812_Strip_t g_strip_ambient1;
extern WS2812_Strip_t g_strip_ambient2;

/**
  * @brief  初始化三条灯带实例（内部只登记，不发送数据）
  * @note   需先调用 MX_TIM1_Init()、MX_TIM2_Init() 和 MX_DMA_Init()
  */
void WS2812_StripsInit(void);

#endif /* __WS2812_STRIPS_H__ */
