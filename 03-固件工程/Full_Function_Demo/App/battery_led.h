/**
  ******************************************************************************
  * @file    battery_led.h
  * @brief   把电池电量映射到 WS2812 灯带（电量条 + 颜色 + 低电量闪烁）
  ******************************************************************************
  */
#ifndef __BATTERY_LED_H__
#define __BATTERY_LED_H__

#include "main.h"

/**
  * @brief  初始化显示（含上电自检动画）
  * @note   需先调用 WS2812_StripsInit() 和 Battery_Init()
  */
void BatteryLED_Init(void);

/**
  * @brief  周期调用刷新灯带（建议 LED_REFRESH_PERIOD_MS）
  */
void BatteryLED_Update(void);

#endif /* __BATTERY_LED_H__ */
