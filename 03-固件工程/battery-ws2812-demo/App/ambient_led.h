/**
  ******************************************************************************
  * @file    ambient_led.h
  * @brief   两条氛围灯带（PA00 / PA02，各 30 颗 WS2812）
  ******************************************************************************
  */
#ifndef __AMBIENT_LED_H__
#define __AMBIENT_LED_H__

#include "main.h"

/**
  * @brief  初始化两条氛围灯带并点亮（默认纯蓝色，亮度 30%）
  * @note   需先调用 WS2812_StripsInit()
  */
void AmbientLED_Init(void);

/**
  * @brief  保留的周期接口：氛围灯是静态画面，当前为空函数
  * @note   不需要周期刷新；只有改颜色时才需要重新发送
  */
void AmbientLED_Update(void);

/**
  * @brief  修改氛围灯颜色
  * @param  r/g/b 0~255
  */
void AmbientLED_SetColor(uint8_t r, uint8_t g, uint8_t b);

#endif /* __AMBIENT_LED_H__ */
