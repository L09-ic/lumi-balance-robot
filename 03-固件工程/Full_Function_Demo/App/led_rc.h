/**
  ******************************************************************************
  * @file    led_rc.h
  * @brief   SBUS 遥控 VRA 通道 -> 大功率 LED 亮度（PE13，250Hz PWM）
  ******************************************************************************
  * 映射关系：
  *   VRA 原始值最小 -> 0%（灭）
  *   VRA 原始值最大 -> LED_DRIVER_MAX_DUTY（默认 100%，最亮）
  *
  * 安全：
  *   - 上电/没信号/失控保护/掉帧 -> 立即熄灭
  *   - 亮度按 SBUS_LED_SLEW_STEP 平滑变化
  ******************************************************************************
  */
#ifndef __LED_RC_H__
#define __LED_RC_H__

#include "main.h"

/**
  * @brief  初始化：启动 SBUS 接收（UART5），亮度置 0
  * @note   需先调用 LEDDriver_Init()、MX_UART5_Init()
  */
void LEDRC_Init(void);

/**
  * @brief  周期调用（建议 10ms 一次，内部也会按 SBUS_LED_UPDATE_MS 限速）
  * @note   非阻塞；同时处理 SBUS 接收超时/重启
  */
void LEDRC_Update(void);

/** @brief 最近一次控制通道原始值（11bit，0 表示当前无信号） */
uint16_t LEDRC_GetRaw(void);

/** @brief 最近一帧指定通道原始值（1~16），用于确认 VRA 到底在哪个通道 */
uint16_t LEDRC_GetChannel(uint8_t channel);

/** @brief 当前实际亮度 0~100 */
uint8_t LEDRC_GetDuty(void);

/** @brief SBUS 是否在线（最近 100ms 有有效帧且无失控/掉帧） */
uint8_t LEDRC_IsOnline(void);

/** @brief SBUS 累计有效帧数（调试用） */
uint32_t LEDRC_GetFrames(void);

#endif /* __LED_RC_H__ */
