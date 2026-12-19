/**
  ******************************************************************************
  * @file    ws2812.h
  * @brief   WS2812/WS2812B 灯带驱动 (TIM1_CH1 PWM + DMA, 数据脚 PE09)
  ******************************************************************************
  * 原理：
  *   WS2812 单总线协议，每个 bit 高电平宽度区分 0/1：
  *       "0" : T0H ≈ 0.4us 高 + 0.85us 低
  *       "1" : T1H ≈ 0.8us 高 + 0.45us 低
  *   每位固定 1.25us (800kHz)。这里用 TIM1_CH1 输出 800kHz PWM，
  *   DMA 逐个把比较值(CCR1)搬到寄存器，硬件生成精确波形，CPU 零负担。
  *   一帧 = 24bit x 灯珠数 + 1 个占位值；帧间由软件把 CCR 清零，
  *   数据线保持低电平（本 Demo 200ms 刷新一次，复位时间远大于 280us）。
  *
  * 引脚：PE09 = TIM1_CH1 (AF1)，板上串了 22R 电阻。
  * 注意：灯带 DIN 必须接 PE09，5V/GND 接舵机排针同一行的 5V/GND。
  ******************************************************************************
  */
#ifndef __LED_STRIP_H__
#define __LED_STRIP_H__

#include "main.h"
#include "tim.h"

/**
  * @brief  初始化灯带驱动（需先调用 MX_TIM1_Init）
  * @note   会把所有灯珠清成黑色，避免上电随机亮
  */
void LED_Strip_Init(void);

/**
  * @brief  设置单颗灯珠颜色（原始 RGB，0~255，未做亮度缩放，Show 时统一缩放）
  * @param  index 灯珠序号，0 ~ LED_STRIP_NUM-1
  */
void LED_Strip_SetPixel(uint16_t index, uint8_t r, uint8_t g, uint8_t b);

/** @brief 设置所有灯珠颜色 */
void LED_Strip_SetAll(uint8_t r, uint8_t g, uint8_t b);

/** @brief 清空帧缓存（全黑），需要再调用 LED_Strip_Show 才会输出 */
void LED_Strip_Clear(void);

/** @brief 设置全局亮度 0~100 (%) */
void LED_Strip_SetBrightness(uint8_t percent);

/**
  * @brief  把帧缓存通过 PWM+DMA 发送出去（非阻塞）
  * @note   上一帧还没发完、或距离上一帧结束不足约 1ms（复位低电平）时，
  *         本次调用会被跳过，稍后重新调用即可。正常 200ms 刷新不会遇到。
  */
void LED_Strip_Show(void);

/**
  * @brief  连发多帧（用于抗 WS2812 偶发误码）
  * @note   会阻塞等待每一帧，帧间留出复位低电平；只在内容变化时调用。
  */
void LED_Strip_ShowCopies(uint8_t copies);

/** @brief 一帧是否还在发送中 (1=忙) */
uint8_t LED_Strip_IsBusy(void);

/**
  * @brief  阻塞等待当前帧发送完成
  * @param  timeout_ms 超时时间，超时后依然返回
  */
void LED_Strip_WaitDone(uint32_t timeout_ms);

/** @brief 获取灯珠数量（编译期配置） */
uint16_t LED_Strip_GetLedCount(void);

#endif /* __LED_STRIP_H__ */
