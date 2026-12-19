/**
  ******************************************************************************
  * @file    debug.h
  * @brief   调试串口打印 (USART1: PA9=TX, PA10=RX)
  ******************************************************************************
  * 接线：USB-TTL 的 RX 接板子 UART1 的 TX(PA9)，GND 接 GND。
  * 串口助手设置：115200, 8N1。
  ******************************************************************************
  */
#ifndef __DEBUG_H__
#define __DEBUG_H__

#include "main.h"

/** @brief 初始化调试串口（DEMO_DEBUG_UART=0 时为空函数） */
void Debug_Init(void);

/**
  * @brief  格式化打印到 USART1
  * @note   阻塞发送，只建议在低速率的调试打印中使用
  */
void Debug_Print(const char *fmt, ...);

#endif /* __DEBUG_H__ */
