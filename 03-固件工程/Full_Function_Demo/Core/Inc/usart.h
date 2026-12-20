/**
  ******************************************************************************
  * @file    usart.h
  * @brief   USART1 调试串口 + UART5 SBUS 接收
  ******************************************************************************
  */
#ifndef __USART_H__
#define __USART_H__

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"

extern UART_HandleTypeDef huart1;

/* UART5：SBUS 接收（PD02 / UART5_RX），100000 8E2 */
extern UART_HandleTypeDef huart5;
extern DMA_HandleTypeDef hdma_uart5_rx;

/* UART7 (PE7 RX) / USART10 (PE2 RX): TinyF laser range finders (115200 8N1) */
extern UART_HandleTypeDef huart7;
extern UART_HandleTypeDef huart10;

void MX_USART1_UART_Init(void);
void MX_UART5_Init(void);
void MX_UART7_Init(void);
void MX_USART10_Init(void);

#ifdef __cplusplus
}
#endif

#endif /* __USART_H__ */
