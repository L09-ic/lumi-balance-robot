/**
  ******************************************************************************
  * @file    stm32h7xx_it.h
  * @brief   Full_Function_Demo 中断服务程序声明
  ******************************************************************************
  * 说明（与 FreeRTOS 工程的分工）：
  *   - SVC_Handler / PendSV_Handler / SysTick_Handler 由 FreeRTOS ARM_CM4F port
  *     提供（FreeRTOSConfig.h 中做了宏映射），本文件与 stm32h7xx_it.c 均不定义。
  *   - TIM7_IRQHandler（HAL 1 ms tick）在 Core/Src/hal_timebase_tim.c。
  *   - TIM15_IRQHandler（500 Hz 控制节拍）在 Core/Src/ctrl_tick.c。
  *   - USART1_IRQHandler（串口 '!' 急停）在 User/stand.c。
  *   - FDCAN1/2/3 目前由 User/motor.c 轮询收发，不定义中断处理函数、
  *     也不启用 HAL_FDCAN_ActivateNotification()。
  ******************************************************************************
  */
#ifndef __STM32H7xx_IT_H
#define __STM32H7xx_IT_H

#ifdef __cplusplus
extern "C" {
#endif

/* Cortex-M7 内核异常 */
void NMI_Handler(void);
void HardFault_Handler(void);
void MemManage_Handler(void);
void BusFault_Handler(void);
void UsageFault_Handler(void);
void DebugMon_Handler(void);

/* 外设中断（定义在 Core/Src/stm32h7xx_it.c） */
void UART5_IRQHandler(void);          /* SBUS 接收：空闲中断 + 错误处理 */
void UART7_IRQHandler(void);          /* 前/后 TinyF 激光测距（UART7 RX） */
void USART10_IRQHandler(void);        /* 前/后 TinyF 激光测距（USART10 RX） */
void DMA1_Stream1_IRQHandler(void);   /* UART5_RX DMA（SBUS） */
void DMA1_Stream2_IRQHandler(void);   /* ADC1 DMA（电池电压；循环模式，当前不使能 NVIC） */
void DMA1_Stream3_IRQHandler(void);   /* TIM1_CH1 DMA（PE09 电量灯带） */
void DMA1_Stream4_IRQHandler(void);   /* TIM2_CH1 DMA（PA00 氛围灯带 1） */
void DMA1_Stream5_IRQHandler(void);   /* TIM2_CH3 DMA（PA02 氛围灯带 2） */
void TIM6_DAC_IRQHandler(void);       /* TIM6 25 kHz 更新中断（PE13 LED 软 PWM） */

#ifdef __cplusplus
}
#endif

#endif /* __STM32H7xx_IT_H */
