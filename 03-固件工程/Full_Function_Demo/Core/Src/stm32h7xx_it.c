/**
  ******************************************************************************
  * @file    stm32h7xx_it.c
  * @brief   Full_Function_Demo 中断服务程序
  ******************************************************************************
  * 本文件只放：
  *   1) Cortex-M7 内核异常：NMI / HardFault / MemManage / BusFault / UsageFault /
  *      DebugMon；
  *   2) 外设中断入口：UART5、DMA1 Stream1..5、TIM6_DAC。
  *
  * 故意不放在本文件的中断/异常（避免重复定义）：
  *   - SVC_Handler / PendSV_Handler / SysTick_Handler：
  *       FreeRTOS port（portable/RVDS/ARM_CM4F/port.c）通过 FreeRTOSConfig.h
  *       的 vPortSVCHandler / xPortPendSVHandler / xPortSysTickHandler 提供。
  *   - TIM7_IRQHandler 与 HAL_TIM_PeriodElapsedCallback：
  *       Core/Src/hal_timebase_tim.c（HAL 1 ms tick + TIM6 LED PWM 回调分发）。
  *   - TIM15_IRQHandler：
  *       Core/Src/ctrl_tick.c（500 Hz 控制节拍二值信号量）。
  *   - USART1_IRQHandler：
  *       User/stand.c（可选串口 '!' 急停；只清 ORE/FE/NE，不置 kill）。
  *   - FDCAN1/2/3 IT0/IT1：
  *       motor.c 轮询收发；不调用 HAL_FDCAN_ActivateNotification()，FDCAN
  *       外设 IE 位为 0，不会产生中断。若以后改用 FDCAN 中断，需要在这里
  *       补 HAL_FDCAN_IRQHandler(&hfdcanX)，并注意 fdcan.c 把优先级设成了 0
  *       （高于 configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY=5，不能调用
  *       FromISR API，且与 FreeRTOS 冲突），必须同时调整优先级。
  *
  * 中断优先级汇总（数值越小越高；见 main/tim/usart/dma/fdcan/ctrl_tick）：
  *   FDCAN1/2/3 IT0/IT1 : 0（仅 NVIC 使能，IE=0，实际不触发）
  *   DMA1 Stream1 (SBUS) : 5
  *   DMA1 Stream2 (ADC1) : 当前 dma.c 不使能 NVIC（循环 DMA + Battery 轮询）；
  *                         本文件保留入口备用，若启用建议 6/7
  *   DMA1 Stream3/4/5    : 5
  *   UART5 (SBUS)        : 5
  *   TIM6_DAC (LED PWM)  : 6
  *   TIM15 (500 Hz tick) : 6
  *   USART1 ('!' stop)   : 6
  *   TIM7 (HAL tick)     : 1（TICK_INT_PRIORITY，不调用 FreeRTOS API，可高于 5）
  *   SysTick/PendSV      : 15（configKERNEL_INTERRUPT_PRIORITY）
  *
  * 注意：优先级 5~15 的中断里调用 FreeRTOS FromISR API 才安全；本文件中
  *       DMA/UART5/TIM6 的 ISR 只调用 HAL 处理函数，不调用 FreeRTOS API
  *       （SBUS 回调里只更新状态/重启 DMA 接收；TIM6 回调只操作 GPIO）。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "stm32h7xx_it.h"

/* External variables --------------------------------------------------------*/
/* 句柄定义位置：
 *   huart5 / hdma_uart5_rx : Core/Src/usart.c
 *   hdma_adc1              : Core/Src/adc.c
 *   hdma_tim1_ch1 / hdma_tim2_ch1 / hdma_tim2_ch3 : Core/Src/tim.c
 *   htim6                  : Core/Src/tim.c
 */
extern UART_HandleTypeDef huart5;
extern UART_HandleTypeDef huart7;
extern UART_HandleTypeDef huart10;
extern DMA_HandleTypeDef  hdma_uart5_rx;
extern DMA_HandleTypeDef  hdma_adc1;
extern DMA_HandleTypeDef  hdma_tim1_ch1;
extern DMA_HandleTypeDef  hdma_tim2_ch1;
extern DMA_HandleTypeDef  hdma_tim2_ch3;
extern TIM_HandleTypeDef  htim6;

/******************************************************************************/
/*           Cortex Processor Interruption and Exception Handlers             */
/******************************************************************************/

/**
  * @brief  Non maskable interrupt.
  */
void NMI_Handler(void)
{
  while (1)
  {
  }
}

/**
  * @brief  Hard fault interrupt.
  */
void HardFault_Handler(void)
{
  while (1)
  {
  }
}

/**
  * @brief  Memory management fault.
  */
void MemManage_Handler(void)
{
  while (1)
  {
  }
}

/**
  * @brief  Pre-fetch fault, memory access fault.
  */
void BusFault_Handler(void)
{
  while (1)
  {
  }
}

/**
  * @brief  Undefined instruction or illegal state.
  */
void UsageFault_Handler(void)
{
  while (1)
  {
  }
}

/**
  * @brief  Debug monitor.
  */
void DebugMon_Handler(void)
{
  /* 不使用调试监控中断；保持空实现（覆盖启动文件的 [WEAK] 默认死循环）。 */
}

/******************************************************************************/
/*                     STM32H7xx Peripheral Interrupt Handlers                */
/******************************************************************************/

/**
  * @brief  UART5 中断：SBUS 接收（空闲中断 IDLE + 错误处理）。
  * @note   HAL 处理后回调 Bsp/sbus.c 中的 HAL_UARTEx_RxEventCallback() /
  *         HAL_UART_ErrorCallback()。
  */
void UART5_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart5);
}

/**
  * @brief  UART7 中断：TinyF 激光测距（默认前方），115200 8N1 逐字节接收。
  * @note   HAL 回调 User/tof.c 的 HAL_UART_RxCpltCallback() 重新武装接收；
  *         错误回调由 Bsp/sbus.c 统一转发到 Tof_OnUartError()。
  */
void UART7_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart7);
}

/**
  * @brief  USART10 中断：TinyF 激光测距（默认后方），115200 8N1 逐字节接收。
  */
void USART10_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart10);
}

/**
  * @brief  DMA1 Stream1 中断：UART5_RX（SBUS）。
  */
void DMA1_Stream1_IRQHandler(void)
{
  HAL_DMA_IRQHandler(&hdma_uart5_rx);
}

/**
  * @brief  DMA1 Stream2 中断：ADC1（电池电压，循环模式）。
  * @note   当前 Core/Src/dma.c 不使能 DMA1_Stream2_IRQn（循环 DMA 无需 CPU
  *         中断，Battery_Update 直接轮询缓冲区），因此正常情况下不会进入
  *         本函数；保留入口，便于以后需要 DMA 完成/错误回调时直接启用。
  */
void DMA1_Stream2_IRQHandler(void)
{
  HAL_DMA_IRQHandler(&hdma_adc1);
}

/**
  * @brief  DMA1 Stream3 中断：TIM1_CH1（PE09 电量 WS2812 灯带）。
  * @note   完成后 HAL 经 TIM 回调调用 Bsp/ws2812.c 的
  *         HAL_TIM_PWM_PulseFinishedCallback()，释放灯带 busy 状态。
  */
void DMA1_Stream3_IRQHandler(void)
{
  HAL_DMA_IRQHandler(&hdma_tim1_ch1);
}

/**
  * @brief  DMA1 Stream4 中断：TIM2_CH1（PA00 氛围灯带 1）。
  */
void DMA1_Stream4_IRQHandler(void)
{
  HAL_DMA_IRQHandler(&hdma_tim2_ch1);
}

/**
  * @brief  DMA1 Stream5 中断：TIM2_CH3（PA02 氛围灯带 2）。
  */
void DMA1_Stream5_IRQHandler(void)
{
  HAL_DMA_IRQHandler(&hdma_tim2_ch3);
}

/**
  * @brief  TIM6 全局中断：25 kHz 软件 PWM 时基（PE13 大功率 LED）。
  * @note   HAL_TIM_IRQHandler() 清 UIF 后调用
  *         Core/Src/hal_timebase_tim.c 里唯一的
  *         HAL_TIM_PeriodElapsedCallback()，TIM6 分支再调用
  *         App/led_driver_test.c 的 LEDDriver_PWMIsr()。
  */
void TIM6_DAC_IRQHandler(void)
{
  HAL_TIM_IRQHandler(&htim6);
}
