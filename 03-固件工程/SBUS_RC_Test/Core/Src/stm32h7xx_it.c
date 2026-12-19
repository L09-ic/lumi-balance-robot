/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    stm32h7xx_it.c
  * @brief   中断服务程序：SysTick + UART5（SBUS）+ DMA1_Stream1
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "main.h"
#include "stm32h7xx_it.h"

/* External variables --------------------------------------------------------*/
extern UART_HandleTypeDef huart5;
extern DMA_HandleTypeDef  hdma_uart5_rx;

/******************************************************************************/
/*            Cortex Processor Interruption and Exception Handlers            */
/******************************************************************************/
void NMI_Handler(void)
{
  while (1)
  {
  }
}

void HardFault_Handler(void)
{
  while (1)
  {
  }
}

void MemManage_Handler(void)
{
  while (1)
  {
  }
}

void BusFault_Handler(void)
{
  while (1)
  {
  }
}

void UsageFault_Handler(void)
{
  while (1)
  {
  }
}

void SVC_Handler(void)
{
}

void DebugMon_Handler(void)
{
}

void PendSV_Handler(void)
{
}

void SysTick_Handler(void)
{
  HAL_IncTick();
}

/******************************************************************************/
/*                     STM32H7xx Peripheral Interrupt Handlers                */
/******************************************************************************/

/**
  * @brief  UART5 中断：SBUS 接收用，空闲中断（IDLE）在这里被 HAL 处理
  * @note   HAL 处理 IDLE/错误后分别调用 HAL_UARTEx_RxEventCallback /
  *         HAL_UART_ErrorCallback，具体逻辑在 Bsp/sbus.c 里
  */
void UART5_IRQHandler(void)
{
  HAL_UART_IRQHandler(&huart5);
}

/**
  * @brief  DMA1 Stream1 中断：UART5_RX 的 DMA 传输（完成/错误/中止）
  */
void DMA1_Stream1_IRQHandler(void)
{
  HAL_DMA_IRQHandler(&hdma_uart5_rx);
}
