/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    dma.c
  * @brief   DMA 控制器初始化（UART5_RX 用 DMA1_Stream1）
  ******************************************************************************
  */
/* USER CODE END Header */

/* Includes ------------------------------------------------------------------*/
#include "dma.h"

void MX_DMA_Init(void)
{
  /* DMA1 控制器时钟 */
  __HAL_RCC_DMA1_CLK_ENABLE();

  /* UART5_RX -> DMA1_Stream1。用的不是 0/1 号的 SPI 流，指向明确：
   *   Stream1 = UART5_RX（本工程）
   * 若以后和别的工程合并，注意开源轮腿工程用 DMA1_Stream0/1 给 BMI088 SPI2，
   * 合并时把 UART5_RX 换到其它空闲流即可（DMAMUX 任意流都能映射）。
   * 另外：DMA 缓冲区必须在 AXI SRAM / SRAM1~4，不能放 DTCM。 */
  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);
}
