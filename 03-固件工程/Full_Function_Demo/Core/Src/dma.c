/* DMA interrupt setup for Full_Function_Demo.
 *
 * Stream1 = UART5_RX (SBUS)
 * Stream2 = ADC1 (battery voltage, circular DMA; no NVIC needed)
 * Stream3 = TIM1_CH1 (PE09 battery WS2812 strip)
 * Stream4 = TIM2_CH1 (PA00 state strip)
 * Stream5 = TIM2_CH3 (PA02 state strip)
 *
 * Streams 1/3/4/5 need their NVIC IRQs enabled: the WS2812 driver waits for
 * the DMA completion callback before it can start the next frame.  None of
 * these ISRs calls a FreeRTOS API, so priority 5 is safe with
 * configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY = 5.
 *
 * Stream2 (ADC1) runs in circular mode and Battery_Update() reads the buffer
 * by polling; no ADC callback is used.  Leaving its NVIC disabled avoids a
 * potentially high-rate DMA TC interrupt competing with the 500 Hz control
 * loop.  (The handler remains in stm32h7xx_it.c for completeness.)
 */
#include "dma.h"

void MX_DMA_Init(void)
{
  __HAL_RCC_DMA1_CLK_ENABLE();

  HAL_NVIC_SetPriority(DMA1_Stream1_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream1_IRQn);

  HAL_NVIC_SetPriority(DMA1_Stream3_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream3_IRQn);

  HAL_NVIC_SetPriority(DMA1_Stream4_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream4_IRQn);

  HAL_NVIC_SetPriority(DMA1_Stream5_IRQn, 5, 0);
  HAL_NVIC_EnableIRQ(DMA1_Stream5_IRQn);
}
