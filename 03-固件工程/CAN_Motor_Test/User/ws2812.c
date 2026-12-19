/**
  ******************************************************************************
  * @file    ws2812.c
  * @brief   On-board WS2812 status LED (SPI6_MOSI = PA7, DM-MC02).
  *
  * The LED is used as a PC-independent test indicator:
  *   blue   : no motor feedback at all (CAN/ID/baud/wiring problem)
  *   red    : some feedback, but not all six motors answer correctly
  *   orange : all six answer correctly, but not all are enabled
  *   green  : all six motors are enabled
  ******************************************************************************
  */
#include "ws2812.h"

SPI_HandleTypeDef hspi6;
static uint8_t s_ws2812_ready;

/* SPI6 at 6 MHz (HSE 24 MHz / 4): 0 -> 0x60, 1 -> 0x78. */
#define WS2812_LOW   0x60U
#define WS2812_HIGH  0x78U

void ws2812_init(void)
{
  hspi6.Instance = SPI6;
  hspi6.Init.Mode = SPI_MODE_MASTER;
  hspi6.Init.Direction = SPI_DIRECTION_2LINES_TXONLY;
  hspi6.Init.DataSize = SPI_DATASIZE_8BIT;
  hspi6.Init.CLKPolarity = SPI_POLARITY_LOW;
  hspi6.Init.CLKPhase = SPI_PHASE_2EDGE;
  hspi6.Init.NSS = SPI_NSS_SOFT;
  hspi6.Init.BaudRatePrescaler = SPI_BAUDRATEPRESCALER_4;
  hspi6.Init.FirstBit = SPI_FIRSTBIT_MSB;
  hspi6.Init.TIMode = SPI_TIMODE_DISABLE;
  hspi6.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
  hspi6.Init.CRCPolynomial = 0U;
  hspi6.Init.NSSPMode = SPI_NSS_PULSE_ENABLE;
  hspi6.Init.NSSPolarity = SPI_NSS_POLARITY_LOW;
  hspi6.Init.FifoThreshold = SPI_FIFO_THRESHOLD_01DATA;
  hspi6.Init.TxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi6.Init.RxCRCInitializationPattern = SPI_CRC_INITIALIZATION_ALL_ZERO_PATTERN;
  hspi6.Init.MasterSSIdleness = SPI_MASTER_SS_IDLENESS_00CYCLE;
  hspi6.Init.MasterInterDataIdleness = SPI_MASTER_INTERDATA_IDLENESS_00CYCLE;
  hspi6.Init.MasterReceiverAutoSusp = SPI_MASTER_RX_AUTOSUSP_DISABLE;
  hspi6.Init.MasterKeepIOState = SPI_MASTER_KEEP_IO_STATE_DISABLE;
  hspi6.Init.IOSwap = SPI_IO_SWAP_DISABLE;

  if (HAL_SPI_Init(&hspi6) != HAL_OK)
  {
    /* The LED is only a diagnostic; never block the CAN test on it. */
    return;
  }
  s_ws2812_ready = 1U;
}

void HAL_SPI_MspInit(SPI_HandleTypeDef *spiHandle)
{
  GPIO_InitTypeDef gpio = {0};
  RCC_PeriphCLKInitTypeDef periph = {0};

  if (spiHandle->Instance == SPI6)
  {
    /* SPI6 kernel clock: HSE 24 MHz, prescaler 4 -> 6 MHz. */
    periph.PeriphClockSelection = RCC_PERIPHCLK_SPI6;
    periph.Spi6ClockSelection = RCC_SPI6CLKSOURCE_HSE;
    if (HAL_RCCEx_PeriphCLKConfig(&periph) != HAL_OK)
    {
      return;
    }

    __HAL_RCC_SPI6_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /**SPI6 GPIO Configuration
    PA5  ------> SPI6_SCK  (not connected to the LED, harmless)
    PA7  ------> SPI6_MOSI (WS2812 data)
    */
    gpio.Pin = GPIO_PIN_5 | GPIO_PIN_7;
    gpio.Mode = GPIO_MODE_AF_PP;
    gpio.Pull = GPIO_NOPULL;
    gpio.Speed = GPIO_SPEED_FREQ_VERY_HIGH;
    gpio.Alternate = GPIO_AF8_SPI6;
    HAL_GPIO_Init(GPIOA, &gpio);
  }
}

void ws2812_set(uint8_t r, uint8_t g, uint8_t b)
{
  uint8_t txbuf[24];
  uint8_t zeros[64] = {0};
  uint8_t bit;
  uint8_t i;

  if (s_ws2812_ready == 0U)
  {
    return;
  }

  /* WS2812 expects G, R, B, MSB first. */
  for (i = 0U; i < 8U; i++)
  {
    bit = (uint8_t)(1U << i);
    txbuf[7U - i] = ((g & bit) != 0U) ? WS2812_HIGH : WS2812_LOW;
    txbuf[15U - i] = ((r & bit) != 0U) ? WS2812_HIGH : WS2812_LOW;
    txbuf[23U - i] = ((b & bit) != 0U) ? WS2812_HIGH : WS2812_LOW;
  }

  (void)HAL_SPI_Transmit(&hspi6, txbuf, 24U, 10U);
  /* >50 us low to latch the LED. */
  (void)HAL_SPI_Transmit(&hspi6, zeros, (uint16_t)sizeof(zeros), 10U);
}
