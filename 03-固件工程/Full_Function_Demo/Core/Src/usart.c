/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file    usart.c
  * @brief   USART1（调试日志，115200 8N1）+ UART5（SBUS，100000 8E2）
  ******************************************************************************
  * UART5 引脚：
  *   PD02 -> UART5_RX（AF8）  <- 板载 SBUS 口的信号脚
  *   本工程只收不发，所以不配置 UART5_TX，也不占用 PB13/PC12（这两个脚在
  *   开源轮腿工程里是 SPI2_SCK / SPI2 相关信号）。
  *
  * SBUS 串口参数（板卡说明书第 6 节）：
  *   100000 bps、8 数据位、偶校验、2 停止位
  *   STM32 没有"8 数据位 + 偶校验"的独立选项，标准做法是用
  *   UART_WORDLENGTH_9B + UART_PARITY_EVEN，校验位占掉第 9 位，
  *   实际就是 8 数据位 + 偶校验（达妙官方 DBUS 例程同做法）。
  ******************************************************************************
  */
/* USER CODE END Header */
/* Includes ------------------------------------------------------------------*/
#include "usart.h"

/* USER CODE BEGIN 0 */
#include "sbus_config.h"
#include "tof_config.h"
#include <stdio.h>

/*
 * printf() 重定向（MicroLIB 用 fputc）。
 * 一次发一个字节，115200 下约 87us/字节，足够打印测试日志；
 * 超时给得短，保证没接串口时也不会卡死主循环。
 */
int fputc(int ch, FILE *f)
{
  (void)f;
  (void)HAL_UART_Transmit(&huart1, (uint8_t *)&ch, 1U, 20U);
  return ch;
}
/* USER CODE END 0 */

UART_HandleTypeDef huart5;
UART_HandleTypeDef huart1;
UART_HandleTypeDef huart7;
UART_HandleTypeDef huart10;
DMA_HandleTypeDef  hdma_uart5_rx;

/* USART1 init function（调试日志，115200 8N1） */
void MX_USART1_UART_Init(void)
{
  huart1.Instance          = USART1;
  huart1.Init.BaudRate     = 115200;
  huart1.Init.WordLength   = UART_WORDLENGTH_8B;
  huart1.Init.StopBits     = UART_STOPBITS_1;
  huart1.Init.Parity       = UART_PARITY_NONE;
  huart1.Init.Mode         = UART_MODE_TX_RX;
  huart1.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
  huart1.Init.OverSampling = UART_OVERSAMPLING_16;
  huart1.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart1.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart1.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart1) != HAL_OK)
  {
    Error_Handler();
  }
}

/* UART5 init function（SBUS：100000 bps / 8 数据位 / 偶校验 / 2 停止位） */
void MX_UART5_Init(void)
{
  huart5.Instance          = UART5;
  huart5.Init.BaudRate     = SBUS_UART_BAUDRATE;
  huart5.Init.WordLength   = UART_WORDLENGTH_9B;    /* 9bit = 8 数据位 + 校验位 */
  huart5.Init.StopBits     = UART_STOPBITS_2;
  huart5.Init.Parity       = UART_PARITY_EVEN;
  huart5.Init.Mode         = UART_MODE_RX;          /* SBUS 口只有 RX，不需要发送 */
  huart5.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
  huart5.Init.OverSampling = UART_OVERSAMPLING_16;
  huart5.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart5.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart5.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart5) != HAL_OK)
  {
    Error_Handler();
  }

  /* 关掉 FIFO：SBUS 一帧只有 25 字节，靠"线路空闲中断"分包，
   * FIFO 的阈值/超时行为会让空闲判断变得不好预测，关掉最稳。 */
  if (HAL_UARTEx_DisableFifoMode(&huart5) != HAL_OK)
  {
    Error_Handler();
  }
}

/* UART7 (PE7 RX, PE8 TX): front/rear TinyF laser range finder, 115200 8N1.
 * Only RX is used by the firmware; the TX pin is left unconfigured because
 * baud/frame-rate reconfiguration is not needed at runtime. */
void MX_UART7_Init(void)
{
  huart7.Instance          = UART7;
  huart7.Init.BaudRate     = TOF_UART_BAUD;
  huart7.Init.WordLength   = UART_WORDLENGTH_8B;
  huart7.Init.StopBits     = UART_STOPBITS_1;
  huart7.Init.Parity       = UART_PARITY_NONE;
  huart7.Init.Mode         = UART_MODE_RX;
  huart7.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
  huart7.Init.OverSampling = UART_OVERSAMPLING_16;
  huart7.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart7.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart7.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart7) != HAL_OK)
  {
    Error_Handler();
  }
}

/* USART10 (PE2 RX, PE3 TX): other TinyF laser range finder, 115200 8N1. */
void MX_USART10_Init(void)
{
  huart10.Instance          = USART10;
  huart10.Init.BaudRate     = TOF_UART_BAUD;
  huart10.Init.WordLength   = UART_WORDLENGTH_8B;
  huart10.Init.StopBits     = UART_STOPBITS_1;
  huart10.Init.Parity       = UART_PARITY_NONE;
  huart10.Init.Mode         = UART_MODE_RX;
  huart10.Init.HwFlowCtl    = UART_HWCONTROL_NONE;
  huart10.Init.OverSampling = UART_OVERSAMPLING_16;
  huart10.Init.OneBitSampling = UART_ONE_BIT_SAMPLE_DISABLE;
  huart10.Init.ClockPrescaler = UART_PRESCALER_DIV1;
  huart10.AdvancedInit.AdvFeatureInit = UART_ADVFEATURE_NO_INIT;
  if (HAL_UART_Init(&huart10) != HAL_OK)
  {
    Error_Handler();
  }
}

void HAL_UART_MspInit(UART_HandleTypeDef *uartHandle)
{
  GPIO_InitTypeDef       GPIO_InitStruct = {0};
  RCC_PeriphCLKInitTypeDef PeriphClkInitStruct = {0};

  if (uartHandle->Instance == UART5)
  {
    /* UART5 时钟源：D2PCLK1（APB1，本工程 120 MHz） */
    PeriphClkInitStruct.PeriphClockSelection   = RCC_PERIPHCLK_UART5;
    PeriphClkInitStruct.Usart234578ClockSelection = RCC_USART234578CLKSOURCE_D2PCLK1;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
    {
      Error_Handler();
    }

    __HAL_RCC_UART5_CLK_ENABLE();
    __HAL_RCC_GPIOD_CLK_ENABLE();

    /**UART5 GPIO Configuration
    PD2  ------> UART5_RX（板载 SBUS 口信号脚）
    */
    GPIO_InitStruct.Pin       = SBUS_RX_PIN;
    GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
    /* 上拉：接收机没插/没上电时线路保持高电平（UART 空闲态），
     * 不会因为悬空而狂报帧错误；接上接收机后它自己会推挽驱动，不受影响。 */
    GPIO_InitStruct.Pull      = GPIO_PULLUP;
    GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF8_UART5;
    HAL_GPIO_Init(GPIOD, &GPIO_InitStruct);

    /* UART5_RX DMA：DMA1_Stream1，Normal 模式（配合空闲中断分包） */
    hdma_uart5_rx.Instance                 = DMA1_Stream1;
    hdma_uart5_rx.Init.Request             = DMA_REQUEST_UART5_RX;
    hdma_uart5_rx.Init.Direction           = DMA_PERIPH_TO_MEMORY;
    hdma_uart5_rx.Init.PeriphInc           = DMA_PINC_DISABLE;
    hdma_uart5_rx.Init.MemInc              = DMA_MINC_ENABLE;
    hdma_uart5_rx.Init.PeriphDataAlignment = DMA_PDATAALIGN_BYTE;
    hdma_uart5_rx.Init.MemDataAlignment    = DMA_MDATAALIGN_BYTE;
    hdma_uart5_rx.Init.Mode                = DMA_NORMAL;
    hdma_uart5_rx.Init.Priority            = DMA_PRIORITY_HIGH;
    hdma_uart5_rx.Init.FIFOMode            = DMA_FIFOMODE_DISABLE;
    if (HAL_DMA_Init(&hdma_uart5_rx) != HAL_OK)
    {
      Error_Handler();
    }

    __HAL_LINKDMA(uartHandle, hdmarx, hdma_uart5_rx);

    /* UART5 中断：空闲中断（IDLE）用来判断"一帧收完了" */
    HAL_NVIC_SetPriority(UART5_IRQn, 5, 0);
    HAL_NVIC_EnableIRQ(UART5_IRQn);
  }
  else if (uartHandle->Instance == USART1)
  {
    /* USART1 时钟源：D2PCLK2（APB2，本工程 120 MHz） */
    PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_USART1;
    PeriphClkInitStruct.Usart16ClockSelection = RCC_USART16910CLKSOURCE_D2PCLK2;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
    {
      Error_Handler();
    }

    __HAL_RCC_USART1_CLK_ENABLE();
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /**USART1 GPIO Configuration
    PA9  ------> USART1_TX
    PA10 ------> USART1_RX
    */
    GPIO_InitStruct.Pin       = GPIO_PIN_9 | GPIO_PIN_10;
    GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull      = GPIO_NOPULL;
    GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF7_USART1;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  }
  else if (uartHandle->Instance == UART7)
  {
    /* UART7 kernel clock: D2PCLK1 (APB1, 120 MHz) */
    PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_UART7;
    PeriphClkInitStruct.Usart234578ClockSelection = RCC_USART234578CLKSOURCE_D2PCLK1;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
    {
      Error_Handler();
    }

    __HAL_RCC_UART7_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    /**UART7 GPIO Configuration: PE7 = UART7_RX (AF7).  Only RX is configured. */
    GPIO_InitStruct.Pin       = GPIO_PIN_7;
    GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull      = GPIO_PULLUP;   /* idle high if module unplugged */
    GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF7_UART7;
    HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

    /* Lower priority than the 500 Hz control tick / USART1 stop input.
     * The callback only feeds an 11-byte ASCII parser, never blocks and
     * does not call any FreeRTOS API. */
    HAL_NVIC_SetPriority(UART7_IRQn, 8, 0);
    HAL_NVIC_EnableIRQ(UART7_IRQn);
  }
  else if (uartHandle->Instance == USART10)
  {
    /* USART10 kernel clock: D2PCLK2 (APB2, 120 MHz) */
    PeriphClkInitStruct.PeriphClockSelection = RCC_PERIPHCLK_USART10;
    /* Older HAL revision shares the USART1/6/9/10 field name. */
    PeriphClkInitStruct.Usart16ClockSelection = RCC_USART16910CLKSOURCE_D2PCLK2;
    if (HAL_RCCEx_PeriphCLKConfig(&PeriphClkInitStruct) != HAL_OK)
    {
      Error_Handler();
    }

    __HAL_RCC_USART10_CLK_ENABLE();
    __HAL_RCC_GPIOE_CLK_ENABLE();
    /**USART10 GPIO Configuration: PE2 = USART10_RX (AF4).  Only RX is configured. */
    GPIO_InitStruct.Pin       = GPIO_PIN_2;
    GPIO_InitStruct.Mode      = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull      = GPIO_PULLUP;   /* idle high if module unplugged */
    GPIO_InitStruct.Speed     = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF4_USART10;
    HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);

    HAL_NVIC_SetPriority(USART10_IRQn, 8, 0);
    HAL_NVIC_EnableIRQ(USART10_IRQn);
  }
}

void HAL_UART_MspDeInit(UART_HandleTypeDef *uartHandle)
{
  if (uartHandle->Instance == UART5)
  {
    __HAL_RCC_UART5_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOD, SBUS_RX_PIN);
    (void)HAL_DMA_DeInit(uartHandle->hdmarx);
    HAL_NVIC_DisableIRQ(UART5_IRQn);
  }
  else if (uartHandle->Instance == USART1)
  {
    __HAL_RCC_USART1_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_9 | GPIO_PIN_10);
  }
  else if (uartHandle->Instance == UART7)
  {
    __HAL_RCC_UART7_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOE, GPIO_PIN_7);
    HAL_NVIC_DisableIRQ(UART7_IRQn);
  }
  else if (uartHandle->Instance == USART10)
  {
    __HAL_RCC_USART10_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOE, GPIO_PIN_2);
    HAL_NVIC_DisableIRQ(USART10_IRQn);
  }
}

/* USER CODE BEGIN 1 */

/* USER CODE END 1 */
