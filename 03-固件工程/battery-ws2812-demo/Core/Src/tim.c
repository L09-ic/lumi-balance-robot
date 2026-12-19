/**
  ******************************************************************************
  * @file    tim.c
  * @brief   TIM1 / TIM2 PWM + DMA 初始化（三条 WS2812 灯带）
  ******************************************************************************
  * TIM1 CH1 -> PE09 : 电量指示灯带 33 颗，DMA1_Stream3
  * TIM2 CH1 -> PA00 : 氛围灯带 1  30 颗，DMA1_Stream4
  * TIM2 CH3 -> PA02 : 氛围灯带 2  30 颗，DMA1_Stream5
  *
  * TIM1 在 APB2、TIM2 在 APB1，均为 120MHz x2 = 240MHz。
  * ARR = 240MHz/800kHz - 1 = 299，对应 WS2812 的 1.25us 位宽。
  ******************************************************************************
  */
#include "tim.h"
#include "demo_config.h"

/* ARR = 240MHz / 800kHz - 1 = 299 */
#define TIM_PWM_ARR         ((WS2812_TIM_CLK_HZ / 800000UL) - 1UL)

/* TIM6：250Hz x 100 步 = 25kHz tick；ARR = 240MHz/25kHz - 1 = 9599 */
#define LED_DRIVER_TIM_ARR  ((LED_DRIVER_TIM_CLK_HZ / (LED_DRIVER_PWM_FREQ_HZ * LED_DRIVER_PWM_STEPS)) - 1U)

#if (LED_DRIVER_TIM_ARR > 65535U)
#error "TIM6 ARR out of 16-bit range, check LED_DRIVER_* macros"
#endif

TIM_HandleTypeDef htim1;
DMA_HandleTypeDef hdma_tim1_ch1;

TIM_HandleTypeDef htim2;
DMA_HandleTypeDef hdma_tim2_ch1;
DMA_HandleTypeDef hdma_tim2_ch3;

/* TIM6：大功率 LED 驱动的软件 PWM 时基 */
TIM_HandleTypeDef htim6;

/* TIM12_CH2：板载 MLT-5020 无源蜂鸣器（PB15） */
TIM_HandleTypeDef htim12;

/** 通用 DMA 配置：内存 -> 定时器 CCR，Word/Word，Normal 模式 */
static void TIM_PWM_DMA_Config(DMA_HandleTypeDef *hdma, void *stream, uint32_t request)
{
  hdma->Instance = stream;
  hdma->Init.Request = request;
  hdma->Init.Direction = DMA_MEMORY_TO_PERIPH;
  hdma->Init.PeriphInc = DMA_PINC_DISABLE;
  hdma->Init.MemInc = DMA_MINC_ENABLE;
  hdma->Init.PeriphDataAlignment = DMA_PDATAALIGN_WORD;
  hdma->Init.MemDataAlignment = DMA_MDATAALIGN_WORD;
  hdma->Init.Mode = DMA_NORMAL;
  hdma->Init.Priority = DMA_PRIORITY_HIGH;
  hdma->Init.FIFOMode = DMA_FIFOMODE_DISABLE;
  hdma->Init.FIFOThreshold = DMA_FIFO_THRESHOLD_FULL;
  hdma->Init.MemBurst = DMA_MBURST_SINGLE;
  hdma->Init.PeriphBurst = DMA_PBURST_SINGLE;
  if (HAL_DMA_Init(hdma) != HAL_OK)
  {
    Error_Handler();
  }
}

/* ============================== TIM1 (PE09) ============================== */

void MX_TIM1_Init(void)
{
  TIM_OC_InitTypeDef sConfigOC = {0};

  htim1.Instance = TIM1;
  htim1.Init.Prescaler = 0;
  htim1.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim1.Init.Period = TIM_PWM_ARR;
  htim1.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim1.Init.RepetitionCounter = 0;
  htim1.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim1) != HAL_OK)
  {
    Error_Handler();
  }

  /* PWM 模式 1，初始占空比 0；HAL 会同时置 OCxPE（CCR 预装载） */
  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim1, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }

  /* 配置 PE09 为 TIM1_CH1 复用功能 */
  HAL_TIM_MspPostInit(&htim1);
}

/* ============================== TIM2 (PA00/PA02) ========================= */

void MX_TIM2_Init(void)
{
  TIM_OC_InitTypeDef sConfigOC = {0};

  htim2.Instance = TIM2;
  htim2.Init.Prescaler = 0;
  htim2.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim2.Init.Period = TIM_PWM_ARR;
  htim2.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim2.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim2) != HAL_OK)
  {
    Error_Handler();
  }

  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCNPolarity = TIM_OCNPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  sConfigOC.OCIdleState = TIM_OCIDLESTATE_RESET;
  sConfigOC.OCNIdleState = TIM_OCNIDLESTATE_RESET;
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_1) != HAL_OK)
  {
    Error_Handler();
  }
  if (HAL_TIM_PWM_ConfigChannel(&htim2, &sConfigOC, TIM_CHANNEL_3) != HAL_OK)
  {
    Error_Handler();
  }

  /* 配置 PA00 = TIM2_CH1，PA02 = TIM2_CH3 */
  HAL_TIM_MspPostInit(&htim2);
}

/* ============================== TIM6 (PE13 LED 测试) =================== */

void MX_TIM6_Init(void)
{
  htim6.Instance = TIM6;
  htim6.Init.Prescaler = 0;
  htim6.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim6.Init.Period = LED_DRIVER_TIM_ARR;
  htim6.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim6.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
}

/* ============================== TIM12 (PB15 蜂鸣器) ==================== */

void MX_TIM12_Init(void)
{
  TIM_OC_InitTypeDef sConfigOC = {0};

  htim12.Instance = TIM12;
  htim12.Init.Prescaler = 240U - 1U;   /* 240MHz / 240 = 1MHz */
  htim12.Init.CounterMode = TIM_COUNTERMODE_UP;
  htim12.Init.Period = 249U;           /* 1MHz / 250 = 4kHz，默认音调 */
  htim12.Init.ClockDivision = TIM_CLOCKDIVISION_DIV1;
  htim12.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_PWM_Init(&htim12) != HAL_OK)
  {
    Error_Handler();
  }

  sConfigOC.OCMode = TIM_OCMODE_PWM1;
  sConfigOC.Pulse = 0;
  sConfigOC.OCPolarity = TIM_OCPOLARITY_HIGH;
  sConfigOC.OCFastMode = TIM_OCFAST_DISABLE;
  if (HAL_TIM_PWM_ConfigChannel(&htim12, &sConfigOC, TIM_CHANNEL_2) != HAL_OK)
  {
    Error_Handler();
  }

  /* PB15 = TIM12_CH2 (AF2) */
  HAL_TIM_MspPostInit(&htim12);
}

/* ============================== MSP ===================================== */

void HAL_TIM_Base_MspInit(TIM_HandleTypeDef *htim_base)
{
  if (htim_base->Instance == TIM6)
  {
    __HAL_RCC_TIM6_CLK_ENABLE();

    /* 25kHz 更新中断：优先级 6（ADC DMA 为 0，WS2812 DMA 为 5） */
    HAL_NVIC_SetPriority(TIM6_DAC_IRQn, 6, 0);
    HAL_NVIC_EnableIRQ(TIM6_DAC_IRQn);
  }
}

void HAL_TIM_Base_MspDeInit(TIM_HandleTypeDef *htim_base)
{
  if (htim_base->Instance == TIM6)
  {
    __HAL_RCC_TIM6_CLK_DISABLE();
    HAL_NVIC_DisableIRQ(TIM6_DAC_IRQn);
  }
}

void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *tim_pwmHandle)
{
  if (tim_pwmHandle->Instance == TIM1)
  {
    __HAL_RCC_TIM1_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    /* TIM1_CH1 -> DMA1_Stream3 (DMAMUX 请求 11)
       选 Stream3 是为了避开开源轮腿工程里 SPI2 占用的 DMA1_Stream0/1 */
    TIM_PWM_DMA_Config(&hdma_tim1_ch1, DMA1_Stream3, DMA_REQUEST_TIM1_CH1);
    __HAL_LINKDMA(tim_pwmHandle, hdma[TIM_DMA_ID_CC1], hdma_tim1_ch1);
  }
  else if (tim_pwmHandle->Instance == TIM2)
  {
    __HAL_RCC_TIM2_CLK_ENABLE();
    __HAL_RCC_DMA1_CLK_ENABLE();

    /* TIM2_CH1 -> DMA1_Stream4 (DMAMUX 请求 18) : PA00 氛围灯 1 */
    TIM_PWM_DMA_Config(&hdma_tim2_ch1, DMA1_Stream4, DMA_REQUEST_TIM2_CH1);
    __HAL_LINKDMA(tim_pwmHandle, hdma[TIM_DMA_ID_CC1], hdma_tim2_ch1);

    /* TIM2_CH3 -> DMA1_Stream5 (DMAMUX 请求 20) : PA02 氛围灯 2 */
    TIM_PWM_DMA_Config(&hdma_tim2_ch3, DMA1_Stream5, DMA_REQUEST_TIM2_CH3);
    __HAL_LINKDMA(tim_pwmHandle, hdma[TIM_DMA_ID_CC3], hdma_tim2_ch3);
  }
  else if (tim_pwmHandle->Instance == TIM12)
  {
    __HAL_RCC_TIM12_CLK_ENABLE();
  }
}

void HAL_TIM_PWM_MspDeInit(TIM_HandleTypeDef *tim_pwmHandle)
{
  if (tim_pwmHandle->Instance == TIM1)
  {
    __HAL_RCC_TIM1_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOE, GPIO_PIN_9);
    HAL_DMA_DeInit(tim_pwmHandle->hdma[TIM_DMA_ID_CC1]);
  }
  else if (tim_pwmHandle->Instance == TIM2)
  {
    __HAL_RCC_TIM2_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOA, GPIO_PIN_0 | GPIO_PIN_2);
    HAL_DMA_DeInit(tim_pwmHandle->hdma[TIM_DMA_ID_CC1]);
    HAL_DMA_DeInit(tim_pwmHandle->hdma[TIM_DMA_ID_CC3]);
  }
  else if (tim_pwmHandle->Instance == TIM12)
  {
    __HAL_RCC_TIM12_CLK_DISABLE();
    HAL_GPIO_DeInit(GPIOB, GPIO_PIN_15);
  }
}

void HAL_TIM_MspPostInit(TIM_HandleTypeDef *timHandle)
{
  GPIO_InitTypeDef GPIO_InitStruct = {0};

  if (timHandle->Instance == TIM1)
  {
    __HAL_RCC_GPIOE_CLK_ENABLE();

    /**TIM1 GPIO Configuration
    PE9     ------> TIM1_CH1
    */
    GPIO_InitStruct.Pin = GPIO_PIN_9;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF1_TIM1;
    HAL_GPIO_Init(GPIOE, &GPIO_InitStruct);
  }
  else if (timHandle->Instance == TIM2)
  {
    __HAL_RCC_GPIOA_CLK_ENABLE();

    /**TIM2 GPIO Configuration
    PA0     ------> TIM2_CH1
    PA2     ------> TIM2_CH3
    */
    GPIO_InitStruct.Pin = GPIO_PIN_0 | GPIO_PIN_2;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_HIGH;
    GPIO_InitStruct.Alternate = GPIO_AF1_TIM2;
    HAL_GPIO_Init(GPIOA, &GPIO_InitStruct);
  }
  else if (timHandle->Instance == TIM12)
  {
    __HAL_RCC_GPIOB_CLK_ENABLE();

    /**TIM12 GPIO Configuration
    PB15     ------> TIM12_CH2
    */
    GPIO_InitStruct.Pin = GPIO_PIN_15;
    GPIO_InitStruct.Mode = GPIO_MODE_AF_PP;
    GPIO_InitStruct.Pull = GPIO_NOPULL;
    GPIO_InitStruct.Speed = GPIO_SPEED_FREQ_LOW;
    GPIO_InitStruct.Alternate = GPIO_AF2_TIM12;
    HAL_GPIO_Init(GPIOB, &GPIO_InitStruct);
  }
}
