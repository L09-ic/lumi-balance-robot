/**
  ******************************************************************************
  * @file    led_driver_test.c
  * @brief   大功率 LED 驱动模块测试（PE13，软件 PWM 250Hz）
  ******************************************************************************
  */
#include "led_driver_test.h"
#include "tim.h"
#include "demo_config.h"

#define LED_DRIVER_GPIO_PIN     GPIO_PIN_13
#define LED_DRIVER_GPIO_PORT    GPIOE

/** 逻辑亮度 0~100，ISR 里读取 */
static volatile uint8_t s_duty = 0U;
/** 软件 PWM 计数器，只在 TIM6 中断里改 */
static uint8_t s_counter = 0U;

/** 测试状态 */
static uint8_t  s_test_running = 0U;
static uint8_t  s_dir = 0U;      /* 0=变暗，1=变亮 */
static uint8_t  s_cycle = 0U;
static uint32_t s_last_step = 0U;

void LEDDriver_Init(void)
{
  GPIO_InitTypeDef gpio = {0};

  __HAL_RCC_GPIOE_CLK_ENABLE();

  /* 先拉低，再配置为输出，避免上电瞬间误亮 */
  HAL_GPIO_WritePin(LED_DRIVER_GPIO_PORT, LED_DRIVER_GPIO_PIN, GPIO_PIN_RESET);
  gpio.Pin = LED_DRIVER_GPIO_PIN;
  gpio.Mode = GPIO_MODE_OUTPUT_PP;
  gpio.Pull = GPIO_NOPULL;
  gpio.Speed = GPIO_SPEED_FREQ_LOW;
  HAL_GPIO_Init(LED_DRIVER_GPIO_PORT, &gpio);

  s_duty = 0U;
  s_counter = 0U;
  s_test_running = 0U;

  if (HAL_TIM_Base_Start_IT(&htim6) != HAL_OK)
  {
    Error_Handler();
  }
}

void LEDDriver_SetDuty(uint8_t brightness)
{
  if (brightness > LED_DRIVER_PWM_STEPS)
  {
    brightness = LED_DRIVER_PWM_STEPS;
  }
  s_duty = brightness;
}

uint8_t LEDDriver_IsRunning(void)
{
  return s_test_running;
}

void LEDDriver_TestStart(void)
{
  s_duty = LED_DRIVER_MAX_DUTY;    /* 从设定的最亮开始 */
  s_dir = 0U;                      /* 先变暗 */
  s_cycle = 0U;
  s_last_step = HAL_GetTick();
  s_test_running = 1U;
}

void LEDDriver_TestStop(void)
{
  s_test_running = 0U;
  s_duty = 0U;
}

void LEDDriver_Update(void)
{
  uint32_t step_ms;
  uint32_t now;

  if (s_test_running == 0U)
  {
    return;
  }

  /* 每一步的时间：单向渐变时间 / 总步数，例如 1000ms/100 = 10ms */
  step_ms = LED_DRIVER_FADE_MS / LED_DRIVER_PWM_STEPS;
  if (step_ms == 0U)
  {
    step_ms = 1U;
  }

  now = HAL_GetTick();
  if ((now - s_last_step) < step_ms)
  {
    return;
  }
  s_last_step = now;

  if (s_dir == 0U)
  {
    /* 亮 -> 暗 */
    if (s_duty > 0U)
    {
      s_duty--;
    }
    if (s_duty == 0U)
    {
      s_dir = 1U;
    }
  }
  else
  {
    /* 暗 -> 亮（只到设定的最大亮度） */
    if (s_duty < LED_DRIVER_MAX_DUTY)
    {
      s_duty++;
    }
    if (s_duty >= LED_DRIVER_MAX_DUTY)
    {
      s_dir = 0U;
      s_cycle++;

      if (s_cycle >= LED_DRIVER_TEST_CYCLES)
      {
        /* 4 次做完，一直熄灭 */
        s_duty = 0U;
        s_test_running = 0U;
      }
    }
  }
}

/**
  * @brief  TIM6 25kHz 更新中断：软件 PWM
  * @note   由 Core/Src/hal_timebase_tim.c 的 HAL_TIM_PeriodElapsedCallback()
  *         (TIM6 分支) 调用。FreeRTOS 工程里 HAL 时基改到 TIM7，因此 TIM6
  *         只服务本模块，不再承担 HAL_IncTick。
  *         counter 0~99 对应一个 250Hz 周期；counter < duty 时输出"亮"。
  */
void LEDDriver_PWMIsr(void)
{
  uint8_t counter = s_counter + 1U;
  uint8_t duty = s_duty;
  uint8_t on;

  if (counter >= LED_DRIVER_PWM_STEPS)
  {
    counter = 0U;
  }
  s_counter = counter;

  on = (counter < duty) ? 1U : 0U;

#if (LED_DRIVER_ACTIVE_HIGH == 0)
  /* 模块是低电平亮：逻辑"亮"对应输出低 */
  on = (on != 0U) ? 0U : 1U;
#endif

  if (on != 0U)
  {
    GPIOE->BSRR = LED_DRIVER_GPIO_PIN;                    /* 置高 */
  }
  else
  {
    GPIOE->BSRR = (uint32_t)LED_DRIVER_GPIO_PIN << 16U;   /* 置低 */
  }
}
