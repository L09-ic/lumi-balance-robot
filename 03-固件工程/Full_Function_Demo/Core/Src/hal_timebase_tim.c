/**
  ******************************************************************************
  * @file    hal_timebase_tim.c
  * @brief   FreeRTOS 工程里的 HAL 1 ms 时基（TIM7）+ TIM6 软件 PWM 回调分发
  ******************************************************************************
  * 背景：
  *   - FreeRTOS 的 ARM_CM4F port 占用 SysTick 作为 RTOS tick（1000 Hz），
  *     因此 HAL 的 HAL_IncTick() 不能再由 SysTick 驱动。
  *   - 本工程用 TIM7（APB1 定时器）产生 1 ms 更新中断作为 HAL tick。
  *   - TIM6 被 PE13 大功率 LED 的 25 kHz 软件 PWM 占用（App/led_driver_test.c），
  *     所以不能用 TIM6 做 HAL 时基；TIM7 是基本定时器（无输出引脚，本工程不
  *     使用其 DMA 请求），与 TIM1/TIM2/TIM6/TIM12/TIM15 均不冲突。
  *
  * TIM7 时钟计算：
  *   APB1 时钟 PCLK1 = 120 MHz（AHB 240 MHz / 2，APB1 分频不为 1 时定时器时钟 x2）
  *   => TIM7CLK = 240 MHz
  *   PSC = 240 MHz / 1 MHz - 1 = 239
  *   ARR = 1 MHz / 1000 Hz - 1 = 999
  *   注意：HAL_Init() 里第一次调用 HAL_InitTick() 时系统还在复位默认时钟
  *   （HSI 64 MHz），不能把 240 MHz 写死；下面按 HAL_RCC_GetPCLK1Freq() 与
  *   APB1 分频动态计算。SystemClock_Config() 的 HAL_RCC_ClockConfig() 最后
  *   会再次调用 HAL_InitTick(uwTickPrio)，此时自动改成 240 MHz 下的分频值。
  *
  * 中断优先级：
  *   HAL_Init() 传入的 TickPriority = TICK_INT_PRIORITY = 1（stm32h7xx_hal_conf.h）。
  *   TIM7 只调用 HAL_IncTick()，不调用任何 FreeRTOS API，所以可以高于
  *   configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY(5)：这样即使任务在 FreeRTOS
  *   临界区（BASEPRI 屏蔽优先级 >= 5 的中断）里，HAL_GetTick() 仍会按 1 ms 前进，
  *   避免关键段内 HAL tick 停走。若以后在 TIM7 路径里调用 FromISR API，必须把
  *   TICK_INT_PRIORITY 改到 >= 5。SysTick/PendSV 由内核设为最低优先级 15。
  *
  * 本文件职责：
  *   1) 覆盖 HAL 弱函数 HAL_InitTick()/HAL_SuspendTick()/HAL_ResumeTick()，
  *      将 HAL tick 从 SysTick 迁到 TIM7；
  *   2) 定义 TIM7_IRQHandler()（启动文件向量名）；
  *   3) 定义全工程唯一的 HAL_TIM_PeriodElapsedCallback()：
  *        - TIM7 -> HAL_IncTick()（HAL 1 ms tick）
  *        - TIM6 -> LEDDriver_PWMIsr()（PE13 25 kHz 软件 PWM，定义在
  *                  App/led_driver_test.c；这里给一个 __weak 空实现，
  *                  若该文件未参与链接也不会报未定义符号）
  *
  * 注意：stm32h7xx_it.c 中不要再定义 TIM7_IRQHandler 或
  *       HAL_TIM_PeriodElapsedCallback。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"
#include "stm32h7xx_hal_tim.h"

/* Externals ----------------------------------------------------------------*/
/* TIM6 的更新中断回调在 App/led_driver_test.c 中实现（强符号会覆盖下面的弱定义）。
 * 不直接包含 led_driver_test.h，避免对 App 目录 include 路径的额外依赖。 */
extern void LEDDriver_PWMIsr(void);

/* Private define -----------------------------------------------------------*/
#define TIM7_TICK_CLOCK_HZ      1000000UL   /* 计数时钟 1 MHz */
#define TIM7_TICK_PERIOD_MS     1UL         /* 1 ms 更新周期 */
#define TIM7_ARR_VALUE          ((TIM7_TICK_CLOCK_HZ / 1000UL * TIM7_TICK_PERIOD_MS) - 1UL)

/* Private variables --------------------------------------------------------*/
/* 全局句柄：HAL 时基定时器。外部如需查看可用 extern TIM_HandleTypeDef htim7; */
TIM_HandleTypeDef htim7;

/* Private function prototypes ----------------------------------------------*/

/* Private functions --------------------------------------------------------*/

/**
  * @brief  TIM6 软件 PWM 回调的弱占位实现。
  * @note   实际实现由 App/led_driver_test.c 的 LEDDriver_PWMIsr() 覆盖。
  */
__weak void LEDDriver_PWMIsr(void)
{
  /* 未链接 LED 驱动测试模块时为空操作。 */
}

/**
  * @brief  将 TIM7 配置为 HAL 1 ms 时基。
  * @note   由 HAL_Init() 和 HAL_RCC_ClockConfig() 自动调用。
  *         必须按“当前实际时钟”重新计算 PSC，不能写死 240 MHz 下的值。
  * @param  TickPriority TIM7 中断优先级（来自 TICK_INT_PRIORITY，本工程为 1）
  * @retval HAL status
  */
HAL_StatusTypeDef HAL_InitTick(uint32_t TickPriority)
{
  RCC_ClkInitTypeDef clkconfig;
  uint32_t uwTimclock;
  uint32_t uwAPB1Prescaler;
  uint32_t uwPrescalerValue;
  uint32_t pFLatency;

  /* 优先级必须能放进芯片实际实现的优先级位（H7 为 4 位，0~15）。 */
  if (TickPriority >= (1UL << __NVIC_PRIO_BITS))
  {
    return HAL_ERROR;
  }

  /* 使能 TIM7 时钟（重复调用安全）。 */
  __HAL_RCC_TIM7_CLK_ENABLE();

  /* 配置并打开 TIM7 中断。
   * 注意：优先级分组已在 HAL_Init() 开头设为 NVIC_PRIORITYGROUP_4。 */
  HAL_NVIC_SetPriority(TIM7_IRQn, TickPriority, 0U);
  HAL_NVIC_EnableIRQ(TIM7_IRQn);
  uwTickPrio = TickPriority;

  /* 取当前 APB1 分频与 PCLK1，计算 TIM7 计数时钟：
   * APB1 分频 = 1 时 TIMxCLK = PCLK1；否则 TIMxCLK = 2 * PCLK1。 */
  HAL_RCC_GetClockConfig(&clkconfig, &pFLatency);
  uwAPB1Prescaler = clkconfig.APB1CLKDivider;
  if (uwAPB1Prescaler == RCC_HCLK_DIV1)
  {
    uwTimclock = HAL_RCC_GetPCLK1Freq();
  }
  else
  {
    uwTimclock = 2UL * HAL_RCC_GetPCLK1Freq();
  }

  /* 保护：时钟过低或分频超出 16 位 PSC 范围时返回错误。 */
  if (uwTimclock < TIM7_TICK_CLOCK_HZ)
  {
    return HAL_ERROR;
  }
  uwPrescalerValue = (uint32_t)((uwTimclock / TIM7_TICK_CLOCK_HZ) - 1UL);
  if (uwPrescalerValue > 0xFFFFUL)
  {
    return HAL_ERROR;
  }

  /* 先停表并清标志，避免重配（SystemClock_Config 会二次调用）时产生多余中断。 */
  htim7.Instance = TIM7;
  __HAL_TIM_DISABLE(&htim7);
  __HAL_TIM_CLEAR_FLAG(&htim7, TIM_FLAG_UPDATE);

  /* TIM7 初始化：PSC -> 1 MHz；ARR = 999 -> 1 kHz 更新事件。 */
  htim7.Init.Prescaler         = uwPrescalerValue;
  htim7.Init.CounterMode       = TIM_COUNTERMODE_UP;
  htim7.Init.Period            = TIM7_ARR_VALUE;
  htim7.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  htim7.Init.RepetitionCounter = 0U;
  htim7.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_DISABLE;
  if (HAL_TIM_Base_Init(&htim7) != HAL_OK)
  {
    return HAL_ERROR;
  }

  /* HAL_TIM_Base_Init() 内部会通过 EGR.UG 重装 PSC/ARR，可能置起 UIF；
   * 再清一次标志和 NVIC 挂起位，然后从 0 开始计数并开更新中断。 */
  __HAL_TIM_CLEAR_FLAG(&htim7, TIM_FLAG_UPDATE);
  __HAL_TIM_SET_COUNTER(&htim7, 0U);
  HAL_NVIC_ClearPendingIRQ(TIM7_IRQn);

  return HAL_TIM_Base_Start_IT(&htim7);
}

/**
  * @brief  暂停 HAL tick（关闭 TIM7 更新中断；不关 SysTick，不影响 FreeRTOS）。
  * @retval None
  */
void HAL_SuspendTick(void)
{
  __HAL_TIM_DISABLE_IT(&htim7, TIM_IT_UPDATE);
}

/**
  * @brief  恢复 HAL tick（重新使能 TIM7 更新中断）。
  * @retval None
  */
void HAL_ResumeTick(void)
{
  __HAL_TIM_ENABLE_IT(&htim7, TIM_IT_UPDATE);
}

/**
  * @brief  TIM7 全局中断：HAL 时基 1 ms tick。
  * @note   启动文件 startup_stm32h723xx.s 中 TIM7_IRQHandler 为 [WEAK]，
  *         这里提供强定义。HAL_TIM_IRQHandler() 会清 UIF 并调用
  *         HAL_TIM_PeriodElapsedCallback(&htim7)。
  * @retval None
  */
void TIM7_IRQHandler(void)
{
  HAL_TIM_IRQHandler(&htim7);
}

/**
  * @brief  全工程唯一的定时器更新回调：TIM7 -> HAL 1 ms tick；TIM6 -> LED PWM。
  * @note   TIM6 的中断入口在 Core/Src/stm32h7xx_it.c 的 TIM6_DAC_IRQHandler()
  *         （HAL_TIM_IRQHandler(&htim6)）；TIM7 的中断入口在本文件。
  *         不要在其他文件再定义 HAL_TIM_PeriodElapsedCallback()。
  * @param  htim 触发更新中断的定时器句柄
  * @retval None
  */
void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM7)
  {
    /* HAL 1 ms tick（FreeRTOS 的 RTOS tick 仍由 SysTick 产生）。 */
    HAL_IncTick();
  }
  else if (htim->Instance == TIM6)
  {
    /* PE13 大功率 LED 软件 PWM，25 kHz 更新中断。 */
    LEDDriver_PWMIsr();
  }
  else
  {
    /* 其他定时器（TIM1/TIM2/TIM12/TIM15）不应进入本回调：
     * TIM1/TIM2 的 WS2812 完成走 DMA/TIM 回调；TIM12 仅 PWM；TIM15 在
     * ctrl_tick.c 里直接处理。这里不做任何事。 */
  }
}
