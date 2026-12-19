/**
  ******************************************************************************
  * @file    ctrl_tick.c
  * @brief   TIM15 500 Hz 控制节拍 -> FreeRTOS 二值信号量
  ******************************************************************************
  * 定时器分配（全工程）：
  *   TIM1  : PE09  WS2812 电量灯带（PWM + DMA1_Stream3）
  *   TIM2  : PA00/PA02 两条 WS2812 氛围灯带（PWM + DMA1_Stream4/5）
  *   TIM6  : PE13 大功率 LED 软件 PWM（25 kHz 更新中断，回调见 hal_timebase_tim.c）
  *   TIM7  : HAL 1 ms 时基（见 hal_timebase_tim.c）
  *   TIM12 : PB15 蜂鸣器 PWM
  *   TIM15 : 本文件，500 Hz 控制节拍（仅更新中断，不占用任何引脚）
  *
  * TIM15 时钟与周期：
  *   SystemClock = 480 MHz，HCLK = 240 MHz，APB2 = 120 MHz；
  *   APB2 分频不为 1，定时器时钟 x2 => TIM15CLK = 240 MHz。
  *   计数时钟 = 240 MHz / (PSC + 1) = 240 MHz / 240 = 1 MHz
  *   更新周期 = (ARR + 1) / 1 MHz = 2000 / 1 MHz = 2 ms  => 500 Hz
  *   PSC = 239，ARR = 1999。
  *   若以后改系统时钟，需要同步修改 CTRL_TICK_TIM_CLK_HZ / PSC，下面的
  *   编译期检查会在频率不等于 500 Hz 时直接报错。
  *
  * 中断优先级：
  *   TIM15_IRQn 优先级 6；必须 >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY
  *   （本工程为 5），否则 FreeRTOS 的 vPortValidateInterruptPriority() 断言会失败。
  *   UART5/DMA1 Stream1 = 5、TIM6_DAC = 6、USART1 = 6、TIM7 = 1（HAL tick，
  *   不调用 FreeRTOS API，故可高于 5；见 hal_timebase_tim.c）。
  *
  * 注意：TIM15_IRQHandler 在本文件定义（启动文件为 [WEAK] 向量），
  *       stm32h7xx_it.c 中不要再定义。
  ******************************************************************************
  */

/* Includes ------------------------------------------------------------------*/
#include "ctrl_tick.h"
#include "main.h"
#include "FreeRTOS.h"
#include "task.h"
#include "semphr.h"

/* Private define -----------------------------------------------------------*/
#define CTRL_TICK_TIM            TIM15
#define CTRL_TICK_IRQn           TIM15_IRQn
#define CTRL_TICK_TIM_CLK_HZ     240000000UL  /* APB2 120 MHz x2 */
#define CTRL_TICK_PSC            239U         /* 240 MHz / 240 = 1 MHz */
#define CTRL_TICK_ARR            1999U        /* 1 MHz / 2000 = 500 Hz */
#define CTRL_TICK_FREQ_HZ        500UL
#define CTRL_TICK_IRQ_PRIORITY   6U           /* >= configLIBRARY_MAX_SYSCALL... = 5 */

/* 编译期校验：PSC/ARR 必须正好产生 500 Hz（#if 里不能写类型转换）。 */
#if ((CTRL_TICK_TIM_CLK_HZ / (CTRL_TICK_PSC + 1UL)) / \
     (CTRL_TICK_ARR + 1UL)) != CTRL_TICK_FREQ_HZ
#error "TIM15 PSC/ARR do not produce 500 Hz; check CTRL_TICK_TIM_CLK_HZ"
#endif

/* Private variables --------------------------------------------------------*/
static TIM_HandleTypeDef s_htim15;
static SemaphoreHandle_t s_sem = NULL;

/* Private functions --------------------------------------------------------*/

/**
  * @brief  初始化控制节拍：二值信号量 + TIM15（500 Hz 更新中断）+ NVIC。
  * @note   只使能更新中断，不置 CEN；由 ctrl_tick_start() 启动计数。
  * @retval None
  */
void ctrl_tick_init(void)
{
  /* 二值信号量：ISR 里 Give，控制任务里 Take。
   * configUSE_COUNTING_SEMAPHORES = 0 也支持 xSemaphoreCreateBinary()。 */
  if (s_sem == NULL)
  {
    s_sem = xSemaphoreCreateBinary();
    if (s_sem == NULL)
    {
      Error_Handler();
    }
  }

  /* 使能 TIM15 时钟（APB2）。HAL_TIM_Base_MspInit() 在 tim.c 里只处理 TIM6，
   * 所以 TIM15 的时钟和 NVIC 在本文件配置。 */
  __HAL_RCC_TIM15_CLK_ENABLE();

  /* 先停表、清更新标志，保证重复初始化时状态干净。 */
  s_htim15.Instance = CTRL_TICK_TIM;
  __HAL_TIM_DISABLE(&s_htim15);
  __HAL_TIM_CLEAR_FLAG(&s_htim15, TIM_FLAG_UPDATE);

  /* 1 MHz 计数时钟，2000 个计数 = 2 ms = 500 Hz。 */
  s_htim15.Init.Prescaler         = CTRL_TICK_PSC;
  s_htim15.Init.CounterMode       = TIM_COUNTERMODE_UP;
  s_htim15.Init.Period            = CTRL_TICK_ARR;
  s_htim15.Init.ClockDivision     = TIM_CLOCKDIVISION_DIV1;
  s_htim15.Init.RepetitionCounter = 0U;
  s_htim15.Init.AutoReloadPreload = TIM_AUTORELOAD_PRELOAD_ENABLE;
  if (HAL_TIM_Base_Init(&s_htim15) != HAL_OK)
  {
    Error_Handler();
  }

  /* HAL_TIM_Base_Init() 内部会 EGR.UG 重装 PSC/ARR，可能置起 UIF；
   * 清 UIF 与 NVIC 挂起位，避免一开中断就误触发一次节拍。 */
  __HAL_TIM_CLEAR_FLAG(&s_htim15, TIM_FLAG_UPDATE);
  HAL_NVIC_ClearPendingIRQ(CTRL_TICK_IRQn);

  /* 只开更新中断，不启动计数（不置 CR1.CEN）。 */
  __HAL_TIM_ENABLE_IT(&s_htim15, TIM_IT_UPDATE);

  /* NVIC 优先级 6：>= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY(5)，
   * 这样 ISR 里可以合法调用 xSemaphoreGiveFromISR()。 */
  HAL_NVIC_SetPriority(CTRL_TICK_IRQn, CTRL_TICK_IRQ_PRIORITY, 0U);
  HAL_NVIC_EnableIRQ(CTRL_TICK_IRQn);
}

/**
  * @brief  启动 TIM15 计数，开始产生 500 Hz 节拍。
  * @retval None
  */
void ctrl_tick_start(void)
{
  if (s_sem == NULL)
  {
    /* 未初始化（或初始化失败）：不启动，避免访问未配置的定时器。 */
    return;
  }

  /* 停表，清计数器/UIF/挂起位，再开更新中断并置 CEN。 */
  __HAL_TIM_DISABLE(&s_htim15);
  __HAL_TIM_SET_COUNTER(&s_htim15, 0U);
  __HAL_TIM_CLEAR_FLAG(&s_htim15, TIM_FLAG_UPDATE);
  HAL_NVIC_ClearPendingIRQ(CTRL_TICK_IRQn);
  __HAL_TIM_ENABLE_IT(&s_htim15, TIM_IT_UPDATE);
  __HAL_TIM_ENABLE(&s_htim15);
}

/**
  * @brief  等待下一个控制节拍。
  * @param  timeout_ticks 超时（FreeRTOS tick；本工程 1 tick = 1 ms）
  * @retval 1 收到节拍；0 超时或未初始化
  * @note   只能在任务上下文调用。
  */
int ctrl_tick_wait(uint32_t timeout_ticks)
{
  if (s_sem == NULL)
  {
    return 0;
  }

  if (xSemaphoreTake(s_sem, (TickType_t)timeout_ticks) == pdTRUE)
  {
    return 1;
  }
  return 0;
}

/**
  * @brief  TIM15 全局中断：产生 500 Hz 控制节拍。
  * @note   直接清 UIF，不走 HAL_TIM_IRQHandler()/HAL_TIM_PeriodElapsedCallback()
  *         （该回调专用于 TIM7 HAL tick 和 TIM6 LED PWM）。
  * @retval None
  */
void TIM15_IRQHandler(void)
{
  BaseType_t xHigherPriorityTaskWoken = pdFALSE;

  /* 清更新中断标志（写 0 清 UIF）。 */
  __HAL_TIM_CLEAR_FLAG(&s_htim15, TIM_FLAG_UPDATE);

  /* 给二值信号量：若控制任务正在等待，它会变为就绪并在退出中断后切换。 */
  if (s_sem != NULL)
  {
    (void)xSemaphoreGiveFromISR(s_sem, &xHigherPriorityTaskWoken);
  }

  /* 若唤醒了更高优先级任务，置 PendSV 请求切换（ARMCC5 下展开为 if + portYIELD）。 */
  portYIELD_FROM_ISR(xHigherPriorityTaskWoken);
}
