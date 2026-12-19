/**
  ******************************************************************************
  * @file    ctrl_tick.h
  * @brief   TIM15 500 Hz 控制节拍 -> FreeRTOS 二值信号量
  ******************************************************************************
  * 设计：
  *   - TIM15（APB2 定时器，240 MHz）配置为 1 MHz 计数、2 ms 周期（500 Hz），
  *     只开更新中断，不给任何引脚；
  *   - 更新中断里清 UIF、xSemaphoreGiveFromISR() 给二值信号量、必要时触发
  *     任务切换（portYIELD_FROM_ISR）；
  *   - 控制任务用 ctrl_tick_wait() 阻塞等待，周期 2 ms，对应 R30 的 DT = 0.002 s。
  *   - 与 TIM7（HAL 1 ms tick）、SysTick（FreeRTOS tick）互不占用。
  *
  * 推荐调用顺序（本工程 main.c）：
  *     ctrl_tick_init();        // 建信号量 + 配置 TIM15，但暂不计数
  *     app_tasks_create();      // 创建任务
  *     ctrl_tick_start();       // 启动 TIM15 计数
  *     vTaskStartScheduler();   // 启动调度器；控制任务里 ctrl_tick_wait()
  *
  * 注意：
  *   - ctrl_tick_init() 会创建 FreeRTOS 二值信号量，必须在堆初始化后调用；
  *     若在 vTaskStartScheduler() 之前调用，创建对象会进入临界区（BASEPRI
  *     保持到第一个任务启动）。此后到调度器启动前，优先级 >= 5 的中断
  *     （TIM6/TIM15 等）及依赖它们的代码会被屏蔽；TIM7(HAL tick, 优先级 1)
  *     虽仍工作，但不要在此区间做耗时等待（HAL_Delay 等）。
  *   - ctrl_tick_wait() 只能在任务上下文调用（不能从 ISR 调用）。
  *   - TIM15_IRQHandler() 定义在 ctrl_tick.c，stm32h7xx_it.c 中不要再定义。
  ******************************************************************************
  */
#ifndef CTRL_TICK_H
#define CTRL_TICK_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/**
  * @brief  初始化控制节拍：创建二值信号量、配置 TIM15、使能更新中断和 NVIC。
  * @note   PSC=239、ARR=1999（240 MHz -> 1 MHz -> 500 Hz/2 ms），NVIC 优先级 6
  *         （>= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY=5，可安全调用
  *         FromISR API）。本函数只使能中断，不启动计数器。
  */
void ctrl_tick_init(void);

/**
  * @brief  启动 TIM15 计数（置 CR1.CEN），开始产生 500 Hz 节拍。
  * @note   可重复调用：会先停表、清计数器与挂起标志，再重新启动。
  */
void ctrl_tick_start(void);

/**
  * @brief  等待下一个 500 Hz 控制节拍。
  * @param  timeout_ticks 超时时间，单位是 FreeRTOS tick（本工程 1 tick = 1 ms）；
  *         portMAX_DELAY 表示无限等待，0 表示不阻塞立即返回。
  * @retval 1 收到节拍；0 超时或信号量尚未初始化。
  * @note   只能在任务上下文调用。二进制信号量最多累计 1 次；若任务错过多个
  *         节拍，只保留一次通知（控制任务可用 DWT 间隔检测 LATE）。
  */
int ctrl_tick_wait(uint32_t timeout_ticks);

#ifdef __cplusplus
}
#endif

#endif /* CTRL_TICK_H */
