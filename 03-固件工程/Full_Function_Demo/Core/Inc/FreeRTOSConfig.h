/*
 * FreeRTOS Kernel V10.3.1 configuration for Full_Function_Demo
 * MCU  : STM32H723VGT6 (DM-MC02), Cortex-M7 @ 480 MHz, FPv5-D16 FPU
 * Tool : Keil MDK 5 / ARMCC 5.06 (ARM-ADS, uAC6 = 0)
 * Port : Middlewares/Third_Party/FreeRTOS/Source/portable/RVDS/ARM_CM4F
 *
 * 时基分工（重要）：
 *   - SysTick 由 FreeRTOS 占用，只产生 RTOS tick（configTICK_RATE_HZ = 1000）。
 *   - HAL 的 1 ms tick 改由 TIM7 产生，见 Core/Src/hal_timebase_tim.c；
 *     TIM6 留给 PE13 大功率 LED 的 25 kHz 软件 PWM。
 *   - 500 Hz（2 ms）控制周期由 TIM15 更新中断给二值信号量，见 ctrl_tick.c。
 *
 * 注意：
 *   - 本文件被 FreeRTOS 内核源码（tasks.c/queue.c/port.c 等）包含，这些文件
 *     不包含 stm32h7xx_hal.h，所以 __NVIC_PRIO_BITS 在它们里面通常未定义，
 *     此时 configPRIO_BITS 回退为 4（STM32H7 实际就是 4 位优先级）。
 *   - 中断优先级数值越小优先级越高。调用 FromISR API 的中断，其 NVIC 优先级
 *     数值必须 >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY（本工程为 5）：
 *       UART5 / DMA1 Stream1 = 5，TIM6_DAC = 6，TIM15 = 6，USART1 = 6。
 *     TIM7（HAL_IncTick，不调用 FreeRTOS API）为 TICK_INT_PRIORITY = 1
 *     （见 stm32h7xx_hal_conf.h）：高于 BASEPRI 屏蔽线，因此 FreeRTOS 临界区
 *     内 HAL_GetTick() 仍会递增；代价是 TIM7 不受 FromISR 优先级约束，若以后
 *     在 TIM7 回调里加入 FreeRTOS FromISR API，必须把 TICK_INT_PRIORITY 改回
 *     >= configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY（>= 5）。
 *     SysTick/PendSV 由内核设为 configKERNEL_INTERRUPT_PRIORITY = 15。
 */

#ifndef FREERTOS_CONFIG_H
#define FREERTOS_CONFIG_H

/* Ensure definitions are only used by the compiler, and not by the assembler. */
#if defined(__ICCARM__) || defined(__CC_ARM) || defined(__GNUC__)
  #include <stdint.h>
  extern uint32_t SystemCoreClock;
#endif

/*-----------------------------------------------------------
 * 硬件 / FPU
 *----------------------------------------------------------*/
/* ARM_CM4F (RVDS) port 使用惰性 FPU 上下文保存；实际是否启用由 Keil 目标
 * 的 FPU 选项（Double Precision）决定，port.c 会检查 __TARGET_FPU_VFP。 */
#define configENABLE_FPU                         1
#define configENABLE_MPU                         0

/*-----------------------------------------------------------
 * 调度器
 *----------------------------------------------------------*/
#define configUSE_PREEMPTION                     1
#define configUSE_TIME_SLICING                   1
#define configIDLE_SHOULD_YIELD                  1
#define configUSE_TICKLESS_IDLE                  0   /* 不使用 tickless，SysTick 常开 */
#define configCPU_CLOCK_HZ                       ( SystemCoreClock )
#define configTICK_RATE_HZ                       ( ( TickType_t ) 1000 )
#define configMAX_PRIORITIES                     ( 7 )
#define configMINIMAL_STACK_SIZE                 ( ( uint16_t ) 128 )
#define configMAX_TASK_NAME_LEN                  ( 16 )
#define configUSE_16_BIT_TICKS                   0
#define configUSE_PORT_OPTIMISED_TASK_SELECTION  1

/*-----------------------------------------------------------
 * 内存
 *----------------------------------------------------------*/
#define configSUPPORT_STATIC_ALLOCATION          0
#define configSUPPORT_DYNAMIC_ALLOCATION         1
/* heap_4.c 管理；本工程 full.sct 把 RW/ZI 放在 AXI SRAM，FreeRTOS 堆也在其中。 */
#define configTOTAL_HEAP_SIZE                    ( ( size_t ) 32768 )

/*-----------------------------------------------------------
 * 任务 / 同步原语
 *----------------------------------------------------------*/
#define configUSE_IDLE_HOOK                      0
#define configUSE_TICK_HOOK                      0
#define configUSE_TASK_NOTIFICATIONS             1
#define configUSE_MUTEXES                        1
#define configUSE_RECURSIVE_MUTEXES              0
#define configUSE_COUNTING_SEMAPHORES            0   /* 控制节拍只用二值信号量 */
#define configUSE_QUEUE_SETS                     0
#define configQUEUE_REGISTRY_SIZE                8
#define configMESSAGE_BUFFER_LENGTH_TYPE         size_t

/* 不使用协程 */
#define configUSE_CO_ROUTINES                    0
#define configMAX_CO_ROUTINE_PRIORITIES          ( 2 )

/* 不使用软件定时器（timers.c 在 configUSE_TIMERS=0 时不参与编译） */
#define configUSE_TIMERS                         0

/* 可选 API 开关 */
#define INCLUDE_vTaskPrioritySet                 1
#define INCLUDE_uxTaskPriorityGet                1
#define INCLUDE_vTaskDelete                      1
#define INCLUDE_vTaskCleanUpResources            0
#define INCLUDE_vTaskSuspend                     1
#define INCLUDE_vTaskDelayUntil                  1
#define INCLUDE_vTaskDelay                       1
#define INCLUDE_xTaskGetSchedulerState           1
#define INCLUDE_xTaskGetCurrentTaskHandle        1
#define INCLUDE_uxTaskGetStackHighWaterMark      1
#define INCLUDE_eTaskGetState                    1
#define INCLUDE_xTaskGetIdleTaskHandle           0
#define INCLUDE_xTaskAbortDelay                  0
#define INCLUDE_xQueueGetMutexHolder             0
#define INCLUDE_xTimerPendFunctionCall           0   /* 依赖 configUSE_TIMERS=1，保持 0 */

/*-----------------------------------------------------------
 * Cortex-M7 中断优先级
 *----------------------------------------------------------*/
#ifdef __NVIC_PRIO_BITS
  #define configPRIO_BITS                        __NVIC_PRIO_BITS
#else
  #define configPRIO_BITS                        4
#endif

/* 最低优先级（数值最大） */
#define configLIBRARY_LOWEST_INTERRUPT_PRIORITY   15

/* 可调用 FromISR API 的最高中断优先级（数值最小的边界） */
#define configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY 5

/* 内核 port 使用的优先级（PendSV / SysTick，均为最低优先级） */
#define configKERNEL_INTERRUPT_PRIORITY \
  ( configLIBRARY_LOWEST_INTERRUPT_PRIORITY << ( 8 - configPRIO_BITS ) )
/* 必须非 0；调用 FromISR API 的 ISR 优先级数值不得小于此边界 */
#define configMAX_SYSCALL_INTERRUPT_PRIORITY \
  ( configLIBRARY_MAX_SYSCALL_INTERRUPT_PRIORITY << ( 8 - configPRIO_BITS ) )

/* 断言：触发后关中断并停住，便于调试器定位。 */
#define configASSERT( x ) \
  if( ( x ) == 0 ) { taskDISABLE_INTERRUPTS(); for( ;; ); }

/*-----------------------------------------------------------
 * FreeRTOS port 中断向量映射
 *   vPortSVCHandler / xPortPendSVHandler 在 port.c 中是 __asm 函数，
 *   通过下面的宏重命名为启动文件的向量名；
 *   xPortSysTickHandler 是 C 函数，重命名为 SysTick_Handler。
 * 因此 stm32h7xx_it.c 中不要再定义 SVC_Handler / PendSV_Handler /
 * SysTick_Handler，否则会与 port.c 重复定义。
 *----------------------------------------------------------*/
#define vPortSVCHandler                          SVC_Handler
#define xPortPendSVHandler                       PendSV_Handler
#define xPortSysTickHandler                      SysTick_Handler

#endif /* FREERTOS_CONFIG_H */
