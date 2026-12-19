/**
  ******************************************************************************
  * @file    led_driver_test.h
  * @brief   大功率 LED 驱动模块测试（PWM 控制，PE13，250Hz）
  ******************************************************************************
  * 功能（可选，LED_DRIVER_TEST_ENABLE=1 时）：
  *   上电后亮度 100% -> 0% -> 100%，重复 4 次，然后一直熄灭。
  * 正常使用（=0）时本文件只提供 PE13 软件 PWM 和 LEDDriver_SetDuty()，
  * 亮度由 App/led_rc.c 的 SBUS VRA 控制。
  *
  * 硬件：
  *   - 模块 PWM 控制脚 -> 舵机排针第 1 行 PE13（TIM1_CH3 复用脚，本测试用 GPIO）
  *   - 模块电源 -> 模块自己的电源（本 Demo 不控制 24V 输出）
  *   - GND 必须与开发板共地
  *
  * 实现：
  *   PE13 普通 GPIO + TIM6 25kHz 中断做软件 PWM：
  *     250Hz x 100 步 = 25kHz tick，占空比 0~100% 可调。
  *   TIM6 独立于 TIM1/TIM2（WS2812），不会影响灯带。
  *
  * 注意：
  *   - PE13 不是 5V 容忍脚，不能反向灌入 5V/24V；
  *     高阻的 5V TTL 输入一般能识别 3.3V 高电平，但如果模块输入带 5V 上拉，
  *     必须加电平转换（74HCT125 等）或光耦隔离。
  *   - PE13 在参考轮腿工程里还复用为 PS2 的 CLK，接 PS2 接收机时不要用本测试。
  ******************************************************************************
  */
#ifndef __LED_DRIVER_TEST_H__
#define __LED_DRIVER_TEST_H__

#include "main.h"

/**
  * @brief  初始化 PE13 为 GPIO 输出，并启动 TIM6 软件 PWM 时基
  * @note   需先调用 MX_TIM6_Init()
  */
void LEDDriver_Init(void);

/** @brief 启动上电测试：亮->暗->亮，重复 LED_DRIVER_TEST_CYCLES 次，最后熄灭 */
void LEDDriver_TestStart(void);

/** @brief 立即停止测试并熄灭 */
void LEDDriver_TestStop(void);

/**
  * @brief  直接设置亮度（0~100）
  * @note   0=全灭，100=全亮；极性与 LED_DRIVER_ACTIVE_HIGH 有关
  */
void LEDDriver_SetDuty(uint8_t brightness);

/** @brief 测试是否还在运行 (1=运行中) */
uint8_t LEDDriver_IsRunning(void);

/**
  * @brief  周期调用（主循环里），推进渐变状态机
  * @note   非阻塞，渐变靠 HAL_GetTick 计时
  */
void LEDDriver_Update(void);

/**
  * @brief  TIM6 25kHz 更新中断里的软件 PWM 步进（由 HAL 时基模块调用）
  * @note   不要在其它地方再定义 HAL_TIM_PeriodElapsedCallback 的 TIM6 分支，
  *         否则会与 Core/Src/hal_timebase_tim.c 冲突。
  */
void LEDDriver_PWMIsr(void);

#endif /* __LED_DRIVER_TEST_H__ */
