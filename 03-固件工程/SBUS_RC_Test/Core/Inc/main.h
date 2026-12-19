/* USER CODE BEGIN Header */
/**
  ******************************************************************************
  * @file           : main.h
  * @brief          : Header for main.c file.
  *                   This file contains the common defines of the application.
  ******************************************************************************
  * @attention
  *
  * Copyright (c) 2024 STMicroelectronics.
  * All rights reserved.
  *
  * This software is licensed under terms that can be found in the LICENSE file
  * in the root directory of this software component.
  * If no LICENSE file comes with this software, it is provided AS-IS.
  *
  ******************************************************************************
  */
/* USER CODE END Header */

/* Define to prevent recursive inclusion -------------------------------------*/
#ifndef __MAIN_H
#define __MAIN_H

#ifdef __cplusplus
extern "C" {
#endif

/* Includes ------------------------------------------------------------------*/
#include "stm32h7xx_hal.h"

/* Private includes ----------------------------------------------------------*/
/* USER CODE BEGIN Includes */

/* USER CODE END Includes */

/* Exported types ------------------------------------------------------------*/
/* USER CODE BEGIN ET */

/* USER CODE END ET */

/* Exported constants --------------------------------------------------------*/
/* USER CODE BEGIN EC */

/* USER CODE END EC */

/* Exported macro ------------------------------------------------------------*/
/* USER CODE BEGIN EM */

/* USER CODE END EM */

/* Exported functions prototypes ---------------------------------------------*/
void Error_Handler(void);

/* USER CODE BEGIN EFP */

/* USER CODE END EFP */

/* Private defines -----------------------------------------------------------*/
/* USER CODE BEGIN Private defines */

/* --- 板载电源控制脚（DM-MC02，原理图 CtrBoard-H7_V1.0） -------------------
 * PC15 : 对外 5V DCDC 使能（U10），高 = 打开。
 *        SBUS 口的 5V 就来自这一路，所以必须拉高，否则接收机上不了电。
 * PC13 : 24V 可控输出 OUT1，高 = 输出 24V。
 * PC14 : 24V 可控输出 OUT2，高 = 输出 24V。
 *        本测试程序【故意保持低电平】：遥控器测试不需要给电机供电，
 *        24V 不打开电机就不会带电，最安全。
 */
#define PWR_5V_EN_PIN       GPIO_PIN_15
#define PWR_5V_EN_PORT      GPIOC
#define PWR_OUT1_PIN        GPIO_PIN_13
#define PWR_OUT2_PIN        GPIO_PIN_14

/* SBUS 信号引脚：PD02 = UART5_RX，用于诊断时读空闲电平（AF 模式下 IDR 仍可读） */
#define SBUS_RX_PIN         GPIO_PIN_2
#define SBUS_RX_PORT        GPIOD

/* USER CODE END Private defines */

#ifdef __cplusplus
}
#endif

#endif /* __MAIN_H */
