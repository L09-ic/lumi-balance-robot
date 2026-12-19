/**
  ******************************************************************************
  * @file    buzzer.h
  * @brief   板载无源蜂鸣器（MLT-5020, PB15 / TIM12_CH2）
  ******************************************************************************
  * 硬件：
  *   VCC_3V3 -> BUZZER1(MLT-5020) -> Q2(NPN, CJ2310) -> GND
  *   PB15/TIM12_CH2 -> R20 -> Q2 基极（R22 下拉）
  *   D5 续流二极管跨接在蜂鸣器两端
  *
  * MLT-5020 是 3V 无源电磁蜂鸣器，谐振频率约 4kHz。
  * 必须用方波驱动（PWM 频率 = 音调），不能一直给直流高电平。
  ******************************************************************************
  */
#ifndef __BUZZER_H__
#define __BUZZER_H__

#include "main.h"

/** @brief 初始化 TIM12_CH2 PWM 并关闭蜂鸣器（需先调用 MX_TIM12_Init） */
void Buzzer_Init(void);

/**
  * @brief  输出指定频率的方波（占空比 50%）
  * @param  freq_hz 0 = 关闭；建议 2000~4200Hz（4kHz 附近最响）
  */
void Buzzer_Tone(uint16_t freq_hz);

/** @brief 关闭蜂鸣器（输出低，Q2 截止） */
void Buzzer_Off(void);

/**
  * @brief  上电启动音效（阻塞，约 0.7s）
  * @note   穿越机电调上电自检的"三声上行短哔"（三声音调不同）：
  *         2000Hz -> 3000Hz -> 4000Hz，每声 120ms、间隔 80ms
  */
void Buzzer_PlayStartup(void);

#endif /* __BUZZER_H__ */
