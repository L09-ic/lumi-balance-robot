/**
  ******************************************************************************
  * @file    battery.h
  * @brief   6S 锂电池电压采样与电量估算
  ******************************************************************************
  * 硬件：DM-MC-Board02 板载"电源电压采集"电路
  *       VCC_IN -- R86(100k) --+-- R87(10k) -- GND
  *                            |
  *                            +-- C53(100nF) -- GND
  *                            |
  *                            +-- PC04 (ADC1_INP4)
  *       分压比 = (100k + 10k) / 10k = 11
  *       电池 25.2V -> ADC 引脚 2.29V (< 3.3V，安全)
  ******************************************************************************
  */
#ifndef __BATTERY_H__
#define __BATTERY_H__

#include "main.h"

/** 电池信息 */
typedef struct
{
  uint32_t voltage_mv;   /**< 电池组总电压 (mV) */
  uint32_t cell_mv;      /**< 单节平均电压 (mV) */
  uint16_t adc_raw;      /**< 滤波后的 ADC 原始值 (0~65535) */
  uint8_t  soc;          /**< 剩余电量 0~100 (%) */
  uint8_t  valid;        /**< 1=电压在合理范围内，0=未接电池/采样异常 */
} Battery_Info_t;

/**
  * @brief  初始化 ADC 并启动 DMA 连续采样
  * @note   需先调用 MX_ADC1_Init() 和 MX_DMA_Init()
  */
void Battery_Init(void);

/**
  * @brief  周期调用（建议 10ms）：更新滤波、电压和电量
  */
void Battery_Update(void);

/** @brief 获取完整电池信息 */
void Battery_GetInfo(Battery_Info_t *info);

/** @brief 电池总电压 (mV)，未初始化时返回 0 */
uint32_t Battery_GetVoltage_mV(void);

/** @brief 单节平均电压 (mV) */
uint32_t Battery_GetCellVoltage_mV(void);

/** @brief 电量百分比 0~100 */
uint8_t Battery_GetSOC(void);

/** @brief 滤波后的 ADC 原始值 */
uint16_t Battery_GetRaw(void);

/** @brief 电压是否在合理范围内 (1=正常, 0=未接电池/采样异常) */
uint8_t Battery_IsValid(void);

#endif /* __BATTERY_H__ */
