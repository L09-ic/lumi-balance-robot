/**
  ******************************************************************************
  * @file    battery.c
  * @brief   6S 锂电池电压采样与电量估算
  ******************************************************************************
  * 采样链路：
  *   电池 VCC_IN -> 100k/10k 分压 -> PC04(ADC1_INP4)
  *   ADC1: 16bit, 连续转换 + DMA 循环搬运 (见 Core/Src/adc.c)
  *
  * 电压换算：
  *   Vadc(mV) = raw * 3300 / 65535
  *   Vbat(mV) = Vadc(mV) * 11
  *
  * 电量估算：
  *   6S 锂电单节 3.30V(空) ~ 4.20V(满)，用开路电压(OCV)-电量分段表插值。
  *   注意：带载时电压会跌落，本 Demo 显示的是"当前电压对应的剩余电量"，
  *   只能作为粗略指示；精确电量需要库仑计或静止静置后测量。
  ******************************************************************************
  */
#include "battery.h"
#include "adc.h"
#include "demo_config.h"
#include <string.h>

#if (BATTERY_CELL_COUNT == 0U)
#error "BATTERY_CELL_COUNT must be > 0"
#endif

#if (BATTERY_DIVIDER_DEN == 0U)
#error "BATTERY_DIVIDER_DEN must be > 0"
#endif

#if (BATTERY_FILTER_DEPTH == 0U) || (BATTERY_FILTER_DEPTH > 255U)
#error "BATTERY_FILTER_DEPTH must be 1..255"
#endif

/* ----------------------------- 内部变量 ----------------------------- */

/** ADC DMA 目标缓冲区：[0]=PC4 电池电压, [1]=PA5 按键(本 Demo 未用) */
static uint16_t s_adc_dma[2];

/** 滑动平均窗口 */
static uint16_t s_hist[BATTERY_FILTER_DEPTH];
static uint32_t s_hist_sum;
static uint8_t  s_hist_idx;
static uint8_t  s_hist_cnt;

/** 最新结果 */
static Battery_Info_t s_info;

/* ----------------------------- 电量曲线 ----------------------------- */

typedef struct
{
  uint16_t cell_mv;
  uint8_t  soc;
} Battery_SocPoint_t;

/** 单节锂电池 OCV-电量 曲线（从高到低排列） */
static const Battery_SocPoint_t s_soc_table[] =
{
  {4200U, 100U},
  {4150U,  95U},
  {4100U,  90U},
  {4050U,  85U},
  {4000U,  80U},
  {3950U,  74U},
  {3900U,  67U},
  {3850U,  60U},
  {3800U,  52U},
  {3750U,  45U},
  {3700U,  37U},
  {3650U,  30U},
  {3600U,  23U},
  {3550U,  17U},
  {3500U,  12U},
  {3450U,   8U},
  {3400U,   5U},
  {3350U,   2U},
  {3300U,   0U},
};

#define SOC_TABLE_SIZE (sizeof(s_soc_table) / sizeof(s_soc_table[0]))

/* ----------------------------- 内部函数 ----------------------------- */

/** 单节电压 -> 电量，分段线性插值 */
static uint8_t Battery_SocFromCellMv(uint32_t cell_mv)
{
  uint32_t i;

  if (cell_mv >= s_soc_table[0].cell_mv)
  {
    return 100U;
  }
  if (cell_mv <= s_soc_table[SOC_TABLE_SIZE - 1U].cell_mv)
  {
    return 0U;
  }

  for (i = 1U; i < SOC_TABLE_SIZE; i++)
  {
    if (cell_mv >= s_soc_table[i].cell_mv)
    {
      uint32_t mv_hi  = s_soc_table[i - 1U].cell_mv;
      uint32_t mv_lo  = s_soc_table[i].cell_mv;
      uint32_t soc_hi = s_soc_table[i - 1U].soc;
      uint32_t soc_lo = s_soc_table[i].soc;
      uint32_t soc;

      soc = soc_lo + ((cell_mv - mv_lo) * (soc_hi - soc_lo)) / (mv_hi - mv_lo);
      return (uint8_t)soc;
    }
  }

  return 0U;
}

/** 原始 ADC 平均值 -> 电池电压(mV) */
static uint32_t Battery_RawToMilliVolt(uint32_t raw_avg)
{
  uint64_t num = (uint64_t)raw_avg * BATTERY_ADC_VREF_MV * BATTERY_DIVIDER_NUM;
  uint64_t den = (uint64_t)BATTERY_ADC_FULL_SCALE * BATTERY_DIVIDER_DEN;
  uint32_t mv;

  if (den == 0U)
  {
    return 0U;
  }

  mv = (uint32_t)(num / den);

  /* 校准（千分比），例如 1010 表示读数放大 1% */
  mv = (uint32_t)(((uint64_t)mv * BATTERY_CAL_GAIN_PERMILLE + 500U) / 1000U);
  return mv;
}

/** 根据电压刷新 s_info（滤波值由调用者给） */
static void Battery_UpdateInfo(uint16_t raw_avg)
{
  uint32_t mv = Battery_RawToMilliVolt(raw_avg);
  uint32_t cell_mv;
  uint8_t  soc;

  s_info.adc_raw = raw_avg;
  s_info.voltage_mv = mv;

  if ((mv < BATTERY_VALID_MIN_MV) || (mv > BATTERY_VALID_MAX_MV))
  {
    s_info.voltage_mv = mv;
    s_info.cell_mv = 0U;
    s_info.soc = 0U;
    s_info.valid = 0U;
    return;
  }

  cell_mv = mv / BATTERY_CELL_COUNT;
  soc = Battery_SocFromCellMv(cell_mv);

  s_info.cell_mv = cell_mv;
  s_info.valid = 1U;

  /* 2% 死区，避免电压纹波导致灯带在临界点反复跳变 */
  if ((soc > (uint8_t)(s_info.soc + 1U)) || ((uint8_t)(soc + 1U) < s_info.soc))
  {
    s_info.soc = soc;
  }
}

/* ----------------------------- 对外接口 ----------------------------- */

void Battery_Init(void)
{
  uint32_t i;
  uint16_t raw0;

  memset(&s_info, 0, sizeof(s_info));
  memset(s_hist, 0, sizeof(s_hist));
  s_hist_sum = 0U;
  s_hist_idx = 0U;
  s_hist_cnt = 0U;

  /* ADC 校准 + 启动连续转换 DMA */
  HAL_ADCEx_Calibration_Start(&hadc1, ADC_CALIB_OFFSET, ADC_SINGLE_ENDED);
  HAL_ADC_Start_DMA(&hadc1, (uint32_t *)s_adc_dma, 2U);

  /* 等第一次转换完成，把滤波器预置为当前值，避免上电瞬间显示 0% */
  HAL_Delay(5U);
  raw0 = *(volatile uint16_t *)&s_adc_dma[0];
  for (i = 0U; i < BATTERY_FILTER_DEPTH; i++)
  {
    s_hist[i] = raw0;
  }
  s_hist_sum = (uint32_t)raw0 * BATTERY_FILTER_DEPTH;
  s_hist_cnt = BATTERY_FILTER_DEPTH;
  s_hist_idx = 0U;

  Battery_UpdateInfo(raw0);
  s_info.soc = Battery_SocFromCellMv(s_info.cell_mv);   /* 首次直接取计算值 */
}

void Battery_Update(void)
{
  uint16_t raw;
  uint16_t avg;
  uint8_t  i;

  /* 强制从内存重新读取，DMA 在后台更新该缓冲区 */
  raw = *(volatile uint16_t *)&s_adc_dma[0];

  /* 环形滑动平均 */
  s_hist_sum -= s_hist[s_hist_idx];
  s_hist[s_hist_idx] = raw;
  s_hist_sum += raw;

  s_hist_idx++;
  if (s_hist_idx >= BATTERY_FILTER_DEPTH)
  {
    s_hist_idx = 0U;
  }
  if (s_hist_cnt < BATTERY_FILTER_DEPTH)
  {
    s_hist_cnt++;
  }

  i = (s_hist_cnt == 0U) ? 1U : s_hist_cnt;
  avg = (uint16_t)(s_hist_sum / i);

  Battery_UpdateInfo(avg);
}

void Battery_GetInfo(Battery_Info_t *info)
{
  if (info != NULL)
  {
    *info = s_info;
  }
}

uint32_t Battery_GetVoltage_mV(void)
{
  return s_info.voltage_mv;
}

uint32_t Battery_GetCellVoltage_mV(void)
{
  return s_info.cell_mv;
}

uint8_t Battery_GetSOC(void)
{
  return s_info.soc;
}

uint16_t Battery_GetRaw(void)
{
  return s_info.adc_raw;
}

uint8_t Battery_IsValid(void)
{
  return s_info.valid;
}
