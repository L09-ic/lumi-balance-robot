/**
  ******************************************************************************
  * @file    battery_led.c
  * @brief   电池电量 -> 电量指示灯带（PE09，33 颗）
  ******************************************************************************
  * 显示规则（默认方向翻转：从最后一颗灯珠开始，向第 1 颗方向点亮）：
  *   电量 >= 60%  绿色
  *   30% ~ 59%    黄色
  *   15% ~ 29%    橙色
  *   < 15%        红色
  *   <= 10%       红色 + 闪烁（提醒尽快更换/充电）
  *   未接电池     全灭
  ******************************************************************************
  */
#include "battery_led.h"
#include "battery.h"
#include "ws2812_strips.h"
#include "demo_config.h"

/** 把"逻辑位置"映射到实际灯珠序号：BATTERY_LED_REVERSE=1 时方向翻转 */
static uint16_t BatteryLED_Index(uint16_t pos)
{
#if (BATTERY_LED_REVERSE != 0)
  return (uint16_t)(WS2812_GetLedCount(&g_strip_battery) - 1U - pos);
#else
  return pos;
#endif
}

/** 上电自检动画 */
static void BatteryLED_StartupAnimation(void)
{
  uint16_t i;

  /* 先发一帧全黑，清掉灯带里可能存在的随机数据 */
  WS2812_Clear(&g_strip_battery);
  WS2812_Show(&g_strip_battery);
  WS2812_WaitDone(&g_strip_battery, 20U);

#if (DEMO_STARTUP_ANIMATION != 0)
  /* 从电量条起点（默认最后一颗）逐个点亮绿色，确认灯带方向和数量 */
  for (i = 0U; i < WS2812_GetLedCount(&g_strip_battery); i++)
  {
    WS2812_Clear(&g_strip_battery);
    WS2812_SetPixel(&g_strip_battery, BatteryLED_Index(i), 0U, 255U, 0U);
    WS2812_Show(&g_strip_battery);
    WS2812_WaitDone(&g_strip_battery, 20U);
    HAL_Delay(DEMO_STARTUP_STEP_MS);
  }

  /* 全亮一下再灭，做上电提示 */
  WS2812_SetAll(&g_strip_battery, 0U, 255U, 0U);
  WS2812_Show(&g_strip_battery);
  WS2812_WaitDone(&g_strip_battery, 20U);
  HAL_Delay(150U);

  WS2812_Clear(&g_strip_battery);
  WS2812_Show(&g_strip_battery);
  WS2812_WaitDone(&g_strip_battery, 20U);
#endif
}

/** 上一次真正发送出去的显示状态，用于"内容不变就不发帧" */
static uint8_t s_last_valid = 0xFFU;
static uint8_t s_last_lit = 0xFFU;
static uint8_t s_last_r = 0U;
static uint8_t s_last_g = 0U;
static uint8_t s_last_b = 0U;
static uint8_t s_last_visible = 0xFFU;

/** 电量条档位和颜色等级的滞回状态。
 *  电压纹波会让 SoC 在 60/30/15% 或每颗灯珠的边界附近来回抖 1~2%，
 *  如果没有滞回，灯带就会在"绿/黄"或"N 颗/N+1 颗"之间反复切换，
 *  看起来就是突然变亮/变色一下。这里加约 ±2% 的滞回。 */
static uint8_t s_bar_lit = 0U;
static uint8_t s_color_level = 0xFFU;

/** 颜色等级：0=绿，1=黄，2=橙，3=红 */
static void BatteryLED_ColorLevel(uint8_t level, uint8_t *r, uint8_t *g, uint8_t *b)
{
  switch (level)
  {
    case 0U:
      *r = 0U;    *g = 255U;  *b = 0U;   /* 绿 */
      break;
    case 1U:
      *r = 255U;  *g = 180U;  *b = 0U;   /* 黄 */
      break;
    case 2U:
      *r = 255U;  *g = 80U;   *b = 0U;   /* 橙 */
      break;
    default:
      *r = 255U;  *g = 0U;    *b = 0U;   /* 红 */
      break;
  }
}

void BatteryLED_Init(void)
{
  BatteryLED_StartupAnimation();
}

void BatteryLED_Update(void)
{
  Battery_Info_t info;
  uint8_t r = 0U, g = 0U, b = 0U;
  uint8_t lit = 0U;
  uint8_t visible = 1U;

  Battery_GetInfo(&info);

  if (info.valid == 0U)
  {
    /* 没有电池或采样异常：全灭。已经全灭过就不再发帧 */
    if (s_last_valid == 0U)
    {
      return;
    }

    WS2812_Clear(&g_strip_battery);
    WS2812_ShowCopies(&g_strip_battery, LED_FRAME_COPIES);

    s_last_valid = 0U;
    s_last_lit = 0U;
    s_last_r = 0U;
    s_last_g = 0U;
    s_last_b = 0U;
    s_last_visible = 1U;
    s_bar_lit = 0U;
    s_color_level = 0xFFU;
    return;
  }

  /* ---------- 颜色等级 + 滞回 ---------- */
  {
    uint8_t level;

    if (info.soc >= 60U)
    {
      level = 0U;
    }
    else if (info.soc >= 30U)
    {
      level = 1U;
    }
    else if (info.soc >= 15U)
    {
      level = 2U;
    }
    else
    {
      level = 3U;
    }

    if (s_color_level == 0xFFU)
    {
      s_color_level = level;
    }
    else if (level != s_color_level)
    {
      uint8_t hold = 0U;

      if ((s_color_level == 0U) && (level == 1U) && (info.soc >= 58U))      /* 60% 附近 ±2% */
      {
        hold = 1U;
      }
      else if ((s_color_level == 1U) && (level == 0U) && (info.soc <= 62U))
      {
        hold = 1U;
      }
      else if ((s_color_level == 1U) && (level == 2U) && (info.soc >= 28U)) /* 30% 附近 ±2% */
      {
        hold = 1U;
      }
      else if ((s_color_level == 2U) && (level == 1U) && (info.soc <= 32U))
      {
        hold = 1U;
      }
      else if ((s_color_level == 2U) && (level == 3U) && (info.soc >= 13U)) /* 15% 附近 ±2% */
      {
        hold = 1U;
      }
      else if ((s_color_level == 3U) && (level == 2U) && (info.soc <= 17U))
      {
        hold = 1U;
      }

      if (hold == 0U)
      {
        s_color_level = level;
      }
    }

    BatteryLED_ColorLevel(s_color_level, &r, &g, &b);
  }

  /* ---------- 点亮颗数 + 滞回 ---------- */
  lit = (uint8_t)(((uint32_t)info.soc * WS2812_GetLedCount(&g_strip_battery) + 99U) / 100U);
  if (lit == 0U)
  {
    lit = 1U;
  }

  if (s_bar_lit == 0U)
  {
    s_bar_lit = lit;
  }
  else if (lit > s_bar_lit)
  {
    /* 加灯：SoC 要超过当前档位上边界约 1% 才加，避免边界抖动 */
    uint32_t bound = ((uint32_t)s_bar_lit * 100U) / WS2812_GetLedCount(&g_strip_battery);
    if ((uint32_t)info.soc > (bound + 1U))
    {
      s_bar_lit++;
    }
  }
  else if (lit < s_bar_lit)
  {
    /* 减灯：SoC 要低于下一档上边界约 1% 才减 */
    uint32_t bound = ((uint32_t)(s_bar_lit - 1U) * 100U) / WS2812_GetLedCount(&g_strip_battery);
    if (((uint32_t)info.soc + 1U) < bound)
    {
      s_bar_lit--;
    }
  }

  lit = s_bar_lit;

  /* 低电量闪烁 */
  if (info.soc <= BATTERY_LOW_ALARM_PERCENT)
  {
    visible = ((HAL_GetTick() / LED_BLINK_PERIOD_MS) & 1U) ? 0U : 1U;
  }

  /* 显示内容没变就不发帧：大幅减少发送次数，也就大幅减少偶发误码的机会 */
  if ((s_last_valid == 1U) &&
      (s_last_lit == lit) &&
      (s_last_r == r) &&
      (s_last_g == g) &&
      (s_last_b == b) &&
      (s_last_visible == visible))
  {
    return;
  }

  WS2812_Clear(&g_strip_battery);
  if (visible != 0U)
  {
    uint8_t i;
    for (i = 0U; (i < lit) && (i < WS2812_GetLedCount(&g_strip_battery)); i++)
    {
      WS2812_SetPixel(&g_strip_battery, BatteryLED_Index((uint16_t)i), r, g, b);
    }
  }

  /* 内容变化时连发 3 帧：某一帧被误读也能在 3ms 内被下一帧纠正 */
  WS2812_ShowCopies(&g_strip_battery, LED_FRAME_COPIES);

  s_last_valid = 1U;
  s_last_lit = lit;
  s_last_r = r;
  s_last_g = g;
  s_last_b = b;
  s_last_visible = visible;
}
