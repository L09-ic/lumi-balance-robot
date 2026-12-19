/**
  ******************************************************************************
  * @file    ws2812.c
  * @brief   WS2812 灯带驱动（多实例，TIM PWM + DMA）
  ******************************************************************************
  * 时序 (TIM 时钟 240MHz)：
  *   1 bit = 800kHz -> ARR = 240MHz/800kHz - 1 = 299 (300 个计数)
  *   T0H = 0.4us = 96，T1H = 0.8us = 192
  *
  * 关键点：
  *   1) HAL_TIM_PWM_ConfigChannel 自动置 OCxPE（CCR 预装载），DMA 在比较匹配
  *      时写入的值到下一个更新事件才生效；因此缓冲区尾部多放 1 个占位值，
  *      让最后一个数据位恰好输出完后再结束 DMA。
  *   2) DMA 完成回调里把 CCR 清 0（0% 占空比），数据线保持真正的低电平，
  *      帧间隔 200ms 远大于 WS2812 的复位要求（>= 280us）。
  *   3) 同一定时器可以同时驱动多个通道（TIM2_CH1 / TIM2_CH3），
  *      驱动内部不复位计数器，避免打断另一条灯带。
  ******************************************************************************
  */
#include "ws2812.h"
#include "demo_config.h"
#include <string.h>

/* ----------------------------- 时序常量 ----------------------------- */
#define WS2812_BIT_RATE_HZ      800000UL
#define WS2812_TIM_ARR          ((WS2812_TIM_CLK_HZ / WS2812_BIT_RATE_HZ) - 1U)
#define WS2812_T0H_TICKS        ((WS2812_TIM_CLK_HZ / 10000000UL) * 4U)   /* 0.4us */
#define WS2812_T1H_TICKS        ((WS2812_TIM_CLK_HZ / 10000000UL) * 8U)   /* 0.8us */
#define WS2812_ZERO_TICKS       0U                                        /* 0% 占空比 */
#define WS2812_START_TICKS      1U                                        /* 启动时给一个可比较的值 */

/** 帧间最小低电平：HAL_GetTick 是 1ms，要求 2 个 tick（实际 >= 1ms，远大于 300us） */
#define WS2812_MIN_GAP_MS       2U

/** 最多支持几条灯带同时运行 */
#define WS2812_MAX_STRIPS       4U

#if (WS2812_TIM_ARR > 65535U)
#error "TIM ARR out of 16-bit range, check WS2812_TIM_CLK_HZ"
#endif

/* ----------------------------- 内部变量 ----------------------------- */
static WS2812_Strip_t *s_strips[WS2812_MAX_STRIPS];
static uint8_t s_strip_count = 0U;

/* ----------------------------- 内部函数 ----------------------------- */

/** PWM 通道 -> 需要清除的比较标志 */
static uint32_t WS2812_CCFlag(uint32_t channel)
{
  switch (channel)
  {
    case TIM_CHANNEL_1: return TIM_FLAG_CC1;
    case TIM_CHANNEL_2: return TIM_FLAG_CC2;
    case TIM_CHANNEL_3: return TIM_FLAG_CC3;
    default:            return TIM_FLAG_CC4;
  }
}

/** HAL 回调里的"活动通道" -> TIM_CHANNEL_x */
static uint32_t WS2812_ActiveToChannel(uint32_t active)
{
  switch (active)
  {
    case HAL_TIM_ACTIVE_CHANNEL_1: return TIM_CHANNEL_1;
    case HAL_TIM_ACTIVE_CHANNEL_2: return TIM_CHANNEL_2;
    case HAL_TIM_ACTIVE_CHANNEL_3: return TIM_CHANNEL_3;
    case HAL_TIM_ACTIVE_CHANNEL_4: return TIM_CHANNEL_4;
    default:                       return 0xFFFFFFFFU;
  }
}

/** 根据定时器 + 活动通道找到对应灯带实例 */
static WS2812_Strip_t *WS2812_Find(TIM_HandleTypeDef *htim, uint32_t active_channel)
{
  uint32_t channel = WS2812_ActiveToChannel(active_channel);
  uint8_t i;

  if (channel == 0xFFFFFFFFU)
  {
    return NULL;
  }

  for (i = 0U; i < s_strip_count; i++)
  {
    if ((s_strips[i] != NULL) &&
        (s_strips[i]->htim != NULL) &&
        (s_strips[i]->htim->Instance == htim->Instance) &&
        (s_strips[i]->channel == channel))
    {
      return s_strips[i];
    }
  }

  return NULL;
}

static uint8_t WS2812_Scale(WS2812_Strip_t *strip, uint8_t value)
{
  return (uint8_t)(((uint32_t)value * strip->brightness + 50U) / 100U);
}

/** 把帧缓存编码成 CCR 值序列：GRB 顺序，高位在前，尾部 1 个占位值 */
static void WS2812_BuildBuffer(WS2812_Strip_t *strip)
{
  uint32_t *p = strip->dma_buf;
  uint16_t led;
  uint8_t  byte, bit;

  for (led = 0U; led < strip->led_num; led++)
  {
    uint8_t grb[3];
    grb[0] = WS2812_Scale(strip, strip->fb[(uint32_t)led * 3U + 1U]);   /* G */
    grb[1] = WS2812_Scale(strip, strip->fb[(uint32_t)led * 3U + 0U]);   /* R */
    grb[2] = WS2812_Scale(strip, strip->fb[(uint32_t)led * 3U + 2U]);   /* B */

    for (byte = 0U; byte < 3U; byte++)
    {
      for (bit = 0U; bit < 8U; bit++)
      {
        *p++ = ((grb[byte] & (uint8_t)(0x80U >> bit)) != 0U)
                   ? WS2812_T1H_TICKS
                   : WS2812_T0H_TICKS;
      }
    }
  }

  /* 占位位：吸收最后一位因 CCR 预装载产生的一拍延迟 */
  *p++ = WS2812_ZERO_TICKS;
}

/* ----------------------------- 对外接口 ----------------------------- */

void WS2812_StripInit(WS2812_Strip_t *strip, TIM_HandleTypeDef *htim, uint32_t channel,
                      DMA_HandleTypeDef *hdma, uint16_t led_num,
                      uint8_t *fb, uint32_t *dma_buf, uint8_t brightness)
{
  if ((strip == NULL) || (htim == NULL) || (hdma == NULL) ||
      (fb == NULL) || (dma_buf == NULL) || (led_num == 0U))
  {
    return;
  }

  strip->htim = htim;
  strip->hdma = hdma;
  strip->channel = channel;
  strip->led_num = led_num;
  strip->brightness = (brightness > 100U) ? 100U : brightness;
  strip->fb = fb;
  strip->dma_buf = dma_buf;
  strip->busy = 0U;
  strip->start_tick = HAL_GetTick();
  strip->last_done_tick = 0U;
  strip->done_valid = 0U;
  strip->error_count = 0U;

  memset(fb, 0, (uint32_t)led_num * 3U);
  memset(dma_buf, 0, (uint32_t)WS2812_DMA_WORDS(led_num) * sizeof(uint32_t));

  /* 先让 CCR=0，数据线保持低电平 */
  __HAL_TIM_SET_COMPARE(htim, channel, WS2812_ZERO_TICKS);

  if (s_strip_count < WS2812_MAX_STRIPS)
  {
    s_strips[s_strip_count] = strip;
    s_strip_count++;
  }
}

void WS2812_SetPixel(WS2812_Strip_t *strip, uint16_t index, uint8_t r, uint8_t g, uint8_t b)
{
  if ((strip == NULL) || (strip->fb == NULL) || (index >= strip->led_num))
  {
    return;
  }

  strip->fb[(uint32_t)index * 3U + 0U] = r;
  strip->fb[(uint32_t)index * 3U + 1U] = g;
  strip->fb[(uint32_t)index * 3U + 2U] = b;
}

void WS2812_SetAll(WS2812_Strip_t *strip, uint8_t r, uint8_t g, uint8_t b)
{
  uint16_t i;

  if ((strip == NULL) || (strip->fb == NULL))
  {
    return;
  }

  for (i = 0U; i < strip->led_num; i++)
  {
    strip->fb[(uint32_t)i * 3U + 0U] = r;
    strip->fb[(uint32_t)i * 3U + 1U] = g;
    strip->fb[(uint32_t)i * 3U + 2U] = b;
  }
}

void WS2812_Clear(WS2812_Strip_t *strip)
{
  WS2812_SetAll(strip, 0U, 0U, 0U);
}

void WS2812_SetBrightness(WS2812_Strip_t *strip, uint8_t percent)
{
  if (strip != NULL)
  {
    strip->brightness = (percent > 100U) ? 100U : percent;
  }
}

void WS2812_Show(WS2812_Strip_t *strip)
{
  uint32_t timeout_ms;

  if ((strip == NULL) || (strip->htim == NULL) ||
      (strip->fb == NULL) || (strip->dma_buf == NULL))
  {
    return;
  }

  /* 超时：帧时间 + 5ms 余量（33 颗约 1ms，超时 5ms） */
  timeout_ms = ((WS2812_DMA_WORDS(strip->led_num) * 5U / 4U) / 1000U) + 5U;

  if (strip->busy != 0U)
  {
    if ((HAL_GetTick() - strip->start_tick) > timeout_ms)
    {
      strip->error_count++;
      strip->busy = 0U;
    }
    else
    {
      return;
    }
  }

  /* 帧间复位低电平 >= 300us（用 1ms tick 判断，取 2 个 tick 更保险） */
  if ((strip->done_valid != 0U) &&
      ((HAL_GetTick() - strip->last_done_tick) < WS2812_MIN_GAP_MS))
  {
    return;
  }

  WS2812_BuildBuffer(strip);

  /* Cortex-M7 有写缓冲：CPU 刚写进 SRAM 的帧数据不一定已经真正落到内存，
     此时立刻启动 DMA 可能读到旧数据，表现为某一帧颜色错乱、灯带"突然闪亮一下"。
     DSB 保证之前的写操作全部完成，再启动 DMA。 */
  __DSB();

  /* 预装值先设为 1：即使上一帧结束时 CCR=0，也会在下一个更新事件后
     产生比较匹配，DMA 一定能拿到第一个请求。
     注意：这里不复位定时器计数器，避免打断同一定时器的另一个通道。 */
  __HAL_TIM_SET_COMPARE(strip->htim, strip->channel, WS2812_START_TICKS);
  __HAL_TIM_CLEAR_FLAG(strip->htim, WS2812_CCFlag(strip->channel));

  strip->busy = 1U;
  strip->start_tick = HAL_GetTick();

  if (HAL_TIM_PWM_Start_DMA(strip->htim, strip->channel, strip->dma_buf,
                            (uint16_t)WS2812_DMA_WORDS(strip->led_num)) != HAL_OK)
  {
    strip->error_count++;
    strip->busy = 0U;
  }
}

void WS2812_ShowCopies(WS2812_Strip_t *strip, uint8_t copies)
{
  uint8_t i;

  if (strip == NULL)
  {
    return;
  }

  for (i = 0U; i < copies; i++)
  {
    WS2812_Show(strip);
    WS2812_WaitDone(strip, 20U);

    if ((uint8_t)(i + 1U) < copies)
    {
      HAL_Delay(3U);   /* 满足帧间复位低电平，再发下一帧 */
    }
  }
}

uint8_t WS2812_IsBusy(WS2812_Strip_t *strip)
{
  return (strip == NULL) ? 0U : strip->busy;
}

void WS2812_WaitDone(WS2812_Strip_t *strip, uint32_t timeout_ms)
{
  uint32_t start;

  if (strip == NULL)
  {
    return;
  }

  start = HAL_GetTick();

  while (strip->busy != 0U)
  {
    if ((HAL_GetTick() - start) >= timeout_ms)
    {
      break;
    }
  }
}

uint16_t WS2812_GetLedCount(WS2812_Strip_t *strip)
{
  return (strip == NULL) ? 0U : strip->led_num;
}

uint32_t WS2812_GetErrorCount(WS2812_Strip_t *strip)
{
  return (strip == NULL) ? 0U : strip->error_count;
}

/* ----------------------- HAL 回调（覆盖弱函数） ----------------------- */

/**
  * @brief  PWM+DMA 一帧发送完成（所有通道共用）
  * @note   通过 htim->Channel 判断是哪一个通道，再找到对应的灯带实例。
  */
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
  WS2812_Strip_t *strip = WS2812_Find(htim, (uint32_t)htim->Channel);

  if (strip != NULL)
  {
    __HAL_TIM_SET_COMPARE(strip->htim, strip->channel, WS2812_ZERO_TICKS);
    strip->last_done_tick = HAL_GetTick();
    strip->done_valid = 1U;
    strip->busy = 0U;
  }
}

/**
  * @brief  DMA 传输出错（一般不会发生，这里只做恢复，避免灯带卡死）
  */
void HAL_TIM_ErrorCallback(TIM_HandleTypeDef *htim)
{
  WS2812_Strip_t *strip = WS2812_Find(htim, (uint32_t)htim->Channel);

  if (strip != NULL)
  {
    __HAL_TIM_SET_COMPARE(strip->htim, strip->channel, WS2812_ZERO_TICKS);
    strip->last_done_tick = HAL_GetTick();
    strip->done_valid = 1U;
    strip->error_count++;
    strip->busy = 0U;
  }
}
