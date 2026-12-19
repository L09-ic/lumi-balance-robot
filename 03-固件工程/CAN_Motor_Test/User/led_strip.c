/**
  ******************************************************************************
  * @file    ws2812.c
  * @brief   WS2812 灯带驱动 (TIM1_CH1 PWM + DMA)
  ******************************************************************************
  * 时序计算 (TIM1 时钟 240MHz)：
  *   1 个 bit = 800kHz -> ARR = 240MHz/800kHz - 1 = 299 (300 个计数)
  *   T0H = 0.4us = 96 个计数
  *   T1H = 0.8us = 192 个计数
  *   帧与帧之间拉低 > 300us 作为复位（本 Demo 刷新周期 200ms，远大于要求）
  *
  * 实现要点：
  *   1) HAL_TIM_PWM_ConfigChannel 会自动置 OCxPE (CCR 预装载)：
  *      DMA 在比较匹配时写入的值要到下一个更新事件才生效，
  *      这样每一位的高电平宽度都由"上一周期写入的值"决定，不会串位。
  *   2) DMA 缓冲区 = 24bit x 灯珠数 + 1 个占位值(0)。
  *      由于 CCR 预装载，最后一个数据位在 DMA 传完的那一刻才输出完，
  *      占位值用来吸收这一拍延迟；DMA 完成回调里把 CCR 设为 0，
  *      PWM 占空比 0%，PE09 保持真正的低电平，直到下一帧。
  *   3) 这样缓冲区里没有 CCR=0 的"复位段"，DMA 每个 bit 都有比较事件，
  *      不存在 CCR=0 导致 DMA 停住的风险；复位低电平由软件帧间隔保证。
  ******************************************************************************
  */
#include "led_strip.h"
#include "led_strip_config.h"
#include <string.h>

/* ----------------------------- 时序常量 ----------------------------- */
#define LED_Strip_BIT_RATE_HZ      800000UL
#define LED_Strip_TIM_ARR          ((LED_STRIP_TIM_CLK_HZ / LED_Strip_BIT_RATE_HZ) - 1U)
#define LED_Strip_T0H_TICKS        ((LED_STRIP_TIM_CLK_HZ / 10000000UL) * 4U)   /* 0.4us */
#define LED_Strip_T1H_TICKS        ((LED_STRIP_TIM_CLK_HZ / 10000000UL) * 8U)   /* 0.8us */
#define LED_Strip_ZERO_TICKS       0U                                        /* 0% 占空比 */
#define LED_Strip_START_TICKS      1U                                        /* 启动时给一个可比较的值 */

#define LED_Strip_BITS_PER_LED     24U
/** 数据位 + 1 个占位位（吸收 CCR 预装载的一拍延迟） */
#define LED_Strip_BUF_LEN          ((uint32_t)LED_STRIP_NUM * LED_Strip_BITS_PER_LED + 1U)

/** 帧间最小低电平时间：HAL_GetTick 是 1ms，要求 2 个 tick（实际 >= 1ms，远大于 300us） */
#define LED_Strip_MIN_GAP_MS       2U

/** 一帧理论时间（us）：每位 1.25us */
#define LED_Strip_FRAME_US         ((uint32_t)LED_Strip_BUF_LEN * 5U / 4U)
/** 发送超时：帧时间 + 5ms 余量（32 颗约 1ms，超时 5ms） */
#define LED_Strip_TIMEOUT_MS       ((LED_Strip_FRAME_US / 1000U) + 5U)

#if (LED_STRIP_NUM == 0U)
#error "LED_STRIP_NUM must be > 0"
#endif

#if (LED_STRIP_BRIGHTNESS_PERCENT > 100U)
#error "LED_STRIP_BRIGHTNESS_PERCENT must be 0..100"
#endif

#if (LED_STRIP_NUM > 255U)
#error "LED_STRIP_NUM too large for this demo (max 255)"
#endif

#if (LED_Strip_TIM_ARR > 65535U)
#error "TIM1 ARR out of 16-bit range, check LED_STRIP_TIM_CLK_HZ"
#endif

/* ----------------------------- 内部变量 ----------------------------- */
/** 帧缓存：每颗灯珠 R/G/B 原始值 */
static uint8_t s_fb[LED_STRIP_NUM][3];

/** DMA 搬运的比较值缓存（每个 bit 一个 uint32_t） */
static uint32_t s_dma_buf[LED_Strip_BUF_LEN];

/** 发送忙标志（DMA 中断里清 0） */
static volatile uint8_t s_busy = 0U;

/** 本帧开始发送的时刻，用于超时保护 */
static uint32_t s_start_tick = 0U;

/** 上一帧发送完成的时刻，用于保证帧间复位低电平 */
static uint32_t s_last_done_tick = 0U;
static uint8_t  s_done_valid = 0U;

/** 全局亮度 0~100 */
static uint8_t s_brightness = LED_STRIP_BRIGHTNESS_PERCENT;

/* ----------------------------- 内部函数 ----------------------------- */
static uint8_t LED_Strip_Scale(uint8_t value)
{
  return (uint8_t)(((uint32_t)value * s_brightness + 50U) / 100U);
}

/** 把帧缓存编码成 CCR 值序列：GRB 顺序，高位在前 */
static void LED_Strip_BuildBuffer(void)
{
  uint32_t *p = s_dma_buf;
  uint16_t led;
  uint8_t  byte, bit;

  for (led = 0U; led < LED_STRIP_NUM; led++)
  {
    uint8_t grb[3];
    grb[0] = LED_Strip_Scale(s_fb[led][1]);   /* G */
    grb[1] = LED_Strip_Scale(s_fb[led][0]);   /* R */
    grb[2] = LED_Strip_Scale(s_fb[led][2]);   /* B */

    for (byte = 0U; byte < 3U; byte++)
    {
      for (bit = 0U; bit < 8U; bit++)
      {
        *p++ = ((grb[byte] & (uint8_t)(0x80U >> bit)) != 0U)
                   ? LED_Strip_T1H_TICKS
                   : LED_Strip_T0H_TICKS;
      }
    }
  }

  /* 占位位：吸收最后一位因 CCR 预装载产生的一拍延迟 */
  *p++ = LED_Strip_ZERO_TICKS;
}

/* ----------------------------- 对外接口 ----------------------------- */

void LED_Strip_Init(void)
{
  uint32_t i;

  memset(s_fb, 0, sizeof(s_fb));
  for (i = 0U; i < LED_Strip_BUF_LEN; i++)
  {
    s_dma_buf[i] = LED_Strip_ZERO_TICKS;
  }

  s_busy = 0U;
  s_done_valid = 0U;
  s_start_tick = HAL_GetTick();

  /* CCR=0：数据线保持低电平 */
  __HAL_TIM_SET_COUNTER(&htim1, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, LED_Strip_ZERO_TICKS);

  /* 上电先发一帧全黑，把灯带里可能存在的随机数据刷掉 */
  LED_Strip_Show();
  LED_Strip_WaitDone(20U);
}

void LED_Strip_SetPixel(uint16_t index, uint8_t r, uint8_t g, uint8_t b)
{
  if (index >= LED_STRIP_NUM)
  {
    return;
  }
  s_fb[index][0] = r;
  s_fb[index][1] = g;
  s_fb[index][2] = b;
}

void LED_Strip_SetAll(uint8_t r, uint8_t g, uint8_t b)
{
  uint16_t i;
  for (i = 0U; i < LED_STRIP_NUM; i++)
  {
    s_fb[i][0] = r;
    s_fb[i][1] = g;
    s_fb[i][2] = b;
  }
}

void LED_Strip_Clear(void)
{
  LED_Strip_SetAll(0U, 0U, 0U);
}

void LED_Strip_SetBrightness(uint8_t percent)
{
  s_brightness = (percent > 100U) ? 100U : percent;
}

void LED_Strip_Show(void)
{
  /* 超时保护：32 颗灯一帧约 1ms，按帧长 + 5ms 判断，防止灯珠很多时误判 */
  if (s_busy != 0U)
  {
    if ((HAL_GetTick() - s_start_tick) > LED_Strip_TIMEOUT_MS)
    {
      s_busy = 0U;
    }
    else
    {
      return;
    }
  }

  /* 保证帧间复位低电平 >= 300us（用 1ms 的 tick 判断） */
  if (s_done_valid != 0U)
  {
    if ((HAL_GetTick() - s_last_done_tick) < LED_Strip_MIN_GAP_MS)
    {
      return;
    }
  }

  LED_Strip_BuildBuffer();

  /* 计数器清零，清掉可能残留的比较/更新标志，保证第一位的起点干净。
     预装值先设为 1：即使上一帧结束时 CCR=0，也会在下一个更新事件后
     产生比较匹配，DMA 一定能拿到第一个请求。 */
  __HAL_TIM_SET_COUNTER(&htim1, 0U);
  __HAL_TIM_SET_COMPARE(&htim1, TIM_CHANNEL_1, LED_Strip_START_TICKS);
  __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_CC1);
  __HAL_TIM_CLEAR_FLAG(&htim1, TIM_FLAG_UPDATE);

  s_busy = 1U;
  s_start_tick = HAL_GetTick();

  /* Cortex-M7 有写缓冲，确保帧缓存写入已经落到 SRAM，再启动 DMA。 */
  __DSB();

  if (HAL_TIM_PWM_Start_DMA(&htim1, TIM_CHANNEL_1, s_dma_buf, (uint16_t)LED_Strip_BUF_LEN) != HAL_OK)
  {
    s_busy = 0U;
  }
}

uint8_t LED_Strip_IsBusy(void)
{
  return s_busy;
}

void LED_Strip_WaitDone(uint32_t timeout_ms)
{
  uint32_t start = HAL_GetTick();

  while (s_busy != 0U)
  {
    if ((HAL_GetTick() - start) >= timeout_ms)
    {
      break;
    }
  }
}

void LED_Strip_ShowCopies(uint8_t copies)
{
  uint8_t i;

  if (copies == 0U)
  {
    return;
  }

  for (i = 0U; i < copies; i++)
  {
    LED_Strip_Show();
    LED_Strip_WaitDone(20U);

    if ((uint8_t)(i + 1U) < copies)
    {
      HAL_Delay(3U);   /* 满足帧间复位低电平，再发下一帧 */
    }
  }
}

uint16_t LED_Strip_GetLedCount(void)
{
  return (uint16_t)LED_STRIP_NUM;
}

/* ----------------------- HAL 回调（覆盖弱函数） ----------------------- */

/**
  * @brief  PWM+DMA 一帧发送完成
  * @note   HAL 在 DMA 完成中断里调用。因为 CCR 预装载，此时最后一个数据位
  *         刚好输出完毕（高电平结束），数据线已经是低电平。
  *         把 CCR 预装为 0 并保持定时器运行，PWM 占空比 0%，PE09 一直为低，
  *         直到下一帧（刷新周期 200ms，天然满足 WS2812 的复位要求）。
  */
void HAL_TIM_PWM_PulseFinishedCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM1)
  {
    __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_1, LED_Strip_ZERO_TICKS);
    s_last_done_tick = HAL_GetTick();
    s_done_valid = 1U;
    s_busy = 0U;
  }
}

/**
  * @brief  DMA 传输出错（一般不会发生，这里只做恢复，避免灯带卡死）
  */
void HAL_TIM_ErrorCallback(TIM_HandleTypeDef *htim)
{
  if (htim->Instance == TIM1)
  {
    __HAL_TIM_SET_COMPARE(htim, TIM_CHANNEL_1, LED_Strip_ZERO_TICKS);
    s_busy = 0U;
  }
}
