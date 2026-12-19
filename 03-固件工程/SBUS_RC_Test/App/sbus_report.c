/**
  ******************************************************************************
  * @file    sbus_report.c
  * @brief   SBUS 通道数据的串口回传（USART1，115200 8N1）
  ******************************************************************************
  * 输出内容分四种，周期都可以在 sbus_config.h 里改：
  *
  *   1) 实时值（默认 100ms 一行）
  *      [  12.34s]  71.4fps   992   992  1811 ...  fl=0x00
  *
  *   2) 通道表（默认 1s 一次，带条形图，看摇杆位置最直观）
  *      CH01   992  1500us   +0%  |----------+----------|
  *
  *   3) 统计（默认 2s 一次）：帧数 / 坏帧 / 帧间隔 / UART 错误
  *
  *   4) 通道极值（默认 10s 一次）：上电以来每个通道的 min~max，
  *      用来确认遥控器行程有没有打满、中位对不对
  *
  * 没有信号时每 2s 打印一次排查提示。
  *
  * 注意：Keil AC5 默认按本机代码页(GBK)解析源文件，中文字符串会报
  *       #870-D 并输出乱码，所以串口输出全部用 ASCII 英文，中文只出现在注释里。
  ******************************************************************************
  */
#include "sbus_report.h"
#include "sbus.h"
#include "sbus_config.h"
#include "usart.h"
#include "main.h"
#include <stdio.h>

/* 条形图宽度（取奇数，正中间是 0% 位置） */
#define BAR_WIDTH           41U

/* 实时值行里"时间 + 帧率"占的字符数，表头用它对齐 */
#define LIVE_PREFIX_WIDTH   22U

/* ---- 内部函数原型 ------------------------------------------------------- */
static int32_t  ch_percent(uint16_t raw);
static uint32_t ch_us(uint16_t raw);
static void     make_bar(uint16_t raw, char *out);
static void     fmt_time(char *buf, uint32_t ms);
static void     print_table_header(void);
static void     print_table(const sbus_frame_t *f);
static void     print_stats_line(const sbus_stats_t *st);
static void     print_range_line(void);
static void     print_no_signal(void);
static void     print_machine_line(const sbus_frame_t *f);
static uint8_t  dma_addr_ok(uint32_t addr);

/* ========================================================================= */
/*                                 工具函数                                   */
/* ========================================================================= */

/** 11bit 原始值 -> 百分比（-100 ~ +100），992 为中位 0% */
static int32_t ch_percent(uint16_t raw)
{
  if (raw >= SBUS_RAW_MID)
  {
    return (int32_t)(((uint32_t)(raw - SBUS_RAW_MID) * 100U) / (SBUS_RAW_MAX - SBUS_RAW_MID));
  }
  return -(int32_t)(((uint32_t)(SBUS_RAW_MID - raw) * 100U) / (SBUS_RAW_MID - SBUS_RAW_MIN));
}

/** 11bit 原始值 -> 等效 PWM 脉宽（1000 ~ 2000us），方便和舵机/飞控习惯对照 */
static uint32_t ch_us(uint16_t raw)
{
  uint32_t v = raw;

  if (v < SBUS_RAW_MIN) { v = SBUS_RAW_MIN; }
  if (v > SBUS_RAW_MAX) { v = SBUS_RAW_MAX; }

  return 1000U + ((v - SBUS_RAW_MIN) * 1000U) / (SBUS_RAW_MAX - SBUS_RAW_MIN);
}

/** 画一根 BAR_WIDTH 字符的条形图：中点标 '+'，从中心到当前值填 '=' */
static void make_bar(uint16_t raw, char *out)
{
  const uint32_t center = BAR_WIDTH / 2U;
  uint32_t pos;
  uint32_t i;

  if (raw < SBUS_RAW_MIN) { raw = SBUS_RAW_MIN; }
  if (raw > SBUS_RAW_MAX) { raw = SBUS_RAW_MAX; }

  pos = ((uint32_t)(raw - SBUS_RAW_MIN) * (BAR_WIDTH - 1U)) / (SBUS_RAW_MAX - SBUS_RAW_MIN);

  for (i = 0U; i < BAR_WIDTH; i++)
  {
    out[i] = '-';
  }
  out[center] = '+';

  if (pos < center)
  {
    for (i = pos; i < center; i++)
    {
      out[i] = '=';
    }
  }
  else if (pos > center)
  {
    for (i = center + 1U; i <= pos; i++)
    {
      out[i] = '=';
    }
  }
  out[BAR_WIDTH] = '\0';
}

/** 把 ms 格式化成 "[  12.34s]"（buf 至少 16 字节） */
static void fmt_time(char *buf, uint32_t ms)
{
  (void)sprintf(buf, "[%6lu.%02lus]",
                (unsigned long)(ms / 1000U),
                (unsigned long)((ms % 1000U) / 10U));
}

/** DMA 缓冲区是否落在 DMA1 能访问的 SRAM 区（AXI SRAM / SRAM1~4） */
static uint8_t dma_addr_ok(uint32_t addr)
{
  if ((addr >= 0x24000000UL) && (addr < 0x24050000UL)) { return 1U; }  /* AXI SRAM 320K */
  if ((addr >= 0x30000000UL) && (addr < 0x30048000UL)) { return 1U; }  /* SRAM1~4 288K */
  return 0U;
}

/* ========================================================================= */
/*                                 打印                                       */
/* ========================================================================= */

static void print_table_header(void)
{
  uint8_t i;
  char    pad[LIVE_PREFIX_WIDTH + 1U];

  for (i = 0U; i < LIVE_PREFIX_WIDTH; i++)
  {
    pad[i] = ' ';
  }
  pad[LIVE_PREFIX_WIDTH] = '\0';

  printf("%s", pad);
  for (i = 0U; i < SBUS_PRINT_CHANNELS; i++)
  {
    printf(" CH%02u", (unsigned)(i + 1U));
  }
  printf("\r\n");
}

static void print_table(const sbus_frame_t *f)
{
#if (SBUS_PRINT_TABLE_ENABLE != 0)
  char     tbuf[16];
  char     bar[BAR_WIDTH + 1U];
  uint8_t  i;
  int32_t  pct;

  fmt_time(tbuf, HAL_GetTick());
  printf("\r\n%s channel table: raw = 11bit, us = PWM equivalent, %% = from mid 992\r\n", tbuf);

  for (i = 0U; i < SBUS_PRINT_CHANNELS; i++)
  {
    pct = ch_percent(f->ch[i]);
    make_bar(f->ch[i], bar);
    printf("  CH%02u %4u  %4luus  %s%3ld%%  |%s|\r\n",
           (unsigned)(i + 1U),
           (unsigned)f->ch[i],
           (unsigned long)ch_us(f->ch[i]),
           (pct < 0) ? "-" : "+",
           (long)((pct < 0) ? -pct : pct),
           bar);
  }

  printf("  CH17=%u CH18=%u  frame_lost=%u  failsafe=%u  end_byte=0x%02X\r\n",
         (unsigned)(f->flags & 0x01U),
         (unsigned)((f->flags >> 1) & 0x01U),
         (unsigned)((f->flags >> 2) & 0x01U),
         (unsigned)((f->flags >> 3) & 0x01U),
         (unsigned)f->end_byte);
#else
  (void)f;
#endif
}

static void print_stats_line(const sbus_stats_t *st)
{
  printf("[STAT] rx_bytes=%lu  frames=%lu  bad_frames=%lu  resync_bytes=%lu\r\n",
         (unsigned long)st->rx_bytes,
         (unsigned long)st->frames,
         (unsigned long)st->bad_frames,
         (unsigned long)st->resync_bytes);

  printf("[STAT] uart_err=%lu (PE=%lu FE=%lu NE=%lu ORE=%lu)  frame_lost=%lu  failsafe=%lu\r\n",
         (unsigned long)st->uart_errors,
         (unsigned long)st->err_pe,
         (unsigned long)st->err_fe,
         (unsigned long)st->err_ne,
         (unsigned long)st->err_ore,
         (unsigned long)st->lost_flag,
         (unsigned long)st->failsafe_flag);

  if (st->interval_avg_us > 0U)
  {
    uint32_t fps10 = 10000000UL / st->interval_avg_us;

    printf("[STAT] interval last=%luus min=%luus max=%luus avg=%luus (%lu.%lufps)\r\n",
           (unsigned long)st->interval_us,
           (unsigned long)st->interval_min_us,
           (unsigned long)st->interval_max_us,
           (unsigned long)st->interval_avg_us,
           (unsigned long)(fps10 / 10U),
           (unsigned long)(fps10 % 10U));
  }
}

static void print_range_line(void)
{
#if (SBUS_PRINT_RANGE_ENABLE != 0)
  uint16_t ch_min[SBUS_CH_TOTAL];
  uint16_t ch_max[SBUS_CH_TOTAL];
  uint8_t  i;
  uint8_t  printed = 0U;

  SBUS_GetRange(ch_min, ch_max);

  printf("[RANGE] channel min~max since power-on (raw, mid 992):\r\n  ");
  for (i = 0U; i < SBUS_PRINT_CHANNELS; i++)
  {
    if (ch_min[i] > SBUS_RAW_MAX)
    {
      continue;   /* 这个通道还没收到过数据 */
    }
    printf("CH%02u %4u~%4u  ", (unsigned)(i + 1U),
           (unsigned)ch_min[i], (unsigned)ch_max[i]);
    printed++;
    if ((printed % 4U) == 0U)
    {
      printf("\r\n  ");
    }
  }
  printf("\r\n");
#endif
}

/**
  * @brief  机器可读行（给上位机/可视化程序用）
  * @note   格式：$SBUS,<tick_ms>,<CH1>,...,<CHn>,<flags_hex>
  *         例：$SBUS,12345,992,992,172,992,1811,992,992,992,992,992,00
  */
static void print_machine_line(const sbus_frame_t *f)
{
#if (SBUS_PRINT_MACHINE != 0)
  uint8_t i;

  printf("$SBUS,%lu", (unsigned long)HAL_GetTick());
  for (i = 0U; i < SBUS_PRINT_CHANNELS; i++)
  {
    printf(",%u", (unsigned)f->ch[i]);
  }
  printf(",%02X\r\n", (unsigned)f->flags);
#else
  (void)f;
#endif
}

static void print_no_signal(void)
{
  sbus_stats_t st;
  uint32_t     since;
  uint8_t      rx_level;

  SBUS_GetStats(&st);
  since    = SBUS_MsSinceFrame();
  rx_level = (HAL_GPIO_ReadPin(SBUS_RX_PORT, SBUS_RX_PIN) == GPIO_PIN_SET) ? 1U : 0U;

  printf("\r\n");
  if (since == 0xFFFFFFFFU)
  {
    printf("[NO-SIG] no valid frame since power-on | rx_bytes=%lu | uart_err=%lu | PD02 idle=%u\r\n",
           (unsigned long)st.rx_bytes, (unsigned long)st.uart_errors, (unsigned)rx_level);
  }
  else
  {
    printf("[NO-SIG] %lu ms without valid frame | rx_bytes=%lu | uart_err=%lu | PD02 idle=%u\r\n",
           (unsigned long)since, (unsigned long)st.rx_bytes,
           (unsigned long)st.uart_errors, (unsigned)rx_level);
  }

  if (st.uart_errors > 50U)
  {
    printf("         too many uart errors: check baudrate/level.\r\n");
    printf("         PD02 idle=0 means the SBUS signal is NOT inverted.\r\n");
  }
  else if (st.rx_bytes == 0U)
  {
    printf("         no byte received at all, check in order:\r\n");
    printf("         1) receiver 5V: PC15 must be 1. External 5V needs battery/24V on VCC_IN,\r\n");
    printf("            USB alone does not power the servo header.\r\n");
    printf("         2) signal wire on the SBUS port (PD02), not on the 4 PWM pins.\r\n");
    printf("         3) receiver bound to the transmitter and its LED is normal.\r\n");
  }
}

/* ========================================================================= */
/*                               对外接口                                     */
/* ========================================================================= */

void Report_Banner(void)
{
  uint32_t rx_addr = (uint32_t)SBUS_GetRxBuffer();
  uint8_t  lvl5v   = (HAL_GPIO_ReadPin(PWR_5V_EN_PORT, PWR_5V_EN_PIN) == GPIO_PIN_SET) ? 1U : 0U;
  uint8_t  out1    = (HAL_GPIO_ReadPin(GPIOC, PWR_OUT1_PIN) == GPIO_PIN_SET) ? 1U : 0U;
  uint8_t  out2    = (HAL_GPIO_ReadPin(GPIOC, PWR_OUT2_PIN) == GPIO_PIN_SET) ? 1U : 0U;

  printf("\r\n");
  printf("==============================================================\r\n");
  printf(" DM-MC02 (STM32H723) SBUS RC channel test\r\n");
  printf(" signal : SBUS port -> PD02 -> UART5_RX\r\n");
  printf(" uart   : %lu bps, 8 data bits, even parity, 2 stop bits, %u bytes/frame\r\n",
         (unsigned long)SBUS_UART_BAUDRATE, (unsigned)SBUS_FRAME_LEN);
  printf(" log    : USART1 PA9(TX) / PA10(RX) 115200 8N1\r\n");
  printf(" show   : CH1..CH%u, live %lums, table %lums, stats %lums\r\n",
         (unsigned)SBUS_PRINT_CHANNELS,
         (unsigned long)SBUS_PRINT_LINE_MS,
         (unsigned long)SBUS_PRINT_TABLE_MS,
         (unsigned long)SBUS_PRINT_STATS_MS);
  printf(" machine: $SBUS,<ms>,CH1..CH%u,flags every %lums (tools/sbus_monitor.py)\r\n",
         (unsigned)SBUS_PRINT_CHANNELS,
         (unsigned long)SBUS_MACHINE_PERIOD_MS);
  printf("==============================================================\r\n");
  printf(" power  : 5V_EN(PC15)=%u  OUT1(PC13)=%u  OUT2(PC14)=%u  (24V kept OFF)\r\n",
         (unsigned)lvl5v, (unsigned)out1, (unsigned)out2);
  printf(" dma    : rx buffer 0x%08lX %s\r\n", (unsigned long)rx_addr,
         (dma_addr_ok(rx_addr) != 0U) ? "(AXI SRAM, DMA-visible)"
                                      : "(WARNING: not DMA-visible, no data!)");
  printf("==============================================================\r\n");
  printf(" one live line per frame sample, column order:\r\n");
  print_table_header();
}

void Report_Tick(void)
{
  static uint32_t t_line      = 0U;
  static uint32_t t_table     = 0U;
  static uint32_t t_stats     = 0U;
  static uint32_t t_range     = 0U;
  static uint32_t t_no_sig    = 0U;
  static uint32_t t_machine   = 0U;
  static uint8_t  prev_online = 0U;
  static uint8_t  first_done  = 0U;

  uint32_t     now = HAL_GetTick();
  sbus_frame_t f;
  uint8_t      online;

  if (first_done == 0U)
  {
    first_done = 1U;
    t_line = t_table = t_stats = t_range = t_no_sig = t_machine = now;
  }

  online = SBUS_GetLatest(&f);

  /* ---- 在线状态变化：立刻提示一次 ---- */
  if (online != prev_online)
  {
    if (online != 0U)
    {
      printf("\r\n[OK  ] SBUS signal acquired, streaming channels\r\n");
      print_table_header();
      t_line = t_table = t_stats = t_range = t_machine = now;   /* 重新对齐打印节奏 */
    }
    else
    {
      printf("\r\n[LOST] SBUS signal lost (no valid frame for %lums)\r\n",
             (unsigned long)SBUS_SIGNAL_TIMEOUT_MS);
      t_no_sig = now;
    }
    prev_online = online;
  }

  if (online == 0U)
  {
    /* ---- 没有信号：只打印排查提示 ---- */
    if ((now - t_no_sig) >= SBUS_NOSIGNAL_HINT_MS)
    {
      t_no_sig = now;
      print_no_signal();
    }
    return;
  }

  /* ---- 1) 实时值 ---- */
  if ((now - t_line) >= SBUS_PRINT_LINE_MS)
  {
    sbus_stats_t st;
    char         tbuf[16];
    uint32_t     fps10 = 0U;
    uint8_t      i;

    t_line = now;
    SBUS_GetStats(&st);
    if (st.interval_avg_us > 0U)
    {
      fps10 = 10000000UL / st.interval_avg_us;   /* fps * 10 */
    }

    fmt_time(tbuf, now);
    printf("%s ", tbuf);
    if (fps10 > 0U)
    {
      printf("%3lu.%lufps ", (unsigned long)(fps10 / 10U), (unsigned long)(fps10 % 10U));
    }
    else
    {
      printf("  --.-fps ");
    }

    for (i = 0U; i < SBUS_PRINT_CHANNELS; i++)
    {
      printf("%5u", (unsigned)f.ch[i]);
    }
    printf("  fl=0x%02X\r\n", (unsigned)f.flags);
  }

  /* ---- 2) 通道表 ---- */
  if ((now - t_table) >= SBUS_PRINT_TABLE_MS)
  {
    t_table = now;
    print_table(&f);
  }

  /* ---- 3) 统计 ---- */
  if ((now - t_stats) >= SBUS_PRINT_STATS_MS)
  {
    sbus_stats_t st;

    t_stats = now;
    SBUS_GetStats(&st);
    print_stats_line(&st);
  }

  /* ---- 4) 通道极值 ---- */
  if ((now - t_range) >= SBUS_PRINT_RANGE_MS)
  {
    t_range = now;
    print_range_line();
  }

  /* ---- 5) 机器行（给 tools/sbus_monitor.py 可视化程序用） ---- */
  if ((now - t_machine) >= SBUS_MACHINE_PERIOD_MS)
  {
    t_machine = now;
    print_machine_line(&f);
  }
}
