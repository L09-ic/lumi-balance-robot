/**
  ******************************************************************************
  * @file    sbus.c
  * @brief   SBUS 接收驱动：UART5 空闲中断 + DMA + 流式帧解析 + 统计
  ******************************************************************************
  * 硬件：达妙 DM-MC02 / STM32H723VGT6
  *       SBUS 口信号 -> PD02 -> UART5_RX（AF8）
  *       UART5：100000 bps / 9bit 字长（=8 数据位）+ 偶校验 + 2 停止位
  *       DMA ：DMA1_Stream1，Request = UART5_RX，Normal 模式
  *
  * SBUS 一帧 25 字节：
  *   [0]      = 0x0F                    帧头
  *   [1..22]  = 16 个通道，每通道 11 bit（低位在前，跨字节打包）
  *   [23]     = 标志：bit0 CH17 / bit1 CH18 / bit2 帧丢失 / bit3 失控保护
  *   [24]     = 帧尾，正常 0x00；掉帧/失控保护时可能是 0x04/0x14/0x24/0x34
  *
  * 说明：开发板的 SBUS 口已经做了电平反相，MCU 侧按普通 UART 收即可。
  ******************************************************************************
  */
#include "sbus.h"
#include "usart.h"
#include "tof.h"
#include <string.h>

/* 每微秒多少个内核周期（480 MHz -> 480） */
#define CYCLES_PER_US        (SystemCoreClock / 1000000U)

/* DMA 接收缓冲。
 * STM32H7 的 DTCM(0x2000_0000) 不能被 DMA1/DMA2 访问，所以这个缓冲区必须
 * 落在 AXI SRAM(0x2400_0000) 或 SRAM1~4(0x3000_0000)。
 * 本工程沿用达妙例程的 Keil 内存布局（RW/ZI 默认放在 AXI SRAM），启动时会
 * 打印缓冲区地址并自检，万一以后改了 .sct 也能马上发现。 */
static uint8_t s_rx_buf[SBUS_DMA_BUF_SIZE];

/* ---- 运行状态 ----------------------------------------------------------- */
static sbus_stats_t s_stats;
static sbus_frame_t s_frame;
static uint16_t     s_ch_min[SBUS_CH_TOTAL];
static uint16_t     s_ch_max[SBUS_CH_TOTAL];

static volatile uint32_t s_last_frame_tick;    /* 上一帧的 HAL tick */
static volatile uint32_t s_last_frame_cycle;   /* 上一帧的 DWT 周期数 */
static volatile uint8_t  s_online;             /* 1 = 在线 */

static volatile uint8_t  s_restart_pending;    /* 1 = 需要主循环帮忙重启接收 */
static uint32_t s_err_window_tick;             /* UART 错误计数窗口 */
static uint32_t s_err_window_cnt;
static uint32_t s_last_restart_tick;

/* ---- 流式解析状态 ------------------------------------------------------- */
static uint8_t s_parse_buf[SBUS_FRAME_LEN];
static uint8_t s_parse_len;

/* ---- 内部函数 ----------------------------------------------------------- */
static void sbus_hw_start(void);
static void sbus_feed(const uint8_t *data, uint16_t len);
static uint8_t sbus_frame_valid(const uint8_t *b);
static void sbus_decode(const uint8_t *b, uint16_t ch[SBUS_CH_TOTAL]);
static void sbus_handle_frame(const uint8_t *b);

/* ========================================================================= */
/*                              硬件层                                       */
/* ========================================================================= */

/** 启动（或重启）UART5 空闲中断 + DMA 接收 */
static void sbus_hw_start(void)
{
  s_last_restart_tick = HAL_GetTick();

  if (HAL_UARTEx_ReceiveToIdle_DMA(&huart5, s_rx_buf, SBUS_DMA_BUF_SIZE) == HAL_OK)
  {
    s_restart_pending = 0U;
  }
  else
  {
    /* UART 还没回到 READY（例如正在执行错误中止），交给主循环稍后重试 */
    s_restart_pending = 1U;
  }
}

/** 打开 DWT 周期计数器，用于精确测量帧间隔（14ms / 7ms 判断） */
static void sbus_dwt_init(void)
{
  CoreDebug->DEMCR |= CoreDebug_DEMCR_TRCENA_Msk;
  DWT->CYCCNT = 0U;
  DWT->CTRL |= DWT_CTRL_CYCCNTENA_Msk;
}

void SBUS_Start(void)
{
  memset(&s_stats, 0, sizeof(s_stats));
  memset(&s_frame, 0, sizeof(s_frame));
  memset(s_parse_buf, 0, sizeof(s_parse_buf));
  s_parse_len = 0U;

  SBUS_ResetRange();

  s_last_frame_tick  = 0U;
  s_last_frame_cycle = 0U;
  s_online           = 0U;
  s_restart_pending  = 0U;
  s_err_window_tick  = HAL_GetTick();
  s_err_window_cnt   = 0U;

  sbus_dwt_init();
  sbus_hw_start();
}

void SBUS_Poll(void)
{
  uint32_t now = HAL_GetTick();

  /* 错误风暴（例如信号没有反相、波特率不对）时降速重启，避免把 CPU 打满 */
  if (s_restart_pending != 0U)
  {
    if ((now - s_last_restart_tick) >= SBUS_ERR_RESTART_MS)
    {
      sbus_hw_start();
    }
  }

  /* 在线超时判断 */
  if ((s_online != 0U) && ((now - s_last_frame_tick) > SBUS_SIGNAL_TIMEOUT_MS))
  {
    s_online = 0U;
  }
}

/* ========================================================================= */
/*                          HAL 回调（中断上下文）                            */
/* ========================================================================= */

/**
  * @brief  UART 空闲中断 / DMA 半满 / DMA 完成回调
  * @note   HAL 在进入这个回调前已经把 DMA 停掉并把状态清回 READY，
  *         所以这里可以安全地再次启动接收（达妙官方 DBUS 例程同做法）。
  */
void HAL_UARTEx_RxEventCallback(UART_HandleTypeDef *huart, uint16_t Size)
{
  if (huart->Instance != UART5)
  {
    return;
  }

  if ((Size > 0U) && (Size <= SBUS_DMA_BUF_SIZE))
  {
    s_stats.rx_bytes += Size;
    sbus_feed(s_rx_buf, Size);
  }

  sbus_hw_start();
}

/**
  * @brief  UART 错误回调
  * @note   DMA 模式下出现 PE/FE/NE/ORE 时 HAL 会中止接收并调用这里，
  *         必须重新启动接收，否则会"只错一次就再也不收数据"。
  */
void HAL_UART_ErrorCallback(UART_HandleTypeDef *huart)
{
  uint32_t now;

  if (huart->Instance != UART5)
  {
    /* UART7/USART10 belong to the TinyF laser range finders. */
    Tof_OnUartError(huart);
    return;
  }

  s_stats.uart_errors++;
  if ((huart->ErrorCode & HAL_UART_ERROR_PE) != 0U) { s_stats.err_pe++;  }
  if ((huart->ErrorCode & HAL_UART_ERROR_FE) != 0U) { s_stats.err_fe++;  }
  if ((huart->ErrorCode & HAL_UART_ERROR_NE) != 0U) { s_stats.err_ne++;  }
  if ((huart->ErrorCode & HAL_UART_ERROR_ORE) != 0U) { s_stats.err_ore++; }

  now = HAL_GetTick();
  if ((now - s_err_window_tick) > SBUS_ERR_BURST_WINDOW)
  {
    s_err_window_tick = now;
    s_err_window_cnt  = 0U;
  }
  s_err_window_cnt++;

  if (s_err_window_cnt <= SBUS_ERR_BURST_MAX)
  {
    sbus_hw_start();
  }
  else
  {
    /* 错误太密集：先不重启，让主循环 100ms 后再试一次 */
    s_restart_pending = 1U;
  }
}

/* ========================================================================= */
/*                            解析层                                         */
/* ========================================================================= */

/**
  * @brief  帧尾字节白名单
  * @note   正常是 0x00；但 Futaba 规范里掉帧/失控保护时帧尾会变成
  *         0x04 / 0x14 / 0x24 / 0x34。只认这几个值，既能兼容真实接收机，
  *         又不会把错位数据轻易当成一帧。
  */
static uint8_t sbus_end_byte_ok(uint8_t e)
{
  switch (e)
  {
    case 0x00U:   /* 正常 */
    case 0x04U:   /* 掉帧 */
    case 0x14U:   /* 失控保护 */
    case 0x24U:
    case 0x34U:
      return 1U;
    default:
      return 0U;
  }
}

/** 25 字节候选帧的合法性检查 */
static uint8_t sbus_frame_valid(const uint8_t *b)
{
  if (b[0] != 0x0FU)
  {
    return 0U;
  }
  if (sbus_end_byte_ok(b[24]) == 0U)
  {
    return 0U;
  }
#if (SBUS_STRICT_FLAGS != 0)
  /* 标志字节高 4 位是保留位，标准接收机恒为 0。
   * 加上这一条可以极大降低"错位数据碰巧凑成 25 字节"的误判概率。 */
  if ((b[23] & 0xF0U) != 0x00U)
  {
    return 0U;
  }
#endif
  return 1U;
}

/** 从 22 字节数据区解出 16 个 11bit 通道 */
static void sbus_decode(const uint8_t *b, uint16_t ch[SBUS_CH_TOTAL])
{
  ch[0]  = (uint16_t)(( b[1]                        | ((uint16_t)b[2]  << 8)) & 0x07FFU);
  ch[1]  = (uint16_t)(((b[2]  >> 3)                 | ((uint16_t)b[3]  << 5)) & 0x07FFU);
  ch[2]  = (uint16_t)(((b[3]  >> 6) | ((uint16_t)b[4]  << 2) | ((uint16_t)b[5]  << 10)) & 0x07FFU);
  ch[3]  = (uint16_t)(((b[5]  >> 1)                 | ((uint16_t)b[6]  << 7)) & 0x07FFU);
  ch[4]  = (uint16_t)(((b[6]  >> 4)                 | ((uint16_t)b[7]  << 4)) & 0x07FFU);
  ch[5]  = (uint16_t)(((b[7]  >> 7) | ((uint16_t)b[8]  << 1) | ((uint16_t)b[9]  << 9))  & 0x07FFU);
  ch[6]  = (uint16_t)(((b[9]  >> 2)                 | ((uint16_t)b[10] << 6)) & 0x07FFU);
  ch[7]  = (uint16_t)(((b[10] >> 5)                 | ((uint16_t)b[11] << 3)) & 0x07FFU);
  ch[8]  = (uint16_t)(( b[12]                       | ((uint16_t)b[13] << 8)) & 0x07FFU);
  ch[9]  = (uint16_t)(((b[13] >> 3)                 | ((uint16_t)b[14] << 5)) & 0x07FFU);
  ch[10] = (uint16_t)(((b[14] >> 6) | ((uint16_t)b[15] << 2) | ((uint16_t)b[16] << 10)) & 0x07FFU);
  ch[11] = (uint16_t)(((b[16] >> 1)                 | ((uint16_t)b[17] << 7)) & 0x07FFU);
  ch[12] = (uint16_t)(((b[17] >> 4)                 | ((uint16_t)b[18] << 4)) & 0x07FFU);
  ch[13] = (uint16_t)(((b[18] >> 7) | ((uint16_t)b[19] << 1) | ((uint16_t)b[20] << 9))  & 0x07FFU);
  ch[14] = (uint16_t)(((b[20] >> 2)                 | ((uint16_t)b[21] << 6)) & 0x07FFU);
  ch[15] = (uint16_t)(((b[21] >> 5)                 | ((uint16_t)b[22] << 3)) & 0x07FFU);
}

/** 一帧有效数据到了：更新快照、极值和统计 */
static void sbus_handle_frame(const uint8_t *b)
{
  uint32_t now_tick = HAL_GetTick();
  uint32_t now_cycle = DWT->CYCCNT;
  uint8_t  i;

  sbus_decode(b, s_frame.ch);
  s_frame.flags    = b[23];
  s_frame.end_byte = b[24];
  s_frame.tick     = now_tick;

  /* ---- 帧间隔（只在连续收到时统计） ---- */
  if ((s_stats.frames > 0U) && ((now_tick - s_last_frame_tick) <= 100U))
  {
    uint32_t d_us = (now_cycle - s_last_frame_cycle) / CYCLES_PER_US;

    s_stats.interval_us = d_us;
    if ((s_stats.interval_min_us == 0U) || (d_us < s_stats.interval_min_us))
    {
      s_stats.interval_min_us = d_us;
    }
    if (d_us > s_stats.interval_max_us)
    {
      s_stats.interval_max_us = d_us;
    }
    /* 平均间隔用滑动平均，避免 32 位累加溢出 */
    if (s_stats.interval_avg_us == 0U)
    {
      s_stats.interval_avg_us = d_us;
    }
    else
    {
      s_stats.interval_avg_us = (s_stats.interval_avg_us * 7U + d_us) / 8U;
    }
  }
  else
  {
    /* 断帧后重新开始：清掉间隔统计，避免把长间隔算进平均值 */
    s_stats.interval_us     = 0U;
    s_stats.interval_min_us = 0U;
    s_stats.interval_max_us = 0U;
    s_stats.interval_avg_us = 0U;
  }

  /* ---- 通道极值（校准遥控器时很有用） ---- */
  for (i = 0U; i < SBUS_CH_TOTAL; i++)
  {
    if (s_frame.ch[i] < s_ch_min[i]) { s_ch_min[i] = s_frame.ch[i]; }
    if (s_frame.ch[i] > s_ch_max[i]) { s_ch_max[i] = s_frame.ch[i]; }
  }

  /* ---- 标志位 ---- */
  if ((b[23] & 0x04U) != 0U) { s_stats.lost_flag++; }
  if ((b[23] & 0x08U) != 0U) { s_stats.failsafe_flag++; }

  s_stats.frames++;
  s_last_frame_tick  = now_tick;
  s_last_frame_cycle = now_cycle;
  s_online           = 1U;
}

/**
  * @brief  把一段新收到的字节喂给流式解析器
  * @note   允许任意分包：半帧、粘帧、从中间开始都能自动重新同步
  */
static void sbus_feed(const uint8_t *data, uint16_t len)
{
  uint16_t i;

  for (i = 0U; i < len; i++)
  {
    uint8_t b = data[i];

    if (s_parse_len == 0U)
    {
      /* 找帧头 */
      if (b == 0x0FU)
      {
        s_parse_buf[0] = b;
        s_parse_len    = 1U;
      }
      else
      {
        s_stats.resync_bytes++;
      }
      continue;
    }

    s_parse_buf[s_parse_len++] = b;

    if (s_parse_len < SBUS_FRAME_LEN)
    {
      continue;
    }

    /* 凑够 25 字节，检查 */
    if (sbus_frame_valid(s_parse_buf) != 0U)
    {
      sbus_handle_frame(s_parse_buf);
      s_parse_len = 0U;
    }
    else
    {
      s_stats.bad_frames++;
      /* 重新同步：刚才那个字节本身可能就是新帧的帧头 */
      if (b == 0x0FU)
      {
        s_parse_buf[0] = b;
        s_parse_len    = 1U;
      }
      else
      {
        s_parse_len = 0U;
      }
    }
  }
}

/* ========================================================================= */
/*                            对外接口                                       */
/* ========================================================================= */

uint8_t SBUS_GetLatest(sbus_frame_t *out)
{
  uint32_t primask;

  if (out == NULL)
  {
    return 0U;
  }

  /* 关中断拷贝，避免读到"一半新一半旧"的帧 */
  primask = __get_PRIMASK();
  __disable_irq();
  *out = s_frame;
  __set_PRIMASK(primask);

  return s_online;
}

uint8_t SBUS_IsOnline(void)
{
  return s_online;
}

uint32_t SBUS_MsSinceFrame(void)
{
  if (s_stats.frames == 0U)
  {
    return 0xFFFFFFFFU;
  }
  return HAL_GetTick() - s_last_frame_tick;
}

void SBUS_GetStats(sbus_stats_t *out)
{
  uint32_t primask;

  if (out == NULL)
  {
    return;
  }

  primask = __get_PRIMASK();
  __disable_irq();
  *out = s_stats;
  __set_PRIMASK(primask);
}

void SBUS_GetRange(uint16_t *ch_min, uint16_t *ch_max)
{
  uint32_t primask;

  primask = __get_PRIMASK();
  __disable_irq();
  if (ch_min != NULL)
  {
    memcpy(ch_min, s_ch_min, sizeof(s_ch_min));
  }
  if (ch_max != NULL)
  {
    memcpy(ch_max, s_ch_max, sizeof(s_ch_max));
  }
  __set_PRIMASK(primask);
}

void SBUS_ResetRange(void)
{
  uint8_t i;

  for (i = 0U; i < SBUS_CH_TOTAL; i++)
  {
    s_ch_min[i] = 0xFFFFU;
    s_ch_max[i] = 0U;
  }
}

uint8_t *SBUS_GetRxBuffer(void)
{
  return s_rx_buf;
}
