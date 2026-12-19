/**
  ******************************************************************************
  * @file    sbus_config.h
  * @brief   SBUS 接收参数（UART5 / PD02）
  ******************************************************************************
  * 硬件依据：
  *   - 板载 SBUS 口：S(信号) / 5V / GND
  *   - SBUS 信号 = PD02 = UART5_RX（AF8）
  *   - 100000 bps、8 数据位、偶校验、2 停止位（STM32 用 9B + EVEN 实现）
  *   - SBUS 是反向 TTL，板载 SBUS 口已经做了反相，MCU 侧按普通 UART 收即可
  *
  * 本文件只保留 sbus.c 解析器需要的参数；VRA 通道/亮度映射等
  * 应用层参数在 demo_config.h 的 "6. SBUS 遥控" 一节。
  ******************************************************************************
  */
#ifndef __SBUS_CONFIG_H
#define __SBUS_CONFIG_H

/* ===== 1. 硬件接口 ====================================================== */
#define SBUS_UART_BAUDRATE      100000U   /* SBUS 固定 100 kbps */
#define SBUS_DMA_BUF_SIZE       64U      /* 空闲中断 + DMA 接收缓冲（>=2 帧） */

/* ===== 2. 协议常量（Futaba / 通用 SBUS） ================================ */
#define SBUS_FRAME_LEN          25U      /* 1 头 + 22 数据 + 1 标志 + 1 尾 */
#define SBUS_CH_TOTAL           16U      /* 最多 16 个比例通道 + 2 个数字通道 */
#define SBUS_RAW_MIN            172U     /* 11bit 原始值下限（1000us / -100%） */
#define SBUS_RAW_MID            992U     /* 中位（1500us / 0%） */
#define SBUS_RAW_MAX            1811U    /* 上限（2000us / +100%） */

/* 帧校验是否要求"标志字节高 4 位 = 0"。
 * 标准接收机这 4 位是 0；个别接收机乱填时可以改成 0 试试。 */
#define SBUS_STRICT_FLAGS       1

/* ===== 3. 超时与诊断 ==================================================== */
#define SBUS_SIGNAL_TIMEOUT_MS  500U     /* 超过这么久没收到有效帧 = 掉线 */
#define SBUS_ERR_BURST_MAX      20U      /* 100ms 内 UART 错误超过这个数就降速重启 */
#define SBUS_ERR_BURST_WINDOW   100U     /* 错误计数窗口（ms） */
#define SBUS_ERR_RESTART_MS     100U     /* 降速后每 100ms 才重启一次接收 */

#endif /* __SBUS_CONFIG_H */
