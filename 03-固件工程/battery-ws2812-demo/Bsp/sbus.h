/**
  ******************************************************************************
  * @file    sbus.h
  * @brief   SBUS 接收驱动（UART5 + 空闲中断 + DMA）
  ******************************************************************************
  * 数据通路：
  *   接收机 SBUS 输出 -> 板载 SBUS 口(PD02) -> UART5_RX -> DMA1_Stream1
  *   -> 空闲中断（IDLE）触发 HAL_UARTEx_RxEventCallback
  *   -> 本文件的流式解析器（容忍任意分包/错位）-> 最新帧 + 统计
  *
  * 为什么不用"一整包 25 字节"直接解析：
  *   DMA 空闲中断按"线路空闲"切分数据，第一次上电时缓冲里可能是半帧，
  *   也可能是两帧粘在一起。流式解析器边收边找 0x0F 帧头，永远不会因为
  *   一次分包而永久失步。
  ******************************************************************************
  */
#ifndef __SBUS_H
#define __SBUS_H

#ifdef __cplusplus
extern "C" {
#endif

#include "main.h"
#include "sbus_config.h"

/** 一帧 SBUS 的解析结果 */
typedef struct
{
  uint16_t ch[SBUS_CH_TOTAL];   /* 11bit 原始值，正常范围 172~1811，中位 992 */
  uint8_t  flags;               /* bit0=CH17  bit1=CH18  bit2=帧丢失  bit3=失控保护 */
  uint8_t  end_byte;            /* 第 25 字节（正常 0x00；掉帧时可能是 0x04/0x14…） */
  uint32_t tick;                /* 收到这一帧时的 HAL tick (ms) */
} sbus_frame_t;

/** 运行统计，用于判断"到底是没信号还是解不出来" */
typedef struct
{
  uint32_t rx_bytes;      /* UART5 收到多少字节 */
  uint32_t frames;        /* 校验通过的有效帧 */
  uint32_t bad_frames;    /* 凑够 25 字节但头/尾/标志校验失败的候选帧 */
  uint32_t resync_bytes;  /* 找帧头时丢掉的字节 */
  uint32_t uart_errors;   /* HAL_UART 错误回调次数 */
  uint32_t err_pe;        /* 校验错 */
  uint32_t err_fe;        /* 帧错（波特率/电平不对时狂涨） */
  uint32_t err_ne;        /* 噪声错 */
  uint32_t err_ore;       /* 溢出 */
  uint32_t lost_flag;     /* 帧里 "frame lost" 标志置位的次数 */
  uint32_t failsafe_flag; /* 帧里 "failsafe" 标志置位的次数 */
  uint32_t interval_us;   /* 最近一次帧间隔（微秒） */
  uint32_t interval_min_us;
  uint32_t interval_max_us;
  uint32_t interval_avg_us;
} sbus_stats_t;

/* ---- 生命周期 ----------------------------------------------------------- */
void     SBUS_Start(void);          /* 启动 UART5 空闲中断 + DMA 接收 */
void     SBUS_Poll(void);           /* 主循环周期调用：超时判断 + 延迟重启接收 */

/* ---- 数据读取 ----------------------------------------------------------- */
uint8_t  SBUS_GetLatest(sbus_frame_t *out);   /* 取最新一帧快照；返回 1 = 在线 */
uint8_t  SBUS_IsOnline(void);                 /* 最近 500ms 内收到过有效帧 */
uint32_t SBUS_MsSinceFrame(void);             /* 距离上一帧多少 ms（从未收到返回 0xFFFFFFFF） */
void     SBUS_GetStats(sbus_stats_t *out);
void     SBUS_GetRange(uint16_t *ch_min, uint16_t *ch_max);  /* 上电以来的通道极值 */
void     SBUS_ResetRange(void);
uint8_t *SBUS_GetRxBuffer(void);              /* DMA 缓冲地址，用于启动时自检 */

#ifdef __cplusplus
}
#endif

#endif /* __SBUS_H */
