/**
  ******************************************************************************
  * @file    sbus_config.h
  * @brief   SBUS 遥控器测试工程的全部可调参数（改这里就够了）
  ******************************************************************************
  * 硬件依据：
  *   - 板载 SBUS 口引脚顺序：S(信号) / 5V / GND
  *   - 原理图 CtrBoard-H7_V1.0：SBUS 信号 = PD02 = UART5_RX（AF8）
  *   - 管脚标注图 240127：PD02 旁边标的就是 "UART5 RX / SBUS"
  *   - 板卡说明书第 6 节：100000 bps，8 数据位，偶校验，2 停止位
  *     （说明书正文里写的 "PC02" 是笔误，PC02 实际是 SPI2_MISO）
  *   - SBUS 是反向 TTL 电平，开发板 SBUS 口已经做了反相，所以 MCU 侧
  *     直接按普通 UART 收即可，不需要软件再取反
  ******************************************************************************
  */
#ifndef __SBUS_CONFIG_H
#define __SBUS_CONFIG_H

/* ===== 1. 硬件接口 ====================================================== */
#define SBUS_UART_BAUDRATE      100000U   /* SBUS 固定 100 kbps */
#define SBUS_DMA_BUF_SIZE       64U      /* 空闲中断 + DMA 的接收缓冲（>=2 帧） */

/* 是否打开板子的"对外 5V"（PC15）给接收机供电。
 *   1 = 打开（正常情况，SBUS 口的 5V 由板子给）
 *   0 = 关闭。两种情况下改成 0：
 *       a) 板子 5V 轨坏了/短路（见 docs/项目现状与待办.md 2.1），
 *          这时用外部 5V（BEC 或电池）直接给接收机，GND 与板子共地即可；
 *       b) 接收机自己已经有独立供电，不想让板子再带负载。
 * 注意：只插 USB 时这一路本来就没有输出（USB 不经过 U10 DCDC）。 */
#define SBUS_ENABLE_BOARD_5V    1

/* ===== 2. 协议常量（Futaba / 通用 SBUS） ================================ */
#define SBUS_FRAME_LEN          25U      /* 每帧 25 字节：1 头 + 22 数据 + 1 标志 + 1 尾 */
#define SBUS_CH_TOTAL           16U      /* SBUS 一帧最多 16 个比例通道 + 2 个数字通道 */
#define SBUS_RAW_MIN            172U     /* 11bit 原始值下限（对应 1000us / -100%） */
#define SBUS_RAW_MID            992U     /* 中位（对应 1500us / 0%） */
#define SBUS_RAW_MAX            1811U    /* 上限（对应 2000us / +100%） */

/* 帧校验是否要求"标志字节高 4 位 = 0"。
 * 标准接收机这 4 位是 0；个别山寨接收机会乱填，收不到帧时可以改成 0 试试。 */
#define SBUS_STRICT_FLAGS       1

/* ===== 3. 显示设置 ====================================================== */
/* 十通道遥控器：默认只显示 CH1~CH10。改成 16 可以把全部通道都打印出来。 */
#define SBUS_PRINT_CHANNELS     10U

#define SBUS_PRINT_LINE_MS      100U     /* 一行实时值（10 Hz） */
#define SBUS_PRINT_TABLE_MS     1000U    /* 通道表 + 条形图（1 Hz） */
#define SBUS_PRINT_STATS_MS     2000U    /* 统计信息（0.5 Hz） */
#define SBUS_PRINT_RANGE_MS     10000U   /* 通道极值 min~max（0.1 Hz） */
#define SBUS_PRINT_TABLE_ENABLE 1        /* 0 = 不打印通道表 */
#define SBUS_PRINT_RANGE_ENABLE 1        /* 0 = 不打印极值 */

/* ===== 4. 给上位机（可视化程序）用的机器行 ==============================
 * 格式： $SBUS,<tick_ms>,<CH1>,<CH2>,...,<CHn>,<flags_hex>
 * 例：   $SBUS,12345,992,992,172,992,1811,992,992,992,992,992,00
 *
 * tools/sbus_monitor.py 就是解析这一行画图的（也能兼容解析上面的人类可读行）。
 * 用可视化程序时，可以把 SBUS_PRINT_LINE_MS / SBUS_PRINT_TABLE_MS 调大或关掉，
 * 只留机器行，串口更干净、带宽更省。 */
#define SBUS_PRINT_MACHINE      1        /* 1 = 输出机器行 */
#define SBUS_MACHINE_PERIOD_MS  50U      /* 机器行周期（20 Hz） */

/* ===== 5. 超时与诊断 ==================================================== */
#define SBUS_SIGNAL_TIMEOUT_MS  500U     /* 超过这么久没收到有效帧 = 掉线 */
#define SBUS_NOSIGNAL_HINT_MS   2000U    /* 没信号时提示信息的打印周期 */
#define SBUS_ERR_BURST_MAX      20U      /* 100ms 内 UART 错误超过这个数就降速重启 */
#define SBUS_ERR_BURST_WINDOW   100U     /* 错误计数窗口（ms） */
#define SBUS_ERR_RESTART_MS     100U     /* 降速后每 100ms 才重启一次接收（防中断风暴） */

#endif /* __SBUS_CONFIG_H */
