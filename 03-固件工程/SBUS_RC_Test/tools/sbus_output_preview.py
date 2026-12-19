#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""把 sbus_report.c 里的 printf 格式串原样搬过来跑一遍，检查对齐和可读性。

这不是固件的一部分，只是排版预览；输出的样子就是串口里会看到的样子。
"""

RAW_MIN, RAW_MID, RAW_MAX = 172, 992, 1811
CH_TOTAL, PRINT_CH = 16, 10
BAR_WIDTH = 41
LIVE_PREFIX_WIDTH = 22
FRAME_LEN = 25


def ch_percent(raw):
    if raw >= RAW_MID:
        return (raw - RAW_MID) * 100 // (RAW_MAX - RAW_MID)
    return -((RAW_MID - raw) * 100 // (RAW_MID - RAW_MIN))


def ch_us(raw):
    v = min(max(raw, RAW_MIN), RAW_MAX)
    return 1000 + (v - RAW_MIN) * 1000 // (RAW_MAX - RAW_MIN)


def make_bar(raw):
    center = BAR_WIDTH // 2
    v = min(max(raw, RAW_MIN), RAW_MAX)
    pos = (v - RAW_MIN) * (BAR_WIDTH - 1) // (RAW_MAX - RAW_MIN)
    cells = ['-'] * BAR_WIDTH
    cells[center] = '+'
    if pos < center:
        for i in range(pos, center):
            cells[i] = '='
    elif pos > center:
        for i in range(center + 1, pos + 1):
            cells[i] = '='
    return ''.join(cells)


def fmt_time(ms):
    return "[%6d.%02ds]" % (ms // 1000, (ms % 1000) // 10)


def table_header():
    return " " * LIVE_PREFIX_WIDTH + ''.join(" CH%02d" % (i + 1) for i in range(PRINT_CH))


def banner():
    print("")
    print("==============================================================")
    print(" DM-MC02 (STM32H723) SBUS RC channel test")
    print(" signal : SBUS port -> PD02 -> UART5_RX")
    print(" uart   : %d bps, 8 data bits, even parity, 2 stop bits, %d bytes/frame" % (100000, FRAME_LEN))
    print(" log    : USART1 PA9(TX) / PA10(RX) 115200 8N1")
    print(" show   : CH1..CH%d, live %dms, table %dms, stats %dms" % (PRINT_CH, 100, 1000, 2000))
    print("==============================================================")
    print(" power  : 5V_EN(PC15)=%d  OUT1(PC13)=%d  OUT2(PC14)=%d  (24V kept OFF)" % (1, 0, 0))
    print(" dma    : rx buffer 0x%08X %s" % (0x240001E8, "(AXI SRAM, DMA-visible)"))
    print("==============================================================")
    print(" one live line per frame sample, column order:")
    print(table_header())


def live_line(ms, fps10, ch, flags):
    s = "%s " % fmt_time(ms)
    if fps10 > 0:
        s += "%3d.%dfps " % (fps10 // 10, fps10 % 10)
    else:
        s += "  --.-fps "
    s += ''.join("%5d" % ch[i] for i in range(PRINT_CH))
    s += "  fl=0x%02X" % flags
    return s


def table(ms, ch, flags, end_byte=0x00):
    out = [""]
    out.append("%s channel table: raw = 11bit, us = PWM equivalent, %% = from mid 992" % fmt_time(ms))
    for i in range(PRINT_CH):
        pct = ch_percent(ch[i])
        out.append("  CH%02d %4d  %4dus  %s%3d%%  |%s|" % (
            i + 1, ch[i], ch_us(ch[i]), "-" if pct < 0 else "+", abs(pct), make_bar(ch[i])))
    out.append("  CH17=%d CH18=%d  frame_lost=%d  failsafe=%d  end_byte=0x%02X" % (
        flags & 1, (flags >> 1) & 1, (flags >> 2) & 1, (flags >> 3) & 1, end_byte))
    return '\n'.join(out)


def stats(rx_bytes, frames, bad, resync, uerr, pe, fe, ne, ore, lost, failsafe,
          last_us, min_us, max_us, avg_us):
    out = []
    out.append("[STAT] rx_bytes=%d  frames=%d  bad_frames=%d  resync_bytes=%d" % (
        rx_bytes, frames, bad, resync))
    out.append("[STAT] uart_err=%d (PE=%d FE=%d NE=%d ORE=%d)  frame_lost=%d  failsafe=%d" % (
        uerr, pe, fe, ne, ore, lost, failsafe))
    if avg_us > 0:
        fps10 = 10000000 // avg_us
        out.append("[STAT] interval last=%dus min=%dus max=%dus avg=%dus (%d.%dfps)" % (
            last_us, min_us, max_us, avg_us, fps10 // 10, fps10 % 10))
    return '\n'.join(out)


def rng(mins, maxs):
    out = ["[RANGE] channel min~max since power-on (raw, mid 992):", "  "]
    printed = 0
    for i in range(PRINT_CH):
        if mins[i] > RAW_MAX:
            continue
        out.append("CH%02d %4d~%4d  " % (i + 1, mins[i], maxs[i]))
        printed += 1
        if printed % 4 == 0:
            out.append("\n  ")
    out.append("\n")
    return ''.join(out)


def no_signal(since, rx_bytes, uerr, level):
    out = [""]
    if since is None:
        out.append("[NO-SIG] no valid frame since power-on | rx_bytes=%d | uart_err=%d | PD02 idle=%d" % (
            rx_bytes, uerr, level))
    else:
        out.append("[NO-SIG] %d ms without valid frame | rx_bytes=%d | uart_err=%d | PD02 idle=%d" % (
            since, rx_bytes, uerr, level))
    if uerr > 50:
        out.append("         too many uart errors: check baudrate/level.")
        out.append("         PD02 idle=0 means the SBUS signal is NOT inverted.")
    elif rx_bytes == 0:
        out.append("         no byte received at all, check in order:")
        out.append("         1) receiver 5V: PC15 must be 1. External 5V needs battery/24V on VCC_IN,")
        out.append("            USB alone does not power the servo header.")
        out.append("         2) signal wire on the SBUS port (PD02), not on the 4 PWM pins.")
        out.append("         3) receiver bound to the transmitter and its LED is normal.")
    return '\n'.join(out)


def main():
    banner()

    # --- 正常：摇杆在中位附近，CH3 油门最低，CH5 模式拨到低位 ---
    ch = [990, 992, 172, 992, 1811, 992, 992, 992, 992, 992] + [992] * 6
    print("")
    print("[OK  ] SBUS signal acquired, streaming channels")
    print(table_header())
    for k in range(3):
        print(live_line(1000 + 100 * k, 714, ch, 0x00))
    print(table(1230, ch, 0x00))

    print(stats(1250, 89, 0, 3, 0, 0, 0, 0, 0, 0, 0, 14012, 13990, 14031, 14008))

    # --- 摇杆打到两端，看条图 ---
    ch2 = [172, 1811, 1811, 992, 172, 992, 992, 992, 992, 992] + [992] * 6
    print("")
    print(table(2240, ch2, 0x00, end_byte=0x00))
    print(stats(2500, 178, 0, 3, 0, 0, 0, 0, 0, 0, 0, 14003, 13990, 14031, 14005))

    mins = [172, 172, 172, 172, 172] + [992] * 5
    maxs = [1811, 1811, 1811, 1811, 1811] + [992] * 5
    print("")
    print(rng(mins, maxs))

    # --- 掉线 ---
    print("")
    print("[LOST] SBUS signal lost (no valid frame for 500ms)")
    print(no_signal(1520, 1250, 0, 1))
    print("")
    print(no_signal(None, 0, 0, 1))


if __name__ == '__main__':
    main()
