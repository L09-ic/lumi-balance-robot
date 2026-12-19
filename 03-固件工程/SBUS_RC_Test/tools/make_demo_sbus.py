#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""生成一份演示用的 SBUS 串口文本（没有遥控器时用来看界面/做文档截图）。

模拟一台 Mode 2 的十通道遥控器：
  CH1 副翼 / CH2 升降 / CH3 油门 / CH4 方向 慢慢摆动
  CH5 两段开关、CH6 三段开关在跳变
  CH7/CH8 旋钮缓慢变化，CH9/CH10 不动
  中间还会插一些掉帧标志和人类可读行，用来测试监视器的解析

用法：
    python make_demo_sbus.py                    # 生成 demo_sbus.txt（30 秒）
    python make_demo_sbus.py --seconds 60 -o big.txt
"""

import argparse
import math
import os

RAW_MIN, RAW_MID, RAW_MAX = 172, 992, 1811


def clamp(v):
    return int(max(RAW_MIN, min(RAW_MAX, round(v))))


def channels_at(t):
    """t 秒时 10 个通道的值"""
    ch = [0] * 10
    ch[0] = clamp(RAW_MID + 700 * math.sin(2 * math.pi * 0.12 * t))          # 副翼
    ch[1] = clamp(RAW_MID + 600 * math.sin(2 * math.pi * 0.09 * t + 1.1))    # 升降
    # 油门：8 秒一个来回的三角波
    tri = (t % 8.0) / 8.0
    throttle = tri * 2 if tri < 0.5 else (1.0 - tri) * 2
    ch[2] = clamp(RAW_MIN + throttle * (RAW_MAX - RAW_MIN))                  # 油门
    ch[3] = clamp(RAW_MID + 500 * math.sin(2 * math.pi * 0.05 * t + 2.0))    # 方向
    ch[4] = RAW_MAX if int(t / 4) % 2 == 0 else RAW_MIN                      # 两段开关
    ch[5] = [RAW_MIN, RAW_MID, RAW_MAX][int(t / 3) % 3]                      # 三段开关
    ch[6] = clamp(RAW_MID + 300 * math.sin(2 * math.pi * 0.02 * t))          # 旋钮 1
    ch[7] = clamp(RAW_MID + 200 * math.cos(2 * math.pi * 0.03 * t))          # 旋钮 2
    ch[8] = RAW_MID                                                          # 未用
    ch[9] = RAW_MID                                                          # 未用
    return ch


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--seconds", type=float, default=30.0)
    ap.add_argument("-o", "--out", default=None)
    ap.add_argument("--period", type=float, default=0.05,
                    help="机器行周期，默认 0.05s（对应固件 20Hz）")
    args = ap.parse_args()

    out = args.out or os.path.join(os.path.dirname(os.path.abspath(__file__)),
                                   "demo_sbus.txt")

    lines = []
    lines.append("$BOOT demo data (%s)" % os.path.basename(out))
    lines.append("============================================================")
    lines.append(" DM-MC02 (STM32H723) SBUS RC channel test")
    lines.append(" uart   : 100000 bps, 8 data bits, even parity, 2 stop bits, 25 bytes/frame")
    lines.append("============================================================")

    steps = int(args.seconds / args.period)
    for k in range(steps):
        t = k * args.period
        tick = 1000 + int(t * 1000)
        ch = channels_at(t)

        # 第 18~19 秒模拟一段"掉帧"，第 22~24 秒模拟"失控保护"
        flags = 0x00
        if 18.0 <= t < 19.0:
            flags = 0x04
        elif 22.0 <= t < 24.0:
            flags = 0x08

        lines.append("$SBUS,%d,%s,%02X" % (tick, ",".join(str(v) for v in ch), flags))

        # 每 200ms 插一行人类可读行（固件的 10Hz 实时行）
        if k % 4 == 0:
            fps = 71.4
            head = "[%6d.%02ds] %3d.%dfps " % (int(t), int((t % 1) * 100),
                                               int(fps), int((fps * 10) % 10))
            body = "".join("%5d" % v for v in ch)
            lines.append(head + body + "  fl=0x%02X" % flags)

        # 每 2 秒插一次统计行
        if k % 40 == 0:
            frames = int(t * 71.4)
            lines.append("[STAT] rx_bytes=%d  frames=%d  bad_frames=0  resync_bytes=3"
                         % (frames * 25, frames))
            lines.append("[STAT] uart_err=0 (PE=0 FE=0 NE=0 ORE=0)  frame_lost=0  failsafe=0")
            lines.append("[STAT] interval last=14012us min=13990us max=14031us "
                         "avg=14008us (71.4fps)")

    with open(out, "w", encoding="utf-8", newline="\n") as fp:
        fp.write("\n".join(lines) + "\n")

    print("written %s  (%d lines, %.0f s)" % (out, len(lines), args.seconds))


if __name__ == "__main__":
    main()
