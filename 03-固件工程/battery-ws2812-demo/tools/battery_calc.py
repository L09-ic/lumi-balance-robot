#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
电池采样/电量换算小工具（与 Bsp/battery.c 的算法一致）

用法：
    python battery_calc.py                # 打印 6S 电压-电量-ADC 对照表
    python battery_calc.py 24.05          # 输入电池电压(V)，输出 ADC 理论值和电量
    python battery_calc.py --raw 44012    # 输入 ADC 原始值，输出电压和电量
    python battery_calc.py --gain 1010 24.05   # 带校准系数(千分比)

也可以用来检查采样电路是否正常：
    万用表量到 24.05V，串口打印 raw=44012 -> python battery_calc.py --raw 44012
"""

import argparse

CELL_COUNT = 6
DIVIDER = 11
VREF_MV = 3300
ADC_MAX = 65535
CELL_FULL_MV = 4200
CELL_EMPTY_MV = 3300

# 与 Bsp/battery.c 中的 s_soc_table 一致（从高到低）
SOC_TABLE = [
    (4200, 100), (4150, 95), (4100, 90), (4050, 85), (4000, 80),
    (3950, 74), (3900, 67), (3850, 60), (3800, 52), (3750, 45),
    (3700, 37), (3650, 30), (3600, 23), (3550, 17), (3500, 12),
    (3450, 8), (3400, 5), (3350, 2), (3300, 0),
]


def soc_from_cell_mv(cell_mv: float) -> int:
    if cell_mv >= SOC_TABLE[0][0]:
        return 100
    if cell_mv <= SOC_TABLE[-1][0]:
        return 0
    for i in range(1, len(SOC_TABLE)):
        hi_mv, hi_soc = SOC_TABLE[i - 1]
        lo_mv, lo_soc = SOC_TABLE[i]
        if cell_mv >= lo_mv:
            return int(round(lo_soc + (cell_mv - lo_mv) * (hi_soc - lo_soc) / (hi_mv - lo_mv)))
    return 0


def battery_mv_from_raw(raw: int, gain_permille: int = 1000) -> int:
    mv = raw * VREF_MV * DIVIDER / ADC_MAX
    return int(round(mv * gain_permille / 1000.0))


def raw_from_battery_mv(bat_mv: float, gain_permille: int = 1000) -> int:
    adc_mv = bat_mv / DIVIDER * 1000.0 / gain_permille
    return int(round(adc_mv * ADC_MAX / VREF_MV))


def led_bar(soc: int, led_num: int = 8) -> str:
    lit = (soc * led_num + 99) // 100
    if lit == 0:
        lit = 1
    return "[" + "#" * lit + "." * (led_num - lit) + "]"


def main() -> None:
    ap = argparse.ArgumentParser(description="6S 电池电压 / ADC / 电量换算")
    ap.add_argument("voltage", nargs="?", type=float, help="电池电压(V)，如 24.05")
    ap.add_argument("--raw", type=int, help="ADC 原始值 0~65535")
    ap.add_argument("--gain", type=int, default=1000, help="校准系数(千分比)，默认 1000")
    ap.add_argument("--leds", type=int, default=8, help="灯珠数量，默认 8")
    args = ap.parse_args()

    if args.raw is not None:
        mv = battery_mv_from_raw(args.raw, args.gain)
        cell = mv / CELL_COUNT
        soc = soc_from_cell_mv(cell)
        print(f"ADC raw  = {args.raw}")
        print(f"电池电压 = {mv / 1000:.3f} V ({mv} mV)")
        print(f"单节电压 = {cell / 1000:.3f} V ({cell:.0f} mV)")
        print(f"电量     = {soc}%  {led_bar(soc, args.leds)}")
        return

    if args.voltage is not None:
        bat_mv = args.voltage * 1000.0
        raw = raw_from_battery_mv(bat_mv, args.gain)
        adc_mv = bat_mv / DIVIDER
        cell = bat_mv / CELL_COUNT
        soc = soc_from_cell_mv(cell)
        print(f"电池电压 = {args.voltage:.3f} V")
        print(f"ADC 引脚 = {adc_mv / 1000:.4f} V")
        print(f"理论 raw = {raw}  (16bit, 3.3V 参考)")
        print(f"单节电压 = {cell / 1000:.3f} V")
        print(f"电量     = {soc}%  {led_bar(soc, args.leds)}")
        return

    print("6S 锂电池对照表（分压 11:1，VREF 3.3V，16bit ADC）")
    print(f"{'电池(V)':>8} {'单节(V)':>8} {'ADC引脚(V)':>10} {'理论raw':>8} {'电量%':>6}  LED")
    for cell_mv, _ in SOC_TABLE:
        bat_mv = cell_mv * CELL_COUNT
        raw = raw_from_battery_mv(bat_mv, args.gain)
        soc = soc_from_cell_mv(cell_mv)
        print(f"{bat_mv / 1000:8.2f} {cell_mv / 1000:8.3f} "
              f"{bat_mv / DIVIDER / 1000:10.3f} {raw:8d} {soc:6d}  {led_bar(soc, args.leds)}")


if __name__ == "__main__":
    main()
