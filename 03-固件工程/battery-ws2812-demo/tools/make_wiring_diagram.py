#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""生成 README 里的接线示意图 docs/wiring.png（需要 Pillow + 微软雅黑）"""

import math
import os
from PIL import Image, ImageDraw, ImageFont

W, H = 1600, 1120
IMG = Image.new("RGB", (W, H), "white")
D = ImageDraw.Draw(IMG)


def font(size: int, bold: bool = False):
    path = r"C:\Windows\Fonts\msyhbd.ttc" if bold else r"C:\Windows\Fonts\msyh.ttc"
    return ImageFont.truetype(path, size)


F_TITLE = font(34, True)
F_BOX = font(24, True)
F_TXT = font(20)
F_SMALL = font(17)
F_TINY = font(15)

RED = (200, 30, 30)
BLACK = (40, 40, 40)
ORANGE = (225, 125, 0)
GREEN = (0, 145, 70)
BLUE = (30, 90, 200)
GRAY = (115, 115, 115)
BOARD_FILL = (245, 247, 250)
BOARD_EDGE = (55, 65, 90)


def arrow(p0, p1, color, width=4):
    D.line([p0, p1], fill=color, width=width)
    ang = math.atan2(p1[1] - p0[1], p1[0] - p0[0])
    L = 14
    for da in (math.radians(26), -math.radians(26)):
        D.line([p1, (p1[0] - L * math.cos(ang + da), p1[1] - L * math.sin(ang + da))],
               fill=color, width=width)


def text(xy, s, color=BLACK, f=F_TXT, anchor="la"):
    D.text(xy, s, font=f, fill=color, anchor=anchor)


def tag(xy, s, color, f=F_SMALL):
    """带白色底的线上标签"""
    x, y = xy
    bbox = D.textbbox((x, y), s, font=f, anchor="la")
    D.rectangle([bbox[0] - 5, bbox[1] - 3, bbox[2] + 5, bbox[3] + 3], fill="white")
    D.text((x, y), s, font=f, fill=color, anchor="la")


# ---------------- 标题 ----------------
D.text((W // 2, 36), "DM-MC-Board02  6S 电池 + 电量灯带 + 双氛围灯  接线图",
       font=F_TITLE, fill=BLACK, anchor="ma")
D.line([(60, 88), (W - 60, 88)], fill=(210, 214, 220), width=2)

# ---------------- 电池 ----------------
bx0, by0, bx1, by1 = 80, 380, 380, 620
D.rounded_rectangle([bx0, by0, bx1, by1], radius=16, fill=(252, 252, 252), outline=BLACK, width=3)
D.text(((bx0 + bx1) // 2, by0 + 30), "6S 锂电池", font=F_BOX, fill=BLACK, anchor="ma")
D.text(((bx0 + bx1) // 2, by0 + 72), "19.8V ~ 25.2V", font=F_TXT, fill=BLACK, anchor="ma")
D.text(((bx0 + bx1) // 2, by0 + 108), "黄色 XT30 插头", font=F_TXT, fill=GRAY, anchor="ma")

D.ellipse([bx1 - 56, 422, bx1 - 20, 458], outline=RED, width=4, fill="white")
text((bx1 - 38, 440), "+", RED, F_BOX, "mm")
D.ellipse([bx1 - 56, 522, bx1 - 20, 558], outline=BLACK, width=4, fill="white")
text((bx1 - 38, 540), "−", BLACK, F_BOX, "mm")

# ---------------- 开发板 ----------------
dx0, dy0, dx1, dy1 = 560, 160, 980, 820
D.rounded_rectangle([dx0, dy0, dx1, dy1], radius=20, fill=BOARD_FILL, outline=BOARD_EDGE, width=4)
D.text(((dx0 + dx1) // 2, dy0 + 24), "DM-MC-Board02", font=F_BOX, fill=(20, 40, 80), anchor="ma")
D.text(((dx0 + dx1) // 2, dy0 + 62), "STM32H723VGT6", font=F_SMALL, fill=GRAY, anchor="ma")
D.line([(dx0 + 24, dy0 + 94), (dx1 - 24, dy0 + 94)], fill=(200, 205, 215), width=2)

# 左侧电源输入
pin_vplus = (dx0, 430)
pin_vminus = (dx0, 540)
text((dx0 + 22, 398), "VCC_IN +", BLACK, F_BOX)
text((dx0 + 22, 438), "电池输入", GRAY, F_SMALL)
text((dx0 + 22, 508), "VCC_IN −", BLACK, F_BOX)
text((dx0 + 22, 548), "（地）", GRAY, F_SMALL)

# 右侧三路 WS2812 数据
pin_pe09 = (dx1, 260)
pin_pa02 = (dx1, 400)
pin_pa00 = (dx1, 540)
text((dx1 - 22, 276), "PE09 / TIM1_CH1", GREEN, F_SMALL, "ra")
text((dx1 - 22, 416), "PA02 / TIM2_CH3", BLUE, F_SMALL, "ra")
text((dx1 - 22, 556), "PA00 / TIM2_CH1", BLUE, F_SMALL, "ra")

for p in (pin_vplus, pin_vminus, pin_pe09, pin_pa02, pin_pa00):
    D.ellipse([p[0] - 8, p[1] - 8, p[0] + 8, p[1] + 8], fill="white", outline=BOARD_EDGE, width=3)

# 板内说明
text((dx0 + 22, 620), "5V EN：PC15 = 1", ORANGE, F_SMALL)
text((dx0 + 22, 648), "U10 DCDC 5V / 2A", GRAY, F_TINY)
text((dx0 + 22, 692), "电压采样：PC04 = ADC1_INP4", BLUE, F_SMALL)
text((dx0 + 22, 720), "100k / 10k = 11:1", GRAY, F_TINY)
text((dx0 + 22, 770), "三条灯带的 5V/GND 都接舵机排针", ORANGE, F_TINY)

# ---------------- 电池线 ----------------
D.line([(bx1 - 20, 440), (480, 440)], fill=RED, width=4)
D.line([(480, 440), (480, 430)], fill=RED, width=4)
arrow((480, 430), pin_vplus, RED, 4)
tag((415, 400), "电池 +", RED)

D.line([(bx1 - 20, 540), (510, 540)], fill=BLACK, width=4)
arrow((510, 540), pin_vminus, BLACK, 4)
tag((415, 560), "电池 − / GND", BLACK)

# ---------------- 三条灯带 ----------------
def strip_box(y0, y1, title, count, data_text, data_color, pin_y):
    sx0, sx1 = 1240, 1560
    D.rounded_rectangle([sx0, y0, sx1, y1], radius=14, fill=(252, 252, 252), outline=BOARD_EDGE, width=3)
    text((sx0 + 20, y0 + 12), title, BLACK, F_BOX)
    text((sx0 + 20, y0 + 46), count, GRAY, F_SMALL)
    text((sx0 + 20, y0 + 76), data_text, data_color, F_SMALL)
    text((sx0 + 20, y0 + 100), "5V / GND 接排针", GRAY, F_TINY)
    D.ellipse([sx0 - 8, pin_y - 8, sx0 + 8, pin_y + 8], fill="white", outline=data_color, width=3)


strip_box(195, 325, "电量灯带", "33 颗 · 电量条（方向翻转）", "DIN ← PE09", GREEN, 260)
strip_box(335, 465, "氛围灯带 2", "30 颗 · 蓝色 30%", "DIN ← PA02", BLUE, 400)
strip_box(475, 605, "氛围灯带 1", "30 颗 · 蓝色 30%", "DIN ← PA00", BLUE, 540)

# 信号线
arrow(pin_pe09, (1240, 260), GREEN, 4)
tag((1095, 224), "DIN", GREEN)
arrow(pin_pa02, (1240, 400), BLUE, 4)
tag((1095, 364), "DIN", BLUE)
arrow(pin_pa00, (1240, 540), BLUE, 4)
tag((1095, 504), "DIN", BLUE)

# ---------------- 底部提示 ----------------
D.rounded_rectangle([60, 850, W - 60, 1090], radius=14, fill=(255, 250, 240), outline=ORANGE, width=2)
text((85, 866), "注意：", ORANGE, F_BOX)
text((165, 870),
     "① USB 只给 MCU 供电，不产生“对外 5V”——必须给黄色 XT30 接 6S 电池（或 12~24V 电源），灯带才会亮；",
     BLACK, F_SMALL)
text((165, 904),
     "② 三条灯带的 5V/GND 都从舵机排针取（对应数据脚同一行），必须共地，总电流 ≤ 2A；",
     BLACK, F_SMALL)
text((165, 938),
     "③ 电池千万不要接到黑色 XT30（24V 可控输出 OUT EN），只接黄色电源输入口；",
     BLACK, F_SMALL)
text((165, 972),
     "④ 电量灯 DIN→PE09（第2行），氛围灯2 DIN→PA02（第3行），氛围灯1 DIN→PA00（第4行）；",
     BLACK, F_SMALL)
text((165, 1006),
     "⑤ PC15 由程序拉高使能 5V，无需外部上拉；上电后板上 LED5 应点亮。",
     BLACK, F_SMALL)

out_dir = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "docs")
os.makedirs(out_dir, exist_ok=True)
out = os.path.join(out_dir, "wiring.png")
IMG.save(out)
print("saved:", out, IMG.size)
