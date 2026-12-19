#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
SBUS 遥控器可视化监视器（DM-MC02 / SBUS_RC_Test 配套）

功能：
  * 自动列出串口，一键连接（默认 115200 8N1，就是固件的调试串口）
  * 左边：CH1~CH10 实时条形图 + 原始值 / 等效脉宽 / 百分比 / 上电以来极值
  * 右边：最近 N 秒的滚动曲线（勾选要看哪几个通道），中位、行程线都画出来
  * 左下：两个摇杆十字图（Mode 2：左=CH4/CH3，右=CH1/CH2）
  * 状态栏：接收状态、帧率、采样率、UART 错误、掉帧/失控保护标志
  * 可以把收到的数据存成 CSV，方便事后画图或对遥控器做校准记录

数据来源（两种都支持）：
  1) 固件的机器行：  $SBUS,<tick_ms>,<CH1>,...,<CHn>,<flags_hex>
  2) 固件的人类可读行：[  12.34s]  71.4fps   992  992 ...  fl=0x00
  所以新老固件都能用；机器行频率更高（默认 20 Hz），曲线更顺滑。

用法：
    python sbus_monitor.py                     # 图形界面，手动选串口
    python sbus_monitor.py --port COM7         # 直接连 COM7
    python sbus_monitor.py --list-ports        # 只列出串口
    python sbus_monitor.py --replay demo_sbus.txt   # 离线回放（没有硬件时看效果）

依赖：Python 3.8+、tkinter（Python 自带）、pyserial（画 CSV/截图时还需要 Pillow）
"""

import argparse
import csv
import os
import queue
import re
import sys
import threading
import time
from collections import deque

try:
    import tkinter as tk
    from tkinter import ttk, messagebox, font as tkfont
except ImportError:  # pragma: no cover
    sys.stderr.write("这个程序需要 tkinter（Windows 的 python.org 安装包自带）。\n")
    raise

try:
    import serial
    from serial.tools import list_ports
except ImportError:  # pragma: no cover
    serial = None
    list_ports = None


# ===========================================================================
# 常量 / 配色
# ===========================================================================
RAW_MIN, RAW_MID, RAW_MAX = 172, 992, 1811
DEFAULT_CH = 10

BG        = "#0d1117"     # 窗口底色
PANEL     = "#161b22"     # 面板
PANEL2    = "#1c2430"     # 输入框/条形槽
GRID      = "#233041"     # 网格
TEXT      = "#e6edf3"
MUTED     = "#8b98a9"
ACCENT    = "#35d07f"     # 正常/连接
WARN      = "#ffb703"
ERR       = "#ef476f"
CENTER    = "#4b5b70"

# 每个通道一个颜色（曲线和条形图共用，方便对应）
PALETTE = ["#4cc9f0", "#f72585", "#ffd166", "#06d6a0", "#c77dff",
           "#ff9f1c", "#90be6d", "#f94144", "#5aa9e6", "#d4a373"]

# ===========================================================================
# 解析
# ===========================================================================
_RE_MACHINE = re.compile(r"^\$SBUS,(\d+),(.*)$")
_RE_HUMAN = re.compile(
    r"^\[\s*\d+\.\d+s\]\s+(?:[\d.]+fps|--\.-fps)\s+(.*?)\s+fl=0x([0-9A-Fa-f]{2})\s*$")
_RE_UART = re.compile(r"uart_err=(\d+)\s+\(PE=(\d+)\s+FE=(\d+)\s+NE=(\d+)\s+ORE=(\d+)\)")
_RE_FRAME = re.compile(r"rx_bytes=(\d+)\s+frames=(\d+)\s+bad_frames=(\d+)\s+resync_bytes=(\d+)")
_RE_IV = re.compile(r"avg=(\d+)us\s+\(([\d.]+)fps\)")
_RE_LOST = re.compile(r"interval\s+last=\d+us.*?\(([\d.]+)fps\)")


def parse_line(line):
    """把一行串口文本解析成 (kind, payload)。

    kind: 'sample' | 'stat' | 'event'
    """
    line = line.strip()
    if not line:
        return None

    m = _RE_MACHINE.match(line)
    if m:
        fields = m.group(2).split(",")
        if len(fields) < 2:
            return None
        try:
            chs = [int(x) for x in fields[:-1]]
            flags = int(fields[-1], 16)
        except ValueError:
            return None
        if not chs:
            return None
        return ("sample", {"t_dev": int(m.group(1)), "ch": chs, "flags": flags})

    if line.startswith("["):
        m = _RE_HUMAN.match(line)
        if m:
            try:
                chs = [int(x) for x in m.group(1).split()]
            except ValueError:
                return None
            if chs:
                return ("sample", {"t_dev": None, "ch": chs,
                                   "flags": int(m.group(2), 16)})

        if line.startswith("[STAT]"):
            stat = {}
            m = _RE_UART.search(line)
            if m:
                stat["uart_err"] = int(m.group(1))
                stat["pe"] = int(m.group(2))
                stat["fe"] = int(m.group(3))
                stat["ne"] = int(m.group(4))
                stat["ore"] = int(m.group(5))
            m = _RE_FRAME.search(line)
            if m:
                stat["rx_bytes"] = int(m.group(1))
                stat["frames"] = int(m.group(2))
                stat["bad_frames"] = int(m.group(3))
                stat["resync"] = int(m.group(4))
            m = _RE_IV.search(line)
            if m:
                stat["fps"] = float(m.group(2))
            if stat:
                return ("stat", stat)
            return None

        if line.startswith("[OK"):
            return ("event", "ok")
        if line.startswith("[LOST"):
            return ("event", "lost")
        if line.startswith("[NO-SIG]"):
            return ("event", "nosig")
        return None

    return None


# ===========================================================================
# 数据源：串口 / 回放（都在后台线程里跑，只往 queue 里塞原始行）
# ===========================================================================
class LineSource(object):
    def __init__(self, q):
        self.q = q
        self._stop = threading.Event()
        self.thread = None
        self.error = None

    def start(self):
        self.thread = threading.Thread(target=self._run, daemon=True)
        self.thread.start()

    def stop(self):
        self._stop.set()
        if self.thread is not None:
            self.thread.join(timeout=1.0)

    def _run(self):
        raise NotImplementedError


class SerialSource(LineSource):
    def __init__(self, q, port, baud):
        super().__init__(q)
        self.port = port
        self.baud = baud
        self.ser = None

    def _run(self):
        try:
            self.ser = serial.Serial(self.port, self.baud, timeout=0.05)
        except Exception as exc:          # 串口被占用/拔掉
            self.error = str(exc)
            self.q.put(("__error__", str(exc)))
            return

        buf = b""
        try:
            while not self._stop.is_set():
                try:
                    chunk = self.ser.read(512)
                except Exception as exc:
                    self.error = str(exc)
                    self.q.put(("__error__", str(exc)))
                    break
                if not chunk:
                    continue
                buf += chunk
                if len(buf) > 65536:      # 防御：没有换行的垃圾数据
                    buf = buf[-4096:]
                while b"\n" in buf:
                    raw, buf = buf.split(b"\n", 1)
                    line = raw.decode("ascii", "replace").replace("\r", "")
                    if line:
                        self.q.put(("__line__", line))
        finally:
            try:
                if self.ser is not None:
                    self.ser.close()
            except Exception:
                pass


class ReplaySource(LineSource):
    """离线回放：按文件里 tick 的间隔发机器行，方便没有硬件时看界面。"""

    def __init__(self, q, path, speed=3.0):
        super().__init__(q)
        self.path = path
        self.speed = max(0.1, speed)

    def _run(self):
        try:
            with open(self.path, "r", encoding="utf-8", errors="replace") as fp:
                lines = [ln.rstrip("\r\n") for ln in fp if ln.strip()]
        except OSError as exc:
            self.q.put(("__error__", str(exc)))
            return

        if not lines:
            self.q.put(("__error__", "回放文件是空的"))
            return

        prev_t = None
        for line in lines:
            if self._stop.is_set():
                break
            parsed = parse_line(line)
            self.q.put(("__line__", line))
            if parsed and parsed[0] == "sample" and parsed[1]["t_dev"] is not None:
                t = parsed[1]["t_dev"]
                if prev_t is not None:
                    dt = (t - prev_t) / 1000.0 / self.speed
                    if 0.001 < dt < 1.0:
                        time.sleep(dt)
                prev_t = t
            else:
                time.sleep(0.002)


# ===========================================================================
# 主界面
# ===========================================================================
class SbusMonitor(tk.Tk):
    def __init__(self, args):
        super().__init__()

        self.args = args
        self._q = queue.Queue()
        self.source = None
        self.connected = False
        self.conn_label = "未连接"

        self.samples = deque(maxlen=6000)
        self.ch_count = DEFAULT_CH
        self.latest = None
        self.range_min = [RAW_MAX] * 16
        self.range_max = [RAW_MIN] * 16
        self._last_machine_t = 0.0     # 最近一次收到机器行的时间（用于去重）

        self.stat = {"fps": None, "uart_err": 0, "pe": 0, "fe": 0, "ne": 0,
                     "ore": 0, "frames": 0, "bad_frames": 0, "rx_bytes": 0}
        self.sample_times = deque(maxlen=200)
        self.last_event = ""
        self.last_raw_line = ""

        self.paused = False
        self._csv_file = None
        self._csv_writer = None
        self._csv_path = ""
        self._csv_t0 = 0.0

        self._shot_done = False
        self._frame_count = 0

        self.title("SBUS 遥控器监视器 · DM-MC02")
        self.geometry("%dx%d" % (args.width, args.height))
        self.minsize(960, 640)
        self.configure(bg=BG)

        if args.screenshot:
            # 截图模式：置顶并抢焦点，免得拍到别的窗口
            try:
                self.attributes("-topmost", True)
                self.lift()
            except tk.TclError:
                pass

        self._init_fonts()
        self._init_style()
        self._build_ui()
        self._refresh_ports()

        self.protocol("WM_DELETE_WINDOW", self._on_close)
        self.bind("<space>", lambda e: self._flip_pause())
        self.bind("<Escape>", lambda e: self._on_close())

        self.after(120, self._boot_action)
        self.after(33, self._tick)

    # ------------------------------------------------------------------ UI --
    def _init_fonts(self):
        fams = set(tkfont.families())
        ui = "Microsoft YaHei UI"
        if ui not in fams:
            ui = "Microsoft YaHei" if "Microsoft YaHei" in fams else (
                "Segoe UI" if "Segoe UI" in fams else "TkDefaultFont")
        mono = "Consolas" if "Consolas" in fams else "Courier New"
        self.f_ui = (ui, 9)
        self.f_ui_b = (ui, 10, "bold")
        self.mono = (mono, 10)
        self.mono_b = (mono, 11, "bold")
        self.mono_s = (mono, 8)
        self.f_small = (ui, 8)

    def _init_style(self):
        st = ttk.Style(self)
        try:
            st.theme_use("clam")
        except tk.TclError:
            pass
        st.configure("TCombobox", fieldbackground=PANEL2, background=PANEL2,
                     foreground=TEXT, arrowcolor=TEXT, bordercolor=GRID,
                     lightcolor=PANEL2, darkcolor=PANEL2)
        st.map("TCombobox", fieldbackground=[("readonly", PANEL2)],
               foreground=[("readonly", TEXT)])
        self.option_add("*TCombobox*Listbox.background", PANEL2)
        self.option_add("*TCombobox*Listbox.foreground", TEXT)
        self.option_add("*TCombobox*Listbox.selectBackground", ACCENT)
        self.option_add("*TCombobox*Listbox.selectForeground", "#0d1117")

    def _btn(self, parent, text, cmd, width=7, bg=PANEL2, fg=TEXT):
        return tk.Button(parent, text=text, command=cmd, bg=bg, fg=fg,
                         activebackground=GRID, activeforeground=TEXT,
                         relief="flat", bd=0, width=width, font=self.f_ui,
                         cursor="hand2", padx=6, pady=3)

    def _build_ui(self):
        # ---------------- 顶部工具栏 ----------------
        bar = tk.Frame(self, bg=PANEL, height=46)
        bar.pack(side="top", fill="x")
        bar.pack_propagate(False)

        tk.Label(bar, text="串口", bg=PANEL, fg=MUTED, font=self.f_ui).pack(
            side="left", padx=(12, 4))

        self.port_var = tk.StringVar()
        self.port_box = ttk.Combobox(bar, textvariable=self.port_var, width=30,
                                     state="readonly", font=self.f_ui)
        self.port_box.pack(side="left", padx=2, pady=8)

        self._btn(bar, "刷新", self._refresh_ports, width=5).pack(side="left", padx=4)

        self.conn_btn = self._btn(bar, "连接", self._toggle_connect, width=6,
                                  bg=ACCENT, fg="#08110c")
        self.conn_btn.pack(side="left", padx=4)

        tk.Label(bar, text="115200 8N1", bg=PANEL, fg=MUTED, font=self.f_small).pack(
            side="left", padx=(6, 12))

        self.pause_var = tk.BooleanVar(value=False)
        tk.Checkbutton(bar, text="暂停", variable=self.pause_var,
                       command=self._on_pause_check, bg=PANEL, fg=TEXT,
                       selectcolor=PANEL2, activebackground=PANEL,
                       activeforeground=TEXT, font=self.f_ui,
                       highlightthickness=0, bd=0).pack(side="left", padx=(0, 10))

        self.csv_btn = self._btn(bar, "存 CSV", self._toggle_csv, width=7)
        self.csv_btn.pack(side="left", padx=4)
        self._btn(bar, "重置极值", self._reset_range, width=8).pack(side="left", padx=4)

        # 右侧状态
        self.dot = tk.Canvas(bar, width=12, height=12, bg=PANEL, highlightthickness=0)
        self.dot.pack(side="right", padx=(4, 10))
        self._dot_id = self.dot.create_oval(2, 2, 10, 10, fill=MUTED, outline="")
        self.state_lbl = tk.Label(bar, text="未连接", bg=PANEL, fg=MUTED, font=self.f_ui)
        self.state_lbl.pack(side="right", padx=4)

        # ---------------- 主体 ----------------
        body = tk.Frame(self, bg=BG)
        body.pack(side="top", fill="both", expand=True, padx=8, pady=(6, 4))
        body.columnconfigure(0, minsize=560, weight=0)
        body.columnconfigure(1, weight=1)
        body.rowconfigure(0, weight=1)

        # 左：通道条 + 摇杆
        left = tk.Frame(body, bg=PANEL, highlightthickness=1,
                        highlightbackground=GRID)
        left.grid(row=0, column=0, sticky="nsew", padx=(0, 6))
        left.rowconfigure(0, weight=1)
        left.columnconfigure(0, weight=1)

        self.bars_canvas = tk.Canvas(left, bg=PANEL, highlightthickness=0)
        self.bars_canvas.grid(row=0, column=0, sticky="nsew")

        self.gimbal_canvas = tk.Canvas(left, bg=PANEL, highlightthickness=0,
                                       height=196)
        self.gimbal_canvas.grid(row=1, column=0, sticky="ew")

        # 右：曲线
        right = tk.Frame(body, bg=PANEL, highlightthickness=1,
                         highlightbackground=GRID)
        right.grid(row=0, column=1, sticky="nsew")
        right.rowconfigure(1, weight=1)
        right.columnconfigure(0, weight=1)

        head = tk.Frame(right, bg=PANEL, height=30)
        head.grid(row=0, column=0, sticky="ew")
        head.pack_propagate(False)
        tk.Label(head, text="曲线", bg=PANEL, fg=TEXT, font=self.f_ui_b).pack(
            side="left", padx=(10, 8))

        self.chk_frame = tk.Frame(head, bg=PANEL)
        self.chk_frame.pack(side="left")
        self.chk_vars = []
        for i in range(DEFAULT_CH):
            var = tk.BooleanVar(value=(i < 4))     # 默认看前 4 个通道
            chk = tk.Checkbutton(self.chk_frame, text="CH%02d" % (i + 1),
                                 variable=var, bg=PANEL,
                                 fg=PALETTE[i % len(PALETTE)],
                                 selectcolor=PANEL2, activebackground=PANEL,
                                 activeforeground=PALETTE[i % len(PALETTE)],
                                 font=self.f_small, bd=0, highlightthickness=0,
                                 command=self._redraw)
            chk.pack(side="left", padx=1)
            self.chk_vars.append((var, chk))

        self.autoy_var = tk.BooleanVar(value=False)
        tk.Checkbutton(head, text="自适应Y", variable=self.autoy_var,
                       bg=PANEL, fg=MUTED, selectcolor=PANEL2, bd=0,
                       highlightthickness=0, font=self.f_small,
                       activebackground=PANEL, command=self._redraw).pack(
            side="right", padx=(4, 10))

        self.plot_canvas = tk.Canvas(right, bg=PANEL, highlightthickness=0)
        self.plot_canvas.grid(row=1, column=0, sticky="nsew")

        # ---------------- 底部状态栏 ----------------
        bottom = tk.Frame(self, bg=PANEL, height=26)
        bottom.pack(side="bottom", fill="x")
        bottom.pack_propagate(False)
        self.status_lbl = tk.Label(bottom, text="", bg=PANEL, fg=MUTED,
                                   font=self.f_small, anchor="w")
        self.status_lbl.pack(side="left", padx=10)
        self.hint_lbl = tk.Label(bottom, text="空格=暂停  R=重置极值  Esc=退出",
                                 bg=PANEL, fg=MUTED, font=self.f_small)
        self.hint_lbl.pack(side="right", padx=10)

        self.bind("<r>", lambda e: self._reset_range())
        self.bind("<R>", lambda e: self._reset_range())

        for c in (self.bars_canvas, self.plot_canvas, self.gimbal_canvas):
            c.bind("<Configure>", lambda e: self._redraw())

    # ------------------------------------------------------------- 连接管理 --
    def _refresh_ports(self):
        ports = []
        if list_ports is not None:
            for p in list_ports.comports():
                desc = (p.description or "").strip()
                # 很多驱动把 "(COM3)" 塞在描述里，别重复显示两遍
                desc = re.sub(r"\(\s*%s\s*\)\s*$" % re.escape(p.device), "", desc).strip()
                ports.append("%s  %s" % (p.device, desc) if desc else p.device)
        if not ports:
            ports = ["(没有找到串口)"]
        self.port_box["values"] = ports

        cur = self.port_var.get()
        if cur not in ports:
            # 优先选带 USB 字样的，其次第一个
            pick = None
            for p in ports:
                low = p.lower()
                if "usb" in low or "ch340" in low or "cp210" in low or "ft23" in low:
                    pick = p
                    break
            self.port_var.set(pick or ports[0])

        if self.args.port:
            for p in ports:
                if p.upper().startswith(self.args.port.upper()):
                    self.port_var.set(p)

    def _boot_action(self):
        if self.args.csv:
            self._toggle_csv()
        if self.args.replay:
            self._start_replay()
        elif self.args.port:
            self._connect()

    def _toggle_connect(self):
        if self.connected:
            self._disconnect()
        else:
            self._connect()

    def _connect(self):
        if serial is None:
            messagebox.showerror("缺少 pyserial",
                                 "没有安装 pyserial。\n\n在本机执行：\n"
                                 "python -m pip install pyserial "
                                 "--index-url https://pypi.org/simple/")
            return
        port = self.port_var.get().split()[0] if self.port_var.get() else ""
        if not port or port.startswith("("):
            messagebox.showwarning("没有串口", "请先插上 USB-TTL，再点『刷新』。")
            return

        self._disconnect(silent=True)
        src = SerialSource(self._q, port, self.args.baud)
        src.start()
        self.source = src
        self.connected = True
        self.conn_label = port
        self.conn_btn.configure(text="断开", bg=ERR, fg="#1a060a")
        self.last_event = "connected"
        self._set_state("已连接 %s，等待数据…" % port, WARN)

    def _disconnect(self, silent=False):
        if self.source is not None:
            self.source.stop()
            self.source = None
        self.connected = False
        self.conn_btn.configure(text="连接", bg=ACCENT, fg="#08110c")
        if not silent:
            self._set_state("未连接", MUTED)

    def _start_replay(self):
        path = self.args.replay
        self._disconnect(silent=True)
        src = ReplaySource(self._q, path, self.args.replay_speed)
        src.start()
        self.source = src
        self.connected = True
        self.conn_label = "回放"
        self.conn_btn.configure(text="断开", bg=ERR, fg="#1a060a")
        self._set_state("回放：%s" % os.path.basename(path), WARN)

    # --------------------------------------------------------------- 数据 --
    def _tick(self):
        self._drain()
        if not self.paused:
            self._redraw()
        self._update_status()
        self._frame_count += 1

        if (self.args.screenshot and not self._shot_done
                and self._frame_count >= max(3, self.args.shot_frames)):
            self._shot_done = True
            self.after(350, self._save_screenshot)

        self.after(33, self._tick)

    def _drain(self):
        now = time.monotonic()
        n = 0
        while n < 4000:
            try:
                kind, payload = self._q.get_nowait()
            except queue.Empty:
                break
            n += 1

            if kind == "__error__":
                self._set_state("串口错误：%s" % payload, ERR)
                self._disconnect(silent=True)
                continue
            if kind != "__line__":
                continue

            line = payload
            self.last_raw_line = line
            parsed = parse_line(line)
            if not parsed:
                continue
            pkind, data = parsed

            if pkind == "sample":
                chs = data["ch"]
                # 固件同时输出机器行(20Hz)和人类可读行(10Hz)，两者是同一份数据。
                # 只要机器行还在来，就忽略人类行，避免曲线/CSV/采样率重复计数。
                if data["t_dev"] is not None:
                    self._last_machine_t = now
                elif (now - self._last_machine_t) < 1.0:
                    continue
                if len(chs) > 0:
                    if self.latest is None or len(chs) != len(self.latest["ch"]):
                        self._set_ch_count(min(16, len(chs)))
                    self.latest = {"t": now, "ch": chs, "flags": data["flags"],
                                   "t_dev": data["t_dev"]}
                    self.samples.append((now, chs))
                    self.sample_times.append(now)
                    for i, v in enumerate(chs):
                        if i < 16:
                            if v < self.range_min[i]:
                                self.range_min[i] = v
                            if v > self.range_max[i]:
                                self.range_max[i] = v
                    self._csv_write(now, chs, data["flags"])
                    if self.last_event != "ok":
                        self.last_event = "ok"
                        self._set_state("接收中（%s）" % self.conn_label, ACCENT)

            elif pkind == "stat":
                self.stat.update(data)

            elif pkind == "event":
                self.last_event = data
                if data == "lost":
                    self._set_state("信号丢失（接收机没数据了）", ERR)
                elif data == "nosig":
                    self._set_state("没有信号：查接收机 5V / 对频 / SBUS 接线", WARN)

    def _set_ch_count(self, n):
        n = max(1, min(16, n))
        if n == self.ch_count:
            return
        self.ch_count = n
        # 重建通道勾选框
        for child in list(self.chk_frame.children.values()):
            child.destroy()
        self.chk_vars = []
        for i in range(n):
            var = tk.BooleanVar(value=(i < 4))
            chk = tk.Checkbutton(self.chk_frame, text="CH%02d" % (i + 1),
                                 variable=var, bg=PANEL,
                                 fg=PALETTE[i % len(PALETTE)],
                                 selectcolor=PANEL2, activebackground=PANEL,
                                 activeforeground=PALETTE[i % len(PALETTE)],
                                 font=self.f_small, bd=0, highlightthickness=0,
                                 command=self._redraw)
            chk.pack(side="left", padx=1)
            self.chk_vars.append((var, chk))

    # --------------------------------------------------------------- 状态 --
    def _set_state(self, text, color):
        self.state_lbl.configure(text=text, fg=color)
        self.dot.itemconfigure(self._dot_id, fill=color)

    def _update_status(self):
        now = time.monotonic()
        parts = []

        if self.latest is None:
            parts.append("等待数据")
        elif now - self.latest["t"] > 0.6:
            parts.append("超过 0.6s 没收到数据")
        else:
            parts.append("数据正常")

        # 采样率（上位机收到样本的频率）
        while self.sample_times and now - self.sample_times[0] > 1.0:
            self.sample_times.popleft()
        rate = len(self.sample_times)
        parts.append("上位机采样 %d/s" % rate)

        if self.stat.get("fps"):
            parts.append("遥控帧率 %.1f Hz" % self.stat["fps"])

        parts.append("帧 %d（坏帧 %d）" % (self.stat.get("frames", 0),
                                          self.stat.get("bad_frames", 0)))

        if self.stat.get("uart_err"):
            parts.append("UART 错误 %d (PE%d FE%d NE%d ORE%d)" % (
                self.stat["uart_err"], self.stat.get("pe", 0), self.stat.get("fe", 0),
                self.stat.get("ne", 0), self.stat.get("ore", 0)))

        if self.latest is not None and (self.latest["flags"] & 0x0C):
            parts.append("⚠ 掉帧/失控保护 0x%02X" % self.latest["flags"])

        if self._csv_writer is not None:
            parts.append("CSV 记录中")

        if self.paused:
            parts.append("已暂停")

        self.status_lbl.configure(text="   |   ".join(parts))

    def _on_pause_check(self):
        self.paused = bool(self.pause_var.get())

    def _flip_pause(self):
        self.pause_var.set(not self.pause_var.get())
        self.paused = bool(self.pause_var.get())

    def _reset_range(self):
        self.range_min = [RAW_MAX] * 16
        self.range_max = [RAW_MIN] * 16
        self._redraw()

    # --------------------------------------------------------------- 绘图 --
    def _redraw(self):
        self._draw_bars()
        self._draw_gimbals()
        self._draw_plot()

    def _draw_bars(self):
        c = self.bars_canvas
        w = c.winfo_width()
        h = c.winfo_height()
        if w < 50 or h < 50:
            return
        c.delete("all")

        n = self.ch_count
        top = 26
        row_h = max(26, min(42, (h - top - 6) // max(1, n)))

        c.create_text(10, 10, text="通道", anchor="w", fill=MUTED, font=self.f_small)
        c.create_text(w - 10, 10, text="右端 = 行程 %d~%d，中间 = 中位 %d"
                      % (RAW_MIN, RAW_MAX, RAW_MID), anchor="e",
                      fill=MUTED, font=self.f_small)

        x0, bar_w = 62, max(120, int(w * 0.42))
        x1 = x0 + bar_w
        tx = x1 + 14

        chs = self.latest["ch"] if self.latest else []
        fresh = (self.latest is not None
                 and (time.monotonic() - self.latest["t"]) < 0.6)

        for i in range(n):
            y = top + i * row_h
            cy = y + row_h // 2
            color = PALETTE[i % len(PALETTE)]

            val = chs[i] if i < len(chs) else None

            # 通道名
            c.create_text(10, cy, text="CH%02d" % (i + 1), anchor="w",
                          fill=color if fresh else MUTED, font=self.mono_b)
            # 超出范围时提示（比如 172 以下/1811 以上，有些接收机会这样）
            c.create_rectangle(x0, cy - 9, x1, cy + 9, fill=PANEL2, outline="")
            # 中位刻度
            xc = (x0 + x1) / 2.0
            c.create_line(xc, cy - 12, xc, cy + 12, fill=CENTER)

            if val is None:
                c.create_text(x0 + 6, cy, text="—", anchor="w", fill=MUTED,
                              font=self.mono)
                continue

            # 越界钳位，但把真实值显示出来
            v = max(RAW_MIN, min(RAW_MAX, val))
            xv = x0 + (v - RAW_MIN) * (x1 - x0) / float(RAW_MAX - RAW_MIN)
            if xv >= xc:
                c.create_rectangle(xc, cy - 9, max(xv, xc + 1), cy + 9,
                                   fill=color, outline="")
            else:
                c.create_rectangle(min(xv, xc - 1), cy - 9, xc, cy + 9,
                                   fill=color, outline="")

            us = 1000 + int((v - RAW_MIN) * 1000 / float(RAW_MAX - RAW_MIN))
            if val >= RAW_MID:
                pct = int((val - RAW_MID) * 100 / float(RAW_MAX - RAW_MID))
            else:
                pct = -int((RAW_MID - val) * 100 / float(RAW_MID - RAW_MIN))

            c.create_text(tx, cy, text="%4d" % val, anchor="w",
                          fill=TEXT if fresh else MUTED, font=self.mono_b)
            c.create_text(tx + 52, cy, text="%4dus" % us, anchor="w",
                          fill=MUTED, font=self.mono)
            c.create_text(tx + 112, cy, text="%+4d%%" % pct, anchor="w",
                          fill=(ACCENT if abs(pct) > 3 else MUTED), font=self.mono)
            mn, mx = self.range_min[i], self.range_max[i]
            if mn <= mx:
                c.create_text(w - 10, cy, text="%d~%d" % (mn, mx), anchor="e",
                              fill=MUTED, font=self.mono_s)

    def _draw_gimbals(self):
        c = self.gimbal_canvas
        w = c.winfo_width()
        h = c.winfo_height()
        if w < 100 or h < 60:
            return
        c.delete("all")

        chs = self.latest["ch"] if self.latest else []
        c.create_text(10, 8, text="摇杆（Mode 2：左=方向/油门，右=副翼/升降）",
                      anchor="w", fill=MUTED, font=self.f_small)

        size = max(90, min(150, h - 52))
        gap = 40
        x_start = max(14, (w - (size * 2 + gap)) // 2)
        y0 = 22

        def draw_one(x, title, ix, iy):
            c.create_rectangle(x, y0, x + size, y0 + size, outline=GRID,
                               width=1, fill="#10161d")
            c.create_line(x + size / 2, y0 + 6, x + size / 2, y0 + size - 6,
                          fill=GRID)
            c.create_line(x + 6, y0 + size / 2, x + size - 6, y0 + size / 2,
                          fill=GRID)
            c.create_oval(x + size / 2 - 2.5, y0 + size / 2 - 2.5,
                          x + size / 2 + 2.5, y0 + size / 2 + 2.5,
                          outline=CENTER, fill="")

            if ix >= len(chs) or iy >= len(chs):
                c.create_text(x + size / 2, y0 + size / 2, text="—",
                              fill=MUTED, font=self.mono)
                c.create_text(x + size / 2, y0 + size + 10, text=title,
                              fill=MUTED, font=self.f_small, anchor="n")
                return

            vx = max(RAW_MIN, min(RAW_MAX, chs[ix]))
            vy = max(RAW_MIN, min(RAW_MAX, chs[iy]))
            px = x + 8 + (vx - RAW_MIN) * (size - 16) / float(RAW_MAX - RAW_MIN)
            py = y0 + size - 8 - ((vy - RAW_MIN) / float(RAW_MAX - RAW_MIN)) * (size - 16)

            # 从中心到当前点画一条指示线，方便看出偏移方向
            c.create_line(x + size / 2, y0 + size / 2, px, py, fill=GRID, width=2)
            c.create_oval(px - 7, py - 7, px + 7, py + 7,
                          outline=PALETTE[ix % len(PALETTE)], width=2,
                          fill=PALETTE[ix % len(PALETTE)])
            c.create_text(x + 4, y0 + size - 3, text="%d" % vx, anchor="sw",
                          fill=MUTED, font=self.mono_s)
            c.create_text(x + size - 4, y0 + 3, text="%d" % vy, anchor="ne",
                          fill=MUTED, font=self.mono_s)
            c.create_text(x + size / 2, y0 + size + 8, text=title,
                          fill=MUTED, font=self.f_small, anchor="n")

        draw_one(x_start, "左摇杆  CH4 / CH3", 3, 2)
        draw_one(x_start + size + gap, "右摇杆  CH1 / CH2", 0, 1)

    def _draw_plot(self):
        c = self.plot_canvas
        w = c.winfo_width()
        h = c.winfo_height()
        if w < 80 or h < 80:
            return
        c.delete("all")

        pad_l, pad_r, pad_t, pad_b = 52, 14, 26, 22
        x0, x1 = pad_l, w - pad_r
        y0, y1 = pad_t, h - pad_b
        span = max(2.0, self.args.window)

        now = time.monotonic()
        t_end = now
        t_start = t_end - span

        # ---- Y 轴范围 ----
        if self.autoy_var.get() and self.samples:
            vals = [v for (t, chs) in self.samples if t >= t_start
                    for v in chs[:self.ch_count]]
            if vals:
                lo = max(0, min(vals) - 30)
                hi = min(2047, max(vals) + 30)
            else:
                lo, hi = RAW_MIN, RAW_MAX
        else:
            lo, hi = RAW_MIN, RAW_MAX
        if hi - lo < 20:
            hi = lo + 20

        def ymap(v):
            return y1 - (v - lo) * (y1 - y0) / float(hi - lo)

        # ---- 网格 ----
        for i in range(5):
            gy = y0 + i * (y1 - y0) / 4.0
            c.create_line(x0, gy, x1, gy, fill=GRID, dash=(1, 3))
            val = hi - i * (hi - lo) / 4.0
            # 中位附近不重复标数字（下面会单独标 "mid 992"）
            if abs(val - RAW_MID) > (hi - lo) / 12.0:
                c.create_text(x0 - 6, gy, text="%d" % int(val), anchor="e",
                              fill=MUTED, font=self.mono_s)
        # 中位线 / 行程线
        for val, col in ((RAW_MID, CENTER), (RAW_MIN, GRID), (RAW_MAX, GRID)):
            if lo <= val <= hi:
                gy = ymap(val)
                c.create_line(x0, gy, x1, gy, fill=col,
                              dash=(4, 3) if val == RAW_MID else (1, 4))

        # ---- X 轴 ----
        secs = int(span)
        step = 1 if span <= 10 else 2
        for s in range(0, secs + 1, step):
            gx = x1 - s * (x1 - x0) / span
            if gx < x0:
                break
            c.create_line(gx, y0, gx, y1, fill=GRID, dash=(1, 3))
            c.create_text(gx, y1 + 10, text=("-%ds" % s) if s else "现在",
                          fill=MUTED, font=self.mono_s)

        # ---- 曲线 ----
        selected = [i for i, (v, _) in enumerate(self.chk_vars) if v.get()]
        if not self.samples:
            c.create_text((x0 + x1) / 2, (y0 + y1) / 2,
                          text="等待数据…（点『连接』或检查接收机）",
                          fill=MUTED, font=self.f_ui)
            return

        for idx in selected:
            if idx >= self.ch_count:
                continue
            color = PALETTE[idx % len(PALETTE)]
            pts = []
            prev_t = None
            stride = max(1, len(self.samples) // 900)
            for k, (t, chs) in enumerate(self.samples):
                if t < t_start:
                    continue
                if k % stride and prev_t is not None:
                    continue
                if idx >= len(chs):
                    continue
                if prev_t is not None and (t - prev_t) > 0.35:
                    if len(pts) >= 4:
                        c.create_line(pts, fill=color, width=2, smooth=False)
                    pts = []
                gx = x1 - (t_end - t) * (x1 - x0) / span
                gy = ymap(max(lo, min(hi, chs[idx])))
                pts.extend((gx, gy))
                prev_t = t
            if len(pts) >= 4:
                c.create_line(pts, fill=color, width=2, smooth=False)

        # ---- 图例（右上角，带当前值；先铺一块底色，免得和曲线糊在一起） ----
        lx = x1 - 8
        ly = y0 + 4
        chs = self.latest["ch"] if self.latest else []
        vis = [i for i in selected if i < self.ch_count]
        if vis:
            bh = 15 * len(vis) + 8
            c.create_rectangle(x1 - 92, y0 + 1, x1 - 2, y0 + 1 + bh,
                               fill=PANEL, outline=GRID)
        for idx in reversed(vis):
            color = PALETTE[idx % len(PALETTE)]
            val = chs[idx] if idx < len(chs) else None
            text = "CH%02d %s" % (idx + 1, ("%4d" % val) if val is not None else "----")
            c.create_text(lx, ly, text=text, anchor="ne", fill=color,
                          font=self.mono)
            ly += 15

        # 最后画中位标注，避免被曲线压住
        if lo <= RAW_MID <= hi:
            c.create_text(x1 - 6, ymap(RAW_MID) - 7, text="mid %d" % RAW_MID,
                          anchor="e", fill=MUTED, font=self.mono_s)

    # --------------------------------------------------------------- CSV --
    def _toggle_csv(self):
        if self._csv_writer is not None:
            self._close_csv()
            return
        base = os.path.dirname(os.path.abspath(__file__))
        logdir = os.path.join(base, "logs")
        try:
            os.makedirs(logdir, exist_ok=True)
            path = os.path.join(logdir, time.strftime("sbus_%Y%m%d-%H%M%S.csv"))
            fp = open(path, "w", newline="", encoding="utf-8")
        except OSError as exc:
            messagebox.showerror("无法创建 CSV", str(exc))
            return
        self._csv_file = fp
        self._csv_writer = csv.writer(fp)
        self._csv_path = path
        self._csv_t0 = time.monotonic()
        self._csv_writer.writerow(["t_ms"] + ["CH%02d" % (i + 1) for i in range(self.ch_count)]
                                  + ["flags_hex"])
        self.csv_btn.configure(text="停止记录", bg=WARN, fg="#1a1200")

    def _csv_write(self, t, chs, flags):
        if self._csv_writer is None:
            return
        # t_ms 是"从开始记录算起"的毫秒数，方便直接拿去画图
        self._csv_writer.writerow([int((t - self._csv_t0) * 1000)] + list(chs)
                                  + ["%02X" % flags])

    def _close_csv(self):
        if self._csv_file is not None:
            try:
                self._csv_file.close()
            except Exception:
                pass
        self._csv_file = None
        self._csv_writer = None
        self.csv_btn.configure(text="存 CSV", bg=PANEL2, fg=TEXT)

    # ------------------------------------------------------------ 截图模式 --
    def _save_screenshot(self):
        path = self.args.screenshot
        try:
            from PIL import ImageGrab
            try:
                self.lift()
                self.attributes("-topmost", True)
            except tk.TclError:
                pass
            self.update_idletasks()
            self.update()
            x, y = self.winfo_rootx(), self.winfo_rooty()
            w, h = self.winfo_width(), self.winfo_height()
            img = ImageGrab.grab(bbox=(x, y, x + w, y + h))
            img.save(path)
            print("screenshot saved:", path)
        except Exception as exc:
            print("screenshot failed:", exc, file=sys.stderr)
        self.after(100, self._on_close)

    # ---------------------------------------------------------------- 退出 --
    def _on_close(self):
        try:
            self._close_csv()
        except Exception:
            pass
        if self.source is not None:
            self.source.stop()
        self.destroy()


# ===========================================================================
def main(argv=None):
    ap = argparse.ArgumentParser(
        description="SBUS 遥控器可视化监视器（配合 03-固件工程/SBUS_RC_Test）")
    ap.add_argument("--port", help="串口号，例如 COM7")
    ap.add_argument("--baud", type=int, default=115200, help="波特率，默认 115200")
    ap.add_argument("--list-ports", action="store_true", help="只列出串口后退出")
    ap.add_argument("--replay", help="回放文本文件（没有硬件时看界面用）")
    ap.add_argument("--replay-speed", type=float, default=3.0,
                    help="回放倍速，默认 3")
    ap.add_argument("--csv", action="store_true",
                    help="启动就开始把数据记进 tools/logs/*.csv")
    ap.add_argument("--window", type=float, default=8.0, help="曲线时间窗（秒），默认 8")
    ap.add_argument("--width", type=int, default=1180)
    ap.add_argument("--height", type=int, default=780)
    ap.add_argument("--screenshot", help="截图保存路径（调试/文档用）")
    ap.add_argument("--shot-frames", type=int, default=60,
                    help="截图前先跑多少个界面帧，默认 60")
    args = ap.parse_args(argv)

    if args.list_ports:
        if list_ports is None:
            print("没有安装 pyserial")
            return 1
        for p in list_ports.comports():
            print("%-8s %s" % (p.device, p.description))
        return 0

    # Windows 高 DPI 下文字更清晰
    try:
        import ctypes
        ctypes.windll.shcore.SetProcessDpiAwareness(1)
    except Exception:
        pass

    app = SbusMonitor(args)
    app.mainloop()
    return 0


if __name__ == "__main__":
    sys.exit(main())
