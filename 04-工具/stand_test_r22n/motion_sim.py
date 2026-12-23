r"""MuJoCo motion-envelope sweep for the Full_Function_Demo firmware.

This script *reuses* the existing live controller in
``04-工具/wheel_sim/contact/interactive.py`` (Simulation: velocity_weight=0.95,
ACCEL=0.60 m/s^2, turn slew 2.2 rad/s^2, leg slew 0.07 m/s, guards=False) and
does not modify any existing simulator file.  It only drives the public
``target_v`` / ``target_w`` / ``target_length`` inputs (plus a small subclass
that records extra telemetry: yaw, heading reference, per-tick normal loads,
leg tracking errors and per-tick joint-stop timing).

The cases are meant to answer the questions for the RC motion command layer:

* Is 3.0 m/s straight driving / stopping feasible with the live gains?
* Which yaw-rate command is safe while cruising at 3.0 m/s?
* Is the 105..145 mm leg range safe, standing and at 3.0 m/s?  What about
  accelerating / braking / turning while at 105 mm?
* What does 1.5 rad/s at 3.0 m/s actually do, and when does it hard-fail?
* How do the firmware-style linear 0.6 m/s^2 ramp and the simulator's eased
  ramp compare?  (The simulator eases the last 0.45 m/s for targets > 2 m/s;
  the firmware ramp is a pure 0.6 m/s^2 ramp.  A straight 3.0 m/s case is
  therefore run both ways, using a target-boost trick that keeps the existing
  Simulation.step() ramp logic untouched.)

Run (from anywhere; the project venv already has MuJoCo 4.1 / numpy):

    .\04-工具\wheel_sim\.venv\Scripts\python.exe .\04-工具\stand_test\motion_sim.py --jobs 8

Useful options: --list, --filter <substring>, --jobs 1, --trace <substring>,
--out <dir>, --no-tables.  Results go to ``04-工具/stand_test/results/motion_sim``.

Metrics and pass criteria follow ``contact/verify_speed.py`` and the project
docs (docs/实时三维仿真.md) plus explicit heading/leg-tracking limits for the
new turn / leg cases.  See CRITERIA and the generated markdown/JSON.
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import platform
import sys
import time
from concurrent.futures import ProcessPoolExecutor
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
CONTACT = ROOT / "04-工具" / "wheel_sim" / "contact"
if str(CONTACT) not in sys.path:
    sys.path.insert(0, str(CONTACT))

from interactive import HEADER, SPEED_LIMIT, Simulation  # noqa: E402
from plant import (  # noqa: E402
    DT,
    JOINT,
    RPM,
    R,
    RATED,
    STOP_DEG,
    UNLOADED,
    WHEEL_CAP,
)

# --------------------------------------------------------------------------
# Controller / vehicle constants (read-only copies for reporting)
# --------------------------------------------------------------------------
ACCEL_CMD = 0.60            # interactive.ACCEL (m/s^2)
TURN_ACCEL = 2.2            # interactive.Simulation.step() turn slew (rad/s^2)
LEG_RATE = 0.07             # interactive.Simulation.step() leg slew (m/s)
BASE_LENGTH_MM = 120.0
HIP_LIMIT_NM = float(JOINT["output_limit_Nm"])      # 5.2 N*m
WHEEL_TORQUE_CAP_NM = float(WHEEL_CAP)              # 2.873 N*m
RPM_UNLOADED = float(UNLOADED[2] * RPM)             # 529.88 rpm
RPM_RATED = float(RATED[2] * RPM)                   # 481.16 rpm
# joint stop geometry (displayed hip angle window used by Simulation.margin)
STOP_LO, STOP_HI = float(STOP_DEG[0]), float(STOP_DEG[1])

# --------------------------------------------------------------------------
# Pass criteria (written to the summary JSON and the results document)
# --------------------------------------------------------------------------
CRITERIA = {
    # verify_speed.py / docs/实时三维仿真.md
    "cruise_speed_err_mps": 0.04,       # |mean v - target| in cruise windows (straight)
    "speed_err_all_windows_mps": 0.04,  # same limit during turn/leg/combo hold windows
    "peak_tilt_deg": 20.0,              # max(|leg|,|pitch|,|roll|), strict <
    "peak_hip_Nm": 5.2,                 # <= output limit
    "peak_wheel_rpm": RPM_UNLOADED,     # strict < no-load speed
    "unloaded_ms": 10.0,                # cumulative substeps with min(L,R normal)<0.1 N
    "no_joint_stops": True,             # StopMonitor.hits empty
    "no_body_contact": True,            # chassis / non-tire contact -> Simulation.error
    "stop_tail_v_mps": 0.04,            # |v| in last 0.5 s (matches verify_speed -250 ticks)
    # new for turn / leg cases
    "heading_steady_deg": 3.0,          # max |yaw - yawref| while holding turn
    "heading_transient_deg": 10.0,      # max |yaw - yawref| during turn entry/exit
    "yaw_rate_steady_err_rad_s": 0.02,  # |mean wz - mean command| in steady hold
    "heading_final_deg": 0.5,           # max |yaw - yawref| in last 1 s after stop
    "leg_avg_hold_err_mm": 1.0,         # |mean(left,right) - target| in hold windows
    "leg_each_transient_err_mm": 8.0,   # max single-leg |l - target| anywhere (bench limit)
}
REPORT_ONLY = {
    "wheel_torque_cap_Nm": WHEEL_TORQUE_CAP_NM,
    "wheel_saturation_is_report_only": True,
    "rated_wheel_rpm": RPM_RATED,
    "speed_limit_mps": SPEED_LIMIT,
    "motion_leg_range_mm": "105..145 (motion_config.h)",
}

# --------------------------------------------------------------------------
# Extra trace columns recorded by MotionSim (appended to interactive.HEADER)
# --------------------------------------------------------------------------
EXTRA = [
    "yaw_deg", "yawref_deg", "yaw_err_deg", "wz_rad_s", "hip_margin_deg",
    "leg_err_mm", "leg_avg_err_mm", "leg_split_mm",
    "x_m", "y_m", "path_m", "iref_m",
    "min_load_L_N", "min_load_R_N", "unloaded_ms_tick", "normal_mean_N",
    "normal_peak_N", "zL_m", "zR_m", "wx", "wy",
    "stop_mask_tick", "stop_ms_tick",
]
COLS = HEADER.split(",") + EXTRA


class MotionSim(Simulation):
    """Simulation + compact per-tick trace and exact low-load/stop attribution.

    No controller behaviour is changed: ``super().step()`` is called verbatim
    and the observer only reads the per-substep loads that the base class has
    already computed.  ``stop_ms_tick`` wraps StopMonitor.sample() so joint-stop
    time can be attributed to phases (acceleration / cruise / braking).
    """

    def __init__(self, **kw):
        self.trace: list[tuple] = []
        self.detail: tuple[float, float] | None = None
        self.subdetail: list[tuple] = []
        super().__init__(**kw)

    def reset(self):
        super().reset()
        self.trace = []
        self.subdetail = []
        self._tick_min = [1e9, 1e9]
        self._tick_unloaded = 0.0
        self._tick_nsum = 0.0
        self._tick_npeak = 0.0
        self._tick_n = 0
        self._tick_stop_ms = 0.0
        self._tick_stop_mask = 0
        self.observer = self._observe
        sample = self.stops.sample

        def wrapped(d):
            mask = sample(d)
            if mask:
                self._tick_stop_ms += float(self.p.opt.timestep) * 1000.0
                self._tick_stop_mask |= mask
            return mask

        # Instance attribute shadows the bound method; interactive.step()
        # calls self.stops.sample(d), which resolves to this wrapper.
        self.stops.sample = wrapped

    def _observe(self, sim, omega, effort, loads):
        for k in (0, 1):
            if loads[k] < self._tick_min[k]:
                self._tick_min[k] = loads[k]
        t = sim.ticks * DT
        if t > 0.05 and min(loads) < 0.1:
            # Replicates interactive.Simulation.step() exactly.
            self._tick_unloaded += float(sim.p.opt.timestep) * 1000.0
        total = loads[0] + loads[1]
        self._tick_nsum += total
        self._tick_n += 1
        self._tick_npeak = max(self._tick_npeak, total)
        if self.detail is not None and self.detail[0] <= t < self.detail[1]:
            d = sim.d
            self.subdetail.append((
                t, float(loads[0]), float(loads[1]),
                float(d.xpos[self.wheels[0], 2]), float(d.xpos[self.wheels[1], 2]),
                float(d.qvel[3]), float(d.qvel[4]), float(d.qvel[5]),
            ))

    def step(self):
        n = self.ticks
        self._tick_min = [1e9, 1e9]
        self._tick_unloaded = 0.0
        self._tick_nsum = 0.0
        self._tick_npeak = 0.0
        self._tick_n = 0
        self._tick_stop_ms = 0.0
        self._tick_stop_mask = 0
        super().step()
        if self.ticks == n:
            return  # error was raised before physics/telemetry advanced
        row = self.telemetry[-1]
        d = self.d
        M = d.xmat[1]
        yaw = math.atan2(float(M[3]), float(M[0]))
        yawref = float(self.ctrl.yawref)
        yaw_err = math.degrees(math.remainder(yawref - yaw, 2.0 * math.pi))
        wz = float(d.qvel[5])
        hip = row[17:21]
        margin = min(min(hip) - STOP_LO, STOP_HI - max(hip))
        left, right, target = row[5], row[6], row[14]
        leg_each = max(abs(left - target), abs(right - target))
        leg_avg = abs(0.5 * (left + right) - target)
        leg_split = abs(left - right)
        pos = d.xpos[self.wheels, :2].mean(axis=0)
        stats = self.ctrl.stats
        self.trace.append((
            *row, yaw, math.degrees(yawref), yaw_err, wz, margin,
            leg_each, leg_avg, leg_split,
            float(pos[0]), float(pos[1]), float(stats[6]), float(stats[8]),
            self._tick_min[0], self._tick_min[1], self._tick_unloaded,
            self._tick_nsum / max(1, self._tick_n), self._tick_npeak,
            float(d.xpos[self.wheels[0], 2]), float(d.xpos[self.wheels[1], 2]),
            float(d.qvel[3]), float(d.qvel[4]),
            float(self._tick_stop_mask), self._tick_stop_ms,
        ))


# --------------------------------------------------------------------------
# Case definitions
# --------------------------------------------------------------------------
def case(name, group, description, events, duration, *, target_v, target_w=None,
         leg_plan="", windows=(), brake_t=None, turn_on_t=None, turn_off_t=None,
         turn_steady=(), leg_holds=(), speed_start_t=0.0, check_turn_heading=None):
    if check_turn_heading is None:
        check_turn_heading = turn_on_t is not None and group != "live_ref"
    return dict(
        name=name, group=group, description=description, events=list(events),
        duration=float(duration), target_v=float(target_v),
        target_w=None if target_w is None else float(target_w),
        leg_plan=leg_plan, windows=[tuple(w) for w in windows],
        brake_t=None if brake_t is None else float(brake_t),
        turn_on_t=None if turn_on_t is None else float(turn_on_t),
        turn_off_t=None if turn_off_t is None else float(turn_off_t),
        turn_steady=[tuple(w) for w in turn_steady],
        leg_holds=[tuple(h) for h in leg_holds],
        speed_start_t=float(speed_start_t),
        check_turn_heading=bool(check_turn_heading),
    )


def _turn_windows(v):
    return [("pre_turn", 9.0, 10.0, v), ("steady_turn", 13.0, 15.0, v),
            ("post_turn", 16.0, 17.0, v)]


def build_cases():
    cases = []

    # ---- 1. straight: accelerate / cruise / stop -------------------------
    def straight(name, target, desc, fwramp=False):
        events = [(0.0, "linear_v" if fwramp else "target_v", target),
                  (11.0, "target_v", 0.0)]
        cases.append(case(
            name, "straight", desc, events, 21.0,
            target_v=target, leg_plan="120 mm",
            windows=[("cruise", 10.0, 11.0, target)],
            brake_t=11.0, leg_holds=[(10.0, 11.0, BASE_LENGTH_MM)],
        ))

    straight("straight_3.0_fwd", 3.0,
             "0→3.0 m/s→停车；interactive.py 默认缓入斜坡（2.55 m/s 后 τ=0.75 s 缓入）")
    straight("straight_3.0_rev", -3.0,
             "0→-3.0 m/s→停车；interactive.py 默认缓入斜坡")
    straight("straight_3.4_fwd_ref", 3.4,
             "0→3.4 m/s→停车；现有 live_speed.csv 参考工况（缓入斜坡）")
    straight("straight_3.4_rev_ref", -3.4,
             "0→-3.4 m/s→停车；现有 live_speed.csv 参考工况（缓入斜坡）")
    straight("straight_3.0_fwd_fwramp", 3.0,
             "0→3.0 m/s→停车；按固件纯 0.6 m/s² 线性斜坡给定（约 5.0 s 到 3.0）",
             fwramp=True)
    straight("straight_3.0_rev_fwramp", -3.0,
             "0→-3.0 m/s→停车；按固件纯 0.6 m/s² 线性斜坡给定（约 5.0 s 到 -3.0）",
             fwramp=True)

    # ---- live_speed.py reproduction rows (turn 7.5-8.8 s, brake 11 s) ----
    for w in (0.2, 1.0, 0.4):
        cases.append(case(
            f"live_ref_3.4_turn{w:.1f}", "live_ref",
            f"复现 live_speed.csv：3.4 m/s，7.5–8.8 s 转向 {w:.1f} rad/s，11 s 停车",
            [(0.0, "target_v", 3.4), (7.5, "target_w", w), (8.8, "target_w", 0.0),
             (11.0, "target_v", 0.0)],
            21.0, target_v=3.4, target_w=w, leg_plan="120 mm",
            windows=[("cruise", 10.0, 11.0, 3.4), ("turn_report", 8.2, 8.8, None)],
            brake_t=11.0, turn_on_t=7.5, turn_off_t=8.8,
            turn_steady=[(8.2, 8.8)], leg_holds=[(10.0, 11.0, BASE_LENGTH_MM)],
            check_turn_heading=False,
        ))

    # ---- 2. 3.0 m/s + turn (5 s hold), both directions -------------------
    for w in (0.2, 0.4, 0.5, 0.55, 0.6, 0.65, 0.7, 0.8, 0.9, 1.0, 1.2, 1.5):
        for sign, tag in ((1, "L"), (-1, "R")):
            cases.append(case(
                f"turn30_{w:.2f}_{tag}", "turn30",
                f"3.0 m/s 巡航，10–15 s 施加 {sign * w:+.2f} rad/s 转向（{'左' if sign > 0 else '右'}转），17 s 停车",
                [(0.0, "target_v", 3.0), (10.0, "target_w", sign * w),
                 (15.0, "target_w", 0.0), (17.0, "target_v", 0.0)],
                27.0, target_v=3.0, target_w=sign * w, leg_plan="120 mm",
                windows=_turn_windows(3.0), brake_t=17.0,
                turn_on_t=10.0, turn_off_t=15.0, turn_steady=[(13.0, 15.0)],
                leg_holds=[(13.0, 15.0, BASE_LENGTH_MM)],
            ))

    # ---- supplementary speed x turn grid (left turn, 5 s hold) -----------
    grid = {
        0.5: (0.5, 0.75, 0.8, 1.0, 1.2, 1.5),
        0.8: (0.5, 0.72, 0.8, 1.0, 1.2, 1.5),
        1.0: (0.5, 0.7, 0.8, 1.0, 1.2, 1.4, 1.5),
        1.5: (0.5, 0.65, 0.8, 1.0, 1.1, 1.2, 1.5),
        2.0: (0.6, 0.7, 0.75, 0.8),
        2.5: (0.5, 0.55, 0.6, 0.65),
        3.4: (0.4, 0.45, 0.46, 0.5),
    }
    for v, ws in grid.items():
        for w in ws:
            cases.append(case(
                f"turngrid_v{v:g}_w{w:g}_L", "turngrid",
                f"速度×转向包线：{v:g} m/s + {w:g} rad/s（左转 5 s），17 s 停车",
                [(0.0, "target_v", v), (10.0, "target_w", w),
                 (15.0, "target_w", 0.0), (17.0, "target_v", 0.0)],
                27.0, target_v=v, target_w=w, leg_plan="120 mm",
                windows=_turn_windows(v), brake_t=17.0,
                turn_on_t=10.0, turn_off_t=15.0, turn_steady=[(13.0, 15.0)],
                leg_holds=[(13.0, 15.0, BASE_LENGTH_MM)],
            ))

    # ---- 3. leg length tests --------------------------------------------
    cases.append(case(
        "leg_static_120_105_145_120", "leg",
        "静止腿长 120→105→145→120 mm（2/4/6.5 s 切换）",
        [(2.0, "target_length", 0.105), (4.0, "target_length", 0.145),
         (6.5, "target_length", 0.120)],
        11.0, target_v=0.0, leg_plan="120→105→145→120 mm",
        windows=[("hold_120a", 1.0, 2.0, 0.0), ("hold_105", 3.0, 4.0, 0.0),
                 ("hold_145", 5.2, 6.5, 0.0), ("hold_120b", 8.0, 11.0, 0.0)],
        leg_holds=[(1.0, 2.0, 120.0), (3.0, 4.0, 105.0), (5.2, 6.5, 145.0),
                   (8.0, 11.0, 120.0)],
    ))
    cases.append(case(
        "leg_cruise_3.0_120_105_145_120", "leg",
        "3.0 m/s 巡航腿长 120→105→145→120 mm（11/13.5/16.5 s 切换），21 s 停车",
        [(0.0, "target_v", 3.0), (11.0, "target_length", 0.105),
         (13.5, "target_length", 0.145), (16.5, "target_length", 0.120),
         (21.0, "target_v", 0.0)],
        31.0, target_v=3.0, leg_plan="120→105→145→120 mm",
        windows=[("pre_120", 9.5, 11.0, 3.0), ("hold_105", 13.0, 13.5, 3.0),
                 ("hold_145", 16.0, 16.5, 3.0), ("hold_120", 18.5, 21.0, 3.0)],
        brake_t=21.0,
        leg_holds=[(9.5, 11.0, 120.0), (13.0, 13.5, 105.0),
                   (16.0, 16.5, 145.0), (18.5, 21.0, 120.0)],
    ))

    # fixed leg length, accelerate 0->3.0 and brake 3.0->0 at that length.
    # Leg settles for 2 s before the speed command starts (speed_start_t=2 s).
    for L in (105, 108, 110, 112, 114, 115, 116, 117, 118, 120, 125, 130, 135,
              140, 145):
        cases.append(case(
            f"leg_sweep_{L}mm", "leg_sweep",
            f"固定腿长 {L} mm：0→3.0 m/s 加速、巡航、13 s 停车（考察加速/制动倾角与髋限位余量）",
            [(0.0, "target_length", L / 1000.0), (2.0, "target_v", 3.0),
             (13.0, "target_v", 0.0)],
            23.0, target_v=3.0, leg_plan=f"固定 {L} mm",
            windows=[("cruise", 12.0, 13.0, 3.0)],
            brake_t=13.0, speed_start_t=2.0,
            leg_holds=[(1.5, 2.0, float(L)), (12.0, 13.0, float(L))],
        ))

    # short leg at low speed / after lowering during cruise
    for v, cruise_end, dur in ((0.35, 6.0, 16.0), (1.0, 8.0, 18.0)):
        cases.append(case(
            f"leg105_v{v:g}_accel_brake", "leg_sweep",
            f"固定 105 mm：0→{v:g} m/s 加速、巡航、{cruise_end:g} s 停车（低速是否也触限）",
            [(0.0, "target_length", 0.105), (2.0, "target_v", v),
             (cruise_end, "target_v", 0.0)],
            dur, target_v=v, leg_plan="固定 105 mm",
            windows=[("cruise", cruise_end - 1.0, cruise_end, v)],
            brake_t=cruise_end, speed_start_t=2.0,
            leg_holds=[(1.5, 2.0, 105.0), (cruise_end - 1.0, cruise_end, 105.0)],
        ))
    cases.append(case(
        "leg105_cruise_brake", "leg_sweep",
        "3.0 m/s 巡航时降到 105 mm，14 s 直接停车（考察 105 mm 制动触限）",
        [(0.0, "target_v", 3.0), (11.0, "target_length", 0.105),
         (14.0, "target_v", 0.0)],
        24.0, target_v=3.0, leg_plan="120→105 mm 后停车",
        windows=[("cruise_120", 9.5, 11.0, 3.0), ("cruise_105", 13.0, 14.0, 3.0)],
        brake_t=14.0,
        leg_holds=[(9.5, 11.0, 120.0), (13.0, 14.0, 105.0)],
    ))

    # ---- interlock validation for the proposed firmware leg rule ----------
    # Standing at 105 mm; when a speed command arrives the firmware first
    # raises the leg target to 120 mm and only then releases the speed ramp.
    cases.append(case(
        "leg105_interlock_120_accel_brake", "interlock",
        "联锁验证：105 mm 起控→先回 120 mm（2.0–2.21 s）→2.25 s 才放行 0.6 m/s² 加速到 3.0→13 s 停车",
        [(0.0, "target_length", 0.105), (1.5, "target_length", 0.105),
         (2.0, "target_length", 0.120), (2.25, "target_v", 3.0),
         (13.0, "target_v", 0.0)],
        23.0, target_v=3.0, leg_plan="105→120 mm 后加速",
        windows=[("cruise_120", 12.0, 13.0, 3.0)],
        brake_t=13.0, speed_start_t=2.25,
        leg_holds=[(1.5, 2.0, 105.0), (12.0, 13.0, 120.0)],
    ))
    cases.append(case(
        "leg105_interlock_120_turn0.5", "interlock",
        "联锁验证：105 mm 起控→先回 120 mm→3.0 m/s→10–15 s 转向 0.5 rad/s→17 s 停车",
        [(0.0, "target_length", 0.105), (1.5, "target_length", 0.105),
         (2.0, "target_length", 0.120), (2.25, "target_v", 3.0),
         (10.0, "target_w", 0.5), (15.0, "target_w", 0.0),
         (17.0, "target_v", 0.0)],
        27.0, target_v=3.0, target_w=0.5, leg_plan="105→120 mm 后行驶",
        windows=_turn_windows(3.0), brake_t=17.0,
        turn_on_t=10.0, turn_off_t=15.0, turn_steady=[(13.0, 15.0)],
        leg_holds=[(1.5, 2.0, 105.0), (13.0, 15.0, 120.0)],
    ))
    cases.append(case(
        "leg105_interlock_turn0.5_with_accel", "interlock",
        "联锁验证：105 mm 起控→回 120 mm 后同时放行 0.5 rad/s 转向和 0→3.0 加速（转向从 2.25 s 保持到 15 s）",
        [(0.0, "target_length", 0.105), (1.5, "target_length", 0.105),
         (2.0, "target_length", 0.120), (2.25, "target_v", 3.0),
         (2.25, "target_w", 0.5), (15.0, "target_w", 0.0),
         (17.0, "target_v", 0.0)],
        27.0, target_v=3.0, target_w=0.5, leg_plan="105→120 mm 后加速+转向",
        windows=[("cruise_turn", 13.0, 15.0, 3.0), ("post_turn", 16.0, 17.0, 3.0)],
        brake_t=17.0, turn_on_t=2.25, turn_off_t=15.0,
        turn_steady=[(13.0, 15.0)],
        leg_holds=[(1.5, 2.0, 105.0), (13.0, 15.0, 120.0)],
    ))
    cases.append(case(
        "leg105_return_immediate_accel", "interlock",
        "对照：105 mm 起控时不等腿回 120，2.0 s 同时回 120 并放行加速（腿在 2.21 s 到 120）",
        [(0.0, "target_length", 0.105), (1.5, "target_length", 0.105),
         (2.0, "target_length", 0.120), (2.0, "target_v", 3.0),
         (13.0, "target_v", 0.0)],
        23.0, target_v=3.0, leg_plan="105→120 mm 与加速同时",
        windows=[("cruise_120", 12.0, 13.0, 3.0)],
        brake_t=13.0, speed_start_t=2.0,
        leg_holds=[(1.5, 2.0, 105.0), (12.0, 13.0, 120.0)],
    ))
    cases.append(case(
        "leg_clamp120_cruise_brake", "interlock",
        "联锁验证：巡航中摇杆给 105 mm 但被钳在 120 mm，14 s 停车（对照 leg105_cruise_brake）",
        [(0.0, "target_v", 3.0), (11.0, "target_length", 0.120),
         (14.0, "target_v", 0.0)],
        24.0, target_v=3.0, leg_plan="120 mm（105 mm 被钳位）",
        windows=[("cruise", 13.0, 14.0, 3.0)], brake_t=14.0,
        leg_holds=[(13.0, 14.0, 120.0)],
    ))

    # ---- 4. combined: 3.0 m/s + turn + 120->145->105->120 mm --------------
    for w, sign, tag in ((0.5, 1, "L"), (0.5, -1, "R"), (0.55, 1, "L"),
                         (0.8, 1, "L")):
        cases.append(case(
            f"combo_turn{w:.2f}_{tag}_leg_120_145_105_120", "combo",
            f"组合：3.0 m/s + {sign * w:+.2f} rad/s 转向（10–19 s）+ 腿长 120→145(11 s)→105(14 s)→120(17 s) mm，20 s 停车",
            [(0.0, "target_v", 3.0), (10.0, "target_w", sign * w),
             (11.0, "target_length", 0.145), (14.0, "target_length", 0.105),
             (17.0, "target_length", 0.120), (19.0, "target_w", 0.0),
             (20.0, "target_v", 0.0)],
            30.0, target_v=3.0, target_w=sign * w,
            leg_plan="120→145→105→120 mm",
            windows=[("straight_120", 9.0, 10.0, 3.0),
                     ("turn_145", 12.0, 14.0, 3.0),
                     ("turn_105", 15.0, 17.0, 3.0),
                     ("turn_120", 18.0, 19.0, 3.0),
                     ("post_turn", 19.5, 20.0, 3.0)],
            brake_t=20.0, turn_on_t=10.0, turn_off_t=19.0,
            turn_steady=[(12.0, 14.0), (15.0, 17.0), (18.0, 19.0)],
            leg_holds=[(9.0, 10.0, 120.0), (12.0, 14.0, 145.0),
                       (15.0, 17.0, 105.0), (18.0, 19.0, 120.0)],
        ))

    # ---- 4b. emergency deceleration / stopping ---------------------------
    cases.append(case(
        "brake_3.0", "brake",
        "3.0 m/s 巡航到 13 s 后 target_v 阶跃为 0（sim 按 0.6 m/s² 斜坡 5 s 减速到 0）",
        [(0.0, "target_v", 3.0), (13.0, "target_v", 0.0)],
        23.0, target_v=3.0, leg_plan="120 mm",
        windows=[("cruise", 12.0, 13.0, 3.0)], brake_t=13.0,
        leg_holds=[(12.0, 13.0, BASE_LENGTH_MM)],
    ))
    cases.append(case(
        "brake_from_turn0.5", "brake",
        "3.0 m/s + 0.5 rad/s 转向中（10–15 s）同时撤转向并把 target_v 阶跃为 0，15 s 起减速停车",
        [(0.0, "target_v", 3.0), (10.0, "target_w", 0.5),
         (15.0, "target_w", 0.0), (15.0, "target_v", 0.0)],
        25.0, target_v=3.0, target_w=0.5, leg_plan="120 mm",
        windows=[("straight", 9.0, 10.0, 3.0), ("turn", 13.0, 15.0, 3.0)],
        brake_t=15.0, turn_on_t=10.0, turn_off_t=15.0,
        turn_steady=[(13.0, 15.0)], leg_holds=[(13.0, 15.0, BASE_LENGTH_MM)],
    ))

    # ---- 5. 1.5 rad/s failure mode + leg/turn extremes -------------------
    cases.append(case(
        "turn30_1.5_long", "turn15",
        "3.0 m/s 下 1.5 rad/s 长时转向 12 s（10–22 s），用于观察低载/腿长振荡是否演变为硬故障",
        [(0.0, "target_v", 3.0), (10.0, "target_w", 1.5),
         (22.0, "target_w", 0.0), (24.0, "target_v", 0.0)],
        34.0, target_v=3.0, target_w=1.5, leg_plan="120 mm",
        windows=[("pre_turn", 9.0, 10.0, 3.0), ("steady_turn", 20.0, 22.0, 3.0),
                 ("post_turn", 23.0, 24.0, 3.0)],
        brake_t=24.0, turn_on_t=10.0, turn_off_t=22.0,
        turn_steady=[(20.0, 22.0)], leg_holds=[(20.0, 22.0, BASE_LENGTH_MM)],
    ))
    for L in (145, 105):
        cases.append(case(
            f"turn30_1.5_leg{L}", "turn15",
            f"3.0 m/s + 腿长 {L} mm + 1.5 rad/s 转向 5.5 s（考察极端腿长下的 1.5 rad/s 失效模式）",
            [(0.0, "target_v", 3.0), (10.0, "target_length", L / 1000.0),
             (11.0, "target_w", 1.5), (16.5, "target_w", 0.0),
             (18.5, "target_v", 0.0)],
            28.5, target_v=3.0, target_w=1.5, leg_plan=f"固定 {L} mm",
            windows=[("pre_turn", 9.0, 10.0, 3.0),
                     ("turn_leg", 14.5, 16.5, 3.0), ("post_turn", 17.5, 18.5, 3.0)],
            brake_t=18.5, turn_on_t=11.0, turn_off_t=16.5,
            turn_steady=[(14.5, 16.5)],
            leg_holds=[(9.0, 10.0, 120.0), (14.5, 16.5, float(L))],
        ))
    cases.append(case(
        "turn34_1.5", "turn15",
        "3.4 m/s（参考最高速）+ 1.5 rad/s 转向 5 s：验证 1.5 rad/s 的硬失效模式",
        [(0.0, "target_v", 3.4), (10.0, "target_w", 1.5),
         (15.0, "target_w", 0.0), (17.0, "target_v", 0.0)],
        27.0, target_v=3.4, target_w=1.5, leg_plan="120 mm",
        windows=_turn_windows(3.4), brake_t=17.0,
        turn_on_t=10.0, turn_off_t=15.0, turn_steady=[(13.0, 15.0)],
        leg_holds=[(13.0, 15.0, BASE_LENGTH_MM)],
    ))

    # ---- leg + turn at fixed leg (turn limit with extreme leg length) ----
    for L in (105, 145):
        for w in (0.5, 0.55, 0.6):
            cases.append(case(
                f"turn30_{w:.2f}_leg{L}_L", "turn_leg",
                f"3.0 m/s + 固定腿长 {L} mm + {w:.2f} rad/s 转向 5 s：腿长极值与转向的耦合",
                [(0.0, "target_v", 3.0), (10.0, "target_length", L / 1000.0),
                 (10.0, "target_w", w), (15.0, "target_w", 0.0),
                 (17.0, "target_v", 0.0)],
                27.0, target_v=3.0, target_w=w, leg_plan=f"固定 {L} mm",
                windows=[("pre_turn", 9.0, 10.0, 3.0),
                         ("turn_leg", 13.0, 15.0, 3.0), ("post_turn", 16.0, 17.0, 3.0)],
                brake_t=17.0, turn_on_t=10.0, turn_off_t=15.0,
                turn_steady=[(13.0, 15.0)],
                leg_holds=[(9.0, 10.0, 120.0), (12.5, 15.0, float(L))],
            ))

    return cases


# --------------------------------------------------------------------------
# Simulation driver
# --------------------------------------------------------------------------
def run_sim(spec, trace_detail=None):
    """Run one case; returns the MotionSim instance (with .trace)."""
    sim = MotionSim()
    sim.detail = trace_detail
    events = sorted(spec["events"], key=lambda e: e[0])
    ei = 0
    linear_target = None
    n = round(spec["duration"] / DT)
    for i in range(n):
        t = i * DT
        while ei < len(events) and events[ei][0] <= t + 1e-9:
            _, key, value = events[ei]
            ei += 1
            if key == "linear_v":
                # Firmware-style pure linear 0.6 m/s^2 speed ramp while keeping
                # the existing Simulation.step() ramp logic untouched: ask for
                # (|v|+0.45) so its "ease into >2 m/s" rate stays at 0.6 m/s^2,
                # then hand over to the real target once |v| is within 1 mm/s.
                linear_target = float(value)
                sim.target_v = linear_target
            elif key == "target_v":
                linear_target = None
                sim.target_v = float(value)
            elif key == "target_w":
                sim.target_w = float(value)
            elif key == "target_length":
                sim.target_length = float(value)
            else:
                raise KeyError(f"unknown event key {key!r}")
        if linear_target is not None:
            v = sim.v
            if abs(v) < abs(linear_target) - 1e-3:
                boost = min(SPEED_LIMIT, abs(v) + 0.45)
                sim.target_v = math.copysign(boost, linear_target)
            else:
                sim.target_v = linear_target
        sim.step()
        if sim.error:
            break
    return sim


# --------------------------------------------------------------------------
# Metric extraction
# --------------------------------------------------------------------------
def _num(x, nd=6):
    if x is None:
        return None
    try:
        f = float(x)
    except (TypeError, ValueError):
        return None
    if not math.isfinite(f):
        return None
    return round(f, nd)


def _first_time(t, mask, t0=0.0):
    idx = np.flatnonzero(mask)
    return None if not idx.size else float(t[idx[0]] - t0)


def _last_time(t, mask, t0=0.0, plus_dt=False):
    idx = np.flatnonzero(mask)
    if not idx.size:
        return 0.0
    return float(t[idx[-1]] + (DT if plus_dt else 0.0) - t0)


def _window_mask(t, t0, t1):
    return (t >= t0 - 1e-9) & (t < t1 - 1e-9)


def window_row(spec, z, label, t0, t1, expect_v):
    t = z["s"]
    m = _window_mask(t, t0, t1)
    if not m.any():
        return None
    left, right, target = z["left_mm"][m], z["right_mm"][m], z["target_mm"][m]
    leg_each = np.maximum(abs(left - target), abs(right - target))
    leg_avg = abs(0.5 * (left + right) - target)
    leg_split = abs(left - right)
    v_mean = float(z["v_mps"][m].mean())
    v_cmd = float(z["command_mps"][m].mean())
    tilt_max = float(max(abs(z["leg_deg"][m]).max(), abs(z["pitch_deg"][m]).max(),
                         abs(z["roll_deg"][m]).max()))
    rpm_max = float(max(abs(z["left_output_rpm"][m]).max(),
                        abs(z["right_output_rpm"][m]).max()))
    row = dict(
        case=spec["name"], label=label, t0=t0, t1=t1,
        expect_v=expect_v,
        v_mean_mps=_num(v_mean), v_cmd_mean_mps=_num(v_cmd),
        v_err_mps=_num(v_mean - expect_v) if expect_v is not None else None,
        leg_deg_max=_num(abs(z["leg_deg"][m]).max()),
        pitch_deg_max=_num(abs(z["pitch_deg"][m]).max()),
        roll_deg_max=_num(abs(z["roll_deg"][m]).max()),
        tilt_max_deg=_num(tilt_max),
        hip_max_Nm=_num(z["hip_peak_Nm"][m].max()),
        wheel_max_Nm=_num(z["wheel_peak_Nm"][m].max()),
        wheel_rpm_max=_num(rpm_max),
        hip_rpm_max=_num(z["hip_max_abs_rpm"][m].max()),
        min_hip_margin_deg=_num(z["hip_margin_deg"][m].min()),
        unloaded_ms=_num(float(z["unloaded_ms_tick"][m].sum())),
        stop_ms=_num(float(z["stop_ms_tick"][m].sum())),
        min_load_L_N=_num(z["min_load_L_N"][m].min()),
        min_load_R_N=_num(z["min_load_R_N"][m].min()),
        leg_left_min_mm=_num(left.min()), leg_left_max_mm=_num(left.max()),
        leg_right_min_mm=_num(right.min()), leg_right_max_mm=_num(right.max()),
        leg_target_mean_mm=_num(target.mean()),
        leg_each_err_max_mm=_num(leg_each.max()),
        leg_avg_err_max_mm=_num(leg_avg.max()),
        leg_split_max_mm=_num(leg_split.max()),
        yaw_err_absmax_deg=_num(abs(z["yaw_err_deg"][m]).max()),
        yaw_err_mean_deg=_num(z["yaw_err_deg"][m].mean()),
        yaw_rate_mean_rad_s=_num(z["wz_rad_s"][m].mean()),
        yaw_rate_cmd_mean_rad_s=_num(z["command_rad_s"][m].mean()),
        yaw_rate_err_rad_s=_num(z["wz_rad_s"][m].mean() - z["command_rad_s"][m].mean()),
    )
    return row


def analyze(spec, sim):
    """Build the per-case metrics row, stop metrics, evaluation and windows."""
    a = np.asarray(sim.trace, dtype=float) if sim.trace else np.empty((0, len(COLS)))
    t = a[:, 0] if len(a) else np.empty(0)
    z = {k: a[:, i] for i, k in enumerate(COLS)} if len(a) else {}
    target = spec["target_v"]
    sign = 1.0 if target >= 0 else -1.0
    brake_t = spec["brake_t"]
    speed_start = spec["speed_start_t"]

    row = {
        "name": spec["name"],
        "group": spec["group"],
        "description": spec["description"],
        "target_v_mps": _num(target),
        "target_w_rad_s": _num(spec["target_w"]),
        "leg_plan": spec["leg_plan"],
        "duration_s": _num(spec["duration"]),
        "end_s": _num(t[-1] if len(t) else 0.0),
        "brake_t_s": _num(brake_t),
        "error": sim.error or "",
        "error_at_s": _num(sim.ticks * DT) if sim.error else None,
        "body_contact": bool("机身触地" in (sim.error or "")),
        "stop_joints": " ".join(sorted(sim.stops.hits)),
        "stop_ms": _num(sim.stops.ms),
        "stop_peak_Nm": _num(sim.stops.peak),
        "stop_over_deg": _num(sim.stops.over_deg),
        "unloaded_ms": _num(sim.unloaded_ms),
        "finite": bool(np.isfinite(a).all()) if len(a) else True,
    }

    if not len(a):
        row.update(status="FAIL", fail_reasons="no telemetry",
                   ok_error=False, ok_stops=False, ok_tilt=False, ok_hip=False,
                   ok_rpm=False, ok_unloaded=False, ok_stop_v=False, ok_speed=False,
                   ok_heading=None, ok_leg=None)
        return row, []

    v = z["v_mps"]
    vc = z["command_mps"]
    row.update({
        "peak_deg": _num(max(abs(z["leg_deg"]).max(), abs(z["pitch_deg"]).max(),
                             abs(z["roll_deg"]).max())),
        "peak_leg_deg": _num(abs(z["leg_deg"]).max()),
        "peak_pitch_deg": _num(abs(z["pitch_deg"]).max()),
        "peak_roll_deg": _num(abs(z["roll_deg"]).max()),
        "peak_hip_Nm": _num(z["hip_peak_Nm"].max()),
        "peak_wheel_Nm": _num(z["wheel_peak_Nm"].max()),
        "peak_wheel_rpm": _num(max(abs(z["left_output_rpm"]).max(),
                                   abs(z["right_output_rpm"]).max())),
        "peak_mps": _num(np.abs(v).max()),
        "peak_hip_rpm": _num(z["hip_max_abs_rpm"].max()),
        "min_hip_margin_deg": _num(z["hip_margin_deg"].min()),
        "peak_normal_N": _num(z["normal_peak_N"].max()),
        "min_normal_L_N": _num(z["min_load_L_N"].min()),
        "min_normal_R_N": _num(z["min_load_R_N"].min()),
        "wheel_saturated": bool(z["wheel_peak_Nm"].max() >= WHEEL_TORQUE_CAP_NM - 1e-9),
        "leg_each_transient_max_mm": _num(z["leg_err_mm"].max()),
        "leg_avg_transient_max_mm": _num(z["leg_avg_err_mm"].max()),
        "leg_split_transient_max_mm": _num(z["leg_split_mm"].max()),
        "path_m": _num(z["path_m"][-1]),
        "iref_m": _num(z["iref_m"][-1]),
    })

    # ---- phase attribution: joint stops & low-load before/after brake ----
    if brake_t is not None:
        pre = t < brake_t - 1e-9
        post = t >= brake_t - 1e-9
        row["stop_ms_before_brake"] = _num(float(z["stop_ms_tick"][pre].sum()))
        row["stop_ms_after_brake"] = _num(float(z["stop_ms_tick"][post].sum()))
        row["unloaded_ms_before_brake"] = _num(float(z["unloaded_ms_tick"][pre].sum()))
        row["unloaded_ms_after_brake"] = _num(float(z["unloaded_ms_tick"][post].sum()))
        stop_ticks = np.flatnonzero(z["stop_ms_tick"] > 0)
        row["stop_first_s"] = _num(t[stop_ticks[0]]) if stop_ticks.size else None
        row["stop_last_s"] = _num(t[stop_ticks[-1]] + DT) if stop_ticks.size else None
    else:
        row["stop_ms_before_brake"] = _num(sim.stops.ms)
        row["stop_ms_after_brake"] = 0.0
        row["unloaded_ms_before_brake"] = _num(sim.unloaded_ms)
        row["unloaded_ms_after_brake"] = 0.0

    # ---- acceleration profile -------------------------------------------
    if target != 0.0 and brake_t is not None:
        pre = (t <= brake_t - 1e-9) & (t >= speed_start - 1e-9)
        av = abs(v)
        ac = abs(vc)
        at = abs(target)
        row.update({
            "accel_t_cmd_0.04_s": _num(_first_time(t, pre & (ac >= at - 0.04), speed_start)),
            "accel_t_cmd_target_s": _num(_first_time(t, pre & (ac >= at - 0.001), speed_start)),
            "accel_t_actual_0.96_s": _num(_first_time(t, pre & (av >= at - 0.04), speed_start)),
            "accel_t_actual_cross_s": _num(_first_time(t, pre & (av >= at), speed_start)),
            "accel_t_actual_settle_s": _num(_last_time(t, pre & (np.abs(av - at) > 0.04),
                                                       speed_start, plus_dt=True)),
            "accel_v_peak_mps": _num(float(av[pre].max()) if pre.any() else None),
            "accel_t_v_peak_s": _num(
                float(t[np.flatnonzero(pre)[np.argmax(av[pre])]] - speed_start)
                if pre.any() else None),
            "accel_overshoot_mps": _num(float(av[pre].max() - at) if pre.any() else None),
        })

    # ---- stopping behaviour ---------------------------------------------
    if brake_t is not None:
        m = t >= brake_t - 1e-9
        if m.any():
            tb = t[m] - brake_t
            vb = v[m]
            cb = vc[m]
            cz = np.flatnonzero(np.abs(cb) <= 1e-9)
            moving05 = np.flatnonzero(np.abs(vb) > 0.05)
            moving04 = np.flatnonzero(np.abs(vb) > 0.04)
            signed = vb * sign
            dist = float(np.max(np.cumsum(signed) * DT)) if signed.size else 0.0
            rebound = float(max(0.0, -np.min(signed))) if signed.size else 0.0
            reb_idx = int(np.argmin(signed)) if signed.size else 0
            tail05 = float(np.abs(v[-250:]).max()) if len(v) >= 250 else float(np.abs(v).max())
            tail10 = float(np.abs(v[-500:]).max()) if len(v) >= 500 else float(np.abs(v).max())
            row.update({
                "brake_cmd_ramp_s": _num(float(tb[cz[0]]) if cz.size else None),
                "brake_m": _num(dist),
                "brake_t_0.05_s": _num(float(tb[moving05[-1]] + DT) if moving05.size else 0.0),
                "brake_t_0.04_s": _num(float(tb[moving04[-1]] + DT) if moving04.size else 0.0),
                "stop_rebound_peak_mps": _num(rebound),
                "stop_rebound_t_s": _num(float(tb[reb_idx])) if signed.size else None,
                "stop_tail_v_max_0.5s_mps": _num(tail05),
                "stop_tail_v_max_1s_mps": _num(tail10),
                "stop_v_end_mps": _num(float(v[-1])),
            })
            row["_tail_v"] = tail05
    else:
        # standing / no stop phase: whole-run motion must be negligible
        static_max = float(np.abs(v).max())
        row.update({
            "static_max_abs_v_mps": _num(static_max),
            "stop_tail_v_max_0.5s_mps": _num(float(np.abs(v[-250:]).max())),
            "stop_tail_v_max_1s_mps": _num(float(np.abs(v[-500:]).max())),
            "stop_v_end_mps": _num(float(v[-1])),
        })
        row["_tail_v"] = static_max

    # ---- turn / heading tracking ----------------------------------------
    if spec["turn_on_t"] is not None:
        t_on, t_off = spec["turn_on_t"], spec["turn_off_t"]
        steady = spec["turn_steady"] or [(t_off - 2.0, t_off)]
        ss = np.zeros(len(t), dtype=bool)
        rate_errs, rate_means, cmd_means = [], [], []
        yaw_ss_max = 0.0
        for a0, b0 in steady:
            msk = _window_mask(t, a0, b0)
            if not msk.any():
                continue
            ss |= msk
            yaw_ss_max = max(yaw_ss_max, float(np.abs(z["yaw_err_deg"][msk]).max()))
            rate_means.append(float(z["wz_rad_s"][msk].mean()))
            cmd_means.append(float(z["command_rad_s"][msk].mean()))
            rate_errs.append(rate_means[-1] - cmd_means[-1])
        tr = (t >= t_on - 1e-9) & (t <= t_off + 1e-9)
        tail1 = t >= t[-1] - 1.0 + 1e-9
        yaw_tr_max = float(np.abs(z["yaw_err_deg"][tr]).max()) if tr.any() else None
        yaw_final_max = float(np.abs(z["yaw_err_deg"][tail1]).max())
        rec = {
            "yaw_err_steady_max_deg": _num(yaw_ss_max) if ss.any() else None,
            "yaw_err_transient_max_deg": _num(yaw_tr_max),
            "yaw_err_final_max_deg": _num(yaw_final_max),
            "yaw_err_final_deg": _num(float(z["yaw_err_deg"][-1])),
            "yaw_rate_steady_mean_rad_s": _num(rate_means[0]) if rate_means else None,
            "yaw_rate_cmd_mean_rad_s": _num(cmd_means[0]) if cmd_means else None,
            "yaw_rate_err_steady_rad_s": _num(max(abs(e) for e in rate_errs)) if rate_errs else None,
        }
        row.update(rec)

    # ---- leg tracking over hold windows ---------------------------------
    if spec["leg_holds"]:
        hold_avg, hold_each, hold_split = 0.0, 0.0, 0.0
        missing = False
        for a0, b0, exp_mm in spec["leg_holds"]:
            msk = _window_mask(t, a0, b0)
            if not msk.any():
                missing = True
                continue
            left = z["left_mm"][msk]
            right = z["right_mm"][msk]
            hold_avg = max(hold_avg, float(abs(0.5 * (left + right) - exp_mm).max()))
            hold_each = max(hold_each, float(np.maximum(abs(left - exp_mm), abs(right - exp_mm)).max()))
            hold_split = max(hold_split, float(abs(left - right).max()))
        row.update({
            "leg_avg_hold_max_mm": _num(hold_avg) if not missing or spec["leg_holds"] else None,
            "leg_each_hold_max_mm": _num(hold_each),
            "leg_split_hold_max_mm": _num(hold_split),
            "leg_hold_missing": missing,
        })

    # ---- window statistics ----------------------------------------------
    wrows = []
    missing_windows = False
    speed_errs = []
    first_speed_window = None
    for label, t0, t1, expect_v in spec["windows"]:
        wr = window_row(spec, z, label, t0, t1, expect_v)
        if wr is None:
            missing_windows = True
            continue
        wrows.append(wr)
        if expect_v is not None and wr["v_err_mps"] is not None:
            speed_errs.append(abs(wr["v_err_mps"]))
            if first_speed_window is None:
                first_speed_window = wr
    row["speed_err_max_mps"] = _num(max(speed_errs)) if speed_errs else None
    if first_speed_window is not None:
        row["cruise_v_mean_mps"] = first_speed_window["v_mean_mps"]
        row["cruise_v_cmd_mean_mps"] = first_speed_window["v_cmd_mean_mps"]
        row["cruise_v_err_mps"] = first_speed_window["v_err_mps"]
    row["window_missing"] = missing_windows

    # ---- evaluate --------------------------------------------------------
    fails = []
    if sim.error:
        fails.append("body_contact" if row["body_contact"] else f"error:{sim.error}")
    if not row["finite"]:
        fails.append("non-finite trace")
    if sim.stops.hits:
        fails.append(f"joint_stops:{row['stop_joints']}")
    if row["peak_deg"] is not None and row["peak_deg"] >= CRITERIA["peak_tilt_deg"]:
        fails.append(f"tilt:{row['peak_deg']:.2f}>=20")
    if row["peak_hip_Nm"] is not None and row["peak_hip_Nm"] > HIP_LIMIT_NM + 1e-6:
        fails.append(f"hip_torque:{row['peak_hip_Nm']:.3f}>5.2")
    if row["peak_wheel_rpm"] is not None and row["peak_wheel_rpm"] >= RPM_UNLOADED:
        fails.append(f"wheel_rpm:{row['peak_wheel_rpm']:.1f}>=UNLOADED")
    if row["unloaded_ms"] is not None and row["unloaded_ms"] > CRITERIA["unloaded_ms"] + 1e-9:
        fails.append(f"unloaded:{row['unloaded_ms']:.1f}ms>10")
    if missing_windows and not sim.error:
        fails.append("window_missing")
    if speed_errs and max(speed_errs) >= CRITERIA["speed_err_all_windows_mps"]:
        fails.append(f"speed_err:{max(speed_errs):.4f}>=0.04")
    tail_v = row.get("_tail_v")
    if tail_v is not None and not sim.error and tail_v >= CRITERIA["stop_tail_v_mps"]:
        fails.append(f"final_v:{tail_v:.3f}>=0.04")
    if spec["check_turn_heading"] and not sim.error:
        checks = (
            ("yaw_err_steady_max_deg", CRITERIA["heading_steady_deg"], "heading_steady"),
            ("yaw_err_transient_max_deg", CRITERIA["heading_transient_deg"], "heading_transient"),
            ("yaw_rate_err_steady_rad_s", CRITERIA["yaw_rate_steady_err_rad_s"], "yaw_rate_steady"),
            ("yaw_err_final_max_deg", CRITERIA["heading_final_deg"], "heading_final"),
        )
        for key, limit, tag in checks:
            val = row.get(key)
            if val is None:
                fails.append(f"{tag}:missing")
            elif abs(val) > limit + 1e-9:
                fails.append(f"{tag}:{abs(val):.2f}>{limit:g}")
    if spec["leg_holds"]:
        if row.get("leg_hold_missing") and not sim.error:
            fails.append("leg_hold_missing")
        if row.get("leg_avg_hold_max_mm") is not None and row["leg_avg_hold_max_mm"] > CRITERIA["leg_avg_hold_err_mm"] + 1e-9:
            fails.append(f"leg_avg_hold:{row['leg_avg_hold_max_mm']:.2f}mm>1")
        if row.get("leg_each_transient_max_mm") is not None and row["leg_each_transient_max_mm"] > CRITERIA["leg_each_transient_err_mm"] + 1e-9:
            fails.append(f"leg_transient:{row['leg_each_transient_max_mm']:.2f}mm>8")

    row["fail_reasons"] = "; ".join(fails)
    row["status"] = "PASS" if not fails else "FAIL"

    # individual criterion flags for tables / JSON
    row["ok_error"] = not bool(sim.error) and row["finite"]
    row["ok_stops"] = not bool(sim.stops.hits)
    row["ok_tilt"] = row["peak_deg"] is not None and row["peak_deg"] < CRITERIA["peak_tilt_deg"]
    row["ok_hip"] = row["peak_hip_Nm"] is not None and row["peak_hip_Nm"] <= HIP_LIMIT_NM + 1e-6
    row["ok_rpm"] = row["peak_wheel_rpm"] is not None and row["peak_wheel_rpm"] < RPM_UNLOADED
    row["ok_unloaded"] = row["unloaded_ms"] is not None and row["unloaded_ms"] <= CRITERIA["unloaded_ms"] + 1e-9
    row["ok_stop_v"] = (tail_v is not None and not sim.error
                        and tail_v < CRITERIA["stop_tail_v_mps"]) if not sim.error else None
    row["ok_speed"] = (max(speed_errs) < CRITERIA["speed_err_all_windows_mps"]
                       if speed_errs else (None if sim.error else True))
    if spec["turn_on_t"] is None or sim.error:
        row["ok_heading"] = None
    elif not spec["check_turn_heading"]:
        row["ok_heading"] = None
    else:
        row["ok_heading"] = not any(f.startswith(("heading_", "yaw_rate_")) for f in fails)
    row["ok_leg"] = None if not spec["leg_holds"] else not any(
        f.startswith(("leg_avg_hold", "leg_transient", "leg_hold")) for f in fails)
    row.pop("_tail_v", None)
    return row, wrows


def run_case(spec):
    t0 = time.perf_counter()
    sim = run_sim(spec)
    row, wrows = analyze(spec, sim)
    row["wall_s"] = round(time.perf_counter() - t0, 3)
    # keep the full trace only for optionally dumping; large -> dropped here
    return row, wrows


# --------------------------------------------------------------------------
# Derived summaries
# --------------------------------------------------------------------------
def derive(rows, wrows, live_validation):
    by_name = {r["name"]: r for r in rows}

    def recents(group):
        return [r for r in rows if r["group"] == group]

    # straight
    straight = {}
    for r in recents("straight"):
        straight[r["name"]] = {
            k: r.get(k) for k in (
                "status", "fail_reasons", "target_v_mps", "cruise_v_mean_mps",
                "accel_t_cmd_0.04_s", "accel_t_cmd_target_s",
                "accel_t_actual_0.96_s", "accel_t_actual_cross_s",
                "accel_t_actual_settle_s", "accel_v_peak_mps",
                "accel_overshoot_mps", "peak_deg", "peak_hip_Nm",
                "peak_wheel_Nm", "peak_wheel_rpm", "unloaded_ms",
                "brake_cmd_ramp_s", "brake_m", "brake_t_0.05_s",
                "brake_t_0.04_s", "stop_rebound_peak_mps",
                "stop_tail_v_max_0.5s_mps", "stop_v_end_mps",
                "stop_joints", "stop_ms", "min_hip_margin_deg",
            )
        }

    # turns at 3.0 m/s, both directions
    turn30 = {}
    for r in recents("turn30"):
        turn30.setdefault(abs(r["target_w_rad_s"]), {})[
            "L" if (r["target_w_rad_s"] or 0) > 0 else "R"] = r
    turn30_summary = []
    max_pass_both = None
    for w in sorted(turn30):
        pair = turn30[w]
        l, rr = pair.get("L"), pair.get("R")
        both_pass = bool(l and rr and l["status"] == "PASS" and rr["status"] == "PASS")
        if both_pass:
            max_pass_both = w
        turn30_summary.append({
            "w_rad_s": w,
            "unloaded_L_ms": l["unloaded_ms"] if l else None,
            "unloaded_R_ms": rr["unloaded_ms"] if rr else None,
            "status_L": l["status"] if l else None,
            "status_R": rr["status"] if rr else None,
            "unloaded_rate_L_ms_per_s": _num(l["unloaded_ms"] / 5.0) if l else None,
            "unloaded_rate_R_ms_per_s": _num(rr["unloaded_ms"] / 5.0) if rr else None,
            "yaw_err_steady_L_deg": l.get("yaw_err_steady_max_deg") if l else None,
            "yaw_err_steady_R_deg": rr.get("yaw_err_steady_max_deg") if rr else None,
            "yaw_rate_err_L": l.get("yaw_rate_err_steady_rad_s") if l else None,
            "min_margin_L_deg": l.get("min_hip_margin_deg") if l else None,
            "leg_transient_L_mm": l.get("leg_each_transient_max_mm") if l else None,
            "both_pass": both_pass,
            "fail_L": l["fail_reasons"] if l else None,
            "fail_R": rr["fail_reasons"] if rr else None,
        })

    # speed x turn pivot (left direction)
    pivot = {}
    for r in rows:
        if r["group"] not in ("turn30", "turngrid"):
            continue
        if r["name"].startswith("turn30_") and (r["target_w_rad_s"] or 0) < 0:
            continue
        v = r["target_v_mps"]
        w = abs(r["target_w_rad_s"] or 0.0)
        pivot.setdefault(v, {})[w] = r
    speed_turn = []
    max_pass_per_speed = {}
    max_zero_per_speed = {}
    for v in sorted(pivot):
        ws = pivot[v]
        passing = sorted(w for w, r in ws.items() if r["status"] == "PASS")
        zero = sorted(w for w, r in ws.items()
                      if r["status"] == "PASS" and (r["unloaded_ms"] or 0.0) == 0.0)
        # only accept a w if both directions pass when both exist (3.0 m/s)
        if v == 3.0:
            passing = [w for w in passing
                       if all(pair["status"] == "PASS" for pair in turn30.get(w, {}).values())]
            zero = [w for w in zero
                    if all(pair["status"] == "PASS" and (pair["unloaded_ms"] or 0.0) == 0.0
                           for pair in turn30.get(w, {}).values())]
        max_pass_per_speed[v] = max(passing) if passing else None
        max_zero_per_speed[v] = max(zero) if zero else None
        speed_turn.append({
            "v_mps": v,
            "cases": [
                {
                    "w_rad_s": w,
                    "a_lat_mps2": _num(v * w),
                    "status": ws[w]["status"],
                    "unloaded_ms": ws[w]["unloaded_ms"],
                    "min_margin_deg": ws[w]["min_hip_margin_deg"],
                    "leg_transient_mm": ws[w]["leg_each_transient_max_mm"],
                    "fail_reasons": ws[w]["fail_reasons"],
                } for w in sorted(ws)
            ],
            "max_passing_w_rad_s": max_pass_per_speed[v],
            "max_zero_unloaded_w_rad_s": max_zero_per_speed[v],
            "a_lat_at_max_pass_mps2": _num(v * max_pass_per_speed[v]) if max_pass_per_speed[v] else None,
        })

    # Final firmware speed-dependent turn cap (more conservative than the
    # earlier 0.10/0.50 proposal):
    #   turn_cap(v) = clamp(0.80 - 0.12*|v|, 0.45, 0.80)
    #   v=0.5->0.74, 0.8->0.704, 1.0->0.68, 1.5->0.62, 2.0->0.56,
    #   2.5->0.50, 3.0->0.45, 3.4->0.45 (floor).
    def lead_cap(v):
        return min(0.80, max(0.45, 0.80 - 0.12 * abs(v)))

    turn_cap = []
    for v in sorted(pivot):
        cap = round(lead_cap(v), 3)
        ws = pivot[v]

        def pass_at(w):
            r = ws.get(w)
            if r is None or r["status"] != "PASS":
                return None
            if v == 3.0:
                pair = turn30.get(w, {})
                if len(pair) < 2 or any(x["status"] != "PASS" for x in pair.values()):
                    return None
                # worst direction at 3.0 m/s
                return max(pair.values(), key=lambda x: x["unloaded_ms"] or 0.0)
            return r

        match = None
        for w, r in ws.items():
            if abs(w - cap) < 1e-9:
                match = pass_at(w)
                break
        # Nearest tested PASS at or above the cap (same direction / both at 3.0).
        above = sorted(w for w in ws if w >= cap - 1e-9 and pass_at(w) is not None)
        nearest = above[0] if above else None
        nearest_row = pass_at(nearest) if nearest is not None else None
        exact = match is not None
        safe = exact or nearest is not None
        turn_cap.append({
            "v_mps": v,
            "cap_rad_s": cap,
            "formula": "clamp(0.80 - 0.12*|v|, 0.45, 0.80)",
            "exact_tested": exact,
            "exact_status": match["status"] if match else None,
            "exact_unloaded_ms": match["unloaded_ms"] if match else None,
            "tested": exact,
            "status": match["status"] if match else None,
            "unloaded_ms": match["unloaded_ms"] if match else None,
            "min_margin_deg": match["min_hip_margin_deg"] if match else None,
            "fail_reasons": match["fail_reasons"] if match else None,
            "nearest_tested_pass_w_rad_s": nearest,
            "nearest_tested_pass_unloaded_ms": nearest_row["unloaded_ms"] if nearest_row else None,
            "cap_below_tested_pass": safe,
            "cap_evidence": (
                f"exact {match['status']} ({match['unloaded_ms']:.0f} ms)"
                if exact else
                (f"< {nearest:g} PASS ({nearest_row['unloaded_ms']:.0f} ms)"
                 if nearest is not None else "untested")
            ),
            "max_passing_w_rad_s": max_pass_per_speed.get(v),
        })

    # leg sweep: fixed leg length, accel 0->3.0 + brake
    leg_sweep = []
    for r in sorted(recents("leg_sweep"), key=lambda r: r["name"]):
        if not r["name"].startswith("leg_sweep_"):
            continue
        L = int(r["name"].split("_")[-1].replace("mm", ""))
        leg_sweep.append({
            "leg_mm": L,
            "status": r["status"],
            "stop_joints": r["stop_joints"],
            "stop_ms": r["stop_ms"],
            "stop_ms_before_brake": r.get("stop_ms_before_brake"),
            "stop_ms_after_brake": r.get("stop_ms_after_brake"),
            "stop_first_s": r.get("stop_first_s"),
            "stop_last_s": r.get("stop_last_s"),
            "min_hip_margin_deg": r["min_hip_margin_deg"],
            "peak_deg": r["peak_deg"],
            "peak_pitch_deg": r["peak_pitch_deg"],
            "peak_hip_Nm": r["peak_hip_Nm"],
            "unloaded_ms": r["unloaded_ms"],
            "cruise_err_mps": r.get("speed_err_max_mps"),
            "fail_reasons": r["fail_reasons"],
        })
    safe_leg = [x["leg_mm"] for x in leg_sweep if x["status"] == "PASS"]
    unsafe_leg = [x["leg_mm"] for x in leg_sweep if x["status"] == "FAIL"]
    min_safe_leg = min(safe_leg) if safe_leg else None
    max_unsafe_leg = max(unsafe_leg) if unsafe_leg else None

    leg_extra = []
    for r in recents("leg_sweep"):
        if r["name"].startswith("leg_sweep_"):
            continue
        leg_extra.append({
            "name": r["name"], "status": r["status"],
            "stop_joints": r["stop_joints"], "stop_ms": r["stop_ms"],
            "stop_ms_before_brake": r.get("stop_ms_before_brake"),
            "stop_ms_after_brake": r.get("stop_ms_after_brake"),
            "stop_first_s": r.get("stop_first_s"), "stop_last_s": r.get("stop_last_s"),
            "min_hip_margin_deg": r["min_hip_margin_deg"],
            "peak_deg": r["peak_deg"], "peak_pitch_deg": r["peak_pitch_deg"],
            "unloaded_ms": r["unloaded_ms"], "fail_reasons": r["fail_reasons"],
        })

    interlock = []
    for r in recents("interlock"):
        interlock.append({k: r.get(k) for k in (
            "name", "description", "status", "fail_reasons", "stop_joints",
            "stop_ms", "stop_ms_before_brake", "stop_ms_after_brake",
            "stop_first_s", "stop_last_s", "min_hip_margin_deg", "peak_deg",
            "peak_pitch_deg", "peak_hip_Nm", "unloaded_ms", "leg_avg_hold_max_mm",
            "leg_each_hold_max_mm", "leg_each_transient_max_mm",
            "yaw_err_steady_max_deg", "yaw_err_final_max_deg",
            "stop_tail_v_max_0.5s_mps", "speed_err_max_mps",
        )})

    combo = []
    for r in recents("combo"):
        combo.append({
            "name": r["name"], "status": r["status"],
            "fail_reasons": r["fail_reasons"],
            "unloaded_ms": r["unloaded_ms"],
            "unloaded_before_brake": r.get("unloaded_ms_before_brake"),
            "min_hip_margin_deg": r["min_hip_margin_deg"],
            "leg_each_transient_mm": r["leg_each_transient_max_mm"],
            "leg_avg_hold_max_mm": r.get("leg_avg_hold_max_mm"),
            "leg_each_hold_max_mm": r.get("leg_each_hold_max_mm"),
            "yaw_err_steady_max_deg": r.get("yaw_err_steady_max_deg"),
            "yaw_err_transient_max_deg": r.get("yaw_err_transient_max_deg"),
            "yaw_err_final_max_deg": r.get("yaw_err_final_max_deg"),
            "peak_deg": r["peak_deg"], "peak_hip_Nm": r["peak_hip_Nm"],
            "peak_wheel_rpm": r["peak_wheel_rpm"],
            "stop_tail_v_max_0.5s_mps": r.get("stop_tail_v_max_0.5s_mps"),
            "stop_joints": r["stop_joints"], "stop_ms": r["stop_ms"],
        })

    brake = []
    for r in recents("brake"):
        brake.append({k: r.get(k) for k in (
            "name", "status", "fail_reasons", "target_v_mps", "brake_cmd_ramp_s",
            "brake_m", "brake_t_0.05_s", "brake_t_0.04_s",
            "stop_rebound_peak_mps", "stop_rebound_t_s",
            "stop_tail_v_max_0.5s_mps", "stop_tail_v_max_1s_mps",
            "stop_v_end_mps", "peak_deg", "peak_hip_Nm", "peak_wheel_Nm",
            "peak_wheel_rpm", "unloaded_ms", "stop_joints", "stop_ms",
        )})

    turn15 = []
    for r in recents("turn15"):
        turn15.append({k: r.get(k) for k in (
            "name", "status", "fail_reasons", "error", "error_at_s",
            "unloaded_ms", "unloaded_ms_before_brake", "unloaded_ms_after_brake",
            "stop_joints", "stop_ms", "stop_ms_before_brake",
            "stop_ms_after_brake", "stop_first_s", "stop_last_s",
            "peak_deg", "peak_leg_deg", "peak_pitch_deg", "peak_roll_deg",
            "peak_hip_Nm", "peak_wheel_Nm", "peak_wheel_rpm",
            "min_hip_margin_deg", "leg_each_transient_max_mm",
            "leg_avg_hold_max_mm", "yaw_err_steady_max_deg",
            "yaw_err_transient_max_deg", "yaw_err_final_deg",
        )})

    turn_leg = []
    for r in recents("turn_leg"):
        turn_leg.append({k: r.get(k) for k in (
            "name", "status", "fail_reasons", "target_w_rad_s",
            "unloaded_ms", "min_hip_margin_deg", "peak_deg", "peak_roll_deg",
            "leg_each_hold_max_mm", "leg_avg_hold_max_mm",
            "yaw_err_steady_max_deg", "stop_joints", "stop_ms",
            "stop_ms_before_brake", "stop_ms_after_brake",
        )})

    live_ref = []
    for r in recents("live_ref"):
        live_ref.append({k: r.get(k) for k in (
            "name", "status", "fail_reasons", "unloaded_ms", "peak_deg",
            "peak_hip_Nm", "peak_wheel_rpm", "stop_joints", "stop_ms",
        )})

    return {
        "straight": straight,
        "turn30": turn30_summary,
        "turn30_max_passing_both_dirs_rad_s": max_pass_both,
        "speed_turn_grid": speed_turn,
        "max_passing_w_per_speed": max_pass_per_speed,
        "max_zero_unloaded_w_per_speed": max_zero_per_speed,
        "turn_cap_formula": {
            "formula": "clamp(0.80 - 0.12*|v|, 0.45, 0.80)",
            "note": "final firmware cap; more conservative than the earlier "
                    "0.10/0.50 proposal. At every speed 0-3.0 m/s the cap is "
                    "below a tested PASS point; at 3.4 m/s the 0.45 floor is "
                    "itself tested PASS (0 ms).",
            "rows": turn_cap,
        },
        "leg_sweep": leg_sweep,
        "min_safe_leg_for_06_accel_brake_mm": min_safe_leg,
        "max_unsafe_leg_for_06_accel_brake_mm": max_unsafe_leg,
        "leg_extra": leg_extra,
        "interlock": interlock,
        "combo": combo,
        "brake": brake,
        "turn15": turn15,
        "turn_leg": turn_leg,
        "live_ref": live_ref,
        "live_validation": live_validation,
        "counts": {
            "total": len(rows),
            "pass": sum(r["status"] == "PASS" for r in rows),
            "fail": sum(r["status"] == "FAIL" for r in rows),
            "by_group": {
                g: {
                    "total": sum(r["group"] == g for r in rows),
                    "pass": sum(r["group"] == g and r["status"] == "PASS" for r in rows),
                } for g in sorted({r["group"] for r in rows})
            },
        },
    }


# --------------------------------------------------------------------------
# live_speed.csv reproduction check (harness validation)
# --------------------------------------------------------------------------
LIVE_MAP = {
    "straight_3.4_fwd_ref": (3.4, 0.0, 0.0),
    "straight_3.4_rev_ref": (-3.4, 0.0, 0.0),
    "live_ref_3.4_turn0.2": (3.4, 0.0, 0.2),
    "live_ref_3.4_turn0.4": (3.4, 0.0, 0.4),
    "live_ref_3.4_turn1.0": (3.4, 0.0, 1.0),
}
LIVE_FIELDS = [
    "cruise_mps", "peak_mps", "peak_rpm", "peak_deg", "peak_hip_Nm",
    "peak_wheel_Nm", "brake_m", "brake_s", "unloaded_ms", "stop_ms",
    "stop_peak_Nm", "stop_over_deg",
]
OUR_FIELDS = {
    "cruise_mps": "cruise_v_mean_mps", "peak_mps": "peak_mps",
    "peak_rpm": "peak_wheel_rpm", "peak_deg": "peak_deg",
    "peak_hip_Nm": "peak_hip_Nm", "peak_wheel_Nm": "peak_wheel_Nm",
    "brake_m": "brake_m", "brake_s": "brake_t_0.05_s",
    "unloaded_ms": "unloaded_ms", "stop_ms": "stop_ms",
    "stop_peak_Nm": "stop_peak_Nm", "stop_over_deg": "stop_over_deg",
}


def live_validation(rows):
    path = CONTACT / "results" / "live_speed.csv"
    if not path.is_file():
        return {"available": False, "note": f"missing {path}"}
    by_name = {r["name"]: r for r in rows}
    live = list(csv.DictReader(path.open(encoding="utf-8")))
    out = []
    for name, (target, input_j, turn) in LIVE_MAP.items():
        if name not in by_name:
            continue
        ours = by_name[name]
        match = None
        for lr in live:
            if (abs(float(lr["target"]) - target) < 1e-9
                    and abs(float(lr["input_J"]) - input_j) < 1e-12
                    and abs(float(lr["turn"]) - turn) < 1e-9):
                match = lr
                break
        if match is None:
            out.append({"case": name, "live_row": None, "note": "no matching live_speed.csv row"})
            continue
        entry = {"case": name, "live_target": target, "live_turn": turn,
                 "live_status": match["status"], "our_status": ours["status"]}
        # live PASS/CHECK semantics: CHECK means criteria not all met but not hard error
        if ours["status"] == "PASS":
            ours_eq = "PASS"
        elif (ours["fail_reasons"] or "") == "":
            ours_eq = "CHECK"
        else:
            fails = [f.split(":")[0] for f in (ours["fail_reasons"] or "").split("; ")]
            ours_eq = "CHECK" if set(fails) <= {"unloaded"} else "FAIL"
        entry["our_live_equivalent"] = ours_eq
        entry["status_match"] = ours_eq == match["status"]
        max_diff = 0.0
        for lf in LIVE_FIELDS:
            lv = float(match[lf])
            ov = ours.get(OUR_FIELDS[lf])
            diff = abs(lv - ov) if ov is not None else None
            entry[f"live_{lf}"] = lv
            entry[f"ours_{lf}"] = ov
            entry[f"diff_{lf}"] = _num(diff, 9) if diff is not None else None
            if diff is not None:
                max_diff = max(max_diff, diff)
        entry["max_abs_diff"] = _num(max_diff, 9)
        entry["stops_match"] = (
            (match["stop_joints"] or "") == (ours["stop_joints"] or "")
            and abs(float(match["stop_ms"]) - float(ours["stop_ms"])) < 1e-6
            and abs(float(match["stop_peak_Nm"]) - float(ours["stop_peak_Nm"])) < 1e-6
            and abs(float(match["stop_over_deg"]) - float(ours["stop_over_deg"])) < 1e-6
        )
        out.append(entry)
    return {"available": True, "source": str(path), "rows": out}


# --------------------------------------------------------------------------
# Output writers
# --------------------------------------------------------------------------
def _clean(obj):
    if isinstance(obj, dict):
        return {k: _clean(v) for k, v in obj.items() if not str(k).startswith("_")}
    if isinstance(obj, (list, tuple)):
        return [_clean(v) for v in obj]
    if isinstance(obj, (np.floating, float)):
        f = float(obj)
        return None if not math.isfinite(f) else f
    if isinstance(obj, (np.integer, int)):
        return int(obj)
    if isinstance(obj, (np.bool_, bool)):
        return bool(obj)
    return obj


def _coerce(value):
    """Convert a CSV cell written by write_csv() back into a Python value."""
    if value is None or value == "":
        return None
    if value == "True":
        return True
    if value == "False":
        return False
    try:
        f = float(value)
    except ValueError:
        return value
    if "." not in value and "e" not in value.lower():
        return int(f)
    return f


def write_csv(path, rows, fieldnames=None):
    rows = [r for r in rows if r]
    if not rows:
        return
    if fieldnames is None:
        seen, fieldnames = set(), []
        for r in rows:
            for k in r:
                if k not in seen:
                    seen.add(k)
                    fieldnames.append(k)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", newline="", encoding="utf-8-sig") as f:
        w = csv.DictWriter(f, fieldnames=fieldnames, extrasaction="ignore")
        w.writeheader()
        for r in rows:
            w.writerow({k: ("" if r.get(k) is None else r.get(k)) for k in fieldnames})


def md_table(headers, rows, aligns=None):
    aligns = aligns or ["---"] * len(headers)
    lines = ["| " + " | ".join(headers) + " |", "| " + " | ".join(aligns) + " |"]
    for r in rows:
        lines.append("| " + " | ".join("" if c is None else str(c) for c in r) + " |")
    return "\n".join(lines)


def _f(x, nd=2, plus=False):
    if x is None:
        return "—"
    if plus:
        return f"{x:+.{nd}f}"
    return f"{x:.{nd}f}"


def write_tables(path, rows, wrows, derived, validation):
    by_name = {r["name"]: r for r in rows}
    out = []
    out.append("# Motion envelope simulation — generated tables\n")
    out.append("Generated by `04-工具/stand_test/motion_sim.py`; values are "
               "copied from `motion_sim_cases.csv` / `motion_sim_windows.csv`.\n")

    # ---- straight ----
    out.append("## Straight-line & firmware-ramp cases\n")
    hdr = ["case", "ramp", "cruise v (m/s)", "v err", "cmd 0.04 s", "cmd 0.001 s",
           "actual ≥target s", "actual settle s", "v peak", "peak tilt °",
           "hip N·m", "wheel N·m", "rpm", "unloaded ms", "brake m",
           "t≤0.05 s", "t≤0.04 s", "rebound m/s", "tail v", "stops",
           "status", "fail"]
    trs = []
    for r in rows:
        if r["group"] != "straight":
            continue
        ramp = "0.6 linear" if r["name"].endswith("fwramp") else "sim eased"
        trs.append([
            r["name"], ramp, _f(r.get("cruise_v_mean_mps"), 4),
            _f(r.get("speed_err_max_mps"), 4), _f(r.get("accel_t_cmd_0.04_s"), 2),
            _f(r.get("accel_t_cmd_target_s"), 2), _f(r.get("accel_t_actual_cross_s"), 2),
            _f(r.get("accel_t_actual_settle_s"), 2), _f(r.get("accel_v_peak_mps"), 4),
            _f(r.get("peak_deg"), 2), _f(r.get("peak_hip_Nm"), 2),
            _f(r.get("peak_wheel_Nm"), 3), _f(r.get("peak_wheel_rpm"), 1),
            _f(r.get("unloaded_ms"), 1), _f(r.get("brake_m"), 3),
            _f(r.get("brake_t_0.05_s"), 2), _f(r.get("brake_t_0.04_s"), 2),
            _f(r.get("stop_rebound_peak_mps"), 3),
            _f(r.get("stop_tail_v_max_0.5s_mps"), 4),
            r["stop_joints"] or "—", r["status"], r["fail_reasons"] or "—",
        ])
    out.append(md_table(hdr, trs))
    out.append("")

    # ---- live validation ----
    if validation.get("available"):
        out.append("## Harness validation against existing `contact/results/live_speed.csv`\n")
        vh = ["case", "live target", "live turn", "live status", "our status",
              "our equivalent", "max |diff|", "stops match", "diff fields"]
        vr = []
        for e in validation["rows"]:
            if "max_abs_diff" not in e:
                continue
            diffs = {k: e[f"diff_{k}"] for k in LIVE_FIELDS
                     if e.get(f"diff_{k}") not in (None, 0.0)}
            vr.append([e["case"], e["live_target"], e["live_turn"], e["live_status"],
                       e["our_status"], e["our_live_equivalent"],
                       f"{e['max_abs_diff']:.3g}", "yes" if e["stops_match"] else "NO",
                       ", ".join(f"{k}:{v:.2g}" for k, v in diffs.items()) or "none"])
        out.append(md_table(vh, vr))
        out.append("")

    # ---- turn at 3.0 ----
    out.append("## 3.0 m/s + turn (5 s hold, 10–15 s; brake 17 s; 10 s settle)\n")
    hdr = ["W rad/s", "unloaded L ms", "unloaded R ms", "rate L ms/s", "status L",
           "status R", "yaw err L °", "yaw err R °", "tilt L °", "hip L N·m",
           "rpm L", "margin L °", "leg trans L mm", "fail"]
    trs = []
    for x in derived["turn30"]:
        l = by_name.get(f"turn30_{x['w_rad_s']:.2f}_L")
        rr = by_name.get(f"turn30_{x['w_rad_s']:.2f}_R")
        fail = "; ".join(s for s in (x["fail_L"], x["fail_R"]) if s) or "—"
        trs.append([
            f"{x['w_rad_s']:.2f}", _f(x["unloaded_L_ms"], 1), _f(x["unloaded_R_ms"], 1),
            _f(x["unloaded_rate_L_ms_per_s"], 1), x["status_L"] or "—",
            x["status_R"] or "—", _f(x["yaw_err_steady_L_deg"], 2),
            _f(x["yaw_err_steady_R_deg"], 2), _f(l.get("peak_deg") if l else None, 2),
            _f(l.get("peak_hip_Nm") if l else None, 2),
            _f(l.get("peak_wheel_rpm") if l else None, 1),
            _f(x["min_margin_L_deg"], 2), _f(x["leg_transient_L_mm"], 2), fail,
        ])
    out.append(md_table(hdr, trs))
    out.append("")

    # ---- speed x turn pivot ----
    out.append("## Speed × turn grid (left turn, 5 s hold) — PASS/FAIL (unloaded ms)\n")
    speeds = sorted(derived["max_passing_w_per_speed"])
    # rebuild per (v,w)
    cell = {}
    for r in rows:
        if r["group"] not in ("turn30", "turngrid"):
            continue
        if (r["target_w_rad_s"] or 0) <= 0:
            continue
        v = r["target_v_mps"]
        w = abs(r["target_w_rad_s"])
        tag = f"{r['status']} ({r['unloaded_ms']:.0f})"
        if (v, w) in cell and cell[(v, w)][0] != r["status"]:
            tag += "!"
        cell[(v, w)] = (r["status"], tag)
    grid_ws = sorted({round(w, 3) for (v, w) in cell})
    cap_by_v = {x["v_mps"]: x for x in derived["turn_cap_formula"]["rows"]}
    trs = []
    for v in speeds:
        line = [f"{v:g}"]
        for w in grid_ws:
            line.append(cell[(v, w)][1] if (v, w) in cell else "—")
        line.append(_f(derived["max_passing_w_per_speed"][v], 2))
        cap = cap_by_v.get(v, {})
        line.append(_f(cap.get("cap_rad_s"), 2))
        line.append(cap.get("cap_evidence") or "—")
        trs.append(line)
    out.append(md_table(["v m/s"] + [f"{w:g}" for w in grid_ws]
                        + ["max PASS w", "final cap", "cap evidence"],
                        trs))
    out.append("\nCell = status (unloaded ms) for the left-turn case; `!` marks a "
               "left/right disagreement. The 3.0 m/s row's max PASS requires both "
               "directions. `final cap` is the firmware formula "
               "`clamp(0.80 - 0.12*|v|, 0.45, 0.80)`; `cap evidence` is either "
               "`exact ...` (the cap value itself was run) or `< w PASS (...)` "
               "(the cap is below the nearest tested PASS value, which was run "
               "for the left direction; at 3.0 m/s both directions were run and "
               "the worst one is shown). Only tested combinations are shown. "
               "5 s turn hold, brake 17 s.\n")

    # ---- compact low/mid-speed matrix requested by the lead --------------
    out.append("### Low / mid speed turn matrix (requested combinations)\n")
    want_v = [0.5, 0.8, 1.0, 1.5]
    want_w = [0.5, 0.7, 0.72, 0.75, 0.8, 1.0, 1.2, 1.5]
    trs = []
    for v in want_v:
        line = [f"{v:g}"]
        for w in want_w:
            hit = cell.get((v, w))
            line.append(hit[1] if hit else "—")
        cap = cap_by_v.get(v, {})
        line.append(f"{_f(cap.get('cap_rad_s'), 2)} ({cap.get('cap_evidence')})")
        trs.append(line)
    out.append(md_table(["v m/s"] + [f"w={w:g}" for w in want_w] + ["final cap"],
                        trs))
    out.append("")

    # ---- leg static & cruise windows ----
    out.append("## Leg length: static and 3.0 m/s cruise, 120→105→145→120 mm\n")
    hdr = ["case", "window", "t (s)", "v mean", "tilt °", "hip N·m", "margin °",
           "target mm", "leg L/R mm", "leg avg err", "leg each err",
           "unloaded ms", "stops ms", "yaw err °"]
    trs = []
    for r in rows:
        if r["group"] != "leg" or r["name"].startswith("leg_sweep"):
            continue
        for wr in wrows:
            if wr["case"] != r["name"]:
                continue
            trs.append([
                r["name"], wr["label"],
                f"{wr['t0']:.1f}–{wr['t1']:.1f}", _f(wr["v_mean_mps"], 4),
                _f(wr["tilt_max_deg"], 3), _f(wr["hip_max_Nm"], 2),
                _f(wr["min_hip_margin_deg"], 2), _f(wr["leg_target_mean_mm"], 1),
                f"{_f(wr['leg_left_min_mm'], 1)}/{_f(wr['leg_left_max_mm'], 1)}; "
                f"{_f(wr['leg_right_min_mm'], 1)}/{_f(wr['leg_right_max_mm'], 1)}",
                _f(wr["leg_avg_err_max_mm"], 2), _f(wr["leg_each_err_max_mm"], 2),
                _f(wr["unloaded_ms"], 1), _f(wr["stop_ms"], 1),
                _f(wr["yaw_err_absmax_deg"], 2),
            ])
    out.append(md_table(hdr, trs))
    out.append("")

    # ---- leg sweep ----
    out.append("## Fixed leg length: 0→3.0→stop at that leg length (leg starts 2 s before speed ramp)\n")
    hdr = ["leg mm", "stops", "stop ms", "before brake ms", "after brake ms",
           "stop first/last s", "min margin °", "peak tilt °", "peak pitch °",
           "hip N·m", "unloaded ms", "cruise err", "status", "fail"]
    trs = []
    for x in derived["leg_sweep"]:
        trs.append([
            x["leg_mm"], x["stop_joints"] or "—", _f(x["stop_ms"], 1),
            _f(x["stop_ms_before_brake"], 1), _f(x["stop_ms_after_brake"], 1),
            f"{_f(x['stop_first_s'], 2)}/{_f(x['stop_last_s'], 2)}",
            _f(x["min_hip_margin_deg"], 2), _f(x["peak_deg"], 2),
            _f(x["peak_pitch_deg"], 2), _f(x["peak_hip_Nm"], 2),
            _f(x["unloaded_ms"], 1), _f(x["cruise_err_mps"], 4),
            x["status"], x["fail_reasons"] or "—",
        ])
    out.append(md_table(hdr, trs))
    out.append("")
    out.append("Extra leg cases (105 mm at low speed / lowered during cruise then brake):\n")
    hdr = ["case", "stops", "stop ms", "before brake ms", "after brake ms",
           "stop first/last s", "min margin °", "peak tilt °", "peak pitch °",
           "status", "fail"]
    trs = []
    for x in derived["leg_extra"]:
        trs.append([
            x["name"], x["stop_joints"] or "—", _f(x["stop_ms"], 1),
            _f(x["stop_ms_before_brake"], 1), _f(x["stop_ms_after_brake"], 1),
            f"{_f(x['stop_first_s'], 2)}/{_f(x['stop_last_s'], 2)}",
            _f(x["min_hip_margin_deg"], 2), _f(x["peak_deg"], 2),
            _f(x["peak_pitch_deg"], 2), x["status"], x["fail_reasons"] or "—",
        ])
    out.append(md_table(hdr, trs))
    out.append("")

    # ---- interlock validation ----
    out.append("## Leg interlock validation (proposed firmware rule)\n")
    hdr = ["case", "stops", "stop ms (pre/post brake)", "min margin °",
           "peak tilt °", "peak pitch °", "unloaded ms", "leg avg hold mm",
           "leg each hold mm", "leg trans mm", "yaw ss °", "status", "fail"]
    trs = []
    for r in rows:
        if r["group"] != "interlock":
            continue
        trs.append([
            r["name"], r["stop_joints"] or "—",
            f"{_f(r.get('stop_ms_before_brake'), 1)}/{_f(r.get('stop_ms_after_brake'), 1)}",
            _f(r["min_hip_margin_deg"], 2), _f(r["peak_deg"], 2),
            _f(r["peak_pitch_deg"], 2), _f(r["unloaded_ms"], 1),
            _f(r.get("leg_avg_hold_max_mm"), 2),
            _f(r.get("leg_each_hold_max_mm"), 2),
            _f(r["leg_each_transient_max_mm"], 2),
            _f(r.get("yaw_err_steady_max_deg"), 2),
            r["status"], r["fail_reasons"] or "—",
        ])
    out.append(md_table(hdr, trs))
    out.append("")

    # ---- combo ----
    out.append("## Combined: 3.0 m/s + turn + leg 120→145→105→120 mm (brake 20 s)\n")
    hdr = ["case", "W rad/s", "unloaded ms", "unloaded pre-brake", "min margin °",
           "leg trans mm", "leg avg hold mm", "leg each hold mm",
           "yaw ss °", "yaw trans °", "yaw final °", "peak tilt °", "hip N·m",
           "rpm", "tail v", "stops", "status", "fail"]
    trs = []
    for r in rows:
        if r["group"] != "combo":
            continue
        trs.append([
            r["name"], _f(r["target_w_rad_s"], 2, plus=True),
            _f(r["unloaded_ms"], 1), _f(r.get("unloaded_ms_before_brake"), 1),
            _f(r["min_hip_margin_deg"], 2), _f(r["leg_each_transient_max_mm"], 2),
            _f(r.get("leg_avg_hold_max_mm"), 2), _f(r.get("leg_each_hold_max_mm"), 2),
            _f(r.get("yaw_err_steady_max_deg"), 2),
            _f(r.get("yaw_err_transient_max_deg"), 2),
            _f(r.get("yaw_err_final_max_deg"), 2), _f(r["peak_deg"], 2),
            _f(r["peak_hip_Nm"], 2), _f(r["peak_wheel_rpm"], 1),
            _f(r.get("stop_tail_v_max_0.5s_mps"), 4), r["stop_joints"] or "—",
            r["status"], r["fail_reasons"] or "—",
        ])
    out.append(md_table(hdr, trs))
    out.append("")

    # ---- combo window detail (unloaded attribution) ----
    out.append("Combo window detail (per-window unloaded / leg tracking / heading):\n")
    hdr = ["case", "window", "t (s)", "v mean", "unloaded ms", "tilt °",
           "margin °", "leg L/R mm", "leg avg err", "leg each err",
           "yaw err max °", "yaw rate err"]
    trs = []
    for r in rows:
        if r["group"] != "combo":
            continue
        for wr in wrows:
            if wr["case"] != r["name"]:
                continue
            trs.append([
                r["name"], wr["label"], f"{wr['t0']:.1f}–{wr['t1']:.1f}",
                _f(wr["v_mean_mps"], 4), _f(wr["unloaded_ms"], 1),
                _f(wr["tilt_max_deg"], 2), _f(wr["min_hip_margin_deg"], 2),
                f"{_f(wr['leg_left_min_mm'], 1)}/{_f(wr['leg_left_max_mm'], 1)}; "
                f"{_f(wr['leg_right_min_mm'], 1)}/{_f(wr['leg_right_max_mm'], 1)}",
                _f(wr["leg_avg_err_max_mm"], 2), _f(wr["leg_each_err_max_mm"], 2),
                _f(wr["yaw_err_absmax_deg"], 2), _f(wr["yaw_rate_err_rad_s"], 4),
            ])
    out.append(md_table(hdr, trs))
    out.append("")

    # ---- brake ----
    out.append("## Emergency deceleration / stopping\n")
    hdr = ["case", "brake t s", "cmd ramp s", "brake m", "t≤0.05 s", "t≤0.04 s",
           "rebound m/s (t s)", "tail v 0.5 s", "tail v 1 s", "v end",
           "peak tilt °", "hip N·m", "wheel N·m", "rpm", "unloaded ms",
           "stops", "status", "fail"]
    trs = []
    for r in rows:
        if r["group"] != "brake":
            continue
        trs.append([
            r["name"], _f(r.get("brake_t_s"), 2),
            _f(r.get("brake_cmd_ramp_s"), 2), _f(r.get("brake_m"), 3),
            _f(r.get("brake_t_0.05_s"), 2), _f(r.get("brake_t_0.04_s"), 2),
            f"{_f(r.get('stop_rebound_peak_mps'), 3)} ({_f(r.get('stop_rebound_t_s'), 2)})",
            _f(r.get("stop_tail_v_max_0.5s_mps"), 4),
            _f(r.get("stop_tail_v_max_1s_mps"), 4), _f(r.get("stop_v_end_mps"), 4),
            _f(r["peak_deg"], 2), _f(r["peak_hip_Nm"], 2),
            _f(r["peak_wheel_Nm"], 3), _f(r["peak_wheel_rpm"], 1),
            _f(r["unloaded_ms"], 1), r["stop_joints"] or "—",
            r["status"], r["fail_reasons"] or "—",
        ])
    out.append(md_table(hdr, trs))
    out.append("")

    # ---- 1.5 failure ----
    out.append("## 1.5 rad/s failure-mode observations\n")
    hdr = ["case", "status", "error @ s", "unloaded ms", "stops (ms)",
           "peak tilt°", "roll°", "leg trans mm", "leg avg hold mm",
           "yaw ss°", "yaw trans°", "stops first/last s", "fail"]
    trs = []
    for x in derived["turn15"]:
        r = by_name[x["name"]]
        trs.append([
            x["name"], x["status"], _f(x.get("error_at_s"), 2),
            _f(x.get("unloaded_ms"), 1),
            f"{x.get('stop_joints') or '—'} ({_f(x.get('stop_ms'), 1)})",
            _f(x.get("peak_deg"), 2), _f(x.get("peak_roll_deg"), 2),
            _f(x.get("leg_each_transient_max_mm"), 2),
            _f(x.get("leg_avg_hold_max_mm"), 2),
            _f(x.get("yaw_err_steady_max_deg"), 2),
            _f(x.get("yaw_err_transient_max_deg"), 2),
            f"{_f(x.get('stop_first_s'), 2)}/{_f(x.get('stop_last_s'), 2)}",
            x["fail_reasons"] or "—",
        ])
    out.append(md_table(hdr, trs))
    out.append("")

    # ---- fixed leg + turn ----
    out.append("## Turn with extreme fixed leg length (3.0 m/s, 5 s hold)\n")
    hdr = ["case", "W rad/s", "leg", "unloaded ms", "min margin °", "peak tilt °",
           "roll °", "leg each hold mm", "leg avg hold mm", "yaw ss °",
           "stops", "stop pre/post brake ms", "status", "fail"]
    trs = []
    for r in rows:
        if r["group"] != "turn_leg":
            continue
        leg = "105" if "leg105" in r["name"] else "145"
        trs.append([
            r["name"], _f(r["target_w_rad_s"], 2), leg,
            _f(r["unloaded_ms"], 1), _f(r["min_hip_margin_deg"], 2),
            _f(r["peak_deg"], 2), _f(r["peak_roll_deg"], 2),
            _f(r.get("leg_each_hold_max_mm"), 2), _f(r.get("leg_avg_hold_max_mm"), 2),
            _f(r.get("yaw_err_steady_max_deg"), 2), r["stop_joints"] or "—",
            f"{_f(r.get('stop_ms_before_brake'), 1)}/{_f(r.get('stop_ms_after_brake'), 1)}",
            r["status"], r["fail_reasons"] or "—",
        ])
    out.append(md_table(hdr, trs))
    out.append("")
    path.write_text("\n".join(out), encoding="utf-8")


# --------------------------------------------------------------------------
# Main
# --------------------------------------------------------------------------
def main(argv=None):
    ap = argparse.ArgumentParser(description="MuJoCo motion-envelope sweep (Full_Function_Demo)")
    ap.add_argument("--list", action="store_true", help="list case names and exit")
    ap.add_argument("--filter", action="append", default=[], help="substring filter (repeatable)")
    ap.add_argument("--jobs", type=int, default=1,
                    help="parallel worker processes; default 1 (sequential). "
                         "Process pools need local IPC and may be blocked by a sandbox; "
                         "the script falls back to sequential if the pool cannot start.")
    ap.add_argument("--out", default=str(HERE / "results" / "motion_sim"),
                    help="output directory")
    ap.add_argument("--no-tables", action="store_true", help="skip generated markdown tables")
    ap.add_argument("--trace", action="append", default=[],
                    help="dump the full per-tick trace CSV for matching case(s)")
    ap.add_argument("--reuse", action="store_true",
                    help="do not simulate; reload motion_sim_cases.csv / "
                         "motion_sim_windows.csv from --out and regenerate "
                         "the derived summary / tables (e.g. after changing a "
                         "cap formula or a report-only definition)")
    args = ap.parse_args(argv)
    try:
        sys.stdout.reconfigure(encoding="utf-8", errors="replace")
    except Exception:
        pass

    cases = build_cases()
    if args.filter:
        cases = [c for c in cases if any(f in c["name"] for f in args.filter)]
    if args.list:
        for c in cases:
            print(f"{c['name']:48s} {c['group']:10s} {c['duration']:5.1f}s  {c['description']}")
        print(f"{len(cases)} cases")
        return 0

    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=True)
    t_start = time.perf_counter()
    rows, wrows = [], []
    results = []
    reused = False
    old_meta = {}
    summary_path = out / "motion_sim_summary.json"
    if summary_path.is_file():
        try:
            old_meta = json.loads(summary_path.read_text(encoding="utf-8")).get("meta", {})
        except Exception:
            old_meta = {}
    if args.reuse:
        cases_path = out / "motion_sim_cases.csv"
        win_path = out / "motion_sim_windows.csv"
        if not cases_path.is_file() or not win_path.is_file():
            ap.error(f"--reuse needs {cases_path} and {win_path}")
        with cases_path.open(encoding="utf-8-sig") as f:
            rows = [{k: _coerce(v) for k, v in r.items()} for r in csv.DictReader(f)]
        with win_path.open(encoding="utf-8-sig") as f:
            wrows = [{k: _coerce(v) for k, v in r.items()} for r in csv.DictReader(f)]
        if args.filter:
            rows = [r for r in rows if any(f in r["name"] for f in args.filter)]
            names = {r["name"] for r in rows}
            wrows = [w for w in wrows if w["case"] in names]
        cases = []
        reused = True
        print(f"Reusing {len(rows)} saved case rows from {out} (no simulation)")
    else:
        print(f"Running {len(cases)} cases with {args.jobs} worker(s) -> {out}")
        pool = None
        if args.jobs > 1:
            try:
                pool = ProcessPoolExecutor(max_workers=args.jobs)
            except (PermissionError, OSError) as exc:
                print(f"WARNING: process pool unavailable ({exc}); running sequentially",
                      flush=True)
                pool = None
        if pool is not None:
            try:
                futs = [pool.submit(run_case, c) for c in cases]
                for i, fut in enumerate(futs):
                    row, wr = fut.result()
                    results.append((row, wr))
                    print(f"[{i + 1:2d}/{len(cases)}] {row['name']:46s} {row['status']:4s} "
                          f"unloaded={row.get('unloaded_ms') or 0:6.1f}ms stops={row.get('stop_ms') or 0:6.1f}ms "
                          f"tilt={row.get('peak_deg') or 0:5.2f} ({row['wall_s']:.2f}s)", flush=True)
            except (PermissionError, OSError) as exc:
                print(f"WARNING: process pool failed ({exc}); re-running sequentially",
                      flush=True)
                results = []
            finally:
                pool.shutdown(wait=True, cancel_futures=True)
        if not results:
            for i, c in enumerate(cases):
                row, wr = run_case(c)
                results.append((row, wr))
                print(f"[{i + 1:2d}/{len(cases)}] {row['name']:46s} {row['status']:4s} "
                      f"unloaded={row.get('unloaded_ms') or 0:6.1f}ms stops={row.get('stop_ms') or 0:6.1f}ms "
                      f"tilt={row.get('peak_deg') or 0:5.2f} ({row['wall_s']:.2f}s)", flush=True)
        for row, wr in results:
            rows.append(row)
            wrows.extend(wr)

        # optional full trace dump
        if args.trace:
            tdir = out / "traces"
            for c in cases:
                if not any(f in c["name"] for f in args.trace):
                    continue
                sim = run_sim(c)
                tdir.mkdir(parents=True, exist_ok=True)
                tpath = tdir / f"{c['name']}.csv"
                with tpath.open("w", newline="", encoding="utf-8-sig") as f:
                    w = csv.writer(f)
                    w.writerow(COLS)
                    w.writerows([[round(float(x), 6) for x in r] for r in sim.trace])
                print(f"trace -> {tpath}")

    validation = live_validation(rows)
    derived = derive(rows, wrows, validation)
    meta = {
        "script": str(Path(__file__).resolve()),
        "root": str(ROOT),
        "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
        "python": sys.version.split()[0],
        "platform": platform.platform(),
        "controller": "interactive.Simulation (velocity_weight=0.95, ACCEL=0.60, "
                      "turn slew 2.2 rad/s^2, leg slew 0.07 m/s, guards=False)",
        "motion_config": {
            "MOTION_SPEED_MAX": 3.0, "MOTION_SPEED_ACCEL": 0.60,
            "MOTION_TURN_MAX": "speed-dependent clamp(0.80-0.12*|v|, 0.45, 0.80) "
                               "(final firmware; was 1.50 in the initial config)",
            "MOTION_TURN_ACCEL": 2.2,
            "MOTION_LEG_MIN": "0.105 static / effective 0.120 while moving "
                              "(interlock; final firmware)",
            "MOTION_LEG_MAX": 0.145, "MOTION_LEG_RATE": 0.07,
            "MOTION_LEG_CENTER": 0.120,
            "MOTION_YAW_GAIN": 0.40, "MOTION_YAW_DAMP": 0.115,
            "MOTION_YAW_LIMIT": 0.36,
            "FIXED_POSITION_LIMIT": 0.45,
        },
        "criteria": CRITERIA,
        "report_only": REPORT_ONLY,
        "cases": len(rows),
        "wall_s": old_meta.get("wall_s") if reused else round(time.perf_counter() - t_start, 1),
        "reused_from_saved_csv": reused,
        "simulation_wall_s": old_meta.get("wall_s") if reused else round(time.perf_counter() - t_start, 1),
        "notes": [
            "interactive.py eases speed for |target|>2 m/s: 0.6 m/s^2 until "
            "|target|-0.45 m/s, then exponential with tau=0.75 s. "
            "The *_fwramp cases emulate the firmware's pure 0.6 m/s^2 linear ramp "
            "by boosting target_v by +0.45 m/s inside the existing ramp logic.",
            "Braking always uses the pure 0.6 m/s^2 approach (target 0), so the "
            "0.6 ramp 3.0->0 takes 5.0 s in the command; actual |v| settles later.",
            "unloaded_ms counts 0.5 ms physics substeps where min(wheel normal)<0.1 N, "
            "exactly like interactive.Simulation.step()/verify_speed.py.",
            "lower_leg = 105 mm gives only 6.75 deg static hip margin; 0.6 m/s^2 "
            "acceleration/braking leans ~8.2 deg at 120 mm.",
            "Low-load at 0.6-1.5 rad/s is intermittent single-substep contact-force "
            "dropouts on the inner wheel (leg tracking stays fine at 120 mm); at "
            "1.5 rad/s the inner wheel unloads ~19% of the time and the legs "
            "oscillate +/-9 mm (each-leg transient 18 mm); at 145 mm + 1.5 rad/s "
            "and at 3.4 m/s + 1.5 rad/s the oscillation diverges into a hip stop "
            "and a leg-length-out-of-stroke error.",
            "Follow-up cases added for the lead's questions: low/mid-speed turn "
            "matrix (v=0.5/0.8/1.0/1.5 m/s), final turn cap "
            "clamp(0.80-0.12*|v|, 0.45, 0.80), and the leg interlock "
            "(105 mm standing -> 120 mm before speed/turn, 120 mm while moving).",
        ],
    }
    summary = _clean({"meta": meta, "derived": derived, "results": rows})
    (out / "motion_sim_summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    write_csv(out / "motion_sim_cases.csv", rows)
    write_csv(out / "motion_sim_windows.csv", wrows)
    if validation.get("available"):
        write_csv(out / "motion_sim_live_validation.csv",
                  [{k: v for k, v in e.items() if k != "live_row"}
                   for e in validation["rows"] if "max_abs_diff" in e])
    if not args.no_tables:
        write_tables(out / "motion_sim_tables.md", rows, wrows, derived, validation)

    # console summary
    print(f"\nDone in {time.perf_counter() - t_start:.1f}s: "
          f"{derived['counts']['pass']} PASS / {derived['counts']['fail']} FAIL")
    print("Pass/fail by group:", {g: f"{v['pass']}/{v['total']}"
                                   for g, v in derived["counts"]["by_group"].items()})
    print("Max turn at 3.0 m/s passing both directions:",
          derived["turn30_max_passing_both_dirs_rad_s"])
    print("Max passing turn per speed:", derived["max_passing_w_per_speed"])
    print("Max zero-unloaded turn per speed:", derived["max_zero_unloaded_w_per_speed"])
    cap_rows = derived["turn_cap_formula"]["rows"]
    print("Final turn cap (0.80-0.12|v|, floor 0.45):",
          {r["v_mps"]: (r["cap_rad_s"], r["cap_evidence"]) for r in cap_rows})
    print("Final cap below tested PASS at all speeds:",
          all(r["cap_below_tested_pass"] for r in cap_rows))
    print("Leg sweep: max unsafe L =", derived["max_unsafe_leg_for_06_accel_brake_mm"],
          "min safe L =", derived["min_safe_leg_for_06_accel_brake_mm"])
    if validation.get("available"):
        rows_v = [e for e in validation["rows"] if "max_abs_diff" in e]
        print("live_speed.csv validation:", len(rows_v), "cases, max diff =",
              max((e["max_abs_diff"] for e in rows_v), default=None),
              "status match =", all(e["status_match"] for e in rows_v))
    print("Outputs:", out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
