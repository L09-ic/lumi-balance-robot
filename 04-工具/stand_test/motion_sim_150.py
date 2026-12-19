r"""Supplemental motion-envelope sweep for the 150 mm stance / faster yaw request.

This script reuses the existing ``motion_sim.py`` framework and the unchanged
``contact/interactive.py`` live controller.  It does NOT touch the original
112-case results in ``results/motion_sim``; all outputs go to
``results/motion_sim_150`` and the companion report is
``motion_sim_150_results.md``.

Question set (user R2 request, 2026-12-18):
  1. 150 mm stance: 0 -> 3.0 -> 0 m/s straight, compare with 120 mm.
  2. Pivot turn at 150 mm: w = 0.8/1.0/1.2/1.3/1.4/1.5/2.0, left and right.
  3. 150 mm speed x turn grid (left, 3.0 m/s both directions).
  4. 150 -> 160 -> 120 -> 150 mm leg changes (static and 3.0 m/s), 160/120
     acceleration/braking, 3.0 + 0.5 rad/s + leg sequence combo, and the
     120 mm moving lower limit from the 150 mm baseline.
  5. A faster speed-dependent turn cap recommendation (including pivot/low
     speed) with measured evidence; and any 150 mm-specific turn risk.

Notes:
  * ``Simulation.reset()`` starts at 120 mm; all 150/160 cases set
    ``target_length`` at t=0 and wait 2 s so the leg reaches the base height
    before the speed ramp starts.  The initial 120->base hip margin is
    therefore included in the generic ``min_hip_margin_deg``; the 150-specific
    tables use ``min_hip_margin_after_start_deg`` (t >= 2 s).
  * Speed/turn cases at 150 mm wait 2 s at 150 mm, then accelerate; the turn
    starts at 12 s and the pre-turn window is 11-12 s (9-10 s after speed
    start), so the cruise speed is fully settled as in the original 120 mm
    cases.
  * Pivot turns use target_v = 0 throughout; a nominal ``brake_t = 20 s`` is
    only used so the stop-tail metric looks at the settled last 0.5 s.
  * ``unloaded_ms`` is the same metric as in ``verify_speed.py`` (0.5 ms
    physics substeps with min wheel normal force < 0.1 N).
"""
from __future__ import annotations

import argparse
import csv
import json
import math
import platform
import sys
import time
from collections import OrderedDict
from pathlib import Path

import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
if str(HERE) not in sys.path:
    sys.path.insert(0, str(HERE))
if str(ROOT / "04-工具" / "wheel_sim" / "contact") not in sys.path:
    sys.path.insert(0, str(ROOT / "04-工具" / "wheel_sim" / "contact"))

import motion_sim as ms  # noqa: E402
from interactive import SPEED_LIMIT  # noqa: E402
from plant import DT, JOINT, RPM, R, RATED, UNLOADED, WHEEL_CAP  # noqa: E402

B150 = 0.150
B160 = 0.160
B120 = 0.120
PRE = 2.0                 # leg pre-settle before speed ramp at 150/160 mm
TURN_ON = 12.0            # turn start for speed x turn cases
TURN_OFF = 17.0
BRAKE_T = 19.0
TURN_DUR = 29.0
PIVOT_ON = 10.0
PIVOT_OFF = 15.0
PIVOT_BRAKE = 20.0
PIVOT_DUR = 27.0

# criteria copied/reused from motion_sim (kept in one place)
CRITERIA = dict(ms.CRITERIA)


def current_cap(v):
    """Cap currently in the firmware: clamp(0.80 - 0.12*|v|, 0.45, 0.80)."""
    return min(0.80, max(0.45, 0.80 - 0.12 * abs(v)))


def proposed_cap_value(v):
    """Faster cap fitted from the measured PASS points:
    turn_cap = clamp(1.00 - 0.20*|v|, 0.45, 1.00).
    Exact measured PASS points: v=0 (pivot 1.0), 0.5 (0.90), 1.0 (0.80),
    1.5 (0.70), 2.0 (0.60), 2.5 (0.50), 3.0 (0.45, both directions).
    """
    return round(min(1.00, max(0.45, 1.00 - 0.20 * abs(v))), 3)


def build_proposed_cap(turn_rows, pivot_rows):
    """Return proposed cap values for the speeds used in the tables."""
    speeds = (0.0, 0.25, 0.5, 0.75, 1.0, 1.25, 1.5, 1.75, 2.0, 2.25, 2.5,
              2.75, 3.0)
    return {v: proposed_cap_value(v) for v in speeds}


def make_case(name, group, desc, events, duration, *, target_v, target_w=None,
              leg_plan="150 mm", windows=(), brake_t=None, turn_on_t=None,
              turn_off_t=None, turn_steady=(), leg_holds=(), speed_start_t=0.0,
              analysis_start_t=2.0, check_turn_heading=None):
    spec = ms.case(
        name, group, desc, events, duration, target_v=target_v,
        target_w=target_w, leg_plan=leg_plan, windows=windows,
        brake_t=brake_t, turn_on_t=turn_on_t, turn_off_t=turn_off_t,
        turn_steady=turn_steady, leg_holds=leg_holds,
        speed_start_t=speed_start_t, check_turn_heading=check_turn_heading,
    )
    spec["analysis_start_t"] = float(analysis_start_t)
    return spec


def build_cases():
    cases = []

    # ------------------------------------------------------------------ 1. straight / control
    def straight(name, group, leg_mm, ramp, target=3.0, brake=13.0, dur=23.0,
                 desc=""):
        leg = leg_mm / 1000.0
        ev = [(0.0, "target_length", leg),
              (PRE, "linear_v" if ramp == "linear" else "target_v", target),
              (brake, "target_v", 0.0)]
        cases.append(make_case(
            name, group, desc, ev, dur, target_v=target,
            leg_plan=f"{leg_mm} mm",
            windows=[("cruise", brake - 1.0, brake, target)],
            brake_t=brake, speed_start_t=PRE, analysis_start_t=PRE,
            leg_holds=[(1.5, PRE, float(leg_mm)), (brake - 1.0, brake, float(leg_mm))],
        ))

    straight("control_120_3.0", "control", 120, "eased",
             desc="对照：120 mm 基线，0→3.0→0（sim 缓入；与旧 leg_sweep_120mm 同协议）")
    straight("control_120_3.0_fwramp", "control", 120, "linear",
             desc="对照：120 mm 基线，0→3.0→0（固件纯 0.6 线性斜坡）")
    straight("straight_150_3.0", "straight150", 150, "eased",
             desc="150 mm 常驻：0→3.0→0（sim 缓入）")
    straight("straight_150_3.0_fwramp", "straight150", 150, "linear",
             desc="150 mm 常驻：0→3.0→0（固件纯 0.6 线性斜坡）")
    straight("straight_150_3.0_rev_fwramp", "straight150", 150, "linear", target=-3.0,
             desc="150 mm 常驻：0→-3.0→0（固件纯 0.6 线性斜坡，反向对称性）")
    straight("leg_sweep_160mm", "sweep160", 160, "eased",
             desc="160 mm 上限：0→3.0→0（sim 缓入）")
    straight("leg_sweep_160mm_fwramp", "sweep160", 160, "linear",
             desc="160 mm 上限：0→3.0→0（固件纯 0.6 线性斜坡）")

    # ------------------------------------------------------------------ 2. pivot turns (150 mm)
    for w in (0.8, 1.0, 1.1, 1.2, 1.3, 1.4, 1.5, 2.0):
        for sign, tag in ((1, "L"), (-1, "R")):
            cases.append(make_case(
                f"pivot_150_w{w:.2f}_{tag}", "pivot150",
                f"原地转向：v=0，leg=150 mm，{sign * w:+.2f} rad/s（10–15 s），20 s 后观察尾速",
                [(0.0, "target_length", B150), (PIVOT_ON, "target_w", sign * w),
                 (PIVOT_OFF, "target_w", 0.0)],
                PIVOT_DUR, target_v=0.0, target_w=sign * w, leg_plan="150 mm",
                windows=[("pre", 9.0, 10.0, 0.0), ("steady", 13.0, 15.0, 0.0),
                         ("post", 16.0, 17.0, 0.0)],
                brake_t=PIVOT_BRAKE, turn_on_t=PIVOT_ON, turn_off_t=PIVOT_OFF,
                turn_steady=[(13.0, 15.0)],
                leg_holds=[(9.0, 10.0, 150.0), (13.0, 15.0, 150.0)],
                speed_start_t=0.0, analysis_start_t=PRE,
            ))

    # ------------------------------------------------------------------ 3. 150 mm speed x turn
    grid = OrderedDict((
        (0.5, (0.8, 0.9, 1.0, 1.1, 1.2, 1.5)),
        (1.0, (0.7, 0.8, 0.9, 1.0, 1.1, 1.2)),
        (1.5, (0.6, 0.7, 0.8, 0.9, 1.0)),
        (2.0, (0.55, 0.6, 0.65, 0.7, 0.75, 0.8)),
        (2.5, (0.45, 0.5, 0.55, 0.6, 0.65)),
        (3.0, (0.40, 0.45, 0.50, 0.55)),
    ))
    for v, ws in grid.items():
        for w in ws:
            signs = ((1, "L"), (-1, "R")) if v == 3.0 else ((1, "L"),)
            for sign, tag in signs:
                cases.append(make_case(
                    f"turn150_v{v:g}_w{w:g}_{tag}", "turn150",
                    f"150 mm：{v:g} m/s 巡航，12–17 s 转向 {sign * w:+.2f} rad/s，19 s 停车",
                    [(0.0, "target_length", B150), (PRE, "target_v", v),
                     (TURN_ON, "target_w", sign * w), (TURN_OFF, "target_w", 0.0),
                     (BRAKE_T, "target_v", 0.0)],
                    TURN_DUR, target_v=v, target_w=sign * w, leg_plan="150 mm",
                    windows=[("pre", TURN_ON - 1.0, TURN_ON, v),
                             ("steady", TURN_OFF - 2.0, TURN_OFF, v),
                             ("post", TURN_OFF + 1.0, BRAKE_T, v)],
                    brake_t=BRAKE_T, turn_on_t=TURN_ON, turn_off_t=TURN_OFF,
                    turn_steady=[(TURN_OFF - 2.0, TURN_OFF)],
                    leg_holds=[(TURN_ON - 1.0, TURN_ON, 150.0),
                               (TURN_OFF - 2.0, TURN_OFF, 150.0)],
                    speed_start_t=PRE, analysis_start_t=PRE,
                ))

    # ------------------------------------------------------------------ 3b. proposed-cap exact points
    # Exact points of the proposed cap clamp(1.00 - 0.20*|v|, 0.45, 1.00):
    # intermediate speeds (left) and right-direction checks at the main speeds.
    capcheck = [
        (0.25, 0.95, 1, "L"), (0.75, 0.85, 1, "L"), (1.25, 0.75, 1, "L"),
        (1.75, 0.65, 1, "L"), (2.25, 0.55, 1, "L"), (2.75, 0.45, 1, "L"),
        (0.5, 0.90, -1, "R"), (1.0, 0.80, -1, "R"), (1.5, 0.70, -1, "R"),
        (2.0, 0.60, -1, "R"), (2.5, 0.50, -1, "R"),
    ]
    for v, w, sign, tag in capcheck:
        cases.append(make_case(
            f"capcheck_v{v:g}_w{w:g}_{tag}", "capcheck",
            f"新 cap 验证点：150 mm，{v:g} m/s + {sign * w:+.2f} rad/s（{'左' if sign > 0 else '右'}转）",
            [(0.0, "target_length", B150), (PRE, "target_v", v),
             (TURN_ON, "target_w", sign * w), (TURN_OFF, "target_w", 0.0),
             (BRAKE_T, "target_v", 0.0)],
            TURN_DUR, target_v=v, target_w=sign * w, leg_plan="150 mm",
            windows=[("pre", TURN_ON - 1.0, TURN_ON, v),
                     ("steady", TURN_OFF - 2.0, TURN_OFF, v),
                     ("post", TURN_OFF + 1.0, BRAKE_T, v)],
            brake_t=BRAKE_T, turn_on_t=TURN_ON, turn_off_t=TURN_OFF,
            turn_steady=[(TURN_OFF - 2.0, TURN_OFF)],
            leg_holds=[(TURN_ON - 1.0, TURN_ON, 150.0),
                       (TURN_OFF - 2.0, TURN_OFF, 150.0)],
            speed_start_t=PRE, analysis_start_t=PRE,
        ))

    # ------------------------------------------------------------------ 4. leg adjustments / 120 lower limit
    cases.append(make_case(
        "leg_static_150_160_120_150", "leg150",
        "静止腿长调整：150→160（2 s）→120（5 s）→150（8 s），0.07 m/s 斜坡",
        [(0.0, "target_length", B150), (2.0, "target_length", B160),
         (5.0, "target_length", B120), (8.0, "target_length", B150)],
        12.0, target_v=0.0, leg_plan="150→160→120→150 mm",
        windows=[("hold_150a", 1.5, 2.0, 0.0), ("hold_160", 3.5, 5.0, 0.0),
                 ("hold_120", 6.5, 8.0, 0.0), ("hold_150b", 10.0, 12.0, 0.0)],
        leg_holds=[(1.5, 2.0, 150.0), (3.5, 5.0, 160.0),
                   (6.5, 8.0, 120.0), (10.0, 12.0, 150.0)],
        speed_start_t=0.0, analysis_start_t=PRE,
    ))
    cases.append(make_case(
        "leg_cruise_150_160_120_150", "leg150",
        "3.0 m/s 巡航腿长调整：150→160（12 s）→120（14.5 s）→150（17.5 s），22 s 停车",
        [(0.0, "target_length", B150), (PRE, "target_v", 3.0),
         (12.0, "target_length", B160), (14.5, "target_length", B120),
         (17.5, "target_length", B150), (22.0, "target_v", 0.0)],
        32.0, target_v=3.0, leg_plan="150→160→120→150 mm",
        windows=[("pre_150", 11.0, 12.0, 3.0), ("hold_160", 13.5, 14.5, 3.0),
                 ("hold_120", 16.0, 17.5, 3.0), ("hold_150", 19.5, 22.0, 3.0)],
        brake_t=22.0, speed_start_t=PRE, analysis_start_t=PRE,
        leg_holds=[(11.0, 12.0, 150.0), (13.5, 14.5, 160.0),
                   (16.0, 17.5, 120.0), (19.5, 22.0, 150.0)],
    ))
    cases.append(make_case(
        "base150_lower120_accel_brake", "leg150",
        "150 基线降到运动下限 120：2 s 目标 120，3 s 起 0→3.0→0（14 s 停车）",
        [(0.0, "target_length", B150), (PRE, "target_length", B120),
         (3.0, "target_v", 3.0), (14.0, "target_v", 0.0)],
        24.0, target_v=3.0, leg_plan="150→120 mm 后行驶",
        windows=[("cruise_120", 13.0, 14.0, 3.0)],
        brake_t=14.0, speed_start_t=3.0, analysis_start_t=3.0,
        leg_holds=[(1.5, 2.0, 150.0), (13.0, 14.0, 120.0)],
    ))
    cases.append(make_case(
        "base150_cruise_lower120_brake", "leg150",
        "150 巡航中降到 120（11 s），14 s 在 120 制动（运动下限 120 验证）",
        [(0.0, "target_length", B150), (PRE, "target_v", 3.0),
         (11.0, "target_length", B120), (14.0, "target_v", 0.0)],
        24.0, target_v=3.0, leg_plan="150→120 mm 后制动",
        windows=[("cruise_150", 10.0, 11.0, 3.0), ("cruise_120", 13.0, 14.0, 3.0)],
        brake_t=14.0, speed_start_t=PRE, analysis_start_t=PRE,
        leg_holds=[(10.0, 11.0, 150.0), (13.0, 14.0, 120.0)],
    ))

    # ------------------------------------------------------------------ 5. combo 150 + 0.5 turn + leg sequence
    for w, sign, tag in ((0.50, 1, "L"), (0.50, -1, "R"),
                         (0.45, 1, "L"), (0.45, -1, "R")):
        cases.append(make_case(
            f"combo_150_turn{w:.2f}_{tag}_leg_150_160_120_150", "combo150",
            f"组合：3.0 m/s + {sign * w:+.2f} rad/s 转向（12–21 s）+ 腿长 150→160（13 s）→120（16 s）→150（19 s），22 s 停车",
            [(0.0, "target_length", B150), (PRE, "target_v", 3.0),
             (12.0, "target_w", sign * w),
             (13.0, "target_length", B160), (16.0, "target_length", B120),
             (19.0, "target_length", B150), (21.0, "target_w", 0.0),
             (22.0, "target_v", 0.0)],
            32.0, target_v=3.0, target_w=sign * w,
            leg_plan="150→160→120→150 mm",
            windows=[("straight_150", 11.0, 12.0, 3.0),
                     ("turn_160", 14.0, 16.0, 3.0),
                     ("turn_120", 17.0, 19.0, 3.0),
                     ("turn_150", 20.0, 21.0, 3.0),
                     ("post", 21.5, 22.0, 3.0)],
            brake_t=22.0, turn_on_t=12.0, turn_off_t=21.0,
            turn_steady=[(14.0, 16.0), (17.0, 19.0), (20.0, 21.0)],
            leg_holds=[(11.0, 12.0, 150.0), (14.0, 16.0, 160.0),
                       (17.0, 19.0, 120.0), (20.0, 21.0, 150.0)],
            speed_start_t=PRE, analysis_start_t=PRE,
        ))
    return cases


# --------------------------------------------------------------------------
# Run + augment
# --------------------------------------------------------------------------
def augment(spec, row, sim):
    """Add 150 mm-specific metrics derived from the full per-tick trace."""
    a = np.asarray(sim.trace, dtype=float) if sim.trace else np.empty((0, len(ms.COLS)))
    if not len(a):
        return row
    z = {k: a[:, i] for i, k in enumerate(ms.COLS)}
    t = z["s"]
    t0 = float(spec.get("analysis_start_t", 0.0))
    m = t >= t0 - 1e-9
    row["analysis_start_s"] = ms._num(t0)
    if m.any():
        row["min_hip_margin_after_start_deg"] = ms._num(z["hip_margin_deg"][m].min())
        row["peak_leg_after_start_deg"] = ms._num(abs(z["leg_deg"][m]).max())
        row["peak_pitch_after_start_deg"] = ms._num(abs(z["pitch_deg"][m]).max())
        row["peak_roll_after_start_deg"] = ms._num(abs(z["roll_deg"][m]).max())
        row["peak_deg_after_start"] = ms._num(max(
            abs(z["leg_deg"][m]).max(), abs(z["pitch_deg"][m]).max(),
            abs(z["roll_deg"][m]).max()))
        row["leg_min_after_start_mm"] = ms._num(min(z["left_mm"][m].min(),
                                                     z["right_mm"][m].min()))
        row["leg_max_after_start_mm"] = ms._num(max(z["left_mm"][m].max(),
                                                     z["right_mm"][m].max()))
        row["unloaded_ms_after_start"] = ms._num(float(z["unloaded_ms_tick"][m].sum()))
    # low-load attribution around the turn
    if spec["turn_on_t"] is not None:
        ton, toff = spec["turn_on_t"], spec["turn_off_t"]
        entry = (t >= ton - 1e-9) & (t < ton + 3.0 - 1e-9)
        steady = np.zeros(len(t), dtype=bool)
        for a0, b0 in (spec["turn_steady"] or [(toff - 2.0, toff)]):
            steady |= ms._window_mask(t, a0, b0)
        exit_ = (t >= toff - 1e-9) & (t < toff + 1.5 - 1e-9)
        post = (t >= toff + 1.5 - 1e-9)
        row["unloaded_entry_ms"] = ms._num(float(z["unloaded_ms_tick"][entry].sum()))
        row["unloaded_steady_ms"] = ms._num(float(z["unloaded_ms_tick"][steady].sum()))
        row["unloaded_exit_ms"] = ms._num(float(z["unloaded_ms_tick"][exit_].sum()))
        row["unloaded_post_ms"] = ms._num(float(z["unloaded_ms_tick"][post].sum()))
        if entry.any():
            row["yaw_err_entry_max_deg"] = ms._num(abs(z["yaw_err_deg"][entry]).max())
    return row


def run_case(spec):
    t0 = time.perf_counter()
    sim = ms.run_sim(spec)
    row, wrows = ms.analyze(spec, sim)
    row = augment(spec, row, sim)
    row["wall_s"] = round(time.perf_counter() - t0, 3)
    return row, wrows


# --------------------------------------------------------------------------
# Derived summaries
# --------------------------------------------------------------------------
def _by_name(rows):
    return {r["name"]: r for r in rows}


def _pass_both(pair):
    return bool(pair.get("L") and pair.get("R")
                and pair["L"]["status"] == "PASS" and pair["R"]["status"] == "PASS")


def derive(rows, wrows):
    by = _by_name(rows)
    groups = {}
    for r in rows:
        groups.setdefault(r["group"], []).append(r)

    # straight / control / 160 comparison, ordered
    order = [
        "control_120_3.0", "control_120_3.0_fwramp",
        "straight_150_3.0", "straight_150_3.0_fwramp", "straight_150_3.0_rev_fwramp",
        "leg_sweep_160mm", "leg_sweep_160mm_fwramp",
    ]
    straight = []
    for n in order:
        r = by.get(n)
        if r is None:
            continue
        straight.append({k: r.get(k) for k in (
            "name", "group", "leg_plan", "status", "fail_reasons",
            "cruise_v_mean_mps", "speed_err_max_mps", "accel_v_peak_mps",
            "accel_t_cmd_0.04_s", "accel_t_cmd_target_s",
            "accel_t_actual_cross_s", "accel_t_actual_settle_s",
            "peak_deg", "peak_leg_deg", "peak_pitch_deg", "peak_roll_deg",
            "peak_pitch_after_start_deg", "min_hip_margin_deg",
            "min_hip_margin_after_start_deg", "peak_hip_Nm", "peak_wheel_Nm",
            "peak_wheel_rpm", "brake_cmd_ramp_s", "brake_m", "brake_t_0.05_s",
            "brake_t_0.04_s", "stop_rebound_peak_mps", "stop_tail_v_max_0.5s_mps",
            "unloaded_ms", "stop_joints", "stop_ms",
        )})

    # pivot: w -> L/R
    pivot_map = {}
    for r in groups.get("pivot150", []):
        w = round(abs(r["target_w_rad_s"]), 2)
        pivot_map.setdefault(w, {})["L" if r["target_w_rad_s"] > 0 else "R"] = r
    pivot = []
    max_pivot_both = None
    max_pivot_zero = None
    for w in sorted(pivot_map):
        pair = pivot_map[w]
        l, rr = pair.get("L"), pair.get("R")
        both = _pass_both(pair)
        zero = bool(l and rr and l["status"] == "PASS" and rr["status"] == "PASS"
                    and (l["unloaded_ms"] or 0) == 0.0 and (rr["unloaded_ms"] or 0) == 0.0)
        if both:
            max_pivot_both = w
        if zero:
            max_pivot_zero = w
        pivot.append({
            "w_rad_s": w,
            "unloaded_L_ms": l["unloaded_ms"] if l else None,
            "unloaded_R_ms": rr["unloaded_ms"] if rr else None,
            "unloaded_steady_L_ms": l.get("unloaded_steady_ms") if l else None,
            "unloaded_entry_L_ms": l.get("unloaded_entry_ms") if l else None,
            "unloaded_exit_L_ms": l.get("unloaded_exit_ms") if l else None,
            "status_L": l["status"] if l else None,
            "status_R": rr["status"] if rr else None,
            "yaw_ss_L": l.get("yaw_err_steady_max_deg") if l else None,
            "yaw_tr_L": l.get("yaw_err_transient_max_deg") if l else None,
            "yaw_final_L": l.get("yaw_err_final_max_deg") if l else None,
            "rate_err_L": l.get("yaw_rate_err_steady_rad_s") if l else None,
            "min_margin_after_L": l.get("min_hip_margin_after_start_deg") if l else None,
            "leg_trans_L": l.get("leg_each_transient_max_mm") if l else None,
            "fail_L": l["fail_reasons"] if l else None,
            "fail_R": rr["fail_reasons"] if rr else None,
            "both_pass": both,
        })

    # speed x turn grid
    cell = {}
    for r in groups.get("turn150", []):
        v = round(r["target_v_mps"], 2)
        w = round(abs(r["target_w_rad_s"]), 3)
        dirn = "L" if r["target_w_rad_s"] > 0 else "R"
        cell.setdefault((v, w), {})[dirn] = r
    speeds = sorted({v for v, _ in cell})
    ws_all = sorted({w for _, w in cell})
    max_pass = {}
    max_zero = {}
    speed_rows = []
    for v in speeds:
        ws = sorted(w for vv, w in cell if vv == v)
        passing, zero = [], []
        for w in ws:
            pair = cell[(v, w)]
            if v == 3.0:
                ok = _pass_both(pair)
                z = ok and all((r["unloaded_ms"] or 0) == 0.0 for r in pair.values())
            else:
                r = pair.get("L")
                ok = bool(r and r["status"] == "PASS")
                z = bool(ok and (r["unloaded_ms"] or 0) == 0.0)
            if ok:
                passing.append(w)
            if z:
                zero.append(w)
        max_pass[v] = max(passing) if passing else None
        max_zero[v] = max(zero) if zero else None
        speed_rows.append({
            "v_mps": v,
            "cases": [{
                "w_rad_s": w,
                "dirs_tested": "".join(sorted(cell[(v, w)])),
                "status": ("PASS" if (v == 3.0 and _pass_both(cell[(v, w)]))
                           else (cell[(v, w)].get("L", {}).get("status") if v != 3.0 else "FAIL")),
                "unloaded_ms": ("/".join(str(cell[(v, w)][d]["unloaded_ms"]) for d in sorted(cell[(v, w)]))),
                "min_margin_after_deg": (cell[(v, w)].get("L", {}).get("min_hip_margin_after_start_deg")),
                "leg_transient_mm": (cell[(v, w)].get("L", {}).get("leg_each_transient_max_mm")),
                "yaw_ss_deg": (cell[(v, w)].get("L", {}).get("yaw_err_steady_max_deg")),
                "yaw_tr_deg": (cell[(v, w)].get("L", {}).get("yaw_err_transient_max_deg")),
                "fail_reasons": (cell[(v, w)].get("L", {}).get("fail_reasons")),
            } for w in ws],
            "max_passing_w": max_pass[v],
            "max_zero_unloaded_w": max_zero[v],
            "current_cap": round(current_cap(v), 3),
        })

    # proposed cap and exact-point verification ---------------------------
    proposed = build_proposed_cap(rows, pivot)

    def exact_rows(v, cap):
        found = []
        if v == 0.0:
            pair = pivot_map.get(round(cap, 2), {})
            found = [pair.get("L"), pair.get("R")]
        else:
            key = (round(v, 2), round(cap, 3))
            if key in cell:
                found += list(cell[key].values())
            for r in groups.get("capcheck", []):
                if (abs(r["target_v_mps"] - v) < 1e-9
                        and abs(abs(r["target_w_rad_s"]) - cap) < 1e-9):
                    found.append(r)
        return [r for r in found if r is not None]

    proposed_checks = []
    for v in sorted(proposed):
        cap = proposed[v]
        rows_exact = exact_rows(v, cap)
        by_dir = {("L" if r["target_w_rad_s"] > 0 else "R"): r for r in rows_exact}
        ok = bool(rows_exact) and all(r["status"] == "PASS" for r in rows_exact)
        proposed_checks.append({
            "v_mps": v,
            "cap_rad_s": cap,
            "tested_dirs": "".join(sorted(by_dir)),
            "status": "PASS" if ok else ("FAIL" if rows_exact else "untested"),
            "unloaded_ms": ", ".join(f"{d}:{by_dir[d]['unloaded_ms']}"
                                     for d in sorted(by_dir)),
            "entry_ms": ", ".join(f"{d}:{by_dir[d].get('unloaded_entry_ms')}"
                                  for d in sorted(by_dir)),
            "margin_after_deg": (min(by_dir[d].get("min_hip_margin_after_start_deg")
                                     for d in by_dir) if by_dir else None),
            "yaw_ss_deg": (max(by_dir[d].get("yaw_err_steady_max_deg")
                               for d in by_dir) if by_dir else None),
            "fail_reasons": "; ".join(f"{d}:{by_dir[d]['fail_reasons']}"
                                      for d in sorted(by_dir)
                                      if by_dir[d]["fail_reasons"] or ""),
            "rows": [r["name"] for r in rows_exact],
        })
    proposed_all_pass = all(x["status"] == "PASS" for x in proposed_checks)

    capcheck_rows = []
    for r in groups.get("capcheck", []):
        capcheck_rows.append({k: r.get(k) for k in (
            "name", "target_v_mps", "target_w_rad_s", "status", "fail_reasons",
            "unloaded_ms", "unloaded_entry_ms", "unloaded_steady_ms",
            "unloaded_exit_ms", "min_hip_margin_after_start_deg",
            "yaw_err_steady_max_deg", "yaw_err_transient_max_deg",
            "yaw_rate_err_steady_rad_s", "leg_each_transient_max_mm",
            "peak_hip_Nm", "peak_wheel_rpm",
        )})
        capcheck_rows[-1]["direction"] = "L" if r["target_w_rad_s"] > 0 else "R"

    # cap comparison table incl. pivot v=0 (main measured speeds)
    main_speeds = [0.0] + [s["v_mps"] for s in speed_rows]
    cap_rows = []
    for v in main_speeds:
        mp = max_pivot_both if v == 0.0 else max_pass[v]
        mz = max_pivot_zero if v == 0.0 else max_zero[v]
        chk = next(x for x in proposed_checks if abs(x["v_mps"] - v) < 1e-9)
        cap_rows.append({
            "v_mps": v,
            "max_passing_w": mp,
            "max_zero_unloaded_w": mz,
            "current_cap": round(current_cap(v), 3),
            "current_cap_pass": mp is not None and current_cap(v) <= mp + 1e-9,
            "proposed_cap": proposed_cap_value(v),
            "proposed_cap_pass": chk["status"] == "PASS",
            "proposed_test_dirs": chk["tested_dirs"],
            "proposed_unloaded_ms": chk["unloaded_ms"],
            "proposed_status": chk["status"],
            "proposed_fail": chk["fail_reasons"],
        })

    # leg static / cruise window rows
    leg_windows = []
    for r in groups.get("leg150", []):
        if r["name"] not in ("leg_static_150_160_120_150", "leg_cruise_150_160_120_150"):
            continue
        for wr in wrows:
            if wr["case"] == r["name"]:
                wr2 = dict(wr)
                wr2["status"] = r["status"]
                leg_windows.append(wr2)

    leg_extra = []
    for n in ("base150_lower120_accel_brake", "base150_cruise_lower120_brake"):
        r = by.get(n)
        if r:
            leg_extra.append({k: r.get(k) for k in (
                "name", "status", "fail_reasons", "stop_joints", "stop_ms",
                "stop_ms_before_brake", "stop_ms_after_brake", "min_hip_margin_deg",
                "min_hip_margin_after_start_deg", "peak_deg", "peak_pitch_deg",
                "leg_each_transient_max_mm", "leg_avg_hold_max_mm",
                "leg_each_hold_max_mm", "unloaded_ms", "speed_err_max_mps",
                "brake_m", "brake_t_0.05_s", "stop_tail_v_max_0.5s_mps",
            )})

    combo = []
    for r in groups.get("combo150", []):
        combo.append({k: r.get(k) for k in (
            "name", "status", "fail_reasons", "target_w_rad_s", "unloaded_ms",
            "unloaded_entry_ms", "unloaded_steady_ms", "unloaded_exit_ms",
            "unloaded_post_ms", "min_hip_margin_deg",
            "min_hip_margin_after_start_deg", "peak_deg", "peak_hip_Nm",
            "peak_wheel_rpm", "leg_each_transient_max_mm",
            "leg_avg_hold_max_mm", "leg_each_hold_max_mm",
            "yaw_err_steady_max_deg", "yaw_err_transient_max_deg",
            "yaw_err_final_max_deg", "stop_joints", "stop_ms",
            "stop_tail_v_max_0.5s_mps", "brake_m",
        )})
    combo_windows = [wr for wr in wrows if wr["case"].startswith("combo_150_")]

    return {
        "straight": straight,
        "pivot": pivot,
        "pivot_max_passing_both_dirs_rad_s": max_pivot_both,
        "pivot_max_zero_unloaded_both_dirs_rad_s": max_pivot_zero,
        "turn150": speed_rows,
        "max_passing_per_speed": max_pass,
        "max_zero_unloaded_per_speed": max_zero,
        "cap_rows": cap_rows,
        "proposed_cap": proposed,
        "proposed_formula": "clamp(1.00 - 0.20*|v|, 0.45, 1.00)",
        "proposed_checks": proposed_checks,
        "proposed_cap_all_pass": proposed_all_pass,
        "capcheck_rows": capcheck_rows,
        "leg_windows": leg_windows,
        "leg_extra": leg_extra,
        "combo": combo,
        "combo_windows": combo_windows,
        "counts": {
            "total": len(rows),
            "pass": sum(r["status"] == "PASS" for r in rows),
            "fail": sum(r["status"] == "FAIL" for r in rows),
            "by_group": {g: {"total": len(v), "pass": sum(r["status"] == "PASS" for r in v)}
                         for g, v in sorted(groups.items())},
        },
    }


# --------------------------------------------------------------------------
# Tables
# --------------------------------------------------------------------------
def _f(x, nd=2, plus=False):
    return ms._f(x, nd, plus)


def write_tables(path, rows, wrows, derived):
    by = _by_name(rows)
    out = []
    out.append("# 150 mm stance / faster yaw envelope — generated tables\n")
    out.append("Generated by `04-工具/stand_test/motion_sim_150.py`; "
               "values are copied from `motion_sim_150_cases.csv` / "
               "`motion_sim_150_windows.csv`.\n")

    # 1. straight / control / 160
    out.append("## 1. Straight 0→3.0→0 comparison (120 vs 150 vs 160 mm)\n")
    hdr = ["case", "leg", "ramp", "cruise v", "v err", "cmd 0.04 s", "cmd 0.001 s",
           "actual cross s", "settle s", "v peak", "peak tilt °", "peak pitch °",
           "margin after start °", "hip N·m", "wheel N·m", "rpm", "brake m",
           "t≤0.05 s", "t≤0.04 s", "rebound m/s", "tail v", "unloaded ms",
           "stops", "status", "fail"]
    trs = []
    for x in derived["straight"]:
        ramp = "0.6 linear" if "fwramp" in x["name"] else "sim eased"
        trs.append([
            x["name"], x["leg_plan"], ramp, _f(x["cruise_v_mean_mps"], 4),
            _f(x["speed_err_max_mps"], 4), _f(x["accel_t_cmd_0.04_s"], 2),
            _f(x["accel_t_cmd_target_s"], 2), _f(x["accel_t_actual_cross_s"], 2),
            _f(x["accel_t_actual_settle_s"], 2), _f(x["accel_v_peak_mps"], 4),
            _f(x["peak_deg"], 2), _f(x["peak_pitch_after_start_deg"], 2),
            _f(x["min_hip_margin_after_start_deg"], 2), _f(x["peak_hip_Nm"], 2),
            _f(x["peak_wheel_Nm"], 3), _f(x["peak_wheel_rpm"], 1),
            _f(x["brake_m"], 3), _f(x["brake_t_0.05_s"], 2),
            _f(x["brake_t_0.04_s"], 2), _f(x["stop_rebound_peak_mps"], 3),
            _f(x["stop_tail_v_max_0.5s_mps"], 4), _f(x["unloaded_ms"], 1),
            x["stop_joints"] or "—", x["status"], x["fail_reasons"] or "—",
        ])
    out.append(ms.md_table(hdr, trs))
    out.append("")

    # 2. pivot
    out.append("## 2. Pivot turns at 150 mm (v=0; 10–15 s; 27 s end)\n")
    hdr = ["w rad/s", "unloaded L ms", "unloaded R ms", "steady L ms",
           "entry L ms", "exit L ms", "status L", "status R", "yaw ss L°",
           "yaw tr L°", "rate err L", "margin after L°", "leg trans L mm",
           "fail"]
    trs = []
    for x in derived["pivot"]:
        fail = "; ".join(s for s in (x["fail_L"], x["fail_R"]) if s) or "—"
        trs.append([
            f"{x['w_rad_s']:.2f}", _f(x["unloaded_L_ms"], 1),
            _f(x["unloaded_R_ms"], 1), _f(x["unloaded_steady_L_ms"], 1),
            _f(x["unloaded_entry_L_ms"], 1), _f(x["unloaded_exit_L_ms"], 1),
            x["status_L"], x["status_R"], _f(x["yaw_ss_L"], 2),
            _f(x["yaw_tr_L"], 2), _f(x["rate_err_L"], 5),
            _f(x["min_margin_after_L"], 2), _f(x["leg_trans_L"], 2), fail,
        ])
    out.append(ms.md_table(hdr, trs))
    out.append("")

    # 3. speed x turn pivot
    out.append("## 3. 150 mm speed × turn grid (left turn; 3.0 m/s both directions)\n")
    grid_ws = sorted({c["w_rad_s"] for s in derived["turn150"] for c in s["cases"]})
    cell = {}
    for s in derived["turn150"]:
        for c in s["cases"]:
            cell[(s["v_mps"], c["w_rad_s"])] = c
    cap_by_v = {x["v_mps"]: x for x in derived["cap_rows"]}
    trs = []
    for s in derived["turn150"]:
        v = s["v_mps"]
        line = [f"{v:g}"]
        for w in grid_ws:
            c = cell.get((v, w))
            line.append(f"{c['status']} ({c['unloaded_ms']})" if c else "—")
        line.append(_f(s["max_passing_w"], 2))
        line.append(_f(s["max_zero_unloaded_w"], 2))
        cap = cap_by_v.get(v, {})
        line.append(_f(cap.get("current_cap"), 2))
        line.append(_f(cap.get("proposed_cap"), 2))
        trs.append(line)
    out.append(ms.md_table(["v m/s"] + [f"{w:g}" for w in grid_ws]
                           + ["max PASS w", "max 0ms w", "current cap",
                              "proposed cap"], trs))
    out.append("\nCell = status (unloaded ms; 3.0 m/s shows L/R); only tested "
               "combinations shown. Pivot v=0 is in section 2.\n")

    # 4. required speed x turn detail
    out.append("### 4. Detailed 150 mm speed × turn rows\n")
    hdr = ["case", "v", "w", "dir", "unloaded ms", "entry ms", "steady ms",
           "exit ms", "status", "yaw ss°", "yaw tr°", "rate err", "margin after°",
           "leg trans mm", "hip N·m", "rpm", "fail"]
    trs = []
    for r in rows:
        if r["group"] != "turn150":
            continue
        trs.append([
            r["name"], f"{r['target_v_mps']:g}", f"{abs(r['target_w_rad_s']):g}",
            "L" if r["target_w_rad_s"] > 0 else "R",
            _f(r["unloaded_ms"], 1), _f(r.get("unloaded_entry_ms"), 1),
            _f(r.get("unloaded_steady_ms"), 1), _f(r.get("unloaded_exit_ms"), 1),
            r["status"], _f(r.get("yaw_err_steady_max_deg"), 2),
            _f(r.get("yaw_err_transient_max_deg"), 2),
            _f(r.get("yaw_rate_err_steady_rad_s"), 5),
            _f(r.get("min_hip_margin_after_start_deg"), 2),
            _f(r.get("leg_each_transient_max_mm"), 2),
            _f(r["peak_hip_Nm"], 2), _f(r["peak_wheel_rpm"], 1),
            r["fail_reasons"] or "—",
        ])
    out.append(ms.md_table(hdr, trs))
    out.append("")

    # 5. leg windows (static + cruise)
    out.append("## 5. Leg changes 150→160→120→150 mm (static and 3.0 m/s)\n")
    hdr = ["case", "window", "t (s)", "v mean", "tilt °", "hip N·m",
           "margin °", "target mm", "leg L/R mm", "leg avg err", "leg each err",
           "unloaded ms", "stops ms", "yaw err °"]
    trs = []
    for w in derived["leg_windows"]:
        trs.append([
            w["case"], w["label"], f"{w['t0']:.1f}–{w['t1']:.1f}",
            _f(w["v_mean_mps"], 4), _f(w["tilt_max_deg"], 3),
            _f(w["hip_max_Nm"], 2), _f(w["min_hip_margin_deg"], 2),
            _f(w["leg_target_mean_mm"], 1),
            f"{_f(w['leg_left_min_mm'], 1)}/{_f(w['leg_left_max_mm'], 1)}; "
            f"{_f(w['leg_right_min_mm'], 1)}/{_f(w['leg_right_max_mm'], 1)}",
            _f(w["leg_avg_err_max_mm"], 2), _f(w["leg_each_err_max_mm"], 2),
            _f(w["unloaded_ms"], 1), _f(w["stop_ms"], 1),
            _f(w["yaw_err_absmax_deg"], 2),
        ])
    out.append(ms.md_table(hdr, trs))
    out.append("")
    out.append("### 6. 120 mm moving lower limit from the 150 mm baseline\n")
    hdr = ["case", "stops", "stop ms", "min margin°", "margin after start°",
           "peak tilt°", "peak pitch°", "leg trans mm", "leg avg hold mm",
           "leg each hold mm", "unloaded ms", "speed err", "brake m",
           "t≤0.05 s", "tail v", "status", "fail"]
    trs = []
    for x in derived["leg_extra"]:
        trs.append([
            x["name"], x["stop_joints"] or "—", _f(x["stop_ms"], 1),
            _f(x["min_hip_margin_deg"], 2),
            _f(x["min_hip_margin_after_start_deg"], 2),
            _f(x["peak_deg"], 2), _f(x["peak_pitch_deg"], 2),
            _f(x["leg_each_transient_max_mm"], 2),
            _f(x["leg_avg_hold_max_mm"], 2), _f(x["leg_each_hold_max_mm"], 2),
            _f(x["unloaded_ms"], 1), _f(x["speed_err_max_mps"], 4),
            _f(x["brake_m"], 3), _f(x["brake_t_0.05_s"], 2),
            _f(x["stop_tail_v_max_0.5s_mps"], 4), x["status"],
            x["fail_reasons"] or "—",
        ])
    out.append(ms.md_table(hdr, trs))
    out.append("")

    # 7. combo
    out.append("## 7. Combined 3.0 m/s + 0.50 rad/s + 150→160→120→150 mm\n")
    hdr = ["case", "W", "unloaded ms", "entry", "steady", "exit", "post",
           "margin after°", "peak tilt°", "hip N·m", "rpm", "leg trans mm",
           "leg avg hold mm", "leg each hold mm", "yaw ss°", "yaw tr°",
           "yaw final°", "brake m", "tail v", "stops", "status", "fail"]
    trs = []
    for x in derived["combo"]:
        trs.append([
            x["name"], _f(x["target_w_rad_s"], 2, plus=True),
            _f(x["unloaded_ms"], 1), _f(x["unloaded_entry_ms"], 1),
            _f(x["unloaded_steady_ms"], 1), _f(x["unloaded_exit_ms"], 1),
            _f(x["unloaded_post_ms"], 1),
            _f(x["min_hip_margin_after_start_deg"], 2), _f(x["peak_deg"], 2),
            _f(x["peak_hip_Nm"], 2), _f(x["peak_wheel_rpm"], 1),
            _f(x["leg_each_transient_max_mm"], 2),
            _f(x["leg_avg_hold_max_mm"], 2), _f(x["leg_each_hold_max_mm"], 2),
            _f(x["yaw_err_steady_max_deg"], 2),
            _f(x["yaw_err_transient_max_deg"], 2),
            _f(x["yaw_err_final_max_deg"], 2), _f(x["brake_m"], 3),
            _f(x["stop_tail_v_max_0.5s_mps"], 4), x["stop_joints"] or "—",
            x["status"], x["fail_reasons"] or "—",
        ])
    out.append(ms.md_table(hdr, trs))
    out.append("")
    out.append("Combo window detail:\n")
    hdr = ["case", "window", "t (s)", "v mean", "unloaded ms", "tilt °",
           "margin °", "leg L/R mm", "leg avg err", "leg each err",
           "yaw err max°", "yaw rate err"]
    trs = []
    for w in derived["combo_windows"]:
        trs.append([
            w["case"], w["label"], f"{w['t0']:.1f}–{w['t1']:.1f}",
            _f(w["v_mean_mps"], 4), _f(w["unloaded_ms"], 1),
            _f(w["tilt_max_deg"], 2), _f(w["min_hip_margin_deg"], 2),
            f"{_f(w['leg_left_min_mm'], 1)}/{_f(w['leg_left_max_mm'], 1)}; "
            f"{_f(w['leg_right_min_mm'], 1)}/{_f(w['leg_right_max_mm'], 1)}",
            _f(w["leg_avg_err_max_mm"], 2), _f(w["leg_each_err_max_mm"], 2),
            _f(w["yaw_err_absmax_deg"], 2), _f(w["yaw_rate_err_rad_s"], 5),
        ])
    out.append(ms.md_table(hdr, trs))
    out.append("")

    # 8. cap comparison
    out.append("## 8. Turn cap comparison (measured max vs current vs proposed)\n")
    hdr = ["v m/s", "max PASS w", "max 0 ms w", "current cap", "current safe?",
           "proposed cap", "exact cap test", "proposed safe?", "basis"]
    trs = []
    for x in derived["cap_rows"]:
        v = x["v_mps"]
        if v == 0.0:
            basis = f"pivot: {derived['pivot_max_passing_both_dirs_rad_s']} rad/s max both dirs"
        else:
            s = next((s for s in derived["turn150"] if s["v_mps"] == v), None)
            cases = {c["w_rad_s"]: c for c in (s["cases"] if s else [])}
            mp = x["max_passing_w"]
            if v != 3.0 and s:
                cand = [w for w in sorted(cases) if w > (mp or 0) + 1e-9]
                if cand:
                    c = cases[cand[0]]
                    basis = f"next {c['w_rad_s']:g}: {c['status']} ({c['unloaded_ms']} ms)"
                else:
                    basis = "max tested PASS"
            else:
                basis = "3.0 m/s both dirs"
        trs.append([
            f"{v:g}", _f(x["max_passing_w"], 2), _f(x["max_zero_unloaded_w"], 2),
            _f(x["current_cap"], 2),
            "yes" if x["current_cap_pass"] else "NO",
            _f(x["proposed_cap"], 2),
            f"{x['proposed_status']} [{x['proposed_test_dirs']}] {x['proposed_unloaded_ms']}",
            ("yes" if x["proposed_cap_pass"] else "NO") if x["proposed_cap"] is not None else "—",
            basis,
        ])
    out.append(ms.md_table(hdr, trs))
    out.append("")
    out.append("`proposed cap` = `clamp(1.00 - 0.20*|v|, 0.45, 1.00)`; "
               "`exact cap test` shows the measured result at the proposed cap "
               "value (directions tested / unloaded ms). `current safe?` compares "
               "current `clamp(0.80 - 0.12*|v|, 0.45, 0.80)` with the measured "
               "max PASS.\n")

    # 9. exact proposed cap points (incl. intermediate speeds and right turns)
    out.append("## 9. Proposed cap: exact-point verification\n")
    hdr = ["v m/s", "cap rad/s", "dirs", "status", "unloaded ms", "entry ms",
           "margin after°", "yaw ss°", "rows", "fail"]
    trs = []
    for x in derived["proposed_checks"]:
        trs.append([
            f"{x['v_mps']:g}", f"{x['cap_rad_s']:.2f}", x["tested_dirs"],
            x["status"], x["unloaded_ms"] or "—", x["entry_ms"] or "—",
            _f(x["margin_after_deg"], 2), _f(x["yaw_ss_deg"], 2),
            ", ".join(x["rows"]), x["fail_reasons"] or "—",
        ])
    out.append(ms.md_table(hdr, trs))
    out.append(f"\nAll exact proposed-cap points PASS: "
               f"**{derived['proposed_cap_all_pass']}**\n")
    out.append("### Cap-check raw rows (intermediate speeds and right-direction checks)\n")
    hdr = ["case", "v", "w", "dir", "status", "unloaded ms", "entry ms",
           "steady ms", "exit ms", "margin after°", "yaw ss°", "yaw tr°",
           "leg trans mm", "fail"]
    trs = []
    for x in derived["capcheck_rows"]:
        trs.append([
            x["name"], f"{x['target_v_mps']:g}",
            f"{abs(x['target_w_rad_s']):g}", x["direction"], x["status"],
            _f(x["unloaded_ms"], 1), _f(x.get("unloaded_entry_ms"), 1),
            _f(x.get("unloaded_steady_ms"), 1), _f(x.get("unloaded_exit_ms"), 1),
            _f(x["min_hip_margin_after_start_deg"], 2),
            _f(x["yaw_err_steady_max_deg"], 2),
            _f(x["yaw_err_transient_max_deg"], 2),
            _f(x["leg_each_transient_max_mm"], 2),
            x["fail_reasons"] or "—",
        ])
    out.append(ms.md_table(hdr, trs))
    out.append("")
    path.write_text("\n".join(out), encoding="utf-8")


# --------------------------------------------------------------------------
# Main
# --------------------------------------------------------------------------
def main(argv=None):
    ap = argparse.ArgumentParser(description="150 mm stance / faster yaw envelope sweep")
    ap.add_argument("--list", action="store_true")
    ap.add_argument("--filter", action="append", default=[])
    ap.add_argument("--out", default=str(HERE / "results" / "motion_sim_150"))
    ap.add_argument("--trace", action="append", default=[])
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
    print(f"Running {len(cases)} cases sequentially -> {out}")
    rows, wrows = [], []
    for i, c in enumerate(cases):
        row, wr = run_case(c)
        rows.append(row)
        wrows.extend(wr)
        print(f"[{i + 1:2d}/{len(cases)}] {row['name']:46s} {row['status']:4s} "
              f"unloaded={row.get('unloaded_ms') or 0:6.1f}ms "
              f"stops={row.get('stop_ms') or 0:6.1f}ms "
              f"tilt={row.get('peak_deg') or 0:5.2f} "
              f"({row['wall_s']:.2f}s)", flush=True)

    if args.trace:
        tdir = out / "traces"
        for c in cases:
            if not any(f in c["name"] for f in args.trace):
                continue
            sim = ms.run_sim(c)
            tdir.mkdir(parents=True, exist_ok=True)
            tpath = tdir / f"{c['name']}.csv"
            with tpath.open("w", newline="", encoding="utf-8-sig") as f:
                w = csv.writer(f)
                w.writerow(ms.COLS)
                w.writerows([[round(float(x), 6) for x in r] for r in sim.trace])
            print(f"trace -> {tpath}")

    derived = derive(rows, wrows)
    meta = {
        "script": str(Path(__file__).resolve()),
        "root": str(ROOT),
        "timestamp": time.strftime("%Y-%m-%d %H:%M:%S"),
        "python": sys.version.split()[0],
        "platform": platform.platform(),
        "controller": "interactive.Simulation (velocity_weight=0.95, ACCEL=0.60, "
                      "turn slew 2.2 rad/s^2, leg slew 0.07 m/s, guards=False)",
        "stance_mm": {"base": 150, "max": 160, "moving_min": 120, "static_min": 105},
        "motion_config_snapshot": {
            "MOTION_SPEED_MAX": 3.0, "MOTION_SPEED_ACCEL": 0.60,
            "MOTION_TURN_MAX": 1.00, "MOTION_TURN_MIN": 0.45,
            "MOTION_TURN_DERATE": 0.20, "MOTION_TURN_ACCEL": 2.2,
            "MOTION_LEG_CENTER": 0.150, "MOTION_LEG_MAX": 0.160,
            "MOTION_LEG_MIN_MOVING": 0.120, "MOTION_LEG_MIN": 0.105,
            "MOTION_LEG_RATE": 0.07,
            "VMC_solver_window": "98..165 mm (balance.c line 49; sim allows 92..214)",
            "note": "workspace firmware already carries the 150 mm stance and the proposed cap (1.00/0.20/0.45); the tables compare against the old R2 cap (0.80-0.12|v|, 0.45..0.80).",
        },
        "criteria": CRITERIA,
        "proposed_cap_formula": "clamp(1.00 - 0.20*|v|, 0.45, 1.00)",
        "cases": len(rows),
        "wall_s": round(time.perf_counter() - t_start, 1),
        "notes": [
            "150/160 mm cases start from Simulation's 120 mm reset state and wait 2 s at the base leg length before the speed ramp; "
            "min_hip_margin_after_start_deg (t >= 2 s) is the relevant 150/160 hip margin. "
            "The generic min_hip_margin_deg also includes the initial 120->base transition (13.65 deg at 120 mm).",
            "Turn cases at 150 mm: 2 s pre-settle, speed ramp from 2 s, turn 12-17 s (5 s hold), brake 19 s, 29 s end; "
            "pre/steady/post windows are 11-12 / 15-17 / 18-19 s. Pivot cases: 10-15 s turn, 20 s tail reference, 27 s end.",
            "Leg slew is the simulator's 0.07 m/s (the upper end of the requested 0.06-0.07 m/s); 0.06 m/s would only shrink leg transients.",
            "Pivot turns keep target_v=0; v_mps stays ~0 (wheel-centre mean), and the low-load events occur during the turn ramp/exit, not steady hold.",
            "Current cap = clamp(0.80 - 0.12*|v|, 0.45, 0.80). Proposed faster cap = clamp(1.00 - 0.20*|v|, 0.45, 1.00): v=0->1.00 (pivot), 0.5->0.90, 1.0->0.80, 1.5->0.70, 2.0->0.60, 2.5->0.50, 3.0->0.45. Every exact cap point was simulated, including pivot 1.0 both dirs, right-direction checks at 0.5-2.5, and intermediate speeds 0.25/0.75/1.25/1.75/2.25/2.75; see derived.proposed_checks.",
        ],
    }
    summary = ms._clean({"meta": meta, "derived": derived, "results": rows})
    (out / "motion_sim_150_summary.json").write_text(
        json.dumps(summary, ensure_ascii=False, indent=2), encoding="utf-8")
    ms.write_csv(out / "motion_sim_150_cases.csv", rows)
    ms.write_csv(out / "motion_sim_150_windows.csv", wrows)
    write_tables(out / "motion_sim_150_tables.md", rows, wrows, derived)

    print(f"\nDone in {time.perf_counter() - t_start:.1f}s: "
          f"{derived['counts']['pass']} PASS / {derived['counts']['fail']} FAIL")
    print("By group:", {g: f"{v['pass']}/{v['total']}"
                         for g, v in derived["counts"]["by_group"].items()})
    print("Pivot max PASS both dirs:", derived["pivot_max_passing_both_dirs_rad_s"],
          "| max 0 ms:", derived["pivot_max_zero_unloaded_both_dirs_rad_s"])
    print("Max passing w per speed:", derived["max_passing_per_speed"])
    print("Max 0-ms w per speed:", derived["max_zero_unloaded_per_speed"])
    print("Proposed cap:", derived["proposed_formula"],
          "| all exact points PASS:", derived["proposed_cap_all_pass"])
    for x in derived["proposed_checks"]:
        if x["status"] != "PASS":
            print("  proposed-cap check not PASS:", x["v_mps"], x["cap_rad_s"],
                  x["status"], x["unloaded_ms"], x["fail_reasons"])
    print("Outputs:", out)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
