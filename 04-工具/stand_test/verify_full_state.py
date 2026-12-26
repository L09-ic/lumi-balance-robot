r"""Host regression for Full_Function_Demo: R30 state machine + RC motion.

No debug probe, serial port, motor bus or MuJoCo plant is used.  The real
production sources from 03-固件工程/Full_Function_Demo/User are compiled
unchanged into a shared library by replay_full.c; board I/O is simulated by
host_full_stubs/.  For R30 parity, the same synthetic samples/switch/fault
schedules are also driven through a real R30 build (Fixed_Balance +
Stand_Balance + stand_test/replay.c) and compared tick by tick.

Coverage:
  * state machine: boot-high inert, CH6 enable/HOLD/disable, '!' latch, SBUS
    stale/failsafe/offline/lost-flag/middle, IMU/DRIVE/CAN faults, LIMIT_LEGS,
    first-frame refusals, enable ACK retry/late ACK, OFF_MISSING latch/retry,
    TICK/LATE, ENABLE_TX/TX; lamp colours; 20 ms torque ramp and shaft caps.
  * 2026-12-16 first real-machine test changes:
      - MOTION_SPEED_REVERSE=1: CH2 high (1811) = forward +3 m/s, low = -3 m/s;
        CH4 turn / CH3 leg directions unchanged.  Asserted explicitly, not
        just via the config helper.
      - FULL_HOLD_NO_AUTO_STOP=1 (default): in HOLD, LIMIT_LEGS / LATE / TICK /
        LW_STILL / RW_STILL / CAN / DRIVE / IMU / TX no longer stop or disable;
        the last torque is held or the step continues, and control resumes as
        soon as data/geometry is valid.  tol/tolwhy appear in telemetry.
        CH6 low, SBUS loss, '!' and watchdog still stop; ENABLING/startup
        (NO_ACK/ENABLE_TX/START_*/first-frame refusal) and OFF_MISSING are
        unchanged.  Two FULL builds are used: tolerant (default) and strict
        (-DFULL_HOLD_NO_AUTO_STOP=0) for the R30 A/B matrix.
      - solve() hip window 27.5..83.5 deg: 83 deg is accepted, 84.5 deg and
        26 deg are outside (tolerated in HOLD, LIMIT_LEGS in strict/ENABLING).
  * R13 production R41 control, 150 mm default, speed and attitude feedback,
    moving and stationary CH3 limits, park/restart, fault recovery, telemetry.
  * R30 parity: R30 has a fixed 120 mm leg target, so comparisons use the
    legacy120 FULL build and 120 mm stance; the default 150 mm FULL is not
    R30-comparable (shown explicitly in replay_baseline: ~1.0 N*m difference).
    Four FULL builds are used: 150 tolerant (default), 150 strict
    (-DFULL_HOLD_NO_AUTO_STOP=0), legacy120 tolerant, legacy120 strict.
    61 R30-comparable scenarios (state/reason/off/attempts/elapsed/enable
    counts/torque/path every tick) with legacy120 strict, 47 of them with
    legacy120 tolerant (all scenarios without a HOLD fault); plus a divergence
    table (legacy120 strict/tolerant) for the deliberate HOLD-fault
    differences, and a 5000-tick legacy120 zero-stick baseline with an
    identical 300-line R30/T30 replay stream.

Run (from the workspace root):
    .\04-工具\wheel_sim\.venv\Scripts\python.exe -X utf8 04-工具/stand_test/verify_full_state.py
Optional:
    --only motion      run tests whose name contains "motion" (also "hold",
                       "strict", "r30", "replay", ...)
    --keep             keep the 99-临时文件 build/run directory on success
    --workdir DIR      explicit workspace scratch directory
"""
import argparse
import csv
import ctypes as ct
import io
import math
import os
import re
import shutil
import subprocess
import sys
import time
import traceback
from contextlib import redirect_stdout
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path.insert(0, str(HERE))
import fixed_capture  # noqa: E402

FULL_USER = ROOT / "03-固件工程" / "Full_Function_Demo" / "User"
FULL_CORE = ROOT / "03-固件工程" / "Full_Function_Demo" / "Core" / "Inc"
STUBS = HERE / "host_full_stubs"
R30_USER = ROOT / "03-固件工程" / "Stand_Balance" / "User"
FIXED_USER = ROOT / "03-固件工程" / "Fixed_Balance" / "User"
DEMO = ROOT / "03-固件工程" / "battery-ws2812-demo"

FULL_SOURCES = [
    "motor.c", "motor.h", "stand.c", "stand.h", "balance.c",
    "motion_cmd.c", "motion_cmd.h", "motion_config.h", "fixed_motion.h", "fixed_yaw.h", "attitude_filter.h",
    "lights.c", "lights.h", "gains.h",
]
FULL_DEFINES = [
    "-DFIXED_HOST", "-DFIXED_DIRECT", "-DFIXED_FAST", "-DFIXED_NO_RUN_ENVELOPE",
    "-DFIXED_R17", "-DFIXED_R19", "-DFIXED_R20", "-DFIXED_R21", "-DFIXED_R22",
    "-DFIXED_R27", "-DFIXED_R28", "-DFIXED_R29", "-DFIXED_R30", "-DFULL_DEMO",
]
R30_DEFINES = [d for d in FULL_DEFINES if d != "-DFULL_DEMO"]

MONITOR, READY, ENABLING, HOLD, TRIPPED = range(5)
STATE_NAMES = ("MONITOR", "READY", "ENABLING", "HOLD", "TRIPPED")
WAIT, BLUE, GREEN, RED = 0xFF7300, 0x0000FF, 0x00FF00, 0xFF0000
DEG = math.pi / 180.0


def hip_for_length(leg_m):
    """Symmetric hip angle giving the requested leg length in solve()."""
    u, v, e = 0.090, 0.160, 0.0475

    def leg_at(q):
        a, b = -u * math.sin(q), u * math.cos(q)
        c, d = u * math.sin(q), u * math.cos(q)  # qe = -q
        dx, dz = 2 * e + c - a, d - b
        h2 = v * v / (dx * dx + dz * dz) - 0.25
        h = math.sqrt(h2)
        x = (a + c) * 0.5 - h * dz
        z = (b + d) * 0.5 + h * dx
        return math.hypot(x, z)

    lo, hi = 27.6 * DEG, 83.4 * DEG  # leg length decreases with hip angle
    for _ in range(70):
        mid = (lo + hi) * 0.5
        if leg_at(mid) > leg_m:
            lo = mid
        else:
            hi = mid
    return (lo + hi) * 0.5


HIP120 = hip_for_length(0.120)  # ~70.486 deg (R30 / legacy120 stance)
HIP150 = hip_for_length(0.150)  # ~57.583 deg (2026-12-18 default)
HIP160 = hip_for_length(0.160)  # ~53.300 deg (upper limit)
HIP105 = hip_for_length(0.105)  # ~77.393 deg (lower limit)
HIP_DEFAULT = HIP150
LOW, MID, HIGH = 192, 992, 1792
ERR = 45        # both hub drivers report stock GR 1920321 (as on the real rig)
ERR_MIXED = 15  # verify_fixed.py default: left stock, right matched GR
CAPS = (2.0, 2.0, 0.70, 2.0, 2.0, 0.56)  # LA LE LW RA RE RW, shaft side

F = ct.c_float
Vec = F * 6
Sample = F * 17


def load_motion_config():
    """Read the numeric MOTION_* macros from production motion_config.h.

    The RC mapping limits are tuned over time (turn 1.5 -> speed-dependent
    low-speed boost and a 0.66 rad/s high-speed cap; leg default 150 mm, incremental
    105..200 mm at rest, 120..185 mm moving).  Reading them keeps this
    regression aligned with the firmware instead of baking stale numbers in;
    the mapping logic itself is still asserted below.
    """
    text = (FULL_USER / "motion_config.h").read_text(encoding="utf-8", errors="replace")
    values = {}
    pattern = (r"^\s*#define\s+(MOTION_\w+)\s+"
               r"([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)[fFuUlL]*")
    for match in re.finditer(pattern, text, re.M):
        values[match.group(1)] = float(match.group(2))
    return values


CFG = load_motion_config()


def cfg(name, default):
    return float(CFG.get(name, default))


def raw_axis(raw, positive_low, reverse=False):
    """Python model of motion_cmd.c stick_axis() for expected values."""
    rmin = int(cfg("MOTION_RAW_MIN", 172))
    rcenter = int(cfg("MOTION_RAW_CENTER", 992))
    rmax = int(cfg("MOTION_RAW_MAX", 1811))
    deadband = int(cfg("MOTION_STICK_DEADBAND", 60))
    raw = max(rmin, min(rmax, int(raw)))
    if raw < rcenter:
        distance = rcenter - raw
        sign = 1.0 if positive_low else -1.0
        span = float(rcenter - rmin - deadband)
    else:
        distance = raw - rcenter
        sign = -1.0 if positive_low else 1.0
        span = float(rmax - rcenter - deadband)
    if reverse:
        sign = -sign
    if distance <= deadband:
        return 0.0
    return sign * max(-1.0, min(1.0, (distance - deadband) / span))


def expect_target_speed(raw):
    reverse = bool(int(cfg("MOTION_SPEED_REVERSE", 0)))
    return raw_axis(raw, True, reverse) * cfg("MOTION_SPEED_MAX", 3.0)


def spin_bonus(speed):
    f=max(0.,1-abs(speed)/cfg("MOTION_SPIN_FADE",.5))
    top=cfg("MOTION_TURN_MAX",1.35)
    return (top-cfg("MOTION_TURN_ROLLING",top))*f*f*(3-2*f)


def expect_turn_cap(speed_for_turn):
    tmax = cfg("MOTION_TURN_MAX", 1.35)
    tmin = cfg("MOTION_TURN_MIN", 0.66)
    derate = cfg("MOTION_TURN_DERATE", 0.16)
    v = abs(speed_for_turn)
    base = cfg("MOTION_TURN_BASE", 1.05)
    cap = max(tmin, base - derate * v)
    cap += spin_bonus(v) + (cfg("MOTION_TURN_ROLLING",tmax) - base) * max(0, 1 - v / cfg("MOTION_TURN_FADE_SPEED", 1.50))
    return min(cap, cfg("MOTION_LATERAL_MAX", 1.98) / v) if v else cap


def expect_target_turn(raw, speed_for_turn=0.0):
    cap = expect_turn_cap(speed_for_turn)
    reverse = bool(int(cfg("MOTION_TURN_REVERSE", 0)))
    base = cfg("MOTION_TURN_BASE", 1.05)
    gain = base + (cfg("MOTION_TURN_ROLLING",cfg("MOTION_TURN_MAX",1.35)) - base) * max(
        0, 1 - abs(speed_for_turn) / cfg("MOTION_TURN_FADE_SPEED", 1.50))
    axis=raw_axis(raw,True,reverse)
    return max(-cap, min(cap, axis*(gain+axis*axis*spin_bonus(speed_for_turn))))


def expect_leg_axis(raw):
    """CH3 axis in -1..+1 (high = extend, low = retract unless reversed)."""
    reverse = bool(int(cfg("MOTION_LEG_REVERSE", 0)))
    return raw_axis(raw, False, reverse)


def expect_leg_rate_cmd(raw):
    """Incremental height rate requested by CH3, metres per second."""
    return expect_leg_axis(raw) * cfg("MOTION_LEG_STICK_RATE", 0.07)


def raw_for_axis(positive_low, sign, reverse_name):
    """A full-deflection raw value giving the requested axis sign (+1/-1).

    sign is in command space: +1 = forward/+turn/extend as the robot moves.
    The returned raw respects the MOTION_*_REVERSE macro so tests stay in
    direction semantics (e.g. 2026-12-16: CH2 high=forward).
    """
    rmin = int(cfg("MOTION_RAW_MIN", 172))
    rmax = int(cfg("MOTION_RAW_MAX", 1811))
    reverse = int(cfg(reverse_name, 0))
    # raw below centre gives positive axis for positive_low, negative otherwise.
    low_is_positive = (positive_low != 0) != (reverse != 0)
    want_low = low_is_positive == (sign > 0)
    return rmin if want_low else rmax


def fwd_raw():
    return raw_for_axis(True, +1, "MOTION_SPEED_REVERSE")


def back_raw():
    return raw_for_axis(True, -1, "MOTION_SPEED_REVERSE")


def turn_pos_raw():
    return raw_for_axis(True, +1, "MOTION_TURN_REVERSE")


def turn_neg_raw():
    return raw_for_axis(True, -1, "MOTION_TURN_REVERSE")


def leg_ext_raw():
    return raw_for_axis(False, +1, "MOTION_LEG_REVERSE")


def leg_ret_raw():
    return raw_for_axis(False, -1, "MOTION_LEG_REVERSE")

FLOAT_GETTERS = (
    "read_speed", "read_pos", "read_path", "read_torque", "read_effort",
    "read_bal_iref", "read_bal_yawref", "read_bal_speed_cmd", "read_bal_turn_cmd",
    "read_bal_leg_cmd", "read_bal_leg_rate", "read_leg_setpoint",
    "read_bal_speed", "read_bal_yaw",
    "read_bal_length", "read_bal_trim", "read_bal_compensation",
    "read_bal_near_origin", "read_bal_blend",
    "read_bal_load", "read_bal_load_magnitude", "read_bal_crawl",
    "read_bal_momentum", "read_bal_drive",
    "read_cmd_speed", "read_cmd_turn", "read_cmd_leg", "read_cmd_leg_rate",
    "read_target_speed", "read_target_turn", "read_target_leg",
)


def find_gcc():
    gcc = os.environ.get("CC") or shutil.which("gcc")
    if not gcc:
        gcc = r"E:\app\dev c++\Dev-Cpp\MinGW64\bin\gcc.exe"
    if not Path(gcc).exists():
        raise RuntimeError(f"gcc not found: {gcc}")
    return gcc


def run_gcc(gcc, stage, args):
    env = os.environ.copy()
    stage = Path(stage).resolve()
    env["PATH"] = str(Path(gcc).parent) + os.pathsep + env.get("PATH", "")
    env.update(TMP=str(stage), TEMP=str(stage), TMPDIR=str(stage))
    cmd = [gcc, *args]
    proc = subprocess.run(cmd, cwd=stage, env=env, text=True, encoding="utf-8", errors="replace",
                          stdout=subprocess.PIPE, stderr=subprocess.STDOUT)
    if proc.returncode != 0:
        raise RuntimeError("gcc failed:\n  " + " ".join(cmd) + "\n" + proc.stdout)
    return proc.stdout


def build_full(work, strict=False, legacy=False):
    tag = ("legacy120" if legacy else "150") + ("_strict" if strict else "")
    stage = work / ("full_build_" + tag)
    stage.mkdir(parents=True, exist_ok=True)
    for name in FULL_SOURCES + (["self_right.h"] if (FULL_USER / "self_right.h").exists() else []):
        shutil.copy2(FULL_USER / name, stage / name)
    shutil.copy2(FULL_CORE / "demo_config.h", stage / "demo_config.h")
    shutil.copy2(HERE / "replay_full.c", stage / "replay_full.c")
    for header in STUBS.glob("*.h"):
        shutil.copy2(header, stage / header.name)
    gcc = find_gcc()
    defines = list(FULL_DEFINES)
    name = "full.dll"
    if legacy:
        # R30 comparison variant: same 120 mm default as R30 (strict or tolerant).
        defines.append("-DMOTION_LEG_CENTER=0.120f")
    else:
        defines.extend(f"-DFIXED_R{rev}" for rev in (31,32,33,35,36,37,38,39,40,41))
    if strict:
        # A/B: restore R30's strict auto-stop inside HOLD (macro default is 1).
        defines.append("-DFULL_HOLD_NO_AUTO_STOP=0")
    name = f"full_{tag}.dll"
    run_gcc(gcc, stage, ["-std=c99", "-Wall", "-Wextra", "-Werror", "-O2", "-shared",
                         *defines, "-I.", "replay_full.c", "-o", name, "-lm"])
    return stage / name


def build_r30(work):
    stage = work / "r30_build"
    stage.mkdir(parents=True, exist_ok=True)
    for src in (R30_USER, FIXED_USER, HERE):
        for f in src.glob("*.[ch]"):
            shutil.copy2(f, stage / f.name)
    for rel in ("Bsp/ws2812.c", "Bsp/ws2812.h", "Core/Inc/demo_config.h"):
        shutil.copy2(DEMO / rel, stage / Path(rel).name)
    gcc = find_gcc()
    run_gcc(gcc, stage, ["-std=c99", "-Wall", "-Wextra", "-Werror", "-O2", "-shared",
                         *R30_DEFINES, "-I.", "balance.c", "replay.c", "-o", "r30.dll", "-lm"])
    return stage / "r30.dll"


def bind_full(lib):
    lib.run_tick.argtypes = [ct.POINTER(F), ct.POINTER(F), ct.c_int, ct.c_int, ct.c_int]
    lib.run_tick.restype = ct.c_int
    for name in ("status_text", "host_error_text", "read_refusal_why", "last_report",
                 "next_motion", "log_data", "read_tolerant_why"):
        getattr(lib, name).restype = ct.c_char_p
    for name in FLOAT_GETTERS:
        getattr(lib, name).restype = F
    for name in ("off_status", "expected_off_status", "stop_attempts", "elapsed_ms",
                 "enabled_hubs", "enabled_hips", "read_disabled_count", "read_channel",
                 "read_hist_pending", "read_trend_pending", "log_len", "log_free",
                 "led_shows", "read_refusal_tick", "read_tolerant"):
        if hasattr(lib, name):
            getattr(lib, name).restype = ct.c_uint
    for name in ("read_state", "read_hot", "read_kill", "read_latched", "read_soft_trip",
                 "read_attempting", "read_rejected", "read_normal_exit", "read_rc_ok",
                 "read_arm", "read_indicator", "read_refusal_oc10", "read_refusal_pitch_mdeg",
                 "read_history_pending", "read_trend_pending", "led_color", "led_color2",
                 "host_error_count", "read_rc_ch", "read_motion_used", "read_motion_active"):
        if hasattr(lib, name):
            getattr(lib, name).restype = ct.c_int
    for name in ("read_bal_assist", "read_bal_rolling", "read_bal_request",
                 "read_bal_slow_speed"):
        getattr(lib, name).restype = F
        getattr(lib, name).argtypes = [ct.c_int]
    lib.rc_set.argtypes = [ct.c_int, ct.c_int]
    lib.rc_reset.argtypes = []
    lib.probe_update.argtypes = [ct.c_int, ct.c_int, ct.c_int, ct.c_int, ct.c_int, F]
    lib.probe_update_ex.argtypes = [ct.c_int, ct.c_int, ct.c_int, ct.c_int, ct.c_int,
                                    ct.c_int, F]
    lib.probe_read.argtypes = [ct.POINTER(F)]
    lib.probe_balance_leg.argtypes = [ct.POINTER(F), ct.POINTER(F), ct.c_int, F]
    lib.probe_balance_leg.restype = ct.c_int
    lib.probe_balance_iso.argtypes = [ct.POINTER(F), ct.POINTER(F), ct.POINTER(F),
                                       ct.c_int, F, F, F, F, F, F, F, ct.c_int,
                                       F, F, F]
    lib.probe_balance_iso.restype = ct.c_int
    lib.probe_fixed_assist.argtypes = [ct.POINTER(F), ct.POINTER(F), ct.POINTER(F),
                                        ct.c_int, F]
    lib.probe_fixed_assist.restype = ct.c_int
    lib.read_bal_length.argtypes = [ct.c_int]
    return lib


def bind_r30(lib):
    lib.run_tick.argtypes = [ct.POINTER(F), ct.POINTER(F), ct.c_int, ct.c_int, ct.c_int]
    lib.run_tick.restype = ct.c_int
    for name in ("status_text", "next_motion", "last_report"):
        getattr(lib, name).restype = ct.c_char_p
    for name in ("read_speed", "read_path", "read_torque"):
        getattr(lib, name).restype = F
    for name in ("enabled_hubs", "enabled_hips", "off_status", "stop_attempts", "elapsed_ms"):
        getattr(lib, name).restype = ct.c_uint
    return lib


def stance(leg_mm=None):
    """Symmetric stance sample; default = MOTION_LEG_CENTER (150 mm)."""
    if leg_mm is None:
        leg_mm = cfg("MOTION_LEG_CENTER", 0.150) * 1000.0
    hip = hip_for_length(leg_mm / 1000.0)
    s = Sample()
    s[0] = s[3] = hip
    s[1] = s[4] = -hip
    return s


def set_hips(s, la, le, ra, re):
    s[0], s[1], s[3], s[4] = la * DEG, le * DEG, ra * DEG, re * DEG


def read_log(lib):
    return ct.string_at(lib.log_data(), lib.log_len()).decode("utf-8", "replace")


def log_lines(lib):
    return read_log(lib).splitlines()


def text(value):
    return value.decode("utf-8", "replace") if isinstance(value, bytes) else str(value)


def assert_state(rig, expected, where=""):
    st = rig.lib.read_state()
    assert st == expected, (
        f"{where}: state={STATE_NAMES[st]} expected={STATE_NAMES[expected]} "
        f"reason={text(rig.lib.status_text())} out={list(rig.out)}"
    )


def assert_caps(lib, out, where=""):
    for i, (value, cap) in enumerate(zip(out, CAPS)):
        assert abs(value) <= cap + 2e-5, (
            f"{where}: torque[{i}]={value:.6f} exceeds shaft cap {cap}"
        )


class Rig:
    def __init__(self, lib, ctx=None, legacy=False):
        self.lib = lib
        self.ctx = ctx
        self.legacy = legacy
        self.s = stance(120.0) if legacy else stance()
        self.out = Vec()

    def tick(self, n=1, sw=LOW, err=ERR, cmd=0):
        st = None
        for _ in range(n):
            st = self.lib.run_tick(self.s, self.out, sw, cmd, err)
        return st

    def one(self, sw=LOW, err=ERR, cmd=0):
        return self.lib.run_tick(self.s, self.out, sw, cmd, err)

    def status(self):
        return text(self.lib.status_text())

    def color(self):
        return self.lib.led_color()

    def check_host(self):
        n = self.lib.host_error_count()
        assert n == 0, f"{n} harness protocol error(s): {text(self.lib.host_error_text())}"

    def wait_for(self, target, max_ticks=200, sw=LOW, err=ERR):
        for k in range(1, max_ticks + 1):
            self.one(sw=sw, err=err)
            if self.lib.read_state() == target:
                return k
            if self.lib.read_state() == HOLD:
                assert not any(self.out), "torque sent while waiting for a non-HOLD state"
        raise AssertionError(
            f"state {STATE_NAMES[target]} not reached in {max_ticks} ticks; "
            f"now {STATE_NAMES[self.lib.read_state()]} reason={self.status()}"
        )


def arm(rig, err=ERR, low_ticks=150):
    st = rig.tick(low_ticks, LOW, err)
    assert st == READY, f"READY not reached: {STATE_NAMES[st]} {rig.status()}"
    st = rig.tick(1, HIGH, err)
    assert st == ENABLING, f"ENABLING not reached: {STATE_NAMES[st]} {rig.status()}"
    st = rig.tick(12, HIGH, err)
    assert st == HOLD, f"HOLD not reached: {STATE_NAMES[st]} {rig.status()}"
    return rig


class Context:
    def __init__(self, work, full_dll, full_strict_dll, full_legacy_dll,
                 full_strict_legacy_dll, r30_dll):
        self.work = work
        self.full_dll = full_dll
        self.full_strict_dll = full_strict_dll
        self.full_legacy_dll = full_legacy_dll
        self.full_strict_legacy_dll = full_strict_legacy_dll
        self.r30_dll = r30_dll
        self.run_dir = work / "run"
        self.run_dir.mkdir(parents=True, exist_ok=True)
        self.seq = 0
        self.loaded = []
        self.capture_seq = 0
        self.rigs = []
        self.pairs = []

    def _load(self, source, prefix, binder):
        self.seq += 1
        path = self.run_dir / f"{prefix}_{self.seq:03d}.dll"
        shutil.copy2(source, path)
        lib = ct.CDLL(str(path))
        binder(lib)
        self.loaded.append(lib)
        return lib

    def fresh_full(self, strict=False, legacy=False):
        if legacy:
            src = self.full_strict_legacy_dll if strict else self.full_legacy_dll
            tag = "full_legacy120_strict" if strict else "full_legacy120"
        else:
            src = self.full_strict_dll if strict else self.full_dll
            tag = "full150_strict" if strict else "full150"
        return self._load(src, tag, bind_full)

    def fresh_r30(self):
        return self._load(self.r30_dll, "r30", bind_r30)

    def fresh_rig(self, strict=False, legacy=False):
        rig = Rig(self.fresh_full(strict, legacy), self, legacy=legacy)
        self.rigs.append(rig)
        rig.strict = strict
        return rig

    def unload(self):
        if os.name == "nt":
            import _ctypes
            for lib in self.loaded:
                try:
                    _ctypes.FreeLibrary(lib._handle)
                except Exception:
                    pass
        self.loaded = []

    def capture_path(self, tag):
        self.capture_seq += 1
        dest = self.work / f"capture_{tag}_{self.capture_seq:03d}"
        return dest


# --------------------------------------------------------------------------
# R30 / FULL differential pair
# --------------------------------------------------------------------------
class Pair:
    def __init__(self, ctx, strict=False, compare=True):
        ctx.pairs.append(self)
        # R30 comparisons always use the legacy120 FULL (120 mm baseline).
        self.full = ctx.fresh_full(strict, legacy=True)
        self.r30 = ctx.fresh_r30()
        self.strict = strict
        self.compare = compare
        self.sf = stance(120.0)
        self.s30 = stance(120.0)
        self.of = Vec()
        self.o30 = Vec()
        self.ticks = 0
        self.worst_out = 0.0
        self.worst_torque = 0.0
        self.worst_path = 0.0

    def tick(self, sw, err=0, cmd=0, hook=None):
        if hook is not None:
            apply = hook(self.ticks)
            if apply is not None:
                apply(self.sf)
                apply(self.s30)
        stf = self.full.run_tick(self.sf, self.of, sw, cmd, err)
        st30 = self.r30.run_tick(self.s30, self.o30, sw, cmd, err)
        reason_f = bytes(self.full.status_text())
        reason_r = bytes(self.r30.status_text())
        diff_out = max(abs(self.of[i] - self.o30[i]) for i in range(6))
        diff_tq = max(abs(self.full.read_torque(i) - self.r30.read_torque(i)) for i in range(6))
        diff_path = abs(self.full.read_path() - self.r30.read_path())
        self.worst_out = max(self.worst_out, diff_out)
        self.worst_torque = max(self.worst_torque, diff_tq)
        self.worst_path = max(self.worst_path, diff_path)
        af = (stf, reason_f, self.full.off_status(), self.full.stop_attempts(),
              self.full.elapsed_ms(), self.full.enabled_hubs(), self.full.enabled_hips())
        ar = (st30, reason_r, self.r30.off_status(), self.r30.stop_attempts(),
              self.r30.elapsed_ms(), self.r30.enabled_hubs(), self.r30.enabled_hips())
        bad = []
        labels = ("state", "reason", "off", "attempts", "elapsed", "hub_enables", "hip_enables")
        for label, a, b in zip(labels, af, ar):
            if a != b:
                bad.append(f"{label} F={a!r} R={b!r}")
        if diff_out > 1e-5:
            bad.append(f"out diff={diff_out:g}")
        if diff_tq > 1e-6:
            bad.append(f"torque diff={diff_tq:g}")
        if diff_path > 1e-6:
            bad.append(f"path diff={diff_path:g}")
        host = self.full.host_error_count()
        if host:
            bad.append(f"host errors={host} {text(self.full.host_error_text())}")
        if bad and self.compare:
            raise AssertionError(
                f"R30/FULL mismatch tick {self.ticks} sw={sw} err={err}: "
                + "; ".join(bad)
                + f" | FULL={af} out={[round(x, 5) for x in self.of]}"
                + f" | R30={ar} out={[round(x, 5) for x in self.o30]}"
            )
        self.ticks += 1
        return stf


def run_segments(pair, segments, hook=None, cmd_ticks=()):
    for seg in segments:
        n, sw = seg[0], seg[1]
        err = seg[2] if len(seg) > 2 else 0
        for _ in range(n):
            pair.tick(sw, err, 1 if pair.ticks in cmd_ticks else 0, hook)


# --------------------------------------------------------------------------
# Tests: motion mapping / ramps (direct motion_update probe)
# --------------------------------------------------------------------------
def probe(lib, ch2=MID, ch4=MID, ch3=MID, valid=1, run=1, dt=0.002, frame_null=0):
    lib.probe_update_ex(ch2, ch4, ch3, valid, run, frame_null, ct.c_float(dt))
    out = (F * 8)()
    lib.probe_read(out)
    return list(out)


def probe_reset(lib):
    lib.probe_reset()


def test_motion_mapping_unit(ctx):
    lib = ctx.fresh_full()

    def near(a, b, tol=1e-6):
        assert abs(a - b) <= tol, f"{a!r} != {b!r} (tol {tol})"

    speed_max = cfg("MOTION_SPEED_MAX", 3.0)
    speed_accel = cfg("MOTION_SPEED_ACCEL", 0.60)
    turn_max = cfg("MOTION_TURN_MAX", 1.35)
    turn_accel = cfg("MOTION_TURN_ACCEL", 3.0)
    leg_min = cfg("MOTION_LEG_MIN", 0.105)
    leg_max = cfg("MOTION_LEG_MAX", 0.160)
    leg_center = cfg("MOTION_LEG_CENTER", 0.150)  # 150 mm since 2026-12-18
    leg_rate = cfg("MOTION_LEG_RATE", 0.07)
    leg_stick_rate = cfg("MOTION_LEG_STICK_RATE", 0.07)
    leg_min_moving = cfg("MOTION_LEG_MIN_MOVING", 0.120)
    raw_min = int(cfg("MOTION_RAW_MIN", 172))
    raw_center = int(cfg("MOTION_RAW_CENTER", 992))
    raw_max = int(cfg("MOTION_RAW_MAX", 1811))
    deadband = int(cfg("MOTION_STICK_DEADBAND", 60))
    speed_step = speed_accel * 0.002
    turn_step = turn_accel * 0.002
    leg_step = leg_rate * 0.002
    stick_step = leg_stick_rate * 0.002
    speed_ticks = int(math.ceil(speed_max / speed_step - 1e-6))
    turn_ticks = int(math.ceil(turn_max / turn_step - 1e-6))
    leg_up_ticks = int(math.ceil((leg_max - leg_center) / stick_step - 1e-6))
    leg_down_ticks = int(math.ceil((leg_center - leg_min) / stick_step - 1e-6))
    leg_reset_up_ticks = int(math.ceil((leg_max - leg_center) / leg_step - 1e-6))
    leg_reset_down_ticks = int(math.ceil((leg_center - leg_min) / leg_step - 1e-6))
    interlock_ticks = max(0, int(math.ceil(
        (leg_min_moving - 1e-4 - leg_min) / leg_step - 1e-6)))
    moving_retract_ticks = int(math.ceil((leg_center - leg_min_moving) / stick_step - 1e-6))
    fast, back = fwd_raw(), back_raw()
    tpos, tneg = turn_pos_raw(), turn_neg_raw()
    lext, lret = leg_ext_raw(), leg_ret_raw()

    # 2026-12-16 real-machine feedback: CH2 high = forward (+3 m/s), low =
    # backward (-3 m/s); CH4 turn and CH3 leg keep their original direction.
    assert int(cfg("MOTION_SPEED_REVERSE", 0)) == 1, "CH2 high must be forward"
    assert int(cfg("MOTION_TURN_REVERSE", 0)) == 0
    assert int(cfg("MOTION_LEG_REVERSE", 0)) == 0
    assert fast == raw_max and back == raw_min
    assert tpos == raw_min and tneg == raw_max
    assert lext == raw_max and lret == raw_min
    probe_reset(lib)
    near(probe(lib, ch2=raw_max)[4], speed_max, 1e-6)   # CH2 high -> forward
    probe_reset(lib)
    near(probe(lib, ch2=raw_min)[4], -speed_max, 1e-6)  # CH2 low -> backward
    probe_reset(lib)
    near(probe(lib, ch4=raw_min)[5], turn_max, 1e-6)    # CH4 low -> +turn
    probe_reset(lib)
    near(probe(lib, ch4=raw_max)[5], -turn_max, 1e-6)   # CH4 high -> -turn
    probe_reset(lib)
    p = probe(lib, ch3=raw_max)
    assert p[7] > leg_center, p[7]                          # CH3 high -> extend
    assert abs((p[7] - leg_center) - stick_step) < 1e-8, p[7]
    probe_reset(lib)
    p = probe(lib, ch3=raw_min)
    assert p[7] < leg_center, p[7]                          # CH3 low -> retract
    assert abs((leg_center - p[7]) - stick_step) < 1e-8, p[7]

    # 2026-12-18: default (standing) height is 150 mm, CH3 is incremental.
    assert abs(leg_center - 0.150) < 1e-9, leg_center
    assert abs(leg_min - 0.105) < 1e-9 and abs(leg_max - 0.200) < 1e-9, (leg_min, leg_max)
    assert abs(leg_stick_rate - 0.07) < 1e-9 and abs(leg_rate - 0.07) < 1e-9
    assert int(cfg("MOTION_SPEED_REVERSE", 0)) == 1 and int(cfg("FULL_HOLD_NO_AUTO_STOP", 1)) == 1

    # centre -> rest command and 150 mm target; setpoint starts at 150
    probe_reset(lib)
    p = probe(lib)
    near(p[0], 0.0, 1e-9); near(p[1], 0.0, 1e-9); near(p[2], leg_center)
    near(p[3], 0.0, 1e-9); near(p[4], 0.0, 1e-9); near(p[5], 0.0, 1e-9)
    near(p[6], leg_center); near(p[7], leg_center)

    # deadband: raw centre +/-60 is exactly zero on every axis
    for raw in (raw_center - deadband, raw_center, raw_center + deadband):
        probe_reset(lib)
        near(probe(lib, ch2=raw)[4], 0.0, 1e-9)
        probe_reset(lib)
        near(probe(lib, ch4=raw)[5], 0.0, 1e-9)
        probe_reset(lib)
        p = probe(lib, ch3=raw)
        near(p[6], leg_center); near(p[7], leg_center); near(p[2], leg_center)
    # first raw count outside the deadband: speed/turn steps, CH3 tiny rate
    for raw in (raw_center - deadband - 1, raw_center + deadband + 1):
        probe_reset(lib)
        near(probe(lib, ch2=raw)[4], expect_target_speed(raw), 1e-6)
        probe_reset(lib)
        near(probe(lib, ch4=raw)[5], expect_target_turn(raw, 0.0), 1e-6)
        probe_reset(lib)
        p = probe(lib, ch3=raw)
        axis = expect_leg_axis(raw)
        near(p[7], leg_center + axis * stick_step, 1e-7)
        near(p[6], p[7], 1e-8)
        near(p[2], p[7], 1e-8)
        near(p[3], axis * leg_stick_rate, 2e-5)

    # full deflection and out-of-range raw clamping (speed / turn)
    for raw in (raw_min, 0, raw_max, 2047):
        probe_reset(lib)
        near(probe(lib, ch2=raw)[4], expect_target_speed(raw), 1e-7)
        probe_reset(lib)
        near(probe(lib, ch4=raw)[5], expect_target_turn(raw, 0.0), 1e-7)
    assert expect_target_speed(raw_max) == speed_max
    assert expect_target_speed(raw_min) == -speed_max
    assert expect_target_turn(raw_min, 0.0) == turn_max
    assert expect_target_turn(raw_max, 0.0) == -turn_max

    # At launch the yaw target depends on the current ramp, not the
    # throttle endpoint. Check both directions once the ramp has settled.
    def cruise_turn(ch2, ch4):
        probe_reset(lib)
        first = probe(lib, ch2=ch2, ch4=ch4)
        near(first[4], expect_target_speed(ch2))
        near(first[5], expect_target_turn(ch4, 0))
        for _ in range(4600):
            result = probe(lib, ch2=ch2, ch4=ch4)
        near(result[0], expect_target_speed(ch2))
        near(result[5], expect_target_turn(ch4, result[0]))
        return result

    for ch2 in (fast, back):
        for ch4 in (tpos, tneg, 552):
            cruise_turn(ch2, ch4)

    # R20: check the full steering envelope independently of the macros.
    turn_table = ((0.0, 5.0 if "MOTION_TURN_ROLLING" in CFG else 1.35), (0.5, 1.17), (1.0, .99), (1.5, .81),
                  (2.0, .73), (2.5, .66), (3.0, .66))
    high_span = raw_max - raw_center - deadband
    for v, expected_cap in turn_table:
        raw = int(round(raw_center + deadband + (v / speed_max) * high_span))
        p = cruise_turn(raw, tpos)
        near(p[4], v, 4e-3)
        near(p[5], expected_cap, 3e-3)
    raw15 = int(round(raw_center + deadband + (1.5 / speed_max) * high_span))
    near(cruise_turn(raw15, tneg)[5], -0.81, 3e-3)

    # Ramp slopes and easing, including the first 2 ms tick.
    probe_reset(lib)
    prev = 0.
    for k in range(4500):
        p = probe(lib, ch2=fast)
        assert 0 <= p[0]-prev <= .42*.002+2e-7
        if k < 175:
            near(p[0]-prev, (k+1)*1.2*.002**2, 1e-7)
        if k == 2499:
            assert 2.0 < p[0] < 2.1
        prev = p[0]
    near(prev, speed_max)
    for k in range(3000):
        p = probe(lib, ch2=back)
        assert 0 <= prev-p[0] <= speed_step+2e-7
        if p[0] < 0:
            near(prev, 0.)
            break
        prev = p[0]
    else:
        raise AssertionError("reversal failed")

    # Full steering starts at 3 rad/s², then eases into the target.
    probe_reset(lib)
    prev = 0.0
    for k in range(turn_ticks+800):
        p = probe(lib, ch4=tpos)
        near(p[5], turn_max)
        assert 0 <= p[1] - prev <= turn_step+2e-7
        if k < 50:
            near(p[1]-prev, turn_step, 2e-7)
        if k == turn_ticks:
            assert turn_max*.65 < p[1] < turn_max
        prev = p[1]
    near(prev, turn_max, 1e-7)
    near(probe(lib)[1], turn_max-(.012 if "MOTION_TURN_ROLLING" in CFG else turn_step))

    # --- incremental CH3: 0.1 s full deflection from 150 -> +7 mm, release holds
    probe_reset(lib)
    for _ in range(50):
        p = probe(lib, ch3=lext)
    near(p[7], leg_center + 50 * stick_step, 2e-6)  # 157 mm setpoint
    near(p[6], p[7], 1e-8)
    near(p[2], p[7], 1e-8)
    near(p[3], leg_stick_rate, 2e-5)
    for _ in range(60):
        p = probe(lib, ch3=raw_center)  # stick released
    near(p[7], leg_center + 50 * stick_step, 2e-6)
    near(p[6], p[7], 1e-8); near(p[2], p[7], 1e-8); near(p[3], 0.0, 1e-7)
    near(p[4], 0.0, 1e-9); near(p[5], 0.0, 1e-9)
    # 0.1 s down from 150 -> -7 mm, then release holds 143 mm
    probe_reset(lib)
    for _ in range(50):
        p = probe(lib, ch3=lret)
    near(p[7], leg_center - 50 * stick_step, 2e-6)
    near(p[2], p[7], 1e-8); near(p[3], -leg_stick_rate, 2e-5)
    for _ in range(60):
        p = probe(lib, ch3=raw_center)
    near(p[7], leg_center - 50 * stick_step, 2e-6)
    near(p[6], p[7], 1e-8); near(p[2], p[7], 1e-8); near(p[3], 0.0, 1e-7)

    # extend from 150 to the 200 mm max: leg_up_ticks, then clamp and hold
    probe_reset(lib)
    prev = leg_center
    for k in range(1, leg_up_ticks):
        p = probe(lib, ch3=lext)
        near(p[7] - prev, stick_step, 2e-6)
        near(p[6], p[7], 1e-8)
        near(p[2], p[7], 1e-8)
        near(p[3], leg_stick_rate, 2e-5)
        prev = p[7]
    p = probe(lib, ch3=lext)  # reaches 200 mm
    near(p[7], leg_max, 2e-6); near(p[6], leg_max, 2e-6); near(p[2], leg_max, 2e-6)
    assert 0.0 < p[3] < leg_rate, p[3]
    for _ in range(10):
        p = probe(lib, ch3=lext)
        near(p[7], leg_max, 2e-6); near(p[6], leg_max, 2e-6); near(p[2], leg_max, 2e-6)
        near(p[3], 0.0, 1e-7)

    # retract from 150 to 105 mm, then clamp and hold at the lower limit
    probe_reset(lib)
    prev = leg_center
    for k in range(1, leg_down_ticks):
        p = probe(lib, ch3=lret)
        near(p[7] - prev, -stick_step, 2e-6)
        near(p[6], p[7], 1e-8); near(p[2], p[7], 1e-8)
        near(p[3], -leg_stick_rate, 2e-5)
        prev = p[7]
    p = probe(lib, ch3=lret)  # reaches 105 mm
    near(p[7], leg_min, 2e-6); near(p[6], leg_min, 2e-6); near(p[2], leg_min, 2e-6)
    assert -0.05 < p[3] < -0.01, p[3]
    for _ in range(10):
        p = probe(lib, ch3=lret)
        near(p[7], leg_min, 2e-6); near(p[6], leg_min, 2e-6); near(p[2], leg_min, 2e-6)
        near(p[3], 0.0, 1e-7)

    for raw in (lext, lret):
        probe_reset(lib)
        for _ in range(500):
            probe(lib, ch3=raw)
        p = probe(lib, ch3=raw, run=0)
        for idx in (7, 6, 2):
            near(p[idx], leg_center)
        near(p[3], 0.)

    # run=1, valid=0: targets t/s zero; target_leg = cmd.leg, setpoint held
    probe_reset(lib)
    for _ in range(leg_down_ticks + 5):
        probe(lib, ch3=lret)
    p = probe(lib, ch3=lext, valid=0, run=1)
    near(p[4], 0.0, 1e-9); near(p[5], 0.0, 1e-9)
    near(p[6], leg_min, 2e-6); near(p[7], leg_min, 2e-6)
    near(p[2], leg_min, 2e-6); near(p[3], 0.0, 1e-7)
    p = probe(lib, ch3=lext, valid=0, run=1)
    near(p[6], leg_min, 2e-6); near(p[7], leg_min, 2e-6); near(p[2], leg_min, 2e-6)

    # A missing frame holds height. Nonpositive dt uses 2 ms.
    probe_reset(lib)
    before = probe(lib, ch3=lext)
    p = probe(lib, frame_null=1)
    near(p[2], before[2])
    near(p[3], 0.)
    for dt in (.004, .001, 0., -1.):
        probe_reset(lib)
        p = probe(lib, ch2=fast, ch3=lext, dt=dt)
        dt = dt if dt>0 else .002
        near(p[0], 1.2*dt**2, 1e-7)
        near(p[7], leg_center+leg_stick_rate*dt)

    # Command limits and two-sided interlocks from both extreme poses.
    for raw, parked, edge in ((lret, leg_min, .120), (lext, leg_max, .185)):
        probe_reset(lib)
        for _ in range(500):
            p = probe(lib, ch3=raw)
        near(p[2], parked)
        for k in range(108):
            p = probe(lib, ch2=fast, ch4=tpos, ch3=raw)
            for idx in (0, 1, 4, 5):
                near(p[idx], 0.)
            near(p[6], edge)
            assert abs(p[3]) <= leg_rate+2e-5
        near(p[2], edge)
        for _ in range(3800):  # 0.21 m/s² at either end of the travel
            p = probe(lib, ch2=fast, ch4=tpos, ch3=raw)
        near(p[0], 1.2, 2e-6)
        near(p[1], expect_turn_cap(1.2)*.65, 2e-6)
        near(p[7], edge)
        near(p[2], edge)
        near(p[3], 0.)

    print(f"  mapping: CH2 high=+{speed_max:g}/low=-{speed_max:g} m/s, turn "
          f"{turn_max:.2f}->{expect_turn_cap(speed_max):.2f} rad/s, CH3 incremental "
          f"{leg_min * 1000:.0f}..{leg_max * 1000:.0f} mm (centre {leg_center * 1000:.0f}, "
          f"rate {leg_stick_rate * 1000:.0f} mm/s); ramps, hold, moving floor and interlock OK")

# --------------------------------------------------------------------------
# Tests: state machine / protections
# --------------------------------------------------------------------------
def test_ramp_and_limits(ctx):
    rig = ctx.fresh_rig()
    lib = rig.lib
    assert rig.tick(150, LOW, ERR) == READY
    assert rig.tick(1, HIGH, ERR) == ENABLING
    assert not any(rig.out), "torque before ENABLING completes"
    for k in range(15):
        st = rig.one(sw=HIGH, err=ERR)
        assert st == HOLD, f"tick {k}: state={STATE_NAMES[st]} {rig.status()}"
        assert_caps(lib, rig.out, f"ramp k={k}")
        ramp = min(k + 1, 10) * 0.1
        for i in range(6):
            torque = lib.read_torque(i)
            got = rig.out[i]
            assert abs(got - torque * ramp) <= 0.008, (
                f"ramp k={k} motor {i}: out={got:.5f} torque={torque:.5f} "
                f"expected~{torque * ramp:.5f} (x{ramp:.1f})"
            )
    assert all(abs(rig.out[i] - lib.read_torque(i)) <= 0.008 for i in range(6))
    rig.check_host()
    print("  HOLD entry: 10-step (20 ms) ramp 0.1..1.0, 6 channels within 2.0/0.70/0.56 caps")


def test_boot_inert_and_cycle(ctx):
    rig = ctx.fresh_rig()
    lib = rig.lib
    # CH6 high at power-up is inert, even after drives are ready.
    assert rig.tick(200, HIGH, ERR) == MONITOR
    assert rig.status() == "SWITCH_LOW", rig.status()
    assert rig.color() == WAIT, hex(rig.color())
    assert lib.enabled_hubs() == lib.enabled_hips() == 0
    assert not any(rig.out)
    # CH6 low first -> READY
    assert rig.tick(150, LOW, ERR) == READY
    assert rig.color() == BLUE, hex(rig.color())
    assert lib.enabled_hubs() == lib.enabled_hips() == 0
    # HIGH -> ENABLING (single-stage six-motor enable)
    assert rig.tick(1, HIGH, ERR) == ENABLING
    assert rig.status() == "ACK", rig.status()
    assert rig.color() == WAIT, hex(rig.color())
    assert lib.enabled_hubs() == 2 and lib.enabled_hips() == 4
    assert not any(rig.out)
    # ENABLING -> HOLD
    assert rig.tick(12, HIGH, ERR) == HOLD
    assert rig.status() == "STAND", rig.status()
    assert rig.color() == GREEN, hex(rig.color())
    assert lib.elapsed_ms() == 22, lib.elapsed_ms()
    for _ in range(60):
        assert rig.one(sw=HIGH, err=ERR) == HOLD
        assert_caps(lib, rig.out, "hold")
    assert lib.elapsed_ms() == 142, lib.elapsed_ms()
    rig.check_host()
    # Telemetry while READY/HOLD
    lines = log_lines(lib)
    assert any(l.startswith("FULL READY SWITCH_HIGH") for l in lines), lines[:5]
    assert any(l.startswith("FULL HOLD STAND") for l in lines), [l[:80] for l in lines[-5:]]
    assert any("off=00/00" in l and "ch6=1792" in l for l in lines if l.startswith("FULL HOLD"))
    assert not any(l.startswith(("R30,", "T30,")) for l in lines), "replay emitted while hot"
    # CH6 low: stop and disable all six
    assert rig.one(sw=LOW, err=ERR) == TRIPPED
    assert rig.status() == "CH6", rig.status()
    # R30 normal exit: stop() sets LED_WAIT (not LED_STOP) while the drives
    # confirm "off"; only fault stops stay red.
    assert rig.color() == WAIT, hex(rig.color())
    assert not any(rig.out)
    assert lib.read_hot() == 1
    assert lib.read_disabled_count() >= 6
    # Off confirmation -> MONITOR -> READY
    n = rig.wait_for(READY, 80, sw=LOW, err=ERR)
    assert 2 <= n <= 60, n
    assert lib.off_status() == 63
    assert lib.stop_attempts() == 1
    assert lib.read_hot() == 0
    assert rig.color() == BLUE, hex(rig.color())
    assert lib.enabled_hubs() == 2 and lib.enabled_hips() == 4
    # Second run: counts accumulate, then clean stop
    assert rig.tick(1, HIGH, ERR) == ENABLING
    assert lib.enabled_hubs() == 4 and lib.enabled_hips() == 8
    assert rig.tick(12, HIGH, ERR) == HOLD
    assert rig.tick(20, HIGH, ERR) == HOLD
    assert rig.one(sw=LOW, err=ERR) == TRIPPED
    assert rig.wait_for(READY, 80, sw=LOW, err=ERR) <= 60
    assert lib.off_status() == 63 and lib.stop_attempts() == 1
    rig.check_host()
    print("  boot-high inert, READY/ENABLING/HOLD, CH6 stop/disable/rearm and lamp colours OK")


def test_emergency_stop(ctx):
    rig = ctx.fresh_rig()
    lib = rig.lib
    arm(rig)
    for _ in range(10):
        assert rig.one(sw=HIGH, err=ERR) == HOLD
    assert lib.read_kill() == 0
    assert rig.one(sw=HIGH, err=ERR, cmd=1) == TRIPPED
    assert rig.status() == "STOP", rig.status()
    assert rig.color() == RED, hex(rig.color())
    assert lib.read_kill() == 1
    assert not any(rig.out)
    # Finish the disable handshake; '!' stays latched forever.
    assert rig.tick(150, HIGH, ERR) == TRIPPED
    assert lib.off_status() == 63 and lib.read_hot() == 0
    assert rig.tick(150, LOW, ERR) == TRIPPED
    assert rig.status() == "STOP", rig.status()
    assert rig.tick(100, HIGH, ERR) == TRIPPED
    assert lib.enabled_hubs() == 2 and lib.enabled_hips() == 4
    rig.check_host()
    print("  '!' STOP latched through CH6 low/high; six drives disabled")


def test_uart_noise(ctx):
    rig = ctx.fresh_rig()
    lib = rig.lib
    assert rig.tick(150, LOW, 39) == READY
    assert rig.tick(1, HIGH, 39) == ENABLING
    assert rig.tick(12, HIGH, 39) == HOLD
    for _ in range(30):
        assert rig.one(sw=HIGH, err=39) == HOLD
    assert lib.read_kill() == 0
    assert rig.one(sw=LOW, err=39) == TRIPPED
    assert rig.status() == "CH6", rig.status()
    assert rig.wait_for(READY, 80, sw=LOW, err=39) <= 60
    rig.check_host()
    print("  USART ORE/FE/NE noise does not trigger STOP")


def test_sbus_losses(ctx):
    # Loss in HOLD: stale frame, failsafe flag, complete offline, frame-lost flag.
    for err, label in ((2, "stale80ms"), (3, "failsafe"), (46, "offline"), (47, "lostflag")):
        rig = ctx.fresh_rig()
        lib = rig.lib
        arm(rig)
        for _ in range(10):
            assert rig.one(sw=HIGH, err=ERR) == HOLD
        assert rig.one(sw=HIGH, err=err) == TRIPPED, f"{label}: expected trip"
        assert rig.status() == "SBUS", f"{label}: {rig.status()}"
        assert rig.color() == RED, f"{label}: {hex(rig.color())}"
        assert not any(rig.out)
        assert lib.read_arm() == 0  # RC_LOST
        assert rig.tick(100, HIGH, err) == TRIPPED
        assert lib.off_status() == 63 and lib.read_hot() == 0
        assert rig.tick(100, HIGH, 0) == TRIPPED, f"{label}: link returning high auto-armed"
        assert lib.enabled_hubs() == 2 and lib.enabled_hips() == 4
        log = log_lines(lib)
        assert any(l.startswith("FULL TRIPPED SBUS") for l in log), [l[:90] for l in log[-6:]]
        assert rig.wait_for(READY, 80, sw=LOW, err=0) <= 60
        assert rig.tick(1, HIGH, 0) == ENABLING
        assert rig.tick(12, HIGH, 0) == HOLD
        assert rig.one(sw=LOW, err=0) == TRIPPED
        assert rig.wait_for(READY, 80, sw=LOW, err=0) <= 60
        rig.check_host()
        print(f"  SBUS {label}: TRIPPED SBUS, off 63, no auto-arm on high, low re-arms")

    # CH6 in the middle position in HOLD -> SBUS stop, not CH6
    rig = ctx.fresh_rig()
    lib = rig.lib
    arm(rig)
    for _ in range(10):
        assert rig.one(sw=HIGH, err=ERR) == HOLD
    assert rig.one(sw=MID, err=ERR) == TRIPPED
    assert rig.status() == "SBUS", rig.status()
    assert lib.read_arm() == 2  # RC_MIDDLE
    assert rig.tick(100, HIGH, ERR) == TRIPPED
    assert rig.tick(100, LOW, ERR) == READY
    assert rig.tick(1, HIGH, ERR) == ENABLING
    assert rig.tick(12, HIGH, ERR) == HOLD
    assert rig.one(sw=LOW, err=ERR) == TRIPPED
    assert rig.wait_for(READY, 80, sw=LOW, err=ERR) <= 60
    rig.check_host()
    print("  CH6 middle in HOLD: TRIPPED SBUS; low required")

    # Stale SBUS while READY -> MONITOR/NO_RC, no enable
    rig = ctx.fresh_rig()
    lib = rig.lib
    assert rig.tick(150, LOW, 0) == READY
    assert rig.tick(10, LOW, 2) == MONITOR
    assert rig.status() == "NO_RC", rig.status()
    assert lib.enabled_hubs() == lib.enabled_hips() == 0
    assert rig.tick(20, LOW, 0) == READY
    rig.check_host()
    print("  SBUS stale in READY: MONITOR NO_RC, no enable")

    # Loss during ENABLING: no auto-arm when the link comes back high
    rig = ctx.fresh_rig()
    lib = rig.lib
    assert rig.tick(150, LOW, 0) == READY
    assert rig.tick(1, HIGH, 0) == ENABLING
    assert lib.enabled_hubs() == 2 and lib.enabled_hips() == 4
    assert rig.one(sw=HIGH, err=2) == TRIPPED
    assert rig.status() == "SBUS", rig.status()
    assert rig.tick(100, HIGH, 2) == TRIPPED
    assert rig.tick(100, HIGH, 0) == TRIPPED, "SBUS loss during ENABLING auto-armed"
    assert rig.wait_for(READY, 80, sw=LOW, err=0) <= 60
    assert rig.tick(1, HIGH, 0) == ENABLING
    assert rig.tick(12, HIGH, 0) == HOLD
    assert rig.one(sw=LOW, err=0) == TRIPPED
    assert rig.wait_for(READY, 80, sw=LOW, err=0) <= 60
    rig.check_host()
    print("  SBUS loss during ENABLING: no auto-arm after link high")


def test_imu_drive_can_faults(ctx):
    # IMU sample failure
    rig = ctx.fresh_rig(strict=True, legacy=True)
    lib = rig.lib
    arm(rig)
    for _ in range(10):
        assert rig.one(sw=HIGH, err=ERR) == HOLD
    assert rig.one(sw=HIGH, err=5) == TRIPPED
    assert rig.status() == "IMU", rig.status()
    assert not any(rig.out)
    assert rig.tick(120, HIGH, 0) == TRIPPED
    assert lib.off_status() == 63 and lib.read_hot() == 0
    assert rig.wait_for(READY, 80, sw=LOW, err=0) <= 60
    rig.check_host()
    print("  strict: IMU failure -> TRIPPED IMU, off 63, low recovers")

    # LA feedback missing -> DRIVE, then OFF_MISSING because LA never acks off
    rig = ctx.fresh_rig(strict=True, legacy=True)
    lib = rig.lib
    arm(rig)
    for _ in range(10):
        assert rig.one(sw=HIGH, err=ERR) == HOLD
    # Feedback freshness (6 ms) trips on the fourth missing frame, not the first.
    assert rig.tick(10, HIGH, 1) == TRIPPED
    assert rig.status() == "DRIVE", rig.status()
    assert not any(rig.out)
    assert rig.tick(150, HIGH, 1) == TRIPPED
    assert rig.status() == "OFF_MISSING", rig.status()
    assert rig.color() == RED, hex(rig.color())
    assert lib.read_latched() == 1
    assert lib.off_status() == 62, lib.off_status()
    assert lib.stop_attempts() == 10
    assert rig.tick(100, LOW, 1) == TRIPPED
    assert rig.tick(100, HIGH, 1) == TRIPPED
    assert rig.tick(100, HIGH, 0) == TRIPPED
    rig.check_host()
    print("  strict: LA feedback lost -> DRIVE -> OFF_MISSING latched (off=62, 10 tries)")

    # RW feedback missing while active -> DRIVE, recovers when bus is healthy
    rig = ctx.fresh_rig(strict=True, legacy=True)
    lib = rig.lib
    arm(rig)
    for _ in range(10):
        assert rig.one(sw=HIGH, err=ERR) == HOLD
    assert rig.tick(10, HIGH, 8) == TRIPPED
    assert rig.status() == "DRIVE", rig.status()
    assert rig.tick(120, HIGH, 0) == TRIPPED
    assert lib.off_status() == 63 and lib.read_hot() == 0
    assert rig.wait_for(READY, 80, sw=LOW, err=0) <= 60
    rig.check_host()
    print("  strict: RW feedback lost -> DRIVE, off 63, low recovers")

    # STRICT build (FULL_HOLD_NO_AUTO_STOP=0): LIMIT_LEGS in HOLD still trips.
    # Upper window boundary is 83.5 deg and lower is 27.5 deg (was 29..82).
    rig = ctx.fresh_rig(strict=True, legacy=True)
    lib = rig.lib
    arm(rig)
    for _ in range(10):
        assert rig.one(sw=HIGH, err=ERR) == HOLD
    rig.s[0] = 84.5 * DEG
    assert rig.one(sw=HIGH, err=ERR) == TRIPPED
    assert rig.status() == "LIMIT_LEGS", rig.status()
    assert not any(rig.out)
    rig.s[0] = HIP120
    assert rig.tick(120, HIGH, ERR) == TRIPPED
    assert lib.off_status() == 63
    assert rig.wait_for(READY, 80, sw=LOW, err=ERR) <= 60
    assert rig.tick(1, HIGH, ERR) == ENABLING
    assert rig.tick(12, HIGH, ERR) == HOLD
    assert rig.one(sw=LOW, err=ERR) == TRIPPED
    assert rig.wait_for(READY, 80, sw=LOW, err=ERR) <= 60
    rig.check_host()
    print("  strict: hip 84.5 deg -> LIMIT_LEGS, off 63, low recovers")

    # Lower bound: 26 deg < 27.5 deg, so the strict build also trips.
    rig = ctx.fresh_rig(strict=True, legacy=True)
    lib = rig.lib
    arm(rig)
    for _ in range(10):
        assert rig.one(sw=HIGH, err=ERR) == HOLD
    rig.s[0] = 26 * DEG
    assert rig.one(sw=HIGH, err=ERR) == TRIPPED
    assert rig.status() == "LIMIT_LEGS", rig.status()
    assert not any(rig.out)
    rig.s[0] = HIP120
    assert rig.tick(120, HIGH, ERR) == TRIPPED
    assert lib.off_status() == 63
    assert rig.wait_for(READY, 80, sw=LOW, err=ERR) <= 60
    rig.check_host()
    print("  strict: hip 26 deg -> LIMIT_LEGS, off 63, low recovers")

    # CAN bus-off -> CAN -> OFF_MISSING (all drives silent during disable)
    rig = ctx.fresh_rig(strict=True, legacy=True)
    lib = rig.lib
    arm(rig)
    for _ in range(10):
        assert rig.one(sw=HIGH, err=ERR) == HOLD
    assert rig.one(sw=HIGH, err=4) == TRIPPED
    assert rig.status() == "CAN", rig.status()
    assert rig.tick(150, HIGH, 4) == TRIPPED
    assert rig.status() == "OFF_MISSING", rig.status()
    assert lib.read_latched() == 1
    assert lib.off_status() == 0 and lib.stop_attempts() == 10
    assert rig.tick(100, LOW, 4) == TRIPPED
    assert rig.tick(100, HIGH, 4) == TRIPPED
    rig.check_host()
    print("  strict: CAN bus-off -> CAN -> OFF_MISSING latched (off=00, 10 tries)")

    # Active CAN RF0L, EP and TXBRP -> CAN; RF0L recovers, silent-bus faults latch
    for err, latch in ((38, False), (33, True), (35, True)):
        rig = ctx.fresh_rig(strict=True, legacy=True)
        lib = rig.lib
        arm(rig)
        for _ in range(10):
            assert rig.one(sw=HIGH, err=ERR) == HOLD
        assert rig.one(sw=HIGH, err=err) == TRIPPED
        assert rig.status() == "CAN", f"err={err}: {rig.status()}"
        assert not any(rig.out)
        if latch:
            assert rig.tick(150, HIGH, err) == TRIPPED
            assert rig.status() == "OFF_MISSING", f"err={err}: {rig.status()}"
            assert lib.read_latched() == 1 and lib.off_status() == 0
        else:
            assert rig.tick(120, HIGH, 0) == TRIPPED
            assert lib.off_status() == 63 and lib.read_hot() == 0
            assert rig.wait_for(READY, 80, sw=LOW, err=0) <= 60
        rig.check_host()
    print("  strict: active CAN RF0L/EP/TXBRP -> CAN; RF0L recovers, EP/TXBRP latch OFF_MISSING")


def test_passive_can_tolerance(ctx):
    # R30 behaviour: degraded/off buses while passive must not latch a trip.
    for err in (4, 33, 35, 36, 37):
        rig = ctx.fresh_rig()
        lib = rig.lib
        assert rig.tick(120, LOW, err) == MONITOR, f"err={err}: {rig.status()}"
        assert rig.status() == "CHECK_DRIVES", f"err={err}: {rig.status()}"
        assert rig.color() == WAIT, f"err={err}: {hex(rig.color())}"
        assert lib.enabled_hubs() == lib.enabled_hips() == 0
        assert rig.tick(240, LOW, 0) == READY, f"err={err}: {rig.status()}"
        assert rig.color() == BLUE, f"err={err}: {hex(rig.color())}"
        assert rig.tick(1, HIGH, 0) == ENABLING
        assert lib.enabled_hubs() == 2 and lib.enabled_hips() == 4
        assert rig.tick(12, HIGH, 0) == HOLD
        assert rig.one(sw=LOW, err=0) == TRIPPED
        assert rig.wait_for(READY, 80, sw=LOW, err=0) <= 60
        rig.check_host()
    print("  passive bus-off/EP/TXBRP/RF0L/EP-fresh: MONITOR CHECK_DRIVES, then READY/HOLD")


def test_ack_paths(ctx):
    # RW misses the first all-six enable ACK -> NO_ACK, soft retry while high
    rig = ctx.fresh_rig()
    lib = rig.lib
    assert rig.tick(120, LOW, 0) == READY
    assert rig.one(sw=HIGH, err=34) == ENABLING
    assert lib.enabled_hubs() == 2 and lib.enabled_hips() == 4
    assert rig.tick(4, HIGH, 34) == ENABLING
    assert rig.tick(12, HIGH, 34) == TRIPPED
    assert rig.status() == "NO_ACK", rig.status()
    assert lib.off_status() == 63
    assert rig.tick(140, HIGH, 34) == HOLD
    assert rig.status() == "STAND", rig.status()
    assert lib.enabled_hubs() == 4 and lib.enabled_hips() == 8
    assert rig.one(sw=LOW, err=34) == TRIPPED
    assert rig.wait_for(READY, 80, sw=LOW, err=0) <= 60
    rig.check_host()
    print("  enable ACK missing -> NO_ACK -> off 63 -> auto retry while high -> HOLD")

    # RW ACK arrives 10 ms late; 30 ms window accepts it without a disable
    rig = ctx.fresh_rig()
    lib = rig.lib
    assert rig.tick(150, LOW, 0) == READY
    assert rig.one(sw=HIGH, err=40) == ENABLING
    assert rig.tick(4, HIGH, 40) == ENABLING
    assert rig.one(sw=HIGH, err=40) == HOLD
    assert lib.stop_attempts() == 0 and lib.off_status() == 0
    assert lib.enabled_hubs() == 2 and lib.enabled_hips() == 4
    assert rig.one(sw=LOW, err=40) == TRIPPED
    assert rig.wait_for(READY, 80, sw=LOW, err=0) <= 60
    rig.check_host()
    print("  late ACK (10 ms) accepted inside the 30 ms ENABLING window")

    # ENABLING timeout + missing RW disable ACK -> OFF_MISSING latch
    rig = ctx.fresh_rig()
    lib = rig.lib
    assert rig.tick(100, LOW, 0) == READY
    assert rig.one(sw=HIGH, err=22) == ENABLING
    assert lib.enabled_hubs() == 2 and lib.enabled_hips() == 4
    assert rig.tick(20, HIGH, 22) == TRIPPED
    assert rig.tick(80, HIGH, 22) == TRIPPED
    assert rig.status() == "OFF_MISSING", rig.status()
    assert lib.off_status() == 31, lib.off_status()
    assert lib.stop_attempts() == 10
    assert lib.read_latched() == 1
    assert rig.tick(200, HIGH, 22) == TRIPPED
    assert rig.tick(200, LOW, 22) == TRIPPED
    assert rig.color() == RED, hex(rig.color())
    rig.check_host()
    print("  ENABLING timeout with RW off ACK missing -> OFF_MISSING latched (off=31)")

    # CH6 low in HOLD with RW off ACK missing -> OFF_MISSING latch
    rig = ctx.fresh_rig()
    lib = rig.lib
    arm(rig)
    for _ in range(10):
        assert rig.one(sw=HIGH, err=ERR) == HOLD
    assert rig.one(sw=LOW, err=29) == TRIPPED
    assert rig.status() == "CH6", rig.status()
    assert rig.tick(150, HIGH, 29) == TRIPPED
    assert rig.status() == "OFF_MISSING", rig.status()
    assert lib.off_status() == 31 and lib.stop_attempts() == 10
    assert lib.read_latched() == 1
    assert rig.tick(100, LOW, 29) == TRIPPED
    assert rig.tick(100, HIGH, 29) == TRIPPED
    rig.check_host()
    print("  CH6 stop with RW off ACK missing -> OFF_MISSING latched (off=31)")

    # RW off ACK missing for the first two attempts only; third attempt succeeds
    rig = ctx.fresh_rig()
    lib = rig.lib
    arm(rig)
    for _ in range(10):
        assert rig.one(sw=HIGH, err=ERR) == HOLD
    assert rig.one(sw=LOW, err=30) == TRIPPED
    assert rig.status() == "CH6", rig.status()
    assert rig.wait_for(READY, 80, sw=LOW, err=30) <= 70
    assert lib.stop_attempts() == 3, lib.stop_attempts()
    assert lib.off_status() == 63 and lib.read_latched() == 0
    rig.check_host()
    print("  RW off ACK missing twice -> third attempt confirms off, re-armed to READY")

    # CH6 low during ENABLING
    rig = ctx.fresh_rig()
    lib = rig.lib
    assert rig.tick(150, LOW, 0) == READY
    assert rig.one(sw=HIGH, err=0) == ENABLING
    assert lib.enabled_hubs() == 2 and lib.enabled_hips() == 4
    assert rig.one(sw=LOW, err=0) == TRIPPED
    assert rig.status() == "CH6", rig.status()
    assert rig.tick(100, LOW, 0) == READY
    assert lib.off_status() == 63
    assert lib.enabled_hubs() == 2 and lib.enabled_hips() == 4
    assert rig.tick(1, HIGH, 0) == ENABLING
    assert rig.tick(12, HIGH, 0) == HOLD
    assert rig.one(sw=LOW, err=0) == TRIPPED
    assert rig.wait_for(READY, 80, sw=LOW, err=0) <= 60
    rig.check_host()
    print("  CH6 low during ENABLING disables all six, a fresh low re-arms")


def test_start_reject(ctx):
    # Tilt >= 15 deg at the first frame: refusal + retry while high + LAST_REJECT
    rig = ctx.fresh_rig()
    lib = rig.lib
    oc10_expected = int(round(cfg("MOTION_LEG_CENTER", 0.150) * 1000 * 10))
    assert rig.tick(150, LOW, ERR) == READY
    rig.s[12] = 38.3 * DEG
    assert rig.one(sw=HIGH, err=ERR) == MONITOR
    assert rig.status() == "TILT_LIMIT", rig.status()
    assert rig.color() == RED, hex(rig.color())
    assert lib.enabled_hubs() == lib.enabled_hips() == 0
    assert not any(rig.out)
    assert text(lib.read_refusal_why()) == "TILT_LIMIT"
    assert lib.read_refusal_oc10(0) == oc10_expected and lib.read_refusal_oc10(1) == oc10_expected
    for _ in range(160):
        assert rig.one(sw=HIGH, err=ERR) == MONITOR
    lines = log_lines(lib)
    assert any(l.startswith("FULL MONITOR TILT_LIMIT") for l in lines), [l[:100] for l in lines[-6:]]
    reject = [l for l in lines if l.startswith("FULL LAST_REJECT TILT_LIMIT")]
    assert reject, [l[:100] for l in lines[-8:]]
    assert f"OC10={oc10_expected},{oc10_expected}" in reject[0], reject[0]
    assert lib.enabled_hubs() == lib.enabled_hips() == 0
    # pose restored: retry while CH6 stays high
    rig.s[12] = 0.0
    assert rig.wait_for(HOLD, 120, sw=HIGH, err=ERR) <= 70
    assert lib.enabled_hubs() == 2 and lib.enabled_hips() == 4
    assert rig.color() == GREEN, hex(rig.color())
    assert rig.one(sw=LOW, err=ERR) == TRIPPED
    assert rig.wait_for(READY, 80, sw=LOW, err=ERR) <= 60
    rig.check_host()
    print("  TILT_LIMIT first-frame refusal, LAST_REJECT telemetry, auto-retry while high")

    # Wheel speed above the running 12 rad/s envelope: SUPPORT_LIMIT
    rig = ctx.fresh_rig()
    lib = rig.lib
    # err=0 so the passive hub 0xCC feedback is present and the wheel speed is
    # visible in the very first frame check (fault codes >=15 also model the
    # "6620 silent on 0xCC" case in replay.c's feed table).
    assert rig.tick(150, LOW, 0) == READY
    rig.s[8] = 13.0
    assert rig.tick(12, LOW, 0) == READY
    assert rig.tick(3, HIGH, 0) == MONITOR
    assert rig.status() == "SUPPORT_LIMIT", rig.status()
    assert rig.color() == RED, hex(rig.color())
    assert lib.enabled_hubs() == lib.enabled_hips() == 0
    rig.s[8] = 0.0
    assert rig.wait_for(HOLD, 120, sw=HIGH, err=0) <= 70
    assert lib.enabled_hubs() == 2 and lib.enabled_hips() == 4
    assert rig.one(sw=LOW, err=0) == TRIPPED
    assert rig.wait_for(READY, 80, sw=LOW, err=0) <= 60
    rig.check_host()
    print("  wheel speed > 12 rad/s first frame -> SUPPORT_LIMIT, restored pose re-arms")

    # Folded legs are refused (SUPPORT_LIMIT) but still show READY while low.
    rig = ctx.fresh_rig()
    lib = rig.lib
    set_hips(rig.s, 81.8, -84.8, 84.5, -81.9)
    assert rig.tick(150, LOW, ERR) == READY
    assert rig.one(sw=HIGH, err=ERR) == MONITOR
    assert rig.status() == "SUPPORT_LIMIT", rig.status()
    assert rig.color() == RED, hex(rig.color())
    assert lib.enabled_hubs() == lib.enabled_hips() == 0
    rig.s = stance()
    assert rig.wait_for(HOLD, 120, sw=HIGH, err=ERR) <= 70
    assert lib.enabled_hubs() == 2 and lib.enabled_hips() == 4
    assert rig.one(sw=LOW, err=ERR) == TRIPPED
    assert rig.wait_for(READY, 80, sw=LOW, err=ERR) <= 60
    rig.check_host()
    print("  folded stance -> SUPPORT_LIMIT; normal stance re-arms without CH6 low")

    # Hanging legs (hips below the 29 deg solve window) are refused too.
    rig = ctx.fresh_rig()
    lib = rig.lib
    set_hips(rig.s, 21.19, -24.51, 24.21, -21.37)
    assert rig.tick(150, LOW, ERR) == READY
    assert rig.one(sw=HIGH, err=ERR) == MONITOR
    assert rig.status() == "SUPPORT_LIMIT", rig.status()
    assert rig.tick(100, HIGH, ERR) == MONITOR
    assert lib.enabled_hubs() == lib.enabled_hips() == 0
    rig.check_host()
    print("  hanging stance -> SUPPORT_LIMIT, never enables")


def test_tick_late(ctx):
    # TICK: three identical HAL timestamps (stalled counter)
    rig = ctx.fresh_rig(strict=True, legacy=True)
    lib = rig.lib
    arm(rig)
    for _ in range(10):
        assert rig.one(sw=HIGH, err=ERR) == HOLD
    assert rig.one(sw=HIGH, err=50) == HOLD
    assert rig.one(sw=HIGH, err=50) == HOLD
    assert rig.one(sw=HIGH, err=50) == TRIPPED
    assert rig.status() == "TICK", rig.status()
    assert rig.color() == RED, hex(rig.color())
    assert not any(rig.out)
    assert rig.tick(120, HIGH, 0) == TRIPPED
    assert lib.off_status() == 63
    assert rig.tick(100, HIGH, 0) == TRIPPED, "TICK trip auto-cleared while high"
    assert rig.wait_for(READY, 80, sw=LOW, err=0) <= 60
    rig.check_host()
    print("  strict: three equal HAL ticks -> TICK, off 63, low clears")

    # LATE: DWT cycle gap > 1.5 * 2 ms period (stand_task guard)
    rig = ctx.fresh_rig(strict=True, legacy=True)
    lib = rig.lib
    arm(rig)
    for _ in range(10):
        assert rig.one(sw=HIGH, err=ERR) == HOLD
    assert rig.one(sw=HIGH, err=51) == TRIPPED
    assert rig.status() == "LATE", rig.status()
    assert not any(rig.out)
    assert rig.tick(120, HIGH, 0) == TRIPPED
    assert lib.off_status() == 63
    assert rig.wait_for(READY, 80, sw=LOW, err=0) <= 60
    rig.check_host()
    print("  strict: DWT gap > 1.5 period -> LATE, off 63, low clears")

    # LATE: HAL tick advances 2 ms inside step()
    rig = ctx.fresh_rig(strict=True, legacy=True)
    lib = rig.lib
    arm(rig)
    for _ in range(10):
        assert rig.one(sw=HIGH, err=ERR) == HOLD
    assert rig.one(sw=HIGH, err=52) == TRIPPED
    assert rig.status() == "LATE", rig.status()
    assert not any(rig.out)
    assert rig.tick(120, HIGH, 0) == TRIPPED
    assert lib.off_status() == 63
    assert rig.wait_for(READY, 80, sw=LOW, err=0) <= 60
    rig.check_host()
    print("  strict: HAL tick advancing 2 ms inside step() -> LATE, off 63, low clears")


def test_motor_tx_failures(ctx):
    # ENABLE_TX: first enable frame cannot be queued
    rig = ctx.fresh_rig(strict=True, legacy=True)
    lib = rig.lib
    assert rig.tick(150, LOW, 0) == READY
    assert rig.one(sw=HIGH, err=54) == TRIPPED
    assert rig.status() == "ENABLE_TX", rig.status()
    assert rig.color() == RED, hex(rig.color())
    assert lib.enabled_hubs() == lib.enabled_hips() == 0
    assert lib.read_hot() == 1
    assert not any(rig.out)
    seen = set()
    for _ in range(160):
        st = rig.one(sw=HIGH, err=54)
        seen.add(st)
        assert st != HOLD, "HOLD reached although enable TX always fails"
        assert not any(rig.out)
    assert seen <= {MONITOR, TRIPPED}, seen
    assert lib.enabled_hubs() == lib.enabled_hips() == 0
    assert rig.wait_for(READY, 80, sw=LOW, err=0) <= 40
    rig.check_host()
    print("  strict: enable TX failure -> ENABLE_TX, retries while high, never HOLD")

    # TX: LA torque frame cannot be queued in HOLD
    rig = ctx.fresh_rig(strict=True, legacy=True)
    lib = rig.lib
    arm(rig)
    for _ in range(10):
        assert rig.one(sw=HIGH, err=ERR) == HOLD
    assert rig.one(sw=HIGH, err=55) == TRIPPED
    assert rig.status() == "TX", rig.status()
    assert not any(rig.out)
    assert rig.tick(120, HIGH, 0) == TRIPPED
    assert lib.off_status() == 63
    assert rig.wait_for(READY, 80, sw=LOW, err=0) <= 60
    rig.check_host()
    print("  strict: torque TX failure -> TX, off 63, low recovers")


def test_left_right_still(ctx):
    # R11 one-sided no-response guard, same schedule as verify_fixed.py.
    for moving, expected in ((11, "LW_STILL"), (8, "RW_STILL")):
        rig = ctx.fresh_rig(strict=True, legacy=True)
        lib = rig.lib
        assert rig.tick(120, LOW, ERR_MIXED) == READY
        assert rig.tick(1, HIGH, ERR_MIXED) == ENABLING
        assert rig.tick(12, HIGH, ERR_MIXED) == HOLD
        rig.s[12] = 0.12
        rig.s[moving] = 4.0
        assert rig.tick(50, HIGH, ERR_MIXED) == HOLD
        rig.s[8] = rig.s[11] = 4.0
        assert rig.tick(5, HIGH, ERR_MIXED) == HOLD
        rig.s[19 - moving] = 0.0
        assert rig.tick(59, HIGH, ERR_MIXED) == HOLD
        assert rig.one(sw=HIGH, err=ERR_MIXED) == TRIPPED
        assert rig.status() == expected, f"{expected}: {rig.status()}"
        assert not any(rig.out)
        assert rig.tick(15, HIGH, ERR_MIXED) == TRIPPED
        assert lib.off_status() == 63
        rig.check_host()
        print(f"  strict: {expected}: one-sided stall guard trips after 60 cycles")


# --------------------------------------------------------------------------
# Tests: motion integration in HOLD
# --------------------------------------------------------------------------
def _motion_vectors(lib):
    return (lib.read_cmd_speed(), lib.read_cmd_turn(), lib.read_cmd_leg(),
            lib.read_cmd_leg_rate(), lib.read_target_speed(), lib.read_target_turn(),
            lib.read_target_leg(), lib.read_leg_setpoint())


def _motion_rest(lib, tol=1e-6):
    center = cfg("MOTION_LEG_CENTER", 0.150)
    v = _motion_vectors(lib)
    return (abs(v[0]) <= tol and abs(v[1]) <= tol and abs(v[2] - center) <= tol and
            abs(v[3]) <= tol and abs(v[4]) <= tol and abs(v[5]) <= tol and
            abs(v[6] - center) <= tol and abs(v[7] - center) <= tol)


def _motion_targets_rest(lib, tol=1e-6):
    """Targets only: before the first new_run() the static MotionState starts at
    leg=0 and ramps toward MOTION_LEG_CENTER, while balance_step is not called
    in READY.  target_leg and leg_setpoint are already at centre."""
    center = cfg("MOTION_LEG_CENTER", 0.150)
    v = _motion_vectors(lib)
    return (abs(v[4]) <= tol and abs(v[5]) <= tol and abs(v[6] - center) <= tol and
            abs(v[7] - center) <= tol and abs(v[0]) <= tol and abs(v[1]) <= tol)


def test_impact_guards(ctx):
    rig, lib = _enter_hold(ctx)
    lib.inject_acc.argtypes = [F]*3
    lib.inject_acc(0, 0, 0)
    rig.one(HIGH)
    assert lib.read_tolerant() == 1 and lib.read_shock_ticks() == 0
    lib.inject_acc(0, 0, 1)
    lib.rc_set(2, fwd_raw())
    rig.tick(20, HIGH)
    assert lib.read_motion_used()
    lib.inject_acc(0, 0, 0)
    rig.tick(55, HIGH)
    assert lib.read_tolerant() == 1 and lib.read_shock_ticks() == 55
    rig.one(HIGH)
    assert lib.read_tolerant() == 2 and lib.read_shock_ticks() == 55
    lib.inject_acc(0, 0, 1)
    rig.one(HIGH)
    lib.inject_acc(0, 0, 3)
    rig.one(HIGH)
    assert lib.read_shock_ticks() == 56
    rig.one(HIGH, err=5)
    assert lib.read_tolerant() == 3 and lib.read_shock_ticks() == 56
    rig.check_host()

    for sign in (1, -1):
        rig, lib = _enter_hold(ctx)
        lib.rc_set(2, 1255 if sign > 0 else 729)
        for _ in range(650):
            rig.s[8] = rig.s[11] = lib.read_cmd_speed()/.068
            rig.one(HIGH)
        assert lib.read_hits() == 0
        rig.s[8] = rig.s[11] = -sign*6
        rig.tick(3, HIGH)
        assert lib.read_hits() == 1 and abs(rig.out[2]) > .70, list(rig.out)
        rig.one(HIGH, err=5)
        assert lib.read_tolerant() == 1
        assert_caps(lib, rig.out, "stale IMU during recovery")
        rig.s[8] = rig.s[11] = 0
        rig.tick(130, HIGH)
        assert_caps(lib, rig.out, "expired recovery")
        rig.one(LOW)
        assert_state(rig, TRIPPED)
        rig.check_host()


def test_drop_guards(ctx):
    rig, lib = _enter_hold(ctx)
    lib.inject_acc.argtypes = [F]*3
    lib.inject_acc(0, 0, 1)
    lib.rc_set(2, 1255)
    for _ in range(650):
        rig.s[8] = rig.s[11] = lib.read_cmd_speed()/.068
        rig.one(HIGH)
    speed = rig.s[8]

    def pose(mm, rate):
        rig.s = stance(mm)
        rig.s[6] = rig.s[9] = -rate
        rig.s[7] = rig.s[10] = rate
        rig.s[8] = rig.s[11] = speed

    pose(174, 3)
    rig.one(HIGH)
    assert lib.read_drops() == 0  # extension alone
    lib.inject_acc(0, 0, 0)
    rig.one(HIGH)
    assert lib.read_drops() == 1
    pose(180, 0)
    rig.tick(124, HIGH)
    assert lib.read_shock_ticks() == 125 and not lib.read_tolerant()
    rig.one(HIGH)
    assert lib.read_tolerant() == 1 and lib.read_shock_ticks() == 125
    lib.inject_acc(0, 0, 1)
    pose(142, -6)
    rig.one(HIGH)
    assert 2. < max(abs(rig.out[i]) for i in (0, 1, 3, 4)) <= 5.2
    rig.one(HIGH, err=5)
    assert lib.read_tolerant() == 2
    assert_caps(lib, rig.out, "stale IMU after touchdown")
    rig.tick(50, HIGH)
    assert_caps(lib, rig.out, "expired landing")
    rig.check_host()


def test_diagonal_guards(ctx):
    for lead in (0, 3):
        rig, lib = _enter_hold(ctx)
        lib.inject_acc.argtypes = [F]*3
        lib.inject_acc(0, 0, 1)
        lib.rc_set(2, 1255)
        for _ in range(1500):
            rig.s[8] = rig.s[11] = lib.read_cmd_speed()/.068
            rig.one(HIGH)
        speed = rig.s[8]

        def extend(mm):
            rig.s = stance()
            leg = stance(mm)
            rig.s[lead], rig.s[lead+1] = leg[0], leg[1]
            rig.s[6+lead], rig.s[7+lead] = -1., 1.
            rig.s[8] = rig.s[11] = speed
            lib.inject_acc(0, 0, .92)
            rig.one(HIGH)

        extend(151.1)
        assert lib.read_diagonal() == 0  # isolated one-tick disturbance
        rig.s = stance()
        rig.s[8] = rig.s[11] = speed
        lib.inject_acc(0, 0, 1)
        rig.tick(80, HIGH)
        extend(150.5)
        extend(150.9)
        assert lib.read_diagonal() == 1 and lib.read_hits() == 0, (
            speed, lib.read_cmd_speed(), lib.read_bal_speed(),
            lib.read_bal_length(0), lib.read_bal_length(1))
        assert 2. < max(abs(rig.out[i]) for i in (0, 1, 3, 4)) <= 5.2
        assert rig.out[lead+2] < 0 and rig.out[5-lead] > 0
        rig.one(HIGH, err=5)
        assert lib.read_tolerant() == 1
        assert_caps(lib, rig.out, "stale IMU during diagonal recovery")
        rig.one(LOW)
        assert_state(rig, TRIPPED)
        rig.check_host()


def test_idle_yaw(ctx):
    rig = ctx.fresh_rig()
    lib = rig.lib
    lib.set_idle_z.argtypes = [F]
    lib.read_idle_z.restype = F
    lib.set_idle_z(.010)
    assert rig.tick(800, LOW) == READY
    assert lib.read_idle_z() == 0.
    lib.set_idle_z(.003)
    assert rig.tick(799, LOW) == READY and lib.read_idle_z() == 0.
    assert rig.one(LOW) == READY and abs(lib.read_idle_z()-.003)<1e-7
    arm(rig)
    lib.set_idle_z(.004)
    assert rig.tick(1000, HIGH) == HOLD
    assert abs(lib.read_idle_z()-.003)<1e-7
    assert abs(lib.read_bal_yaw()-.002)<1e-5
    rig.check_host()


def test_motion_forward_integration(ctx):
    rig = ctx.fresh_rig()
    lib = rig.lib
    arm(rig)
    leg_center = cfg("MOTION_LEG_CENTER", 0.150)
    speed_max = cfg("MOTION_SPEED_MAX", 3.0)
    speed_step = cfg("MOTION_SPEED_ACCEL", 0.60) * 0.002
    speed_ticks = int(math.ceil(speed_max / speed_step - 1e-6))
    fast = fwd_raw()
    # zero-stick HOLD: controller got a rest command
    assert _motion_rest(lib), _motion_vectors(lib)
    assert lib.read_bal_speed_cmd() == 0.0 and lib.read_bal_turn_cmd() == 0.0
    assert abs(lib.read_bal_leg_cmd() - leg_center) < 1e-6

    lib.rc_set(2, fast)  # CH2 full forward: 2026-12-16 user test -> high raw
    lib.rc_set(9, 1300)  # CH9 VRA for [RC]/LED telemetry
    iref = 0.0
    yawref = 0.0
    for k in range(3000):
        assert rig.one(sw=HIGH, err=ERR) == HOLD, (
            f"left HOLD at tick {k}: {rig.status()} {text(lib.host_error_text())}"
        )
        assert_caps(lib, rig.out, f"forward k={k}")
        cmd = lib.read_cmd_speed()
        turn = lib.read_cmd_turn()
        leg = lib.read_cmd_leg()
        leg_rate = lib.read_cmd_leg_rate()
        assert abs(lib.read_target_speed() - speed_max) < 1e-6
        assert abs(lib.read_target_turn()) < 1e-9
        assert abs(lib.read_target_leg() - leg_center) < 1e-6
        assert abs(lib.read_bal_speed_cmd() - cmd) < 1e-6
        assert abs(lib.read_bal_turn_cmd() - turn) < 1e-6
        assert abs(lib.read_bal_leg_cmd() - leg) < 1e-6
        assert abs(lib.read_bal_leg_rate() - leg_rate) < 1e-6
        iref += cmd * 0.002
        yawref += turn * 0.002
        if k == 0:
            assert abs(cmd - 4.8e-6) < 1e-7
        # Synthetic wheels are blocked. Do not integrate 6 seconds of debt.
        assert cmd <= .31 and abs(lib.read_bal_iref()-lib.read_path()) <= .36001
        if k < 500:
            assert abs(lib.read_bal_iref()-iref) < .003
    assert .28 < lib.read_cmd_speed() < .31
    assert abs(lib.read_bal_iref()-lib.read_path()-.36) < 1e-5
    rig.check_host()

    # Telemetry blocks and [MOT] fields
    lines = log_lines(lib)
    bat = [l for l in lines if l.startswith("[BAT]")]
    errs = [l for l in lines if l.startswith("[ERR]")]
    rc_vra = [l for l in lines if l.startswith("[RC] VRA")]
    rc_ch = [l for l in lines if l.startswith("[RC] CH1..CH10:")]
    mot = [l for l in lines if l.startswith("[MOT]")]
    assert bat and errs and rc_vra and rc_ch and mot, (len(bat), len(errs), len(rc_vra), len(rc_ch), len(mot))
    assert bat[0] == "[BAT] 23.456 V | 3.909 V/cell | SoC 78% | ADC 33456 | OK", bat[0]
    assert errs[0] == "[ERR] LED frame errors: BAT 0 | AMB1 0 | AMB2 0 | log_drop 0", errs[0]
    assert rc_vra[0].startswith("[RC] VRA CH9 raw=1300 duty="), rc_vra[0]
    assert "online=1" in rc_vra[0] and "frames=" in rc_vra[0], rc_vra[0]
    expected_rc = f"[RC] CH1..CH10: 992 {fast} 992 992 992 1792 992 992 1300 992"
    assert rc_ch[0] == expected_rc, (rc_ch[0], expected_rc)
    leg_mm = int(round(leg_center * 1000))
    assert any(f"tgt v=3000 w=0 leg={leg_mm}" in l for l in mot), mot[-3:]
    assert any("drive=1 risk=" in l and "zCorr=" in l for l in mot), mot[-3:]
    assert any("iref=" in l and "mm yawref=0 mrad" in l for l in mot), mot[-1]
    assert any(l.startswith("FULL HOLD STAND") for l in lines)
    assert any("tol=0 tolwhy=-" in l for l in lines if l.startswith("FULL HOLD")), "normal HOLD tol fields"
    assert not any(l.startswith(("R30,", "T30,")) for l in lines), "replay emitted before stop"
    hold_tele = [l for l in lines if l.startswith("FULL HOLD")]
    assert len(hold_tele) >= 55, len(hold_tele)
    assert len(mot) >= 6, len(mot)

    # CH6 low while moving: targets zero immediately, drives off, then motion_init
    assert rig.one(sw=LOW, err=ERR) == TRIPPED
    assert rig.status() == "CH6", rig.status()
    assert not any(rig.out)
    assert lib.read_target_speed() == 0.0
    assert lib.read_target_turn() == 0.0
    assert abs(lib.read_target_leg() - leg_center) < 1e-6
    assert lib.read_cmd_speed()==0.
    assert abs(lib.read_cmd_leg() - leg_center) < 1e-6
    n = rig.wait_for(READY, 80, sw=LOW, err=ERR)
    assert n <= 60
    assert lib.off_status() == 63
    assert lib.read_cmd_speed() == 0.0 and lib.read_cmd_turn() == 0.0
    assert abs(lib.read_cmd_leg() - leg_center) < 1e-6 and lib.read_cmd_leg_rate() == 0.0
    assert lib.read_bal_speed_cmd() == 0.0 and lib.read_target_speed() == 0.0
    assert lib.read_tolerant() == 0
    rig.check_host()

    # Replay: drained after the stop by stand_task's 5-tick schedule.
    rig.tick(1300, LOW, ERR)
    lines = log_lines(lib)
    r30 = [l for l in lines if l.startswith("R30,")]
    t30 = [l for l in lines if l.startswith("T30,")]
    hold_ticks = 12 + 3000  # arm's ENABLING->HOLD ticks + loop ticks
    assert len(r30) == hold_ticks // 20, (len(r30), hold_ticks // 20)
    assert len(t30) == hold_ticks // 100, (len(t30), hold_ticks // 100)
    assert lib.read_history_pending() == 0 and lib.read_trend_pending() == 0
    for i, line in enumerate(r30):
        fields = line.split(",")
        assert len(fields) == 26 and fields[0] == "R30", (i, len(fields), line[:80])
        assert int(fields[1]) == 38 + 40 * i, (i, fields[1])
    for i, line in enumerate(t30):
        fields = line.split(",")
        assert len(fields) == 10 and fields[0] == "T30", (i, len(fields), line[:80])
        assert int(fields[1]) == 198 + 200 * i, (i, fields[1])
        assert int(fields[3]) <= int(fields[2]) <= int(fields[4]), line
    # fixed_capture.py still parses the R30/T30 replay stream from the firmware log
    raw = ct.string_at(lib.log_data(), lib.log_len()).splitlines(keepends=True)
    dest = ctx.capture_path("motion")
    with redirect_stdout(io.StringIO()):
        count = fixed_capture.capture(iter(raw), dest)
    assert count == len(r30), (count, len(r30))
    with dest.with_suffix(".csv").open(encoding="utf-8", newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert len(rows) == len(r30)
    assert rows[0]["left_mNm"] != "" and rows[0]["step_l_mNm"] != ""
    with dest.with_suffix(".trend.csv").open(encoding="utf-8", newline="") as stream:
        trend_rows = list(csv.DictReader(stream))
    assert len(trend_rows) == len(t30), (len(trend_rows), len(t30))
    assert int(trend_rows[-1]["ms"]) == 200 * (len(t30) - 1) + 198
    print(f"  CH2={fast} forward: iref={iref:.3f} m, {len(r30)} R30 + {len(t30)} T30 lines, "
          "telemetry/CSV/tol fields OK")


def test_motion_reverse_turn_leg(ctx):
    for raw, extreme, limit in ((172, 105, 120), (1811, 200, 185)):
        rig = arm(ctx.fresh_rig())
        lib = rig.lib
        lib.rc_set(3, raw)
        for _ in range(450):
            rig.s = stance(lib.read_cmd_leg()*1000)
            assert rig.one(HIGH) == HOLD
        assert abs(lib.read_cmd_leg()*1000-extreme) < .01
        lib.rc_set(2, back_raw())
        lib.rc_set(4, turn_neg_raw())
        # One leg remains at the extreme even when commanded height is ready.
        rig.s = stance(limit)
        rig.s[0:2] = stance(extreme)[0:2]
        for _ in range(250):
            assert rig.one(HIGH) == HOLD
            assert lib.read_cmd_speed() == lib.read_cmd_turn() == 0.
        assert abs(lib.read_cmd_leg()*1000-limit) < .01
        rig.s = stance(limit)
        # R20 edge acceleration is 0.21 m/s². Allow 5 s for the same speed.
        for _ in range(2500):
            rig.s[8] = rig.s[11] = lib.read_cmd_speed()/.068
            assert rig.one(HIGH) == HOLD
            assert_caps(lib, rig.out, "reverse")
            assert abs(lib.read_bal_yawref()-lib.read_bal_yaw()) <= .35001
        assert lib.read_cmd_speed() < -.8 and lib.read_cmd_turn() < -.3
        assert not lib.read_tolerant()
        rig.check_host()


def test_motion_not_hold_and_limits(ctx):
    speed_max = cfg("MOTION_SPEED_MAX", 3.0)
    speed_step = cfg("MOTION_SPEED_ACCEL", 0.60) * 0.002
    turn_at_speed = expect_turn_cap(speed_max)
    turn_step = cfg("MOTION_TURN_ACCEL", 3.0) * 0.002
    leg_min = cfg("MOTION_LEG_MIN", 0.105)
    leg_max = cfg("MOTION_LEG_MAX", 0.160)
    leg_center = cfg("MOTION_LEG_CENTER", 0.150)
    leg_step = cfg("MOTION_LEG_RATE", 0.07) * 0.002
    stick_step = cfg("MOTION_LEG_STICK_RATE", 0.07) * 0.002
    leg_down_ticks = int(math.ceil((leg_center - leg_min) / stick_step - 1e-6))
    leg_full_up_ticks = int(math.ceil((leg_max - leg_min) / stick_step - 1e-6))
    fast = fwd_raw()
    tpos = turn_pos_raw()
    lext = leg_ext_raw()

    # Sticks deflected while READY/MONITOR and during ENABLING do not move targets.
    rig = ctx.fresh_rig()
    lib = rig.lib
    lib.rc_set(2, fast)
    lib.rc_set(4, tpos)
    lib.rc_set(3, lext)
    assert rig.tick(150, LOW, ERR) == READY
    for _ in range(50):
        assert rig.one(sw=LOW, err=ERR) == READY
        assert _motion_targets_rest(lib), _motion_vectors(lib)
    assert rig.one(sw=HIGH, err=ERR) == ENABLING
    assert _motion_rest(lib), _motion_vectors(lib)
    assert rig.one(sw=HIGH, err=ERR) == HOLD  # first HOLD tick still starts from rest
    assert _motion_rest(lib), _motion_vectors(lib)
    assert rig.one(sw=HIGH, err=ERR) == HOLD  # next tick the sticks take effect
    v = _motion_vectors(lib)
    assert abs(v[0]-4.8e-6)<1e-7 and abs(v[1]-turn_step)<1e-6
    assert abs(v[2]-(leg_center+leg_step))<2e-6
    assert abs(v[4]-speed_max)<1e-6 and abs(v[5]-expect_turn_cap(0))<1e-6
    lib.rc_set(3, 992)
    for k in range(4600):
        rig.s = stance(lib.read_cmd_leg()*1000)
        rig.s[8] = rig.s[11] = lib.read_cmd_speed()/.068
        assert rig.one(HIGH) == HOLD
        assert_caps(lib, rig.out, "cruise")
    assert lib.read_cmd_speed()==speed_max
    assert abs(lib.read_cmd_turn()-turn_at_speed)<1e-5
    lib.rc_set(3, lext)
    for _ in range(800):
        rig.s = stance(lib.read_cmd_leg()*1000)
        rig.s[8] = rig.s[11] = lib.read_cmd_speed()/.068
        assert rig.one(HIGH) == HOLD
        assert lib.read_cmd_leg() <= .17501
    assert 1.4 < lib.read_cmd_speed() < 3.
    lib.rc_set(3, 992)
    assert rig.tick(20,HIGH) == HOLD
    assert abs(lib.read_leg_setpoint()-.175)<1e-5
    rig.check_host()

    # Out-of-range raw values clamp to the configured limits.  With
    # MOTION_SPEED_REVERSE=1, raw 0 clamps to raw_min -> -3 m/s and raw 2047
    # clamps to raw_max -> +3 m/s.
    rig = ctx.fresh_rig()
    lib = rig.lib
    arm(rig)
    for raw in (0, 2047):
        lib.rc_set(2, raw)
        lib.rc_set(4, raw)
        prior = max(abs(lib.read_cmd_speed()), abs(lib.read_bal_speed()))
        assert rig.one(sw=HIGH, err=ERR) == HOLD
        target_speed = expect_target_speed(raw)
        target_turn = expect_target_turn(raw, prior)
        assert abs(lib.read_target_speed() - target_speed) < 1e-6, (raw, lib.read_target_speed(), target_speed)
        assert abs(lib.read_target_turn() - target_turn) < 1e-6, (raw, lib.read_target_turn(), target_turn)
        assert abs(lib.read_target_leg() - leg_center) < 1e-6
        assert abs(target_speed) == speed_max
    rig.check_host()
    print(f"  raw 0 / 2047 clamp to {expect_target_speed(0):+.2f}/{expect_target_speed(2047):+.2f} m/s, "
          f"{expect_target_turn(0):+.2f}/{expect_target_turn(2047):+.2f} rad/s, "
          f"{leg_center * 1000:.0f} mm")

    # Leg-only incremental limits at rest: raw 0 clamps to raw_min -> retract to
    # 105 mm over leg_down_ticks; raw 2047 clamps to raw_max -> extend to 160 mm.
    rig = ctx.fresh_rig()
    lib = rig.lib
    arm(rig)
    assert expect_leg_axis(0) == -1.0 and expect_leg_axis(2047) == 1.0
    lib.rc_set(3, 0)
    for _ in range(leg_down_ticks + 10):
        assert rig.one(sw=HIGH, err=ERR) == HOLD
    assert abs(lib.read_target_leg() - leg_min) < 2e-6
    assert abs(lib.read_leg_setpoint() - leg_min) < 2e-6
    assert abs(lib.read_cmd_leg() - leg_min) < 2e-6
    assert lib.read_cmd_leg_rate() == 0.0
    lib.rc_set(3, 2047)
    for _ in range(leg_full_up_ticks + 10):
        assert rig.one(sw=HIGH, err=ERR) == HOLD
    assert abs(lib.read_target_leg() - leg_max) < 1e-6
    assert abs(lib.read_leg_setpoint() - leg_max) < 1e-6
    assert abs(lib.read_cmd_leg() - leg_max) < 2e-6
    assert lib.read_cmd_leg_rate() == 0.0
    rig.check_host()
    print(f"  leg-only raw 0 / 2047 ({leg_down_ticks}/{leg_full_up_ticks} ticks) clamp to "
          f"{leg_min * 1000:.0f} / {leg_max * 1000:.0f} mm at rest")


def test_motion_loss_zero(ctx):
    speed_max = cfg("MOTION_SPEED_MAX", 3.)
    fast = fwd_raw()
    for switch, fault, reason in ((LOW, ERR, "CH6"), (HIGH, 2, "SBUS")):
        rig = arm(ctx.fresh_rig())
        lib = rig.lib
        lib.rc_set(2, fast)
        lib.rc_set(4, turn_pos_raw())
        lib.rc_set(3, leg_ext_raw())
        for _ in range(500):
            rig.s = stance(lib.read_cmd_leg()*1000)
            assert rig.one(HIGH) == HOLD
        assert lib.read_cmd_speed()>.15 and lib.read_cmd_turn()>.2
        assert abs(lib.read_cmd_leg()-.185)<1e-6
        assert rig.one(switch, fault) == TRIPPED
        assert rig.status()==reason and not any(rig.out)
        assert _motion_rest(lib)
        if fault==2:
            for _ in range(200):
                assert rig.one(HIGH,2)==TRIPPED and not any(rig.out)
            assert lib.off_status()==63
        rig.s = stance()
        assert rig.wait_for(READY,80,sw=LOW,err=ERR)<=60
        assert _motion_rest(lib)
        rig.check_host()

    # HOLD leg out-of-window while moving (default tolerant build): state stays
    # HOLD, the drive holds the previous torque, motion freezes, and the
    # command resumes as soon as the hip is back inside 27.5..83.5 deg.
    rig = ctx.fresh_rig()
    lib = rig.lib
    arm(rig)
    lib.rc_set(2, fast)
    for _ in range(300):
        assert rig.one(sw=HIGH, err=ERR) == HOLD
    cmd_before = lib.read_cmd_speed()
    held = list(rig.out)
    tol_before = lib.read_tolerant()
    disabled_before = lib.read_disabled_count()
    rig.s[0] = 84.5 * DEG  # just outside the widened window
    assert rig.one(sw=HIGH, err=ERR) == HOLD
    assert lib.read_state() == HOLD
    assert lib.read_tolerant() == tol_before + 1
    assert text(lib.read_tolerant_why()) == "LEGS", text(lib.read_tolerant_why())
    assert lib.read_hot() == 1 and lib.off_status() == 0
    assert lib.read_disabled_count() == disabled_before
    assert list(rig.out) == held, (list(rig.out), held)  # torque held
    assert abs(lib.read_target_speed() - speed_max) < 1e-6  # sticks still mapped
    assert lib.read_cmd_speed() == cmd_before  # no ramp on invalid geometry
    assert rig.one(sw=HIGH, err=ERR) == HOLD
    assert lib.read_tolerant() == tol_before + 2
    assert list(rig.out) == held
    rig.s[0] = HIP_DEFAULT
    assert rig.one(sw=HIGH, err=ERR) == HOLD
    assert lib.read_tolerant() == tol_before + 2
    assert all(abs(rig.out[i] - lib.read_torque(i)) <= 0.008 for i in range(6)), (
        [round(rig.out[i], 4) for i in range(6)], [round(lib.read_torque(i), 4) for i in range(6)])
    for _ in range(120):
        assert rig.one(sw=HIGH, err=ERR) == HOLD
    assert lib.read_tolerant() == tol_before + 2
    assert rig.one(sw=LOW, err=ERR) == TRIPPED
    assert rig.status() == "CH6"
    assert rig.wait_for(READY, 80, sw=LOW, err=ERR) <= 60
    assert lib.read_tolerant() == 0 and text(lib.read_tolerant_why()) == "-"
    rig.check_host()
    print(f"  HOLD hip 84.5 deg while moving: stays HOLD, torque held for 2 ticks (tol={tol_before + 2}), "
          "resumes after re-entering window")

def test_motion_mode_isolation(ctx):
    rig = arm(ctx.fresh_rig())
    lib = rig.lib
    assert rig.tick(1600,HIGH)==HOLD and not lib.read_motion_used()
    lib.rc_set(2, fwd_raw())
    lib.rc_set(4, turn_pos_raw())
    for k in range(1800):
        rig.s[8] = rig.s[11] = lib.read_cmd_speed()/.068
        rig.s[16] = lib.read_cmd_turn()
        assert rig.one(HIGH)==HOLD and lib.read_motion_used()
        assert lib.read_bal_trim()==0 and lib.read_bal_near_origin()==0
    assert lib.read_path()>1. and lib.read_bal_yaw()>1.
    # High pitch temporarily rejects further acceleration and steering.
    before = lib.read_cmd_speed()
    rig.s[12] = 10*DEG
    assert rig.tick(20,HIGH)==HOLD
    assert lib.read_cmd_speed()<before and lib.read_target_turn()==0
    rig.s[12] = 0.
    lib.rc_reset()
    for _ in range(2500):
        rig.s[8] = rig.s[11] = lib.read_cmd_speed()/.068
        rig.s[16] = .5
        assert rig.one(HIGH)==HOLD and lib.read_motion_used()
    assert lib.read_cmd_speed()==lib.read_cmd_turn()==0.
    # Rolling backwards slowly during yaw settling must not move the anchor.
    anchor = lib.read_bal_iref()
    rig.s[8] = rig.s[11] = -.030/.068
    for _ in range(150):
        rig.s[2] += (268/17)*.002*rig.s[8]
        rig.s[5] += (268/17)*.002*rig.s[11]
        assert rig.one(HIGH)==HOLD and lib.read_motion_used()
    assert lib.read_bal_iref()==anchor and lib.read_path()<anchor-.005
    rig.s[8] = rig.s[11] = 0.
    rig.s[16] = .18
    for k in range(1200):
        assert rig.one(HIGH)==HOLD
        if not lib.read_motion_used():
            break
    assert 124<=k<1199
    assert anchor==lib.read_bal_iref()
    assert lib.read_bal_yaw()==lib.read_bal_yawref()
    lib.rc_set(2,back_raw())
    assert rig.one(HIGH)==HOLD and lib.read_motion_used()
    rig.check_host()

    # 5) Direct production balance_step() probes.
    # ------------------------------------------------------------------
    plib = ctx.fresh_full()
    sample = stance()

    def iso(motion_used, path, iref, settle, trim=0.0, near_origin=0.0,
            load=0.0, drive=0.0, initialized=0, load_magnitude=0.0,
            crawl=0.0, speed_cmd=0.0):
        out = Vec()
        st = (F * 9)()
        ok = plib.probe_balance_iso(sample, out, st, int(motion_used),
                                    float(path), float(iref), float(settle),
                                    float(trim), float(near_origin),
                                    float(load), float(drive), int(initialized),
                                    float(load_magnitude), float(crawl),
                                    float(speed_cmd))
        assert ok == 1, f"probe_balance_iso failed (motion_used={motion_used})"
        return list(out), list(st)

    def maxdiff(a, b):
        return max(abs(x - y) for x, y in zip(a, b))

    # x[2] direct clip: motion mode still uses path-iref directly (no 2.3x).
    a_out, a_st = iso(0, 0.01, 0.0, 0.2)       # blend=0, x2=0.01
    b_out, b_st = iso(1, 0.01, 0.0, 1.0)       # motion, blend=1, x2=0.01
    c_out, c_st = iso(0, 0.01, 0.0, 1.0)       # standstill blend=1, x2=0.023
    assert abs(a_st[6]) < 1e-6 and abs(c_st[6] - 1.0) < 1e-6 and abs(b_st[6] - 1.0) < 1e-6
    assert maxdiff(a_out, b_out) < 1e-6, (a_out, b_out)
    assert abs(b_out[2]) > 1e-3, b_out
    assert abs(c_out[2] - 2.3 * b_out[2]) < 2e-6, (c_out[2], b_out[2])
    assert abs(c_out[5] - 2.3 * b_out[5]) < 2e-6, (c_out[5], b_out[5])

    # motion mode forces trim=0 (even when trim is preset); x2 is direct.
    d_out, d_st = iso(1, 0.01, 0.0, 1.0, trim=0.05)
    assert d_st[2] == 0.0, d_st
    assert maxdiff(d_out, b_out) < 1e-6, (d_out, b_out)
    # ... while never-moved standstill keeps trim and fixed_position:
    t_out, t_st = iso(0, 0.01, 0.0, 1.0, trim=0.05)
    assert abs(t_st[2] - 0.05) < 1e-6, t_st[2]
    assert abs(t_out[2] - 6.0 * c_out[2]) < 2e-5, (t_out[2], c_out[2])

    # clip(path-iref, 0.36): path=+/-0.5 -> x2=+/-0.36 -> 36x the 0.01 output.
    e_out, e_st = iso(1, 0.5, 0.0, 1.0)
    f_out, f_st = iso(1, -0.5, 0.0, 1.0)
    assert abs(e_out[2] - 36.0 * b_out[2]) < 2e-5, (e_out[2], b_out[2])
    assert abs(f_out[2] + 36.0 * b_out[2]) < 2e-5, (f_out[2], b_out[2])
    assert abs(e_out[2]) < 0.60 - 1e-3
    print(f"  x[2] probe: motion(blend=1) == standstill(blend=0) within {maxdiff(a_out, b_out):.2g} N*m; "
          f"standstill(blend=1) is 2.30x; motion trim=0.05 -> 0; path=+/-0.5 -> clip 0.36 (x36)")

    # No local wheel sync while waiting for the quiet window.
    _, waiting = iso(1, 0., 0., 1., load_magnitude=.06, crawl=.05)
    assert waiting[1] == 0.
    # driving: still=false -> near_origin=0, crawl state still updates but is
    # not added to x3.
    drv_out, drv_st = iso(1, 0.0, 0.0, 1.0, load_magnitude=0.06, crawl=0.05,
                          speed_cmd=1.0)
    drv0_out, drv0_st = iso(1, 0.0, 0.0, 1.0, load_magnitude=0.06, crawl=0.0,
                            speed_cmd=1.0)
    assert drv_st[1] == 0.0, drv_st[1]
    assert drv_st[8] > 0.04, drv_st[8]  # crawl observer keeps updating
    assert maxdiff(drv_out, drv0_out) < 1e-7, (drv_out, drv0_out)
    # pure never-moved standstill still uses R30 fixed_position + trim + near_origin.
    never_out, never_st = iso(0, 0.01, 0.0, 1.0, trim=0.05, load_magnitude=0.06)
    assert never_st[1] > 0.9 and abs(never_st[2] - 0.05) < 1e-6, never_st
    assert never_out[2] > 0.10, never_out[2]  # 0.154*0.6965 = 0.1073
    # fixed_load: R5 always adds the observer compensation, in motion and still.
    z_out, z_st = iso(1, 0.0, 0.0, 1.0, load=0.0, drive=0.0, initialized=1)
    l_out, l_st = iso(1, 0.0, 0.0, 1.0, load=0.05, drive=0.0, initialized=1)
    assert abs(z_st[3]) < 1e-9 and abs(z_st[4]) < 1e-9, z_st
    assert abs(l_st[3] - 0.04725) < 2e-5, l_st[3]     # 0.05*(1-0.055)
    assert abs(l_st[4] - 0.0448875) < 2e-5, l_st[4]   # 0.95*load
    assert abs((l_out[2] - z_out[2]) - l_st[4]) < 2e-4, (l_out[2], z_out[2], l_st[4])
    assert abs(l_out[2] - z_out[2]) > 0.03
    # same with speed_cmd active: observer still updates (out may saturate).
    ld_out, ld_st = iso(1, 0.0, 0.0, 1.0, load=0.05, drive=0.0,
                        initialized=1, speed_cmd=1.0)
    assert abs(ld_st[3] - 0.04725) < 2e-5 and abs(ld_st[4] - 0.0448875) < 2e-5, ld_st
    # standstill (never moved) also adds it.
    zs_out, zs_st = iso(0, 0.0, 0.0, 1.0, load=0.0, drive=0.0, initialized=1)
    ls_out, ls_st = iso(0, 0.0, 0.0, 1.0, load=0.05, drive=0.0, initialized=1)
    assert abs((ls_out[2] - zs_out[2]) - ls_st[4]) < 2e-4, (ls_out[2], zs_out[2], ls_st[4])
    print(f"  fixed_load R5: motion load={l_st[3]:.5f} comp={l_st[4]:.5f} -> wheel out +"
          f"{l_out[2] - z_out[2]:.5f} (== comp, applied); driving observer updates "
          f"({ld_st[4]:.5f}); never-moved also adds it")

    # fixed_assist: R5 always runs (no reset/skip in motion mode).
    def assist_probe(motion_used, speed_cmd):
        out = Vec()
        st = (F * 8)()
        plib.probe_fixed_assist(sample, out, st, int(motion_used), float(speed_cmd))
        return list(out), list(st)

    am_out, am_st = assist_probe(1, 0.0)
    aa_out, aa_st = assist_probe(0, 0.5)
    as_out, as_st = assist_probe(0, 0.0)
    for out, st in ((am_out, am_st), (aa_out, aa_st), (as_out, as_st)):
        assert abs(out[2] - 0.2) > 0.05 and abs(out[5] - 0.2) > 0.05, out
        assert st[0] > 0.15 and st[2] > 0.05 and st[4] > 0.02 and st[6] > 0.05, st
    assert maxdiff(am_out, aa_out) < 1e-7 and maxdiff(am_out, as_out) < 1e-7
    assert maxdiff(am_st, aa_st) < 1e-7 and maxdiff(am_st, as_st) < 1e-7
    print(f"  fixed_assist R5: motion/speed_cmd/standstill all identical -> out "
          f"{am_out[2]:.4f}/{am_out[5]:.4f} (was 0.2/0.2), request={am_st[0]:.3f}, "
          f"assist={am_st[2]:.3f}, slow={am_st[4]:.4f}, rolling={am_st[6]:.4f}")


# --------------------------------------------------------------------------
# Tests: R30 zero-stick baseline + replay format
# --------------------------------------------------------------------------
def _replay_lines_from_log(lib):
    return [l for l in log_lines(lib) if l.startswith(("R30,", "T30,"))]


def test_replay_baseline(ctx):
    # Zero sticks, err=15 (verify_fixed.py default): 5000 HOLD ticks, compare
    # every tick against R30, then compare the complete R30/T30 replay stream.
    # 2026-12-18: R30 is a 120 mm fixed-leg controller, so the R30 parity run
    # uses the legacy120 FULL build (-DMOTION_LEG_CENTER=0.120f) and 120 mm
    # stance.  The default 150 mm FULL is validated separately below.
    full = ctx.fresh_full(legacy=True)
    r30 = ctx.fresh_r30()
    sf, s30 = stance(120.0), stance(120.0)
    of, o30 = Vec(), Vec()
    worst = 0.0
    host_ok = True
    for k in range(150):
        assert full.run_tick(sf, of, 192, 0, ERR_MIXED) == r30.run_tick(s30, o30, 192, 0, ERR_MIXED)
    assert full.run_tick(sf, of, 1792, 0, ERR_MIXED) == r30.run_tick(s30, o30, 1792, 0, ERR_MIXED) == ENABLING
    for k in range(12):
        stf = full.run_tick(sf, of, 1792, 0, ERR_MIXED)
        st30 = r30.run_tick(s30, o30, 1792, 0, ERR_MIXED)
        assert stf == st30 == HOLD
        worst = max(worst, max(abs(of[i] - o30[i]) for i in range(6)))
    for k in range(5000):
        for s in (sf, s30):
            s[12] = 0.02 * math.sin(k / 37.0)
            s[13] = 0.01 * math.sin(k / 53.0)
            s[8] = s[11] = 1.5 * math.sin(k / 29.0)
            s[6] = s[7] = s[9] = s[10] = 0.2 * math.sin(k / 17.0)
        stf = full.run_tick(sf, of, 1792, 0, ERR_MIXED)
        st30 = r30.run_tick(s30, o30, 1792, 0, ERR_MIXED)
        assert stf == st30 == HOLD, (k, stf, st30, text(full.status_text()), text(r30.status_text()))
        worst = max(worst, max(abs(of[i] - o30[i]) for i in range(6)))
        assert full.host_error_count() == 0, text(full.host_error_text())
        if k % 500 == 0:
            assert abs(full.read_path() - r30.read_path()) < 1e-7
            for i in range(6):
                assert abs(full.read_torque(i) - r30.read_torque(i)) < 1e-7
                assert abs(full.read_speed(i) - r30.read_speed(i)) < 1e-7
    assert worst <= 1e-5, f"zero-stick torque deviates from R30 by {worst:g} N*m"
    # Stop: same state trajectory, then drain the replay
    for _ in range(1):
        assert full.run_tick(sf, of, 192, 0, ERR_MIXED) == r30.run_tick(s30, o30, 192, 0, ERR_MIXED) == TRIPPED
    for _ in range(4):
        assert full.run_tick(sf, of, 192, 0, ERR_MIXED) == r30.run_tick(s30, o30, 192, 0, ERR_MIXED)
    assert full.off_status() == 63 and not any(of)
    r30_lines = []
    while True:
        line = r30.next_motion()
        if not line:
            break
        r30_lines.append(text(line).strip())
    for _ in range(1700):
        full.run_tick(sf, of, 192, 0, ERR_MIXED)
    full_lines = _replay_lines_from_log(full)
    assert full.read_history_pending() == 0 and full.read_trend_pending() == 0
    assert len(r30_lines) == 300, len(r30_lines)  # 250 x R30 + 50 x T30
    assert len(full_lines) == len(r30_lines), (len(full_lines), len(r30_lines))
    for i, (a, b) in enumerate(zip(r30_lines, full_lines)):
        assert a == b, f"replay line {i} differs:\n  R30 : {a}\n  FULL: {b}"
    # and fixed_capture.py parses the FULL stream
    raw = ct.string_at(full.log_data(), full.log_len()).splitlines(keepends=True)
    dest = ctx.capture_path("baseline")
    with redirect_stdout(io.StringIO()):
        count = fixed_capture.capture(iter(raw), dest)
    assert count == 250, count
    with dest.with_suffix(".trend.csv").open(encoding="utf-8", newline="") as stream:
        trend = list(csv.DictReader(stream))
    assert len(trend) == 50 and int(trend[-1]["ms"]) == 9998
    print(f"  legacy120 FULL zero-stick 5000-tick R30 baseline: torque diff={worst:g} N*m, "
          "all 300 replay lines identical")

    # err=45 (both hubs stock 1920321, real rig configuration): 1500 ticks
    full = ctx.fresh_full(legacy=True)
    r30 = ctx.fresh_r30()
    sf, s30 = stance(120.0), stance(120.0)
    of, o30 = Vec(), Vec()
    for _ in range(150):
        assert full.run_tick(sf, of, 192, 0, ERR) == r30.run_tick(s30, o30, 192, 0, ERR)
    assert full.read_state() == READY and text(r30.status_text()) == "SWITCH_HIGH"
    assert full.run_tick(sf, of, 1792, 0, ERR) == r30.run_tick(s30, o30, 1792, 0, ERR) == ENABLING
    for k in range(12):
        assert full.run_tick(sf, of, 1792, 0, ERR) == r30.run_tick(s30, o30, 1792, 0, ERR) == HOLD
    worst45 = 0.0
    for k in range(1500):
        for s in (sf, s30):
            s[12] = 0.025 * math.sin(k / 31.0)
            s[8] = s[11] = 2.0 * math.sin(k / 23.0)
        assert full.run_tick(sf, of, 1792, 0, ERR) == r30.run_tick(s30, o30, 1792, 0, ERR) == HOLD
        worst45 = max(worst45, max(abs(of[i] - o30[i]) for i in range(6)))
    assert full.host_error_count() == 0, text(full.host_error_text())
    assert worst45 <= 1e-5, f"err=45 zero-stick torque deviates by {worst45:g}"
    assert full.run_tick(sf, of, 192, 0, ERR) == r30.run_tick(s30, o30, 192, 0, ERR) == TRIPPED
    print(f"  legacy120 FULL zero-stick 1500-tick R30 baseline with stock GR (err=45): "
          f"torque diff={worst45:g} N*m")

    # The default 150 mm baseline is intentionally NOT R30-comparable: R30 has
    # a fixed 120 mm leg target.  With both at the 150 mm stance, default FULL
    # commands 150 mm while R30 still regulates 120 mm, so the outputs differ.
    full150 = ctx.fresh_full()
    r30 = ctx.fresh_r30()
    sf, s30 = stance(), stance()  # both physical stances at 150 mm
    of, o30 = Vec(), Vec()
    for _ in range(150):
        assert full150.run_tick(sf, of, 192, 0, ERR_MIXED) == r30.run_tick(s30, o30, 192, 0, ERR_MIXED)
    assert full150.run_tick(sf, of, 1792, 0, ERR_MIXED) == ENABLING == r30.run_tick(s30, o30, 1792, 0, ERR_MIXED)
    for _ in range(12):
        stf = full150.run_tick(sf, of, 1792, 0, ERR_MIXED)
        st30 = r30.run_tick(s30, o30, 1792, 0, ERR_MIXED)
        assert stf == st30 == HOLD, (stf, st30)
    for _ in range(20):
        assert full150.run_tick(sf, of, 1792, 0, ERR_MIXED) == HOLD
        assert r30.run_tick(s30, o30, 1792, 0, ERR_MIXED) == HOLD
    diff150 = max(abs(of[i] - o30[i]) for i in range(6))
    assert diff150 > 0.05, diff150
    print(f"  default 150 mm FULL vs R30 at 150 mm stance: expected difference "
          f"{diff150:.3f} N*m (R30 fixed 120 mm target, not R30-comparable)")


# --------------------------------------------------------------------------
# Tests: FULL_HOLD_NO_AUTO_STOP tolerant HOLD (new after 2026-12-16 first test)
# --------------------------------------------------------------------------
def _enter_hold(ctx, strict=False, err=ERR, settle=10):
    rig = ctx.fresh_rig(strict=strict)
    arm(rig, err)
    for _ in range(settle):
        assert rig.one(sw=HIGH, err=err) == HOLD
    return rig, rig.lib


def _resume_after_clear(rig, lib, label, max_ticks=8):
    """The tick after the fault clears must again send the current torque."""
    for k in range(1, max_ticks + 1):
        assert rig.one(sw=HIGH, err=0) == HOLD, (
            f"{label}: left HOLD at clear tick {k}: {rig.status()}"
        )
        if all(abs(rig.out[i] - lib.read_torque(i)) <= 0.008 for i in range(6)):
            return k
    raise AssertionError(
        f"{label}: torque did not resume; out={[round(x, 4) for x in rig.out]} "
        f"torque={[round(lib.read_torque(i), 4) for i in range(6)]}"
    )


def _telemetry_has_tol(lib, tol, why):
    pattern = re.compile(r"FULL (?:HOLD|TRIPPED|STOPPING) .* tol=%d tolwhy=%s\b" % (tol, re.escape(why)))
    return any(pattern.search(line) for line in log_lines(lib))


def test_hold_tolerance_legs(ctx):
    """Widened hip window 27.5..83.5 deg, and HOLD tolerance on out-of-window."""
    rig, lib = _enter_hold(ctx)
    base_sample = list(rig.s)
    base_disabled = lib.read_disabled_count()
    assert lib.read_tolerant() == 0 and text(lib.read_tolerant_why()) == "-"

    # 83 deg is inside the widened window (old 82 deg limit would have tripped)
    rig.s[0] = 83 * DEG
    assert rig.one(sw=HIGH, err=ERR) == HOLD
    assert lib.read_tolerant() == 0, "83 deg must not be tolerated: it is now valid"
    assert lib.read_hot() == 1 and lib.off_status() == 0
    assert lib.read_disabled_count() == base_disabled
    assert all(abs(rig.out[i] - lib.read_torque(i)) <= 0.008 for i in range(6)), "83 deg should still command"
    rig.s[0] = base_sample[0]

    # Both window edges on both legs: LA/LE upper/lower and RA/RE upper/lower.
    tol = 0
    for idx, angle in ((0, 84.5), (0, 26.0), (3, 84.5), (4, -84.5), (1, -26.0), (4, -26.0)):
        assert rig.one(sw=HIGH, err=ERR) == HOLD
        held = list(rig.out)
        rig.s[idx] = angle * DEG
        for k in range(3):
            assert rig.one(sw=HIGH, err=ERR) == HOLD, (idx, angle, k, rig.status())
            tol += 1
            assert lib.read_state() == HOLD
            assert lib.read_tolerant() == tol, (idx, angle, k, lib.read_tolerant(), tol)
            assert text(lib.read_tolerant_why()) == "LEGS", text(lib.read_tolerant_why())
            assert lib.read_hot() == 1 and lib.off_status() == 0
            assert rig.color() == GREEN, hex(rig.color())
            assert lib.read_disabled_count() == base_disabled, "HOLD tolerance must not disable drives"
            assert list(rig.out) == held, (
                f"idx={idx} angle={angle}: torque changed while tolerated: "
                f"{list(rig.out)} vs {held}"
            )
        # Back inside the window: command resumes immediately; count stays.
        rig.s[idx] = base_sample[idx]
        assert rig.one(sw=HIGH, err=ERR) == HOLD
        assert lib.read_tolerant() == tol
        assert all(abs(rig.out[i] - lib.read_torque(i)) <= 0.008 for i in range(6)), (
            f"idx={idx} angle={angle}: command did not resume: "
            f"{[round(x, 4) for x in rig.out]} vs {[round(lib.read_torque(i), 4) for i in range(6)]}"
        )
        assert lib.read_hot() == 1 and lib.off_status() == 0
        assert lib.read_disabled_count() == base_disabled
        rig.check_host()

    # Telemetry shows the tolerant counter and why.
    rig.tick(60, HIGH, ERR)
    assert any(_telemetry_has_tol(lib, tol, "LEGS") for _ in [0]), [
        l[:160] for l in log_lines(lib)[-4:]
    ]
    rig.check_host()

    # CH6 low still stops and disables; reacquire / new_run clear the counter.
    assert rig.one(sw=LOW, err=ERR) == TRIPPED
    assert rig.status() == "CH6", rig.status()
    assert not any(rig.out)
    assert lib.read_tolerant() == tol  # retained while STOPPING
    assert rig.wait_for(READY, 80, sw=LOW, err=ERR) <= 60
    assert lib.off_status() == 63 and lib.read_hot() == 0
    assert lib.read_tolerant() == 0 and text(lib.read_tolerant_why()) == "-"
    # A fresh run starts clean: no stale tol count and normal command.
    assert rig.tick(1, HIGH, ERR) == ENABLING
    assert rig.tick(12, HIGH, ERR) == HOLD
    assert lib.read_tolerant() == 0 and text(lib.read_tolerant_why()) == "-"
    rig.tick(60, HIGH, ERR)
    assert any("tol=0 tolwhy=-" in l for l in log_lines(lib) if l.startswith("FULL HOLD")), [
        l[:160] for l in log_lines(lib)[-4:]
    ]
    rig.check_host()
    print(f"  hip window: 83 deg accepted; 84.5/26 deg tolerated {tol} ticks with torque held; "
          "resumes in-window; telemetry tol/tolwhy; CH6 low still stops")


def test_leg_length_window(ctx):
    """2026-12-18: default 150 mm, new max 200 mm, solve() window 98..210 mm."""
    leg_center = cfg("MOTION_LEG_CENTER", 0.150)
    leg_max = cfg("MOTION_LEG_MAX", 0.160)
    leg_min = cfg("MOTION_LEG_MIN", 0.105)
    stick_step = cfg("MOTION_LEG_STICK_RATE", 0.07) * 0.002
    leg_up_ticks = int(math.ceil((leg_max - leg_center) / stick_step - 1e-6))
    leg_down_ticks = int(math.ceil((leg_max - leg_min) / stick_step - 1e-6))

    # Tolerant (default) build: 160/209 mm and 105/99 mm are inside the widened
    # 98..210 mm solve() window and need NO tolerance; 211/97 mm are outside and
    # are tolerated in HOLD (not a trip).
    rig = ctx.fresh_rig()
    lib = rig.lib
    arm(rig)
    assert lib.read_state() == HOLD
    assert abs(lib.read_bal_length(0) - leg_center) < 5e-4, lib.read_bal_length(0)
    assert abs(lib.read_bal_length(1) - leg_center) < 5e-4, lib.read_bal_length(1)
    assert lib.read_tolerant() == 0
    base_disabled = lib.read_disabled_count()

    # 160 mm physical stance, leg command still 150 mm: accepted (was outside 155)
    rig.s = stance(160.0)
    assert rig.one(sw=HIGH, err=ERR) == HOLD
    assert lib.read_tolerant() == 0, f"160 mm stance must be accepted, tolwhy={text(lib.read_tolerant_why())}"
    assert abs(lib.read_bal_length(0) - 0.160) < 5e-4, lib.read_bal_length(0)
    assert_caps(lib, rig.out, "160 stance")
    assert all(abs(rig.out[i] - lib.read_torque(i)) <= 0.008 for i in range(6))

    # Extend the command to 200 mm with CH3 high.
    lib.rc_set(3, leg_ext_raw())
    for _ in range(leg_up_ticks + 2):
        assert rig.one(sw=HIGH, err=ERR) == HOLD
    assert abs(lib.read_cmd_leg() - leg_max) < 2e-6
    assert abs(lib.read_leg_setpoint() - leg_max) < 2e-6
    assert lib.read_tolerant() == 0
    assert_caps(lib, rig.out, "200 command")
    assert all(abs(rig.out[i] - lib.read_torque(i)) <= 0.008 for i in range(6))

    # 209 mm physical (< 210) is still accepted with no tolerance.
    rig.s = stance(209.0)
    assert rig.one(sw=HIGH, err=ERR) == HOLD
    assert lib.read_tolerant() == 0, f"209 mm must be accepted: tolwhy={text(lib.read_tolerant_why())}"
    assert abs(lib.read_bal_length(0) - 0.209) < 5e-4, lib.read_bal_length(0)
    assert all(abs(rig.out[i] - lib.read_torque(i)) <= 0.008 for i in range(6))

    # 211 mm physical (> 210): HOLD tolerates, last torque held, no disable.
    held = list(rig.out)
    rig.s = stance(211.0)
    assert rig.one(sw=HIGH, err=ERR) == HOLD
    assert lib.read_state() == HOLD and lib.read_hot() == 1 and lib.off_status() == 0
    assert lib.read_tolerant() == 1, lib.read_tolerant()
    assert text(lib.read_tolerant_why()) == "LEGS", text(lib.read_tolerant_why())
    assert list(rig.out) == held, "211 mm: torque must be held"
    assert lib.read_disabled_count() == base_disabled
    rig.s = stance(209.0)
    assert rig.one(sw=HIGH, err=ERR) == HOLD
    assert lib.read_tolerant() == 1
    assert all(abs(rig.out[i] - lib.read_torque(i)) <= 0.008 for i in range(6))

    # Retract the command from 200 to 105 mm while the physical stance is 160 mm.
    rig.s = stance(160.0)
    lib.rc_set(3, leg_ret_raw())
    for _ in range(leg_down_ticks + 2):
        assert rig.one(sw=HIGH, err=ERR) == HOLD
    assert abs(lib.read_cmd_leg() - leg_min) < 2e-6
    assert abs(lib.read_leg_setpoint() - leg_min) < 2e-6
    assert lib.read_tolerant() == 1

    # 105 mm and 99 mm (> 98) accepted without tolerance.
    for pose in (105.0, 99.0):
        rig.s = stance(pose)
        assert rig.one(sw=HIGH, err=ERR) == HOLD
        assert lib.read_tolerant() == 1, f"{pose} mm must be accepted: {text(lib.read_tolerant_why())}"
        assert abs(lib.read_bal_length(0) - pose / 1000.0) < 5e-4, lib.read_bal_length(0)
        assert_caps(lib, rig.out, f"{pose} stance")
        assert all(abs(rig.out[i] - lib.read_torque(i)) <= 0.008 for i in range(6))

    # 97 mm physical (< 98): tolerated in HOLD, torque held.
    held = list(rig.out)
    rig.s = stance(97.0)
    assert rig.one(sw=HIGH, err=ERR) == HOLD
    assert lib.read_state() == HOLD and lib.read_hot() == 1 and lib.off_status() == 0
    assert lib.read_tolerant() == 2, lib.read_tolerant()
    assert text(lib.read_tolerant_why()) == "LEGS"
    assert list(rig.out) == held, "97 mm: torque must be held"
    assert lib.read_disabled_count() == base_disabled
    rig.s = stance(105.0)
    assert rig.one(sw=HIGH, err=ERR) == HOLD
    assert lib.read_tolerant() == 2
    assert all(abs(rig.out[i] - lib.read_torque(i)) <= 0.008 for i in range(6))
    rig.check_host()
    assert rig.one(sw=LOW, err=ERR) == TRIPPED
    assert rig.status() == "CH6"
    assert rig.wait_for(READY, 80, sw=LOW, err=ERR) <= 60
    assert lib.read_tolerant() == 0
    rig.check_host()
    print("  tolerant: 160/209/105/99 mm accepted (no tol); 211/97 mm tolerated LEGS with torque held")

    # Strict build: same in-window poses accepted; 211/97 mm trip LIMIT_LEGS.
    rig = ctx.fresh_rig(strict=True)
    lib = rig.lib
    arm(rig)
    for pose in (209.0, 99.0):
        rig.s = stance(pose)
        assert rig.one(sw=HIGH, err=ERR) == HOLD, (pose, rig.status())
        assert lib.read_tolerant() == 0
        assert abs(lib.read_bal_length(0) - pose / 1000.0) < 5e-4
        assert_caps(lib, rig.out, f"strict {pose}")
        assert all(abs(rig.out[i] - lib.read_torque(i)) <= 0.008 for i in range(6))
    rig.s = stance(211.0)
    assert rig.one(sw=HIGH, err=ERR) == TRIPPED
    assert rig.status() == "LIMIT_LEGS", rig.status()
    assert not any(rig.out)
    rig.s = stance()
    assert rig.tick(120, HIGH, ERR) == TRIPPED
    assert lib.off_status() == 63
    assert rig.wait_for(READY, 80, sw=LOW, err=ERR) <= 60
    arm(rig)
    rig.s = stance(97.0)
    assert rig.one(sw=HIGH, err=ERR) == TRIPPED
    assert rig.status() == "LIMIT_LEGS", rig.status()
    assert not any(rig.out)
    rig.check_host()
    print("  strict: 209/99 mm accepted; 211/97 mm -> TRIPPED LIMIT_LEGS")

    # balance_step(NULL/..) uses MOTION_LEG_CENTER: during ENABLING the starting
    # check is called with cmd=NULL and must report the 150 mm default.
    rig = ctx.fresh_rig()
    lib = rig.lib
    assert rig.tick(150, LOW, ERR) == READY
    assert rig.one(sw=HIGH, err=ERR) == ENABLING
    assert abs(lib.read_bal_leg_cmd() - leg_center) < 1e-6, lib.read_bal_leg_cmd()
    assert abs(lib.read_bal_leg_rate()) < 1e-9
    rig.check_host()
    print(f"  ENABLING starting check with cmd=NULL: bal.leg_cmd={leg_center * 1000:.0f} mm")

    # Out-of-range / NaN leg commands fall back to 150 mm (not the old 120 mm).
    probe = ctx.fresh_rig()
    plib = probe.lib
    sample = stance(150.0)
    good = Vec()
    assert plib.probe_balance_leg(sample, good, 0, ct.c_float(leg_center)) == 1
    assert any(good)
    for starting in (0, 1):
        for bad in (0.0, -0.1, 0.201, float("nan")):
            out = Vec()
            assert plib.probe_balance_leg(sample, out, starting, ct.c_float(bad)) == 1
            diff = max(abs(out[i] - good[i]) for i in range(6))
            assert diff <= 1e-7, f"leg={bad} starting={starting}: fallback differs from 150 mm by {diff:g}"
    old120 = Vec()
    assert plib.probe_balance_leg(sample, old120, 0, ct.c_float(0.120)) == 1
    diff120 = max(abs(old120[i] - good[i]) for i in range(6))
    assert diff120 > 0.05, f"120 mm command at 150 mm stance should differ from 150 mm fallback ({diff120:g})"
    print(f"  balance_step fallback: 0/-0.1/0.201/NaN -> 150 mm (identical output); explicit 120 differs by {diff120:.3f} N*m")


def test_hold_tolerance_faults(ctx):
    def run_skip(label, err, why, stale=False):
        rig, lib = _enter_hold(ctx)
        base_disabled = lib.read_disabled_count()
        assert lib.read_tolerant() == 0
        start = 1 if stale else 0
        if stale:
            for _ in range(15):
                assert rig.one(sw=HIGH, err=err) == HOLD
                if lib.read_tolerant() > 0:
                    break
            assert lib.read_tolerant() == 1, (label, lib.read_tolerant())
        held = list(rig.out)
        for k in range(20):
            assert rig.one(sw=HIGH, err=err) == HOLD, (label, k, rig.status())
            assert lib.read_state() == HOLD
            assert lib.read_tolerant() == start + k + 1, (label, k, lib.read_tolerant())
            assert text(lib.read_tolerant_why()) == why, (label, text(lib.read_tolerant_why()))
            assert lib.read_hot() == 1 and lib.off_status() == 0
            assert lib.read_disabled_count() == base_disabled, f"{label}: disable requested"
            assert list(rig.out) == held, (
                f"{label} k={k}: torque changed while tolerated: {list(rig.out)} vs {held}"
            )
        tol = lib.read_tolerant()
        n = _resume_after_clear(rig, lib, label)
        assert lib.read_tolerant() == tol
        assert all(abs(rig.out[i] - lib.read_torque(i)) <= 0.008 for i in range(6))
        assert lib.read_disabled_count() == base_disabled
        rig.tick(60, HIGH, 0)
        assert _telemetry_has_tol(lib, tol, why), [
            l[:180] for l in log_lines(lib) if l.startswith("FULL HOLD")
        ][-3:]
        rig.check_host()
        print(f"  {label}: HOLD held 20 ticks, tol={tol} tolwhy={why}, resume in {n} tick(s), telemetry OK")

    # Faults that skip the command tick immediately: last torque is held.
    run_skip("IMU", 5, "IMU")
    for err in (4, 33, 35, 36, 38):
        run_skip(f"CAN-{err}", err, "CAN")
    run_skip("TX", 55, "TX")

    # Feedback goes stale after 6 ms: first 3 ticks still command, then hold.
    run_skip("DRIVE-LA", 1, "DRIVE", stale=True)
    run_skip("DRIVE-RW", 8, "DRIVE", stale=True)
    run_skip("DRIVE-RW-silent", 22, "DRIVE", stale=True)

    # TICK: three frozen timestamps increment tol, then continue with command.
    rig, lib = _enter_hold(ctx)
    base_disabled = lib.read_disabled_count()
    for rnd in range(1, 4):
        for _ in range(2):
            assert rig.one(sw=HIGH, err=50) == HOLD
        assert rig.one(sw=HIGH, err=50) == HOLD
        assert lib.read_tolerant() == rnd, (rnd, lib.read_tolerant())
        assert text(lib.read_tolerant_why()) == "TICK"
        assert lib.read_hot() == 1 and lib.off_status() == 0
        assert lib.read_disabled_count() == base_disabled
        assert all(abs(rig.out[i] - lib.read_torque(i)) <= 0.008 for i in range(6))
    tol = lib.read_tolerant()
    n = _resume_after_clear(rig, lib, "TICK")
    rig.tick(60, HIGH, 0)
    assert _telemetry_has_tol(lib, tol, "TICK"), [l[:180] for l in log_lines(lib)[-3:]]
    assert rig.one(sw=LOW, err=0) == TRIPPED and rig.status() == "CH6"
    assert rig.wait_for(READY, 80, sw=LOW, err=0) <= 60
    assert lib.read_tolerant() == 0
    rig.check_host()
    print(f"  TICK: HOLD kept, tol={tol} tolwhy=TICK, resume in {n} tick(s); CH6 low stops")

    # LATE (stand_task DWT guard) and in-step LATE: each tolerated, command continues.
    for err, label in ((51, "LATE-cycle"), (52, "LATE-step")):
        rig, lib = _enter_hold(ctx)
        base_disabled = lib.read_disabled_count()
        for k in range(1, 6):
            assert rig.one(sw=HIGH, err=err) == HOLD, (label, k, rig.status())
            assert lib.read_tolerant() == k, (label, k, lib.read_tolerant())
            assert text(lib.read_tolerant_why()) == "LATE"
            assert lib.read_hot() == 1 and lib.off_status() == 0
            assert lib.read_disabled_count() == base_disabled
            assert all(abs(rig.out[i] - lib.read_torque(i)) <= 0.008 for i in range(6))
        tol = lib.read_tolerant()
        n = _resume_after_clear(rig, lib, label)
        rig.tick(60, HIGH, 0)
        assert _telemetry_has_tol(lib, tol, "LATE"), [l[:180] for l in log_lines(lib)[-3:]]
        assert rig.one(sw=LOW, err=0) == TRIPPED and rig.status() == "CH6"
        assert rig.wait_for(READY, 80, sw=LOW, err=0) <= 60
        assert lib.read_tolerant() == 0
        rig.check_host()
        print(f"  {label}: HOLD kept for 5 fault ticks, tol={tol} tolwhy=LATE, resume in {n} tick(s)")

    # One-sided wheel stall guard: no longer trips; the command continues.
    for moving, why in ((11, "LW_STILL"), (8, "RW_STILL")):
        rig = ctx.fresh_rig()
        lib = rig.lib
        assert rig.tick(120, LOW, ERR_MIXED) == READY
        assert rig.tick(1, HIGH, ERR_MIXED) == ENABLING
        assert rig.tick(12, HIGH, ERR_MIXED) == HOLD
        for _ in range(10):
            assert rig.one(sw=HIGH, err=ERR_MIXED) == HOLD
        base_disabled = lib.read_disabled_count()
        rig.s[12] = 0.12
        rig.s[moving] = 4.0
        for _ in range(50):
            assert rig.one(sw=HIGH, err=ERR_MIXED) == HOLD
            assert lib.read_tolerant() == 0
        rig.s[8] = rig.s[11] = 4.0
        for _ in range(5):
            assert rig.one(sw=HIGH, err=ERR_MIXED) == HOLD
            assert lib.read_tolerant() == 0
        rig.s[19 - moving] = 0.0
        for _ in range(59):
            assert rig.one(sw=HIGH, err=ERR_MIXED) == HOLD
            assert lib.read_tolerant() == 0, (why, lib.read_tolerant())
        assert rig.one(sw=HIGH, err=ERR_MIXED) == HOLD
        assert lib.read_tolerant() == 1, (why, lib.read_tolerant())
        assert text(lib.read_tolerant_why()) == why
        assert lib.read_hot() == 1 and lib.off_status() == 0
        assert lib.read_disabled_count() == base_disabled
        for _ in range(40):
            assert rig.one(sw=HIGH, err=ERR_MIXED) == HOLD
            assert text(lib.read_tolerant_why()) == why
            assert all(abs(rig.out[i] - lib.read_torque(i)) <= 0.008 for i in range(6)), (
                why, "torque command should continue after wheel-stall tolerance"
            )
        tol = lib.read_tolerant()
        assert tol >= 41, tol
        # Clear the stall condition (both wheels moving); tolerance count stays.
        rig.s[19 - moving] = 4.0
        for _ in range(10):
            assert rig.one(sw=HIGH, err=ERR_MIXED) == HOLD
        assert lib.read_tolerant() == tol
        rig.tick(60, HIGH, ERR_MIXED)
        assert _telemetry_has_tol(lib, tol, why), [l[:180] for l in log_lines(lib)[-3:]]
        assert rig.one(sw=LOW, err=ERR_MIXED) == TRIPPED
        assert rig.wait_for(READY, 80, sw=LOW, err=0) <= 60
        assert lib.read_tolerant() == 0
        rig.check_host()
        print(f"  {why}: no trip; tol={tol} tolwhy={why}; commands continued; CH6 low stops")


def test_tolerant_stop_paths(ctx):
    """HOLD tolerance must not weaken CH6/SBUS/'!' stops or startup strictness."""
    def tolerated_hold():
        rig, lib = _enter_hold(ctx)
        for _ in range(5):
            assert rig.one(sw=HIGH, err=5) == HOLD
        assert lib.read_tolerant() == 5
        return rig, lib

    # CH6 low after tolerated faults still stops + disables.
    rig, lib = tolerated_hold()
    assert rig.one(sw=LOW, err=5) == TRIPPED
    assert rig.status() == "CH6", rig.status()
    assert not any(rig.out)
    assert lib.read_tolerant() == 5
    assert rig.wait_for(READY, 80, sw=LOW, err=0) <= 60
    assert lib.off_status() == 63 and lib.read_tolerant() == 0
    rig.check_host()
    print("  CH6 low after 5 tolerated IMU ticks: STILL TRIPPED CH6 + off 63")

    # OFF_MISSING confirmation logic unchanged: CH6 low with RW off ACK missing
    # after a tolerated fault still latches, and TRIPPED telemetry keeps tol.
    rig, lib = tolerated_hold()
    assert rig.one(sw=LOW, err=29) == TRIPPED
    assert rig.status() == "CH6", rig.status()
    assert rig.tick(150, HIGH, 29) == TRIPPED
    assert rig.status() == "OFF_MISSING", rig.status()
    assert lib.off_status() == 31 and lib.stop_attempts() == 10
    assert lib.read_latched() == 1 and lib.read_hot() == 0
    assert lib.read_tolerant() == 5 and text(lib.read_tolerant_why()) == "IMU"
    assert rig.tick(60, HIGH, 29) == TRIPPED
    assert _telemetry_has_tol(lib, 5, "IMU"), [
        l[:200] for l in log_lines(lib) if l.startswith("FULL ")
    ][-3:]
    assert rig.tick(100, LOW, 29) == TRIPPED
    rig.check_host()
    print("  CH6 low + missing RW off ACK after tolerated fault: STILL OFF_MISSING latch, TRIPPED tol telemetry")

    # SBUS loss after tolerated faults still stops.
    rig, lib = tolerated_hold()
    assert rig.one(sw=HIGH, err=2) == TRIPPED
    assert rig.status() == "SBUS", rig.status()
    assert not any(rig.out)
    assert lib.read_tolerant() == 5
    assert rig.tick(100, HIGH, 0) == TRIPPED
    assert lib.off_status() == 63
    assert rig.wait_for(READY, 80, sw=LOW, err=0) <= 60
    rig.check_host()
    print("  SBUS stale after tolerated IMU ticks: STILL TRIPPED SBUS")

    # '!' latch after tolerated faults still stops and stays latched.
    rig, lib = tolerated_hold()
    assert rig.one(sw=HIGH, err=0, cmd=1) == TRIPPED
    assert rig.status() == "STOP", rig.status()
    assert lib.read_kill() == 1 and not any(rig.out)
    assert rig.tick(100, HIGH, 0) == TRIPPED
    assert rig.tick(100, LOW, 0) == TRIPPED
    assert rig.tick(100, HIGH, 0) == TRIPPED
    rig.check_host()
    print("  '!' after tolerated IMU ticks: STILL STOP + latched")

    # Outside HOLD the strict auto-stop behaviour is unchanged.
    # TICK in READY
    rig = ctx.fresh_rig()
    lib = rig.lib
    assert rig.tick(150, LOW, 0) == READY
    for _ in range(3):
        st = rig.one(sw=LOW, err=50)
    assert st == TRIPPED, (st, rig.status())
    assert rig.status() == "TICK", rig.status()
    assert lib.enabled_hubs() == lib.enabled_hips() == 0
    assert not any(rig.out)
    rig.check_host()
    print("  READY + TICK: still TRIPPED TICK")

    # IMU failure during ENABLING: immediate TRIPPED.  With the fault gone and
    # CH6 still high, the existing ENABLING soft-retry re-arms (R30 semantics).
    rig = ctx.fresh_rig()
    lib = rig.lib
    assert rig.tick(150, LOW, 0) == READY
    assert rig.tick(1, HIGH, 0) == ENABLING
    assert rig.one(sw=HIGH, err=5) == TRIPPED
    assert rig.status() == "IMU", rig.status()
    assert lib.enabled_hubs() == 2 and lib.enabled_hips() == 4
    assert not any(rig.out)
    assert rig.wait_for(HOLD, 140, sw=HIGH, err=0) <= 120, f"soft retry: {rig.status()}"
    assert lib.enabled_hubs() == 4 and lib.enabled_hips() == 8
    assert rig.one(sw=LOW, err=0) == TRIPPED
    assert rig.wait_for(READY, 80, sw=LOW, err=0) <= 60
    rig.check_host()
    print("  ENABLING + IMU: immediate TRIPPED IMU; fault cleared + CH6 high soft-retries to HOLD")

    # CAN failure during ENABLING (bus-off): strict, then OFF_MISSING latch
    rig = ctx.fresh_rig()
    lib = rig.lib
    assert rig.tick(150, LOW, 0) == READY
    assert rig.tick(1, HIGH, 0) == ENABLING
    assert rig.one(sw=HIGH, err=4) == TRIPPED
    assert rig.status() == "CAN", rig.status()
    assert rig.tick(150, HIGH, 4) == TRIPPED
    assert rig.status() == "OFF_MISSING", rig.status()
    assert lib.read_latched() == 1 and lib.off_status() == 0
    rig.check_host()
    print("  ENABLING + CAN bus-off: still TRIPPED CAN -> OFF_MISSING latch")

    # START_* re-check inside ENABLING still stops even in the tolerant build
    # (hold_relaxed() is HOLD-only).  After the fault clears, CH6 high retries.
    rig = ctx.fresh_rig()
    lib = rig.lib
    assert rig.tick(150, LOW, 0) == READY
    assert rig.tick(1, HIGH, 0) == ENABLING
    rig.s[8] = 13.0  # wheel speed arrives above the 12 rad/s starting envelope
    assert rig.one(sw=HIGH, err=0) == TRIPPED
    assert rig.status() == "START_WHEEL_V", rig.status()
    assert lib.enabled_hubs() == 2 and lib.enabled_hips() == 4
    assert not any(rig.out)
    rig.s[8] = 0.0
    assert rig.wait_for(HOLD, 160, sw=HIGH, err=0) <= 140, f"START_* retry: {rig.status()}"
    assert lib.enabled_hubs() == 4 and lib.enabled_hips() == 8
    assert rig.one(sw=LOW, err=0) == TRIPPED
    assert rig.wait_for(READY, 80, sw=LOW, err=0) <= 60
    rig.check_host()
    print("  ENABLING + START_WHEEL_V: still TRIPPED; cleared + CH6 high retries to HOLD")

    # LATE in READY / ENABLING still stops (tolerance is HOLD-only).
    rig = ctx.fresh_rig()
    lib = rig.lib
    assert rig.tick(150, LOW, 0) == READY
    assert rig.one(sw=HIGH, err=51) == TRIPPED
    assert rig.status() == "LATE", rig.status()
    assert lib.enabled_hubs() == lib.enabled_hips() == 0
    rig.check_host()
    rig = ctx.fresh_rig()
    lib = rig.lib
    assert rig.tick(150, LOW, 0) == READY
    assert rig.tick(1, HIGH, 0) == ENABLING
    assert rig.one(sw=HIGH, err=51) == TRIPPED
    assert rig.status() == "LATE", rig.status()
    assert lib.enabled_hubs() == 2 and lib.enabled_hips() == 4
    rig.check_host()
    print("  LATE in READY / ENABLING: still TRIPPED LATE")


# --------------------------------------------------------------------------
# Scenario table shared by the strict and tolerant R30 comparisons
# --------------------------------------------------------------------------
def _copy_stance(s):
    base = stance(120.0)
    for i in range(17):
        s[i] = base[i]


def build_state_scenarios():
    """(name, err, segments, hook, cmd_ticks, kind) schedule table.

    kind == "hold_fault" means FULL_HOLD_NO_AUTO_STOP deliberately diverges
    from R30 in HOLD; everything else must remain bit-identical to R30.
    """
    scenarios = []

    def add(name, err, segments, hook=None, cmd_ticks=(), kind="normal"):
        scenarios.append((name, err, segments, hook, cmd_ticks, kind))

    for err in (ERR_MIXED, ERR):
        add(f"cycle-err{err}", err,
            [(150, LOW, err), (1, HIGH, err), (12, HIGH, err), (80, HIGH, err),
             (1, LOW, err), (8, LOW, err), (1, HIGH, err), (12, HIGH, err),
             (20, HIGH, err), (1, LOW, err), (4, LOW, err)])
    add("boothigh", 0,
        [(200, HIGH, 0), (200, HIGH, 0), (150, LOW, 0), (1, HIGH, 0),
         (12, HIGH, 0), (30, HIGH, 0), (100, LOW, 0)])
    for err in (2, 3):
        add(f"sbloss-{err}", err,
            [(150, LOW, 0), (1, HIGH, 0), (5, HIGH, err), (60, HIGH, err),
             (100, HIGH, 0), (180, LOW, 0), (1, HIGH, 0), (12, HIGH, 0),
             (1, LOW, 0), (4, LOW, 0)])
    add("ack34", 34,
        [(150, LOW, 0), (1, HIGH, 34), (4, HIGH, 34), (12, HIGH, 34),
         (140, HIGH, 34), (1, LOW, 0), (8, LOW, 0)])
    add("ack40", 40,
        [(150, LOW, 0), (1, HIGH, 40), (4, HIGH, 40), (1, HIGH, 40),
         (1, LOW, 0), (8, LOW, 0)])
    add("stopcmd", 12,
        [(150, LOW, 0), (1, HIGH, 0), (12, HIGH, 0), (1, HIGH, 0), (150, HIGH, 0),
         (150, LOW, 0), (1, HIGH, 0), (20, HIGH, 0)], cmd_ticks=(163,))
    add("offmiss22", 22,
        [(100, LOW, 0), (1, HIGH, 22), (20, HIGH, 22), (80, HIGH, 22),
         (200, HIGH, 22), (200, LOW, 22)])

    def tilt_hook(idx):
        if idx == 150:
            return lambda s: s.__setitem__(12, 38.3 * DEG)
        if idx == 181:
            return lambda s: s.__setitem__(12, 0.0)
        return None

    add("retry_tilt", 0,
        [(150, LOW, 0), (1, HIGH, 0), (30, HIGH, 0), (70, HIGH, 0),
         (1, LOW, 0), (8, LOW, 0)], hook=tilt_hook)

    def roll_hook(idx):
        if idx == 150:
            return lambda s: s.__setitem__(8, 13.0)
        if idx == 165:
            return lambda s: s.__setitem__(8, 0.0)
        return None

    add("roll", 0,
        [(150, LOW, 0), (12, LOW, 0), (3, HIGH, 0), (70, HIGH, 0),
         (1, LOW, 0), (8, LOW, 0)], hook=roll_hook)

    def folded_hook(idx):
        if idx == 0:
            return lambda s: set_hips(s, 81.8, -84.8, 84.5, -81.9)
        if idx == 181:
            return _copy_stance
        return None

    add("folded", 0,
        [(150, LOW, 0), (1, HIGH, 0), (30, HIGH, 0), (70, HIGH, 0),
         (1, LOW, 0), (8, LOW, 0)], hook=folded_hook)

    def hang_hook(idx):
        if idx == 0:
            return lambda s: set_hips(s, 21.19, -24.51, 24.21, -21.37)
        return None

    add("hanging", 0,
        [(150, LOW, 0), (1, HIGH, 0), (120, HIGH, 0), (1, LOW, 0), (8, LOW, 0)],
        hook=hang_hook)

    for moving in (11, 8):
        def still_hook(idx, moving=moving):
            if idx == 133:
                return lambda s: (s.__setitem__(12, 0.12), s.__setitem__(moving, 4.0))
            if idx == 183:
                return lambda s: (s.__setitem__(8, 4.0), s.__setitem__(11, 4.0))
            if idx == 188:
                return lambda s: s.__setitem__(19 - moving, 0.0)
            return None

        add(f"still-{moving}", ERR_MIXED,
            [(120, LOW, 0), (1, HIGH, 0), (12, HIGH, 0), (50, HIGH, 0),
             (5, HIGH, 0), (59, HIGH, 0), (1, HIGH, 0), (15, HIGH, 0)],
            hook=still_hook, kind="hold_fault")

    def path_hook(idx):
        if idx == 163:
            return lambda s: (s.__setitem__(8, 5.0), s.__setitem__(11, 5.0))
        return None

    add("runpath", 0,
        [(150, LOW, 0), (1, HIGH, 0), (12, HIGH, 0), (600, HIGH, 0),
         (1, LOW, 0), (8, LOW, 0)], hook=path_hook)

    def runtilt_hook(idx):
        if idx == 163:
            return lambda s: s.__setitem__(12, 18 * DEG)
        return None

    add("runtilt", 0,
        [(150, LOW, 0), (1, HIGH, 0), (12, HIGH, 0), (60, HIGH, 0),
         (1, LOW, 0), (8, LOW, 0)], hook=runtilt_hook)

    for err in (41, 42, 43, 44, 45):
        add(f"gr-{err}", err,
            [(150, LOW, err), (1, HIGH, err), (12, HIGH, err), (30, HIGH, err),
             (1, LOW, err), (8, LOW, err)])
    for err in (6, 7, 16, 17, 18, 19, 20, 26, 27, 28, 31, 32):
        add(f"ready-{err}", err,
            [(150, LOW, err), (1, HIGH, err), (20, HIGH, err),
             (1, LOW, err), (8, LOW, err)])

    def rev_hook(idx):
        if idx == 0:
            return lambda s: s.__setitem__(0, -s[0])
        return None

    add("ready-25-rev", 25,
        [(150, LOW, 25), (1, HIGH, 25), (20, HIGH, 25), (1, LOW, 25), (8, LOW, 25)],
        hook=rev_hook)

    # HOLD fault codes that the tolerant build deliberately does not stop on.
    hold_fault_errs = {1, 4, 5, 8, 10, 22, 33, 35, 36, 37, 38}
    for err in (1, 4, 5, 8, 10, 13, 14, 15, 16, 17, 18, 19, 20, 21, 22, 29, 30,
                33, 35, 36, 37, 38, 39, 44, 45):
        def hold_hook(idx, err=err):
            if err == 10 and idx == 163:
                return lambda s: s.__setitem__(0, 84.5 * DEG)
            return None

        add(f"hold-{err}", err,
            [(150, LOW, 0), (1, HIGH, 0), (12, HIGH, 0), (60, HIGH, err),
             (150, HIGH, err), (120, LOW, err), (1, HIGH, 0), (12, HIGH, 0),
             (20, HIGH, 0), (100, LOW, 0)], hook=hold_hook,
            kind="hold_fault" if err in hold_fault_errs else "normal")

    # Lower hip-window edge: 26 deg < 27.5 deg (old lower limit was 29 deg).
    def low_hook(idx):
        if idx == 163:
            return lambda s: s.__setitem__(0, 26 * DEG)
        return None

    add("hold-10low", 10,
        [(150, LOW, 0), (1, HIGH, 0), (12, HIGH, 0), (60, HIGH, 10),
         (150, HIGH, 10), (120, LOW, 10), (1, HIGH, 0), (12, HIGH, 0),
         (20, HIGH, 0), (100, LOW, 0)], hook=low_hook, kind="hold_fault")

    # TICK: strict FULL trips after 3 frozen ticks; tolerant build keeps HOLD.
    # The R30 replay harness cannot freeze HAL_GetTick() (it always advances
    # 2 ms per tick), so this scenario is FULL-only and excluded from R30 diffs.
    add("tick", 0,
        [(150, LOW, 0), (1, HIGH, 0), (12, HIGH, 0), (10, HIGH, 0),
         (3, HIGH, 50), (100, HIGH, 0), (60, LOW, 0)], kind="full_only")
    return scenarios


def test_tolerant_divergence(ctx):
    """Show the deliberate HOLD-fault divergence: R30/strict trip, tolerant holds."""
    def r30_window(err, hip=None, ticks=20):
        lib = ctx.fresh_r30()
        s, out = stance(120.0), Vec()
        for _ in range(150):
            lib.run_tick(s, out, LOW, 0, ERR)
        assert lib.run_tick(s, out, HIGH, 0, ERR) == ENABLING
        for _ in range(12):
            lib.run_tick(s, out, HIGH, 0, ERR)
        for _ in range(10):
            lib.run_tick(s, out, HIGH, 0, ERR)
        if hip is not None:
            s[0] = hip * DEG
        st = None
        for _ in range(ticks):
            st = lib.run_tick(s, out, HIGH, 0, err)
        return st, text(lib.status_text()), lib.off_status(), out

    def full_window(strict, err, hip=None, ticks=20):
        rig = ctx.fresh_rig(strict=strict, legacy=True)
        arm(rig, ERR)
        for _ in range(10):
            assert rig.one(sw=HIGH, err=ERR) == HOLD
        held = list(rig.out)
        if hip is not None:
            rig.s[0] = hip * DEG
        st = None
        for _ in range(ticks):
            st = rig.one(sw=HIGH, err=err)
        return rig, rig.lib, held, st

    r30_cases = [
        ("IMU", 5, None, "IMU", "skip"),
        ("DRIVE-LA", 1, None, "DRIVE", "stale"),
        ("DRIVE-RW", 8, None, "DRIVE", "stale"),
        ("CAN-busoff", 4, None, "CAN", "skip"),
        ("CAN-RF0L", 38, None, "CAN", "skip"),
        ("LEGS-84.5", ERR, 84.5, "LEGS", "skip"),
        ("LEGS-26", ERR, 26.0, "LEGS", "skip"),
    ]
    print("  case        R30                strict FULL        tolerant FULL")
    for label, err, hip, why, mode in r30_cases:
        st30, why30, off30, _ = r30_window(err, hip)
        assert st30 == TRIPPED, (label, STATE_NAMES[st30], why30)
        rigs, libs, held_s, st_s = full_window(True, err, hip)
        assert st_s == TRIPPED, (label, STATE_NAMES[st_s], rigs.status())
        assert text(rigs.status()) == why30, (label, text(rigs.status()), why30)
        assert libs.off_status() == off30, (label, libs.off_status(), off30)
        assert libs.read_tolerant() == 0
        rigt, libt, held_t, st_t = full_window(False, err, hip)
        assert st_t == HOLD, (label, STATE_NAMES[st_t], rigt.status(), libt.read_tolerant())
        assert libt.read_state() == HOLD
        assert libt.read_hot() == 1 and libt.off_status() == 0
        assert libt.read_disabled_count() == 0, f"{label}: tolerant build disabled drives"
        assert libt.read_tolerant() > 0, label
        assert text(libt.read_tolerant_why()) == why, (label, text(libt.read_tolerant_why()), why)
        if mode == "skip":
            assert list(rigt.out) == held_t, f"{label}: torque not held"
        elif mode == "continue":
            assert all(abs(rigt.out[i] - libt.read_torque(i)) <= 0.008 for i in range(6)), label
        rigt.check_host()
        print(f"  {label:11s} TRIPPED {why30:10s}  TRIPPED {text(rigs.status()):10s}  "
              f"HOLD tol={libt.read_tolerant()} tolwhy={text(libt.read_tolerant_why())}")

    # FULL-only faults (no R30 equivalent in the host harness): TX, TICK and LATE.
    for label, err, why, mode, ticks in (
        ("TX", 55, "TX", "skip", 6),
        ("TICK", 50, "TICK", "continue", 20),
        ("LATE-cycle", 51, "LATE", "continue", 6),
        ("LATE-step", 52, "LATE", "continue", 6),
    ):
        rigs, libs, held_s, st_s = full_window(True, err, ticks=ticks)
        assert st_s == TRIPPED, (label, STATE_NAMES[st_s], rigs.status())
        assert text(rigs.status()) == why, (label, text(rigs.status()), why)
        rigt, libt, held_t, st_t = full_window(False, err, ticks=ticks)
        assert st_t == HOLD, (label, STATE_NAMES[st_t], rigt.status())
        assert libt.read_hot() == 1 and libt.off_status() == 0
        assert libt.read_disabled_count() == 0
        assert libt.read_tolerant() > 0
        assert text(libt.read_tolerant_why()) == why
        if mode == "skip":
            assert list(rigt.out) == held_t, f"{label}: torque not held"
        else:
            assert all(abs(rigt.out[i] - libt.read_torque(i)) <= 0.008 for i in range(6)), label
        rigt.check_host()
        print(f"  {label:11s} (FULL only)       TRIPPED {why:10s}  "
              f"HOLD tol={libt.read_tolerant()} tolwhy={text(libt.read_tolerant_why())}")


# --------------------------------------------------------------------------
# Tests: R30 state-machine differential matrix (strict A/B + normal tolerant)
# --------------------------------------------------------------------------
def test_r30_state_matrix(ctx):
    """Strict FULL (-DFULL_HOLD_NO_AUTO_STOP=0) vs R30: all scenarios match."""
    scenarios = build_state_scenarios()
    r30_scenarios = [s for s in scenarios if s[5] != "full_only"]
    total_ticks = 0
    worst = 0.0
    for name, err, segments, hook, cmd_ticks, kind in r30_scenarios:
        pair = Pair(ctx, strict=True)
        try:
            run_segments(pair, segments, hook=hook, cmd_ticks=cmd_ticks)
            assert pair.full.host_error_count() == 0, text(pair.full.host_error_text())
        except Exception as exc:
            raise AssertionError(f"strict scenario {name} (err={err}): {exc}") from exc
        total_ticks += pair.ticks
        worst = max(worst, pair.worst_out)
    print(f"  {len(r30_scenarios)} R30-comparable scenarios "
          f"({len(scenarios) - len(r30_scenarios)} FULL-only excluded), "
          f"strict FULL vs R30, {total_ticks} ticks, worst torque diff {worst:g} N*m")


def test_tolerant_normal_vs_r30(ctx):
    """Default tolerant FULL vs R30 on every non-HOLD-fault scenario: exact."""
    scenarios = [s for s in build_state_scenarios() if s[5] == "normal"]
    total_ticks = 0
    worst = 0.0
    for name, err, segments, hook, cmd_ticks, kind in scenarios:
        pair = Pair(ctx, strict=False)
        try:
            run_segments(pair, segments, hook=hook, cmd_ticks=cmd_ticks)
            assert pair.full.host_error_count() == 0, text(pair.full.host_error_text())
        except Exception as exc:
            raise AssertionError(f"tolerant normal scenario {name} (err={err}): {exc}") from exc
        total_ticks += pair.ticks
        worst = max(worst, pair.worst_out)
    print(f"  {len(scenarios)} non-HOLD-fault scenarios, tolerant FULL vs R30, {total_ticks} ticks, "
          f"worst torque diff {worst:g} N*m")

# --------------------------------------------------------------------------
# Main
# --------------------------------------------------------------------------
TESTS = [
    ("motion_mapping_unit", test_motion_mapping_unit),
    ("ramp_and_limits", test_ramp_and_limits),
    ("boot_inert_and_cycle", test_boot_inert_and_cycle),
    ("emergency_stop", test_emergency_stop),
    ("uart_noise", test_uart_noise),
    ("sbus_losses", test_sbus_losses),
    ("imu_drive_can_faults_strict", test_imu_drive_can_faults),
    ("passive_can_tolerance", test_passive_can_tolerance),
    ("ack_paths", test_ack_paths),
    ("start_reject", test_start_reject),
    ("tick_late_strict", test_tick_late),
    ("motor_tx_failures_strict", test_motor_tx_failures),
    ("left_right_still_strict", test_left_right_still),
    ("hold_tolerance_legs", test_hold_tolerance_legs),
    ("leg_length_window", test_leg_length_window),
    ("hold_tolerance_faults", test_hold_tolerance_faults),
    ("tolerant_stop_paths", test_tolerant_stop_paths),
    ("tolerant_divergence", test_tolerant_divergence),
    ("impact_guards", test_impact_guards),
    ("drop_guards", test_drop_guards),
    ("diagonal_guards", test_diagonal_guards),
    ("idle_yaw", test_idle_yaw),
    ("motion_forward_integration", test_motion_forward_integration),
    ("motion_reverse_turn_leg", test_motion_reverse_turn_leg),
    ("motion_not_hold_and_limits", test_motion_not_hold_and_limits),
    ("motion_loss_zero", test_motion_loss_zero),
    ("motion_mode_isolation", test_motion_mode_isolation),
    ("replay_baseline", test_replay_baseline),
    ("r30_state_matrix", test_r30_state_matrix),
    ("tolerant_normal_vs_r30", test_tolerant_normal_vs_r30),
]


def _log_tail(lib, limit=900):
    try:
        data = read_log(lib)
    except Exception:
        return ""
    return data[-limit:].replace("\r\n", " | ").replace("\n", " | ")


def dump_failure(ctx):
    """Print serial log tails and live state for the failing test's instances."""
    print("--- failure dump (last state of each instance) ---")
    rigs = list(enumerate(ctx.rigs))[-6:]
    pairs = list(enumerate(ctx.pairs))[-6:]
    for n, rig in rigs:
        lib = rig.lib
        try:
            print(f"RIG[{n}] state={STATE_NAMES[lib.read_state()]} "
                  f"reason={text(lib.status_text())} out={[round(x, 4) for x in rig.out]} "
                  f"sample={[round(x, 4) for x in rig.s]}")
            print(f"  host_errors={lib.host_error_count()} "
                  f"{text(lib.host_error_text())}")
            report = text(lib.last_report())
            if report:
                print(f"  last_report: {report[:400]}")
            tail = _log_tail(lib)
            if tail:
                print(f"  serial tail: {tail}")
        except Exception as exc:  # noqa: BLE001
            print(f"RIG[{n}] dump failed: {exc}")
    for n, pair in pairs:
        try:
            print(f"PAIR[{n}] tick={pair.ticks} "
                  f"FULL state={STATE_NAMES[pair.full.read_state()]} "
                  f"reason={text(pair.full.status_text())} "
                  f"out={[round(x, 4) for x in pair.of]} "
                  f"| R30 reason={text(pair.r30.status_text())} "
                  f"out={[round(x, 4) for x in pair.o30]}")
            tail = _log_tail(pair.full)
            if tail:
                print(f"  FULL serial tail: {tail}")
        except Exception as exc:  # noqa: BLE001
            print(f"PAIR[{n}] dump failed: {exc}")


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--only", default="", help="run tests whose name contains this text")
    parser.add_argument("--keep", action="store_true", help="keep the workspace scratch directory")
    parser.add_argument("--workdir", type=Path, default=None)
    args = parser.parse_args()

    if args.workdir is not None:
        work = args.workdir if args.workdir.is_absolute() else ROOT / args.workdir
    else:
        work = ROOT / "99-临时文件" / ("full_state_" + time.strftime("%Y%m%d_%H%M%S"))
    work.mkdir(parents=True, exist_ok=True)
    print(f"workdir: {work}")
    t0 = time.time()
    full_dll = build_full(work)
    full_strict_dll = build_full(work, strict=True)
    full_legacy_dll = build_full(work, legacy=True)
    full_strict_legacy_dll = build_full(work, strict=True, legacy=True)
    r30_dll = build_r30(work)
    print(f"built FULL (150 tolerant/strict, legacy120 tolerant/strict) and R30 host libraries "
          f"in {time.time() - t0:.1f}s")

    ctx = Context(work, full_dll, full_strict_dll, full_legacy_dll,
                  full_strict_legacy_dll, r30_dll)
    tests = [(n, f) for n, f in TESTS if args.only in n]
    if not tests:
        raise SystemExit(f"no test matches --only {args.only!r}")
    passed, failed = [], []
    for name, fn in tests:
        start = time.time()
        print(f"TEST {name}")
        try:
            fn(ctx)
            passed.append(name)
            print(f"PASS {name} ({time.time() - start:.2f}s)")
        except Exception as exc:  # noqa: BLE001
            failed.append((name, exc))
            print(f"FAIL {name}: {type(exc).__name__}: {exc}")
            traceback.print_exc()
            try:
                dump_failure(ctx)
            except Exception as dump_exc:  # noqa: BLE001
                print(f"failure dump failed: {dump_exc}")
        finally:
            ctx.unload()
            ctx.rigs.clear()
            ctx.pairs.clear()
    print()
    print(f"==== {len(passed)} passed, {len(failed)} failed of {len(tests)} ====")
    if failed:
        print("FAILED:", ", ".join(n for n, _ in failed))
        print(f"scratch kept for diagnosis: {work}")
        raise SystemExit(1)
    print("PASS list:", ", ".join(passed))
    if args.keep:
        print(f"scratch kept: {work}")
    else:
        shutil.rmtree(work, ignore_errors=True)
        print("scratch removed (use --keep to retain build/run files)")


if __name__ == "__main__":
    main()
